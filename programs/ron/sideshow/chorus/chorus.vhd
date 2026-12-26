-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Chorus Line
-- Author:              czartroniks
--
-- A row of cut-paper dancers across the screen, the live scene inside them. Five knobs are their joints; the slider makes them dance round that pose.
--
-- Units: a unit is a pixel of the 1080-line picture (720 lines: 1.5 units a pixel; SD: 2, and its picture shows units 240 .. 1680). u = units a pixel.
--
-- ONCE A FIELD
--   p_cpu     a tiny processor (its program: the lines that start with "--|"): the knobs, the dance's clock, and from them a table of angles and
--             places for each of the 11 dancers: n = 5 .. 9 the back row (j = 4 .. 0), 10 .. 15 the front row (j = 4 .. -1). A higher n lies in front.
--   p_jnt     in vertical blanking: from that table the 23 joints of every dancer, one angle after the other (sine, cosine, length, add up, scale).
--             A joint: x in 1/8 pixels less 8 pixels, y in 1/8 units, the angle of the piece that ends there.
-- ONCE A LINE, for the line after the one that is being shown
--   p_scan    looks at every joint: does this line cross its disc, or the piece from it to the next joint?
--   p_math    the numbers of one disc or piece on this line. Along the line everything is straight: distance inside one long side D1, inside the other
--             D2, inside one end D3 (the other end: a constant less D3), each with its slope. One multiplier of 14 x 7 bits, a new piece every 8 clocks,
--             the phases p(1) .. p(21); three pieces are on their way at a time, so what is needed late is copied on (m_, then b_, then c_).
--               phase  2  the angle leaves its RAM, 3 its sine, 4 its cosine, 7 m_s and 8 m_c hold them
--               slot   8  s |tp|    9  -s fx   10  c dy low   11 c dy high    12 -s dy low   13 -s dy high   14 -c fx    15 E |tp|     (piece)
--                      8  |dy| / r low   9  high   (then the root table)                                     14 -w' fx   15 w w' r     (disc)
--               tp = how much wider the piece gets a unit along; E = how far along it the pixel lies, from its tip; P = across it
--   p_find    the word (8 pixels) of the line where it begins: a search in 7 steps with the slopes, no division
--   p_walk    then word after word until one of the sides is behind
--   lanes     8 pixels a clock, every second one of them: d = the smallest of the three (which one that is, is settled for two samples at a time);
--               a word of the line store is read, combined and written back. A sample in the store: who is on top (4 bits), d (6), the light on
--               that side (2), who is below (4)
--               day: d in quarter units, 8 = the outline; night: in whole units, 32 = the outline, so that the glow has room outside
-- FOR EVERY PIXEL
--   the line store is read (and cleared behind the beam); a pixel between two samples of one dancer is their mean, else it is the lower one's;
--   shadows come from cells of 8 units with who was on top there, then colours and the camera
--
-- Colour goes through one path, Cb at the even pixels and Cr at the odd ones, and is put together at the output.
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it. t4 s4_y; t5 s5_y, s_x = the pixel's number; t7 e7 = its word;
--   C_P = 9: l_y, l_c = the camera's picture (light 64 .. 940, colour +-256: Cb at the even pixels, Cr at the odd ones); C_E = 16: s_ey (its colour, e15_c, one stage earlier); C_E + 4 = data_out.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture chorus of program_top is

    constant C_P   : natural := 9;             -- the stage of l_y, l_c
    constant C_E   : natural := 16;            -- the engine's last stage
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

    -- a small table made of logic
    type t_nat is array (natural range <>) of natural;
    function f_rom(t : t_nat; a : unsigned; w : natural) return unsigned is
        constant n : natural := a'length;
        constant m : natural := t'length;
        variable x : unsigned(n - 1 downto 0);
        type t_tb is array (0 to 2 ** n - 1) of unsigned(w - 1 downto 0);
        variable r : t_tb := (others => (others => '0'));
    begin
        x := a;
        for i in 0 to m - 1 loop
            r(i) := to_unsigned(t(t'low + i), w);
        end loop;
        for b in 0 to n - 1 loop                                 -- (halved bit by bit: a table read any other way would take block RAM)
            for i in 0 to 2 ** (n - 1 - b) - 1 loop
                if x(b) = '1' then r(i) := r(2 * i + 1); else r(i) := r(2 * i); end if;
            end loop;
        end loop;
        return r(0);
    end function;

    -- a joint's number 0 .. 22 -> its kind: 0 bun, 1 head, 2 bust, 3 waist, 4 skirt, 5 its hem, 6 hand, 7 wrist, 8 elbow, 9 shoulder, 10 the other
    -- shoulder once more, 12 toe, 13 ankle, 14 knee, 15 hip
    function f_kc(k : unsigned(4 downto 0)) return unsigned is
        variable r : t_nat(0 to 31) := (0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 6, 7, 8, 9, 12, 13, 14, 15, 12, 13, 14, 15, others => 0);
        type t_tb is array (0 to 31) of unsigned(3 downto 0);
        variable q : t_tb;
    begin
        for i in 0 to 31 loop
            q(i) := to_unsigned(r(i), 4);
        end loop;
        return q(to_integer(k));
    end function;

    -- 1/64 units -> 1/8 units, limited to +-56 units
    function f_cl(d : signed(17 downto 0)) return signed is
        variable o : std_logic;
    begin
        o := '0';
        for i in 12 to 16 loop
            if d(i) /= d(17) then o := '1'; end if;
        end loop;
        if d(11) /= d(17) and d(10) /= d(17) and d(9) /= d(17) then o := '1'; end if;
        if o = '1' then                                                       -- (what is added for the other pixels still fits)
            return signed(std_logic_vector'(d(17) & (not d(17)) & (not d(17)) & d(17) & (5 downto 0 => not d(17))));
        end if;
        return d(12 downto 3);
    end function;

    constant C_NEG : t_nat := (
        0, 1, 0, 0, 0, 0, 1, 1, 1, 0, 0, 0, 1, 1, 1, 0 );
    constant C_SCR : t_nat := (
        24, 60, 63, 37, 0, 190, 6, 16, 22, 29, 29, 0, 7, 19, 34, 50,
        13, 33, 35, 20, 0, 104, 3, 9, 12, 16, 16, 0, 4, 10, 19, 28 );
    constant C_HSL : t_nat := (
        13, 11, 7, 4, 62, 59, 54, 52, 50, 50, 50, 53, 55, 57, 60, 63,
        63, 0, 63, 61, 59, 57, 54, 53, 52, 53, 55, 58, 61, 3, 6, 10 );

    -- colours (tables C_KY, C_KC: Cb, then Cr)
    constant K_NONE  : unsigned(3 downto 0) := to_unsigned(0, 4);
    constant K_BLUE  : unsigned(3 downto 0) := to_unsigned(1, 4);
    constant K_GREEN : unsigned(3 downto 0) := to_unsigned(2, 4);
    constant K_BB    : unsigned(3 downto 0) := to_unsigned(3, 4);
    constant K_BG    : unsigned(3 downto 0) := to_unsigned(4, 4);
    constant K_RED   : unsigned(3 downto 0) := to_unsigned(5, 4);
    constant K_BS    : unsigned(3 downto 0) := to_unsigned(6, 4);
    constant K_WHITE : unsigned(3 downto 0) := to_unsigned(7, 4);
    constant K_DARK  : unsigned(3 downto 0) := to_unsigned(8, 4);
    constant K_ST    : unsigned(3 downto 0) := to_unsigned(9, 4);
    constant K_ST2   : unsigned(3 downto 0) := to_unsigned(10, 4);

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16  is array (0 to 255) of std_logic_vector(15 downto 0);
    type t_r8   is array (0 to 511) of std_logic_vector(7 downto 0);
    constant C_PMA : natural := 10;                                                      -- the processor's memory: 2 ** C_PMA words
    type t_pm   is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    signal r_jx, r_jy, r_jt : t_r16 := (others => (others => '0'));                      -- the joints: x, y (and: the piece is nearly upright), angle
    signal r_d0, r_d1 : t_r8 := (others => (others => '0'));                             -- shadow cells: who (4 bits), how much (4), even and odd rows
    signal r_sn : t_r16 := (                                                             -- a quarter of a sine: 12 bits, 4 bits half the step to the next
        x"000D", x"019D", x"032D", x"04BD", x"065D", x"07ED", x"097D", x"0B0D", x"0C9D", x"0E2D", x"0FBD", x"114D",
        x"12DD", x"146D", x"15FD", x"178D", x"191D", x"1AAC", x"1C3C", x"1DCC", x"1F5C", x"20EC", x"227C", x"240C",
        x"259C", x"272C", x"28BC", x"2A3C", x"2BCC", x"2D5C", x"2EEC", x"306C", x"31FC", x"338C", x"350C", x"369C",
        x"381C", x"39AC", x"3B2C", x"3CBC", x"3E3C", x"3FCC", x"414C", x"42CC", x"444C", x"45DC", x"475C", x"48DC",
        x"4A5C", x"4BDC", x"4D5C", x"4EDC", x"505C", x"51DC", x"534C", x"54CC", x"564C", x"57CC", x"593C", x"5ABC",
        x"5C2C", x"5DAC", x"5F1C", x"608C", x"61FC", x"637C", x"64EC", x"665C", x"67CB", x"693B", x"6AAB", x"6C1B",
        x"6D7B", x"6EEB", x"705B", x"71BB", x"732B", x"748B", x"75EB", x"775B", x"78BB", x"7A1B", x"7B7B", x"7CDB",
        x"7E3B", x"7F9B", x"80EB", x"824B", x"83AB", x"84FB", x"865B", x"87AB", x"88FB", x"8A5B", x"8BAB", x"8CFA",
        x"8E4A", x"8F8A", x"90DA", x"922A", x"937A", x"94BA", x"95FA", x"974A", x"988A", x"99CA", x"9B0A", x"9C4A",
        x"9D8A", x"9ECA", x"9FFA", x"A13A", x"A26A", x"A3AA", x"A4DA", x"A60A", x"A739", x"A869", x"A999", x"AAC9",
        x"ABF9", x"AD19", x"AE49", x"AF69", x"B089", x"B1B9", x"B2D9", x"B3E9", x"B509", x"B629", x"B749", x"B859",
        x"B979", x"BA89", x"BB99", x"BCA8", x"BDB8", x"BEC8", x"BFC8", x"C0D8", x"C1E8", x"C2E8", x"C3E8", x"C4E8",
        x"C5E8", x"C6E8", x"C7E8", x"C8E8", x"C9D8", x"CAC8", x"CBC8", x"CCB8", x"CDA7", x"CE97", x"CF87", x"D067",
        x"D157", x"D237", x"D327", x"D407", x"D4E7", x"D5C7", x"D697", x"D777", x"D857", x"D927", x"D9F7", x"DAC6",
        x"DB96", x"DC66", x"DD36", x"DDF6", x"DEC6", x"DF86", x"E046", x"E106", x"E1C6", x"E286", x"E346", x"E3F6",
        x"E4B6", x"E566", x"E615", x"E6C5", x"E775", x"E815", x"E8C5", x"E965", x"EA15", x"EAB5", x"EB55", x"EBF5",
        x"EC85", x"ED25", x"EDB5", x"EE45", x"EEE4", x"EF74", x"EFF4", x"F084", x"F114", x"F194", x"F214", x"F294",
        x"F314", x"F394", x"F414", x"F484", x"F504", x"F574", x"F5E3", x"F653", x"F6C3", x"F723", x"F793", x"F7F3",
        x"F853", x"F8B3", x"F913", x"F973", x"F9C3", x"FA23", x"FA73", x"FAC2", x"FB12", x"FB62", x"FBB2", x"FBF2",
        x"FC42", x"FC82", x"FCC2", x"FD02", x"FD42", x"FD72", x"FDB2", x"FDE2", x"FE11", x"FE41", x"FE71", x"FEA1",
        x"FEC1", x"FEF1", x"FF11", x"FF31", x"FF51", x"FF71", x"FF81", x"FFA1", x"FFB1", x"FFC1", x"FFD0", x"FFD0",
        x"FFD0", x"FFD0", x"FFD0", x"FFD0" );
    type t_r5 is array (0 to 511) of std_logic_vector(15 downto 0);
    signal r_ct : t_r5 := (                                                             -- p_math's constants (see there)
        x"0158", x"0C20", x"20F0", x"0110", x"4200", x"0100", x"0400", x"08B8", x"0C28", x"0E40", x"0140", x"0100",
        x"04F0", x"0AB0", x"121C", x"016C", x"0111", x"0750", x"12EA", x"0120", x"2500", x"0100", x"02B3", x"0540",
        x"0749", x"0838", x"0138", x"0100", x"0320", x"0650", x"0AB0", x"0108", x"0866", x"135E", x"27BD", x"0854",
        x"4900", x"0800", x"0B20", x"0F80", x"133C", x"1530", x"0830", x"0800", x"0BA1", x"11D0", x"191E", x"0860",
        x"0850", x"0E38", x"1984", x"081C", x"2C00", x"0800", x"09F8", x"0C3D", x"0E24", x"0F00", x"0800", x"0800",
        x"0A4C", x"0D58", x"11D0", x"0850", x"0D13", x"1F08", x"2087", x"138D", x"0100", x"0100", x"0440", x"091C",
        x"0C15", x"0F90", x"0F90", x"0100", x"04B8", x"0A98", x"120E", x"1A09", x"07A2", x"118E", x"128D", x"0B17",
        x"0100", x"0100", x"02E6", x"05AE", x"0724", x"091C", x"091C", x"0100", x"0355", x"062A", x"0A98", x"0F11",
        x"140C", x"2606", x"2786", x"1A89", x"0800", x"0800", x"0B17", x"1010", x"130D", x"168B", x"168B", x"0800",
        x"0B96", x"118E", x"190A", x"2107", x"0E91", x"188A", x"198A", x"120E", x"0800", x"0800", x"099A", x"0C94",
        x"0E12", x"1010", x"1010", x"0800", x"0A19", x"0D13", x"118E", x"160B", x"0200", x"3501", x"36A0", x"0200",
        x"0250", x"0200", x"2017", x"5305", x"5905", x"4D00", x"0200", x"0200", x"2B92", x"8288", x"8288", x"0200",
        x"0200", x"1E81", x"1FA0", x"0200", x"0250", x"0200", x"1317", x"2F05", x"3285", x"2C00", x"0200", x"0200",
        x"1992", x"4988", x"4988", x"0200", x"1100", x"4401", x"45A0", x"1100", x"1150", x"1100", x"2F17", x"6205",
        x"6805", x"5C00", x"1100", x"1100", x"3A92", x"9188", x"9188", x"1100", x"1100", x"2D81", x"2EA0", x"1100",
        x"1150", x"1100", x"2217", x"3E05", x"4185", x"3B00", x"1100", x"1100", x"2892", x"5888", x"5888", x"1100",
        x"010F", x"3425", x"35DF", x"0118", x"0148", x"0112", x"1F48", x"5212", x"583D", x"4C14", x"0154", x"010D",
        x"2A9F", x"818A", x"819F", x"010A", x"010F", x"1DA5", x"1E8F", x"0125", x"010F", x"0125", x"120F", x"2E25",
        x"31BD", x"2B14", x"013D", x"0114", x"18BD", x"4894", x"48BD", x"0114", x"0800", x"3B11", x"3CEE", x"0823",
        x"0862", x"0820", x"264A", x"5945", x"5F19", x"532E", x"082C", x"0812", x"31A4", x"889E", x"8880", x"0800",
        x"0800", x"2480", x"2580", x"0800", x"0800", x"0800", x"1900", x"3500", x"3880", x"3200", x"0800", x"0800",
        x"1F80", x"4F80", x"4F80", x"0800", x"0400", x"0F43", x"239B", x"0430", x"4500", x"0400", x"0749", x"0BA8",
        x"0F08", x"116A", x"046A", x"0400", x"0791", x"0DF8", x"1518", x"0468", x"0430", x"0A3E", x"15F4", x"0424",
        x"2800", x"0400", x"05C0", x"080C", x"0A4C", x"0B28", x"0428", x"0400", x"0650", x"0938", x"0DF8", x"041C",
        x"1012", x"1B48", x"2FB1", x"1035", x"5100", x"1000", x"133C", x"17D4", x"1B3C", x"1D32", x"1032", x"1000",
        x"1390", x"1984", x"2160", x"101F", x"1030", x"1670", x"21D2", x"106C", x"3400", x"1000", x"11D0", x"143E",
        x"1650", x"1754", x"1054", x"1000", x"121C", x"1518", x"1984", x"1044", x"1010", x"2207", x"2387", x"168B",
        x"0400", x"0400", x"0724", x"0C15", x"0F11", x"128D", x"128D", x"0400", x"07A2", x"0D92", x"150C", x"1D08",
        x"0A98", x"148C", x"158B", x"0E12", x"0400", x"0400", x"05AE", x"089E", x"0A19", x"0C15", x"0C15", x"0400",
        x"062A", x"091C", x"0D92", x"120E", x"1C09", x"2E05", x"2F85", x"2287", x"1000", x"1000", x"130D", x"180A",
        x"1B09", x"1E88", x"1E88", x"1000", x"138D", x"198A", x"2107", x"2906", x"168B", x"2087", x"2187", x"1A09",
        x"1000", x"1000", x"118E", x"148C", x"160B", x"180A", x"180A", x"1000", x"120E", x"150C", x"198A", x"1E08",
        x"0900", x"3C01", x"3DA0", x"0900", x"0950", x"0900", x"2717", x"5A05", x"6005", x"5400", x"0900", x"0900",
        x"3292", x"8988", x"8988", x"0900", x"0900", x"2581", x"26A0", x"0900", x"0950", x"0900", x"1A17", x"3605",
        x"3985", x"3300", x"0900", x"0900", x"2092", x"5088", x"5088", x"0900", x"2100", x"5401", x"55A0", x"2100",
        x"2150", x"2100", x"3F17", x"7205", x"7805", x"6C00", x"2100", x"2100", x"4A92", x"A188", x"A188", x"2100",
        x"2100", x"3D81", x"3EA0", x"2100", x"2150", x"2100", x"3217", x"4E05", x"5185", x"4B00", x"2100", x"2100",
        x"3892", x"6888", x"6888", x"2100", x"040F", x"3725", x"38DF", x"0418", x"0448", x"0412", x"2248", x"5512",
        x"5B3D", x"4F14", x"0454", x"040D", x"2D9F", x"848A", x"849F", x"040A", x"040F", x"20A5", x"218F", x"0425",
        x"040F", x"0425", x"150F", x"3125", x"34BD", x"2E14", x"043D", x"0414", x"1BBD", x"4B94", x"4BBD", x"0414",
        x"1000", x"4311", x"44EE", x"1023", x"1062", x"1020", x"2E4A", x"6145", x"6719", x"5B2E", x"102C", x"1012",
        x"39A4", x"909E", x"9080", x"1000", x"1000", x"2C80", x"2D80", x"1000", x"1000", x"1000", x"2100", x"3D00",
        x"4080", x"3A00", x"1000", x"1000", x"2780", x"5780", x"5780", x"1000" );
    signal r_cx : t_r16 := (                                                              -- the colours by K_..., light and Cb, then (from 32) light and Cr
        x"0000", x"2539", x"3C00", x"1E59", x"2022", x"55D2", x"2D45", x"C0FB", x"0703", x"0403", x"080A", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"25EC", x"3CD0", x"1EEF", x"20E9", x"5556", x"2DE9", x"C002",
        x"0700", x"0400", x"0802", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000" );
    signal r_cz : t_r16 := (                                                              -- the same, light and Cb from 0 / 16, light and Cr from 8 / 24; from 80 on 16 for each dancer, her glow at 8 distances
        x"0000", x"2539", x"3C00", x"1E59", x"2022", x"55D2", x"2D45", x"C0FB", x"0000", x"25EC", x"3CD0", x"1EEF",
        x"20E9", x"5556", x"2DE9", x"C002", x"0703", x"0403", x"080A", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0700", x"0400", x"0802", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"9FF6", x"82F4", x"6FF3", x"5FF4",
        x"50F6", x"42F7", x"35F9", x"29FB", x"9FD9", x"82D6", x"6FD8", x"5FDD", x"50E2", x"42E7", x"35EC", x"29F0",
        x"B9D6", x"9FD2", x"8AD4", x"77D9", x"65DF", x"53E5", x"42EA", x"34EF", x"B905", x"9F05", x"8A04", x"7704",
        x"6503", x"5303", x"4202", x"3402", x"7DFC", x"5DFB", x"4AFA", x"3FFB", x"35FB", x"2BFC", x"22FD", x"1BFD",
        x"7D29", x"5D2D", x"4A2C", x"3F27", x"3521", x"2B1B", x"2216", x"1B11", x"7B21", x"5A25", x"4724", x"3C20",
        x"321B", x"2917", x"2012", x"190E", x"7B15", x"5A16", x"4714", x"3C11", x"320E", x"290C", x"2009", x"1907",
        x"9815", x"7918", x"6517", x"5615", x"4812", x"3B0F", x"2F0C", x"240A", x"98DD", x"79DB", x"65DD", x"56E2",
        x"48E6", x"3BEB", x"2FEF", x"24F3", x"BE2A", x"993A", x"8543", x"7D46", x"7749", x"724B", x"6F4C", x"6E4D",
        x"BE13", x"9914", x"8514", x"7D12", x"7711", x"7210", x"6F0F", x"6E0F", x"F512", x"E619", x"DD1C", x"DA1E",
        x"D71F", x"D520", x"D420", x"D320", x"F5CE", x"E6BE", x"DDB5", x"DAB3", x"D7B1", x"D5AF", x"D4AF", x"D3AE",
        x"F6D8", x"E5CC", x"DBC6", x"D7C4", x"D4C3", x"D2C2", x"D0C1", x"CFC1", x"F6E8", x"E5DC", x"DBD5", x"D7D1",
        x"D4CE", x"D2CC", x"D0CB", x"CFCA", x"FBD6", x"E9CA", x"DDC5", x"D7C4", x"D2C4", x"CEC3", x"CCC3", x"CAC3",
        x"FB13", x"E91D", x"DD24", x"D727", x"D22A", x"CE2C", x"CC2D", x"CA2E", x"CF1B", x"B222", x"A324", x"9E24",
        x"9A23", x"9723", x"9523", x"9322", x"CF2C", x"B23B", x"A343", x"9E46", x"9A49", x"974A", x"954B", x"934C",
        x"AB32", x"8244", x"6D4D", x"6650", x"6052", x"5D54", x"5A55", x"5856", x"ABFA", x"82F7", x"6DF6", x"66F5",
        x"60F5", x"5DF4", x"5AF4", x"58F4" );
    type t_r4 is array (0 to 511) of std_logic_vector(7 downto 0);
    signal r_cq : t_r4 := (                                                              -- how far to white on a side towards the light (l, d); from 256 on the glow (d), narrow, from 384 on wide
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"30", x"30", x"20", x"20", x"10",
        x"10", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"70", x"70", x"70", x"70", x"70", x"70", x"70", x"70", x"70", x"70", x"70", x"60", x"50", x"40", x"40", x"30", x"20", x"10", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"B0", x"B0", x"B0", x"B0", x"B0", x"B0", x"B0", x"B0",
        x"B0", x"B0", x"B0", x"90", x"80", x"70", x"50", x"40", x"30", x"10", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"E0", x"E0", x"E0", x"E0", x"E0", x"E0", x"E0", x"E0", x"E0", x"E0", x"E0", x"D0", x"B0", x"90", x"70", x"50",
        x"40", x"20", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"02", x"05", x"09", x"0E", x"12", x"17", x"1C", x"22",
        x"27", x"2D", x"34", x"3A", x"41", x"49", x"51", x"59", x"62", x"6B", x"74", x"7E", x"88", x"92", x"9D", x"A8", x"B2", x"BD", x"C7", x"D0", x"D9", x"E1", x"E8", x"EE",
        x"EE", x"E8", x"E2", x"DA", x"D1", x"C8", x"BF", x"B5", x"AB", x"A1", x"97", x"8D", x"84", x"7A", x"72", x"69", x"61", x"59", x"52", x"4A", x"44", x"3D", x"37", x"31",
        x"2B", x"25", x"20", x"1A", x"15", x"10", x"0A", x"04", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"06", x"15", x"25", x"36", x"47", x"59", x"6C", x"7E", x"90", x"A2", x"B3", x"C2", x"D1", x"DD", x"E6", x"EE", x"EE", x"E8", x"E1", x"D8", x"CF", x"C4", x"BA", x"AE",
        x"A3", x"97", x"8B", x"80", x"74", x"69", x"5E", x"54", x"4A", x"40", x"36", x"2D", x"24", x"1A", x"11", x"07", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"02", x"05", x"0A", x"0F", x"15", x"1C", x"24", x"2D", x"35", x"3B", x"41", x"49", x"51", x"5A", x"65", x"71", x"7B", x"82", x"89", x"91", x"99", x"A1", x"A9", x"B2",
        x"BB", x"C3", x"CC", x"D4", x"DB", x"E2", x"E9", x"EE", x"EE", x"E8", x"E2", x"DA", x"D1", x"C8", x"BF", x"B5", x"AB", x"A1", x"97", x"8D", x"84", x"7A", x"72", x"69",
        x"5D", x"4E", x"40", x"34", x"28", x"1D", x"12", x"07", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"02", x"05", x"09", x"0E", x"12", x"17", x"1C", x"22",
        x"27", x"2D", x"34", x"3A", x"41", x"49", x"51", x"59", x"62", x"6B", x"74", x"7E", x"88", x"92", x"9D", x"A8", x"B2", x"BD", x"C7", x"D0", x"D9", x"E1", x"E8", x"EE",
        x"EE", x"E8", x"E2", x"DA", x"D1", x"C8", x"BF", x"B5", x"AB", x"A1", x"97", x"8D", x"84", x"7A", x"72", x"69", x"61", x"59", x"52", x"4A", x"44", x"3D", x"37", x"31",
        x"2B", x"25", x"20", x"1A", x"15", x"10", x"0A", x"04" );
    signal r_rt : t_r5 := (                                                             -- w w' and w' for a disc (w = the root of 1 - q q); from 192 on p_jnt's steps
        x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FEFF", x"FEFF", x"FEFE", x"FEFE", x"FDFE", x"FDFE",
        x"FDFE", x"FCFE", x"FCFD", x"FBFD", x"FBFD", x"FAFD", x"FAFC", x"F9FC", x"F8FC", x"F8FB", x"F7FB", x"F6FB",
        x"F6FA", x"F5FA", x"F4F9", x"F3F9", x"F2F9", x"F1F8", x"F1F8", x"F0F7", x"EFF7", x"EEF6", x"ECF6", x"EBF5",
        x"EAF4", x"E9F4", x"E8F3", x"E7F3", x"E5F2", x"E4F1", x"E3F1", x"E2F0", x"E0EF", x"DFEE", x"DDEE", x"DCED",
        x"DAEC", x"D9EB", x"D7EA", x"D6E9", x"D4E9", x"D2E8", x"D1E7", x"CFE6", x"CDE5", x"CCE4", x"CAE3", x"C8E2",
        x"C6E1", x"C4E0", x"C2DF", x"C0DD", x"BFDD", x"BEDC", x"BDDB", x"BCDB", x"BBDA", x"BADA", x"B9D9", x"B8D8",
        x"B7D8", x"B5D7", x"B4D6", x"B3D6", x"B2D5", x"B1D5", x"B0D4", x"AFD3", x"AED2", x"ADD2", x"ABD1", x"AAD0",
        x"A9D0", x"A8CF", x"A7CE", x"A6CE", x"A5CD", x"A3CC", x"A2CB", x"A1CB", x"A0CA", x"9EC9", x"9DC8", x"9CC7",
        x"9BC7", x"9AC6", x"98C5", x"97C4", x"96C3", x"94C3", x"93C2", x"92C1", x"91C0", x"8FBF", x"8EBE", x"8DBD",
        x"8BBC", x"8ABC", x"89BB", x"87BA", x"86B9", x"84B8", x"83B7", x"82B6", x"80B5", x"7FB4", x"7DB3", x"7CB2",
        x"7BB1", x"79B0", x"78AF", x"76AE", x"75AD", x"73AB", x"72AA", x"70A9", x"6FA8", x"6DA7", x"6CA6", x"6AA5",
        x"69A3", x"67A2", x"66A1", x"64A0", x"639F", x"619D", x"5F9C", x"5E9B", x"5C99", x"5B98", x"5997", x"5795",
        x"5694", x"5493", x"5391", x"5190", x"4F8E", x"4E8D", x"4C8B", x"4A8A", x"4988", x"4786", x"4585", x"4483",
        x"4282", x"4080", x"3E7E", x"3D7C", x"3B7B", x"3979", x"3777", x"3675", x"3473", x"3271", x"306F", x"2E6D",
        x"2D6B", x"2B69", x"2966", x"2764", x"2562", x"245F", x"225D", x"205A", x"1E57", x"1C55", x"1A52", x"184F",
        x"174C", x"164C", x"154C", x"144C", x"124C", x"114C", x"104C", x"0E4C", x"0D4C", x"0B4C", x"084C", x"054C",
        x"CFC0", x"D780", x"8C87", x"9C49", x"A409", x"ABCD", x"9587", x"B549", x"BD09", x"C4CD", x"3012", x"3A55",
        x"5A19", x"61DD", x"69A1", x"3012", x"4395", x"7359", x"7B1D", x"82E1", x"3012", x"4295", x"30E7", x"30A9",
        x"302C", x"4871", x"4835", x"F7C0", x"FF80", x"5103", x"EFC0", x"E780", x"D943", x"0740", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FFFF", x"FEFE", x"FEFE", x"FEFE",
        x"FDFE", x"FDFD", x"FCFD", x"FCFD", x"FBFC", x"FBFC", x"FAFB", x"F9FB", x"F8FA", x"F8F9", x"F7F9", x"F6F8",
        x"F5F7", x"F4F6", x"F3F5", x"F2F5", x"F1F4", x"EFF3", x"EEF2", x"EDF1", x"ECF0", x"EAEE", x"E9ED", x"E7EC",
        x"E6EB", x"E4E9", x"E2E8", x"E1E7", x"DFE5", x"DDE4", x"DCE2", x"DAE0", x"D8DF", x"D6DD", x"D4DB", x"D2D9",
        x"D0D7", x"CDD5", x"CBD3", x"C9D1", x"C7CF", x"C4CD", x"C2CB", x"BFC8", x"BDC6", x"BAC3", x"B8C1", x"B5BE",
        x"B3BB", x"B0B8", x"ADB5", x"AAB2", x"A7AF", x"A4AC", x"A1A8", x"9EA5", x"9CA2", x"9BA0", x"999E", x"979C",
        x"969A", x"9599", x"9499", x"9399", x"9299", x"9199", x"9199", x"9099", x"8F99", x"8E99", x"8D99", x"8D99",
        x"8C99", x"8B99", x"8A99", x"8999", x"8999", x"8899", x"8799", x"8699", x"8599", x"8599", x"8499", x"8399",
        x"8299", x"8199", x"8199", x"8099", x"7F99", x"7E99", x"7E99", x"7D99", x"7C99", x"7B99", x"7A99", x"7A99",
        x"7999", x"7899", x"7799", x"7699", x"7699", x"7599", x"7499", x"7399", x"7299", x"7299", x"7199", x"7099",
        x"6F99", x"6E99", x"6E99", x"6D99", x"6C99", x"6B99", x"6A99", x"6A99", x"6999", x"6899", x"6799", x"6699",
        x"6699", x"6599", x"6499", x"6399", x"6299", x"6299", x"6199", x"6099", x"5F99", x"5E99", x"5E99", x"5D99",
        x"5C99", x"5B98", x"5997", x"5795", x"5694", x"5493", x"5391", x"5190", x"4F8E", x"4E8D", x"4C8B", x"4A8A",
        x"4988", x"4786", x"4585", x"4483", x"4282", x"4080", x"3E7E", x"3D7C", x"3B7B", x"3979", x"3777", x"3675",
        x"3473", x"3271", x"306F", x"2E6D", x"2D6B", x"2B69", x"2966", x"2764", x"2562", x"245F", x"225D", x"205A",
        x"1E57", x"1C55", x"1A52", x"184F", x"174C", x"174C", x"174C", x"174C", x"174C", x"174C", x"174C", x"174C",
        x"174C", x"174C", x"174C", x"174C", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000" );

    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    --   ld m, add m, sub m, st m     mul m : a = a(15 .. 0) x m / 65536     shr n     jmp, jn, jp     name[x]: the index register is OR-ed in
    --| .in  k1 0
    --| .in  k2 1
    --| .in  k3 2
    --| .in  k4 3
    --| .in  k5 4
    --| .in  k6 5
    --| .in  p12 7
    --| .in  sin 8               ; the sine of the last >ang, 32760 = 1; the processor waits for it
    --| .in  busy 9              ; -1 while the joints are being worked out from the table
    --| .in  cls 10              ; 0 = 1080 lines, 1 = 720, 2 = 576, 3 = 480
    --| .in  ft 11               ; sixtieths of a second in a field: 1 or 2
    --| .in  ds 12               ; the dance in a field, 65536 = two bars = 2.6 s
    --| .in  s7 13               ; -1 = every second dancer the other way round
    --| .out x 8 4
    --| .out ang 8 3
    --| .out ptr 8 2             ; the place in the table (it lies above the program: 32 words a dancer)
    --| .out tab 8 1             ; a word into it, then one place on
    --| .out done 8 0
    --| .out cam 7 3
    --| .out nc 7 2
    --| .out fc 7 1
    --|
    --| start:  jmp  go
    --| .data
    --| .align 4
    --| h:      16384, 14400, 0, 0
    --| h5:     16384
    --| h6:     32736
    --|         0, 32736
    --| e:
    --| e1:     16384
    --| e2:     14400
    --| e3:     0
    --| e4:     0
    --| e5:     16384
    --| e6:     32736
    --|         0
    --| ep:     32736
    --| xs:     3840, 2560, 1920, 1920
    --| xo:     100, 100, 1060, 1060
    --| g:      0, 0
    --| nn:     0, 0
    --| la:     0, 0
    --| na:     0, 0
    --| hs:     278, 154
    --| fl:     8099, 6749
    --| hm:     516, 284
    --| h72:    668, 369
    --| sz:     38011, 20972
    --| sx:     854, 471
    --| sy:     186, 102
    --| h44:    408, 225
    --| rs:     2079, 1147
    --| .align 4
    --| pu:     65535, 43691, 32768, 32768
    --| uu:     1024, 1536, 2048, 2048
    --| fc:     0
    --| tc:     15546               ; (so that the 24th field shows the approved still's moment)
    --| xv:     0
    --| t:      0
    --| u:      0
    --| p2:     0
    --| a0:     0
    --| ee0:    0
    --| l0:     0
    --| ka:     0
    --| pe:     0
    --| pa:     0
    --| xst:    0
    --| xp:     0
    --| pn:     0
    --| pp:     0
    --| fb:     0
    --| cnt:    0
    --| sa:     0
    --| sc:     0
    --| ee:     0
    --| e2q:    0
    --| aa:     0
    --| s:      0
    --| s2:     0
    --| kk:     0
    --| pk:     0
    --| pb:     0
    --| pf:     0
    --| nb:     0
    --| nk:     0
    --| q:      0
    --| k:      0
    --| ln:     0
    --| th:     0
    --| bd:     0
    --| y0:     0
    --| mi:     0
    --| km:     0
    --| ph:     0
    --| sl:     0
    --| v:      0
    --| sbx:    0
    --| t2:     0
    --| dr:     0
    --| zero:   0
    --| one:    1
    --| mone:   -1
    --| three:  3
    --| five:   5
    --| ten:    10
    --| c32:    32
    --| c128:   128
    --| c256:   256
    --| tb0:    678                 ; the table: 32 places a dancer from 5 * 32 on, the first six left out
    --| c1120:  1120
    --| c1565:  1565
    --| c2458:  2458
    --| c2921:  2921
    --| c3129:  3129
    --| c3520:  3520
    --| c4590:  4590
    --| c4915:  4915
    --| c5215:  5215
    --| c7634:  7634
    --| c9387:  9387
    --| c10430: 10430
    --| c10486: 10486
    --| c11473: 11473
    --| c12516: 12516
    --| c13107: 13107
    --| c3ffc:  16380
    --| c4000:  16384
    --| c19661: 19661
    --| c20480: 20480
    --| c21381: 21381
    --| c21903: 21903
    --| c22946: 22946
    --| c23757: 23757
    --| c23989: 23989
    --| c26214: 26214
    --| c28597: 28597
    --| c29726: 29726
    --| c7fff:  32767
    --| c8000:  32768
    --| c39322: 39322
    --| c43320: 43320
    --| cc000:  49152
    --| .code
    --| ; time in sixtieths of a second (Osc), and the dance's clock
    --| go:     ld   fc
    --|         add  <ft
    --|         st   fc
    --|         st   >fc
    --|         ld   tc
    --|         add  <ds
    --|         st   tc
    --|
    --| ; knobs, 32 a count: a held one (h) follows once it is 4 or more counts away; e glides after h. K1 K2 K3 K4 / K5 K6 - P12
    --|         ld   three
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
    --| hold2:  ld   h[x]
    --|         sub  e[x]
    --|         shr  3
    --|         add  e[x]
    --|         st   e[x]
    --|         ld   <k5[x]
    --|         sub  h5[x]
    --|         st   t
    --|         jp   hold3
    --|         ld   zero
    --|         sub  t
    --| hold3:  sub  c128
    --|         jn   hold4
    --|         ld   <k5[x]
    --|         st   h5[x]
    --| hold4:  ld   h5[x]
    --|         sub  e5[x]
    --|         shr  3
    --|         add  e5[x]
    --|         st   e5[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   hold
    --|
    --| ; camera strength in 64 steps, and what is left
    --|         ld   e6
    --|         add  c256
    --|         st   >cam
    --|         ld   c7fff
    --|         sub  e6
    --|         add  c256
    --|         st   >nc
    --|
    --| ; the pose of the knobs. Angles: 65536 = a turn, 10430 = 1 radian. Shares: 32768 = 1, or 65536 = 1 for a number that goes into a (p2)
    --|         ld   ep
    --|         add  ep
    --|         st   p2
    --|         ld   e1                  ; arms .15 .. 3.0
    --|         add  e1
    --|         mul  c29726
    --|         add  c1565
    --|         st   a0
    --|         ld   e2                  ; elbows -2.1 .. 2.1
    --|         add  e2
    --|         mul  c21903
    --|         st   t
    --|         add  t
    --|         sub  c21903
    --|         st   ee0
    --|         ld   e3                  ; legs 0 .. 2.3, the left one .16 of it
    --|         add  e3
    --|         mul  c23989
    --|         st   g
    --|         mul  c10486
    --|         st   g+1
    --|         ld   e4                  ; knees 0 .. 2.2, the left one .6 of it
    --|         add  e4
    --|         mul  c22946
    --|         st   nn
    --|         mul  c19661
    --|         st   t
    --|         add  t
    --|         st   nn+1
    --|         ld   e5                  ; lean -.5 .. .5
    --|         add  e5
    --|         mul  c10430
    --|         sub  c5215
    --|         st   l0
    --|         ld   c21381              ; how high a kick goes: toward 2.05 with the dance
    --|         sub  g
    --|         jp   ka1
    --|         ld   zero
    --| ka1:    st   t
    --|         ld   p2
    --|         mul  t
    --|         add  g
    --|         st   ka
    --|         ld   p2                  ; how much the arms swing
    --|         mul  c4590
    --|         st   pe
    --|         ld   p2
    --|         mul  c2921
    --|         st   pa
    --|
    --| ; the dancers from the back to the front: four .. none of the back row, four .. minus one of the front row
    --| wait:   ld   <busy
    --|         jn   wait
    --|         ld   <cls
    --|         st   >x
    --|         ld   xs[x]
    --|         st   xst
    --|         add  xst
    --|         st   t
    --|         add  t
    --|         sub  xo[x]
    --|         st   xp
    --|         ld   tc
    --|         sub  c23757
    --|         st   pn
    --|         ld   tb0
    --|         st   pp
    --|         ld   one
    --|         st   fb
    --|         ld   ten
    --|         st   cnt
    --|         ld   zero
    --|         st   mi
    --|
    --| dance:  ld   pp
    --|         st   >ptr
    --|         ld   pn                  ; sine and cosine of the bar
    --|         add  pn
    --|         st   u
    --|         st   >ang
    --|         ld   <sin
    --|         st   sa
    --|         ld   u
    --|         add  c4000
    --|         st   >ang
    --|         ld   <sin
    --|         st   sc
    --|         ld   u
    --|         add  c12516
    --|         st   >ang
    --|         ld   pe
    --|         mul  <sin
    --|         add  ee0
    --|         st   ee
    --|         ld   c13107
    --|         mul  ee
    --|         st   e2q
    --|         ld   pa
    --|         mul  sa
    --|         add  a0
    --|         st   aa
    --|         ld   sc                  ; the kick: s = (1 - cos) / 2, kk = s s (3 - 2 s)
    --|         shr  1
    --|         st   t
    --|         ld   c3ffc
    --|         sub  t
    --|         st   s
    --|         add  s
    --|         mul  s
    --|         st   s2
    --|         add  s2
    --|         mul  s
    --|         st   t
    --|         ld   s2
    --|         sub  t
    --|         st   t
    --|         add  t
    --|         add  s2
    --|         st   kk
    --|         ld   kk                  ; (it may be 32768, so only ever the unsigned side)
    --|         mul  ep
    --|         st   t
    --|         add  t
    --|         st   pk
    --|         ld   sa                  ; the hop and the knees' give: sine squared; the flick: the same in the first half of the kick
    --|         jp   m1
    --|         ld   zero
    --|         sub  sa
    --| m1:     st   t
    --|         add  t
    --|         mul  t
    --|         st   t
    --|         ld   p2
    --|         mul  t
    --|         st   pb
    --|         ld   sa
    --|         jn   m2
    --|         ld   pb
    --|         jmp  m3
    --| m2:     ld   zero
    --| m3:     st   pf
    --|         ld   pb
    --|         add  pb
    --|         mul  c3129
    --|         st   nb
    --|         ld   kk
    --|         mul  nb
    --|         st   t
    --|         ld   nb
    --|         sub  t
    --|         sub  t
    --|         st   t
    --|         ld   pf
    --|         add  pf
    --|         mul  c11473
    --|         add  t
    --|         st   nk
    --|         ld   pn                  ; the kicking leg: the right one in the first bar
    --|         shr  15
    --|         st   q
    --|         st   >x
    --|         ld   ka
    --|         sub  g[b]
    --|         st   t
    --|         ld   pk
    --|         add  pk
    --|         mul  t
    --|         add  g[b]
    --|         st   la[b]
    --|         ld   nn[b]
    --|         add  nk
    --|         sub  c7fff               ; (no more than half a turn)
    --|         jn   m4
    --|         ld   zero
    --| m4:     add  c7fff
    --|         st   na[b]
    --|         ld   q                   ; the other one stands
    --|         add  one
    --|         st   >x
    --|         ld   pk
    --|         add  pk
    --|         mul  g[b]
    --|         st   t
    --|         ld   g[b]
    --|         sub  t
    --|         st   la[b]
    --|         ld   nn[b]
    --|         add  nb
    --|         st   na[b]
    --|         ld   pn
    --|         jn   n1
    --|         ld   pk
    --|         jmp  n2
    --| n1:     ld   zero
    --|         sub  pk
    --| n2:     st   k
    --|         ld   c4590
    --|         mul  k
    --|         st   t
    --|         ld   l0
    --|         sub  t
    --|         st   ln
    --|         ld   c8000               ; the table: 0 the spine, 1 2 the shoulders, 3 the neck
    --|         sub  ln
    --|         st   >tab
    --|         ld   c4000
    --|         sub  ln
    --|         st   >tab
    --|         ld   cc000
    --|         sub  ln
    --|         st   >tab
    --|         ld   c39322
    --|         mul  ln
    --|         add  ln
    --|         st   t
    --|         ld   c8000
    --|         sub  t
    --|         st   >tab
    --|         ld   c43320              ; 4 the skirt's middle: .366 to the kicking leg, .661 of the lean the other way
    --|         mul  ln
    --|         st   t
    --|         ld   c7634
    --|         mul  k
    --|         sub  t
    --|         st   ph
    --|         st   >tab
    --|         ld   c26214              ; 5 6 7 right arm, 8 9 10 left arm
    --|         mul  ln
    --|         st   t
    --|         add  aa
    --|         st   >tab
    --|         add  ee
    --|         st   >tab
    --|         add  e2q
    --|         st   >tab
    --|         ld   t
    --|         sub  aa
    --|         st   >tab
    --|         sub  ee
    --|         st   >tab
    --|         sub  e2q
    --|         st   >tab
    --|         ld   c4000               ; 11 12 the hips
    --|         st   >tab
    --|         ld   cc000
    --|         st   >tab
    --|         ld   zero                ; 13 14 15 right leg, 16 17 18 left leg
    --|         st   dr
    --| leg:    st   q
    --|         st   >x
    --|         ld   la[b]               ; li = 0 .. 1 while the leg goes from .3 to 1.2
    --|         sub  c3129
    --|         jp   l1
    --|         ld   zero
    --| l1:     st   t
    --|         sub  c9387
    --|         jn   l2
    --|         ld   c7fff
    --|         jmp  l3
    --| l2:     ld   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         mul  c28597
    --|         st   t
    --|         add  t
    --| l3:     st   s
    --|         add  s
    --|         mul  s
    --|         st   s2
    --|         add  s2
    --|         mul  s
    --|         st   t
    --|         ld   s2
    --|         sub  t
    --|         st   t
    --|         add  t
    --|         add  s2
    --|         sub  c7fff
    --|         jn   l4
    --|         ld   zero
    --| l4:     add  c7fff
    --|         st   s
    --|         ld   c7fff               ; a low leg bends its knee to both sides
    --|         sub  s
    --|         mul  na[b]
    --|         add  la[b]
    --|         st   th
    --|         ld   s                   ; the foot: 1.2 on the floor, .1 stretched
    --|         add  s
    --|         mul  c11473
    --|         st   t
    --|         ld   c12516
    --|         sub  t
    --|         st   bd
    --|         ld   th                  ; how far down this leg's ankle or toe reaches (dr: the lower of the two legs)
    --|         sub  na[b]
    --|         st   t2
    --|         add  bd
    --|         add  c4000
    --|         st   >ang
    --|         ld   c1120
    --|         mul  <sin
    --|         st   t
    --|         ld   th
    --|         add  c4000
    --|         st   >ang
    --|         ld   c3520
    --|         mul  <sin
    --|         st   u
    --|         ld   t2
    --|         add  c4000
    --|         st   >ang
    --|         ld   c3520
    --|         mul  <sin
    --|         add  u
    --|         st   u
    --|         ld   t
    --|         jp   d1
    --|         ld   zero
    --| d1:     add  u
    --|         sub  dr
    --|         jn   d2
    --|         add  dr
    --|         st   dr
    --| d2:     ld   q
    --|         sub  one
    --|         jn   lr
    --|         ld   zero
    --|         sub  th
    --|         st   >tab
    --|         add  na[b]
    --|         st   >tab
    --|         sub  bd
    --|         st   >tab
    --|         jmp  place
    --| lr:     ld   th
    --|         st   >tab
    --|         sub  na[b]
    --|         st   >tab
    --|         add  bd
    --|         st   >tab
    --|         ld   one
    --|         jmp  leg
    --| place:  ld   xp                  ; 19 her place across, in eighths of a pixel
    --|         st   >tab
    --|         ld   fb                  ; 20 her hips: the floor less 10, less the hop, less the leg she stands on, in eighths of a unit
    --|         st   >x
    --|         ld   dr
    --|         add  dr
    --|         st   t
    --|         add  t
    --|         st   t
    --|         ld   sz[b]
    --|         mul  t
    --|         shr  1
    --|         st   dr
    --|         ld   p2
    --|         mul  pb
    --|         st   t
    --|         add  t
    --|         mul  hs[b]
    --|         add  dr
    --|         st   t
    --|         ld   fl[b]
    --|         sub  t
    --|         st   y0
    --|         st   >tab
    --|         ld   mi                  ; km = the kick, the other way round for a mirrored dancer
    --|         add  <s7
    --|         add  one
    --|         jn   p1
    --|         ld   ph
    --|         st   u
    --|         ld   k
    --|         jmp  p2a
    --| p1:     ld   zero
    --|         sub  ph
    --|         st   u
    --|         ld   zero
    --|         sub  k
    --| p2a:    st   km
    --|         ld   c2458               ; 21 the hem's slope, 4096 = 1
    --|         mul  km
    --|         st   sl
    --|         st   >tab
    --|         ld   sx[b]               ; the skirt's lower middle: 46 to the kicking leg, 44 - 10 below the hips
    --|         mul  km
    --|         st   t
    --|         ld   <cls
    --|         st   >x
    --|         ld   pu[x]
    --|         mul  t
    --|         add  xp
    --|         st   sbx
    --|         st   t                   ; what it lies beyond a multiple of 8 pixels, x 1024
    --|         ld   ten
    --|         sub  one
    --| p3:     st   v
    --|         ld   t
    --|         add  t
    --|         st   t
    --|         ld   v
    --|         sub  one
    --|         jp   p3
    --|         ld   t
    --|         mul  sl
    --|         st   t
    --|         ld   uu[x]
    --|         mul  t
    --|         st   v
    --|         ld   fb
    --|         st   >x
    --|         ld   pk                  ; 22 the hem's height at the start of that group of 8
    --|         add  pk
    --|         mul  pk
    --|         add  k
    --|         shr  1
    --|         st   t
    --|         ld   hm[b]
    --|         mul  t
    --|         add  y0
    --|         add  h72[b]
    --|         sub  v
    --|         st   >tab
    --|         ld   u                   ; 23 how much higher the skirt's one corner is than its middle
    --|         st   >ang
    --|         ld   rs[b]
    --|         mul  <sin
    --|         st   >tab
    --|         ld   sbx                 ; 24 25 the skirt's lower middle
    --|         st   >tab
    --|         ld   sy[b]
    --|         mul  pk
    --|         st   t
    --|         ld   y0
    --|         add  h44[b]
    --|         sub  t
    --|         st   >tab
    --|         ld   mone
    --|         sub  mi
    --|         st   mi
    --|         ld   pp                  ; the next one
    --|         add  c32
    --|         st   pp
    --|         ld   xp
    --|         sub  xst
    --|         st   xp
    --|         ld   pn
    --|         add  c4915
    --|         st   pn
    --|         ld   cnt
    --|         sub  one
    --|         st   cnt
    --|         jn   ready
    --|         sub  five
    --|         jn   dance
    --|         sub  one
    --|         jp   dance
    --|         ld   pn                  ; on to the front row
    --|         sub  c20480
    --|         st   pn
    --|         ld   xst
    --|         shr  1
    --|         add  xst
    --|         st   t
    --|         ld   xst
    --|         add  xst
    --|         st   u
    --|         add  u
    --|         add  t
    --|         add  xp
    --|         st   xp
    --|         ld   zero
    --|         st   fb
    --|         st   mi
    --|         jmp  dance
    --| ready:  st   >done
    --| halt:   jmp  halt
    --|
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"C098",  -- 000 start  jmp  go
        x"0000",  -- 001
        x"0000",  -- 002
        x"0000",  -- 003
        x"4000",  -- 004 h      16384, 14400, 0, 0
        x"3840",  -- 005        16384, 14400, 0, 0
        x"0000",  -- 006        16384, 14400, 0, 0
        x"0000",  -- 007        16384, 14400, 0, 0
        x"4000",  -- 008 h5     16384
        x"7FE0",  -- 009 h6     32736
        x"0000",  -- 010        0, 32736
        x"7FE0",  -- 011        0, 32736
        x"4000",  -- 012 e,e1   16384
        x"3840",  -- 013 e2     14400
        x"0000",  -- 014 e3     0
        x"0000",  -- 015 e4     0
        x"4000",  -- 016 e5     16384
        x"7FE0",  -- 017 e6     32736
        x"0000",  -- 018        0
        x"7FE0",  -- 019 ep     32736
        x"0F00",  -- 020 xs     3840, 2560, 1920, 1920
        x"0A00",  -- 021        3840, 2560, 1920, 1920
        x"0780",  -- 022        3840, 2560, 1920, 1920
        x"0780",  -- 023        3840, 2560, 1920, 1920
        x"0064",  -- 024 xo     100, 100, 1060, 1060
        x"0064",  -- 025        100, 100, 1060, 1060
        x"0424",  -- 026        100, 100, 1060, 1060
        x"0424",  -- 027        100, 100, 1060, 1060
        x"0000",  -- 028 g      0, 0
        x"0000",  -- 029        0, 0
        x"0000",  -- 030 nn     0, 0
        x"0000",  -- 031        0, 0
        x"0000",  -- 032 la     0, 0
        x"0000",  -- 033        0, 0
        x"0000",  -- 034 na     0, 0
        x"0000",  -- 035        0, 0
        x"0116",  -- 036 hs     278, 154
        x"009A",  -- 037        278, 154
        x"1FA3",  -- 038 fl     8099, 6749
        x"1A5D",  -- 039        8099, 6749
        x"0204",  -- 040 hm     516, 284
        x"011C",  -- 041        516, 284
        x"029C",  -- 042 h72    668, 369
        x"0171",  -- 043        668, 369
        x"947B",  -- 044 sz     38011, 20972
        x"51EC",  -- 045        38011, 20972
        x"0356",  -- 046 sx     854, 471
        x"01D7",  -- 047        854, 471
        x"00BA",  -- 048 sy     186, 102
        x"0066",  -- 049        186, 102
        x"0198",  -- 050 h44    408, 225
        x"00E1",  -- 051        408, 225
        x"081F",  -- 052 rs     2079, 1147
        x"047B",  -- 053        2079, 1147
        x"0000",  -- 054
        x"0000",  -- 055
        x"FFFF",  -- 056 pu     65535, 43691, 32768, 32768
        x"AAAB",  -- 057        65535, 43691, 32768, 32768
        x"8000",  -- 058        65535, 43691, 32768, 32768
        x"8000",  -- 059        65535, 43691, 32768, 32768
        x"0400",  -- 060 uu     1024, 1536, 2048, 2048
        x"0600",  -- 061        1024, 1536, 2048, 2048
        x"0800",  -- 062        1024, 1536, 2048, 2048
        x"0800",  -- 063        1024, 1536, 2048, 2048
        x"0000",  -- 064 fc     0
        x"3CBA",  -- 065 tc     15546
        x"0000",  -- 066 xv     0
        x"0000",  -- 067 t      0
        x"0000",  -- 068 u      0
        x"0000",  -- 069 p2     0
        x"0000",  -- 070 a0     0
        x"0000",  -- 071 ee0    0
        x"0000",  -- 072 l0     0
        x"0000",  -- 073 ka     0
        x"0000",  -- 074 pe     0
        x"0000",  -- 075 pa     0
        x"0000",  -- 076 xst    0
        x"0000",  -- 077 xp     0
        x"0000",  -- 078 pn     0
        x"0000",  -- 079 pp     0
        x"0000",  -- 080 fb     0
        x"0000",  -- 081 cnt    0
        x"0000",  -- 082 sa     0
        x"0000",  -- 083 sc     0
        x"0000",  -- 084 ee     0
        x"0000",  -- 085 e2q    0
        x"0000",  -- 086 aa     0
        x"0000",  -- 087 s      0
        x"0000",  -- 088 s2     0
        x"0000",  -- 089 kk     0
        x"0000",  -- 090 pk     0
        x"0000",  -- 091 pb     0
        x"0000",  -- 092 pf     0
        x"0000",  -- 093 nb     0
        x"0000",  -- 094 nk     0
        x"0000",  -- 095 q      0
        x"0000",  -- 096 k      0
        x"0000",  -- 097 ln     0
        x"0000",  -- 098 th     0
        x"0000",  -- 099 bd     0
        x"0000",  -- 100 y0     0
        x"0000",  -- 101 mi     0
        x"0000",  -- 102 km     0
        x"0000",  -- 103 ph     0
        x"0000",  -- 104 sl     0
        x"0000",  -- 105 v      0
        x"0000",  -- 106 sbx    0
        x"0000",  -- 107 t2     0
        x"0000",  -- 108 dr     0
        x"0000",  -- 109 zero   0
        x"0001",  -- 110 one    1
        x"FFFF",  -- 111 mone   -1
        x"0003",  -- 112 three  3
        x"0005",  -- 113 five   5
        x"000A",  -- 114 ten    10
        x"0020",  -- 115 c32    32
        x"0080",  -- 116 c128   128
        x"0100",  -- 117 c256   256
        x"02A6",  -- 118 tb0    678
        x"0460",  -- 119 c1120  1120
        x"061D",  -- 120 c1565  1565
        x"099A",  -- 121 c2458  2458
        x"0B69",  -- 122 c2921  2921
        x"0C39",  -- 123 c3129  3129
        x"0DC0",  -- 124 c3520  3520
        x"11EE",  -- 125 c4590  4590
        x"1333",  -- 126 c4915  4915
        x"145F",  -- 127 c5215  5215
        x"1DD2",  -- 128 c7634  7634
        x"24AB",  -- 129 c9387  9387
        x"28BE",  -- 130 c10430 10430
        x"28F6",  -- 131 c10486 10486
        x"2CD1",  -- 132 c11473 11473
        x"30E4",  -- 133 c12516 12516
        x"3333",  -- 134 c13107 13107
        x"3FFC",  -- 135 c3ffc  16380
        x"4000",  -- 136 c4000  16384
        x"4CCD",  -- 137 c19661 19661
        x"5000",  -- 138 c20480 20480
        x"5385",  -- 139 c21381 21381
        x"558F",  -- 140 c21903 21903
        x"59A2",  -- 141 c22946 22946
        x"5CCD",  -- 142 c23757 23757
        x"5DB5",  -- 143 c23989 23989
        x"6666",  -- 144 c26214 26214
        x"6FB5",  -- 145 c28597 28597
        x"741E",  -- 146 c29726 29726
        x"7FFF",  -- 147 c7fff  32767
        x"8000",  -- 148 c8000  32768
        x"999A",  -- 149 c39322 39322
        x"A938",  -- 150 c43320 43320
        x"C000",  -- 151 cc000  49152
        x"0040",  -- 152 go     ld   fc
        x"120B",  -- 153        add  <ft
        x"8040",  -- 154        st   fc
        x"8282",  -- 155        st   >fc
        x"0041",  -- 156        ld   tc
        x"120C",  -- 157        add  <ds
        x"8041",  -- 158        st   tc
        x"0070",  -- 159        ld   three
        x"8042",  -- 160 hold   st   xv
        x"8310",  -- 161        st   >x
        x"0E00",  -- 162        ld   <k1[x]
        x"3C04",  -- 163        sub  h[x]
        x"8043",  -- 164        st   t
        x"E0A8",  -- 165        jp   hold1
        x"006D",  -- 166        ld   zero
        x"3043",  -- 167        sub  t
        x"3074",  -- 168 hold1  sub  c128
        x"D0AC",  -- 169        jn   hold2
        x"0E00",  -- 170        ld   <k1[x]
        x"8C04",  -- 171        st   h[x]
        x"0C04",  -- 172 hold2  ld   h[x]
        x"3C0C",  -- 173        sub  e[x]
        x"5006",  -- 174        shr  3
        x"1C0C",  -- 175        add  e[x]
        x"8C0C",  -- 176        st   e[x]
        x"0E04",  -- 177        ld   <k5[x]
        x"3C08",  -- 178        sub  h5[x]
        x"8043",  -- 179        st   t
        x"E0B7",  -- 180        jp   hold3
        x"006D",  -- 181        ld   zero
        x"3043",  -- 182        sub  t
        x"3074",  -- 183 hold3  sub  c128
        x"D0BB",  -- 184        jn   hold4
        x"0E04",  -- 185        ld   <k5[x]
        x"8C08",  -- 186        st   h5[x]
        x"0C08",  -- 187 hold4  ld   h5[x]
        x"3C10",  -- 188        sub  e5[x]
        x"5006",  -- 189        shr  3
        x"1C10",  -- 190        add  e5[x]
        x"8C10",  -- 191        st   e5[x]
        x"0042",  -- 192        ld   xv
        x"306E",  -- 193        sub  one
        x"E0A0",  -- 194        jp   hold
        x"0011",  -- 195        ld   e6
        x"1075",  -- 196        add  c256
        x"8288",  -- 197        st   >cam
        x"0093",  -- 198        ld   c7fff
        x"3011",  -- 199        sub  e6
        x"1075",  -- 200        add  c256
        x"8284",  -- 201        st   >nc
        x"0013",  -- 202        ld   ep
        x"1013",  -- 203        add  ep
        x"8045",  -- 204        st   p2
        x"000C",  -- 205        ld   e1                  ; arms .15 .. 3.0
        x"100C",  -- 206        add  e1
        x"4092",  -- 207        mul  c29726
        x"1078",  -- 208        add  c1565
        x"8046",  -- 209        st   a0
        x"000D",  -- 210        ld   e2                  ; elbows -2.1 .. 2.1
        x"100D",  -- 211        add  e2
        x"408C",  -- 212        mul  c21903
        x"8043",  -- 213        st   t
        x"1043",  -- 214        add  t
        x"308C",  -- 215        sub  c21903
        x"8047",  -- 216        st   ee0
        x"000E",  -- 217        ld   e3                  ; legs 0 .. 2.3, the left one .16 of it
        x"100E",  -- 218        add  e3
        x"408F",  -- 219        mul  c23989
        x"801C",  -- 220        st   g
        x"4083",  -- 221        mul  c10486
        x"801D",  -- 222        st   g+1
        x"000F",  -- 223        ld   e4                  ; knees 0 .. 2.2, the left one .6 of it
        x"100F",  -- 224        add  e4
        x"408D",  -- 225        mul  c22946
        x"801E",  -- 226        st   nn
        x"4089",  -- 227        mul  c19661
        x"8043",  -- 228        st   t
        x"1043",  -- 229        add  t
        x"801F",  -- 230        st   nn+1
        x"0010",  -- 231        ld   e5                  ; lean -.5 .. .5
        x"1010",  -- 232        add  e5
        x"4082",  -- 233        mul  c10430
        x"307F",  -- 234        sub  c5215
        x"8048",  -- 235        st   l0
        x"008B",  -- 236        ld   c21381              ; how high a kick goes: toward 2.05 with the dance
        x"301C",  -- 237        sub  g
        x"E0F0",  -- 238        jp   ka1
        x"006D",  -- 239        ld   zero
        x"8043",  -- 240 ka1    st   t
        x"0045",  -- 241        ld   p2
        x"4043",  -- 242        mul  t
        x"101C",  -- 243        add  g
        x"8049",  -- 244        st   ka
        x"0045",  -- 245        ld   p2                  ; how much the arms swing
        x"407D",  -- 246        mul  c4590
        x"804A",  -- 247        st   pe
        x"0045",  -- 248        ld   p2
        x"407A",  -- 249        mul  c2921
        x"804B",  -- 250        st   pa
        x"0209",  -- 251 wait   ld   <busy
        x"D0FB",  -- 252        jn   wait
        x"020A",  -- 253        ld   <cls
        x"8310",  -- 254        st   >x
        x"0C14",  -- 255        ld   xs[x]
        x"804C",  -- 256        st   xst
        x"104C",  -- 257        add  xst
        x"8043",  -- 258        st   t
        x"1043",  -- 259        add  t
        x"3C18",  -- 260        sub  xo[x]
        x"804D",  -- 261        st   xp
        x"0041",  -- 262        ld   tc
        x"308E",  -- 263        sub  c23757
        x"804E",  -- 264        st   pn
        x"0076",  -- 265        ld   tb0
        x"804F",  -- 266        st   pp
        x"006E",  -- 267        ld   one
        x"8050",  -- 268        st   fb
        x"0072",  -- 269        ld   ten
        x"8051",  -- 270        st   cnt
        x"006D",  -- 271        ld   zero
        x"8065",  -- 272        st   mi
        x"004F",  -- 273 dance  ld   pp
        x"8304",  -- 274        st   >ptr
        x"004E",  -- 275        ld   pn                  ; sine and cosine of the bar
        x"104E",  -- 276        add  pn
        x"8044",  -- 277        st   u
        x"8308",  -- 278        st   >ang
        x"0208",  -- 279        ld   <sin
        x"8052",  -- 280        st   sa
        x"0044",  -- 281        ld   u
        x"1088",  -- 282        add  c4000
        x"8308",  -- 283        st   >ang
        x"0208",  -- 284        ld   <sin
        x"8053",  -- 285        st   sc
        x"0044",  -- 286        ld   u
        x"1085",  -- 287        add  c12516
        x"8308",  -- 288        st   >ang
        x"004A",  -- 289        ld   pe
        x"4208",  -- 290        mul  <sin
        x"1047",  -- 291        add  ee0
        x"8054",  -- 292        st   ee
        x"0086",  -- 293        ld   c13107
        x"4054",  -- 294        mul  ee
        x"8055",  -- 295        st   e2q
        x"004B",  -- 296        ld   pa
        x"4052",  -- 297        mul  sa
        x"1046",  -- 298        add  a0
        x"8056",  -- 299        st   aa
        x"0053",  -- 300        ld   sc                  ; the kick: s = (1 - cos) / 2, kk = s s (3 - 2 s)
        x"5002",  -- 301        shr  1
        x"8043",  -- 302        st   t
        x"0087",  -- 303        ld   c3ffc
        x"3043",  -- 304        sub  t
        x"8057",  -- 305        st   s
        x"1057",  -- 306        add  s
        x"4057",  -- 307        mul  s
        x"8058",  -- 308        st   s2
        x"1058",  -- 309        add  s2
        x"4057",  -- 310        mul  s
        x"8043",  -- 311        st   t
        x"0058",  -- 312        ld   s2
        x"3043",  -- 313        sub  t
        x"8043",  -- 314        st   t
        x"1043",  -- 315        add  t
        x"1058",  -- 316        add  s2
        x"8059",  -- 317        st   kk
        x"0059",  -- 318        ld   kk                  ; (it may be 32768, so only ever the unsigned side)
        x"4013",  -- 319        mul  ep
        x"8043",  -- 320        st   t
        x"1043",  -- 321        add  t
        x"805A",  -- 322        st   pk
        x"0052",  -- 323        ld   sa                  ; the hop and the knees' give: sine squared; the flick: the same in the first half of the kick
        x"E147",  -- 324        jp   m1
        x"006D",  -- 325        ld   zero
        x"3052",  -- 326        sub  sa
        x"8043",  -- 327 m1     st   t
        x"1043",  -- 328        add  t
        x"4043",  -- 329        mul  t
        x"8043",  -- 330        st   t
        x"0045",  -- 331        ld   p2
        x"4043",  -- 332        mul  t
        x"805B",  -- 333        st   pb
        x"0052",  -- 334        ld   sa
        x"D152",  -- 335        jn   m2
        x"005B",  -- 336        ld   pb
        x"C153",  -- 337        jmp  m3
        x"006D",  -- 338 m2     ld   zero
        x"805C",  -- 339 m3     st   pf
        x"005B",  -- 340        ld   pb
        x"105B",  -- 341        add  pb
        x"407B",  -- 342        mul  c3129
        x"805D",  -- 343        st   nb
        x"0059",  -- 344        ld   kk
        x"405D",  -- 345        mul  nb
        x"8043",  -- 346        st   t
        x"005D",  -- 347        ld   nb
        x"3043",  -- 348        sub  t
        x"3043",  -- 349        sub  t
        x"8043",  -- 350        st   t
        x"005C",  -- 351        ld   pf
        x"105C",  -- 352        add  pf
        x"4084",  -- 353        mul  c11473
        x"1043",  -- 354        add  t
        x"805E",  -- 355        st   nk
        x"004E",  -- 356        ld   pn                  ; the kicking leg: the right one in the first bar
        x"501E",  -- 357        shr  15
        x"805F",  -- 358        st   q
        x"8310",  -- 359        st   >x
        x"0049",  -- 360        ld   ka
        x"341C",  -- 361        sub  g[b]
        x"8043",  -- 362        st   t
        x"005A",  -- 363        ld   pk
        x"105A",  -- 364        add  pk
        x"4043",  -- 365        mul  t
        x"141C",  -- 366        add  g[b]
        x"8420",  -- 367        st   la[b]
        x"041E",  -- 368        ld   nn[b]
        x"105E",  -- 369        add  nk
        x"3093",  -- 370        sub  c7fff               ; (no more than half a turn)
        x"D175",  -- 371        jn   m4
        x"006D",  -- 372        ld   zero
        x"1093",  -- 373 m4     add  c7fff
        x"8422",  -- 374        st   na[b]
        x"005F",  -- 375        ld   q                   ; the other one stands
        x"106E",  -- 376        add  one
        x"8310",  -- 377        st   >x
        x"005A",  -- 378        ld   pk
        x"105A",  -- 379        add  pk
        x"441C",  -- 380        mul  g[b]
        x"8043",  -- 381        st   t
        x"041C",  -- 382        ld   g[b]
        x"3043",  -- 383        sub  t
        x"8420",  -- 384        st   la[b]
        x"041E",  -- 385        ld   nn[b]
        x"105D",  -- 386        add  nb
        x"8422",  -- 387        st   na[b]
        x"004E",  -- 388        ld   pn
        x"D188",  -- 389        jn   n1
        x"005A",  -- 390        ld   pk
        x"C18A",  -- 391        jmp  n2
        x"006D",  -- 392 n1     ld   zero
        x"305A",  -- 393        sub  pk
        x"8060",  -- 394 n2     st   k
        x"007D",  -- 395        ld   c4590
        x"4060",  -- 396        mul  k
        x"8043",  -- 397        st   t
        x"0048",  -- 398        ld   l0
        x"3043",  -- 399        sub  t
        x"8061",  -- 400        st   ln
        x"0094",  -- 401        ld   c8000               ; the table: 0 the spine, 1 2 the shoulders, 3 the neck
        x"3061",  -- 402        sub  ln
        x"8302",  -- 403        st   >tab
        x"0088",  -- 404        ld   c4000
        x"3061",  -- 405        sub  ln
        x"8302",  -- 406        st   >tab
        x"0097",  -- 407        ld   cc000
        x"3061",  -- 408        sub  ln
        x"8302",  -- 409        st   >tab
        x"0095",  -- 410        ld   c39322
        x"4061",  -- 411        mul  ln
        x"1061",  -- 412        add  ln
        x"8043",  -- 413        st   t
        x"0094",  -- 414        ld   c8000
        x"3043",  -- 415        sub  t
        x"8302",  -- 416        st   >tab
        x"0096",  -- 417        ld   c43320              ; 4 the skirt's middle: .366 to the kicking leg, .661 of the lean the other way
        x"4061",  -- 418        mul  ln
        x"8043",  -- 419        st   t
        x"0080",  -- 420        ld   c7634
        x"4060",  -- 421        mul  k
        x"3043",  -- 422        sub  t
        x"8067",  -- 423        st   ph
        x"8302",  -- 424        st   >tab
        x"0090",  -- 425        ld   c26214              ; 5 6 7 right arm, 8 9 10 left arm
        x"4061",  -- 426        mul  ln
        x"8043",  -- 427        st   t
        x"1056",  -- 428        add  aa
        x"8302",  -- 429        st   >tab
        x"1054",  -- 430        add  ee
        x"8302",  -- 431        st   >tab
        x"1055",  -- 432        add  e2q
        x"8302",  -- 433        st   >tab
        x"0043",  -- 434        ld   t
        x"3056",  -- 435        sub  aa
        x"8302",  -- 436        st   >tab
        x"3054",  -- 437        sub  ee
        x"8302",  -- 438        st   >tab
        x"3055",  -- 439        sub  e2q
        x"8302",  -- 440        st   >tab
        x"0088",  -- 441        ld   c4000               ; 11 12 the hips
        x"8302",  -- 442        st   >tab
        x"0097",  -- 443        ld   cc000
        x"8302",  -- 444        st   >tab
        x"006D",  -- 445        ld   zero                ; 13 14 15 right leg, 16 17 18 left leg
        x"806C",  -- 446        st   dr
        x"805F",  -- 447 leg    st   q
        x"8310",  -- 448        st   >x
        x"0420",  -- 449        ld   la[b]               ; li = 0 .. 1 while the leg goes from .3 to 1.2
        x"307B",  -- 450        sub  c3129
        x"E1C5",  -- 451        jp   l1
        x"006D",  -- 452        ld   zero
        x"8043",  -- 453 l1     st   t
        x"3081",  -- 454        sub  c9387
        x"D1CA",  -- 455        jn   l2
        x"0093",  -- 456        ld   c7fff
        x"C1D1",  -- 457        jmp  l3
        x"0043",  -- 458 l2     ld   t
        x"1043",  -- 459        add  t
        x"8043",  -- 460        st   t
        x"1043",  -- 461        add  t
        x"4091",  -- 462        mul  c28597
        x"8043",  -- 463        st   t
        x"1043",  -- 464        add  t
        x"8057",  -- 465 l3     st   s
        x"1057",  -- 466        add  s
        x"4057",  -- 467        mul  s
        x"8058",  -- 468        st   s2
        x"1058",  -- 469        add  s2
        x"4057",  -- 470        mul  s
        x"8043",  -- 471        st   t
        x"0058",  -- 472        ld   s2
        x"3043",  -- 473        sub  t
        x"8043",  -- 474        st   t
        x"1043",  -- 475        add  t
        x"1058",  -- 476        add  s2
        x"3093",  -- 477        sub  c7fff
        x"D1E0",  -- 478        jn   l4
        x"006D",  -- 479        ld   zero
        x"1093",  -- 480 l4     add  c7fff
        x"8057",  -- 481        st   s
        x"0093",  -- 482        ld   c7fff               ; a low leg bends its knee to both sides
        x"3057",  -- 483        sub  s
        x"4422",  -- 484        mul  na[b]
        x"1420",  -- 485        add  la[b]
        x"8062",  -- 486        st   th
        x"0057",  -- 487        ld   s                   ; the foot: 1.2 on the floor, .1 stretched
        x"1057",  -- 488        add  s
        x"4084",  -- 489        mul  c11473
        x"8043",  -- 490        st   t
        x"0085",  -- 491        ld   c12516
        x"3043",  -- 492        sub  t
        x"8063",  -- 493        st   bd
        x"0062",  -- 494        ld   th                  ; how far down this leg's ankle or toe reaches (dr: the lower of the two legs)
        x"3422",  -- 495        sub  na[b]
        x"806B",  -- 496        st   t2
        x"1063",  -- 497        add  bd
        x"1088",  -- 498        add  c4000
        x"8308",  -- 499        st   >ang
        x"0077",  -- 500        ld   c1120
        x"4208",  -- 501        mul  <sin
        x"8043",  -- 502        st   t
        x"0062",  -- 503        ld   th
        x"1088",  -- 504        add  c4000
        x"8308",  -- 505        st   >ang
        x"007C",  -- 506        ld   c3520
        x"4208",  -- 507        mul  <sin
        x"8044",  -- 508        st   u
        x"006B",  -- 509        ld   t2
        x"1088",  -- 510        add  c4000
        x"8308",  -- 511        st   >ang
        x"007C",  -- 512        ld   c3520
        x"4208",  -- 513        mul  <sin
        x"1044",  -- 514        add  u
        x"8044",  -- 515        st   u
        x"0043",  -- 516        ld   t
        x"E207",  -- 517        jp   d1
        x"006D",  -- 518        ld   zero
        x"1044",  -- 519 d1     add  u
        x"306C",  -- 520        sub  dr
        x"D20C",  -- 521        jn   d2
        x"106C",  -- 522        add  dr
        x"806C",  -- 523        st   dr
        x"005F",  -- 524 d2     ld   q
        x"306E",  -- 525        sub  one
        x"D217",  -- 526        jn   lr
        x"006D",  -- 527        ld   zero
        x"3062",  -- 528        sub  th
        x"8302",  -- 529        st   >tab
        x"1422",  -- 530        add  na[b]
        x"8302",  -- 531        st   >tab
        x"3063",  -- 532        sub  bd
        x"8302",  -- 533        st   >tab
        x"C21F",  -- 534        jmp  place
        x"0062",  -- 535 lr     ld   th
        x"8302",  -- 536        st   >tab
        x"3422",  -- 537        sub  na[b]
        x"8302",  -- 538        st   >tab
        x"1063",  -- 539        add  bd
        x"8302",  -- 540        st   >tab
        x"006E",  -- 541        ld   one
        x"C1BF",  -- 542        jmp  leg
        x"004D",  -- 543 place  ld   xp                  ; 19 her place across, in eighths of a pixel
        x"8302",  -- 544        st   >tab
        x"0050",  -- 545        ld   fb                  ; 20 her hips: the floor less 10, less the hop, less the leg she stands on, in eighths of a unit
        x"8310",  -- 546        st   >x
        x"006C",  -- 547        ld   dr
        x"106C",  -- 548        add  dr
        x"8043",  -- 549        st   t
        x"1043",  -- 550        add  t
        x"8043",  -- 551        st   t
        x"042C",  -- 552        ld   sz[b]
        x"4043",  -- 553        mul  t
        x"5002",  -- 554        shr  1
        x"806C",  -- 555        st   dr
        x"0045",  -- 556        ld   p2
        x"405B",  -- 557        mul  pb
        x"8043",  -- 558        st   t
        x"1043",  -- 559        add  t
        x"4424",  -- 560        mul  hs[b]
        x"106C",  -- 561        add  dr
        x"8043",  -- 562        st   t
        x"0426",  -- 563        ld   fl[b]
        x"3043",  -- 564        sub  t
        x"8064",  -- 565        st   y0
        x"8302",  -- 566        st   >tab
        x"0065",  -- 567        ld   mi                  ; km = the kick, the other way round for a mirrored dancer
        x"120D",  -- 568        add  <s7
        x"106E",  -- 569        add  one
        x"D23F",  -- 570        jn   p1
        x"0067",  -- 571        ld   ph
        x"8044",  -- 572        st   u
        x"0060",  -- 573        ld   k
        x"C244",  -- 574        jmp  p2a
        x"006D",  -- 575 p1     ld   zero
        x"3067",  -- 576        sub  ph
        x"8044",  -- 577        st   u
        x"006D",  -- 578        ld   zero
        x"3060",  -- 579        sub  k
        x"8066",  -- 580 p2a    st   km
        x"0079",  -- 581        ld   c2458               ; 21 the hem's slope, 4096 = 1
        x"4066",  -- 582        mul  km
        x"8068",  -- 583        st   sl
        x"8302",  -- 584        st   >tab
        x"042E",  -- 585        ld   sx[b]               ; the skirt's lower middle: 46 to the kicking leg, 44 - 10 below the hips
        x"4066",  -- 586        mul  km
        x"8043",  -- 587        st   t
        x"020A",  -- 588        ld   <cls
        x"8310",  -- 589        st   >x
        x"0C38",  -- 590        ld   pu[x]
        x"4043",  -- 591        mul  t
        x"104D",  -- 592        add  xp
        x"806A",  -- 593        st   sbx
        x"8043",  -- 594        st   t                   ; what it lies beyond a multiple of 8 pixels, x 1024
        x"0072",  -- 595        ld   ten
        x"306E",  -- 596        sub  one
        x"8069",  -- 597 p3     st   v
        x"0043",  -- 598        ld   t
        x"1043",  -- 599        add  t
        x"8043",  -- 600        st   t
        x"0069",  -- 601        ld   v
        x"306E",  -- 602        sub  one
        x"E255",  -- 603        jp   p3
        x"0043",  -- 604        ld   t
        x"4068",  -- 605        mul  sl
        x"8043",  -- 606        st   t
        x"0C3C",  -- 607        ld   uu[x]
        x"4043",  -- 608        mul  t
        x"8069",  -- 609        st   v
        x"0050",  -- 610        ld   fb
        x"8310",  -- 611        st   >x
        x"005A",  -- 612        ld   pk                  ; 22 the hem's height at the start of that group of 8
        x"105A",  -- 613        add  pk
        x"405A",  -- 614        mul  pk
        x"1060",  -- 615        add  k
        x"5002",  -- 616        shr  1
        x"8043",  -- 617        st   t
        x"0428",  -- 618        ld   hm[b]
        x"4043",  -- 619        mul  t
        x"1064",  -- 620        add  y0
        x"142A",  -- 621        add  h72[b]
        x"3069",  -- 622        sub  v
        x"8302",  -- 623        st   >tab
        x"0044",  -- 624        ld   u                   ; 23 how much higher the skirt's one corner is than its middle
        x"8308",  -- 625        st   >ang
        x"0434",  -- 626        ld   rs[b]
        x"4208",  -- 627        mul  <sin
        x"8302",  -- 628        st   >tab
        x"006A",  -- 629        ld   sbx                 ; 24 25 the skirt's lower middle
        x"8302",  -- 630        st   >tab
        x"0430",  -- 631        ld   sy[b]
        x"405A",  -- 632        mul  pk
        x"8043",  -- 633        st   t
        x"0064",  -- 634        ld   y0
        x"1432",  -- 635        add  h44[b]
        x"3043",  -- 636        sub  t
        x"8302",  -- 637        st   >tab
        x"006F",  -- 638        ld   mone
        x"3065",  -- 639        sub  mi
        x"8065",  -- 640        st   mi
        x"004F",  -- 641        ld   pp                  ; the next one
        x"1073",  -- 642        add  c32
        x"804F",  -- 643        st   pp
        x"004D",  -- 644        ld   xp
        x"304C",  -- 645        sub  xst
        x"804D",  -- 646        st   xp
        x"004E",  -- 647        ld   pn
        x"107E",  -- 648        add  c4915
        x"804E",  -- 649        st   pn
        x"0051",  -- 650        ld   cnt
        x"306E",  -- 651        sub  one
        x"8051",  -- 652        st   cnt
        x"D2A4",  -- 653        jn   ready
        x"3071",  -- 654        sub  five
        x"D111",  -- 655        jn   dance
        x"306E",  -- 656        sub  one
        x"E111",  -- 657        jp   dance
        x"004E",  -- 658        ld   pn                  ; on to the front row
        x"308A",  -- 659        sub  c20480
        x"804E",  -- 660        st   pn
        x"004C",  -- 661        ld   xst
        x"5002",  -- 662        shr  1
        x"104C",  -- 663        add  xst
        x"8043",  -- 664        st   t
        x"004C",  -- 665        ld   xst
        x"104C",  -- 666        add  xst
        x"8044",  -- 667        st   u
        x"1044",  -- 668        add  u
        x"1043",  -- 669        add  t
        x"104D",  -- 670        add  xp
        x"804D",  -- 671        st   xp
        x"006D",  -- 672        ld   zero
        x"8050",  -- 673        st   fb
        x"8065",  -- 674        st   mi
        x"C111",  -- 675        jmp  dance
        x"8301",  -- 676 ready  st   >done
        x"C2A5",  -- 677 halt   jmp  halt
        others => x"0000"
        -- >>>
    );

    -- (what a RAM gives has no value before its first clock: with '0' here yosys puts a gate behind every bit. The five that need it for no_rw_check keep it.)
    signal s_jxq, s_jyq, s_jtq, s_snq, s_rtq : std_logic_vector(15 downto 0) := (others => 'X');
    signal s_pmq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_d0q, s_d1q : std_logic_vector(7 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_jx : signal is true;
    attribute no_rw_check of r_jy : signal is true;
    attribute no_rw_check of r_jt : signal is true;
    attribute no_rw_check of r_d0 : signal is true;
    attribute no_rw_check of r_d1 : signal is true;
    attribute no_rw_check of r_pm : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";            -- lines a frame: 1080 / 720 / 576 / 480
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
    signal s_vstep : unsigned(2 downto 0) := "010";                  -- units a pixel, in halves
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_lst  : unsigned(5 downto 0) := to_unsigned(8, 6);       -- units a line of the field, in eighths
    signal s_ds   : unsigned(9 downto 0) := to_unsigned(420, 10);    -- the dance a field: half of 65536 / 2.6 s
    signal s_cwm  : unsigned(2 downto 0) := "111";                   -- shadow cells: width - 1, the pixel that is kept, height - 1, the line that is kept
    signal s_cws  : unsigned(2 downto 0) := "110";
    signal s_chm  : unsigned(2 downto 0) := "111";
    signal s_chs  : unsigned(1 downto 0) := "10";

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
    signal s_le   : std_logic := '0';                                -- a line is over
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11
    signal s_lvq  : std_logic_vector(31 downto 0);
    signal s_px   : std_logic;

    -- Osc
    signal o_ph   : unsigned(1 downto 0) := "00";
    signal o_vx   : unsigned(12 downto 0) := (others => '0');        -- the place across, half units (t4)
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

    -- the live picture
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_P - 4) := (others => '0');
    type t_sy is array (0 to 15) of std_logic_vector(1 downto 0);
    signal r_sy   : t_sy := (others => "11");
    attribute no_rw_check of r_sy : signal is true;
    attribute ram_style : string;
    attribute ram_style of r_sy : signal is "block";
    signal y_w    : unsigned(3 downto 0) := "0000";
    signal y_q, y_o : std_logic_vector(1 downto 0) := "11";
    signal l0_y, l1_y, l2_y : unsigned(9 downto 0) := (others => '0');
    signal s_par  : std_logic := '0';                                -- odd pixel
    signal l0_c, l0_k, l2_c, l3_c : signed(8 downto 0) := (others => '0');
    signal l1_ca  : signed(11 downto 0) := (others => '0');
    signal l1_cb  : signed(12 downto 0) := (others => '0');
    signal l1_d   : signed(10 downto 0) := (others => '0');
    signal l2_pa  : signed(13 downto 0) := (others => '0');
    signal l2_pb  : signed(14 downto 0) := (others => '0');
    signal s_ow   : unsigned(9 downto 0) := to_unsigned(752, 10);    -- white paper
    signal l_y    : unsigned(9 downto 0) := (others => '0');
    signal l_c   : signed(8 downto 0) := (others => '0');

    -- the processor
    signal c_run  : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(C_PMA - 1 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra, c_wa : unsigned(C_PMA - 1 downto 0);
    signal c_xr   : std_logic_vector(1 downto 0) := "00";
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_q    : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal w_x, w_ang, w_ptr, w_tab, w_cam, w_nc, w_fc : std_logic;
    signal c_tp   : unsigned(9 downto 0) := (others => '0');         -- the place in the table that is written next
    signal c_sn   : signed(13 downto 0) := (others => '0');          -- the last sine asked for
    signal c_sq, c_sp : std_logic := '0';                          -- it is still on its way; not yet begun
    signal c_sr   : std_logic_vector(4 downto 1) := (others => '0');
    signal s_cam  : unsigned(6 downto 0) := to_unsigned(64, 7);      -- camera strength, 0 .. 64
    signal s_nc   : unsigned(6 downto 0) := (others => '0');         -- 64 - that
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s

    -- the joints
    signal j_act  : std_logic := '0';
    signal j_rdy  : std_logic := '0';
    signal j_st   : unsigned(2 downto 0) := (others => '0');
    signal j_n    : unsigned(3 downto 0) := (others => '0');         -- the dancer
    signal j_b    : unsigned(7 downto 0) := (others => '0');         -- the place of her first joint
    signal j_pc   : unsigned(5 downto 0) := (others => '0');
    signal j_bk, j_mir, j_we, j_rq, j_go : std_logic;
    signal j_wa   : unsigned(7 downto 0);
    signal j_x0, j_y0 : signed(15 downto 0) := (others => '0');
    signal j_f    : signed(13 downto 0) := (others => '0');          -- along the bones from the hips: x, then y, in 1/8
    signal j_g    : signed(13 downto 0) := (others => '0');

    -- sine
    signal t_th   : std_logic_vector(15 downto 0) := (others => '0');   -- an angle, 65536 a turn (p_jnt's, or one the processor asks for)
    signal t_a    : unsigned(13 downto 0);
    signal t_q    : unsigned(1 downto 0);
    signal t_sel, t_cos : std_logic;
    signal t_ia   : unsigned(7 downto 0);
    signal t1_f, t2_f, t2_d : unsigned(3 downto 0) := (others => '0');
    signal t1_n, t2_n, t3_n : std_logic := '0';
    signal t2_v, t3_v : unsigned(11 downto 0) := (others => '0');
    signal t3_p   : unsigned(4 downto 0) := (others => '0');
    signal t_sl   : unsigned(11 downto 0) := (others => '0');
    signal t_sh   : std_logic := '0';
    signal t_sn   : signed(13 downto 0);          -- 4096 = 1

    -- the painter's lines
    signal n_pend : unsigned(1 downto 0) := "00";                    -- lines waiting to be painted
    signal n_bsy, n_run, n_kil : std_logic := '0';
    signal n_pl   : std_logic := '0';                                -- even or odd line: its bank
    signal n_pb   : std_logic := '0';                                -- the bank that is painted (or was last)
    signal n_y    : unsigned(13 downto 0) := (others => '0');        -- its middle, 1/8 units
    signal n_tc   : unsigned(10 downto 0) := (others => '0');        -- clocks it has had
    signal n_tl   : unsigned(4 downto 0) := (others => '1');         -- (/ 64) no more of the back row after that
    signal n_mt   : std_logic;
    signal n_mq, n_skd : std_logic := '0';
    -- the scan: C = the joint in the RAM's register, D, E = the ones before it, F = one that this line crosses, waiting
    signal n_adv  : std_logic;
    signal n_vc, n_vd, n_ve : std_logic := '0';
    signal n_ja   : unsigned(7 downto 0) := (others => '0');
    signal n_dkc  : unsigned(3 downto 0) := (others => '0');         -- its kind, and whether it is the end of a piece
    signal n_dst  : std_logic := '0';
    signal q_idl  : std_logic := '1';
    signal n_dk   : unsigned(4 downto 0) := (others => '0');
    signal n_dn, n_en, n_fn : unsigned(3 downto 0) := (others => '0');
    signal n_ddy  : signed(15 downto 0) := (others => '0');
    signal n_dcl, n_ecl, n_esg, n_efr, n_est, n_edi, n_fsg : std_logic := '0';
    signal n_eay, n_fay : unsigned(11 downto 0) := (others => '0');
    signal n_er   : unsigned(7 downto 0) := (others => '0');
    signal n_ea, n_fa : unsigned(7 downto 0) := (others => '0');
    signal n_ekc, n_fkc : unsigned(3 downto 0) := (others => '0');
    signal n_hs, n_hd : std_logic := '0';                            -- its piece, its disc

    -- the numbers of a piece
    signal m_ce, m_acc, m_bz : std_logic;
    signal p      : std_logic_vector(21 downto 1) := (others => '0');
    signal m_xa   : unsigned(7 downto 0);
    signal m_a    : unsigned(7 downto 0) := (others => '0');
    signal m_dy, b_dy : unsigned(11 downto 0) := (others => '0');
    signal m_sg, b_sg, m_di, b_di, m_ol, m_or, m_u1, m_u2, b_u1, b_u2, b_sk, m_kil : std_logic := '0';
    signal w_ol, w_or : std_logic;
    signal m_kc, b_kc, m_n, b_n, c_n : unsigned(3 downto 0) := (others => '0');
    signal m_hd   : signed(12 downto 0) := (others => '0');
    signal m_hs   : signed(13 downto 0) := (others => '0');
    signal b_fu   : unsigned(6 downto 0) := (others => '0');
    signal b_w, c_w : signed(9 downto 0) := (others => '0');
    signal s_ctq  : std_logic_vector(15 downto 0) := (others => 'X');
    signal t_ca   : unsigned(8 downto 0);
    signal t_cj   : unsigned(4 downto 0);
    signal t_cl   : std_logic;
    signal m_bk, b_bk, s_nt : std_logic;
    signal s_wd, s_m6, s_m8 : std_logic := '0';                      -- night with a margin of 32, 16, 8 units
    signal m_s, m_c : signed(13 downto 0) := (others => '0');
    signal m_oa   : signed(13 downto 0) := (others => '0');
    signal m_ob   : unsigned(6 downto 0) := (others => '0');
    type t_op is record e, p, f, one, hi, sub : std_logic; end record;
    constant C_NOP : t_op := (others => '0');
    signal o0, o1, o2 : t_op := C_NOP;
    signal m_pa   : signed(16 downto 0) := (others => '0');
    signal m_pb   : signed(17 downto 0) := (others => '0');
    signal m_mp   : signed(20 downto 0) := (others => '0');
    signal m_al   : signed(18 downto 0);
    signal m_e, m_p : signed(18 downto 0) := (others => '0');
    signal m_tp   : signed(13 downto 0) := (others => '0');
    signal m_te   : signed(14 downto 0) := (others => '0');
    signal c_ln, c_ll, c_rm : unsigned(8 downto 0) := (others => '0');
    signal c_ng, c_h1, c_h2, c_l3, c_di, c_sk : std_logic := '0';
    signal m_v    : signed(13 downto 0) := (others => '0');
    signal m_w1, m_w2, m_w3 : signed(11 downto 0) := (others => '0');
    signal m_d1, m_d2, m_d3 : signed(17 downto 0) := (others => '0');
    signal m_r    : signed(14 downto 0) := (others => '0');
    signal m_lc, m_ls, m_z : signed(7 downto 0) := (others => '0');
    signal m_l1, m_l2 : unsigned(1 downto 0) := "00";

    -- the search
    signal q_s    : std_logic_vector(8 downto 1) := (others => '0');
    signal q_fr, q_rdy, q_t, q_ld : std_logic := '0';
    signal q_d1, q_d2, q_d3, q_s1, q_s2, q_s3 : signed(17 downto 0) := (others => '0');
    signal q_a1, q_a2, q_a3 : signed(17 downto 0);
    signal q_w, q_sw, q_aw : signed(9 downto 0) := (others => '0');
    signal q_tk, q_u1, q_u2, q_u3 : std_logic := '0';
    signal q_ll   : unsigned(8 downto 0) := (others => '0');
    signal q_n    : unsigned(3 downto 0) := (others => '0');
    signal q_l1, q_l2 : unsigned(1 downto 0) := "00";
    signal q_l3, q_l4, a_l4, b_l4   : std_logic := '0';

    -- the walk
    signal a_v, a_stp, a_go, a_hz, a_bub, a_in, a_end : std_logic := '0';
    signal a_d1, a_d2, a_d3 : signed(17 downto 0) := (others => '0');
    signal a_d4   : signed(17 downto 0);
    signal a_w1, a_w2, a_w3 : signed(11 downto 0) := (others => '0');
    signal a_w    : signed(9 downto 0) := (others => '0');
    signal a_ll   : unsigned(8 downto 0) := (others => '0');
    signal a_n    : unsigned(3 downto 0) := (others => '0');
    signal a_l1, a_l2 : unsigned(1 downto 0) := "00";
    signal a_l3   : std_logic := '0';
    signal a_ls   : std_logic_vector(3 downto 1) := (others => '0');

    -- eight pixels a clock, four samples (stages 1 .. 5)
    signal b_v    : std_logic_vector(4 downto 1) := (others => '0');
    signal b_a1, b_a2, b_a3, b_a4 : unsigned(7 downto 0) := (others => '0');
    signal b1_1, b1_2, b1_3, b1_4 : signed(9 downto 0) := (others => '0');
    signal b1_s   : std_logic := '0';
    type t_h10 is array (0 to 1) of signed(9 downto 0);              -- one for pixels 0 and 2, one for 4 and 6
    type t_h8  is array (0 to 1) of signed(7 downto 0);
    type t_h2  is array (0 to 1) of natural range 0 to 3;
    signal b2_1, b2_2, b2_3, b3_d : t_h10 := (others => (others => '0'));
    signal b2_w1, b2_w2, b2_w3 : signed(7 downto 0) := (others => '0');
    signal b3_w   : t_h8 := (others => (others => '0'));             -- slope a pixel, 1/32
    signal b3_l, b4_l : t_h2 := (others => 0);
    signal b3_n, b4_n : unsigned(3 downto 0) := (others => '0');
    signal b_l1, b_l2 : unsigned(1 downto 0) := "00";
    signal b_l3   : std_logic := '0';
    type t_ln is array (0 to 3) of std_logic_vector(15 downto 0);
    signal r_qa, r_qb : t_ln := (others => (others => 'X'));
    signal b_raa, b_rab : unsigned(7 downto 0);
    signal b_waa, b_wab : unsigned(7 downto 0) := (others => '0');
    signal b_wea, b_web, b_clr : std_logic := '0';
    signal s_clr  : std_logic := '0';                                -- vertical blanking: all of both banks is cleared
    signal s_rw   : unsigned(7 downto 0) := (others => '0');         -- the word at t5, less 1

    -- the ground
    signal h_y    : unsigned(13 downto 0) := (others => '0');        -- the shown line's middle, 1/8 units
    signal h_h    : unsigned(15 downto 0) := (others => '0');        -- 1.5 units above the hill's line here, 1/32 units
    signal h_tk   : std_logic := '0';
    signal h_df   : signed(16 downto 0) := (others => '0');
    signal h_k    : unsigned(3 downto 0) := (others => '0');         -- green 0 .. 15
    signal h_sh   : unsigned(4 downto 0) := (others => '0');         -- the edge's shadow, 0 .. 25
    signal h_dy   : unsigned(4 downto 0) := (others => '0');
    signal h_dx   : unsigned(4 downto 0) := (others => '0');
    signal h_g1, h_g2, h_g3 : unsigned(6 downto 0) := (others => '0');
    signal h_ba : unsigned(10 downto 0) := (others => '0');
    signal h_na, h_nb : unsigned(4 downto 0) := (others => '0');
    signal h_tx   : unsigned(3 downto 0) := (others => '0');
    signal h_gr   : std_logic := '0';
    signal h_rn   : std_logic_vector(16 downto 0) := (0 => '1', others => '0');

    -- shadows
    signal d_xc, d6_xc, d7_xc : unsigned(2 downto 0) := (others => '0');
    signal d_c, d_wc, d_wc2 : unsigned(7 downto 0) := (others => '0');
    signal d_cl   : unsigned(2 downto 0) := (others => '0');
    signal d_cr   : unsigned(1 downto 0) := (others => '0');
    signal d_vn   : unsigned(1 downto 0) := (others => '0');
    signal d_ra   : unsigned(7 downto 0);
    signal d_h0, d_h1 : std_logic;
    signal d_p6, d_p7, d_we0, d_we1 : std_logic := '0';
    signal d_wd   : std_logic_vector(7 downto 0) := (others => '0');
    signal d_tl, d_tr, d_bl, d_br : std_logic_vector(7 downto 0) := (others => '0');
    signal d_fx, d_fx9, d_fx10, d_fy : unsigned(2 downto 0) := (others => '0');
    signal d9_tl, d9_tr, d9_bl, d9_br : unsigned(3 downto 0) := (others => '0');
    signal d10_l, d10_r : unsigned(4 downto 0) := (others => '0');
    signal d11_s  : unsigned(4 downto 0) := (others => '0');

    -- a pixel
    signal e7_t, e7_b, e8_e, e8_t, e9_t : unsigned(3 downto 0) := (others => '0');
    signal e7_d, e8_d, e9_d : unsigned(5 downto 0) := (others => '0');
    signal e7_l, e8_l : unsigned(1 downto 0) := "00";
    signal e_sl   : std_logic_vector(7 downto 0) := (others => '0');
    signal e6_c, e6_n : std_logic_vector(15 downto 0) := (others => '0');
    signal e6_b   : std_logic := '0';
    signal e8_xk, e8_zk : unsigned(3 downto 0) := (others => '0');
    signal e8_xc, e8_xh, e8_zc, e8_zg, e9_xc, e9_xh, e9_zc : std_logic := '0';
    signal e8_q, e9_q : unsigned(3 downto 0) := (others => '0');
    signal e10_q, e11_q : unsigned(5 downto 0) := (others => '0');
    signal e8_rm, e8_gl, e8_dn, e9_dn : std_logic := '0';
    signal e10_xy, e11_xy, e12_xy : unsigned(9 downto 0) := (others => '0');
    signal e9_xy, e9_zy : unsigned(9 downto 0);
    signal e9_xc1, e9_zc1 : signed(8 downto 0);
    signal s_cxq, s_czq : std_logic_vector(15 downto 0) := (others => 'X');
    signal s_cqq  : std_logic_vector(7 downto 0) := (others => 'X');
    signal e9_tq  : std_logic := '0';
    signal e_v    : std_logic;
    signal e10_xc1, e10_zc1, e11_xc1, e12_xc1 : signed(8 downto 0) := (others => '0');
    signal e10_zy : unsigned(9 downto 0) := (others => '0');
    signal e11_dy : signed(10 downto 0) := (others => '0');
    signal e11_dc : signed(9 downto 0) := (others => '0');
    signal e12_py : signed(16 downto 0) := (others => '0');
    signal e12_pc : signed(15 downto 0) := (others => '0');
    signal e13_y  : unsigned(9 downto 0) := (others => '0');
    signal e13_c  : signed(8 downto 0) := (others => '0');
    signal e8_od, e9_od : std_logic := '0';
    signal e8_c, e9_c : unsigned(1 downto 0) := "00";                -- the gain's kind: 0 the ground, 1 a dancer with the scene in her, 2 coloured paper, 3 as it is
    signal e10_g, e11_g, e12_g, e13_g : unsigned(6 downto 0) := (others => '0');
    signal e12_s  : unsigned(5 downto 0) := (others => '0');
    signal e14_ya : signed(13 downto 0) := (others => '0');
    signal e14_ca : signed(12 downto 0) := (others => '0');
    signal e14_yb : signed(14 downto 0) := (others => '0');
    signal e14_cb : signed(13 downto 0) := (others => '0');
    signal e15_y  : unsigned(10 downto 0) := (others => '0');
    signal e15_c  : signed(9 downto 0) := (others => '0');           -- the colour's part, Cb or Cr

    -- output
    signal s_ey   : unsigned(10 downto 0) := (others => '0');        -- the engine's light, white 703, not yet cut there
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_oc0, s_oc1, s_oc2, s_oc3, s_oc4, s_ocf, s_och : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;

begin
    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            -- the glow's room round every piece at night: 32 units; 16 with a second row or at SD; 8 with both, for there is no more time
            s_wd <= s_nt and not s_sw(2) and not s_vc(1);
            s_m6 <= s_nt and (s_sw(2) xor s_vc(1));
            s_m8 <= s_nt and s_sw(2) and s_vc(1);
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4      => s_vc <= "11"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);  s_cwm <= "011"; s_cws <= "011"; n_tl <= to_unsigned(7, 5);     -- 480
                when 8 | 12     => s_vc <= "10"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);  s_cwm <= "011"; s_cws <= "011"; n_tl <= to_unsigned(7, 5);     -- 576
                when 5 | 6 | 14 => s_vc <= "01"; s_vstep <= "011"; s_wm1 <= to_unsigned(1279, 11); s_cwm <= "101"; s_cws <= "101"; n_tl <= to_unsigned(15, 5);   -- 720p
                when others     => s_vc <= "00"; s_vstep <= "010"; s_wm1 <= to_unsigned(1919, 11); s_cwm <= "111"; s_cws <= "110"; n_tl <= to_unsigned(18, 5);   -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is                                -- units a line of a field; the shadow cells' lines
                when 0          => s_lst <= to_unsigned(36, 6); s_chm <= "001"; s_chs <= "01";
                when 4          => s_lst <= to_unsigned(18, 6); s_chm <= "011"; s_chs <= "10";
                when 8          => s_lst <= to_unsigned(30, 6); s_chm <= "001"; s_chs <= "00";
                when 12         => s_lst <= to_unsigned(15, 6); s_chm <= "011"; s_chs <= "00";
                when 5 | 6 | 14 => s_lst <= to_unsigned(12, 6); s_chm <= "101"; s_chs <= "11";
                when 1 | 2 | 10 => s_lst <= to_unsigned(16, 6); s_chm <= "011"; s_chs <= "01";
                when others     => s_lst <= to_unsigned(8, 6);  s_chm <= "111"; s_chs <= "10";
            end case;
            case to_integer(unsigned(s_tid)) is                                -- fields a second: 60, 50, 30, 25, 24
                when 1 | 5 | 8 | 12 => s_ds <= to_unsigned(252, 10); s_slow <= '0';
                when 7 | 13 | 15    => s_ds <= to_unsigned(420, 10); s_slow <= '1';
                when 11             => s_ds <= to_unsigned(504, 10); s_slow <= '1';
                when 3 | 9          => s_ds <= to_unsigned(525, 10); s_slow <= '1';
                when others         => s_ds <= to_unsigned(210, 10); s_slow <= '0';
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
            -- the three phases at the line's start (1024 a period; the map's row count is the height)
            v_y  := resize(h_y(13 downto 2), 12) + resize(h_y(13 downto 4), 12);
            o_ra <= shift_right(v_y, 2) + s_fc(11 downto 0);
            o_rb <= not shift_right(v_y, 1) - s_fc(11 downto 0);
            o_rc <= shift_right(v_y, 1) + s_fc(12 downto 1);

            if g_go = '1' then
                o_ph <= "00";
            else
                o_ph <= o_ph + 1;
            end if;
            if g_avid = '0' then
                o_vx <= "0000" & (8 downto 5 => s_vc(1)) & "00000";      -- (SD begins at unit 240)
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
    -- The live picture is short of the engine's end by nothing: light and avid at t5, colour at t3 (so it is two pixels ahead), syncs at t2.
    -- s_px = the pixel's number is odd; right from two pixels before the line on, where the first colours are.
    ---------------------------------------------------------------------------
    s_px  <= not s_par and not g_go;
    s_lvq <= std_logic_vector(s5_y) & s3_u & s3_v & s_av(5) & s_px & s2_vs & s2_hs;

    p_syn2 : process(clk)
    begin
        if rising_edge(clk) then
            s_par <= s_px;
        end if;
    end process;

    p_syn : process(clk)
    begin
        if rising_edge(clk) then
            -- the syncs wait 17 clocks: 16 in a ring of block RAM (written at y_w, read at the place after it), one behind it
            y_w <= y_w + 1;
            r_sy(to_integer(y_w)) <= s2_vs & s2_hs;
            y_q <= r_sy(to_integer(y_w + 1));
            y_o <= y_q;
            p_av(C_LAT - 1 downto C_P - 3) <= p_av(C_LAT - 2 downto C_P - 4);
        end if;
    end process;
    p_av(C_P - 4) <= s_lvq(3);

    ---------------------------------------------------------------------------
    -- Camera strength: light + (paper - light) (64 - K6) / 64, colour x K6 / 64. One multiplier for the colours: Cb of the even pixel, Cr of the odd
    -- one, both held for a pair (2k - 1, 2k).
    ---------------------------------------------------------------------------
    p_cam : process(clk)
        variable v_y : signed(17 downto 0);
        variable v_c : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            -- C_P - 3
            l0_y <= unsigned(s_lvq(31 downto 22));
            if s_lvq(2) = '0' then
                l0_c <= signed(s_lvq(21 downto 13));
            else
                l0_c <= signed(s_lvq(12 downto 4));
            end if;
            -- C_P - 2
            l1_y  <= l0_y;
            l1_d  <= f_s(s_ow) - f_s(l0_y);
            l1_ca <= f_mul(l0_k, s_cam(2 downto 0));
            l1_cb <= f_mul(l0_k, s_cam(6 downto 3));
            -- C_P - 1
            l2_y  <= l1_y;
            l2_pa <= f_mul(l1_d, s_nc(2 downto 0));
            l2_pb <= f_mul(l1_d, s_nc(6 downto 3));
            v_c   := resize(l1_ca, 16) + shift_left(resize(l1_cb, 16), 3);
            l2_c  <= v_c(14 downto 6);
            -- C_P
            v_y  := resize(l2_pa, 18) + shift_left(resize(l2_pb, 18), 3);
            l_y  <= unsigned(signed(l2_y) + v_y(15 downto 6));
            l3_c <= l_c;
            l_c  <= l2_c;                                        -- Cb at the even pixels, Cr at the odd ones
            if p_av(C_P - 3) = '0' then                          -- (its colour is no longer inside the line)
                l_c <= l3_c;
            end if;
        end if;
    end process;
    -- (no more than 240 of 256 to either side: with the gain that follows the rest would turn over)
    l0_k <= l0_c(8 downto 5) & ((l0_c(4) or (l0_c(8) and not (l0_c(7) or l0_c(6) or l0_c(5)))) and not (not l0_c(8) and l0_c(7) and l0_c(6) and l0_c(5))) & l0_c(3 downto 0);

    ---------------------------------------------------------------------------
    -- The processor. Four clocks an instruction: address of the instruction, instruction, address of the number, number; it is used in the
    -- first clock of the next one, which waits while a multiplication (32) or a shift (2 a place) runs. Starts over at every field start.
    -- Its RAM is free in the clocks c_ph = 1 and 3: there p_jnt reads the table.
    ---------------------------------------------------------------------------
    p_rpm : process(clk)
    begin
        if rising_edge(clk) then
            if c_we = '1' or w_tab = '1' then
                r_pm(to_integer(c_wa)) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_pmq <= r_pm(to_integer(c_ra));
        end if;
    end process;

    c_ad(C_PMA - 1 downto 2) <= unsigned(c_ir(C_PMA - 1 downto 2));
    c_ad(1) <= c_ir(1) or (c_ir(11) and c_xr(1));
    c_ad(0) <= c_ir(0) or (c_ir(10) and c_xr(0));
    c_ra    <= '1' & j_n & unsigned(s_rtq(15 downto 11)) when j_rq = '1' and c_ph(0) = '1' else
               c_ad when c_ph(1) = '1' else c_pc;
    c_wa    <= c_tp when w_tab = '1' else c_ad;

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
                when 8      => c_in <= std_logic_vector(c_sn(12 downto 0)) & "000";
                when 9      => c_in <= (others => j_act);
                when 10     => c_in <= x"000" & "00" & s_vc;
                when 11     => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 12     => c_in <= "00000" & std_logic_vector(s_ds) & '0';
                when 13     => c_in <= (others => s_sw(0));
                when others => c_in <= (others => '-');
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
                        c_ir <= s_pmq;
                        c_pc <= c_pc + 1;
                    when 2 =>
                        if (not c_ir(15) and c_ir(9) and c_ir(3) and not c_ir(2) and not c_ir(1) and not c_ir(0) and c_sq) = '0' then      -- (a sine that is still on its way)
                            c_ph <= "11";
                            c_we <= c_ir(15) and not c_ir(14) and not c_ir(9);
                            c_ow <= c_ir(15) and not c_ir(14) and c_ir(9);
                        end if;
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
    w_ang <= c_ow and c_ir(8) and c_ir(3);
    w_ptr <= c_ow and c_ir(8) and c_ir(2);
    w_tab <= c_ow and c_ir(8) and c_ir(1);
    w_cam <= c_ow and c_ir(7) and c_ir(3);
    w_nc  <= c_ow and c_ir(7) and c_ir(2);
    w_fc  <= c_ow and c_ir(7) and c_ir(1);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x   = '1' then c_xr  <= std_logic_vector(c_a(1 downto 0)); end if;
            if w_cam = '1' then s_cam <= unsigned(c_a(15 downto 9)); end if;
            if w_nc  = '1' then s_nc  <= unsigned(c_a(15 downto 9)); end if;
            if w_fc  = '1' then s_fc  <= unsigned(c_a(12 downto 0)); end if;
            if w_ptr = '1' then
                c_tp <= unsigned(c_a(9 downto 0));
            elsif w_tab = '1' then
                c_tp <= c_tp + 1;
            end if;

            -- a sine it asks for goes through p_math's table whenever that has a clock to spare
            if w_ang = '1' then
                c_sq <= '1';
                c_sp <= '1';
            end if;
            if m_ce = '1' then
                c_sr <= c_sr(3 downto 1) & '0';
                if c_sp = '1' and p(2) = '0' and p(3) = '0' then
                    c_sp    <= '0';
                    c_sr(1) <= '1';
                end if;
                if c_sr(4) = '1' then
                    c_sn <= t_sn;
                    c_sq <= '0';
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The joints, in vertical blanking. A step (a word of r_rt): the table's word (15 .. 11), the joint (10 .. 6; 31 = the word is where x starts,
    -- 30 = where y starts, 29 = the dancer is done), the bone's length (5 .. 2), begin at the hips again (1), keep this joint (0).
    ---------------------------------------------------------------------------
    j_bk  <= not (j_n(3) and (j_n(2) or j_n(1)));
    j_mir <= s_sw(0) and (j_n(0) xor j_bk);                      -- S7: every second dancer the other way round
    j_wa  <= j_b + unsigned(s_rtq(10 downto 6));
    j_we  <= p(18) and j_act and s_rtq(0);
    j_go  <= '1' when j_rq = '1' and c_ph(0) = '1' and s_rtq(10 downto 9) /= "11" else '0';

    p_rjn : process(clk)
        variable v_u : std_logic;
    begin
        if rising_edge(clk) then
            v_u := '0';
            if m_s(13 downto 11) = "000" or m_s(13 downto 11) = "111" then v_u := '1'; end if;
            if s_rtq(10 downto 6) = "00100" then v_u := '0'; end if;                 -- (not the skirt)
            if j_we = '1' then
                r_jx(to_integer(j_wa)) <= std_logic_vector(m_e(18 downto 3));
                r_jy(to_integer(j_wa)) <= std_logic_vector(m_p(17 downto 3)) & v_u;
                r_jt(to_integer(j_wa)) <= t_th;
            end if;
            if n_adv = '1' then
                s_jyq <= r_jy(to_integer(n_ja));
            end if;
            if m_ce = '1' then
                s_jxq <= r_jx(to_integer(m_xa));
                s_jtq <= r_jt(to_integer(m_xa));
            end if;
        end if;
    end process;

    p_jnt : process(clk)
        variable v_m : std_logic;
    begin
        if rising_edge(clk) then
            j_rdy <= '0';
            if w_ang = '1' then
                t_th <= std_logic_vector(c_a(15 downto 0));
            end if;
            if s_fld = '1' then
                j_act <= '1';
                j_st  <= "000";
                j_n   <= to_unsigned(5, 4);
                j_b   <= (others => '0');
                j_pc  <= (others => '0');
                j_rq  <= '0';
            elsif j_act = '1' then
                case to_integer(j_st) is
                    when 0 => j_st <= "001";                                        -- (the step is read)
                    when 1 =>
                        if s_rtq(10 downto 6) = "11101" then
                            j_n  <= j_n + 1;
                            j_b  <= j_b + 23;
                            j_pc <= (others => '0');
                            j_st <= "000";
                            if j_n = 15 then
                                j_act <= '0';
                                j_rdy <= '1';
                            end if;
                        else
                            j_rq <= '1';
                            j_st <= "010";
                        end if;
                    when 2 =>
                        if c_ph(0) = '1' then
                            j_rq <= '0';
                            j_st <= "011";
                        end if;
                    when 3 =>
                        v_m := '0';
                        if j_mir = '1' and unsigned(s_rtq(15 downto 11)) < 25 then v_m := '1'; end if;
                        t_th <= s_pmq xor (15 downto 0 => v_m);
                        j_st <= "100";
                        if s_rtq(10 downto 9) = "11" then
                            if s_rtq(6) = '1' then j_x0 <= signed(s_pmq); else j_y0 <= signed(s_pmq); end if;
                            j_pc <= j_pc + 1;
                            j_st <= "000";
                        end if;
                    when others =>
                        if p(18) = '1' then
                            j_pc <= j_pc + 1;
                            j_st <= "000";
                        end if;
                end case;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The painter's lines, and the scan of the joints. A line is painted while the one before it is shown; the first two after the joints are ready.
    -- What is not done when its own line begins is dropped: the front dancers come last, so the back row stops early when time gets short.
    ---------------------------------------------------------------------------
    n_mt  <= '1' when n_run = '0' and n_vc = '0' and n_vd = '0' and n_ve = '0' and n_hs = '0' and n_hd = '0' and unsigned(p) = 0 and q_idl = '1'
             and a_v = '0' and unsigned(b_v) = 0 else '0';
    n_adv <= '1' when (n_hs = '0' and n_hd = '0') or (m_acc = '1' and (n_hs = '0' or n_hd = '0')) else '0';

    p_scan : process(clk)
        variable v_fin, v_kil, v_c1, v_c2, v_b : std_logic;
        variable v_a  : unsigned(15 downto 0);
        variable v_r, v_x : unsigned(7 downto 0);
        variable v_kc, v_nc : unsigned(3 downto 0);
        variable v_nk : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            s_le  <= s_av(9) and not s_av(8);           -- (after the last word has been cleared)
            n_mq  <= n_mt and n_bsy;
            n_tc  <= n_tc + 1;

            -- the joint in D
            v_kc := n_dkc;
            v_b  := not (n_dn(3) and (n_dn(2) or n_dn(1)));
            v_r  := f_rom(C_SCR, v_b & v_kc, 8) + (s_wd & s_m6 & s_m8 & '0' & not s_nt & '0');
            v_a  := unsigned((n_ddy xor (15 downto 0 => n_ddy(15))) + signed(std_logic_vector'("0" & n_ddy(15))));
            v_x  := v_r;
            if n_ecl = '1' then v_x := '0' & v_r(7 downto 1); end if;
            -- both ends of a piece on the same side of the line, and further than it is thick
            v_c1 := n_efr;
            if n_eay(11 downto 3) >= v_x then v_c1 := '1'; end if;
            v_c2 := '0';
            if v_a(15 downto 12) /= 0 or v_a(11 downto 3) >= v_x then v_c2 := '1'; end if;

            if m_acc = '1' then
                n_hs <= '0';
            end if;
            if n_adv = '1' then
                n_vc <= n_run;
                if n_run = '1' then
                    n_ja <= n_ja + 1;
                    if n_ja = 252 then n_run <= '0'; end if;
                end if;
                -- D
                n_vd <= n_vc;
                n_ddy <= signed(resize(n_y, 16)) - resize(signed(s_jyq(15 downto 1)), 16);
                n_dcl <= s_jyq(0);
                if n_vc = '1' then
                    v_nk := n_dk + 1;
                    if n_dk = 22 then
                        v_nk := (others => '0');
                        n_dn <= n_dn + 1;
                    end if;
                    n_dk  <= v_nk;
                    v_nc  := f_kc(v_nk);
                    n_dkc <= v_nc;
                    n_dst <= '0';
                    if (v_nc(3) = '0' and v_nc /= 0 and v_nc /= 3 and v_nc /= 5) or v_nc = 8 or v_nk = 9 or (v_nc(3 downto 2) = "11" and v_nc(1 downto 0) /= "11") then
                        n_dst <= '1';
                    end if;
                end if;
                -- E
                n_ve  <= n_vd;
                n_eay <= v_a(11 downto 0);
                n_esg <= n_ddy(15);
                n_efr <= '0';
                if v_a(15 downto 12) /= 0 then n_efr <= '1'; end if;
                n_ecl <= n_dcl;
                n_er  <= v_r;
                n_ekc <= v_kc;
                n_en  <= n_dn;
                n_est <= n_dst;
                n_edi <= '1';
                if v_kc = 4 or v_kc = 5 or v_kc = 10 then n_edi <= '0'; end if;
                if n_vd = '1' then
                    n_ea <= n_ea + 1;
                end if;
                -- F
                n_hs  <= n_ve and n_est and not (v_c1 and v_c2 and not (n_esg xor n_ddy(15)));
                n_hd  <= '0';
                if n_eay(11 downto 3) < n_er then
                    n_hd <= n_ve and n_edi and not n_efr;
                end if;
                n_fay <= n_eay;
                n_fsg <= n_esg;
                n_fkc <= n_ekc;
                n_fn  <= n_en;
                n_fa  <= n_ea;
            end if;
            -- late: on to the front row
            if n_tc(10 downto 6) >= n_tl and n_skd = '0' and n_bsy = '1' then
                n_skd <= '1';
                if v_b = '1' then
                    n_ja <= to_unsigned(115, 8);
                    n_ea <= to_unsigned(114, 8);
                    n_dk <= to_unsigned(22, 5);
                    n_dkc <= to_unsigned(15, 4);
                    n_dn <= to_unsigned(9, 4);
                    n_vc <= '0'; n_vd <= '0'; n_ve <= '0';
                    n_run <= '1';
                end if;
            end if;
            if n_kil = '1' then
                n_run <= '0'; n_vc <= '0'; n_vd <= '0'; n_ve <= '0'; n_hs <= '0'; n_hd <= '0';
            end if;

            -- the lines
            v_kil := g_go and (n_bsy or n_pend(1) or n_pend(0)) and not (n_pl xor s_ln(0));
            v_fin := v_kil or (n_bsy and n_mq);
            n_kil <= '0';
            if s_fld = '1' then
                n_bsy  <= '0';
                n_pend <= "00";
                n_kil  <= '1';
            elsif j_rdy = '1' then
                n_pend <= "10";
                n_pl   <= '0';
                n_y    <= resize(s_lst(5 downto 1), 14);
            else
                n_kil <= v_kil;
                if v_fin = '1' then
                    n_bsy <= '0';
                    n_pl  <= not n_pl;
                    n_y   <= n_y + s_lst;
                end if;
                if s_le = '1' and v_fin = '0' then
                    n_pend <= n_pend + 1;
                elsif s_le = '0' and v_fin = '1' then
                    n_pend <= n_pend - 1;
                end if;
                if n_bsy = '0' and n_pend /= 0 and v_fin = '0' then
                    n_bsy <= '1';
                    n_run <= '1';
                    n_pb  <= n_pl;
                    n_tc  <= (others => '0');
                    n_skd <= not s_sw(2);
                    n_dk  <= to_unsigned(22, 5);
                    n_dkc <= to_unsigned(15, 4);
                    if s_sw(2) = '1' then
                        n_ja <= (others => '0');
                        n_ea <= (others => '1');
                        n_dn <= to_unsigned(4, 4);
                    else
                        n_ja <= to_unsigned(115, 8);
                        n_ea <= to_unsigned(114, 8);
                        n_dn <= to_unsigned(9, 4);
                    end if;
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The numbers of a piece or a disc on this line (the plan of the phases: top of the file). It stands still while its result can't be taken.
    ---------------------------------------------------------------------------
    s_nt  <= s_sw(3);
    m_bz  <= '1' when p(7 downto 1) /= "0000000" else '0';
    m_ce  <= not p(21) or q_rdy or j_act;
    m_acc <= (n_hs or n_hd) and not m_bz and m_ce and not j_act;
    m_xa  <= m_a when m_bz = '1' else n_ea;                      -- first the piece's far end, then its tip
    m_bk  <= not (m_n(3) and (m_n(2) or m_n(1)));

    -- far off the screen to the left, to the right
    w_ol <= '1' when s_jxq(15) = '1' and s_jxq(14 downto 10) /= "11111" else '0';
    w_or <= '0' when s_jxq(15) = '1' else
            s_jxq(14) when s_vc = "00" else
            s_jxq(14) or (s_jxq(13) and s_jxq(12)) when s_vc = "01" else
            s_jxq(14) or s_jxq(13) or (s_jxq(12) and s_jxq(11) and s_jxq(10));
    m_kil <= ((w_ol and (m_ol or m_di)) or (w_or and (m_or or m_di))) and not j_act;

    -- the sine table: a quarter, the rest by turning place and sign round; straight between two places
    t_sel <= (p(2) or p(3)) and not j_act;
    t_cos <= p(3);
    t_a   <= unsigned(s_jtq(15 downto 2)) when t_sel = '1' else unsigned(t_th(15 downto 2));
    t_q   <= (t_a(13) xor (t_a(12) and t_cos)) & (t_a(12) xor t_cos);
    t_ia  <= t_a(11 downto 4) xor (7 downto 0 => t_q(0));

    p_sin : process(clk)
        variable v_i : unsigned(8 downto 0);
        variable v_p : signed(8 downto 0);
    begin
        if rising_edge(clk) then
            if j_act = '1' then
                v_i := "011" & j_pc;
            elsif m_e(9) = '1' then
                v_i := unsigned(std_logic_vector'(s_nt & m_e(8) & (not m_e(8)) & std_logic_vector(m_e(7 downto 2))));
            else
                v_i := s_nt & "00" & unsigned(m_e(8 downto 3));
            end if;
            if m_ce = '1' then
                s_snq <= r_sn(to_integer(t_ia));
                s_rtq <= r_rt(to_integer(v_i));
                t1_f  <= t_a(3 downto 0) xor (3 downto 0 => t_q(0));
                t1_n  <= t_q(1);
                t2_v  <= unsigned(s_snq(15 downto 4)) xor (11 downto 0 => t1_n);
                t2_d  <= unsigned(s_snq(3 downto 0));
                t2_f  <= t1_f;
                t2_n  <= t1_n;
                v_p   := f_mul(f_s(t2_d), t2_f);
                t3_p  <= unsigned(v_p(7 downto 3)) xor (4 downto 0 => t2_n);
                t3_v  <= t2_v;
                t3_n  <= t2_n;
                t_sl  <= t3_v + unsigned(std_logic_vector'((6 downto 0 => t3_n) & std_logic_vector(t3_p)));       -- (never past +-4095)
                t_sh  <= t3_n;
            end if;
        end if;
    end process;

    t_sn <= signed(std_logic_vector'(t_sh & t_sh & std_logic_vector(t_sl)));

    t_ca <= "0110" & t_cj when j_act = '1' and t_cl = '0' else
            "01110" & unsigned(s_rtq(5 downto 2)) when j_act = '1' else
            (s_wd or s_m8) & (not (b_di or p(12))) & (p(7) or p(11)) & (s_wd or s_m6) & b_bk & b_kc;
    t_cj <= unsigned(std_logic_vector'((p(12) or p(13)) & j_bk & s_vc & (p(11) or p(13))));
    t_cl <= p(6) or p(8);

    m_al <= (resize(shift_right(m_mp, 2), 19) xor (18 downto 0 => o2.sub)) when o2.hi = '1' else (resize(shift_right(m_mp, 9), 19) xor (18 downto 0 => o2.sub));

    p_math : process(clk)
        variable v_a   : signed(13 downto 0);
        variable v_b   : unsigned(6 downto 0);
        variable v_dm  : signed(16 downto 0);
        variable v_t1, v_t2, v_n, v_h : std_logic;
        variable v_be, v_bp : signed(18 downto 0);
        variable v_bf  : signed(13 downto 0);
        variable v_va, v_vb : signed(13 downto 0);
        variable v_w   : signed(14 downto 0);
        variable v_p   : unsigned(14 downto 0);
        variable v_t   : signed(17 downto 0);
        variable v_k   : unsigned(8 downto 0);
        variable v_g   : signed(14 downto 0);
        variable v_q   : signed(17 downto 0);
        variable v_s7  : signed(7 downto 0);
        variable v_m, v_mk : std_logic;
    begin
        if rising_edge(clk) then
            if m_ce = '1' then
                v_m := not j_act;
                p    <= p(20 downto 1) & (m_acc or j_go);
                p(3) <= p(2) and not m_kil;

                -- phase 0
                if m_acc = '1' then
                    m_a  <= n_fa;
                    m_dy <= n_fay;
                    m_sg <= n_fsg;
                    m_kc <= n_fkc;
                    m_n  <= n_fn;
                    m_di <= not n_hs;
                    if n_hs = '1' and n_fkc = 4 then
                        m_hd <= signed(std_logic_vector'(n_esg & std_logic_vector(n_eay)));
                    end if;
                end if;
                -- 1: the far end; for the skirt it is the hem: its slope, and how much higher one corner is than the middle
                if p(1) = '1' then
                    m_ol <= w_ol;
                    m_or <= w_or;
                    v_dm := resize(f_s(m_dy), 17) + resize(signed(s_jxq), 17);
                    v_t1 := v_dm(16);
                    v_dm := resize(f_s(m_dy), 17) - resize(signed(s_jxq), 17);
                    v_t2 := v_dm(16);
                    if m_sg = '0' then
                        m_u1 <= v_t1; m_u2 <= v_t2;
                    else
                        m_u1 <= not v_t2; m_u2 <= not v_t1;
                    end if;
                    if m_kc = 4 then
                        m_hs <= signed(s_jtq(13 downto 0));
                    end if;
                end if;
                -- 5, 6: on
                if p(5) = '1' then
                    b_kc <= m_kc;
                    b_di <= m_di;
                    b_bk <= m_bk;
                    b_sk <= '0';
                    if m_kc = 4 then b_sk <= not m_di; end if;
                end if;
                if p(6) = '1' then
                    b_dy <= m_dy;
                    b_sg <= m_sg;
                    b_n  <= m_n;
                    b_u1 <= m_u1;
                    b_u2 <= m_u2;
                    b_w  <= signed(s_jxq(15 downto 6));
                    case s_vstep is
                        when "010"  => b_fu <= unsigned('0' & s_jxq(5 downto 0));
                        when "011"  => b_fu <= resize(unsigned(s_jxq(5 downto 0)), 7) + resize(unsigned(s_jxq(5 downto 1)), 7);
                        when others => b_fu <= unsigned(s_jxq(5 downto 0) & '0');
                    end case;
                end if;

                -- constants: 0 a disc's 1 / radius, low part / a piece's half width,  1 the high part / a disc's radius,  2 taper / the whole length,
                -- 3 the joints' numbers / a piece's length  (low 7 bits / high 9 bits)
                s_ctq <= r_ct(to_integer(t_ca));

                -- the operands
                v_a := (others => '0');
                if (v_m = '1' and b_di = '0' and (p(7) or p(8) or p(11) or p(12)) = '1') or (v_m = '0' and p(7) = '1') then v_a := v_a or m_s; end if;
                if (v_m = '1' and (p(9) = '1' or p(10) = '1' or (p(13) = '1' and b_di = '0'))) or (v_m = '0' and p(9) = '1') then v_a := v_a or m_c; end if;
                if v_m = '1' and b_di = '1' and (p(7) or p(8)) = '1' then v_a := v_a or signed(std_logic_vector'("00" & std_logic_vector(b_dy))); end if;
                if v_m = '1' and b_di = '1' and p(13) = '1' then v_a := v_a or signed(std_logic_vector'("00" & s_rtq(7 downto 0) & "0000")); end if;
                if v_m = '1' and c_di = '1' and p(14) = '1' then v_a := v_a or signed(std_logic_vector'("0000" & s_rtq(15 downto 8) & "00")); end if;
                if v_m = '1' and c_di = '0' and p(14) = '1' then v_a := v_a or m_e(16 downto 3); end if;
                if v_m = '0' and (p(11) or p(12) or p(13) or p(14)) = '1' then v_a := v_a or j_f; end if;
                m_oa <= v_a;
                v_b := unsigned(s_ctq(6 downto 0));
                if v_m = '1' then
                    if (p(8) = '1' and b_di = '0') or p(13) = '1' then v_b := b_fu; end if;
                    if p(9) = '1' or p(11) = '1' then v_b := b_dy(6 downto 0); end if;
                    if p(10) = '1' or p(12) = '1' then v_b := "00" & b_dy(11 downto 7); end if;
                    if p(14) = '1' and c_di = '1' then v_b := c_ln(6 downto 0); end if;
                end if;
                m_ob <= v_b;
                o0   <= C_NOP;
                if v_m = '1' then
                    o0.e   <= p(8) or (p(7) and b_di) or ((p(9) or p(10)) and not b_di);
                    o0.p   <= ((p(11) or p(12)) and not b_di) or p(13);
                    o0.one <= (p(8) and not b_di) or (p(7) and b_di) or p(11) or (p(13) and b_di);
                    o0.hi  <= p(10) or p(12) or (p(8) and b_di);
                    o0.sub <= (p(8) and not b_di) or ((p(9) or p(10)) and b_sg) or ((p(11) or p(12)) and not b_sg) or p(13);
                else
                    o0.f   <= p(7) or p(9);
                    o0.e   <= p(11) or p(12);
                    o0.p   <= p(13) or p(14);
                    o0.one <= ((p(7) or p(9)) and s_rtq(1)) or p(11) or p(13);
                    o0.hi  <= p(12) or p(14);
                end if;

                -- the multiplier, in two halves
                o1   <= o0;
                m_pa <= f_mul(m_oa, m_ob(2 downto 0));
                m_pb <= f_mul(m_oa, m_ob(6 downto 3));
                o2   <= o1;
                m_mp <= resize(m_pa, 21) + shift_left(resize(m_pb, 21), 3);

                -- the sums
                v_be := m_e;
                v_bp := m_p;
                if o2.one = '1' then
                    v_be := shift_left(resize(j_x0, 19), 3) and (18 downto 0 => j_act);
                    v_bp := shift_left(resize(j_y0, 19), 3) and (18 downto 0 => j_act);
                end if;
                if o2.e = '1' then m_e <= v_be + m_al; end if;
                if o2.p = '1' then m_p <= v_bp + m_al; end if;
                v_bf := j_g;
                if o2.one = '1' then v_bf := (others => '0'); end if;
                if o2.f = '1' then
                    j_f <= v_bf + resize(shift_right(m_mp, 8), 14);
                    j_g <= j_f;
                end if;

                -- sine and cosine of the piece; a disc has the slope w' instead, and no taper
                if p(6) = '1' then
                    m_s <= t_sn;
                    if m_di = '1' and v_m = '1' then m_s <= (others => '0'); end if;
                elsif p(12) = '1' and b_sk = '1' and v_m = '1' then
                    m_s <= m_hs;
                end if;
                if p(7) = '1' then
                    m_c <= t_sn;
                elsif p(13) = '1' and b_di = '1' and v_m = '1' then
                    m_c <= signed(std_logic_vector'("00" & s_rtq(7 downto 0) & "0000"));
                end if;
                if p(10) = '1' then
                    m_tp <= m_mp(20 downto 7);
                    if b_di = '1' then m_tp <= (others => '0'); end if;
                end if;
                if p(17) = '1' then
                    m_te <= m_mp(18 downto 4);
                end if;

                -- 12, 13: on
                if p(12) = '1' then
                    c_ln  <= unsigned(s_ctq(15 downto 7));                                   -- (+ 2, at night + 16)
                end if;
                if p(13) = '1' then
                    c_n   <= b_n;
                    c_w   <= b_w;
                    c_di  <= b_di;
                    c_sk  <= b_sk;
                    c_h1  <= b_sk and not b_u1;
                    c_h2  <= b_sk and not b_u2;
                    c_l3  <= b_di and b_sg;
                    c_ng  <= f_rom(C_NEG, b_kc, 1)(0) and not b_di;
                    c_rm  <= unsigned(s_ctq(15 downto 7));
                    if b_di = '1' then c_rm <= (others => '0'); end if;
                end if;

                if p(14) = '1' then
                    c_ll <= unsigned(s_ctq(15 downto 7));                                    -- (+ 4, + 18)
                    if c_di = '1' or c_sk = '1' then c_ll <= (others => '1'); end if;
                end if;

                -- the slopes: 13 the end's, 14 one side's, 15 the other's; one clock later times u
                v_h := (p(14) and c_h1) or (p(15) and c_h2);
                v_n := c_ng xor v_h;
                if p(13) = '1' then
                    v_va := m_s xor (13 downto 0 => m_s(13) and not b_sk);
                    v_vb := (others => '0');
                else
                    v_va := m_tp;
                    if v_h = '1' then v_va := shift_right(m_tp, 1); end if;
                    v_va := v_va xor (13 downto 0 => v_n);
                    v_vb := m_c xor (13 downto 0 => p(14));
                end if;
                m_v <= v_va + v_vb;
                case s_vstep is
                    when "010"  => v_w := resize(m_v, 15);
                    when "011"  =>                                                             -- x 1.5, with 8192 on it and 12288 off again
                        v_p := '0' & not m_v(13) & unsigned(m_v(12 downto 0));
                        v_p := v_p + shift_right(v_p, 1);
                        v_w := signed(std_logic_vector'(std_logic_vector(v_p(14 downto 12) + 5) & std_logic_vector(v_p(11 downto 0))));
                    when others => v_w := m_v & '0';
                end case;
                if p(14) = '1' then m_w3 <= v_w(14 downto 4) & '1'; end if;                    -- (never 0)
                if p(15) = '1' then m_w1 <= v_w(14 downto 4) & '1'; end if;
                if p(16) = '1' then m_w2 <= v_w(14 downto 4) & '1'; end if;

                -- 14: the end. E + length, or - E (it grows to the right); the hem; how far below a disc's top
                v_mk := '0';
                v_k  := c_ln;
                if c_sk = '1' then
                    v_t := resize((signed(std_logic_vector'((not m_hd(12)) & std_logic_vector(m_hd(11 downto 0) xor (11 downto 0 => not m_hd(12)))))) & "000", 18);
                elsif c_di = '1' then
                    v_t := resize(signed(std_logic_vector'('1' & std_logic_vector(not b_dy) & "000")), 18);
                else
                    v_mk := m_s(13);
                    v_t  := resize(m_e, 18) xor (17 downto 0 => m_s(13));
                end if;
                if v_mk = '1' then
                    v_k := "000" & s_wd & s_m6 & s_m8 & not s_nt & s_nt & '0';
                end if;
                if p(14) = '1' then
                    m_d3 <= signed(resize(v_k, 12) & "000000") + v_t;
                end if;

                -- 18 .. 20: the sides
                v_h := (p(18) and c_h1) or (p(19) and c_h2);
                v_g := m_te;
                if v_h = '1' then v_g := shift_right(m_te, 1); end if;
                v_g := v_g xor (14 downto 0 => c_ng xor v_h);
                m_r <= signed(std_logic_vector'("0" & std_logic_vector(c_rm(7 downto 0)) & "000000")) + v_g;
                v_q := resize(m_p, 18) xor (17 downto 0 => p(19));
                v_q := resize(m_r, 18) + v_q;
                if p(19) = '1' then m_d1 <= v_q; end if;
                if p(20) = '1' then m_d2 <= v_q; end if;

                -- the light from the top left on each side: 1/4 - .5 nx - .75 ny, in 1/64
                if c_di = '1' then
                    v_s7 := signed(std_logic_vector'("00" & std_logic_vector(m_e(9 downto 4)))) xor (7 downto 0 => not b_sg);
                else
                    v_s7 := m_s(13 downto 6);
                end if;
                if p(14) = '1' then
                    m_lc <= shift_right(m_c(13 downto 6), 1);
                    m_ls <= v_s7 - shift_right(v_s7, 2);
                end if;
                if p(15) = '1' or p(16) = '1' then                                             -- (a piece's other side faces the other way, a disc's only right to left)
                    m_z <= m_lc - (m_ls xor (7 downto 0 => c_di and p(16)));
                end if;
                if p(16) = '1' then
                    if m_z <= -37 then m_l1 <= "11"; elsif m_z <= -16 then m_l1 <= "10"; elsif m_z <= 5 then m_l1 <= "01"; else m_l1 <= "00"; end if;
                end if;
                if p(17) = '1' then
                    if m_z >= 37 then m_l2 <= "11"; elsif m_z >= 16 then m_l2 <= "10"; elsif m_z >= -5 then m_l2 <= "01"; else m_l2 <= "00"; end if;
                end if;
            end if;
            if n_kil = '1' or s_fld = '1' then
                p <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Where it begins: the last word whose first pixel still lies outside a side that is on its left. From the word of the tip (or 64 before it)
    -- 32, 16 .. 1 words on, whenever that is still outside. D has 6 bits below the point and a slope a pixel 9, so a word is just "add the slope".
    ---------------------------------------------------------------------------
    q_a1  <= q_d1 + q_s1;
    q_a2  <= q_d2 + q_s2;
    q_a3  <= q_d3 + q_s3;
    q_aw  <= q_w + q_sw;
    q_tk  <= not ((q_d1(17) and q_u1) or (q_d2(17) and q_u2) or (q_d3(17) and q_u3) or q_w(9)) when q_s(1) = '1' else
             (q_a1(17) and q_u1) or (q_a2(17) and q_u2) or (q_a3(17) and q_u3) or q_aw(9);
    q_rdy <= q_idl or q_fr;
    q_ld  <= p(21) and q_rdy and not j_act;
    q_t   <= q_s(8) and not a_v;

    p_find : process(clk)
    begin
        if rising_edge(clk) then
            q_fr <= q_s(7) and not a_v;
            if q_s(8) = '0' or q_t = '1' then
                q_s <= q_s(7 downto 1) & '0';
            end if;
            if q_ld = '1' then
                q_s(1) <= '1';
                q_d1 <= m_d1; q_d2 <= m_d2; q_d3 <= m_d3;
                q_s1 <= not (m_w1 & "000000"); q_s2 <= not (m_w2 & "000000"); q_s3 <= not (m_w3 & "000000");
                q_u1 <= not m_w1(11); q_u2 <= not m_w2(11); q_u3 <= not m_w3(11);
                q_w  <= c_w;
                q_sw <= "1111000000";
                q_ll <= c_ll;
                q_n  <= c_n;
                q_l1 <= m_l1; q_l2 <= m_l2; q_l3 <= c_l3; q_l4 <= c_sk;
            else
                if q_s(7 downto 1) /= "0000000" and q_tk = '1' then
                    q_d1 <= q_a1; q_d2 <= q_a2; q_d3 <= q_a3;
                    q_w  <= q_aw;
                end if;
                if q_s(6 downto 1) /= "000000" then
                    q_s1 <= shift_right(q_s1 xor (17 downto 0 => q_s(1)), 1);
                    q_s2 <= shift_right(q_s2 xor (17 downto 0 => q_s(1)), 1);
                    q_s3 <= shift_right(q_s3 xor (17 downto 0 => q_s(1)), 1);
                    q_sw <= '0' & q_sw(9 downto 1);
                    if q_s(1) = '1' then q_sw <= "0000100000"; end if;
                end if;
            end if;
            if q_ld = '1' then
                q_idl <= '0';
            elsif q_t = '1' then
                q_idl <= '1';
            end if;
            if n_kil = '1' then
                q_s   <= (others => '0');
                q_idl <= '1';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Word after word, up to the one in which a side on its right is behind (or the line ends). D belongs to pixel 4 of a word.
    ---------------------------------------------------------------------------
    a_d4  <= signed(std_logic_vector'("000" & std_logic_vector(a_ll) & "000000")) - a_d3;
    a_in  <= '1' when a_w(9) = '0' or a_w(8 downto 0) = "111111111" else '0';
    a_end <= '1' when a_w(9) = '0' and unsigned(a_w(8 downto 0)) >= resize(s_wm1(10 downto 3), 9) else '0';      -- (one word more than is shown: the last pixel's right neighbour)
    a_stp <= (a_d1(17) and a_w1(11)) or (a_d2(17) and a_w2(11)) or (a_d3(17) and a_w3(11)) or (a_d4(17) and not a_w3(11)) or a_end or not a_in;
    a_hz  <= '1' when (b_v(1) = '1' and b_a1 = unsigned(a_w(7 downto 0))) or (b_v(2) = '1' and b_a2 = unsigned(a_w(7 downto 0)))
                   or (b_v(3) = '1' and b_a3 = unsigned(a_w(7 downto 0))) else '0';       -- this word is just being worked on
    a_bub <= '1' when (s_av(5) = '1' or s_av(6) = '1') and s_x(2 downto 0) = 0 else '0';                     -- a gap for the clearing of a word that has been shown
    a_go  <= a_v and not a_hz and not a_bub;

    p_walk : process(clk)
        variable v_1, v_2, v_3 : std_logic;
        variable v_c  : signed(9 downto 0);
        variable v_w3 : signed(7 downto 0);
        type t_c is array (1 to 3) of signed(9 downto 0);
    begin
        if rising_edge(clk) then
            if q_t = '1' then
                a_v <= '1';
                a_d1 <= q_d1; a_d2 <= q_d2; a_d3 <= q_d3;
                a_w  <= q_w;
                a_w1 <= q_s1(11 downto 0); a_w2 <= q_s2(11 downto 0); a_w3 <= q_s3(11 downto 0);
                a_ll <= q_ll;
                a_n  <= q_n;
                a_l1 <= q_l1; a_l2 <= q_l2; a_l3 <= q_l3; a_l4 <= q_l4;
            elsif a_go = '1' then
                a_d1 <= a_d1 + a_w1;
                a_d2 <= a_d2 + a_w2;
                a_d3 <= a_d3 + a_w3;
                a_w  <= a_w + 1;
                a_v  <= not a_stp;
            end if;
            a_ls <= a_ls(2 downto 1) & q_t;
            if n_kil = '1' then
                a_v <= '0';
            end if;

            -- stage 1: at pixel 4, in 1/8 units; which of the two ends is nearer
            b_v  <= b_v(3 downto 1) & (a_go and a_in and (a_w(9) or not a_w(8)));
            b_a1 <= unsigned(a_w(7 downto 0)); b_a2 <= b_a1; b_a3 <= b_a2; b_a4 <= b_a3;
            b1_1 <= f_cl(a_d1);
            b1_2 <= f_cl(a_d2);
            b1_3 <= f_cl(a_d3);
            b1_4 <= f_cl(a_d4);
            b1_s <= '0';
            if a_d3(17 downto 6) > signed(std_logic_vector'("0000" & std_logic_vector(a_ll(8 downto 1)))) then
                b1_s <= '1';
            end if;
            -- stage 2: at pixels 2 and 6
            if b1_s = '1' then v_c := b1_4; else v_c := b1_3; end if;
            v_w3 := a_w3(11 downto 4) xor (7 downto 0 => b1_s);
            b2_w1 <= a_w1(11 downto 4); b2_w2 <= a_w2(11 downto 4); b2_w3 <= v_w3;
            b2_1(0) <= b1_1 - a_w1(11 downto 5); b2_1(1) <= b1_1 + a_w1(11 downto 5);
            b2_2(0) <= b1_2 - a_w2(11 downto 5); b2_2(1) <= b1_2 + a_w2(11 downto 5);
            b2_3(0) <= v_c - v_w3(7 downto 1);   b2_3(1) <= v_c + v_w3(7 downto 1);
            if a_ls(1) = '1' then
                b_l1 <= a_l1; b_l2 <= a_l2; b_l3 <= a_l3; b_l4 <= a_l4;
            end if;
            if a_ls(2) = '1' then
                b3_n <= a_n;
            end if;
            b4_n <= b3_n;
            -- stage 3: the nearest of the three lines, for pixels 0, 2 and for 4, 6
            for h in 0 to 1 loop
                v_1 := '0'; if b2_2(h) < b2_1(h) then v_1 := '1'; end if;
                v_2 := '0'; if b2_3(h) < b2_1(h) then v_2 := '1'; end if;
                v_3 := '0'; if b2_3(h) < b2_2(h) then v_3 := '1'; end if;
                if v_2 = '1' and v_3 = '1' then
                    b3_d(h) <= b2_3(h); b3_w(h) <= b2_w3;
                elsif v_1 = '1' then
                    b3_d(h) <= b2_2(h); b3_w(h) <= b2_w2;
                else
                    b3_d(h) <= b2_1(h); b3_w(h) <= b2_w1;
                end if;
                if v_2 = '1' and v_3 = '1' and (b_l3 or b_l4) = '1' then     -- (the light: a disc's top 3, the hem 0; a limb's end has that of its nearer side)
                    if b_l3 = '1' then b3_l(h) <= 3; else b3_l(h) <= 0; end if;
                elsif v_1 = '1' then
                    b3_l(h) <= to_integer(b_l2);
                else
                    b3_l(h) <= to_integer(b_l1);
                end if;
            end loop;
            b4_l <= b3_l;
        end if;
    end process;

    -- read and write places of the two banks: one is painted, the other shown and cleared
    b_raa <= b_a2 when n_pb = '0' else s_rw;
    b_rab <= b_a2 when n_pb = '1' else s_rw;

    p_lnw : process(clk)
        variable v_c : std_logic;
        variable v_n : unsigned(2 downto 0);
        variable v_l : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            -- the word whose samples are taken at t5, two pixels ahead; it is cleared when the next one comes
            if s_av(5) = '0' and s_av(12) = '0' and s_clr = '0' then
                s_rw <= (others => '1');
            elsif s_x(2 downto 0) = 4 then
                s_rw <= s_rw + 1;
            end if;
            v_n  := s_x(2 downto 0) + 3;
            v_l  := v_n(2 downto 1);
            if g_avid = '0' then v_l := "00"; elsif s_av(5) = '0' then v_l := "01"; end if;
            e_sl <= (others => '0');
            e_sl(to_integer(not n_pb & v_l)) <= '1';                                         -- (one wire a lane and bank)
            if s_fld = '1' then
                s_clr <= '1';
            elsif j_rdy = '1' then
                s_clr <= '0';
            end if;
            v_c := '0';
            if s_x(2 downto 0) = 4 then v_c := s_av(5) or s_av(10) or s_clr; end if;
            if n_pb = '0' and s_clr = '0' then b_waa <= b_a4; b_wea <= b_v(4); else b_waa <= s_rw; b_wea <= v_c; end if;
            if n_pb = '1' and s_clr = '0' then b_wab <= b_a4; b_web <= b_v(4); else b_wab <= s_rw; b_web <= v_c; end if;
        end if;
    end process;
    b_clr <= '1' when s_x(2 downto 0) = 4 and (s_av(5) = '1' or s_av(10) = '1' or s_clr = '1') else '0';

    g_lane : for i in 0 to 3 generate
        signal r_a, r_b : t_r16 := (others => (others => '0'));
        attribute no_rw_check of r_a : signal is true;
        attribute no_rw_check of r_b : signal is true;
        signal b4_v, b4_s, b4_e, b4_f : std_logic := '0';
        signal b4_d : unsigned(5 downto 0) := (others => '0');
        signal b4_o, b5_w : std_logic_vector(15 downto 0) := (others => '0');
    begin
        p_lane : process(clk)
            variable v_x, v_j : signed(9 downto 0);
            variable v_t  : unsigned(3 downto 0);
            variable v_od, v_ox : unsigned(5 downto 0);
            variable v_g, v_tk, v_m7, v_m6 : std_logic;
            variable v_o  : std_logic_vector(15 downto 0);
        begin
            if rising_edge(clk) then
                if b_wea = '1' then r_a(to_integer(b_waa)) <= b5_w; end if;
                if b_web = '1' then r_b(to_integer(b_wab)) <= b5_w; end if;
                r_qa(i) <= r_a(to_integer(b_raa));
                r_qb(i) <= r_b(to_integer(b_rab));
                if n_pb = '0' then v_o := r_qa(i); else v_o := r_qb(i); end if;
                b4_o <= v_o;
                b4_s <= '0'; if unsigned(v_o(15 downto 12)) = b3_n then b4_s <= '1'; end if;
                b4_e <= '0'; if v_o(15 downto 12) = "0000" then b4_e <= '1'; end if;
                b4_f <= s_nt and v_o(11);                                    -- (night: what is there lies inside its outline, and is someone else)
                if v_o(15 downto 12) = "0000" or unsigned(v_o(15 downto 12)) = b3_n then b4_f <= '0'; end if;
                -- 4: this pixel: two before that place, or on it
                v_j := (others => '0');
                if i mod 2 = 0 then v_j := resize(not b3_w(i / 2)(7 downto 1), 10); end if;
                v_x  := b3_d(i / 2) + v_j;
                b4_v <= not v_x(9);
                if s_nt = '0' then
                    b4_d <= unsigned(v_x(6 downto 1));
                    if v_x(8 downto 7) /= "00" then b4_d <= (others => '1'); end if;
                elsif s_wd = '0' then                                        -- (night: 31 | 32 = the outline; steps of half a unit)
                    b4_d <= unsigned(std_logic_vector'((v_x(7) xor (s_m8 and v_x(6))) & (v_x(6) xor s_m8) & std_logic_vector(v_x(5 downto 2))));
                    if v_x(8) = '1' or (s_m8 = '1' and v_x(7 downto 6) = "11") then b4_d <= (others => '1'); end if;
                else                                                         -- (half a unit up to 8 from the outline, 1 up to 16, 2 up to 32, on both sides alike)
                    v_m7 := v_x(7) xnor v_x(8);
                    v_m6 := v_x(6) xnor v_x(8);
                    b4_d(5) <= v_x(8);
                    b4_d(4) <= (v_m7 or v_m6) xnor v_x(8);
                    b4_d(3) <= (v_m7 or (not v_m6 and (v_x(5) xnor v_x(8)))) xnor v_x(8);
                    if v_m7 = '1' then b4_d(2 downto 0) <= unsigned(v_x(6 downto 4)); elsif v_m6 = '1' then b4_d(2 downto 0) <= unsigned(v_x(5 downto 3)); else b4_d(2 downto 0) <= unsigned(v_x(4 downto 2)); end if;
                end if;
                -- 5: into the word
                v_t  := unsigned(b4_o(15 downto 12));
                v_od := unsigned(b4_o(11 downto 6));
                v_ox := v_od xor (5 downto 0 => b4_f);
                v_g  := '0'; if b4_d > v_ox then v_g := '1'; end if;
                if s_nt = '0' then
                    v_tk := b4_v and (not b4_s or v_g);
                else
                    v_tk := b4_v and (b4_e or v_g or (not b4_s and (b4_d(5) or (b4_d(4) and b4_d(3)))));     -- (up to 4 units outside too: her line is never broken)
                end if;
                b5_w <= b4_o;
                if v_tk = '1' then
                    b5_w(15 downto 4) <= std_logic_vector(b4_n) & std_logic_vector(b4_d) & std_logic_vector(to_unsigned(b4_l(i / 2), 2));
                    if (b4_s = '0' and s_nt = '0') or b4_f = '1' then
                        b5_w(3 downto 0) <= std_logic_vector(v_t);
                    end if;
                end if;
                if b_clr = '1' then
                    b5_w <= (others => '0');
                end if;
            end if;
        end process;
    end generate;

    ---------------------------------------------------------------------------
    -- The ground: a hill's line (steps of 4 units along, slopes in 64s), darker away from the upper left, brush strokes, grain
    ---------------------------------------------------------------------------
    p_gnd : process(clk)
        variable v_x, v_y : signed(11 downto 0);
        variable v_a, v_b : unsigned(6 downto 0);
        variable v_z : unsigned(11 downto 0);
        variable v_c : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            if s_fld = '1' then
                h_y <= resize(s_lst(5 downto 1), 14);
            elsif s_le = '1' then
                h_y <= h_y + s_lst;
            end if;

            h_tk <= o_vx(3);
            if g_avid = '0' then
                if s_vc(1) = '1' then h_h <= to_unsigned(30372, 16); else h_h <= to_unsigned(29828, 16); end if;
            elsif o_vx(3) /= h_tk then
                h_h <= unsigned(signed(h_h) + signed(f_rom(C_HSL, o_vx(11 downto 7), 6)));
            end if;
            h_df <= signed('0' & h_y & "00") - signed('0' & h_h);
            if h_df(16) = '1' then
                h_k <= (others => '0');
            elsif h_df(15 downto 7) /= 0 then
                h_k <= (others => '1');
            else
                h_k <= unsigned(h_df(6 downto 3));
            end if;
            if h_df(16) = '1' or h_df(15 downto 5) = 0 or h_df(15 downto 5) >= 26 then
                h_sh <= (others => '0');
            else
                h_sh <= 26 - unsigned(h_df(9 downto 5));
            end if;

            v_x := f_s(o_vx(11 downto 1)) - 576;
            if v_x(11) = '1' then h_dx <= '0' & not unsigned(v_x(10 downto 7)); else h_dx <= '0' & unsigned(v_x(10 downto 7)); end if;
            v_y := f_s(h_y(13 downto 3)) - 162;
            if v_y(11) = '1' then h_dy <= not unsigned(v_y(10 downto 6)); else h_dy <= unsigned(v_y(10 downto 6)); end if;

            -- brush strokes: two waves of different pitch that lean a little
            v_z  := resize(h_y(13 downto 3), 12) + shift_left(resize(h_y(13 downto 3), 12), 1) + resize(o_vx(11 downto 4), 12);
            h_ba <= v_z(10 downto 0);
            h_na <= '0' & (h_ba(5 downto 2) xor (3 downto 0 => h_ba(6)));
            h_nb <= '0' & (h_ba(8 downto 5) xor (3 downto 0 => h_ba(9)));
            v_a  := resize(h_na, 7) + resize(h_nb, 7) + (h_gr & h_rn(7) & h_rn(12));
            h_tx <= "00" & v_a(4 downto 3);

            -- grain: the same for every field
            if s_fld = '1' then
                h_rn <= (0 => '1', others => '0');
            elsif g_avid = '1' then
                h_rn <= h_rn(15 downto 0) & (h_rn(16) xor h_rn(13));
            end if;
            h_gr <= h_rn(4);

            h_g1 <= to_unsigned(71, 7) - resize(h_dx, 7) - resize(h_dy, 7);
            v_c  := (h_g1 & '1') + (h_tx & h_rn(9));
            h_g2 <= v_c(7 downto 1);
            h_g3 <= h_g2 - h_sh;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Shadows: who is on top, and how surely, at one pixel of every cell of 8 x 8 units; read again 3 cells further right and down, straight between
    -- four cells. It falls on what lies behind the one who throws it.
    ---------------------------------------------------------------------------
    d_ra <= d_c - 2;
    d_h0 <= not d_cr(1);
    d_h1 <= d_cr(1) xor d_cr(0);

    p_shd : process(clk)
        variable v_w  : unsigned(5 downto 0);
        variable v_s  : unsigned(3 downto 0);
        variable v_m  : signed(7 downto 0);
        variable v_n  : signed(8 downto 0);
        variable v_t, v_b : std_logic_vector(7 downto 0);
        function f_th(c : std_logic_vector(7 downto 0); t : unsigned(3 downto 0)) return unsigned is
        begin
            if unsigned(c(7 downto 4)) > t then return unsigned(c(3 downto 0)); end if;
            return "0000";
        end function;
        function f_8(m, c : unsigned(2 downto 0)) return unsigned is               -- the place in a cell of 8, 6, 4 or 2, in eighths
        begin
            case m is
                when "111"  => return c;
                when "101"  => return f_rom((0, 1, 3, 4, 5, 7, 0, 0), c, 3);
                when "011"  => return c(1 downto 0) & '0';
                when others => return c(0) & "00";
            end case;
        end function;
    begin
        if rising_edge(clk) then
            -- the cell at t5
            if g_avid = '1' and s_av(5) = '0' then
                d_xc <= (others => '0');
                d_c  <= (others => '0');
            elsif d_xc = s_cwm then
                d_xc <= (others => '0');
                d_c  <= d_c + 1;
            else
                d_xc <= d_xc + 1;
            end if;
            if s_fld = '1' then
                d_cl <= (others => '0');
                d_cr <= (others => '0');
                d_vn <= (others => '0');
            elsif s_le = '1' then
                if d_cl = s_chm then
                    d_cl <= (others => '0');
                    d_cr <= d_cr + 1;
                    if d_vn /= 3 then d_vn <= d_vn + 1; end if;
                else
                    d_cl <= d_cl + 1;
                end if;
            end if;
            -- in
            d_p6 <= '0';
            if d_xc = s_cws and d_cl = s_chs and s_av(5) = '1' then
                d_p6 <= '1';
                d_wc <= d_c;
            end if;
            d_p7 <= d_p6;
            v_w  := e7_d - 8;
            v_s  := v_w(4 downto 1);
            if v_w(5) = '1' then v_s := "1111"; end if;
            if e7_t = 0 or e7_d < 8 then v_s := "0000"; end if;
            if e7_t(3) = '0' or e7_t(2 downto 1) = "00" then v_s := v_s - shift_right(v_s, 2); end if;
            d_wd <= std_logic_vector(e7_t) & std_logic_vector(v_s);
            d_we0 <= d_p7 and not d_cr(0);
            d_we1 <= d_p7 and d_cr(0);
            if d_we0 = '1' then r_d0(to_integer(d_cr(1) & d_wc)) <= d_wd; end if;
            if d_we1 = '1' then r_d1(to_integer(d_cr(1) & d_wc)) <= d_wd; end if;
            -- out
            s_d0q <= r_d0(to_integer(d_h0 & d_ra));
            s_d1q <= r_d1(to_integer(d_h1 & d_ra));
            d6_xc <= d_xc;
            d7_xc <= d6_xc;
            if d_cr(0) = '0' then v_t := s_d1q; v_b := s_d0q; else v_t := s_d0q; v_b := s_d1q; end if;
            if s_av(7) = '0' or d_vn /= 3 or s_nt = '1' then
                d_tl <= (others => '0'); d_tr <= (others => '0'); d_bl <= (others => '0'); d_br <= (others => '0');
            elsif d7_xc = 0 then
                d_tl <= d_tr; d_tr <= v_t;
                d_bl <= d_br; d_br <= v_b;
            end if;
            d_fx   <= f_8(s_cwm, d7_xc);
            d_fx9  <= d_fx;
            d_fx10 <= d_fx9;
            d_fy   <= f_8(s_chm, d_cl);
            d9_tl <= f_th(d_tl, e8_e); d9_tr <= f_th(d_tr, e8_e);
            d9_bl <= f_th(d_bl, e8_e); d9_br <= f_th(d_br, e8_e);
            v_m   := signed('0' & d9_tl & "000") + f_mul(f_s(d9_bl) - f_s(d9_tl), d_fy);
            d10_l <= unsigned(v_m(6 downto 2));
            v_m   := signed('0' & d9_tr & "000") + f_mul(f_s(d9_br) - f_s(d9_tr), d_fy);
            d10_r <= unsigned(v_m(6 downto 2));
            v_n   := signed('0' & d10_l & "000") + f_mul(f_s(d10_r) - f_s(d10_l), d_fx10);
            d11_s <= '0' & unsigned(v_n(7 downto 4));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- A pixel: what lies at one end and at the other of a mixture, how far it is between them, and how bright it all is.
    --   day    the outline: from what is below to what is on top, over 2 units; further in, on a side towards the light, from it to white paper;
    --          the hill's line: from blue to green
    --   night  from the scene or the stage to the dancer's own colour, by how near her outline is
    ---------------------------------------------------------------------------
    -- colour goes one part a pixel: Cb at the even ones, Cr at the odd ones ('1' at t9)
    e_v <= s_x(0);
    e9_xy  <= unsigned(s_cxq(15 downto 8)) & "00";
    e9_xc1 <= signed(s_cxq(7 downto 0) & '0');
    e9_zy  <= unsigned(s_czq(15 downto 8)) & "00";
    e9_zc1 <= signed(s_czq(7 downto 0) & '0');

    p_pix : process(clk)
        variable v_w  : std_logic_vector(15 downto 0);
        variable v_a7 : unsigned(6 downto 0);
        variable v_f, v_bk, v_sol, v_h : std_logic;
        variable v_e  : unsigned(3 downto 0);
        variable v_q  : unsigned(5 downto 0);
        variable v_y  : unsigned(9 downto 0);
        variable v_u  : signed(8 downto 0);
        variable v_g  : unsigned(6 downto 0);
        variable v_c  : unsigned(7 downto 0);
        variable v_l  : unsigned(1 downto 0);
        variable v_p  : signed(17 downto 0);
        variable v_gp : signed(13 downto 0);
        variable v_o  : unsigned(11 downto 0);

        -- what a dancer (0: the ground) is made of: the scene, or a colour
        procedure stuff(t : in unsigned(3 downto 0); sol, hs : in std_logic; signal cam : out std_logic; signal k : out unsigned(3 downto 0)) is
        begin
            cam <= '0';
            k   <= K_NONE;
            if t = 0 then
                if sol = '1' then cam <= '1'; elsif hs = '1' then k <= K_GREEN; else k <= K_BLUE; end if;
            elsif t(3) = '1' and t(2 downto 1) /= "00" then
                if sol = '1' then k <= K_RED; else cam <= '1'; end if;
            else
                if sol = '1' then k <= K_BS; elsif hs = '1' then k <= K_BG; else k <= K_BB; end if;
            end if;
        end procedure;
    begin
        if rising_edge(clk) then
            v_sol := s_sw(1);
            -- t6: the sample at this pixel or just before it, and the next one
            for i in 0 to 15 loop
                e6_n(i) <= ((r_qa(0)(i) and e_sl(0)) or (r_qa(1)(i) and e_sl(1))) or ((r_qa(2)(i) and e_sl(2)) or (r_qa(3)(i) and e_sl(3)))
                        or ((r_qb(0)(i) and e_sl(4)) or (r_qb(1)(i) and e_sl(5))) or ((r_qb(2)(i) and e_sl(6)) or (r_qb(3)(i) and e_sl(7)));
            end loop;
            if s_x(0) = '0' then e6_c <= e6_n; end if;
            -- t7: a pixel between two samples of the same dancer lies half way between them, else it is the lower one's
            v_w := e6_c;
            if s_x(0) = '0' and unsigned(e6_n(15 downto 12)) < unsigned(e6_c(15 downto 12)) then v_w := e6_n; end if;
            e7_t <= unsigned(v_w(15 downto 12));
            e7_d <= unsigned(v_w(11 downto 6));
            e7_l <= unsigned(v_w(5 downto 4));
            e7_b <= unsigned(v_w(3 downto 0));
            v_a7 := resize(unsigned(e6_c(11 downto 6)), 7) + resize(unsigned(e6_n(11 downto 6)), 7);
            if s_x(0) = '0' and e6_n(15 downto 12) = e6_c(15 downto 12) then e7_d <= v_a7(6 downto 1); end if;

            -- t8
            v_h  := h_k(3);
            v_f  := e7_t(3) and (e7_t(2) or e7_t(1));
            e8_t <= e7_t;
            e8_d <= e7_d;
            e8_l <= e7_l;
            e8_q <= (others => '0');
            e8_rm <= '0';
            e8_gl <= '0';
            e8_xh <= '0';
            e8_zc <= '0';
            e8_zk <= K_WHITE;
            v_e   := e7_t;
            if s_nt = '1' then
                e8_xc <= '0';
                e8_xk <= K_NONE;
                if e7_t /= 0 then e8_gl <= '1'; end if;
                if (e7_t /= 0 and e7_d(5) = '1') or e7_b /= 0 then
                    if v_sol = '1' then e8_xk <= K_DARK; else e8_xc <= '1'; end if;
                else
                    if v_sol = '1' then e8_xh <= '1'; elsif v_h = '1' then e8_xk <= K_ST2; else e8_xk <= K_ST; end if;
                end if;
            elsif e7_t = 0 then
                stuff("0000", v_sol, h_k(3) and h_k(2) and h_k(1) and h_k(0), e8_xc, e8_xk);
                e8_zk <= K_GREEN;
                if v_sol = '0' and h_k /= 15 then e8_q <= h_k; end if;
            elsif e7_d < 12 then
                stuff(e7_b, v_sol, v_h, e8_xc, e8_xk);
                stuff(e7_t, v_sol, v_h, e8_zc, e8_zk);
                if v_f = '1' and e7_l(1) = '1' then e8_zc <= '0'; e8_zk <= K_WHITE; end if;
                v_q := e7_d - 4;
                if e7_d >= 4 then e8_q <= v_q(2 downto 0) & '0'; end if;
                if e7_d < 8 then v_e := e7_b; end if;
            else
                stuff(e7_t, v_sol, v_h, e8_xc, e8_xk);
                e8_rm <= v_f;
            end if;
            e8_e  <= v_e;
            v_bk  := not (v_e(3) and (v_e(2) or v_e(1)));
            e8_od <= v_e(0) and not v_bk;
            if s_nt = '1' or (v_e = 0 and v_sol = '1') then
                e8_c <= "11";
            elsif v_e = 0 then
                e8_c <= "00";
            elsif v_bk = '0' and v_sol = '0' then
                e8_c <= "01";
            else
                e8_c <= "10";
            end if;
            e8_dn <= '0';                                        -- darker toward the edge
            if e7_d >= 8 and v_f = '1' then e8_dn <= '1'; end if;

            -- t9: colours and how far, from tables
            v_c := "000" & e8_zk(3) & not e_v & e8_zk(2 downto 0);
            if e8_gl = '1' then v_c := e8_t & not e_v & (e8_d(4 downto 2) xor (2 downto 0 => not e8_d(5))); end if;     -- (its colour changes with the distance)
            v_l := e8_l;  if e8_gl = '1' then v_l := s_wd & s_m8; end if;
            e9_xc <= e8_xc;
            e9_xh <= e8_xh;
            e9_zc <= e8_zc;
            s_cxq <= r_cx(to_integer("000" & not e_v & e8_xk));
            s_czq <= r_cz(to_integer(v_c));
            s_cqq <= r_cq(to_integer(e8_gl & v_l & e8_d));
            e9_tq <= e8_gl or e8_rm;
            e9_q  <= e8_q;
            e9_c  <= e8_c;
            e9_od <= e8_od and s_sw(0);
            e9_d  <= e8_d;
            e9_dn <= e8_dn;

            -- t10: the scene comes in
            v_y := (l_y(9 downto 6) - 1) & l_y(5 downto 0);
            if l_y(9 downto 6) = 0 then v_y := (others => '0'); end if;
            v_u := l_c;
            e10_xy <= e9_xy or (v_y and (9 downto 0 => e9_xc)) or (shift_right(v_y, 1) and (9 downto 0 => e9_xh));
            e10_xc1 <= e9_xc1 or (v_u and (8 downto 0 => e9_xc)) or (shift_right(v_u, 1) and (8 downto 0 => e9_xh));
            e10_zy <= e9_zy or (v_y and (9 downto 0 => e9_zc));
            e10_zc1 <= e9_zc1 or (v_u and (8 downto 0 => e9_zc));
            e10_q  <= e9_q & "00";
            if e9_tq = '1' then e10_q <= unsigned(s_cqq(7 downto 2)); end if;
            -- how bright (68 = as it is)
            case e9_c is
                when "00"   => e10_g <= h_g3;
                when "11"   => if s_nt = '1' then e10_g <= to_unsigned(62, 7); else e10_g <= to_unsigned(68, 7); end if;
                when others =>
                    v_g := to_unsigned(68, 7);
                    if e9_od = '1' then v_g := to_unsigned(48, 7); end if;
                    if e9_c(1) = '1' then v_g(1 downto 0) := h_tx(1 downto 0); v_g(2) := '0'; end if;     -- (brush strokes)
                    if e9_dn = '1' then v_g := v_g - (not e9_d(5 downto 3)); end if;
                    e10_g <= v_g;
            end case;

            -- t11 .. t13: the mixture
            e11_xy <= e10_xy; e11_xc1 <= e10_xc1;
            e11_dy <= f_s(e10_zy) - f_s(e10_xy);
            e11_dc <= resize(e10_zc1, 10) - resize(e10_xc1, 10);
            e11_q  <= e10_q;
            e12_xy <= e11_xy; e12_xc1 <= e11_xc1;
            e12_py <= f_mul(e11_dy, e11_q);
            e12_pc <= f_mul(e11_dc, e11_q);
            e13_y  <= unsigned(signed(e12_xy) + e12_py(15 downto 6));
            e13_c  <= e12_xc1 + e12_pc(14 downto 6);
            -- the shadow
            e11_g  <= e10_g;
            e12_g  <= e11_g;
            e12_s  <= to_unsigned(32, 6) - d11_s;
            v_gp   := f_mul(f_s(e12_g), e12_s);
            e13_g  <= unsigned(v_gp(11 downto 5));

            -- t14 .. t16: times that
            e14_ya <= f_mul(f_s(e13_y), e13_g(2 downto 0));
            e14_yb <= f_mul(f_s(e13_y), e13_g(6 downto 3));
            e14_ca <= f_mul(resize(e13_c, 10), e13_g(2 downto 0));
            e14_cb <= f_mul(resize(e13_c, 10), e13_g(6 downto 3));
            v_p    := resize(e14_ya, 18) + shift_left(resize(e14_yb, 18), 3);
            e15_y  <= unsigned(v_p(16 downto 6));
            v_p    := resize(e14_ca, 18) + shift_left(resize(e14_cb, 18), 3);
            e15_c  <= v_p(14 downto 5);
            v_o    := resize(e15_y(10 downto 1), 12) + resize(e15_y(10 downto 2), 12);
            s_ey   <= v_o(10 downto 0);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: light up to 11/16 of the range (white 767), black / neutral outside the line, [1 2 1] / 4, gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s  : unsigned(11 downto 0);
        variable v_c  : signed(11 downto 0);
        variable v_d  : std_logic_vector(9 downto 0);
    begin
        if rising_edge(clk) then
            -- C_E + 1
            if p_av(C_E) = '1' then                                           -- (outside the line the last pixel stays)
                s_oy0 <= s_ey(9 downto 0);
                if s_ey(10) = '1' or s_ey(9 downto 6) >= 11 then s_oy0 <= to_unsigned(703, 10); end if;
            end if;
            -- C_E + 3
            s_oy1 <= s_oy0;
            v_s   := resize(s_oy0, 12) + resize(s_oy1 & '1', 12) + resize(s_oy2, 12);
            s_oyf <= v_s(11 downto 2);
            if p_av(C_E + 2) = '0' then                                       -- the first pixel is its own neighbour on the left, as the last is on the right
                s_oy2 <= s_oy0;
            else
                s_oy2 <= s_oy1;
            end if;
            -- colour, Cb and Cr in turns, with its own kind on either side (e15_c is there at C_E - 1)
            if p_av(C_E - 1) = '1' then s_oc0 <= e15_c; else s_oc0 <= s_oc1; end if;
            s_oc1 <= s_oc0;
            s_oc2 <= s_oc1;
            s_oc3 <= s_oc2;
            if p_av(C_E + 3) = '0' then s_oc4 <= s_oc1; else s_oc4 <= s_oc3; end if;
            v_c   := resize(s_oc0, 12) + resize(s_oc2 & '1', 12) + resize(s_oc4, 12);
            s_ocf <= v_c(11 downto 2);
            s_och <= s_ocf;
            if p_av(C_LAT - 1) = '0' then s_och <= s_oc1; end if;             -- (the first pixel takes its other part from the second)

            -- C_E + 4 (inside the program U is Cb and V is Cr; the hardware has them the other way round)
            s_out.y <= std_logic_vector(s_oyf + 64);
            if e_v = '0' then                                                 -- (t19: as at t9)
                s_out.v <= (not s_ocf(9)) & std_logic_vector(s_ocf(8 downto 0));
                s_out.u <= (not s_och(9)) & std_logic_vector(s_och(8 downto 0));
            else
                s_out.u <= (not s_ocf(9)) & std_logic_vector(s_ocf(8 downto 0));
                s_out.v <= (not s_och(9)) & std_logic_vector(s_och(8 downto 0));
            end if;
            if p_av(C_LAT - 1) = '0' then
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= p_av(C_LAT - 1);
            s_out.field_n <= s2_fn;
            s_out.vsync_n <= y_o(1);
            s_out.hsync_n <= y_o(0);
        end if;
    end process;

    data_out <= s_out;

end architecture;
