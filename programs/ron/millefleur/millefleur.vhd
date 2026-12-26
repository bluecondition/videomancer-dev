-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Millefleur
-- Author:              czartroniks
--
-- An endless garden of flowers that is its own enlargement. Flowers of seven sizes lie on seven grids, each grid half as wide as the one
-- before; wherever a larger flower leaves room, the smaller ones show, down to sprouts of a few pixels. The view travels into the garden
-- without end: after one octave the grids are the same again, one size on. Every flower is drawn from scratch for every pixel: its petals are
-- a lattice in (log radius, angle), whorl over whorl, round a heart, on a bed of leaves; a hash of its cell picks its design, colours and turn.
--
-- No picture memory is used. The camera (or the built-in Osc) lights the garden: flowers open and shine where it is bright.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch, source, field start s_fld, counters
--   p_osc     the built-in picture for S11 = Osc: three smooth travelling waves, clipped into soft lights
--   p_view    xa, ya = the place in the garden (31 bits: 8 of the largest grid's cell, 23 below) of the pixel at t5. One adder an axis: a step
--             a pixel; between lines and at the field's start it adds lists of words from the processor's memory
--   p_sq      the square of the place inside the cell, for all seven grids at once: nested squares of the low 4, 5 .. 11 bits
--   p_hash    seven hashes of seven cells: is there a flower, and of which class
--   g_st      stems under the flowers of grids 1 .. 5
--   p_win     the largest flower that covers the pixel; else a stem; else the ground
--   p_cand    that flower's cell again: its hash in full (design, colours, turn, a small shift of its middle), the place inside the cell
--   p_pol     that place as log radius and angle: two logarithms (table, interpolated), their difference -> angle and radius (tables)
--   p_pet     the lattice of petals: angle x petals a whorl -> the outline's depth (table) for the even and the odd whorls; which whorl is on top
--   p_shd     shade, ramp and palette set; the rim, the vein, the shadow of the whorl above; Bayer between the palette's eight shades
--   p_lit     the camera's light on the flowers (K6); colour x light; Invert
--   p_cpu     a tiny processor for everything that happens once a field. Its program is in this file, in the lines that start
--             with "--|"; the table r_pm below them is made from those lines (.millefleur_work/tools/cpu_mf.py)
--   p_out     luma x 11/16 of the range, [1 2 1] on Y, U and V, blanking gate, U / V swapped for the hardware
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.
--   t5  xa, ya, s5_y         t6 .. t11 squares, hashes, tests        t12 s_hit        t13 m_lev, m_kind
--   t14 .. t20 the flower's cell and hash        t21 n_dx, n_dy      t22 .. t34 logarithms, angle, radius        t35 u_th1, u_q
--   t36 .. t42 petals        t43 .. t46 the whorl on top             t47 shade        t48 palette address        t50 colour
--   C_E = t52  s_ey, s_eu, s_ev        C_E + 4 = data_out
-- The tables between "-- [[[" and "-- ]]]" are made by .millefleur_work/tools/gen.py.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture millefleur of program_top is

    constant C_E   : natural := 52;            -- the picture's last stage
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

    -- 0 .. 15 -> its square
    function f_sq4(t : unsigned(3 downto 0)) return unsigned is
        type t_sq is array (0 to 15) of unsigned(7 downto 0);
        variable r : t_sq;
    begin
        for i in 0 to 15 loop
            r(i) := to_unsigned(i * i, 8);
        end loop;
        return r(to_integer(t));
    end function;

    -- Nested squares. g = x squared (x has k bits, g has 2 k), b = the bit above x.
    -- f_gn: (x + b 2^k) squared, 2 k + 2 bits. Only the bits from k + 1 up change: '1' & their old value, + x.
    function f_gn(g : unsigned; x : unsigned; b : std_logic) return unsigned is
        constant k : natural := x'length;
        variable gg : unsigned(2 * k - 1 downto 0);
        variable xx : unsigned(k - 1 downto 0);
        variable a  : unsigned(k downto 0);
        variable r  : unsigned(2 * k + 1 downto 0);
    begin
        gg := g;
        xx := x;
        r  := "00" & gg;
        if b = '1' then
            a := ("01" & gg(2 * k - 1 downto k + 1)) + ('0' & xx);
            r(2 * k + 1 downto k + 1) := a;
        end if;
        return r;
    end function;

    -- f_sn: (x - b 2^k) squared, the square of the signed number b & x, 2 k + 1 bits. n = not x: the same bits, - x.
    function f_sn(g : unsigned; n : unsigned; b : std_logic) return unsigned is
        constant k : natural := n'length;
        variable gg : unsigned(2 * k - 1 downto 0);
        variable nn : unsigned(k - 1 downto 0);
        variable a  : unsigned(k downto 0);
        variable r  : unsigned(2 * k downto 0);
    begin
        gg := g;
        nn := n;
        r  := '0' & gg;
        if b = '1' then
            a := ('1' & gg(2 * k - 1 downto k + 1) & '1') + (nn & '1');
            r(2 * k downto k + 1) := a(k downto 1);
        end if;
        return r;
    end function;

    -- the key of a grid: the four bits of its number, wired to eleven places of the cell's number
    function f_key(al : unsigned(3 downto 0)) return unsigned is
        variable r : unsigned(15 downto 0);
    begin
        r     := (others => '0');
        r(6)  := al(0); r(11) := al(0);
        r(4)  := al(1); r(12) := al(1);
        r(0)  := al(2); r(7)  := al(2); r(9) := al(2);
        r(1)  := al(3); r(5)  := al(3); r(8) := al(3); r(13) := al(3);
        return r;
    end function;

    -- one round of the hash
    function f_rnd(v : unsigned(15 downto 0); ra, rb : natural) return unsigned is
    begin
        return (v + rotate_left(v, ra)) xor rotate_left(v, rb);
    end function;

    -- how dark: 63 at black (64), 0 from 568 up (a little over half the range)
    function f_dark(y : unsigned(9 downto 0)) return unsigned is
        variable v : unsigned(9 downto 0);
        variable b : unsigned(7 downto 0);
    begin
        v := (others => '0');
        if y(9 downto 6) /= "0000" then
            v := (y(9 downto 6) - 1) & y(5 downto 0);
        end if;
        b := resize(v(9 downto 3), 8);
        if b(7 downto 6) /= "00" then
            return "000000";
        end if;
        return not b(5 downto 0);
    end function;

    -- the light of a place on a petal, 63 = full: plain, rim, vein (c = 0, 1, 2) x the shadow of the whorl above (8 steps);
    -- c = 3: no flower: the ground (0), a stem
    function f_gl(c : std_logic_vector(4 downto 0)) return unsigned is
        type t_t is array (0 to 31) of unsigned(5 downto 0);
        type t_i is array (0 to 7) of natural;
        constant S : t_i := (35, 39, 43, 48, 52, 56, 60, 64);
        variable r : t_t;
    begin
        for i in 0 to 7 loop
            r(i)      := to_unsigned((63 * S(i)) / 64, 6);
            r(8 + i)  := to_unsigned((29 * S(i)) / 64, 6);
            r(16 + i) := to_unsigned((52 * S(i)) / 64, 6);
            r(24 + i) := to_unsigned(44, 6);
        end loop;
        r(24) := to_unsigned(9, 6);
        return r(to_integer(unsigned(c)));
    end function;

    function f_nn(i : integer) return natural is
    begin
        if i < 0 then
            return 0;
        end if;
        return i;
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16 is array (0 to 255) of std_logic_vector(15 downto 0);
    type t_m16 is array (0 to 511) of std_logic_vector(15 downto 0);
    constant C_PMA : natural := 10;                                                      -- the processor's memory: 2 ** C_PMA words
    type t_pm  is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    constant C_LG : t_r16 := (
        -- [[[ lg
        x"0000", x"0003", x"0006", x"0009", x"000B", x"000E", x"0011", x"0014", x"0017", x"001A", x"001C", x"001F", x"0022", x"0025", x"0027", x"002A",
        x"002D", x"002F", x"0032", x"0035", x"0038", x"003A", x"003D", x"0040", x"0042", x"0045", x"0047", x"004A", x"004D", x"004F", x"0052", x"0054",
        x"0057", x"005A", x"005C", x"005F", x"0061", x"0064", x"0066", x"0069", x"006B", x"006E", x"0070", x"0073", x"0075", x"0078", x"007A", x"007D",
        x"007F", x"0081", x"0084", x"0086", x"0089", x"008B", x"008D", x"0090", x"0092", x"0094", x"0097", x"0099", x"009C", x"009E", x"00A0", x"00A3",
        x"00A5", x"00A7", x"00A9", x"00AC", x"00AE", x"00B0", x"00B3", x"00B5", x"00B7", x"00B9", x"00BC", x"00BE", x"00C0", x"00C2", x"00C4", x"00C7",
        x"00C9", x"00CB", x"00CD", x"00CF", x"00D2", x"00D4", x"00D6", x"00D8", x"00DA", x"00DC", x"00DF", x"00E1", x"00E3", x"00E5", x"00E7", x"00E9",
        x"00EB", x"00ED", x"00EF", x"00F1", x"00F4", x"00F6", x"00F8", x"00FA", x"00FC", x"00FE", x"0100", x"0102", x"0104", x"0106", x"0108", x"010A",
        x"010C", x"010E", x"0110", x"0112", x"0114", x"0116", x"0118", x"011A", x"011C", x"011E", x"0120", x"0122", x"0124", x"0126", x"0128", x"012A",
        x"012C", x"012D", x"012F", x"0131", x"0133", x"0135", x"0137", x"0139", x"013B", x"013D", x"013E", x"0140", x"0142", x"0144", x"0146", x"0148",
        x"014A", x"014B", x"014D", x"014F", x"0151", x"0153", x"0155", x"0156", x"0158", x"015A", x"015C", x"015E", x"015F", x"0161", x"0163", x"0165",
        x"0167", x"0168", x"016A", x"016C", x"016E", x"016F", x"0171", x"0173", x"0175", x"0176", x"0178", x"017A", x"017C", x"017D", x"017F", x"0181",
        x"0183", x"0184", x"0186", x"0188", x"0189", x"018B", x"018D", x"018E", x"0190", x"0192", x"0193", x"0195", x"0197", x"0198", x"019A", x"019C",
        x"019D", x"019F", x"01A1", x"01A2", x"01A4", x"01A6", x"01A7", x"01A9", x"01AA", x"01AC", x"01AE", x"01AF", x"01B1", x"01B2", x"01B4", x"01B6",
        x"01B7", x"01B9", x"01BA", x"01BC", x"01BE", x"01BF", x"01C1", x"01C2", x"01C4", x"01C5", x"01C7", x"01C9", x"01CA", x"01CC", x"01CD", x"01CF",
        x"01D0", x"01D2", x"01D3", x"01D5", x"01D6", x"01D8", x"01DA", x"01DB", x"01DD", x"01DE", x"01E0", x"01E1", x"01E3", x"01E4", x"01E6", x"01E7",
        x"01E9", x"01EA", x"01EC", x"01ED", x"01EE", x"01F0", x"01F1", x"01F3", x"01F4", x"01F6", x"01F7", x"01F9", x"01FA", x"01FC", x"01FD", x"01FF"
        -- ]]] lg
    );
    constant C_AN : t_m16 := (
        -- [[[ an
        x"FFDC", x"FE5C", x"FC9C", x"FADC", x"F91C", x"F75C", x"F59C", x"F3DC", x"F21C", x"F05C", x"EE9C", x"ECDC", x"EB1C", x"E95C", x"E79C", x"E5DC",
        x"E41C", x"E25C", x"E09C", x"DEDC", x"DD1C", x"DB5B", x"D99B", x"D7DB", x"D61B", x"D49B", x"D2DB", x"D11B", x"CF5B", x"CDDB", x"CC1B", x"CA5B",
        x"C89B", x"C71A", x"C55A", x"C3DA", x"C21A", x"C05A", x"BEDA", x"BD1A", x"BB9A", x"BA1A", x"B859", x"B6D9", x"B519", x"B399", x"B219", x"B099",
        x"AED9", x"AD59", x"ABD8", x"AA58", x"A8D8", x"A758", x"A5D8", x"A458", x"A2D8", x"A158", x"9FD7", x"9E57", x"9CD7", x"9B97", x"9A17", x"9897",
        x"9757", x"95D6", x"9456", x"9316", x"9196", x"9056", x"8ED6", x"8D95", x"8C55", x"8AD5", x"8995", x"8855", x"86D5", x"8595", x"8454", x"8314",
        x"81D4", x"8094", x"7F54", x"7E14", x"7CD3", x"7B93", x"7A53", x"7953", x"7813", x"76D3", x"7593", x"7492", x"7352", x"7252", x"7112", x"7012",
        x"6ED2", x"6DD2", x"6C91", x"6B91", x"6A91", x"6951", x"6851", x"6751", x"6650", x"6550", x"6450", x"6310", x"6210", x"6150", x"6050", x"5F4F",
        x"5E4F", x"5D4F", x"5C4F", x"5B4F", x"5A8F", x"598F", x"588F", x"57CE", x"56CE", x"55CE", x"550E", x"540E", x"534E", x"528E", x"518D", x"50CD",
        x"4FCD", x"4F0D", x"4E4D", x"4D8D", x"4C8D", x"4BCD", x"4B0C", x"4A4C", x"498C", x"48CC", x"480C", x"474C", x"468C", x"45CC", x"450C", x"444B",
        x"438B", x"42CB", x"424B", x"418B", x"40CB", x"400B", x"3F8B", x"3ECB", x"3E0A", x"3D8A", x"3CCA", x"3C4A", x"3B8A", x"3ACA", x"3A4A", x"39CA",
        x"390A", x"388A", x"37C9", x"3749", x"36C9", x"3609", x"3589", x"3509", x"3489", x"33C9", x"3349", x"32C9", x"3249", x"31C8", x"3148", x"3088",
        x"3008", x"2F88", x"2F08", x"2E88", x"2E08", x"2D88", x"2D08", x"2CC8", x"2C48", x"2BC7", x"2B47", x"2AC7", x"2A47", x"29C7", x"2987", x"2907",
        x"2887", x"2807", x"27C7", x"2747", x"26C7", x"2687", x"2606", x"2586", x"2546", x"24C6", x"2486", x"2406", x"23C6", x"2346", x"2306", x"2286",
        x"2246", x"21C6", x"2186", x"2106", x"20C6", x"2046", x"2005", x"1FC5", x"1F45", x"1F05", x"1EC5", x"1E45", x"1E05", x"1DC5", x"1D45", x"1D05",
        x"1CC5", x"1C85", x"1C05", x"1BC5", x"1B85", x"1B45", x"1B05", x"1AC5", x"1A45", x"1A04", x"19C4", x"1984", x"1944", x"1904", x"18C4", x"1884",
        x"1844", x"1804", x"17C4", x"1784", x"1744", x"1704", x"16C4", x"1684", x"1644", x"1604", x"15C4", x"1584", x"1544", x"1504", x"14C4", x"1484",
        x"1447", x"1407", x"1387", x"1307", x"12C6", x"1246", x"11C6", x"1186", x"1106", x"10C6", x"1086", x"1005", x"0FC5", x"0F45", x"0F05", x"0EC5",
        x"0E85", x"0E05", x"0DC5", x"0D85", x"0D45", x"0D04", x"0CC4", x"0C44", x"0C04", x"0BC4", x"0B84", x"0B44", x"0B04", x"0AC4", x"0AC4", x"0A84",
        x"0A43", x"0A03", x"09C3", x"0983", x"0943", x"0943", x"0903", x"08C3", x"0883", x"0883", x"0843", x"0803", x"07C3", x"07C3", x"0783", x"0743",
        x"0742", x"0702", x"0702", x"06C2", x"0682", x"0682", x"0642", x"0642", x"0602", x"0602", x"05C2", x"05C2", x"0582", x"0582", x"0542", x"0542",
        x"0502", x"0502", x"0502", x"04C2", x"04C2", x"0482", x"0482", x"0482", x"0441", x"0441", x"0401", x"0401", x"0401", x"03C1", x"03C1", x"03C1",
        x"0381", x"0381", x"0381", x"0341", x"0341", x"0341", x"0341", x"0301", x"0301", x"0301", x"0301", x"02C1", x"02C1", x"02C1", x"02C1", x"0281",
        x"0281", x"0281", x"0281", x"0281", x"0241", x"0241", x"0241", x"0241", x"0241", x"0201", x"0201", x"0201", x"0201", x"0201", x"0201", x"01C1",
        x"01C1", x"01C1", x"01C1", x"01C1", x"01C1", x"0181", x"0181", x"0181", x"0181", x"0181", x"0180", x"0180", x"0180", x"0140", x"0140", x"0140",
        x"0140", x"0140", x"0140", x"0140", x"0140", x"0140", x"0100", x"0100", x"0100", x"0100", x"0100", x"0100", x"0100", x"0100", x"0100", x"0100",
        x"0100", x"0100", x"00C0", x"00C0", x"00C0", x"00C0", x"00C0", x"00C0", x"00C0", x"00C0", x"00C0", x"00C0", x"00C0", x"00C0", x"00C0", x"00C0",
        x"00C0", x"0080", x"0080", x"0080", x"0080", x"0080", x"0080", x"0080", x"0080", x"0080", x"0080", x"0080", x"0080", x"0080", x"0080", x"0080",
        x"0080", x"0080", x"0080", x"0080", x"0080", x"0080", x"0080", x"0080", x"0080", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040",
        x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040",
        x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040",
        x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"
        -- ]]] an
    );
    constant C_CO : t_r16 := (
        -- [[[ co
        x"8010", x"7E10", x"7C10", x"7A0F", x"780F", x"768F", x"748F", x"728F", x"708F", x"6F0E", x"6D0E", x"6B8E", x"698E", x"680E", x"660E", x"648D",
        x"630D", x"610D", x"5F8D", x"5E0D", x"5C8D", x"5A8C", x"590C", x"578C", x"560C", x"548C", x"530C", x"520B", x"508B", x"4F0B", x"4D8B", x"4C0B",
        x"4B0B", x"498A", x"480A", x"470A", x"458A", x"448A", x"430A", x"420A", x"4109", x"3F89", x"3E89", x"3D89", x"3C09", x"3B09", x"3A09", x"3908",
        x"3808", x"3708", x"3608", x"3508", x"3408", x"3308", x"3208", x"3107", x"3007", x"2F07", x"2E87", x"2D87", x"2C87", x"2B87", x"2B07", x"2A06",
        x"2906", x"2886", x"2786", x"2706", x"2606", x"2586", x"2486", x"2406", x"2306", x"2285", x"2205", x"2105", x"2085", x"2005", x"1F85", x"1E85",
        x"1E05", x"1D85", x"1D05", x"1C85", x"1B84", x"1B04", x"1A84", x"1A04", x"1984", x"1904", x"1884", x"1804", x"1784", x"1704", x"1684", x"1604",
        x"1604", x"1583", x"1503", x"1483", x"1403", x"1383", x"1303", x"1303", x"1283", x"1203", x"1183", x"1183", x"1103", x"1083", x"1083", x"1003",
        x"0F83", x"0F83", x"0F02", x"0E82", x"0E82", x"0E02", x"0E02", x"0D82", x"0D02", x"0D02", x"0C82", x"0C82", x"0C02", x"0C02", x"0B82", x"0B82",
        x"0B02", x"0B02", x"0A82", x"0A82", x"0A82", x"0A02", x"0A02", x"0982", x"0982", x"0982", x"0902", x"0901", x"0881", x"0881", x"0881", x"0801",
        x"0801", x"0801", x"0781", x"0781", x"0781", x"0701", x"0701", x"0701", x"0681", x"0681", x"0681", x"0681", x"0601", x"0601", x"0601", x"0601",
        x"0581", x"0581", x"0581", x"0581", x"0501", x"0501", x"0501", x"0501", x"0501", x"0481", x"0481", x"0481", x"0481", x"0481", x"0401", x"0401",
        x"0401", x"0401", x"0401", x"0401", x"0381", x"0381", x"0381", x"0381", x"0381", x"0381", x"0381", x"0301", x"0301", x"0301", x"0301", x"0300",
        x"0300", x"0300", x"0280", x"0280", x"0280", x"0280", x"0280", x"0280", x"0280", x"0280", x"0280", x"0280", x"0200", x"0200", x"0200", x"0200",
        x"0200", x"0200", x"0200", x"0200", x"0200", x"0200", x"0200", x"0180", x"0180", x"0180", x"0180", x"0180", x"0180", x"0180", x"0180", x"0180",
        x"0180", x"0180", x"0180", x"0180", x"0180", x"0180", x"0180", x"0100", x"0100", x"0100", x"0100", x"0100", x"0100", x"0100", x"0100", x"0100",
        x"0100", x"0100", x"0100", x"0100", x"0100", x"0100", x"0100", x"0100", x"0100", x"0100", x"0100", x"0100", x"0100", x"0100", x"0100", x"0080"
        -- ]]] co
    );
    constant C_PF : t_m16 := (
        -- [[[ pf
        x"0000", x"0000", x"0000", x"0040", x"0040", x"0080", x"00C0", x"0101", x"0180", x"01C1", x"0241", x"02C1", x"0342", x"0401", x"0482", x"0542",
        x"0602", x"06C2", x"0782", x"0882", x"0982", x"0A82", x"0B82", x"0CC2", x"0E02", x"0F43", x"10C2", x"1203", x"1384", x"1544", x"1704", x"18C4",
        x"1A84", x"1C84", x"1E84", x"20C4", x"2305", x"2586", x"2845", x"2AC6", x"2DC6", x"30C6", x"3407", x"3787", x"3B08", x"3F08", x"4309", x"478A",
        x"4C4A", x"518B", x"570C", x"5D0E", x"63CE", x"6B10", x"7312", x"7BD4", x"8617", x"919B", x"9F1F", x"AF1F", x"C31F", x"DCDF", x"FFC0", x"FFC0",
        x"0003", x"0183", x"0304", x"04C4", x"06C4", x"08C4", x"0AC4", x"0CC4", x"0EC4", x"1104", x"1344", x"1585", x"1804", x"1A45", x"1CC6", x"1F85",
        x"2206", x"24C6", x"2786", x"2A46", x"2D46", x"3006", x"3346", x"3646", x"3986", x"3CC7", x"4047", x"43C8", x"4787", x"4B08", x"4F08", x"5308",
        x"5708", x"5B49", x"5FC9", x"644A", x"690A", x"6DCA", x"72CA", x"780C", x"7DCC", x"838C", x"898C", x"8FCD", x"964E", x"9D4F", x"A4D0", x"AC90",
        x"B4D2", x"BD93", x"C714", x"D116", x"DC18", x"E81A", x"F516", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0",
        x"2200", x"21FE", x"213E", x"1FFC", x"1E3C", x"1C3C", x"1A3B", x"17BB", x"153A", x"127B", x"0FFB", x"0D7C", x"0B3C", x"08FC", x"06FC", x"053D",
        x"03BE", x"027E", x"017F", x"00FF", x"0040", x"0000", x"0000", x"0001", x"0081", x"0102", x"01C2", x"0282", x"0382", x"0482", x"05C3", x"0743",
        x"08C3", x"0A44", x"0C04", x"0DC4", x"0F84", x"1184", x"13C4", x"1605", x"1885", x"1B06", x"1E06", x"20C6", x"2406", x"2748", x"2B08", x"2EC8",
        x"3309", x"378A", x"3C4A", x"418C", x"474D", x"4DCE", x"54D0", x"5CD2", x"65D4", x"7018", x"7C1C", x"8A5F", x"9C1F", x"B35F", x"D41F", x"F3D8",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0040", x"0040", x"0040", x"0080", x"00C0", x"0101", x"0180", x"01C2",
        x"0281", x"0302", x"0402", x"0502", x"0603", x"0784", x"0944", x"0B44", x"0D86", x"1046", x"1388", x"178A", x"1C4C", x"224E", x"2993", x"331A",
        x"3FDF", x"521F", x"715F", x"D21F", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0",
        x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0040", x"0040", x"0040", x"0040",
        x"0080", x"0080", x"00C0", x"00C0", x"0100", x"0140", x"0140", x"0180", x"01C0", x"0201", x"0280", x"02C1", x"0340", x"0381", x"0401", x"0482",
        x"0541", x"05C2", x"0682", x"0742", x"0802", x"08C2", x"09C2", x"0AC2", x"0C02", x"0D03", x"0E82", x"0FC4", x"1183", x"1304", x"1504", x"1704",
        x"1945", x"1BC5", x"1E46", x"2146", x"2488", x"2848", x"2C8A", x"314A", x"368C", x"3CCF", x"4452", x"4D56", x"589E", x"679F", x"7CDF", x"A21F",
        x"0001", x"0082", x"0184", x"0345", x"05C6", x"08C6", x"0C07", x"0F87", x"1306", x"1646", x"1904", x"1B44", x"1D02", x"1DC0", x"1DFF", x"1D7D",
        x"1BFC", x"1A3C", x"183C", x"15FC", x"13BC", x"11BD", x"103E", x"0F40", x"0F01", x"0F82", x"10C4", x"12C6", x"15C7", x"1948", x"1D89", x"220A",
        x"270A", x"2C4A", x"314A", x"3649", x"3AC8", x"3EC6", x"4205", x"4484", x"4683", x"4802", x"4901", x"4981", x"4A02", x"4AC2", x"4C03", x"4D85",
        x"5006", x"5348", x"578B", x"5D0E", x"6410", x"6C14", x"75D6", x"80DA", x"8D9E", x"9C5F", x"ACDF", x"C01F", x"D6DF", x"F31A", x"FFC0", x"FFC0",
        x"0008", x"0448", x"0888", x"0CC9", x"1148", x"158A", x"1A49", x"1ECA", x"238A", x"284A", x"2D0A", x"320A", x"370A", x"3C4A", x"418A", x"46CB",
        x"4C4B", x"51CC", x"578C", x"5D4C", x"634C", x"694C", x"6F8C", x"75CD", x"7C4E", x"830E", x"89CE", x"90CE", x"980E", x"9F4F", x"A6D0", x"AED0",
        x"B6D0", x"BF11", x"C792", x"D052", x"D992", x"E2D4", x"EC94", x"F6D2", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0",
        x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0", x"FFC0",
        x"0000", x"0040", x"0082", x"0141", x"01C2", x"0282", x"0342", x"0402", x"0502", x"0602", x"0702", x"0842", x"0982", x"0AC2", x"0C02", x"0D43",
        x"0EC3", x"1044", x"1203", x"1384", x"1544", x"1704", x"1904", x"1B04", x"1D04", x"1F04", x"2144", x"2384", x"25C5", x"2846", x"2B05", x"2D86",
        x"3046", x"3346", x"3646", x"3986", x"3CC7", x"4047", x"43C8", x"4788", x"4B88", x"4FC8", x"540A", x"58CA", x"5D8A", x"62CB", x"684C", x"6E0C",
        x"744D", x"7ACE", x"8210", x"89D0", x"9212", x"9B54", x"A556", x"B099", x"BD1D", x"CB9F", x"DC1F", x"EFDF", x"FFC0", x"FFC0", x"FFC0", x"FFC0"
        -- ]]] pf
    );
    constant C_ST : t_r16 := (
        -- [[[ st
        x"288A", x"415A", x"6BC7", x"328E", x"6032", x"ABC7", x"2C62", x"4D56", x"3192", x"813B", x"228A", x"568A", x"385E", x"1C67", x"438A", x"5D2A",
        x"288A", x"228A", x"328B", x"2AC6", x"188A", x"30C7", x"2D8A", x"208E", x"388A", x"29C7", x"42C6", x"358A", x"28C6", x"258B", x"1A8A", x"318A",
        x"6BC6", x"ABC6", x"438B", x"83C6", x"5B8A", x"C3C7", x"4BC6", x"738A", x"93C6", x"668B", x"5386", x"A38A", x"7BC6", x"3B8B", x"E3C6", x"8E86",
        x"2C66", x"1C66", x"243B", x"2862", x"3462", x"2D63", x"183A", x"3C5E", x"2A5E", x"2067", x"3532", x"2C3A", x"1D62", x"445B", x"2566", x"3062",
        x"4192", x"3192", x"518F", x"615A", x"298E", x"3993", x"4F92", x"8156", x"478E", x"368F", x"5992", x"715A", x"415E", x"2F8F", x"568A", x"698E",
        x"613A", x"813A", x"5033", x"7532", x"4962", x"683B", x"A13A", x"405E", x"5936", x"903B", x"395E", x"7D32", x"605E", x"C13B", x"515A", x"8536",
        x"2E8E", x"468A", x"365B", x"668A", x"3E8E", x"5657", x"868A", x"268E", x"4E8A", x"2E5F", x"7652", x"368E", x"A68A", x"465B", x"5E8A", x"1E92",
        x"6BC6", x"813A", x"2C67", x"468A", x"1C3A", x"ABC7", x"328E", x"C13A", x"288A", x"555B", x"3E5A", x"228A", x"6032", x"4B8B", x"3192", x"9532",
        x"477C", x"2F7C", x"6F3C", x"1C3C", x"317C", x"143C", x"577C", x"247C", x"AF3C", x"283C", x"3FBC", x"187C", x"867C", x"493C", x"27BC", x"63BC",
        x"477C", x"2F7C", x"6F3C", x"1C3C", x"317C", x"143C", x"577C", x"247C", x"AF3C", x"283C", x"3FBC", x"187C", x"867C", x"493C", x"27BC", x"63BC",
        x"477C", x"2F7C", x"6F3C", x"1C3C", x"317C", x"143C", x"577C", x"247C", x"AF3C", x"283C", x"3FBC", x"187C", x"867C", x"493C", x"27BC", x"63BC",
        x"477C", x"2F7C", x"6F3C", x"1C3C", x"317C", x"143C", x"577C", x"247C", x"AF3C", x"283C", x"3FBC", x"187C", x"867C", x"493C", x"27BC", x"63BC",
        x"477C", x"2F7C", x"6F3C", x"1C3C", x"317C", x"143C", x"577C", x"247C", x"AF3C", x"283C", x"3FBC", x"187C", x"867C", x"493C", x"27BC", x"63BC",
        x"477C", x"2F7C", x"6F3C", x"1C3C", x"317C", x"143C", x"577C", x"247C", x"AF3C", x"283C", x"3FBC", x"187C", x"867C", x"493C", x"27BC", x"63BC",
        x"477C", x"2F7C", x"6F3C", x"1C3C", x"317C", x"143C", x"577C", x"247C", x"AF3C", x"283C", x"3FBC", x"187C", x"867C", x"493C", x"27BC", x"63BC",
        x"477C", x"2F7C", x"6F3C", x"1C3C", x"317C", x"143C", x"577C", x"247C", x"AF3C", x"283C", x"3FBC", x"187C", x"867C", x"493C", x"27BC", x"63BC"
        -- ]]] st
    );
    constant C_PL : t_m16 := (
        -- [[[ pl
        x"3826", x"4C26", x"5C27", x"6C27", x"7C27", x"8C27", x"9827", x"A827", x"3BC8", x"47C8", x"53A9", x"5FA9", x"6B89", x"7389", x"7F89", x"8B69",
        x"6747", x"7727", x"8726", x"9326", x"9F06", x"AB05", x"BB05", x"C6E5", x"8AE3", x"9B03", x"AB03", x"B703", x"C302", x"CF22", x"DB22", x"E722",
        x"38C1", x"4CC2", x"5CC2", x"70A2", x"80A2", x"90A2", x"A0A2", x"B0A2", x"7806", x"8C05", x"A004", x"B004", x"C003", x"D002", x"E401", x"F401",
        x"4383", x"5B63", x"6F43", x"8324", x"9704", x"A6E4", x"BAC4", x"CAA4", x"2BFE", x"3FDE", x"53BD", x"639D", x"777D", x"877D", x"975D", x"A73D",
        x"27E6", x"37E6", x"43E7", x"53E7", x"5FE8", x"6BE9", x"77E9", x"87CA", x"3806", x"5006", x"6406", x"7406", x"8806", x"9806", x"A805", x"B805",
        x"4FC6", x"63C6", x"77C6", x"87C5", x"97A5", x"A7A5", x"B7A5", x"C7A4", x"3026", x"4026", x"5027", x"6027", x"6C27", x"7828", x"8428", x"9428",
        x"7804", x"9004", x"A003", x"B403", x"C402", x"D402", x"E401", x"F401", x"1FE5", x"2BE6", x"33E7", x"3BC7", x"43C8", x"4FC9", x"57CA", x"5FAA",
        x"5F62", x"7362", x"8762", x"9B62", x"AB62", x"BF62", x"CF62", x"DF62", x"2BFE", x"3FDE", x"4BDE", x"5BBE", x"67BE", x"77BD", x"839D", x"8F9D",
        x"3F88", x"5368", x"5F68", x"6F48", x"7B28", x"8727", x"9307", x"A307", x"6346", x"7326", x"8725", x"9325", x"A305", x"B304", x"BEE4", x"CEE4",
        x"3007", x"3C08", x"4BE8", x"57E8", x"63E9", x"6FC9", x"77C9", x"83CA", x"5426", x"6426", x"7046", x"8046", x"8C46", x"9846", x"A846", x"B446",
        x"7725", x"8B24", x"9B24", x"AB23", x"BB43", x"CB42", x"DB42", x"EB42", x"7786", x"8785", x"9B85", x"ABA4", x"BBA4", x"C7A3", x"D7A3", x"E7C2",
        x"2BA4", x"4384", x"5365", x"6745", x"7726", x"8706", x"96E7", x"A6C7", x"33C0", x"47A0", x"5780", x"6780", x"7760", x"8760", x"9340", x"A340",
        x"2CFD", x"40FD", x"50DC", x"64DC", x"74DC", x"80DB", x"90DB", x"A0DA", x"309D", x"447C", x"587B", x"6C7A", x"7C79", x"9078", x"A077", x"B077",
        x"30C1", x"44C1", x"54C1", x"64C1", x"74C1", x"84C1", x"94C1", x"A0C1", x"403C", x"5C3B", x"703B", x"883B", x"9C3B", x"B01A", x"C01A", x"D41A",
        x"649E", x"807E", x"947E", x"A85F", x"BC5F", x"D03F", x"E03F", x"F43F", x"24BF", x"34DF", x"44DF", x"50DF", x"5CFE", x"6CFE", x"78FE", x"851E",
        x"7F61", x"9361", x"A761", x"B761", x"C761", x"D761", x"E761", x"F361", x"283D", x"3C3C", x"4C1C", x"581B", x"681B", x"741A", x"841A", x"9019",
        x"4069", x"4C69", x"5869", x"6089", x"6889", x"7489", x"7CA9", x"84A9", x"5F5C", x"733C", x"831D", x"931D", x"A2FD", x"B2DE", x"C2BE", x"CEBE",
        x"50BA", x"60B9", x"70B8", x"7CB7", x"88B6", x"98B6", x"A4B5", x"B0B4", x"7F04", x"8F04", x"9EE4", x"AAC3", x"BAC3", x"C6A3", x"D283", x"E282",
        x"3103", x"3D04", x"4904", x"5504", x"6105", x"6D05", x"7905", x"8505", x"4F68", x"5B68", x"6748", x"7348", x"7B28", x"8728", x"8F28", x"9708",
        x"1800", x"4000", x"6400", x"8400", x"A400", x"C000", x"E000", x"FC00", x"47DB", x"57DA", x"6BD9", x"7BB9", x"8BB8", x"97B8", x"A7B7", x"B796",
        x"4383", x"5B63", x"6B44", x"7F24", x"8F04", x"9EE4", x"B2C5", x"C2C5", x"37A6", x"4386", x"4F86", x"5B66", x"6767", x"6F47", x"7B47", x"8727",
        x"6B62", x"8362", x"9762", x"A782", x"BB82", x"CB82", x"DB82", x"EF81", x"37A3", x"47A3", x"5783", x"6383", x"6F84", x"7B64", x"8764", x"9344",
        x"5764", x"6F44", x"7F44", x"9324", x"A723", x"B703", x"C703", x"D6E3", x"1FC4", x"27C4", x"2FC5", x"37A5", x"3FA6", x"47A6", x"4FA7", x"5787",
        x"1BC1", x"2BC2", x"37A2", x"43A2", x"4F83", x"5B83", x"6763", x"7364", x"37A0", x"47A1", x"5781", x"6381", x"7361", x"7F61", x"8B61", x"9741",
        x"887F", x"9C5F", x"B05F", x"C05F", x"D03F", x"DC20", x"EC00", x"FC00", x"8842", x"9C41", x"AC41", x"BC21", x"C821", x"D821", x"E421", x"F421",
        x"905D", x"A05D", x"B03E", x"C03E", x"D03E", x"DC3F", x"EC1F", x"F81F", x"9402", x"A802", x"B401", x"C401", x"D001", x"DC01", x"E801", x"FBE0",
        x"909F", x"A07F", x"AC60", x"B860", x"C440", x"D040", x"DC40", x"E820", x"A3C1", x"B3C1", x"BFC1", x"CBC1", x"DBE1", x"E7E0", x"F3E0", x"FFE0",
        x"7B81", x"8B82", x"9B82", x"AB82", x"BB82", x"CB82", x"D782", x"E782", x"581E", x"6C1E", x"801E", x"901E", x"A01E", x"B01E", x"C3FE", x"D3FE",
        x"0C60", x"1C82", x"28A3", x"38C4", x"44E5", x"5106", x"5D27", x"6928", x"107F", x"249E", x"309D", x"40BC", x"4CDB", x"5CFA", x"691A", x"7519",
        x"1423", x"2424", x"3026", x"3C27", x"4848", x"5449", x"604A", x"684C", x"1C5E", x"385C", x"505A", x"6459", x"7858", x"8C56", x"A055", x"B454",
        x"1442", x"2C63", x"4463", x"5884", x"6C85", x"80A5", x"94A6", x"A4A7", x"2060", x"347F", x"449F", x"589F", x"68BF", x"78BF", x"88DF", x"94DF",
        x"2BA1", x"4382", x"5B63", x"6F43", x"7F24", x"9305", x"A6E5", x"B6C6", x"101F", x"241E", x"341D", x"401C", x"53FB", x"63FA", x"6FF9", x"7BF8"
        -- ]]] pl
    );

    signal r_lgx, r_lgy : t_r16 := C_LG;                                   -- 512 log2(1 + i / 256)
    signal r_an  : t_m16 := C_AN;                                          -- angle
    signal r_co  : t_r16 := C_CO;                                          -- radius - longer side
    signal r_pfe, r_pfo : t_m16 := C_PF;                                   -- petal outlines
    signal r_st  : t_r16 := C_ST;                                          -- designs
    signal r_pl  : t_m16 := C_PL;                                          -- colours
    signal r_lv  : t_r16 := (others => (others => '0'));                   -- the live picture: light, avid, syncs
    signal r_c1x, r_c1y : t_r16 := (others => (others => '0'));            -- the place's upper bits, to t13
    signal r_c2x, r_c2y : t_r16 := (others => (others => '0'));            -- its lower bits, to t18
    signal r_ra  : t_r16 := (others => (others => '0'));                   -- the flower's hash, t20 -> t32
    signal r_rb  : t_r16 := (others => (others => '0'));                   -- design and hash, t35 -> t44
    signal r_rc  : t_r16 := (others => (others => '0'));                   -- depth, t36 -> t40
    signal r_rd  : t_r16 := (others => (others => '0'));                   -- longer side and signs, t29 -> t32

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536 (the low 16 bits of the product: <ql);  mulq m: a = a x m / 32768 (a >= 0);
    --   shr n;  jmp, jn (a < 0), jp (a >= 0);  <name an input, >name an output;  m[x]: the index register's five bits are or-ed into the
    --   address, [b] only bit 0, [y] the same as [x] for an index of 0 or 8.  The program is in the lower half of the memory, the numbers
    --   in the upper half.
    --
    --| .in  k 0                 ; K1 .. K6, -, P12, 32 a count
    --| .in  ql 6                ; the low half of the last mul's product
    --| .in  cls 8               ; the timing: 0 1080p, 1 1080i, 2 720p, 3 480p, 4 480i, 5 576p, 6 576i
    --| .in  ft 9                ; sixtieths of a second in a field: 1 or 2
    --| .in  s7 10               ; below 0: Mirror
    --| .in  s9 11               ; below 0: Travel = Out
    --| .out x 8 4
    --| .out go 8 3
    --| .out dy 8 2
    --| .out fc 8 1
    --| .out dx 8 0
    --| .out lrs 7 4
    --| .out lr0 7 3
    --| .out hh 7 2
    --| .out ts 7 1
    --| .out tt 7 0
    --| .out gd 6 4
    --| .out sp 6 3
    --| .out dn 6 2
    --| .out ee 6 1
    --| .out jj 6 0
    --| .out pl 5 4
    --| .out js 5 3
    --| .out kg 5 2
    --| .out kc 5 1
    --|
    --| start:  ld   fc                  ; time in sixtieths of a second
    --|         add  <ft
    --|         st   fc
    --|         st   >fc
    --|         ld   bt                  ; the first 16 fields are counted
    --|         sub  c16
    --|         jp   b1
    --|         add  c17
    --|         st   bt
    --| b1:     ld   <cls                ; the timing's numbers: width, lines a field, units a pixel and a line
    --|         st   >x
    --|         ld   tw[x]
    --|         st   cw
    --|         shr  1
    --|         st   cwh
    --|         ld   th[x]
    --|         st   ch
    --|         ld   thq[x]
    --|         st   hq
    --|         ld   tvq[x]
    --|         st   vq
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
    --| ; the zoom: zf (-32768 .. 32767 = an octave from end to end) goes on by K4 squared; over the end the grids move on by one (ev) and the
    --| ; middle's place doubles or halves (cyf = 1, -1)
    --|         ld   e+3
    --|         mulq e+3
    --|         mulq c1092
    --|         st   t
    --|         ld   <ft
    --|         sub  c2
    --|         jn   zo1
    --|         ld   t
    --|         add  t
    --|         st   t
    --| zo1:    ld   <s9
    --|         jn   zo2
    --|         ld   zf
    --|         add  t
    --|         jmp  zo3
    --| zo2:    ld   zf
    --|         sub  t
    --| zo3:    st   zf
    --|         shr  1
    --|         add  c16384
    --|         shr  15
    --|         st   cyf
    --|         add  ev
    --|         st   ev
    --|         st   >ee
    --|         ld   zf
    --|         sub  cmin
    --|         shr  1
    --|         st   f15                 ; f, 32768 = 1
    --| ; z = units a pixel of the 1080-line picture: 9709 x 2^-f
    --|         shr  3
    --|         st   xx
    --|         ld   mone
    --|         st   rs
    --|         jmp  exp
    --| r0:     ld   r
    --|         st   t
    --|         mulq c6068
    --|         add  t
    --|         st   z
    --|
    --| ; the turn goes on by K3; its sine and cosine (32767 = 1): p = 4 x (1 - |x|), then p (.774 + .225 |p|)
    --|         ld   e+2
    --|         mulq c55
    --|         st   t
    --|         ld   <ft
    --|         sub  c2
    --|         jn   tu1
    --|         ld   t
    --|         add  t
    --|         st   t
    --| tu1:    ld   ang
    --|         add  t
    --|         st   ang
    --|         st   an
    --|         add  c16384
    --|         st   an+1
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
    --|
    --| ; a step across (zh) and half a step down (zl) in units; turned: ax = across, ax+1 = half a line down, for x (ax ..) and y (ax+8 ..)
    --|         ld   z
    --|         add  z
    --|         mulq hq
    --|         st   zh
    --|         ld   z
    --|         shr  2
    --|         add  z
    --|         add  z
    --|         mulq vq
    --|         st   zl
    --|         ld   zh
    --|         mulq sn+1
    --|         st   ax
    --|         st   >dx
    --|         ld   zh
    --|         mulq sn
    --|         st   ax+8
    --|         st   >dy
    --|         ld   zl
    --|         mulq sn
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --|         st   ax+1
    --|         ld   zl
    --|         mulq sn+1
    --|         st   ax+9
    --| ; the pan: K3 x 1.5 pixels a sixtieth, twice, towards the picture's right
    --|         ld   z
    --|         shr  1
    --|         add  z
    --|         st   t
    --|         ld   e+2
    --|         mulq t
    --|         st   t
    --|         ld   <ft
    --|         sub  c2
    --|         jn   pa1
    --|         ld   t
    --|         add  t
    --|         st   t
    --| pa1:    ld   t
    --|         mulq sn+1
    --|         st   ax+4
    --|         ld   t
    --|         mulq sn
    --|         st   ax+12
    --|         ld   <s7                 ; Mirror: a line ends where it began, so nothing is taken back after it
    --|         jn   mi1
    --|         ld   cw
    --|         jmp  mi2
    --| mi1:    ld   zero
    --| mi2:    st   cwm
    --|
    --| ; one axis after the other. ax+2, ax+3 = the middle's place (low word signed, high word); ax+5, ax+6 = the steps as they are walked back
    --| ; from the middle to the first pixel (Mirror: forwards, the first pixel is the farthest)
    --|         ld   c8
    --| axl:    st   xv
    --|         st   >x
    --|         ld   <s7
    --|         jn   am
    --|         ld   zero
    --|         sub  ax[y]
    --|         st   ax+5[y]
    --|         ld   zero
    --|         sub  ax+1[y]
    --|         st   ax+6[y]
    --|         jmp  a1
    --| am:     ld   ax[y]
    --|         st   ax+5[y]
    --|         ld   ax+1[y]
    --|         st   ax+6[y]
    --| a1:     ld   cyf
    --|         jn   ah
    --|         sub  one
    --|         jn   a2
    --|         ld   ax+2[y]             ; the place x 2
    --|         add  c16384
    --|         shr  15
    --|         st   t
    --|         ld   ax+2[y]
    --|         add  ax+2[y]
    --|         st   ax+2[y]
    --|         ld   ax+3[y]
    --|         add  ax+3[y]
    --|         add  t
    --|         st   ax+3[y]
    --|         jmp  a2
    --| ah:     ld   ax+3[y]             ; the place / 2
    --|         shr  1
    --|         st   t
    --|         add  t
    --|         sub  ax+3[y]
    --|         jn   ah1
    --|         ld   ax+2[y]
    --|         shr  1
    --|         jmp  ah2
    --| ah1:    ld   ax+2[y]
    --|         shr  1
    --|         sub  cmin
    --| ah2:    st   ax+2[y]
    --|         shr  1
    --|         add  c16384
    --|         shr  15
    --|         add  t
    --|         st   ax+3[y]
    --| a2:     ld   ax+2[y]             ; the pan, twice
    --|         add  ax+4[y]
    --|         st   ax+2[y]
    --|         shr  1
    --|         add  c16384
    --|         shr  15
    --|         add  ax+3[y]
    --|         st   ax+3[y]
    --|         ld   ax+2[y]
    --|         add  ax+4[y]
    --|         st   ax+2[y]
    --|         shr  1
    --|         add  c16384
    --|         shr  15
    --|         add  ax+3[y]
    --|         st   ax+3[y]
    --| ; the field's list: the middle, half a width back, half a height back
    --|         ld   ax+2[y]
    --|         st   fl[y]
    --|         jn   f1
    --|         ld   ax+3[y]
    --|         jmp  f2
    --| f1:     ld   ax+3[y]
    --|         sub  one
    --| f2:     st   fl+1[y]
    --|         ld   cwh
    --|         mul  ax+5[y]
    --|         st   fl+3[y]
    --|         ld   <ql
    --|         st   fl+2[y]
    --|         ld   ch
    --|         mul  ax+6[y]
    --|         st   fl+5[y]
    --|         ld   <ql
    --|         st   fl+4[y]
    --| ; the lists after a line: a line down (Mirror, upper half: up) and a width back
    --|         ld   zero
    --|         sub  ax+6[y]
    --|         sub  ax+6[y]
    --|         st   tl[y]
    --|         jn   t1
    --|         ld   zero
    --|         jmp  t2
    --| t1:     ld   mone
    --| t2:     st   tl+1[y]
    --|         ld   ax+1[y]
    --|         add  ax+1[y]
    --|         st   bl[y]
    --|         jn   b2
    --|         ld   zero
    --|         jmp  b3
    --| b2:     ld   mone
    --| b3:     st   bl+1[y]
    --|         ld   cwm
    --|         mul  ax+5[y]
    --|         st   tl+3[y]
    --|         st   bl+3[y]
    --|         ld   <ql
    --|         st   tl+2[y]
    --|         st   bl+2[y]
    --|         ld   xv
    --|         sub  c8
    --|         jp   axl
    --|
    --| ; Bloom: w = (1 - P12) squared; a flower's radius is 2^(-2.25 w) of half its cell. lr0 = 512 log2 of it in 1/2048 cell; lrs: the
    --| ; sprouts' (the smallest grid's flowers grow out of nothing over the octave); tt, ts: the radius squared for the test
    --|         ld   c7fff
    --|         sub  e+7
    --|         st   t
    --|         mulq t
    --|         st   w
    --|         mulq c1152
    --|         st   t
    --|         ld   c5120
    --|         sub  t
    --|         st   t
    --|         st   >lr0
    --|         ld   c7fff
    --|         sub  f15
    --|         st   u
    --|         shr  4
    --|         st   v
    --|         ld   t
    --|         sub  v
    --|         st   >lrs
    --|         ld   w
    --|         mulq c18432
    --|         st   xx
    --|         ld   zero
    --|         st   rs
    --|         jmp  exp
    --| r1:     ld   r
    --|         st   >tt
    --|         ld   xx
    --|         add  u
    --|         st   xx
    --|         ld   one
    --|         st   rs
    --|         jmp  exp
    --| r2:     ld   r
    --|         shr  6
    --|         st   >ts
    --| ; the hole in the largest flowers, 1.06 f of half the cell: at the octave's end nothing is left of them
    --|         ld   f15
    --|         mulq f15
    --|         st   t
    --|         mulq c9204
    --|         st   >hh
    --| ; how far a flower's middle may lie from its cell's
    --|         ld   c7fff
    --|         sub  w
    --|         st   v
    --|         mulq v
    --|         mulq c162
    --|         add  c43
    --|         st   v
    --|         st   >jj
    --|         ld   t
    --|         mulq v
    --|         st   >js
    --| ; Density, Camera (closing, light)
    --|         ld   e+1
    --|         mulq c56
    --|         add  c10
    --|         st   >dn
    --|         ld   e+5
    --|         mulq ckc
    --|         st   >kc
    --|         ld   e+5
    --|         mulq ckg
    --|         st   >kg
    --| ; the flowers' own turning
    --|         ld   e+3
    --|         mulq csp
    --|         add  c2
    --|         st   t
    --|         ld   <ft
    --|         sub  c2
    --|         jn   sp1
    --|         ld   t
    --|         add  t
    --|         st   t
    --| sp1:    ld   spn
    --|         add  t
    --|         st   spn
    --|         st   >sp
    --| ; Garden (K1) and Palette (K5), eight steps each. At power-up the register holds the label's number, not a knob position: a register
    --| ; that is below 8 counts and has not changed since the first 16 fields is taken as that number
    --|         ld   c4
    --| zl1:    st   xv
    --|         st   >x
    --|         ld   bt
    --|         sub  c16
    --|         jp   z1
    --|         ld   <k[x]
    --|         st   g0[x]
    --| z1:     ld   g0[x]
    --|         jn   z3
    --|         sub  <k[x]
    --|         jn   z2
    --|         sub  one
    --|         jp   z2
    --|         ld   <k[x]
    --|         sub  c256
    --|         jp   z3
    --|         ld   <k[x]
    --|         shr  5
    --|         jmp  z4
    --| z2:     ld   mone
    --|         st   g0[x]
    --| z3:     ld   h[x]
    --|         shr  12
    --| z4:     st   zn[x]
    --|         ld   xv
    --|         sub  c4
    --|         jp   zl1
    --|         ld   zn
    --|         st   >gd
    --|         ld   zn+4
    --|         st   >pl
    --|         st   >go                 ; the view's numbers are all there: the field's start is added up
    --| halt:   jmp  halt
    --|
    --| ; r = 2^(13 - x), x = xx / 4096 (0 .. 16): whole part n -> 8192 >> n, the rest g -> 1 - g (.6716 - .1716 g)
    --| exp:    ld   xx
    --|         mul  c16
    --|         st   >x
    --|         ld   <ql
    --|         shr  1
    --|         jp   ex1
    --|         sub  cmin
    --| ex1:    st   g
    --|         mulq cb
    --|         st   t
    --|         ld   ca
    --|         sub  t
    --|         st   t
    --|         ld   g
    --|         mulq t
    --|         st   t
    --|         ld   c7fff
    --|         sub  t
    --|         mulq pw[x]
    --|         st   r
    --|         ld   rs
    --|         jn   r0
    --|         sub  one
    --|         jn   r1
    --|         jmp  r2
    --| .data
    --| one:    1
    --| mone:   -1
    --| cmin:   -32768
    --| c7fff:  32767
    --| zero:   0
    --| c2:     2
    --| c4:     4
    --| c7:     7
    --| c8:     8
    --| c10:    10
    --| ckc:    11
    --| c16:    16
    --| c17:    17
    --| csp:    24
    --| c43:    43
    --| ckg:    56
    --| c55:    55
    --| c56:    56
    --| c128:   128
    --| c162:   162
    --| c256:   256
    --| c1092:  1092
    --| c1152:  1152
    --| c5120:  5120
    --| c6068:  6068
    --| c9204:  9204
    --| c16384: 16384
    --| c18432: 18432
    --| c225:   7373
    --| c774:   25362
    --| ca:     22007
    --| cb:     5623
    --| fc:     0
    --| bt:     0
    --| xv:     0
    --| t:      0
    --| u:      0
    --| v:      0
    --| w:      0
    --| cw:     1920
    --| cwh:    960
    --| ch:     1080
    --| hq:     16384
    --| vq:     7282
    --| cwm:    1920
    --| zf:     0
    --| cyf:    0
    --| ev:     3
    --| f15:    16384
    --| xx:     0
    --| rs:     0
    --| g:      0
    --| r:      0
    --| z:      6866
    --| zh:     0
    --| zl:     0
    --| ang:    2086
    --| spn:    0
    --| .align 2
    --| an:     0, 0
    --| sn:     0, 0
    --| .align 8
    --| tw:     1920, 1920, 1280, 720, 720, 720, 720, 1920
    --| th:     1080, 540, 720, 480, 240, 576, 288, 1080
    --| thq:    16384, 16384, 24576, 32767, 32767, 32767, 32767, 16384
    --| tvq:    7282, 14564, 10923, 16384, 32767, 13653, 27307, 7282
    --| h:      0, 19642, 11458, 13094, 0, 32736, 0, 24552
    --| e:      0, 19642, 11458, 13094, 0, 32736, 0, 24552
    --| g0:     0, 0, 0, 0, 0, 0, 0, 0
    --| zn:     0, 0, 0, 0, 0, 0, 0, 0
    --| .align 16
    --| pw:     8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
    --| ax:     0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
    --| .org 464
    --| ; three lists the view reads: at the field's start, after a line of the upper half, after one of the lower half; x at 0, y at 8
    --| fl:     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    --| tl:     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    --| bl:     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"0020",  -- 000 start  ld   fc                  ; time in sixtieths of a second
        x"1209",  -- 001        add  <ft
        x"8020",  -- 002        st   fc
        x"8302",  -- 003        st   >fc
        x"0021",  -- 004        ld   bt                  ; the first 16 fields are counted
        x"300B",  -- 005        sub  c16
        x"E009",  -- 006        jp   b1
        x"100C",  -- 007        add  c17
        x"8021",  -- 008        st   bt
        x"0208",  -- 009 b1     ld   <cls                ; the timing's numbers: width, lines a field, units a pixel and a line
        x"8310",  -- 010        st   >x
        x"0C40",  -- 011        ld   tw[x]
        x"8027",  -- 012        st   cw
        x"5002",  -- 013        shr  1
        x"8028",  -- 014        st   cwh
        x"0C48",  -- 015        ld   th[x]
        x"8029",  -- 016        st   ch
        x"0C50",  -- 017        ld   thq[x]
        x"802A",  -- 018        st   hq
        x"0C58",  -- 019        ld   tvq[x]
        x"802B",  -- 020        st   vq
        x"0007",  -- 021        ld   c7
        x"8022",  -- 022 hold   st   xv
        x"8310",  -- 023        st   >x
        x"0E00",  -- 024        ld   <k[x]
        x"3C60",  -- 025        sub  h[x]
        x"3012",  -- 026        sub  c128
        x"E01E",  -- 027        jp   ho1
        x"1014",  -- 028        add  c256
        x"E020",  -- 029        jp   ho2
        x"0E00",  -- 030 ho1    ld   <k[x]
        x"8C60",  -- 031        st   h[x]
        x"0C60",  -- 032 ho2    ld   h[x]
        x"3C68",  -- 033        sub  e[x]
        x"5006",  -- 034        shr  3
        x"1C68",  -- 035        add  e[x]
        x"8C68",  -- 036        st   e[x]
        x"0022",  -- 037        ld   xv
        x"3000",  -- 038        sub  one
        x"E016",  -- 039        jp   hold
        x"006B",  -- 040        ld   e+3
        x"606B",  -- 041        mulq e+3
        x"6015",  -- 042        mulq c1092
        x"8023",  -- 043        st   t
        x"0209",  -- 044        ld   <ft
        x"3005",  -- 045        sub  c2
        x"D032",  -- 046        jn   zo1
        x"0023",  -- 047        ld   t
        x"1023",  -- 048        add  t
        x"8023",  -- 049        st   t
        x"020B",  -- 050 zo1    ld   <s9
        x"D037",  -- 051        jn   zo2
        x"002D",  -- 052        ld   zf
        x"1023",  -- 053        add  t
        x"C039",  -- 054        jmp  zo3
        x"002D",  -- 055 zo2    ld   zf
        x"3023",  -- 056        sub  t
        x"802D",  -- 057 zo3    st   zf
        x"5002",  -- 058        shr  1
        x"101A",  -- 059        add  c16384
        x"501E",  -- 060        shr  15
        x"802E",  -- 061        st   cyf
        x"102F",  -- 062        add  ev
        x"802F",  -- 063        st   ev
        x"8242",  -- 064        st   >ee
        x"002D",  -- 065        ld   zf
        x"3002",  -- 066        sub  cmin
        x"5002",  -- 067        shr  1
        x"8030",  -- 068        st   f15                 ; f, 32768 = 1
        x"5006",  -- 069        shr  3
        x"8031",  -- 070        st   xx
        x"0001",  -- 071        ld   mone
        x"8032",  -- 072        st   rs
        x"C188",  -- 073        jmp  exp
        x"0034",  -- 074 r0     ld   r
        x"8023",  -- 075        st   t
        x"6018",  -- 076        mulq c6068
        x"1023",  -- 077        add  t
        x"8035",  -- 078        st   z
        x"006A",  -- 079        ld   e+2
        x"6010",  -- 080        mulq c55
        x"8023",  -- 081        st   t
        x"0209",  -- 082        ld   <ft
        x"3005",  -- 083        sub  c2
        x"D058",  -- 084        jn   tu1
        x"0023",  -- 085        ld   t
        x"1023",  -- 086        add  t
        x"8023",  -- 087        st   t
        x"0038",  -- 088 tu1    ld   ang
        x"1023",  -- 089        add  t
        x"8038",  -- 090        st   ang
        x"803A",  -- 091        st   an
        x"101A",  -- 092        add  c16384
        x"803B",  -- 093        st   an+1
        x"0000",  -- 094        ld   one
        x"8022",  -- 095 si1    st   xv
        x"8310",  -- 096        st   >x
        x"043A",  -- 097        ld   an[b]
        x"D066",  -- 098        jn   si2
        x"0003",  -- 099        ld   c7fff
        x"343A",  -- 100        sub  an[b]
        x"C067",  -- 101        jmp  si3
        x"3002",  -- 102 si2    sub  cmin
        x"643A",  -- 103 si3    mulq an[b]
        x"8023",  -- 104        st   t
        x"1023",  -- 105        add  t
        x"8023",  -- 106        st   t
        x"1023",  -- 107        add  t
        x"8023",  -- 108        st   t
        x"E070",  -- 109        jp   si4
        x"0001",  -- 110        ld   mone
        x"3023",  -- 111        sub  t
        x"601C",  -- 112 si4    mulq c225
        x"101D",  -- 113        add  c774
        x"6023",  -- 114        mulq t
        x"843C",  -- 115        st   sn[b]
        x"0022",  -- 116        ld   xv
        x"3000",  -- 117        sub  one
        x"E05F",  -- 118        jp   si1
        x"0035",  -- 119        ld   z
        x"1035",  -- 120        add  z
        x"602A",  -- 121        mulq hq
        x"8036",  -- 122        st   zh
        x"0035",  -- 123        ld   z
        x"5004",  -- 124        shr  2
        x"1035",  -- 125        add  z
        x"1035",  -- 126        add  z
        x"602B",  -- 127        mulq vq
        x"8037",  -- 128        st   zl
        x"0036",  -- 129        ld   zh
        x"603D",  -- 130        mulq sn+1
        x"8090",  -- 131        st   ax
        x"8301",  -- 132        st   >dx
        x"0036",  -- 133        ld   zh
        x"603C",  -- 134        mulq sn
        x"8098",  -- 135        st   ax+8
        x"8304",  -- 136        st   >dy
        x"0037",  -- 137        ld   zl
        x"603C",  -- 138        mulq sn
        x"8023",  -- 139        st   t
        x"0004",  -- 140        ld   zero
        x"3023",  -- 141        sub  t
        x"8091",  -- 142        st   ax+1
        x"0037",  -- 143        ld   zl
        x"603D",  -- 144        mulq sn+1
        x"8099",  -- 145        st   ax+9
        x"0035",  -- 146        ld   z
        x"5002",  -- 147        shr  1
        x"1035",  -- 148        add  z
        x"8023",  -- 149        st   t
        x"006A",  -- 150        ld   e+2
        x"6023",  -- 151        mulq t
        x"8023",  -- 152        st   t
        x"0209",  -- 153        ld   <ft
        x"3005",  -- 154        sub  c2
        x"D09F",  -- 155        jn   pa1
        x"0023",  -- 156        ld   t
        x"1023",  -- 157        add  t
        x"8023",  -- 158        st   t
        x"0023",  -- 159 pa1    ld   t
        x"603D",  -- 160        mulq sn+1
        x"8094",  -- 161        st   ax+4
        x"0023",  -- 162        ld   t
        x"603C",  -- 163        mulq sn
        x"809C",  -- 164        st   ax+12
        x"020A",  -- 165        ld   <s7                 ; Mirror: a line ends where it began, so nothing is taken back after it
        x"D0A9",  -- 166        jn   mi1
        x"0027",  -- 167        ld   cw
        x"C0AA",  -- 168        jmp  mi2
        x"0004",  -- 169 mi1    ld   zero
        x"802C",  -- 170 mi2    st   cwm
        x"0008",  -- 171        ld   c8
        x"8022",  -- 172 axl    st   xv
        x"8310",  -- 173        st   >x
        x"020A",  -- 174        ld   <s7
        x"D0B7",  -- 175        jn   am
        x"0004",  -- 176        ld   zero
        x"3C90",  -- 177        sub  ax[y]
        x"8C95",  -- 178        st   ax+5[y]
        x"0004",  -- 179        ld   zero
        x"3C91",  -- 180        sub  ax+1[y]
        x"8C96",  -- 181        st   ax+6[y]
        x"C0BB",  -- 182        jmp  a1
        x"0C90",  -- 183 am     ld   ax[y]
        x"8C95",  -- 184        st   ax+5[y]
        x"0C91",  -- 185        ld   ax+1[y]
        x"8C96",  -- 186        st   ax+6[y]
        x"002E",  -- 187 a1     ld   cyf
        x"D0CB",  -- 188        jn   ah
        x"3000",  -- 189        sub  one
        x"D0DD",  -- 190        jn   a2
        x"0C92",  -- 191        ld   ax+2[y]             ; the place x 2
        x"101A",  -- 192        add  c16384
        x"501E",  -- 193        shr  15
        x"8023",  -- 194        st   t
        x"0C92",  -- 195        ld   ax+2[y]
        x"1C92",  -- 196        add  ax+2[y]
        x"8C92",  -- 197        st   ax+2[y]
        x"0C93",  -- 198        ld   ax+3[y]
        x"1C93",  -- 199        add  ax+3[y]
        x"1023",  -- 200        add  t
        x"8C93",  -- 201        st   ax+3[y]
        x"C0DD",  -- 202        jmp  a2
        x"0C93",  -- 203 ah     ld   ax+3[y]             ; the place / 2
        x"5002",  -- 204        shr  1
        x"8023",  -- 205        st   t
        x"1023",  -- 206        add  t
        x"3C93",  -- 207        sub  ax+3[y]
        x"D0D4",  -- 208        jn   ah1
        x"0C92",  -- 209        ld   ax+2[y]
        x"5002",  -- 210        shr  1
        x"C0D7",  -- 211        jmp  ah2
        x"0C92",  -- 212 ah1    ld   ax+2[y]
        x"5002",  -- 213        shr  1
        x"3002",  -- 214        sub  cmin
        x"8C92",  -- 215 ah2    st   ax+2[y]
        x"5002",  -- 216        shr  1
        x"101A",  -- 217        add  c16384
        x"501E",  -- 218        shr  15
        x"1023",  -- 219        add  t
        x"8C93",  -- 220        st   ax+3[y]
        x"0C92",  -- 221 a2     ld   ax+2[y]             ; the pan, twice
        x"1C94",  -- 222        add  ax+4[y]
        x"8C92",  -- 223        st   ax+2[y]
        x"5002",  -- 224        shr  1
        x"101A",  -- 225        add  c16384
        x"501E",  -- 226        shr  15
        x"1C93",  -- 227        add  ax+3[y]
        x"8C93",  -- 228        st   ax+3[y]
        x"0C92",  -- 229        ld   ax+2[y]
        x"1C94",  -- 230        add  ax+4[y]
        x"8C92",  -- 231        st   ax+2[y]
        x"5002",  -- 232        shr  1
        x"101A",  -- 233        add  c16384
        x"501E",  -- 234        shr  15
        x"1C93",  -- 235        add  ax+3[y]
        x"8C93",  -- 236        st   ax+3[y]
        x"0C92",  -- 237        ld   ax+2[y]
        x"8DD0",  -- 238        st   fl[y]
        x"D0F2",  -- 239        jn   f1
        x"0C93",  -- 240        ld   ax+3[y]
        x"C0F4",  -- 241        jmp  f2
        x"0C93",  -- 242 f1     ld   ax+3[y]
        x"3000",  -- 243        sub  one
        x"8DD1",  -- 244 f2     st   fl+1[y]
        x"0028",  -- 245        ld   cwh
        x"4C95",  -- 246        mul  ax+5[y]
        x"8DD3",  -- 247        st   fl+3[y]
        x"0206",  -- 248        ld   <ql
        x"8DD2",  -- 249        st   fl+2[y]
        x"0029",  -- 250        ld   ch
        x"4C96",  -- 251        mul  ax+6[y]
        x"8DD5",  -- 252        st   fl+5[y]
        x"0206",  -- 253        ld   <ql
        x"8DD4",  -- 254        st   fl+4[y]
        x"0004",  -- 255        ld   zero
        x"3C96",  -- 256        sub  ax+6[y]
        x"3C96",  -- 257        sub  ax+6[y]
        x"8DE0",  -- 258        st   tl[y]
        x"D106",  -- 259        jn   t1
        x"0004",  -- 260        ld   zero
        x"C107",  -- 261        jmp  t2
        x"0001",  -- 262 t1     ld   mone
        x"8DE1",  -- 263 t2     st   tl+1[y]
        x"0C91",  -- 264        ld   ax+1[y]
        x"1C91",  -- 265        add  ax+1[y]
        x"8DF0",  -- 266        st   bl[y]
        x"D10E",  -- 267        jn   b2
        x"0004",  -- 268        ld   zero
        x"C10F",  -- 269        jmp  b3
        x"0001",  -- 270 b2     ld   mone
        x"8DF1",  -- 271 b3     st   bl+1[y]
        x"002C",  -- 272        ld   cwm
        x"4C95",  -- 273        mul  ax+5[y]
        x"8DE3",  -- 274        st   tl+3[y]
        x"8DF3",  -- 275        st   bl+3[y]
        x"0206",  -- 276        ld   <ql
        x"8DE2",  -- 277        st   tl+2[y]
        x"8DF2",  -- 278        st   bl+2[y]
        x"0022",  -- 279        ld   xv
        x"3008",  -- 280        sub  c8
        x"E0AC",  -- 281        jp   axl
        x"0003",  -- 282        ld   c7fff
        x"306F",  -- 283        sub  e+7
        x"8023",  -- 284        st   t
        x"6023",  -- 285        mulq t
        x"8026",  -- 286        st   w
        x"6016",  -- 287        mulq c1152
        x"8023",  -- 288        st   t
        x"0017",  -- 289        ld   c5120
        x"3023",  -- 290        sub  t
        x"8023",  -- 291        st   t
        x"8288",  -- 292        st   >lr0
        x"0003",  -- 293        ld   c7fff
        x"3030",  -- 294        sub  f15
        x"8024",  -- 295        st   u
        x"5008",  -- 296        shr  4
        x"8025",  -- 297        st   v
        x"0023",  -- 298        ld   t
        x"3025",  -- 299        sub  v
        x"8290",  -- 300        st   >lrs
        x"0026",  -- 301        ld   w
        x"601B",  -- 302        mulq c18432
        x"8031",  -- 303        st   xx
        x"0004",  -- 304        ld   zero
        x"8032",  -- 305        st   rs
        x"C188",  -- 306        jmp  exp
        x"0034",  -- 307 r1     ld   r
        x"8281",  -- 308        st   >tt
        x"0031",  -- 309        ld   xx
        x"1024",  -- 310        add  u
        x"8031",  -- 311        st   xx
        x"0000",  -- 312        ld   one
        x"8032",  -- 313        st   rs
        x"C188",  -- 314        jmp  exp
        x"0034",  -- 315 r2     ld   r
        x"500C",  -- 316        shr  6
        x"8282",  -- 317        st   >ts
        x"0030",  -- 318        ld   f15
        x"6030",  -- 319        mulq f15
        x"8023",  -- 320        st   t
        x"6019",  -- 321        mulq c9204
        x"8284",  -- 322        st   >hh
        x"0003",  -- 323        ld   c7fff
        x"3026",  -- 324        sub  w
        x"8025",  -- 325        st   v
        x"6025",  -- 326        mulq v
        x"6013",  -- 327        mulq c162
        x"100E",  -- 328        add  c43
        x"8025",  -- 329        st   v
        x"8241",  -- 330        st   >jj
        x"0023",  -- 331        ld   t
        x"6025",  -- 332        mulq v
        x"8228",  -- 333        st   >js
        x"0069",  -- 334        ld   e+1
        x"6011",  -- 335        mulq c56
        x"1009",  -- 336        add  c10
        x"8244",  -- 337        st   >dn
        x"006D",  -- 338        ld   e+5
        x"600A",  -- 339        mulq ckc
        x"8222",  -- 340        st   >kc
        x"006D",  -- 341        ld   e+5
        x"600F",  -- 342        mulq ckg
        x"8224",  -- 343        st   >kg
        x"006B",  -- 344        ld   e+3
        x"600D",  -- 345        mulq csp
        x"1005",  -- 346        add  c2
        x"8023",  -- 347        st   t
        x"0209",  -- 348        ld   <ft
        x"3005",  -- 349        sub  c2
        x"D162",  -- 350        jn   sp1
        x"0023",  -- 351        ld   t
        x"1023",  -- 352        add  t
        x"8023",  -- 353        st   t
        x"0039",  -- 354 sp1    ld   spn
        x"1023",  -- 355        add  t
        x"8039",  -- 356        st   spn
        x"8248",  -- 357        st   >sp
        x"0006",  -- 358        ld   c4
        x"8022",  -- 359 zl1    st   xv
        x"8310",  -- 360        st   >x
        x"0021",  -- 361        ld   bt
        x"300B",  -- 362        sub  c16
        x"E16E",  -- 363        jp   z1
        x"0E00",  -- 364        ld   <k[x]
        x"8C70",  -- 365        st   g0[x]
        x"0C70",  -- 366 z1     ld   g0[x]
        x"D17C",  -- 367        jn   z3
        x"3E00",  -- 368        sub  <k[x]
        x"D17A",  -- 369        jn   z2
        x"3000",  -- 370        sub  one
        x"E17A",  -- 371        jp   z2
        x"0E00",  -- 372        ld   <k[x]
        x"3014",  -- 373        sub  c256
        x"E17C",  -- 374        jp   z3
        x"0E00",  -- 375        ld   <k[x]
        x"500A",  -- 376        shr  5
        x"C17E",  -- 377        jmp  z4
        x"0001",  -- 378 z2     ld   mone
        x"8C70",  -- 379        st   g0[x]
        x"0C60",  -- 380 z3     ld   h[x]
        x"5018",  -- 381        shr  12
        x"8C78",  -- 382 z4     st   zn[x]
        x"0022",  -- 383        ld   xv
        x"3006",  -- 384        sub  c4
        x"E167",  -- 385        jp   zl1
        x"0078",  -- 386        ld   zn
        x"8250",  -- 387        st   >gd
        x"007C",  -- 388        ld   zn+4
        x"8230",  -- 389        st   >pl
        x"8308",  -- 390        st   >go                 ; the view's numbers are all there: the field's start is added up
        x"C187",  -- 391 halt   jmp  halt
        x"0031",  -- 392 exp    ld   xx
        x"400B",  -- 393        mul  c16
        x"8310",  -- 394        st   >x
        x"0206",  -- 395        ld   <ql
        x"5002",  -- 396        shr  1
        x"E18F",  -- 397        jp   ex1
        x"3002",  -- 398        sub  cmin
        x"8033",  -- 399 ex1    st   g
        x"601F",  -- 400        mulq cb
        x"8023",  -- 401        st   t
        x"001E",  -- 402        ld   ca
        x"3023",  -- 403        sub  t
        x"8023",  -- 404        st   t
        x"0033",  -- 405        ld   g
        x"6023",  -- 406        mulq t
        x"8023",  -- 407        st   t
        x"0003",  -- 408        ld   c7fff
        x"3023",  -- 409        sub  t
        x"6C80",  -- 410        mulq pw[x]
        x"8034",  -- 411        st   r
        x"0032",  -- 412        ld   rs
        x"D04A",  -- 413        jn   r0
        x"3000",  -- 414        sub  one
        x"D133",  -- 415        jn   r1
        x"C13B",  -- 416        jmp  r2
        x"0000",  -- 417
        x"0000",  -- 418
        x"0000",  -- 419
        x"0000",  -- 420
        x"0000",  -- 421
        x"0000",  -- 422
        x"0000",  -- 423
        x"0000",  -- 424
        x"0000",  -- 425
        x"0000",  -- 426
        x"0000",  -- 427
        x"0000",  -- 428
        x"0000",  -- 429
        x"0000",  -- 430
        x"0000",  -- 431
        x"0000",  -- 432
        x"0000",  -- 433
        x"0000",  -- 434
        x"0000",  -- 435
        x"0000",  -- 436
        x"0000",  -- 437
        x"0000",  -- 438
        x"0000",  -- 439
        x"0000",  -- 440
        x"0000",  -- 441
        x"0000",  -- 442
        x"0000",  -- 443
        x"0000",  -- 444
        x"0000",  -- 445
        x"0000",  -- 446
        x"0000",  -- 447
        x"0000",  -- 448
        x"0000",  -- 449
        x"0000",  -- 450
        x"0000",  -- 451
        x"0000",  -- 452
        x"0000",  -- 453
        x"0000",  -- 454
        x"0000",  -- 455
        x"0000",  -- 456
        x"0000",  -- 457
        x"0000",  -- 458
        x"0000",  -- 459
        x"0000",  -- 460
        x"0000",  -- 461
        x"0000",  -- 462
        x"0000",  -- 463
        x"0000",  -- 464
        x"0000",  -- 465
        x"0000",  -- 466
        x"0000",  -- 467
        x"0000",  -- 468
        x"0000",  -- 469
        x"0000",  -- 470
        x"0000",  -- 471
        x"0000",  -- 472
        x"0000",  -- 473
        x"0000",  -- 474
        x"0000",  -- 475
        x"0000",  -- 476
        x"0000",  -- 477
        x"0000",  -- 478
        x"0000",  -- 479
        x"0000",  -- 480
        x"0000",  -- 481
        x"0000",  -- 482
        x"0000",  -- 483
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
        x"0001",  -- 512 one    1
        x"FFFF",  -- 513 mone   -1
        x"8000",  -- 514 cmin   -32768
        x"7FFF",  -- 515 c7fff  32767
        x"0000",  -- 516 zero   0
        x"0002",  -- 517 c2     2
        x"0004",  -- 518 c4     4
        x"0007",  -- 519 c7     7
        x"0008",  -- 520 c8     8
        x"000A",  -- 521 c10    10
        x"000B",  -- 522 ckc    11
        x"0010",  -- 523 c16    16
        x"0011",  -- 524 c17    17
        x"0018",  -- 525 csp    24
        x"002B",  -- 526 c43    43
        x"0038",  -- 527 ckg    56
        x"0037",  -- 528 c55    55
        x"0038",  -- 529 c56    56
        x"0080",  -- 530 c128   128
        x"00A2",  -- 531 c162   162
        x"0100",  -- 532 c256   256
        x"0444",  -- 533 c1092  1092
        x"0480",  -- 534 c1152  1152
        x"1400",  -- 535 c5120  5120
        x"17B4",  -- 536 c6068  6068
        x"23F4",  -- 537 c9204  9204
        x"4000",  -- 538 c16384 16384
        x"4800",  -- 539 c18432 18432
        x"1CCD",  -- 540 c225   7373
        x"6312",  -- 541 c774   25362
        x"55F7",  -- 542 ca     22007
        x"15F7",  -- 543 cb     5623
        x"0000",  -- 544 fc     0
        x"0000",  -- 545 bt     0
        x"0000",  -- 546 xv     0
        x"0000",  -- 547 t      0
        x"0000",  -- 548 u      0
        x"0000",  -- 549 v      0
        x"0000",  -- 550 w      0
        x"0780",  -- 551 cw     1920
        x"03C0",  -- 552 cwh    960
        x"0438",  -- 553 ch     1080
        x"4000",  -- 554 hq     16384
        x"1C72",  -- 555 vq     7282
        x"0780",  -- 556 cwm    1920
        x"0000",  -- 557 zf     0
        x"0000",  -- 558 cyf    0
        x"0003",  -- 559 ev     3
        x"4000",  -- 560 f15    16384
        x"0000",  -- 561 xx     0
        x"0000",  -- 562 rs     0
        x"0000",  -- 563 g      0
        x"0000",  -- 564 r      0
        x"1AD2",  -- 565 z      6866
        x"0000",  -- 566 zh     0
        x"0000",  -- 567 zl     0
        x"0826",  -- 568 ang    2086
        x"0000",  -- 569 spn    0
        x"0000",  -- 570 an     0, 0
        x"0000",  -- 571        0, 0
        x"0000",  -- 572 sn     0, 0
        x"0000",  -- 573        0, 0
        x"0000",  -- 574
        x"0000",  -- 575
        x"0780",  -- 576 tw     1920, 1920, 1280, 720, 720, 720, 720, 1920
        x"0780",  -- 577        1920, 1920, 1280, 720, 720, 720, 720, 1920
        x"0500",  -- 578        1920, 1920, 1280, 720, 720, 720, 720, 1920
        x"02D0",  -- 579        1920, 1920, 1280, 720, 720, 720, 720, 1920
        x"02D0",  -- 580        1920, 1920, 1280, 720, 720, 720, 720, 1920
        x"02D0",  -- 581        1920, 1920, 1280, 720, 720, 720, 720, 1920
        x"02D0",  -- 582        1920, 1920, 1280, 720, 720, 720, 720, 1920
        x"0780",  -- 583        1920, 1920, 1280, 720, 720, 720, 720, 1920
        x"0438",  -- 584 th     1080, 540, 720, 480, 240, 576, 288, 1080
        x"021C",  -- 585        1080, 540, 720, 480, 240, 576, 288, 1080
        x"02D0",  -- 586        1080, 540, 720, 480, 240, 576, 288, 1080
        x"01E0",  -- 587        1080, 540, 720, 480, 240, 576, 288, 1080
        x"00F0",  -- 588        1080, 540, 720, 480, 240, 576, 288, 1080
        x"0240",  -- 589        1080, 540, 720, 480, 240, 576, 288, 1080
        x"0120",  -- 590        1080, 540, 720, 480, 240, 576, 288, 1080
        x"0438",  -- 591        1080, 540, 720, 480, 240, 576, 288, 1080
        x"4000",  -- 592 thq    16384, 16384, 24576, 32767, 32767, 32767, 32767, 16384
        x"4000",  -- 593        16384, 16384, 24576, 32767, 32767, 32767, 32767, 16384
        x"6000",  -- 594        16384, 16384, 24576, 32767, 32767, 32767, 32767, 16384
        x"7FFF",  -- 595        16384, 16384, 24576, 32767, 32767, 32767, 32767, 16384
        x"7FFF",  -- 596        16384, 16384, 24576, 32767, 32767, 32767, 32767, 16384
        x"7FFF",  -- 597        16384, 16384, 24576, 32767, 32767, 32767, 32767, 16384
        x"7FFF",  -- 598        16384, 16384, 24576, 32767, 32767, 32767, 32767, 16384
        x"4000",  -- 599        16384, 16384, 24576, 32767, 32767, 32767, 32767, 16384
        x"1C72",  -- 600 tvq    7282, 14564, 10923, 16384, 32767, 13653, 27307, 7282
        x"38E4",  -- 601        7282, 14564, 10923, 16384, 32767, 13653, 27307, 7282
        x"2AAB",  -- 602        7282, 14564, 10923, 16384, 32767, 13653, 27307, 7282
        x"4000",  -- 603        7282, 14564, 10923, 16384, 32767, 13653, 27307, 7282
        x"7FFF",  -- 604        7282, 14564, 10923, 16384, 32767, 13653, 27307, 7282
        x"3555",  -- 605        7282, 14564, 10923, 16384, 32767, 13653, 27307, 7282
        x"6AAB",  -- 606        7282, 14564, 10923, 16384, 32767, 13653, 27307, 7282
        x"1C72",  -- 607        7282, 14564, 10923, 16384, 32767, 13653, 27307, 7282
        x"0000",  -- 608 h      0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"4CBA",  -- 609        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"2CC2",  -- 610        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"3326",  -- 611        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"0000",  -- 612        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"7FE0",  -- 613        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"0000",  -- 614        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"5FE8",  -- 615        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"0000",  -- 616 e      0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"4CBA",  -- 617        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"2CC2",  -- 618        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"3326",  -- 619        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"0000",  -- 620        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"7FE0",  -- 621        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"0000",  -- 622        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"5FE8",  -- 623        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"0000",  -- 624 g0     0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 625        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 626        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 627        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 628        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 629        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 630        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 631        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 632 zn     0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 633        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 634        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 635        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 636        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 637        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 638        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 639        0, 0, 0, 0, 0, 0, 0, 0
        x"2000",  -- 640 pw     8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"1000",  -- 641        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0800",  -- 642        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0400",  -- 643        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0200",  -- 644        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0100",  -- 645        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0080",  -- 646        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0040",  -- 647        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0020",  -- 648        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0010",  -- 649        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0008",  -- 650        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0004",  -- 651        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0002",  -- 652        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0001",  -- 653        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0000",  -- 654        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0000",  -- 655        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0000",  -- 656 ax     0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 657        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"2777",  -- 658        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0028",  -- 659        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 660        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 661        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 662        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 663        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 664        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 665        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"CDA3",  -- 666        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0063",  -- 667        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 668        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 669        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 670        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 671        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 672
        x"0000",  -- 673
        x"0000",  -- 674
        x"0000",  -- 675
        x"0000",  -- 676
        x"0000",  -- 677
        x"0000",  -- 678
        x"0000",  -- 679
        x"0000",  -- 680
        x"0000",  -- 681
        x"0000",  -- 682
        x"0000",  -- 683
        x"0000",  -- 684
        x"0000",  -- 685
        x"0000",  -- 686
        x"0000",  -- 687
        x"0000",  -- 688
        x"0000",  -- 689
        x"0000",  -- 690
        x"0000",  -- 691
        x"0000",  -- 692
        x"0000",  -- 693
        x"0000",  -- 694
        x"0000",  -- 695
        x"0000",  -- 696
        x"0000",  -- 697
        x"0000",  -- 698
        x"0000",  -- 699
        x"0000",  -- 700
        x"0000",  -- 701
        x"0000",  -- 702
        x"0000",  -- 703
        x"0000",  -- 704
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
        x"0000",  -- 744
        x"0000",  -- 745
        x"0000",  -- 746
        x"0000",  -- 747
        x"0000",  -- 748
        x"0000",  -- 749
        x"0000",  -- 750
        x"0000",  -- 751
        x"0000",  -- 752
        x"0000",  -- 753
        x"0000",  -- 754
        x"0000",  -- 755
        x"0000",  -- 756
        x"0000",  -- 757
        x"0000",  -- 758
        x"0000",  -- 759
        x"0000",  -- 760
        x"0000",  -- 761
        x"0000",  -- 762
        x"0000",  -- 763
        x"0000",  -- 764
        x"0000",  -- 765
        x"0000",  -- 766
        x"0000",  -- 767
        x"0000",  -- 768
        x"0000",  -- 769
        x"0000",  -- 770
        x"0000",  -- 771
        x"0000",  -- 772
        x"0000",  -- 773
        x"0000",  -- 774
        x"0000",  -- 775
        x"0000",  -- 776
        x"0000",  -- 777
        x"0000",  -- 778
        x"0000",  -- 779
        x"0000",  -- 780
        x"0000",  -- 781
        x"0000",  -- 782
        x"0000",  -- 783
        x"0000",  -- 784
        x"0000",  -- 785
        x"0000",  -- 786
        x"0000",  -- 787
        x"0000",  -- 788
        x"0000",  -- 789
        x"0000",  -- 790
        x"0000",  -- 791
        x"0000",  -- 792
        x"0000",  -- 793
        x"0000",  -- 794
        x"0000",  -- 795
        x"0000",  -- 796
        x"0000",  -- 797
        x"0000",  -- 798
        x"0000",  -- 799
        x"0000",  -- 800
        x"0000",  -- 801
        x"0000",  -- 802
        x"0000",  -- 803
        x"0000",  -- 804
        x"0000",  -- 805
        x"0000",  -- 806
        x"0000",  -- 807
        x"0000",  -- 808
        x"0000",  -- 809
        x"0000",  -- 810
        x"0000",  -- 811
        x"0000",  -- 812
        x"0000",  -- 813
        x"0000",  -- 814
        x"0000",  -- 815
        x"0000",  -- 816
        x"0000",  -- 817
        x"0000",  -- 818
        x"0000",  -- 819
        x"0000",  -- 820
        x"0000",  -- 821
        x"0000",  -- 822
        x"0000",  -- 823
        x"0000",  -- 824
        x"0000",  -- 825
        x"0000",  -- 826
        x"0000",  -- 827
        x"0000",  -- 828
        x"0000",  -- 829
        x"0000",  -- 830
        x"0000",  -- 831
        x"0000",  -- 832
        x"0000",  -- 833
        x"0000",  -- 834
        x"0000",  -- 835
        x"0000",  -- 836
        x"0000",  -- 837
        x"0000",  -- 838
        x"0000",  -- 839
        x"0000",  -- 840
        x"0000",  -- 841
        x"0000",  -- 842
        x"0000",  -- 843
        x"0000",  -- 844
        x"0000",  -- 845
        x"0000",  -- 846
        x"0000",  -- 847
        x"0000",  -- 848
        x"0000",  -- 849
        x"0000",  -- 850
        x"0000",  -- 851
        x"0000",  -- 852
        x"0000",  -- 853
        x"0000",  -- 854
        x"0000",  -- 855
        x"0000",  -- 856
        x"0000",  -- 857
        x"0000",  -- 858
        x"0000",  -- 859
        x"0000",  -- 860
        x"0000",  -- 861
        x"0000",  -- 862
        x"0000",  -- 863
        x"0000",  -- 864
        x"0000",  -- 865
        x"0000",  -- 866
        x"0000",  -- 867
        x"0000",  -- 868
        x"0000",  -- 869
        x"0000",  -- 870
        x"0000",  -- 871
        x"0000",  -- 872
        x"0000",  -- 873
        x"0000",  -- 874
        x"0000",  -- 875
        x"0000",  -- 876
        x"0000",  -- 877
        x"0000",  -- 878
        x"0000",  -- 879
        x"0000",  -- 880
        x"0000",  -- 881
        x"0000",  -- 882
        x"0000",  -- 883
        x"0000",  -- 884
        x"0000",  -- 885
        x"0000",  -- 886
        x"0000",  -- 887
        x"0000",  -- 888
        x"0000",  -- 889
        x"0000",  -- 890
        x"0000",  -- 891
        x"0000",  -- 892
        x"0000",  -- 893
        x"0000",  -- 894
        x"0000",  -- 895
        x"0000",  -- 896
        x"0000",  -- 897
        x"0000",  -- 898
        x"0000",  -- 899
        x"0000",  -- 900
        x"0000",  -- 901
        x"0000",  -- 902
        x"0000",  -- 903
        x"0000",  -- 904
        x"0000",  -- 905
        x"0000",  -- 906
        x"0000",  -- 907
        x"0000",  -- 908
        x"0000",  -- 909
        x"0000",  -- 910
        x"0000",  -- 911
        x"0000",  -- 912
        x"0000",  -- 913
        x"0000",  -- 914
        x"0000",  -- 915
        x"0000",  -- 916
        x"0000",  -- 917
        x"0000",  -- 918
        x"0000",  -- 919
        x"0000",  -- 920
        x"0000",  -- 921
        x"0000",  -- 922
        x"0000",  -- 923
        x"0000",  -- 924
        x"0000",  -- 925
        x"0000",  -- 926
        x"0000",  -- 927
        x"0000",  -- 928
        x"0000",  -- 929
        x"0000",  -- 930
        x"0000",  -- 931
        x"0000",  -- 932
        x"0000",  -- 933
        x"0000",  -- 934
        x"0000",  -- 935
        x"0000",  -- 936
        x"0000",  -- 937
        x"0000",  -- 938
        x"0000",  -- 939
        x"0000",  -- 940
        x"0000",  -- 941
        x"0000",  -- 942
        x"0000",  -- 943
        x"0000",  -- 944
        x"0000",  -- 945
        x"0000",  -- 946
        x"0000",  -- 947
        x"0000",  -- 948
        x"0000",  -- 949
        x"0000",  -- 950
        x"0000",  -- 951
        x"0000",  -- 952
        x"0000",  -- 953
        x"0000",  -- 954
        x"0000",  -- 955
        x"0000",  -- 956
        x"0000",  -- 957
        x"0000",  -- 958
        x"0000",  -- 959
        x"0000",  -- 960
        x"0000",  -- 961
        x"0000",  -- 962
        x"0000",  -- 963
        x"0000",  -- 964
        x"0000",  -- 965
        x"0000",  -- 966
        x"0000",  -- 967
        x"0000",  -- 968
        x"0000",  -- 969
        x"0000",  -- 970
        x"0000",  -- 971
        x"0000",  -- 972
        x"0000",  -- 973
        x"0000",  -- 974
        x"0000",  -- 975
        x"0000",  -- 976 fl     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 977        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 978        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 979        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 980        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 981        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 982        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 983        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 984        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 985        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 986        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 987        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 988        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 989        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 990        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 991        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 992 tl     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 993        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 994        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 995        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 996        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 997        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 998        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 999        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1000        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1001        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1002        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1003        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1004        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1005        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1006        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1007        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1008 bl     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1009        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1010        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1011        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1012        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1013        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1014        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1015        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1016        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1017        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1018        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1019        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1020        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1021        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 1022        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000"   -- 1023        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        -- >>>
    );
    ---------------------------------------------------------------------------

    signal s_lgxq, s_lgyq, s_anq, s_coq, s_pfeq, s_pfoq, s_stq, s_plq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_lvq, s_c1xq, s_c1yq, s_c2xq, s_c2yq, s_raq, s_rbq, s_rcq, s_rdq, s_pmq : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_lv  : signal is true;
    attribute no_rw_check of r_c1x : signal is true;
    attribute no_rw_check of r_c1y : signal is true;
    attribute no_rw_check of r_c2x : signal is true;
    attribute no_rw_check of r_c2y : signal is true;
    attribute no_rw_check of r_ra  : signal is true;
    attribute no_rw_check of r_rb  : signal is true;
    attribute no_rw_check of r_rc  : signal is true;
    attribute no_rw_check of r_rd  : signal is true;
    attribute no_rw_check of r_pm  : signal is true;

    -- timing class
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_cls  : std_logic_vector(2 downto 0) := "000";
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
    signal s_vstep : unsigned(2 downto 0) := "010";                  -- units a pixel, in halves
    signal k_dl   : unsigned(5 downto 0) := to_unsigned(8, 6);       -- 8 x lines of the 1080 in a line
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);  -- width - 1
    signal s_wh2  : unsigned(10 downto 0) := to_unsigned(958, 11);   -- half the width - 2
    signal s_hh1  : unsigned(9 downto 0) := to_unsigned(539, 10);    -- half the field's lines - 1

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
    signal o_a8   : signed(7 downto 0) := (others => '0');
    signal o_ok   : std_logic := '0';
    signal s4_oy  : unsigned(7 downto 0) := to_unsigned(16, 8);

    -- syncs and avid on their way out
    signal p_av   : std_logic_vector(C_LAT - 1 downto 45) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto 42) := (others => '1');

    -- the view
    signal q_dx, q_dy : signed(16 downto 0) := (others => '0');      -- a step across
    signal xa, ya, x_op, y_op : unsigned(30 downto 0) := (others => '0');
    signal a_ci, a_d1, a_run, a_end, a_neg, a_clr, a_ex, a_ey : std_logic := '0';
    signal a_sl, a_sh : std_logic_vector(1 downto 0) := "00";
    signal a_n    : unsigned(10 downto 0) := (others => '0');
    signal a_ln   : unsigned(10 downto 0) := (others => '0');
    signal l_req, l_fl, l_bot, l_dv, l_ax : std_logic := '0';
    signal l_rd   : std_logic;
    signal l_k    : unsigned(3 downto 0) := (others => '0');
    signal l_adr  : unsigned(9 downto 0);
    signal b_y    : std_logic := '0';                                -- odd line

    -- squares
    type t_ax11 is array (0 to 1) of unsigned(10 downto 0);
    type t_fa   is array (0 to 3) of t_ax11;
    signal q_f0, q_f1, q_f2, q_f3, q_n1, q_n2, q_n3 : t_ax11 := (others => (others => '0'));
    signal q_fa   : t_fa;
    type t_g6  is array (0 to 1) of unsigned(11 downto 0);
    type t_g8  is array (0 to 1) of unsigned(15 downto 0);
    type t_g10 is array (0 to 1) of unsigned(19 downto 0);
    signal q_g6   : t_g6  := (others => (others => '0'));
    signal q_g8   : t_g8  := (others => (others => '0'));
    signal q_g10  : t_g10 := (others => (others => '0'));
    type t_sq  is array (4 to 10) of unsigned(13 downto 0);
    type t_sqa is array (0 to 1) of t_sq;
    signal q_s    : t_sqa := (others => (others => (others => '0')));     -- the squares / 2^(k - 3): k + 4 bits
    type t_e   is array (4 to 10) of unsigned(14 downto 0);
    signal q_e    : t_e := (others => (others => '0'));                    -- x squared + y squared
    signal h_a, h_b, h_a1, h_b1, h_a2, h_b2, h_a3, h_b3 : std_logic_vector(4 to 10) := (others => '0');
    signal h_hole : std_logic := '0';

    -- hashes
    type t_al  is array (0 to 6) of unsigned(3 downto 0);
    type t_v16 is array (0 to 6) of unsigned(15 downto 0);
    type t_v9  is array (0 to 6) of unsigned(8 downto 0);
    signal s_al   : t_al := (others => (others => '0'));
    signal h_v0, h_v1, h_v2 : t_v16 := (others => (others => '0'));
    signal h_c    : t_v9 := (others => (others => '0'));
    signal s_pres, s_cls1, s_pres1, s_clsq, s_hit : std_logic_vector(0 to 6) := (others => '0');

    -- stems
    type t_sga is array (0 to 2) of std_logic_vector(1 to 5);
    signal s_sga  : t_sga;
    signal s_sg1, s_sg2 : std_logic_vector(1 to 5) := (others => '0');
    signal st_h, st_d, s_sth, s_std : std_logic_vector(1 to 5) := (others => '0');

    -- the winner
    signal m_lev, m_sh : unsigned(2 downto 0) := (others => '0');
    signal m_kind : std_logic_vector(1 downto 0) := "00";
    type t_m3 is array (14 to 19) of unsigned(2 downto 0);
    signal m_sq   : t_m3 := (others => (others => '0'));
    signal m_l6   : std_logic_vector(14 to 20) := (others => '0');
    type t_k2 is array (14 to 20) of std_logic_vector(1 downto 0);
    signal m_kq   : t_k2 := (others => "00");
    signal m_lev1 : unsigned(2 downto 0) := (others => '0');

    -- its cell
    signal n_c1x, n_c1y : unsigned(14 downto 0) := (others => '0');
    signal n_ix, n_iy : unsigned(8 downto 0) := (others => '0');
    signal n_al   : unsigned(3 downto 0) := (others => '0');
    signal n_v0, n_v1, n_v2, n_c, n_d : unsigned(15 downto 0) := (others => '0');
    signal n_c2x, n_c2y : unsigned(15 downto 0) := (others => '0');
    signal n_j    : unsigned(7 downto 0) := (others => '0');
    signal n_lx, n_ly : signed(10 downto 0) := (others => '0');
    signal n_jx, n_jy : signed(11 downto 0) := (others => '0');
    signal n_dx, n_dy : signed(11 downto 0) := (others => '0');
    signal n_cls  : std_logic := '0';
    signal s_rad  : std_logic_vector(15 downto 0);

    -- the flower's hash at t33
    signal a_pick : std_logic_vector(3 downto 0) := (others => '0');
    signal a_rot  : unsigned(2 downto 0) := (others => '0');
    signal a_spin : std_logic_vector(1 downto 0) := "00";
    signal a_rk   : std_logic_vector(2 downto 0) := "000";
    signal a_green, a_lev6, a_fl, a_cls : std_logic := '0';
    signal a4_w, a5_w : std_logic_vector(7 downto 0) := (others => '0');   -- ramp / kind, flower, green, variant on to t35

    -- log radius and angle
    type t_u4x2  is array (0 to 1) of unsigned(3 downto 0);
    type t_u8x2  is array (0 to 1) of unsigned(7 downto 0);
    type t_u9x2  is array (0 to 1) of unsigned(8 downto 0);
    type t_u13x2 is array (0 to 1) of unsigned(12 downto 0);
    type t_v3x2  is array (0 to 1) of std_logic_vector(2 downto 0);
    signal u_ax, u_ax1 : t_ax11 := (others => (others => '0'));
    signal u_p, u_p0, u_p1, u_p2 : t_u4x2 := (others => (others => '0'));
    signal u_la   : t_u8x2 := (others => (others => '0'));
    signal u_lf0, u_lf1, u_lf2 : t_v3x2 := (others => "000");
    signal u_lg   : t_u9x2 := (others => (others => '0'));
    signal u_l, u_l1 : t_u13x2 := (others => (others => '0'));
    signal u_u    : signed(13 downto 0) := (others => '0');
    signal u_sx, u_sy : std_logic_vector(22 to 29) := (others => '0');
    signal u_aa   : unsigned(8 downto 0) := (others => '0');
    signal u_ca   : unsigned(7 downto 0) := (others => '0');
    signal u_fr, u_fr1, u_fr2 : unsigned(2 downto 0) := (others => '0');
    signal u_z1, u_z1a, u_z1b, u_z1c, u_sw : std_logic := '0';
    signal u_lhi  : unsigned(12 downto 0) := (others => '0');
    signal u_an, u_co : std_logic_vector(15 downto 0) := (others => '0');
    signal u_pa   : unsigned(8 downto 0) := (others => '0');
    signal u_pc   : unsigned(7 downto 0) := (others => '0');
    signal u_av, u_a10 : unsigned(9 downto 0) := (others => '0');
    signal u_cv, u_cor : unsigned(8 downto 0) := (others => '0');
    signal d_lhi  : unsigned(12 downto 0) := (others => '0');
    signal d_sw, d_sx, d_sy : std_logic := '0';
    signal u_th, u_rs, u_th1, u_lr, u_lrs : unsigned(12 downto 0) := (others => '0');
    signal u_q    : signed(13 downto 0) := (others => '0');

    -- the design
    signal d_n    : unsigned(4 downto 0) := (others => '0');
    signal d_w    : unsigned(3 downto 0) := (others => '0');
    signal d_two  : std_logic := '0';
    type t_sh2 is array (35 to 37) of std_logic_vector(2 downto 0);
    signal d_shq  : t_sh2 := (others => "000");
    type t_dc2 is array (35 to 42) of std_logic_vector(1 downto 0);
    signal d_dcq  : t_dc2 := (others => "00");
    signal d_lfq  : std_logic_vector(35 to 38) := (others => '0');

    -- petals
    type t_u10x2 is array (0 to 1) of unsigned(9 downto 0);
    type t_u11x2 is array (0 to 1) of unsigned(10 downto 0);
    type t_u12x2 is array (0 to 1) of unsigned(11 downto 0);
    type t_u4p   is array (0 to 1) of unsigned(3 downto 0);
    type t_s10x2 is array (0 to 1) of signed(9 downto 0);
    type t_s15x2 is array (0 to 1) of signed(14 downto 0);
    type t_s8x2  is array (0 to 1) of signed(7 downto 0);
    type t_u5x2  is array (0 to 1) of unsigned(4 downto 0);
    type t_u3x2  is array (0 to 1) of unsigned(2 downto 0);
    type t_v16x2 is array (0 to 1) of std_logic_vector(15 downto 0);
    signal e_m0   : unsigned(12 downto 0) := (others => '0');
    signal e_m1   : unsigned(9 downto 0) := (others => '0');
    signal e_q2, c_q2 : signed(13 downto 0) := (others => '0');
    signal e_ph   : unsigned(12 downto 0) := (others => '0');
    signal e_pa   : t_u9x2;
    signal e_fr, e_fr1 : t_u4p := (others => (others => '0'));
    type t_vq is array (38 to 44) of std_logic_vector(1 downto 0);
    signal e_vq   : t_vq := (others => "00");
    signal e_pf   : t_v16x2 := (others => (others => '0'));
    signal e_cc   : t_u10x2 := (others => (others => '0'));
    signal e_x    : t_s10x2 := (others => (others => '0'));
    signal e_v0   : t_u11x2 := (others => (others => '0'));
    signal e_m    : t_u12x2 := (others => (others => '0'));
    signal e_p    : t_s15x2 := (others => (others => '0'));
    signal f_k, f_k1 : t_s8x2 := (others => (others => '0'));
    signal f_tf, f_tf1 : t_u5x2 := (others => (others => '0'));
    signal f_sh, f_sh1 : t_u3x2 := (others => (others => '0'));
    signal f_rm, f_rm1 : std_logic_vector(0 to 1) := "00";
    signal f_odd  : std_logic := '0';
    signal g_k    : signed(7 downto 0) := (others => '0');
    signal g_tf, h_tf : unsigned(4 downto 0) := (others => '0');
    signal g_sh, h_sh : unsigned(2 downto 0) := (others => '0');
    signal g_rim, g_vein, g_odd, h_rim, h_vein, h_odd, h_heart, h_lw, h_m1 : std_logic := '0';
    signal h_k2   : unsigned(1 downto 0) := "00";

    -- design and hash at t45, t46
    signal b_w    : unsigned(3 downto 0) := (others => '0');
    signal b_two, b_fl, b_green, b1_two, b1_fl, b1_green : std_logic := '0';
    signal b_rk, b1_rk : unsigned(2 downto 0) := (others => '0');
    signal b_var, b1_var : unsigned(2 downto 0) := (others => '0');

    -- shade and colour
    signal i_sh5  : unsigned(4 downto 0) := (others => '0');
    signal i_ramp, i_set, i_shd, i_shd1 : unsigned(2 downto 0) := (others => '0');
    signal i_lc, i_lc1 : std_logic_vector(1 downto 0) := "00";
    signal i_pa   : unsigned(8 downto 0) := (others => '0');
    signal i_gl, i_gg, i_y : unsigned(5 downto 0) := (others => '0');
    signal i_u, i_v : signed(4 downto 0) := (others => '0');
    signal i_py   : unsigned(11 downto 0) := (others => '0');
    signal i_pu, i_pv : signed(10 downto 0) := (others => '0');

    -- the camera
    signal c_lp   : unsigned(14 downto 0) := (others => '0');
    signal c_avq  : std_logic := '0';
    signal c_dk, g_dk : unsigned(5 downto 0) := (others => '0');
    signal c_cq   : unsigned(9 downto 0) := (others => '0');
    signal g_y    : unsigned(9 downto 0) := (others => '0');
    signal g_pk   : unsigned(11 downto 0) := (others => '0');
    signal g_g    : unsigned(6 downto 0) := (others => '0');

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
    signal c_ng, c_gr, c_hold : std_logic;
    signal w_x, w_go, w_dy, w_fc, w_dx, w_lrs, w_lr0, w_hh, w_ts, w_tt, w_gd, w_sp, w_dn, w_ee, w_jj, w_pl, w_js, w_kg, w_kc : std_logic;
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s
    signal s_lr0, s_lrs, s_lr0b, s_lrsb : unsigned(12 downto 0) := (others => '0');
    signal s_hh, s_tt : unsigned(13 downto 0) := (others => '0');
    signal s_ts   : unsigned(7 downto 0) := (others => '0');
    signal s_gd, s_pl : unsigned(2 downto 0) := (others => '0');
    signal s_sp   : unsigned(12 downto 0) := (others => '0');
    signal s_dn   : unsigned(6 downto 0) := to_unsigned(40, 7);
    signal s_e    : unsigned(3 downto 0) := (others => '0');
    signal s_jj, s_js : unsigned(7 downto 0) := (others => '0');
    signal s_kg   : unsigned(5 downto 0) := (others => '0');
    signal s_kc   : unsigned(3 downto 0) := (others => '0');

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
                when 0 =>                                                          -- 480i
                    s_cls <= "100"; s_wm1 <= to_unsigned(719, 11);  s_wh2 <= to_unsigned(358, 11); s_hh1 <= to_unsigned(119, 10);
                    k_dl  <= to_unsigned(36, 6); s_vstep <= "100";
                when 4 =>                                                          -- 480p
                    s_cls <= "011"; s_wm1 <= to_unsigned(719, 11);  s_wh2 <= to_unsigned(358, 11); s_hh1 <= to_unsigned(239, 10);
                    k_dl  <= to_unsigned(18, 6); s_vstep <= "100";
                when 8 =>                                                          -- 576i
                    s_cls <= "110"; s_wm1 <= to_unsigned(719, 11);  s_wh2 <= to_unsigned(358, 11); s_hh1 <= to_unsigned(143, 10);
                    k_dl  <= to_unsigned(30, 6); s_vstep <= "100";
                when 12 =>                                                         -- 576p
                    s_cls <= "101"; s_wm1 <= to_unsigned(719, 11);  s_wh2 <= to_unsigned(358, 11); s_hh1 <= to_unsigned(287, 10);
                    k_dl  <= to_unsigned(15, 6); s_vstep <= "100";
                when 5 | 6 | 14 =>                                                 -- 720p
                    s_cls <= "010"; s_wm1 <= to_unsigned(1279, 11); s_wh2 <= to_unsigned(638, 11); s_hh1 <= to_unsigned(359, 10);
                    k_dl  <= to_unsigned(12, 6); s_vstep <= "011";
                when 1 | 2 | 10 =>                                                 -- 1080i
                    s_cls <= "001"; s_wm1 <= to_unsigned(1919, 11); s_wh2 <= to_unsigned(958, 11); s_hh1 <= to_unsigned(269, 10);
                    k_dl  <= to_unsigned(16, 6); s_vstep <= "010";
                when others =>                                                     -- 1080p
                    s_cls <= "000"; s_wm1 <= to_unsigned(1919, 11); s_wh2 <= to_unsigned(958, 11); s_hh1 <= to_unsigned(539, 10);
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
    begin
        if rising_edge(clk) then
            -- the line's place down the picture, and from it the three phases at the line's start (1024 a period)
            if s_fld = '1' then
                o_ky <= (others => '0');
            elsif a_end = '1' then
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
                o_s <= signed('1' & f_sq6(o_t)) + 4;                      -- -(124 - sq)
            else
                o_s <= to_signed(124, 8) - signed('0' & f_sq6(o_t));
            end if;

            if o_ph = 2 then
                o_acc <= to_signed(160, 11);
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

            if o_ok = '1' and o_ph = 3 then
                v_v := signed(resize(o_r, 10)) + resize(o_a8, 10) + 56;
                if v_v < 16 then
                    s4_oy <= to_unsigned(16, 8);
                elsif v_v > 235 then
                    s4_oy <= to_unsigned(235, 8);
                else
                    s4_oy <= unsigned(v_v(7 downto 0));
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The live picture's ring: written with light and avid at t5, syncs at t2; light and avid come out at t45, syncs at t42.
    -- From there on flip-flops.
    ---------------------------------------------------------------------------
    p_rlv : process(clk)
    begin
        if rising_edge(clk) then
            r_lv(to_integer(s_wp)) <= "000" & std_logic_vector(s5_y) & s_av5 & s2_vs & s2_hs;
            s_lvq <= r_lv(to_integer(s_wp - 39));
        end if;
    end process;

    p_syn : process(clk)
    begin
        if rising_edge(clk) then
            p_hs(C_LAT - 1 downto 43) <= p_hs(C_LAT - 2 downto 42);
            p_vs(C_LAT - 1 downto 43) <= p_vs(C_LAT - 2 downto 42);
            p_av(C_LAT - 1 downto 46) <= p_av(C_LAT - 2 downto 45);
            if p_av(49) = '1' and p_av(48) = '0' then                     -- a line has passed the palette
                b_y <= not b_y;
            end if;
        end if;
    end process;
    p_hs(42) <= s_lvq(0);
    p_vs(42) <= s_lvq(1);
    p_av(45) <= s_lvq(2);

    ---------------------------------------------------------------------------
    -- The view. A line: W steps of (q_dx, q_dy), the first in the clock in which pixel 0 is at t5; with Mirror backwards to the middle, then
    -- forwards. After the line a list of 16 words from the processor's memory is added (a line down, the line's width back), and after the
    -- processor's "go" the adders are cleared and the field's list is added: so no place has to be kept but the one the adders hold.
    -- A list's words: x in 0 .. 7, y in 8 .. 15; even ones are added to bits 15 .. 0, odd ones to bits 30 .. 16.
    ---------------------------------------------------------------------------
    c_hold <= l_req;
    l_rd   <= c_gr;
    l_adr  <= "1111" & (not l_fl) & (l_fl or l_bot) & l_k;

    p_view : process(clk)
        variable v_n  : std_logic;
        variable v_sx, v_sy : unsigned(31 downto 0);
    begin
        if rising_edge(clk) then
            a_d1  <= g_go;
            a_end <= '0';
            if a_d1 = '1' then
                a_run <= '1';
                a_n   <= (others => '0');
            elsif a_run = '1' then
                a_n <= a_n + 1;
                if a_n = s_wm1 then
                    a_run <= '0';
                    a_end <= '1';
                end if;
            end if;

            -- the lists; a_ln counts the lines of the upper half
            a_clr <= w_go;
            if w_go = '1' then
                l_req <= '1';
                l_fl  <= '1';
                a_ln  <= '0' & s_hh1;
            elsif a_end = '1' then
                l_req <= '1';
                l_fl  <= '0';
                l_bot <= a_ln(10);
                if a_ln(10) = '0' then
                    a_ln <= a_ln - 1;
                end if;
            elsif l_rd = '1' and l_k = 15 then
                l_req <= '0';
            end if;
            if l_rd = '1' then
                l_k <= l_k + 1;
            end if;
            l_dv <= l_rd;
            l_ax <= l_k(3);
            a_ex <= l_dv and not l_ax;
            a_ey <= l_dv and l_ax;

            -- what the adders take in the clock after next: a list's word, or the step (Mirror: its opposite up to the middle)
            v_n := a_neg;
            if a_run = '0' then
                v_n := s_sw(0);
            elsif a_n = s_wh2 then
                v_n := '0';
            end if;
            a_neg <= v_n;
            if l_rd = '1' then
                a_sl <= (others => not l_k(0));
                a_sh <= (others => l_k(0));
            else
                a_sl <= v_n & not v_n;
                a_sh <= v_n & not v_n;
            end if;

            case a_sl is
                when "01"   => x_op(15 downto 0) <= unsigned(q_dx(15 downto 0));
                               y_op(15 downto 0) <= unsigned(q_dy(15 downto 0));
                when "10"   => x_op(15 downto 0) <= not unsigned(q_dx(15 downto 0));
                               y_op(15 downto 0) <= not unsigned(q_dy(15 downto 0));
                when "11"   => x_op(15 downto 0) <= unsigned(s_pmq);
                               y_op(15 downto 0) <= unsigned(s_pmq);
                when others => x_op(15 downto 0) <= (others => '0');
                               y_op(15 downto 0) <= (others => '0');
            end case;
            case a_sh is
                when "01"   => x_op(30 downto 16) <= (others => q_dx(16));
                               y_op(30 downto 16) <= (others => q_dy(16));
                when "10"   => x_op(30 downto 16) <= (others => not q_dx(16));
                               y_op(30 downto 16) <= (others => not q_dy(16));
                when "11"   => x_op(30 downto 16) <= unsigned(s_pmq(14 downto 0));
                               y_op(30 downto 16) <= unsigned(s_pmq(14 downto 0));
                when others => x_op(30 downto 16) <= (others => '0');
                               y_op(30 downto 16) <= (others => '0');
            end case;
            a_ci <= a_sl(1) and not a_sl(0);

            v_sx := (xa & '1') + (x_op & a_ci);
            v_sy := (ya & '1') + (y_op & a_ci);
            if a_clr = '1' then
                xa <= (others => '0');
            elsif a_run = '1' or a_ex = '1' then
                xa <= v_sx(31 downto 1);
            end if;
            if a_clr = '1' then
                ya <= (others => '0');
            elsif a_run = '1' or a_ey = '1' then
                ya <= v_sy(31 downto 1);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Squares. Grid L's cell is 2^(23 - L) units wide and its flowers sit on the corners, so the place inside the cell is the signed number
    -- in bits 22 - L .. of the place; the tests use its upper k + 1 bits, k = 10 - L (bits 22 .. 12 for all grids: q_f*). The square of the
    -- low k bits gives the square of the low k + 1, and the square of the signed k + 1: one short add each, with the stored inverse (q_n*)
    -- for the subtraction. S_k is at t6 (k = 4, 5), t7 (6, 7), t8 (8, 9), t9 (10); kept / 2^(k - 3).
    ---------------------------------------------------------------------------
    q_f0(0) <= xa(22 downto 12);
    q_f0(1) <= ya(22 downto 12);
    q_fa(0) <= q_f0;
    q_fa(1) <= q_f1;
    q_fa(2) <= q_f2;
    q_fa(3) <= q_f3;

    p_sq : process(clk)
        variable v_f   : unsigned(10 downto 0);
        variable v_g4  : unsigned(7 downto 0);
        variable v_g5  : unsigned(9 downto 0);
        variable v_g6  : unsigned(11 downto 0);
        variable v_g7  : unsigned(13 downto 0);
        variable v_g8  : unsigned(15 downto 0);
        variable v_g9  : unsigned(17 downto 0);
        variable v_g10 : unsigned(19 downto 0);
        variable v_s4  : unsigned(8 downto 0);
        variable v_s5  : unsigned(10 downto 0);
        variable v_s6  : unsigned(12 downto 0);
        variable v_s7  : unsigned(14 downto 0);
        variable v_s8  : unsigned(16 downto 0);
        variable v_s9  : unsigned(18 downto 0);
        variable v_s10 : unsigned(20 downto 0);
    begin
        if rising_edge(clk) then
            for a in 0 to 1 loop
                -- t6
                v_f   := q_f0(a);
                v_g4  := f_sq4(v_f(3 downto 0));
                v_g5  := f_gn(v_g4, v_f(3 downto 0), v_f(4));
                v_g6  := f_gn(v_g5, v_f(4 downto 0), v_f(5));
                v_s4  := f_sn(v_g4, not v_f(3 downto 0), v_f(4));
                v_s5  := f_sn(v_g5, not v_f(4 downto 0), v_f(5));
                q_g6(a)   <= v_g6;
                q_s(a)(4) <= resize(v_s4(8 downto 1), 14);
                q_s(a)(5) <= resize(v_s5(10 downto 2), 14);
                q_f1(a)   <= v_f;
                q_n1(a)   <= not v_f;
                -- t7
                v_g7  := f_gn(q_g6(a), q_f1(a)(5 downto 0), q_f1(a)(6));
                v_g8  := f_gn(v_g7, q_f1(a)(6 downto 0), q_f1(a)(7));
                v_s6  := f_sn(q_g6(a), q_n1(a)(5 downto 0), q_f1(a)(6));
                v_s7  := f_sn(v_g7, q_n1(a)(6 downto 0), q_f1(a)(7));
                q_g8(a)   <= v_g8;
                q_s(a)(6) <= resize(v_s6(12 downto 3), 14);
                q_s(a)(7) <= resize(v_s7(14 downto 4), 14);
                q_f2(a)   <= q_f1(a);
                q_n2(a)   <= q_n1(a);
                -- t8
                v_g9  := f_gn(q_g8(a), q_f2(a)(7 downto 0), q_f2(a)(8));
                v_g10 := f_gn(v_g9, q_f2(a)(8 downto 0), q_f2(a)(9));
                v_s8  := f_sn(q_g8(a), q_n2(a)(7 downto 0), q_f2(a)(8));
                v_s9  := f_sn(v_g9, q_n2(a)(8 downto 0), q_f2(a)(9));
                q_g10(a)  <= v_g10;
                q_s(a)(8) <= resize(v_s8(16 downto 5), 14);
                q_s(a)(9) <= resize(v_s9(18 downto 6), 14);
                q_f3(a)   <= q_f2(a);
                q_n3(a)   <= q_n2(a);
                -- t9
                v_s10 := f_sn(q_g10(a), q_n3(a)(9 downto 0), q_f3(a)(10));
                q_s(a)(10) <= v_s10(20 downto 7);
            end loop;

            -- the distance squared, a stage after the squares; a stage later: inside a full flower's disc (h_a), inside a small one's (h_b,
            -- half the area). The smallest grid's sprouts have their own radius; the largest grid's flowers have a hole
            for k in 4 to 10 loop
                q_e(k) <= resize(q_s(0)(k), 15) + resize(q_s(1)(k), 15);
            end loop;
            for k in 5 to 10 loop
                h_a(k) <= '0';
                h_b(k) <= '0';
                if q_e(k) <= shift_right(resize(s_tt, 15), 10 - k) then
                    h_a(k) <= '1';
                end if;
                if q_e(k) <= shift_right(resize(s_tt, 15), 11 - k) then
                    h_b(k) <= '1';
                end if;
            end loop;
            h_a(4) <= '0';
            h_b(4) <= '0';
            if q_e(4) <= resize(s_ts, 15) then
                h_a(4) <= '1';
            end if;
            if q_e(4) <= resize(s_ts(7 downto 1), 15) then
                h_b(4) <= '1';
            end if;
            h_hole <= '0';
            if q_e(10) >= resize(s_hh, 15) then
                h_hole <= '1';
            end if;
            h_a1 <= h_a; h_a2 <= h_a1; h_a3 <= h_a2;
            h_b1 <= h_b; h_b2 <= h_b1; h_b3 <= h_b2;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Seven hashes. The cell's number: 8 bits an axis, rounded (the flowers sit on the corners); the grid's number (s_al = octaves travelled
    -- + L, 4 bits) is the key. Three rounds of add-rotate-xor: t6 key, t7, t8, t9; t10: is there a flower (Density), of which class; t11.
    ---------------------------------------------------------------------------
    p_hash : process(clk)
        variable v_ix, v_iy : unsigned(7 downto 0);
        variable v_c : unsigned(15 downto 0);
    begin
        if rising_edge(clk) then
            for L in 0 to 6 loop
                v_ix := xa(30 - L downto 23 - L) + ("0000000" & xa(22 - L));
                v_iy := ya(30 - L downto 23 - L) + ("0000000" & ya(22 - L));
                h_v0(L) <= (v_iy & v_ix) xor f_key(s_al(L));
                h_v1(L) <= f_rnd(h_v0(L), 14, 12);
                h_v2(L) <= f_rnd(h_v1(L), 8, 7);
                v_c     := f_rnd(h_v2(L), 6, 11);
                h_c(L)  <= v_c(8 downto 0);
                s_pres(L) <= '0';
                if ('0' & h_c(L)(5 downto 0)) < s_dn then
                    s_pres(L) <= '1';
                end if;
                s_cls1(L)  <= h_c(L)(8);
                s_pres1(L) <= s_pres(L);
                s_clsq(L)  <= s_cls1(L);
            end loop;
            s_sg1 <= s_sga(0);
            s_sg2 <= s_sg1;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Stems, grids 1 .. 5: from the flower's middle down its cell, bent by (down squared) / (2 cells) to the side the cell's number says,
    -- 1/32 cell wide, thinner in the lower half and thinner again in the last quarter. At t11.
    ---------------------------------------------------------------------------
    g_sg : for L in 1 to 5 generate
        s_sga(0)(L) <= xa(23 - L) xor xa(22 - L) xor ya(23 - L) xor ya(22 - L);
    end generate;
    s_sga(1) <= s_sg1;
    s_sga(2) <= s_sg2;

    g_st : for k in 5 to 9 generate
        constant j  : natural := (k - 2) / 2;                              -- S_k is at t(5 + j)
        constant m  : natural := k - 5;                                    -- the stem's half width = 2^m
        constant m1 : natural := f_nn(k - 6);
        constant m2 : natural := f_nn(k - 7);
        signal t_dx : unsigned(k downto 0) := (others => '0');
        signal t_zn : std_logic_vector(2 downto 0) := "000";
        signal t_t  : signed(k + 1 downto 0) := (others => '0');
        signal t_h, t_d : std_logic_vector(0 to 3) := (others => '0');
    begin
        process(clk)
            variable v_x : unsigned(k downto 0);
            variable v_e0, v_e1, v_e2 : std_logic;
        begin
            if rising_edge(clk) then
                -- t(5 + j): the place across, turned round where the stem bends the other way
                v_x  := (others => s_sga(j - 1)(10 - k));
                t_dx <= q_fa(j - 1)(0)(k downto 0) xor v_x;
                -- t(6 + j): its distance from the bent line; how far down
                t_t  <= resize(signed(t_dx), k + 2) - signed(resize(q_s(1)(k)(k + 3 downto 5), k + 2));
                t_zn <= std_logic_vector(q_fa(j)(1)(k downto k - 2));
                -- t(7 + j)
                v_e0 := '1';
                for i in m to k loop
                    if t_t(i) /= t_t(k + 1) then
                        v_e0 := '0';
                    end if;
                end loop;
                v_e1 := v_e0;
                if t_t(m1) /= t_t(k + 1) then
                    v_e1 := '0';
                end if;
                v_e2 := v_e1;
                if t_t(m2) /= t_t(k + 1) then
                    v_e2 := '0';
                end if;
                t_h(0) <= not t_zn(2) and ((not t_zn(1) and v_e0) or (t_zn(1) and not t_zn(0) and v_e1) or (t_zn(1) and t_zn(0) and v_e2));
                t_d(0) <= t_zn(1);
                t_h(1 to 3) <= t_h(0 to 2);
                t_d(1 to 3) <= t_d(0 to 2);
            end if;
        end process;
        st_h(10 - k) <= t_h(4 - j);
        st_d(10 - k) <= t_d(4 - j);
    end generate;

    ---------------------------------------------------------------------------
    -- The winner: t12 who covers the pixel, t13 the largest of them (m_lev; m_sh = how far its cell is from the smallest), or a stem
    -- (m_kind: 3 flower, 2 a stem's upper half, 1 its lower half, 0 ground). Then they wait for the stages that use them.
    ---------------------------------------------------------------------------
    p_win : process(clk)
        variable v_a, v_b, v_any : std_logic;
        variable v_l : unsigned(2 downto 0);
        variable v_k : std_logic_vector(1 downto 0);
    begin
        if rising_edge(clk) then
            for L in 0 to 6 loop
                case L is
                    when 6 | 5  => v_a := h_a3(10 - L); v_b := h_b3(10 - L);
                    when 4 | 3  => v_a := h_a2(10 - L); v_b := h_b2(10 - L);
                    when 2 | 1  => v_a := h_a1(10 - L); v_b := h_b1(10 - L);
                    when others => v_a := h_a(10) and h_hole; v_b := h_b(10) and h_hole;
                end case;
                s_hit(L) <= s_pres1(L) and ((not s_clsq(L) and v_a) or (s_clsq(L) and v_b));
            end loop;
            for L in 1 to 5 loop
                s_sth(L) <= st_h(L) and s_pres1(L) and s_sw(1);
                s_std(L) <= st_d(L);
            end loop;

            v_l   := "110";
            v_any := '0';
            for L in 6 downto 0 loop
                if s_hit(L) = '1' then
                    v_l   := to_unsigned(L, 3);
                    v_any := '1';
                end if;
            end loop;
            v_k := "00";
            for L in 5 downto 1 loop
                if s_sth(L) = '1' then
                    v_k := (not s_std(L)) & s_std(L);
                end if;
            end loop;
            if v_any = '1' then
                v_k := "11";
            end if;
            m_lev  <= v_l;
            m_sh   <= 6 - v_l;
            m_kind <= v_k;

            m_lev1   <= m_lev;
            m_sq(14) <= m_sh;
            m_l6(14) <= m_lev(2) and m_lev(1);
            m_kq(14) <= m_kind;
            for i in 15 to 19 loop
                m_sq(i) <= m_sq(i - 1);
            end loop;
            for i in 15 to 20 loop
                m_l6(i) <= m_l6(i - 1);
                m_kq(i) <= m_kq(i - 1);
            end loop;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The winner's cell. The place waits in two rings: bits 30 .. 16 to t14 (the cell's number: shifted by the grid, hashed again in full:
    -- t16 key, t17, t18, t19 = n_c, a fourth round t20 = n_d), bits 22 .. 7 to t19 (the place inside the cell, 11 bits, t20).
    -- n_c also shifts the flower's middle a little (n_j of 1024, two bits an axis); t21: the place seen from the flower's middle.
    ---------------------------------------------------------------------------
    p_rc1x : process(clk)
    begin
        if rising_edge(clk) then
            r_c1x(to_integer(s_wp)) <= '0' & std_logic_vector(xa(30 downto 16));
            s_c1xq <= r_c1x(to_integer(s_wp - 7));
        end if;
    end process;
    p_rc1y : process(clk)
    begin
        if rising_edge(clk) then
            r_c1y(to_integer(s_wp)) <= '0' & std_logic_vector(ya(30 downto 16));
            s_c1yq <= r_c1y(to_integer(s_wp - 7));
        end if;
    end process;
    p_rc2x : process(clk)
    begin
        if rising_edge(clk) then
            r_c2x(to_integer(s_wp)) <= std_logic_vector(xa(22 downto 7));
            s_c2xq <= r_c2x(to_integer(s_wp - 12));
        end if;
    end process;
    p_rc2y : process(clk)
    begin
        if rising_edge(clk) then
            r_c2y(to_integer(s_wp)) <= std_logic_vector(ya(22 downto 7));
            s_c2yq <= r_c2y(to_integer(s_wp - 12));
        end if;
    end process;

    p_cand : process(clk)
        variable v_n : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- t14
            n_c1x <= unsigned(s_c1xq(14 downto 0));
            n_c1y <= unsigned(s_c1yq(14 downto 0));
            -- t15: the cell's number and the bit below it
            case to_integer(m_sq(14)) is
                when 0      => n_ix <= n_c1x(8 downto 0);  n_iy <= n_c1y(8 downto 0);
                when 1      => n_ix <= n_c1x(9 downto 1);  n_iy <= n_c1y(9 downto 1);
                when 2      => n_ix <= n_c1x(10 downto 2); n_iy <= n_c1y(10 downto 2);
                when 3      => n_ix <= n_c1x(11 downto 3); n_iy <= n_c1y(11 downto 3);
                when 4      => n_ix <= n_c1x(12 downto 4); n_iy <= n_c1y(12 downto 4);
                when 5      => n_ix <= n_c1x(13 downto 5); n_iy <= n_c1y(13 downto 5);
                when others => n_ix <= n_c1x(14 downto 6); n_iy <= n_c1y(14 downto 6);
            end case;
            n_al <= s_e + m_lev1;
            -- t16 .. t20
            n_v0 <= ((n_iy(8 downto 1) + ("0000000" & n_iy(0))) & (n_ix(8 downto 1) + ("0000000" & n_ix(0)))) xor f_key(n_al);
            n_v1 <= f_rnd(n_v0, 14, 12);
            n_v2 <= f_rnd(n_v1, 8, 7);
            n_c  <= f_rnd(n_v2, 6, 11);
            n_d  <= f_rnd(n_c, 9, 15);
            n_cls <= n_c(8);

            -- t19
            n_c2x <= unsigned(s_c2xq);
            n_c2y <= unsigned(s_c2yq);
            if m_l6(18) = '1' then
                n_j <= s_js;
            else
                n_j <= s_jj;
            end if;
            -- t20
            case to_integer(m_sq(19)) is
                when 0      => n_lx <= signed(n_c2x(9 downto 0)) & '0'; n_ly <= signed(n_c2y(9 downto 0)) & '0';
                when 1      => n_lx <= signed(n_c2x(10 downto 0));      n_ly <= signed(n_c2y(10 downto 0));
                when 2      => n_lx <= signed(n_c2x(11 downto 1));      n_ly <= signed(n_c2y(11 downto 1));
                when 3      => n_lx <= signed(n_c2x(12 downto 2));      n_ly <= signed(n_c2y(12 downto 2));
                when 4      => n_lx <= signed(n_c2x(13 downto 3));      n_ly <= signed(n_c2y(13 downto 3));
                when 5      => n_lx <= signed(n_c2x(14 downto 4));      n_ly <= signed(n_c2y(14 downto 4));
                when others => n_lx <= signed(n_c2x(15 downto 5));      n_ly <= signed(n_c2y(15 downto 5));
            end case;
            v_n := "0000" & n_j;
            case n_c(11 downto 10) is
                when "01"   => n_jx <= signed(not v_n);
                when "10"   => n_jx <= signed(v_n);
                when others => n_jx <= (others => '0');
            end case;
            case n_c(13 downto 12) is
                when "01"   => n_jy <= signed(not v_n);
                when "10"   => n_jy <= signed(v_n);
                when others => n_jy <= (others => '0');
            end case;
            -- t21
            n_dx <= resize(n_lx, 12) + n_jx;
            n_dy <= resize(n_ly, 12) + n_jy;
        end if;
    end process;

    -- what the hash says, into a ring at t20 (out at t32): design, green, turn, spin, sprout, ramp (a flower) or kind (none), flower, class
    p_rad : process(n_d, n_cls, m_l6, m_kq, s_sw)
        variable v_rp : std_logic_vector(2 downto 0);
        variable v_fl : std_logic;
    begin
        v_rp := std_logic_vector(n_d(13 downto 11));
        if v_rp(2 downto 1) = "11" then
            v_rp := "00" & v_rp(0);                                       -- six petal ramps
        end if;
        v_fl := m_kq(20)(1) and m_kq(20)(0);
        if v_fl = '0' then
            v_rp := '0' & m_kq(20);
        end if;
        s_rad <= std_logic_vector(n_d(3 downto 0)) & (s_sw(1) and not n_d(10) and not n_d(9)) & std_logic_vector(n_d(6 downto 4))
                 & std_logic_vector(n_d(8 downto 7)) & m_l6(20) & v_rp & v_fl & n_cls;
    end process;

    p_rra : process(clk)
    begin
        if rising_edge(clk) then
            r_ra(to_integer(s_wp)) <= s_rad;
            s_raq <= r_ra(to_integer(s_wp - 11));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Log radius and angle of (n_dx, n_dy). t22 sizes and signs; t23 the highest bit; t24 the bits below it -> table (t25, t26);
    -- t27 the logarithm, 512 an octave; t28 their difference; t29 its size, the longer side; t30 .. t33 two tables of that difference,
    -- each with a slope: the angle inside an eighth of a turn (1024) and what the radius is more than the longer side; t34 the angle
    -- round the turn (8192), the radius; t35 the angle with the flower's own turn (u_th1), the depth below the disc's edge (u_q).
    ---------------------------------------------------------------------------
    p_rlgx : process(clk)
    begin
        if rising_edge(clk) then
            s_lgxq <= r_lgx(to_integer(u_la(0)));
        end if;
    end process;
    p_rlgy : process(clk)
    begin
        if rising_edge(clk) then
            s_lgyq <= r_lgy(to_integer(u_la(1)));
        end if;
    end process;
    p_ran : process(clk)
    begin
        if rising_edge(clk) then
            s_anq <= r_an(to_integer(u_aa));
        end if;
    end process;
    p_rco : process(clk)
    begin
        if rising_edge(clk) then
            s_coq <= r_co(to_integer(u_ca));
        end if;
    end process;
    p_rrd : process(clk)
    begin
        if rising_edge(clk) then
            r_rd(to_integer(s_wp)) <= u_sy(29) & u_sx(29) & u_sw & std_logic_vector(u_lhi);
            s_rdq <= r_rd(to_integer(s_wp - 2));
        end if;
    end process;
    p_rst : process(clk)
    begin
        if rising_edge(clk) then
            s_stq <= r_st(to_integer(unsigned(std_logic_vector'(a_green & std_logic_vector(s_gd) & a_pick))));
        end if;
    end process;

    p_pol : process(clk)
        variable v_d  : signed(11 downto 0);
        variable v_p  : unsigned(3 downto 0);
        variable v_m  : unsigned(9 downto 0);
        variable v_ad : unsigned(1 downto 0);
        variable v_au : unsigned(12 downto 0);
        variable v_a  : unsigned(10 downto 0);
        variable v_s  : unsigned(12 downto 0);
        variable v_q0, v_ng : std_logic;
    begin
        if rising_edge(clk) then
            for a in 0 to 1 loop
                if a = 0 then v_d := n_dx; else v_d := n_dy; end if;
                -- t22
                if v_d(11) = '1' then
                    u_ax(a) <= unsigned(not v_d(10 downto 0));
                else
                    u_ax(a) <= unsigned(v_d(10 downto 0));
                end if;
                -- t23
                v_p := "0000";
                for i in 1 to 10 loop
                    if u_ax(a)(i) = '1' then
                        v_p := to_unsigned(i, 4);
                    end if;
                end loop;
                u_p(a)   <= v_p;
                u_ax1(a) <= u_ax(a);
                -- t24: ten bits below the highest one
                case to_integer(u_p(a)) is
                    when 1      => v_m := u_ax1(a)(0) & "000000000";
                    when 2      => v_m := u_ax1(a)(1 downto 0) & "00000000";
                    when 3      => v_m := u_ax1(a)(2 downto 0) & "0000000";
                    when 4      => v_m := u_ax1(a)(3 downto 0) & "000000";
                    when 5      => v_m := u_ax1(a)(4 downto 0) & "00000";
                    when 6      => v_m := u_ax1(a)(5 downto 0) & "0000";
                    when 7      => v_m := u_ax1(a)(6 downto 0) & "000";
                    when 8      => v_m := u_ax1(a)(7 downto 0) & "00";
                    when 9      => v_m := u_ax1(a)(8 downto 0) & '0';
                    when 10     => v_m := u_ax1(a)(9 downto 0);
                    when others => v_m := (others => '0');
                end case;
                u_la(a)  <= v_m(9 downto 2);
                u_lf0(a) <= std_logic_vector(v_m(1 downto 0)) & '0';
                if v_m(9 downto 2) < 112 then
                    u_lf0(a)(0) <= '1';
                end if;
                u_p0(a)  <= u_p(a);
                -- t25, t26
                u_p1(a)  <= u_p0(a);
                u_p2(a)  <= u_p1(a);
                u_lf1(a) <= u_lf0(a);
                u_lf2(a) <= u_lf1(a);
                -- t27: the table's value and a quarter, a half, three quarters of its step (2.9 .. 1.4)
                v_ad := (u_lf2(a)(2) and u_lf2(a)(1) and u_lf2(a)(0)) & (u_lf2(a)(2) xor (u_lf2(a)(1) and u_lf2(a)(0)));
                u_l(a)   <= (u_p2(a) & u_lg(a)) + v_ad;
                u_l1(a)  <= u_l(a);
            end loop;
            u_lg(0) <= unsigned(s_lgxq(8 downto 0));
            u_lg(1) <= unsigned(s_lgyq(8 downto 0));
            u_sx(22) <= n_dx(11);
            u_sy(22) <= n_dy(11);
            u_sx(23 to 29) <= u_sx(22 to 28);
            u_sy(23 to 29) <= u_sy(22 to 28);

            -- t28
            u_u <= signed('0' & u_l(0)) - signed('0' & u_l(1));
            -- t29: up to 4 octaves the tables go in steps of 1/64, from there to 12 in steps of 1/32
            if u_u(13) = '1' then
                v_au  := unsigned(not u_u(12 downto 0));
                u_lhi <= u_l1(1);
            else
                v_au  := unsigned(u_u(12 downto 0));
                u_lhi <= u_l1(0);
            end if;
            u_sw <= u_u(13);
            if v_au(12 downto 11) = "00" then
                u_aa <= '0' & v_au(10 downto 3);
                u_fr <= v_au(2 downto 0);
                u_z1 <= '1';
            else
                u_aa <= '1' & v_au(12) & v_au(10 downto 4);
                u_fr <= v_au(3 downto 1);
                u_z1 <= '0';
            end if;
            u_ca <= v_au(10 downto 3);
            -- t30, t31
            u_fr1 <= u_fr;  u_fr2 <= u_fr1;
            u_z1a <= u_z1;  u_z1b <= u_z1a;
            u_an  <= s_anq;
            u_co  <= s_coq;
            -- t32: slope x place in the step
            u_pa  <= f_mulu(unsigned(u_an(5 downto 0)), u_fr2);
            u_pc  <= f_mulu(unsigned(u_co(4 downto 0)), u_fr2);
            u_av  <= unsigned(u_an(15 downto 6));
            u_cv  <= unsigned(u_co(15 downto 7));
            u_z1c <= u_z1b;
            -- t33
            u_a10 <= u_av - u_pa(8 downto 5);
            if u_z1c = '1' then
                u_cor <= u_cv - u_pc(7 downto 5);
            else
                u_cor <= (others => '0');
            end if;
            d_lhi <= unsigned(s_rdq(12 downto 0));
            d_sw  <= s_rdq(13);
            d_sx  <= s_rdq(14);
            d_sy  <= s_rdq(15);
            a_pick  <= s_raq(15 downto 12);
            a_green <= s_raq(11);
            a_rot   <= unsigned(s_raq(10 downto 8));
            a_spin  <= s_raq(7 downto 6);
            a_lev6  <= s_raq(5);
            a_rk    <= s_raq(4 downto 2);
            a_fl    <= s_raq(1);
            a_cls   <= s_raq(0);
            -- t34: round the turn: the quarter from the signs, inside it forwards or backwards
            v_q0 := d_sx xor d_sy;
            v_ng := d_sw xor v_q0;
            v_a  := '0' & u_a10;
            if v_ng = '1' then
                v_a := not v_a;
            end if;
            u_th <= d_sy & v_q0 & v_a;
            u_lr <= d_lhi + u_cor;
            -- the flower's own turn: an eighth of a turn x the hash, + the spin, once or twice, forwards or backwards
            v_s := s_sp;
            if a_spin(0) = '1' then
                v_s := s_sp(11 downto 0) & '0';
            end if;
            if a_spin(1) = '1' then
                v_s := not v_s;
            end if;
            u_rs <= (v_s(12 downto 10) + a_rot) & v_s(9 downto 0);
            -- the disc's radius: the sprouts' own; half an octave less for the small class
            if a_lev6 = '1' then
                if a_cls = '1' then u_lrs <= s_lrsb; else u_lrs <= s_lrs; end if;
            else
                if a_cls = '1' then u_lrs <= s_lr0b; else u_lrs <= s_lr0; end if;
            end if;
            a4_w <= a_rk & a_fl & a_green & std_logic_vector(a_rot);
            -- t35
            u_th1 <= u_th + u_rs;
            u_q   <= signed('0' & u_lrs) - signed('0' & u_lr);
            a5_w  <= a4_w;
            d_n   <= unsigned(s_stq(15 downto 11));
            d_shq(35) <= s_stq(10 downto 8);
            d_dcq(35) <= s_stq(7 downto 6);
            d_w   <= unsigned(s_stq(5 downto 2));
            d_lfq(35) <= s_stq(1) and s_sw(1);
            d_two <= s_stq(0);
            d_shq(36) <= d_shq(35);
            d_shq(37) <= d_shq(36);
            for i in 36 to 42 loop
                d_dcq(i) <= d_dcq(i - 1);
            end loop;
            for i in 36 to 38 loop
                d_lfq(i) <= d_lfq(i - 1);
            end loop;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Petals. t36 angle x petals a whorl (two partial products), the depth less what the camera closes; t37 the place across a petal
    -- (e_ph, 8192 = a petal, its middle at 4096); t38 .. t41 the outline's depth there for the even whorls (0) and, half a petal on, the odd
    -- ones (1): table of 64 points across half a petal, with a slope, + how far the tips lie inside the disc (the odd ones a whorl's
    -- spacing more); t42 the depth below that outline; t43 which whorl of each kind the pixel is in (f_k) and where in it (f_tf of 32;
    -- f_rm: on its rim; f_sh: how near the next whorl's edge above); t44 the one on top; t45 its numbers; t46 what it is.
    ---------------------------------------------------------------------------
    e_pa(0) <= unsigned(d_shq(37)) & (e_ph(11 downto 6) xor (5 downto 0 => not e_ph(12)));
    e_pa(1) <= unsigned(d_shq(37)) & (e_ph(11 downto 6) xor (5 downto 0 => e_ph(12)));

    p_rpfe : process(clk)
    begin
        if rising_edge(clk) then
            s_pfeq <= r_pfe(to_integer(e_pa(0)));
        end if;
    end process;
    p_rpfo : process(clk)
    begin
        if rising_edge(clk) then
            s_pfoq <= r_pfo(to_integer(e_pa(1)));
        end if;
    end process;
    p_rrb : process(clk)
    begin
        if rising_edge(clk) then
            r_rb(to_integer(s_wp)) <= "000" & std_logic_vector(d_w) & d_two & a5_w;
            s_rbq <= r_rb(to_integer(s_wp - 8));
        end if;
    end process;
    p_rrc : process(clk)
    begin
        if rising_edge(clk) then
            r_rc(to_integer(s_wp)) <= "00" & std_logic_vector(e_q2);
            s_rcq <= r_rc(to_integer(s_wp - 3));
        end if;
    end process;

    p_pet : process(clk)
        variable v_t  : unsigned(12 downto 0);
        variable v_u  : unsigned(9 downto 0);
        variable v_f  : unsigned(3 downto 0);
        variable v_p  : signed(14 downto 0);
        variable v_dc : std_logic_vector(1 downto 0);
        variable v_z, v_7 : std_logic;
        variable v_wh : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            -- t36
            v_t := (others => '0');
            if d_n(0) = '1' then
                v_t := u_th1;
            end if;
            if d_n(1) = '1' then
                v_t := v_t + (u_th1(11 downto 0) & '0');
            end if;
            if d_n(2) = '1' then
                v_t := v_t + (u_th1(10 downto 0) & "00");
            end if;
            e_m0 <= v_t;
            v_u := (others => '0');
            if d_n(3) = '1' then
                v_u := u_th1(9 downto 0);
            end if;
            if d_n(4) = '1' then
                v_u := v_u + (u_th1(8 downto 0) & '0');
            end if;
            e_m1 <= v_u;
            e_q2 <= u_q - signed(resize(c_cq, 14));
            -- t37
            e_ph <= e_m0 + (e_m1 & "000");
            -- t38: the place between two of the table's points; near the petal's middle: a vein
            if e_ph(12) = '1' then
                v_f := e_ph(5 downto 2);
            else
                v_f := not e_ph(5 downto 2);
            end if;
            e_fr(0) <= v_f;
            e_fr(1) <= not v_f;
            e_vq(38) <= "00";
            if e_pa(0)(5 downto 0) = "000000" then
                e_vq(38)(0) <= '1';
            end if;
            if e_pa(1)(5 downto 0) = "000000" then
                e_vq(38)(1) <= '1';
            end if;
            for i in 39 to 44 loop
                e_vq(i) <= e_vq(i - 1);
            end loop;
            -- t39
            e_pf(0) <= s_pfeq;
            e_pf(1) <= s_pfoq;
            e_fr1   <= e_fr;
            e_cc(0) <= to_unsigned(16, 10);
            if d_lfq(38) = '1' then
                e_cc(0) <= to_unsigned(64, 10);
            end if;
            case d_dcq(38) is
                when "00"   => e_cc(1) <= to_unsigned(80, 10);
                when "01"   => e_cc(1) <= to_unsigned(144, 10);
                when "10"   => e_cc(1) <= to_unsigned(272, 10);
                when others => e_cc(1) <= to_unsigned(528, 10);
            end case;
            if d_lfq(38) = '1' then
                case d_dcq(38) is
                    when "00"   => e_cc(1) <= to_unsigned(128, 10);
                    when "01"   => e_cc(1) <= to_unsigned(192, 10);
                    when "10"   => e_cc(1) <= to_unsigned(320, 10);
                    when others => e_cc(1) <= to_unsigned(576, 10);
                end case;
            end if;
            for p in 0 to 1 loop
                -- t40
                e_x(p)  <= f_mul(signed(e_pf(p)(5 downto 0)), e_fr1(p));
                e_v0(p) <= resize(unsigned(e_pf(p)(15 downto 6)), 11) + resize(e_cc(p), 11);
                -- t41
                e_m(p)  <= unsigned(signed('0' & e_v0(p)) + resize(e_x(p)(9 downto 3), 12));
                -- t42
                e_p(p)  <= resize(c_q2, 15) - signed(resize(e_m(p), 15));
                -- t43: a whorl of one kind is 2 spacings deep: 128, 256, 512 or 1024
                v_p  := e_p(p);
                v_dc := d_dcq(42);
                case v_dc is
                    when "00"   => f_k(p) <= resize(v_p(14 downto 7), 8);  f_tf(p) <= unsigned(v_p(6 downto 2));
                    when "01"   => f_k(p) <= resize(v_p(14 downto 8), 8);  f_tf(p) <= unsigned(v_p(7 downto 3));
                    when "10"   => f_k(p) <= resize(v_p(14 downto 9), 8);  f_tf(p) <= unsigned(v_p(8 downto 4));
                    when others => f_k(p) <= resize(v_p(14 downto 10), 8); f_tf(p) <= unsigned(v_p(9 downto 5));
                end case;
                v_z := not (v_p(6) or v_p(5) or v_p(4));
                v_7 := '0';
                if v_dc /= "00" then
                    if v_p(7) = '1' then v_z := '0'; else v_7 := '1'; end if;
                end if;
                if v_dc(1) = '1' then
                    if v_p(8) = '1' then v_z := '0'; else v_7 := '1'; end if;
                end if;
                if v_dc = "11" then
                    if v_p(9) = '1' then v_z := '0'; else v_7 := '1'; end if;
                end if;
                f_rm(p) <= v_z and not (v_p(3) and v_p(2));
                if v_7 = '1' then
                    f_sh(p) <= "111";
                else
                    f_sh(p) <= unsigned(not v_p(6 downto 4));
                end if;
            end loop;
            c_q2 <= signed(s_rcq(13 downto 0));                           -- t41
            -- t44
            f_odd <= '0';
            if f_k(1) >= f_k(0) then
                f_odd <= '1';
            end if;
            f_k1  <= f_k;
            f_tf1 <= f_tf;
            f_rm1 <= f_rm;
            f_sh1 <= f_sh;
            -- t45: the top whorl's own numbers; the shadow comes from the other kind
            if f_odd = '1' then
                g_k <= f_k1(1); g_tf <= f_tf1(1); g_rim <= f_rm1(1); g_sh <= f_sh1(0); g_vein <= e_vq(44)(1);
            else
                g_k <= f_k1(0); g_tf <= f_tf1(0); g_rim <= f_rm1(0); g_sh <= f_sh1(1); g_vein <= e_vq(44)(0);
            end if;
            g_odd   <= f_odd;
            b_w     <= unsigned(s_rbq(12 downto 9));
            b_two   <= s_rbq(8);
            b_rk    <= unsigned(s_rbq(7 downto 5));
            b_fl    <= s_rbq(4);
            b_green <= s_rbq(3);
            b_var   <= unsigned(s_rbq(2 downto 0));
            -- t46: the heart (whorl number >= the design's), a leaf (below 0), the first leaf, the whorl's number up to 3
            v_wh := ('0' & b_w) + ("0000" & not g_odd);
            h_heart <= '0';
            if g_k(7) = '0' and (g_k(6 downto 4) /= "000" or unsigned(g_k(3 downto 0)) >= v_wh(4 downto 1)) then
                h_heart <= '1';
            end if;
            h_lw <= g_k(7);
            h_m1 <= '0';
            if g_k = to_signed(-1, 8) then
                h_m1 <= '1';
            end if;
            if g_k(6 downto 2) /= "00000" then
                h_k2 <= "11";
            else
                h_k2 <= unsigned(g_k(1 downto 0));
            end if;
            h_tf   <= g_tf;
            h_rim  <= g_rim;
            h_sh   <= g_sh;
            h_vein <= g_vein;
            h_odd  <= g_odd;
            b1_two <= b_two; b1_rk <= b_rk; b1_fl <= b_fl; b1_green <= b_green; b1_var <= b_var;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Shade and colour. t47: the shade runs from the petal's edge (31) to where the next whorl covers it, inner whorls start deeper; the
    -- ramp: one of six for petals (every other whorl the next one where the design has two colours), the heart's, the leaves'; green flowers
    -- take the leaves' ramp of another palette set. t48: Bayer between the palette's eight shades. t49 palette; the light of the place.
    ---------------------------------------------------------------------------
    p_rpl : process(clk)
    begin
        if rising_edge(clk) then
            s_plq <= r_pl(to_integer(i_pa));
        end if;
    end process;

    p_shd : process(clk)
        variable v_adj : unsigned(1 downto 0);
        variable v_d   : unsigned(3 downto 0);
        variable v_s5  : unsigned(4 downto 0);
        variable v_rp, v_set, v_shd, v_i : unsigned(2 downto 0);
        variable v_lc  : std_logic_vector(1 downto 0);
        variable v_b   : unsigned(1 downto 0);
        variable v_a6  : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            -- t47
            if h_lw = '1' then
                if s_sw(1) = '0' then
                    v_adj := "11";
                elsif h_m1 = '1' and h_odd = '1' then
                    v_adj := "00";
                elsif h_m1 = '1' then
                    v_adj := "01";
                else
                    v_adj := "10";
                end if;
            elsif b1_green = '1' then
                v_adj := (h_k2(1) and h_k2(0)) & (h_k2(1) xor h_k2(0));
            elsif h_heart = '1' then
                v_adj := "00";
            else
                v_adj := h_k2;
            end if;
            v_d := ('0' & not h_tf(4 downto 2)) - v_adj;
            if v_d(3) = '1' then
                v_s5 := "00000";
            else
                v_s5 := v_d(2 downto 0) & not h_tf(1 downto 0);
            end if;

            v_rp := b1_rk;
            if h_lw = '1' then
                if s_sw(1) = '1' then
                    v_rp := "111";
                end if;
            elsif b1_green = '1' then
                v_rp := "111";
            elsif h_heart = '1' then
                v_rp := "110";
            elsif b1_two = '1' and h_odd = '1' then
                if b1_rk = "101" then
                    v_rp := "000";
                else
                    v_rp := b1_rk + 1;
                end if;
            end if;
            v_set := s_pl;
            if b1_green = '1' and h_lw = '0' then
                v_set := s_pl + (b1_var(2 downto 1) & '1');
            end if;

            v_lc := "00";
            if h_rim = '1' then
                v_lc := "01";
            elsif h_vein = '1' and h_tf(4 downto 3) /= "00" and h_heart = '0' then
                v_lc := "10";
            end if;
            v_shd := h_sh;

            if b1_fl = '0' then                                           -- no flower: a stem (two shades), the ground
                v_rp  := "111";
                v_set := s_pl;
                v_lc  := "11";
                case b1_rk(1 downto 0) is
                    when "10"   => v_s5 := "10100"; v_shd := "001";
                    when "01"   => v_s5 := "01100"; v_shd := "001";
                    when others => v_s5 := "00000"; v_shd := "000";
                end case;
            end if;
            i_sh5  <= v_s5;
            i_ramp <= v_rp;
            i_set  <= v_set;
            i_lc   <= v_lc;
            i_shd  <= v_shd;

            -- t48
            v_b  := (s_x(0) xor b_y) & b_y;
            v_a6 := ('0' & i_sh5) + v_b;
            if v_a6(5) = '1' then
                v_i := "111";
            else
                v_i := v_a6(4 downto 2);
            end if;
            i_pa   <= i_set & i_ramp & v_i;
            i_lc1  <= i_lc;
            i_shd1 <= i_shd;
            -- t49
            i_gl <= f_gl(i_lc1 & std_logic_vector(i_shd1));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The camera. Closing: the light, averaged along the line over about 32 pixels (it is used 31 clocks later, so it sits on its pixel),
    -- x K6 = how much is taken off the depth: in the dark the petals draw back and the leaves take the disc (c_cq, up to 1.2 octaves).
    -- Light: the pixel's own light, t46 .. t49: full from a little over half the range up, down to a sixth at black with K6 at 100 %.
    -- t50: the place's light x the camera's; t51: x colour; t52: Invert.
    ---------------------------------------------------------------------------
    p_lit : process(clk)
        variable v_d : signed(10 downto 0);
        variable v_g : unsigned(12 downto 0);
        variable v_y : unsigned(9 downto 0);
        variable v_u, v_v : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            c_avq <= s_av5;
            v_d   := signed('0' & s5_y) - signed('0' & c_lp(14 downto 5));
            if s_av5 = '1' and c_avq = '0' then                           -- (the first pixel is its own past)
                c_lp <= s5_y & "00000";
            elsif s_av5 = '1' then
                c_lp <= c_lp + unsigned(resize(v_d, 15));
            end if;
            c_dk <= f_dark(c_lp(14 downto 5));
            c_cq <= f_mulu(c_dk, s_kc);

            g_y  <= unsigned(s_lvq(12 downto 3));                         -- t46
            g_dk <= f_dark(g_y);                                          -- t47
            g_pk <= f_mulu(g_dk, s_kg);                                   -- t48
            g_g  <= to_unsigned(64, 7) - resize(g_pk(11 downto 6), 7);    -- t49

            -- t50
            i_y  <= unsigned(s_plq(15 downto 10));
            i_u  <= signed(s_plq(9 downto 5));
            i_v  <= signed(s_plq(4 downto 0));
            v_g  := f_mulu(g_g, i_gl);
            i_gg <= v_g(11 downto 6);
            -- t51
            i_py <= f_mulu(i_y, i_gg);
            i_pu <= f_mul(i_u, i_gg);
            i_pv <= f_mul(i_v, i_gg);
            -- t52
            v_y := i_py(11 downto 2);
            v_u := i_pu(10 downto 1);
            v_v := i_pv(10 downto 1);
            if s_sw(3) = '1' then
                s_ey <= not v_y;
                s_eu <= not v_u;
                s_ev <= not v_v;
            else
                s_ey <= v_y;
                s_eu <= v_u;
                s_ev <= v_v;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The processor. Four clocks an instruction: address of the instruction, instruction, address of the number, number; it is used in the
    -- first clock of the next one, which waits while a multiplication (32 or 30) or a shift (2 a place) runs. Starts over at every field start.
    -- It stands still in its first clock while the view reads a list from its memory (c_hold, then c_gr).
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
    c_ad(8 downto 5) <= unsigned(c_ir(8 downto 5));
    c_ad(4 downto 2) <= unsigned(c_ir(4 downto 2) or (c_xr(4 downto 2) and (4 downto 2 => c_ir(11) and c_ir(10))));
    c_ad(1) <= c_ir(1) or (c_ir(11) and c_xr(1));
    c_ad(0) <= c_ir(0) or (c_ir(10) and c_xr(0));
    c_ng    <= c_ir(13) and not c_ir(15) and not c_ir(14);                -- sub
    c_gr    <= c_hold when c_ph = 0 else '0';
    c_ra    <= l_adr when c_gr = '1' else c_ad when c_ph(1) = '1' else c_pc;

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
                when 6      => c_in <= std_logic_vector(c_qq);
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= x"000" & '0' & s_cls;
                when 9      => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 10     => c_in <= s_sw(0) & "000000000000000";
                when 11     => c_in <= s_sw(2) & "000000000000000";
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
            -- a multiplication's other number; after "mul" the product's low half is left in it
            if c_ph = 3 and c_ir(15 downto 14) = "01" and c_ir(12) = '0' then
                c_qq <= unsigned(c_a(15 downto 0));
            elsif c_cnt(0) = '1' and c_mu = '1' then
                c_qq <= c_a(0) & c_qq(15 downto 1);
            end if;
        end if;
    end process;

    -- what it hands out (.out)
    w_x   <= c_ow and c_ir(8) and c_ir(4);
    w_go  <= c_ow and c_ir(8) and c_ir(3);
    w_dy  <= c_ow and c_ir(8) and c_ir(2);
    w_fc  <= c_ow and c_ir(8) and c_ir(1);
    w_dx  <= c_ow and c_ir(8) and c_ir(0);
    w_lrs <= c_ow and c_ir(7) and c_ir(4);
    w_lr0 <= c_ow and c_ir(7) and c_ir(3);
    w_hh  <= c_ow and c_ir(7) and c_ir(2);
    w_ts  <= c_ow and c_ir(7) and c_ir(1);
    w_tt  <= c_ow and c_ir(7) and c_ir(0);
    w_gd  <= c_ow and c_ir(6) and c_ir(4);
    w_sp  <= c_ow and c_ir(6) and c_ir(3);
    w_dn  <= c_ow and c_ir(6) and c_ir(2);
    w_ee  <= c_ow and c_ir(6) and c_ir(1);
    w_jj  <= c_ow and c_ir(6) and c_ir(0);
    w_pl  <= c_ow and c_ir(5) and c_ir(4);
    w_js  <= c_ow and c_ir(5) and c_ir(3);
    w_kg  <= c_ow and c_ir(5) and c_ir(2);
    w_kc  <= c_ow and c_ir(5) and c_ir(1);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x   = '1' then c_xr  <= std_logic_vector(c_a(4 downto 0)); end if;
            if w_fc  = '1' then s_fc  <= unsigned(c_a(12 downto 0)); end if;
            if w_dx  = '1' then q_dx  <= c_a; end if;
            if w_dy  = '1' then q_dy  <= c_a; end if;
            if w_lr0 = '1' then s_lr0 <= unsigned(c_a(12 downto 0)); end if;
            if w_lrs = '1' then s_lrs <= unsigned(c_a(12 downto 0)); end if;
            if w_hh  = '1' then s_hh  <= unsigned(c_a(13 downto 0)); end if;
            if w_ts  = '1' then s_ts  <= unsigned(c_a(7 downto 0)); end if;
            if w_tt  = '1' then s_tt  <= unsigned(c_a(13 downto 0)); end if;
            if w_gd  = '1' then s_gd  <= unsigned(c_a(2 downto 0)); end if;
            if w_sp  = '1' then s_sp  <= unsigned(c_a(12 downto 0)); end if;
            if w_dn  = '1' then s_dn  <= unsigned(c_a(6 downto 0)); end if;
            if w_ee  = '1' then s_e   <= unsigned(c_a(3 downto 0)); end if;
            if w_jj  = '1' then s_jj  <= unsigned(c_a(7 downto 0)); end if;
            if w_pl  = '1' then s_pl  <= unsigned(c_a(2 downto 0)); end if;
            if w_js  = '1' then s_js  <= unsigned(c_a(7 downto 0)); end if;
            if w_kg  = '1' then s_kg  <= unsigned(c_a(5 downto 0)); end if;
            if w_kc  = '1' then s_kc  <= unsigned(c_a(3 downto 0)); end if;
            -- the grids' numbers; the small class's radius
            for L in 0 to 6 loop
                s_al(L) <= s_e + L;
            end loop;
            s_lr0b <= s_lr0 - 256;
            s_lrsb <= s_lrs - 256;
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
