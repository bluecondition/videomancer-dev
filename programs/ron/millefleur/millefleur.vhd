-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Millefleur
-- Author:              czartroniks
--
-- An endless garden of flowers that is its own enlargement. Flowers of seven sizes lie on seven grids, each grid half as wide as the one
-- before. Every flower is cut out along its own petals: between its petals the next flower behind it shows, and behind that one the stems
-- and the ground. The view travels into the garden without end: after one octave the grids are the same again, one size on.
-- Every flower is drawn from scratch for every pixel: its petals are a lattice in (log radius, angle), whorl over whorl, round a heart, with
-- green tips between the outermost petals; a hash of its cell picks its design, colours and turn.
--
-- No picture memory is used. The camera is light on the garden: the flowers shine where it is bright. The built-in light (Osc) is
-- two waves of shade that travel over the garden; every flower takes it at one point of its own (in its cell, picked by its hash),
-- in sixteen steps and the fifteen between them, so a flower is in the light or in the shade as a whole and the shade never draws
-- an edge of its own across a flower.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch, source, field start s_fld, counters
--   p_view    xa, ya = the place in the garden (31 bits: 8 of the largest grid's cell, 23 below) of the pixel at t5. One adder an axis: a step
--             a pixel; between lines and at the field's start it adds lists of words from the processor's memory
--   p_sq      the square of the place inside the cell, for all seven grids at once: nested squares of the low 4, 5 .. 11 bits
--   p_hash    seven hashes of seven cells: is there a flower, of which class; the hash is kept in full
--   g_st      stems under the flowers of grids 1 .. 5
--   p_win     the largest flowers whose discs hold the pixel: the first (0), and for the second pipeline (1) the one behind it or, on
--             every other pixel where three overlap, the third; a stem or the ground behind them
--   g_fr      one flower, built twice (c = 0, 1): the place seen from its middle, log radius and angle (two logarithms from a table, their
--             difference -> angle and radius from tables), the lattice of petals (angle x petals a whorl -> the outline's depth from a
--             table, for the even and the odd whorls), and whether the flower covers the pixel at all
--   p_sel     the first flower where it covers the pixel, else the second, else the third (one of the two from the pixel to the left);
--             which whorl is on top there, the heart
--   p_shd     shade, ramp and palette set; the rim, the vein, the shadow of the whorl above; Bayer between the palette's eight shades
--   p_lit     the camera's light at the pixel, or the built-in light of the flower it shows (g_fr works it out, p_lf), by K6;
--             colour x light; Invert
--   p_cpu     a tiny processor for everything that happens once a field. Its program is in this file, in the lines that start
--             with "--|"; the table r_pm below them is made from those lines (.millefleur_work/tools/cpu_mf.py)
--   p_out     luma x 11/16 of the range, [1 2 1] on Y, U and V, blanking gate, U / V swapped for the hardware
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.
--   t5  xa, ya, s5_y         t6 .. t10 squares, tests; t9, t10 hashes          t11 s_hit, h_c        t12 the flowers (r_*)
--   t13 the place in the cell, the hash's fourth round       t14 its size an axis      t15 .. t18 logarithms      t19 their difference
--   t20 .. t22 angle and radius from the tables              t23 u_th1 the angle with the flower's turn; the depth -> ring
--   t24 .. t28 petals        t29 e_p the place in the lattice, both kinds              t30 the flower chosen (x_*)
--   t31 the whorl on top, the heart        t32 shade        t33 palette        t34 colour
--   C_E = t36  s_ey, s_eu, s_ev        C_E + 4 = data_out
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

    constant C_E   : natural := 36;            -- the picture's last stage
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
    constant C_AN : t_r16 := (
        -- [[[ an
        x"FFF8", x"FCB8", x"F938", x"F5B8", x"F238", x"EEB8", x"EB38", x"E7B8", x"E438", x"E0B7", x"DD37", x"D9B7", x"D636", x"D2F6", x"CF76", x"CC35",
        x"C8B5", x"C575", x"C234", x"BEF4", x"BBB3", x"B873", x"B532", x"B232", x"AEF1", x"ABF1", x"A8F0", x"A5F0", x"A2EF", x"9FEF", x"9CEE", x"9A2D",
        x"976D", x"946C", x"91AC", x"8EEB", x"8C6A", x"89AA", x"86E9", x"8469", x"81E8", x"7F67", x"7CE7", x"7A66", x"7826", x"75A5", x"7364", x"7124",
        x"6EE3", x"6CA3", x"6AA2", x"6861", x"6661", x"6460", x"6220", x"605F", x"5E5F", x"5C5E", x"5A9D", x"589D", x"56DC", x"551C", x"535B", x"519B",
        x"4FDA", x"4E5A", x"4C99", x"4B19", x"4998", x"4818", x"4697", x"4517", x"4397", x"4256", x"40D6", x"3F95", x"3E15", x"3CD4", x"3B94", x"3A54",
        x"3913", x"37D3", x"36D2", x"3592", x"3492", x"3351", x"3251", x"3151", x"3010", x"2F10", x"2E10", x"2D0F", x"2C4F", x"2B4F", x"2A4E", x"298E",
        x"288E", x"27CD", x"26CD", x"260D", x"254D", x"248C", x"23CC", x"230C", x"224C", x"218B", x"20CB", x"200B", x"1F4B", x"1ECA", x"1E0A", x"1D4A",
        x"1CCA", x"1C0A", x"1B89", x"1B09", x"1A49", x"19C9", x"1949", x"18C8", x"1848", x"17C8", x"1748", x"16C8", x"1648", x"15C7", x"1547", x"14C7",
        x"144E", x"138D", x"12CD", x"11CC", x"110C", x"108B", x"0FCB", x"0F0A", x"0E8A", x"0DC9", x"0D49", x"0CC9", x"0C08", x"0B88", x"0B08", x"0AC7",
        x"0A47", x"09C7", x"0946", x"0906", x"0886", x"0846", x"07C5", x"0785", x"0745", x"0705", x"0684", x"0644", x"0604", x"05C4", x"0584", x"0544",
        x"0503", x"0503", x"04C3", x"0483", x"0443", x"0403", x"0403", x"03C3", x"0382", x"0382", x"0342", x"0342", x"0302", x"0302", x"02C2", x"02C2",
        x"0282", x"0282", x"0242", x"0242", x"0241", x"0201", x"0201", x"0201", x"01C1", x"01C1", x"01C1", x"0181", x"0181", x"0181", x"0181", x"0141",
        x"0141", x"0141", x"0141", x"0101", x"0101", x"0101", x"0101", x"0101", x"0101", x"00C1", x"00C1", x"00C1", x"00C1", x"00C0", x"00C0", x"00C0",
        x"00C0", x"0080", x"0080", x"0080", x"0080", x"0080", x"0080", x"0080", x"0080", x"0080", x"0080", x"0080", x"0080", x"0040", x"0040", x"0040",
        x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040",
        x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"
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
    constant C_PF : t_r16 := (
        -- [[[ pf
        x"0000", x"0000", x"0081", x"0182", x"0302", x"0482", x"0682", x"0903", x"0C03", x"0F04", x"1304", x"1705", x"1C06", x"2186", x"2707", x"2E07",
        x"3508", x"3D09", x"460A", x"508B", x"5B8C", x"680E", x"7610", x"8612", x"9896", x"AE1A", x"C79E", x"E61A", x"FF80", x"FF80", x"FF80", x"FF80",
        x"0006", x"0608", x"0D88", x"1588", x"1D89", x"268A", x"300A", x"398A", x"440B", x"4F0C", x"5A8C", x"668C", x"730E", x"808E", x"8F0F", x"9E10",
        x"AE12", x"BF92", x"D214", x"E596", x"FB84", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80",
        x"447E", x"427A", x"3C78", x"3476", x"2A76", x"1FF6", x"1678", x"0DFA", x"077C", x"02FE", x"0080", x"0001", x"0102", x"0384", x"0704", x"0B86",
        x"1186", x"1807", x"1F08", x"278A", x"310B", x"3C0C", x"480E", x"5610", x"6612", x"7896", x"8E9B", x"A9A2", x"CB9C", x"E780", x"E780", x"E798",
        x"0000", x"0000", x"0000", x"0000", x"0080", x"0081", x"0182", x"0302", x"0503", x"0804", x"0C06", x"1288", x"1B0C", x"2712", x"389A", x"532C",
        x"7FBF", x"E29D", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80",
        x"0000", x"0000", x"0000", x"0080", x"0100", x"0180", x"0201", x"0301", x"0402", x"0582", x"0702", x"0902", x"0B02", x"0D83", x"1083", x"1384",
        x"1784", x"1B85", x"2086", x"2606", x"2C88", x"3408", x"3C0A", x"458B", x"508D", x"5D90", x"6D12", x"7F98", x"971E", x"B5AC", x"E19E", x"FF80",
        x"0003", x"0308", x"0B8C", x"180E", x"260C", x"3208", x"3A02", x"3BFC", x"37F8", x"3077", x"2779", x"207E", x"1E04", x"218A", x"2B90", x"3B13",
        x"4E14", x"6293", x"758E", x"8409", x"8D05", x"9202", x"9404", x"9808", x"A00F", x"AF19", x"C824", x"EB94", x"FF80", x"FF80", x"FF80", x"FF80",
        x"0011", x"1112", x"2292", x"3492", x"4713", x"5A14", x"6E15", x"8316", x"9896", x"AF18", x"C698", x"DF1A", x"F887", x"FF80", x"FF80", x"FF80",
        x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80",
        x"0001", x"0102", x"0383", x"0684", x"0A04", x"0E05", x"1305", x"1806", x"1D86", x"2406", x"2A88", x"3208", x"3A08", x"4289", x"4B8A", x"560A",
        x"608C", x"6C8D", x"798E", x"8790", x"9711", x"A813", x"BB16", x"D098", x"E897", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80"
        -- ]]] pf
    );
    constant C_ST : t_r16 := (
        -- [[[ st
        x"288A", x"415A", x"6BC7", x"328E", x"605A", x"ABC7", x"2C62", x"4D56", x"3192", x"813B", x"228A", x"568A", x"385E", x"1C67", x"438A", x"5D56",
        x"288A", x"228A", x"328B", x"2AC6", x"188A", x"30C7", x"2D8A", x"208E", x"388A", x"29C7", x"42C6", x"358A", x"28C6", x"258B", x"1A8A", x"318A",
        x"6BC6", x"ABC6", x"438B", x"83C6", x"5B8A", x"C3C7", x"4BC6", x"738A", x"93C6", x"668B", x"5386", x"A38A", x"7BC6", x"3B8B", x"E3C6", x"8E86",
        x"2C66", x"1C66", x"245F", x"2862", x"3462", x"2D63", x"185E", x"3C5E", x"2A5E", x"2067", x"355A", x"2C5E", x"1D62", x"445B", x"2566", x"3062",
        x"4192", x"3192", x"518F", x"615A", x"298E", x"3993", x"4F92", x"8156", x"478E", x"368F", x"5992", x"715A", x"415E", x"2F8F", x"568A", x"698E",
        x"613A", x"813A", x"505B", x"755A", x"4962", x"685F", x"A13A", x"405E", x"5936", x"905F", x"395E", x"7D5A", x"605E", x"C13B", x"515A", x"855E",
        x"2E8E", x"468A", x"365B", x"668A", x"3E8E", x"5657", x"868A", x"268E", x"4E8A", x"2E5F", x"7652", x"368E", x"A68A", x"465B", x"5E8A", x"1E92",
        x"6BC6", x"813A", x"2C67", x"468A", x"1C5E", x"ABC7", x"328E", x"C13A", x"288A", x"555B", x"3E5A", x"228A", x"605A", x"4B8B", x"3192", x"955A",
        x"477C", x"2F7D", x"6F3C", x"1A7D", x"317C", x"22BD", x"577C", x"2E7D", x"AF3C", x"357D", x"3FBC", x"46BD", x"867C", x"493D", x"27BC", x"63BD",
        x"477C", x"2F7D", x"6F3C", x"1A7D", x"317C", x"22BD", x"577C", x"2E7D", x"AF3C", x"357D", x"3FBC", x"46BD", x"867C", x"493D", x"27BC", x"63BD",
        x"477C", x"2F7D", x"6F3C", x"1A7D", x"317C", x"22BD", x"577C", x"2E7D", x"AF3C", x"357D", x"3FBC", x"46BD", x"867C", x"493D", x"27BC", x"63BD",
        x"477C", x"2F7D", x"6F3C", x"1A7D", x"317C", x"22BD", x"577C", x"2E7D", x"AF3C", x"357D", x"3FBC", x"46BD", x"867C", x"493D", x"27BC", x"63BD",
        x"477C", x"2F7D", x"6F3C", x"1A7D", x"317C", x"22BD", x"577C", x"2E7D", x"AF3C", x"357D", x"3FBC", x"46BD", x"867C", x"493D", x"27BC", x"63BD",
        x"477C", x"2F7D", x"6F3C", x"1A7D", x"317C", x"22BD", x"577C", x"2E7D", x"AF3C", x"357D", x"3FBC", x"46BD", x"867C", x"493D", x"27BC", x"63BD",
        x"477C", x"2F7D", x"6F3C", x"1A7D", x"317C", x"22BD", x"577C", x"2E7D", x"AF3C", x"357D", x"3FBC", x"46BD", x"867C", x"493D", x"27BC", x"63BD",
        x"477C", x"2F7D", x"6F3C", x"1A7D", x"317C", x"22BD", x"577C", x"2E7D", x"AF3C", x"357D", x"3FBC", x"46BD", x"867C", x"493D", x"27BC", x"63BD"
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

    signal r_pl  : t_m16 := C_PL;                                          -- colours
    signal r_lv  : t_r16 := (others => (others => '0'));                   -- the live picture: light, avid, syncs
    signal r_c2x, r_c2y : t_r16 := (others => (others => '0'));            -- the place inside the cells, t5 -> t11
    signal r_lr  : t_r16 := (others => (others => '0'));                   -- both flowers' design and colours, t22 -> t29
    -- (the tables and rings of a flower are in g_fr)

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
    --| .out wt 8 1
    --| .out dx 8 0
    --| .out lrs 7 4
    --| .out lr0 7 3
    --| .out tz 7 2
    --| .out ts 7 1
    --| .out tt 7 0
    --| .out gd 6 4
    --| .out sp 6 3
    --| .out dn 6 2
    --| .out ee 6 1
    --| .out la 6 0
    --| .out pl 5 4
    --| .out lb 5 3
    --| .out kg 5 2
    --| .out lrz 5 0
    --|
    --| start:  ld   bt                  ; the first 16 fields are counted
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
    --| ; Bloom: w = (1 - P12) squared; a flower's radius is 2^(-2.25 w) of 8/9 of half its cell, its middle the cell's corner.
    --| ; lr0 = 512 log2 of it in 1/2048 cell; lrs: the sprouts' (the smallest grid's flowers grow out of nothing over the octave);
    --| ; tt: the square of the radius and 5 % for the test, ts: the sprouts' (half as much again and 2: nothing lies behind them)
    --|         ld   c7fff
    --|         sub  e+7
    --|         st   t
    --|         mulq t
    --|         st   w
    --|         mulq c1152
    --|         st   t
    --|         ld   c5033
    --|         sub  t
    --|         st   lr
    --|         st   >lr0
    --|         ld   c7fff
    --|         sub  f15
    --|         st   u
    --|         shr  4
    --|         st   v
    --|         ld   lr
    --|         sub  v
    --|         st   >lrs
    --|         ld   w
    --|         mulq c18432
    --|         st   xx
    --|         st   bs
    --|         ld   zero
    --|         st   rs
    --|         jmp  exp
    --| r1:     ld   r
    --|         mulq c28531
    --|         st   >tt
    --|         ld   bs
    --|         add  u
    --|         st   xx
    --|         ld   one
    --|         st   rs
    --|         jmp  exp
    --| r2:     ld   r
    --|         mulq c10977
    --|         add  r
    --|         shr  6
    --|         st   u
    --|         shr  1
    --|         add  u
    --|         add  c2
    --|         st   >ts
    --| ; the largest grid's flowers shrink to nothing over the octave, by s = (8 - 2.25 w) f squared octaves (v = 4096 s): the test's square
    --| ; (tz) and the radius (lrz; a quarter faster, so that nothing is left at the end)
    --|         ld   f15
    --|         mulq f15
    --|         st   fq
    --|         ld   bs
    --|         shr  1
    --|         st   v
    --|         ld   c7fff
    --|         sub  v
    --|         mulq fq
    --|         st   v
    --|         add  v
    --|         add  bs
    --|         st   xx
    --|         ld   c2
    --|         st   rs
    --|         jmp  exp
    --| r3:     ld   r
    --|         mulq c28531
    --|         st   >tz
    --|         ld   v
    --|         shr  3
    --|         st   u
    --|         shr  2
    --|         add  u
    --|         st   u
    --|         ld   lr
    --|         sub  u
    --|         jp   lz1
    --|         ld   zero
    --| lz1:    st   >lrz
    --| ; The built-in light (Osc): two waves of shade lie over the garden, one along each axis, and every flower takes its light at its
    --| ; own point (its grid point, moved inside its cell by its hash). wt = the waves' time, 65536 a period of the long wave (24 seconds); it doubles or halves with the grids at the
    --| ; zoom's end, because the short wave is the long one at twice the phase. Over the octave the long wave's shade shrinks to
    --| ; nothing (la) and the short one's grows (lb): a wave gives full light from 56 - 58 f squared up, of 127
    --|         ld   cyf
    --|         jn   lwh
    --|         sub  one
    --|         jn   lw1
    --|         ld   wt
    --|         add  wt
    --|         jmp  lw2
    --| lwh:    ld   wt
    --|         shr  1
    --|         jmp  lw2
    --| lw1:    ld   wt
    --| lw2:    add  c46
    --|         st   wt
    --|         ld   <ft
    --|         sub  c2
    --|         jn   lw3
    --|         ld   wt
    --|         add  c46
    --|         st   wt
    --| lw3:    ld   wt
    --|         shr  7
    --|         st   >wt
    --|         ld   fq
    --|         mulq c58
    --|         sub  c26
    --|         st   >la
    --|         ld   c7fff
    --|         sub  f15
    --|         st   t
    --|         mulq t
    --|         mulq c58
    --|         sub  c26
    --|         st   >lb
    --| ; Density, Camera (light)
    --|         ld   e+1
    --|         mulq c56
    --|         add  c10
    --|         st   >dn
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
    --|         sub  one
    --|         jn   r2
    --|         jmp  r3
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
    --| c16:    16
    --| c17:    17
    --| csp:    24
    --| ckg:    56
    --| c55:    55
    --| c26:    26
    --| c46:    46
    --| c56:    56
    --| c58:    58
    --| c128:   128
    --| c256:   256
    --| c1092:  1092
    --| c1152:  1152
    --| c5033:  5033
    --| c6068:  6068
    --| c10977: 10977
    --| c28531: 28531
    --| c16384: 16384
    --| c18432: 18432
    --| c225:   7373
    --| c774:   25362
    --| ca:     22007
    --| cb:     5623
    --| wt:     0
    --| bt:     0
    --| xv:     0
    --| t:      0
    --| u:      0
    --| v:      0
    --| w:      0
    --| lr:     0
    --| bs:     0
    --| fq:     0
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
        x"0022",  -- 000 start  ld   bt                  ; the first 16 fields are counted
        x"300A",  -- 001        sub  c16
        x"E005",  -- 002        jp   b1
        x"100B",  -- 003        add  c17
        x"8022",  -- 004        st   bt
        x"0208",  -- 005 b1     ld   <cls                ; the timing's numbers: width, lines a field, units a pixel and a line
        x"8310",  -- 006        st   >x
        x"0C48",  -- 007        ld   tw[x]
        x"802B",  -- 008        st   cw
        x"5002",  -- 009        shr  1
        x"802C",  -- 010        st   cwh
        x"0C50",  -- 011        ld   th[x]
        x"802D",  -- 012        st   ch
        x"0C58",  -- 013        ld   thq[x]
        x"802E",  -- 014        st   hq
        x"0C60",  -- 015        ld   tvq[x]
        x"802F",  -- 016        st   vq
        x"0007",  -- 017        ld   c7
        x"8023",  -- 018 hold   st   xv
        x"8310",  -- 019        st   >x
        x"0E00",  -- 020        ld   <k[x]
        x"3C68",  -- 021        sub  h[x]
        x"3013",  -- 022        sub  c128
        x"E01A",  -- 023        jp   ho1
        x"1014",  -- 024        add  c256
        x"E01C",  -- 025        jp   ho2
        x"0E00",  -- 026 ho1    ld   <k[x]
        x"8C68",  -- 027        st   h[x]
        x"0C68",  -- 028 ho2    ld   h[x]
        x"3C70",  -- 029        sub  e[x]
        x"5006",  -- 030        shr  3
        x"1C70",  -- 031        add  e[x]
        x"8C70",  -- 032        st   e[x]
        x"0023",  -- 033        ld   xv
        x"3000",  -- 034        sub  one
        x"E012",  -- 035        jp   hold
        x"0073",  -- 036        ld   e+3
        x"6073",  -- 037        mulq e+3
        x"6015",  -- 038        mulq c1092
        x"8024",  -- 039        st   t
        x"0209",  -- 040        ld   <ft
        x"3005",  -- 041        sub  c2
        x"D02E",  -- 042        jn   zo1
        x"0024",  -- 043        ld   t
        x"1024",  -- 044        add  t
        x"8024",  -- 045        st   t
        x"020B",  -- 046 zo1    ld   <s9
        x"D033",  -- 047        jn   zo2
        x"0031",  -- 048        ld   zf
        x"1024",  -- 049        add  t
        x"C035",  -- 050        jmp  zo3
        x"0031",  -- 051 zo2    ld   zf
        x"3024",  -- 052        sub  t
        x"8031",  -- 053 zo3    st   zf
        x"5002",  -- 054        shr  1
        x"101B",  -- 055        add  c16384
        x"501E",  -- 056        shr  15
        x"8032",  -- 057        st   cyf
        x"1033",  -- 058        add  ev
        x"8033",  -- 059        st   ev
        x"8242",  -- 060        st   >ee
        x"0031",  -- 061        ld   zf
        x"3002",  -- 062        sub  cmin
        x"5002",  -- 063        shr  1
        x"8034",  -- 064        st   f15                 ; f, 32768 = 1
        x"5006",  -- 065        shr  3
        x"8035",  -- 066        st   xx
        x"0001",  -- 067        ld   mone
        x"8036",  -- 068        st   rs
        x"C1B8",  -- 069        jmp  exp
        x"0038",  -- 070 r0     ld   r
        x"8024",  -- 071        st   t
        x"6018",  -- 072        mulq c6068
        x"1024",  -- 073        add  t
        x"8039",  -- 074        st   z
        x"0072",  -- 075        ld   e+2
        x"600E",  -- 076        mulq c55
        x"8024",  -- 077        st   t
        x"0209",  -- 078        ld   <ft
        x"3005",  -- 079        sub  c2
        x"D054",  -- 080        jn   tu1
        x"0024",  -- 081        ld   t
        x"1024",  -- 082        add  t
        x"8024",  -- 083        st   t
        x"003C",  -- 084 tu1    ld   ang
        x"1024",  -- 085        add  t
        x"803C",  -- 086        st   ang
        x"803E",  -- 087        st   an
        x"101B",  -- 088        add  c16384
        x"803F",  -- 089        st   an+1
        x"0000",  -- 090        ld   one
        x"8023",  -- 091 si1    st   xv
        x"8310",  -- 092        st   >x
        x"043E",  -- 093        ld   an[b]
        x"D062",  -- 094        jn   si2
        x"0003",  -- 095        ld   c7fff
        x"343E",  -- 096        sub  an[b]
        x"C063",  -- 097        jmp  si3
        x"3002",  -- 098 si2    sub  cmin
        x"643E",  -- 099 si3    mulq an[b]
        x"8024",  -- 100        st   t
        x"1024",  -- 101        add  t
        x"8024",  -- 102        st   t
        x"1024",  -- 103        add  t
        x"8024",  -- 104        st   t
        x"E06C",  -- 105        jp   si4
        x"0001",  -- 106        ld   mone
        x"3024",  -- 107        sub  t
        x"601D",  -- 108 si4    mulq c225
        x"101E",  -- 109        add  c774
        x"6024",  -- 110        mulq t
        x"8440",  -- 111        st   sn[b]
        x"0023",  -- 112        ld   xv
        x"3000",  -- 113        sub  one
        x"E05B",  -- 114        jp   si1
        x"0039",  -- 115        ld   z
        x"1039",  -- 116        add  z
        x"602E",  -- 117        mulq hq
        x"803A",  -- 118        st   zh
        x"0039",  -- 119        ld   z
        x"5004",  -- 120        shr  2
        x"1039",  -- 121        add  z
        x"1039",  -- 122        add  z
        x"602F",  -- 123        mulq vq
        x"803B",  -- 124        st   zl
        x"003A",  -- 125        ld   zh
        x"6041",  -- 126        mulq sn+1
        x"80A0",  -- 127        st   ax
        x"8301",  -- 128        st   >dx
        x"003A",  -- 129        ld   zh
        x"6040",  -- 130        mulq sn
        x"80A8",  -- 131        st   ax+8
        x"8304",  -- 132        st   >dy
        x"003B",  -- 133        ld   zl
        x"6040",  -- 134        mulq sn
        x"8024",  -- 135        st   t
        x"0004",  -- 136        ld   zero
        x"3024",  -- 137        sub  t
        x"80A1",  -- 138        st   ax+1
        x"003B",  -- 139        ld   zl
        x"6041",  -- 140        mulq sn+1
        x"80A9",  -- 141        st   ax+9
        x"0039",  -- 142        ld   z
        x"5002",  -- 143        shr  1
        x"1039",  -- 144        add  z
        x"8024",  -- 145        st   t
        x"0072",  -- 146        ld   e+2
        x"6024",  -- 147        mulq t
        x"8024",  -- 148        st   t
        x"0209",  -- 149        ld   <ft
        x"3005",  -- 150        sub  c2
        x"D09B",  -- 151        jn   pa1
        x"0024",  -- 152        ld   t
        x"1024",  -- 153        add  t
        x"8024",  -- 154        st   t
        x"0024",  -- 155 pa1    ld   t
        x"6041",  -- 156        mulq sn+1
        x"80A4",  -- 157        st   ax+4
        x"0024",  -- 158        ld   t
        x"6040",  -- 159        mulq sn
        x"80AC",  -- 160        st   ax+12
        x"020A",  -- 161        ld   <s7                 ; Mirror: a line ends where it began, so nothing is taken back after it
        x"D0A5",  -- 162        jn   mi1
        x"002B",  -- 163        ld   cw
        x"C0A6",  -- 164        jmp  mi2
        x"0004",  -- 165 mi1    ld   zero
        x"8030",  -- 166 mi2    st   cwm
        x"0008",  -- 167        ld   c8
        x"8023",  -- 168 axl    st   xv
        x"8310",  -- 169        st   >x
        x"020A",  -- 170        ld   <s7
        x"D0B3",  -- 171        jn   am
        x"0004",  -- 172        ld   zero
        x"3CA0",  -- 173        sub  ax[y]
        x"8CA5",  -- 174        st   ax+5[y]
        x"0004",  -- 175        ld   zero
        x"3CA1",  -- 176        sub  ax+1[y]
        x"8CA6",  -- 177        st   ax+6[y]
        x"C0B7",  -- 178        jmp  a1
        x"0CA0",  -- 179 am     ld   ax[y]
        x"8CA5",  -- 180        st   ax+5[y]
        x"0CA1",  -- 181        ld   ax+1[y]
        x"8CA6",  -- 182        st   ax+6[y]
        x"0032",  -- 183 a1     ld   cyf
        x"D0C7",  -- 184        jn   ah
        x"3000",  -- 185        sub  one
        x"D0D9",  -- 186        jn   a2
        x"0CA2",  -- 187        ld   ax+2[y]             ; the place x 2
        x"101B",  -- 188        add  c16384
        x"501E",  -- 189        shr  15
        x"8024",  -- 190        st   t
        x"0CA2",  -- 191        ld   ax+2[y]
        x"1CA2",  -- 192        add  ax+2[y]
        x"8CA2",  -- 193        st   ax+2[y]
        x"0CA3",  -- 194        ld   ax+3[y]
        x"1CA3",  -- 195        add  ax+3[y]
        x"1024",  -- 196        add  t
        x"8CA3",  -- 197        st   ax+3[y]
        x"C0D9",  -- 198        jmp  a2
        x"0CA3",  -- 199 ah     ld   ax+3[y]             ; the place / 2
        x"5002",  -- 200        shr  1
        x"8024",  -- 201        st   t
        x"1024",  -- 202        add  t
        x"3CA3",  -- 203        sub  ax+3[y]
        x"D0D0",  -- 204        jn   ah1
        x"0CA2",  -- 205        ld   ax+2[y]
        x"5002",  -- 206        shr  1
        x"C0D3",  -- 207        jmp  ah2
        x"0CA2",  -- 208 ah1    ld   ax+2[y]
        x"5002",  -- 209        shr  1
        x"3002",  -- 210        sub  cmin
        x"8CA2",  -- 211 ah2    st   ax+2[y]
        x"5002",  -- 212        shr  1
        x"101B",  -- 213        add  c16384
        x"501E",  -- 214        shr  15
        x"1024",  -- 215        add  t
        x"8CA3",  -- 216        st   ax+3[y]
        x"0CA2",  -- 217 a2     ld   ax+2[y]             ; the pan, twice
        x"1CA4",  -- 218        add  ax+4[y]
        x"8CA2",  -- 219        st   ax+2[y]
        x"5002",  -- 220        shr  1
        x"101B",  -- 221        add  c16384
        x"501E",  -- 222        shr  15
        x"1CA3",  -- 223        add  ax+3[y]
        x"8CA3",  -- 224        st   ax+3[y]
        x"0CA2",  -- 225        ld   ax+2[y]
        x"1CA4",  -- 226        add  ax+4[y]
        x"8CA2",  -- 227        st   ax+2[y]
        x"5002",  -- 228        shr  1
        x"101B",  -- 229        add  c16384
        x"501E",  -- 230        shr  15
        x"1CA3",  -- 231        add  ax+3[y]
        x"8CA3",  -- 232        st   ax+3[y]
        x"0CA2",  -- 233        ld   ax+2[y]
        x"8DD0",  -- 234        st   fl[y]
        x"D0EE",  -- 235        jn   f1
        x"0CA3",  -- 236        ld   ax+3[y]
        x"C0F0",  -- 237        jmp  f2
        x"0CA3",  -- 238 f1     ld   ax+3[y]
        x"3000",  -- 239        sub  one
        x"8DD1",  -- 240 f2     st   fl+1[y]
        x"002C",  -- 241        ld   cwh
        x"4CA5",  -- 242        mul  ax+5[y]
        x"8DD3",  -- 243        st   fl+3[y]
        x"0206",  -- 244        ld   <ql
        x"8DD2",  -- 245        st   fl+2[y]
        x"002D",  -- 246        ld   ch
        x"4CA6",  -- 247        mul  ax+6[y]
        x"8DD5",  -- 248        st   fl+5[y]
        x"0206",  -- 249        ld   <ql
        x"8DD4",  -- 250        st   fl+4[y]
        x"0004",  -- 251        ld   zero
        x"3CA6",  -- 252        sub  ax+6[y]
        x"3CA6",  -- 253        sub  ax+6[y]
        x"8DE0",  -- 254        st   tl[y]
        x"D102",  -- 255        jn   t1
        x"0004",  -- 256        ld   zero
        x"C103",  -- 257        jmp  t2
        x"0001",  -- 258 t1     ld   mone
        x"8DE1",  -- 259 t2     st   tl+1[y]
        x"0CA1",  -- 260        ld   ax+1[y]
        x"1CA1",  -- 261        add  ax+1[y]
        x"8DF0",  -- 262        st   bl[y]
        x"D10A",  -- 263        jn   b2
        x"0004",  -- 264        ld   zero
        x"C10B",  -- 265        jmp  b3
        x"0001",  -- 266 b2     ld   mone
        x"8DF1",  -- 267 b3     st   bl+1[y]
        x"0030",  -- 268        ld   cwm
        x"4CA5",  -- 269        mul  ax+5[y]
        x"8DE3",  -- 270        st   tl+3[y]
        x"8DF3",  -- 271        st   bl+3[y]
        x"0206",  -- 272        ld   <ql
        x"8DE2",  -- 273        st   tl+2[y]
        x"8DF2",  -- 274        st   bl+2[y]
        x"0023",  -- 275        ld   xv
        x"3008",  -- 276        sub  c8
        x"E0A8",  -- 277        jp   axl
        x"0003",  -- 278        ld   c7fff
        x"3077",  -- 279        sub  e+7
        x"8024",  -- 280        st   t
        x"6024",  -- 281        mulq t
        x"8027",  -- 282        st   w
        x"6016",  -- 283        mulq c1152
        x"8024",  -- 284        st   t
        x"0017",  -- 285        ld   c5033
        x"3024",  -- 286        sub  t
        x"8028",  -- 287        st   lr
        x"8288",  -- 288        st   >lr0
        x"0003",  -- 289        ld   c7fff
        x"3034",  -- 290        sub  f15
        x"8025",  -- 291        st   u
        x"5008",  -- 292        shr  4
        x"8026",  -- 293        st   v
        x"0028",  -- 294        ld   lr
        x"3026",  -- 295        sub  v
        x"8290",  -- 296        st   >lrs
        x"0027",  -- 297        ld   w
        x"601C",  -- 298        mulq c18432
        x"8035",  -- 299        st   xx
        x"8029",  -- 300        st   bs
        x"0004",  -- 301        ld   zero
        x"8036",  -- 302        st   rs
        x"C1B8",  -- 303        jmp  exp
        x"0038",  -- 304 r1     ld   r
        x"601A",  -- 305        mulq c28531
        x"8281",  -- 306        st   >tt
        x"0029",  -- 307        ld   bs
        x"1025",  -- 308        add  u
        x"8035",  -- 309        st   xx
        x"0000",  -- 310        ld   one
        x"8036",  -- 311        st   rs
        x"C1B8",  -- 312        jmp  exp
        x"0038",  -- 313 r2     ld   r
        x"6019",  -- 314        mulq c10977
        x"1038",  -- 315        add  r
        x"500C",  -- 316        shr  6
        x"8025",  -- 317        st   u
        x"5002",  -- 318        shr  1
        x"1025",  -- 319        add  u
        x"1005",  -- 320        add  c2
        x"8282",  -- 321        st   >ts
        x"0034",  -- 322        ld   f15
        x"6034",  -- 323        mulq f15
        x"802A",  -- 324        st   fq
        x"0029",  -- 325        ld   bs
        x"5002",  -- 326        shr  1
        x"8026",  -- 327        st   v
        x"0003",  -- 328        ld   c7fff
        x"3026",  -- 329        sub  v
        x"602A",  -- 330        mulq fq
        x"8026",  -- 331        st   v
        x"1026",  -- 332        add  v
        x"1029",  -- 333        add  bs
        x"8035",  -- 334        st   xx
        x"0005",  -- 335        ld   c2
        x"8036",  -- 336        st   rs
        x"C1B8",  -- 337        jmp  exp
        x"0038",  -- 338 r3     ld   r
        x"601A",  -- 339        mulq c28531
        x"8284",  -- 340        st   >tz
        x"0026",  -- 341        ld   v
        x"5006",  -- 342        shr  3
        x"8025",  -- 343        st   u
        x"5004",  -- 344        shr  2
        x"1025",  -- 345        add  u
        x"8025",  -- 346        st   u
        x"0028",  -- 347        ld   lr
        x"3025",  -- 348        sub  u
        x"E15F",  -- 349        jp   lz1
        x"0004",  -- 350        ld   zero
        x"8221",  -- 351 lz1    st   >lrz
        x"0032",  -- 352        ld   cyf
        x"D167",  -- 353        jn   lwh
        x"3000",  -- 354        sub  one
        x"D16A",  -- 355        jn   lw1
        x"0021",  -- 356        ld   wt
        x"1021",  -- 357        add  wt
        x"C16B",  -- 358        jmp  lw2
        x"0021",  -- 359 lwh    ld   wt
        x"5002",  -- 360        shr  1
        x"C16B",  -- 361        jmp  lw2
        x"0021",  -- 362 lw1    ld   wt
        x"1010",  -- 363 lw2    add  c46
        x"8021",  -- 364        st   wt
        x"0209",  -- 365        ld   <ft
        x"3005",  -- 366        sub  c2
        x"D173",  -- 367        jn   lw3
        x"0021",  -- 368        ld   wt
        x"1010",  -- 369        add  c46
        x"8021",  -- 370        st   wt
        x"0021",  -- 371 lw3    ld   wt
        x"500E",  -- 372        shr  7
        x"8302",  -- 373        st   >wt
        x"002A",  -- 374        ld   fq
        x"6012",  -- 375        mulq c58
        x"300F",  -- 376        sub  c26
        x"8241",  -- 377        st   >la
        x"0003",  -- 378        ld   c7fff
        x"3034",  -- 379        sub  f15
        x"8024",  -- 380        st   t
        x"6024",  -- 381        mulq t
        x"6012",  -- 382        mulq c58
        x"300F",  -- 383        sub  c26
        x"8228",  -- 384        st   >lb
        x"0071",  -- 385        ld   e+1
        x"6011",  -- 386        mulq c56
        x"1009",  -- 387        add  c10
        x"8244",  -- 388        st   >dn
        x"0075",  -- 389        ld   e+5
        x"600D",  -- 390        mulq ckg
        x"8224",  -- 391        st   >kg
        x"0073",  -- 392        ld   e+3
        x"600C",  -- 393        mulq csp
        x"1005",  -- 394        add  c2
        x"8024",  -- 395        st   t
        x"0209",  -- 396        ld   <ft
        x"3005",  -- 397        sub  c2
        x"D192",  -- 398        jn   sp1
        x"0024",  -- 399        ld   t
        x"1024",  -- 400        add  t
        x"8024",  -- 401        st   t
        x"003D",  -- 402 sp1    ld   spn
        x"1024",  -- 403        add  t
        x"803D",  -- 404        st   spn
        x"8248",  -- 405        st   >sp
        x"0006",  -- 406        ld   c4
        x"8023",  -- 407 zl1    st   xv
        x"8310",  -- 408        st   >x
        x"0022",  -- 409        ld   bt
        x"300A",  -- 410        sub  c16
        x"E19E",  -- 411        jp   z1
        x"0E00",  -- 412        ld   <k[x]
        x"8C78",  -- 413        st   g0[x]
        x"0C78",  -- 414 z1     ld   g0[x]
        x"D1AC",  -- 415        jn   z3
        x"3E00",  -- 416        sub  <k[x]
        x"D1AA",  -- 417        jn   z2
        x"3000",  -- 418        sub  one
        x"E1AA",  -- 419        jp   z2
        x"0E00",  -- 420        ld   <k[x]
        x"3014",  -- 421        sub  c256
        x"E1AC",  -- 422        jp   z3
        x"0E00",  -- 423        ld   <k[x]
        x"500A",  -- 424        shr  5
        x"C1AE",  -- 425        jmp  z4
        x"0001",  -- 426 z2     ld   mone
        x"8C78",  -- 427        st   g0[x]
        x"0C68",  -- 428 z3     ld   h[x]
        x"5018",  -- 429        shr  12
        x"8C80",  -- 430 z4     st   zn[x]
        x"0023",  -- 431        ld   xv
        x"3006",  -- 432        sub  c4
        x"E197",  -- 433        jp   zl1
        x"0080",  -- 434        ld   zn
        x"8250",  -- 435        st   >gd
        x"0084",  -- 436        ld   zn+4
        x"8230",  -- 437        st   >pl
        x"8308",  -- 438        st   >go                 ; the view's numbers are all there: the field's start is added up
        x"C1B7",  -- 439 halt   jmp  halt
        x"0035",  -- 440 exp    ld   xx
        x"400A",  -- 441        mul  c16
        x"8310",  -- 442        st   >x
        x"0206",  -- 443        ld   <ql
        x"5002",  -- 444        shr  1
        x"E1BF",  -- 445        jp   ex1
        x"3002",  -- 446        sub  cmin
        x"8037",  -- 447 ex1    st   g
        x"6020",  -- 448        mulq cb
        x"8024",  -- 449        st   t
        x"001F",  -- 450        ld   ca
        x"3024",  -- 451        sub  t
        x"8024",  -- 452        st   t
        x"0037",  -- 453        ld   g
        x"6024",  -- 454        mulq t
        x"8024",  -- 455        st   t
        x"0003",  -- 456        ld   c7fff
        x"3024",  -- 457        sub  t
        x"6C90",  -- 458        mulq pw[x]
        x"8038",  -- 459        st   r
        x"0036",  -- 460        ld   rs
        x"D046",  -- 461        jn   r0
        x"3000",  -- 462        sub  one
        x"D130",  -- 463        jn   r1
        x"3000",  -- 464        sub  one
        x"D139",  -- 465        jn   r2
        x"C152",  -- 466        jmp  r3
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
        x"0010",  -- 522 c16    16
        x"0011",  -- 523 c17    17
        x"0018",  -- 524 csp    24
        x"0038",  -- 525 ckg    56
        x"0037",  -- 526 c55    55
        x"001A",  -- 527 c26    26
        x"002E",  -- 528 c46    46
        x"0038",  -- 529 c56    56
        x"003A",  -- 530 c58    58
        x"0080",  -- 531 c128   128
        x"0100",  -- 532 c256   256
        x"0444",  -- 533 c1092  1092
        x"0480",  -- 534 c1152  1152
        x"13A9",  -- 535 c5033  5033
        x"17B4",  -- 536 c6068  6068
        x"2AE1",  -- 537 c10977 10977
        x"6F73",  -- 538 c28531 28531
        x"4000",  -- 539 c16384 16384
        x"4800",  -- 540 c18432 18432
        x"1CCD",  -- 541 c225   7373
        x"6312",  -- 542 c774   25362
        x"55F7",  -- 543 ca     22007
        x"15F7",  -- 544 cb     5623
        x"0000",  -- 545 wt     0
        x"0000",  -- 546 bt     0
        x"0000",  -- 547 xv     0
        x"0000",  -- 548 t      0
        x"0000",  -- 549 u      0
        x"0000",  -- 550 v      0
        x"0000",  -- 551 w      0
        x"0000",  -- 552 lr     0
        x"0000",  -- 553 bs     0
        x"0000",  -- 554 fq     0
        x"0780",  -- 555 cw     1920
        x"03C0",  -- 556 cwh    960
        x"0438",  -- 557 ch     1080
        x"4000",  -- 558 hq     16384
        x"1C72",  -- 559 vq     7282
        x"0780",  -- 560 cwm    1920
        x"0000",  -- 561 zf     0
        x"0000",  -- 562 cyf    0
        x"0003",  -- 563 ev     3
        x"4000",  -- 564 f15    16384
        x"0000",  -- 565 xx     0
        x"0000",  -- 566 rs     0
        x"0000",  -- 567 g      0
        x"0000",  -- 568 r      0
        x"1AD2",  -- 569 z      6866
        x"0000",  -- 570 zh     0
        x"0000",  -- 571 zl     0
        x"0826",  -- 572 ang    2086
        x"0000",  -- 573 spn    0
        x"0000",  -- 574 an     0, 0
        x"0000",  -- 575        0, 0
        x"0000",  -- 576 sn     0, 0
        x"0000",  -- 577        0, 0
        x"0000",  -- 578
        x"0000",  -- 579
        x"0000",  -- 580
        x"0000",  -- 581
        x"0000",  -- 582
        x"0000",  -- 583
        x"0780",  -- 584 tw     1920, 1920, 1280, 720, 720, 720, 720, 1920
        x"0780",  -- 585        1920, 1920, 1280, 720, 720, 720, 720, 1920
        x"0500",  -- 586        1920, 1920, 1280, 720, 720, 720, 720, 1920
        x"02D0",  -- 587        1920, 1920, 1280, 720, 720, 720, 720, 1920
        x"02D0",  -- 588        1920, 1920, 1280, 720, 720, 720, 720, 1920
        x"02D0",  -- 589        1920, 1920, 1280, 720, 720, 720, 720, 1920
        x"02D0",  -- 590        1920, 1920, 1280, 720, 720, 720, 720, 1920
        x"0780",  -- 591        1920, 1920, 1280, 720, 720, 720, 720, 1920
        x"0438",  -- 592 th     1080, 540, 720, 480, 240, 576, 288, 1080
        x"021C",  -- 593        1080, 540, 720, 480, 240, 576, 288, 1080
        x"02D0",  -- 594        1080, 540, 720, 480, 240, 576, 288, 1080
        x"01E0",  -- 595        1080, 540, 720, 480, 240, 576, 288, 1080
        x"00F0",  -- 596        1080, 540, 720, 480, 240, 576, 288, 1080
        x"0240",  -- 597        1080, 540, 720, 480, 240, 576, 288, 1080
        x"0120",  -- 598        1080, 540, 720, 480, 240, 576, 288, 1080
        x"0438",  -- 599        1080, 540, 720, 480, 240, 576, 288, 1080
        x"4000",  -- 600 thq    16384, 16384, 24576, 32767, 32767, 32767, 32767, 16384
        x"4000",  -- 601        16384, 16384, 24576, 32767, 32767, 32767, 32767, 16384
        x"6000",  -- 602        16384, 16384, 24576, 32767, 32767, 32767, 32767, 16384
        x"7FFF",  -- 603        16384, 16384, 24576, 32767, 32767, 32767, 32767, 16384
        x"7FFF",  -- 604        16384, 16384, 24576, 32767, 32767, 32767, 32767, 16384
        x"7FFF",  -- 605        16384, 16384, 24576, 32767, 32767, 32767, 32767, 16384
        x"7FFF",  -- 606        16384, 16384, 24576, 32767, 32767, 32767, 32767, 16384
        x"4000",  -- 607        16384, 16384, 24576, 32767, 32767, 32767, 32767, 16384
        x"1C72",  -- 608 tvq    7282, 14564, 10923, 16384, 32767, 13653, 27307, 7282
        x"38E4",  -- 609        7282, 14564, 10923, 16384, 32767, 13653, 27307, 7282
        x"2AAB",  -- 610        7282, 14564, 10923, 16384, 32767, 13653, 27307, 7282
        x"4000",  -- 611        7282, 14564, 10923, 16384, 32767, 13653, 27307, 7282
        x"7FFF",  -- 612        7282, 14564, 10923, 16384, 32767, 13653, 27307, 7282
        x"3555",  -- 613        7282, 14564, 10923, 16384, 32767, 13653, 27307, 7282
        x"6AAB",  -- 614        7282, 14564, 10923, 16384, 32767, 13653, 27307, 7282
        x"1C72",  -- 615        7282, 14564, 10923, 16384, 32767, 13653, 27307, 7282
        x"0000",  -- 616 h      0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"4CBA",  -- 617        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"2CC2",  -- 618        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"3326",  -- 619        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"0000",  -- 620        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"7FE0",  -- 621        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"0000",  -- 622        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"5FE8",  -- 623        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"0000",  -- 624 e      0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"4CBA",  -- 625        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"2CC2",  -- 626        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"3326",  -- 627        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"0000",  -- 628        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"7FE0",  -- 629        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"0000",  -- 630        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"5FE8",  -- 631        0, 19642, 11458, 13094, 0, 32736, 0, 24552
        x"0000",  -- 632 g0     0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 633        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 634        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 635        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 636        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 637        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 638        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 639        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 640 zn     0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 641        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 642        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 643        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 644        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 645        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 646        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 647        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 648
        x"0000",  -- 649
        x"0000",  -- 650
        x"0000",  -- 651
        x"0000",  -- 652
        x"0000",  -- 653
        x"0000",  -- 654
        x"0000",  -- 655
        x"2000",  -- 656 pw     8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"1000",  -- 657        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0800",  -- 658        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0400",  -- 659        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0200",  -- 660        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0100",  -- 661        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0080",  -- 662        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0040",  -- 663        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0020",  -- 664        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0010",  -- 665        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0008",  -- 666        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0004",  -- 667        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0002",  -- 668        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0001",  -- 669        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0000",  -- 670        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0000",  -- 671        8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
        x"0000",  -- 672 ax     0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 673        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"2777",  -- 674        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0028",  -- 675        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 676        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 677        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 678        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 679        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 680        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 681        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"CDA3",  -- 682        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0063",  -- 683        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 684        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 685        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 686        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
        x"0000",  -- 687        0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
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

    signal s_lvq, s_c2xq, s_c2yq, s_lrq, s_plq, s_pmq : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_lv  : signal is true;
    attribute no_rw_check of r_c2x : signal is true;
    attribute no_rw_check of r_c2y : signal is true;
    attribute no_rw_check of r_lr  : signal is true;
    attribute no_rw_check of r_pm  : signal is true;

    -- timing class
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_cls  : std_logic_vector(2 downto 0) := "000";
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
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

    -- syncs and avid on their way out
    signal p_av   : std_logic_vector(C_LAT - 1 downto 29) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto 26) := (others => '1');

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
    signal q_f0, q_f1, q_f2, q_f3 : t_ax11 := (others => (others => '0'));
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
    signal h_a, h_b, h_a1, h_b1, h_a2, h_b2, h_a3, h_b3 : std_logic_vector(4 to 10) := (others => '0');

    -- hashes
    type t_al  is array (0 to 6) of unsigned(3 downto 0);
    type t_v16 is array (0 to 6) of unsigned(15 downto 0);
    signal s_al   : t_al := (others => (others => '0'));
    signal hx_d1, hx_d2, hx_d3, hy_d1, hy_d2, hy_d3 : unsigned(14 downto 0) := (others => '0');
    signal h_v1, h_v2, h_c : t_v16 := (others => (others => '0'));
    signal s_hit  : std_logic_vector(0 to 6) := (others => '0');

    -- stems
    type t_sga is array (0 to 2) of std_logic_vector(1 to 5);
    signal s_sga  : t_sga;
    signal s_sg1, s_sg2 : std_logic_vector(1 to 5) := (others => '0');
    signal st_h, st_d, s_sth, s_std : std_logic_vector(1 to 5) := (others => '0');

    -- the two flowers at t12: the hash, how far the cell is from the smallest, is there one, a sprout, one of the largest
    type t_u16x2 is array (0 to 1) of unsigned(15 downto 0);
    type t_u3x2  is array (0 to 1) of unsigned(2 downto 0);
    signal r_c    : t_u16x2 := (others => (others => '0'));
    signal r_sh   : t_u3x2 := (others => (others => '0'));
    type t_v7x2  is array (0 to 1) of std_logic_vector(6 downto 0);
    signal r_oh   : t_v7x2 := (others => (others => '0'));               -- r_sh as one bit of seven
    signal r_fl, r_l6 : std_logic_vector(0 to 1) := "00";
    signal r_l0, r_t : std_logic := '0';                             -- the first is of the largest grid; three discs or more hold the pixel
    signal m_kind, m_k13 : std_logic_vector(1 downto 0) := "00";         -- behind them: 2 a stem's upper half, 1 its lower half, 0 ground
    signal n_c2x, n_c2y : unsigned(15 downto 0) := (others => '0');

    -- types of a flower's pipe
    type t_u2x2  is array (0 to 1) of unsigned(1 downto 0);
    type t_u8x2  is array (0 to 1) of unsigned(7 downto 0);
    type t_u11x2 is array (0 to 1) of unsigned(10 downto 0);
    type t_u13x2 is array (0 to 1) of unsigned(12 downto 0);
    type t_v3x2  is array (0 to 1) of std_logic_vector(2 downto 0);
    type t_v16x2 is array (0 to 1) of std_logic_vector(15 downto 0);
    type t_s8x2  is array (0 to 1) of signed(7 downto 0);
    type t_s15x2 is array (0 to 1) of signed(14 downto 0);
    type t_u5x2  is array (0 to 1) of unsigned(4 downto 0);

    -- what the two flowers hand on
    type t_fp    is array (0 to 1) of t_s15x2;
    type t_v2x2  is array (0 to 1) of std_logic_vector(1 downto 0);
    type t_v8x2  is array (0 to 1) of std_logic_vector(7 downto 0);
    signal fx_p   : t_fp;                                                -- t29: the place in the lattice, even and odd whorls
    signal fx_dc, fx_vn : t_v2x2;                                        -- t29: whorl spacing; on a vein
    signal fx_cv, fx_sp : std_logic_vector(0 to 1);                      -- (of t29) it covers the pixel; with a green tip
    signal fx_lw  : t_v8x2;                                              -- (of t22) whorls before the heart (4), two colours, ramp (3)
    signal fx_kind : std_logic_vector(1 downto 0);                       -- t22: what is behind the flowers
    signal fx_t   : std_logic;                                           -- t22: three discs or more hold the pixel
    type t_u4x2  is array (0 to 1) of unsigned(3 downto 0);
    signal fx_lt  : t_u4x2;                                              -- (of t29) the built-in light on this flower, 15 = full
    signal y_lt, x_lt : unsigned(3 downto 0) := "1111";
    signal t_q    : std_logic_vector(23 to 29) := (others => '0');
    -- the second pipeline's answer for the pixel before (t30)
    signal y_p    : t_s15x2 := (others => (others => '0'));
    signal y_dc, y_vn : std_logic_vector(1 downto 0) := "00";
    signal y_cv, y_sp : std_logic := '0';
    signal y_lw   : std_logic_vector(7 downto 0) := (others => '0');

    -- the flower chosen
    signal x_p    : t_s15x2 := (others => (others => '0'));
    signal x_dc, x_vn : std_logic_vector(1 downto 0) := "00";
    signal x_cov, x_sep, x_two : std_logic := '0';
    signal x_w    : unsigned(3 downto 0) := (others => '0');
    signal x_code, h_code : std_logic_vector(2 downto 0) := "000";
    signal h_tf   : unsigned(4 downto 0) := (others => '0');
    signal h_sh   : unsigned(2 downto 0) := (others => '0');
    signal h_rim, h_vein, h_odd, h_heart, h_cov, h_sep, h_two : std_logic := '0';
    signal h_k2   : unsigned(1 downto 0) := "00";
    type t_kq is array (23 to 31) of std_logic_vector(1 downto 0);
    signal k_q    : t_kq := (others => "00");

    -- shade and colour
    signal i_sh5  : unsigned(4 downto 0) := (others => '0');
    signal i_ramp, i_set, i_shd : unsigned(2 downto 0) := (others => '0');
    signal i_lc   : std_logic_vector(1 downto 0) := "00";
    signal i_pa   : unsigned(8 downto 0);
    signal i_gl, i_gg, i_y : unsigned(5 downto 0) := (others => '0');
    signal i_u, i_v : signed(4 downto 0) := (others => '0');
    signal i_py   : unsigned(11 downto 0) := (others => '0');
    signal i_pu, i_pv : signed(10 downto 0) := (others => '0');

    -- the camera
    signal g_dk   : unsigned(5 downto 0) := (others => '0');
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
    signal w_x, w_go, w_dy, w_wt, w_la, w_lb, w_dx, w_lrs, w_lr0, w_tz, w_ts, w_tt, w_gd, w_sp, w_dn, w_ee, w_pl, w_kg, w_lrz : std_logic;
    signal s_wt   : unsigned(8 downto 0) := (others => '0');         -- the built-in light: its waves' time, 512 a period
    signal s_la, s_lb : signed(7 downto 0) := (others => '0');       -- and how far the long and the short wave's shade reaches
    signal s_lr0, s_lrs, s_lrz : unsigned(12 downto 0) := (others => '0');
    signal s_tt, s_tz : unsigned(13 downto 0) := (others => '0');
    signal s_ts   : unsigned(8 downto 0) := (others => '0');
    signal s_gd, s_pl : unsigned(2 downto 0) := (others => '0');
    signal s_sp   : unsigned(12 downto 0) := (others => '0');
    signal s_dn   : unsigned(6 downto 0) := to_unsigned(40, 7);
    signal s_e    : unsigned(3 downto 0) := (others => '0');
    signal s_kg   : unsigned(5 downto 0) := (others => '0');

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
                when 4 =>                                                          -- 480p
                    s_cls <= "011"; s_wm1 <= to_unsigned(719, 11);  s_wh2 <= to_unsigned(358, 11); s_hh1 <= to_unsigned(239, 10);
                when 8 =>                                                          -- 576i
                    s_cls <= "110"; s_wm1 <= to_unsigned(719, 11);  s_wh2 <= to_unsigned(358, 11); s_hh1 <= to_unsigned(143, 10);
                when 12 =>                                                         -- 576p
                    s_cls <= "101"; s_wm1 <= to_unsigned(719, 11);  s_wh2 <= to_unsigned(358, 11); s_hh1 <= to_unsigned(287, 10);
                when 5 | 6 | 14 =>                                                 -- 720p
                    s_cls <= "010"; s_wm1 <= to_unsigned(1279, 11); s_wh2 <= to_unsigned(638, 11); s_hh1 <= to_unsigned(359, 10);
                when 1 | 2 | 10 =>                                                 -- 1080i
                    s_cls <= "001"; s_wm1 <= to_unsigned(1919, 11); s_wh2 <= to_unsigned(958, 11); s_hh1 <= to_unsigned(269, 10);
                when others =>                                                     -- 1080p
                    s_cls <= "000"; s_wm1 <= to_unsigned(1919, 11); s_wh2 <= to_unsigned(958, 11); s_hh1 <= to_unsigned(539, 10);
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
            s5_y  <= s4_y;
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
    -- The live picture's ring: written with light and avid at t5, syncs at t2; light and avid come out at t29, syncs at t26.
    -- From there on flip-flops.
    ---------------------------------------------------------------------------
    p_rlv : process(clk)
    begin
        if rising_edge(clk) then
            r_lv(to_integer(s_wp)) <= "000" & std_logic_vector(s5_y) & s_av5 & s2_vs & s2_hs;
            s_lvq <= r_lv(to_integer(s_wp - 23));
        end if;
    end process;

    p_syn : process(clk)
    begin
        if rising_edge(clk) then
            p_hs(C_LAT - 1 downto 27) <= p_hs(C_LAT - 2 downto 26);
            p_vs(C_LAT - 1 downto 27) <= p_vs(C_LAT - 2 downto 26);
            p_av(C_LAT - 1 downto 30) <= p_av(C_LAT - 2 downto 29);
            if p_av(34) = '1' and p_av(33) = '0' then                     -- a line has passed the palette
                b_y <= not b_y;
            end if;
        end if;
    end process;
    p_hs(26) <= s_lvq(0);
    p_vs(26) <= s_lvq(1);
    p_av(29) <= s_lvq(2);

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
    -- low k bits gives the square of the low k + 1, and the square of the signed k + 1: one short add each.
    -- S_k is at t6 (k = 4, 5), t7 (6, 7), t8 (8, 9), t9 (10); kept / 2^(k - 3).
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
        variable v_n   : unsigned(10 downto 0);
        variable v_e   : unsigned(14 downto 0);
    begin
        if rising_edge(clk) then
            for a in 0 to 1 loop
                -- t6
                v_f   := q_f0(a);
                v_n   := not v_f;
                v_g4  := f_sq4(v_f(3 downto 0));
                v_g5  := f_gn(v_g4, v_f(3 downto 0), v_f(4));
                v_g6  := f_gn(v_g5, v_f(4 downto 0), v_f(5));
                v_s4  := f_sn(v_g4, v_n(3 downto 0), v_f(4));
                v_s5  := f_sn(v_g5, v_n(4 downto 0), v_f(5));
                q_g6(a)   <= v_g6;
                q_s(a)(4) <= resize(v_s4(8 downto 1), 14);
                q_s(a)(5) <= resize(v_s5(10 downto 2), 14);
                q_f1(a)   <= v_f;
                -- t7
                v_n   := not q_f1(a);
                v_g7  := f_gn(q_g6(a), q_f1(a)(5 downto 0), q_f1(a)(6));
                v_g8  := f_gn(v_g7, q_f1(a)(6 downto 0), q_f1(a)(7));
                v_s6  := f_sn(q_g6(a), v_n(5 downto 0), q_f1(a)(6));
                v_s7  := f_sn(v_g7, v_n(6 downto 0), q_f1(a)(7));
                q_g8(a)   <= v_g8;
                q_s(a)(6) <= resize(v_s6(12 downto 3), 14);
                q_s(a)(7) <= resize(v_s7(14 downto 4), 14);
                q_f2(a)   <= q_f1(a);
                -- t8
                v_n   := not q_f2(a);
                v_g9  := f_gn(q_g8(a), q_f2(a)(7 downto 0), q_f2(a)(8));
                v_g10 := f_gn(v_g9, q_f2(a)(8 downto 0), q_f2(a)(9));
                v_s8  := f_sn(q_g8(a), v_n(7 downto 0), q_f2(a)(8));
                v_s9  := f_sn(v_g9, v_n(8 downto 0), q_f2(a)(9));
                q_g10(a)  <= v_g10;
                q_s(a)(8) <= resize(v_s8(16 downto 5), 14);
                q_s(a)(9) <= resize(v_s9(18 downto 6), 14);
                q_f3(a)   <= q_f2(a);
                -- t9
                v_n   := not q_f3(a);
                v_s10 := f_sn(q_g10(a), v_n(9 downto 0), q_f3(a)(10));
                q_s(a)(10) <= v_s10(20 downto 7);
            end loop;

            -- with the squares' sum: is the distance squared inside the disc that just holds a full flower (h_a), a small one (h_b, half
            -- the area). The smallest grid's sprouts and the largest grid's flowers have radii
            -- of their own: the first grow out of nothing over the octave, the last shrink to nothing
            for k in 5 to 9 loop
                v_e := resize(q_s(0)(k), 15) + resize(q_s(1)(k), 15);
                h_a(k) <= '0';
                h_b(k) <= '0';
                if v_e < shift_right(resize(s_tt, 15), 10 - k) then
                    h_a(k) <= '1';
                end if;
                if v_e < shift_right(resize(s_tt, 15), 11 - k) then
                    h_b(k) <= '1';
                end if;
            end loop;
            v_e := resize(q_s(0)(4), 15) + resize(q_s(1)(4), 15);
            h_a(4)  <= '0';
            h_b(4)  <= '0';
            if v_e < resize(s_ts, 15) then
                h_a(4) <= '1';
            end if;
            if v_e < resize(s_ts(8 downto 1), 15) then
                h_b(4) <= '1';
            end if;
            v_e := resize(q_s(0)(10), 15) + resize(q_s(1)(10), 15);
            h_a(10) <= '0';
            h_b(10) <= '0';
            if v_e < resize(s_tz, 15) then
                h_a(10) <= '1';
            end if;
            if v_e < resize(s_tz(13 downto 1), 15) then
                h_b(10) <= '1';
            end if;
            h_a1 <= h_a; h_a2 <= h_a1; h_a3 <= h_a2;
            h_b1 <= h_b; h_b2 <= h_b1; h_b3 <= h_b2;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Seven hashes. The cell's number: 8 bits an axis, rounded (the flowers sit on the corners); the grid's number (s_al = octaves travelled
    -- + L, 4 bits) is the key. The place waits three stages, so that the hash's last round meets the disc tests: t9 key and first round,
    -- t10, t11 the hash in full (h_c) and: a flower is there (Density), and its disc holds the pixel (s_hit).
    ---------------------------------------------------------------------------
    p_hash : process(clk)
        variable v_ix, v_iy : unsigned(7 downto 0);
        variable v_c : unsigned(15 downto 0);
        variable v_a, v_b, v_p : std_logic;
        variable v_pr : std_logic_vector(0 to 6);
    begin
        if rising_edge(clk) then
            hx_d1 <= xa(30 downto 16); hx_d2 <= hx_d1; hx_d3 <= hx_d2;
            hy_d1 <= ya(30 downto 16); hy_d2 <= hy_d1; hy_d3 <= hy_d2;
            for L in 0 to 6 loop
                v_ix := hx_d3(14 - L downto 7 - L) + ("0000000" & hx_d3(6 - L));
                v_iy := hy_d3(14 - L downto 7 - L) + ("0000000" & hy_d3(6 - L));
                h_v1(L) <= f_rnd((v_iy & v_ix) xor f_key(s_al(L)), 14, 12);
                h_v2(L) <= f_rnd(h_v1(L), 8, 7);
                v_c     := f_rnd(h_v2(L), 6, 11);
                h_c(L)  <= v_c;
                v_p := '0';
                if ('0' & v_c(5 downto 0)) < s_dn then
                    v_p := '1';
                end if;
                case L is
                    when 6 | 5  => v_a := h_a3(10 - L); v_b := h_b3(10 - L);
                    when 4 | 3  => v_a := h_a2(10 - L); v_b := h_b2(10 - L);
                    when 2 | 1  => v_a := h_a1(10 - L); v_b := h_b1(10 - L);
                    when others => v_a := h_a(10);      v_b := h_b(10);
                end case;
                s_hit(L) <= v_p and ((not v_c(8) and v_a) or (v_c(8) and v_b));
                v_pr(L)  := v_p;
            end loop;
            for L in 1 to 5 loop
                s_sth(L) <= st_h(L) and v_pr(L) and s_sw(1);
                s_std(L) <= st_d(L);
            end loop;
            s_sg1 <= s_sga(0);
            s_sg2 <= s_sg1;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Stems, grids 1 .. 5: from the flower's middle down its cell, bent by (down squared) / (2 cells) to the side the cell's number says,
    -- 1/32 cell wide, thinner in the lower half and thinner again in the last quarter. At t10.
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
        signal t_h, t_d : std_logic_vector(0 to 2) := (others => '0');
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
                t_h(1 to 2) <= t_h(0 to 1);
                t_d(1 to 2) <= t_d(0 to 1);
            end if;
        end process;
        st_h(10 - k) <= t_h(3 - j);
        st_d(10 - k) <= t_d(3 - j);
    end generate;

    ---------------------------------------------------------------------------
    -- The flowers of a pixel, t12: of the discs that hold the pixel the largest goes to the first pipeline (0), the next to the second (1):
    -- their hashes, how far their cells are from the smallest (r_sh), whether there is one at all. Where three or more discs hold the
    -- pixel (r_t), the second pipeline works out the second flower on one colour of a checkerboard of pixels and the third on the other;
    -- p_sel takes the missing one from the pixel to the left. Behind them: a stem (m_kind: 2 its upper half, 1 its lower half) or the
    -- ground. The place inside the cells arrives from its ring.
    ---------------------------------------------------------------------------
    p_rc2x : process(clk)
    begin
        if rising_edge(clk) then
            r_c2x(to_integer(s_wp)) <= std_logic_vector(xa(22 downto 7));
            s_c2xq <= r_c2x(to_integer(s_wp - 5));
        end if;
    end process;
    p_rc2y : process(clk)
    begin
        if rising_edge(clk) then
            r_c2y(to_integer(s_wp)) <= std_logic_vector(ya(22 downto 7));
            s_c2yq <= r_c2y(to_integer(s_wp - 5));
        end if;
    end process;

    p_win : process(clk)
        variable v_fa, v_fb, v_fc : std_logic_vector(0 to 6);
        variable v_n0, v_n1, v_n2, v_t : std_logic;
        variable v_ca, v_cb : unsigned(15 downto 0);
        variable v_sa, v_sb : unsigned(2 downto 0);
        variable v_k : std_logic_vector(1 downto 0);
    begin
        if rising_edge(clk) then
            v_n0 := '1';                                                  -- no disc so far
            v_n1 := '0';                                                  -- just one
            v_n2 := '0';                                                  -- just two
            for L in 0 to 6 loop
                v_fa(L) := s_hit(L) and v_n0;
                v_fb(L) := s_hit(L) and v_n1;
                v_fc(L) := s_hit(L) and v_n2;
                v_n2    := (v_n2 and not s_hit(L)) or (v_n1 and s_hit(L));
                v_n1    := (v_n1 and not s_hit(L)) or (v_n0 and s_hit(L));
                v_n0    := v_n0 and not s_hit(L);
            end loop;
            -- three discs or more: the second pipeline works out the second flower on one colour of a checkerboard of pixels and the
            -- third on the other; the chooser (t30) lets each pixel borrow its left neighbour's answer for the one it did not work out
            v_t := not (v_n0 or v_n1 or v_n2);
            if v_t = '1' and (s_wp(0) xor b_y) = '1' then
                v_fb := v_fc;
            end if;
            r_t <= v_t;
            v_ca := (others => '0');
            v_cb := (others => '0');
            v_sa := "000";
            v_sb := "000";
            for L in 0 to 6 loop
                v_ca := v_ca or (h_c(L) and (15 downto 0 => v_fa(L)));
                v_cb := v_cb or (h_c(L) and (15 downto 0 => v_fb(L)));
                v_sa := v_sa or (to_unsigned(6 - L, 3) and (2 downto 0 => v_fa(L)));
                v_sb := v_sb or (to_unsigned(6 - L, 3) and (2 downto 0 => v_fb(L)));
            end loop;
            r_c(0)  <= v_ca;
            r_c(1)  <= v_cb;
            r_sh(0) <= v_sa;
            r_sh(1) <= v_sb;
            for L in 0 to 6 loop
                r_oh(0)(6 - L) <= v_fa(L);
                r_oh(1)(6 - L) <= v_fb(L);
            end loop;
            r_fl(0) <= not v_n0;
            r_fl(1) <= not v_n0 and not v_n1;
            r_l6(0) <= v_fa(6);
            r_l6(1) <= v_fb(6);
            r_l0    <= s_hit(0);

            v_k := "00";
            for L in 5 downto 1 loop
                if s_sth(L) = '1' then
                    v_k := (not s_std(L)) & s_std(L);
                end if;
            end loop;
            m_kind <= v_k;
            m_k13  <= m_kind;

            n_c2x <= unsigned(s_c2xq);
            n_c2y <= unsigned(s_c2yq);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- A flower, built twice: c = 0 the first of the two, c = 1 the one behind it. Both are worked out for every pixel.
    --   t13  the place inside its cell (11 bits, from the corner the flower sits on: its middle; no flower: a place far outside any
    --        flower); the hash's fourth round n_d (design, colours, turn)
    --   t14  the place as two sizes; signs, design and colours go into a ring (r_ra, out at t21)
    --   t15, t16 the highest bit to the top; t17 table; t18 the logarithms, 512 an octave
    --   t19  their difference and its size, the longer side -> two tables (t20, t21): the angle inside an eighth of a turn (1024) and
    --        what the radius is more than the longer side, each with a slope; t22 slope x place in the step
    --   t23  u_th1 the angle with the flower's own turn; the depth below the flower's edge goes into a ring (r_rq, out at t27)
    --   t24  angle x petals a whorl; t25 the place across a petal (e_ph, 8192 = a petal, its middle at 4096); t26 .. t28 the outline's
    --        depth there for the even whorls (0) and, half a petal on, the odd ones (1): table of 32 points across half a petal, with a
    --        slope, + how far the tips lie inside the edge (the odd ones a whorl's spacing more)
    --   t29  e_p the depth below that outline = the place in the lattice of whorls. 0 or more for one of the two kinds: a petal covers
    --        the pixel. The odd kind's whorl before the first, from place 24 of 32 on: a green tip between the outermost petals, half a
    --        whorl's spacing shorter than they are
    -- Beside it, the built-in light (Osc) on this flower, the same for all of its pixels:
    --   t13  where the flower takes the light (l_px, l_py): the pixel's place rounded to the flower's cell, + a point in that cell
    --        from the flower's hash, in 1/64 of the largest grid's cell
    --   t14  + the waves' time = the phases of two waves along each axis: a long one (a period = the largest grid's cell) and one
    --        of half the length
    --   t15  the long wave's two triangles summed (l_s1), the short wave's (l_s2)
    --   t16  each sum against how far its shade reaches now (s_la, s_lb, from the processor: over an octave of the dive the long
    --        wave's shade shrinks to nothing and the short one's grows, and then the short one is the next octave's long one)
    --        + half a step on every other pixel of a line: sixteen steps of light and the fifteen between them
    --   t17  the darker of the two, 0 .. 15; flip-flops carry it to t29
    ---------------------------------------------------------------------------
    g_fr : for c in 0 to 1 generate
        signal r_lgx, r_lgy : t_r16 := C_LG;                               -- 512 log2(1 + i / 256)
        signal r_an  : t_r16 := C_AN;                                      -- angle
        signal r_co  : t_r16 := C_CO;                                      -- radius - longer side
        signal r_pfe, r_pfo : t_r16 := C_PF;                               -- petal outlines
        signal r_st  : t_r16 := C_ST;                                      -- designs
        signal r_ra  : t_r16 := (others => (others => '0'));               -- what the hash says, t13 -> t21
        signal r_rq  : t_r16 := (others => (others => '0'));               -- depth below the edge, whorl spacing, t22 -> t27
        attribute no_rw_check of r_ra : signal is true;
        attribute no_rw_check of r_rq : signal is true;
        signal s_lgxq, s_lgyq, s_anq, s_coq, s_pfeq, s_pfoq, s_stq, s_raq, s_rqq : std_logic_vector(15 downto 0) := (others => '0');
        signal s_lgq  : t_v16x2;

        signal n_lx, n_ly : signed(10 downto 0) := (others => '0');
        signal n_d    : unsigned(15 downto 0) := (others => '0');
        signal n_cls, n_l6, n_l0 : std_logic := '0';
        signal n_wa   : std_logic_vector(15 downto 0);

        signal l_px, l_py : unsigned(5 downto 0) := (others => '0');
        signal l_a, l_b, l_c, l_d : unsigned(4 downto 0) := (others => '0');
        signal l_s1, l_s2 : unsigned(7 downto 0) := (others => '0');
        signal l_l1, l_l2 : unsigned(3 downto 0) := "1111";
        type t_lq is array (17 to 29) of unsigned(3 downto 0);
        signal l_q    : t_lq := (others => "1111");

        signal u_ax, u_c : t_ax11 := (others => (others => '0'));
        signal u_cc   : t_u2x2 := (others => (others => '0'));
        signal u_la   : t_u8x2 := (others => (others => '0'));
        signal u_lf, u_lf1 : t_v3x2 := (others => "000");
        signal u_p, u_p1 : t_u4x2 := (others => (others => '0'));
        signal u_l    : t_u13x2 := (others => (others => '0'));
        signal u_lhi, u_lh1, u_lh2, u_lh4 : unsigned(12 downto 0) := (others => '0');
        signal u_aa   : unsigned(7 downto 0) := (others => '0');
        signal u_ca   : unsigned(7 downto 0);
        signal u_fa, u_fa1, u_fa2 : unsigned(3 downto 0) := (others => '0');
        signal u_z1, u_z1a, u_z1b, u_z1c, u_sw, u_sw1, u_sw2, u_sw3 : std_logic := '0';
        signal u_an, u_co : std_logic_vector(15 downto 0) := (others => '0');
        signal u_pa, u_av : unsigned(9 downto 0) := (others => '0');
        signal u_pc   : unsigned(7 downto 0) := (others => '0');
        signal u_cv   : unsigned(8 downto 0) := (others => '0');
        signal u_rs, u_th1 : unsigned(12 downto 0) := (others => '0');
        signal a_code : std_logic_vector(2 downto 0) := "000";
        signal a_kind : std_logic_vector(1 downto 0) := "00";
        signal a_q0, a_l6, a_l0 : std_logic := '0';

        signal d_n    : unsigned(4 downto 0) := (others => '0');
        type t_sh2 is array (23 to 25) of std_logic_vector(2 downto 0);
        signal d_sh   : t_sh2 := (others => "000");

        signal e_m0, e_ph : unsigned(12 downto 0) := (others => '0');
        signal e_m1   : unsigned(9 downto 0) := (others => '0');
        signal e_pa   : t_u8x2;
        signal e_fr, e_fr1 : unsigned(4 downto 0) := (others => '0');
        type t_vn is array (26 to 29) of std_logic_vector(1 downto 0);
        signal e_vn   : t_vn := (others => "00");
        signal e_pf   : t_v16x2 := (others => (others => '0'));
        signal e_x    : t_s8x2 := (others => (others => '0'));
        signal e_v0   : t_u11x2 := (others => (others => '0'));
        signal c_q2   : signed(13 downto 0) := (others => '0');
        signal e_dc28, e_dc29 : std_logic_vector(1 downto 0) := "00";
        signal e_p    : t_s15x2 := (others => (others => '0'));
    begin
        -----------------------------------------------------------------------
        -- t13
        -----------------------------------------------------------------------
        p_c : process(clk)
            variable v_x, v_y : unsigned(16 downto 0);
        begin
            if rising_edge(clk) then
                v_x := n_c2x & '0';
                v_y := n_c2y & '0';
                if r_sh(c)(2) = '1' then
                    v_x := "0000" & v_x(16 downto 4);
                    v_y := "0000" & v_y(16 downto 4);
                end if;
                if r_sh(c)(1) = '1' then
                    v_x := "00" & v_x(16 downto 2);
                    v_y := "00" & v_y(16 downto 2);
                end if;
                if r_sh(c)(0) = '1' then
                    v_x := '0' & v_x(16 downto 1);
                    v_y := '0' & v_y(16 downto 1);
                end if;
                if r_fl(c) = '0' then
                    n_lx <= to_signed(1023, 11);
                    n_ly <= to_signed(1023, 11);
                else
                    n_lx <= signed(v_x(10 downto 0));
                    n_ly <= signed(v_y(10 downto 0));
                end if;
                n_d   <= f_rnd(r_c(c), 9, 15);
                n_cls <= r_c(c)(8);
                n_l6  <= r_l6(c);
                if c = 0 then
                    n_l0 <= r_l0;
                else
                    n_l0 <= r_t;                                          -- the second pipeline carries "three or more" in this place
                end if;
            end if;
        end process;

        -----------------------------------------------------------------------
        -- The built-in light on this flower, t13 .. t17, carried to t29
        -----------------------------------------------------------------------
        p_lf : process(clk)
            variable v_oh, v_x, v_y : unsigned(6 downto 0);
            variable v_hx, v_hy : std_logic_vector(1 downto 0);
            variable v_pa, v_pb, v_pc, v_pd : unsigned(7 downto 0);
            variable v_ta, v_tb, v_ua, v_ub : unsigned(6 downto 0);
            variable v_s, v_r : std_logic_vector(9 downto 0);
            variable v_v  : signed(9 downto 0);
        begin
            if rising_edge(clk) then
                -- t13: half a cell is added at the cell's own bit (r_oh; r_sh = how far the cell is from the smallest) and the bits below
                -- the cell are dropped: the grid point. In their place go two bits of the flower's hash: the flower takes the
                -- light at one of 4 x 4 points of its cell. For a small flower that is next to nothing; the largest ones, whose
                -- cell is a whole wave, would otherwise all go dark at the same moment
                v_oh := unsigned(r_oh(c));
                v_x := n_c2x(15 downto 9) + v_oh;
                v_y := n_c2y(15 downto 9) + v_oh;
                v_hx := std_logic_vector(r_c(c)(1 downto 0));
                v_hy := std_logic_vector(r_c(c)(6 downto 5));
                for j in 0 to 5 loop
                    if r_sh(c) <= j then
                        l_px(j) <= v_x(j + 1);
                        l_py(j) <= v_y(j + 1);
                    elsif r_oh(c)(j + 1) = '1' then
                        l_px(j) <= v_hx(1);
                        l_py(j) <= v_hy(1);
                    elsif j < 5 and r_oh(c)(minimum(j + 2, 6)) = '1' then
                        l_px(j) <= v_hx(0);
                        l_py(j) <= v_hy(0);
                    else
                        l_px(j) <= '0';
                        l_py(j) <= '0';
                    end if;
                end loop;
                -- t14: the phases' upper five bits, the lower ones are the time's own. The long wave takes the place in 1/32 of its
                -- length and so does the short one (one bit further down, of the place and of the time), so that the short wave
                -- of one octave is exactly the long wave of the next. Along y the waves run the other way
                l_a <= l_px(5 downto 1) + s_wt(8 downto 4);
                l_b <= l_py(5 downto 1) + not s_wt(8 downto 4);
                l_c <= l_px(4 downto 0) + s_wt(7 downto 3);
                l_d <= l_py(4 downto 0) + not s_wt(7 downto 3);
                -- t15: a triangle 0 .. 127 of each phase (256 a period), two summed a wave
                v_pa := l_a & s_wt(3 downto 1);
                v_pb := l_b & not s_wt(3 downto 1);
                v_pc := l_c & s_wt(2 downto 0);
                v_pd := l_d & not s_wt(2 downto 0);
                if v_pa(7) = '1' then v_ta := not v_pa(6 downto 0); else v_ta := v_pa(6 downto 0); end if;
                if v_pb(7) = '1' then v_tb := not v_pb(6 downto 0); else v_tb := v_pb(6 downto 0); end if;
                if v_pc(7) = '1' then v_ua := not v_pc(6 downto 0); else v_ua := v_pc(6 downto 0); end if;
                if v_pd(7) = '1' then v_ub := not v_pd(6 downto 0); else v_ub := v_pd(6 downto 0); end if;
                l_s1 <= resize(v_ta, 8) + resize(v_tb, 8);
                l_s2 <= resize(v_ua, 8) + resize(v_ub, 8);
                -- t16: (sum / 2 + reach + dither) / 2, held to 0 .. 15: full light from 30 up, the darkest below 2 (of 127). The dither
                -- is the adder's carry: every other pixel of a line gets half a step more, and the output's [1 2 1] makes one even
                -- light of the two. Sixteen steps and the fifteen between them
                v_s := "00" & std_logic_vector(l_s1(7 downto 1)) & '1';
                v_r := s_la(7) & std_logic_vector(s_la) & s_wp(0);
                v_v := signed(v_s) + signed(v_r);
                if v_v(9) = '1' then
                    l_l1 <= "0000";
                elsif v_v(8 downto 6) /= "000" then
                    l_l1 <= "1111";
                else
                    l_l1 <= unsigned(v_v(5 downto 2));
                end if;
                v_s := "00" & std_logic_vector(l_s2(7 downto 1)) & '1';
                v_r := s_lb(7) & std_logic_vector(s_lb) & s_wp(0);
                v_v := signed(v_s) + signed(v_r);
                if v_v(9) = '1' then
                    l_l2 <= "0000";
                elsif v_v(8 downto 6) /= "000" then
                    l_l2 <= "1111";
                else
                    l_l2 <= unsigned(v_v(5 downto 2));
                end if;
                -- t17 and on
                if l_l2 < l_l1 then
                    l_q(17) <= l_l2;
                else
                    l_q(17) <= l_l1;
                end if;
                for i in 18 to 29 loop
                    l_q(i) <= l_q(i - 1);
                end loop;
            end if;
        end process;
        fx_lt(c) <= l_q(29);

        -- into the ring: design (4), ramp (3: six petal ramps; 6, 7 = a green flower, with one bit of its palette set), the flower's turn in
        -- eighths with the quarter the place is in already added (3), that quarter's low bit, sprout, largest, class, what is behind
        p_wa : process(n_d, n_lx, n_ly, n_cls, n_l6, n_l0, s_sw, m_k13)
            variable v_q0, v_gr : std_logic;
            variable v_rot : unsigned(2 downto 0);
            variable v_cd  : std_logic_vector(2 downto 0);
        begin
            v_q0  := n_lx(10) xor n_ly(10);
            v_rot := n_d(6 downto 4) + unsigned(std_logic_vector'(n_ly(10) & v_q0 & '0'));
            v_gr  := s_sw(1) and not n_d(10) and not n_d(9);
            v_cd  := std_logic_vector(n_d(13 downto 11));
            if v_cd(2 downto 1) = "11" then
                v_cd := "00" & v_cd(0);
            end if;
            if v_gr = '1' then
                v_cd := "11" & n_d(11);
            end if;
            n_wa <= std_logic_vector(n_d(3 downto 0)) & v_cd & std_logic_vector(v_rot) & v_q0 & n_l6 & n_l0 & n_cls & m_k13;
        end process;

        p_rra : process(clk)
        begin
            if rising_edge(clk) then
                r_ra(to_integer(s_wp)) <= n_wa;
                s_raq <= r_ra(to_integer(s_wp - 7));
            end if;
        end process;

        -----------------------------------------------------------------------
        -- Log radius and angle
        -----------------------------------------------------------------------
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
        s_lgq(0) <= s_lgxq;
        s_lgq(1) <= s_lgyq;
        u_ca     <= u_aa(6 downto 0) & u_fa(3);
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
        p_rst : process(clk)
        begin
            if rising_edge(clk) then
                s_stq <= r_st(to_integer(unsigned(std_logic_vector'((s_raq(11) and s_raq(10)) & std_logic_vector(s_gd) & s_raq(15 downto 12)))));
            end if;
        end process;

        p_pol : process(clk)
            variable v_m  : unsigned(9 downto 0);
            variable v_f  : unsigned(1 downto 0);
            variable v_pp : unsigned(3 downto 0);
            variable v_ad : unsigned(1 downto 0);
            variable v_u  : signed(13 downto 0);
            variable v_au : unsigned(12 downto 0);
            variable v_s  : unsigned(12 downto 0);
            variable v_ng : std_logic;
            variable v_xa, v_xb, v_lo : unsigned(10 downto 0);
        begin
            if rising_edge(clk) then
                -- t14
                if n_lx(10) = '1' then
                    u_ax(0) <= '0' & unsigned(not n_lx(9 downto 0));
                else
                    u_ax(0) <= '0' & unsigned(n_lx(9 downto 0));
                end if;
                if n_ly(10) = '1' then
                    u_ax(1) <= '0' & unsigned(not n_ly(9 downto 0));
                else
                    u_ax(1) <= '0' & unsigned(n_ly(9 downto 0));
                end if;
                for a in 0 to 1 loop
                    -- t15: the highest bit into the top four
                    if u_ax(a)(10 downto 7) /= "0000" then
                        u_c(a)  <= u_ax(a);
                        u_cc(a) <= "00";
                    elsif u_ax(a)(6 downto 3) /= "0000" then
                        u_c(a)  <= u_ax(a)(6 downto 0) & "0000";
                        u_cc(a) <= "01";
                    else
                        u_c(a)  <= u_ax(a)(2 downto 0) & "00000000";
                        u_cc(a) <= "10";
                    end if;
                    -- t16: to the top; the ten bits below it (8 -> table, 2 between its entries); the highest bit's number
                    if u_c(a)(10) = '1' then
                        v_m := u_c(a)(9 downto 0);
                        v_f := "00";
                    elsif u_c(a)(9) = '1' then
                        v_m := u_c(a)(8 downto 0) & '0';
                        v_f := "01";
                    elsif u_c(a)(8) = '1' then
                        v_m := u_c(a)(7 downto 0) & "00";
                        v_f := "10";
                    else
                        v_m := u_c(a)(6 downto 0) & "000";
                        v_f := "11";
                    end if;
                    case u_cc(a) is
                        when "00"   => v_pp := to_unsigned(10, 4) - v_f;
                        when "01"   => v_pp := to_unsigned(6, 4) - v_f;
                        when others =>
                            case v_f is
                                when "00"   => v_pp := "0010";
                                when "01"   => v_pp := "0001";
                                when others => v_pp := "0000";
                            end case;
                    end case;
                    u_la(a) <= v_m(9 downto 2);
                    u_lf(a) <= std_logic_vector(v_m(1 downto 0)) & '0';
                    if v_m(9 downto 2) < 112 then
                        u_lf(a)(0) <= '1';
                    end if;
                    u_p(a)   <= v_pp;
                    -- t17
                    u_p1(a)  <= u_p(a);
                    u_lf1(a) <= u_lf(a);
                    -- t18: the table's value and a quarter, a half, three quarters of its step (2.9 .. 1.4)
                    v_ad := (u_lf1(a)(2) and u_lf1(a)(1) and u_lf1(a)(0)) & (u_lf1(a)(2) xor (u_lf1(a)(1) and u_lf1(a)(0)));
                    u_l(a)   <= (u_p1(a) & unsigned(s_lgq(a)(8 downto 0))) + v_ad;
                end loop;

                -- t19: the difference, its size, the longer side. Up to 4 octaves the tables go in steps of 1/32, from there to 12 in
                -- steps of 1/16
                v_u := signed('0' & u_l(0)) - signed('0' & u_l(1));
                if v_u(13) = '1' then
                    u_lhi <= u_l(1);
                    v_au  := unsigned(not v_u(12 downto 0));
                else
                    u_lhi <= u_l(0);
                    v_au  := unsigned(v_u(12 downto 0));
                end if;
                u_sw <= v_u(13);
                if v_au(12 downto 11) = "00" then
                    u_aa <= '0' & v_au(10 downto 4);
                    u_fa <= v_au(3 downto 0);
                    u_z1 <= '1';
                else
                    u_aa <= '1' & v_au(12) & v_au(10 downto 5);
                    u_fa <= v_au(4 downto 1);
                    u_z1 <= '0';
                end if;
                -- t20
                u_fa1 <= u_fa;
                u_z1a <= u_z1;
                u_sw1 <= u_sw;
                u_lh1 <= u_lhi;
                -- t21
                u_an  <= s_anq;
                u_co  <= s_coq;
                u_fa2 <= u_fa1;
                u_z1b <= u_z1a;
                u_sw2 <= u_sw1;
                u_lh2 <= u_lh1;
                -- t22: slope x place in the step; half an octave less for the small class
                u_pa  <= f_mulu(unsigned(u_an(5 downto 0)), u_fa2);
                u_av  <= unsigned(u_an(15 downto 6));
                u_pc  <= f_mulu(unsigned(u_co(4 downto 0)), u_fa2(2 downto 0));
                u_cv  <= unsigned(u_co(15 downto 7));
                u_z1c <= u_z1b;
                u_sw3 <= u_sw2;
                if s_raq(2) = '1' then
                    u_lh4 <= u_lh2 + 256;
                else
                    u_lh4 <= u_lh2;
                end if;
                a_code <= s_raq(11 downto 9);
                a_q0   <= s_raq(5);
                a_l6   <= s_raq(4);
                a_l0   <= s_raq(3);
                a_kind <= s_raq(1 downto 0);
                -- the flower's own turn: an eighth of a turn x the hash, + the spin: the small class twice as fast, every other ramp
                -- backwards
                v_s := s_sp;
                if s_raq(2) = '1' then
                    v_s := s_sp(11 downto 0) & '0';
                end if;
                if s_raq(9) = '1' then
                    v_s := not v_s;
                end if;
                u_rs  <= (v_s(12 downto 10) + unsigned(s_raq(8 downto 6))) & v_s(9 downto 0);
                -- t23: inside the eighth forwards or backwards: (u_av - slope part) or its inverse, in one add; + the turn
                v_ng := u_sw3 xor a_q0;
                v_xa := (u_av xor (9 downto 0 => v_ng)) & '1';
                v_xb(10 downto 5) := (others => not v_ng);
                v_xb(4 downto 1)  := u_pa(9 downto 6) xor (3 downto 0 => not v_ng);
                v_xb(0)           := not v_ng;
                v_lo  := v_xa + v_xb;
                u_th1 <= u_rs + unsigned(std_logic_vector'("00" & v_ng & std_logic_vector(v_lo(10 downto 1))));
                d_n   <= unsigned(s_stq(15 downto 11));
                d_sh(23) <= s_stq(10 downto 8);
                d_sh(24) <= d_sh(23);
                d_sh(25) <= d_sh(24);
            end if;
        end process;

        -- the depth below the flower's edge: the flower's log radius (the sprouts' and the largest ones' own) - the longer side - what the
        -- radius is more
        p_rrq : process(clk)
            variable v_k   : unsigned(12 downto 0);
            variable v_cor : unsigned(8 downto 0);
            variable v_q   : signed(13 downto 0);
        begin
            if rising_edge(clk) then
                if a_l6 = '1' then
                    v_k := s_lrs;
                elsif c = 0 and a_l0 = '1' then
                    v_k := s_lrz;
                else
                    v_k := s_lr0;
                end if;
                v_cor := (others => '0');
                if u_z1c = '1' then
                    v_cor := u_cv - u_pc(7 downto 5);
                end if;
                v_q := signed('0' & v_k) - signed('0' & u_lh4) - signed(resize(v_cor, 14));
                r_rq(to_integer(s_wp)) <= std_logic_vector(v_q) & s_stq(7 downto 6);
                s_rqq <= r_rq(to_integer(s_wp - 4));
            end if;
        end process;

        -----------------------------------------------------------------------
        -- Petals
        -----------------------------------------------------------------------
        e_pa(0) <= unsigned(d_sh(25)) & (e_ph(11 downto 7) xor (4 downto 0 => not e_ph(12)));
        e_pa(1) <= unsigned(d_sh(25)) & (e_ph(11 downto 7) xor (4 downto 0 => e_ph(12)));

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

        p_pet : process(clk)
            variable v_t  : unsigned(12 downto 0);
            variable v_u  : unsigned(9 downto 0);
            variable v_f, v_g : unsigned(4 downto 0);
            variable v_x  : signed(11 downto 0);
            variable v_cc : unsigned(10 downto 0);
        begin
            if rising_edge(clk) then
                -- t24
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
                -- t25
                e_ph <= e_m0 + (e_m1 & "000");
                -- t26: the place between two of the table's points (the odd whorls': its inverse); the first 64th of a petal's half: a vein
                if e_ph(12) = '1' then
                    v_f := e_ph(6 downto 2);
                else
                    v_f := not e_ph(6 downto 2);
                end if;
                e_fr <= v_f;
                e_vn(26) <= "00";
                if e_pa(0)(4 downto 0) = "00000" and v_f(4) = '0' then
                    e_vn(26)(0) <= '1';
                end if;
                if e_pa(1)(4 downto 0) = "00000" and v_f(4) = '1' then
                    e_vn(26)(1) <= '1';
                end if;
                for i in 27 to 29 loop
                    e_vn(i) <= e_vn(i - 1);
                end loop;
                -- t27
                e_pf(0) <= s_pfeq;
                e_pf(1) <= s_pfoq;
                e_fr1   <= e_fr;
                -- t28: slope x place; the tips lie 1/32 octave inside the edge, the odd whorls' a spacing more (1/8 .. 1 octave)
                for p in 0 to 1 loop
                    if p = 0 then
                        v_g := e_fr1;
                    else
                        v_g := not e_fr1;
                    end if;
                    v_x := f_mul(signed(e_pf(p)(6 downto 0)), v_g);
                    e_x(p) <= v_x(11 downto 4);
                end loop;
                case s_rqq(1 downto 0) is
                    when "00"   => v_cc := to_unsigned(80, 11);
                    when "01"   => v_cc := to_unsigned(144, 11);
                    when "10"   => v_cc := to_unsigned(272, 11);
                    when others => v_cc := to_unsigned(528, 11);
                end case;
                e_v0(0) <= resize(unsigned(e_pf(0)(15 downto 7)), 11) + 16;
                e_v0(1) <= resize(unsigned(e_pf(1)(15 downto 7)), 11) + v_cc;
                c_q2    <= signed(s_rqq(15 downto 2));
                e_dc28  <= s_rqq(1 downto 0);
                e_dc29  <= e_dc28;
                -- t29
                for p in 0 to 1 loop
                    e_p(p) <= resize(c_q2, 15) - signed(resize(e_v0(p), 15)) - resize(e_x(p), 15);
                end loop;
            end if;
        end process;

        -- does it cover the pixel: a petal of either kind, or a green tip (Greenery)
        p_cv : process(e_p, e_dc29, s_sw)
            variable v_o  : signed(14 downto 0);
            variable v_m1 : std_logic;
            variable v_t  : std_logic_vector(3 downto 0);
            variable v_pet, v_sep : std_logic;
        begin
            v_o  := e_p(1);
            v_m1 := '0';
            case e_dc29 is
                when "00"   =>
                    if v_o(14 downto 7) = "11111111" then
                        v_m1 := '1';
                    end if;
                    v_t := std_logic_vector(v_o(6 downto 3));
                when "01"   =>
                    if v_o(14 downto 8) = "1111111" then
                        v_m1 := '1';
                    end if;
                    v_t := std_logic_vector(v_o(7 downto 4));
                when "10"   =>
                    if v_o(14 downto 9) = "111111" then
                        v_m1 := '1';
                    end if;
                    v_t := std_logic_vector(v_o(8 downto 5));
                when others =>
                    if v_o(14 downto 10) = "11111" then
                        v_m1 := '1';
                    end if;
                    v_t := std_logic_vector(v_o(9 downto 6));
            end case;
            v_sep := v_m1 and s_sw(1) and v_t(3) and v_t(2);
            v_pet := not e_p(0)(14) or not e_p(1)(14);
            fx_cv(c) <= v_pet or v_sep;
            fx_sp(c) <= v_sep and not v_pet;
        end process;

        fx_p(c)  <= e_p;
        fx_dc(c) <= e_dc29;
        fx_vn(c) <= e_vn(29);
        fx_lw(c) <= s_stq(5 downto 2) & s_stq(0) & a_code;
        g_kd : if c = 1 generate
            fx_kind <= a_kind;
            fx_t    <= a_l0;
        end generate;
    end generate;

    ---------------------------------------------------------------------------
    -- Both flowers' design and colours wait in one ring (t22 -> t29); what is behind the flowers waits in flip-flops.
    ---------------------------------------------------------------------------
    p_rlr : process(clk)
    begin
        if rising_edge(clk) then
            r_lr(to_integer(s_wp)) <= fx_lw(1) & fx_lw(0);
            s_lrq <= r_lr(to_integer(s_wp - 6));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The flower chosen. t30: the first where it covers the pixel, else the second, else the third: its place in the lattice (x_p), its
    -- design. Where three discs hold the pixel (t_q), the second pipeline has worked out the second or the third flower, by the
    -- checkerboard; the other one is the answer it gave for the pixel to the left (y_*), which is the same flower one pixel away.
    -- t31: which whorl of each kind the pixel is in (v_k) and where in it (v_tf of 32; v_rm: on its rim; v_sh: how near the next whorl's
    -- edge above); the whorl on top; the heart (whorl number >= the design's), the whorl's number up to 3.
    ---------------------------------------------------------------------------
    p_sel : process(clk)
        type t_k  is array (0 to 1) of signed(7 downto 0);
        type t_tf is array (0 to 1) of unsigned(4 downto 0);
        type t_s3 is array (0 to 1) of unsigned(2 downto 0);
        type t_k2 is array (0 to 1) of unsigned(1 downto 0);
        type t_th is array (0 to 1) of unsigned(3 downto 0);
        variable v_k  : t_k;
        variable v_tf : t_tf;
        variable v_sh : t_s3;
        variable v_k2 : t_k2;
        variable v_th : t_th;
        variable v_rm, v_ht : std_logic_vector(0 to 1);
        variable v_p  : signed(14 downto 0);
        variable v_z, v_7, v_o, v_r : std_logic;
        variable v_wh : unsigned(4 downto 0);
        variable v_own, v_prv : std_logic;
    begin
        if rising_edge(clk) then
            -- t30. Where three discs or more hold the pixel, the second pipeline has worked out the second flower on one colour of the
            -- checkerboard and the third on the other; the pixel before has the other one. The second flower goes before the third
            y_p  <= fx_p(1);
            y_dc <= fx_dc(1);
            y_vn <= fx_vn(1);
            y_sp <= fx_sp(1);
            y_cv <= fx_cv(1);
            y_lt <= fx_lt(1);
            y_lw <= s_lrq(15 downto 8);
            t_q(23) <= fx_t;
            t_q(24 to 29) <= t_q(23 to 28);
            v_own := fx_cv(1);
            v_prv := y_cv and t_q(29);
            if t_q(29) = '1' and (s_wp(0) xor b_y) = '1' then                 -- this pixel has the third: the neighbour's second first
                v_own := v_own and not v_prv;
            else
                v_prv := v_prv and not v_own;
            end if;
            x_cov <= fx_cv(0) or v_own or v_prv;
            if fx_cv(0) = '1' then
                x_p    <= fx_p(0);
                x_dc   <= fx_dc(0);
                x_vn   <= fx_vn(0);
                x_sep  <= fx_sp(0);
                x_w    <= unsigned(s_lrq(7 downto 4));
                x_two  <= s_lrq(3);
                x_code <= s_lrq(2 downto 0);
                x_lt   <= fx_lt(0);
            elsif v_prv = '1' then
                x_p    <= y_p;
                x_dc   <= y_dc;
                x_vn   <= y_vn;
                x_sep  <= y_sp;
                x_w    <= unsigned(y_lw(7 downto 4));
                x_two  <= y_lw(3);
                x_code <= y_lw(2 downto 0);
                x_lt   <= y_lt;
            else
                x_p    <= fx_p(1);
                x_dc   <= fx_dc(1);
                x_vn   <= fx_vn(1);
                x_sep  <= fx_sp(1);
                x_w    <= unsigned(s_lrq(15 downto 12));
                x_two  <= s_lrq(11);
                x_code <= s_lrq(10 downto 8);
                x_lt   <= fx_lt(1);
            end if;
            k_q(23) <= fx_kind;
            for i in 24 to 31 loop
                k_q(i) <= k_q(i - 1);
            end loop;

            -- t31. A whorl of one kind is 2 spacings deep: 128, 256, 512 or 1024
            for p in 0 to 1 loop
                v_p := x_p(p);
                case x_dc is
                    when "00"   => v_k(p) := resize(v_p(14 downto 7), 8);  v_tf(p) := unsigned(v_p(6 downto 2));
                    when "01"   => v_k(p) := resize(v_p(14 downto 8), 8);  v_tf(p) := unsigned(v_p(7 downto 3));
                    when "10"   => v_k(p) := resize(v_p(14 downto 9), 8);  v_tf(p) := unsigned(v_p(8 downto 4));
                    when others => v_k(p) := resize(v_p(14 downto 10), 8); v_tf(p) := unsigned(v_p(9 downto 5));
                end case;
                v_z := not (v_p(6) or v_p(5) or v_p(4));
                v_7 := '0';
                if x_dc /= "00" then
                    if v_p(7) = '1' then v_z := '0'; else v_7 := '1'; end if;
                end if;
                if x_dc(1) = '1' then
                    if v_p(8) = '1' then v_z := '0'; else v_7 := '1'; end if;
                end if;
                if x_dc = "11" then
                    if v_p(9) = '1' then v_z := '0'; else v_7 := '1'; end if;
                end if;
                v_rm(p) := v_z and not (v_p(3) and v_p(2));
                if v_7 = '1' then
                    v_sh(p) := "111";
                else
                    v_sh(p) := unsigned(not v_p(6 downto 4));
                end if;
                if v_k(p)(6 downto 2) /= "00000" then
                    v_k2(p) := "11";
                else
                    v_k2(p) := unsigned(v_k(p)(1 downto 0));
                end if;
            end loop;
            -- a green tip's rim: the first 16 units from place 24 on
            v_p := x_p(1);
            v_r := '0';
            case x_dc is
                when "00"   => if v_p(6 downto 4) = "110" then v_r := '1'; end if;
                when "01"   => if v_p(7 downto 4) = "1100" then v_r := '1'; end if;
                when "10"   => if v_p(8 downto 4) = "11000" then v_r := '1'; end if;
                when others => if v_p(9 downto 4) = "110000" then v_r := '1'; end if;
            end case;
            if x_sep = '1' then
                v_rm(1) := v_r;
            end if;
            -- the heart: whorl number (2 k for the even kind, 2 k + 1 for the odd) >= the design's
            v_wh := ('0' & x_w) + 1;
            v_th(0) := v_wh(4 downto 1);
            v_th(1) := '0' & x_w(3 downto 1);
            for p in 0 to 1 loop
                v_ht(p) := '0';
                if v_k(p)(7) = '0' and (v_k(p)(6 downto 4) /= "000" or unsigned(v_k(p)(3 downto 0)) >= v_th(p)) then
                    v_ht(p) := '1';
                end if;
            end loop;
            -- the one on top: its own numbers; the shadow comes from the other kind
            v_o := '0';
            if v_k(1) >= v_k(0) then
                v_o := '1';
            end if;
            if v_o = '1' then
                h_tf <= v_tf(1); h_rim <= v_rm(1); h_sh <= v_sh(0); h_vein <= x_vn(1); h_heart <= v_ht(1); h_k2 <= v_k2(1);
            else
                h_tf <= v_tf(0); h_rim <= v_rm(0); h_sh <= v_sh(1); h_vein <= x_vn(0); h_heart <= v_ht(0); h_k2 <= v_k2(0);
            end if;
            h_odd  <= v_o;
            h_cov  <= x_cov;
            h_sep  <= x_sep;
            h_two  <= x_two;
            h_code <= x_code;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Shade and colour. t32: the shade runs from the petal's edge (31) to where the next whorl covers it, inner whorls start deeper; the
    -- ramp: one of six for petals (every other whorl the next one where the design has two colours), the heart's, the leaves' for a
    -- green tip; green flowers take the leaves' ramp of another palette set. Bayer between the palette's eight shades.
    -- t33 palette; the light of the place.
    ---------------------------------------------------------------------------
    p_ipa : process(i_sh5, i_set, i_ramp, s_x, b_y)
        variable v_b  : unsigned(1 downto 0);
        variable v_a6 : unsigned(5 downto 0);
        variable v_i  : unsigned(2 downto 0);
    begin
        v_b  := (s_x(0) xor b_y) & b_y;
        v_a6 := ('0' & i_sh5) + v_b;
        if v_a6(5) = '1' then
            v_i := "111";
        else
            v_i := v_a6(4 downto 2);
        end if;
        i_pa <= i_set & i_ramp & v_i;
    end process;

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
        variable v_rp, v_set, v_shd : unsigned(2 downto 0);
        variable v_lc  : std_logic_vector(1 downto 0);
        variable v_gr  : std_logic;
    begin
        if rising_edge(clk) then
            -- t32
            v_gr := h_code(2) and h_code(1);
            if v_gr = '1' then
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

            v_rp := unsigned(h_code);
            if v_gr = '1' then
                v_rp := "111";
            elsif h_heart = '1' then
                v_rp := "110";
            elsif h_two = '1' and h_odd = '1' then
                if h_code = "101" then
                    v_rp := "000";
                else
                    v_rp := unsigned(h_code) + 1;
                end if;
            end if;
            v_set := s_pl;
            if v_gr = '1' then
                v_set := s_pl + unsigned(std_logic_vector'(h_code(0) & h_two & '1'));
            end if;

            v_lc := "00";
            if h_rim = '1' then
                v_lc := "01";
            elsif h_vein = '1' and h_tf(4 downto 3) /= "00" and h_heart = '0' then
                v_lc := "10";
            end if;
            v_shd := h_sh;

            if h_sep = '1' then                                           -- a green tip: light at its point, a rim, a vein
                v_s5  := (not h_tf(2 downto 0)) & "11";
                v_rp  := "111";
                v_set := s_pl;
                v_lc  := "00";
                if h_rim = '1' then
                    v_lc := "01";
                elsif h_vein = '1' then
                    v_lc := "10";
                end if;
            end if;
            if h_cov = '0' then                                           -- no flower: a stem (two shades), the ground
                v_rp  := "111";
                v_set := s_pl;
                v_lc  := "11";
                case k_q(31) is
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
            -- t33
            i_gl <= f_gl(i_lc & std_logic_vector(i_shd));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Light on the garden, t30 .. t33, down to a sixth with K6 at 100 %. Video: the camera's light at the pixel, full from a little
    -- over half the range up, at black a sixth. Osc: the built-in light of the flower the pixel shows, so a flower is in the light or
    -- in the shade as a whole and the shade's edge is made of flowers; ground and stems are lit.
    -- The flowers' outlines are never touched by it. t34: the place's light x this light; t35: x colour; t36: Invert.
    ---------------------------------------------------------------------------
    p_lit : process(clk)
        variable v_g : unsigned(12 downto 0);
        variable v_y : unsigned(9 downto 0);
        variable v_u, v_v : signed(9 downto 0);
        type t_dk is array (0 to 15) of natural;                         -- darkness of the sixteen steps of built-in light: even ratios,
        constant C_DK : t_dk := (63, 61, 59, 57, 55, 53, 50, 46, 43, 39, 34, 29, 23, 16, 9, 0);   -- 13 % a step, a sixth at the darkest
    begin
        if rising_edge(clk) then
            g_y  <= unsigned(s_lvq(12 downto 3));                         -- t30
            if s_sw(4) = '0' then                                         -- t31
                g_dk <= f_dark(g_y);
            elsif x_cov = '1' then
                g_dk <= to_unsigned(C_DK(to_integer(x_lt)), 6);
            else
                g_dk <= (others => '0');
            end if;
            g_pk <= f_mulu(g_dk, s_kg);                                   -- t32
            g_g  <= to_unsigned(64, 7) - resize(g_pk(11 downto 6), 7);    -- t33

            -- t34
            i_y  <= unsigned(s_plq(15 downto 10));
            i_u  <= signed(s_plq(9 downto 5));
            i_v  <= signed(s_plq(4 downto 0));
            v_g  := f_mulu(g_g, i_gl);
            i_gg <= v_g(11 downto 6);
            -- t35
            i_py <= f_mulu(i_y, i_gg);
            i_pu <= f_mul(i_u, i_gg);
            i_pv <= f_mul(i_v, i_gg);
            -- t36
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
    w_wt  <= c_ow and c_ir(8) and c_ir(1);
    w_la  <= c_ow and c_ir(6) and c_ir(0);
    w_lb  <= c_ow and c_ir(5) and c_ir(3);
    w_dx  <= c_ow and c_ir(8) and c_ir(0);
    w_lrs <= c_ow and c_ir(7) and c_ir(4);
    w_lr0 <= c_ow and c_ir(7) and c_ir(3);
    w_tz  <= c_ow and c_ir(7) and c_ir(2);
    w_ts  <= c_ow and c_ir(7) and c_ir(1);
    w_tt  <= c_ow and c_ir(7) and c_ir(0);
    w_gd  <= c_ow and c_ir(6) and c_ir(4);
    w_sp  <= c_ow and c_ir(6) and c_ir(3);
    w_dn  <= c_ow and c_ir(6) and c_ir(2);
    w_ee  <= c_ow and c_ir(6) and c_ir(1);
    w_pl  <= c_ow and c_ir(5) and c_ir(4);
    w_kg  <= c_ow and c_ir(5) and c_ir(2);
    w_lrz <= c_ow and c_ir(5) and c_ir(0);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x   = '1' then c_xr  <= std_logic_vector(c_a(4 downto 0)); end if;
            if w_wt  = '1' then s_wt  <= unsigned(c_a(8 downto 0)); end if;
            if w_la  = '1' then s_la  <= signed(c_a(7 downto 0)); end if;
            if w_lb  = '1' then s_lb  <= signed(c_a(7 downto 0)); end if;
            if w_dx  = '1' then q_dx  <= c_a; end if;
            if w_dy  = '1' then q_dy  <= c_a; end if;
            if w_lr0 = '1' then s_lr0 <= unsigned(c_a(12 downto 0)); end if;
            if w_lrs = '1' then s_lrs <= unsigned(c_a(12 downto 0)); end if;
            if w_lrz = '1' then s_lrz <= unsigned(c_a(12 downto 0)); end if;
            if w_tz  = '1' then s_tz  <= unsigned(c_a(13 downto 0)); end if;
            if w_ts  = '1' then s_ts  <= unsigned(c_a(8 downto 0)); end if;
            if w_tt  = '1' then s_tt  <= unsigned(c_a(13 downto 0)); end if;
            if w_gd  = '1' then s_gd  <= unsigned(c_a(2 downto 0)); end if;
            if w_sp  = '1' then s_sp  <= unsigned(c_a(12 downto 0)); end if;
            if w_dn  = '1' then s_dn  <= unsigned(c_a(6 downto 0)); end if;
            if w_ee  = '1' then s_e   <= unsigned(c_a(3 downto 0)); end if;
            if w_pl  = '1' then s_pl  <= unsigned(c_a(2 downto 0)); end if;
            if w_kg  = '1' then s_kg  <= unsigned(c_a(5 downto 0)); end if;
            -- the grids' numbers
            for L in 0 to 6 loop
                s_al(L) <= s_e + L;
            end loop;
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
