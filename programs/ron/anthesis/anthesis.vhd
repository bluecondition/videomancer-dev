-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Anthesis
-- Author:              czartroniks
--
-- Millefleur's endless garden, played: every knob is a state of the flowers, none is a speed. Flowers of seven sizes lie on seven grids,
-- each grid half as wide as the one before; every flower is cut out along its own petals, and the view dives into the garden without
-- end. The flowers are of four tribes (two size classes x the grid's number odd or even), each with a size of its own:
--   Growth (P12)    the tribes grow one after the other, from buds to their full size
--   Rotation (K1)   every flower's own turn, a whole turn either way; its odd whorls slide against the even ones and every petal leans
--   Petal (K2)      the petals' outline, morphed along a row of eight key outlines (round, heart, point, spike, ray, thread; folded in two)
--   Flower (K3)     the kinds of flower: tribe after tribe shrinks to nothing and comes back as four other kinds
--   Palette (K4)    from a garden's colours to clashing rainbows: the hue runs along every petal, more colour, more contrast
--   Colour (K5)     the whole palette turned round the colour wheel
--   Camera (K6)     Video: the camera lights the garden. Osc: the smaller a flower's grid, the darker it is (depth)
-- Nothing but numbers is stored. Three things a flower is made of are tables in block RAM that the once-a-field processor writes anew
-- in every field, from the knobs: the petals' outlines (64 points across a whole petal, even and odd whorls, for flowers of few and of
-- many petals), the kinds of flower (4 a tribe) and the colours (8 ramps x 8 shades). Each table is there twice: the processor writes
-- the bank that is not shown, and at the next field's start the banks change places.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch, source, field start s_fld, counters
--   p_view    xa, ya = the place in the garden (31 bits: 8 of the largest grid's cell, 23 below) of the pixel at t5. One adder an axis: a step
--             a pixel; between lines and at the field's start it adds lists of words from the processor's memory
--   p_sq      the square of the place inside the cell, for all seven grids at once: nested squares of the low 4, 5 .. 11 bits; against
--             the square of the tribe's radius (s_ttr; sprouts s_ts*, the largest grid s_tz*)
--   p_hash    seven hashes of seven cells: is there a flower, of which class; the hash is kept in full
--   p_win     the largest flowers whose discs hold the pixel: the first (0), and for the second pipeline (1) the one behind it or, on
--             every other pixel where three overlap, the third
--   g_fr      one flower, built twice (c = 0, 1): the place seen from its middle, log radius and angle (two logarithms from a table, their
--             difference -> angle and radius from tables), its tribe's log radius (s_lrr) and kind (r_st), the lattice of petals (angle x
--             petals a whorl -> the outline's depth from the written tables r_pfe, r_pfo), and whether the flower covers the pixel at all
--   p_sel     the first flower where it covers the pixel, else the second, else the third (one of the two from the pixel to the left);
--             which whorl is on top there, the heart
--   p_shd     shade and ramp; the rim, the shadow of the whorl above; Bayer between the palette's eight shades (r_pl, written)
--   p_lit     the camera's light at the pixel, or the built-in light of the flower's grid (s_dl*), by K6; colour x light; Invert
--   p_cpu     a tiny processor for everything that happens once a field: the view, the tribes' sizes, and the three tables. Its program
--             is in this file, in the lines that start with "--|"; the tables r_pm (program) and r_pd (numbers) below them are made
--             from those lines (.anthesis_work/tools/cpu_an.py). It also has a table of its own to read, r_ky: the key outlines, 32
--             kinds of flower, the rows of keys
--   p_out     luma x 11/16 of the range, [1 2 1] on Y, U and V, blanking gate, U / V swapped for the hardware
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.
--   t5  xa, ya, s5_y         t6 .. t10 squares, tests; t9, t10 hashes          t11 s_hit, h_c        t12 the flowers (r_*)
--   t13 the place in the cell, the hash's fourth round       t14 its size an axis      t15 .. t18 logarithms      t19 their difference
--   t20 .. t22 angle and radius from the tables              t23 u_th1 the angle with the flower's turn; the depth -> t27
--   t24 .. t28 petals        t29 e_p the place in the lattice, both kinds              t30 the flower chosen (x_*)
--   t31 the whorl on top, the heart        t32 shade        t33 palette        t34 colour
--   C_E = t36  s_ey, s_eu, s_ev        C_E + 4 = data_out
-- The tables between "-- [[[" and "-- ]]]" and the processor's program are put in by .anthesis_work/build.py (the program's text is
-- .anthesis_work/prog.s; the block RAMs' first contents are what the program writes at the Init settings).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture anthesis of program_top is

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

    -- the light of a place on a petal, 63 = full: plain, rim (c = 0, 1) x the shadow of the whorl above (8 steps);
    -- c = 3: no flower: the ground, in the colour the processor gives it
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
        r(24) := to_unsigned(63, 6);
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
    constant C_PFE : t_r16 := (
        -- [[[ pfe
        x"FF80", x"FF80", x"FFFD", x"FCEF", x"EBE3", x"CF62", x"B267", x"99EB", x"85EE", x"7470", x"64F2", x"5774", x"4BF5", x"4176", x"37F7", x"2F78",
        x"27F9", x"217A", x"1B7A", x"167B", x"11FC", x"0E7D", x"0C7E", x"0AFF", x"0A00", x"0A81", x"0C02", x"0E82", x"1182", x"1482", x"1701", x"1880",
        x"19FF", x"18FE", x"177D", x"14FD", x"11FD", x"0EFD", x"0C7E", x"0AFF", x"0A00", x"0A81", x"0C02", x"0E03", x"1184", x"1605", x"1B05", x"2106",
        x"2787", x"2F08", x"3789", x"410A", x"4B8B", x"570D", x"648F", x"7411", x"8594", x"9998", x"B21D", x"CF1C", x"EB90", x"FC82", x"FF80", x"FF80",
        x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FFFD", x"FCF2", x"EF73", x"E2F4", x"D775",
        x"CCF5", x"C2F6", x"B977", x"B075", x"A56E", x"93EF", x"8370", x"7370", x"63F1", x"5572", x"4772", x"39F3", x"2D73", x"20F4", x"1574", x"0A75",
        x"000A", x"0A0B", x"150B", x"208C", x"2D0C", x"398D", x"470D", x"550E", x"638F", x"730F", x"8310", x"9391", x"A50B", x"B008", x"B909", x"C28A",
        x"CC8A", x"D70B", x"E28C", x"EF0D", x"FC82", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80",
        x"FF80", x"FF80", x"FFFD", x"FCEF", x"EBE3", x"CF62", x"B267", x"99EB", x"85EE", x"7470", x"64F2", x"5774", x"4BF5", x"4176", x"37F7", x"2F78",
        x"27F9", x"217A", x"1B7A", x"167B", x"11FC", x"0E7D", x"0C7E", x"0AFF", x"0A00", x"0A81", x"0C02", x"0E82", x"1182", x"1482", x"1701", x"1880",
        x"19FF", x"18FE", x"177D", x"14FD", x"11FD", x"0EFD", x"0C7E", x"0AFF", x"0A00", x"0A81", x"0C02", x"0E03", x"1184", x"1605", x"1B05", x"2106",
        x"2787", x"2F08", x"3789", x"410A", x"4B8B", x"570D", x"648F", x"7411", x"8594", x"9998", x"B21D", x"CF1C", x"EB90", x"FC82", x"FF80", x"FF80",
        x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FFFD", x"FCF2", x"EF73", x"E2F4", x"D775",
        x"CCF5", x"C2F6", x"B977", x"B075", x"A56E", x"93EF", x"8370", x"7370", x"63F1", x"5572", x"4772", x"39F3", x"2D73", x"20F4", x"1574", x"0A75",
        x"000A", x"0A0B", x"150B", x"208C", x"2D0C", x"398D", x"470D", x"550E", x"638F", x"730F", x"8310", x"9391", x"A50B", x"B008", x"B909", x"C28A",
        x"CC8A", x"D70B", x"E28C", x"EF0D", x"FC82", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80"
        -- ]]] pfe
    );
    constant C_PFO : t_r16 := (
        -- [[[ pfo
        x"0003", x"0384", x"0885", x"0D85", x"1386", x"1986", x"2007", x"2707", x"2E88", x"3688", x"3F09", x"4889", x"520A", x"5C8B", x"678B", x"738C",
        x"808D", x"8E0E", x"9D10", x"AD11", x"BF07", x"C605", x"CB86", x"D186", x"D888", x"E089", x"EA0B", x"F589", x"FF80", x"FF80", x"FF80", x"FF80",
        x"FF80", x"FF80", x"FF80", x"FF80", x"FFF6", x"F5F4", x"EA76", x"E0F7", x"D8F9", x"D1F9", x"CBFA", x"C678", x"BF6E", x"AD6F", x"9D71", x"8E72",
        x"80F3", x"73F4", x"67F4", x"5CF5", x"5276", x"48F6", x"3F77", x"36F7", x"2EF8", x"2778", x"2079", x"19F9", x"13FA", x"0DFA", x"08FB", x"03FC",
        x"000C", x"0C8D", x"1A0E", x"288E", x"370F", x"468F", x"5690", x"6711", x"7892", x"8A92", x"9D93", x"B114", x"C609", x"CF85", x"D505", x"DA86",
        x"E086", x"E706", x"EE07", x"F588", x"FD81", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80",
        x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FFFE", x"FDF7", x"F5F8", x"EE79", x"E779",
        x"E0F9", x"DAFA", x"D57A", x"CFF6", x"C66B", x"B16C", x"9DED", x"8AED", x"78EE", x"676F", x"56F0", x"46F0", x"3771", x"28F1", x"1A72", x"0CF3",
        x"0003", x"0384", x"0885", x"0D85", x"1386", x"1986", x"2007", x"2707", x"2E88", x"3688", x"3F09", x"4889", x"520A", x"5C8B", x"678B", x"738C",
        x"808D", x"8E0E", x"9D10", x"AD11", x"BF07", x"C605", x"CB86", x"D186", x"D888", x"E089", x"EA0B", x"F589", x"FF80", x"FF80", x"FF80", x"FF80",
        x"FF80", x"FF80", x"FF80", x"FF80", x"FFF6", x"F5F4", x"EA76", x"E0F7", x"D8F9", x"D1F9", x"CBFA", x"C678", x"BF6E", x"AD6F", x"9D71", x"8E72",
        x"80F3", x"73F4", x"67F4", x"5CF5", x"5276", x"48F6", x"3F77", x"36F7", x"2EF8", x"2778", x"2079", x"19F9", x"13FA", x"0DFA", x"08FB", x"03FC",
        x"000C", x"0C8D", x"1A0E", x"288E", x"370F", x"468F", x"5690", x"6711", x"7892", x"8A92", x"9D93", x"B114", x"C609", x"CF85", x"D505", x"DA86",
        x"E086", x"E706", x"EE07", x"F588", x"FD81", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80",
        x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FF80", x"FFFE", x"FDF7", x"F5F8", x"EE79", x"E779",
        x"E0F9", x"DAFA", x"D57A", x"CFF6", x"C66B", x"B16C", x"9DED", x"8AED", x"78EE", x"676F", x"56F0", x"46F0", x"3771", x"28F1", x"1A72", x"0CF3"
        -- ]]] pfo
    );
    constant C_ST : t_r16 := (
        -- [[[ st
        x"2888", x"4058", x"69C5", x"308C", x"3090", x"8138", x"2089", x"5188", x"2864", x"C138", x"185D", x"4090", x"205C", x"698C", x"388D", x"A138",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"2888", x"4058", x"69C5", x"308C", x"3090", x"8138", x"2089", x"5188", x"2864", x"C138", x"185D", x"4090", x"205C", x"698C", x"388D", x"A138",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"
        -- ]]] st
    );
    constant C_PL : t_r16 := (
        -- [[[ pl
        x"24C5", x"3D09", x"552B", x"6D0C", x"88EB", x"A0AA", x"BC68", x"D448", x"2767", x"3F2A", x"572C", x"6F4D", x"8B8C", x"A3CA", x"BFE8", x"D408",
        x"2746", x"3EE8", x"56A9", x"6E88", x"8AA7", x"A2C4", x"BF03", x"D702", x"273D", x"3EBD", x"569E", x"6E7F", x"8A81", x"A2C2", x"BF22", x"D723",
        x"24FD", x"3D5D", x"559E", x"6DA0", x"8981", x"A142", x"BCE2", x"D4E3", x"2445", x"3C68", x"54A8", x"6CC8", x"88C7", x"A0A6", x"BC84", x"D4A4",
        x"2746", x"3EE8", x"56A8", x"6E87", x"8A85", x"A2C4", x"BF02", x"D701", x"081E", x"0C1D", x"13FC", x"17FC", x"1BDC", x"1FDD", x"23FE", x"27DE",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"24C5", x"3D09", x"552B", x"6D0C", x"88EB", x"A0AA", x"BC68", x"D448", x"2767", x"3F2A", x"572C", x"6F4D", x"8B8C", x"A3CA", x"BFE8", x"D408",
        x"2746", x"3EE8", x"56A9", x"6E88", x"8AA7", x"A2C4", x"BF03", x"D702", x"273D", x"3EBD", x"569E", x"6E7F", x"8A81", x"A2C2", x"BF22", x"D723",
        x"24FD", x"3D5D", x"559E", x"6DA0", x"8981", x"A142", x"BCE2", x"D4E3", x"2445", x"3C68", x"54A8", x"6CC8", x"88C7", x"A0A6", x"BC84", x"D4A4",
        x"2746", x"3EE8", x"56A8", x"6E87", x"8A85", x"A2C4", x"BF02", x"D701", x"081E", x"0C1D", x"13FC", x"17FC", x"1BDC", x"1FDD", x"23FE", x"27DE",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"
        -- ]]] pl
    );

    constant C_KY : t_r16 := (
        -- [[[ ky
        x"0000", x"0017", x"005D", x"00D1", x"0174", x"0248", x"034E", x"0487", x"05F6", x"079C", x"097D", x"0B9C", x"0DFE", x"10A7", x"139E", x"16E9",
        x"1A90", x"1E9E", x"231F", x"2823", x"2DBC", x"3402", x"3B15", x"431E", x"4C54", x"5706", x"63A7", x"72E8", x"7FC0", x"7FC0", x"7FC0", x"7FC0",
        x"21FA", x"20FB", x"1E2B", x"19FB", x"1500", x"0FD4", x"0AFD", x"06DA", x"03A6", x"0175", x"0045", x"0000", x"0089", x"01C4", x"0396", x"05EB",
        x"08B9", x"0BF9", x"0FAF", x"13E2", x"189F", x"1DFB", x"2410", x"2B03", x"3306", x"3C5F", x"4776", x"54EB", x"65CC", x"7C0F", x"7FC0", x"7FC0",
        x"0000", x"0318", x"06B8", x"0AA5", x"0ED4", x"1341", x"17EB", x"1CD4", x"21FE", x"276D", x"2D26", x"332E", x"398B", x"4044", x"4765", x"4EF6",
        x"5706", x"5FA3", x"68E1", x"72D7", x"7DA2", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0",
        x"0000", x"0871", x"1126", x"1A26", x"2375", x"2D18", x"3716", x"4176", x"4C3F", x"577A", x"6332", x"6F71", x"7C44", x"7FC0", x"7FC0", x"7FC0",
        x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0",
        x"0000", x"0000", x"0002", x"000C", x"0026", x"005D", x"00C1", x"0167", x"026B", x"03ED", x"0619", x"092C", x"0D7D", x"1393", x"1C55", x"298C",
        x"3FA6", x"7138", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0",
        x"0000", x"0015", x"00AC", x"024A", x"058C", x"0B40", x"14AD", x"243B", x"3FDA", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0",
        x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0", x"7FC0",
        x"2888", x"4058", x"69C5", x"308C", x"6158", x"A9C4", x"2861", x"4954", x"3090", x"8138", x"2089", x"5188", x"385C", x"1864", x"4089", x"5954",
        x"2864", x"C138", x"185D", x"4090", x"3060", x"9158", x"288D", x"7158", x"205C", x"698C", x"388D", x"A138", x"5158", x"28C4", x"8189", x"3058",
        x"0000", x"0020", x"0040", x"FFFF", x"0020", x"FF9F", x"0060", x"FFDF", x"0040", x"0000", x"0080", x"0020", x"FFBF", x"0000", x"00A0", x"FFFF",
        x"0040", x"0060", x"0080", x"0040", x"FF5F", x"00A0", x"0060", x"FF7F", x"0060", x"0040", x"00A0", x"0080", x"0060", x"0040", x"0080", x"00A0"
        -- ]]] ky
    );

    signal r_pl  : t_r16 := C_PL;                                          -- colours: two banks of 8 ramps x 8 shades, written by the processor
    signal r_ky  : t_r16 := C_KY;                                          -- the processor's table: key outlines, kinds of flower, rows of keys
    signal r_lv  : t_r16 := (others => (others => '0'));                   -- the live picture: light, avid, syncs
    signal r_c2x, r_c2y : t_r16 := (others => (others => '0'));            -- the place inside the cells, t5 -> t11
    signal r_lr  : t_r16 := (others => (others => '0'));                   -- both flowers' design and colours, t22 -> t29
    -- (the tables and rings of a flower are in g_fr)

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536 (the low 16 bits of the product: <ql);  mulq m: a = a x m / 32768 (a >= 0);
    --   shr n;  jmp, jn (a < 0), jp (a >= 0);  <name an input, >name an output;  m[x]: the index register's five bits are or-ed into the
    --   address, [b] only bit 0, [y] the same as [x] for an index of 0 or 8.  The program is in its own memory (r_pm, 1024 words), the
    --   numbers in another (r_pd, 512 words); "st >x" loads the index register (8 bits), which is also the address in the tables the
    --   processor writes and in its table of keys (r_ky, "<ky").
    --
    --| .in  k 0                 ; K1 .. K6, -, P12, 32 a count
    --| .in  ql 6                ; the low half of the last mul's product
    --| .in  cls 8               ; the timing: 0 1080p, 1 1080i, 2 720p, 3 480p, 4 480i, 5 576p, 6 576i
    --| .in  ft 9                ; sixtieths of a second in a field: 1 or 2
    --| .in  s7 10               ; below 0: Dive
    --| .in  s9 11               ; below 0: Pan
    --| .in  s8 12               ; below 0: Glide
    --| .in  ky 13               ; the table of keys, at the index register
    --| .out x 8 4               ; the index register (8 bits)
    --| .out go 8 3
    --| .out dy 8 2
    --| .out tb 8 1              ; a tribe's number, the index register says which
    --| .out dx 8 0
    --| .out pf0 7 4             ; the tables, written at the index register: outlines of the even whorls,
    --| .out pf1 7 3             ; of the odd whorls,
    --| .out st 7 2              ; kinds of flower,
    --| .out pl 7 1              ; colours
    --| .out d0 7 0
    --| .out d1 6 4
    --| .out sp 6 3
    --| .out ee 6 1
    --| .out bk 6 0
    --| .out kg 5 2
    --| .out cu 6 2              ; the low parts of a table's word: a colour's Cb,
    --| .out cv 5 4              ; its Cr; an outline's step
    --|
    --| ; ---------------------------------------------------------------- the tables written during the last field are shown from now on
    --| start:  ld   done
    --|         sub  one
    --|         jn   fl1                 ; they were not finished: the old ones once more
    --|         ld   one
    --|         sub  bk
    --|         st   bk
    --|         ld   gh
    --|         st   gs
    --|         ld   gh+1
    --|         st   gs+1
    --|         ld   gh+2
    --|         st   gs+2
    --|         ld   gh+3
    --|         st   gs+3
    --| fl1:    ld   zero
    --|         st   done
    --|         ld   bk
    --|         st   >bk
    --|         st   >x
    --|         ld   hbt[b]
    --|         st   hb                  ; where the hidden tables begin
    --|         ld   <cls                ; the timing's numbers: width, lines a field, units a pixel and a line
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
    --| ; knobs: a held one (h) follows once it is 4 or more counts away; what is used (e) glides after it, or with Glide off is it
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
    --| ho2:    ld   <s8
    --|         jp   ho3
    --|         ld   h[x]
    --|         sub  e[x]
    --|         shr  3
    --|         add  e[x]
    --|         jmp  ho4
    --| ho3:    ld   h[x]
    --| ho4:    st   e[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   hold
    --|
    --| ; the dive: zf (-32768 .. 32767 = an octave from end to end) goes on by an octave in ten seconds; over the end the grids move on by one
    --| ; (ev) and the middle's place doubles (cyf = 1)
    --|         ld   zero
    --|         st   t
    --|         ld   <s7
    --|         jp   zo1
    --|         ld   cdv
    --|         st   t
    --|         ld   <ft
    --|         sub  c2
    --|         jn   zo1
    --|         ld   t
    --|         add  t
    --|         st   t
    --| zo1:    ld   zf
    --|         add  t
    --|         st   zf
    --|         shr  1
    --|         add  c16384
    --|         shr  15
    --|         st   cyf
    --|         add  ev
    --|         st   ev
    --|         st   >ee
    --|         shr  1                   ; p0: is the grids' number odd
    --|         st   t
    --|         add  t
    --|         st   t
    --|         ld   ev
    --|         sub  t
    --|         st   p0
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
    --| ; Pan: the view turns once a minute; its sine and cosine (32767 = 1): p = 4 x (1 - |x|), then p (.774 + .225 |p|)
    --|         ld   zero
    --|         st   pn
    --|         ld   <s9
    --|         jp   tu1
    --|         ld   <ft
    --|         st   pn                  ; sixtieths that the view moves on by: 0, 1 or 2
    --| tu1:    ld   pn
    --|         sub  one
    --|         jn   tu2
    --|         ld   ang
    --|         add  ctu
    --|         st   ang
    --|         ld   pn
    --|         sub  c2
    --|         jn   tu2
    --|         ld   ang
    --|         add  ctu
    --|         st   ang
    --| tu2:    ld   ang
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
    --| si4:    mulq k225
    --|         add  k774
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
    --| ; the pan: half a pixel a sixtieth, twice, towards the picture's right
    --|         ld   z
    --|         shr  1
    --|         add  z
    --|         mulq cpn
    --|         st   t
    --|         ld   pn
    --|         sub  one
    --|         jp   pq0
    --|         ld   zero
    --|         st   t
    --| pq0:    sub  one
    --|         jn   pq1
    --|         ld   t
    --|         add  t
    --|         st   t
    --| pq1:    ld   t
    --|         mulq sn+1
    --|         st   ax+4
    --|         ld   t
    --|         mulq sn
    --|         st   ax+12
    --|
    --| ; one axis after the other. ax+2, ax+3 = the middle's place (low word signed, high word); ax+5, ax+6 = the steps as they are walked back
    --| ; from the middle to the first pixel
    --|         ld   c8
    --| axl:    st   xv
    --|         st   >x
    --|         ld   zero
    --|         sub  ax[y]
    --|         st   ax+5[y]
    --|         ld   zero
    --|         sub  ax+1[y]
    --|         st   ax+6[y]
    --|         ld   cyf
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
    --| ; the list after a line: a line down and a width back
    --|         ld   ax+1[y]
    --|         add  ax+1[y]
    --|         st   bl[y]
    --|         jn   b2
    --|         ld   zero
    --|         jmp  b3
    --| b2:     ld   mone
    --| b3:     st   bl+1[y]
    --|         ld   cw
    --|         mul  ax+5[y]
    --|         st   bl+3[y]
    --|         ld   <ql
    --|         st   bl+2[y]
    --|         ld   xv
    --|         sub  c8
    --|         jp   axl
    --|
    --| ; ---------------------------------------------------------------- the four tribes: size class (2) x the grid's number odd (1)
    --| ; Growth (P12): w = 1 - P12, gw = w (0.55 + 0.45 w); tribe t is (1 + 0.4 t) gw octaves below its full size, class b half an octave more.
    --| ; Flower (K3): four times along the knob a tribe's kinds are exchanged, one tribe after the other; for an eighth of the cycle before
    --| ; and after it the tribe is up to six octaves smaller, and gone below 5.5. be = octaves below full size, 4096 an octave.
    --|         ld   c7fff
    --|         sub  e+7
    --|         st   w
    --|         mulq c045
    --|         add  c055
    --|         st   t
    --|         ld   w
    --|         mulq t
    --|         st   gw
    --|         ld   c7fff
    --|         sub  f15
    --|         st   u                   ; 1 - f: what is left of the dive's octave
    --|         ld   f15
    --|         mulq f15
    --|         st   fq
    --|         ld   c3
    --| tr1:    st   xv
    --|         st   >x
    --|         ld   e+2
    --|         shr  1
    --|         add  tph[x]
    --|         mul  c16
    --|         st   gen[x]              ; which kinds the tribe shows
    --|         ld   <ql
    --|         shr  1
    --|         jp   tr2
    --|         sub  cmin
    --| tr2:    st   t                   ; where in the cycle, 32768 = all of it
    --|         sub  c16384
    --|         jn   tr3
    --|         ld   c7fff
    --|         sub  t
    --|         st   t
    --| tr3:    ld   c4095
    --|         sub  t
    --|         jp   tr4
    --|         ld   zero
    --| tr4:    st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         mulq t
    --|         mulq c24576
    --|         st   v                   ; the dip
    --|         ld   gw
    --|         mulq tgr[x]
    --|         add  tcb[x]
    --|         add  v
    --|         st   be
    --|         sub  c22528
    --|         jp   tr5
    --|         ld   gen[x]
    --|         sub  gs[x]
    --|         jn   tr5                 ; the tables shown hold other kinds: hidden until they are written
    --|         sub  one
    --|         jp   tr5
    --|         ld   be
    --|         st   bq[x]
    --|         shr  3
    --|         st   t
    --|         ld   c5033
    --|         sub  t
    --|         st   lq[x]               ; 512 log2 of the radius in 1/2048 cell
    --|         ld   be
    --|         add  be
    --|         st   xx
    --|         ld   zero
    --|         st   rs
    --|         jmp  exp
    --| r1:     ld   r
    --|         mulq c28531              ; the square of the radius and 5 % for the test
    --|         jmp  tr6
    --| tr5:    ld   mone
    --|         st   bq[x]
    --|         ld   zero
    --|         st   lq[x]
    --| tr6:    st   t
    --|         ld   xv
    --|         st   >x
    --|         ld   lq[x]
    --|         st   v
    --|         ld   xv
    --|         add  c8
    --|         st   >x
    --|         ld   v
    --|         st   >tb                 ; the log radius, by tribe
    --|         ld   xv
    --|         st   >x
    --|         ld   p0
    --|         sub  one
    --|         jn   tr7
    --|         ld   sx[x]
    --|         jmp  tr8
    --| tr7:    ld   xv
    --| tr8:    st   >x
    --|         ld   t
    --|         st   >tb                 ; the test's square, by class and whether the grid's place among the seven is odd
    --|         ld   xv
    --|         sub  one
    --|         jp   tr1
    --| ; the smallest grid's flowers (sprouts) grow out of nothing over the dive's octave: 4 (1 - f) octaves smaller; the largest grid's shrink
    --| ; to nothing, by (8 - be) f squared octaves (v) and a quarter faster in radius than in the test. Both are tribes of an even place.
    --|         ld   u
    --|         shr  4
    --|         st   v
    --|         ld   c12
    --|         st   >x
    --|         ld   v
    --|         st   >tb
    --|         ld   one
    --| sr1:    st   xv
    --|         add  xv
    --|         add  p0
    --|         st   >x
    --|         ld   lq[x]
    --|         st   lr
    --|         ld   bq[x]
    --|         st   be
    --|         jn   sr5
    --|         ld   u
    --|         shr  1
    --|         add  be
    --|         sub  c7fff
    --|         jn   sr2
    --|         ld   zero
    --| sr2:    add  c7fff
    --|         st   t
    --|         add  t
    --|         st   xx
    --|         ld   one
    --|         st   rs
    --|         jmp  exp
    --| r2:     ld   r
    --|         mulq c10977
    --|         add  r
    --|         shr  6
    --|         st   t
    --|         shr  1
    --|         add  t
    --|         add  c2
    --|         st   v1                  ; the sprouts' test (half as much again and 2: nothing lies behind them)
    --|         ld   c7fff
    --|         sub  be
    --|         mulq fq
    --|         st   v
    --|         add  be
    --|         st   t
    --|         add  t
    --|         st   xx
    --|         ld   c2
    --|         st   rs
    --|         jmp  exp
    --| r3:     ld   r
    --|         mulq c28531
    --|         st   v2
    --|         ld   v
    --|         shr  3
    --|         st   t
    --|         shr  2
    --|         add  t
    --|         st   t
    --|         sub  lr
    --|         add  c2
    --|         jn   sr6
    --|         ld   lr
    --|         sub  c2
    --|         st   t
    --|         jmp  sr6
    --| sr5:    ld   zero
    --|         st   v1
    --|         st   v2
    --|         st   t
    --| sr6:    ld   xv
    --|         add  c4
    --|         st   >x
    --|         ld   v1
    --|         st   >tb
    --|         ld   xv
    --|         add  c6
    --|         st   >x
    --|         ld   v2
    --|         st   >tb
    --|         ld   xv
    --|         add  c13
    --|         st   >x
    --|         ld   t
    --|         st   >tb
    --|         ld   xv
    --|         sub  one
    --|         jp   sr1
    --|
    --| ; Rotation (K1): every flower's own turn, a whole turn either way; Camera (K6)
    --|         ld   e
    --|         sub  c16384
    --|         shr  1
    --|         st   spn
    --|         st   >sp
    --|         ld   e+5
    --|         mulq ckg
    --|         st   >kg
    --| ; the built-in light: the smaller a flower's grid, the darker; 3 steps of 32 a grid, gliding with the dive. d0: grids 0 .. 2 (5 bits
    --| ; each), d1: grids 3 .. 5; the largest grid is always in full light
    --|         ld   f15
    --|         mulq c3072
    --|         add  c13824
    --|         st   t
    --|         ld   one
    --| dl1:    st   xv
    --|         ld   t
    --|         add  c3072
    --|         shr  10
    --|         st   v1
    --|         ld   t
    --|         shr  10
    --|         st   v2
    --|         ld   t
    --|         add  c6144
    --|         shr  10
    --|         mul  c32
    --|         ld   <ql
    --|         add  v1
    --|         mul  c32
    --|         ld   <ql
    --|         add  v2
    --|         st   v
    --|         ld   t
    --|         add  c9216
    --|         st   t
    --|         ld   xv
    --|         sub  one
    --|         jn   dl2
    --|         ld   v
    --|         st   >d0
    --|         ld   zero
    --|         jmp  dl1
    --| dl2:    ld   v
    --|         st   >d1
    --|         st   >go                 ; the view's numbers are all there: the field's start is added up
    --|
    --| ; ================================================================ the tables, written into the bank that is not shown
    --| ; kinds of flower: tribe t shows the four kinds of group (2 t + its generation) of eight
    --|         ld   c3
    --| de1:    st   xv
    --|         st   >x
    --|         ld   gen[x]
    --|         st   gh[x]
    --|         add  xv
    --|         add  xv
    --|         sub  c8
    --|         jp   de2
    --|         add  c8
    --| de2:    st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         add  c192
    --|         st   src
    --|         ld   xv
    --|         add  xv
    --|         st   t
    --|         add  t
    --|         add  hb
    --|         st   dst
    --|         ld   c3
    --| de3:    st   i
    --|         add  src
    --|         st   >x
    --|         ld   <ky
    --|         st   t
    --|         ld   i
    --|         add  dst
    --|         st   >x
    --|         ld   t
    --|         st   >st
    --|         ld   i
    --|         sub  one
    --|         jp   de3
    --|         ld   xv
    --|         sub  one
    --|         jp   de1
    --|
    --| ; colours: 8 ramps (6 for petals, the heart's, the ground's) x 8 shades from a petal's base to its tip. Palette (K4) = x: from a garden's
    --| ; hues to a colour wheel, the hue running along the petal (every other ramp the other way), more colour, more contrast. Colour (K5)
    --| ; turns all of it round the wheel. 65536 = once round.
    --|         ld   e+3
    --|         mulq e+3
    --|         st   t                   ; x squared
    --|         add  e+3
    --|         shr  1
    --|         st   xh                  ; about x^1.5
    --|         ld   t
    --|         mulq c5804
    --|         add  c281
    --|         st   gst                 ; the hue's step from shade to shade: (0.03 + 0.62 x^2) / 7
    --|         mulq c4915
    --|         add  gst
    --|         add  gst
    --|         add  gst
    --|         st   g45+1               ; and what the first shade is back by: 0.45 of the run
    --|         ld   zero
    --|         sub  g45+1
    --|         st   g45
    --|         ld   zero
    --|         sub  gst
    --|         st   gst+1
    --|         ld   e+4
    --|         add  e+4
    --|         st   hu
    --|         ld   e+3
    --|         mulq c5376
    --|         add  c4444
    --|         st   c1v                 ; 7168 (0.62 + 0.75 x)
    --|         ld   c6451
    --|         st   ya
    --|         ld   e+3
    --|         mulq c5484
    --|         st   t
    --|         ld   ya
    --|         sub  t
    --|         st   ya                  ; the darkest shade: 0.20 - 0.17 x, 32256 = white
    --|         ld   e+3
    --|         mulq c9999
    --|         add  c19354
    --|         st   dy                  ; and how far to the lightest: 0.60 + 0.31 x
    --|         ld   c7                  ; for every shade: where between the two (sk), how much colour (qk)
    --| ps1:    st   xv
    --|         st   >x
    --|         ld   e+3
    --|         mulq sdq[x]
    --|         add  sl9[x]
    --|         st   sk[x]
    --|         ld   e+3
    --|         shr  3
    --|         add  env[x]
    --|         st   qk[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   ps1
    --|         ld   c7
    --| pa1:    st   rw                  ; the ramp
    --|         st   >x
    --|         ld   xh
    --|         mulq dw[x]
    --|         add  nat[x]
    --|         add  hu
    --|         add  g45[b]
    --|         st   hh                  ; the first shade's hue
    --|         ld   gst[b]
    --|         st   stp
    --|         ld   e+3
    --|         mulq sd[x]
    --|         add  sa[x]
    --|         st   t
    --|         ld   c1v
    --|         mulq t
    --|         st   sgr
    --|         ld   ya
    --|         mulq yr[x]
    --|         st   yar
    --|         ld   dy
    --|         mulq yr[x]
    --|         st   dyr
    --|         ld   rw
    --|         add  rw
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         add  hb
    --|         st   dst
    --|         ld   zero
    --| pa2:    st   i                   ; the shade
    --| pa2b:   ld   hh
    --|         st   hx
    --|         add  c16384
    --|         st   hx+1
    --|         ld   one                 ; sine (0) and cosine (1) of the hue x the colour's strength -> Cr, Cb as 5 bits
    --| pa3:    st   xv
    --|         st   >x
    --|         ld   hx[b]
    --|         jn   pa4
    --|         ld   c7fff
    --|         sub  hx[b]
    --|         jmp  pa5
    --| pa4:    sub  cmin
    --| pa5:    mulq hx[b]
    --|         st   t
    --|         ld   i
    --|         st   >x
    --|         ld   sgr
    --|         mulq qk[x]
    --|         mulq t
    --|         add  c32
    --|         shr  6
    --|         add  c15
    --|         jp   pa6
    --|         ld   zero
    --| pa6:    sub  c30
    --|         jn   pa7
    --|         ld   zero
    --| pa7:    add  c15                 ; -15 .. 15
    --|         st   t
    --|         ld   xv
    --|         sub  one
    --|         jn   pa8
    --|         ld   t
    --|         st   >cu
    --|         ld   zero
    --|         jmp  pa3
    --| pa8:    ld   t
    --|         st   >cv
    --|         ld   dyr
    --|         mulq sk[x]
    --|         add  yar
    --|         add  c256
    --|         shr  9
    --|         st   t
    --|         ld   i
    --|         add  dst
    --|         st   >x
    --|         ld   t
    --|         st   >pl
    --|         ld   hh
    --|         add  stp
    --|         st   hh
    --|         ld   i
    --|         add  one
    --|         st   i
    --|         sub  c8
    --|         jn   pa2b
    --|         ld   rw
    --|         sub  one
    --|         jp   pa1
    --|
    --| ; outlines: four tables of 64 points across a whole petal (even and odd whorls of the flowers of few petals and of those of many).
    --| ; Petal (K2) runs along a row of eight key outlines for each; the Rotation slides the odd whorls against the even ones (3 petals a
    --| ; turn) and leans every petal to one side (a quarter of its width at the knob's ends).
    --|         ld   e+1
    --|         mul  c14
    --|         st   kq                  ; between which two keys of the row
    --|         ld   <ql
    --|         shr  1
    --|         jp   ou1
    --|         sub  cmin
    --| ou1:    st   fr
    --|         mulq fr
    --|         st   t
    --|         mulq fr
    --|         st   v
    --|         ld   t
    --|         add  t
    --|         add  t
    --|         sub  v
    --|         sub  v
    --|         sub  c7fff
    --|         jn   ou2
    --|         ld   zero
    --| ou2:    add  c7fff
    --|         st   fr                  ; and where between them, eased
    --|         ld   spn
    --|         add  spn
    --|         st   rln
    --|         st   rln+3
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t                   ; 8 x the turn
    --|         add  t
    --|         st   v                   ; 16 x
    --|         add  t
    --|         st   v                   ; 24 x: the slide
    --|         add  cmin
    --|         st   rsh+1
    --|         ld   cmin
    --|         sub  v
    --|         st   rsh+3
    --|         ld   zero
    --|         sub  rln
    --|         st   rln+1
    --|         st   rln+2
    --|         ld   hb
    --|         st   rds
    --|         st   rds+1
    --|         add  c64
    --|         st   rds+2
    --|         st   rds+3
    --|         ld   c3
    --| ro1:    st   rw
    --|         st   >x
    --|         ld   rsh[x]
    --|         st   sh
    --|         ld   rln[x]
    --|         st   ln
    --|         ld   rds[x]
    --|         st   dst
    --|         ld   rpt[x]
    --|         st   rp
    --|         ld   rw
    --|         add  rw
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         add  c224
    --|         add  kq
    --|         st   src
    --|         st   >x
    --|         ld   <ky
    --|         st   kk
    --|         ld   src
    --|         add  one
    --|         st   >x
    --|         ld   <ky
    --|         st   kk+1
    --| ; the row's outline here: 32 points across half a petal (m0) and the steps between them (dm). A key below 0 is one folded: two
    --| ; petals where one was
    --|         ld   c32704
    --|         st   pv
    --|         ld   c31
    --| mt1:    st   jj
    --|         ld   one
    --| mt2:    st   i
    --|         st   >x
    --|         ld   kk[b]
    --|         jn   mt3
    --|         add  jj
    --|         jmp  mt6
    --| mt3:    ld   jj
    --|         add  jj
    --|         sub  c32
    --|         jp   mt4
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --| mt4:    sub  c32
    --|         jn   mt5
    --|         ld   mone
    --| mt5:    add  c32
    --|         sub  kk[b]
    --|         sub  one
    --| mt6:    st   >x
    --|         ld   <ky
    --|         st   t
    --|         ld   i
    --|         st   >x
    --|         ld   t
    --|         st   ab[b]
    --|         ld   i
    --|         sub  one
    --|         jp   mt2
    --|         ld   ab+1
    --|         sub  ab
    --|         st   t
    --|         ld   fr
    --|         mulq t
    --|         add  ab
    --|         st   t
    --|         ld   jj
    --|         st   >x
    --|         ld   t
    --|         st   m0[x]
    --|         ld   pv
    --|         sub  t
    --|         st   dm[x]
    --|         ld   t
    --|         st   pv
    --|         ld   jj
    --|         sub  one
    --|         jp   mt1
    --| ; the table's points, from the last to the first: vv = the point's place in the petal (0 its middle, 32768 between two petals)
    --|         ld   cmin
    --|         sub  sh
    --|         st   vv
    --|         ld   c64
    --| pt1:    st   i
    --|         ld   vv
    --|         jp   pt2
    --|         ld   zero
    --|         sub  vv
    --| pt2:    sub  c7fff
    --|         jn   pt3
    --|         ld   zero
    --| pt3:    add  c7fff
    --|         st   t
    --|         mulq t
    --|         st   t
    --|         ld   c7fff
    --|         sub  t
    --|         mulq ln
    --|         st   t
    --|         ld   vv
    --|         sub  t
    --|         jp   pt4
    --|         ld   t
    --|         sub  vv
    --| pt4:    sub  c7fff
    --|         jn   pt5
    --|         ld   zero
    --| pt5:    add  c7fff
    --|         mul  c64
    --|         st   >x
    --|         ld   <ql
    --|         shr  1
    --|         jp   pt6
    --|         sub  cmin
    --| pt6:    mulq dm[x]
    --|         add  m0[x]
    --|         st   d                   ; the depth below the tip, 64 x
    --|         ld   dn
    --|         sub  d
    --|         shr  7
    --|         add  c64
    --|         jp   pt7
    --|         ld   zero
    --| pt7:    sub  c127
    --|         jn   pt8
    --|         ld   zero
    --| pt8:    add  c63
    --|         st   >cv                 ; half the step to the next point, -64 .. 63
    --|         ld   i
    --|         sub  c64
    --|         jp   pt11                ; the point after the last: only for the step
    --|         ld   i
    --|         add  dst
    --|         st   >x
    --|         ld   rp
    --|         jn   pt10
    --|         ld   d
    --|         st   >pf0
    --|         jmp  pt11
    --| pt10:   ld   d
    --|         st   >pf1
    --| pt11:   ld   d
    --|         st   dn
    --|         ld   vv
    --|         sub  c1024
    --|         st   vv
    --|         ld   i
    --|         sub  one
    --|         jp   pt1
    --|         ld   rw
    --|         sub  one
    --|         jp   ro1
    --|         ld   one
    --|         st   done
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
    --|
    --| .data
    --| one:    1
    --| mone:   -1
    --| cmin:   -32768
    --| c7fff:  32767
    --| zero:   0
    --| c2:     2
    --| c3:     3
    --| c4:     4
    --| c6:     6
    --| c7:     7
    --| c8:     8
    --| c12:    12
    --| c13:    13
    --| c14:    14
    --| c15:    15
    --| c16:    16
    --| c30:    30
    --| c31:    31
    --| c32:    32
    --| c63:    63
    --| c64:    64
    --| c127:   127
    --| c128:   128
    --| c192:   192
    --| c224:   224
    --| c256:   256
    --| c281:   281
    --| c1024:  1024
    --| c3072:  3072
    --| c4095:  4095
    --| c4444:  4444
    --| c4915:  4915
    --| c5033:  5033
    --| c5376:  5376
    --| c5484:  5484
    --| c5804:  5804
    --| c6068:  6068
    --| c6144:  6144
    --| c6451:  6451
    --| c9216:  9216
    --| c9999:  9999
    --| c10977: 10977
    --| c13824: 13824
    --| c16384: 16384
    --| c19354: 19354
    --| c22528: 22528
    --| c24576: 24576
    --| c28531: 28531
    --| c32704: 32704
    --| c045:   14746
    --| c055:   18022
    --| k225:   7373
    --| k774:   25362
    --| ca:     22007
    --| cb:     5623
    --| cdv:    110
    --| ctu:    19
    --| cpn:    11458
    --| ckg:    56
    --| done:   0
    --| bk:     0
    --| hb:     128
    --| p0:     0
    --| pn:     0
    --| xv:     0
    --| i:      0
    --| jj:     0
    --| rw:     0
    --| rp:     0
    --| t:      0
    --| u:      0
    --| v:      0
    --| v1:     0
    --| v2:     0
    --| w:      0
    --| gw:     0
    --| be:     0
    --| lr:     0
    --| fq:     0
    --| cw:     1920
    --| cwh:    960
    --| ch:     1080
    --| hq:     16384
    --| vq:     7282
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
    --| src:    0
    --| dst:    0
    --| xh:     0
    --| hu:     0
    --| c1v:    0
    --| ya:     0
    --| dy:     0
    --| hh:     0
    --| stp:    0
    --| sgr:    0
    --| yar:    0
    --| dyr:    0
    --| kq:     0
    --| fr:     0
    --| sh:     0
    --| ln:     0
    --| pv:     0
    --| vv:     0
    --| d:      0
    --| dn:     0
    --| .align 2
    --| hbt:    128, 0
    --| an:     0, 0
    --| sn:     0, 0
    --| gst:    0, 0
    --| g45:    0, 0
    --| hx:     0, 0
    --| kk:     0, 0
    --| ab:     0, 0
    --| .align 4
    --| gs:     0, 0, 0, 0
    --| gh:     0, 0, 0, 0
    --| gen:    0, 0, 0, 0
    --| bq:     0, 0, 0, 0
    --| lq:     0, 0, 0, 0
    --| tph:    512, 1536, 2560, 3584
    --| tgr:    4096, 5734, 7373, 9011
    --| tcb:    0, 0, 2048, 2048
    --| sx:     1, 0, 3, 2
    --| rsh:    0, 0, 0, 0
    --| rln:    0, 0, 0, 0
    --| rds:    0, 0, 0, 0
    --| rpt:    0, -1, 0, -1
    --| .align 8
    --| tw:     1920, 1920, 1280, 720, 720, 720, 720, 1920
    --| th:     1080, 540, 720, 480, 240, 576, 288, 1080
    --| thq:    16384, 16384, 24576, 32767, 32767, 32767, 32767, 16384
    --| tvq:    7282, 14564, 10923, 16384, 32767, 13653, 27307, 7282
    --| h:      16384, 1952, 0, 11456, 0, 32736, 0, 27840
    --| e:      16384, 1952, 0, 11456, 0, 32736, 0, 27840
    --| sk:     0, 0, 0, 0, 0, 0, 0, 0
    --| qk:     0, 0, 0, 0, 0, 0, 0, 0
    --| ; [[ pal
    --| nat:    10486, 19661, 25231, 30147, 3277, 13763, 28180, -23593
    --| dw:     0, 1748, 7100, 13107, -14636, -14199, -1311, 17695
    --| sa:     32767, 32767, 32767, 31129, 29490, 18022, 32767, 9175
    --| sd:     0, 0, 0, 1638, 3277, 14745, 0, 2294
    --| yr:     32767, 32767, 32767, 32767, 32767, 32767, 32767, 5734
    --| sl9:    0, 5687, 10611, 15285, 19802, 24206, 28522, 32767
    --| sdq:    0, -3537, -4939, -5279, -4833, -3748, -2116, 0
    --| env:    9011, 13751, 15865, 16352, 15217, 12406, 9011, 9011
    --| ; ]] pal
    --| .align 16
    --| pw:     8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
    --| ax:     0, 0, 10103, 40, 0, 0, 0, 0, 0, 0, -12893, 99, 0, 0, 0, 0
    --| .align 32
    --| m0:     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    --| dm:     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    --| .org 480
    --| ; two lists the view reads: at the field's start, after a line; x at 0, y at 8
    --| fl:     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    --| bl:     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    signal r_pm : t_pm := (                                                -- the program
        -- <<< made from the lines above
        x"003B",  -- 000 start  ld   done
        x"3000",  -- 001        sub  one
        x"D00E",  -- 002        jn   fl1                 ; they were not finished: the old ones once more
        x"0000",  -- 003        ld   one
        x"303C",  -- 004        sub  bk
        x"803C",  -- 005        st   bk
        x"008C",  -- 006        ld   gh
        x"8088",  -- 007        st   gs
        x"008D",  -- 008        ld   gh+1
        x"8089",  -- 009        st   gs+1
        x"008E",  -- 010        ld   gh+2
        x"808A",  -- 011        st   gs+2
        x"008F",  -- 012        ld   gh+3
        x"808B",  -- 013        st   gs+3
        x"0004",  -- 014 fl1    ld   zero
        x"803B",  -- 015        st   done
        x"003C",  -- 016        ld   bk
        x"8241",  -- 017        st   >bk
        x"8310",  -- 018        st   >x
        x"0476",  -- 019        ld   hbt[b]
        x"803D",  -- 020        st   hb                  ; where the hidden tables begin
        x"0208",  -- 021        ld   <cls                ; the timing's numbers: width, lines a field, units a pixel and a line
        x"8310",  -- 022        st   >x
        x"0CC0",  -- 023        ld   tw[x]
        x"804F",  -- 024        st   cw
        x"5002",  -- 025        shr  1
        x"8050",  -- 026        st   cwh
        x"0CC8",  -- 027        ld   th[x]
        x"8051",  -- 028        st   ch
        x"0CD0",  -- 029        ld   thq[x]
        x"8052",  -- 030        st   hq
        x"0CD8",  -- 031        ld   tvq[x]
        x"8053",  -- 032        st   vq
        x"0009",  -- 033        ld   c7
        x"8040",  -- 034 hold   st   xv
        x"8310",  -- 035        st   >x
        x"0E00",  -- 036        ld   <k[x]
        x"3CE0",  -- 037        sub  h[x]
        x"3016",  -- 038        sub  c128
        x"E02A",  -- 039        jp   ho1
        x"1019",  -- 040        add  c256
        x"E02C",  -- 041        jp   ho2
        x"0E00",  -- 042 ho1    ld   <k[x]
        x"8CE0",  -- 043        st   h[x]
        x"020C",  -- 044 ho2    ld   <s8
        x"E033",  -- 045        jp   ho3
        x"0CE0",  -- 046        ld   h[x]
        x"3CE8",  -- 047        sub  e[x]
        x"5006",  -- 048        shr  3
        x"1CE8",  -- 049        add  e[x]
        x"C034",  -- 050        jmp  ho4
        x"0CE0",  -- 051 ho3    ld   h[x]
        x"8CE8",  -- 052 ho4    st   e[x]
        x"0040",  -- 053        ld   xv
        x"3000",  -- 054        sub  one
        x"E022",  -- 055        jp   hold
        x"0004",  -- 056        ld   zero
        x"8045",  -- 057        st   t
        x"020A",  -- 058        ld   <s7
        x"E044",  -- 059        jp   zo1
        x"0037",  -- 060        ld   cdv
        x"8045",  -- 061        st   t
        x"0209",  -- 062        ld   <ft
        x"3005",  -- 063        sub  c2
        x"D044",  -- 064        jn   zo1
        x"0045",  -- 065        ld   t
        x"1045",  -- 066        add  t
        x"8045",  -- 067        st   t
        x"0054",  -- 068 zo1    ld   zf
        x"1045",  -- 069        add  t
        x"8054",  -- 070        st   zf
        x"5002",  -- 071        shr  1
        x"102B",  -- 072        add  c16384
        x"501E",  -- 073        shr  15
        x"8055",  -- 074        st   cyf
        x"1056",  -- 075        add  ev
        x"8056",  -- 076        st   ev
        x"8242",  -- 077        st   >ee
        x"5002",  -- 078        shr  1                   ; p0: is the grids' number odd
        x"8045",  -- 079        st   t
        x"1045",  -- 080        add  t
        x"8045",  -- 081        st   t
        x"0056",  -- 082        ld   ev
        x"3045",  -- 083        sub  t
        x"803E",  -- 084        st   p0
        x"0054",  -- 085        ld   zf
        x"3002",  -- 086        sub  cmin
        x"5002",  -- 087        shr  1
        x"8057",  -- 088        st   f15                 ; f, 32768 = 1
        x"5006",  -- 089        shr  3
        x"8058",  -- 090        st   xx
        x"0001",  -- 091        ld   mone
        x"8059",  -- 092        st   rs
        x"C395",  -- 093        jmp  exp
        x"005B",  -- 094 r0     ld   r
        x"8045",  -- 095        st   t
        x"6024",  -- 096        mulq c6068
        x"1045",  -- 097        add  t
        x"805C",  -- 098        st   z
        x"0004",  -- 099        ld   zero
        x"803F",  -- 100        st   pn
        x"020B",  -- 101        ld   <s9
        x"E069",  -- 102        jp   tu1
        x"0209",  -- 103        ld   <ft
        x"803F",  -- 104        st   pn                  ; sixtieths that the view moves on by: 0, 1 or 2
        x"003F",  -- 105 tu1    ld   pn
        x"3000",  -- 106        sub  one
        x"D075",  -- 107        jn   tu2
        x"005F",  -- 108        ld   ang
        x"1038",  -- 109        add  ctu
        x"805F",  -- 110        st   ang
        x"003F",  -- 111        ld   pn
        x"3005",  -- 112        sub  c2
        x"D075",  -- 113        jn   tu2
        x"005F",  -- 114        ld   ang
        x"1038",  -- 115        add  ctu
        x"805F",  -- 116        st   ang
        x"005F",  -- 117 tu2    ld   ang
        x"8078",  -- 118        st   an
        x"102B",  -- 119        add  c16384
        x"8079",  -- 120        st   an+1
        x"0000",  -- 121        ld   one
        x"8040",  -- 122 si1    st   xv
        x"8310",  -- 123        st   >x
        x"0478",  -- 124        ld   an[b]
        x"D081",  -- 125        jn   si2
        x"0003",  -- 126        ld   c7fff
        x"3478",  -- 127        sub  an[b]
        x"C082",  -- 128        jmp  si3
        x"3002",  -- 129 si2    sub  cmin
        x"6478",  -- 130 si3    mulq an[b]
        x"8045",  -- 131        st   t
        x"1045",  -- 132        add  t
        x"8045",  -- 133        st   t
        x"1045",  -- 134        add  t
        x"8045",  -- 135        st   t
        x"E08B",  -- 136        jp   si4
        x"0001",  -- 137        ld   mone
        x"3045",  -- 138        sub  t
        x"6033",  -- 139 si4    mulq k225
        x"1034",  -- 140        add  k774
        x"6045",  -- 141        mulq t
        x"847A",  -- 142        st   sn[b]
        x"0040",  -- 143        ld   xv
        x"3000",  -- 144        sub  one
        x"E07A",  -- 145        jp   si1
        x"005C",  -- 146        ld   z
        x"105C",  -- 147        add  z
        x"6052",  -- 148        mulq hq
        x"805D",  -- 149        st   zh
        x"005C",  -- 150        ld   z
        x"5004",  -- 151        shr  2
        x"105C",  -- 152        add  z
        x"105C",  -- 153        add  z
        x"6053",  -- 154        mulq vq
        x"805E",  -- 155        st   zl
        x"005D",  -- 156        ld   zh
        x"607B",  -- 157        mulq sn+1
        x"8150",  -- 158        st   ax
        x"8301",  -- 159        st   >dx
        x"005D",  -- 160        ld   zh
        x"607A",  -- 161        mulq sn
        x"8158",  -- 162        st   ax+8
        x"8304",  -- 163        st   >dy
        x"005E",  -- 164        ld   zl
        x"607A",  -- 165        mulq sn
        x"8045",  -- 166        st   t
        x"0004",  -- 167        ld   zero
        x"3045",  -- 168        sub  t
        x"8151",  -- 169        st   ax+1
        x"005E",  -- 170        ld   zl
        x"607B",  -- 171        mulq sn+1
        x"8159",  -- 172        st   ax+9
        x"005C",  -- 173        ld   z
        x"5002",  -- 174        shr  1
        x"105C",  -- 175        add  z
        x"6039",  -- 176        mulq cpn
        x"8045",  -- 177        st   t
        x"003F",  -- 178        ld   pn
        x"3000",  -- 179        sub  one
        x"E0B7",  -- 180        jp   pq0
        x"0004",  -- 181        ld   zero
        x"8045",  -- 182        st   t
        x"3000",  -- 183 pq0    sub  one
        x"D0BC",  -- 184        jn   pq1
        x"0045",  -- 185        ld   t
        x"1045",  -- 186        add  t
        x"8045",  -- 187        st   t
        x"0045",  -- 188 pq1    ld   t
        x"607B",  -- 189        mulq sn+1
        x"8154",  -- 190        st   ax+4
        x"0045",  -- 191        ld   t
        x"607A",  -- 192        mulq sn
        x"815C",  -- 193        st   ax+12
        x"000A",  -- 194        ld   c8
        x"8040",  -- 195 axl    st   xv
        x"8310",  -- 196        st   >x
        x"0004",  -- 197        ld   zero
        x"3D50",  -- 198        sub  ax[y]
        x"8D55",  -- 199        st   ax+5[y]
        x"0004",  -- 200        ld   zero
        x"3D51",  -- 201        sub  ax+1[y]
        x"8D56",  -- 202        st   ax+6[y]
        x"0055",  -- 203        ld   cyf
        x"D0DB",  -- 204        jn   ah
        x"3000",  -- 205        sub  one
        x"D0ED",  -- 206        jn   a2
        x"0D52",  -- 207        ld   ax+2[y]             ; the place x 2
        x"102B",  -- 208        add  c16384
        x"501E",  -- 209        shr  15
        x"8045",  -- 210        st   t
        x"0D52",  -- 211        ld   ax+2[y]
        x"1D52",  -- 212        add  ax+2[y]
        x"8D52",  -- 213        st   ax+2[y]
        x"0D53",  -- 214        ld   ax+3[y]
        x"1D53",  -- 215        add  ax+3[y]
        x"1045",  -- 216        add  t
        x"8D53",  -- 217        st   ax+3[y]
        x"C0ED",  -- 218        jmp  a2
        x"0D53",  -- 219 ah     ld   ax+3[y]             ; the place / 2
        x"5002",  -- 220        shr  1
        x"8045",  -- 221        st   t
        x"1045",  -- 222        add  t
        x"3D53",  -- 223        sub  ax+3[y]
        x"D0E4",  -- 224        jn   ah1
        x"0D52",  -- 225        ld   ax+2[y]
        x"5002",  -- 226        shr  1
        x"C0E7",  -- 227        jmp  ah2
        x"0D52",  -- 228 ah1    ld   ax+2[y]
        x"5002",  -- 229        shr  1
        x"3002",  -- 230        sub  cmin
        x"8D52",  -- 231 ah2    st   ax+2[y]
        x"5002",  -- 232        shr  1
        x"102B",  -- 233        add  c16384
        x"501E",  -- 234        shr  15
        x"1045",  -- 235        add  t
        x"8D53",  -- 236        st   ax+3[y]
        x"0D52",  -- 237 a2     ld   ax+2[y]             ; the pan, twice
        x"1D54",  -- 238        add  ax+4[y]
        x"8D52",  -- 239        st   ax+2[y]
        x"5002",  -- 240        shr  1
        x"102B",  -- 241        add  c16384
        x"501E",  -- 242        shr  15
        x"1D53",  -- 243        add  ax+3[y]
        x"8D53",  -- 244        st   ax+3[y]
        x"0D52",  -- 245        ld   ax+2[y]
        x"1D54",  -- 246        add  ax+4[y]
        x"8D52",  -- 247        st   ax+2[y]
        x"5002",  -- 248        shr  1
        x"102B",  -- 249        add  c16384
        x"501E",  -- 250        shr  15
        x"1D53",  -- 251        add  ax+3[y]
        x"8D53",  -- 252        st   ax+3[y]
        x"0D52",  -- 253        ld   ax+2[y]
        x"8DE0",  -- 254        st   fl[y]
        x"D102",  -- 255        jn   f1
        x"0D53",  -- 256        ld   ax+3[y]
        x"C104",  -- 257        jmp  f2
        x"0D53",  -- 258 f1     ld   ax+3[y]
        x"3000",  -- 259        sub  one
        x"8DE1",  -- 260 f2     st   fl+1[y]
        x"0050",  -- 261        ld   cwh
        x"4D55",  -- 262        mul  ax+5[y]
        x"8DE3",  -- 263        st   fl+3[y]
        x"0206",  -- 264        ld   <ql
        x"8DE2",  -- 265        st   fl+2[y]
        x"0051",  -- 266        ld   ch
        x"4D56",  -- 267        mul  ax+6[y]
        x"8DE5",  -- 268        st   fl+5[y]
        x"0206",  -- 269        ld   <ql
        x"8DE4",  -- 270        st   fl+4[y]
        x"0D51",  -- 271        ld   ax+1[y]
        x"1D51",  -- 272        add  ax+1[y]
        x"8DF0",  -- 273        st   bl[y]
        x"D115",  -- 274        jn   b2
        x"0004",  -- 275        ld   zero
        x"C116",  -- 276        jmp  b3
        x"0001",  -- 277 b2     ld   mone
        x"8DF1",  -- 278 b3     st   bl+1[y]
        x"004F",  -- 279        ld   cw
        x"4D55",  -- 280        mul  ax+5[y]
        x"8DF3",  -- 281        st   bl+3[y]
        x"0206",  -- 282        ld   <ql
        x"8DF2",  -- 283        st   bl+2[y]
        x"0040",  -- 284        ld   xv
        x"300A",  -- 285        sub  c8
        x"E0C3",  -- 286        jp   axl
        x"0003",  -- 287        ld   c7fff
        x"30EF",  -- 288        sub  e+7
        x"804A",  -- 289        st   w
        x"6031",  -- 290        mulq c045
        x"1032",  -- 291        add  c055
        x"8045",  -- 292        st   t
        x"004A",  -- 293        ld   w
        x"6045",  -- 294        mulq t
        x"804B",  -- 295        st   gw
        x"0003",  -- 296        ld   c7fff
        x"3057",  -- 297        sub  f15
        x"8046",  -- 298        st   u                   ; 1 - f: what is left of the dive's octave
        x"0057",  -- 299        ld   f15
        x"6057",  -- 300        mulq f15
        x"804E",  -- 301        st   fq
        x"0006",  -- 302        ld   c3
        x"8040",  -- 303 tr1    st   xv
        x"8310",  -- 304        st   >x
        x"00EA",  -- 305        ld   e+2
        x"5002",  -- 306        shr  1
        x"1C9C",  -- 307        add  tph[x]
        x"400F",  -- 308        mul  c16
        x"8C90",  -- 309        st   gen[x]              ; which kinds the tribe shows
        x"0206",  -- 310        ld   <ql
        x"5002",  -- 311        shr  1
        x"E13A",  -- 312        jp   tr2
        x"3002",  -- 313        sub  cmin
        x"8045",  -- 314 tr2    st   t                   ; where in the cycle, 32768 = all of it
        x"302B",  -- 315        sub  c16384
        x"D140",  -- 316        jn   tr3
        x"0003",  -- 317        ld   c7fff
        x"3045",  -- 318        sub  t
        x"8045",  -- 319        st   t
        x"001D",  -- 320 tr3    ld   c4095
        x"3045",  -- 321        sub  t
        x"E144",  -- 322        jp   tr4
        x"0004",  -- 323        ld   zero
        x"8045",  -- 324 tr4    st   t
        x"1045",  -- 325        add  t
        x"8045",  -- 326        st   t
        x"1045",  -- 327        add  t
        x"8045",  -- 328        st   t
        x"1045",  -- 329        add  t
        x"8045",  -- 330        st   t
        x"6045",  -- 331        mulq t
        x"602E",  -- 332        mulq c24576
        x"8047",  -- 333        st   v                   ; the dip
        x"004B",  -- 334        ld   gw
        x"6CA0",  -- 335        mulq tgr[x]
        x"1CA4",  -- 336        add  tcb[x]
        x"1047",  -- 337        add  v
        x"804C",  -- 338        st   be
        x"302D",  -- 339        sub  c22528
        x"E16A",  -- 340        jp   tr5
        x"0C90",  -- 341        ld   gen[x]
        x"3C88",  -- 342        sub  gs[x]
        x"D16A",  -- 343        jn   tr5                 ; the tables shown hold other kinds: hidden until they are written
        x"3000",  -- 344        sub  one
        x"E16A",  -- 345        jp   tr5
        x"004C",  -- 346        ld   be
        x"8C94",  -- 347        st   bq[x]
        x"5006",  -- 348        shr  3
        x"8045",  -- 349        st   t
        x"0020",  -- 350        ld   c5033
        x"3045",  -- 351        sub  t
        x"8C98",  -- 352        st   lq[x]               ; 512 log2 of the radius in 1/2048 cell
        x"004C",  -- 353        ld   be
        x"104C",  -- 354        add  be
        x"8058",  -- 355        st   xx
        x"0004",  -- 356        ld   zero
        x"8059",  -- 357        st   rs
        x"C395",  -- 358        jmp  exp
        x"005B",  -- 359 r1     ld   r
        x"602F",  -- 360        mulq c28531              ; the square of the radius and 5 % for the test
        x"C16E",  -- 361        jmp  tr6
        x"0001",  -- 362 tr5    ld   mone
        x"8C94",  -- 363        st   bq[x]
        x"0004",  -- 364        ld   zero
        x"8C98",  -- 365        st   lq[x]
        x"8045",  -- 366 tr6    st   t
        x"0040",  -- 367        ld   xv
        x"8310",  -- 368        st   >x
        x"0C98",  -- 369        ld   lq[x]
        x"8047",  -- 370        st   v
        x"0040",  -- 371        ld   xv
        x"100A",  -- 372        add  c8
        x"8310",  -- 373        st   >x
        x"0047",  -- 374        ld   v
        x"8302",  -- 375        st   >tb                 ; the log radius, by tribe
        x"0040",  -- 376        ld   xv
        x"8310",  -- 377        st   >x
        x"003E",  -- 378        ld   p0
        x"3000",  -- 379        sub  one
        x"D17F",  -- 380        jn   tr7
        x"0CA8",  -- 381        ld   sx[x]
        x"C180",  -- 382        jmp  tr8
        x"0040",  -- 383 tr7    ld   xv
        x"8310",  -- 384 tr8    st   >x
        x"0045",  -- 385        ld   t
        x"8302",  -- 386        st   >tb                 ; the test's square, by class and whether the grid's place among the seven is odd
        x"0040",  -- 387        ld   xv
        x"3000",  -- 388        sub  one
        x"E12F",  -- 389        jp   tr1
        x"0046",  -- 390        ld   u
        x"5008",  -- 391        shr  4
        x"8047",  -- 392        st   v
        x"000B",  -- 393        ld   c12
        x"8310",  -- 394        st   >x
        x"0047",  -- 395        ld   v
        x"8302",  -- 396        st   >tb
        x"0000",  -- 397        ld   one
        x"8040",  -- 398 sr1    st   xv
        x"1040",  -- 399        add  xv
        x"103E",  -- 400        add  p0
        x"8310",  -- 401        st   >x
        x"0C98",  -- 402        ld   lq[x]
        x"804D",  -- 403        st   lr
        x"0C94",  -- 404        ld   bq[x]
        x"804C",  -- 405        st   be
        x"D1C8",  -- 406        jn   sr5
        x"0046",  -- 407        ld   u
        x"5002",  -- 408        shr  1
        x"104C",  -- 409        add  be
        x"3003",  -- 410        sub  c7fff
        x"D19D",  -- 411        jn   sr2
        x"0004",  -- 412        ld   zero
        x"1003",  -- 413 sr2    add  c7fff
        x"8045",  -- 414        st   t
        x"1045",  -- 415        add  t
        x"8058",  -- 416        st   xx
        x"0000",  -- 417        ld   one
        x"8059",  -- 418        st   rs
        x"C395",  -- 419        jmp  exp
        x"005B",  -- 420 r2     ld   r
        x"6029",  -- 421        mulq c10977
        x"105B",  -- 422        add  r
        x"500C",  -- 423        shr  6
        x"8045",  -- 424        st   t
        x"5002",  -- 425        shr  1
        x"1045",  -- 426        add  t
        x"1005",  -- 427        add  c2
        x"8048",  -- 428        st   v1                  ; the sprouts' test (half as much again and 2: nothing lies behind them)
        x"0003",  -- 429        ld   c7fff
        x"304C",  -- 430        sub  be
        x"604E",  -- 431        mulq fq
        x"8047",  -- 432        st   v
        x"104C",  -- 433        add  be
        x"8045",  -- 434        st   t
        x"1045",  -- 435        add  t
        x"8058",  -- 436        st   xx
        x"0005",  -- 437        ld   c2
        x"8059",  -- 438        st   rs
        x"C395",  -- 439        jmp  exp
        x"005B",  -- 440 r3     ld   r
        x"602F",  -- 441        mulq c28531
        x"8049",  -- 442        st   v2
        x"0047",  -- 443        ld   v
        x"5006",  -- 444        shr  3
        x"8045",  -- 445        st   t
        x"5004",  -- 446        shr  2
        x"1045",  -- 447        add  t
        x"8045",  -- 448        st   t
        x"304D",  -- 449        sub  lr
        x"1005",  -- 450        add  c2
        x"D1CC",  -- 451        jn   sr6
        x"004D",  -- 452        ld   lr
        x"3005",  -- 453        sub  c2
        x"8045",  -- 454        st   t
        x"C1CC",  -- 455        jmp  sr6
        x"0004",  -- 456 sr5    ld   zero
        x"8048",  -- 457        st   v1
        x"8049",  -- 458        st   v2
        x"8045",  -- 459        st   t
        x"0040",  -- 460 sr6    ld   xv
        x"1007",  -- 461        add  c4
        x"8310",  -- 462        st   >x
        x"0048",  -- 463        ld   v1
        x"8302",  -- 464        st   >tb
        x"0040",  -- 465        ld   xv
        x"1008",  -- 466        add  c6
        x"8310",  -- 467        st   >x
        x"0049",  -- 468        ld   v2
        x"8302",  -- 469        st   >tb
        x"0040",  -- 470        ld   xv
        x"100C",  -- 471        add  c13
        x"8310",  -- 472        st   >x
        x"0045",  -- 473        ld   t
        x"8302",  -- 474        st   >tb
        x"0040",  -- 475        ld   xv
        x"3000",  -- 476        sub  one
        x"E18E",  -- 477        jp   sr1
        x"00E8",  -- 478        ld   e
        x"302B",  -- 479        sub  c16384
        x"5002",  -- 480        shr  1
        x"8060",  -- 481        st   spn
        x"8248",  -- 482        st   >sp
        x"00ED",  -- 483        ld   e+5
        x"603A",  -- 484        mulq ckg
        x"8224",  -- 485        st   >kg
        x"0057",  -- 486        ld   f15
        x"601C",  -- 487        mulq c3072
        x"102A",  -- 488        add  c13824
        x"8045",  -- 489        st   t
        x"0000",  -- 490        ld   one
        x"8040",  -- 491 dl1    st   xv
        x"0045",  -- 492        ld   t
        x"101C",  -- 493        add  c3072
        x"5014",  -- 494        shr  10
        x"8048",  -- 495        st   v1
        x"0045",  -- 496        ld   t
        x"5014",  -- 497        shr  10
        x"8049",  -- 498        st   v2
        x"0045",  -- 499        ld   t
        x"1025",  -- 500        add  c6144
        x"5014",  -- 501        shr  10
        x"4012",  -- 502        mul  c32
        x"0206",  -- 503        ld   <ql
        x"1048",  -- 504        add  v1
        x"4012",  -- 505        mul  c32
        x"0206",  -- 506        ld   <ql
        x"1049",  -- 507        add  v2
        x"8047",  -- 508        st   v
        x"0045",  -- 509        ld   t
        x"1027",  -- 510        add  c9216
        x"8045",  -- 511        st   t
        x"0040",  -- 512        ld   xv
        x"3000",  -- 513        sub  one
        x"D207",  -- 514        jn   dl2
        x"0047",  -- 515        ld   v
        x"8281",  -- 516        st   >d0
        x"0004",  -- 517        ld   zero
        x"C1EB",  -- 518        jmp  dl1
        x"0047",  -- 519 dl2    ld   v
        x"8250",  -- 520        st   >d1
        x"8308",  -- 521        st   >go                 ; the view's numbers are all there: the field's start is added up
        x"0006",  -- 522        ld   c3
        x"8040",  -- 523 de1    st   xv
        x"8310",  -- 524        st   >x
        x"0C90",  -- 525        ld   gen[x]
        x"8C8C",  -- 526        st   gh[x]
        x"1040",  -- 527        add  xv
        x"1040",  -- 528        add  xv
        x"300A",  -- 529        sub  c8
        x"E214",  -- 530        jp   de2
        x"100A",  -- 531        add  c8
        x"8045",  -- 532 de2    st   t
        x"1045",  -- 533        add  t
        x"8045",  -- 534        st   t
        x"1045",  -- 535        add  t
        x"1017",  -- 536        add  c192
        x"8061",  -- 537        st   src
        x"0040",  -- 538        ld   xv
        x"1040",  -- 539        add  xv
        x"8045",  -- 540        st   t
        x"1045",  -- 541        add  t
        x"103D",  -- 542        add  hb
        x"8062",  -- 543        st   dst
        x"0006",  -- 544        ld   c3
        x"8041",  -- 545 de3    st   i
        x"1061",  -- 546        add  src
        x"8310",  -- 547        st   >x
        x"020D",  -- 548        ld   <ky
        x"8045",  -- 549        st   t
        x"0041",  -- 550        ld   i
        x"1062",  -- 551        add  dst
        x"8310",  -- 552        st   >x
        x"0045",  -- 553        ld   t
        x"8284",  -- 554        st   >st
        x"0041",  -- 555        ld   i
        x"3000",  -- 556        sub  one
        x"E221",  -- 557        jp   de3
        x"0040",  -- 558        ld   xv
        x"3000",  -- 559        sub  one
        x"E20B",  -- 560        jp   de1
        x"00EB",  -- 561        ld   e+3
        x"60EB",  -- 562        mulq e+3
        x"8045",  -- 563        st   t                   ; x squared
        x"10EB",  -- 564        add  e+3
        x"5002",  -- 565        shr  1
        x"8063",  -- 566        st   xh                  ; about x^1.5
        x"0045",  -- 567        ld   t
        x"6023",  -- 568        mulq c5804
        x"101A",  -- 569        add  c281
        x"807C",  -- 570        st   gst                 ; the hue's step from shade to shade: (0.03 + 0.62 x^2) / 7
        x"601F",  -- 571        mulq c4915
        x"107C",  -- 572        add  gst
        x"107C",  -- 573        add  gst
        x"107C",  -- 574        add  gst
        x"807F",  -- 575        st   g45+1               ; and what the first shade is back by: 0.45 of the run
        x"0004",  -- 576        ld   zero
        x"307F",  -- 577        sub  g45+1
        x"807E",  -- 578        st   g45
        x"0004",  -- 579        ld   zero
        x"307C",  -- 580        sub  gst
        x"807D",  -- 581        st   gst+1
        x"00EC",  -- 582        ld   e+4
        x"10EC",  -- 583        add  e+4
        x"8064",  -- 584        st   hu
        x"00EB",  -- 585        ld   e+3
        x"6021",  -- 586        mulq c5376
        x"101E",  -- 587        add  c4444
        x"8065",  -- 588        st   c1v                 ; 7168 (0.62 + 0.75 x)
        x"0026",  -- 589        ld   c6451
        x"8066",  -- 590        st   ya
        x"00EB",  -- 591        ld   e+3
        x"6022",  -- 592        mulq c5484
        x"8045",  -- 593        st   t
        x"0066",  -- 594        ld   ya
        x"3045",  -- 595        sub  t
        x"8066",  -- 596        st   ya                  ; the darkest shade: 0.20 - 0.17 x, 32256 = white
        x"00EB",  -- 597        ld   e+3
        x"6028",  -- 598        mulq c9999
        x"102C",  -- 599        add  c19354
        x"8067",  -- 600        st   dy                  ; and how far to the lightest: 0.60 + 0.31 x
        x"0009",  -- 601        ld   c7                  ; for every shade: where between the two (sk), how much colour (qk)
        x"8040",  -- 602 ps1    st   xv
        x"8310",  -- 603        st   >x
        x"00EB",  -- 604        ld   e+3
        x"6D30",  -- 605        mulq sdq[x]
        x"1D28",  -- 606        add  sl9[x]
        x"8CF0",  -- 607        st   sk[x]
        x"00EB",  -- 608        ld   e+3
        x"5006",  -- 609        shr  3
        x"1D38",  -- 610        add  env[x]
        x"8CF8",  -- 611        st   qk[x]
        x"0040",  -- 612        ld   xv
        x"3000",  -- 613        sub  one
        x"E25A",  -- 614        jp   ps1
        x"0009",  -- 615        ld   c7
        x"8043",  -- 616 pa1    st   rw                  ; the ramp
        x"8310",  -- 617        st   >x
        x"0063",  -- 618        ld   xh
        x"6D08",  -- 619        mulq dw[x]
        x"1D00",  -- 620        add  nat[x]
        x"1064",  -- 621        add  hu
        x"147E",  -- 622        add  g45[b]
        x"8068",  -- 623        st   hh                  ; the first shade's hue
        x"047C",  -- 624        ld   gst[b]
        x"8069",  -- 625        st   stp
        x"00EB",  -- 626        ld   e+3
        x"6D18",  -- 627        mulq sd[x]
        x"1D10",  -- 628        add  sa[x]
        x"8045",  -- 629        st   t
        x"0065",  -- 630        ld   c1v
        x"6045",  -- 631        mulq t
        x"806A",  -- 632        st   sgr
        x"0066",  -- 633        ld   ya
        x"6D20",  -- 634        mulq yr[x]
        x"806B",  -- 635        st   yar
        x"0067",  -- 636        ld   dy
        x"6D20",  -- 637        mulq yr[x]
        x"806C",  -- 638        st   dyr
        x"0043",  -- 639        ld   rw
        x"1043",  -- 640        add  rw
        x"8045",  -- 641        st   t
        x"1045",  -- 642        add  t
        x"8045",  -- 643        st   t
        x"1045",  -- 644        add  t
        x"103D",  -- 645        add  hb
        x"8062",  -- 646        st   dst
        x"0004",  -- 647        ld   zero
        x"8041",  -- 648 pa2    st   i                   ; the shade
        x"0068",  -- 649 pa2b   ld   hh
        x"8080",  -- 650        st   hx
        x"102B",  -- 651        add  c16384
        x"8081",  -- 652        st   hx+1
        x"0000",  -- 653        ld   one                 ; sine (0) and cosine (1) of the hue x the colour's strength -> Cr, Cb as 5 bits
        x"8040",  -- 654 pa3    st   xv
        x"8310",  -- 655        st   >x
        x"0480",  -- 656        ld   hx[b]
        x"D295",  -- 657        jn   pa4
        x"0003",  -- 658        ld   c7fff
        x"3480",  -- 659        sub  hx[b]
        x"C296",  -- 660        jmp  pa5
        x"3002",  -- 661 pa4    sub  cmin
        x"6480",  -- 662 pa5    mulq hx[b]
        x"8045",  -- 663        st   t
        x"0041",  -- 664        ld   i
        x"8310",  -- 665        st   >x
        x"006A",  -- 666        ld   sgr
        x"6CF8",  -- 667        mulq qk[x]
        x"6045",  -- 668        mulq t
        x"1012",  -- 669        add  c32
        x"500C",  -- 670        shr  6
        x"100E",  -- 671        add  c15
        x"E2A2",  -- 672        jp   pa6
        x"0004",  -- 673        ld   zero
        x"3010",  -- 674 pa6    sub  c30
        x"D2A5",  -- 675        jn   pa7
        x"0004",  -- 676        ld   zero
        x"100E",  -- 677 pa7    add  c15                 ; -15 .. 15
        x"8045",  -- 678        st   t
        x"0040",  -- 679        ld   xv
        x"3000",  -- 680        sub  one
        x"D2AE",  -- 681        jn   pa8
        x"0045",  -- 682        ld   t
        x"8244",  -- 683        st   >cu
        x"0004",  -- 684        ld   zero
        x"C28E",  -- 685        jmp  pa3
        x"0045",  -- 686 pa8    ld   t
        x"8230",  -- 687        st   >cv
        x"006C",  -- 688        ld   dyr
        x"6CF0",  -- 689        mulq sk[x]
        x"106B",  -- 690        add  yar
        x"1019",  -- 691        add  c256
        x"5012",  -- 692        shr  9
        x"8045",  -- 693        st   t
        x"0041",  -- 694        ld   i
        x"1062",  -- 695        add  dst
        x"8310",  -- 696        st   >x
        x"0045",  -- 697        ld   t
        x"8282",  -- 698        st   >pl
        x"0068",  -- 699        ld   hh
        x"1069",  -- 700        add  stp
        x"8068",  -- 701        st   hh
        x"0041",  -- 702        ld   i
        x"1000",  -- 703        add  one
        x"8041",  -- 704        st   i
        x"300A",  -- 705        sub  c8
        x"D289",  -- 706        jn   pa2b
        x"0043",  -- 707        ld   rw
        x"3000",  -- 708        sub  one
        x"E268",  -- 709        jp   pa1
        x"00E9",  -- 710        ld   e+1
        x"400D",  -- 711        mul  c14
        x"806D",  -- 712        st   kq                  ; between which two keys of the row
        x"0206",  -- 713        ld   <ql
        x"5002",  -- 714        shr  1
        x"E2CD",  -- 715        jp   ou1
        x"3002",  -- 716        sub  cmin
        x"806E",  -- 717 ou1    st   fr
        x"606E",  -- 718        mulq fr
        x"8045",  -- 719        st   t
        x"606E",  -- 720        mulq fr
        x"8047",  -- 721        st   v
        x"0045",  -- 722        ld   t
        x"1045",  -- 723        add  t
        x"1045",  -- 724        add  t
        x"3047",  -- 725        sub  v
        x"3047",  -- 726        sub  v
        x"3003",  -- 727        sub  c7fff
        x"D2DA",  -- 728        jn   ou2
        x"0004",  -- 729        ld   zero
        x"1003",  -- 730 ou2    add  c7fff
        x"806E",  -- 731        st   fr                  ; and where between them, eased
        x"0060",  -- 732        ld   spn
        x"1060",  -- 733        add  spn
        x"80B0",  -- 734        st   rln
        x"80B3",  -- 735        st   rln+3
        x"8045",  -- 736        st   t
        x"1045",  -- 737        add  t
        x"8045",  -- 738        st   t
        x"1045",  -- 739        add  t
        x"8045",  -- 740        st   t                   ; 8 x the turn
        x"1045",  -- 741        add  t
        x"8047",  -- 742        st   v                   ; 16 x
        x"1045",  -- 743        add  t
        x"8047",  -- 744        st   v                   ; 24 x: the slide
        x"1002",  -- 745        add  cmin
        x"80AD",  -- 746        st   rsh+1
        x"0002",  -- 747        ld   cmin
        x"3047",  -- 748        sub  v
        x"80AF",  -- 749        st   rsh+3
        x"0004",  -- 750        ld   zero
        x"30B0",  -- 751        sub  rln
        x"80B1",  -- 752        st   rln+1
        x"80B2",  -- 753        st   rln+2
        x"003D",  -- 754        ld   hb
        x"80B4",  -- 755        st   rds
        x"80B5",  -- 756        st   rds+1
        x"1014",  -- 757        add  c64
        x"80B6",  -- 758        st   rds+2
        x"80B7",  -- 759        st   rds+3
        x"0006",  -- 760        ld   c3
        x"8043",  -- 761 ro1    st   rw
        x"8310",  -- 762        st   >x
        x"0CAC",  -- 763        ld   rsh[x]
        x"806F",  -- 764        st   sh
        x"0CB0",  -- 765        ld   rln[x]
        x"8070",  -- 766        st   ln
        x"0CB4",  -- 767        ld   rds[x]
        x"8062",  -- 768        st   dst
        x"0CB8",  -- 769        ld   rpt[x]
        x"8044",  -- 770        st   rp
        x"0043",  -- 771        ld   rw
        x"1043",  -- 772        add  rw
        x"8045",  -- 773        st   t
        x"1045",  -- 774        add  t
        x"8045",  -- 775        st   t
        x"1045",  -- 776        add  t
        x"1018",  -- 777        add  c224
        x"106D",  -- 778        add  kq
        x"8061",  -- 779        st   src
        x"8310",  -- 780        st   >x
        x"020D",  -- 781        ld   <ky
        x"8082",  -- 782        st   kk
        x"0061",  -- 783        ld   src
        x"1000",  -- 784        add  one
        x"8310",  -- 785        st   >x
        x"020D",  -- 786        ld   <ky
        x"8083",  -- 787        st   kk+1
        x"0030",  -- 788        ld   c32704
        x"8071",  -- 789        st   pv
        x"0011",  -- 790        ld   c31
        x"8042",  -- 791 mt1    st   jj
        x"0000",  -- 792        ld   one
        x"8041",  -- 793 mt2    st   i
        x"8310",  -- 794        st   >x
        x"0482",  -- 795        ld   kk[b]
        x"D31F",  -- 796        jn   mt3
        x"1042",  -- 797        add  jj
        x"C32C",  -- 798        jmp  mt6
        x"0042",  -- 799 mt3    ld   jj
        x"1042",  -- 800        add  jj
        x"3012",  -- 801        sub  c32
        x"E326",  -- 802        jp   mt4
        x"8045",  -- 803        st   t
        x"0004",  -- 804        ld   zero
        x"3045",  -- 805        sub  t
        x"3012",  -- 806 mt4    sub  c32
        x"D329",  -- 807        jn   mt5
        x"0001",  -- 808        ld   mone
        x"1012",  -- 809 mt5    add  c32
        x"3482",  -- 810        sub  kk[b]
        x"3000",  -- 811        sub  one
        x"8310",  -- 812 mt6    st   >x
        x"020D",  -- 813        ld   <ky
        x"8045",  -- 814        st   t
        x"0041",  -- 815        ld   i
        x"8310",  -- 816        st   >x
        x"0045",  -- 817        ld   t
        x"8484",  -- 818        st   ab[b]
        x"0041",  -- 819        ld   i
        x"3000",  -- 820        sub  one
        x"E319",  -- 821        jp   mt2
        x"0085",  -- 822        ld   ab+1
        x"3084",  -- 823        sub  ab
        x"8045",  -- 824        st   t
        x"006E",  -- 825        ld   fr
        x"6045",  -- 826        mulq t
        x"1084",  -- 827        add  ab
        x"8045",  -- 828        st   t
        x"0042",  -- 829        ld   jj
        x"8310",  -- 830        st   >x
        x"0045",  -- 831        ld   t
        x"8D60",  -- 832        st   m0[x]
        x"0071",  -- 833        ld   pv
        x"3045",  -- 834        sub  t
        x"8D80",  -- 835        st   dm[x]
        x"0045",  -- 836        ld   t
        x"8071",  -- 837        st   pv
        x"0042",  -- 838        ld   jj
        x"3000",  -- 839        sub  one
        x"E317",  -- 840        jp   mt1
        x"0002",  -- 841        ld   cmin
        x"306F",  -- 842        sub  sh
        x"8072",  -- 843        st   vv
        x"0014",  -- 844        ld   c64
        x"8041",  -- 845 pt1    st   i
        x"0072",  -- 846        ld   vv
        x"E352",  -- 847        jp   pt2
        x"0004",  -- 848        ld   zero
        x"3072",  -- 849        sub  vv
        x"3003",  -- 850 pt2    sub  c7fff
        x"D355",  -- 851        jn   pt3
        x"0004",  -- 852        ld   zero
        x"1003",  -- 853 pt3    add  c7fff
        x"8045",  -- 854        st   t
        x"6045",  -- 855        mulq t
        x"8045",  -- 856        st   t
        x"0003",  -- 857        ld   c7fff
        x"3045",  -- 858        sub  t
        x"6070",  -- 859        mulq ln
        x"8045",  -- 860        st   t
        x"0072",  -- 861        ld   vv
        x"3045",  -- 862        sub  t
        x"E362",  -- 863        jp   pt4
        x"0045",  -- 864        ld   t
        x"3072",  -- 865        sub  vv
        x"3003",  -- 866 pt4    sub  c7fff
        x"D365",  -- 867        jn   pt5
        x"0004",  -- 868        ld   zero
        x"1003",  -- 869 pt5    add  c7fff
        x"4014",  -- 870        mul  c64
        x"8310",  -- 871        st   >x
        x"0206",  -- 872        ld   <ql
        x"5002",  -- 873        shr  1
        x"E36C",  -- 874        jp   pt6
        x"3002",  -- 875        sub  cmin
        x"6D80",  -- 876 pt6    mulq dm[x]
        x"1D60",  -- 877        add  m0[x]
        x"8073",  -- 878        st   d                   ; the depth below the tip, 64 x
        x"0074",  -- 879        ld   dn
        x"3073",  -- 880        sub  d
        x"500E",  -- 881        shr  7
        x"1014",  -- 882        add  c64
        x"E375",  -- 883        jp   pt7
        x"0004",  -- 884        ld   zero
        x"3015",  -- 885 pt7    sub  c127
        x"D378",  -- 886        jn   pt8
        x"0004",  -- 887        ld   zero
        x"1013",  -- 888 pt8    add  c63
        x"8230",  -- 889        st   >cv                 ; half the step to the next point, -64 .. 63
        x"0041",  -- 890        ld   i
        x"3014",  -- 891        sub  c64
        x"E387",  -- 892        jp   pt11                ; the point after the last: only for the step
        x"0041",  -- 893        ld   i
        x"1062",  -- 894        add  dst
        x"8310",  -- 895        st   >x
        x"0044",  -- 896        ld   rp
        x"D385",  -- 897        jn   pt10
        x"0073",  -- 898        ld   d
        x"8290",  -- 899        st   >pf0
        x"C387",  -- 900        jmp  pt11
        x"0073",  -- 901 pt10   ld   d
        x"8288",  -- 902        st   >pf1
        x"0073",  -- 903 pt11   ld   d
        x"8074",  -- 904        st   dn
        x"0072",  -- 905        ld   vv
        x"301B",  -- 906        sub  c1024
        x"8072",  -- 907        st   vv
        x"0041",  -- 908        ld   i
        x"3000",  -- 909        sub  one
        x"E34D",  -- 910        jp   pt1
        x"0043",  -- 911        ld   rw
        x"3000",  -- 912        sub  one
        x"E2F9",  -- 913        jp   ro1
        x"0000",  -- 914        ld   one
        x"803B",  -- 915        st   done
        x"C394",  -- 916 halt   jmp  halt
        x"0058",  -- 917 exp    ld   xx
        x"400F",  -- 918        mul  c16
        x"8310",  -- 919        st   >x
        x"0206",  -- 920        ld   <ql
        x"5002",  -- 921        shr  1
        x"E39C",  -- 922        jp   ex1
        x"3002",  -- 923        sub  cmin
        x"805A",  -- 924 ex1    st   g
        x"6036",  -- 925        mulq cb
        x"8045",  -- 926        st   t
        x"0035",  -- 927        ld   ca
        x"3045",  -- 928        sub  t
        x"8045",  -- 929        st   t
        x"005A",  -- 930        ld   g
        x"6045",  -- 931        mulq t
        x"8045",  -- 932        st   t
        x"0003",  -- 933        ld   c7fff
        x"3045",  -- 934        sub  t
        x"6D40",  -- 935        mulq pw[x]
        x"805B",  -- 936        st   r
        x"0059",  -- 937        ld   rs
        x"D05E",  -- 938        jn   r0
        x"3000",  -- 939        sub  one
        x"D167",  -- 940        jn   r1
        x"3000",  -- 941        sub  one
        x"D1A4",  -- 942        jn   r2
        x"C1B8",  -- 943        jmp  r3
        others => x"0000"
        -- >>>
    );
    signal r_pd : t_m16 := (                                               -- its numbers
        -- <<d made from the lines above
        x"0001",  -- 000 one
        x"FFFF",  -- 001 mone
        x"8000",  -- 002 cmin
        x"7FFF",  -- 003 c7fff
        x"0000",  -- 004 zero
        x"0002",  -- 005 c2
        x"0003",  -- 006 c3
        x"0004",  -- 007 c4
        x"0006",  -- 008 c6
        x"0007",  -- 009 c7
        x"0008",  -- 010 c8
        x"000C",  -- 011 c12
        x"000D",  -- 012 c13
        x"000E",  -- 013 c14
        x"000F",  -- 014 c15
        x"0010",  -- 015 c16
        x"001E",  -- 016 c30
        x"001F",  -- 017 c31
        x"0020",  -- 018 c32
        x"003F",  -- 019 c63
        x"0040",  -- 020 c64
        x"007F",  -- 021 c127
        x"0080",  -- 022 c128
        x"00C0",  -- 023 c192
        x"00E0",  -- 024 c224
        x"0100",  -- 025 c256
        x"0119",  -- 026 c281
        x"0400",  -- 027 c1024
        x"0C00",  -- 028 c3072
        x"0FFF",  -- 029 c4095
        x"115C",  -- 030 c4444
        x"1333",  -- 031 c4915
        x"13A9",  -- 032 c5033
        x"1500",  -- 033 c5376
        x"156C",  -- 034 c5484
        x"16AC",  -- 035 c5804
        x"17B4",  -- 036 c6068
        x"1800",  -- 037 c6144
        x"1933",  -- 038 c6451
        x"2400",  -- 039 c9216
        x"270F",  -- 040 c9999
        x"2AE1",  -- 041 c10977
        x"3600",  -- 042 c13824
        x"4000",  -- 043 c16384
        x"4B9A",  -- 044 c19354
        x"5800",  -- 045 c22528
        x"6000",  -- 046 c24576
        x"6F73",  -- 047 c28531
        x"7FC0",  -- 048 c32704
        x"399A",  -- 049 c045
        x"4666",  -- 050 c055
        x"1CCD",  -- 051 k225
        x"6312",  -- 052 k774
        x"55F7",  -- 053 ca
        x"15F7",  -- 054 cb
        x"006E",  -- 055 cdv
        x"0013",  -- 056 ctu
        x"2CC2",  -- 057 cpn
        x"0038",  -- 058 ckg
        x"0000",  -- 059 done
        x"0000",  -- 060 bk
        x"0080",  -- 061 hb
        x"0000",  -- 062 p0
        x"0000",  -- 063 pn
        x"0000",  -- 064 xv
        x"0000",  -- 065 i
        x"0000",  -- 066 jj
        x"0000",  -- 067 rw
        x"0000",  -- 068 rp
        x"0000",  -- 069 t
        x"0000",  -- 070 u
        x"0000",  -- 071 v
        x"0000",  -- 072 v1
        x"0000",  -- 073 v2
        x"0000",  -- 074 w
        x"0000",  -- 075 gw
        x"0000",  -- 076 be
        x"0000",  -- 077 lr
        x"0000",  -- 078 fq
        x"0780",  -- 079 cw
        x"03C0",  -- 080 cwh
        x"0438",  -- 081 ch
        x"4000",  -- 082 hq
        x"1C72",  -- 083 vq
        x"0000",  -- 084 zf
        x"0000",  -- 085 cyf
        x"0003",  -- 086 ev
        x"4000",  -- 087 f15
        x"0000",  -- 088 xx
        x"0000",  -- 089 rs
        x"0000",  -- 090 g
        x"0000",  -- 091 r
        x"1AD2",  -- 092 z
        x"0000",  -- 093 zh
        x"0000",  -- 094 zl
        x"0826",  -- 095 ang
        x"0000",  -- 096 spn
        x"0000",  -- 097 src
        x"0000",  -- 098 dst
        x"0000",  -- 099 xh
        x"0000",  -- 100 hu
        x"0000",  -- 101 c1v
        x"0000",  -- 102 ya
        x"0000",  -- 103 dy
        x"0000",  -- 104 hh
        x"0000",  -- 105 stp
        x"0000",  -- 106 sgr
        x"0000",  -- 107 yar
        x"0000",  -- 108 dyr
        x"0000",  -- 109 kq
        x"0000",  -- 110 fr
        x"0000",  -- 111 sh
        x"0000",  -- 112 ln
        x"0000",  -- 113 pv
        x"0000",  -- 114 vv
        x"0000",  -- 115 d
        x"0000",  -- 116 dn
        x"0000",  -- 117 
        x"0080",  -- 118 hbt
        x"0000",  -- 119 
        x"0000",  -- 120 an
        x"0000",  -- 121 
        x"0000",  -- 122 sn
        x"0000",  -- 123 
        x"0000",  -- 124 gst
        x"0000",  -- 125 
        x"0000",  -- 126 g45
        x"0000",  -- 127 
        x"0000",  -- 128 hx
        x"0000",  -- 129 
        x"0000",  -- 130 kk
        x"0000",  -- 131 
        x"0000",  -- 132 ab
        x"0000",  -- 133 
        x"0000",  -- 134 
        x"0000",  -- 135 
        x"0000",  -- 136 gs
        x"0000",  -- 137 
        x"0000",  -- 138 
        x"0000",  -- 139 
        x"0000",  -- 140 gh
        x"0000",  -- 141 
        x"0000",  -- 142 
        x"0000",  -- 143 
        x"0000",  -- 144 gen
        x"0000",  -- 145 
        x"0000",  -- 146 
        x"0000",  -- 147 
        x"0000",  -- 148 bq
        x"0000",  -- 149 
        x"0000",  -- 150 
        x"0000",  -- 151 
        x"0000",  -- 152 lq
        x"0000",  -- 153 
        x"0000",  -- 154 
        x"0000",  -- 155 
        x"0200",  -- 156 tph
        x"0600",  -- 157 
        x"0A00",  -- 158 
        x"0E00",  -- 159 
        x"1000",  -- 160 tgr
        x"1666",  -- 161 
        x"1CCD",  -- 162 
        x"2333",  -- 163 
        x"0000",  -- 164 tcb
        x"0000",  -- 165 
        x"0800",  -- 166 
        x"0800",  -- 167 
        x"0001",  -- 168 sx
        x"0000",  -- 169 
        x"0003",  -- 170 
        x"0002",  -- 171 
        x"0000",  -- 172 rsh
        x"0000",  -- 173 
        x"0000",  -- 174 
        x"0000",  -- 175 
        x"0000",  -- 176 rln
        x"0000",  -- 177 
        x"0000",  -- 178 
        x"0000",  -- 179 
        x"0000",  -- 180 rds
        x"0000",  -- 181 
        x"0000",  -- 182 
        x"0000",  -- 183 
        x"0000",  -- 184 rpt
        x"FFFF",  -- 185 
        x"0000",  -- 186 
        x"FFFF",  -- 187 
        x"0000",  -- 188 
        x"0000",  -- 189 
        x"0000",  -- 190 
        x"0000",  -- 191 
        x"0780",  -- 192 tw
        x"0780",  -- 193 
        x"0500",  -- 194 
        x"02D0",  -- 195 
        x"02D0",  -- 196 
        x"02D0",  -- 197 
        x"02D0",  -- 198 
        x"0780",  -- 199 
        x"0438",  -- 200 th
        x"021C",  -- 201 
        x"02D0",  -- 202 
        x"01E0",  -- 203 
        x"00F0",  -- 204 
        x"0240",  -- 205 
        x"0120",  -- 206 
        x"0438",  -- 207 
        x"4000",  -- 208 thq
        x"4000",  -- 209 
        x"6000",  -- 210 
        x"7FFF",  -- 211 
        x"7FFF",  -- 212 
        x"7FFF",  -- 213 
        x"7FFF",  -- 214 
        x"4000",  -- 215 
        x"1C72",  -- 216 tvq
        x"38E4",  -- 217 
        x"2AAB",  -- 218 
        x"4000",  -- 219 
        x"7FFF",  -- 220 
        x"3555",  -- 221 
        x"6AAB",  -- 222 
        x"1C72",  -- 223 
        x"4000",  -- 224 h
        x"07A0",  -- 225 
        x"0000",  -- 226 
        x"2CC0",  -- 227 
        x"0000",  -- 228 
        x"7FE0",  -- 229 
        x"0000",  -- 230 
        x"6CC0",  -- 231 
        x"4000",  -- 232 e
        x"07A0",  -- 233 
        x"0000",  -- 234 
        x"2CC0",  -- 235 
        x"0000",  -- 236 
        x"7FE0",  -- 237 
        x"0000",  -- 238 
        x"6CC0",  -- 239 
        x"0000",  -- 240 sk
        x"0000",  -- 241 
        x"0000",  -- 242 
        x"0000",  -- 243 
        x"0000",  -- 244 
        x"0000",  -- 245 
        x"0000",  -- 246 
        x"0000",  -- 247 
        x"0000",  -- 248 qk
        x"0000",  -- 249 
        x"0000",  -- 250 
        x"0000",  -- 251 
        x"0000",  -- 252 
        x"0000",  -- 253 
        x"0000",  -- 254 
        x"0000",  -- 255 
        x"28F6",  -- 256 nat
        x"4CCD",  -- 257 
        x"628F",  -- 258 
        x"75C3",  -- 259 
        x"0CCD",  -- 260 
        x"35C3",  -- 261 
        x"6E14",  -- 262 
        x"A3D7",  -- 263 
        x"0000",  -- 264 dw
        x"06D4",  -- 265 
        x"1BBC",  -- 266 
        x"3333",  -- 267 
        x"C6D4",  -- 268 
        x"C889",  -- 269 
        x"FAE1",  -- 270 
        x"451F",  -- 271 
        x"7FFF",  -- 272 sa
        x"7FFF",  -- 273 
        x"7FFF",  -- 274 
        x"7999",  -- 275 
        x"7332",  -- 276 
        x"4666",  -- 277 
        x"7FFF",  -- 278 
        x"23D7",  -- 279 
        x"0000",  -- 280 sd
        x"0000",  -- 281 
        x"0000",  -- 282 
        x"0666",  -- 283 
        x"0CCD",  -- 284 
        x"3999",  -- 285 
        x"0000",  -- 286 
        x"08F6",  -- 287 
        x"7FFF",  -- 288 yr
        x"7FFF",  -- 289 
        x"7FFF",  -- 290 
        x"7FFF",  -- 291 
        x"7FFF",  -- 292 
        x"7FFF",  -- 293 
        x"7FFF",  -- 294 
        x"1666",  -- 295 
        x"0000",  -- 296 sl9
        x"1637",  -- 297 
        x"2973",  -- 298 
        x"3BB5",  -- 299 
        x"4D5A",  -- 300 
        x"5E8E",  -- 301 
        x"6F6A",  -- 302 
        x"7FFF",  -- 303 
        x"0000",  -- 304 sdq
        x"F22F",  -- 305 
        x"ECB5",  -- 306 
        x"EB61",  -- 307 
        x"ED1F",  -- 308 
        x"F15C",  -- 309 
        x"F7BC",  -- 310 
        x"0000",  -- 311 
        x"2333",  -- 312 env
        x"35B7",  -- 313 
        x"3DF9",  -- 314 
        x"3FE0",  -- 315 
        x"3B71",  -- 316 
        x"3076",  -- 317 
        x"2333",  -- 318 
        x"2333",  -- 319 
        x"2000",  -- 320 pw
        x"1000",  -- 321 
        x"0800",  -- 322 
        x"0400",  -- 323 
        x"0200",  -- 324 
        x"0100",  -- 325 
        x"0080",  -- 326 
        x"0040",  -- 327 
        x"0020",  -- 328 
        x"0010",  -- 329 
        x"0008",  -- 330 
        x"0004",  -- 331 
        x"0002",  -- 332 
        x"0001",  -- 333 
        x"0000",  -- 334 
        x"0000",  -- 335 
        x"0000",  -- 336 ax
        x"0000",  -- 337 
        x"2777",  -- 338 
        x"0028",  -- 339 
        x"0000",  -- 340 
        x"0000",  -- 341 
        x"0000",  -- 342 
        x"0000",  -- 343 
        x"0000",  -- 344 
        x"0000",  -- 345 
        x"CDA3",  -- 346 
        x"0063",  -- 347 
        x"0000",  -- 348 
        x"0000",  -- 349 
        x"0000",  -- 350 
        x"0000",  -- 351 
        x"0000",  -- 352 m0
        x"0000",  -- 353 
        x"0000",  -- 354 
        x"0000",  -- 355 
        x"0000",  -- 356 
        x"0000",  -- 357 
        x"0000",  -- 358 
        x"0000",  -- 359 
        x"0000",  -- 360 
        x"0000",  -- 361 
        x"0000",  -- 362 
        x"0000",  -- 363 
        x"0000",  -- 364 
        x"0000",  -- 365 
        x"0000",  -- 366 
        x"0000",  -- 367 
        x"0000",  -- 368 
        x"0000",  -- 369 
        x"0000",  -- 370 
        x"0000",  -- 371 
        x"0000",  -- 372 
        x"0000",  -- 373 
        x"0000",  -- 374 
        x"0000",  -- 375 
        x"0000",  -- 376 
        x"0000",  -- 377 
        x"0000",  -- 378 
        x"0000",  -- 379 
        x"0000",  -- 380 
        x"0000",  -- 381 
        x"0000",  -- 382 
        x"0000",  -- 383 
        x"0000",  -- 384 dm
        x"0000",  -- 385 
        x"0000",  -- 386 
        x"0000",  -- 387 
        x"0000",  -- 388 
        x"0000",  -- 389 
        x"0000",  -- 390 
        x"0000",  -- 391 
        x"0000",  -- 392 
        x"0000",  -- 393 
        x"0000",  -- 394 
        x"0000",  -- 395 
        x"0000",  -- 396 
        x"0000",  -- 397 
        x"0000",  -- 398 
        x"0000",  -- 399 
        x"0000",  -- 400 
        x"0000",  -- 401 
        x"0000",  -- 402 
        x"0000",  -- 403 
        x"0000",  -- 404 
        x"0000",  -- 405 
        x"0000",  -- 406 
        x"0000",  -- 407 
        x"0000",  -- 408 
        x"0000",  -- 409 
        x"0000",  -- 410 
        x"0000",  -- 411 
        x"0000",  -- 412 
        x"0000",  -- 413 
        x"0000",  -- 414 
        x"0000",  -- 415 
        x"0000",  -- 416 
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
        x"0000",  -- 480 fl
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
        x"0000",  -- 496 bl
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
        x"0000"   -- 511 
        -- >>d
    );
    ---------------------------------------------------------------------------

    signal s_lvq, s_c2xq, s_c2yq, s_lrq, s_plq, s_pmq, s_pgq, s_kyq : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_lv  : signal is true;
    attribute no_rw_check of r_c2x : signal is true;
    attribute no_rw_check of r_c2y : signal is true;
    attribute no_rw_check of r_lr  : signal is true;
    attribute no_rw_check of r_pd  : signal is true;
    attribute no_rw_check of r_pl  : signal is true;

    -- timing class
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_cls  : std_logic_vector(2 downto 0) := "000";
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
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
    signal a_d1, a_run, a_end, a_clr, a_ex, a_ey : std_logic := '0';
    signal a_sl, a_sh : std_logic_vector(1 downto 0) := "00";
    signal a_n    : unsigned(10 downto 0) := (others => '0');
    signal l_req, l_fl, l_dv, l_ax : std_logic := '0';
    signal l_rd   : std_logic;
    signal l_k    : unsigned(3 downto 0) := (others => '0');
    signal l_adr  : unsigned(8 downto 0);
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

    -- the two flowers at t12: the hash, how far the cell is from the smallest, is there one, a sprout, one of the largest
    type t_u16x2 is array (0 to 1) of unsigned(15 downto 0);
    type t_u3x2  is array (0 to 1) of unsigned(2 downto 0);
    signal r_c    : t_u16x2 := (others => (others => '0'));
    signal r_sh   : t_u3x2 := (others => (others => '0'));
    signal r_fl   : std_logic_vector(0 to 1) := "00";
    signal r_t    : std_logic := '0';                                -- three discs or more hold the pixel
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
    signal fx_dc  : t_v2x2;                                              -- t29: whorl spacing
    signal fx_cv  : std_logic_vector(0 to 1);                            -- (of t29) it covers the pixel
    signal fx_lw  : t_v8x2;                                              -- (of t22) whorls before the heart (4), two colours, ramp (3)
    signal fx_t   : std_logic;                                           -- t22: three discs or more hold the pixel
    type t_u4x2  is array (0 to 1) of unsigned(3 downto 0);
    signal fx_lv  : t_u3x2;                                              -- (of t29) the flower's grid: 0 the smallest .. 6 the largest
    signal y_lv, x_lv : unsigned(2 downto 0) := "000";
    signal t_q    : std_logic_vector(23 to 29) := (others => '0');
    -- the second pipeline's answer for the pixel before (t30)
    signal y_p    : t_s15x2 := (others => (others => '0'));
    signal y_dc   : std_logic_vector(1 downto 0) := "00";
    signal y_cv   : std_logic := '0';
    signal y_lw   : std_logic_vector(7 downto 0) := (others => '0');

    -- the flower chosen
    signal x_p    : t_s15x2 := (others => (others => '0'));
    signal x_dc   : std_logic_vector(1 downto 0) := "00";
    signal x_cov, x_two : std_logic := '0';
    signal x_w    : unsigned(3 downto 0) := (others => '0');
    signal x_code, h_code : std_logic_vector(2 downto 0) := "000";
    signal h_tf   : unsigned(4 downto 0) := (others => '0');
    signal h_sh   : unsigned(2 downto 0) := (others => '0');
    signal h_rim, h_odd, h_heart, h_cov, h_two : std_logic := '0';
    signal h_k2   : unsigned(1 downto 0) := "00";

    -- shade and colour
    signal i_sh5  : unsigned(4 downto 0) := (others => '0');
    signal i_ramp, i_shd : unsigned(2 downto 0) := (others => '0');
    signal i_lc   : std_logic_vector(1 downto 0) := "00";
    signal i_pa   : unsigned(7 downto 0);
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
    signal c_ad, c_ra : unsigned(8 downto 0);
    signal c_xr   : std_logic_vector(7 downto 0) := (others => '0');
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal c_ng, c_gr, c_hold : std_logic;
    signal w_x, w_go, w_dy, w_tb, w_dx, w_pf0, w_pf1, w_st, w_pl, w_d0, w_d1, w_sp, w_ee, w_bk, w_kg, w_cu, w_cv : std_logic;
    -- the low parts of a word the processor writes into a table: an outline's step (q_v), a colour's Cb (q_u) and Cr (q_v)
    signal q_u    : std_logic_vector(4 downto 0) := (others => '0');
    signal q_v    : std_logic_vector(6 downto 0) := (others => '0');
    -- the four tribes of flowers (size class x the grid's number odd / even), each with a size of its own
    type t_u12x4 is array (0 to 3) of unsigned(11 downto 0);
    signal s_ttr  : t_u12x4 := (others => (others => '0'));          -- the test's square / 2: class a on grids of even k, of odd k; class b
    signal s_tsa, s_tsb : unsigned(8 downto 0) := (others => '0');   -- the sprouts'
    signal s_tza, s_tzb : unsigned(11 downto 0) := (others => '0');  -- the largest grid's, / 2
    signal s_lrr  : t_u12x4 := (others => (others => '0'));          -- a tribe's log radius / 2 (class & the grid's own number odd)
    signal s_gs   : unsigned(11 downto 0) := (others => '0');        -- what a sprout's log radius lacks
    signal s_gza, s_gzb : unsigned(12 downto 0) := (others => '0');  -- what one of the largest grid lacks, class a, b
    signal s_bk   : std_logic := '0';                                -- which bank of the written tables is shown
    type t_dla is array (0 to 7) of std_logic_vector(4 downto 0);
    signal s_dla  : t_dla;
    signal s_dl0, s_dl1 : std_logic_vector(14 downto 0) := (others => '1');   -- the built-in light of the grids: 5 bits each (grids 0 .. 2, 3 .. 5; the largest has all of it)
    signal s_sp   : unsigned(12 downto 0) := (others => '0');
    constant s_dn : unsigned(6 downto 0) := to_unsigned(51, 7);        -- four places of five hold a flower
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
                    s_cls <= "100"; s_wm1 <= to_unsigned(719, 11);
                when 4 =>                                                          -- 480p
                    s_cls <= "011"; s_wm1 <= to_unsigned(719, 11);
                when 8 =>                                                          -- 576i
                    s_cls <= "110"; s_wm1 <= to_unsigned(719, 11);
                when 12 =>                                                         -- 576p
                    s_cls <= "101"; s_wm1 <= to_unsigned(719, 11);
                when 5 | 6 | 14 =>                                                 -- 720p
                    s_cls <= "010"; s_wm1 <= to_unsigned(1279, 11);
                when 1 | 2 | 10 =>                                                 -- 1080i
                    s_cls <= "001"; s_wm1 <= to_unsigned(1919, 11);
                when others =>                                                     -- 1080p
                    s_cls <= "000"; s_wm1 <= to_unsigned(1919, 11);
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
    -- The view. A line: W steps of (q_dx, q_dy), the first in the clock in which pixel 0 is at t5.
    -- After the line a list of 16 words from the processor's memory is added (a line down, the line's width back), and after the
    -- processor's "go" the adders are cleared and the field's list is added: so no place has to be kept but the one the adders hold.
    -- A list's words: x in 0 .. 7, y in 8 .. 15; even ones are added to bits 15 .. 0, odd ones to bits 30 .. 16.
    ---------------------------------------------------------------------------
    c_hold <= l_req;
    l_rd   <= c_gr;
    l_adr  <= "1111" & (not l_fl) & l_k;

    p_view : process(clk)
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

            -- the lists
            a_clr <= w_go;
            if w_go = '1' then
                l_req <= '1';
                l_fl  <= '1';
            elsif a_end = '1' then
                l_req <= '1';
                l_fl  <= '0';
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

            -- what the adders take in the clock after next: a list's word (11; 00 = the other half of it), or the step (01)
            if l_rd = '1' then
                a_sl <= (others => not l_k(0));
                a_sh <= (others => l_k(0));
            else
                a_sl <= "01";
                a_sh <= "01";
            end if;

            case a_sl is
                when "01"   => x_op(15 downto 0) <= unsigned(q_dx(15 downto 0));
                               y_op(15 downto 0) <= unsigned(q_dy(15 downto 0));
                when "11"   => x_op(15 downto 0) <= unsigned(s_pmq);
                               y_op(15 downto 0) <= unsigned(s_pmq);
                when others => x_op(15 downto 0) <= (others => '0');
                               y_op(15 downto 0) <= (others => '0');
            end case;
            case a_sh is
                when "01"   => x_op(30 downto 16) <= (others => q_dx(16));
                               y_op(30 downto 16) <= (others => q_dy(16));
                when "11"   => x_op(30 downto 16) <= unsigned(s_pmq(14 downto 0));
                               y_op(30 downto 16) <= unsigned(s_pmq(14 downto 0));
                when others => x_op(30 downto 16) <= (others => '0');
                               y_op(30 downto 16) <= (others => '0');
            end case;

            if a_clr = '1' then
                xa <= (others => '0');
            elsif a_run = '1' or a_ex = '1' then
                xa <= xa + x_op;
            end if;
            if a_clr = '1' then
                ya <= (others => '0');
            elsif a_run = '1' or a_ey = '1' then
                ya <= ya + y_op;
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
                if v_e < shift_right(resize(s_ttr(k mod 2) & '0', 15), 10 - k) then
                    h_a(k) <= '1';
                end if;
                if v_e < shift_right(resize(s_ttr(2 + k mod 2) & '0', 15), 10 - k) then
                    h_b(k) <= '1';
                end if;
            end loop;
            v_e := resize(q_s(0)(4), 15) + resize(q_s(1)(4), 15);
            h_a(4)  <= '0';
            h_b(4)  <= '0';
            if v_e < resize(s_tsa, 15) then
                h_a(4) <= '1';
            end if;
            if v_e < resize(s_tsb, 15) then
                h_b(4) <= '1';
            end if;
            v_e := resize(q_s(0)(10), 15) + resize(q_s(1)(10), 15);
            h_a(10) <= '0';
            h_b(10) <= '0';
            if v_e < resize(s_tza & '0', 15) then
                h_a(10) <= '1';
            end if;
            if v_e < resize(s_tzb & '0', 15) then
                h_b(10) <= '1';
            end if;
            h_a1 <= h_a; h_a2 <= h_a1; h_a3 <= h_a2;
            h_b1 <= h_b; h_b2 <= h_b1; h_b3 <= h_b2;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Seven hashes. The cell's number: 8 bits an axis, rounded (the flowers sit on the corners); the grid's number (s_al = octaves travelled
    -- + L, 4 bits) is the key. The place waits three stages, so that the hash's last round meets the disc tests: t9 key and first round,
    -- t10, t11 the hash in full (h_c) and: a flower is there (four cells of five), and its disc holds the pixel (s_hit).
    ---------------------------------------------------------------------------
    p_hash : process(clk)
        variable v_ix, v_iy : unsigned(7 downto 0);
        variable v_c : unsigned(15 downto 0);
        variable v_a, v_b, v_p : std_logic;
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
            end loop;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The flowers of a pixel, t12: of the discs that hold the pixel the largest goes to the first pipeline (0), the next to the second (1):
    -- their hashes, how far their cells are from the smallest (r_sh), whether there is one at all. Where three or more discs hold the
    -- pixel (r_t), the second pipeline works out the second flower on one colour of a checkerboard of pixels and the third on the other;
    -- p_sel takes the missing one from the pixel to the left. The place inside the cells arrives from its ring.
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
            r_fl(0) <= not v_n0;
            r_fl(1) <= not v_n0 and not v_n1;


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
    --   t22  the flower's log radius: its tribe's (s_lrr), less what a sprout or one of the largest lacks; its grid (d_lv)
    --   t23  u_th1 the angle with the flower's own turn (Rotation: s_sp; the small class twice as far, every other ramp backwards);
    --        the depth below the flower's edge goes into a chain of flip-flops (r_rq, out at t27)
    --   t24  angle x petals a whorl; t25 the place across a petal (e_ph, 8192 = a petal); t26 .. t28 the outline's depth there for
    --        the even whorls (r_pfe) and the odd ones (r_pfo): tables of 64 points across a whole petal, with a step to the next
    --        point, written by the processor (the odd ones' half petal on, their slide and both kinds' lean are in the table);
    --        + how far the tips lie inside the edge (the odd ones a whorl's spacing more)
    --   t29  e_p the depth below that outline = the place in the lattice of whorls. 0 or more for one of the two kinds: a petal covers
    --        the pixel
    ---------------------------------------------------------------------------
    g_fr : for c in 0 to 1 generate
        signal r_lgx, r_lgy : t_r16 := C_LG;                               -- 512 log2(1 + i / 256)
        signal r_an  : t_r16 := C_AN;                                      -- angle
        signal r_co  : t_r16 := C_CO;                                      -- radius - longer side
        signal r_pfe : t_r16 := C_PFE;                                     -- petal outlines: even whorls,
        signal r_pfo : t_r16 := C_PFO;                                     -- odd whorls (written by the processor, two banks)
        signal r_st  : t_r16 := C_ST;                                      -- designs
        signal r_ra  : t_r16 := (others => (others => '0'));               -- what the hash says, t13 -> t21
        type t_rq is array (0 to 3) of std_logic_vector(15 downto 0);
        signal r_rq  : t_rq := (others => (others => '0'));                -- depth below the edge, whorl spacing, t22 -> t27
        attribute no_rw_check of r_ra : signal is true;
        attribute no_rw_check of r_st : signal is true;
        attribute no_rw_check of r_pfe : signal is true;
        attribute no_rw_check of r_pfo : signal is true;
        signal s_lgxq, s_lgyq, s_anq, s_coq, s_pfeq, s_pfoq, s_stq, s_raq, s_rqq : std_logic_vector(15 downto 0) := (others => '0');
        signal s_lgq  : t_v16x2;

        signal n_lx, n_ly : signed(10 downto 0) := (others => '0');
        signal n_d    : unsigned(15 downto 0) := (others => '0');
        signal n_cls, n_l0 : std_logic := '0';
        signal n_sh   : unsigned(2 downto 0) := "000";
        signal a_lr   : unsigned(12 downto 0) := (others => '0');
        type t_lvq is array (22 to 29) of unsigned(2 downto 0);
        signal d_lv   : t_lvq := (others => "000");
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
        signal a_q0, a_l0 : std_logic := '0';

        signal d_n    : unsigned(4 downto 0) := (others => '0');
        type t_sh2 is array (23 to 25) of std_logic_vector(2 downto 0);
        signal d_sh   : t_sh2 := (others => "000");

        signal e_m0, e_ph : unsigned(12 downto 0) := (others => '0');
        signal e_m1   : unsigned(9 downto 0) := (others => '0');
        signal e_pa   : t_u8x2;
        signal e_fr, e_fr1 : unsigned(4 downto 0) := (others => '0');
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
                n_sh  <= r_sh(c);
                if c = 0 then
                    n_l0 <= '0';
                else
                    n_l0 <= r_t;                                          -- the second pipeline carries "three or more" in this place
                end if;
            end if;
        end process;

        -- into the ring: kind (2), ramp (3: six petal ramps), the flower's turn in eighths with the quarter the place is in already added (3),
        -- that quarter's low bit, the grid (3: 0 the smallest), class, and in the second pipeline "three or more"
        p_wa : process(n_d, n_lx, n_ly, n_cls, n_sh, n_l0)
            variable v_q0 : std_logic;
            variable v_rot : unsigned(2 downto 0);
            variable v_cd  : std_logic_vector(2 downto 0);
        begin
            v_q0  := n_lx(10) xor n_ly(10);
            v_rot := n_d(6 downto 4) + unsigned(std_logic_vector'(n_ly(10) & v_q0 & '0'));
            v_cd  := std_logic_vector(n_d(13 downto 11));
            if v_cd(2 downto 1) = "11" then
                v_cd := "00" & v_cd(0);
            end if;
            n_wa <= "00" & std_logic_vector(n_d(1 downto 0)) & v_cd & std_logic_vector(v_rot) & v_q0 & std_logic_vector(n_sh) & n_cls & n_l0;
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
                if w_st = '1' then
                    r_st(to_integer(unsigned(c_xr))) <= std_logic_vector(c_a(15 downto 0));
                end if;
                -- the tribe: class & the grid's own number odd (s_e = how many octaves the view has travelled); the kind
                s_stq <= r_st(to_integer(unsigned(std_logic_vector'(s_bk & "000" & s_raq(1) & (s_raq(2) xor s_e(0)) & s_raq(13 downto 12)))));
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
            variable v_lr, v_ld : unsigned(12 downto 0);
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
                -- t22: slope x place in the step
                u_pa  <= f_mulu(unsigned(u_an(5 downto 0)), u_fa2);
                u_av  <= unsigned(u_an(15 downto 6));
                u_pc  <= f_mulu(unsigned(u_co(4 downto 0)), u_fa2(2 downto 0));
                u_cv  <= unsigned(u_co(15 downto 7));
                u_z1c <= u_z1b;
                u_sw3 <= u_sw2;
                u_lh4  <= u_lh2;
                a_code <= s_raq(11 downto 9);
                a_q0   <= s_raq(5);
                a_l0   <= s_raq(0);
                -- the flower's log radius: its tribe's, less what a sprout (grid 0) or one of the largest (grid 6, first pipeline) lacks
                v_lr := s_lrr(to_integer(unsigned(std_logic_vector'(s_raq(1) & (s_raq(2) xor s_e(0)))))) & '0';
                v_ld := (others => '0');
                if s_raq(4 downto 2) = "000" then
                    v_ld := resize(s_gs, 13);
                elsif c = 0 and s_raq(4 downto 3) = "11" then
                    if s_raq(1) = '1' then
                        v_ld := s_gzb;
                    else
                        v_ld := s_gza;
                    end if;
                end if;
                a_lr <= v_lr - v_ld;
                d_lv(22) <= unsigned(s_raq(4 downto 2));
                for i in 23 to 29 loop
                    d_lv(i) <= d_lv(i - 1);
                end loop;
                -- the flower's own turn: an eighth of a turn x the hash, + the spin: the small class twice as fast, every other ramp
                -- backwards
                v_s := s_sp;
                if s_raq(1) = '1' then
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
                v_k := a_lr;
                v_cor := (others => '0');
                if u_z1c = '1' then
                    v_cor := u_cv - u_pc(7 downto 5);
                end if;
                v_q := signed('0' & v_k) - signed('0' & u_lh4) - signed(resize(v_cor, 14));
                r_rq(0) <= std_logic_vector(v_q) & s_stq(7 downto 6);
                r_rq(1) <= r_rq(0);
                r_rq(2) <= r_rq(1);
                r_rq(3) <= r_rq(2);
                s_rqq   <= r_rq(3);
            end if;
        end process;

        -----------------------------------------------------------------------
        -- Petals
        -----------------------------------------------------------------------
        -- the outline tables: bank, which of the two pairs the design takes, 64 points across a whole petal
        e_pa(0) <= unsigned(std_logic_vector'(s_bk & d_sh(25)(0))) & e_ph(12 downto 7);
        e_pa(1) <= e_pa(0);

        p_rpfe : process(clk)
        begin
            if rising_edge(clk) then
                if w_pf0 = '1' then
                    r_pfe(to_integer(unsigned(c_xr))) <= std_logic_vector(c_a(14 downto 6)) & q_v;
                end if;
                s_pfeq <= r_pfe(to_integer(e_pa(0)));
            end if;
        end process;
        p_rpfo : process(clk)
        begin
            if rising_edge(clk) then
                if w_pf1 = '1' then
                    r_pfo(to_integer(unsigned(c_xr))) <= std_logic_vector(c_a(14 downto 6)) & q_v;
                end if;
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
                -- t26: the place between two of the table's points
                e_fr <= e_ph(6 downto 2);
                -- t27
                e_pf(0) <= s_pfeq;
                e_pf(1) <= s_pfoq;
                e_fr1   <= e_fr;
                -- t28: slope x place; the tips lie 1/32 octave inside the edge, the odd whorls' a spacing more (1/8 .. 1 octave)
                for p in 0 to 1 loop
                    v_g := e_fr1;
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

        -- does it cover the pixel: a petal of either kind
        fx_cv(c) <= not e_p(0)(14) or not e_p(1)(14);

        fx_p(c)  <= e_p;
        fx_dc(c) <= e_dc29;
        fx_lv(c) <= d_lv(29);
        fx_lw(c) <= s_stq(5 downto 2) & s_stq(0) & a_code;
        g_kd : if c = 1 generate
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
        variable v_z, v_7, v_o : std_logic;
        variable v_wh : unsigned(4 downto 0);
        variable v_own, v_prv : std_logic;
    begin
        if rising_edge(clk) then
            -- t30. Where three discs or more hold the pixel, the second pipeline has worked out the second flower on one colour of the
            -- checkerboard and the third on the other; the pixel before has the other one. The second flower goes before the third
            y_p  <= fx_p(1);
            y_dc <= fx_dc(1);
            y_cv <= fx_cv(1);
            y_lv <= fx_lv(1);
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
                x_w    <= unsigned(s_lrq(7 downto 4));
                x_two  <= s_lrq(3);
                x_code <= s_lrq(2 downto 0);
                x_lv   <= fx_lv(0);
            elsif v_prv = '1' then
                x_p    <= y_p;
                x_dc   <= y_dc;
                x_w    <= unsigned(y_lw(7 downto 4));
                x_two  <= y_lw(3);
                x_code <= y_lw(2 downto 0);
                x_lv   <= y_lv;
            else
                x_p    <= fx_p(1);
                x_dc   <= fx_dc(1);
                x_w    <= unsigned(s_lrq(15 downto 12));
                x_two  <= s_lrq(11);
                x_code <= s_lrq(10 downto 8);
                x_lv   <= fx_lv(1);
            end if;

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
                h_tf <= v_tf(1); h_rim <= v_rm(1); h_sh <= v_sh(0); h_heart <= v_ht(1); h_k2 <= v_k2(1);
            else
                h_tf <= v_tf(0); h_rim <= v_rm(0); h_sh <= v_sh(1); h_heart <= v_ht(0); h_k2 <= v_k2(0);
            end if;
            h_odd  <= v_o;
            h_cov  <= x_cov;
            h_two  <= x_two;
            h_code <= x_code;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Shade and colour. t32: the shade runs from the petal's edge (31) to where the next whorl covers it, inner whorls start deeper; the
    -- ramp: one of six for petals (every other whorl the next one where the design has two colours), the heart's. Bayer between the
    -- palette's eight shades.
    -- t33 palette; the light of the place.
    ---------------------------------------------------------------------------
    p_ipa : process(i_sh5, i_ramp, s_x, b_y, s_bk)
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
        i_pa <= s_bk & '0' & i_ramp & v_i;
    end process;

    p_rpl : process(clk)
    begin
        if rising_edge(clk) then
            if w_pl = '1' then
                r_pl(to_integer(unsigned(c_xr))) <= std_logic_vector(c_a(5 downto 0)) & q_u & q_v(4 downto 0);
            end if;
            s_plq <= r_pl(to_integer(i_pa));
        end if;
    end process;

    p_shd : process(clk)
        variable v_adj : unsigned(1 downto 0);
        variable v_d   : unsigned(3 downto 0);
        variable v_s5  : unsigned(4 downto 0);
        variable v_rp, v_shd : unsigned(2 downto 0);
        variable v_lc  : std_logic_vector(1 downto 0);
    begin
        if rising_edge(clk) then
            -- t32
            if h_heart = '1' then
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
            if h_heart = '1' then
                v_rp := "110";
            elsif h_two = '1' and h_odd = '1' then
                if h_code = "101" then
                    v_rp := "000";
                else
                    v_rp := unsigned(h_code) + 1;
                end if;
            end if;

            v_lc := "00";
            if h_rim = '1' then
                v_lc := "01";
            end if;
            v_shd := h_sh;

            if h_cov = '0' then                                           -- no flower: the ground
                v_rp  := "111";
                v_lc  := "11";
                v_s5  := "00000";
                v_shd := "000";
            end if;
            i_sh5  <= v_s5;
            i_ramp <= v_rp;
            i_lc   <= v_lc;
            i_shd  <= v_shd;
            -- t33
            i_gl <= f_gl(i_lc & std_logic_vector(i_shd));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Light on the garden, t30 .. t33, down to a sixth with K6 at 100 %. Video: the camera's light at the pixel, full from a little
    -- over half the range up, at black a sixth. Osc: the built-in light of the grid the pixel's flower is on (s_dl*, from the
    -- processor): the smaller the flowers, the darker, so the garden has depth; the ground keeps its own colour.
    -- The flowers' outlines are never touched by it. t34: the place's light x this light; t35: x colour; t36: Invert.
    ---------------------------------------------------------------------------
    p_lit : process(clk)
        variable v_g : unsigned(12 downto 0);
        variable v_y : unsigned(9 downto 0);
        variable v_u, v_v : signed(9 downto 0);
        variable v_d5 : unsigned(4 downto 0);
        variable v_d4 : unsigned(3 downto 0);
        type t_dk is array (0 to 15) of natural;                         -- darkness of the sixteen steps of built-in light: even ratios,
        constant C_DK : t_dk := (63, 61, 59, 57, 55, 53, 50, 46, 43, 39, 34, 29, 23, 16, 9, 0);   -- 13 % a step, a sixth at the darkest
    begin
        if rising_edge(clk) then
            g_y  <= unsigned(s_lvq(12 downto 3));                         -- t30
            if s_sw(4) = '0' then                                         -- t31
                g_dk <= f_dark(g_y);
            elsif x_cov = '1' then
                -- the built-in light: the smaller the flower's grid, the darker; 16 steps, and half a step on every other pixel of a line
                v_d5 := unsigned(s_dla(to_integer(x_lv)));
                if v_d5(0) = '1' and s_wp(0) = '1' and v_d5(4 downto 1) /= "1111" then
                    v_d4 := v_d5(4 downto 1) + 1;
                else
                    v_d4 := v_d5(4 downto 1);
                end if;
                g_dk <= to_unsigned(C_DK(to_integer(v_d4)), 6);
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
                r_pd(to_integer(c_ad)) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_pmq <= r_pd(to_integer(c_ra));
            s_pgq <= r_pm(to_integer(c_pc));
        end if;
    end process;

    c_ad(8 downto 5) <= unsigned(c_ir(8 downto 5));
    c_ad(4 downto 2) <= unsigned(c_ir(4 downto 2) or (c_xr(4 downto 2) and (4 downto 2 => c_ir(11) and c_ir(10))));
    c_ad(1) <= c_ir(1) or (c_ir(11) and c_xr(1));
    c_ad(0) <= c_ir(0) or (c_ir(10) and c_xr(0));
    c_ng    <= c_ir(13) and not c_ir(15) and not c_ir(14);                -- sub
    c_gr    <= c_hold when c_ph = 0 else '0';
    c_ra    <= l_adr when c_gr = '1' else c_ad;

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
                when 12     => c_in <= s_sw(1) & "000000000000000";
                when 13     => c_in <= s_kyq;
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
                        c_ir <= s_pgq;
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
    w_tb  <= c_ow and c_ir(8) and c_ir(1);
    w_dx  <= c_ow and c_ir(8) and c_ir(0);
    w_pf0 <= c_ow and c_ir(7) and c_ir(4);
    w_pf1 <= c_ow and c_ir(7) and c_ir(3);
    w_st  <= c_ow and c_ir(7) and c_ir(2);
    w_pl  <= c_ow and c_ir(7) and c_ir(1);
    w_d0  <= c_ow and c_ir(7) and c_ir(0);
    w_d1  <= c_ow and c_ir(6) and c_ir(4);
    w_sp  <= c_ow and c_ir(6) and c_ir(3);
    w_ee  <= c_ow and c_ir(6) and c_ir(1);
    w_bk  <= c_ow and c_ir(6) and c_ir(0);
    w_kg  <= c_ow and c_ir(5) and c_ir(2);
    w_cu  <= c_ow and c_ir(6) and c_ir(2);
    w_cv  <= c_ow and c_ir(5) and c_ir(4);

    g_dla : for i in 0 to 2 generate
        s_dla(i)     <= s_dl0(5 * i + 4 downto 5 * i);
        s_dla(3 + i) <= s_dl1(5 * i + 4 downto 5 * i);
    end generate;
    s_dla(6) <= "11111";
    s_dla(7) <= "11111";

    -- the processor's own table, read at the index register: the word is there for the instruction after "st >x"
    p_rky : process(clk)
    begin
        if rising_edge(clk) then
            s_kyq <= r_ky(to_integer(unsigned(c_xr)));
        end if;
    end process;

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x   = '1' then c_xr  <= std_logic_vector(c_a(7 downto 0)); end if;
            if w_dx  = '1' then q_dx  <= c_a; end if;
            if w_dy  = '1' then q_dy  <= c_a; end if;
            if w_sp  = '1' then s_sp  <= unsigned(c_a(12 downto 0)); end if;
            if w_ee  = '1' then s_e   <= unsigned(c_a(3 downto 0)); end if;
            if w_kg  = '1' then s_kg  <= unsigned(c_a(5 downto 0)); end if;
            if w_bk  = '1' then s_bk  <= c_a(0); end if;
            if w_cu  = '1' then q_u   <= std_logic_vector(c_a(4 downto 0)); end if;
            if w_cv  = '1' then q_v   <= std_logic_vector(c_a(6 downto 0)); end if;
            if w_d0  = '1' then s_dl0 <= std_logic_vector(c_a(14 downto 0)); end if;
            if w_d1  = '1' then s_dl1 <= std_logic_vector(c_a(14 downto 0)); end if;
            -- the tribes' numbers, picked by the index register
            if w_tb = '1' then
                case to_integer(unsigned(c_xr(3 downto 0))) is
                    when 0 | 1 | 2 | 3   => s_ttr(to_integer(unsigned(c_xr(1 downto 0)))) <= unsigned(c_a(12 downto 1));
                    when 4               => s_tsa <= unsigned(c_a(8 downto 0));
                    when 5               => s_tsb <= unsigned(c_a(8 downto 0));
                    when 6               => s_tza <= unsigned(c_a(12 downto 1));
                    when 7               => s_tzb <= unsigned(c_a(12 downto 1));
                    when 8 | 9 | 10 | 11 => s_lrr(to_integer(unsigned(c_xr(1 downto 0)))) <= unsigned(c_a(12 downto 1));
                    when 12              => s_gs  <= unsigned(c_a(11 downto 0));
                    when 13              => s_gza <= unsigned(c_a(12 downto 0));
                    when 14              => s_gzb <= unsigned(c_a(12 downto 0));
                    when others          => null;
                end case;
            end if;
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
