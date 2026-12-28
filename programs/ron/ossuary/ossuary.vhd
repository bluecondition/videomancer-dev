-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Ossuary
-- Author:              czartroniks
--
-- Anthesis's endless garden with other petals: small skulls stand where the round petals were, bones of three sizes where the long ones
-- were, and a face looks out of the middle of many flowers. Flowers of six sizes lie on six grids, each grid half as wide as the one
-- before; every flower is cut out along its own petals, and the view dives into the garden without end. No knob is a speed, each is a state:
--   Growth (P12)    the four tribes of flowers grow one after the other, from buds to full size, and the garden swells with them to twice
--                   its size
--   Rotation (K1)   every flower turns, once round over the knob, so its end is its beginning; neighbours in colour turn against each other
--   Bones (K2)      all skulls (0 %) .. skulls and bones .. all bones (100 %): a whorl walks along a family of things, a skull, a stout
--                   bone, a long one, a thin one, and between two of them every edge lies between theirs
--   Jaw (K3)        the skulls and the faces open their mouths; a bone grows a joint in its middle
--   Palette (K4)    a circle: from old bone to the painted skulls of a day of the dead (half way) and back, while all colours turn once
--                   round the wheel
--   Density (K5)    how many of the garden's places hold a flower: an eighth of them to all
--   Camera (K6)     Video: the camera lights the garden. Osc: the smaller a flower's grid, the darker it is (depth)
--
-- WHAT A PETAL IS. A petal's place is a wedge between two rays. Across it the angle is folded round its middle: x = 0 .. 511. Along it the
-- log of the radius is cut into 64 rows a period. For every row a table says how wide the thing is there (H, 9 bits, with the step to the
-- next row), so H - x > 0 is "inside", and H - x is also how far inside, which gives the round light, the shadows on what lies below, and
-- the edge itself. A second table (r_fo) has the skull's dark places the same way: half their width in every row, round a middle that is
-- the eye's or the skull's own. The skull's soft light is a small painted picture (r_mp, 16 x 32, looked up with a dither). The same
-- three tables, with their rows round the flower's middle, make the face. All of it comes from .ossuary_work/shapes3.py: other things in
-- the place of skulls and bones are other tables, not another circuit.
-- The widths are written anew in every field by a small processor, from the knobs, into the bank that is not shown.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t1, g_avid = t2
--   p_in      input latch, source, field start s_fld, counters
--   p_view    xa, ya = the place in the garden (30 bits: 7 of the largest grid's cell, 23 below) of the pixel at t5. One adder an axis: a step
--             a pixel; between lines and at the field's start it adds lists of words from the processor's memory
--   p_sq      the square of the place inside the cell, for all six grids at once: nested squares of the low 4, 5 .. 11 bits; against
--             the square of the tribe's radius (s_ttr; sprouts s_ts*, the largest grid s_tz*)
--   p_hash    six hashes of six cells: is there a flower (Density: its lot of sixteen), of which class; the hash is kept in full
--   p_win     the largest flowers whose discs hold the pixel: the first (0), and for the second pipeline (1) the one behind it or, on
--             every other pixel where three overlap, the third
--   g_fr      one flower, built twice (c = 0, 1): the place seen from its middle, log radius and angle (two logarithms from a table, their
--             difference -> angle and radius from tables), its tribe's log radius (s_lrr) and kind (f_kind), the wedge and the row, the
--             widths of both whorls there (r_ha, r_hb, written), which of them covers the pixel
--   p_sel     the first flower where it covers the pixel, else the second, else the third (one of the two from the pixel to the left),
--             with the shadow of the first
--   p_thg     the thing the pixel is on: the jaw put back, dark places, teeth, painted or round light
--   p_ipa     Bayer between the palette's eight shades (r_pl, written)
--   p_lit     the camera's light at the pixel, or the built-in light of the flower's grid (s_dl*), by K6; colour x light; Invert
--   p_cpu     a tiny processor for everything that happens once a field: the view, the tribes' sizes, the widths, the colours. Its program
--             is in this file, in the lines that start with "--|"; the tables r_pm (program) and r_pd (numbers) below them are made
--             from those lines (.ossuary_work/tools/cpu_an.py). It also has a table of its own to read, r_ky: the family of things
--   p_out     luma x 11/16 of the range, [1 2 1] on Y, U and V; at the HD timings U and V are smoothed on to
--             [1 2 2 2 2 2 2 2 1] / 16; blanking gate, U / V swapped for the hardware
--
-- "tN" = a register that holds a pixel N + 2 clocks after data_in carried it.
--   t5  xa, ya               t6 .. t10 squares, tests; t9, t10 hashes          t11 s_hit, h_c        t12 the flowers (r_*)
--   t13 the place in the cell, the hash's fourth round       t14 its size an axis      t15 .. t18 logarithms      t19 their difference
--   t20 .. t22 angle and radius from the tables              t23 u_th1 the angle with Rotation, q_1 the depth below the edge
--   t24, t25 angle x petals  t26 is it the face's place      t27 across (m_x), row (m_rf)            t28 widths    t30 m_za, m_zb
--   t31 the whorl on top (fx_*)      t32 the flower chosen (x_*)       t33 the place along the thing (j_t)         t34 its dark places' table
--   t36 how far inside a dark place (m_fs)       t38 shade, light, ramp              t39 palette       t40 colour
--   C_E = t42  s_ey, s_eu, s_ev        C_E + 8 = data_out
-- The tables between "-- [[[" and "-- ]]]" and the processor's program are put in by .ossuary_work/build.py (the program's text is
-- .ossuary_work/prog.s; the written block RAMs' first contents are what the program writes at the Init settings).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture ossuary of program_top is

    constant C_E   : natural := 42;            -- the picture's last stage
    constant C_LAT : natural := C_E + 8;       -- data_out. data_in is t = -2, so the delay is 52 clocks (TOML: processing_delay_clks; a multiple of 4)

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
        variable r : unsigned(13 downto 0);
    begin
        r     := (others => '0');
        r(6)  := al(0); r(11) := al(0);
        r(4)  := al(1); r(12) := al(1);
        r(0)  := al(2); r(7)  := al(2); r(9) := al(2);
        r(1)  := al(3); r(5)  := al(3); r(8) := al(3); r(13) := al(3);
        return r;
    end function;

    -- one round of the hash
    function f_rnd(v : unsigned(13 downto 0); ra, rb : natural) return unsigned is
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

    -- the light of a place, 63 = full: plain, a line between two teeth, a dark hole, the hollow behind the face x the shadow of what lies
    -- above (8 steps)
    function f_gl(c : std_logic_vector(4 downto 0)) return unsigned is
        type t_t is array (0 to 31) of unsigned(5 downto 0);
        type t_i is array (0 to 7) of natural;
        constant S : t_i := (22, 29, 36, 43, 49, 54, 59, 64);
        variable r : t_t;
    begin
        for i in 0 to 7 loop
            r(i)      := to_unsigned((63 * S(i)) / 64, 6);
            r(8 + i)  := to_unsigned((27 * S(i)) / 64, 6);
            r(16 + i) := to_unsigned((11 * S(i)) / 64, 6);
            r(24 + i) := to_unsigned((40 * S(i)) / 64, 6);
        end loop;
        return r(to_integer(unsigned(c)));
    end function;

    -- the 16 kinds of flower (class, the grid's number odd, two bits of the hash): petals a whorl (5 bits), a period of two octaves,
    -- where the face's place begins (4, quarters of an octave; 15: none), odd whorls too, the face's place has its points where the
    -- petals are, two colours
    subtype t_kind is std_logic_vector(12 downto 0);
    function f_kind(k : std_logic_vector(3 downto 0)) return t_kind is
    begin
        case k is
            -- [[[ kd
            when "0000" => return "0101010101000";
            when "0001" => return "0100111111101";
            when "0010" => return "0110011001111";
            when "0011" => return "1001000101111";
            when "0100" => return "0101110101000";
            when "0101" => return "1000000110100";
            when "0110" => return "1010001111100";
            when "0111" => return "1011000011000";
            when "1000" => return "0110010101000";
            when "1001" => return "0101011111100";
            when "1010" => return "1000000101111";
            when "1011" => return "0100111001111";
            when "1100" => return "0111010101000";
            when "1101" => return "0101111001111";
            when "1110" => return "1001000111101";
            when others => return "0110011111101";
            -- ]]] kd
        end case;
    end function;

    -- how near a place is to the edge of the thing above it (v = the place inside that edge, below 0 outside): 0 at it .. 7 far
    function f_near(v : signed(10 downto 0)) return unsigned is
    begin
        if v(10) = '0' then
            return "000";
        elsif v(9 downto 6) /= "1111" then
            return "111";
        end if;
        return unsigned(not v(5 downto 3));
    end function;

    function f_min(a, b : unsigned(2 downto 0)) return unsigned is
    begin
        if a < b then
            return a;
        end if;
        return b;
    end function;

    -- a round thing's light by how far a place is inside its edge
    function f_dome(z : unsigned(3 downto 0)) return unsigned is
    begin
        case to_integer(z) is
            when 0      => return "0000";
            when 1      => return "0100";
            when 2      => return "0111";
            when 3      => return "1001";
            when 4      => return "1011";
            when 5      => return "1100";
            when 6      => return "1101";
            when 7      => return "1110";
            when others => return "1111";
        end case;
    end function;

    -- the hollow behind the face: darker inwards
    function f_holl(n : unsigned(3 downto 0)) return unsigned is
    begin
        if n > 8 then
            return "0010";
        end if;
        return to_unsigned(10, 4) - n;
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
    constant C_HA : t_r16 := (
        -- [[[ ha
        x"2D1B", x"6212", x"860B", x"9C0A", x"AF06", x"BB06", x"C603", x"CC03", x"D102", x"D401", x"D67F", x"D400", x"D37F", x"D102", x"D505", x"DF06",
        x"EA03", x"F07E", x"EC7B", x"E27A", x"D67D", x"D000", x"CF02", x"D202", x"D502", x"D801", x"DA01", x"DC01", x"DD00", x"DC7F", x"D97E", x"D47D",
        x"CD7D", x"C67C", x"BE7C", x"B57C", x"AC7B", x"A27B", x"9779", x"8877", x"766B", x"4C7E", x"487B", x"3E03", x"4304", x"4B00", x"4B7C", x"437E",
        x"3E05", x"4802", x"4C7E", x"487B", x"3E03", x"4304", x"4B00", x"4B7C", x"437E", x"3E05", x"4802", x"4C7E", x"487B", x"3E03", x"4304", x"4B00",
        x"4188", x"5081", x"51FE", x"4DFC", x"45FC", x"3EFC", x"37FE", x"33FE", x"2FFE", x"2CFF", x"2A80", x"29FF", x"2880", x"2880", x"2880", x"2880",
        x"2880", x"2880", x"2880", x"2880", x"2880", x"2880", x"2880", x"2880", x"2880", x"2880", x"2881", x"2980", x"2980", x"2980", x"2981", x"2A80",
        x"2A80", x"2A81", x"2B80", x"2B80", x"2B81", x"2C80", x"2C80", x"2C81", x"2D80", x"2D80", x"2D81", x"2E80", x"2E81", x"2F80", x"2F80", x"2F81",
        x"3081", x"3281", x"3482", x"3782", x"3A82", x"3E82", x"4283", x"4783", x"4C83", x"5283", x"5884", x"5F80", x"5F80", x"5F80", x"5FFE", x"5B80",
        x"2D1B", x"6212", x"860B", x"9C0A", x"AF06", x"BB06", x"C603", x"CC03", x"D102", x"D401", x"D67F", x"D400", x"D37F", x"D102", x"D505", x"DF06",
        x"EA03", x"F07E", x"EC7B", x"E27A", x"D67D", x"D000", x"CF02", x"D202", x"D502", x"D801", x"DA01", x"DC01", x"DD00", x"DC7F", x"D97E", x"D47D",
        x"CD7D", x"C67C", x"BE7C", x"B57C", x"AC7B", x"A27B", x"9779", x"8877", x"766B", x"4C7E", x"487B", x"3E03", x"4304", x"4B00", x"4B7C", x"437E",
        x"3E05", x"4802", x"4C7E", x"487B", x"3E03", x"4304", x"4B00", x"4B7C", x"437E", x"3E05", x"4802", x"4C7E", x"487B", x"3E03", x"4304", x"4B00",
        x"4188", x"5081", x"51FE", x"4DFC", x"45FC", x"3EFC", x"37FE", x"33FE", x"2FFE", x"2CFF", x"2A80", x"29FF", x"2880", x"2880", x"2880", x"2880",
        x"2880", x"2880", x"2880", x"2880", x"2880", x"2880", x"2880", x"2880", x"2880", x"2880", x"2881", x"2980", x"2980", x"2980", x"2981", x"2A80",
        x"2A80", x"2A81", x"2B80", x"2B80", x"2B81", x"2C80", x"2C80", x"2C81", x"2D80", x"2D80", x"2D81", x"2E80", x"2E81", x"2F80", x"2F80", x"2F81",
        x"3081", x"3281", x"3482", x"3782", x"3A82", x"3E82", x"4283", x"4783", x"4C83", x"5283", x"5884", x"5F80", x"5F80", x"5F80", x"5FFE", x"5B80"
        -- ]]] ha
    );
    constant C_HB : t_r16 := (
        -- [[[ hb
        x"4188", x"5081", x"51FE", x"4DFC", x"45FC", x"3EFC", x"37FE", x"33FE", x"2FFE", x"2CFF", x"2A80", x"29FF", x"2880", x"2880", x"2880", x"2880",
        x"2880", x"2880", x"2880", x"2880", x"2880", x"2880", x"2880", x"2880", x"2880", x"2880", x"2881", x"2980", x"2980", x"2980", x"2981", x"2A80",
        x"2A80", x"2A81", x"2B80", x"2B80", x"2B81", x"2C80", x"2C80", x"2C81", x"2D80", x"2D80", x"2D81", x"2E80", x"2E81", x"2F80", x"2F80", x"2F81",
        x"3081", x"3281", x"3482", x"3782", x"3A82", x"3E82", x"4283", x"4783", x"4C83", x"5283", x"5884", x"5F80", x"5F80", x"5F80", x"5FFE", x"5B80",
        x"2D1B", x"6212", x"860B", x"9C0A", x"AF06", x"BB06", x"C603", x"CC03", x"D102", x"D401", x"D67F", x"D400", x"D37F", x"D102", x"D505", x"DF06",
        x"EA03", x"F07E", x"EC7B", x"E27A", x"D67D", x"D000", x"CF02", x"D202", x"D502", x"D801", x"DA01", x"DC01", x"DD00", x"DC7F", x"D97E", x"D47D",
        x"CD7D", x"C67C", x"BE7C", x"B57C", x"AC7B", x"A27B", x"9779", x"8877", x"766B", x"4C7E", x"487B", x"3E03", x"4304", x"4B00", x"4B7C", x"437E",
        x"3E05", x"4802", x"4C7E", x"487B", x"3E03", x"4304", x"4B00", x"4B7C", x"437E", x"3E05", x"4802", x"4C7E", x"487B", x"3E03", x"4304", x"4B00",
        x"4188", x"5081", x"51FE", x"4DFC", x"45FC", x"3EFC", x"37FE", x"33FE", x"2FFE", x"2CFF", x"2A80", x"29FF", x"2880", x"2880", x"2880", x"2880",
        x"2880", x"2880", x"2880", x"2880", x"2880", x"2880", x"2880", x"2880", x"2880", x"2880", x"2881", x"2980", x"2980", x"2980", x"2981", x"2A80",
        x"2A80", x"2A81", x"2B80", x"2B80", x"2B81", x"2C80", x"2C80", x"2C81", x"2D80", x"2D80", x"2D81", x"2E80", x"2E81", x"2F80", x"2F80", x"2F81",
        x"3081", x"3281", x"3482", x"3782", x"3A82", x"3E82", x"4283", x"4783", x"4C83", x"5283", x"5884", x"5F80", x"5F80", x"5F80", x"5FFE", x"5B80",
        x"2D1B", x"6212", x"860B", x"9C0A", x"AF06", x"BB06", x"C603", x"CC03", x"D102", x"D401", x"D67F", x"D400", x"D37F", x"D102", x"D505", x"DF06",
        x"EA03", x"F07E", x"EC7B", x"E27A", x"D67D", x"D000", x"CF02", x"D202", x"D502", x"D801", x"DA01", x"DC01", x"DD00", x"DC7F", x"D97E", x"D47D",
        x"CD7D", x"C67C", x"BE7C", x"B57C", x"AC7B", x"A27B", x"9779", x"8877", x"766B", x"4C7E", x"487B", x"3E03", x"4304", x"4B00", x"4B7C", x"437E",
        x"3E05", x"4802", x"4C7E", x"487B", x"3E03", x"4304", x"4B00", x"4B7C", x"437E", x"3E05", x"4802", x"4C7E", x"487B", x"3E03", x"4304", x"4B00"
        -- ]]] hb
    );
    constant C_FO : t_r16 := (
        -- [[[ fo
        x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC26", x"3787", x"4502", x"4900", x"48FC",
        x"4072", x"23F2", x"0785", x"1206", x"1D05", x"2600", x"26E3", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00",
        x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00",
        x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00",
        x"EC00", x"EC00", x"EC03", x"F288", x"0187", x"0F82", x"1402", x"1803", x"1D02", x"2102", x"2501", x"2781", x"2A02", x"2D01", x"2F82", x"3282",
        x"368C", x"4E02", x"5282", x"55BF", x"EC00", x"EC00", x"EC0E", x"0703", x"0D82", x"1202", x"1602", x"1901", x"1B81", x"1E01", x"2001", x"2201",
        x"2381", x"2481", x"2580", x"2600", x"2680", x"2680", x"2700", x"2680", x"2680", x"2580", x"2500", x"2400", x"237F", x"21FF", x"207F", x"1E7F",
        x"1BFF", x"18FE", x"157E", x"107C", x"0872", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00", x"EC00",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"
        -- ]]] fo
    );
    type t_r4 is array (0 to 1023) of std_logic_vector(3 downto 0);
    constant C_MP : t_r4 := (
        -- [[[ mp
        x"A", x"9", x"8", x"8", x"8", x"7", x"6", x"4", x"3", x"3", x"4", x"4", x"4", x"4", x"4", x"4", x"C", x"D", x"C", x"C", x"C", x"B", x"A", x"9", x"8", x"6", x"4", x"4", x"4", x"4", x"4", x"4",
        x"E", x"E", x"E", x"E", x"D", x"D", x"C", x"B", x"A", x"9", x"8", x"5", x"4", x"4", x"4", x"4", x"E", x"E", x"E", x"E", x"D", x"D", x"C", x"C", x"B", x"A", x"9", x"8", x"5", x"4", x"4", x"4",
        x"D", x"D", x"D", x"D", x"D", x"D", x"C", x"C", x"B", x"A", x"9", x"8", x"6", x"4", x"3", x"4", x"C", x"C", x"B", x"9", x"8", x"8", x"8", x"8", x"8", x"8", x"8", x"7", x"5", x"3", x"2", x"4",
        x"9", x"7", x"5", x"5", x"5", x"5", x"5", x"5", x"5", x"5", x"5", x"4", x"4", x"2", x"2", x"4", x"C", x"9", x"7", x"7", x"8", x"8", x"8", x"8", x"9", x"9", x"9", x"6", x"5", x"4", x"3", x"3",
        x"D", x"C", x"A", x"9", x"A", x"A", x"B", x"B", x"B", x"A", x"9", x"8", x"8", x"8", x"6", x"4", x"6", x"8", x"B", x"C", x"C", x"B", x"B", x"B", x"B", x"B", x"B", x"A", x"9", x"7", x"4", x"4",
        x"8", x"8", x"8", x"A", x"B", x"B", x"A", x"9", x"8", x"7", x"5", x"5", x"4", x"3", x"3", x"4", x"A", x"A", x"A", x"A", x"A", x"9", x"8", x"8", x"7", x"5", x"4", x"4", x"4", x"3", x"3", x"4",
        x"B", x"B", x"B", x"C", x"C", x"B", x"B", x"A", x"8", x"7", x"7", x"7", x"6", x"4", x"3", x"3", x"E", x"E", x"D", x"D", x"D", x"C", x"B", x"9", x"7", x"6", x"7", x"7", x"7", x"5", x"3", x"3",
        x"E", x"E", x"E", x"E", x"D", x"D", x"C", x"B", x"9", x"8", x"7", x"7", x"7", x"5", x"3", x"3", x"A", x"A", x"A", x"A", x"9", x"9", x"9", x"8", x"8", x"8", x"8", x"7", x"6", x"4", x"3", x"3",
        x"8", x"8", x"8", x"8", x"8", x"8", x"8", x"8", x"8", x"8", x"7", x"6", x"4", x"3", x"3", x"4", x"B", x"B", x"B", x"A", x"A", x"A", x"9", x"9", x"8", x"7", x"6", x"4", x"3", x"3", x"4", x"4",
        x"C", x"C", x"C", x"B", x"A", x"A", x"9", x"8", x"7", x"6", x"3", x"3", x"3", x"4", x"4", x"4", x"B", x"B", x"A", x"A", x"9", x"9", x"8", x"6", x"4", x"3", x"3", x"3", x"4", x"4", x"4", x"4",
        x"A", x"9", x"8", x"7", x"6", x"5", x"4", x"3", x"3", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"A", x"A", x"9", x"8", x"7", x"4", x"3", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4",
        x"D", x"C", x"C", x"A", x"8", x"5", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"B", x"A", x"A", x"9", x"7", x"4", x"3", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4",
        x"C", x"C", x"B", x"A", x"8", x"5", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"C", x"C", x"B", x"A", x"8", x"5", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4",
        x"B", x"A", x"A", x"9", x"7", x"4", x"3", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"D", x"C", x"C", x"A", x"8", x"5", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4",
        x"A", x"A", x"9", x"8", x"7", x"4", x"3", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"D", x"D", x"C", x"B", x"8", x"5", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4",
        x"A", x"A", x"9", x"8", x"7", x"4", x"3", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"D", x"C", x"C", x"A", x"8", x"5", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4",
        x"3", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"3", x"3", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"3",
        x"8", x"3", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"3", x"A", x"5", x"3", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"3",
        x"9", x"7", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"3", x"A", x"9", x"5", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"3",
        x"D", x"9", x"6", x"3", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"3", x"D", x"B", x"5", x"3", x"4", x"3", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"3",
        x"D", x"9", x"5", x"5", x"6", x"3", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"3", x"9", x"9", x"7", x"9", x"9", x"3", x"2", x"3", x"4", x"4", x"4", x"4", x"4", x"4", x"4", x"3",
        x"A", x"B", x"A", x"B", x"7", x"4", x"2", x"4", x"6", x"7", x"8", x"8", x"8", x"8", x"8", x"9", x"9", x"B", x"B", x"A", x"A", x"5", x"4", x"6", x"8", x"9", x"9", x"A", x"A", x"A", x"A", x"A",
        x"7", x"B", x"B", x"A", x"B", x"6", x"5", x"8", x"9", x"A", x"A", x"B", x"B", x"C", x"B", x"B", x"7", x"C", x"A", x"B", x"A", x"6", x"5", x"9", x"A", x"B", x"B", x"C", x"C", x"C", x"C", x"C",
        x"8", x"B", x"9", x"C", x"8", x"5", x"5", x"A", x"B", x"B", x"C", x"C", x"D", x"D", x"D", x"D", x"A", x"B", x"A", x"A", x"7", x"5", x"5", x"B", x"B", x"C", x"C", x"D", x"D", x"E", x"E", x"D",
        x"D", x"A", x"A", x"9", x"6", x"5", x"5", x"B", x"C", x"C", x"C", x"D", x"E", x"E", x"E", x"E", x"D", x"9", x"9", x"7", x"5", x"5", x"5", x"B", x"C", x"C", x"D", x"D", x"E", x"E", x"E", x"E",
        x"D", x"9", x"8", x"6", x"5", x"5", x"5", x"B", x"C", x"C", x"D", x"D", x"E", x"E", x"E", x"E", x"C", x"8", x"7", x"5", x"5", x"5", x"6", x"B", x"C", x"D", x"D", x"D", x"E", x"E", x"E", x"E",
        x"C", x"8", x"6", x"5", x"5", x"5", x"6", x"B", x"D", x"D", x"D", x"E", x"E", x"E", x"E", x"E", x"B", x"8", x"5", x"5", x"5", x"5", x"6", x"B", x"D", x"D", x"D", x"E", x"E", x"E", x"E", x"E",
        x"A", x"8", x"5", x"5", x"5", x"5", x"7", x"B", x"D", x"D", x"D", x"D", x"E", x"E", x"E", x"E", x"A", x"8", x"5", x"5", x"5", x"5", x"7", x"B", x"D", x"D", x"D", x"D", x"E", x"E", x"E", x"E",
        x"9", x"7", x"6", x"5", x"5", x"5", x"9", x"C", x"D", x"D", x"D", x"D", x"E", x"E", x"E", x"E", x"8", x"7", x"6", x"5", x"5", x"6", x"9", x"C", x"D", x"D", x"D", x"D", x"E", x"E", x"E", x"E",
        x"8", x"8", x"7", x"7", x"7", x"8", x"A", x"C", x"D", x"D", x"D", x"D", x"E", x"E", x"E", x"E", x"9", x"8", x"8", x"7", x"7", x"8", x"A", x"C", x"D", x"D", x"D", x"D", x"D", x"E", x"E", x"E",
        x"9", x"9", x"8", x"8", x"8", x"9", x"B", x"C", x"D", x"D", x"D", x"D", x"D", x"D", x"D", x"D", x"A", x"9", x"9", x"9", x"9", x"A", x"C", x"D", x"D", x"D", x"D", x"D", x"D", x"D", x"D", x"D",
        x"A", x"A", x"A", x"A", x"A", x"B", x"C", x"D", x"D", x"D", x"D", x"D", x"D", x"D", x"D", x"D", x"B", x"B", x"B", x"B", x"B", x"C", x"C", x"D", x"D", x"D", x"D", x"D", x"D", x"D", x"D", x"D"
        -- ]]] mp
    );
    constant C_PL : t_r16 := (
        -- [[[ pl
        x"1BE1", x"3FC1", x"5FA2", x"7BA2", x"97A1", x"B7C1", x"D3C1", x"EFC1", x"1BA2", x"3F83", x"5F64", x"7B64", x"9784", x"B783", x"D3A2", x"EFA2",
        x"1BE5", x"3FC7", x"5FC8", x"7BC8", x"97C8", x"B7C6", x"D3C5", x"EFC5", x"1BDE", x"3FBD", x"5F9D", x"7B9D", x"979D", x"B7BE", x"D3DE", x"EFDE",
        x"185E", x"3C9D", x"5C9D", x"789D", x"949D", x"B49E", x"D07E", x"EC7E", x"1843", x"3C64", x"5C84", x"7884", x"9484", x"B463", x"D062", x"EC62",
        x"1BE1", x"3FC1", x"5FC1", x"7BC1", x"97C1", x"B7C1", x"D3E1", x"EFE1", x"0420", x"0841", x"0C41", x"1441", x"1840", x"1C40", x"2020", x"2420",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"1BE1", x"3FC1", x"5FA2", x"7BA2", x"97A1", x"B7C1", x"D3C1", x"EFC1", x"1BA2", x"3F83", x"5F64", x"7B64", x"9784", x"B783", x"D3A2", x"EFA2",
        x"1BE5", x"3FC7", x"5FC8", x"7BC8", x"97C8", x"B7C6", x"D3C5", x"EFC5", x"1BDE", x"3FBD", x"5F9D", x"7B9D", x"979D", x"B7BE", x"D3DE", x"EFDE",
        x"185E", x"3C9D", x"5C9D", x"789D", x"949D", x"B49E", x"D07E", x"EC7E", x"1843", x"3C64", x"5C84", x"7884", x"9484", x"B463", x"D062", x"EC62",
        x"1BE1", x"3FC1", x"5FC1", x"7BC1", x"97C1", x"B7C1", x"D3E1", x"EFE1", x"0420", x"0841", x"0C41", x"1441", x"1840", x"1C40", x"2020", x"2420",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"
        -- ]]] pl
    );

    constant C_KY : t_r16 := (
        -- [[[ ky
        x"D1AD", x"E2E2", x"E306", x"DF1C", x"D62F", x"CD3B", x"C646", x"C14C", x"BC51", x"B954", x"B756", x"B654", x"B553", x"B551", x"B555", x"B45F",
        x"B46A", x"B470", x"B46C", x"B462", x"B456", x"B450", x"B44F", x"B552", x"B555", x"B558", x"B55A", x"B55C", x"B65D", x"B65C", x"B659", x"B754",
        x"B74D", x"B746", x"B83E", x"B835", x"B92C", x"B922", x"BA17", x"BA08", x"BBF6", x"BBCC", x"BCC8", x"BCBE", x"BDC3", x"BDCB", x"BECB", x"BEC3",
        x"BFBE", x"C1C8", x"C4CC", x"C7C8", x"CBBE", x"CFC3", x"D4CB", x"D9CB", x"DFC3", x"E5BE", x"ECC8", x"F4CC", x"F4C8", x"F5BE", x"F4C3", x"F0CB",
        x"C1D1", x"D0E2", x"D1E3", x"CDDF", x"C5D6", x"BECD", x"B7C6", x"B3C1", x"AFBC", x"ACB9", x"AAB7", x"A9B6", x"A8B5", x"A8B5", x"A8B5", x"A8B4",
        x"A8B4", x"A8B4", x"A8B4", x"A8B4", x"A8B4", x"A8B4", x"A8B4", x"A8B5", x"A8B5", x"A8B5", x"A8B5", x"A9B5", x"A9B6", x"A9B6", x"A9B6", x"AAB7",
        x"AAB7", x"AAB7", x"ABB8", x"ABB8", x"ABB9", x"ACB9", x"ACBA", x"ACBA", x"ADBB", x"ADBB", x"ADBC", x"AEBC", x"AEBD", x"AFBD", x"AFBE", x"AFBE",
        x"B0BF", x"B2C1", x"B4C4", x"B7C7", x"BACB", x"BECF", x"C2D4", x"C7D9", x"CCDF", x"D2E5", x"D8EC", x"DFF4", x"DFF4", x"DFF5", x"DFF4", x"DBF0",
        x"B0C1", x"BBD0", x"BCD1", x"BACD", x"B3C5", x"ADBE", x"A9B7", x"A5B3", x"A2AF", x"A0AC", x"9EAA", x"9DA9", x"9DA8", x"9DA8", x"9DA8", x"9DA8",
        x"9DA8", x"9DA8", x"9DA8", x"9DA8", x"9DA8", x"9DA8", x"9DA8", x"9DA8", x"9DA8", x"9DA8", x"9DA8", x"9DA9", x"9DA9", x"9EA9", x"9EA9", x"9EAA",
        x"9EAA", x"9EAA", x"9FAB", x"9FAB", x"9FAB", x"9FAC", x"A0AC", x"A0AC", x"A0AD", x"A0AD", x"A1AD", x"A1AE", x"A1AE", x"A1AF", x"A2AF", x"A2AF",
        x"A3B0", x"A4B2", x"A6B4", x"A8B7", x"AABA", x"ADBE", x"B1C2", x"B4C7", x"B8CC", x"BDD2", x"C1D8", x"C7DF", x"C7DF", x"C7DF", x"C7DF", x"C4DB",
        x"0000", x"0000", x"0000", x"0000", x"2000", x"2000", x"5FFF", x"2000", x"0000", x"0000", x"4000", x"2000", x"0000", x"0000", x"2000", x"4000",
        x"0000", x"2000", x"4000", x"0000", x"0000", x"5FFF", x"4000", x"2000", x"0000", x"0000", x"0000", x"4000", x"5FFF", x"0000", x"5FFF", x"5FFF",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"
        -- ]]] ky
    );

    signal r_pl  : t_r16 := C_PL;                                          -- colours: two banks of 8 ramps x 8 shades, written by the processor
    signal r_ky  : t_r16 := C_KY;                                          -- the processor's table: the shapes, the rows Bones runs along
    signal r_fo  : t_r16 := C_FO;                                          -- dark places: a petal skull's, the face's
    signal r_mp  : t_r4  := C_MP;                                          -- painted light of both: 32 pairs of rows x 16 places across
    signal r_lv  : t_r16 := (others => (others => '0'));                   -- the live picture: light, avid, syncs
    signal r_c2x, r_c2y : t_r16 := (others => (others => '0'));            -- the place inside the cells, t5 -> t11
    signal r_lr  : t_r16 := (others => (others => '0'));                   -- both flowers' colours and grids, t22 -> t31
    -- (the tables and rings of a flower are in g_fr)

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536 (the low 16 bits of the product: <ql);  mulq m: a = a x m / 32768 (a >= 0);
    --   shr n;  jmp, jn (a < 0), jp (a >= 0);  <name an input, >name an output;  m[x]: the index register's five bits are or-ed into the
    --   address, [b] only bit 0, [y] the same as [x] for an index of 0 or 8.  The program is in its own memory (r_pm, 1024 words), the
    --   numbers in another (r_pd, 512 words); "st >x" loads the index register (8 bits), which is also the address in the tables the
    --   processor writes and in its table of shapes (r_ky, "<ky").
    --
    --| .in  k 0                 ; K1 .. K6, -, P12, 32 a count
    --| .in  ql 6                ; the low half of the last mul's product
    --| .in  cls 8               ; the timing: 0 1080p, 1 1080i, 2 720p, 3 480p, 4 480i, 5 576p, 6 576i
    --| .in  ft 9                ; sixtieths of a second in a field: 1 or 2
    --| .in  s7 10               ; below 0: Dive
    --| .in  s9 11               ; below 0: Pan
    --| .in  s8 12               ; below 0: Glide
    --| .in  ky 13               ; the table of shapes, at the index register
    --| .out x 8 4               ; the index register (8 bits)
    --| .out go 8 3
    --| .out dy 8 2
    --| .out tb 8 1              ; a tribe's number, the index register says which
    --| .out dx 8 0
    --| .out pf0 7 4             ; the tables, written at the index register: widths in the even whorls,
    --| .out pf1 7 3             ; of the odd whorls,
    --| .out pl 7 1              ; colours
    --| .out d0 7 0
    --| .out sl 7 2              ; numbers of the four kinds of whorl and of the jaw, the index register says which
    --| .out d1 6 4
    --| .out sp 6 3
    --| .out ee 6 1
    --| .out bk 6 0
    --| .out kg 5 2
    --| .out cu 6 2              ; the low parts of a table's word: a colour's Cb,
    --| .out cv 5 4              ; its Cr; a width's step
    --|
    --| ; ---------------------------------------------------------------- the tables written during the last field are shown from now on
    --| start:  ld   done
    --|         sub  one
    --|         jn   fl1                 ; they were not finished: the old ones once more
    --|         ld   one
    --|         sub  bk
    --|         st   bk
    --|         ld   c9                  ; and the numbers that belong to them
    --| sl1:    st   xv
    --|         st   >x
    --|         ld   slw[x]
    --|         st   >sl
    --|         ld   xv
    --|         sub  one
    --|         jp   sl1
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
    --| ; knobs: a held one (h) follows once it is 2 or more counts away; what is used (e) glides after it, or with Glide off is it
    --|         ld   c7
    --| hold:   st   xv
    --|         st   >x
    --|         ld   <k[x]
    --|         sub  h[x]
    --|         sub  c64
    --|         jp   ho1
    --|         add  c127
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
    --| ; Rotation (K1) is a circle: what is used of it (e2, 65536 = once round) follows the held knob the short way round
    --|         ld   h
    --|         add  h
    --|         sub  e2
    --|         st   t
    --|         ld   <s8
    --|         jp   kr1
    --|         ld   t
    --|         shr  3
    --|         st   t
    --| kr1:    ld   t
    --|         add  e2
    --|         st   e2
    --|
    --| ; the dive: zf (-32768 .. 32767 = an octave from end to end) goes on by an octave in ten seconds; over the end the grids move on by one
    --| ; (ev) and the middle's place doubles (cyf = 1)
    --|         ld   zero
    --|         st   t
    --|         ld   <s7
    --|         jp   zo1
    --|         ld   <ft
    --|         mul  cdv
    --|         ld   <ql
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
    --| ; z = units a pixel of the 1080-line picture: 9709 x 2^-(f + Growth): at full Growth the whole garden is twice as large
    --|         shr  3
    --|         st   t
    --|         ld   e+7
    --|         shr  3
    --|         add  t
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
    --|         mul  ctu
    --|         ld   <ql
    --|         add  ang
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
    --|         mul  t
    --|         ld   <ql
    --|         st   t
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
    --| ; Growth (P12): w = 1 - P12, gw = w (0.55 + 0.45 w); tribe t is (1 + 0.4 t) gw octaves below its full size, class b a quarter of an
    --| ; octave more. be = octaves below full size, 4096 an octave. Full size: a radius of 0.95 of half the cell (the test's disc reaches 0.9975).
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
    --|         ld   gw
    --|         mulq tgr[x]
    --|         add  tcb[x]
    --|         st   be
    --|         st   bq[x]
    --|         shr  3
    --|         st   t
    --|         ld   c5082
    --|         sub  t
    --|         st   lq[x]               ; 512 log2 of the radius in 1/2048 cell
    --|         ld   be
    --|         add  be
    --|         st   xx
    --|         ld   zero
    --|         st   rs
    --|         jmp  exp
    --| r1:     ld   r
    --|         mulq c32604              ; the square of the radius and 5 % for the test
    --|         st   t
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
    --| ; to nothing. The smallest is a grid of an odd place, the
    --| ; largest of an even one, so two different tribes grow there.
    --|         ld   u
    --|         shr  4
    --|         st   v
    --|         ld   c12
    --|         st   >x
    --|         ld   v
    --|         st   >tb
    --|         ld   fq                  ; the largest: 8 f squared octaves, and a quarter faster in radius than in the test
    --|         shr  3
    --|         st   t
    --|         shr  2
    --|         add  t
    --|         st   v
    --|         ld   one
    --| sr1:    st   xv
    --|         add  xv
    --|         add  one
    --|         sub  p0
    --|         st   >x
    --|         ld   bq[x]
    --|         st   be
    --|         jn   sr7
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
    --|         shr  5
    --|         st   t
    --|         shr  1
    --|         add  t
    --|         add  c2
    --|         jmp  sr8
    --| sr7:    ld   zero
    --| sr8:    st   v1                  ; the sprouts' test (half as much again and 2: nothing lies behind them)
    --|         ld   xv
    --|         add  xv
    --|         add  p0
    --|         st   >x
    --|         ld   lq[x]
    --|         st   lr
    --|         ld   bq[x]
    --|         st   be
    --|         jn   sr5
    --|         ld   v                   ; (never more than there is)
    --|         sub  lr
    --|         add  c2
    --|         jn   sr9
    --|         ld   lr
    --|         sub  c2
    --|         st   v
    --| sr9:    ld   fq
    --|         add  be
    --|         sub  c7fff
    --|         jn   sr4
    --|         ld   zero
    --| sr4:    add  c7fff
    --|         st   t
    --|         add  t
    --|         st   xx
    --|         ld   c2
    --|         st   rs
    --|         jmp  exp
    --| r3:     ld   r
    --|         mulq c32604
    --|         st   v2
    --|         jmp  sr6
    --| sr5:    ld   zero
    --|         st   v2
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
    --|         sub  one
    --|         jp   sr1
    --|         ld   c13
    --|         st   >x
    --|         ld   v
    --|         st   >tb
    --|
    --| ; Rotation (K1): every flower's own turn, once round over the knob (8192 = once round); Camera (K6)
    --|         ld   e2
    --|         shr  3
    --|         st   >sp
    --|         ld   e+5
    --|         mulq ckg
    --|         st   >kg
    --| ; Density (K5): the garden's places are in sixteen lots. D = 2 .. 16 lots hold flowers (4096 a lot; dd = -D); the flowers of the lot
    --| ; that is being filled grow from nothing: their log radius lacks 5 octaves x (what is left of the lot to fill) squared. The word:
    --| ; the lot's number (4 bits) and what it lacks (12 bits, 512 an octave)
    --|         ld   e+4
    --|         mulq cdk
    --|         st   t
    --|         ld   cm8192
    --|         sub  t
    --|         sub  t
    --|         st   dd
    --|         mul  c16
    --|         ld   <ql
    --|         shr  1
    --|         jp   dn1
    --|         sub  cmin
    --| dn1:    st   t                   ; what is left of the lot, 32768 = all of it
    --|         mulq t
    --|         mulq c2560
    --|         st   v
    --|         ld   c15
    --|         st   >x
    --|         ld   t
    --|         shr  3
    --|         sub  dd
    --|         sub  c4096
    --|         add  v
    --|         st   >tb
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
    --| ; colours: 8 ramps (6 for petals, the face's, the ground's) x 8 shades from dark to light. Palette (K4) is a circle: x goes from old bone (0)
    --| ; to the painted skulls of a day of the dead (half way: all hues, more colour, the hue running along the shades) and back, while all of it
    --| ; turns once round the wheel (hu; none at the knob's first setting). 65536 = once round.
    --|         ld   c7fff
    --|         sub  e+3
    --|         st   t
    --|         sub  e+3
    --|         jp   px1                 ; the knob is in its lower half
    --|         ld   t
    --|         jmp  px2
    --| px1:    ld   e+3
    --| px2:    st   t
    --|         add  t
    --|         st   px
    --|         mulq px
    --|         st   t                   ; x squared
    --|         add  px
    --|         shr  1
    --|         st   xh                  ; about x^1.5
    --|         ld   t
    --|         mulq c2809
    --|         add  c187
    --|         st   gst                 ; the hue's step from shade to shade: (0.02 + 0.30 x^2) / 7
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
    --|         ld   e+3
    --|         add  e+3
    --|         sub  chu
    --|         st   hu
    --|         ld   px
    --|         mulq c4301
    --|         add  c4444
    --|         st   c1v                 ; 7168 (0.62 + 0.60 x)
    --|         ld   c3226
    --|         st   ya
    --|         ld   px
    --|         mulq c1935
    --|         st   t
    --|         ld   ya
    --|         sub  t
    --|         st   ya                  ; the darkest shade: 0.10 - 0.06 x, 32256 = white
    --|         ld   px
    --|         mulq c1935
    --|         add  c26772
    --|         st   dy                  ; and how far to the lightest: 0.83 + 0.06 x
    --|         ld   c7                  ; for every shade: where between the two (sk), how much colour (qk)
    --| ps1:    st   xv
    --|         st   >x
    --|         ld   px
    --|         mulq sdq[x]
    --|         add  sl9[x]
    --|         st   sk[x]
    --|         ld   px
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
    --|         ld   px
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
    --| ; shapes: four tables of 64 rows (even and odd whorls of the flowers on even and on odd grids): half the width of the thing at 64 depths
    --| ; from its outer end inwards. The things are a family: 0 a skull with its neck, 1 a stout bone, 2 a long one, 3 a thin one; between two of
    --| ; them every edge lies between theirs. Bones (K2) runs along a row of eight places in the family for each table.
    --| ; Jaw (K3): from the row between the teeth (28) on everything moves in by up to 9 rows (gp, sixteenths of a row). What opens is a skull's
    --| ; mouth; a bone shows the rows of its inner end there (27 further on), so it grows a joint and stays in one piece.
    --|         ld   e+2
    --|         mulq c144
    --|         st   gp
    --|         ld   zero
    --|         sub  gp
    --|         st   slw+8
    --|         ld   e+2
    --|         shr  9
    --|         st   slw+9               ; the jaw of the face in a flower's middle: 4 rows
    --|         ld   gp
    --|         add  c15
    --|         shr  4
    --|         st   gww                 ; whole rows, and what they are too much
    --|         add  c28
    --|         st   l1                  ; the first row of the part that has moved in
    --|         ld   gww
    --|         mul  c16
    --|         ld   <ql
    --|         sub  gp
    --|         mul  c2048
    --|         ld   <ql
    --|         st   fg
    --|         ld   e+1
    --|         mul  c14
    --|         st   kq                  ; between which two places of the row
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
    --|         ld   c3
    --| ro1:    st   rw
    --|         add  rw
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         add  kq
    --|         add  c192
    --|         st   src
    --|         st   >x
    --|         ld   <ky
    --|         st   v
    --|         ld   src
    --|         add  one
    --|         st   >x
    --|         ld   <ky
    --|         sub  v
    --|         st   t
    --|         ld   fr
    --|         mulq t
    --|         add  v
    --|         mul  c8
    --|         st   kf                  ; the place in the family: between kf and kf + 1,
    --|         ld   <ql
    --|         shr  1
    --|         jp   ro2
    --|         sub  cmin
    --| ro2:    st   qf                  ; this far
    --|         ld   kf
    --|         mul  c64
    --|         ld   <ql
    --|         st   src                 ; their rows in the table of shapes, a byte each
    --|         ld   kf
    --|         sub  one
    --|         jn   ro3
    --|         ld   c7fff
    --|         jmp  ro4
    --| ro3:    ld   qf                  ; (squared: the eyes stay long)
    --|         mulq qf
    --| ro4:    mulq c85                 ; how much of a bone it is: by this much (x 8) a skull's dark places are smaller
    --|         shr  1
    --|         st   v2
    --|         ld   kf
    --|         st   >x
    --|         ld   grt[x]
    --|         st   v
    --|         ld   grt1[x]
    --|         sub  v
    --|         st   t
    --|         ld   qf
    --|         mulq t
    --|         add  v
    --|         shr  8
    --|         jp   ro5                 ; the notch in a bone's end: not before it is nearly a bone
    --|         ld   zero
    --| ro5:    st   v1
    --|         ld   rw
    --|         st   >x
    --|         ld   v1
    --|         st   slw[x]
    --|         ld   v2
    --|         st   slw+4[x]
    --|         ld   rpt[x]
    --|         st   rp
    --|         ld   rw
    --|         shr  1
    --|         mul  c64
    --|         ld   <ql
    --|         add  hb
    --|         st   dst
    --|         ld   zero
    --|         st   pv
    --|         st   dn
    --|         ld   c64                 ; the rows, from the last (64: only for the step) to the first
    --| pt1:    st   i
    --|         sub  l1
    --|         jn   pt2
    --|         ld   fg                  ; moved in: between the row gw further out and the one after it
    --|         st   ff
    --|         ld   zero
    --|         st   mo
    --|         ld   i
    --|         sub  gww
    --|         jmp  pt4
    --| pt2:    ld   zero
    --|         st   ff
    --|         st   mo
    --|         ld   i
    --|         sub  c28
    --|         jn   pt3
    --|         ld   kf                  ; what opens
    --|         sub  one
    --|         st   mo
    --|         ld   i
    --|         add  c27
    --|         jmp  pt4
    --| pt3:    ld   i
    --| pt4:    sub  c63
    --|         jn   pt5
    --|         ld   zero
    --| pt5:    add  c63
    --|         add  src
    --|         st   >x
    --|         ld   <ky
    --|         st   wd
    --|         mul  c256
    --|         ld   <ql
    --|         shr  1
    --|         st   lo                  ; the low byte: the one nearer to the skull. 128 a step of two, 0 in the middle of the range
    --|         ld   mo
    --|         jp   pt6
    --|         ld   cmo                 ; between a skull's jaws: as wide as they are
    --|         st   lo
    --| pt6:    ld   wd
    --|         shr  1
    --|         sub  lo
    --|         st   t
    --|         ld   qf
    --|         mulq t
    --|         add  lo
    --|         st   v
    --|         ld   pv
    --|         sub  v
    --|         st   t
    --|         ld   ff
    --|         mulq t
    --|         add  v
    --|         add  c16384
    --|         st   d                   ; the width, 64 x
    --|         ld   v
    --|         st   pv
    --|         ld   dn
    --|         sub  d
    --|         add  c128
    --|         shr  8
    --|         add  c64
    --|         jp   pt7
    --|         ld   zero
    --| pt7:    sub  c127
    --|         jn   pt8
    --|         ld   zero
    --| pt8:    add  c63
    --|         st   >cv                 ; the step to the next row in fours, -64 .. 63
    --|         ld   i
    --|         sub  c64
    --|         jp   pt11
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
    --| c9:     9
    --| c12:    12
    --| c13:    13
    --| c14:    14
    --| c15:    15
    --| c16:    16
    --| c27:    27
    --| c28:    28
    --| c30:    30
    --| c32:    32
    --| c63:    63
    --| c64:    64
    --| c85:    85
    --| c127:   127
    --| c128:   128
    --| c144:   144
    --| c256:   256
    --| c187:   187
    --| c192:   192
    --| c1935:  1935
    --| c2048:  2048
    --| c2809:  2809
    --| c3072:  3072
    --| c3226:  3226
    --| c4301:  4301
    --| c4444:  4444
    --| c4915:  4915
    --| c5082:  5082
    --| c6068:  6068
    --| c6144:  6144
    --| c9216:  9216
    --| c10977: 10977
    --| c13824: 13824
    --| c16384: 16384
    --| c26772: 26772
    --| c32604: 32604
    --| cmo:    11008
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
    --| e2:     0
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
    --| pv:     0
    --| d:      0
    --| dn:     0
    --| qf:     0
    --| kf:     0
    --| gp:     0
    --| gww:    0
    --| fg:     0
    --| ff:     0
    --| l1:     28
    --| mo:     0
    --| wd:     0
    --| lo:     0
    --| .align 2
    --| hbt:    128, 0
    --| an:     0, 0
    --| sn:     0, 0
    --| gst:    0, 0
    --| g45:    0, 0
    --| hx:     0, 0
    --| .align 4
    --| bq:     0, 0, 0, 0
    --| lq:     0, 0, 0, 0
    --| tgr:    4096, 5734, 7373, 9011
    --| tcb:    0, 0, 1024, 1024
    --| sx:     1, 0, 3, 2
    --| rpt:    0, -1, 0, -1
    --| grt:    -14592, 4864, 3712, 0
    --| grt1:   4864, 3712, 2560, 0
    --| .align 8
    --| tw:     1920, 1920, 1280, 720, 720, 720, 720
    --| cdk:    28672
    --| th:     1080, 540, 720, 480, 240, 576, 288
    --| cm8192: -8192
    --| thq:    16384, 16384, 24576, 32767, 32767, 32767, 32767
    --| c2560:  2560
    --| tvq:    7282, 14564, 10923, 16384, 32767, 13653, 27307
    --| c4096:  4096
    --| ; [[ init
    --| h:      0, 9344, 0, 1632, 28160, 32736, 0, 27840
    --| e:      0, 9344, 0, 1632, 28160, 32736, 0, 27840
    --| ; ]] init
    --| sk:     0, 0, 0, 0, 0, 0, 0, 0
    --| qk:     0, 0, 0, 0, 0, 0, 0, 0
    --| ; [[ pal
    --| nat:    27525, 26214, 19005, -26214, -6554, 8520, 27525, 1966
    --| dw:     0, -4588, -5898, 5243, 0, -3277, 0, 4588
    --| sa:     7864, 18022, 27852, 14745, 16384, 18022, 5898, 5898
    --| sd:     24903, 14745, 4915, 18022, 16384, 14745, 26869, 13762
    --| yr:     32767, 32767, 32767, 32767, 32767, 32767, 32767, 4915
    --| sl9:    0, 5687, 10611, 15285, 19802, 24206, 28522, 32767
    --| sdq:    0, -2191, -2853, -2918, -2585, -1953, -1078, 0
    --| env:    9011, 13751, 15865, 16352, 15217, 12406, 9011, 9011
    --| ; ]] pal
    --| .align 16
    --| slw:    0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    --| .align 16
    --| pw:     8192, 4096, 2048, 1024, 512, 256, 128, 64, 32, 16, 8, 4, 2, 1, 0, 0
    --| ax:     0, 0, 10103, 40, 0, 0, 0
    --| chu:    3264
    --| ax8:    0, 0, -12893, 99, 0, 0, 0, 0
    --| .alias px w
    --| .alias dd u
    --| .org 480
    --| ; two lists the view reads: at the field's start, after a line; x at 0, y at 8
    --| fl:     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    --| bl:     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    signal r_pm : t_pm := (                                                -- the program
        -- <<< made from the lines above
        x"003A",  -- 000 start  ld   done
        x"3000",  -- 001        sub  one
        x"D00E",  -- 002        jn   fl1                 ; they were not finished: the old ones once more
        x"0000",  -- 003        ld   one
        x"303B",  -- 004        sub  bk
        x"803B",  -- 005        st   bk
        x"000B",  -- 006        ld   c9                  ; and the numbers that belong to them
        x"803F",  -- 007 sl1    st   xv
        x"8310",  -- 008        st   >x
        x"0D30",  -- 009        ld   slw[x]
        x"8284",  -- 010        st   >sl
        x"003F",  -- 011        ld   xv
        x"3000",  -- 012        sub  one
        x"E007",  -- 013        jp   sl1
        x"0004",  -- 014 fl1    ld   zero
        x"803A",  -- 015        st   done
        x"003B",  -- 016        ld   bk
        x"8241",  -- 017        st   >bk
        x"8310",  -- 018        st   >x
        x"047A",  -- 019        ld   hbt[b]
        x"803C",  -- 020        st   hb                  ; where the hidden tables begin
        x"0208",  -- 021        ld   <cls                ; the timing's numbers: width, lines a field, units a pixel and a line
        x"8310",  -- 022        st   >x
        x"0CA8",  -- 023        ld   tw[x]
        x"804D",  -- 024        st   cw
        x"5002",  -- 025        shr  1
        x"804E",  -- 026        st   cwh
        x"0CB0",  -- 027        ld   th[x]
        x"804F",  -- 028        st   ch
        x"0CB8",  -- 029        ld   thq[x]
        x"8050",  -- 030        st   hq
        x"0CC0",  -- 031        ld   tvq[x]
        x"8051",  -- 032        st   vq
        x"0009",  -- 033        ld   c7
        x"803F",  -- 034 hold   st   xv
        x"8310",  -- 035        st   >x
        x"0E00",  -- 036        ld   <k[x]
        x"3CC8",  -- 037        sub  h[x]
        x"3016",  -- 038        sub  c64
        x"E02A",  -- 039        jp   ho1
        x"1018",  -- 040        add  c127
        x"E02C",  -- 041        jp   ho2
        x"0E00",  -- 042 ho1    ld   <k[x]
        x"8CC8",  -- 043        st   h[x]
        x"020C",  -- 044 ho2    ld   <s8
        x"E033",  -- 045        jp   ho3
        x"0CC8",  -- 046        ld   h[x]
        x"3CD0",  -- 047        sub  e[x]
        x"5006",  -- 048        shr  3
        x"1CD0",  -- 049        add  e[x]
        x"C034",  -- 050        jmp  ho4
        x"0CC8",  -- 051 ho3    ld   h[x]
        x"8CD0",  -- 052 ho4    st   e[x]
        x"003F",  -- 053        ld   xv
        x"3000",  -- 054        sub  one
        x"E022",  -- 055        jp   hold
        x"00C8",  -- 056        ld   h
        x"10C8",  -- 057        add  h
        x"305E",  -- 058        sub  e2
        x"8043",  -- 059        st   t
        x"020C",  -- 060        ld   <s8
        x"E041",  -- 061        jp   kr1
        x"0043",  -- 062        ld   t
        x"5006",  -- 063        shr  3
        x"8043",  -- 064        st   t
        x"0043",  -- 065 kr1    ld   t
        x"105E",  -- 066        add  e2
        x"805E",  -- 067        st   e2
        x"0004",  -- 068        ld   zero
        x"8043",  -- 069        st   t
        x"020A",  -- 070        ld   <s7
        x"E04C",  -- 071        jp   zo1
        x"0209",  -- 072        ld   <ft
        x"4036",  -- 073        mul  cdv
        x"0206",  -- 074        ld   <ql
        x"8043",  -- 075        st   t
        x"0052",  -- 076 zo1    ld   zf
        x"1043",  -- 077        add  t
        x"8052",  -- 078        st   zf
        x"5002",  -- 079        shr  1
        x"102C",  -- 080        add  c16384
        x"501E",  -- 081        shr  15
        x"8053",  -- 082        st   cyf
        x"1054",  -- 083        add  ev
        x"8054",  -- 084        st   ev
        x"8242",  -- 085        st   >ee
        x"5002",  -- 086        shr  1                   ; p0: is the grids' number odd
        x"8043",  -- 087        st   t
        x"1043",  -- 088        add  t
        x"8043",  -- 089        st   t
        x"0054",  -- 090        ld   ev
        x"3043",  -- 091        sub  t
        x"803D",  -- 092        st   p0
        x"0052",  -- 093        ld   zf
        x"3002",  -- 094        sub  cmin
        x"5002",  -- 095        shr  1
        x"8055",  -- 096        st   f15                 ; f, 32768 = 1
        x"5006",  -- 097        shr  3
        x"8043",  -- 098        st   t
        x"00D7",  -- 099        ld   e+7
        x"5006",  -- 100        shr  3
        x"1043",  -- 101        add  t
        x"8056",  -- 102        st   xx
        x"0001",  -- 103        ld   mone
        x"8057",  -- 104        st   rs
        x"C36F",  -- 105        jmp  exp
        x"0059",  -- 106 r0     ld   r
        x"8043",  -- 107        st   t
        x"6027",  -- 108        mulq c6068
        x"1043",  -- 109        add  t
        x"805A",  -- 110        st   z
        x"0004",  -- 111        ld   zero
        x"803E",  -- 112        st   pn
        x"020B",  -- 113        ld   <s9
        x"E075",  -- 114        jp   tu1
        x"0209",  -- 115        ld   <ft
        x"803E",  -- 116        st   pn                  ; sixtieths that the view moves on by: 0, 1 or 2
        x"003E",  -- 117 tu1    ld   pn
        x"4037",  -- 118        mul  ctu
        x"0206",  -- 119        ld   <ql
        x"105D",  -- 120        add  ang
        x"805D",  -- 121        st   ang
        x"807C",  -- 122        st   an
        x"102C",  -- 123        add  c16384
        x"807D",  -- 124        st   an+1
        x"0000",  -- 125        ld   one
        x"803F",  -- 126 si1    st   xv
        x"8310",  -- 127        st   >x
        x"047C",  -- 128        ld   an[b]
        x"D085",  -- 129        jn   si2
        x"0003",  -- 130        ld   c7fff
        x"347C",  -- 131        sub  an[b]
        x"C086",  -- 132        jmp  si3
        x"3002",  -- 133 si2    sub  cmin
        x"647C",  -- 134 si3    mulq an[b]
        x"8043",  -- 135        st   t
        x"1043",  -- 136        add  t
        x"8043",  -- 137        st   t
        x"1043",  -- 138        add  t
        x"8043",  -- 139        st   t
        x"E08F",  -- 140        jp   si4
        x"0001",  -- 141        ld   mone
        x"3043",  -- 142        sub  t
        x"6032",  -- 143 si4    mulq k225
        x"1033",  -- 144        add  k774
        x"6043",  -- 145        mulq t
        x"847E",  -- 146        st   sn[b]
        x"003F",  -- 147        ld   xv
        x"3000",  -- 148        sub  one
        x"E07E",  -- 149        jp   si1
        x"005A",  -- 150        ld   z
        x"105A",  -- 151        add  z
        x"6050",  -- 152        mulq hq
        x"805B",  -- 153        st   zh
        x"005A",  -- 154        ld   z
        x"5004",  -- 155        shr  2
        x"105A",  -- 156        add  z
        x"105A",  -- 157        add  z
        x"6051",  -- 158        mulq vq
        x"805C",  -- 159        st   zl
        x"005B",  -- 160        ld   zh
        x"607F",  -- 161        mulq sn+1
        x"8150",  -- 162        st   ax
        x"8301",  -- 163        st   >dx
        x"005B",  -- 164        ld   zh
        x"607E",  -- 165        mulq sn
        x"8158",  -- 166        st   ax+8
        x"8304",  -- 167        st   >dy
        x"005C",  -- 168        ld   zl
        x"607E",  -- 169        mulq sn
        x"8043",  -- 170        st   t
        x"0004",  -- 171        ld   zero
        x"3043",  -- 172        sub  t
        x"8151",  -- 173        st   ax+1
        x"005C",  -- 174        ld   zl
        x"607F",  -- 175        mulq sn+1
        x"8159",  -- 176        st   ax+9
        x"005A",  -- 177        ld   z
        x"5002",  -- 178        shr  1
        x"105A",  -- 179        add  z
        x"6038",  -- 180        mulq cpn
        x"8043",  -- 181        st   t
        x"003E",  -- 182        ld   pn
        x"4043",  -- 183        mul  t
        x"0206",  -- 184        ld   <ql
        x"8043",  -- 185        st   t
        x"607F",  -- 186        mulq sn+1
        x"8154",  -- 187        st   ax+4
        x"0043",  -- 188        ld   t
        x"607E",  -- 189        mulq sn
        x"815C",  -- 190        st   ax+12
        x"000A",  -- 191        ld   c8
        x"803F",  -- 192 axl    st   xv
        x"8310",  -- 193        st   >x
        x"0004",  -- 194        ld   zero
        x"3D50",  -- 195        sub  ax[y]
        x"8D55",  -- 196        st   ax+5[y]
        x"0004",  -- 197        ld   zero
        x"3D51",  -- 198        sub  ax+1[y]
        x"8D56",  -- 199        st   ax+6[y]
        x"0053",  -- 200        ld   cyf
        x"D0D8",  -- 201        jn   ah
        x"3000",  -- 202        sub  one
        x"D0EA",  -- 203        jn   a2
        x"0D52",  -- 204        ld   ax+2[y]             ; the place x 2
        x"102C",  -- 205        add  c16384
        x"501E",  -- 206        shr  15
        x"8043",  -- 207        st   t
        x"0D52",  -- 208        ld   ax+2[y]
        x"1D52",  -- 209        add  ax+2[y]
        x"8D52",  -- 210        st   ax+2[y]
        x"0D53",  -- 211        ld   ax+3[y]
        x"1D53",  -- 212        add  ax+3[y]
        x"1043",  -- 213        add  t
        x"8D53",  -- 214        st   ax+3[y]
        x"C0EA",  -- 215        jmp  a2
        x"0D53",  -- 216 ah     ld   ax+3[y]             ; the place / 2
        x"5002",  -- 217        shr  1
        x"8043",  -- 218        st   t
        x"1043",  -- 219        add  t
        x"3D53",  -- 220        sub  ax+3[y]
        x"D0E1",  -- 221        jn   ah1
        x"0D52",  -- 222        ld   ax+2[y]
        x"5002",  -- 223        shr  1
        x"C0E4",  -- 224        jmp  ah2
        x"0D52",  -- 225 ah1    ld   ax+2[y]
        x"5002",  -- 226        shr  1
        x"3002",  -- 227        sub  cmin
        x"8D52",  -- 228 ah2    st   ax+2[y]
        x"5002",  -- 229        shr  1
        x"102C",  -- 230        add  c16384
        x"501E",  -- 231        shr  15
        x"1043",  -- 232        add  t
        x"8D53",  -- 233        st   ax+3[y]
        x"0D52",  -- 234 a2     ld   ax+2[y]             ; the pan, twice
        x"1D54",  -- 235        add  ax+4[y]
        x"8D52",  -- 236        st   ax+2[y]
        x"5002",  -- 237        shr  1
        x"102C",  -- 238        add  c16384
        x"501E",  -- 239        shr  15
        x"1D53",  -- 240        add  ax+3[y]
        x"8D53",  -- 241        st   ax+3[y]
        x"0D52",  -- 242        ld   ax+2[y]
        x"1D54",  -- 243        add  ax+4[y]
        x"8D52",  -- 244        st   ax+2[y]
        x"5002",  -- 245        shr  1
        x"102C",  -- 246        add  c16384
        x"501E",  -- 247        shr  15
        x"1D53",  -- 248        add  ax+3[y]
        x"8D53",  -- 249        st   ax+3[y]
        x"0D52",  -- 250        ld   ax+2[y]
        x"8DE0",  -- 251        st   fl[y]
        x"D0FF",  -- 252        jn   f1
        x"0D53",  -- 253        ld   ax+3[y]
        x"C101",  -- 254        jmp  f2
        x"0D53",  -- 255 f1     ld   ax+3[y]
        x"3000",  -- 256        sub  one
        x"8DE1",  -- 257 f2     st   fl+1[y]
        x"004E",  -- 258        ld   cwh
        x"4D55",  -- 259        mul  ax+5[y]
        x"8DE3",  -- 260        st   fl+3[y]
        x"0206",  -- 261        ld   <ql
        x"8DE2",  -- 262        st   fl+2[y]
        x"004F",  -- 263        ld   ch
        x"4D56",  -- 264        mul  ax+6[y]
        x"8DE5",  -- 265        st   fl+5[y]
        x"0206",  -- 266        ld   <ql
        x"8DE4",  -- 267        st   fl+4[y]
        x"0D51",  -- 268        ld   ax+1[y]
        x"1D51",  -- 269        add  ax+1[y]
        x"8DF0",  -- 270        st   bl[y]
        x"D112",  -- 271        jn   b2
        x"0004",  -- 272        ld   zero
        x"C113",  -- 273        jmp  b3
        x"0001",  -- 274 b2     ld   mone
        x"8DF1",  -- 275 b3     st   bl+1[y]
        x"004D",  -- 276        ld   cw
        x"4D55",  -- 277        mul  ax+5[y]
        x"8DF3",  -- 278        st   bl+3[y]
        x"0206",  -- 279        ld   <ql
        x"8DF2",  -- 280        st   bl+2[y]
        x"003F",  -- 281        ld   xv
        x"300A",  -- 282        sub  c8
        x"E0C0",  -- 283        jp   axl
        x"0003",  -- 284        ld   c7fff
        x"30D7",  -- 285        sub  e+7
        x"8048",  -- 286        st   w
        x"6030",  -- 287        mulq c045
        x"1031",  -- 288        add  c055
        x"8043",  -- 289        st   t
        x"0048",  -- 290        ld   w
        x"6043",  -- 291        mulq t
        x"8049",  -- 292        st   gw
        x"0003",  -- 293        ld   c7fff
        x"3055",  -- 294        sub  f15
        x"8044",  -- 295        st   u                   ; 1 - f: what is left of the dive's octave
        x"0055",  -- 296        ld   f15
        x"6055",  -- 297        mulq f15
        x"804C",  -- 298        st   fq
        x"0006",  -- 299        ld   c3
        x"803F",  -- 300 tr1    st   xv
        x"8310",  -- 301        st   >x
        x"0049",  -- 302        ld   gw
        x"6C90",  -- 303        mulq tgr[x]
        x"1C94",  -- 304        add  tcb[x]
        x"804A",  -- 305        st   be
        x"8C88",  -- 306        st   bq[x]
        x"5006",  -- 307        shr  3
        x"8043",  -- 308        st   t
        x"0026",  -- 309        ld   c5082
        x"3043",  -- 310        sub  t
        x"8C8C",  -- 311        st   lq[x]               ; 512 log2 of the radius in 1/2048 cell
        x"004A",  -- 312        ld   be
        x"104A",  -- 313        add  be
        x"8056",  -- 314        st   xx
        x"0004",  -- 315        ld   zero
        x"8057",  -- 316        st   rs
        x"C36F",  -- 317        jmp  exp
        x"0059",  -- 318 r1     ld   r
        x"602E",  -- 319        mulq c32604              ; the square of the radius and 5 % for the test
        x"8043",  -- 320        st   t
        x"003F",  -- 321        ld   xv
        x"8310",  -- 322        st   >x
        x"0C8C",  -- 323        ld   lq[x]
        x"8045",  -- 324        st   v
        x"003F",  -- 325        ld   xv
        x"100A",  -- 326        add  c8
        x"8310",  -- 327        st   >x
        x"0045",  -- 328        ld   v
        x"8302",  -- 329        st   >tb                 ; the log radius, by tribe
        x"003F",  -- 330        ld   xv
        x"8310",  -- 331        st   >x
        x"003D",  -- 332        ld   p0
        x"3000",  -- 333        sub  one
        x"D151",  -- 334        jn   tr7
        x"0C98",  -- 335        ld   sx[x]
        x"C152",  -- 336        jmp  tr8
        x"003F",  -- 337 tr7    ld   xv
        x"8310",  -- 338 tr8    st   >x
        x"0043",  -- 339        ld   t
        x"8302",  -- 340        st   >tb                 ; the test's square, by class and whether the grid's place among the seven is odd
        x"003F",  -- 341        ld   xv
        x"3000",  -- 342        sub  one
        x"E12C",  -- 343        jp   tr1
        x"0044",  -- 344        ld   u
        x"5008",  -- 345        shr  4
        x"8045",  -- 346        st   v
        x"000C",  -- 347        ld   c12
        x"8310",  -- 348        st   >x
        x"0045",  -- 349        ld   v
        x"8302",  -- 350        st   >tb
        x"004C",  -- 351        ld   fq                  ; the largest: 8 f squared octaves, and a quarter faster in radius than in the test
        x"5006",  -- 352        shr  3
        x"8043",  -- 353        st   t
        x"5004",  -- 354        shr  2
        x"1043",  -- 355        add  t
        x"8045",  -- 356        st   v
        x"0000",  -- 357        ld   one
        x"803F",  -- 358 sr1    st   xv
        x"103F",  -- 359        add  xv
        x"1000",  -- 360        add  one
        x"303D",  -- 361        sub  p0
        x"8310",  -- 362        st   >x
        x"0C88",  -- 363        ld   bq[x]
        x"804A",  -- 364        st   be
        x"D184",  -- 365        jn   sr7
        x"0044",  -- 366        ld   u
        x"5002",  -- 367        shr  1
        x"104A",  -- 368        add  be
        x"3003",  -- 369        sub  c7fff
        x"D174",  -- 370        jn   sr2
        x"0004",  -- 371        ld   zero
        x"1003",  -- 372 sr2    add  c7fff
        x"8043",  -- 373        st   t
        x"1043",  -- 374        add  t
        x"8056",  -- 375        st   xx
        x"0000",  -- 376        ld   one
        x"8057",  -- 377        st   rs
        x"C36F",  -- 378        jmp  exp
        x"0059",  -- 379 r2     ld   r
        x"602A",  -- 380        mulq c10977
        x"1059",  -- 381        add  r
        x"500A",  -- 382        shr  5
        x"8043",  -- 383        st   t
        x"5002",  -- 384        shr  1
        x"1043",  -- 385        add  t
        x"1005",  -- 386        add  c2
        x"C185",  -- 387        jmp  sr8
        x"0004",  -- 388 sr7    ld   zero
        x"8046",  -- 389 sr8    st   v1                  ; the sprouts' test (half as much again and 2: nothing lies behind them)
        x"003F",  -- 390        ld   xv
        x"103F",  -- 391        add  xv
        x"103D",  -- 392        add  p0
        x"8310",  -- 393        st   >x
        x"0C8C",  -- 394        ld   lq[x]
        x"804B",  -- 395        st   lr
        x"0C88",  -- 396        ld   bq[x]
        x"804A",  -- 397        st   be
        x"D1A6",  -- 398        jn   sr5
        x"0045",  -- 399        ld   v                   ; (never more than there is)
        x"304B",  -- 400        sub  lr
        x"1005",  -- 401        add  c2
        x"D196",  -- 402        jn   sr9
        x"004B",  -- 403        ld   lr
        x"3005",  -- 404        sub  c2
        x"8045",  -- 405        st   v
        x"004C",  -- 406 sr9    ld   fq
        x"104A",  -- 407        add  be
        x"3003",  -- 408        sub  c7fff
        x"D19B",  -- 409        jn   sr4
        x"0004",  -- 410        ld   zero
        x"1003",  -- 411 sr4    add  c7fff
        x"8043",  -- 412        st   t
        x"1043",  -- 413        add  t
        x"8056",  -- 414        st   xx
        x"0005",  -- 415        ld   c2
        x"8057",  -- 416        st   rs
        x"C36F",  -- 417        jmp  exp
        x"0059",  -- 418 r3     ld   r
        x"602E",  -- 419        mulq c32604
        x"8047",  -- 420        st   v2
        x"C1A8",  -- 421        jmp  sr6
        x"0004",  -- 422 sr5    ld   zero
        x"8047",  -- 423        st   v2
        x"003F",  -- 424 sr6    ld   xv
        x"1007",  -- 425        add  c4
        x"8310",  -- 426        st   >x
        x"0046",  -- 427        ld   v1
        x"8302",  -- 428        st   >tb
        x"003F",  -- 429        ld   xv
        x"1008",  -- 430        add  c6
        x"8310",  -- 431        st   >x
        x"0047",  -- 432        ld   v2
        x"8302",  -- 433        st   >tb
        x"003F",  -- 434        ld   xv
        x"3000",  -- 435        sub  one
        x"E166",  -- 436        jp   sr1
        x"000D",  -- 437        ld   c13
        x"8310",  -- 438        st   >x
        x"0045",  -- 439        ld   v
        x"8302",  -- 440        st   >tb
        x"005E",  -- 441        ld   e2
        x"5006",  -- 442        shr  3
        x"8248",  -- 443        st   >sp
        x"00D5",  -- 444        ld   e+5
        x"6039",  -- 445        mulq ckg
        x"8224",  -- 446        st   >kg
        x"00D4",  -- 447        ld   e+4
        x"60AF",  -- 448        mulq cdk
        x"8043",  -- 449        st   t
        x"00B7",  -- 450        ld   cm8192
        x"3043",  -- 451        sub  t
        x"3043",  -- 452        sub  t
        x"8044",  -- 453        st   dd
        x"4010",  -- 454        mul  c16
        x"0206",  -- 455        ld   <ql
        x"5002",  -- 456        shr  1
        x"E1CB",  -- 457        jp   dn1
        x"3002",  -- 458        sub  cmin
        x"8043",  -- 459 dn1    st   t                   ; what is left of the lot, 32768 = all of it
        x"6043",  -- 460        mulq t
        x"60BF",  -- 461        mulq c2560
        x"8045",  -- 462        st   v
        x"000F",  -- 463        ld   c15
        x"8310",  -- 464        st   >x
        x"0043",  -- 465        ld   t
        x"5006",  -- 466        shr  3
        x"3044",  -- 467        sub  dd
        x"30C7",  -- 468        sub  c4096
        x"1045",  -- 469        add  v
        x"8302",  -- 470        st   >tb
        x"0055",  -- 471        ld   f15
        x"6021",  -- 472        mulq c3072
        x"102B",  -- 473        add  c13824
        x"8043",  -- 474        st   t
        x"0000",  -- 475        ld   one
        x"803F",  -- 476 dl1    st   xv
        x"0043",  -- 477        ld   t
        x"1021",  -- 478        add  c3072
        x"5014",  -- 479        shr  10
        x"8046",  -- 480        st   v1
        x"0043",  -- 481        ld   t
        x"5014",  -- 482        shr  10
        x"8047",  -- 483        st   v2
        x"0043",  -- 484        ld   t
        x"1028",  -- 485        add  c6144
        x"5014",  -- 486        shr  10
        x"4014",  -- 487        mul  c32
        x"0206",  -- 488        ld   <ql
        x"1046",  -- 489        add  v1
        x"4014",  -- 490        mul  c32
        x"0206",  -- 491        ld   <ql
        x"1047",  -- 492        add  v2
        x"8045",  -- 493        st   v
        x"0043",  -- 494        ld   t
        x"1029",  -- 495        add  c9216
        x"8043",  -- 496        st   t
        x"003F",  -- 497        ld   xv
        x"3000",  -- 498        sub  one
        x"D1F8",  -- 499        jn   dl2
        x"0045",  -- 500        ld   v
        x"8281",  -- 501        st   >d0
        x"0004",  -- 502        ld   zero
        x"C1DC",  -- 503        jmp  dl1
        x"0045",  -- 504 dl2    ld   v
        x"8250",  -- 505        st   >d1
        x"8308",  -- 506        st   >go                 ; the view's numbers are all there: the field's start is added up
        x"0003",  -- 507        ld   c7fff
        x"30D3",  -- 508        sub  e+3
        x"8043",  -- 509        st   t
        x"30D3",  -- 510        sub  e+3
        x"E202",  -- 511        jp   px1                 ; the knob is in its lower half
        x"0043",  -- 512        ld   t
        x"C203",  -- 513        jmp  px2
        x"00D3",  -- 514 px1    ld   e+3
        x"8043",  -- 515 px2    st   t
        x"1043",  -- 516        add  t
        x"8048",  -- 517        st   px
        x"6048",  -- 518        mulq px
        x"8043",  -- 519        st   t                   ; x squared
        x"1048",  -- 520        add  px
        x"5002",  -- 521        shr  1
        x"8061",  -- 522        st   xh                  ; about x^1.5
        x"0043",  -- 523        ld   t
        x"6020",  -- 524        mulq c2809
        x"101C",  -- 525        add  c187
        x"8080",  -- 526        st   gst                 ; the hue's step from shade to shade: (0.02 + 0.30 x^2) / 7
        x"6025",  -- 527        mulq c4915
        x"1080",  -- 528        add  gst
        x"1080",  -- 529        add  gst
        x"1080",  -- 530        add  gst
        x"8083",  -- 531        st   g45+1               ; and what the first shade is back by: 0.45 of the run
        x"0004",  -- 532        ld   zero
        x"3083",  -- 533        sub  g45+1
        x"8082",  -- 534        st   g45
        x"0004",  -- 535        ld   zero
        x"3080",  -- 536        sub  gst
        x"8081",  -- 537        st   gst+1
        x"00D3",  -- 538        ld   e+3
        x"10D3",  -- 539        add  e+3
        x"3157",  -- 540        sub  chu
        x"8062",  -- 541        st   hu
        x"0048",  -- 542        ld   px
        x"6023",  -- 543        mulq c4301
        x"1024",  -- 544        add  c4444
        x"8063",  -- 545        st   c1v                 ; 7168 (0.62 + 0.60 x)
        x"0022",  -- 546        ld   c3226
        x"8064",  -- 547        st   ya
        x"0048",  -- 548        ld   px
        x"601E",  -- 549        mulq c1935
        x"8043",  -- 550        st   t
        x"0064",  -- 551        ld   ya
        x"3043",  -- 552        sub  t
        x"8064",  -- 553        st   ya                  ; the darkest shade: 0.10 - 0.06 x, 32256 = white
        x"0048",  -- 554        ld   px
        x"601E",  -- 555        mulq c1935
        x"102D",  -- 556        add  c26772
        x"8065",  -- 557        st   dy                  ; and how far to the lightest: 0.83 + 0.06 x
        x"0009",  -- 558        ld   c7                  ; for every shade: where between the two (sk), how much colour (qk)
        x"803F",  -- 559 ps1    st   xv
        x"8310",  -- 560        st   >x
        x"0048",  -- 561        ld   px
        x"6D18",  -- 562        mulq sdq[x]
        x"1D10",  -- 563        add  sl9[x]
        x"8CD8",  -- 564        st   sk[x]
        x"0048",  -- 565        ld   px
        x"5006",  -- 566        shr  3
        x"1D20",  -- 567        add  env[x]
        x"8CE0",  -- 568        st   qk[x]
        x"003F",  -- 569        ld   xv
        x"3000",  -- 570        sub  one
        x"E22F",  -- 571        jp   ps1
        x"0009",  -- 572        ld   c7
        x"8041",  -- 573 pa1    st   rw                  ; the ramp
        x"8310",  -- 574        st   >x
        x"0061",  -- 575        ld   xh
        x"6CF0",  -- 576        mulq dw[x]
        x"1CE8",  -- 577        add  nat[x]
        x"1062",  -- 578        add  hu
        x"1482",  -- 579        add  g45[b]
        x"8066",  -- 580        st   hh                  ; the first shade's hue
        x"0480",  -- 581        ld   gst[b]
        x"8067",  -- 582        st   stp
        x"0048",  -- 583        ld   px
        x"6D00",  -- 584        mulq sd[x]
        x"1CF8",  -- 585        add  sa[x]
        x"8043",  -- 586        st   t
        x"0063",  -- 587        ld   c1v
        x"6043",  -- 588        mulq t
        x"8068",  -- 589        st   sgr
        x"0064",  -- 590        ld   ya
        x"6D08",  -- 591        mulq yr[x]
        x"8069",  -- 592        st   yar
        x"0065",  -- 593        ld   dy
        x"6D08",  -- 594        mulq yr[x]
        x"806A",  -- 595        st   dyr
        x"0041",  -- 596        ld   rw
        x"1041",  -- 597        add  rw
        x"8043",  -- 598        st   t
        x"1043",  -- 599        add  t
        x"8043",  -- 600        st   t
        x"1043",  -- 601        add  t
        x"103C",  -- 602        add  hb
        x"8060",  -- 603        st   dst
        x"0004",  -- 604        ld   zero
        x"8040",  -- 605 pa2    st   i                   ; the shade
        x"0066",  -- 606 pa2b   ld   hh
        x"8084",  -- 607        st   hx
        x"102C",  -- 608        add  c16384
        x"8085",  -- 609        st   hx+1
        x"0000",  -- 610        ld   one                 ; sine (0) and cosine (1) of the hue x the colour's strength -> Cr, Cb as 5 bits
        x"803F",  -- 611 pa3    st   xv
        x"8310",  -- 612        st   >x
        x"0484",  -- 613        ld   hx[b]
        x"D26A",  -- 614        jn   pa4
        x"0003",  -- 615        ld   c7fff
        x"3484",  -- 616        sub  hx[b]
        x"C26B",  -- 617        jmp  pa5
        x"3002",  -- 618 pa4    sub  cmin
        x"6484",  -- 619 pa5    mulq hx[b]
        x"8043",  -- 620        st   t
        x"0040",  -- 621        ld   i
        x"8310",  -- 622        st   >x
        x"0068",  -- 623        ld   sgr
        x"6CE0",  -- 624        mulq qk[x]
        x"6043",  -- 625        mulq t
        x"1014",  -- 626        add  c32
        x"500C",  -- 627        shr  6
        x"100F",  -- 628        add  c15
        x"E277",  -- 629        jp   pa6
        x"0004",  -- 630        ld   zero
        x"3013",  -- 631 pa6    sub  c30
        x"D27A",  -- 632        jn   pa7
        x"0004",  -- 633        ld   zero
        x"100F",  -- 634 pa7    add  c15                 ; -15 .. 15
        x"8043",  -- 635        st   t
        x"003F",  -- 636        ld   xv
        x"3000",  -- 637        sub  one
        x"D283",  -- 638        jn   pa8
        x"0043",  -- 639        ld   t
        x"8244",  -- 640        st   >cu
        x"0004",  -- 641        ld   zero
        x"C263",  -- 642        jmp  pa3
        x"0043",  -- 643 pa8    ld   t
        x"8230",  -- 644        st   >cv
        x"006A",  -- 645        ld   dyr
        x"6CD8",  -- 646        mulq sk[x]
        x"1069",  -- 647        add  yar
        x"101B",  -- 648        add  c256
        x"5012",  -- 649        shr  9
        x"8043",  -- 650        st   t
        x"0040",  -- 651        ld   i
        x"1060",  -- 652        add  dst
        x"8310",  -- 653        st   >x
        x"0043",  -- 654        ld   t
        x"8282",  -- 655        st   >pl
        x"0066",  -- 656        ld   hh
        x"1067",  -- 657        add  stp
        x"8066",  -- 658        st   hh
        x"0040",  -- 659        ld   i
        x"1000",  -- 660        add  one
        x"8040",  -- 661        st   i
        x"300A",  -- 662        sub  c8
        x"D25E",  -- 663        jn   pa2b
        x"0041",  -- 664        ld   rw
        x"3000",  -- 665        sub  one
        x"E23D",  -- 666        jp   pa1
        x"00D2",  -- 667        ld   e+2
        x"601A",  -- 668        mulq c144
        x"8072",  -- 669        st   gp
        x"0004",  -- 670        ld   zero
        x"3072",  -- 671        sub  gp
        x"8138",  -- 672        st   slw+8
        x"00D2",  -- 673        ld   e+2
        x"5012",  -- 674        shr  9
        x"8139",  -- 675        st   slw+9               ; the jaw of the face in a flower's middle: 4 rows
        x"0072",  -- 676        ld   gp
        x"100F",  -- 677        add  c15
        x"5008",  -- 678        shr  4
        x"8073",  -- 679        st   gww                 ; whole rows, and what they are too much
        x"1012",  -- 680        add  c28
        x"8076",  -- 681        st   l1                  ; the first row of the part that has moved in
        x"0073",  -- 682        ld   gww
        x"4010",  -- 683        mul  c16
        x"0206",  -- 684        ld   <ql
        x"3072",  -- 685        sub  gp
        x"401F",  -- 686        mul  c2048
        x"0206",  -- 687        ld   <ql
        x"8074",  -- 688        st   fg
        x"00D1",  -- 689        ld   e+1
        x"400E",  -- 690        mul  c14
        x"806B",  -- 691        st   kq                  ; between which two places of the row
        x"0206",  -- 692        ld   <ql
        x"5002",  -- 693        shr  1
        x"E2B8",  -- 694        jp   ou1
        x"3002",  -- 695        sub  cmin
        x"806C",  -- 696 ou1    st   fr
        x"606C",  -- 697        mulq fr
        x"8043",  -- 698        st   t
        x"606C",  -- 699        mulq fr
        x"8045",  -- 700        st   v
        x"0043",  -- 701        ld   t
        x"1043",  -- 702        add  t
        x"1043",  -- 703        add  t
        x"3045",  -- 704        sub  v
        x"3045",  -- 705        sub  v
        x"3003",  -- 706        sub  c7fff
        x"D2C5",  -- 707        jn   ou2
        x"0004",  -- 708        ld   zero
        x"1003",  -- 709 ou2    add  c7fff
        x"806C",  -- 710        st   fr                  ; and where between them, eased
        x"0006",  -- 711        ld   c3
        x"8041",  -- 712 ro1    st   rw
        x"1041",  -- 713        add  rw
        x"8043",  -- 714        st   t
        x"1043",  -- 715        add  t
        x"8043",  -- 716        st   t
        x"1043",  -- 717        add  t
        x"106B",  -- 718        add  kq
        x"101D",  -- 719        add  c192
        x"805F",  -- 720        st   src
        x"8310",  -- 721        st   >x
        x"020D",  -- 722        ld   <ky
        x"8045",  -- 723        st   v
        x"005F",  -- 724        ld   src
        x"1000",  -- 725        add  one
        x"8310",  -- 726        st   >x
        x"020D",  -- 727        ld   <ky
        x"3045",  -- 728        sub  v
        x"8043",  -- 729        st   t
        x"006C",  -- 730        ld   fr
        x"6043",  -- 731        mulq t
        x"1045",  -- 732        add  v
        x"400A",  -- 733        mul  c8
        x"8071",  -- 734        st   kf                  ; the place in the family: between kf and kf + 1,
        x"0206",  -- 735        ld   <ql
        x"5002",  -- 736        shr  1
        x"E2E3",  -- 737        jp   ro2
        x"3002",  -- 738        sub  cmin
        x"8070",  -- 739 ro2    st   qf                  ; this far
        x"0071",  -- 740        ld   kf
        x"4016",  -- 741        mul  c64
        x"0206",  -- 742        ld   <ql
        x"805F",  -- 743        st   src                 ; their rows in the table of shapes, a byte each
        x"0071",  -- 744        ld   kf
        x"3000",  -- 745        sub  one
        x"D2ED",  -- 746        jn   ro3
        x"0003",  -- 747        ld   c7fff
        x"C2EF",  -- 748        jmp  ro4
        x"0070",  -- 749 ro3    ld   qf                  ; (squared: the eyes stay long)
        x"6070",  -- 750        mulq qf
        x"6017",  -- 751 ro4    mulq c85                 ; how much of a bone it is: by this much (x 8) a skull's dark places are smaller
        x"5002",  -- 752        shr  1
        x"8047",  -- 753        st   v2
        x"0071",  -- 754        ld   kf
        x"8310",  -- 755        st   >x
        x"0CA0",  -- 756        ld   grt[x]
        x"8045",  -- 757        st   v
        x"0CA4",  -- 758        ld   grt1[x]
        x"3045",  -- 759        sub  v
        x"8043",  -- 760        st   t
        x"0070",  -- 761        ld   qf
        x"6043",  -- 762        mulq t
        x"1045",  -- 763        add  v
        x"5010",  -- 764        shr  8
        x"E2FF",  -- 765        jp   ro5                 ; the notch in a bone's end: not before it is nearly a bone
        x"0004",  -- 766        ld   zero
        x"8046",  -- 767 ro5    st   v1
        x"0041",  -- 768        ld   rw
        x"8310",  -- 769        st   >x
        x"0046",  -- 770        ld   v1
        x"8D30",  -- 771        st   slw[x]
        x"0047",  -- 772        ld   v2
        x"8D34",  -- 773        st   slw+4[x]
        x"0C9C",  -- 774        ld   rpt[x]
        x"8042",  -- 775        st   rp
        x"0041",  -- 776        ld   rw
        x"5002",  -- 777        shr  1
        x"4016",  -- 778        mul  c64
        x"0206",  -- 779        ld   <ql
        x"103C",  -- 780        add  hb
        x"8060",  -- 781        st   dst
        x"0004",  -- 782        ld   zero
        x"806D",  -- 783        st   pv
        x"806F",  -- 784        st   dn
        x"0016",  -- 785        ld   c64                 ; the rows, from the last (64: only for the step) to the first
        x"8040",  -- 786 pt1    st   i
        x"3076",  -- 787        sub  l1
        x"D31C",  -- 788        jn   pt2
        x"0074",  -- 789        ld   fg                  ; moved in: between the row gw further out and the one after it
        x"8075",  -- 790        st   ff
        x"0004",  -- 791        ld   zero
        x"8077",  -- 792        st   mo
        x"0040",  -- 793        ld   i
        x"3073",  -- 794        sub  gww
        x"C329",  -- 795        jmp  pt4
        x"0004",  -- 796 pt2    ld   zero
        x"8075",  -- 797        st   ff
        x"8077",  -- 798        st   mo
        x"0040",  -- 799        ld   i
        x"3012",  -- 800        sub  c28
        x"D328",  -- 801        jn   pt3
        x"0071",  -- 802        ld   kf                  ; what opens
        x"3000",  -- 803        sub  one
        x"8077",  -- 804        st   mo
        x"0040",  -- 805        ld   i
        x"1011",  -- 806        add  c27
        x"C329",  -- 807        jmp  pt4
        x"0040",  -- 808 pt3    ld   i
        x"3015",  -- 809 pt4    sub  c63
        x"D32C",  -- 810        jn   pt5
        x"0004",  -- 811        ld   zero
        x"1015",  -- 812 pt5    add  c63
        x"105F",  -- 813        add  src
        x"8310",  -- 814        st   >x
        x"020D",  -- 815        ld   <ky
        x"8078",  -- 816        st   wd
        x"401B",  -- 817        mul  c256
        x"0206",  -- 818        ld   <ql
        x"5002",  -- 819        shr  1
        x"8079",  -- 820        st   lo                  ; the low byte: the one nearer to the skull. 128 a step of two, 0 in the middle of the range
        x"0077",  -- 821        ld   mo
        x"E339",  -- 822        jp   pt6
        x"002F",  -- 823        ld   cmo                 ; between a skull's jaws: as wide as they are
        x"8079",  -- 824        st   lo
        x"0078",  -- 825 pt6    ld   wd
        x"5002",  -- 826        shr  1
        x"3079",  -- 827        sub  lo
        x"8043",  -- 828        st   t
        x"0070",  -- 829        ld   qf
        x"6043",  -- 830        mulq t
        x"1079",  -- 831        add  lo
        x"8045",  -- 832        st   v
        x"006D",  -- 833        ld   pv
        x"3045",  -- 834        sub  v
        x"8043",  -- 835        st   t
        x"0075",  -- 836        ld   ff
        x"6043",  -- 837        mulq t
        x"1045",  -- 838        add  v
        x"102C",  -- 839        add  c16384
        x"806E",  -- 840        st   d                   ; the width, 64 x
        x"0045",  -- 841        ld   v
        x"806D",  -- 842        st   pv
        x"006F",  -- 843        ld   dn
        x"306E",  -- 844        sub  d
        x"1019",  -- 845        add  c128
        x"5010",  -- 846        shr  8
        x"1016",  -- 847        add  c64
        x"E352",  -- 848        jp   pt7
        x"0004",  -- 849        ld   zero
        x"3018",  -- 850 pt7    sub  c127
        x"D355",  -- 851        jn   pt8
        x"0004",  -- 852        ld   zero
        x"1015",  -- 853 pt8    add  c63
        x"8230",  -- 854        st   >cv                 ; the step to the next row in fours, -64 .. 63
        x"0040",  -- 855        ld   i
        x"3016",  -- 856        sub  c64
        x"E364",  -- 857        jp   pt11
        x"0040",  -- 858        ld   i
        x"1060",  -- 859        add  dst
        x"8310",  -- 860        st   >x
        x"0042",  -- 861        ld   rp
        x"D362",  -- 862        jn   pt10
        x"006E",  -- 863        ld   d
        x"8290",  -- 864        st   >pf0
        x"C364",  -- 865        jmp  pt11
        x"006E",  -- 866 pt10   ld   d
        x"8288",  -- 867        st   >pf1
        x"006E",  -- 868 pt11   ld   d
        x"806F",  -- 869        st   dn
        x"0040",  -- 870        ld   i
        x"3000",  -- 871        sub  one
        x"E312",  -- 872        jp   pt1
        x"0041",  -- 873        ld   rw
        x"3000",  -- 874        sub  one
        x"E2C8",  -- 875        jp   ro1
        x"0000",  -- 876        ld   one
        x"803A",  -- 877        st   done
        x"C36E",  -- 878 halt   jmp  halt
        x"0056",  -- 879 exp    ld   xx
        x"4010",  -- 880        mul  c16
        x"8310",  -- 881        st   >x
        x"0206",  -- 882        ld   <ql
        x"5002",  -- 883        shr  1
        x"E376",  -- 884        jp   ex1
        x"3002",  -- 885        sub  cmin
        x"8058",  -- 886 ex1    st   g
        x"6035",  -- 887        mulq cb
        x"8043",  -- 888        st   t
        x"0034",  -- 889        ld   ca
        x"3043",  -- 890        sub  t
        x"8043",  -- 891        st   t
        x"0058",  -- 892        ld   g
        x"6043",  -- 893        mulq t
        x"8043",  -- 894        st   t
        x"0003",  -- 895        ld   c7fff
        x"3043",  -- 896        sub  t
        x"6D40",  -- 897        mulq pw[x]
        x"8059",  -- 898        st   r
        x"0057",  -- 899        ld   rs
        x"D06A",  -- 900        jn   r0
        x"3000",  -- 901        sub  one
        x"D13E",  -- 902        jn   r1
        x"3000",  -- 903        sub  one
        x"D17B",  -- 904        jn   r2
        x"C1A2",  -- 905        jmp  r3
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
        x"0009",  -- 011 c9
        x"000C",  -- 012 c12
        x"000D",  -- 013 c13
        x"000E",  -- 014 c14
        x"000F",  -- 015 c15
        x"0010",  -- 016 c16
        x"001B",  -- 017 c27
        x"001C",  -- 018 c28
        x"001E",  -- 019 c30
        x"0020",  -- 020 c32
        x"003F",  -- 021 c63
        x"0040",  -- 022 c64
        x"0055",  -- 023 c85
        x"007F",  -- 024 c127
        x"0080",  -- 025 c128
        x"0090",  -- 026 c144
        x"0100",  -- 027 c256
        x"00BB",  -- 028 c187
        x"00C0",  -- 029 c192
        x"078F",  -- 030 c1935
        x"0800",  -- 031 c2048
        x"0AF9",  -- 032 c2809
        x"0C00",  -- 033 c3072
        x"0C9A",  -- 034 c3226
        x"10CD",  -- 035 c4301
        x"115C",  -- 036 c4444
        x"1333",  -- 037 c4915
        x"13DA",  -- 038 c5082
        x"17B4",  -- 039 c6068
        x"1800",  -- 040 c6144
        x"2400",  -- 041 c9216
        x"2AE1",  -- 042 c10977
        x"3600",  -- 043 c13824
        x"4000",  -- 044 c16384
        x"6894",  -- 045 c26772
        x"7F5C",  -- 046 c32604
        x"2B00",  -- 047 cmo
        x"399A",  -- 048 c045
        x"4666",  -- 049 c055
        x"1CCD",  -- 050 k225
        x"6312",  -- 051 k774
        x"55F7",  -- 052 ca
        x"15F7",  -- 053 cb
        x"006E",  -- 054 cdv
        x"0013",  -- 055 ctu
        x"2CC2",  -- 056 cpn
        x"0038",  -- 057 ckg
        x"0000",  -- 058 done
        x"0000",  -- 059 bk
        x"0080",  -- 060 hb
        x"0000",  -- 061 p0
        x"0000",  -- 062 pn
        x"0000",  -- 063 xv
        x"0000",  -- 064 i
        x"0000",  -- 065 rw
        x"0000",  -- 066 rp
        x"0000",  -- 067 t
        x"0000",  -- 068 u,dd
        x"0000",  -- 069 v
        x"0000",  -- 070 v1
        x"0000",  -- 071 v2
        x"0000",  -- 072 w,px
        x"0000",  -- 073 gw
        x"0000",  -- 074 be
        x"0000",  -- 075 lr
        x"0000",  -- 076 fq
        x"0780",  -- 077 cw
        x"03C0",  -- 078 cwh
        x"0438",  -- 079 ch
        x"4000",  -- 080 hq
        x"1C72",  -- 081 vq
        x"0000",  -- 082 zf
        x"0000",  -- 083 cyf
        x"0003",  -- 084 ev
        x"4000",  -- 085 f15
        x"0000",  -- 086 xx
        x"0000",  -- 087 rs
        x"0000",  -- 088 g
        x"0000",  -- 089 r
        x"1AD2",  -- 090 z
        x"0000",  -- 091 zh
        x"0000",  -- 092 zl
        x"0826",  -- 093 ang
        x"0000",  -- 094 e2
        x"0000",  -- 095 src
        x"0000",  -- 096 dst
        x"0000",  -- 097 xh
        x"0000",  -- 098 hu
        x"0000",  -- 099 c1v
        x"0000",  -- 100 ya
        x"0000",  -- 101 dy
        x"0000",  -- 102 hh
        x"0000",  -- 103 stp
        x"0000",  -- 104 sgr
        x"0000",  -- 105 yar
        x"0000",  -- 106 dyr
        x"0000",  -- 107 kq
        x"0000",  -- 108 fr
        x"0000",  -- 109 pv
        x"0000",  -- 110 d
        x"0000",  -- 111 dn
        x"0000",  -- 112 qf
        x"0000",  -- 113 kf
        x"0000",  -- 114 gp
        x"0000",  -- 115 gww
        x"0000",  -- 116 fg
        x"0000",  -- 117 ff
        x"001C",  -- 118 l1
        x"0000",  -- 119 mo
        x"0000",  -- 120 wd
        x"0000",  -- 121 lo
        x"0080",  -- 122 hbt
        x"0000",  -- 123 
        x"0000",  -- 124 an
        x"0000",  -- 125 
        x"0000",  -- 126 sn
        x"0000",  -- 127 
        x"0000",  -- 128 gst
        x"0000",  -- 129 
        x"0000",  -- 130 g45
        x"0000",  -- 131 
        x"0000",  -- 132 hx
        x"0000",  -- 133 
        x"0000",  -- 134 
        x"0000",  -- 135 
        x"0000",  -- 136 bq
        x"0000",  -- 137 
        x"0000",  -- 138 
        x"0000",  -- 139 
        x"0000",  -- 140 lq
        x"0000",  -- 141 
        x"0000",  -- 142 
        x"0000",  -- 143 
        x"1000",  -- 144 tgr
        x"1666",  -- 145 
        x"1CCD",  -- 146 
        x"2333",  -- 147 
        x"0000",  -- 148 tcb
        x"0000",  -- 149 
        x"0400",  -- 150 
        x"0400",  -- 151 
        x"0001",  -- 152 sx
        x"0000",  -- 153 
        x"0003",  -- 154 
        x"0002",  -- 155 
        x"0000",  -- 156 rpt
        x"FFFF",  -- 157 
        x"0000",  -- 158 
        x"FFFF",  -- 159 
        x"C700",  -- 160 grt
        x"1300",  -- 161 
        x"0E80",  -- 162 
        x"0000",  -- 163 
        x"1300",  -- 164 grt1
        x"0E80",  -- 165 
        x"0A00",  -- 166 
        x"0000",  -- 167 
        x"0780",  -- 168 tw
        x"0780",  -- 169 
        x"0500",  -- 170 
        x"02D0",  -- 171 
        x"02D0",  -- 172 
        x"02D0",  -- 173 
        x"02D0",  -- 174 
        x"7000",  -- 175 cdk
        x"0438",  -- 176 th
        x"021C",  -- 177 
        x"02D0",  -- 178 
        x"01E0",  -- 179 
        x"00F0",  -- 180 
        x"0240",  -- 181 
        x"0120",  -- 182 
        x"E000",  -- 183 cm8192
        x"4000",  -- 184 thq
        x"4000",  -- 185 
        x"6000",  -- 186 
        x"7FFF",  -- 187 
        x"7FFF",  -- 188 
        x"7FFF",  -- 189 
        x"7FFF",  -- 190 
        x"0A00",  -- 191 c2560
        x"1C72",  -- 192 tvq
        x"38E4",  -- 193 
        x"2AAB",  -- 194 
        x"4000",  -- 195 
        x"7FFF",  -- 196 
        x"3555",  -- 197 
        x"6AAB",  -- 198 
        x"1000",  -- 199 c4096
        x"0000",  -- 200 h
        x"2480",  -- 201 
        x"0000",  -- 202 
        x"0660",  -- 203 
        x"6E00",  -- 204 
        x"7FE0",  -- 205 
        x"0000",  -- 206 
        x"6CC0",  -- 207 
        x"0000",  -- 208 e
        x"2480",  -- 209 
        x"0000",  -- 210 
        x"0660",  -- 211 
        x"6E00",  -- 212 
        x"7FE0",  -- 213 
        x"0000",  -- 214 
        x"6CC0",  -- 215 
        x"0000",  -- 216 sk
        x"0000",  -- 217 
        x"0000",  -- 218 
        x"0000",  -- 219 
        x"0000",  -- 220 
        x"0000",  -- 221 
        x"0000",  -- 222 
        x"0000",  -- 223 
        x"0000",  -- 224 qk
        x"0000",  -- 225 
        x"0000",  -- 226 
        x"0000",  -- 227 
        x"0000",  -- 228 
        x"0000",  -- 229 
        x"0000",  -- 230 
        x"0000",  -- 231 
        x"6B85",  -- 232 nat
        x"6666",  -- 233 
        x"4A3D",  -- 234 
        x"999A",  -- 235 
        x"E666",  -- 236 
        x"2148",  -- 237 
        x"6B85",  -- 238 
        x"07AE",  -- 239 
        x"0000",  -- 240 dw
        x"EE14",  -- 241 
        x"E8F6",  -- 242 
        x"147B",  -- 243 
        x"0000",  -- 244 
        x"F333",  -- 245 
        x"0000",  -- 246 
        x"11EC",  -- 247 
        x"1EB8",  -- 248 sa
        x"4666",  -- 249 
        x"6CCC",  -- 250 
        x"3999",  -- 251 
        x"4000",  -- 252 
        x"4666",  -- 253 
        x"170A",  -- 254 
        x"170A",  -- 255 
        x"6147",  -- 256 sd
        x"3999",  -- 257 
        x"1333",  -- 258 
        x"4666",  -- 259 
        x"4000",  -- 260 
        x"3999",  -- 261 
        x"68F5",  -- 262 
        x"35C2",  -- 263 
        x"7FFF",  -- 264 yr
        x"7FFF",  -- 265 
        x"7FFF",  -- 266 
        x"7FFF",  -- 267 
        x"7FFF",  -- 268 
        x"7FFF",  -- 269 
        x"7FFF",  -- 270 
        x"1333",  -- 271 
        x"0000",  -- 272 sl9
        x"1637",  -- 273 
        x"2973",  -- 274 
        x"3BB5",  -- 275 
        x"4D5A",  -- 276 
        x"5E8E",  -- 277 
        x"6F6A",  -- 278 
        x"7FFF",  -- 279 
        x"0000",  -- 280 sdq
        x"F771",  -- 281 
        x"F4DB",  -- 282 
        x"F49A",  -- 283 
        x"F5E7",  -- 284 
        x"F85F",  -- 285 
        x"FBCA",  -- 286 
        x"0000",  -- 287 
        x"2333",  -- 288 env
        x"35B7",  -- 289 
        x"3DF9",  -- 290 
        x"3FE0",  -- 291 
        x"3B71",  -- 292 
        x"3076",  -- 293 
        x"2333",  -- 294 
        x"2333",  -- 295 
        x"0000",  -- 296 
        x"0000",  -- 297 
        x"0000",  -- 298 
        x"0000",  -- 299 
        x"0000",  -- 300 
        x"0000",  -- 301 
        x"0000",  -- 302 
        x"0000",  -- 303 
        x"0000",  -- 304 slw
        x"0000",  -- 305 
        x"0000",  -- 306 
        x"0000",  -- 307 
        x"0000",  -- 308 
        x"0000",  -- 309 
        x"0000",  -- 310 
        x"0000",  -- 311 
        x"0000",  -- 312 
        x"0000",  -- 313 
        x"0000",  -- 314 
        x"0000",  -- 315 
        x"0000",  -- 316 
        x"0000",  -- 317 
        x"0000",  -- 318 
        x"0000",  -- 319 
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
        x"0CC0",  -- 343 chu
        x"0000",  -- 344 ax8
        x"0000",  -- 345 
        x"CDA3",  -- 346 
        x"0063",  -- 347 
        x"0000",  -- 348 
        x"0000",  -- 349 
        x"0000",  -- 350 
        x"0000",  -- 351 
        x"0000",  -- 352 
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
        x"0000",  -- 384 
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

    signal s_lvq, s_c2xq, s_c2yq, s_lrq, s_plq, s_pmq, s_pgq, s_kyq, s_foq : std_logic_vector(15 downto 0) := (others => '0');

    signal s_mpq : std_logic_vector(3 downto 0) := (others => '0');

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
    signal s1_y : unsigned(9 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s_av5  : std_logic := '0';
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '0');        -- the pixel at t5
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11

    -- syncs and avid on their way out
    signal p_av   : std_logic_vector(C_LAT - 1 downto 38) := (others => '0');
    signal p_hs   : std_logic_vector(C_LAT - 1 downto 45) := (others => '1');
    signal p_vs   : std_logic_vector(C_LAT - 1 downto 44) := (others => '1');
    signal fx_vs  : std_logic;                                         -- vsync from the first flower's ring

    -- the view
    signal q_dx, q_dy : signed(16 downto 0) := (others => '0');      -- a step across
    signal xa, ya, x_op, y_op : unsigned(29 downto 0) := (others => '0');
    signal a_d0   : std_logic_vector(1 downto 0) := "00";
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
    type t_sq  is array (5 to 10) of unsigned(13 downto 0);
    type t_sqa is array (0 to 1) of t_sq;
    signal q_s    : t_sqa := (others => (others => (others => '0')));     -- the squares / 2^(k - 3): k + 4 bits
    signal h_a, h_b, h_a1, h_b1, h_a2, h_b2, h_a3, h_b3 : std_logic_vector(5 to 10) := (others => '0');

    -- hashes
    type t_al  is array (0 to 5) of unsigned(3 downto 0);
    type t_v14 is array (0 to 5) of unsigned(13 downto 0);
    signal s_al   : t_al := (others => (others => '0'));
    signal hx_d1, hx_d2, hx_d3, hy_d1, hy_d2, hy_d3 : unsigned(12 downto 0) := (others => '0');
    signal h_v1, h_v2, h_c : t_v14 := (others => (others => '0'));
    signal s_hit  : std_logic_vector(0 to 5) := (others => '0');

    -- the two flowers at t12: the hash, how far the cell is from the smallest, is there one, a sprout, one of the largest
    type t_u14x2 is array (0 to 1) of unsigned(13 downto 0);
    type t_u3x2  is array (0 to 1) of unsigned(2 downto 0);
    signal r_c    : t_u14x2 := (others => (others => '0'));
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
    type t_u9x2  is array (0 to 1) of unsigned(8 downto 0);
    type t_u10x2 is array (0 to 1) of unsigned(9 downto 0);
    type t_u4x2  is array (0 to 1) of unsigned(3 downto 0);
    type t_v7x2  is array (0 to 1) of std_logic_vector(6 downto 0);

    -- what the two flowers hand on at t31: does it cover the pixel, which whorl, the place across the thing there and how far inside its
    -- edge, its row, is it the face's place, the shadow on it, how near the pixel is to its edge
    signal fx_cv, fx_od, fx_h : std_logic_vector(0 to 1) := "00";
    signal fx_x, fx_z : t_u9x2 := (others => (others => '0'));
    signal fx_rf  : t_u10x2 := (others => (others => '0'));
    signal fx_sh, fx_nz : t_u3x2 := (others => "111");
    signal fx_lw  : t_v7x2;                                              -- t22: two colours, ramp (3), grid (3: 0 the smallest)
    signal fx_t   : std_logic;                                           -- t22: three discs or more hold the pixel
    -- the second pipeline's answer for the pixel before (t32)
    signal y_cv, y_od, y_h, y_t : std_logic := '0';
    signal y_x, y_z : unsigned(8 downto 0) := (others => '0');
    signal y_rf   : unsigned(9 downto 0) := (others => '0');
    signal y_sh   : unsigned(2 downto 0) := "111";
    signal y_lw   : std_logic_vector(6 downto 0) := (others => '0');

    -- the flower chosen, t32
    signal x_cov, x_od, x_h : std_logic := '0';
    signal x_x, x_z : unsigned(8 downto 0) := (others => '0');
    signal x_rf   : unsigned(9 downto 0) := (others => '0');
    signal x_sh   : unsigned(2 downto 0) := "111";
    signal x_lw   : std_logic_vector(6 downto 0) := (others => '0');

    -- the thing the pixel is on: t33 j_*, t34 k_*, t35 o_*, t36 r_*, t37 z_*
    signal j_t    : unsigned(9 downto 0) := (others => '0');             -- the place along it, 1/16 row
    signal j_x, j_z : unsigned(8 downto 0) := (others => '0');
    signal j_low, j_h : std_logic := '0';
    signal j_pn   : unsigned(5 downto 0) := (others => '0');
    signal k_dx   : signed(9 downto 0) := (others => '0');
    signal k_fr, k_zn : unsigned(3 downto 0) := (others => '0');
    signal k_ma   : unsigned(9 downto 0) := (others => '0');
    signal k_ns   : unsigned(9 downto 0) := (others => '0');
    signal k_tm   : unsigned(2 downto 0) := "000";
    signal k_rm, k_sk, k_ln, k_md, k_hp, k_ey, k_jw : std_logic := '0';
    signal o_ba   : signed(10 downto 0) := (others => '0');
    signal o_pr   : signed(8 downto 0) := (others => '0');
    signal o_dm   : unsigned(4 downto 0) := (others => '0');
    signal o_rm, o_sk, o_ln, o_md, o_hp, o_ey, o_jw : std_logic := '0';
    signal m_fs   : signed(10 downto 0) := (others => '0');
    signal m_tn, z_tn : unsigned(4 downto 0) := (others => '0');
    signal m_ln, m_md, m_hp, m_ey, m_jw, z_ln, z_dk, z_ho : std_logic := '0';
    type t_pnq is array (34 to 36) of unsigned(5 downto 0);
    signal k_pn   : t_pnq := (others => (others => '0'));                -- a skull's dark places are smaller by this much (x 8); the face: the hollow's shade
    type t_flq is array (33 to 37) of std_logic_vector(7 downto 0);
    signal j_fl   : t_flq := (others => (others => '0'));                -- a flower there, the face's place, shadow (3), ramp (3)

    -- shade and colour
    signal i_q    : std_logic_vector(12 downto 0) := (others => '0');                 -- ramp (3), light class (2), shadow (3), shade (5)
    signal i_pa   : unsigned(7 downto 0);
    signal i_gl, i_gg, i_y : unsigned(5 downto 0) := (others => '0');
    signal i_u, i_v : signed(4 downto 0) := (others => '0');
    signal i_py   : unsigned(11 downto 0) := (others => '0');
    signal i_pu, i_pv : signed(10 downto 0) := (others => '0');

    -- the camera
    type t_lvd is array (33 to 36) of std_logic_vector(3 downto 0);
    signal g_lv   : t_lvd := (others => "0000");                         -- a flower there, its grid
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
    signal w_x, w_go, w_dy, w_tb, w_dx, w_pf0, w_pf1, w_sl, w_pl, w_d0, w_d1, w_sp, w_ee, w_bk, w_kg, w_cu, w_cv : std_logic;
    -- the low parts of a word the processor writes into a table: a width's step (q_v), a colour's Cb (q_u) and Cr (q_v)
    signal q_u    : std_logic_vector(4 downto 0) := (others => '0');
    signal q_v    : std_logic_vector(6 downto 0) := (others => '0');
    -- the four tribes of flowers (size class x the grid's number odd / even), each with a size of its own
    type t_u12x4 is array (0 to 3) of unsigned(11 downto 0);
    signal s_ttr  : t_u12x4 := (others => (others => '0'));          -- the test's square / 2: class a on grids of even k, of odd k; class b
    signal s_tsa, s_tsb : unsigned(9 downto 0) := (others => '0');   -- the sprouts'
    signal s_tza, s_tzb : unsigned(11 downto 0) := (others => '0');  -- the largest grid's, / 2
    signal s_lrr  : t_u12x4 := (others => (others => '0'));          -- a tribe's log radius / 2 (class & the grid's own number odd)
    signal s_gs   : unsigned(11 downto 0) := (others => '0');        -- what a sprout's log radius lacks
    signal s_gz   : unsigned(12 downto 0) := (others => '0');        -- what one of the largest grid lacks
    signal s_bk   : std_logic := '0';                                -- which bank of the written tables is shown
    type t_dla is array (0 to 7) of std_logic_vector(4 downto 0);
    signal s_dla  : t_dla;
    signal s_dl0, s_dl1 : std_logic_vector(14 downto 0) := (others => '1');   -- the built-in light of the grids: 5 bits each (grids 0 .. 2, 3 .. 5; the largest has all of it)
    signal s_sp   : unsigned(12 downto 0) := (others => '0');
    signal s_dn   : unsigned(3 downto 0) := to_unsigned(13, 4);      -- Density: the places are in sixteen lots; lots 0 .. s_dn hold a flower,
    signal s_gd   : unsigned(11 downto 0) := (others => '0');        -- and the flowers of lot s_dn are still growing: what their log radius lacks
    signal s_e    : unsigned(3 downto 0) := (others => '0');
    -- numbers of the four kinds of whorl (the grid's number odd, the whorl odd) and of the jaws
    type t_gr is array (0 to 3) of unsigned(4 downto 0);
    type t_pn is array (0 to 3) of unsigned(5 downto 0);
    signal s_gr   : t_gr := (others => (others => '0'));             -- half the width of the notch in a bone's end (x 4)
    signal s_pn   : t_pn := (others => (others => '0'));             -- how much of a bone it is: 0 a skull .. 42
    signal s_ng   : signed(8 downto 0) := (others => '0');           -- - how far a skull's jaw has moved in, 1/16 row
    signal s_hg   : unsigned(6 downto 0) := (others => '0');         -- how far the face's has moved out
    signal s_jg   : std_logic := '0';                                -- a bone's joint can be seen
    signal s_kg   : unsigned(5 downto 0) := (others => '0');

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- colour, Cb and Cr
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_ou0, s_ou1, s_ou2, s_ouf : signed(7 downto 0) := (others => '0');
    signal s_ov0, s_ov1, s_ov2, s_ovf : signed(7 downto 0) := (others => '0');
    type t_cd is array (1 to 6) of signed(7 downto 0);
    type t_yd is array (1 to 4) of unsigned(9 downto 0);
    signal s_ud, s_vd : t_cd := (others => (others => '0'));         -- the colour's last six [1 2 1] values
    signal s_uw, s_vw : signed(9 downto 0) := (others => '0');       -- the colour smoothed wide
    signal s_yd   : t_yd := (others => (others => '0'));             -- light waits for it
    signal s_wide : std_logic := '1';                                -- an HD timing (720p, 1080i, 1080p)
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
            if s_cls = "000" or s_cls = "001" or s_cls = "010" then
                s_wide <= '1';
            else
                s_wide <= '0';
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
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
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
    -- The live picture's ring: written with light at t-1, syncs at t0, avid at t2; they come out 36 clocks later. The syncs then wait once
    -- more, in a free bit of the ring of the two flowers' colours (hsync) and of the first flower's own (vsync). Then flip-flops.
    ---------------------------------------------------------------------------
    p_rlv : process(clk)
    begin
        if rising_edge(clk) then
            r_lv(to_integer(s_wp)) <= "000" & std_logic_vector(s1_y) & g_avid & s2_vs & s2_hs;
            s_lvq <= r_lv(to_integer(s_wp - 35));
        end if;
    end process;

    p_syn : process(clk)
    begin
        if rising_edge(clk) then
            p_hs(C_LAT - 1 downto 46) <= p_hs(C_LAT - 2 downto 45);
            p_vs(C_LAT - 1 downto 45) <= p_vs(C_LAT - 2 downto 44);
            p_av(C_LAT - 1 downto 39) <= p_av(C_LAT - 2 downto 38);
            if p_av(39) = '1' and p_av(38) = '0' then                     -- a line has passed the palette
                b_y <= not b_y;
            end if;
        end if;
    end process;
    p_hs(45) <= s_lrq(15);
    p_vs(44) <= fx_vs;
    p_av(38) <= s_lvq(2);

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
            a_d0  <= a_d0(0) & g_go;                                        -- (light and syncs come out of their ring that much later)
            a_d1  <= a_d0(1);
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
                when "01"   => x_op(29 downto 16) <= (others => q_dx(16));
                               y_op(29 downto 16) <= (others => q_dy(16));
                when "11"   => x_op(29 downto 16) <= unsigned(s_pmq(13 downto 0));
                               y_op(29 downto 16) <= unsigned(s_pmq(13 downto 0));
                when others => x_op(29 downto 16) <= (others => '0');
                               y_op(29 downto 16) <= (others => '0');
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
        variable v_s5  : unsigned(10 downto 0);
        variable v_s6  : unsigned(12 downto 0);
        variable v_s7  : unsigned(14 downto 0);
        variable v_s8  : unsigned(16 downto 0);
        variable v_s9  : unsigned(18 downto 0);
        variable v_s10 : unsigned(20 downto 0);
        variable v_n   : unsigned(10 downto 0);
        variable v_e   : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            for a in 0 to 1 loop
                -- t6
                v_f   := q_f0(a);
                v_n   := not v_f;
                v_g4  := f_sq4(v_f(3 downto 0));
                v_g5  := f_gn(v_g4, v_f(3 downto 0), v_f(4));
                v_g6  := f_gn(v_g5, v_f(4 downto 0), v_f(5));
                v_s5  := f_sn(v_g5, v_n(4 downto 0), v_f(5));
                q_g6(a)   <= v_g6;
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
            -- (the upper ten bits of the sum are enough: a disc may be a little larger than its flower)
            for k in 6 to 9 loop
                v_e := resize(q_s(0)(k)(13 downto k - 5), 10) + resize(q_s(1)(k)(13 downto k - 5), 10);
                h_a(k) <= '0';
                h_b(k) <= '0';
                if v_e <= resize(s_ttr(k mod 2)(11 downto 4), 10) then
                    h_a(k) <= '1';
                end if;
                if v_e <= resize(s_ttr(2 + k mod 2)(11 downto 4), 10) then
                    h_b(k) <= '1';
                end if;
            end loop;
            v_e := q_s(0)(5)(9 downto 0) + q_s(1)(5)(9 downto 0);
            h_a(5)  <= '0';
            h_b(5)  <= '0';
            if v_e < s_tsa then
                h_a(5) <= '1';
            end if;
            if v_e < s_tsb then
                h_b(5) <= '1';
            end if;
            v_e := resize(q_s(0)(10)(13 downto 5), 10) + resize(q_s(1)(10)(13 downto 5), 10);
            h_a(10) <= '0';
            h_b(10) <= '0';
            if v_e < resize(s_tza(11 downto 4), 10) then
                h_a(10) <= '1';
            end if;
            if v_e < resize(s_tzb(11 downto 4), 10) then
                h_b(10) <= '1';
            end if;
            h_a1 <= h_a; h_a2 <= h_a1; h_a3 <= h_a2;
            h_b1 <= h_b; h_b2 <= h_b1; h_b3 <= h_b2;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Six hashes. The cell's number: 7 bits an axis, rounded (the flowers sit on the corners); the grid's number (s_al = octaves travelled
    -- + L, 4 bits) is the key. The place waits three stages, so that the hash's last round meets the disc tests: t9 key and first round,
    -- t10, t11 the hash in full (h_c) and: a flower is there (its lot of sixteen is one that Density fills), and its disc holds the pixel (s_hit).
    ---------------------------------------------------------------------------
    p_hash : process(clk)
        variable v_ix, v_iy : unsigned(6 downto 0);
        variable v_c : unsigned(13 downto 0);
        variable v_a, v_b, v_p : std_logic;
    begin
        if rising_edge(clk) then
            hx_d1 <= xa(29 downto 17); hx_d2 <= hx_d1; hx_d3 <= hx_d2;
            hy_d1 <= ya(29 downto 17); hy_d2 <= hy_d1; hy_d3 <= hy_d2;
            for L in 0 to 5 loop
                v_ix := hx_d3(12 - L downto 6 - L) + ("000000" & hx_d3(5 - L));
                v_iy := hy_d3(12 - L downto 6 - L) + ("000000" & hy_d3(5 - L));
                h_v1(L) <= f_rnd((v_iy & v_ix) xor f_key(s_al(L)), 10, 5);
                h_v2(L) <= f_rnd(h_v1(L), 2, 4);
                v_c     := f_rnd(h_v2(L), 4, 8);
                h_c(L)  <= v_c;
                v_p := '0';
                if v_c(5 downto 2) <= s_dn then
                    v_p := '1';
                end if;
                case L is
                    when 5      => v_a := h_a3(10 - L); v_b := h_b3(10 - L);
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
        variable v_fa, v_fb, v_fc : std_logic_vector(0 to 5);
        variable v_n0, v_n1, v_n2, v_t : std_logic;
        variable v_ca, v_cb : unsigned(13 downto 0);
        variable v_sa, v_sb : unsigned(2 downto 0);
        variable v_k : std_logic_vector(1 downto 0);
    begin
        if rising_edge(clk) then
            v_n0 := '1';                                                  -- no disc so far
            v_n1 := '0';                                                  -- just one
            v_n2 := '0';                                                  -- just two
            for L in 0 to 5 loop
                v_fa(L) := s_hit(L) and v_n0;
                v_fb(L) := s_hit(L) and v_n1;
                v_fc(L) := s_hit(L) and v_n2;
                v_n2    := (v_n2 and not s_hit(L)) or (v_n1 and s_hit(L));
                v_n1    := (v_n1 and not s_hit(L)) or (v_n0 and s_hit(L));
                v_n0    := v_n0 and not s_hit(L);
            end loop;
            -- three discs or more: the second pipeline works out the second flower on one colour of a checkerboard of pixels and the
            -- third on the other; the chooser (t32) lets each pixel borrow its left neighbour's answer for the one it did not work out
            v_t := not (v_n0 or v_n1 or v_n2);
            if v_t = '1' and (s_wp(0) xor b_y) = '1' then
                v_fb := v_fc;
            end if;
            r_t <= v_t;
            v_ca := (others => '0');
            v_cb := (others => '0');
            v_sa := "000";
            v_sb := "000";
            for L in 0 to 5 loop
                v_ca := v_ca or (h_c(L) and (13 downto 0 => v_fa(L)));
                v_cb := v_cb or (h_c(L) and (13 downto 0 => v_fb(L)));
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
    --        flower); the hash's fourth round n_d (kind, colours)
    --   t14  the place as two sizes; signs, kind and colours go into a ring (r_ra, out at t21)
    --   t15, t16 the highest bit to the top; t17 table; t18 the logarithms, 512 an octave
    --   t19  their difference and its size, the longer side -> two tables (t20, t21): the angle inside an eighth of a turn (1024) and
    --        what the radius is more than the longer side, each with a slope; t22 slope x place in the step
    --   t22  the flower's log radius: its tribe's (s_lrr), less what a sprout or one of the largest lacks
    --   t23  u_th1 the angle (8192 = once round, 0 at the top) with Rotation (every other ramp backwards); q_1 the depth below the
    --        flower's edge; t24 q_2: a flower that is still growing (Density) loses what it lacks (s_gd)
    --   t24  angle x petals a whorl; t25 the place in a petal's wedge (e_ph, 8192 = a petal)
    --   t26  d_h: this is the face's place: its edge has a point between every two petals (or at every petal)
    --   t27  m_x the place across, 0 the thing's middle .. 511 half way to the next one (the face: 0 its chin .. 511 its crown);
    --        m_rf the row (64 a period: one octave or two; the face: 16 an octave) and 1/16 row
    --   t28  the widths of the even and of the odd whorl's things in that row. The odd ones stand half a petal and half a period on:
    --        511 - x and the row's top bit the other way round
    --   t30  m_za, m_zb how far inside each of them the pixel is; m_nt it is in the notch of a bone's end
    --   t31  the whorl on top: the one that began last, where it covers the pixel, else the other
    ---------------------------------------------------------------------------
    g_fr : for c in 0 to 1 generate
        signal r_lgx, r_lgy : t_r16 := C_LG;                               -- 512 log2(1 + i / 256)
        signal r_an  : t_r16 := C_AN;                                      -- angle
        signal r_co  : t_r16 := C_CO;                                      -- radius - longer side
        signal r_ha  : t_r16 := C_HA;                                      -- how wide things are, row by row: even whorls,
        signal r_hb  : t_r16 := C_HB;                                      -- odd whorls (written by the processor, two banks)
        signal r_ra  : t_r16 := (others => (others => '0'));               -- what the hash says, t13 -> t21
        attribute no_rw_check of r_ra : signal is true;
        attribute no_rw_check of r_ha : signal is true;
        attribute no_rw_check of r_hb : signal is true;
        signal s_lgxq, s_lgyq, s_anq, s_coq, s_haq, s_hbq, s_raq : std_logic_vector(15 downto 0) := (others => '0');
        signal s_lgq  : t_v16x2;

        signal n_lx, n_ly : signed(10 downto 0) := (others => '0');
        signal n_d    : unsigned(13 downto 0) := (others => '0');
        signal n_cls, n_l0, n_gr : std_logic := '0';
        signal n_sh   : unsigned(2 downto 0) := "000";
        signal a_lr   : unsigned(12 downto 0) := (others => '0');
        signal a_gr, a_gr2 : std_logic := '0';
        signal a_lv   : std_logic_vector(2 downto 0) := "000";
        signal n_wa   : std_logic_vector(15 downto 0);

        signal l_px, l_py : unsigned(5 downto 0) := (others => '0');
        signal l_a, l_b, l_c, l_d : unsigned(4 downto 0) := (others => '0');
        signal l_s1, l_s2 : unsigned(7 downto 0) := (others => '0');
        signal l_l1, l_l2 : unsigned(3 downto 0) := "1111";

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

        -- the kind, the depth below the edge
        type t_kq is array (22 to 24) of std_logic_vector(3 downto 0);
        signal k_i    : t_kq := (others => "0000");
        signal d_n    : unsigned(4 downto 0) := (others => '0');
        signal d_hq   : unsigned(3 downto 0) := (others => '0');
        signal q_1, q_2, q_3 : signed(13 downto 0) := (others => '0');
        signal d_dh   : signed(6 downto 0) := (others => '0');
        signal d_per, d_odd, d_inv, d_ht, d_p5, d_p6 : std_logic := '0';
        -- the place across a petal
        signal e_m0, e_ph : unsigned(12 downto 0) := (others => '0');
        signal e_m1   : unsigned(9 downto 0) := (others => '0');
        signal h_x0, h_x1, h_x2, d_x : unsigned(8 downto 0) := (others => '0');
        signal d_q, d_d : unsigned(9 downto 0) := (others => '0');
        signal d_h, d_qp, d_ob, d_k0 : std_logic := '0';
        -- on the way to the edges, t27 .. t30
        type t_mx is array (27 to 30) of unsigned(8 downto 0);
        type t_mr is array (27 to 30) of unsigned(9 downto 0);
        signal m_x    : t_mx := (others => (others => '0'));
        signal m_rf   : t_mr := (others => (others => '0'));
        signal m_h, m_qp, m_ob : std_logic_vector(27 to 30) := (others => '0');
        signal m_k0   : std_logic_vector(27 to 28) := "00";
        signal m_p7   : std_logic := '0';
        signal m_aa, m_ab : unsigned(7 downto 0);
        signal m_ba, m_bb : signed(9 downto 0) := (others => '0');
        signal m_pa, m_pb : signed(8 downto 0) := (others => '0');
        signal m_za, m_zb : signed(10 downto 0) := (others => '0');
        signal m_g8, m_g9 : unsigned(4 downto 0) := (others => '0');
        signal m_n1, m_n2 : unsigned(8 downto 0) := (others => '0');
        signal m_o1, m_o2, m_nt : std_logic := '0';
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
                n_d   <= f_rnd(r_c(c), 6, 13);
                n_cls <= r_c(c)(8);
                n_gr  <= '0';
                if unsigned(r_c(c)(5 downto 2)) = s_dn then               -- its lot is the one Density is filling
                    n_gr <= '1';
                end if;
                n_sh  <= r_sh(c);
                if c = 0 then
                    n_l0 <= '0';
                else
                    n_l0 <= r_t;                                          -- the second pipeline carries "three or more" in this place
                end if;
            end if;
        end process;

        -- into the ring: still growing, kind (2), ramp (3: six petal ramps), the quarter the place is in in eighths (3), from the top on,
        -- that quarter's low bit, the grid (3: 0 the smallest), class, and in the second pipeline "three or more"
        p_wa : process(n_d, n_lx, n_ly, n_cls, n_sh, n_l0, n_gr, s_lvq)
            variable v_q0 : std_logic;
            variable v_rot : unsigned(2 downto 0);
            variable v_cd  : std_logic_vector(2 downto 0);
        begin
            v_q0  := n_lx(10) xor n_ly(10);
            v_rot := unsigned(std_logic_vector'(n_ly(10) & v_q0 & '0')) + 2;           -- every flower's first petal and its face stand upright
            v_cd  := std_logic_vector(n_d(13 downto 11));
            if v_cd(2 downto 1) = "11" then
                v_cd := "00" & v_cd(0);
            end if;
            n_wa <= n_gr & s_lvq(1) & std_logic_vector(n_d(1 downto 0)) & v_cd & std_logic_vector(v_rot) & v_q0 & std_logic_vector(n_sh) & n_cls & n_l0;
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
                if s_raq(4 downto 2) = "001" then
                    v_ld := resize(s_gs, 13);
                elsif c = 0 and s_raq(4 downto 3) = "11" then
                    v_ld := s_gz;
                end if;
                a_lr <= v_lr - v_ld;
                a_gr <= s_raq(15);                                         -- one of the lot that Density is filling: p_rrq
                a_lv <= s_raq(4 downto 2);
                k_i(22) <= s_raq(1) & (s_raq(2) xor s_e(0)) & s_raq(13 downto 12);     -- class, the grid's own number odd (s_e: octaves travelled), kind
                -- Rotation (8192 = once round), every other ramp backwards
                v_s := s_sp;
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
                d_n   <= unsigned(f_kind(k_i(22))(12 downto 8));
            end if;
        end process;

        -- the depth below the flower's edge: the flower's log radius (the sprouts' and the largest ones' own) - the longer side - what the
        -- radius is more; from where the face's place begins; what of the kind is needed when
        p_rrq : process(clk)
            variable v_k   : unsigned(12 downto 0);
            variable v_cor : unsigned(8 downto 0);
            variable v_g   : unsigned(11 downto 0);
            variable v_kd  : std_logic_vector(12 downto 0);
        begin
            if rising_edge(clk) then
                -- t23
                v_k := a_lr;
                v_cor := (others => '0');
                if u_z1c = '1' then
                    v_cor := u_cv - u_pc(7 downto 5);
                end if;
                q_1     <= signed('0' & v_k) - signed('0' & u_lh4) - signed(resize(v_cor, 14));
                a_gr2   <= a_gr;
                k_i(23) <= k_i(22);
                -- t24. A flower of the lot that Density is filling is smaller by what it still lacks (s_gd): the pixel lies that much
                -- less deep inside its edge (where it is outside already, nothing changes)
                v_g := (others => '0');
                if a_gr2 = '1' and q_1(13) = '0' then
                    v_g := s_gd;
                end if;
                q_2     <= q_1 - signed(resize(v_g, 14));
                v_kd    := f_kind(k_i(23));
                d_hq    <= unsigned(v_kd(6 downto 3));
                k_i(24) <= k_i(23);
                -- t25
                q_3     <= q_2;
                d_dh    <= q_2(13 downto 7) - signed(resize(d_hq, 7));
                v_kd    := f_kind(k_i(24));
                d_per   <= v_kd(7);
                d_odd   <= v_kd(2);
                d_inv   <= v_kd(1);
                d_ht    <= not (v_kd(6) and v_kd(5) and v_kd(4) and v_kd(3));
                d_p5    <= k_i(24)(2);
            end if;
        end process;

        -----------------------------------------------------------------------
        -- Petals
        -----------------------------------------------------------------------
        p_pet : process(clk)
            variable v_t  : unsigned(12 downto 0);
            variable v_u  : unsigned(9 downto 0);
            variable v_xn : unsigned(8 downto 0);
            variable v_lb : unsigned(6 downto 0);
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
                -- the face's own angle, folded round its chin, t24 .. t26
                h_x0 <= u_th1(11 downto 3) xor (8 downto 0 => not u_th1(12));
                h_x1 <= h_x0;
                h_x2 <= h_x1;
                -- t26
                v_xn := e_ph(11 downto 3) xor (8 downto 0 => e_ph(12));
                v_lb := v_xn(8 downto 2) xor (6 downto 0 => not d_inv);
                d_x  <= v_xn;
                d_h  <= '0';
                if d_ht = '1' and d_dh(6) = '0' and (d_dh(5 downto 0) /= "000000" or unsigned(q_3(6 downto 0)) >= v_lb) then
                    d_h <= '1';
                end if;
                if d_dh(5 downto 4) /= "00" then
                    d_d <= (others => '1');
                else
                    d_d <= unsigned(d_dh(3 downto 0)) & unsigned(q_3(6 downto 1));
                end if;
                if d_per = '1' then
                    d_q <= unsigned(q_3(9 downto 0));
                else
                    d_q <= unsigned(q_3(8 downto 0)) & '0';
                end if;
                d_qp <= not q_3(13);
                d_k0 <= '0';                                               -- the first period: only its bones have a notch
                if q_3(12 downto 10) = "000" and (q_3(9) = '0' or d_per = '1') then
                    d_k0 <= '1';
                end if;
                d_ob <= '0';                                               -- odd whorls begin half a period in
                if d_odd = '1' and q_3(13) = '0' and (q_3(12 downto 9) /= "0000" or (d_per = '0' and q_3(8) = '1')) then
                    d_ob <= '1';
                end if;
                d_p6 <= d_p5;
                -- t27
                if d_h = '1' then
                    m_rf(27) <= d_d;
                    m_x(27)  <= h_x2;
                else
                    m_rf(27) <= d_q;
                    m_x(27)  <= d_x;
                end if;
                m_h(27)  <= d_h;
                m_qp(27) <= d_qp and not d_h;
                m_ob(27) <= d_ob and not d_h;
                m_k0(27) <= d_k0 and not d_h;
                m_p7     <= d_p6;
            end if;
        end process;

        m_aa <= s_bk & m_p7 & m_rf(27)(9 downto 4);
        m_ab <= s_bk & m_p7 & (not m_rf(27)(9)) & m_rf(27)(8 downto 4);
        p_rha : process(clk)
        begin
            if rising_edge(clk) then
                if w_pf0 = '1' then
                    r_ha(to_integer(unsigned(c_xr))) <= std_logic_vector(c_a(14 downto 6)) & q_v;
                end if;
                s_haq <= r_ha(to_integer(m_aa));
            end if;
        end process;
        p_rhb : process(clk)
        begin
            if rising_edge(clk) then
                if w_pf1 = '1' then
                    r_hb(to_integer(unsigned(c_xr))) <= std_logic_vector(c_a(14 downto 6)) & q_v;
                end if;
                s_hbq <= r_hb(to_integer(m_ab));
            end if;
        end process;

        p_edg : process(clk)
            variable v_p  : signed(9 downto 0);
            variable v_g  : unsigned(2 downto 0);
            variable v_b  : unsigned(9 downto 0);
            variable v_xu : unsigned(8 downto 0);
            variable v_up, v_ca, v_cb, v_o : std_logic;
            variable v_na, v_nb : unsigned(2 downto 0);
        begin
            if rising_edge(clk) then
                for i in 28 to 30 loop
                    m_x(i)  <= m_x(i - 1);
                    m_rf(i) <= m_rf(i - 1);
                    m_h(i)  <= m_h(i - 1);
                    m_qp(i) <= m_qp(i - 1);
                    m_ob(i) <= m_ob(i - 1);
                end loop;
                -- t28
                m_k0(28) <= m_k0(27);
                m_g8     <= s_gr(to_integer(unsigned(std_logic_vector'(m_p7 & m_rf(27)(9)))));
                -- t29: width - x - 1, width + x - 512; the step x the place in the row
                v_g  := m_rf(28)(3 downto 1);                               -- (eighths of a row do)
                m_ba <= signed('0' & s_haq(15 downto 7)) + signed('1' & std_logic_vector(not m_x(28)));
                v_b  := unsigned('0' & s_hbq(15 downto 7)) + ('0' & m_x(28));
                m_bb <= signed((not v_b(9)) & v_b(8 downto 0));
                v_p  := f_mul(signed(s_haq(6 downto 0)), v_g);
                m_pa <= v_p(9 downto 1);
                v_p  := f_mul(signed(s_hbq(6 downto 0)), v_g);
                m_pb <= v_p(9 downto 1);
                -- the notch in a bone's end: two slopes, x + 4 d and (x + d) x 2 against its width
                v_xu := m_x(28) xor (8 downto 0 => m_rf(28)(9));
                m_n1 <= ('0' & v_xu(7 downto 0)) + ('0' & m_rf(28)(5 downto 0) & "00");
                m_n2 <= ('0' & v_xu(7 downto 0)) + ("00" & m_rf(28)(6 downto 0));
                m_o1 <= '0';
                m_o2 <= '0';
                if m_k0(28) = '1' and v_xu(8) = '0' and m_rf(28)(8 downto 7) = "00" then
                    m_o1 <= not m_rf(28)(6);
                    m_o2 <= '1';
                end if;
                m_g9 <= m_g8;
                -- t30
                m_za <= resize(m_ba, 11) + resize(m_pa, 11);
                m_zb <= resize(m_bb, 11) + resize(m_pb, 11);
                m_nt <= '0';
                if (m_o1 = '1' and m_n1(8 downto 2) < resize(m_g9, 7)) or (m_o2 = '1' and m_n2(8 downto 1) < resize(m_g9, 8)) then
                    m_nt <= '1';
                end if;
                -- t31
                v_up := m_rf(30)(9);
                v_ca := m_qp(30) and not m_za(10) and not (m_nt and not v_up);
                v_cb := m_ob(30) and not m_zb(10) and not (m_nt and v_up);
                v_o  := v_cb and (v_up or not v_ca);
                v_na := "111";
                v_nb := "111";
                if m_qp(30) = '1' then
                    v_na := f_near(m_za);
                end if;
                if m_ob(30) = '1' then
                    v_nb := f_near(m_zb);
                end if;
                fx_cv(c) <= m_h(30) or v_ca or v_cb;
                fx_od(c) <= v_o;
                fx_h(c)  <= m_h(30);
                if v_o = '1' then
                    fx_z(c) <= unsigned(m_zb(8 downto 0));
                else
                    fx_z(c) <= unsigned(m_za(8 downto 0));
                end if;
                fx_x(c)  <= m_x(30) xor (8 downto 0 => v_o);
                fx_rf(c) <= (m_rf(30)(9) xor v_o) & m_rf(30)(8 downto 0);
                fx_nz(c) <= f_min(v_na, v_nb);
                if m_h(30) = '1' or v_up = v_o then                        -- it is the one on top itself
                    fx_sh(c) <= "111";
                elsif v_up = '1' then
                    fx_sh(c) <= v_nb;
                else
                    fx_sh(c) <= v_na;
                end if;
            end if;
        end process;

        fx_lw(c) <= f_kind(k_i(22))(0) & a_code & a_lv;
        g_kd : if c = 1 generate
            fx_t <= a_l0;
        end generate;
        g_ke : if c = 0 generate
            fx_vs <= s_raq(14);
        end generate;
    end generate;

    ---------------------------------------------------------------------------
    -- Both flowers' colours and grids wait in one ring (t22 -> t31).
    ---------------------------------------------------------------------------
    p_rlr : process(clk)
    begin
        if rising_edge(clk) then
            r_lr(to_integer(s_wp)) <= s_lvq(0) & fx_t & fx_lw(1) & fx_lw(0);
            s_lrq <= r_lr(to_integer(s_wp - 8));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The flower chosen, t32: the first where it covers the pixel, else the second, else the third. Where three discs hold the pixel, the
    -- second pipeline has worked out the second or the third flower, by the checkerboard; the other one is the answer it gave for the pixel
    -- to the left (y_*), which is the same flower one pixel away. What lies behind the first flower is in its shadow close to its edge.
    ---------------------------------------------------------------------------
    p_sel : process(clk)
        variable v_own, v_prv : std_logic;
    begin
        if rising_edge(clk) then
            y_cv <= fx_cv(1);
            y_t  <= s_lrq(14);
            y_od <= fx_od(1);
            y_h  <= fx_h(1);
            y_x  <= fx_x(1);
            y_z  <= fx_z(1);
            y_rf <= fx_rf(1);
            y_sh <= fx_sh(1);
            y_lw <= s_lrq(13 downto 7);
            v_own := fx_cv(1);
            v_prv := y_cv and s_lrq(14);
            if s_lrq(14) = '1' and (s_wp(0) xor b_y) = '1' then               -- this pixel has the third: the neighbour's second first
                v_own := v_own and not v_prv;
            else
                v_prv := v_prv and y_t and not v_own;                     -- (its own second; the neighbour's third, if it had one)
            end if;
            x_cov <= fx_cv(0) or v_own or v_prv;
            if fx_cv(0) = '1' then
                x_od <= fx_od(0); x_h <= fx_h(0); x_x <= fx_x(0); x_z <= fx_z(0); x_rf <= fx_rf(0);
                x_sh <= fx_sh(0);
                x_lw <= s_lrq(6 downto 0);
            elsif v_prv = '1' then
                x_od <= y_od; x_h <= y_h; x_x <= y_x; x_z <= y_z; x_rf <= y_rf;
                x_sh <= f_min(y_sh, fx_nz(0));
                x_lw <= y_lw;
            else
                x_od <= fx_od(1); x_h <= fx_h(1); x_x <= fx_x(1); x_z <= fx_z(1); x_rf <= fx_rf(1);
                x_sh <= f_min(fx_sh(1), fx_nz(0));
                x_lw <= s_lrq(13 downto 7);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The thing the pixel is on: a skull, a bone, something between them, or the face in the flower's middle.
    --   t33  the jaw: from the row between the teeth on (28; the face: up to it, 14) the thing has moved by s_ng (s_hg); j_t is the place on
    --        the thing as it is with its mouth shut
    --   t34  what is known from the place alone: between the jaws, teeth, the nose; the eye's middle; where to look in the painted light:
    --        the dither goes into the address, so its large squares run into each other
    --   t34 .. t36  m_fs how far inside a dark place (its half width there - the distance from its middle); in the face's rows below 20 the
    --        table holds how wide jaw and cheeks are, so there it says how far inside the face
    --   t38  light class, shade, ramp
    ---------------------------------------------------------------------------
    p_rfo : process(clk)
    begin
        if rising_edge(clk) then
            s_foq <= r_fo(to_integer('0' & j_h & j_t(9 downto 4)));
        end if;
    end process;
    p_rmp : process(clk)
    begin
        if rising_edge(clk) then
            s_mpq <= r_mp(to_integer(k_ma));
        end if;
    end process;

    p_thg : process(clk)
        variable v_rw, v_tr : unsigned(5 downto 0);
        variable v_low, v_op, v_te, v_tz, v_xl, v_bi, v_nd : std_logic;
        variable v_of : unsigned(9 downto 0);
        variable v_rp : unsigned(2 downto 0);
        variable v_c  : unsigned(8 downto 0);
        variable v_by : unsigned(1 downto 0);
        variable v_mx : unsigned(7 downto 0);
        variable v_mr, v_zn : unsigned(8 downto 0);
        variable v_ba : signed(11 downto 0);
        variable v_dx : signed(10 downto 0);
        variable v_g  : unsigned(3 downto 0);
        variable v_p  : signed(10 downto 0);
        variable v_dm : unsigned(5 downto 0);
        variable v_pn : unsigned(5 downto 0);
        variable v_lc : std_logic_vector(1 downto 0);
        variable v_s5 : unsigned(4 downto 0);
        variable v_sh : std_logic_vector(2 downto 0);
    begin
        if rising_edge(clk) then
            -- t33
            v_rw  := x_rf(9 downto 4);
            v_low := '0';
            v_of  := (others => '0');
            if x_h = '1' then
                if v_rw < 14 then
                    v_low := '1';
                    v_of  := "000" & s_hg;
                end if;
            elsif v_rw >= 28 then
                v_low := '1';
                v_of  := unsigned(s_ng(8) & std_logic_vector(s_ng));
            end if;
            j_t   <= x_rf + v_of;
            j_low <= v_low;
            j_x   <= x_x;
            j_z   <= x_z;
            j_h   <= x_h;
            j_pn  <= s_pn(to_integer(unsigned(std_logic_vector'((x_lw(0) xor s_e(0)) & x_od))));
            v_rp  := unsigned(x_lw(5 downto 3));
            if x_lw(6) = '1' and x_od = '1' then                          -- two colours: the odd whorls have the next ramp
                if v_rp = 5 then
                    v_rp := "000";
                else
                    v_rp := v_rp + 1;
                end if;
            end if;
            j_fl(33) <= x_cov & x_h & std_logic_vector(x_sh) & std_logic_vector(v_rp);
            for i in 34 to 37 loop
                j_fl(i) <= j_fl(i - 1);
            end loop;

            -- t34
            v_by := (not s_x(0)) & (s_x(1) xor s_x(0) xor b_y);       -- of four pixels in a row one of each: no lines after [1 2 1]
            v_tr := j_t(9 downto 4);
            v_te := '0';
            if j_h = '1' or j_pn(5 downto 3) = "000" then
                v_te := '1';                                              -- it has teeth
            end if;
            v_op := '0';                                                  -- between the jaws
            if j_low = '1' and ((j_h = '1' and v_tr >= 14) or (j_h = '0' and v_tr < 28)) then
                v_op := '1';
            end if;
            v_c := (others => '0');
            if j_h = '1' then
                if v_tr >= 20 then
                    v_c := to_unsigned(142, 9);
                end if;
            elsif v_tr < 18 then
                v_c := to_unsigned(217, 9);
            end if;
            k_dx <= signed('0' & j_x) - signed('0' & v_c);
            k_fr <= j_t(3 downto 0);
            v_mx := ('0' & j_x(8 downto 2)) + (v_by & '1');
            if v_mx(7) = '1' then
                v_mx(6 downto 3) := "1111";
            end if;
            v_mr := ('0' & j_t(9 downto 2)) + ((not v_by(1)) & v_by(0) & '1');
            if v_mr(8) = '1' then
                v_mr(7 downto 3) := "11111";
            end if;
            k_ma <= j_h & v_mr(7 downto 3) & v_mx(6 downto 3);
            v_zn := ('0' & j_z(8 downto 1)) + v_by;
            if v_zn(8 downto 6) /= "000" then
                v_zn(5 downto 2) := "1111";
            end if;
            k_zn <= v_zn(5 downto 2);
            k_tm <= j_t(9 downto 7);
            k_sk <= '0';                                                  -- a skull's light (between skull and bone: in part of the pixels)
            if j_h = '1' or j_pn(5 downto 3) <= v_by then
                k_sk <= '1';
            end if;
            k_rm <= '0';                                                  -- its rim
            if j_h = '0' and j_z(8 downto 4) = "00000" and j_z(3 downto 1) /= "111" then
                k_rm <= '1';
            end if;
            -- teeth: three rows above and three below the bite; the bite itself, which is also a bone's joint
            v_tz := '0';
            v_xl := '0';
            v_bi := '0';
            if j_h = '1' then
                if v_tr >= 11 and v_tr < 17 then v_tz := '1'; end if;
                if j_x(8 downto 6) = "000" and j_x(5 downto 4) /= "11" and j_x(3 downto 2) = "11" and j_x(1 downto 0) /= "00" then v_xl := '1'; end if;
                if v_tr = 13 and j_t(3 downto 0) >= 10 and j_x(8 downto 6) = "000" and j_x(5 downto 2) /= "1111" then v_bi := '1'; end if;
            else
                if v_tr >= 25 and v_tr < 31 then v_tz := '1'; end if;
                if j_x(8) = '0' and j_x(5 downto 3) = "111" and j_x(2 downto 0) /= "000" then v_xl := '1'; end if;
                if v_tr = 28 and j_t(3) = '0' and j_t(2 downto 0) /= "111" then
                    if v_te = '1' then
                        v_bi := not j_x(8);
                    else
                        v_bi := s_jg;
                    end if;
                end if;
            end if;
            k_ln <= ((v_tz and v_xl and v_te) or v_bi) and not v_op;
            -- the open mouth, and beside the face's the hollow again
            k_md <= '0';
            k_hp <= '0';
            if v_op = '1' then
                if j_h = '1' then
                    if j_x(8 downto 6) = "000" and j_x(5 downto 4) /= "11" then k_md <= '1'; end if;
                    if j_x(8 downto 7) /= "00" or j_x(6 downto 5) = "11" then k_hp <= '1'; end if;
                elsif j_z(8 downto 5) /= "0000" and v_te = '1' and (j_x(8) = '0' and j_x(7 downto 5) /= "111") then
                    k_md <= '1';
                end if;
            end if;
            k_ey <= '0';                                                  -- rows that may hold a dark place
            if v_op = '0' and (j_h = '0' or v_tr >= 21) then
                k_ey <= '1';
            end if;
            k_jw <= '0';                                                  -- the face below its round: outside it is the hollow
            if v_op = '0' and j_h = '1' and v_tr < 20 then
                k_jw <= '1';
            end if;
            k_ns <= ('0' & j_x) + ("000" & j_t(9 downto 3));              -- the face's nose: a wedge
            if j_h = '1' then
                k_pn(34) <= "00" & f_holl(j_t(8 downto 5));
            else
                k_pn(34) <= j_pn;
            end if;
            k_pn(35) <= k_pn(34);
            k_pn(36) <= k_pn(35);

            -- t35
            v_nd := not k_dx(9);
            v_dx := resize(k_dx, 11) xor (10 downto 0 => v_nd);
            v_ba := (resize(signed(s_foq(15 downto 7)), 11) & '1') + (v_dx & v_nd);
            o_ba <= v_ba(11 downto 1);
            v_g  := k_fr;
            v_p  := f_mul(signed(s_foq(6 downto 0)), v_g);
            o_pr <= v_p(10 downto 2);
            v_dm := ('0' & f_dome(k_zn) & '1') - ("000" & k_tm);          -- a bone: darker inwards
            if v_dm(5) = '1' then
                v_dm := (others => '0');
            end if;
            o_dm <= v_dm(4 downto 0);
            o_rm <= k_rm; o_sk <= k_sk; o_ln <= k_ln; o_hp <= k_hp; o_ey <= k_ey; o_jw <= k_jw;
            o_md <= k_md;
            if j_fl(34)(6) = '1' and k_ey = '1' and k_ns(9 downto 6) = "0000" then
                o_md <= '1';
            end if;

            -- t36
            m_fs <= o_ba + resize(o_pr, 11);
            if o_sk = '0' then
                m_tn <= o_dm;
            elsif o_rm = '1' then
                m_tn <= '0' & unsigned(s_mpq);
            else
                m_tn <= unsigned(s_mpq) & '1';
            end if;
            m_ln <= o_ln; m_md <= o_md; m_hp <= o_hp; m_ey <= o_ey; m_jw <= o_jw;

            -- t37
            v_pn := k_pn(36);
            if j_fl(36)(6) = '1' then
                v_pn := (others => '0');
            end if;
            z_dk <= m_md;
            if m_ey = '1' and m_fs(10) = '0' and unsigned(m_fs(8 downto 3)) >= v_pn then
                z_dk <= '1';
            end if;
            z_ho <= m_hp or (m_jw and m_fs(10));
            z_ln <= m_ln;
            z_tn <= m_tn;
            if m_hp = '1' or (m_jw = '1' and m_fs(10) = '1') then
                z_tn <= '0' & k_pn(36)(3 downto 0);
            end if;

            -- t38
            v_lc := "00";
            v_s5 := z_tn;
            v_rp := unsigned(j_fl(37)(2 downto 0));
            v_sh := j_fl(37)(5 downto 3);
            if j_fl(37)(7) = '0' then                                     -- no flower: the ground
                v_rp := "111";
                v_sh := "111";
                v_s5 := "01000";
            else
                if z_ho = '1' then
                    v_lc := "11";
                elsif z_dk = '1' then
                    v_lc := "10";
                elsif z_ln = '1' then
                    v_lc := "01";
                end if;
                if j_fl(37)(6) = '1' and z_ho = '0' then
                    v_rp := "110";
                end if;
            end if;
            i_q  <= std_logic_vector(v_rp) & v_lc & v_sh & std_logic_vector(v_s5);
            -- t39
            i_gl <= f_gl(i_q(9 downto 5));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Colour, t39: Bayer between the palette's eight shades.
    ---------------------------------------------------------------------------
    p_ipa : process(i_q, s_x, b_y, s_bk)
        variable v_b  : unsigned(1 downto 0);
        variable v_a6 : unsigned(5 downto 0);
        variable v_i  : unsigned(2 downto 0);
    begin
        v_b  := (not s_x(0)) & (s_x(1) xor s_x(0) xor b_y);
        v_a6 := unsigned('0' & i_q(4 downto 0)) + v_b;
        if v_a6(5) = '1' then
            v_i := "111";
        else
            v_i := v_a6(4 downto 2);
        end if;
        i_pa <= unsigned(std_logic_vector'(s_bk & '0' & i_q(12 downto 10))) & v_i;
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

    ---------------------------------------------------------------------------
    -- Light on the garden, t36 .. t39, down to a sixth with K6 at 100 %. Video: the camera's light at the pixel, full from a little
    -- over half the range up, at black a sixth. Osc: the built-in light of the grid the pixel's flower is on (s_dl*, from the
    -- processor): the smaller the flowers, the darker, so the garden has depth; the ground keeps its own colour.
    -- The flowers' outlines are never touched by it. t40: the place's light x this light; t41: x colour; t42: Invert.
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
            g_lv(33) <= x_cov & x_lw(2 downto 0);
            for i in 34 to 36 loop
                g_lv(i) <= g_lv(i - 1);
            end loop;
            g_y  <= unsigned(s_lvq(12 downto 3));                         -- t36
            if s_sw(4) = '0' then                                         -- t37
                g_dk <= f_dark(g_y);
            elsif g_lv(36)(3) = '1' then
                -- the built-in light: the smaller the flower's grid, the darker; 16 steps, and half a step on every other pixel of a line
                v_d5 := unsigned(s_dla(to_integer(unsigned(g_lv(36)(2 downto 0)))));
                if v_d5(0) = '1' and s_wp(0) = '1' and v_d5(4 downto 1) /= "1111" then
                    v_d4 := v_d5(4 downto 1) + 1;
                else
                    v_d4 := v_d5(4 downto 1);
                end if;
                g_dk <= to_unsigned(C_DK(to_integer(v_d4)), 6);
            else
                g_dk <= (others => '0');
            end if;
            g_pk <= f_mulu(g_dk, s_kg);                                   -- t38
            g_g  <= to_unsigned(64, 7) - resize(g_pk(11 downto 6), 7);    -- t39

            -- t40
            i_y  <= unsigned(s_plq(15 downto 10));
            i_u  <= signed(s_plq(9 downto 5));
            i_v  <= signed(s_plq(4 downto 0));
            v_g  := f_mulu(g_g, i_gl);
            i_gg <= v_g(11 downto 6);
            -- t41
            i_py <= f_mulu(i_y, i_gg);
            i_pu <= f_mul(i_u, i_gg);
            i_pv <= f_mul(i_v, i_gg);
            -- t42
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
    w_sl  <= c_ow and c_ir(7) and c_ir(2);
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
                    when 4               => s_tsa <= unsigned(c_a(9 downto 0));
                    when 5               => s_tsb <= unsigned(c_a(9 downto 0));
                    when 6               => s_tza <= unsigned(c_a(12 downto 1));
                    when 7               => s_tzb <= unsigned(c_a(12 downto 1));
                    when 8 | 9 | 10 | 11 => s_lrr(to_integer(unsigned(c_xr(1 downto 0)))) <= unsigned(c_a(12 downto 1));
                    when 12              => s_gs  <= unsigned(c_a(11 downto 0));
                    when 13 | 14         => s_gz  <= unsigned(c_a(12 downto 0));
                    when others          => s_dn  <= unsigned(c_a(15 downto 12));
                                            s_gd  <= unsigned(c_a(11 downto 0));
                end case;
            end if;
            -- the whorls' and the jaws' numbers, the same way
            if w_sl = '1' then
                case to_integer(unsigned(c_xr(3 downto 0))) is
                    when 0 | 1 | 2 | 3   => s_gr(to_integer(unsigned(c_xr(1 downto 0)))) <= unsigned(c_a(4 downto 0));
                    when 4 | 5 | 6 | 7   => s_pn(to_integer(unsigned(c_xr(1 downto 0)))) <= unsigned(c_a(5 downto 0));
                    when 8               => s_ng <= c_a(8 downto 0);
                                            s_jg <= c_a(8) and not (c_a(7) and c_a(6) and c_a(5));
                    when others          => s_hg <= unsigned(c_a(6 downto 0));
                end case;
            end if;
            -- the grids' numbers
            for L in 0 to 5 loop
                s_al(L) <= s_e + L;
            end loop;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: luma x 11/16 of the range (white 767), [1 2 1] / 4, the colour smoothed wider at HD, black / neutral outside the line
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_y  : unsigned(13 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_c  : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            -- C_E + 1
            if p_av(C_E) = '1' then                                       -- (outside the line the last pixel stays)
                v_y   := resize(s_ey, 14) + resize(s_ey & '0', 14) + resize(s_ey & "000", 14);
                s_oy0 <= v_y(13 downto 4);
                s_ou0 <= s_eu(9 downto 2);                                -- (colour: 8 bits, and 10 again after the smoothing)
                s_ov0 <= s_ev(9 downto 2);
            end if;
            -- C_E + 3
            s_oy1 <= s_oy0;
            v_s   := resize(s_oy0, 12) + resize(s_oy1 & '0', 12) + resize(s_oy2, 12) + 2;
            s_oyf <= v_s(11 downto 2);
            s_ou1 <= s_ou0;
            v_c   := resize(s_ou0, 10) + resize(s_ou1 & '0', 10) + resize(s_ou2, 10) + 2;
            s_ouf <= v_c(9 downto 2);
            s_ov1 <= s_ov0;
            v_c   := resize(s_ov0, 10) + resize(s_ov1 & '0', 10) + resize(s_ov2, 10) + 2;
            s_ovf <= v_c(9 downto 2);
            if p_av(C_E + 2) = '0' then                                   -- the first pixel is its own neighbour on the left, as the last is on the right
                s_oy2 <= s_oy0;
                s_ou2 <= s_ou0;
                s_ov2 <= s_ov0;
            else
                s_oy2 <= s_oy1;
                s_ou2 <= s_ou1;
                s_ov2 <= s_ov1;
            end if;

            -- C_E + 4 .. C_E + 7: the colour's wide smoothing. The [1 2 1] above and then [1 0 1 0 1 0 1] / 4 are together
            -- [1 2 2 2 2 2 2 2 1] / 16: a step of colour is spread over eight pixels. Large steps of colour from one pixel to the
            -- next, in motion, brought bars on HD HDMI in other programs; light keeps its [1 2 1] and waits.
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
            s_uw <= (resize(s_ouf, 10) + resize(s_ud(2), 10)) + (resize(s_ud(4), 10) + resize(s_ud(6), 10));
            s_vw <= (resize(s_ovf, 10) + resize(s_vd(2), 10)) + (resize(s_vd(4), 10) + resize(s_vd(6), 10));
            s_yd(1) <= s_oyf;
            for k in 2 to 4 loop
                s_yd(k) <= s_yd(k - 1);
            end loop;

            -- C_E + 8 (inside the program U is Cb and V is Cr; the hardware has them the other way round). At SD the colour is
            -- the [1 2 1] alone, at the same latency.
            if p_av(C_LAT - 1) = '1' then
                s_out.y <= std_logic_vector(s_yd(4) + 64);
                if s_wide = '1' then
                    s_out.u <= (not s_vw(9)) & std_logic_vector(s_vw(8 downto 0));
                    s_out.v <= (not s_uw(9)) & std_logic_vector(s_uw(8 downto 0));
                else
                    s_out.u <= (not s_vd(4)(7)) & std_logic_vector(s_vd(4)(6 downto 0)) & "00";
                    s_out.v <= (not s_ud(4)(7)) & std_logic_vector(s_ud(4)(6 downto 0)) & "00";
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
