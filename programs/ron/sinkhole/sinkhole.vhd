-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- SINKHOLE: a neon checkerboard on a surface that sinks into a well, or rises into a peak, seen from a slowly circling camera;
-- a ripple runs in from the edge and the surface turns over when it arrives. After a small shader ("// 1998").
--
-- The picture is computed a line ahead of the beam, without a frame store. The surface is round about its axis, W(r) =
-- .55 + Depth x 1.4 / (r^2 + .45) + ripple, so a scan line crosses each of its rings at a place that can be written down:
--   R = r x den,  V = W x E - G   (den, E, G: straight lines down the picture),   x^2 = (R + V)(R - V) x (scale / (Hc - W))^2.
-- Going through the 128 rings from the middle out (a peak) or from the edge in (a well), whatever lies nearer to the eye
-- comes first, so the visible parts lie side by side on the line and none is drawn twice:
--   the line engine   8 clocks a ring: two serial products (R, V), their logarithms, x^2 as a power of two.
--   the writer        one entry a clock into one of two line buffers: for every second pixel of half a line the place
--                     between two rings (u: 7 bits ring, 8 bits part) and the angle round the axis (tan of half the angle =
--                     x / (R + V), or its counterpart behind the axis, by logarithms).
--   the pixel path    t8 .. t39: the entries of this line (the left half mirrored) and of a line beside it -> place and
--                     size of a pixel in the pattern -> the tile, the distance to its edge in pixels, the glow beyond it,
--                     the tile's own colour and flicker -> the light the ring stands in -> colour.
-- The once-a-field processor (16-bit accumulator machine, 4 clocks an instruction) reads the knobs, moves the camera, the
-- ripple and the flip, and works out den, E, G and three tables of 128 rings (height, scale, light) for the next field.
--
-- Latency 44 clocks. The tables between "-- [[[" and "-- ]]]", the processor's program and the first values are put in by
-- .funnel_work/gen.py from prog_t.s and model.py (the picture in integers, which this circuit follows number for number).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture sinkhole of program_top is

    constant C_E   : natural := 39;            -- the picture's last stage
    constant C_LAT : natural := C_E + 5;       -- data_in -> data_out, a multiple of 4 (TOML: processing_delay_clks)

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
    -- log2 in eighths of an octave, in two steps. First: the leading bit into the upper four of seven, and the rest under it
    function f_la(v : unsigned(10 downto 0)) return unsigned is            -- group (2) & seven bits
    begin
        if v(10 downto 7) /= 0 then
            return "10" & v(10 downto 4);
        elsif v(6 downto 3) /= 0 then
            return "01" & v(6 downto 0);
        else
            return "00" & v(2 downto 0) & "0000";
        end if;
    end function;
    -- ... then its place: 8 x (place of the leading bit) + the three bits under it (v > 0)
    function f_lb(a : unsigned(8 downto 0)) return unsigned is
        variable e : unsigned(3 downto 0);
        variable x : unsigned(2 downto 0);
        variable w : unsigned(6 downto 0);
    begin
        w := a(6 downto 0);
        if w(6) = '1' then
            x := w(5 downto 3);
            e := "0011";
        elsif w(5) = '1' then
            x := w(4 downto 2);
            e := "0010";
        elsif w(4) = '1' then
            x := w(3 downto 1);
            e := "0001";
        else
            x := w(2 downto 0);
            e := "0000";
        end if;
        case a(8 downto 7) is                                            -- + 7, + 3, - 1
            when "10"   => e := e + 7;
            when "01"   => e := e + 3;
            when others => e := e + 15;
        end case;
        return e & x;
    end function;

    -- the size of a difference, at most 1023
    function f_sz(d : signed) return unsigned is
        constant n : natural := d'length;
        variable a : signed(n - 1 downto 0);
        variable s : std_logic;
        variable b : std_logic;
        variable r : unsigned(9 downto 0);
    begin
        a := d;
        s := a(n - 1);
        b := '0';
        for i in 10 to n - 2 loop
            b := b or (a(i) xor s);
        end loop;
        for i in 0 to 9 loop
            r(i) := (a(i) xor s) or b;
        end loop;
        return r;
    end function;

    -- the white in the middle of a tile, by the distance to the edge
    type t_co is array (0 to 31) of natural;
    constant C_CORE : t_co := (
        -- [[[ CORE
        0, 0, 0, 0, 0, 0, 1, 1, 2, 2, 3, 4, 5, 6, 7, 8, 9, 10, 12, 13, 14, 16, 17, 18, 19, 21, 21, 22, 23, 23, 24, 24
        -- ]]]
    );
    -- when a faulty tube is off
    constant C_FLK : std_logic_vector(63 downto 0) := (
        -- [[[ FLK
        "1100000111001101010010101010010101000010010010010111000110000101"
        -- ]]]
    );

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16 is array (0 to 255) of std_logic_vector(15 downto 0);
    type t_m16 is array (0 to 511) of std_logic_vector(15 downto 0);
    type t_r8  is array (0 to 255) of std_logic_vector(7 downto 0);
    type t_m8  is array (0 to 511) of std_logic_vector(7 downto 0);

    -- the rings' radii (1024 a unit), then reciprocals: 256 / (1 + i / 128)
    signal r_rr : t_r16 := (
        -- [[[ RR
        x"002B", x"002F", x"0034", x"003A", x"003F", x"0045", x"004B", x"0052",
        x"0058", x"0060", x"0067", x"006F", x"0077", x"0080", x"0089", x"0092",
        x"009C", x"00A6", x"00B0", x"00BB", x"00C7", x"00D3", x"00DF", x"00EB",
        x"00F9", x"0106", x"0114", x"0122", x"0131", x"0140", x"0150", x"0160",
        x"0171", x"0182", x"0194", x"01A6", x"01B9", x"01CC", x"01E0", x"01F4",
        x"020A", x"021F", x"0236", x"024D", x"0266", x"027F", x"0299", x"02B4",
        x"02D0", x"02ED", x"030B", x"032B", x"034C", x"036F", x"0393", x"03B9",
        x"03E0", x"040A", x"0436", x"0464", x"0494", x"04C7", x"04FD", x"0536",
        x"0572", x"05B2", x"05F5", x"063C", x"0688", x"06D8", x"072D", x"0787",
        x"07E6", x"084C", x"08B7", x"092A", x"09A3", x"0A23", x"0AAC", x"0B3D",
        x"0BD7", x"0C7A", x"0D27", x"0DDF", x"0EA1", x"0F70", x"104B", x"1133",
        x"1229", x"132D", x"1441", x"1566", x"169C", x"17E4", x"193F", x"1AAF",
        x"1C35", x"1DD1", x"1F85", x"2153", x"233C", x"2542", x"2765", x"29A9",
        x"2C0E", x"2E97", x"3145", x"341C", x"371C", x"3A49", x"3DA5", x"4133",
        x"44F5", x"48F0", x"4D25", x"5198", x"564E", x"5B48", x"608D", x"6620",
        x"6C05", x"7241", x"78DA", x"7FD4", x"8735", x"8F03", x"9744", x"A000",
        x"00FF", x"00FD", x"00FB", x"00F9", x"00F7", x"00F5", x"00F4", x"00F2",
        x"00F0", x"00EE", x"00ED", x"00EB", x"00E9", x"00E8", x"00E6", x"00E4",
        x"00E3", x"00E1", x"00E0", x"00DE", x"00DD", x"00DB", x"00DA", x"00D8",
        x"00D7", x"00D5", x"00D4", x"00D3", x"00D1", x"00D0", x"00CF", x"00CD",
        x"00CC", x"00CB", x"00CA", x"00C8", x"00C7", x"00C6", x"00C5", x"00C4",
        x"00C2", x"00C1", x"00C0", x"00BF", x"00BE", x"00BD", x"00BC", x"00BB",
        x"00BA", x"00B9", x"00B8", x"00B7", x"00B6", x"00B5", x"00B4", x"00B3",
        x"00B2", x"00B1", x"00B0", x"00AF", x"00AE", x"00AD", x"00AC", x"00AB",
        x"00AA", x"00A9", x"00A8", x"00A8", x"00A7", x"00A6", x"00A5", x"00A4",
        x"00A3", x"00A3", x"00A2", x"00A1", x"00A0", x"009F", x"009F", x"009E",
        x"009D", x"009C", x"009C", x"009B", x"009A", x"0099", x"0099", x"0098",
        x"0097", x"0097", x"0096", x"0095", x"0095", x"0094", x"0093", x"0093",
        x"0092", x"0091", x"0091", x"0090", x"008F", x"008F", x"008E", x"008E",
        x"008D", x"008C", x"008C", x"008B", x"008B", x"008A", x"0089", x"0089",
        x"0088", x"0088", x"0087", x"0087", x"0086", x"0085", x"0085", x"0084",
        x"0084", x"0083", x"0083", x"0082", x"0082", x"0081", x"0081", x"0080"
        -- ]]]
    );
    -- log2(1 + x) - x, then 1 + x - 2^x, 2048 a unit
    signal r_le : t_m8 := (
        -- [[[ LE
        x"02", x"05", x"09", x"0C", x"0F", x"13", x"16", x"19", x"1D", x"20", x"23", x"26", x"29", x"2C", x"2F", x"32",
        x"35", x"37", x"3A", x"3D", x"40", x"42", x"45", x"47", x"4A", x"4D", x"4F", x"51", x"54", x"56", x"59", x"5B",
        x"5D", x"5F", x"62", x"64", x"66", x"68", x"6A", x"6C", x"6E", x"70", x"72", x"74", x"76", x"77", x"79", x"7B",
        x"7D", x"7E", x"80", x"82", x"83", x"85", x"86", x"88", x"89", x"8B", x"8C", x"8D", x"8F", x"90", x"91", x"93",
        x"94", x"95", x"96", x"97", x"99", x"9A", x"9B", x"9C", x"9D", x"9E", x"9F", x"A0", x"A1", x"A1", x"A2", x"A3",
        x"A4", x"A5", x"A5", x"A6", x"A7", x"A7", x"A8", x"A9", x"A9", x"AA", x"AA", x"AB", x"AB", x"AC", x"AC", x"AD",
        x"AD", x"AD", x"AE", x"AE", x"AE", x"AF", x"AF", x"AF", x"AF", x"B0", x"B0", x"B0", x"B0", x"B0", x"B0", x"B0",
        x"B0", x"B0", x"B0", x"B0", x"B0", x"B0", x"B0", x"B0", x"B0", x"B0", x"AF", x"AF", x"AF", x"AF", x"AE", x"AE",
        x"AE", x"AE", x"AD", x"AD", x"AC", x"AC", x"AC", x"AB", x"AB", x"AA", x"AA", x"A9", x"A9", x"A8", x"A8", x"A7",
        x"A6", x"A6", x"A5", x"A4", x"A4", x"A3", x"A2", x"A2", x"A1", x"A0", x"9F", x"9E", x"9E", x"9D", x"9C", x"9B",
        x"9A", x"99", x"98", x"97", x"96", x"95", x"94", x"93", x"92", x"91", x"90", x"8F", x"8E", x"8D", x"8C", x"8B",
        x"89", x"88", x"87", x"86", x"85", x"83", x"82", x"81", x"80", x"7E", x"7D", x"7C", x"7A", x"79", x"78", x"76",
        x"75", x"73", x"72", x"70", x"6F", x"6E", x"6C", x"6B", x"69", x"67", x"66", x"64", x"63", x"61", x"60", x"5E",
        x"5C", x"5B", x"59", x"57", x"56", x"54", x"52", x"51", x"4F", x"4D", x"4B", x"49", x"48", x"46", x"44", x"42",
        x"40", x"3F", x"3D", x"3B", x"39", x"37", x"35", x"33", x"31", x"2F", x"2D", x"2B", x"29", x"27", x"25", x"23",
        x"21", x"1F", x"1D", x"1B", x"19", x"17", x"15", x"13", x"10", x"0E", x"0C", x"0A", x"08", x"06", x"03", x"00",
        x"01", x"04", x"06", x"08", x"0B", x"0D", x"10", x"12", x"14", x"17", x"19", x"1B", x"1D", x"20", x"22", x"24",
        x"26", x"29", x"2B", x"2D", x"2F", x"31", x"33", x"35", x"38", x"3A", x"3C", x"3E", x"40", x"42", x"44", x"46",
        x"48", x"4A", x"4B", x"4D", x"4F", x"51", x"53", x"55", x"57", x"58", x"5A", x"5C", x"5E", x"5F", x"61", x"63",
        x"65", x"66", x"68", x"6A", x"6B", x"6D", x"6E", x"70", x"71", x"73", x"75", x"76", x"77", x"79", x"7A", x"7C",
        x"7D", x"7F", x"80", x"81", x"83", x"84", x"85", x"87", x"88", x"89", x"8A", x"8B", x"8D", x"8E", x"8F", x"90",
        x"91", x"92", x"93", x"94", x"95", x"97", x"98", x"98", x"99", x"9A", x"9B", x"9C", x"9D", x"9E", x"9F", x"A0",
        x"A0", x"A1", x"A2", x"A3", x"A4", x"A4", x"A5", x"A6", x"A6", x"A7", x"A7", x"A8", x"A9", x"A9", x"AA", x"AA",
        x"AB", x"AB", x"AC", x"AC", x"AC", x"AD", x"AD", x"AE", x"AE", x"AE", x"AF", x"AF", x"AF", x"AF", x"AF", x"B0",
        x"B0", x"B0", x"B0", x"B0", x"B0", x"B0", x"B0", x"B0", x"B0", x"B0", x"B0", x"B0", x"B0", x"B0", x"B0", x"B0",
        x"AF", x"AF", x"AF", x"AF", x"AE", x"AE", x"AE", x"AD", x"AD", x"AD", x"AC", x"AC", x"AB", x"AB", x"AA", x"AA",
        x"A9", x"A9", x"A8", x"A7", x"A7", x"A6", x"A5", x"A5", x"A4", x"A3", x"A2", x"A2", x"A1", x"A0", x"9F", x"9E",
        x"9D", x"9C", x"9B", x"9A", x"99", x"98", x"97", x"96", x"95", x"94", x"93", x"91", x"90", x"8F", x"8E", x"8C",
        x"8B", x"8A", x"88", x"87", x"85", x"84", x"83", x"81", x"7F", x"7E", x"7C", x"7B", x"79", x"77", x"76", x"74",
        x"72", x"71", x"6F", x"6D", x"6B", x"69", x"67", x"65", x"63", x"61", x"5F", x"5D", x"5B", x"59", x"57", x"55",
        x"53", x"51", x"4E", x"4C", x"4A", x"48", x"45", x"43", x"41", x"3E", x"3C", x"39", x"37", x"34", x"32", x"2F",
        x"2C", x"2A", x"27", x"24", x"22", x"1F", x"1C", x"19", x"16", x"13", x"11", x"0E", x"0B", x"08", x"05", x"02"
        -- ]]]
    );
    -- log2(2 m + 1) + 9, 2048 an octave
    signal r_ln : t_m16 := (
        -- [[[ LN
        x"4800", x"54AE", x"5A93", x"5E75", x"615C", x"63AD", x"659B", x"6741",
        x"68B3", x"69FC", x"6B23", x"6C30", x"6D27", x"6E0A", x"6EDD", x"6FA2",
        x"705B", x"7109", x"71AD", x"7249", x"72DC", x"7369", x"73EF", x"7470",
        x"74EB", x"7561", x"75D3", x"7640", x"76AA", x"7710", x"7772", x"77D1",
        x"782E", x"7887", x"78DE", x"7933", x"7985", x"79D5", x"7A22", x"7A6E",
        x"7AB8", x"7B00", x"7B46", x"7B8B", x"7BCE", x"7C10", x"7C50", x"7C8F",
        x"7CCD", x"7D09", x"7D44", x"7D7E", x"7DB7", x"7DEF", x"7E25", x"7E5B",
        x"7E90", x"7EC4", x"7EF7", x"7F29", x"7F5A", x"7F8A", x"7FBA", x"7FE9",
        x"8017", x"8044", x"8071", x"809D", x"80C9", x"80F4", x"811E", x"8147",
        x"8170", x"8199", x"81C1", x"81E8", x"820F", x"8236", x"825B", x"8281",
        x"82A6", x"82CA", x"82EE", x"8312", x"8335", x"8358", x"837A", x"839C",
        x"83BE", x"83DF", x"8400", x"8420", x"8440", x"8460", x"847F", x"849F",
        x"84BD", x"84DC", x"84FA", x"8518", x"8535", x"8553", x"8570", x"858C",
        x"85A9", x"85C5", x"85E1", x"85FC", x"8618", x"8633", x"864E", x"8668",
        x"8683", x"869D", x"86B7", x"86D0", x"86EA", x"8703", x"871C", x"8735",
        x"874E", x"8766", x"877E", x"8796", x"87AE", x"87C6", x"87DD", x"87F4",
        x"880C", x"8822", x"8839", x"8850", x"8866", x"887C", x"8892", x"88A8",
        x"88BE", x"88D4", x"88E9", x"88FE", x"8913", x"8928", x"893D", x"8952",
        x"8966", x"897B", x"898F", x"89A3", x"89B7", x"89CB", x"89DE", x"89F2",
        x"8A05", x"8A19", x"8A2C", x"8A3F", x"8A52", x"8A65", x"8A77", x"8A8A",
        x"8A9D", x"8AAF", x"8AC1", x"8AD3", x"8AE5", x"8AF7", x"8B09", x"8B1B",
        x"8B2C", x"8B3E", x"8B4F", x"8B60", x"8B72", x"8B83", x"8B94", x"8BA5",
        x"8BB5", x"8BC6", x"8BD7", x"8BE7", x"8BF8", x"8C08", x"8C18", x"8C28",
        x"8C38", x"8C48", x"8C58", x"8C68", x"8C78", x"8C87", x"8C97", x"8CA6",
        x"8CB6", x"8CC5", x"8CD4", x"8CE3", x"8CF2", x"8D01", x"8D10", x"8D1F",
        x"8D2E", x"8D3D", x"8D4B", x"8D5A", x"8D68", x"8D77", x"8D85", x"8D93",
        x"8DA2", x"8DB0", x"8DBE", x"8DCC", x"8DDA", x"8DE8", x"8DF5", x"8E03",
        x"8E11", x"8E1E", x"8E2C", x"8E3A", x"8E47", x"8E54", x"8E62", x"8E6F",
        x"8E7C", x"8E89", x"8E96", x"8EA3", x"8EB0", x"8EBD", x"8ECA", x"8ED7",
        x"8EE4", x"8EF0", x"8EFD", x"8F09", x"8F16", x"8F22", x"8F2F", x"8F3B",
        x"8F47", x"8F54", x"8F60", x"8F6C", x"8F78", x"8F84", x"8F90", x"8F9C",
        x"8FA8", x"8FB4", x"8FC0", x"8FCC", x"8FD7", x"8FE3", x"8FEF", x"8FFA",
        x"9006", x"9011", x"901D", x"9028", x"9033", x"903F", x"904A", x"9055",
        x"9061", x"906C", x"9077", x"9082", x"908D", x"9098", x"90A3", x"90AE",
        x"90B9", x"90C3", x"90CE", x"90D9", x"90E4", x"90EE", x"90F9", x"9103",
        x"910E", x"9119", x"9123", x"912D", x"9138", x"9142", x"914D", x"9157",
        x"9161", x"916B", x"9176", x"9180", x"918A", x"9194", x"919E", x"91A8",
        x"91B2", x"91BC", x"91C6", x"91D0", x"91DA", x"91E3", x"91ED", x"91F7",
        x"9201", x"920A", x"9214", x"921E", x"9227", x"9231", x"923A", x"9244",
        x"924D", x"9257", x"9260", x"9269", x"9273", x"927C", x"9285", x"928F",
        x"9298", x"92A1", x"92AA", x"92B3", x"92BD", x"92C6", x"92CF", x"92D8",
        x"92E1", x"92EA", x"92F3", x"92FC", x"9305", x"930D", x"9316", x"931F",
        x"9328", x"9331", x"9339", x"9342", x"934B", x"9353", x"935C", x"9365",
        x"936D", x"9376", x"937E", x"9387", x"938F", x"9398", x"93A0", x"93A9",
        x"93B1", x"93B9", x"93C2", x"93CA", x"93D2", x"93DB", x"93E3", x"93EB",
        x"93F3", x"93FC", x"9404", x"940C", x"9414", x"941C", x"9424", x"942C",
        x"9434", x"943C", x"9444", x"944C", x"9454", x"945C", x"9464", x"946C",
        x"9474", x"947C", x"9483", x"948B", x"9493", x"949B", x"94A2", x"94AA",
        x"94B2", x"94BA", x"94C1", x"94C9", x"94D0", x"94D8", x"94E0", x"94E7",
        x"94EF", x"94F6", x"94FE", x"9505", x"950D", x"9514", x"951C", x"9523",
        x"952A", x"9532", x"9539", x"9540", x"9548", x"954F", x"9556", x"955E",
        x"9565", x"956C", x"9573", x"957A", x"9582", x"9589", x"9590", x"9597",
        x"959E", x"95A5", x"95AC", x"95B3", x"95BA", x"95C1", x"95C8", x"95CF",
        x"95D6", x"95DD", x"95E4", x"95EB", x"95F2", x"95F9", x"9600", x"9607",
        x"960D", x"9614", x"961B", x"9622", x"9629", x"962F", x"9636", x"963D",
        x"9644", x"964A", x"9651", x"9658", x"965E", x"9665", x"966C", x"9672",
        x"9679", x"967F", x"9686", x"968C", x"9693", x"969A", x"96A0", x"96A7",
        x"96AD", x"96B3", x"96BA", x"96C0", x"96C7", x"96CD", x"96D4", x"96DA",
        x"96E0", x"96E7", x"96ED", x"96F3", x"96FA", x"9700", x"9706", x"970D",
        x"9713", x"9719", x"971F", x"9725", x"972C", x"9732", x"9738", x"973E",
        x"9744", x"974B", x"9751", x"9757", x"975D", x"9763", x"9769", x"976F",
        x"9775", x"977B", x"9781", x"9787", x"978D", x"9793", x"9799", x"979F",
        x"97A5", x"97AB", x"97B1", x"97B7", x"97BD", x"97C3", x"97C9", x"97CF",
        x"97D4", x"97DA", x"97E0", x"97E6", x"97EC", x"97F2", x"97F7", x"97FD"
        -- ]]]
    );
    -- 2 atan(2 ^ -l), pi = 8192: half the value (11 bits) and the way to the next (5)
    signal r_gd : t_r16 := (
        -- [[[ GD
        x"FFFB", x"FC9D", x"F8FC", x"F57C", x"F1FC", x"EE7C", x"EAFC", x"E77C",
        x"E3FC", x"E07B", x"DD1C", x"D99B", x"D63C", x"D2BB", x"CF5B", x"CBFA",
        x"C8BB", x"C55A", x"C21A", x"BEDA", x"BB9A", x"B859", x"B53A", x"B21A",
        x"AEF9", x"ABD9", x"A8D9", x"A5B8", x"A2D8", x"9FD7", x"9CF8", x"9A17",
        x"9737", x"9456", x"9196", x"8ED5", x"8C36", x"8996", x"86F5", x"8454",
        x"81D4", x"7F54", x"7CD4", x"7A53", x"77F2", x"75B3", x"7352", x"7112",
        x"6ED2", x"6C91", x"6A71", x"6851", x"6630", x"6430", x"6230", x"6030",
        x"5E2F", x"5C4F", x"5A6F", x"588E", x"56CE", x"550E", x"534E", x"518D",
        x"4FEE", x"4E2D", x"4CAD", x"4B0D", x"496C", x"47EC", x"466B", x"450C",
        x"438B", x"422B", x"40CB", x"3F6B", x"3E0A", x"3CCA", x"3B8A", x"3A4A",
        x"390A", x"37C9", x"36A9", x"3589", x"3469", x"3349", x"3228", x"3128",
        x"3029", x"2F07", x"2E28", x"2D28", x"2C27", x"2B48", x"2A47", x"2967",
        x"2887", x"27A7", x"26C6", x"2607", x"2526", x"2466", x"23A6", x"22E6",
        x"2226", x"2166", x"20A5", x"2006", x"1F45", x"1EA5", x"1E05", x"1D65",
        x"1CC5", x"1C25", x"1B85", x"1AE4", x"1A65", x"19C4", x"1945", x"18A4",
        x"1824", x"17A4", x"1724", x"16A4", x"1624", x"15A3", x"1544", x"14C3",
        x"517C", x"4DFA", x"4AB9", x"4799", x"4477", x"4196", x"3ED5", x"3C35",
        x"3993", x"3733", x"34D2", x"3291", x"3070", x"2E70", x"2C6F", x"2A8E",
        x"28CE", x"270D", x"256D", x"23CC", x"224C", x"20CB", x"1F6B", x"1E0A",
        x"1CCA", x"1B89", x"1A69", x"1948", x"1849", x"1728", x"1648", x"1547",
        x"1467", x"1387", x"12A6", x"11E6", x"1126", x"1066", x"0FA5", x"0F05",
        x"0E65", x"0DC5", x"0D24", x"0CA4", x"0C24", x"0BA4", x"0B24", x"0AA4",
        x"0A23", x"09C4", x"0964", x"08E3", x"0883", x"0822", x"07E3", x"0783",
        x"0722", x"06E2", x"06A3", x"0642", x"0602", x"05C2", x"0582", x"0542",
        x"0522", x"04E2", x"04A2", x"0482", x"0442", x"0422", x"03E1", x"03C2",
        x"03A2", x"0360", x"0341", x"0321", x"0301", x"02E1", x"02C1", x"02A1",
        x"0281", x"0260", x"0262", x"0241", x"0221", x"0200", x"0201", x"01E1",
        x"01C0", x"01C1", x"01A0", x"01A1", x"0181", x"0160", x"0160", x"0161",
        x"0140", x"0141", x"0120", x"0121", x"0100", x"0100", x"0101", x"00E0",
        x"00E0", x"00E1", x"00E1", x"00C0", x"00C0", x"00C1", x"00A0", x"00A0",
        x"00A0", x"00A1", x"00A1", x"0080", x"0080", x"0080", x"0080", x"0081",
        x"0081", x"0060", x"0060", x"0060", x"0060", x"0060", x"0061", x"0061"
        -- ]]]
    );
    -- a tile's number -> its hue, and eight more bits by chance
    signal r_ha : t_r16 := (
        -- [[[ HA
        x"6854", x"2CB2", x"B2D0", x"38E2", x"9A97", x"9148", x"F8EA", x"BE84",
        x"D718", x"1996", x"A30B", x"7B28", x"31AF", x"78B0", x"66C1", x"8E6A",
        x"C7FB", x"F76F", x"46E3", x"5774", x"5B7E", x"E74B", x"B74D", x"D014",
        x"27E3", x"AA89", x"106D", x"07F2", x"0AD6", x"8021", x"3FAD", x"8204",
        x"C637", x"0518", x"1F20", x"9381", x"F465", x"36CE", x"AC43", x"AFD9",
        x"55BB", x"E468", x"5E78", x"6F7E", x"C5E8", x"309C", x"9F93", x"B436",
        x"5A3C", x"3ABC", x"2AB5", x"A5DD", x"1C16", x"D258", x"C3E3", x"CC6A",
        x"72EF", x"EA54", x"3CA1", x"6163", x"DECA", x"3212", x"8F3B", x"77BF",
        x"4E21", x"AEA0", x"94BC", x"65F8", x"AD1F", x"1D79", x"7946", x"1B9B",
        x"EDBA", x"E969", x"2EFB", x"7D82", x"9B49", x"2BE2", x"3B46", x"D48C",
        x"C938", x"6E31", x"97FE", x"0B2F", x"85E1", x"453D", x"43E5", x"6BC5",
        x"ECDF", x"EFE9", x"9D8B", x"C45A", x"95E9", x"C87A", x"0294", x"B37C",
        x"760B", x"D328", x"8CAC", x"DF74", x"8DF0", x"F123", x"215A", x"6A0B",
        x"1430", x"9965", x"1709", x"1344", x"0F10", x"9C12", x"CE53", x"0C9B",
        x"41DE", x"A8BC", x"759B", x"F50B", x"5401", x"A783", x"582F", x"DD70",
        x"B623", x"BF13", x"447B", x"A285", x"1AC7", x"ABE6", x"FC19", x"7CBB",
        x"5C3E", x"16C5", x"CD1E", x"DC68", x"5D0C", x"3939", x"4A4D", x"53C6",
        x"8434", x"F9EA", x"60A7", x"7A28", x"01B5", x"6246", x"678F", x"CAEF",
        x"2635", x"6DBB", x"9688", x"74F0", x"D10C", x"0863", x"89C8", x"34AE",
        x"639E", x"0D17", x"F204", x"DA08", x"BA96", x"A68F", x"5261", x"BD1D",
        x"285D", x"12B3", x"FBE0", x"8BB5", x"FFF2", x"1E6F", x"9228", x"FD39",
        x"EBAE", x"EEE4", x"2D52", x"BBE9", x"503C", x"F3AF", x"0E23", x"4999",
        x"C224", x"3D3C", x"702A", x"B059", x"4DB4", x"B5A3", x"20FA", x"FE5F",
        x"33A4", x"0061", x"3ED2", x"73AA", x"71D3", x"2413", x"C039", x"CB32",
        x"8A15", x"D9BB", x"D6BE", x"E829", x"C111", x"989C", x"D8D2", x"562F",
        x"832B", x"64D5", x"5184", x"40DC", x"9EE2", x"F095", x"E3A2", x"5F9A",
        x"35BC", x"E24C", x"59DB", x"0945", x"B8A1", x"47F0", x"2FE9", x"6908",
        x"2207", x"117C", x"298F", x"A9DC", x"4C9C", x"D5A2", x"3757", x"18EB",
        x"E180", x"CFA8", x"7E66", x"035C", x"2323", x"1527", x"25B2", x"901E",
        x"6C5A", x"7FE2", x"F66D", x"42A1", x"E5F1", x"BC7A", x"E60C", x"DB8A",
        x"8604", x"4FC2", x"8809", x"04F3", x"FA6D", x"4B0F", x"87DC", x"B111",
        x"06B4", x"E049", x"A44D", x"B990", x"A0FC", x"815A", x"A1F2", x"4853"
        -- ]]]
    );
    -- hue -> light; hue -> Cb, Cr
    signal r_hy : t_r8 := (
        -- [[[ HY
        x"67", x"6A", x"6D", x"70", x"73", x"76", x"79", x"7C", x"7F", x"82", x"85", x"88", x"8B", x"8E", x"91", x"94",
        x"97", x"9A", x"9D", x"A0", x"A3", x"A6", x"A9", x"AC", x"AF", x"B2", x"B5", x"B8", x"BB", x"BE", x"C1", x"C4",
        x"C6", x"C9", x"CC", x"CF", x"D2", x"D5", x"D8", x"DB", x"DE", x"E1", x"E4", x"E6", x"E4", x"E3", x"E1", x"E0",
        x"DE", x"DD", x"DB", x"DA", x"D8", x"D7", x"D5", x"D4", x"D2", x"D1", x"CF", x"CD", x"CC", x"CA", x"C9", x"C7",
        x"C6", x"C4", x"C3", x"C1", x"C0", x"BE", x"BD", x"BB", x"BA", x"B8", x"B7", x"B5", x"B4", x"B2", x"B1", x"AF",
        x"AE", x"AC", x"AB", x"A9", x"A8", x"A6", x"A6", x"A6", x"A7", x"A8", x"A8", x"A9", x"A9", x"AA", x"AB", x"AB",
        x"AC", x"AC", x"AD", x"AD", x"AE", x"AF", x"AF", x"B0", x"B0", x"B1", x"B1", x"B2", x"B3", x"B3", x"B4", x"B4",
        x"B5", x"B6", x"B6", x"B7", x"B7", x"B8", x"B8", x"B9", x"BA", x"BA", x"BB", x"BB", x"BC", x"BC", x"BD", x"BE",
        x"BE", x"BB", x"B8", x"B5", x"B2", x"AF", x"AC", x"A9", x"A6", x"A3", x"A0", x"9D", x"9A", x"97", x"94", x"91",
        x"8E", x"8B", x"89", x"86", x"83", x"80", x"7D", x"7A", x"77", x"74", x"71", x"6E", x"6B", x"68", x"65", x"62",
        x"5F", x"5C", x"59", x"56", x"53", x"50", x"4D", x"4A", x"47", x"44", x"41", x"3F", x"41", x"43", x"44", x"46",
        x"47", x"49", x"4A", x"4C", x"4D", x"4F", x"50", x"52", x"53", x"55", x"56", x"58", x"59", x"5B", x"5C", x"5E",
        x"5F", x"61", x"62", x"64", x"65", x"67", x"68", x"6A", x"6C", x"6D", x"6F", x"70", x"72", x"73", x"75", x"76",
        x"78", x"79", x"7B", x"7C", x"7E", x"7F", x"7F", x"7F", x"7E", x"7E", x"7D", x"7C", x"7C", x"7B", x"7B", x"7A",
        x"7A", x"79", x"78", x"78", x"77", x"77", x"76", x"76", x"75", x"74", x"74", x"73", x"73", x"72", x"71", x"71",
        x"70", x"70", x"6F", x"6F", x"6E", x"6D", x"6D", x"6C", x"6C", x"6B", x"6B", x"6A", x"69", x"69", x"68", x"68"
        -- ]]]
    );
    signal r_hc : t_m8 := (
        -- [[[ HC
        x"E0", x"DE", x"DD", x"DB", x"DA", x"D9", x"D7", x"D6", x"D4", x"D3", x"D1", x"D0", x"CE", x"CD", x"CB", x"CA",
        x"C8", x"C7", x"C5", x"C4", x"C2", x"C1", x"BF", x"BE", x"BC", x"BB", x"B9", x"B8", x"B7", x"B5", x"B4", x"B2",
        x"B1", x"AF", x"AE", x"AC", x"AB", x"A9", x"A8", x"A6", x"A5", x"A3", x"A2", x"A1", x"A2", x"A3", x"A3", x"A4",
        x"A5", x"A6", x"A6", x"A7", x"A8", x"A9", x"A9", x"AA", x"AB", x"AC", x"AC", x"AD", x"AE", x"AF", x"AF", x"B0",
        x"B1", x"B2", x"B2", x"B3", x"B4", x"B5", x"B5", x"B6", x"B7", x"B8", x"B8", x"B9", x"BA", x"BB", x"BB", x"BC",
        x"BD", x"BE", x"BE", x"BF", x"C0", x"C1", x"C2", x"C5", x"C7", x"C9", x"CB", x"CE", x"D0", x"D2", x"D4", x"D7",
        x"D9", x"DB", x"DD", x"DF", x"E2", x"E4", x"E6", x"E8", x"EB", x"ED", x"EF", x"F1", x"F4", x"F6", x"F8", x"FA",
        x"FC", x"FF", x"01", x"03", x"05", x"08", x"0A", x"0C", x"0E", x"10", x"13", x"15", x"17", x"19", x"1C", x"1E",
        x"20", x"22", x"23", x"25", x"26", x"27", x"29", x"2A", x"2C", x"2D", x"2F", x"30", x"32", x"33", x"35", x"36",
        x"38", x"39", x"3B", x"3C", x"3E", x"3F", x"41", x"42", x"44", x"45", x"47", x"48", x"49", x"4B", x"4C", x"4E",
        x"4F", x"51", x"52", x"54", x"55", x"57", x"58", x"5A", x"5B", x"5D", x"5E", x"5F", x"5E", x"5D", x"5D", x"5C",
        x"5B", x"5A", x"5A", x"59", x"58", x"57", x"57", x"56", x"55", x"54", x"54", x"53", x"52", x"51", x"51", x"50",
        x"4F", x"4E", x"4E", x"4D", x"4C", x"4B", x"4B", x"4A", x"49", x"48", x"48", x"47", x"46", x"45", x"45", x"44",
        x"43", x"42", x"42", x"41", x"40", x"3F", x"3E", x"3B", x"39", x"37", x"35", x"32", x"30", x"2E", x"2C", x"29",
        x"27", x"25", x"23", x"21", x"1E", x"1C", x"1A", x"18", x"15", x"13", x"11", x"0F", x"0C", x"0A", x"08", x"06",
        x"04", x"01", x"FF", x"FD", x"FB", x"F8", x"F6", x"F4", x"F2", x"F0", x"ED", x"EB", x"E9", x"E7", x"E4", x"E2",
        x"5F", x"5D", x"5B", x"5A", x"58", x"56", x"54", x"52", x"50", x"4E", x"4C", x"4B", x"49", x"47", x"45", x"43",
        x"41", x"3F", x"3E", x"3C", x"3A", x"38", x"36", x"34", x"32", x"30", x"2F", x"2D", x"2B", x"29", x"27", x"25",
        x"23", x"22", x"20", x"1E", x"1C", x"1A", x"18", x"16", x"14", x"13", x"11", x"0F", x"0D", x"0A", x"08", x"06",
        x"04", x"01", x"FF", x"FD", x"FB", x"F8", x"F6", x"F4", x"F2", x"F0", x"ED", x"EB", x"E9", x"E7", x"E4", x"E2",
        x"E0", x"DE", x"DB", x"D9", x"D7", x"D5", x"D3", x"D0", x"CE", x"CC", x"CA", x"C7", x"C5", x"C3", x"C1", x"BE",
        x"BC", x"BA", x"B8", x"B6", x"B3", x"B1", x"B0", x"B0", x"AF", x"AF", x"AF", x"AE", x"AE", x"AE", x"AD", x"AD",
        x"AC", x"AC", x"AC", x"AB", x"AB", x"AB", x"AA", x"AA", x"AA", x"A9", x"A9", x"A8", x"A8", x"A8", x"A7", x"A7",
        x"A7", x"A6", x"A6", x"A6", x"A5", x"A5", x"A4", x"A4", x"A4", x"A3", x"A3", x"A3", x"A2", x"A2", x"A2", x"A1",
        x"A1", x"A3", x"A5", x"A6", x"A8", x"AA", x"AC", x"AE", x"B0", x"B2", x"B4", x"B5", x"B7", x"B9", x"BB", x"BD",
        x"BF", x"C1", x"C2", x"C4", x"C6", x"C8", x"CA", x"CC", x"CE", x"D0", x"D1", x"D3", x"D5", x"D7", x"D9", x"DB",
        x"DD", x"DE", x"E0", x"E2", x"E4", x"E6", x"E8", x"EA", x"EC", x"ED", x"EF", x"F1", x"F3", x"F6", x"F8", x"FA",
        x"FC", x"FF", x"01", x"03", x"05", x"08", x"0A", x"0C", x"0E", x"10", x"13", x"15", x"17", x"19", x"1C", x"1E",
        x"20", x"22", x"25", x"27", x"29", x"2B", x"2D", x"30", x"32", x"34", x"36", x"39", x"3B", x"3D", x"3F", x"42",
        x"44", x"46", x"48", x"4A", x"4D", x"4F", x"50", x"50", x"51", x"51", x"51", x"52", x"52", x"52", x"53", x"53",
        x"54", x"54", x"54", x"55", x"55", x"55", x"56", x"56", x"56", x"57", x"57", x"58", x"58", x"58", x"59", x"59",
        x"59", x"5A", x"5A", x"5A", x"5B", x"5B", x"5C", x"5C", x"5C", x"5D", x"5D", x"5D", x"5E", x"5E", x"5E", x"5F"
        -- ]]]
    );
    -- distance to the edge -> light, 64 = full: a dark tile and the glow on it (three sizes of pixel), a lit one, a lit one with a seam
    signal r_mt : t_m8 := (
        -- [[[ MT
        x"25", x"24", x"24", x"23", x"23", x"22", x"22", x"21", x"20", x"20", x"1F", x"1E", x"1D", x"1C", x"1B", x"1A",
        x"18", x"17", x"16", x"14", x"13", x"12", x"11", x"10", x"10", x"0F", x"0F", x"0F", x"0E", x"0E", x"0E", x"0D",
        x"0D", x"0D", x"0C", x"0C", x"0B", x"0B", x"0A", x"0A", x"09", x"09", x"08", x"08", x"07", x"07", x"06", x"06",
        x"05", x"05", x"04", x"04", x"04", x"03", x"03", x"03", x"02", x"02", x"02", x"02", x"01", x"01", x"01", x"01",
        x"25", x"24", x"24", x"23", x"23", x"22", x"22", x"21", x"20", x"20", x"1F", x"1E", x"1D", x"1C", x"1B", x"1A",
        x"18", x"17", x"16", x"14", x"13", x"12", x"11", x"10", x"0E", x"0E", x"0D", x"0D", x"0D", x"0C", x"0C", x"0B",
        x"0B", x"0A", x"0A", x"09", x"09", x"08", x"08", x"07", x"07", x"06", x"06", x"05", x"05", x"04", x"04", x"04",
        x"03", x"03", x"03", x"02", x"02", x"02", x"02", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"00", x"00",
        x"25", x"24", x"24", x"23", x"23", x"22", x"22", x"21", x"20", x"20", x"1F", x"1E", x"1D", x"1C", x"1B", x"1A",
        x"18", x"17", x"16", x"14", x"13", x"12", x"11", x"10", x"0D", x"0C", x"0C", x"0B", x"0B", x"0A", x"0A", x"09",
        x"09", x"08", x"08", x"07", x"07", x"06", x"06", x"05", x"05", x"04", x"04", x"04", x"03", x"03", x"03", x"02",
        x"02", x"02", x"02", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"00", x"00", x"00", x"00", x"00", x"00",
        x"26", x"27", x"27", x"28", x"28", x"29", x"2A", x"2B", x"2C", x"2D", x"2E", x"2F", x"30", x"32", x"33", x"34",
        x"36", x"38", x"39", x"3B", x"3C", x"3E", x"3F", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40",
        x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40",
        x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40",
        x"04", x"05", x"05", x"05", x"06", x"07", x"07", x"08", x"08", x"09", x"0A", x"0B", x"0C", x"0D", x"0E", x"0F",
        x"11", x"12", x"14", x"16", x"18", x"1A", x"1C", x"1E", x"21", x"23", x"26", x"29", x"2C", x"2F", x"32", x"36",
        x"39", x"3B", x"3E", x"3F", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40",
        x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00"
        -- ]]]
    );
    -- what the processor writes, a bank shown and a bank in work: the rings' height + 4 (8192 a unit), their scale (log2), their light
    signal r_tw : t_r16 := (
        -- [[[ TW
        x"2E70", x"2E83", x"2E9E", x"2EC1", x"2EE1", x"2F0B", x"2F39", x"2F73",
        x"2FA8", x"2FF5", x"303D", x"3095", x"30F3", x"3164", x"31DB", x"325A",
        x"32EE", x"338B", x"342E", x"34EB", x"35C2", x"36A2", x"378B", x"387B",
        x"399C", x"3AB1", x"3BE3", x"3D1C", x"3E72", x"3FCD", x"4145", x"42C1",
        x"4458", x"45F1", x"47A2", x"4954", x"4B1B", x"4CDF", x"4EB5", x"5087",
        x"527E", x"5455", x"564E", x"583B", x"5A43", x"5C3B", x"5E36", x"6031",
        x"622A", x"641F", x"660E", x"6804", x"69EF", x"6BDB", x"6DB8", x"6F90",
        x"7156", x"731E", x"74DA", x"7687", x"7825", x"79BA", x"7B42", x"7CBC",
        x"7E26", x"7F85", x"80CF", x"820B", x"8339", x"8456", x"8563", x"8661",
        x"874D", x"882C", x"88FB", x"89BD", x"8A70", x"8B14", x"8BAE", x"8C3B",
        x"8CBC", x"8D33", x"8D9F", x"8E02", x"8E5C", x"8EAE", x"8EF9", x"8F3C",
        x"8F79", x"8FB0", x"8FED", x"9043", x"90F7", x"9284", x"950B", x"9741",
        x"96F3", x"9445", x"91ED", x"911C", x"9107", x"9116", x"9123", x"9130",
        x"913C", x"9146", x"914E", x"9156", x"915D", x"9164", x"9169", x"916F",
        x"9173", x"9177", x"917A", x"917E", x"9181", x"9184", x"9186", x"9188",
        x"918A", x"918C", x"918D", x"918F", x"918F", x"9190", x"9192", x"9193",
        x"2E70", x"2E83", x"2E9E", x"2EC1", x"2EE1", x"2F0B", x"2F39", x"2F73",
        x"2FA8", x"2FF5", x"303D", x"3095", x"30F3", x"3164", x"31DB", x"325A",
        x"32EE", x"338B", x"342E", x"34EB", x"35C2", x"36A2", x"378B", x"387B",
        x"399C", x"3AB1", x"3BE3", x"3D1C", x"3E72", x"3FCD", x"4145", x"42C1",
        x"4458", x"45F1", x"47A2", x"4954", x"4B1B", x"4CDF", x"4EB5", x"5087",
        x"527E", x"5455", x"564E", x"583B", x"5A43", x"5C3B", x"5E36", x"6031",
        x"622A", x"641F", x"660E", x"6804", x"69EF", x"6BDB", x"6DB8", x"6F90",
        x"7156", x"731E", x"74DA", x"7687", x"7825", x"79BA", x"7B42", x"7CBC",
        x"7E26", x"7F85", x"80CF", x"820B", x"8339", x"8456", x"8563", x"8661",
        x"874D", x"882C", x"88FB", x"89BD", x"8A70", x"8B14", x"8BAE", x"8C3B",
        x"8CBC", x"8D33", x"8D9F", x"8E02", x"8E5C", x"8EAE", x"8EF9", x"8F3C",
        x"8F79", x"8FB0", x"8FED", x"9043", x"90F7", x"9284", x"950B", x"9741",
        x"96F3", x"9445", x"91ED", x"911C", x"9107", x"9116", x"9123", x"9130",
        x"913C", x"9146", x"914E", x"9156", x"915D", x"9164", x"9169", x"916F",
        x"9173", x"9177", x"917A", x"917E", x"9181", x"9184", x"9186", x"9188",
        x"918A", x"918C", x"918D", x"918F", x"918F", x"9190", x"9192", x"9193"
        -- ]]]
    );
    signal r_tl : t_r16 := (
        -- [[[ TL
        x"1C2A", x"1C2C", x"1C2E", x"1C30", x"1C33", x"1C36", x"1C39", x"1C3E",
        x"1C42", x"1C47", x"1C4D", x"1C53", x"1C5A", x"1C63", x"1C6C", x"1C76",
        x"1C81", x"1C8D", x"1C9A", x"1CA8", x"1CB9", x"1CCB", x"1CDD", x"1CF0",
        x"1D07", x"1D1E", x"1D37", x"1D50", x"1D6D", x"1D8A", x"1DA9", x"1DCA",
        x"1DED", x"1E11", x"1E37", x"1E5E", x"1E87", x"1EB1", x"1EDD", x"1F09",
        x"1F3A", x"1F68", x"1F9A", x"1FCC", x"2002", x"2037", x"206D", x"20A4",
        x"20DC", x"2115", x"214E", x"2189", x"21C4", x"2200", x"223B", x"2278",
        x"22B3", x"22EF", x"232B", x"2367", x"23A1", x"23DB", x"2415", x"244D",
        x"2484", x"24BB", x"24EF", x"2522", x"2553", x"2583", x"25B0", x"25DC",
        x"2604", x"262C", x"2651", x"2674", x"2695", x"26B3", x"26D0", x"26EA",
        x"2703", x"2719", x"272E", x"2742", x"2753", x"2763", x"2772", x"277F",
        x"278C", x"2797", x"27A3", x"27B4", x"27D9", x"282C", x"28B7", x"2937",
        x"2925", x"288C", x"280C", x"27E1", x"27DC", x"27DF", x"27E2", x"27E5",
        x"27E7", x"27E9", x"27EB", x"27ED", x"27EE", x"27EF", x"27F0", x"27F2",
        x"27F2", x"27F3", x"27F4", x"27F5", x"27F5", x"27F6", x"27F7", x"27F7",
        x"27F7", x"27F8", x"27F8", x"27F8", x"27F8", x"27F9", x"27F9", x"27F9",
        x"1C2A", x"1C2C", x"1C2E", x"1C30", x"1C33", x"1C36", x"1C39", x"1C3E",
        x"1C42", x"1C47", x"1C4D", x"1C53", x"1C5A", x"1C63", x"1C6C", x"1C76",
        x"1C81", x"1C8D", x"1C9A", x"1CA8", x"1CB9", x"1CCB", x"1CDD", x"1CF0",
        x"1D07", x"1D1E", x"1D37", x"1D50", x"1D6D", x"1D8A", x"1DA9", x"1DCA",
        x"1DED", x"1E11", x"1E37", x"1E5E", x"1E87", x"1EB1", x"1EDD", x"1F09",
        x"1F3A", x"1F68", x"1F9A", x"1FCC", x"2002", x"2037", x"206D", x"20A4",
        x"20DC", x"2115", x"214E", x"2189", x"21C4", x"2200", x"223B", x"2278",
        x"22B3", x"22EF", x"232B", x"2367", x"23A1", x"23DB", x"2415", x"244D",
        x"2484", x"24BB", x"24EF", x"2522", x"2553", x"2583", x"25B0", x"25DC",
        x"2604", x"262C", x"2651", x"2674", x"2695", x"26B3", x"26D0", x"26EA",
        x"2703", x"2719", x"272E", x"2742", x"2753", x"2763", x"2772", x"277F",
        x"278C", x"2797", x"27A3", x"27B4", x"27D9", x"282C", x"28B7", x"2937",
        x"2925", x"288C", x"280C", x"27E1", x"27DC", x"27DF", x"27E2", x"27E5",
        x"27E7", x"27E9", x"27EB", x"27ED", x"27EE", x"27EF", x"27F0", x"27F2",
        x"27F2", x"27F3", x"27F4", x"27F5", x"27F5", x"27F6", x"27F7", x"27F7",
        x"27F7", x"27F8", x"27F8", x"27F8", x"27F8", x"27F9", x"27F9", x"27F9"
        -- ]]]
    );
    signal r_tt : t_r8 := (
        -- [[[ TT
        x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"15",
        x"15", x"15", x"15", x"15", x"16", x"16", x"16", x"17", x"17", x"18", x"18", x"19", x"1A", x"1A", x"1B", x"1C",
        x"1D", x"1E", x"1F", x"20", x"21", x"23", x"24", x"25", x"26", x"28", x"29", x"2A", x"2C", x"2D", x"2F", x"30",
        x"31", x"32", x"34", x"35", x"36", x"37", x"38", x"39", x"3A", x"3B", x"3C", x"3C", x"3D", x"3D", x"3E", x"3E",
        x"3F", x"3F", x"3F", x"3F", x"3F", x"3F", x"3F", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40",
        x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"43", x"4B", x"5A", x"66", x"5F",
        x"44", x"33", x"37", x"3E", x"3F", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"38", x"30", x"28",
        x"20", x"18", x"10", x"08", x"80", x"83", x"86", x"89", x"8C", x"8F", x"92", x"95", x"98", x"9B", x"9E", x"A1",
        x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"15",
        x"15", x"15", x"15", x"15", x"16", x"16", x"16", x"17", x"17", x"18", x"18", x"19", x"1A", x"1A", x"1B", x"1C",
        x"1D", x"1E", x"1F", x"20", x"21", x"23", x"24", x"25", x"26", x"28", x"29", x"2A", x"2C", x"2D", x"2F", x"30",
        x"31", x"32", x"34", x"35", x"36", x"37", x"38", x"39", x"3A", x"3B", x"3C", x"3C", x"3D", x"3D", x"3E", x"3E",
        x"3F", x"3F", x"3F", x"3F", x"3F", x"3F", x"3F", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40",
        x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"43", x"4B", x"5A", x"66", x"5F",
        x"44", x"33", x"37", x"3E", x"3F", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"38", x"30", x"28",
        x"20", x"18", x"10", x"08", x"80", x"83", x"86", x"89", x"8C", x"8F", x"92", x"95", x"98", x"9B", x"9E", x"A1"
        -- ]]]
    );
    -- the processor's program, numbers and tables
    signal r_pm : t_m16 := (
        -- [[[ PM
        x"0032", x"3059", x"D00C", x"0060", x"8034", x"8310", x"0C20", x"8308",
        x"0034", x"3059", x"E004", x"8304", x"8301", x"0059", x"8032", x"005E",
        x"8034", x"8310", x"0E00", x"3C00", x"3064", x"E018", x"1067", x"E01A",
        x"0E00", x"8C00", x"0034", x"3059", x"E010", x"0209", x"8035", x"005D",
        x"8034", x"8310", x"0C28", x"1C08", x"8C28", x"0034", x"3059", x"E020",
        x"0003", x"307F", x"8036", x"E02E", x"0058", x"3036", x"8037", x"6037",
        x"120E", x"8037", x"0036", x"E037", x"0033", x"3037", x"C039", x"0033",
        x"1037", x"8036", x"500E", x"8037", x"102E", x"802E", x"0037", x"4068",
        x"0206", x"8037", x"0036", x"3037", x"8033", x"0035", x"3059", x"8035",
        x"3059", x"E01F", x"002A", x"8038", x"003D", x"8039", x"C1E0", x"0053",
        x"8042", x"0000", x"607B", x"1079", x"8036", x"0000", x"6036", x"107A",
        x"8043", x"006D", x"6042", x"1043", x"8043", x"0029", x"8038", x"003E",
        x"8039", x"C1E0", x"0053", x"8042", x"0088", x"3001", x"606E", x"6042",
        x"8036", x"0001", x"607E", x"1075", x"1036", x"8044", x"8038", x"003F",
        x"8039", x"C1E0", x"0053", x"8045", x"0044", x"107F", x"8038", x"0040",
        x"8039", x"C1E0", x"0053", x"8046", x"0208", x"8310", x"0C18", x"8047",
        x"0C10", x"8048", x"0046", x"6048", x"8036", x"0045", x"3036", x"8020",
        x"0046", x"6080", x"8021", x"0045", x"6048", x"1046", x"5002", x"8022",
        x"0045", x"6080", x"8023", x"0043", x"6048", x"8036", x"1036", x"1022",
        x"8024", x"0045", x"5004", x"1043", x"4080", x"8036", x"0206", x"501A",
        x"E0A2", x"105F", x"8037", x"0036", x"120E", x"120E", x"120E", x"1037",
        x"8025", x"0043", x"6045", x"8049", x"0007", x"307F", x"8036", x"E0B8",
        x"0058", x"3036", x"6086", x"8037", x"0058", x"3037", x"3037", x"C0BA",
        x"6085", x"120E", x"8026", x"020A", x"E0DF", x"0028", x"E0C0", x"308A",
        x"8036", x"307C", x"D0C5", x"0026", x"C0D7", x"0036", x"6084", x"120E",
        x"120E", x"804A", x"604A", x"804B", x"004A", x"604B", x"8036", x"004B",
        x"3036", x"120E", x"104B", x"4026", x"120E", x"120E", x"3026", x"8037",
        x"0028", x"E0DC", x"0037", x"C0DE", x"0058", x"3037", x"8026", x"0026",
        x"3085", x"D0E4", x"0085", x"8026", x"0046", x"6043", x"8036", x"3074",
        x"E100", x"0036", x"120E", x"120E", x"8036", x"6036", x"106F", x"8036",
        x"1036", x"1036", x"8036", x"0049", x"3071", x"6036", x"306C", x"E100",
        x"106C", x"4063", x"0206", x"8036", x"3026", x"E100", x"0036", x"8026",
        x"0028", x"E103", x"308A", x"8036", x"0088", x"3036", x"8037", x"6078",
        x"804C", x"0058", x"804D", x"020B", x"E121", x"0088", x"804D", x"0036",
        x"3073", x"E118", x"0036", x"120E", x"120E", x"120E", x"120E", x"804D",
        x"0037", x"3077", x"E121", x"0037", x"6084", x"120E", x"120E", x"120E",
        x"804D", x"0067", x"804E", x"8310", x"0058", x"804F", x"021D", x"304C",
        x"8050", x"E12C", x"0058", x"3050", x"3070", x"E13C", x"1070", x"4064",
        x"0206", x"8051", x"0062", x"8052", x"003B", x"8039", x"C1D3", x"0053",
        x"604D", x"804F", x"004E", x"8310", x"020D", x"6026", x"1076", x"8054",
        x"004F", x"6072", x"1054", x"8054", x"308A", x"8290", x"0054", x"5002",
        x"8036", x"0049", x"1049", x"3036", x"8055", x"3088", x"D154", x"1088",
        x"5002", x"8055", x"0089", x"C155", x"0058", x"8056", x"0055", x"306B",
        x"E15B", x"006B", x"8055", x"0055", x"307F", x"E165", x"0055", x"1055",
        x"8055", x"0056", x"1073", x"8056", x"C15B", x"120E", x"120E", x"8051",
        x"0058", x"8052", x"003C", x"8039", x"C1D3", x"0053", x"105C", x"5006",
        x"8036", x"004E", x"8310", x"0047", x"1056", x"3036", x"8288", x"0054",
        x"1082", x"E17B", x"0058", x"8036", x"3083", x"D180", x"0083", x"8036",
        x"0036", x"607D", x"1036", x"804A", x"604A", x"804B", x"004A", x"604B",
        x"8036", x"004B", x"3036", x"120E", x"104B", x"4082", x"1077", x"8057",
        x"0081", x"6050", x"8036", x"0065", x"3036", x"8036", x"004F", x"6036",
        x"106A", x"8036", x"0057", x"6036", x"5002", x"8036", x"004E", x"3066",
        x"D1A6", x"8036", x"1036", x"1036", x"1068", x"C1B1", x"105F", x"D1B0",
        x"0066", x"304E", x"8037", x"0036", x"4037", x"0206", x"5006", x"8036",
        x"0036", x"8284", x"004E", x"3059", x"E122", x"0002", x"5018", x"1059",
        x"8027", x"0004", x"500E", x"8030", x"0004", x"307F", x"D1C2", x"0087",
        x"3004", x"C1C3", x"0004", x"8036", x"3074", x"D1C8", x"0074", x"8036",
        x"0036", x"4069", x"8036", x"0068", x"3036", x"802F", x"0005", x"106B",
        x"5014", x"8031", x"8302", x"0051", x"4062", x"1052", x"8310", x"0206",
        x"5002", x"E1DB", x"308A", x"623D", x"122D", x"8053", x"0039", x"8250",
        x"0039", x"803A", x"0041", x"8039", x"0038", x"E1E7", x"308A", x"8036",
        x"307F", x"D1ED", x"0088", x"3036", x"8036", x"0036", x"120E", x"120E",
        x"8051", x"0064", x"8052", x"C1D3", x"0038", x"E1F9", x"0058", x"3053",
        x"8053", x"003A", x"8250", x"0000", x"0000", x"0000", x"0000", x"0000"
        -- ]]]
    );
    signal r_pd : t_r16 := (
        -- [[[ PD
        x"2D00", x"0E00", x"3800", x"65A0", x"0000", x"7FE0", x"0000", x"0E00",
        x"006D", x"0036", x"001E", x"0026", x"00A4", x"0066", x"0000", x"0000",
        x"26E0", x"26D7", x"26DC", x"26D5", x"26C0", x"26D8", x"26C7", x"0000",
        x"1E5B", x"1E5B", x"19AD", x"165B", x"165B", x"165B", x"165B", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"A7F8", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0010",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0137", x"016D", x"004F", x"0062", x"0072",
        x"007A", x"01F4", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0001", x"0002", x"0003", x"0004", x"0005", x"0007", x"0008",
        x"0011", x"0010", x"0020", x"002F", x"0040", x"005A", x"0074", x"007F",
        x"0080", x"0680", x"0100", x"0200", x"0250", x"02CD", x"02DA", x"039A",
        x"0400", x"055C", x"070A", x"0800", x"1000", x"104C", x"119A", x"1333",
        x"1400", x"15AF", x"199A", x"1CCD", x"2666", x"2AAA", x"2CD2", x"4000",
        x"49CA", x"4A7F", x"599A", x"5FF0", x"6A9A", x"6D5C", x"7F41", x"7FE0",
        x"7FFF", x"F800", x"8000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"
        -- ]]]
    );
    signal r_tb : t_m16 := (
        -- [[[ TB
        x"7FAD", x"7F94", x"7F72", x"7F45", x"7F1B", x"7EE5", x"7EAA", x"7E60",
        x"7E1B", x"7DB8", x"7D5B", x"7CEA", x"7C71", x"7BE0", x"7B46", x"7AA3",
        x"79E4", x"791A", x"7848", x"7755", x"7640", x"7520", x"73F4", x"72BF",
        x"714A", x"6FE6", x"6E5C", x"6CC9", x"6B11", x"6952", x"676E", x"6585",
        x"6379", x"616A", x"5F3C", x"5D0E", x"5AC4", x"587E", x"5620", x"53C9",
        x"5141", x"4EE2", x"4C58", x"49DE", x"4740", x"44B7", x"422A", x"3F9E",
        x"3D13", x"3A8E", x"3811", x"358B", x"3313", x"3099", x"2E33", x"2BD3",
        x"298B", x"273F", x"2504", x"22DB", x"20C6", x"1EBD", x"1CC4", x"1ADD",
        x"190B", x"1748", x"159F", x"1408", x"1283", x"1114", x"0FB9", x"0E73",
        x"0D43", x"0C23", x"0B19", x"0A1F", x"0939", x"0865", x"079F", x"06EA",
        x"0643", x"05AB", x"051F", x"04A0", x"042C", x"03C2", x"0362", x"030C",
        x"02BD", x"0276", x"0236", x"01FC", x"01C8", x"0199", x"016F", x"0148",
        x"0126", x"0108", x"00EC", x"00D3", x"00BD", x"00A9", x"0098", x"0088",
        x"0079", x"006C", x"0061", x"0057", x"004E", x"0045", x"003E", x"0037",
        x"0032", x"002C", x"0028", x"0023", x"0020", x"001C", x"0019", x"0017",
        x"0014", x"0012", x"0010", x"000E", x"000D", x"000C", x"000A", x"0009",
        x"0016", x"0018", x"001A", x"001D", x"0020", x"0022", x"0026", x"0029",
        x"002C", x"0030", x"0034", x"0038", x"003C", x"0040", x"0044", x"0049",
        x"004E", x"0053", x"0058", x"005E", x"0064", x"006A", x"0070", x"0076",
        x"007C", x"0083", x"008A", x"0091", x"0098", x"00A0", x"00A8", x"00B0",
        x"00B8", x"00C1", x"00CA", x"00D3", x"00DC", x"00E6", x"00F0", x"00FA",
        x"0105", x"0110", x"011B", x"0126", x"0133", x"0140", x"014C", x"015A",
        x"0168", x"0176", x"0186", x"0196", x"01A6", x"01B8", x"01CA", x"01DC",
        x"01F0", x"0205", x"021B", x"0232", x"024A", x"0264", x"027E", x"029B",
        x"02B9", x"02D9", x"02FA", x"031E", x"0344", x"036C", x"0396", x"03C4",
        x"03F3", x"0426", x"045C", x"0495", x"04D2", x"0512", x"0556", x"059E",
        x"05EC", x"063D", x"0694", x"06F0", x"0750", x"07B8", x"0826", x"089A",
        x"0914", x"0996", x"0A20", x"0AB3", x"0B4E", x"0BF2", x"0CA0", x"0D58",
        x"0E1A", x"0EE8", x"0FC2", x"10AA", x"119E", x"12A1", x"13B2", x"14D4",
        x"1607", x"174C", x"18A2", x"1A0E", x"1B8E", x"1D24", x"1ED2", x"209A",
        x"227A", x"2478", x"2692", x"28CC", x"2B27", x"2DA4", x"3046", x"3310",
        x"3602", x"3920", x"3C6D", x"3FEA", x"439A", x"4782", x"4BA2", x"5000",
        x"0000", x"02D7", x"0599", x"0846", x"0AE0", x"0D68", x"0FDE", x"1244",
        x"149A", x"16E2", x"191C", x"1B48", x"1D67", x"1F7B", x"2182", x"237E",
        x"2570", x"2757", x"2935", x"2B09", x"2CD4", x"2E96", x"3050", x"3202",
        x"33AC", x"354E", x"36E9", x"387D", x"3A0A", x"3B91", x"3D12", x"3E8C",
        x"7D00", x"7C32", x"79D0", x"75F1", x"70BB", x"6A5E", x"6313", x"5B19",
        x"52B0", x"4A18", x"418A", x"393B", x"3155", x"29FA", x"2343", x"1D3E",
        x"17F0", x"1358", x"0F6E", x"0C27", x"0972", x"0740", x"057E", x"041B",
        x"0308", x"0236", x"0197", x"0121", x"00CB", x"008C", x"0060", x"0041",
        x"0000", x"0648", x"0C8C", x"12C8", x"18F9", x"1F1A", x"2528", x"2B1F",
        x"30FC", x"36BA", x"3C57", x"41CE", x"471D", x"4C40", x"5134", x"55F6",
        x"5A82", x"5ED7", x"62F2", x"66D0", x"6A6E", x"6DCA", x"70E3", x"73B6",
        x"7642", x"7885", x"7A7D", x"7C2A", x"7D8A", x"7E9D", x"7F62", x"7FD9",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"02D7", x"02C2", x"02AD", x"029A", x"0288", x"0276", x"0266", x"0256",
        x"0248", x"023A", x"022C", x"021F", x"0214", x"0207", x"01FC", x"01F2",
        x"01E7", x"01DE", x"01D4", x"01CB", x"01C2", x"01BA", x"01B2", x"01AA",
        x"01A2", x"019B", x"0194", x"018D", x"0187", x"0181", x"017A", x"0174",
        x"FF32", x"FD9E", x"FC21", x"FACA", x"F9A3", x"F8B5", x"F806", x"F797",
        x"F768", x"F772", x"F7B1", x"F81A", x"F8A5", x"F949", x"F9FB", x"FAB2",
        x"FB68", x"FC16", x"FCB9", x"FD4B", x"FDCE", x"FE3E", x"FE9D", x"FEED",
        x"FF2E", x"FF61", x"FF8A", x"FFAA", x"FFC1", x"FFD4", x"FFE1", x"FFBF",
        x"0648", x"0644", x"063C", x"0631", x"0621", x"060E", x"05F7", x"05DD",
        x"05BE", x"059D", x"0577", x"054F", x"0523", x"04F4", x"04C2", x"048C",
        x"0455", x"041B", x"03DE", x"039E", x"035C", x"0319", x"02D3", x"028C",
        x"0243", x"01F8", x"01AD", x"0160", x"0113", x"00C5", x"0077", x"0026",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"
        -- ]]]
    );
    -- the two lines: place between the rings, angle
    signal r_u0, r_u1, r_p0, r_p1 : t_m16 := (others => (others => '0'));
    -- the camera and the syncs, on their way
    signal r_cm0, r_cm1 : t_r16 := (others => (others => '0'));

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_tw  : signal is true;
    attribute no_rw_check of r_tl  : signal is true;
    attribute no_rw_check of r_tt  : signal is true;
    attribute no_rw_check of r_pd  : signal is true;
    attribute no_rw_check of r_u0  : signal is true;
    attribute no_rw_check of r_u1  : signal is true;
    attribute no_rw_check of r_p0  : signal is true;
    attribute no_rw_check of r_p1  : signal is true;
    attribute no_rw_check of r_cm0 : signal is true;
    attribute no_rw_check of r_cm1 : signal is true;
    signal q_rr, q_ln, q_gd, q_ha, q_tw, q_tl, q_u0, q_u1, q_p0, q_p1, q_cm0, q_cm1 : std_logic_vector(15 downto 0) := (others => '0');
    signal q_le, q_hy, q_hc, q_mt, q_tt : std_logic_vector(7 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Timing, generated avid, input
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_cls  : std_logic_vector(2 downto 0) := "000";
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
    signal s_sd   : std_logic := '0';                                -- 720 pixels across: every second ring is enough
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);  -- width - 1
    signal s_nst  : unsigned(5 downto 0) := to_unsigned(8, 6);       -- steps down the picture a line, eighths of a line of 1080
    signal s_mtop : unsigned(8 downto 0) := to_unsigned(479, 9);     -- entries in half a line - 1
    signal s_ntop : unsigned(17 downto 0) := to_unsigned(229920, 18); -- m (m + 1) there
    signal s_ras  : unsigned(1 downto 0) := "00";                    -- size of a pixel: 1080, 720, SD

    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_go   : std_logic;
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    signal s1_y   : std_logic_vector(9 downto 0) := (others => '0');
    signal s1_u, s1_v : std_logic_vector(7 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn : std_logic := '0';
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := "10111";          -- S11 .. S7
    signal p_av   : std_logic_vector(C_E + 3 downto 4) := (others => '0');
    signal p_od   : std_logic_vector(C_E downto 8) := (others => '0');   -- an odd pixel is at that stage
    signal p_hs, p_vs : std_logic_vector(C_E + 3 downto 26) := (others => '1');

    ---------------------------------------------------------------------------
    -- What the processor hands over (the first values: the Init settings)
    ---------------------------------------------------------------------------
    signal h_den0 : unsigned(15 downto 0) := to_unsigned(7670, 16);     -- den, E, G on the first line and an eighth of a line's change
    signal h_dden : unsigned(15 downto 0) := to_unsigned(16380, 16);
    signal h_e0   : signed(15 downto 0)   := to_signed(16682, 16);
    signal h_de   : unsigned(15 downto 0) := to_unsigned(9395, 16);
    signal h_g0   : signed(15 downto 0)   := to_signed(22402, 16);
    signal h_dg   : unsigned(15 downto 0) := to_unsigned(31115, 16);
    signal h_asc  : std_logic := '0';                              -- a peak: the rings are visited from the middle out
    signal h_k3   : unsigned(3 downto 0)  := to_unsigned(4, 4);          -- tiles round: x 14
    signal h_orb  : unsigned(13 downto 0) := to_unsigned(19, 14);        -- the camera's way round
    signal h_fhu  : unsigned(7 downto 0)  := to_unsigned(1, 8);        -- the far colour
    signal h_slt  : unsigned(7 downto 0)  := to_unsigned(0, 8);        -- the faulty tubes' time
    signal h_flw  : unsigned(14 downto 0) := to_unsigned(44, 15);       -- the rings' flow
    signal h_spr  : unsigned(7 downto 0)  := to_unsigned(128, 8);         -- how far the hues spread, 128 = the whole circle
    signal h_h0   : unsigned(7 downto 0)  := to_unsigned(0, 8);          -- ... from where
    signal h_cam  : unsigned(5 downto 0)  := to_unsigned(32, 6);         -- Camera, 0 .. 32
    signal h_lk   : unsigned(4 downto 0)  := (others => '0');             -- 8 log2(h_k3)
    signal h_c1, h_c2 : signed(7 downto 0) := (others => '0');
    signal h_nt   : unsigned(6 downto 0)  := (others => '0');             -- tiles round - 1
    signal s_bank : std_logic := '0';                                  -- the ring tables' bank in use

    ---------------------------------------------------------------------------
    -- The line engine
    ---------------------------------------------------------------------------
    signal s_kick : std_logic;                                         -- a line begins
    signal e_rb   : std_logic := '0';                                    -- the line buffer the picture reads
    signal a_cnt  : unsigned(5 downto 0) := (others => '0');
    signal e_arm, e_st : std_logic := '0';
    signal e_l0   : std_logic_vector(1 downto 0) := "00";                 -- "01": the picture is on line 0 (the other buffer is a stale one)
    signal a_den  : unsigned(28 downto 0) := (others => '0');
    signal a_e, a_g : signed(29 downto 0) := (others => '0');
    signal a_d3   : unsigned(17 downto 0) := (others => '0');
    signal a_e3   : signed(17 downto 0) := (others => '0');
    signal e_ph   : unsigned(2 downto 0) := "000";
    signal e_adv  : std_logic;
    signal e_j    : unsigned(6 downto 0) := (others => '0');
    signal x_la   : std_logic;
    signal e_vl, e_fi, e_la : std_logic_vector(4 downto 0) := (others => '0');  -- a ring is in this step; the line's first, last
    -- products
    signal a_rr   : unsigned(7 downto 0);
    signal m_dr, m_dw : unsigned(15 downto 0) := (others => '0');
    signal m_li, c_li : unsigned(14 downto 0) := (others => '0');
    signal m_ar   : unsigned(17 downto 0) := (others => '0');
    signal m_av   : signed(18 downto 0) := (others => '0');
    signal m_lr, m_lv : unsigned(3 downto 0) := (others => '0');
    signal c_r    : unsigned(16 downto 0) := (others => '0');
    signal c_v    : signed(17 downto 0) := (others => '0');
    signal c_p, c_q : signed(18 downto 0) := (others => '0');
    -- the logarithm
    signal n0_v, n1_v : unsigned(19 downto 0) := (others => '0');
    signal n1_s   : std_logic_vector(1 downto 0) := "00";
    signal n2_v   : unsigned(12 downto 0) := (others => '0');
    signal n2_s   : std_logic_vector(3 downto 0) := "0000";
    signal n3_e   : unsigned(4 downto 0) := (others => '0');
    signal n3_x   : unsigned(10 downto 0) := (others => '0');
    signal n_t    : std_logic_vector(7 downto 1) := (others => '0');
    signal a_le   : unsigned(8 downto 0);
    signal q_ler  : unsigned(7 downto 0) := (others => '0');
    signal n4_l, n5_l : unsigned(16 downto 0) := (others => '0');
    signal x_l    : unsigned(16 downto 0);
    signal d_pn, d_po, d_mn, d_mo : unsigned(16 downto 0) := (others => '0');  -- log2 of (R + V), (R - V) x scale: this ring, the one before
    -- x^2
    signal d_s0   : unsigned(17 downto 0) := (others => '0');
    signal d_sh   : signed(7 downto 0) := (others => '0');
    signal d_mg   : unsigned(11 downto 0) := (others => '0');
    signal d_c, d_mag : unsigned(18 downto 0) := (others => '0');
    signal d_sx, d_vn, d_vo : std_logic := '0';
    signal e_slo, e_shi : signed(19 downto 0) := (others => '0');
    signal e_ds   : signed(20 downto 0) := (others => '0');
    signal e_eds, w_ed : unsigned(4 downto 0) := (others => '0');
    signal e_mis, w_mi : unsigned(6 downto 0) := (others => '0');
    -- the angle's logarithm between two rings
    signal x_bk   : std_logic;
    signal k_x, k_0, k_1, k_2 : unsigned(16 downto 0) := (others => '0');
    signal k_d0   : signed(17 downto 0) := (others => '0');
    signal k_dc, k_d2 : signed(10 downto 0) := (others => '0');
    signal k_b0, k_b1, k_b2, w_bk : std_logic := '0';

    ---------------------------------------------------------------------------
    -- The writer
    ---------------------------------------------------------------------------
    signal w_busy, w_full, w_last, w_sv : std_logic := '0';
    signal w_sg   : std_logic_vector(14 downto 0) := (others => '0');    -- clocks since a part between two rings began
    signal w_slo, w_shi : signed(19 downto 0) := (others => '0');
    signal w_m    : unsigned(8 downto 0) := (others => '0');
    signal w_n    : unsigned(17 downto 0) := (others => '0');             -- m (m + 1): the pixel's distance from the middle, squared
    signal x_ok   : std_logic;
    signal w_ev   : std_logic_vector(16 downto 1) := (others => '0');
    signal w_j    : unsigned(6 downto 0) := (others => '0');
    signal w_rec  : unsigned(7 downto 0) := (others => '0');
    signal w_pu, w_pp : unsigned(8 downto 0) := (others => '0');           -- where the next place / angle goes
    signal w1_n   : unsigned(17 downto 0) := (others => '0');
    signal w2_num : unsigned(19 downto 0) := (others => '0');
    signal w2_lo, w2_hi, w3_lo, w3_hi, w4_hi, w5_hi : std_logic := '0';
    signal w3_c   : unsigned(11 downto 0) := (others => '0');
    signal w4_nn  : unsigned(8 downto 0) := (others => '0');
    signal w5_a, w5_b : unsigned(12 downto 0) := (others => '0');
    signal w6_t, w7_t : unsigned(7 downto 0) := (others => '0');
    signal w7_a, w7_b : signed(14 downto 0) := (others => '0');
    signal w8_p   : signed(10 downto 0) := (others => '0');
    signal w9_k   : unsigned(16 downto 0) := (others => '0');
    signal w9_ln  : unsigned(15 downto 0) := (others => '0');
    signal w10_l  : signed(17 downto 0) := (others => '0');
    signal w11_ix : unsigned(7 downto 0) := (others => '0');
    signal w11_fr, w12_fr, w13_fr : unsigned(5 downto 0) := (others => '0');
    signal w11_sg, w12_sg, w13_sg, w14_sg, w15_sg, w16_sg : std_logic := '0';
    signal w11_fn, w12_fn, w13_fn, w14_fn, w15_fn : std_logic := '0';
    signal w13_g  : unsigned(15 downto 0) := (others => '0');
    signal w14_p  : unsigned(10 downto 0) := (others => '0');
    signal w14_v  : unsigned(10 downto 0) := (others => '0');
    signal w15_t  : unsigned(12 downto 0) := (others => '0');
    signal w16_t  : unsigned(12 downto 0) := (others => '0');
    signal w_du, w_dp : std_logic_vector(15 downto 0);
    signal w_wu0, w_wu1, w_wp0, w_wp1 : std_logic;

    ---------------------------------------------------------------------------
    -- The pixel path
    ---------------------------------------------------------------------------
    signal a_m    : unsigned(8 downto 0) := (others => '0');
    signal a_dn, a_tg, a_hu, a_hp : std_logic := '0';
    signal e2_u, e1_u, e0_u, v2_u : unsigned(14 downto 0) := (others => '0');
    signal e2_p, e1_p, e0_p, v2_p : unsigned(13 downto 0) := (others => '0');
    signal e1_vu  : signed(15 downto 0) := (others => '0');
    signal e1_vp  : signed(13 downto 0) := (others => '0');
    signal t9_du, t9_vu : signed(15 downto 0) := (others => '0');
    signal t9_dp, t9_vp : signed(13 downto 0) := (others => '0');
    signal t9_u   : unsigned(14 downto 0) := (others => '0');
    signal t9_p   : unsigned(13 downto 0) := (others => '0');
    signal t9_z   : std_logic := '0';
    signal t10_u  : unsigned(14 downto 0) := (others => '0');
    signal t10_p  : unsigned(13 downto 0) := (others => '0');
    signal t10_gu, t10_gp : unsigned(8 downto 0) := (others => '0');
    signal t10_hu, t10_hp : unsigned(9 downto 0) := (others => '0');
    signal t11_gu, t11_gp : unsigned(10 downto 0) := (others => '0');
    signal t11_su : unsigned(14 downto 0) := (others => '0');
    signal t11_th : unsigned(13 downto 0) := (others => '0');
    signal t11_jr : unsigned(6 downto 0) := (others => '0');
    signal t12_su : unsigned(18 downto 0) := (others => '0');
    signal t12_th : unsigned(17 downto 0) := (others => '0');
    signal t12_ga, t12_gb : unsigned(8 downto 0) := (others => '0');
    signal t13_iu : unsigned(6 downto 0) := (others => '0');
    signal t13_fu : unsigned(7 downto 0) := (others => '0');
    signal t13_ct : unsigned(14 downto 0) := (others => '0');
    signal t13_lu, t13_lp : unsigned(6 downto 0) := (others => '0');
    type t_i7 is array (natural range <>) of unsigned(6 downto 0);
    signal p_iu, p_it : t_i7(14 to 17) := (others => (others => '0'));
    signal p_su, p_st, p_on : std_logic_vector(17 downto 14) := (others => '0');  -- past the middle of the tile; a lit tile
    signal t14_fu, t14_ft : unsigned(6 downto 0) := (others => '0');
    signal t14_g1, t14_g2, t15_g1, t15_g2, t16_d1, t16_d2, t17_dm : signed(7 downto 0) := (others => '0');
    signal t15_lu, t15_lt : unsigned(6 downto 0) := (others => '0');
    signal t15_fm : unsigned(4 downto 0) := (others => '0');
    type t_c5 is array (natural range <>) of unsigned(4 downto 0);
    signal p_co   : t_c5(16 to 32) := (others => (others => '0'));
    signal t17_un, t17_ix, t17_iz : std_logic := '0';
    signal t18_q  : unsigned(5 downto 0) := (others => '0');
    signal t18_ms : unsigned(2 downto 0) := (others => '0');
    signal t18_iu, t18_it, t19_it, t20_it : unsigned(6 downto 0) := (others => '0');
    signal t19_ha, t20_hb, t21_hx : unsigned(7 downto 0) := (others => '0');
    signal t20_m  : unsigned(6 downto 0) := (others => '0');
    signal p_lt   : t_i7(13 to 20) := (others => (others => '0'));
    signal p_fa   : std_logic_vector(29 downto 13) := (others => '0');     -- beyond the last ring that has tiles
    signal t21_ml : unsigned(13 downto 0) := (others => '0');
    signal p_fl   : t_i7(22 to 33) := (others => (others => '0'));         -- light, 64 = 1
    signal t23_h  : std_logic_vector(15 downto 0) := (others => '0');
    signal t24_hl, t24_hh : unsigned(11 downto 0) := (others => '0');
    signal t24_h3, t25_x, t25_hu, t26_hu : unsigned(7 downto 0) := (others => '0');
    signal t24_b5, t25_b5, t26_bd : std_logic := '0';
    signal t28_y  : unsigned(7 downto 0) := (others => '0');
    signal t28_c  : signed(7 downto 0) := (others => '0');
    signal t26_cy, t27_c0, t28_cy : unsigned(9 downto 0) := (others => '0');
    signal t26_cu, t26_cv, t27_cc, t28_cc : signed(7 downto 0) := (others => '0');
    signal t29_ya, t29_yb, t30_ya, t31_ya, t32_y : unsigned(9 downto 0) := (others => '0');
    signal t29_ca, t29_cb, t30_ca, t31_ca, t32_c, t33_c : signed(7 downto 0) := (others => '0');
    signal t30_dy : signed(10 downto 0) := (others => '0');
    signal t30_dc : signed(8 downto 0) := (others => '0');
    signal t31_py : signed(15 downto 0) := (others => '0');
    signal t31_pc : signed(13 downto 0) := (others => '0');
    signal t33_y  : unsigned(10 downto 0) := (others => '0');
    signal t34_yl : unsigned(14 downto 0) := (others => '0');
    signal t34_yh : unsigned(13 downto 0) := (others => '0');
    signal t34_cl : signed(11 downto 0) := (others => '0');
    signal t34_ch : signed(10 downto 0) := (others => '0');
    signal t35_y  : unsigned(17 downto 0) := (others => '0');
    signal t35_c  : signed(14 downto 0) := (others => '0');
    signal t36_y, t37_y, t38_y : unsigned(9 downto 0) := (others => '0');
    signal t36_c, t37_c : signed(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- The processor
    ---------------------------------------------------------------------------
    signal c_on   : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(8 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad   : unsigned(7 downto 0);
    signal c_xr   : std_logic_vector(6 downto 0) := (others => '0');
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal c_ng   : std_logic;
    signal c_wd   : unsigned(1 downto 0) := "00";                    -- field starts it has run through
    signal s_pmq, s_pgq, s_tbq : std_logic_vector(15 downto 0) := (others => '0');
    signal w_x, w_rg, w_flip, w_fin, w_go, w_pc, w_tw, w_tl, w_tt : std_logic;
    signal w_va, a_ta, a_tt, a_tb8 : unsigned(7 downto 0);
    signal a_tb : unsigned(8 downto 0);
    signal w_da : std_logic_vector(15 downto 0);

    ---------------------------------------------------------------------------
    -- Output
    ---------------------------------------------------------------------------
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- colour, Cb and Cr
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_ou0, s_ou1, s_ou2, s_ouf : signed(9 downto 0) := (others => '0');
    signal s_ov0, s_ov1, s_ov2, s_ovf : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;

begin
    ---------------------------------------------------------------------------
    -- Timing class (free running) and what follows from it
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0         => s_cls <= "100";                            -- 480i
                when 4         => s_cls <= "011";                            -- 480p
                when 8         => s_cls <= "110";                            -- 576i
                when 12        => s_cls <= "101";                            -- 576p
                when 5 | 6 | 14 => s_cls <= "010";                           -- 720p
                when 1 | 2 | 10 => s_cls <= "001";                           -- 1080i
                when others    => s_cls <= "000";                            -- 1080p
            end case;
            case to_integer(unsigned(s_tid)) is
                when 11 | 3 | 9 | 7 | 13 | 15 => s_slow <= '1';                -- 24 .. 30 fields a second
                when others                   => s_slow <= '0';
            end case;
            case s_cls is
                when "000"  => s_nst <= to_unsigned(8, 6);
                when "001"  => s_nst <= to_unsigned(16, 6);
                when "010"  => s_nst <= to_unsigned(12, 6);
                when "011"  => s_nst <= to_unsigned(18, 6);
                when "100"  => s_nst <= to_unsigned(36, 6);
                when "101"  => s_nst <= to_unsigned(15, 6);
                when others => s_nst <= to_unsigned(30, 6);
            end case;
            if s_cls(2 downto 1) = "00" then
                s_wm1  <= to_unsigned(1919, 11);
                s_mtop <= to_unsigned(479, 9);
                s_ntop <= to_unsigned(229920, 18);
                s_sd   <= '0';
                s_ras  <= "00";
            elsif s_cls = "010" then
                s_wm1  <= to_unsigned(1279, 11);
                s_mtop <= to_unsigned(319, 9);
                s_ntop <= to_unsigned(102080, 18);
                s_sd   <= '0';
                s_ras  <= "01";
            else
                s_wm1  <= to_unsigned(719, 11);
                s_mtop <= to_unsigned(179, 9);
                s_ntop <= to_unsigned(32220, 18);
                s_sd   <= '1';
                s_ras  <= "10";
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
    -- Input latch (inside the program U is Cb and V is Cr; the hardware has them the other way round), field start
    ---------------------------------------------------------------------------
    p_in : process(clk)
    begin
        if rising_edge(clk) then
            s1_y  <= data_in.y;
            s1_u  <= (not data_in.v(9)) & data_in.v(8 downto 2);
            s1_v  <= (not data_in.u(9)) & data_in.u(8 downto 2);
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s_wp  <= s_wp + 1;
            p_av  <= p_av(C_E + 2 downto 4) & g_avid;
            p_od(C_E downto 9) <= p_od(C_E - 1 downto 8);
            p_od(8) <= p_av(8) and not p_od(8);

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
        end if;
    end process;
    s_kick <= g_avid and not p_av(4);

    ---------------------------------------------------------------------------
    -- Tables
    ---------------------------------------------------------------------------
    a_rr <= ('1' & w_mi) when e_ph = 2 else ('0' & e_j);
    a_le <= ('1' & d_s0(10 downto 3)) when e_ph = 3 else ('0' & n3_x(10 downto 3));
    a_ta <= s_bank & e_j;
    a_tt <= s_bank & t11_jr;
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            q_rr <= r_rr(to_integer(a_rr));
            q_le <= r_le(to_integer(a_le));
            q_ln <= r_ln(to_integer(w_pu));
            q_gd <= r_gd(to_integer(w11_ix));
            q_ha <= r_ha(to_integer(t21_hx));
            q_hy <= r_hy(to_integer(t26_hu));
            q_hc <= r_hc(to_integer(p_od(26) & t26_hu));
            q_mt <= r_mt(to_integer(t18_ms & t18_q));
            s_tbq <= r_tb(to_integer(a_tb));
        end if;
    end process;
    w_va <= (not s_bank) & unsigned(c_xr);
    w_da <= std_logic_vector(c_a(15 downto 0));
    p_rtw : process(clk)
    begin
        if rising_edge(clk) then
            if w_tw = '1' then
                r_tw(to_integer(w_va)) <= w_da;
            end if;
            q_tw <= r_tw(to_integer(a_ta));
        end if;
    end process;
    p_rtl : process(clk)
    begin
        if rising_edge(clk) then
            if w_tl = '1' then
                r_tl(to_integer(w_va)) <= w_da;
            end if;
            q_tl <= r_tl(to_integer(a_ta));
        end if;
    end process;
    p_rtt : process(clk)
    begin
        if rising_edge(clk) then
            if w_tt = '1' then
                r_tt(to_integer(w_va)) <= w_da(7 downto 0);
            end if;
            q_tt <= r_tt(to_integer(a_tt));
        end if;
    end process;

    -- the two lines. The picture reads both at its place: the line it is on, and for the size of a pixel up and down the
    -- other one, which holds the line before or already the one after.
    w_du  <= '0' & std_logic_vector(w_j(6 downto 1)) & std_logic_vector(w7_t) & '0' when s_sd = '1' else
             '0' & std_logic_vector(w_j) & std_logic_vector(w7_t);
    w_dp  <= "000" & std_logic_vector(w16_t xor (12 downto 0 => w16_sg xor w_bk));
    w_wu0 <= w_ev(7) and e_rb;
    w_wu1 <= w_ev(7) and not e_rb;
    w_wp0 <= w_ev(16) and e_rb;
    w_wp1 <= w_ev(16) and not e_rb;
    p_ru0 : process(clk)
    begin
        if rising_edge(clk) then
            if w_wu0 = '1' then
                r_u0(to_integer(w_pu)) <= w_du;
            end if;
            q_u0 <= r_u0(to_integer(a_m));
        end if;
    end process;
    p_ru1 : process(clk)
    begin
        if rising_edge(clk) then
            if w_wu1 = '1' then
                r_u1(to_integer(w_pu)) <= w_du;
            end if;
            q_u1 <= r_u1(to_integer(a_m));
        end if;
    end process;
    p_rp0 : process(clk)
    begin
        if rising_edge(clk) then
            if w_wp0 = '1' then
                r_p0(to_integer(w_pp)) <= w_dp;
            end if;
            q_p0 <= r_p0(to_integer(a_m));
        end if;
    end process;
    p_rp1 : process(clk)
    begin
        if rising_edge(clk) then
            if w_wp1 = '1' then
                r_p1(to_integer(w_pp)) <= w_dp;
            end if;
            q_p1 <= r_p1(to_integer(a_m));
        end if;
    end process;

    -- a number written from stage W and read d places back is in a flip-flop again at stage W + 2 + d: data_in + 1 (t0) -> t26
    p_rcm0 : process(clk)
    begin
        if rising_edge(clk) then
            r_cm0(to_integer(s_wp)) <= "0000" & s1_vs & s1_hs & s1_y;
            q_cm0 <= r_cm0(to_integer(s_wp - 24));
        end if;
    end process;
    p_rcm1 : process(clk)
    begin
        if rising_edge(clk) then
            r_cm1(to_integer(s_wp)) <= s1_u & s1_v;
            q_cm1 <= r_cm1(to_integer(s_wp - 24));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Down the picture: den, E and G of the line that is worked out next (line 0 when the processor says so, line n + 1 when
    -- line n begins), a small step a clock; then the engine starts
    ---------------------------------------------------------------------------
    p_acc : process(clk)
        variable v_e3 : unsigned(16 downto 0);
    begin
        if rising_edge(clk) then
            e_st <= '0';
            if w_go = '1' then
                a_den <= h_den0 & (12 downto 0 => '0');
                a_e   <= h_e0 & (13 downto 0 => '0');
                a_g   <= h_g0 & (13 downto 0 => '0');
                a_cnt <= (others => '0');
                e_rb  <= '1';
                e_l0  <= "10";
                e_arm <= '1';
            elsif s_kick = '1' then
                a_cnt <= s_nst;
                e_rb  <= not e_rb;
                e_l0  <= '0' & e_l0(1);
                e_arm <= '1';
            elsif a_cnt /= 0 then
                a_den <= a_den + h_dden;
                a_e   <= a_e - signed(resize(h_de, 30));
                a_g   <= a_g - signed(resize(h_dg, 30));
                a_cnt <= a_cnt - 1;
            else
                e_arm <= '0';
                e_st  <= e_arm;
            end if;
            a_d3 <= resize(a_den(28 downto 13), 18) + resize(a_den(28 downto 13) & '0', 18);
            -- (3 x a signed number without adding its sign to itself: such an adder can stall the router)
            v_e3 := resize(unsigned(a_e(29 downto 14)), 17) + resize(unsigned(a_e(28 downto 14)) & '0', 17);
            a_e3 <= a_e(29) & signed(v_e3);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The line engine: five steps of 8 clocks, a ring in each
    --   0 its radius, height and scale are read    1 the two products    2 R + V and R - V, their logarithms
    --   3 x^2                                      4 the difference to the ring before; then the writer has it
    -- Clock 7 waits until the writer is through with the part before.
    ---------------------------------------------------------------------------
    e_adv <= '1' when e_ph = 7 and w_busy = '0' else '0';
    x_la  <= '1' when (h_asc = '1' and e_j(6 downto 1) = "111111" and (e_j(0) = '1' or s_sd = '1')) or (h_asc = '0' and e_j = 0) else '0';
    x_l   <= n5_l + q_ler;
    x_bk  <= d_vn when h_asc = '1' else d_vo;

    p_eng : process(clk)
        variable v_ph : natural range 0 to 7;
        variable v_ar : unsigned(17 downto 0);
        variable v_ad : unsigned(17 downto 0);
        variable v_av : signed(18 downto 0);
        variable v_ae : signed(18 downto 0);
        variable v_r  : unsigned(20 downto 0);
        variable v_n  : signed(18 downto 0);
        variable v_s  : std_logic;
        variable v_w  : unsigned(19 downto 0);
        variable v_c  : unsigned(18 downto 0);
        variable v_sg : signed(19 downto 0);
        variable v_old : std_logic;
        variable v_st  : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            v_ph := to_integer(e_ph);
            v_st := "00000" & s_sd & not s_sd;                                    -- every ring, or every second one
            if e_st = '1' then
                e_ph <= "000";
                e_vl <= "00001";
                e_fi <= "00001";
                e_la <= "00000";
                if h_asc = '1' then
                    e_j <= (others => '0');
                else
                    e_j <= "111111" & not s_sd;
                end if;
            elsif e_ph /= 7 then
                e_ph <= e_ph + 1;
            elsif e_adv = '1' then
                e_ph <= "000";
                e_vl <= e_vl(3 downto 0) & (e_vl(0) and not x_la);
                e_fi <= e_fi(3 downto 0) & '0';
                e_la <= e_la(3 downto 1) & (e_vl(0) and x_la) & '0';
                if h_asc = '1' then
                    e_j <= e_j + v_st;
                else
                    e_j <= e_j - v_st;
                end if;
            end if;

            -- 0 -> 1
            if e_adv = '1' then
                m_li <= unsigned(q_tl(14 downto 0));
                c_li <= m_li;
            end if;
            -- 1: two bits of the radius and of the height a clock, times den and E
            if e_ph /= 7 or e_adv = '1' then
                case m_dr(1 downto 0) is
                    when "00"   => v_ad := (others => '0');
                    when "01"   => v_ad := resize(a_den(28 downto 13), 18);
                    when "10"   => v_ad := resize(a_den(28 downto 13) & '0', 18);
                    when others => v_ad := a_d3;
                end case;
                case m_dw(1 downto 0) is
                    when "00"   => v_ae := (others => '0');
                    when "01"   => v_ae := resize(a_e(29 downto 14), 19);
                    when "10"   => v_ae := resize(a_e(29 downto 14) & '0', 19);
                    when others => v_ae := resize(a_e3, 19);
                end case;
                if v_ph = 0 then
                    v_ar := (others => '0');
                    v_av := (others => '0');
                else
                    v_ar := shift_right(m_ar, 2);
                    v_av := shift_right(m_av, 2);
                end if;
                m_ar <= v_ar + v_ad;
                m_av <= v_av + v_ae;
                m_lr <= m_ar(1 downto 0) & m_lr(3 downto 2);
                m_lv <= unsigned(m_av(1 downto 0)) & m_lv(3 downto 2);
                if e_adv = '1' then
                    m_dr <= unsigned(q_rr);
                    m_dw <= unsigned(q_tw);
                else
                    m_dr <= "00" & m_dr(15 downto 2);
                    m_dw <= "00" & m_dw(15 downto 2);
                end if;
            end if;
            -- 2: clock 0 the products, less G; clock 1 sum and difference
            if v_ph = 0 then
                v_r := m_ar & m_lr(3 downto 1);
                if v_r(20 downto 17) /= 0 then
                    c_r <= (others => '1');
                else
                    c_r <= v_r(16 downto 0);
                end if;
                c_v  <= m_av(16 downto 0) & m_lv(3) - a_g(29 downto 12);
                d_vn <= c_v(17);                                                      -- (the ring before this one: step 3)
                d_vo <= d_vn;
            end if;
            if v_ph = 1 then
                c_p  <= signed(resize(c_r, 19)) + resize(c_v, 19);
                c_q  <= signed(resize(c_r, 19)) - resize(c_v, 19);
                d_sx <= c_p(18) xor c_q(18);
            end if;
            -- the size of a number (clock 2 R + V, 3 R - V, 4 the way between two rings in x^2), never 0 ...
            if v_ph = 4 then
                if e_ds(20) = '1' then
                    n0_v <= (others => '0');
                else
                    n0_v <= unsigned(e_ds(19 downto 0));
                end if;
            else
                if v_ph = 3 then
                    v_n := c_q;
                else
                    v_n := c_p;
                end if;
                v_s  := v_n(18);
                n0_v <= "00" & unsigned(v_n(17 downto 0) xor (17 downto 0 => v_s));
            end if;
            n0_v(0) <= '1';
            -- ... shifted up until its first bit is on top
            if n0_v(19 downto 12) /= 0 then
                n1_v <= n0_v;
                n1_s <= "00";
            elsif n0_v(11 downto 4) /= 0 then
                n1_v <= n0_v(11 downto 0) & x"00";
                n1_s <= "01";
            else
                n1_v <= n0_v(3 downto 0) & x"0000";
                n1_s <= "10";
            end if;
            v_w := n1_v;
            n2_s(3 downto 2) <= n1_s;
            n2_s(1 downto 0) <= "00";
            if v_w(19 downto 16) = 0 then
                v_w := v_w(15 downto 0) & "0000";
                n2_s(1) <= '1';
            end if;
            if v_w(19 downto 18) = 0 then
                v_w := v_w(17 downto 0) & "00";
                n2_s(0) <= '1';
            end if;
            n2_v <= v_w(19 downto 7);
            n3_e <= to_unsigned(19, 5) - (unsigned(n2_s) & not n2_v(12));
            if n2_v(12) = '1' then
                n3_x <= n2_v(11 downto 1);
            else
                n3_x <= n2_v(10 downto 0);
            end if;
            n4_l  <= resize(c_li, 17) + resize(n3_e & n3_x, 17);
            n5_l  <= n4_l;
            q_ler <= unsigned(q_le);
            n_t   <= n_t(6 downto 1) & '0';
            if v_ph = 2 then
                n_t(1) <= '1';
            end if;
            if n_t(6) = '1' then
                d_po  <= d_pn;
                d_pn  <= x_l;
                e_eds <= n3_e;                                                     -- (of the ring two steps on)
                e_mis <= n3_x(10 downto 4);
            end if;
            if n_t(7) = '1' then
                d_mo <= d_mn;
                d_mn <= x_l;
            end if;

            -- 3: x^2 = 2 ^ (sum of the two) x 2^-20
            if v_ph = 2 then
                d_s0 <= resize(d_pn, 18) + resize(d_mn, 18);
            end if;
            if v_ph = 3 then
                d_sh <= to_signed(38, 8) - signed('0' & d_s0(17 downto 11));
            end if;
            if v_ph = 5 then
                d_mg <= ('1' & d_s0(10 downto 0)) - resize(q_ler, 12);
            end if;
            if v_ph = 6 then
                v_c := d_mg & "0000000";
                case to_integer(unsigned(d_sh(4 downto 2))) is
                    when 0      => d_c <= v_c;
                    when 1      => d_c <= shift_right(v_c, 4);
                    when 2      => d_c <= shift_right(v_c, 8);
                    when 3      => d_c <= shift_right(v_c, 12);
                    when others => d_c <= shift_right(v_c, 16);
                end case;
            end if;
            if v_ph = 0 then
                if d_sh(7) = '1' then
                    d_mag <= (others => '1');
                elsif d_sh > 18 then
                    d_mag <= (others => '0');
                else
                    case to_integer(unsigned(d_sh(1 downto 0))) is
                        when 0      => d_mag <= d_c;
                        when 1      => d_mag <= shift_right(d_c, 1);
                        when 2      => d_mag <= shift_right(d_c, 2);
                        when others => d_mag <= shift_right(d_c, 3);
                    end case;
                end if;
            end if;
            -- 4
            if v_ph = 1 then
                v_sg := signed(d_sx & std_logic_vector(d_mag xor (18 downto 0 => d_sx)));
                if h_asc = '1' then
                    e_slo <= e_shi;
                    e_shi <= v_sg;
                else
                    e_shi <= e_slo;
                    e_slo <= v_sg;
                end if;
                w_ed <= e_eds;
                w_mi <= e_mis;
            end if;
            if v_ph = 2 then
                e_ds <= resize(e_shi, 21) - resize(e_slo, 21);
            end if;
            if v_ph = 3 then
                w_rec <= unsigned(q_rr(7 downto 0));
            end if;

            -- the angle's logarithm at the part's two ends, inner (clock 5) and outer (6); it follows R + V in front of the axis
            -- and R - V behind it
            v_old := h_asc;
            if v_ph = 6 then
                v_old := not h_asc;
            end if;
            if x_bk = '0' then
                if v_old = '1' then k_x <= d_po; else k_x <= d_pn; end if;
            else
                if v_old = '1' then k_x <= d_mo; else k_x <= d_mn; end if;
            end if;
            if v_ph = 6 then
                k_0  <= k_x;
                k_1  <= k_0;
                k_2  <= k_1;
                k_b0 <= x_bk;
                k_b1 <= k_b0;
                k_b2 <= k_b1;
                if w_sv = '1' then
                    if h_asc = '1' then
                        w_j <= w_j + v_st;
                    else
                        w_j <= w_j - v_st;
                    end if;
                end if;
            end if;
            if v_ph = 5 then
                if k_d0 > 1023 then
                    k_dc <= to_signed(1023, 11);
                elsif k_d0 < -1023 then
                    k_dc <= to_signed(-1023, 11);
                else
                    k_dc <= k_d0(10 downto 0);
                end if;
                k_d2 <= k_dc;
            end if;
            if v_ph = 7 and n_t(5) = '1' then
                k_d0 <= signed(resize(k_x, 18)) - signed(resize(k_0, 18));
            end if;
            if e_st = '1' then
                w_j <= "111111" & not s_sd;                                        -- one before the first, up or down
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The writer: the entries between the two rings, one a clock
    ---------------------------------------------------------------------------
    p_ok : process(w_n, w_slo, w_shi, h_asc, w_busy, w_full, w_last)
        variable v_ge : std_logic;
        variable v_s  : signed(19 downto 0);
    begin
        if h_asc = '1' then
            v_s := w_shi;
        else
            v_s := w_slo;
        end if;
        v_ge := '0';
        if signed(resize(w_n, 20)) >= v_s then
            v_ge := '1';
        end if;
        x_ok <= w_busy and not w_full and (w_last or (v_ge xor h_asc));
    end process;

    p_wr : process(clk)
        variable v_nn  : unsigned(18 downto 0);
        variable v_d   : signed(20 downto 0);
        variable v_t   : unsigned(16 downto 0);
        variable v_p   : signed(18 downto 0);
        variable v_al  : unsigned(16 downto 0);
        variable v_g   : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            w_sg <= w_sg(13 downto 0) & '0';
            if e_st = '1' then
                w_busy <= '0';
                w_full <= '0';
                w_sv   <= '0';
                if h_asc = '1' then
                    w_m  <= (others => '0');
                    w_n  <= (others => '0');
                    w_pu <= (others => '0');
                    w_pp <= (others => '0');
                else
                    w_m  <= s_mtop;
                    w_n  <= s_ntop;
                    w_pu <= s_mtop;
                    w_pp <= s_mtop;
                end if;
            else
                if e_adv = '1' then
                    w_sv   <= e_vl(4) and not e_fi(4);
                    w_busy <= e_vl(4) and not e_fi(4);
                    w_sg(0) <= e_vl(4) and not e_fi(4);
                    w_last <= e_la(4);
                    w_slo  <= e_slo;
                    w_shi  <= e_shi;
                elsif x_ok = '0' then
                    w_busy <= '0';
                end if;
                if x_ok = '1' then
                    -- m (m + 1) of the next one: + 2 (m + 1), or - 2 m
                    v_nn := (w_n & '1') + (unsigned(std_logic_vector'(17 downto 10 => not h_asc)) & (w_m xor (8 downto 0 => not h_asc)) & "11");
                    w_n  <= v_nn(18 downto 1);
                    if h_asc = '1' then
                        w_m <= w_m + 1;
                        if w_m = s_mtop then
                            w_full <= '1';
                        end if;
                    else
                        w_m <= w_m - 1;
                        if w_m = 0 then
                            w_full <= '1';
                        end if;
                    end if;
                end if;
                if w_ev(7) = '1' then
                    if h_asc = '1' then w_pu <= w_pu + 1; else w_pu <= w_pu - 1; end if;
                end if;
                if w_ev(16) = '1' then
                    if h_asc = '1' then w_pp <= w_pp + 1; else w_pp <= w_pp - 1; end if;
                end if;
            end if;
            w_ev <= w_ev(15 downto 1) & x_ok;

            -- how far between the two rings: (n - lo) / (hi - lo), 256 a part
            w1_n   <= w_n;
            v_d    := signed(resize(w1_n, 21)) - resize(w_slo, 21);
            w2_num <= unsigned(v_d(19 downto 0));
            w2_lo  <= v_d(20);
            w2_hi  <= '0';
            if signed(resize(w1_n, 20)) >= w_shi then
                w2_hi <= '1';
            end if;
            case to_integer(w_ed(4 downto 2)) is
                when 0      => w3_c <= w2_num(3 downto 0) & x"00";
                when 1      => w3_c <= w2_num(7 downto 0) & x"0";
                when 2      => w3_c <= w2_num(11 downto 0);
                when 3      => w3_c <= w2_num(15 downto 4);
                when others => w3_c <= w2_num(19 downto 8);
            end case;
            w3_lo <= w2_lo;
            w3_hi <= w2_hi;
            case to_integer(w_ed(1 downto 0)) is
                when 0      => w4_nn <= w3_c(8 downto 0);
                when 1      => w4_nn <= w3_c(9 downto 1);
                when 2      => w4_nn <= w3_c(10 downto 2);
                when others => w4_nn <= w3_c(11 downto 3);
            end case;
            if w3_lo = '1' then
                w4_nn <= (others => '0');
            end if;
            w4_hi <= w3_hi;
            w5_a  <= f_mulu(w4_nn, w_rec(3 downto 0));
            w5_b  <= f_mulu(w4_nn, w_rec(7 downto 4));
            w5_hi <= w4_hi;
            v_t   := resize(w5_a, 17) + (w5_b & "0000");
            if w5_hi = '1' or v_t(16) = '1' then
                w6_t <= (others => '1');
            else
                w6_t <= v_t(15 downto 8);
            end if;
            w7_t <= w6_t;                                                          -- the place is written

            -- the angle: tan of half of it = (2 m + 1) / 2 ^ k
            w7_a  <= f_mul(k_d2, w6_t(3 downto 0));
            w7_b  <= f_mul(k_d2, w6_t(7 downto 4));
            v_p   := resize(w7_a, 19) + (w7_b & "0000");
            w8_p  <= v_p(18 downto 8);
            w9_k  <= unsigned(signed(k_2) + resize(w8_p, 17));
            w9_ln <= unsigned(q_ln);
            w10_l <= signed(resize(w9_ln, 18)) - signed(resize(w9_k, 18));
            v_al  := unsigned(w10_l(16 downto 0)) xor (16 downto 0 => w10_l(17));
            w11_sg <= not w10_l(17);
            w11_fn <= '1';
            if v_al(16 downto 15) /= 0 or v_al(14 downto 13) = "11" then           -- 12 octaves or more
                w11_ix <= (others => '1');
                w11_fr <= (others => '1');
            elsif v_al(14 downto 13) /= 0 then
                w11_ix <= '1' & v_al(14) & v_al(12 downto 7);
                w11_fr <= v_al(6 downto 1);
            else
                w11_ix <= '0' & v_al(12 downto 6);
                w11_fr <= v_al(5 downto 0);
                w11_fn <= '0';
            end if;
            w12_sg <= w11_sg; w13_sg <= w12_sg; w14_sg <= w13_sg; w15_sg <= w14_sg; w16_sg <= w15_sg;
            w12_fn <= w11_fn; w13_fn <= w12_fn; w14_fn <= w13_fn; w15_fn <= w14_fn;
            w12_fr <= w11_fr; w13_fr <= w12_fr;
            w13_g <= unsigned(q_gd);
            w14_p <= f_mulu(w13_fr, w13_g(4 downto 0));
            w14_v <= w13_g(15 downto 5);
            w15_t <= resize(w14_v & '0', 13) - resize(w14_p(10 downto 5), 13);
            v_g   := w15_t + 2;
            if w15_fn = '1' then
                w16_t <= "00" & v_g(12 downto 2);
            else
                w16_t <= w15_t;
            end if;
            if w_sg(14) = '1' then
                w_bk <= k_b2;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The pixel path
    ---------------------------------------------------------------------------
    p_hk : process(clk)                                                     -- what follows from the number of tiles
    begin
        if rising_edge(clk) then
            case to_integer(h_k3) is
                when 1      => h_lk <= to_unsigned(0, 5);
                when 2      => h_lk <= to_unsigned(8, 5);
                when 3      => h_lk <= to_unsigned(12, 5);
                when 4      => h_lk <= to_unsigned(16, 5);
                when 5      => h_lk <= to_unsigned(18, 5);
                when 6      => h_lk <= to_unsigned(20, 5);
                when 7      => h_lk <= to_unsigned(22, 5);
                when others => h_lk <= to_unsigned(24, 5);
            end case;
            h_c1 <= to_signed(48, 8) - signed(resize(h_lk, 8));
            h_c2 <= to_signed(42, 8) - signed(resize(h_lk, 8));
            h_nt <= resize(h_k3 & "0000", 7) - resize(h_k3 & '0', 7) - 1;     -- 14 k - 1
        end if;
    end process;

    p_px : process(clk)
        variable v_nu  : unsigned(14 downto 0);
        variable v_np  : unsigned(13 downto 0);
        variable v_big : std_logic;
        variable v_t21 : unsigned(20 downto 0);
        variable v_q   : signed(7 downto 0);
        variable v_ai  : unsigned(6 downto 0);
        variable v_b8  : unsigned(7 downto 0);
        variable v_hh  : unsigned(7 downto 0);
        variable v_h16 : unsigned(15 downto 0);
        variable v_r8  : unsigned(7 downto 0);
        variable v_c12 : unsigned(11 downto 0);
        variable v_y11 : unsigned(10 downto 0);
        variable v_c9  : signed(8 downto 0);
        variable v_y12 : signed(11 downto 0);
        variable v_c10 : signed(9 downto 0);
        variable v_ya  : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            ---------------------------------------------------------------- the entries: half a line down to the middle, then up again
            a_tg <= not a_tg;
            a_hu <= '0';
            a_hp <= '0';
            if w_ev(7) = '1' and w_pu = a_m then a_hu <= '1'; end if;             -- the other line's entry is being written just now
            if w_ev(16) = '1' and w_pp = a_m then a_hp <= '1'; end if;
            if s_kick = '1' then
                a_m  <= s_mtop;
                a_dn <= '1';
                a_tg <= '0';
            elsif a_tg = '1' then
                if a_dn = '0' then
                    a_m <= a_m + 1;
                elsif a_m = 0 then
                    a_dn <= '0';
                else
                    a_m <= a_m - 1;
                end if;
            end if;
            if a_tg = '1' then
                if e_rb = '0' then
                    e2_u <= unsigned(q_u0(14 downto 0));
                    e2_p <= a_dn & (unsigned(q_p0(12 downto 0)) xor (12 downto 0 => a_dn));
                else
                    e2_u <= unsigned(q_u1(14 downto 0));
                    e2_p <= a_dn & (unsigned(q_p1(12 downto 0)) xor (12 downto 0 => a_dn));
                end if;
                if a_hu = '0' then
                    if e_rb = '1' then
                        v2_u <= unsigned(q_u0(14 downto 0));
                    else
                        v2_u <= unsigned(q_u1(14 downto 0));
                    end if;
                end if;
                if a_hp = '0' then
                    if e_rb = '1' then
                        v2_p <= a_dn & (unsigned(q_p0(12 downto 0)) xor (12 downto 0 => a_dn));
                    else
                        v2_p <= a_dn & (unsigned(q_p1(12 downto 0)) xor (12 downto 0 => a_dn));
                    end if;
                end if;
                e1_u  <= e2_u; e0_u <= e1_u;
                e1_p  <= e2_p; e0_p <= e1_p;
                e1_vu <= signed(resize(e2_u, 16)) - signed(resize(v2_u, 16));
                e1_vp <= signed(e2_p) - signed(v2_p);
            end if;

            ---------------------------------------------------------------- t8 .. t10: an even pixel lies a quarter of the way to the
            -- entry on its left, an odd one to the entry on its right (not across the edge of a hill)
            if p_od(8) = '1' then
                v_nu := e2_u; v_np := e2_p; t9_z <= not p_av(7);
            else
                v_nu := e0_u; v_np := e0_p; t9_z <= not p_av(9);
            end if;
            t9_du <= signed(resize(v_nu, 16)) - signed(resize(e1_u, 16));
            t9_dp <= signed(v_np) - signed(e1_p);
            t9_u  <= e1_u;  t9_p  <= e1_p;
            t9_vu <= e1_vu; t9_vp <= e1_vp;
            v_big := '0';
            if t9_du(15 downto 9) /= "0000000" and t9_du(15 downto 9) /= "1111111" then
                v_big := '1';
            end if;
            if v_big = '1' or t9_z = '1' then
                t10_u <= t9_u;
                t10_p <= t9_p;
            else
                t10_u <= unsigned(signed(t9_u) + resize(t9_du(9 downto 2), 15));
                t10_p <= unsigned(signed(t9_p) + resize(t9_dp(13 downto 2), 14));
            end if;
            v_y11  := '0' & f_sz(t9_du);
            t10_gu <= v_y11(9 downto 1);
            v_y11  := '0' & f_sz(t9_dp);
            t10_gp <= v_y11(9 downto 1);
            if t9_z = '1' then
                t10_gu <= (others => '0');
                t10_gp <= (others => '0');
            end if;
            t10_hu <= f_sz(t9_vu);
            t10_hp <= f_sz(t9_vp);
            if e_l0(0) = '1' then
                t10_hu <= (others => '0');
                t10_hp <= (others => '0');
            end if;

            ---------------------------------------------------------------- t11 .. t13: the size of a pixel in the pattern; the place
            -- in the pattern, in tiles; the ring's light
            v_c12  := (resize(t10_gu, 11) & '1') + (resize(t10_hu, 11) & '1');
            t11_gu <= v_c12(11 downto 1);
            v_c12  := (resize(t10_gp, 11) & '1') + (resize(t10_hp, 11) & '1');
            t11_gp <= v_c12(11 downto 1);
            t11_su <= t10_u + h_flw;
            t11_th <= h_orb - t10_p;
            t11_jr <= t10_u(14 downto 8);
            t12_su <= f_mulu(t11_su, h_k3);
            t12_th <= f_mulu(t11_th, h_k3);
            t12_ga <= f_la(t11_gu);
            t12_gb <= f_la(t11_gp);
            t13_iu <= t12_su(17 downto 11);
            t13_fu <= t12_su(10 downto 3);
            v_t21  := (t12_th & "000") - resize(t12_th, 21);
            t13_ct <= v_t21(19 downto 5);
            t13_lu <= f_lb(t12_ga);
            t13_lp <= f_lb(t12_gb);
            p_lt(13) <= unsigned(q_tt(6 downto 0));
            p_fa(13) <= q_tt(7);
            for i in 14 to 20 loop
                p_lt(i) <= p_lt(i - 1);
            end loop;
            p_fa(29 downto 14) <= p_fa(28 downto 13);

            ---------------------------------------------------------------- t14 .. t18: the distance to the tile's nearest edge as a
            -- number of pixels, in eighths of an octave; which edge that is; a dark tile takes the glow of the one beyond it
            p_iu(14) <= t13_iu;
            p_it(14) <= t13_ct(14 downto 8);
            p_su(14) <= t13_fu(7);
            p_st(14) <= t13_ct(7);
            p_on(14) <= t13_iu(0) xor t13_ct(8);
            for i in 15 to 17 loop
                p_iu(i) <= p_iu(i - 1);
                p_it(i) <= p_it(i - 1);
            end loop;
            p_su(17 downto 15) <= p_su(16 downto 14);
            p_st(17 downto 15) <= p_st(16 downto 14);
            p_on(17 downto 16) <= p_on(16 downto 15);
            p_on(15) <= p_on(14) or s_sw(3);
            t14_fu <= t13_fu(6 downto 0) xor (6 downto 0 => t13_fu(7));
            t14_ft <= t13_ct(6 downto 0) xor (6 downto 0 => t13_ct(7));
            t14_g1 <= h_c1 - signed(resize(t13_lu, 8));
            t14_g2 <= h_c2 - signed(resize(t13_lp, 8));
            t15_g1 <= t14_g1;
            t15_g2 <= t14_g2;
            t15_lu <= f_lb(f_la("0000" & t14_fu(6 downto 1) & '1'));
            t15_lt <= f_lb(f_la("0000" & t14_ft(6 downto 1) & '1'));
            if t14_fu < t14_ft then
                t15_fm <= t14_fu(6 downto 2);
            else
                t15_fm <= t14_ft(6 downto 2);
            end if;
            t16_d1 <= t15_g1 + signed(resize(t15_lu, 8));
            t16_d2 <= t15_g2 + signed(resize(t15_lt, 8));
            if p_on(15) = '1' and p_fa(15) = '0' then
                p_co(16) <= to_unsigned(C_CORE(to_integer(t15_fm)), 5);
            else
                p_co(16) <= (others => '0');
            end if;
            for i in 17 to 32 loop
                p_co(i) <= p_co(i - 1);
            end loop;
            if t16_d1 < t16_d2 then
                t17_un <= '1';
                t17_dm <= t16_d1;
            else
                t17_un <= '0';
                t17_dm <= t16_d2;
            end if;
            t17_ix <= '0';
            t17_iz <= '0';
            if p_it(16) = h_nt then t17_ix <= '1'; end if;
            if p_it(16) = 0 then t17_iz <= '1'; end if;
            if t17_dm(7) = '1' then
                t18_q <= (others => '0');
            elsif t17_dm(6) = '1' then
                t18_q <= (others => '1');
            else
                t18_q <= unsigned(t17_dm(5 downto 0));
            end if;
            if p_on(17) = '0' then
                t18_ms <= '0' & s_ras;
            else
                t18_ms <= s_sw(3) & (1 downto 0 => not s_sw(3));
            end if;
            v_ai := (others => '0');
            if p_on(17) = '0' and t17_un = '1' then
                v_ai := (6 downto 1 => not p_su(17)) & '1';
            end if;
            t18_iu <= p_iu(17) + v_ai;
            v_ai := (others => '0');
            if p_on(17) = '0' and t17_un = '0' then
                v_ai := (6 downto 1 => not p_st(17)) & '1';
            end if;
            if p_on(17) = '0' and t17_un = '0' and p_st(17) = '1' and t17_ix = '1' then
                t18_it <= (others => '0');
            elsif p_on(17) = '0' and t17_un = '0' and p_st(17) = '0' and t17_iz = '1' then
                t18_it <= h_nt;
            else
                t18_it <= p_it(17) + v_ai;
            end if;

            ---------------------------------------------------------------- t19 .. t22: how light; the tile's number, stirred
            t19_ha <= ('0' & t18_iu) + (t18_iu(4 downto 0) & "000");
            t19_it <= t18_it;
            t20_m  <= unsigned(q_mt(6 downto 0));
            v_b8   := t19_ha xor ("000" & t19_ha(7 downto 3));
            t20_hb <= v_b8 + (v_b8(5 downto 0) & "00");
            t20_it <= t19_it;
            if p_fa(20) = '1' then
                t21_ml <= '0' & p_lt(20) & "000000";
            else
                t21_ml <= f_mulu(t20_m, p_lt(20));
            end if;
            t21_hx <= t20_hb + t20_it;
            p_fl(22) <= t21_ml(12 downto 6);
            for i in 23 to 33 loop
                p_fl(i) <= p_fl(i - 1);
            end loop;

            ---------------------------------------------------------------- t23 .. t28: hue; the faulty tubes; the hue's colour, one
            -- colour difference a pixel: Cb on the even, Cr on the odd ones
            t23_h  <= q_ha;
            v_hh   := unsigned(t23_h(15 downto 8));
            v_r8   := unsigned(t23_h(7 downto 0));
            t24_hl <= f_mulu(v_hh, h_spr(3 downto 0));
            t24_hh <= f_mulu(v_hh, h_spr(7 downto 4));
            t24_h3 <= v_r8 + (v_r8(6 downto 0) & '0');
            t24_b5 <= '0';
            if v_r8(7 downto 5) = "101" then t24_b5 <= '1'; end if;
            v_h16  := resize(t24_hl, 16) + (t24_hh & "0000");
            t25_hu <= h_h0 + v_h16(14 downto 7);
            t25_x  <= h_slt + t24_h3;
            t25_b5 <= t24_b5;
            if p_fa(25) = '1' then
                t26_hu <= h_fhu;
            else
                t26_hu <= t25_hu;
            end if;
            t26_bd <= '0';
            if t25_x < 96 then
                t26_bd <= t25_b5 and C_FLK(to_integer(t25_x(5 downto 0))) and s_sw(2) and not p_fa(25);
            end if;
            if t26_bd = '1' then
                p_fl(27) <= "000" & p_fl(26)(6 downto 3);
                p_co(27) <= (others => '0');
            end if;
            t28_y  <= unsigned(q_hy);
            t28_c  <= signed(q_hc);

            ---------------------------------------------------------------- t26 .. t28: the camera
            t26_cy   <= unsigned(q_cm0(9 downto 0));
            p_hs(26) <= q_cm0(10);
            p_vs(26) <= q_cm0(11);
            p_hs(C_E + 3 downto 27) <= p_hs(C_E + 2 downto 26);
            p_vs(C_E + 3 downto 27) <= p_vs(C_E + 2 downto 26);
            t26_cu   <= signed(q_cm1(15 downto 8));
            t26_cv   <= signed(q_cm1(7 downto 0));
            if t26_cy < 64 then
                t27_c0 <= (others => '0');
            elsif t26_cy > 940 then
                t27_c0 <= to_unsigned(876, 10);
            else
                t27_c0 <= t26_cy - 64;
            end if;
            if p_od(26) = '1' then
                t27_cc <= t26_cv;
            else
                t27_cc <= t26_cu;
            end if;
            t28_cy <= t27_c0 + t27_c0(9 downto 3);
            t28_cc <= t27_cc;

            ---------------------------------------------------------------- t29 .. t32: Osc: from white to the neon colour by K6;
            -- Video: from the neon colour to the camera's
            v_ya  := t28_y & "00";
            v_y11 := resize(t28_cy, 11) + resize(t28_y(7 downto 1), 11);
            v_c9  := resize(t28_cc, 9) + resize(t28_c(7 downto 2), 9);
            if s_sw(4) = '1' then
                t29_ya <= to_unsigned(820, 10);
                t29_ca <= (others => '0');
                t29_yb <= v_ya;
                t29_cb <= t28_c;
            else
                t29_ya <= v_ya;
                t29_ca <= t28_c;
                t29_yb <= v_y11(9 downto 0) or (9 downto 0 => v_y11(10));
                if v_c9(8) /= v_c9(7) then
                    t29_cb <= v_c9(8) & (6 downto 0 => not v_c9(8));
                else
                    t29_cb <= v_c9(7 downto 0);
                end if;
            end if;
            if p_fa(28) = '1' then
                t29_ya <= v_ya;
                t29_ca <= t28_c;
            end if;
            t30_dy <= signed(resize(t29_yb, 11)) - signed(resize(t29_ya, 11));
            t30_dc <= resize(t29_cb, 9) - resize(t29_ca, 9);
            if p_fa(29) = '1' then
                t30_dy <= (others => '0');
                t30_dc <= (others => '0');
            end if;
            t30_ya <= t29_ya;
            t30_ca <= t29_ca;
            if h_cam(5) = '1' then
                t31_py <= shift_left(resize(t30_dy, 16), 5);
                t31_pc <= shift_left(resize(t30_dc, 14), 5);
            else
                t31_py <= f_mul(t30_dy, h_cam(4 downto 0));
                t31_pc <= f_mul(t30_dc, h_cam(4 downto 0));
            end if;
            t31_ya <= t30_ya;
            t31_ca <= t30_ca;
            v_y12  := signed(resize(t31_ya, 12)) + resize(t31_py(15 downto 5), 12);
            t32_y  <= unsigned(v_y12(9 downto 0));
            v_c10  := resize(t31_ca, 10) + resize(t31_pc(13 downto 5), 10);
            t32_c  <= v_c10(7 downto 0);

            ---------------------------------------------------------------- t33 .. t36: the tile's white middle; all of it in the light
            t33_y  <= resize(t32_y, 11) + resize(p_co(32) & "000", 11);
            t33_c  <= t32_c;
            t34_yl <= f_mulu(t33_y, p_fl(33)(3 downto 0));
            t34_yh <= f_mulu(t33_y, p_fl(33)(6 downto 4));
            t34_cl <= f_mul(t33_c, p_fl(33)(3 downto 0));
            t34_ch <= f_mul(t33_c, p_fl(33)(6 downto 4));
            t35_y  <= resize(t34_yl, 18) + (t34_yh & "0000");
            t35_c  <= resize(t34_cl, 15) + (t34_ch & "0000");
            if t35_y(17 downto 16) /= 0 then
                t36_y <= (others => '1');
            else
                t36_y <= t35_y(15 downto 6);
            end if;
            if t35_c(14 downto 4) > 511 then
                t36_c <= to_signed(511, 10);
            elsif t35_c(14 downto 4) < -511 then
                t36_c <= to_signed(-511, 10);
            else
                t36_c <= t35_c(13 downto 4);
            end if;
            t37_y <= t36_y;
            t37_c <= t36_c;
            -- t38, t39: a pixel's own colour difference is kept for the next pixel too, and the light waits a stage, so each
            -- pixel has its own and its right-hand neighbour's (the line's last pixel: its left-hand neighbour's)
            t38_y <= t37_y;
            if p_av(37) = '1' then
                if p_od(37) = '1' then
                    s_ev <= t37_c;
                else
                    s_eu <= t37_c;
                end if;
            end if;
            s_ey <= t38_y;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The once-a-field processor (Perianth's, half the program, with its tables in a memory of their own and a jump to the
    -- address in the accumulator). It starts at a field's start if it has finished the last field's work; if it has not (a
    -- field shorter than its run) it goes on and starts at the next. Should it never finish, the third field start begins it anew.
    ---------------------------------------------------------------------------
    a_tb <= unsigned(s_pgq(5 downto 4)) & unsigned(c_xr);
    p_rpm : process(clk)
    begin
        if rising_edge(clk) then
            if c_we = '1' then
                r_pd(to_integer(c_ad)) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_pmq <= r_pd(to_integer(c_ad));
            s_pgq <= r_pm(to_integer(c_pc));
        end if;
    end process;

    c_ad <= unsigned(c_ir(7 downto 0) or ('0' & (c_xr and (6 downto 0 => c_ir(10)))));
    c_ng <= c_ir(13) and not c_ir(15) and not c_ir(14);                   -- sub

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
                when 11     => c_in <= s_sw(1) & "000000000000000";
                when 13     => c_in <= s_tbq;
                when others => c_in <= std_logic_vector(c_a(15 downto 0));
            end case;

            c_we <= '0';
            c_ow <= '0';
            c_ex <= '0';
            if s_fld = '1' and (c_on = '0' or c_wd = 2) then
                c_on  <= '1';
                c_ph  <= "00";
                c_pc  <= (others => '0');
                c_cnt <= (others => '0');
                c_mu  <= '0';
                c_ir  <= (others => '0');
                c_wd  <= "00";
            else
                if s_fld = '1' then
                    c_wd <= c_wd + 1;
                end if;
                if c_on = '1' then
                    case to_integer(c_ph) is
                        when 0 =>
                            if c_cnt = 0 then
                                c_ph <= "01";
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
                                c_pc <= unsigned(c_ir(8 downto 0));                   -- jmp, jn, jp
                            elsif w_pc = '1' then
                                c_pc <= unsigned(c_a(8 downto 0));
                            end if;
                    end case;
                end if;
                if w_fin = '1' then
                    c_on <= '0';
                end if;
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
    w_x    <= c_ow and c_ir(8) and c_ir(4);
    w_rg   <= c_ow and c_ir(8) and c_ir(3);
    w_flip <= c_ow and c_ir(8) and c_ir(2);
    w_fin  <= c_ow and c_ir(8) and c_ir(1);
    w_go   <= c_ow and c_ir(8) and c_ir(0);
    w_pc   <= c_ow and c_ir(6) and c_ir(4);
    w_tw   <= c_ow and c_ir(7) and c_ir(4);
    w_tl   <= c_ow and c_ir(7) and c_ir(3);
    w_tt   <= c_ow and c_ir(7) and c_ir(2);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x = '1' then c_xr <= std_logic_vector(c_a(6 downto 0)); end if;
            if w_flip = '1' then s_bank <= not s_bank; end if;
            if w_rg = '1' then
                case to_integer(unsigned(c_xr(4 downto 0))) is
                    when 0      => h_den0 <= unsigned(c_a(15 downto 0));
                    when 1      => h_dden <= unsigned(c_a(15 downto 0));
                    when 2      => h_e0   <= c_a(15 downto 0);
                    when 3      => h_de   <= unsigned(c_a(15 downto 0));
                    when 4      => h_g0   <= c_a(15 downto 0);
                    when 5      => h_dg   <= unsigned(c_a(15 downto 0));
                    when 6      => h_asc  <= not c_a(16);
                    when 7      => h_k3   <= unsigned(c_a(3 downto 0));
                    when 11     => h_orb  <= unsigned(c_a(15 downto 2));
                    when 12     => h_fhu  <= unsigned(c_a(15 downto 8));
                    when 13     => h_slt  <= unsigned(c_a(15 downto 8));
                    when 14     => h_flw  <= unsigned(c_a(15 downto 1));
                    when 15     => h_spr  <= unsigned(c_a(7 downto 0));
                    when 16     => h_h0   <= unsigned(c_a(7 downto 0));
                    when 17     => h_cam  <= unsigned(c_a(5 downto 0));
                    when others => null;
                end case;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: luma x 11/16 of the range (white 767), [1 2 1] / 4 on light and colour, black / neutral outside the line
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
            if p_av(C_E + 3) = '1' then
                s_out.y <= std_logic_vector(s_oyf + 64);
                s_out.u <= (not s_ovf(9)) & std_logic_vector(s_ovf(8 downto 0));
                s_out.v <= (not s_ouf(9)) & std_logic_vector(s_ouf(8 downto 0));
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= p_av(C_E + 3);
            s_out.field_n <= s1_fn;
            s_out.vsync_n <= p_vs(C_E + 3);
            s_out.hsync_n <= p_hs(C_E + 3);
        end if;
    end process;

    data_out <= s_out;

end architecture;
