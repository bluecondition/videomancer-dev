-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Crash
-- Author:              czartroniks
--
-- An old computer that has hung: the live picture sits in windows that leave trails of copies of themselves across a desk top of dots, with error
-- boxes, a copying bar and titles in bitmap letters; at the end of the slider everything goes to a blue screen.
--
-- Places are counted in window units from the middle of the picture (a unit of the 1080-line picture divided by the window size K2). Up to ten trails,
-- each a row of up to 25 copies of one window; the newest trail and in it the newest copy lie on top.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch (U / V swapped here: inside, U is Cb and V is Cr), source, field start s_fld, counters
--   p_osc     the built-in picture for S11 = Osc: three smooth travelling waves, clipped into soft coloured lights
--   p_rlv     two rings in block RAM carry picture, avid and syncs to the last stages (p_syn: from there on flip-flops)
--   p_lin     per line: rows of the dots and of the blue screen's letters
--   p_dot     the desk top: cells of 6 x 6 units, one bit each, decided on a cell's first line against a 4 x 4 pattern, kept in block RAM
--   p_scn     the scanner: during a line it walks every trail's copies for the line to come and notes which of them that line crosses;
--             the loader: after the line it hands that to the ten units. When the processor has finished (in the vertical blanking) the same
--             walk fills the table of the copies' tops and kinds
--   p_unt     ten units, one a trail: each keeps where on the line its next window edge is and which copy it is in. Stepping from copy to copy
--             is done for all of them by one shared set of four stages, three pixels ahead of the picture; then the trail on top
--   p_win     the pixel's place in its window, the window's parts
--   p_txt     letters: a sentence's sign, the sign's two rows, how much of the pixel they cover
--   p_cam     K6 on the live picture, in 17 steps
--   p_fin     colours from a table, letters over them, the live picture, Grey and Negative
--   p_cpu     a tiny processor for everything that happens once a field. Its program is in this file, in the lines that start
--             with "--|"; the table r_pm below them is made from those lines
--   p_out     [1 2 1] on Y, U and V, blanking gate, U / V swapped back. Light inside is 0 .. 703 above black, so white leaves at 767
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.
--   t5   s5_y, s_x; the dots are taken here. e_g = the place across of the pixel three behind this one (the units' steps take four clocks)
--   t7   t_*: the trail on top; g6 = this pixel's place across      t9  xo      t11  yi      t13  fl_*: the window's parts
--   t14  h_*: colour number, sentence
--   t17  the sentence's sign is asked for      t19  the sign's rows      t23  m_al: cover      t24  the colour      C_P = 24  l_y: the live light after K6
--   C_E = 28  s_ey, s_eu, s_ev        C_E + 4 = data_out

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture crash of program_top is

    constant C_P   : natural := 24;            -- the stage of l_y
    constant C_E   : natural := 28;            -- the picture's last stage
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

    function f_b(b : boolean) return std_logic is
    begin
        if b then
            return '1';
        end if;
        return '0';
    end function;

    -- x < c for a number c that is fixed, as plain logic (a carry chain would take a cell a bit)
    function f_lt(x : unsigned; c : natural) return std_logic is
        variable xx : unsigned(x'length - 1 downto 0);
        variable cu : unsigned(x'length - 1 downto 0);
        variable r  : std_logic;
    begin
        if c >= 2 ** x'length then
            return '1';
        end if;
        xx := x;
        cu := to_unsigned(c, x'length);
        r  := '0';
        for i in 0 to x'length - 1 loop
            if cu(i) = '1' then
                r := (not xx(i)) or r;
            else
                r := (not xx(i)) and r;
            end if;
        end loop;
        return r;
    end function;

    -- the same for a signed x
    function f_lts(x : signed; c : integer) return std_logic is
        variable xx : unsigned(x'length - 1 downto 0);
    begin
        xx := unsigned(x);
        xx(x'length - 1) := not xx(x'length - 1);
        return f_lt(xx, c + 2 ** (x'length - 1));
    end function;

    function f_bv(t : unsigned(3 downto 0)) return unsigned is
    begin
        case to_integer(t) is
            when 0   => return "0000";
            when 1   => return "0011";
            when 2   => return "0110";
            when 3   => return "1001";
            when 4   => return "0010";
            when 5   => return "1010";
            when 6   => return "1000";
            when 7   => return "0000";
            when 8   => return "0101";
            when 9   => return "1000";
            when 10  => return "1011";
            when 11  => return "1110";
            when 12  => return "0111";
            when 13  => return "1111";
            when 14  => return "1101";
            when others => return "0101";
        end case;
    end function;

    function f_tg(t : unsigned(5 downto 0)) return unsigned is
    begin
        case to_integer(t) is
            when 0   => return "01100";
            when 1   => return "01110";
            when 2   => return "10000";
            when 3   => return "10010";
            when 4   => return "10100";
            when 5   => return "10110";
            when 6   => return "11000";
            when 7   => return "11001";
            when 8   => return "11011";
            when 9   => return "11100";
            when 10  => return "11101";
            when 11  => return "11110";
            when 12  => return "11110";
            when 13  => return "11110";
            when 14  => return "11110";
            when 15  => return "11110";
            when 16  => return "11101";
            when 17  => return "11100";
            when 18  => return "11011";
            when 19  => return "11010";
            when 20  => return "11000";
            when 21  => return "10111";
            when 22  => return "10101";
            when 23  => return "10011";
            when 24  => return "10001";
            when 25  => return "01111";
            when 26  => return "01101";
            when 27  => return "01011";
            when 28  => return "01010";
            when 29  => return "01000";
            when 30  => return "00110";
            when 31  => return "00101";
            when 32  => return "00011";
            when 33  => return "00010";
            when 34  => return "00001";
            when 35  => return "00000";
            when 36  => return "00000";
            when 37  => return "00000";
            when 38  => return "00000";
            when 39  => return "00000";
            when 40  => return "00000";
            when 41  => return "00000";
            when 42  => return "00000";
            when 43  => return "00000";
            when 44  => return "00000";
            when 45  => return "00000";
            when 46  => return "00000";
            when 47  => return "00000";
            when 48  => return "00000";
            when 49  => return "00000";
            when 50  => return "00000";
            when 51  => return "00000";
            when 52  => return "00000";
            when 53  => return "00000";
            when 54  => return "00000";
            when 55  => return "00000";
            when 56  => return "00000";
            when 57  => return "00000";
            when 58  => return "00000";
            when 59  => return "00000";
            when 60  => return "00000";
            when 61  => return "00000";
            when 62  => return "00000";
            when others => return "00000";
        end case;
    end function;

    function f_fy(t : unsigned(4 downto 0)) return unsigned is
    begin
        case to_integer(t) is
            when 0   => return "000000";
            when 1   => return "000010";
            when 2   => return "000101";
            when 3   => return "001000";
            when 4   => return "001010";
            when 5   => return "001101";
            when 6   => return "010000";
            when 7   => return "010010";
            when 8   => return "010101";
            when 9   => return "011000";
            when 10  => return "011010";
            when 11  => return "011101";
            when 12  => return "100000";
            when 13  => return "100010";
            when 14  => return "100101";
            when 15  => return "101000";
            when 16  => return "101010";
            when 17  => return "101101";
            when 18  => return "110000";
            when 19  => return "110010";
            when 20  => return "110101";
            when 21  => return "111000";
            when 22  => return "111010";
            when 23  => return "111101";
            when 24  => return "111111";
            when 25  => return "111111";
            when 26  => return "111111";
            when 27  => return "111111";
            when 28  => return "111111";
            when 29  => return "111111";
            when 30  => return "111111";
            when others => return "111111";
        end case;
    end function;

    function f_hw(t : unsigned(4 downto 0)) return unsigned is
    begin
        case to_integer(t) is
            when 0   => return "11110";
            when 1   => return "11110";
            when 2   => return "11110";
            when 3   => return "11110";
            when 4   => return "11110";
            when 5   => return "11110";
            when 6   => return "11110";
            when 7   => return "11110";
            when 8   => return "11101";
            when 9   => return "11101";
            when 10  => return "11101";
            when 11  => return "11100";
            when 12  => return "11100";
            when 13  => return "11100";
            when 14  => return "11011";
            when 15  => return "11010";
            when 16  => return "11010";
            when 17  => return "11001";
            when 18  => return "11000";
            when 19  => return "11000";
            when 20  => return "10111";
            when 21  => return "10110";
            when 22  => return "10101";
            when 23  => return "10100";
            when 24  => return "10010";
            when 25  => return "10001";
            when 26  => return "01111";
            when 27  => return "01110";
            when 28  => return "01011";
            when 29  => return "01000";
            when 30  => return "00000";
            when others => return "00000";
        end case;
    end function;

    function f_ww(t : unsigned(2 downto 0)) return unsigned is
    begin
        case to_integer(t) is
            when 0   => return "1010000000";
            when 1   => return "1010010000";
            when 2   => return "1010100000";
            when 3   => return "1010110000";
            when 4   => return "1011000000";
            when 5   => return "1011010000";
            when 6   => return "1101100000";
            when others => return "1001110000";
        end case;
    end function;

    function f_wh(t : unsigned(2 downto 0)) return unsigned is
    begin
        case to_integer(t) is
            when 0   => return "0100000100";
            when 1   => return "0100001100";
            when 2   => return "0100010100";
            when 3   => return "0100011100";
            when 4   => return "0100100100";
            when 5   => return "0100101100";
            when 6   => return "1000110000";
            when others => return "0011111100";
        end case;
    end function;

    function f_g25(t : unsigned(3 downto 0)) return unsigned is
    begin
        case to_integer(t) is
            when 0   => return "00000000";
            when 1   => return "00011001";
            when 2   => return "00110010";
            when 3   => return "01001011";
            when 4   => return "01100100";
            when 5   => return "01111101";
            when 6   => return "10010110";
            when 7   => return "10101111";
            when 8   => return "11001000";
            when 9   => return "11100001";
            when 10  => return "11111010";
            when 11  => return "11111111";
            when 12  => return "11111111";
            when 13  => return "11111111";
            when 14  => return "11111111";
            when others => return "11111111";
        end case;
    end function;

    function f_g3(t : unsigned(3 downto 0)) return unsigned is
    begin
        case to_integer(t) is
            when 0   => return "00";
            when 1   => return "01";
            when 2   => return "10";
            when 3   => return "00";
            when 4   => return "01";
            when 5   => return "10";
            when 6   => return "00";
            when 7   => return "01";
            when 8   => return "10";
            when 9   => return "00";
            when 10  => return "01";
            when 11  => return "10";
            when 12  => return "00";
            when 13  => return "01";
            when 14  => return "10";
            when others => return "00";
        end case;
    end function;

    function f_g24(t : unsigned(3 downto 0)) return unsigned is
    begin
        case to_integer(t) is
            when 0   => return "000000";
            when 1   => return "011000";
            when 2   => return "110000";
            when 3   => return "001000";
            when 4   => return "100000";
            when 5   => return "111000";
            when 6   => return "010000";
            when 7   => return "101000";
            when 8   => return "000000";
            when 9   => return "011000";
            when 10  => return "110000";
            when 11  => return "001000";
            when 12  => return "100000";
            when 13  => return "111000";
            when 14  => return "010000";
            when others => return "101000";
        end case;
    end function;

    -- the two rows of a sign that is drawn by a rule: "01" a full stop, "10" a capital I (else nothing)
    function f_rule(k : std_logic_vector(1 downto 0); r : unsigned(4 downto 0)) return std_logic_vector is
    begin
        if k = "01" and (r = 10 or r = 11) then
            return x"18";
        end if;
        if k = "10" and (r = 2 or r = 11) then
            return x"3C";
        end if;
        if k = "10" and r > 2 and r < 11 then
            return x"18";
        end if;
        return x"00";
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r8a  is array (0 to 511)  of std_logic_vector(7 downto 0);
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_r16b is array (0 to 511)  of std_logic_vector(15 downto 0);
    type t_r16d is array (0 to 4095) of std_logic_vector(15 downto 0);
    constant C_PMA : natural := 9;                                                       -- the processor's memory: 2 ** C_PMA words
    type t_pm  is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    signal r_lv : t_r16 := (others => (others => '0'));                    -- the live picture: light, avid, syncs
    signal r_lc : t_r16 := (others => (others => '0'));                    -- its colour
    signal r_sc : t_r16 := (others => (others => '0'));                    -- the trails' numbers (written by the processor in the blanking) and the scanner's notes
    signal r_yt : t_r16 := (others => (others => '0'));                    -- the copies' tops and kinds, 25 a trail
    signal r_dt : t_r16d := (others => (others => '0'));                   -- the dots: 180 rows of 20 words

    -- the letters: sign x 16 + row -> that row and the next (bit 7 = the left column)
    signal r_fn : t_r16b := (
        x"0000", x"0000", x"0000", x"0000", x"003C", x"3C06", x"063E", x"3E66", x"6666", x"6666", x"663B", x"3B00", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0070", x"7030", x"3030", x"303C", x"3C36", x"3633", x"3333", x"3333", x"3333", x"333E", x"3E00", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"003E", x"3E63", x"6360", x"6060", x"6060", x"6063", x"633E", x"3E00", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"000E", x"0E06", x"0606", x"061E", x"1E36", x"3666", x"6666", x"6666", x"6666", x"663B", x"3B00", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"003E", x"3E63", x"637F", x"7F60", x"6060", x"6063", x"633E", x"3E00", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"001C", x"1C36", x"3632", x"3230", x"3078", x"7830", x"3030", x"3030", x"3030", x"3078", x"7800", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"003B", x"3B66", x"6666", x"6666", x"6666", x"6666", x"663E", x"3E06", x"0666", x"663C", x"3C00", x"0000",
        x"0000", x"0070", x"7030", x"3030", x"3036", x"363B", x"3B33", x"3333", x"3333", x"3333", x"3373", x"7300", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0018", x"1818", x"1800", x"0038", x"3818", x"1818", x"1818", x"1818", x"1818", x"183C", x"3C00", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0070", x"7030", x"3030", x"3033", x"3336", x"363C", x"3C3C", x"3C36", x"3633", x"3373", x"7300", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0038", x"3818", x"1818", x"1818", x"1818", x"1818", x"1818", x"1818", x"1818", x"183C", x"3C00", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0076", x"767F", x"7F6B", x"6B6B", x"6B6B", x"6B6B", x"6B63", x"6300", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"006E", x"6E33", x"3333", x"3333", x"3333", x"3333", x"3333", x"3300", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"003E", x"3E63", x"6363", x"6363", x"6363", x"6363", x"633E", x"3E00", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"006E", x"6E33", x"3333", x"3333", x"3333", x"3333", x"333E", x"3E30", x"3030", x"3078", x"7800", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"006E", x"6E3B", x"3B33", x"3330", x"3030", x"3030", x"3078", x"7800", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"003E", x"3E63", x"6330", x"301C", x"1C06", x"0663", x"633E", x"3E00", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0008", x"0818", x"1818", x"187E", x"7E18", x"1818", x"1818", x"1818", x"181B", x"1B0E", x"0E00", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0066", x"6666", x"6666", x"6666", x"6666", x"6666", x"663B", x"3B00", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0063", x"6363", x"6363", x"6363", x"6336", x"361C", x"1C08", x"0800", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0063", x"6363", x"636B", x"6B6B", x"6B6B", x"6B7F", x"7F36", x"3600", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0063", x"6336", x"361C", x"1C1C", x"1C1C", x"1C36", x"3663", x"6300", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0063", x"6363", x"6363", x"6363", x"6363", x"6363", x"633F", x"3F03", x"0306", x"067C", x"7C00", x"0000",
        x"0000", x"0008", x"081C", x"1C36", x"3663", x"6363", x"637F", x"7F63", x"6363", x"6363", x"6363", x"6300", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"001E", x"1E33", x"3361", x"6160", x"6060", x"6060", x"6060", x"6061", x"6133", x"331E", x"1E00", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0073", x"7333", x"3336", x"3636", x"363C", x"3C3C", x"3C36", x"3636", x"3633", x"3373", x"7300", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0078", x"7830", x"3030", x"3030", x"3030", x"3030", x"3030", x"3031", x"3133", x"337F", x"7F00", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"003E", x"3E63", x"6363", x"6363", x"6363", x"6363", x"6363", x"6363", x"6363", x"633E", x"3E00", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"007E", x"7E33", x"3333", x"3333", x"333E", x"3E30", x"3030", x"3030", x"3030", x"3078", x"7800", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"003E", x"3E63", x"6363", x"6330", x"301C", x"1C06", x"0603", x"0363", x"6363", x"633E", x"3E00", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"007E", x"7E7E", x"7E5A", x"5A18", x"1818", x"1818", x"1818", x"1818", x"1818", x"183C", x"3C00", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"003E", x"3E63", x"6363", x"6306", x"060C", x"0C0C", x"0C0C", x"0C00", x"000C", x"0C0C", x"0C00", x"0000", x"0000", x"0000", x"0000"
    );
    -- the sentences: 16 places of 32 signs (0 .. 31 a letter, 32 a space, 33 a full stop, 34 an I)
    signal r_st : t_r8a := (
        x"10", x"02", x"04", x"0C", x"04", x"21", x"04", x"15", x"04", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20",
        x"1E", x"0D", x"0D", x"20", x"0B", x"00", x"0C", x"16", x"20", x"05", x"00", x"02", x"04", x"10", x"20", x"00", x"0F", x"04", x"20", x"0D", x"0E", x"04", x"0C", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20",
        x"18", x"0D", x"0E", x"16", x"08", x"0C", x"06", x"20", x"16", x"0D", x"12", x"0F", x"20", x"11", x"07", x"0D", x"12", x"06", x"07", x"11", x"10", x"20", x"11", x"0D", x"20", x"03", x"0F", x"08", x"13", x"04", x"20", x"17",
        x"1D", x"0D", x"0B", x"04", x"11", x"07", x"08", x"0C", x"06", x"20", x"14", x"04", x"0C", x"11", x"20", x"14", x"0D", x"0C", x"03", x"04", x"0F", x"05", x"12", x"0A", x"0A", x"16", x"20", x"14", x"0F", x"0D", x"0C", x"06",
        x"1E", x"07", x"04", x"20", x"0E", x"08", x"02", x"11", x"12", x"0F", x"04", x"20", x"10", x"11", x"0D", x"0E", x"0E", x"04", x"03", x"20", x"00", x"0C", x"10", x"14", x"04", x"0F", x"08", x"0C", x"06", x"21", x"20", x"20",
        x"1A", x"0D", x"0D", x"09", x"20", x"00", x"14", x"00", x"16", x"20", x"00", x"0C", x"03", x"20", x"11", x"0F", x"16", x"20", x"00", x"06", x"00", x"08", x"0C", x"1F", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20",
        x"1B", x"19", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"18", x"00", x"0C", x"02", x"04", x"0A", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20",
        x"1B", x"19", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"22", x"06", x"0C", x"0D", x"0F", x"04", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20",
        x"18", x"00", x"0C", x"02", x"04", x"0A", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20",
        x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20",
        x"17", x"20", x"05", x"00", x"11", x"00", x"0A", x"20", x"0E", x"08", x"02", x"11", x"12", x"0F", x"04", x"20", x"07", x"00", x"10", x"20", x"01", x"04", x"04", x"0C", x"20", x"05", x"0D", x"12", x"0C", x"03", x"20", x"00",
        x"0C", x"03", x"20", x"11", x"07", x"08", x"10", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20",
        x"02", x"0D", x"0B", x"0E", x"12", x"11", x"04", x"0F", x"20", x"14", x"08", x"0A", x"0A", x"20", x"0C", x"0D", x"14", x"20", x"10", x"11", x"00", x"0F", x"04", x"20", x"00", x"11", x"20", x"16", x"0D", x"12", x"21", x"20",
        x"1C", x"0F", x"04", x"10", x"10", x"20", x"00", x"0C", x"16", x"20", x"09", x"04", x"16", x"20", x"11", x"0D", x"20", x"01", x"04", x"20", x"10", x"04", x"04", x"0C", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20",
        x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20",
        x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20"
    );
    -- the colours: System (2 bits; 3 = the blue screen) & number (6 bits) -> light (6 bits), Cb, Cr (5 bits each, steps of 32)
    signal r_pl : t_r16 := (
        x"0CFF", x"10FF", x"14FE", x"18FE", x"1CFD", x"20FD", x"24FD", x"28DC", x"2CDC", x"30DB", x"34DB", x"38DB", x"3CDA", x"40DA", x"44DA", x"48D9",
        x"3000", x"3400", x"3400", x"3800", x"3C00", x"4000", x"4400", x"4800", x"4800", x"4C00", x"5000", x"5400", x"5800", x"5C00", x"5C00", x"6000",
        x"8400", x"AC00", x"6000", x"8400", x"0000", x"AC00", x"14FF", x"8400", x"AC00", x"6000", x"3B8B", x"AC00", x"285C", x"4C78", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"353B", x"353B", x"393B", x"3D3B", x"3D3B", x"413B", x"453B", x"451B", x"491B", x"4D1A", x"4D1A", x"511A", x"551A", x"551A", x"58FA", x"5CFA",
        x"60BD", x"60BD", x"60BD", x"60BD", x"64BD", x"64BD", x"64BD", x"64BD", x"64BD", x"68BD", x"68BD", x"68BD", x"68BD", x"6CBD", x"6CBD", x"6CBD",
        x"A3E0", x"AC00", x"7FE0", x"4F69", x"AC00", x"AC00", x"6379", x"A3E0", x"AC00", x"7FE0", x"3B8B", x"AC00", x"30BD", x"749C", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"2C20", x"2C20", x"2C20", x"2C20", x"2C20", x"2C20", x"2C20", x"2C20", x"2C20", x"2C20", x"2C20", x"2C20", x"2C20", x"2C20", x"2C20", x"2C20",
        x"4C00", x"4C00", x"4C00", x"4C00", x"4C00", x"4C00", x"4C00", x"4C00", x"4C00", x"4C00", x"4C00", x"4C00", x"4C00", x"4C00", x"4C00", x"4C00",
        x"1C00", x"2C00", x"0800", x"43A7", x"AC00", x"1000", x"14FF", x"2800", x"3C00", x"1800", x"3B8B", x"AC00", x"0820", x"2C60", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0D1F", x"70BE", x"0D1F", x"251F",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"
    );

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536;  mulq m: a = a x m / 32768 (a >= 0);  shr n;  jmp, jn (a < 0), jp (a >= 0);
    --   <name an input, >name an output;  m[x]: the index register's five bits are or-ed into the address, [b] only bit 0, [c] only bit 1
    --
    --| .in  k 0                 ; K1 .. K6, -, P12, 32 a count
    --| .in  lon 8               ; the picture's dark level x the pixels of a cell of dots
    --| .in  hin 9               ; its light level, the same
    --| .in  sd 10               ; 1 = a 4 : 3 timing
    --| .in  ftq 11              ; sixtieths of a second in a field x 2048
    --| .in  vst 12              ; units a pixel x 8192
    --| .in  kdl 13              ; units a line x 2048
    --| .in  s8 15               ; 1 = S8, Blue Screen
    --| .out x   8 4
    --| .out nc  8 2
    --| .out g0  8 1
    --| .out dgx 8 0
    --| .out yl0 7 4
    --| .out dyw 7 3
    --| .out c1  7 2
    --| .out c0l 7 1
    --| .out c0d 7 0
    --| .out bva 6 2
    --| .out ta  6 0
    --| .out sw  5 4
    --| .out fl  5 3
    --| .out go  6 1
    --|
    --| ; Everything here is for the next field: the numbers for the windows (g0, dgx, yl0, dyw, fl) and the trails' table are taken over at its start.
    --| ; Knobs: a held one (h) follows once it is 4 or more counts away; what is used (e) glides after it
    --| start:  ld   c7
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
    --| ; System: K5 as held, to the hardware with bit 0 = the blue screen (S8, or P12 over 96 %). blu = 2 on the blue screen
    --|         ld   zero
    --|         st   blu
    --|         ld   e+7
    --|         sub  c096
    --|         jp   bl1
    --|         ld   <s8
    --|         sub  one
    --|         jn   bl2
    --| bl1:    ld   two
    --|         st   blu
    --| bl2:    ld   blu
    --|         shr  1
    --|         add  h+4
    --|         st   >fl
    --| ; window size sz = .62 + .73 K2 (16384 = 1). 1 / sz (it, 16384 = 1) and 1 / (4 K6) (it + 1, 16384 = 1, between 1/4 and 2) by one Newton step a
    --| ; field each: x = x + x (1 - d x), the step held to a quarter
    --|         ld   e+1
    --|         mulq c073
    --|         add  c062
    --|         st   dt
    --|         ld   e+5
    --|         st   dt+1
    --|         ld   one
    --| nwt:    st   xv
    --|         st   >x
    --|         ld   it[b]
    --|         add  it[b]
    --|         mul  dt[b]
    --|         st   t
    --|         ld   onet[b]
    --|         sub  t
    --|         sub  c4095
    --|         jn   n1
    --|         ld   zero
    --| n1:     add  c4095
    --|         add  c4095
    --|         jp   n2
    --|         ld   zero
    --| n2:     sub  c4095
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         ld   it[b]
    --|         add  it[b]
    --|         mul  t
    --|         shr  1
    --|         add  it[b]
    --|         sub  onet[b]
    --|         jp   n3
    --|         ld   zero
    --| n3:     add  onet[b]
    --|         sub  c7fff
    --|         jn   n4
    --|         ld   zero
    --| n4:     add  c7fff
    --|         st   it[b]
    --|         ld   xv
    --|         sub  one
    --|         jp   nwt
    --| ; the steps of a pixel (1/4096) and of a line (1/1024) in window units; the picture's left and top edge (1/16; the middle of the picture is 0)
    --|         ld   <sd
    --|         st   >x
    --|         ld   it
    --|         add  it
    --|         st   i15
    --|         mul  <vst
    --|         st   >dgx
    --|         ld   i15
    --|         mul  <kdl
    --|         st   >dyw
    --|         ld   i15
    --|         mul  chw[b]
    --|         st   >g0
    --|         ld   i15
    --|         mul  c17280
    --|         st   >yl0
    --|         ld   it
    --|         shr  4
    --|         st   off
    --|         ld   sxpt[b]
    --|         st   sxp
    --|         ld   xoft[b]
    --|         st   xof
    --| ; K6: what is taken off the camera, of 64
    --|         ld   zero
    --|         sub  e+5
    --|         sub  m8000
    --|         st   >nc
    --| ; the dots: a cell is lit when the sum of its pixels is over c0 + c1 x (its number in the pattern, 0 .. 15); c0 is lower for a cell that was lit.
    --| ; lo and hi are the picture's levels (the hardware follows them). With less camera (K6) the steps grow about the middle. [c] = the blue screen,
    --| ; whose pattern stands .12 higher
    --|         ld   blu
    --|         st   >x
    --|         ld   <hin
    --|         sub  <lon
    --|         st   dd
    --|         mulq it+1
    --|         st   v
    --|         mulq ca[c]
    --|         st   >c1
    --|         ld   v
    --|         mulq cb[c]
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         ld   dd
    --|         shr  1
    --|         add  <lon
    --|         sub  t
    --|         st   t
    --|         ld   dd
    --|         shr  6
    --|         st   u
    --|         ld   t
    --|         sub  u
    --|         st   >c0l
    --|         add  u
    --|         add  u
    --|         st   >c0d
    --| ; pattern numbers under bva are always lit
    --|         ld   e+5
    --|         mulq ce[c]
    --|         st   t
    --|         ld   cf[c]
    --|         sub  t
    --|         jp   b1
    --|         ld   zero
    --| b1:     shr  11
    --|         st   >bva
    --| ; P12: how many trails (nm1 = 0 .. 9), how long (lenS = copies x 1024, with K1); K4: how fast their clocks run; K3: the step from copy to copy
    --|         ld   e+7
    --|         mulq c1008
    --|         shr  11
    --|         sub  c9
    --|         jn   p1
    --|         ld   zero
    --| p1:     add  c9
    --|         st   nm1
    --|         ld   e+7
    --|         mulq c084
    --|         add  c03
    --|         sub  c7fff
    --|         jn   p2
    --|         ld   zero
    --| p2:     add  c7fff
    --|         mulq e
    --|         mulq c25q
    --|         add  c1024
    --|         st   lenS
    --|         ld   e+3
    --|         mulq c4192
    --|         add  c176
    --|         mulq <ftq
    --|         st   rst
    --|         ld   e+2
    --|         mulq c08q
    --|         add  c07q
    --|         mulq it
    --|         st   kq
    --|         ld   e+2
    --|         mulq it
    --|         mulq c507
    --|         st   ck
    --| ; the trails, 9 .. 0. Each has a clock ph (32768 = its life); when that runs out the trail gets other numbers hx, hy and starts again elsewhere.
    --| ; Eight numbers a trail go into the table: where the first copy is (across, down), the window's width, its kind, how many copies, the step down and
    --| ; its bend, the step across with the trail's direction
    --|         ld   c9
    --| trl:    st   xv
    --|         st   >x
    --|         st   >ta
    --|         ld   ph[x]
    --|         add  rst
    --|         st   ph[x]
    --|         add  m8000
    --|         jn   e1
    --|         st   ph[x]
    --|         ld   hx[x]
    --|         add  hy[x]
    --|         add  cw1
    --|         st   hx[x]
    --|         add  hy[x]
    --|         add  cw2
    --|         st   hy[x]
    --| e1:     ld   hy[x]               ; two more numbers from the same two
    --|         add  hy[x]
    --|         add  hx[x]
    --|         st   jx
    --|         ld   hx[x]
    --|         add  hx[x]
    --|         sub  hy[x]
    --|         st   jy
    --| ; the window: 620 .. 720 wide (wf = a quarter of the width x 128); jx under half: the trail goes left; over .72: the big window, 880 x 560
    --|         ld   jy
    --|         mul  c3327
    --|         add  c19968
    --|         st   wf
    --|         ld   zero
    --|         st   dxw
    --|         ld   jx
    --|         jn   sz1
    --|         ld   c128
    --|         st   dxw
    --|         jmp  sz2
    --| sz1:    add  c18350
    --|         jn   sz2
    --|         ld   c27648
    --|         st   wf
    --| ; across: the first copy stands at -60 + hx (picture + 120 - window), counted from the middle, in window units
    --| sz2:    ld   wf
    --|         mulq dt
    --|         st   t
    --|         ld   sxp
    --|         sub  t
    --|         st   t
    --|         ld   hx[x]
    --|         mul  t
    --|         add  xof
    --|         mulq it
    --|         shr  3
    --|         sub  off
    --|         st   >sw
    --|         ld   wf
    --|         st   >sw
    --| ; its kind, 0 .. 4
    --|         ld   jx
    --|         add  jy
    --|         mul  c5
    --|         st   >sw
    --| ; down: -30 + hy (picture + 60 - window)
    --|         ld   wf
    --|         sub  c27648
    --|         jn   y1
    --|         ld   c17920
    --|         jmp  y2
    --| y1:     ld   wf
    --|         shr  1
    --|         sub  c1920
    --| y2:     mulq dt
    --|         st   t
    --|         ld   c18240
    --|         sub  t
    --|         st   t
    --|         ld   hy[x]
    --|         mul  t
    --|         st   u
    --|         add  c7264
    --|         mulq it
    --|         shr  3
    --|         sub  off
    --|         st   >sw
    --| ; how many copies: length x (.35 + .65 jy) x how far the trail's life has got (1.7 ph + .35, at most 1); + 32 if the trail is on
    --|         ld   ph[x]
    --|         mulq c085
    --|         add  c5734
    --|         sub  c16383
    --|         jn   s1
    --|         ld   zero
    --| s1:     add  c16383
    --|         st   t
    --|         ld   jy
    --|         mul  c065
    --|         add  c07q
    --|         mulq lenS
    --|         mulq t
    --|         shr  9
    --|         sub  c24
    --|         jn   s2
    --|         ld   zero
    --| s2:     add  c24
    --|         st   t
    --|         ld   nm1
    --|         sub  xv
    --|         jn   s3
    --|         ld   t
    --|         add  c32
    --|         st   t
    --| s3:     ld   t
    --|         st   >sw
    --| ; the step: (14 + 16 jy)(.7 + .8 K3) / sz, in 1/64; across it is rounded to whole units
    --|         ld   jy
    --|         mul  c4096
    --|         add  c3584
    --|         mulq kq
    --|         st   sp
    --|         add  c32
    --|         shr  6
    --|         add  dxw
    --|         st   dxw
    --| ; the bend: twice .99 (hx - .5) 2.2 K3 / sz, in 1/64
    --|         ld   hx[x]
    --|         add  m8000
    --|         st   t
    --|         ld   ck
    --|         mul  t
    --|         st   d2
    --|         st   >sw
    --| ; down: (.72 + .6 hy) x the step; upwards (and + 256 in the last number) when the first copy stands in the lower half
    --|         ld   sp
    --|         add  sp
    --|         st   t
    --|         ld   hy[x]
    --|         mul  c03
    --|         add  c072q
    --|         mulq t
    --|         st   t
    --|         ld   u
    --|         sub  c9120
    --|         jn   dn
    --|         ld   zero
    --|         sub  t
    --|         st   t
    --|         ld   dxw
    --|         add  c256
    --|         st   dxw
    --| dn:     ld   d2
    --|         shr  1
    --|         add  t
    --|         st   >sw
    --|         ld   dxw
    --|         st   >sw
    --|         ld   xv
    --|         sub  one
    --|         jp   trl
    --|         st   >go                 ; done: the first line may be got ready
    --| halt:   jmp  halt
    --|
    --| .data
    --| .align 16
    --| h:      22912, 14720, 16384, 13088, 1632, 32736, 0, 20288      ; the knobs as held (K1 .. K6, -, P12): their power-up values
    --| e:      22912, 14720, 16384, 13088, 1632, 32736, 0, 20288      ; and as used
    --| .align 16
    --| ph:     15729, 3211, 23462, 10945, 31196, 18678, 6160, 26411, 13893, 1376
    --| xv:     0
    --| wf:     0
    --| t:      0
    --| u:      0
    --| v:      0
    --| dd:     0
    --| .align 16
    --| hx:     9257, 51234, 30011, 61877, 17420, 44391, 3120, 57002, 24865, 38810
    --| i15:    0
    --| jx:     0
    --| jy:     0
    --| dxw:    0
    --| sp:     0
    --| d2:     0
    --| .align 16
    --| hy:     40122, 12077, 55310, 27741, 63004, 8190, 34567, 19923, 47711, 2944
    --| blu:    0
    --| off:    0
    --| sxp:    0
    --| xof:    0
    --| kq:     0
    --| ck:     0
    --| .align 4
    --| dt:     15541, 32736
    --| it:     17273, 4096
    --| nm1:    0
    --| lenS:   1024
    --| rst:    0
    --| ; numbers that stay. [b]: 16 : 9 | 4 : 3
    --| .align 4
    --| onet:   8192, 4096          ; 1 for 1 / sz | for 1 / (4 K6)
    --| chw:    -30720, -23040      ; half the picture's width x -32
    --| sxpt:   32640, 24960        ; (the width + 120) x 16
    --| xoft:   64, 3904            ; (1024 - 60 - half the width) x 16
    --| .align 4
    --| ca:     14895               ; [c]: the desk top | the blue screen.  1 / 17.6 | 1 / 16 (x 8)
    --| cb:     32767               ; 4 | 3.04 (/ 4)
    --| ca2:    16384
    --| cb2:    24904
    --| .align 4
    --| ce:     18022               ; 8.8 | 8 (x 2048)
    --| cf:     20070               ; 9.8 | 7.08
    --| ce2:    16384
    --| cf2:    14500
    --| zero:   0
    --| one:    1
    --| two:    2
    --| c5:     5
    --| c7:     7
    --| c9:     9
    --| c24:    24
    --| c32:    32
    --| c128:   128
    --| c256:   256
    --| c507:   507
    --| c1024:  1024
    --| c1920:  1920
    --| c3327:  3327
    --| c3584:  3584
    --| c4095:  4095
    --| c4096:  4096
    --| c5734:  5734
    --| c7264:  7264
    --| c9120:  9120
    --| c16383: 16383
    --| c17280: -17280
    --| c17920: 17920
    --| c18240: 18240
    --| c18350: 18350
    --| c19968: 19968
    --| c27648: 27648
    --| c7fff:  32767
    --| m8000:  -32768
    --| c096:   31457
    --| c073:   11960
    --| c062:   10158
    --| c1008:  20644
    --| c084:   27525
    --| c03:    9830
    --| c25q:   25600
    --| c08q:   13107
    --| c07q:   11469
    --| c065:   21299
    --| c072q:  11796
    --| c085:   27853
    --| c4192:  4192
    --| c176:   176
    --| cw1:    40503
    --| cw2:    11863
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"01AC",  -- 000 start  ld   c7
        x"816A",  -- 001 hold   st   xv
        x"8310",  -- 002        st   >x
        x"0E00",  -- 003        ld   <k[x]
        x"3D50",  -- 004        sub  h[x]
        x"31B0",  -- 005        sub  c128
        x"E009",  -- 006        jp   ho1
        x"11B1",  -- 007        add  c256
        x"E00B",  -- 008        jp   ho2
        x"0E00",  -- 009 ho1    ld   <k[x]
        x"8D50",  -- 010        st   h[x]
        x"0D50",  -- 011 ho2    ld   h[x]
        x"3D58",  -- 012        sub  e[x]
        x"5006",  -- 013        shr  3
        x"1D58",  -- 014        add  e[x]
        x"8D58",  -- 015        st   e[x]
        x"016A",  -- 016        ld   xv
        x"31A9",  -- 017        sub  one
        x"E001",  -- 018        jp   hold
        x"01A8",  -- 019        ld   zero
        x"818A",  -- 020        st   blu
        x"015F",  -- 021        ld   e+7
        x"31C5",  -- 022        sub  c096
        x"E01B",  -- 023        jp   bl1
        x"020F",  -- 024        ld   <s8
        x"31A9",  -- 025        sub  one
        x"D01D",  -- 026        jn   bl2
        x"01AA",  -- 027 bl1    ld   two
        x"818A",  -- 028        st   blu
        x"018A",  -- 029 bl2    ld   blu
        x"5002",  -- 030        shr  1
        x"1154",  -- 031        add  h+4
        x"8228",  -- 032        st   >fl
        x"0159",  -- 033        ld   e+1
        x"61C6",  -- 034        mulq c073
        x"11C7",  -- 035        add  c062
        x"8190",  -- 036        st   dt
        x"015D",  -- 037        ld   e+5
        x"8191",  -- 038        st   dt+1
        x"01A9",  -- 039        ld   one
        x"816A",  -- 040 nwt    st   xv
        x"8310",  -- 041        st   >x
        x"0592",  -- 042        ld   it[b]
        x"1592",  -- 043        add  it[b]
        x"4590",  -- 044        mul  dt[b]
        x"816C",  -- 045        st   t
        x"0598",  -- 046        ld   onet[b]
        x"316C",  -- 047        sub  t
        x"31B7",  -- 048        sub  c4095
        x"D033",  -- 049        jn   n1
        x"01A8",  -- 050        ld   zero
        x"11B7",  -- 051 n1     add  c4095
        x"11B7",  -- 052        add  c4095
        x"E037",  -- 053        jp   n2
        x"01A8",  -- 054        ld   zero
        x"31B7",  -- 055 n2     sub  c4095
        x"816C",  -- 056        st   t
        x"116C",  -- 057        add  t
        x"816C",  -- 058        st   t
        x"116C",  -- 059        add  t
        x"816C",  -- 060        st   t
        x"116C",  -- 061        add  t
        x"816C",  -- 062        st   t
        x"0592",  -- 063        ld   it[b]
        x"1592",  -- 064        add  it[b]
        x"416C",  -- 065        mul  t
        x"5002",  -- 066        shr  1
        x"1592",  -- 067        add  it[b]
        x"3598",  -- 068        sub  onet[b]
        x"E047",  -- 069        jp   n3
        x"01A8",  -- 070        ld   zero
        x"1598",  -- 071 n3     add  onet[b]
        x"31C3",  -- 072        sub  c7fff
        x"D04B",  -- 073        jn   n4
        x"01A8",  -- 074        ld   zero
        x"11C3",  -- 075 n4     add  c7fff
        x"8592",  -- 076        st   it[b]
        x"016A",  -- 077        ld   xv
        x"31A9",  -- 078        sub  one
        x"E028",  -- 079        jp   nwt
        x"020A",  -- 080        ld   <sd
        x"8310",  -- 081        st   >x
        x"0192",  -- 082        ld   it
        x"1192",  -- 083        add  it
        x"817A",  -- 084        st   i15
        x"420C",  -- 085        mul  <vst
        x"8301",  -- 086        st   >dgx
        x"017A",  -- 087        ld   i15
        x"420D",  -- 088        mul  <kdl
        x"8288",  -- 089        st   >dyw
        x"017A",  -- 090        ld   i15
        x"459A",  -- 091        mul  chw[b]
        x"8302",  -- 092        st   >g0
        x"017A",  -- 093        ld   i15
        x"41BD",  -- 094        mul  c17280
        x"8290",  -- 095        st   >yl0
        x"0192",  -- 096        ld   it
        x"5008",  -- 097        shr  4
        x"818B",  -- 098        st   off
        x"059C",  -- 099        ld   sxpt[b]
        x"818C",  -- 100        st   sxp
        x"059E",  -- 101        ld   xoft[b]
        x"818D",  -- 102        st   xof
        x"01A8",  -- 103        ld   zero
        x"315D",  -- 104        sub  e+5
        x"31C4",  -- 105        sub  m8000
        x"8304",  -- 106        st   >nc
        x"018A",  -- 107        ld   blu
        x"8310",  -- 108        st   >x
        x"0209",  -- 109        ld   <hin
        x"3208",  -- 110        sub  <lon
        x"816F",  -- 111        st   dd
        x"6193",  -- 112        mulq it+1
        x"816E",  -- 113        st   v
        x"69A0",  -- 114        mulq ca[c]
        x"8284",  -- 115        st   >c1
        x"016E",  -- 116        ld   v
        x"69A1",  -- 117        mulq cb[c]
        x"816C",  -- 118        st   t
        x"116C",  -- 119        add  t
        x"816C",  -- 120        st   t
        x"116C",  -- 121        add  t
        x"816C",  -- 122        st   t
        x"016F",  -- 123        ld   dd
        x"5002",  -- 124        shr  1
        x"1208",  -- 125        add  <lon
        x"316C",  -- 126        sub  t
        x"816C",  -- 127        st   t
        x"016F",  -- 128        ld   dd
        x"500C",  -- 129        shr  6
        x"816D",  -- 130        st   u
        x"016C",  -- 131        ld   t
        x"316D",  -- 132        sub  u
        x"8282",  -- 133        st   >c0l
        x"116D",  -- 134        add  u
        x"116D",  -- 135        add  u
        x"8281",  -- 136        st   >c0d
        x"015D",  -- 137        ld   e+5
        x"69A4",  -- 138        mulq ce[c]
        x"816C",  -- 139        st   t
        x"09A5",  -- 140        ld   cf[c]
        x"316C",  -- 141        sub  t
        x"E090",  -- 142        jp   b1
        x"01A8",  -- 143        ld   zero
        x"5016",  -- 144 b1     shr  11
        x"8244",  -- 145        st   >bva
        x"015F",  -- 146        ld   e+7
        x"61C8",  -- 147        mulq c1008
        x"5016",  -- 148        shr  11
        x"31AD",  -- 149        sub  c9
        x"D098",  -- 150        jn   p1
        x"01A8",  -- 151        ld   zero
        x"11AD",  -- 152 p1     add  c9
        x"8194",  -- 153        st   nm1
        x"015F",  -- 154        ld   e+7
        x"61C9",  -- 155        mulq c084
        x"11CA",  -- 156        add  c03
        x"31C3",  -- 157        sub  c7fff
        x"D0A0",  -- 158        jn   p2
        x"01A8",  -- 159        ld   zero
        x"11C3",  -- 160 p2     add  c7fff
        x"6158",  -- 161        mulq e
        x"61CB",  -- 162        mulq c25q
        x"11B3",  -- 163        add  c1024
        x"8195",  -- 164        st   lenS
        x"015B",  -- 165        ld   e+3
        x"61D1",  -- 166        mulq c4192
        x"11D2",  -- 167        add  c176
        x"620B",  -- 168        mulq <ftq
        x"8196",  -- 169        st   rst
        x"015A",  -- 170        ld   e+2
        x"61CC",  -- 171        mulq c08q
        x"11CD",  -- 172        add  c07q
        x"6192",  -- 173        mulq it
        x"818E",  -- 174        st   kq
        x"015A",  -- 175        ld   e+2
        x"6192",  -- 176        mulq it
        x"61B2",  -- 177        mulq c507
        x"818F",  -- 178        st   ck
        x"01AD",  -- 179        ld   c9
        x"816A",  -- 180 trl    st   xv
        x"8310",  -- 181        st   >x
        x"8241",  -- 182        st   >ta
        x"0D60",  -- 183        ld   ph[x]
        x"1196",  -- 184        add  rst
        x"8D60",  -- 185        st   ph[x]
        x"11C4",  -- 186        add  m8000
        x"D0C4",  -- 187        jn   e1
        x"8D60",  -- 188        st   ph[x]
        x"0D70",  -- 189        ld   hx[x]
        x"1D80",  -- 190        add  hy[x]
        x"11D3",  -- 191        add  cw1
        x"8D70",  -- 192        st   hx[x]
        x"1D80",  -- 193        add  hy[x]
        x"11D4",  -- 194        add  cw2
        x"8D80",  -- 195        st   hy[x]
        x"0D80",  -- 196 e1     ld   hy[x]               ; two more numbers from the same two
        x"1D80",  -- 197        add  hy[x]
        x"1D70",  -- 198        add  hx[x]
        x"817B",  -- 199        st   jx
        x"0D70",  -- 200        ld   hx[x]
        x"1D70",  -- 201        add  hx[x]
        x"3D80",  -- 202        sub  hy[x]
        x"817C",  -- 203        st   jy
        x"017C",  -- 204        ld   jy
        x"41B5",  -- 205        mul  c3327
        x"11C1",  -- 206        add  c19968
        x"816B",  -- 207        st   wf
        x"01A8",  -- 208        ld   zero
        x"817D",  -- 209        st   dxw
        x"017B",  -- 210        ld   jx
        x"D0D7",  -- 211        jn   sz1
        x"01B0",  -- 212        ld   c128
        x"817D",  -- 213        st   dxw
        x"C0DB",  -- 214        jmp  sz2
        x"11C0",  -- 215 sz1    add  c18350
        x"D0DB",  -- 216        jn   sz2
        x"01C2",  -- 217        ld   c27648
        x"816B",  -- 218        st   wf
        x"016B",  -- 219 sz2    ld   wf
        x"6190",  -- 220        mulq dt
        x"816C",  -- 221        st   t
        x"018C",  -- 222        ld   sxp
        x"316C",  -- 223        sub  t
        x"816C",  -- 224        st   t
        x"0D70",  -- 225        ld   hx[x]
        x"416C",  -- 226        mul  t
        x"118D",  -- 227        add  xof
        x"6192",  -- 228        mulq it
        x"5006",  -- 229        shr  3
        x"318B",  -- 230        sub  off
        x"8230",  -- 231        st   >sw
        x"016B",  -- 232        ld   wf
        x"8230",  -- 233        st   >sw
        x"017B",  -- 234        ld   jx
        x"117C",  -- 235        add  jy
        x"41AB",  -- 236        mul  c5
        x"8230",  -- 237        st   >sw
        x"016B",  -- 238        ld   wf
        x"31C2",  -- 239        sub  c27648
        x"D0F3",  -- 240        jn   y1
        x"01BE",  -- 241        ld   c17920
        x"C0F6",  -- 242        jmp  y2
        x"016B",  -- 243 y1     ld   wf
        x"5002",  -- 244        shr  1
        x"31B4",  -- 245        sub  c1920
        x"6190",  -- 246 y2     mulq dt
        x"816C",  -- 247        st   t
        x"01BF",  -- 248        ld   c18240
        x"316C",  -- 249        sub  t
        x"816C",  -- 250        st   t
        x"0D80",  -- 251        ld   hy[x]
        x"416C",  -- 252        mul  t
        x"816D",  -- 253        st   u
        x"11BA",  -- 254        add  c7264
        x"6192",  -- 255        mulq it
        x"5006",  -- 256        shr  3
        x"318B",  -- 257        sub  off
        x"8230",  -- 258        st   >sw
        x"0D60",  -- 259        ld   ph[x]
        x"61D0",  -- 260        mulq c085
        x"11B9",  -- 261        add  c5734
        x"31BC",  -- 262        sub  c16383
        x"D109",  -- 263        jn   s1
        x"01A8",  -- 264        ld   zero
        x"11BC",  -- 265 s1     add  c16383
        x"816C",  -- 266        st   t
        x"017C",  -- 267        ld   jy
        x"41CE",  -- 268        mul  c065
        x"11CD",  -- 269        add  c07q
        x"6195",  -- 270        mulq lenS
        x"616C",  -- 271        mulq t
        x"5012",  -- 272        shr  9
        x"31AE",  -- 273        sub  c24
        x"D114",  -- 274        jn   s2
        x"01A8",  -- 275        ld   zero
        x"11AE",  -- 276 s2     add  c24
        x"816C",  -- 277        st   t
        x"0194",  -- 278        ld   nm1
        x"316A",  -- 279        sub  xv
        x"D11C",  -- 280        jn   s3
        x"016C",  -- 281        ld   t
        x"11AF",  -- 282        add  c32
        x"816C",  -- 283        st   t
        x"016C",  -- 284 s3     ld   t
        x"8230",  -- 285        st   >sw
        x"017C",  -- 286        ld   jy
        x"41B8",  -- 287        mul  c4096
        x"11B6",  -- 288        add  c3584
        x"618E",  -- 289        mulq kq
        x"817E",  -- 290        st   sp
        x"11AF",  -- 291        add  c32
        x"500C",  -- 292        shr  6
        x"117D",  -- 293        add  dxw
        x"817D",  -- 294        st   dxw
        x"0D70",  -- 295        ld   hx[x]
        x"11C4",  -- 296        add  m8000
        x"816C",  -- 297        st   t
        x"018F",  -- 298        ld   ck
        x"416C",  -- 299        mul  t
        x"817F",  -- 300        st   d2
        x"8230",  -- 301        st   >sw
        x"017E",  -- 302        ld   sp
        x"117E",  -- 303        add  sp
        x"816C",  -- 304        st   t
        x"0D80",  -- 305        ld   hy[x]
        x"41CA",  -- 306        mul  c03
        x"11CF",  -- 307        add  c072q
        x"616C",  -- 308        mulq t
        x"816C",  -- 309        st   t
        x"016D",  -- 310        ld   u
        x"31BB",  -- 311        sub  c9120
        x"D13F",  -- 312        jn   dn
        x"01A8",  -- 313        ld   zero
        x"316C",  -- 314        sub  t
        x"816C",  -- 315        st   t
        x"017D",  -- 316        ld   dxw
        x"11B1",  -- 317        add  c256
        x"817D",  -- 318        st   dxw
        x"017F",  -- 319 dn     ld   d2
        x"5002",  -- 320        shr  1
        x"116C",  -- 321        add  t
        x"8230",  -- 322        st   >sw
        x"017D",  -- 323        ld   dxw
        x"8230",  -- 324        st   >sw
        x"016A",  -- 325        ld   xv
        x"31A9",  -- 326        sub  one
        x"E0B4",  -- 327        jp   trl
        x"8242",  -- 328        st   >go                 ; done: the first line may be got ready
        x"C149",  -- 329 halt   jmp  halt
        x"0000",  -- 330
        x"0000",  -- 331
        x"0000",  -- 332
        x"0000",  -- 333
        x"0000",  -- 334
        x"0000",  -- 335
        x"5980",  -- 336 h      22912, 14720, 16384, 13088, 1632, 32736, 0, 20288
        x"3980",  -- 337        22912, 14720, 16384, 13088, 1632, 32736, 0, 20288
        x"4000",  -- 338        22912, 14720, 16384, 13088, 1632, 32736, 0, 20288
        x"3320",  -- 339        22912, 14720, 16384, 13088, 1632, 32736, 0, 20288
        x"0660",  -- 340        22912, 14720, 16384, 13088, 1632, 32736, 0, 20288
        x"7FE0",  -- 341        22912, 14720, 16384, 13088, 1632, 32736, 0, 20288
        x"0000",  -- 342        22912, 14720, 16384, 13088, 1632, 32736, 0, 20288
        x"4F40",  -- 343        22912, 14720, 16384, 13088, 1632, 32736, 0, 20288
        x"5980",  -- 344 e      22912, 14720, 16384, 13088, 1632, 32736, 0, 20288
        x"3980",  -- 345        22912, 14720, 16384, 13088, 1632, 32736, 0, 20288
        x"4000",  -- 346        22912, 14720, 16384, 13088, 1632, 32736, 0, 20288
        x"3320",  -- 347        22912, 14720, 16384, 13088, 1632, 32736, 0, 20288
        x"0660",  -- 348        22912, 14720, 16384, 13088, 1632, 32736, 0, 20288
        x"7FE0",  -- 349        22912, 14720, 16384, 13088, 1632, 32736, 0, 20288
        x"0000",  -- 350        22912, 14720, 16384, 13088, 1632, 32736, 0, 20288
        x"4F40",  -- 351        22912, 14720, 16384, 13088, 1632, 32736, 0, 20288
        x"3D71",  -- 352 ph     15729, 3211, 23462, 10945, 31196, 18678, 6160, 26411, 13893, 1376
        x"0C8B",  -- 353        15729, 3211, 23462, 10945, 31196, 18678, 6160, 26411, 13893, 1376
        x"5BA6",  -- 354        15729, 3211, 23462, 10945, 31196, 18678, 6160, 26411, 13893, 1376
        x"2AC1",  -- 355        15729, 3211, 23462, 10945, 31196, 18678, 6160, 26411, 13893, 1376
        x"79DC",  -- 356        15729, 3211, 23462, 10945, 31196, 18678, 6160, 26411, 13893, 1376
        x"48F6",  -- 357        15729, 3211, 23462, 10945, 31196, 18678, 6160, 26411, 13893, 1376
        x"1810",  -- 358        15729, 3211, 23462, 10945, 31196, 18678, 6160, 26411, 13893, 1376
        x"672B",  -- 359        15729, 3211, 23462, 10945, 31196, 18678, 6160, 26411, 13893, 1376
        x"3645",  -- 360        15729, 3211, 23462, 10945, 31196, 18678, 6160, 26411, 13893, 1376
        x"0560",  -- 361        15729, 3211, 23462, 10945, 31196, 18678, 6160, 26411, 13893, 1376
        x"0000",  -- 362 xv     0
        x"0000",  -- 363 wf     0
        x"0000",  -- 364 t      0
        x"0000",  -- 365 u      0
        x"0000",  -- 366 v      0
        x"0000",  -- 367 dd     0
        x"2429",  -- 368 hx     9257, 51234, 30011, 61877, 17420, 44391, 3120, 57002, 24865, 38810
        x"C822",  -- 369        9257, 51234, 30011, 61877, 17420, 44391, 3120, 57002, 24865, 38810
        x"753B",  -- 370        9257, 51234, 30011, 61877, 17420, 44391, 3120, 57002, 24865, 38810
        x"F1B5",  -- 371        9257, 51234, 30011, 61877, 17420, 44391, 3120, 57002, 24865, 38810
        x"440C",  -- 372        9257, 51234, 30011, 61877, 17420, 44391, 3120, 57002, 24865, 38810
        x"AD67",  -- 373        9257, 51234, 30011, 61877, 17420, 44391, 3120, 57002, 24865, 38810
        x"0C30",  -- 374        9257, 51234, 30011, 61877, 17420, 44391, 3120, 57002, 24865, 38810
        x"DEAA",  -- 375        9257, 51234, 30011, 61877, 17420, 44391, 3120, 57002, 24865, 38810
        x"6121",  -- 376        9257, 51234, 30011, 61877, 17420, 44391, 3120, 57002, 24865, 38810
        x"979A",  -- 377        9257, 51234, 30011, 61877, 17420, 44391, 3120, 57002, 24865, 38810
        x"0000",  -- 378 i15    0
        x"0000",  -- 379 jx     0
        x"0000",  -- 380 jy     0
        x"0000",  -- 381 dxw    0
        x"0000",  -- 382 sp     0
        x"0000",  -- 383 d2     0
        x"9CBA",  -- 384 hy     40122, 12077, 55310, 27741, 63004, 8190, 34567, 19923, 47711, 2944
        x"2F2D",  -- 385        40122, 12077, 55310, 27741, 63004, 8190, 34567, 19923, 47711, 2944
        x"D80E",  -- 386        40122, 12077, 55310, 27741, 63004, 8190, 34567, 19923, 47711, 2944
        x"6C5D",  -- 387        40122, 12077, 55310, 27741, 63004, 8190, 34567, 19923, 47711, 2944
        x"F61C",  -- 388        40122, 12077, 55310, 27741, 63004, 8190, 34567, 19923, 47711, 2944
        x"1FFE",  -- 389        40122, 12077, 55310, 27741, 63004, 8190, 34567, 19923, 47711, 2944
        x"8707",  -- 390        40122, 12077, 55310, 27741, 63004, 8190, 34567, 19923, 47711, 2944
        x"4DD3",  -- 391        40122, 12077, 55310, 27741, 63004, 8190, 34567, 19923, 47711, 2944
        x"BA5F",  -- 392        40122, 12077, 55310, 27741, 63004, 8190, 34567, 19923, 47711, 2944
        x"0B80",  -- 393        40122, 12077, 55310, 27741, 63004, 8190, 34567, 19923, 47711, 2944
        x"0000",  -- 394 blu    0
        x"0000",  -- 395 off    0
        x"0000",  -- 396 sxp    0
        x"0000",  -- 397 xof    0
        x"0000",  -- 398 kq     0
        x"0000",  -- 399 ck     0
        x"3CB5",  -- 400 dt     15541, 32736
        x"7FE0",  -- 401        15541, 32736
        x"4379",  -- 402 it     17273, 4096
        x"1000",  -- 403        17273, 4096
        x"0000",  -- 404 nm1    0
        x"0400",  -- 405 lenS   1024
        x"0000",  -- 406 rst    0
        x"0000",  -- 407
        x"2000",  -- 408 onet   8192, 4096
        x"1000",  -- 409        8192, 4096
        x"8800",  -- 410 chw    -30720, -23040
        x"A600",  -- 411        -30720, -23040
        x"7F80",  -- 412 sxpt   32640, 24960
        x"6180",  -- 413        32640, 24960
        x"0040",  -- 414 xoft   64, 3904
        x"0F40",  -- 415        64, 3904
        x"3A2F",  -- 416 ca     14895
        x"7FFF",  -- 417 cb     32767
        x"4000",  -- 418 ca2    16384
        x"6148",  -- 419 cb2    24904
        x"4666",  -- 420 ce     18022
        x"4E66",  -- 421 cf     20070
        x"4000",  -- 422 ce2    16384
        x"38A4",  -- 423 cf2    14500
        x"0000",  -- 424 zero   0
        x"0001",  -- 425 one    1
        x"0002",  -- 426 two    2
        x"0005",  -- 427 c5     5
        x"0007",  -- 428 c7     7
        x"0009",  -- 429 c9     9
        x"0018",  -- 430 c24    24
        x"0020",  -- 431 c32    32
        x"0080",  -- 432 c128   128
        x"0100",  -- 433 c256   256
        x"01FB",  -- 434 c507   507
        x"0400",  -- 435 c1024  1024
        x"0780",  -- 436 c1920  1920
        x"0CFF",  -- 437 c3327  3327
        x"0E00",  -- 438 c3584  3584
        x"0FFF",  -- 439 c4095  4095
        x"1000",  -- 440 c4096  4096
        x"1666",  -- 441 c5734  5734
        x"1C60",  -- 442 c7264  7264
        x"23A0",  -- 443 c9120  9120
        x"3FFF",  -- 444 c16383 16383
        x"BC80",  -- 445 c17280 -17280
        x"4600",  -- 446 c17920 17920
        x"4740",  -- 447 c18240 18240
        x"47AE",  -- 448 c18350 18350
        x"4E00",  -- 449 c19968 19968
        x"6C00",  -- 450 c27648 27648
        x"7FFF",  -- 451 c7fff  32767
        x"8000",  -- 452 m8000  -32768
        x"7AE1",  -- 453 c096   31457
        x"2EB8",  -- 454 c073   11960
        x"27AE",  -- 455 c062   10158
        x"50A4",  -- 456 c1008  20644
        x"6B85",  -- 457 c084   27525
        x"2666",  -- 458 c03    9830
        x"6400",  -- 459 c25q   25600
        x"3333",  -- 460 c08q   13107
        x"2CCD",  -- 461 c07q   11469
        x"5333",  -- 462 c065   21299
        x"2E14",  -- 463 c072q  11796
        x"6CCD",  -- 464 c085   27853
        x"1060",  -- 465 c4192  4192
        x"00B0",  -- 466 c176   176
        x"9E37",  -- 467 cw1    40503
        x"2E57",  -- 468 cw2    11863
        others => x"0000"
        -- >>>
    );
    ---------------------------------------------------------------------------

    signal s_lvq, s_lcq, s_scq, s_yq, s_dq, s_pmq, s_fnq, s_plq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_stq : std_logic_vector(7 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_lv : signal is true;
    attribute no_rw_check of r_lc : signal is true;
    attribute no_rw_check of r_sc : signal is true;
    attribute no_rw_check of r_yt : signal is true;
    attribute no_rw_check of r_dt : signal is true;
    attribute no_rw_check of r_pm : signal is true;

    -- timing class
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";            -- lines a frame: 1080 / 720 / 576 / 480
    signal s_sd, s_one : std_logic := '0';                           -- 4 : 3; 480i, 576i
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
    signal s_vstep : unsigned(2 downto 0) := "010";                  -- units a pixel, in halves
    signal s_cw   : unsigned(2 downto 0) := "110";                   -- pixels across a cell of dots (6 units)
    signal k_dl   : unsigned(5 downto 0) := to_unsigned(8, 6);       -- units a line, in eighths
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);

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
    signal s_av   : std_logic_vector(20 downto 5) := (others => '0');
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
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_P - 4) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto C_P - 7) := (others => '1');
    signal s_par  : std_logic := '0';                                -- odd pixel, as it goes into the ring

    -- lines
    signal e_ls, e_le : std_logic;
    signal k_d    : unsigned(13 downto 0) := (others => '0');        -- the line's place down the picture, eighths of a unit
    signal s_lp, l_lp : std_logic := '0';                            -- odd line
    signal d_ya   : unsigned(5 downto 0) := (others => '0');
    signal d_rb   : unsigned(11 downto 0) := (others => '0');        -- the row of dots: its first word
    signal d_by   : unsigned(1 downto 0) := "00";
    signal d_dec  : std_logic := '1';                                -- the row's first line: its cells are decided
    signal b_s    : unsigned(6 downto 0) := to_unsigned(32, 7);      -- the blue screen's letters: 1/48 of a row
    signal b_r, l_br : signed(7 downto 0) := to_signed(-28, 8);      -- and the row (three lines of 16)
    signal l_bf   : unsigned(1 downto 0) := "00";
    signal l_band : std_logic := '0';

    -- the dots
    signal d_p    : unsigned(2 downto 0) := "000";
    signal d_b, d_be, d_bv : unsigned(3 downto 0) := (others => '0');
    signal d_w, d_wq, d_wn : unsigned(4 downto 0) := (others => '0');
    signal d_sum, d_sq : unsigned(12 downto 0) := (others => '0');
    signal d_end, d_ob, d_cur, d_we, d_gap : std_logic := '0';
    signal d_old, d_nx, d_new, d_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal d_ra, d_wa : unsigned(11 downto 0) := (others => '0');
    signal d_m    : signed(16 downto 0) := (others => '0');
    signal d_thr  : signed(14 downto 0) := (others => '0');
    signal d_c1   : unsigned(11 downto 0) := to_unsigned(200, 12);
    signal d_c0l, d_c0d : signed(14 downto 0) := to_signed(600, 15);
    signal d_lon, d_hin : unsigned(12 downto 0) := to_unsigned(600, 13);
    signal d_bva  : unsigned(3 downto 0) := "0001";
    signal d_bvh  : unsigned(4 downto 0) := "01111";
    signal d_nlo, d_nhi : unsigned(12 downto 0) := (others => '0');
    signal d_lo   : unsigned(8 downto 0) := to_unsigned(54, 9);      -- the picture's dark and light level, halves of the light's steps
    signal d_hi   : unsigned(8 downto 0) := to_unsigned(404, 9);
    signal d_sh   : std_logic_vector(11 downto 0) := (others => '0');

    -- the squares

    -- the windows' numbers for the field
    signal e_run  : std_logic := '0';
    signal e_g0, e_y0 : signed(15 downto 0) := (others => '0');      -- the picture's left and top edge, 1/16 window units
    signal e_dg   : unsigned(13 downto 0) := to_unsigned(4096, 14);  -- a pixel, 1/4096
    signal e_dy   : unsigned(12 downto 0) := to_unsigned(1024, 13);  -- a line, 1/1024
    signal e_g    : signed(23 downto 0) := (others => '0');          -- the pixel at t5: its place across, 1/4096
    signal e_yn, e_yc : signed(22 downto 0) := (others => '0');      -- the line to come, the line shown: place down, 1/1024
    signal e_ag   : unsigned(3 downto 0) := "1111";                  -- the newest trail and its newest copy: the lit title
    signal e_am   : unsigned(4 downto 0) := (others => '0');
    signal e_wmax : std_logic := '0';
    signal s_blue : std_logic := '0';
    signal s_sk   : std_logic_vector(1 downto 0) := "00";            -- System

    -- the scanner and the loader
    signal sc_on, sc_rdy, sc_dir, sc_sdy, sc_onf, sc_seen, sc_lvl, sc_w, sc_lock, sc_cut : std_logic := '0';
    signal sc_g   : unsigned(3 downto 0) := (others => '0');
    signal sc_c   : unsigned(3 downto 0) := (others => '0');
    signal sc_k, sc_last, sc_mi, sc_ml : unsigned(4 downto 0) := (others => '0');
    signal sc_mn, sc_dl : unsigned(4 downto 0);
    signal sc_xs, sc_xe : signed(12 downto 0) := (others => '0');
    signal sc_dx  : unsigned(6 downto 0) := (others => '0');
    signal sc_wc  : unsigned(2 downto 0) := (others => '0');
    signal sc_h, sc_ww : unsigned(9 downto 0) := (others => '0');
    signal sc_knd : std_logic_vector(2 downto 0) := "000";
    signal sc_y   : signed(18 downto 0) := (others => '0');
    signal sc_d1  : signed(14 downto 0) := (others => '0');
    signal sc_d2  : signed(8 downto 0) := (others => '0');
    signal sc_yb  : unsigned(7 downto 0) := (others => '0');
    signal s_sra, s_swa : unsigned(7 downto 0) := (others => '0');
    signal s_swd  : std_logic_vector(15 downto 0);
    signal s_swe  : std_logic;
    signal y_we   : std_logic := '0';
    signal y_wa, y_ad : unsigned(7 downto 0) := (others => '0');
    signal y_wd   : std_logic_vector(15 downto 0) := (others => '0');
    signal ld_on, ld_v1, ld_v2 : std_logic := '0';
    signal ld_g, ld_g1, ld_g2 : unsigned(3 downto 0) := (others => '0');
    signal ld_p, ld_p1, ld_p2 : std_logic := '0';

    -- the units
    type t_e13 is array (0 to 9) of unsigned(12 downto 0);
    type t_u5  is array (0 to 9) of unsigned(4 downto 0);
    type t_u7  is array (0 to 9) of unsigned(6 downto 0);
    type t_u3  is array (0 to 9) of unsigned(2 downto 0);
    signal u_e    : t_e13 := (others => (others => '0'));            -- where the next edge is, turned round: 4095 - edge
    signal u_m, u_ml : t_u5 := (others => (others => '0'));          -- the copy the unit is in, the last one of the line
    signal u_dx   : t_u7 := (others => (others => '0'));             -- the trail's step, its width's number, its direction
    signal u_wc   : t_u3 := (others => (others => '0'));
    signal u_st, u_dir, u_uw, u_busy : std_logic_vector(9 downto 0) := (others => '0');
    signal u_en   : std_logic_vector(9 downto 0) := (others => '1');
    signal u_run  : std_logic := '0';
    signal ev1_oh, ev2_oh, ev3_oh : std_logic_vector(9 downto 0) := (others => '0');
    signal ev2_e, ev3_e : unsigned(12 downto 0) := (others => '0');
    signal ev2_m, ev2_ml, ev3_m : unsigned(4 downto 0) := (others => '0');
    signal ev2_dx : unsigned(6 downto 0) := (others => '0');
    signal ev2_wc : unsigned(2 downto 0) := (others => '0');
    signal ev2_st, ev2_dir, ev3_fin, ev3_uw : std_logic := '0';
    signal t_oh   : std_logic_vector(9 downto 0) := (others => '0');   -- the trail on top, one-hot
    signal t_anyp : std_logic := '0';
    signal ev3_step : unsigned(9 downto 0) := (others => '0');

    -- the pixel in its window
    signal t_any, t_uw, x_any, x9_any, a10_any, a10_big, a10_act, a11_any, a11_big, a11_act, a_any, a_big, a_act : std_logic := '0';
    signal t_g, x_g, x9_g, a10_g : unsigned(3 downto 0) := (others => '0');
    signal t_e    : signed(12 downto 0) := (others => '0');
    signal t_dx   : unsigned(6 downto 0) := (others => '0');
    signal t_wc, x_wc, x9_wc : unsigned(2 downto 0) := (others => '0');
    signal x_inc  : unsigned(9 downto 0) := (others => '0');
    signal t_m, x_m, x9_m : unsigned(4 downto 0) := (others => '0');
    signal g6     : signed(14 downto 0) := (others => '0');
    signal x_d    : signed(13 downto 0) := (others => '0');
    signal xo     : unsigned(12 downto 0) := (others => '0');
    signal x9_h, a10_h, a11_h : unsigned(9 downto 0) := (others => '0');
    signal y_w    : std_logic_vector(15 downto 0) := (others => '0');
    signal a10_xi, a10_xr, a11_xi, a11_xr, a11_yi, a_xi, a_xr, a_yi, a_yb : unsigned(9 downto 0) := (others => '0');
    signal a10_xf, a11_xf, a_xf, fl_xf, h_xf : unsigned(2 downto 0) := "000";
    signal a10_cx, a11_cx, a_cx, a_mx, a_my : signed(10 downto 0) := (others => '0');
    signal a11_knd, a_knd, fl_knd : std_logic_vector(2 downto 0) := "000";
    signal a11_ttl, a_ttl, fl_ttl : unsigned(1 downto 0) := "00";
    signal a11_fill, a_fill : unsigned(5 downto 0) := (others => '0');
    signal fl_dk, fl_lt, fl_tb, fl_cl, fl_in, fl_bb, fl_bk, fl_ry, fl_rd, fl_rl, fl_b2, fl_b2d, fl_b2l : std_logic := '0';
    signal fl_bl, fl_bld, fl_bll, fl_br, fl_brd, fl_brl, fl_mc, fl_dsc, fl_y102, fl_any, fl_big, fl_act : std_logic := '0';
    signal fl_bx, fl_by, fl_h : unsigned(4 downto 0) := (others => '0');
    signal fl_xi, fl_xr, fl_yi, fl_yb : unsigned(9 downto 0) := (others => '0');
    signal fl_cx  : signed(10 downto 0) := (others => '0');
    signal s_dit  : std_logic := '0';
    signal h_pi   : unsigned(5 downto 0) := (others => '0');
    signal h_cam, h_any, h_ton, h_bold, h_wh : std_logic := '0';
    signal h_s    : unsigned(3 downto 0) := (others => '0');
    signal h_ax, h_bx, h_ay, h_by : signed(10 downto 0) := (others => '0');

    -- letters
    signal b_x    : signed(13 downto 0) := (others => '0');          -- the blue screen: half units from where its letters start
    signal n_tx, n_ty : signed(10 downto 0) := (others => '0');
    signal n_xf   : unsigned(2 downto 0) := "000";
    signal n_ton, n_bold, n_wh : std_logic := '0';
    signal n_s    : unsigned(3 downto 0) := (others => '0');
    signal z_s1   : unsigned(13 downto 0) := (others => '0');
    signal z_r, q17_r, q18_r : unsigned(3 downto 0) := (others => '0');
    signal z_f, q17_f, q18_f, q19_f, q20_f, q21_f, q22_f : unsigned(1 downto 0) := "00";
    signal z_s    : unsigned(3 downto 0) := (others => '0');
    signal z_on, z_bold, z_wh, z_blue, z_rm : std_logic := '0';
    signal s_sta  : unsigned(8 downto 0) := (others => '0');
    signal q17_col, q18_col, q19_col, q20_col, q21_col : unsigned(2 downto 0) := "000";
    signal q17_fx, q18_fx, q19_fx, q20_fx, q21_fx : unsigned(1 downto 0) := "00";
    signal q17_on, q18_on, q19_on, q20_on, q21_on, q22_on : std_logic := '0';
    signal q17_bold, q18_bold, q19_bold, q20_bold : std_logic := '0';
    signal q17_wh, q18_wh, q19_wh, q20_wh, q21_wh, q22_wh, q23_wh, q24_wh : std_logic := '0';
    signal q17_rm, q18_rm, q19_rm, q20_rm, q21_rm, q22_rm : std_logic := '0';
    signal f_ad   : unsigned(8 downto 0) := (others => '0');
    signal q19_sp, q20_sp : std_logic_vector(2 downto 0) := "000";
    signal q19_r, q20_r : unsigned(3 downto 0) := (others => '0');
    signal r21_0, r21_1 : std_logic_vector(7 downto 0) := (others => '0');
    signal q22_h0, q22_h1 : unsigned(2 downto 0) := "000";
    signal m_al, m24_al : unsigned(3 downto 0) := (others => '0');   -- how much of the pixel the letters cover, of 8

    -- the camera's share
    signal l0_y, l1_y, l2_y, l_y : unsigned(9 downto 0) := (others => '0');
    signal l0_av, l1_av : std_logic := '0';
    signal l1_d   : signed(10 downto 0) := (others => '0');
    signal l2_pa, l2_pb : signed(12 downto 0) := (others => '0');
    signal s_nc   : unsigned(4 downto 0) := (others => '0');         -- 16 - camera strength
    signal s_cf   : unsigned(4 downto 0) := to_unsigned(16, 5);
    signal s_fc   : unsigned(12 downto 0) := to_unsigned(2400, 13);  -- time, 1/60 s
    signal c22_c, c23_c : signed(8 downto 0) := (others => '0');     -- Cb and Cr in turn
    signal c22_p, c23_p : std_logic := '0';
    signal c23_a, c23_b : signed(10 downto 0) := (others => '0');
    signal c24_u, c24_v, c25_u, c25_v, c26_u, c26_v : signed(9 downto 0) := (others => '0');
    signal c25_y, c26_y : unsigned(9 downto 0) := (others => '0');

    -- colours
    type t_pi is array (15 to 21) of unsigned(5 downto 0);
    signal i_pi   : t_pi := (others => (others => '0'));
    signal i_any, i_cam : std_logic_vector(21 downto 15) := (others => '0');
    signal s_pa   : unsigned(7 downto 0) := (others => '0');
    signal m_cam  : std_logic_vector(26 downto 22) := (others => '0');
    signal p24_y  : unsigned(5 downto 0) := (others => '0');
    signal p24_u, p24_v : signed(4 downto 0) := (others => '0');
    signal m25_y0 : unsigned(9 downto 0) := (others => '0');
    signal m25_y  : signed(14 downto 0) := (others => '0');
    signal m25_u, m25_v : signed(8 downto 0) := (others => '0');
    signal m26_y, m27_y : unsigned(9 downto 0) := (others => '0');
    signal m26_u, m26_v, m27_u, m27_v : signed(9 downto 0) := (others => '0');

    -- the processor
    signal c_on   : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(C_PMA - 1 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra : unsigned(C_PMA - 1 downto 0);
    signal c_xr   : std_logic_vector(4 downto 0) := (others => '0');
    signal c_tc   : unsigned(2 downto 0) := "000";
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal c_ng   : std_logic;
    signal w_x, w_nc, w_g0, w_dgx, w_yl0, w_dyw, w_c1, w_c0l, w_c0d, w_bva, w_ta, w_sw, w_fl, w_go : std_logic;

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- light, 0 .. 703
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
                when 0 | 4      => s_vc <= "11"; s_vstep <= "100"; s_cw <= "011"; s_wm1 <= to_unsigned(719, 11);     -- 480
                when 8 | 12     => s_vc <= "10"; s_vstep <= "100"; s_cw <= "011"; s_wm1 <= to_unsigned(719, 11);     -- 576
                when 5 | 6 | 14 => s_vc <= "01"; s_vstep <= "011"; s_cw <= "100"; s_wm1 <= to_unsigned(1279, 11);    -- 720p
                when others     => s_vc <= "00"; s_vstep <= "010"; s_cw <= "110"; s_wm1 <= to_unsigned(1919, 11);    -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is
                when 11 | 3 | 9 | 7 | 13 | 15 => s_slow <= '1';                -- 24 .. 30 fields a second
                when others                   => s_slow <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is                                -- units a line, in eighths
                when 0          => k_dl <= to_unsigned(36, 6);
                when 4          => k_dl <= to_unsigned(18, 6);
                when 8          => k_dl <= to_unsigned(30, 6);
                when 12         => k_dl <= to_unsigned(15, 6);
                when 5 | 6 | 14 => k_dl <= to_unsigned(12, 6);
                when 1 | 2 | 10 => k_dl <= to_unsigned(16, 6);
                when others     => k_dl <= to_unsigned(8, 6);
            end case;
            s_one <= '0';
            if s_tid(2 downto 0) = "000" then                                  -- 480i, 576i
                s_one <= '1';
            end if;
            s_sd <= s_vc(1);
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
            s_av  <= s_av(19 downto 5) & g_avid;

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
                if s_sd = '1' then                 -- 4 : 3: the middle 1440 units of the waves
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
    -- even pixels and Cr of the odd ones, bit 0 = odd; at C_P - 4 in s_lcq, a clock ahead of the light.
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
            s_lcq <= r_lc(to_integer(s_wp - (C_P - 8)));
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
    -- Lines. e_ls: a line's first pixel is at t5; e_le: the clock after its last one. Rows of dots are 6 units high, rows of squares 22, the blue
    -- screen's letters have rows of 3 units from 82 units down. What stages up to t20 use of this is taken over once the line before has left them.
    ---------------------------------------------------------------------------
    e_ls <= s_av(5) and not s_av(6);
    e_le <= s_av(6) and not s_av(5);

    p_lin : process(clk)
        variable v_a : unsigned(6 downto 0);
        variable v_b : unsigned(7 downto 0);
        variable v_u : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            if s_fld = '1' then
                k_d   <= (others => '0');
                d_ya  <= (others => '0');
                d_rb  <= (others => '0');
                d_by  <= "00";
                d_dec <= '1';
                b_s   <= to_unsigned(32, 7);
                b_r   <= to_signed(-28, 8);
                s_lp  <= '0';
            elsif e_le = '1' then
                k_d <= k_d + k_dl;
                v_a := ('0' & d_ya) + k_dl;
                if v_a >= 48 then
                    d_ya  <= resize(v_a - 48, 6);
                    d_rb  <= d_rb + 20;
                    d_by  <= d_by + 1;
                    d_dec <= '1';
                else
                    d_ya  <= v_a(5 downto 0);
                    d_dec <= '0';
                end if;
                v_b := ('0' & b_s) + (k_dl & '0');
                if b_r < 64 then
                    if v_b >= 96 then
                        b_s <= resize(v_b - 96, 7);
                        b_r <= b_r + 2;
                    elsif v_b >= 48 then
                        b_s <= resize(v_b - 48, 7);
                        b_r <= b_r + 1;
                    else
                        b_s <= v_b(6 downto 0);
                    end if;
                end if;
                s_lp <= not s_lp;
            end if;

            if s_av(20) = '0' then
                v_u := k_d(13 downto 3);
                l_band <= not f_lt(v_u, 80) and f_lt(v_u, 230);
                l_br   <= b_r;
                if f_lt(b_s, 36) = '0' then l_bf <= "11";
                elsif f_lt(b_s, 24) = '0' then l_bf <= "10";
                elsif f_lt(b_s, 12) = '0' then l_bf <= "01";
                else l_bf <= "00";
                end if;
                l_lp <= s_lp;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The dots, at t5. A cell is d_p pixels wide; a word of the memory holds 16 cells of a row (d_b = the cell's bit, d_w = the word). d_old = the
    -- row's word as it was. On a row's first line a cell is decided when its last pixel has come: lit if the sum of its pixels is over the step for its
    -- place in the pattern (lower if it was lit); the word is written when its 16 cells are done. On the other lines the cell is what the word says.
    -- d_cur = the cell's dot, d_sh carries it to t21.
    ---------------------------------------------------------------------------
    p_rdt : process(clk)
    begin
        if rising_edge(clk) then
            if d_we = '1' then
                r_dt(to_integer(d_wa)) <= d_wd;
            end if;
            s_dq <= r_dt(to_integer(d_ra));
        end if;
    end process;

    p_dot : process(clk)
        variable v_s : unsigned(12 downto 0);
        variable v_n : std_logic;
        variable v_l3, v_h3 : unsigned(10 downto 0);
        variable v_gp : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            d_ra <= d_rb + d_wn;
            d_nx <= s_dq;
            d_m  <= f_mul(f_s(d_c1), d_bv);
            if d_ob = '1' then
                d_thr <= d_c0l + d_m(14 downto 0);
            else
                d_thr <= d_c0d + d_m(14 downto 0);
            end if;

            d_end <= '0';
            d_we  <= '0';
            if s_av(5) = '0' then
                d_p   <= "000";
                d_b   <= "0000";
                d_w   <= (others => '0');
                d_wn  <= (others => '0');
                d_old <= d_nx;
            else
                d_wn <= d_w + 1;
                if d_p = 0 then
                    v_s  := resize(s5_y, 13);
                    d_bv <= f_bv(d_b(1 downto 0) & d_by);
                    d_ob <= d_old(to_integer(d_b));
                else
                    v_s := d_sum + s5_y;
                end if;
                d_sum <= v_s;
                if d_p = s_cw - 1 then
                    d_p   <= "000";
                    d_end <= '1';
                    d_sq  <= v_s;
                    d_be  <= d_b;
                    d_wq  <= d_w;
                    d_b   <= d_b + 1;
                    if d_b = 15 then
                        d_old <= d_nx;
                        d_w   <= d_w + 1;
                    end if;
                else
                    d_p <= d_p + 1;
                end if;
            end if;

            -- the cell that has just ended
            if d_end = '1' then
                v_n := d_ob;
                if d_dec = '1' then
                    v_n := '0';
                    if d_bv < d_bva or (('0' & d_bv) <= d_bvh and f_s(d_sq) >= d_thr) then
                        v_n := '1';
                    end if;
                    if d_sq < d_lon and d_nlo(12) = '0' then
                        d_nlo <= d_nlo + 1;
                    end if;
                    if d_sq > d_hin and d_nhi(12) = '0' then
                        d_nhi <= d_nhi + 1;
                    end if;
                end if;
                d_cur <= v_n;
                d_new <= v_n & d_new(15 downto 1);
                if d_be = 15 then
                    d_we <= d_dec;
                    d_wd <= v_n & d_new(15 downto 1);
                    d_wa <= d_rb + d_wq;
                end if;
            end if;
            -- the picture's levels (in steps of two): 2 % of the cells are to lie under lo, 1.5 % over hi; never less than 96 apart
            if s_fld = '1' then
                d_nlo <= (others => '0');
                d_nhi <= (others => '0');
                if (s_sd = '0' and f_lt(d_nlo, 1152) = '0') or (s_sd = '1' and f_lt(d_nlo, 864) = '0') then
                    if d_lo /= 0 then
                        d_lo <= d_lo - 1;
                    end if;
                elsif d_gap = '1' then
                    d_lo <= d_lo + 1;
                end if;
                if (s_sd = '0' and f_lt(d_nhi, 864) = '0') or (s_sd = '1' and f_lt(d_nhi, 648) = '0') then
                    if d_hi /= 511 then
                        d_hi <= d_hi + 1;
                    end if;
                elsif d_gap = '1' then
                    d_hi <= d_hi - 1;
                end if;
            end if;
            v_gp  := d_hi - d_lo;
            d_gap <= not f_lt(v_gp, 49);
            -- x the pixels of a cell: 3, 4 or 6
            v_l3 := resize(d_lo & '0', 11) + d_lo;
            v_h3 := resize(d_hi & '0', 11) + d_hi;
            case s_cw is
                when "110"  => d_lon <= v_l3 & "00";              d_hin <= v_h3 & "00";
                when "100"  => d_lon <= resize(d_lo & "000", 13); d_hin <= resize(d_hi & "000", 13);
                when others => d_lon <= resize(v_l3 & '0', 13);   d_hin <= resize(v_h3 & '0', 13);
            end case;
            if s_blue = '1' then
                d_bvh <= to_unsigned(13, 5) - d_bva;
            else
                d_bvh <= to_unsigned(16, 5) - d_bva;
            end if;
            d_sh <= d_sh(10 downto 0) & d_cur;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The trails' table r_sc. The processor writes eight numbers a trail (trail & number), in the vertical blanking only:
    --   0 the first copy's place across   1 width / 4 x 128 (bits 11 .. 9 = the size's class)   2 kind   3 the first copy's place down   4 the last copy's number, + 32 = on
    --   5 the bend x 2   6 the step down (1/64)   7 the step across, + 128 = to the left, + 256 = upwards
    -- The scanner's notes for the line to come are at "011" & (0 | 1) & trail: the place of the trail's first window edge on that line; the copy
    -- before the first one (5 bits), the last one (5 bits), bit 10 = the line crosses the trail.
    ---------------------------------------------------------------------------
    sc_w  <= sc_on when sc_c = 11 or sc_c = 12 else '0';
    s_swe <= w_sw or sc_w;
    s_swa <= '0' & unsigned(c_xr(3 downto 0)) & c_tc when w_sw = '1' else
             "011" & sc_c(2) & sc_g;
    sc_dl <= "11111" when sc_dir = '0' else                               -- the copy before the first one: -1, 0 or +1 (one sum)
             "00000" when sc_cut = '1' else
             "00001";
    sc_mn <= sc_mi + sc_dl;
    s_swd <= std_logic_vector(c_a(15 downto 0)) when w_sw = '1' else
             "000" & sc_xe(12) & not std_logic_vector(sc_xe(11 downto 0)) when sc_c(2) = '0' else
             "0000" & (sc_onf and sc_seen) & (sc_dir and sc_cut) & std_logic_vector(sc_ml) & std_logic_vector(sc_mn);

    p_rsc : process(clk)
    begin
        if rising_edge(clk) then
            if s_swe = '1' then
                r_sc(to_integer(s_swa)) <= s_swd;
            end if;
            s_scq <= r_sc(to_integer(s_sra));
            if y_we = '1' then
                r_yt(to_integer(y_wa)) <= y_wd;
            end if;
            s_yq <= r_yt(to_integer(y_ad));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The scanner. For each trail: eight numbers from the table (sc_c 0 .. 9), then a walk along its copies (sc_c = 10, a clock a copy): the copy's top
    -- sc_y (it goes on by the step, the step by the bend; a trail never turns back: from where the step would change its sign the copies stand level)
    -- and its left edge sc_xs. The copies the line crosses are a run. What the unit is told (two notes, sc_c 11, 12):
    --   to the right: the first copy of the run whose strip ends inside the picture (else the last one), its left edge, and the run's last copy;
    --   to the left:  the last copy of the run whose right edge is inside the picture, its left edge, and the run's first copy. If copies further
    --                 left were dropped (sc_cut) the unit starts inside the first dropped one, at that one's right edge.
    -- So a unit has at most a few edges to pass before the picture's first pixel. It runs at every line's start for the line after it, and once
    -- when the processor has finished (sc_rdy) for the first line: there it also fills r_yt, finds the lit title and gives the units their trails'
    -- step, width and direction. The loader runs when a line's last pixel has passed the units (and after the walk in the blanking): two notes a trail.
    ---------------------------------------------------------------------------
    p_scn : process(clk)
        variable v_d    : signed(13 downto 0);
        variable v_s    : signed(12 downto 0);
        variable v_dis, v_mem, v_live : std_logic;
    begin
        if rising_edge(clk) then
            sc_h  <= f_wh(sc_wc);
            sc_ww <= f_ww(sc_wc);
            y_we  <= '0';

            if sc_on = '1' then
                case to_integer(sc_c) is
                    when 0 | 1  => sc_c <= sc_c + 1;
                    when 2      => sc_c <= sc_c + 1; sc_xs <= signed(s_scq(12 downto 0));
                    when 3      => sc_c <= sc_c + 1; sc_wc <= unsigned(s_scq(11 downto 9));
                    when 4      => sc_c <= sc_c + 1; sc_knd <= s_scq(2 downto 0);
                    when 5      => sc_c <= sc_c + 1; sc_y <= signed(s_scq(12 downto 0)) & "000000";
                    when 6      => sc_c <= sc_c + 1; sc_last <= unsigned(s_scq(4 downto 0)); sc_onf <= s_scq(5);
                    when 7      => sc_c <= sc_c + 1; sc_d2 <= signed(s_scq(8 downto 0));
                                   if sc_rdy = '1' and sc_onf = '1' then
                                       e_ag <= sc_g;
                                       e_am <= sc_last;
                                   end if;
                    when 8      => sc_c <= sc_c + 1; sc_d1 <= signed(s_scq(14 downto 0));
                    when 9      => sc_c <= sc_c + 1;
                                   sc_dx   <= unsigned(s_scq(6 downto 0));
                                   sc_dir  <= s_scq(7);
                                   sc_sdy  <= s_scq(8);
                                   sc_k    <= (others => '0');
                                   sc_seen <= '0';
                                   sc_lvl  <= '0';
                                   sc_lock <= '0';
                                   sc_cut  <= '0';
                    when 10     =>
                        v_d   := resize(e_yn(22 downto 10), 14) - resize(sc_y(18 downto 6), 14);
                        v_mem := f_b(v_d >= 0 and v_d < signed(resize(sc_h, 14)));
                        if sc_dir = '1' then
                            v_s := sc_xs + signed(resize(sc_ww, 13));
                        else
                            v_s := sc_xs + signed(resize(sc_dx, 13));
                        end if;
                        v_live := f_b(v_s(12 downto 5) >= resize(e_g0(15 downto 9), 8));
                        if v_mem = '1' then
                            sc_seen <= '1';
                            if sc_dir = '0' then
                                if sc_lock = '0' then
                                    sc_mi   <= sc_k;
                                    sc_xe   <= sc_xs;
                                    sc_lock <= v_live;
                                end if;
                                sc_ml <= sc_k;
                            else
                                if sc_seen = '0' then
                                    sc_ml <= sc_k;
                                end if;
                                if sc_cut = '0' then
                                    sc_mi <= sc_k;
                                    if v_live = '1' then
                                        sc_xe <= sc_xs;
                                    else
                                        sc_xe  <= v_s;
                                        sc_cut <= '1';
                                    end if;
                                end if;
                            end if;
                        end if;
                        y_we <= sc_rdy;
                        y_wa <= sc_yb + sc_k;
                        y_wd <= std_logic_vector(sc_y(18 downto 6)) & sc_knd;
                        v_dis := '0';
                        if (sc_sdy = '0' and sc_d1(14) = '1') or (sc_sdy = '1' and sc_d1(14) = '0' and sc_d1 /= 0) then
                            v_dis := '1';
                        end if;
                        if v_dis = '1' or sc_lvl = '1' then
                            sc_lvl <= '1';
                            sc_d1  <= (others => '0');
                        else
                            sc_y  <= sc_y + resize(sc_d1, 19);
                            sc_d1 <= sc_d1 + resize(sc_d2, 15);
                        end if;
                        if sc_dir = '1' then
                            sc_xs <= sc_xs - signed(resize(sc_dx, 13));
                        else
                            sc_xs <= sc_xs + signed(resize(sc_dx, 13));
                        end if;
                        if sc_k = sc_last then
                            sc_c <= to_unsigned(11, 4);
                        else
                            sc_k <= sc_k + 1;
                        end if;
                    when 11     =>
                        if w_sw = '0' then
                            sc_c <= to_unsigned(12, 4);
                        end if;
                    when others =>
                        if w_sw = '0' then
                            sc_c  <= (others => '0');
                            sc_yb <= sc_yb + 25;
                            if sc_g = 9 then
                                sc_on <= '0';
                                if sc_rdy = '1' then
                                    ld_on <= '1';
                                    ld_g  <= (others => '0');
                                    ld_p  <= '0';
                                    u_run <= '0';
                                end if;
                            else
                                sc_g <= sc_g + 1;
                            end if;
                        end if;
                end case;
            end if;
            if w_go = '1' then
                e_yn   <= resize(e_y0, 17) & "000000";
                sc_on  <= '1';
                sc_rdy <= '1';
                sc_g   <= (others => '0');
                sc_c   <= (others => '0');
                sc_yb  <= (others => '0');
                e_ag   <= "1111";
            elsif e_ls = '1' then
                e_yn   <= e_yn + signed(resize(e_dy, 23));
                sc_on  <= '1';
                sc_rdy <= '0';
                sc_g   <= (others => '0');
                sc_c   <= (others => '0');
            end if;

            -- the loader
            ld_v1 <= '0';
            if s_av(7) = '1' and s_av(6) = '0' then
                ld_on <= '1';
                ld_g  <= (others => '0');
                ld_p  <= '0';
                u_run <= '0';
            end if;
            if ld_on = '1' then
                ld_v1 <= '1';
                ld_g1 <= ld_g;
                ld_p1 <= ld_p;
                ld_p  <= not ld_p;
                if ld_p = '1' then
                    if ld_g = 9 then
                        ld_on <= '0';
                    else
                        ld_g <= ld_g + 1;
                    end if;
                end if;
            end if;
            ld_v2 <= ld_v1;
            ld_g2 <= ld_g1;
            ld_p2 <= ld_p1;
            if ld_v2 = '1' and ld_g2 = 9 and ld_p2 = '1' then
                u_run <= '1';
                e_yc  <= e_yn;
            end if;

            if ld_on = '1' then
                s_sra <= "011" & ld_p & ld_g;
            else
                s_sra <= '0' & sc_g & sc_c(2 downto 0);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The place across, e_g: it runs three pixels ahead of the pixel at t5 (it starts with the picture's left edge three clocks before the first
    -- pixel is there), because a unit's step takes four clocks. Outside the line it stands at the left edge, so that the units pass what lies
    -- left of the picture.
    -- The ten units. u_e = the place of the unit's next window edge, u_m its copy. When the place across has reached an edge, the unit that is
    -- highest goes through four steps that all units share: chosen (ev1), its numbers (ev2), the next copy and how far the edge moves (ev3: by the
    -- step, or by the window's width where the last copy of the line is to be closed; to the left: where the first one is), written back. Two
    -- units at one pixel: the lower one a pixel later. u_st = the trail has begun on this line, u_en = it is over, u_uw = the copy shows from its
    -- own right edge backwards (else from the next copy's left edge).
    -- Then, t7: the trail on top (the highest that is in a window) with its edge, copy, step and width.
    ---------------------------------------------------------------------------
    p_unt : process(clk)
        variable v_fire, v_oh, v_ins : std_logic_vector(9 downto 0);
        variable v_hi   : std_logic;
        variable v_e, v_be, v_gu : unsigned(12 downto 0);
        variable v_m, v_ml, v_mn, v_bm : unsigned(4 downto 0);
        variable v_dx   : unsigned(6 downto 0);
        variable v_wc   : unsigned(2 downto 0);
        variable v_st, v_dir, v_uw, v_usew, v_lde, v_ldm, v_evw : std_logic;
        variable v_g    : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            if (g_avr = '1' and g_arm = '1' and (g_ph xor g_par) = '0') or (g_rsr(0) = '1' and g_sel = '1') then
                e_run <= '1';
            elsif s_av(6) = '1' and s_av(5) = '0' then
                e_run <= '0';
            end if;
            if e_run = '1' then
                e_g <= e_g + signed(resize(e_dg, 24));
            else
                e_g <= e_g0 & x"00";
            end if;

            -- chosen
            v_gu := unsigned((not e_g(23)) & e_g(23 downto 12));
            v_hi := '0';
            for i in 9 downto 0 loop
                v_fire(i) := u_run and not u_en(i) and not u_busy(i) and not f_b(v_gu < (not u_e(i)));
                v_oh(i)   := v_fire(i) and not v_hi;
                v_hi      := v_hi or v_fire(i);
            end loop;
            ev1_oh <= v_oh;

            -- its numbers
            v_e   := (others => '0');
            v_m   := (others => '0');
            v_ml  := (others => '0');
            v_dx  := (others => '0');
            v_wc  := (others => '0');
            v_st  := '0';
            v_dir := '0';
            for i in 0 to 9 loop
                v_e   := v_e or (u_e(i) and (12 downto 0 => ev1_oh(i)));
                v_m   := v_m or (u_m(i) and (4 downto 0 => ev1_oh(i)));
                v_ml  := v_ml or (u_ml(i) and (4 downto 0 => ev1_oh(i)));
                v_dx  := v_dx or (u_dx(i) and (6 downto 0 => ev1_oh(i)));
                v_wc  := v_wc or (u_wc(i) and (2 downto 0 => ev1_oh(i)));
                v_st  := v_st or (u_st(i) and ev1_oh(i));
                v_dir := v_dir or (u_dir(i) and ev1_oh(i));
            end loop;
            ev2_e   <= v_e;
            ev2_m   <= v_m;
            ev2_ml  <= v_ml;
            ev2_dx  <= v_dx;
            ev2_wc  <= v_wc;
            ev2_st  <= v_st;
            ev2_dir <= v_dir;
            ev2_oh  <= ev1_oh;

            -- the next copy, and how far the edge moves
            v_mn := ev2_m + (ev2_dir & ev2_dir & ev2_dir & ev2_dir & '1');   -- to the left the copies' numbers fall (one sum)
            if ev2_dir = '1' then
                v_usew := not ev2_st;
            else
                v_usew := f_b(v_mn = ev2_ml);
            end if;
            ev3_m   <= v_mn;
            ev3_fin <= ev2_st and f_b(ev2_m = ev2_ml);
            ev3_uw  <= ev2_dir or f_b(v_mn = ev2_ml);
            if v_usew = '1' then
                ev3_step <= f_ww(ev2_wc);
            else
                ev3_step <= resize(ev2_dx, 10);
            end if;
            ev3_e   <= ev2_e;
            ev3_oh  <= ev2_oh;

            -- written back; the loader's two notes go the same way and come first
            v_lde := ld_v2 and not ld_p2;
            v_ldm := ld_v2 and ld_p2;
            if v_lde = '1' then
                v_be := unsigned(s_scq(12 downto 0));
            else
                v_be := ev3_e - resize(ev3_step, 13);
            end if;
            if v_ldm = '1' then
                v_bm := unsigned(s_scq(4 downto 0));
            else
                v_bm := ev3_m;
            end if;
            for i in 0 to 9 loop
                v_evw := ev3_oh(i) and not ld_v2;
                if v_oh(i) = '1' then
                    u_busy(i) <= '1';
                end if;
                if v_evw = '1' then
                    u_busy(i) <= '0';
                    if ev3_fin = '1' then
                        u_en(i) <= '1';
                    else
                        u_st(i) <= '1';
                        u_uw(i) <= ev3_uw;
                    end if;
                end if;
                if (v_evw = '1' and ev3_fin = '0') or (v_lde = '1' and ld_g2 = i) then
                    u_e(i) <= v_be;
                end if;
                if (v_evw = '1' and ev3_fin = '0') or (v_ldm = '1' and ld_g2 = i) then
                    u_m(i) <= v_bm;
                end if;
                if v_ldm = '1' and ld_g2 = i then
                    u_ml(i)   <= unsigned(s_scq(9 downto 5));
                    u_st(i)   <= s_scq(10);
                    u_en(i)   <= not s_scq(11);
                    u_uw(i)   <= u_dir(i);
                    u_busy(i) <= '0';
                end if;
                if sc_on = '1' and sc_rdy = '1' and sc_c = 11 and sc_g = i then
                    u_dx(i)  <= sc_dx;
                    u_wc(i)  <= sc_wc;
                    u_dir(i) <= sc_dir;
                end if;
            end loop;

            -- which trail is on top (the highest that is in a window), from the units' flags as they will be after this clock: so the choice
            -- stands in flip-flops beside the numbers it picks from
            v_hi := '0';
            for i in 9 downto 0 loop
                v_evw    := ev3_oh(i) and not ld_v2;
                v_ins(i) := (u_st(i) or (v_evw and not ev3_fin)) and not (u_en(i) or (v_evw and ev3_fin));
                t_oh(i)  <= v_ins(i) and not v_hi;
                v_hi     := v_hi or v_ins(i);
            end loop;
            t_anyp <= v_hi;

            -- t7
            v_e  := (others => '0');
            v_m  := (others => '0');
            v_g  := (others => '0');
            v_dx := (others => '0');
            v_wc := (others => '0');
            v_uw := '0';
            for i in 9 downto 0 loop
                v_e      := v_e or (u_e(i) and (12 downto 0 => t_oh(i)));
                v_m      := v_m or (u_m(i) and (4 downto 0 => t_oh(i)));
                v_g      := v_g or (to_unsigned(i, 4) and (3 downto 0 => t_oh(i)));
                v_dx     := v_dx or (u_dx(i) and (6 downto 0 => t_oh(i)));
                v_wc     := v_wc or (u_wc(i) and (2 downto 0 => t_oh(i)));
                v_uw     := v_uw or (u_uw(i) and t_oh(i));
            end loop;
            t_any <= t_anyp;
            t_e   <= signed(v_e(12) & not v_e(11 downto 0));
            t_m   <= v_m;
            t_g   <= v_g;
            t_dx  <= v_dx;
            t_wc  <= v_wc;
            t_uw  <= v_uw;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The pixel in its window. t9: xo = its place from the window's left edge (eighths); t11: a11_yi = from its top; then from the right (xr), the
    -- bottom (yb), the middle (cx). t13: which parts of the window it is in. t14: its colour's number, and the sentence that may cover it with where
    -- that starts.
    ---------------------------------------------------------------------------
    p_win : process(clk)
        variable v_x   : signed(16 downto 0);
        variable v_g4  : signed(23 downto 0);
        variable v_xo  : signed(13 downto 0);
        variable v_w   : unsigned(9 downto 0);
        variable v_yo  : signed(12 downto 0);
        variable v_f   : unsigned(5 downto 0);
        variable v_f5  : unsigned(8 downto 0);
        variable v_h3  : unsigned(11 downto 0);
        variable v_bq  : unsigned(9 downto 0);
        variable v_ax, v_ay : unsigned(9 downto 0);
        variable v_d1, v_d2 : signed(6 downto 0);
        variable v_pi  : unsigned(5 downto 0);
        variable v_ix  : unsigned(5 downto 0);
        variable v_cam, v_ton, v_bold, v_wh, v_but, v_bd, v_bl : std_logic;
        variable v_s   : unsigned(3 downto 0);
        variable v_tax, v_tbx, v_tay, v_tby : signed(10 downto 0);
        variable v_c1, v_c2 : signed(6 downto 0);
    begin
        if rising_edge(clk) then
            -- the pixel's place across for t7: e_g is four pixels ahead of it there
            v_g4  := e_g - signed(resize(e_dg & "00", 24));
            g6    <= v_g4(23 downto 9);

            -- t8: from the next edge; the window's width or the step; where the copy's top is kept
            v_x   := resize(g6, 17) - shift_left(resize(t_e, 17), 3);
            x_d   <= v_x(13 downto 0);
            x_any <= t_any;
            x_g   <= t_g;
            x_m   <= t_m;
            x_wc  <= t_wc;
            if t_uw = '1' then
                x_inc <= f_ww(t_wc);
            else
                x_inc <= resize(t_dx, 10);
            end if;
            y_ad  <= f_g25(t_g) + t_m;

            -- t9: from the window's left edge
            v_xo   := x_d + signed(resize(x_inc & "000", 14));
            xo     <= unsigned(v_xo(12 downto 0));
            x9_any <= x_any;
            x9_g   <= x_g;
            x9_m   <= x_m;
            x9_wc  <= x_wc;
            x9_h   <= f_wh(x_wc);

            -- t10
            y_w     <= s_yq;
            v_w     := f_ww(x9_wc);
            a10_xi  <= xo(12 downto 3);
            a10_xf  <= xo(2 downto 0);
            a10_xr  <= v_w - xo(12 downto 3);
            a10_cx  <= f_s(xo(12 downto 3)) - f_s('0' & v_w(9 downto 1));
            a10_h   <= x9_h;
            a10_any <= x9_any;
            a10_g   <= x9_g;
            a10_big <= f_b(x9_wc = 6);
            a10_act <= f_b(x9_g = e_ag and x9_m = e_am);

            -- t11: from the window's top; the bar's lit blocks
            v_yo     := e_yc(22 downto 10) - signed(y_w(15 downto 3));
            a11_yi   <= unsigned(v_yo(9 downto 0));
            a11_knd  <= y_w(2 downto 0);
            a11_xi   <= a10_xi;
            a11_xf   <= a10_xf;
            a11_xr   <= a10_xr;
            a11_cx   <= a10_cx;
            a11_h    <= a10_h;
            a11_any  <= a10_any;
            a11_big  <= a10_big;
            a11_act  <= a10_act;
            a11_ttl  <= f_g3(a10_g);
            v_f      := s_fc(8 downto 3) + f_g24(a10_g);
            v_f5     := resize(v_f & "00", 9) + v_f;
            a11_fill <= v_f5(8 downto 3);

            -- t12
            a_xi   <= a11_xi;
            a_xf   <= a11_xf;
            a_xr   <= a11_xr;
            a_cx   <= a11_cx;
            a_yi   <= a11_yi;
            a_yb   <= a11_h - a11_yi;
            a_knd  <= a11_knd;
            a_big  <= a11_big;
            a_any  <= a11_any;
            a_act  <= a11_act;
            a_ttl  <= a11_ttl;
            a_fill <= a11_fill;
            a_mx   <= signed('0' & a11_xi) - 56;
            a_my   <= signed('0' & a11_yi) - 102;

            -- t13: the window's parts
            fl_dk  <= f_lt(a_xr, 4) or f_lt(a_yb, 4);
            fl_lt  <= f_lt(a_xi, 3) or f_lt(a_yi, 3);
            fl_tb  <= not f_lt(a_xi, 5) and not f_lt(a_xr, 6) and not f_lt(a_yi, 5) and f_lt(a_yi, 38);
            fl_cl  <= not f_lt(a_xr, 12) and f_lt(a_xr, 37) and not f_lt(a_yi, 9) and f_lt(a_yi, 32);
            v_bq   := 36 - a_xr;
            fl_bx  <= v_bq(4 downto 0);
            v_bq   := a_yi - 9;
            fl_by  <= v_bq(4 downto 0);
            fl_in  <= not f_lt(a_xi, 8) and not f_lt(a_xr, 9) and not f_lt(a_yi, 44) and not f_lt(a_yb, 9);
            fl_bb  <= not f_lt(a_xi, 26) and not f_lt(a_xr, 27) and not f_lt(a_yi, 108) and f_lt(a_yi, 144);
            v_bq   := a_xi - 26;
            fl_bk  <= f_b(v_bq(3 downto 2) /= "11" and v_bq(9 downto 4) < a_fill) and not f_lt(a_yi, 112) and f_lt(a_yi, 140);
            fl_ry  <= not f_lt(a_yb, 25) and f_lt(a_yb, 69);
            fl_rd  <= f_lt(a_yb, 28);
            fl_rl  <= not f_lt(a_yb, 66);
            fl_b2  <= not f_lt(a_xr, 31) and f_lt(a_xr, 149);
            fl_b2d <= f_lt(a_xr, 34);
            fl_b2l <= not f_lt(a_xr, 146);
            fl_bl  <= not f_lts(a_cx, -130) and f_lts(a_cx, -12);
            fl_bld <= not f_lts(a_cx, -15);
            fl_bll <= f_lts(a_cx, -127);
            fl_br  <= not f_lts(a_cx, 14) and f_lts(a_cx, 132);
            fl_brd <= not f_lts(a_cx, 129);
            fl_brl <= f_lts(a_cx, 17);
            fl_y102 <= not f_lt(a_yi, 102);
            -- the red disc: the squares of the two distances from its middle; its white cross
            if a_mx(10) = '1' then v_ax := unsigned(not a_mx(9 downto 0)); else v_ax := unsigned(a_mx(9 downto 0)); end if;
            if a_my(10) = '1' then v_ay := unsigned(not a_my(9 downto 0)); else v_ay := unsigned(a_my(9 downto 0)); end if;
            fl_dsc <= f_b(v_ax(9 downto 5) = 0 and v_ay(9 downto 5) = 0 and v_ax(4 downto 0) < f_hw(v_ay(4 downto 0)));
            v_d1   := resize(a_mx(5 downto 0), 7) - resize(a_my(5 downto 0), 7);
            v_d2   := resize(a_mx(5 downto 0), 7) + resize(a_my(5 downto 0), 7);
            fl_mc  <= ((not f_lts(v_d1, -5) and f_lts(v_d1, 6)) or (not f_lts(v_d2, -5) and f_lts(v_d2, 6))) and f_lt(v_ax, 15) and f_lt(v_ay, 15);
            -- the title bar's step: across (Systems 1 and 3), by the line (System 2)
            v_h3   := resize(a_xi & '0', 12) + a_xi;
            if s_sk = "01" then
                fl_h <= f_tg(a_yi(5 downto 0));
            elsif a_big = '1' then
                fl_h <= a_xi(9 downto 5);
            elsif v_h3(11) = '1' then
                fl_h <= (others => '1');
            else
                fl_h <= v_h3(10 downto 6);
            end if;
            fl_xi  <= a_xi;
            fl_xf  <= a_xf;
            fl_xr  <= a_xr;
            fl_cx  <= a_cx;
            fl_yi  <= a_yi;
            fl_yb  <= a_yb;
            fl_knd <= a_knd;
            fl_big <= a_big;
            fl_any <= a_any;
            fl_act <= a_act;
            fl_ttl <= a_ttl;
            if s_av(13) = '0' then
                s_dit <= l_lp;
            else
                s_dit <= not s_dit;
            end if;

            -- t14: the colour's number (frame 32 .. 34, title 0 .. 31, close 35, 36, bar 37, 38, button 39 .. 41, disc 42, 43); the sentence
            v_pi := to_unsigned(32, 6);
            if fl_dk = '1' then
                v_pi := to_unsigned(34, 6);
            elsif fl_lt = '1' then
                v_pi := to_unsigned(33, 6);
            end if;
            v_cam  := '0';
            v_ton  := '0';
            v_bold := '0';
            v_wh   := '0';
            v_s    := "0000";
            v_tax  := signed('0' & fl_xi);
            v_tbx  := to_signed(-14, 11);
            v_tay  := signed('0' & fl_yi);
            v_tby  := to_signed(-11, 11);
            v_but  := '0';
            v_bd   := fl_rd;
            v_bl   := fl_rl;
            if fl_tb = '1' then
                v_ix := resize(fl_h, 6) + ("00000" & s_dit);
                if v_ix(5) = '1' then
                    v_ix := to_unsigned(31, 6);
                end if;
                v_pi   := '0' & (not fl_act) & v_ix(4 downto 1);
                v_ton  := '1';
                v_bold := '1';
                v_wh   := '1';
                v_s    := "00" & fl_ttl;
                if fl_cl = '1' then
                    v_ton := '0';
                    v_pi  := to_unsigned(35, 6);
                    v_c1  := resize(f_s(fl_bx), 7) - resize(f_s(fl_by), 7) - 1;
                    v_c2  := resize(f_s(fl_bx), 7) + resize(f_s(fl_by), 7) - 24;
                    if (not f_lt(fl_bx, 7) and f_lt(fl_bx, 19) and ((not f_lts(v_c1, -1) and f_lts(v_c1, 2)) or (not f_lts(v_c2, -1) and f_lts(v_c2, 2)))) = '1' then
                        v_pi := to_unsigned(36, 6);
                    end if;
                end if;
            elsif fl_in = '1' then
                if fl_big = '1' or fl_knd = "000" or fl_knd = "011" then
                    v_cam := '1';
                elsif fl_knd = "010" then
                    v_ton := '1';
                    v_s   := "0010";
                    v_tbx := to_signed(-26, 11);
                    v_tby := to_signed(-64, 11);
                    if fl_bb = '1' then
                        v_ton := '0';
                        v_pi  := to_unsigned(37, 6);
                        if fl_bk = '1' then
                            v_pi := to_unsigned(38, 6);
                        end if;
                    end if;
                    if fl_b2 = '1' and fl_ry = '1' then
                        v_but := '1';
                        v_bd  := fl_rd or fl_b2d;
                        v_bl  := fl_rl or fl_b2l;
                        v_s   := "1000";
                        v_tax := signed(not ('0' & fl_xr));
                        v_tbx := to_signed(126, 11);
                    end if;
                else
                    if fl_dsc = '1' then
                        v_pi := to_unsigned(42, 6);
                        if fl_mc = '1' then
                            v_pi := to_unsigned(43, 6);
                        end if;
                    end if;
                    v_ton := '1';
                    v_tbx := to_signed(-106, 11);
                    if fl_knd = "001" then
                        v_s   := "0011";
                        v_tby := to_signed(-90, 11);
                    elsif fl_y102 = '0' then
                        v_s   := "0100";
                        v_tby := to_signed(-78, 11);
                    else
                        v_s   := "0101";
                        v_tby := to_signed(-102, 11);
                    end if;
                    if (fl_bl = '1' or fl_br = '1') and fl_ry = '1' then
                        v_but := '1';
                        v_bd  := fl_rd or (fl_bl and fl_bld) or (fl_br and fl_brd);
                        v_bl  := fl_rl or (fl_bl and fl_bll) or (fl_br and fl_brl);
                        v_s   := "011" & fl_knd(2);
                        v_tax := fl_cx;
                        v_tbx := to_signed(83, 11);
                    end if;
                end if;
                if v_but = '1' then
                    v_pi := to_unsigned(39, 6);
                    if v_bd = '1' then
                        v_pi := to_unsigned(41, 6);
                    elsif v_bl = '1' then
                        v_pi := to_unsigned(40, 6);
                    end if;
                    v_ton  := '1';
                    v_bold := '1';
                    v_tay  := signed(not ('0' & fl_yb));
                    v_tby  := to_signed(58, 11);
                end if;
            end if;
            h_pi   <= v_pi;
            h_cam  <= v_cam and fl_any;
            h_any  <= fl_any;
            h_ton  <= v_ton and fl_any;
            h_bold <= v_bold;
            h_wh   <= v_wh;
            h_s    <= v_s;
            h_ax   <= v_tax;
            h_bx   <= v_tbx;
            h_ay   <= v_tay;
            h_by   <= v_tby;
            h_xf   <= fl_xf;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Letters. A sign is 8 x 16 dots; a dot is 1.5 window units (the blue screen: 3 units of the picture). t15: the pixel's place in the sentence,
    -- in window units; t17: in quarters of a dot (x .664 by two shift-adds, then / 2: the letters come out .4 % narrow), and the sentence's sign is
    -- asked for; t19: the sign's row and the row under it; t21: the rows, bold = every dot once more to its right; t22: the two dots either side of
    -- the pixel in each row, by the quarter; t23: the two rows by the quarter, or the stronger one where a line is more than a dot high.
    ---------------------------------------------------------------------------
    p_txt : process(clk)
        variable v_v  : unsigned(12 downto 0);
        variable v_fy : unsigned(5 downto 0);
        variable v_s2 : unsigned(14 downto 0);
        variable v_q  : unsigned(12 downto 0);
        variable v_b  : unsigned(8 downto 0);
        variable v_r0, v_r1 : std_logic_vector(7 downto 0);
        variable v_d0, v_e0, v_d1, v_e1 : std_logic;
        variable v_h  : unsigned(2 downto 0);
        variable v_a  : unsigned(4 downto 0);
        variable v_x0, v_x1 : std_logic_vector(8 downto 0);
    begin
        if rising_edge(clk) then
            -- the blue screen's letters start 150 units in: half units, for the pixel at t15
            if s_av(15) = '0' then
                b_x <= to_signed(-300, 14);
            else
                b_x <= b_x + signed(resize(s_vstep, 14));
            end if;

            -- t15
            n_tx   <= h_ax + h_bx;
            n_ty   <= h_ay + h_by;
            n_xf   <= h_xf;
            n_ton  <= h_ton;
            n_bold <= h_bold;
            n_wh   <= h_wh;
            n_s    <= h_s;

            -- t16
            if s_blue = '1' then
                v_v    := unsigned(b_x(12 downto 0));
                z_on   <= not b_x(13) and not l_br(7) and f_lt(unsigned(l_br(6 downto 0)), 48) and (not l_br(5) or s_fc(5));
                z_r    <= unsigned(l_br(3 downto 0));
                z_f    <= l_bf;
                z_s    <= to_unsigned(9, 4) + unsigned(l_br(5 downto 4));
                z_bold <= '0';
                z_wh   <= '1';
                z_rm   <= s_one;
            else
                v_v    := '0' & unsigned(n_tx(8 downto 0)) & n_xf;
                v_fy   := f_fy(unsigned(n_ty(4 downto 0)));
                z_on   <= n_ton and f_b(n_tx(10 downto 9) = "00") and not n_ty(10) and f_lt(unsigned(n_ty(9 downto 0)), 24);
                z_r    <= v_fy(5 downto 2);
                z_f    <= v_fy(1 downto 0);
                z_s    <= n_s;
                z_bold <= n_bold;
                z_wh   <= n_wh;
                z_rm   <= e_wmax;
            end if;
            z_s1   <= resize(v_v, 14) + v_v(12 downto 2);
            z_blue <= s_blue;

            -- t17
            v_s2 := resize(z_s1, 15) + z_s1(13 downto 4);
            if z_blue = '1' then
                v_q := v_s2(13 downto 1);
            else
                v_q := v_s2(14 downto 2);
            end if;
            case to_integer(z_s) is
                when 9      => v_b := "101000000";
                when 10     => v_b := "110000000";
                when 11     => v_b := "110100000";
                when others => v_b := z_s & "00000";
            end case;
            s_sta    <= v_b or ("000" & v_q(10 downto 5));
            q17_on   <= f_b(z_on = '1' and v_q(12 downto 11) = "00" and (v_q(10) = '0' or z_s = 9));
            q17_col  <= v_q(4 downto 2);
            q17_fx   <= v_q(1 downto 0);
            q17_r    <= z_r;
            q17_f    <= z_f;
            q17_bold <= z_bold;
            q17_wh   <= z_wh;
            q17_rm   <= z_rm;

            -- t18: the sign is in s_stq
            s_stq    <= r_st(to_integer(s_sta));
            q18_on   <= q17_on;
            q18_col  <= q17_col;
            q18_fx   <= q17_fx;
            q18_r    <= q17_r;
            q18_f    <= q17_f;
            q18_bold <= q17_bold;
            q18_wh   <= q17_wh;
            q18_rm   <= q17_rm;

            -- t19
            f_ad     <= unsigned(s_stq(4 downto 0)) & q18_r;
            q19_sp   <= s_stq(5) & s_stq(1 downto 0);
            q19_r    <= q18_r;
            q19_on   <= q18_on;
            q19_col  <= q18_col;
            q19_fx   <= q18_fx;
            q19_f    <= q18_f;
            q19_bold <= q18_bold;
            q19_wh   <= q18_wh;
            q19_rm   <= q18_rm;

            -- t20: the rows are in s_fnq
            s_fnq    <= r_fn(to_integer(f_ad));
            q20_sp   <= q19_sp;
            q20_r    <= q19_r;
            q20_on   <= q19_on;
            q20_col  <= q19_col;
            q20_fx   <= q19_fx;
            q20_f    <= q19_f;
            q20_bold <= q19_bold;
            q20_wh   <= q19_wh;
            q20_rm   <= q19_rm;

            -- t21
            if q20_sp(2) = '0' then
                v_r0 := s_fnq(15 downto 8);
                v_r1 := s_fnq(7 downto 0);
            else
                v_r0 := f_rule(q20_sp(1 downto 0), '0' & q20_r);
                v_r1 := f_rule(q20_sp(1 downto 0), ('0' & q20_r) + 1);
            end if;
            if q20_bold = '1' then
                v_r0 := v_r0 or ('0' & v_r0(7 downto 1));
                v_r1 := v_r1 or ('0' & v_r1(7 downto 1));
            end if;
            r21_0   <= v_r0;
            r21_1   <= v_r1;
            q21_on  <= q20_on;
            q21_col <= q20_col;
            q21_fx  <= q20_fx;
            q21_f   <= q20_f;
            q21_wh  <= q20_wh;
            q21_rm  <= q20_rm;

            -- t22
            v_x0 := r21_0 & '0';
            v_x1 := r21_1 & '0';
            v_d0 := v_x0(8 - to_integer(q21_col));
            v_e0 := v_x0(7 - to_integer(q21_col));
            v_d1 := v_x1(8 - to_integer(q21_col));
            v_e1 := v_x1(7 - to_integer(q21_col));
            v_h := "000";
            if v_d0 = '1' then v_h := "100" - ('0' & q21_fx); end if;
            if v_e0 = '1' then v_h := v_h + q21_fx; end if;
            q22_h0 <= v_h;
            v_h := "000";
            if v_d1 = '1' then v_h := "100" - ('0' & q21_fx); end if;
            if v_e1 = '1' then v_h := v_h + q21_fx; end if;
            q22_h1 <= v_h;
            q22_on <= q21_on;
            q22_f  <= q21_f;
            q22_wh <= q21_wh;
            q22_rm <= q21_rm;

            -- t23
            if q22_rm = '1' then
                if q22_h1 > q22_h0 then
                    v_a := q22_h1 & "00";
                else
                    v_a := q22_h0 & "00";
                end if;
            else
                case q22_f is
                    when "00"   => v_a := q22_h0 & "00";
                    when "01"   => v_a := resize(q22_h0 & '0', 5) + q22_h0 + q22_h1;
                    when "10"   => v_a := resize(q22_h0 & '0', 5) + (q22_h1 & '0');
                    when others => v_a := resize(q22_h1 & '0', 5) + q22_h1 + q22_h0;
                end case;
            end if;
            if q22_on = '0' then
                v_a := (others => '0');
            end if;
            m_al   <= v_a(4 downto 1);
            q23_wh <= q22_wh;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Camera strength K6: the light goes towards mid grey, light + (502 - light) (64 - K6) / 64, the colour towards none. Where the window shows
    -- the picture in squares, the square goes in instead of the pixel (t21 light, t22 colour).
    ---------------------------------------------------------------------------
    p_cam : process(clk)
        variable v_y : signed(14 downto 0);
        variable v_c : signed(12 downto 0);
        variable v_d : unsigned(9 downto 0);
        variable v_s : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_cf <= to_unsigned(16, 5) - s_nc;
            -- t21
            l0_y  <= unsigned(s_lvq(12 downto 3));
            l0_av <= s_lvq(2);
            l1_av <= l0_av;
            -- t22: the colour comes as Cb and Cr in turn, and a pixel ahead of the light: so a pixel has its own Cb or Cr and its neighbour's other
            -- one, the line's first pixel too. What comes from outside the line is not taken (l1_av)
            l1_y  <= l0_y;
            l1_d  <= to_signed(502, 11) - f_s(l0_y);
            c22_p <= s_lcq(0);
            c22_c <= signed(s_lcq(9 downto 1));
            -- t23
            l2_y  <= l1_y;
            l2_pa <= f_mul(l1_d, s_nc(1 downto 0));
            l2_pb <= f_mul(l1_d, s_nc(3 downto 2));
            c23_a <= f_mul(c22_c, s_cf(1 downto 0));
            c23_b <= f_mul(c22_c, s_cf(3 downto 2));
            c23_c <= c22_c;
            c23_p <= c22_p;
            -- t24 = C_P
            v_y := resize(l2_pa, 15) + shift_left(resize(l2_pb, 15), 2);
            if s_nc(4) = '1' then
                l_y <= to_unsigned(502, 10);
            else
                l_y <= unsigned(signed(l2_y) + v_y(13 downto 4));
            end if;
            v_c := resize(c23_a, 13) + shift_left(resize(c23_b, 13), 2);
            if s_cf(4) = '1' then
                v_c := resize(c23_c, 12) & '0';
            else
                v_c := shift_right(v_c, 3);
            end if;
            if l1_av = '1' then
                if c23_p = '0' then
                    c24_u <= v_c(9 downto 0);
                else
                    c24_v <= v_c(9 downto 0);
                end if;
            end if;
            -- t25: black 64 .. white 940 -> 0 .. 703, the scale the output takes
            if f_lt(l_y, 64) = '1' then
                v_d := (others => '0');
            else
                v_d := l_y - 64;
            end if;
            v_s := v_d - v_d(9 downto 3) - v_d(9 downto 4);
            if f_lt(v_s, 704) = '0' then
                c25_y <= to_unsigned(703, 10);
            else
                c25_y <= v_s;
            end if;
            c25_u <= c24_u;
            c25_v <= c24_v;
            -- t26
            c26_y <= c25_y;
            c26_u <= c25_u;
            c26_v <= c25_v;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Colours. t22: the number for the table: the blue screen's dots (and its darker band), else the window's part, else the desk top's dots.
    -- t24: light and colour from the table; t25, t26: the letters over them (light towards white or the System's ink, colour towards none);
    -- t27: or the live picture; t28: Grey, Negative.
    ---------------------------------------------------------------------------
    p_fin : process(clk)
        variable v_dot : std_logic;
        variable v_tg  : unsigned(9 downto 0);
        variable v_dy  : signed(10 downto 0);
        variable v_na  : unsigned(3 downto 0);
        variable v_yy  : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            i_pi(15) <= h_pi;
            for i in 16 to 21 loop
                i_pi(i) <= i_pi(i - 1);
            end loop;
            i_any <= i_any(20 downto 15) & h_any;
            i_cam <= i_cam(20 downto 15) & h_cam;

            -- t22
            case s_cw is
                when "110"  => v_dot := d_sh(8);
                when "100"  => v_dot := d_sh(10);
                when others => v_dot := d_sh(11);
            end case;
            if s_blue = '1' then
                s_pa <= "11" & "1011" & l_band & v_dot;
                m_cam(22) <= '0';
            elsif i_any(21) = '1' then
                s_pa <= unsigned(s_sk) & i_pi(21);
                m_cam(22) <= i_cam(21);
            else
                s_pa <= unsigned(s_sk) & "10110" & v_dot;
                m_cam(22) <= s_sw(0);
            end if;
            m_cam(26 downto 23) <= m_cam(25 downto 22);

            -- t23, t24
            s_plq  <= r_pl(to_integer(s_pa));
            p24_y  <= unsigned(s_plq(15 downto 10));
            p24_u  <= signed(s_plq(9 downto 5));
            p24_v  <= signed(s_plq(4 downto 0));
            m24_al <= m_al;
            q24_wh <= q23_wh;

            -- t25
            if q24_wh = '1' then
                v_tg := to_unsigned(703, 10);
            elsif s_sk = "10" then
                v_tg := to_unsigned(646, 10);
            else
                v_tg := to_unsigned(28, 10);
            end if;
            v_dy   := f_s(v_tg) - f_s(p24_y & "0000");
            m25_y  <= f_mul(v_dy, m24_al);
            m25_y0 <= p24_y & "0000";
            v_na   := to_unsigned(8, 4) - m24_al;
            m25_u  <= f_mul(p24_u, v_na);
            m25_v  <= f_mul(p24_v, v_na);

            -- t26
            v_yy   := resize(f_s(m25_y0), 16) + shift_right(resize(m25_y, 16), 3);
            m26_y  <= unsigned(v_yy(9 downto 0));
            m26_u  <= m25_u(7 downto 0) & "00";
            m26_v  <= m25_v(7 downto 0) & "00";

            -- t27
            if m_cam(26) = '1' then
                m27_y <= c26_y;
                m27_u <= c26_u;
                m27_v <= c26_v;
            else
                m27_y <= m26_y;
                m27_u <= m26_u;
                m27_v <= m26_v;
            end if;

            -- t28 = C_E
            if s_sw(3) = '1' then
                s_ey <= to_unsigned(703, 10) - m27_y;
            else
                s_ey <= m27_y;
            end if;
            if s_sw(2) = '1' then
                s_eu <= (others => '0');
                s_ev <= (others => '0');
            elsif s_sw(3) = '1' then
                s_eu <= not m27_u;
                s_ev <= not m27_v;
            else
                s_eu <= m27_u;
                s_ev <= m27_v;
            end if;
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
                when 8      => c_in <= "000" & std_logic_vector(d_lon);
                when 9      => c_in <= "000" & std_logic_vector(d_hin);
                when 10     => c_in <= x"000" & "000" & s_sd;
                when 11     => c_in <= "000" & s_slow & (not s_slow) & "00000000000";
                when 12     => c_in <= '0' & std_logic_vector(s_vstep) & x"000";
                when 13     => c_in <= "00" & std_logic_vector(k_dl) & x"00";
                when 15     => c_in <= x"000" & "000" & s_sw(1);
                when others => c_in <= (others => '0');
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
    w_x   <= c_ow and c_ir(8) and c_ir(4);
    w_nc  <= c_ow and c_ir(8) and c_ir(2);
    w_g0  <= c_ow and c_ir(8) and c_ir(1);
    w_dgx <= c_ow and c_ir(8) and c_ir(0);
    w_yl0 <= c_ow and c_ir(7) and c_ir(4);
    w_dyw <= c_ow and c_ir(7) and c_ir(3);
    w_c1  <= c_ow and c_ir(7) and c_ir(2);
    w_c0l <= c_ow and c_ir(7) and c_ir(1);
    w_c0d <= c_ow and c_ir(7) and c_ir(0);
    w_bva <= c_ow and c_ir(6) and c_ir(2);
    w_ta  <= c_ow and c_ir(6) and c_ir(0);
    w_sw  <= c_ow and c_ir(5) and c_ir(4);
    w_fl  <= c_ow and c_ir(5) and c_ir(3);
    w_go  <= c_ow and c_ir(6) and c_ir(1);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x   = '1' then c_xr <= std_logic_vector(c_a(4 downto 0)); end if;
            if w_nc  = '1' then s_nc <= unsigned(c_a(15 downto 11)); end if;
            if w_g0  = '1' then e_g0 <= c_a(15 downto 0); end if;
            if w_dgx = '1' then e_dg <= unsigned(c_a(13 downto 0)); end if;
            if w_yl0 = '1' then e_y0 <= c_a(15 downto 0); end if;
            if w_dyw = '1' then e_dy <= unsigned(c_a(12 downto 0)); end if;
            if w_c1  = '1' then d_c1 <= unsigned(c_a(11 downto 0)); end if;
            if w_c0l = '1' then d_c0l <= c_a(14 downto 0); end if;
            if w_c0d = '1' then d_c0d <= c_a(14 downto 0); end if;
            if w_bva = '1' then d_bva <= unsigned(c_a(3 downto 0)); end if;
            if w_fl  = '1' then
                s_blue <= c_a(0);
                if f_lt(unsigned(c_a(14 downto 10)), 22) = '0' then                 -- System: K5 in thirds
                    s_sk <= "10";
                elsif f_lt(unsigned(c_a(14 downto 10)), 11) = '0' then
                    s_sk <= "01";
                else
                    s_sk <= "00";
                end if;
            end if;
            -- time goes on
            if s_fld = '1' then
                if s_slow = '1' then
                    s_fc <= s_fc + 2;
                else
                    s_fc <= s_fc + 1;
                end if;
            end if;
            if w_ta = '1' then
                c_tc <= "000";
            elsif w_sw = '1' then
                c_tc <= c_tc + 1;
            end if;
            e_wmax <= not f_lt(e_dy, 1537);                                   -- a line is more than a dot of the letters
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
                s_oy0 <= s_ey;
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
