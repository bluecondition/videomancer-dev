-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Psi
-- Author:              czartroniks
--
-- One wave of light runs down the screen, line by line, and the picture is the glass it has to pass through. Bright
-- places slow it, so it bends round them, meets itself and draws fringes; red is light travelling one way, blue the other.
--
--   lamp      in blanking, the wave of a point of light above the screen (or two) is written on the top line
--   glass     the plan, a 64 x 32 eased grid of the scene's light, read as a smooth curve along the line
--   wave      one stored line of complex numbers (12 + 12 bits), stepped twice a line by leapfrog. What is on the screen
--             is the wave as it passes: nothing is remembered from one field to the next
--   feed      the live picture lights the wave a little on every line, or takes light from it
--   shown     its brightness, or its ripples; coloured by the way it travels (a difference of two logarithms)
--
-- Two counts run side by side. "tN" = a register that holds a pixel N clocks after data_in carried it:
--   t4 input and Osc    t10 s_l (light)    t12 the plan's sums    C_E the engine's colour and light    C_LAT data_out
-- The engine has its own, in e_ce clocks from its start on each line: see ENGINE and p_walk.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture psi of program_top is

    constant C_E   : natural := 108;           -- the engine's last stage
    constant C_LAT : natural := C_E + 4;       -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)
    constant C_SAT : natural := 19;            -- colour gain in 1/8 (19 = 2.4)
    constant C_GY  : natural := 32;            -- plan rows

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

    -- acc + a x g (g signed), one add row per bit of g
    function f_mac(acc : signed; a : signed; g : signed) return signed is
        constant n : natural := a'length;
        constant m : natural := g'length;
        variable aa, ac : signed(n + 1 downto 0);
        variable gg  : signed(m - 1 downto 0);
        variable p   : signed(n + m + 1 downto 0);
    begin
        aa := resize(a, n + 2);
        ac := resize(acc, n + 2);
        gg := g;
        for k in 0 to m - 1 loop
            if gg(k) = '1' then
                if k = m - 1 then
                    ac := ac - aa;
                else
                    ac := ac + aa;
                end if;
            end if;
            p(k) := ac(0);
            ac := shift_right(ac, 1);
        end loop;
        p(n + m + 1 downto m) := ac;
        return p(n + m - 1 downto 0);
    end function;

    -- the same with g unsigned
    function f_mul_add(acc : signed; a : signed; g : unsigned) return signed is
        constant n : natural := a'length;
        constant m : natural := g'length;
        variable aa, ac : signed(n + 1 downto 0);
        variable gg  : unsigned(m - 1 downto 0);
        variable p   : signed(n + m + 1 downto 0);
    begin
        aa := resize(a, n + 2);
        ac := resize(acc, n + 2);
        gg := g;
        for k in 0 to m - 1 loop
            if gg(k) = '1' then
                ac := ac + aa;
            end if;
            p(k) := ac(0);
            ac := shift_right(ac, 1);
        end loop;
        p(n + m + 1 downto m) := ac;
        return p(n + m - 1 downto 0);
    end function;

    -- all unsigned: a x g, and acc + a x g
    function f_mulu(a : unsigned; g : unsigned) return unsigned is
        variable p : signed(a'length + g'length downto 0);
    begin
        p := f_mul(signed('0' & a), g);
        return unsigned(p(a'length + g'length - 1 downto 0));
    end function;

    function f_macu(acc : unsigned; a : unsigned; g : unsigned) return unsigned is
        variable p : signed(a'length + g'length downto 0);
    begin
        p := f_mul_add(signed('0' & acc), signed('0' & a), g);
        return unsigned(p(a'length + g'length - 1 downto 0));
    end function;

    -- the top n bits
    function f_hi(a : signed; n : natural) return signed is
        variable v : signed(a'length - 1 downto 0);
    begin
        v := a;
        return v(a'length - 1 downto a'length - n);
    end function;

    -- a + b + carry
    function f_addc(a, b : signed; c : std_logic) return signed is
        variable s : signed(a'length downto 0);
    begin
        s := (a & '1') + (b & c);
        return s(a'length downto 1);
    end function;

    -- a held knob follows once it is 4 or more counts away
    function f_move(k, h : unsigned(9 downto 0)) return boolean is
        variable d : signed(10 downto 0);
    begin
        d := signed(resize(k, 11)) - signed(resize(h, 11));
        return not (d(10 downto 2) = "000000000" or d(10 downto 2) = "111111111");
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_plan is array (0 to 2047) of std_logic_vector(7 downto 0);
    type t_r8   is array (0 to 511)  of std_logic_vector(7 downto 0);
    type t_r10  is array (0 to 511)  of std_logic_vector(15 downto 0);

    -- sine, a quarter turn (one lamp: 0.3; two: 0.42)
    -- log2 x 28
    -- 1 - exp(-1.1 x), and 1 - exp(-3 x^2)
    -- colours: set, way, how much; Y 6, Cb 5, Cr 5 bits
    constant C_SIN : t_r8 := (
        x"00", x"01", x"02", x"03", x"04", x"05", x"06", x"07", x"08", x"09", x"0A", x"0B", x"0C", x"0D", x"0E", x"0F",
        x"10", x"11", x"11", x"12", x"13", x"14", x"15", x"16", x"17", x"18", x"19", x"1A", x"1B", x"1C", x"1D", x"1E",
        x"1F", x"1F", x"20", x"21", x"22", x"23", x"24", x"25", x"26", x"27", x"28", x"29", x"2A", x"2A", x"2B", x"2C",
        x"2D", x"2E", x"2F", x"30", x"31", x"32", x"33", x"33", x"34", x"35", x"36", x"37", x"38", x"39", x"3A", x"3A",
        x"3B", x"3C", x"3D", x"3E", x"3F", x"40", x"41", x"41", x"42", x"43", x"44", x"45", x"46", x"47", x"47", x"48",
        x"49", x"4A", x"4B", x"4B", x"4C", x"4D", x"4E", x"4F", x"50", x"50", x"51", x"52", x"53", x"54", x"54", x"55",
        x"56", x"57", x"58", x"58", x"59", x"5A", x"5B", x"5B", x"5C", x"5D", x"5E", x"5E", x"5F", x"60", x"61", x"61",
        x"62", x"63", x"64", x"64", x"65", x"66", x"66", x"67", x"68", x"68", x"69", x"6A", x"6B", x"6B", x"6C", x"6D",
        x"6D", x"6E", x"6F", x"6F", x"70", x"71", x"71", x"72", x"72", x"73", x"74", x"74", x"75", x"76", x"76", x"77",
        x"77", x"78", x"79", x"79", x"7A", x"7A", x"7B", x"7B", x"7C", x"7D", x"7D", x"7E", x"7E", x"7F", x"7F", x"80",
        x"80", x"81", x"81", x"82", x"82", x"83", x"83", x"84", x"84", x"85", x"85", x"86", x"86", x"87", x"87", x"88",
        x"88", x"88", x"89", x"89", x"8A", x"8A", x"8B", x"8B", x"8B", x"8C", x"8C", x"8D", x"8D", x"8D", x"8E", x"8E",
        x"8E", x"8F", x"8F", x"90", x"90", x"90", x"91", x"91", x"91", x"91", x"92", x"92", x"92", x"93", x"93", x"93",
        x"94", x"94", x"94", x"94", x"95", x"95", x"95", x"95", x"95", x"96", x"96", x"96", x"96", x"97", x"97", x"97",
        x"97", x"97", x"97", x"98", x"98", x"98", x"98", x"98", x"98", x"99", x"99", x"99", x"99", x"99", x"99", x"99",
        x"99", x"99", x"99", x"9A", x"9A", x"9A", x"9A", x"9A", x"9A", x"9A", x"9A", x"9A", x"9A", x"9A", x"9A", x"9A",
        x"01", x"02", x"03", x"05", x"06", x"07", x"09", x"0A", x"0B", x"0D", x"0E", x"0F", x"10", x"12", x"13", x"14",
        x"16", x"17", x"18", x"1A", x"1B", x"1C", x"1E", x"1F", x"20", x"22", x"23", x"24", x"25", x"27", x"28", x"29",
        x"2B", x"2C", x"2D", x"2E", x"30", x"31", x"32", x"34", x"35", x"36", x"37", x"39", x"3A", x"3B", x"3D", x"3E",
        x"3F", x"40", x"42", x"43", x"44", x"45", x"47", x"48", x"49", x"4A", x"4C", x"4D", x"4E", x"4F", x"50", x"52",
        x"53", x"54", x"55", x"57", x"58", x"59", x"5A", x"5B", x"5D", x"5E", x"5F", x"60", x"61", x"62", x"64", x"65",
        x"66", x"67", x"68", x"69", x"6B", x"6C", x"6D", x"6E", x"6F", x"70", x"71", x"72", x"74", x"75", x"76", x"77",
        x"78", x"79", x"7A", x"7B", x"7C", x"7D", x"7E", x"80", x"81", x"82", x"83", x"84", x"85", x"86", x"87", x"88",
        x"89", x"8A", x"8B", x"8C", x"8D", x"8E", x"8F", x"90", x"91", x"92", x"93", x"94", x"95", x"96", x"97", x"98",
        x"98", x"99", x"9A", x"9B", x"9C", x"9D", x"9E", x"9F", x"A0", x"A1", x"A2", x"A2", x"A3", x"A4", x"A5", x"A6",
        x"A7", x"A7", x"A8", x"A9", x"AA", x"AB", x"AC", x"AC", x"AD", x"AE", x"AF", x"AF", x"B0", x"B1", x"B2", x"B2",
        x"B3", x"B4", x"B5", x"B5", x"B6", x"B7", x"B7", x"B8", x"B9", x"B9", x"BA", x"BB", x"BB", x"BC", x"BD", x"BD",
        x"BE", x"BF", x"BF", x"C0", x"C0", x"C1", x"C2", x"C2", x"C3", x"C3", x"C4", x"C4", x"C5", x"C5", x"C6", x"C6",
        x"C7", x"C7", x"C8", x"C8", x"C9", x"C9", x"CA", x"CA", x"CB", x"CB", x"CC", x"CC", x"CC", x"CD", x"CD", x"CE",
        x"CE", x"CE", x"CF", x"CF", x"CF", x"D0", x"D0", x"D0", x"D1", x"D1", x"D1", x"D2", x"D2", x"D2", x"D2", x"D3",
        x"D3", x"D3", x"D3", x"D4", x"D4", x"D4", x"D4", x"D5", x"D5", x"D5", x"D5", x"D5", x"D5", x"D6", x"D6", x"D6",
        x"D6", x"D6", x"D6", x"D6", x"D6", x"D7", x"D7", x"D7", x"D7", x"D7", x"D7", x"D7", x"D7", x"D7", x"D7", x"D7");
    constant C_LOG : t_r8 := (
        x"00", x"00", x"1C", x"2C", x"38", x"41", x"48", x"4F", x"54", x"59", x"5D", x"61", x"64", x"68", x"6B", x"6D",
        x"70", x"72", x"75", x"77", x"79", x"7B", x"7D", x"7F", x"80", x"82", x"84", x"85", x"87", x"88", x"89", x"8B",
        x"8C", x"8D", x"8E", x"90", x"91", x"92", x"93", x"94", x"95", x"96", x"97", x"98", x"99", x"9A", x"9B", x"9C",
        x"9C", x"9D", x"9E", x"9F", x"A0", x"A0", x"A1", x"A2", x"A3", x"A3", x"A4", x"A5", x"A5", x"A6", x"A7", x"A7",
        x"A8", x"A9", x"A9", x"AA", x"AA", x"AB", x"AC", x"AC", x"AD", x"AD", x"AE", x"AE", x"AF", x"AF", x"B0", x"B1",
        x"B1", x"B2", x"B2", x"B3", x"B3", x"B3", x"B4", x"B4", x"B5", x"B5", x"B6", x"B6", x"B7", x"B7", x"B8", x"B8",
        x"B8", x"B9", x"B9", x"BA", x"BA", x"BA", x"BB", x"BB", x"BC", x"BC", x"BC", x"BD", x"BD", x"BE", x"BE", x"BE",
        x"BF", x"BF", x"BF", x"C0", x"C0", x"C0", x"C1", x"C1", x"C1", x"C2", x"C2", x"C2", x"C3", x"C3", x"C3", x"C4",
        x"C4", x"C4", x"C5", x"C5", x"C5", x"C6", x"C6", x"C6", x"C6", x"C7", x"C7", x"C7", x"C8", x"C8", x"C8", x"C8",
        x"C9", x"C9", x"C9", x"CA", x"CA", x"CA", x"CA", x"CB", x"CB", x"CB", x"CB", x"CC", x"CC", x"CC", x"CD", x"CD",
        x"CD", x"CD", x"CE", x"CE", x"CE", x"CE", x"CF", x"CF", x"CF", x"CF", x"CF", x"D0", x"D0", x"D0", x"D0", x"D1",
        x"D1", x"D1", x"D1", x"D2", x"D2", x"D2", x"D2", x"D2", x"D3", x"D3", x"D3", x"D3", x"D4", x"D4", x"D4", x"D4",
        x"D4", x"D5", x"D5", x"D5", x"D5", x"D5", x"D6", x"D6", x"D6", x"D6", x"D6", x"D7", x"D7", x"D7", x"D7", x"D7",
        x"D8", x"D8", x"D8", x"D8", x"D8", x"D9", x"D9", x"D9", x"D9", x"D9", x"DA", x"DA", x"DA", x"DA", x"DA", x"DA",
        x"DB", x"DB", x"DB", x"DB", x"DB", x"DB", x"DC", x"DC", x"DC", x"DC", x"DC", x"DD", x"DD", x"DD", x"DD", x"DD",
        x"DD", x"DE", x"DE", x"DE", x"DE", x"DE", x"DE", x"DF", x"DF", x"DF", x"DF", x"DF", x"DF", x"E0", x"E0", x"E0",
        x"E0", x"E0", x"E0", x"E0", x"E1", x"E1", x"E1", x"E1", x"E1", x"E1", x"E2", x"E2", x"E2", x"E2", x"E2", x"E2",
        x"E2", x"E3", x"E3", x"E3", x"E3", x"E3", x"E3", x"E3", x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E5",
        x"E5", x"E5", x"E5", x"E5", x"E5", x"E5", x"E6", x"E6", x"E6", x"E6", x"E6", x"E6", x"E6", x"E7", x"E7", x"E7",
        x"E7", x"E7", x"E7", x"E7", x"E7", x"E8", x"E8", x"E8", x"E8", x"E8", x"E8", x"E8", x"E9", x"E9", x"E9", x"E9",
        x"E9", x"E9", x"E9", x"E9", x"EA", x"EA", x"EA", x"EA", x"EA", x"EA", x"EA", x"EA", x"EB", x"EB", x"EB", x"EB",
        x"EB", x"EB", x"EB", x"EB", x"EB", x"EC", x"EC", x"EC", x"EC", x"EC", x"EC", x"EC", x"EC", x"ED", x"ED", x"ED",
        x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"EE", x"EE", x"EE", x"EE", x"EE", x"EE", x"EE", x"EE", x"EE", x"EF",
        x"EF", x"EF", x"EF", x"EF", x"EF", x"EF", x"EF", x"EF", x"F0", x"F0", x"F0", x"F0", x"F0", x"F0", x"F0", x"F0",
        x"F0", x"F0", x"F1", x"F1", x"F1", x"F1", x"F1", x"F1", x"F1", x"F1", x"F1", x"F2", x"F2", x"F2", x"F2", x"F2",
        x"F2", x"F2", x"F2", x"F2", x"F2", x"F3", x"F3", x"F3", x"F3", x"F3", x"F3", x"F3", x"F3", x"F3", x"F3", x"F4",
        x"F4", x"F4", x"F4", x"F4", x"F4", x"F4", x"F4", x"F4", x"F4", x"F4", x"F5", x"F5", x"F5", x"F5", x"F5", x"F5",
        x"F5", x"F5", x"F5", x"F5", x"F6", x"F6", x"F6", x"F6", x"F6", x"F6", x"F6", x"F6", x"F6", x"F6", x"F6", x"F7",
        x"F7", x"F7", x"F7", x"F7", x"F7", x"F7", x"F7", x"F7", x"F7", x"F7", x"F7", x"F8", x"F8", x"F8", x"F8", x"F8",
        x"F8", x"F8", x"F8", x"F8", x"F8", x"F8", x"F9", x"F9", x"F9", x"F9", x"F9", x"F9", x"F9", x"F9", x"F9", x"F9",
        x"F9", x"F9", x"FA", x"FA", x"FA", x"FA", x"FA", x"FA", x"FA", x"FA", x"FA", x"FA", x"FA", x"FA", x"FB", x"FB",
        x"FB", x"FB", x"FB", x"FB", x"FB", x"FB", x"FB", x"FB", x"FB", x"FB", x"FC", x"FC", x"FC", x"FC", x"FC", x"FC");
    constant C_TON : t_r8 := (
        x"00", x"03", x"05", x"08", x"0A", x"0C", x"0E", x"10", x"12", x"14", x"16", x"18", x"1A", x"1C", x"1E", x"20",
        x"22", x"24", x"25", x"27", x"29", x"2B", x"2D", x"2F", x"30", x"32", x"34", x"36", x"37", x"39", x"3B", x"3C",
        x"3E", x"40", x"41", x"43", x"45", x"46", x"48", x"49", x"4B", x"4C", x"4E", x"50", x"51", x"53", x"54", x"55",
        x"57", x"58", x"5A", x"5B", x"5D", x"5E", x"5F", x"61", x"62", x"63", x"65", x"66", x"67", x"69", x"6A", x"6B",
        x"6D", x"6E", x"6F", x"70", x"71", x"73", x"74", x"75", x"76", x"77", x"79", x"7A", x"7B", x"7C", x"7D", x"7E",
        x"7F", x"80", x"82", x"83", x"84", x"85", x"86", x"87", x"88", x"89", x"8A", x"8B", x"8C", x"8D", x"8E", x"8F",
        x"90", x"91", x"92", x"93", x"93", x"94", x"95", x"96", x"97", x"98", x"99", x"9A", x"9B", x"9B", x"9C", x"9D",
        x"9E", x"9F", x"A0", x"A0", x"A1", x"A2", x"A3", x"A4", x"A4", x"A5", x"A6", x"A7", x"A8", x"A8", x"A9", x"AA",
        x"AA", x"AB", x"AC", x"AD", x"AD", x"AE", x"AF", x"AF", x"B0", x"B1", x"B1", x"B2", x"B3", x"B3", x"B4", x"B5",
        x"B5", x"B6", x"B7", x"B7", x"B8", x"B8", x"B9", x"BA", x"BA", x"BB", x"BB", x"BC", x"BD", x"BD", x"BE", x"BE",
        x"BF", x"BF", x"C0", x"C0", x"C1", x"C2", x"C2", x"C3", x"C3", x"C4", x"C4", x"C5", x"C5", x"C6", x"C6", x"C7",
        x"C7", x"C8", x"C8", x"C8", x"C9", x"C9", x"CA", x"CA", x"CB", x"CB", x"CC", x"CC", x"CD", x"CD", x"CD", x"CE",
        x"CE", x"CF", x"CF", x"CF", x"D0", x"D0", x"D1", x"D1", x"D1", x"D2", x"D2", x"D3", x"D3", x"D3", x"D4", x"D4",
        x"D5", x"D5", x"D5", x"D6", x"D6", x"D6", x"D7", x"D7", x"D7", x"D8", x"D8", x"D8", x"D9", x"D9", x"D9", x"DA",
        x"DA", x"DA", x"DB", x"DB", x"DB", x"DC", x"DC", x"DC", x"DC", x"DD", x"DD", x"DD", x"DE", x"DE", x"DE", x"DE",
        x"DF", x"DF", x"DF", x"E0", x"E0", x"E0", x"E0", x"E1", x"E1", x"E1", x"E1", x"E2", x"E2", x"E2", x"E2", x"E3",
        x"00", x"00", x"00", x"01", x"01", x"02", x"02", x"03", x"04", x"05", x"07", x"08", x"09", x"0B", x"0D", x"0E",
        x"10", x"12", x"15", x"17", x"19", x"1C", x"1E", x"21", x"23", x"26", x"29", x"2C", x"2F", x"32", x"35", x"38",
        x"3C", x"3F", x"42", x"45", x"49", x"4C", x"50", x"53", x"57", x"5A", x"5E", x"61", x"65", x"68", x"6C", x"6F",
        x"73", x"76", x"7A", x"7D", x"81", x"84", x"87", x"8B", x"8E", x"91", x"95", x"98", x"9B", x"9E", x"A1", x"A4",
        x"A7", x"AA", x"AD", x"AF", x"B2", x"B5", x"B8", x"BA", x"BD", x"BF", x"C1", x"C4", x"C6", x"C8", x"CA", x"CD",
        x"CF", x"D1", x"D2", x"D4", x"D6", x"D8", x"DA", x"DB", x"DD", x"DE", x"E0", x"E1", x"E3", x"E4", x"E5", x"E7",
        x"E8", x"E9", x"EA", x"EB", x"EC", x"ED", x"EE", x"EF", x"F0", x"F0", x"F1", x"F2", x"F3", x"F3", x"F4", x"F5",
        x"F5", x"F6", x"F6", x"F7", x"F7", x"F8", x"F8", x"F9", x"F9", x"F9", x"FA", x"FA", x"FA", x"FB", x"FB", x"FB",
        x"FB", x"FC", x"FC", x"FC", x"FC", x"FC", x"FD", x"FD", x"FD", x"FD", x"FD", x"FD", x"FD", x"FE", x"FE", x"FE",
        x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF");
    constant C_COL : t_r10 := (
        x"EBE1", x"E7E0", x"E3E0", x"E3E0", x"E000", x"E000", x"E000", x"E000", x"DC00", x"DC00", x"DC1F", x"D81F",
        x"D81F", x"D41F", x"D43F", x"D03F", x"D03E", x"CC3E", x"CC3E", x"C85E", x"C45D", x"C05D", x"BC7D", x"B87C",
        x"B47C", x"AC9B", x"A89B", x"A0BA", x"98DA", x"90D9", x"88F8", x"7D17", x"EBE1", x"E3E1", x"E3E1", x"E3E1",
        x"E3E1", x"E3E1", x"DFE1", x"DFE2", x"DFE2", x"DFE2", x"DBE2", x"DBE2", x"D7E2", x"D7E2", x"D3E3", x"D3E3",
        x"CFE3", x"CBE3", x"CBE4", x"C7E4", x"C3E4", x"BFE5", x"BBE5", x"B3E5", x"AFE6", x"A7E6", x"A3E7", x"9BE8",
        x"93E8", x"8409", x"7C0A", x"700B", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800",
        x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800",
        x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800",
        x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800",
        x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800",
        x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"C800", x"87CA", x"87CA", x"87CA", x"87CA",
        x"87CA", x"87CA", x"87CA", x"87CA", x"87CA", x"87CA", x"87CA", x"87CA", x"87CA", x"87CA", x"87CA", x"87CA",
        x"87CA", x"87CA", x"87CA", x"87CA", x"87CA", x"87CA", x"87CA", x"87CA", x"87CA", x"87CA", x"87CA", x"87CA",
        x"87CA", x"87CA", x"87CA", x"87CA", x"8CF6", x"8CF6", x"8CF6", x"8CF6", x"8CF6", x"8CF6", x"8CF6", x"8CF6",
        x"8CF6", x"8CF6", x"8CF6", x"8CF6", x"8CF6", x"8CF6", x"8CF6", x"8CF6", x"8CF6", x"8CF6", x"8CF6", x"8CF6",
        x"8CF6", x"8CF6", x"8CF6", x"8CF6", x"8CF6", x"8CF6", x"8CF6", x"8CF6", x"8CF6", x"8CF6", x"8CF6", x"8CF6",
        x"D7A1", x"CF82", x"CF82", x"CF82", x"CF82", x"CB82", x"CB82", x"CB82", x"C763", x"C763", x"C363", x"C363",
        x"BF64", x"BF44", x"BB44", x"B745", x"B745", x"B325", x"AF26", x"AB06", x"A307", x"9F08", x"9B28", x"9349",
        x"8B69", x"838A", x"7BAA", x"73CB", x"6C0B", x"6C4A", x"6CA9", x"6CE9", x"D7A1", x"DFC0", x"DFC0", x"E3C0",
        x"E3DF", x"E3DF", x"E3DF", x"E7DF", x"E7DF", x"E3FF", x"E3FE", x"DFFE", x"DFFE", x"DBFD", x"D41D", x"D41C",
        x"D01C", x"CC3B", x"C83B", x"C45A", x"BC59", x"B879", x"B078", x"AC97", x"A4B6", x"9CB5", x"90D6", x"80F7",
        x"7518", x"653A", x"517B", x"457D", x"8749", x"8F29", x"8F29", x"8F29", x"8F29", x"8F29", x"8F29", x"9329",
        x"9329", x"9329", x"9328", x"9728", x"9728", x"9728", x"9B28", x"9B28", x"9F08", x"9F07", x"A307", x"A707",
        x"AB07", x"AB07", x"AF06", x"B706", x"BB25", x"BF25", x"C724", x"CF44", x"D743", x"DF63", x"E782", x"EF81",
        x"8749", x"834A", x"834A", x"834A", x"834A", x"7F4A", x"7F4A", x"7F4A", x"7F4A", x"7F4A", x"7B4A", x"7B4A",
        x"7B4B", x"774B", x"774B", x"736B", x"736B", x"6F6B", x"6F6C", x"6B6C", x"676B", x"678B", x"638B", x"5FAA",
        x"5FAA", x"5BCA", x"57C9", x"53E9", x"4C08", x"4407", x"4027", x"3C46", x"94D9", x"98D9", x"9CD9", x"9CD9",
        x"9CD9", x"9CD9", x"9CB9", x"A0B9", x"A0B9", x"A0B9", x"A4B9", x"A4B9", x"A4B9", x"A8BA", x"A8BA", x"ACBA",
        x"B0BA", x"B09A", x"B49A", x"B89A", x"BC9A", x"C09A", x"C47A", x"CC7B", x"D07B", x"D45C", x"D85C", x"DC3D",
        x"E03E", x"E81F", x"F3E0", x"F7E1", x"94D9", x"8CD9", x"8CD9", x"8CD9", x"8CD9", x"88D9", x"88F9", x"88F9",
        x"88F9", x"84F8", x"84F8", x"84F8", x"80F8", x"80F8", x"7CF8", x"7CF8", x"78F8", x"78F9", x"74F9", x"70F9",
        x"70F9", x"6D19", x"691A", x"651A", x"611A", x"5D1B", x"591B", x"511C", x"4D1C", x"451D", x"3D1D", x"391E",
        x"C33B", x"C73C", x"C71C", x"C71C", x"C71C", x"C71C", x"C71C", x"C71C", x"C71C", x"CB1C", x"CB1D", x"CB1D",
        x"CAFD", x"CEFD", x"CEFD", x"CEFE", x"CEFE", x"D2DE", x"D2DE", x"D6DF", x"D6BF", x"DAA0", x"DAA0", x"DEC0",
        x"DEC0", x"E2E0", x"E700", x"E720", x"EB40", x"EF61", x"F381", x"F3A1", x"C33B", x"BF5A", x"BF5A", x"BF5A",
        x"BF5A", x"BF5A", x"BB5A", x"BB5A", x"BB5A", x"BB5A", x"BB59", x"BB79", x"B779", x"B779", x"B779", x"B378",
        x"B398", x"B398", x"AF98", x"AF97", x"ABB7", x"A7B7", x"A3B8", x"9BB8", x"97D8", x"93D8", x"8BF8", x"83F8",
        x"7818", x"7018", x"6438", x"6039", x"74E6", x"78C7", x"78C7", x"78C7", x"78C7", x"78C7", x"78C7", x"78C7",
        x"7CC7", x"7CC7", x"7CC7", x"7CA7", x"7CA7", x"80A7", x"80A7", x"80A8", x"84A8", x"8488", x"8488", x"8888",
        x"8868", x"8C69", x"9068", x"9868", x"A047", x"A447", x"B046", x"B845", x"C425", x"CC24", x"DC23", x"E402",
        x"74E6", x"70E6", x"70E6", x"70E6", x"7106", x"7106", x"6D06", x"6D06", x"6D06", x"6D06", x"6D05", x"6D05",
        x"6905", x"6925", x"6925", x"6525", x"6525", x"6525", x"6144", x"6144", x"5D44", x"5D44", x"5944", x"5943",
        x"5543", x"5143", x"4D42", x"4942", x"4541", x"4141", x"3D40", x"3940");

    signal r_rs  : t_r16  := (others => (others => '0'));   -- syncs and avid alignment
    signal r_pl  : t_plan := (others => (others => '0'));   -- the plan: row x 64 + column
    signal r_acc : t_r16  := (others => (others => '0'));   -- a cell row's running sums
    signal r_row : t_r16  := (others => (others => '0'));   -- the plan on this line and the next, two banks of 64

    signal s_rs_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_plq  : std_logic_vector(7 downto 0)  := (others => '0');
    signal s_acq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_rwq  : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_rs  : signal is true;
    attribute no_rw_check of r_pl  : signal is true;
    attribute no_rw_check of r_acc : signal is true;
    attribute no_rw_check of r_row : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";   -- lines a frame: 1080 / 720 / 576 / 480
    signal s_il   : std_logic := '0';                       -- interlaced: half the lines a field
    signal s_slow : std_logic := '0';                       -- 24 .. 30 fields a second (else 50 / 60)
    signal s_r50  : std_logic := '0';                       -- the 25 / 50 (24) family
    signal s_vstep : unsigned(2 downto 0) := "010";         -- 1080-line units a pixel, in halves
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_cm1  : unsigned(4 downto 0)  := to_unsigned(29, 5);     -- plan cell width - 1
    signal s_inc  : unsigned(15 downto 0) := to_unsigned(1942, 16);  -- plan rows a line, 0.16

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
    signal s1_u  : unsigned(9 downto 0) := (others => '0');
    signal s1_v  : unsigned(9 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s_av   : std_logic_vector(14 downto 5) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '0');        -- the pixel at t5
    signal s_ln   : unsigned(2 downto 0) := (others => '0');         -- the active line's low bits, 0 at the top
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s

    -- Osc
    signal o_ph   : unsigned(1 downto 0) := "00";
    signal o_vx   : unsigned(12 downto 0) := (others => '0');
    signal o_ra, o_rb, o_rc, o_op : unsigned(11 downto 0) := (others => '0');
    signal o_s    : signed(7 downto 0) := (others => '0');
    signal o_acc  : signed(10 downto 0) := (others => '0');
    signal o_ok   : std_logic := '0';
    signal s4_oy  : unsigned(7 downto 0) := to_unsigned(16, 8);
    signal s4_ou, s4_ov : signed(7 downto 0) := (others => '0');

    -- level
    signal s5_y   : unsigned(9 downto 0) := (others => '0');
    signal s5_u, s5_v, s6_c : signed(9 downto 0) := (others => '0');
    signal s6_d   : signed(10 downto 0) := (others => '0');
    signal s7_pa  : signed(15 downto 0) := (others => '0');
    signal s7_pb  : signed(14 downto 0) := (others => '0');
    signal s7_ca  : signed(14 downto 0) := (others => '0');
    signal s8_p   : unsigned(18 downto 0) := (others => '0');
    signal s9_l   : unsigned(13 downto 0) := (others => '0');
    signal s8_c   : signed(9 downto 0) := (others => '0');
    signal s_l    : unsigned(9 downto 0) := (others => '0');

    -- the 2 % / 98 % points
    signal s_lo   : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_hi   : unsigned(9 downto 0) := to_unsigned(940, 10);
    signal s_lot, s_hit : unsigned(9 downto 0) := (others => '0');
    signal s_clo, s_chi : unsigned(10 downto 0) := (others => '0');
    signal s_flo, s_fhi, s_blo, s_bhi, s_smp : std_logic := '0';
    signal s_sel  : unsigned(2 downto 0) := (others => '0');
    signal s_vpar : unsigned(1 downto 0) := "00";
    signal s_rng  : unsigned(9 downto 0) := to_unsigned(876, 10);
    signal s_g    : unsigned(8 downto 0) := to_unsigned(74, 9);      -- gain x 64, camera strength in it
    signal s_cg   : unsigned(4 downto 0) := to_unsigned(C_SAT, 5);   -- colour gain x 8, camera strength in it
    signal s_off  : unsigned(8 downto 0) := (others => '0');         -- the grey the picture fades to at K6 = 0

    -- serial multiplier / divider: a x b, or b / a
    signal m_go, m_dv, m_busy : std_logic := '0';
    signal m_a, m_d, m_hi : unsigned(11 downto 0) := (others => '0');
    signal m_b, m_lo : unsigned(15 downto 0) := (others => '0');
    signal m_cnt  : unsigned(3 downto 0) := (others => '0');

    -- control sequence
    signal st     : unsigned(5 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_h6   : unsigned(9 downto 0) := to_unsigned(1023, 10);
    signal s_k6   : unsigned(8 downto 0) := to_unsigned(256, 9);     -- camera strength 0 .. 256
    signal s_ff   : unsigned(1 downto 0) := "00";                    -- the first fields after power-up
    signal s_pgo  : std_logic := '0';

    -- plan: cells
    signal c_h    : unsigned(4 downto 0) := (others => '0');
    signal c_s    : unsigned(1 downto 0) := (others => '0');
    signal c_g, c_gp : unsigned(6 downto 0) := (others => '0');
    signal c_run, c_pre, c_v1, c_end, c_bk, c_q8, c_nr : std_logic := '0';
    signal c_ls   : unsigned(1 downto 0) := (others => '0');
    signal c_ln   : unsigned(3 downto 0) := (others => '0');
    signal c_cnt, c_fst, c_lst : std_logic := '0';
    signal s_fy   : unsigned(21 downto 0) := (others => '0');        -- plan rows, 6.16, of the line being prepared
    signal s_va, s_vb, s_vd : unsigned(4 downto 0) := (others => '0');
    signal s_adr, s_swa : unsigned(10 downto 0) := (others => '0');
    signal s_swd  : unsigned(7 downto 0) := (others => '0');
    signal s_swe  : std_logic := '0';
    signal s_cs   : unsigned(10 downto 0) := (others => '0');
    signal s_ac1, s_ca : unsigned(13 downto 0) := (others => '0');
    signal s_awe  : std_logic;
    signal s_sq1, s_sq2, s_rb : unsigned(7 downto 0) := (others => '0');
    signal s_df   : signed(8 downto 0) := (others => '0');
    signal s_stp  : signed(8 downto 0) := (others => '0');
    signal s_ma   : signed(8 downto 0) := (others => '0');
    signal s_mb   : unsigned(6 downto 0) := (others => '0');
    signal s_mp   : signed(15 downto 0);
    signal s_mpl  : signed(12 downto 0) := (others => '0');
    signal s_mph  : signed(11 downto 0) := (others => '0');
    signal s_wa, s_wc : unsigned(6 downto 0) := (others => '0');
    signal s_sum  : signed(17 downto 0) := (others => '0');
    signal s_rwa  : unsigned(7 downto 0) := (others => '0');
    signal s_rwd  : unsigned(11 downto 0) := (others => '0');
    signal s_rwe  : std_logic := '0';

    ---------------------------------------------------------------------------
    -- Engine: controls worked out once a field
    ---------------------------------------------------------------------------
    type t_k4 is array (0 to 3) of unsigned(12 downto 0);
    signal k_v    : t_k4 := (others => (others => '0'));             -- K1, P12, K3, K2, gliding, 10.3
    signal k_m    : std_logic_vector(3 downto 0) := (others => '0');
    signal k_j    : unsigned(1 downto 0) := "00";
    signal k_d, k_s : signed(13 downto 0) := (others => '0');
    signal k_e, k_c : std_logic := '0';
    signal s_h4   : unsigned(9 downto 0) := (others => '0');
    signal m_p    : unsigned(27 downto 0);
    signal k_x    : unsigned(11 downto 0);
    signal x_sv   : unsigned(8 downto 0)  := to_unsigned(113, 9);
    signal x_a    : unsigned(10 downto 0) := (others => '0');        -- spread x 4096, 1080p
    signal x_aa   : unsigned(6 downto 0)  := to_unsigned(80, 7);     -- spread x 256, this raster
    signal x_cv   : unsigned(11 downto 0) := (others => '0');        -- bend x 1024
    signal x_cf   : unsigned(11 downto 0) := (others => '0');        -- the same for the plan's columns
    signal x_k    : signed(13 downto 0)   := (others => '0');        -- 2 x spread - bend x 0.4, x 4096
    signal x_g    : unsigned(5 downto 0)  := (others => '0');        -- feed x 128
    signal x_u    : unsigned(9 downto 0)  := (others => '0');
    signal x_e    : unsigned(15 downto 0) := (others => '0');
    signal x_n    : unsigned(3 downto 0)  := (others => '0');
    signal x_inc  : unsigned(15 downto 0) := (others => '0');        -- the shown wave's turns a line
    signal x_ph   : unsigned(15 downto 0) := (others => '0');
    signal x_dd   : unsigned(13 downto 0) := (others => '0');        -- the lamp's chirp
    signal x_de   : unsigned(11 downto 0) := (others => '0');        -- half the two lamps' phase difference, a bin
    signal x_tau  : unsigned(19 downto 0) := (others => '0');
    signal x_cx   : unsigned(9 downto 0)  := (others => '0');
    signal k_5    : std_logic_vector(9 downto 0) := (others => '0');
    signal s_l0   : std_logic := '1';
    signal x_ltg  : std_logic := '0';

    -- the serial multiplier of the plan's columns
    signal q_b    : unsigned(9 downto 0)  := (others => '0');
    signal q_c, q_a : unsigned(11 downto 0) := (others => '0');
    signal q_n    : unsigned(3 downto 0)  := (others => '0');
    signal q_col  : unsigned(6 downto 0)  := (others => '0');
    signal q_last, q_dn : std_logic := '0';
    signal q_dt   : unsigned(3 downto 0)  := (others => '0');
    signal d_ini  : signed(14 downto 0)   := (others => '0');

    -- the walk along the line
    signal w_h    : unsigned(4 downto 0) := (others => '0');
    signal w_s    : std_logic_vector(11 downto 1) := (others => '0');
    signal w_go   : std_logic := '0';
    signal d_g    : std_logic_vector(4 downto 1) := (others => '0');
    signal d_rp   : unsigned(5 downto 0) := (others => '0');
    signal d_rq, d_rl : unsigned(11 downto 0) := (others => '0');
    signal d_dn, d_dl : signed(12 downto 0) := (others => '0');
    signal d_en, d_ec : signed(13 downto 0) := (others => '0');
    signal d_es   : signed(14 downto 0) := (others => '0');
    signal d_t1, d_t2 : std_logic := '0';
    signal d_s    : signed(17 downto 0) := (others => '0');
    signal d_v    : signed(22 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Engine: the line of the wave.  Everything below runs on e_ce (two clocks in three at 1080i, where a bin is 3 pixels)
    ---------------------------------------------------------------------------
    type t_s12 is array (natural range <>) of signed(11 downto 0);
    type t_v10 is array (natural range <>) of signed(9 downto 0);
    type t_u8  is array (natural range <>) of unsigned(7 downto 0);
    type t_s9  is array (natural range <>) of signed(8 downto 0);
    signal e_c3   : unsigned(1 downto 0) := "00";
    signal e_ce, e_ph, e_3 : std_logic := '0';
    signal e_lc   : unsigned(6 downto 0) := (others => '1');
    signal e_kb   : unsigned(10 downto 0) := (others => '1');        -- time in bins from the line's start
    signal e_rg, e_wr, e_l0 : std_logic := '0';
    signal e_nm1  : unsigned(9 downto 0) := to_unsigned(959, 10);
    signal e_rx, e_rx1, e_rx2, e_wx, e_wg : unsigned(9 downto 0) := (others => '0');
    signal e_ra   : unsigned(10 downto 0) := (others => '0');
    -- the feed of the line above, applied as the word is read
    signal f_q, f_q1, f_q2 : signed(11 downto 0) := (others => '0');
    signal f_g    : signed(7 downto 0) := (others => '0');
    signal f_gh   : signed(3 downto 0) := (others => '0');
    signal f_pa   : signed(15 downto 0) := (others => '0');
    signal f_pb   : signed(15 downto 0) := (others => '0');
    signal f_f    : signed(11 downto 0) := (others => '0');
    -- two half-step units
    signal s1, s2 : t_s12(0 to 4) := (others => (others => '0'));
    signal vc     : t_v10(0 to 5)  := (others => (others => '0'));
    signal vm1, vm2 : signed(9 downto 0) := (others => '0');
    signal vh1, vh2 : signed(4 downto 0) := (others => '0');
    signal sm1, sm2 : signed(12 downto 0) := (others => '0');
    signal pva1, pva2 : signed(16 downto 0) := (others => '0');
    signal pv1, pv2 : signed(17 downto 0) := (others => '0');
    signal pal1, pal2 : signed(12 downto 0) := (others => '0');
    signal pah1, pah2 : signed(15 downto 0) := (others => '0');
    signal w1, w2 : signed(17 downto 0) := (others => '0');
    signal bs1, bs2 : signed(11 downto 0) := (others => '0');
    signal ua1, ua2 : signed(11 downto 0) := (others => '0');
    signal dl     : signed(13 downto 0) := (others => '0');
    signal rw, wd : signed(11 downto 0) := (others => '0');
    -- brightness and feed
    signal g_ab, g_ab1 : unsigned(8 downto 0) := (others => '0');
    signal g_sa   : unsigned(13 downto 0) := (others => '0');
    signal g_sq   : unsigned(13 downto 0) := (others => '0');
    signal g_ac   : unsigned(14 downto 0) := (others => '0');
    signal g_m    : unsigned(9 downto 0) := (others => '0');
    signal g_ov, g_ov1, g_ov2, g_ov3 : std_logic := '0';
    signal g_e    : signed(10 downto 0) := (others => '0');
    signal g_ec   : signed(8 downto 0) := (others => '0');
    signal g_p    : signed(14 downto 0) := (others => '0');
    signal g_k    : signed(7 downto 0) := (others => '0');
    -- the light that feeds it
    signal t_ux, t_ra : unsigned(9 downto 0) := (others => '0');
    signal t_h    : unsigned(9 downto 0) := (others => '0');
    signal t_o, t_o2, t_nw, t_e : unsigned(7 downto 0) := (others => '0');
    signal t_d    : signed(8 downto 0) := (others => '0');
    signal t_a, t_b : unsigned(7 downto 0) := (others => '0');
    signal t_t    : unsigned(8 downto 0) := (others => '0');
    signal s_uf, s_ug : signed(9 downto 0) := (others => '0');
    signal o_q    : std_logic_vector(15 downto 0) := (others => '0');
    signal o_u, o_v : signed(7 downto 0) := (others => '0');
    -- lamp and shown wave
    signal l_q    : unsigned(2 downto 0) := (others => '0');
    signal l_on, l_dn, l_tq, l_st : std_logic := '0';
    signal l_f, l_df : unsigned(19 downto 0) := (others => '0');
    signal l_de   : unsigned(11 downto 0) := (others => '0');
    signal l_th   : unsigned(9 downto 0) := (others => '0');
    signal l_n    : std_logic := '0';
    signal l_s    : signed(8 downto 0) := (others => '0');
    signal l_m    : signed(9 downto 0) := (others => '0');
    signal h_s, h_c, h_x : signed(6 downto 0) := (others => '0');
    signal h_w    : signed(9 downto 0) := (others => '0');
    signal h_xh   : signed(3 downto 0) := (others => '0');
    signal h_pa   : signed(12 downto 0) := (others => '0');
    signal h_p    : signed(13 downto 0) := (others => '0');
    signal h_f    : signed(14 downto 0) := (others => '0');
    signal h_m    : unsigned(7 downto 0) := (others => '0');
    signal h_ng, h_n1 : std_logic := '0';
    -- picture
    signal j_d    : t_s9(0 to 4) := (others => (others => '0'));
    signal j_df   : signed(9 downto 0) := (others => '0');
    signal j_x    : signed(7 downto 0) := (others => '0');
    signal j_xh   : signed(3 downto 0) := (others => '0');
    signal j_dd   : signed(9 downto 0) := (others => '0');
    signal j_pa   : signed(13 downto 0) := (others => '0');
    signal j_p    : signed(13 downto 0) := (others => '0');
    signal j_j    : signed(14 downto 0) := (others => '0');
    signal j_m    : unsigned(8 downto 0) := (others => '0');
    signal j_ml   : unsigned(8 downto 0) := (others => '0');
    signal j_a    : unsigned(8 downto 0) := (others => '0');
    signal j_l, j_l1 : unsigned(7 downto 0) := (others => '0');
    signal j_r    : signed(8 downto 0) := (others => '0');
    signal j_sg   : std_logic_vector(0 to 2) := (others => '0');
    signal j_ix   : unsigned(4 downto 0) := (others => '0');
    signal j_sn   : std_logic := '0';
    signal i_a    : unsigned(8 downto 0) := (others => '0');
    signal i_l    : unsigned(7 downto 0) := (others => '0');
    signal i_h    : unsigned(3 downto 0) := (others => '0');
    signal c_c    : std_logic_vector(15 downto 0) := (others => '0');
    signal c_m, c_m1 : signed(7 downto 0) := (others => '0');
    signal c_pa   : signed(11 downto 0) := (others => '0');
    signal c_pb   : signed(15 downto 0) := (others => '0');
    signal c_uh   : signed(9 downto 0) := (others => '0');
    signal y_p    : unsigned(13 downto 0) := (others => '0');
    signal y_l    : unsigned(10 downto 0) := (others => '0');
    signal y_h, y_s : unsigned(9 downto 0) := (others => '0');
    signal y_ho   : unsigned(7 downto 0) := (others => '0');

    signal o_av   : std_logic_vector(0 to 3) := (others => '0');
    type t_sy is array (0 to 4) of std_logic_vector(2 downto 0);
    signal o_sy   : t_sy := (others => (others => '0'));

    ---------------------------------------------------------------------------
    -- Memories of the engine
    ---------------------------------------------------------------------------
    type t_r12 is array (0 to 2047) of std_logic_vector(11 downto 0);
    type t_l8  is array (0 to 1023) of std_logic_vector(7 downto 0);
    signal r_psi  : t_r12 := (others => (others => '0'));            -- the wave: (-real, imaginary) x 1024 + bin
    signal r_gk   : t_l8  := (others => (others => '0'));            -- what each bin is fed
    signal r_tl   : t_l8  := (others => (others => '0'));            -- the picture's light, smoothed
    signal r_own  : t_r16 := (others => (others => '0'));            -- its colour, on the way to the output
    signal r_ra, r_rb : t_r16 := (others => (others => '0'));
    signal q_ra, q_rb : std_logic_vector(15 downto 0) := (others => '0');
    signal e_rp   : unsigned(7 downto 0) := (others => '0');
    signal v_ton  : std_logic_vector(7 downto 0);
    signal q_psi  : std_logic_vector(11 downto 0) := (others => '0');
    signal q_gk, q_tl, q_sin, q_log, q_ton : std_logic_vector(7 downto 0) := (others => '0');
    signal q_own, q_col16 : std_logic_vector(15 downto 0) := (others => '0');
    attribute no_rw_check of r_psi : signal is true;
    attribute no_rw_check of r_gk  : signal is true;
    attribute no_rw_check of r_tl  : signal is true;
    attribute no_rw_check of r_own : signal is true;
    attribute no_rw_check of r_ra  : signal is true;
    attribute no_rw_check of r_rb  : signal is true;
    signal e_we   : std_logic;

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- the engine's light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- its colour, Cb and Cr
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
                when 0 | 4      => s_vc <= "11"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);  s_cm1 <= to_unsigned(11, 5);    -- 480
                when 8 | 12     => s_vc <= "10"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);  s_cm1 <= to_unsigned(11, 5);    -- 576
                when 5 | 6 | 14 => s_vc <= "01"; s_vstep <= "011"; s_wm1 <= to_unsigned(1279, 11); s_cm1 <= to_unsigned(19, 5);   -- 720p
                when others     => s_vc <= "00"; s_vstep <= "010"; s_wm1 <= to_unsigned(1919, 11); s_cm1 <= to_unsigned(29, 5);   -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 | 1 | 2 | 10 => s_il <= '1';
                when others             => s_il <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 => s_slow <= '0'; s_r50 <= '0';   -- 60 fields
                when 1 | 5 | 8 | 12          => s_slow <= '0'; s_r50 <= '1';   -- 50
                when 11 | 3 | 9              => s_slow <= '1'; s_r50 <= '1';   -- 25, 24
                when others                  => s_slow <= '1'; s_r50 <= '0';   -- 30
            end case;
            case to_integer(unsigned(s_tid)) is                                -- 32 x 65536 / lines a field
                when 0          => s_inc <= to_unsigned(8738, 16);
                when 4          => s_inc <= to_unsigned(4369, 16);
                when 8          => s_inc <= to_unsigned(7282, 16);
                when 12         => s_inc <= to_unsigned(3641, 16);
                when 5 | 6 | 14 => s_inc <= to_unsigned(2913, 16);
                when 1 | 2 | 10 => s_inc <= to_unsigned(3884, 16);
                when others     => s_inc <= to_unsigned(1942, 16);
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
            s1_y  <= unsigned(data_in.y);
            s1_u  <= unsigned(data_in.v);              -- the hardware carries Cr on u and Cb on v
            s1_v  <= unsigned(data_in.u);
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_y  <= s1_y;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
            s3_y  <= s2_y;
            s4_y  <= s3_y;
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

            if g_avid = '1' and s_av(5) = '0' then
                s_x <= (others => '0');
            else
                s_x <= s_x + 1;                        -- (runs on after the line: later stages use its low bits)
            end if;
            if s_fld = '1' then
                s_ln <= (others => '0');
                s_l0 <= '1';
            elsif s_av(7) = '1' and s_av(6) = '0' then
                s_ln <= s_ln + 1;
                s_l0 <= '0';
            end if;

            s_wp <= s_wp + 1;
        end if;
    end process;

    -- syncs (written at t2) and the generated avid (t4): s_rs_q holds avid at C_E, the syncs five stages behind
    p_rrs : process(clk)
    begin
        if rising_edge(clk) then
            r_rs(to_integer(s_wp)) <= "000000000000" & g_avid & s2_fn & s2_vs & s2_hs;
            s_rs_q <= r_rs(to_integer(s_wp - (C_E - 5)));
            o_av(1 to 3) <= o_av(0 to 2);
            o_sy(0) <= s_rs_q(2 downto 0);
            o_sy(1 to 4) <= o_sy(0 to 3);
        end if;
    end process;
    o_av(0) <= s_rs_q(3);

    ---------------------------------------------------------------------------
    -- Osc: three travelling waves on a 4-pixel grid, one square table shared, summed and clipped into lights.
    -- The value of the group of four that began 8 pixels ago; before that the value at the line's start.
    ---------------------------------------------------------------------------
    p_osc : process(clk)
        variable v_y, v_x, v_r : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- the three phases at the line's start (1024 a period; the plan's row count is the height)
            v_y  := s_fy(21 downto 10) + s_fy(21 downto 11);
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

            -- up and down, -128 .. 127 (the smoothing further on rounds it)
            o_s <= signed(((not o_op(8)) & o_op(7 downto 1)) xor (7 downto 0 => o_op(9)));
            if o_ph = 1 then
                o_acc <= to_signed(100, 11);
            else
                o_acc <= o_acc + resize(o_s, 11);
            end if;
            if o_ok = '1' then
                if o_ph = 1 then
                    if o_acc(10) = '1' or o_acc(9 downto 4) = "000000" then
                        s4_oy <= to_unsigned(16, 8);
                    elsif o_acc(9 downto 8) /= "00" or o_acc(7 downto 5) = "111" then
                        s4_oy <= to_unsigned(224, 8);
                    else
                        s4_oy <= unsigned(o_acc(7 downto 0));
                    end if;
                end if;
                if o_ph = 2 then
                    s4_ou <= o_s;
                end if;
                if o_ph = 3 then
                    s4_ov <= o_s;
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Source, level, camera strength.  s_l = (y - lo) x gain + grey, 0 .. 1023 at t10
    -- (colour: one multiplier, u and v take turns: s8_c)
    ---------------------------------------------------------------------------
    p_lvl : process(clk)
        variable v_d : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            if s_sw(4) = '1' then
                s5_y <= s4_oy & "00";
                s5_u <= resize(s4_ou, 10);
                s5_v <= resize(s4_ov, 10);
            else
                s5_y <= s4_y;
                s5_u <= signed((not s1_u(9)) & s1_u(8 downto 0));
                s5_v <= signed((not s1_v(9)) & s1_v(8 downto 0));
            end if;

            v_d := signed(resize(s5_y, 11)) - signed(resize(s_lo, 11));
            if v_d(10) = '1' then
                s6_d <= (others => '0');
            else
                s6_d <= v_d;
            end if;
            if s_x(0) = '0' then s6_c <= s5_u; else s6_c <= s5_v; end if;

            s7_pa <= f_mul(s6_d, s_g(4 downto 0));
            s7_pb <= f_mul(s6_d, s_g(8 downto 5));
            s7_ca <= f_mul(s6_c, s_cg);

            s8_p  <= unsigned(resize(s7_pa, 19)) + unsigned(shift_left(resize(s7_pb, 19), 5));
            if s7_ca(14 downto 12) = "000" or s7_ca(14 downto 12) = "111" then
                s8_c <= s7_ca(12 downto 3);
            else
                s8_c <= (9 => s7_ca(14), others => not s7_ca(14));
            end if;

            s9_l <= resize(s8_p(18 downto 6), 14) + resize(s_off, 14);
            if s9_l(13 downto 10) /= "0000" then
                s_l <= (others => '1');
            else
                s_l <= s9_l(9 downto 0);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Auto level: every 8th pixel of every 4th line. One field counts the samples beyond each bound (too many
    -- = the bound moves out by 32), the next those beyond a line 8 inside it, or 32 inside it every other time
    -- (too few = it moves in by as much).
    ---------------------------------------------------------------------------
    p_srv : process(clk)
    begin
        if rising_edge(clk) then
            -- "enough" is 1024 samples at 1080p, 512 at 1080i / 720p, 256 / 128 at SD; half that for moving in
            case s_vc is
                when "00"   => s_sel <= '0' & s_il & s_vpar(0);
                when "01"   => s_sel <= '0' & '1' & s_vpar(0);
                when others => s_sel <= '1' & s_il & s_vpar(0);
            end case;
            s_smp <= '0';
            if s_av(5) = '1' and s_x(2 downto 0) = "000" and s_ln(1 downto 0) = "00" then
                s_smp <= '1';
            end if;
            s_blo <= '0';
            if s5_y < s_lot then s_blo <= '1'; end if;
            s_bhi <= '0';
            if s5_y > s_hit then s_bhi <= '1'; end if;
            if s_fld = '1' then
                s_clo <= (others => '0');
                s_chi <= (others => '0');
            elsif s_smp = '1' then
                if s_blo = '1' then s_clo <= s_clo + 1; end if;
                if s_bhi = '1' then s_chi <= s_chi + 1; end if;
            end if;
            -- the flags hold what the field reached
            if st = 2 then
                s_flo <= '0';
                s_fhi <= '0';
            else
                case s_sel is
                    when "000"  => s_flo <= s_flo or s_clo(10); s_fhi <= s_fhi or s_chi(10);
                    when "001"  => s_flo <= s_flo or s_clo(9);  s_fhi <= s_fhi or s_chi(9);
                    when "010"  => s_flo <= s_flo or s_clo(9);  s_fhi <= s_fhi or s_chi(9);
                    when "011"  => s_flo <= s_flo or s_clo(8);  s_fhi <= s_fhi or s_chi(8);
                    when "100"  => s_flo <= s_flo or s_clo(8);  s_fhi <= s_fhi or s_chi(8);
                    when "101"  => s_flo <= s_flo or s_clo(7);  s_fhi <= s_fhi or s_chi(7);
                    when "110"  => s_flo <= s_flo or s_clo(7);  s_fhi <= s_fhi or s_chi(7);
                    when others => s_flo <= s_flo or s_clo(6);  s_fhi <= s_fhi or s_chi(6);
                end case;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Serial multiplier (m_a x m_b -> m_hi & m_lo) and divider (m_b / m_a -> m_lo), 16 clocks
    ---------------------------------------------------------------------------
    p_mu : process(clk)
        variable v_a, v_b, v_s : unsigned(12 downto 0);
        variable v_r : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            if m_go = '1' then
                m_busy <= '1';
                m_cnt  <= (others => '1');
                m_hi   <= (others => '0');
                m_lo   <= m_b;
                m_d    <= m_a;
            elsif m_busy = '1' then
                m_cnt <= m_cnt - 1;
                if m_cnt = 0 then
                    m_busy <= '0';
                end if;
                if m_dv = '1' then
                    v_a := m_hi & m_lo(15);
                    v_r := resize(v_a, 14) - resize(m_d, 14);
                    if v_r(13) = '0' then
                        m_hi <= v_r(11 downto 0);
                        m_lo <= m_lo(14 downto 0) & '1';
                    else
                        m_hi <= v_a(11 downto 0);
                        m_lo <= m_lo(14 downto 0) & '0';
                    end if;
                else
                    v_b := (others => '0');
                    if m_lo(0) = '1' then
                        v_b := resize(m_d, 13);
                    end if;
                    v_s  := resize(m_hi, 13) + v_b;
                    m_hi <= v_s(12 downto 1);
                    m_lo <= v_s(0) & m_lo(15 downto 1);
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    m_p <= m_hi & m_lo;
    s_mp <= resize(s_mpl, 16) + shift_left(resize(s_mph, 16), 4);
    k_x <= resize(k_v(0)(12 downto 3), 12);

    -- Once a field, in vertical blanking: the controls, the level's two bounds and its gain, the plan's first line
    ---------------------------------------------------------------------------
    p_ctl : process(clk)
        variable v_tg : unsigned(12 downto 0);
        variable v_sm : unsigned(13 downto 0);
        variable v_cl : std_logic_vector(2 downto 0);
        variable v_u  : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            v_cl  := s_vc & s_il;
            m_go  <= '0';
            s_pgo <= '0';
            if s_fld = '1' then
                st <= to_unsigned(1, 6);
            elsif m_go = '0' and m_busy = '0' then              -- (every state waits for the multiplier)
                case to_integer(st) is
                    when 0 => null;
                    when 1 =>
                        if f_move(unsigned(registers_in(5)), s_h6) then
                            s_h6 <= unsigned(registers_in(5));
                        end if;
                        s_sw <= registers_in(6)(4 downto 0);
                        if s_slow = '1' then
                            s_fc <= s_fc + 2;
                        else
                            s_fc <= s_fc + 1;
                        end if;
                        if s_ff /= 3 then
                            s_ff <= s_ff + 1;
                        end if;
                        s_rng <= s_hi - s_lo;
                        st <= st + 1;
                    when 2 =>
                        s_k6 <= resize(s_h6(9 downto 2), 9) + resize(s_h6(9 downto 9), 9);
                        if s_vpar(0) = '0' then
                            if s_flo = '1' then
                                if s_lo < 96 then s_lo <= to_unsigned(64, 10); else s_lo <= s_lo - 32; end if;
                            end if;
                            if s_fhi = '1' then
                                if s_hi > 908 then s_hi <= to_unsigned(940, 10); else s_hi <= s_hi + 32; end if;
                            end if;
                        elsif s_vpar(1) = '0' then
                            if s_rng >= 212 then
                                if s_flo = '0' then s_lo <= s_lo + 8; end if;
                                if s_fhi = '0' then s_hi <= s_hi - 8; end if;
                            end if;
                        elsif s_rng >= 260 then
                            if s_flo = '0' then s_lo <= s_lo + 32; end if;
                            if s_fhi = '0' then s_hi <= s_hi - 32; end if;
                        end if;
                        s_vpar <= s_vpar + 1;
                        st <= st + 1;
                    when 3 =>
                        s_rng <= s_hi - s_lo;
                        if s_vpar(0) = '0' then
                            s_lot <= s_lo;
                            s_hit <= s_hi;
                        elsif s_vpar(1) = '0' then
                            s_lot <= s_lo + 8;
                            s_hit <= s_hi - 8;
                        else
                            s_lot <= s_lo + 32;
                            s_hit <= s_hi - 32;
                        end if;
                        st <= st + 1;
                    when 4 =>
                        m_a  <= resize(s_rng, 12);
                        m_b  <= to_unsigned(65472, 16);
                        m_dv <= '1';
                        m_go <= '1';
                        st   <= st + 1;
                    when 5 =>                                             -- gain x camera strength
                        m_a  <= resize(m_lo(8 downto 0), 12);
                        m_b  <= resize(s_k6, 16);
                        m_dv <= '0';
                        m_go <= '1';
                        st   <= st + 1;
                    when 6 =>
                        s_g  <= m_hi(0) & m_lo(15 downto 8);
                        m_a  <= to_unsigned(C_SAT, 12);
                        m_go <= '1';
                        st   <= st + 1;
                    when 7 =>
                        s_cg <= m_lo(12 downto 8);
                        m_a  <= to_unsigned(430, 12);
                        m_go <= '1';
                        st   <= st + 1;
                    when 8 =>
                        s_off <= to_unsigned(430, 9) - (m_hi(0) & m_lo(15 downto 8));
                        k_j   <= "00";
                        st    <= st + 1;
                    -- 9 .. 11: glide K1, P12, K3 and K2 (k_v rotates)
                    when 9 =>
                        case k_j is
                            when "00"   => v_tg := unsigned(registers_in(0)) & "000";
                            when "01"   => v_tg := unsigned(registers_in(7)) & "000";
                            when "10"   => v_tg := unsigned(registers_in(2)) & "000";
                            when others => v_tg := unsigned(registers_in(1)) & "000";
                        end case;
                        k_d <= signed(resize(v_tg, 14)) - signed(resize(k_v(0), 14));
                        k_e <= '0';
                        if v_tg(12 downto 3) = 0 or v_tg(12 downto 3) = 1023 then
                            k_e <= '1';
                        end if;
                        st <= st + 1;
                    when 10 =>                                            -- 4 counts away: off it goes, until it is there
                        if k_d = 0 then
                            k_m(0) <= '0';
                        elsif k_e = '1' or not (k_d(13 downto 5) = "000000000" or k_d(13 downto 5) = "111111111") then
                            k_m(0) <= '1';
                        end if;
                        if s_slow = '1' then
                            k_s <= shift_right(k_d, 2);
                        else
                            k_s <= shift_right(k_d, 3);
                        end if;
                        k_c <= '0';                                       -- never less than one count
                        if k_d(13) = '0' and k_d /= 0 then
                            k_c <= '1';
                        end if;
                        if s_ff /= 3 then
                            k_s <= k_d;
                            k_c <= '0';
                        end if;
                        st <= st + 1;
                    when 11 =>
                        if k_m(0) = '1' or s_ff /= 3 then
                            v_sm := (k_v(0) & '1') + (unsigned(k_s(12 downto 0)) & k_c);
                            k_v(3) <= v_sm(13 downto 1);
                        else
                            k_v(3) <= k_v(0);
                        end if;
                        k_v(0 to 2) <= k_v(1 to 3);
                        k_m <= k_m(0) & k_m(3 downto 1);
                        k_j <= k_j + 1;
                        if k_j = 3 then
                            st <= st + 1;
                        else
                            st <= to_unsigned(9, 6);
                        end if;
                    -- 12 .. 21: this raster's spread (K1), bend (P12 ^ 1.5) and feed (K3)
                    when 12 =>
                        case k_v(0)(12 downto 11) is
                            when "00"   => x_a <= to_unsigned(512, 11)  + k_v(0)(10 downto 3);
                            when "01"   => x_a <= to_unsigned(768, 11)  + k_v(0)(10 downto 2);
                            when "10"   => x_a <= to_unsigned(1280, 11) + k_v(0)(10 downto 4);
                            when others => x_a <= to_unsigned(1408, 11) + k_v(0)(10 downto 4);
                        end case;
                        if f_move(unsigned(registers_in(3)), s_h4) then
                            s_h4 <= unsigned(registers_in(3));
                        end if;
                        case v_cl is                                      -- lines this raster's line stands for x 113
                            when "000"         => x_sv <= to_unsigned(113, 9);
                            when "001"         => x_sv <= to_unsigned(225, 9);
                            when "010" | "011" => x_sv <= to_unsigned(169, 9);
                            when "100"         => x_sv <= to_unsigned(211, 9);
                            when "101"         => x_sv <= to_unsigned(422, 9);
                            when "110"         => x_sv <= to_unsigned(253, 9);
                            when others        => x_sv <= to_unsigned(507, 9);
                        end case;
                        m_a  <= k_x;
                        m_b  <= to_unsigned(157, 16);
                        k_j  <= "00";
                        m_go <= '1';
                        st   <= st + 1;
                    -- 13 .. 15: 2 ^ (constant - knob), for the shown wave's length (K1), then the lamp's distance (K2)
                    when 13 =>
                        if k_j(0) = '0' then
                            v_u := to_unsigned(759, 10);
                        elsif s_vc = "00" and s_il = '0' then
                            v_u := to_unsigned(877, 10);
                        elsif s_vc(1) = '0' then
                            v_u := to_unsigned(952, 10);
                        else
                            v_u := to_unsigned(1005, 10);
                        end if;
                        x_u  <= v_u - resize(m_p(18 downto 10), 10);
                        st   <= st + 1;
                    when 14 =>
                        x_e  <= '1' & x_u(5 downto 0) & "000000000";
                        x_n  <= not x_u(9 downto 6);
                        st   <= st + 1;
                    when 15 =>
                        if x_n /= 0 then
                            x_e <= shift_right(x_e, 1);
                            x_n <= x_n - 1;
                        elsif k_j(0) = '0' then
                            m_a  <= x_e(11 downto 0);
                            m_b  <= resize(x_sv, 16);
                            m_go <= '1';
                            st   <= st + 1;
                        else
                            st   <= to_unsigned(27, 6);
                        end if;
                    when 16 =>
                        x_inc <= m_p(22 downto 7);
                        m_a  <= resize(x_a, 12);
                        case v_cl is                                      -- the same / (bin width) ^ 2 x 256
                            when "000"         => m_b <= to_unsigned(256, 16);
                            when "001"         => m_b <= to_unsigned(228, 16);
                            when "010" | "011" => m_b <= to_unsigned(171, 16);
                            when "100"         => m_b <= to_unsigned(120, 16);
                            when "101"         => m_b <= to_unsigned(240, 16);
                            when "110"         => m_b <= to_unsigned(144, 16);
                            when others        => m_b <= to_unsigned(288, 16);
                        end case;
                        k_v  <= k_v(1 to 3) & k_v(0);                 -- the next knob
                        k_m  <= k_m(0) & k_m(3 downto 1);
                        m_go <= '1';
                        st   <= st + 1;
                    when 17 =>
                        x_aa <= m_p(18 downto 12);
                        m_a  <= k_x;
                        m_b  <= to_unsigned(410, 16) + k_x(9 downto 1) + k_x(9 downto 3);
                        m_go <= '1';
                        st   <= st + 1;
                    when 18 =>
                        m_a  <= m_p(21 downto 10);
                        m_b  <= to_unsigned(1488, 16) - x_a(10 downto 2) - x_a(10 downto 3);
                        m_go <= '1';
                        st   <= st + 1;
                    when 19 =>
                        m_a  <= m_p(21 downto 10);
                        m_b  <= resize(x_sv, 16);
                        m_go <= '1';
                        st   <= st + 1;
                    when 20 =>
                        x_cv <= m_p(19 downto 8);
                        m_a  <= resize(x_aa, 12);
                        m_b  <= to_unsigned(28, 16);
                        m_go <= '1';
                        st   <= st + 1;
                    when 21 =>
                        x_k  <= to_signed(3157, 14) - signed(resize(m_p(11 downto 0), 14));   -- the most bend that is stable beside this spread
                        st   <= st + 1;
                    when 22 =>
                        if signed(resize(x_cv, 14)) > x_k then
                            x_cv <= unsigned(x_k(11 downto 0));
                        end if;
                        st   <= st + 1;
                    when 23 =>
                        m_a  <= x_cv;
                        m_b  <= to_unsigned(416, 16);
                        m_go <= '1';
                        st   <= st + 1;
                    when 24 =>
                        x_k  <= signed(resize(x_aa & "00000", 14)) - signed(resize(m_p(20 downto 8), 14));
                        case s_vc is
                            when "00"   => m_b <= to_unsigned(73, 16);
                            when "01"   => m_b <= to_unsigned(164, 16);
                            when others => m_b <= to_unsigned(114, 16);
                        end case;
                        k_v  <= k_v(1 to 3) & k_v(0);                 -- the next knob
                        k_m  <= k_m(0) & k_m(3 downto 1);
                        m_go <= '1';
                        st   <= st + 1;
                    when 25 =>
                        x_cf  <= m_p(19 downto 8);
                        s_pgo <= '1';                                     -- the plan's first line
                        m_a   <= k_x;
                        m_b   <= resize(x_sv, 16);
                        k_v  <= k_v(1 to 3) & k_v(0);                 -- the next knob
                        k_m  <= k_m(0) & k_m(3 downto 1);
                        m_go <= '1';
                        st   <= st + 1;
                    when 26 =>
                        x_g  <= m_p(17 downto 12);
                        if m_p(18) = '1' then
                            x_g <= (others => '1');
                        end if;
                        m_a  <= k_x;
                        m_b  <= to_unsigned(357, 16);
                        k_j  <= "01";
                        k_v  <= k_v(1 to 3) & k_v(0);                 -- the next knob
                        k_m  <= k_m(0) & k_m(3 downto 1);
                        m_go <= '1';
                        st   <= to_unsigned(13, 6);
                    -- 27 .. 29: the lamp's chirp = 1 / (spread x distance)
                    when 27 =>
                        m_a  <= resize(x_a(10 downto 3), 12);
                        m_b  <= (others => '1');
                        m_dv <= '1';
                        m_go <= '1';
                        st   <= st + 1;
                    when 28 =>
                        m_dv <= '0';
                        m_a  <= m_lo(11 downto 0);
                        m_b  <= x_e;
                        m_go <= '1';
                        st   <= st + 1;
                    when 29 =>
                        x_dd <= m_p(26 downto 13);
                        m_b  <= m_p(26 downto 11);
                        if s_sw(0) = '0' then
                            m_a <= (others => '0');
                        elsif s_vc = "00" and s_il = '0' then
                            m_a <= to_unsigned(210, 12);
                        elsif s_vc(1) = '0' then
                            m_a <= to_unsigned(140, 12);
                        else
                            m_a <= to_unsigned(105, 12);
                        end if;
                        m_go <= '1';
                        st   <= st + 1;
                    when 30 =>                                  -- (meanwhile the sine of the lamp's swing arrives)
                        x_de <= m_p(21 downto 10);
                        m_go <= '1';
                        st   <= st + 1;
                    when 31 =>
                        m_a  <= resize(unsigned(l_s(7 downto 0) xor (7 downto 0 => l_s(8))), 12);
                        if s_vc = "00" and s_il = '0' then
                            m_b <= to_unsigned(310, 16);
                        elsif s_vc(1) = '0' then
                            m_b <= to_unsigned(206, 16);
                        else
                            m_b <= to_unsigned(155, 16);
                        end if;
                        m_go <= '1';
                        st   <= st + 1;
                    when 32 =>
                        if l_s(8) = '1' then
                            x_cx <= resize(e_nm1(9 downto 1), 10) - resize(m_p(16 downto 8), 10);
                        else
                            x_cx <= resize(e_nm1(9 downto 1), 10) + resize(m_p(16 downto 8), 10);
                        end if;
                        st   <= st + 1;
                    when 33 =>
                        x_ltg <= not x_ltg;                               -- the lamp writes the top line
                        st   <= (others => '0');
                    when others => st <= (others => '0');
                end case;
            end if;

            -- time (K5)
            if st = 14 or (st = 22 and s_slow = '1') then
                x_tau <= x_tau + unsigned(k_5);
            end if;
            k_5 <= registers_in(4);

            -- the shown wave's phase, line by line
            if st = 30 then
                x_ph <= not (x_tau(16 downto 1) + x_tau(17 downto 2));
            elsif s_av(7) = '1' and s_av(6) = '0' then
                x_ph <= x_ph + x_inc;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The plan. While a line is drawn the cells below it are summed (8 x 8 samples a cell; 8 x 4 on the
    -- interlaced SD timings), and the plan is worked out for the next line, a column at a time: 9 steps a cell.
    ---------------------------------------------------------------------------
    p_rpl : process(clk)
    begin
        if rising_edge(clk) then
            if s_swe = '1' then
                r_pl(to_integer(s_swa)) <= std_logic_vector(s_swd);
            end if;
            s_plq <= r_pl(to_integer(s_adr));
        end if;
    end process;

    s_awe <= '1' when c_h = 1 and c_v1 = '1' and c_cnt = '1' else '0';

    p_racc : process(clk)
    begin
        if rising_edge(clk) then
            if s_awe = '1' then
                r_acc(to_integer('0' & c_gp)) <= "00" & std_logic_vector(s_ca);
            end if;
            s_acq <= r_acc(to_integer('0' & c_g));
        end if;
    end process;

    p_rrow : process(clk)
    begin
        if rising_edge(clk) then
            if s_rwe = '1' then
                r_row(to_integer(s_rwa)) <= "0000" & std_logic_vector(s_rwd);
            end if;
            s_rwq <= r_row(to_integer(c_bk & '0' & d_rp));
        end if;
    end process;

    p_plan : process(clk)
        variable v_smp : std_logic;
        variable v_fy  : unsigned(22 downto 0);
        variable v_cy  : unsigned(16 downto 0);
        variable v_m8  : unsigned(7 downto 0);
        variable v_k   : signed(8 downto 0);
        variable v_e   : signed(8 downto 0);
        variable v_b   : unsigned(4 downto 0);
        variable v_t   : unsigned(6 downto 0);
        variable v_d   : signed(8 downto 0);
        variable v_last : std_logic;
        variable v_col : unsigned(5 downto 0);
        variable v_q   : unsigned(12 downto 0);
        variable v_r   : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            -------------------------------------------------------------------
            -- cells: c_h = the clock within a cell, 0 when the cell's first pixel is at t10; c_g = the column
            -------------------------------------------------------------------
            v_last := c_g(6);
            if s_vc(1) = '1' and c_g(5 downto 2) = "1111" then
                v_last := '1';
            end if;
            c_end <= '0';
            c_q8  <= '0';
            if (s_av(9) = '1' and s_av(10) = '0') or s_pgo = '1' then
                c_h   <= (others => '0');
                c_s   <= (others => '0');
                c_g   <= (others => '0');
                c_v1  <= '0';
                c_run <= '1';
                c_pre <= s_pgo;
            else
                if c_h = s_cm1 then
                    c_h  <= (others => '0');
                    c_s  <= (others => '0');
                    c_gp <= c_g;
                    if c_run = '1' then
                        c_g  <= c_g + 1;
                        c_v1 <= not c_pre;
                    end if;
                else
                    c_h <= c_h + 1;
                    if c_s = 2 then c_s <= (others => '0'); else c_s <= c_s + 1; end if;
                end if;
                if c_h = 8 then
                    c_q8 <= '1';
                    if c_run = '1' and v_last = '1' then                       -- one cell after the last
                        c_run <= '0';
                        c_v1  <= '0';
                        c_end <= '1';
                    end if;
                end if;
            end if;

            -------------------------------------------------------------------
            -- down the screen: s_fy is the line being prepared, one below the line being drawn
            -------------------------------------------------------------------
            v_cy := resize(s_fy(15 downto 0), 17) + resize(s_inc, 17);
            if s_fld = '1' then
                s_fy  <= resize(s_inc(15 downto 1), 22);
                s_va  <= (others => '0');
                s_vb  <= (others => '0');
                s_vd  <= to_unsigned(1, 5);
                c_ls  <= (others => '0');
                c_ln  <= (others => '0');
                c_nr  <= '0';
            elsif c_end = '1' then
                c_bk <= not c_bk;
                s_fy <= (s_fy(21 downto 16) + v_cy(16 downto 16)) & v_cy(15 downto 0);
                if v_cy(16) = '1' then
                    s_va <= s_vb;
                    s_vb <= s_vd;
                    if s_fy(21 downto 16) /= C_GY - 2 then
                        s_vd <= s_vd + 1;
                    end if;
                end if;
                c_nr <= v_cy(16);
                if c_pre = '0' then
                    if c_nr = '1' then
                        c_ls <= (others => '0');
                        c_ln <= (others => '0');
                    elsif (s_vc = "00" and s_il = '0' and c_ls /= 2) or (s_vc = "01" and c_ls /= 1) then
                        c_ls <= c_ls + 1;
                    else
                        c_ls <= (others => '0');
                        if c_ln(3) = '0' then
                            c_ln <= c_ln + 1;
                        end if;
                    end if;
                end if;
            end if;
            c_cnt <= '0';
            if c_ls = 0 and c_ln(3) = '0' and not (s_vc(1) = '1' and s_il = '1' and c_ln(2) = '1') then
                c_cnt <= '1';
            end if;
            c_fst <= '0';
            if c_ln = 0 then c_fst <= '1'; end if;
            c_lst <= '0';
            if c_ln = 7 or (s_vc(1) = '1' and s_il = '1' and c_ln = 3) then c_lst <= '1'; end if;

            -------------------------------------------------------------------
            -- capture: a cell's eight samples on this line, then onto its sum over the lines above
            -------------------------------------------------------------------
            case s_vc is
                when "00"   => v_smp := c_s(0) and not (c_h(4) and c_h(3));
                when "01"   => v_smp := c_h(0) and not c_h(4);
                when others => v_smp := not c_h(3) or not (c_h(0) or c_h(1));
            end case;
            if c_h = 0 then
                s_cs <= (others => '0');
            elsif v_smp = '1' then
                s_cs <= s_cs + resize(s_l(9 downto 2), 11);
            end if;
            if c_fst = '1' then
                s_ac1 <= (others => '0');
            else
                s_ac1 <= unsigned(s_acq(13 downto 0));
            end if;
            if c_h = 0 then
                s_ca <= s_ac1 + resize(s_cs, 14);
            end if;

            -- ease: the store moves toward the new mean by 1/8 (1/4 at 24 .. 30 fields), and stays put within 3
            if s_vc(1) = '1' and s_il = '1' then v_m8 := s_ca(12 downto 5); else v_m8 := s_ca(13 downto 6); end if;
            s_df <= signed(resize(v_m8, 9)) - signed(resize(s_rb, 9));
            if s_df(8) = '1' then
                v_k := to_signed(3, 9);
            elsif s_slow = '1' then
                v_k := to_signed(0, 9);
            else
                v_k := to_signed(4, 9);
            end if;
            v_e := s_df + v_k;
            if s_slow = '1' then
                s_stp <= shift_right(v_e, 2);
            else
                s_stp <= shift_right(v_e, 3);
            end if;
            s_swe <= '0';
            if c_h = 3 then
                if s_ff /= 3 then
                    s_swd <= v_m8;
                else
                    s_swd <= s_rb + unsigned(s_stp(7 downto 0));
                end if;
                s_swa <= s_vb & c_gp(5 downto 0);
                s_swe <= c_v1 and c_cnt and c_lst;
            end if;

            -------------------------------------------------------------------
            -- the next line, one column a cell: b + (a - b) (1 - t)^2 / 2 + (c - b) t^2 / 2, a / b / c = the rows
            -- above / at / below
            -------------------------------------------------------------------
            case to_integer(c_h) is
                when 0      => v_b := s_va;
                when 1      => v_b := s_vb;
                when others => v_b := s_vd;
            end case;
            v_col := c_g(5 downto 0);
            if v_last = '1' then                              -- after the last column, the first once more
                v_col := (others => '0');
            end if;
            s_adr <= v_b & v_col;
            s_sq1 <= unsigned(s_plq);
            s_sq2 <= s_sq1;
            if c_h = 4 then
                s_rb <= s_sq1;
            end if;
            v_t := s_fy(15 downto 9);
            v_d := signed(resize(s_sq2, 9)) - signed(resize(s_sq1, 9));
            case to_integer(c_h) is
                when 4      => s_ma <= v_d;                               s_mb <= s_wa;
                when 5      => s_ma <= not v_d;                           s_mb <= s_wc;
                when 6      => s_ma <= signed(resize(v_t, 9));            s_mb <= v_t;
                when others => s_ma <= signed(resize(not v_t, 9));        s_mb <= not v_t;
            end case;
            s_mpl <= f_mul(s_ma, s_mb(3 downto 0));
            s_mph <= f_mul(s_ma, s_mb(6 downto 4));
            if c_h = 5 then
                s_sum <= signed(resize(s_rb & "10000000", 18));
            else
                s_sum <= s_sum + resize(s_mp, 18);
            end if;
            if c_h = 8 then
                s_wc <= unsigned(s_mp(13 downto 7));
            end if;
            if c_q8 = '1' then
                s_wa <= unsigned(s_mp(13 downto 7));
            end if;
            -- the column x bend, bit by bit, scaled for the walk (d_v = 2 N^2 x value); the first column once more,
            -- unscaled, is where the walk starts
            s_rwe <= '0';
            q_dn  <= '0';
            if c_h = 8 then
                q_b    <= unsigned(s_sum(15 downto 6)) xor (9 downto 0 => s_sw(2));
                q_a    <= (others => '0');
                q_n    <= to_unsigned(10, 4);
                q_col  <= (not c_bk) & c_g(5 downto 0);
                q_last <= v_last;
                if v_last = '1' then
                    q_c <= x_cv;
                else
                    q_c <= x_cf;
                end if;
                if c_run = '0' then
                    q_n <= (others => '0');
                end if;
            elsif q_n /= 0 then
                v_q := resize(q_a, 13);
                if q_b(0) = '1' then
                    v_q := v_q + resize(q_c, 13);
                end if;
                q_a  <= v_q(12 downto 1);
                q_b  <= v_q(0) & q_b(9 downto 1);
                q_n  <= q_n - 1;
                if q_n = 1 then
                    q_dn <= '1';
                end if;
            end if;
            q_dt <= s_ln(0) & s_ln(1) & s_ln(2) & '0';
            v_r := q_a & q_b(9 downto 8);
            s_rwa <= q_col(6) & '0' & q_col(5 downto 0);
            s_rwd <= v_r(11 downto 0);
            if q_dn = '1' then
                if q_last = '1' then                          -- (the last bits of it: a dither from line to line)
                    d_ini <= signed(resize(v_r, 15)) + resize(x_k, 15) + signed(resize(q_dt, 15));
                else
                    s_rwe <= '1';
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The walk along the line. R = the plan's columns on this line, scaled. Inside a cell the slope changes evenly:
    --   d_v += d_s;  d_s += 2 e(g), or e(g) + e(g + 1) where a cell ends;  e(g) = R(g+1) - 2 R(g) + R(g-1)
    -- d_v = (bend + 2 x spread) x 4096 x 2 ^ (9, SD 7)
    ---------------------------------------------------------------------------
    p_walk : process(clk)
        variable v_tk : std_logic;
    begin
        if rising_edge(clk) then
            d_g <= d_g(3 downto 1) & w_go;
            if w_go = '1' then
                w_s <= (others => '0');
                w_h <= s_cm1 - 5;
            else
                w_s <= w_s(10 downto 1) & '1';
                if w_h = s_cm1 then
                    w_h <= (others => '0');
                else
                    w_h <= w_h + 1;
                end if;
            end if;
            v_tk := '0';
            if w_h = 4 and w_s(11) = '1' then
                v_tk := '1';
            end if;
            if w_go = '1' then
                d_rp <= (others => '0');
            elsif (d_g(1) = '1' or d_g(2) = '1' or v_tk = '1')
                  and not (d_rp(5 downto 2) = "1111" and d_rp(1 downto 0) = "11")
                  and not (s_vc(1) = '1' and d_rp = 59) then
                d_rp <= d_rp + 1;
            end if;
            d_rq <= unsigned(s_rwq(11 downto 0));
            if d_g(3) = '1' or d_g(4) = '1' or v_tk = '1' then
                d_rl <= d_rq;
                d_dn <= signed(resize(d_rq, 13)) - signed(resize(d_rl, 13));
            end if;
            d_t1 <= d_g(4) or v_tk;
            d_t2 <= d_t1;
            if d_g(3) = '1' then
                d_dl <= (others => '0');
            elsif d_t1 = '1' then
                d_dl <= d_dn;
                d_en <= resize(d_dn, 14) - resize(d_dl, 14);
            end if;
            if d_t2 = '1' then
                d_es <= resize(d_ec, 15) + resize(d_en, 15);
            end if;
            if w_s(9) = '0' then
                d_ec <= (others => '0');
                d_s  <= (others => '0');
            elsif w_h = 2 then
                d_ec <= d_en;
                d_s  <= d_s + resize(d_es, 18);
            else
                d_s  <= d_s + resize(d_ec & '0', 18);
            end if;
            if w_s(10) = '0' then
                if s_vc(1) = '1' then
                    d_v <= shift_left(resize(d_ini, 23), 7);
                else
                    d_v <= shift_left(resize(d_ini, 23), 9);
                end if;
            else
                d_v <= d_v + resize(d_s, 23);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- ENGINE.  One line of complex numbers on 960 bins of 2 pixels (640 at 720p, 640 of 3 pixels at 1080i, 360 at SD),
    -- stepped twice a line by leapfrog.  With x = (-r, i, r, -i, -r, i ..) every half step is the same sum,
    --     next = H x this - the one before,    H = bend + 2 a - a (left + right)
    -- so nothing depends on a sign and plain truncation cannot drift.  The one shared rounding that matters is the feed's.
    -- Six bins of padding (the edge bin repeated) stand at each end.
    --
    -- Times, in e_ce clocks after the wave's word of a bin is in f_f:  3 first half step, 10 second, 17 third, 24 fourth;
    -- 28 written back (wd);  34 brightness g_m;  38 feed g_k;  37 .. 44 way of travel -> colour;  49 s_ey, s_eu, s_ev
    ---------------------------------------------------------------------------
    p_ce : process(clk)
        variable v_c : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            e_3 <= '0';
            if s_vc = "00" and s_il = '1' then
                e_3 <= '1';
            end if;
            if s_vc = "00" and s_il = '0' then
                e_nm1 <= to_unsigned(959, 10);
            elsif s_vc(1) = '0' then
                e_nm1 <= to_unsigned(639, 10);
            else
                e_nm1 <= to_unsigned(359, 10);
            end if;
            if g_go = '1' or e_3 = '0' or e_c3 = 2 then
                v_c := "00";
            else
                v_c := e_c3 + 1;
            end if;
            e_c3 <= v_c;
            e_ce <= '1';
            if v_c = 2 then
                e_ce <= '0';
            end if;
            if g_go = '1' then
                e_ph <= '0';
            elsif e_ce = '1' then
                e_ph <= not e_ph;
            end if;
            if g_go = '1' then
                e_lc <= (others => '0');
            elsif e_lc /= 127 then
                e_lc <= e_lc + 1;
            end if;
            w_go <= '0';
            if (e_3 = '0' and e_lc = 46) or (e_3 = '1' and e_lc = 20) then
                w_go <= '1';
            end if;
            e_l0 <= '0';
            if s_l0 = '1' then
                e_l0 <= '1';
            end if;
        end if;
    end process;

    p_rpsi : process(clk)
    begin
        if rising_edge(clk) then
            if e_we = '1' then
                r_psi(to_integer(e_ph & e_wx)) <= std_logic_vector(wd);
            end if;
            if e_ce = '1' then
                q_psi <= r_psi(to_integer(e_ra));
            end if;
        end if;
    end process;
    e_we <= '1' when (l_on = '0' and e_wr = '1') or (l_on = '1' and (l_q = 6 or (l_q = 1 and l_st = '1'))) else '0';

    -- what every half step takes away again, and the light on its way to its colour: out seven clocks after it went in
    p_rng : process(clk)
    begin
        if rising_edge(clk) then
            if e_ce = '1' then
                e_rp <= e_rp + 1;
                r_ra(to_integer(e_rp)) <= std_logic_vector(s1(4)) & v_ton(7 downto 4);
                r_rb(to_integer(e_rp)) <= std_logic_vector(s2(4)) & v_ton(3 downto 0);
                q_ra <= r_ra(to_integer(e_rp - 6));
                q_rb <= r_rb(to_integer(e_rp - 6));
            end if;
        end if;
    end process;
    v_ton <= q_ton xor (7 downto 0 => s_sw(3));

    p_rgk : process(clk)
    begin
        if rising_edge(clk) then
            if e_wr = '1' and e_ph = '1' then
                r_gk(to_integer(e_wg)) <= std_logic_vector(g_k);
            end if;
            if e_ce = '1' then
                q_gk <= r_gk(to_integer(e_ra(9 downto 0)));
            end if;
        end if;
    end process;

    p_rtl : process(clk)
    begin
        if rising_edge(clk) then
            if e_ph = '1' then
                r_tl(to_integer(t_ux)) <= std_logic_vector(t_nw);
            end if;
            if e_ce = '1' then
                q_tl <= r_tl(to_integer(t_ra));
            end if;
        end if;
    end process;

    p_rown : process(clk)
    begin
        if rising_edge(clk) then
            -- (u and v take turns by pixel; a bin is 2 or 3 pixels, so u first is picked by the pixel, not by the bin)
            if s_x(0) = '0' then
                r_own(to_integer(t_ux(7 downto 0))) <= std_logic_vector(s_uf(9 downto 2)) & std_logic_vector(s_ug(9 downto 2));
            end if;
            if s_av(10) = '1' then
                s_uf <= s_ug + resize(shift_right(resize(s8_c, 11) - resize(s_ug, 11), 2), 10);
                s_ug <= s_uf;
            end if;
            if e_ce = '1' then
                q_own <= r_own(to_integer(e_wg(7 downto 0)));
            end if;
        end if;
    end process;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            if e_ce = '1' then
                q_sin   <= C_SIN(to_integer((s_sw(0) or not l_on) & (l_th(7 downto 0) xor (7 downto 0 => l_th(8)))));
                q_log   <= C_LOG(to_integer(j_a));
                q_ton   <= C_TON(to_integer(i_a));
                q_col16 <= C_COL(to_integer(s_h4(9 downto 7) & j_sn & j_ix));
            end if;
        end if;
    end process;

    p_eng : process(clk)
        variable v_a, v_b : unsigned(9 downto 0);
        variable v_s   : signed(8 downto 0);
        variable v_y   : unsigned(10 downto 0);
        variable v_m   : unsigned(10 downto 0);
        variable v_t   : unsigned(8 downto 0);
        variable v_own, v_duo : std_logic;
        variable v_f   : signed(10 downto 0);
        variable v_d   : signed(8 downto 0);
    begin
        if rising_edge(clk) then
            v_own := '0'; v_duo := '0';
            if s_h4(9 downto 7) = "001" then v_own := '1'; end if;
            if s_h4(9 downto 7) = "010" then v_duo := '1'; end if;
            if e_ce = '1' then
                ---------------------------------------------------------------
                -- where we are on the line
                ---------------------------------------------------------------
                if (e_3 = '0' and e_lc = 37) or (e_3 = '1' and e_lc = 1) then
                    e_kb <= (others => '0');
                    e_rx <= (others => '0');
                    e_wx <= (others => '0');
                    e_rg <= '0';
                    e_wr <= '0';
                elsif e_ph = '1' then
                    if e_kb(10) = '0' then
                        e_kb <= e_kb + 1;
                    end if;
                    if e_kb = 5 then
                        e_rg <= '1';
                    end if;
                    if e_kb = 22 then
                        e_wr <= '1';
                    end if;
                    if e_rg = '1' and e_rx /= e_nm1 then
                        e_rx <= e_rx + 1;
                    end if;
                end if;
                if e_ph = '1' then
                    e_rx1 <= e_rx;
                    e_rx2 <= e_rx1;
                    e_ra  <= '0' & e_rx2;
                else
                    e_ra  <= '1' & e_rx;
                end if;
                e_wg <= e_wx - 5;

                ---------------------------------------------------------------
                -- the word, with what the line above decided to feed it: x (1 + g_k / 256)
                ---------------------------------------------------------------
                f_q <= signed(q_psi);
                if e_l0 = '1' then
                    f_g <= (others => '0');
                else
                    f_g <= signed(q_gk);
                end if;
                f_pa <= f_mul(f_q, unsigned(f_g(3 downto 0)));
                f_q1 <= f_q;
                f_gh <= f_g(7 downto 4);
                f_pb <= f_mac(f_pa(15 downto 4), f_q1, f_gh);
                f_q2 <= f_q1;
                f_f  <= f_addc(f_q2, f_pb(15 downto 4), f_pb(3));

                ---------------------------------------------------------------
                -- half steps 1, 2 (unit 1) and 3, 4 (unit 2)
                ---------------------------------------------------------------
                if e_ph = '1' and e_kb(0) = '1' then
                    if s_vc(1) = '1' then
                        vc(0) <= d_v(20 downto 11);
                    else
                        vc(0) <= d_v(22 downto 13);
                    end if;
                    vc(1 to 5) <= vc(0 to 4);
                end if;
                s1(1 to 4) <= s1(0 to 3);
                s2(1 to 4) <= s2(0 to 3);
                if e_ph = '0' then
                    s1(0) <= f_f;      s2(0) <= ua1;
                    vm1   <= vc(0);    vm2   <= vc(3);
                    bs1   <= not signed(q_ra(15 downto 4));
                    bs2   <= not signed(q_rb(15 downto 4));
                else
                    s1(0) <= ua1;      s2(0) <= ua2;
                    vm1   <= vc(1);    vm2   <= vc(5);
                    bs1   <= not f_f;
                    bs2   <= not signed(q_ra(15 downto 4));
                end if;
                sm1  <= resize(s1(0), 13) + resize(s1(4), 13);
                pva1 <= f_mul(s1(2), unsigned(vm1(4 downto 0)));
                vh1  <= vm1(9 downto 5);
                pv1  <= resize(f_mac(pva1(16 downto 5), s1(3), vh1), 18);
                pal1 <= f_hi(f_mul(sm1, x_aa(3 downto 0)), 13);
                pah1 <= f_mul(sm1, x_aa(6 downto 4));
                w1   <= (pv1(16 downto 0) & '0') - resize(pal1, 18) - resize(pah1, 18);
                ua1  <= w1(15 downto 4) + bs1;

                sm2  <= resize(s2(0), 13) + resize(s2(4), 13);
                pva2 <= f_mul(s2(2), unsigned(vm2(4 downto 0)));
                vh2  <= vm2(9 downto 5);
                pv2  <= resize(f_mac(pva2(16 downto 5), s2(3), vh2), 18);
                pal2 <= f_hi(f_mul(sm2, x_aa(3 downto 0)), 13);
                pah2 <= f_mul(sm2, x_aa(6 downto 4));
                w2   <= (pv2(16 downto 0) & '0') - resize(pal2, 18) - resize(pah2, 18);
                ua2  <= w2(15 downto 4) + bs2;

                -- a little smoothing on the real part (the wave turns it into both): + (left + right - 2 x) / 128
                dl <= resize(sm2, 14) - resize(s2(3) & '0', 14);
                rw <= f_addc(s2(4), resize(dl(13 downto 7), 12), dl(6));
                if e_ph = '1' then
                    wd <= rw or resize(l_m, 12);
                else
                    wd <= ua2 or resize(l_m, 12);
                end if;
                if l_on = '1' then
                    ua2 <= (others => '0');
                    rw  <= (others => '0');
                end if;

                ---------------------------------------------------------------
                -- |psi|^2 (256 = 1), and the feed for the next line: (target - |psi|^2) x feed
                ---------------------------------------------------------------
                g_ab  <= unsigned(wd(10 downto 2) xor (8 downto 0 => wd(11)));
                g_sa  <= f_mulu(g_ab, g_ab(4 downto 0));
                g_ab1 <= g_ab;
                g_sq  <= resize(f_macu(g_sa(13 downto 5), g_ab1, g_ab1(8 downto 5)), 14);
                if e_ph = '1' then
                    g_ac <= resize(g_sq, 15);
                    g_ov <= g_ac(11) or g_ac(12) or g_ac(13);
                    if g_ac(13 downto 11) /= "000" then
                        g_m <= (others => '1');
                    else
                        g_m <= g_ac(10 downto 1);
                    end if;
                else
                    g_ac <= g_ac + resize(g_sq, 15);
                end if;
                g_e <= signed(resize(t_t, 11)) - signed(resize(g_m, 11));
                if g_e(10) = '1' and g_e(9 downto 8) /= "11" then
                    g_ec <= to_signed(-256, 9);
                elsif g_e(10) = '0' and g_e(9 downto 8) /= "00" then
                    g_ec <= to_signed(255, 9);
                else
                    g_ec <= g_e(8 downto 0);
                end if;
                g_p   <= f_mul(g_ec, x_g);
                g_ov1 <= g_ov;
                g_ov2 <= g_ov1;
                g_ov3 <= g_ov2;
                if g_ov3 = '1' or (g_p(14) = '1' and g_p(13) = '0') then
                    g_k <= to_signed(-64, 8);
                elsif g_p(14) = '0' and g_p(13) = '1' then
                    g_k <= to_signed(63, 8);
                else
                    g_k <= g_p(14 downto 7);
                end if;

                ---------------------------------------------------------------
                -- the light that feeds it: the live picture, one pole across and one down, then a curve (about light ^ 1.3)
                ---------------------------------------------------------------
                if s_av(10) = '1' then
                    t_h <= unsigned(signed(t_h) + resize(shift_right(signed(resize(s_l, 11)) - signed(resize(t_h, 11)), 2), 10));
                end if;
                if (s_av(10) or s_av(14)) = '0' then
                    t_ux <= to_unsigned(1022, 10);
                elsif e_ph = '1' then
                    t_ux <= t_ux + 1;
                end if;
                if e_ph = '0' then
                    t_ra <= t_ux + 2;
                    t_o  <= unsigned(q_tl);
                    if e_l0 = '1' then
                        t_nw <= t_o2 + unsigned(t_d(7 downto 0));
                    elsif s_vc = "00" and s_il = '0' then
                        t_nw <= t_o2 + unsigned(resize(t_d(8 downto 2), 8));
                    else
                        t_nw <= t_o2 + unsigned(t_d(8 downto 1));
                    end if;
                else
                    t_ra <= e_wx;
                    t_e  <= unsigned(q_tl);
                    t_o2 <= t_o;
                    t_d  <= signed(resize(t_h(9 downto 2), 9)) - signed(resize(t_o, 9));
                end if;
                t_a <= t_e - t_e(7 downto 2) + 13;
                if t_e(7 downto 5) >= 3 then
                    t_b <= t_e - 96;
                else
                    t_b <= (others => '0');
                end if;
                v_t := resize(t_b, 9) + resize(t_b(7 downto 3), 9);
                t_t <= resize(t_a, 9) + resize(v_t(8 downto 1), 9);

                if e_ph = '1' then
                    o_u <= signed(q_own(15 downto 8));
                    o_v <= signed(q_own(7 downto 0));
                end if;

                ---------------------------------------------------------------
                -- sines: in blanking the lamp's top line, e^(i (phase + diff)) + e^(i (phase - diff)), from the lamp's place to
                -- the right and then to the left; at the start of a line the shown wave's; else the lamp's swing
                ---------------------------------------------------------------
                l_q <= l_q + 1;
                if l_on = '1' then
                    v_a := l_f(19 downto 10);
                    v_b := l_de(11 downto 2) xor (9 downto 0 => l_q(0));
                elsif e_kb(10) = '1' then
                    v_a := x_tau(19 downto 10);
                    v_b := x_tau(18 downto 9);
                else
                    v_a := x_ph(15 downto 6);
                    v_b := (others => '0');
                end if;
                v_a := v_a + v_b;
                if (l_on = '1' and l_q(1) = '1') or (l_on = '0' and e_kb(10) = '0' and e_ph = '1') then
                    v_a(9 downto 8) := (v_a(9) xnor v_a(8)) & (not v_a(8));      -- - a quarter turn: sine -> - cosine
                end if;
                l_th <= v_a;
                l_n  <= l_th(9);
                if l_n = '1' then
                    l_s <= -signed('0' & q_sin);
                else
                    l_s <= signed('0' & q_sin);
                end if;
                if l_on = '0' then
                    l_m <= (others => '0');
                elsif l_q = 3 or l_q = 5 then
                    l_m <= resize(l_s, 10);
                elsif l_q = 4 or l_q = 6 then
                    l_m <= l_m + resize(l_s, 10);
                end if;
                if e_kb = 4 then
                    if e_ph = '1' then
                        h_s <= l_s(8 downto 2);
                    else
                        h_c <= l_s(8 downto 2);
                    end if;
                end if;

                if l_on = '1' then
                    if l_q = 4 then
                        l_f  <= l_f + l_df;
                        l_df <= l_df + x_dd;
                        l_de <= l_de + x_de;
                        l_st <= '1';
                    end if;
                    if l_q = 1 and l_st = '1' then
                        if e_wx(9 downto 5) = "11111" then
                            l_q  <= (others => '0');
                            l_st <= '0';
                            l_dn <= '1';
                            l_on <= not l_dn;
                            if l_dn = '0' then                       -- (else it stays parked off the line)
                                e_wx <= x_cx;
                            end if;
                            l_f  <= (others => '0');
                            l_df <= resize(x_dd(13 downto 1), 20);
                            l_de <= not (x_tau(17 downto 6) and (11 downto 0 => s_sw(0)));
                        elsif l_dn = '1' then
                            e_wx <= e_wx - 1;
                        else
                            e_wx <= e_wx + 1;
                        end if;
                    end if;
                elsif e_ph = '0' and l_tq /= x_ltg then
                    l_tq <= x_ltg;
                    l_on <= '1';
                    l_dn <= '0';
                    l_st <= '0';
                    l_q  <= (others => '0');
                    e_wx <= x_cx;
                    l_f  <= (others => '0');
                    l_df <= resize(x_dd(13 downto 1), 20);
                    l_de <= x_tau(17 downto 6) and (11 downto 0 => s_sw(0));
                elsif e_ph = '1' and e_wr = '1' and e_wx(9 downto 5) /= "11111" and e_kb(10) = '0' then
                    e_wx <= e_wx + 1;
                end if;
                if e_kb(10 downto 1) = 0 then                    -- the start of a line: comes last, the short lines still count here
                    e_wx <= (others => '0');
                end if;

                ---------------------------------------------------------------
                -- the wave as it stands now: f = i sin + (-r)(-cos), its size and sign
                ---------------------------------------------------------------
                if e_ph = '1' then h_x <= h_c; else h_x <= h_s; end if;
                h_w  <= wd(11 downto 2);
                h_xh <= h_x(6 downto 3);
                h_pa <= f_mul(wd(11 downto 2), unsigned(h_x(2 downto 0)));
                h_p  <= f_mac(h_pa(12 downto 3), h_w, h_xh);
                if e_ph = '0' then
                    h_f  <= resize(h_p, 15);
                    v_f  := h_f(13 downto 3) xor (10 downto 0 => h_f(14));
                    h_ng <= h_f(14);
                    if v_f(10 downto 8) /= "000" then
                        h_m <= (others => '1');
                    else
                        h_m <= unsigned(v_f(7 downto 0));
                    end if;
                    -- what is shown, on its way through 1 - exp(- light)
                    h_n1 <= h_ng;
                    if s_sw(1) = '1' then
                        if g_m(9) = '1' then
                            i_a <= to_unsigned(255, 9);
                        else
                            i_a <= '0' & g_m(8 downto 1);
                        end if;
                    elsif h_ng = '1' and v_duo = '0' then
                        i_a <= "100000000";
                    else
                        i_a <= '1' & h_m;
                    end if;
                else
                    h_f    <= h_f + resize(h_p, 15);
                end if;

                ---------------------------------------------------------------
                -- which way the light travels: (r di - i dr) / |psi|^2 across the line, as a difference of two logs
                ---------------------------------------------------------------
                j_d(0) <= wd(11 downto 3);
                j_d(1 to 4) <= j_d(0 to 3);
                j_df <= resize(j_d(0), 10) - resize(j_d(4), 10);
                if e_ph = '1' then j_x <= j_d(1)(8 downto 1); else j_x <= j_d(3)(8 downto 1); end if;
                j_pa <= f_mul(j_df, unsigned(j_x(3 downto 0)));
                j_dd <= j_df;
                j_xh <= j_x(7 downto 4);
                j_p  <= f_mac(j_pa(13 downto 4), j_dd, j_xh);
                j_l  <= unsigned(q_log);
                j_l1 <= j_l;
                if e_ph = '0' then
                    j_j <= resize(j_p, 15);
                    if j_j(13 downto 8) /= (13 downto 8 => j_j(14)) then
                        j_m <= (others => '1');
                    else
                        j_m <= unsigned(j_j(7 downto 0) xor (7 downto 0 => j_j(14))) & '0';
                    end if;
                    if v_duo = '1' then j_sg(0) <= h_n1; else j_sg(0) <= j_j(14); end if;
                    j_sg(1 to 2) <= j_sg(0 to 1);
                    j_a <= j_ml;
                    j_r <= signed(resize(j_l, 9)) - signed(resize(j_l1, 9));
                else
                    j_j <= j_j - resize(j_p, 15);
                    v_m := resize(g_m, 11) + 15;
                    if v_m(10 downto 9) /= "00" then
                        j_ml <= (others => '1');
                    else
                        j_ml <= v_m(8 downto 0);
                    end if;
                    j_a <= j_m;
                    v_d := j_r + signed'("0000010" & (e_kb(0) xor s_ln(0)) & s_ln(0));
                    if v_d(8) = '0' then
                        j_ix <= (others => '1');
                    elsif v_d(7) = '0' then
                        j_ix <= (others => '0');
                    else
                        j_ix <= unsigned(v_d(6 downto 2));
                    end if;
                    j_sn <= j_sg(2);
                    c_c  <= q_col16;
                end if;

                ---------------------------------------------------------------
                -- colour x light
                ---------------------------------------------------------------
                if v_own = '1' then
                    if e_ph = '0' then c_m <= o_u; else c_m <= o_v; end if;
                else
                    if e_ph = '0' then c_m <= shift_left(resize(signed(c_c(9 downto 5)), 8), 3); else c_m <= shift_left(resize(signed(c_c(4 downto 0)), 8), 3); end if;
                end if;
                if e_ph = '0' then
                    i_l <= unsigned(q_ra(3 downto 0)) & unsigned(q_rb(3 downto 0));
                end if;
                i_h  <= i_l(7 downto 4);
                c_m1 <= c_m;
                c_pa <= f_mul(c_m, i_l(3 downto 0));
                c_pb <= resize(f_mul_add(c_pa(11 downto 4), c_m1, i_h), 16);
                if e_ph = '1' then
                    y_l  <= f_mulu(i_l, unsigned(c_c(12 downto 10)));
                    v_y := resize(y_p(13 downto 4), 11) + resize(y_ho, 11);
                    if v_y(10) = '1' then
                        y_s <= (others => '1');
                    else
                        y_s <= v_y(9 downto 0);
                    end if;
                    y_ho <= (others => '0');
                    if i_l >= 204 then
                        y_ho <= shift_left(i_l - 204, 2);
                    end if;
                    c_uh <= c_pb(11 downto 2);
                else
                    y_p  <= f_macu(y_l(10 downto 3), i_l, unsigned(c_c(15 downto 13))) & y_l(2 downto 0);
                    s_ey <= y_s;
                    s_eu <= c_uh;
                    s_ev <= c_pb(11 downto 2);
                end if;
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
            if o_av(0) = '1' then                                             -- (outside the line the last pixel stays)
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
            if o_av(2) = '0' then                                             -- the first pixel is its own neighbour on the left, as the last is on the right
                s_oy2 <= s_oy0;
                s_ou2 <= s_ou0;
                s_ov2 <= s_ov0;
            else
                s_oy2 <= s_oy1;
                s_ou2 <= s_ou1;
                s_ov2 <= s_ov1;
            end if;

            -- C_E + 4 (inside the program U is Cb and V is Cr; the hardware has them the other way round)
            if o_av(3) = '1' then
                s_out.y <= std_logic_vector(s_oyf + 64);
                s_out.u <= (not s_ovf(9)) & std_logic_vector(s_ovf(8 downto 0));
                s_out.v <= (not s_ouf(9)) & std_logic_vector(s_ouf(8 downto 0));
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= o_av(3);
            s_out.field_n <= o_sy(4)(2);
            s_out.vsync_n <= o_sy(4)(1);
            s_out.hsync_n <= o_sy(4)(0);
        end if;
    end process;

    data_out <= s_out;

end architecture;
