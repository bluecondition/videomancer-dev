-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- PELAGIC: an ocean without end under a sun that goes round. After "very fast procedural ocean" by afl_ext, 2017 - 2024 (MIT License):
-- the waves exp(sin - 1), their drag, the Fresnel mirror and the sky's colours are that shader's idea; the way they are worked out is new.
--
--   A scan line of water is one step of the ray's march. The point where a line meets the still sea lies rho = height / slope away; what the
--   waves were one line higher moves it nearer or further (r_hb: a height for every second column, line above and this one meet half way).
--   A column is 4 pixels, and in its 4 clocks four units work out four waves each: 16 waves, height and both slopes.
--   Above the horizon the same waves draw clouds, or the camera is the sky (Video). What stands in the sky is kept, coarsely, for the water's mirror.
--
--   p_tid, p_gavid, p_in, p_cpu, p_out   the shell: timing class, avid, input, a tiny processor for what happens once a field, output
--   p_seq     between the lines: 1 / slope, then every wave's phase, step and fading weights for the next line (r_pa, r_pb in every unit)
--   g_u       the four units: phase ring, shift by the height, wave table, weights
--   p_geo     one multiplier for four products a column: where the mirrored ray points, how far that is from the sun
--   p_mix     one multiplier for sky, water and cloud, one for the sun; Y, U, V in turns.   p_col  straight lines between the columns
--
-- "X" = s_x, the clocks since the line's first column; a column's number c = X / 4. "sN" = N clocks after a column's sums are ready: X = 4 c + 19 + N,
-- so clock sN has X(1 .. 0) = N - 1. A pixel leaves p_out at X = its place + 54, which is C_LAT clocks after data_in carried it.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture pelagic of program_top is

    constant C_LAT : natural := 60;            -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)

    ---------------------------------------------------------------------------
    -- Helpers
    ---------------------------------------------------------------------------
    -- acc + a x g, one add row per bit of g, for a product in two halves: the second half starts with what the first one left over its low bits
    function f_rows(c : signed; a : signed; g : unsigned) return signed is
        constant n : natural := a'length;
        constant m : natural := g'length;
        variable aa  : signed(n downto 0);
        variable gg  : unsigned(m - 1 downto 0);
        variable acc : signed(n downto 0);
        variable lo  : signed(m - 1 downto 0);
        variable r   : signed(n + m downto 0);
    begin
        aa  := resize(a, n + 1);
        gg  := g;
        acc := resize(c, n + 1);
        for k in 0 to m - 1 loop
            if gg(k) = '1' then
                acc := acc + aa;
            end if;
            lo(k) := acc(0);
            acc := shift_right(acc, 1);
        end loop;
        r := acc & lo;
        return r;
    end function;

    -- the same, only the low bits: p + (a x g) * 2 ** s, modulo the length of p
    function f_low(p : unsigned; a : unsigned; g : unsigned; s : natural) return unsigned is
        constant w : natural := p'length;
        variable r  : unsigned(w - 1 downto 0);
        variable aa : unsigned(w - 1 downto 0);
        variable gg : unsigned(g'length - 1 downto 0);
    begin
        r := p; aa := resize(a, w); gg := g;
        for k in 0 to g'length - 1 loop
            if gg(k) = '1' then
                r(w - 1 downto k + s) := r(w - 1 downto k + s) + aa(w - 1 - k - s downto 0);
            end if;
        end loop;
        return r;
    end function;

    function f_xor(a : signed; s : std_logic) return signed is
        variable r : signed(a'length - 1 downto 0);
    begin
        r := a;
        for k in r'range loop
            r(k) := r(k) xor s;
        end loop;
        return r;
    end function;

    type t_r16 is array (0 to 255) of std_logic_vector(15 downto 0);
    type t_r8  is array (0 to 511) of std_logic_vector(7 downto 0);
    type t_s16 is array (0 to 511) of std_logic_vector(15 downto 0);
    attribute no_rw_check : boolean;

    ---------------------------------------------------------------------------
    -- Tables
    ---------------------------------------------------------------------------
    -- a wave, once round: exp(1.5 (sin - 1)) without its mean (high byte), its slope (low byte)
    constant C_WAVE : t_r16 := (
        x"E43F", x"E642", x"E744", x"E946", x"EB49", x"ED4B", x"EF4E", x"F150",
        x"F353", x"F656", x"F858", x"FA5B", x"FD5D", x"FF60", x"0262", x"0465",
        x"0767", x"0A6A", x"0D6C", x"106E", x"1370", x"1672", x"1974", x"1C76",
        x"1F78", x"2279", x"257B", x"297C", x"2C7D", x"2F7E", x"337E", x"367F",
        x"397F", x"3D7F", x"407F", x"437E", x"477D", x"4A7C", x"4D7B", x"5179",
        x"5477", x"5775", x"5A72", x"5D70", x"606C", x"6369", x"6565", x"6861",
        x"6B5D", x"6D58", x"6F54", x"714E", x"7349", x"7544", x"773E", x"7938",
        x"7A32", x"7B2B", x"7C25", x"7D1E", x"7E18", x"7E11", x"7F0A", x"7F03",
        x"7FFD", x"7FF6", x"7EEF", x"7EE8", x"7DE2", x"7CDB", x"7BD5", x"7ACE",
        x"79C8", x"77C2", x"75BC", x"73B7", x"71B2", x"6FAC", x"6DA8", x"6BA3",
        x"689F", x"659B", x"6397", x"6094", x"5D90", x"5A8E", x"578B", x"5489",
        x"5187", x"4D85", x"4A84", x"4783", x"4382", x"4081", x"3D81", x"3981",
        x"3681", x"3382", x"2F82", x"2C83", x"2984", x"2585", x"2287", x"1F88",
        x"1C8A", x"198C", x"168E", x"1390", x"1092", x"0D94", x"0A96", x"0799",
        x"049B", x"029E", x"FFA0", x"FDA3", x"FAA5", x"F8A8", x"F6AA", x"F3AD",
        x"F1B0", x"EFB2", x"EDB5", x"EBB7", x"E9BA", x"E7BC", x"E6BE", x"E4C1",
        x"E2C3", x"E1C5", x"DFC7", x"DECA", x"DCCC", x"DBCE", x"DAD0", x"D8D2",
        x"D7D3", x"D6D5", x"D5D7", x"D4D9", x"D3DA", x"D2DC", x"D1DD", x"D0DF",
        x"CFE0", x"CEE2", x"CDE3", x"CDE4", x"CCE6", x"CBE7", x"CBE8", x"CAE9",
        x"C9EA", x"C9EB", x"C8EC", x"C8ED", x"C7EE", x"C7EF", x"C6F0", x"C6F0",
        x"C6F1", x"C5F2", x"C5F3", x"C4F3", x"C4F4", x"C4F5", x"C4F5", x"C3F6",
        x"C3F6", x"C3F7", x"C2F7", x"C2F8", x"C2F8", x"C2F9", x"C2F9", x"C2FA",
        x"C1FA", x"C1FB", x"C1FB", x"C1FC", x"C1FC", x"C1FC", x"C1FD", x"C1FD",
        x"C0FD", x"C0FE", x"C0FE", x"C0FE", x"C0FF", x"C0FF", x"C0FF", x"C000",
        x"C000", x"C001", x"C001", x"C001", x"C002", x"C002", x"C002", x"C003",
        x"C103", x"C103", x"C104", x"C104", x"C104", x"C105", x"C105", x"C106",
        x"C206", x"C207", x"C207", x"C208", x"C208", x"C209", x"C309", x"C30A",
        x"C30A", x"C40B", x"C40B", x"C40C", x"C40D", x"C50D", x"C50E", x"C60F",
        x"C610", x"C610", x"C711", x"C712", x"C813", x"C814", x"C915", x"C916",
        x"CA17", x"CB18", x"CB19", x"CC1A", x"CD1C", x"CD1D", x"CE1E", x"CF20",
        x"D021", x"D123", x"D224", x"D326", x"D427", x"D529", x"D62B", x"D72D",
        x"D82E", x"DA30", x"DB32", x"DC34", x"DE36", x"DF39", x"E13B", x"E23D");
    -- 0: how much of the water's own colour shows (256 - mirror); 256: the glow round the sun; 384: twice the place (clouds)
    constant C_TBL : t_r8 := (
        x"03", x"08", x"0C", x"11", x"15", x"19", x"1D", x"22", x"26", x"2A", x"2E", x"32", x"35", x"39", x"3D", x"41",
        x"44", x"48", x"4B", x"4F", x"52", x"55", x"59", x"5C", x"5F", x"62", x"65", x"68", x"6B", x"6E", x"71", x"74",
        x"76", x"79", x"7C", x"7E", x"81", x"83", x"86", x"88", x"8B", x"8D", x"8F", x"91", x"94", x"96", x"98", x"9A",
        x"9C", x"9E", x"A0", x"A2", x"A3", x"A5", x"A7", x"A9", x"AB", x"AC", x"AE", x"AF", x"B1", x"B3", x"B4", x"B5",
        x"B7", x"B8", x"BA", x"BB", x"BC", x"BE", x"BF", x"C0", x"C1", x"C2", x"C4", x"C5", x"C6", x"C7", x"C8", x"C9",
        x"CA", x"CB", x"CC", x"CD", x"CE", x"CE", x"CF", x"D0", x"D1", x"D2", x"D2", x"D3", x"D4", x"D5", x"D5", x"D6",
        x"D7", x"D7", x"D8", x"D9", x"D9", x"DA", x"DA", x"DB", x"DB", x"DC", x"DC", x"DD", x"DD", x"DE", x"DE", x"DF",
        x"DF", x"E0", x"E0", x"E0", x"E1", x"E1", x"E2", x"E2", x"E2", x"E3", x"E3", x"E3", x"E4", x"E4", x"E4", x"E4",
        x"E5", x"E5", x"E5", x"E5", x"E6", x"E6", x"E6", x"E6", x"E7", x"E7", x"E7", x"E7", x"E7", x"E8", x"E8", x"E8",
        x"E8", x"E8", x"E8", x"E9", x"E9", x"E9", x"E9", x"E9", x"E9", x"E9", x"EA", x"EA", x"EA", x"EA", x"EA", x"EA",
        x"EA", x"EA", x"EA", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB",
        x"EC", x"EC", x"EC", x"EC", x"EC", x"EC", x"EC", x"EC", x"EC", x"EC", x"EC", x"EC", x"EC", x"EC", x"EC", x"EC",
        x"EC", x"EC", x"EC", x"EC", x"EC", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED",
        x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED",
        x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED",
        x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED", x"ED",
        x"68", x"65", x"63", x"61", x"5E", x"5C", x"5A", x"57", x"55", x"53", x"51", x"4F", x"4D", x"4B", x"49", x"48",
        x"46", x"44", x"42", x"41", x"3F", x"3D", x"3C", x"3A", x"39", x"37", x"36", x"35", x"33", x"32", x"31", x"30",
        x"2E", x"2D", x"2C", x"2B", x"2A", x"29", x"27", x"26", x"25", x"24", x"23", x"23", x"22", x"21", x"20", x"1F",
        x"1E", x"1D", x"1C", x"1C", x"1B", x"1A", x"19", x"19", x"18", x"17", x"17", x"16", x"15", x"15", x"14", x"14",
        x"13", x"12", x"12", x"11", x"11", x"10", x"10", x"0F", x"0F", x"0E", x"0E", x"0D", x"0D", x"0D", x"0C", x"0C",
        x"0B", x"0B", x"0B", x"0A", x"0A", x"0A", x"09", x"09", x"08", x"08", x"08", x"08", x"07", x"07", x"07", x"06",
        x"06", x"06", x"06", x"05", x"05", x"05", x"05", x"04", x"04", x"04", x"04", x"03", x"03", x"03", x"03", x"03",
        x"02", x"02", x"02", x"02", x"02", x"02", x"01", x"01", x"01", x"01", x"01", x"01", x"01", x"00", x"00", x"00",
        x"00", x"02", x"04", x"06", x"08", x"0A", x"0C", x"0E", x"10", x"12", x"14", x"16", x"18", x"1A", x"1C", x"1E",
        x"20", x"22", x"24", x"26", x"28", x"2A", x"2C", x"2E", x"30", x"32", x"34", x"36", x"38", x"3A", x"3C", x"3E",
        x"40", x"42", x"44", x"46", x"48", x"4A", x"4C", x"4E", x"50", x"52", x"54", x"56", x"58", x"5A", x"5C", x"5E",
        x"60", x"62", x"64", x"66", x"68", x"6A", x"6C", x"6E", x"70", x"72", x"74", x"76", x"78", x"7A", x"7C", x"7E",
        x"80", x"82", x"84", x"86", x"88", x"8A", x"8C", x"8E", x"90", x"92", x"94", x"96", x"98", x"9A", x"9C", x"9E",
        x"A0", x"A2", x"A4", x"A6", x"A8", x"AA", x"AC", x"AE", x"B0", x"B2", x"B4", x"B6", x"B8", x"BA", x"BC", x"BE",
        x"C0", x"C2", x"C4", x"C6", x"C8", x"CA", x"CC", x"CE", x"D0", x"D2", x"D4", x"D6", x"D8", x"DA", x"DC", x"DE",
        x"E0", x"E2", x"E4", x"E6", x"E8", x"EA", x"EC", x"EE", x"F0", x"F2", x"F4", x"F6", x"F8", x"FA", x"FC", x"FE");
    signal r_tbl : t_r8 := C_TBL;
    -- what the processor hands over: a wave's 8 words, two banks
    --   0 across + down, 1 across a column, 2 phase, 3 phase in the sky, 4 weights, 5 where it fades, 6 weights in the sky, 7 (first three) the heights, the horizon
    signal r_par : t_r16 := (
        x"1ACB", x"0000", x"3B07", x"0217", x"4807", x"01EC", x"5800", x"46E0",
        x"F50B", x"08FF", x"A4AD", x"A9E6", x"30C4", x"01F4", x"4000", x"5E80",
        x"BBE5", x"0F48", x"0F5F", x"4F80", x"2121", x"01FD", x"3000", x"F409",
        x"A05C", x"0957", x"7B45", x"F2A9", x"18A5", x"01DB", x"2800", x"0000",
        x"F6D9", x"FCE9", x"E889", x"9545", x"6C64", x"01D4", x"D800", x"0000",
        x"1CBE", x"F66A", x"5757", x"3A67", x"4CE1", x"01E8", x"A000", x"0000",
        x"41BC", x"F56B", x"C7E5", x"E3F9", x"3483", x"01D2", x"7800", x"0000",
        x"3A90", x"FFC1", x"3A6F", x"9094", x"2004", x"01BA", x"5800", x"0000",
        x"FA85", x"04C8", x"AF39", x"3B98", x"1884", x"01C2", x"1800", x"0000",
        x"DBA3", x"083D", x"268F", x"E02A", x"F2A1", x"01CB", x"F200", x"0000",
        x"CC40", x"052A", x"A0CA", x"7D80", x"C065", x"01A9", x"C000", x"0000",
        x"EB4D", x"F98C", x"1E4D", x"1919", x"AC65", x"01A1", x"A800", x"0000",
        x"0F2C", x"FADD", x"9F86", x"BBFB", x"FC61", x"01B6", x"F800", x"0000",
        x"2355", x"FA40", x"24F9", x"6BDE", x"1E43", x"01A0", x"1A00", x"0000",
        x"1FFB", x"FFBC", x"AF32", x"24D5", x"3A04", x"0189", x"3A00", x"0000",
        x"F515", x"0A2D", x"8771", x"D955", x"3842", x"0190", x"3800", x"0000",
        x"1ACB", x"0000", x"3B07", x"0217", x"4807", x"01EC", x"5800", x"46E0",
        x"F50B", x"08FF", x"A4AD", x"A9E6", x"30C4", x"01F4", x"4000", x"5E80",
        x"BBE5", x"0F48", x"0F5F", x"4F80", x"2121", x"01FD", x"3000", x"F409",
        x"A05C", x"0957", x"7B45", x"F2A9", x"18A5", x"01DB", x"2800", x"0000",
        x"F6D9", x"FCE9", x"E889", x"9545", x"6C64", x"01D4", x"D800", x"0000",
        x"1CBE", x"F66A", x"5757", x"3A67", x"4CE1", x"01E8", x"A000", x"0000",
        x"41BC", x"F56B", x"C7E5", x"E3F9", x"3483", x"01D2", x"7800", x"0000",
        x"3A90", x"FFC1", x"3A6F", x"9094", x"2004", x"01BA", x"5800", x"0000",
        x"FA85", x"04C8", x"AF39", x"3B98", x"1884", x"01C2", x"1800", x"0000",
        x"DBA3", x"083D", x"268F", x"E02A", x"F2A1", x"01CB", x"F200", x"0000",
        x"CC40", x"052A", x"A0CA", x"7D80", x"C065", x"01A9", x"C000", x"0000",
        x"EB4D", x"F98C", x"1E4D", x"1919", x"AC65", x"01A1", x"A800", x"0000",
        x"0F2C", x"FADD", x"9F86", x"BBFB", x"FC61", x"01B6", x"F800", x"0000",
        x"2355", x"FA40", x"24F9", x"6BDE", x"1E43", x"01A0", x"1A00", x"0000",
        x"1FFB", x"FFBC", x"AF32", x"24D5", x"3A04", x"0189", x"3A00", x"0000",
        x"F515", x"0A2D", x"8771", x"D955", x"3842", x"0190", x"3800", x"0000");
    signal r_gs  : t_r16 := (                                                -- the first eight waves' direction across a line
        x"FF09", x"FC00", x"F608", x"F50F", x"E817", x"06B2", x"FD42", x"EEF9",
        x"BC4E", x"B03D", x"3247", x"8150", x"0000", x"0000", x"0000", x"0000",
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
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"FF09", x"FC00", x"F608", x"F50F", x"E817", x"06B2", x"FD42", x"EEF9",
        x"BC4E", x"B03D", x"3247", x"8150", x"0000", x"0000", x"0000", x"0000",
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
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000");
    signal r_sk  : t_r8 := (                                                 -- the clear sky by height: Y, U, V from 128, 256, 384
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"E3", x"DF", x"DB", x"D8", x"D4", x"D1", x"CE", x"CB", x"C8", x"C5", x"C2", x"C0", x"BD", x"BB", x"B8", x"B6",
        x"B4", x"B2", x"B0", x"AE", x"AC", x"AA", x"A9", x"A7", x"A6", x"A4", x"A3", x"A1", x"A0", x"9E", x"9D", x"9C",
        x"9B", x"9A", x"99", x"98", x"97", x"96", x"95", x"94", x"93", x"92", x"91", x"91", x"90", x"8F", x"8F", x"8E",
        x"8D", x"8D", x"8C", x"8B", x"8B", x"8A", x"8A", x"89", x"89", x"89", x"88", x"88", x"87", x"87", x"87", x"86",
        x"86", x"86", x"85", x"85", x"85", x"84", x"84", x"84", x"84", x"83", x"83", x"83", x"83", x"82", x"82", x"82",
        x"82", x"82", x"82", x"81", x"81", x"81", x"81", x"81", x"81", x"81", x"80", x"80", x"80", x"80", x"80", x"80",
        x"80", x"80", x"80", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F",
        x"7F", x"7F", x"7F", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E",
        x"02", x"03", x"04", x"05", x"06", x"06", x"07", x"08", x"09", x"0A", x"0A", x"0B", x"0C", x"0C", x"0D", x"0E",
        x"0E", x"0F", x"0F", x"10", x"10", x"11", x"11", x"12", x"12", x"12", x"13", x"13", x"13", x"14", x"14", x"14",
        x"15", x"15", x"15", x"16", x"16", x"16", x"16", x"17", x"17", x"17", x"17", x"17", x"18", x"18", x"18", x"18",
        x"18", x"19", x"19", x"19", x"19", x"19", x"19", x"19", x"1A", x"1A", x"1A", x"1A", x"1A", x"1A", x"1A", x"1A",
        x"1A", x"1A", x"1A", x"1B", x"1B", x"1B", x"1B", x"1B", x"1B", x"1B", x"1B", x"1B", x"1B", x"1B", x"1B", x"1B",
        x"1B", x"1B", x"1B", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C",
        x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C",
        x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C",
        x"FD", x"FC", x"FB", x"FA", x"FA", x"F9", x"F8", x"F7", x"F6", x"F6", x"F5", x"F4", x"F4", x"F3", x"F2", x"F2",
        x"F1", x"F1", x"F0", x"F0", x"EF", x"EF", x"EE", x"EE", x"EE", x"ED", x"ED", x"EC", x"EC", x"EC", x"EB", x"EB",
        x"EB", x"EB", x"EA", x"EA", x"EA", x"E9", x"E9", x"E9", x"E9", x"E9", x"E8", x"E8", x"E8", x"E8", x"E8", x"E7",
        x"E7", x"E7", x"E7", x"E7", x"E7", x"E7", x"E6", x"E6", x"E6", x"E6", x"E6", x"E6", x"E6", x"E6", x"E6", x"E6",
        x"E5", x"E5", x"E5", x"E5", x"E5", x"E5", x"E5", x"E5", x"E5", x"E5", x"E5", x"E5", x"E5", x"E5", x"E5", x"E4",
        x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E4",
        x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E4",
        x"E4", x"E4", x"E4", x"E4", x"E4", x"E4", x"E3", x"E3", x"E3", x"E3", x"E3", x"E3", x"E3", x"E3", x"E3", x"E3");
    signal r_wc  : t_r8 := (                                                 -- water (0) and clouds (256): V at 127, Y by the height from 128, U at 192
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"F8",
        x"14", x"15", x"17", x"18", x"1A", x"1B", x"1D", x"1F", x"20", x"22", x"23", x"25", x"27", x"28", x"2A", x"2B",
        x"2D", x"2E", x"30", x"32", x"33", x"35", x"36", x"38", x"39", x"3B", x"3D", x"3E", x"40", x"41", x"43", x"45",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"01", x"02", x"04", x"05", x"07", x"09", x"0A", x"0C", x"0D", x"0F", x"10", x"12",
        x"07", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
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
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"FE",
        x"D8", x"D7", x"D6", x"D5", x"D4", x"D3", x"D2", x"D1", x"D0", x"CF", x"CD", x"CC", x"CB", x"CA", x"C9", x"C8",
        x"C7", x"C6", x"C5", x"C4", x"C3", x"C2", x"C1", x"C0", x"BF", x"BD", x"BC", x"BB", x"BA", x"B9", x"B8", x"B7",
        x"FA", x"F9", x"F8", x"F7", x"F6", x"F5", x"F4", x"F3", x"F2", x"F1", x"F0", x"EF", x"EE", x"ED", x"EB", x"EA",
        x"E9", x"E8", x"E7", x"E6", x"E5", x"E4", x"E3", x"E2", x"E1", x"E0", x"DF", x"DE", x"DC", x"DB", x"DA", x"D9",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00");
    signal r_sc  : t_r16 := (                                                -- glow to sun, 8 steps of {U, V, -, Y}; from 32 on the palettes
        x"FFDB", x"0026", x"0000", x"03AB", x"FFDD", x"0023", x"0000", x"03B1",
        x"FFE0", x"0020", x"0000", x"03B6", x"FFE2", x"001D", x"0000", x"03BC",
        x"FFE5", x"001B", x"0000", x"03C2", x"FFE8", x"0018", x"0000", x"03C8",
        x"FFEA", x"0015", x"0000", x"03CD", x"FFED", x"0012", x"0000", x"03D3",
        x"1060", x"5346", x"3F29", x"C420", x"B420", x"EC3F", x"583E", x"A000",
        x"305E", x"67C2", x"5F65", x"E01F", x"347C", x"741F", x"7C00", x"C01F",
        x"1060", x"5346", x"3F29", x"C420", x"1882", x"4FA6", x"5B05", x"E83D",
        x"C03F", x"F83D", x"641A", x"C81E", x"3C7E", x"6BE2", x"5BC5", x"F83D",
        x"2CBA", x"741E", x"7C00", x"043B", x"1882", x"4FA6", x"5B05", x"E83D",
        x"385E", x"6BE3", x"5FE4", x"E83F", x"BC1F", x"081C", x"6FDB", x"B41F",
        x"445E", x"6C01", x"6BE3", x"F43E", x"405C", x"701F", x"7C00", x"F03E",
        x"385E", x"6BE3", x"5FE4", x"E83F", x"D421", x"2F4A", x"4AE7", x"B401",
        x"A801", x"DFE3", x"3769", x"9C00", x"EC21", x"4386", x"5306", x"C001",
        x"0BA5", x"6364", x"77A1", x"C3E2", x"D421", x"2F4A", x"4AE7", x"B401",
        x"D8A1", x"302A", x"4887", x"B840", x"AC20", x"E8A2", x"589A", x"9C00",
        x"0481", x"5825", x"4C27", x"C440", x"04E0", x"5C83", x"7821", x"C060",
        x"D8A1", x"302A", x"4887", x"B840", x"07FE", x"5F04", x"66A3", x"D7FE",
        x"B3FF", x"F3FD", x"6B7C", x"AC00", x"2BFD", x"6F81", x"7342", x"E3FE",
        x"301B", x"77BF", x"7BC0", x"DBFE", x"07FE", x"5F04", x"66A3", x"D7FE",
        x"FFC2", x"5B05", x"4F06", x"C3E1", x"B400", x"F7C1", x"6B63", x"A800",
        x"2FA1", x"6F82", x"6324", x"DFE1", x"3F82", x"77C1", x"7BE0", x"D7E1",
        x"FFC2", x"5B05", x"4F06", x"C3E1", x"0800", x"6400", x"7C00", x"B800",
        x"AC00", x"F000", x"6800", x"9800", x"2C00", x"7000", x"7800", x"D000",
        x"4000", x"7C00", x"7C00", x"C400", x"0800", x"6400", x"7C00", x"B800",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000");

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    signal r_hb  : t_r16 := (others => (others => '0'));                    -- heights of the line above, every second column
    signal r_st  : t_s16 := (others => (others => '0'));                    -- what stands in the sky, 64 x 32 units a cell: Y6 U5 V5
    signal r_ra  : t_r16 := (others => (others => '0'));                    -- light and syncs on their way
    signal r_rb  : t_r16 := (others => (others => '0'));                    -- a column's light and colour on their way
    attribute no_rw_check of r_tbl : signal is true;
    attribute no_rw_check of r_par : signal is true;
    attribute no_rw_check of r_gs : signal is true;
    attribute no_rw_check of r_sk : signal is true;
    attribute no_rw_check of r_wc : signal is true;
    attribute no_rw_check of r_sc : signal is true;
    attribute no_rw_check of r_hb : signal is true;
    attribute no_rw_check of r_st : signal is true;
    attribute no_rw_check of r_ra : signal is true;
    attribute no_rw_check of r_rb : signal is true;

    ---------------------------------------------------------------------------
    -- The processor's program and numbers
    ---------------------------------------------------------------------------
    constant C_PMA : natural := 10;
    type t_pm is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);
    --| .in  k 0                 ; K1 .. K6, -, P12, 32 a count
    --| .in  ql 6                ; the low half of the last mul's product
    --| .in  cls 8               ; the timing: 0 1080p, 1 1080i, 2 720p, 3 480p, 4 480i, 5 576p, 6 576i
    --| .in  ft 9                ; sixtieths of a second in a field: 1 or 2
    --| .in  sw 10               ; S11 S10 S9 S8 S7 in bits 15 .. 11 (S11 = below 0)
    --| .in  pal 11              ; r_sc's word at wa, only between the pictures
    --| .out x 8 4
    --| .out wa 8 3              ; where the next word goes; it counts up by itself
    --| .out wp 8 2              ; a wave's numbers, the bank of the next field
    --| .out wg 8 1              ; the same for the first eight waves' steps
    --| .out wk 8 0              ; clear sky (x 128); waits while a line runs, as the next two do; two fit between two lines of 480i if they are 78 clocks apart
    --| .out wc 7 4              ; water and clouds by height (x 128)
    --| .out ws 7 3              ; glow to sun
    --| .out sx 7 2
    --| .out sy 7 1
    --| .out ho 7 0
    --| .out co 6 4
    --| .out rm 6 3
    --| .out kk 6 2
    --| .out fl 6 1
    --|
    --| ; the waves' bank has just changed: what goes with it, worked out in the last field
    --| start:  ld   osx
    --|         st   >sx
    --|         ld   osy
    --|         st   >sy
    --|         ld   oho
    --|         st   >ho
    --|         ld   oco
    --|         st   >co
    --|         ld   orm
    --|         st   >rm
    --|         ld   okk
    --|         st   >kk
    --|         ld   ofl
    --|         st   >fl
    --| ; the palette's four colours for this hour and the next one, and how far it is between them
    --|         ld   h+4
    --|         shr  12
    --|         mul  c20
    --|         ld   <ql
    --|         st   u
    --|         ld   e+1
    --|         shr  14
    --|         mul  c4
    --|         ld   <ql
    --|         add  u
    --|         add  c40
    --|         st   u
    --| ; (night falls quickly: the middle half of the night is the midnight key alone)
    --|         ld   e+1
    --|         jp   tw3
    --|         add  c16384
    --|         jp   tw1
    --|         add  c8192
    --|         jn   tw2
    --|         ld   mone
    --|         jmp  tw4
    --| tw1:    sub  c8192
    --|         jp   tw2
    --|         ld   zero
    --|         jmp  tw4
    --| tw2:    ld   e+1
    --|         add  e+1
    --| tw3:    mul  c4
    --|         ld   <ql
    --| tw4:    st   tt
    --|         ld   c7
    --| pl1:    st   yv
    --|         st   >x
    --|         add  u
    --|         st   >wa
    --|         ld   <pal
    --|         st   kw[x]
    --|         ld   yv
    --|         sub  one
    --|         jp   pl1
    --| ; colour tables, before the picture begins: the clear sky in one field, water, clouds and sun in the other
    --|         ld   one
    --|         sub  bt
    --|         st   bt
    --|         sub  one
    --|         jp   wc0
    --| ; the clear sky: from the horizon's colour to the zenith's, a little of what is left with every step
    --| sk0:    ld   c128
    --|         st   >wa
    --|         ld   zero
    --| sk1:    st   yv
    --|         st   >x
    --|         ld   cur+1[y]
    --|         sub  cur[y]
    --|         st   d
    --|         ld   cur[y]
    --|         st   v
    --|         ld   c127
    --| sk2:    st   n
    --|         ld   v
    --|         add  d
    --|         st   >wk
    --|         ld   crr
    --|         mul  d
    --|         st   d
    --|         ld   n
    --|         sub  one
    --|         jp   sk2
    --|         ld   yv
    --|         sub  c8
    --|         jp   kn0
    --|         add  c12
    --|         jmp  sk1
    --| ; water, then clouds: V, 64 steps of light by height, U
    --| wc0:    ld   cur+3
    --|         st   yb
    --|         ld   cur+7
    --|         st   uv
    --|         ld   cur+11
    --|         st   v
    --|         ld   w7
    --|         mul  cur+3
    --|         mulq cws
    --|         sub  c504
    --|         jn   wc1
    --|         ld   zero
    --| wc1:    add  c504
    --|         st   d
    --|         ld   c127
    --| wc2:    st   ad
    --|         st   >wa
    --|         ld   v
    --|         st   >wc
    --|         ld   zero
    --|         st   u
    --|         st   ye
    --| wc3: ld c31
    --| wc4:    st   n
    --|         ld   u
    --|         add  yb
    --|         jp   wc5
    --|         ld   zero
    --| wc5:    sub  c7fff
    --|         jn   wc6
    --|         ld   zero
    --| wc6:    add  c7fff
    --|         st   >wc
    --|         ld   u
    --|         add  d
    --|         st   u
    --|         ld   n
    --|         sub  one
    --|         jp   wc4
    --|         ld   zero
    --|         sub  u
    --|         st   u
    --|         ld   ye
    --|         sub  one
    --|         st   ye
    --|         add  one
    --|         jp   wc3
    --|         ld   uv
    --|         st   >wc
    --|         ld   ad
    --|         sub  c128
    --|         jp   sc0
    --|         ld   cur+1
    --|         mulq cq2
    --|         add  cq1
    --|         mulq cur+1
    --|         st   yb
    --|         ld   c45
    --|         mulq cur+5
    --|         st   uv
    --|         ld   c45
    --|         mulq cur+9
    --|         st   v
    --|         ld   cur+1
    --|         mulq cqs
    --|         st   d
    --|         ld   c383
    --|         jmp  wc2
    --| ; the glow's colour, seven steps toward white
    --| sc0:    ld   c32640
    --|         st   u
    --|         ld   c3
    --|         st   n
    --|         ld   zero
    --| sc1:    st   yv
    --|         st   >x
    --|         ld   cur+2[y]
    --|         st   v
    --|         ld   u
    --|         sub  v
    --|         st   d
    --|         ld   k14
    --|         mul  d
    --|         st   d
    --|         ld   zero
    --|         st   u
    --|         ld   n
    --| sc2:    st   ad
    --|         st   >wa
    --|         ld   v
    --|         shr  5
    --|         st   >ws
    --|         ld   v
    --|         add  d
    --|         st   v
    --|         ld   ad
    --|         sub  c28
    --|         jp   sc3
    --|         add  c32
    --|         jmp  sc2
    --| sc3:    ld   n
    --|         sub  c3
    --|         jp   sc4
    --|         add  c4
    --| sc4:    st   n
    --|         ld   yv
    --|         sub  c8
    --|         jp   kn0
    --|         add  c12
    --|         jmp  sc1
    --|
    --| ; knobs: a held one (h) follows once it is 2 counts away
    --| kn0: ld c7
    --| kn1:    st   yv
    --|         st   >x
    --|         ld   <k[x]
    --|         sub  h[x]
    --|         sub  c64
    --|         jp   kn2
    --|         add  c127
    --|         jp   kn3
    --| kn2:    ld   <k[x]
    --|         st   h[x]
    --| kn3:    ld   yv
    --|         sub  one
    --|         jp   kn1
    --| ; the switches: below 0 = on
    --|         ld   <sw
    --|         st   f11
    --|         add  f11
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   f8
    --|         add  f8
    --|         st   f7
    --| ; the day goes on by itself (Passing), a slow clock from where it was held
    --|         ld   tmh
    --|         mul  cday
    --|         ld   <ql
    --|         st   t
    --|         ld   tml
    --|         mulq cday
    --|         add  t
    --|         st   t
    --|         ld   f7
    --|         jn   da1
    --|         ld   t
    --|         st   day
    --| da1:    ld   t
    --|         sub  day
    --|         add  h+1
    --|         st   of+1
    --|         ld   h
    --|         st   of
    --| ; what is used (e) goes an eighth of the way, or at once; the first two are circles, 65536 once round, and take the short way
    --|  ld c7
    --| gl1:    st   yv
    --|         st   >x
    --|         ld   h[x]
    --|         add  of[x]
    --|         sub  e[x]
    --|         st   t
    --|         ld   f8
    --|         jp   gl2
    --|         ld   t
    --|         shr  3
    --|         st   t
    --| gl2:    ld   t
    --|         add  e[x]
    --|         st   e[x]
    --|         ld   yv
    --|         sub  one
    --|         jp   gl1
    --| ; time: a clock of 15 + 16 bits; everything that moves is the clock x a whole number, so nothing jumps when it wraps
    --|         ld   e+3
    --|         mulq e+3
    --|         mulq cr1
    --|         add  cr0
    --|         mul  <ft
    --|         ld   <ql
    --|         add  tml
    --|         add  cmin
    --|         jn   ti1
    --|         st   tml
    --|         ld   tmh
    --|         add  one
    --|         st   tmh
    --|         jmp  ti2
    --| ti1:    sub  cmin
    --|         st   tml
    --| ti2:
    --|
    --| ; between the two: root of the light, U, V for zenith, horizon, glow, water
    --|  ld c3
    --| co2:    st   n
    --|         ld   c2
    --| co3:    st   yv
    --|         st   >x
    --|         ld   fsh[x]
    --|         st   d
    --|         ld   n
    --|         st   >x
    --|         ld   kw[x]
    --|         mul  d
    --|         ld   <ql
    --|         shr  1
    --|         st   u
    --|         ld   kw+4[y]
    --|         mul  d
    --|         ld   <ql
    --|         shr  1
    --|         sub  u
    --|         st   t
    --|         ld   tt
    --|         mul  t
    --|         add  u
    --|         st   t
    --|         ld   yv
    --|         sub  one
    --|         jp   co4
    --|         ld   t
    --|         add  c16384
    --|         st   t
    --|         mulq t
    --|         st   t
    --| co4:    ld   yv
    --|         mul  c4
    --|         ld   <ql
    --|         add  n
    --|         st   >x
    --|         ld   t
    --|         st   cur[x]
    --|         ld   yv
    --|         sub  one
    --|         jp   co3
    --|         ld   n
    --|         sub  one
    --|         jp   co2
    --|
    --| ; the hour: half a round is the sun's way from left to right, the other half the moon's
    --|         ld   e+1
    --|         jp   hr1
    --|         sub  cmin
    --| hr1:    st   ph
    --|         add  c16384
    --|         st   ph+1
    --|         ld   zero
    --| ; sines of ph, ph+1 (32767 = 1): p = 4 x (1 - |x|), then p (.774 + .225 |p|)
    --| sine:   st   ye
    --|         ld   one
    --| si1:    st   yv
    --|         st   >x
    --|         ld   ph[b]
    --|         jn   si2
    --|         ld   c7fff
    --|         sub  ph[b]
    --|         jmp  si3
    --| si2: sub cmin
    --| si3:    mulq ph[b]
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
    --|         ld   yv
    --|         sub  one
    --|         jp   si1
    --|         ld   ye
    --|         jn   wv1
    --|         ld   c567
    --|         mulq sn+1
    --|         st   t
    --|         ld   c960
    --|         sub  t
    --|         st   osx
    --|         ld   <sw
    --|         shr  13
    --|         st   t
    --|         st   >x
    --|         ld   sn
    --|         mulq sya[b]
    --|         sub  syb[b]
    --|         st   osy
    --|         ld   e+1
    --|         jp   hr2
    --|         ld   c34
    --|         jmp  hr3
    --| hr2:    ld   sn
    --|         mulq sn
    --|         mulq c48
    --| hr3:    st   oho
    --|         ld   sn
    --|         shr  5
    --|         st   u
    --|         add  oho
    --|         sub  c127
    --|         jp   hr4
    --|         ld   c127
    --|         sub  u
    --|         st   oho
    --| hr4:
    --| ; Sea: longer waves, higher ones, small ones that grow more than large ones
    --|         ld   t
    --|         add  t
    --|         st   ofl
    --|         ld   e+7
    --|         mulq e+7
    --|         st   s2
    --|         mulq cn42
    --|         add  c7fff
    --|         st   fs
    --|         ld   s2
    --|         mulq ca3
    --|         add  ca1
    --|         mulq e+7
    --|         add  ca0
    --|         st   amp
    --|         mulq fs
    --|         st   t
    --|         add  t
    --|         st   t
    --|         ld   e+7
    --|         sub  c03
    --|         jp   se1
    --|         ld   ofl
    --|         add  one
    --|         st   ofl
    --|         ld   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --| se1:    ld   t
    --|         mulq cz
    --|         st   rz
    --|         ld   e+7
    --|         mulq cd1
    --|         sub  cd0
    --|         st   dz
    --| ; View: horizon, height of the eye, one over it, its logarithm; two straight pieces each
    --|         ld   e+2
    --|         sub  c16384
    --|         jp   vi1
    --|         add  c16384
    --| vi1:    st   t
    --|         add  t
    --|         st   t
    --|         ld   e+2
    --|         shr  14
    --|         st   >x
    --|         ld   t
    --|         mulq vs[b]
    --|         add  vb[b]
    --|         st   u
    --|         ld   t
    --|         mulq vs+2[b]
    --|         add  vb+2[b]
    --|         st   w7
    --|         ld   t
    --|         mulq vs+4[b]
    --|         add  vb+4[b]
    --|         st   ih
    --|         ld   t
    --|         mulq vs+6[b]
    --|         add  vb+6[b]
    --|         st   clr
    --|         ld   <cls
    --|         st   >x
    --|         ld   dyh[x]
    --|         sub  u
    --|         st   w7+2
    --|         ld   clr
    --|         add  lgd[x]
    --|         add  ccl
    --|         st   clr
    --|         ld   xf[x]
    --|         st   xfv
    --|         ld   cf[x]
    --|         st   cfv
    --|         ld   u
    --|         shr  3
    --|         sub  c8
    --|         shr  5
    --|         st   orm
    --| ; heights over the eye's: amp / eye / (1 + sea x sea / 2)
    --|         ld   s2
    --|         mulq ch2
    --|         sub  ch1
    --|         st   t
    --|         ld   s2
    --|         mulq t
    --|         add  c7fff
    --|         mulq amp
    --|         mulq ih
    --|         st   gh
    --| ; Camera: how much of it (Video), how much cloud (Osc)
    --|         ld   f11
    --|         jn   ca1o
    --|         ld   e+5
    --|         mulq c37
    --|         st   okk
    --|         mul  c14
    --|         ld   <ql
    --|         jmp  ca2o
    --| ca1o:   ld   zero
    --|         st   okk
    --|         ld   e+5
    --|         mulq cco1
    --|         sub  cco0
    --| ca2o: st oco
    --|
    --| ; the waves
    --|         ld   zero
    --|         st   n
    --|         st   twr
    --|         st   tcr
    --|         sub  e
    --|         st   an
    --|         ld   om0
    --|         st   omr
    --| wv0:    ld   an
    --|         st   ph
    --|         add  c16384
    --|         st   ph+1
    --|         add  cda
    --|         st   an
    --|         ld   mone
    --|         jmp  sine
    --| wv1:    ld   n
    --|         st   >x
    --|         mul  c8
    --|         ld   <ql
    --|         st   >wa
    --| ; along the view and across it, at the line's start, and a column's step
    --|         ld   fs
    --|         mulq fw[x]
    --|         st   fk
    --|         shr  1
    --|         add  fk
    --|         mulq sn+1
    --|         st   aa
    --|         ld   fk
    --|         add  fk
    --|         mulq xfv
    --|         mulq sn
    --|         st   t
    --|         ld   aa
    --|         sub  t
    --|         st   g0v
    --|         st   >wp
    --|         ld   fk
    --|         mulq cfv
    --|         mulq sn
    --|         st   gsv
    --|         st   >wp
    --| ; phase of the water's wave and of the clouds'
    --|         ld   tmh
    --|         mul  omr
    --|         ld   <ql
    --|         add  twr
    --|         st   t
    --|         ld   tml
    --|         mulq omr
    --|         add  t
    --|         st   >wp
    --|         ld   tmh
    --|         mul  rc[x]
    --|         ld   <ql
    --|         add  tcr
    --|         st   t
    --|         ld   tml
    --|         mulq rc[x]
    --|         add  t
    --|         st   >wp
    --|         ld   twr
    --|         add  cph
    --|         st   twr
    --|         ld   tcr
    --|         add  cpc
    --|         st   tcr
    --|         ld   omr
    --|         mul  com
    --|         add  omr
    --|         st   omr
    --| ; the first eight have heights, the others are only pushed by them (in 1/64)
    --|         ld   zero
    --|         st   w6
    --|         ld   n
    --|         sub  c8
    --|         jp   wv4
    --|         ld   g0v
    --|         shr  2
    --|         st   g0s[x]
    --|         ld   gsv
    --|         shr  8
    --|         st   gss[x]
    --|         ld   f11
    --|         jp   wv2
    --|         ld   skw[x]
    --|         st   w6
    --| wv2:    ld   gh
    --|         mulq whs[x]
    --|         add  c64
    --|         shr  7
    --|         sub  c31
    --|         jn   wv3
    --|         ld   zero
    --| wv3:    add  c31
    --|         mul  c2048
    --|         ld   <ql
    --|         st   wt
    --|         ld   zero
    --|         jmp  wv5
    --| wv4:    ld   aa
    --|         add  c256
    --|         shr  9
    --|         st   t
    --|         shr  1
    --|         st   u
    --|         mul  c2048
    --|         ld   <ql
    --|         st   w6
    --|         ld   t
    --|         sub  u
    --|         sub  u
    --|         mul  c512
    --|         ld   <ql
    --|         add  w6
    --|         st   w6
    --|         st   wt
    --|         ld   c2
    --| wv5: st ye
    --| ; the slopes' weights: 1 along the view, 0 across it; a sign and 5 or 4 (3) bits
    --|  ld one
    --| wv6:    st   yv
    --|         add  ye
    --|         st   >x
    --|         ld   rz
    --|         mulq cr2[x]
    --|         mulq sn[b]
    --|         add  c256
    --|         shr  9
    --|         jp   wv7
    --|         st   t
    --|         ld   wt
    --|         add  sgn[b]
    --|         st   wt
    --|         ld   zero
    --|         sub  t
    --| wv7:    sub  lm[x]
    --|         jn   wv8
    --|         ld   zero
    --| wv8:    add  lm[x]
    --|         mul  scl[b]
    --|         ld   <ql
    --|         add  wt
    --|         st   wt
    --|         ld   yv
    --|         sub  one
    --|         jp   wv6
    --|         ld   wt
    --|         st   >wp
    --|         ld   rz
    --|         mul  dz
    --|         add  rz
    --|         st   rz
    --| ; how far off it fades: later for waves that run along the view
    --|         ld   sn+1
    --|         jp   wv9
    --|         ld   zero
    --|         sub  sn+1
    --| wv9:    sub  c8192
    --|         jp   wva
    --|         ld   zero
    --| wva:    add  c8192
    --|         mulq c42
    --|         st   t
    --|         ld   clr
    --|         shr  5
    --|         sub  t
    --|         st   >wp
    --|         ld   clr
    --|         sub  clf
    --|         st   clr
    --|         ld   w6
    --|         st   >wp
    --|         ld   n
    --|         st   >x
    --|         ld   w7[x]
    --|         st   >wp
    --|         ld   n
    --|         add  one
    --|         st   n
    --|         sub  c16
    --|         jn   wv0
    --|
    --| ; the first eight waves' steps once more, as the line's start wants them
    --|  ld c3
    --| gs1:    st   n
    --|         st   >x
    --|         add  one
    --|         sub  c4
    --|         jp   gs2
    --|         add  c4
    --| gs2:    st   ad
    --|         st   >wa
    --|         ld   gss[x]
    --|         jp   gs3
    --|         add  c256
    --| gs3:    st   t
    --|         ld   gss+4[y]
    --|         mul  c256
    --|         ld   <ql
    --|         add  t
    --|         st   >wg
    --|         ld   ad
    --|         add  c4
    --|         st   >wa
    --|         ld   g0s[x]
    --|         st   >wg
    --|         shr  8
    --|         st   t
    --|         ld   ad
    --|         add  c8
    --|         st   >wa
    --|         ld   g0s+4[y]
    --|         sub  t
    --|         st   t
    --|         shr  8
    --|         add  c64
    --|         st   u
    --|         ld   t
    --|         mul  c256
    --|         ld   <ql
    --|         add  u
    --|         st   >wg
    --|         ld   n
    --|         sub  one
    --|         jp   gs1
    --| halt: jmp halt
    --|
    --| .data
    --| one: 1
    --| mone: -1
    --| zero: 0
    --| cmin: -32768
    --| c7fff: 32767
    --| c2: 2
    --| c3: 3
    --| c4: 4
    --| c7: 7
    --| c8: 8
    --| c12: 12
    --| c14: 14
    --| c16: 16
    --| c20: 20
    --| c28: 28
    --| c31: 31
    --| c32: 32
    --| c34: 34
    --| c37: 37
    --| c40: 40
    --| c42: 42
    --| c48: 48
    --| c64: 64
    --| c127: 127
    --| c128: 128
    --| c256: 256
    --| c383: 383
    --| c504: 504
    --| c512: 512
    --| c567: 567
    --| c960: 960
    --| c2048: 2048
    --| c8192: 8192
    --| c16384: 16384
    --| c32640: 32640
    --| c225: 7373
    --| c774: 25362
    --| crr: 63060
    --| cws: 9319
    --| cq1: 22151
    --| cq2: 10256
    --| cqs: -154
    --| c45: 14746
    --| k14: 4681
    --| cday: 272
    --| cr0: 164
    --| cr1: 8028
    --| cn42: -16000
    --| ca0: 1229
    --| ca1: 9011
    --| ca3: 11059
    --| c03: 9830
    --| cz: 19481
    --| cd0: 8126
    --| cd1: 4416
    --| ccl: 16528
    --| clf: 227
    --| ch1: 8000
    --| ch2: 2300
    --| cco0: 560
    --| cco1: 932
    --| cda: -7042
    --| cph: 25022
    --| cpc: 42538
    --| com: 8777
    --| om0: 5563
    --| osx: 0
    --| osy: 0
    --| oho: 0
    --| oco: 0
    --| orm: 0
    --| okk: 0
    --| ofl: 0
    --| bt: 0
    --| yv: 0
    --| ye: 0
    --| n: 0
    --| t: 0
    --| u: 0
    --| v: 0
    --| d: 0
    --| yb: 0
    --| uv: 0
    --| ad: 0
    --| tt: 0
    --| f11: 0
    --| f8: 0
    --| f7: 0
    --| tmh: 0
    --| tml: 0
    --| day: 0
    --| s2: 0
    --| fs: 0
    --| amp: 0
    --| rz: 0
    --| dz: 0
    --| ih: 0
    --| gh: 0
    --| clr: 0
    --| xfv: 0
    --| cfv: 0
    --| twr: 0
    --| tcr: 0
    --| an: 0
    --| omr: 0
    --| fk: 0
    --| aa: 0
    --| g0v: 0
    --| gsv: 0
    --| w6: 0
    --| wt: 0
    --| .align 2
    --| ph: 0, 0
    --| sn: 0, 0
    --| sya: 400, 500
    --| syb: 125, 240
    --| sgn: 1024, 32
    --| scl: 64, 1
    --| .align 4
    --| cr2: 10356, 16384, 10356, 32767
    --| lm: 15, 31, 7, 31
    --| fsh: 1, 64, 2048, 0
    --| .align 8
    --| kw: 0, 0, 0, 0, 0, 0, 0, 0
    --| vb: 4061, 3067, 10800, 18144, 26214, 15604, 165, 548
    --| vs: -994, -2376, 7344, 29376, -10611, -9646, 383, 711
    --| dyh: 4, 8, 6, 9, 18, 7, 15, 4
    --| lgd: 0, -512, -300, -599, -1111, -464, -976, 0
    --| xf: 29127, 29127, 29127, 21845, 21845, 21845, 21845, 0
    --| cf: 15534, 15534, 23302, 31069, 31069, 31069, 31069, 0
    --| whs: 11381, 7519, 4967, 3282, 17344, 11458, 7570, 5001
    --| skw: 22528, 16384, 12288, 10240, 55296, 40960, 30720, 22528
    --| g0s: 0, 0, 0, 0, 0, 0, 0, 0
    --| gss: 0, 0, 0, 0, 0, 0, 0, 0
    --| h: 0, 6240, 16384, 16384, 0, 32736, 0, 16384
    --| e: 0, 12480, 16384, 16384, 0, 32736, 0, 16384
    --| of: 0, 0, 0, 0, 0, 0, 0, 0
    --| .align 16
    --| cur: 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    --| .align 16
    --| fw: 5215, 7093, 9646, 13119, 4460, 6066, 8250, 11220, 3815, 5188, 7056, 9596, 3263, 4437, 6034, 8207
    --| rc: 197, 352, 299, 16, -319, -416, -95, 512, 969, 819, -13, -1009, -1318, -402, 1370, 2721
    --| w7: 0, 24192, 0
    signal r_pm : t_pm := (
        x"0104",  -- 000 start  start:  ld   osx
        x"8284",  -- 001        st   >sx
        x"0105",  -- 002        ld   osy
        x"8282",  -- 003        st   >sy
        x"0106",  -- 004        ld   oho
        x"8281",  -- 005        st   >ho
        x"0107",  -- 006        ld   oco
        x"8250",  -- 007        st   >co
        x"0108",  -- 008        ld   orm
        x"8248",  -- 009        st   >rm
        x"0109",  -- 010        ld   okk
        x"8244",  -- 011        st   >kk
        x"010A",  -- 012        ld   ofl
        x"8242",  -- 013        st   >fl
        x"01AC",  -- 014        ld   h+4
        x"5018",  -- 015        shr  12
        x"40CF",  -- 016        mul  c20
        x"0206",  -- 017        ld   <ql
        x"8110",  -- 018        st   u
        x"01B1",  -- 019        ld   e+1
        x"501C",  -- 020        shr  14
        x"40C9",  -- 021        mul  c4
        x"0206",  -- 022        ld   <ql
        x"1110",  -- 023        add  u
        x"10D5",  -- 024        add  c40
        x"8110",  -- 025        st   u
        x"01B1",  -- 026        ld   e+1
        x"E028",  -- 027        jp   tw3
        x"10E3",  -- 028        add  c16384
        x"E022",  -- 029        jp   tw1
        x"10E2",  -- 030        add  c8192
        x"D026",  -- 031        jn   tw2
        x"00C3",  -- 032        ld   mone
        x"C02A",  -- 033        jmp  tw4
        x"30E2",  -- 034 tw1    tw1:    sub  c8192
        x"E026",  -- 035        jp   tw2
        x"00C4",  -- 036        ld   zero
        x"C02A",  -- 037        jmp  tw4
        x"01B1",  -- 038 tw2    tw2:    ld   e+1
        x"11B1",  -- 039        add  e+1
        x"40C9",  -- 040 tw3    tw3:    mul  c4
        x"0206",  -- 041        ld   <ql
        x"8116",  -- 042 tw4    tw4:    st   tt
        x"00CA",  -- 043        ld   c7
        x"810C",  -- 044 pl1    pl1:    st   yv
        x"8310",  -- 045        st   >x
        x"1110",  -- 046        add  u
        x"8308",  -- 047        st   >wa
        x"020B",  -- 048        ld   <pal
        x"8D50",  -- 049        st   kw[x]
        x"010C",  -- 050        ld   yv
        x"30C2",  -- 051        sub  one
        x"E02C",  -- 052        jp   pl1
        x"00C2",  -- 053        ld   one
        x"310B",  -- 054        sub  bt
        x"810B",  -- 055        st   bt
        x"30C2",  -- 056        sub  one
        x"E054",  -- 057        jp   wc0
        x"00DA",  -- 058 sk0    sk0:    ld   c128
        x"8308",  -- 059        st   >wa
        x"00C4",  -- 060        ld   zero
        x"810C",  -- 061 sk1    sk1:    st   yv
        x"8310",  -- 062        st   >x
        x"0DC1",  -- 063        ld   cur+1[y]
        x"3DC0",  -- 064        sub  cur[y]
        x"8112",  -- 065        st   d
        x"0DC0",  -- 066        ld   cur[y]
        x"8111",  -- 067        st   v
        x"00D9",  -- 068        ld   c127
        x"810E",  -- 069 sk2    sk2:    st   n
        x"0111",  -- 070        ld   v
        x"1112",  -- 071        add  d
        x"8301",  -- 072        st   >wk
        x"00E7",  -- 073        ld   crr
        x"4112",  -- 074        mul  d
        x"8112",  -- 075        st   d
        x"010E",  -- 076        ld   n
        x"30C2",  -- 077        sub  one
        x"E045",  -- 078        jp   sk2
        x"010C",  -- 079        ld   yv
        x"30CB",  -- 080        sub  c8
        x"E0C1",  -- 081        jp   kn0
        x"10CC",  -- 082        add  c12
        x"C03D",  -- 083        jmp  sk1
        x"01C3",  -- 084 wc0    wc0:    ld   cur+3
        x"8113",  -- 085        st   yb
        x"01C7",  -- 086        ld   cur+7
        x"8114",  -- 087        st   uv
        x"01CB",  -- 088        ld   cur+11
        x"8111",  -- 089        st   v
        x"01F0",  -- 090        ld   w7
        x"41C3",  -- 091        mul  cur+3
        x"60E8",  -- 092        mulq cws
        x"30DD",  -- 093        sub  c504
        x"D060",  -- 094        jn   wc1
        x"00C4",  -- 095        ld   zero
        x"10DD",  -- 096 wc1    wc1:    add  c504
        x"8112",  -- 097        st   d
        x"00D9",  -- 098        ld   c127
        x"8115",  -- 099 wc2    wc2:    st   ad
        x"8308",  -- 100        st   >wa
        x"0111",  -- 101        ld   v
        x"8290",  -- 102        st   >wc
        x"00C4",  -- 103        ld   zero
        x"8110",  -- 104        st   u
        x"810D",  -- 105        st   ye
        x"00D1",  -- 106 wc3    wc3: ld c31
        x"810E",  -- 107 wc4    wc4:    st   n
        x"0110",  -- 108        ld   u
        x"1113",  -- 109        add  yb
        x"E070",  -- 110        jp   wc5
        x"00C4",  -- 111        ld   zero
        x"30C6",  -- 112 wc5    wc5:    sub  c7fff
        x"D073",  -- 113        jn   wc6
        x"00C4",  -- 114        ld   zero
        x"10C6",  -- 115 wc6    wc6:    add  c7fff
        x"8290",  -- 116        st   >wc
        x"0110",  -- 117        ld   u
        x"1112",  -- 118        add  d
        x"8110",  -- 119        st   u
        x"010E",  -- 120        ld   n
        x"30C2",  -- 121        sub  one
        x"E06B",  -- 122        jp   wc4
        x"00C4",  -- 123        ld   zero
        x"3110",  -- 124        sub  u
        x"8110",  -- 125        st   u
        x"010D",  -- 126        ld   ye
        x"30C2",  -- 127        sub  one
        x"810D",  -- 128        st   ye
        x"10C2",  -- 129        add  one
        x"E06A",  -- 130        jp   wc3
        x"0114",  -- 131        ld   uv
        x"8290",  -- 132        st   >wc
        x"0115",  -- 133        ld   ad
        x"30DA",  -- 134        sub  c128
        x"E098",  -- 135        jp   sc0
        x"01C1",  -- 136        ld   cur+1
        x"60EA",  -- 137        mulq cq2
        x"10E9",  -- 138        add  cq1
        x"61C1",  -- 139        mulq cur+1
        x"8113",  -- 140        st   yb
        x"00EC",  -- 141        ld   c45
        x"61C5",  -- 142        mulq cur+5
        x"8114",  -- 143        st   uv
        x"00EC",  -- 144        ld   c45
        x"61C9",  -- 145        mulq cur+9
        x"8111",  -- 146        st   v
        x"01C1",  -- 147        ld   cur+1
        x"60EB",  -- 148        mulq cqs
        x"8112",  -- 149        st   d
        x"00DC",  -- 150        ld   c383
        x"C063",  -- 151        jmp  wc2
        x"00E4",  -- 152 sc0    sc0:    ld   c32640
        x"8110",  -- 153        st   u
        x"00C8",  -- 154        ld   c3
        x"810E",  -- 155        st   n
        x"00C4",  -- 156        ld   zero
        x"810C",  -- 157 sc1    sc1:    st   yv
        x"8310",  -- 158        st   >x
        x"0DC2",  -- 159        ld   cur+2[y]
        x"8111",  -- 160        st   v
        x"0110",  -- 161        ld   u
        x"3111",  -- 162        sub  v
        x"8112",  -- 163        st   d
        x"00ED",  -- 164        ld   k14
        x"4112",  -- 165        mul  d
        x"8112",  -- 166        st   d
        x"00C4",  -- 167        ld   zero
        x"8110",  -- 168        st   u
        x"010E",  -- 169        ld   n
        x"8115",  -- 170 sc2    sc2:    st   ad
        x"8308",  -- 171        st   >wa
        x"0111",  -- 172        ld   v
        x"500A",  -- 173        shr  5
        x"8288",  -- 174        st   >ws
        x"0111",  -- 175        ld   v
        x"1112",  -- 176        add  d
        x"8111",  -- 177        st   v
        x"0115",  -- 178        ld   ad
        x"30D0",  -- 179        sub  c28
        x"E0B7",  -- 180        jp   sc3
        x"10D2",  -- 181        add  c32
        x"C0AA",  -- 182        jmp  sc2
        x"010E",  -- 183 sc3    sc3:    ld   n
        x"30C8",  -- 184        sub  c3
        x"E0BB",  -- 185        jp   sc4
        x"10C9",  -- 186        add  c4
        x"810E",  -- 187 sc4    sc4:    st   n
        x"010C",  -- 188        ld   yv
        x"30CB",  -- 189        sub  c8
        x"E0C1",  -- 190        jp   kn0
        x"10CC",  -- 191        add  c12
        x"C09D",  -- 192        jmp  sc1
        x"00CA",  -- 193 kn0    kn0: ld c7
        x"810C",  -- 194 kn1    kn1:    st   yv
        x"8310",  -- 195        st   >x
        x"0E00",  -- 196        ld   <k[x]
        x"3DA8",  -- 197        sub  h[x]
        x"30D8",  -- 198        sub  c64
        x"E0CA",  -- 199        jp   kn2
        x"10D9",  -- 200        add  c127
        x"E0CC",  -- 201        jp   kn3
        x"0E00",  -- 202 kn2    kn2:    ld   <k[x]
        x"8DA8",  -- 203        st   h[x]
        x"010C",  -- 204 kn3    kn3:    ld   yv
        x"30C2",  -- 205        sub  one
        x"E0C2",  -- 206        jp   kn1
        x"020A",  -- 207        ld   <sw
        x"8117",  -- 208        st   f11
        x"1117",  -- 209        add  f11
        x"810F",  -- 210        st   t
        x"110F",  -- 211        add  t
        x"810F",  -- 212        st   t
        x"110F",  -- 213        add  t
        x"8118",  -- 214        st   f8
        x"1118",  -- 215        add  f8
        x"8119",  -- 216        st   f7
        x"011A",  -- 217        ld   tmh
        x"40EE",  -- 218        mul  cday
        x"0206",  -- 219        ld   <ql
        x"810F",  -- 220        st   t
        x"011B",  -- 221        ld   tml
        x"60EE",  -- 222        mulq cday
        x"110F",  -- 223        add  t
        x"810F",  -- 224        st   t
        x"0119",  -- 225        ld   f7
        x"D0E5",  -- 226        jn   da1
        x"010F",  -- 227        ld   t
        x"811C",  -- 228        st   day
        x"010F",  -- 229 da1    da1:    ld   t
        x"311C",  -- 230        sub  day
        x"11A9",  -- 231        add  h+1
        x"81B9",  -- 232        st   of+1
        x"01A8",  -- 233        ld   h
        x"81B8",  -- 234        st   of
        x"00CA",  -- 235        ld c7
        x"810C",  -- 236 gl1    gl1:    st   yv
        x"8310",  -- 237        st   >x
        x"0DA8",  -- 238        ld   h[x]
        x"1DB8",  -- 239        add  of[x]
        x"3DB0",  -- 240        sub  e[x]
        x"810F",  -- 241        st   t
        x"0118",  -- 242        ld   f8
        x"E0F7",  -- 243        jp   gl2
        x"010F",  -- 244        ld   t
        x"5006",  -- 245        shr  3
        x"810F",  -- 246        st   t
        x"010F",  -- 247 gl2    gl2:    ld   t
        x"1DB0",  -- 248        add  e[x]
        x"8DB0",  -- 249        st   e[x]
        x"010C",  -- 250        ld   yv
        x"30C2",  -- 251        sub  one
        x"E0EC",  -- 252        jp   gl1
        x"01B3",  -- 253        ld   e+3
        x"61B3",  -- 254        mulq e+3
        x"60F0",  -- 255        mulq cr1
        x"10EF",  -- 256        add  cr0
        x"4209",  -- 257        mul  <ft
        x"0206",  -- 258        ld   <ql
        x"111B",  -- 259        add  tml
        x"10C5",  -- 260        add  cmin
        x"D10B",  -- 261        jn   ti1
        x"811B",  -- 262        st   tml
        x"011A",  -- 263        ld   tmh
        x"10C2",  -- 264        add  one
        x"811A",  -- 265        st   tmh
        x"C10D",  -- 266        jmp  ti2
        x"30C5",  -- 267 ti1    ti1:    sub  cmin
        x"811B",  -- 268        st   tml
        x"00C8",  -- 269 ti2    ld c3
        x"810E",  -- 270 co2    co2:    st   n
        x"00C7",  -- 271        ld   c2
        x"810C",  -- 272 co3    co3:    st   yv
        x"8310",  -- 273        st   >x
        x"0D48",  -- 274        ld   fsh[x]
        x"8112",  -- 275        st   d
        x"010E",  -- 276        ld   n
        x"8310",  -- 277        st   >x
        x"0D50",  -- 278        ld   kw[x]
        x"4112",  -- 279        mul  d
        x"0206",  -- 280        ld   <ql
        x"5002",  -- 281        shr  1
        x"8110",  -- 282        st   u
        x"0D54",  -- 283        ld   kw+4[y]
        x"4112",  -- 284        mul  d
        x"0206",  -- 285        ld   <ql
        x"5002",  -- 286        shr  1
        x"3110",  -- 287        sub  u
        x"810F",  -- 288        st   t
        x"0116",  -- 289        ld   tt
        x"410F",  -- 290        mul  t
        x"1110",  -- 291        add  u
        x"810F",  -- 292        st   t
        x"010C",  -- 293        ld   yv
        x"30C2",  -- 294        sub  one
        x"E12D",  -- 295        jp   co4
        x"010F",  -- 296        ld   t
        x"10E3",  -- 297        add  c16384
        x"810F",  -- 298        st   t
        x"610F",  -- 299        mulq t
        x"810F",  -- 300        st   t
        x"010C",  -- 301 co4    co4:    ld   yv
        x"40C9",  -- 302        mul  c4
        x"0206",  -- 303        ld   <ql
        x"110E",  -- 304        add  n
        x"8310",  -- 305        st   >x
        x"010F",  -- 306        ld   t
        x"8DC0",  -- 307        st   cur[x]
        x"010C",  -- 308        ld   yv
        x"30C2",  -- 309        sub  one
        x"E110",  -- 310        jp   co3
        x"010E",  -- 311        ld   n
        x"30C2",  -- 312        sub  one
        x"E10E",  -- 313        jp   co2
        x"01B1",  -- 314        ld   e+1
        x"E13D",  -- 315        jp   hr1
        x"30C5",  -- 316        sub  cmin
        x"8132",  -- 317 hr1    hr1:    st   ph
        x"10E3",  -- 318        add  c16384
        x"8133",  -- 319        st   ph+1
        x"00C4",  -- 320        ld   zero
        x"810D",  -- 321 sine   sine:   st   ye
        x"00C2",  -- 322        ld   one
        x"810C",  -- 323 si1    si1:    st   yv
        x"8310",  -- 324        st   >x
        x"0532",  -- 325        ld   ph[b]
        x"D14A",  -- 326        jn   si2
        x"00C6",  -- 327        ld   c7fff
        x"3532",  -- 328        sub  ph[b]
        x"C14B",  -- 329        jmp  si3
        x"30C5",  -- 330 si2    si2: sub cmin
        x"6532",  -- 331 si3    si3:    mulq ph[b]
        x"810F",  -- 332        st   t
        x"110F",  -- 333        add  t
        x"810F",  -- 334        st   t
        x"110F",  -- 335        add  t
        x"810F",  -- 336        st   t
        x"E154",  -- 337        jp   si4
        x"00C3",  -- 338        ld   mone
        x"310F",  -- 339        sub  t
        x"60E5",  -- 340 si4    si4:    mulq c225
        x"10E6",  -- 341        add  c774
        x"610F",  -- 342        mulq t
        x"8534",  -- 343        st   sn[b]
        x"010C",  -- 344        ld   yv
        x"30C2",  -- 345        sub  one
        x"E143",  -- 346        jp   si1
        x"010D",  -- 347        ld   ye
        x"D1F5",  -- 348        jn   wv1
        x"00DF",  -- 349        ld   c567
        x"6135",  -- 350        mulq sn+1
        x"810F",  -- 351        st   t
        x"00E0",  -- 352        ld   c960
        x"310F",  -- 353        sub  t
        x"8104",  -- 354        st   osx
        x"020A",  -- 355        ld   <sw
        x"501A",  -- 356        shr  13
        x"810F",  -- 357        st   t
        x"8310",  -- 358        st   >x
        x"0134",  -- 359        ld   sn
        x"6536",  -- 360        mulq sya[b]
        x"3538",  -- 361        sub  syb[b]
        x"8105",  -- 362        st   osy
        x"01B1",  -- 363        ld   e+1
        x"E16F",  -- 364        jp   hr2
        x"00D3",  -- 365        ld   c34
        x"C172",  -- 366        jmp  hr3
        x"0134",  -- 367 hr2    hr2:    ld   sn
        x"6134",  -- 368        mulq sn
        x"60D7",  -- 369        mulq c48
        x"8106",  -- 370 hr3    hr3:    st   oho
        x"0134",  -- 371        ld   sn
        x"500A",  -- 372        shr  5
        x"8110",  -- 373        st   u
        x"1106",  -- 374        add  oho
        x"30D9",  -- 375        sub  c127
        x"E17C",  -- 376        jp   hr4
        x"00D9",  -- 377        ld   c127
        x"3110",  -- 378        sub  u
        x"8106",  -- 379        st   oho
        x"010F",  -- 380 hr4    ld   t
        x"110F",  -- 381        add  t
        x"810A",  -- 382        st   ofl
        x"01B7",  -- 383        ld   e+7
        x"61B7",  -- 384        mulq e+7
        x"811D",  -- 385        st   s2
        x"60F1",  -- 386        mulq cn42
        x"10C6",  -- 387        add  c7fff
        x"811E",  -- 388        st   fs
        x"011D",  -- 389        ld   s2
        x"60F4",  -- 390        mulq ca3
        x"10F3",  -- 391        add  ca1
        x"61B7",  -- 392        mulq e+7
        x"10F2",  -- 393        add  ca0
        x"811F",  -- 394        st   amp
        x"611E",  -- 395        mulq fs
        x"810F",  -- 396        st   t
        x"110F",  -- 397        add  t
        x"810F",  -- 398        st   t
        x"01B7",  -- 399        ld   e+7
        x"30F5",  -- 400        sub  c03
        x"E19A",  -- 401        jp   se1
        x"010A",  -- 402        ld   ofl
        x"10C2",  -- 403        add  one
        x"810A",  -- 404        st   ofl
        x"010F",  -- 405        ld   t
        x"110F",  -- 406        add  t
        x"810F",  -- 407        st   t
        x"110F",  -- 408        add  t
        x"810F",  -- 409        st   t
        x"010F",  -- 410 se1    se1:    ld   t
        x"60F6",  -- 411        mulq cz
        x"8120",  -- 412        st   rz
        x"01B7",  -- 413        ld   e+7
        x"60F8",  -- 414        mulq cd1
        x"30F7",  -- 415        sub  cd0
        x"8121",  -- 416        st   dz
        x"01B2",  -- 417        ld   e+2
        x"30E3",  -- 418        sub  c16384
        x"E1A5",  -- 419        jp   vi1
        x"10E3",  -- 420        add  c16384
        x"810F",  -- 421 vi1    vi1:    st   t
        x"110F",  -- 422        add  t
        x"810F",  -- 423        st   t
        x"01B2",  -- 424        ld   e+2
        x"501C",  -- 425        shr  14
        x"8310",  -- 426        st   >x
        x"010F",  -- 427        ld   t
        x"6560",  -- 428        mulq vs[b]
        x"1558",  -- 429        add  vb[b]
        x"8110",  -- 430        st   u
        x"010F",  -- 431        ld   t
        x"6562",  -- 432        mulq vs+2[b]
        x"155A",  -- 433        add  vb+2[b]
        x"81F0",  -- 434        st   w7
        x"010F",  -- 435        ld   t
        x"6564",  -- 436        mulq vs+4[b]
        x"155C",  -- 437        add  vb+4[b]
        x"8122",  -- 438        st   ih
        x"010F",  -- 439        ld   t
        x"6566",  -- 440        mulq vs+6[b]
        x"155E",  -- 441        add  vb+6[b]
        x"8124",  -- 442        st   clr
        x"0208",  -- 443        ld   <cls
        x"8310",  -- 444        st   >x
        x"0D68",  -- 445        ld   dyh[x]
        x"3110",  -- 446        sub  u
        x"81F2",  -- 447        st   w7+2
        x"0124",  -- 448        ld   clr
        x"1D70",  -- 449        add  lgd[x]
        x"10F9",  -- 450        add  ccl
        x"8124",  -- 451        st   clr
        x"0D78",  -- 452        ld   xf[x]
        x"8125",  -- 453        st   xfv
        x"0D80",  -- 454        ld   cf[x]
        x"8126",  -- 455        st   cfv
        x"0110",  -- 456        ld   u
        x"5006",  -- 457        shr  3
        x"30CB",  -- 458        sub  c8
        x"500A",  -- 459        shr  5
        x"8108",  -- 460        st   orm
        x"011D",  -- 461        ld   s2
        x"60FC",  -- 462        mulq ch2
        x"30FB",  -- 463        sub  ch1
        x"810F",  -- 464        st   t
        x"011D",  -- 465        ld   s2
        x"610F",  -- 466        mulq t
        x"10C6",  -- 467        add  c7fff
        x"611F",  -- 468        mulq amp
        x"6122",  -- 469        mulq ih
        x"8123",  -- 470        st   gh
        x"0117",  -- 471        ld   f11
        x"D1DF",  -- 472        jn   ca1o
        x"01B5",  -- 473        ld   e+5
        x"60D4",  -- 474        mulq c37
        x"8109",  -- 475        st   okk
        x"40CD",  -- 476        mul  c14
        x"0206",  -- 477        ld   <ql
        x"C1E4",  -- 478        jmp  ca2o
        x"00C4",  -- 479 ca1o   ca1o:   ld   zero
        x"8109",  -- 480        st   okk
        x"01B5",  -- 481        ld   e+5
        x"60FE",  -- 482        mulq cco1
        x"30FD",  -- 483        sub  cco0
        x"8107",  -- 484 ca2o   ca2o: st oco
        x"00C4",  -- 485        ld   zero
        x"810E",  -- 486        st   n
        x"8127",  -- 487        st   twr
        x"8128",  -- 488        st   tcr
        x"31B0",  -- 489        sub  e
        x"8129",  -- 490        st   an
        x"0103",  -- 491        ld   om0
        x"812A",  -- 492        st   omr
        x"0129",  -- 493 wv0    wv0:    ld   an
        x"8132",  -- 494        st   ph
        x"10E3",  -- 495        add  c16384
        x"8133",  -- 496        st   ph+1
        x"10FF",  -- 497        add  cda
        x"8129",  -- 498        st   an
        x"00C3",  -- 499        ld   mone
        x"C141",  -- 500        jmp  sine
        x"010E",  -- 501 wv1    wv1:    ld   n
        x"8310",  -- 502        st   >x
        x"40CB",  -- 503        mul  c8
        x"0206",  -- 504        ld   <ql
        x"8308",  -- 505        st   >wa
        x"011E",  -- 506        ld   fs
        x"6DD0",  -- 507        mulq fw[x]
        x"812B",  -- 508        st   fk
        x"5002",  -- 509        shr  1
        x"112B",  -- 510        add  fk
        x"6135",  -- 511        mulq sn+1
        x"812C",  -- 512        st   aa
        x"012B",  -- 513        ld   fk
        x"112B",  -- 514        add  fk
        x"6125",  -- 515        mulq xfv
        x"6134",  -- 516        mulq sn
        x"810F",  -- 517        st   t
        x"012C",  -- 518        ld   aa
        x"310F",  -- 519        sub  t
        x"812D",  -- 520        st   g0v
        x"8304",  -- 521        st   >wp
        x"012B",  -- 522        ld   fk
        x"6126",  -- 523        mulq cfv
        x"6134",  -- 524        mulq sn
        x"812E",  -- 525        st   gsv
        x"8304",  -- 526        st   >wp
        x"011A",  -- 527        ld   tmh
        x"412A",  -- 528        mul  omr
        x"0206",  -- 529        ld   <ql
        x"1127",  -- 530        add  twr
        x"810F",  -- 531        st   t
        x"011B",  -- 532        ld   tml
        x"612A",  -- 533        mulq omr
        x"110F",  -- 534        add  t
        x"8304",  -- 535        st   >wp
        x"011A",  -- 536        ld   tmh
        x"4DE0",  -- 537        mul  rc[x]
        x"0206",  -- 538        ld   <ql
        x"1128",  -- 539        add  tcr
        x"810F",  -- 540        st   t
        x"011B",  -- 541        ld   tml
        x"6DE0",  -- 542        mulq rc[x]
        x"110F",  -- 543        add  t
        x"8304",  -- 544        st   >wp
        x"0127",  -- 545        ld   twr
        x"1100",  -- 546        add  cph
        x"8127",  -- 547        st   twr
        x"0128",  -- 548        ld   tcr
        x"1101",  -- 549        add  cpc
        x"8128",  -- 550        st   tcr
        x"012A",  -- 551        ld   omr
        x"4102",  -- 552        mul  com
        x"112A",  -- 553        add  omr
        x"812A",  -- 554        st   omr
        x"00C4",  -- 555        ld   zero
        x"812F",  -- 556        st   w6
        x"010E",  -- 557        ld   n
        x"30CB",  -- 558        sub  c8
        x"E247",  -- 559        jp   wv4
        x"012D",  -- 560        ld   g0v
        x"5004",  -- 561        shr  2
        x"8D98",  -- 562        st   g0s[x]
        x"012E",  -- 563        ld   gsv
        x"5010",  -- 564        shr  8
        x"8DA0",  -- 565        st   gss[x]
        x"0117",  -- 566        ld   f11
        x"E23A",  -- 567        jp   wv2
        x"0D90",  -- 568        ld   skw[x]
        x"812F",  -- 569        st   w6
        x"0123",  -- 570 wv2    wv2:    ld   gh
        x"6D88",  -- 571        mulq whs[x]
        x"10D8",  -- 572        add  c64
        x"500E",  -- 573        shr  7
        x"30D1",  -- 574        sub  c31
        x"D241",  -- 575        jn   wv3
        x"00C4",  -- 576        ld   zero
        x"10D1",  -- 577 wv3    wv3:    add  c31
        x"40E1",  -- 578        mul  c2048
        x"0206",  -- 579        ld   <ql
        x"8130",  -- 580        st   wt
        x"00C4",  -- 581        ld   zero
        x"C259",  -- 582        jmp  wv5
        x"012C",  -- 583 wv4    wv4:    ld   aa
        x"10DB",  -- 584        add  c256
        x"5012",  -- 585        shr  9
        x"810F",  -- 586        st   t
        x"5002",  -- 587        shr  1
        x"8110",  -- 588        st   u
        x"40E1",  -- 589        mul  c2048
        x"0206",  -- 590        ld   <ql
        x"812F",  -- 591        st   w6
        x"010F",  -- 592        ld   t
        x"3110",  -- 593        sub  u
        x"3110",  -- 594        sub  u
        x"40DE",  -- 595        mul  c512
        x"0206",  -- 596        ld   <ql
        x"112F",  -- 597        add  w6
        x"812F",  -- 598        st   w6
        x"8130",  -- 599        st   wt
        x"00C7",  -- 600        ld   c2
        x"810D",  -- 601 wv5    wv5: st ye
        x"00C2",  -- 602        ld one
        x"810C",  -- 603 wv6    wv6:    st   yv
        x"110D",  -- 604        add  ye
        x"8310",  -- 605        st   >x
        x"0120",  -- 606        ld   rz
        x"6D40",  -- 607        mulq cr2[x]
        x"6534",  -- 608        mulq sn[b]
        x"10DB",  -- 609        add  c256
        x"5012",  -- 610        shr  9
        x"E26A",  -- 611        jp   wv7
        x"810F",  -- 612        st   t
        x"0130",  -- 613        ld   wt
        x"153A",  -- 614        add  sgn[b]
        x"8130",  -- 615        st   wt
        x"00C4",  -- 616        ld   zero
        x"310F",  -- 617        sub  t
        x"3D44",  -- 618 wv7    wv7:    sub  lm[x]
        x"D26D",  -- 619        jn   wv8
        x"00C4",  -- 620        ld   zero
        x"1D44",  -- 621 wv8    wv8:    add  lm[x]
        x"453C",  -- 622        mul  scl[b]
        x"0206",  -- 623        ld   <ql
        x"1130",  -- 624        add  wt
        x"8130",  -- 625        st   wt
        x"010C",  -- 626        ld   yv
        x"30C2",  -- 627        sub  one
        x"E25B",  -- 628        jp   wv6
        x"0130",  -- 629        ld   wt
        x"8304",  -- 630        st   >wp
        x"0120",  -- 631        ld   rz
        x"4121",  -- 632        mul  dz
        x"1120",  -- 633        add  rz
        x"8120",  -- 634        st   rz
        x"0135",  -- 635        ld   sn+1
        x"E27F",  -- 636        jp   wv9
        x"00C4",  -- 637        ld   zero
        x"3135",  -- 638        sub  sn+1
        x"30E2",  -- 639 wv9    wv9:    sub  c8192
        x"E282",  -- 640        jp   wva
        x"00C4",  -- 641        ld   zero
        x"10E2",  -- 642 wva    wva:    add  c8192
        x"60D6",  -- 643        mulq c42
        x"810F",  -- 644        st   t
        x"0124",  -- 645        ld   clr
        x"500A",  -- 646        shr  5
        x"310F",  -- 647        sub  t
        x"8304",  -- 648        st   >wp
        x"0124",  -- 649        ld   clr
        x"30FA",  -- 650        sub  clf
        x"8124",  -- 651        st   clr
        x"012F",  -- 652        ld   w6
        x"8304",  -- 653        st   >wp
        x"010E",  -- 654        ld   n
        x"8310",  -- 655        st   >x
        x"0DF0",  -- 656        ld   w7[x]
        x"8304",  -- 657        st   >wp
        x"010E",  -- 658        ld   n
        x"10C2",  -- 659        add  one
        x"810E",  -- 660        st   n
        x"30CE",  -- 661        sub  c16
        x"D1ED",  -- 662        jn   wv0
        x"00C8",  -- 663        ld c3
        x"810E",  -- 664 gs1    gs1:    st   n
        x"8310",  -- 665        st   >x
        x"10C2",  -- 666        add  one
        x"30C9",  -- 667        sub  c4
        x"E29E",  -- 668        jp   gs2
        x"10C9",  -- 669        add  c4
        x"8115",  -- 670 gs2    gs2:    st   ad
        x"8308",  -- 671        st   >wa
        x"0DA0",  -- 672        ld   gss[x]
        x"E2A3",  -- 673        jp   gs3
        x"10DB",  -- 674        add  c256
        x"810F",  -- 675 gs3    gs3:    st   t
        x"0DA4",  -- 676        ld   gss+4[y]
        x"40DB",  -- 677        mul  c256
        x"0206",  -- 678        ld   <ql
        x"110F",  -- 679        add  t
        x"8302",  -- 680        st   >wg
        x"0115",  -- 681        ld   ad
        x"10C9",  -- 682        add  c4
        x"8308",  -- 683        st   >wa
        x"0D98",  -- 684        ld   g0s[x]
        x"8302",  -- 685        st   >wg
        x"5010",  -- 686        shr  8
        x"810F",  -- 687        st   t
        x"0115",  -- 688        ld   ad
        x"10CB",  -- 689        add  c8
        x"8308",  -- 690        st   >wa
        x"0D9C",  -- 691        ld   g0s+4[y]
        x"310F",  -- 692        sub  t
        x"810F",  -- 693        st   t
        x"5010",  -- 694        shr  8
        x"10D8",  -- 695        add  c64
        x"8110",  -- 696        st   u
        x"010F",  -- 697        ld   t
        x"40DB",  -- 698        mul  c256
        x"0206",  -- 699        ld   <ql
        x"1110",  -- 700        add  u
        x"8302",  -- 701        st   >wg
        x"010E",  -- 702        ld   n
        x"30C2",  -- 703        sub  one
        x"E298",  -- 704        jp   gs1
        x"C2C1",  -- 705 halt   halt: jmp halt
        x"0001",  -- 706 one
        x"FFFF",  -- 707 mone
        x"0000",  -- 708 zero
        x"8000",  -- 709 cmin
        x"7FFF",  -- 710 c7fff
        x"0002",  -- 711 c2
        x"0003",  -- 712 c3
        x"0004",  -- 713 c4
        x"0007",  -- 714 c7
        x"0008",  -- 715 c8
        x"000C",  -- 716 c12
        x"000E",  -- 717 c14
        x"0010",  -- 718 c16
        x"0014",  -- 719 c20
        x"001C",  -- 720 c28
        x"001F",  -- 721 c31
        x"0020",  -- 722 c32
        x"0022",  -- 723 c34
        x"0025",  -- 724 c37
        x"0028",  -- 725 c40
        x"002A",  -- 726 c42
        x"0030",  -- 727 c48
        x"0040",  -- 728 c64
        x"007F",  -- 729 c127
        x"0080",  -- 730 c128
        x"0100",  -- 731 c256
        x"017F",  -- 732 c383
        x"01F8",  -- 733 c504
        x"0200",  -- 734 c512
        x"0237",  -- 735 c567
        x"03C0",  -- 736 c960
        x"0800",  -- 737 c2048
        x"2000",  -- 738 c8192
        x"4000",  -- 739 c16384
        x"7F80",  -- 740 c32640
        x"1CCD",  -- 741 c225
        x"6312",  -- 742 c774
        x"F654",  -- 743 crr
        x"2467",  -- 744 cws
        x"5687",  -- 745 cq1
        x"2810",  -- 746 cq2
        x"FF66",  -- 747 cqs
        x"399A",  -- 748 c45
        x"1249",  -- 749 k14
        x"0110",  -- 750 cday
        x"00A4",  -- 751 cr0
        x"1F5C",  -- 752 cr1
        x"C180",  -- 753 cn42
        x"04CD",  -- 754 ca0
        x"2333",  -- 755 ca1
        x"2B33",  -- 756 ca3
        x"2666",  -- 757 c03
        x"4C19",  -- 758 cz
        x"1FBE",  -- 759 cd0
        x"1140",  -- 760 cd1
        x"4090",  -- 761 ccl
        x"00E3",  -- 762 clf
        x"1F40",  -- 763 ch1
        x"08FC",  -- 764 ch2
        x"0230",  -- 765 cco0
        x"03A4",  -- 766 cco1
        x"E47E",  -- 767 cda
        x"61BE",  -- 768 cph
        x"A62A",  -- 769 cpc
        x"2249",  -- 770 com
        x"15BB",  -- 771 om0
        x"02F2",  -- 772 osx
        x"00F7",  -- 773 osy
        x"0029",  -- 774 oho
        x"0173",  -- 775 oco
        x"000B",  -- 776 orm
        x"0000",  -- 777 okk
        x"FFF8",  -- 778 ofl
        x"0001",  -- 779 bt
        x"0000",  -- 780 yv
        x"0002",  -- 781 ye
        x"0000",  -- 782 n
        x"FDB0",  -- 783 t
        x"003D",  -- 784 u
        x"0204",  -- 785 v
        x"0001",  -- 786 d
        x"6C58",  -- 787 yb
        x"007E",  -- 788 uv
        x"0001",  -- 789 ad
        x"C300",  -- 790 tt
        x"8000",  -- 791 f11
        x"0000",  -- 792 f8
        x"0000",  -- 793 f7
        x"0002",  -- 794 tmh
        x"5BB3",  -- 795 tml
        x"02D0",  -- 796 day
        x"2000",  -- 797 s2
        x"705F",  -- 798 fs
        x"1BCC",  -- 799 amp
        x"065E",  -- 800 rz
        x"E8E2",  -- 801 dz
        x"3CF4",  -- 802 ih
        x"0C7C",  -- 803 gh
        x"3484",  -- 804 clr
        x"71C7",  -- 805 xfv
        x"3CAE",  -- 806 cfv
        x"1BE0",  -- 807 twr
        x"62A0",  -- 808 tcr
        x"47E0",  -- 809 an
        x"A243",  -- 810 omr
        x"1C24",  -- 811 fk
        x"1B41",  -- 812 aa
        x"F515",  -- 813 g0v
        x"0A2D",  -- 814 gsv
        x"3800",  -- 815 w6
        x"3842",  -- 816 wt
        x"0000",  -- 817
        x"2362",  -- 818 ph
        x"6362",  -- 819
        x"61AC",  -- 820 sn
        x"52A7",  -- 821
        x"0190",  -- 822 sya
        x"01F4",  -- 823
        x"007D",  -- 824 syb
        x"00F0",  -- 825
        x"0400",  -- 826 sgn
        x"0020",  -- 827
        x"0040",  -- 828 scl
        x"0001",  -- 829
        x"0000",  -- 830
        x"0000",  -- 831
        x"2874",  -- 832 cr2
        x"4000",  -- 833
        x"2874",  -- 834
        x"7FFF",  -- 835
        x"000F",  -- 836 lm
        x"001F",  -- 837
        x"0007",  -- 838
        x"001F",  -- 839
        x"0001",  -- 840 fsh
        x"0040",  -- 841
        x"0800",  -- 842
        x"0000",  -- 843
        x"0000",  -- 844
        x"0000",  -- 845
        x"0000",  -- 846
        x"0000",  -- 847
        x"305E",  -- 848 kw
        x"67C2",  -- 849
        x"5F65",  -- 850
        x"E01F",  -- 851
        x"347C",  -- 852
        x"741F",  -- 853
        x"7C00",  -- 854
        x"C01F",  -- 855
        x"0FDD",  -- 856 vb
        x"0BFB",  -- 857
        x"2A30",  -- 858
        x"46E0",  -- 859
        x"6666",  -- 860
        x"3CF4",  -- 861
        x"00A5",  -- 862
        x"0224",  -- 863
        x"FC1E",  -- 864 vs
        x"F6B8",  -- 865
        x"1CB0",  -- 866
        x"72C0",  -- 867
        x"D68D",  -- 868
        x"DA52",  -- 869
        x"017F",  -- 870
        x"02C7",  -- 871
        x"0004",  -- 872 dyh
        x"0008",  -- 873
        x"0006",  -- 874
        x"0009",  -- 875
        x"0012",  -- 876
        x"0007",  -- 877
        x"000F",  -- 878
        x"0004",  -- 879
        x"0000",  -- 880 lgd
        x"FE00",  -- 881
        x"FED4",  -- 882
        x"FDA9",  -- 883
        x"FBA9",  -- 884
        x"FE30",  -- 885
        x"FC30",  -- 886
        x"0000",  -- 887
        x"71C7",  -- 888 xf
        x"71C7",  -- 889
        x"71C7",  -- 890
        x"5555",  -- 891
        x"5555",  -- 892
        x"5555",  -- 893
        x"5555",  -- 894
        x"0000",  -- 895
        x"3CAE",  -- 896 cf
        x"3CAE",  -- 897
        x"5B06",  -- 898
        x"795D",  -- 899
        x"795D",  -- 900
        x"795D",  -- 901
        x"795D",  -- 902
        x"0000",  -- 903
        x"2C75",  -- 904 whs
        x"1D5F",  -- 905
        x"1367",  -- 906
        x"0CD2",  -- 907
        x"43C0",  -- 908
        x"2CC2",  -- 909
        x"1D92",  -- 910
        x"1389",  -- 911
        x"5800",  -- 912 skw
        x"4000",  -- 913
        x"3000",  -- 914
        x"2800",  -- 915
        x"D800",  -- 916
        x"A000",  -- 917
        x"7800",  -- 918
        x"5800",  -- 919
        x"06B2",  -- 920 g0s
        x"FD42",  -- 921
        x"EEF9",  -- 922
        x"E817",  -- 923
        x"FDB6",  -- 924
        x"072F",  -- 925
        x"106F",  -- 926
        x"0EA4",  -- 927
        x"0000",  -- 928 gss
        x"0008",  -- 929
        x"000F",  -- 930
        x"0009",  -- 931
        x"FFFC",  -- 932
        x"FFF6",  -- 933
        x"FFF5",  -- 934
        x"FFFF",  -- 935
        x"0000",  -- 936 h
        x"1860",  -- 937
        x"4000",  -- 938
        x"4000",  -- 939
        x"0000",  -- 940
        x"7FE0",  -- 941
        x"DC1C",  -- 942
        x"4000",  -- 943
        x"0000",  -- 944 e
        x"30C0",  -- 945
        x"4000",  -- 946
        x"4000",  -- 947
        x"0000",  -- 948
        x"7FE0",  -- 949
        x"DC1C",  -- 950
        x"4000",  -- 951
        x"0000",  -- 952 of
        x"1860",  -- 953
        x"0000",  -- 954
        x"0000",  -- 955
        x"0000",  -- 956
        x"0000",  -- 957
        x"0000",  -- 958
        x"0000",  -- 959
        x"3EEE",  -- 960 cur
        x"7199",  -- 961
        x"7568",  -- 962
        x"0A0D",  -- 963
        x"0E9B",  -- 964
        x"011A",  -- 965
        x"FB62",  -- 966
        x"03E0",  -- 967
        x"F1E8",  -- 968
        x"FEDC",  -- 969
        x"04C4",  -- 970
        x"FC00",  -- 971
        x"0000",  -- 972
        x"0000",  -- 973
        x"0000",  -- 974
        x"0000",  -- 975
        x"145F",  -- 976 fw
        x"1BB5",  -- 977
        x"25AE",  -- 978
        x"333F",  -- 979
        x"116C",  -- 980
        x"17B2",  -- 981
        x"203A",  -- 982
        x"2BD4",  -- 983
        x"0EE7",  -- 984
        x"1444",  -- 985
        x"1B90",  -- 986
        x"257C",  -- 987
        x"0CBF",  -- 988
        x"1155",  -- 989
        x"1792",  -- 990
        x"200F",  -- 991
        x"00C5",  -- 992 rc
        x"0160",  -- 993
        x"012B",  -- 994
        x"0010",  -- 995
        x"FEC1",  -- 996
        x"FE60",  -- 997
        x"FFA1",  -- 998
        x"0200",  -- 999
        x"03C9",  -- 1000
        x"0333",  -- 1001
        x"FFF3",  -- 1002
        x"FC0F",  -- 1003
        x"FADA",  -- 1004
        x"FE6E",  -- 1005
        x"055A",  -- 1006
        x"0AA1",  -- 1007
        x"46E0",  -- 1008 w7
        x"5E80",  -- 1009
        x"F409",  -- 1010
        x"0000",  -- 1011
        x"0000",  -- 1012
        x"0000",  -- 1013
        x"0000",  -- 1014
        x"0000",  -- 1015
        x"0000",  -- 1016
        x"0000",  -- 1017
        x"0000",  -- 1018
        x"0000",  -- 1019
        x"0000",  -- 1020
        x"0000",  -- 1021
        x"0000",  -- 1022
        x"0000");  -- 1023
    attribute no_rw_check of r_pm : signal is true;
    signal s_pmq : std_logic_vector(15 downto 0) := (others => '0');

    -- timing class
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_cls  : std_logic_vector(2 downto 0) := "000";
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal k_dl   : unsigned(5 downto 0) := to_unsigned(8, 6);
    signal k_cx   : unsigned(2 downto 0) := "010";                          -- half a column
    signal k_x0   : signed(9 downto 0) := to_signed(-490, 10);
    signal k_x1   : unsigned(9 downto 0) := to_unsigned(1010, 10);
    signal s_sd   : std_logic := '0';
    signal s_slow : std_logic := '0';

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr, g_ph, g_arm, g_sel, g_par, g_avid, g_go : std_logic := '0';
    signal g_rsr  : std_logic_vector(2 downto 0) := "000";
    signal g_pc   : unsigned(3 downto 0) := "1000";
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    -- input
    signal s1_y, s1_u, s1_v : unsigned(7 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '1';
    signal s2_y   : unsigned(7 downto 0) := (others => '0');
    signal s_bph  : unsigned(1 downto 0) := "00";
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_raq, s_rbq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_rad, s_rbd : std_logic_vector(15 downto 0);
    signal s_raa, s_rba : unsigned(7 downto 0);
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_sw   : std_logic_vector(4 downto 0) := "10010";
    signal s_av5, s_av6 : std_logic := '0';
    signal x_go   : std_logic;
    signal x_on   : std_logic := '0';
    signal s_x    : unsigned(11 downto 0) := (others => '0');
    signal sl     : unsigned(1 downto 0);
    signal f_ld1, f_ld0, f_l1d, f_l0d, f_ph, f_c0, f_st : std_logic := '0';

    -- the field's numbers
    signal n_bk   : std_logic := '0';
    signal n_sx   : signed(11 downto 0) := to_signed(754, 12);
    signal n_sy   : signed(10 downto 0) := to_signed(247, 11);
    signal n_ho   : unsigned(6 downto 0) := to_unsigned(41, 7);
    signal n_co   : signed(10 downto 0) := to_signed(371, 11);
    signal n_rm   : unsigned(3 downto 0) := to_unsigned(11, 4);
    signal n_k    : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal n_big : std_logic := '0';
    signal n_merc : std_logic := '0';
    signal n_fine : std_logic := '0';
    signal n_vid : std_logic := '0';

    -- the line's numbers
    signal l_bk   : std_logic := '0';
    signal l_sky  : std_logic := '1';
    signal l_zero : std_logic := '1';
    signal l_vs   : std_logic := '0';                                        -- the camera is this line's sky
    signal l_v2   : unsigned(10 downto 0) := (others => '0');
    signal l_v2s  : unsigned(6 downto 0) := (others => '0');
    signal l_ke   : unsigned(11 downto 0) := (others => '0');
    signal l_n    : unsigned(1 downto 0) := "00";

    -- between the lines
    type t_q is (Q_IDLE, Q_F0, Q_F1, Q_L0, Q_L1, Q_DIV, Q_W0, Q_W1, Q_W2, Q_W3, Q_W4, Q_W5, Q_W6, Q_W7);
    signal q_st   : t_q := Q_IDLE;
    signal q_cnt  : unsigned(4 downto 0) := (others => '0');
    signal q_wv   : unsigned(3 downto 0) := (others => '0');
    signal q_dv   : signed(13 downto 0) := (others => '1');
    signal q_v    : unsigned(12 downto 0);
    signal q_ad   : unsigned(12 downto 0);
    signal q_sh   : unsigned(18 downto 0) := (others => '0');
    signal q_r    : unsigned(13 downto 0) := (others => '0');
    signal q_m    : unsigned(5 downto 0) := (others => '0');
    signal q_e    : unsigned(4 downto 0) := (others => '0');
    signal q_fd   : unsigned(4 downto 0) := (others => '0');
    signal q_gs   : signed(15 downto 0) := (others => '0');
    signal q_wh, q_wz : unsigned(5 downto 0) := (others => '0');
    signal q_wx   : unsigned(4 downto 0) := (others => '0');
    signal q_aa, q_ab : signed(16 downto 0) := (others => '0');
    signal q_sa, q_sb : std_logic_vector(15 downto 0) := (others => '0');
    signal q_b    : std_logic;
    signal q_cj   : unsigned(4 downto 0);
    signal q_pra  : unsigned(6 downto 0);
    signal s_prq  : std_logic_vector(15 downto 0) := (others => '0');
    signal q_awe, q_bwe : std_logic_vector(3 downto 0);
    signal q_awa, q_bwa : unsigned(3 downto 0);
    signal q_awd, q_bwd : std_logic_vector(15 downto 0);

    -- heights
    signal s_hba  : unsigned(7 downto 0);
    signal s_hbw  : unsigned(7 downto 0);
    signal s_hbwe : std_logic;
    signal s_hbq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_ha   : signed(11 downto 0) := (others => '0');
    signal s_hh   : signed(11 downto 0) := (others => '0');
    signal s_ea   : signed(12 downto 0) := (others => '0');
    signal s_el   : std_logic := '0';
    signal s_e, s_ed : signed(15 downto 0) := (others => '0');
    signal s_nh   : signed(11 downto 0) := (others => '0');
    signal s_gsq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_gsa  : unsigned(7 downto 0);

    -- the units' products and their sums
    type t_p13 is array (0 to 3) of signed(12 downto 0);
    signal u_pz, u_px, u_pe : t_p13 := (others => (others => '0'));
    signal s_hs   : signed(16 downto 0) := (others => '0');
    signal s_z01, s_z23, s_x01, s_x23 : signed(13 downto 0) := (others => '0');
    signal s_zs   : signed(15 downto 0) := (others => '0');
    signal s_xs   : signed(14 downto 0) := (others => '0');
    signal s_ah   : signed(18 downto 0) := (others => '0');
    signal s_az   : signed(17 downto 0) := (others => '0');
    signal s_ax   : signed(16 downto 0) := (others => '0');
    signal s_hn   : signed(11 downto 0) := (others => '0');
    signal s_x2s, s_x2d : signed(11 downto 0) := (others => '0');
    signal s_z3   : signed(12 downto 0) := (others => '0');

    -- places
    signal s_ux   : signed(9 downto 0) := (others => '0');
    signal s_up   : unsigned(9 downto 0) := (others => '0');
    signal s_sgd  : std_logic := '0';
    signal m_a, m_ad : signed(11 downto 0) := (others => '0');
    signal m_b    : unsigned(9 downto 0) := (others => '0');
    signal m_bd   : unsigned(4 downto 0) := (others => '0');
    signal m_1    : signed(12 downto 0) := (others => '0');
    signal m_p    : signed(17 downto 0) := (others => '0');
    signal s_p    : signed(13 downto 0) := (others => '0');
    signal s_elr  : signed(14 downto 0) := (others => '0');
    signal s_cc   : unsigned(10 downto 0) := (others => '0');
    signal s_elv, s_el2 : unsigned(13 downto 0) := (others => '0');
    signal s_rx   : signed(14 downto 0) := (others => '0');
    signal s_dyr, s_dxr : signed(13 downto 0) := (others => '0');
    signal s_dq   : unsigned(9 downto 0) := (others => '0');
    signal s_far, s_fa2 : std_logic := '0';
    signal s_d2   : unsigned(15 downto 0) := (others => '0');
    signal s_a1   : signed(12 downto 0) := (others => '0');
    signal s_alp  : unsigned(6 downto 0) := (others => '0');
    signal s_c8   : unsigned(7 downto 0) := (others => '0');
    signal s_tba  : unsigned(8 downto 0);
    signal s_tbq  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_m, s_md : unsigned(7 downto 0) := (others => '0');
    signal s_tm   : unsigned(8 downto 0) := (others => '0');
    signal s_mh   : unsigned(7 downto 0) := (others => '0');
    signal s_t7r  : signed(10 downto 0) := (others => '0');
    signal s_ovb  : std_logic := '0';
    signal s_hi   : unsigned(10 downto 0) := (others => '0');
    signal s_t7, s_th, s_w : unsigned(6 downto 0) := (others => '0');
    signal s_df   : signed(7 downto 0) := (others => '0');
    signal s_rr   : unsigned(2 downto 0);
    signal s_scq  : std_logic_vector(15 downto 0) := (others => '0');

    -- the mirror of the sky
    signal s_tq, s_tr : signed(13 downto 0) := (others => '0');
    signal s_sa   : unsigned(8 downto 0) := (others => '0');
    signal s_stq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_day, s_dly : signed(7 downto 0) := (others => '0');
    signal s_dau, s_dav, s_dlu, s_dlv : signed(6 downto 0) := (others => '0');
    signal s_qv   : signed(8 downto 0) := (others => '0');
    signal s_sy   : signed(5 downto 0) := (others => '0');
    signal s_su, s_sv : signed(4 downto 0) := (others => '0');
    signal s_stw  : std_logic;

    -- colours
    signal s_si   : unsigned(6 downto 0) := (others => '0');
    signal s_ska  : unsigned(8 downto 0);
    signal s_skq  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_skr  : signed(8 downto 0) := (others => '0');
    signal s_wca  : unsigned(8 downto 0);
    signal s_sca  : unsigned(7 downto 0);
    signal s_wcq  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_xr, s_o : signed(8 downto 0) := (others => '0');
    signal s_b0, s_b1, s_b2, s_b3 : signed(9 downto 0) := (others => '0');
    signal m1_a, m1_ad : signed(10 downto 0) := (others => '0');
    signal m1_h   : unsigned(3 downto 0) := (others => '0');
    signal m1_1   : signed(11 downto 0) := (others => '0');
    signal m1_p   : signed(15 downto 0) := (others => '0');
    signal s_c1, s_c1a, s_c1b, s_c1c : signed(11 downto 0) := (others => '0');
    signal m2_a, m2_ad : signed(12 downto 0) := (others => '0');
    signal m2_h   : unsigned(2 downto 0) := (others => '0');
    signal m2_1   : signed(13 downto 0) := (others => '0');
    signal m2_p   : signed(16 downto 0) := (others => '0');
    signal s_c2, s_c2a, s_c2b, s_c2c, s_c2d : signed(11 downto 0) := (others => '0');

    -- between the columns
    signal s_dy, s_du, s_dv : signed(12 downto 0) := (others => '0');
    signal s_yy, s_uu, s_vv : signed(13 downto 0) := (others => '0');
    signal s_cyr  : unsigned(7 downto 0) := (others => '0');
    signal s_cp   : unsigned(10 downto 0) := (others => '0');
    signal s_ysm  : signed(12 downto 0) := (others => '0');
    signal s_ys0, s_ys1 : unsigned(9 downto 0) := (others => '0');
    signal s_y3   : unsigned(11 downto 0) := (others => '0');
    signal s_y11  : unsigned(9 downto 0) := (others => '0');
    signal s_u0, s_u1, s_u2, s_v0, s_v1 : signed(9 downto 0) := (others => '0');
    signal p_av   : std_logic_vector(4 downto 1) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(6 downto 1) := (others => '1');
    signal s_out  : t_video_stream_yuv444_30b;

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
    signal c_wa   : unsigned(8 downto 0) := (others => '0');                 -- where the next table word goes
    signal c_pd   : std_logic_vector(2 downto 0) := "000";                   -- a word for r_sk, r_wc, r_sc waits until no line runs
    signal c_hold, c_wt : std_logic;
    signal w_wp, w_wg : std_logic;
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
                    s_cls <= "100"; s_wm1 <= to_unsigned(719, 11);  k_dl <= to_unsigned(36, 6);
                when 4 =>                                                          -- 480p
                    s_cls <= "011"; s_wm1 <= to_unsigned(719, 11);  k_dl <= to_unsigned(18, 6);
                when 8 =>                                                          -- 576i
                    s_cls <= "110"; s_wm1 <= to_unsigned(719, 11);  k_dl <= to_unsigned(30, 6);
                when 12 =>                                                         -- 576p
                    s_cls <= "101"; s_wm1 <= to_unsigned(719, 11);  k_dl <= to_unsigned(15, 6);
                when 5 | 6 | 14 =>                                                 -- 720p
                    s_cls <= "010"; s_wm1 <= to_unsigned(1279, 11); k_dl <= to_unsigned(12, 6);
                when 1 | 2 | 10 =>                                                 -- 1080i
                    s_cls <= "001"; s_wm1 <= to_unsigned(1919, 11); k_dl <= to_unsigned(16, 6);
                when others =>                                                     -- 1080p
                    s_cls <= "000"; s_wm1 <= to_unsigned(1919, 11); k_dl <= to_unsigned(8, 6);
            end case;
            case to_integer(unsigned(s_tid)) is
                when 11 | 3 | 9 | 7 | 13 | 15 => s_slow <= '1';                -- 24 .. 30 fields a second
                when others                   => s_slow <= '0';
            end case;
            -- half a column's width, the place 5 columns before the first one (from the middle), 7 columns before it (from the left)
            if s_cls(2 downto 1) = "00" then
                k_cx <= "010"; k_x0 <= to_signed(-490, 10); k_x1 <= to_unsigned(1010, 10); s_sd <= '0';
            elsif s_cls = "010" then
                k_cx <= "011"; k_x0 <= to_signed(-495, 10); k_x1 <= to_unsigned(1003, 10); s_sd <= '0';
            else
                k_cx <= "100"; k_x0 <= to_signed(-380, 10); k_x1 <= to_unsigned(92, 10);   s_sd <= '1';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Generated avid. It starts 3 or 4 clocks after the source's first avid rise of the line, whichever keeps the hsync -> start parity at the
    -- source's usual value (saturating vote), and ends after the timing's width (or at hsync). The encoders pair Cb / Cr by counting from hsync.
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
            s_bph <= s_bph + 1;
            if g_avr = '1' and g_arm = '1' then
                g_arm    <= '0';
                g_rsr(0) <= '1';
                g_sel    <= g_ph xor g_par;
                s_bph    <= (others => g_ph xor g_par);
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
    -- Input, the two rings, field start, the line's clock
    ---------------------------------------------------------------------------
    s_rad <= "00000" & g_avid & s2_vs & s2_hs & std_logic_vector(s2_y);
    s_raa <= s_wp - 50;
    s_rba <= s_wp - 36;
    s_rbd(15 downto 8) <= (others => '0');
    s_rbd(7 downto 0) <= std_logic_vector(s2_y) when s_bph = 0 else (others => '0') when s_bph = 1
                    else (not s1_u(7)) & std_logic_vector(s1_u(6 downto 0)) when s_bph = 2
                    else (not s1_v(7)) & std_logic_vector(s1_v(6 downto 0));

    p_rings : process(clk)
    begin
        if rising_edge(clk) then
            r_ra(to_integer(s_wp)) <= s_rad;
            s_raq <= r_ra(to_integer(s_raa));
            r_rb(to_integer(s_wp)) <= s_rbd;
            s_rbq <= r_rb(to_integer(s_rba));
        end if;
    end process;

    x_go <= s_av5 and not s_av6;
    sl   <= s_x(1 downto 0);

    p_in : process(clk)
        variable v_y : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            if data_in.avid = '1' then                 -- (the last pixel stays)
                s1_y <= unsigned(data_in.y(9 downto 2));
                s1_v <= unsigned(data_in.u(9 downto 2));                     -- (the hardware carries Cr on u and Cb on v)
                s1_u <= unsigned(data_in.v(9 downto 2));
            end if;
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            v_y := ('0' & s1_y) - 16;
            if v_y(8) = '1' then
                s2_y <= (others => '0');
            else
                s2_y <= v_y(7 downto 0);
            end if;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
            s_wp  <= s_wp + 1;
            s_av5 <= g_avid;
            s_av6 <= s_av5;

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
                n_bk <= not n_bk;
            end if;

            if x_go = '1' then
                s_x  <= (others => '0');
                x_on <= '1';
            elsif x_on = '1' then
                s_x <= s_x + 1;
                if s_out.avid = '1' and p_av(4) = '0' then
                    x_on <= '0';
                end if;
            end if;

            -- the first column passes: f_ld1 at X 1 .. 4, f_ld0 at 5 .. 8, f_ph at 7 .. 10, f_c0 at 43 .. 46
            if sl = 0 then
                f_ld1 <= '0'; f_ld0 <= '0';
                if s_x(11 downto 3) = 0 and x_on = '1' then
                    f_ld1 <= not s_x(2);
                    f_ld0 <= s_x(2);
                end if;
            end if;
            f_l1d <= f_ld1; f_l0d <= f_ld0;
            if sl = 2 then
                f_ph <= '0'; f_c0 <= '0';
                if s_x(11 downto 2) = 1 then f_ph <= '1'; end if;
                if s_x(11 downto 2) = 10 then f_c0 <= '1'; end if;
            end if;
            if x_on = '0' then
                f_st <= '0';
            elsif f_c0 = '1' then
                f_st <= '1';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Between the lines. While a line runs, the numbers of the next one are worked out: Q = height * 512 / slope, its logarithm, and for each of the
    -- 16 waves fade, weights x fade, phase at the line's start = (direction * Q) + time, step a column.
    ---------------------------------------------------------------------------
    p_par : process(clk)
    begin
        if rising_edge(clk) then
            if w_wp = '1' then
                r_par(to_integer(not n_bk & c_wa(6 downto 0))) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_prq <= r_par(to_integer(n_bk & q_pra));
        end if;
    end process;

    q_pra <= "0010111" when q_st = Q_F0 else
             "000" & q_dv(13) & "111" when q_st = Q_L0 else
             q_wv & "101" when q_st = Q_W0 else
             q_wv & "001" when q_st = Q_W1 else
             q_wv & '1' & q_dv(13) & '0' when q_st = Q_W2 or q_st = Q_W3 else
             q_wv & "01" & q_dv(13) when q_st = Q_W5 and q_cnt >= 18 else
             q_wv & "000";

    q_ad <= unsigned(q_dv(12 downto 0)) xor (12 downto 0 => q_dv(13));
    q_v(12 downto 7) <= q_ad(12 downto 7);
    q_v(6)           <= '1' when q_ad(12 downto 6) = 0 else q_ad(6);
    q_v(5 downto 0)  <= (others => '0') when q_ad(12 downto 6) = 0 else q_ad(5 downto 0);

    q_cj <= q_cnt + ("00" & q_wv(3 downto 2) & '0');
    p_qb : process(all)
    begin
        q_b <= '0';
        for k in 0 to 18 loop
            if q_cnt = k then
                q_b <= q_sh(k);
            end if;
        end loop;
    end process;

    p_seq : process(clk)
        variable v_r : unsigned(13 downto 0);
        variable v_t : unsigned(14 downto 0);
        variable v_d : signed(11 downto 0);
        variable v_s : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            case q_st is
                when Q_IDLE => null;
                when Q_F0 => q_st <= Q_F1;
                when Q_F1 => q_st <= Q_L0; q_dv <= signed(s_prq(13 downto 0));
                when Q_L0 => q_st <= Q_L1;
                when Q_L1 => q_st <= Q_DIV;
                    q_sh  <= unsigned(s_prq) & "000";
                    q_r   <= (others => '0');
                    q_m   <= (others => '0');
                    q_cnt <= to_unsigned(24, 5);
                when Q_DIV =>
                    v_r := q_r(12 downto 0) & q_sh(18);
                    v_t := ('0' & v_r) - ("00" & q_v);
                    if v_t(14) = '1' then q_r <= v_r; else q_r <= v_t(13 downto 0); end if;
                    q_sh <= q_sh(17 downto 0) & not v_t(14);
                    if q_m(5) = '0' then                                      -- the first 1 and the five places after it
                        q_m <= q_m(4 downto 0) & not v_t(14);
                    end if;
                    if q_m = 0 then
                        q_e <= q_cnt;
                    end if;
                    q_cnt <= q_cnt - 1;
                    q_wv  <= (others => '0');
                    if q_cnt = 0 then
                        q_st <= Q_W0;
                    end if;
                when Q_W0 => q_st <= Q_W1;
                when Q_W1 => q_st <= Q_W2;
                    v_d := signed(resize(unsigned(s_prq(9 downto 0)), 12)) - signed(resize(q_e & q_m(4 downto 0), 12));
                    if v_d(11) = '1' then q_fd <= "00000";
                    elsif v_d(10 downto 4) /= 0 then q_fd <= "10000";
                    else q_fd <= '0' & unsigned(v_d(3 downto 0)); end if;
                when Q_W2 => q_st <= Q_W3;
                    q_gs  <= signed(s_prq);
                    q_cnt <= (others => '0');
                    q_wh  <= (others => '0'); q_wx <= (others => '0'); q_wz <= (others => '0');
                when Q_W3 =>
                    q_cnt <= q_cnt + 1;
                    q_fd  <= '0' & q_fd(4 downto 1);
                    if q_fd(0) = '1' then
                        q_wh <= ('0' & q_wh(5 downto 1)) + ('0' & unsigned(s_prq(15 downto 11)));
                        q_wx <= ('0' & q_wx(4 downto 1)) + ('0' & (s_prq(9) and not q_wv(3)) & unsigned(s_prq(8 downto 6)));
                        q_wz <= ('0' & q_wz(5 downto 1)) + ('0' & unsigned(s_prq(4 downto 0)));
                    else
                        q_wh <= '0' & q_wh(5 downto 1);
                        q_wx <= '0' & q_wx(4 downto 1);
                        q_wz <= '0' & q_wz(5 downto 1);
                    end if;
                    if q_cnt = 4 then q_st <= Q_W4; end if;
                when Q_W4 => q_st <= Q_W5;
                    q_cnt <= (others => '0');
                    q_aa  <= (others => '0'); q_ab <= (others => '0');
                when Q_W5 =>
                    q_cnt <= q_cnt + 1;
                    v_s := q_aa;
                    if q_b = '1' then v_s := q_aa + signed(s_prq); end if;
                    q_aa <= shift_right(v_s, 1);
                    if q_cj < 25 then q_sa <= v_s(0) & q_sa(15 downto 1); end if;
                    v_s := q_ab;
                    if q_b = '1' then v_s := q_ab + q_gs; end if;
                    q_ab <= shift_right(v_s, 1);
                    q_sb <= v_s(0) & q_sb(15 downto 1);
                    if q_cj = 30 then q_st <= Q_W6; end if;
                when Q_W6 => q_st <= Q_W7;
                when Q_W7 =>
                    q_wv <= q_wv + 1;
                    if q_wv = 15 then q_st <= Q_IDLE; else q_st <= Q_W0; end if;
            end case;

            if s_fld = '1' then
                q_st <= Q_F0;
                l_n  <= "11";
            elsif x_go = '1' then                                             -- a line starts with what was worked out; on to the next one
                q_st   <= Q_L0;
                q_dv   <= q_dv + signed("00000000" & k_dl);
                l_bk   <= not l_bk;
                l_sky  <= q_dv(13);
                l_zero <= q_dv(13) or l_sky;
                l_vs   <= q_dv(13) and n_vid;
                l_v2   <= q_ad(12 downto 2);
                l_v2s  <= q_ad(9 downto 3);
                if q_ad(12 downto 10) /= 0 or n_vid = '1' then
                    l_v2s <= (others => '1');
                end if;
                l_ke   <= '0' & q_sh(12 downto 2);
                if q_sh(18 downto 13) /= 0 then                                -- (further off a wave's height would overshoot from line to line)
                    l_ke <= "011111111111";
                end if;
                l_n    <= l_n + 1;
            end if;
        end if;
    end process;

    p_qw : process(all)
        variable v_i : unsigned(1 downto 0);
    begin
        q_awe <= "0000"; q_bwe <= "0000";
        for j in 0 to 3 loop
            if q_wv(3 downto 2) = j then
                if q_st = Q_W6 or q_st = Q_W7 then q_awe(j) <= '1'; end if;
                if q_st = Q_W4 then q_bwe(j) <= '1'; end if;
            end if;
        end loop;
        v_i   := q_wv(1 downto 0) - 1;
        if q_st = Q_W6 then
            q_awd <= std_logic_vector(unsigned(q_sa) + unsigned(s_prq));
            q_awa <= not l_bk & '1' & v_i;
        else
            q_awd <= q_sb;
            q_awa <= not l_bk & '0' & v_i;
        end if;
        q_bwa <= not l_bk & '0' & (not q_wv(1)) & q_wv(0);
        q_bwd <= std_logic_vector(q_wh(4 downto 0)) & s_prq(10) & std_logic_vector(q_wx(3 downto 0)) & s_prq(5) & std_logic_vector(q_wz(4 downto 0));
        if q_wv(3) = '1' then                                                 -- (the slow half's direction towards the horizon is not faded)
            q_bwd(15 downto 11) <= s_prq(15 downto 11);
            q_bwd(9) <= s_prq(9);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The height above a column, from the line above, times 1 / slope: how far the ray's end moves (s_e)
    ---------------------------------------------------------------------------
    p_hba : process(all)
        variable v_c : unsigned(8 downto 0);
    begin
        v_c := s_x(10 downto 2) + unsigned'("00000000" & sl(0));
        s_hba <= v_c(8 downto 1);
        if sl(1) = '1' then                                                   -- 2: the same place again (4 columns ago), 3: 8 ago, for its colour
            s_hba <= v_c(8 downto 1) - unsigned'("00000" & sl(0) & (not sl(0)) & '0');
        end if;
        s_hbw  <= s_x(10 downto 3) - 2;
        s_hbwe <= '0';
        if sl = 0 and s_x(2) = '1' and x_on = '1' then
            s_hbwe <= '1';
        end if;
    end process;

    p_hb : process(clk)
    begin
        if rising_edge(clk) then
            if s_hbwe = '1' then
                r_hb(to_integer(s_hbw)) <= "0000" & std_logic_vector(s_nh);
            end if;
            s_hbq <= r_hb(to_integer(s_hba));
        end if;
    end process;

    p_hgt : process(clk)
        variable v_a : signed(12 downto 0);
        variable v_l : std_logic_vector(2 downto 0);
        variable v_k : unsigned(2 downto 0);
        variable v_s : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            if sl = 1 then
                s_ha <= signed(s_hbq(11 downto 0));
            end if;
            if sl = 2 then
                v_s  := resize(s_ha, 13) + signed(s_hbq(11 downto 0));
                s_hh <= v_s(12 downto 1);
                if l_zero = '1' then
                    s_hh <= (others => '0');
                end if;
            end if;
            -- s_hh x l_ke, three bits a clock, from slot 3 to slot 2
            case sl is
                when "11"   => v_k := l_ke(2 downto 0);
                when "00"   => v_k := l_ke(5 downto 3);
                when "01"   => v_k := l_ke(8 downto 6);
                when others => v_k := l_ke(11 downto 9);
            end case;
            v_a := s_ea;
            for k in 0 to 2 loop
                if v_k(k) = '1' then
                    v_a := v_a + resize(s_hh, 13);
                end if;
                v_l(k) := v_a(0);
                v_a := shift_right(v_a, 1);
            end loop;
            s_ea <= v_a;
            s_el <= v_l(2);
            if sl = 2 then
                s_ea <= (others => '0');
                s_e  <= v_a(11 downto 0) & signed(v_l) & s_el;
            end if;
            s_ed <= s_e;
            -- this line's height: half way between the line above's and what the waves say
            v_s  := resize(s_hn, 13) + signed(s_hbq(11 downto 0));
            if l_zero = '1' then
                v_s := resize(s_hn, 13);
            end if;
            s_nh <= v_s(12 downto 1);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The four units
    ---------------------------------------------------------------------------
    s_gsa <= n_bk & "000" & f_ld1 & f_ld0 & sl;
    p_gs : process(clk)
    begin
        if rising_edge(clk) then
            if w_wg = '1' then
                r_gs(to_integer(not n_bk & "000" & c_wa(3 downto 0))) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_gsq <= r_gs(to_integer(s_gsa));
        end if;
    end process;

    g_u : for j in 0 to 3 generate
        signal r_pa, r_pb : t_r16 := (others => (others => '0'));
        signal r_wv : t_r16 := C_WAVE;
        attribute no_rw_check of r_pa : signal is true;
        attribute no_rw_check of r_pb : signal is true;
        signal paq, pbq, wvq : std_logic_vector(15 downto 0) := (others => '0');
        signal ph0, ph1, ph2, ph3 : unsigned(15 downto 0) := (others => '0');
        signal of1, of2 : unsigned(14 downto 0) := (others => '0');
        signal p : unsigned(7 downto 0) := (others => '0');
        signal dx, dz, de : signed(7 downto 0) := (others => '0');
        signal mz, mh : unsigned(4 downto 0) := (others => '0');
        signal mx : unsigned(3 downto 0) := (others => '0');
        signal aa, ab : unsigned(3 downto 0);
    begin
        aa <= l_bk & f_ph & sl;
        ab <= l_bk & '0' & sl;
        p_mem : process(clk)
        begin
            if rising_edge(clk) then
                if q_awe(j) = '1' then
                    r_pa(to_integer("0000" & q_awa)) <= q_awd;
                end if;
                paq <= r_pa(to_integer("0000" & aa));
                if q_bwe(j) = '1' then
                    r_pb(to_integer("0000" & q_bwa)) <= q_bwd;
                end if;
                pbq <= r_pb(to_integer("0000" & ab));
                wvq <= r_wv(to_integer(p));
            end if;
        end process;

        p_ph : process(clk)
            variable v_o : unsigned(9 downto 0);
            variable v_p : unsigned(9 downto 0);
            variable v_r : signed(12 downto 0);
        begin
            if rising_edge(clk) then
                -- four waves' phases go round, a step further every column
                ph0 <= ph3 + unsigned(paq);
                ph1 <= ph0; ph2 <= ph1; ph3 <= ph2;
                if f_ph = '1' then
                    ph3 <= (others => '0');
                end if;
                if j < 2 then v_o := of2(14 downto 5);
                elsif j = 2 then v_o := of2(11 downto 2);
                else v_o := of2(10 downto 1); end if;
                v_p := ph0(15 downto 6) - v_o;
                p   <= v_p(9 downto 2);

                dx <= f_xor(signed(wvq(7 downto 0)), pbq(10));
                dz <= f_xor(signed(wvq(7 downto 0)), pbq(5));
                de <= signed(wvq(15 downto 8));
                mz <= unsigned(pbq(4 downto 0));
                mx <= unsigned(pbq(9 downto 6));
                mh <= unsigned(pbq(15 downto 11));
                u_pz(j) <= f_rows(to_signed(0, 9), dz, mz)(12 downto 0);
                if j < 2 then
                    v_r := resize(f_rows(to_signed(0, 9), dx, mx), 13);
                    u_pe(j) <= f_rows(to_signed(0, 9), de, mh)(12 downto 0);
                else
                    v_r := resize(f_rows(to_signed(0, 9), dx, mx(2 downto 0)), 13);
                end if;
                u_px(j) <= v_r;
            end if;
        end process;

        -- how far the height moves the phase: exactly along the ray for the long waves, towards the horizon for the short ones
        g_f : if j < 2 generate
            signal gr0, gr1, gr2, gr3, gin : unsigned(13 downto 0) := (others => '0');
            signal gh : unsigned(3 downto 0) := (others => '0');
        begin
            p_gin : process(all)
            begin
                if j = 0 then
                    gin <= (13 downto 7 => s_gsq(7)) & unsigned(s_gsq(6 downto 0));
                    if f_l0d = '1' then gin(13 downto 8) <= unsigned(s_gsq(13 downto 8)); gin(7) <= s_gsq(7); end if;
                else
                    gin <= (13 downto 7 => s_gsq(15)) & unsigned(s_gsq(14 downto 8));
                    if f_l1d = '1' then gin(13 downto 8) <= unsigned(s_gsq(5 downto 0)); gin(7) <= s_gsq(15); end if;
                end if;
            end process;
            p_g : process(clk)
                variable v_e, v_d : unsigned(14 downto 0);
                variable v_q : unsigned(14 downto 0);
            begin
                if rising_edge(clk) then
                    gr0 <= gr3 + gin;
                    gr1 <= gr0; gr2 <= gr1; gr3 <= gr2;
                    if (j = 0 and f_ld0 = '1') or (j = 1 and f_ld1 = '1') then
                        gr3 <= (others => '0');
                    end if;
                    if j = 0 then
                        v_e := unsigned(resize(s_e(15 downto 5), 15));
                        v_d := unsigned(resize(s_ed(15 downto 5), 15));
                    else
                        v_e := unsigned(resize(s_e(15 downto 3), 15));
                        v_d := unsigned(resize(s_ed(15 downto 3), 15));
                    end if;
                    of1 <= f_low(to_unsigned(0, 15), v_e, gr0(9 downto 5), 0);
                    gh  <= gr0(13 downto 10);
                    v_q := f_low(of1, v_d, gh(2 downto 0), 5);
                    if gh(3) = '1' then
                        v_q(14 downto 8) := v_q(14 downto 8) - v_d(6 downto 0);
                    end if;
                    of2 <= v_q;
                end if;
            end process;
        end generate;
        g_s : if j >= 2 generate
            signal ah : unsigned(2 downto 0) := (others => '0');
        begin
            p_g : process(clk)
                variable v_e, v_d, v_q : unsigned(11 downto 0);
            begin
                if rising_edge(clk) then
                    if j = 2 then
                        v_e := unsigned(s_e(13 downto 2));
                        v_d := unsigned(s_ed(13 downto 2));
                    else
                        v_e := unsigned(s_e(12 downto 1));
                        v_d := unsigned(s_ed(12 downto 1));
                    end if;
                    of1 <= "000" & f_low(to_unsigned(0, 12), v_e, unsigned(std_logic_vector'(pbq(12 downto 11) & pbq(9))), 0);
                    ah  <= unsigned(pbq(15 downto 13));
                    v_q := f_low(of1(11 downto 0), v_d, ah(1 downto 0), 3);
                    if ah(2) = '1' then
                        v_q(11 downto 5) := v_q(11 downto 5) - v_d(6 downto 0);
                    end if;
                    of2 <= "000" & v_q;
                end if;
            end process;
        end generate;
    end generate;

    ---------------------------------------------------------------------------
    -- Sums over the 16 waves: height, slope across, slope along the ray
    ---------------------------------------------------------------------------
    p_sum : process(clk)
        variable v_h : signed(18 downto 0);
        variable v_z : signed(17 downto 0);
        variable v_x : signed(16 downto 0);
        variable v_s, v_g : std_logic;
    begin
        if rising_edge(clk) then
            s_hs  <= (resize(u_pe(0), 14) & "000") + resize(u_pe(1), 17);
            s_z01 <= resize(u_pz(0), 14) + resize(u_pz(1), 14);
            s_z23 <= resize(u_pz(2), 14) + resize(u_pz(3), 14);
            s_x01 <= resize(u_px(0), 14) + resize(u_px(1), 14);
            s_x23 <= resize(u_px(2), 14) + resize(u_px(3), 14);
            s_zs  <= resize(s_z01 & '0', 16) + resize(s_z23, 16);
            s_xs  <= resize(s_x01, 15) + resize(s_x23, 15);

            v_h  := s_ah + resize(s_hs, 19);
            s_ah <= v_h;
            if sl = 1 then
                s_ah <= (others => '0');
                s_hn <= v_h(16 downto 5);
                if v_h(18 downto 16) /= "000" and v_h(18 downto 16) /= "111" then
                    s_hn <= (11 => v_h(18), others => not v_h(18));
                end if;
            end if;

            v_z  := s_az + resize(s_zs, 18);
            s_az <= v_z;
            v_x  := s_ax + resize(s_xs, 17);
            s_ax <= v_x;
            if sl = 2 then
                s_az <= (others => '0');
                s_ax <= (others => '0');
                if n_fine = '1' then
                    v_z := shift_right(v_z, 2);
                    v_x := shift_right(v_x, 2);
                end if;
                s_z3 <= v_z(14 downto 2);
                if v_z(17 downto 14) /= "0000" and v_z(17 downto 14) /= "1111" then
                    s_z3 <= (12 => v_z(17), others => not v_z(17));
                end if;
                s_x2s <= f_xor(v_x(12 downto 1), s_ux(9));
                v_g := not v_x(16) xor s_ux(9);
                if v_x(16 downto 12) /= "00000" and v_x(16 downto 12) /= "11111" then
                    s_x2s <= (11 => not v_g, others => v_g);
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Where the mirrored ray points, and how far from the sun. One multiplier: s0 place x slope across, s5 way x slope across, s10 dy ^ 2, s11 dx ^ 2
    ---------------------------------------------------------------------------
    p_geo : process(clk)
        variable v_u : signed(9 downto 0);
        variable v_c : signed(13 downto 0);
        variable v_t : signed(13 downto 0);
        variable v_a : signed(12 downto 0);
        variable v_d : unsigned(15 downto 0);
        variable v_h : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            if x_on = '0' then
                s_ux <= k_x0;
                s_up <= k_x1;
            elsif sl = 1 then
                s_ux <= s_ux + signed("0000000" & k_cx);
                s_up <= s_up + k_cx;
            end if;

            v_u := f_xor(s_ux, s_ux(9));
            m_a <= s_x2d or signed("00" & s_dq);
            m_b <= s_dq;
            if sl = 3 then
                m_a <= s_x2s;
                m_b <= "000" & unsigned(v_u(8 downto 2));
            elsif sl = 0 then
                m_b <= '0' & s_cc(10 downto 2);
            end if;
            m_1  <= f_rows(to_signed(0, 13), m_a, m_b(4 downto 0))(17 downto 5);
            m_ad <= m_a;
            m_bd <= m_b(9 downto 5);
            m_p  <= f_rows(m_1, m_ad, m_bd);

            if sl = 2 then                                                    -- s3
                s_sgd <= s_ux(9);
                s_x2d <= f_xor(s_x2s, s_sgd);
                s_p   <= resize(s_z3, 14) + resize(m_p(17 downto 1), 14);
            elsif sl = 0 then
                s_x2d <= (others => '0');
            end if;
            if sl = 3 then                                                    -- s4
                s_elr <= resize(s_p, 15) + signed("0000" & l_v2);
                v_c   := resize(s_p(13 downto 1), 14) + signed("000" & l_v2);
                s_cc  <= unsigned(v_c(10 downto 0));
                if v_c(13) = '1' then
                    s_cc <= (others => '0');
                elsif v_c(12 downto 11) /= "00" then
                    s_cc <= (others => '1');
                end if;
            end if;
            if sl = 0 then                                                    -- s5: how high the ray goes
                s_elv <= unsigned(f_xor(s_elr, s_elr(14))(13 downto 0));
            end if;
            if sl = 1 then                                                    -- s6
                s_dyr <= signed('0' & s_elv(13 downto 1)) - resize(n_sy, 14);
            end if;
            if sl = 3 then                                                    -- s8: how far across, from the left
                s_el2 <= s_elv;
                s_rx  <= signed("000" & s_up & "00") - resize(m_p(17 downto 3), 15);
            end if;
            if sl = 0 then                                                    -- s9
                s_dxr <= s_rx(14 downto 1) - resize(n_sx, 14);
            end if;
            v_t := s_dxr;
            if sl(0) = '0' then
                v_t := s_dyr;
            end if;
            v_t  := f_xor(v_t, v_t(13));
            s_dq <= unsigned(v_t(9 downto 0));                                -- s9 dy, s10 dx
            if sl = 3 then
                s_dq <= (others => '0');
            end if;
            if sl = 0 then
                s_far <= '0';
                s_fa2 <= s_far;
            end if;
            if sl(1) = '0' and v_t(12 downto 10) /= "000" then
                s_far <= '1';
            end if;
            if sl = 3 then
                s_d2 <= (others => '0');
            elsif sl(1) = '0' then                                            -- s13, s14
                s_d2 <= s_d2 + unsigned(m_p(14 downto 0));
            end if;

            -- clouds: how thick; at the horizon they fade
            if sl = 1 then
                s_a1  <= resize(s_hn, 13) + resize(n_co, 13);                 -- s2
                s_alp <= unsigned(s_a1(8 downto 2));                          -- s6
                if s_a1(12) = '1' then
                    s_alp <= (others => '0');
                elsif s_a1(11 downto 9) /= "000" or unsigned(s_a1(8 downto 2)) > l_v2s then
                    s_alp <= l_v2s;
                end if;
            end if;
            if sl = 3 then                                                    -- s8
                s_c8 <= s_cc(10 downto 3);
                if l_sky = '1' then
                    s_c8 <= '1' & s_alp;
                end if;
            end if;

            if sl = 0 then                                                    -- s13: 256 - mirror
                s_m <= unsigned(s_tbq);
                if n_merc = '1' and l_sky = '0' then
                    s_m <= '0' & unsigned(s_tbq(7 downto 1));
                end if;
            end if;
            if sl = 3 then                                                    -- s16
                s_md <= s_m;
            end if;
            s_tm <= to_unsigned(427, 9) - resize(s_m, 9);                     -- s14
            if l_sky = '1' and n_vid = '0' then
                s_tm <= to_unsigned(427, 9);
            end if;
            s_mh <= resize(s_m(7 downto 1), 8) + n_ho;

            v_d := s_d2;
            if n_big = '1' then
                v_d := "00" & s_d2(15 downto 2);
            end if;
            if sl = 2 then                                                    -- s15
                s_t7r <= signed("00" & s_tm) - signed('0' & v_d(9 downto 0));
                s_ovb <= s_fa2;
                if v_d(15 downto 10) /= 0 then
                    s_ovb <= '1';
                end if;
                v_h   := ('0' & v_d(15 downto 6)) + s_mh;
                s_hi  <= (v_h(10) or s_fa2) & v_h(9 downto 0);
            end if;
            if sl = 0 then                                                    -- s17: the disc
                s_t7 <= unsigned(s_t7r(6 downto 0));
                if s_ovb = '1' or s_t7r(10) = '1' then
                    s_t7 <= (others => '0');
                elsif s_t7r(9 downto 7) /= "000" then
                    s_t7 <= (others => '1');
                end if;
            end if;
            if sl = 1 then                                                    -- s18: the glow
                s_th <= unsigned(s_tbq(6 downto 0));
            end if;
            if sl = 2 then                                                    -- s19
                s_df <= signed('0' & s_t7) - signed('0' & s_th);
            end if;
            if sl = 0 then                                                    -- s21: the larger one
                s_w <= s_th;
                if s_rr /= 0 then
                    s_w <= s_t7;
                end if;
            end if;
        end if;
    end process;

    p_rr : process(all)                                                       -- how far from glow to sun: 0 .. 7
    begin
        if s_df(7) = '1' or s_df = 0 then
            s_rr <= "000";
        elsif unsigned(s_df(6 downto 2)) >= 6 then
            s_rr <= "111";
        else
            s_rr <= unsigned(s_df(4 downto 2)) + 1;
        end if;
    end process;

    p_tba : process(all)
    begin
        if sl(1) = '1' then                                                   -- s12: mirror, or cloud
            s_tba <= l_sky & s_c8;
        else                                                                  -- s17: glow
            s_tba <= "10" & s_hi(6 downto 0);
            if s_hi(10 downto 7) /= "0000" then
                s_tba <= "101111111";
            end if;
        end if;
    end process;

    p_tb : process(clk)
    begin
        if rising_edge(clk) then
            s_tbq <= r_tbl(to_integer(s_tba));
            if c_pd(2) = '1' and c_wt = '1' then
                r_sc(to_integer("000" & c_wa(4 downto 0))) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_scq <= r_sc(to_integer(s_sca));
            if c_pd(0) = '1' and c_wt = '1' then
                r_sk(to_integer(c_wa)) <= std_logic_vector(c_a(14 downto 7));
            end if;
            s_skq <= r_sk(to_integer(s_ska));
            if c_pd(1) = '1' and c_wt = '1' then
                r_wc(to_integer(c_wa)) <= std_logic_vector(c_a(14 downto 7));
            end if;
            s_wcq <= r_wc(to_integer(s_wca));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- What stands in the sky, in cells: written while the sky is drawn, read where the mirrored ray points, four places round it
    ---------------------------------------------------------------------------
    s_stw <= l_sky and (f_st or f_c0) when sl = 3 else '0';                             -- s24
    p_st : process(clk)
    begin
        if rising_edge(clk) then
            if s_stw = '1' then
                r_st(to_integer(s_sa)) <= std_logic_vector(s_sy) & std_logic_vector(s_su) & std_logic_vector(s_sv);
            end if;
            s_stq <= r_st(to_integer(s_sa));
        end if;
    end process;

    p_tap : process(clk)
        variable v_q, v_r : signed(8 downto 0);
        variable v_y : signed(7 downto 0);
        variable v_u, v_v : signed(6 downto 0);
        function f5(q : signed) return signed is
        begin
            if q < -16 then return to_signed(-16, 5);
            elsif q > 15 then return to_signed(15, 5);
            else return q(4 downto 0); end if;
        end function;
    begin
        if rising_edge(clk) then
            case sl is                                                        -- s9 .. s12
                when "00"   => s_tq <= s_rx(14 downto 1) + to_signed(-24, 14); s_tr <= signed('0' & s_el2(13 downto 1)) + to_signed(-12, 14);
                when "01"   => s_tq <= s_rx(14 downto 1) + to_signed(-8, 14);  s_tr <= signed('0' & s_el2(13 downto 1)) + to_signed(4, 14);
                when "10"   => s_tq <= s_rx(14 downto 1) + to_signed(8, 14);   s_tr <= signed('0' & s_el2(13 downto 1)) + to_signed(-4, 14);
                when others => s_tq <= s_rx(14 downto 1) + to_signed(24, 14);  s_tr <= signed('0' & s_el2(13 downto 1)) + to_signed(12, 14);
            end case;
            v_q := resize(s_tq(13 downto 6), 9);
            s_sa(4 downto 0) <= unsigned(v_q(4 downto 0));
            if s_sd = '0' then
                if v_q(8) = '1' then s_sa(4 downto 0) <= "00000";
                elsif v_q > 29 then s_sa(4 downto 0) <= "11101"; end if;
            else
                if v_q(8) = '1' or v_q(7 downto 2) = 0 then s_sa(4 downto 0) <= "00100";
                elsif v_q > 25 then s_sa(4 downto 0) <= "11001"; end if;
            end if;
            v_r := s_tr(13 downto 5);
            s_sa(8 downto 5) <= unsigned(v_r(3 downto 0));
            if v_r(8) = '1' then
                s_sa(8 downto 5) <= "0000";
            elsif unsigned(v_r(7 downto 0)) > n_rm then
                s_sa(8 downto 5) <= n_rm;
            end if;

            v_y := s_day + signed(s_stq(15 downto 10));                        -- s12 .. s15
            v_u := s_dau + signed(s_stq(9 downto 5));
            v_v := s_dav + signed(s_stq(4 downto 0));
            s_day <= v_y; s_dau <= v_u; s_dav <= v_v;
            if sl = 2 then
                s_day <= (others => '0'); s_dau <= (others => '0'); s_dav <= (others => '0');
                s_dly <= v_y; s_dlu <= v_u; s_dlv <= v_v;
            end if;
            if l_sky = '1' then
                s_dly <= (others => '0'); s_dlu <= (others => '0'); s_dlv <= (others => '0');
            end if;

            s_qv <= m1_p(15 downto 7) + signed'("0" & m1_p(6));
            if sl = 3 then                                                    -- s20
                s_sy <= s_qv(5 downto 0);
                if s_qv < -32 then s_sy <= to_signed(-32, 6);
                elsif s_qv > 31 then s_sy <= to_signed(31, 6); end if;
            end if;
            if sl = 1 then s_su <= f5(s_qv); end if;                          -- s22
            if sl = 2 then s_sv <= f5(s_qv); end if;                          -- s23
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Colours, in turns: (the sky's light once more, for the cells), Y, U, V
    ---------------------------------------------------------------------------
    s_ska <= sl(1) & (sl(0) or not sl(1)) & s_si;                             -- s13 .. s16
    -- s14 .. s17: V stands at 127, Y from 128 on by height, U at 192 (clouds: + 256)
    s_sca <= "000" & s_rr & sl when x_on = '1' else c_wa(7 downto 0);         -- (between the pictures the processor reads the palettes here)
    s_wca <= l_sky & "01111111" when sl = 0 else
             l_sky & "11000000" when sl = 3 else
             l_sky & "10" & unsigned(s_xr(8 downto 3));

    p_mix : process(clk)
        type t_bay is array (0 to 15) of natural range 0 to 15;
        constant C_BAY : t_bay := (0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5);
        variable v_s : unsigned(14 downto 0);
        variable v_x : signed(9 downto 0);
        variable v_d : signed(7 downto 0);
        variable v_i : std_logic;
    begin
        if rising_edge(clk) then
            if sl = 3 then                                                    -- s12
                v_s  := ('0' & s_el2) + to_unsigned(C_BAY(to_integer(l_n & s_x(3 downto 2))), 15);
                s_si <= v_s(10 downto 4);
                if v_s(14 downto 11) /= "0000" then
                    s_si <= (others => '1');
                end if;
            end if;
            s_skr <= signed((s_skq(7) and (sl(1) xnor sl(0))) & s_skq);       -- s14 .. s17 (U, V below 0)
            case sl is                                                        -- s15 .. s18
                when "00"   => v_d := resize(s_dlu, 8);
                when "01"   => v_d := resize(s_dlv, 8);
                when others => v_d := s_dly;
            end case;
            s_b0 <= resize(s_skr, 10) + resize(v_d & '0', 10);

            -- the other colour: water, cloud, camera
            if l_vs = '1' then                                                -- s14 .. s17
                s_xr <= signed((s_rbq(7) and (sl(1) xnor sl(0))) & s_rbq(7 downto 0));
            elsif sl = 0 then                                                 -- s13
                v_x := resize(signed(s_hbq(11 downto 3)), 10) + to_integer(to_unsigned(C_BAY(to_integer(l_n & s_x(3 downto 2))), 4)(3 downto 1));
                s_xr <= v_x(8 downto 0);
                if v_x(9 downto 8) = "01" then
                    s_xr <= to_signed(255, 9);
                end if;
            end if;
            s_o <= signed((s_wcq(7) and not sl(1)) & s_wcq);                  -- s15 .. s18
            if l_vs = '1' then
                s_o <= s_xr;
            end if;

            m1_a  <= resize(s_o, 11) - resize(s_b0, 11);                      -- s16 .. s19
            s_b1  <= s_b0;
            m1_1  <= f_rows(to_signed(0, 12), m1_a, s_md(3 downto 0))(15 downto 4);
            m1_ad <= m1_a;
            m1_h  <= s_md(7 downto 4);
            s_b2  <= s_b1;
            m1_p  <= f_rows(m1_1, m1_ad, m1_h);
            s_b3  <= s_b2;
            v_i   := m1_p(1);
            s_c1  <= (s_b3 & "00") + resize(m1_p(15 downto 2), 12) + signed'("0" & v_i);         -- s20 .. s22: Y, U, V

            m2_a  <= resize(signed(s_scq(11 downto 0)), 13) - resize(s_c1, 13);                 -- s21 .. s23
            s_c1a <= s_c1;
            m2_1  <= f_rows(to_signed(0, 14), m2_a, s_w(3 downto 0))(17 downto 4);
            m2_ad <= m2_a;
            m2_h  <= s_w(6 downto 4);
            s_c1b <= s_c1a;
            m2_p  <= f_rows(m2_1, m2_ad, m2_h);
            s_c1c <= s_c1b;
            v_i   := m2_p(2);
            s_c2  <= s_c1c + resize(m2_p(16 downto 3), 12) + signed'("0" & v_i);                 -- s24 .. s26
            s_c2a <= s_c2; s_c2b <= s_c2a; s_c2c <= s_c2b; s_c2d <= s_c2c;
            if f_c0 = '1' then                                                -- (left of the first column: black)
                s_c2d <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Between the columns: straight lines, and the camera's light a pixel at a time
    ---------------------------------------------------------------------------
    p_col : process(clk)
        variable v_d : signed(12 downto 0);
        variable v_y : unsigned(13 downto 0);
        function f10(b : signed) return signed is
            variable a : signed(11 downto 0);
            variable r : signed(9 downto 0);
        begin
            a := b;
            if a(11 downto 9) /= "000" and a(11 downto 9) /= "111" then
                r := (9 => a(11), others => not a(11));
                return r;
            end if;
            return a(9 downto 0);
        end function;
    begin
        if rising_edge(clk) then
            v_d := resize(s_c2, 13) - resize(s_c2d, 13);
            s_yy <= s_yy + s_dy;
            s_uu <= s_uu + s_du;
            s_vv <= s_vv + s_dv;
            if sl = 0 then                                                    -- s25
                s_dy <= v_d;
                if f_c0 = '1' then s_yy <= (others => '0'); end if;
            end if;
            if sl = 1 then
                s_du <= v_d;
                if f_c0 = '1' then s_uu <= (others => '0'); end if;
            end if;
            if sl = 2 then
                s_dv <= v_d;
                if f_c0 = '1' then s_vv <= (others => '0'); end if;
            end if;

            s_cyr <= unsigned(s_raq(7 downto 0));                             -- X = the pixel's place + 47
            s_cp  <= unsigned(f_rows(to_signed(0, 10), signed('0' & s_cyr), n_k)(13 downto 3));
            if l_vs = '0' then
                s_cp <= (others => '0');
            end if;
            s_ysm <= resize(s_yy(13 downto 2), 13) + signed("00" & s_cp);
            s_ys0 <= unsigned(s_ysm(9 downto 0));
            if s_ysm(12) = '1' then
                s_ys0 <= (others => '0');
            elsif s_ysm(11 downto 10) /= "00" then
                s_ys0 <= (others => '1');
            end if;
            s_y3  <= ("00" & s_ys0) + ('0' & s_ys0 & '0');                    -- x 11 / 16
            s_ys1 <= s_ys0;
            v_y   := ("00" & s_y3) + ('0' & s_ys1 & "000");
            s_y11 <= v_y(13 downto 4);

            s_u0 <= f10(s_uu(13 downto 2)); s_u1 <= s_u0; s_u2 <= s_u1;
            s_v0 <= f10(s_vv(13 downto 2)); s_v1 <= s_v0;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The processor. Four clocks an instruction: address of the instruction, instruction, address of the number, number; it is used in the
    -- first clock of the next one, which waits while a multiplication (32 or 30) or a shift (2 a place) runs. Starts over at every field start.
    -- It stands still in its first clock while a word for a colour table waits for the end of a line.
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
    c_ra    <= c_ad when c_ph(1) = '1' else c_pc;
    c_hold  <= '1' when c_pd /= "000" else '0';
    c_wt    <= not x_on;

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
                when 10     => c_in <= s_sw & "000" & x"00";                     -- S11 S10 S9 S8 S7
                when 11     => c_in <= s_scq;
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

    -- what it hands out (.out name i j: c_ow and c_ir(i) and c_ir(j), i in 8 .. 5, j in 4 .. 0)
    w_wp <= c_ow and c_ir(8) and c_ir(2);
    w_wg <= c_ow and c_ir(8) and c_ir(1);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if c_wt = '1' then
                c_pd <= "000";
            end if;
            if c_ow = '1' then
                if c_ir(8) = '1' and c_ir(4) = '1' then c_xr  <= std_logic_vector(c_a(4 downto 0)); end if;
                if c_ir(8) = '1' and c_ir(0) = '1' then c_pd(0) <= '1'; end if;
                if c_ir(7) = '1' and c_ir(4) = '1' then c_pd(1) <= '1'; end if;
                if c_ir(7) = '1' and c_ir(3) = '1' then c_pd(2) <= '1'; end if;
                if c_ir(7) = '1' and c_ir(2) = '1' then n_sx <= c_a(11 downto 0); end if;
                if c_ir(7) = '1' and c_ir(1) = '1' then n_sy <= c_a(10 downto 0); end if;
                if c_ir(7) = '1' and c_ir(0) = '1' then n_ho <= unsigned(c_a(6 downto 0)); end if;
                if c_ir(6) = '1' and c_ir(4) = '1' then n_co <= c_a(10 downto 0); end if;
                if c_ir(6) = '1' and c_ir(3) = '1' then n_rm <= unsigned(c_a(3 downto 0)); end if;
                if c_ir(6) = '1' and c_ir(2) = '1' then n_k  <= unsigned(c_a(5 downto 0)); end if;
                if c_ir(6) = '1' and c_ir(1) = '1' then
                    n_fine <= c_a(0); n_big <= c_a(1); n_merc <= c_a(2); n_vid <= not c_a(3);
                end if;
            end if;
            if c_ow = '1' and c_ir(8) = '1' and c_ir(3) = '1' then
                c_wa <= unsigned(c_a(8 downto 0));
            elsif w_wp = '1' or w_wg = '1' or (c_wt = '1' and c_hold = '1') then
                c_wa <= c_wa + 1;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: black / neutral outside the line; white is 767
    ---------------------------------------------------------------------------
    p_out : process(clk)
    begin
        if rising_edge(clk) then
            p_av <= p_av(3 downto 1) & s_raq(10);
            p_vs <= p_vs(5 downto 1) & s_raq(9);
            p_hs <= p_hs(5 downto 1) & s_raq(8);
            if p_av(4) = '1' then
                s_out.y <= std_logic_vector(s_y11 + 64);
                s_out.v <= (not s_u2(9)) & std_logic_vector(s_u2(8 downto 0));       -- (Cb; the hardware carries it on v)
                s_out.u <= (not s_v1(9)) & std_logic_vector(s_v1(8 downto 0));
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= p_av(4);
            s_out.field_n <= s2_fn;
            s_out.vsync_n <= p_vs(6);
            s_out.hsync_n <= p_hs(6);
        end if;
    end process;

    data_out <= s_out;

end architecture;
