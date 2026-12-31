-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- This file is part of Videomancer Community Programs.
-- See LICENSE file in the repository root for full license text.
--
-- Cartridge v1.1.0: catalogue combo #15 (seed 20260914) -- cartoon / cel
-- (ink outlines + flat luma bands) + retro palette quantization.
--
--   K1 Edge      how strong an edge must be to get ink (lower = more ink)
--   K2 Levels    luma bands: Off / 10 / 8 / 6 / 5 / 4 / 3 / 2
--   K3 Pixels    Fine, or square pixels 4 / 8 / 12 px large at 1080p (480,
--                240, 160 across); picture, ink and dither all sit on them
--   K4 Palette   Gameboy / Virtual Boy / CGA / ZX Spectrum / Apple II / C64 /
--                EGA / Pico-8
--   K5 Dither    4x4 Bayer dither on the brightness (one K2 band wide; Off:
--                a fifth of the range) and before the quantizer (2-px cells
--                in HD, 1 px x 1 field line in SD, one cell on big pixels)
--   K6 Range     luma gain into the bands and palette, 0..400% (100% = unity)
--
--   S7  Ink      black / tinted (darkest palette luma carrying the fill's hue)
--   S8  Lines    raw (every edge of the picture) / clean (drawn where a
--                smoothed tone crosses a K2 band edge)
--   S9  Edges    ink / the original colour
--   S10 Luma     luma from the palette / from the cel bands (palette hue only)
--   S11 Invert   luma inverted before the bands and palette
--   P12 Inking   the pen: lines 2 .. 16 px wide at 1080p in eight steps; a
--                bolder pen asks for a stronger edge
--
-- The picture is shown one line late, so each output row has the row below it
-- available.  A 2048 x 32 line RAM holds {row y-1 Y8 Cr6 Cb6, row y-2 Y8, ink
-- counter 4} (Clean: row y-2's smoothed tone 8.4 in the low 12 bits),
-- read-modify-written per column (write lags read by 5 columns, so it never
-- collides).  Raw ink = horizontal gradient across +-W taps OR the vertical
-- gradient |Y(y) - Y(y-2)| (the two rows straddling the edge), extended
-- downward by the per-column counter so horizontal lines carry the same
-- weight as vertical ones.  On big pixels the same RAM holds the cells and
-- the sums of the ones being filled (p_line), Clean draws where a band edge
-- lies between a cell and its left / upper neighbour (p_tone).  Quantizer:
-- 1024 x 4 EBR LUT (Y4 Cr3 Cb3 cells centred on black / neutral) rebuilt
-- forever by a serial nearest-colour builder; tables from tools/gen_tables.py.
--
-- HARDWARE CONTRACTS: own generated avid (parity-locked start, field-latched
-- width; aurora rule: the palette draws its own colour); one latency (C_LAT
-- + 4 clocks) in all modes; black on the first output row and outside the
-- source; output conditioning ([1 2 1] on Y/U/V + luma scaled to white ~775:
-- the damier v0.4.4 HD HDMI bar fix) because ink and dither are full-swing
-- pixel edges in motion; controls latched in vertical blanking (avid absent
-- for 2048 clocks), never on vsync edges.
--
-- Resolutions: pen, big pixels and the Clean tone's smoothing come from
-- per-class tables (timing ID), so 720p and SD show the 1080p picture; SD
-- counts field lines.  Bayer rows step per line (field_n is tied high).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture cartridge of program_top is
    -- HSYNC / VSYNC wait for the program's own picture window (it opens four clocks after the source's)
    signal s_hs_late, s_vs_late : std_logic_vector(3 downto 0) := (others => '1');
    constant C_LAT : integer := 36;   -- clocks to the last picture stage; processing_delay_clks = this + 4 (s_hs_late)

    function f_clamp10(v : signed) return unsigned is
    begin
        if v < 0 then
            return to_unsigned(0, 10);
        elsif v > 1023 then
            return to_unsigned(1023, 10);
        else
            return unsigned(v(9 downto 0));
        end if;
    end function;
    function f_absd8(a, b : unsigned(7 downto 0)) return unsigned is
    begin
        if a >= b then return a - b; else return b - a; end if;
    end function;
    -- 10-bit chroma -> 6 bits, rounded (512 stays exactly 32)
    function f_c6(c : unsigned(9 downto 0)) return unsigned is
        variable v : unsigned(9 downto 0);
    begin
        if c(9 downto 3) = "1111111" then
            return to_unsigned(63, 6);
        end if;
        v := c + 8;
        return v(9 downto 4);
    end function;
    -- 10-bit luma, clamped to black..white (64..940)
    function f_legal(y : unsigned(9 downto 0)) return unsigned is
    begin
        if y < 64 then
            return to_unsigned(64, 10);
        elsif y > 940 then
            return to_unsigned(940, 10);
        else
            return y;
        end if;
    end function;

    -- BEGIN GENERATED TABLES (tools/gen_tables.py)
    -- palettes: Gameboy, Virtual Boy, CGA, ZX Spectrum, Apple II, C64, EGA, Pico-8
    type t_match is array (0 to 127) of std_logic_vector(23 downto 0);
    constant C_MATCH : t_match := (
        x"108080", x"598080", x"A28080", x"EB8080", x"108080", x"598080", x"A28080", x"EB8080", x"108080", x"598080", x"A28080", x"EB8080", x"108080", x"598080", x"A28080", x"EB8080",
        x"108080", x"598080", x"A28080", x"EB8080", x"108080", x"598080", x"A28080", x"EB8080", x"108080", x"598080", x"A28080", x"EB8080", x"108080", x"598080", x"A28080", x"EB8080",
        x"108080", x"BF3599", x"95BFB1", x"EB8080", x"108080", x"BF3599", x"95BFB1", x"EB8080", x"108080", x"BF3599", x"95BFB1", x"EB8080", x"108080", x"BF3599", x"95BFB1", x"EB8080",
        x"108080", x"2571DE", x"47DE60", x"5CCFBF", x"7C3141", x"9122A0", x"B48F22", x"C98080", x"108080", x"296EF0", x"51F05A", x"6ADECA", x"912236", x"AA10A6", x"D29210", x"EB8080",
        x"108080", x"63D280", x"6280AE", x"8DC5B6", x"6C3D7B", x"968080", x"962BB0", x"C18198", x"628052", x"8DC556", x"968080", x"B7A687", x"972A50", x"C3805F", x"C24580", x"EB8080",
        x"108080", x"EB8080", x"50A277", x"A9598B", x"619E9C", x"846163", x"4179B0", x"D18748", x"619E66", x"429163", x"84A675", x"508080", x"7A8080", x"CC6163", x"7B78B7", x"A98080",
        x"108080", x"2174CB", x"66414F", x"763599", x"3CCB67", x"4CBFB1", x"67AB4E", x"A28080", x"598080", x"6A74CB", x"AF414F", x"BF3599", x"85CB67", x"95BFB1", x"DA8C35", x"EB8080",
        x"108080", x"357794", x"4BA487", x"5C497C", x"6BA967", x"5C847B", x"B87F82", x"E2877A", x"59EB7C", x"A4B42B", x"CC9627", x"882855", x"8B40B8", x"7C838F", x"9EB881", x"C9996A"
    );
    type t_pal16 is array (0 to 127) of std_logic_vector(15 downto 0);
    constant C_PAL_YC : t_pal16 := (
        x"3271", x"526E", x"8C7D", x"987E", x"3271", x"526E", x"8C7D", x"987E", x"3271", x"526E", x"8C7D", x"987E", x"3271", x"526E", x"8C7D", x"987E",
        x"1080", x"26A5", x"3CCB", x"51F0", x"1080", x"26A5", x"3CCB", x"51F0", x"1080", x"26A5", x"3CCB", x"51F0", x"1080", x"26A5", x"3CCB", x"51F0",
        x"1080", x"BF35", x"95BF", x"EB80", x"1080", x"BF35", x"95BF", x"EB80", x"1080", x"BF35", x"95BF", x"EB80", x"1080", x"BF35", x"95BF", x"EB80",
        x"1080", x"2571", x"47DE", x"5CCF", x"7C31", x"9122", x"B48F", x"C980", x"1080", x"296E", x"51F0", x"6ADE", x"9122", x"AA10", x"D292", x"EB80",
        x"1080", x"63D2", x"6280", x"8DC5", x"6C3D", x"9680", x"962B", x"C181", x"6280", x"8DC5", x"9680", x"B7A6", x"972A", x"C380", x"C245", x"EB80",
        x"1080", x"EB80", x"50A2", x"A959", x"619E", x"8461", x"4179", x"D187", x"619E", x"4291", x"84A6", x"5080", x"7A80", x"CC61", x"7B78", x"A980",
        x"1080", x"2174", x"6641", x"7635", x"3CCB", x"4CBF", x"67AB", x"A280", x"5980", x"6A74", x"AF41", x"BF35", x"85CB", x"95BF", x"DA8C", x"EB80",
        x"1080", x"3577", x"4BA4", x"5C49", x"6BA9", x"5C84", x"B87F", x"E287", x"59EB", x"A4B4", x"CC96", x"8828", x"8B40", x"7C83", x"9EB8", x"C999"
    );
    constant C_PAL_B : t_pal16 := (
        x"0074", x"0071", x"0040", x"0039", x"0074", x"0071", x"0040", x"0039", x"0074", x"0071", x"0040", x"0039", x"0074", x"0071", x"0040", x"0039",
        x"0080", x"0073", x"0067", x"005A", x"0080", x"0073", x"0067", x"005A", x"0080", x"0073", x"0067", x"005A", x"0080", x"0073", x"0067", x"005A",
        x"0080", x"0099", x"00B1", x"0080", x"0080", x"0099", x"00B1", x"0080", x"0080", x"0099", x"00B1", x"0080", x"0080", x"0099", x"00B1", x"0080",
        x"0080", x"00DE", x"0060", x"00BF", x"0041", x"00A0", x"0022", x"0080", x"0080", x"00F0", x"005A", x"00CA", x"0036", x"00A6", x"0010", x"0080",
        x"0080", x"0080", x"00AE", x"00B6", x"007B", x"0080", x"00B0", x"0098", x"0052", x"0056", x"0080", x"0087", x"0050", x"005F", x"0080", x"0080",
        x"0080", x"0080", x"0077", x"008B", x"009C", x"0063", x"00B0", x"0048", x"0066", x"0063", x"0075", x"0080", x"0080", x"0063", x"00B7", x"0080",
        x"0080", x"00CB", x"004F", x"0099", x"0067", x"00B1", x"004E", x"0080", x"0080", x"00CB", x"004F", x"0099", x"0067", x"00B1", x"0035", x"0080",
        x"0080", x"0094", x"0087", x"007C", x"0067", x"007B", x"0082", x"007A", x"007C", x"002B", x"0027", x"0055", x"00B8", x"008F", x"0081", x"006A"
    );
    type t_dark is array (0 to 7) of unsigned(7 downto 0);
    constant C_DARK : t_dark := (x"32", x"10", x"10", x"10", x"10", x"10", x"10", x"10");
    type t_post is array (0 to 511) of std_logic_vector(7 downto 0);
    constant C_POST : t_post := (
        x"02", x"06", x"0A", x"0E", x"12", x"16", x"1A", x"1E", x"22", x"26", x"2A", x"2E", x"32", x"36", x"3A", x"3E",
        x"42", x"46", x"4A", x"4E", x"52", x"56", x"5A", x"5E", x"62", x"66", x"6A", x"6E", x"72", x"76", x"7A", x"7E",
        x"82", x"86", x"8A", x"8E", x"92", x"96", x"9A", x"9E", x"A2", x"A6", x"AA", x"AE", x"B2", x"B6", x"BA", x"BE",
        x"C2", x"C6", x"CA", x"CE", x"D2", x"D6", x"DA", x"DE", x"E2", x"E6", x"EA", x"EE", x"F2", x"F6", x"FA", x"FE",
        x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"28", x"28", x"28", x"28", x"28", x"28", x"41", x"41", x"41",
        x"41", x"41", x"41", x"59", x"59", x"59", x"59", x"59", x"59", x"71", x"71", x"71", x"71", x"71", x"71", x"8A",
        x"8A", x"8A", x"8A", x"8A", x"8A", x"A2", x"A2", x"A2", x"A2", x"A2", x"A2", x"A2", x"BA", x"BA", x"BA", x"BA",
        x"BA", x"BA", x"D3", x"D3", x"D3", x"D3", x"D3", x"D3", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB",
        x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"2F", x"2F", x"2F", x"2F", x"2F", x"2F", x"2F", x"2F",
        x"4F", x"4F", x"4F", x"4F", x"4F", x"4F", x"4F", x"4F", x"6E", x"6E", x"6E", x"6E", x"6E", x"6E", x"6E", x"8D",
        x"8D", x"8D", x"8D", x"8D", x"8D", x"8D", x"8D", x"AC", x"AC", x"AC", x"AC", x"AC", x"AC", x"AC", x"AC", x"CC",
        x"CC", x"CC", x"CC", x"CC", x"CC", x"CC", x"CC", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB",
        x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"3C", x"3C", x"3C", x"3C", x"3C", x"3C", x"3C",
        x"3C", x"3C", x"3C", x"3C", x"68", x"68", x"68", x"68", x"68", x"68", x"68", x"68", x"68", x"68", x"68", x"93",
        x"93", x"93", x"93", x"93", x"93", x"93", x"93", x"93", x"93", x"93", x"BF", x"BF", x"BF", x"BF", x"BF", x"BF",
        x"BF", x"BF", x"BF", x"BF", x"BF", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB",
        x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"47", x"47", x"47", x"47", x"47",
        x"47", x"47", x"47", x"47", x"47", x"47", x"47", x"47", x"47", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E",
        x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"B4", x"B4", x"B4", x"B4", x"B4", x"B4", x"B4", x"B4", x"B4", x"B4",
        x"B4", x"B4", x"B4", x"B4", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB",
        x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"59", x"59", x"59",
        x"59", x"59", x"59", x"59", x"59", x"59", x"59", x"59", x"59", x"59", x"59", x"59", x"59", x"59", x"59", x"A2",
        x"A2", x"A2", x"A2", x"A2", x"A2", x"A2", x"A2", x"A2", x"A2", x"A2", x"A2", x"A2", x"A2", x"A2", x"A2", x"A2",
        x"A2", x"A2", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB",
        x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10",
        x"10", x"10", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E",
        x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"EB", x"EB", x"EB",
        x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB",
        x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10",
        x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"EB",
        x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB",
        x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"EB"
    );
    constant C_NEAR : t_post := (
        x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"14",
        x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F",
        x"1F", x"1F", x"1F", x"1F", x"1F", x"2A", x"2A", x"2A", x"2A", x"2A", x"2A", x"2A", x"2A", x"2A", x"2A", x"2A",
        x"35", x"35", x"35", x"35", x"35", x"35", x"35", x"35", x"35", x"35", x"35", x"35", x"35", x"35", x"35", x"35",
        x"07", x"07", x"07", x"07", x"07", x"07", x"07", x"07", x"07", x"07", x"0D", x"0D", x"0D", x"0D", x"0D", x"0D",
        x"13", x"13", x"13", x"13", x"13", x"13", x"19", x"19", x"19", x"19", x"19", x"19", x"1F", x"1F", x"1F", x"1F",
        x"1F", x"1F", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"2C", x"2C", x"2C", x"2C", x"2C", x"2C", x"32",
        x"32", x"32", x"32", x"32", x"32", x"38", x"38", x"38", x"38", x"38", x"38", x"38", x"38", x"38", x"38", x"38",
        x"08", x"08", x"08", x"08", x"08", x"08", x"08", x"08", x"08", x"08", x"08", x"08", x"10", x"10", x"10", x"10",
        x"10", x"10", x"10", x"10", x"18", x"18", x"18", x"18", x"18", x"18", x"18", x"18", x"1F", x"1F", x"1F", x"1F",
        x"1F", x"1F", x"1F", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"2F", x"2F", x"2F", x"2F", x"2F",
        x"2F", x"2F", x"2F", x"37", x"37", x"37", x"37", x"37", x"37", x"37", x"37", x"37", x"37", x"37", x"37", x"37",
        x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"14",
        x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F",
        x"1F", x"1F", x"1F", x"1F", x"1F", x"2A", x"2A", x"2A", x"2A", x"2A", x"2A", x"2A", x"2A", x"2A", x"2A", x"2A",
        x"35", x"35", x"35", x"35", x"35", x"35", x"35", x"35", x"35", x"35", x"35", x"35", x"35", x"35", x"35", x"35",
        x"0B", x"0B", x"0B", x"0B", x"0B", x"0B", x"0B", x"0B", x"0B", x"0B", x"0B", x"0B", x"0B", x"0B", x"0B", x"0B",
        x"0B", x"0B", x"19", x"19", x"19", x"19", x"19", x"19", x"19", x"19", x"19", x"19", x"19", x"19", x"19", x"19",
        x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"34", x"34", x"34",
        x"34", x"34", x"34", x"34", x"34", x"34", x"34", x"34", x"34", x"34", x"34", x"34", x"34", x"34", x"34", x"34",
        x"0D", x"0D", x"0D", x"0D", x"0D", x"0D", x"0D", x"0D", x"0D", x"0D", x"0D", x"0D", x"0D", x"0D", x"0D", x"0D",
        x"0D", x"0D", x"0D", x"0D", x"0D", x"0D", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F",
        x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"32", x"32", x"32", x"32", x"32", x"32", x"32",
        x"32", x"32", x"32", x"32", x"32", x"32", x"32", x"32", x"32", x"32", x"32", x"32", x"32", x"32", x"32", x"32",
        x"12", x"12", x"12", x"12", x"12", x"12", x"12", x"12", x"12", x"12", x"12", x"12", x"12", x"12", x"12", x"12",
        x"12", x"12", x"12", x"12", x"12", x"12", x"12", x"12", x"12", x"12", x"12", x"12", x"12", x"12", x"12", x"12",
        x"2D", x"2D", x"2D", x"2D", x"2D", x"2D", x"2D", x"2D", x"2D", x"2D", x"2D", x"2D", x"2D", x"2D", x"2D", x"2D",
        x"2D", x"2D", x"2D", x"2D", x"2D", x"2D", x"2D", x"2D", x"2D", x"2D", x"2D", x"2D", x"2D", x"2D", x"2D", x"2D",
        x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F",
        x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F",
        x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F",
        x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F", x"1F"
    );
    -- END GENERATED TABLES

    type t_bayer is array (0 to 15) of integer range 0 to 15;
    constant C_BAYER : t_bayer := (0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5);
    -- The pen (P12, eight sizes) follows the screen height.  Taps: half the ink
    -- line's width in px, less one; ext: rows the ink runs on below an edge
    -- (1080p lines 2, 4 .. 16 px and rows; 720p two thirds of that; SD half
    -- the pixels, and rows are field lines there: an edge marks one of them).
    type t_u3x8 is array (0 to 7) of unsigned(2 downto 0);
    type t_u4x8 is array (0 to 7) of unsigned(3 downto 0);
    type t_u5x8 is array (0 to 7) of unsigned(4 downto 0);
    constant C_TAP_HD : t_u3x8 := ("000", "001", "010", "011", "100", "101", "110", "111");
    constant C_TAP_7  : t_u3x8 := ("000", "000", "001", "010", "010", "011", "100", "100");
    constant C_TAP_SD : t_u3x8 := ("000", "000", "000", "001", "001", "010", "010", "011");
    constant C_EXT_HD : t_u4x8 := (x"0", x"2", x"4", x"6", x"8", x"A", x"C", x"E");
    constant C_EXT_7  : t_u4x8 := (x"0", x"0", x"2", x"4", x"5", x"6", x"7", x"8");
    constant C_EXT_SD : t_u4x8 := (x"0", x"0", x"0", x"1", x"1", x"2", x"2", x"3");
    -- the same on big pixels: cells the ink runs on, by size (4, 8, 12)
    constant C_EXT_B1 : t_u4x8 := (x"0", x"0", x"0", x"1", x"1", x"2", x"2", x"3");
    constant C_EXT_B2 : t_u4x8 := (x"0", x"0", x"0", x"0", x"1", x"1", x"1", x"2");
    constant C_EXT_B3 : t_u4x8 := (x"0", x"0", x"0", x"0", x"0", x"1", x"1", x"1");
    -- Clean lines: half the line width in quarter pixels (big pixels: cells)
    constant C_HW_HD  : t_u5x8 := ("00100", "00111", "01010", "01101", "10000", "10100", "11000", "11100");
    constant C_HW_7   : t_u5x8 := ("00011", "00101", "00111", "01001", "01011", "01101", "10000", "10011");
    constant C_HW_SD  : t_u5x8 := ("00010", "00100", "00101", "00111", "01000", "01010", "01100", "01110");
    constant C_HW_B1  : t_u5x8 := ("00010", "00010", "00011", "00100", "00101", "00110", "00111", "01000");
    constant C_HW_B2  : t_u5x8 := ("00010", "00010", "00010", "00011", "00011", "00100", "00100", "00101");

    -- K3 Pixels: a big pixel of n px (or lines) is averaged over 1, 2, 4 or 8
    -- samples spread over it.  f_use: sample p counts; f_lu: the last one that
    -- does; f_ks: log2 of their number
    function f_use(n, p : unsigned(3 downto 0)) return std_logic is
    begin
        case to_integer(n) is
            when 12 | 6 | 3 =>
                if p = 2 or p = 5 or p = 8 or p = 11 then return '0'; else return '1'; end if;
            when 5 =>
                if p = 4 then return '0'; else return '1'; end if;
            when others => return '1';
        end case;
    end function;
    function f_lu(n : unsigned(3 downto 0)) return unsigned is
    begin
        case to_integer(n) is
            when 12     => return to_unsigned(10, 4);
            when 8      => return to_unsigned(7, 4);
            when 6      => return to_unsigned(4, 4);
            when 5 | 4  => return to_unsigned(3, 4);
            when 3 | 2  => return to_unsigned(1, 4);
            when others => return to_unsigned(0, 4);
        end case;
    end function;
    function f_ks(n : unsigned(3 downto 0)) return unsigned is
    begin
        case to_integer(n) is
            when 12 | 8    => return to_unsigned(3, 2);
            when 6 | 5 | 4 => return to_unsigned(2, 2);
            when 3 | 2     => return to_unsigned(1, 2);
            when others    => return to_unsigned(0, 2);
        end case;
    end function;
    -- the Clean tone's one-poles: shifts by a quasi-static amount
    function f_shr16(v : unsigned(15 downto 0); k : unsigned(2 downto 0)) return unsigned is
    begin
        case to_integer(k) is
            when 2      => return shift_right(v, 2);
            when 4      => return shift_right(v, 4);
            when others => return shift_right(v, 3);
        end case;
    end function;
    function f_abs13(v : signed(12 downto 0)) return unsigned is
        variable n : signed(12 downto 0);
    begin
        if v(12) = '1' then n := -v; else n := v; end if;
        return unsigned(n(11 downto 0));
    end function;

    --------------------------------------------------------------------------
    -- Memories
    --------------------------------------------------------------------------
    type t_lram is array (0 to 2047) of std_logic_vector(31 downto 0);
    signal r_line   : t_lram := (others => (others => '0'));
    signal s_rd     : std_logic_vector(31 downto 0) := (others => '0');
    attribute no_rw_check : boolean;
    attribute no_rw_check of r_line : signal is true;

    type t_qlut  is array (0 to 1023) of std_logic_vector(3 downto 0);
    signal qlut     : t_qlut := (others => (others => '0'));
    signal s_lut_q  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_pyc_q, s_pb_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_pq18   : std_logic_vector(7 downto 0) := (others => '0');
    signal s_near_q : std_logic_vector(7 downto 0) := (others => '0');
    -- Clean: the tone of each 8-px cell (avg * 256), two copies with the same
    -- writes: A read ahead for the picture, B for the vertical filter.  A read
    -- never meets the cell being written (A is two or more cells ahead, B is
    -- on the next cell).
    type t_cs is array (0 to 255) of std_logic_vector(15 downto 0);
    signal csa, csb : t_cs := (others => (others => '0'));
    attribute no_rw_check of csa : signal is true;
    attribute no_rw_check of csb : signal is true;
    signal q_a, q_b : std_logic_vector(15 downto 0) := (others => '0');

    --------------------------------------------------------------------------
    -- Controls (live decode, then latched in vertical blanking)
    --------------------------------------------------------------------------
    signal s_k_edge, s_k_levels, s_k_width, s_k_pal, s_k_dither, s_k_range : unsigned(9 downto 0);
    signal s_p_ink  : unsigned(9 downto 0);
    signal s_live2, s_live4 : std_logic := '0';
    signal s_thb    : unsigned(6 downto 0) := to_unsigned(30, 7);
    signal s_tp     : unsigned(12 downto 0) := (others => '0');
    signal s_tp3    : unsigned(14 downto 0) := (others => '0');
    signal s_thr_c  : unsigned(6 downto 0) := to_unsigned(30, 7);
    signal s_thr_a  : unsigned(6 downto 0) := to_unsigned(30, 7);
    signal s_lev_c, s_zone_c : unsigned(2 downto 0) := (others => '0');
    signal s_pen_c  : unsigned(2 downto 0) := (others => '0');
    signal s_ilc    : std_logic := '0';                              -- timing ID: interlaced
    signal s_cw_c, s_ch_c : unsigned(3 downto 0) := to_unsigned(4, 4);
    -- latched
    signal s_thrp, s_thrn : signed(9 downto 0) := to_signed(30, 10);
    signal s_wsel   : unsigned(2 downto 0) := (others => '0');   -- tap code
    signal s_cls_sd, s_cls_7 : std_logic := '0';                     -- timing-ID class
    signal s_ext    : unsigned(3 downto 0) := (others => '0');
    signal s_lev    : unsigned(2 downto 0) := to_unsigned(5, 3);
    signal s_zone   : unsigned(2 downto 0) := to_unsigned(6, 3);
    signal s_range  : unsigned(7 downto 0) := to_unsigned(64, 8);
    signal s_dfrac  : unsigned(7 downto 0) := (others => '0');
    signal s_inkt, s_clean, s_keep, s_lumacel, s_inv : std_logic := '0';
    -- big pixels (K3): size in px and lines, last sample used, log2 samples
    signal s_big    : std_logic := '0';
    signal s_cw, s_ch : unsigned(3 downto 0) := to_unsigned(4, 4);
    signal s_cwm1, s_chm1, s_clu : unsigned(3 downto 0) := to_unsigned(3, 4);
    signal s_ks, s_vs : unsigned(1 downto 0) := "10";
    -- Clean: half the line's width, slope floor, filter strengths, read-ahead
    signal s_hw     : unsigned(4 downto 0) := "00100";
    signal s_gfl    : unsigned(9 downto 0) := to_unsigned(4, 10);
    signal s_hsh, s_vsh : unsigned(2 downto 0) := to_unsigned(3, 3);
    signal s_lead   : unsigned(5 downto 0) := to_unsigned(17, 6);
    signal s_hd     : std_logic := '0';

    --------------------------------------------------------------------------
    -- Line timing (live input)
    --------------------------------------------------------------------------
    signal s_prev_avid : std_logic := '0';
    signal s_gap    : unsigned(11 downto 0) := (others => '0');
    signal s_rx     : unsigned(10 downto 0) := (others => '0');
    signal s_lw     : unsigned(10 downto 0) := to_unsigned(480, 11);
    signal s_lidx   : unsigned(1 downto 0) := (others => '0');
    signal s_row0, s_vok : std_logic := '0';
    signal s_lcnt   : unsigned(2 downto 0) := (others => '0');
    signal s_bx     : unsigned(2 downto 0) := (others => '0');
    -- big pixels: line in the row of cells, rows of cells, the live flags
    signal s_cq     : unsigned(3 downto 0) := (others => '0');
    signal s_brow   : unsigned(1 downto 0) := (others => '0');
    signal s_crow   : unsigned(1 downto 0) := (others => '0');
    signal s_cfl, s_cll, s_cul : std_logic := '0';                   -- first / last line of the row, line counts
    signal s_cvs    : unsigned(1 downto 0) := (others => '0');
    signal s_vok2   : std_logic := '0';
    signal s_cp     : unsigned(3 downto 0) := (others => '0');       -- px in the cell
    signal s_cx     : unsigned(8 downto 0) := (others => '0');       -- cell
    signal s_ex, s_ebp, s_dbp : unsigned(3 downto 0) := (others => '0');
    signal s_ebx, s_dbx : unsigned(1 downto 0) := (others => '0');

    --------------------------------------------------------------------------
    -- Generated avid: starts 3 or 4 clocks after the source's first avid
    -- rise, whichever keeps the hsync->start parity at its voted usual value;
    -- ends after the field-latched width (damier / aurora / infrared)
    --------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid, g_go : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(10 downto 0) := (others => '0');
    signal g_wm1 : unsigned(10 downto 0) := to_unsigned(479, 11);

    --------------------------------------------------------------------------
    -- Palette LUT builder
    --------------------------------------------------------------------------
    signal s_pb_st  : unsigned(2 downto 0) := (others => '0');
    signal s_pb_e   : unsigned(9 downto 0) := (others => '0');
    signal s_pb_i   : unsigned(3 downto 0) := (others => '0');
    signal s_pb_rom, s_pb_m : std_logic_vector(23 downto 0) := (others => '0');
    signal s_pb_ady, s_pb_adu, s_pb_adv : unsigned(7 downto 0) := (others => '0');
    signal s_pb_d   : unsigned(9 downto 0) := (others => '0');
    signal s_pb_min : unsigned(9 downto 0) := (others => '1');
    signal s_pb_idx : unsigned(3 downto 0) := (others => '0');
    signal s_pb_we  : std_logic := '0';
    signal s_pb_wa  : unsigned(9 downto 0) := (others => '0');
    signal s_pb_wd  : std_logic_vector(3 downto 0) := (others => '0');

    --------------------------------------------------------------------------
    -- Line-RAM stages (@n = clocks after data_in)
    --------------------------------------------------------------------------
    signal s_cnt    : unsigned(10 downto 0) := (others => '0');
    signal s_a_x    : unsigned(10 downto 0) := (others => '0');
    signal s_a_y, s_a_u, s_a_v : unsigned(9 downto 0) := (others => '0');
    signal s_a_av   : std_logic := '0';
    type t_w20 is array (2 to 6) of std_logic_vector(19 downto 0);
    signal s_lw20   : t_w20 := (others => (others => '0'));
    type t_x is array (2 to 6) of unsigned(10 downto 0);
    signal s_lx     : t_x := (others => (others => '0'));
    type t_av is array (2 to 6) of std_logic;
    signal s_lav    : t_av := (others => '0');
    signal s_rd3    : std_logic_vector(31 downto 0) := (others => '0');
    signal s_dv4    : signed(9 downto 0) := (others => '0');
    signal s_y1_4, s_y1_5 : std_logic_vector(7 downto 0) := (others => '0');
    signal s_c4, s_c5 : unsigned(3 downto 0) := (others => '0');
    signal s_ev5    : std_logic := '0';
    signal s_wr6    : std_logic_vector(11 downto 0) := (others => '0');
    signal s_we7    : std_logic := '0';
    signal s_wa7    : unsigned(10 downto 0) := (others => '0');
    signal s_wd7    : std_logic_vector(31 downto 0) := (others => '0');
    -- big pixels (@n)
    type t_fl is array (1 to 6) of std_logic;
    signal s_ld, s_ac, s_us, s_lu, s_c0 : t_fl := (others => '0');   -- first px, second px, counts, last that counts, cell 0
    type t_cn is array (1 to 6) of unsigned(8 downto 0);
    signal s_lc     : t_cn := (others => (others => '0'));
    signal s_hy, s_hu, s_hv : unsigned(10 downto 0) := (others => '0');
    signal s_qy3    : unsigned(7 downto 0) := (others => '0');
    signal s_qu3, s_qv3 : unsigned(6 downto 0) := (others => '0');
    signal s_ac3, s_va4, s_va5 : std_logic_vector(30 downto 0) := (others => '0');
    signal s_avg5   : std_logic_vector(19 downto 0) := (others => '0');
    signal s_hp3    : unsigned(7 downto 0) := (others => '0');
    signal s_dh4    : signed(9 downto 0) := (others => '0');
    signal s_eh5, s_inkh6 : std_logic := '0';
    signal s_hc     : unsigned(3 downto 0) := (others => '0');

    --------------------------------------------------------------------------
    -- Clean lines (S8)
    --------------------------------------------------------------------------
    signal u_acc, u_sum : unsigned(10 downto 0) := (others => '0');
    signal u_go, u4_go, u5_go, u6_go, c_we : std_logic := '0';
    signal u_cell, u4_cell, u5_cell, u6_cell, c_wa : unsigned(7 downto 0) := (others => '0');
    signal c_lastc, c_lastc_prev : unsigned(7 downto 0) := (others => '0');
    signal u4_old, u5_old, u5_tgt, u6_old, u6_tgt : unsigned(15 downto 0) := (others => '0');
    signal u4_sum : unsigned(10 downto 0) := (others => '0');
    signal u5_diff, u6_ds : signed(17 downto 0) := (others => '0');
    signal c_wd   : std_logic_vector(15 downto 0) := (others => '0');
    signal a_sum  : unsigned(11 downto 0) := (others => '0');
    signal a_act  : std_logic := '0';
    signal a_ra   : unsigned(7 downto 0) := (others => '0');
    signal a_lv, a_lvs, h1, h2 : unsigned(15 downto 0) := (others => '0');
    signal n_t3   : unsigned(11 downto 0) := (others => '0');         -- tone, 8.4
    signal n_d4   : signed(12 downto 0) := (others => '0');
    signal n_p5   : signed(21 downto 0) := (others => '0');
    signal n_h6, n_h7, n_h8, n_h9, n_h10, n_h11, n_h12, n_hx : unsigned(11 downto 0) := (others => '0');
    type t_u12d is array (4 to 6) of unsigned(11 downto 0);
    signal n_hp   : t_u12d := (others => (others => '0'));            -- the row above's tone
    signal n_gx7, n_gy7, n_sx8, n_sy8, n_st9, n_d13 : signed(12 downto 0) := (others => '0');
    signal n_ax8, n_ay8, n_mx9, n_mn9, n_a14, n_a15, n_a16 : unsigned(11 downto 0) := (others => '0');
    signal n_l12  : unsigned(5 downto 0) := (others => '0');
    signal n_g10, n_g11, n_g12, n_g13, n_g14, n_g15, n_g16, n_g17 : unsigned(12 downto 0) := (others => '0');
    signal n_gh17 : unsigned(13 downto 0) := (others => '0');
    signal n_pa15 : unsigned(15 downto 0) := (others => '0');
    signal n_pb15 : unsigned(14 downto 0) := (others => '0');
    signal n_p16  : unsigned(17 downto 0) := (others => '0');
    signal n_e17  : signed(18 downto 0) := (others => '0');
    signal n_k18  : std_logic_vector(3 downto 0) := (others => '0');
    signal n_in18, n_ok18 : std_logic := '0';
    signal s_nlev : unsigned(2 downto 0) := (others => '0');          -- whose band edges are drawn
    signal s_inkv6  : std_logic := '0';

    --------------------------------------------------------------------------
    -- Pixel chain (content = row y-1)
    --------------------------------------------------------------------------
    type t_taps is array (0 to 16) of unsigned(7 downto 0);
    signal s_t      : t_taps := (others => (others => '0'));
    type t_tav is array (0 to 16) of std_logic;
    signal s_ta     : t_tav := (others => '0');
    type t_cc is array (0 to 9) of std_logic_vector(11 downto 0);
    signal s_cc     : t_cc := (others => (others => '0'));
    type t_iv is array (7 to 13) of std_logic;
    signal s_iv     : t_iv := (others => '0');
    signal s_d13    : signed(9 downto 0) := (others => '0');
    signal s_tl12, s_tr12 : unsigned(7 downto 0) := (others => '0');
    signal s_tokl12, s_tokr12 : std_logic := '0';
    signal s_ok13   : std_logic := '0';
    signal s_y13    : unsigned(7 downto 0) := (others => '0');
    signal s_yi14   : unsigned(7 downto 0) := (others => '0');
    signal s_ym15   : signed(10 downto 0) := (others => '0');
    signal s_rp16   : signed(19 downto 0) := (others => '0');
    signal s_yr17, s_yr18, s_yr19 : unsigned(9 downto 0) := (others => '0');
    signal s_pr19   : unsigned(7 downto 0) := (others => '0');
    signal s_ycel20, s_ylut20, s_ylut21 : unsigned(9 downto 0) := (others => '0');
    signal s_bay13  : signed(4 downto 0) := (others => '0');
    signal s_dof14  : signed(13 downto 0) := (others => '0');
    signal s_dos15  : signed(11 downto 0) := (others => '0');
    signal s_dob16  : signed(12 downto 0) := to_signed(64, 13);
    signal s_bay20  : signed(4 downto 0) := (others => '0');
    signal s_doff21 : signed(13 downto 0) := (others => '0');
    signal s_yl22, s_ul22, s_vl22 : unsigned(9 downto 0) := (others => '0');
    signal s_idx24  : unsigned(3 downto 0) := (others => '0');
    signal s_py26, s_pu26, s_pv26 : unsigned(7 downto 0) := (others => '0');
    signal s_py27, s_pu27, s_pv27 : unsigned(7 downto 0) := (others => '0');
    signal s_py28, s_pu28, s_pv28 : unsigned(7 downto 0) := (others => '0');
    signal s_ys29   : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_pu29, s_pv29 : unsigned(7 downto 0) := to_unsigned(128, 8);
    -- original pixel (S9) and edge flag carried from the tap centre
    type t_org is array (14 to 29) of std_logic_vector(19 downto 0);
    signal s_org    : t_org := (others => (others => '0'));
    type t_ed is array (14 to 29) of unsigned(2 downto 0);           -- ink cover, 0 .. 4 quarters
    signal s_ed     : t_ed := (others => (others => '0'));
    type t_yc is array (21 to 28) of unsigned(9 downto 0);
    signal s_yc     : t_yc := (others => (others => '0'));
    -- fill, ink and their mix by the ink's cover
    signal s_fy30, s_iy30, s_fy31, s_fy32 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_fu30, s_fv30, s_iu30, s_iv30 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_fu31, s_fv31, s_fu32, s_fv32 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_ed30, s_ed31 : unsigned(2 downto 0) := (others => '0');
    signal s_dy31, s_du31, s_dv31, s_qy32, s_qu32, s_qv32 : signed(10 downto 0) := (others => '0');
    signal s_y33    : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u33, s_v33 : unsigned(9 downto 0) := to_unsigned(512, 10);
    -- output conditioning: [1 2 1] window, g1 the centre
    signal s_g1y, s_g2y : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_g1u, s_g2u, s_g1v, s_g2v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y35    : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u35, s_v35 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y36    : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u36, s_v36 : unsigned(9 downto 0) := to_unsigned(512, 10);

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift := (others => '1');
    signal s_vsync_sr : t_bit_shift := (others => '1');
    signal s_field_sr : t_bit_shift := (others => '1');
    signal s_avid_sr  : t_bit_shift := (others => '0');
    signal s_gav_sr   : t_bit_shift := (others => '0');

begin

    s_k_edge   <= unsigned(registers_in(0));
    s_k_levels <= unsigned(registers_in(1));
    s_k_width  <= unsigned(registers_in(2));
    s_k_pal    <= unsigned(registers_in(3));
    s_k_dither <= unsigned(registers_in(4));
    s_k_range  <= unsigned(registers_in(5));
    s_p_ink    <= unsigned(registers_in(7));

    --------------------------------------------------------------------------
    -- Memories
    --------------------------------------------------------------------------
    p_lram : process(clk)
    begin
        if rising_edge(clk) then
            s_rd <= r_line(to_integer(s_a_x));
            if s_we7 = '1' then
                r_line(to_integer(s_wa7)) <= s_wd7;
            end if;
        end if;
    end process;

    p_mem : process(clk)
    begin
        if rising_edge(clk) then
            s_lut_q <= qlut(to_integer(s_yl22(9 downto 6) & s_ul22(9 downto 7) & s_vl22(9 downto 7)));
            if s_pb_we = '1' then
                qlut(to_integer(s_pb_wa)) <= s_pb_wd;
            end if;
            s_pyc_q <= C_PAL_YC(to_integer(s_zone & s_idx24));
            s_pb_q  <= C_PAL_B(to_integer(s_zone & s_idx24));
            s_pq18  <= C_POST(to_integer(s_lev & s_yr17(9 downto 4)));
            s_near_q <= C_NEAR(to_integer(s_nlev & n_h10(11 downto 6)));
        end if;
    end process;

    p_csa : process(clk)
    begin
        if rising_edge(clk) then
            q_a <= csa(to_integer(a_ra));
            if c_we = '1' then csa(to_integer(c_wa)) <= c_wd; end if;
        end if;
    end process;

    p_csb : process(clk)
    begin
        if rising_edge(clk) then
            q_b <= csb(to_integer(s_lx(2)(10 downto 3)));
            if c_we = '1' then csb(to_integer(c_wa)) <= c_wd; end if;
        end if;
    end process;

    --------------------------------------------------------------------------
    -- Palette LUT builder: for every Y4 Cr3 Cb3 cell (centred on 64k / 128k
    -- in 10-bit, so black and neutral sit on cell centres) find the nearest
    -- of the zone's 16 match colours, 2|dy| + |du| + |dv|.  ~1.1 ms a pass.
    --------------------------------------------------------------------------
    p_pal_build : process(clk)
        variable v_yq, v_uq, v_vq : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            s_pb_we  <= '0';
            s_pb_rom <= C_MATCH(to_integer(s_zone & s_pb_i));
            v_yq := s_pb_e(9 downto 6) & "0000";
            v_uq := s_pb_e(5 downto 3) & "00000";
            v_vq := s_pb_e(2 downto 0) & "00000";
            case to_integer(s_pb_st) is
                when 0 =>
                    s_pb_st <= s_pb_st + 1;
                when 1 =>
                    s_pb_m  <= s_pb_rom;
                    s_pb_st <= s_pb_st + 1;
                when 2 =>
                    s_pb_ady <= f_absd8(unsigned(s_pb_m(23 downto 16)), v_yq);
                    s_pb_adu <= f_absd8(unsigned(s_pb_m(15 downto 8)), v_uq);
                    s_pb_adv <= f_absd8(unsigned(s_pb_m(7 downto 0)), v_vq);
                    s_pb_st  <= s_pb_st + 1;
                when 3 =>
                    s_pb_d  <= shift_left(resize(s_pb_ady, 10), 1) + resize(s_pb_adu, 10) + resize(s_pb_adv, 10);
                    s_pb_st <= s_pb_st + 1;
                when 4 =>
                    if s_pb_d < s_pb_min then
                        s_pb_min <= s_pb_d;
                        s_pb_idx <= s_pb_i;
                    end if;
                    if s_pb_i = 15 then
                        s_pb_st <= s_pb_st + 1;
                    else
                        s_pb_i  <= s_pb_i + 1;
                        s_pb_st <= (others => '0');
                    end if;
                when others =>
                    s_pb_we  <= '1';
                    s_pb_wa  <= s_pb_e;
                    s_pb_wd  <= std_logic_vector(s_pb_idx);
                    s_pb_e   <= s_pb_e + 1;
                    s_pb_i   <= (others => '0');
                    s_pb_min <= (others => '1');
                    s_pb_st  <= (others => '0');
            end case;
        end if;
    end process;

    --------------------------------------------------------------------------
    -- Generated avid
    --------------------------------------------------------------------------
    p_gavid : process(clk)
    begin
        if rising_edge(clk) then
            g_hsq <= data_in.hsync_n;
            g_hsr <= g_hsq and not data_in.hsync_n;
            g_avq <= data_in.avid;
            g_avr <= data_in.avid and not g_avq;

            if g_hsr = '1' then
                g_ph  <= '0';
                g_arm <= '1';
            else
                g_ph <= not g_ph;
            end if;
            g_rsr <= g_rsr(1 downto 0) & '0';
            -- registered: g_sel never changes within two clocks of g_rsr(0)
            if (g_sel = '0' and g_rsr(0) = '1') or (g_sel = '1' and g_rsr(1) = '1') then
                g_go <= '1';
            else
                g_go <= '0';
            end if;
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
                if g_cnt = g_wm1 or g_hsr = '1' then
                    g_avid <= '0';
                end if;
            end if;
        end if;
    end process p_gavid;

    --------------------------------------------------------------------------
    -- Controls + line timing
    --------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_k13 : unsigned(13 downto 0);
        variable v_sz  : unsigned(1 downto 0);
        variable v_pen : integer range 0 to 7;
        variable v_fl  : unsigned(6 downto 0);
        variable v_t   : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            -- threshold: 2 + K1 * 13/128 (8-bit luma units, 2..105), then
            -- P12 takes off up to 3/4 of it
            v_k13 := shift_left(resize(s_k_edge, 14), 3) + shift_left(resize(s_k_edge, 14), 2) + resize(s_k_edge, 14);
            s_thb <= to_unsigned(2, 7) + v_k13(13 downto 7);
            s_tp  <= s_thb * s_p_ink(9 downto 4);
            s_tp3 <= shift_left(resize(s_tp, 15), 1) + resize(s_tp, 15);
            v_t := s_thb - s_tp3(14 downto 8);
            if v_t < 2 or v_t > s_thb then
                s_thr_a <= to_unsigned(2, 7);
            else
                s_thr_a <= v_t;
            end if;
            -- a thicker pen needs a stronger edge: P12 also raises a floor
            -- (0 .. 20) under the threshold, 4 per pen size up to the fifth
            if s_p_ink(9 downto 5) > 20 then v_fl := to_unsigned(20, 7);
            else v_fl := resize(s_p_ink(9 downto 5), 7); end if;
            if s_thr_a < v_fl then
                s_thr_c <= v_fl;
            else
                s_thr_c <= s_thr_a;
            end if;
            -- the firmware loads a labelled default as the label INDEX; honour
            -- it only until the knob first reads a real position
            if s_k_levels >= 8 then s_live2 <= '1'; end if;
            if s_k_pal    >= 8 then s_live4 <= '1'; end if;
            if s_live2 = '0' and s_k_levels < 8 then
                s_lev_c <= s_k_levels(2 downto 0);
            else
                s_lev_c <= s_k_levels(9 downto 7);
            end if;
            if s_live4 = '0' and s_k_pal < 8 then
                s_zone_c <= s_k_pal(2 downto 0);
            else
                s_zone_c <= s_k_pal(9 downto 7);
            end if;
            s_pen_c <= s_p_ink(9 downto 7);

            -- timing-ID class, free-running (static while a mode runs)
            case to_integer(unsigned(registers_in(8)(3 downto 0))) is
                when 0 | 4 | 8 | 12 => s_cls_sd <= '1'; s_cls_7 <= '0';
                when 5 | 6 | 14     => s_cls_sd <= '0'; s_cls_7 <= '1';
                when others         => s_cls_sd <= '0'; s_cls_7 <= '0';
            end case;
            case to_integer(unsigned(registers_in(8)(3 downto 0))) is
                when 0 | 8 | 1 | 2 | 10 => s_ilc <= '1';
                when others             => s_ilc <= '0';
            end case;
            -- K3 Pixels: the big pixel's px and lines (4, 8, 12 at 1080p =
            -- 480, 240, 160 across; the same share of the picture elsewhere)
            v_sz := s_k_width(9 downto 8);
            if s_cls_sd = '1' then
                s_cw_c <= '0' & v_sz & '0';                                   -- 2 4 6
                if s_ilc = '1' then s_ch_c <= "00" & v_sz; else s_ch_c <= '0' & v_sz & '0'; end if;
            elsif s_cls_7 = '1' then
                case to_integer(v_sz) is
                    when 3      => s_cw_c <= to_unsigned(8, 4); s_ch_c <= to_unsigned(8, 4);
                    when 2      => s_cw_c <= to_unsigned(5, 4); s_ch_c <= to_unsigned(5, 4);
                    when others => s_cw_c <= to_unsigned(3, 4); s_ch_c <= to_unsigned(3, 4);
                end case;
            else
                s_cw_c <= v_sz & "00";                                        -- 4 8 12
                if s_ilc = '1' then s_ch_c <= '0' & v_sz & '0'; else s_ch_c <= v_sz & "00"; end if;
            end if;

            -- line timing on the live input
            s_prev_avid <= data_in.avid;
            if data_in.avid = '1' then
                s_gap <= (others => '0');
                s_rx  <= s_rx + 1;
            else
                s_rx <= (others => '0');
                if s_gap(11) = '0' then
                    s_gap <= s_gap + 1;
                end if;
            end if;
            if s_prev_avid = '1' and data_in.avid = '0' then
                s_lw <= s_rx;
            end if;
            if s_prev_avid = '0' and data_in.avid = '1' then
                if s_gap(11) = '1' then
                    s_lidx <= (others => '0');
                    s_lcnt <= (others => '0');
                else
                    if s_lidx /= 2 then s_lidx <= s_lidx + 1; end if;
                    s_lcnt <= s_lcnt + 1;
                end if;
            end if;
            if s_lidx = 0 then s_row0 <= '1'; else s_row0 <= '0'; end if;
            if s_lidx = 2 then s_vok <= '1'; else s_vok <= '0'; end if;
            -- big pixels: the field's first line alone makes the first row of
            -- cells (shown from the next line on), then every s_ch lines one
            if s_prev_avid = '0' and data_in.avid = '1' then
                if s_gap(11) = '1' then
                    s_cq <= s_chm1; s_crow <= (others => '0'); s_brow <= (others => '0');
                elsif s_cq = s_chm1 then
                    s_cq <= (others => '0'); s_brow <= s_brow + 1;
                    if s_crow /= 2 then s_crow <= s_crow + 1; end if;
                else
                    s_cq <= s_cq + 1;
                end if;
            end if;
            if s_cq = 0 or s_row0 = '1' then s_cfl <= '1'; else s_cfl <= '0'; end if;
            if s_cq = s_chm1 then s_cll <= '1'; else s_cll <= '0'; end if;
            s_cul <= f_use(s_ch, s_cq) or s_row0;
            if s_row0 = '1' then s_cvs <= (others => '0'); else s_cvs <= s_vs; end if;
            if s_big = '1' then
                if s_crow = 2 then s_vok2 <= '1'; else s_vok2 <= '0'; end if;
            else
                s_vok2 <= s_vok;
            end if;

            -- latch everything while the frame is in vertical blanking
            if s_gap(11) = '1' then
                s_thrp   <= signed(resize(s_thr_c, 10));
                s_thrn   <= -signed(resize(s_thr_c, 10));
                -- the pen's size
                v_pen := to_integer(s_pen_c);
                if s_cls_sd = '1' then
                    s_wsel <= C_TAP_SD(v_pen); s_ext <= C_EXT_SD(v_pen); s_hw <= C_HW_SD(v_pen);
                elsif s_cls_7 = '1' then
                    s_wsel <= C_TAP_7(v_pen); s_ext <= C_EXT_7(v_pen); s_hw <= C_HW_7(v_pen);
                else
                    s_wsel <= C_TAP_HD(v_pen); s_ext <= C_EXT_HD(v_pen); s_hw <= C_HW_HD(v_pen);
                end if;
                case to_integer(s_k_width(9 downto 8)) is
                    when 0      => null;
                    when 1      => s_ext <= C_EXT_B1(v_pen); s_hw <= C_HW_B1(v_pen);
                    when 2      => s_ext <= C_EXT_B2(v_pen); s_hw <= C_HW_B2(v_pen);
                    when others => s_ext <= C_EXT_B3(v_pen); s_hw <= C_HW_B2(v_pen);
                end case;
                -- the big pixels
                s_big  <= s_k_width(9) or s_k_width(8);
                s_cw   <= s_cw_c; s_ch <= s_ch_c;
                -- Clean: K1 is the slope a line needs; the bolder pens smooth
                -- the tone more, so they draw the large shapes only
                case to_integer(s_k_width(9 downto 8)) is   -- (a step from cell to cell is that much larger)
                    when 0      =>
                        if s_pen_c(2) = '1' then s_gfl <= resize(s_k_edge(9 downto 5), 10) + 3;   -- (a softer tone)
                        else s_gfl <= resize(s_k_edge(9 downto 4), 10) + 4; end if;
                    when 1      => s_gfl <= resize(s_k_edge(9 downto 4) & "00", 10) + 16;
                    when others => s_gfl <= resize(s_k_edge(9 downto 4) & "000", 10) + 32;
                end case;
                if s_cls_sd = '1' then
                    s_vsh <= to_unsigned(1, 3);
                    if s_pen_c(2) = '1' then s_hsh <= to_unsigned(3, 3); s_lead <= to_unsigned(17, 6);
                    else s_hsh <= to_unsigned(2, 3); s_lead <= to_unsigned(10, 6); end if;
                elsif s_pen_c(2) = '1' then
                    s_vsh <= to_unsigned(3, 3); s_hsh <= to_unsigned(4, 3); s_lead <= to_unsigned(30, 6);
                else
                    s_vsh <= to_unsigned(2, 3); s_hsh <= to_unsigned(3, 3); s_lead <= to_unsigned(17, 6);
                end if;
                s_lev    <= s_lev_c;
                s_zone   <= s_zone_c;
                s_range  <= s_k_range(9 downto 2);
                s_dfrac  <= s_k_dither(9 downto 2);
                s_inkt   <= registers_in(6)(0);
                s_clean  <= registers_in(6)(1);
                s_keep   <= registers_in(6)(2);
                s_lumacel <= registers_in(6)(3);
                s_inv    <= registers_in(6)(4);
                s_hd     <= s_lw(10);
                g_wm1    <= s_lw - 1;
            end if;
            if s_big = '1' and s_lev = 0 then s_nlev <= to_unsigned(5, 3); else s_nlev <= s_lev; end if;
            s_cwm1 <= s_cw - 1; s_chm1 <= s_ch - 1; s_clu <= f_lu(s_cw);
            s_ks <= f_ks(s_cw); s_vs <= f_ks(s_ch);
        end if;
    end process p_ctrl;

    --------------------------------------------------------------------------
    -- Line RAM read-modify-write + vertical ink (@1 .. @7).
    --
    -- K3 Fine: one word per column, {row y-1 Y8 Cr6 Cb6, 12 more bits}: Raw
    -- {row y-2 Y8, ink counter 4}, Clean {row y-2's tone 8.4}.
    -- Big pixels: words 0 .. 511 hold one such word per cell (rows of cells in
    -- place of rows), words 1024 .. 1535 the running sums of the cells being
    -- filled.  A cell's first px reads its word, its second px its sum; the
    -- sum goes back on every line that counts, the word once, on the last
    -- line of the row, when all reads of that cell are over.
    --------------------------------------------------------------------------
    p_line : process(clk)
        variable v_u6, v_v6 : unsigned(5 downto 0);
        variable v_y : unsigned(10 downto 0);
        variable v_u, v_v : unsigned(9 downto 0);
        variable v_a, v_b : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- @1: register the live pixel, column from the avid rise
            s_a_y <= unsigned(data_in.y); s_a_u <= unsigned(data_in.u); s_a_v <= unsigned(data_in.v);
            s_a_av <= data_in.avid;
            s_ld(1) <= '0'; s_ac(1) <= '0'; s_us(1) <= '0'; s_lu(1) <= '0'; s_c0(1) <= '0';
            if data_in.avid = '1' then
                s_cnt <= s_cnt + 1;
                if s_big = '0' then
                    s_a_x <= s_cnt;
                elsif s_cp = 1 then
                    s_a_x <= "10" & s_cx;
                else
                    s_a_x <= "00" & s_cx;
                end if;
                if s_cp = 0 then s_ld(1) <= s_big; end if;
                if s_cp = 1 then s_ac(1) <= '1'; end if;
                if s_cp = s_clu then s_lu(1) <= s_big; end if;
                s_us(1) <= f_use(s_cw, s_cp);
                if s_cx = 0 then s_c0(1) <= '1'; end if;
                if s_cp = s_cwm1 then
                    s_cp <= (others => '0'); s_cx <= s_cx + 1;
                else
                    s_cp <= s_cp + 1;
                end if;
            else
                s_a_x <= (others => '0');
                s_cnt <= (others => '0');
                s_cp  <= (others => '0');
                s_cx  <= (others => '0');
            end if;
            s_lc(1) <= s_cx;
            for i in 2 to 6 loop
                s_ld(i) <= s_ld(i - 1); s_ac(i) <= s_ac(i - 1); s_us(i) <= s_us(i - 1);
                s_lu(i) <= s_lu(i - 1); s_c0(i) <= s_c0(i - 1); s_lc(i) <= s_lc(i - 1);
            end loop;
            -- @2: RAM read lands; pack the live pixel Y8 Cr6 Cb6
            v_u6 := f_c6(s_a_u);
            v_v6 := f_c6(s_a_v);
            s_lw20(2) <= std_logic_vector(s_a_y(9 downto 2)) & std_logic_vector(v_u6) & std_logic_vector(v_v6);
            s_lx(2) <= s_a_x; s_lav(2) <= s_a_av;
            -- big pixels @2: the cell's sums along the line (chroma starts at
            -- half a step, so neutral stays neutral)
            if s_us(1) = '1' then
                if s_ld(1) = '1' then
                    s_hy <= resize(s_a_y(9 downto 2), 11);
                    s_hu <= resize(s_a_u(9 downto 2), 11) + shift_left(to_unsigned(1, 11), to_integer(s_ks));
                    s_hv <= resize(s_a_v(9 downto 2), 11) + shift_left(to_unsigned(1, 11), to_integer(s_ks));
                else
                    s_hy <= s_hy + s_a_y(9 downto 2);
                    s_hu <= s_hu + s_a_u(9 downto 2);
                    s_hv <= s_hv + s_a_v(9 downto 2);
                end if;
            end if;
            -- @3: fabric copy of the RAM word (big pixels: the cell's word, held)
            if s_big = '0' or s_ld(2) = '1' then
                s_rd3 <= s_rd;
                s_hp3 <= unsigned(s_rd3(31 downto 24));
            end if;
            if s_ac(2) = '1' then s_ac3 <= s_rd(30 downto 0); end if;
            -- the line's mean of the cell: Y8 U7 V7
            v_y := shift_right(s_hy, to_integer(s_ks)); s_qy3 <= v_y(7 downto 0);
            v_a := shift_right(s_hu, to_integer(s_ks)); s_qu3 <= v_a(7 downto 1);
            v_b := shift_right(s_hv, to_integer(s_ks)); s_qv3 <= v_b(7 downto 1);
            -- @4: added to the cell's sum (chroma starts at half a step)
            v_y := unsigned(s_ac3(30 downto 20)); v_u := unsigned(s_ac3(19 downto 10)); v_v := unsigned(s_ac3(9 downto 0));
            if s_cfl = '1' then
                v_y := (others => '0');
                v_u := shift_left(to_unsigned(1, 10), to_integer(s_cvs));
                v_v := v_u;
            end if;
            if s_cul = '1' then
                s_va4 <= std_logic_vector(v_y + s_qy3) & std_logic_vector(v_u + s_qu3) & std_logic_vector(v_v + s_qv3);
            else
                s_va4 <= std_logic_vector(v_y) & std_logic_vector(v_u) & std_logic_vector(v_v);
            end if;
            -- @5: the mean over the lines, Y8 Cr6 Cb6
            s_va5 <= s_va4;
            v_y := shift_right(unsigned(s_va4(30 downto 20)), to_integer(s_cvs));
            v_u := shift_right(unsigned(s_va4(19 downto 10)), to_integer(s_cvs));
            v_v := shift_right(unsigned(s_va4(9 downto 0)), to_integer(s_cvs));
            s_avg5 <= std_logic_vector(v_y(7 downto 0)) & std_logic_vector(v_u(6 downto 1)) & std_logic_vector(v_v(6 downto 1));
            -- @4: vertical gradient, row y (live) - row y-2
            -- (SD: row y-1 - row y-2, so an edge marks one field line, not
            -- the two straddling it -- one field line is already ~2 px tall;
            -- big pixels the same, on rows of cells)
            if s_cls_sd = '1' or s_big = '1' then
                s_dv4 <= signed(resize(unsigned(s_rd3(31 downto 24)), 10)) - signed(resize(unsigned(s_rd3(11 downto 4)), 10));
            else
                s_dv4 <= signed(resize(unsigned(s_lw20(3)(19 downto 12)), 10)) - signed(resize(unsigned(s_rd3(11 downto 4)), 10));
            end if;
            s_dh4  <= signed(resize(unsigned(s_rd3(31 downto 24)), 10)) - signed(resize(s_hp3, 10));
            s_y1_4 <= s_rd3(31 downto 24);
            s_c4   <= unsigned(s_rd3(3 downto 0));
            -- @5: vertical edge (rows above the frame masked); big pixels:
            -- this cell against the one on its left
            if (s_dv4 > s_thrp or s_dv4 < s_thrn) and s_vok2 = '1' then
                s_ev5 <= '1';
            else
                s_ev5 <= '0';
            end if;
            if (s_dh4 > s_thrp or s_dh4 < s_thrn) and s_c0(4) = '0' then
                s_eh5 <= '1';
            else
                s_eh5 <= '0';
            end if;
            s_y1_5 <= s_y1_4;
            s_c5   <= s_c4;
            -- @6: ink counter: reload on an edge, count down after it
            if s_row0 = '1' then
                s_inkv6 <= '0';
                s_wr6 <= s_y1_5 & "0000";
            elsif s_ev5 = '1' then
                s_inkv6 <= '1';
                s_wr6 <= s_y1_5 & std_logic_vector(s_ext);
            elsif s_c5 /= 0 then
                s_inkv6 <= '1';
                s_wr6 <= s_y1_5 & std_logic_vector(s_c5 - 1);
            else
                s_inkv6 <= '0';
                s_wr6 <= s_y1_5 & "0000";
            end if;
            -- big pixels: the same counter along the line, cell by cell
            if s_big = '0' or s_row0 = '1' then
                s_inkh6 <= '0'; s_hc <= (others => '0');
            elsif s_ld(5) = '1' then
                if s_eh5 = '1' then
                    s_inkh6 <= '1'; s_hc <= s_ext;
                elsif s_hc /= 0 and s_c0(5) = '0' then
                    s_inkh6 <= '1'; s_hc <= s_hc - 1;
                else
                    s_inkh6 <= '0'; s_hc <= (others => '0');
                end if;
            end if;
            -- @7: write back to the same column / cell
            if s_big = '0' then
                s_we7 <= s_lav(6);
                s_wa7 <= s_lx(6);
            elsif s_lu(5) = '1' then
                s_we7 <= '1';
                s_wa7 <= "10" & s_lc(5);
            else
                s_we7 <= s_lu(6) and s_cll;
                s_wa7 <= "00" & s_lc(6);
            end if;
            if s_big = '1' and s_lu(5) = '1' then
                s_wd7 <= '0' & s_va5;
            elsif s_clean = '1' then
                s_wd7 <= s_lw20(6) & std_logic_vector(n_h6);
            else
                s_wd7 <= s_lw20(6) & s_wr6;
            end if;
            for i in 3 to 6 loop
                s_lw20(i) <= s_lw20(i - 1); s_lx(i) <= s_lx(i - 1); s_lav(i) <= s_lav(i - 1);
            end loop;
            if s_big = '1' then s_lw20(6) <= s_avg5; end if;
        end if;
    end process p_line;

    --------------------------------------------------------------------------
    -- Clean lines (S8; after Prism's Clean).  The luma summed over 8-px cells,
    -- each cell eased down the picture by a one-pole, then across by two that
    -- read the cells ahead by their own delay: a tone without the camera's
    -- grain.  It takes the range and Invert like the picture; the ink lies
    -- where it crosses a K2 band edge (Off: six bands), as wide as the pen:
    -- distance in px = |tone - edge| / slope, in quarters of a px.  K1 is the
    -- slope a line needs.  Big pixels: the cells' own means take the tone's
    -- place and the distance counts in cells.
    --------------------------------------------------------------------------
    p_tone : process(clk)
        variable v1, v2 : unsigned(16 downto 0);
        variable v_h : signed(15 downto 0);
        variable v_g : signed(12 downto 0);
        variable v_p : unsigned(17 downto 0);
        variable v_e : signed(18 downto 0);
    begin
        if rising_edge(clk) then
            -- cell sums of the live luma (@2 -> @3)
            u_go <= '0';
            if s_lav(2) = '1' then
                if s_lx(2)(2 downto 0) = "000" then
                    u_acc <= resize(unsigned(s_lw20(2)(19 downto 12)), 11);
                else
                    u_acc <= u_acc + unsigned(s_lw20(2)(19 downto 12));
                end if;
                if s_lx(2)(2 downto 0) = "111" then
                    u_sum   <= u_acc + unsigned(s_lw20(2)(19 downto 12));
                    u_go    <= not s_big;
                    u_cell  <= s_lx(2)(10 downto 3);
                    c_lastc <= s_lx(2)(10 downto 3);
                end if;
            end if;
            if s_a_av = '1' and s_lav(2) = '0' then c_lastc_prev <= c_lastc; end if;
            -- down the picture: old + (32 sum - old) / 2^vsh; the first row loads
            u4_old <= unsigned(q_b); u4_sum <= u_sum; u4_go <= u_go; u4_cell <= u_cell;
            u5_tgt  <= u4_sum & "00000";
            u5_diff <= signed(resize(u4_sum & "00000", 18)) - signed(resize(u4_old, 18));
            u5_old  <= u4_old; u5_go <= u4_go; u5_cell <= u4_cell;
            case to_integer(s_vsh) is
                when 1      => u6_ds <= shift_right(u5_diff, 1);
                when 2      => u6_ds <= shift_right(u5_diff, 2);
                when others => u6_ds <= shift_right(u5_diff, 3);
            end case;
            u6_old <= u5_old; u6_tgt <= u5_tgt; u6_go <= u5_go; u6_cell <= u5_cell;
            if s_row0 = '1' then
                c_wd <= std_logic_vector(u6_tgt);
            else
                c_wd <= std_logic_vector(u6_old + unsigned(u6_ds(15 downto 0)));
            end if;
            c_we <= u6_go; c_wa <= u6_cell;
            -- across: h2 is this column's tone at @2
            a_sum <= resize(s_cnt, 12) + resize(s_lead, 12);
            a_act <= data_in.avid;
            if a_act = '0' then
                a_ra <= (others => '0');
            elsif a_sum(11 downto 3) > resize(c_lastc_prev, 9) then
                a_ra <= c_lastc_prev;
            else
                a_ra <= a_sum(10 downto 3);
            end if;
            a_lv  <= unsigned(q_a);
            a_lvs <= f_shr16(a_lv, s_hsh);
            v1 := resize(h1, 17) + resize(a_lvs, 17) - resize(f_shr16(h1, s_hsh), 17);
            h1 <= v1(15 downto 0);
            v2 := resize(h2, 17) + resize(f_shr16(h1, s_hsh), 17) - resize(f_shr16(h2, s_hsh), 17);
            h2 <= v2(15 downto 0);
            -- @3: the tone, 8.4 (big pixels: the cell's mean)
            if s_big = '0' then
                n_t3 <= h2(15 downto 4);
            elsif s_ld(2) = '1' then
                n_t3 <= unsigned(s_rd(31 downto 24)) & "0000";
            end if;
            -- @4..@6: Invert, range
            if s_inv = '1' then n_d4 <= to_signed(3760, 13) - signed('0' & n_t3);
            else n_d4 <= signed('0' & n_t3) - 256; end if;
            n_p5 <= n_d4 * signed('0' & s_range);
            v_h := resize(shift_right(n_p5, 6), 16) + 256;
            if v_h < 0 then n_h6 <= (others => '0');
            elsif v_h > 4095 then n_h6 <= (others => '1');
            else n_h6 <= unsigned(v_h(11 downto 0)); end if;
            -- the pixel (cell) before, the row above
            if s_big = '0' or s_ld(5) = '1' then n_hx <= n_h6; end if;
            n_hp(4) <= unsigned(s_rd3(11 downto 0)); n_hp(5) <= n_hp(4); n_hp(6) <= n_hp(5);
            -- @7: steps across and down; the nearest band edge is looked up
            if s_big = '1' and s_c0(6) = '1' then n_gx7 <= (others => '0');
            else n_gx7 <= signed('0' & n_h6) - signed('0' & n_hx); end if;
            if s_vok2 = '1' then n_gy7 <= signed('0' & n_h6) - signed('0' & n_hp(6));
            else n_gy7 <= (others => '0'); end if;
            n_h7 <= n_h6;
            -- @8, @9: how large the steps are (a field line of an interlaced
            -- picture is two px tall), the larger one
            n_ax8 <= f_abs13(n_gx7);
            if s_ilc = '1' and s_big = '0' then n_ay8 <= '0' & f_abs13(n_gy7)(11 downto 1);
            else n_ay8 <= f_abs13(n_gy7); end if;
            n_sx8 <= n_gx7; n_sy8 <= n_gy7; n_h8 <= n_h7;
            if n_ax8 >= n_ay8 then
                n_mx9 <= n_ax8; n_mn9 <= n_ay8; n_st9 <= n_sx8;
            else
                n_mx9 <= n_ay8; n_mn9 <= n_ax8; n_st9 <= n_sy8;
            end if;
            n_h9 <= n_h8;
            -- @10: slope = larger + half the smaller, at this px; big pixels:
            -- the larger step alone, halfway across it (a band edge lies in
            -- the step when it is within half the step of there)
            if s_big = '1' then
                n_g10 <= '0' & n_mx9;
                n_h10 <= unsigned(resize(signed('0' & n_h9) - resize(n_st9(12 downto 1), 13), 12));
            else
                n_g10 <= resize(n_mx9, 13) + resize(n_mn9(11 downto 1), 13);
                n_h10 <= n_h9;
            end if;
            -- @11, @12: the nearest band edge (p_mem reads it at @11)
            n_h11 <= n_h10; n_g11 <= n_g10;
            n_h12 <= n_h11; n_g12 <= n_g11; n_l12 <= unsigned(s_near_q(5 downto 0));
            -- @13, @14: the distance to it
            n_d13 <= signed('0' & n_h12) - signed(shift_left(resize(n_l12, 13), 6)); n_g13 <= n_g12;
            n_a14 <= f_abs13(n_d13); n_g14 <= n_g13;
            -- @15, @16: slope x half the line's width (quarter px), in two sums
            v_p := (others => '0');
            for i in 0 to 2 loop
                if s_hw(i) = '1' then v_p := v_p + shift_left(resize(n_g14, 18), i); end if;
            end loop;
            n_pa15 <= v_p(15 downto 0);
            v_p := (others => '0');
            for i in 0 to 1 loop
                if s_hw(i + 3) = '1' then v_p := v_p + shift_left(resize(n_g14, 18), i); end if;
            end loop;
            n_pb15 <= v_p(14 downto 0);
            n_g15 <= n_g14; n_a15 <= n_a14;
            n_p16 <= resize(n_pa15, 18) + (n_pb15 & "000"); n_g16 <= n_g15; n_a16 <= n_a15;
            -- @17: how far inside the line, times the slope
            v_e := signed('0' & n_p16) - signed(shift_left(resize(n_a16, 19), 2));
            n_e17  <= v_e;
            n_g17  <= n_g16;
            n_gh17 <= resize(n_g16, 14) + resize(n_g16(12 downto 1), 14);
            -- @18: four sub-pixel steps of cover, the slope test
            v_e := n_e17 + signed(resize(n_gh17, 19));             n_k18(0) <= not v_e(18);
            v_e := n_e17 + signed(resize(n_g17(12 downto 1), 19)); n_k18(1) <= not v_e(18);
            v_e := n_e17 - signed(resize(n_g17(12 downto 1), 19)); n_k18(2) <= not v_e(18);
            v_e := n_e17 - signed(resize(n_gh17, 19));             n_k18(3) <= not v_e(18);
            n_in18 <= not n_e17(18);
            if n_g17 >= s_gfl then n_ok18 <= '1'; else n_ok18 <= '0'; end if;
        end if;
    end process p_tone;

    --------------------------------------------------------------------------
    -- Pixel pipeline on row y-1 (@4 .. @36)
    --------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_l, v_r : unsigned(7 downto 0);
        variable v_okl, v_okr : std_logic;
        variable v_bx, v_by : unsigned(1 downto 0);
        variable v_oa, v_ob : signed(13 downto 0);
        variable v_ty, v_tu, v_tv : signed(10 downto 0);
        variable v_sy, v_su, v_sv : unsigned(11 downto 0);
        variable v_d, v_yo : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- @4..@12: taps on the stored row (centre = t(8)), chroma, avid
            s_t(0)  <= unsigned(s_rd3(31 downto 24));
            s_ta(0) <= s_lav(3);
            s_cc(0) <= s_rd3(23 downto 12);
            for i in 1 to 16 loop
                s_t(i) <= s_t(i - 1); s_ta(i) <= s_ta(i - 1);
            end loop;
            for i in 1 to 9 loop
                s_cc(i) <= s_cc(i - 1);
            end loop;
            s_iv(7) <= s_inkv6 or s_inkh6;
            for i in 8 to 13 loop
                s_iv(i) <= s_iv(i - 1);
            end loop;
            -- @13: horizontal gradient across the selected spacing; both taps
            -- must lie inside the line (no ink bars at the frame sides)
            -- (eight spacings, picked a clock early from one tap upstream --
            -- the same samples, s_t(i) is s_t(i-1) a clock later -- so the
            -- subtract stays alone)
            case to_integer(s_wsel) is
                when 0 =>      v_l := s_t(8);  v_r := s_t(6); v_okl := s_ta(8);  v_okr := s_ta(6);
                when 1 =>      v_l := s_t(9);  v_r := s_t(5); v_okl := s_ta(9);  v_okr := s_ta(5);
                when 2 =>      v_l := s_t(10); v_r := s_t(4); v_okl := s_ta(10); v_okr := s_ta(4);
                when 3 =>      v_l := s_t(11); v_r := s_t(3); v_okl := s_ta(11); v_okr := s_ta(3);
                when 4 =>      v_l := s_t(12); v_r := s_t(2); v_okl := s_ta(12); v_okr := s_ta(2);
                when 5 =>      v_l := s_t(13); v_r := s_t(1); v_okl := s_ta(13); v_okr := s_ta(1);
                when 6 =>      v_l := s_t(14); v_r := s_t(0); v_okl := s_ta(14); v_okr := s_ta(0);
                when others => v_l := s_t(15); v_r := unsigned(s_rd3(31 downto 24));
                               v_okl := s_ta(15); v_okr := s_lav(3);
            end case;
            s_tl12 <= v_l; s_tr12 <= v_r; s_tokl12 <= v_okl; s_tokr12 <= v_okr;
            s_d13  <= signed(resize(s_tr12, 10)) - signed(resize(s_tl12, 10));
            s_ok13 <= s_tokl12 and s_tokr12 and not s_big;
            s_y13  <= s_t(8);
            -- @14: Raw ink (all or nothing); invert (16 <-> 235); original pixel for S9
            if ((s_d13 > s_thrp or s_d13 < s_thrn) and s_ok13 = '1') or s_iv(13) = '1' then
                s_ed(14) <= "100";
            else
                s_ed(14) <= "000";
            end if;
            if s_inv = '1' then
                if s_y13 > 251 then
                    s_yi14 <= (others => '0');
                else
                    s_yi14 <= 251 - s_y13;
                end if;
            else
                s_yi14 <= s_y13;
            end if;
            s_org(14) <= std_logic_vector(s_y13) & s_cc(9);
            -- @15..@17: range, y = 64 + (y - 64) * range / 64
            s_ym15 <= signed(resize(s_yi14 & "00", 11)) - 64;
            s_rp16 <= s_ym15 * signed('0' & s_range);
            -- K5 dithers this brightness too: the Bayer cell's share (-8 .. 7
            -- sixteenths) of one K2 band (Off: of a fifth of the range), so
            -- bands and tones break into dots whatever the palette does
            if s_avid_sr(10) = '1' then s_ex <= s_ex + 1; else s_ex <= (others => '0'); end if;
            if s_avid_sr(11) = '0' then
                s_ebp <= (others => '0'); s_ebx <= (others => '0');
            elsif s_ebp = s_cwm1 then
                s_ebp <= (others => '0'); s_ebx <= s_ebx + 1;
            else
                s_ebp <= s_ebp + 1;
            end if;
            if s_big = '1' then
                v_bx := s_ebx; v_by := s_brow;
            elsif s_hd = '1' then
                v_bx := s_ex(2 downto 1); v_by := s_lcnt(2 downto 1);
            else
                v_bx := s_ex(1 downto 0); v_by := s_lcnt(1 downto 0);
            end if;
            s_bay13 <= to_signed(C_BAYER(to_integer(v_by & v_bx)), 5) - 8;
            s_dof14 <= resize(s_bay13 * signed('0' & s_dfrac), 14);
            case to_integer(s_lev) is
                when 1      => v_oa := shift_right(s_dof14, 6); v_ob := shift_right(s_dof14, 7);   -- 96
                when 2      => v_oa := shift_right(s_dof14, 5); v_ob := (others => '0');           -- 128
                when 3      => v_oa := shift_right(s_dof14, 5); v_ob := shift_right(s_dof14, 7);   -- 160
                when 0 | 4  => v_oa := shift_right(s_dof14, 5); v_ob := shift_right(s_dof14, 6);   -- 192
                when 5      => v_oa := shift_right(s_dof14, 4); v_ob := shift_right(s_dof14, 7);   -- 288
                when 6      => v_oa := shift_right(s_dof14, 4); v_ob := shift_right(s_dof14, 5);   -- 384
                when others => v_oa := shift_right(s_dof14, 3); v_ob := shift_right(s_dof14, 4);   -- 768
            end case;
            s_dos15 <= resize(v_oa + v_ob, 12);
            s_dob16 <= resize(s_dos15, 13) + 64;
            s_yr17 <= f_clamp10(resize(shift_right(s_rp16, 6), 13) + s_dob16);
            -- @18: band ROM lands (p_mem); @19: fabric copy
            s_yr18 <= s_yr17;
            s_yr19 <= s_yr18;
            s_pr19 <= unsigned(s_pq18);
            -- @20: cel luma = bands (or the ranged luma when Off), which the
            -- palette sees too
            if s_lev = 0 then
                s_ycel20 <= s_yr19;
                s_ylut20 <= s_yr19;
            else
                s_ycel20 <= s_pr19 & "00";
                s_ylut20 <= s_pr19 & "00";
            end if;
            -- Bayer cell: 2 px x 2 rows in HD, 1 px x 1 field line in SD.
            -- v0.2.2: SD keyed its rows on {line, field}, but field_n is tied
            -- high on the hardware, so SD only ever dithered on Bayer rows 0
            -- and 2 (8 of the 16 levels); it now steps all four per line.
            -- Big pixels: one cell each way.
            if s_avid_sr(17) = '1' then s_bx <= s_bx + 1; else s_bx <= (others => '0'); end if;
            if s_avid_sr(18) = '0' then
                s_dbp <= (others => '0'); s_dbx <= (others => '0');
            elsif s_dbp = s_cwm1 then
                s_dbp <= (others => '0'); s_dbx <= s_dbx + 1;
            else
                s_dbp <= s_dbp + 1;
            end if;
            if s_big = '1' then
                v_bx := s_dbx; v_by := s_brow;
            elsif s_hd = '1' then
                v_bx := s_bx(2 downto 1);
                v_by := s_lcnt(2 downto 1);
            else
                v_bx := s_bx(1 downto 0);
                v_by := s_lcnt(1 downto 0);
            end if;
            s_bay20 <= to_signed(C_BAYER(to_integer(v_by & v_bx)), 5) - 8;
            -- @21: dither offset
            s_doff21 <= resize(s_bay20 * signed('0' & s_dfrac), 14);
            s_ylut21 <= s_ylut20;
            -- @22: dither + cell-centring bias -> LUT address
            s_yl22 <= f_clamp10(signed(resize(s_ylut21, 14)) + shift_right(s_doff21, 3) + 32);
            s_ul22 <= f_clamp10(signed(resize(unsigned(s_org(21)(11 downto 6)) & "0000", 14)) + shift_right(s_doff21, 4) + 64);
            s_vl22 <= f_clamp10(signed(resize(unsigned(s_org(21)(5 downto 0)) & "0000", 14)) + shift_right(s_doff21, 4) + 64);
            -- @23: LUT read lands; @24: index copy
            s_idx24 <= unsigned(s_lut_q);
            -- @25: palette ROM read lands; @26: colour copy
            s_py26 <= unsigned(s_pyc_q(15 downto 8));
            s_pu26 <= unsigned(s_pyc_q(7 downto 0));
            s_pv26 <= unsigned(s_pb_q(7 downto 0));
            -- @27, @28: copies
            s_py27 <= s_py26; s_pu27 <= s_pu26; s_pv27 <= s_pv26;
            s_py28 <= s_py27; s_pu28 <= s_pu27; s_pv28 <= s_pv27;
            -- @29: luma choice (cel bands / palette)
            if s_lumacel = '1' then
                s_ys29 <= f_legal(s_yc(28));
            else
                s_ys29 <= s_py28 & "00";
            end if;
            s_pu29 <= s_pu28; s_pv29 <= s_pv28;
            -- @30: the fill (black outside the source and on the first row: it
            -- shows the line before the frame), and the ink: the original
            -- colour, the palette's darkest luma in the fill's hue, or black
            if s_avid_sr(28) = '0' or s_row0 = '1' then
                s_fy30 <= to_unsigned(64, 10);
                s_fu30 <= to_unsigned(512, 10);
                s_fv30 <= to_unsigned(512, 10);
                s_ed30 <= (others => '0');
            else
                s_fy30 <= s_ys29;
                s_fu30 <= s_pu29 & "00";
                s_fv30 <= s_pv29 & "00";
                s_ed30 <= s_ed(29);
            end if;
            if s_keep = '1' then
                s_iy30 <= f_legal(unsigned(s_org(29)(19 downto 12)) & "00");
                s_iu30 <= unsigned(s_org(29)(11 downto 6)) & "0000";
                s_iv30 <= unsigned(s_org(29)(5 downto 0)) & "0000";
            elsif s_inkt = '1' then
                s_iy30 <= shift_left(resize(C_DARK(to_integer(s_zone)), 10), 2);
                s_iu30 <= s_pu29 & "00";
                s_iv30 <= s_pv29 & "00";
            else
                s_iy30 <= to_unsigned(64, 10);
                s_iu30 <= to_unsigned(512, 10);
                s_iv30 <= to_unsigned(512, 10);
            end if;
            -- @31..@33: fill + (ink - fill) x cover / 4
            s_dy31 <= signed('0' & s_iy30) - signed('0' & s_fy30);
            s_du31 <= signed('0' & s_iu30) - signed('0' & s_fu30);
            s_dv31 <= signed('0' & s_iv30) - signed('0' & s_fv30);
            s_fy31 <= s_fy30; s_fu31 <= s_fu30; s_fv31 <= s_fv30; s_ed31 <= s_ed30;
            v_ty := (others => '0'); v_tu := (others => '0'); v_tv := (others => '0');
            if s_ed31(0) = '1' then
                v_ty := shift_right(s_dy31, 2); v_tu := shift_right(s_du31, 2); v_tv := shift_right(s_dv31, 2);
            end if;
            if s_ed31(2) = '1' then
                s_qy32 <= s_dy31; s_qu32 <= s_du31; s_qv32 <= s_dv31;
            elsif s_ed31(1) = '1' then
                s_qy32 <= shift_right(s_dy31, 1) + v_ty; s_qu32 <= shift_right(s_du31, 1) + v_tu; s_qv32 <= shift_right(s_dv31, 1) + v_tv;
            else
                s_qy32 <= v_ty; s_qu32 <= v_tu; s_qv32 <= v_tv;
            end if;
            s_fy32 <= s_fy31; s_fu32 <= s_fu31; s_fv32 <= s_fv31;
            s_y33 <= s_fy32 + unsigned(s_qy32(9 downto 0));
            s_u33 <= s_fu32 + unsigned(s_qu32(9 downto 0));
            s_v33 <= s_fv32 + unsigned(s_qv32(9 downto 0));
            -- @34..@35: horizontal [1 2 1]/4 (g1 the centre)
            s_g1y <= s_y33;  s_g2y <= s_g1y;
            s_g1u <= s_u33;  s_g2u <= s_g1u;
            s_g1v <= s_v33;  s_g2v <= s_g1v;
            v_sy := resize(s_g2y, 12) + shift_left(resize(s_g1y, 12), 1) + resize(s_y33, 12);
            v_su := resize(s_g2u, 12) + shift_left(resize(s_g1u, 12), 1) + resize(s_u33, 12);
            v_sv := resize(s_g2v, 12) + shift_left(resize(s_g1v, 12), 1) + resize(s_v33, 12);
            s_y35 <= v_sy(11 downto 2);
            s_u35 <= v_su(11 downto 2);
            s_v35 <= v_sv(11 downto 2);
            -- @36: luma toward black, 64 + 13/16 (y - 64) (white ~775);
            -- neutral outside the generated avid
            v_d  := s_y35 - 64;
            v_yo := s_y35 - shift_right(v_d, 3) - shift_right(v_d, 4);
            if s_gav_sr(34) = '1' then
                s_y36 <= v_yo;
                s_u36 <= s_u35;
                s_v36 <= s_v35;
            else
                s_y36 <= to_unsigned(64, 10);
                s_u36 <= to_unsigned(512, 10);
                s_v36 <= to_unsigned(512, 10);
            end if;
            -- chains
            for i in 15 to 29 loop
                s_org(i) <= s_org(i - 1);
                s_ed(i)  <= s_ed(i - 1);
            end loop;
            -- @19: Clean's ink, by its cover (big pixels: all or nothing)
            if s_clean = '1' then
                if n_ok18 = '0' then s_ed(19) <= "000";
                elsif s_big = '1' then
                    if n_in18 = '1' then s_ed(19) <= "100"; else s_ed(19) <= "000"; end if;
                elsif n_k18(3) = '1' then s_ed(19) <= "100";
                elsif n_k18(2) = '1' then s_ed(19) <= "011";
                elsif n_k18(1) = '1' then s_ed(19) <= "010";
                elsif n_k18(0) = '1' then s_ed(19) <= "001";
                else s_ed(19) <= "000"; end if;
            end if;
            s_yc(21) <= s_ycel20;
            for i in 22 to 28 loop
                s_yc(i) <= s_yc(i - 1);
            end loop;
            -- sync chain (source syncs; source avid for the content; generated
            -- avid for the output)
            s_hsync_sr(0) <= data_in.hsync_n;
            s_vsync_sr(0) <= data_in.vsync_n;
            s_field_sr(0) <= data_in.field_n;
            s_avid_sr(0)  <= data_in.avid;
            s_gav_sr(0)   <= g_avid;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1);
                s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_field_sr(i) <= s_field_sr(i - 1);
                s_avid_sr(i)  <= s_avid_sr(i - 1);
                s_gav_sr(i)   <= s_gav_sr(i - 1);
            end loop;
        end if;
    end process p_pix;

    data_out.y       <= std_logic_vector(s_y36);
    data_out.u       <= std_logic_vector(s_u36);
    data_out.v       <= std_logic_vector(s_v36);
    data_out.avid    <= s_gav_sr(C_LAT - 1);
    data_out.field_n <= s_field_sr(C_LAT - 1);
    data_out.hsync_n <= s_hs_late(3);
    data_out.vsync_n <= s_vs_late(3);

    p_sync_late : process (clk)
    begin
        if rising_edge(clk) then
            s_hs_late <= s_hs_late(2 downto 0) & s_hsync_sr(C_LAT - 1);
            s_vs_late <= s_vs_late(2 downto 0) & s_vsync_sr(C_LAT - 1);
        end if;
    end process;

end architecture cartridge;
