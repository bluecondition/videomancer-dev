-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Wordrun
-- Author:              czartroniks
--
-- The picture set in type. The screen is ruled into lines of text; along each
-- line a word runs for as long as the picture keeps its colour, and it is a
-- word of exactly that many letters. A bare wall is set in long words, a face
-- in a crowd of short ones, each word in its stroke's colour.
--
-- Engine:
--   lines    a text line is a band of field lines: a gap, then the letter rows.
--            The band's first line is the line that is measured
--   cells    a letter cell is 16 .. 64 pixels wide (Type). Along the measured
--            line each cell is averaged from sixteen samples, one where the
--            letter column changes; camera strength applied
--   strokes  one cell at a time: the cell joins the word while its distance
--            from the word's running mean (|dY| + (|dU| + |dV|) / 2) stays
--            under Run, else it starts a new one; a word ends at 12 letters.
--            Last field's breaks are kept (one bit a cell, per band) and move
--            the threshold a quarter either way, so word ends hold still
--   tables   per cell: its word's number and its place in the word; per word:
--            letters, which word of that length (a hash of band, first cell
--            and a slow clock, so words change at Speed), mean colour
--   type     per pixel: cell -> word -> letter (four lists of eight words for
--            every length 1 .. 12 in one ROM, or digits / made-up syllables
--            from a hash) -> letter shape (62 glyphs, 16 x 32, one bit),
--            scaled by a column and a row accumulator
--   colour   the word's colour x a gain + an offset that depend on what the
--            pixel is (tile, letter, a light word's tile and letter), then the
--            picture's own colour or a two-ink palette by brightness;
--            [1 2 1] on Y, U and V, blanked outside a generated avid
--            (parity-locked start)
--
-- Latency: 28 clocks in every mode. processing_delay_clks = 28.
--
-- Register map:
--   registers_in(0)    K1 Type     letter size
--   registers_in(1)    K2 Tile     how strongly the tile behind a word shows
--   registers_in(2)    K3 Words    English / colours / video / numbers / nonsense
--   registers_in(3)    K4 Speed    how often words change
--   registers_in(4)    K5 Palette  natural / vivid / newsprint / terminal / amber / blueprint / neon / sepia
--   registers_in(5)    K6 Video    camera strength
--   registers_in(6)(0) S7  Case    First Capital / Capitals
--   registers_in(6)(1) S8  Paper   Dark / Light
--   registers_in(6)(2) S9  Lean    Upright / Italic
--   registers_in(6)(3) S10 Type    Printed / Cut Out
--   registers_in(6)(4) S11 Source  Video / Osc
--   registers_in(7)    P12 Run     how much the colour may change before a word ends
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture wordrun of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 28;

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

    -- a held knob follows once it is 4 or more counts away
    function f_move(k, h : unsigned(9 downto 0)) return boolean is
        variable d : signed(10 downto 0);
    begin
        d := signed(resize(k, 11)) - signed(resize(h, 11));
        return not (d(10 downto 2) = "000000000" or d(10 downto 2) = "111111111");
    end function;

    -- a glide: g += (k - g) / 8, g in eighths of a count
    function f_glide(k : unsigned(9 downto 0); g : unsigned(12 downto 0)) return unsigned is
        variable d : signed(13 downto 0);
        variable s : signed(13 downto 0);
    begin
        d := signed('0' & k & "000") - signed('0' & g);
        s := signed('0' & g) + shift_right(d, 3);
        return unsigned(s(12 downto 0));
    end function;

    function f_vstep_y(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(1138, 12);  -- 480i
            when 4          => return to_unsigned(576, 12);   -- 480p
            when 8          => return to_unsigned(960, 12);   -- 576i
            when 12         => return to_unsigned(480, 12);   -- 576p
            when 5 | 6 | 14 => return to_unsigned(384, 12);   -- 720p
            when 1 | 2 | 10 => return to_unsigned(512, 12);   -- 1080i
            when others     => return to_unsigned(256, 12);   -- 1080p
        end case;
    end function;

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

    -- x squared as a lookup (a multiplier of x by x gives adders with both inputs on one net, which
    -- the stock router cannot route)
    function f_sqt(x : unsigned) return unsigned is
        variable v : unsigned(2 * x'length - 1 downto 0) := (others => '0');
    begin
        for i in 0 to 2 ** x'length - 1 loop
            if to_integer(x) = i then
                v := to_unsigned(i * i, 2 * x'length);
            end if;
        end loop;
        return v;
    end function;

    -- where the words of L letters start in a list: L (L - 1) / 2
    function f_start(n : unsigned(3 downto 0)) return unsigned is
    begin
        case to_integer(n) is
            when 2      => return to_unsigned(1, 7);
            when 3      => return to_unsigned(3, 7);
            when 4      => return to_unsigned(6, 7);
            when 5      => return to_unsigned(10, 7);
            when 6      => return to_unsigned(15, 7);
            when 7      => return to_unsigned(21, 7);
            when 8      => return to_unsigned(28, 7);
            when 9      => return to_unsigned(36, 7);
            when 10     => return to_unsigned(45, 7);
            when 11     => return to_unsigned(55, 7);
            when 12     => return to_unsigned(66, 7);
            when others => return to_unsigned(0, 7);
        end case;
    end function;

    ---------------------------------------------------------------------------
    -- Tables
    --   C_FONT  letter shapes
    --   C_WORD  word lists
    --   C_Q     8192 / n
    --   C_PAL   the palettes
    ---------------------------------------------------------------------------
    -- letter shapes: glyph (6) & row (5), sixteen columns a word, the left column first
    type t_font is array (0 to 2047) of std_logic_vector(15 downto 0);
    constant C_FONT : t_font := (
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"07C0", x"07C0",
        x"0FC0", x"0EE0", x"0EE0", x"0EE0", x"1EF0", x"1EF0", x"1C70", x"1C70",
        x"3C78", x"3FF8", x"3FF8", x"7FFC", x"783C", x"783C", x"701C", x"F01E",
        x"F01E", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"3FE0", x"3FF8",
        x"3FFC", x"3C3C", x"3C3C", x"3C3C", x"3C3C", x"3FF8", x"3FE0", x"3FF8",
        x"3C3C", x"3C1E", x"3C1E", x"3C1E", x"3C1E", x"3C3E", x"3FFC", x"3FFC",
        x"3FF0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"01F8", x"07FC",
        x"0FFC", x"1F0C", x"1E04", x"3E00", x"3C00", x"3C00", x"3C00", x"3C00",
        x"3C00", x"3C00", x"3C00", x"3E00", x"1E04", x"1F0C", x"0FFC", x"07FC",
        x"01F8", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"3FC0", x"3FF0",
        x"3FF8", x"3C7C", x"3C3C", x"3C3E", x"3C1E", x"3C1E", x"3C1E", x"3C1E",
        x"3C1E", x"3C1E", x"3C1E", x"3C1E", x"3C3C", x"3C7C", x"3FF8", x"3FF0",
        x"3FC0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"3FFC", x"3FFC",
        x"3FFC", x"3C00", x"3C00", x"3C00", x"3C00", x"3FF8", x"3FF8", x"3FF8",
        x"3C00", x"3C00", x"3C00", x"3C00", x"3C00", x"3C00", x"3FFC", x"3FFC",
        x"3FFC", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"3FFC", x"3FFC",
        x"3FFC", x"3C00", x"3C00", x"3C00", x"3C00", x"3FF8", x"3FF8", x"3FF8",
        x"3C00", x"3C00", x"3C00", x"3C00", x"3C00", x"3C00", x"3C00", x"3C00",
        x"3C00", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"01F8", x"07FC",
        x"0FFC", x"1F0C", x"1E00", x"3E00", x"3C00", x"3C00", x"3C00", x"3C7E",
        x"3C7E", x"3C7E", x"3C0E", x"3E0E", x"1E0E", x"1F0E", x"0FFE", x"07FE",
        x"01F8", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"3C3C", x"3C3C",
        x"3C3C", x"3C3C", x"3C3C", x"3C3C", x"3C3C", x"3FFC", x"3FFC", x"3FFC",
        x"3C3C", x"3C3C", x"3C3C", x"3C3C", x"3C3C", x"3C3C", x"3C3C", x"3C3C",
        x"3C3C", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"3FFC", x"3FFC",
        x"3FFC", x"03C0", x"03C0", x"03C0", x"03C0", x"03C0", x"03C0", x"03C0",
        x"03C0", x"03C0", x"03C0", x"03C0", x"03C0", x"03C0", x"3FFC", x"3FFC",
        x"3FFC", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0FF8", x"0FF8",
        x"0FF8", x"0078", x"0078", x"0078", x"0078", x"0078", x"0078", x"0078",
        x"0078", x"0078", x"0078", x"0078", x"4078", x"60F8", x"7FF0", x"7FF0",
        x"1FC0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"3C1F", x"3C1E",
        x"3C3C", x"3C78", x"3CF8", x"3CF0", x"3DE0", x"3FC0", x"3FE0", x"3FE0",
        x"3FF0", x"3EF0", x"3C78", x"3C78", x"3C3C", x"3C3C", x"3C1E", x"3C1F",
        x"3C0F", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"1E00", x"1E00",
        x"1E00", x"1E00", x"1E00", x"1E00", x"1E00", x"1E00", x"1E00", x"1E00",
        x"1E00", x"1E00", x"1E00", x"1E00", x"1E00", x"1E00", x"1FFE", x"1FFE",
        x"1FFE", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"783C", x"7C7C",
        x"7C7C", x"7C7C", x"7C7C", x"7EFC", x"76DC", x"76DC", x"77DC", x"77DC",
        x"739C", x"739C", x"701C", x"701C", x"701C", x"701C", x"701C", x"701C",
        x"701C", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"3E3C", x"3E3C",
        x"3E3C", x"3E3C", x"3F3C", x"3F3C", x"3F3C", x"3FBC", x"3DBC", x"3DBC",
        x"3DBC", x"3DFC", x"3CFC", x"3CFC", x"3CFC", x"3C7C", x"3C7C", x"3C7C",
        x"3C7C", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"07C0", x"1FF0",
        x"1FF0", x"3C78", x"3C78", x"783C", x"783C", x"783C", x"783C", x"783C",
        x"783C", x"783C", x"783C", x"783C", x"3C78", x"3C78", x"1FF0", x"1FF0",
        x"07C0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"3FE0", x"3FF0",
        x"3FF8", x"3C7C", x"3C3C", x"3C3C", x"3C3C", x"3C3C", x"3C7C", x"3FF8",
        x"3FF8", x"3FE0", x"3C00", x"3C00", x"3C00", x"3C00", x"3C00", x"3C00",
        x"3C00", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"07C0", x"1FF0",
        x"1FF0", x"3C78", x"3C78", x"783C", x"783C", x"783C", x"783C", x"783C",
        x"783C", x"783C", x"783C", x"783C", x"3C78", x"3C78", x"1FF0", x"1FF0",
        x"07E0", x"00F0", x"0078", x"0020", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"3FE0", x"3FF8",
        x"3FF8", x"3C7C", x"3C3C", x"3C3C", x"3C3C", x"3C7C", x"3FF8", x"3FE0",
        x"3FF0", x"3CF0", x"3C78", x"3C78", x"3C3C", x"3C3C", x"3C1E", x"3C1E",
        x"3C0F", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"07F0", x"0FF8",
        x"1FF8", x"3E18", x"3C08", x"3C00", x"3E00", x"3F80", x"1FE0", x"0FF0",
        x"03F8", x"007C", x"003C", x"003C", x"203C", x"387C", x"3FF8", x"3FF8",
        x"0FE0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"7FFE", x"7FFE",
        x"7FFE", x"03C0", x"03C0", x"03C0", x"03C0", x"03C0", x"03C0", x"03C0",
        x"03C0", x"03C0", x"03C0", x"03C0", x"03C0", x"03C0", x"03C0", x"03C0",
        x"03C0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"3C3C", x"3C3C",
        x"3C3C", x"3C3C", x"3C3C", x"3C3C", x"3C3C", x"3C3C", x"3C3C", x"3C3C",
        x"3C3C", x"3C3C", x"3C3C", x"3C3C", x"3C3C", x"3E7C", x"1FF8", x"0FF0",
        x"07E0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"781E", x"781E",
        x"381C", x"383C", x"3C3C", x"3C3C", x"1C38", x"1C38", x"1E78", x"1E78",
        x"1E78", x"0E70", x"0E70", x"0FF0", x"0FF0", x"07E0", x"07E0", x"07E0",
        x"07E0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"E007", x"E007",
        x"F00F", x"F00F", x"700E", x"73CE", x"73CE", x"73CE", x"73CE", x"73EE",
        x"77EE", x"776E", x"3E6E", x"3E6C", x"3E7C", x"3E7C", x"3C3C", x"3C3C",
        x"3C3C", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"F01E", x"783C",
        x"783C", x"3C78", x"1EF0", x"1EF0", x"0FE0", x"0FE0", x"07C0", x"07C0",
        x"07C0", x"0FE0", x"0FE0", x"1EF0", x"1C70", x"3C78", x"783C", x"783C",
        x"F01E", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"F00F", x"781E",
        x"781E", x"3C3C", x"3C3C", x"1E78", x"1E78", x"0FF0", x"0FF0", x"07E0",
        x"07E0", x"03C0", x"03C0", x"03C0", x"03C0", x"03C0", x"03C0", x"03C0",
        x"03C0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"3FFE", x"3FFE",
        x"3FFE", x"003E", x"003C", x"0078", x"00F8", x"00F0", x"01E0", x"03E0",
        x"03C0", x"0780", x"0F80", x"0F00", x"1E00", x"3C00", x"3FFE", x"3FFE",
        x"3FFE", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0FE0", x"3FF8", x"3FF8", x"303C", x"003C",
        x"0FFC", x"3FFC", x"7FFC", x"7C3C", x"783C", x"787C", x"7FFC", x"3FBC",
        x"1F3C", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"3C00", x"3C00", x"3C00",
        x"3C00", x"3C00", x"3C00", x"3CF0", x"3DF8", x"3FFC", x"3E3C", x"3C1E",
        x"3C1E", x"3C1E", x"3C1E", x"3C1E", x"3C1E", x"3E3C", x"3FFC", x"3DF8",
        x"3CF0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"03F0", x"0FF8", x"1FF8", x"1F08", x"3E00",
        x"3C00", x"3C00", x"3C00", x"3C00", x"3E00", x"1F08", x"1FF8", x"0FF8",
        x"03F0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"003C", x"003C", x"003C",
        x"003C", x"003C", x"003C", x"0F3C", x"1FBC", x"3FFC", x"7C7C", x"783C",
        x"783C", x"783C", x"783C", x"783C", x"783C", x"7C7C", x"3FFC", x"1FBC",
        x"0F3C", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"07C0", x"1FF0", x"3FF8", x"3C78", x"783C",
        x"783C", x"7FFC", x"7FFC", x"7FFC", x"7800", x"3C08", x"3FF8", x"1FF8",
        x"07F0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"00FC", x"01FC", x"03FC",
        x"03C0", x"03C0", x"03C0", x"1FFC", x"1FFC", x"1FFC", x"03C0", x"03C0",
        x"03C0", x"03C0", x"03C0", x"03C0", x"03C0", x"03C0", x"03C0", x"03C0",
        x"03C0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0F3C", x"1FFC", x"3FFC", x"3C7C", x"787C",
        x"783C", x"783C", x"783C", x"783C", x"783C", x"7C7C", x"3FFC", x"1FFC",
        x"0FBC", x"003C", x"207C", x"3FF8", x"3FF0", x"1FE0", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"3C00", x"3C00", x"3C00",
        x"3C00", x"3C00", x"3C00", x"3DE0", x"3FF0", x"3FF8", x"3E78", x"3C78",
        x"3C78", x"3C78", x"3C78", x"3C78", x"3C78", x"3C78", x"3C78", x"3C78",
        x"3C78", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"03C0", x"03C0", x"03C0", x"03C0",
        x"0000", x"0000", x"0000", x"3FC0", x"3FC0", x"3FC0", x"03C0", x"03C0",
        x"03C0", x"03C0", x"03C0", x"03C0", x"03C0", x"03C0", x"7FFE", x"7FFE",
        x"7FFE", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"01E0", x"01E0", x"01E0", x"01E0",
        x"0000", x"0000", x"0000", x"1FE0", x"1FE0", x"1FE0", x"01E0", x"01E0",
        x"01E0", x"01E0", x"01E0", x"01E0", x"01E0", x"01E0", x"01E0", x"01E0",
        x"01E0", x"01E0", x"03E0", x"3FC0", x"3FC0", x"3F00", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"3C00", x"3C00", x"3C00",
        x"3C00", x"3C00", x"3C00", x"3C3C", x"3C78", x"3CF0", x"3DE0", x"3FC0",
        x"3FC0", x"3FC0", x"3FE0", x"3CF0", x"3CF0", x"3C78", x"3C78", x"3C3C",
        x"3C1E", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"7F80", x"7F80", x"7F80",
        x"0780", x"0780", x"0780", x"0780", x"0780", x"0780", x"0780", x"0780",
        x"0780", x"0780", x"0780", x"0780", x"0780", x"07C0", x"03FC", x"03FC",
        x"01FC", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"7778", x"7F78", x"7FFC", x"739C", x"739C",
        x"739C", x"739C", x"739C", x"739C", x"739C", x"739C", x"739C", x"739C",
        x"739C", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"3DE0", x"3FF0", x"3FF8", x"3E78", x"3C78",
        x"3C78", x"3C78", x"3C78", x"3C78", x"3C78", x"3C78", x"3C78", x"3C78",
        x"3C78", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"07C0", x"1FF0", x"3FF8", x"3C78", x"783C",
        x"783C", x"783C", x"783C", x"783C", x"783C", x"3C78", x"3FF8", x"1FF0",
        x"07C0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"3CF0", x"3DF8", x"3FFC", x"3E3C", x"3C1E",
        x"3C1E", x"3C1E", x"3C1E", x"3C1E", x"3C1E", x"3E3C", x"3FFC", x"3DF8",
        x"3CF0", x"3C00", x"3C00", x"3C00", x"3C00", x"3C00", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0F3C", x"1FBC", x"3FFC", x"7C7C", x"783C",
        x"783C", x"783C", x"783C", x"783C", x"783C", x"7C7C", x"3FFC", x"1FBC",
        x"0F3C", x"003C", x"003C", x"003C", x"003C", x"003C", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0F3C", x"0F7E", x"0FFE", x"0FC2", x"0F80",
        x"0F00", x"0F00", x"0F00", x"0F00", x"0F00", x"0F00", x"0F00", x"0F00",
        x"0F00", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0FE0", x"1FF0", x"3FF0", x"3C10", x"3C00",
        x"3F80", x"1FF0", x"0FF0", x"00F8", x"0078", x"2078", x"3FF8", x"3FF0",
        x"0FE0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0780",
        x"0780", x"0780", x"0780", x"7FFC", x"7FFC", x"7FFC", x"0780", x"0780",
        x"0780", x"0780", x"0780", x"0780", x"0780", x"0780", x"07FC", x"03FC",
        x"01FC", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"3C78", x"3C78", x"3C78", x"3C78", x"3C78",
        x"3C78", x"3C78", x"3C78", x"3C78", x"3C78", x"3CF8", x"3FF8", x"1FF8",
        x"0F78", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"781E", x"781E", x"3C3C", x"3C3C", x"3C3C",
        x"1C38", x"1E78", x"1E78", x"0E70", x"0FF0", x"0FF0", x"07E0", x"07E0",
        x"07E0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"E007", x"E007", x"F00F", x"700E", x"73CE",
        x"73CE", x"73CE", x"73CE", x"3FFC", x"3E7C", x"3E7C", x"3E7C", x"3E7C",
        x"1C38", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"7C3E", x"3C3C", x"1E78", x"0FF0", x"0FF0",
        x"07E0", x"03C0", x"07E0", x"07E0", x"0FF0", x"1E78", x"1E78", x"3C3C",
        x"7C3E", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"781E", x"381C", x"3C3C", x"3C3C", x"1E38",
        x"1E78", x"0E78", x"0FF0", x"0FF0", x"07E0", x"07E0", x"03E0", x"03C0",
        x"03C0", x"0380", x"0780", x"3F80", x"3F00", x"3E00", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"3FFC", x"3FFC", x"3FFC", x"0078", x"00F0",
        x"01F0", x"03E0", x"07C0", x"0F80", x"0F00", x"1E00", x"3FFC", x"3FFC",
        x"3FFC", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"03E0", x"0FF8",
        x"0FF8", x"1E3C", x"1E3C", x"3C1E", x"3C1E", x"3C1E", x"3DDE", x"3DDE",
        x"3DDE", x"3C1E", x"3C1E", x"3C1E", x"1E3C", x"1E3C", x"0FF8", x"0FF8",
        x"03E0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"07E0", x"1FE0",
        x"1FE0", x"19E0", x"01E0", x"01E0", x"01E0", x"01E0", x"01E0", x"01E0",
        x"01E0", x"01E0", x"01E0", x"01E0", x"01E0", x"01E0", x"1FFE", x"1FFE",
        x"1FFE", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0FE0", x"3FF8",
        x"3FFC", x"303E", x"001E", x"001E", x"001E", x"003C", x"0038", x"0078",
        x"00F0", x"01E0", x"03C0", x"0780", x"0F00", x"1E00", x"3FFE", x"3FFE",
        x"3FFE", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"07F0", x"1FFC",
        x"1FFC", x"183E", x"001E", x"001E", x"003C", x"07F8", x"07E0", x"07F8",
        x"003C", x"001E", x"001E", x"001E", x"001E", x"303E", x"3FFC", x"3FF8",
        x"0FE0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0078", x"00F8",
        x"00F8", x"01F8", x"03F8", x"03F8", x"0778", x"0E78", x"0E78", x"1C78",
        x"1C78", x"3878", x"3FFE", x"3FFE", x"3FFE", x"0078", x"0078", x"0078",
        x"0078", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"1FFC", x"1FFC",
        x"1FFC", x"1E00", x"1E00", x"1E00", x"1E00", x"1FF0", x"1FF8", x"1FFC",
        x"107E", x"001E", x"001E", x"001E", x"001E", x"207C", x"3FFC", x"3FF8",
        x"0FE0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"01F8", x"07FC",
        x"0FFC", x"1F04", x"1E00", x"3C00", x"3DF0", x"3FF8", x"3FFC", x"3E3E",
        x"3C1E", x"3C1E", x"3C1E", x"3C1E", x"1C1E", x"1E3C", x"1FFC", x"0FF8",
        x"03F0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"3FFE", x"3FFE",
        x"3FFE", x"003E", x"003C", x"003C", x"0078", x"0078", x"00F8", x"00F0",
        x"01F0", x"01E0", x"01E0", x"03E0", x"03C0", x"07C0", x"0780", x"0780",
        x"0F80", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"07F0", x"0FF8",
        x"1FFC", x"3E3E", x"3C1E", x"3C1E", x"3C1E", x"1E3C", x"0FF8", x"03E0",
        x"0FF8", x"1E3C", x"3C1E", x"3C1E", x"3C1E", x"3E3E", x"1FFC", x"0FF8",
        x"07F0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"07E0", x"0FF8",
        x"1FFC", x"1E3C", x"3C1C", x"3C1E", x"3C1E", x"3C1E", x"3C1E", x"3E3E",
        x"1FFE", x"1FFE", x"07DE", x"001E", x"003C", x"107C", x"1FF8", x"1FF0",
        x"0FC0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000");
    -- words: list (2) & word (3) & place (7; a word of L letters starts at L (L - 1) / 2); a letter 0 .. 25
    type t_word is array (0 to 4095) of std_logic_vector(7 downto 0);
    constant C_WORD : t_word := (
        x"00", x"00", x"13", x"13", x"07", x"04", x"13", x"08", x"0C", x"04", x"0B", x"08", x"06", x"07", x"13", x"16",
        x"08", x"0D", x"03", x"0E", x"16", x"0F", x"08", x"02", x"13", x"14", x"11", x"04", x"03", x"00", x"18", x"0B",
        x"08", x"06", x"07", x"13", x"00", x"05", x"13", x"04", x"11", x"0D", x"0E", x"0E", x"0D", x"01", x"00", x"02",
        x"0A", x"06", x"11", x"0E", x"14", x"0D", x"03", x"0F", x"07", x"0E", x"13", x"0E", x"06", x"11", x"00", x"0F",
        x"07", x"18", x"08", x"0B", x"0B", x"14", x"0C", x"08", x"0D", x"00", x"13", x"08", x"0E", x"0D", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"08", x"08", x"12", x"00", x"0D", x"03", x"0B", x"00", x"0C", x"0F", x"07", x"0E", x"14", x"12", x"04", x"12",
        x"07", x"00", x"03", x"0E", x"16", x"0C", x"0E", x"11", x"0D", x"08", x"0D", x"06", x"03", x"08", x"12", x"13",
        x"00", x"0D", x"02", x"04", x"0B", x"00", x"0D", x"03", x"12", x"02", x"00", x"0F", x"04", x"11", x"04", x"05",
        x"0B", x"04", x"02", x"13", x"08", x"0E", x"0D", x"13", x"04", x"0C", x"0F", x"04", x"11", x"00", x"13", x"14",
        x"11", x"04", x"0F", x"07", x"0E", x"13", x"0E", x"06", x"11", x"00", x"0F", x"07", x"08", x"02", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"0E", x"16", x"04", x"18", x"0E", x"14", x"03", x"0E", x"0E", x"11", x"15", x"0E", x"08", x"02", x"04", x"06",
        x"00", x"11", x"03", x"04", x"0D", x"04", x"15", x"04", x"0D", x"08", x"0D", x"06", x"0C", x"0E", x"14", x"0D",
        x"13", x"00", x"08", x"0D", x"13", x"04", x"0B", x"04", x"0F", x"07", x"0E", x"0D", x"04", x"13", x"04", x"0B",
        x"04", x"15", x"08", x"12", x"08", x"0E", x"0D", x"0E", x"01", x"12", x"04", x"11", x"15", x"00", x"13", x"08",
        x"0E", x"0D", x"02", x"0E", x"0D", x"15", x"04", x"11", x"12", x"00", x"13", x"08", x"0E", x"0D", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"14", x"13", x"0E", x"12", x"14", x"0D", x"16", x"00", x"0B", x"0B", x"0F", x"00", x"0F", x"04", x"11", x"0C",
        x"08", x"11", x"11", x"0E", x"11", x"0E", x"14", x"13", x"0B", x"08", x"0D", x"04", x"0F", x"0E", x"11", x"13",
        x"11", x"00", x"08", x"13", x"16", x"00", x"0B", x"0B", x"0F", x"00", x"0F", x"04", x"11", x"04", x"15", x"04",
        x"11", x"18", x"13", x"07", x"08", x"0D", x"06", x"13", x"11", x"00", x"0D", x"12", x"0B", x"00", x"13", x"08",
        x"0E", x"0D", x"00", x"11", x"02", x"07", x"08", x"13", x"04", x"02", x"13", x"14", x"11", x"04", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"04", x"08", x"0D", x"12", x"0A", x"18", x"07", x"00", x"0D", x"03", x"06", x"0B", x"00", x"12", x"12", x"12",
        x"08", x"0B", x"15", x"04", x"11", x"12", x"14", x"11", x"05", x"00", x"02", x"04", x"12", x"04", x"0D", x"13",
        x"04", x"0D", x"02", x"04", x"05", x"14", x"11", x"0D", x"08", x"13", x"14", x"11", x"04", x"08", x"0C", x"0F",
        x"11", x"04", x"12", x"12", x"08", x"0E", x"0D", x"02", x"00", x"0D", x"03", x"0B", x"04", x"0B", x"08", x"06",
        x"07", x"13", x"0A", x"00", x"0B", x"04", x"08", x"03", x"0E", x"12", x"02", x"0E", x"0F", x"04", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"18", x"0E", x"0D", x"00", x"08", x"11", x"05", x"00", x"02", x"04", x"12", x"13", x"0E", x"0D", x"04", x"12",
        x"08", x"06", x"0D", x"00", x"0B", x"0F", x"00", x"13", x"13", x"04", x"11", x"0D", x"12", x"14", x"0D", x"0B",
        x"08", x"06", x"07", x"13", x"18", x"04", x"12", x"13", x"04", x"11", x"03", x"00", x"18", x"0F", x"07", x"0E",
        x"13", x"0E", x"06", x"11", x"00", x"0F", x"07", x"08", x"0C", x"00", x"06", x"08", x"0D", x"00", x"13", x"08",
        x"0E", x"0D", x"08", x"0D", x"13", x"11", x"0E", x"03", x"14", x"02", x"13", x"08", x"0E", x"0D", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"17", x"14", x"0F", x"12", x"04", x"00", x"11", x"00", x"08", x"0D", x"0D", x"08", x"06", x"07", x"13", x"0C",
        x"0E", x"0C", x"04", x"0D", x"13", x"12", x"08", x"0B", x"04", x"0D", x"02", x"04", x"0C", x"08", x"03", x"0D",
        x"08", x"06", x"07", x"13", x"12", x"0E", x"0C", x"04", x"13", x"08", x"0C", x"04", x"12", x"0B", x"08", x"06",
        x"07", x"13", x"07", x"0E", x"14", x"12", x"04", x"0F", x"04", x"11", x"12", x"0F", x"04", x"02", x"13", x"08",
        x"15", x"04", x"0D", x"04", x"08", x"06", x"07", x"01", x"0E", x"11", x"07", x"0E", x"0E", x"03", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"12", x"08", x"13", x"03", x"00", x"18", x"16", x"08", x"0D", x"03", x"16", x"00", x"13", x"04", x"11", x"12",
        x"13", x"11", x"04", x"04", x"13", x"0A", x"08", x"13", x"02", x"07", x"04", x"0D", x"05", x"0E", x"0E", x"13",
        x"12", x"13", x"04", x"0F", x"0B", x"00", x"0C", x"0F", x"0B", x"08", x"06", x"07", x"13", x"00", x"13", x"0C",
        x"0E", x"12", x"0F", x"07", x"04", x"11", x"04", x"02", x"0E", x"14", x"0D", x"13", x"11", x"18", x"12", x"08",
        x"03", x"04", x"13", x"11", x"00", x"0D", x"12", x"0F", x"00", x"11", x"04", x"0D", x"02", x"18", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"0E", x"05", x"0E", x"0D", x"04", x"01", x"0B", x"14", x"04", x"10", x"14", x"08", x"04", x"13", x"01",
        x"11", x"08", x"06", x"07", x"13", x"01", x"04", x"13", x"16", x"04", x"04", x"0D", x"13", x"0E", x"06", x"04",
        x"13", x"07", x"04", x"11", x"12", x"0E", x"0C", x"04", x"16", x"07", x"04", x"11", x"04", x"02", x"0E", x"0C",
        x"0F", x"0B", x"04", x"13", x"04", x"0B", x"18", x"08", x"0C", x"0C", x"04", x"03", x"08", x"00", x"13", x"04",
        x"0B", x"18", x"14", x"0D", x"04", x"17", x"0F", x"04", x"02", x"13", x"04", x"03", x"0B", x"18", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"08", x"00", x"12", x"13", x"16", x"0E", x"03", x"00", x"11", x"0A", x"12", x"13", x"08", x"0B", x"0B", x"01",
        x"04", x"07", x"08", x"0D", x"03", x"0E", x"14", x"13", x"12", x"08", x"03", x"04", x"00", x"0D", x"18", x"13",
        x"07", x"08", x"0D", x"06", x"03", x"08", x"05", x"05", x"04", x"11", x"04", x"0D", x"13", x"14", x"0D", x"03",
        x"04", x"11", x"0D", x"04", x"00", x"13", x"07", x"03", x"08", x"05", x"05", x"04", x"11", x"04", x"0D", x"13",
        x"0B", x"18", x"0D", x"04", x"15", x"04", x"11", x"13", x"07", x"04", x"0B", x"04", x"12", x"12", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"0E", x"01", x"04", x"11", x"04", x"03", x"12", x"0E", x"05", x"13", x"00", x"01", x"0E", x"15", x"04", x"01",
        x"04", x"12", x"08", x"03", x"04", x"13", x"07", x"11", x"0E", x"14", x"06", x"07", x"16", x"07", x"04", x"11",
        x"04", x"15", x"04", x"11", x"01", x"04", x"00", x"14", x"13", x"08", x"05", x"14", x"0B", x"13", x"07", x"11",
        x"0E", x"14", x"06", x"07", x"0E", x"14", x"13", x"02", x"0E", x"0C", x"05", x"0E", x"11", x"13", x"00", x"01",
        x"0B", x"04", x"0E", x"02", x"02", x"00", x"12", x"08", x"0E", x"0D", x"00", x"0B", x"0B", x"18", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"0C", x"01", x"18", x"01", x"08", x"06", x"16", x"00", x"11", x"0C", x"14", x"0D", x"03", x"04", x"11", x"00",
        x"02", x"11", x"0E", x"12", x"12", x"0D", x"0E", x"13", x"07", x"08", x"0D", x"06", x"0E", x"15", x"04", x"11",
        x"07", x"04", x"00", x"03", x"16", x"0E", x"0D", x"03", x"04", x"11", x"05", x"14", x"0B", x"11", x"04", x"0C",
        x"04", x"0C", x"01", x"04", x"11", x"04", x"03", x"03", x"08", x"12", x"00", x"0F", x"0F", x"04", x"00", x"11",
        x"04", x"03", x"0F", x"00", x"11", x"13", x"08", x"02", x"14", x"0B", x"00", x"11", x"0B", x"18", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"0D", x"07", x"04", x"0E", x"0B", x"03", x"12", x"0B", x"0E", x"16", x"01", x"04", x"0B", x"0E", x"16", x"00",
        x"11", x"0E", x"14", x"0D", x"03", x"12", x"0E", x"0C", x"04", x"0E", x"0D", x"04", x"01", x"00", x"02", x"0A",
        x"16", x"00", x"11", x"03", x"08", x"0D", x"15", x"08", x"12", x"08", x"01", x"0B", x"04", x"12", x"14", x"11",
        x"11", x"0E", x"14", x"0D", x"03", x"04", x"03", x"08", x"0D", x"13", x"04", x"11", x"04", x"12", x"13", x"08",
        x"0D", x"06", x"12", x"14", x"11", x"11", x"0E", x"14", x"0D", x"03", x"08", x"0D", x"06", x"12", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"13", x"0C", x"04", x"0D", x"04", x"16", x"0D", x"04", x"00", x"11", x"00", x"05", x"13", x"04", x"11", x"00",
        x"0B", x"0C", x"0E", x"12", x"13", x"05", x"0E", x"11", x"16", x"00", x"11", x"03", x"12", x"13", x"00", x"0D",
        x"03", x"08", x"0D", x"06", x"05", x"0E", x"0B", x"0B", x"0E", x"16", x"08", x"0D", x"06", x"04", x"15", x"04",
        x"0D", x"13", x"14", x"00", x"0B", x"0B", x"18", x"00", x"0F", x"0F", x"11", x"0E", x"00", x"02", x"07", x"08",
        x"0D", x"06", x"03", x"08", x"12", x"00", x"0F", x"0F", x"04", x"00", x"11", x"08", x"0D", x"06", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"11", x"0C", x"18", x"0D", x"0E", x"16", x"00", x"16", x"00", x"18", x"00", x"06", x"00", x"08", x"0D", x"00",
        x"0B", x"16", x"00", x"18", x"12", x"16", x"00", x"08", x"13", x"08", x"0D", x"06", x"16", x"00", x"13", x"02",
        x"07", x"08", x"0D", x"06", x"11", x"04", x"13", x"14", x"11", x"0D", x"08", x"0D", x"06", x"04", x"12", x"0F",
        x"04", x"02", x"08", x"00", x"0B", x"0B", x"18", x"0E", x"14", x"13", x"12", x"13", x"00", x"0D", x"03", x"08",
        x"0D", x"06", x"12", x"14", x"02", x"02", x"04", x"12", x"12", x"05", x"14", x"0B", x"0B", x"18", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"0A", x"0D", x"0E", x"05", x"00", x"11", x"0E", x"0F", x"04", x"0D", x"0D", x"04", x"15", x"04", x"11", x"02",
        x"0B", x"0E", x"12", x"04", x"11", x"00", x"0B", x"11", x"04", x"00", x"03", x"18", x"12", x"0B", x"04", x"04",
        x"0F", x"08", x"0D", x"06", x"01", x"04", x"06", x"08", x"0D", x"0D", x"08", x"0D", x"06", x"04", x"15", x"04",
        x"11", x"18", x"16", x"07", x"04", x"11", x"04", x"14", x"0D", x"03", x"04", x"11", x"06", x"11", x"0E", x"14",
        x"0D", x"03", x"08", x"0D", x"02", x"11", x"04", x"00", x"12", x"08", x"0D", x"06", x"0B", x"18", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"11", x"0E", x"11", x"11", x"04", x"03", x"01", x"0B", x"14", x"04", x"06", x"11", x"04", x"04", x"0D", x"18",
        x"04", x"0B", x"0B", x"0E", x"16", x"02", x"11", x"08", x"0C", x"12", x"0E", x"0D", x"0B", x"00", x"15", x"04",
        x"0D", x"03", x"04", x"11", x"13", x"14", x"11", x"10", x"14", x"0E", x"08", x"12", x"04", x"00", x"10", x"14",
        x"00", x"0C", x"00", x"11", x"08", x"0D", x"04", x"14", x"0B", x"13", x"11", x"00", x"0C", x"00", x"11", x"08",
        x"0D", x"04", x"0C", x"08", x"03", x"0D", x"08", x"06", x"07", x"13", x"01", x"0B", x"14", x"04", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"06", x"07", x"08", x"13", x"00", x"0D", x"0F", x"08", x"0D", x"0A", x"01", x"0B", x"00", x"02", x"0A", x"0E",
        x"11", x"00", x"0D", x"06", x"04", x"12", x"02", x"00", x"11", x"0B", x"04", x"13", x"01", x"14", x"11", x"06",
        x"14", x"0D", x"03", x"18", x"15", x"04", x"11", x"0C", x"08", x"0B", x"08", x"0E", x"0D", x"02", x"07", x"00",
        x"11", x"13", x"11", x"04", x"14", x"12", x"04", x"14", x"0B", x"13", x"11", x"00", x"15", x"08", x"0E", x"0B",
        x"04", x"13", x"04", x"0B", x"04", x"02", x"13", x"11", x"08", x"02", x"01", x"0B", x"14", x"04", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"01", x"0B", x"0E", x"12", x"0A", x"18", x"06", x"0E", x"0B", x"03", x"16", x"07", x"08", x"13", x"04", x"0F",
        x"14", x"11", x"0F", x"0B", x"04", x"0C", x"00", x"06", x"04", x"0D", x"13", x"00", x"02", x"07", x"00", x"11",
        x"02", x"0E", x"00", x"0B", x"13", x"00", x"0D", x"06", x"04", x"11", x"08", x"0D", x"04", x"13", x"04", x"11",
        x"11", x"00", x"02", x"0E", x"13", x"13", x"00", x"05", x"0E", x"11", x"04", x"12", x"13", x"06", x"11", x"04",
        x"04", x"0D", x"04", x"0C", x"04", x"11", x"00", x"0B", x"03", x"06", x"11", x"04", x"04", x"0D", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"02", x"0E", x"0D", x"09", x"04", x"13", x"06", x"11", x"04", x"18", x"00", x"0C", x"01", x"04", x"11", x"15",
        x"08", x"0E", x"0B", x"04", x"13", x"04", x"0C", x"04", x"11", x"00", x"0B", x"03", x"0C", x"00", x"07", x"0E",
        x"06", x"00", x"0D", x"18", x"02", x"07", x"0E", x"02", x"0E", x"0B", x"00", x"13", x"04", x"0F", x"04", x"11",
        x"08", x"16", x"08", x"0D", x"0A", x"0B", x"04", x"01", x"14", x"11", x"0D", x"13", x"12", x"08", x"04", x"0D",
        x"0D", x"00", x"06", x"0E", x"0B", x"03", x"04", x"0D", x"18", x"04", x"0B", x"0B", x"0E", x"16", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"0C", x"06", x"0E", x"00", x"12", x"07", x"09", x"00", x"03", x"04", x"02", x"0E", x"11", x"00", x"0B", x"12",
        x"08", x"0B", x"15", x"04", x"11", x"12", x"00", x"05", x"05", x"11", x"0E", x"0D", x"12", x"00", x"0F", x"0F",
        x"07", x"08", x"11", x"04", x"11", x"00", x"12", x"0F", x"01", x"04", x"11", x"11", x"18", x"02", x"0E", x"11",
        x"0D", x"05", x"0B", x"0E", x"16", x"04", x"11", x"01", x"0E", x"13", x"13", x"0B", x"04", x"06", x"11", x"04",
        x"04", x"0D", x"0F", x"11", x"14", x"12", x"12", x"08", x"00", x"0D", x"01", x"0B", x"14", x"04", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"18", x"0E", x"17", x"01", x"00", x"18", x"13", x"04", x"00", x"0B", x"08", x"15", x"0E", x"11", x"18", x"08",
        x"0D", x"03", x"08", x"06", x"0E", x"00", x"0F", x"11", x"08", x"02", x"0E", x"13", x"02", x"08", x"0D", x"0D",
        x"00", x"0C", x"0E", x"0D", x"00", x"14", x"01", x"04", x"11", x"06", x"08", x"0D", x"04", x"07", x"04", x"0B",
        x"08", x"0E", x"13", x"11", x"0E", x"0F", x"04", x"0B", x"04", x"0C", x"0E", x"0D", x"18", x"04", x"0B", x"0B",
        x"0E", x"16", x"02", x"04", x"11", x"14", x"0B", x"04", x"00", x"0D", x"01", x"0B", x"14", x"04", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"0A", x"01", x"08", x"03", x"14", x"0D", x"11", x"0E", x"12", x"04", x"0A", x"07", x"00", x"0A", x"08", x"02",
        x"07", x"04", x"11", x"11", x"18", x"0C", x"14", x"12", x"13", x"00", x"11", x"03", x"12", x"04", x"00", x"12",
        x"07", x"04", x"0B", x"0B", x"0F", x"08", x"12", x"13", x"00", x"02", x"07", x"08", x"0E", x"01", x"14", x"13",
        x"13", x"04", x"11", x"0C", x"08", x"0B", x"0A", x"11", x"0E", x"18", x"00", x"0B", x"0F", x"14", x"11", x"0F",
        x"0B", x"04", x"02", x"00", x"03", x"0C", x"08", x"14", x"0C", x"06", x"11", x"04", x"04", x"0D", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"16", x"08", x"0D", x"07", x"14", x"04", x"0F", x"0B", x"14", x"0C", x"0B", x"04", x"0C", x"0E", x"0D", x"02",
        x"0E", x"0F", x"0F", x"04", x"11", x"05", x"14", x"02", x"07", x"12", x"08", x"00", x"15", x"08", x"11", x"08",
        x"03", x"08", x"00", x"0D", x"02", x"07", x"00", x"0C", x"0F", x"00", x"06", x"0D", x"04", x"12", x"13", x"11",
        x"00", x"16", x"01", x"04", x"11", x"11", x"18", x"02", x"0E", x"01", x"00", x"0B", x"13", x"06", x"11", x"04",
        x"04", x"0D", x"0B", x"00", x"15", x"04", x"0D", x"03", x"04", x"11", x"0F", x"08", x"0D", x"0A", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"18", x"13", x"15", x"0F", x"00", x"0B", x"12", x"18", x"0D", x"02", x"15", x"08", x"03", x"04", x"0E", x"02",
        x"07", x"11", x"0E", x"0C", x"00", x"0C", x"0E", x"0D", x"08", x"13", x"0E", x"11", x"01", x"0B", x"00", x"0D",
        x"0A", x"08", x"0D", x"06", x"08", x"0D", x"13", x"04", x"11", x"0B", x"00", x"02", x"04", x"12", x"00", x"13",
        x"14", x"11", x"00", x"13", x"08", x"0E", x"0D", x"02", x"07", x"11", x"0E", x"0C", x"08", x"0D", x"00", x"0D",
        x"02", x"04", x"0E", x"12", x"02", x"08", x"0B", x"0B", x"0E", x"12", x"02", x"0E", x"0F", x"04", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"14", x"07", x"19", x"11", x"06", x"01", x"0B", x"14", x"0C", x"00", x"05", x"08", x"04", x"0B", x"03", x"11",
        x"00", x"12", x"13", x"04", x"11", x"04", x"0D", x"02", x"0E", x"03", x"04", x"11", x"05", x"04", x"04", x"03",
        x"01", x"00", x"02", x"0A", x"0B", x"14", x"0C", x"08", x"0D", x"00", x"0D", x"02", x"04", x"01", x"11", x"08",
        x"06", x"07", x"13", x"0D", x"04", x"12", x"12", x"15", x"04", x"02", x"13", x"0E", x"11", x"12", x"02", x"0E",
        x"0F", x"04", x"10", x"14", x"00", x"0D", x"13", x"08", x"19", x"00", x"13", x"08", x"0E", x"0D", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"15", x"03", x"02", x"18", x"14", x"15", x"0D", x"13", x"12", x"02", x"05", x"11", x"00", x"0C", x"04", x"12",
        x"08", x"06", x"0D", x"00", x"0B", x"03", x"04", x"02", x"0E", x"03", x"04", x"11", x"0A", x"04", x"18", x"05",
        x"11", x"00", x"0C", x"04", x"05", x"11", x"04", x"10", x"14", x"04", x"0D", x"02", x"18", x"11", x"04", x"12",
        x"0E", x"0B", x"14", x"13", x"08", x"0E", x"0D", x"0F", x"11", x"0E", x"06", x"11", x"04", x"12", x"12", x"08",
        x"15", x"04", x"03", x"04", x"0C", x"0E", x"03", x"14", x"0B", x"00", x"13", x"08", x"0E", x"0D", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"11", x"00", x"02", x"07", x"14", x"04", x"05", x"00", x"03", x"04", x"0F", x"08", x"17", x"04", x"0B", x"02",
        x"00", x"0C", x"04", x"11", x"00", x"02", x"07", x"00", x"0D", x"0D", x"04", x"0B", x"02", x"0E", x"0B", x"0E",
        x"11", x"01", x"00", x"11", x"01", x"11", x"0E", x"00", x"03", x"02", x"00", x"12", x"13", x"0E", x"12", x"02",
        x"08", x"0B", x"0B", x"00", x"13", x"0E", x"11", x"12", x"18", x"0D", x"13", x"07", x"04", x"12", x"08", x"19",
        x"04", x"11", x"13", x"11", x"00", x"0D", x"12", x"0C", x"08", x"12", x"12", x"08", x"0E", x"0D", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"06", x"03", x"01", x"0A", x"04", x"18", x"16", x"08", x"0F", x"04", x"01", x"14", x"11", x"12", x"13", x"12",
        x"13", x"11", x"0E", x"01", x"04", x"02", x"00", x"11", x"11", x"08", x"04", x"11", x"12", x"02", x"00", x"0D",
        x"0B", x"08", x"0D", x"04", x"0C", x"0E", x"03", x"14", x"0B", x"00", x"13", x"0E", x"11", x"07", x"0E", x"11",
        x"08", x"19", x"0E", x"0D", x"13", x"00", x"0B", x"13", x"11", x"00", x"0D", x"12", x"0C", x"08", x"13", x"13",
        x"04", x"11", x"0B", x"14", x"0C", x"08", x"0D", x"04", x"12", x"02", x"04", x"0D", x"02", x"04", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"01", x"0E", x"0D", x"0C", x"08", x"17", x"12", x"02", x"00", x"0D", x"0F", x"07", x"00", x"12", x"04", x"12",
        x"02", x"11", x"04", x"04", x"0D", x"03", x"11", x"0E", x"0F", x"0E", x"14", x"13", x"0F", x"07", x"0E", x"12",
        x"0F", x"07", x"0E", x"11", x"00", x"0C", x"0F", x"0B", x"08", x"05", x"08", x"04", x"11", x"0C", x"0E", x"03",
        x"14", x"0B", x"00", x"13", x"08", x"0E", x"0D", x"13", x"04", x"12", x"13", x"0F", x"00", x"13", x"13", x"04",
        x"11", x"0D", x"03", x"08", x"12", x"0F", x"0B", x"00", x"02", x"04", x"0C", x"04", x"0D", x"13", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"07", x"08", x"0D", x"02", x"14", x"13", x"0B", x"08", x"0D", x"04", x"03", x"04", x"0B", x"00", x"18", x"00",
        x"0D", x"00", x"0B", x"0E", x"06", x"05", x"0B", x"08", x"02", x"0A", x"04", x"11", x"13", x"04", x"0B", x"04",
        x"13", x"04", x"17", x"13", x"06", x"04", x"0D", x"04", x"11", x"00", x"13", x"0E", x"11", x"13", x"04", x"0B",
        x"04", x"15", x"08", x"12", x"08", x"0E", x"0D", x"05", x"11", x"00", x"0C", x"04", x"01", x"14", x"05", x"05",
        x"04", x"11", x"12", x"18", x"0D", x"02", x"07", x"11", x"0E", x"0D", x"08", x"19", x"04", x"11", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"0A", x"0E", x"0A", x"03", x"14", x"01", x"13", x"00", x"0F", x"04", x"0D", x"0E", x"08", x"12", x"04", x"0C",
        x"00", x"13", x"11", x"08", x"17", x"02", x"00", x"13", x"07", x"0E", x"03", x"04", x"02", x"0E", x"0D", x"13",
        x"11", x"00", x"12", x"13", x"15", x"08", x"03", x"04", x"0E", x"13", x"00", x"0F", x"04", x"02", x"0E", x"0B",
        x"0E", x"11", x"01", x"14", x"11", x"12", x"13", x"08", x"0D", x"13", x"04", x"11", x"0B", x"04", x"00", x"15",
        x"04", x"03", x"0F", x"07", x"0E", x"12", x"0F", x"07", x"0E", x"11", x"06", x"0B", x"0E", x"16", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00");
    type t_q is array (0 to 255) of natural range 0 to 1023;   -- 8192 / n
    constant C_Q : t_q := (
        1023, 1023, 1023, 1023, 1023, 1023, 1023, 1023, 1023, 910, 819, 744, 682, 630, 585, 546,
        512, 481, 455, 431, 409, 390, 372, 356, 341, 327, 315, 303, 292, 282, 273, 264,
        256, 248, 240, 234, 227, 221, 215, 210, 204, 199, 195, 190, 186, 182, 178, 174,
        170, 167, 163, 160, 157, 154, 151, 148, 146, 143, 141, 138, 136, 134, 132, 130,
        128, 126, 124, 122, 120, 118, 117, 115, 113, 112, 110, 109, 107, 106, 105, 103,
        102, 101, 99, 98, 97, 96, 95, 94, 93, 92, 91, 90, 89, 88, 87, 86,
        85, 84, 83, 82, 81, 81, 80, 79, 78, 78, 77, 76, 75, 75, 74, 73,
        73, 72, 71, 71, 70, 70, 69, 68, 68, 67, 67, 66, 66, 65, 65, 64,
        64, 63, 63, 62, 62, 61, 61, 60, 60, 59, 59, 58, 58, 58, 57, 57,
        56, 56, 56, 55, 55, 54, 54, 54, 53, 53, 53, 52, 52, 52, 51, 51,
        51, 50, 50, 50, 49, 49, 49, 49, 48, 48, 48, 47, 47, 47, 47, 46,
        46, 46, 46, 45, 45, 45, 45, 44, 44, 44, 44, 43, 43, 43, 43, 42,
        42, 42, 42, 42, 41, 41, 41, 41, 40, 40, 40, 40, 40, 39, 39, 39,
        39, 39, 39, 38, 38, 38, 38, 38, 37, 37, 37, 37, 37, 37, 36, 36,
        36, 36, 36, 36, 35, 35, 35, 35, 35, 35, 35, 34, 34, 34, 34, 34,
        34, 33, 33, 33, 33, 33, 33, 33, 33, 32, 32, 32, 32, 32, 32, 32);
    -- picture (1) / inks (0), vivid, the colour at black (= the ground) Y U V, at white Y U V (BT.601)
    type t_pal is array (0 to 7, 0 to 7) of natural range 0 to 1023;
    constant C_PAL : t_pal := (
        (1, 0, 96, 512, 512, 768, 512, 512),    -- Natural
        (1, 1, 83, 512, 512, 768, 512, 512),    -- Vivid
        (0, 0, 126, 516, 511, 768, 486, 524),    -- Newsprint
        (0, 0, 91, 502, 493, 733, 379, 280),    -- Terminal
        (0, 0, 85, 500, 522, 726, 231, 668),    -- Amber
        (0, 0, 159, 639, 462, 768, 528, 495),    -- Blueprint
        (0, 0, 100, 582, 530, 529, 623, 812),    -- Neon
        (0, 0, 105, 499, 527, 768, 411, 583));    -- Sepia

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16 is array (0 to 255) of std_logic_vector(15 downto 0);
    type t_r32 is array (0 to 255) of std_logic_vector(31 downto 0);
    type t_rhd is array (0 to 511) of std_logic_vector(15 downto 0);

    signal r_st : t_r16 := (others => (others => '0'));    -- cell: word (8) & place in the word (4)
    signal r_sl : t_r16 := (others => (others => '0'));    -- word: letters (4) & which word (4)
    signal r_sc : t_r32 := (others => (others => '0'));    -- word: Y U V
    signal r_hd : t_rhd := (others => (others => '0'));    -- last field's breaks, a bit a cell

    signal s_stq, s_slq, s_hq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_scq : std_logic_vector(31 downto 0) := (others => '0');
    signal s_wq  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_fq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_qa  : unsigned(7 downto 0) := (others => '0');
    signal s_qd  : unsigned(9 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_st : signal is true;
    attribute no_rw_check of r_sl : signal is true;
    attribute no_rw_check of r_sc : signal is true;
    attribute no_rw_check of r_hd : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vstep_x : unsigned(2 downto 0) := "010";
    signal s_vstep_y : unsigned(11 downto 0) := (others => '0');
    signal s_wm1     : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_fstep   : unsigned(3 downto 0) := (others => '0');
    signal s_span    : unsigned(5 downto 0) := to_unsigned(48, 6);       -- cell widths 16 .. 16 + span pixels
    signal s_apx     : unsigned(8 downto 0) := to_unsigned(256, 9);      -- letter lines per pixel of width x 128

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start, fixed-width end): aurora / cubist
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Input side ("tN" = N clocks after data_in; g_avid is t4, s_av(i) is t(4 + i))
    ---------------------------------------------------------------------------
    signal s1_y, s1_u, s1_v, s2_y, s3_e : unsigned(9 downto 0) := (others => '0');
    signal s2_u, s2_v, s3_u, s3_v, s4_u, s4_v : unsigned(7 downto 0) := (others => '0');
    signal s4_l   : unsigned(8 downto 0) := (others => '0');
    signal s5_y, s5_u, s5_v : unsigned(7 downto 0) := (others => '0');
    type t_sy is array (natural range <>) of std_logic_vector(2 downto 0);
    signal s_sy   : t_sy(1 to 27) := (others => (others => '0'));
    signal s_av   : std_logic_vector(23 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Words ("Ak" = k clocks after a cell's last pixel is added)
    ---------------------------------------------------------------------------
    signal s_px   : unsigned(6 downto 0) := (others => '0');             -- pixel in the cell
    signal s_ca   : unsigned(11 downto 0) := (others => '0');            -- letter column, 4.8
    signal s_smp  : std_logic := '0';                                    -- this pixel is one of the sixteen
    signal s_inm  : std_logic := '0';                                    -- in the left margin
    signal s_mg, s_remh : unsigned(5 downto 0) := (others => '0');
    signal s_cj   : unsigned(7 downto 0) := (others => '0');             -- cell
    signal s_nfull : unsigned(7 downto 0) := (others => '1');            -- whole cells on a line
    signal s_acy, s_acu, s_acv : unsigned(11 downto 0) := (others => '0');
    signal s_smy, s_smu, s_smv : unsigned(11 downto 0) := (others => '0');
    signal s_p    : std_logic_vector(7 downto 0) := (others => '0');
    signal s_j0, s_j1, s_j2, s_j3, s_j4, s_j5, s_j6 : unsigned(7 downto 0) := (others => '0');
    signal s_my, s_mu, s_mv : unsigned(7 downto 0) := (others => '0');
    signal s_xy, s_xu, s_xv : unsigned(7 downto 0) := (others => '0');
    signal s_gy_m, s_gu_m, s_gv_m : unsigned(10 downto 0) := (others => '0');   -- the word's running mean, 8.3
    signal s_dly, s_dlu, s_dlv : signed(11 downto 0) := (others => '0');
    signal s_dly4, s_dlu4, s_dlv4, s_dly5, s_dlu5, s_dlv5 : signed(11 downto 0) := (others => '0');
    signal s_dsy4, s_dsu4, s_dsv4, s_dsy5, s_dsu5, s_dsv5 : signed(11 downto 0) := (others => '0');
    signal s_ady, s_adu, s_adv : unsigned(8 downto 0) := (others => '0');
    signal s_d, s_te : unsigned(10 downto 0) := (others => '0');
    signal s_brk  : std_logic := '0';
    signal s_n    : unsigned(3 downto 0) := (others => '0');
    signal s_id   : unsigned(7 downto 0) := (others => '0');
    signal s_kv   : std_logic := '0';
    signal s_hq2, s_hnew : std_logic_vector(15 downto 0) := (others => '0');
    signal s_lastj : unsigned(7 downto 0) := (others => '0');
    signal s_flc  : unsigned(3 downto 0) := (others => '0');
    signal s_fl5, s_fl6 : std_logic := '0';
    signal s_js   : unsigned(7 downto 0) := (others => '0');             -- the word's first cell
    signal s_ha, s_hb, s_hc, s_hd : unsigned(15 downto 0) := (others => '0');
    signal s_es   : unsigned(7 downto 0) := (others => '0');
    signal s_selc : unsigned(3 downto 0) := (others => '0');

    signal s_stwe, s_slwe, s_hwe : std_logic := '0';
    signal s_stwa, s_slwa : unsigned(7 downto 0) := (others => '0');
    signal s_stwd : std_logic_vector(11 downto 0) := (others => '0');
    signal s_slwd : std_logic_vector(7 downto 0) := (others => '0');
    signal s_scwd : std_logic_vector(23 downto 0) := (others => '0');
    signal s_hwa  : unsigned(8 downto 0) := (others => '0');
    signal s_hwd  : std_logic_vector(15 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Lines and bands
    ---------------------------------------------------------------------------
    signal s_ln   : unsigned(7 downto 0) := (others => '0');             -- line in the band
    signal s_bnd  : unsigned(5 downto 0) := (others => '0');             -- band
    signal s_lnu  : std_logic := '0';
    signal s_ra   : unsigned(12 downto 0) := (others => '0');            -- letter row, 5.8
    signal s_tl_n, s_tl_l, s_ana_l : std_logic := '0';
    signal s_row_l : unsigned(4 downto 0) := (others => '0');
    signal s_lean_l : signed(2 downto 0) := (others => '0');
    signal s_bnd_l : unsigned(5 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Draw
    ---------------------------------------------------------------------------
    type t_c4 is array (natural range <>) of unsigned(3 downto 0);
    signal s_cold : t_c4(6 to 15) := (others => (others => '0'));
    signal s_cv   : std_logic_vector(15 downto 6) := (others => '0');
    signal s6_pl, s6_pr, s6_gnd, s7_pl, s7_pr, s7_gnd, s8_pl, s8_pr, s8_gnd, s9_pl, s9_pr, s9_gnd : std_logic := '0';
    signal s7_id, s8_id, s9_id : unsigned(7 downto 0) := (others => '0');
    signal s7_ix, s8_ix, s9_ix : unsigned(3 downto 0) := (others => '0');
    signal s9_len, s9_sel : unsigned(3 downto 0) := (others => '0');
    signal s10_wa : unsigned(11 downto 0) := (others => '0');
    signal s10_g, s11_g, s12_g : unsigned(15 downto 0) := (others => '0');
    signal s10_first, s11_first, s12_first, s10_par, s11_par, s12_par : std_logic := '0';
    signal s12_ch : unsigned(4 downto 0) := (others => '0');
    signal s13_fa : unsigned(10 downto 0) := (others => '0');
    signal s15_fw : std_logic_vector(15 downto 0) := (others => '0');
    signal s16_ink : std_logic := '0';
    signal s_tld  : std_logic_vector(16 downto 10) := (others => '0');
    type t_id is array (natural range <>) of unsigned(7 downto 0);
    signal s_idd  : t_id(8 to 14) := (others => (others => '0'));
    signal s16_y, s16_u, s16_v, s17_y, s17_u, s17_v : unsigned(7 downto 0) := (others => '0');
    signal s17_g, s17_off, s18_off : unsigned(7 downto 0) := (others => '0');
    signal s17_cg : unsigned(5 downto 0) := (others => '0');
    signal s17_on, s18_on, s19_on, s20_on, s21_on : std_logic := '0';
    signal s18_ll, s18_lh : signed(12 downto 0) := (others => '0');
    signal s18_pu, s18_pv : signed(14 downto 0) := (others => '0');
    signal s19_l  : unsigned(7 downto 0) := (others => '0');
    signal s19_cu, s19_cv : signed(9 downto 0) := (others => '0');
    signal s20_yl, s20_yh : signed(14 downto 0) := (others => '0');
    signal s20_iu, s20_iv : signed(15 downto 0) := (others => '0');
    signal s20_cu, s20_cv : signed(11 downto 0) := (others => '0');
    signal s21_y, s21_u, s21_v, s22_y, s22_u, s22_v, s23_y, s23_u, s23_v : unsigned(9 downto 0) := (others => '0');
    signal s24_y, s24_u, s24_v, s24_py, s24_pu, s24_pv : unsigned(9 downto 0) := (others => '0');
    signal s25_y, s25_u, s25_v, s26_y, s26_u, s26_v, s27_y, s27_u, s27_v : unsigned(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Controls and the field sequencer
    ---------------------------------------------------------------------------
    signal s_nf   : unsigned(3 downto 0) := (others => '0');
    signal s_h1, s_h2, s_h3, s_h4, s_h5, s_h6, s_h12 : unsigned(9 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_st   : unsigned(3 downto 0) := (others => '0');
    signal s_frst : std_logic := '0';
    signal s_ml, s_mh : signed(13 downto 0) := (others => '0');
    signal s_cw   : unsigned(6 downto 0) := to_unsigned(16, 7);          -- cell width, pixels
    signal s_cwm1 : unsigned(6 downto 0) := to_unsigned(15, 7);
    signal s_e0   : unsigned(2 downto 0) := to_unsigned(1, 3);
    signal s_e1r  : unsigned(6 downto 0) := to_unsigned(15, 7);
    signal s_dcol : unsigned(8 downto 0) := to_unsigned(256, 9);
    signal s_gla, s_glb, s_glc : signed(10 downto 0) := (others => '0');
    signal s_gl   : unsigned(7 downto 0) := to_unsigned(32, 8);          -- letter lines
    signal s_g0   : unsigned(3 downto 0) := to_unsigned(2, 4);           -- gap lines above them
    signal s_blm1 : unsigned(7 downto 0) := to_unsigned(33, 8);
    signal s_drow : unsigned(9 downto 0) := to_unsigned(256, 10);
    signal s_back : unsigned(6 downto 0) := (others => '0');
    signal s_zone : unsigned(2 downto 0) := (others => '0');
    signal s_spd  : unsigned(4 downto 0) := (others => '0');
    signal s_ph   : unsigned(15 downto 0) := (others => '0');
    signal s_zi   : unsigned(2 downto 0) := (others => '0');
    signal s_vk   : unsigned(4 downto 0) := (others => '1');
    signal s_vfull : std_logic := '1';
    signal s_tsq  : unsigned(19 downto 0) := (others => '0');
    signal s_tsm  : unsigned(9 downto 0) := (others => '0');
    signal s_t    : unsigned(7 downto 0) := to_unsigned(26, 8);
    signal s_thi, s_tlo : unsigned(10 downto 0) := (others => '0');
    signal s_pic, s_viv : std_logic := '1';
    signal s_ay, s_au, s_av2, s_by, s_bu, s_bv : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_dby, s_dbu, s_dbv : signed(10 downto 0) := (others => '0');
    signal s_gt, s_ot, s_gi, s_oi, s_gk, s_ok : unsigned(7 downto 0) := (others => '0');
    signal s_ct, s_ci, s_ck, s_cac : unsigned(5 downto 0) := (others => '0');
    signal s_fcq2 : unsigned(11 downto 0) := (others => '0');

    signal s_out : t_video_stream_yuv444_30b;

begin

    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_vstep_y <= f_vstep_y(s_tid);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4 | 8 | 12 =>
                    s_vstep_x <= "100"; s_wm1 <= to_unsigned(719, 11);  s_span <= to_unsigned(16, 6);
                when 5 | 6 | 14 =>
                    s_vstep_x <= "011"; s_wm1 <= to_unsigned(1279, 11); s_span <= to_unsigned(27, 6);
                when others =>
                    s_vstep_x <= "010"; s_wm1 <= to_unsigned(1919, 11); s_span <= to_unsigned(48, 6);
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0          => s_apx <= to_unsigned(115, 9);     -- 480i
                when 4          => s_apx <= to_unsigned(228, 9);     -- 480p
                when 8          => s_apx <= to_unsigned(137, 9);     -- 576i
                when 12         => s_apx <= to_unsigned(273, 9);     -- 576p
                when 1 | 2 | 10 => s_apx <= to_unsigned(128, 9);     -- 1080i
                when others     => s_apx <= to_unsigned(256, 9);     -- 720p, 1080p
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 => s_fstep <= "0100";   -- 60 fields
                when 1 | 5 | 8 | 12          => s_fstep <= "0101";   -- 50
                when 11                      => s_fstep <= "1010";   -- 25
                when 3 | 9                   => s_fstep <= "1010";   -- 24
                when others                  => s_fstep <= "1000";   -- 30
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Generated avid. It starts 3 or 4 clocks after the source's first avid
    -- rise of the line, whichever keeps the hsync -> start parity at the
    -- source's usual value (saturating vote), and ends after the timing's
    -- width (or at hsync). The encoders pair Cb / Cr by counting from hsync.
    ---------------------------------------------------------------------------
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

            if (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') then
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
    -- Input side: latch, field detect, 8-bit luma and chroma (or the Osc source)
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_go : std_logic;
        variable v_xp, v_yi, v_u1, v_u2 : unsigned(11 downto 0);
        variable v_t1, v_t4, v_t5 : unsigned(7 downto 0);
        variable v_t2 : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            -- t1: input latch (U/V swapped here and again at the output)
            s1_y  <= unsigned(data_in.y);
            s1_u  <= unsigned(data_in.v);
            s1_v  <= unsigned(data_in.u);
            s_sy(1) <= data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            for i in 2 to 27 loop
                s_sy(i) <= s_sy(i - 1);
            end loop;
            s_av <= s_av(22 downto 1) & g_avid;

            -- vertical blanking = no active video for 1024 clocks
            s_fld <= '0';
            if s_av(1) = '1' then
                s_nav <= (others => '0');
            elsif s_nav(10) = '0' then
                s_nav <= s_nav + 1;
                if s_nav = 1023 then
                    s_fld <= '1';
                end if;
            end if;

            -- virtual coordinates (1080-line units; x in half units), one clock ahead of g_avid
            v_go := '0';
            if (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') then
                v_go := '1';
            end if;
            if v_go = '1' then
                s_vx <= (others => '0');
                if s_nav(10) = '1' then
                    s_vy <= (others => '0');
                else
                    s_vy <= s_vy + resize(s_vstep_y, 19);
                end if;
            else
                s_vx <= s_vx + resize(s_vstep_x, 13);
            end if;
            v_yi := resize(s_vy(18 downto 8), 12);
            s_o1 <= v_yi + resize(s_fcq2(11 downto 2), 12);
            s_o2 <= v_yi - resize(s_fcq2(11 downto 1), 12);

            -- t2 .. t4: luma above black as 0 .. 255 (x 0.289); chroma to 8 bits
            s2_y <= s1_y; s2_u <= s1_u(9 downto 2); s2_v <= s1_v(9 downto 2);
            if s2_y > 64 then s3_e <= s2_y - 64; else s3_e <= (others => '0'); end if;
            s3_u <= s2_u; s3_v <= s2_v;
            s4_l <= resize(s3_e(9 downto 2), 9) + resize(s3_e(9 downto 5), 9) + resize(s3_e(9 downto 7), 9);
            s4_u <= s3_u; s4_v <= s3_v;

            -- t5: the source. Osc = two sets of slow diagonal bands
            v_xp := s_vx(12 downto 1);
            v_u1 := v_xp + s_o1;
            v_u2 := v_xp - s_o2;
            if v_u1(8) = '1' then v_t1 := not v_u1(7 downto 0); else v_t1 := v_u1(7 downto 0); end if;
            if v_u2(7) = '1' then v_t2 := not v_u2(6 downto 0); else v_t2 := v_u2(6 downto 0); end if;
            if v_u2(9) = '1' then v_t4 := not v_u2(8 downto 1); else v_t4 := v_u2(8 downto 1); end if;
            if v_u1(10) = '1' then v_t5 := not v_u1(9 downto 2); else v_t5 := v_u1(9 downto 2); end if;
            if s_sw(4) = '1' then
                s5_y <= resize(v_t1(7 downto 1), 8) + resize(v_t2, 8);
                s5_u <= to_unsigned(64, 8) + resize(v_t4(7 downto 1), 8);
                s5_v <= to_unsigned(64, 8) + resize(v_t5(7 downto 1), 8);
            else
                if s4_l(8) = '1' then
                    s5_y <= to_unsigned(255, 8);
                else
                    s5_y <= s4_l(7 downto 0);
                end if;
                s5_u <= s4_u;
                s5_v <= s4_v;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    p_rst : process(clk)
    begin
        if rising_edge(clk) then
            if s_stwe = '1' then
                r_st(to_integer(s_stwa)) <= s_stwd & "0000";
            end if;
            s_stq <= r_st(to_integer(s_cj));
        end if;
    end process;

    p_rsl : process(clk)
    begin
        if rising_edge(clk) then
            if s_slwe = '1' then
                r_sl(to_integer(s_slwa)) <= x"00" & s_slwd;
            end if;
            s_slq <= r_sl(to_integer(s7_id));
        end if;
    end process;

    p_rsc : process(clk)
    begin
        if rising_edge(clk) then
            if s_slwe = '1' then
                r_sc(to_integer(s_slwa)) <= x"00" & s_scwd;
            end if;
            s_scq <= r_sc(to_integer(s_idd(14)));
        end if;
    end process;

    p_rhd : process(clk)
    begin
        if rising_edge(clk) then
            if s_hwe = '1' then
                r_hd(to_integer(s_hwa)) <= s_hwd;
            end if;
            s_hq <= r_hd(to_integer(s_bnd_l & s_j0(6 downto 4)));
        end if;
    end process;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            s_wq <= C_WORD(to_integer(s10_wa));
            s_fq <= C_FONT(to_integer(s13_fa));
            s_qd <= to_unsigned(C_Q(to_integer(s_qa)), 10);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Words: the measured line, a cell at a time
    ---------------------------------------------------------------------------
    p_ana : process(clk)
        variable v_ls, v_le : std_logic;
        variable v_sy, v_su, v_sv : unsigned(11 downto 0);
        variable v_can : unsigned(11 downto 0);
        variable v_dd : signed(8 downto 0);
        variable v_pd : signed(13 downto 0);
        variable v_e  : signed(11 downto 0);
        variable v_ab : signed(11 downto 0);
        variable v_sh : integer range 1 to 4;
        variable v_a  : signed(11 downto 0);
        variable v_j  : unsigned(7 downto 0);
        variable v_id : unsigned(7 downto 0);
        variable v_ix : unsigned(3 downto 0);
        variable v_x  : unsigned(15 downto 0);
        variable v_r  : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            v_ls := g_avid and not s_av(1);
            v_le := s_av(2) and not s_av(1);

            s_p <= s_p(6 downto 0) & '0';

            -- t5: the pixel's place (margin, cell, pixel in the cell, letter column); the cell's sums
            if v_ls = '1' then
                s_px  <= (others => '0');
                s_cj  <= (others => '0');
                s_ca  <= (others => '0');
                s_smp <= '1';
                s_mg  <= s_remh;
                if s_remh = 0 then s_inm <= '0'; else s_inm <= '1'; end if;
            elsif s_av(1) = '1' then
                if s_inm = '1' then
                    s_mg <= s_mg - 1;
                    if s_mg = 1 then
                        s_inm <= '0';
                    end if;
                else
                    if s_px = 0 then
                        v_sy := resize(s5_y, 12); v_su := resize(s5_u, 12); v_sv := resize(s5_v, 12);
                    elsif s_smp = '1' then
                        v_sy := s_acy + resize(s5_y, 12); v_su := s_acu + resize(s5_u, 12); v_sv := s_acv + resize(s5_v, 12);
                    else
                        v_sy := s_acy; v_su := s_acu; v_sv := s_acv;
                    end if;
                    s_acy <= v_sy; s_acu <= v_su; s_acv <= v_sv;
                    v_can := s_ca + resize(s_dcol, 12);
                    if s_px = s_cwm1 then
                        s_px   <= (others => '0');
                        s_ca   <= (others => '0');
                        s_smp  <= '1';
                        s_cj   <= s_cj + 1;
                        s_p(0) <= s_ana_l;
                        s_j0   <= s_cj;
                        s_smy  <= v_sy; s_smu <= v_su; s_smv <= v_sv;
                    else
                        s_px <= s_px + 1;
                        s_ca <= v_can;
                        if v_can(11 downto 8) /= s_ca(11 downto 8) then s_smp <= '1'; else s_smp <= '0'; end if;
                    end if;
                end if;
            end if;

            -- after a measured line: the whole cells on a line, and half of what is left over (the margin)
            if v_le = '1' and s_ana_l = '1' then
                s_nfull <= s_cj;
                v_r     := resize(s_remh, 7) + s_px;
                s_remh  <= v_r(6 downto 1);
            end if;

            -- A1: the cell's means (sixteen samples)
            s_j1 <= s_j0; s_j2 <= s_j1; s_j3 <= s_j2; s_j4 <= s_j3; s_j5 <= s_j4; s_j6 <= s_j5;
            s_my <= s_smy(11 downto 4); s_mu <= s_smu(11 downto 4); s_mv <= s_smv(11 downto 4);

            -- A2: camera strength about mid grey
            if s_vfull = '1' then
                s_xy <= s_my; s_xu <= s_mu; s_xv <= s_mv;
            else
                v_dd := signed('0' & s_my) - 128;
                v_pd := f_mul(v_dd, s_vk);
                v_dd := to_signed(128, 9) + resize(shift_right(v_pd, 5), 9);
                s_xy <= unsigned(v_dd(7 downto 0));
                v_dd := signed('0' & s_mu) - 128;
                v_pd := f_mul(v_dd, s_vk);
                v_dd := to_signed(128, 9) + resize(shift_right(v_pd, 5), 9);
                s_xu <= unsigned(v_dd(7 downto 0));
                v_dd := signed('0' & s_mv) - 128;
                v_pd := f_mul(v_dd, s_vk);
                v_dd := to_signed(128, 9) + resize(shift_right(v_pd, 5), 9);
                s_xv <= unsigned(v_dd(7 downto 0));
            end if;

            -- A3: the cell against the word's mean
            v_e := signed(shift_left(resize(s_xy, 12), 3)) - signed(resize(s_gy_m, 12));
            s_dly <= v_e;
            v_ab := abs(v_e);
            s_ady <= unsigned(v_ab(11 downto 3));
            v_e := signed(shift_left(resize(s_xu, 12), 3)) - signed(resize(s_gu_m, 12));
            s_dlu <= v_e;
            v_ab := abs(v_e);
            s_adu <= unsigned(v_ab(11 downto 3));
            v_e := signed(shift_left(resize(s_xv, 12), 3)) - signed(resize(s_gv_m, 12));
            s_dlv <= v_e;
            v_ab := abs(v_e);
            s_adv <= unsigned(v_ab(11 downto 3));
            s_hq2 <= s_hq;

            -- A4: the distance; the threshold (a quarter lower where the last field broke); the mean's step
            s_d <= resize(s_ady, 11) + resize(shift_right(resize(s_adu, 10) + resize(s_adv, 10), 1), 11);
            if s_hq2(to_integer(s_j3(3 downto 0))) = '1' then
                s_te <= s_tlo;
            else
                s_te <= s_thi;
            end if;
            if s_n(3) = '1' then v_sh := 4;
            elsif s_n(2) = '1' then v_sh := 3;
            elsif s_n(1) = '1' then v_sh := 2;
            else v_sh := 1;
            end if;
            s_dly4 <= s_dly; s_dlu4 <= s_dlu; s_dlv4 <= s_dlv;
            s_dsy4 <= shift_right(s_dly, v_sh);
            s_dsu4 <= shift_right(s_dlu, v_sh);
            s_dsv4 <= shift_right(s_dlv, v_sh);

            -- A5: break or go on (a word ends at twelve letters)
            if s_d >= s_te or s_n = 12 then s_brk <= '1'; else s_brk <= '0'; end if;
            s_dly5 <= s_dly4; s_dlu5 <= s_dlu4; s_dlv5 <= s_dlv4;
            s_dsy5 <= s_dsy4; s_dsu5 <= s_dsu4; s_dsv5 <= s_dsv4;

            -- after the line's last cell: close the last word
            s_fl5 <= '0';
            s_fl6 <= s_fl5;
            if v_le = '1' and s_ana_l = '1' then
                s_flc <= to_unsigned(1, 4);
            elsif s_flc /= 0 then
                s_flc <= s_flc + 1;
                if s_flc = 14 then
                    s_fl5 <= '1';
                    s_flc <= (others => '0');
                end if;
            end if;

            -- which word: a hash of band, first cell and the slow clock (each word has its own phase)
            v_x    := resize(s_bnd_l & s_js, 16);
            s_ha   <= v_x + shift_left(v_x, 3) + to_unsigned(16#3A5#, 16);
            s_hb   <= s_ha + rotate_left(s_ha, 5);
            s_es   <= s_ph(15 downto 8) + s_hb(12 downto 5);
            s_hc   <= s_hb xor (s_es & s_es);
            s_hd   <= s_hc + rotate_left(s_hc, 7) + to_unsigned(16#9E37#, 16);
            s_selc <= s_hd(11 downto 8) xor s_hd(3 downto 0);

            -- A6: the tables. The cell's own entry; when a word closes, its length, choice and colour
            s_stwe <= '0';
            s_slwe <= '0';
            s_hwe  <= '0';
            if v_ls = '1' then
                s_kv <= '0';
                s_id <= (others => '0');
                s_n  <= (others => '0');
            elsif s_p(5) = '1' or s_fl5 = '1' then
                if s_kv = '1' and (s_brk = '1' or s_fl5 = '1') then
                    s_slwe <= '1';
                    s_slwa <= s_id;
                    s_slwd <= std_logic_vector(s_n) & std_logic_vector(s_selc);
                    s_scwd <= std_logic_vector(s_gy_m(10 downto 3)) & std_logic_vector(s_gu_m(10 downto 3))
                              & std_logic_vector(s_gv_m(10 downto 3));
                end if;
                if s_p(5) = '1' then
                    if s_kv = '0' or s_brk = '1' then
                        v_a := signed('0' & s_gy_m) + s_dly5; s_gy_m <= unsigned(v_a(10 downto 0));
                        v_a := signed('0' & s_gu_m) + s_dlu5; s_gu_m <= unsigned(v_a(10 downto 0));
                        v_a := signed('0' & s_gv_m) + s_dlv5; s_gv_m <= unsigned(v_a(10 downto 0));
                        s_n <= to_unsigned(1, 4);
                        if s_kv = '1' then v_id := s_id + 1; else v_id := s_id; end if;
                        v_ix := (others => '0');
                        s_js <= s_j5;
                        s_hnew(to_integer(s_j5(3 downto 0))) <= '1';
                    else
                        v_a := signed('0' & s_gy_m) + s_dsy5; s_gy_m <= unsigned(v_a(10 downto 0));
                        v_a := signed('0' & s_gu_m) + s_dsu5; s_gu_m <= unsigned(v_a(10 downto 0));
                        v_a := signed('0' & s_gv_m) + s_dsv5; s_gv_m <= unsigned(v_a(10 downto 0));
                        s_n <= s_n + 1;
                        v_id := s_id;
                        v_ix := s_n;
                        s_hnew(to_integer(s_j5(3 downto 0))) <= '0';
                    end if;
                    s_id    <= v_id;
                    s_kv    <= '1';
                    s_stwe  <= '1';
                    s_stwa  <= s_j5;
                    s_stwd  <= std_logic_vector(v_id) & std_logic_vector(v_ix);
                    s_lastj <= s_j5;
                end if;
            end if;

            -- A7: the band's breaks, sixteen cells a word
            if (s_p(6) = '1' and s_j6(3 downto 0) = "1111") or s_fl6 = '1' then
                s_hwe <= '1';
                s_hwa <= s_bnd_l & s_lastj(6 downto 4);
                s_hwd <= s_hnew;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Lines and bands. The next line's values are worked out after a line
    -- ends and taken over at the next line's first pixel
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_ls, v_le : std_logic;
        variable v_r  : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            v_ls := g_avid and not s_av(1);
            v_le := s_av(2) and not s_av(1);

            s_lnu <= '0';
            if s_frst = '1' then
                s_ln  <= (others => '0');
                s_bnd <= (others => '0');
                s_lnu <= '1';
            elsif v_le = '1' then
                if s_ln = s_blm1 then
                    s_ln  <= (others => '0');
                    s_bnd <= s_bnd + 1;
                else
                    s_ln <= s_ln + 1;
                end if;
                s_lnu <= '1';
            end if;

            -- the letter row of the coming line
            if s_lnu = '1' then
                if s_ln < resize(s_g0, 8) then s_tl_n <= '0'; else s_tl_n <= '1'; end if;
                if s_ln <= resize(s_g0, 8) then
                    s_ra <= (others => '0');
                else
                    s_ra <= s_ra + resize(s_drow, 13);
                end if;
            end if;

            if v_ls = '1' then
                s_row_l <= s_ra(12 downto 8);
                s_tl_l  <= s_tl_n;
                if s_ln = 0 then s_ana_l <= '1'; else s_ana_l <= '0'; end if;
                s_bnd_l <= s_bnd;
                -- italic: the top of a letter two columns to the right, the foot two to the left
                v_r := resize(s_ra(12 downto 8), 6) + 4;
                if s_sw(2) = '1' then
                    s_lean_l <= resize(signed('0' & v_r(5 downto 3)) - 2, 3);
                else
                    s_lean_l <= (others => '0');
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Draw
    ---------------------------------------------------------------------------
    p_draw : process(clk)
        variable v_c   : signed(5 downto 0);
        variable v_lw  : unsigned(4 downto 0);
        variable v_v   : unsigned(15 downto 0);
        variable v_g   : unsigned(15 downto 0);
        variable v_d   : unsigned(3 downto 0);
        variable v_let : unsigned(4 downto 0);
        variable v_gl  : unsigned(5 downto 0);
        variable v_acc : std_logic;
        variable v_l   : unsigned(16 downto 0);
        variable v_lo  : unsigned(10 downto 0);
        variable v_y   : signed(15 downto 0);
        variable v_cc  : signed(12 downto 0);
        variable v_nx, v_pv : unsigned(9 downto 0);
        variable v_f   : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- t6: the letter column (leant), the word's edge insets, pixels outside the cells
            v_c := signed(resize(s_ca(11 downto 8), 6)) + resize(s_lean_l, 6);
            if v_c(5 downto 4) = "00" then s_cv(6) <= '1'; else s_cv(6) <= '0'; end if;
            s_cold(6) <= unsigned(v_c(3 downto 0));
            for i in 7 to 15 loop
                s_cv(i)   <= s_cv(i - 1);
                s_cold(i) <= s_cold(i - 1);
            end loop;
            if s_px < resize(s_e0, 7) then s6_pl <= '1'; else s6_pl <= '0'; end if;
            if s_px >= s_e1r then s6_pr <= '1'; else s6_pr <= '0'; end if;
            if s_inm = '1' or s_cj >= s_nfull then s6_gnd <= '1'; else s6_gnd <= '0'; end if;
            s7_pl <= s6_pl; s7_pr <= s6_pr; s7_gnd <= s6_gnd;
            s8_pl <= s7_pl; s8_pr <= s7_pr; s8_gnd <= s7_gnd;
            s9_pl <= s8_pl; s9_pr <= s8_pr; s9_gnd <= s8_gnd;

            -- t7: the cell's entry
            s7_id <= unsigned(s_stq(15 downto 8));
            s7_ix <= unsigned(s_stq(7 downto 4));
            s8_id <= s7_id; s8_ix <= s7_ix;
            s_idd(8) <= s7_id;
            for i in 9 to 14 loop
                s_idd(i) <= s_idd(i - 1);
            end loop;

            -- t9: the word's entry
            s9_len <= unsigned(s_slq(7 downto 4));
            s9_sel <= unsigned(s_slq(3 downto 0));
            s9_id  <= s8_id; s9_ix <= s8_ix;

            -- t10: the letter's address in the word lists; the made-up letter's hash (three adds, t10 .. t12);
            -- inside the tile
            case to_integer(s_zone) is
                when 0      => v_lw := '0' & s9_sel;
                when 1      => v_lw := "10" & s9_sel(2 downto 0);
                when others => v_lw := "11" & s9_sel(2 downto 0);
            end case;
            s10_wa <= v_lw & (f_start(s9_len) + resize(s9_ix, 7));
            v_v := s9_ix & s9_sel & s9_id;
            s10_g <= v_v + shift_left(v_v, 3) + to_unsigned(16#51D#, 16);
            if s9_ix = 0 then s10_first <= '1'; else s10_first <= '0'; end if;
            s10_par <= s9_ix(0) xor s9_sel(0);
            if s_tl_l = '1' and s9_gnd = '0' and not (s9_ix = 0 and s9_pl = '1')
               and not (s9_ix + 1 = s9_len and s9_pr = '1') then
                s_tld(10) <= '1';
            else
                s_tld(10) <= '0';
            end if;
            for i in 11 to 16 loop
                s_tld(i) <= s_tld(i - 1);
            end loop;

            -- t11, t12
            v_g := s10_g + rotate_left(s10_g, 7);
            s11_g <= v_g xor shift_right(v_g, 5);
            s11_first <= s10_first; s11_par <= s10_par;
            v_g := s11_g + rotate_left(s11_g, 3) + to_unsigned(16#2B5#, 16);
            s12_g <= v_g xor shift_right(v_g, 7);
            s12_first <= s11_first; s12_par <= s11_par;
            s12_ch <= unsigned(s_wq(4 downto 0));

            -- t13: the glyph: a listed letter, a digit, or a syllable (consonant and vowel in turn);
            -- capitals first, then small letters, then digits
            v_d := s12_g(3 downto 0);
            if v_d >= 10 then
                v_d := v_d - 10;
            end if;
            if s_zone = 4 then
                if s12_par = '1' then
                    case to_integer(s12_g(11 downto 9)) is
                        when 0 | 5  => v_let := to_unsigned(0, 5);
                        when 1 | 6  => v_let := to_unsigned(4, 5);
                        when 2      => v_let := to_unsigned(8, 5);
                        when 3 | 7  => v_let := to_unsigned(14, 5);
                        when others => v_let := to_unsigned(20, 5);
                    end case;
                else
                    case to_integer(s12_g(8 downto 5)) is
                        when 0      => v_let := to_unsigned(1, 5);
                        when 1      => v_let := to_unsigned(2, 5);
                        when 2      => v_let := to_unsigned(3, 5);
                        when 3      => v_let := to_unsigned(5, 5);
                        when 4      => v_let := to_unsigned(6, 5);
                        when 5      => v_let := to_unsigned(7, 5);
                        when 6      => v_let := to_unsigned(10, 5);
                        when 7      => v_let := to_unsigned(11, 5);
                        when 8      => v_let := to_unsigned(12, 5);
                        when 9      => v_let := to_unsigned(13, 5);
                        when 10     => v_let := to_unsigned(15, 5);
                        when 11     => v_let := to_unsigned(17, 5);
                        when 12     => v_let := to_unsigned(18, 5);
                        when 13     => v_let := to_unsigned(19, 5);
                        when 14     => v_let := to_unsigned(21, 5);
                        when others => v_let := to_unsigned(22, 5);
                    end case;
                end if;
            else
                v_let := s12_ch;
            end if;
            if s_zone = 3 then
                v_gl := to_unsigned(52, 6) + resize(v_d, 6);
            elsif s12_first = '1' or s_sw(0) = '1' then
                v_gl := resize(v_let, 6);
            else
                v_gl := resize(v_let, 6) + 26;
            end if;
            s13_fa <= v_gl & s_row_l;

            -- t15, t16: the glyph's row; the pixel's bit
            s15_fw <= s_fq;
            s16_ink <= s_cv(15) and s15_fw(15 - to_integer(s_cold(15)));

            -- t16: the word's colour
            s16_y <= unsigned(s_scq(23 downto 16)); s16_u <= unsigned(s_scq(15 downto 8)); s16_v <= unsigned(s_scq(7 downto 0));

            -- t17: what the pixel is. A light word on the dark page (a dark one on the light page) keeps its
            -- full colour as the tile and takes the letters the other way round
            if (s_sw(1) = '0' and s16_y >= 140) or (s_sw(1) = '1' and s16_y < 110) then
                v_acc := '1';
            else
                v_acc := '0';
            end if;
            if v_acc = '0' and s16_ink = '0' then
                s17_g <= s_gt; s17_off <= s_ot; s17_cg <= s_ct;
            elsif v_acc = '0' then
                s17_g <= s_gi; s17_off <= s_oi; s17_cg <= s_ci;
            elsif s16_ink = '0' then
                s17_g <= to_unsigned(128, 8); s17_off <= (others => '0'); s17_cg <= s_cac;
            else
                s17_g <= s_gk; s17_off <= s_ok; s17_cg <= s_ck;
            end if;
            s17_y  <= s16_y; s17_u <= s16_u; s17_v <= s16_v;
            s17_on <= s_tld(16) and not (s_sw(3) and s16_ink);

            -- t18, t19: brightness x gain + offset; chroma x gain (32 = 1)
            s18_ll  <= f_mul(signed('0' & s17_y), s17_g(3 downto 0));
            s18_lh  <= f_mul(signed('0' & s17_y), s17_g(7 downto 4));
            s18_pu  <= f_mul(signed('0' & s17_u) - 128, s17_cg);
            s18_pv  <= f_mul(signed('0' & s17_v) - 128, s17_cg);
            s18_off <= s17_off;
            s18_on  <= s17_on;
            v_l  := unsigned(resize(s18_ll, 17)) + shift_left(unsigned(resize(s18_lh, 17)), 4);
            v_lo := resize(v_l(16 downto 7), 11) + resize(s18_off, 11);
            if v_lo > 255 then s19_l <= (others => '1'); else s19_l <= v_lo(7 downto 0); end if;
            s19_cu <= resize(shift_right(s18_pu, 5), 10);
            s19_cv <= resize(shift_right(s18_pv, 5), 10);
            s19_on <= s18_on;

            -- t20, t21: the palette. Luma between two levels by brightness; chroma the picture's (x 4) or
            -- between two inks
            s20_yl <= f_mul(s_dby, s19_l(3 downto 0));
            s20_yh <= f_mul(s_dby, s19_l(7 downto 4));
            s20_iu <= f_mul(s_dbu, s19_l(7 downto 3));
            s20_iv <= f_mul(s_dbv, s19_l(7 downto 3));
            s20_cu <= shift_left(resize(s19_cu, 12), 2);
            s20_cv <= shift_left(resize(s19_cv, 12), 2);
            s20_on <= s19_on;
            v_y := signed(resize(s_ay, 16)) + resize(shift_right(resize(s20_yl, 20) + shift_left(resize(s20_yh, 20), 4), 8), 16);
            s21_y <= f_clamp10(v_y);
            if s_pic = '1' then
                v_cc := to_signed(512, 13) + resize(s20_cu, 13);
            else
                v_cc := signed(resize(s_au, 13)) + resize(shift_right(s20_iu, 5), 13);
            end if;
            if v_cc < 16 then s21_u <= to_unsigned(16, 10); elsif v_cc > 1007 then s21_u <= to_unsigned(1007, 10);
            else s21_u <= unsigned(v_cc(9 downto 0)); end if;
            if s_pic = '1' then
                v_cc := to_signed(512, 13) + resize(s20_cv, 13);
            else
                v_cc := signed(resize(s_av2, 13)) + resize(shift_right(s20_iv, 5), 13);
            end if;
            if v_cc < 16 then s21_v <= to_unsigned(16, 10); elsif v_cc > 1007 then s21_v <= to_unsigned(1007, 10);
            else s21_v <= unsigned(v_cc(9 downto 0)); end if;
            s21_on <= s20_on;

            -- t22: type or the page (the colour at black on the dark page, at white on the light one)
            if s21_on = '1' then
                s22_y <= s21_y; s22_u <= s21_u; s22_v <= s21_v;
            elsif s_sw(1) = '1' then
                s22_y <= s_by; s22_u <= s_bu; s22_v <= s_bv;
            else
                s22_y <= s_ay; s22_u <= s_au; s22_v <= s_av2;
            end if;

            -- t24: [1 2 1] / 4 on Y, U and V, the line's end pixels repeated
            s23_y <= s22_y; s23_u <= s22_u; s23_v <= s22_v;
            s24_py <= s23_y; s24_pu <= s23_u; s24_pv <= s23_v;
            if s_av(18) = '1' then v_nx := s22_y; else v_nx := s23_y; end if;
            if s_av(20) = '1' then v_pv := s24_py; else v_pv := s23_y; end if;
            v_f := resize(v_nx, 12) + resize(s23_y & '0', 12) + resize(v_pv, 12) + 2;
            s24_y <= v_f(11 downto 2);
            if s_av(18) = '1' then v_nx := s22_u; else v_nx := s23_u; end if;
            if s_av(20) = '1' then v_pv := s24_pu; else v_pv := s23_u; end if;
            v_f := resize(v_nx, 12) + resize(s23_u & '0', 12) + resize(v_pv, 12) + 2;
            s24_u <= v_f(11 downto 2);
            if s_av(18) = '1' then v_nx := s22_v; else v_nx := s23_v; end if;
            if s_av(20) = '1' then v_pv := s24_pv; else v_pv := s23_v; end if;
            v_f := resize(v_nx, 12) + resize(s23_v & '0', 12) + resize(v_pv, 12) + 2;
            s24_v <= v_f(11 downto 2);

            -- t25 .. t27: three stages so the latency divides by four
            s25_y <= s24_y; s25_u <= s24_u; s25_v <= s24_v;
            s26_y <= s25_y; s26_u <= s25_u; s26_v <= s25_v;
            s27_y <= s26_y; s27_u <= s26_u; s27_v <= s26_v;

            -- t28: gate (U and V exchanged for the hardware)
            if s_av(23) = '1' then
                s_out.y <= std_logic_vector(s27_y);
                s_out.u <= std_logic_vector(s27_v);
                s_out.v <= std_logic_vector(s27_u);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(23);
            s_out.field_n <= s_sy(27)(2);
            s_out.vsync_n <= s_sy(27)(1);
            s_out.hsync_n <= s_sy(27)(0);
        end if;
    end process;

    data_out <= s_out;

    ---------------------------------------------------------------------------
    -- Sequencer: once a field, in vertical blanking
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_k  : unsigned(9 downto 0);
        variable v_z  : unsigned(12 downto 0);
        variable v_w  : unsigned(16 downto 0);
        variable v_t  : unsigned(20 downto 0);
        variable v_g  : unsigned(16 downto 0);
        variable v_g0 : unsigned(3 downto 0);
        variable v_q  : unsigned(10 downto 0);
        variable v_zi : integer range 0 to 7;
        variable v_ct, v_ci, v_ck, v_ca : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            v_zi   := to_integer(s_zi);
            s_frst <= '0';

            if s_fld = '1' then
                -- knobs hold inside +-3 counts (they follow freely for the first 15 fields)
                v_k := unsigned(registers_in(0));
                if s_nf /= 15 or f_move(v_k, s_h1) then s_h1 <= v_k; end if;
                v_k := unsigned(registers_in(1));
                if s_nf /= 15 or f_move(v_k, s_h2) then s_h2 <= v_k; end if;
                v_k := unsigned(registers_in(2));
                if s_nf /= 15 or f_move(v_k, s_h3) then s_h3 <= v_k; end if;
                v_k := unsigned(registers_in(3));
                if s_nf /= 15 or f_move(v_k, s_h4) then s_h4 <= v_k; end if;
                v_k := unsigned(registers_in(4));
                if s_nf /= 15 or f_move(v_k, s_h5) then s_h5 <= v_k; end if;
                v_k := unsigned(registers_in(5));
                if s_nf /= 15 or f_move(v_k, s_h6) then s_h6 <= v_k; end if;
                v_k := unsigned(registers_in(7));
                if s_nf /= 15 or f_move(v_k, s_h12) then s_h12 <= v_k; end if;
                if s_nf /= 15 then s_nf <= s_nf + 1; end if;
                s_sw   <= registers_in(6)(4 downto 0);
                s_fcq2 <= s_fcq2 + resize(s_fstep, 12);
                s_st   <= to_unsigned(1, 4);
            else
                case to_integer(s_st) is
                    when 1 =>
                        -- Type: cell width 16 .. 16 + span pixels; Tile 0 .. 127; Words in five; Speed; Video; Run squared
                        s_ml   <= f_mul(signed('0' & s_h1), s_span(2 downto 0));
                        s_mh   <= f_mul(signed('0' & s_h1), s_span(5 downto 3));
                        s_back <= s_h2(9 downto 3);
                        v_z    := resize(s_h3 & "00", 13) + resize(s_h3, 13);
                        s_zone <= v_z(12 downto 10);
                        s_spd  <= s_h4(9 downto 5);
                        s_zi   <= s_h5(9 downto 7);
                        s_vk   <= s_h6(9 downto 5);
                        if s_h6 >= 992 then s_vfull <= '1'; else s_vfull <= '0'; end if;
                        s_tsq  <= f_sqt(s_h12(9 downto 5)) & f_sqt(s_h12(4 downto 0));
                        s_tsm  <= s_h12(9 downto 5) * s_h12(4 downto 0);
                        s_st   <= to_unsigned(2, 4);
                    when 2 =>
                        v_w  := unsigned(resize(s_ml, 17)) + shift_left(unsigned(resize(s_mh, 17)), 3);
                        s_cw <= to_unsigned(16, 7) + resize(v_w(15 downto 10), 7);
                        v_t  := resize(s_tsq, 21) + shift_left(resize(s_tsm, 21), 6);
                        s_t  <= v_t(19 downto 12);
                        if C_PAL(v_zi, 0) = 1 then s_pic <= '1'; else s_pic <= '0'; end if;
                        if C_PAL(v_zi, 1) = 1 then s_viv <= '1'; else s_viv <= '0'; end if;
                        s_ay  <= to_unsigned(C_PAL(v_zi, 2), 10);
                        s_au  <= to_unsigned(C_PAL(v_zi, 3), 10);
                        s_av2 <= to_unsigned(C_PAL(v_zi, 4), 10);
                        s_by  <= to_unsigned(C_PAL(v_zi, 5), 10);
                        s_bu  <= to_unsigned(C_PAL(v_zi, 6), 10);
                        s_bv  <= to_unsigned(C_PAL(v_zi, 7), 10);
                        s_st  <= to_unsigned(3, 4);
                    when 3 =>
                        -- the letter lines for this width; the insets at a word's ends
                        s_cwm1 <= s_cw - 1;
                        s_qa   <= resize(s_cw, 8);
                        s_e0   <= s_cw(6 downto 4);
                        s_e1r  <= s_cw - resize(s_cw(6 downto 4), 7);
                        s_gla  <= f_mul(signed('0' & s_cw), s_apx(2 downto 0));
                        s_glb  <= f_mul(signed('0' & s_cw), s_apx(5 downto 3));
                        s_glc  <= f_mul(signed('0' & s_cw), s_apx(8 downto 6));
                        v_q    := resize(s_t, 11) + resize(s_t(7 downto 2), 11);
                        s_thi  <= v_q;
                        v_q    := resize(s_t, 11) - resize(s_t(7 downto 2), 11);
                        s_tlo  <= v_q;
                        s_dby  <= signed(resize(s_by, 11)) - signed(resize(s_ay, 11));
                        s_dbu  <= signed(resize(s_bu, 11)) - signed(resize(s_au, 11));
                        s_dbv  <= signed(resize(s_bv, 11)) - signed(resize(s_av2, 11));
                        s_st   <= to_unsigned(4, 4);
                    when 4 =>
                        v_g := unsigned(resize(s_gla, 17)) + shift_left(unsigned(resize(s_glb, 17)), 3)
                               + shift_left(unsigned(resize(s_glc, 17)), 6);
                        if v_g(16 downto 7) < 12 then
                            s_gl <= to_unsigned(12, 8);
                        elsif v_g(16 downto 7) > 160 then
                            s_gl <= to_unsigned(160, 8);
                        else
                            s_gl <= v_g(14 downto 7);
                        end if;
                        s_st <= to_unsigned(5, 4);
                    when 5 =>
                        -- 4096 / width; the gap above the letters (a sixteenth, at least a line)
                        s_dcol <= s_qd(9 downto 1);
                        s_qa   <= s_gl;
                        if s_gl(7 downto 4) = 0 then v_g0 := to_unsigned(1, 4); else v_g0 := s_gl(7 downto 4); end if;
                        s_g0   <= v_g0;
                        s_blm1 <= s_gl + resize(v_g0, 8) - 1;
                        s_st   <= to_unsigned(6, 4);
                    when 6 =>
                        -- gain, offset and chroma gain of: the tile, the letters, a turned-round word's letters
                        if s_sw(1) = '0' then
                            if s_sw(3) = '0' then
                                s_gt <= resize(s_back, 8);
                                s_ot <= (others => '0');
                                v_ct := resize(s_back(6 downto 2), 6);
                            else
                                s_gt <= to_unsigned(64, 8) + resize(s_back, 8);
                                s_ot <= resize(s_back(6 downto 1), 8);
                                v_ct := to_unsigned(16, 6) + resize(s_back(6 downto 3), 6);
                            end if;
                            s_gi <= to_unsigned(192, 8); s_oi <= to_unsigned(96, 8); v_ci := to_unsigned(40, 6);
                            s_gk <= to_unsigned(16, 8);  s_ok <= to_unsigned(8, 8);  v_ck := to_unsigned(8, 6);
                        else
                            if s_sw(3) = '0' then
                                s_gt <= resize(s_back, 8);
                                s_ot <= to_unsigned(255, 8) - resize(s_back & '0', 8);
                                v_ct := resize(s_back(6 downto 2), 6);
                            else
                                s_gt <= to_unsigned(16, 8) + resize(s_back(6 downto 1), 8);
                                s_ot <= (others => '0');
                                v_ct := to_unsigned(32, 6);
                            end if;
                            s_gi <= to_unsigned(48, 8); s_oi <= (others => '0');      v_ci := to_unsigned(32, 6);
                            s_gk <= (others => '0');    s_ok <= to_unsigned(255, 8); v_ck := to_unsigned(8, 6);
                        end if;
                        v_ca := to_unsigned(32, 6);
                        if s_viv = '1' then
                            v_ct := v_ct + resize(v_ct(5 downto 1), 6);
                            v_ci := v_ci + resize(v_ci(5 downto 1), 6);
                            v_ck := v_ck + resize(v_ck(5 downto 1), 6);
                            v_ca := to_unsigned(48, 6);
                        end if;
                        s_ct  <= v_ct; s_ci <= v_ci; s_ck <= v_ck; s_cac <= v_ca;
                        s_st  <= to_unsigned(7, 4);
                    when 7 =>
                        s_drow <= s_qd;
                        s_ph   <= s_ph + resize(s_spd, 16);
                        s_st   <= to_unsigned(8, 4);
                    when 8 =>
                        s_frst <= '1';
                        s_st   <= to_unsigned(0, 4);
                    when others =>
                        null;
                end case;
            end if;
        end if;
    end process;

end architecture wordrun;
