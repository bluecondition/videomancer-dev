-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Helm
-- Author:              czartroniks
--
-- Screens from the control rooms of imagined starships: a whole-screen computer
-- interface, drawn fresh every field. A layout engine cuts the screen into
-- panels and gives each one an instrument: banks of buttons and pills with
-- words on them, slider and LED meters, blinking light grids, scrolling text,
-- number and clock readouts, label bars. Sixteen styles change what everything
-- is made of (frames, line or solid, round or square, which instruments, which
-- script, which colours); 64 layouts per style. Every round shape and frame
-- corner has a smooth (antialiased) edge. The camera drives the instruments'
-- values: every light, button, slider and meter reads the picture at its own
-- place on the screen, so the scene shows through as the state of the console.
-- P12 pushes every value on the screen together; past 80 % (display) the room
-- goes to red alert.
--
-- Engine:
--   layout   every vertical blanking a guillotine splitter (hash-driven, a stack
--            in block RAM) cuts a 30 x 16 grid of 64-unit cells (22 x 16 at SD)
--            into at most 32 panels; each panel gets a kind from the style's
--            kind table, pitches, a variant, a colour, a seed. Records go to a
--            table, panel numbers to a cell map.
--   pixel    cell map -> record -> panel-local coordinates (virtual 1080-line
--            units) -> frame (elbow bars, box, brackets, bezel, header, chamfer,
--            hazard) -> element cell (power-of-two pitches, centred) -> one hash
--            per element -> its value: two triangle LFOs, mixed toward the
--            camera at the element's centre by Camera, plus P12's offset.
--   edges    rounded bodies, pills, circles and the frames' curved corners all
--            take one distance per pixel, in eighths of a unit: the largest of
--            8 mx + mn, 7 mx + 4 mn and 45 (mx + mn) / 8 (within -1.2 % ..
--            +0.8 % of the true distance). Its signed distance to the outer
--            and the inner edge gives a coverage ramp one pixel wide (in
--            eighths) at 1080 lines and about one at 720 and SD; square
--            shapes stay crisp.
--   text     a word table and an original 5 x 7 font in block RAM (drawn from
--            a 3 x 3 node lattice of strokes, arcs and dots), with two alien
--            scripts; captions on buttons and label bars, digits and hex in
--            the readouts. Wide element state crosses the value / text stages
--            in a block-RAM delay ring.
--   camera   luma averaged into 32 x 32-unit cells (two sample lines a cell
--            row, a one-pole filter along the line), written in horizontal
--            blanking (no read collision with the display).
--   output   two reads of the palette table (16 palettes x 4 levels x 8
--            colours; U/V swapped at the output for the hardware): the colour
--            in front of an edge and the one behind it, luma blended by the
--            coverage, chroma from the larger share; scanlines by level,
--            [1 2 2 2 1] / 8 chroma smoothing (HD HDMI bars; luma left sharp
--            for crisp text), blanked outside a generated parity-locked avid.
--
-- Latency: 36 clocks in every mode. processing_delay_clks = 36.
--
-- Register map:
--   registers_in(0)    K1 Style    16 styles
--   registers_in(1)    K2 Layout   64 layouts per style
--   registers_in(2)    K3 Density  few big panels .. many small ones
--   registers_in(3)    K4 Colour   1 = the style's own palette, then the other 15
--   registers_in(4)    K5 Motion   animation speed (blink, scroll, LFOs)
--   registers_in(5)    K6 Camera   camera (or Osc) strength on every value
--   registers_in(6)(0) S7  Script  native / swapped (Latin <-> alien)
--   registers_in(6)(1) S8  Fill    native / inverse (solid <-> outline)
--   registers_in(6)(2) S9  Labels  on / off
--   registers_in(6)(3) S10 Corners native / swapped (square <-> round controls)
--   registers_in(6)(4) S11 Source  Video / Osc
--   registers_in(7)    P12 Level   every control value at once; top = red alert
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture helm of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 36;

    -- panel kinds
    constant K_BTN : unsigned(2 downto 0) := "000";
    constant K_MTR : unsigned(2 downto 0) := "001";
    constant K_LIT : unsigned(2 downto 0) := "010";
    constant K_TXT : unsigned(2 downto 0) := "011";
    constant K_RDO : unsigned(2 downto 0) := "110";
    constant K_BAR : unsigned(2 downto 0) := "111";

    ---------------------------------------------------------------------------
    -- Helpers
    ---------------------------------------------------------------------------
    function f_tri(p : unsigned(8 downto 0)) return unsigned is
    begin
        if p(8) = '1' then
            return not p(7 downto 0);
        else
            return p(7 downto 0);
        end if;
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

    -- the three rounds of the 16-bit hash (spot-checked: every bit's neighbour
    -- correlation <= 0.11 over 32 x 64 element grids)
    function f_h1(k : unsigned(15 downto 0)) return unsigned is
        variable t : unsigned(15 downto 0);
    begin
        t := k xor x"5A3C";
        return t + shift_left(t, 3);
    end function;

    function f_h2(h : unsigned(15 downto 0)) return unsigned is
        variable t : unsigned(15 downto 0);
    begin
        t := h xor shift_right(h, 6);
        return t + shift_left(t, 9) + x"2D71";
    end function;

    function f_h3(h : unsigned(15 downto 0)) return unsigned is
        variable t, u : unsigned(15 downto 0);
    begin
        t := h xor shift_right(h, 5);
        u := t + shift_left(t, 2);
        return u xor shift_right(u, 8);
    end function;

    -- a 6-bit square (frame corners)
    function f_m4(a : unsigned; b : unsigned(3 downto 0)) return unsigned is
        constant n : natural := a'length;
        variable acc : unsigned(n + 3 downto 0);
    begin
        acc := (others => '0');
        for i in 0 to 3 loop
            if b(i) = '1' then
                acc := acc + shift_left(resize(a, n + 4), i);
            end if;
        end loop;
        return acc;
    end function;

    -- seven-segment / alien / Latin mapping of a glyph code
    function f_map(c : unsigned(6 downto 0); al : std_logic; ab : std_logic; s7 : std_logic) return unsigned is
        variable r : unsigned(6 downto 0);
    begin
        r := c;
        if c /= 0 and al = '1' then
            r(6) := '1';
            r(5) := ab;
        elsif s7 = '1' and c >= 27 and c <= 36 then
            r := c + 24;
        end if;
        return r;
    end function;

    -- a decimal digit from a nibble: (10 n) / 16, as a table
    type t_dig is array (0 to 15) of natural range 0 to 9;
    constant C_DIG : t_dig := (0, 0, 1, 1, 2, 3, 3, 4, 5, 5, 6, 6, 7, 8, 8, 9);
    function f_dig(n : unsigned(3 downto 0)) return unsigned is
    begin
        return to_unsigned(C_DIG(to_integer(n)), 4);
    end function;

    function f_b(b : boolean) return std_logic is
    begin
        if b then return '1'; else return '0'; end if;
    end function;

    ---------------------------------------------------------------------------
    -- Tables
    ---------------------------------------------------------------------------
    -- @TABLES_BEGIN
    -- generated by .helm_work/gen_tables.py: do not edit by hand
    type t_font is array (0 to 1023) of std_logic_vector(7 downto 0);
    constant C_FONT : t_font := (
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"3E", x"22", x"22", x"3E", x"22", x"22", x"22", x"00",
        x"0E", x"12", x"12", x"3E", x"22", x"22", x"3E", x"00", x"3E", x"02", x"02", x"02", x"02", x"02", x"3E", x"00",
        x"0E", x"12", x"12", x"22", x"12", x"12", x"0E", x"00", x"3E", x"02", x"02", x"0E", x"02", x"02", x"3E", x"00",
        x"3E", x"02", x"02", x"0E", x"02", x"02", x"02", x"00", x"3E", x"02", x"02", x"3A", x"22", x"22", x"3E", x"00",
        x"22", x"22", x"22", x"3E", x"22", x"22", x"22", x"00", x"3E", x"08", x"08", x"08", x"08", x"08", x"3E", x"00",
        x"20", x"20", x"20", x"22", x"22", x"22", x"3E", x"00", x"22", x"12", x"12", x"0E", x"12", x"12", x"22", x"00",
        x"02", x"02", x"02", x"02", x"02", x"02", x"3E", x"00", x"22", x"36", x"36", x"2A", x"22", x"22", x"22", x"00",
        x"22", x"26", x"26", x"2A", x"32", x"32", x"22", x"00", x"3E", x"22", x"22", x"22", x"22", x"22", x"3E", x"00",
        x"3E", x"22", x"22", x"3E", x"02", x"02", x"02", x"00", x"3E", x"22", x"22", x"2A", x"32", x"32", x"3E", x"00",
        x"3E", x"22", x"22", x"3E", x"12", x"12", x"22", x"00", x"3E", x"02", x"02", x"0E", x"10", x"10", x"3E", x"00",
        x"3E", x"08", x"08", x"08", x"08", x"08", x"08", x"00", x"22", x"22", x"22", x"22", x"22", x"22", x"3E", x"00",
        x"22", x"22", x"22", x"22", x"14", x"14", x"08", x"00", x"22", x"22", x"22", x"2A", x"36", x"36", x"22", x"00",
        x"22", x"14", x"14", x"08", x"14", x"14", x"22", x"00", x"22", x"14", x"14", x"08", x"08", x"08", x"08", x"00",
        x"3E", x"10", x"10", x"08", x"04", x"04", x"3E", x"00", x"3E", x"32", x"32", x"2A", x"26", x"26", x"3E", x"00",
        x"08", x"0C", x"0C", x"0A", x"08", x"08", x"08", x"00", x"3E", x"20", x"20", x"3E", x"02", x"02", x"3E", x"00",
        x"3E", x"20", x"20", x"38", x"20", x"20", x"3E", x"00", x"22", x"22", x"22", x"3E", x"20", x"20", x"20", x"00",
        x"3E", x"02", x"02", x"3E", x"20", x"20", x"3E", x"00", x"3E", x"02", x"02", x"3E", x"22", x"22", x"3E", x"00",
        x"3E", x"10", x"10", x"08", x"08", x"08", x"08", x"00", x"3E", x"22", x"22", x"3E", x"22", x"22", x"3E", x"00",
        x"3E", x"22", x"22", x"3E", x"20", x"20", x"3E", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"08", x"00",
        x"00", x"00", x"08", x"00", x"08", x"00", x"00", x"00", x"00", x"00", x"00", x"3E", x"00", x"00", x"00", x"00",
        x"20", x"10", x"10", x"08", x"04", x"04", x"02", x"00", x"08", x"08", x"08", x"3E", x"08", x"08", x"08", x"00",
        x"00", x"00", x"00", x"3E", x"00", x"00", x"3E", x"00", x"22", x"12", x"12", x"2A", x"24", x"24", x"22", x"00",
        x"2A", x"2A", x"2A", x"3E", x"2A", x"2A", x"2A", x"00", x"08", x"04", x"04", x"02", x"04", x"04", x"08", x"00",
        x"08", x"10", x"10", x"20", x"10", x"10", x"08", x"00", x"0E", x"02", x"02", x"02", x"02", x"02", x"0E", x"00",
        x"38", x"20", x"20", x"20", x"20", x"20", x"38", x"00", x"2A", x"1C", x"1C", x"08", x"1C", x"1C", x"2A", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"3E", x"00", x"3E", x"22", x"22", x"22", x"22", x"22", x"3E", x"00",
        x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"00", x"3E", x"20", x"20", x"3E", x"02", x"02", x"3E", x"00",
        x"3E", x"20", x"20", x"3E", x"20", x"20", x"3E", x"00", x"22", x"22", x"22", x"3E", x"20", x"20", x"20", x"00",
        x"3E", x"02", x"02", x"3E", x"20", x"20", x"3E", x"00", x"3E", x"02", x"02", x"3E", x"22", x"22", x"3E", x"00",
        x"3E", x"20", x"20", x"20", x"20", x"20", x"20", x"00", x"3E", x"22", x"22", x"3E", x"22", x"22", x"3E", x"00",
        x"3E", x"22", x"22", x"3E", x"20", x"20", x"3E", x"00", x"3E", x"3E", x"3E", x"3E", x"3E", x"3E", x"3E", x"00",
        x"00", x"00", x"1C", x"1C", x"1C", x"00", x"00", x"00", x"00", x"00", x"00", x"08", x"14", x"14", x"3E", x"00",
        x"02", x"04", x"04", x"0A", x"02", x"02", x"0E", x"00", x"08", x"14", x"14", x"3A", x"10", x"10", x"08", x"00",
        x"02", x"04", x"04", x"0A", x"16", x"16", x"22", x"00", x"02", x"04", x"04", x"08", x"0C", x"0C", x"0E", x"00",
        x"28", x"18", x"18", x"28", x"00", x"00", x"0E", x"00", x"38", x"08", x"08", x"0A", x"02", x"02", x"0E", x"00",
        x"02", x"04", x"04", x"0A", x"0C", x"0C", x"0A", x"00", x"02", x"02", x"02", x"22", x"10", x"10", x"3E", x"00",
        x"0E", x"14", x"14", x"28", x"04", x"04", x"02", x"00", x"20", x"20", x"20", x"22", x"24", x"24", x"28", x"00",
        x"28", x"18", x"18", x"08", x"00", x"00", x"0E", x"00", x"3E", x"00", x"00", x"02", x"04", x"04", x"08", x"00",
        x"20", x"10", x"10", x"08", x"14", x"14", x"3A", x"00", x"0E", x"00", x"00", x"0A", x"06", x"06", x"0A", x"00",
        x"20", x"20", x"20", x"38", x"04", x"04", x"0E", x"00", x"0A", x"06", x"06", x"02", x"00", x"00", x"38", x"00",
        x"02", x"04", x"04", x"08", x"10", x"10", x"38", x"00", x"08", x"0C", x"0C", x"0A", x"12", x"12", x"22", x"00",
        x"08", x"10", x"10", x"20", x"10", x"10", x"38", x"00", x"0A", x"06", x"06", x"3A", x"04", x"04", x"02", x"00",
        x"28", x"30", x"30", x"28", x"10", x"10", x"08", x"00", x"08", x"04", x"04", x"02", x"02", x"02", x"3E", x"00",
        x"38", x"0C", x"0C", x"0E", x"04", x"04", x"08", x"00", x"20", x"30", x"30", x"2A", x"02", x"02", x"02", x"00",
        x"20", x"30", x"30", x"28", x"30", x"30", x"20", x"00", x"0E", x"10", x"10", x"28", x"04", x"04", x"02", x"00",
        x"38", x"10", x"10", x"20", x"20", x"20", x"38", x"00", x"3A", x"02", x"02", x"02", x"02", x"02", x"02", x"00",
        x"02", x"04", x"04", x"08", x"14", x"14", x"22", x"00", x"0E", x"02", x"02", x"02", x"02", x"02", x"3A", x"00",
        x"0E", x"10", x"10", x"28", x"10", x"10", x"20", x"00", x"08", x"04", x"04", x"0E", x"08", x"08", x"08", x"00",
        x"1C", x"2A", x"2A", x"2A", x"22", x"22", x"1C", x"00", x"1C", x"22", x"3E", x"3E", x"1E", x"02", x"0C", x"00",
        x"0C", x"02", x"02", x"22", x"22", x"22", x"1C", x"00", x"18", x"20", x"20", x"2A", x"2A", x"2A", x"1C", x"00",
        x"1C", x"2A", x"2A", x"2A", x"28", x"28", x"18", x"00", x"1E", x"26", x"26", x"2A", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"2E", x"22", x"22", x"1C", x"00", x"18", x"20", x"20", x"3E", x"20", x"20", x"18", x"00",
        x"1C", x"22", x"22", x"2A", x"2A", x"2A", x"1C", x"00", x"1C", x"2A", x"2A", x"2A", x"0A", x"0A", x"0C", x"00",
        x"0E", x"06", x"06", x"2A", x"22", x"22", x"1C", x"00", x"18", x"20", x"20", x"2E", x"22", x"22", x"1C", x"00",
        x"1C", x"22", x"22", x"3E", x"20", x"20", x"18", x"00", x"1C", x"2A", x"2A", x"2A", x"00", x"00", x"00", x"00",
        x"00", x"00", x"1C", x"3E", x"3E", x"22", x"1C", x"00", x"18", x"20", x"20", x"20", x"20", x"20", x"18", x"00",
        x"3C", x"22", x"22", x"2E", x"22", x"22", x"1C", x"00", x"1E", x"22", x"22", x"3E", x"02", x"02", x"0C", x"00",
        x"0C", x"0A", x"0A", x"2A", x"22", x"22", x"3C", x"00", x"18", x"20", x"3C", x"3E", x"3E", x"22", x"1E", x"00",
        x"1E", x"22", x"22", x"22", x"20", x"20", x"18", x"00", x"1C", x"22", x"22", x"2A", x"28", x"28", x"28", x"00",
        x"0A", x"0A", x"0A", x"2A", x"2A", x"2A", x"1C", x"00", x"3A", x"24", x"24", x"28", x"20", x"20", x"18", x"00",
        x"1E", x"22", x"3E", x"3E", x"3E", x"22", x"1C", x"00", x"1C", x"22", x"22", x"22", x"02", x"02", x"0E", x"00",
        x"0C", x"02", x"02", x"2A", x"2A", x"2A", x"1E", x"00", x"38", x"28", x"28", x"2A", x"2A", x"2A", x"1C", x"00",
        x"1E", x"26", x"26", x"2A", x"20", x"20", x"1E", x"00", x"3C", x"22", x"22", x"2E", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"3E", x"22", x"22", x"3C", x"00", x"18", x"28", x"28", x"28", x"20", x"20", x"38", x"00");
    type t_words is array (0 to 511) of natural range 0 to 127;
    constant C_WORDS : t_words := (
        19, 8, 9, 5, 12, 4, 19, 0, 18, 5, 1, 3, 20, 15, 18, 0,
        19, 5, 14, 19, 15, 18, 19, 0, 20, 8, 18, 21, 19, 20, 0, 0,
        15, 18, 2, 9, 20, 0, 0, 0, 22, 5, 3, 20, 15, 18, 0, 0,
        16, 12, 1, 19, 13, 1, 0, 0, 15, 24, 25, 7, 5, 14, 0, 0,
        8, 21, 12, 12, 0, 0, 0, 0, 5, 14, 7, 9, 14, 5, 19, 0,
        16, 15, 23, 5, 18, 0, 0, 0, 1, 21, 24, 0, 0, 0, 0, 0,
        3, 15, 13, 13, 19, 0, 0, 0, 14, 1, 22, 0, 0, 0, 0, 0,
        20, 1, 18, 7, 5, 20, 0, 0, 18, 1, 14, 7, 5, 0, 0, 0,
        12, 15, 3, 11, 0, 0, 0, 0, 19, 20, 1, 20, 21, 19, 0, 0,
        1, 12, 5, 18, 20, 0, 0, 0, 19, 25, 19, 20, 5, 13, 19, 0,
        3, 15, 18, 5, 0, 0, 0, 0, 6, 21, 5, 12, 0, 0, 0, 0,
        3, 15, 15, 12, 1, 14, 20, 0, 19, 5, 3, 20, 15, 18, 0, 0,
        4, 15, 3, 11, 9, 14, 7, 0, 19, 3, 1, 14, 0, 0, 0, 0,
        19, 9, 7, 14, 1, 12, 0, 0, 12, 1, 19, 5, 18, 0, 0, 0,
        7, 18, 1, 22, 9, 20, 25, 0, 16, 21, 12, 19, 5, 0, 0, 0,
        13, 1, 20, 18, 9, 24, 0, 0, 3, 1, 18, 7, 15, 0, 0, 0,
        1, 9, 18, 12, 15, 3, 11, 0, 8, 1, 20, 3, 8, 0, 0, 0,
        18, 1, 4, 1, 18, 0, 0, 0, 19, 15, 14, 1, 18, 0, 0, 0,
        2, 5, 1, 3, 15, 14, 0, 0, 20, 18, 1, 3, 11, 0, 0, 0,
        8, 5, 1, 4, 9, 14, 7, 0, 16, 9, 20, 3, 8, 0, 0, 0,
        25, 1, 23, 0, 0, 0, 0, 0, 18, 15, 12, 12, 0, 0, 0, 0,
        22, 5, 12, 15, 3, 9, 20, 25, 1, 12, 20, 9, 20, 21, 4, 5,
        2, 5, 1, 18, 9, 14, 7, 0, 4, 5, 6, 12, 5, 3, 20, 0,
        6, 9, 5, 12, 4, 0, 0, 0, 16, 8, 1, 19, 5, 0, 0, 0,
        9, 15, 14, 9, 26, 5, 18, 0, 4, 1, 20, 1, 0, 0, 0, 0,
        13, 5, 13, 15, 18, 25, 0, 0, 16, 18, 15, 2, 5, 0, 0, 0,
        19, 8, 21, 20, 20, 12, 5, 0, 8, 25, 16, 5, 18, 0, 0, 0,
        21, 16, 12, 9, 14, 11, 0, 0, 18, 5, 12, 1, 25, 0, 0, 0,
        15, 14, 12, 9, 14, 5, 0, 0, 19, 20, 1, 14, 4, 2, 25, 0,
        15, 22, 5, 18, 18, 9, 4, 5, 13, 1, 14, 21, 1, 12, 0, 0,
        16, 18, 5, 19, 19, 21, 18, 5, 6, 12, 21, 24, 0, 0, 0, 0,
        3, 8, 1, 18, 7, 5, 0, 0, 4, 18, 9, 22, 5, 0, 0, 0);
    type t_pal is array (0 to 511) of natural range 0 to 1073741823;
    constant C_PAL : t_pal := (
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        226978352, 224935443, 216577529, 248985117, 187156013, 106443269, 216447544, 249008664,
        387372641, 381188646, 364472818, 430336570, 306678362, 145253898, 366310000, 430383665,
        707111618, 694742603, 661310947, 793040499, 544674483, 222874132, 664985311, 793132642,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        220639797, 229023279, 203871809, 248975904, 170336817, 92785164, 229023279, 249007632,
        373645930, 390412894, 340109954, 430317121, 273039970, 118985240, 390412894, 430381600,
        680705749, 714240701, 612586244, 793000578, 477396676, 170336817, 714240701, 793128513,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        193462784, 156728930, 248950298, 153697752, 192376253, 107479552, 249037312, 203871809,
        319291904, 245824196, 430266932, 238713265, 317118842, 147325440, 430440960, 340109954,
        571998720, 422966152, 792901224, 409793890, 567651572, 225968640, 793248256, 612586244,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        165112412, 245791268, 203871809, 224880048, 249037312, 90697230, 245791268, 249037312,
        262591160, 423948871, 340109954, 382126433, 430440960, 113760796, 423948871, 430440960,
        456501104, 781311630, 612586244, 697666754, 793248256, 159888952, 781311630, 793248256,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        193423905, 203960777, 220680738, 170442259, 157784633, 102241788, 233320905, 249004562,
        319215170, 341336466, 373726788, 273250854, 247935602, 136849912, 399008146, 430376484,
        570796675, 615039268, 679819911, 477818444, 429286117, 206065136, 730382628, 793119303,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        217527724, 182936004, 248999378, 159872458, 249020908, 84401652, 223824306, 249029110,
        367421784, 298239368, 430365091, 252111252, 430408151, 101169640, 380014947, 430425581,
        667210927, 527796496, 793097542, 436589864, 793182638, 135753169, 691346630, 793217498,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        212384195, 246968788, 249037312, 170465741, 210191932, 86518264, 249057760, 249037312,
        357135750, 426303912, 430440960, 273297818, 352750200, 105401840, 430481857, 430440960,
        647686413, 783924559, 793248256, 477913395, 638915313, 143170015, 793329026, 793248256,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        154624611, 220639797, 249037312, 248934941, 204000693, 87549451, 232183341, 249037312,
        241615558, 373645930, 430440960, 430236218, 340367722, 107465238, 396733018, 430440960,
        416646028, 680705749, 793248256, 792839795, 613102805, 147296812, 726880948, 793248256,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        212337152, 207031870, 249037312, 243726885, 173496918, 96993792, 217520696, 249037312,
        355992064, 346430077, 430440960, 420869706, 279360172, 125305344, 367406703, 430440960,
        644350464, 626275066, 793248256, 774105747, 491085657, 182977024, 666131166, 793248256,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        172529238, 229153188, 248950298, 162081294, 223847847, 82326021, 229153188, 249037312,
        278473389, 390671687, 430266932, 256528925, 380062030, 97018378, 390671687, 430440960,
        489314138, 714758286, 792901224, 445425210, 693539997, 126402067, 714758286, 793248256,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        249031169, 165112412, 229023279, 201808331, 249037312, 116912640, 249031169, 249037312,
        430428674, 262591160, 390412894, 334934422, 430440960, 166192641, 430428674, 430440960,
        793222660, 456501104, 714240701, 602235180, 793248256, 265800194, 793222660, 793248256,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        194521532, 224880048, 248958489, 208192956, 179817042, 86509042, 229088686, 249037312,
        321409400, 382126433, 430283314, 348752248, 292000419, 106432997, 389495132, 430440960,
        574135536, 697666754, 792931939, 629870833, 517414726, 145233354, 711356601, 793248256,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        168321466, 221784468, 181928368, 249042382, 237406761, 87561714, 240656816, 249039337,
        269009268, 375935273, 296223072, 430451099, 407180882, 107489764, 413679967, 430445010,
        471432423, 685285458, 525862081, 793268534, 747776677, 148393416, 760773822, 793257381,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        249037312, 196665926, 225911226, 229152184, 248965656, 82313728, 225911226, 249037312,
        430440960, 325697164, 384189812, 390670703, 430297647, 96993792, 384189812, 430440960,
        793248256, 582712089, 701794535, 714757342, 792961630, 125305344, 701794535, 793248256,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        187185741, 210191932, 170465820, 212384195, 248979989, 84418057, 223880755, 249039371,
        305689242, 352750200, 273296953, 357135750, 430326314, 100153874, 380127846, 430445078,
        543743796, 638915313, 480008818, 647686413, 793018964, 132674083, 691574477, 793256491,
        67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664, 67633664,
        156728930, 176656980, 249037312, 216512056, 118985300, 80209429, 196584006, 249037312,
        245824196, 285680296, 430440960, 366439024, 170335912, 92785194, 325535372, 430440960,
        422966152, 503725903, 793248256, 665245407, 274086737, 118985300, 584485655, 793248256);
    type t_style is array (0 to 15) of std_logic_vector(63 downto 0);
    constant C_STYLE : t_style := (
        x"0003837F83202990",  --  1 starship
        x"0002A08C8B2B0A31",  --  2 tactical
        x"00060764404930C2",  --  3 sixties
        x"000480F2F13B2A33",  --  4 targeting
        x"000311029B092D84",  --  5 alien
        x"0002C47CCB6D8055",  --  6 terminal
        x"000300E4C1240B66",  --  7 glass
        x"00049A9EB624C677",  --  8 engineering
        x"000306AC09CD8A28",  --  9 fleet
        x"0003013C894053A9",  -- 10 neon
        x"0007E617824929CA",  -- 11 mainframe
        x"000304865E3B08AB",  -- 12 medical
        x"0002A102CE49298C",  -- 13 sonar
        x"0001028676C4AA3D",  -- 14 cockpit
        x"0004C93DC128550E",  -- 15 synth
        x"00054AF68ECDAA0F");  -- 16 hunter
    -- @TABLES_END

    -- frame margins by style: left, top, left + right, top + bottom (they follow the frame type and stroke)
    type t_marg is array (0 to 15) of unsigned(25 downto 0);
    function f_margins return t_marg is
        variable r  : t_marg;
        variable sv : std_logic_vector(63 downto 0);
        variable t, ml, mt, mlr, mtb : natural;
    begin
        for i in 0 to 15 loop
            sv := C_STYLE(i);
            case sv(14 downto 13) is
                when "00"   => t := 3;
                when "01"   => t := 4;
                when "10"   => t := 6;
                when others => t := 8;
            end case;
            case sv(6 downto 4) is
                when "001"                 => ml := 52;     mt := 32; mlr := 60;        mtb := 40;       -- elbow
                when "010" | "011" | "110" => ml := 10 + t; mt := 18 + t; mlr := 20 + 2 * t; mtb := 28 + 2 * t;
                when "100"                 => ml := 12;     mt := 28; mlr := 24;        mtb := 40;       -- bezel
                when "101"                 => ml := 10 + t; mt := 32; mlr := 20 + 2 * t; mtb := 42 + t;   -- header
                when "111"                 => ml := 10 + 2 * t; mt := 32; mlr := 20 + 4 * t; mtb := 42 + 2 * t;   -- hazard
                when others                => ml := 8;      mt := 8;  mlr := 16;        mtb := 16;
            end case;
            r(i) := to_unsigned(ml, 6) & to_unsigned(mt, 6) & to_unsigned(mlr, 7) & to_unsigned(mtb, 7);
        end loop;
        return r;
    end function;
    constant C_MARG : t_marg := f_margins;
    -- generator by Density: the largest split size and the pitch-shrink threshold
    type t_dg is array (0 to 15) of natural range 0 to 255;
    function f_smax return t_dg is
        variable r : t_dg;
    begin
        for d in 0 to 15 loop r(d) := 12 - (d * 10) / 16; end loop;
        return r;
    end function;
    function f_psp return t_dg is
        variable r : t_dg;
    begin
        for d in 0 to 15 loop r(d) := 48 + d * 12; end loop;
        return r;
    end function;
    constant C_SMAX : t_dg := f_smax;
    constant C_PSP  : t_dg := f_psp;

    -- ring band styles: 4 sets x 4 picks (0 empty, 1 thin, 2 solid, 3 arc, 4 dashes, 5 ticks, 6 dots, 7 double)
    type t_sm is array (0 to 7) of natural range 0 to 15;
    constant C_SM : t_sm := (8, 8, 5, 11, 4, 12, 6, 10);

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_cm  is array (0 to 511) of std_logic_vector(7 downto 0);
    type t_rec is array (0 to 255) of std_logic_vector(47 downto 0);
    type t_stk is array (0 to 255) of std_logic_vector(17 downto 0);
    type t_cam is array (0 to 2047) of std_logic_vector(7 downto 0);
    type t_rb  is array (0 to 255) of std_logic_vector(7 downto 0);
    type t_ctx is array (0 to 255) of std_logic_vector(63 downto 0);
    signal r_cm  : t_cm  := (others => (others => '0'));
    signal r_rec : t_rec := (others => (others => '0'));
    signal r_stk : t_stk := (others => (others => '0'));
    signal r_cam : t_cam := (others => (others => '0'));
    signal r_rb  : t_rb  := (others => (others => '0'));
    signal r_ctx : t_ctx := (others => (others => '0'));
    attribute no_rw_check : boolean;
    attribute no_rw_check of r_cm  : signal is true;
    attribute no_rw_check of r_rec : signal is true;
    attribute no_rw_check of r_stk : signal is true;
    attribute no_rw_check of r_cam : signal is true;
    attribute no_rw_check of r_rb  : signal is true;
    attribute no_rw_check of r_ctx : signal is true;

    signal cm_we   : std_logic := '0';
    signal cm_wa   : unsigned(8 downto 0) := (others => '0');
    signal cm_wd   : std_logic_vector(7 downto 0) := (others => '0');
    signal cm_ra   : unsigned(8 downto 0) := (others => '0');
    signal cm_q    : std_logic_vector(7 downto 0) := (others => '0');
    signal rec_we  : std_logic := '0';
    signal rec_wa  : unsigned(4 downto 0) := (others => '0');
    signal rec_wd  : std_logic_vector(47 downto 0) := (others => '0');
    signal rec_ra  : unsigned(4 downto 0) := (others => '0');
    signal rec_q   : std_logic_vector(47 downto 0) := (others => '0');
    signal stk_we  : std_logic := '0';
    signal stk_wa  : unsigned(3 downto 0) := (others => '0');
    signal stk_wd  : std_logic_vector(17 downto 0) := (others => '0');
    signal stk_ra  : unsigned(3 downto 0) := (others => '0');
    signal stk_q   : std_logic_vector(17 downto 0) := (others => '0');
    signal cam_we  : std_logic := '0';
    signal cam_wa  : unsigned(10 downto 0) := (others => '0');
    signal cam_wd  : std_logic_vector(7 downto 0) := (others => '0');
    signal cam_ra  : unsigned(10 downto 0) := (others => '0');
    signal cam_q   : std_logic_vector(7 downto 0) := (others => '0');
    signal rb_we   : std_logic := '0';
    signal rb_wa   : unsigned(5 downto 0) := (others => '0');
    signal rb_wd   : std_logic_vector(7 downto 0) := (others => '0');
    signal rb_ra   : unsigned(5 downto 0) := (others => '0');
    signal rb_q    : std_logic_vector(7 downto 0) := (others => '0');
    signal ctx_wp  : unsigned(7 downto 0) := (others => '0');
    signal ctx_ra  : unsigned(7 downto 0) := (others => '0');
    signal ctx_in  : std_logic_vector(63 downto 0) := (others => '0');
    signal ctx_q   : std_logic_vector(63 downto 0) := (others => '0');
    signal gl_ra   : unsigned(9 downto 0) := (others => '0');
    signal gl_q    : std_logic_vector(7 downto 0) := (others => '0');
    signal word_ra : unsigned(8 downto 0) := (others => '0');
    signal word_q  : std_logic_vector(6 downto 0) := (others => '0');
    signal pal_ra  : unsigned(8 downto 0) := (others => '0');
    signal pal_q   : std_logic_vector(31 downto 0) := (others => '0');
    signal pal2_ra : unsigned(8 downto 0) := (others => '0');
    signal pal2_q  : std_logic_vector(31 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_sd      : std_logic := '0';
    signal s_aam     : unsigned(1 downto 0) := "00";   -- edge ramp: 0 1080 lines, 1 720, 2 SD
    signal s_vstep_x : unsigned(2 downto 0) := "010";
    signal s_vstep_y : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_wm1     : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_fps     : unsigned(5 downto 0) := to_unsigned(59, 6);
    signal s_ncols   : unsigned(4 downto 0) := to_unsigned(30, 5);
    signal s_wl      : unsigned(10 downto 0) := to_unsigned(1920, 11);
    signal s_ox      : unsigned(4 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start, fixed-width end)
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Raster
    ---------------------------------------------------------------------------
    signal d_vx   : unsigned(12 downto 0) := (others => '0');
    signal c_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_av   : std_logic_vector(31 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_lpar : std_logic := '0';
    type t_sy is array (1 to 35) of std_logic_vector(2 downto 0);
    signal s_sy   : t_sy := (others => (others => '1'));

    ---------------------------------------------------------------------------
    -- Controls and per-field state
    ---------------------------------------------------------------------------
    signal s_nf   : unsigned(3 downto 0) := (others => '0');
    signal s_h1, s_h2, s_h3, s_h4, s_h5, s_h6 : unsigned(9 downto 0) := (others => '0');
    signal s_g12  : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_fc   : unsigned(15 downto 0) := (others => '0');
    signal s_t    : unsigned(23 downto 0) := (others => '0');
    signal s_fdiv : unsigned(5 downto 0) := (others => '0');
    signal m_s1, m_s10, m_m1, m_m10, m_h1, m_h10 : unsigned(3 downto 0) := (others => '0');
    signal c_d0, c_d1, c_d2, c_d3 : unsigned(3 downto 0) := (others => '0');
    signal s_gdel : unsigned(3 downto 0) := (others => '0');
    signal s_gst  : std_logic := '0';

    signal s_sty  : unsigned(3 downto 0) := (others => '0');
    signal s_lay  : unsigned(5 downto 0) := (others => '0');
    signal s_dens : unsigned(3 downto 0) := (others => '0');
    signal s_colr : unsigned(3 downto 0) := (others => '0');
    signal st_pal : unsigned(3 downto 0) := (others => '0');
    signal st_ft  : unsigned(2 downto 0) := (others => '0');
    signal st_rnd : unsigned(1 downto 0) := (others => '0');
    signal st_fill: unsigned(1 downto 0) := (others => '0');
    signal st_g2  : unsigned(3 downto 0) := to_unsigned(4, 4);
    signal st_t   : unsigned(3 downto 0) := to_unsigned(4, 4);
    signal st_kt  : std_logic_vector(23 downto 0) := (others => '0');
    signal st_pb  : unsigned(1 downto 0) := (others => '0');
    signal st_sb  : unsigned(1 downto 0) := (others => '0');
    signal st_font: unsigned(1 downto 0) := (others => '0');
    signal st_bg  : unsigned(1 downto 0) := (others => '0');
    signal st_lab : unsigned(1 downto 0) := (others => '0');
    signal s_flab, s_elab : std_logic := '0';
    signal st_blk : unsigned(3 downto 0) := (others => '0');
    signal st_ml, st_mt : unsigned(5 downto 0) := to_unsigned(8, 6);
    signal st_mlr, st_mtb : unsigned(6 downto 0) := to_unsigned(16, 7);
    signal st_g21 : unsigned(4 downto 0) := to_unsigned(5, 5);    -- g2 + 1
    signal st_g220: unsigned(4 downto 0) := to_unsigned(24, 5);   -- g2 + 20
    signal st_al, st_ab, st_s7 : std_logic := '0';
    signal s_inv, s_labs, s_osc : std_logic := '0';
    signal s_spd  : unsigned(9 downto 0) := to_unsigned(128, 10);
    signal s_k6   : unsigned(5 downto 0) := to_unsigned(32, 6);
    signal s_off  : signed(9 downto 0) := (others => '0');
    signal s_alert: std_logic := '0';
    signal s_palx : unsigned(3 downto 0) := (others => '0');
    signal s_smax : unsigned(3 downto 0) := to_unsigned(12, 4);
    signal s_psp  : unsigned(7 downto 0) := to_unsigned(48, 8);
    signal s_gseed: unsigned(15 downto 0) := (others => '0');
    signal s_a    : unsigned(19 downto 0) := (others => '0');   -- animation time

    ---------------------------------------------------------------------------
    -- Layout generator
    ---------------------------------------------------------------------------
    signal g_st   : unsigned(4 downto 0) := (others => '0');
    attribute fsm_encoding : string;
    attribute fsm_encoding of g_st : signal is "none";
    signal g_x    : unsigned(4 downto 0) := (others => '0');
    signal g_y    : unsigned(3 downto 0) := (others => '0');
    signal g_w    : unsigned(4 downto 0) := (others => '0');   -- width - 1
    signal g_h    : unsigned(3 downto 0) := (others => '0');   -- height - 1
    signal g_sp   : unsigned(4 downto 0) := (others => '0');
    signal g_n    : unsigned(5 downto 0) := (others => '0');
    signal g_step : unsigned(5 downto 0) := (others => '0');
    signal g_hh   : unsigned(15 downto 0) := (others => '0');
    signal g_leaf : std_logic := '0';
    signal g_vert : std_logic := '0';
    signal g_len  : unsigned(4 downto 0) := (others => '0');
    signal g_pos  : unsigned(4 downto 0) := (others => '0');
    signal g_kind : unsigned(2 downto 0) := (others => '0');
    signal g_or, g_frm : std_logic := '0';
    signal g_rx   : unsigned(4 downto 0) := (others => '0');
    signal g_ry   : unsigned(3 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Camera gather
    ---------------------------------------------------------------------------
    signal q_y1, q_y2, q_y3 : unsigned(7 downto 0) := (others => '0');
    signal q_acc  : unsigned(10 downto 0) := (others => '0');
    signal q_row  : unsigned(4 downto 0) := (others => '1');
    signal q_arma, q_armb, q_la, q_lb, q_cpy : std_logic := '0';
    signal q_cx   : unsigned(5 downto 0) := (others => '0');
    signal q_in   : std_logic := '0';
    signal q_ck   : unsigned(6 downto 0) := (others => '0');
    signal q_crow : unsigned(4 downto 0) := (others => '0');
    signal q_cv   : std_logic_vector(2 downto 0) := (others => '0');
    signal q_osc  : unsigned(7 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Pixel path: pN_ = valid N clocks after the raster counters
    ---------------------------------------------------------------------------
    signal p1_ux  : signed(12 downto 0) := (others => '0');
    signal p1_uy  : signed(11 downto 0) := (others => '0');
    type t_b12 is array (2 to 6) of std_logic_vector(11 downto 0);
    signal p_b    : t_b12 := (others => (others => '0'));   -- inl & ux(10:0); the row (p1_uy) and the
                                                             -- line parity are read live (they change
                                                             -- only after a line has left S11)
    signal p6_rec : std_logic_vector(47 downto 0) := (others => '0');

    -- S7
    signal p7_lx  : unsigned(10 downto 0) := (others => '0');
    signal p7_ly  : unsigned(9 downto 0) := (others => '0');
    signal p7_lxw, p7_lyw, p7_win, p7_hin : signed(12 downto 0) := (others => '0');
    signal p7_dr  : unsigned(11 downto 0) := (others => '0');
    signal p7_db  : unsigned(10 downto 0) := (others => '0');
    signal p7_w   : unsigned(11 downto 0) := (others => '0');
    signal p7_kind, p7_pxc, p7_pyc, p7_col : unsigned(2 downto 0) := (others => '0');
    signal p7_var : unsigned(3 downto 0) := (others => '0');
    signal p7_seed: unsigned(7 downto 0) := (others => '0');
    signal p7_or, p7_frm, p7_inl : std_logic := '0';
    signal p7_ux  : unsigned(10 downto 0) := (others => '0');

    -- S8
    signal p8_lxe, p8_lye : signed(13 downto 0) := (others => '0');
    signal p8_lxw, p8_lyw, p8_win, p8_hin : signed(12 downto 0) := (others => '0');
    signal p8_cx, p8_cy : unsigned(10 downto 0) := (others => '0');   -- folded frame coordinates
    signal p8_lx  : unsigned(10 downto 0) := (others => '0');
    signal p8_ly  : unsigned(9 downto 0) := (others => '0');
    signal p8_dr  : unsigned(11 downto 0) := (others => '0');
    signal p8_db  : unsigned(10 downto 0) := (others => '0');
    signal p8_w   : unsigned(11 downto 0) := (others => '0');
    signal p8_kind, p8_pxc, p8_pyc, p8_col : unsigned(2 downto 0) := (others => '0');
    signal p8_var : unsigned(3 downto 0) := (others => '0');
    signal p8_seed: unsigned(7 downto 0) := (others => '0');
    signal p8_or, p8_frm, p8_inl : std_logic := '0';
    signal p8_ux  : unsigned(10 downto 0) := (others => '0');
    signal p8_lab, p8_lneg : std_logic := '0';   -- frame label band, negative text
    signal p8_lq  : signed(12 downto 0) := (others => '0');   -- position along the label
    signal p8_ln8, p8_lfv : unsigned(3 downto 0) := (others => '0');   -- label length (chars), glyph row

    -- S9
    signal p9_ex  : unsigned(6 downto 0) := (others => '0');
    signal p9_ey  : unsigned(7 downto 0) := (others => '0');
    signal p9_fx, p9_fy : unsigned(10 downto 0) := (others => '0');
    signal p9_nx  : unsigned(6 downto 0) := (others => '0');
    signal p9_pxs, p9_pys : unsigned(10 downto 0) := (others => '0');
    signal p9_val, p9_inr : std_logic := '0';
    signal p9_frc : unsigned(1 downto 0) := (others => '0');   -- 0 none, 1 bar, 2 line, 3 fill
    signal p9_frci: unsigned(2 downto 0) := (others => '0');
    signal p9_frl, p9_frn, p9_bgd : std_logic := '0';
    signal p9_fidx: unsigned(2 downto 0) := (others => '0');
    signal p9_fgu, p9_fgv : unsigned(3 downto 0) := (others => '0');
    signal p9_kind, p9_pxc, p9_col : unsigned(2 downto 0) := (others => '0');
    signal p9_var : unsigned(3 downto 0) := (others => '0');
    signal p9_seed: unsigned(7 downto 0) := (others => '0');
    signal p9_or, p9_inl : std_logic := '0';
    signal p9_fm, p10_fm, p11_fm : unsigned(1 downto 0) := (others => '0');   -- frame corner: 0 none, 1 elbow, 2 fillet, 3 bezel
    signal p9_fqx, p9_fqy, p10_fqx, p10_fqy : unsigned(5 downto 0) := (others => '0');   -- its offsets from the centre
    signal p9_ux  : unsigned(10 downto 0) := (others => '0');

    -- S10
    signal p10_ax, p10_ay : unsigned(9 downto 0) := (others => '0');
    signal p10_hbx, p10_hby1, p10_hby20 : signed(11 downto 0) := (others => '0');   -- 2 hp - g2 (- 1, - 20)
    signal p10_fx, p10_fy : unsigned(10 downto 0) := (others => '0');
    signal p10_h   : unsigned(15 downto 0) := (others => '0');
    signal p10_cpos: unsigned(2 downto 0) := (others => '0');
    signal p10_exr : unsigned(6 downto 0) := (others => '0');
    signal p10_gu, p10_gv : unsigned(6 downto 0) := (others => '0');
    signal p10_bhx, p10_bhy : signed(10 downto 0) := (others => '0');
    signal p10_rr  : unsigned(9 downto 0) := (others => '0');
    signal p10_val, p10_inr, p10_inl, p10_or : std_logic := '0';
    signal p10_kind, p10_pxc, p10_col : unsigned(2 downto 0) := (others => '0');
    signal p10_var : unsigned(3 downto 0) := (others => '0');
    signal p10_seed: unsigned(7 downto 0) := (others => '0');
    signal p10_frc : unsigned(1 downto 0) := (others => '0');
    signal p10_frci: unsigned(2 downto 0) := (others => '0');
    signal p10_frl, p10_frn, p10_bgd : std_logic := '0';
    signal p10_fidx: unsigned(2 downto 0) := (others => '0');
    signal p10_fgu, p10_fgv : unsigned(3 downto 0) := (others => '0');

    -- S11
    signal p11_h   : unsigned(15 downto 0) := (others => '0');
    signal p11_qx, p11_qy : unsigned(9 downto 0) := (others => '0');
    signal p11_rr  : unsigned(9 downto 0) := (others => '0');   -- radius - 1
    signal p11_rsq, p11_sq : std_logic := '0';
    signal p11_oxb, p11_oyb, p11_ext, p11_eyt, p11_acen : std_logic := '0';
    signal p11_posb, p11_len : unsigned(10 downto 0) := (others => '0');
    signal p11_seg, p11_warn, p11_lreg : std_logic := '0';
    signal p11_lo  : unsigned(10 downto 0) := (others => '0');
    signal p11_lgv : unsigned(3 downto 0) := (others => '0');
    signal p11_cm  : std_logic_vector(10 downto 0) := (others => '0');   -- inl inr frc frci frl frn bgd lp
    signal p11_x   : std_logic_vector(25 downto 0) := (others => '0');   -- text: index, u, v, right index, size

    -- S12
    signal p12_h   : unsigned(15 downto 0) := (others => '0');
    signal p12_x   : std_logic_vector(25 downto 0) := (others => '0');
    signal p12_lreg, p12_frl : std_logic := '0';
    signal p12_lo  : unsigned(10 downto 0) := (others => '0');
    signal p12_lgv : unsigned(3 downto 0) := (others => '0');
    signal p12_len : unsigned(8 downto 0) := (others => '0');

    -- scalars carried S11 .. S12
    type t_k3 is array (11 to 12) of unsigned(2 downto 0);
    signal pd_kind : t_k3 := (others => (others => '0'));
    signal pd_col  : t_k3 := (others => (others => '0'));
    type t_k4 is array (11 to 12) of unsigned(3 downto 0);
    signal pd_var  : t_k4 := (others => (others => '0'));
    type t_s8 is array (11 to 12) of unsigned(7 downto 0);
    signal pd_seed : t_s8 := (others => (others => '0'));
    signal pd_val  : std_logic_vector(11 to 12) := (others => '0');

    -- distance (corners): max(mx, (62 mx + 16 mn) / 64, (56 mx + 32 mn) / 64, 45 (mx + mn) / 64), within 0.9 %
    signal d12_mx, d12_mn, d13_mn : unsigned(9 downto 0) := (others => '0');
    signal d13_f1, d13_a2 : unsigned(13 downto 0) := (others => '0');   -- 8 mx + mn, 7 mx (1/8 units)
    signal d13_s  : unsigned(10 downto 0) := (others => '0');            -- mx + mn
    signal d14_f1, d14_f2, d15_f3, d15_m12 : unsigned(13 downto 0) := (others => '0');   -- 1/8 units
    signal d14_t  : unsigned(12 downto 0) := (others => '0');            -- 5 (mx + mn)
    type t_d is array (16 to 20) of unsigned(12 downto 0);
    signal dd : t_d := (others => (others => '0'));

    -- values
    signal v12_cam, v13_cam, v14_cam : unsigned(7 downto 0) := (others => '0');
    signal v13_pa, v13_pb : unsigned(8 downto 0) := (others => '0');
    type t_l9 is array (13 to 18) of unsigned(8 downto 0);
    signal vd_len  : t_l9 := (others => (others => '0'));
    signal v14_vi, v15_vi, v16_vi : unsigned(7 downto 0) := (others => '0');
    signal v13_thr, v14_thr, v15_thr, v16_thr, v17_thr, v18_thr : unsigned(7 downto 0) := (others => '0');
    signal v13_blk, v14_blk, v15_blk, v16_blk, v17_blk, v18_blk : std_logic := '0';
    signal v15_d   : signed(9 downto 0) := (others => '0');
    signal v16_p0, v16_p1 : signed(13 downto 0) := (others => '0');   -- d x K6 (sixteenths), two halves
    signal v16_q   : signed(10 downto 0) := (others => '0');            -- vi + ripple
    signal v17_m   : signed(10 downto 0) := (others => '0');
    signal v18_lev : unsigned(7 downto 0) := (others => '0');
    signal v19_ml, v19_mh : unsigned(12 downto 0) := (others => '0');
    signal v19_lit, v20_lit : std_logic := '0';
    signal v20_ll  : unsigned(10 downto 0) := (others => '0');

    -- text
    signal x13_wm, x13_on, x13_neg : std_logic := '0';
    signal x13_c   : unsigned(6 downto 0) := (others => '0');
    signal x13_md  : unsigned(2 downto 0) := (others => '0');   -- 0 literal, 1 decimal, 2 nibble digit, 3 hex, 4 letter
    signal x13_val : unsigned(4 downto 0) := (others => '0');
    signal x13_u, x13_v : unsigned(6 downto 0) := (others => '0');
    signal x13_pc  : unsigned(1 downto 0) := (others => '0');
    signal x14_wm  : std_logic := '0';
    signal x14_c, x15_c : unsigned(6 downto 0) := (others => '0');
    signal x14_u, x14_v, x15_u, x15_v : unsigned(6 downto 0) := (others => '0');
    signal x15_col, x15_row, x16_col, x17_col, x18_col : unsigned(2 downto 0) := (others => '0');
    signal x15_bl, x16_bl, x17_bl, x18_bl : std_logic := '0';
    signal x18_m   : std_logic_vector(7 downto 0) := (others => '0');
    type t_xb is array (14 to 20) of std_logic;
    signal xd_on, xd_neg : t_xb := (others => '0');
    signal x19_g, x20_g : std_logic := '0';

    -- S20 .. S31
    signal f20_c  : std_logic_vector(63 downto 0) := (others => '0');
    signal f21_cm : std_logic_vector(10 downto 0) := (others => '0');
    signal f21_kind, f21_col : unsigned(2 downto 0) := (others => '0');
    signal f21_var : unsigned(3 downto 0) := (others => '0');
    signal f21_fill, f21_cap, f21_seg, f21_warn, f21_acen : std_logic := '0';
    signal f21_val, f21_sq, f21_bin, f21_rsq, f21_iin : std_logic := '0';
    signal f21_fm, f22_fm : unsigned(1 downto 0) := (others => '0');
    signal f21_sdo, f21_sdi : signed(7 downto 0) := (others => '0');    -- signed distance to the edges, 1/8 units
    signal f21_g, f21_neg, f21_ton, f21_lit : std_logic := '0';
    signal f22_cm : std_logic_vector(10 downto 0) := (others => '0');
    signal f22_g, f22_bk : std_logic := '0';
    signal f22_pi, f22_pr : unsigned(5 downto 0) := (others => '0');   -- inside / ring colour: on, index, level
    signal f22_co, f22_ci : unsigned(3 downto 0) := (others => '0');   -- outer / inner coverage, eighths
    signal f23_ia, f23_ib : unsigned(8 downto 0) := (others => '0');
    signal f23_cv, f24_cv, f25_cv, f26_cv, f27_cv : unsigned(3 downto 0) := (others => '0');
    signal f26_a, f26_b : std_logic_vector(31 downto 0) := (others => '0');
    signal f27_yd : signed(10 downto 0) := (others => '0');
    signal f27_yb, f28_yb : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal f27_u, f27_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal f28_yp : signed(14 downto 0) := (others => '0');
    signal f29_y, f30_y : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal w_u0, w_u1, w_u2, w_u3, w_v0, w_v1, w_v2, w_v3, f30_u, f30_v : unsigned(9 downto 0) := to_unsigned(512, 10);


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
                    s_sd <= '1'; s_vstep_x <= "100"; s_wm1 <= to_unsigned(719, 11); s_aam <= "10";
                when 5 | 6 | 14 =>
                    s_sd <= '0'; s_vstep_x <= "011"; s_wm1 <= to_unsigned(1279, 11); s_aam <= "01";
                when others =>
                    s_sd <= '0'; s_vstep_x <= "010"; s_wm1 <= to_unsigned(1919, 11); s_aam <= "00";
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 => s_fps <= to_unsigned(59, 6);
                when 1 | 5 | 8 | 12          => s_fps <= to_unsigned(49, 6);
                when 11                      => s_fps <= to_unsigned(24, 6);
                when 3 | 9                   => s_fps <= to_unsigned(23, 6);
                when others                  => s_fps <= to_unsigned(29, 6);
            end case;
            if s_sd = '1' then
                s_ncols <= to_unsigned(22, 5); s_wl <= to_unsigned(1408, 11); s_ox <= to_unsigned(16, 5);
            else
                s_ncols <= to_unsigned(30, 5); s_wl <= to_unsigned(1920, 11); s_ox <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Generated avid: starts 3 or 4 clocks after the source's first avid rise
    -- of the line, whichever keeps the hsync -> start parity at the source's
    -- usual value (saturating vote), ends after the timing's width or at hsync.
    ---------------------------------------------------------------------------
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
    -- Raster: virtual x (half units, rests at 0 between lines), virtual line
    -- (Q.8, the next line's value is ready before its first pixel), field event
    ---------------------------------------------------------------------------
    p_ras : process(clk)
    begin
        if rising_edge(clk) then
            if g_avid = '1' then
                d_vx <= d_vx + resize(s_vstep_x, 13);
            else
                d_vx <= (others => '0');
            end if;
            s_av <= s_av(30 downto 1) & g_avid;
            s_sy(1) <= data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            for i in 2 to 35 loop
                s_sy(i) <= s_sy(i - 1);
            end loop;
            -- vertical blanking = no active video for 1024 clocks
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
                c_vy   <= (others => '0');
                s_lpar <= '0';
            elsif s_av(12) = '1' and s_av(11) = '0' then   -- after the line's last pixel has left S11
                c_vy   <= c_vy + resize(s_vstep_y, 19);
                s_lpar <= not s_lpar;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Controls: held knobs (4-count deadband) latched each field, decoded
    -- free-running; time, the elapsed-time clock, the counters
    ---------------------------------------------------------------------------
    p_ctl : process(clk)
        variable v_k   : unsigned(9 downto 0);
        variable v_b   : unsigned(6 downto 0);
        variable v_s   : unsigned(10 downto 0);
        variable v_o   : signed(10 downto 0);
        variable v_p12 : unsigned(9 downto 0);
        variable v_sv  : std_logic_vector(63 downto 0);
        variable v_mg  : unsigned(25 downto 0);
    begin
        if rising_edge(clk) then
            s_gst <= '0';
            if s_fld = '1' then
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
                if s_nf /= 15 then
                    s_nf  <= s_nf + 1;
                    s_g12 <= unsigned(registers_in(7)) & "000";
                else
                    s_g12 <= f_glide(unsigned(registers_in(7)), s_g12);
                end if;
                s_sw <= registers_in(6)(4 downto 0);
                s_fc <= s_fc + 1;
                s_t  <= s_t + resize(s_spd, 24);
                -- elapsed-time clock
                if s_fdiv >= s_fps then
                    s_fdiv <= (others => '0');
                    if m_s1 = 9 then
                        m_s1 <= (others => '0');
                        if m_s10 = 5 then
                            m_s10 <= (others => '0');
                            if m_m1 = 9 then
                                m_m1 <= (others => '0');
                                if m_m10 = 5 then
                                    m_m10 <= (others => '0');
                                    if m_h1 = 9 or (m_h10 = 2 and m_h1 = 3) then
                                        m_h1 <= (others => '0');
                                        if m_h10 = 2 then m_h10 <= (others => '0'); else m_h10 <= m_h10 + 1; end if;
                                    else
                                        m_h1 <= m_h1 + 1;
                                    end if;
                                else
                                    m_m10 <= m_m10 + 1;
                                end if;
                            else
                                m_m1 <= m_m1 + 1;
                            end if;
                        else
                            m_s10 <= m_s10 + 1;
                        end if;
                    else
                        m_s1 <= m_s1 + 1;
                    end if;
                else
                    s_fdiv <= s_fdiv + 1;
                end if;
                -- a four-digit counter, one count a field
                if c_d0 = 9 then
                    c_d0 <= (others => '0');
                    if c_d1 = 9 then
                        c_d1 <= (others => '0');
                        if c_d2 = 9 then
                            c_d2 <= (others => '0');
                            if c_d3 = 9 then c_d3 <= (others => '0'); else c_d3 <= c_d3 + 1; end if;
                        else
                            c_d2 <= c_d2 + 1;
                        end if;
                    else
                        c_d1 <= c_d1 + 1;
                    end if;
                else
                    c_d0 <= c_d0 + 1;
                end if;
                s_gdel <= to_unsigned(1, 4);
            elsif s_gdel /= 0 then
                s_gdel <= s_gdel + 1;
                if s_gdel = 15 then
                    s_gst <= '1';
                end if;
            end if;

            -- free-running decode
            s_sty  <= s_h1(9 downto 6);
            s_lay  <= s_h2(9 downto 4);
            s_dens <= s_h3(9 downto 6);
            s_colr <= s_h4(9 downto 6);
            v_sv   := C_STYLE(to_integer(s_sty));
            st_pal <= unsigned(v_sv(3 downto 0)) + s_colr;
            st_ft  <= unsigned(v_sv(6 downto 4));
            -- Corners: swapped makes square styles round and round ones square
            if s_sw(3) = '1' then
                if v_sv(8 downto 7) = "00" then st_rnd <= "11"; else st_rnd <= "00"; end if;
            else
                st_rnd <= unsigned(v_sv(8 downto 7));
            end if;
            if s_sw(1) = '1' then
                case v_sv(10 downto 9) is
                    when "00"   => st_fill <= "01";
                    when "01"   => st_fill <= "00";
                    when others => st_fill <= unsigned(v_sv(10 downto 9));
                end case;
            else
                st_fill <= unsigned(v_sv(10 downto 9));
            end if;
            st_g2  <= resize(unsigned(v_sv(12 downto 11)) & '0', 4) + 2;
            case v_sv(14 downto 13) is
                when "00"   => st_t <= to_unsigned(3, 4);
                when "01"   => st_t <= to_unsigned(4, 4);
                when "10"   => st_t <= to_unsigned(6, 4);
                when others => st_t <= to_unsigned(8, 4);
            end case;
            st_kt   <= v_sv(38 downto 15);
            st_pb   <= unsigned(v_sv(40 downto 39));
            st_sb   <= unsigned(v_sv(42 downto 41));
            st_font <= unsigned(v_sv(44 downto 43));
            st_bg   <= unsigned(v_sv(46 downto 45));
            st_lab  <= unsigned(v_sv(48 downto 47));
            case v_sv(50 downto 49) is
                when "00"   => st_blk <= to_unsigned(0, 4);
                when "01"   => st_blk <= to_unsigned(1, 4);
                when "10"   => st_blk <= to_unsigned(2, 4);
                when others => st_blk <= to_unsigned(4, 4);
            end case;
            -- frame margins (left, top) and the sums left + right, top + bottom, from the style
            v_mg := C_MARG(to_integer(s_sty));
            st_ml  <= v_mg(25 downto 20); st_mt  <= v_mg(19 downto 14);
            st_mlr <= v_mg(13 downto 7);  st_mtb <= v_mg(6 downto 0);
            st_g21  <= resize(st_g2, 5) + 1;
            st_g220 <= resize(st_g2, 5) + 20;
            -- scripts: native / swapped
            case st_font is
                when "00"   => st_al <= s_sw(0);       st_ab <= '0'; st_s7 <= '0';
                when "01"   => st_al <= not s_sw(0);   st_ab <= '0'; st_s7 <= '0';
                when "10"   => st_al <= not s_sw(0);   st_ab <= '1'; st_s7 <= '0';
                when others => st_al <= s_sw(0);       st_ab <= '1'; st_s7 <= not s_sw(0);
            end case;
            s_inv  <= s_sw(1);
            s_labs <= not s_sw(2);
            -- labels: 0 none, 1 frame labels, 2 and 3 frame and element labels
            if s_sw(2) = '0' and st_lab /= 0 then s_flab <= '1'; else s_flab <= '0'; end if;
            if s_sw(2) = '0' and st_lab(1) = '1' then s_elab <= '1'; else s_elab <= '0'; end if;
            s_osc  <= s_sw(4);
            -- Motion: 1/4 .. 4 x (1 x at the middle)
            v_b   := "1000000" + resize(s_h5(7 downto 2), 7);
            v_s   := shift_left(resize(v_b, 11), to_integer(s_h5(9 downto 8)));
            s_spd <= v_s(10 downto 1);
            s_a   <= s_t(23 downto 4);
            -- Camera 0 .. 32 / 32
            s_k6  <= resize(s_h6(9 downto 5), 6) + resize(s_h6(9 downto 9), 6);
            -- Level: -256 .. +255 on every value
            v_p12 := s_g12(12 downto 3);
            v_o   := signed('0' & v_p12) - 512;
            s_off <= v_o(10 downto 1);
            if v_p12 >= 920 then s_alert <= '1'; else s_alert <= '0'; end if;
            if s_alert = '1' and s_fc(4) = '1' then
                s_palx <= to_unsigned(15, 4);
            else
                s_palx <= st_pal;
            end if;
            -- generator parameters
            s_smax <= to_unsigned(C_SMAX(to_integer(s_dens)), 4);
            s_psp  <= to_unsigned(C_PSP(to_integer(s_dens)), 8);
            s_gseed <= s_lay & s_sty & "010101";
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Layout generator (vertical blanking). A guillotine splitter: pop a
    -- rectangle, hash, then split it (push one half, keep the other) or make
    -- it a panel: a record and its cells in the map.
    ---------------------------------------------------------------------------
    p_gen : process(clk)
        variable v_key  : unsigned(15 downto 0);
        variable v_w1   : unsigned(4 downto 0);
        variable v_h1   : unsigned(4 downto 0);
        variable v_cv, v_ch, v_force, v_want, v_room, v_vert, v_big : boolean;
        variable v_m    : unsigned(3 downto 0);
        variable v_prod : unsigned(8 downto 0);
        variable v_pos  : unsigned(4 downto 0);
        variable v_k    : unsigned(2 downto 0);
        variable v_i    : natural range 0 to 7;
        variable v_pxc, v_pyc : unsigned(2 downto 0);
        variable v_small, v_vsm : boolean;
        variable v_stk : unsigned(17 downto 0);
        variable v_p13 : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            cm_we  <= '0';
            rec_we <= '0';
            stk_we <= '0';
            v_w1 := g_w + 1;
            v_h1 := resize(g_h, 5) + 1;
            case to_integer(g_st) is
                when 0 =>   -- idle
                    if s_gst = '1' then
                        g_st <= to_unsigned(1, 5);
                    end if;
                when 1 =>   -- start: the whole grid
                    g_x <= (others => '0'); g_y <= (others => '0');
                    g_w <= s_ncols - 1; g_h <= to_unsigned(15, 4);
                    g_sp <= (others => '0'); g_n <= (others => '0'); g_step <= (others => '0');
                    g_leaf <= '0';
                    g_st <= to_unsigned(2, 5);
                when 2 =>   -- hash round 1
                    v_key := s_gseed xor (g_step & "0000000000") xor ("0000000" & g_x & g_y)
                             xor ("000000" & g_leaf & "000000000");
                    g_hh <= f_h1(v_key);
                    g_st <= to_unsigned(3, 5);
                when 3 =>
                    g_hh <= f_h2(g_hh);
                    g_st <= to_unsigned(4, 5);
                when 4 =>
                    g_hh <= f_h3(g_hh);
                    g_step <= g_step + 1;
                    if g_leaf = '1' then
                        g_st <= to_unsigned(9, 5);
                    else
                        g_st <= to_unsigned(5, 5);
                    end if;
                when 5 =>   -- split or not
                    v_cv    := g_w /= 0;
                    v_ch    := g_h /= 0;
                    v_force := v_w1 > s_smax or v_h1 > s_smax;
                    v_want  := v_force or g_hh(7 downto 0) < s_psp;
                    v_room  := (resize(g_n, 7) + resize(g_sp, 7) + 2) <= 32 and g_sp < 15;
                    if v_want and v_room and (v_cv or v_ch) then
                        if v_cv and v_ch then
                            case st_sb is
                                when "00" =>
                                    v_vert := v_w1 > v_h1 or (v_w1 = v_h1 and g_hh(8) = '1');
                                when "01" =>
                                    v_vert := shift_left(v_w1, 1) >= v_h1;
                                when "10" =>
                                    v_vert := v_w1 >= shift_left(v_h1, 1);
                                when others =>
                                    v_vert := g_hh(8) = '1';
                            end case;
                        else
                            v_vert := v_cv;
                        end if;
                        if v_vert then
                            g_vert <= '1'; g_len <= v_w1;
                        else
                            g_vert <= '0'; g_len <= v_h1;
                        end if;
                        g_st <= to_unsigned(6, 5);
                    else
                        g_leaf <= '1';
                        g_st <= to_unsigned(2, 5);
                    end if;
                when 6 =>   -- where
                    v_m    := to_unsigned(C_SM(to_integer(g_hh(10 downto 8))), 4);
                    v_p13  := f_m4(g_len, v_m);
                    v_prod := v_p13(8 downto 0);
                    v_pos  := v_prod(8 downto 4);
                    if v_pos = 0 then
                        v_pos := to_unsigned(1, 5);
                    elsif v_pos >= g_len then
                        v_pos := g_len - 1;
                    end if;
                    g_pos <= v_pos;
                    g_st <= to_unsigned(7, 5);
                when 7 =>   -- push the far part, keep the near one
                    stk_we <= '1';
                    stk_wa <= g_sp(3 downto 0);
                    if g_vert = '1' then
                        v_stk := (g_x + g_pos) & g_y & (g_w - g_pos) & g_h;
                        stk_wd <= std_logic_vector(v_stk);
                        g_w <= g_pos - 1;
                    else
                        v_stk := g_x & (g_y + g_pos(3 downto 0)) & g_w & (g_h - g_pos(3 downto 0));
                        stk_wd <= std_logic_vector(v_stk);
                        g_h <= g_pos(3 downto 0) - 1;
                    end if;
                    g_sp <= g_sp + 1;
                    g_st <= to_unsigned(2, 5);
                when 9 =>   -- a panel: its kind
                    v_i := to_integer(g_hh(2 downto 0));
                    case v_i is
                        when 0      => v_k := unsigned(st_kt(2 downto 0));
                        when 1      => v_k := unsigned(st_kt(5 downto 3));
                        when 2      => v_k := unsigned(st_kt(8 downto 6));
                        when 3      => v_k := unsigned(st_kt(11 downto 9));
                        when 4      => v_k := unsigned(st_kt(14 downto 12));
                        when 5      => v_k := unsigned(st_kt(17 downto 15));
                        when 6      => v_k := unsigned(st_kt(20 downto 18));
                        when others => v_k := unsigned(st_kt(23 downto 21));
                    end case;
                    v_big := g_w /= 0 and g_h /= 0;
                    g_kind <= v_k;
                    if v_h1 > v_w1 or (v_h1 = v_w1 and g_hh(3) = '1') then
                        g_or <= '0';
                    else
                        g_or <= '1';
                    end if;
                    if v_big and v_k /= K_BAR then g_frm <= '1'; else g_frm <= '0'; end if;
                    g_st <= to_unsigned(10, 5);
                when 10 =>   -- pitches; the record
                    v_small := s_dens >= 8;
                    v_vsm   := s_dens >= 12;
                    v_pxc := "001"; v_pyc := "001";
                    case g_kind is
                        when K_BTN =>
                            if g_w = 0 then
                                v_pxc := "111";
                            elsif st_pb >= 2 and not v_small then
                                v_pxc := "011";
                            elsif st_pb = 0 and v_vsm then
                                v_pxc := "001";
                            elsif g_hh(4) = '1' and not v_small then
                                v_pxc := "011";
                            else
                                v_pxc := "010";
                            end if;
                            if g_h = 0 then
                                v_pyc := "111";
                            elsif st_pb >= 2 and not v_vsm then
                                v_pyc := "010";
                            else
                                v_pyc := "001";
                            end if;
                        when K_MTR =>
                            if v_vsm or st_pb = 0 then
                                v_pxc := "000";
                            elsif v_small or g_hh(5) = '1' then
                                v_pxc := "001";
                            else
                                v_pxc := "010";
                            end if;
                            if g_or = '0' then
                                v_pyc := "111";
                            else
                                v_pyc := v_pxc; v_pxc := "111";
                            end if;
                        when K_LIT =>
                            if v_small or g_hh(5) = '1' or st_pb = 0 then v_pxc := "000"; else v_pxc := "001"; end if;
                            v_pyc := v_pxc;
                        when K_TXT =>
                            if v_small or st_pb = 0 then
                                v_pxc := "000";
                            elsif g_hh(6) = '1' and g_h >= 2 and st_pb >= 2 then
                                v_pxc := "010";
                            else
                                v_pxc := "001";
                            end if;
                            v_pyc := v_pxc;
                        when K_RDO =>
                            if g_h = 0 then
                                v_pxc := "001";
                            elsif g_h = 1 or g_w < 3 then
                                v_pxc := "010";
                            else
                                v_pxc := "011";
                            end if;
                            v_pyc := v_pxc;
                        when K_BAR =>
                            v_pxc := "111"; v_pyc := "111";
                        when others =>
                            if v_small then v_pxc := "001"; else v_pxc := "010"; end if;
                            v_pyc := v_pxc;
                    end case;
                    rec_we <= '1';
                    rec_wa <= g_n(4 downto 0);
                    rec_wd <= "0000" & g_frm & g_or & std_logic_vector(g_hh(15 downto 8)) & std_logic_vector("001" + resize(g_hh(13 downto 12), 3))
                              & std_logic_vector(g_hh(11 downto 8)) & std_logic_vector(v_pyc) & std_logic_vector(v_pxc)
                              & std_logic_vector(g_kind) & std_logic_vector(g_h) & std_logic_vector(g_w)
                              & std_logic_vector(g_y) & std_logic_vector(g_x);
                    g_rx <= g_x;
                    g_ry <= g_y;
                    g_st <= to_unsigned(11, 5);
                when 11 =>   -- its cells
                    cm_we <= '1';
                    cm_wa <= g_ry & g_rx;
                    cm_wd <= "000" & std_logic_vector(g_n(4 downto 0));
                    if g_rx = g_x + g_w then
                        g_rx <= g_x;
                        if g_ry = g_y + g_h then
                            g_n <= g_n + 1;
                            g_st <= to_unsigned(12, 5);
                        else
                            g_ry <= g_ry + 1;
                        end if;
                    else
                        g_rx <= g_rx + 1;
                    end if;
                when 12 =>   -- next rectangle
                    g_leaf <= '0';
                    if g_sp = 0 then
                        g_st <= to_unsigned(16, 5);
                    else
                        stk_ra <= g_sp(3 downto 0) - 1;
                        g_st <= to_unsigned(13, 5);
                    end if;
                when 13 =>
                    g_st <= to_unsigned(14, 5);
                when 14 =>
                    g_st <= to_unsigned(15, 5);
                when 15 =>
                    g_x <= unsigned(stk_q(17 downto 13));
                    g_y <= unsigned(stk_q(12 downto 9));
                    g_w <= unsigned(stk_q(8 downto 4));
                    g_h <= unsigned(stk_q(3 downto 0));
                    g_sp <= g_sp - 1;
                    g_st <= to_unsigned(2, 5);
                when others =>   -- done until the next field
                    g_st <= (others => '0');
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    p_rcm : process(clk)
    begin
        if rising_edge(clk) then
            if cm_we = '1' then
                r_cm(to_integer(cm_wa)) <= cm_wd;
            end if;
            cm_q <= r_cm(to_integer(cm_ra));
        end if;
    end process;

    p_rrec : process(clk)
    begin
        if rising_edge(clk) then
            if rec_we = '1' then
                r_rec(to_integer(rec_wa)) <= rec_wd;
            end if;
            rec_q <= r_rec(to_integer(rec_ra));
        end if;
    end process;

    p_rstk : process(clk)
    begin
        if rising_edge(clk) then
            if stk_we = '1' then
                r_stk(to_integer(stk_wa)) <= stk_wd;
            end if;
            stk_q <= r_stk(to_integer(stk_ra));
        end if;
    end process;

    p_rcam : process(clk)
    begin
        if rising_edge(clk) then
            if cam_we = '1' then
                r_cam(to_integer(cam_wa)) <= cam_wd;
            end if;
            cam_q <= r_cam(to_integer(cam_ra));
        end if;
    end process;

    p_rrb : process(clk)
    begin
        if rising_edge(clk) then
            if rb_we = '1' then
                r_rb(to_integer(rb_wa)) <= rb_wd;
            end if;
            rb_q <= r_rb(to_integer(rb_ra));
        end if;
    end process;

    p_rctx : process(clk)
    begin
        if rising_edge(clk) then
            r_ctx(to_integer(ctx_wp)) <= ctx_in;
            ctx_wp <= ctx_wp + 1;
            ctx_ra <= ctx_wp - 6;
            ctx_q  <= r_ctx(to_integer(ctx_ra));
        end if;
    end process;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            gl_q   <= C_FONT(to_integer(gl_ra));
            word_q <= std_logic_vector(to_unsigned(C_WORDS(to_integer(word_ra)), 7));
            pal_q  <= "00" & std_logic_vector(to_unsigned(C_PAL(to_integer(pal_ra)), 30));
            pal2_q <= "00" & std_logic_vector(to_unsigned(C_PAL(to_integer(pal2_ra)), 30));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Camera gather: luma (or Osc) through a one-pole filter along the line;
    -- on the first line at or past 8 units into each 32-unit cell row the
    -- value at each cell's end goes to the row buffer, on the first line at or
    -- past 24 the two are averaged back into it, and in the horizontal
    -- blanking after that line the row is copied into the camera grid.
    ---------------------------------------------------------------------------
    p_gat : process(clk)
        variable v_y  : unsigned(7 downto 0);
        variable v_d  : signed(11 downto 0);
        variable v_ux : unsigned(10 downto 0);
        variable v_uy : unsigned(9 downto 0);
        variable v_s  : unsigned(8 downto 0);
        variable v_t1, v_t2 : unsigned(7 downto 0);
        variable v_q  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            q_y1 <= unsigned(data_in.y(9 downto 2));
            q_y2 <= q_y1;
            -- the Osc source: two slow triangle fields crossing
            v_ux := unsigned(p1_ux(10 downto 0));
            v_uy := unsigned(p1_uy(9 downto 0));
            v_t1 := f_tri(v_ux(10 downto 2) + s_a(11 downto 3));
            v_t2 := f_tri(resize(v_uy(9 downto 1), 9) + resize(v_ux(10 downto 3), 9) - s_a(12 downto 4));
            v_s  := resize(v_t1, 9) + resize(v_t2, 9);
            q_osc <= v_s(8 downto 1);
            if s_osc = '1' then
                q_y3 <= q_osc;
            else
                q_y3 <= q_y2;
            end if;
            v_d   := signed(resize(q_y3 & "000", 12)) - signed(resize(q_acc, 12));
            v_q   := signed(resize(q_acc, 12)) + shift_right(v_d, 3);
            q_acc <= unsigned(v_q(10 downto 0));

            -- the line's role, decided at its first pixel
            rb_we  <= '0';
            cam_we <= '0';
            if s_av(1) = '1' and s_av(2) = '0' then
                q_la <= '0';
                q_lb <= '0';
                if p1_uy >= 0 and p1_uy < 1024 then
                    if unsigned(p1_uy(9 downto 5)) /= q_row then
                        q_row  <= unsigned(p1_uy(9 downto 5));
                        q_arma <= '1';
                        q_armb <= '1';
                        if p1_uy(4 downto 3) /= "00" then   -- the row's sample line A was skipped (tall steps)
                            q_la   <= '1';
                            q_arma <= '0';
                        end if;
                    elsif q_arma = '1' and p1_uy(4 downto 3) /= "00" then
                        q_la   <= '1';
                        q_arma <= '0';
                    elsif q_armb = '1' and p1_uy(4 downto 3) = "11" then
                        q_lb   <= '1';
                        q_armb <= '0';
                    end if;
                end if;
            end if;
            -- along the line (S1 coordinates)
            q_in <= '0';
            if p1_ux >= 0 and p1_ux < signed(resize(s_wl, 13)) and s_av(1) = '1' then
                q_in <= '1';
            end if;
            q_cx <= unsigned(p1_ux(10 downto 5));
            rb_ra <= unsigned(p1_ux(10 downto 5));
            if q_in = '1' and unsigned(p1_ux(10 downto 5)) /= q_cx then
                if q_la = '1' then
                    rb_we <= '1';
                    rb_wa <= q_cx;
                    rb_wd <= std_logic_vector(q_acc(10 downto 3));
                elsif q_lb = '1' then
                    rb_we <= '1';
                    rb_wa <= q_cx;
                    v_s   := resize(q_acc(10 downto 3), 9) + resize(unsigned(rb_q), 9);
                    rb_wd <= std_logic_vector(v_s(8 downto 1));
                end if;
            end if;
            -- the copy in the blanking after line B
            if s_av(1) = '0' and s_av(2) = '1' and q_lb = '1' then
                q_cpy  <= '1';
                q_ck   <= (others => '0');
                q_crow <= q_row;
            elsif q_cpy = '1' then
                rb_ra <= q_ck(5 downto 0);
                q_ck  <= q_ck + 1;
                if q_ck = 63 then
                    q_cpy <= '0';
                end if;
            end if;
            q_cv <= q_cv(1 downto 0) & q_cpy;
            if q_cv(2) = '1' then
                cam_we <= '1';
                cam_wa <= q_crow & (q_ck(5 downto 0) - 3);
                cam_wd <= rb_q;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Pixel path S1 .. S12: panel lookup, local coordinates, frames, element
    -- cells, hash, element geometry
    ---------------------------------------------------------------------------
    p_geo : process(clk)
        variable v_inl : boolean;
        variable v_ux  : unsigned(10 downto 0);
        variable v_x0, v_w : unsigned(4 downto 0);
        variable v_y0, v_h : unsigned(3 downto 0);
        variable v_lx, v_ly, v_ww, v_hh : unsigned(11 downto 0);
        variable v_ml, v_mt : unsigned(5 downto 0);
        variable v_mlr, v_mtb : unsigned(6 downto 0);
        variable v_off, v_offy : signed(13 downto 0);
        variable v_scr : unsigned(9 downto 0);
        variable v_e   : unsigned(13 downto 0);
        variable v_ex  : unsigned(6 downto 0);
        variable v_ey  : unsigned(7 downto 0);
        variable v_fx, v_fy : unsigned(10 downto 0);
        variable v_nx, v_ny : unsigned(6 downto 0);
        variable v_ps  : unsigned(10 downto 0);
        variable v_ok  : boolean;
        variable v_t   : unsigned(5 downto 0);
        variable v_flx, v_fly : unsigned(11 downto 0);
        variable v_cls : unsigned(1 downto 0);
        variable v_ci  : unsigned(2 downto 0);
        variable v_lab, v_neg : std_logic;
        variable v_fm  : unsigned(1 downto 0);
        variable v_fl  : boolean;
        variable v_kx, v_ky : unsigned(5 downto 0);
        variable v_lq  : signed(12 downto 0);
        variable v_fv  : unsigned(3 downto 0);
        variable v_n8  : unsigned(3 downto 0);
        variable v_k   : unsigned(15 downto 0);
        variable v_cxs, v_cys : unsigned(11 downto 0);
        variable v_hx  : unsigned(9 downto 0);
        variable v_rm, v_rn : signed(10 downto 0);
        variable v_q   : signed(11 downto 0);
        variable v_pb  : signed(11 downto 0);
        variable v_l   : signed(11 downto 0);
        variable v_ins : unsigned(9 downto 0);
        variable v_lx1 : signed(11 downto 0);
        variable v_lu  : unsigned(10 downto 0);
        variable v_ox, v_oy, v_pa, v_pm, v_bi, v_lb, v_lt : signed(11 downto 0);
        variable v_nl  : unsigned(11 downto 0);
        variable v_rt  : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            -- S1: layout coordinates
            p1_ux <= signed('0' & d_vx(12 downto 1)) - signed(resize(s_ox, 13));
            p1_uy <= signed('0' & c_vy(18 downto 8)) - 28;

            -- S2: inside the layout? the cell map address
            v_inl := p1_ux >= 0 and p1_ux < signed(resize(s_wl, 13)) and p1_uy >= 0 and p1_uy < 1024;
            p_b(2)(11) <= f_b(v_inl);
            p_b(2)(10 downto 0) <= std_logic_vector(p1_ux(10 downto 0));
            cm_ra <= unsigned(p1_uy(9 downto 6)) & unsigned(p1_ux(10 downto 6));
            -- S3 .. S6: cell map -> record
            for i in 3 to 6 loop
                p_b(i) <= p_b(i - 1);
            end loop;
            rec_ra <= unsigned(cm_q(4 downto 0));   -- S4
            p6_rec <= rec_q;                        -- S6

            -- S7: the record; panel-local and inner coordinates, sizes
            v_x0 := unsigned(p6_rec(4 downto 0));
            v_y0 := unsigned(p6_rec(8 downto 5));
            v_w  := unsigned(p6_rec(13 downto 9));
            v_h  := unsigned(p6_rec(17 downto 14));
            v_ux := unsigned(p_b(6)(10 downto 0));
            v_lx := resize((v_ux(10 downto 6) - v_x0) & v_ux(5 downto 0), 12);
            v_ly := resize((unsigned(p1_uy(9 downto 6)) - v_y0) & unsigned(p1_uy(5 downto 0)), 12);
            v_ww := resize(v_w + 1, 6) & "000000";
            v_hh := resize(resize(v_h, 5) + 1, 6) & "000000";
            if p6_rec(43) = '1' and st_ft /= "000" then
                v_ml := st_ml; v_mt := st_mt; v_mlr := st_mlr; v_mtb := st_mtb;
            else
                v_ml := to_unsigned(8, 6); v_mt := to_unsigned(8, 6);
                v_mlr := to_unsigned(16, 7); v_mtb := to_unsigned(16, 7);
            end if;
            p7_lxw <= signed(resize(v_lx, 13)) - signed(resize(v_ml, 13));
            p7_lyw <= signed(resize(v_ly, 13)) - signed(resize(v_mt, 13));
            p7_win <= signed(resize(v_ww, 13)) - signed(resize(v_mlr, 13));
            p7_hin <= signed(resize(v_hh, 13)) - signed(resize(v_mtb, 13));
            p7_dr  <= v_ww - 1 - v_lx;
            p7_db  <= resize(v_hh - 1 - v_ly, 11);
            p7_lx  <= v_lx(10 downto 0);
            p7_ly  <= v_ly(9 downto 0);
            p7_w   <= v_ww;
            p7_kind <= unsigned(p6_rec(20 downto 18));
            p7_pxc  <= unsigned(p6_rec(23 downto 21));
            p7_pyc  <= unsigned(p6_rec(26 downto 24));
            p7_var  <= unsigned(p6_rec(30 downto 27));
            p7_col  <= unsigned(p6_rec(33 downto 31));
            p7_seed <= unsigned(p6_rec(41 downto 34));
            p7_or   <= p6_rec(42);
            p7_frm  <= p6_rec(43);
            p7_inl  <= p_b(6)(11);
            p7_ux   <= v_ux;

            -- S8: element offsets, text scroll, frame terms
            case p7_pxc is
                when "000"  => v_off := resize(signed('0' & p7_win(3 downto 1)), 14);
                when "001"  => v_off := resize(signed('0' & p7_win(4 downto 1)), 14);
                when "010"  => v_off := resize(signed('0' & p7_win(5 downto 1)), 14);
                when "011"  => v_off := resize(signed('0' & p7_win(6 downto 1)), 14);
                when "100"  => v_off := resize(signed('0' & p7_win(7 downto 1)), 14);
                when others => v_off := (others => '0');
            end case;
            case p7_pyc is
                when "000"  => v_offy := resize(signed('0' & p7_hin(3 downto 1)), 14);
                when "001"  => v_offy := resize(signed('0' & p7_hin(4 downto 1)), 14);
                when "010"  => v_offy := resize(signed('0' & p7_hin(5 downto 1)), 14);
                when "011"  => v_offy := resize(signed('0' & p7_hin(6 downto 1)), 14);
                when "100"  => v_offy := resize(signed('0' & p7_hin(7 downto 1)), 14);
                when others => v_offy := (others => '0');
            end case;
            p8_lxe <= resize(p7_lxw, 14) - v_off;
            if p7_kind = K_TXT and p7_var(2) = '1' then
                case p7_seed(1 downto 0) is
                    when "00"   => v_scr := s_a(10 downto 1);
                    when "01"   => v_scr := s_a(11 downto 2);
                    when "10"   => v_scr := s_a(12 downto 3);
                    when others => v_scr := s_a(13 downto 4);
                end case;
                p8_lye <= resize(p7_lyw, 14) + signed(resize(v_scr, 14));
            else
                p8_lye <= resize(p7_lyw, 14) - v_offy;
            end if;
            if p7_dr < resize(p7_lx, 12) then p8_cx <= p7_dr(10 downto 0); else p8_cx <= p7_lx; end if;
            if p7_db < resize(p7_ly, 11) then p8_cy <= p7_db; else p8_cy <= resize(p7_ly, 11); end if;
            -- the frame label: band, position along it, length (16-unit characters), glyph row
            v_lab := '0'; v_neg := '0';
            if p7_w >= 320 then v_n8 := to_unsigned(8, 4);
            elsif p7_w >= 256 then v_n8 := to_unsigned(6, 4);
            elsif p7_w >= 128 then v_n8 := to_unsigned(2, 4);
            else v_n8 := to_unsigned(0, 4); end if;
            case st_ft is
                when "001" =>   -- elbow: negative, right-aligned in the top bar
                    if p7_ly >= 6 and p7_ly < 22 and p7_w >= 192 then v_lab := '1'; v_neg := '1'; end if;
                    v_fv := p7_ly(3 downto 0) - 6;
                when "010" | "011" | "110" =>
                    if p7_ly >= 4 and p7_ly < 20 and p7_lx >= 16 and p7_w >= 160 then v_lab := '1'; end if;
                    v_fv := p7_ly(3 downto 0) - 4;
                when "100" =>
                    if p7_ly >= 8 and p7_ly < 24 and p7_lx >= 16 and p7_w >= 160 then v_lab := '1'; end if;
                    v_fv := p7_ly(3 downto 0) - 8;
                when "101" =>   -- header: negative in the bar
                    if p7_ly >= 6 and p7_ly < 22 and p7_lx >= 12 and p7_w >= 128 then v_lab := '1'; v_neg := '1'; end if;
                    v_fv := p7_ly(3 downto 0) - 6;
                when others =>
                    v_fv := p7_ly(3 downto 0) - 4;
            end case;
            if st_ft = "001" then   -- counted so the label ends 8 units in from the right end
                v_lq := signed(resize(v_n8 & "0111", 13)) - signed(resize(p7_dr, 13));
            elsif st_ft = "101" then
                v_lq := signed(resize(p7_lx, 13)) - 12;
            else
                v_lq := signed(resize(p7_lx, 13)) - 16;
            end if;
            if p7_frm = '0' then v_lab := '0'; v_neg := '0'; end if;
            p8_lab <= v_lab; p8_lneg <= v_neg; p8_lq <= v_lq; p8_ln8 <= v_n8; p8_lfv <= v_fv;
            p8_lxw <= p7_lxw; p8_lyw <= p7_lyw; p8_win <= p7_win; p8_hin <= p7_hin;
            p8_lx <= p7_lx; p8_ly <= p7_ly; p8_dr <= p7_dr; p8_db <= p7_db; p8_w <= p7_w;
            p8_kind <= p7_kind; p8_pxc <= p7_pxc; p8_pyc <= p7_pyc; p8_col <= p7_col;
            p8_var <= p7_var; p8_seed <= p7_seed; p8_or <= p7_or; p8_frm <= p7_frm;
            p8_inl <= p7_inl; p8_ux <= p7_ux;

            -- S9: element cell; frame result
            v_e := unsigned(p8_lxe);
            case p8_pxc is
                when "000"  => v_ex := v_e(10 downto 4); v_fx := resize(v_e(3 downto 0), 11);
                               v_nx := resize(unsigned(p8_win(10 downto 4)), 7); v_ps := to_unsigned(16, 11);
                when "001"  => v_ex := v_e(11 downto 5); v_fx := resize(v_e(4 downto 0), 11);
                               v_nx := resize(unsigned(p8_win(11 downto 5)), 7); v_ps := to_unsigned(32, 11);
                when "010"  => v_ex := v_e(12 downto 6); v_fx := resize(v_e(5 downto 0), 11);
                               v_nx := resize(unsigned(p8_win(11 downto 6)), 7); v_ps := to_unsigned(64, 11);
                when "011"  => v_ex := resize(v_e(12 downto 7), 7); v_fx := resize(v_e(6 downto 0), 11);
                               v_nx := resize(unsigned(p8_win(11 downto 7)), 7); v_ps := to_unsigned(128, 11);
                when "100"  => v_ex := resize(v_e(12 downto 8), 7); v_fx := resize(v_e(7 downto 0), 11);
                               v_nx := resize(unsigned(p8_win(11 downto 8)), 7); v_ps := to_unsigned(256, 11);
                when others => v_ex := (others => '0'); v_fx := v_e(10 downto 0);
                               if p8_win > 0 then v_nx := to_unsigned(1, 7); else v_nx := (others => '0'); end if;
                               v_ps := unsigned(p8_win(10 downto 0));
            end case;
            p9_ex <= v_ex; p9_fx <= v_fx; p9_nx <= v_nx; p9_pxs <= v_ps;
            v_ok := p8_lxe >= 0 and v_ex < v_nx;
            v_e := unsigned(p8_lye);
            case p8_pyc is
                when "000"  => v_ey := v_e(11 downto 4); v_fy := resize(v_e(3 downto 0), 11);
                               v_ny := resize(unsigned(p8_hin(10 downto 4)), 7); v_ps := to_unsigned(16, 11);
                when "001"  => v_ey := v_e(12 downto 5); v_fy := resize(v_e(4 downto 0), 11);
                               v_ny := resize(unsigned(p8_hin(11 downto 5)), 7); v_ps := to_unsigned(32, 11);
                when "010"  => v_ey := v_e(13 downto 6); v_fy := resize(v_e(5 downto 0), 11);
                               v_ny := resize(unsigned(p8_hin(11 downto 6)), 7); v_ps := to_unsigned(64, 11);
                when "011"  => v_ey := resize(v_e(13 downto 7), 8); v_fy := resize(v_e(6 downto 0), 11);
                               v_ny := resize(unsigned(p8_hin(11 downto 7)), 7); v_ps := to_unsigned(128, 11);
                when "100"  => v_ey := resize(v_e(13 downto 8), 8); v_fy := resize(v_e(7 downto 0), 11);
                               v_ny := resize(unsigned(p8_hin(11 downto 8)), 7); v_ps := to_unsigned(256, 11);
                when others => v_ey := (others => '0'); v_fy := v_e(10 downto 0);
                               if p8_hin > 0 then v_ny := to_unsigned(1, 7); else v_ny := (others => '0'); end if;
                               v_ps := unsigned(p8_hin(10 downto 0));
            end case;
            p9_ey <= v_ey; p9_fy <= v_fy; p9_pys <= v_ps;
            if p8_kind = K_TXT and p8_var(2) = '1' then
                v_ok := v_ok and p8_lyw >= 0 and p8_lyw < p8_hin;
            else
                v_ok := v_ok and p8_lye >= 0 and resize(v_ey, 8) < resize(v_ny, 8);
            end if;
            p9_val <= f_b(v_ok);
            p9_inr <= f_b(p8_lxw >= 0 and p8_lxw < p8_win and p8_lyw >= 0 and p8_lyw < p8_hin);
            -- frame corners drawn by coverage: the elbow's outer corner (radius 28 about (32, 32)), its
            -- fillet (the bar outside radius 10 about (54, 34)), the bezel's corners (radius 16 about
            -- (20, 20) in folded coordinates); none of them reaches an element
            v_fm := "00";
            v_fl := p8_lx >= 44 and p8_lx < 54 and p8_ly >= 24 and p8_ly < 34 and not (p8_lx >= 52 and p8_ly >= 32);
            if p8_frm = '1' and st_ft = "001" then
                if p8_lx < 32 and p8_ly < 32 then v_fm := "01"; elsif v_fl then v_fm := "10"; end if;
            elsif p8_frm = '1' and st_ft = "100" then
                if p8_cx < 20 and p8_cy < 20 and (p8_cx < 12 or p8_cy < 12) then v_fm := "11"; end if;
            end if;
            p9_fm <= v_fm;
            if st_ft = "100" then   -- the coordinates the offsets come from (at S10)
                p9_fqx <= p8_cx(5 downto 0); p9_fqy <= p8_cy(5 downto 0);
            else
                p9_fqx <= p8_lx(5 downto 0); p9_fqy <= p8_ly(5 downto 0);
            end if;
            -- frame
            v_flx := resize(p8_lx, 12);
            v_fly := resize(p8_ly, 12);
            v_cls := "00";
            if p8_var(3) = '1' then v_ci := p8_col; else v_ci := "000"; end if;
            v_t := resize(st_t, 6);
            if p8_frm = '1' then
                case st_ft is
                    when "001" =>   -- elbow: top bar, left bar, round outer corner, inner fillet, label in the top bar
                        if p8_lx >= 4 and p8_ly >= 4 and p8_dr >= 4 and p8_db >= 4 then
                            if p8_ly < 24 or (p8_lx < 44 and not (p8_ly >= 64 and p8_ly(5 downto 0) < 4)) or v_fl then
                                v_cls := "01";
                            end if;
                        end if;
                    when "010" | "011" | "110" =>   -- box, brackets, chamfer
                        if p8_cx >= 4 and p8_ly >= 12 and p8_db >= 4 then
                            v_flx := resize(p8_cx, 12) - 4;
                            if p8_ly < resize(p8_db, 10) + 8 then
                                v_fly := resize(p8_ly, 12) - 12;
                            else
                                v_fly := resize(p8_db, 12) - 4;
                            end if;
                            if st_ft = "010" then
                                if v_flx < v_t or v_fly < v_t then v_cls := "10"; end if;
                            elsif st_ft = "011" then
                                if (v_flx < v_t and v_fly < 24) or (v_fly < v_t and v_flx < 24) then v_cls := "10"; end if;
                            else
                                if v_flx + v_fly >= 16 then
                                    if v_flx < v_t or v_fly < v_t or v_flx + v_fly < 16 + v_t + resize(v_t(3 downto 1), 12) then
                                        v_cls := "10";
                                    end if;
                                end if;
                            end if;
                        end if;
                    when "100" =>   -- bezel: a filled rounded panel (corners radius 16, by coverage)
                        if (p8_cx >= 4 and p8_cy >= 4) or v_fm = "11" then
                            v_cls := "11";
                        end if;
                    when "101" =>   -- header bar over a box
                        if p8_lx >= 4 and p8_ly >= 4 and p8_dr >= 4 and p8_db >= 4 then
                            if p8_ly < 24 then
                                v_cls := "01";
                            elsif p8_cx < 4 + v_t or p8_db < 4 + v_t then
                                v_cls := "10";
                            end if;
                        end if;
                    when "111" =>   -- hazard bar over a heavy box
                        if p8_lx >= 4 and p8_ly >= 4 and p8_dr >= 4 and p8_db >= 4 then
                            if p8_ly < 24 then
                                if (p8_lx(4) xor p8_ly(4)) = '1' then
                                    v_cls := "01"; v_ci := "011";
                                end if;
                            elsif p8_cx < 4 + shift_left(v_t, 1) or p8_db < 4 + shift_left(v_t, 1) then
                                v_cls := "10";
                            end if;
                        end if;
                    when others =>
                        null;
                end case;
            end if;
            -- the label's character (16 units): inside the label's length?
            v_lab := p8_lab;
            if p8_lq(12) = '1' or p8_lq(11 downto 8) /= "0000" or unsigned(p8_lq(7 downto 4)) >= p8_ln8 then
                v_lab := '0';
            end if;
            if s_flab = '0' then v_lab := '0'; end if;
            p9_fidx <= unsigned(p8_lq(6 downto 4));
            p9_fgu  <= unsigned(p8_lq(3 downto 0));
            p9_fgv  <= p8_lfv;
            p9_frc <= v_cls; p9_frci <= v_ci; p9_frl <= v_lab; p9_frn <= p8_lneg;
            -- background dots every 32 units
            p9_bgd <= f_b(p8_ux(4 downto 1) = "0000" and p1_uy(4 downto 1) = "0000");
            p9_kind <= p8_kind; p9_pxc <= p8_pxc; p9_col <= p8_col; p9_var <= p8_var; p9_seed <= p8_seed;
            p9_or <= p8_or; p9_inl <= p8_inl; p9_ux <= p8_ux;

            -- S10: element halves, folds, body halves and corner radius; text place; hash round 1; camera address
            v_hx := p9_pxs(10 downto 1);
            if p9_fx < resize(v_hx, 11) then p10_ax <= v_hx - 1 - p9_fx(9 downto 0); else p10_ax <= p9_fx(9 downto 0) - v_hx; end if;
            v_rm := signed(resize(v_hx, 11)) - signed(resize(st_g2, 11));
            p10_hbx <= shift_left(signed(resize(v_hx, 12)), 1) - signed(resize(st_g2, 12));
            v_hx := p9_pys(10 downto 1);
            if p9_fy < resize(v_hx, 11) then p10_ay <= v_hx - 1 - p9_fy(9 downto 0); else p10_ay <= p9_fy(9 downto 0) - v_hx; end if;
            v_rn := signed(resize(v_hx, 11)) - signed(resize(st_g2, 11));
            p10_hby1  <= shift_left(signed(resize(v_hx, 12)), 1) - signed(resize(st_g21, 12));
            p10_hby20 <= shift_left(signed(resize(v_hx, 12)), 1) - signed(resize(st_g220, 12));
            p10_bhx <= v_rm;
            p10_bhy <= v_rn;
            if v_rm < v_rn then v_q := resize(v_rm, 12); else v_q := resize(v_rn, 12); end if;
            if v_q < 0 then v_q := (others => '0'); end if;
            case st_rnd is
                when "00"   => p10_rr <= (others => '0');
                when "01"   => p10_rr <= unsigned(v_q(11 downto 2));
                when "10"   => p10_rr <= unsigned(v_q(10 downto 1));
                when others => p10_rr <= unsigned(v_q(9 downto 0));
            end case;
            p10_fx <= p9_fx; p10_fy <= p9_fy;
            p10_cpos <= p9_ex(2 downto 0);
            p10_exr  <= p9_nx - 1 - p9_ex;
            case p9_pxc is
                when "000"  => p10_gu <= p9_fx(3 downto 0) & "000"; p10_gv <= p9_fy(3 downto 0) & "000";
                when "001"  => p10_gu <= p9_fx(4 downto 0) & "00";  p10_gv <= p9_fy(4 downto 0) & "00";
                when "010"  => p10_gu <= p9_fx(5 downto 0) & '0';   p10_gv <= p9_fy(5 downto 0) & '0';
                when others => p10_gu <= p9_fx(6 downto 0);         p10_gv <= p9_fy(6 downto 0);
            end case;
            -- hash key: element (column, row), text (word slot, row) or a readout's panel alone
            if p9_kind = K_TXT then
                v_k := ("00000" & p9_ey & "000") xor resize(p9_ex(6 downto 3), 16);
            elsif p9_kind = K_RDO then
                v_k := (others => '0');
            else
                v_k := ("000" & p9_ey(5 downto 0) & p9_ex);
            end if;
            v_k := v_k xor (p9_seed & x"00") xor (x"00" & p9_seed);
            p10_h <= f_h1(v_k);
            -- the camera at the element's centre
            v_cxs := resize(p9_ux, 12) + resize(p9_pxs(10 downto 1), 12) - resize(p9_fx, 12);
            v_cys := resize(unsigned(p1_uy(9 downto 0)), 12) + resize(p9_pys(10 downto 1), 12) - resize(p9_fy, 12);
            cam_ra <= v_cys(9 downto 5) & v_cxs(10 downto 5);
            p10_val <= p9_val; p10_inr <= p9_inr; p10_inl <= p9_inl; p10_or <= p9_or;
            p10_fm <= p9_fm;
            case p9_fm is   -- the frame corner's centre; its offsets from it
                when "01"   => v_kx := to_unsigned(32, 6); v_ky := to_unsigned(32, 6);
                when "10"   => v_kx := to_unsigned(54, 6); v_ky := to_unsigned(34, 6);
                when others => v_kx := to_unsigned(20, 6); v_ky := to_unsigned(20, 6);
            end case;
            p10_fqx <= v_kx - p9_fqx; p10_fqy <= v_ky - p9_fqy;
            p10_kind <= p9_kind; p10_pxc <= p9_pxc; p10_col <= p9_col; p10_var <= p9_var; p10_seed <= p9_seed;
            p10_frc <= p9_frc; p10_frci <= p9_frci; p10_frl <= p9_frl; p10_frn <= p9_frn; p10_bgd <= p9_bgd;
            p10_fidx <= p9_fidx; p10_fgu <= p9_fgu; p10_fgv <= p9_fgv;

            -- S11: corner offsets, edge flags, bar position, the button label box; hash round 2
            v_ox := signed(resize(p10_ax, 12)) - resize(p10_bhx, 12);   -- < 0 inside the body
            v_oy := signed(resize(p10_ay, 12)) - resize(p10_bhy, 12);
            if p10_fm = "00" then
                v_q := v_ox + signed(resize(p10_rr, 12));
                if v_q < 0 then p11_qx <= (others => '0');
                elsif v_q > 1023 then p11_qx <= (others => '1');
                else p11_qx <= unsigned(v_q(9 downto 0)); end if;
                v_q := v_oy + signed(resize(p10_rr, 12));
                if v_q < 0 then p11_qy <= (others => '0');
                elsif v_q > 1023 then p11_qy <= (others => '1');
                else p11_qy <= unsigned(v_q(9 downto 0)); end if;
                p11_rr <= p10_rr - 1;
            else
                p11_qx <= resize(p10_fqx, 10); p11_qy <= resize(p10_fqy, 10);
                case p10_fm is
                    when "01"   => p11_rr <= to_unsigned(27, 10);
                    when "10"   => p11_rr <= to_unsigned(9, 10);
                    when others => p11_rr <= to_unsigned(15, 10);
                end case;
            end if;
            p11_fm <= p10_fm;
            p11_sq <= f_b(p10_rr = 0);
            p11_oxb <= not v_ox(11);
            p11_oyb <= not v_oy(11);
            p11_ext <= f_b(v_ox + signed(resize(st_t, 12)) >= 0);
            p11_eyt <= f_b(v_oy + signed(resize(st_t, 12)) >= 0);
            p11_rsq <= f_b(p10_rr(9 downto 4) = "000000" and p10_rr(3 downto 0) <= st_t);
            if p10_or = '0' then
                p11_acen <= f_b(p10_ax < 2);
                v_pa := p10_hby1;                           -- hp + bh - 1 - f, from the bottom
                v_pm := signed(resize(p10_fy, 12));
                v_l  := shift_left(resize(p10_bhy, 12), 1);
            else
                p11_acen <= f_b(p10_ay < 2);
                v_pa := signed(resize(p10_fx, 12));          -- f - hp + bh = f - g2, from the left
                v_pm := signed(resize(st_g2, 12));
                v_l  := shift_left(resize(p10_bhx, 12), 1);
            end if;
            v_pb := v_pa - v_pm;
            if v_pb < 0 then p11_posb <= (others => '0'); else p11_posb <= unsigned(v_pb(10 downto 0)); end if;
            if v_l < 0 then v_lu := (others => '0'); else v_lu := unsigned(v_l(10 downto 0)); end if;
            p11_len  <= v_lu;
            p11_seg  <= f_b(v_pb(3 downto 2) /= "11");
            p11_warn <= f_b(v_pb >= signed('0' & (v_lu - shift_right(v_lu, 2))));
            -- the button / bar label: up to 4 (bars 8) 16-unit characters at the body's bottom right,
            -- right end at hp + bh - (4 + rr), bottom 4 above the body's
            v_ins := to_unsigned(4, 10) + p10_rr;
            v_bi  := resize(p10_bhx, 12) - signed(resize(v_ins, 12));   -- half the room
            if v_bi < 8 or p10_bhy < 12 or s_elab = '0' or not (p10_kind = K_BTN or p10_kind = K_BAR) then
                v_n8 := (others => '0');
            elsif v_bi >= 32 and p10_kind /= K_BAR then
                v_n8 := to_unsigned(4, 4);
            elsif v_bi >= 64 then
                v_n8 := to_unsigned(8, 4);
            else
                v_n8 := resize(unsigned(v_bi(5 downto 3)), 4);
            end if;
            v_lx1 := p10_hbx - signed(resize(v_ins, 12));
            v_lb  := signed(resize(p10_fx, 12)) - v_lx1;          -- -16 n .. -1 inside
            v_nl  := unsigned(not v_lb);                            -- 0 .. 16 n - 1 inside
            v_lt  := signed(resize(p10_fy, 12)) - p10_hby20;       -- 0 .. 15 inside
            p11_lreg <= f_b(v_n8 /= 0 and v_lb(11) = '1' and v_nl(10 downto 4) < resize(v_n8, 7)
                            and v_lt(11 downto 4) = "00000000");
            p11_lo  <= "0000" & (unsigned(v_lb(6 downto 4)) + v_n8(2 downto 0)) & unsigned(v_lb(3 downto 0));
            p11_lgv <= unsigned(v_lt(3 downto 0));
            p11_h <= f_h2(p10_h);
            p11_cm <= s_lpar & p10_bgd & p10_frn & p10_frl & std_logic_vector(p10_frci)
                      & std_logic_vector(p10_frc) & p10_inr & p10_inl;
            if p10_frl = '1' then
                p11_x <= "00" & std_logic_vector(p10_exr) & std_logic_vector(p10_fgv) & "000"
                         & std_logic_vector(p10_fgu) & "000" & std_logic_vector(p10_fidx);
            else
                p11_x <= std_logic_vector(p10_pxc(1 downto 0)) & std_logic_vector(p10_exr)
                         & std_logic_vector(p10_gv) & std_logic_vector(p10_gu) & std_logic_vector(p10_cpos);
            end if;

            -- S12: hash round 3; what the text and values paths take from here
            p12_h    <= f_h3(p11_h);
            p12_x    <= p11_x;
            p12_lreg <= p11_lreg; p12_lo <= p11_lo; p12_lgv <= p11_lgv;
            p12_frl  <= p11_cm(7);
            p12_len  <= p11_len(10 downto 2);
        end if;
    end process;

    -- scalars carried S11 .. S12
    p_dly : process(clk)
    begin
        if rising_edge(clk) then
            pd_kind(11) <= p10_kind; pd_col(11) <= p10_col; pd_var(11) <= p10_var; pd_seed(11) <= p10_seed;
            pd_val(11)  <= p10_val;
            pd_kind(12) <= pd_kind(11); pd_col(12) <= pd_col(11); pd_var(12) <= pd_var(11);
            pd_seed(12) <= pd_seed(11); pd_val(12) <= pd_val(11);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The context ring: S11's word written, read back at S19, into fabric at S20
    --   [10:0] inl inr frc frci frl frn bgd lp  [13:11] kind  [16:14] colour
    --   [20:17] variant  [21] element valid  [25:22] oxb oyb ext eyt  [35:26] radius - 1
    --   [36] radius 0  [46] radius <= t  [57:47] bar position  [58] segment  [59] warn
    --   [60] slider track  [62:61] frame corner
    ---------------------------------------------------------------------------
    p_ctx : process(all)
        variable v : std_logic_vector(63 downto 0);
    begin
        v := (others => '0');
        v(10 downto 0)  := p11_cm;
        v(13 downto 11) := std_logic_vector(pd_kind(11));
        v(16 downto 14) := std_logic_vector(pd_col(11));
        v(20 downto 17) := std_logic_vector(pd_var(11));
        v(21) := pd_val(11);
        v(22) := p11_oxb; v(23) := p11_oyb; v(24) := p11_ext; v(25) := p11_eyt;
        v(35 downto 26) := std_logic_vector(p11_rr);
        v(36) := p11_sq;
        v(46) := p11_rsq;
        v(62 downto 61) := std_logic_vector(p11_fm);
        v(57 downto 47) := std_logic_vector(p11_posb);
        v(58) := p11_seg; v(59) := p11_warn; v(60) := p11_acen;
        ctx_in <= v;
    end process;

    ---------------------------------------------------------------------------
    -- Distance S12 .. S16 of the corner offsets (rounded bodies, pills, circles), 1/8 units, carried to S20
    ---------------------------------------------------------------------------
    p_dist : process(clk)
        variable v_a : unsigned(16 downto 0);
        variable v_m : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            -- S12: the larger and the smaller offset
            if p11_qx > p11_qy then
                d12_mx <= p11_qx; d12_mn <= p11_qy;
            else
                d12_mx <= p11_qy; d12_mn <= p11_qx;
            end if;
            -- S13: 8 mx + mn, 7 mx, mx + mn (all in 1/8 units: d = max of 8 mx + mn, 7 mx + 4 mn, 45 (mx + mn) / 8,
            -- within -1.2 % .. +0.8 % of the true distance)
            d13_f1 <= shift_left(resize(d12_mx, 14), 3) + resize(d12_mn, 14);
            d13_a2 <= shift_left(resize(d12_mx, 14), 3) - resize(d12_mx, 14);
            d13_s  <= resize(d12_mx, 11) + resize(d12_mn, 11);
            d13_mn <= d12_mn;
            -- S14: 7 mx + 4 mn; 5 (mx + mn)
            d14_f2 <= d13_a2 + shift_left(resize(d13_mn, 14), 2);
            d14_t  <= shift_left(resize(d13_s, 13), 2) + resize(d13_s, 13);
            d14_f1 <= d13_f1;
            -- S15: 45 (mx + mn) / 8; the larger of the other two
            v_a := shift_left(resize(d14_t, 17), 3) + resize(d14_t, 17);
            d15_f3 <= v_a(16 downto 3);
            if d14_f1 > d14_f2 then d15_m12 <= d14_f1; else d15_m12 <= d14_f2; end if;
            -- S16: the largest
            if d15_f3 > d15_m12 then v_m := d15_f3; else v_m := d15_m12; end if;
            if v_m(13) = '1' then dd(16) <= (others => '1'); else dd(16) <= v_m(12 downto 0); end if;
            for i in 17 to 20 loop
                dd(i) <= dd(i - 1);
            end loop;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Values S12 .. S20: two triangle LFOs an element, mixed toward the camera
    -- by Camera, plus P12's offset, clamped; times a length (meters); lit
    -- against the element's threshold; blink
    ---------------------------------------------------------------------------
    p_val : process(clk)
        variable v_s  : unsigned(8 downto 0);
        variable v_m  : signed(11 downto 0);
        variable v_b  : natural range 0 to 19;
        variable v_lt : unsigned(16 downto 0);
        variable v_kk : unsigned(4 downto 0);
        variable v_g0, v_g1, v_g2, v_g3 : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            -- S12: the camera, out of block RAM into fabric
            v12_cam <= unsigned(cam_q);
            -- S13: the phases, the threshold, blink, the length
            v13_pa <= s_a(12 downto 4) + p12_h(8 downto 0);
            if p12_h(9) = '1' then
                v13_pb <= s_a(10 downto 2) + p12_h(15 downto 7);
            else
                v13_pb <= s_a(11 downto 3) + p12_h(15 downto 7);
            end if;
            v13_thr <= p12_h(15 downto 8);
            v_b := 6 + to_integer(p12_h(13 downto 12));
            v13_blk <= f_b(resize(p12_h(11 downto 9), 4) < st_blk and s_a(v_b) = '1');
            v13_cam <= v12_cam;
            vd_len(13) <= p12_len;
            for i in 14 to 18 loop
                vd_len(i) <= vd_len(i - 1);
            end loop;
            -- S14: the LFO value
            v_s := resize(f_tri(v13_pa), 9) + resize(f_tri(v13_pb), 9);
            v14_vi  <= v_s(8 downto 1);
            v14_cam <= v13_cam; v14_thr <= v13_thr; v14_blk <= v13_blk;
            -- S15
            v15_d  <= signed(resize(v14_cam, 10)) - signed(resize(v14_vi, 10));
            v15_vi <= v14_vi; v15_thr <= v14_thr; v15_blk <= v14_blk;
            -- S16
            -- d x K6 / 2 (0 .. 16) as gated shift-adds; the value and its small ripple
            v_kk := s_k6(5 downto 1);
            v_g0 := (others => '0'); v_g1 := (others => '0'); v_g2 := (others => '0'); v_g3 := (others => '0');
            if v_kk(0) = '1' then v_g0 := resize(v15_d, 14); end if;
            if v_kk(1) = '1' then v_g1 := shift_left(resize(v15_d, 14), 1); end if;
            if v_kk(2) = '1' then v_g2 := shift_left(resize(v15_d, 14), 2); end if;
            if v_kk(3) = '1' then v_g3 := shift_left(resize(v15_d, 14), 3); end if;
            v16_p0 <= v_g0 + v_g1;
            if v_kk(4) = '1' then
                v16_p1 <= shift_left(resize(v15_d, 14), 4);
            else
                v16_p1 <= v_g2 + v_g3;
            end if;
            v16_q  <= signed(resize(v15_vi, 11)) + signed(resize(v15_vi(7 downto 4), 11)) - 8;
            v16_vi <= v15_vi; v16_thr <= v15_thr; v16_blk <= v15_blk;
            -- S17: the mix, and a small ripple so a full camera still lives
            v_m := resize(v16_q, 12) + resize(shift_right(v16_p0 + v16_p1, 4), 12);
            v17_m <= v_m(10 downto 0);
            v17_thr <= v16_thr; v17_blk <= v16_blk;
            -- S18: P12
            v_m := resize(v17_m, 12) + resize(s_off, 12);
            if v_m < 0 then
                v18_lev <= (others => '0');
            elsif v_m > 255 then
                v18_lev <= (others => '1');
            else
                v18_lev <= unsigned(v_m(7 downto 0));
            end if;
            v18_thr <= v17_thr; v18_blk <= v17_blk;
            -- S19: x length in two partial products; lit
            v19_ml  <= v18_lev(3 downto 0) * vd_len(18);
            v19_mh  <= v18_lev(7 downto 4) * vd_len(18);
            v19_lit <= f_b(v18_lev > v18_thr and v18_blk = '0');
            -- S20
            v_lt := shift_left(resize(v19_mh, 17), 4) + resize(v19_ml, 17);
            v20_ll  <= v_lt(16 downto 6);
            v20_lit <= v19_lit;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Text S13 .. S20: the glyph code (a word table, digits, the clock), then
    -- the bitmap font: 5 x 7 glyphs in 8 x 8 cells, a 1024 x 8 table
    ---------------------------------------------------------------------------
    p_txt : process(clk)
        variable v_idx : unsigned(2 downto 0);
        variable v_nib : unsigned(3 downto 0);
        variable v_c   : unsigned(6 downto 0);
        variable v_wm, v_on, v_neg : std_logic;
        variable v_wa  : unsigned(8 downto 0);
        variable v_u, v_v : unsigned(6 downto 0);
        variable v_pc  : unsigned(1 downto 0);
        variable v_exr : unsigned(6 downto 0);
        variable v_h   : unsigned(15 downto 0);
        variable v_k   : unsigned(2 downto 0);
        variable v_d   : unsigned(3 downto 0);
        variable v_cu, v_cv : unsigned(7 downto 0);
        variable v_md  : unsigned(2 downto 0);
        variable v_val : unsigned(4 downto 0);
        variable v_b7, v_d7 : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            -- S13: the code, as a mode and a value (the code's one adder is at S14)
            v_h   := p12_h;
            v_k   := pd_kind(12);
            v_idx := unsigned(p12_x(2 downto 0));
            v_u   := unsigned(p12_x(9 downto 3));
            v_v   := unsigned(p12_x(16 downto 10));
            v_exr := unsigned(p12_x(23 downto 17));
            v_pc  := unsigned(p12_x(25 downto 24));
            v_wm := '0'; v_on := '0'; v_neg := '0';
            v_c  := (others => '0'); v_md := "000"; v_val := (others => '0');
            v_wa := pd_seed(12)(7 downto 2) & v_idx;
            -- a nibble a character (digits)
            case v_idx(1 downto 0) is
                when "00"   => v_nib := v_h(15 downto 12);
                when "01"   => v_nib := v_h(11 downto 8);
                when "10"   => v_nib := v_h(7 downto 4);
                when others => v_nib := v_h(3 downto 0);
            end case;
            if v_idx(2) = '1' then v_nib := v_nib xor v_h(9 downto 6); end if;
            if p12_frl = '1' then   -- the frame's label
                v_on := '1'; v_wm := '1';
            elsif (v_k = K_BTN or v_k = K_BAR) and p12_lreg = '1' and pd_val(12) = '1' then
                v_idx := p12_lo(6 downto 4);
                v_u   := p12_lo(3 downto 0) & "000";
                v_v   := p12_lgv & "000";
                v_pc  := "00";
                v_on  := '1';
                if v_k = K_BAR then
                    v_wm := '1';
                    v_wa := v_h(5 downto 0) & v_idx;
                elsif pd_var(12)(0) = '0' and v_idx = 0 then
                    v_md := "100"; v_val := v_h(4 downto 0);
                else
                    case v_idx(1 downto 0) is
                        when "00"   => v_d := v_h(15 downto 12);
                        when "01"   => v_d := v_h(11 downto 8);
                        when "10"   => v_d := v_h(7 downto 4);
                        when others => v_d := v_h(3 downto 0);
                    end case;
                    v_md := "010"; v_val := '0' & v_d;
                end if;
            elsif v_k = K_TXT and pd_val(12) = '1' then
                v_on  := '1';
                v_neg := v_h(14) and pd_var(12)(3);
                v_wa  := v_h(5 downto 0) & v_idx;
                if v_h(7) = '1' then v_nib := v_nib + s_a(10 downto 7) + resize(v_idx, 4); end if;
                if pd_var(12)(1 downto 0) = "00" or (pd_var(12)(1 downto 0) = "01" and v_h(6) = '1') then
                    v_wm := '1';
                elsif v_idx = 7 then
                    null;
                elsif pd_var(12)(1 downto 0) = "11" then   -- hex
                    v_md := "011"; v_val := '0' & v_nib;
                elsif v_idx = 3 then
                    case v_h(1 downto 0) is
                        when "00"   => v_c := (others => '0');
                        when "01"   => v_c := to_unsigned(37, 7);   -- .
                        when "10"   => v_c := to_unsigned(38, 7);   -- :
                        when others => v_c := to_unsigned(39, 7);   -- -
                    end case;
                else
                    v_md := "010"; v_val := '0' & v_nib;
                end if;
            elsif v_k = K_RDO and pd_val(12) = '1' then
                v_on := '1';
                case pd_var(12)(1 downto 0) is
                    when "00" =>   -- the elapsed-time clock HH:MM:SS
                        v_md := "001";
                        case to_integer(v_exr) is
                            when 0 => v_val := '0' & m_s1;
                            when 1 => v_val := '0' & m_s10;
                            when 2 => v_md := "000"; v_c := to_unsigned(38, 7);
                            when 3 => v_val := '0' & m_m1;
                            when 4 => v_val := '0' & m_m10;
                            when 5 => v_md := "000"; v_c := to_unsigned(38, 7);
                            when 6 => v_val := '0' & m_h1;
                            when 7 => v_val := '0' & m_h10;
                            when others => v_md := "000";
                        end case;
                    when "01" =>   -- a counter with a letter: X-0000
                        v_md := "001";
                        case to_integer(v_exr) is
                            when 0 => v_val := '0' & c_d0;
                            when 1 => v_val := '0' & c_d1;
                            when 2 => v_val := '0' & c_d2;
                            when 3 => v_val := '0' & c_d3;
                            when 4 => v_md := "000"; v_c := to_unsigned(39, 7);
                            when 5 => v_md := "100"; v_val := '0' & pd_seed(12)(3 downto 0);
                            when others => v_md := "000";
                        end case;
                    when "10" =>   -- a drifting reading +00.00
                        v_md := "010";
                        case to_integer(v_exr) is
                            when 0 => v_val := '0' & (v_h(3 downto 0) + s_a(11 downto 8));
                            when 1 => v_val := '0' & (v_h(7 downto 4) + s_a(13 downto 10));
                            when 2 => v_md := "000"; v_c := to_unsigned(37, 7);
                            when 3 => v_val := '0' & v_h(11 downto 8);
                            when 4 => v_val := '0' & v_h(15 downto 12);
                            when 5 => v_md := "000";
                                      if v_h(0) = '1' then v_c := to_unsigned(41, 7); else v_c := to_unsigned(39, 7); end if;
                            when others => v_md := "000";
                        end case;
                    when others =>   -- a bearing 00/000
                        case to_integer(v_exr) is
                            when 0 => v_md := "001"; v_val := '0' & c_d1;
                            when 1 => v_md := "001"; v_val := '0' & c_d2;
                            when 2 => v_md := "010"; v_val := '0' & v_h(3 downto 0);
                            when 3 => v_c := to_unsigned(40, 7);
                            when 4 => v_md := "010"; v_val := '0' & v_h(7 downto 4);
                            when 5 => v_md := "010"; v_val := '0' & v_h(11 downto 8);
                            when others => null;
                        end case;
                end case;
            end if;
            x13_md <= v_md; x13_val <= v_val;
            x13_wm <= v_wm; x13_on <= v_on; x13_neg <= v_neg; x13_c <= v_c;
            x13_u <= v_u; x13_v <= v_v; x13_pc <= v_pc;
            word_ra <= v_wa;
            -- S14: the code = base + value (digits 27 + d, hex letters n - 9, letters h + 1 or h - 25)
            case x13_md is
                when "001"  => v_b7 := to_unsigned(27, 7); v_d7 := resize(x13_val(3 downto 0), 7);
                when "010"  => v_b7 := to_unsigned(27, 7); v_d7 := resize(f_dig(x13_val(3 downto 0)), 7);
                when "011"  => v_d7 := resize(x13_val(3 downto 0), 7);
                               if x13_val(3 downto 0) < 10 then v_b7 := to_unsigned(27, 7); else v_b7 := to_unsigned(119, 7); end if;
                when "100"  => v_d7 := resize(x13_val, 7);
                               if x13_val >= 26 then v_b7 := to_unsigned(103, 7); else v_b7 := to_unsigned(1, 7); end if;
                when others => v_b7 := x13_c; v_d7 := (others => '0');
            end case;
            x14_c <= v_b7 + v_d7;
            x14_wm <= x13_wm; x14_u <= x13_u; x14_v <= x13_v;
            xd_on(14) <= x13_on; xd_neg(14) <= x13_neg;
            for i in 15 to 20 loop
                xd_on(i) <= xd_on(i - 1); xd_neg(i) <= xd_neg(i - 1);
            end loop;
            -- S15: the word table's character; the bitmap's column and row, sampled 1 unit in from
            -- the cell's top left so the 5 x 7 glyph sits centred
            if x14_wm = '1' then x15_c <= unsigned(word_q); else x15_c <= x14_c; end if;
            v_cu := resize(x14_u, 8) - 8;
            v_cv := resize(x14_v, 8) - 8;
            x15_col <= v_cu(6 downto 4);
            x15_row <= v_cv(6 downto 4);
            x15_bl  <= v_cu(7) or v_cv(7);
            -- S16: the script and the font's address
            gl_ra <= f_map(x15_c, st_al, st_ab, st_s7) & x15_row;
            x16_col <= x15_col; x16_bl <= x15_bl;
            -- S17: (the font table)
            x17_col <= x16_col; x17_bl <= x16_bl;
            -- S18: the row into fabric
            x18_m <= gl_q; x18_col <= x17_col; x18_bl <= x17_bl;
            -- S19: the glyph's pixel
            x19_g <= x18_m(to_integer(x18_col)) and not x18_bl and xd_on(18);
            -- S20
            x20_g <= x19_g;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- S20 / S21: the ring's word into fabric; the signed edge distances, the bar tests
    ---------------------------------------------------------------------------
    p_cls : process(clk)
        variable c    : std_logic_vector(63 downto 0);
        variable v_t  : unsigned(10 downto 0);
        variable v_pb : unsigned(10 downto 0);
        variable v_d  : signed(12 downto 0);
        variable v_cw : signed(12 downto 0);
        variable v_e  : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            f20_c <= ctx_q;
            c   := f20_c;
            v_t := resize(st_t, 11);
            -- the signed distance (1/8 units) to the body's edge and to its inside's edge, half a unit
            -- in from the pixel centres, held to +-16 units; a square body (radius 0) and a square inside
            -- (radius <= stroke) are tested directly
            -- distance - radius + 1/2 = distance - ((radius - 1) x 8 + 4); the inside's edge is t further in
            v_e := signed(resize(dd(20), 16)) - signed(resize(unsigned(c(35 downto 26)) & "100", 16));
            if v_e > 127 then f21_sdo <= to_signed(127, 8);
            elsif v_e < -128 then f21_sdo <= to_signed(-128, 8);
            else f21_sdo <= v_e(7 downto 0); end if;
            v_e := v_e + signed(resize(st_t & "000", 16));
            if v_e > 127 then f21_sdi <= to_signed(127, 8);
            elsif v_e < -128 then f21_sdi <= to_signed(-128, 8);
            else f21_sdi <= v_e(7 downto 0); end if;
            f21_val <= c(21);
            f21_sq  <= c(36);
            f21_fm  <= unsigned(c(62 downto 61));
            f21_bin <= not c(22) and not c(23);
            f21_rsq <= c(46);
            f21_iin <= not c(24) and not c(25);
            -- the bar's fill and cap
            v_pb := unsigned(c(57 downto 47));
            v_d  := signed(resize(v_pb, 13)) - signed(resize(v20_ll, 13));
            f21_fill <= v_d(12);
            v_cw := signed(resize(v_t, 13)) + 3;
            f21_cap <= f_b(v_d + v_cw >= 0 and v_d < v_cw);
            f21_seg <= c(58); f21_warn <= c(59); f21_acen <= c(60);
            f21_g <= x20_g; f21_neg <= xd_neg(20); f21_ton <= xd_on(20); f21_lit <= v20_lit;
            f21_cm   <= c(10 downto 0);
            f21_kind <= unsigned(c(13 downto 11));
            f21_col  <= unsigned(c(16 downto 14));
            f21_var  <= unsigned(c(20 downto 17));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- S22: each kind's picture on its body, inside and ring (colour index, level: 3 full, 2 half,
    -- 1 quarter); the outer and inner edge coverage
    ---------------------------------------------------------------------------
    p_kind : process(clk)
        -- one element's colour (on, index, level) for a pixel on its body, inside or not
        function f_wid(k : unsigned(2 downto 0); inner, fill, cap, seg, warn, acen, g, neg, ton, lit : std_logic;
                       col : unsigned(2 downto 0); var : unsigned(3 downto 0); fl : unsigned(1 downto 0))
                       return unsigned is
            variable v_on : std_logic;
            variable v_ci, v_alt : unsigned(2 downto 0);
            variable v_lv : unsigned(1 downto 0);
            variable v_sol : boolean;
            variable v_look : unsigned(1 downto 0);
        begin
            v_on := '0'; v_ci := col; v_lv := "11";
            if col = 4 then v_alt := "001"; else v_alt := col + 1; end if;
            v_sol := fl = "00" or fl = "11" or (fl = "10" and var(2) = '1');
            case k is
                when K_BTN =>
                    v_on := '1';
                    if lit = '1' then
                        if not v_sol and inner = '1' then
                            if var(1) = '1' then v_ci := v_alt; else v_lv := "10"; end if;
                        end if;
                        if g = '1' then v_lv := "00"; end if;
                    elsif v_sol then
                        v_ci := "101";
                        if g = '1' then v_ci := "110"; end if;
                    elsif inner = '1' then
                        if g = '1' then v_ci := "110"; else v_on := '0'; end if;
                    end if;
                when K_LIT =>
                    v_on := '1';
                    if lit = '1' then
                        if not v_sol and inner = '1' then v_ci := v_alt; end if;
                    elsif v_sol then
                        v_lv := "01";
                    elsif inner = '1' then
                        v_on := '0';
                    else
                        v_lv := "10";
                    end if;
                when K_MTR =>
                    v_look := var(1 downto 0);
                    if fl = "11" then v_look := "10"; end if;
                    v_on := '1';
                    case v_look is
                        when "00" =>   -- a bar
                            if fill = '1' then
                                if warn = '1' then v_ci := "100"; end if;
                            elsif v_sol then
                                v_ci := "101";
                            elsif inner = '1' then
                                v_on := '0';
                            end if;
                        when "01" =>   -- LED segments
                            if seg = '0' then
                                v_on := '0';
                            elsif fill = '1' then
                                if warn = '1' then v_ci := "100"; end if;
                            else
                                v_lv := "01";
                            end if;
                        when "10" =>   -- a slider: track and cap
                            if cap = '1' then
                                null;
                            elsif acen = '1' then
                                if fill = '0' then v_ci := "101"; end if;
                            else
                                v_on := '0';
                            end if;
                        when others => -- a framed fill
                            if fill = '0' and inner = '1' then
                                v_ci := "101"; v_lv := "01";
                            end if;
                    end case;
                when K_TXT =>
                    if ton = '1' then
                        v_on := '1';
                        if neg = '1' then
                            if g = '1' then v_lv := "00"; end if;
                        elsif g = '1' then
                            v_ci := "110";
                        else
                            v_on := '0';
                        end if;
                    end if;
                when K_RDO =>
                    if ton = '1' then
                        if g = '1' then
                            v_on := '1';
                        elsif var(2) = '1' then
                            v_on := '1'; v_ci := "101"; v_lv := "01";
                        end if;
                    end if;
                when K_BAR =>
                    v_on := '1';
                    if g = '1' then v_lv := "00"; end if;
                when others =>
                    null;
            end case;
            return v_on & v_ci & v_lv;
        end function;
        -- coverage in eighths from a signed edge distance (1/8 units): a ramp about a pixel wide
        function f_cov(d : signed(7 downto 0); m : unsigned(1 downto 0)) return unsigned is
            variable v_s : signed(9 downto 0);
            variable v_c : signed(9 downto 0);
        begin
            if m = "00" then
                v_s := resize(d, 10);                      -- 1080 lines: 1 unit a pixel
            else
                v_s := resize(shift_right(d, 1), 10);      -- 720 lines (1.5 a pixel) and SD (about 2)
            end if;
            v_c := to_signed(4, 10) - v_s;
            if v_c < 0 then return to_unsigned(0, 4);
            elsif v_c > 8 then return to_unsigned(8, 4);
            else return unsigned(v_c(3 downto 0)); end if;
        end function;
    begin
        if rising_edge(clk) then
            f22_pi <= f_wid(f21_kind, '1', f21_fill, f21_cap, f21_seg, f21_warn, f21_acen, f21_g, f21_neg,
                            f21_ton, f21_lit, f21_col, f21_var, st_fill);
            f22_pr <= f_wid(f21_kind, '0', f21_fill, f21_cap, f21_seg, f21_warn, f21_acen, f21_g, f21_neg,
                            f21_ton, f21_lit, f21_col, f21_var, st_fill);
            f22_bk <= f_b(f21_kind /= K_TXT and f21_kind /= K_RDO);
            if f21_fm /= "00" then
                f22_co <= f_cov(f21_sdo, s_aam);
            elsif f21_val = '0' then
                f22_co <= (others => '0');
            elsif f21_sq = '1' then
                if f21_bin = '1' then f22_co <= to_unsigned(8, 4); else f22_co <= (others => '0'); end if;
            else
                f22_co <= f_cov(f21_sdo, s_aam);
            end if;
            if f21_rsq = '1' then
                if f21_iin = '1' then f22_ci <= to_unsigned(8, 4); else f22_ci <= (others => '0'); end if;
            else
                f22_ci <= f_cov(f21_sdi, s_aam);
            end if;
            f22_cm <= f21_cm; f22_g <= f21_g; f22_fm <= f21_fm;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- S23 .. S31: the two colours merged, palette (colour x level) twice, luma blended by coverage,
    -- chroma smoothing, gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        -- frame, widget, panel, background in priority order; scanlines -> palette index
        function f_mg(w : unsigned(5 downto 0); cm : std_logic_vector(10 downto 0); g : std_logic;
                      bg : unsigned(1 downto 0); px : unsigned(3 downto 0)) return unsigned is
            variable v_ci : unsigned(2 downto 0);
            variable v_lv : unsigned(1 downto 0);
        begin
            v_ci := "000"; v_lv := "00";
            if cm(0) = '0' then
                null;
            elsif cm(7) = '1' and g = '1' then
                if cm(8) = '0' then v_ci := "110"; v_lv := "11"; end if;
            elsif cm(3 downto 2) = "01" or cm(3 downto 2) = "10" then
                v_ci := unsigned(cm(6 downto 4)); v_lv := "11";
            elsif w(5) = '1' then
                v_ci := w(4 downto 2); v_lv := w(1 downto 0);
            elsif cm(3 downto 2) = "11" then
                v_ci := "101"; v_lv := "01";
            elsif bg = "01" and cm(9) = '1' then
                v_ci := "101"; v_lv := "10";
            elsif bg = "11" then
                v_ci := "101"; v_lv := "01";
            end if;
            if bg = "10" and cm(10) = '1' and v_lv(1) = '1' then
                v_lv := v_lv - 1;
            end if;
            return px & v_lv & v_ci;
        end function;
        variable v_a, v_b : unsigned(5 downto 0);
        variable v_cv : unsigned(3 downto 0);
        variable v_cmb : std_logic_vector(10 downto 0);
        variable v_s  : unsigned(12 downto 0);
        variable v_g0, v_g1, v_g2 : signed(14 downto 0);
        variable v_y  : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            -- S23: the colour on each side of the nearer edge (near the body's edge: ring over what is
            -- behind; inside it: the inside over the ring) and the coverage; both merged
            v_cmb := f22_cm;
            if f22_fm /= "00" then   -- a frame corner over what is behind it (the fillet: outside the circle)
                v_a := (others => '0'); v_b := (others => '0'); v_cmb(3 downto 2) := "00";
                if f22_fm = "10" then v_cv := to_unsigned(8, 4) - f22_co; else v_cv := f22_co; end if;
            elsif f22_bk = '1' and f22_co /= 8 then
                v_a := f22_pr; v_b := (others => '0'); v_cv := f22_co;
            elsif f22_bk = '1' then
                v_a := f22_pi; v_b := f22_pr; v_cv := f22_ci;
            else
                v_a := f22_pi; v_b := f22_pi; v_cv := to_unsigned(8, 4);
            end if;
            f23_ia <= f_mg(v_a, f22_cm, f22_g, st_bg, s_palx);
            f23_ib <= f_mg(v_b, v_cmb, f22_g, st_bg, s_palx);
            f23_cv <= v_cv;
            -- S24 .. S26: the palette table twice (address, table, into fabric)
            pal_ra <= f23_ia; pal2_ra <= f23_ib; f24_cv <= f23_cv;
            f25_cv <= f24_cv;
            f26_a <= pal_q; f26_b <= pal2_q; f26_cv <= f25_cv;
            -- S27: the luma difference; chroma from the nearer colour
            f27_yd <= signed(resize(unsigned(f26_a(29 downto 20)), 11)) - signed(resize(unsigned(f26_b(29 downto 20)), 11));
            f27_yb <= unsigned(f26_b(29 downto 20));
            if f26_cv(3 downto 2) /= "00" then
                f27_u <= unsigned(f26_a(19 downto 10)); f27_v <= unsigned(f26_a(9 downto 0));
            else
                f27_u <= unsigned(f26_b(19 downto 10)); f27_v <= unsigned(f26_b(9 downto 0));
            end if;
            f27_cv <= f26_cv;
            -- S28: (A - B) x coverage (eighths)
            if f27_cv(3) = '1' then
                f28_yp <= shift_left(resize(f27_yd, 15), 3);
            else
                v_g0 := (others => '0'); v_g1 := (others => '0'); v_g2 := (others => '0');
                if f27_cv(0) = '1' then v_g0 := resize(f27_yd, 15); end if;
                if f27_cv(1) = '1' then v_g1 := shift_left(resize(f27_yd, 15), 1); end if;
                if f27_cv(2) = '1' then v_g2 := shift_left(resize(f27_yd, 15), 2); end if;
                f28_yp <= v_g0 + v_g1 + v_g2;
            end if;
            f28_yb <= f27_yb;
            -- S29: B + that / 8
            v_y := signed(resize(f28_yb, 16)) + resize(shift_right(f28_yp, 3), 16);
            f29_y <= unsigned(v_y(9 downto 0));
            -- S30: [1 2 2 2 1] / 8 on U and V (HD HDMI bars); luma sharp, centred alike
            w_u0 <= f27_u; w_u1 <= w_u0; w_u2 <= w_u1; w_u3 <= w_u2;
            w_v0 <= f27_v; w_v1 <= w_v0; w_v2 <= w_v1; w_v3 <= w_v2;
            v_s := resize(f27_u, 13) + resize(w_u0 & '0', 13) + resize(w_u1 & '0', 13)
                   + resize(w_u2 & '0', 13) + resize(w_u3, 13) + 4;
            f30_u <= v_s(12 downto 3);
            v_s := resize(f27_v, 13) + resize(w_v0 & '0', 13) + resize(w_v1 & '0', 13)
                   + resize(w_v2 & '0', 13) + resize(w_v3, 13) + 4;
            f30_v <= v_s(12 downto 3);
            f30_y <= f29_y;
            -- S31: gate (U and V exchanged for the hardware)
            if s_av(31) = '1' then
                s_out.y <= std_logic_vector(f30_y);
                s_out.u <= std_logic_vector(f30_v);
                s_out.v <= std_logic_vector(f30_u);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(31);
            s_out.field_n <= s_sy(35)(2);
            s_out.vsync_n <= s_sy(35)(1);
            s_out.hsync_n <= s_sy(35)(0);
        end if;
    end process;

    data_out <= s_out;

end architecture helm;
