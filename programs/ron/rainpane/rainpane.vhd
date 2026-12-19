-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Rainpane
-- Author:              czartroniks
--
-- Rain on a window. The scene behind the glass is out of focus, and every
-- drop is a small lens that holds the whole scene upside down.
--
-- Engine:
--   columns  the picture as 8-pixel column means, x camera strength (one
--            serial multiply a column), then a one-pole filter down the
--            screen per column (state in block RAM)
--   store    that state, sampled as 80 x 45 cells (80 x 48 on SD): Y 6 bits,
--            U and V 5 bits, one 16-bit word a cell. The drops look into it
--   behind   the same state with the mist's contrast and lift (a second
--            serial multiply a column), then one-pole filters along the line
--   drops    four lattices of cells (512, 256, 128, 64 pixels of a 1080-line
--            screen, scaled by Size). A hash of the cell gives: a drop or
--            none, one of four radii, its centre; each column of cells slides
--            down at its own speed. ONE engine works the cells out, a size a
--            clock in turn, sixteen pixels ahead of the beam: the cell's row,
--            hash, centre, and from a ROM the drop's half width on this line.
--            Per size it leaves two edges; a pixel is in the drop between
--            them. The biggest size wins
--   surge    (v0.3.0, S9) each drop's centre moves 0 .. 63 of 512 down its
--            cell on a cycle clocked by its column's slide (once or twice a
--            cell; phase from row and column): slower than its column, then
--            a quick catch-up (0.25 .. 2.9 x); half the drops stretch up to
--            1.3 x taller in step with the catch-up's speed (v0.3.1)
--   lens    the winner's offset from its centre x a per-field table (lens
--            strength, radius, 0.62 .. 1 by squared distance), turned round,
--            is where the stored copy is read (half a cell of scatter per
--            pixel). Squared distance and the vertical offset pick the
--            shading from a ROM: dark upper rim, bright lower rim; one
--            highlight
--   focus    Sharp: the camera itself behind the drops, from a delay ring
--            in block RAM that also carries the syncs. A pixel pair shows
--            the soft scene instead when its noise is under a threshold
--            set by Mist and Camera (a frost over the glass)
--   screen   [1 2 1] on Y, U and V, blanked outside a generated avid
--            (parity-locked start)
--
-- Latency: 44 clocks in every mode. processing_delay_clks = 44.
--
-- Register map:
--   registers_in(0)    K1 Size    the drops' size, 0.5 .. 2 x
--   registers_in(1)    K2 Run     how fast the drops slide down
--   registers_in(2)    K3 Lens    whole scene .. a magnified patch of what is behind
--   registers_in(3)    K4 Mist    clear .. milky
--   registers_in(4)    K5 Tint    neutral / cold blue / sodium / green / rose / violet / teal / night
--   registers_in(5)    K6 Camera  camera strength
--   registers_in(6)(0) S7  Drops  Upside down / Upright
--   registers_in(6)(1) S8  Fall   Straight / Slanted
--   registers_in(6)(2) S9  Flow   Steady / Surging (surge and stretch)
--   registers_in(6)(3) S10 Focus  Soft / Sharp (the scene behind the glass)
--   registers_in(6)(4) S11 Source Video / Osc
--   registers_in(7)    P12 Rain   a few big drops .. a crowded pane
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture rainpane of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 44;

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

    -- the pixel noise's step: a 16-bit xorshift (7, 9, 8)
    function f_xs(x : unsigned(15 downto 0)) return unsigned is
        variable v : unsigned(15 downto 0);
    begin
        v := x xor shift_left(x, 7);
        v := v xor shift_right(v, 9);
        v := v xor shift_left(v, 8);
        return v;
    end function;

    ---------------------------------------------------------------------------
    -- Tables (generated by .rainpane_work/gen.py from the model)
    --   C_LIT  a drop's shading, 32 = 1: address = squared distance (5 bits)
    --          & vertical offset / radius (5 bits, signed)
    --   C_HW   a drop's half width on a line, less one (255 = the line misses
    --          it): address = radius index (2 bits) & |offset down| (8 bits)
    --   C_QQA  squared distance along one axis, 8 = one step: address =
    --          radius index & |offset| / 2 (7 bits);  C_QQB the same again
    --          (one read each)
    --   C_CXT  a drop's centre across its cell: radius index (2 bits) & hash
    --          (3 bits);  C_CYT down its cell
    ---------------------------------------------------------------------------
    type t_r8k is array (0 to 1023) of std_logic_vector(7 downto 0);
    type t_r8h is array (0 to 511) of std_logic_vector(7 downto 0);
    constant C_LIT : t_r8k := (
        x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29",
        x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29",
        x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29",
        x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29", x"29",
        x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28",
        x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28",
        x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28",
        x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28",
        x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28",
        x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28",
        x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28",
        x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28", x"28",
        x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27",
        x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27",
        x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27",
        x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27",
        x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27",
        x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27", x"27",
        x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26",
        x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26",
        x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26",
        x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26",
        x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26",
        x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26", x"26",
        x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25",
        x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25",
        x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25",
        x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25",
        x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25",
        x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25", x"25",
        x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24",
        x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24",
        x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24",
        x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24",
        x"23", x"23", x"23", x"23", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24", x"24",
        x"23", x"23", x"23", x"23", x"23", x"23", x"23", x"23", x"23", x"23", x"23", x"23", x"23", x"23", x"23", x"23",
        x"22", x"23", x"23", x"23", x"23", x"23", x"23", x"23", x"23", x"23", x"23", x"23", x"23", x"23", x"23", x"23",
        x"22", x"22", x"22", x"22", x"22", x"22", x"22", x"22", x"22", x"22", x"22", x"22", x"22", x"22", x"22", x"22",
        x"21", x"22", x"22", x"22", x"22", x"22", x"23", x"23", x"23", x"23", x"23", x"23", x"23", x"23", x"23", x"23",
        x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"20", x"21", x"21", x"21", x"21", x"21",
        x"20", x"21", x"21", x"21", x"22", x"22", x"22", x"23", x"23", x"23", x"23", x"23", x"23", x"23", x"23", x"23",
        x"1E", x"1E", x"1E", x"1E", x"1E", x"1E", x"1E", x"1E", x"1E", x"1E", x"1F", x"1F", x"1F", x"20", x"20", x"20",
        x"1F", x"20", x"20", x"21", x"21", x"22", x"22", x"23", x"23", x"23", x"24", x"24", x"24", x"24", x"24", x"24",
        x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1C", x"1D", x"1D", x"1D", x"1E", x"1E", x"1E", x"1F",
        x"1E", x"1F", x"20", x"20", x"21", x"22", x"23", x"23", x"24", x"24", x"25", x"25", x"25", x"25", x"26", x"26",
        x"1A", x"1A", x"1A", x"1A", x"1A", x"1A", x"1A", x"1A", x"1A", x"1B", x"1B", x"1C", x"1C", x"1D", x"1D", x"1E",
        x"1D", x"1E", x"1F", x"20", x"21", x"22", x"23", x"24", x"25", x"25", x"26", x"26", x"27", x"27", x"27", x"28",
        x"18", x"18", x"18", x"18", x"18", x"18", x"18", x"18", x"18", x"19", x"19", x"1A", x"1A", x"1B", x"1C", x"1C",
        x"1C", x"1D", x"1E", x"20", x"21", x"22", x"24", x"25", x"26", x"26", x"27", x"28", x"28", x"29", x"29", x"2A",
        x"16", x"16", x"16", x"16", x"16", x"16", x"16", x"16", x"16", x"17", x"17", x"18", x"19", x"1A", x"1A", x"1B",
        x"1B", x"1C", x"1E", x"1F", x"21", x"22", x"24", x"26", x"27", x"27", x"28", x"29", x"2A", x"2B", x"2B", x"2C",
        x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"14", x"15", x"16", x"16", x"17", x"18", x"19", x"1A",
        x"1A", x"1B", x"1D", x"1F", x"21", x"22", x"24", x"26", x"27", x"28", x"29", x"2A", x"2B", x"2C", x"2D", x"2E",
        x"12", x"12", x"12", x"12", x"12", x"12", x"12", x"12", x"12", x"13", x"14", x"15", x"16", x"17", x"17", x"18",
        x"18", x"1A", x"1C", x"1E", x"20", x"22", x"24", x"26", x"28", x"29", x"2A", x"2B", x"2C", x"2D", x"2E", x"2F",
        x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"10", x"11", x"12", x"13", x"14", x"15", x"16", x"17",
        x"17", x"19", x"1C", x"1E", x"20", x"22", x"24", x"26", x"28", x"29", x"2A", x"2B", x"2C", x"2E", x"2F", x"30",
        x"0E", x"0E", x"0E", x"0E", x"0E", x"0E", x"0E", x"0E", x"0F", x"10", x"11", x"12", x"13", x"14", x"15", x"16",
        x"16", x"18", x"1B", x"1D", x"1F", x"21", x"24", x"26", x"28", x"29", x"2A", x"2B", x"2C", x"2E", x"2F", x"30",
        x"0D", x"0D", x"0D", x"0D", x"0D", x"0D", x"0D", x"0D", x"0D", x"0E", x"0F", x"10", x"11", x"12", x"13", x"15",
        x"15", x"17", x"19", x"1C", x"1E", x"20", x"23", x"25", x"27", x"28", x"29", x"2A", x"2B", x"2D", x"2E", x"2F",
        x"0B", x"0B", x"0B", x"0B", x"0B", x"0B", x"0B", x"0B", x"0C", x"0D", x"0E", x"0F", x"10", x"11", x"12", x"13",
        x"13", x"16", x"18", x"1A", x"1D", x"1F", x"21", x"23", x"25", x"26", x"28", x"29", x"2A", x"2B", x"2C", x"2E",
        x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"0A", x"0B", x"0C", x"0D", x"0E", x"0F", x"11", x"12");
    constant C_HW : t_r8k := (
        x"4F", x"4F", x"4F", x"4F", x"4F", x"4F", x"4F", x"4F", x"4F", x"4F", x"4F", x"4F", x"4F", x"4E", x"4E", x"4E",
        x"4E", x"4E", x"4D", x"4D", x"4D", x"4D", x"4C", x"4C", x"4C", x"4B", x"4B", x"4B", x"4A", x"4A", x"4A", x"49",
        x"49", x"48", x"48", x"47", x"47", x"46", x"46", x"45", x"45", x"44", x"44", x"43", x"42", x"42", x"41", x"40",
        x"3F", x"3F", x"3E", x"3D", x"3C", x"3B", x"3B", x"3A", x"39", x"38", x"37", x"36", x"34", x"33", x"32", x"31",
        x"2F", x"2E", x"2D", x"2B", x"2A", x"28", x"26", x"24", x"22", x"20", x"1E", x"1B", x"18", x"15", x"11", x"0C",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"67", x"67", x"67", x"67", x"67", x"67", x"67", x"67", x"67", x"67", x"67", x"67", x"67", x"67", x"67", x"66",
        x"66", x"66", x"66", x"66", x"66", x"65", x"65", x"65", x"65", x"64", x"64", x"64", x"64", x"63", x"63", x"63",
        x"62", x"62", x"62", x"61", x"61", x"61", x"60", x"60", x"5F", x"5F", x"5F", x"5E", x"5E", x"5D", x"5D", x"5C",
        x"5C", x"5B", x"5B", x"5A", x"5A", x"59", x"58", x"58", x"57", x"56", x"56", x"55", x"54", x"54", x"53", x"52",
        x"51", x"51", x"50", x"4F", x"4E", x"4D", x"4C", x"4B", x"4B", x"4A", x"49", x"48", x"46", x"45", x"44", x"43",
        x"42", x"41", x"3F", x"3E", x"3D", x"3B", x"3A", x"38", x"37", x"35", x"34", x"32", x"30", x"2E", x"2C", x"2A",
        x"27", x"25", x"22", x"1F", x"1C", x"18", x"14", x"0E", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F",
        x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7E", x"7D", x"7D", x"7D", x"7D", x"7D", x"7C", x"7C", x"7C", x"7C",
        x"7B", x"7B", x"7B", x"7B", x"7A", x"7A", x"7A", x"79", x"79", x"79", x"78", x"78", x"78", x"77", x"77", x"77",
        x"76", x"76", x"75", x"75", x"74", x"74", x"74", x"73", x"73", x"72", x"72", x"71", x"71", x"70", x"6F", x"6F",
        x"6E", x"6E", x"6D", x"6D", x"6C", x"6B", x"6B", x"6A", x"69", x"69", x"68", x"67", x"66", x"66", x"65", x"64",
        x"63", x"63", x"62", x"61", x"60", x"5F", x"5E", x"5D", x"5C", x"5B", x"5B", x"5A", x"58", x"57", x"56", x"55",
        x"54", x"53", x"52", x"51", x"4F", x"4E", x"4D", x"4B", x"4A", x"49", x"47", x"46", x"44", x"43", x"41", x"3F",
        x"3D", x"3C", x"3A", x"38", x"36", x"33", x"31", x"2F", x"2C", x"29", x"26", x"23", x"1F", x"1B", x"16", x"0F",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"9F", x"9F", x"9F", x"9F", x"9F", x"9F", x"9F", x"9F", x"9F", x"9F", x"9F", x"9F", x"9F", x"9F", x"9F", x"9F",
        x"9F", x"9F", x"9E", x"9E", x"9E", x"9E", x"9E", x"9E", x"9E", x"9E", x"9D", x"9D", x"9D", x"9D", x"9D", x"9C",
        x"9C", x"9C", x"9C", x"9C", x"9B", x"9B", x"9B", x"9B", x"9A", x"9A", x"9A", x"9A", x"99", x"99", x"99", x"98",
        x"98", x"98", x"97", x"97", x"97", x"96", x"96", x"96", x"95", x"95", x"95", x"94", x"94", x"93", x"93", x"93",
        x"92", x"92", x"91", x"91", x"90", x"90", x"8F", x"8F", x"8E", x"8E", x"8D", x"8D", x"8C", x"8C", x"8B", x"8B",
        x"8A", x"89", x"89", x"88", x"88", x"87", x"86", x"86", x"85", x"84", x"84", x"83", x"82", x"82", x"81", x"80",
        x"7F", x"7F", x"7E", x"7D", x"7C", x"7C", x"7B", x"7A", x"79", x"78", x"77", x"76", x"76", x"75", x"74", x"73",
        x"72", x"71", x"70", x"6F", x"6E", x"6D", x"6C", x"6A", x"69", x"68", x"67", x"66", x"65", x"63", x"62", x"61",
        x"5F", x"5E", x"5D", x"5B", x"5A", x"58", x"57", x"55", x"54", x"52", x"50", x"4F", x"4D", x"4B", x"49", x"47",
        x"45", x"43", x"41", x"3F", x"3C", x"3A", x"37", x"34", x"31", x"2E", x"2B", x"27", x"23", x"1E", x"19", x"11",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF");
    constant C_QQA : t_r8h := (
        x"00", x"00", x"01", x"01", x"03", x"04", x"06", x"09", x"0B", x"0E", x"11", x"15", x"19", x"1D", x"21", x"26",
        x"2B", x"31", x"36", x"3C", x"43", x"4A", x"51", x"58", x"60", x"68", x"70", x"79", x"82", x"8B", x"94", x"9E",
        x"A9", x"B3", x"BE", x"C9", x"D5", x"E1", x"ED", x"F9", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"00", x"00", x"00", x"01", x"01", x"02", x"03", x"05", x"06", x"08", x"0A", x"0C", x"0E", x"11", x"13", x"16",
        x"19", x"1C", x"20", x"23", x"27", x"2B", x"2F", x"33", x"38", x"3C", x"41", x"46", x"4C", x"51", x"57", x"5D",
        x"63", x"69", x"6F", x"76", x"7C", x"83", x"8A", x"92", x"99", x"A1", x"A9", x"B1", x"B9", x"C2", x"CA", x"D3",
        x"DC", x"E5", x"EF", x"F8", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"00", x"00", x"00", x"00", x"01", x"01", x"02", x"03", x"04", x"05", x"06", x"08", x"09", x"0B", x"0D", x"0F",
        x"11", x"13", x"15", x"17", x"1A", x"1C", x"1F", x"22", x"25", x"28", x"2B", x"2F", x"32", x"36", x"3A", x"3E",
        x"42", x"46", x"4A", x"4E", x"53", x"57", x"5C", x"61", x"66", x"6B", x"70", x"76", x"7B", x"81", x"87", x"8D",
        x"93", x"99", x"9F", x"A5", x"AC", x"B2", x"B9", x"C0", x"C7", x"CE", x"D5", x"DD", x"E4", x"EC", x"F4", x"FC",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"00", x"00", x"00", x"00", x"00", x"01", x"01", x"02", x"02", x"03", x"04", x"05", x"06", x"07", x"08", x"09",
        x"0A", x"0B", x"0D", x"0E", x"10", x"12", x"13", x"15", x"17", x"19", x"1B", x"1D", x"1F", x"21", x"24", x"26",
        x"29", x"2B", x"2E", x"31", x"34", x"36", x"39", x"3C", x"40", x"43", x"46", x"49", x"4D", x"50", x"54", x"58",
        x"5B", x"5F", x"63", x"67", x"6B", x"6F", x"74", x"78", x"7C", x"81", x"85", x"8A", x"8E", x"93", x"98", x"9D",
        x"A2", x"A7", x"AC", x"B1", x"B7", x"BC", x"C2", x"C7", x"CD", x"D3", x"D8", x"DE", x"E4", x"EA", x"F0", x"F6",
        x"FD", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF");
    constant C_QQB : t_r8h := (
        x"00", x"00", x"01", x"01", x"03", x"04", x"06", x"09", x"0B", x"0E", x"11", x"15", x"19", x"1D", x"21", x"26",
        x"2B", x"31", x"36", x"3C", x"43", x"4A", x"51", x"58", x"60", x"68", x"70", x"79", x"82", x"8B", x"94", x"9E",
        x"A9", x"B3", x"BE", x"C9", x"D5", x"E1", x"ED", x"F9", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"00", x"00", x"00", x"01", x"01", x"02", x"03", x"05", x"06", x"08", x"0A", x"0C", x"0E", x"11", x"13", x"16",
        x"19", x"1C", x"20", x"23", x"27", x"2B", x"2F", x"33", x"38", x"3C", x"41", x"46", x"4C", x"51", x"57", x"5D",
        x"63", x"69", x"6F", x"76", x"7C", x"83", x"8A", x"92", x"99", x"A1", x"A9", x"B1", x"B9", x"C2", x"CA", x"D3",
        x"DC", x"E5", x"EF", x"F8", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"00", x"00", x"00", x"00", x"01", x"01", x"02", x"03", x"04", x"05", x"06", x"08", x"09", x"0B", x"0D", x"0F",
        x"11", x"13", x"15", x"17", x"1A", x"1C", x"1F", x"22", x"25", x"28", x"2B", x"2F", x"32", x"36", x"3A", x"3E",
        x"42", x"46", x"4A", x"4E", x"53", x"57", x"5C", x"61", x"66", x"6B", x"70", x"76", x"7B", x"81", x"87", x"8D",
        x"93", x"99", x"9F", x"A5", x"AC", x"B2", x"B9", x"C0", x"C7", x"CE", x"D5", x"DD", x"E4", x"EC", x"F4", x"FC",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"00", x"00", x"00", x"00", x"00", x"01", x"01", x"02", x"02", x"03", x"04", x"05", x"06", x"07", x"08", x"09",
        x"0A", x"0B", x"0D", x"0E", x"10", x"12", x"13", x"15", x"17", x"19", x"1B", x"1D", x"1F", x"21", x"24", x"26",
        x"29", x"2B", x"2E", x"31", x"34", x"36", x"39", x"3C", x"40", x"43", x"46", x"49", x"4D", x"50", x"54", x"58",
        x"5B", x"5F", x"63", x"67", x"6B", x"6F", x"74", x"78", x"7C", x"81", x"85", x"8A", x"8E", x"93", x"98", x"9D",
        x"A2", x"A7", x"AC", x"B1", x"B7", x"BC", x"C2", x"C7", x"CD", x"D3", x"D8", x"DE", x"E4", x"EA", x"F0", x"F6",
        x"FD", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF");
    type t_ct is array (0 to 31) of natural range 0 to 511;
    constant C_CXT : t_ct := (80, 124, 168, 212, 256, 300, 344, 388, 104, 142, 180, 218, 256, 294, 332, 370, 128, 160, 192, 224, 256, 288, 320, 352, 160, 184, 208, 232, 256, 280, 304, 328);
    constant C_CYT : t_ct := (85, 124, 163, 202, 241, 280, 319, 358, 113, 144, 175, 206, 237, 268, 299, 330, 142, 165, 188, 211, 234, 257, 280, 303, 181, 193, 205, 217, 229, 241, 253, 265);
    type t_n4 is array (0 to 3) of natural range 0 to 255;
    constant C_R0  : t_n4 := (80, 104, 128, 160);
    -- the surge: by row & 15 and by column & 15, a phase offset (low 4 bits, added), "twice as often"
    -- (bit 4, xor) and "this drop stretches" (bit 5, xor);  C_SQS: 31.5 (q / 47)^2, rounded (q = 0 .. 47 used)
    type t_n16 is array (0 to 15) of natural range 0 to 63;
    constant C_SP  : t_n16 := (51, 30, 18, 39, 31, 38, 44, 9, 53, 26, 13, 1, 59, 8, 52, 32);
    constant C_SG  : t_n16 := (46, 23, 50, 40, 5, 45, 6, 59, 16, 12, 52, 58, 17, 41, 15, 19);
    type t_n64 is array (0 to 63) of natural range 0 to 63;
    constant C_SQS : t_n64 := (0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 2, 2, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 8, 8, 9, 10, 10, 11, 12, 13, 14, 15, 16, 16, 17, 18, 20, 21, 22, 23, 24, 25, 26, 28, 29, 30, 32, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    constant C_SPX : t_n4 := (32, 42, 51, 64);
    constant C_SPY : t_n4 := (35, 46, 56, 70);
    constant C_SPC : t_n4 := (7, 9, 11, 14);
    constant C_SPH : t_n4 := (10, 14, 17, 21);
    constant C_CK  : t_n4 := (26, 20, 16, 13);

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_st  is array (0 to 4095) of std_logic_vector(15 downto 0);
    type t_s16 is array (0 to 255) of std_logic_vector(15 downto 0);
    type t_s48 is array (0 to 255) of std_logic_vector(47 downto 0);
    type t_s32 is array (0 to 255) of std_logic_vector(31 downto 0);

    signal r_st  : t_st  := (others => (others => '0'));   -- the stored copy: Y (6) & U (5) & V (5)
    signal r_bg  : t_s48 := (others => (others => '0'));   -- column state: Y, U, V, 8.6 in 16 bits each
    signal r_lm  : t_s16 := (others => (others => '0'));   -- the lens table: across (8) & down (8)
    signal r_dl  : t_s32 := (others => (others => '0'));   -- the syncs (3) and the camera (Y 9, U 8, V 8) on their way round

    signal s_sq   : std_logic_vector(15 downto 0) := (others => '0');
    signal s_bq   : std_logic_vector(47 downto 0) := (others => '0');
    signal s_lmq, s_lmr : std_logic_vector(15 downto 0) := (others => '0');
    signal s_dq  : std_logic_vector(31 downto 0) := (others => '0');
    type t_sy4 is array (0 to 3) of std_logic_vector(2 downto 0);
    signal s_syc : t_sy4 := (others => (others => '0'));
    signal s_litq : std_logic_vector(7 downto 0) := (others => '0');
    signal s_hwq  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_qxq, s_qyq : std_logic_vector(7 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_bg : signal is true;
    attribute no_rw_check of r_lm : signal is true;
    attribute no_rw_check of r_dl : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vstep_x : unsigned(2 downto 0) := "010";
    signal s_vstep_y : unsigned(11 downto 0) := (others => '0');
    signal s_wm1     : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_fstep   : unsigned(3 downto 0) := (others => '0');
    signal s_chm1    : unsigned(4 downto 0) := to_unsigned(23, 5);     -- store cell: lines - 1
    signal s_sd      : std_logic := '0';                               -- SD: 48 rows, 4:3
    signal s_hd7     : std_logic := '0';                               -- 720p
    signal s_pair    : std_logic := '1';                               -- 1080p: two lines share the noise
    signal s_kv      : unsigned(2 downto 0) := "100";
    signal s_kh4     : std_logic := '1';
    signal s_vsy     : unsigned(10 downto 0) := to_unsigned(256, 11);
    signal s_cui     : unsigned(16 downto 0) := to_unsigned(21845, 17);
    signal s_cvi     : unsigned(16 downto 0) := to_unsigned(21845, 17);

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start, fixed-width end): aurora / cubist
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Input side ("tN" = N clocks after data_in; g_avid is t4 = stage 0, s_av(i) is stage i)
    ---------------------------------------------------------------------------
    signal s1_y, s1_u, s1_v : unsigned(9 downto 0) := (others => '0');
    signal s2_y, s3_e : unsigned(9 downto 0) := (others => '0');
    signal s2_u, s2_v, s3_u, s3_v, s4_u, s4_v : unsigned(7 downto 0) := (others => '0');
    signal s4_l   : unsigned(8 downto 0) := (others => '0');
    signal s5_y, s5_u, s5_v : unsigned(7 downto 0) := (others => '0');
    signal s_sy1  : std_logic_vector(2 downto 0) := (others => '0');
    signal s_wp, s_rp : unsigned(7 downto 0) := (others => '0');
    signal s_av   : std_logic_vector(39 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Columns, store, behind the glass
    ---------------------------------------------------------------------------
    signal b_ph   : unsigned(2 downto 0) := (others => '0');
    signal b_c    : unsigned(7 downto 0) := (others => '0');
    signal b_sm   : unsigned(3 downto 0) := (others => '0');
    signal b_cell : unsigned(6 downto 0) := (others => '0');
    signal b_ya, b_ua, b_va : unsigned(10 downto 0) := (others => '0');
    signal p1_v, p1_smp, p1_j0, p3_v, p3_j0 : std_logic := '0';
    signal p1_j   : unsigned(7 downto 0) := (others => '0');
    signal p1_cell : unsigned(6 downto 0) := (others => '0');
    signal b_ay, b_au, b_av : signed(7 downto 0) := (others => '0');
    signal b_ky, b_ku, b_kv : signed(8 downto 0) := (others => '0');
    signal b_soy, b_sou, b_sov : unsigned(13 downto 0) := (others => '0');
    signal b_sny, b_snu, b_snv : unsigned(13 downto 0) := (others => '0');
    signal b_my, b_mu, b_mv : signed(10 downto 0) := (others => '0');
    signal b_cry, b_cru, b_crv : unsigned(9 downto 0) := (others => '0');
    signal b_c0y, b_c0u, b_c0v : unsigned(9 downto 0) := (others => '0');
    signal b_h1y, b_h2y, b_hu, b_hv : unsigned(13 downto 0) := (others => '0');
    signal b_l1   : std_logic := '0';
    signal s_ln   : unsigned(4 downto 0) := (others => '0');
    signal s_row  : unsigned(5 downto 0) := (others => '0');
    signal s_rbg  : unsigned(11 downto 0) := (others => '0');
    signal s_lastl, s_rok : std_logic := '0';
    signal s_bwe, s_swe : std_logic := '0';
    signal s_bwa  : unsigned(7 downto 0) := (others => '0');
    signal s_bwd  : std_logic_vector(47 downto 0) := (others => '0');
    signal s_swa  : unsigned(11 downto 0) := (others => '0');
    signal s_swd  : std_logic_vector(15 downto 0) := (others => '0');
    signal b_y1, b_u1, b_v1, b_y2, b_u2, b_v2 : unsigned(9 downto 0) := (others => '0');
    signal b_g    : signed(5 downto 0) := (others => '0');             -- the mist's grain, already x Mist
    signal b_tg   : std_logic := '0';
    signal b_soft : std_logic := '1';                                   -- stage 35: this pixel shows the soft scene

    ---------------------------------------------------------------------------
    -- Lattice coordinates, the lens centre, the per-pixel noise
    ---------------------------------------------------------------------------
    signal s_dsx  : unsigned(18 downto 0) := (others => '0');             -- 13.6, stage 0
    signal s_xst  : unsigned(18 downto 0) := (others => '0');
    signal s_xl   : unsigned(18 downto 0) := (others => '0');             -- the same, stage 16
    signal s_xl1  : unsigned(10 downto 0) := (others => '0');             -- its whole part, stage 17
    signal s_dsy, s_dyn : unsigned(20 downto 0) := (others => '0');       -- 13.8: this line, the next
    signal s_lcv, s_lcvn : unsigned(24 downto 0) := (others => '0');      -- the lens centre down the screen, 9.16
    signal s_cua  : unsigned(25 downto 0) := (others => '0');             -- and along the line, 10.16
    signal s_sd16, s_sdn : unsigned(15 downto 0) := (others => '0');
    signal s_sdt, s_adv : std_logic := '0';
    signal s_ph4  : unsigned(1 downto 0) := (others => '0');
    signal n_x, n_w, s_nz : unsigned(15 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- The drop engine (stage in the name), what it leaves per size, the size's entry in use
    ---------------------------------------------------------------------------
    signal e1_gx, e2_gx, e3_gx, e4_gx, e4_gy : unsigned(6 downto 0) := (others => '0');
    signal e1_hs  : unsigned(1 downto 0) := (others => '0');
    signal e2_o1, e2_o2 : unsigned(17 downto 0) := (others => '0');
    signal e3_off : unsigned(12 downto 0) := (others => '0');
    signal e4_fy, e5_fy, e6_fy : unsigned(8 downto 0) := (others => '0');
    signal e4_sf, e5_sfl : unsigned(8 downto 0) := (others => '0');
    signal e5_q   : unsigned(3 downto 0) := (others => '0');
    signal e6_q6  : unsigned(5 downto 0) := (others => '0');
    signal e6_sel, e5_st, e6_stf : std_logic := '0';
    signal e7_rs  : unsigned(5 downto 0) := (others => '0');
    signal e8_d, e9_d : unsigned(5 downto 0) := (others => '0');
    signal e9_m9, e10_mp : unsigned(8 downto 0) := (others => '0');
    signal e7_fys : signed(9 downto 0) := (others => '0');
    signal e5_h, e6_h : unsigned(15 downto 0) := (others => '0');
    signal e5_g, e6_g, e7_g, e8_g, e9_g, e10_g, e11_g, e12_g : unsigned(1 downto 0) := (others => '0');
    signal e7_on, e8_on, e9_onok, e10_onok, e11_onok, e9_neg, e10_neg, e12_c : std_logic := '0';
    signal e7_k, e8_k, e9_k, e10_k, e11_k, e12_k : unsigned(1 downto 0) := (others => '0');
    signal e7_hx, e7_hy : unsigned(2 downto 0) := (others => '0');
    signal e8_ey  : signed(9 downto 0) := (others => '0');
    signal e8_cx  : unsigned(8 downto 0) := (others => '0');
    signal e12_hw : unsigned(7 downto 0) := (others => '0');
    signal e9_cxs, e10_cxs, e11_cxs, e12_cxs : signed(9 downto 0) := (others => '0');
    signal e11_ey, e12_ey : signed(8 downto 0) := (others => '0');

    type t_u2a  is array (0 to 3) of unsigned(1 downto 0);
    type t_s10a is array (0 to 3) of signed(9 downto 0);
    type t_s9a  is array (0 to 3) of signed(8 downto 0);
    type t_u8a  is array (0 to 3) of unsigned(7 downto 0);
    signal nx_c, cu_v : std_logic_vector(0 to 3) := (others => '0');
    signal nx_g, cu_g, nx_k, cu_k : t_u2a := (others => (others => '0'));
    signal nx_xl, nx_xr, cu_xl, cu_xr : t_s10a := (others => (others => '0'));
    signal nx_ey, cu_ey : t_s9a := (others => (others => '0'));
    signal s_thr  : t_u8a := (others => (others => '0'));

    ---------------------------------------------------------------------------
    -- The winner, its lens and its colour
    ---------------------------------------------------------------------------
    signal w_ins  : std_logic := '0';
    signal w_dl, w_dr : unsigned(8 downto 0) := (others => '0');
    signal w_k, x_k, y_k, z_k, q_k : unsigned(1 downto 0) := (others => '0');
    signal w_ey, x_ex, x_ey : signed(8 downto 0) := (others => '0');
    signal y_mx, y_may : unsigned(7 downto 0) := (others => '0');
    signal y_a, y_b : signed(9 downto 0) := (others => '0');
    signal z_ma, z_mb : unsigned(9 downto 0) := (others => '0');
    signal z_dm   : unsigned(4 downto 0) := (others => '0');
    signal q_q5   : unsigned(4 downto 0) := (others => '0');
    signal q_dq   : signed(4 downto 0) := (others => '0');
    signal q_core, q_halo : std_logic := '0';
    type t_u8d is array (natural range <>) of unsigned(7 downto 0);
    signal s_mxd, s_myd : t_u8d(21 to 24) := (others => (others => '0'));
    signal s_sxd, s_syd : std_logic_vector(20 to 26) := (others => '0');
    signal s_insd : std_logic_vector(19 to 35) := (others => '0');
    signal s_cored, s_halod : std_logic_vector(23 to 34) := (others => '0');
    signal s_litr : unsigned(5 downto 0) := (others => '0');
    type t_litd is array (25 to 31) of unsigned(5 downto 0);
    signal s_litd : t_litd := (others => (others => '0'));
    signal p_ul, p_uh, p_vl, p_vh : signed(12 downto 0) := (others => '0');
    signal j_tuo, j_tvo : unsigned(9 downto 0) := (others => '0');
    signal k_tu8, k_tv8 : signed(11 downto 0) := (others => '0');
    signal l_tu   : unsigned(6 downto 0) := (others => '0');
    signal l_tv80 : unsigned(11 downto 0) := (others => '0');
    signal s_sra  : unsigned(11 downto 0) := (others => '0');
    signal s_tex  : std_logic_vector(15 downto 0) := (others => '0');
    signal m_yl, m_yh : signed(9 downto 0) := (others => '0');
    signal m_ul, m_uh, m_vl, m_vh : signed(7 downto 0) := (others => '0');
    signal n_py   : unsigned(11 downto 0) := (others => '0');
    signal n_pu, n_pv : signed(10 downto 0) := (others => '0');
    signal o_yv   : unsigned(10 downto 0) := (others => '0');
    signal o_uv, o_vv : unsigned(11 downto 0) := (others => '0');
    signal d_y    : unsigned(9 downto 0) := (others => '0');
    signal d_u, d_v : signed(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Screen
    ---------------------------------------------------------------------------
    signal c_y    : unsigned(9 downto 0) := (others => '0');
    signal c_u, c_v : unsigned(9 downto 0) := (others => '0');
    signal s9_y, s9_u, s9_v : unsigned(9 downto 0) := (others => '0');
    signal s10_y, s10_u, s10_v : unsigned(9 downto 0) := (others => '0');
    signal s11_y, s11_u, s11_v : unsigned(9 downto 0) := (others => '0');
    signal s11_py, s11_pu, s11_pv : unsigned(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Controls and the field sequencer
    ---------------------------------------------------------------------------
    signal s_cvf  : std_logic := '0';
    signal s_nf   : unsigned(3 downto 0) := (others => '0');
    signal s_h1, s_h3, s_h5 : unsigned(9 downto 0) := (others => '0');
    signal s_g12  : unsigned(12 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_st   : unsigned(4 downto 0) := (others => '0');
    signal s_sp   : unsigned(1 downto 0) := (others => '0');
    signal s_fset, s_ready : std_logic := '0';
    signal s_fcq  : unsigned(11 downto 0) := (others => '0');
    signal m_a    : unsigned(24 downto 0) := (others => '0');
    signal m_b    : unsigned(7 downto 0) := (others => '0');
    signal m_p    : unsigned(24 downto 0) := (others => '0');
    signal m_n    : unsigned(2 downto 0) := (others => '0');
    signal s_zs   : unsigned(7 downto 0) := to_unsigned(64, 8);
    signal s_m    : unsigned(6 downto 0) := to_unsigned(64, 7);
    signal s_m1   : unsigned(6 downto 0) := (others => '0');
    signal s_stepx : unsigned(8 downto 0) := to_unsigned(64, 9);
    signal s_k15  : unsigned(12 downto 0) := to_unsigned(960, 13);
    signal s_stepy : unsigned(12 downto 0) := to_unsigned(256, 13);
    signal s_x0   : unsigned(18 downto 0) := (others => '0');
    signal s_y0   : unsigned(20 downto 0) := (others => '0');
    signal s_cu0  : unsigned(8 downto 0) := (others => '0');
    signal s_cv0  : unsigned(7 downto 0) := (others => '0');
    signal s_cuinc, s_cvinc : unsigned(16 downto 0) := (others => '0');
    signal s_gain : unsigned(5 downto 0) := to_unsigned(32, 6);
    signal s_f6   : unsigned(5 downto 0) := (others => '0');
    signal s_cf   : unsigned(6 downto 0) := to_unsigned(64, 7);
    signal s_gyq  : unsigned(6 downto 0) := to_unsigned(55, 7);
    signal s_gcc  : unsigned(6 downto 0) := to_unsigned(64, 7);
    signal s_liftq : unsigned(8 downto 0) := (others => '0');
    signal s_f3   : unsigned(2 downto 0) := (others => '0');
    signal s_dth  : unsigned(6 downto 0) := to_unsigned(64, 7);         -- of 64 pixel pairs, how many are soft
    signal s_tu, s_tv : signed(7 downto 0) := (others => '0');
    signal s_dark : std_logic := '0';
    signal s_tt   : unsigned(23 downto 0) := (others => '0');
    signal s_lk   : unsigned(1 downto 0) := (others => '0');
    signal s_lq   : unsigned(4 downto 0) := (others => '0');
    signal s_mk   : unsigned(9 downto 0) := (others => '0');
    signal s_mlk  : unsigned(16 downto 0) := (others => '0');
    signal s_lmu  : unsigned(7 downto 0) := (others => '0');
    signal s_lwe  : std_logic := '0';
    signal s_lwa  : unsigned(6 downto 0) := (others => '0');
    signal s_lwd  : std_logic_vector(15 downto 0) := (others => '0');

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
            s_sd <= '0'; s_hd7 <= '0'; s_pair <= '0';
            case to_integer(unsigned(s_tid)) is
                when 0 | 4 | 8 | 12 =>
                    s_vstep_x <= "100"; s_wm1 <= to_unsigned(719, 11);
                    s_sd <= '1'; s_kh4 <= '0'; s_cui <= to_unsigned(58254, 17);
                when 5 | 6 | 14 =>
                    s_vstep_x <= "011"; s_wm1 <= to_unsigned(1279, 11);
                    s_hd7 <= '1'; s_kh4 <= '0'; s_cui <= to_unsigned(32768, 17);
                when others =>
                    s_vstep_x <= "010"; s_wm1 <= to_unsigned(1919, 11);
                    s_kh4 <= '1'; s_cui <= to_unsigned(21845, 17);
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 =>                                           -- 480i
                    s_chm1 <= to_unsigned(4, 5);
                    s_kv <= "010"; s_vsy <= to_unsigned(1138, 11); s_cvi <= to_unsigned(104858, 17);
                when 4 =>                                           -- 480p
                    s_chm1 <= to_unsigned(9, 5);
                    s_kv <= "011"; s_vsy <= to_unsigned(576, 11); s_cvi <= to_unsigned(52429, 17);
                when 8 =>                                           -- 576i
                    s_chm1 <= to_unsigned(5, 5);
                    s_kv <= "010"; s_vsy <= to_unsigned(960, 11); s_cvi <= to_unsigned(87381, 17);
                when 12 =>                                          -- 576p
                    s_chm1 <= to_unsigned(11, 5);
                    s_kv <= "011"; s_vsy <= to_unsigned(480, 11); s_cvi <= to_unsigned(43691, 17);
                when 5 | 6 | 14 =>                                  -- 720p
                    s_chm1 <= to_unsigned(15, 5);
                    s_kv <= "011"; s_vsy <= to_unsigned(384, 11); s_cvi <= to_unsigned(32768, 17);
                when 1 | 2 | 10 =>                                  -- 1080i
                    s_chm1 <= to_unsigned(11, 5);
                    s_kv <= "011"; s_vsy <= to_unsigned(512, 11); s_cvi <= to_unsigned(43691, 17);
                when others =>                                      -- 1080p
                    s_chm1 <= to_unsigned(23, 5);
                    s_kv <= "100"; s_vsy <= to_unsigned(256, 11); s_cvi <= to_unsigned(21845, 17);
                    s_pair <= '1';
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
            s_sy1 <= data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            s_av  <= s_av(38 downto 1) & g_avid;

            -- the syncs and the camera go round a ring in block RAM. It gives the camera back at stage 35
            -- (39 clocks after data_in); the syncs wait four more registers: 44 clocks from data_in to data_out
            s_wp  <= s_wp + 1;
            s_rp  <= s_wp - 36;
            s_syc(0) <= s_dq(27 downto 25);
            for i in 1 to 3 loop
                s_syc(i) <= s_syc(i - 1);
            end loop;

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

            -- virtual coordinates (1080-line units) for the Osc source, one clock ahead of g_avid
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
            s_o1 <= v_yi + resize(s_fcq(11 downto 2), 12);
            s_o2 <= v_yi - resize(s_fcq(11 downto 1), 12);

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
            if s_swe = '1' then
                r_st(to_integer(s_swa)) <= s_swd;
            end if;
            s_sq <= r_st(to_integer(s_sra));
        end if;
    end process;

    p_rbg : process(clk)
    begin
        if rising_edge(clk) then
            if s_bwe = '1' then
                r_bg(to_integer(s_bwa)) <= s_bwd;
            end if;
            s_bq <= r_bg(to_integer(b_c));
        end if;
    end process;

    p_rlm : process(clk)
        variable v_ra : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            if s_lwe = '1' then
                r_lm(to_integer(resize(s_lwa, 8))) <= s_lwd;
            end if;
            v_ra  := q_k & q_q5;
            s_lmq <= r_lm(to_integer(resize(v_ra, 8)));
            s_lmr <= s_lmq;
        end if;
    end process;

    p_rdl : process(clk)
    begin
        if rising_edge(clk) then
            r_dl(to_integer(s_wp)) <= "0000" & s_sy1 & std_logic_vector(s1_y(9 downto 1))
                                      & std_logic_vector(s1_u(9 downto 2)) & std_logic_vector(s1_v(9 downto 2));
            s_dq <= r_dl(to_integer(s_rp));
        end if;
    end process;

    p_rom : process(clk)
        variable v_a10 : unsigned(9 downto 0);
        variable v_a9  : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            v_a10  := q_q5 & unsigned(q_dq);
            s_litq <= C_LIT(to_integer(v_a10));
            s_litr <= unsigned(s_litq(5 downto 0));
            v_a10  := e10_k & e10_mp(7 downto 0);
            s_hwq  <= C_HW(to_integer(v_a10));
            v_a9   := y_k & y_mx(7 downto 1);
            s_qxq  <= C_QQA(to_integer(v_a9));
            v_a9   := y_k & y_may(7 downto 1);
            s_qyq  <= C_QQB(to_integer(v_a9));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Columns: 8-pixel means -> camera strength -> one pole down the screen
    -- (-> the stored copy) -> the mist -> one-pole filters along the line.
    -- b_ph counts the pixel within its column and runs on through blanking;
    -- every step of a column's work sits at a fixed b_ph.
    ---------------------------------------------------------------------------
    p_bg : process(clk)
        variable v_ls  : std_logic;
        variable v_ya, v_ua, v_va : unsigned(10 downto 0);
        variable v_a   : signed(7 downto 0);
        variable v_g8, v_y8, v_c8 : unsigned(7 downto 0);
        variable v_gb, v_yb, v_cb : std_logic;
        variable v_v8  : unsigned(7 downto 0);
        variable v_d, v_n : signed(14 downto 0);
        variable v_dy, v_du, v_dv : signed(9 downto 0);
        variable v_r   : signed(11 downto 0);
        variable v_cy, v_cu, v_cv : unsigned(9 downto 0);
        variable v_smp : std_logic;
        variable v_9   : unsigned(8 downto 0);
        variable v_c   : signed(9 downto 0);
        variable v_y6  : unsigned(5 downto 0);
        variable v_u5, v_v5 : signed(4 downto 0);
        variable v_g4  : signed(3 downto 0);
        variable v_g7  : signed(6 downto 0);
        variable v_ys  : signed(11 downto 0);
        variable v_i   : natural range 0 to 7;
    begin
        if rising_edge(clk) then
            v_ls := g_avid and not s_av(1);
            v_i  := to_integer(b_ph);

            -- lines and rows of the stored copy
            if s_ln = s_chm1 then s_lastl <= '1'; else s_lastl <= '0'; end if;
            if s_row <= 47 then s_rok <= '1'; else s_rok <= '0'; end if;
            if v_ls = '1' then
                b_l1 <= s_nav(10);
                if s_nav(10) = '1' then
                    s_ln  <= (others => '0');
                    s_row <= (others => '0');
                    s_rbg <= (others => '0');
                elsif s_ln = s_chm1 then
                    s_ln  <= (others => '0');
                    if s_row /= 63 then
                        s_row <= s_row + 1;
                    end if;
                    s_rbg <= s_rbg + 80;
                else
                    s_ln <= s_ln + 1;
                end if;
            end if;

            -- the column's sums; at its last pixel: which column, and is it one the stored copy takes
            -- (1080 lines: one in three; 720p: one in two; SD: all but one in nine)
            if v_ls = '1' then
                b_ph <= (others => '0');
            else
                b_ph <= b_ph + 1;
            end if;
            if s_av(1) = '1' then
                if b_ph = 0 then
                    v_ya := resize(s5_y, 11); v_ua := resize(s5_u, 11); v_va := resize(s5_v, 11);
                else
                    v_ya := b_ya + resize(s5_y, 11); v_ua := b_ua + resize(s5_u, 11); v_va := b_va + resize(s5_v, 11);
                end if;
                b_ya <= v_ya; b_ua <= v_ua; b_va <= v_va;
            end if;
            if b_ph = 7 then
                p1_v <= s_av(1);
                if s_av(1) = '1' then
                    p1_j <= b_c;
                    if b_c = 0 then p1_j0 <= '1'; else p1_j0 <= '0'; end if;
                    p1_cell <= b_cell;
                    v_smp := '0';
                    if s_sd = '1' then
                        if b_sm /= 4 then v_smp := '1'; end if;
                        if b_sm = 8 then b_sm <= (others => '0'); else b_sm <= b_sm + 1; end if;
                    elsif s_hd7 = '1' then
                        v_smp := b_sm(0);
                        b_sm  <= "000" & (not b_sm(0));
                    else
                        if b_sm = 1 then v_smp := '1'; end if;
                        if b_sm = 2 then b_sm <= (others => '0'); else b_sm <= b_sm + 1; end if;
                    end if;
                    p1_smp <= v_smp;
                    if v_smp = '1' then
                        b_cell <= b_cell + 1;
                    end if;
                    b_c <= b_c + 1;
                end if;
            end if;
            if s_av(1) = '0' and b_ph /= 7 then
                b_c    <= (others => '0');
                b_sm   <= (others => '0');
                b_cell <= (others => '0');
            end if;

            -- b_ph 0: the mean about mid grey, and the column's state from the line before
            -- b_ph 0 .. 5: x camera strength, a bit a clock
            v_g8 := "00" & s_gain;
            v_gb := v_g8(v_i);
            if b_ph = 0 then
                v_a := signed((not b_ya(10)) & b_ya(9 downto 3));
                b_ay <= v_a;
                if v_gb = '1' then b_ky <= resize(v_a, 9); else b_ky <= (others => '0'); end if;
                v_a := signed((not b_ua(10)) & b_ua(9 downto 3));
                b_au <= v_a;
                if v_gb = '1' then b_ku <= resize(v_a, 9); else b_ku <= (others => '0'); end if;
                v_a := signed((not b_va(10)) & b_va(9 downto 3));
                b_av <= v_a;
                if v_gb = '1' then b_kv <= resize(v_a, 9); else b_kv <= (others => '0'); end if;
                b_soy <= unsigned(s_bq(45 downto 32));
                b_sou <= unsigned(s_bq(29 downto 16));
                b_sov <= unsigned(s_bq(13 downto 0));
            elsif b_ph <= 5 then
                if v_gb = '1' then
                    b_ky <= shift_right(b_ky, 1) + resize(b_ay, 9);
                    b_ku <= shift_right(b_ku, 1) + resize(b_au, 9);
                    b_kv <= shift_right(b_kv, 1) + resize(b_av, 9);
                else
                    b_ky <= shift_right(b_ky, 1);
                    b_ku <= shift_right(b_ku, 1);
                    b_kv <= shift_right(b_kv, 1);
                end if;
            end if;

            -- b_ph 6: one pole down the screen (a field's first line loads it)
            if b_ph = 6 and p1_v = '1' then
                v_v8 := (not b_ky(7)) & unsigned(b_ky(6 downto 0));
                v_d  := shift_left(resize(signed('0' & v_v8), 15), 6) - signed('0' & b_soy);
                case to_integer(s_kv) is
                    when 2      => v_n := signed('0' & b_soy) + shift_right(v_d, 2);
                    when 3      => v_n := signed('0' & b_soy) + shift_right(v_d, 3);
                    when others => v_n := signed('0' & b_soy) + shift_right(v_d, 4);
                end case;
                if b_l1 = '1' then b_sny <= v_v8 & "000000"; else b_sny <= unsigned(v_n(13 downto 0)); end if;
                v_v8 := (not b_ku(7)) & unsigned(b_ku(6 downto 0));
                v_d  := shift_left(resize(signed('0' & v_v8), 15), 6) - signed('0' & b_sou);
                case to_integer(s_kv) is
                    when 2      => v_n := signed('0' & b_sou) + shift_right(v_d, 2);
                    when 3      => v_n := signed('0' & b_sou) + shift_right(v_d, 3);
                    when others => v_n := signed('0' & b_sou) + shift_right(v_d, 4);
                end case;
                if b_l1 = '1' then b_snu <= v_v8 & "000000"; else b_snu <= unsigned(v_n(13 downto 0)); end if;
                v_v8 := (not b_kv(7)) & unsigned(b_kv(6 downto 0));
                v_d  := shift_left(resize(signed('0' & v_v8), 15), 6) - signed('0' & b_sov);
                case to_integer(s_kv) is
                    when 2      => v_n := signed('0' & b_sov) + shift_right(v_d, 2);
                    when 3      => v_n := signed('0' & b_sov) + shift_right(v_d, 3);
                    when others => v_n := signed('0' & b_sov) + shift_right(v_d, 4);
                end case;
                if b_l1 = '1' then b_snv <= v_v8 & "000000"; else b_snv <= unsigned(v_n(13 downto 0)); end if;
            end if;

            -- b_ph 7: the new state back into its memory; on a row's last line a sampled column into the
            -- stored copy (Y 6 bits, U and V 5 bits about neutral)
            s_bwe <= '0';
            s_swe <= '0';
            if b_ph = 7 then
                s_bwe <= p1_v;
                s_bwa <= p1_j;
                s_bwd <= "00" & std_logic_vector(b_sny) & "00" & std_logic_vector(b_snu) & "00" & std_logic_vector(b_snv);
                s_swe <= p1_v and p1_smp and s_lastl and s_rok;
                s_swa <= s_rbg + resize(p1_cell, 12);
                v_9   := resize(b_sny(13 downto 6), 9) + 2;
                if v_9(8) = '1' then
                    v_y6 := (others => '1');
                else
                    v_y6 := v_9(7 downto 2);
                end if;
                v_c := signed(resize(b_snu(13 downto 6), 10)) - 124;
                if v_c > 127 then v_u5 := to_signed(15, 5); else v_u5 := v_c(7 downto 3); end if;
                v_c := signed(resize(b_snv(13 downto 6), 10)) - 124;
                if v_c > 127 then v_v5 := to_signed(15, 5); else v_v5 := v_c(7 downto 3); end if;
                s_swd <= std_logic_vector(v_y6) & std_logic_vector(v_u5) & std_logic_vector(v_v5);
                p3_v  <= p1_v;
                p3_j0 <= p1_j0;
            end if;

            -- b_ph 7, 0 .. 5: the state about mid grey x the mist's contrast, a bit a clock
            v_y8 := s_gyq(0) & '0' & s_gyq(6 downto 1);
            v_c8 := s_gcc(0) & '0' & s_gcc(6 downto 1);
            v_yb := v_y8(v_i);
            v_cb := v_c8(v_i);
            v_dy := signed((not b_sny(13)) & b_sny(12 downto 4));
            v_du := signed((not b_snu(13)) & b_snu(12 downto 4));
            v_dv := signed((not b_snv(13)) & b_snv(12 downto 4));
            if b_ph = 7 then
                if v_yb = '1' then b_my <= resize(v_dy, 11); else b_my <= (others => '0'); end if;
                if v_cb = '1' then b_mu <= resize(v_du, 11); else b_mu <= (others => '0'); end if;
                if v_cb = '1' then b_mv <= resize(v_dv, 11); else b_mv <= (others => '0'); end if;
            elsif b_ph /= 6 then
                if v_yb = '1' then b_my <= shift_right(b_my, 1) + resize(v_dy, 11); else b_my <= shift_right(b_my, 1); end if;
                if v_cb = '1' then b_mu <= shift_right(b_mu, 1) + resize(v_du, 11); else b_mu <= shift_right(b_mu, 1); end if;
                if v_cb = '1' then b_mv <= shift_right(b_mv, 1) + resize(v_dv, 11); else b_mv <= shift_right(b_mv, 1); end if;
            end if;

            -- b_ph 6: the column's value for the filters along the line (luma in output steps, with the lift)
            v_r := to_signed(504, 12) + resize(b_my, 12) + signed(resize(s_liftq, 12));
            if v_r < 64 then v_cy := to_unsigned(64, 10); elsif v_r > 940 then v_cy := to_unsigned(940, 10); else v_cy := unsigned(v_r(9 downto 0)); end if;
            v_cu := (not b_mu(9)) & unsigned(b_mu(8 downto 0));
            v_cv := (not b_mv(9)) & unsigned(b_mv(8 downto 0));

            -- one-pole filters along the line, every clock (two for luma, one for each chroma); a line starts
            -- them from column 0's value of the line before
            if v_ls = '1' then
                b_cry <= b_c0y; b_cru <= b_c0u; b_crv <= b_c0v;
                b_h1y <= b_c0y & "0000"; b_h2y <= b_c0y & "0000";
                b_hu  <= b_c0u & "0000"; b_hv  <= b_c0v & "0000";
            else
                if b_ph = 6 and p3_v = '1' then
                    b_cry <= v_cy; b_cru <= v_cu; b_crv <= v_cv;
                    if p3_j0 = '1' then
                        b_c0y <= v_cy; b_c0u <= v_cu; b_c0v <= v_cv;
                    end if;
                end if;
                v_d := shift_left(resize(signed('0' & b_cry), 15), 4) - signed('0' & b_h1y);
                if s_kh4 = '1' then v_n := signed('0' & b_h1y) + shift_right(v_d, 4); else v_n := signed('0' & b_h1y) + shift_right(v_d, 3); end if;
                b_h1y <= unsigned(v_n(13 downto 0));
                v_d := signed('0' & b_h1y) - signed('0' & b_h2y);
                if s_kh4 = '1' then v_n := signed('0' & b_h2y) + shift_right(v_d, 4); else v_n := signed('0' & b_h2y) + shift_right(v_d, 3); end if;
                b_h2y <= unsigned(v_n(13 downto 0));
                v_d := shift_left(resize(signed('0' & b_cru), 15), 4) - signed('0' & b_hu);
                if s_kh4 = '1' then v_n := signed('0' & b_hu) + shift_right(v_d, 4); else v_n := signed('0' & b_hu) + shift_right(v_d, 3); end if;
                b_hu <= unsigned(v_n(13 downto 0));
                v_d := shift_left(resize(signed('0' & b_crv), 15), 4) - signed('0' & b_hv);
                if s_kh4 = '1' then v_n := signed('0' & b_hv) + shift_right(v_d, 4); else v_n := signed('0' & b_hv) + shift_right(v_d, 3); end if;
                b_hv <= unsigned(v_n(13 downto 0));
            end if;

            -- stage 34: 10-bit Y (held to 760), U, V; stage 35: the mist's grain
            if b_h2y(13 downto 4) > 760 then b_y1 <= to_unsigned(760, 10); else b_y1 <= b_h2y(13 downto 4); end if;
            b_u1 <= b_hu(13 downto 4);
            b_v1 <= b_hv(13 downto 4);
            v_g4 := signed((not s_nz(4)) & s_nz(3 downto 1));
            v_g7 := f_mul(v_g4, s_f3);
            b_g  <= v_g7(6 downto 1);
            v_ys := signed(resize(b_y1, 12)) + resize(b_g, 12);
            if v_ys < 64 then b_y2 <= to_unsigned(64, 10); elsif v_ys > 760 then b_y2 <= to_unsigned(760, 10); else b_y2 <= unsigned(v_ys(9 downto 0)); end if;
            b_u2 <= b_u1; b_v2 <= b_v1;

            -- Focus Sharp, stage 34 -> 35: soft scene or camera for this pixel, by six bits of the pixel noise
            -- against the threshold (64 = always soft). At HD the choice is made at even pixels and held for
            -- the odd one.
            if s_av(34) = '0' then
                b_tg <= '0';
            else
                b_tg <= not b_tg;
            end if;
            if b_tg = '0' or s_sd = '1' then
                if ('0' & s_nz(15 downto 10)) < s_dth then b_soft <= '1'; else b_soft <= '0'; end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Lattice coordinates (stage 0), the lens centre, the pixel noise
    ---------------------------------------------------------------------------
    p_crd : process(clk)
        variable v_go : std_logic;
        variable v_sl : unsigned(18 downto 0);
    begin
        if rising_edge(clk) then
            v_go := '0';
            if (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') then
                v_go := '1';
            end if;

            -- the next line's start values wait in s_dyn / s_xst / s_lcvn / s_sdn
            v_sl := (others => '0');
            if s_sw(1) = '1' then
                v_sl := resize(s_dyn(20 downto 10), 13) & "000000";
            end if;
            s_xst <= s_x0 + v_sl;
            s_adv <= '0';
            if v_go = '1' then
                s_dsx  <= s_xst;
                s_dsy  <= s_dyn;
                s_lcv  <= s_lcvn;
                s_sd16 <= s_sdn;
                s_adv  <= '1';
                s_ph4  <= "00";
            else
                s_dsx <= s_dsx + resize(s_stepx, 19);
                s_ph4 <= s_ph4 + 1;
            end if;
            if s_fset = '1' then
                s_dyn  <= s_y0;
                s_lcvn <= '0' & s_cv0 & x"0000";
                s_sdn  <= x"BB62";
                s_sdt  <= '0';
            elsif s_adv = '1' then
                s_dyn  <= s_dyn + resize(s_stepy, 21);
                s_lcvn <= s_lcvn + resize(s_cvinc, 25);
                s_sdt  <= not s_sdt;
                if s_pair = '0' or s_sdt = '1' then
                    s_sdn <= s_sdn + x"9E37";
                end if;
            end if;

            -- the same x sixteen pixels on (stage 16), and its whole part (stage 17)
            s_xl  <= s_dsx - resize(s_k15, 19);
            s_xl1 <= s_xl(16 downto 6);

            -- the pixel noise: valid at stage 26, and it runs on past the line's end
            if s_av(24) = '1' and s_av(25) = '0' then
                n_x <= f_xs(s_sd16 or x"0001");
                n_w <= (s_sd16 xor x"55AA") + x"6D2B";
            else
                n_x <= f_xs(n_x);
                n_w <= n_w + x"6D2B";
            end if;
            s_nz <= n_x + n_w;

            -- the lens centre along the line: valid at stage 26
            if s_av(25) = '1' and s_av(26) = '0' then
                s_cua <= '0' & s_cu0 & x"0000";
            elsif s_av(25) = '1' then
                s_cua <= s_cua + resize(s_cuinc, 26);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The drop engine. Every clock it takes the lattice x under stage 0 for
    -- one size (the sizes in turn, s_ph4), and twelve clocks later leaves
    -- that size's cell on this line: is there a drop, its two edges across
    -- the cell, its radius index and the offset down from its centre.
    -- The size of the work at engine stage n is s_ph4 - n.
    ---------------------------------------------------------------------------
    p_eng : process(clk)
        variable v_l   : unsigned(1 downto 0);
        variable v_gx  : unsigned(6 downto 0);
        variable v_g4, v_c4 : unsigned(3 downto 0);
        variable v_a, v_s18 : unsigned(17 downto 0);
        variable v_yy  : unsigned(12 downto 0);
        variable v_t, v_h : unsigned(15 downto 0);
        variable v_thr : unsigned(7 downto 0);
        variable v_ci  : unsigned(4 downto 0);
        variable v_cy  : unsigned(9 downto 0);
        variable v_e10 : signed(9 downto 0);
        variable v_m10 : unsigned(9 downto 0);
        variable v_sl  : signed(9 downto 0);
        variable v_d   : unsigned(5 downto 0);
        variable v_mp  : unsigned(8 downto 0);
        variable v_n   : natural range 0 to 3;
        variable v_p, v_g5 : unsigned(5 downto 0);
        variable v_psi : unsigned(8 downto 0);
        variable v_x6  : unsigned(5 downto 0);
        variable v_y   : unsigned(7 downto 0);
        variable v_r   : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            -- 1: this size's cell column, and the column's speed step
            v_l := s_ph4;
            case to_integer(v_l) is
                when 0      => v_gx := "000" & s_dsx(18 downto 15); v_c4 := to_unsigned(1, 4);
                when 1      => v_gx := "00" & s_dsx(18 downto 14);  v_c4 := to_unsigned(4, 4);
                when 2      => v_gx := '0' & s_dsx(18 downto 13);   v_c4 := to_unsigned(7, 4);
                when others => v_gx := s_dsx(18 downto 12);         v_c4 := to_unsigned(10, 4);
            end case;
            v_g4  := v_gx(3 downto 0);
            v_g4  := v_g4 + shift_left(v_g4, 2) + v_c4;
            e1_gx <= v_gx;
            e1_hs <= v_g4(3 downto 2);

            -- 2, 3: how far the column has slid: time x (1 + step) / 32
            v_l := s_ph4 - 1;
            case to_integer(v_l) is
                when 0      => v_a := s_tt(17 downto 0);
                when 1      => v_a := s_tt(18 downto 1);
                when 2      => v_a := s_tt(20 downto 3);
                when others => v_a := s_tt(22 downto 5);
            end case;
            if e1_hs(0) = '1' then e2_o1 <= shift_left(v_a, 1); else e2_o1 <= v_a; end if;
            if e1_hs(1) = '1' then e2_o2 <= shift_left(v_a, 1); else e2_o2 <= (others => '0'); end if;
            e2_gx <= e1_gx;
            v_s18 := e2_o1 + e2_o2;
            e3_off <= v_s18(17 downto 5);
            e3_gx  <= e2_gx;

            -- 4: the lattice y of this column: the cell row, and how far down the cell (512 = the cell)
            v_yy := s_dsy(20 downto 8) - e3_off;
            v_l  := s_ph4 - 3;
            case to_integer(v_l) is
                when 0      => e4_gy <= "000" & v_yy(12 downto 9); e4_fy <= v_yy(8 downto 0);
                when 1      => e4_gy <= "00" & v_yy(12 downto 8);  e4_fy <= v_yy(7 downto 0) & '0';
                when 2      => e4_gy <= '0' & v_yy(12 downto 7);   e4_fy <= v_yy(6 downto 0) & "00";
                when others => e4_gy <= v_yy(12 downto 6);         e4_fy <= v_yy(5 downto 0) & "000";
            end case;
            e4_gx <= e3_gx;
            -- the surge's clock: how far the column has slid within a cell of this size (512 = a cell)
            case to_integer(v_l) is
                when 0      => e4_sf <= e3_off(8 downto 0);
                when 1      => e4_sf <= e3_off(7 downto 0) & '0';
                when 2      => e4_sf <= e3_off(6 downto 0) & "00";
                when others => e4_sf <= e3_off(5 downto 0) & "000";
            end case;

            -- 5 .. 7, beside the hash: the surge.  Phase = the slide (or twice it) + 32 x an offset from the row and
            -- the column; then the centre's move down the cell, 0 .. 63, and the place down the cell less it
            v_p  := to_unsigned(C_SP(to_integer(e4_gy(3 downto 0))), 6);
            v_g5 := to_unsigned(C_SG(to_integer(e4_gx(3 downto 0))), 6);
            e5_st <= v_p(5) xor v_g5(5);
            if (v_p(4) xor v_g5(4)) = '1' then
                e5_sfl <= e4_sf(7 downto 0) & '0';
            else
                e5_sfl <= e4_sf;
            end if;
            e5_q <= v_p(3 downto 0) + v_g5(3 downto 0);
            -- 6: the phase; slow pieces 0 .. 383 (y = the distance from the nearer end, 0 .. 191), fast pieces
            -- 384 .. 511 (y = 3 x the distance, 0 .. 189); minus pieces (63 less the square, so its bits flipped):
            -- 0 .. 191, 448 .. 511
            v_psi := e5_sfl + (e5_q & "00000");
            if v_psi(8 downto 7) = "11" then
                if v_psi(6) = '1' then v_x6 := not v_psi(5 downto 0); else v_x6 := v_psi(5 downto 0); end if;
                v_y := resize(v_x6, 8) + shift_left(resize(v_x6, 8), 1);
            elsif v_psi(8) = '0' and v_psi(7 downto 6) /= "11" then
                v_y := v_psi(7 downto 0);
            else
                v_y := (not v_psi(8)) & (not v_psi(6 downto 0));
            end if;
            -- (Flow = Steady: no move, no stretch)
            e6_q6 <= v_y(7 downto 2);
            e6_sel <= '0';
            if (v_psi(8) = '0' and v_psi(7 downto 6) /= "11") or v_psi(8 downto 6) = "111" then
                e6_sel <= '1';
            end if;
            e6_stf <= e5_st and v_psi(8) and v_psi(7);
            if s_sw(2) = '0' then
                e6_q6  <= (others => '0');
                e6_sel <= '0';
                e6_stf <= '0';
            end if;
            -- 7: the place down the cell less the move; the stretch's bump, in step with the drop's speed over its
            -- column's (3/4 of y / 4 in the fast pieces of a stretching drop, 0 .. 34)
            v_r := to_unsigned(C_SQS(to_integer(e6_q6)), 6);
            if e6_stf = '1' then
                e7_rs <= shift_right(e6_q6, 1) + shift_right(e6_q6, 2);
            else
                e7_rs <= (others => '0');
            end if;
            if e6_sel = '1' then
                v_r := not v_r;
            end if;
            e7_fys <= signed('0' & e6_fy) - signed(resize(v_r, 10));

            -- 5 .. 7: the cell's hash (three adds), then: a drop or none, radius index, centre
            v_t := e4_gx & e4_gy & s_ph4;
            v_h := v_t xor shift_right(v_t, 7);
            v_h := v_h + shift_left(v_h, 3) + x"5A31";
            v_h := v_h xor shift_right(v_h, 5);
            e5_h  <= v_h;
            e5_fy <= e4_fy;
            e5_g  <= e4_gx(1 downto 0);
            v_h := e5_h + shift_left(e5_h, 7) + shift_left(e5_h, 2);
            v_h := v_h xor shift_right(v_h, 9);
            e6_h  <= v_h;
            e6_fy <= e5_fy;
            e6_g  <= e5_g;
            v_h := e6_h + shift_left(e6_h, 4);
            v_h := v_h xor shift_right(v_h, 6);
            v_l := s_ph4 + 2;
            v_thr := s_thr(to_integer(v_l));
            if v_h(15 downto 8) < v_thr then e7_on <= '1'; else e7_on <= '0'; end if;
            e7_k  <= v_h(7 downto 6);
            e7_hx <= v_h(5 downto 3);
            e7_hy <= v_h(2 downto 0);
            e7_g  <= e6_g;

            -- 8: the offset down from the drop's centre; how much taller a stretching drop is: r x (3 + k) / 4
            v_ci  := e7_k & e7_hy;
            v_cy  := to_unsigned(C_CYT(to_integer(v_ci)), 10);
            e8_ey <= e7_fys - signed(v_cy);
            v_ci  := e7_k & e7_hx;
            e8_cx <= to_unsigned(C_CXT(to_integer(v_ci)), 9);
            e8_k  <= e7_k;
            e8_on <= e7_on;
            e8_g  <= e7_g;
            case to_integer(e7_k) is
                when 0      => e8_d <= e7_rs - shift_right(e7_rs, 2);
                when 1      => e8_d <= e7_rs;
                when 2      => e8_d <= e7_rs + shift_right(e7_rs, 2);
                when others => e8_d <= e7_rs + shift_right(e7_rs, 1);
            end case;

            -- 9: its size; the centre across (moved by a quarter of the offset down when the fall is slanted)
            v_e10 := abs(e8_ey);
            v_m10 := unsigned(v_e10);
            e9_m9 <= v_m10(8 downto 0);
            if v_m10(9) = '0' then e9_onok <= e8_on; else e9_onok <= '0'; end if;
            e9_neg <= e8_ey(9);
            v_sl := (others => '0');
            if s_sw(1) = '1' then
                v_sl := resize(e8_ey(9 downto 2), 10);
            end if;
            e9_cxs <= signed('0' & e8_cx) + v_sl;
            e9_d   <= e8_d;
            e9_k   <= e8_k;
            e9_g   <= e8_g;

            -- 10: the stretch: an offset inside 2d is halved, one beyond it less d
            if e9_m9 < shift_left(resize(e9_d, 9), 1) then
                v_mp := shift_right(e9_m9, 1);
            else
                v_mp := e9_m9 - resize(e9_d, 9);
            end if;
            e10_mp   <= v_mp;
            e10_onok <= e9_onok and not v_mp(8);
            e10_neg  <= e9_neg;
            e10_cxs  <= e9_cxs;
            e10_k    <= e9_k;
            e10_g    <= e9_g;

            -- 11: (the half width leaves its ROM) the signed offset down, as the stretch leaves it
            if e10_neg = '1' then
                e11_ey <= -signed(e10_mp);
            else
                e11_ey <= signed(e10_mp);
            end if;
            e11_onok <= e10_onok;
            e11_cxs  <= e10_cxs;
            e11_k    <= e10_k;
            e11_g    <= e10_g;

            -- 12: the half width, and whether this line crosses the drop at all
            e12_hw  <= unsigned(s_hwq);
            e12_c   <= e11_onok and not (s_hwq(7) and s_hwq(6));
            e12_cxs <= e11_cxs;
            e12_ey  <= e11_ey;
            e12_k   <= e11_k;
            e12_g   <= e11_g;

            -- 13: left for its size
            v_l := s_ph4;
            v_n := to_integer(v_l);
            nx_c(v_n)  <= e12_c;
            nx_g(v_n)  <= e12_g;
            nx_xl(v_n) <= e12_cxs - signed(resize(e12_hw, 10));
            nx_xr(v_n) <= e12_cxs + signed(resize(e12_hw, 10));
            nx_k(v_n)  <= e12_k;
            nx_ey(v_n) <= e12_ey;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Per size: the entry in use (taken at stage 16 when the engine's latest
    -- one is for the cell under the pixel), the pixel against its two edges
    -- (stage 17), and the biggest size that has a drop here (stage 18)
    ---------------------------------------------------------------------------
    p_rd : process(clk)
        type t_s11v is array (0 to 3) of signed(10 downto 0);
        variable v_g   : unsigned(1 downto 0);
        variable v_fx  : unsigned(8 downto 0);
        variable v_dl, v_dr : t_s11v;
        variable v_in  : std_logic_vector(0 to 3);
        variable v_w   : natural range 0 to 3;
    begin
        if rising_edge(clk) then
            for l in 0 to 3 loop
                v_g := s_xl(16 - l downto 15 - l);
                if s_av(16) = '0' then
                    cu_v(l) <= '0';
                elsif nx_g(l) = v_g then
                    cu_v(l)  <= nx_c(l);
                    cu_g(l)  <= nx_g(l);
                    cu_xl(l) <= nx_xl(l);
                    cu_xr(l) <= nx_xr(l);
                    cu_k(l)  <= nx_k(l);
                    cu_ey(l) <= nx_ey(l);
                end if;

                v_fx := shift_left(resize(s_xl1(8 - l downto 0), 9), l);
                v_g  := s_xl1(10 - l downto 9 - l);
                v_dl(l) := signed(resize(v_fx, 11)) - resize(cu_xl(l), 11);
                v_dr(l) := resize(cu_xr(l), 11) - signed(resize(v_fx, 11));
                v_in(l) := '0';
                if cu_v(l) = '1' and cu_g(l) = v_g and v_dl(l)(10) = '0' and v_dr(l)(10) = '0' then
                    v_in(l) := '1';
                end if;
            end loop;

            v_w := 3;
            if v_in(0) = '1' then v_w := 0;
            elsif v_in(1) = '1' then v_w := 1;
            elsif v_in(2) = '1' then v_w := 2;
            end if;
            w_ins <= v_in(0) or v_in(1) or v_in(2) or v_in(3);
            w_dl  <= unsigned(v_dl(v_w)(8 downto 0));
            w_dr  <= unsigned(v_dr(v_w)(8 downto 0));
            w_k   <= cu_k(v_w);
            w_ey  <= cu_ey(v_w);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The winner's lens (19 .. 29) and colour (30 .. 35)
    ---------------------------------------------------------------------------
    p_win : process(clk)
        variable v_e10 : signed(9 downto 0);
        variable v_a9  : signed(8 downto 0);
        variable v_mn, v_mxx : unsigned(9 downto 0);
        variable v_dd  : unsigned(10 downto 0);
        variable v_m5  : unsigned(4 downto 0);
        variable v_t1, v_t2, v_t3 : unsigned(9 downto 0);
        variable v_dm  : unsigned(9 downto 0);
        variable v_q9  : unsigned(8 downto 0);
        variable v_m9  : signed(8 downto 0);
        variable v_p   : signed(17 downto 0);
        variable v_j, v_a12 : signed(11 downto 0);
        variable v_tv  : unsigned(5 downto 0);
        variable v_thm : unsigned(5 downto 0);
        variable v_ty  : unsigned(5 downto 0);
        variable v_t7  : signed(6 downto 0);
        variable v_tc  : signed(4 downto 0);
        variable v_py  : signed(12 downto 0);
        variable v_pc  : signed(10 downto 0);
        variable v_y7  : unsigned(14 downto 0);
        variable v_pu  : unsigned(10 downto 0);
        variable v_p9  : unsigned(14 downto 0);
        variable v_o12 : unsigned(11 downto 0);
        variable v_yd  : unsigned(11 downto 0);
        variable v_yc  : unsigned(9 downto 0);
        variable v_yh  : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- 19: the offset across from the drop's centre = half the difference of the two edge distances
            v_e10 := signed(resize(w_dl, 10)) - signed(resize(w_dr, 10));
            x_ex  <= v_e10(9 downto 1);
            x_ey  <= w_ey;
            x_k   <= w_k;

            -- 20: sizes and signs; the highlight's offset
            v_a9  := abs(x_ex);
            y_mx  <= unsigned(v_a9(7 downto 0));
            v_a9  := abs(x_ey);
            y_may <= unsigned(v_a9(7 downto 0));
            y_a   <= resize(x_ex, 10) + to_signed(C_SPX(to_integer(x_k)), 10);
            y_b   <= resize(x_ey, 10) + to_signed(C_SPY(to_integer(x_k)), 10);
            y_k   <= x_k;

            -- 21: (the two squared distances leave their ROMs) the offset down over the radius, 16 = the rim
            v_m5 := y_may(7 downto 3);
            case to_integer(y_k) is
                when 0      => v_t1 := resize(v_m5 & "0000", 10); v_t2 := resize(v_m5 & "000", 10); v_t3 := resize(v_m5 & '0', 10);
                when 1      => v_t1 := resize(v_m5 & "0000", 10); v_t2 := resize(v_m5 & "00", 10);  v_t3 := (others => '0');
                when 2      => v_t1 := resize(v_m5 & "0000", 10); v_t2 := (others => '0');          v_t3 := (others => '0');
                when others => v_t1 := resize(v_m5 & "000", 10);  v_t2 := resize(v_m5 & "00", 10);  v_t3 := resize(v_m5, 10);
            end case;
            v_dm := v_t1 + v_t2 + v_t3;
            if v_dm(9 downto 4) > 16 then z_dm <= to_unsigned(16, 5); else z_dm <= v_dm(8 downto 4); end if;
            v_e10 := abs(y_a);
            z_ma  <= unsigned(v_e10);
            v_e10 := abs(y_b);
            z_mb  <= unsigned(v_e10);
            z_k   <= y_k;

            -- 22: squared distance 0 .. 31; the shading's row; the highlight
            v_q9 := resize(unsigned(s_qxq), 9) + resize(unsigned(s_qyq), 9);
            if v_q9(8) = '1' then
                q_q5 <= to_unsigned(31, 5);
            else
                q_q5 <= v_q9(7 downto 3);
            end if;
            if s_syd(21) = '1' then
                q_dq <= -signed(z_dm);
            elsif z_dm(4) = '1' then
                q_dq <= to_signed(15, 5);
            else
                q_dq <= signed(z_dm);
            end if;
            if z_ma > z_mb then v_mxx := z_ma; v_mn := z_mb; else v_mxx := z_mb; v_mn := z_ma; end if;
            v_dd := resize(v_mxx, 11) + resize(shift_right(v_mn, 1), 11);
            if v_dd < C_SPC(to_integer(z_k)) then q_core <= '1'; else q_core <= '0'; end if;
            if v_dd < C_SPH(to_integer(z_k)) then q_halo <= '1'; else q_halo <= '0'; end if;
            q_k <= z_k;

            -- 23, 24: the shading and the lens table leave their memories. 25, 26: offset x table
            v_m9 := signed('0' & s_mxd(24));
            p_ul <= f_mul(v_m9, unsigned(s_lmr(11 downto 8)));
            p_uh <= f_mul(v_m9, unsigned(s_lmr(15 downto 12)));
            v_m9 := signed('0' & s_myd(24));
            p_vl <= f_mul(v_m9, unsigned(s_lmr(3 downto 0)));
            p_vh <= f_mul(v_m9, unsigned(s_lmr(7 downto 4)));
            v_p   := resize(p_ul, 18) + shift_left(resize(p_uh, 18), 4);
            j_tuo <= unsigned(v_p(15 downto 6));
            v_p   := resize(p_vl, 18) + shift_left(resize(p_vh, 18), 4);
            j_tvo <= unsigned(v_p(15 downto 6));

            -- 27: where in the stored copy, in eighths of a cell: centre -/+ offset + scatter
            v_j := signed(resize(s_nz(7 downto 5), 12)) - 4;
            v_a12 := signed(resize(s_cua(25 downto 16), 12));
            if (s_sxd(26) xor s_sw(0)) = '0' then
                k_tu8 <= v_a12 - signed(resize(j_tuo, 12)) + v_j;
            else
                k_tu8 <= v_a12 + signed(resize(j_tuo, 12)) + v_j;
            end if;
            v_j := signed(resize(s_nz(11 downto 9), 12)) - 4;
            v_a12 := signed(resize(s_lcv(24 downto 16), 12));
            if (s_syd(26) xor s_sw(0)) = '0' then
                k_tv8 <= v_a12 - signed(resize(j_tvo, 12)) + v_j;
            else
                k_tv8 <= v_a12 + signed(resize(j_tvo, 12)) + v_j;
            end if;

            -- 28: held to the copy; row x 80
            if k_tu8(11) = '1' then
                l_tu <= (others => '0');
            elsif unsigned(k_tu8(10 downto 3)) > 79 then
                l_tu <= to_unsigned(79, 7);
            else
                l_tu <= unsigned(k_tu8(9 downto 3));
            end if;
            if s_sd = '1' then v_thm := to_unsigned(47, 6); else v_thm := to_unsigned(44, 6); end if;
            if k_tv8(11) = '1' then
                v_tv := (others => '0');
            elsif unsigned(k_tv8(10 downto 3)) > resize(v_thm, 8) then
                v_tv := v_thm;
            else
                v_tv := unsigned(k_tv8(8 downto 3));
            end if;
            l_tv80 <= resize(v_tv & "000000", 12) + resize(v_tv & "0000", 12);

            -- 29: the address; 30: the memory; 31: its word
            s_sra <= l_tv80 + resize(l_tu, 12);
            s_tex <= s_sq;

            -- what rides along
            s_mxd(21) <= y_mx;
            s_myd(21) <= y_may;
            for i in 22 to 24 loop
                s_mxd(i) <= s_mxd(i - 1);
                s_myd(i) <= s_myd(i - 1);
            end loop;
            s_sxd  <= x_ex(8) & s_sxd(20 to 25);
            s_syd  <= x_ey(8) & s_syd(20 to 25);
            s_insd <= w_ins & s_insd(19 to 34);
            s_cored <= q_core & s_cored(23 to 33);
            s_halod <= q_halo & s_halod(23 to 33);
            s_litd(25) <= s_litr;
            for i in 26 to 31 loop
                s_litd(i) <= s_litd(i - 1);
            end loop;

            -- 32, 33: the cell x its shading
            v_ty := unsigned(s_tex(15 downto 10));
            v_t7 := signed('0' & v_ty);
            m_yl <= f_mul(v_t7, s_litd(31)(2 downto 0));
            m_yh <= f_mul(v_t7, s_litd(31)(5 downto 3));
            v_tc := signed(s_tex(9 downto 5));
            m_ul <= f_mul(v_tc, s_litd(31)(2 downto 0));
            m_uh <= f_mul(v_tc, s_litd(31)(5 downto 3));
            v_tc := signed(s_tex(4 downto 0));
            m_vl <= f_mul(v_tc, s_litd(31)(2 downto 0));
            m_vh <= f_mul(v_tc, s_litd(31)(5 downto 3));
            v_py := resize(m_yl, 13) + shift_left(resize(m_yh, 13), 3);
            n_py <= unsigned(v_py(11 downto 0));
            v_pc := resize(m_ul, 11) + shift_left(resize(m_uh, 11), 3);
            n_pu <= v_pc;
            v_pc := resize(m_vl, 11) + shift_left(resize(m_vh, 11), 3);
            n_pv <= v_pc;

            -- 34: Y x 7 / 16, chroma x 9 / 8 (carried 1152 high, so the add sees no sign bits)
            v_y7 := resize(n_py & "000", 15) - resize(n_py, 15);
            o_yv <= v_y7(14 downto 4);
            v_pu := unsigned((not n_pu(10)) & n_pu(9 downto 0));
            v_p9 := resize(v_pu & "000", 15) + resize(v_pu, 15);
            o_uv <= v_p9(14 downto 3);
            v_pu := unsigned((not n_pv(10)) & n_pv(9 downto 0));
            v_p9 := resize(v_pu & "000", 15) + resize(v_pu, 15);
            o_vv <= v_p9(14 downto 3);

            -- 35: held to range; the highlight
            v_yd := resize(o_yv, 12) + 64;
            if v_yd > 760 then v_yc := to_unsigned(760, 10); else v_yc := v_yd(9 downto 0); end if;
            if s_cored(34) = '1' then
                d_y <= to_unsigned(880, 10);
                d_u <= (others => '0');
                d_v <= (others => '0');
            else
                if s_halod(34) = '1' then
                    v_yh := resize(v_yc, 11) + 880;
                    d_y  <= v_yh(10 downto 1);
                else
                    d_y <= v_yc;
                end if;
                if o_uv > 1600 then v_o12 := to_unsigned(1600, 12); elsif o_uv < 704 then v_o12 := to_unsigned(704, 12); else v_o12 := o_uv; end if;
                v_a12 := signed(v_o12 - 1152);
                if s_halod(34) = '1' then v_a12 := shift_right(v_a12, 1); end if;
                d_u <= v_a12(9 downto 0);
                if o_vv > 1600 then v_o12 := to_unsigned(1600, 12); elsif o_vv < 704 then v_o12 := to_unsigned(704, 12); else v_o12 := o_vv; end if;
                v_a12 := signed(v_o12 - 1152);
                if s_halod(34) = '1' then v_a12 := shift_right(v_a12, 1); end if;
                d_v <= v_a12(9 downto 0);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Screen: drop, soft scene or camera (36), the tint (37), [1 2 1] (38, 39), the gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_y  : unsigned(9 downto 0);
        variable v_u, v_v : signed(11 downto 0);
        variable v_nx, v_pv : unsigned(9 downto 0);
        variable v_s  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- 36
            if s_insd(35) = '1' then
                c_y <= d_y;
                c_u <= unsigned((not d_u(9)) & d_u(8 downto 0));
                c_v <= unsigned((not d_v(9)) & d_v(8 downto 0));
            elsif b_soft = '1' then
                c_y <= b_y2;
                c_u <= b_u2;
                c_v <= b_v2;
            else
                c_y <= unsigned(s_dq(24 downto 16)) & '0';
                c_u <= unsigned(s_dq(15 downto 8)) & "00";
                c_v <= unsigned(s_dq(7 downto 0)) & "00";
            end if;

            -- 37
            v_y := c_y;
            if s_dark = '1' then
                v_y := c_y - shift_right(c_y - 64, 2);
            end if;
            v_u := signed(resize(c_u, 12)) + resize(s_tu, 12);
            v_v := signed(resize(c_v, 12)) + resize(s_tv, 12);
            if s_ready = '0' then
                s9_y <= to_unsigned(64, 10);
                s9_u <= to_unsigned(512, 10);
                s9_v <= to_unsigned(512, 10);
            else
                s9_y <= v_y;
                if v_u < 16 then s9_u <= to_unsigned(16, 10); elsif v_u > 1007 then s9_u <= to_unsigned(1007, 10); else s9_u <= unsigned(v_u(9 downto 0)); end if;
                if v_v < 16 then s9_v <= to_unsigned(16, 10); elsif v_v > 1007 then s9_v <= to_unsigned(1007, 10); else s9_v <= unsigned(v_v(9 downto 0)); end if;
            end if;

            -- [1 2 1] / 4 on Y, U and V, the line's end pixels repeated
            s10_y <= s9_y; s10_u <= s9_u; s10_v <= s9_v;
            s11_py <= s10_y; s11_pu <= s10_u; s11_pv <= s10_v;
            if s_av(37) = '1' then v_nx := s9_y; else v_nx := s10_y; end if;
            if s_av(39) = '1' then v_pv := s11_py; else v_pv := s10_y; end if;
            v_s := resize(v_nx, 12) + resize(s10_y & '0', 12) + resize(v_pv, 12) + 2;
            s11_y <= v_s(11 downto 2);
            if s_av(37) = '1' then v_nx := s9_u; else v_nx := s10_u; end if;
            if s_av(39) = '1' then v_pv := s11_pu; else v_pv := s10_u; end if;
            v_s := resize(v_nx, 12) + resize(s10_u & '0', 12) + resize(v_pv, 12) + 2;
            s11_u <= v_s(11 downto 2);
            if s_av(37) = '1' then v_nx := s9_v; else v_nx := s10_v; end if;
            if s_av(39) = '1' then v_pv := s11_pv; else v_pv := s10_v; end if;
            v_s := resize(v_nx, 12) + resize(s10_v & '0', 12) + resize(v_pv, 12) + 2;
            s11_v <= v_s(11 downto 2);

            -- the gate (U and V exchanged for the hardware)
            if s_av(39) = '1' then
                s_out.y <= std_logic_vector(s11_y);
                s_out.u <= std_logic_vector(s11_v);
                s_out.v <= std_logic_vector(s11_u);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(39);
            s_out.field_n <= s_syc(3)(2);
            s_out.vsync_n <= s_syc(3)(1);
            s_out.hsync_n <= s_syc(3)(0);
        end if;
    end process;

    data_out <= s_out;

    ---------------------------------------------------------------------------
    -- Sequencer: once a field, in vertical blanking. Every product goes
    -- through one serial multiplier (m_a x m_b, 8 clocks). States 12 .. 15
    -- fill the lens table, 32 entries for each of the four radii; the last
    -- state hands the next field its start values
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_k  : unsigned(9 downto 0);
        variable v_p  : unsigned(9 downto 0);
        variable v_u, v_e : unsigned(11 downto 0);
        variable v_w  : unsigned(12 downto 0);
        variable v_ia : unsigned(16 downto 0);
        variable v_ib : unsigned(7 downto 0);
        variable v_ad : unsigned(16 downto 0);
        variable v_g6 : unsigned(5 downto 0);
        variable v_f7, v_c7 : unsigned(6 downto 0);
        variable v_t8 : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            s_fset <= '0';
            s_lwe  <= '0';

            if s_fld = '1' then
                -- Size, Lens and Tint hold inside +-3 counts (they follow freely for the first 15 fields); Rain glides
                v_k := unsigned(registers_in(0));
                if s_nf /= 15 or f_move(v_k, s_h1) then s_h1 <= v_k; end if;
                v_k := unsigned(registers_in(2));
                if s_nf /= 15 or f_move(v_k, s_h3) then s_h3 <= v_k; end if;
                v_k := unsigned(registers_in(4));
                if s_nf /= 15 or f_move(v_k, s_h5) then s_h5 <= v_k; end if;
                if s_nf /= 15 then s_nf <= s_nf + 1; end if;
                if s_cvf = '0' then
                    s_g12 <= unsigned(registers_in(7)) & "000";
                else
                    s_g12 <= f_glide(unsigned(registers_in(7)), s_g12);
                end if;
                s_cvf <= '1';
                s_sw  <= registers_in(6)(4 downto 0);
                s_fcq <= s_fcq + resize(s_fstep, 12);
                s_st  <= to_unsigned(1, 5);
                s_sp  <= "00";
            elsif s_st = 1 then
                -- the plain ones: 1 / size, the lens's reach, Rain's four thresholds, camera, mist, tint
                v_w  := resize(s_h1 & "0", 13) + resize(s_h1, 13);
                s_zs <= to_unsigned(128, 8) - resize(v_w(12 downto 5), 8);
                v_w  := resize(s_h3 & "000", 13) - resize(s_h3, 13);
                s_m  <= to_unsigned(64, 7) - resize(v_w(12 downto 7), 7);
                v_p  := s_g12(12 downto 3);
                s_thr(0) <= to_unsigned(102, 8) + resize(v_p(9 downto 4), 8) + resize(v_p(9 downto 5), 8);
                v_u := resize(v_p, 12) - 80;
                v_e := resize(v_u(9 downto 2), 12);
                if v_p < 80 then s_thr(1) <= (others => '0'); elsif v_e > 205 then s_thr(1) <= to_unsigned(205, 8); else s_thr(1) <= v_e(7 downto 0); end if;
                v_u := resize(v_p, 12) - 256;
                v_e := resize(v_u(9 downto 2), 12) + resize(v_u(9 downto 4), 12);
                if v_p < 256 then s_thr(2) <= (others => '0'); elsif v_e > 217 then s_thr(2) <= to_unsigned(217, 8); else s_thr(2) <= v_e(7 downto 0); end if;
                v_u := resize(v_p, 12) - 420;
                v_e := resize(v_u(9 downto 0) & '0', 12) + resize(v_u(9 downto 0), 12);
                v_e := shift_right(v_e, 3);
                if v_p < 420 then s_thr(3) <= (others => '0'); elsif v_e > 230 then s_thr(3) <= to_unsigned(230, 8); else s_thr(3) <= v_e(7 downto 0); end if;
                v_g6   := resize(unsigned(registers_in(5)(9 downto 5)), 6) + resize(unsigned(registers_in(5)(9 downto 9)), 6);
                s_gain <= v_g6;
                -- Focus Sharp: soft pixel pairs of 64 = Mist (0 .. 64) + what Camera leaves out (64 - 2 x gain)
                v_f7 := resize(unsigned(registers_in(3)(9 downto 4)), 7) + resize(unsigned(registers_in(3)(9 downto 9)), 7);
                v_c7 := to_unsigned(64, 7) - (v_g6 & '0');
                v_t8 := resize(v_f7, 8) + resize(v_c7, 8);
                if s_sw(3) = '0' or s_sw(4) = '1' or v_t8 > 64 then
                    s_dth <= to_unsigned(64, 7);
                else
                    s_dth <= v_t8(6 downto 0);
                end if;
                s_f6   <= unsigned(registers_in(3)(9 downto 4));
                s_f3   <= unsigned(registers_in(3)(9 downto 7));
                case to_integer(s_h5(9 downto 7)) is
                    when 0      => s_tu <= to_signed(0, 8);   s_tv <= to_signed(0, 8);   s_dark <= '0';
                    when 1      => s_tu <= to_signed(70, 8);  s_tv <= to_signed(-20, 8); s_dark <= '0';
                    when 2      => s_tu <= to_signed(-64, 8); s_tv <= to_signed(56, 8);  s_dark <= '0';
                    when 3      => s_tu <= to_signed(-40, 8); s_tv <= to_signed(-40, 8); s_dark <= '0';
                    when 4      => s_tu <= to_signed(16, 8);  s_tv <= to_signed(64, 8);  s_dark <= '0';
                    when 5      => s_tu <= to_signed(56, 8);  s_tv <= to_signed(40, 8);  s_dark <= '0';
                    when 6      => s_tu <= to_signed(30, 8);  s_tv <= to_signed(-60, 8); s_dark <= '0';
                    when others => s_tu <= to_signed(50, 8);  s_tv <= to_signed(-10, 8); s_dark <= '1';
                end case;
                s_lk <= "00";
                s_st <= to_unsigned(2, 5);
                s_sp <= "00";
            elsif s_st /= 0 then
                -- the operands of state s_st
                v_ia := (others => '0');
                v_ib := s_zs;
                case to_integer(s_st) is
                    when 2  => v_ia := resize(s_vsy, 17);
                    when 3  => if s_sd = '1' then v_ia := to_unsigned(720, 17); else v_ia := to_unsigned(960, 17); end if;
                    when 4  => v_ia := to_unsigned(2160, 17);
                    when 5  => if s_sd = '1' then v_ia := to_unsigned(192, 17); else v_ia := to_unsigned(180, 17); end if; v_ib := '0' & s_m;
                    when 6  => v_ia := s_cui; v_ib := '0' & s_m1;
                    when 7  => v_ia := s_cvi; v_ib := '0' & s_m1;
                    when 8  => v_ia := to_unsigned(38, 17); v_ib := "00" & s_f6;
                    when 9  => v_ia := to_unsigned(55, 17); v_ib := '0' & s_cf;
                    when 10 => v_ia := to_unsigned(378, 17); v_ib := "00" & s_f6;
                    when 11 => v_ia := resize(unsigned(registers_in(1)(9 downto 3)), 17); v_ib := "0000" & s_fstep;
                    when 12 => v_ia := resize(s_m, 17); v_ib := to_unsigned(C_CK(to_integer(s_lk)), 8);
                    when 13 => v_ia := resize(s_mk, 17); v_ib := to_unsigned(80, 8);
                    when 14 => v_ia := s_mlk; v_ib := to_unsigned(80, 8);
                    when 15 => v_ia := s_mlk; if s_sd = '1' then v_ib := to_unsigned(48, 8); else v_ib := to_unsigned(45, 8); end if;
                    when others => null;
                end case;
                if s_sp = 0 then
                    m_a  <= resize(v_ia, 25);
                    m_b  <= v_ib;
                    m_p  <= (others => '0');
                    m_n  <= (others => '0');
                    s_sp <= "01";
                    -- alongside: what needs no product
                    s_m1  <= to_unsigned(64, 7) - s_m;
                    s_cu0 <= resize(s_m & "00", 9) + resize(s_m, 9);
                    v_w   := resize(s_f6 & "0", 13) + resize(s_f6, 13);
                    s_gcc <= to_unsigned(64, 7) - resize(v_w(7 downto 2), 7);
                    if s_sd = '1' then
                        s_stepx <= s_zs & '0';
                    elsif s_hd7 = '1' then
                        s_stepx <= resize(s_zs, 9) + resize(s_zs(7 downto 1), 9);
                    else
                        s_stepx <= resize(s_zs, 9);
                    end if;
                    s_k15 <= resize(s_stepx & "0000", 13) - resize(s_stepx, 13);
                elsif s_sp = 1 then
                    if m_b(0) = '1' then
                        m_p <= m_p + m_a;
                    end if;
                    m_a <= shift_left(m_a, 1);
                    m_b <= shift_right(m_b, 1);
                    m_n <= m_n + 1;
                    if m_n = 7 then
                        s_sp <= "10";
                    end if;
                else
                    s_sp <= "00";
                    s_st <= s_st + 1;
                    case to_integer(s_st) is
                        when 2  => s_stepy <= m_p(18 downto 6);
                        when 3  =>
                            if s_sd = '1' then
                                s_x0 <= to_unsigned(207872, 19) - m_p(18 downto 0);
                            else
                                s_x0 <= to_unsigned(192512, 19) - m_p(18 downto 0);
                            end if;
                        when 4  => s_y0 <= to_unsigned(662528, 21) - m_p(20 downto 0);
                        when 5  => s_cv0 <= m_p(13 downto 6);
                        when 6  => s_cuinc <= m_p(22 downto 6);
                        when 7  => s_cvinc <= m_p(22 downto 6);
                        when 8  => s_cf <= to_unsigned(64, 7) - m_p(12 downto 6);
                        when 9  => s_gyq <= m_p(12 downto 6);
                        when 10 => s_liftq <= m_p(14 downto 6);
                        when 11 => s_tt <= s_tt + resize(m_p(10 downto 2), 24);
                        when 12 => s_mk <= m_p(10 downto 1);
                        when 13 =>
                            s_mlk <= m_p(16 downto 0);
                            s_lq  <= (others => '0');
                        when 14 => s_lmu <= m_p(22 downto 15);
                        when 15 =>
                            s_lwe <= '1';
                            s_lwa <= s_lk & s_lq;
                            s_lwd <= std_logic_vector(s_lmu) & std_logic_vector(m_p(22 downto 15));
                            if s_lq(0) = '1' then
                                v_ad := resize(s_mk & '0', 17);
                            else
                                v_ad := resize(s_mk, 17);
                            end if;
                            s_mlk <= s_mlk + v_ad;
                            s_lq  <= s_lq + 1;
                            if s_lq /= 31 then
                                s_st <= to_unsigned(14, 5);
                            elsif s_lk /= 3 then
                                s_lk <= s_lk + 1;
                                s_st <= to_unsigned(12, 5);
                            else
                                s_fset  <= '1';
                                s_ready <= '1';
                                s_st    <= (others => '0');
                            end if;
                        when others => null;
                    end case;
                end if;
            end if;
        end if;
    end process;

end architecture rainpane;
