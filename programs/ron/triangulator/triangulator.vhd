-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- This file is part of Videomancer Community Programs.
-- See LICENSE file in the repository root for full license text.
--
-- triangulator.vhd  (v0.2 — triangle pixelation)
--
-- v1.0.2 (2026-10-17): resolution scaling.  The cell lattice runs in virtual
-- 1080-line units, stepped per pixel / per field line from the video timing
-- ID (registers_in(8)): 1.0 at 1080p (identical to before), 1.5 at 720p, and
-- at SD 2.0 across (a 1440-wide 4:3 window) and 1080/486 per frame line, so
-- the triangles keep their size relative to the screen height and stay
-- equilateral on a 4:3 screen (they were 1.5x too big at 720p and 2:1 tall
-- at SD).  The row counter runs the integer part of each field line's step
-- as unit steps after the h edge; the sample line is the first line at/after
-- H - ceil(step) (the last line at 1080p).  Line widths are virtual, clamped
-- so no edge can fall between SD/720p samples (diagonal band >= 2; a
-- horizontal edge thinner than a field-line step is drawn as the row's first
-- line).
--
-- A pixelation effect that tiles the screen with a triangular lattice instead of
-- square blocks.  Each cell is Wc wide x H = Wc*7/4 tall (~equilateral; the edge
-- slope is lx*7/4 ~= lx*sqrt(3), giving a ~59.4-degree apex) and is split by ONE
-- diagonal into two triangles; the diagonal orientation alternates per cell COLUMN
-- AND per ROW (half-offset lattice) so the two triangles of adjacent columns merge
-- into the visual upright (▲) and inverted (▽) triangles, which alternate ▲▽▲▽
-- across every row and meet flat-base-to-flat-base between rows.  Each triangle is
-- flat-filled with a colour sampled from the incoming live video: an average along
-- the line just above its cell row (the last line of the row above), centred on the
-- triangle's axis and as long as the largest power of two that fits the cell
-- (8..64 px at 1080p), held down the row, so any cell size works, NO divide.
--
-- The lattice is anchored at the middle of the screen: a cell corner and a row edge
-- always meet there, so P12 zooms evenly outwards.  p_anchor finds, once per field,
-- where the left and the top edge fall inside a cell.
--
-- The cell decomposition uses the mondrian continuous-scale counters (advance as
-- the raster scans), so P12 gives a VERY smooth 8..256 px size with no divide and
-- no power-of-2 quantisation.  The equilateral edge test is lx*7/4 vs ly (shift-add),
-- so there is no per-pixel multiply in the geometry path.
--
-- Detail Split (S11): a lattice of half-size triangles shares every edge with the
-- big one, so four small triangles fill a big one exactly.  Its geometry runs in
-- half units with the big cell's own numbers (a half cell is Wc x H half units).
-- Every line, a short average is taken on each small triangle's axis; the lowest
-- and highest of them inside a big triangle give its detail.  A triangle whose
-- range is far over a threshold (which grows with the size) splits in the next
-- field, a borderline one after it has stayed over it for some fields; it closes
-- when the range has stayed clearly lower for some fields.  So camera grain neither
-- makes the pattern flicker nor opens triangles one by one.
-- The split state is kept per triangle for the whole screen, counted from the
-- centre, so it stays with its triangle while P12 zooms.
--
-- Controls:
--   K1 Grid Colour    (black / white / red / orange / yellow / green / blue / violet)
--   K2 Contrast       (fill contrast around mid; 50% = unity)
--   K3 Luma Level     (S8 off: darker triangles lifted to it; S8 on: hidden below it)
--   K4 Colorize Mode  (Original / Duotone / Posterize / Hue Spin)
--   K5 Colorize Param (Original: saturation, 50% = unity | Duotone: colour pair |
--                      Posterize: palette shift, top = grey | Hue Spin: 20..340 deg)
--   K6 Line Width     (1..4 px)
--   S7 Grid Lines     (triangle edges on/off, normal mode)
--   S8 Luma Gate      (show only triangles at or above K3)
--   S9 Fill Mode      (Flat = one colour per ▲/▽ | Faceted = its right half darker)
--   S10 Wireframe     (edges only, no fill)
--   S11 Detail Split  (triangles with detail under them break into four)
--   P12 Triangle Size (smooth 8..256 px)
--
-- Luma Gate / Wireframe matrix:
--   Gate on,  WF off -> only lit triangles: fill + their own grid lines, else black
--   Gate on,  WF on  -> only lit triangles' grid lines (K1), no fill, else black
--   Gate off, WF on  -> full mesh, every edge coloured by the LIVE incoming video
--   Gate off, WF off -> normal fill (+ optional K1 grid)
-- Gating is per-triangle (own luma) so only COMPLETE lit triangles draw.
--
-- Fixed colours are stored with U/V (Cb/Cr) SWAPPED to match the Videomancer
-- hardware output convention (stored U = Cr, stored V = Cb).  The grid palette is
-- the scope-verified ROYGBIV table.
--
-- Author: czartroniks

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.all;
use work.core_pkg.all;
use work.video_stream_pkg.all;
use work.video_timing_pkg.all;

architecture triangulator of program_top is
    -- data_in -> data_out latency is 12 clocks, already a multiple of 4 as the
    -- SDK requires; must match processing_delay_clks in the TOML.
    constant C_PROCESSING_DELAY_CLKS : natural := 12;

    constant LATENCY  : natural := 11;
    constant C_MAXCOL : natural := 256;                       -- max cell columns (small triangles)

    constant C_MID   : unsigned(9 downto 0) := to_unsigned(512, 10);
    constant C_BLACK : unsigned(9 downto 0) := to_unsigned( 64, 10);

    --------------------------------------------------------------------------
    -- Colorize tables (U/V stored swapped: stored U = Cr, stored V = Cb).
    --------------------------------------------------------------------------
    -- Posterize: 8-entry rainbow indexed by luma zone (top 3 bits).
    type t_pal8 is array(0 to 7) of unsigned(9 downto 0);
    constant RNB_Y : t_pal8 := (
        to_unsigned(320,10), to_unsigned(460,10), to_unsigned(720,10), to_unsigned(560,10),
        to_unsigned(650,10), to_unsigned(300,10), to_unsigned(360,10), to_unsigned(900,10));
    constant RNB_U : t_pal8 := (   -- = Cr
        to_unsigned(850,10), to_unsigned(740,10), to_unsigned(620,10), to_unsigned(340,10),
        to_unsigned(290,10), to_unsigned(410,10), to_unsigned(620,10), to_unsigned(512,10));
    constant RNB_V : t_pal8 := (   -- = Cb
        to_unsigned(410,10), to_unsigned(360,10), to_unsigned(170,10), to_unsigned(300,10),
        to_unsigned(560,10), to_unsigned(760,10), to_unsigned(760,10), to_unsigned(512,10));

    -- Posterize: 8-step grey ramp.
    constant GRY_Y : t_pal8 := (
        to_unsigned( 64,10), to_unsigned(180,10), to_unsigned(300,10), to_unsigned(430,10),
        to_unsigned(560,10), to_unsigned(690,10), to_unsigned(820,10), to_unsigned(950,10));

    -- Grid-line colour (K1): black, white, then the scope-verified R O Y G B V.
    constant GRID_Y : t_pal8 := (
        to_unsigned( 64,10), to_unsigned(940,10), to_unsigned(328,10), to_unsigned(584,10),
        to_unsigned(840,10), to_unsigned(580,10), to_unsigned(164,10), to_unsigned(349,10));
    constant GRID_U : t_pal8 := (   -- = Cr
        to_unsigned(512,10), to_unsigned(512,10), to_unsigned(960,10), to_unsigned(772,10),
        to_unsigned(584,10), to_unsigned(136,10), to_unsigned(440,10), to_unsigned(756,10));
    constant GRID_V : t_pal8 := (   -- = Cb
        to_unsigned(512,10), to_unsigned(512,10), to_unsigned(360,10), to_unsigned(212,10),
        to_unsigned( 64,10), to_unsigned(216,10), to_unsigned(960,10), to_unsigned(852,10));

    -- Duotone: 4 shadow->highlight pairs.
    type t_duo4 is array(0 to 3) of unsigned(9 downto 0);
    constant DUO_LO_Y : t_duo4 := (to_unsigned( 80,10), to_unsigned(120,10), to_unsigned(120,10), to_unsigned(200,10));
    constant DUO_LO_U : t_duo4 := (to_unsigned(470,10), to_unsigned(470,10), to_unsigned(650,10), to_unsigned(360,10));
    constant DUO_LO_V : t_duo4 := (to_unsigned(590,10), to_unsigned(720,10), to_unsigned(680,10), to_unsigned(320,10));
    constant DUO_HI_Y : t_duo4 := (to_unsigned(900,10), to_unsigned(950,10), to_unsigned(820,10), to_unsigned(850,10));
    constant DUO_HI_U : t_duo4 := (to_unsigned(590,10), to_unsigned(512,10), to_unsigned(600,10), to_unsigned(680,10));
    constant DUO_HI_V : t_duo4 := (to_unsigned(430,10), to_unsigned(512,10), to_unsigned(180,10), to_unsigned(560,10));

    -- Hue Spin: chroma rotation as a 3-multiply complex product (u + iv)(c + is):
    --   k1 = c*(u+v), k2 = (s-c)*u, k3 = (c+s)*v;  u' = k1 - k3, v' = k1 + k2.
    -- 64 angles over 20..340 deg (never the identity), coefficients x256.
    type t_hue64 is array(0 to 63) of signed(10 downto 0);
    constant HUE_C : t_hue64 := (
        to_signed(  241,11), to_signed(  232,11), to_signed(  221,11), to_signed(  209,11), to_signed(  195,11), to_signed(  180,11), to_signed(  163,11), to_signed(  145,11),
        to_signed(  126,11), to_signed(  105,11), to_signed(   84,11), to_signed(   62,11), to_signed(   40,11), to_signed(   18,11), to_signed(   -5,11), to_signed(  -28,11),
        to_signed(  -50,11), to_signed(  -72,11), to_signed(  -94,11), to_signed( -114,11), to_signed( -134,11), to_signed( -153,11), to_signed( -170,11), to_signed( -187,11),
        to_signed( -201,11), to_signed( -215,11), to_signed( -226,11), to_signed( -236,11), to_signed( -244,11), to_signed( -250,11), to_signed( -254,11), to_signed( -256,11),
        to_signed( -256,11), to_signed( -254,11), to_signed( -250,11), to_signed( -244,11), to_signed( -236,11), to_signed( -226,11), to_signed( -215,11), to_signed( -201,11),
        to_signed( -187,11), to_signed( -170,11), to_signed( -153,11), to_signed( -134,11), to_signed( -114,11), to_signed(  -94,11), to_signed(  -72,11), to_signed(  -50,11),
        to_signed(  -28,11), to_signed(   -5,11), to_signed(   18,11), to_signed(   40,11), to_signed(   62,11), to_signed(   84,11), to_signed(  105,11), to_signed(  126,11),
        to_signed(  145,11), to_signed(  163,11), to_signed(  180,11), to_signed(  195,11), to_signed(  209,11), to_signed(  221,11), to_signed(  232,11), to_signed(  241,11));
    constant HUE_SMC : t_hue64 := (   -- (sin - cos) x256
        to_signed( -153,11), to_signed( -123,11), to_signed(  -93,11), to_signed(  -61,11), to_signed(  -30,11), to_signed(    3,11), to_signed(   35,11), to_signed(   66,11),
        to_signed(   98,11), to_signed(  128,11), to_signed(  158,11), to_signed(  186,11), to_signed(  213,11), to_signed(  238,11), to_signed(  261,11), to_signed(  282,11),
        to_signed(  301,11), to_signed(  318,11), to_signed(  332,11), to_signed(  343,11), to_signed(  352,11), to_signed(  358,11), to_signed(  361,11), to_signed(  362,11),
        to_signed(  359,11), to_signed(  354,11), to_signed(  346,11), to_signed(  335,11), to_signed(  322,11), to_signed(  306,11), to_signed(  288,11), to_signed(  267,11),
        to_signed(  244,11), to_signed(  220,11), to_signed(  193,11), to_signed(  166,11), to_signed(  136,11), to_signed(  106,11), to_signed(   75,11), to_signed(   44,11),
        to_signed(   12,11), to_signed(  -21,11), to_signed(  -52,11), to_signed(  -84,11), to_signed( -115,11), to_signed( -145,11), to_signed( -174,11), to_signed( -201,11),
        to_signed( -227,11), to_signed( -251,11), to_signed( -273,11), to_signed( -293,11), to_signed( -311,11), to_signed( -326,11), to_signed( -339,11), to_signed( -349,11),
        to_signed( -356,11), to_signed( -360,11), to_signed( -362,11), to_signed( -361,11), to_signed( -357,11), to_signed( -350,11), to_signed( -340,11), to_signed( -328,11));
    constant HUE_SPC : t_hue64 := (   -- (cos + sin) x256
        to_signed(  328,11), to_signed(  340,11), to_signed(  350,11), to_signed(  357,11), to_signed(  361,11), to_signed(  362,11), to_signed(  360,11), to_signed(  356,11),
        to_signed(  349,11), to_signed(  339,11), to_signed(  326,11), to_signed(  311,11), to_signed(  293,11), to_signed(  273,11), to_signed(  251,11), to_signed(  227,11),
        to_signed(  201,11), to_signed(  174,11), to_signed(  145,11), to_signed(  115,11), to_signed(   84,11), to_signed(   52,11), to_signed(   21,11), to_signed(  -12,11),
        to_signed(  -44,11), to_signed(  -75,11), to_signed( -106,11), to_signed( -136,11), to_signed( -166,11), to_signed( -193,11), to_signed( -220,11), to_signed( -244,11),
        to_signed( -267,11), to_signed( -288,11), to_signed( -306,11), to_signed( -322,11), to_signed( -335,11), to_signed( -346,11), to_signed( -354,11), to_signed( -359,11),
        to_signed( -362,11), to_signed( -361,11), to_signed( -358,11), to_signed( -352,11), to_signed( -343,11), to_signed( -332,11), to_signed( -318,11), to_signed( -301,11),
        to_signed( -282,11), to_signed( -261,11), to_signed( -238,11), to_signed( -213,11), to_signed( -186,11), to_signed( -158,11), to_signed( -128,11), to_signed(  -98,11),
        to_signed(  -66,11), to_signed(  -35,11), to_signed(   -3,11), to_signed(   30,11), to_signed(   61,11), to_signed(   93,11), to_signed(  123,11), to_signed(  153,11));

    function clamp10(v : signed) return unsigned is
    begin
        if v < 0 then               return to_unsigned(0, 10);
        elsif v > 1023 then         return to_unsigned(1023, 10);
        else                        return unsigned(resize(v, 10));
        end if;
    end function;

    -- Pixel x 64 / window length (window = 64 >> sh).
    function f_scale(p : unsigned(9 downto 0); sh : unsigned(2 downto 0)) return unsigned is
    begin
        case to_integer(sh) is
            when 0      => return "000000" & p;
            when 1      => return "00000" & p & "0";
            when 2      => return "0000" & p & "00";
            when 3      => return "000" & p & "000";
            when others => return "00" & p & "0000";
        end case;
    end function;

    -- Faceted: a quarter of (luma - 64) taken off (nothing below black).
    function f_shade(y : unsigned(9 downto 0)) return unsigned is
        variable q : unsigned(9 downto 0);
    begin
        q := (others => '0');
        if y(9 downto 6) /= 0 then
            q(7 downto 4) := y(9 downto 6) - 1;
            q(3 downto 0) := y(5 downto 2);
        end if;
        return y - q;
    end function;

    --------------------------------------------------------------------------
    -- Resolution scaling: per-mode steps from the video timing ID
    -- (registers_in(8)); 1.0 at 1080p, so 1080p is unchanged.
    --------------------------------------------------------------------------
    -- x step in half virtual units per pixel: 1080 2 (1.0), 720p 3 (1.5),
    -- SD 4 (2.0: 720 px span 1440 units, a 4:3 window of the 1080 canvas).
    function f_vstep_x(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(4, 3);
            when 5 | 6 | 14     => return to_unsigned(3, 3);
            when others         => return to_unsigned(2, 3);
        end case;
    end function;
    -- y step in Q4.8 virtual units per FIELD line (1080 / active lines,
    -- doubled for interlaced modes).
    function f_vstep_y(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(1138, 12);  -- 480i: 2 x 1080/486
            when 4          => return to_unsigned(576, 12);   -- 480p: 1080/480
            when 8          => return to_unsigned(960, 12);   -- 576i: 2 x 1080/576
            when 12         => return to_unsigned(480, 12);   -- 576p: 1080/576
            when 5 | 6 | 14 => return to_unsigned(384, 12);   -- 720p: 1.5
            when 1 | 2 | 10 => return to_unsigned(512, 12);   -- 1080i: 2.0
            when others     => return to_unsigned(256, 12);   -- 1080p: 1.0
        end case;
    end function;

    --------------------------------------------------------------------------
    -- Position (continuous-scale cell counters: advance as the raster scans ->
    -- arbitrary cell sizes with no divide/multiply).
    --------------------------------------------------------------------------
    signal prev_hsync_n : std_logic := '1';
    signal prev_vsync_n : std_logic := '1';

    -- Resolution scaling (v1.0.2): the lattice runs in virtual 1080-line
    -- units.  x: a Q.1 accumulator (half units; step 2/3/4 = 1.0/1.5/2.0 per
    -- pixel), cellx_la(12 downto 1) is the old integer lx.  y: celly_loc still
    -- counts whole virtual lines, but each field line advances it by the
    -- integer part of a Q4.8 accumulator (1 at 1080p, 1-2 at 720p, 4-5 at
    -- 480i), one unit step per clock after the h edge.
    signal s_xs     : unsigned(2 downto 0)  := to_unsigned(2, 3);
    signal s_ys     : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal cellx_la : unsigned(12 downto 0) := (others => '0');   -- lx within cell, Q.1
    signal x_ws     : std_logic := '0';                           -- this cell's window started
    signal wcnt     : unsigned(5 downto 0) := (others => '0');    -- window pixels still due
    signal cy_frac  : unsigned(7 downto 0) := (others => '0');
    signal cy_left  : unsigned(2 downto 0) := (others => '0');    -- unit steps still due
    signal cy_blw   : std_logic := '1';                           -- previous line short of H - k
    signal cy_rf    : std_logic := '0';                           -- a row started on this line
    signal cellx_idx  : unsigned(7 downto 0)  := (others => '0');   -- cell column index (1 = right of the centre)
    signal celly_loc  : unsigned(11 downto 0) := (others => '0');   -- ly within cell
    signal celly_row  : unsigned(6 downto 0)  := (others => '0');   -- cell row (0 = below the centre)
    signal celly_par  : std_logic;                                  -- its parity (half-offset + bank)
    signal celly_last : std_logic := '0';                           -- on the last line of a cell row
    signal frame_act  : std_logic := '0';                           -- seen active video this frame
    signal line0      : std_logic := '0';                           -- frame's first active line (pending from vsync)

    -- Half-size lattice (Detail Split), in half units: a half cell is Wc wide and
    -- H tall.  subx / subx_h run beside cellx_la; the row side is derived per line.
    signal subx     : unsigned(8 downto 0) := (others => '0');    -- x within the half cell
    signal subx_h   : std_logic := '0';                           -- right half of the cell
    signal suby_d   : signed(13 downto 0) := (others => '0');     -- 2 ly - H
    signal suby     : unsigned(9 downto 0) := (others => '0');    -- y within the half row
    signal suby_h   : std_logic := '0';                           -- lower half of the row
    signal suby_hp  : std_logic := '0';                           -- the previous line was in the lower half
    signal mid_ge   : std_logic := '0';                           -- line at/after H/2 - k
    signal mid_gep  : std_logic := '0';                           -- the previous line too
    signal mid_last : std_logic := '0';                           -- sample line of the lower half row
    signal mid_first : std_logic := '0';                          -- first line of the lower half row
    signal sx_ws    : std_logic := '0';                           -- this half cell's window started
    signal swcnt    : unsigned(4 downto 0) := (others => '0');    -- its pixels still due
    signal ws_idx   : unsigned(8 downto 0) := (others => '0');    -- half cell where the window began

    --------------------------------------------------------------------------
    -- Next-frame parameters, computed free-running (one small op per stage, so
    -- the vsync latch is a plain register copy and no SPI read sits in its cone).
    --------------------------------------------------------------------------
    signal k_held  : unsigned(9 downto 0)  := to_unsigned(160, 10); -- P12 after hysteresis
    signal n_csz   : unsigned(11 downto 0) := to_unsigned(47, 12);  -- cell width Wc
    signal n_wlim  : unsigned(12 downto 0) := to_unsigned(92, 13);  -- 2Wc - x step (wrap)
    signal n_cshmk : unsigned(11 downto 0) := to_unsigned(81, 12);  -- H - ceil(y step)
    signal n_k     : unsigned(3 downto 0)  := to_unsigned(1, 4);    -- ceil(y step)
    signal n_wlog  : unsigned(1 downto 0)  := (others => '0');      -- window 8/16/32/64 px (half at 720p/SD)
    signal n_whalf : unsigned(6 downto 0)  := to_unsigned(8, 7);    -- half the window's span, half units
    signal n_lw2   : unsigned(11 downto 0) := to_unsigned(1, 12);   -- line widths after the
    signal n_wt2   : unsigned(11 downto 0) := to_unsigned(1, 12);   -- per-mode visibility clamps
    signal n_wb2   : unsigned(11 downto 0) := to_unsigned(0, 12);
    signal n_hf    : std_logic := '0';
    signal n_csh   : unsigned(11 downto 0) := to_unsigned(82, 12);  -- row height H = Wc*7/4
    signal n_cshm1 : unsigned(11 downto 0) := to_unsigned(81, 12);
    signal n_wst   : unsigned(12 downto 0) := to_unsigned(38, 13);  -- sample window start (half units)
    signal n_line_w  : unsigned(11 downto 0) := to_unsigned(1, 12);
    signal n_line_wt : unsigned(11 downto 0) := to_unsigned(1, 12);
    signal n_line_wb : unsigned(11 downto 0) := to_unsigned(0, 12);
    signal n_swlim : unsigned(8 downto 0) := to_unsigned(45, 9);    -- Wc - x step (half cell wrap)
    signal n_swst  : unsigned(8 downto 0) := to_unsigned(43, 9);    -- half cell's sample window start
    signal n_hm2k  : unsigned(11 downto 0) := to_unsigned(80, 12);  -- H - 2 ceil(y step)
    signal n_lwin  : unsigned(3 downto 0) := to_unsigned(2, 4);     -- inner line half band, half units
    signal n_mid2  : std_logic := '0';                              -- inner horizontals take two lines
    signal n_ton   : unsigned(7 downto 0) := to_unsigned(40, 8);    -- split above this range (luma / 4)
    signal n_toff  : unsigned(7 downto 0) := to_unsigned(30, 8);    -- close below this one
    signal n_tst   : unsigned(7 downto 0) := to_unsigned(60, 8);    -- split at once above this one

    -- per-frame latched geometry / switches (copied at vsync)
    signal s_wlim    : unsigned(12 downto 0) := to_unsigned(92, 13);
    signal s_csz_hmk : unsigned(11 downto 0) := to_unsigned(81, 12);
    signal s_hforce  : std_logic := '0';                             -- horiz edge = row's first line
    signal s_csz     : unsigned(11 downto 0) := to_unsigned(47, 12); -- cell width Wc
    signal s_wsh     : unsigned(2 downto 0)  := (others => '0');     -- window = 64 >> s_wsh real px
    signal s_wm1     : unsigned(5 downto 0)  := (others => '1');     -- window - 1
    signal s_csz_h   : unsigned(11 downto 0) := to_unsigned(82, 12);
    signal s_csz_hm1 : unsigned(11 downto 0) := to_unsigned(81, 12);
    signal s_wst     : unsigned(12 downto 0) := to_unsigned(38, 13);
    signal s_line_w  : unsigned(11 downto 0) := to_unsigned(1, 12);  -- grid line width
    signal s_line_wt : unsigned(11 downto 0) := to_unsigned(1, 12);  -- horiz band, top of row
    signal s_line_wb : unsigned(11 downto 0) := to_unsigned(0, 12);  -- horiz band, bottom of row
    signal s_grid   : std_logic := '1';
    signal s_gate   : std_logic := '0';                            -- S8 luma gate
    signal s_fill   : std_logic := '0';                            -- 0 faceted (right half darker), 1 flat
    signal s_wire   : std_logic := '0';                            -- S10: grid only, no fill
    signal s_split  : std_logic := '0';                            -- S11 Detail Split
    signal s_swlim  : unsigned(8 downto 0) := to_unsigned(45, 9);
    signal s_swst   : unsigned(8 downto 0) := to_unsigned(43, 9);
    signal s_hm2k   : unsigned(11 downto 0) := to_unsigned(80, 12);
    signal s_lwin   : unsigned(3 downto 0) := to_unsigned(2, 4);
    signal s_mid2   : std_logic := '0';
    signal s_ton    : unsigned(7 downto 0) := to_unsigned(40, 8);
    signal s_toff   : unsigned(7 downto 0) := to_unsigned(30, 8);
    signal s_tst    : unsigned(7 downto 0) := to_unsigned(60, 8);
    signal s_fine   : std_logic := '0';                            -- Wc < 16: one state bit per triangle
    signal s_fine_d : std_logic := '0';
    signal s_fresh  : std_logic := '0';                            -- s_fine just changed: old states are void
    signal s_nopen, s_nclose : unsigned(2 downto 0) := (others => '1'); -- fields in a row to split / to close, less one

    -- colour parameters (free-running; a mid-frame change is invisible)
    signal a_cmode : unsigned(1 downto 0) := (others => '0');
    signal a_dlo_y, a_dlo_u, a_dlo_v : unsigned(9 downto 0) := C_MID;
    signal a_dhi_y, a_dhi_u, a_dhi_v : unsigned(9 downto 0) := C_MID;
    signal a_hc, a_hsm, a_hsp        : signed(10 downto 0) := (others => '0');
    signal a_sat   : unsigned(8 downto 0) := to_unsigned(256, 9);
    signal a_prot  : unsigned(2 downto 0) := (others => '0');
    signal a_k3a, a_k3q : unsigned(9 downto 0) := (others => '0');
    signal a_k3z   : std_logic := '1';
    signal a_gate  : std_logic := '0';
    signal b_lev   : unsigned(9 downto 0) := to_unsigned(64, 10);

    signal s_lgain   : unsigned(7 downto 0) := to_unsigned(128, 8); -- contrast (128 = unity)
    signal s_floor   : unsigned(9 downto 0) := (others => '0');     -- K3 lift (gate off)
    signal s_floor_sh : unsigned(9 downto 0) := (others => '0');    -- the same, a quarter darker
    signal k6_live   : std_logic := '0';                            -- K6 has sent a knob position
    signal s_gate_th : unsigned(9 downto 0) := (others => '0');     -- K3 threshold (gate on)
    signal s_cmode   : unsigned(1 downto 0) := (others => '0');     -- colorize mode
    signal s_a1, s_a2, s_a3 : signed(10 downto 0) := (others => '0'); -- per-mode multiplier coefficients
    signal s_by, s_bu, s_bv : unsigned(9 downto 0) := (others => '0'); -- per-mode output bias
    signal s_prot    : unsigned(2 downto 0) := (others => '0');     -- posterize palette shift
    signal s_pgrey   : std_logic := '0';                            -- posterize grey ramp
    signal s_gy, s_gu, s_gv : unsigned(9 downto 0) := C_MID;        -- grid colour (K1)

    --------------------------------------------------------------------------
    -- Anchor: where the left / top screen edge falls inside a cell, so that the
    -- screen centre is always a cell corner on a row edge.
    --------------------------------------------------------------------------
    signal an_go   : std_logic := '0';                            -- new geometry latched
    signal an_x    : std_logic := '0';                            -- working on x / on y
    signal an_run  : std_logic := '0';
    signal an_acc  : signed(12 downto 0) := (others => '0');
    signal an_cnt  : unsigned(7 downto 0) := (others => '0');     -- cells counted back from the centre
    signal an_xo   : unsigned(12 downto 0) := (others => '0');    -- left edge inside its cell, Q.1
    signal an_xcol : unsigned(7 downto 0) := (others => '0');     -- the first column
    signal an_yo   : unsigned(11 downto 0) := (others => '0');    -- top edge inside its row
    signal an_yrow : unsigned(6 downto 0) := (others => '0');     -- the top row
    signal an_cut  : std_logic := '0';                            -- first column's window starts off screen
    signal an_c0, an_c1, an_cg : unsigned(7 downto 0) := (others => '0'); -- left edge's columns, first whole one
    signal an_sd   : signed(13 downto 0) := (others => '0');
    signal an_so   : unsigned(8 downto 0) := (others => '0');     -- left edge inside its half cell
    signal an_sh   : std_logic := '0';                            -- ... which is the right half of the cell
    signal an_scut : std_logic := '0';                            -- its window starts off screen
    signal an_sc0, an_sc1 : unsigned(8 downto 0) := (others => '0'); -- left edge's half columns

    --------------------------------------------------------------------------
    -- Sampling: average written into a row-parity bank.
    -- Each triangle's own window is centred on its axis (the cell's right edge)
    -- and written to the cell where it began.  Where a screen edge cuts that
    -- window, the triangle takes the first / last whole block of the line: a
    -- second accumulator averages back-to-back blocks of the same length.
    --------------------------------------------------------------------------
    type t_acc is array(0 to 2) of unsigned(15 downto 0);
    type t_avg is array(0 to 2) of unsigned(9 downto 0);
    signal i_px    : t_acc := (others => (others => '0'));        -- pixel, scaled so a full window ends at x64
    signal i_start, i_bstart, i_avid, i_avid2 : std_logic := '0';
    signal acc, bacc : t_acc := (others => (others => '0'));      -- window / block sums
    signal blk     : t_avg := (others => C_MID);                  -- last whole block's average
    signal bcnt    : unsigned(5 downto 0) := (others => '0');     -- pixel in the block
    signal b_end   : std_logic_vector(1 downto 0) := (others => '0');
    signal b_lead  : std_logic := '0';                            -- the line's first block is not done yet
    signal w_idx   : unsigned(7 downto 0) := (others => '0');     -- cell where the window began
    signal w_end   : std_logic := '0';
    signal w_pend  : std_logic_vector(1 downto 0) := (others => '0'); -- window write due (bit 1: other bank)
    signal w_paddr : unsigned(8 downto 0) := (others => '0');
    signal e_act   : std_logic := '0';                            -- edge writes under way
    signal e_n     : unsigned(1 downto 0) := (others => '0');     -- bit 0 column, bit 1 other bank
    signal e_bank  : std_logic := '0';
    signal e_c0, e_c1 : unsigned(7 downto 0) := (others => '0');  -- the two columns
    -- The same for the half-size lattice: windows half as long (sums end at x32),
    -- cut windows take the big lattice's edge block.
    type t_sacc is array(0 to 2) of unsigned(14 downto 0);
    signal sacc    : t_sacc := (others => (others => '0'));
    signal i_sstart : std_logic := '0';
    signal sw_end  : std_logic := '0';
    signal sw_pend : std_logic_vector(1 downto 0) := (others => '0');
    signal sw_paddr : unsigned(9 downto 0) := (others => '0');
    signal f_act   : std_logic := '0';                            -- half-size edge writes under way
    signal f_n     : unsigned(1 downto 0) := (others => '0');
    signal f_bank  : std_logic := '0';
    signal f_c0, f_c1 : unsigned(8 downto 0) := (others => '0');

    --------------------------------------------------------------------------
    -- Detail measure (S11): lowest / highest short average inside each big
    -- triangle of the current row, one word per column.  A row's first line
    -- reads the finished pair of the row above, then starts the new one.
    --------------------------------------------------------------------------
    type t_mm is array(0 to 255) of std_logic_vector(15 downto 0);
    signal mm      : t_mm := (others => (others => '0'));
    signal mm_rd   : std_logic_vector(15 downto 0) := (others => '0');
    signal mm_we   : std_logic := '0';
    signal mm_wa   : unsigned(7 downto 0) := (others => '0');
    signal mm_wd   : std_logic_vector(15 downto 0) := (others => '0');
    signal ln_act  : std_logic := '0';                            -- this line had active video
    signal m_row   : unsigned(6 downto 0) := (others => '0');     -- row of the previous active line
    signal m_busy  : unsigned(1 downto 0) := (others => '0');     -- a new sample every 4 clocks at most
    signal m_go    : std_logic_vector(4 downto 0) := (others => '0');
    signal m_c     : unsigned(7 downto 0) := (others => '0');     -- the sample's triangle
    signal m_fst   : std_logic := '0';                            -- on a row's first line
    signal m_v, m_mn, m_mx, m_rng : unsigned(7 downto 0) := (others => '0');
    signal m_on, m_off, m_str : std_logic := '0';                 -- range reaches the split / the close / the at-once level
    signal m_st    : std_logic_vector(3 downto 0) := (others => '0');
    signal m_sel   : unsigned(1 downto 0) := (others => '0');
    signal m_turn  : std_logic := '0';
    signal m_fld   : unsigned(3 downto 0) := (others => '0');     -- field counter

    -- Split state of every triangle on the screen, from the centre: 64 rows x 128
    -- columns x 4 bits = split flag and the fields in a row that asked for the
    -- other state.  Below Wc = 16 there are up to four times as many triangles: one
    -- bit each, the quarter of the lattice picks the bit; such a triangle has its
    -- turn to change in one field out of 16 only (or splits at once).
    type t_st is array(0 to 8191) of std_logic_vector(3 downto 0);
    signal st      : t_st := (others => (others => '0'));
    signal st_rd   : std_logic_vector(3 downto 0) := (others => '0');
    signal st_ra, st_wa : unsigned(12 downto 0) := (others => '0');
    signal st_rs, st_rs2 : unsigned(1 downto 0) := (others => '0');
    signal st_we   : std_logic := '0';
    signal st_wd   : std_logic_vector(3 downto 0) := (others => '0');
    signal r_look  : unsigned(6 downto 0) := (others => '0');     -- the row being sampled
    signal lp_pre  : std_logic_vector(1 downto 0) := (others => '0');
    signal last_fl : std_logic := '0';                            -- last flag looked up (edge columns take it)

    --------------------------------------------------------------------------
    -- Cell colour buffer: 2 banks (row parity) x 256 columns, Y/U/V packed and
    -- padded to 32 bits, 1W1R.  A row reads the bank written on the last line of
    -- the row above, so reads never hit the address being written — except on the
    -- frame's first line (the top row samples there), which is drawn black.  Hence
    -- no_rw_check: no read-before-write emulation logic.
    --------------------------------------------------------------------------
    type t_cbuf is array(0 to 2 * C_MAXCOL - 1) of std_logic_vector(31 downto 0);
    constant C_BUF_INIT : std_logic_vector(31 downto 0) :=
        "00" & std_logic_vector(C_MID) & std_logic_vector(C_MID) & std_logic_vector(C_MID);
    signal buf : t_cbuf := (others => C_BUF_INIT);
    attribute no_rw_check : boolean;
    attribute no_rw_check of buf : signal is true;
    -- Half-size colours: 2 banks (upper / lower half row) x 512 half columns.  The
    -- lower half row is sampled on the last line of the upper one, the upper on the
    -- last line of the row above.  Bit 30 of the big colour word = split flag.
    type t_sbuf is array(0 to 1023) of std_logic_vector(31 downto 0);
    signal sbuf : t_sbuf := (others => C_BUF_INIT);
    attribute no_rw_check of sbuf : signal is true;
    attribute no_rw_check of mm   : signal is true;
    attribute no_rw_check of st   : signal is true;
    signal s2_we    : std_logic := '0';
    signal s2_waddr : unsigned(9 downto 0) := (others => '0');
    signal s2_wdata : std_logic_vector(31 downto 0) := C_BUF_INIT;
    signal s2_raddr : unsigned(9 downto 0) := (others => '0');
    signal s2_rd    : std_logic_vector(31 downto 0) := (others => '0');
    signal s_we        : std_logic := '0';
    signal s_waddr     : unsigned(8 downto 0) := (others => '0');
    signal s_wdata     : std_logic_vector(31 downto 0) := C_BUF_INIT;
    signal s_buf_raddr : unsigned(8 downto 0) := (others => '0');
    signal s_rd        : std_logic_vector(31 downto 0) := (others => '0');

    -- geo0: pre-registered lx*7/4 (+ aligned ly/cx/parity) so p_comb's diagonal
    -- chain stays short enough to close HD timing (the *7/4 adds would otherwise
    -- sit in the same combinational cone as the diagonal subtract + grid compare).
    signal g0_lxs  : unsigned(10 downto 0) := (others => '0');  -- lx*7/4, <= 446
    signal g0_ly   : unsigned(11 downto 0) := (others => '0');
    signal g0_cx   : unsigned(7 downto 0)  := (others => '0');
    signal g0_even : std_logic := '0';                         -- '1' = "/" column
    signal g0_bank : std_logic := '0';                         -- buffer bank this row reads
    signal g0_top  : std_logic := '0';                         -- frame's first active line
    signal g0_rf   : std_logic := '0';                         -- a row started on this line
    signal g0_rl   : std_logic := '0';                         -- a row's last line (its sample line)

    -- the same for the half-size lattice
    signal h0_lxs  : unsigned(9 downto 0) := (others => '0');  -- subx*7/4
    signal h0_ly   : unsigned(9 downto 0) := (others => '0');
    signal h0_even : std_logic := '0';                         -- '1' = "/" half cell
    signal h0_own  : std_logic := '0';                         -- the big diagonal runs through this half cell
    signal h0_c, h0_cm1 : unsigned(8 downto 0) := (others => '0'); -- half column, the one left of it
    signal h0_bank : std_logic := '0';
    signal h0_mid  : std_logic := '0';                         -- line on the big triangles' mid height
    signal c_sgrid, c_sshade : std_logic := '0';
    signal s_sgrid, s_sshade : std_logic := '0';

    -- combinational geometry outputs
    signal c_raddr : unsigned(7 downto 0) := (others => '0');
    signal c_grid  : std_logic := '0';
    signal c_shade : std_logic := '0';                         -- Faceted: right half of a triangle

    --------------------------------------------------------------------------
    -- Sync / video alignment pipe
    --------------------------------------------------------------------------
    type t_pipe is array (natural range <>) of t_video_stream_yuv444_30b;
    signal pipe : t_pipe(0 to LATENCY - 1);

    --------------------------------------------------------------------------
    -- Pipeline registers
    --------------------------------------------------------------------------
    signal g_pipe    : std_logic_vector(0 to 8) := (others => '0'); -- grid flag
    signal top_pipe  : std_logic_vector(0 to 8) := (others => '0'); -- frame top line
    signal shade_pipe : std_logic_vector(0 to 3) := (others => '0'); -- Faceted right half
    signal s3_floor  : unsigned(9 downto 0) := (others => '0');     -- lift level for this half
    signal lown_pipe : std_logic_vector(0 to 6) := (others => '0'); -- own-triangle lit (gates fill + own edges)

    signal samp_y, samp_u, samp_v : unsigned(9 downto 0) := C_MID;          -- St1
    signal s2_lp                  : signed(20 downto 0) := (others => '0'); -- St2 luma product
    signal s2_cu, s2_cv           : signed(10 downto 0) := (others => '0'); -- St2 centred chroma
    signal s3_lm0                 : unsigned(9 downto 0) := (others => '0'); -- St3 contrast luma
    signal s3_cs                  : signed(11 downto 0) := (others => '0'); -- St3 cu + cv
    signal s3_cu, s3_cv           : signed(10 downto 0) := (others => '0');
    signal s3b_lm                 : unsigned(9 downto 0) := (others => '0'); -- St3b lifted luma
    signal s3b_b1, s3b_b2, s3b_b3 : signed(11 downto 0) := (others => '0'); -- St3b mult operands
    signal s4a_h1, s4a_h2, s4a_h3 : signed(16 downto 0) := (others => '0'); -- St4a A x B(11..6)
    signal s4a_l1, s4a_l2, s4a_l3 : signed(17 downto 0) := (others => '0'); -- St4a A x B(5..0)
    signal s4a_lm                 : unsigned(9 downto 0) := (others => '0');
    signal s4a_pidx               : unsigned(2 downto 0) := (others => '0');
    signal s4_p1, s4_p2, s4_p3    : signed(22 downto 0) := (others => '0'); -- St4b products
    signal s4_lm                  : unsigned(9 downto 0) := (others => '0');
    signal s4_pidx                : unsigned(2 downto 0) := (others => '0'); -- posterize index
    signal s5t_y, s5t_u, s5t_v    : signed(12 downto 0) := (others => '0'); -- St5 pre-bias
    signal s5_y, s5_u, s5_v       : unsigned(9 downto 0) := C_MID;          -- St5b colorized
    signal s6_y, s6_u, s6_v       : unsigned(9 downto 0) := C_MID;          -- St6 grid overlay
    signal s6_vid                 : std_logic := '0';                       -- St6: colour this edge from live video

    signal s_io    : t_video_stream_yuv444_30b;

    -- Split flag out of a triangle's state word.
    function f_flag(w : std_logic_vector(3 downto 0); q : unsigned(1 downto 0); fine, fresh : std_logic) return std_logic is
        variable v : std_logic;
    begin
        if fine = '1' then
            v := w(to_integer(q));
        else
            v := w(3);
        end if;
        return v and not fresh;
    end function;

begin

    celly_par <= celly_row(0);

    --------------------------------------------------------------------------
    -- Next-frame parameters (free-running pipeline from the SPI registers).
    --------------------------------------------------------------------------
    p_params : process(clk)
        variable v_dk  : signed(10 downto 0);
        variable v_x   : unsigned(11 downto 0);
        variable v_k3  : unsigned(9 downto 0);
        variable v_i2  : integer range 0 to 3;
        variable v_i6  : integer range 0 to 63;
        variable v_i3  : integer range 0 to 7;
        variable v_lw  : integer range 0 to 3;
    begin
        if rising_edge(clk) then
            -- P12 Triangle Size, with hysteresis: 1 px of cell width moves the k-th
            -- column from the centre by k px, so pot noise flipping one size step
            -- would shake the sides of the picture by up to ~120 px.
            v_dk := signed('0' & registers_in(7)) - signed('0' & k_held);
            if v_dk > 3 or v_dk < -3 then
                k_held <= unsigned(registers_in(7));
            end if;
            -- Wc = 8 + x - x/32 (x = 0..255) -> 8..256 px with no dead zone at the top.
            v_x   := resize(k_held(9 downto 2), 12);
            n_csz <= to_unsigned(8, 12) + v_x - shift_right(v_x, 5);
            -- Equilateral row height H = Wc*7/4 (~Wc*sqrt(3); apex ~59.4 deg).
            n_csh   <= n_csz + shift_right(n_csz, 1) + shift_right(n_csz, 2);
            n_cshm1 <= n_csh - 1;
            -- (virtual units) cell wrap threshold 2Wc - x step; sample-line
            -- threshold H - ceil(y step)
            n_wlim  <= (n_csz & '0') - s_xs;
            if s_ys(7 downto 0) /= 0 then
                n_k <= s_ys(11 downto 8) + 1;
            else
                n_k <= s_ys(11 downto 8);
            end if;
            n_cshmk <= n_csh - n_k;
            -- Sample window: the largest power of two that fits the cell, in REAL
            -- px: 8 / 16 / 32 / 64 at 1080p, half of that at 720p / SD (where the
            -- smallest cell is only 5.3 / 4 px wide).  Both triangles that read a
            -- cell have their axis on its RIGHT edge: the window is centred there.
            if    n_csz >= 64 then n_wlog <= "11";
            elsif n_csz >= 32 then n_wlog <= "10";
            elsif n_csz >= 16 then n_wlog <= "01";
            else                   n_wlog <= "00";
            end if;
            if s_xs = 3 then
                n_whalf <= shift_left(to_unsigned(6, 7), to_integer(n_wlog));
            else
                n_whalf <= shift_left(to_unsigned(8, 7), to_integer(n_wlog));
            end if;
            n_wst <= (n_csz & '0') - n_whalf;
            -- Half-size lattice: a half cell is Wc half units wide, its window half
            -- as long as the big one.
            n_swlim <= n_csz(8 downto 0) - s_xs;
            n_swst  <= n_csz(8 downto 0) - n_whalf(6 downto 1);
            n_hm2k  <= n_csh - (n_k & '0');
            -- Split where the luma range inside the triangle passes 96 + 2 Wc (at
            -- most 416): a larger one always holds more of the picture.  At once from
            -- 3/2 of it; close below 3/4.  Below Wc = 16 the averages are short and
            -- grainy and there is no counting (see st): 168, a wider gap.
            if n_csz < 16 then
                n_ton <= to_unsigned(42, 8);
            elsif n_csz >= 160 then
                n_ton <= to_unsigned(104, 8);
            else
                n_ton <= to_unsigned(24, 8) + n_csz(8 downto 1);
            end if;
            n_tst <= n_ton + n_ton(7 downto 1);
            if n_csz < 16 then
                n_toff <= to_unsigned(24, 8);
            else
                n_toff <= n_ton - n_ton(7 downto 2);
            end if;

            -- K6 Line Width (top 2 bits) -> 1/2/3/4 px.  Horizontal edges are
            -- shared base-to-base between cell rows, so each row draws only HALF
            -- the width (top band wt + bottom band wb of the two adjacent rows sum
            -- to W); the diagonal's [-W,W) band (2W units) is halved back to ~W px
            -- by its ~2.0 edge gradient, so both match at ~W px.
            -- At program load the firmware writes a labelled default as its label
            -- INDEX (0..3), not a knob position, so a raw value < 4 is the index
            -- until the knob (or a preset) has sent a position.
            if unsigned(registers_in(5)) >= 4 then
                k6_live <= '1';
            end if;
            if k6_live = '0' and unsigned(registers_in(5)) < 4 then
                v_lw := to_integer(unsigned(registers_in(5)(1 downto 0)));
            else
                v_lw := to_integer(unsigned(registers_in(5)(9 downto 8)));
            end if;
            case v_lw is
                when 0      => n_line_w  <= to_unsigned(1, 12);
                               n_line_wt <= to_unsigned(1, 12);
                               n_line_wb <= to_unsigned(0, 12);
                when 1      => n_line_w  <= to_unsigned(2, 12);
                               n_line_wt <= to_unsigned(1, 12);
                               n_line_wb <= to_unsigned(1, 12);
                when 2      => n_line_w  <= to_unsigned(3, 12);
                               n_line_wt <= to_unsigned(2, 12);
                               n_line_wb <= to_unsigned(1, 12);
                when others => n_line_w  <= to_unsigned(4, 12);
                               n_line_wt <= to_unsigned(2, 12);
                               n_line_wb <= to_unsigned(2, 12);
            end case;

            -- Line widths are virtual units, clamped so SD/720p sampling can't
            -- skip an edge: the diagonal band [-W, W) moves up to 4 per pixel
            -- at 720p/SD (W >= 2); the two horizontal bands of a shared edge
            -- (wt + wb) must span a whole field-line step, else the edge is
            -- drawn as the row's first line instead (exactly one line).
            -- Luma Gate on: a lit triangle draws only its own half of an edge, so
            -- each half must be whole on its own (below 1080p): the diagonal
            -- half-band at least one pixel step, and a horizontal edge as the
            -- first line of the row below it / the last line of the row above.
            if s_xs /= 2 and a_gate = '1' and n_line_w < s_xs then
                n_lw2 <= resize(s_xs, 12);
            elsif s_xs /= 2 and n_line_w < 2 then
                n_lw2 <= to_unsigned(2, 12);
            else
                n_lw2 <= n_line_w;
            end if;
            if n_line_wt + n_line_wb < n_k or (a_gate = '1' and n_k /= 1 and n_line_wb < n_k) then
                n_wt2 <= (others => '0');
                n_wb2 <= (others => '0');
                n_hf  <= '1';
            else
                n_wt2 <= n_line_wt;
                n_wb2 <= n_line_wb;
                n_hf  <= '0';
            end if;

            -- Lines inside a split triangle: about half as wide as its outline, with
            -- the same care for 720p / SD.  Diagonals [-W', W') in half units (one
            -- pixel moves 7/4 x step); the horizontal takes the lower half's first
            -- line, and the line above it when wide (or gated, below 1080p).
            if s_xs /= 2 and a_gate = '1' then
                n_lwin <= s_xs & '0';
            elsif n_line_w > s_xs then
                n_lwin <= n_line_w(3 downto 0);
            else
                n_lwin <= resize(s_xs, 4);
            end if;
            if n_k = 1 then
                if n_line_w >= 3 then n_mid2 <= '1'; else n_mid2 <= '0'; end if;
            else
                n_mid2 <= a_gate;
            end if;

            -- K2 Contrast, always on (512 -> gain 128 = unity).
            s_lgain <= unsigned(registers_in(1)(9 downto 2));

            -- K3 Luma Level = 64 + K3*11/16 (64..767); the bottom 8 counts are 0 so
            -- the knob's bottom is an exact no-op.  Gate off: lift darker fills to
            -- it.  Gate on: hide triangles below it.
            v_k3  := unsigned(registers_in(2));
            a_k3a <= shift_right(v_k3, 1) + shift_right(v_k3, 3);
            a_k3q <= shift_right(v_k3, 4);
            if v_k3(9 downto 3) = 0 then a_k3z <= '1'; else a_k3z <= '0'; end if;
            a_gate <= registers_in(6)(1);
            b_lev  <= to_unsigned(64, 10) + a_k3a + a_k3q;
            if a_k3z = '1' then
                s_gate_th <= (others => '0');
                s_floor   <= (others => '0');
            else
                s_gate_th <= b_lev;
                if a_gate = '1' then s_floor <= (others => '0'); else s_floor <= b_lev; end if;
            end if;
            s_floor_sh <= f_shade(s_floor);

            -- K4 mode + K5 parameter -> per-mode multiplier coefficients and bias.
            v_i2 := to_integer(unsigned(registers_in(4)(9 downto 8)));
            v_i6 := to_integer(unsigned(registers_in(4)(9 downto 4)));
            a_cmode <= unsigned(registers_in(3)(9 downto 8));
            a_dlo_y <= DUO_LO_Y(v_i2);  a_dlo_u <= DUO_LO_U(v_i2);  a_dlo_v <= DUO_LO_V(v_i2);
            a_dhi_y <= DUO_HI_Y(v_i2);  a_dhi_u <= DUO_HI_U(v_i2);  a_dhi_v <= DUO_HI_V(v_i2);
            a_hc    <= HUE_C(v_i6);  a_hsm <= HUE_SMC(v_i6);  a_hsp <= HUE_SPC(v_i6);
            a_sat   <= unsigned(registers_in(4)(9 downto 1));
            a_prot  <= unsigned(registers_in(4)(9 downto 7));

            s_cmode <= a_cmode;
            case to_integer(a_cmode) is
                when 1 =>      -- Duotone: lo + (hi - lo) * luma / 1024
                    s_a1 <= signed(resize(a_dhi_y, 11)) - signed(resize(a_dlo_y, 11));
                    s_a2 <= signed(resize(a_dhi_u, 11)) - signed(resize(a_dlo_u, 11));
                    s_a3 <= signed(resize(a_dhi_v, 11)) - signed(resize(a_dlo_v, 11));
                    s_by <= a_dlo_y;  s_bu <= a_dlo_u;  s_bv <= a_dlo_v;
                when 2 =>      -- Posterize: palette (no products)
                    s_a1 <= (others => '0');  s_a2 <= (others => '0');  s_a3 <= (others => '0');
                    s_by <= (others => '0');  s_bu <= (others => '0');  s_bv <= (others => '0');
                when 3 =>      -- Hue Spin: rotate chroma by the K5 angle
                    s_a1 <= a_hc;  s_a2 <= a_hsm;  s_a3 <= a_hsp;
                    s_by <= (others => '0');  s_bu <= C_MID;  s_bv <= C_MID;
                when others => -- Original: saturation s/256 = the same product with angle 0
                    s_a1 <= signed(resize(a_sat, 11));
                    s_a2 <= -signed(resize(a_sat, 11));
                    s_a3 <= signed(resize(a_sat, 11));
                    s_by <= (others => '0');  s_bu <= C_MID;  s_bv <= C_MID;
            end case;
            -- Posterize: K5 zones 0..6 shift the rainbow, zone 7 = grey ramp.
            if a_prot = 7 then
                s_pgrey <= '1';  s_prot <= (others => '0');
            else
                s_pgrey <= '0';  s_prot <= a_prot;
            end if;

            -- K1 Grid Colour (top 3 bits).
            v_i3 := to_integer(unsigned(registers_in(0)(9 downto 7)));
            s_gy <= GRID_Y(v_i3);  s_gu <= GRID_U(v_i3);  s_gv <= GRID_V(v_i3);
        end if;
    end process p_params;

    --------------------------------------------------------------------------
    -- Position counters, sampling, and the per-frame latch (at vsync edge).
    --------------------------------------------------------------------------
    p_position : process(clk)
        variable v_h_edge, v_v_edge : std_logic;
        variable v_sline : boolean;
        variable v_sbank : std_logic;
        variable v_start : boolean;
        variable v_wend  : boolean;
        variable v_wrap  : boolean;
        variable v_bend  : boolean;
        variable v_wsh   : unsigned(2 downto 0);
        variable v_step  : std_logic;
        variable v_ysum  : unsigned(11 downto 0);
        variable v_swrap, v_sstart, v_swend, v_sline2, v_fline, v_pre, v_ok : boolean;
        variable v_fl    : std_logic;
        variable v_new   : std_logic_vector(3 downto 0);
    begin
        if rising_edge(clk) then
            prev_hsync_n <= data_in.hsync_n;
            prev_vsync_n <= data_in.vsync_n;

            v_h_edge := '0'; v_v_edge := '0';
            if data_in.hsync_n = '0' and prev_hsync_n = '1' then v_h_edge := '1'; end if;
            if data_in.vsync_n = '0' and prev_vsync_n = '1' then v_v_edge := '1'; end if;

            -- X cell counter in virtual half units -> continuous cell size, no
            -- divide.  A cell wraps when the NEXT step would reach Wc
            -- (la >= 2Wc - step: at 1080p la = 2(Wc-1), the old lx = Wc-1 test).
            v_wrap := data_in.avid = '1' and cellx_la >= s_wlim;
            -- Every line starts at the anchor's phase in column an_xcol (the one
            -- before it is the cell just off the left edge, whose triangle reaches
            -- into the first).
            if v_h_edge = '1' then
                cellx_la  <= an_xo;
                cellx_idx <= an_xcol;
            elsif data_in.avid = '1' then
                if v_wrap then
                    cellx_la  <= cellx_la - s_wlim;
                    cellx_idx <= cellx_idx + 1;
                else
                    cellx_la  <= cellx_la + s_xs;
                end if;
            end if;

            -- Half cells: wrap twice per cell, the second time with the cell.
            v_swrap := data_in.avid = '1' and subx >= s_swlim;
            if v_h_edge = '1' then
                subx   <= an_so;
                subx_h <= an_sh;
            elsif data_in.avid = '1' then
                if v_swrap then
                    subx   <= subx - s_swlim;
                    subx_h <= not subx_h;
                else
                    subx   <= subx + s_xs;
                end if;
            end if;

            -- Half rows: ly in half units against H, settled long before active video.
            suby_d <= signed(resize(celly_loc & '0', 14)) - signed(resize(s_csz_h, 14));
            suby_h <= not suby_d(13);
            if suby_d(13) = '1' then
                suby <= celly_loc(8 downto 0) & '0';
            else
                suby <= unsigned(suby_d(9 downto 0));
            end if;
            if (celly_loc & '0') >= s_hm2k then mid_ge <= '1'; else mid_ge <= '0'; end if;
            if v_h_edge = '1' then
                mid_gep <= mid_ge;
                suby_hp <= suby_h;
            end if;
            mid_last  <= mid_ge and (cy_rf or not mid_gep) and not suby_h;
            mid_first <= suby_h and not suby_hp;

            -- Sample lines: the LAST line of each cell row samples the NEXT row's
            -- colours into the next row's bank, so a row never reads the bank being
            -- written and every line of a row shows that row's colours (rollthebones
            -- scheme).  The top row has no row above: it samples on the frame's first
            -- active line, and that one line is drawn black.  It may be the row's
            -- only line, so its colours go into both banks.
            v_sline := line0 = '1' or celly_last = '1';
            v_sbank := not celly_par;

            -- Horizontal average (memoryless denoise: a single point sample per
            -- triangle flickers with analog noise).  The window starts at the first
            -- pixel past s_wst, is counted in real pixels and runs on into the
            -- next cell; windows never overlap (they are no longer than a cell).
            v_start := data_in.avid = '1' and x_ws = '0' and cellx_la >= s_wst;
            v_wend  := data_in.avid = '1' and wcnt = 1;
            if v_h_edge = '1' then
                x_ws <= an_cut;                              -- first column's window is off screen
                wcnt <= (others => '0');
            elsif v_start then
                x_ws  <= '1';
                wcnt  <= s_wm1;
                w_idx <= cellx_idx;
            elsif data_in.avid = '1' and wcnt /= 0 then
                wcnt <= wcnt - 1;
            end if;
            if v_wrap then x_ws <= '0'; end if;              -- next cell

            -- Half-size windows, the same way.
            v_sstart := data_in.avid = '1' and sx_ws = '0' and subx >= s_swst;
            v_swend  := data_in.avid = '1' and swcnt = 1;
            if v_h_edge = '1' then
                sx_ws <= an_scut;
                swcnt <= (others => '0');
            elsif v_sstart then
                sx_ws  <= '1';
                swcnt  <= s_wm1(5 downto 1);
                ws_idx <= cellx_idx & subx_h;
            elsif data_in.avid = '1' and swcnt /= 0 then
                swcnt <= swcnt - 1;
            end if;
            if v_swrap then sx_ws <= '0'; end if;

            -- Back-to-back blocks of the same length from the line's first pixel.
            v_bend := data_in.avid = '1' and bcnt = s_wm1;
            if v_h_edge = '1' then
                bcnt <= (others => '0');
            elsif v_bend then
                bcnt <= (others => '0');
            elsif data_in.avid = '1' then
                bcnt <= bcnt + 1;
            end if;

            -- Pixel into fabric, scaled by 64 / window so both sums end at x64.
            i_px(0) <= f_scale(unsigned(data_in.y), s_wsh);
            i_px(1) <= f_scale(unsigned(data_in.u), s_wsh);
            i_px(2) <= f_scale(unsigned(data_in.v), s_wsh);
            i_avid  <= data_in.avid;
            i_avid2 <= i_avid;
            if v_start then i_start <= '1'; else i_start <= '0'; end if;
            if v_sstart then i_sstart <= '1'; else i_sstart <= '0'; end if;
            if bcnt = 0 then i_bstart <= '1'; else i_bstart <= '0'; end if;
            for c in 0 to 2 loop
                if i_avid = '1' then
                    if i_start = '1' then acc(c) <= i_px(c); else acc(c) <= acc(c) + i_px(c); end if;
                    if i_sstart = '1' then
                        sacc(c) <= i_px(c)(14 downto 0);
                    else
                        sacc(c) <= sacc(c) + i_px(c)(14 downto 0);
                    end if;
                    if i_bstart = '1' then bacc(c) <= i_px(c); else bacc(c) <= bacc(c) + i_px(c); end if;
                end if;
                if b_end(1) = '1' then blk(c) <= bacc(c)(15 downto 6); end if;
            end loop;

            -- Window closed: its sum is complete two clocks after its last pixel.
            w_end <= '0';
            if v_sline and v_wend then w_end <= '1'; w_paddr <= v_sbank & w_idx; end if;
            w_pend(0) <= w_end;
            w_pend(1) <= w_pend(0) and line0;                -- first line: the other bank too
            v_sline2 := line0 = '1' or celly_last = '1' or mid_last = '1';
            sw_end <= '0';
            if v_sline2 and v_swend then sw_end <= '1'; sw_paddr <= mid_last & ws_idx; end if;
            sw_pend(0) <= sw_end;
            sw_pend(1) <= sw_pend(0) and line0;

            -- Split flags for the row being sampled: a window's flag is read while
            -- its sum closes; the columns cut by a screen edge take the flag of the
            -- nearest whole one (the first is read as the line begins).
            if line0 = '1' then r_look <= an_yrow; else r_look <= celly_row + 1; end if;
            v_pre := data_in.avid = '1' and i_avid = '0';
            if v_pre then lp_pre(0) <= '1'; else lp_pre(0) <= '0'; end if;
            lp_pre(1) <= lp_pre(0);
            if v_pre then
                st_ra <= r_look(5 downto 0) & an_cg(6 downto 0);
                st_rs <= r_look(6) & an_cg(7);
            elsif v_wend then
                st_ra <= r_look(5 downto 0) & w_idx(6 downto 0);
                st_rs <= r_look(6) & w_idx(7);
            else                                             -- the measure's, on a row's first line
                st_ra <= m_row(5 downto 0) & ws_idx(7 downto 1);
                st_rs <= m_row(6) & ws_idx(8);
            end if;
            st_rs2 <= st_rs;
            v_fl := f_flag(st_rd, st_rs2, s_fine, s_fresh) and s_split;
            if lp_pre(1) = '1' or w_pend(0) = '1' then last_fl <= v_fl; end if;

            -- Edge columns: column 0 (and 1, when its window starts off screen)
            -- take the line's first block; at the right the last column and the
            -- one whose window is still open take the last whole block.
            b_end <= b_end(0) & '0';
            if v_bend then b_end(0) <= '1'; end if;
            if v_h_edge = '1' then b_lead <= '1'; elsif b_end(1) = '1' then b_lead <= '0'; end if;

            -- Buffer write port (the RAM's single write statement is in p_buf):
            -- window writes first, edge writes in the clocks between them.
            s_we <= '0';
            if w_pend(0) = '1' then
                s_we    <= '1';
                s_waddr <= w_paddr;
                s_wdata <= '0' & v_fl & std_logic_vector(acc(0)(15 downto 6))
                                & std_logic_vector(acc(1)(15 downto 6))
                                & std_logic_vector(acc(2)(15 downto 6));
            elsif w_pend(1) = '1' then
                s_we       <= '1';                           -- same colours, other bank
                s_waddr(8) <= not s_waddr(8);
            elsif e_act = '1' then
                s_we    <= '1';
                s_waddr(8) <= e_bank xor e_n(1);
                if e_n(0) = '1' then s_waddr(7 downto 0) <= e_c1; else s_waddr(7 downto 0) <= e_c0; end if;
                s_wdata <= '0' & last_fl & std_logic_vector(blk(0)) & std_logic_vector(blk(1)) & std_logic_vector(blk(2));
                e_n     <= e_n - 1;
                if e_n = 0 then e_act <= '0'; end if;
            end if;
            if v_sline and b_end(1) = '1' and b_lead = '1' then
                e_act  <= '1';
                e_n    <= line0 & '1';
                e_bank <= v_sbank;
                e_c0   <= an_c0;
                e_c1   <= an_c1;
            elsif v_sline and i_avid = '0' and i_avid2 = '1' then
                e_act  <= '1';
                e_n    <= line0 & '1';
                e_bank <= v_sbank;
                e_c0   <= cellx_idx;
                if wcnt /= 0 then e_c1 <= w_idx; else e_c1 <= cellx_idx; end if;
            end if;

            -- Half-size colours: the same order of writes into their own buffer.
            s2_we <= '0';
            if sw_pend(0) = '1' then
                s2_we    <= '1';
                s2_waddr <= sw_paddr;
                s2_wdata <= "00" & std_logic_vector(sacc(0)(14 downto 5))
                                 & std_logic_vector(sacc(1)(14 downto 5))
                                 & std_logic_vector(sacc(2)(14 downto 5));
            elsif sw_pend(1) = '1' then
                s2_we       <= '1';
                s2_waddr(9) <= not s2_waddr(9);
            elsif f_act = '1' then
                s2_we       <= '1';
                s2_waddr(9) <= f_bank xor f_n(1);
                if f_n(0) = '1' then s2_waddr(8 downto 0) <= f_c1; else s2_waddr(8 downto 0) <= f_c0; end if;
                s2_wdata <= "00" & std_logic_vector(blk(0)) & std_logic_vector(blk(1)) & std_logic_vector(blk(2));
                f_n      <= f_n - 1;
                if f_n = 0 then f_act <= '0'; end if;
            end if;
            if v_sline2 and b_end(1) = '1' and b_lead = '1' then
                f_act  <= '1';
                f_n    <= line0 & '1';
                f_bank <= mid_last;
                f_c0   <= an_sc0;
                f_c1   <= an_sc1;
            elsif v_sline2 and i_avid = '0' and i_avid2 = '1' then
                f_act  <= '1';
                f_n    <= line0 & '1';
                f_bank <= mid_last;
                f_c0   <= cellx_idx & subx_h;
                if swcnt /= 0 then f_c1 <= ws_idx; else f_c1 <= cellx_idx & subx_h; end if;
            end if;

            -- Detail measure: every small window that closes gives one sample to the
            -- big triangle it stands in.  On its cell's right edge that is the
            -- triangle of this column (its axis); at mid cell the diagonal decides.
            -- A row's first line takes the axis samples only: they finish the row
            -- above (its range moves the split state) and start the new one.
            v_fline := line0 = '1' or cy_rf = '1';
            v_ok := v_swend and m_busy = 0 and (ws_idx(0) = '1' or not v_fline);
            m_go <= m_go(3 downto 0) & '0';
            if v_ok then
                m_go(0) <= '1';
                m_busy  <= "11";
                if v_fline then m_fst <= '1'; else m_fst <= '0'; end if;
                if ws_idx(0) = '1' or (ws_idx(1) xor celly_par) = suby_h then
                    m_c <= ws_idx(8 downto 1);
                else
                    m_c <= ws_idx(8 downto 1) - 1;
                end if;
            elsif m_busy /= 0 then
                m_busy <= m_busy - 1;
            end if;
            if m_go(1) = '1' then                            -- RAM words and the sample into fabric
                m_mn <= unsigned(mm_rd(7 downto 0));
                m_mx <= unsigned(mm_rd(15 downto 8));
                m_v  <= sacc(0)(14 downto 7);
                if s_fresh = '1' then m_st <= (others => '0'); else m_st <= st_rd; end if;
            end if;
            mm_we <= m_go(2);
            if m_go(2) = '1' then
                mm_wa <= m_c;
                if m_fst = '1' or m_v < m_mn then mm_wd(7 downto 0) <= std_logic_vector(m_v);
                else mm_wd(7 downto 0) <= std_logic_vector(m_mn); end if;
                if m_fst = '1' or m_v > m_mx then mm_wd(15 downto 8) <= std_logic_vector(m_v);
                else mm_wd(15 downto 8) <= std_logic_vector(m_mx); end if;
                m_rng <= m_mx - m_mn;
                st_wa <= m_row(5 downto 0) & m_c(6 downto 0);
                m_sel <= m_row(6) & m_c(7);
                if (m_c(3 downto 0) xor (m_row(0) & m_row(1) & m_row(2) & m_row(3))) = m_fld then
                    m_turn <= '1';
                else
                    m_turn <= '0';
                end if;
            end if;
            if m_rng >= s_ton then m_on <= '1'; else m_on <= '0'; end if;
            if m_rng >= s_toff then m_off <= '1'; else m_off <= '0'; end if;
            if m_rng >= s_tst then m_str <= '1'; else m_str <= '0'; end if;
            m_go(3) <= m_go(2) and m_fst;
            v_new := m_st;
            if s_fine = '1' then
                if m_str = '1' or (m_on = '1' and m_turn = '1') then
                    v_new(to_integer(m_sel)) := '1';
                elsif m_off = '0' and m_turn = '1' then
                    v_new(to_integer(m_sel)) := '0';
                end if;
            elsif m_st(3) = '0' then
                if m_str = '1' or (m_on = '1' and unsigned(m_st(2 downto 0)) >= s_nopen) then
                    v_new := "1000";
                elsif m_on = '1' then
                    v_new(2 downto 0) := std_logic_vector(unsigned(m_st(2 downto 0)) + 1);
                else
                    v_new(2 downto 0) := "000";
                end if;
            else
                if m_off = '1' then
                    v_new(2 downto 0) := "000";
                elsif unsigned(m_st(2 downto 0)) >= s_nclose then
                    v_new := "0000";
                else
                    v_new(2 downto 0) := std_logic_vector(unsigned(m_st(2 downto 0)) + 1);
                end if;
            end if;
            st_we <= m_go(4);
            if m_go(4) = '1' then st_wd <= v_new; end if;

            if data_in.avid = '1' then
                ln_act <= '1';
            elsif v_h_edge = '1' then
                ln_act <= '0';
                if ln_act = '1' then m_row <= celly_row; end if;
            end if;

            -- Sample line = the first line of a row at/after H - ceil(y step)
            -- (at 1080p the last line, H-1); still inside the row, since a
            -- line advances at most ceil(y step).
            if celly_loc >= s_csz_hmk and cy_blw = '1' then celly_last <= '1'; else celly_last <= '0'; end if;

            -- Y row counter: each h edge adds the Q4.8 field-line step; its
            -- integer part runs as that many unit steps (the first at the edge
            -- itself, the rest on the following clocks, long before active video).
            v_step := '0';
            if v_v_edge = '1' then
                celly_loc <= (others => '0');
                celly_row <= (others => '0');
                frame_act <= '0';
                line0     <= '1';
                cy_left   <= (others => '0');

                -- per-mode virtual steps (static per mode)
                s_xs <= f_vstep_x(registers_in(8)(3 downto 0));
                s_ys <= f_vstep_y(registers_in(8)(3 downto 0));

                -- Per-frame geometry + switches (pre-computed in p_params).
                s_wlim    <= n_wlim;
                s_csz     <= n_csz;
                s_csz_h   <= n_csh;
                s_csz_hm1 <= n_cshm1;
                s_csz_hmk <= n_cshmk;
                s_wst     <= n_wst;
                if s_xs = 2 then v_wsh := to_unsigned(3, 3); else v_wsh := to_unsigned(4, 3); end if;
                v_wsh := v_wsh - n_wlog;
                s_wsh <= v_wsh;
                s_wm1 <= shift_right(to_unsigned(63, 6), to_integer(v_wsh));
                s_line_w  <= n_lw2;
                s_line_wt <= n_wt2;
                s_line_wb <= n_wb2;
                s_hforce  <= n_hf;

                s_grid   <= registers_in(6)(0);   -- S7 Grid Lines
                s_gate   <= registers_in(6)(1);   -- S8 Luma Gate
                s_fill   <= registers_in(6)(2);   -- S9 Fill Mode
                s_wire   <= registers_in(6)(3);   -- S10 Wireframe (grid only)
                s_split  <= registers_in(6)(4);   -- S11 Detail Split
                s_swlim  <= n_swlim;
                s_swst   <= n_swst;
                s_hm2k   <= n_hm2k;
                s_lwin   <= n_lwin;
                s_mid2   <= n_mid2;
                s_ton    <= n_ton;
                s_toff   <= n_toff;
                s_tst    <= n_tst;
                if n_csz < 16 then v_fl := '1'; else v_fl := '0'; end if;
                s_fine   <= v_fl;
                -- split after 6, close after 8 fields at 50 / 60 a second; 4 and 5 at 24 / 25 / 30
                case to_integer(unsigned(registers_in(8)(3 downto 0))) is
                    when 3 | 7 | 9 | 11 | 13 => s_nopen <= "011";  s_nclose <= "100";
                    when others              => s_nopen <= "101";  s_nclose <= "111";
                end case;
            elsif data_in.avid = '1' and frame_act = '0' then
                -- The first active line of the frame lies an_yo below its row's top
                -- (celly_loc increments on hsync, incl. the vertical back porch).
                frame_act <= '1';
                celly_loc <= an_yo;
                celly_row <= an_yrow;
                m_fld     <= m_fld + 1;
                s_fine_d  <= s_fine;
                s_fresh   <= s_fine xor s_fine_d;
                cy_blw    <= '1';
                cy_frac   <= (others => '0');
                cy_left   <= (others => '0');
            elsif v_h_edge = '1' then
                if frame_act = '1' then line0 <= '0'; end if;
                v_ysum  := resize(cy_frac, 12) + s_ys;
                cy_frac <= v_ysum(7 downto 0);
                cy_left <= v_ysum(10 downto 8) - 1;
                if celly_loc < s_csz_hmk then cy_blw <= '1'; else cy_blw <= '0'; end if;
                cy_rf   <= '0';
                v_step  := '1';
            elsif cy_left /= 0 then
                cy_left <= cy_left - 1;
                v_step  := '1';
            end if;
            if v_step = '1' then
                if celly_loc = s_csz_hm1 then
                    celly_loc <= (others => '0');
                    celly_row <= celly_row + 1;   -- parity flips per row: half-offsets the lattice
                    cy_rf     <= '1';
                else
                    celly_loc <= celly_loc + 1;
                end if;
            end if;
        end if;
    end process p_position;

    --------------------------------------------------------------------------
    -- Anchor, once per field after the geometry latch: add cell widths to minus
    -- half the screen width until the sum is no longer negative; the rest is the
    -- left edge's place in its cell, the count its column (whose parity is the
    -- orientation).  Then the same for the height.  At most 161 clocks, in
    -- vertical blanking.
    --------------------------------------------------------------------------
    p_anchor : process(clk)
    begin
        if rising_edge(clk) then
            an_go <= '0';
            if data_in.vsync_n = '0' and prev_vsync_n = '1' then an_go <= '1'; end if;
            if an_go = '1' then
                an_run <= '1';
                an_x   <= '1';
                an_cnt <= to_unsigned(1, 8);
                if s_xs = 4 then
                    an_acc <= to_signed(-720, 13);           -- SD: 1440 units across
                else
                    an_acc <= to_signed(-960, 13);
                end if;
            elsif an_run = '1' then
                if an_acc < 0 then
                    if an_x = '1' then
                        an_acc <= an_acc + signed(resize(s_csz, 13));
                    else
                        an_acc <= an_acc + signed(resize(s_csz_h, 13));
                    end if;
                    an_cnt <= an_cnt - 1;
                elsif an_x = '1' then
                    an_xo   <= unsigned(an_acc(11 downto 0)) & '0';
                    an_xcol <= an_cnt;
                    an_x    <= '0';
                    an_cnt  <= (others => '0');
                    an_acc  <= to_signed(-540, 13);
                else
                    an_yo   <= unsigned(an_acc(11 downto 0));
                    an_yrow <= an_cnt(6 downto 0);
                    an_run  <= '0';
                end if;
            end if;
            if an_xo > s_wst then an_cut <= '1'; else an_cut <= '0'; end if;
            an_c0 <= an_xcol - 1;
            if an_cut = '1' then
                an_c1 <= an_xcol;  an_cg <= an_xcol + 1;
            else
                an_c1 <= an_c0;    an_cg <= an_xcol;
            end if;
            -- the same for the half cells
            an_sd <= signed(resize(an_xo, 14)) - signed(resize(s_csz, 14));
            an_sh <= not an_sd(13);
            if an_sd(13) = '1' then an_so <= an_xo(8 downto 0); else an_so <= unsigned(an_sd(8 downto 0)); end if;
            if an_so > s_swst then an_scut <= '1'; else an_scut <= '0'; end if;
            an_sc0 <= (an_xcol & an_sh) - 1;
            if an_scut = '1' then an_sc1 <= an_xcol & an_sh; else an_sc1 <= an_sc0; end if;
        end if;
    end process p_anchor;

    --------------------------------------------------------------------------
    -- Combinational geometry: triangle classification, read address, grid flag.
    --------------------------------------------------------------------------
    p_comb : process(g0_lxs, g0_ly, g0_cx, g0_even, s_csz_h, s_csz_hm1,
                     s_line_w, s_line_wt, s_line_wb, s_fill, s_hforce, g0_rf, g0_rl, s_gate,
                     h0_lxs, h0_ly, h0_even, h0_own, h0_c, h0_cm1, h0_mid, h0_bank, s_lwin)
        variable v_d     : signed(12 downto 0);
        variable v_side  : std_logic;
        variable v_e     : signed(12 downto 0);
        variable v_sside : std_logic;
    begin
        -- g0_lxs is already lx*7/4 (registered): equilateral edge slope.
        if g0_even = '1' then             -- "/" edge (lx*7/4 + ly = H)
            v_d := signed(resize(g0_lxs, 13)) + signed(resize(g0_ly, 13))
                 - signed(resize(s_csz_h, 13));
        else                              -- "\" edge (lx*7/4 = ly)
            v_d := signed(resize(g0_lxs, 13)) - signed(resize(g0_ly, 13));
        end if;

        if v_d >= 0 then v_side := '1'; else v_side := '0'; end if;

        -- read address = the triangle's LEFT cell (side 1: this cell is the left
        -- cell; side 0: the cell to the left; column 0 lies off screen).
        if v_side = '1' then
            c_raddr <= g0_cx;
        else
            c_raddr <= g0_cx - 1;
        end if;
        -- Faceted: the half right of the axis is the darker one.
        c_shade <= not v_side and not s_fill;

        -- grid line: on the active diagonal, or near the TOP (▽ base) or BOTTOM
        -- (▲ base) of the cell row, so every triangle owns all three of its edges.
        -- The diagonal takes the full [-W,W) band (its ~2.0 gradient halves it to
        -- ~W px perpendicular); the horizontal bands are split wt/wb across the
        -- two rows sharing the edge so the combined line is also ~W px.
        -- Vertical cell edges are NOT triangle edges.
        if (v_d >= -signed(resize(s_line_w, 13)) and v_d < signed(resize(s_line_w, 13)))
           or (g0_ly < s_line_wt)
           or (g0_ly > s_csz_hm1 - s_line_wb)
           or (s_hforce = '1' and (g0_rf = '1' or (s_gate = '1' and g0_rl = '1'))) then
            c_grid <= '1';
        else
            c_grid <= '0';
        end if;

        -- Half-size lattice, the same test in half units.  Where the big diagonal
        -- runs through the half cell the two edges are one: take the big side, so
        -- no pixel of a small triangle falls outside its big one.  Only the lines
        -- inside the big triangle are new.
        if h0_even = '1' then
            v_e := signed(resize(h0_lxs, 13)) + signed(resize(h0_ly, 13))
                 - signed(resize(s_csz_h, 13));
        else
            v_e := signed(resize(h0_lxs, 13)) - signed(resize(h0_ly, 13));
        end if;
        if h0_own = '1' then v_sside := v_side; else v_sside := not v_e(12); end if;
        if v_sside = '1' then
            s2_raddr <= h0_bank & h0_c;
        else
            s2_raddr <= h0_bank & h0_cm1;
        end if;
        c_sshade <= not v_sside and not s_fill;
        if h0_mid = '1' or (h0_own = '0' and v_e >= -signed(resize(s_lwin, 13))
                                         and v_e < signed(resize(s_lwin, 13))) then
            c_sgrid <= '1';
        else
            c_sgrid <= '0';
        end if;
    end process p_comb;

    s_buf_raddr <= g0_bank & c_raddr;

    --------------------------------------------------------------------------
    -- Cell colour buffer (1W1R, registered read).
    --------------------------------------------------------------------------
    p_buf : process(clk)
    begin
        if rising_edge(clk) then
            if s_we = '1' then
                buf(to_integer(s_waddr)) <= s_wdata;
            end if;
            s_rd <= buf(to_integer(s_buf_raddr));
        end if;
    end process p_buf;

    p_sbuf : process(clk)
    begin
        if rising_edge(clk) then
            if s2_we = '1' then
                sbuf(to_integer(s2_waddr)) <= s2_wdata;
            end if;
            s2_rd <= sbuf(to_integer(s2_raddr));
        end if;
    end process p_sbuf;

    -- Detail measure and split state (reads and writes of one address are at least
    -- a clock apart: samples come every 4 clocks at most).
    p_mm : process(clk)
    begin
        if rising_edge(clk) then
            if mm_we = '1' then
                mm(to_integer(mm_wa)) <= mm_wd;
            end if;
            mm_rd <= mm(to_integer(m_c));
        end if;
    end process p_mm;

    p_st : process(clk)
    begin
        if rising_edge(clk) then
            if st_we = '1' then
                st(to_integer(st_wa)) <= st_wd;
            end if;
            st_rd <= st(to_integer(st_ra));
        end if;
    end process p_st;

    --------------------------------------------------------------------------
    -- Main pipeline.
    --------------------------------------------------------------------------
    p_pipe : process(clk)
        variable v_lm   : signed(12 downto 0);
        variable v_l    : unsigned(9 downto 0);
        variable v_du, v_dv : signed(23 downto 0);
        variable v_idx  : integer range 0 to 7;
        variable v_b    : signed(11 downto 0);
        variable v_bl   : signed(6 downto 0);
    begin
        if rising_edge(clk) then
            -- sync/video delay line (only the first few taps carry y/u/v; the
            -- rest are pruned to syncs)
            pipe(0) <= data_in;
            for i in 1 to LATENCY - 1 loop pipe(i) <= pipe(i - 1); end loop;

            -- grid / top-line flag delays (align with the colour path at St6)
            g_pipe(0) <= c_grid;
            shade_pipe(0) <= c_shade;
            s_sgrid  <= c_sgrid;
            s_sshade <= c_sshade;
            for i in 1 to 3 loop shade_pipe(i) <= shade_pipe(i - 1); end loop;
            top_pipe(0) <= g0_top;
            for i in 1 to 8 loop
                g_pipe(i) <= g_pipe(i - 1);
                top_pipe(i) <= top_pipe(i - 1);
            end loop;
            if s_rd(30) = '1' then                           -- a split triangle's inner lines, small facets
                g_pipe(1)     <= g_pipe(0) or s_sgrid;
                shade_pipe(1) <= s_sshade;
            end if;

            -- geo0: pre-register lx*7/4 with ly/cx/parity aligned, so the diagonal
            -- + grid arithmetic in p_comb is a short combinational chain.
            g0_lxs  <= resize(cellx_la(12 downto 1), 11) + resize(shift_right(cellx_la(12 downto 1), 1), 11)
                     + resize(shift_right(cellx_la(12 downto 1), 2), 11);
            g0_ly   <= celly_loc;
            g0_cx   <= cellx_idx;
            -- orientation alternates per column AND per row, so every other row is
            -- half-offset and flat triangle edges (▲ base <-> ▽ base) meet.
            -- (Columns count from 1 right of the screen centre, rows from 0 below it.)
            g0_even <= cellx_idx(0) xor celly_par;
            g0_bank <= celly_par;
            g0_top  <= line0;
            g0_rf   <= cy_rf;
            g0_rl   <= celly_last;
            -- half-size lattice: the diagonal is "/" in the upper right and lower left
            -- half cell, whichever way the big one runs.
            h0_lxs  <= resize(subx, 10) + resize(shift_right(subx, 1), 10) + resize(shift_right(subx, 2), 10);
            h0_ly   <= suby;
            h0_even <= subx_h xor suby_h;
            h0_own  <= not (subx_h xor suby_h xor cellx_idx(0) xor celly_par);
            h0_c    <= cellx_idx & subx_h;
            h0_cm1  <= (cellx_idx & subx_h) - 1;
            h0_bank <= suby_h;
            h0_mid  <= mid_first or (mid_last and s_mid2);

            -- St1: capture the sampled cell colour into fabric (EBR output -> FF); a
            -- split triangle (bit 30) takes the half-size lattice's.
            if s_rd(30) = '1' then
                samp_y <= unsigned(s2_rd(29 downto 20));
                samp_u <= unsigned(s2_rd(19 downto 10));
                samp_v <= unsigned(s2_rd(9 downto 0));
            else
                samp_y <= unsigned(s_rd(29 downto 20));
                samp_u <= unsigned(s_rd(19 downto 10));
                samp_v <= unsigned(s_rd(9 downto 0));
            end if;

            -- St2: contrast multiply about mid (isolated); centred chroma; and the
            -- per-pixel "own triangle is lit" gate (flat read), carried to St6 so
            -- only complete lit triangles draw — fill and their own edges.
            s2_lp <= (signed(resize(samp_y, 11)) - to_signed(512, 11))
                   * signed(resize(s_lgain, 10));
            s2_cu <= signed(resize(samp_u, 11)) - to_signed(512, 11);
            s2_cv <= signed(resize(samp_v, 11)) - to_signed(512, 11);
            lown_pipe(0) <= '0';
            if samp_y >= s_gate_th then
                lown_pipe(0) <= '1';
            end if;
            for i in 1 to 6 loop lown_pipe(i) <= lown_pipe(i - 1); end loop;

            -- St3: recombine + clamp luma; chroma sum for the complex product.
            v_lm := resize(shift_right(s2_lp, 7), 13) + to_signed(512, 13);
            if v_lm < 0 then v_lm := (others => '0'); end if;
            if v_lm > 1023 then v_lm := to_signed(1023, 13); end if;
            s3_lm0 <= unsigned(v_lm(9 downto 0));
            s3_cs  <= resize(s2_cu, 12) + resize(s2_cv, 12);
            s3_cu  <= s2_cu;
            s3_cv  <= s2_cv;
            if shade_pipe(2) = '1' then s3_floor <= s_floor_sh; else s3_floor <= s_floor; end if;

            -- St3b: K3 lift, Faceted's darker half; select the multiplier operands for the mode
            -- (Duotone: luma x3 | Original/Hue Spin: cu+cv, cu, cv).
            if s3_lm0 < s_floor then
                v_l := s3_floor;
            elsif shade_pipe(3) = '1' then
                v_l := f_shade(s3_lm0);
            else
                v_l := s3_lm0;
            end if;
            s3b_lm <= v_l;
            if s_cmode = 1 then
                s3b_b1 <= signed(resize(v_l, 12));
                s3b_b2 <= signed(resize(v_l, 12));
                s3b_b3 <= signed(resize(v_l, 12));
            else
                s3b_b1 <= s3_cs;
                s3b_b2 <= resize(s3_cu, 12);
                s3b_b3 <= resize(s3_cv, 12);
            end if;

            -- St4a: the three products, operand B split hi/lo (B = hi*64 + lo, hi
            -- signed, lo unsigned): two 11x6 partial products per channel instead
            -- of one 11x12 — the single-stage 11x12 was the HD HDMI critical path.
            v_b := s3b_b1;
            s4a_h1 <= s_a1 * v_b(11 downto 6);
            v_bl := signed('0' & std_logic_vector(v_b(5 downto 0)));
            s4a_l1 <= s_a1 * v_bl;
            v_b := s3b_b2;
            s4a_h2 <= s_a2 * v_b(11 downto 6);
            v_bl := signed('0' & std_logic_vector(v_b(5 downto 0)));
            s4a_l2 <= s_a2 * v_bl;
            v_b := s3b_b3;
            s4a_h3 <= s_a3 * v_b(11 downto 6);
            v_bl := signed('0' & std_logic_vector(v_b(5 downto 0)));
            s4a_l3 <= s_a3 * v_bl;
            s4a_lm   <= s3b_lm;
            s4a_pidx <= s3b_lm(9 downto 7) + s_prot;

            -- St4b: recombine (resize BEFORE the shift).
            s4_p1   <= shift_left(resize(s4a_h1, 23), 6) + resize(s4a_l1, 23);
            s4_p2   <= shift_left(resize(s4a_h2, 23), 6) + resize(s4a_l2, 23);
            s4_p3   <= shift_left(resize(s4a_h3, 23), 6) + resize(s4a_l3, 23);
            s4_lm   <= s4a_lm;
            s4_pidx <= s4a_pidx;

            -- St5: assemble per mode (pre-bias, signed).
            case to_integer(s_cmode) is
                when 1 =>      -- Duotone: (hi - lo) * luma / 1024 (+ lo in St5b)
                    s5t_y <= resize(shift_right(s4_p1, 10), 13);
                    s5t_u <= resize(shift_right(s4_p2, 10), 13);
                    s5t_v <= resize(shift_right(s4_p3, 10), 13);
                when 2 =>      -- Posterize: luma zone -> palette
                    v_idx := to_integer(s4_pidx);
                    if s_pgrey = '1' then
                        s5t_y <= signed(resize(GRY_Y(v_idx), 13));
                        s5t_u <= signed(resize(C_MID, 13));
                        s5t_v <= signed(resize(C_MID, 13));
                    else
                        s5t_y <= signed(resize(RNB_Y(v_idx), 13));
                        s5t_u <= signed(resize(RNB_U(v_idx), 13));
                        s5t_v <= signed(resize(RNB_V(v_idx), 13));
                    end if;
                when others => -- Original / Hue Spin: u' = k1 - k3, v' = k1 + k2 (+512 in St5b)
                    v_du := resize(s4_p1, 24) - resize(s4_p3, 24);
                    v_dv := resize(s4_p1, 24) + resize(s4_p2, 24);
                    s5t_y <= signed(resize(s4_lm, 13));
                    s5t_u <= resize(shift_right(v_du, 8), 13);
                    s5t_v <= resize(shift_right(v_dv, 8), 13);
            end case;

            -- St5b: per-mode bias + clamp.
            s5_y <= clamp10(resize(s5t_y, 14) + signed(resize(s_by, 14)));
            s5_u <= clamp10(resize(s5t_u, 14) + signed(resize(s_bu, 14)));
            s5_v <= clamp10(resize(s5t_v, 14) + signed(resize(s_bv, 14)));

            -- St6: grid / wireframe / luma-gate overlay.  Edge = g_pipe(8); each
            -- pixel is gated by its OWN triangle's luma (lown_pipe), so only complete
            -- lit triangles draw (fill + their own edges) — no partial outlines.
            -- s6_vid marks edges to be coloured from the live video at the output.
            s6_vid <= '0';
            if top_pipe(8) = '1' then
                -- frame's first active line: the top row's bank is being written (EBR
                -- read-during-write is undefined) -> black
                s6_y <= C_BLACK; s6_u <= C_MID; s6_v <= C_MID;
            elsif s_wire = '1' then
                if s_gate = '1' then
                    -- only the lit triangles' edges, K1 colour, over black
                    if g_pipe(8) = '1' and lown_pipe(6) = '1' then
                        s6_y <= s_gy; s6_u <= s_gu; s6_v <= s_gv;
                    else
                        s6_y <= C_BLACK; s6_u <= C_MID; s6_v <= C_MID;
                    end if;
                else
                    -- full mesh, every edge coloured by the live incoming video
                    if g_pipe(8) = '1' then
                        s6_vid <= '1';
                        s6_y <= s_gy; s6_u <= s_gu; s6_v <= s_gv;   -- placeholder (output -> video)
                    else
                        s6_y <= C_BLACK; s6_u <= C_MID; s6_v <= C_MID;
                    end if;
                end if;
            elsif s_gate = '1' then
                -- non-wireframe + luma gate: show only lit triangles (fill) and
                -- their surrounding grid lines; black elsewhere.
                if s_grid = '1' and g_pipe(8) = '1' then
                    if lown_pipe(6) = '1' then
                        s6_y <= s_gy; s6_u <= s_gu; s6_v <= s_gv;
                    else
                        s6_y <= C_BLACK; s6_u <= C_MID; s6_v <= C_MID;
                    end if;
                elsif lown_pipe(6) = '1' then
                    s6_y <= s5_y; s6_u <= s5_u; s6_v <= s5_v;
                else
                    s6_y <= C_BLACK; s6_u <= C_MID; s6_v <= C_MID;
                end if;
            elsif s_grid = '1' and g_pipe(8) = '1' then
                s6_y <= s_gy; s6_u <= s_gu; s6_v <= s_gv;
            else
                s6_y <= s5_y;
                s6_u <= s5_u;
                s6_v <= s5_v;
            end if;

            -- Output: blanking gate (neutral outside avid).  Live-video edges come
            -- from a SHORT tap (pipe(3), 8 px ahead): raw input video carried ~12
            -- deep went green + noisy on HD HDMI (cascade, rollthebones).
            if pipe(LATENCY - 1).avid = '0' then
                s_io.y <= std_logic_vector(C_BLACK);
                s_io.u <= std_logic_vector(C_MID);
                s_io.v <= std_logic_vector(C_MID);
            elsif s6_vid = '1' then
                if pipe(3).avid = '1' then
                    s_io.y <= pipe(3).y;
                    s_io.u <= pipe(3).u;
                    s_io.v <= pipe(3).v;
                else
                    s_io.y <= std_logic_vector(C_BLACK);
                    s_io.u <= std_logic_vector(C_MID);
                    s_io.v <= std_logic_vector(C_MID);
                end if;
            else
                s_io.y <= std_logic_vector(s6_y);
                s_io.u <= std_logic_vector(s6_u);
                s_io.v <= std_logic_vector(s6_v);
            end if;
            s_io.hsync_n <= pipe(LATENCY - 1).hsync_n;
            s_io.vsync_n <= pipe(LATENCY - 1).vsync_n;
            s_io.avid    <= pipe(LATENCY - 1).avid;
            s_io.field_n <= pipe(LATENCY - 1).field_n;
        end if;
    end process p_pipe;

    data_out <= s_io;

end architecture triangulator;
