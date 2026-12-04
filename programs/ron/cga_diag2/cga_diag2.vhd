-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- This file is part of Videomancer Community Programs.
-- See LICENSE file in the repository root for full license text.
--
-- Videomancer CGA (Color Graphics Adapter) Emulator  v2.0.9 -- "CGA Diag 2"
-- LZX Industries Community FPGA Program
--
-- DIAGNOSTIC COPY 2 of cga v2.0.9 (2026-12-04), from cga_diag: S7
-- Stability (shared 16x16 tiles, 16 block RAMs) is REMOVED and every block
-- gets its own 1-bit temporal hold.
--   S7  Hold (was Stability): Off = plain decisions.  On = each block keeps
--       a 1-bit CODE of the colour it showed last field: the low bit of the
--       colour's luma rank (adjacent luma zones alternate, so the colours
--       that compete at a border are told apart).  When the best colour's
--       code differs from the stored bit and the nearest colour carrying
--       the stored code is within the margin, that colour is shown instead
--       (the block keeps its colour); the code of what is shown is written
--       back.  Luma decisions: the neighbouring zone across the nearer zone
--       border while the (contrast-scaled, dithered) luma is within ML codes
--       of it.  Nearest decisions: the nearer of the two palette entries
--       with the stored code, within MN units of the 5-bit Manhattan
--       distance.  No sharing between blocks; the Bayer offset is part of
--       the block's own value, so every block holds against its own
--       threshold and dither patterns stay intact.
--   S9  Hold Amt (was Scanlines; Scanlines tied Off): Low = ML 12 / MN 2,
--       High = ML 30 / MN 5.
--   S11 Smooth: as in cga_diag (column one-poles ahead of the first-line
--       block average; Off = the original sampling).
--   S7 Off + S11 Off = cga v2.0.9 with Stability, Scanlines and Snow off,
--       bit for bit.  Latency 7 (+1 pad) in every combination.
-- Hold store: one bit per block, block b = row base + column (row base +=
-- the columns per line at each row wrap; 1920 / H virtual units, 1440 / H
-- at SD), 69,632 bits in 17 block RAMs (32768x2 + 2048x2).  A grid with
-- more blocks than that (2x / 4x sizes, the 640-dot modes at small sizes)
-- runs un-held: a field that addresses past the store turns Hold off for
-- the next field.  Hold also waits out the first fields after power-up
-- (plain decisions write the bits), so neither a cold nor a random store
-- shows; a control change clears nothing (the bits re-learn in a field).
--
-- Smooth (S11, from cga_diag): the block's first-line average is taken
-- over COLUMN-FILTERED video instead of raw pixels.  Y is summed over 2-px
-- columns, U/V over 4-px columns; each column is eased DOWN the screen by
-- a one-pole, state += (new - state) >> k per active line (12-bit state =
-- average x 4, one 1024x12 and one 512x24 block RAM, pipelined
-- read-modify-write), k from the block-row height in field lines so the
-- pole reaches about one row (2^k <= lines per row: 1080p 4x/CGA 2, 8x 3,
-- 16x 4; rows under 3 lines = 0 = bypass, the original path).  The field's
-- first line is raw and loads the state.  A block is judged from about one
-- block row of lines above its first line, so the content sits 2^k lines
-- (about one row) lower than in the original; the grid does not move.
--
-- Re-renders the picture in the IBM CGA's own modes:
--   * Mode 4 four-colour palettes (Green/Red/Brown, Cyan/Magenta/Gray,
--     Cyan/Red/Gray), low/high intensity, colour 0 = selectable Ink
--     (the real mode-4 background register)
--   * Mode 6 640-dot Mono: black + one Ink foreground
--   * Composite: 640-dot mono bits read four at a time as the NTSC
--     artifact-colour nibble -> the famous 16 composite colours
-- at a native 320x200 (640x200) block grid of the 1080-line raster,
-- with per-block ordered dither (P12), block-row scanlines and CGA snow.
--
-- Pixelation: downsample + nearest-neighbour upscale.
--   1. DOWNSAMPLE: each cell on the FIRST line of its cell row averages its
--      first 2^k pixels (all of them for power-of-2 cells; 4 of 6 / 2 of 3
--      for the native sizes -- the look, not the bits).
--   2. STORE: palette-match the average and write the index (or, in
--      Composite, the 4-cell nibble) into a per-column BRAM.
--   3. UPSCALE: every output pixel reads its column's entry -> solid blocks.
--      (The read on a row's first line precedes that row's write, so the
--      block grid sits one line low; the field's first line is blanked.)
--
-- Anti-flicker: the per-block Hold above (diag2); Stability is removed.
--
-- Resolution scaling (v2.0.9): block sizes are virtual 1080-line units.
-- The cell counters step per pixel / per field line from the video timing
-- ID (registers_in(8)): 1.0 at 1080p (identical to before), 1.5 at 720p,
-- and at SD 2.0 across (a 1440-wide 4:3 window) and 1080/486 per frame
-- line, so every K2/K3 detent -- the native CGA 6x5 (3x5) one too -- keeps
-- its size relative to the screen height and stays square on a 4:3 screen
-- (non-integer sizes alternate pixel widths).  A field line can cross
-- several block rows at SD; the row wrap runs one row per blanking clock.
-- Dither grain and the scanline
-- style follow the real block size (1080p unchanged).
--
-- Pipeline: match/decision path T1..T3b (writes land 11 clocks after the
-- pixel, for later lines); display path buf -> T4a -> T4b -> T5, output
-- latency 7 clocks for every mode.
--
-- License: GPL-3.0
-- Author: Claude (Anthropic)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture cga_diag2 of program_top is
    -- IO-align pad: 1 register stage after the program's own output so the
    -- data_in -> data_out latency (7 + 1 = 8 clocks) is a multiple of 4,
    -- as the SDK requires; must match processing_delay_clks in the TOML.
    constant C_PROCESSING_DELAY_CLKS : natural := 8;
    signal s_io_align_in : t_video_stream_yuv444_30b;
    type t_io_align_pad is array (0 to 0) of t_video_stream_yuv444_30b;
    signal s_io_align_pad : t_io_align_pad;

  -- ==========================================================================
  -- Constants
  -- ==========================================================================

  constant C_LATENCY  : integer := 7;
  constant C_MAX_COLS : integer := 2048;  -- 2048x4 = 2 EBR; covers 1920
                                          -- cells/line at H Off.

  type t_pal_entry is record
    y : unsigned(9 downto 0);
    u : unsigned(9 downto 0);
    v : unsigned(9 downto 0);
  end record;
  type t_pal16 is array(0 to 15) of t_pal_entry;

  -- The 16 RGBI colours, BT.601 limited range re-levelled to black 64 /
  -- white 768 (full-scale luma clips chroma on hardware), chroma at nominal
  -- amplitude.  Stored (y, u=Cr, v=Cb): U/V swapped for Videomancer.  The
  -- v1 hand-calibrated table was exactly full-range BT.601 of these RGBs.
  constant C_RGBI : t_pal16 := (
    (y => to_unsigned( 64, 10), u => to_unsigned(512, 10), v => to_unsigned(512, 10)),  --  0 black
    (y => to_unsigned(118, 10), u => to_unsigned(463, 10), v => to_unsigned(811, 10)),  --  1 blue
    (y => to_unsigned(339, 10), u => to_unsigned(262, 10), v => to_unsigned(314, 10)),  --  2 green
    (y => to_unsigned(393, 10), u => to_unsigned(213, 10), v => to_unsigned(613, 10)),  --  3 cyan
    (y => to_unsigned(204, 10), u => to_unsigned(811, 10), v => to_unsigned(411, 10)),  --  4 red
    (y => to_unsigned(258, 10), u => to_unsigned(762, 10), v => to_unsigned(710, 10)),  --  5 magenta
    (y => to_unsigned(342, 10), u => to_unsigned(686, 10), v => to_unsigned(312, 10)),  --  6 brown
    (y => to_unsigned(533, 10), u => to_unsigned(512, 10), v => to_unsigned(512, 10)),  --  7 lt gray
    (y => to_unsigned(299, 10), u => to_unsigned(512, 10), v => to_unsigned(512, 10)),  --  8 dk gray
    (y => to_unsigned(352, 10), u => to_unsigned(463, 10), v => to_unsigned(811, 10)),  --  9 lt blue
    (y => to_unsigned(574, 10), u => to_unsigned(262, 10), v => to_unsigned(314, 10)),  -- 10 lt green
    (y => to_unsigned(628, 10), u => to_unsigned(213, 10), v => to_unsigned(613, 10)),  -- 11 lt cyan
    (y => to_unsigned(439, 10), u => to_unsigned(811, 10), v => to_unsigned(411, 10)),  -- 12 lt red
    (y => to_unsigned(493, 10), u => to_unsigned(762, 10), v => to_unsigned(710, 10)),  -- 13 lt magenta
    (y => to_unsigned(714, 10), u => to_unsigned(561, 10), v => to_unsigned(213, 10)),  -- 14 yellow
    (y => to_unsigned(768, 10), u => to_unsigned(512, 10), v => to_unsigned(512, 10))   -- 15 white
  );

  -- Composite artifact colours of 640x200 mono on NTSC (old-style CGA),
  -- indexed by the 4-dot nibble (first dot = MSB).  Nibble 0 is replaced by
  -- the Ink background at display.  Same re-levelling as C_RGBI.
  constant C_COMPOSITE : t_pal16 := (
    (y => to_unsigned( 64, 10), u => to_unsigned(512, 10), v => to_unsigned(512, 10)),  --  0 black
    (y => to_unsigned(258, 10), u => to_unsigned(336, 10), v => to_unsigned(470, 10)),  --  1 dk green
    (y => to_unsigned(199, 10), u => to_unsigned(512, 10), v => to_unsigned(920, 10)),  --  2 blue
    (y => to_unsigned(368, 10), u => to_unsigned(236, 10), v => to_unsigned(799, 10)),  --  3 sky blue
    (y => to_unsigned(217, 10), u => to_unsigned(791, 10), v => to_unsigned(499, 10)),  --  4 crimson
    (y => to_unsigned(390, 10), u => to_unsigned(512, 10), v => to_unsigned(512, 10)),  --  5 gray
    (y => to_unsigned(367, 10), u => to_unsigned(829, 10), v => to_unsigned(800, 10)),  --  6 violet
    (y => to_unsigned(535, 10), u => to_unsigned(553, 10), v => to_unsigned(679, 10)),  --  7 lavender
    (y => to_unsigned(250, 10), u => to_unsigned(466, 10), v => to_unsigned(378, 10)),  --  8 olive
    (y => to_unsigned(419, 10), u => to_unsigned(190, 10), v => to_unsigned(257, 10)),  --  9 green
    (y => to_unsigned(390, 10), u => to_unsigned(512, 10), v => to_unsigned(512, 10)),  -- 10 gray
    (y => to_unsigned(580, 10), u => to_unsigned(216, 10), v => to_unsigned(512, 10)),  -- 11 aqua
    (y => to_unsigned(419, 10), u => to_unsigned(781, 10), v => to_unsigned(257, 10)),  -- 12 orange
    (y => to_unsigned(588, 10), u => to_unsigned(505, 10), v => to_unsigned(136, 10)),  -- 13 lime
    (y => to_unsigned(539, 10), u => to_unsigned(720, 10), v => to_unsigned(542, 10)),  -- 14 pink
    (y => to_unsigned(768, 10), u => to_unsigned(512, 10), v => to_unsigned(512, 10))   -- 15 white
  );

  -- ==========================================================================
  -- Manhattan distance on top 5 bits (32 levels per channel).
  -- (Coarsening to 4 bits was modelled in v1.1 as a flicker placebo.)
  -- ==========================================================================
  function f_dist(
    py, pu, pv : unsigned(9 downto 0);
    cy, cu, cv : unsigned(9 downto 0)
  ) return unsigned is
    variable dy, du, dv : unsigned(4 downto 0);
  begin
    if py(9 downto 5) > cy(9 downto 5) then
      dy := py(9 downto 5) - cy(9 downto 5);
    else
      dy := cy(9 downto 5) - py(9 downto 5);
    end if;
    if pu(9 downto 5) > cu(9 downto 5) then
      du := pu(9 downto 5) - cu(9 downto 5);
    else
      du := cu(9 downto 5) - pu(9 downto 5);
    end if;
    if pv(9 downto 5) > cv(9 downto 5) then
      dv := pv(9 downto 5) - cv(9 downto 5);
    else
      dv := cv(9 downto 5) - pv(9 downto 5);
    end if;
    return resize(dy, 7) + resize(du, 7) + resize(dv, 7);
  end function;

  -- ==========================================================================
  -- Luma-mode mapping (4-colour palettes): luma zone (0 darkest) -> entry.
  -- Palette 0 sorts {0,1,2,3}; palettes 1 and 2 swap the middle pair
  -- (magenta/red is darker than cyan).  Self-inverse, so it also maps a
  -- stored entry back to its zone.  Entry 0 (the Ink background) is always
  -- zone 0: the darks take the background colour, whatever it is.
  -- ==========================================================================
  function f_luma_map(pal : unsigned(1 downto 0); z : unsigned(1 downto 0))
    return unsigned is
  begin
    if pal /= "00" and (z = "01" or z = "10") then
      return not z;          -- 01 <-> 10
    end if;
    return z;
  end function;

  -- Luma zone bounds over the legal 64..940 range after the mid-pivot
  -- contrast (quarters: 283 / 502 / 721; halves: 502).
  type t_bound6 is array(0 to 5) of unsigned(9 downto 0);
  -- index: 0..3 = 4-zone quarters, 4..5 = 2-zone halves
  constant C_ZLO : t_bound6 := (to_unsigned(0, 10), to_unsigned(283, 10),
                                to_unsigned(502, 10), to_unsigned(721, 10),
                                to_unsigned(0, 10), to_unsigned(502, 10));
  constant C_ZHI : t_bound6 := (to_unsigned(282, 10), to_unsigned(501, 10),
                                to_unsigned(720, 10), to_unsigned(1023, 10),
                                to_unsigned(501, 10), to_unsigned(1023, 10));

  -- 4x4 Bayer matrix, index = row(1:0) & col(1:0)
  type t_bayer is array(0 to 15) of integer range 0 to 15;
  constant C_BAYER : t_bayer := ( 0,  8,  2, 10,
                                 12,  4, 14,  6,
                                  3, 11,  1,  9,
                                 15,  7, 13,  5);

  -- ==========================================================================
  -- Resolution scaling: per-mode steps from the video timing ID
  -- (registers_in(8)).  x in half virtual units per pixel: 1080 2 (1.0),
  -- 720p 3 (1.5), SD 4 (2.0: 720 px span 1440 units, a 4:3 window of the
  -- 1080-line canvas).  y in Q4.8 virtual units per FIELD line (1080 /
  -- active lines, doubled for interlaced modes).
  -- ==========================================================================
  function f_vstep_x(t : std_logic_vector(3 downto 0)) return unsigned is
  begin
    case to_integer(unsigned(t)) is
      when 0 | 4 | 8 | 12 => return to_unsigned(4, 3);
      when 5 | 6 | 14     => return to_unsigned(3, 3);
      when others         => return to_unsigned(2, 3);
    end case;
  end function;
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

  -- ==========================================================================
  -- Signals
  -- ==========================================================================

  -- Sync handling
  signal s_prev_hsync_n : std_logic := '1';
  signal s_prev_vsync_n : std_logic := '1';
  signal s_in           : t_video_stream_yuv444_30b;

  type t_sr_logic is array(0 to C_LATENCY - 1) of std_logic;
  signal s_avid_sr  : t_sr_logic := (others => '0');
  signal s_hsync_sr : t_sr_logic := (others => '1');
  signal s_vsync_sr : t_sr_logic := (others => '1');
  signal s_field_sr : t_sr_logic := (others => '0');

  -- Controls (registered; decoded off the SPI register net)
  signal s_mode       : unsigned(2 downto 0) := to_unsigned(1, 3);  -- 0-2 pal, 3 mono, 4 comp
  signal s_intens     : std_logic := '1';
  signal s_ink3       : unsigned(2 downto 0) := (others => '0');
  signal s_hold_on    : std_logic := '1';  -- S7 Hold (diag2)
  signal s_hold_hi    : std_logic := '0';  -- S9 Hold Amt High (diag2)
  signal s_scanlines  : std_logic := '0';
  signal s_color_mode : std_logic := '0';  -- switch 10: nearest / luma (comp: phase)
  signal s_snow_on    : std_logic := '0';
  signal s_contrast   : unsigned(9 downto 0) := to_unsigned(512, 10);
  signal s_color      : unsigned(9 downto 0) := to_unsigned(512, 10);
  signal s_damp       : unsigned(7 downto 0) := (others => '0');
  signal s_dith_on    : std_logic := '0';
  signal s_hcode      : unsigned(2 downto 0) := to_unsigned(3, 3);
  signal s_vcode      : unsigned(2 downto 0) := to_unsigned(3, 3);
  signal s_luma_on    : std_logic := '0';  -- decisions by luma zone
  signal s_zone2      : std_logic := '0';  -- 2-zone (mono / composite)
  signal s_is_comp    : std_logic := '0';
  signal s_pal2       : unsigned(1 downto 0) := "01";

  -- Per-frame arithmetic constants
  signal s_c64   : signed(7 downto 0) := (others => '0');       -- 64 - c7
  signal s_cbias_a : signed(17 downto 0) := (others => '0');
  signal s_cbias : signed(17 downto 0) := (others => '0');      -- 502*(64-c7)
  signal s_c7    : unsigned(6 downto 0) := to_unsigned(64, 7);
  signal s_cg    : unsigned(7 downto 0) := to_unsigned(32, 8);  -- chroma gain, 32 = 1x
  signal s_qbias : signed(18 downto 0) := (others => '0');      -- 512*(32-cg)
  signal s_osat  : unsigned(7 downto 0) := to_unsigned(128, 8); -- 128 = 1x (max)

  -- Palette entries (decision + display), rebuilt from the controls
  type t_pe4 is array(0 to 3) of t_pal_entry;
  signal s_pe    : t_pe4;
  signal s_bg    : t_pal_entry;   -- composite nibble-0 background

  -- Native CGA block (virtual units): 6x5, 3x5 in the 640-dot modes
  signal s_nat_h   : unsigned(2 downto 0) := to_unsigned(6, 3);

  -- Resolution scaling (v2.0.9): block sizes are in virtual 1080-line units,
  -- stepped per pixel (x, half units: 2/3/4 = 1.0/1.5/2.0) and per field
  -- line (y, Q4.8) from the video timing ID.  1.0 / 1.0 at 1080p.
  signal s_xs      : unsigned(2 downto 0)  := to_unsigned(2, 3);
  signal s_ys      : unsigned(11 downto 0) := to_unsigned(256, 12);
  signal s_ys3, s_ys5 : unsigned(13 downto 0) := (others => '0');
  signal s_hgrain  : std_logic := '0';  -- blocks < 1.5 px wide
  signal s_vgrain  : std_logic := '0';  -- block rows < 1.5 lines tall
  signal s_vq25    : std_logic := '0';  -- block rows < 2.5 lines tall

  -- Cell sizing (registered)
  signal s_h_size  : unsigned(4 downto 0) := to_unsigned(6, 5);
  signal s_v_size  : unsigned(4 downto 0) := to_unsigned(5, 5);
  signal s_h_shift : unsigned(2 downto 0) := to_unsigned(2, 3);
  signal s_acc_lim : unsigned(4 downto 0) := to_unsigned(4, 5);

  -- Cell tracking
  signal s_cell_x   : unsigned(4 downto 0)  := (others => '0');  -- pixel # in cell
  signal s_cell_xh  : unsigned(5 downto 0)  := (others => '0');  -- virtual x in cell, half units
  signal s_hth      : unsigned(5 downto 0)  := to_unsigned(10, 6); -- 2 * h_size - x step
  signal s_cell_orgv : unsigned(10 downto 0) := (others => '0'); -- cell origin, virtual units
  signal s_vy       : unsigned(19 downto 0) := (others => '0');  -- virtual y, Q.8
  signal s_vyl      : unsigned(13 downto 0) := (others => '0');  -- virtual y in cell row, Q.8
  signal s_row_new  : std_logic := '1';                          -- first line of a cell row
  signal s_cell_col : unsigned(10 downto 0) := (others => '0');
  signal s_cell_row : unsigned(7 downto 0)  := (others => '0');
  signal s_line_act : std_logic := '0';
  signal s_act_row  : unsigned(10 downto 0) := (others => '0');
  signal s_saw_act  : std_logic := '0';
  signal s_fcount   : unsigned(6 downto 0) := (others => '0');

  signal s_acc_y, s_acc_u, s_acc_v : unsigned(13 downto 0) := (others => '0');
  signal s_use_avg : std_logic := '0';

  -- Power-up: Hold waits out the first fields (plain decisions)
  signal s_boot     : unsigned(1 downto 0) := (others => '0');

  -- Hold (diag2): controls, margins, block addressing
  signal s_hold_act : std_logic := '0';   -- Hold on, booted, last field fit
  signal s_swap     : std_logic := '0';   -- code = entry bit 1 (pal 1/2, 4 colours)
  signal s_mn       : unsigned(6 downto 0) := to_unsigned(2, 7);   -- Nearest margin
  signal s_b1p, s_b2p, s_b3p : unsigned(9 downto 0) := (others => '0');  -- border + ML
  signal s_b1m, s_b2m, s_b3m : unsigned(9 downto 0) := (others => '0');  -- border - ML
  signal s_stride   : unsigned(10 downto 0) := to_unsigned(320, 11); -- blocks per line
  signal s_row_base : unsigned(19 downto 0) := (others => '0');
  signal s_bidx1    : unsigned(19 downto 0) := (others => '0');
  signal s_bcok1    : std_logic := '0';   -- column < stride
  signal s_fend     : std_logic := '0';   -- field-end pulse
  signal s_hfit     : std_logic := '0';   -- last field's blocks all fit
  signal s_hover    : std_logic := '0';   -- this field addressed past the store

  -- Per-column buffer (index, or composite nibble)
  type t_pidx_buf is array(0 to C_MAX_COLS - 1) of unsigned(3 downto 0);
  signal s_pidx_buf : t_pidx_buf := (others => "0000");
  signal s_buf_we    : std_logic := '0';
  signal s_buf_waddr : unsigned(10 downto 0) := (others => '0');
  signal s_buf_wdata : unsigned(3 downto 0) := (others => '0');
  signal s_buf_raddr : unsigned(10 downto 0) := (others => '0');
  signal s_buf_rdata : unsigned(3 downto 0) := (others => '0');
  signal s_bufq, s_bufq2 : unsigned(3 downto 0) := (others => '0');
  signal s_nib       : unsigned(2 downto 0) := (others => '0');

  -- Match pipeline
  signal s_bay_d1   : unsigned(3 downto 0) := (others => '0');
  signal s_match_y, s_match_u, s_match_v : unsigned(9 downto 0) := (others => '0');
  signal s_dith2, s_dith3, s_dith4 : signed(10 downto 0) := (others => '0');
  signal s_yprod    : unsigned(16 downto 0) := (others => '0');
  signal s_uprod, s_vprod : unsigned(17 downto 0) := (others => '0');
  signal s_ycon, s_ucon4, s_vcon4 : unsigned(9 downto 0) := (others => '0');
  signal s_ya5, s_ya6 : signed(11 downto 0) := (others => '0');
  signal s_uc5, s_vc5, s_uc6, s_vc6, s_uc7, s_vc7 : unsigned(9 downto 0) := (others => '0');
  signal s_ym7 : unsigned(9 downto 0) := (others => '0');

  type t_dist_arr is array(0 to 3) of unsigned(6 downto 0);
  signal s_dist     : t_dist_arr := (others => (others => '0'));

  signal s_chal      : unsigned(1 downto 0) := (others => '0');
  signal s_cdist     : unsigned(6 downto 0) := (others => '0');  -- best distance (Nearest)
  signal s_lz8       : unsigned(1 downto 0) := (others => '0');  -- luma zone (rank)
  signal s_ndn8, s_nup8 : std_logic := '0';                      -- within ML of the lower / upper border
  signal s_hds       : unsigned(6 downto 0) := (others => '0');  -- distance of the stored-code class min
  signal s_hes       : unsigned(1 downto 0) := (others => '0');  -- its entry
  signal s_lcode9    : std_logic := '0';

  -- Hold store (diag2): 32768x2 + 2048x2, one bit per block
  type t_hold_a is array(0 to 32767) of std_logic_vector(1 downto 0);
  type t_hold_b is array(0 to 2047)  of std_logic_vector(1 downto 0);
  signal s_hram_a : t_hold_a := (others => "00");
  signal s_hram_b : t_hold_b := (others => "00");
  signal s_hqa, s_hqb, s_hqa2, s_hqb2 : std_logic_vector(1 downto 0) := "00";
  signal s_hwd   : std_logic_vector(1 downto 0) := "00";
  signal s_hwa   : unsigned(14 downto 0) := (others => '0');
  signal s_hwe_a, s_hwe_b : std_logic := '0';
  type t_hb_arr is array(2 to 9) of unsigned(16 downto 0);
  type t_hw_arr is array(4 to 9) of std_logic_vector(1 downto 0);
  signal s_hb    : t_hb_arr := (others => (others => '0'));   -- block index
  signal s_hok   : std_logic_vector(2 to 9) := (others => '0');  -- block has a bit
  signal s_hw    : t_hw_arr := (others => "00");               -- its store word
  signal s_hs    : std_logic_vector(4 to 9) := (others => '0');  -- its stored bit

  -- write-side delay chains (index = stage)
  -- (stage 1 is driven by p_t1, so it gets its own signals: one driver
  -- per signal, or GHDL resolves the arrays to 'X')
  type t_col_arr  is array(2 to 9) of unsigned(10 downto 0);
  signal s_we1   : std_logic := '0';
  signal s_wcol1 : unsigned(10 downto 0) := (others => '0');
  signal s_we    : std_logic_vector(2 to 9) := (others => '0');
  signal s_wcol  : t_col_arr := (others => (others => '0'));

  -- Snow hash stages
  signal s_sh1, s_sh2, s_sh3 : unsigned(23 downto 0) := (others => '0');

  -- Display
  signal s_disp_y, s_disp_u, s_disp_v : unsigned(9 downto 0) := (others => '0');
  signal s_t4_su_prod, s_t4_sv_prod : signed(20 downto 0) := (others => '0');
  signal s_t4_y     : unsigned(9 downto 0) := (others => '0');
  signal s_out_y, s_out_u, s_out_v : unsigned(9 downto 0) := (others => '0');

  -- ==========================================================================
  -- Smooth (S11, diag): column one-poles ahead of the cell average
  -- ==========================================================================
  signal s_smooth : std_logic := '1';
  signal s_klt    : std_logic_vector(3 downto 0) := (others => '0');
  signal s_sk     : unsigned(2 downto 0) := (others => '0');  -- pole shift, 0 = bypass
  signal s_srk    : unsigned(3 downto 0) := to_unsigned(2, 4); -- column-sum start: 2 + 2^(k-1)
  signal s_sm_on  : std_logic := '0';   -- Smooth and k /= 0
  signal s_sm_use : std_logic := '0';   -- ... and not the field's first line

  -- column state, average x 4 (12 bits): Y per 2-px column, U & V per 4-px
  type t_sy_ram  is array(0 to 1023) of std_logic_vector(11 downto 0);
  type t_suv_ram is array(0 to 511)  of std_logic_vector(23 downto 0);
  signal s_sy_ram  : t_sy_ram  := (others => x"100");      -- black 64
  signal s_suv_ram : t_suv_ram := (others => x"800800");   -- neutral 512
  attribute no_rw_check : boolean;
  attribute no_rw_check of s_sy_ram  : signal is true;
  attribute no_rw_check of s_suv_ram : signal is true;
  attribute no_rw_check of s_hram_a  : signal is true;
  attribute no_rw_check of s_hram_b  : signal is true;
  signal s_sy_ra   : unsigned(9 downto 0);
  signal s_suv_ra  : unsigned(8 downto 0);
  signal s_sy_q    : std_logic_vector(11 downto 0) := x"100";
  signal s_suv_q   : std_logic_vector(23 downto 0) := x"800800";
  signal s_sy_we, s_suv_we : std_logic := '0';
  signal s_sy_wa   : unsigned(9 downto 0) := (others => '0');
  signal s_suv_wa  : unsigned(8 downto 0) := (others => '0');
  signal s_sy_wd   : std_logic_vector(11 downto 0) := x"100";
  signal s_suv_wd  : std_logic_vector(23 downto 0) := x"800800";

  signal s_sgap  : unsigned(10 downto 0) := (others => '0');
  signal s_stop  : std_logic := '0';    -- the field's first active line
  signal s_spav  : std_logic := '0';
  signal s_spx   : unsigned(10 downto 0) := (others => '0');            -- pixel x
  signal s_sxa   : unsigned(10 downto 0) := to_unsigned(2, 11);         -- x + 2 (read ahead)
  -- stream: state of the CURRENT pixel's column, previous line
  signal s_sty, s_stu, s_stv : unsigned(11 downto 0) := (others => '0');
  signal s_cay, s_cau, s_cav : unsigned(12 downto 0) := (others => '0'); -- column sums
  -- read-modify-write pipelines (stage 1 sum + old, 2 new - old, 3 step, 4 write)
  signal py_s1, py_o1, py_n2, py_o2, py_w3 : unsigned(11 downto 0) := (others => '0');
  signal pu_s1, pu_o1, pu_n2, pu_o2, pu_w3 : unsigned(11 downto 0) := (others => '0');
  signal pv_s1, pv_o1, pv_n2, pv_o2, pv_w3 : unsigned(11 downto 0) := (others => '0');
  signal py_d2, pu_d2, pv_d2 : signed(12 downto 0) := (others => '0');
  signal py_c1, py_c2, py_c3 : unsigned(9 downto 0) := (others => '0');
  signal pc_c1, pc_c2, pc_c3 : unsigned(8 downto 0) := (others => '0');
  signal py_v1, py_v2, py_v3, pc_v1, pc_v2, pc_v3 : std_logic := '0';
  signal ps_t1, ps_t2 : std_logic := '0';

begin

  -- ==========================================================================
  -- Controls: decode, palette entries, per-frame constants, change flags.
  -- ==========================================================================
  p_ctl : process(clk)
    variable v_r0, v_r1, v_r2, v_r7 : unsigned(9 downto 0);
    variable v_mode  : unsigned(2 downto 0);
    variable v_ink4  : unsigned(3 downto 0);
    variable v_fg4   : unsigned(3 downto 0);
    variable v_pal   : unsigned(1 downto 0);
    variable v_i1, v_i2, v_i3 : integer range 0 to 15;
    variable v_luma  : std_logic;
    variable v_c     : unsigned(9 downto 0);
    variable v_cg    : unsigned(7 downto 0);
  begin
    if rising_edge(clk) then
      v_r0 := unsigned(registers_in(0));
      v_r1 := unsigned(registers_in(1));
      v_r2 := unsigned(registers_in(2));
      v_r7 := unsigned(registers_in(7));

      -- Labelled defaults: at program load the firmware writes the
      -- initial_value_label's INDEX (0..N-1) into the register, not a
      -- 0..1023 position (HW-measured 2026-10-02), so a value below the
      -- label count is taken as the label index itself.
      -- K1 Mode: 5 labels
      if    v_r0 < 5   then v_mode := v_r0(2 downto 0);
      elsif v_r0 < 205 then v_mode := "000";
      elsif v_r0 < 410 then v_mode := "001";
      elsif v_r0 < 615 then v_mode := "010";
      elsif v_r0 < 820 then v_mode := "011";
      else                  v_mode := "100";
      end if;
      s_mode <= v_mode;

      -- diag2: switch 7 is Hold, switch 9 Hold Amt (Scanlines tied Off)
      s_hold_on    <= registers_in(6)(0);
      s_intens     <= registers_in(6)(1);
      s_hold_hi    <= registers_in(6)(2);
      s_scanlines  <= '0';
      s_color_mode <= registers_in(6)(3);
      -- diag: switch 11 is Smooth; Snow tied Off (it adds flicker by design)
      s_snow_on    <= '0';
      s_smooth     <= registers_in(6)(4);
      if unsigned(registers_in(5)) < 8 then                  -- K6: 8 labels
        s_ink3     <= unsigned(registers_in(5)(2 downto 0));
      else
        s_ink3     <= unsigned(registers_in(5)(9 downto 7));
      end if;
      s_contrast   <= unsigned(registers_in(3));
      s_color      <= unsigned(registers_in(4));

      -- P12 Dither (deadband at the bottom so pot noise can't flip modes)
      s_damp <= v_r7(9 downto 2);
      if v_r7 >= 32 then s_dith_on <= '1'; else s_dith_on <= '0'; end if;

      -- K2/K3: 5 labels  2x / 4x / CGA / 8x / 16x.  No Off: 1-px cells with
      -- dither on showed noisy colour bars on HDMI (cause not found).
      if    v_r1 < 5   then s_hcode <= v_r1(2 downto 0) + 1;
      elsif v_r1 < 205 then s_hcode <= "001";
      elsif v_r1 < 410 then s_hcode <= "010";
      elsif v_r1 < 615 then s_hcode <= "011";
      elsif v_r1 < 820 then s_hcode <= "100";
      else                  s_hcode <= "101";
      end if;
      if    v_r2 < 5   then s_vcode <= v_r2(2 downto 0) + 1;
      elsif v_r2 < 205 then s_vcode <= "001";
      elsif v_r2 < 410 then s_vcode <= "010";
      elsif v_r2 < 615 then s_vcode <= "011";
      elsif v_r2 < 820 then s_vcode <= "100";
      else                  s_vcode <= "101";
      end if;

      -- Native CGA block: 320 (or 640) columns x 200 rows of the 1080p
      -- raster, in virtual units (6x5 / 3x5), so it keeps its size relative
      -- to the screen height in every mode.
      if s_is_comp = '1' or s_mode = "011" then s_nat_h <= "011";  -- 3
      else                                      s_nat_h <= "110";  -- 6
      end if;

      -- Resolution scaling: per-mode steps (constant within a mode).
      s_xs  <= f_vstep_x(registers_in(8)(3 downto 0));
      s_ys  <= f_vstep_y(registers_in(8)(3 downto 0));
      s_ys3 <= resize(s_ys, 14) + shift_left(resize(s_ys, 14), 1);
      s_ys5 <= resize(s_ys, 14) + shift_left(resize(s_ys, 14), 2);

      -- H size (virtual units)
      case s_hcode is
        when "000" | "001" => s_h_size <= to_unsigned(2, 5);
        when "010" => s_h_size <= to_unsigned(4, 5);
        when "100" => s_h_size <= to_unsigned(8, 5);
        when "101" => s_h_size <= to_unsigned(16, 5);
        when others => s_h_size <= resize(s_nat_h, 5);
      end case;
      -- Averaged samples per cell: the largest power of 2 that fits in the
      -- narrowest cell of this mode (cells alternate widths when the size
      -- isn't a whole number of pixels): 1080p h px, 720p h/1.5, SD h/2.
      case s_h_size(4 downto 1) is
        when "0001" =>                                   -- 2 / 3
          if s_xs = 2 or (s_xs = 3 and s_h_size(0) = '1') then
            s_h_shift <= "001";
          else
            s_h_shift <= "000";
          end if;
        when "0010" | "0011" =>                          -- 4 / 6
          if s_xs = 2 or (s_xs = 3 and s_h_size(1) = '1') then
            s_h_shift <= "010";
          else
            s_h_shift <= "001";
          end if;
        when "0100" =>                                   -- 8
          if s_xs = 2 then s_h_shift <= "011"; else s_h_shift <= "010"; end if;
        when others =>                                   -- 16
          if s_xs = 2 then s_h_shift <= "100"; else s_h_shift <= "011"; end if;
      end case;
      s_acc_lim <= shift_left(to_unsigned(1, 5), to_integer(s_h_shift));
      s_hth     <= (s_h_size & '0') - s_xs;

      -- Thin-block classes (real size = virtual size / step): Bayer grain
      -- and scanline style follow the block's size in pixels / lines.
      -- Never at 1080p (blocks >= 2 px), so 1080p is unchanged.
      if resize(s_h_size & "00", 8) < resize(s_xs, 8) + shift_left(resize(s_xs, 8), 1) then
        s_hgrain <= '1';
      else
        s_hgrain <= '0';
      end if;
      if (s_v_size & "000000000") < s_ys3 then s_vgrain <= '1'; else s_vgrain <= '0'; end if;
      if (s_v_size & "000000000") < s_ys5 then s_vq25   <= '1'; else s_vq25   <= '0'; end if;

      -- Smooth (diag): pole shift from the block-row height in field lines
      -- (h = V * 256 / ys): h < 3 -> 0 (bypass), < 4 -> 1, < 8 -> 2,
      -- < 16 -> 3, else 4, so 2^k <= h (the pole reaches about one row).
      -- Column-sum start 2 + 2^(k-1): +2 rounds the >> 2 read-out, 2^(k-1)
      -- centres the pole's truncation.  Constant within a mode.
      if resize(s_v_size & "00000000", 16) < resize(s_ys3, 16) then s_klt(0) <= '1'; else s_klt(0) <= '0'; end if;
      if resize(s_v_size & "00000000", 16) < shift_left(resize(s_ys, 16), 2) then s_klt(1) <= '1'; else s_klt(1) <= '0'; end if;
      if resize(s_v_size & "00000000", 16) < shift_left(resize(s_ys, 16), 3) then s_klt(2) <= '1'; else s_klt(2) <= '0'; end if;
      if resize(s_v_size & "00000000", 16) < shift_left(resize(s_ys, 16), 4) then s_klt(3) <= '1'; else s_klt(3) <= '0'; end if;
      if    s_klt(0) = '1' then s_sk <= to_unsigned(0, 3); s_srk <= to_unsigned(2, 4);
      elsif s_klt(1) = '1' then s_sk <= to_unsigned(1, 3); s_srk <= to_unsigned(3, 4);
      elsif s_klt(2) = '1' then s_sk <= to_unsigned(2, 3); s_srk <= to_unsigned(4, 4);
      elsif s_klt(3) = '1' then s_sk <= to_unsigned(3, 3); s_srk <= to_unsigned(6, 4);
      else                      s_sk <= to_unsigned(4, 3); s_srk <= to_unsigned(10, 4);
      end if;
      if s_smooth = '1' and s_sk /= 0 then s_sm_on <= '1'; else s_sm_on <= '0'; end if;

      case s_vcode is
        when "000" => s_v_size <= to_unsigned(1, 5);
        when "001" => s_v_size <= to_unsigned(2, 5);
        when "010" => s_v_size <= to_unsigned(4, 5);
        when "100" => s_v_size <= to_unsigned(8, 5);
        when "101" => s_v_size <= to_unsigned(16, 5);
        when others => s_v_size <= to_unsigned(5, 5);
      end case;

      -- Mode flags
      if s_mode = "100" then s_is_comp <= '1'; else s_is_comp <= '0'; end if;
      if s_mode(2) = '1' or s_mode = "011" then s_zone2 <= '1'; else s_zone2 <= '0'; end if;
      if s_mode = "100" or s_color_mode = '1' then v_luma := '1'; else v_luma := '0'; end if;
      s_luma_on <= v_luma;
      s_pal2    <= s_mode(1 downto 0);

      -- Palette entries.  Ink = RGBI colour with the intensity switch as I.
      -- Black ink stays black at High intensity (RGBI 8 = dark grey read as
      -- a washed-out black on hardware); the other inks take the I bit.
      if s_ink3 = "000" then v_ink4 := "0000";
      else                   v_ink4 := s_intens & s_ink3;
      end if;
      if s_ink3 = "000" then v_fg4 := s_intens & "111";  -- mono: Black ink -> gray/white
      else                   v_fg4 := v_ink4;
      end if;
      v_pal := s_mode(1 downto 0);
      if s_intens = '0' then
        case v_pal is
          when "00"   => v_i1 := 4;  v_i2 := 2;  v_i3 := 6;    -- red green brown
          when "01"   => v_i1 := 3;  v_i2 := 5;  v_i3 := 7;    -- cyan magenta gray
          when others => v_i1 := 3;  v_i2 := 4;  v_i3 := 7;    -- cyan red gray
        end case;
      else
        case v_pal is
          when "00"   => v_i1 := 12; v_i2 := 10; v_i3 := 14;
          when "01"   => v_i1 := 11; v_i2 := 13; v_i3 := 15;
          when others => v_i1 := 11; v_i2 := 12; v_i3 := 15;
        end case;
      end if;
      if s_mode(2) = '1' or s_mode = "011" then
        -- mono / composite: {black, fg, black, fg}
        s_pe(0) <= C_RGBI(0);
        s_pe(1) <= C_RGBI(to_integer(v_fg4));
        s_pe(2) <= C_RGBI(0);
        s_pe(3) <= C_RGBI(to_integer(v_fg4));
      else
        s_pe(0) <= C_RGBI(to_integer(v_ink4));
        s_pe(1) <= C_RGBI(v_i1);
        s_pe(2) <= C_RGBI(v_i2);
        s_pe(3) <= C_RGBI(v_i3);
      end if;
      s_bg <= C_RGBI(to_integer(v_ink4));

      -- Contrast pivots at mid-grey 502; 50% = unity.  ycon =
      -- (y*c7 + 502*(64-c7)) >> 6, bias built one add per stage.
      s_c7      <= s_contrast(9 downto 3);
      s_c64     <= to_signed(64, 8) - signed('0' & s_c7);
      s_cbias_a <= shift_left(resize(s_c64, 18), 9) - shift_left(resize(s_c64, 18), 3);
      s_cbias   <= s_cbias_a - shift_left(resize(s_c64, 18), 1);

      -- Color (K5).  Nearest decisions: input chroma gain before matching,
      -- 0..1x below 50%, 1..5x above.  Luma decisions: palette saturation.
      v_c := s_color;
      if v_c(9) = '0' then v_cg := "000" & v_c(8 downto 4);
      else                 v_cg := to_unsigned(32, 8) + ('0' & v_c(8 downto 2));
      end if;
      if s_luma_on = '1' then
        -- Palette saturation 0..1x: the CGA colours already sit on the RGB
        -- gamut edge, so anything above 1x only pushed chroma onto the
        -- rails (light cyan Cr -> code 0) = glitch bars on hardware.
        s_cg <= to_unsigned(32, 8);
        if s_color >= 1016 then s_osat <= to_unsigned(128, 8);
        else                    s_osat <= "0" & s_color(9 downto 3);
        end if;
      else
        s_cg   <= v_cg;
        s_osat <= to_unsigned(128, 8);
      end if;
      s_qbias <= shift_left(to_signed(32, 19) - signed(resize(s_cg, 19)), 9);

      -- Hold (diag2).  Margins: Luma ML codes of the dithered, contrast-
      -- scaled luma around the zone borders 283 / 502 / 721 (Low 12, High
      -- 30); Nearest MN units of the 5-bit distance (Low 2, High 5).
      if s_hold_hi = '1' then
        s_mn  <= to_unsigned(5, 7);
        s_b1p <= to_unsigned(283 + 30, 10); s_b1m <= to_unsigned(283 - 30, 10);
        s_b2p <= to_unsigned(502 + 30, 10); s_b2m <= to_unsigned(502 - 30, 10);
        s_b3p <= to_unsigned(721 + 30, 10); s_b3m <= to_unsigned(721 - 30, 10);
      else
        s_mn  <= to_unsigned(2, 7);
        s_b1p <= to_unsigned(283 + 12, 10); s_b1m <= to_unsigned(283 - 12, 10);
        s_b2p <= to_unsigned(502 + 12, 10); s_b2m <= to_unsigned(502 - 12, 10);
        s_b3p <= to_unsigned(721 + 12, 10); s_b3m <= to_unsigned(721 - 12, 10);
      end if;
      -- code = low bit of the luma rank: entry bit 0, or bit 1 for the
      -- 4-colour palettes 1 / 2 whose middle pair is swapped in luma order
      if s_pal2 /= "00" and s_zone2 = '0' then s_swap <= '1'; else s_swap <= '0'; end if;
      -- blocks per line: 1920 virtual units (1080 / 720), 1440 at SD
      if s_xs = 4 then
        case s_h_size is
          when "00010" => s_stride <= to_unsigned(720, 11);
          when "00011" => s_stride <= to_unsigned(480, 11);
          when "00100" => s_stride <= to_unsigned(360, 11);
          when "00110" => s_stride <= to_unsigned(240, 11);
          when "01000" => s_stride <= to_unsigned(180, 11);
          when others  => s_stride <= to_unsigned(90, 11);
        end case;
      else
        case s_h_size is
          when "00010" => s_stride <= to_unsigned(960, 11);
          when "00011" => s_stride <= to_unsigned(640, 11);
          when "00100" => s_stride <= to_unsigned(480, 11);
          when "00110" => s_stride <= to_unsigned(320, 11);
          when "01000" => s_stride <= to_unsigned(240, 11);
          when others  => s_stride <= to_unsigned(120, 11);
        end case;
      end if;
      if s_hold_on = '1' and s_boot = "11" and s_hfit = '1' then
        s_hold_act <= '1';
      else
        s_hold_act <= '0';
      end if;
    end if;
  end process p_ctl;

  -- ==========================================================================
  -- T1: input register, cell tracking, accumulator, raster measurement.
  -- ==========================================================================
  p_t1 : process(clk)
    variable v_at_cell_end : boolean;
    variable v_bc, v_br : unsigned(1 downto 0);
    variable v_iy, v_iu, v_iv : unsigned(9 downto 0);
  begin
    if rising_edge(clk) then
      s_avid_sr(0)  <= data_in.avid;
      s_hsync_sr(0) <= data_in.hsync_n;
      s_vsync_sr(0) <= data_in.vsync_n;
      s_field_sr(0) <= data_in.field_n;
      for i in 1 to C_LATENCY - 1 loop
        s_avid_sr(i)  <= s_avid_sr(i - 1);
        s_hsync_sr(i) <= s_hsync_sr(i - 1);
        s_vsync_sr(i) <= s_vsync_sr(i - 1);
        s_field_sr(i) <= s_field_sr(i - 1);
      end loop;
      s_in <= data_in;

      s_prev_hsync_n <= data_in.hsync_n;
      s_prev_vsync_n <= data_in.vsync_n;

      v_at_cell_end := false;
      s_fend        <= '0';

      if data_in.avid = '1' then
        s_line_act <= '1';
        s_saw_act  <= '1';
        -- Virtual x within the cell (half units): this pixel ends its cell
        -- when the next one starts at or past the cell size.  At 1080p the
        -- step is 1 unit and this is the old "cell_x = size - 1" test.
        if s_cell_xh >= s_hth then              -- xh + step >= 2 * size
          s_cell_x    <= (others => '0');
          s_cell_xh   <= s_cell_xh - s_hth;
          v_at_cell_end := true;
          s_cell_col  <= s_cell_col + 1;
          s_cell_orgv <= s_cell_orgv + s_h_size;
        else
          s_cell_x    <= s_cell_x + 1;
          s_cell_xh   <= s_cell_xh + s_xs;
        end if;

        -- Average the first acc_lim (power of 2) pixels of the cell: raw
        -- pixels, or (Smooth, diag) this pixel's column state from the
        -- previous line (average x 4 -> 10 bits)
        if s_sm_use = '1' then
          v_iy := s_sty(11 downto 2);
          v_iu := s_stu(11 downto 2);
          v_iv := s_stv(11 downto 2);
        else
          v_iy := unsigned(data_in.y);
          v_iu := unsigned(data_in.u);
          v_iv := unsigned(data_in.v);
        end if;
        if s_row_new = '1' then
          if s_cell_x = 0 then
            s_acc_y <= resize(v_iy, 14);
            s_acc_u <= resize(v_iu, 14);
            s_acc_v <= resize(v_iv, 14);
          elsif s_cell_x < s_acc_lim then
            s_acc_y <= s_acc_y + resize(v_iy, 14);
            s_acc_u <= s_acc_u + resize(v_iu, 14);
            s_acc_v <= s_acc_v + resize(v_iv, 14);
          end if;
        end if;
      end if;

      if data_in.hsync_n = '0' and s_prev_hsync_n = '1' then
        s_cell_x    <= (others => '0');
        s_cell_xh   <= (others => '0');
        s_cell_orgv <= (others => '0');
        s_cell_col  <= (others => '0');
        -- Active lines only advance the row phase (interlace-safe), by one
        -- virtual y step; the cell-row wrap follows in the blanking below.
        if s_line_act = '1' then
          s_act_row <= s_act_row + 1;
          s_vy      <= s_vy + s_ys;
          s_vyl     <= s_vyl + s_ys;
          s_row_new <= '0';
        end if;
        s_line_act <= '0';
      elsif s_line_act = '0' and data_in.avid = '0'
            and s_vyl >= (s_v_size & "00000000") then
        -- Cell-row wrap, one row per blanking clock: a field line can
        -- cross several block rows at SD (2x is under half a field line).
        -- At 1080p this is the old "cell_y = size - 1" wrap, one clock
        -- later and still in the blanking.
        s_vyl      <= s_vyl - (s_v_size & "00000000");
        s_cell_row <= s_cell_row + 1;
        s_row_base <= s_row_base + s_stride;
        s_row_new  <= '1';
      end if;

      if data_in.vsync_n = '0' and s_prev_vsync_n = '1' then
        s_cell_x    <= (others => '0');
        s_cell_xh   <= (others => '0');
        s_cell_orgv <= (others => '0');
        s_cell_col  <= (others => '0');
        s_cell_row  <= (others => '0');
        s_row_base  <= (others => '0');
        s_act_row   <= (others => '0');
        s_line_act  <= '0';
        s_row_new   <= '1';
        -- the bottom field starts half a field step (one frame line) down
        -- (inert on hardware, whose core ties field_n high)
        if data_in.field_n = '0' then
          s_vy  <= resize(s_ys(11 downto 1), 20);
          s_vyl <= resize(s_ys(11 downto 1), 14);
        else
          s_vy  <= (others => '0');
          s_vyl <= (others => '0');
        end if;
        -- Once per field, on the first vsync edge after active video
        -- (analog vsync is serrated): field count, power-up boot, and the
        -- field-end pulse for the Hold store's fit flag.
        if s_saw_act = '1' then
          s_saw_act <= '0';
          s_fcount  <= s_fcount + 1;
          s_fend    <= '1';
          if s_boot /= "11" then
            s_boot <= s_boot + 1;
          end if;
        end if;
      end if;

      if v_at_cell_end and s_row_new = '1' and data_in.avid = '1' then
        s_use_avg <= '1';
        s_we1     <= '1';
        s_wcol1   <= s_cell_col;
        -- Hold store address (diag2): the same block gets the same index
        -- in every field (rows count from the vsync edge, field_n-free)
        s_bidx1   <= s_row_base + resize(s_cell_col, 20);
        if s_cell_col < s_stride then s_bcok1 <= '1'; else s_bcok1 <= '0'; end if;
        -- Dither grain never finer than ~2 px: a 1x1-pixel checkerboard
        -- renders as thick glitch bars on hardware, like other programs'
        -- 1-2 px high-contrast patterns.  (Blocks under 1.5 px / lines:
        -- 2x at 720p and SD, never at 1080p.)
        if s_hgrain = '1' then v_bc := s_cell_col(2 downto 1);
        else                   v_bc := s_cell_col(1 downto 0);
        end if;
        if s_vgrain = '1' then v_br := s_cell_row(2 downto 1);
        else                 v_br := s_cell_row(1 downto 0);
        end if;
        s_bay_d1  <= to_unsigned(C_BAYER(to_integer(v_br & v_bc)), 4);
      else
        s_use_avg <= '0';
        s_we1     <= '0';
        s_wcol1   <= (others => '0');
      end if;
    end if;
  end process p_t1;

  -- ==========================================================================
  -- Match / decision path
  -- ==========================================================================
  p_match : process(clk)
    variable v_sb    : signed(5 downto 0);
    variable v_dp    : signed(14 downto 0);
    variable v_ys    : signed(18 downto 0);
    variable v_us, v_vs : signed(19 downto 0);
    variable v_z, v_zz : unsigned(1 downto 0);
    variable v_min   : unsigned(6 downto 0);
    variable v_chal  : unsigned(1 downto 0);
    variable v_m0, v_m1 : unsigned(6 downto 0);
    variable v_e0, v_e1 : unsigned(1 downto 0);
    variable v_idx   : unsigned(1 downto 0);
    variable v_code, v_cb : std_logic;
    variable v_w     : std_logic_vector(1 downto 0);
    variable v_dn, v_up : std_logic;
    variable v_fit   : std_logic;
  begin
    if rising_edge(clk) then
      -- ---- T1b: average divide / raw select, dither offset; the hold store
      -- is read at this edge (p_hram_a / p_hram_b, read enable = s_we1)
      if s_use_avg = '1' then
        s_match_y <= resize(s_acc_y srl to_integer(s_h_shift), 10);
        s_match_u <= resize(s_acc_u srl to_integer(s_h_shift), 10);
        s_match_v <= resize(s_acc_v srl to_integer(s_h_shift), 10);
      else
        s_match_y <= unsigned(s_in.y);
        s_match_u <= unsigned(s_in.u);
        s_match_v <= unsigned(s_in.v);
      end if;
      -- Bayer offset: (2b - 15) * amp / 16  ->  +-239 codes at 100%
      v_sb := signed('0' & s_bay_d1 & '0') - to_signed(15, 6);
      if s_dith_on = '1' then
        v_dp := v_sb * signed('0' & s_damp);
      else
        v_dp := (others => '0');
      end if;
      s_dith2 <= resize(shift_right(v_dp, 4), 11);
      -- block index < 69,632 fits the store; a block addressed past it
      -- marks the field (Hold off next field).  A column past the line's
      -- stride (a long analog line) only goes un-held.
      if s_bidx1(19 downto 17) = "000"
         and (s_bidx1(16) = '0' or s_bidx1(15 downto 12) = "0000") then
        v_fit := '1';
      else
        v_fit := '0';
      end if;
      s_hok(2) <= v_fit and s_bcok1;
      s_hb(2)  <= s_bidx1(16 downto 0);
      if s_fend = '1' then
        s_hfit  <= not s_hover;
        s_hover <= '0';
      elsif s_we1 = '1' and s_bcok1 = '1' and v_fit = '0' then
        s_hover <= '1';
      end if;

      -- ---- T2a: contrast and chroma-gain products; hold words -> fabric
      s_yprod <= s_match_y * s_c7;
      s_uprod <= s_match_u * s_cg;
      s_vprod <= s_match_v * s_cg;
      s_dith3 <= s_dith2;
      s_hqa2  <= s_hqa;
      s_hqb2  <= s_hqb;

      -- ---- T2c: bias, scale, clamp; the block's stored word and bit
      v_ys := signed(resize(s_yprod, 19)) + resize(s_cbias, 19);
      v_ys := shift_right(v_ys, 6);
      if    v_ys < 0    then s_ycon <= (others => '0');
      elsif v_ys > 1023 then s_ycon <= to_unsigned(1023, 10);
      else                   s_ycon <= unsigned(v_ys(9 downto 0));
      end if;
      v_us := shift_right(signed(resize(s_uprod, 20)) + resize(s_qbias, 20), 5);
      v_vs := shift_right(signed(resize(s_vprod, 20)) + resize(s_qbias, 20), 5);
      if    v_us < 0    then s_ucon4 <= (others => '0');
      elsif v_us > 1023 then s_ucon4 <= to_unsigned(1023, 10);
      else                   s_ucon4 <= unsigned(v_us(9 downto 0));
      end if;
      if    v_vs < 0    then s_vcon4 <= (others => '0');
      elsif v_vs > 1023 then s_vcon4 <= to_unsigned(1023, 10);
      else                   s_vcon4 <= unsigned(v_vs(9 downto 0));
      end if;
      s_dith4 <= s_dith3;
      if s_hb(3)(16) = '0' then v_w := s_hqa2; else v_w := s_hqb2; end if;
      s_hw(4) <= v_w;
      if s_hb(3)(16) = '0' then
        if s_hb(3)(15) = '1' then s_hs(4) <= v_w(1); else s_hs(4) <= v_w(0); end if;
      else
        if s_hb(3)(11) = '1' then s_hs(4) <= v_w(1); else s_hs(4) <= v_w(0); end if;
      end if;

      -- ---- T2d: dither added (no value snap: Stability is removed)
      s_ya5 <= signed(resize(s_ycon, 12)) + resize(s_dith4, 12);
      s_uc5 <= s_ucon4;
      s_vc5 <= s_vcon4;

      -- ---- T2e
      s_ya6 <= s_ya5;
      s_uc6 <= s_uc5;
      s_vc6 <= s_vc5;

      -- ---- T2f: clamp the match luma
      if    s_ya6 < 0    then s_ym7 <= (others => '0');
      elsif s_ya6 > 1023 then s_ym7 <= to_unsigned(1023, 10);
      else                    s_ym7 <= unsigned(s_ya6(9 downto 0));
      end if;
      s_uc7 <= s_uc6;
      s_vc7 <= s_vc6;

      -- ---- T2g: four palette distances, luma zone, and (Hold) whether the
      -- luma sits within the margin above / below a zone border
      for i in 0 to 3 loop
        s_dist(i) <= f_dist(s_ym7, s_uc7, s_vc7, s_pe(i).y, s_pe(i).u, s_pe(i).v);
      end loop;
      v_dn := '0';
      v_up := '0';
      if s_zone2 = '1' then
        if s_ym7 >= 502 then s_lz8 <= "01"; else s_lz8 <= "00"; end if;
        if s_ym7 >= 502 and s_ym7 < s_b2p then v_dn := '1'; end if;
        if s_ym7 < 502 and s_ym7 > s_b2m then v_up := '1'; end if;
      else
        if    s_ym7 < 283 then v_z := "00";
        elsif s_ym7 < 502 then v_z := "01";
        elsif s_ym7 < 721 then v_z := "10";
        else                   v_z := "11";
        end if;
        s_lz8      <= v_z;
        if (s_ym7 >= 283 and s_ym7 < s_b1p) or (s_ym7 >= 502 and s_ym7 < s_b2p)
           or (s_ym7 >= 721 and s_ym7 < s_b3p) then
          v_dn := '1';
        end if;
        if (s_ym7 < 283 and s_ym7 > s_b1m) or (s_ym7 < 502 and s_ym7 > s_b2m)
           or (s_ym7 < 721 and s_ym7 > s_b3m) then
          v_up := '1';
        end if;
      end if;
      s_ndn8 <= v_dn;
      s_nup8 <= v_up;

      -- ---- T3a: best colour; nearest colour of each code class; Luma hold
      v_min := s_dist(0); v_chal := "00";
      if s_dist(1) < v_min then v_min := s_dist(1); v_chal := "01"; end if;
      if s_dist(2) < v_min then v_min := s_dist(2); v_chal := "10"; end if;
      if s_dist(3) < v_min then v_min := s_dist(3); v_chal := "11"; end if;
      -- code = low bit of the colour's luma rank: classes {0,1}/{2,3} for
      -- the swapped 4-colour palettes, {0,2}/{1,3} otherwise
      if s_swap = '1' then
        if s_dist(1) < s_dist(0) then v_m0 := s_dist(1); v_e0 := "01"; else v_m0 := s_dist(0); v_e0 := "00"; end if;
        if s_dist(3) < s_dist(2) then v_m1 := s_dist(3); v_e1 := "11"; else v_m1 := s_dist(2); v_e1 := "10"; end if;
      else
        if s_dist(2) < s_dist(0) then v_m0 := s_dist(2); v_e0 := "10"; else v_m0 := s_dist(0); v_e0 := "00"; end if;
        if s_dist(3) < s_dist(1) then v_m1 := s_dist(3); v_e1 := "11"; else v_m1 := s_dist(1); v_e1 := "01"; end if;
      end if;
      if s_hs(8) = '1' then s_hds <= v_m1; s_hes <= v_e1;
      else                  s_hds <= v_m0; s_hes <= v_e0;
      end if;
      -- Luma: a zone whose code differs from the stored bit yields to the
      -- neighbour across the nearer border while within the margin
      v_zz := s_lz8;
      if s_hold_act = '1' and s_hok(8) = '1' and s_lz8(0) /= s_hs(8) then
        if s_ndn8 = '1' then
          v_zz := s_lz8 - 1;
        elsif s_nup8 = '1' then
          v_zz := s_lz8 + 1;
        end if;
      end if;
      if s_luma_on = '1' then
        if s_zone2 = '1' then s_chal <= v_zz; else s_chal <= f_luma_map(s_pal2, v_zz); end if;
        s_cdist <= (others => '0');
      else
        s_chal  <= v_chal;
        s_cdist <= v_min;
      end if;
      s_lcode9 <= v_zz(0);

      -- ---- T3b: Nearest hold, decision; buffer + hold store writes
      if s_luma_on = '1' then
        v_idx  := s_chal;
        v_code := s_lcode9;
      else
        if s_swap = '1' then v_cb := s_chal(1); else v_cb := s_chal(0); end if;
        if s_hold_act = '1' and s_hok(9) = '1' and v_cb /= s_hs(9)
           and resize(s_hds, 8) <= resize(s_cdist, 8) + resize(s_mn, 8) then
          v_idx := s_hes;
        else
          v_idx := s_chal;
        end if;
        if s_swap = '1' then v_code := v_idx(1); else v_code := v_idx(0); end if;
      end if;

      if s_is_comp = '1' then
        -- 4 consecutive dots -> one nibble, written at the group's last dot
        if s_we(9) = '1' then
          s_nib <= s_nib(1 downto 0) & v_idx(0);
        end if;
        if s_we(9) = '1' and s_wcol(9)(1 downto 0) = "11" then
          s_buf_we <= '1';
        else
          s_buf_we <= '0';
        end if;
        s_buf_waddr <= "00" & s_wcol(9)(10 downto 2);
        s_buf_wdata <= s_nib & v_idx(0);
      else
        s_buf_we    <= s_we(9);
        s_buf_waddr <= s_wcol(9);
        s_buf_wdata <= "00" & v_idx;
      end if;

      -- hold store: the block's word with its bit replaced by the shown code
      v_w := s_hw(9);
      if s_hb(9)(16) = '0' then
        if s_hb(9)(15) = '1' then v_w(1) := v_code; else v_w(0) := v_code; end if;
      else
        if s_hb(9)(11) = '1' then v_w(1) := v_code; else v_w(0) := v_code; end if;
      end if;
      s_hwd <= v_w;
      s_hwa <= s_hb(9)(14 downto 0);
      if s_we(9) = '1' and s_hok(9) = '1' and s_hb(9)(16) = '0' then s_hwe_a <= '1'; else s_hwe_a <= '0'; end if;
      if s_we(9) = '1' and s_hok(9) = '1' and s_hb(9)(16) = '1' then s_hwe_b <= '1'; else s_hwe_b <= '0'; end if;

      -- write-side delay chains
      s_we(2)   <= s_we1;
      s_wcol(2) <= s_wcol1;
      for i in 3 to 9 loop
        s_we(i)   <= s_we(i - 1);
        s_wcol(i) <= s_wcol(i - 1);
        s_hb(i)   <= s_hb(i - 1);
        s_hok(i)  <= s_hok(i - 1);
      end loop;
      for i in 5 to 9 loop
        s_hw(i) <= s_hw(i - 1);
        s_hs(i) <= s_hs(i - 1);
      end loop;
    end if;
  end process p_match;

  -- ==========================================================================
  -- Hold store (diag2): one bit per block.  Block b < 65,536 -> RAM A word
  -- b(14:0), bit b(15); b in 65,536 .. 69,631 -> RAM B word b(10:0), bit
  -- b(11).  The two bits of a word belong to blocks 32,768 (A) or 2,048 (B)
  -- apart, so the read-modify-write never meets its partner.  Read once per
  -- block (read enable = the block's T1 pulse), written ~9 clocks later; a
  -- read never addresses the word being written in the same clock.
  -- ==========================================================================
  p_hram_a : process(clk)
  begin
    if rising_edge(clk) then
      if s_hwe_a = '1' then
        s_hram_a(to_integer(s_hwa)) <= s_hwd;
      end if;
      if s_we1 = '1' then
        s_hqa <= s_hram_a(to_integer(s_bidx1(14 downto 0)));
      end if;
    end if;
  end process p_hram_a;

  p_hram_b : process(clk)
  begin
    if rising_edge(clk) then
      if s_hwe_b = '1' then
        s_hram_b(to_integer(s_hwa(10 downto 0))) <= s_hwd;
      end if;
      if s_we1 = '1' then
        s_hqb <= s_hram_b(to_integer(s_bidx1(10 downto 0)));
      end if;
    end if;
  end process p_hram_b;

  -- ==========================================================================
  -- Smooth (S11, diag): column one-poles, beside the cell counters.
  -- Read: the RAM address is the column of pixel x + 2 (combinational; 0 in
  -- the blanking, which serves pixels 0 and 1), EBR read register, fabric
  -- register, so s_st* holds the state of the CURRENT pixel's column as
  -- written on the previous line.  Update on each column's last pixel:
  -- 1 column sum (saturated) + old state, 2 new - old, 3 old + (new - old)
  -- >> k (new itself on the field's first line), 4 write.  The write lands
  -- 4 clocks after the column's last pixel, when the read addresses a column
  -- 2 (U/V) or 3 (Y) ahead: no collision, hence no_rw_check.
  -- ==========================================================================
  s_sy_ra  <= s_sxa(10 downto 1) when data_in.avid = '1' else (others => '0');
  s_suv_ra <= s_sxa(10 downto 2) when data_in.avid = '1' else (others => '0');

  p_sy_ram : process(clk)
  begin
    if rising_edge(clk) then
      if s_sy_we = '1' then
        s_sy_ram(to_integer(s_sy_wa)) <= s_sy_wd;
      end if;
      s_sy_q <= s_sy_ram(to_integer(s_sy_ra));
    end if;
  end process p_sy_ram;

  p_suv_ram : process(clk)
  begin
    if rising_edge(clk) then
      if s_suv_we = '1' then
        s_suv_ram(to_integer(s_suv_wa)) <= s_suv_wd;
      end if;
      s_suv_q <= s_suv_ram(to_integer(s_suv_ra));
    end if;
  end process p_suv_ram;

  p_smooth : process(clk)
    variable v_sy, v_su, v_sv : unsigned(12 downto 0);
    variable v_ey, v_eu, v_ev : signed(12 downto 0);
  begin
    if rising_edge(clk) then
      -- field top: no active video for 1024 clocks (longer than any hblank);
      -- the first active line after it is raw and loads the state
      s_spav <= data_in.avid;
      if data_in.avid = '1' then
        s_sgap <= (others => '0');
      elsif s_sgap(10) = '0' then
        s_sgap <= s_sgap + 1;
      end if;
      if s_sgap(10) = '1' then
        s_stop <= '1';
      elsif s_spav = '1' and data_in.avid = '0' then
        s_stop <= '0';
      end if;
      if s_sm_on = '1' and s_stop = '0' then s_sm_use <= '1'; else s_sm_use <= '0'; end if;

      if data_in.avid = '1' then
        s_spx <= s_spx + 1;
        s_sxa <= s_sxa + 1;
      else
        s_spx <= (others => '0');
        s_sxa <= to_unsigned(2, 11);
      end if;

      -- stream (EBR read register -> fabric)
      s_sty <= unsigned(s_sy_q);
      s_stu <= unsigned(s_suv_q(11 downto 0));
      s_stv <= unsigned(s_suv_q(23 downto 12));

      -- column sums, average x 4 plus the start constant: Y 2 px (2 * y),
      -- U / V 4 px
      if s_spx(0) = '0' then
        v_sy := resize(s_srk, 13) + resize(unsigned(data_in.y) & '0', 13);
      else
        v_sy := s_cay + resize(unsigned(data_in.y) & '0', 13);
      end if;
      if s_spx(1 downto 0) = "00" then
        v_su := resize(s_srk, 13) + resize(unsigned(data_in.u), 13);
        v_sv := resize(s_srk, 13) + resize(unsigned(data_in.v), 13);
      else
        v_su := s_cau + resize(unsigned(data_in.u), 13);
        v_sv := s_cav + resize(unsigned(data_in.v), 13);
      end if;
      s_cay <= v_sy;
      s_cau <= v_su;
      s_cav <= v_sv;

      -- 1: full column sum (saturated to 12 bits), old state, column
      if v_sy(12) = '1' then py_s1 <= (others => '1'); else py_s1 <= v_sy(11 downto 0); end if;
      if v_su(12) = '1' then pu_s1 <= (others => '1'); else pu_s1 <= v_su(11 downto 0); end if;
      if v_sv(12) = '1' then pv_s1 <= (others => '1'); else pv_s1 <= v_sv(11 downto 0); end if;
      py_o1 <= s_sty;
      pu_o1 <= s_stu;
      pv_o1 <= s_stv;
      py_c1 <= s_spx(10 downto 1);
      pc_c1 <= s_spx(10 downto 2);
      if data_in.avid = '1' and s_spx(0) = '1' then py_v1 <= '1'; else py_v1 <= '0'; end if;
      if data_in.avid = '1' and s_spx(1 downto 0) = "11" then pc_v1 <= '1'; else pc_v1 <= '0'; end if;
      ps_t1 <= s_stop;

      -- 2: new - old
      py_d2 <= signed('0' & py_s1) - signed('0' & py_o1);
      pu_d2 <= signed('0' & pu_s1) - signed('0' & pu_o1);
      pv_d2 <= signed('0' & pv_s1) - signed('0' & pv_o1);
      py_n2 <= py_s1; pu_n2 <= pu_s1; pv_n2 <= pv_s1;
      py_o2 <= py_o1; pu_o2 <= pu_o1; pv_o2 <= pv_o1;
      py_c2 <= py_c1; pc_c2 <= pc_c1;
      py_v2 <= py_v1; pc_v2 <= pc_v1;
      ps_t2 <= ps_t1;

      -- 3: one-pole step (stays between old and new: no clamp needed)
      case to_integer(s_sk) is
        when 0 | 1  => v_ey := shift_right(py_d2, 1); v_eu := shift_right(pu_d2, 1); v_ev := shift_right(pv_d2, 1);
        when 2      => v_ey := shift_right(py_d2, 2); v_eu := shift_right(pu_d2, 2); v_ev := shift_right(pv_d2, 2);
        when 3      => v_ey := shift_right(py_d2, 3); v_eu := shift_right(pu_d2, 3); v_ev := shift_right(pv_d2, 3);
        when others => v_ey := shift_right(py_d2, 4); v_eu := shift_right(pu_d2, 4); v_ev := shift_right(pv_d2, 4);
      end case;
      v_ey := signed('0' & py_o2) + v_ey;
      v_eu := signed('0' & pu_o2) + v_eu;
      v_ev := signed('0' & pv_o2) + v_ev;
      if ps_t2 = '1' then
        py_w3 <= py_n2; pu_w3 <= pu_n2; pv_w3 <= pv_n2;
      else
        py_w3 <= unsigned(v_ey(11 downto 0));
        pu_w3 <= unsigned(v_eu(11 downto 0));
        pv_w3 <= unsigned(v_ev(11 downto 0));
      end if;
      py_c3 <= py_c2; pc_c3 <= pc_c2;
      py_v3 <= py_v2; pc_v3 <= pc_v2;

      -- 4: write
      s_sy_we  <= py_v3;
      s_sy_wa  <= py_c3;
      s_sy_wd  <= std_logic_vector(py_w3);
      s_suv_we <= pc_v3;
      s_suv_wa <= pc_c3;
      s_suv_wd <= std_logic_vector(pv_w3) & std_logic_vector(pu_w3);
    end if;
  end process p_smooth;

  -- ==========================================================================
  -- Per-column BRAM (1W1R)
  -- ==========================================================================
  p_buf : process(clk)
  begin
    if rising_edge(clk) then
      if s_buf_we = '1' then
        s_pidx_buf(to_integer(s_buf_waddr)) <= s_buf_wdata;
      end if;
      s_buf_rdata <= s_pidx_buf(to_integer(s_buf_raddr));
    end if;
  end process p_buf;

  s_buf_raddr <= "00" & s_cell_col(10 downto 2) when s_is_comp = '1'
                 else s_cell_col;

  -- ==========================================================================
  -- Display path: buffer read -> fabric registers (+ snow hash) -> palette
  -- lookup -> saturation -> scanlines / blanking gate -> output.
  -- ==========================================================================
  p_disp : process(clk)
    variable v_g    : unsigned(8 downto 0);
    variable v_k    : unsigned(23 downto 0);
    variable v_n    : unsigned(3 downto 0);
    variable v_e    : t_pal_entry;
    variable v_su, v_sv : signed(11 downto 0);
    variable v_sat  : signed(8 downto 0);
  begin
    if rising_edge(clk) then
      s_bufq  <= s_buf_rdata;
      s_bufq2 <= s_bufq;

      -- CGA snow: a hashed 1-in-64 of the character-wide groups (4 cells;
      -- 8 dots in the 640 modes) flash a random colour each field.
      if s_zone2 = '1' then v_g := '0' & s_cell_col(10 downto 3);
      else                  v_g := s_cell_col(10 downto 2);
      end if;
      v_k := s_fcount & s_cell_row & v_g;
      s_sh1 <= v_k + shift_left(v_k, 7);
      s_sh2 <= (s_sh1 xor rotate_left(s_sh1, 13)) + to_unsigned(16#5A3C95#, 24);
      s_sh3 <= s_sh2 + shift_left(s_sh2, 3);

      -- T4a: palette lookup (with snow override)
      v_n := s_bufq2;
      if s_snow_on = '1' and s_sh3(23 downto 18) = "000000" then
        v_n := s_sh3(11 downto 8);
        if s_is_comp = '0' and v_n(1 downto 0) = "00" then
          v_n(1 downto 0) := "11";
        end if;
      end if;
      if s_is_comp = '1' then
        if s_color_mode = '1' then
          v_n := v_n(1 downto 0) & v_n(3 downto 2);   -- burst phase flip
        end if;
        if v_n = "0000" then v_e := s_bg;
        else                 v_e := C_COMPOSITE(to_integer(v_n));
        end if;
      else
        v_e := s_pe(to_integer(v_n(1 downto 0)));
      end if;
      s_disp_y <= v_e.y;
      s_disp_u <= v_e.u;
      s_disp_v <= v_e.v;

      -- T4b: saturation multiply (128 = unity)
      v_su  := signed(resize(s_disp_u, 12)) - to_signed(512, 12);
      v_sv  := signed(resize(s_disp_v, 12)) - to_signed(512, 12);
      v_sat := signed('0' & s_osat);
      s_t4_su_prod <= v_su * v_sat;
      s_t4_sv_prod <= v_sv * v_sat;
      s_t4_y       <= s_disp_y;
    end if;
  end process p_disp;

  p_t5 : process(clk)
    variable v_su_out, v_sv_out : signed(11 downto 0);
    variable v_yd : unsigned(9 downto 0);
    variable v_u, v_v : unsigned(9 downto 0);
    variable v_cu, v_cv : signed(10 downto 0);
    variable v_dim : boolean;
  begin
    if rising_edge(clk) then
      v_su_out := s_t4_su_prod(18 downto 7) + to_signed(512, 12);
      v_sv_out := s_t4_sv_prod(18 downto 7) + to_signed(512, 12);
      -- Legal chroma range only (64..960): rail codes overdrive the encoders.
      if    v_su_out < 64  then v_u := to_unsigned(64, 10);
      elsif v_su_out > 960 then v_u := to_unsigned(960, 10);
      else                      v_u := unsigned(v_su_out(9 downto 0));
      end if;
      if    v_sv_out < 64  then v_v := to_unsigned(64, 10);
      elsif v_sv_out > 960 then v_v := to_unsigned(960, 10);
      else                      v_v := unsigned(v_sv_out(9 downto 0));
      end if;

      -- Scanlines on the CGA line grid: the bottom line of every block row
      -- (a row's first line is the displayed block's last line -- see
      -- header), 50% for tall blocks, 25% for rows under 2.5 lines, and
      -- 25% on alternate lines where rows are under 1.5 lines (the 1-line
      -- dim is pixel scale, so short SD rows get the light style instead
      -- of dark gaps).  Dimming pivots on black (64) / neutral chroma (512).
      if s_vgrain = '1' then
        v_dim := s_act_row(0) = '1';
      else
        v_dim := s_row_new = '1';
      end if;
      v_yd := s_t4_y - 64;
      v_cu := signed(resize(v_u, 11)) - to_signed(512, 11);
      v_cv := signed(resize(v_v, 11)) - to_signed(512, 11);
      if s_scanlines = '1' and v_dim then
        if s_vq25 = '1' then
          v_yd := v_yd - (v_yd srl 2);
          v_cu := v_cu - shift_right(v_cu, 2);
          v_cv := v_cv - shift_right(v_cv, 2);
        else
          v_yd := v_yd srl 1;
          v_cu := shift_right(v_cu, 1);
          v_cv := shift_right(v_cv, 1);
        end if;
      end if;

      -- Blanking gate (latency-aligned avid) + blank the field's first
      -- line, which shows the previous field's bottom row.
      if s_avid_sr(C_LATENCY - 2) = '0' or s_act_row = 0 then
        s_out_y <= to_unsigned(64, 10);
        s_out_u <= to_unsigned(512, 10);
        s_out_v <= to_unsigned(512, 10);
      else
        v_cu := v_cu + to_signed(512, 11);
        v_cv := v_cv + to_signed(512, 11);
        s_out_y <= v_yd + 64;
        s_out_u <= unsigned(v_cu(9 downto 0));
        s_out_v <= unsigned(v_cv(9 downto 0));
      end if;
    end if;
  end process p_t5;

  -- ==========================================================================
  -- Output
  -- ==========================================================================
  s_io_align_in.y <= std_logic_vector(s_out_y);
  s_io_align_in.u <= std_logic_vector(s_out_u);
  s_io_align_in.v <= std_logic_vector(s_out_v);

  s_io_align_in.hsync_n <= s_hsync_sr(C_LATENCY - 1);
  s_io_align_in.vsync_n <= s_vsync_sr(C_LATENCY - 1);
  s_io_align_in.field_n <= s_field_sr(C_LATENCY - 1);
  s_io_align_in.avid    <= s_avid_sr(C_LATENCY - 1);

    -- IO-align pad: video and syncs delayed together, so only the total
    -- latency changes (7 -> 8).
    p_io_align_pad : process(clk)
    begin
        if rising_edge(clk) then
            s_io_align_pad(0) <= s_io_align_in;
        end if;
    end process p_io_align_pad;

    data_out <= s_io_align_pad(0);

end architecture cga_diag2;
