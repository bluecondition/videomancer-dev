-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- This file is part of Videomancer Community Programs.
-- See LICENSE file in the repository root for full license text.
--
-- Lagoon: underwater look filter.
--
-- Incoming video is written into a dual-bank line buffer (from sidewinder)
-- and read back one line later at a horizontally displaced address, then
-- graded blue-green with dancing caustic highlights:
--
--   offset(x,y) = sin(swell) * Waves                     (big per-line swell)
--               + [tri(r1) + tri(r2)/2] * Ripple          (fine 2D interference)
--   caustic     = two triangle waves c1, c2 whose slants cross; the light is
--                 drawn where they cancel, |c1 + c2| < width (K6), which is a
--                 connected net of lines. A sine of each wave's phase bends
--                 the other one (+-1/4 and +-1/8 period) into the curved
--                 cells of light on a pool floor, and the ripple waves add a
--                 small writhe. Each line's caustic phase is seeded
--                 +base_off*fc so the light field SWAYS WITH the
--                 swell-displaced picture.
--   grade       = chroma lerp toward aqua/abyss target, depth-gradient murk
--
-- Controls:
--   K1 Ripple    fine refraction amplitude (two incommensurate triangle
--                waves at ~1.6x frequency ratio -> netting interference)
--   K2 Waves     per-line sine swell amplitude, 0..255 px (at 1080p)
--   K3 Speed     bidirectional, centre detent = frozen; quadratic curve;
--                the same speed in every video format
--   K4 Scale     spatial frequency of ripple/caustics/swell (quadratic)
--   K5 Tint      chroma lerp amount toward the S7 target colour
--   K6 Caustics  width and brightness of the net of light (none .. broad
--                bands; 2x slope, limited to +192)
--   S7 Hue       Aqua / Abyss tint target
--   S8 Glitter   white stars on the crossings of the net, at any K6; where
--                they shine is drawn anew 15 times a second
--   S9 Murk      depth gradient: Y darkens toward screen bottom (max -288),
--                per-line accumulator, resolution-adaptive step
--   S10 Sea      Calm / Storm: swell 3rd harmonic + 1.5x amplitude + 2x rate
--   S11 Prism    chromatic refraction: U and V read the line buffer at
--                their own displaced addresses, split to either side of
--                luma (+-1/2 swell, +-~1.2% of the line width fixed; both
--                follow luma's ripple) -- broad colour fringes that sway
--                with the waves.  Tint is halved while Prism is on so the
--                fringes keep the source colours.  (v1.4.2: v1.4.0's
--                ripple split + 4 px read as a faint smear on HW.)
--                (Replaces v1.3's Bypass, which duplicated Depth = 0.)
--   P12 Depth    how deep: scales ripple, waves, storm chop, prism split,
--                tint, murk, light and glitter together from nothing to full
--                -- the headline fader. There is no dry/wet mix, so no ghost
--                picture halfway.
--
-- Resolution scaling (v1.4.3): ripple, caustics and swell are drawn on a
-- virtual 1080-line canvas, so SD (a 1440-unit 4:3 window) and 720p show
-- the 1080p water at the same size relative to screen height: per-pixel
-- frequencies x xstep (timing ID: 1.0 / 1.5 / 2.0), per-line phases advance
-- once per virtual line crossed (Q4.8 y step per field line, x2 for
-- interlace), ripple/swell/storm/prism amplitudes in pixels / xstep.  1080p
-- is bit-identical to v1.4.2.  Left-fill and murk stay pixel/line based.
--
-- Colour convention: tint targets are stored U/V (Cb/Cr) SWAPPED to match the
-- Videomancer output convention (matching the HW-verified mondrian/prism/CGA
-- palettes). Pre-swap BT.601: Aqua Cb=600 Cr=390, Abyss Cb=690 Cr=465. NOTE:
-- the simulator renders standard BT.601, so tints look warm/olive in sim.
--
-- Implementation notes:
--  * All knob/switch registers are pre-registered every clock (SPI-reg
--    lesson) before any arithmetic sees them.
--  * Wave setup runs in step sequencers during blanking (sidewinder
--    pattern): per-frame = rate/scale curves + temporal phase advance;
--    per-line = swell sine + harmonic multiplies + accumulator seeding.
--  * Per-pixel work is 4 phase accumulators, combinational triangle folds,
--    two sine tables, ONE registered multiply (ripple amplitude), an
--    add / fold for the read address, and a subtract for the light.
--  * Depth: one serial multiplier scales six per-field amounts in the
--    vertical blank; 1023 counts as 1024, so full Depth is exact.
--  * Read address starts at 1 (addr 0 is never written -- the
--    write column counter is one ahead of the data register). LEFT-edge
--    overshoot does not smear the border pixel: each line's average colour
--    (first 64 active pixels, sum >> 6) is latched at hsync and painted
--    into the uncovered strip instead, so the reveal reads as water-toned
--    haze rather than black; caustics/murk/tint still apply on top.
--    Right-edge overshoot reads the picture mirrored at its last column
--    (4 columns early: capture sources are black there). Both strips
--    shrink to nothing when nothing moves the picture.
--
-- Pipeline (rising-edge clocks), latency 16. The line buffer is written as
-- the video arrives; the read side starts 3 clocks later:
--   R1   read column + 4 phase accumulators, line + frame sequencers
--   R2   ripple folds; sine tables addressed by the light phases
--   R3   ripple sum; ripple writhe on the light phases
--   R4   ripple multiply; base read positions (Y, Prism U/V); light bend
--   R5   displaced positions; light folds
--   R6   edge tests + mirrored positions; light sum, glitter test
--   R7   read addresses; |light sum|
--   R8   bank reads registered; light = width - |sum|
--   R9   bank select -> wet pixel; light limit / glitter
--   R10  Y + light - murk
--   R11  saturate; tint products
--   R12  tint sums
--   R13  glitter white, blanking gate, output (clock 16)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture lagoon of program_top is
    -- data_in -> data_out: 16 clocks (a multiple of 4, as the SDK requires);
    -- must match processing_delay_clks in the TOML.
    constant C_PROCESSING_DELAY_CLKS : natural := 16;

    --------------------------------------------------------------------------
    -- Constants
    --------------------------------------------------------------------------
    constant C_DW            : integer := C_VIDEO_DATA_WIDTH;  -- 10
    constant C_Y_AW          : integer := 11;                  -- 2048 (full)
    constant C_UV_AW         : integer := 10;                  -- 1024 (2:1 dec)
    constant C_TOTAL_LATENCY : integer := 16;
    constant C_RD_TAP        : integer := 2;   -- avid delay (3 clocks) of the read side

    -- Left fill takes over for reads of source columns < s_ledge, not just
    -- off-screen reads: capture sources carry a few black blanking-edge
    -- columns, which otherwise show as a black seam between the fill and
    -- the picture. The average window starts past the edge for the same
    -- reason.  On the right the picture is mirrored, from s_marg columns
    -- before its end.  Both strips follow the size of the movement (full
    -- from 6 px on), so a still picture keeps all its columns.
    constant C_LEDGE : integer := 6;
    constant C_RMARG : integer := 4;

    -- light: the net's own bend.  Glitter: white stars on its crossings.
    constant C_SPK_ADD  : unsigned(9 downto 0) := to_unsigned(896, 10);
    constant C_SPK_MAX  : integer := 940;
    constant C_CAUS_LIM : integer := 192;


    -- Tint targets, U/V swapped for hardware (see header).
    constant C_AQUA_U  : unsigned(C_DW - 1 downto 0) := to_unsigned(390, C_DW);
    constant C_AQUA_V  : unsigned(C_DW - 1 downto 0) := to_unsigned(600, C_DW);
    constant C_ABYSS_U : unsigned(C_DW - 1 downto 0) := to_unsigned(465, C_DW);
    constant C_ABYSS_V : unsigned(C_DW - 1 downto 0) := to_unsigned(690, C_DW);

    --------------------------------------------------------------------------
    -- Sine ROM: 256 x signed, value = round(-255*cos(2*pi*i/256)) so index 0
    -- is the wave minimum, matching the triangle fold below.
    --------------------------------------------------------------------------
    type t_sine_rom is array (0 to 255) of integer range -256 to 255;
    constant C_SINE : t_sine_rom := (
        -255, -255, -255, -254, -254, -253, -252, -251,
        -250, -249, -247, -246, -244, -242, -240, -238,
        -236, -233, -231, -228, -225, -222, -219, -215,
        -212, -208, -205, -201, -197, -193, -189, -185,
        -180, -176, -171, -167, -162, -157, -152, -147,
        -142, -136, -131, -126, -120, -115, -109, -103,
         -98,  -92,  -86,  -80,  -74,  -68,  -62,  -56,
         -50,  -44,  -37,  -31,  -25,  -19,  -13,   -6,
           0,    6,   13,   19,   25,   31,   37,   44,
          50,   56,   62,   68,   74,   80,   86,   92,
          98,  103,  109,  115,  120,  126,  131,  136,
         142,  147,  152,  157,  162,  167,  171,  176,
         180,  185,  189,  193,  197,  201,  205,  208,
         212,  215,  219,  222,  225,  228,  231,  233,
         236,  238,  240,  242,  244,  246,  247,  249,
         250,  251,  252,  253,  254,  254,  255,  255,
         255,  255,  255,  254,  254,  253,  252,  251,
         250,  249,  247,  246,  244,  242,  240,  238,
         236,  233,  231,  228,  225,  222,  219,  215,
         212,  208,  205,  201,  197,  193,  189,  185,
         180,  176,  171,  167,  162,  157,  152,  147,
         142,  136,  131,  126,  120,  115,  109,  103,
          98,   92,   86,   80,   74,   68,   62,   56,
          50,   44,   37,   31,   25,   19,   13,    6,
           0,   -6,  -13,  -19,  -25,  -31,  -37,  -44,
         -50,  -56,  -62,  -68,  -74,  -80,  -86,  -92,
         -98, -103, -109, -115, -120, -126, -131, -136,
        -142, -147, -152, -157, -162, -167, -171, -176,
        -180, -185, -189, -193, -197, -201, -205, -208,
        -212, -215, -219, -222, -225, -228, -231, -233,
        -236, -238, -240, -242, -244, -246, -247, -249,
        -250, -251, -252, -253, -254, -254, -255, -255
    );

    --------------------------------------------------------------------------
    -- Resolution scaling (v1.4.3): the water is designed on a virtual
    -- 1080-line canvas.  Per-pixel wave frequencies are scaled by the x step
    -- (virtual units per pixel: 1080 1.0, 720p 1.5, SD 2.0 -- SD shows a
    -- 1440-unit 4:3 window), per-line frequencies by the y step (units per
    -- FIELD line, Q4.8, doubled for interlace: the line phases advance once
    -- per virtual line crossed), and pixel amplitudes (ripple, swell, storm
    -- chop, prism split) by 1/xstep.  At 1080p every step is exactly 1 and
    -- the picture is bit-identical to v1.4.2.
    --------------------------------------------------------------------------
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

    -- Motion per field in eighths of the 1080p30 step, so that every format
    -- moves at the same speed: 60 fields 4, 50 fields 5, 30 8, 24 / 25 10.
    function f_spd(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 2 | 4 | 6 | 10 | 14 => return to_unsigned(4, 4);
            when 1 | 5 | 8 | 12          => return to_unsigned(5, 4);
            when 3 | 9 | 11              => return to_unsigned(10, 4);
            when others                  => return to_unsigned(8, 4);
        end case;
    end function;

    -- Per-pixel frequency x xstep: + v (SD, x2), + v/2 (720p, x1.5), + 0.
    function f_xsc(v : unsigned; sd, h7 : std_logic) return unsigned is
        variable r : unsigned(15 downto 0);
    begin
        r := resize(v, 16);
        if sd = '1' then
            return r + r;
        elsif h7 = '1' then
            return r + shift_right(r, 1);
        else
            return r;
        end if;
    end function;

    -- Triangle fold of a 16-bit phase to -256..255 (min at phase 0).
    function f_tri(phase : unsigned(15 downto 0)) return signed is
        variable v_ramp : signed(9 downto 0);
    begin
        v_ramp := signed(resize(phase(14 downto 6), 10));  -- 0..511
        if phase(15) = '0' then
            return v_ramp - to_signed(256, 10);            -- -256 .. 255
        else
            return to_signed(255, 10) - v_ramp;            --  255 .. -256
        end if;
    end function f_tri;

    --------------------------------------------------------------------------
    -- Inlined dual-bank line buffers
    --------------------------------------------------------------------------
    type t_lb_y  is array (0 to 2047) of std_logic_vector(C_DW - 1 downto 0);
    type t_lb_uv is array (0 to 1023) of std_logic_vector(C_DW - 1 downto 0);

    signal lbY0, lbY1 : t_lb_y  := (others => (others => '0'));
    signal lbU0, lbU1 : t_lb_uv := (others => (others => '0'));
    signal lbV0, lbV1 : t_lb_uv := (others => (others => '0'));

    -- The bank being written this line is also read (its output is thrown
    -- away: r8_rbank picks the other bank, and s_par only changes in the
    -- blanking, when nothing is written), so no collision ever reaches the
    -- picture and yosys need not emulate read-before-write.
    attribute no_rw_check : boolean;
    attribute no_rw_check of lbY0 : signal is true;
    attribute no_rw_check of lbY1 : signal is true;
    attribute no_rw_check of lbU0 : signal is true;
    attribute no_rw_check of lbU1 : signal is true;
    attribute no_rw_check of lbV0 : signal is true;
    attribute no_rw_check of lbV1 : signal is true;

    signal s_rdY0, s_rdY1 : std_logic_vector(C_DW - 1 downto 0) := (others => '0');
    signal s_rdU0, s_rdU1 : std_logic_vector(C_DW - 1 downto 0) := (others => '0');
    signal s_rdV0, s_rdV1 : std_logic_vector(C_DW - 1 downto 0) := (others => '0');

    --------------------------------------------------------------------------
    -- Pre-registered controls (E1)
    --------------------------------------------------------------------------
    signal s_rip_k   : unsigned(C_DW - 1 downto 0) := (others => '0');
    signal s_wave_k  : unsigned(C_DW - 1 downto 0) := (others => '0');
    signal s_rate_k  : unsigned(C_DW - 1 downto 0) := to_unsigned(512, C_DW);
    signal s_scale_k : unsigned(C_DW - 1 downto 0) := (others => '0');
    signal s_tint_k  : unsigned(C_DW - 1 downto 0) := (others => '0');
    signal s_caus_k  : unsigned(C_DW - 1 downto 0) := (others => '0');
    signal s_hue     : std_logic := '0';
    signal s_glitter : std_logic := '0';
    signal s_murk_en : std_logic := '0';
    signal s_storm   : std_logic := '0';
    signal s_prism   : std_logic := '0';
    signal s_tgt_u   : unsigned(C_DW - 1 downto 0) := C_AQUA_U;
    signal s_tgt_v   : unsigned(C_DW - 1 downto 0) := C_AQUA_V;

    --------------------------------------------------------------------------
    -- Input registers / position tracking (E1)
    --------------------------------------------------------------------------
    signal s_in_y, s_in_u, s_in_v : unsigned(C_DW - 1 downto 0) := (others => '0');
    signal s_in_avid              : std_logic := '0';

    signal s_pixel_x      : unsigned(C_Y_AW - 1 downto 0) := (others => '0');
    signal s_par          : std_logic := '0';
    signal s_prev_hsync_n : std_logic := '1';
    signal s_prev_vsync_n : std_logic := '1';

    signal s_line_width   : unsigned(C_Y_AW - 1 downto 0) := (others => '0');

    -- Per-pixel phase accumulators (seeded per line, +f per active pixel)
    signal s_acc_r1, s_acc_r2 : unsigned(15 downto 0) := (others => '0');
    signal s_acc_c1, s_acc_c2 : unsigned(15 downto 0) := (others => '0');
    signal s_rx : unsigned(C_Y_AW - 1 downto 0) := (others => '0');  -- read column

    --------------------------------------------------------------------------
    -- Per-frame step sequencer (vertical blanking)
    --------------------------------------------------------------------------
    signal s_vstep       : unsigned(4 downto 0) := "11111";
    signal s_vs_arm      : std_logic := '0';   -- active video seen since the last vsync
    signal s_twk         : unsigned(3 downto 0) := (others => '0');  -- glitter re-draws every 16 eighths
    signal s_rnd         : unsigned(1 downto 0) := "00";
    -- Depth (P12): one serial multiplier scales the six amounts below by
    -- s_dep / 1024 in the vertical blank (1023 counts as 1024 = unchanged)
    signal s_depth_k     : unsigned(9 downto 0) := (others => '0');
    signal s_dep         : unsigned(10 downto 0) := (others => '0');
    signal s_mi          : unsigned(2 downto 0) := (others => '0');
    signal s_mc          : unsigned(3 downto 0) := (others => '0');
    signal s_mm          : unsigned(10 downto 0) := (others => '0');
    signal s_md          : unsigned(10 downto 0) := (others => '0');
    signal s_ma          : unsigned(20 downto 0) := (others => '0');
    signal s_amp         : unsigned(9 downto 0) := (others => '0');
    signal s_ledge       : unsigned(2 downto 0) := to_unsigned(1, 3);
    signal s_marg        : unsigned(2 downto 0) := (others => '0');
    signal s_clim        : unsigned(7 downto 0) := (others => '0');  -- light limit
    signal s_star        : signed(9 downto 0) := to_signed(-256, 10);  -- glitter threshold
    signal s_d           : signed(10 downto 0) := (others => '0');
    signal s_absd        : unsigned(9 downto 0) := (others => '0');
    signal s_rate_mag    : unsigned(12 downto 0) := (others => '0');
    signal s_scale_v     : unsigned(12 downto 0) := (others => '0');
    signal s_rate        : signed(13 downto 0) := (others => '0');
    signal s_spd         : unsigned(3 downto 0) := to_unsigned(8, 4);  -- eighths per field
    signal s_rate8       : signed(17 downto 0) := (others => '0');     -- rate x s_spd
    signal s_swamp       : unsigned(9 downto 0) := (others => '0');
    signal s_fx1         : unsigned(12 downto 0) := to_unsigned(700, 13);
    signal s_fx2         : unsigned(13 downto 0) := to_unsigned(1138, 14);
    signal s_fc1         : unsigned(11 downto 0) := to_unsigned(300, 12);
    signal s_fc2         : unsigned(12 downto 0) := to_unsigned(404, 13);
    signal s_fsw         : unsigned(9 downto 0) := to_unsigned(60, 10);
    signal s_fy1         : unsigned(10 downto 0) := (others => '0');
    signal s_fy2         : unsigned(12 downto 0) := (others => '0');
    signal s_fyc1        : unsigned(11 downto 0) := (others => '0');
    signal s_fyc2        : unsigned(11 downto 0) := (others => '0');
    signal s_lw          : unsigned(7 downto 0) := (others => '0');  -- line width of the light
    signal s_lfsr        : unsigned(15 downto 0) := x"ACE1";
    signal s_lfsr_ln     : unsigned(15 downto 0) := x"5A5A";  -- steps per line

    -- Temporal (frame) phases and their per-line running copies
    -- (the frame phases carry three fraction bits)
    signal s_rip_f1, s_rip_f2   : unsigned(18 downto 0) := (others => '0');
    signal s_caus_f1, s_caus_f2 : unsigned(18 downto 0) := x"4000" & "000";
    signal s_sw_f               : unsigned(18 downto 0) := (others => '0');
    signal s_rip_l1, s_rip_l2   : unsigned(15 downto 0) := (others => '0');
    signal s_caus_l1, s_caus_l2 : unsigned(15 downto 0) := (others => '0');
    signal s_sw_l               : unsigned(15 downto 0) := (others => '0');

    -- Left-fill line average: first 64 active pixels of the line being
    -- written; latched at hsync so it matches the line being read.
    signal s_sum_y, s_sum_u, s_sum_v : unsigned(15 downto 0) := (others => '0');
    signal s_avg_cnt : unsigned(6 downto 0) := (others => '0');
    signal s_avg_y : unsigned(C_DW - 1 downto 0) := (others => '0');
    signal s_avg_u : unsigned(C_DW - 1 downto 0) := to_unsigned(512, C_DW);
    signal s_avg_v : unsigned(C_DW - 1 downto 0) := to_unsigned(512, C_DW);

    -- Murk depth gradient
    signal s_line_cnt    : unsigned(10 downto 0) := (others => '0');
    signal s_lines_total : unsigned(10 downto 0) := (others => '0');
    signal s_murk_step   : unsigned(10 downto 0) := (others => '0');  -- 1/16 steps
    signal s_murk_acc    : unsigned(19 downto 0) := (others => '0');
    signal s_murk_sub    : unsigned(9 downto 0) := (others => '0');

    --------------------------------------------------------------------------
    -- Per-line step sequencer (horizontal blanking)
    --------------------------------------------------------------------------
    signal s_lstep    : unsigned(3 downto 0) := "1111";
    signal s_lma, s_lmb : signed(9 downto 0) := (others => '0');  -- shared multiplier
    signal s_sw_ph3   : unsigned(15 downto 0) := (others => '0');
    signal s_sw_sin   : signed(9 downto 0) := (others => '0');
    signal s_sw_sin_r : signed(9 downto 0) := (others => '0');
    signal s_swh_tri  : signed(9 downto 0) := (others => '0');
    signal s_prod_sw  : signed(19 downto 0) := (others => '0');
    signal s_base_off : signed(10 downto 0) := (others => '0');
    -- Swell-tracking caustic seed offsets: base_off (px) * fc (phase/px),
    -- mod 2^16 -- the caustic field sways with the displaced picture.
    signal s_prod_c1  : signed(23 downto 0) := (others => '0');
    signal s_prod_c2  : signed(24 downto 0) := (others => '0');
    -- Prism: per-line U/V base offsets (= base_off when Prism is off)
    signal s_base_u   : signed(10 downto 0) := (others => '0');
    signal s_base_v   : signed(10 downto 0) := (others => '0');
    -- Prism fixed split (22 virtual units), scaled by Depth
    signal s_psplit   : unsigned(4 downto 0) := (others => '0');
    -- tint lerp factor in 1/64 (top 4 knob bits, halved while Prism is on,
    -- then scaled by Depth)
    signal s_tint_f   : unsigned(5 downto 0) := (others => '0');
    signal s_wm       : unsigned(C_Y_AW - 1 downto 0) := (others => '0');  -- mirror column
    signal s_wok      : std_logic := '0';

    -- Resolution scaling (see f_vstep_y): timing class, y step, the per-line
    -- virtual-line repeat counter, x-scaled per-pixel frequencies and the
    -- 1/xstep pixel amplitudes.
    signal s_sd       : std_logic := '0';                 -- SD: x step 2.0
    signal s_h7       : std_logic := '0';                 -- 720p: x step 1.5
    signal s_ys       : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_yfrac    : unsigned(7 downto 0) := (others => '0');
    signal s_yrep     : unsigned(2 downto 0) := (others => '0');
    signal s_fx1x     : unsigned(15 downto 0) := to_unsigned(700, 16);
    signal s_fx2x     : unsigned(15 downto 0) := to_unsigned(1138, 16);
    signal s_fc1x     : unsigned(15 downto 0) := to_unsigned(300, 16);
    signal s_fc2x     : unsigned(15 downto 0) := to_unsigned(404, 16);
    signal s_ripa     : unsigned(9 downto 0) := (others => '0');
    signal s_swa      : unsigned(9 downto 0) := (others => '0');
    signal s_chop     : signed(9 downto 0) := (others => '0');

    --------------------------------------------------------------------------
    -- Per-pixel pipeline (R2..R13)
    --------------------------------------------------------------------------
    signal r2_t1, r2_t2   : signed(9 downto 0) := (others => '0');
    signal r2_c1, r2_c2   : unsigned(15 downto 0) := (others => '0');
    signal r2_s1, r2_s2   : signed(9 downto 0) := (others => '0');   -- sine ROM outputs
    signal r2_x, r3_x     : unsigned(C_Y_AW - 1 downto 0) := (others => '0');
    signal r3_s1, r3_s2   : signed(9 downto 0) := (others => '0');
    signal r3_c1, r3_c2   : unsigned(15 downto 0) := (others => '0');
    signal r3_fine        : signed(10 downto 0) := (others => '0');
    signal r4_c1, r4_c2   : unsigned(15 downto 0) := (others => '0');
    signal r4_rip         : signed(19 downto 0) := (others => '0');
    signal r4_q, r4_qu, r4_qv : signed(12 downto 0) := (others => '0');
    signal r5_w1, r5_w2   : signed(9 downto 0) := (others => '0');   -- the two light waves
    signal r5_q, r5_qu, r5_qv : signed(12 downto 0) := (others => '0');
    signal r6_caus        : signed(10 downto 0) := (others => '0');
    signal r6_star        : std_logic := '0';
    signal r6_q, r6_qu, r6_qv : unsigned(C_Y_AW - 1 downto 0) := (others => '0');
    signal r6_m, r6_mu, r6_mv : unsigned(C_Y_AW - 1 downto 0) := (others => '0');
    signal r6_lt, r6_ltu, r6_ltv, r6_gt, r6_gtu, r6_gtv : std_logic := '0';
    signal r7_abs         : unsigned(10 downto 0) := (others => '0');
    signal r7_star, r7_lfill : std_logic := '0';
    signal r8_hl          : signed(11 downto 0) := (others => '0');
    signal r8_star, r8_lfill, r8_rbank : std_logic := '0';
    signal r9_add         : unsigned(9 downto 0) := (others => '0');
    signal r9_star        : std_logic := '0';
    signal r10_y          : signed(11 downto 0) := (others => '0');
    signal r10_u, r10_v   : unsigned(C_DW - 1 downto 0) := (others => '0');
    signal r10_star       : std_logic := '0';
    signal r11_y, r11_u, r11_v : unsigned(C_DW - 1 downto 0) := (others => '0');
    signal r11_pu, r11_pv : signed(17 downto 0) := (others => '0');
    signal r11_star       : std_logic := '0';
    signal r12_y, r12_u, r12_v : unsigned(C_DW - 1 downto 0) := (others => '0');
    signal r12_star       : std_logic := '0';
    signal r13_y          : unsigned(C_DW - 1 downto 0) := to_unsigned(64, C_DW);
    signal r13_u, r13_v   : unsigned(C_DW - 1 downto 0) := to_unsigned(512, C_DW);
    signal s_gw           : unsigned(8 downto 0) := (others => '0');  -- glitter's own wave
    signal s_gth          : signed(9 downto 0) := to_signed(-512, 10);

    signal s_rd_addr_y  : unsigned(C_Y_AW - 1 downto 0) := (others => '0');
    signal s_rd_addr_u  : unsigned(C_UV_AW - 1 downto 0) := (others => '0');
    signal s_rd_addr_v  : unsigned(C_UV_AW - 1 downto 0) := (others => '0');

    signal s_wet_y, s_wet_u, s_wet_v : unsigned(C_DW - 1 downto 0) := (others => '0');

    --------------------------------------------------------------------------
    -- Sync delay shift registers
    --------------------------------------------------------------------------
    type t_bit_shift  is array (0 to C_TOTAL_LATENCY - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift  := (others => '1');
    signal s_vsync_sr : t_bit_shift  := (others => '1');
    signal s_field_sr : t_bit_shift  := (others => '1');
    signal s_avid_sr  : t_bit_shift  := (others => '0');

begin

    --------------------------------------------------------------------------
    -- E1: register inputs and knobs, run counters/accumulators, and both
    -- step sequencers (single driver for all phase state).
    --------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_abs : signed(10 downto 0);
        variable v_mag : unsigned(13 downto 0);
        variable v_sw  : unsigned(11 downto 0);
        variable v_r   : signed(18 downto 0);
        variable v_r2  : signed(18 downto 0);
        variable v_r4  : signed(18 downto 0);
        variable v_r5  : unsigned(15 downto 0);
        variable v_ch  : unsigned(8 downto 0);
        variable v_tw  : unsigned(4 downto 0);
        variable v_yf  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- SPI registers pre-registered before any arithmetic sees them
            s_rip_k   <= unsigned(registers_in(0));
            s_wave_k  <= unsigned(registers_in(1));
            s_rate_k  <= unsigned(registers_in(2));
            s_scale_k <= unsigned(registers_in(3));
            s_tint_k  <= unsigned(registers_in(4));
            s_caus_k  <= unsigned(registers_in(5));
            s_hue     <= registers_in(6)(0);
            s_glitter <= registers_in(6)(1);
            s_murk_en <= registers_in(6)(2);
            s_storm   <= registers_in(6)(3);
            s_prism   <= registers_in(6)(4);
            -- timing class + y step, free-running from the timing ID
            case to_integer(unsigned(registers_in(8)(3 downto 0))) is
                when 0 | 4 | 8 | 12 => s_sd <= '1'; s_h7 <= '0';
                when 5 | 6 | 14     => s_sd <= '0'; s_h7 <= '1';
                when others         => s_sd <= '0'; s_h7 <= '0';
            end case;
            s_ys <= f_vstep_y(registers_in(8)(3 downto 0));
            s_spd <= f_spd(registers_in(8)(3 downto 0));
            s_depth_k <= unsigned(registers_in(7));
            s_dep     <= resize(s_depth_k, 11) + resize(s_depth_k(9 downto 9), 11);
            -- light width 0..190 of 512 from K6; glitter threshold -210
            -- (deep) .. -256 = never (Depth 0)
            s_lw      <= resize(s_caus_k(9 downto 3), 8) + resize(s_caus_k(9 downto 4), 8);
            s_star    <= to_signed(-210, 10) - signed(resize(not s_depth_k(9 downto 5), 10))
                       - signed(resize(not s_depth_k(9 downto 6), 10));

            if s_hue = '1' then
                s_tgt_u <= C_ABYSS_U;
                s_tgt_v <= C_ABYSS_V;
            else
                s_tgt_u <= C_AQUA_U;
                s_tgt_v <= C_AQUA_V;
            end if;

            s_in_y    <= unsigned(data_in.y);
            s_in_u    <= unsigned(data_in.u);
            s_in_v    <= unsigned(data_in.v);
            s_in_avid <= data_in.avid;

            s_prev_hsync_n <= data_in.hsync_n;
            s_prev_vsync_n <= data_in.vsync_n;

            -- Per-pixel: write column counter; read column counter and the
            -- four phase accumulators.
            if data_in.avid = '1' then
                s_pixel_x <= s_pixel_x + 1;
                s_vs_arm  <= '1';
            end if;
            -- Read side, 3 clocks later
            if s_avid_sr(C_RD_TAP) = '1' then
                s_rx      <= s_rx + 1;
                s_acc_r1  <= s_acc_r1 + s_fx1x;
                s_acc_r2  <= s_acc_r2 + s_fx2x;
                s_acc_c1  <= s_acc_c1 + s_fc1x;
                s_acc_c2  <= s_acc_c2 + s_fc2x;
            end if;

            -- Left-fill average: 64 registered pixels, starting past the
            -- (often black) source edge columns
            if s_in_avid = '1' and s_pixel_x > to_unsigned(8, C_Y_AW)
               and s_avg_cnt < to_unsigned(64, 7) then
                s_sum_y   <= s_sum_y + resize(s_in_y, 16);
                s_sum_u   <= s_sum_u + resize(s_in_u, 16);
                s_sum_v   <= s_sum_v + resize(s_in_v, 16);
                s_avg_cnt <= s_avg_cnt + 1;
            end if;

            ------------------------------------------------------------------
            -- Per-line sequencer (horizontal blanking): swell wave + seeding
            ------------------------------------------------------------------
            case to_integer(s_lstep) is
                when 0 =>       -- 3x harmonic phase; main swell sine
                                -- (waits for the virtual-line repeats)
                    s_sw_ph3 <= shift_left(s_sw_l, 1) + s_sw_l;
                    s_sw_sin <= to_signed(C_SINE(to_integer(s_sw_l(15 downto 8))), 10);
                    if s_yrep = 0 then
                        s_lstep <= s_lstep + 1;
                    end if;
                when 1 =>       -- re-register the ROM read data in fabric: the
                                -- BRAM output register absorbs s_sw_sin, so a
                                -- direct multiply would time from RAM.RDATA
                                -- (spiroscope EBR lesson)
                    s_sw_sin_r <= s_sw_sin;
                    s_swh_tri  <= f_tri(s_sw_ph3);
                    s_lstep    <= s_lstep + 1;
                when 2 =>       -- main swell multiply (8-bit amp: 4-px steps)
                                -- and the storm chop's Depth multiply share
                                -- one multiplier with registered operands
                    s_lma   <= s_sw_sin_r;
                    s_lmb   <= signed(resize(s_swa(9 downto 2), 10));
                    s_lstep <= s_lstep + 1;
                when 3 =>
                    s_prod_sw <= s_lma * s_lmb;
                    s_lma     <= s_swh_tri;
                    s_lmb     <= signed(resize(s_dep(10 downto 2), 10));
                    s_lstep   <= s_lstep + 1;
                when 4 =>
                    s_base_off <= resize(shift_right(s_prod_sw, 8), 11);
                    s_prod_sw  <= s_lma * s_lmb;
                    s_lstep    <= s_lstep + 1;
                when 5 =>       -- storm chop: +-64 virtual units in pixels
                    if s_sd = '1' then
                        s_chop <= resize(shift_right(s_prod_sw, 11), 10);
                    elsif s_h7 = '1' then
                        v_ch := unsigned('0' & s_prod_sw(18 downto 11))
                              + unsigned('0' & s_prod_sw(19) & s_prod_sw(19 downto 13));
                        s_chop <= s_prod_sw(19) & signed(v_ch);
                    else
                        s_chop <= resize(shift_right(s_prod_sw, 10), 10);
                    end if;
                    s_lstep <= s_lstep + 1;
                when 6 =>       -- base read offset; storm adds the 3rd
                                -- harmonic chop
                    if s_storm = '1' then
                        s_base_off <= s_base_off + resize(s_chop, 11);
                    end if;
                    s_wm <= s_line_width - resize(s_marg, C_Y_AW);
                    if s_line_width > to_unsigned(8, C_Y_AW) then
                        s_wok <= '1';
                    else
                        s_wok <= '0';
                    end if;
                    s_lstep <= s_lstep + 1;
                when 7 =>       -- caustic swell-tracking multiplies; murk;
                                -- Prism U/V bases (+-1/2 swell, +-s_psplit)
                    s_prod_c1 <= s_base_off * signed('0' & s_fc1x(11 downto 0));
                    s_prod_c2 <= s_base_off * signed('0' & s_fc2x(12 downto 0));
                    if s_prism = '1' then
                        s_base_u <= s_base_off + shift_right(s_base_off, 1)
                                  + signed(resize(s_psplit, 11));
                        s_base_v <= s_base_off - shift_right(s_base_off, 1)
                                  - signed(resize(s_psplit, 11));
                    else
                        s_base_u <= s_base_off;
                        s_base_v <= s_base_off;
                    end if;
                    if s_murk_en = '1' then
                        if s_murk_acc(19 downto 10) > to_unsigned(288, 10) then
                            s_murk_sub <= to_unsigned(288, 10);
                        else
                            s_murk_sub <= s_murk_acc(19 downto 10);
                        end if;
                    else
                        s_murk_sub <= (others => '0');
                    end if;
                    s_lstep <= s_lstep + 1;
                when 8 =>       -- seed per-pixel accumulators; the caustic
                                -- seeds carry the swell offset so the light
                                -- pattern rides the displaced picture
                    s_acc_r1 <= s_rip_l1;
                    s_acc_r2 <= s_rip_l2;
                    s_acc_c1 <= s_caus_l1 + unsigned(s_prod_c1(15 downto 0));
                    s_acc_c2 <= s_caus_l2 + unsigned(s_prod_c2(15 downto 0));
                    s_lstep  <= s_lstep + 1;
                when others =>
                    null;
            end case;

            -- Virtual-line repeats: the line phases advance once per virtual
            -- line crossed; the hsync edge below does the first advance, these
            -- clocks the rest (SD up to 4 more; never at 1080p).  Placed
            -- before the frame sequencer so its line-phase copy wins.
            if s_yrep /= 0 then
                s_rip_l1  <= s_rip_l1 + resize(s_fy1, 16);
                s_rip_l2  <= s_rip_l2 + resize(s_fy2, 16);
                s_caus_l1 <= s_caus_l1 + resize(s_fyc1, 16);
                s_caus_l2 <= s_caus_l2 - resize(s_fyc2, 16);  -- the two sets cross
                s_sw_l    <= s_sw_l + resize(s_fsw, 16);
                s_yrep    <= s_yrep - 1;
            end if;

            ------------------------------------------------------------------
            -- Per-frame sequencer (vertical blanking): control curves,
            -- frequencies, temporal phase advance.
            ------------------------------------------------------------------
            case to_integer(s_vstep) is
                when 0 =>
                    s_d <= signed('0' & s_rate_k) - to_signed(512, 11);
                    if s_lfsr(0) = '1' then
                        s_lfsr <= ('0' & s_lfsr(15 downto 1)) xor x"B400";
                    else
                        s_lfsr <= '0' & s_lfsr(15 downto 1);
                    end if;
                    v_tw  := resize(s_twk, 5) + resize(s_spd, 5);
                    s_twk <= v_tw(3 downto 0);
                    if v_tw(4) = '1' then
                        s_rnd <= s_lfsr(1 downto 0);
                    end if;
                    s_vstep <= s_vstep + 1;
                when 1 =>
                    v_abs  := abs(s_d);
                    s_absd <= unsigned(v_abs(9 downto 0));
                    -- Scale curve: piecewise-linear knee replacing K4^2 (no
                    -- multiply). Matches the quadratic at 0/512, hotter top.
                    if s_scale_k <= to_unsigned(512, 10) then
                        s_scale_v <= resize(s_scale_k & '0', 13);
                    else
                        s_scale_v <= to_unsigned(1024, 13)
                                   + resize((s_scale_k - 512) & "000", 13);
                    end if;
                    s_vstep <= s_vstep + 1;
                when 2 =>
                    -- Rate curve: piecewise-linear knee replacing d^2 (no
                    -- multiply); gentle 1:1 below half, x16 slope above.
                    if s_absd <= to_unsigned(256, 10) then
                        s_rate_mag <= resize(s_absd, 13);
                    else
                        s_rate_mag <= resize(s_absd, 13)
                                    + resize((s_absd - 256) & "0000", 13);
                    end if;
                    if s_storm = '1' then
                        v_sw := resize(s_wave_k, 12) + resize(s_wave_k(9 downto 1), 12);
                        if v_sw > to_unsigned(1023, 12) then
                            s_swamp <= to_unsigned(1023, 10);
                        else
                            s_swamp <= v_sw(9 downto 0);
                        end if;
                    else
                        s_swamp <= s_wave_k;
                    end if;
                    s_vstep <= s_vstep + 1;
                when 3 =>
                    v_mag := resize(s_rate_mag, 14);
                    if s_absd < to_unsigned(8, 10) then     -- centre detent
                        s_rate <= (others => '0');
                    elsif s_d(10) = '1' then
                        s_rate <= -signed(v_mag);
                    else
                        s_rate <= signed(v_mag);
                    end if;
                    s_fx1 <= to_unsigned(128, 13) + s_scale_v;
                    s_fc1 <= resize(to_unsigned(64, 12) + s_scale_v(12 downto 2), 12);
                    s_fsw <= resize(to_unsigned(24, 10) + s_scale_v(12 downto 4), 10);
                    s_vstep <= s_vstep + 1;
                when 4 =>
                    s_fx2  <= resize(s_fx1, 14) + resize(s_fx1(12 downto 1), 14)
                            + resize(s_fx1(12 downto 3), 14);
                    s_fc2  <= resize(s_fc1, 13) + resize(s_fc1(11 downto 2), 13)
                            + to_unsigned(29, 13);
                    s_fy1  <= s_fx1(12 downto 2);
                    s_fyc1 <= s_fc1;
                    v_r5 := unsigned('0' & s_rate(12 downto 0) & "00")
                          + unsigned('0' & s_rate(13) & s_rate);
                    case to_integer(s_spd) is       -- same speed in every format
                        when 4      => s_rate8 <= shift_left(resize(s_rate, 18), 2);
                        -- 5 x rate below the sign bits (the carry is bit 15): a sign on
                        -- both inputs of one cell can hang the router
                        when 5      => s_rate8 <= s_rate(13) & s_rate(13) & signed(v_r5);
                        when 10     => s_rate8 <= s_rate(13) & signed(v_r5) & '0';
                        when others => s_rate8 <= shift_left(resize(s_rate, 18), 3);
                    end case;
                    s_vstep <= s_vstep + 1;
                when 5 =>
                    s_fy2  <= s_fx2(13 downto 1);
                    s_fyc2 <= s_fc2(12 downto 1);
                    -- a half and a quarter of the step; at 1080p30 they are
                    -- cut to whole units, as they always were
                    if s_storm = '1' then
                        v_r := shift_left(resize(s_rate8, 19), 1);
                    else
                        v_r := resize(s_rate8, 19);
                    end if;
                    v_r2 := shift_right(v_r, 1);
                    v_r4 := shift_right(v_r, 2);
                    if s_spd = 8 then
                        v_r2(2 downto 0) := "000";
                        v_r4(2 downto 0) := "000";
                    end if;
                    s_rip_f1  <= unsigned(signed(s_rip_f1) + v_r);
                    s_rip_f2  <= unsigned(signed(s_rip_f2) - v_r - v_r2);
                    s_caus_f1 <= unsigned(signed(s_caus_f1) + v_r2);
                    s_caus_f2 <= unsigned(signed(s_caus_f2) - v_r2 - v_r4);
                    s_sw_f    <= unsigned(signed(s_sw_f) + v_r2);
                    s_vstep   <= s_vstep + 1;
                when 6 =>
                    s_rip_l1  <= s_rip_f1(18 downto 3);
                    s_rip_l2  <= s_rip_f2(18 downto 3);
                    s_caus_l1 <= s_caus_f1(18 downto 3);
                    s_caus_l2 <= s_caus_f2(18 downto 3);
                    s_sw_l    <= s_sw_f(18 downto 3);
                    if s_lines_total >= to_unsigned(900, 11) then
                        s_murk_step <= to_unsigned(17 * 16, 11);
                    elsif s_lines_total >= to_unsigned(650, 11) then
                        s_murk_step <= to_unsigned(26 * 16, 11);
                    elsif s_lines_total >= to_unsigned(450, 11) then
                        s_murk_step <= to_unsigned(34 * 16, 11);
                    elsif s_lines_total >= to_unsigned(260, 11) then
                        s_murk_step <= to_unsigned(64 * 16, 11);
                    else
                        s_murk_step <= to_unsigned(76 * 16, 11);
                    end if;
                    s_vstep <= s_vstep + 1;
                when 7 =>       -- resolution scaling: per-pixel frequencies
                                -- x xstep; amplitudes / xstep (SD 1/2, 720p
                                -- 1/2 + 1/8 + 1/32 ~ 2/3, 1080 1)
                    s_fx1x <= f_xsc(s_fx1, s_sd, s_h7);
                    s_fx2x <= f_xsc(s_fx2, s_sd, s_h7);
                    s_fc1x <= f_xsc(s_fc1, s_sd, s_h7);
                    s_fc2x <= f_xsc(s_fc2, s_sd, s_h7);
                    if s_sd = '1' or s_h7 = '1' then
                        s_ripa <= shift_right(s_rip_k, 1);
                        s_swa  <= shift_right(s_swamp, 1);
                    else
                        s_ripa <= s_rip_k;
                        s_swa  <= s_swamp;
                    end if;
                    s_vstep <= s_vstep + 1;
                when 8 =>
                    if s_h7 = '1' then
                        s_ripa <= s_ripa + shift_right(s_rip_k, 3);
                        s_swa  <= s_swa + shift_right(s_swamp, 3);
                    end if;
                    s_vstep <= s_vstep + 1;
                when 9 =>
                    if s_h7 = '1' then
                        s_ripa <= s_ripa + shift_right(s_rip_k, 5);
                        s_swa  <= s_swa + shift_right(s_swamp, 5);
                    end if;
                    s_mi    <= (others => '0');
                    s_vstep <= s_vstep + 1;
                when 10 =>      -- DEPTH: load one of the six amounts
                    case to_integer(s_mi) is
                        when 0 => s_mm <= resize(s_ripa, 11);
                        when 1 => s_mm <= resize(s_swa, 11);
                        when 2 => s_mm <= s_murk_step;
                        when 3 => s_mm <= to_unsigned(C_CAUS_LIM, 11);
                        when 4 =>       -- Prism split, 22 units in pixels
                            if s_sd = '1' then    s_mm <= to_unsigned(11, 11);
                            elsif s_h7 = '1' then s_mm <= to_unsigned(15, 11);
                            else                  s_mm <= to_unsigned(22, 11); end if;
                        when others =>  -- tint
                            if s_prism = '1' then
                                s_mm <= resize(s_tint_k(9 downto 7) & "00", 11);
                            else
                                s_mm <= resize(s_tint_k(9 downto 6) & "00", 11);
                            end if;
                    end case;
                    s_md    <= s_dep;
                    s_ma    <= (others => '0');
                    s_mc    <= (others => '0');
                    s_vstep <= s_vstep + 1;
                when 11 =>      -- 11 shift-add steps, highest bit first
                    if s_md(10) = '1' then
                        s_ma <= shift_left(s_ma, 1) + resize(s_mm, 21);
                    else
                        s_ma <= shift_left(s_ma, 1);
                    end if;
                    s_md <= shift_left(s_md, 1);
                    s_mc <= s_mc + 1;
                    if s_mc = 10 then
                        s_vstep <= s_vstep + 1;
                    end if;
                when 12 =>      -- store amount x Depth / 1024
                    case to_integer(s_mi) is
                        when 0      => s_ripa      <= s_ma(19 downto 10);
                        when 1      => s_swa       <= s_ma(19 downto 10);
                        when 2      => s_murk_step <= s_ma(20 downto 10);
                        when 3      => s_clim      <= s_ma(17 downto 10);
                        when 4      => s_psplit    <= s_ma(14 downto 10);
                        when others => s_tint_f    <= s_ma(15 downto 10);
                    end case;
                    s_mi <= s_mi + 1;
                    if s_mi = 5 then
                        s_vstep <= s_vstep + 1;
                    else
                        s_vstep <= to_unsigned(10, 5);
                    end if;
                when 13 =>      -- how far can the picture move at most (px)?
                    s_amp   <= resize(s_ripa(9 downto 2), 10) + resize(s_swa(9 downto 2), 10);
                    s_vstep <= s_vstep + 1;
                when 14 =>
                    if s_storm = '1' then
                        s_amp <= s_amp + resize(s_dep(10 downto 4), 10);
                    end if;
                    s_vstep <= s_vstep + 1;
                when 15 =>
                    if s_prism = '1' then
                        s_amp <= s_amp + resize(s_psplit, 10);
                    end if;
                    s_vstep <= s_vstep + 1;
                when 16 =>      -- edge strips: 1..6 columns left, 0..4 right
                    if s_amp >= C_LEDGE then
                        s_ledge <= to_unsigned(C_LEDGE, 3);
                    elsif s_amp = 0 then
                        s_ledge <= to_unsigned(1, 3);
                    else
                        s_ledge <= s_amp(2 downto 0);
                    end if;
                    if s_amp >= C_RMARG + 1 then
                        s_marg <= to_unsigned(C_RMARG, 3);
                    elsif s_amp = 0 then
                        s_marg <= (others => '0');
                    else
                        s_marg <= s_amp(2 downto 0) - 1;
                    end if;
                    s_vstep <= (others => '1');
                when others =>
                    null;
            end case;


            -- hsync falling edge = new line: latch width, reset counters,
            -- flip parity, advance the per-line phases, kick the sequencer.
            if data_in.hsync_n = '0' and s_prev_hsync_n = '1' then
                if s_pixel_x /= 0 then
                    s_line_width <= s_pixel_x;
                end if;
                s_pixel_x  <= (others => '0');
                s_rx       <= (others => '0');
                s_par      <= not s_par;
                s_rip_l1   <= s_rip_l1 + resize(s_fy1, 16);
                s_rip_l2   <= s_rip_l2 + resize(s_fy2, 16);
                s_caus_l1  <= s_caus_l1 + resize(s_fyc1, 16);
                s_caus_l2  <= s_caus_l2 - resize(s_fyc2, 16);
                s_sw_l     <= s_sw_l + resize(s_fsw, 16);
                v_yf       := resize(s_yfrac, 12) + s_ys;
                s_yfrac    <= v_yf(7 downto 0);
                s_yrep     <= v_yf(10 downto 8) - 1;
                s_murk_acc <= s_murk_acc + resize(s_murk_step, 20);
                s_line_cnt <= s_line_cnt + 1;
                if s_lfsr_ln(0) = '1' then
                    s_lfsr_ln <= ('0' & s_lfsr_ln(15 downto 1)) xor x"B400";
                else
                    s_lfsr_ln <= '0' & s_lfsr_ln(15 downto 1);
                end if;
                s_lstep    <= (others => '0');
                -- Latch the finished line's average colour for the left fill
                -- (that line is the one read back during the next line);
                -- neutral black when the line had no video (vblank).
                if s_avg_cnt = to_unsigned(64, 7) then
                    s_avg_y <= s_sum_y(15 downto 6);
                    s_avg_u <= s_sum_u(15 downto 6);
                    s_avg_v <= s_sum_v(15 downto 6);
                else
                    s_avg_y <= (others => '0');
                    s_avg_u <= to_unsigned(512, C_DW);
                    s_avg_v <= to_unsigned(512, C_DW);
                end if;
                s_sum_y   <= (others => '0');
                s_sum_u   <= (others => '0');
                s_sum_v   <= (others => '0');
                s_avg_cnt <= (others => '0');
            end if;

            -- vsync falling edge = new frame (placed last so it wins on a
            -- coincident hsync edge).  Analog syncs have several vsync edges
            -- per field: only the first one after active video starts the
            -- frame, the others may only repeat the harmless parity reset.
            if data_in.vsync_n = '0' and s_prev_vsync_n = '1' then
                s_par         <= '0';
            end if;
            if data_in.vsync_n = '0' and s_prev_vsync_n = '1' and s_vs_arm = '1' then
                s_vs_arm      <= '0';
                s_vstep       <= (others => '0');
                s_lines_total <= s_line_cnt;
                s_line_cnt    <= (others => '0');
                s_yfrac       <= (others => '0');
                s_murk_acc    <= (others => '0');
            end if;

            -- Sync shift registers
            s_hsync_sr(0) <= data_in.hsync_n;
            s_vsync_sr(0) <= data_in.vsync_n;
            s_field_sr(0) <= data_in.field_n;
            s_avid_sr(0)  <= data_in.avid;
            for i in 1 to C_TOTAL_LATENCY - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1);
                s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_field_sr(i) <= s_field_sr(i - 1);
                s_avid_sr(i)  <= s_avid_sr(i - 1);
            end loop;
        end if;
    end process p_ctrl;

    --------------------------------------------------------------------------
    -- R2..R13: per-pixel pipeline (folds, light bend, ripple multiply, read
    -- address with the edge handling, light, bank select, grade, output).
    -- R1 = the accumulators above, 4 clocks after data_in; R13 = output.
    --------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_rip : signed(12 downto 0);
        variable v_2w  : signed(12 downto 0);
        variable v_w   : signed(12 downto 0);
        variable v_l   : signed(12 downto 0);
        variable v_t   : signed(12 downto 0);
        variable v_add : unsigned(9 downto 0);
        variable v_g   : unsigned(9 downto 0);
        variable v_du, v_dv : signed(10 downto 0);
        variable v_tu, v_tv : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- R2: ripple folds; each light wave's phase looks up the sine
            -- that bends the OTHER one.
            r2_t1 <= f_tri(s_acc_r1);
            r2_t2 <= f_tri(s_acc_r2);
            r2_c1 <= s_acc_c1;
            r2_c2 <= s_acc_c2;
            r2_s1 <= to_signed(C_SINE(to_integer((s_acc_c2(15 downto 13) + 1) & s_acc_c2(12 downto 8))), 10);
            r2_s2 <= to_signed(C_SINE(to_integer(s_acc_c1(15 downto 8))), 10);
            r2_x  <= s_rx;

            -- Glitter threshold: full stars over a quarter of the first
            -- ripple wave, shrinking to nothing beside it, so that no star is
            -- cut off.  Which quarter is drawn anew 15 times a second.  (The
            -- few pixels between this tap and R6 do not matter.)
            v_g := (s_acc_r1(15 downto 14) + s_rnd) & s_acc_r1(13 downto 6);
            if v_g(9) = '1' then s_gw <= not v_g(8 downto 0);
            else                 s_gw <= v_g(8 downto 0); end if;
            if s_gw < 128 then
                s_gth <= s_star;
            else
                s_gth <= s_star - signed(resize(s_gw(8 downto 1) - 64, 10));
            end if;

            -- R3: sines out of the block RAM column; small writhe of the
            -- light with the ripples (+-1/32 period); ripple sum
            r3_s1   <= r2_s1;
            r3_s2   <= r2_s2;
            r3_c1   <= unsigned(signed(r2_c1) + shift_left(resize(r2_t1, 16), 3));
            r3_c2   <= unsigned(signed(r2_c2) - shift_left(resize(r2_t2, 16), 3));
            r3_fine <= resize(r2_t1, 11) + resize(shift_right(r2_t2, 1), 11);
            r3_x    <= r2_x;

            -- R4: the big bend (+-1/4 and +-1/8 period); ripple multiply
            -- (8-bit amp, 0..95 px); base positions
            r4_c1  <= unsigned(signed(r3_c1) + shift_left(resize(r3_s1, 16), 6));
            r4_c2  <= unsigned(signed(r3_c2) - shift_left(resize(r3_s2, 16), 5));
            r4_rip <= r3_fine * signed('0' & s_ripa(9 downto 2));
            r4_q   <= signed(resize(r3_x, 13)) + resize(s_base_off, 13);
            r4_qu  <= signed(resize(r3_x, 13)) + resize(s_base_u, 13);
            r4_qv  <= signed(resize(r3_x, 13)) + resize(s_base_v, 13);

            -- R5: light folds; displaced read positions
            r5_w1 <= f_tri(r4_c1);
            r5_w2 <= f_tri(r4_c2);
            v_rip := resize(shift_right(r4_rip, 10), 13);
            r5_q  <= r4_q + v_rip;
            r5_qu <= r4_qu + v_rip;
            r5_qv <= r4_qv + v_rip;

            -- R6: the two waves cancel along a net of lines; glitter sits
            -- where two lines cross (wave 1 at its lowest).  Edges: left of
            -- the strip / right of the mirror column?
            r6_caus <= resize(r5_w1, 11) + resize(r5_w2, 11);
            if r5_w1 < s_gth then
                r6_star <= s_glitter;
            else
                r6_star <= '0';
            end if;
            v_l  := signed(resize(s_ledge, 13));
            v_w  := signed(resize(s_wm, 13));
            v_2w := signed(resize(s_wm & '0', 13));
            r6_q <= unsigned(r5_q(C_Y_AW - 1 downto 0));
            r6_qu <= unsigned(r5_qu(C_Y_AW - 1 downto 0));
            r6_qv <= unsigned(r5_qv(C_Y_AW - 1 downto 0));
            v_t := v_2w - r5_q;   r6_m  <= unsigned(v_t(C_Y_AW - 1 downto 0));
            v_t := v_2w - r5_qu;  r6_mu <= unsigned(v_t(C_Y_AW - 1 downto 0));
            v_t := v_2w - r5_qv;  r6_mv <= unsigned(v_t(C_Y_AW - 1 downto 0));
            if r5_q < v_l  then r6_lt  <= '1'; else r6_lt  <= '0'; end if;
            if r5_qu < v_l then r6_ltu <= '1'; else r6_ltu <= '0'; end if;
            if r5_qv < v_l then r6_ltv <= '1'; else r6_ltv <= '0'; end if;
            if r5_q > v_w  then r6_gt  <= '1'; else r6_gt  <= '0'; end if;
            if r5_qu > v_w then r6_gtu <= '1'; else r6_gtu <= '0'; end if;
            if r5_qv > v_w then r6_gtv <= '1'; else r6_gtv <= '0'; end if;

            -- R7: read addresses; distance from the light's lines
            if s_wok = '0' or r6_lt = '1' then
                s_rd_addr_y <= resize(s_ledge, C_Y_AW);
            elsif r6_gt = '1' then
                s_rd_addr_y <= r6_m;
            else
                s_rd_addr_y <= r6_q;
            end if;
            if s_wok = '0' or r6_ltu = '1' then
                s_rd_addr_u <= resize(s_ledge(2 downto 1), C_UV_AW);
            elsif r6_gtu = '1' then
                s_rd_addr_u <= r6_mu(C_Y_AW - 1 downto 1);
            else
                s_rd_addr_u <= r6_qu(C_Y_AW - 1 downto 1);
            end if;
            if s_wok = '0' or r6_ltv = '1' then
                s_rd_addr_v <= resize(s_ledge(2 downto 1), C_UV_AW);
            elsif r6_gtv = '1' then
                s_rd_addr_v <= r6_mv(C_Y_AW - 1 downto 1);
            else
                s_rd_addr_v <= r6_qv(C_Y_AW - 1 downto 1);
            end if;
            r7_lfill <= r6_lt and s_wok;   -- left edge zone: paint line avg
            if r6_caus < 0 then
                r7_abs <= unsigned(-r6_caus);
            else
                r7_abs <= unsigned(r6_caus);
            end if;
            r7_star <= r6_star;

            -- R8: the banks answer; light = line width - distance
            r8_rbank <= not s_par;
            r8_lfill <= r7_lfill;
            r8_hl    <= signed(resize(s_lw, 12)) - signed(resize(r7_abs, 12));
            if r7_abs < 24 then r8_star <= r7_star; else r8_star <= '0'; end if;

            -- R9: bank select (left overshoot gets the line average instead
            -- of a border-pixel smear); light x 2, limited; glitter
            if r8_lfill = '1' then
                s_wet_y <= s_avg_y;
                s_wet_u <= s_avg_u;
                s_wet_v <= s_avg_v;
            elsif r8_rbank = '1' then
                s_wet_y <= unsigned(s_rdY1);
                s_wet_u <= unsigned(s_rdU1);
                s_wet_v <= unsigned(s_rdV1);
            else
                s_wet_y <= unsigned(s_rdY0);
                s_wet_u <= unsigned(s_rdU0);
                s_wet_v <= unsigned(s_rdV0);
            end if;
            v_add := unsigned(r8_hl(8 downto 0)) & '0';
            if r8_star = '1' then
                r9_add <= C_SPK_ADD;
            elsif r8_hl(11) = '1' then
                r9_add <= (others => '0');
            elsif v_add > resize(s_clim, 10) then
                r9_add <= resize(s_clim, 10);
            else
                r9_add <= v_add;
            end if;
            r9_star <= r8_star;

            -- R10: grade sum (light add, murk subtract)
            r10_y <= signed(resize(s_wet_y, 12)) + signed(resize(r9_add, 12))
                   - signed(resize(s_murk_sub, 12));
            r10_u <= s_wet_u;
            r10_v <= s_wet_v;
            r10_star <= r9_star;

            -- R11: saturate; tint products
            if r10_y(11) = '1' then
                r11_y <= (others => '0');
            elsif r10_star = '1' and r10_y > to_signed(C_SPK_MAX, 12) then
                r11_y <= to_unsigned(C_SPK_MAX, C_DW);
            elsif r10_y(10) = '1' then
                r11_y <= (others => '1');
            else
                r11_y <= unsigned(r10_y(9 downto 0));
            end if;
            v_du := signed(resize(s_tgt_u, 11)) - signed(resize(r10_u, 11));
            v_dv := signed(resize(s_tgt_v, 11)) - signed(resize(r10_v, 11));
            r11_pu   <= v_du * signed('0' & s_tint_f);
            r11_pv   <= v_dv * signed('0' & s_tint_f);
            r11_u    <= r10_u;
            r11_v    <= r10_v;
            r11_star <= r10_star;

            -- R12: tint shift-lerp toward the target colour (convex, so no
            -- clamp needed)
            v_tu := signed(resize(r11_u, 12)) + resize(shift_right(r11_pu, 6), 12);
            v_tv := signed(resize(r11_v, 12)) + resize(shift_right(r11_pv, 6), 12);
            r12_y <= r11_y;
            r12_u <= unsigned(v_tu(9 downto 0));
            r12_v <= unsigned(v_tv(9 downto 0));
            r12_star <= r11_star;

            -- R13: glitter is white; neutral black in the blanking
            r13_y <= r12_y;
            r13_u <= r12_u;
            r13_v <= r12_v;
            if r12_star = '1' then
                r13_u <= to_unsigned(512, C_DW);
                r13_v <= to_unsigned(512, C_DW);
            end if;
            if s_avid_sr(C_TOTAL_LATENCY - 2) = '0' then
                r13_y <= to_unsigned(64, C_DW);
                r13_u <= to_unsigned(512, C_DW);
                r13_v <= to_unsigned(512, C_DW);
            end if;
        end if;
    end process p_pix;

    --------------------------------------------------------------------------
    -- Bank arrays: one process per bank (single driver, single write port).
    -- Write = live E1-registered pixel into this line's parity bank; read =
    -- R7-registered displaced address, registered out (valid R8).
    --------------------------------------------------------------------------
    p_lbY0 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdY0 <= lbY0(to_integer(s_rd_addr_y));
            if s_in_avid = '1' and s_par = '0' then
                lbY0(to_integer(s_pixel_x)) <= std_logic_vector(s_in_y);
            end if;
        end if;
    end process p_lbY0;

    p_lbY1 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdY1 <= lbY1(to_integer(s_rd_addr_y));
            if s_in_avid = '1' and s_par = '1' then
                lbY1(to_integer(s_pixel_x)) <= std_logic_vector(s_in_y);
            end if;
        end if;
    end process p_lbY1;

    p_lbU0 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdU0 <= lbU0(to_integer(s_rd_addr_u));
            if s_in_avid = '1' and s_par = '0' then
                lbU0(to_integer(s_pixel_x(C_Y_AW - 1 downto 1))) <= std_logic_vector(s_in_u);
            end if;
        end if;
    end process p_lbU0;

    p_lbU1 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdU1 <= lbU1(to_integer(s_rd_addr_u));
            if s_in_avid = '1' and s_par = '1' then
                lbU1(to_integer(s_pixel_x(C_Y_AW - 1 downto 1))) <= std_logic_vector(s_in_u);
            end if;
        end if;
    end process p_lbU1;

    p_lbV0 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdV0 <= lbV0(to_integer(s_rd_addr_v));
            if s_in_avid = '1' and s_par = '0' then
                lbV0(to_integer(s_pixel_x(C_Y_AW - 1 downto 1))) <= std_logic_vector(s_in_v);
            end if;
        end if;
    end process p_lbV0;

    p_lbV1 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdV1 <= lbV1(to_integer(s_rd_addr_v));
            if s_in_avid = '1' and s_par = '1' then
                lbV1(to_integer(s_pixel_x(C_Y_AW - 1 downto 1))) <= std_logic_vector(s_in_v);
            end if;
        end if;
    end process p_lbV1;

    --------------------------------------------------------------------------
    -- Output, 16 clocks after data_in.
    --------------------------------------------------------------------------
    data_out.hsync_n <= s_hsync_sr(C_TOTAL_LATENCY - 1);
    data_out.vsync_n <= s_vsync_sr(C_TOTAL_LATENCY - 1);
    data_out.field_n <= s_field_sr(C_TOTAL_LATENCY - 1);
    data_out.avid    <= s_avid_sr(C_TOTAL_LATENCY - 1);

    data_out.y <= std_logic_vector(r13_y);
    data_out.u <= std_logic_vector(r13_u);
    data_out.v <= std_logic_vector(r13_v);

end architecture lagoon;
