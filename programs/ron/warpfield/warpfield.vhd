-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- This file is part of Videomancer Community Programs.
-- See LICENSE file in the repository root for full license text.
--
-- Warpfield: starfield's radial sibling -- stars fly straight at you
-- (or away from you) instead of scrolling sideways.
--
-- Engine: 6 zoom SHELLS instead of starfield's 8 parallax layers. Each
-- shell samples the same cell-hash star field as starfield, but in a
-- scaled coordinate space S = BIAS + (pixel - centre) * k, where the
-- per-shell zoom step k sweeps three octaves (1 -> 1/8 in 1.15 fixed
-- point) per cycle. As k shrinks, a fixed star in scaled space moves
-- radially outward from the centre with speed proportional to its
-- distance -- the classic warp field -- and its glow kernel (sampled in
-- scaled space) magnifies 1x-8x on screen for free: a star spawns as a
-- pinpoint in a 32 px cell and leaves as a big flare in a 256 px one. Shell
-- phases sit 1/6 of a cycle (half an octave) apart; when a shell finishes
-- its sweep it re-seeds (new population, drawn far) while its brightness
-- envelope passes through zero, so the flow never pops.
--
-- v1.2.0 (2026-12-29): shiny stars, after the reference shader Ron sent.
--   * a star is a 1/d glow with thin hyperbola rays (|x*y| < c) and, in two
--     of the six looks, a weaker set at 45 degrees -- it was a small
--     gaussian dot;
--   * three octaves of zoom instead of one, so stars grow all the way in;
--   * weights are square roots of light with 16x headroom, so the skirts
--     have no bands and a dimmed star keeps its hot point;
--   * one tone ROM turns the composited weight into luma + chroma scale:
--     colour fades WITH the light (a halo goes to black, not to a flat
--     colour disc) and burns out to white in the core;
--   * Size is a gain on that weight: 1/d has no size of its own, so a
--     brighter star IS a bigger star;
--   * over video or nebula a star only adds light, but hides the colour
--     under it, so it keeps its own.
--
-- v1.3.0 (2026-12-31): the nebula no longer repeats (two readings of its
-- tile), Luma Mode draws the picture (K2 alone places the stars, a softened
-- camera tone sets their light, so none is cut at an edge), Warp creeps on
-- at 0, and everything moves at the 1080p30 speed in every format.
--
-- Per-pixel the shell coordinates are pure accumulators (+k per pixel,
-- +k per active line). All frame set-up (quadratic speed curve, centre
-- drift Lissajous via parabola sine, centre*k line origins, and a linear
-- interpolation of the exp2 zoom table -- 256 raw steps would give
-- visible radial judder at slow warp) runs through ONE shared 13x16
-- multiplier in a vblank sequencer. Rendering downstream of the hash
-- (kernel ROMs in EBR, twinkle, shimmer palettes, nebula background,
-- luma mode) is inherited from starfield; T8 overlays the stars on the
-- input picture (the star's light is added, the colour under it hidden by
-- the star's weight). 6 shells instead of 8 is the
-- fit budget: the render path scales linearly in shells and 8 was 115%
-- of the HX4K.
--
-- v1.1.3 (2026-10-17): K1/K4 labelled defaults (community fix, folded in):
-- the firmware loads a labelled default as its label INDEX, so K1 below 6
-- and K4 below 8 are taken as the label, not a knob position.
--
-- v1.1.4 (2026-10-17): resolution scaling. The shell coordinates run in
-- virtual 1080-line units, stepped from the video timing ID
-- (registers_in(8)): the per-pixel shell step is k * (1.0 / 1.5 / 2.0 at
-- 1080 / 720p / SD) and the per-line step k * (1080 / active lines, doubled
-- for interlace), both made by the vblank sequencer's shared multiplier; the
-- measured width/height (centre, drift) and the nebula raster count in the
-- same units. At 1080p every step is exactly 1.0 (identical to before); at
-- 720p and SD the cells, stars and nebula keep their size relative to the
-- screen height, and stars stay round on a 4:3 screen (SD = a 1440-wide
-- window of the 1080 canvas).
--
-- Register map (t_spi_ram, each std_logic_vector(9 downto 0)):
--   registers_in(0) = Layers     (6 zones: 1..6 shells)
--   registers_in(1) = Density    (0-1023)
--   registers_in(2) = Brightness (0-1023, linear multiply)
--   registers_in(3) = Palette (bits 9:7 = Silver/Candle/Twilight/Neon/
--                     Ember/Honey/Rainbow/B&W -- 8 distinct colour sets)
--   registers_in(4) = Size       (adds 0..3 glow levels, dithered per star)
--   registers_in(5) = Drift      (vanishing-point Lissajous amplitude)
--   registers_in(6) = Switches   (bit0=Dir bit1=Video bit2=Luma bit3=BG bit4=Gate)
--                     Video = stars composited OVER the input picture
--                     Lively mood (deeper, faster twinkle/shimmer) = Warp >= 50%
--   registers_in(7) = Warp       (P12 slider: speed, quadratic curve)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.warpfield_rom_pkg.all;
use work.all;

architecture warpfield of program_top is
    -- IO-align pad: 1 register stage after the program's own output so the
    -- data_in -> data_out latency (19 + 1 = 20 clocks) is a multiple of 4,
    -- as the SDK requires; must match processing_delay_clks in the TOML.
    constant C_PROCESSING_DELAY_CLKS : natural := 20;
    signal s_io_align_in : t_video_stream_yuv444_30b;
    type t_io_align_pad is array (0 to 0) of t_video_stream_yuv444_30b;
    signal s_io_align_pad : t_io_align_pad;

    constant LATENCY   : natural := 18;
    constant NUM_LYRS  : natural := 6;

    -- Scaled-space origin bias keeps shell coordinates unsigned:
    -- S spans BIAS +- ~47M (1440 units) at the far end, inside 27b.
    -- S(26:20) = cell (32 units), S(19:12) = place in it in 1/8 units.
    constant C_BIAS : unsigned(26 downto 0) := to_unsigned(67108864, 27);

    type t_pipe    is array (natural range <>) of t_video_stream_yuv444_30b;
    type t_u24_arr is array(0 to NUM_LYRS-1) of unsigned(23 downto 0);
    type t_u27_arr is array(0 to NUM_LYRS-1) of unsigned(26 downto 0);
    type t_u18_arr is array(0 to NUM_LYRS-1) of unsigned(17 downto 0);
    type t_u17_arr is array(0 to NUM_LYRS-1) of unsigned(16 downto 0);
    type t_u16_arr is array(0 to NUM_LYRS-1) of unsigned(15 downto 0);
    type t_u8_arr  is array(0 to NUM_LYRS-1) of unsigned(7 downto 0);
    type t_u5_arr  is array(0 to NUM_LYRS-1) of unsigned(4 downto 0);
    type t_u4_arr  is array(0 to NUM_LYRS-1) of unsigned(3 downto 0);
    type t_u2_arr  is array(0 to NUM_LYRS-1) of unsigned(1 downto 0);

    constant SEEDS : t_u16_arr := (
        x"A3B1", x"7C2D", x"D917", x"4E6F", x"B5C3", x"62E8"
    );

    -- Shell phase offsets: i * 65536/6 (one cycle = 65536 phase counts)
    constant C_LOFF : t_u24_arr := (
        to_unsigned(0, 24),     to_unsigned(10923, 24),
        to_unsigned(21845, 24), to_unsigned(32768, 24),
        to_unsigned(43691, 24), to_unsigned(54613, 24)
    );

    -- Kernel-ROM address code of a distance 0..63 (eighths of a unit): exact
    -- to 15, then in twos, then in fours (CODE_LO in gen_kernels.py)
    function f_code(m : unsigned(5 downto 0)) return unsigned is
    begin
        if m(5) = '1' then
            return "11" & m(4 downto 2);
        elsif m(4) = '1' then
            return "10" & m(3 downto 1);
        else
            return '0' & m(3 downto 0);
        end if;
    end function;

    signal pipe : t_pipe(0 to LATENCY - 1);

    -- Video delay for the overlay: an EBR circular buffer, NOT the FF pipe.
    -- Only pipe(0..3).y and the syncs are otherwise read, so yosys prunes
    -- the pipe's y/u/v chains; reading pipe(14).u/v made ~450 FFs live and
    -- overflowed the HX4K (7722 LC). Read pointer = write pointer - 13 so
    -- that, after the EBR output register and one fabric re-register, the
    -- sample lands at stage 4t2 (two before the output register) aligned
    -- with the star path.
    -- The pointers are never equal, so the RAM never reads the address being
    -- written (no_rw_check).
    type t_vdly is array (0 to 15) of std_logic_vector(31 downto 0);
    signal vdly_ram : t_vdly := (others => (others => '0'));
    attribute no_rw_check : boolean;
    attribute no_rw_check of vdly_ram : signal is true;
    signal vdly_wa  : unsigned(3 downto 0) := to_unsigned(0, 4);
    signal vdly_ra  : unsigned(3 downto 0) := to_unsigned(3, 4);
    signal vdly_q   : std_logic_vector(31 downto 0) := (others => '0');
    signal vdly_q2  : std_logic_vector(31 downto 0) := (others => '0');

    -- Raster tracking / measurement (width from the avid run, height from
    -- active-line count -- cascade's pattern; both halved for the centre).
    -- Resolution scaling: all of it counts virtual 1080-line units. s_xs is
    -- the x step in half units per pixel (2/3/4 = 1.0/1.5/2.0), s_ys the y
    -- step in 1/16 units per FIELD line. s_xcnt (Q.1) also serves as the
    -- nebula's pixel position (it replaces the old pixel_x): reset at hsync,
    -- so it holds the line's final count from avid fall to hsync, which the
    -- ~7-pixel-early nebula path samples at the right edge.
    signal s_xs         : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_ys         : unsigned(6 downto 0) := to_unsigned(16, 7);
    signal pix_ya       : unsigned(15 downto 0) := (others => '0');
    signal pixel_y      : unsigned(11 downto 0);
    signal prev_hsync_n : std_logic := '1';
    signal prev_vsync_n : std_logic := '1';
    signal s_sawact     : std_logic := '0';   -- active video seen since last frame start
    signal s_avid_q     : std_logic := '0';
    signal s_xcnt       : unsigned(12 downto 0) := (others => '0');
    signal s_lcnt       : unsigned(15 downto 0) := (others => '0');
    signal halfw_r      : unsigned(10 downto 0) := to_unsigned(640, 11);
    signal cyh_r        : unsigned(10 downto 0) := to_unsigned(240, 11);

    -- Global zoom phase: ph24(15:0) is the base shell phase, one cycle
    -- (three octaves of zoom) per 65536 counts; shells add C_LOFF so bits 19:16 of the per-shell
    -- sum are its re-seed epoch (changes exactly when the shell wraps).
    -- (three fraction bits below: see f_x5)
    signal ph27  : unsigned(26 downto 0) := (others => '0');

    -- Same speed in every format (v1.3.0): motion steps once per field, so
    -- each step is counted in eighths of the 1080p30 one: 60 fields 4, 50
    -- fields 5, 30 frames 8, 24 and 25 frames 10. f_x5 = five or ten,
    -- f_x2 = eight or ten.
    signal f_x5, f_x2 : std_logic := '0';
    signal step15   : unsigned(14 downto 0) := (others => '0');  -- step x 4 or x 5

    -- Per-shell frame constants published by the vblank sequencer: the
    -- per-pixel shell step k16 = k * x step and the per-line step ky = k *
    -- y step (both exactly k at 1080p)
    signal k16     : t_u17_arr := (others => to_unsigned(32768, 17));
    signal ky      : t_u18_arr := (others => to_unsigned(32768, 18));
    -- line origins x0 live in block RAM (256 x 32, words 248..253 = shells
    -- 0-5): written by the vblank sequencer, read back one shell per clock
    -- after each hsync to reload the horizontal accumulators (x0_walk 0..5,
    -- 6 = idle), long before the active line starts. The words below hold
    -- Luma Mode's column tones (see sm_h2), read and written while the walk
    -- is idle and outside the vertical blanking.
    type t_x0ram is array (0 to 255) of std_logic_vector(31 downto 0);
    signal x0_ram  : t_x0ram := (others => (others => '0'));
    attribute no_rw_check of x0_ram : signal is true;
    signal x0_rd   : std_logic_vector(31 downto 0) := (others => '0');
    signal x0_we   : std_logic := '0';
    signal x0_wa   : unsigned(7 downto 0) := (others => '0');
    signal x0_wd   : unsigned(26 downto 0) := (others => '0');
    signal x0_walk : unsigned(2 downto 0) := to_unsigned(6, 3);
    signal x0_ra   : unsigned(7 downto 0) := (others => '0');
    signal x0_v1, x0_v2 : std_logic := '0';
    signal x0_j1, x0_j2 : unsigned(2 downto 0) := (others => '0');
    signal epoch4  : t_u4_arr  := (others => (others => '0'));
    signal env_l   : t_u5_arr  := (others => (others => '0'));  -- shell fade 0..16
    -- glow level = 1 + Size, the
    -- same for all shells: fraction (dithers per star at 3p) and whole part
    signal lfrac_r : unsigned(7 downto 0) := (others => '0');
    signal lbase_r : unsigned(2 downto 0) := (others => '0');

    -- Per-shell live coordinate accumulators (the whole per-pixel cost of
    -- the zoom: one 27-bit add per shell per pixel / per active line)
    signal sx_acc : t_u27_arr := (others => (others => '0'));
    signal sy_acc : t_u27_arr := (others => (others => '0'));

    -- Vblank sequencer (one step every 8 clocks) + shared 13x16 serial
    -- multiplier (16 shift-add steps; started by s_mgo when a step writes
    -- s_ma/s_mb, done within the 32 clocks before the product is read)
    signal s_seq    : unsigned(8 downto 0) := (others => '0');
    signal s_run    : std_logic := '0';
    signal s_ce     : unsigned(2 downto 0) := (others => '0');
    signal s_mgo    : std_logic := '0';
    signal s_mcnt   : unsigned(4 downto 0) := (others => '0');
    signal s_ma     : unsigned(12 downto 0) := (others => '0');
    signal s_mb     : unsigned(15 downto 0) := (others => '0');
    signal s_mprod  : unsigned(28 downto 0) := (others => '0');
    signal step12   : unsigned(11 downto 0) := (others => '0');
    signal speed10_r : unsigned(9 downto 0) := (others => '0');
    signal amp10_r   : unsigned(9 downto 0) := (others => '0');
    signal size10_r  : unsigned(9 downto 0) := (others => '0');
    signal size_eff_r : unsigned(9 downto 0) := (others => '0');  -- size * 3/4: adds 0..3 levels
    signal p24_i    : unsigned(23 downto 0) := (others => '0');
    signal e18_r    : unsigned(17 downto 0) := (others => '0');  -- octave . table index . fraction
    signal oct_r    : unsigned(1 downto 0) := (others => '0');
    signal kfrac_r  : unsigned(7 downto 0) := (others => '0');
    signal t0_r     : unsigned(12 downto 0) := (others => '0');
    signal exp_a    : unsigned(7 downto 0) := (others => '0');
    signal exp_d    : std_logic_vector(12 downto 0) := (others => '0');

    -- Centre drift: two slow phase accumulators (Lissajous), parabola
    -- sine via the shared multiplier, amplitude by K6, scaled by the
    -- measured half-dimensions so the wander is aspect-proportional.
    signal dphx  : unsigned(18 downto 0) := (others => '0');     -- 16.3
    signal dphy  : unsigned(18 downto 0) := (others => '0');
    signal sgx_r, sgy_r : std_logic := '0';
    signal sxp_r, syp_r : unsigned(10 downto 0) := (others => '0');
    signal gx_r,  gy_r  : unsigned(9 downto 0)  := (others => '0');
    signal cx_r  : unsigned(10 downto 0) := to_unsigned(640, 11);
    signal cy_r  : unsigned(10 downto 0) := to_unsigned(240, 11);

    -- Registered knob helpers (threshold_r pattern from starfield)
    signal bright_s_r  : unsigned(9 downto 0) := (others => '0');  -- Brightness, registered
    signal lbright_r   : unsigned(9 downto 0) := (others => '0');  -- the same, held to the tone
    signal dens_r      : unsigned(9 downto 0) := (others => '0');  -- Density, registered
    signal hit_thr_r   : unsigned(15 downto 0) := (others => '0');
    signal tone_r      : unsigned(9 downto 0) := (others => '0');  -- light the camera allows

    -- Luma Mode's softened camera tone (v1.3.0, as in starfield), Q10.2.
    -- One word per 8-unit column (in x0_ram), averaged down the lines; sm_h2
    -- = running average along the columns, read one column ahead to cancel
    -- its own lag. The read port is shared by clock phase: this column (to
    -- update it) and the next one (to show it). A column is written after
    -- the picture has moved on to the next one, so the RAM never reads the
    -- address being written.
    signal sm_y, sm_h2, sm_q, sm_wd : unsigned(11 downto 0) := (others => '0');
    signal sm_wa, sm_colp : unsigned(7 downto 0) := (others => '0');
    signal sm_we    : std_logic := '0';
    signal sm_first : std_logic := '1';     -- first active line: load, not average
    -- free-running clock phase, set at every line start, and its delays
    signal ph       : std_logic := '0';
    signal ph_d     : std_logic_vector(1 to 3) := (others => '0');
    signal gate_r      : std_logic := '0';
    signal luma_mode_r : std_logic := '0';
    signal first_act_r : unsigned(2 downto 0) := (others => '0');
    signal pal_sel_r   : unsigned(2 downto 0) := (others => '0');
    signal bw_r        : std_logic := '0';
    signal bg_on_r     : std_logic := '0';
    signal dir_r       : std_logic := '0';
    signal mood_r      : std_logic := '0';
    signal video_on_r  : std_logic := '0';
    signal tw_rate_r   : unsigned(5 downto 0) := (others => '0');
    signal shim_rate_r : unsigned(7 downto 0) := (others => '0');

    -- Twinkle / shimmer animation state (advance once per field)
    signal tw_phase : unsigned(10 downto 0) := (others => '0');  -- 8.3
    signal shim_cnt : unsigned(15 downto 0) := (others => '0');

    -- Deep-space background (starfield's nebula, fixed slow drift). The cloud
    -- is two readings of the same tile on alternate clocks: one part as it
    -- is, two parts twice as large, turned and at half the drift, so the
    -- tile's 256-unit repeat does not show (v1.3.0).
    signal neb_yb     : unsigned(8 downto 0)  := (others => '0');
    signal neb_a      : signed(8 downto 0)    := (others => '0');
    signal neb_s      : signed(10 downto 0)   := (others => '0');
    signal neb_scroll : unsigned(15 downto 0) := (others => '0');
    signal bg1_addr   : unsigned(11 downto 0) := (others => '0');
    signal bg2_neb    : std_logic_vector(7 downto 0) := (others => '0');
    signal bg2_grad   : unsigned(6 downto 0) := (others => '0');
    signal bg3_w      : unsigned(6 downto 0) := (others => '0');
    signal bg4_y      : unsigned(9 downto 0) := (others => '0');
    signal bgain_r    : unsigned(4 downto 0) := (others => '0');  -- Brightness 0..11

    -- Stage 3a: hash pre-multiply (cell concat XOR seed XOR epoch)
    signal s3a_hx    : t_u8_arr := (others => (others => '0'));
    -- the hash input is (x cell, y cell): (hx*256 + hy) * 0x9E37 mod 2^16
    -- = ((hx * 0x37 + Y_hi) mod 256) & Y_lo with Y = hy * 0x9E37 mod 2^16,
    -- and hy is constant along a line -- so Y is computed once per line per
    -- shell (in the hsync walk) and only an 8-bit multiply-add stays per pixel
    signal y_hash    : t_u16_arr := (others => (others => '0'));
    signal yh_a      : unsigned(15 downto 0) := (others => '0');
    signal yh_p1, yh_p2 : unsigned(15 downto 0) := (others => '0');
    signal s3a_sub_x : t_u8_arr;

    -- Stage 3: hash finalised (after multiply + xor-shift)
    signal s3_hash  : t_u16_arr;
    signal s3_sub_x : t_u8_arr;

    -- Stage 3p: per-shell star properties straight off the hash. (No line
    -- position travels along: sy_acc only steps after the active line.)
    signal s3p_offset_x   : t_u4_arr;
    signal s3p_offset_y   : t_u4_arr;
    signal s3p_sub_x      : t_u8_arr;
    signal s3p_color_idx  : t_u2_arr;
    signal s3p_mag        : t_u2_arr;
    signal s3p_dith       : std_logic_vector(0 to NUM_LYRS-1) := (others => '0');
    signal s3p_pt         : t_u5_arr;
    signal s3p_active_hit : std_logic_vector(0 to NUM_LYRS-1) := (others => '0');

    -- Stage 4a1: glow-level combine + envelope
    signal s4a1_offset_x   : t_u4_arr;
    signal s4a1_offset_y   : t_u4_arr;
    signal s4a1_sub_x      : t_u8_arr;
    signal s4a1_lvl        : t_u2_arr;
    signal s4a1_color_idx  : t_u2_arr;
    signal s4a1_active_hit : std_logic_vector(0 to NUM_LYRS-1) := (others => '0');
    signal s4a1_env        : t_u5_arr;

    -- Stage 4ax: |sub - offset| per axis as ROM address codes, with
    -- in-range kill, and the envelope times the glow-level gain
    signal s4ax_cdx        : t_u5_arr;
    signal s4ax_cdy        : t_u5_arr;
    signal s4ax_color_idx  : t_u2_arr;
    signal s4ax_hit        : std_logic_vector(0 to NUM_LYRS-1) := (others => '0');
    signal s4ax_env        : t_u5_arr;

    -- Stage 4k0/4k1: kernel-ROM read + registered/masked read data
    signal s4k0_w   : t_u8_arr := (others => (others => '0'));
    signal s4k0_hit : std_logic_vector(0 to NUM_LYRS-1) := (others => '0');
    signal s4k0_ci  : t_u2_arr;
    signal s4k0_env : t_u5_arr;
    signal s4k1_w   : t_u8_arr := (others => (others => '0'));
    signal s4k1_ci  : t_u2_arr;
    signal s4k1_env : t_u5_arr;

    -- Stage 4e: per-shell envelope multiply (8x5)
    signal s4e_w  : t_u8_arr := (others => (others => '0'));
    signal s4e_ci : t_u2_arr;

    -- Stages 4c1/4c2: brightest star, 6 -> 3 -> 2 (weight + colour index)
    signal s4c1_max01_w, s4c1_max23_w, s4c1_max45_w    : unsigned(7 downto 0) := (others => '0');
    signal s4c1_max01_ci, s4c1_max23_ci, s4c1_max45_ci : unsigned(1 downto 0) := (others => '0');
    signal s4c2_max0123_w, s4c2_max45_w       : unsigned(7 downto 0) := (others => '0');
    signal s4c2_max0123_ci, s4c2_max45_ci     : unsigned(1 downto 0) := (others => '0');

    -- Stage 4c3: the last pair, sorted
    signal s4c3_hi : unsigned(7 downto 0) := (others => '0');
    signal s4c3_lo : unsigned(7 downto 0) := (others => '0');
    signal s4c3_ci : unsigned(1 downto 0) := (others => '0');

    -- Stages 4m1/4m2: hi + lo/4 (near enough the sum of two lights whose
    -- square roots these are), times Brightness with the palette's dim
    signal s4m1_w      : unsigned(7 downto 0) := (others => '0');
    signal s4m1_bright : unsigned(9 downto 0) := (others => '0');
    signal s4m1_ci     : unsigned(1 downto 0) := (others => '0');
    signal s4m2_w      : unsigned(7 downto 0) := (others => '0');
    signal s4m2_ci     : unsigned(1 downto 0) := (others => '0');

    -- Stage 4t1: tone-curve and shimmer-palette reads (EBR output
    -- registers) + how much the star covers the colour under it (0..4 = 0..1)
    signal s4t1_tone : std_logic_vector(15 downto 0) := (others => '0');
    signal s4t1_pal  : std_logic_vector(19 downto 0) := (others => '0');
    signal s4t1_a    : unsigned(2 downto 0) := (others => '0');
    -- Stage 4t2: the same in fabric registers; under-layer (video, nebula or
    -- black) as offsets from black / neutral
    signal s4t2_y    : unsigned(9 downto 0) := (others => '0');
    signal s4t2_c    : unsigned(5 downto 0) := (others => '0');
    signal s4t2_u, s4t2_v : signed(9 downto 0) := (others => '0');
    signal s4t2_a    : unsigned(2 downto 0) := (others => '0');
    signal s5u_y     : signed(10 downto 0) := (others => '0');
    signal s5u_u, s5u_v : signed(9 downto 0) := (others => '0');
    -- Stage 5a: star chroma = palette * chroma scale; the under-layer's
    -- chroma dimmed by the star's cover
    signal s5a_y     : unsigned(9 downto 0) := (others => '0');
    signal s5a_u, s5a_v : signed(9 downto 0) := (others => '0');
    signal s5a_uy    : signed(10 downto 0) := (others => '0');
    signal s5a_uu, s5a_uv : signed(9 downto 0) := (others => '0');
    -- Stage 5b: star light + under-layer, clamped, blanking gate
    signal s5_y : unsigned(9 downto 0);
    signal s5_u : unsigned(9 downto 0);
    signal s5_v : unsigned(9 downto 0);

    -- d * (1 - a/4), a = 0..4
    function f_under(d : signed; a : unsigned(2 downto 0)) return signed is
        variable r : signed(d'length-1 downto 0);
    begin
        case a is
            when "000"  => r := d;
            when "001"  => r := d - shift_right(d, 2);
            when "010"  => r := shift_right(d, 1);
            when "011"  => r := shift_right(d, 2);
            when others => r := (others => '0');
        end case;
        return r;
    end function;

    -- a + (b - a) / 2^n
    function f_ease(a, b : unsigned(11 downto 0); n : natural) return unsigned is
        variable d : signed(12 downto 0);
    begin
        d := signed('0' & b) - signed('0' & a);
        d := signed('0' & a) + shift_right(d, n);
        return unsigned(d(11 downto 0));
    end function;

    -- two chroma offsets added, back to offset binary, held to 64..960
    -- where the sum leaves the 10-bit range
    function f_chroma(a, b : signed(9 downto 0)) return unsigned is
        variable t : signed(10 downto 0);
    begin
        t := resize(a, 11) + resize(b, 11);
        if t(10) = t(9) then
            return unsigned((not t(9)) & t(8 downto 0));
        elsif t(10) = '0' then
            return to_unsigned(960, 10);
        else
            return to_unsigned(64, 10);
        end if;
    end function;

    -- Resolution scaling: per-mode steps from the video timing ID.
    -- x in half units per pixel: 1080 2 (1.0), 720p 3 (1.5), SD 4 (2.0:
    -- 720 px span 1440 units, a 4:3 window of the 1080 canvas).
    function f_vstep_x(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(4, 3);
            when 5 | 6 | 14     => return to_unsigned(3, 3);
            when others         => return to_unsigned(2, 3);
        end case;
    end function;
    -- y in 1/16 units per FIELD line (1080 / active lines, doubled for
    -- interlace; 480i 71/16 = 4.4375 ~ 2 x 1080/486).
    function f_vstep_y(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(71, 7);   -- 480i
            when 4          => return to_unsigned(36, 7);   -- 480p: 2.25
            when 8          => return to_unsigned(60, 7);   -- 576i: 3.75
            when 12         => return to_unsigned(30, 7);   -- 576p: 1.875
            when 5 | 6 | 14 => return to_unsigned(24, 7);   -- 720p: 1.5
            when 1 | 2 | 10 => return to_unsigned(32, 7);   -- 1080i: 2.0
            when others     => return to_unsigned(16, 7);   -- 1080p: 1.0
        end case;
    end function;

begin

    pixel_y <= pix_ya(15 downto 4);

    -- line-origin RAM: one write port, one registered read
    p_x0ram : process(clk)
    begin
        if rising_edge(clk) then
            if x0_we = '1' then
                x0_ram(to_integer(x0_wa)) <= "00000" & std_logic_vector(x0_wd);
            end if;
            x0_rd <= x0_ram(to_integer(x0_ra));
        end if;
    end process;

    process(clk)
        -- Controls
        variable v_k1          : unsigned(9 downto 0);
        variable density       : unsigned(9 downto 0);
        variable palette_sel   : unsigned(2 downto 0);
        variable bright        : unsigned(9 downto 0);
        variable dim_v         : std_logic_vector(1 downto 0);
        variable v_diff_y      : unsigned(9 downto 0);
        variable v_lum         : unsigned(9 downto 0);
        variable v_col         : unsigned(7 downto 0);

        -- Sequencer
        variable v_li   : integer range 0 to NUM_LYRS-1;
        variable v_tick : integer range 0 to 31;
        variable v_pos  : unsigned(11 downto 0);
        variable v_msum : unsigned(13 downto 0);
        variable v_phl8 : unsigned(7 downto 0);
        variable v_t1   : unsigned(12 downto 0);
        variable v_k    : unsigned(12 downto 0);

        -- Stage 3/4 per-shell
        variable hash_tmp      : unsigned(15 downto 0);
        variable v_hx8         : unsigned(7 downto 0);
        variable v_wj          : integer range 0 to NUM_LYRS-1;
        variable hash_v        : unsigned(15 downto 0);
        variable dith8         : unsigned(7 downto 0);
        variable lvl_i         : integer range -2 to 7;
        variable d6            : signed(5 downto 0);
        variable m6            : unsigned(5 downto 0);
        variable off5          : unsigned(4 downto 0);
        variable inr_x         : boolean;
        variable inr_y         : boolean;
        variable addr_v        : unsigned(9 downto 0);
        variable layer_active  : boolean;

        -- Twinkle envelope
        variable off8          : unsigned(7 downto 0);
        variable tri4          : unsigned(3 downto 0);
        variable env_d         : unsigned(4 downto 0);
        variable depth4        : unsigned(3 downto 0);
        variable env_t         : unsigned(4 downto 0);
        variable env_v         : unsigned(4 downto 0);
        variable prod12        : unsigned(11 downto 0);

        -- Background path
        variable sum12         : unsigned(11 downto 0);
        variable neb_p         : unsigned(11 downto 0);

        -- Composite
        variable vy, vu, vv    : unsigned(9 downto 0);
        variable sum9          : unsigned(8 downto 0);
        variable prod18        : unsigned(17 downto 0);
        variable paddr_v       : unsigned(8 downto 0);
        variable cprod         : signed(16 downto 0);
        variable ysum          : signed(11 downto 0);
    begin
        if rising_edge(clk) then

            ----------------------------------------------------------------
            -- Delay pipeline
            ----------------------------------------------------------------
            pipe(0) <= data_in;
            for i in 1 to LATENCY - 1 loop
                pipe(i) <= pipe(i - 1);
            end loop;

            -- video delay line (one write, one registered read -> EBR)
            vdly_ram(to_integer(vdly_wa)) <= "00" & data_in.y & data_in.u & data_in.v;
            vdly_q  <= vdly_ram(to_integer(vdly_ra));
            vdly_q2 <= vdly_q;
            vdly_wa <= vdly_wa + 1;
            vdly_ra <= vdly_ra + 1;

            ----------------------------------------------------------------
            -- Raster tracking + measurement + shell coordinate accumulators
            ----------------------------------------------------------------
            prev_hsync_n <= data_in.hsync_n;
            prev_vsync_n <= data_in.vsync_n;
            s_avid_q     <= data_in.avid;

            -- virtual-unit steps, free-running (the timing ID is static
            -- while a mode runs)
            s_xs <= f_vstep_x(registers_in(8)(3 downto 0));
            s_ys <= f_vstep_y(registers_in(8)(3 downto 0));

            -- (x runs on for 8 pixels past the picture's end, so that the
            -- softened tone has a next column at the right edge)
            if data_in.avid = '1' or pipe(6).avid = '1' then
                s_xcnt  <= s_xcnt + s_xs;
            end if;
            ph   <= not ph;
            ph_d <= ph & ph_d(1 to 2);
            if data_in.avid = '1' then
                for i in 0 to NUM_LYRS-1 loop
                    sx_acc(i) <= sx_acc(i) + resize(k16(i), 27);
                end loop;
            elsif s_avid_q = '1' then
                -- avid just fell: close the line measurement, step the
                -- vertical shell coordinates (ACTIVE lines only)
                if s_xcnt(12 downto 1) > to_unsigned(16, 12) then
                    halfw_r <= s_xcnt(12 downto 2);
                end if;
                s_lcnt <= s_lcnt + s_ys;
                for i in 0 to NUM_LYRS-1 loop
                    sy_acc(i) <= sy_acc(i) + resize(ky(i), 27);
                end loop;
            end if;

            if data_in.hsync_n = '0' and prev_hsync_n = '1' then
                s_xcnt  <= (others => '0');
                ph      <= '0';
                if s_sawact = '1' then
                    sm_first <= '0';
                end if;
                pix_ya  <= pix_ya + s_ys;
                x0_walk <= (others => '0');
            end if;

            -- line-origin reload: address, EBR read, then the load; the
            -- hash's per-line half Y rides the same walk (y cell, two adder
            -- stages, then the write)
            if x0_walk <= NUM_LYRS-1 then
                v_wj := to_integer(x0_walk);
            else
                v_wj := 0;
            end if;
            yh_a  <= resize(('0' & sy_acc(v_wj)(26 downto 20)) xor SEEDS(v_wj)(7 downto 0)
                            xor (epoch4(v_wj) & epoch4(v_wj)), 16);
            yh_p1 <= shift_left(yh_a, 15) + shift_left(yh_a, 13) - shift_left(yh_a, 9);
            yh_p2 <= shift_left(yh_a, 6) - shift_left(yh_a, 3) - yh_a;
            if x0_v2 = '1' then
                for i in 0 to NUM_LYRS-1 loop
                    if to_integer(x0_j2) = i then
                        y_hash(i) <= yh_p1 + yh_p2;
                    end if;
                end loop;
            end if;
            if x0_walk <= NUM_LYRS-1 then
                x0_j1   <= x0_walk;
                x0_v1   <= '1';
                x0_walk <= x0_walk + 1;
            else
                x0_v1   <= '0';
            end if;
            x0_v2 <= x0_v1;
            x0_j2 <= x0_j1;
            if x0_v2 = '1' then
                for i in 0 to NUM_LYRS-1 loop
                    if to_integer(x0_j2) = i then
                        sx_acc(i) <= unsigned(x0_rd(26 downto 0));
                    end if;
                end loop;
            end if;
            x0_we <= '0';

            ----------------------------------------------------------------
            -- Vblank sequencer: at vsync, latch knobs and start; then one
            -- small op every few clocks through the shared multiplier.
            -- Preamble (seq 0..47): speed curve, phase update, centre drift.
            -- Shell slots (seq 64 + 32*i): phase/epoch, zoom k from the
            -- exp2 EBR with linear interpolation, line origin x0 and the
            -- vertical accumulator seed, level/dither/fade envelope.
            -- Done at 256, well before the first active line.
            ----------------------------------------------------------------
            -- Frame start = the FIRST vsync edge after active video: analog
            -- vsync serrates (several edges per field), and every per-field
            -- step below must happen exactly once.
            s_ce  <= s_ce + 1;
            s_mgo <= '0';
            if data_in.avid = '1' then
                s_sawact <= '1';
            end if;
            if data_in.vsync_n = '0' and prev_vsync_n = '1' and s_sawact = '1' then
                s_sawact <= '0';
                s_seq <= (others => '0');
                s_run <= '1';
                sm_first <= '1';
                speed10_r <= unsigned(registers_in(7));
                amp10_r   <= unsigned(registers_in(5));
                size10_r  <= unsigned(registers_in(4));

                -- slow Lissajous wander (~59 s / ~95 s periods: 37 and 23
                -- eighths-counts) + gentle nebula drift
                case std_logic_vector'(f_x2 & f_x5) is     -- 4, 5, 8, 10 eighths
                    when "00"   => dphx <= dphx + 148; dphy <= dphy +  92; neb_scroll <= neb_scroll + 4;
                    when "01"   => dphx <= dphx + 185; dphy <= dphy + 115; neb_scroll <= neb_scroll + 5;
                    when "10"   => dphx <= dphx + 296; dphy <= dphy + 184; neb_scroll <= neb_scroll + 8;
                    when others => dphx <= dphx + 370; dphy <= dphy + 230; neb_scroll <= neb_scroll + 10;
                end case;

                -- animation phases
                tw_phase   <= tw_phase + resize(tw_rate_r, 11);
                shim_cnt   <= shim_cnt + resize(shim_rate_r, 16);

                -- height measurement (counted lines per field; halved)
                if s_lcnt(15 downto 4) > to_unsigned(8, 12) then
                    cyh_r <= s_lcnt(15 downto 5);
                end if;
                s_lcnt  <= (others => '0');
                pix_ya  <= (others => '0');
            elsif s_run = '1' and s_ce = 7 then
                s_seq <= s_seq + 1;
                if s_seq < to_unsigned(48, 9) then
                    case to_integer(s_seq) is
                        when 0 =>
                            -- quadratic speed curve: step = speed^2 / 256
                            s_ma <= resize(speed10_r, 13);
                            s_mb <= resize(speed10_r, 16);
                            s_mgo <= '1';
                        when 4 =>
                            -- (x 3/8: a cycle is three octaves, so this keeps
                            -- the outward speed on screen)
                            step12 <= resize(s_mprod(19 downto 10), 12)
                                    + resize(s_mprod(19 downto 11), 12);
                        when 5 =>
                            -- never quite still: a creep of 6 (an octave of
                            -- zoom in about 2 minutes) at 0, gone by 19 %
                            if speed10_r(9 downto 5) < 6 then
                                step12 <= step12 + (to_unsigned(6, 3) - speed10_r(7 downto 5));
                            end if;
                        when 6 =>
                            if f_x5 = '1' then
                                step15 <= resize(step12 & "00", 15) + resize(step12, 15);
                            else
                                step15 <= resize(step12 & "00", 15);
                            end if;
                        when 7 =>
                            if f_x2 = '1' then
                                step15 <= shift_left(step15, 1);
                            end if;
                        when 8 =>
                            if dir_r = '0' then
                                ph27 <= ph27 + resize(step15, 27);
                            else
                                ph27 <= ph27 - resize(step15, 27);
                            end if;
                        when 9 =>
                            -- parabola sine, X axis: quarter-fold the phase
                            if dphx(17) = '1' then
                                v_pos := not dphx(16 downto 5);
                            else
                                v_pos := dphx(16 downto 5);
                            end if;
                            s_ma  <= '0' & v_pos;
                            s_mb  <= to_unsigned(4096, 16) - resize(v_pos, 16);
                            s_mgo <= '1';
                            sgx_r <= dphx(18);
                        when 13 =>
                            sxp_r <= s_mprod(22 downto 12);
                            if dphy(17) = '1' then
                                v_pos := not dphy(16 downto 5);
                            else
                                v_pos := dphy(16 downto 5);
                            end if;
                            s_ma  <= '0' & v_pos;
                            s_mb  <= to_unsigned(4096, 16) - resize(v_pos, 16);
                            s_mgo <= '1';
                            sgy_r <= dphy(18);
                        when 17 =>
                            syp_r <= s_mprod(22 downto 12);
                            s_ma  <= resize(sxp_r, 13);
                            s_mb  <= resize(amp10_r, 16);
                            s_mgo <= '1';
                        when 21 =>
                            gx_r <= s_mprod(20 downto 11);
                            s_ma <= resize(syp_r, 13);
                            s_mb <= resize(amp10_r, 16);
                            s_mgo <= '1';
                        when 25 =>
                            gy_r <= s_mprod(20 downto 11);
                            s_ma <= resize(gx_r, 13);
                            s_mb <= resize(halfw_r, 16);
                            s_mgo <= '1';
                        when 29 =>
                            -- drift <= half-dim/2, so the centre never
                            -- leaves the picture (and is 0 until measured)
                            if sgx_r = '1' then
                                cx_r <= halfw_r - resize(s_mprod(19 downto 10), 11);
                            else
                                cx_r <= halfw_r + resize(s_mprod(19 downto 10), 11);
                            end if;
                            s_ma <= resize(gy_r, 13);
                            s_mb <= resize(cyh_r, 16);
                            s_mgo <= '1';
                        when 33 =>
                            if sgy_r = '1' then
                                cy_r <= cyh_r - resize(s_mprod(19 downto 10), 11);
                            else
                                cy_r <= cyh_r + resize(s_mprod(19 downto 10), 11);
                            end if;
                        when others => null;
                    end case;
                elsif s_seq >= to_unsigned(64, 9) and s_seq < to_unsigned(256, 9) then
                    v_li   := to_integer(s_seq(8 downto 5) - 2);
                    v_tick := to_integer(s_seq(4 downto 0));
                    case v_tick is
                        when 0 =>
                            p24_i <= ph27(26 downto 3) + C_LOFF(v_li);
                        when 1 =>
                            -- phase x 3 = octave (17:16) . exp2 index . fraction
                            e18_r <= resize(p24_i(15 downto 0), 18)
                                   + resize(p24_i(15 downto 0) & '0', 18);
                        when 2 =>
                            v_phl8 := p24_i(15 downto 8);
                            oct_r   <= e18_r(17 downto 16);
                            exp_a   <= e18_r(15 downto 8);
                            kfrac_r <= e18_r(7 downto 0);
                            -- re-seed epoch (XOR-folded into the hash at 3a)
                            epoch4(v_li) <= p24_i(19 downto 16);
                            -- light by depth: up to half over the first 32
                            -- phase counts, on to full by 160, out over the
                            -- last 32 (weights are square roots of light)
                            if v_phl8(7 downto 5) = "000" then
                                env_l(v_li) <= "00" & v_phl8(4 downto 2);
                            elsif v_phl8(7 downto 5) = "111" then
                                env_l(v_li) <= '0' & not v_phl8(4 downto 1);
                            elsif v_phl8 < to_unsigned(160, 8) then
                                env_l(v_li) <= resize(v_phl8(7 downto 4), 5) + 6;
                            else
                                env_l(v_li) <= to_unsigned(16, 5);
                            end if;
                        when 6 =>
                            t0_r  <= unsigned(exp_d);
                            exp_a <= e18_r(15 downto 8) + 1;   -- wraps 255 -> 0 (guarded below)
                        when 10 =>
                            -- interpolate k between adjacent exp2 entries:
                            -- k = T0 - frac * (T0 - T1) / 256. T[256] is the
                            -- octave end, 2048, not table entry 0 (= 4096).
                            if e18_r(15 downto 8) = x"FF" then
                                v_t1 := to_unsigned(2048, 13);
                            else
                                v_t1 := unsigned(exp_d);
                            end if;
                            s_ma <= resize(kfrac_r, 13);
                            s_mb <= resize(t0_r - v_t1, 16);   -- 2..12
                            s_mgo <= '1';
                        when 14 =>
                            v_k := t0_r - resize(s_mprod(12 downto 8), 13);
                            s_ma <= resize(cx_r, 13);
                            case oct_r is              -- 1.15 fixed point
                                when "00"   => s_mb <= v_k & "000";
                                when "01"   => s_mb <= '0' & v_k & "00";
                                when "10"   => s_mb <= "00" & v_k & '0';
                                when others => s_mb <= "000" & v_k;
                            end case;
                            s_mgo <= '1';
                        when 18 =>
                            x0_wd <= C_BIAS - s_mprod(26 downto 0);
                            x0_wa <= "11111" & to_unsigned(v_li, 3);
                            x0_we <= '1';
                            -- s_mb holds this shell's k from tick 14 to 26
                            s_ma <= resize(cy_r, 13);
                            s_mgo <= '1';
                        when 22 =>
                            sy_acc(v_li) <= C_BIAS - s_mprod(26 downto 0);
                            -- per-line step: k * y step (Q.4)
                            s_ma <= resize(s_ys, 13);
                            s_mgo <= '1';
                        when 26 =>
                            ky(v_li) <= s_mprod(21 downto 4);
                            -- per-pixel step: k * x step (Q.1)
                            s_ma <= resize(s_xs, 13);
                            s_mgo <= '1';
                        when 30 =>
                            k16(v_li) <= s_mprod(17 downto 1);
                        when others => null;
                    end case;
                else
                    if s_seq = to_unsigned(256, 9) then
                        s_run <= '0';
                    end if;
                end if;
            end if;

            -- shared serial multiplier: s_mprod = [H | L], L preloaded with
            -- the multiplier; each step adds s_ma to H when L(0) is set and
            -- shifts the pair right one bit.  16 steps leave s_ma * s_mb.
            if s_mgo = '1' then
                s_mprod <= (28 downto 16 => '0') & s_mb;
                s_mcnt  <= to_unsigned(16, 5);
            elsif s_mcnt /= 0 then
                if s_mprod(0) = '1' then
                    v_msum := ('0' & s_mprod(28 downto 16)) + ('0' & s_ma);
                else
                    v_msum := '0' & s_mprod(28 downto 16);
                end if;
                s_mprod <= v_msum & s_mprod(15 downto 1);
                s_mcnt  <= s_mcnt - 1;
            end if;
            -- Size knob scaled to 0..3 added glow levels (free-running, so
            -- the vsync latch stays a plain register copy)
            size_eff_r <= size10_r - shift_right(size10_r, 2);
            -- Brightness scales the stored weight, ahead of the tone curve, so
            -- it works like an exposure: less light = smaller cores and
            -- shorter halos. The nebula takes 0..11 sixteenths of it.
            bright := unsigned(registers_in(2));
            bright_s_r <= bright;
            bgain_r    <= resize(bright(9 downto 6), 5) - resize(bright(9 downto 8), 5)
                        - resize(bright(9 downto 9), 5);

            -- Luma Mode's softened camera tone: the last active pixel, and the
            -- column words: read this column (phase 0) or the next (phase 1)
            if pipe(0).avid = '1' then
                sm_y <= unsigned(pipe(0).y) & "00";
            end if;
            v_col := s_xcnt(11 downto 4);
            if x0_walk <= NUM_LYRS-1 then
                x0_ra <= "11111" & x0_walk;       -- line origins (see above)
            elsif ph = '1' then
                x0_ra <= v_col + 1;
            else
                x0_ra <= v_col;
            end if;
            sm_q  <= unsigned(x0_rd(11 downto 0));
            if ph_d(3) = '0' then
                -- this column: 1/8 of the way to the line's tone
                if sm_first = '1' then
                    sm_wd <= sm_y;
                else
                    sm_wd <= f_ease(sm_q, sm_y, 3);
                end if;
            else
                -- the next column: 1/4 of the way, every second pixel
                sm_h2 <= f_ease(sm_h2, sm_q, 2);
            end if;
            sm_colp <= v_col;
            sm_we   <= '0';
            if v_col /= sm_colp then
                sm_we <= '1';
                sm_wa <= sm_colp;
            end if;
            if sm_we = '1' then
                x0_wd(11 downto 0) <= sm_wd;
                x0_wa <= sm_wa;
                x0_we <= '1';
            end if;
            v_lum := sm_h2(11 downto 2);

            -- glow level from the Size knob: whole levels and the dither part
            lfrac_r <= size_eff_r(7 downto 0);
            lbase_r <= to_unsigned(1, 3) + resize(size_eff_r(9 downto 8), 3);
            -- zoom table read (EBR: registered address, sync read,
            -- consumed into fabric registers a few ticks later)
            exp_d <= C_EXP2(to_integer(exp_a));

            ----------------------------------------------------------------
            -- Registered knob helpers (quasi-static, one cycle stale)
            ----------------------------------------------------------------
            density      := unsigned(registers_in(1));
            -- labelled defaults (K1, K4): the firmware loads the label INDEX,
            -- so a value below the label count is the label, not a position
            if unsigned(registers_in(3)(9 downto 3)) = 0 then
                palette_sel := unsigned(registers_in(3)(2 downto 0));
            else
                palette_sel := unsigned(registers_in(3)(9 downto 7));
            end if;

            -- K1 Layers: 6 zones -> first active shell index 5..0
            v_k1 := unsigned(registers_in(0));
            if    v_k1 < to_unsigned(6, 10) then first_act_r <= to_unsigned(5, 3) - v_k1(2 downto 0);
            elsif v_k1 < to_unsigned(171, 10) then first_act_r <= to_unsigned(5, 3);
            elsif v_k1 < to_unsigned(342, 10) then first_act_r <= to_unsigned(4, 3);
            elsif v_k1 < to_unsigned(512, 10) then first_act_r <= to_unsigned(3, 3);
            elsif v_k1 < to_unsigned(683, 10) then first_act_r <= to_unsigned(2, 3);
            elsif v_k1 < to_unsigned(853, 10) then first_act_r <= to_unsigned(1, 3);
            else                                   first_act_r <= to_unsigned(0, 3);
            end if;

            luma_mode_r <= registers_in(6)(2);
            pal_sel_r   <= palette_sel;
            if palette_sel = "111" then          -- K4 position 8 = B&W
                bw_r <= '1';
            else
                bw_r <= '0';
            end if;
            bg_on_r     <= registers_in(6)(3);
            dir_r       <= registers_in(6)(0);

            video_on_r <= registers_in(6)(1);
            -- Lively mood rides the Warp slider: top half = deeper, faster
            -- twinkle and faster shimmer (the slider's climax)
            mood_r <= speed10_r(9);
            if speed10_r(9) = '1' then               -- hue orbit ~17 s
                case std_logic_vector'(f_x2 & f_x5) is
                    when "00"   => tw_rate_r <= to_unsigned(20, 6); shim_rate_r <= to_unsigned( 64, 8);
                    when "01"   => tw_rate_r <= to_unsigned(25, 6); shim_rate_r <= to_unsigned( 80, 8);
                    when "10"   => tw_rate_r <= to_unsigned(40, 6); shim_rate_r <= to_unsigned(128, 8);
                    when others => tw_rate_r <= to_unsigned(50, 6); shim_rate_r <= to_unsigned(160, 8);
                end case;
            else                                     -- hue orbit ~60 s
                case std_logic_vector'(f_x2 & f_x5) is
                    when "00"   => tw_rate_r <= to_unsigned( 8, 6); shim_rate_r <= to_unsigned(18, 8);
                    when "01"   => tw_rate_r <= to_unsigned(10, 6); shim_rate_r <= to_unsigned(22, 8);
                    when "10"   => tw_rate_r <= to_unsigned(16, 6); shim_rate_r <= to_unsigned(36, 8);
                    when others => tw_rate_r <= to_unsigned(20, 6); shim_rate_r <= to_unsigned(45, 8);
                end case;
            end if;
            -- field-rate scale from the timing ID (see f_x5 / f_x2)
            case to_integer(unsigned(registers_in(8)(3 downto 0))) is
                when 1 | 5 | 8 | 12 => f_x5 <= '1'; f_x2 <= '0';
                when 7 | 13         => f_x5 <= '0'; f_x2 <= '1';
                when 3 | 9 | 11     => f_x5 <= '1'; f_x2 <= '1';
                when others         => f_x5 <= '0'; f_x2 <= '0';
            end case;

            -- Density threshold: K2 x 48 of 65536, in both modes. In Luma
            -- Mode the camera sets the light, not the places: a star that came
            -- and went with the tone under it would be cut in two at every
            -- edge of the picture and blink in flight.
            dens_r    <= density;
            hit_thr_r <= (resize(dens_r, 12) + (resize(dens_r, 11) & '0')) & "0000";

            -- Luma Mode's light: Brightness, but never more than the tone
            -- under the star allows: none on black, full from 576 up (Gate:
            -- none up to 256, full from 512)
            gate_r <= registers_in(6)(4);
            if gate_r = '1' then
                v_diff_y := v_lum - to_unsigned(256, 10);
                if v_lum(9) = '1' then
                    tone_r <= (others => '1');
                elsif v_lum(8) = '1' then
                    tone_r <= v_diff_y(7 downto 0) & "00";
                else
                    tone_r <= (others => '0');
                end if;
            else
                v_diff_y := v_lum - to_unsigned(64, 10);
                if v_lum < to_unsigned(64, 10) then
                    tone_r <= (others => '0');
                elsif v_diff_y(9) = '1' then
                    tone_r <= (others => '1');
                else
                    tone_r <= v_diff_y(8 downto 0) & '0';
                end if;
            end if;
            if luma_mode_r = '1' and tone_r < bright_s_r then
                lbright_r <= tone_r;
            else
                lbright_r <= bright_s_r;
            end if;

            ----------------------------------------------------------------
            -- STAGE 3a : cell hash pre-multiply. Shell cell coordinates
            -- come straight off the live accumulators: cell = S(26:20),
            -- sub-cell = S(19:12) (cells are 32 scaled units, in eighths). The 4-bit
            -- re-seed epoch is replicated and XOR-folded with the constant
            -- shell seed (3-input XOR per bit, still one LUT).
            ----------------------------------------------------------------
            for i in 0 to NUM_LYRS-1 loop
                s3a_hx(i) <= ('0' & sx_acc(i)(26 downto 20)) xor SEEDS(i)(15 downto 8)
                             xor (epoch4(i) & epoch4(i));
                s3a_sub_x(i) <= sx_acc(i)(19 downto 12);
            end loop;

            ----------------------------------------------------------------
            -- STAGE 3 : hash multiply + finalise
            ----------------------------------------------------------------
            for i in 0 to NUM_LYRS-1 loop
                -- x 0x9E37 mod 2^16 in canonical signed-digit form
                -- (2^15 + 2^13 - 2^9 + 2^6 - 2^3 - 1): 5 adders instead of
                -- the 9 yosys makes of the 10-set-bit constant (-384 LUT)
                v_hx8     := shift_left(s3a_hx(i), 6) - shift_left(s3a_hx(i), 3)
                           - s3a_hx(i) + y_hash(i)(15 downto 8);
                hash_tmp  := v_hx8 & y_hash(i)(7 downto 0);
                hash_tmp  := hash_tmp xor shift_right(hash_tmp, 5);
                hash_tmp  := hash_tmp xor (hash_tmp(10 downto 0) & "00000");
                s3_hash(i)  <= hash_tmp;
                s3_sub_x(i) <= s3a_sub_x(i);
            end loop;

            ----------------------------------------------------------------
            -- STAGE 3p : per-shell star properties straight off the hash.
            -- Low hash bits carry the entropy for surviving stars (the
            -- presence test biases high bits toward zero) -- see starfield.
            ----------------------------------------------------------------
            for i in 0 to NUM_LYRS-1 loop
                layer_active := i >= to_integer(first_act_r);

                hash_v := s3_hash(i);
                -- Star position: 4 bits an axis over the middle half cell. The
                -- xor sets were picked by search over every shell and epoch,
                -- scored on what shows: near twins side by side, shared rows,
                -- shared columns (big cells show them as pairs and lines).
                s3p_offset_x(i) <= (hash_v(0) xor hash_v(3) xor hash_v(4))
                                 & (hash_v(2) xor hash_v(8))
                                 & (hash_v(2) xor hash_v(4))
                                 & (hash_v(0) xor hash_v(6) xor hash_v(7));
                s3p_offset_y(i) <= (hash_v(5) xor hash_v(8))
                                 & (hash_v(3) xor hash_v(7))
                                 & (hash_v(1) xor hash_v(4) xor hash_v(5))
                                 & (hash_v(1) xor hash_v(3) xor hash_v(6));
                s3p_color_idx(i) <= hash_v(5 downto 4) xor hash_v(9 downto 8);
                -- the level fraction dithers per star
                dith8 := hash_v(11 downto 4) xor hash_v(7 downto 0);
                if dith8 < lfrac_r then
                    s3p_dith(i) <= '1';
                else
                    s3p_dith(i) <= '0';
                end if;
                s3p_mag(i)  <= hash_v(7 downto 6) xor hash_v(1 downto 0);
                s3p_sub_x(i) <= s3_sub_x(i);
                -- Manual-mode Gate thins the field to the two bold
                -- magnitude classes (mag(1) = hash(7) xor hash(1))
                if layer_active and hash_v < hit_thr_r
                   and not (gate_r = '1' and luma_mode_r = '0'
                            and (hash_v(7) xor hash_v(1)) = '1') then
                    s3p_active_hit(i) <= '1';
                else
                    s3p_active_hit(i) <= '0';
                end if;

                -- Twinkle phase position: per-star offset + global phase,
                -- per-star 1x/2x rate select
                -- (32 steps a turn)
                off8 := dith8(3 downto 0) & dith8(7 downto 4);
                if (hash_v(10) xor hash_v(0)) = '1' then
                    s3p_pt(i) <= off8(7 downto 3) + tw_phase(9 downto 5);
                else
                    s3p_pt(i) <= off8(7 downto 3) + tw_phase(10 downto 6);
                end if;
            end loop;

            ----------------------------------------------------------------
            -- STAGE 4a1 : glow-level combine.
            -- Level 0..3 = 1 + Size (with the per-star dither verdict blending
            -- adjacent levels, and the Luma-Mode carry) - per-star magnitude
            -- penalty: how much light the star gives.
            ----------------------------------------------------------------
            for i in 0 to NUM_LYRS-1 loop
                lvl_i := to_integer(lbase_r);
                if s3p_dith(i) = '1' then
                    lvl_i := lvl_i + 1;
                end if;
                if s3p_mag(i) = "10" then
                    lvl_i := lvl_i - 1;
                elsif s3p_mag(i) = "11" then
                    lvl_i := lvl_i - 2;
                end if;
                if lvl_i < 0 then
                    lvl_i := 0;
                elsif lvl_i > 3 then
                    lvl_i := 3;
                end if;

                -- Twinkle envelope (triangle fold; Lively dips deeper)
                if s3p_pt(i)(4) = '1' then
                    tri4 := not s3p_pt(i)(3 downto 0);
                else
                    tri4 := s3p_pt(i)(3 downto 0);
                end if;
                if mood_r = '1' then
                    depth4 := tri4;
                    if depth4 > to_unsigned(12, 4) then
                        depth4 := to_unsigned(12, 4);
                    end if;
                else
                    depth4 := '0' & tri4(3 downto 1);
                end if;
                env_t := to_unsigned(16, 5) - resize(depth4, 5);

                -- Combined envelope: twinkle x shell spawn/wrap fade
                if env_t < env_l(i) then
                    env_v := env_t;
                else
                    env_v := env_l(i);
                end if;

                s4a1_offset_x(i)  <= s3p_offset_x(i);
                s4a1_offset_y(i)  <= s3p_offset_y(i);
                s4a1_sub_x(i)     <= s3p_sub_x(i);
                s4a1_lvl(i)       <= to_unsigned(lvl_i, 2);
                s4a1_color_idx(i) <= s3p_color_idx(i);
                s4a1_active_hit(i) <= s3p_active_hit(i);
                s4a1_env(i)       <= env_v;
            end loop;

            ----------------------------------------------------------------
            -- STAGE 4ax : |sub - offset| per axis with in-range kill, straight
            -- to the ROM address codes; envelope times glow-level gain (16,
            -- 14, 12, 8 of 16).
            ----------------------------------------------------------------
            for i in 0 to NUM_LYRS-1 loop
                -- offsets are whole units, so the three fraction bits pass
                -- by the subtract; |d| = one's complement (0..63 both sides
                -- of a centre between two steps); in range = +-8 units
                off5 := s4a1_offset_x(i)(3) & (not s4a1_offset_x(i)(3))
                      & s4a1_offset_x(i)(2 downto 0);
                d6 := signed('0' & s4a1_sub_x(i)(7 downto 3)) - signed('0' & off5);
                inr_x := d6(5) = d6(4) and d6(4) = d6(3);
                m6 := unsigned(d6(2 downto 0)) & s4a1_sub_x(i)(2 downto 0);
                if d6(5) = '1' then
                    m6 := not m6;
                end if;
                s4ax_cdx(i) <= f_code(m6);

                off5 := s4a1_offset_y(i)(3) & (not s4a1_offset_y(i)(3))
                      & s4a1_offset_y(i)(2 downto 0);
                d6 := signed('0' & sy_acc(i)(19 downto 15)) - signed('0' & off5);
                inr_y := d6(5) = d6(4) and d6(4) = d6(3);
                m6 := unsigned(d6(2 downto 0)) & sy_acc(i)(14 downto 12);
                if d6(5) = '1' then
                    m6 := not m6;
                end if;
                s4ax_cdy(i) <= f_code(m6);

                if s4a1_active_hit(i) = '1' and inr_x and inr_y then
                    s4ax_hit(i) <= '1';
                else
                    s4ax_hit(i) <= '0';
                end if;
                case s4a1_lvl(i) is
                    when "11"   => env_d := (others => '0');
                    when "10"   => env_d := shift_right(s4a1_env(i), 3);
                    when "01"   => env_d := shift_right(s4a1_env(i), 2);
                    when others => env_d := shift_right(s4a1_env(i), 1);
                end case;
                s4ax_env(i)       <= s4a1_env(i) - env_d;
                s4ax_color_idx(i) <= s4a1_color_idx(i);
            end loop;

            ----------------------------------------------------------------
            -- STAGE 4k0 : kernel-ROM synchronous read (6 separately-named
            -- constants -- GHDL merges an array-of-arrays into one ROM and
            -- crashes, see starfield)
            ----------------------------------------------------------------
            addr_v := s4ax_cdy(0) & s4ax_cdx(0);
            s4k0_w(0) <= unsigned(C_KERNEL_L0(to_integer(addr_v)));
            addr_v := s4ax_cdy(1) & s4ax_cdx(1);
            s4k0_w(1) <= unsigned(C_KERNEL_L1(to_integer(addr_v)));
            addr_v := s4ax_cdy(2) & s4ax_cdx(2);
            s4k0_w(2) <= unsigned(C_KERNEL_L2(to_integer(addr_v)));
            addr_v := s4ax_cdy(3) & s4ax_cdx(3);
            s4k0_w(3) <= unsigned(C_KERNEL_L3(to_integer(addr_v)));
            addr_v := s4ax_cdy(4) & s4ax_cdx(4);
            s4k0_w(4) <= unsigned(C_KERNEL_L4(to_integer(addr_v)));
            addr_v := s4ax_cdy(5) & s4ax_cdx(5);
            s4k0_w(5) <= unsigned(C_KERNEL_L5(to_integer(addr_v)));
            for i in 0 to NUM_LYRS-1 loop
                s4k0_hit(i) <= s4ax_hit(i);
                s4k0_ci(i)  <= s4ax_color_idx(i);
                s4k0_env(i) <= s4ax_env(i);
            end loop;

            ----------------------------------------------------------------
            -- STAGE 4k1 : register the ROM data, masked by the hit flag
            ----------------------------------------------------------------
            for i in 0 to NUM_LYRS-1 loop
                if s4k0_hit(i) = '1' then
                    s4k1_w(i) <= s4k0_w(i);
                else
                    s4k1_w(i) <= (others => '0');
                end if;
                s4k1_ci(i)  <= s4k0_ci(i);
                s4k1_env(i) <= s4k0_env(i);
            end loop;

            ----------------------------------------------------------------
            -- STAGE 4e : per-shell envelope multiply (8x5, >> 4)
            ----------------------------------------------------------------
            -- (env is 0..16: 16 is the only value with bit 4 set, and
            -- passes w unchanged; the rest is an 8x4 multiply)
            for i in 0 to NUM_LYRS-1 loop
                if s4k1_env(i)(4) = '1' then
                    s4e_w(i) <= s4k1_w(i);
                else
                    prod12 := s4k1_w(i) * s4k1_env(i)(3 downto 0);
                    s4e_w(i) <= prod12(11 downto 4);
                end if;
                s4e_ci(i) <= s4k1_ci(i);
            end loop;

            ----------------------------------------------------------------
            -- BACKGROUND path: drifting nebula + vertical gradient (S10)
            ----------------------------------------------------------------
            -- phase 0: 4x stretch, 256-unit wrapping tile. Phase 1: 8x
            -- stretch, turned (column x + y/2, row y - x/4), half the drift
            neb_yb <= pixel_y(9 downto 1) + neb_scroll(13 downto 5);
            sum12 := s_xcnt(12 downto 1) + neb_scroll(15 downto 4);
            sum9  := s_xcnt(9 downto 1) + neb_yb;
            if ph = '1' then
                bg1_addr <= (pixel_y(8 downto 3) - s_xcnt(11 downto 6)) & sum9(8 downto 3);
            else
                bg1_addr <= pixel_y(7 downto 2) & sum12(7 downto 2);
            end if;

            bg2_neb <= C_NEBULA(to_integer(bg1_addr));
            if pixel_y(11 downto 5) < to_unsigned(24, 7) then
                bg2_grad <= to_unsigned(24, 7) - resize(pixel_y(11 downto 5), 7);
            else
                bg2_grad <= (others => '0');
            end if;

            -- (small - 30 + 2 x large) / 8 without the tile's two lowest bits (a
            -- block RAM less), not below 0, + gradient: the mean
            -- and the contrast of the single tile
            if ph_d(2) = '0' then
                neb_a <= shift_left(signed(resize(unsigned(bg2_neb(7 downto 2)), 9)), 2) - 30;
            else
                neb_s <= resize(neb_a, 11)
                         + shift_left(signed(resize(unsigned(bg2_neb(7 downto 2)), 11)), 3);
            end if;
            if bg_on_r = '1' and neb_s(10) = '1' then
                bg3_w <= bg2_grad;
            elsif bg_on_r = '1' then
                bg3_w <= unsigned(neb_s(9 downto 3)) + bg2_grad;
            else
                bg3_w <= (others => '0');
            end if;
            neb_p := bg3_w * bgain_r;            -- luma above black
            bg4_y <= neb_p(11 downto 2);

            ----------------------------------------------------------------
            -- STAGE 4c1 : brightest of each pair (6->3)
            ----------------------------------------------------------------
            if s4e_w(0) >= s4e_w(1) then
                s4c1_max01_w <= s4e_w(0); s4c1_max01_ci <= s4e_ci(0);
            else
                s4c1_max01_w <= s4e_w(1); s4c1_max01_ci <= s4e_ci(1);
            end if;
            if s4e_w(2) >= s4e_w(3) then
                s4c1_max23_w <= s4e_w(2); s4c1_max23_ci <= s4e_ci(2);
            else
                s4c1_max23_w <= s4e_w(3); s4c1_max23_ci <= s4e_ci(3);
            end if;
            if s4e_w(4) >= s4e_w(5) then
                s4c1_max45_w <= s4e_w(4); s4c1_max45_ci <= s4e_ci(4);
            else
                s4c1_max45_w <= s4e_w(5); s4c1_max45_ci <= s4e_ci(5);
            end if;

            ----------------------------------------------------------------
            -- STAGE 4c2 : 3->2 (pair 45 rides through)
            ----------------------------------------------------------------
            if s4c1_max01_w >= s4c1_max23_w then
                s4c2_max0123_w <= s4c1_max01_w; s4c2_max0123_ci <= s4c1_max01_ci;
            else
                s4c2_max0123_w <= s4c1_max23_w; s4c2_max0123_ci <= s4c1_max23_ci;
            end if;
            s4c2_max45_w  <= s4c1_max45_w;
            s4c2_max45_ci <= s4c1_max45_ci;

            ----------------------------------------------------------------
            -- STAGE 4c3 : sort the last pair 
            ----------------------------------------------------------------
            if s4c2_max0123_w >= s4c2_max45_w then
                s4c3_hi <= s4c2_max0123_w;
                s4c3_lo <= s4c2_max45_w;
                s4c3_ci <= s4c2_max0123_ci;
            else
                s4c3_hi <= s4c2_max45_w;
                s4c3_lo <= s4c2_max0123_w;
                s4c3_ci <= s4c2_max45_ci;
            end if;

            ----------------------------------------------------------------
            -- STAGE 4m1 : hi + lo/4, and the Brightness operand with the
            -- palette entry's dim (silver, gold, amber...)
            ----------------------------------------------------------------
            sum9 := resize(s4c3_hi, 9) + resize(s4c3_lo(7 downto 2), 9);
            if sum9(8) = '1' then
                s4m1_w <= (others => '1');
            else
                s4m1_w <= sum9(7 downto 0);
            end if;
            dim_v := C_PALDIM(to_integer(pal_sel_r & s4c3_ci));
            case dim_v is
                when "01"   => s4m1_bright <= lbright_r - shift_right(lbright_r, 4);
                when "10"   => s4m1_bright <= lbright_r - shift_right(lbright_r, 3);
                when "11"   => s4m1_bright <= lbright_r - shift_right(lbright_r, 2);
                when others => s4m1_bright <= lbright_r;
            end case;
            s4m1_ci <= s4c3_ci;

            ----------------------------------------------------------------
            -- STAGE 4m2 : shared 8x10 brightness multiply
            ----------------------------------------------------------------
            prod18  := s4m1_w * s4m1_bright;
            s4m2_w  <= prod18(17 downto 10);
            s4m2_ci <= s4m1_ci;

            ----------------------------------------------------------------
            -- STAGE 4t1 : tone-curve + shimmer-palette EBR reads, and the
            -- star's cover of the COLOUR under it: whole from full coloured
            -- light (64) inward, so a star keeps its own colour and does not
            -- blend with the video. Luma is never covered, only added to: a
            -- core would else be darker than a bright picture round it
            ----------------------------------------------------------------
            s4t1_tone <= C_TONE(to_integer(s4m2_w));
            paddr_v   := shim_cnt(15 downto 12) & pal_sel_r & s4m2_ci;
            s4t1_pal  <= C_SHIMPAL(to_integer(paddr_v));
            if    s4m2_w >= to_unsigned(64, 8) then s4t1_a <= "100";
            elsif s4m2_w >= to_unsigned(48, 8) then s4t1_a <= "011";
            elsif s4m2_w >= to_unsigned(40, 8) then s4t1_a <= "010";
            elsif s4m2_w >= to_unsigned(24, 8) then s4t1_a <= "001";
            else                                    s4t1_a <= "000";
            end if;

            ----------------------------------------------------------------
            -- STAGE 4t2 : ROM data into fabric registers + the under-layer.
            -- Video (T8): the delayed input picture, with a faint blue-violet
            -- cast under Deep Space. Else the nebula, or black.
            ----------------------------------------------------------------
            s4t2_y <= unsigned(s4t1_tone(15 downto 6));
            s4t2_c <= unsigned(s4t1_tone(5 downto 0));
            s4t2_u <= signed(s4t1_pal(19 downto 10));
            s4t2_v <= signed(s4t1_pal(9 downto 0));
            s4t2_a <= s4t1_a;
            if video_on_r = '1' then
                vy := unsigned(vdly_q2(29 downto 20));
                vu := unsigned(vdly_q2(19 downto 10));
                vv := unsigned(vdly_q2(9 downto 0));
                if bg_on_r = '1' and bw_r = '0' then
                    if vu > to_unsigned(20, 10) then
                        vu := vu - to_unsigned(20, 10);
                    end if;
                    if vv < to_unsigned(996, 10) then
                        vv := vv + to_unsigned(27, 10);
                    end if;
                end if;
                s5u_y <= signed('0' & vy) - to_signed(64, 11);
                s5u_u <= signed((not vu(9)) & vu(8 downto 0));
                s5u_v <= signed((not vv(9)) & vv(8 downto 0));
            else
                s5u_y <= signed('0' & bg4_y);
                if bg_on_r = '1' and bw_r = '0' then
                    s5u_u <= to_signed(-82, 10);
                    s5u_v <= to_signed(108, 10);
                else
                    s5u_u <= (others => '0');
                    s5u_v <= (others => '0');
                end if;
            end if;

            ----------------------------------------------------------------
            -- STAGE 5a : star chroma = palette * scale; under-layer
            ----------------------------------------------------------------
            s5a_y  <= s4t2_y;
            cprod  := s4t2_u * signed('0' & s4t2_c);
            s5a_u  <= cprod(15 downto 6);
            cprod  := s4t2_v * signed('0' & s4t2_c);
            s5a_v  <= cprod(15 downto 6);
            s5a_uy <= s5u_y;
            s5a_uu <= f_under(s5u_u, s4t2_a);
            s5a_uv <= f_under(s5u_v, s4t2_a);

            ----------------------------------------------------------------
            -- STAGE 5b : star + under-layer + blanking gate. The tone curve
            -- includes black (64) and tops out at 768: full-scale Y clips RGB
            -- on hardware. Outside the latency-aligned avid the output is
            -- neutral black.
            ----------------------------------------------------------------
            if pipe(LATENCY - 2).avid = '0' then
                s5_y <= to_unsigned(64, 10);
                s5_u <= to_unsigned(512, 10);
                s5_v <= to_unsigned(512, 10);
            else
                ysum := resize(s5a_uy, 12) + signed(resize(s5a_y, 12));
                if ysum(10) = '1' then
                    s5_y <= (others => '1');
                else
                    s5_y <= unsigned(ysum(9 downto 0));
                end if;
                s5_u <= f_chroma(s5a_uu, s5a_u);
                s5_v <= f_chroma(s5a_uv, s5a_v);
            end if;

            ----------------------------------------------------------------
            -- OUTPUT
            ----------------------------------------------------------------
            s_io_align_in    <= pipe(LATENCY - 1);
            s_io_align_in.y  <= std_logic_vector(s5_y);
            s_io_align_in.u  <= std_logic_vector(s5_u);
            s_io_align_in.v  <= std_logic_vector(s5_v);

        end if;
    end process;

    -- IO-align pad: video and syncs delayed together, so only the total
    -- latency changes (19 -> 20).
    p_io_align_pad : process(clk)
    begin
        if rising_edge(clk) then
            s_io_align_pad(0) <= s_io_align_in;
        end if;
    end process p_io_align_pad;

    data_out <= s_io_align_pad(0);

end architecture warpfield;
