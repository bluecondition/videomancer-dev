-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- This file is part of Videomancer Community Programs.
-- See LICENSE file in the repository root for full license text.
--
-- Starfield: shader-inspired glowing parallax starfield generator
--
-- 8 depth layers, cell-based star placement: the cells double from 16 px
-- (layers 0, 1: dust) over 32 and 64 to 128 and 256 px (layers 6, 7: a few
-- big stars). Each star comes from its layer's kernel ROM in EBR (see
-- gen_kernels.py for the shapes and the address layouts). Kernels are
-- cell-safe: a star sits in the middle half of its cell and reaches a
-- quarter of it, because the neighbouring cell draws only its own star.
-- Per-star colours from eight palettes. Luma Mode draws the incoming
-- picture in stars: the four far layers get cells a quarter as wide (4 and
-- 8 px), and the picture's brightness sets how many of them hold a star and
-- how bright every star is. T8 Video puts the stars over the input picture.
--
-- v3.4.0 (2026-12-31): much smaller stars in Luma Mode, so that faces read
-- (fine_r and what it switches). The tone is taken per pixel, for density and
-- for light; the softened tone of v3.3.0 and its block RAM are gone. Layers
-- counts from the smallest stars up there. Without Luma Mode nothing changed.
--
-- v3.3.0 (2026-12-31): the nebula no longer repeats (two readings of its
-- tile), the nearest layers stretch into streaks in the top third of Speed,
-- and everything moves at the 1080p30 speed in every format.
--
-- v3.2.0 (2026-12-29): shiny stars, after the reference shader Ron sent.
--   * a star is a 1/d glow with thin hyperbola rays (|x*y| < c) and, on
--     some, a weaker set at 45 degrees -- it was a small gaussian dot;
--   * weights are square roots of light with 16x headroom, so the skirts
--     have no bands and a dimmed star keeps its hot point;
--   * one tone ROM turns the composited weight into luma + chroma scale:
--     colour fades WITH the light (a halo goes to black, not to a flat
--     colour disc) and burns out to white in the core;
--   * Glow is a gain on that weight: 1/d has no size of its own, so a
--     brighter star IS a bigger star;
--   * over video or nebula a star only adds light, but hides the colour
--     under it, so it keeps its own.
--
-- v3.1.3 (2026-10-17): resolution scaling. The pixel and line counters run
-- in virtual 1080-line units, stepped per pixel / per field line from the
-- video timing ID (registers_in(8)): 1.0 at 1080p (identical to before),
-- 1.5 at 720p, and at SD 2.0 across (a 1440-wide 4:3 window) and ~4.44 per
-- 480i field line, so cells, stars, nebula and scroll keep their size
-- relative to the screen height and stars stay round on a 4:3 screen. The
-- cost is paid by dropping the line-position delay chain (pixel_y is
-- constant across every active line, so the stages read it directly).
--
-- Optimised for iCE40 HX4K: kernels live in otherwise-unused EBR; the
-- only wide multiplier besides the 8 hash multipliers (canonical
-- signed-digit shift-adds) is one shared 10x10 brightness multiply after
-- the composite trees.
--
-- Register map (t_spi_ram, each std_logic_vector(9 downto 0)):
--   registers_in(0) = Layers     (top 3 bits: 000=1 .. 111=8, from the big
--                     stars down; in Luma Mode from the smallest up)
--   registers_in(1) = Density    (0-1023, manual density / luma gain)
--   registers_in(2) = Brightness (0-1023, linear multiply)
--   registers_in(3) = Palette    (bits 9:7 = Silver/Candle/Twilight/Neon/
--                     Ember/Honey/Rainbow/B&W)
--   registers_in(4) = Glow       (top 2 bits kernel level, low 8 dither)
--   registers_in(5) = Depth      (top 3 bits: layer parallax spread)
--   registers_in(6) = Switches   (bit0=Dir bit1=Video bit2=Luma
--                     bit3=BG bit4=Gate)
--   registers_in(7) = Speed      (P12 slider: quadratic curve from a slow
--                     drift to ~40 px/frame; top half = Lively mood, top
--                     third = near layers stretched 2x, then 4x)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.starfield_rom_pkg.all;
use work.all;

architecture starfield of program_top is
    -- data_in -> data_out latency: 19 pipe stages + the output register = 20
    -- clocks, a multiple of 4 as the SDK requires; must match
    -- processing_delay_clks in the TOML.
    constant C_PROCESSING_DELAY_CLKS : natural := 20;
    signal s_io_align_in : t_video_stream_yuv444_30b;

    constant LATENCY   : natural := 19;
    constant NUM_LYRS  : natural := 8;

    type t_pipe    is array (natural range <>) of t_video_stream_yuv444_30b;
    type t_u24_arr is array(0 to NUM_LYRS-1) of unsigned(23 downto 0);
    type t_u18_arr is array(0 to NUM_LYRS-1) of unsigned(17 downto 0);
    type t_u17_arr is array(0 to NUM_LYRS-1) of unsigned(16 downto 0);
    type t_u16_arr is array(0 to NUM_LYRS-1) of unsigned(15 downto 0);
    type t_u8_arr  is array(0 to NUM_LYRS-1) of unsigned(7 downto 0);
    type t_u12_arr is array(0 to NUM_LYRS-1) of unsigned(11 downto 0);
    type t_u5_arr  is array(0 to NUM_LYRS-1) of unsigned(4 downto 0);
    type t_u4_arr  is array(0 to NUM_LYRS-1) of unsigned(3 downto 0);
    type t_u2_arr  is array(0 to NUM_LYRS-1) of unsigned(1 downto 0);

    -- log2 of the cell size per layer; every branch on it is static, and the
    -- bits a small-cell layer does not use are constant and pruned
    type t_nat_arr is array(0 to NUM_LYRS-1) of natural;
    constant C_SH : t_nat_arr := (4, 4, 5, 5, 6, 6, 7, 8);

    constant SEEDS : t_u16_arr := (
        x"A3B1", x"7C2D", x"D917", x"4E6F",
        x"B5C3", x"62E8", x"F147", x"8D9A"
    );

    -- Star position in its cell: b = the top sh-1 hash bits, position =
    -- quarter cell + b = {msb, not msb, rest} -- pure wiring.
    function f_offset(b8 : unsigned(7 downto 0); sh : natural) return unsigned is
        variable r : unsigned(7 downto 0) := (others => '0');
    begin
        r(sh-1) := b8(7);
        r(sh-2) := not b8(7);
        for k in 0 to sh-3 loop
            r(k) := b8(9 - sh + k);
        end loop;
        return r;
    end function;

    -- minor-axis address code of the two octant ROMs (MINOR_LO in
    -- gen_kernels.py): exact while the major axis is inside 16 px, further
    -- out fine beside the arm and coarse away from it
    function f_minor(far : std_logic; m : unsigned(5 downto 0)) return unsigned is
        variable r : unsigned(3 downto 0);
    begin
        if far = '0' then
            r := m(3 downto 0);
        else
            case to_integer(m(5 downto 2)) is
                when 0      => r := "00" & m(1 downto 0);     --  0,1,2,3
                when 1      => r := "010" & m(1);             --  4-5, 6-7
                when 2      => r := "011" & m(1);             --  8-9, 10-11
                when 3      => r := "1000";                   -- 12-15
                when 4      => r := "1001";                   -- 16-19
                when 5      => r := "1010";                   -- 20-23
                when 6 | 7  => r := "1011";                   -- 24-31
                when others => r := "11" & m(4 downto 3);     -- 32.. in eights
            end case;
        end if;
        return r;
    end function;

    signal pipe : t_pipe(0 to LATENCY - 1);

    -- Video delay for the overlay: an EBR circular buffer, NOT the FF pipe.
    -- Only pipe(0).y and the syncs are otherwise read, so yosys prunes
    -- the pipe's y/u/v chains; reading a deep pipe tap un-prunes ~450 FFs
    -- (warpfield overflowed to 7722 LC that way). Read pointer = write
    -- pointer - 14 so that, after the EBR output register and one fabric
    -- re-register, the sample lands at stage 4t2 (two before the output
    -- register) aligned with the star path. The pointers are
    -- never equal, so the RAM never reads the address being written:
    -- no_rw_check drops yosys's read-during-write emulation logic.
    type t_vdly is array (0 to 15) of std_logic_vector(31 downto 0);
    signal vdly_ram : t_vdly := (others => (others => '0'));
    attribute no_rw_check : boolean;
    attribute no_rw_check of vdly_ram : signal is true;
    signal vdly_wa  : unsigned(3 downto 0) := to_unsigned(0, 4);
    signal vdly_ra  : unsigned(3 downto 0) := to_unsigned(2, 4);
    signal vdly_q   : std_logic_vector(31 downto 0) := (others => '0');
    signal vdly_q2  : std_logic_vector(31 downto 0) := (others => '0');

    -- Position, in virtual 1080-line units (resolution scaling, v3.1.3):
    -- pix_xa is Q.1 (half units; steps 2/3/4 = 1.0/1.5/2.0 per pixel),
    -- pix_ya Q.4 per FIELD line; pixel_x / pixel_y are the integer parts.
    -- At 1080p both steps are exactly 1.0, so they equal the old counters.
    signal s_xs         : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_ys         : unsigned(6 downto 0) := to_unsigned(16, 7);
    signal pix_xa       : unsigned(12 downto 0) := (others => '0');
    signal pix_ya       : unsigned(15 downto 0) := (others => '0');
    signal pixel_x      : unsigned(11 downto 0);
    signal pixel_y      : unsigned(11 downto 0);
    signal prev_hsync_n : std_logic := '1';
    signal prev_vsync_n : std_logic := '1';
    -- active video seen since the last frame start: analog vsync serrates
    -- (several edges per field) and every per-field step must run once
    signal s_sawact     : std_logic := '0';

    -- 24-bit scroll accumulators, 18.6 fixed point (pixels . 1/64)
    signal scroll : t_u24_arr := (others => (others => '0'));

    -- Scroll pre-computation pipeline: always-updating registered helpers so
    -- the once-per-frame scroll() adder sees a single 24-bit add from reg->reg.
    -- Speeds are in 1/64 px/frame.
    signal spd_addr_r      : unsigned(7 downto 0) := (others => '0');
    signal spd_q           : std_logic_vector(15 downto 0) := (others => '0');
    signal speed12_r       : unsigned(11 downto 0) := (others => '0');  -- 16..2560
    signal floor_r         : unsigned(11 downto 0) := (others => '0');
    signal decel_1step_r   : unsigned(11 downto 0) := (others => '0');
    -- per-field scroll step, one layer per clock through one datapath
    -- (it was eight parallel copies computed every clock): sc_acc walks the
    -- deceleration ladder (7 - i) * decel from layer 7 down to layer 0, then
    -- speed - ladder, the floor clamp, the field-rate scale, the sign, and
    -- the add on scroll(7) while the scroll registers rotate one place
    -- (8 steps = back in place)
    signal sc_cnt   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal sc_acc   : unsigned(13 downto 0) := (others => '0');
    signal sc_p1    : unsigned(13 downto 0) := (others => '0');
    signal sc_p2    : unsigned(14 downto 0) := (others => '0');
    signal sc_p3    : unsigned(11 downto 0) := (others => '0');
    signal sc_p4    : unsigned(14 downto 0) := (others => '0');
    signal sc_p5    : unsigned(13 downto 0) := (others => '0');
    signal sc_p6    : signed(13 downto 0)   := (others => '0');
    signal sc_v1, sc_v2, sc_v3, sc_v4, sc_v5, sc_v6, sc_v7 : std_logic := '0';
    signal dir_r           : std_logic := '0';

    -- Same speed in every format (v3.3.0): motion steps once per field, so
    -- each step is scaled to eighths of the 1080p30 one: 60 fields 4/8,
    -- 50 fields 5/8, 30 frames 8/8, 24 and 25 frames 10/8. f_x5 = five
    -- eighths or ten, f_x2 = eight or ten. fld_cnt (read bit-reversed)
    -- dithers the part of a step below 1/64 px, so no speed is lost.
    signal f_x5, f_x2 : std_logic := '0';
    signal fld_cnt    : unsigned(2 downto 0) := (others => '0');

    -- Speed streaks (v3.3.0): above 18 px a frame a near layer is drawn 2x,
    -- above 28 px 4x as long (00, 01, 11), by reading its scrolled x shifted
    -- right: wider cells, the same star, height untouched. Each layer goes
    -- by its own speed, so they change one at a time as Speed rises.
    type t_st_arr is array(4 to 7) of std_logic_vector(1 downto 0);
    signal st_r : t_st_arr := (others => "00");

    -- Stage 2. (No line-position pipeline: pixel_y only changes at the
    -- hsync edge, in blanking, so every stage reads it directly -- the
    -- same value its pixel would have carried down, minus 32 FFs.)
    signal s2_sx : t_u18_arr;
    -- per-layer line position: layers 4 and 6 sit half a cell lower, so the
    -- star rows of the big-cell layers interleave
    signal s_ly  : t_u12_arr;
    signal s_ly4 : unsigned(11 downto 0) := (others => '0');
    signal s_ly6 : unsigned(11 downto 0) := (others => '0');

    -- Density threshold = base * gain / 2, two registered stages from
    -- pipe(0).y, so it aligns with the pixel stage 3p sees.
    signal threshold_r : unsigned(14 downto 0) := (others => '0');
    signal dens_r      : unsigned(9 downto 0)  := (others => '0');  -- Density, registered
    signal thr3_r      : unsigned(14 downto 0) := (others => '0');  -- 24x (big cells)
    signal thr_base_r  : unsigned(9 downto 0)  := (others => '0');
    signal thr_gain_r  : unsigned(3 downto 0)  := (others => '0');

    -- free-running clock phase, set at every line start, and its delays
    signal ph       : std_logic := '0';
    signal ph_d     : std_logic_vector(1 to 2) := (others => '0');
    signal gate_r      : std_logic := '0';

    -- Registered knob-derived helpers (the SPI register file sits in one
    -- corner of the die; routing its outputs straight into the 8-layer
    -- property cone was the critical path). Knob values are quasi-static,
    -- so one cycle of staleness is invisible.
    signal glow_base_r : unsigned(1 downto 0) := (others => '0');
    -- Glow level in 1/256-level units: Glow fraction + (Luma Mode) the
    -- pixel's luma - 512, so dark video shrinks stars by up to ~1.75 levels
    -- and bright video grows them by up to ~1.7. lt_r is the sum; frac_r
    -- (bits 7:0) dithers stars between adjacent levels at 3p; lbase_r =
    -- Glow base + the signed whole-level part, one stage later for 4a1.
    signal lt_r        : signed(10 downto 0) := (others => '0');
    signal frac_r      : unsigned(7 downto 0) := (others => '0');
    signal lw_r        : signed(2 downto 0)  := (others => '0');
    signal lbase_r     : signed(3 downto 0)  := (others => '0');
    signal luma_mode_r : std_logic := '0';
    -- layers shown: the nearest 1..8, in Luma Mode the smallest 1..8
    signal act_r       : std_logic_vector(0 to NUM_LYRS-1) := (others => '0');
    -- Luma Mode's small stars (v3.4.0): layers 0..3 run in cells a quarter as
    -- wide, with a second page of their kernel ROMs. A star lies anywhere in
    -- its small cell and is cut at the cell's edge, which nobody sees at this
    -- size. Layers 1 and 3 sit 6 px lower, so that no two layers share rows.
    signal fine_r      : std_logic_vector(0 to NUM_LYRS-1) := (others => '0');
    signal s_lyf       : unsigned(11 downto 0) := (others => '0');
    signal pal_sel_r   : unsigned(2 downto 0) := (others => '0');
    signal bw_r        : std_logic := '0';
    signal bg_on_r     : std_logic := '0';
    signal video_on_r  : std_logic := '0';
    signal bright_s_r  : unsigned(9 downto 0) := (others => '0');  -- Brightness, registered
    -- the same, held to the tone in Luma Mode, and delayed to the stage
    -- where it meets the star of its own pixel. The read pointer is half the
    -- ring away from the write pointer: they never meet.
    signal lbright_r   : unsigned(9 downto 0) := (others => '0');
    type t_ldly is array (0 to 15) of std_logic_vector(15 downto 0);
    signal ldly_ram : t_ldly := (others => (others => '0'));
    attribute no_rw_check of ldly_ram : signal is true;
    signal ldly_q      : std_logic_vector(15 downto 0) := (others => '0');
    signal lbright_d   : unsigned(9 downto 0) := (others => '0');
    signal bgain_r     : unsigned(4 downto 0) := (others => '0');  -- Brightness 0..16 (nebula)

    -- Twinkle / fade animation state. Phases advance once per field;
    -- rates are mood-selected (Lively = Speed slider top half) and
    -- pre-registered like the other knob helpers.
    signal tw_phase    : unsigned(10 downto 0) := (others => '0');  -- 8.3
    signal fade_cnt    : unsigned(15 downto 0) := (others => '0');
    signal shim_cnt    : unsigned(15 downto 0) := (others => '0');

    -- Deep-space background: nebula texture scroll (12.10 fixed point,
    -- advances by the front layer's step per frame -> drifts at 1/16 of its
    -- speed) and the short background sampling pipeline. The background path
    -- is only a few stages, so it reaches the composite "early": a fixed
    -- horizontal shift of a wrapping texture, which is invisible and costs
    -- no delay-matching registers. The cloud is two readings of the same
    -- tile on alternate clocks: one part as it is, two parts twice as large,
    -- turned and at half the drift, so the tile's 256-unit repeat does not
    -- show and the cloud changes shape as it moves (v3.3.0).
    signal neb_scroll : unsigned(21 downto 0) := (others => '0');
    signal neb_yb     : unsigned(8 downto 0)  := (others => '0');
    signal bg1_addr   : unsigned(11 downto 0) := (others => '0');
    signal bg2_neb    : std_logic_vector(7 downto 0) := (others => '0');
    signal neb_a      : signed(8 downto 0)    := (others => '0');
    signal neb_s      : signed(10 downto 0)   := (others => '0');
    signal bg2_grad   : unsigned(6 downto 0) := (others => '0');
    signal bg3_w      : unsigned(6 downto 0) := (others => '0');
    signal bg4_y      : unsigned(9 downto 0) := (others => '0');
    signal mood_r      : std_logic := '0';
    signal tw_rate_r   : unsigned(5 downto 0) := (others => '0');
    signal fade_rate_r : unsigned(7 downto 0) := (others => '0');
    signal shim_rate_r : unsigned(7 downto 0) := (others => '0');

    -- Stage 3a: hash pre-multiply (XOR part)
    signal s3a_h     : t_u16_arr;
    signal s3a_sub_x : t_u8_arr;

    -- Stage 3: hash finalised (after multiply + xor-shift)
    signal s3_hash  : t_u16_arr;
    signal s3_sub_x : t_u8_arr;

    -- Stage 3p: per-layer star properties straight off the hash (offsets,
    -- shape, colour, dither verdict, magnitude penalty, threshold check).
    -- Split from the glow-level combine: the 8-bit dither compare plus the
    -- add/clamp chain in one stage was the HD critical path.
    signal s3p_offset_x   : t_u8_arr;
    signal s3p_offset_y   : t_u8_arr;
    signal s3p_sub_x      : t_u8_arr;
    signal s3p_shape      : t_u2_arr;
    signal s3p_color_idx  : t_u2_arr;
    signal s3p_mag        : t_u2_arr;
    signal s3p_dith       : std_logic_vector(0 to NUM_LYRS-1) := (others => '0');
    -- per-star twinkle / fade phase positions and permanent-star flag
    signal s3p_pt         : t_u8_arr;
    signal s3p_pf         : t_u8_arr;
    signal s3p_perm       : std_logic_vector(0 to NUM_LYRS-1) := (others => '0');
    -- layer_active AND hash_v < threshold (AND not Gate-thinned), per layer
    signal s3p_active_hit : std_logic_vector(0 to NUM_LYRS-1) := (others => '0');

    -- Stage 4a1: glow-level combine (base + dither + luma carry -
    -- magnitude, clamped) and the twinkle x fade envelope
    signal s4a1_offset_x   : t_u8_arr;
    signal s4a1_offset_y   : t_u8_arr;
    signal s4a1_sub_x      : t_u8_arr;
    signal s4a1_shape      : t_u2_arr;
    signal s4a1_lvl        : t_u2_arr;
    signal s4a1_color_idx  : t_u2_arr;
    signal s4a1_active_hit : std_logic_vector(0 to NUM_LYRS-1) := (others => '0');
    -- combined twinkle*fade brightness envelope, 0..16 (16 = unity)
    signal s4a1_env        : t_u5_arr;

    -- Stage 4ax: |sub - offset| per axis with an in-range kill (a quarter
    -- cell), and the envelope times the glow-level gain
    signal s4ax_adx        : t_u8_arr;
    signal s4ax_ady        : t_u8_arr;
    signal s4ax_shape      : t_u2_arr;
    signal s4ax_lvl        : t_u2_arr;
    signal s4ax_color_idx  : t_u2_arr;
    signal s4ax_hit        : std_logic_vector(0 to NUM_LYRS-1) := (others => '0');
    signal s4ax_env        : t_u5_arr;

    -- Stages 4o1/4o2, layers 6 and 7 only: fold to one octant (major /
    -- minor axis), then the address codes. These two layers simply run two
    -- pixels behind the others: a fixed shift of a scrolling layer.
    type t_big_u6 is array(6 to 7) of unsigned(5 downto 0);
    type t_big_u5 is array(6 to 7) of unsigned(4 downto 0);
    type t_big_u4 is array(6 to 7) of unsigned(3 downto 0);
    type t_big_u2 is array(6 to 7) of unsigned(1 downto 0);
    signal s4o1_mj, s4o1_mn   : t_big_u6 := (others => (others => '0'));
    type t_big_u7 is array(6 to 7) of unsigned(6 downto 0);
    signal s4a1_envb, s4ax_envb, s4k0_envb, s4k1_envb : t_big_u7 := (others => (others => '0'));
    signal s4o1_env, s4o2_env : t_big_u7 := (others => (others => '0'));
    signal s4o1_ci, s4o2_ci   : t_big_u2 := (others => (others => '0'));
    signal s4o1_shape, s4o2_shape : std_logic_vector(6 to 7) := (others => '0');
    signal s4o1_hit, s4o2_hit     : std_logic_vector(6 to 7) := (others => '0');
    signal s4o2_mj            : t_big_u5 := (others => (others => '0'));
    signal s4o2_mn            : t_big_u4 := (others => (others => '0'));

    -- Stage 4k0: kernel-ROM synchronous read (the EBR output register)
    signal s4k0_w   : t_u8_arr := (others => (others => '0'));
    signal s4k0_hit : std_logic_vector(0 to NUM_LYRS-1) := (others => '0');
    signal s4k0_ci  : t_u2_arr;
    signal s4k0_env : t_u5_arr;

    -- Stage 4k1: registered ROM read data, masked by the hit flag
    signal s4k1_w   : t_u8_arr := (others => (others => '0'));
    signal s4k1_ci  : t_u2_arr;
    signal s4k1_env : t_u5_arr;

    -- Stage 4e: per-layer envelope multiply (8x5, weight*env >> 4)
    signal s4e_w  : t_u8_arr := (others => (others => '0'));
    signal s4e_ci : t_u2_arr;

    -- Stages 4c1/4c2: brightest star, 8 -> 4 -> 2 (weight + colour index)
    signal s4c1_max01_w, s4c1_max23_w, s4c1_max45_w, s4c1_max67_w     : unsigned(7 downto 0) := (others => '0');
    signal s4c1_max01_ci, s4c1_max23_ci, s4c1_max45_ci, s4c1_max67_ci : unsigned(1 downto 0) := (others => '0');
    signal s4c2_max0123_w, s4c2_max4567_w     : unsigned(7 downto 0) := (others => '0');
    signal s4c2_max0123_ci, s4c2_max4567_ci   : unsigned(1 downto 0) := (others => '0');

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

    -- Resolution scaling: per-mode steps from the video timing ID
    -- (registers_in(8)). x in half units per pixel: 1080 2 (1.0), 720p 3
    -- (1.5), SD 4 (2.0: 720 px span 1440 units, a 4:3 window of the 1080
    -- canvas, so stars stay round on a 4:3 screen).
    function f_vstep_x(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(4, 3);
            when 5 | 6 | 14     => return to_unsigned(3, 3);
            when others         => return to_unsigned(2, 3);
        end case;
    end function;
    -- y in Q.4 units per FIELD line (1080 / active lines, doubled for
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

    pixel_x <= pix_xa(12 downto 1);
    pixel_y <= pix_ya(15 downto 4);

    g_ly : for i in 0 to NUM_LYRS-1 generate
        g4 : if i = 4 generate s_ly(i) <= s_ly4; end generate;
        g6 : if i = 6 generate s_ly(i) <= s_ly6; end generate;
        gf : if i = 1 or i = 3 generate s_ly(i) <= s_lyf; end generate;
        gn : if i /= 1 and i /= 3 and i /= 4 and i /= 6 generate s_ly(i) <= pixel_y; end generate;
    end generate;

    process(clk)
        -- Scroll
        variable depth_3       : unsigned(2 downto 0);
        variable v_sb          : unsigned(11 downto 0);
        variable v_sc          : unsigned(13 downto 0);

        -- Controls
        variable v_knob        : unsigned(9 downto 0);
        variable num_layers_3  : unsigned(2 downto 0);
        variable density       : unsigned(9 downto 0);
        variable bright        : unsigned(9 downto 0);
        variable dim_v         : std_logic_vector(1 downto 0);
        variable v_diff_y      : unsigned(9 downto 0);
        variable v_thr_prod    : unsigned(13 downto 0);
        variable v_lum         : unsigned(9 downto 0);
        variable v_lt          : unsigned(10 downto 0);

        -- Stage 3
        variable sx_v          : unsigned(17 downto 0);
        variable cx16          : unsigned(15 downto 0);
        variable cell_y_16     : unsigned(15 downto 0);
        variable cy_rot        : unsigned(15 downto 0);
        variable hash_tmp      : unsigned(15 downto 0);

        -- Stage 4 per-layer
        variable hash_v        : unsigned(15 downto 0);
        variable dith8         : unsigned(7 downto 0);
        variable lvl_i         : integer range -5 to 8;
        variable d9            : signed(8 downto 0);
        variable a9            : unsigned(8 downto 0);
        variable suby          : unsigned(7 downto 0);
        variable addr_f        : unsigned(8 downto 0);
        variable inr_x         : boolean;
        variable inr_y         : boolean;
        variable addr_v        : unsigned(7 downto 0);
        variable addr_b        : unsigned(9 downto 0);
        variable hit_thr       : unsigned(15 downto 0);
        variable layer_active  : boolean;

        -- Twinkle / fade envelope
        variable pt_v          : unsigned(7 downto 0);
        variable pf_v          : unsigned(7 downto 0);
        variable tri7          : unsigned(6 downto 0);
        variable depth4        : unsigned(3 downto 0);
        variable env_t         : unsigned(4 downto 0);
        variable env_f         : unsigned(4 downto 0);
        variable env_v         : unsigned(4 downto 0);
        variable env_d         : unsigned(4 downto 0);
        variable depth6        : unsigned(5 downto 0);
        variable envb_t        : unsigned(6 downto 0);
        variable envb_f        : unsigned(6 downto 0);
        variable envb_d        : unsigned(6 downto 0);
        variable prod14        : unsigned(13 downto 0);
        variable prod12        : unsigned(11 downto 0);

        -- Background path
        variable sum12         : unsigned(11 downto 0);

        variable neb_p         : unsigned(11 downto 0);

        -- Stage 4m1 sum of the last pair
        variable sum9          : unsigned(8 downto 0);

        -- Stage 4m2 brightness product / 4t1 shimmer-palette address
        variable prod18        : unsigned(17 downto 0);
        variable paddr_v       : unsigned(8 downto 0);

        -- Stage 5a star chroma / 5b luma sum
        variable cprod         : signed(16 downto 0);
        variable ysum          : signed(11 downto 0);

        -- Stage 4t2 under-layer
        variable vy, vu, vv    : unsigned(9 downto 0);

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
            -- STAGE 1 : Position tracking & per-field updates
            ----------------------------------------------------------------
            prev_hsync_n <= data_in.hsync_n;
            prev_vsync_n <= data_in.vsync_n;

            -- virtual-unit steps, free-running (the timing ID is static
            -- while a mode runs)
            s_xs <= f_vstep_x(registers_in(8)(3 downto 0));
            s_ys <= f_vstep_y(registers_in(8)(3 downto 0));

            -- (x runs on for 8 pixels past the picture's end, so that the
            -- nebula, which is read ahead, reaches the right edge)
            if data_in.avid = '1' or pipe(6).avid = '1' then
                pix_xa   <= pix_xa + s_xs;
            end if;
            if data_in.avid = '1' then
                s_sawact <= '1';
            end if;

            ph <= not ph;
            ph_d <= ph & ph_d(1);
            if data_in.hsync_n = '0' and prev_hsync_n = '1' then
                pix_xa <= (others => '0');
                pix_ya <= pix_ya + s_ys;
                ph     <= '0';
            end if;

            if data_in.vsync_n = '0' and prev_vsync_n = '1' then
                -- line reset is idempotent: safe on every serration edge
                pix_ya <= (others => '0');

                -- Frame start = the FIRST vsync edge after active video:
                -- every increment below must happen exactly once per field
                if s_sawact = '1' then
                    s_sawact <= '0';
                    fld_cnt  <= fld_cnt + 1;

                    -- Twinkle / fade / shimmer phase advance (rates pre-registered)
                    tw_phase <= tw_phase + resize(tw_rate_r, 11);
                    fade_cnt <= fade_cnt + resize(fade_rate_r, 16);
                    shim_cnt <= shim_cnt + resize(shim_rate_r, 16);

                    -- Scroll update: start the serial per-layer step below.
                    -- The speed curve never reaches zero, so the field always
                    -- drifts (Direction and Depth stay live at slider 0).
                    sc_cnt <= (others => '0');
                    sc_acc <= (others => '0');
                end if;
            end if;

            ----------------------------------------------------------------
            -- Scroll speed pre-computation (always updating every clock).
            -- Registered stages break the "decel cascade -> subtract ->
            -- floor -> scroll DFF" chain so that the once-per-field scroll
            -- update needs only a single 24-bit add.
            ----------------------------------------------------------------

            -- Stage A: P12 speed curve (EBR ROM, re-registered into fabric),
            -- the far-layer floor (1/16 of the front speed) and direction
            spd_addr_r <= unsigned(registers_in(7)(9 downto 2));
            spd_q      <= C_SPEED(to_integer(spd_addr_r));
            speed12_r  <= unsigned(spd_q(11 downto 0));
            floor_r    <= shift_right(speed12_r, 4);
            dir_r      <= registers_in(6)(0);

            -- field-rate scale from the timing ID (see f_x5 / f_x2)
            case to_integer(unsigned(registers_in(8)(3 downto 0))) is
                when 1 | 5 | 8 | 12 => f_x5 <= '1'; f_x2 <= '0';   -- 5/8
                when 7 | 13         => f_x5 <= '0'; f_x2 <= '1';   -- 8/8
                when 3 | 9 | 11     => f_x5 <= '1'; f_x2 <= '1';   -- 10/8
                when others         => f_x5 <= '0'; f_x2 <= '0';   -- 4/8
            end case;

            -- K6 Depth. Labelled defaults: at program load the firmware
            -- writes the initial_value_label's INDEX (0..N-1) into the
            -- register, not a 0..1023 position (HW-measured 2026-10-02), so
            -- a value below the label count is taken as the label index.
            v_knob := unsigned(registers_in(5));
            if v_knob < 8 then
                depth_3 := v_knob(2 downto 0);
            else
                depth_3 := v_knob(9 downto 7);
            end if;
            case to_integer(depth_3) is
                when 0 =>
                    decel_1step_r <= to_unsigned(1, 12);
                when 1 =>
                    decel_1step_r <= shift_right(speed12_r, 5) + to_unsigned(1, 12);
                when 2 =>
                    decel_1step_r <= shift_right(speed12_r, 4) + to_unsigned(1, 12);
                when 3 =>
                    decel_1step_r <= shift_right(speed12_r, 3) + to_unsigned(1, 12);
                when 4 =>
                    decel_1step_r <= shift_right(speed12_r, 3)
                                   + shift_right(speed12_r, 4)
                                   + to_unsigned(1, 12);
                when 5 =>
                    decel_1step_r <= shift_right(speed12_r, 2) + to_unsigned(1, 12);
                when 6 =>
                    decel_1step_r <= shift_right(speed12_r, 2)
                                   + shift_right(speed12_r, 3)
                                   + to_unsigned(1, 12);
                when others =>
                    decel_1step_r <= shift_right(speed12_r, 1) + to_unsigned(1, 12);
            end case;

            -- Stage B: the deceleration ladder, (7 - i) * decel for layer i,
            -- built one add per clock from layer 7 (0) down to layer 0
            if sc_cnt <= 7 then
                sc_p1  <= sc_acc;
                sc_v1  <= '1';
                sc_acc <= sc_acc + resize(decel_1step_r, 14);
                sc_cnt <= sc_cnt + 1;
            else
                sc_v1  <= '0';
            end if;

            -- Stage C: speed - ladder, one bit wider (bit 14 = borrow, i.e.
            -- the layer would run backwards)
            sc_p2 <= resize(speed12_r, 15) - resize(sc_p1, 15);
            sc_v2 <= sc_v1;

            -- Stage D: floor at 1/16 of the front speed, so the far layers
            -- of a deep spread keep drifting (sub-pixel speeds: no layer is
            -- forced to a whole pixel per frame any more)
            if sc_p2(14) = '1' or sc_p2(11 downto 0) < floor_r then
                sc_p3 <= floor_r;
            else
                sc_p3 <= sc_p2(11 downto 0);
            end if;
            sc_v3 <= sc_v2;

            -- Speed streaks: the first four steps are layers 7 down to 4.
            -- Each looks at its own speed in whole pixels, with one pixel of
            -- hold, while the four registers rotate one place.
            if sc_v3 = '1' and sc_cnt < 7 then
                for i in 5 to 7 loop
                    st_r(i) <= st_r(i - 1);
                end loop;
                st_r(4) <= "00";
                if sc_p3(11 downto 6) >= 18
                   or (sc_p3(11 downto 6) = 17 and st_r(7)(0) = '1') then
                    st_r(4)(0) <= '1';
                end if;
                if sc_p3(11 downto 6) >= 28
                   or (sc_p3(11 downto 6) = 27 and st_r(7)(1) = '1') then
                    st_r(4)(1) <= '1';
                end if;
            end if;

            -- Stage E: field-rate scale. (4 s + r) / 8, (5 s + r) / 8,
            -- 4 s / 4, (5 s + r) / 4 with a dither r that changes per field
            if f_x5 = '1' then
                v_sb := sc_p3;
            else
                v_sb := (2 => fld_cnt(0) and not f_x2, others => '0');
            end if;
            sc_p4 <= ('0' & sc_p3 & fld_cnt(1) & fld_cnt(2)) + resize(v_sb, 15);
            if f_x2 = '1' then
                v_sc := '0' & sc_p4(14 downto 2);
            else
                v_sc := "00" & sc_p4(14 downto 3);
            end if;
            -- Stage F: the sign, one's complement + 1
            if dir_r = '1' then
                v_sc := not v_sc;
            end if;
            sc_p5 <= v_sc;
            sc_p6 <= signed(sc_p5 + ("" & dir_r));
            sc_v4 <= sc_v3;
            sc_v5 <= sc_v4;
            sc_v6 <= sc_v5;
            sc_v7 <= sc_v6;

            -- Stage G: step scroll(7) and rotate (layer 7 first, so after the
            -- eighth step every layer is back in its own register)
            if sc_v6 = '1' then
                for i in 1 to NUM_LYRS-1 loop
                    scroll(i) <= scroll(i - 1);
                end loop;
                scroll(0) <= scroll(NUM_LYRS-1) + unsigned(resize(sc_p6, 24));
            end if;
            -- Nebula drift: 1/16 of the front layer's step, same direction
            if sc_v6 = '1' and sc_v7 = '0' then
                neb_scroll <= neb_scroll + unsigned(resize(sc_p6, 22));
            end if;

            ----------------------------------------------------------------
            -- STAGE 2 : Scrolled X per layer (integer pixels)
            ----------------------------------------------------------------
            for i in 0 to NUM_LYRS-1 loop
                s2_sx(i) <= resize(pixel_x, 18) + scroll(i)(23 downto 6);
            end loop;
            s_ly4 <= pixel_y + to_unsigned(32, 12);
            s_ly6 <= pixel_y + to_unsigned(64, 12);
            if luma_mode_r = '1' then
                s_lyf <= pixel_y + to_unsigned(6, 12);
            else
                s_lyf <= pixel_y;
            end if;

            ----------------------------------------------------------------
            -- STAGE 3a : hash pre-multiply (XOR of cell_x, rotated cell_y, seed)
            ----------------------------------------------------------------
            for i in 0 to NUM_LYRS-1 loop
                sx_v := s2_sx(i);
                if i >= 6 then                 -- streaks: 1x, 2x, 4x
                    if st_r(i)(1) = '1' then
                        sx_v := "00" & s2_sx(i)(17 downto 2);
                    elsif st_r(i)(0) = '1' then
                        sx_v := '0' & s2_sx(i)(17 downto 1);
                    end if;
                elsif i >= 4 then              -- 1x, 2x
                    if st_r(i)(0) = '1' then
                        sx_v := '0' & s2_sx(i)(17 downto 1);
                    end if;
                end if;
                if i <= 3 and fine_r(i) = '1' then         -- small stars: cells a quarter as wide
                    cx16         := resize(sx_v(17 downto C_SH(i)-2), 16);
                    cell_y_16    := resize(s_ly(i)(11 downto C_SH(i)-2), 16);
                    s3a_sub_x(i) <= resize(sx_v(C_SH(i)-3 downto 0), 8);
                else
                    cx16         := resize(sx_v(17 downto C_SH(i)), 16);
                    cell_y_16    := resize(s_ly(i)(11 downto C_SH(i)), 16);
                    s3a_sub_x(i) <= resize(sx_v(C_SH(i)-1 downto 0), 8);
                end if;
                cy_rot := cell_y_16(8 downto 0) & cell_y_16(15 downto 9);
                s3a_h(i)     <= cx16 xor cy_rot xor SEEDS(i);
            end loop;

            ----------------------------------------------------------------
            -- STAGE 3 : hash multiply + finalise (consumes registered 3a)
            ----------------------------------------------------------------
            for i in 0 to NUM_LYRS-1 loop
                -- x 0x9E37 mod 2^16 in canonical signed-digit form
                -- (2^15 + 2^13 - 2^9 + 2^6 - 2^3 - 1): 5 adders instead of
                -- the 9 yosys makes of the 10-set-bit constant; bit-identical
                hash_tmp  := shift_left(s3a_h(i), 15) + shift_left(s3a_h(i), 13)
                           - shift_left(s3a_h(i), 9)  + shift_left(s3a_h(i), 6)
                           - shift_left(s3a_h(i), 3)  - s3a_h(i);
                hash_tmp  := hash_tmp xor shift_right(hash_tmp, 5);
                hash_tmp  := hash_tmp xor (hash_tmp(10 downto 0) & "00000");
                s3_hash(i)  <= hash_tmp;
                s3_sub_x(i) <= s3a_sub_x(i);
            end loop;

            ----------------------------------------------------------------
            -- Registered knob helpers (quasi-static, one cycle stale)
            ----------------------------------------------------------------
            density := unsigned(registers_in(1));

            -- K1 Layers (labelled-default index rule, see K6 above)
            v_knob := unsigned(registers_in(0));
            if v_knob < 8 then
                num_layers_3 := v_knob(2 downto 0);
            else
                num_layers_3 := v_knob(9 downto 7);
            end if;
            for i in 0 to NUM_LYRS-1 loop
                if luma_mode_r = '1' then
                    if i <= to_integer(num_layers_3) then act_r(i) <= '1'; else act_r(i) <= '0'; end if;
                else
                    if 7 - i <= to_integer(num_layers_3) then act_r(i) <= '1'; else act_r(i) <= '0'; end if;
                end if;
                if i <= 3 then
                    fine_r(i) <= luma_mode_r;
                end if;
            end loop;

            glow_base_r <= unsigned(registers_in(4)(9 downto 8));
            luma_mode_r <= registers_in(6)(2);
            gate_r      <= registers_in(6)(4);
            bg_on_r     <= registers_in(6)(3);
            video_on_r  <= registers_in(6)(1);
            pal_sel_r   <= unsigned(registers_in(3)(9 downto 7));
            if registers_in(3)(9 downto 7) = "111" then   -- K4 position 8 = B&W
                bw_r <= '1';
            else
                bw_r <= '0';
            end if;

            -- Brightness, registered. It scales the stored weight, ahead of
            -- the tone curve, so it works like an exposure: less light =
            -- smaller cores and shorter halos. The nebula takes the top bits.
            bright := unsigned(registers_in(2));
            bright_s_r <= bright;
            bgain_r    <= resize(bright(9 downto 6), 5) + resize(bright(9 downto 9), 5);

            -- Lively mood rides the Speed slider's top half: deeper, faster
            -- twinkle, ~3x faster fade churn and faster shimmer
            mood_r <= registers_in(7)(9);
            if registers_in(7)(9) = '1' then
                case std_logic_vector'(f_x2 & f_x5) is     -- 4, 5, 8, 10 eighths
                    when "00"   => tw_rate_r <= to_unsigned(20, 6); fade_rate_r <= to_unsigned( 96, 8); shim_rate_r <= to_unsigned( 64, 8);
                    when "01"   => tw_rate_r <= to_unsigned(25, 6); fade_rate_r <= to_unsigned(120, 8); shim_rate_r <= to_unsigned( 80, 8);
                    when "10"   => tw_rate_r <= to_unsigned(40, 6); fade_rate_r <= to_unsigned(192, 8); shim_rate_r <= to_unsigned(128, 8);
                    when others => tw_rate_r <= to_unsigned(50, 6); fade_rate_r <= to_unsigned(240, 8); shim_rate_r <= to_unsigned(160, 8);
                end case;                               -- hue orbit ~17 s
            else
                case std_logic_vector'(f_x2 & f_x5) is
                    when "00"   => tw_rate_r <= to_unsigned( 8, 6); fade_rate_r <= to_unsigned(32, 8); shim_rate_r <= to_unsigned(18, 8);
                    when "01"   => tw_rate_r <= to_unsigned(10, 6); fade_rate_r <= to_unsigned(40, 8); shim_rate_r <= to_unsigned(22, 8);
                    when "10"   => tw_rate_r <= to_unsigned(16, 6); fade_rate_r <= to_unsigned(64, 8); shim_rate_r <= to_unsigned(36, 8);
                    when others => tw_rate_r <= to_unsigned(20, 6); fade_rate_r <= to_unsigned(80, 8); shim_rate_r <= to_unsigned(45, 8);
                end case;                               -- hue orbit ~60 s
            end if;

            v_lum := unsigned(pipe(0).y);               -- Luma Mode's tone

            -- Glow level offset, three stages from the tone: frac_r lines
            -- up with 3p's pixel, lbase_r with 4a1's. In Luma Mode the
            -- tone's luma - 512 (bit 9 inverted = the signed offset) is
            -- added: black ~-1.75 levels (pinpoints), white ~+1.7 (big glow).
            if registers_in(6)(2) = '1' then
                lt_r <= signed(resize(unsigned(registers_in(4)(7 downto 0)), 11))
                      + resize(signed((not v_lum(9)) & v_lum(8 downto 0)), 11);
            else
                lt_r <= signed(resize(unsigned(registers_in(4)(7 downto 0)), 11));
            end if;
            frac_r  <= unsigned(lt_r(7 downto 0));
            lw_r    <= lt_r(10 downto 8);
            lbase_r <= signed(resize(glow_base_r, 4)) + resize(lw_r, 4);

            -- Density threshold = base * gain * 2 of 65536, two stages:
            --   manual : base = Density knob, gain 4  (= density * 8)
            --   luma   : base = the pixel's tone above black (Gate: 2 x
            --            the tone above 256, a steeper map), gain =
            --            Density(9:6) 0..15, so K2 stays live as the luma
            --            gain. With the small cells' x2 at 3p white fills
            --            nearly every one of them, black none.
            if registers_in(6)(2) = '1' then
                thr_gain_r <= density(9 downto 6);
                if registers_in(6)(4) = '1' then
                    if v_lum > to_unsigned(256, 10) then
                        v_diff_y := v_lum - to_unsigned(256, 10);
                        if v_diff_y(9) = '1' then
                            thr_base_r <= (others => '1');
                        else
                            thr_base_r <= v_diff_y(8 downto 0) & '0';
                        end if;
                    else
                        thr_base_r <= (others => '0');
                    end if;
                elsif v_lum > to_unsigned(64, 10) then
                    thr_base_r <= v_lum - to_unsigned(64, 10);
                else
                    thr_base_r <= (others => '0');
                end if;
            else
                thr_gain_r <= to_unsigned(4, 4);
                thr_base_r <= density;
            end if;
            v_thr_prod  := thr_base_r * thr_gain_r;     -- <= 1023*15 = 15345
            threshold_r <= v_thr_prod & '0';
            dens_r      <= density;
            thr3_r      <= (resize(dens_r, 12) + (resize(dens_r, 11) & '0')) & "000";

            -- Luma Mode's light: Brightness, but never more than 1.5 times
            -- the tone above black under the star (with Gate twice the tone
            -- above 256, which the base is already): the picture is modelled by the light
            -- as well as by the density
            v_lt := resize(thr_base_r, 11) + resize(thr_base_r(9 downto 1), 11);
            if gate_r = '1' then
                v_diff_y := thr_base_r;
            elsif v_lt(10) = '1' then
                v_diff_y := (others => '1');
            else
                v_diff_y := v_lt(9 downto 0);
            end if;
            if luma_mode_r = '1' and v_diff_y < bright_s_r then
                lbright_r <= v_diff_y;
            else
                lbright_r <= bright_s_r;
            end if;
            ldly_ram(to_integer(vdly_wa)) <= "000000" & std_logic_vector(lbright_r);
            ldly_q    <= ldly_ram(to_integer((not vdly_wa(3)) & vdly_wa(2 downto 0)));
            lbright_d <= unsigned(ldly_q(9 downto 0));

            ----------------------------------------------------------------
            -- STAGE 3p : per-layer star properties straight off the hash.
            --
            -- Star properties draw from the LOW hash bits: the presence
            -- test (hash < threshold) forces the high bits of surviving
            -- stars toward zero, so bits 15:12 carry almost no entropy for
            -- stars that actually exist. Bits 11:0 are used directly and
            -- xor-mixed where more fields are needed.
            ----------------------------------------------------------------
            for i in 0 to NUM_LYRS-1 loop
                layer_active := act_r(i) = '1';

                hash_v := s3_hash(i);
                -- Offsets: xor sets picked by search over the cell grid of
                -- every layer at three densities, scored on what shows: near
                -- twins side by side, shared rows, shared columns. Plain
                -- hash bits put half the stars of a column on one x.
                s3p_offset_x(i) <= f_offset(
                                     (hash_v(0) xor hash_v(6) xor hash_v(8))
                                   & (hash_v(0) xor hash_v(3) xor hash_v(7))
                                   & (hash_v(2) xor hash_v(5) xor hash_v(8))
                                   & (hash_v(0) xor hash_v(5) xor hash_v(7))
                                   & (hash_v(1) xor hash_v(9))
                                   & hash_v(4)
                                   & (hash_v(3) xor hash_v(10))
                                   & hash_v(6), C_SH(i));
                s3p_offset_y(i) <= f_offset(
                                     (hash_v(0) xor hash_v(2))
                                   & (hash_v(7) xor hash_v(10))
                                   & (hash_v(3) xor hash_v(7) xor hash_v(10))
                                   & (hash_v(4) xor hash_v(5))
                                   & (hash_v(1) xor hash_v(3))
                                   & hash_v(6)
                                   & (hash_v(9) xor hash_v(10))
                                   & hash_v(8), C_SH(i));
                if i <= 3 and fine_r(i) = '1' then         -- anywhere in the small cell
                    s3p_offset_x(i)(C_SH(i)-1 downto C_SH(i)-2) <= "00";
                    s3p_offset_y(i)(C_SH(i)-1 downto C_SH(i)-2) <= "00";
                end if;
                s3p_shape(i)    <= hash_v(9 downto 8);
                -- Colour from bits 5:4 (uniform even at low densities,
                -- where the threshold test biases bits 11:10 toward zero),
                -- decorrelated from shape by the xor.
                s3p_color_idx(i) <= hash_v(5 downto 4) xor hash_v(9 downto 8);
                -- Per-star glow dither verdict (the 8-bit compare that
                -- forced this stage split) and the magnitude-penalty selector.
                dith8 := hash_v(11 downto 4) xor hash_v(7 downto 0);
                if dith8 < frac_r then
                    s3p_dith(i) <= '1';
                else
                    s3p_dith(i) <= '0';
                end if;
                s3p_mag(i)  <= hash_v(7 downto 6) xor hash_v(1 downto 0);
                s3p_sub_x(i) <= s3_sub_x(i);
                -- Bigger cells are fewer, so more of them hold a star: x1,
                -- x2, x3, x4, x6 of the threshold for 16..256 px cells (still
                -- far fewer stars per area: near = sparser). In Luma Mode the
                -- tone decides only where the small stars are (x2 for both
                -- sizes): from 64 px cells up K2 alone decides in both modes,
                -- and the tone sets their light (lbright_r). Manual-mode Gate
                -- thins the field to the two bold magnitude classes
                -- (mag(1) = hash(7) xor hash(1)).
                case C_SH(i) is
                    when 4      => if fine_r(i) = '1' then
                                       hit_thr := threshold_r & '0';
                                   else
                                       hit_thr := '0' & threshold_r;
                                   end if;
                    when 5      => hit_thr := threshold_r & '0';
                    when 6      => hit_thr := '0' & thr3_r;
                    when 7      => hit_thr := '0' & dens_r & "00000";
                    when others => hit_thr := thr3_r & '0';
                end case;
                if layer_active and hash_v < hit_thr
                   and not (gate_r = '1' and luma_mode_r = '0'
                            and (hash_v(7) xor hash_v(1)) = '1') then
                    s3p_active_hit(i) <= '1';
                else
                    s3p_active_hit(i) <= '0';
                end if;

                -- Twinkle phase position: per-star offset (rotated dither
                -- byte — uniform even at low density) + global phase, with
                -- a per-star rate select (1x / 2x, the 2x phase being the
                -- global phase shifted left = wrapping twice as fast).
                if (hash_v(10) xor hash_v(0)) = '1' then
                    pt_v := (dith8(3 downto 0) & dith8(7 downto 4))
                          + (tw_phase(9 downto 3) & '0');
                else
                    pt_v := (dith8(3 downto 0) & dith8(7 downto 4))
                          + tw_phase(10 downto 3);
                end if;
                s3p_pt(i) <= pt_v;

                -- Fade lifecycle position: per-star offset + slow counter.
                s3p_pf(i) <= (hash_v(3 downto 0) & hash_v(7 downto 4))
                           + fade_cnt(15 downto 8);

                -- ~25% of stars are permanent (never fade out), from
                -- xor-folded bits that stay uniform under the threshold
                -- test's high-bit bias.
                if (hash_v(6) xor hash_v(9)) = '1'
                   and (hash_v(2) xor hash_v(11)) = '1' then
                    s3p_perm(i) <= '1';
                else
                    s3p_perm(i) <= '0';
                end if;
            end loop;

            ----------------------------------------------------------------
            -- STAGE 4a1 : glow-level combine + envelope.
            --
            -- Glow level 0..3 = how much light the star gives:
            --   knob base (Glow top 2 bits) + the Luma-Mode signed whole
            --   levels (pre-added: lbase_r)
            --   + per-star dither verdict from 3p, so the population
            --     blends smoothly between adjacent levels as the knob turns
            --     (and, in Luma Mode, across the picture's luma)
            --   - per-star magnitude penalty (50% none, 25% -1, 25% -2)
            --     for size variety within the field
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

                -- Twinkle envelope: triangle fold of the phase position.
                -- Calm keeps stars between 9/16 and full; Lively dips to
                -- 4/16. Never zero — twinkle dims, fade extinguishes.
                pt_v := s3p_pt(i);
                if pt_v(7) = '1' then
                    tri7 := not pt_v(6 downto 0);
                else
                    tri7 := pt_v(6 downto 0);
                end if;
                if mood_r = '1' then
                    depth4 := tri7(6 downto 3);
                    if depth4 > to_unsigned(12, 4) then
                        depth4 := to_unsigned(12, 4);
                    end if;
                else
                    depth4 := '0' & tri7(6 downto 4);
                end if;
                env_t := to_unsigned(16, 5) - resize(depth4, 5);

                -- Fade envelope: quarter-cycle fade-in, half-cycle hold,
                -- quarter-cycle fade-out; permanent stars hold forever.
                pf_v := s3p_pf(i);
                case pf_v(7 downto 6) is
                    when "00"   => env_f := '0' & pf_v(5 downto 2);
                    when "11"   => env_f := '0' & not pf_v(5 downto 2);
                    when others => env_f := to_unsigned(16, 5);
                end case;
                if s3p_perm(i) = '1' then
                    env_f := to_unsigned(16, 5);
                end if;

                if env_t < env_f then
                    env_v := env_t;
                else
                    env_v := env_f;
                end if;

                -- layers 6, 7: the same envelope in 64ths (a big star's halo
                -- shows sixteenths as steps)
                if i >= 6 then
                    if mood_r = '1' then
                        depth6 := tri7(6 downto 1);
                        if depth6 > to_unsigned(48, 6) then
                            depth6 := to_unsigned(48, 6);
                        end if;
                    else
                        depth6 := '0' & tri7(6 downto 2);
                    end if;
                    envb_t := to_unsigned(64, 7) - resize(depth6, 7);
                    case pf_v(7 downto 6) is
                        when "00"   => envb_f := '0' & pf_v(5 downto 0);
                        when "11"   => envb_f := '0' & not pf_v(5 downto 0);
                        when others => envb_f := to_unsigned(64, 7);
                    end case;
                    if s3p_perm(i) = '1' then
                        envb_f := to_unsigned(64, 7);
                    end if;
                    if envb_t < envb_f then
                        s4a1_envb(i) <= envb_t;
                    else
                        s4a1_envb(i) <= envb_f;
                    end if;
                end if;

                s4a1_offset_x(i)  <= s3p_offset_x(i);
                s4a1_offset_y(i)  <= s3p_offset_y(i);
                s4a1_sub_x(i)     <= s3p_sub_x(i);
                s4a1_shape(i)     <= s3p_shape(i);
                s4a1_lvl(i)       <= to_unsigned(lvl_i, 2);
                s4a1_color_idx(i) <= s3p_color_idx(i);
                s4a1_active_hit(i) <= s3p_active_hit(i);
                s4a1_env(i)       <= env_v;
            end loop;

            ----------------------------------------------------------------
            -- STAGE 4ax : |sub - offset| per axis with in-range kill, and the
            -- envelope times the glow-level gain (16, 14, 12, 8 of 16; the
            -- two 16 px layers have the level in their ROM instead).
            ----------------------------------------------------------------
            for i in 0 to NUM_LYRS-1 loop
                -- one signed subtract, then a conditional negate; in range =
                -- below a quarter cell
                d9 := signed('0' & s4a1_sub_x(i)) - signed('0' & s4a1_offset_x(i));
                if d9(8) = '1' then
                    a9 := unsigned(-d9);
                else
                    a9 := unsigned(d9);
                end if;
                inr_x := a9(8 downto C_SH(i)-2) = 0;
                s4ax_adx(i) <= resize(a9(C_SH(i)-3 downto 0), 8);

                suby := resize(s_ly(i)(C_SH(i)-1 downto 0), 8);
                if i <= 3 and fine_r(i) = '1' then
                    suby(C_SH(i)-1 downto C_SH(i)-2) := "00";
                end if;
                d9 := signed('0' & suby) - signed('0' & s4a1_offset_y(i));
                if d9(8) = '1' then
                    a9 := unsigned(-d9);
                else
                    a9 := unsigned(d9);
                end if;
                inr_y := a9(8 downto C_SH(i)-2) = 0;
                s4ax_ady(i) <= resize(a9(C_SH(i)-3 downto 0), 8);

                if s4a1_active_hit(i) = '1' and inr_x and inr_y then
                    s4ax_hit(i) <= '1';
                else
                    s4ax_hit(i) <= '0';
                end if;

                env_d := (others => '0');
                if C_SH(i) > 4 then
                    case s4a1_lvl(i) is
                        when "11"   => env_d := (others => '0');
                        when "10"   => env_d := shift_right(s4a1_env(i), 3);
                        when "01"   => env_d := shift_right(s4a1_env(i), 2);
                        when others => env_d := shift_right(s4a1_env(i), 1);
                    end case;
                end if;
                s4ax_env(i)       <= s4a1_env(i) - env_d;
                if i >= 6 then
                    case s4a1_lvl(i) is
                        when "11"   => envb_d := (others => '0');
                        when "10"   => envb_d := shift_right(s4a1_envb(i), 3);
                        when "01"   => envb_d := shift_right(s4a1_envb(i), 2);
                        when others => envb_d := shift_right(s4a1_envb(i), 1);
                    end case;
                    s4ax_envb(i) <= s4a1_envb(i) - envb_d;
                end if;
                s4ax_shape(i)     <= s4a1_shape(i);
                s4ax_lvl(i)       <= s4a1_lvl(i);
                s4ax_color_idx(i) <= s4a1_color_idx(i);
            end loop;

            ----------------------------------------------------------------
            -- STAGES 4o1/4o2 : layers 6 and 7, octant fold + address codes
            ----------------------------------------------------------------
            for i in 6 to 7 loop
                if s4ax_adx(i)(5 downto 0) >= s4ax_ady(i)(5 downto 0) then
                    s4o1_mj(i) <= s4ax_adx(i)(5 downto 0);
                    s4o1_mn(i) <= s4ax_ady(i)(5 downto 0);
                else
                    s4o1_mj(i) <= s4ax_ady(i)(5 downto 0);
                    s4o1_mn(i) <= s4ax_adx(i)(5 downto 0);
                end if;
                s4o1_shape(i) <= s4ax_shape(i)(0);
                s4o1_hit(i)   <= s4ax_hit(i);
                s4o1_ci(i)    <= s4ax_color_idx(i);
                s4o1_env(i)   <= s4ax_envb(i);

                if i = 6 then                  -- reach 32: major axis exact
                    s4o2_mj(i) <= s4o1_mj(i)(4 downto 0);
                    s4o2_mn(i) <= f_minor(s4o1_mj(i)(4), s4o1_mn(i));
                else                           -- reach 64: 1, 2, 4 px steps
                    if s4o1_mj(i)(5) = '1' then
                        s4o2_mj(i) <= "11" & s4o1_mj(i)(4 downto 2);
                    elsif s4o1_mj(i)(4) = '1' then
                        s4o2_mj(i) <= "10" & s4o1_mj(i)(3 downto 1);
                    else
                        s4o2_mj(i) <= s4o1_mj(i)(4 downto 0);
                    end if;
                    s4o2_mn(i) <= f_minor(s4o1_mj(i)(5) or s4o1_mj(i)(4), s4o1_mn(i));
                end if;
                s4o2_shape(i) <= s4o1_shape(i);
                s4o2_hit(i)   <= s4o1_hit(i);
                s4o2_ci(i)    <= s4o1_ci(i);
                s4o2_env(i)   <= s4o1_env(i);
            end loop;

            ----------------------------------------------------------------
            -- STAGE 4k0 : kernel-ROM synchronous read, one ROM per layer (this
            -- register is the EBR's internal output register). The eight
            -- reads are unrolled onto eight separately-named constants:
            -- indexing a single array-of-arrays constant makes GHDL
            -- synthesis merge them into one deep ROM and crash (internal
            -- error in netlists-memories.adb).
            ----------------------------------------------------------------
            addr_f := fine_r(0) & s4ax_lvl(0) & s4ax_shape(0) & s4ax_ady(0)(1 downto 0) & s4ax_adx(0)(1 downto 0);
            s4k0_w(0) <= unsigned(C_KERNEL_L0(to_integer(addr_f)));
            addr_f := fine_r(1) & s4ax_lvl(1) & s4ax_shape(1) & s4ax_ady(1)(1 downto 0) & s4ax_adx(1)(1 downto 0);
            s4k0_w(1) <= unsigned(C_KERNEL_L1(to_integer(addr_f)));
            addr_f := fine_r(2) & s4ax_shape(2) & s4ax_ady(2)(2 downto 0) & s4ax_adx(2)(2 downto 0);
            s4k0_w(2) <= unsigned(C_KERNEL_L2(to_integer(addr_f)));
            addr_f := fine_r(3) & s4ax_shape(3) & s4ax_ady(3)(2 downto 0) & s4ax_adx(3)(2 downto 0);
            s4k0_w(3) <= unsigned(C_KERNEL_L3(to_integer(addr_f)));
            addr_b := s4ax_shape(4) & s4ax_ady(4)(3 downto 0) & s4ax_adx(4)(3 downto 0);
            s4k0_w(4) <= unsigned(C_KERNEL_L4(to_integer(addr_b)));
            addr_b := s4ax_shape(5) & s4ax_ady(5)(3 downto 0) & s4ax_adx(5)(3 downto 0);
            s4k0_w(5) <= unsigned(C_KERNEL_L5(to_integer(addr_b)));
            addr_b := s4o2_shape(6) & s4o2_mj(6) & s4o2_mn(6);
            s4k0_w(6) <= unsigned(C_KERNEL_L6(to_integer(addr_b)));
            addr_b := s4o2_shape(7) & s4o2_mj(7) & s4o2_mn(7);
            s4k0_w(7) <= unsigned(C_KERNEL_L7(to_integer(addr_b)));
            for i in 0 to 5 loop
                s4k0_hit(i) <= s4ax_hit(i);
                s4k0_ci(i)  <= s4ax_color_idx(i);
                s4k0_env(i) <= s4ax_env(i);
            end loop;
            for i in 6 to 7 loop
                s4k0_hit(i) <= s4o2_hit(i);
                s4k0_ci(i)  <= s4o2_ci(i);
                s4k0_envb(i) <= s4o2_env(i);
                s4k1_envb(i) <= s4k0_envb(i);
            end loop;

            ----------------------------------------------------------------
            -- STAGE 4k1 : register the ROM read data (EBR reads need a
            -- register before fabric use) and mask by the hit flag.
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
            -- STAGE 4e : per-layer envelope multiply, weight(8b) * env >> 4.
            -- env is 0..16; 16 is the only value with bit 4 set and passes
            -- the weight unchanged, so the rest is an 8x4 multiply.
            ----------------------------------------------------------------
            -- (Layers 6, 7: env 0..64, 8x6.)
            for i in 6 to 7 loop
                if s4k1_envb(i)(6) = '1' then
                    s4e_w(i) <= s4k1_w(i);
                else
                    prod14 := s4k1_w(i) * s4k1_envb(i)(5 downto 0);
                    s4e_w(i) <= prod14(13 downto 6);
                end if;
                s4e_ci(i) <= s4k1_ci(i);
            end loop;
            for i in 0 to 5 loop
                if s4k1_env(i)(4) = '1' then
                    s4e_w(i) <= s4k1_w(i);
                else
                    prod12 := s4k1_w(i) * s4k1_env(i)(3 downto 0);
                    s4e_w(i) <= prod12(11 downto 4);
                end if;
                s4e_ci(i) <= s4k1_ci(i);
            end loop;

            ----------------------------------------------------------------
            -- BACKGROUND path: scrolling nebula texture + vertical gradient,
            -- gated by S10, times Brightness. It is the layer under the stars
            -- when Video is off.
            ----------------------------------------------------------------
            -- BG1: texture address. Phase 0: 4x stretch, 256-px wrapping
            -- tile. Phase 1: 8x stretch, turned (column x + y/2, row y - x/4)
            -- and drifting half as fast.
            neb_yb <= pixel_y(9 downto 1) + neb_scroll(19 downto 11);
            sum12 := resize(pixel_x, 12) + neb_scroll(21 downto 10);
            sum9  := pixel_x(8 downto 0) + neb_yb;
            if ph = '1' then
                bg1_addr <= (pixel_y(8 downto 3) - pixel_x(10 downto 5)) & sum9(8 downto 3);
            else
                bg1_addr <= pixel_y(7 downto 2) & sum12(7 downto 2);
            end if;

            -- BG2: nebula ROM read (EBR output register) + subtle gradient
            -- (24 -> 0 over the top ~768 lines)
            bg2_neb <= C_NEBULA(to_integer(bg1_addr));
            if pixel_y(11 downto 5) < to_unsigned(24, 7) then
                bg2_grad <= to_unsigned(24, 7) - resize(pixel_y(11 downto 5), 7);
            else
                bg2_grad <= (others => '0');
            end if;

            -- BG3: (small - 34 + 2 x large) / 8, not below 0, + gradient:
            -- the mean and the contrast of the single tile
            if ph_d(2) = '0' then
                neb_a <= signed('0' & bg2_neb) - 34;
            else
                neb_s <= resize(neb_a, 11) + signed("00" & bg2_neb & '0');
            end if;
            if bg_on_r = '1' and neb_s(10) = '1' then
                bg3_w <= bg2_grad;
            elsif bg_on_r = '1' then
                bg3_w <= unsigned(neb_s(9 downto 3)) + bg2_grad;
            else
                bg3_w <= (others => '0');
            end if;

            -- BG4: nebula luma above black
            neb_p := bg3_w * bgain_r;
            bg4_y <= neb_p(11 downto 2);

            ----------------------------------------------------------------
            -- STAGE 4c1 : brightest of each pair (8->4)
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
            if s4e_w(6) >= s4e_w(7) then
                s4c1_max67_w <= s4e_w(6); s4c1_max67_ci <= s4e_ci(6);
            else
                s4c1_max67_w <= s4e_w(7); s4c1_max67_ci <= s4e_ci(7);
            end if;

            ----------------------------------------------------------------
            -- STAGE 4c2 : 4->2
            ----------------------------------------------------------------
            if s4c1_max01_w >= s4c1_max23_w then
                s4c2_max0123_w <= s4c1_max01_w; s4c2_max0123_ci <= s4c1_max01_ci;
            else
                s4c2_max0123_w <= s4c1_max23_w; s4c2_max0123_ci <= s4c1_max23_ci;
            end if;
            if s4c1_max45_w >= s4c1_max67_w then
                s4c2_max4567_w <= s4c1_max45_w; s4c2_max4567_ci <= s4c1_max45_ci;
            else
                s4c2_max4567_w <= s4c1_max67_w; s4c2_max4567_ci <= s4c1_max67_ci;
            end if;

            ----------------------------------------------------------------
            -- STAGE 4c3 : sort the last pair (dust against near stars)
            ----------------------------------------------------------------
            if s4c2_max0123_w >= s4c2_max4567_w then
                s4c3_hi <= s4c2_max0123_w;
                s4c3_lo <= s4c2_max4567_w;
                s4c3_ci <= s4c2_max0123_ci;
            else
                s4c3_hi <= s4c2_max4567_w;
                s4c3_lo <= s4c2_max0123_w;
                s4c3_ci <= s4c2_max4567_ci;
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
                when "01"   => s4m1_bright <= lbright_d - shift_right(lbright_d, 4);
                when "10"   => s4m1_bright <= lbright_d - shift_right(lbright_d, 3);
                when "11"   => s4m1_bright <= lbright_d - shift_right(lbright_d, 2);
                when others => s4m1_bright <= lbright_d;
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

    data_out <= s_io_align_in;

end architecture starfield;
