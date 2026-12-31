-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- This file is part of Videomancer Community Programs.
-- See LICENSE file in the repository root for full license text.
--
-- prism.vhd
--
-- Edge detection with rainbow band-trail to the right of each edge: every
-- detected edge becomes a dispersion point, splitting into an ordered
-- ROYGBIV spectrum. (Formerly "phosphor", after the CRT-phosphor edge
-- simulator this program grew out of.)
--
-- At each edge the output resets to RED; subsequent pixels on the same
-- scanline step through ORANGE, YELLOW, GREEN, BLUE, INDIGO, VIOLET, then
-- black, each band `band_width` pixels wide (P12 slider; 1080-line pixels,
-- scaled to the mode -- see Scaling). Trails reset at hsync, so they never
-- cross lines.
--
-- S9 CLEAN picks the detector (v1.2.0, default On):
--
--   On  : filter-then-quantise (learned on kikuchi) with sub-pixel trail
--         starts.
--   Tone filter : preprocessed luma (K5 contrast, BEFORE the K4 posterize)
--                 summed over 8-px cells; each cell is slewed down the
--                 screen by a one-pole (1/2^vsh per line, state in block
--                 RAM), then slewed across by two one-poles (1/2^hsh per
--                 pixel) that read the cell states AHEAD of the pixel by the
--                 filters' own delay, so the smoothed tone lines up with the
--                 picture. K3 picks the strength (4 zones).
--   Edges       : where the smoothed tone crosses a K4 posterize level along
--                 the line (rising or falling), if its slope clears K2 (plus
--                 a small built-in floor that drops near-flat crossings, the
--                 ones that flicker). Caps: where it crosses between rows in
--                 runs of 3+ px (near-horizontal contours), thickened over 3
--                 rows like the classic solidify, so outlines stay closed.
--   Sub-pixel   : each crossing's position inside its pixel (quarter steps)
--                 blends the crossing pixel and every band boundary of its
--                 trail, so trail edges glide instead of popping a pixel.
--   Start colour: red; with P12 above the middle, edges from light to dark
--                 start at green, so wide bands show every colour.
--   Output      : horizontal [1 2 1] on Y/U/V (HD HDMI bar conditioning),
--                 and an output avid whose hsync->avid parity is voted per
--                 line (the U/V line-swap fix from aurora / cubist).
--
--   Off : the classic detector (v1.1.2 with its Smooth switch off).
--   Edge detect : 3x3 Sobel on preprocessed luma (the Edge Lab detector).
--                 Chained line buffers give the window; magnitude
--                 |gx| + |gy| against the K2 threshold.
--   Solidify    : the thresholded edge bit is OR'd with the same column of
--                 the previous two lines (two 1-bit line buffers); the
--                 trigger is HELD for the whole solid run (K3 = minimum
--                 run), pinning the band machine at red.
--
-- Preprocess  : contrast/blowout around a sliding pivot (K5), then
--               posterize (K4, 128..2 luma levels, Edge Lab mapping), then
--               8-bit reduce.
-- Color path  : 3-bit band index -> 8-entry registered YUV palette (7 bands
--               + black), built by a background engine from K6 scheme / K1
--               phase (gliding between colours) or fade / S11 reverse. Output gated to neutral black
--               outside active video (blanking contract).
-- Scaling     : band widths are in 1080-line pixels: 720p and SD draw 2/3
--               and 1/2 as many real pixels per band (1-px floor).
-- Latency     : 20 clocks in both positions. The keyed source video stays
--               16 deep (the v1.1.2 depth; raw video kept shallow), so with
--               S7 on it sits 4 px left of the trails.
--------------------------------------------------------------------------------

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.all;
use work.core_pkg.all;
use work.video_stream_pkg.all;
use work.video_timing_pkg.all;

architecture prism of program_top is
    -- data_in -> data_out latency: detector + band machine (13) + palette
    -- fetch / blend (3) + [1 2 1] window (3) + output register (1) = 20, a
    -- multiple of 4 as the SDK requires; must match processing_delay_clks.
    constant C_PROCESSING_DELAY_CLKS : natural := 20;

    constant C_SYNC_DELAY : integer := 13;  -- detector + band machine stages
    constant C_SR_LEN     : integer := 20;  -- sync shift length (taps 18, 19)
    constant C_VID_LEN    : integer := 15;  -- raw video delay (tap 14 -> 16 deep)
    constant C_MATTE_LEN  : integer := 16;  -- matte delay (taps 11 / 15)

    -- Clean-path slope floors (normalised units: a full-swing edge reads
    -- about 200 across and 255 down; K2 adds 0..124 on top)
    constant C_HFLOOR : natural := 6;
    constant C_VFLOOR : natural := 16;

    -- 8-entry rainbow palette in 10-bit YUV, BT.601 limited range, with U/V
    -- swapped for Videomancer hardware (SDK convention). The C_PAL_U constant
    -- holds what BT.601 calls Cr, and C_PAL_V holds Cb.
    -- Index 7 is black (past violet).
    type t_pal is array (0 to 7) of unsigned(9 downto 0);
    constant C_PAL_Y : t_pal := (
        to_unsigned(328, 10),  -- Red    (255,   0,   0)
        to_unsigned(584, 10),  -- Orange (255, 128,   0)
        to_unsigned(840, 10),  -- Yellow (255, 255,   0)
        to_unsigned(580, 10),  -- Green  (  0, 255,   0)
        to_unsigned(164, 10),  -- Blue   (  0,   0, 255)
        to_unsigned(192, 10),  -- Indigo ( 75,   0, 130)
        to_unsigned(349, 10),  -- Violet (180,   0, 255)
        to_unsigned( 64, 10)); -- Black (BT.601 black level, not 0)
    constant C_PAL_U : t_pal := (
        to_unsigned(960, 10),  -- Red
        to_unsigned(772, 10),  -- Orange
        to_unsigned(584, 10),  -- Yellow
        to_unsigned(136, 10),  -- Green
        to_unsigned(440, 10),  -- Blue
        to_unsigned(608, 10),  -- Indigo
        to_unsigned(756, 10),  -- Violet
        to_unsigned(512, 10)); -- Black
    constant C_PAL_V : t_pal := (
        to_unsigned(360, 10),  -- Red
        to_unsigned(212, 10),  -- Orange
        to_unsigned( 64, 10),  -- Yellow
        to_unsigned(216, 10),  -- Green
        to_unsigned(960, 10),  -- Blue
        to_unsigned(696, 10),  -- Indigo
        to_unsigned(852, 10),  -- Violet
        to_unsigned(512, 10)); -- Black

    function f_c255(v : unsigned) return unsigned is
    begin
        if v > 255 then
            return to_unsigned(255, 8);
        else
            return resize(v, 8);
        end if;
    end function;

    function f_absu(v : signed) return unsigned is
    begin
        if v < 0 then
            return unsigned(resize(-v, v'length));
        else
            return unsigned(v);
        end if;
    end function;

    -- Clean path: shifts by a quasi-static amount, as cases over fixed slices
    function f_shr16(v : unsigned(15 downto 0); k : unsigned(2 downto 0))
        return unsigned is
    begin
        case to_integer(k) is
            when 2      => return shift_right(v, 2);
            when 4      => return shift_right(v, 4);
            when 5      => return shift_right(v, 5);
            when others => return shift_right(v, 3);
        end case;
    end function;

    function f_sra18(v : signed(17 downto 0); k : unsigned(2 downto 0))
        return signed is
    begin
        case to_integer(k) is
            when 1      => return shift_right(v, 1);
            when 2      => return shift_right(v, 2);
            when 4      => return shift_right(v, 4);
            when others => return shift_right(v, 3);
        end case;
    end function;

    -- horizontal slope, normalised for the filter's own flattening:
    -- |d| >> (7 - hsh), saturated to 8 bits
    function f_hnorm(v : unsigned(15 downto 0); k : unsigned(2 downto 0))
        return unsigned is
        variable t : unsigned(15 downto 0);
    begin
        case to_integer(k) is
            when 2      => t := shift_right(v, 5);
            when 4      => t := shift_right(v, 3);
            when 5      => t := shift_right(v, 2);
            when others => t := shift_right(v, 4);
        end case;
        if t > 255 then
            return to_unsigned(255, 8);
        else
            return t(7 downto 0);
        end if;
    end function;

    -- vertical step, normalised the same way: |dv| << vsh, saturated
    function f_vnorm(a : unsigned(7 downto 0); k : unsigned(2 downto 0))
        return unsigned is
        variable t : unsigned(11 downto 0);
    begin
        case to_integer(k) is
            when 1      => t := shift_left(resize(a, 12), 1);
            when 2      => t := shift_left(resize(a, 12), 2);
            when 4      => t := shift_left(resize(a, 12), 4);
            when others => t := shift_left(resize(a, 12), 3);
        end case;
        if t > 255 then
            return to_unsigned(255, 8);
        else
            return t(7 downto 0);
        end if;
    end function;

    attribute no_rw_check : boolean;

    -- Parameters
    signal s_knob_width      : unsigned(9 downto 0);
    signal s_knob_noise      : unsigned(9 downto 0);
    signal s_knob_contrast   : unsigned(9 downto 0);
    signal s_poster_mask     : std_logic_vector(9 downto 0) := (others => '1');
    signal s_scheme          : unsigned(2 downto 0);  -- K6: 0 rainbow, 1..7 mono fade
    signal s_sw_video_key    : std_logic;
    signal s_sw_curve_en     : std_logic;
    -- v1.1.2's S9 Smooth: retired with v1.2.0 (S9 is Clean), held off so
    -- the Gaussian rows are pruned and Off is v1.1.2 at its default
    signal s_sw_smooth       : std_logic := '0';
    signal s_sw_key_over     : std_logic;  -- S8: keyed video above the rainbow
    signal s_knob_color      : unsigned(9 downto 0);  -- K1: colour phase, animatable
    signal s_sw_reverse      : std_logic;             -- S11: violet-first / fade-up
    signal s_min_run_m1      : unsigned(4 downto 0);  -- min run length - 1 (0..15)
    signal s_contrast_gain   : unsigned(10 downto 0) := to_unsigned(128, 11);
    signal s_pivot           : unsigned(9 downto 0)  := to_unsigned(512, 10);
    signal s_thr             : unsigned(7 downto 0) := (others => '0');  -- Sobel magnitude threshold
    signal s_split           : std_logic := '0';      -- P12 upper half: falling edges start at green

    -- Clean-path controls (S9, K3 zone field-latched; derived constants)
    signal s_clean  : std_logic := '1';
    signal s_tz     : unsigned(1 downto 0) := (others => '0');
    signal s_hsh    : unsigned(2 downto 0) := to_unsigned(3, 3);   -- 2..5
    signal s_vsh    : unsigned(2 downto 0) := to_unsigned(3, 3);   -- 1..4
    signal s_lead   : unsigned(5 downto 0) := to_unsigned(16, 6);  -- read-ahead, px
    signal s_qmask  : unsigned(7 downto 0) := (others => '1');     -- level mask on f8
    signal s_lmask  : unsigned(15 downto 0) := x"00FF";            -- in-level bits of h
    signal s_hthr   : unsigned(7 downto 0) := to_unsigned(C_HFLOOR, 8);
    signal s_vthr   : unsigned(7 downto 0) := to_unsigned(C_VFLOOR, 8);

    -- Valid chain: av(i) = data_in.avid delayed i clocks
    signal av : std_logic_vector(1 to 12) := (others => '0');

    -- S1-S3 contrast/blowout, posterize, 8-bit reduce
    signal a1_c    : signed(10 downto 0) := (others => '0');
    signal a2_prod : signed(22 downto 0) := (others => '0');
    signal a3_y8   : unsigned(7 downto 0) := (others => '0');
    signal a3_u8   : unsigned(7 downto 0) := (others => '0');  -- clean: pre-posterize

    -- Luma line buffers (BRAM): 4 chained lines. In Clean mode lb1 carries
    -- the smoothed tone (f8) instead, for the between-rows test.
    type t_lb8 is array (0 to 2047) of std_logic_vector(7 downto 0);
    type t_lb1 is array (0 to 2047) of std_logic_vector(1 downto 0);
    signal lb1, lb2, lb3, lb4 : t_lb8 := (others => (others => '0'));
    signal q1, q2, q3, q4     : std_logic_vector(7 downto 0) := (others => '0');
    signal lrx, lwx           : unsigned(10 downto 0) := (others => '0');
    signal s_lb1_d            : std_logic_vector(7 downto 0);

    signal qr1, qr2, qr3, qr4 : unsigned(7 downto 0) := (others => '0');
    signal y8d                : unsigned(7 downto 0) := (others => '0');

    signal ga, ga1, ga2 : unsigned(9 downto 0) := (others => '0');
    signal gb, gb1, gb2 : unsigned(9 downto 0) := (others => '0');
    signal gc, gc1, gc2 : unsigned(9 downto 0) := (others => '0');
    signal q1d, q2d, q3d : unsigned(7 downto 0) := (others => '0');
    signal q1e, q2e, q3e : unsigned(7 downto 0) := (others => '0');

    signal e0, e1, e2 : unsigned(7 downto 0) := (others => '0');

    signal ss, ss1, ss2 : unsigned(9 downto 0) := (others => '0');
    signal dy, dy1, dy2 : signed(8 downto 0) := (others => '0');

    signal s_gx, s_gy : signed(11 downto 0) := (others => '0');
    signal s_mag      : unsigned(11 downto 0) := (others => '0');
    signal s_mag8     : unsigned(7 downto 0) := (others => '0');

    -- S10 thresholded edge bit + vertical-solidify bit line buffers (in
    -- Clean mode they carry the cap bits instead)
    signal s_eb       : std_logic := '0';
    signal elb1, elb2 : t_lb1 := (others => (others => '0'));
    signal eq1, eq2   : std_logic_vector(1 downto 0) := (others => '0');
    signal ebr, ebw   : unsigned(10 downto 0) := (others => '0');
    signal s_elb_d    : std_logic_vector(1 downto 0);   -- direction (1 = darker below) & edge

    signal s_ctl_latch : std_logic := '0';

    signal cbx     : unsigned(10 downto 0) := (others => '0');
    signal s_aline : unsigned(9 downto 0) := (others => '0');
    signal s_seen  : std_logic := '0';
    signal s_prev_hsync_n_p : std_logic := '1';

    -- S12: trigger to the band machine (v1.1.2 min-run, or the clean edge)
    signal s_edge_bit  : std_logic := '0';
    signal s_run_count : unsigned(4 downto 0) := (others => '0');
    signal s_hx12      : std_logic := '0';             -- trigger is a crossing
    signal s_fall12    : std_logic := '0';             -- trigger goes from light to dark
    signal s_al12      : unsigned(2 downto 0) := "100"; -- its sub-pixel weight

    ----------------------------------------------------------------------------
    -- Clean path
    ----------------------------------------------------------------------------
    -- cell sums (stage 3) and the vertical one-pole update pipeline
    signal u_acc   : unsigned(10 downto 0) := (others => '0');
    signal u_sum   : unsigned(10 downto 0) := (others => '0');
    signal u_go    : std_logic := '0';
    signal u_cell  : unsigned(7 downto 0) := (others => '0');
    signal u4_old  : unsigned(15 downto 0) := (others => '0');
    signal u4_sum  : unsigned(10 downto 0) := (others => '0');
    signal u4_go, u4_row0 : std_logic := '0';
    signal u4_cell : unsigned(7 downto 0) := (others => '0');
    signal u5_diff : signed(17 downto 0) := (others => '0');
    signal u5_old, u5_tgt : unsigned(15 downto 0) := (others => '0');
    signal u5_go, u5_row0 : std_logic := '0';
    signal u5_cell : unsigned(7 downto 0) := (others => '0');
    signal u6_ds   : signed(17 downto 0) := (others => '0');
    signal u6_old, u6_tgt : unsigned(15 downto 0) := (others => '0');
    signal u6_go, u6_row0 : std_logic := '0';
    signal u6_cell : unsigned(7 downto 0) := (others => '0');
    signal c_we    : std_logic := '0';
    signal c_wa    : unsigned(7 downto 0) := (others => '0');
    signal c_wd    : std_logic_vector(15 downto 0) := (others => '0');
    signal c_lastc, c_lastc_prev : unsigned(7 downto 0) := (others => '0');

    -- Cell-state store, two copies with identical writes: A feeds the
    -- pixel side (read ahead), B the vertical update (own cell). States are
    -- avg * 256 (16 bit). Reads never hit the cell being written (A reads
    -- 2+ cells ahead or cell 0 in blanking; B reads the next cell), so the
    -- read-before-write emulation is dropped.
    type t_cs is array (0 to 255) of std_logic_vector(15 downto 0);
    signal csa, csb : t_cs := (others => (others => '0'));
    attribute no_rw_check of csa : signal is true;
    attribute no_rw_check of csb : signal is true;
    signal q_a, q_b : std_logic_vector(15 downto 0) := (others => '0');

    -- pixel side: read-ahead address, two horizontal one-poles
    signal p_xin  : unsigned(10 downto 0) := (others => '0');
    signal a_sum  : unsigned(11 downto 0) := (others => '0');
    signal a_act  : std_logic := '0';
    signal a_ra   : unsigned(7 downto 0) := (others => '0');
    signal a_lv   : unsigned(15 downto 0) := (others => '0');
    signal a_lvs  : unsigned(15 downto 0) := (others => '0');
    signal h1, h2 : unsigned(15 downto 0) := (others => '0');

    -- level crossings, slopes, sub-pixel weight, caps
    signal c4_h, c4_hp   : unsigned(15 downto 0) := (others => '0');
    signal c5_hx, c5_vx  : std_logic := '0';
    signal c5_vf, c6_vf, c7_vf : std_logic := '0';      -- darker than the row above
    signal c6_hf, c7_hf, c8_hf, c9_hf, c10_hf, c11_hf : std_logic := '0';  -- darker than the pixel before
    signal c8_vf         : std_logic_vector(2 downto 0) := (others => '0');
    signal c11_vf        : std_logic := '0';
    signal c5_d          : signed(16 downto 0) := (others => '0');
    signal c5_rem        : unsigned(15 downto 0) := (others => '0');
    signal c5_adv        : unsigned(7 downto 0) := (others => '0');
    signal c6_hx, c6_vx  : std_logic := '0';
    signal c6_ad         : unsigned(15 downto 0) := (others => '0');
    signal c6_n4         : unsigned(11 downto 0) := (others => '0');
    signal c6_vn         : unsigned(7 downto 0) := (others => '0');
    signal c7_hx, c7_vxg : std_logic := '0';
    signal c7_d4         : unsigned(11 downto 0) := (others => '0');
    signal c7_hn         : unsigned(7 downto 0) := (others => '0');
    signal c7_n4         : unsigned(11 downto 0) := (others => '0');
    signal c8_hxg        : std_logic := '0';
    signal c8_w          : std_logic_vector(4 downto 0) := (others => '0');
    signal c8_d1, c8_d3, c8_d5, c8_d7, c8_n8 : unsigned(14 downto 0) := (others => '0');
    signal c9_hx, c10_hx, c11_hx : std_logic := '0';
    signal c9_al, c10_al, c11_al : unsigned(2 downto 0) := "100";
    signal c11_veff      : std_logic := '0';

    -- Rainbow band state
    signal s_prev_hsync_n : std_logic := '1';
    signal s_band_pixel : unsigned(6 downto 0) := (others => '0');
    signal s_band_idx   : unsigned(2 downto 0) := "111";
    signal s_col_idx    : unsigned(2 downto 0) := "111";  -- palette entry of that band
    signal s_al         : unsigned(2 downto 0) := "100";  -- weight of cur vs prev, /4
    signal s_alat       : unsigned(2 downto 0) := "100";  -- trail's latched weight
    type t_cmap is array (0 to 7) of unsigned(2 downto 0);
    signal s_cmap      : t_cmap := ("000", "001", "010", "011", "100", "101", "110", "111");
    signal s_base_sel  : unsigned(2 downto 0) := (others => '0');

    signal s_pal_y : t_pal := C_PAL_Y;
    signal s_pal_u : t_pal := C_PAL_U;
    signal s_pal_v : t_pal := C_PAL_V;
    -- each band takes two clocks (count bit 0): colour x (256 - w), then the
    -- colour it is moving to x w
    signal s_pcnt, s_pcnt_d1, s_pcnt_d2, s_pcnt_d3, s_pcnt_d4, s_pcnt_d5
        : unsigned(3 downto 0) := (others => '0');
    signal s_kblend : unsigned(7 downto 0) := (others => '0');  -- K1 between two colours
    signal s_pf     : unsigned(8 downto 0) := (others => '0');
    signal s_pby, s_pby_d1, s_pby_d2 : unsigned(9 downto 0) := (others => '0');
    signal s_pbu, s_pbu_d1, s_pbu_d2 : signed(10 downto 0) := (others => '0');
    signal s_pbv, s_pbv_d1, s_pbv_d2 : signed(10 downto 0) := (others => '0');
    signal s_pwp    : unsigned(17 downto 0) := (others => '0');
    signal s_pw     : unsigned(8 downto 0) := to_unsigned(256, 9);
    signal s_ply, s_ply_d1 : unsigned(18 downto 0) := (others => '0');
    signal s_plu, s_plv, s_plu_d1, s_plv_d1 : signed(20 downto 0) := (others => '0');
    signal s_psy    : unsigned(9 downto 0) := (others => '0');
    signal s_psu, s_psv : unsigned(9 downto 0) := (others => '0');
    signal s_pdepth : unsigned(8 downto 0) := (others => '0');
    signal s_ptw    : std_logic := '0';

    type t_fade is array (0 to 6) of unsigned(8 downto 0);
    constant C_FADE : t_fade := (
        to_unsigned(  0, 9), to_unsigned( 37, 9), to_unsigned( 73, 9),
        to_unsigned(110, 9), to_unsigned(146, 9), to_unsigned(183, 9),
        to_unsigned(219, 9));

    type t_sizes is array (0 to 7) of unsigned(7 downto 0);
    signal s_sizes_m1 : t_sizes := (others => to_unsigned(127, 8));

    type t_crow is array (0 to 6) of unsigned(8 downto 0);
    constant C_CURVE : t_crow := (
        to_unsigned( 37, 9), to_unsigned( 73, 9), to_unsigned(110, 9),
        to_unsigned(146, 9), to_unsigned(183, 9), to_unsigned(219, 9),
        to_unsigned(256, 9));

    signal r_k       : unsigned(9 downto 0) := (others => '0');
    signal r_ksq     : unsigned(19 downto 0) := (others => '0');
    signal r_bw      : unsigned(7 downto 0) := to_unsigned(128, 8);
    signal s_ccnt    : unsigned(2 downto 0) := (others => '0');
    signal s_ccnt_d1 : unsigned(2 downto 0) := (others => '0');
    signal s_ccnt_d2 : unsigned(2 downto 0) := (others => '0');
    signal s_coef    : unsigned(8 downto 0) := (others => '0');
    signal s_cprod   : unsigned(16 downto 0) := (others => '0');
    signal s_cprod_r : unsigned(16 downto 0) := (others => '0');
    signal s_ccnt_d3 : unsigned(2 downto 0) := (others => '0');

    signal s_xcls    : unsigned(1 downto 0) := (others => '0');
    type t_cscale is array (0 to 7) of unsigned(8 downto 0);
    constant C_CURVE720 : t_cscale := (
        to_unsigned( 24, 9), to_unsigned( 49, 9), to_unsigned( 73, 9),
        to_unsigned( 98, 9), to_unsigned(122, 9), to_unsigned(146, 9),
        to_unsigned(171, 9), to_unsigned(171, 9));
    constant C_CURVESD : t_cscale := (
        to_unsigned( 18, 9), to_unsigned( 37, 9), to_unsigned( 55, 9),
        to_unsigned( 73, 9), to_unsigned( 91, 9), to_unsigned(110, 9),
        to_unsigned(128, 9), to_unsigned(128, 9));

    -- Raw input video for the key (16 deep at data_out, as in v1.1.2)
    type t_yuv_delay is array (0 to C_VID_LEN - 1) of std_logic_vector(9 downto 0);
    signal s_y_in_sr : t_yuv_delay := (others => (others => '0'));
    signal s_u_in_sr : t_yuv_delay := (others => (others => '0'));
    signal s_v_in_sr : t_yuv_delay := (others => (others => '0'));

    -- Luma-key matte (stage 4 + index): preprocessed luma >= 50% (Off) or
    -- the smoothed tone >= 50% (Clean)
    signal s_matte_sr : std_logic_vector(C_MATTE_LEN - 1 downto 0) := (others => '0');

    -- Sync shift register
    signal s_avid_sr    : std_logic_vector(C_SR_LEN - 1 downto 0) := (others => '0');
    signal s_hsync_n_sr : std_logic_vector(C_SR_LEN - 1 downto 0) := (others => '1');
    signal s_vsync_n_sr : std_logic_vector(C_SR_LEN - 1 downto 0) := (others => '1');
    signal s_field_n_sr : std_logic_vector(C_SR_LEN - 1 downto 0) := (others => '1');

    -- Output pipeline: palette fetch (14), pair average (15), blend (16),
    -- [1 2 1] pair sums (17), conditioned colour (19), output register (20)
    signal o14_cy, o14_cu, o14_cv : unsigned(9 downto 0) := (others => '0');
    signal o14_py, o14_pu, o14_pv : unsigned(9 downto 0) := (others => '0');
    signal o14_al : unsigned(2 downto 0) := "100";
    signal o14_b7 : std_logic := '1';
    signal o15_my, o15_mu, o15_mv : unsigned(9 downto 0) := (others => '0');
    signal o15_py, o15_pu, o15_pv : unsigned(9 downto 0) := (others => '0');
    signal o15_cy, o15_cu, o15_cv : unsigned(9 downto 0) := (others => '0');
    signal o15_al : unsigned(2 downto 0) := "100";
    signal o15_b7 : std_logic := '1';
    signal o16_by, o16_bu, o16_bv : unsigned(9 downto 0) := (others => '0');
    signal o16_b7 : std_logic := '1';
    signal o17_w1y, o17_w1u, o17_w1v : unsigned(9 downto 0) := (others => '0');
    signal o17_w2y, o17_w2u, o17_w2v : unsigned(9 downto 0) := (others => '0');
    signal o17_sy, o17_su, o17_sv    : unsigned(10 downto 0) := (others => '0');
    signal o17_spy, o17_spu, o17_spv : unsigned(10 downto 0) := (others => '0');
    signal o17_b7, o18_b7, o19_b7    : std_logic := '1';
    signal o19_cy, o19_cu, o19_cv    : unsigned(9 downto 0) := (others => '0');
    signal s_out : t_video_stream_yuv444_30b;

    -- Clean output avid: hsync->avid-rise parity per line, voted usual
    -- parity; an off-parity line's avid is delayed one clock (aurora)
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel  : std_logic := '0';
    signal g_pc : unsigned(3 downto 0) := to_unsigned(8, 4);

begin

    s_knob_width    <= unsigned(registers_in(7));
    s_knob_color    <= unsigned(registers_in(0));
    s_knob_noise    <= unsigned(registers_in(2));
    s_knob_contrast <= unsigned(registers_in(4));
    s_sw_video_key  <= registers_in(6)(0);
    s_sw_key_over   <= registers_in(6)(1);  -- S8: Key Pos
    s_sw_curve_en   <= registers_in(6)(3);  -- S10: Curve En
    s_sw_reverse    <= registers_in(6)(4);

    s_min_run_m1 <= resize(unsigned(s_knob_noise(9 downto 6)), 5);
    s_scheme <= unsigned(registers_in(5)(9 downto 7));

    p_knobs : process(clk)
    begin
        if rising_edge(clk) then
            if s_ctl_latch = '1' then
                s_contrast_gain <= resize(s_knob_contrast, 11) + to_unsigned(128, 11);
                s_pivot <= to_unsigned(512, 10)
                           - (shift_right(s_knob_contrast, 1)
                              - shift_right(s_knob_contrast, 4));
                case to_integer(unsigned(registers_in(3)(9 downto 7))) is
                    when 0      => s_poster_mask <= "1111111111";
                    when 1      => s_poster_mask <= "1111111000";
                    when 2      => s_poster_mask <= "1111110000";
                    when 3      => s_poster_mask <= "1111100000";
                    when 4      => s_poster_mask <= "1111000000";
                    when 5      => s_poster_mask <= "1110000000";
                    when 6      => s_poster_mask <= "1100000000";
                    when others => s_poster_mask <= "1000000000";
                end case;
                -- S9 Clean and the K3 strength zone change only between
                -- fields (both feed the line buffers / cell store)
                s_clean <= registers_in(6)(2);
                s_tz    <= unsigned(registers_in(2)(9 downto 8));
                if registers_in(6)(2) = '1' and s_scheme = 0 then
                    s_split <= s_knob_width(9);
                else
                    s_split <= '0';
                end if;
            end if;

            -- Clean filter strength from the K3 zone and the timing class.
            -- HD / 720p: hsh 3,4,4,5 / vsh 3,3,4,4. SD (240-288 lines a
            -- field, 720 px): hsh 2,3,3,4 / vsh 1,1,2,2.
            if s_xcls = "10" then
                case to_integer(s_tz) is
                    when 0      => s_hsh <= to_unsigned(2, 3); s_vsh <= to_unsigned(1, 3);
                    when 1      => s_hsh <= to_unsigned(3, 3); s_vsh <= to_unsigned(1, 3);
                    when 2      => s_hsh <= to_unsigned(3, 3); s_vsh <= to_unsigned(2, 3);
                    when others => s_hsh <= to_unsigned(4, 3); s_vsh <= to_unsigned(2, 3);
                end case;
            else
                case to_integer(s_tz) is
                    when 0      => s_hsh <= to_unsigned(3, 3); s_vsh <= to_unsigned(3, 3);
                    when 1      => s_hsh <= to_unsigned(4, 3); s_vsh <= to_unsigned(3, 3);
                    when 2      => s_hsh <= to_unsigned(4, 3); s_vsh <= to_unsigned(4, 3);
                    when others => s_hsh <= to_unsigned(5, 3); s_vsh <= to_unsigned(4, 3);
                end case;
            end if;
            -- read-ahead = the two poles' 50% step delay (5 / 12 / 25 / 52
            -- px) + 4 clocks of address / read / register pipeline
            case to_integer(s_hsh) is
                when 2      => s_lead <= to_unsigned( 9, 6);
                when 4      => s_lead <= to_unsigned(29, 6);
                when 5      => s_lead <= to_unsigned(56, 6);
                when others => s_lead <= to_unsigned(16, 6);
            end case;
            -- posterize level on the smoothed tone: same levels as K4
            s_qmask <= unsigned(s_poster_mask(9 downto 2));
            s_lmask <= unsigned(not s_poster_mask(9 downto 2)) & to_unsigned(255, 8);
            -- classic: the Sobel magnitude at 100 % still lets the strongest
            -- edges through (a full upright edge reads 64 between the two
            -- posterize levels, 96 at four levels, 127 with Poster off)
            if registers_in(3)(9 downto 7) = "111" then
                s_thr <= resize(unsigned(registers_in(1)(9 downto 4)), 8);
            else
                s_thr <= resize(unsigned(registers_in(1)(9 downto 4)), 8)
                         + resize(unsigned(registers_in(1)(9 downto 5)), 8);
            end if;
            -- K2 slope gate (0..124) above the built-in floors
            s_hthr <= shift_left(resize(unsigned(registers_in(1)(9 downto 5)), 8), 2)
                      + to_unsigned(C_HFLOOR, 8);
            s_vthr <= shift_left(resize(unsigned(registers_in(1)(9 downto 5)), 8), 2)
                      + to_unsigned(C_VFLOOR, 8);
        end if;
    end process p_knobs;

    p_pix : process(clk)
        variable v_sum   : signed(14 downto 0);
        variable v_p10   : unsigned(9 downto 0);
        variable v_m8    : unsigned(7 downto 0);
        variable v_solid : std_logic;
        variable v_old   : std_logic;
        variable v_oc    : std_logic;
    begin
        if rising_edge(clk) then
            s_prev_hsync_n_p <= data_in.hsync_n;

            av(1) <= data_in.avid;
            for i in 2 to 12 loop
                av(i) <= av(i - 1);
            end loop;
            if data_in.avid = '1' then
                s_seen <= '1';
            end if;

            -- S1
            if data_in.avid = '1' then
                a1_c <= signed(resize(unsigned(data_in.y), 11))
                        - signed(resize(s_pivot, 11));
            end if;

            -- S2
            if av(1) = '1' then
                a2_prod <= a1_c * signed('0' & std_logic_vector(s_contrast_gain));
            end if;

            -- S3: shift back, recenter, clamp; the clean path takes the
            -- 8-bit value before the posterize
            if av(2) = '1' then
                v_sum := resize(shift_right(a2_prod, 7), 15)
                         + signed(resize(s_pivot, 15));
                if v_sum < 0 then
                    v_p10 := (others => '0');
                elsif v_sum > 1023 then
                    v_p10 := (others => '1');
                else
                    v_p10 := unsigned(std_logic_vector(v_sum(9 downto 0)));
                end if;
                a3_u8 <= v_p10(9 downto 2);
                v_p10 := v_p10 and unsigned(s_poster_mask);
                a3_y8 <= v_p10(9 downto 2);
                lrx   <= lrx + 1;
            end if;

            -- S4
            if av(3) = '1' then
                qr1 <= unsigned(q1);
                qr2 <= unsigned(q2);
                qr3 <= unsigned(q3);
                qr4 <= unsigned(q4);
                y8d <= a3_y8;
                lwx <= lwx + 1;
            end if;

            -- S5
            if av(4) = '1' then
                ga <= resize(y8d, 10)
                      + shift_left(resize(qr1, 10), 1)
                      + resize(qr2, 10);
                gb <= resize(qr1, 10)
                      + shift_left(resize(qr2, 10), 1)
                      + resize(qr3, 10);
                gc <= resize(qr2, 10)
                      + shift_left(resize(qr3, 10), 1)
                      + resize(qr4, 10);
                ga1 <= ga;  ga2 <= ga1;
                gb1 <= gb;  gb2 <= gb1;
                gc1 <= gc;  gc2 <= gc1;
                q1d <= qr1;  q1e <= q1d;
                q2d <= qr2;  q2e <= q2d;
                q3d <= qr3;  q3e <= q3d;
            end if;

            -- S6
            if av(5) = '1' then
                if s_sw_smooth = '1' then
                    e2 <= resize(shift_right(resize(ga2, 12)
                              + shift_left(resize(ga1, 12), 1)
                              + resize(ga, 12), 4), 8);
                    e1 <= resize(shift_right(resize(gb2, 12)
                              + shift_left(resize(gb1, 12), 1)
                              + resize(gb, 12), 4), 8);
                    e0 <= resize(shift_right(resize(gc2, 12)
                              + shift_left(resize(gc1, 12), 1)
                              + resize(gc, 12), 4), 8);
                else
                    e2 <= q1e;
                    e1 <= q2e;
                    e0 <= q3e;
                end if;
            end if;

            -- S7
            if av(6) = '1' then
                ss <= resize(e0, 10) + shift_left(resize(e1, 10), 1)
                      + resize(e2, 10);
                dy <= signed(resize(e0, 9)) - signed(resize(e2, 9));
                ss1 <= ss;  ss2 <= ss1;
                dy1 <= dy;  dy2 <= dy1;
            end if;

            -- S8
            if av(7) = '1' then
                s_gx <= signed(resize(ss, 12)) - signed(resize(ss2, 12));
                s_gy <= resize(dy, 12) + shift_left(resize(dy1, 12), 1)
                        + resize(dy2, 12);
            end if;

            -- S9
            if av(8) = '1' then
                s_mag <= resize(f_absu(s_gx), 12) + resize(f_absu(s_gy), 12);
            end if;

            -- S10
            if av(9) = '1' then
                v_m8 := f_c255(shift_right(s_mag, 3));
                if s_aline < 5 or cbx < 10 then
                    v_m8 := (others => '0');
                end if;
                s_mag8 <= v_m8;
                cbx <= cbx + 1;
            end if;

            -- S11
            if av(10) = '1' then
                if s_mag8 > s_thr then
                    s_eb <= '1';
                else
                    s_eb <= '0';
                end if;
                ebr <= ebr + 1;
            end if;

            -- S12: v1.1.2 solidify + min-run, or the clean trigger: a
            -- level crossing, a cap bit on this row or either row above.
            if av(11) = '1' then
                v_solid := s_eb or eq1(0) or eq2(0);
                if s_aline < 5 then
                    v_solid := '0';
                end if;
                v_old := '0';
                if v_solid = '1' then
                    if s_run_count >= s_min_run_m1 then
                        v_old := '1';
                    end if;
                    if s_run_count < 31 then
                        s_run_count <= s_run_count + 1;
                    end if;
                else
                    s_run_count <= (others => '0');
                end if;
                v_oc := c11_hx or c11_veff or eq1(0) or eq2(0);
                if s_aline < 2 then
                    v_oc := '0';
                end if;
                if s_clean = '1' then
                    s_edge_bit <= v_oc;
                else
                    s_edge_bit <= v_old;
                end if;
                -- light to dark? taken from whichever edge triggered
                if c11_hx = '1' then
                    s_fall12 <= c11_hf;
                elsif c11_veff = '1' then
                    s_fall12 <= c11_vf;
                elsif eq1(0) = '1' then
                    s_fall12 <= eq1(1);
                else
                    s_fall12 <= eq2(1);
                end if;
                s_hx12 <= c11_hx;
                s_al12 <= c11_al;
                ebw <= ebw + 1;
            else
                s_edge_bit <= '0';
            end if;

            if data_in.hsync_n = '0' and s_prev_hsync_n_p = '1' then
                lrx <= (others => '0');
                lwx <= (others => '0');
                ebr <= (others => '0');
                ebw <= (others => '0');
                cbx <= (others => '0');
                s_run_count <= (others => '0');
                if s_seen = '1' then
                    s_seen <= '0';
                    if s_aline < 1000 then
                        s_aline <= s_aline + 1;
                    end if;
                else
                    s_aline <= (others => '0');
                end if;
            end if;

            if data_in.hsync_n = '0' and s_prev_hsync_n_p = '1'
               and s_seen = '0' then
                s_ctl_latch <= '1';
            else
                s_ctl_latch <= '0';
            end if;
        end if;
    end process p_pix;

    ----------------------------------------------------------------------------
    -- Clean path: tone filter and edge decisions.
    --   stage 3  : 8-px cell sums (lwx is the stage-3 column); h2 = smoothed
    --              tone of the stage-3 pixel
    --   4..8     : vertical update: register the RAM B read, (sum*32 - old),
    --              >> vsh, add (row 0 loads the sum), write both copies
    --   address  : p_xin counts the input; read cell (x + lead) >> 3, clamped
    --              to the last cell the previous line updated; cell 0 in
    --              blanking, so the poles settle on the line's first cell
    --   4..11    : crossings / slopes / sub-pixel weight / caps
    ----------------------------------------------------------------------------
    p_clean : process(clk)
        variable v1, v2  : unsigned(16 downto 0);
        variable v_q, v_qp, v_qu : unsigned(7 downto 0);
        variable v_n     : unsigned(15 downto 0);
        variable v_d     : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            -- input column counter (the pixel at data_in)
            if data_in.hsync_n = '0' and s_prev_hsync_n_p = '1' then
                p_xin        <= (others => '0');
                c_lastc_prev <= c_lastc;
            elsif data_in.avid = '1' then
                p_xin <= p_xin + 1;
            end if;

            -- stage 3: cell sums of the pre-posterize luma
            u_go <= '0';
            if av(3) = '1' then
                if lwx(2 downto 0) = "000" then
                    u_acc <= resize(a3_u8, 11);
                else
                    u_acc <= u_acc + resize(a3_u8, 11);
                end if;
                if lwx(2 downto 0) = "111" then
                    u_sum   <= u_acc + resize(a3_u8, 11);
                    u_go    <= '1';
                    u_cell  <= lwx(10 downto 3);
                    c_lastc <= lwx(10 downto 3);
                end if;
            end if;

            -- vertical update: q_b holds the cell's state (read at its
            -- eighth pixel); land it in fabric first
            u4_old  <= unsigned(q_b);
            u4_sum  <= u_sum;
            u4_go   <= u_go;
            u4_cell <= u_cell;
            if s_aline = 0 then
                u4_row0 <= '1';
            else
                u4_row0 <= '0';
            end if;

            u5_tgt  <= shift_left(resize(u4_sum, 16), 5);
            u5_diff <= signed(resize(shift_left(resize(u4_sum, 16), 5), 18))
                       - signed(resize(u4_old, 18));
            u5_old  <= u4_old;
            u5_go   <= u4_go;
            u5_cell <= u4_cell;
            u5_row0 <= u4_row0;

            u6_ds   <= f_sra18(u5_diff, s_vsh);
            u6_old  <= u5_old;
            u6_tgt  <= u5_tgt;
            u6_go   <= u5_go;
            u6_cell <= u5_cell;
            u6_row0 <= u5_row0;

            if u6_row0 = '1' then
                c_wd <= std_logic_vector(u6_tgt);
            else
                c_wd <= std_logic_vector(resize(unsigned(
                            signed(resize(u6_old, 18)) + u6_ds), 16));
            end if;
            c_we <= u6_go;
            c_wa <= u6_cell;

            -- pixel side: read-ahead address (sum, then clamp), RAM A read,
            -- fabric register, pre-shift, two one-poles
            a_sum <= resize(p_xin, 12) + resize(s_lead, 12);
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
            v1 := resize(h1, 17) + resize(a_lvs, 17)
                  - resize(f_shr16(h1, s_hsh), 17);
            h1 <= v1(15 downto 0);
            v2 := resize(h2, 17) + resize(f_shr16(h1, s_hsh), 17)
                  - resize(f_shr16(h2, s_hsh), 17);
            h2 <= v2(15 downto 0);

            -- stage 4: this pixel's tone and the one before it
            c4_h  <= h2;
            c4_hp <= c4_h;

            -- stage 5: level changes across (vs the previous pixel) and
            -- down (vs the row above, from lb1), slopes, remainder
            v_q  := c4_h(15 downto 8) and s_qmask;
            v_qp := c4_hp(15 downto 8) and s_qmask;
            v_qu := qr1 and s_qmask;
            c5_hx <= '0';
            c5_vx <= '0';
            if av(4) = '1' and s_aline >= 2 then
                if v_q /= v_qp then
                    c5_hx <= '1';
                end if;
                if v_q /= v_qu then
                    c5_vx <= '1';
                end if;
            end if;
            c5_d   <= signed(resize(c4_h, 17)) - signed(resize(c4_hp, 17));
            c5_rem <= c4_h and s_lmask;
            if c4_h(15 downto 8) >= qr1 then
                c5_adv <= c4_h(15 downto 8) - qr1;
                c5_vf  <= '0';
            else
                c5_vf  <= '1';
                c5_adv <= qr1 - c4_h(15 downto 8);
            end if;

            -- stage 6: |d|, distance past the crossed boundary, |dv| scaled
            c6_hf <= c5_d(16);
            c6_vf <= c5_vf;
            c6_hx <= c5_hx;
            c6_vx <= c5_vx;
            if c5_d(16) = '1' then
                v_d   := -c5_d;
                c6_ad <= unsigned(v_d(15 downto 0));
                v_n   := c5_rem xor s_lmask;     -- falling: up to the boundary
            else
                c6_ad <= unsigned(c5_d(15 downto 0));
                v_n   := c5_rem;                 -- rising: past the boundary
            end if;
            c6_n4 <= v_n(15 downto 4);
            c6_vn <= f_vnorm(c5_adv, s_vsh);

            -- stage 7: vertical slope gate; horizontal slope normalised
            c7_hf <= c6_hf;
            c7_vf <= c6_vf;
            c7_hx <= c6_hx;
            if c6_vx = '1' and c6_vn >= s_vthr then
                c7_vxg <= '1';
            else
                c7_vxg <= '0';
            end if;
            c7_d4 <= c6_ad(15 downto 4);
            c7_hn <= f_hnorm(c6_ad, s_hsh);
            c7_n4 <= c6_n4;

            -- stage 8: horizontal slope gate; 1/3/5/7 x d for the weight;
            -- cap window (5 px of gated vertical changes)
            if c7_hx = '1' and c7_hn >= s_hthr then
                c8_hxg <= '1';
            else
                c8_hxg <= '0';
            end if;
            c8_w  <= c8_w(3 downto 0) & c7_vxg;
            c8_vf <= c8_vf(1 downto 0) & c7_vf;
            c8_hf <= c7_hf;
            c8_d1 <= resize(c7_d4, 15);
            c8_d3 <= resize(c7_d4, 15) + shift_left(resize(c7_d4, 15), 1);
            c8_d5 <= resize(c7_d4, 15) + shift_left(resize(c7_d4, 15), 2);
            c8_d7 <= shift_left(resize(c7_d4, 15), 3) - resize(c7_d4, 15);
            c8_n8 <= shift_left(resize(c7_n4, 15), 3);

            -- stage 9: sub-pixel weight = round(4 n / d) (thermometer)
            c9_hx <= c8_hxg;
            c9_hf <= c8_hf;
            if c8_n8 >= c8_d7 then
                c9_al <= "100";
            elsif c8_n8 >= c8_d5 then
                c9_al <= "011";
            elsif c8_n8 >= c8_d3 then
                c9_al <= "010";
            elsif c8_n8 >= c8_d1 then
                c9_al <= "001";
            else
                c9_al <= "000";
            end if;

            -- stages 10-11: align with the cap decision; a cap bit is a
            -- vertical change inside a run of 3+ (window centre = stage 10)
            c10_hf <= c9_hf;
            c11_hf <= c10_hf;
            c11_vf <= c8_vf(2);
            c10_hx <= c9_hx;
            c10_al <= c9_al;
            c11_hx <= c10_hx;
            c11_al <= c10_al;
            c11_veff <= c8_w(2) and ((c8_w(4) and c8_w(3))
                                     or (c8_w(3) and c8_w(1))
                                     or (c8_w(1) and c8_w(0)));
        end if;
    end process p_clean;

    p_csa : process(clk)
    begin
        if rising_edge(clk) then
            q_a <= csa(to_integer(a_ra));
            if c_we = '1' then
                csa(to_integer(c_wa)) <= c_wd;
            end if;
        end if;
    end process p_csa;

    p_csb : process(clk)
    begin
        if rising_edge(clk) then
            q_b <= csb(to_integer(lwx(10 downto 3)));
            if c_we = '1' then
                csb(to_integer(c_wa)) <= c_wd;
            end if;
        end if;
    end process p_csb;

    ----------------------------------------------------------------------------
    -- Luma line buffers. lb1's write data is the posterized luma (Off) or
    -- the smoothed tone's top 8 bits (Clean): one write statement.
    ----------------------------------------------------------------------------
    s_lb1_d <= std_logic_vector(h2(15 downto 8)) when s_clean = '1'
               else std_logic_vector(a3_y8);

    p_lb1 : process(clk)
    begin
        if rising_edge(clk) then
            q1 <= lb1(to_integer(lrx));
            if av(3) = '1' then
                lb1(to_integer(lwx)) <= s_lb1_d;
            end if;
        end if;
    end process p_lb1;

    p_lb2 : process(clk)
    begin
        if rising_edge(clk) then
            q2 <= lb2(to_integer(lrx));
            if av(3) = '1' then
                lb2(to_integer(lwx)) <= q1;
            end if;
        end if;
    end process p_lb2;

    p_lb3 : process(clk)
    begin
        if rising_edge(clk) then
            q3 <= lb3(to_integer(lrx));
            if av(3) = '1' then
                lb3(to_integer(lwx)) <= q2;
            end if;
        end if;
    end process p_lb3;

    p_lb4 : process(clk)
    begin
        if rising_edge(clk) then
            q4 <= lb4(to_integer(lrx));
            if av(3) = '1' then
                lb4(to_integer(lwx)) <= q3;
            end if;
        end if;
    end process p_lb4;

    ----------------------------------------------------------------------------
    -- Solidify bit line buffers: the Sobel edge bit (Off) or the cap bit
    -- (Clean) of the previous line (elb1) and the line before (elb2).
    ----------------------------------------------------------------------------
    s_elb_d <= c11_vf & c11_veff when s_clean = '1' else '0' & s_eb;

    p_elb1 : process(clk)
    begin
        if rising_edge(clk) then
            eq1 <= elb1(to_integer(ebr));
            if av(11) = '1' then
                elb1(to_integer(ebw)) <= s_elb_d;
            end if;
        end if;
    end process p_elb1;

    p_elb2 : process(clk)
    begin
        if rising_edge(clk) then
            eq2 <= elb2(to_integer(ebr));
            if av(11) = '1' then
                elb2(to_integer(ebw)) <= eq1;
            end if;
        end if;
    end process p_elb2;

    ----------------------------------------------------------------------------
    -- Curve: per-band effective widths (unchanged from v1.1.2).
    ----------------------------------------------------------------------------
    p_curve : process(clk)
        variable v_w : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            case to_integer(unsigned(registers_in(8)(3 downto 0))) is
                when 0 | 4 | 8 | 12 => s_xcls <= "10";  -- SD: x step 2.0
                when 5 | 6 | 14     => s_xcls <= "01";  -- 720p: x step 1.5
                when others         => s_xcls <= "00";  -- 1080p/i: 1.0
            end case;

            r_k   <= s_knob_width;
            r_ksq <= r_k * r_k;
            r_bw  <= resize(r_ksq(19 downto 13), 8) + to_unsigned(1, 8);

            if s_sw_curve_en = '0' or s_ccnt = 7 then
                case s_xcls is
                    when "01"   => s_coef <= C_CURVE720(7);
                    when "10"   => s_coef <= C_CURVESD(7);
                    when others => s_coef <= to_unsigned(256, 9);
                end case;
            else
                case s_xcls is
                    when "01"   => s_coef <= C_CURVE720(to_integer(s_ccnt));
                    when "10"   => s_coef <= C_CURVESD(to_integer(s_ccnt));
                    when others => s_coef <= C_CURVE(to_integer(s_ccnt));
                end case;
            end if;
            s_ccnt_d1 <= s_ccnt;
            s_ccnt    <= s_ccnt + 1;

            s_cprod   <= r_bw * s_coef;
            s_ccnt_d2 <= s_ccnt_d1;

            if s_xcls = "00" then
                s_cprod_r <= s_cprod;
            else
                s_cprod_r <= s_cprod + to_unsigned(128, 17);
            end if;
            s_ccnt_d3 <= s_ccnt_d2;

            v_w := resize(shift_right(s_cprod_r, 8), 9);
            if v_w = 0 then
                v_w := to_unsigned(1, 9);
            end if;
            s_sizes_m1(to_integer(s_ccnt_d3)) <= resize(v_w - 1, 8);
        end if;
    end process p_curve;

    ----------------------------------------------------------------------------
    -- Rainbow band state machine (v1.1.2), plus the sub-pixel weight s_al
    -- (cur band vs the previous pixel's band, in quarters):
    --   crossing trigger -> red, weight = the crossing's own (latched)
    --   other trigger    -> red, weight 4 (hard)
    --   band advance     -> next band, weight = the latched weight
    --   otherwise        -> weight 4
    -- Off mode never latches anything but 4, so it draws exactly v1.1.2.
    ----------------------------------------------------------------------------
    p_band : process(clk)
    begin
        if rising_edge(clk) then
            s_prev_hsync_n <= data_in.hsync_n;

            if data_in.hsync_n = '0' and s_prev_hsync_n = '1' then
                s_band_idx   <= "111";
                s_col_idx    <= "111";
                s_band_pixel <= (others => '0');
                s_al         <= "100";
                s_alat       <= "100";
            elsif av(12) = '1' then
                if s_edge_bit = '1' then
                    s_band_idx   <= (others => '0');
                    if s_split = '1' and s_fall12 = '1' then
                        s_col_idx <= "011";              -- green, blue ... yellow
                    else
                        s_col_idx <= "000";              -- red, orange ... violet
                    end if;
                    s_band_pixel <= (others => '0');
                    if s_clean = '1' and s_hx12 = '1' then
                        s_al   <= s_al12;
                        s_alat <= s_al12;
                    else
                        s_al   <= "100";
                        s_alat <= "100";
                    end if;
                elsif resize(s_band_pixel, 8) >= s_sizes_m1(to_integer(s_band_idx)) then
                    s_band_pixel <= (others => '0');
                    if s_band_idx /= "111" then
                        s_band_idx <= s_band_idx + 1;
                        if s_band_idx = 6 then
                            s_col_idx <= "111";
                        elsif s_col_idx = 6 then
                            s_col_idx <= "000";
                        else
                            s_col_idx <= s_col_idx + 1;
                        end if;
                        s_al       <= s_alat;
                    else
                        s_al <= "100";
                    end if;
                else
                    s_band_pixel <= s_band_pixel + 1;
                    s_al         <= "100";
                end if;
            else
                s_al <= "100";
            end if;
        end if;
    end process p_band;

    ----------------------------------------------------------------------------
    -- Raw video (key), matte and sync delays
    ----------------------------------------------------------------------------
    p_video_delay : process(clk)
    begin
        if rising_edge(clk) then
            s_y_in_sr(0) <= data_in.y;
            s_u_in_sr(0) <= data_in.u;
            s_v_in_sr(0) <= data_in.v;
            for i in 1 to C_VID_LEN - 1 loop
                s_y_in_sr(i) <= s_y_in_sr(i - 1);
                s_u_in_sr(i) <= s_u_in_sr(i - 1);
                s_v_in_sr(i) <= s_v_in_sr(i - 1);
            end loop;
            if s_clean = '1' then
                s_matte_sr(0) <= h2(15);
            else
                s_matte_sr(0) <= a3_y8(7);
            end if;
            for i in 1 to C_MATTE_LEN - 1 loop
                s_matte_sr(i) <= s_matte_sr(i - 1);
            end loop;
        end if;
    end process p_video_delay;

    p_sync_delay : process(clk)
    begin
        if rising_edge(clk) then
            s_avid_sr    <= s_avid_sr   (C_SR_LEN - 2 downto 0) & data_in.avid;
            s_hsync_n_sr <= s_hsync_n_sr(C_SR_LEN - 2 downto 0) & data_in.hsync_n;
            s_vsync_n_sr <= s_vsync_n_sr(C_SR_LEN - 2 downto 0) & data_in.vsync_n;
            s_field_n_sr <= s_field_n_sr(C_SR_LEN - 2 downto 0) & data_in.field_n;
        end if;
    end process p_sync_delay;

    ----------------------------------------------------------------------------
    -- Colour remap table (unchanged from v1.1.2)
    ----------------------------------------------------------------------------
    p_cmap : process(clk)
        variable v_k7 : unsigned(12 downto 0);
        variable v_s  : integer range 0 to 13;
        variable v_b  : integer range -1 to 13;
    begin
        if rising_edge(clk) then
            v_k7 := shift_left(resize(s_knob_color, 13), 3)
                    - resize(s_knob_color, 13);              -- knob * 7
            for i in 0 to 6 loop
                if s_sw_reverse = '1' then
                    v_s := (6 - i) + to_integer(v_k7(12 downto 10));
                else
                    v_s := i + to_integer(v_k7(12 downto 10));
                end if;
                if v_s > 6 then
                    v_s := v_s - 7;
                end if;
                s_cmap(i) <= to_unsigned(v_s, 3);
            end loop;
            s_cmap(7) <= "111";
            s_kblend  <= v_k7(9 downto 2);

            if s_scheme /= 0 then
                v_b := to_integer(s_scheme) - 1;
                s_base_sel <= to_unsigned(v_b, 3);
            else
                s_base_sel <= (others => '0');
            end if;

            if s_knob_color >= 512 then
                s_ptw    <= '1';
                s_pdepth <= resize(shift_right(s_knob_color - to_unsigned(512, 10), 1), 9);
            else
                s_ptw    <= '0';
                s_pdepth <= resize(shift_right(to_unsigned(512, 10) - s_knob_color, 1), 9);
            end if;
        end if;
    end process p_cmap;

    ----------------------------------------------------------------------------
    -- Palette engine: band by band, colour = from x (256 - w) + to x w.
    --   Rainbow : from = the band's colour, to = the next one round the
    --             wheel, w = where K1 stands between them (one turn = 7)
    --   mono    : from = the K6 colour, to = black or white, w = the K1 fade
    --             depth x the band's place in the trail
    --   band 7  : black
    ----------------------------------------------------------------------------
    p_pal : process(clk)
        variable v_band : unsigned(2 downto 0);
        variable v_sel  : unsigned(2 downto 0);
        variable v_f    : integer range 0 to 6;
        variable v_w    : unsigned(8 downto 0);
        variable v_y    : unsigned(18 downto 0);
        variable v_c    : signed(20 downto 0);
    begin
        if rising_edge(clk) then
            -- a: colour of this half, fade place of the band
            v_band := s_pcnt(3 downto 1);
            if s_scheme = 0 then
                v_sel := s_cmap(to_integer(v_band));
                if s_pcnt(0) = '1' and v_band /= 7 then
                    if v_sel = 6 then
                        v_sel := "000";
                    else
                        v_sel := v_sel + 1;
                    end if;
                end if;
            elsif s_pcnt(0) = '1' then
                v_sel := "111";
            else
                v_sel := s_base_sel;
            end if;
            s_pby <= C_PAL_Y(to_integer(v_sel));
            s_pbu <= signed(resize(C_PAL_U(to_integer(v_sel)), 11))
                     - to_signed(512, 11);
            s_pbv <= signed(resize(C_PAL_V(to_integer(v_sel)), 11))
                     - to_signed(512, 11);
            if s_scheme /= 0 and s_ptw = '1' and s_pcnt(0) = '1' and v_band /= 7 then
                s_pby <= to_unsigned(960, 10);           -- towards white
            end if;
            if v_band = 7 then
                v_f := 0;
            elsif s_sw_reverse = '1' then
                v_f := 6 - to_integer(v_band);
            else
                v_f := to_integer(v_band);
            end if;
            s_pf      <= C_FADE(v_f);
            s_pcnt_d1 <= s_pcnt;
            s_pcnt    <= s_pcnt + 1;

            -- b: mono fade = depth x place
            s_pwp    <= s_pdepth * s_pf;
            s_pby_d1 <= s_pby;  s_pbu_d1 <= s_pbu;  s_pbv_d1 <= s_pbv;
            s_pcnt_d2 <= s_pcnt_d1;

            -- c: this half's weight
            if s_pcnt_d2(3 downto 1) = 7 then
                v_w := to_unsigned(256, 9);
            elsif s_scheme = 0 then
                v_w := '0' & s_kblend;
            else
                v_w := '0' & s_pwp(15 downto 8);
            end if;
            if s_pcnt_d2(0) = '0' then
                v_w := to_unsigned(256, 9) - v_w;
            end if;
            s_pw     <= v_w;
            s_pby_d2 <= s_pby_d1;  s_pbu_d2 <= s_pbu_d1;  s_pbv_d2 <= s_pbv_d1;
            s_pcnt_d3 <= s_pcnt_d2;

            -- d: products
            s_ply <= s_pby_d2 * s_pw;
            s_plu <= s_pbu_d2 * signed('0' & std_logic_vector(s_pw));
            s_plv <= s_pbv_d2 * signed('0' & std_logic_vector(s_pw));
            s_pcnt_d4 <= s_pcnt_d3;

            -- e: both halves together (valid while the second one is in d)
            s_ply_d1 <= s_ply;  s_plu_d1 <= s_plu;  s_plv_d1 <= s_plv;
            v_y   := s_ply_d1 + s_ply;
            s_psy <= v_y(17 downto 8);
            v_c   := s_plu_d1 + s_plu;                   -- +512 = top bit flipped
            s_psu <= unsigned((not v_c(17)) & v_c(16 downto 8));
            v_c   := s_plv_d1 + s_plv;
            s_psv <= unsigned((not v_c(17)) & v_c(16 downto 8));
            s_pcnt_d5 <= s_pcnt_d4;

            -- f: store
            if s_pcnt_d5(0) = '1' then
                s_pal_y(to_integer(s_pcnt_d5(3 downto 1))) <= s_psy;
                s_pal_u(to_integer(s_pcnt_d5(3 downto 1))) <= s_psu;
                s_pal_v(to_integer(s_pcnt_d5(3 downto 1))) <= s_psv;
            end if;
        end if;
    end process p_pal;

    ----------------------------------------------------------------------------
    -- Clean output avid (see header): g_ph = hsync->avid-rise parity of this
    -- line, g_par = the voted usual parity, g_sel = this line is off-parity.
    ----------------------------------------------------------------------------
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
            if g_avr = '1' and g_arm = '1' then
                g_arm <= '0';
                g_sel <= g_ph xor g_par;
                if g_ph = '1' then
                    if g_pc /= 15 then g_pc <= g_pc + 1; end if;
                else
                    if g_pc /= 0 then g_pc <= g_pc - 1; end if;
                end if;
            end if;
            if g_pc = 15 then
                g_par <= '1';
            elsif g_pc = 0 then
                g_par <= '0';
            end if;
        end if;
    end process p_gavid;

    ----------------------------------------------------------------------------
    -- Output: palette fetch (cur, and the previous pixel's colour as prev),
    -- sub-pixel blend in quarters as (A + B) / 2 with A, B from
    -- {prev, (prev + cur) / 2, cur}, then [1 2 1] = [1 1] * [1 1] (Clean
    -- only), video key, blanking gate, output register.
    ----------------------------------------------------------------------------
    p_out : process(clk)
        variable v_ay, v_au, v_av : unsigned(9 downto 0);
        variable v_by, v_bu, v_bv : unsigned(9 downto 0);
        variable v_matte : std_logic;
        variable v_key   : boolean;
        variable v_act   : std_logic;
        variable v_avo   : std_logic;
    begin
        if rising_edge(clk) then
            -- 14: fetch
            o14_cy <= s_pal_y(to_integer(s_col_idx));
            o14_cu <= s_pal_u(to_integer(s_col_idx));
            o14_cv <= s_pal_v(to_integer(s_col_idx));
            o14_py <= o14_cy;
            o14_pu <= o14_cu;
            o14_pv <= o14_cv;
            o14_al <= s_al;
            if s_band_idx = "111" then
                o14_b7 <= '1';
            else
                o14_b7 <= '0';
            end if;

            -- 15: pair average
            o15_my <= resize(shift_right(resize(o14_py, 11) + resize(o14_cy, 11), 1), 10);
            o15_mu <= resize(shift_right(resize(o14_pu, 11) + resize(o14_cu, 11), 1), 10);
            o15_mv <= resize(shift_right(resize(o14_pv, 11) + resize(o14_cv, 11), 1), 10);
            o15_py <= o14_py;  o15_pu <= o14_pu;  o15_pv <= o14_pv;
            o15_cy <= o14_cy;  o15_cu <= o14_cu;  o15_cv <= o14_cv;
            o15_al <= o14_al;
            o15_b7 <= o14_b7;

            -- 16: blend
            case to_integer(o15_al) is
                when 0 =>
                    v_ay := o15_py;  v_au := o15_pu;  v_av := o15_pv;
                    v_by := o15_py;  v_bu := o15_pu;  v_bv := o15_pv;
                when 1 =>
                    v_ay := o15_py;  v_au := o15_pu;  v_av := o15_pv;
                    v_by := o15_my;  v_bu := o15_mu;  v_bv := o15_mv;
                when 2 =>
                    v_ay := o15_py;  v_au := o15_pu;  v_av := o15_pv;
                    v_by := o15_cy;  v_bu := o15_cu;  v_bv := o15_cv;
                when 3 =>
                    v_ay := o15_cy;  v_au := o15_cu;  v_av := o15_cv;
                    v_by := o15_my;  v_bu := o15_mu;  v_bv := o15_mv;
                when others =>
                    v_ay := o15_cy;  v_au := o15_cu;  v_av := o15_cv;
                    v_by := o15_cy;  v_bu := o15_cu;  v_bv := o15_cv;
            end case;
            o16_by <= resize(shift_right(resize(v_ay, 11) + resize(v_by, 11), 1), 10);
            o16_bu <= resize(shift_right(resize(v_au, 11) + resize(v_bu, 11), 1), 10);
            o16_bv <= resize(shift_right(resize(v_av, 11) + resize(v_bv, 11), 1), 10);
            o16_b7 <= o15_b7;

            -- 17: pair sums for the [1 2 1] (this + previous pixel)
            o17_w1y <= o16_by;  o17_w1u <= o16_bu;  o17_w1v <= o16_bv;
            o17_w2y <= o17_w1y; o17_w2u <= o17_w1u; o17_w2v <= o17_w1v;
            o17_sy  <= resize(o16_by, 11) + resize(o17_w1y, 11);
            o17_su  <= resize(o16_bu, 11) + resize(o17_w1u, 11);
            o17_sv  <= resize(o16_bv, 11) + resize(o17_w1v, 11);
            o17_spy <= o17_sy;  o17_spu <= o17_su;  o17_spv <= o17_sv;
            o17_b7  <= o16_b7;
            o18_b7  <= o17_b7;

            -- 19: conditioned colour, centred on the previous pixel (Off:
            -- that pixel unfiltered)
            if s_clean = '1' then
                o19_cy <= resize(shift_right(resize(o17_sy, 12) + resize(o17_spy, 12), 2), 10);
                o19_cu <= resize(shift_right(resize(o17_su, 12) + resize(o17_spu, 12), 2), 10);
                o19_cv <= resize(shift_right(resize(o17_sv, 12) + resize(o17_spv, 12), 2), 10);
            else
                o19_cy <= o17_w2y;
                o19_cu <= o17_w2u;
                o19_cv <= o17_w2v;
            end if;
            o19_b7 <= o18_b7;

            -- 20: video key, blanking gate, output register. The key's raw
            -- video is 16 deep at data_out (4 px ahead of the trails, as the
            -- v1.1.2 depth is kept); Off's matte lines up with that video,
            -- Clean's with the smoothed tone (the trails' own frame).
            if s_clean = '1' then
                v_matte := s_matte_sr(15);
            else
                v_matte := s_matte_sr(11);
            end if;
            v_key := s_sw_video_key = '1'
                     and (o19_b7 = '1' or (s_sw_key_over = '1' and v_matte = '1'));
            v_act := s_avid_sr(18);
            if s_clean = '1' and g_sel = '1' then
                v_avo := s_avid_sr(19);
            else
                v_avo := s_avid_sr(18);
            end if;
            if v_act = '0' or v_avo = '0' then
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            elsif v_key then
                s_out.y <= s_y_in_sr(14);
                s_out.u <= s_u_in_sr(14);
                s_out.v <= s_v_in_sr(14);
            else
                s_out.y <= std_logic_vector(o19_cy);
                s_out.u <= std_logic_vector(o19_cu);
                s_out.v <= std_logic_vector(o19_cv);
            end if;
            s_out.avid    <= v_avo;
            s_out.hsync_n <= s_hsync_n_sr(18);
            s_out.vsync_n <= s_vsync_n_sr(18);
            s_out.field_n <= s_field_n_sr(18);
        end if;
    end process p_out;

    data_out <= s_out;

end prism;
