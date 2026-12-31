-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- This file is part of Videomancer Community Programs.
-- See LICENSE file in the repository root for full license text.
--
-- Flutter: catalogue combo #60 (seed 20260921) -- magnetic warp (wobble)
-- + posterization (bit-depth reduction per channel).  Three knobs each;
-- the switches and the slider decide how they combine.
--
--   K1 Wobble   displacement amplitude (+-255 px at 1080p; scaled per mode)
--   K2 Waves    vertical wavelength (phase step per line, squared; glided)
--   K3 Speed    wobble speed, bipolar, squared (centre deadband); the same
--               in every video format
--   K4 Luma     luma levels 2, 3, 4, 6, 8, 12, 16, full -- also the wobble
--               bands: each posterized level slides as one band
--   K5 Chroma   chroma levels 2, 3, 4, 6, 8, 12, 16, full
--   K6 Spread   per-band phase (or amplitude) spread
--
--   S7  Bands   bands differ in phase / in amplitude
--   S8  Wave    smooth sine / snapped (flat-topped) wave
--   S9  Chroma  chroma wobbles with luma / a quarter wave apart (fringes)
--   S10 Edges   outside the line: edge fill / mirrored
--   S11 Dither  plain quantizer / 2x2 dithered quantizer
--   P12 Twist   horizontal phase term (glided): 0 = pure line wobble,
--               up = 2-D ripple
--
-- Tone filter (p_flt, stages 2..5): bands and colour levels are picked from
-- a smoothed copy of the picture, so camera grain does not crumble them.
-- Y, U and V are averaged over cells (8 px, SD 4), each cell slewed down the
-- screen by a one-pole (1/4 a line, 1/2 where a line is over 1.5 virtual
-- lines) in one block-RAM word, and drawn as straight lines between the cell
-- centres.  The state is that of the line above, so nothing has to be looked
-- ahead.  A pixel further from the smoothed copy than a limit (by levels)
-- keeps its own value: real edges stay sharp.  Every cell reloads the line,
-- so there is no running sum to drift.
--
-- Posterize: on the write side, before the wobble.  Luma levels span the
-- video range (normalize (y-64)*1.168, level = t * N >> 10, table back to
-- 64..939: black 64 and white ~940 are always levels; full = the input).
-- Chroma is centred, |c - 512| through a table per level count (greys stay
-- grey), U and V in turn, one pair of pixels each: few levels = few and
-- strong colours, 16 levels = steps of 64.  The band of a pixel is its
-- luma level: level/N of a cycle (Phase) or level/(N-1) (Amp), times Spread.
--
-- Edge clamp: reads that leave the line, or land in its C_EDGE blanking
-- columns, take the line's own edge pixel -- the fill continues the colour
-- leading up to it, with no black seam.
--
-- HARDWARE CONTRACTS: blanking gate; one latency (24) in all modes; read
-- and write banks latched per line at the avid rise (the pipeline tail
-- runs past hsync on SD/PAL front porches); U/V swapped on rows whose
-- hsync->avid parity differs from the previous row's (each row replays
-- the row above -- drape v1.3); output conditioning ([1 2 1] on Y/U/V +
-- luma scaled to white ~777: the HD HDMI bar fix from damier v0.4.4 --
-- posterized steps are near-full-swing pixel edges that move every
-- frame); no_rw_check on every RAM (a bank is only ever read while the
-- other one is written; the write bank's read data is discarded).
--
-- Resolution scaling: the wobble lives on a virtual
-- 1080-line canvas, stepped per mode from the video timing ID
-- (registers_in(8)): K1's amplitude is 1080-line pixels (x 2/3 at 720p,
-- x 1/2 at SD, where 720 px span 1440 units), the Waves phase step per
-- field line is scaled by the virtual line step (1.5 at 720p, 1080/486 x 2
-- per 480i field line; a serial multiplier, once per frame) and the Twist
-- step per pixel by the virtual x step, so the ripple has the same size and
-- the same number of waves relative to the screen height in every mode.
-- At 1080p every step is exactly 1.0.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture flutter of program_top is
    -- data_in -> data_out latency in clocks, a multiple of 4 as the SDK
    -- requires; must match processing_delay_clks in the TOML.
    constant C_LAT : integer := 24;

    -- wave ROM: 0..255 the sine (-cos, index 0 = -255), 256..511 the same
    -- wave snapped flat (255 tanh(4s)/tanh(4)) for S8
    type t_wave_rom is array (0 to 511) of integer range -256 to 255;
    constant C_WAVE : t_wave_rom := (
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
        -250, -251, -252, -253, -254, -254, -255, -255,
        -255, -255, -255, -255, -255, -255, -255, -255,
        -255, -255, -255, -255, -255, -255, -255, -255,
        -255, -255, -255, -255, -255, -255, -255, -255,
        -255, -254, -254, -254, -254, -254, -254, -254,
        -253, -253, -253, -252, -252, -251, -251, -250,
        -249, -248, -247, -245, -244, -242, -239, -236,
        -232, -228, -223, -217, -210, -201, -191, -180,
        -167, -152, -135, -116,  -95,  -73,  -49,  -25,
           0,   25,   49,   73,   95,  116,  135,  152,
         167,  180,  191,  201,  210,  217,  223,  228,
         232,  236,  239,  242,  244,  245,  247,  248,
         249,  250,  251,  251,  252,  252,  253,  253,
         253,  254,  254,  254,  254,  254,  254,  254,
         255,  255,  255,  255,  255,  255,  255,  255,
         255,  255,  255,  255,  255,  255,  255,  255,
         255,  255,  255,  255,  255,  255,  255,  255,
         255,  255,  255,  255,  255,  255,  255,  255,
         255,  255,  255,  255,  255,  255,  255,  255,
         255,  255,  255,  255,  255,  255,  255,  255,
         255,  254,  254,  254,  254,  254,  254,  254,
         253,  253,  253,  252,  252,  251,  251,  250,
         249,  248,  247,  245,  244,  242,  239,  236,
         232,  228,  223,  217,  210,  201,  191,  180,
         167,  152,  135,  116,   95,   73,   49,   25,
           0,  -25,  -49,  -73,  -95, -116, -135, -152,
        -167, -180, -191, -201, -210, -217, -223, -228,
        -232, -236, -239, -242, -244, -245, -247, -248,
        -249, -250, -251, -251, -252, -252, -253, -253,
        -253, -254, -254, -254, -254, -254, -254, -254,
        -255, -255, -255, -255, -255, -255, -255, -255,
        -255, -255, -255, -255, -255, -255, -255, -255,
        -255, -255, -255, -255, -255, -255, -255, -255
    );

    type t_lb_y is array (0 to 2047) of std_logic_vector(9 downto 0);
    type t_lb_c is array (0 to 1023) of std_logic_vector(7 downto 0);
    signal lbY0, lbY1 : t_lb_y := (others => "0001000000");
    signal lbU0, lbU1 : t_lb_c := (others => x"80");
    signal lbV0, lbV1 : t_lb_c := (others => x"80");
    signal s_rdY0, s_rdY1 : std_logic_vector(9 downto 0) := (others => '0');
    signal s_rdU0, s_rdU1 : std_logic_vector(7 downto 0) := x"80";
    signal s_rdV0, s_rdV1 : std_logic_vector(7 downto 0) := x"80";
    attribute no_rw_check : boolean;
    attribute no_rw_check of lbY0 : signal is true;
    attribute no_rw_check of lbY1 : signal is true;
    attribute no_rw_check of lbU0 : signal is true;
    attribute no_rw_check of lbU1 : signal is true;
    attribute no_rw_check of lbV0 : signal is true;
    attribute no_rw_check of lbV1 : signal is true;

    signal s_k_amp, s_k_waves, s_k_speed, s_k_lbits, s_k_cbits, s_k_spread : unsigned(9 downto 0);
    signal s_sw_bandamp, s_sw_snap, s_sw_cquarter, s_sw_mirror, s_sw_dither : std_logic;
    signal s_p_twist : unsigned(9 downto 0);

    -- Resolution scaling: virtual 1080-line steps from the timing ID.  x step
    -- in half units per pixel (1080: 2, 720p: 3, SD: 4), y step Q4.8 per
    -- FIELD line (1080 / active lines, doubled for interlace).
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
    -- eighths of the wobble step per field: 1080p30 moves by whole steps, the
    -- other formats by as much less or more as they have more or fewer fields
    function f_fields(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 1 | 5 | 8 | 12 => return "01";    -- 50 fields a second: 5/8
            when 7 | 13         => return "10";    -- 30: 8/8
            when 3 | 9 | 11     => return "11";    -- 24, 25: 10/8
            when others         => return "00";    -- 60: 4/8
        end case;
    end function;
    signal s_flds : unsigned(1 downto 0) := "10";
    signal s_vxs : unsigned(2 downto 0)  := to_unsigned(2, 3);
    signal s_vys : unsigned(11 downto 0) := to_unsigned(256, 12);
    -- K1 in 1080-line px -> real px: x 2/3 at 720p ((a*171 + 128) >> 8), x 1/2 at SD
    signal s_amp_k  : unsigned(7 downto 0) := (others => '0');
    signal s_a168, s_a3r : unsigned(15 downto 0) := (others => '0');
    -- Waves line step = (glided Waves * y step) >> 10, on a free-running
    -- 16-clock serial multiplier (both operands change only at vsync)
    signal s_sm_cnt : unsigned(3 downto 0) := (others => '0');
    signal s_sm_a   : unsigned(13 downto 0) := (others => '0');
    signal s_sm_b   : unsigned(11 downto 0) := (others => '0');
    signal s_sm_p   : unsigned(25 downto 0) := (others => '0');
    signal s_wstep  : unsigned(15 downto 0) := (others => '0');
    -- Twist phase step per pixel = (glided Twist * x step) >> 5
    signal s_tstep  : unsigned(11 downto 0) := (others => '0');

    -- per-frame controls
    signal s_amp    : unsigned(7 downto 0) := (others => '0');
    signal s_spread : unsigned(7 downto 0) := (others => '0');
    signal s_gw, s_gt : unsigned(13 downto 0) := (others => '0');      -- glided Waves / Twist (10.4)
    signal s_spd_d  : unsigned(8 downto 0) := (others => '0');
    signal s_spd_p  : unsigned(13 downto 0) := (others => '0');
    signal s_spd_e  : unsigned(17 downto 0) := (others => '0');          -- step in eighths
    signal s_spd_neg, s_spd_neg2, s_spd_neg3 : std_logic := '0';
    -- K2 squared (serial, on s_sm_cnt): the first half of the knob holds the
    -- big slow waves
    signal s_k_waves_h : unsigned(9 downto 0) := (others => '0');
    signal s_sq_b   : unsigned(9 downto 0)  := (others => '0');
    signal s_sq_p   : unsigned(19 downto 0) := (others => '0');
    signal s_wsq    : unsigned(13 downto 0) := (others => '0');
    -- level zones 0..7 = 2, 3, 4, 6, 8, 12, 16, full; hysteretic.  At program
    -- load the firmware writes the label's INDEX (0..7) into the register, so
    -- a value below 8 is the index until the knob has been at 8 or more once.
    signal s_zl, s_zc : unsigned(2 downto 0) := to_unsigned(6, 3);
    signal s_livel, s_livec : std_logic := '0';
    -- frames since load; until it reaches 15 the K4/K5 zones follow the knob
    -- directly (no hysteresis), so a saved default near a zone edge loads in
    -- its own zone instead of staying at the power-up zone
    signal s_zwarm : unsigned(3 downto 0) := (others => '0');
    signal s_ld8 : unsigned(6 downto 0) := (others => '0');                        -- luma level step / 8
    signal s_ld0, s_ld1, s_ld2, s_ld3 : signed(10 downto 0) := (others => '0');    -- luma dither, (2b-3)/8 step
    signal s_coff : signed(5 downto 0) := (others => '0');                         -- chroma dither, by line; full: rounding
    signal s_tl : unsigned(6 downto 0) := (others => '0');                         -- tone filter limits
    signal s_tc : unsigned(5 downto 0) := (others => '0');
    signal s_fphase : unsigned(20 downto 0) := (others => '0');                   -- Q18.3 cycles
    signal s_lphase : unsigned(17 downto 0) := (others => '0');
    signal s_saw_active : std_logic := '0';

    signal s_rx : unsigned(10 downto 0) := (others => '0');
    signal s_in_y, s_in_u, s_in_v : unsigned(9 downto 0) := (others => '0');
    signal s_wr_x : unsigned(10 downto 0) := (others => '0');          -- x of the s_in pixel (stage 1)
    signal s_prev_hsync_n, s_prev_vsync_n, s_prev_avid : std_logic := '1';
    signal s_line, s_line_width : unsigned(10 downto 0) := to_unsigned(270, 11);
    signal s_wpar, s_lw : std_logic := '0';
    -- hsync->avid parity of this line and of each bank's capture line
    signal s_hpar, s_line_par, s_cap_par0, s_cap_par1, s_rowswap : std_logic := '0';
    signal s_w2m1 : signed(12 downto 0) := (others => '0');

    -- x by stage (s_xs(k) = x of the stage-k pixel; stage 1 is s_wr_x)
    type t_x is array (2 to 16) of unsigned(10 downto 0);
    signal s_xs : t_x := (others => (others => '0'));
    -- tone filter: 256 cells x {Y 10.2, U 10, V 10}
    type t_flt is array (0 to 255) of std_logic_vector(31 downto 0);
    signal r_flt : t_flt := (others => (others => '0'));
    attribute no_rw_check of r_flt : signal is true;                   -- written for the cell before the ones being read
    signal s_fq, s_fc, s_fb, s_fo, s_fo1, s_fwd : std_logic_vector(31 downto 0) := (others => '0');
    signal s_fra, s_fwa, s_ucell, s_u1cell, s_lastc : unsigned(7 downto 0) := (others => '0');
    signal s_ucell_l : unsigned(7 downto 0) := (others => '1');
    signal s_ugo, s_u1go, s_fwe, s_row0, s_dl0 : std_logic := '0';
    signal s_c4, s_fast : std_logic := '0';                             -- 4-px cells; 1/2 a line
    signal s_sy, s_su, s_sv : unsigned(12 downto 0) := (others => '0'); -- cell sums
    signal s_dy : signed(12 downto 0) := (others => '0');               -- sum - state
    signal s_du, s_dv : signed(10 downto 0) := (others => '0');
    signal s_ty : unsigned(11 downto 0) := (others => '0');
    signal s_tu, s_tv : unsigned(9 downto 0) := (others => '0');
    signal s_iy : signed(16 downto 0) := (others => '0');               -- line between centres, 10.5
    signal s_iu, s_iv : signed(14 downto 0) := (others => '0');         -- 10.3
    signal s_gy : signed(12 downto 0) := (others => '0');
    signal s_gu, s_gv : signed(10 downto 0) := (others => '0');
    type t_a is array (2 to 10) of unsigned(9 downto 0);
    signal s_a  : t_a := (others => (others => '0'));                   -- luma above black, raw
    signal s_a3s, s_a4s, s_a5 : unsigned(9 downto 0) := (others => '0');
    signal s_a3d : signed(10 downto 0) := (others => '0');
    signal s_a4f, s_c5f : std_logic := '0';
    signal s_u2, s_v2, s_vh, s_vsh : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_c3, s_c3s, s_c4r, s_c4s, s_c5, s_c5s, s_c6 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_c4d : signed(10 downto 0) := (others => '0');
    -- write path: luma normalize -> dither -> level -> table
    signal s_n16 : unsigned(10 downto 0) := (others => '0');
    signal s_n26 : unsigned(6 downto 0) := (others => '0');
    signal s_yn7, s_yn8, s_t8 : unsigned(9 downto 0) := (others => '0');
    signal s_wb8, s_w9 : unsigned(11 downto 0) := (others => '0');
    signal s_lv10 : unsigned(3 downto 0) := (others => '0');
    signal s_yt11, s_yr11 : unsigned(9 downto 0) := (others => '0');
    signal s_yq12 : unsigned(9 downto 0) := to_unsigned(64, 10);
    -- chroma: |c - 512| -> table (units of 2)
    signal s_c7 : signed(11 downto 0) := to_signed(512, 12);
    signal s_c8d, s_c9d, s_c10d : unsigned(8 downto 0) := (others => '0');
    signal s_c8n, s_c9n, s_c10n : std_logic := '0';
    signal s_cq9, s_cq10 : unsigned(7 downto 0) := (others => '0');
    signal s_c11, s_c12 : unsigned(7 downto 0) := x"80";
    type t_crom is array (0 to 511) of integer range 0 to 255;
    constant C_CROM : t_crom := (
          0,   0,   0,   0,   0, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112,
        112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112,
        112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112,
        112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112,
          0,   0,   0,   0,   0,  88,  88,  88,  88,  88,  88,  88,  88,  88,  88,  88,
         88,  88,  88, 152, 152, 152, 152, 152, 152, 152, 152, 152, 152, 152, 152, 152,
        152, 152, 152, 152, 152, 152, 152, 152, 152, 152, 152, 152, 152, 152, 152, 152,
        152, 152, 152, 152, 152, 152, 152, 152, 152, 152, 152, 152, 152, 152, 152, 152,
          0,   0,   0,   0,   0,  72,  72,  72,  72,  72,  72,  72,  72,  72,  72,  72,
         72, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120,
        176, 176, 176, 176, 176, 176, 176, 176, 176, 176, 176, 176, 176, 176, 176, 176,
        176, 176, 176, 176, 176, 176, 176, 176, 176, 176, 176, 176, 176, 176, 176, 176,
          0,   0,   0,   0,   0,  60,  60,  60,  60,  60,  60,  60,  60,  60,  96,  96,
         96,  96,  96,  96,  96,  96,  96,  96,  96, 136, 136, 136, 136, 136, 136, 136,
        136, 136, 136, 136, 136, 184, 184, 184, 184, 184, 184, 184, 184, 184, 184, 184,
        184, 184, 184, 184, 184, 184, 184, 184, 184, 184, 184, 184, 184, 184, 184, 184,
          0,   0,   0,   0,   0,  50,  50,  50,  50,  50,  50,  50,  50,  76,  76,  76,
         76,  76,  76,  76,  76, 112, 112, 112, 112, 112, 112, 112, 112, 112, 148, 148,
        148, 148, 148, 148, 148, 148, 148, 148, 148, 192, 192, 192, 192, 192, 192, 192,
        192, 192, 192, 192, 192, 192, 192, 192, 192, 192, 192, 192, 192, 192, 192, 192,
          0,   0,   0,   0,   0,  40,  40,  40,  40,  40,  40,  40,  40,  64,  64,  64,
         64,  64,  64,  64,  96,  96,  96,  96,  96,  96,  96,  96,  96, 132, 132, 132,
        132, 132, 132, 132, 132, 132, 168, 168, 168, 168, 168, 168, 168, 168, 168, 204,
        204, 204, 204, 204, 204, 204, 204, 204, 204, 204, 204, 204, 204, 204, 204, 204,
          0,   0,   0,   0,  32,  32,  32,  32,  32,  32,  32,  32,  64,  64,  64,  64,
         64,  64,  64,  64,  96,  96,  96,  96,  96,  96,  96,  96, 128, 128, 128, 128,
        128, 128, 128, 128, 160, 160, 160, 160, 160, 160, 160, 160, 192, 192, 192, 192,
        192, 192, 192, 192, 224, 224, 224, 224, 224, 224, 224, 224, 224, 224, 224, 224,
          0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
          0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
          0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,
          0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0);
    -- band / address path
    signal s_lvl9 : unsigned(7 downto 0) := (others => '0');
    signal s_bh10, s_bl10 : unsigned(11 downto 0) := (others => '0');
    signal s_off11 : unsigned(7 downto 0) := (others => '0');
    signal s_xph11 : unsigned(17 downto 0) := (others => '0');
    signal s_ph12 : unsigned(7 downto 0) := (others => '0');
    signal s_ba12 : unsigned(8 downto 0) := (others => '0');
    signal s_sa13, s_ca13 : unsigned(8 downto 0) := (others => '0');
    signal s_ampe13, s_ampe14, s_ampe15 : unsigned(8 downto 0) := (others => '0');
    signal s_sin14, s_cos14, s_sin15, s_cos15 : signed(9 downto 0) := (others => '0');
    signal s_ps16, s_pc16 : signed(19 downto 0) := (others => '0');
    signal s_ay17, s_ac17 : signed(12 downto 0) := (others => '0');
    signal s_addrY, s_addrC : unsigned(10 downto 0) := (others => '0');
    -- read side
    signal s_wet_y : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_wet_u, s_wet_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y21 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u21, s_v21 : unsigned(9 downto 0) := to_unsigned(512, 10);
    -- output conditioning: [1 2 1] window, g1 the centre
    signal s_g1y, s_g2y : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_g1u, s_g2u, s_g1v, s_g2v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y23, s_y24 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u23, s_v23, s_u24, s_v24 : unsigned(9 downto 0) := to_unsigned(512, 10);

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift := (others => '1');
    signal s_vsync_sr : t_bit_shift := (others => '1');
    signal s_field_sr : t_bit_shift := (others => '1');
    signal s_avid_sr  : t_bit_shift := (others => '0');               -- s_avid_sr(k) = avid of the stage-(k+1) pixel
    -- Edge clamp: reads that leave the line, or land within C_EDGE columns of
    -- either end (the capture's black blanking columns), are redirected to the
    -- first real column inside that inset -- the fill is the line's own edge
    -- pixel, so it continues the colour leading up to it with no black seam.
    constant C_EDGE : integer := 12;
    signal s_w_edge : unsigned(10 downto 0) := to_unsigned(200, 11);   -- line_width - 1 - C_EDGE
    -- per-line clamp bounds (registered) so the address compares run on the
    -- source value in parallel with the mirror negate / subtract
    signal s_we13, s_wl13, s_nwe13, s_rce13, s_rwe13 : signed(12 downto 0) := (others => '0');

    -- level of w = tone x 4 (2, 4, 8, 16 levels) or x 3 (3, 6, 12)
    function f_lvl(w : unsigned(11 downto 0); z : unsigned(2 downto 0)) return unsigned is
    begin
        case to_integer(z) is
            when 0     => return "000" & w(11 downto 11);
            when 1 | 2 => return "00" & w(11 downto 10);
            when 3 | 4 => return "0" & w(11 downto 9);
            when others => return w(11 downto 8);
        end case;
    end function;
    -- luma of level l of N, 64 .. 939
    function f_lum(zl : unsigned(6 downto 0)) return unsigned is
    begin
        case std_logic_vector(zl) is
            when "0000000" => return to_unsigned(64, 10);
            when "0000001" => return to_unsigned(942, 10);
            when "0010000" => return to_unsigned(64, 10);
            when "0010001" => return to_unsigned(502, 10);
            when "0010010" => return to_unsigned(942, 10);
            when "0100000" => return to_unsigned(64, 10);
            when "0100001" => return to_unsigned(357, 10);
            when "0100010" => return to_unsigned(649, 10);
            when "0100011" => return to_unsigned(942, 10);
            when "0110000" => return to_unsigned(64, 10);
            when "0110001" => return to_unsigned(241, 10);
            when "0110010" => return to_unsigned(415, 10);
            when "0110011" => return to_unsigned(591, 10);
            when "0110100" => return to_unsigned(765, 10);
            when "0110101" => return to_unsigned(942, 10);
            when "1000000" => return to_unsigned(64, 10);
            when "1000001" => return to_unsigned(190, 10);
            when "1000010" => return to_unsigned(315, 10);
            when "1000011" => return to_unsigned(441, 10);
            when "1000100" => return to_unsigned(565, 10);
            when "1000101" => return to_unsigned(691, 10);
            when "1000110" => return to_unsigned(816, 10);
            when "1000111" => return to_unsigned(942, 10);
            when "1010000" => return to_unsigned(64, 10);
            when "1010001" => return to_unsigned(145, 10);
            when "1010010" => return to_unsigned(225, 10);
            when "1010011" => return to_unsigned(304, 10);
            when "1010100" => return to_unsigned(384, 10);
            when "1010101" => return to_unsigned(463, 10);
            when "1010110" => return to_unsigned(543, 10);
            when "1010111" => return to_unsigned(622, 10);
            when "1011000" => return to_unsigned(702, 10);
            when "1011001" => return to_unsigned(781, 10);
            when "1011010" => return to_unsigned(861, 10);
            when "1011011" => return to_unsigned(942, 10);
            when "1100000" => return to_unsigned(64, 10);
            when "1100001" => return to_unsigned(123, 10);
            when "1100010" => return to_unsigned(181, 10);
            when "1100011" => return to_unsigned(240, 10);
            when "1100100" => return to_unsigned(298, 10);
            when "1100101" => return to_unsigned(357, 10);
            when "1100110" => return to_unsigned(415, 10);
            when "1100111" => return to_unsigned(474, 10);
            when "1101000" => return to_unsigned(532, 10);
            when "1101001" => return to_unsigned(591, 10);
            when "1101010" => return to_unsigned(649, 10);
            when "1101011" => return to_unsigned(708, 10);
            when "1101100" => return to_unsigned(766, 10);
            when "1101101" => return to_unsigned(825, 10);
            when "1101110" => return to_unsigned(883, 10);
            when "1101111" => return to_unsigned(942, 10);
            when others => return to_unsigned(64, 10);
        end case;
    end function;
    -- band of level l of N: l / N of a cycle (Phase), l / (N - 1) (Amp)
    function f_bph(zl : unsigned(6 downto 0)) return unsigned is
    begin
        case std_logic_vector(zl) is
            when "0000000" => return to_unsigned(0, 8);
            when "0000001" => return to_unsigned(128, 8);
            when "0010000" => return to_unsigned(0, 8);
            when "0010001" => return to_unsigned(85, 8);
            when "0010010" => return to_unsigned(170, 8);
            when "0100000" => return to_unsigned(0, 8);
            when "0100001" => return to_unsigned(64, 8);
            when "0100010" => return to_unsigned(128, 8);
            when "0100011" => return to_unsigned(192, 8);
            when "0110000" => return to_unsigned(0, 8);
            when "0110001" => return to_unsigned(42, 8);
            when "0110010" => return to_unsigned(85, 8);
            when "0110011" => return to_unsigned(128, 8);
            when "0110100" => return to_unsigned(170, 8);
            when "0110101" => return to_unsigned(213, 8);
            when "1000000" => return to_unsigned(0, 8);
            when "1000001" => return to_unsigned(32, 8);
            when "1000010" => return to_unsigned(64, 8);
            when "1000011" => return to_unsigned(96, 8);
            when "1000100" => return to_unsigned(128, 8);
            when "1000101" => return to_unsigned(160, 8);
            when "1000110" => return to_unsigned(192, 8);
            when "1000111" => return to_unsigned(224, 8);
            when "1010000" => return to_unsigned(0, 8);
            when "1010001" => return to_unsigned(21, 8);
            when "1010010" => return to_unsigned(42, 8);
            when "1010011" => return to_unsigned(64, 8);
            when "1010100" => return to_unsigned(85, 8);
            when "1010101" => return to_unsigned(106, 8);
            when "1010110" => return to_unsigned(128, 8);
            when "1010111" => return to_unsigned(149, 8);
            when "1011000" => return to_unsigned(170, 8);
            when "1011001" => return to_unsigned(192, 8);
            when "1011010" => return to_unsigned(213, 8);
            when "1011011" => return to_unsigned(234, 8);
            when "1100000" => return to_unsigned(0, 8);
            when "1100001" => return to_unsigned(16, 8);
            when "1100010" => return to_unsigned(32, 8);
            when "1100011" => return to_unsigned(48, 8);
            when "1100100" => return to_unsigned(64, 8);
            when "1100101" => return to_unsigned(80, 8);
            when "1100110" => return to_unsigned(96, 8);
            when "1100111" => return to_unsigned(112, 8);
            when "1101000" => return to_unsigned(128, 8);
            when "1101001" => return to_unsigned(144, 8);
            when "1101010" => return to_unsigned(160, 8);
            when "1101011" => return to_unsigned(176, 8);
            when "1101100" => return to_unsigned(192, 8);
            when "1101101" => return to_unsigned(208, 8);
            when "1101110" => return to_unsigned(224, 8);
            when "1101111" => return to_unsigned(240, 8);
            when others => return to_unsigned(0, 8);
        end case;
    end function;
    function f_bam(zl : unsigned(6 downto 0)) return unsigned is
    begin
        case std_logic_vector(zl) is
            when "0000000" => return to_unsigned(0, 8);
            when "0000001" => return to_unsigned(255, 8);
            when "0010000" => return to_unsigned(0, 8);
            when "0010001" => return to_unsigned(128, 8);
            when "0010010" => return to_unsigned(255, 8);
            when "0100000" => return to_unsigned(0, 8);
            when "0100001" => return to_unsigned(85, 8);
            when "0100010" => return to_unsigned(170, 8);
            when "0100011" => return to_unsigned(255, 8);
            when "0110000" => return to_unsigned(0, 8);
            when "0110001" => return to_unsigned(51, 8);
            when "0110010" => return to_unsigned(102, 8);
            when "0110011" => return to_unsigned(153, 8);
            when "0110100" => return to_unsigned(204, 8);
            when "0110101" => return to_unsigned(255, 8);
            when "1000000" => return to_unsigned(0, 8);
            when "1000001" => return to_unsigned(36, 8);
            when "1000010" => return to_unsigned(73, 8);
            when "1000011" => return to_unsigned(109, 8);
            when "1000100" => return to_unsigned(146, 8);
            when "1000101" => return to_unsigned(182, 8);
            when "1000110" => return to_unsigned(219, 8);
            when "1000111" => return to_unsigned(255, 8);
            when "1010000" => return to_unsigned(0, 8);
            when "1010001" => return to_unsigned(23, 8);
            when "1010010" => return to_unsigned(46, 8);
            when "1010011" => return to_unsigned(69, 8);
            when "1010100" => return to_unsigned(93, 8);
            when "1010101" => return to_unsigned(116, 8);
            when "1010110" => return to_unsigned(139, 8);
            when "1010111" => return to_unsigned(162, 8);
            when "1011000" => return to_unsigned(186, 8);
            when "1011001" => return to_unsigned(209, 8);
            when "1011010" => return to_unsigned(232, 8);
            when "1011011" => return to_unsigned(255, 8);
            when "1100000" => return to_unsigned(0, 8);
            when "1100001" => return to_unsigned(17, 8);
            when "1100010" => return to_unsigned(34, 8);
            when "1100011" => return to_unsigned(51, 8);
            when "1100100" => return to_unsigned(68, 8);
            when "1100101" => return to_unsigned(85, 8);
            when "1100110" => return to_unsigned(102, 8);
            when "1100111" => return to_unsigned(119, 8);
            when "1101000" => return to_unsigned(136, 8);
            when "1101001" => return to_unsigned(153, 8);
            when "1101010" => return to_unsigned(170, 8);
            when "1101011" => return to_unsigned(187, 8);
            when "1101100" => return to_unsigned(204, 8);
            when "1101101" => return to_unsigned(221, 8);
            when "1101110" => return to_unsigned(238, 8);
            when "1101111" => return to_unsigned(255, 8);
            when others => return to_unsigned(0, 8);
        end case;
    end function;
    -- tone x 4 or x 3
    function f_x34(t : unsigned(9 downto 0); z : unsigned(2 downto 0)) return unsigned is
        variable g : unsigned(11 downto 0);
    begin
        if z = 1 or z = 3 or z = 5 then g := resize(t, 12); else g := shift_left(resize(t, 12), 1); end if;
        return shift_left(resize(t, 12), 1) + g;
    end function;

begin

    s_k_amp    <= unsigned(registers_in(0));
    s_k_waves  <= unsigned(registers_in(1));
    s_k_speed  <= unsigned(registers_in(2));
    s_k_lbits  <= unsigned(registers_in(3));
    s_k_cbits  <= unsigned(registers_in(4));
    s_k_spread <= unsigned(registers_in(5));
    s_sw_bandamp  <= registers_in(6)(0);
    s_sw_snap     <= registers_in(6)(1);
    s_sw_cquarter <= registers_in(6)(2);
    s_sw_mirror   <= registers_in(6)(3);
    s_sw_dither   <= registers_in(6)(4);
    s_p_twist <= unsigned(registers_in(7));

    p_ctrl : process(clk)
        variable v_d  : unsigned(9 downto 0);
        variable v_z  : unsigned(2 downto 0);
        variable v_lo : unsigned(6 downto 0);
        variable v_tg, v_cur, v_dg : signed(14 downto 0);
        variable v_p1, v_p2 : unsigned(17 downto 0);
        variable v_am : unsigned(15 downto 0);
        variable v_ah : unsigned(8 downto 0);
        variable v_ts : unsigned(16 downto 0);
        variable v_sm : unsigned(14 downto 0);
        variable v_co : signed(5 downto 0);
    begin
        if rising_edge(clk) then
            s_in_y <= unsigned(data_in.y); s_in_u <= unsigned(data_in.u); s_in_v <= unsigned(data_in.v);
            s_prev_hsync_n <= data_in.hsync_n; s_prev_vsync_n <= data_in.vsync_n; s_prev_avid <= data_in.avid;
            if data_in.avid = '1' then s_rx <= s_rx + 1; s_saw_active <= '1'; else s_rx <= (others => '0'); end if;
            if s_avid_sr(0) = '1' then s_wr_x <= s_wr_x + 1; else s_wr_x <= (others => '0'); end if;

            -- resolution scaling: mode steps (static per mode); K1 to real
            -- px (720p x 2/3, SD x 1/2); Twist step x the x step
            s_vxs <= f_vstep_x(registers_in(8)(3 downto 0));
            s_vys <= f_vstep_y(registers_in(8)(3 downto 0));
            s_flds <= f_fields(registers_in(8)(3 downto 0));
            s_amp_k <= s_k_amp(9 downto 2);
            s_a168 <= shift_left(resize(s_amp_k, 16), 7) + shift_left(resize(s_amp_k, 16), 5) + shift_left(resize(s_amp_k, 16), 3);
            s_a3r  <= shift_left(resize(s_amp_k, 16), 1) + resize(s_amp_k, 16) + 128;
            v_am := s_a168 + s_a3r;
            case s_vxs is
                when "011"  => s_amp <= v_am(15 downto 8);
                when "100"  => v_ah := resize(s_amp_k, 9) + 1; s_amp <= v_ah(8 downto 1);
                when others => s_amp <= s_amp_k;
            end case;
            case s_vxs is
                when "011"  => v_ts := shift_left(resize(s_gt, 17), 1) + resize(s_gt, 17);
                when "100"  => v_ts := shift_left(resize(s_gt, 17), 2);
                when others => v_ts := shift_left(resize(s_gt, 17), 1);
            end case;
            s_tstep <= v_ts(16 downto 5);
            s_spread <= s_k_spread(9 downto 2);

            -- Waves line step = (s_gw * y step) >> 10 (1080p: s_gw >> 2 as
            -- before): load at 0, 12 shift-add steps, latch at 13
            s_sm_cnt <= s_sm_cnt + 1;
            if s_sm_cnt = 0 then
                s_sm_a <= s_gw; s_sm_b <= s_vys; s_sm_p <= (others => '0');
            elsif s_sm_cnt <= 12 then
                if s_sm_b(0) = '1' then v_sm := ('0' & s_sm_p(25 downto 12)) + ('0' & s_sm_a);
                else v_sm := '0' & s_sm_p(25 downto 12); end if;
                s_sm_p <= v_sm & s_sm_p(11 downto 1);
                s_sm_b <= '0' & s_sm_b(11 downto 1);
            elsif s_sm_cnt = 13 then
                s_wstep <= s_sm_p(25 downto 10);
            end if;

            -- K3 Speed: |k-512| less a 24-count deadband, then d*(d/16+1)
            -- (squared: the old full speed is reached at ~30%, the top is ~15x it)
            if s_k_speed >= 512 then v_d := s_k_speed - 512; else v_d := 512 - s_k_speed; end if;
            if v_d > 24 then s_spd_d <= resize(v_d - 24, 9); else s_spd_d <= (others => '0'); end if;
            if s_k_speed < 512 then s_spd_neg <= '1'; else s_spd_neg <= '0'; end if;
            s_spd_p <= s_spd_d * (resize(s_spd_d(8 downto 4), 5) + 1);
            s_spd_neg2 <= s_spd_neg;
            -- by the fields a second: x 4, 5, 8 or 10 eighths
            if s_flds(1) = '1' then v_p1 := shift_left(resize(s_spd_p, 18), 3); else v_p1 := shift_left(resize(s_spd_p, 18), 2); end if;
            case s_flds is
                when "01"   => v_p2 := resize(s_spd_p, 18);
                when "11"   => v_p2 := shift_left(resize(s_spd_p, 18), 1);
                when others => v_p2 := (others => '0');
            end case;
            s_spd_e <= v_p1 + v_p2;
            s_spd_neg3 <= s_spd_neg2;

            -- K2 squared / 64
            if s_sm_cnt = 0 then
                s_sq_b <= s_k_waves; s_sq_p <= (others => '0');
            elsif s_sm_cnt <= 10 then
                if s_sq_b(9) = '1' then s_sq_p <= shift_left(s_sq_p, 1) + resize(s_k_waves_h, 20); else s_sq_p <= shift_left(s_sq_p, 1); end if;
                s_sq_b <= s_sq_b(8 downto 0) & '0';
            elsif s_sm_cnt = 11 then
                s_wsq <= s_sq_p(19 downto 6);
            end if;
            if s_sm_cnt = 0 then s_k_waves_h <= s_k_waves; end if;

            -- K4 / K5 level zones: change only 12 counts inside the new zone
            if s_k_lbits >= 8 then s_livel <= '1'; end if;
            if s_k_cbits >= 8 then s_livec <= '1'; end if;
            v_z := s_k_lbits(9 downto 7); v_lo := s_k_lbits(6 downto 0);
            if s_k_lbits < 8 and s_livel = '0' then s_zl <= s_k_lbits(2 downto 0);
            elsif s_zwarm /= 15 or ((v_lo >= 12 or v_z = 0) and (v_lo <= 115 or v_z = 7)) then s_zl <= v_z; end if;
            v_z := s_k_cbits(9 downto 7); v_lo := s_k_cbits(6 downto 0);
            if s_k_cbits < 8 and s_livec = '0' then s_zc <= s_k_cbits(2 downto 0);
            elsif s_zwarm /= 15 or ((v_lo >= 12 or v_z = 0) and (v_lo <= 115 or v_z = 7)) then s_zc <= v_z; end if;
            -- dither steps and tone filter limits by zone
            case to_integer(s_zl) is
                when 0 => s_ld8 <= to_unsigned(64, 7); s_tl <= to_unsigned(112, 7);
                when 1 => s_ld8 <= to_unsigned(43, 7); s_tl <= to_unsigned(112, 7);
                when 2 => s_ld8 <= to_unsigned(32, 7); s_tl <= to_unsigned(112, 7);
                when 3 => s_ld8 <= to_unsigned(21, 7); s_tl <= to_unsigned(96, 7);
                when 4 => s_ld8 <= to_unsigned(16, 7); s_tl <= to_unsigned(72, 7);
                when 5 => s_ld8 <= to_unsigned(11, 7); s_tl <= to_unsigned(56, 7);
                when 6 => s_ld8 <= to_unsigned(8, 7);  s_tl <= to_unsigned(40, 7);
                when others => s_ld8 <= (others => '0'); s_tl <= to_unsigned(40, 7);
            end case;
            s_ld2 <= signed(resize(s_ld8, 11)); s_ld3 <= signed(resize(s_ld8, 11) + shift_left(resize(s_ld8, 11), 1));
            s_ld1 <= -s_ld2; s_ld0 <= -s_ld3;
            case to_integer(s_zc) is
                when 5 => v_co := to_signed(10, 6);
                when 6 => v_co := to_signed(8, 6);
                when others => v_co := to_signed(12, 6);
            end case;
            if s_zc = 7 then s_coff <= to_signed(2, 6);
            elsif s_sw_dither = '0' then s_coff <= (others => '0');
            elsif s_dl0 = '1' then s_coff <= -v_co;
            else s_coff <= v_co; end if;
            if s_zc(2) = '0' or s_zc = 4 then s_tc <= to_unsigned(48, 6);
            elsif s_zc = 5 then s_tc <= to_unsigned(32, 6);
            else s_tc <= to_unsigned(24, 6); end if;

            s_w2m1 <= signed(resize(s_line_width & '0', 13)) - 1;
            s_w_edge <= s_line_width - (C_EDGE + 1);
            s_we13  <= signed(resize(s_w_edge, 13));                  -- w_edge
            s_wl13  <= signed(resize(s_line_width, 13));              -- width
            s_nwe13 <= -signed(resize(s_w_edge, 13));                 -- mirrored-left: n > w_edge  <=> src < -w_edge
            s_rce13 <= s_w2m1 - C_EDGE;                               -- mirrored-right: r < C_EDGE <=> src > 2w-1-C_EDGE
            s_rwe13 <= signed(resize(s_line_width, 13)) + C_EDGE;     -- mirrored-right: r > w_edge <=> src < w+C_EDGE

            -- line events
            s_hpar <= not s_hpar;
            if s_prev_avid = '0' and data_in.avid = '1' then
                -- this line writes bank s_wpar and reads the other (the line above)
                s_lw <= s_wpar;
                s_line_par <= s_hpar;
                s_dl0 <= s_line(0);
                if s_line = 0 then s_row0 <= '1'; else s_row0 <= '0'; end if;
                if s_wpar = '1' then s_cap_par1 <= s_hpar; else s_cap_par0 <= s_hpar; end if;
            end if;
            if s_lw = '1' then s_rowswap <= s_line_par xor s_cap_par0;
            else s_rowswap <= s_line_par xor s_cap_par1; end if;
            if s_prev_avid = '1' and data_in.avid = '0' then
                s_line_width <= s_rx; s_line <= s_line + 1;
                s_lphase <= s_lphase + resize(s_wstep, 18);
            end if;
            if data_in.hsync_n = '0' and s_prev_hsync_n = '1' then
                s_hpar <= '0';
                s_wpar <= not s_wpar;
            end if;
            if data_in.vsync_n = '0' and s_prev_vsync_n = '1' then
                s_line <= (others => '0'); s_wpar <= '0';
                if s_saw_active = '1' then
                    if s_zwarm /= 15 then s_zwarm <= s_zwarm + 1; end if;
                    if s_spd_neg3 = '1' then s_fphase <= s_fphase - resize(s_spd_e, 21);
                    else s_fphase <= s_fphase + resize(s_spd_e, 21); end if;
                    -- glide Waves and Twist by 1/8 of the gap per frame
                    v_tg := signed(resize(s_wsq, 15)); v_cur := signed(resize(s_gw, 15));
                    v_dg := v_tg - v_cur;
                    v_cur := v_cur + shift_right(v_dg, 3);
                    s_gw <= unsigned(v_cur(13 downto 0));
                    v_tg := signed(resize(unsigned'(s_p_twist & "0000"), 15)); v_cur := signed(resize(s_gt, 15));
                    v_dg := v_tg - v_cur;
                    v_cur := v_cur + shift_right(v_dg, 3);
                    s_gt <= unsigned(v_cur(13 downto 0));
                end if;
                s_lphase <= s_fphase(20 downto 3);
                s_saw_active <= '0';
            end if;

            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            s_field_sr(0) <= data_in.field_n; s_avid_sr(0)  <= data_in.avid;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_field_sr(i) <= s_field_sr(i - 1); s_avid_sr(i)  <= s_avid_sr(i - 1);
            end loop;
        end if;
    end process p_ctrl;

    -- tone filter.  Pixel x is at data_in with s_rx = x, at stage k k clocks on.
    p_flt : process(clk)
        variable v_i   : unsigned(7 downto 0);
        variable v_p   : unsigned(2 downto 0);
        variable v_ph1 : unsigned(2 downto 0);
        variable v_e2  : std_logic;
        variable v_ny  : signed(13 downto 0);
        variable v_nu, v_nv : signed(11 downto 0);
        variable v_by, v_cy : signed(12 downto 0);
        variable v_bu, v_cu, v_bv, v_cv : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            s_c4 <= s_vxs(2);
            if s_vys < 400 then s_fast <= '0'; else s_fast <= '1'; end if;
            -- read port: the next cell for the drawn line (phase 0), then this
            -- cell for its update; cell 0 in blanking
            if s_c4 = '1' then v_i := s_rx(9 downto 2); v_p := '0' & s_rx(1 downto 0); else v_i := s_rx(10 downto 3); v_p := s_rx(2 downto 0); end if;
            if data_in.avid = '0' then s_fra <= (others => '0');
            elsif v_p = 0 and v_i < s_lastc then s_fra <= v_i + 1;
            else s_fra <= v_i; end if;
            s_fq <= r_flt(to_integer(s_fra));
            if data_in.avid = '0' or v_p = 2 then s_fc <= s_fq; end if;
            if v_p = 3 then s_fo <= s_fq; end if;

            -- stage 2: luma above black; the line between the cell centres
            if s_in_y < 64 then s_a(2) <= (others => '0'); else s_a(2) <= s_in_y - 64; end if;
            s_u2 <= s_in_u; s_v2 <= s_in_v;
            v_by := signed('0' & s_fb(31 downto 20)); v_cy := signed('0' & s_fc(31 downto 20));
            v_bu := signed('0' & s_fb(19 downto 10)); v_cu := signed('0' & s_fc(19 downto 10));
            v_bv := signed('0' & s_fb(9 downto 0));   v_cv := signed('0' & s_fc(9 downto 0));
            if s_c4 = '1' then v_ph1 := '0' & s_wr_x(1 downto 0); else v_ph1 := s_wr_x(2 downto 0); end if;
            if s_avid_sr(0) = '0' then
                s_fb <= s_fc;
                s_iy <= shift_left(resize(v_cy, 17), 3); s_iu <= shift_left(resize(v_cu, 15), 3); s_iv <= shift_left(resize(v_cv, 15), 3);
                s_gy <= (others => '0'); s_gu <= (others => '0'); s_gv <= (others => '0');
            elsif (s_c4 = '1' and v_ph1 = 2) or (s_c4 = '0' and v_ph1 = 4) then
                s_fb <= s_fc;
                s_iy <= shift_left(resize(v_by, 17), 3); s_iu <= shift_left(resize(v_bu, 15), 3); s_iv <= shift_left(resize(v_bv, 15), 3);
                s_gy <= v_cy - v_by; s_gu <= v_cu - v_bu; s_gv <= v_cv - v_bv;
            elsif s_c4 = '1' then
                s_iy <= s_iy + shift_left(resize(s_gy, 17), 1); s_iu <= s_iu + shift_left(resize(s_gu, 15), 1); s_iv <= s_iv + shift_left(resize(s_gv, 15), 1);
            else
                s_iy <= s_iy + resize(s_gy, 17); s_iu <= s_iu + resize(s_gu, 15); s_iv <= s_iv + resize(s_gv, 15);
            end if;

            -- cell sums of the stage-2 pixel
            if s_c4 = '1' then v_p := '0' & s_xs(2)(1 downto 0); else v_p := s_xs(2)(2 downto 0); end if;
            if v_p = 0 then
                s_sy <= resize(s_a(2), 13); s_su <= resize(s_u2, 13); s_sv <= resize(s_v2, 13);
            else
                s_sy <= s_sy + s_a(2); s_su <= s_su + s_u2; s_sv <= s_sv + s_v2;
            end if;
            if s_c4 = '1' then s_ucell <= s_xs(2)(9 downto 2); else s_ucell <= s_xs(2)(10 downto 3); end if;
            if (s_c4 = '1' and v_p = 3) or v_p = 7 then v_e2 := '1'; else v_e2 := '0'; end if;
            s_ugo <= v_e2 and s_avid_sr(1);
            -- state <= state + (cell - state) / 4 or / 2; the field's first line loads
            if s_c4 = '1' then
                s_dy <= signed(s_sy) - signed('0' & s_fo(31 downto 20));
                s_du <= signed('0' & s_su(11 downto 2)) - signed('0' & s_fo(19 downto 10));
                s_dv <= signed('0' & s_sv(11 downto 2)) - signed('0' & s_fo(9 downto 0));
                s_ty <= s_sy(11 downto 0); s_tu <= s_su(11 downto 2); s_tv <= s_sv(11 downto 2);
            else
                s_dy <= signed('0' & s_sy(12 downto 1)) - signed('0' & s_fo(31 downto 20));
                s_du <= signed('0' & s_su(12 downto 3)) - signed('0' & s_fo(19 downto 10));
                s_dv <= signed('0' & s_sv(12 downto 3)) - signed('0' & s_fo(9 downto 0));
                s_ty <= s_sy(12 downto 1); s_tu <= s_su(12 downto 3); s_tv <= s_sv(12 downto 3);
            end if;
            s_fo1 <= s_fo; s_u1go <= s_ugo; s_u1cell <= s_ucell;
            if s_fast = '1' then
                v_ny := resize(signed('0' & s_fo1(31 downto 20)), 14) + shift_right(resize(s_dy, 14) + 1, 1);
                v_nu := resize(signed('0' & s_fo1(19 downto 10)), 12) + shift_right(resize(s_du, 12) + 1, 1);
                v_nv := resize(signed('0' & s_fo1(9 downto 0)), 12) + shift_right(resize(s_dv, 12) + 1, 1);
            else
                v_ny := resize(signed('0' & s_fo1(31 downto 20)), 14) + shift_right(resize(s_dy, 14) + 2, 2);
                v_nu := resize(signed('0' & s_fo1(19 downto 10)), 12) + shift_right(resize(s_du, 12) + 2, 2);
                v_nv := resize(signed('0' & s_fo1(9 downto 0)), 12) + shift_right(resize(s_dv, 12) + 2, 2);
            end if;
            if s_row0 = '1' then s_fwd <= std_logic_vector(s_ty) & std_logic_vector(s_tu) & std_logic_vector(s_tv);
            else s_fwd <= std_logic_vector(v_ny(11 downto 0)) & std_logic_vector(v_nu(9 downto 0)) & std_logic_vector(v_nv(9 downto 0)); end if;
            s_fwa <= s_u1cell; s_fwe <= s_u1go;
            if s_fwe = '1' then r_flt(to_integer(s_fwa)) <= s_fwd; end if;
            if s_prev_avid = '0' and data_in.avid = '1' then s_lastc <= s_ucell_l; end if;
            if s_ugo = '1' then s_ucell_l <= s_ucell; end if;

            -- stages 3..5, luma: the smoothed copy, or the pixel's own value
            -- where it is further away than the limit
            for i in 3 to 10 loop s_a(i) <= s_a(i - 1); end loop;
            s_a3s <= unsigned(s_iy(14 downto 5));
            s_a3d <= signed('0' & s_a(2)) - signed('0' & s_iy(14 downto 5));
            s_a4s <= s_a3s;
            if s_a3d > signed(resize(s_tl, 11)) or s_a3d < -signed(resize(s_tl, 11)) then s_a4f <= '1'; else s_a4f <= '0'; end if;
            if s_a4f = '1' or s_row0 = '1' then s_a5 <= s_a(4); else s_a5 <= s_a4s; end if;

            -- stages 3..6, chroma: a pair's U, then its V (the odd pixel's)
            if s_xs(2)(0) = '1' then
                s_c3 <= s_u2; s_c3s <= unsigned(s_iu(12 downto 3));
                s_vh <= s_v2; s_vsh <= unsigned(s_iv(12 downto 3));
            else
                s_c3 <= s_vh; s_c3s <= s_vsh;
            end if;
            s_c4r <= s_c3; s_c4s <= s_c3s;
            s_c4d <= signed('0' & s_c3) - signed('0' & s_c3s);
            s_c5 <= s_c4r; s_c5s <= s_c4s;
            if s_c4d > signed(resize(s_tc, 11)) or s_c4d < -signed(resize(s_tc, 11)) or s_row0 = '1' or s_zc = 7 then s_c5f <= '1'; else s_c5f <= '0'; end if;
            if s_c5f = '1' then s_c6 <= s_c5; else s_c6 <= s_c5s; end if;
        end if;
    end process p_flt;

    -- write path: posterize, stages 6..12
    p_wr : process(clk)
        variable v_b  : unsigned(1 downto 0);
        variable v_n  : unsigned(10 downto 0);
        variable v_t  : signed(11 downto 0);
        variable v_dy : signed(10 downto 0);
        variable v_m  : unsigned(8 downto 0);
        variable v_o  : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_xs(2) <= s_wr_x;
            for i in 3 to 16 loop s_xs(i) <= s_xs(i - 1); end loop;
            -- 6: luma * 1.168 (= 1023/876) in two halves
            s_n16 <= resize(s_a5, 11) + resize(shift_right(s_a5, 3), 11);
            s_n26 <= resize(shift_right(s_a5, 5), 7) + resize(shift_right(s_a5, 7), 7) + resize(shift_right(s_a5, 8), 7);
            -- 7: normalized luma 0..1023
            v_n := s_n16 + resize(s_n26, 11);
            if v_n(10) = '1' then s_yn7 <= (others => '1'); else s_yn7 <= v_n(9 downto 0); end if;
            -- 8: dither (signed, mean 0; 2x2 Bayer from x and line parity)
            v_b := (s_xs(7)(0) xor s_dl0) & s_dl0;
            if s_sw_dither = '1' then
                case to_integer(v_b) is
                    when 0 => v_dy := s_ld0;
                    when 1 => v_dy := s_ld1;
                    when 2 => v_dy := s_ld2;
                    when others => v_dy := s_ld3;
                end case;
            else
                v_dy := (others => '0');
            end if;
            v_t := signed(resize(s_yn7, 12)) + resize(v_dy, 12);
            if v_t < 0 then s_t8 <= (others => '0');
            elsif v_t > 1023 then s_t8 <= (others => '1');
            else s_t8 <= unsigned(v_t(9 downto 0)); end if;
            -- 9, 10: level of N; 11: its luma, or (full) the input's; 12
            s_w9   <= f_x34(s_t8, s_zl);
            s_lv10 <= f_lvl(s_w9, s_zl);
            s_yt11 <= f_lum(unsigned'(s_zl & s_lv10));
            if s_a(10) > 876 then s_yr11 <= to_unsigned(940, 10); else s_yr11 <= s_a(10) + 64; end if;
            if s_zl = 7 then s_yq12 <= s_yr11; else s_yq12 <= s_yt11; end if;
            -- chroma 7: dither (full: rounding); 8: distance from grey, both
            --    sides alike (511 - c below 512); 9, 10: table; 11: level
            s_c7 <= signed(resize(s_c6, 12)) + resize(s_coff, 12);
            s_c8n <= not (s_c7(10) or s_c7(9)) or s_c7(11);
            if s_c7(11) = '1' or s_c7(10) = '1' then s_c8d <= (others => '1');
            elsif s_c7(9) = '1' then s_c8d <= unsigned(s_c7(8 downto 0));
            else s_c8d <= unsigned(not s_c7(8 downto 0)); end if;
            s_cq9 <= to_unsigned(C_CROM(to_integer(unsigned'(s_zc & s_c8d(8 downto 3)))), 8);
            s_c9d <= s_c8d; s_c9n <= s_c8n;
            s_cq10 <= s_cq9;
            if s_c9d > 447 then s_c10d <= to_unsigned(447, 9); else s_c10d <= s_c9d; end if;
            s_c10n <= s_c9n;
            if s_zc = 7 then v_m := s_c10d; else v_m := s_cq10 & '0'; end if;
            if s_c10n = '0' then v_o := 512 + resize(v_m, 10);
            elsif s_zc = 7 then v_o := 511 - resize(v_m, 10);
            else v_o := 512 - resize(v_m, 10); end if;
            s_c11 <= v_o(9 downto 2);
            s_c12 <= s_c11;                                              -- U, waiting for its V
        end if;
    end process p_wr;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            s_sin14 <= to_signed(C_WAVE(to_integer(s_sa13)), 10);
            s_cos14 <= to_signed(C_WAVE(to_integer(s_ca13)), 10);
            s_sin15 <= s_sin14; s_cos15 <= s_cos14;
        end if;
    end process;

    p_addr : process(clk)
        variable v_o : unsigned(15 downto 0);
        variable v_a : unsigned(16 downto 0);
        procedure edge(signal src : in signed(12 downto 0); signal addr : out unsigned(10 downto 0)) is
            variable n, r : signed(12 downto 0);
        begin
            -- every compare is on src against a registered bound, in parallel
            -- with the negate / subtract; the mux is the only serial step
            n := -src; r := s_w2m1 - src;
            if s_sw_mirror = '1' and src < 0 then
                if src > -C_EDGE then addr <= to_unsigned(C_EDGE, 11);
                elsif src < s_nwe13 then addr <= s_w_edge;
                else addr <= unsigned(n(10 downto 0)); end if;
            elsif s_sw_mirror = '1' and src >= s_wl13 then
                if src > s_rce13 then addr <= to_unsigned(C_EDGE, 11);
                elsif src < s_rwe13 then addr <= s_w_edge;
                else addr <= unsigned(r(10 downto 0)); end if;
            elsif src < C_EDGE then addr <= to_unsigned(C_EDGE, 11);
            elsif src > s_we13 then addr <= s_w_edge;
            else addr <= unsigned(src(10 downto 0)); end if;
        end procedure;
    begin
        if rising_edge(clk) then
            -- 8, 9: band level from the smoothed luma -- l/N of a cycle (Phase)
            --    or l/(N-1), full scale at the top band (Amp)
            s_wb8 <= f_x34(s_yn7, s_zl); s_yn8 <= s_yn7;
            if s_zl = 7 then s_lvl9 <= s_yn8(9 downto 2);
            elsif s_sw_bandamp = '1' then s_lvl9 <= f_bam(unsigned'(s_zl & f_lvl(s_wb8, s_zl)));
            else s_lvl9 <= f_bph(unsigned'(s_zl & f_lvl(s_wb8, s_zl))); end if;
            -- 10, 11: level * Spread / 256, operand split hi/lo
            s_bh10 <= s_lvl9(7 downto 4) * s_spread;
            s_bl10 <= s_lvl9(3 downto 0) * s_spread;
            v_o := shift_left(resize(s_bh10, 16), 4) + resize(s_bl10, 16);
            s_off11 <= v_o(15 downto 8);
            -- 11: horizontal phase DDA (Twist), reloaded with the line phase
            if s_avid_sr(9) = '0' then s_xph11 <= s_lphase; else s_xph11 <= s_xph11 + resize(s_tstep, 18); end if;
            -- 12: phase and band amplitude (Q8 gain)
            if s_sw_bandamp = '1' then
                s_ph12 <= s_xph11(17 downto 10);
                s_ba12 <= resize(s_off11, 9) + 32;                    -- 32..287
            else
                s_ph12 <= s_xph11(17 downto 10) + s_off11;
                s_ba12 <= to_unsigned(256, 9);
            end if;
            -- 13: ROM addresses (S8 picks the snapped half); amplitude
            s_sa13 <= s_sw_snap & s_ph12;
            if s_sw_cquarter = '1' then s_ca13 <= s_sw_snap & (s_ph12 + 64); else s_ca13 <= s_sw_snap & s_ph12; end if;
            v_a := s_amp * s_ba12;
            s_ampe13 <= v_a(16 downto 8);                             -- 0..286
            -- 14, 15 (ROM out 14, fabric 15)
            s_ampe14 <= s_ampe13; s_ampe15 <= s_ampe14;
            -- 16: products
            s_ps16 <= s_sin15 * signed(resize(s_ampe15, 10));
            s_pc16 <= s_cos15 * signed(resize(s_ampe15, 10));
            -- 17: addresses
            s_ay17 <= signed(resize(s_xs(16), 13)) + resize(shift_right(s_ps16, 8), 13);
            s_ac17 <= signed(resize(s_xs(16), 13)) + resize(shift_right(s_pc16, 8), 13);
            -- 18: edges
            edge(s_ay17, s_addrY);
            edge(s_ac17, s_addrC);
        end if;
    end process p_addr;

    -- line buffers: luma and chroma written at stage 13 (stage-12 data);
    -- read at 19
    p_lbY0 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdY0 <= lbY0(to_integer(s_addrY));
            if s_avid_sr(11) = '1' and s_lw = '0' then lbY0(to_integer(s_xs(12))) <= std_logic_vector(s_yq12); end if;
        end if;
    end process;
    p_lbY1 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdY1 <= lbY1(to_integer(s_addrY));
            if s_avid_sr(11) = '1' and s_lw = '1' then lbY1(to_integer(s_xs(12))) <= std_logic_vector(s_yq12); end if;
        end if;
    end process;
    p_lbU0 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdU0 <= lbU0(to_integer(s_addrC(10 downto 1)));
            if s_avid_sr(11) = '1' and s_xs(12)(0) = '1' and s_lw = '0' then lbU0(to_integer(s_xs(12)(10 downto 1))) <= std_logic_vector(s_c12); end if;
        end if;
    end process;
    p_lbU1 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdU1 <= lbU1(to_integer(s_addrC(10 downto 1)));
            if s_avid_sr(11) = '1' and s_xs(12)(0) = '1' and s_lw = '1' then lbU1(to_integer(s_xs(12)(10 downto 1))) <= std_logic_vector(s_c12); end if;
        end if;
    end process;
    p_lbV0 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdV0 <= lbV0(to_integer(s_addrC(10 downto 1)));
            if s_avid_sr(11) = '1' and s_xs(12)(0) = '1' and s_lw = '0' then lbV0(to_integer(s_xs(12)(10 downto 1))) <= std_logic_vector(s_c11); end if;
        end if;
    end process;
    p_lbV1 : process(clk)
    begin
        if rising_edge(clk) then
            s_rdV1 <= lbV1(to_integer(s_addrC(10 downto 1)));
            if s_avid_sr(11) = '1' and s_xs(12)(0) = '1' and s_lw = '1' then lbV1(to_integer(s_xs(12)(10 downto 1))) <= std_logic_vector(s_c11); end if;
        end if;
    end process;

    p_pix : process(clk)
        variable v_sy, v_su, v_sv : unsigned(11 downto 0);
        variable v_d : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- 20: fetch the bank written by the line above; swap U/V when its
            --     hsync->avid parity differs from this line's
            if s_lw = '0' then
                s_wet_y <= unsigned(s_rdY1);
                if s_rowswap = '1' then s_wet_u <= unsigned(s_rdV1) & "00"; s_wet_v <= unsigned(s_rdU1) & "00";
                else s_wet_u <= unsigned(s_rdU1) & "00"; s_wet_v <= unsigned(s_rdV1) & "00"; end if;
            else
                s_wet_y <= unsigned(s_rdY0);
                if s_rowswap = '1' then s_wet_u <= unsigned(s_rdV0) & "00"; s_wet_v <= unsigned(s_rdU0) & "00";
                else s_wet_u <= unsigned(s_rdU0) & "00"; s_wet_v <= unsigned(s_rdV0) & "00"; end if;
            end if;
            -- 21: outside the line the last pixel stays
            if s_avid_sr(19) = '1' then
                s_y21 <= s_wet_y; s_u21 <= s_wet_u; s_v21 <= s_wet_v;
            end if;
            -- 22..23: horizontal [1 2 1]/4 on Y/U/V (g1 the centre); the first and
            --     the last pixel are their own outer neighbours
            s_g1y <= s_y21; s_g1u <= s_u21; s_g1v <= s_v21;
            if s_avid_sr(21) = '0' then s_g2y <= s_y21; s_g2u <= s_u21; s_g2v <= s_v21;
            else                        s_g2y <= s_g1y; s_g2u <= s_g1u; s_g2v <= s_g1v; end if;
            v_sy := resize(s_g2y, 12) + shift_left(resize(s_g1y, 12), 1) + resize(s_y21, 12);
            v_su := resize(s_g2u, 12) + shift_left(resize(s_g1u, 12), 1) + resize(s_u21, 12);
            v_sv := resize(s_g2v, 12) + shift_left(resize(s_g1v, 12), 1) + resize(s_v21, 12);
            s_y23 <= v_sy(11 downto 2); s_u23 <= v_su(11 downto 2); s_v23 <= v_sv(11 downto 2);
            -- 24: luma toward black, 64 + 13/16 (y - 64) (white 940 -> 777); gate
            v_d := s_y23 - 64;
            if s_avid_sr(22) = '1' then
                s_y24 <= s_y23 - shift_right(v_d, 3) - shift_right(v_d, 4);
                s_u24 <= s_u23; s_v24 <= s_v23;
            else
                s_y24 <= to_unsigned(64, 10); s_u24 <= to_unsigned(512, 10); s_v24 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_pix;

    data_out.y       <= std_logic_vector(s_y24);
    data_out.u       <= std_logic_vector(s_u24);
    data_out.v       <= std_logic_vector(s_v24);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_sr(C_LAT - 1);
    data_out.avid    <= s_avid_sr(C_LAT - 1);

end architecture flutter;
