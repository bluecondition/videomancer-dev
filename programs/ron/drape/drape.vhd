-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- This file is part of Videomancer Community Programs.
-- See LICENSE file in the repository root for full license text.
--
-- Drape v1.4: captures the scanline at a split point and drapes it downward
-- like hanging fabric, fanning out from centre, leaning, swaying and fading
-- to black.
--
-- Concept:
--   Rows above the Split show the input untouched. The rows just above it
--   (8 virtual rows at 1080p, 16 elsewhere) and the Split row itself are
--   averaged into a line buffer, so camera grain does not run down the
--   drape as flickering streaks. Every row below replays that line through
--   a perspective scale about the centre column (with Hang = Up everything
--   is upside down: the rows just below the Split are averaged and the rows
--   above it replay the line, one field late):
--     src_x = base + (x - centre) * s,   s = 1 / (1 + e/256)        (Fan)
--                                        s = triangle(e), +1..-1    (Pleat)
--   where e grows with depth past the Stretch line and with P12 Spread.
--   Fan gives columns that are straight lines converging on a vanishing
--   point; Pleat folds the line back and forth -- columns fan out, pinch to
--   a point, flip and return, repeatedly. s is signed 4096 = 1.0; the Fan
--   reciprocal comes from a 13-step serial divider that runs in each hblank.
--   base = centre + lean * dy, lean = Twist + Sway wave (+ blur group-delay
--   compensation). Out-of-range reads are REFLECTED at the picture edges.
--
-- Chroma: the encoder decides Cb vs Cr by counting from hsync, but the
-- program's U/V labels follow avid, and the hsync->avid offset parity can
-- differ between the captured row and a display row. Replaying one row's
-- U/V on every row swapped Cb/Cr on mismatched rows (v1.1: green/magenta
-- cast on hardware). Each pixel keeps its own U/V pair (coherent, so no
-- edge fringing -- v1.2's parity-forced single chroma read mixed Cb/Cr
-- from different pixels = dark lines at colour edges) and U/V are
-- SWAPPED on rows whose hsync->avid parity differs from the capture's.
--
-- Rows are counted on ACTIVE lines only (advance at avid fall, reset at
-- vsync, height captured on the increment branch). Per-row values are
-- recomputed in the hblank after each avid fall (~75 clocks) and sampled
-- once per pixel at stage 2.
--
-- v1.3.2 resolution scaling: rows are VIRTUAL 1080-line units (a Q.8 row
-- accumulator stepped per active line from the timing ID), so the split,
-- stretch, fade, onset, sway wavelength and spread depth are the same
-- fractions of the screen height at SD / 720p / 1080p (1080p bit-
-- identical). The lean (Twist + Sway) depth is divided by the x step so
-- the lean angle matches too. Pixel-scale: blur, its 25 px compensation.
--
-- Pixel pipeline (LATENCY = 10, identical in every mode):
--   s1   register counters; blur IIRs on data_in
--   s2   dx = x - centre; sample per-row values
--   s3   dx * s split into hi/lo partial products
--   s3a  partial-product sum
--   s3b  rd = base + (dx*s >> 12)
--   s3c  edge reflection
--   s4   BRAM read (EBR output register)
--   s4b  fabric register on BRAM data (U/V row swap)
--   sa, sb  captured rows only: difference, quarter step, BRAM write
--   s6   fade toward black (Y 64, U/V 512)
--   s7   blanking gate / passthrough+bypass / drape
--
-- Register map:
--   registers_in(0)    K1 Split   capture row, 0..H-1 (deadbanded, per field)
--   registers_in(1)    K2 Stretch where the fan begins, as a fraction of the
--                                 distance from the split to the bottom
--   registers_in(2)    K3 Fade    fade length below Stretch; 100% = no fade
--   registers_in(3)    K4 Twist   lean, centred at 512, +/-0.5 px per row
--   registers_in(4)    K5 Onset   0 = fan starts with a kink, up = eases in
--                                 over up to ~480 rows
--   registers_in(5)    K6 Sway    travelling-wave sway, amplitude grows with
--                                 depth; speed rises with the knob; the
--                                 bottom 1/16 of travel is a still zone
--   registers_in(6)(0) S7  Blur   one-pole IIR on the captured line (source
--                                 space, so it widens with the fan)
--   registers_in(6)(1) S8  Shape  Fan / Pleat
--   registers_in(6)(2) S9  Freeze stop capturing: the held line keeps
--                                 draping while Split moves
--   registers_in(6)(3) S10 Hang   Down / Up: which side of the Split hangs
--   registers_in(6)(4) S11 Bypass latency-matched passthrough
--   registers_in(7)    P12 Spread fan strength; two-slope curve, 100% runs
--                                 the drape into its vanishing point
--
-- BRAM: 3 x 2048x10 line buffers (Y/U/V, 15 EBR) + 256x8 sine ROM +
-- 256x16 Fade / Onset slope ROM.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture drape of program_top is
    -- IO-align pad: 2 register stages after the program's own output so the
    -- data_in -> data_out latency (10 + 2 = 12 clocks) is a multiple of 4,
    -- as the SDK requires; must match processing_delay_clks in the TOML.
    constant C_PROCESSING_DELAY_CLKS : natural := 12;
    signal s_io_align_in : t_video_stream_yuv444_30b;
    type t_io_align_pad is array (0 to 1) of t_video_stream_yuv444_30b;
    signal s_io_align_pad : t_io_align_pad;

    constant LATENCY     : integer := 10;
    constant C_ADDR_BITS : integer := 11;
    constant C_BLUR_COMP : integer := 25;  -- one-pole IIR group delay (px)
    constant C_Y_BLACK   : unsigned(9 downto 0) := to_unsigned(64, 10);
    constant C_UV_ZERO   : unsigned(9 downto 0) := to_unsigned(512, 10);


    -- Fade and Onset slopes, 1/64 per row: one knot every 8 knob counts, read
    -- eight times a loop and averaged, so the length moves with every count.
    --   0..127   Fade:  rows to black = 4096 * 64 / slope (4 .. ~1450 at
    --            knob 864), then running out evenly to 0 = no fade at 1008
    --   128..255 Onset: rows to full strength = 1024 * 64 / slope (1 .. 512)
    type t_slope_rom is array(0 to 255) of unsigned(15 downto 0);
    constant C_SLOPE_ROM : t_slope_rom := (
        x"FFC0", x"F8DB", x"E5A1", x"CB70", x"AF6C", x"9509", x"7DE4", x"6A5E",
        x"5A3A", x"4CFC", x"4223", x"3939", x"31DD", x"2BBF", x"26A1", x"2252",
        x"1EA9", x"1B89", x"18DA", x"1687", x"1482", x"12BD", x"1130", x"0FD1",
        x"0E99", x"0D84", x"0C8B", x"0BAD", x"0AE4", x"0A2E", x"098A", x"08F4",
        x"086C", x"07EF", x"077D", x"0714", x"06B3", x"065A", x"0608", x"05BB",
        x"0574", x"0532", x"04F5", x"04BC", x"0486", x"0454", x"0425", x"03F9",
        x"03D0", x"03A9", x"0385", x"0362", x"0341", x"0323", x"0306", x"02EA",
        x"02D0", x"02B7", x"02A0", x"0289", x"0274", x"0260", x"024D", x"023A",
        x"0229", x"0218", x"0208", x"01F9", x"01EA", x"01DC", x"01CF", x"01C2",
        x"01B5", x"01AA", x"019E", x"0193", x"0189", x"017F", x"0174", x"0169",
        x"015F", x"0156", x"014C", x"0144", x"013B", x"0133", x"012B", x"0124",
        x"011C", x"0115", x"010F", x"0108", x"0102", x"00FC", x"00F6", x"00F0",
        x"00EB", x"00E6", x"00E0", x"00DC", x"00D7", x"00D2", x"00CE", x"00C9",
        x"00C5", x"00C1", x"00BD", x"00B9", x"00B6", x"00AC", x"00A1", x"0097",
        x"008D", x"0083", x"0079", x"006F", x"0065", x"005B", x"0051", x"0047",
        x"003D", x"0032", x"0028", x"001E", x"0014", x"000A", x"0000", x"0000",
        x"FFC0", x"F8DB", x"E5A1", x"CB70", x"AF6C", x"9509", x"7DE4", x"6A5E",
        x"5A3A", x"4CFC", x"4223", x"3939", x"31DD", x"2BBF", x"26A1", x"2252",
        x"1EA9", x"1B89", x"18DA", x"1687", x"1482", x"12BD", x"1130", x"0FD1",
        x"0E99", x"0D84", x"0C8B", x"0BAD", x"0AE4", x"0A2E", x"098A", x"08F4",
        x"086C", x"07EF", x"077D", x"0714", x"06B3", x"065A", x"0608", x"05BB",
        x"0574", x"0532", x"04F5", x"04BC", x"0486", x"0454", x"0425", x"03F9",
        x"03D0", x"03A9", x"0385", x"0362", x"0341", x"0323", x"0306", x"02EA",
        x"02D0", x"02B7", x"02A0", x"0289", x"0274", x"0260", x"024D", x"023A",
        x"0229", x"0218", x"0208", x"01F9", x"01EA", x"01DC", x"01CF", x"01C2",
        x"01B5", x"01AA", x"019E", x"0193", x"0189", x"017F", x"0174", x"0169",
        x"015F", x"0156", x"014C", x"0144", x"013B", x"0133", x"012B", x"0124",
        x"011C", x"0115", x"010F", x"0108", x"0102", x"00FC", x"00F6", x"00F0",
        x"00EB", x"00E6", x"00E0", x"00DC", x"00D7", x"00D2", x"00CE", x"00C9",
        x"00C5", x"00C1", x"00BD", x"00B9", x"00B6", x"00B2", x"00AF", x"00AB",
        x"00A8", x"00A5", x"00A2", x"009F", x"009C", x"0099", x"0096", x"0093",
        x"0091", x"008E", x"008C", x"0089", x"0087", x"0085", x"0082", x"0080"
    );

    type t_sin_lut is array(0 to 255) of signed(7 downto 0);
    constant SIN_LUT : t_sin_lut := (
        to_signed(   0, 8), to_signed(   3, 8), to_signed(   6, 8), to_signed(   9, 8), to_signed(  12, 8), to_signed(  16, 8), to_signed(  19, 8), to_signed(  22, 8),
        to_signed(  25, 8), to_signed(  28, 8), to_signed(  31, 8), to_signed(  34, 8), to_signed(  37, 8), to_signed(  40, 8), to_signed(  43, 8), to_signed(  46, 8),
        to_signed(  49, 8), to_signed(  51, 8), to_signed(  54, 8), to_signed(  57, 8), to_signed(  60, 8), to_signed(  63, 8), to_signed(  65, 8), to_signed(  68, 8),
        to_signed(  71, 8), to_signed(  73, 8), to_signed(  76, 8), to_signed(  78, 8), to_signed(  81, 8), to_signed(  83, 8), to_signed(  85, 8), to_signed(  88, 8),
        to_signed(  90, 8), to_signed(  92, 8), to_signed(  94, 8), to_signed(  96, 8), to_signed(  98, 8), to_signed( 100, 8), to_signed( 102, 8), to_signed( 104, 8),
        to_signed( 106, 8), to_signed( 107, 8), to_signed( 109, 8), to_signed( 111, 8), to_signed( 112, 8), to_signed( 113, 8), to_signed( 115, 8), to_signed( 116, 8),
        to_signed( 117, 8), to_signed( 118, 8), to_signed( 120, 8), to_signed( 121, 8), to_signed( 122, 8), to_signed( 122, 8), to_signed( 123, 8), to_signed( 124, 8),
        to_signed( 125, 8), to_signed( 125, 8), to_signed( 126, 8), to_signed( 126, 8), to_signed( 126, 8), to_signed( 127, 8), to_signed( 127, 8), to_signed( 127, 8),
        to_signed( 127, 8), to_signed( 127, 8), to_signed( 127, 8), to_signed( 127, 8), to_signed( 126, 8), to_signed( 126, 8), to_signed( 126, 8), to_signed( 125, 8),
        to_signed( 125, 8), to_signed( 124, 8), to_signed( 123, 8), to_signed( 122, 8), to_signed( 122, 8), to_signed( 121, 8), to_signed( 120, 8), to_signed( 118, 8),
        to_signed( 117, 8), to_signed( 116, 8), to_signed( 115, 8), to_signed( 113, 8), to_signed( 112, 8), to_signed( 111, 8), to_signed( 109, 8), to_signed( 107, 8),
        to_signed( 106, 8), to_signed( 104, 8), to_signed( 102, 8), to_signed( 100, 8), to_signed(  98, 8), to_signed(  96, 8), to_signed(  94, 8), to_signed(  92, 8),
        to_signed(  90, 8), to_signed(  88, 8), to_signed(  85, 8), to_signed(  83, 8), to_signed(  81, 8), to_signed(  78, 8), to_signed(  76, 8), to_signed(  73, 8),
        to_signed(  71, 8), to_signed(  68, 8), to_signed(  65, 8), to_signed(  63, 8), to_signed(  60, 8), to_signed(  57, 8), to_signed(  54, 8), to_signed(  51, 8),
        to_signed(  49, 8), to_signed(  46, 8), to_signed(  43, 8), to_signed(  40, 8), to_signed(  37, 8), to_signed(  34, 8), to_signed(  31, 8), to_signed(  28, 8),
        to_signed(  25, 8), to_signed(  22, 8), to_signed(  19, 8), to_signed(  16, 8), to_signed(  12, 8), to_signed(   9, 8), to_signed(   6, 8), to_signed(   3, 8),
        to_signed(   0, 8), to_signed(  -3, 8), to_signed(  -6, 8), to_signed(  -9, 8), to_signed( -12, 8), to_signed( -16, 8), to_signed( -19, 8), to_signed( -22, 8),
        to_signed( -25, 8), to_signed( -28, 8), to_signed( -31, 8), to_signed( -34, 8), to_signed( -37, 8), to_signed( -40, 8), to_signed( -43, 8), to_signed( -46, 8),
        to_signed( -49, 8), to_signed( -51, 8), to_signed( -54, 8), to_signed( -57, 8), to_signed( -60, 8), to_signed( -63, 8), to_signed( -65, 8), to_signed( -68, 8),
        to_signed( -71, 8), to_signed( -73, 8), to_signed( -76, 8), to_signed( -78, 8), to_signed( -81, 8), to_signed( -83, 8), to_signed( -85, 8), to_signed( -88, 8),
        to_signed( -90, 8), to_signed( -92, 8), to_signed( -94, 8), to_signed( -96, 8), to_signed( -98, 8), to_signed(-100, 8), to_signed(-102, 8), to_signed(-104, 8),
        to_signed(-106, 8), to_signed(-107, 8), to_signed(-109, 8), to_signed(-111, 8), to_signed(-112, 8), to_signed(-113, 8), to_signed(-115, 8), to_signed(-116, 8),
        to_signed(-117, 8), to_signed(-118, 8), to_signed(-120, 8), to_signed(-121, 8), to_signed(-122, 8), to_signed(-122, 8), to_signed(-123, 8), to_signed(-124, 8),
        to_signed(-125, 8), to_signed(-125, 8), to_signed(-126, 8), to_signed(-126, 8), to_signed(-126, 8), to_signed(-127, 8), to_signed(-127, 8), to_signed(-127, 8),
        to_signed(-127, 8), to_signed(-127, 8), to_signed(-127, 8), to_signed(-127, 8), to_signed(-126, 8), to_signed(-126, 8), to_signed(-126, 8), to_signed(-125, 8),
        to_signed(-125, 8), to_signed(-124, 8), to_signed(-123, 8), to_signed(-122, 8), to_signed(-122, 8), to_signed(-121, 8), to_signed(-120, 8), to_signed(-118, 8),
        to_signed(-117, 8), to_signed(-116, 8), to_signed(-115, 8), to_signed(-113, 8), to_signed(-112, 8), to_signed(-111, 8), to_signed(-109, 8), to_signed(-107, 8),
        to_signed(-106, 8), to_signed(-104, 8), to_signed(-102, 8), to_signed(-100, 8), to_signed( -98, 8), to_signed( -96, 8), to_signed( -94, 8), to_signed( -92, 8),
        to_signed( -90, 8), to_signed( -88, 8), to_signed( -85, 8), to_signed( -83, 8), to_signed( -81, 8), to_signed( -78, 8), to_signed( -76, 8), to_signed( -73, 8),
        to_signed( -71, 8), to_signed( -68, 8), to_signed( -65, 8), to_signed( -63, 8), to_signed( -60, 8), to_signed( -57, 8), to_signed( -54, 8), to_signed( -51, 8),
        to_signed( -49, 8), to_signed( -46, 8), to_signed( -43, 8), to_signed( -40, 8), to_signed( -37, 8), to_signed( -34, 8), to_signed( -31, 8), to_signed( -28, 8),
        to_signed( -25, 8), to_signed( -22, 8), to_signed( -19, 8), to_signed( -16, 8), to_signed( -12, 8), to_signed(  -9, 8), to_signed(  -6, 8), to_signed(  -3, 8)
    );

    ----------------------------------------------------------------------------
    -- Counters
    ----------------------------------------------------------------------------
    signal prev_hsync_n : std_logic := '1';
    signal prev_vsync_n : std_logic := '1';
    signal prev_avid    : std_logic := '0';
    signal pixel_x      : unsigned(11 downto 0) := (others => '0');
    signal max_x_r      : unsigned(11 downto 0) := to_unsigned(1920, 12);
    -- Rows are VIRTUAL 1080-line units (v1.3.2): aline_a / row_ya are Q.8
    -- accumulators stepped by r_ys per active line, so the split, stretch,
    -- fade, onset, sway wavelength and spread depth are fractions of the
    -- screen height in every mode (1080p: step 1.0, bit-identical).
    signal aline_a      : unsigned(19 downto 0) := (others => '0');
    signal h_cnt        : unsigned(10 downto 0) := to_unsigned(1080, 11);
    signal max_y_r      : unsigned(10 downto 0) := to_unsigned(1080, 11);
    signal row_ya       : unsigned(19 downto 0) := (others => '0');
    signal r_ys         : unsigned(11 downto 0) := to_unsigned(256, 12);  -- Q4.8 per field line
    signal r_xcl        : unsigned(1 downto 0)  := "00";  -- x step 0: 1.0, 1: 1.5 (720p), 2: 2.0 (SD)
    signal saw_active   : std_logic := '0';
    signal sway_ph      : unsigned(12 downto 0) := (others => '0');  -- 1/8 steps
    signal hpar         : std_logic := '0';  -- clock parity since hsync
    signal line_par     : std_logic := '0';  -- hsync->avid parity, this line
    signal cap_par      : std_logic := '0';  -- same, of the stored line
    signal cap_first    : std_logic := '1';  -- next captured row starts the average
    signal row_swap_r   : std_logic := '0';  -- U/V swap of the stored line for this row

    ----------------------------------------------------------------------------
    -- Registered controls + per-frame geometry
    ----------------------------------------------------------------------------
    signal k1_r, k1_held : unsigned(9 downto 0) := to_unsigned(650, 10);
    signal k1_diff       : signed(10 downto 0) := (others => '0');
    signal k1_move       : std_logic := '0';
    signal k2_r, k3_r, k4_r, k5_r, k6_r, k12_r : unsigned(9 downto 0) := (others => '0');
    signal blur_r, pleat_r, freeze_r, bypass_r : std_logic := '0';
    signal freeze_f, up_f : std_logic := '0';  -- Freeze and Hang, taken once per field
    signal win16_r       : std_logic := '0';   -- capture window: 8 or 16 virtual rows
    signal cap_blur_r    : std_logic := '0';

    signal split_mul     : unsigned(20 downto 0) := (others => '0');
    signal split_y_r     : unsigned(10 downto 0) := (others => '0');
    signal rem_r         : unsigned(10 downto 0) := (others => '0');
    signal stretch_mul   : unsigned(20 downto 0) := (others => '0');
    signal stretch_off_r : unsigned(10 downto 0) := to_unsigned(8, 11);
    signal centre_r      : unsigned(10 downto 0) := to_unsigned(960, 11);
    signal centre_c_r    : signed(14 downto 0) := to_signed(960, 15);
    signal wm1_r         : signed(14 downto 0) := to_signed(1919, 15);
    signal w2m1_r        : signed(14 downto 0) := to_signed(3839, 15);
    -- slope reader (16-clock loop on div_cnt, Fade and Onset in turn)
    signal sl_sel        : std_logic := '0';
    signal sl_k          : unsigned(9 downto 0) := (others => '0');
    signal sl_addr       : unsigned(7 downto 0) := (others => '0');
    signal sl_q          : unsigned(15 downto 0) := (others => '0');
    signal sl_acc        : unsigned(18 downto 0) := (others => '0');
    signal fade_slope_r  : unsigned(15 downto 0) := (others => '0');  -- 1/64 per row
    signal onset_slope_r : unsigned(15 downto 0) := (others => '0');
    signal twist_t_r     : signed(10 downto 0) := (others => '0');
    signal sway_step_r   : unsigned(4 downto 0) := to_unsigned(4, 5);
    signal sway_a, sway_b : unsigned(8 downto 0) := (others => '0');  -- step x 8 / field rate
    signal sp_lin_r      : unsigned(10 downto 0) := (others => '0');
    signal sp_hi_r       : unsigned(8 downto 0) := (others => '0');
    signal sp_hi13_r     : unsigned(12 downto 0) := (others => '0');
    signal g_r           : unsigned(13 downto 0) := (others => '0');

    ----------------------------------------------------------------------------
    -- Per-row pipeline (free-running off row_y; settles within ~45 clocks)
    ----------------------------------------------------------------------------
    signal r1_dysq       : signed(20 downto 0) := (others => '0');  -- Q.8 virtual rows
    signal r2_dy         : unsigned(10 downto 0) := (others => '0');
    signal r2_dyh        : std_logic := '0';                         -- its half-row bit
    signal r2_win        : std_logic := '0';                         -- captured row
    signal r2_drape      : std_logic := '0';
    signal r3_dyst       : unsigned(10 downto 0) := (others => '0');
    signal r3_dy         : unsigned(10 downto 0) := (others => '0');
    signal r3_dyh        : std_logic := '0';
    signal r3_drape      : std_logic := '0';
    signal r3_sidx       : unsigned(7 downto 0) := (others => '0');
    signal r4_sin        : signed(7 downto 0) := (others => '0');
    -- serial products depth x slope (same 16-clock loop), saturating
    signal r4_sh         : unsigned(10 downto 0) := (others => '0');
    signal r4_gain_acc   : unsigned(16 downto 0) := (others => '0');
    signal r4_fade_acc   : unsigned(18 downto 0) := (others => '0');
    signal r5_gain       : unsigned(9 downto 0) := (others => '0');
    signal r5_fade_a     : unsigned(9 downto 0) := (others => '0');
    signal r6_sa         : signed(14 downto 0) := (others => '0');
    signal r6_dyeff_mul  : unsigned(20 downto 0) := (others => '0');
    signal r6_d5         : unsigned(14 downto 0) := (others => '0');  -- 720p depth: / 1.5 as x 341 / 1024
    signal r6_d85        : unsigned(18 downto 0) := (others => '0');
    signal r6_d341       : unsigned(20 downto 0) := (others => '0');
    signal r7_lean       : signed(12 downto 0) := (others => '0');
    signal r7_dyeff      : unsigned(10 downto 0) := (others => '0');
    signal r7_dy         : unsigned(10 downto 0) := (others => '0');
    signal r8_lean_mul   : signed(24 downto 0) := (others => '0');
    signal r8_ep_hi      : unsigned(17 downto 0) := (others => '0');
    signal r8_ep_lo      : unsigned(17 downto 0) := (others => '0');
    signal r9_off        : signed(12 downto 0) := (others => '0');
    signal r9_e_mul      : unsigned(24 downto 0) := (others => '0');
    signal r10_e         : unsigned(13 downto 0) := (others => '0');
    signal r11_e         : unsigned(13 downto 0) := (others => '0');
    signal r11_pm        : signed(13 downto 0) := (others => '0');
    signal r11_pneg      : std_logic := '0';
    signal r12_qp        : signed(13 downto 0) := (others => '0');

    -- Serial divider: Q = 2^20 / (256 + e), 13 quotient bits, 16-clock loop
    signal div_cnt       : unsigned(3 downto 0) := (others => '0');
    signal div_d         : unsigned(14 downto 0) := to_unsigned(256, 15);
    signal div_rem       : unsigned(16 downto 0) := (others => '0');
    signal div_q         : unsigned(12 downto 0) := (others => '0');
    signal div_res       : unsigned(12 downto 0) := to_unsigned(4096, 13);

    -- Values sampled by the pixel path at stage 2
    signal row_drape_r   : std_logic := '0';
    signal row_capture_r : std_logic := '0';
    signal row_fade_a_r  : unsigned(9 downto 0) := (others => '0');
    signal row_q_r       : signed(13 downto 0) := to_signed(4096, 14);
    signal row_base_r    : signed(14 downto 0) := (others => '0');

    ----------------------------------------------------------------------------
    -- Pixel pipeline
    ----------------------------------------------------------------------------
    signal s1_avid       : std_logic := '0';
    signal s1_px         : unsigned(11 downto 0) := (others => '0');
    -- Blur: one-pole (k=5, ~31 px) per channel
    signal iir_y, iir_u, iir_v : unsigned(13 downto 0) := (others => '0');

    signal s2_dx         : signed(12 downto 0) := (others => '0');
    signal s2_avid, s2_drape, s2_cap : std_logic := '0';
    signal s2_fade       : unsigned(9 downto 0) := (others => '0');
    signal s2_q          : signed(13 downto 0) := (others => '0');
    signal s2_base       : signed(14 downto 0) := (others => '0');

    signal s3_ph         : signed(19 downto 0) := (others => '0');
    signal s3_pl         : signed(20 downto 0) := (others => '0');
    signal s3_avid, s3_drape, s3_cap : std_logic := '0';
    signal s3_fade       : unsigned(9 downto 0) := (others => '0');
    signal s3_base       : signed(14 downto 0) := (others => '0');

    signal s3a_psum      : signed(26 downto 0) := (others => '0');
    signal s3a_avid, s3a_drape, s3a_cap : std_logic := '0';
    signal s3a_fade      : unsigned(9 downto 0) := (others => '0');
    signal s3a_base      : signed(14 downto 0) := (others => '0');

    signal s3b_rd        : signed(14 downto 0) := (others => '0');
    signal s3b_avid, s3b_drape, s3b_cap : std_logic := '0';
    signal s3b_fade      : unsigned(9 downto 0) := (others => '0');

    signal s3c_rd        : unsigned(C_ADDR_BITS-1 downto 0) := (others => '0');
    signal s3c_we        : std_logic := '0';
    signal s3c_drape     : std_logic := '0';
    signal s3c_fade      : unsigned(9 downto 0) := (others => '0');

    -- Line buffers, initialised to neutral black (never green)
    type t_line_ram is array(0 to 2047) of std_logic_vector(9 downto 0);
    signal s_ram_y : t_line_ram := (others => "0001000000");
    signal s_ram_u : t_line_ram := (others => "1000000000");
    signal s_ram_v : t_line_ram := (others => "1000000000");
    -- No read-while-write collision that matters: on captured rows the write
    -- follows the read of the same pixel by four clocks; drape rows never write.
    attribute no_rw_check : boolean;
    attribute no_rw_check of s_ram_y : signal is true;
    attribute no_rw_check of s_ram_u : signal is true;
    attribute no_rw_check of s_ram_v : signal is true;

    signal s4_lb_y, s4_lb_u, s4_lb_v : std_logic_vector(9 downto 0) := (others => '0');
    signal s4_drape      : std_logic := '0';
    signal s4_fade       : unsigned(9 downto 0) := (others => '0');
    signal s4b_lb_y, s4b_lb_u, s4b_lb_v : unsigned(9 downto 0) := (others => '0');
    signal s4b_drape     : std_logic := '0';
    signal s4b_fade      : unsigned(9 downto 0) := (others => '0');

    -- Capture: the stored line moves a quarter of the way to each captured
    -- row (read, difference, write back at the same pixel)
    signal s4_we, s4b_we, sa_we, sb_we, sb_we_d : std_logic := '0';
    signal s4b_ny, s4b_nu, s4b_nv : unsigned(9 downto 0) := (others => '0');
    signal sa_oy, sa_ou, sa_ov : unsigned(9 downto 0) := (others => '0');
    signal sa_dy, sa_du, sa_dv : signed(10 downto 0) := (others => '0');
    signal sb_wy, sb_wu, sb_wv : unsigned(9 downto 0) := (others => '0');
    signal cap_wa        : unsigned(C_ADDR_BITS-1 downto 0) := (others => '0');

    signal s6_y, s6_u, s6_v : unsigned(9 downto 0) := (others => '0');
    signal s6_drape      : std_logic := '0';
    signal s7_y          : unsigned(9 downto 0) := C_Y_BLACK;
    signal s7_u, s7_v    : unsigned(9 downto 0) := C_UV_ZERO;

    ----------------------------------------------------------------------------
    -- Sync + dry-video delay lines (entry i = i+1 clocks old)
    ----------------------------------------------------------------------------
    type t_bit_sr is array(0 to LATENCY-1) of std_logic;
    signal s_hsync_sr : t_bit_sr := (others => '1');
    signal s_vsync_sr : t_bit_sr := (others => '1');
    signal s_field_sr : t_bit_sr := (others => '1');
    signal s_avid_sr  : t_bit_sr := (others => '0');

    type t_data_sr is array(0 to LATENCY-2) of std_logic_vector(9 downto 0);
    signal s_y_dly : t_data_sr := (others => (others => '0'));
    signal s_u_dly : t_data_sr := (others => (others => '0'));
    signal s_v_dly : t_data_sr := (others => (others => '0'));

    -- One-pole low-pass step: acc + ((x << 4) - acc) >> k, acc in 10.4
    function f_iir(acc : unsigned(13 downto 0); x : std_logic_vector(9 downto 0);
                   k : natural) return unsigned is
        variable xs : unsigned(14 downto 0);
        variable d  : signed(14 downto 0);
        variable r  : signed(14 downto 0);
    begin
        xs := shift_left(resize(unsigned(x), 15), 4);
        d  := signed(xs) - signed(resize(acc, 15));
        r  := signed(resize(acc, 15)) + shift_right(d, k);
        return unsigned(r(13 downto 0));
    end function;

    -- old + difference / 4, rounded
    function f_quarter(o : unsigned(9 downto 0); d : signed(10 downto 0))
        return unsigned is
        variable r : signed(12 downto 0);
    begin
        r := signed("00" & o & '1') + resize(d(10 downto 1), 13);
        return unsigned(r(10 downto 1));
    end function;

    -- Resolution scaling: virtual rows per FIELD line, Q4.8 (1080 / active
    -- field lines, doubled for interlace), from the timing ID.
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

begin

    main_p : process(clk)
        variable v_rem     : signed(12 downto 0);
        variable v_an      : unsigned(19 downto 0);
        variable v_sk      : unsigned(10 downto 0);
        variable v_ga      : unsigned(17 downto 0);
        variable v_fa      : unsigned(19 downto 0);
        variable v_dyst    : signed(11 downto 0);
        variable v_dy3     : unsigned(12 downto 0);
        variable v_rd      : signed(14 downto 0);
        variable v_div_sub : unsigned(16 downto 0);
        variable y_mul, u_mul, v_mul : unsigned(19 downto 0);
        variable alpha_inv : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -------------------------------------------------------------------
            -- Controls
            -------------------------------------------------------------------
            k1_r     <= unsigned(registers_in(0)(9 downto 0));
            k2_r     <= unsigned(registers_in(1)(9 downto 0));
            k3_r     <= unsigned(registers_in(2)(9 downto 0));
            k4_r     <= unsigned(registers_in(3)(9 downto 0));
            k5_r     <= unsigned(registers_in(4)(9 downto 0));
            k6_r     <= unsigned(registers_in(5)(9 downto 0));
            k12_r    <= unsigned(registers_in(7)(9 downto 0));
            blur_r   <= registers_in(6)(0);
            pleat_r  <= registers_in(6)(1);
            freeze_r <= registers_in(6)(2);
            bypass_r <= registers_in(6)(4);

            -- Split deadband: free-running decision, loaded once per field
            k1_diff <= signed('0' & k1_r) - signed('0' & k1_held);
            if k1_diff > 2 or k1_diff < -2 then
                k1_move <= '1';
            else
                k1_move <= '0';
            end if;

            -- Resolution scaling: per-mode steps, decoded every clock (the
            -- timing ID is static while a mode runs)
            r_ys <= f_vstep_y(registers_in(8)(3 downto 0));
            case to_integer(unsigned(registers_in(8)(3 downto 0))) is
                when 3 | 7 | 9 | 11 | 13 | 15 => win16_r <= '0';
                when others                   => win16_r <= '1';
            end case;
            case to_integer(unsigned(registers_in(8)(3 downto 0))) is
                when 0 | 4 | 8 | 12 => r_xcl <= "10";
                when 5 | 6 | 14     => r_xcl <= "01";
                when others         => r_xcl <= "00";
            end case;

            -------------------------------------------------------------------
            -- Counters. Rows count ACTIVE lines: advance at avid fall, reset
            -- at vsync (idempotent, serration-safe). Height is taken from
            -- h_cnt, which only changes on active lines.  Rows and height
            -- are virtual 1080-line units (integer part of the Q.8 count).
            -------------------------------------------------------------------
            prev_hsync_n <= data_in.hsync_n;
            prev_vsync_n <= data_in.vsync_n;
            prev_avid    <= data_in.avid;

            if data_in.avid = '1' then
                pixel_x    <= pixel_x + 1;
                saw_active <= '1';
            end if;

            hpar <= not hpar;
            if data_in.hsync_n = '0' and prev_hsync_n = '1' then
                if pixel_x > to_unsigned(32, 12) then
                    max_x_r <= pixel_x;
                end if;
                pixel_x <= (others => '0');
                hpar    <= '0';
            end if;

            if data_in.avid = '1' and prev_avid = '0' then
                line_par <= hpar;
            end if;

            if data_in.avid = '0' and prev_avid = '1' then
                v_an    := aline_a + resize(r_ys, 20);
                aline_a <= v_an;
                h_cnt   <= v_an(18 downto 8);
                row_ya  <= v_an;
            end if;

            if data_in.vsync_n = '0' and prev_vsync_n = '1' then
                aline_a <= (others => '0');
                row_ya  <= (others => '0');
                if h_cnt > to_unsigned(32, 11) then
                    max_y_r <= h_cnt;
                end if;
                if k1_move = '1' then
                    k1_held <= k1_r;
                end if;
                freeze_f  <= freeze_r;
                up_f      <= registers_in(6)(3);
                cap_first <= '1';
                -- Sway phase: an increment, so guard against serrated vsync
                if saw_active = '1' then
                    sway_ph    <= sway_ph + resize(sway_a, 13) + resize(sway_b, 13);
                    saw_active <= '0';
                end if;
            end if;

            -------------------------------------------------------------------
            -- Per-frame geometry (continuous, one op per stage)
            -------------------------------------------------------------------
            split_mul <= k1_held * max_y_r;
            split_y_r <= split_mul(20 downto 10);

            v_rem := signed(resize(max_y_r, 13)) - signed(resize(split_y_r, 13))
                   - to_signed(9, 13);
            if up_f = '1' then
                rem_r <= split_y_r;
            elsif v_rem < 0 then
                rem_r <= (others => '0');
            else
                rem_r <= unsigned(v_rem(10 downto 0));
            end if;
            stretch_mul   <= rem_r * k2_r;
            stretch_off_r <= stretch_mul(20 downto 10) + to_unsigned(8, 11);

            centre_r <= max_x_r(11 downto 1);
            if cap_blur_r = '1' and r2_drape = '1' then
                centre_c_r <= signed(resize(centre_r, 15)) + to_signed(C_BLUR_COMP, 15);
            else
                centre_c_r <= signed(resize(centre_r, 15));
            end if;
            wm1_r  <= signed(resize(max_x_r, 15)) - 1;
            w2m1_r <= signed(shift_left(resize(max_x_r, 15), 1)) - 1;

            -- Fade / Onset slope: mean of the table at k .. k+7 = the straight
            -- line between two knots
            if sl_sel = '1' then
                sl_k <= k5_r;
            else
                sl_k <= k3_r;
            end if;
            v_sk := resize(sl_k, 11) + resize(div_cnt(2 downto 0), 11);
            if v_sk(10) = '1' then
                sl_addr <= sl_sel & "1111111";
            else
                sl_addr <= sl_sel & v_sk(9 downto 3);
            end if;
            sl_q <= C_SLOPE_ROM(to_integer(sl_addr));
            if div_cnt = 2 then
                sl_acc <= resize(sl_q, 19);
            elsif div_cnt >= 3 and div_cnt <= 9 then
                sl_acc <= sl_acc + resize(sl_q, 19);
            end if;
            if div_cnt = 10 then
                if sl_sel = '1' then
                    onset_slope_r <= sl_acc(18 downto 3);
                else
                    fade_slope_r <= sl_acc(18 downto 3);
                end if;
                sl_sel <= not sl_sel;
            end if;
            twist_t_r     <= signed('0' & k4_r) - to_signed(512, 11);
            sway_step_r   <= resize(k6_r(9 downto 6), 5) + to_unsigned(4, 5);
            -- The same sway speed in every format: the step is taken once per
            -- field, in eighths of the 30-per-second step (60 fields 4/8,
            -- 50 5/8, 30 8/8, 24 and 25 10/8), as the sum of two shifts
            case to_integer(unsigned(registers_in(8)(3 downto 0))) is
                when 0 | 2 | 4 | 6 | 10 | 14 =>
                    sway_a <= "00" & sway_step_r & "00";
                    sway_b <= (others => '0');
                when 1 | 5 | 8 | 12 =>
                    sway_a <= "00" & sway_step_r & "00";
                    sway_b <= "0000" & sway_step_r;
                when 3 | 9 | 11 =>
                    sway_a <= '0' & sway_step_r & "000";
                    sway_b <= "000" & sway_step_r & '0';
                when others =>
                    sway_a <= '0' & sway_step_r & "000";
                    sway_b <= (others => '0');
            end case;

            -- Spread gain: 64 floor + 1.5x linear, then x13 steeper above 50%
            sp_lin_r <= to_unsigned(64, 11) + resize(k12_r, 11)
                      + resize(k12_r(9 downto 1), 11);
            if k12_r(9) = '1' then
                sp_hi_r <= k12_r(8 downto 0);
            else
                sp_hi_r <= (others => '0');
            end if;
            sp_hi13_r <= shift_left(resize(sp_hi_r, 13), 3)
                       + shift_left(resize(sp_hi_r, 13), 2)
                       + resize(sp_hi_r, 13);
            g_r <= resize(sp_lin_r, 14) + resize(sp_hi13_r, 14);

            -------------------------------------------------------------------
            -- Per-row pipeline
            -------------------------------------------------------------------
            -- R1: signed distance from the split (Q.8 virtual rows), counted
            -- downward, or upward when the drape hangs up
            if up_f = '1' then
                r1_dysq <= signed(shift_left(resize(split_y_r, 21), 8))
                         - signed(resize(row_ya, 21));
            else
                r1_dysq <= signed(resize(row_ya, 21))
                         - signed(shift_left(resize(split_y_r, 21), 8));
            end if;

            -- R2: depth + row class.  Drape rows lie a full step or more past
            -- the split. The captured rows are the last 8 (1080p) or 16 virtual
            -- rows before it (Down) or after it (Up) plus the row whose span
            -- [row, row + step) holds the split (a fractional step can jump
            -- over an exact value); they show the live picture, so the line
            -- buffer's read port is free for the average.
            r2_win <= '0';
            if r1_dysq >= signed(resize(r_ys, 21)) then
                r2_dy    <= unsigned(r1_dysq(18 downto 8));
                r2_dyh   <= r1_dysq(7);
                r2_drape <= '1';
            else
                r2_dy    <= (others => '0');
                r2_dyh   <= '0';
                r2_drape <= '0';
                if r1_dysq(20) = '0' or (r1_dysq(20 downto 12) = "111111111"
                   and (r1_dysq(11) = '1' or win16_r = '1')) then
                    r2_win <= '1';
                end if;
            end if;

            -- R3: depth past Stretch, sway wave index
            v_dyst := signed(resize(r2_dy, 12)) - signed(resize(stretch_off_r, 12));
            if v_dyst < 0 then
                r3_dyst <= (others => '0');
            else
                r3_dyst <= unsigned(v_dyst(10 downto 0));
            end if;
            r3_dy    <= r2_dy;
            r3_dyh   <= r2_dyh;
            r3_drape <= r2_drape;
            v_dy3    := resize(r2_dy, 13) + shift_left(resize(r2_dy, 13), 1);
            r3_sidx  <= v_dy3(10 downto 3) - sway_ph(12 downto 5);

            -- R4: sine ROM read; onset and fade products depth x slope, one
            -- bit of the depth per clock, most significant first. The top bit
            -- of each sum is sticky = saturated. (Row values settle within ~75
            -- clocks of the end of a line; the shortest blanking is 138.)
            r4_sin <= SIN_LUT(to_integer(r3_sidx));
            v_ga := '0' & r4_gain_acc(15 downto 0) & '0';
            v_fa := '0' & r4_fade_acc(17 downto 0) & '0';
            if r4_sh(10) = '1' then
                v_ga := v_ga + resize(onset_slope_r, 18);
                v_fa := v_fa + resize(fade_slope_r, 20);
            end if;
            if div_cnt = 0 then
                r4_sh       <= r3_dyst;
                r4_gain_acc <= (others => '0');
                r4_fade_acc <= (others => '0');
            elsif div_cnt <= 11 then
                r4_sh       <= r4_sh(9 downto 0) & '0';
                r4_gain_acc <= (r4_gain_acc(16) or v_ga(17) or v_ga(16)) & v_ga(15 downto 0);
                r4_fade_acc <= (r4_fade_acc(18) or v_fa(19) or v_fa(18)) & v_fa(17 downto 0);
            end if;

            -- R5: saturated onset gain and fade alpha
            if div_cnt = 12 then
                if r4_gain_acc(16) = '1' then
                    r5_gain <= to_unsigned(1023, 10);
                else
                    r5_gain <= r4_gain_acc(15 downto 6);
                end if;
                if r3_drape = '0' then
                    r5_fade_a <= (others => '0');
                elsif r4_fade_acc(18) = '1' then
                    r5_fade_a <= to_unsigned(1023, 10);
                else
                    r5_fade_a <= r4_fade_acc(17 downto 8);
                end if;
            end if;

            -- R6: sway amplitude (6-bit, still below 1/16 of travel), eased
            -- depth
            if k6_r(9 downto 6) = 0 then
                r6_sa <= (others => '0');
            else
                r6_sa <= r4_sin * signed('0' & k6_r(9 downto 4));
            end if;
            r6_dyeff_mul <= r3_dyst * r5_gain;
            -- 720p depth in real rows: half rows x (4+1) x (16+1), x 4 + 1;
            -- the ones in the empty low bits round it
            r6_d5        <= unsigned'('0' & r3_dy & r3_dyh & "11") + resize(r3_dy & r3_dyh, 15);
            r6_d85       <= unsigned'(r6_d5 & "1111") + resize(r6_d5, 19);
            r6_d341      <= unsigned'(r6_d85 & "11") + resize(r3_dy & r3_dyh, 21);

            -- R7: lean per row = 4*twist + sway (x 1/4096 px per row)
            r7_lean  <= shift_left(resize(twist_t_r, 13), 2)
                      + resize(shift_right(r6_sa, 3), 13);
            r7_dyeff <= r6_dyeff_mul(20 downto 10);
            -- lean depth in x pixels: lean is px per 1080p row, so the
            -- virtual depth is divided by the x step (720p: virtual / 1.5 =
            -- the real row count; SD: virtual / 2)
            case r_xcl is
                when "01"   => r7_dy <= r6_d341(20 downto 10);
                when "10"   => r7_dy <= shift_right(r3_dy, 1);
                when others => r7_dy <= r3_dy;
            end case;

            -- R8: lean grows with depth; e = dyeff * g split hi/lo
            r8_lean_mul <= r7_lean * signed('0' & r7_dy);
            r8_ep_hi    <= r7_dyeff * g_r(13 downto 7);
            r8_ep_lo    <= r7_dyeff * g_r(6 downto 0);

            -- R9
            r9_off   <= resize(shift_right(r8_lean_mul, 12), 13);
            r9_e_mul <= shift_left(resize(r8_ep_hi, 25), 7) + resize(r8_ep_lo, 25);

            -- R10: base column; e = sat(e_mul >> 9, 16383)
            row_base_r <= centre_c_r + resize(r9_off, 15);
            if r9_e_mul(24 downto 23) /= "00" then
                r10_e <= (others => '1');
            else
                r10_e <= r9_e_mul(22 downto 9);
            end if;

            -- R11: Pleat scale is a triangle wave in e: s swings
            -- +1 -> -1 -> +1 every 2048 of e (x4096 fixed point).
            r11_e    <= r10_e;
            r11_pm   <= to_signed(4096, 14)
                      - signed(shift_left(resize(r10_e(9 downto 0), 14), 3));
            r11_pneg <= r10_e(10);

            -- R12
            if r11_pneg = '1' then
                r12_qp <= -r11_pm;
            else
                r12_qp <= r11_pm;
            end if;

            -- Fan scale s = 256 / (256 + e) (x4096) by restoring division;
            -- the loop runs forever and re-latches the same value once the
            -- row inputs are stable.
            div_cnt <= div_cnt + 1;
            if div_cnt = 0 then
                div_d   <= resize(r11_e, 15) + to_unsigned(256, 15);
                div_rem <= to_unsigned(256, 17);
                div_q   <= (others => '0');
            elsif div_cnt <= 13 then
                v_div_sub := div_rem - resize(div_d, 17);
                if div_rem >= resize(div_d, 17) then
                    div_q   <= div_q(11 downto 0) & '1';
                    div_rem <= shift_left(v_div_sub, 1);
                else
                    div_q   <= div_q(11 downto 0) & '0';
                    div_rem <= shift_left(div_rem, 1);
                end if;
            elsif div_cnt = 14 then
                div_res <= div_q;
            end if;

            if pleat_r = '1' then
                row_q_r <= r12_qp;
            else
                row_q_r <= signed(resize(div_res, 14));
            end if;
            row_drape_r   <= r2_drape;
            row_capture_r <= r2_win and not freeze_f;
            row_fade_a_r  <= r5_fade_a;
            if row_capture_r = '1' then
                cap_blur_r <= blur_r;
            end if;
            row_swap_r <= line_par xor cap_par;

            -------------------------------------------------------------------
            -- s1: counters in, blur IIRs
            -------------------------------------------------------------------
            s1_avid <= data_in.avid;
            s1_px   <= pixel_x;
            if data_in.avid = '1' and prev_avid = '0' then
                iir_y <= unsigned(data_in.y) & "0000";
                iir_u <= unsigned(data_in.u) & "0000";
                iir_v <= unsigned(data_in.v) & "0000";
            elsif data_in.avid = '1' then
                iir_y <= f_iir(iir_y, data_in.y, 5);
                iir_u <= f_iir(iir_u, data_in.u, 5);
                iir_v <= f_iir(iir_v, data_in.v, 5);
            end if;

            -------------------------------------------------------------------
            -- s2: dx, sample row values
            -------------------------------------------------------------------
            s2_dx    <= signed(resize(s1_px, 13)) - signed(resize(centre_r, 13));
            s2_avid  <= s1_avid;
            s2_drape <= row_drape_r;
            s2_cap   <= row_capture_r;
            s2_fade  <= row_fade_a_r;
            s2_q     <= row_q_r;
            s2_base  <= row_base_r;

            -------------------------------------------------------------------
            -- s3: dx * s, split into signed hi (s[13:7]) and lo (s[6:0])
            -------------------------------------------------------------------
            s3_ph    <= s2_dx * s2_q(13 downto 7);
            s3_pl    <= s2_dx * signed('0' & s2_q(6 downto 0));
            s3_avid  <= s2_avid;
            s3_drape <= s2_drape;
            s3_cap   <= s2_cap;
            s3_fade  <= s2_fade;
            s3_base  <= s2_base;

            -- s3a
            s3a_psum  <= shift_left(resize(s3_ph, 27), 7) + resize(s3_pl, 27);
            s3a_avid  <= s3_avid;
            s3a_drape <= s3_drape;
            s3a_cap   <= s3_cap;
            s3a_fade  <= s3_fade;
            s3a_base  <= s3_base;

            -- s3b
            s3b_rd    <= s3a_base + resize(shift_right(s3a_psum, 12), 15);
            s3b_avid  <= s3a_avid;
            s3b_drape <= s3a_drape;
            s3b_cap   <= s3a_cap;
            s3b_fade  <= s3a_fade;

            -------------------------------------------------------------------
            -- s3c: reflect at the picture edges (captured rows sit at scale 1
            -- and depth 0, so they read their own pixel)
            -------------------------------------------------------------------
            if s3b_rd < 0 then
                v_rd := -s3b_rd;
            elsif s3b_rd > wm1_r then
                v_rd := w2m1_r - s3b_rd;
            else
                v_rd := s3b_rd;
            end if;
            s3c_rd <= unsigned(v_rd(C_ADDR_BITS-1 downto 0));

            s3c_we    <= s3b_cap and s3b_avid;
            s3c_drape <= s3b_drape;
            s3c_fade  <= s3b_fade;

            -------------------------------------------------------------------
            -- s4: BRAM (one write, one unconditional read per RAM)
            -------------------------------------------------------------------
            if sb_we = '1' then
                s_ram_y(to_integer(cap_wa)) <= std_logic_vector(sb_wy);
                s_ram_u(to_integer(cap_wa)) <= std_logic_vector(sb_wu);
                s_ram_v(to_integer(cap_wa)) <= std_logic_vector(sb_wv);
            end if;
            s4_lb_y  <= s_ram_y(to_integer(s3c_rd));
            s4_lb_u  <= s_ram_u(to_integer(s3c_rd));
            s4_lb_v  <= s_ram_v(to_integer(s3c_rd));
            s4_drape <= s3c_drape;
            s4_fade  <= s3c_fade;

            -- s4b: fabric register before any arithmetic. U/V change places on
            -- rows whose hsync->avid parity differs from the stored line's
            -- (row_swap_r is row-constant while pixels of its line are here)
            s4b_lb_y  <= unsigned(s4_lb_y);
            if row_swap_r = '1' then
                s4b_lb_u <= unsigned(s4_lb_v);
                s4b_lb_v <= unsigned(s4_lb_u);
            else
                s4b_lb_u <= unsigned(s4_lb_u);
                s4b_lb_v <= unsigned(s4_lb_v);
            end if;
            s4b_drape <= s4_drape;
            s4b_fade  <= s4_fade;

            -------------------------------------------------------------------
            -- Capture: average of the rows next to the split. The first row of
            -- a field is stored as it is, every following one pulls the stored
            -- line a quarter of the way; the store is rewritten in the parity
            -- of the row being captured.
            -------------------------------------------------------------------
            s4_we  <= s3c_we;
            s4b_we <= s4_we;
            sa_we  <= s4b_we;
            sb_we  <= sa_we;
            sb_we_d <= sb_we;
            if blur_r = '1' then
                s4b_ny <= iir_y(13 downto 4);
                s4b_nu <= iir_u(13 downto 4);
                s4b_nv <= iir_v(13 downto 4);
            else
                s4b_ny <= unsigned(s_y_dly(6));
                s4b_nu <= unsigned(s_u_dly(6));
                s4b_nv <= unsigned(s_v_dly(6));
            end if;
            if cap_first = '1' then
                sa_oy <= s4b_ny;
                sa_ou <= s4b_nu;
                sa_ov <= s4b_nv;
                sa_dy <= (others => '0');
                sa_du <= (others => '0');
                sa_dv <= (others => '0');
            else
                sa_oy <= s4b_lb_y;
                sa_ou <= s4b_lb_u;
                sa_ov <= s4b_lb_v;
                sa_dy <= signed('0' & s4b_ny) - signed('0' & s4b_lb_y);
                sa_du <= signed('0' & s4b_nu) - signed('0' & s4b_lb_u);
                sa_dv <= signed('0' & s4b_nv) - signed('0' & s4b_lb_v);
            end if;
            sb_wy <= f_quarter(sa_oy, sa_dy);
            sb_wu <= f_quarter(sa_ou, sa_du);
            sb_wv <= f_quarter(sa_ov, sa_dv);
            if s_hsync_sr(LATENCY-2) = '0' and s_hsync_sr(LATENCY-1) = '1' then
                cap_wa <= (others => '0');
            elsif sb_we = '1' then
                cap_wa <= cap_wa + 1;
            end if;
            if sb_we = '0' and sb_we_d = '1' then
                cap_par   <= line_par;
                cap_first <= '0';
            end if;

            -------------------------------------------------------------------
            -- s6: fade toward black: out = (src*(1023-a) + target*a) >> 10
            -------------------------------------------------------------------
            alpha_inv := not s4b_fade;
            y_mul := s4b_lb_y * alpha_inv + shift_left(resize(s4b_fade, 20), 6);
            u_mul := s4b_lb_u * alpha_inv + shift_left(resize(s4b_fade, 20), 9);
            v_mul := s4b_lb_v * alpha_inv + shift_left(resize(s4b_fade, 20), 9);
            s6_y     <= y_mul(19 downto 10);
            s6_u     <= u_mul(19 downto 10);
            s6_v     <= v_mul(19 downto 10);
            s6_drape <= s4b_drape;

            -------------------------------------------------------------------
            -- s7: blanking gate; passthrough rows + bypass take the dry video
            -- (9 clocks old here)
            -------------------------------------------------------------------
            if s_avid_sr(LATENCY-2) = '0' then
                s7_y <= C_Y_BLACK;
                s7_u <= C_UV_ZERO;
                s7_v <= C_UV_ZERO;
            elsif bypass_r = '1' or s6_drape = '0' then
                s7_y <= unsigned(s_y_dly(LATENCY-2));
                s7_u <= unsigned(s_u_dly(LATENCY-2));
                s7_v <= unsigned(s_v_dly(LATENCY-2));
            else
                s7_y <= s6_y;
                s7_u <= s6_u;
                s7_v <= s6_v;
            end if;

            -------------------------------------------------------------------
            -- Delay lines
            -------------------------------------------------------------------
            s_hsync_sr(0) <= data_in.hsync_n;
            s_vsync_sr(0) <= data_in.vsync_n;
            s_field_sr(0) <= data_in.field_n;
            s_avid_sr(0)  <= data_in.avid;
            for i in 1 to LATENCY-1 loop
                s_hsync_sr(i) <= s_hsync_sr(i-1);
                s_vsync_sr(i) <= s_vsync_sr(i-1);
                s_field_sr(i) <= s_field_sr(i-1);
                s_avid_sr(i)  <= s_avid_sr(i-1);
            end loop;
            s_y_dly(0) <= data_in.y;
            s_u_dly(0) <= data_in.u;
            s_v_dly(0) <= data_in.v;
            for i in 1 to LATENCY-2 loop
                s_y_dly(i) <= s_y_dly(i-1);
                s_u_dly(i) <= s_u_dly(i-1);
                s_v_dly(i) <= s_v_dly(i-1);
            end loop;
        end if;
    end process main_p;

    s_io_align_in.hsync_n <= s_hsync_sr(LATENCY-1);
    s_io_align_in.vsync_n <= s_vsync_sr(LATENCY-1);
    s_io_align_in.field_n <= s_field_sr(LATENCY-1);
    s_io_align_in.avid    <= s_avid_sr(LATENCY-1);
    s_io_align_in.y       <= std_logic_vector(s7_y);
    s_io_align_in.u       <= std_logic_vector(s7_u);
    s_io_align_in.v       <= std_logic_vector(s7_v);

    -- IO-align pad: video and syncs delayed together, so only the total
    -- latency changes (10 -> 12).
    p_io_align_pad : process(clk)
    begin
        if rising_edge(clk) then
            s_io_align_pad(0) <= s_io_align_in;
            for i in 1 to 1 loop
                s_io_align_pad(i) <= s_io_align_pad(i - 1);
            end loop;
        end if;
    end process p_io_align_pad;

    data_out <= s_io_align_pad(1);

end architecture drape;
