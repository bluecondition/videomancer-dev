-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- This file is part of Videomancer Community Programs.
-- See LICENSE file in the repository root for full license text.
--
-- videosky.vhd  (v1.0 -- the picture cut into a copper line-screen)
--
-- v1.0.2 (2026-10-17): resolution scaling.  The screen phase now advances in
-- virtual 1080-line units: the per-pixel steps are scaled by the timing ID's
-- x step (1 / 1.5 / 2 at 1080 / 720p / SD) and the per-line steps by its y
-- step per FIELD line (1 / 1.5 / 4.44 at 1080p / 720p / 480i), resolved in
-- vblank with a serial shift-add multiply, so the rule pitch, waver and cross
-- keep their size relative to screen height at every resolution.
--
-- v1.1.0 (2026-12-31): the rules bend with a softened copy of the picture (p_soft)
-- and stay whole; a rule is never thinner than one sample and never leaves less
-- than one sample of paper (p_lim); pitch and angle turn around the middle of
-- the screen (the origin in p_frame); Cross opens the blacks into a weave.
--
-- v1.2.0 (2026-12-31): a seventh scheme, Inks: the picture is parted into cyan,
-- magenta and yellow and printed with three sets of rules, each as heavy as the
-- picture needs that ink (p_inks, p_lim, p_r9).  Cyan runs on P, magenta on Q,
-- yellow at 45 degrees between them; Cross adds black on the fourth angle.
-- Latency 8 -> 12: the ink weights take a stage, and the chroma of Inks passes a
-- [1 2 1] filter (its thin saturated lines are sharper than 4:2:2 carries).
--
-- Lifted out of PENROSE, whose "Video Sky" switch engraved the incoming video
-- into the sky behind the impossible staircase.  That was eight lines of code:
-- horizontal rules at a fixed 8-pixel pitch, each rule's thickness set by the
-- top three bits of the inverted luma, drawn in ink on paper (penrose.vhd,
-- stage C2).  Dark video -> fat rule -> the paper reads dark.  It is the oldest
-- reproduction trick there is: a mezzotint line screen.
--
-- VideoSky keeps that kernel exactly and gives it a whole instrument:
--
--  * CONTINUOUS PITCH AND ANGLE.  Penrose tested `v_count mod 8`, so the screen
--    was locked horizontal at a power-of-two spacing.  Here the screen
--    coordinate is a fixed-point ACCUMULATOR pair -- P steps by dpx per pixel
--    and dpy per line, Q is P rotated 90 degrees -- where (dpx,dpy) =
--    pitch * (sin,cos) of the angle knob, resolved once per frame.  Lines are
--    the level sets of P, so ANY angle and ANY spacing cost the same two adds
--    per pixel and no multiply.  Q comes free with the rotation and pays for
--    itself twice: it is the crosshatch field AND the waver argument.
--
--  * RELIEF (P12, the headline).  A softened luma is added to P's phase before the
--    thickness compare, so the rules bow AROUND the image instead of merely
--    thickening: bank-note engraving, Unknown Pleasures.  At 0 the screen is
--    dead flat and you have Penrose's sky verbatim; at max the luma swings the
--    phase through ~4 line periods and the field turns into pure topography.
--
--  * Waver (K5) wobbles the rules along their length by a sine of Q -- the
--    burin wandering in the hand.  Cross (S7) lays a second field down the Q
--    axis into the darker tones and thins both fields there, so black areas open
--    into a woven hatch, which is how a real engraver builds shadow.  Width (S10) freezes the rules at a constant
--    weight so Relief is the ONLY thing shaping the picture.
--
-- Renderer: streaming, 12 stages, one line of block averages for the soft relief
-- copy.  Three small pixel-rate multiplies (contrast, relief, waver); everything
-- per frame (angle, resolution steps, relief depth, origin) runs through one
-- serial shift-add in vblank.
--
-- Hardware contracts (v1.0): output gated to neutral outside active video;
-- generated palette U/V-swapped at the compose (the hardware swaps U/V; the
-- Tint path carries source chroma and is NOT swapped); vsync edges act once
-- per field via a saw-active flag (analog vsync serrates); the interlace
-- half-step goes to the BOTTOM field (field_n = '0').
--
-- Author: czartroniks

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.all;
use work.core_pkg.all;
use work.video_stream_pkg.all;

architecture videosky of program_top is
    -- data_in -> data_out latency, a multiple of 4 as the SDK requires; must
    -- match processing_delay_clks in the TOML.
    constant C_PROCESSING_DELAY_CLKS : natural := 12;
    constant C_LATENCY : integer := 12;
    constant C_CHROMA_MID : unsigned(9 downto 0) := to_unsigned(512, 10);

    ----------------------------------------------------------------------
    -- quarter-wave folded sine, 64-entry logic ROM (intaglio lineage)
    ----------------------------------------------------------------------
    type t_qsin is array(0 to 63) of signed(9 downto 0);
    constant C_QSIN : t_qsin := (
        to_signed(  0, 10), to_signed( 13, 10), to_signed( 25, 10), to_signed( 38, 10), to_signed( 50, 10), to_signed( 63, 10), to_signed( 75, 10), to_signed( 87, 10),
        to_signed(100, 10), to_signed(112, 10), to_signed(124, 10), to_signed(136, 10), to_signed(148, 10), to_signed(160, 10), to_signed(172, 10), to_signed(184, 10),
        to_signed(196, 10), to_signed(207, 10), to_signed(218, 10), to_signed(230, 10), to_signed(241, 10), to_signed(252, 10), to_signed(263, 10), to_signed(273, 10),
        to_signed(284, 10), to_signed(294, 10), to_signed(304, 10), to_signed(314, 10), to_signed(324, 10), to_signed(334, 10), to_signed(343, 10), to_signed(352, 10),
        to_signed(361, 10), to_signed(370, 10), to_signed(379, 10), to_signed(387, 10), to_signed(395, 10), to_signed(403, 10), to_signed(410, 10), to_signed(418, 10),
        to_signed(425, 10), to_signed(432, 10), to_signed(438, 10), to_signed(445, 10), to_signed(451, 10), to_signed(456, 10), to_signed(462, 10), to_signed(467, 10),
        to_signed(472, 10), to_signed(477, 10), to_signed(481, 10), to_signed(485, 10), to_signed(489, 10), to_signed(492, 10), to_signed(496, 10), to_signed(499, 10),
        to_signed(501, 10), to_signed(503, 10), to_signed(505, 10), to_signed(507, 10), to_signed(509, 10), to_signed(510, 10), to_signed(510, 10), to_signed(511, 10));

    function f_qsin(a : unsigned(9 downto 0)) return signed is
        variable v_i : unsigned(5 downto 0);
        variable v_t : signed(9 downto 0);
    begin
        if a(8) = '0' then
            v_i := a(7 downto 2);
        else
            v_i := not a(7 downto 2);
        end if;
        v_t := C_QSIN(to_integer(v_i));
        if a(9) = '1' then
            return -v_t;
        else
            return v_t;
        end if;
    end function;

    -- quarter-wave sine for the plate angle, 1.0 = 1024, in block RAM: every
    -- position of the Angle knob is a step of its own, and 0 and 90 degrees are
    -- exact (sin 90 is not in the table: s_one).
    type t_angrom is array(0 to 255) of unsigned(15 downto 0);
    constant C_ANGROM : t_angrom := (
        to_unsigned(   0,16), to_unsigned(   6,16), to_unsigned(  13,16), to_unsigned(  19,16), to_unsigned(  25,16), to_unsigned(  31,16), to_unsigned(  38,16), to_unsigned(  44,16),
        to_unsigned(  50,16), to_unsigned(  57,16), to_unsigned(  63,16), to_unsigned(  69,16), to_unsigned(  75,16), to_unsigned(  82,16), to_unsigned(  88,16), to_unsigned(  94,16),
        to_unsigned( 100,16), to_unsigned( 107,16), to_unsigned( 113,16), to_unsigned( 119,16), to_unsigned( 125,16), to_unsigned( 132,16), to_unsigned( 138,16), to_unsigned( 144,16),
        to_unsigned( 150,16), to_unsigned( 156,16), to_unsigned( 163,16), to_unsigned( 169,16), to_unsigned( 175,16), to_unsigned( 181,16), to_unsigned( 187,16), to_unsigned( 194,16),
        to_unsigned( 200,16), to_unsigned( 206,16), to_unsigned( 212,16), to_unsigned( 218,16), to_unsigned( 224,16), to_unsigned( 230,16), to_unsigned( 237,16), to_unsigned( 243,16),
        to_unsigned( 249,16), to_unsigned( 255,16), to_unsigned( 261,16), to_unsigned( 267,16), to_unsigned( 273,16), to_unsigned( 279,16), to_unsigned( 285,16), to_unsigned( 291,16),
        to_unsigned( 297,16), to_unsigned( 303,16), to_unsigned( 309,16), to_unsigned( 315,16), to_unsigned( 321,16), to_unsigned( 327,16), to_unsigned( 333,16), to_unsigned( 339,16),
        to_unsigned( 345,16), to_unsigned( 351,16), to_unsigned( 357,16), to_unsigned( 363,16), to_unsigned( 369,16), to_unsigned( 374,16), to_unsigned( 380,16), to_unsigned( 386,16),
        to_unsigned( 392,16), to_unsigned( 398,16), to_unsigned( 403,16), to_unsigned( 409,16), to_unsigned( 415,16), to_unsigned( 421,16), to_unsigned( 426,16), to_unsigned( 432,16),
        to_unsigned( 438,16), to_unsigned( 443,16), to_unsigned( 449,16), to_unsigned( 455,16), to_unsigned( 460,16), to_unsigned( 466,16), to_unsigned( 472,16), to_unsigned( 477,16),
        to_unsigned( 483,16), to_unsigned( 488,16), to_unsigned( 494,16), to_unsigned( 499,16), to_unsigned( 505,16), to_unsigned( 510,16), to_unsigned( 516,16), to_unsigned( 521,16),
        to_unsigned( 526,16), to_unsigned( 532,16), to_unsigned( 537,16), to_unsigned( 543,16), to_unsigned( 548,16), to_unsigned( 553,16), to_unsigned( 558,16), to_unsigned( 564,16),
        to_unsigned( 569,16), to_unsigned( 574,16), to_unsigned( 579,16), to_unsigned( 584,16), to_unsigned( 590,16), to_unsigned( 595,16), to_unsigned( 600,16), to_unsigned( 605,16),
        to_unsigned( 610,16), to_unsigned( 615,16), to_unsigned( 620,16), to_unsigned( 625,16), to_unsigned( 630,16), to_unsigned( 635,16), to_unsigned( 640,16), to_unsigned( 645,16),
        to_unsigned( 650,16), to_unsigned( 654,16), to_unsigned( 659,16), to_unsigned( 664,16), to_unsigned( 669,16), to_unsigned( 674,16), to_unsigned( 678,16), to_unsigned( 683,16),
        to_unsigned( 688,16), to_unsigned( 692,16), to_unsigned( 697,16), to_unsigned( 702,16), to_unsigned( 706,16), to_unsigned( 711,16), to_unsigned( 715,16), to_unsigned( 720,16),
        to_unsigned( 724,16), to_unsigned( 729,16), to_unsigned( 733,16), to_unsigned( 737,16), to_unsigned( 742,16), to_unsigned( 746,16), to_unsigned( 750,16), to_unsigned( 755,16),
        to_unsigned( 759,16), to_unsigned( 763,16), to_unsigned( 767,16), to_unsigned( 771,16), to_unsigned( 775,16), to_unsigned( 779,16), to_unsigned( 784,16), to_unsigned( 788,16),
        to_unsigned( 792,16), to_unsigned( 796,16), to_unsigned( 799,16), to_unsigned( 803,16), to_unsigned( 807,16), to_unsigned( 811,16), to_unsigned( 815,16), to_unsigned( 819,16),
        to_unsigned( 822,16), to_unsigned( 826,16), to_unsigned( 830,16), to_unsigned( 834,16), to_unsigned( 837,16), to_unsigned( 841,16), to_unsigned( 844,16), to_unsigned( 848,16),
        to_unsigned( 851,16), to_unsigned( 855,16), to_unsigned( 858,16), to_unsigned( 862,16), to_unsigned( 865,16), to_unsigned( 868,16), to_unsigned( 872,16), to_unsigned( 875,16),
        to_unsigned( 878,16), to_unsigned( 882,16), to_unsigned( 885,16), to_unsigned( 888,16), to_unsigned( 891,16), to_unsigned( 894,16), to_unsigned( 897,16), to_unsigned( 900,16),
        to_unsigned( 903,16), to_unsigned( 906,16), to_unsigned( 909,16), to_unsigned( 912,16), to_unsigned( 915,16), to_unsigned( 917,16), to_unsigned( 920,16), to_unsigned( 923,16),
        to_unsigned( 926,16), to_unsigned( 928,16), to_unsigned( 931,16), to_unsigned( 934,16), to_unsigned( 936,16), to_unsigned( 939,16), to_unsigned( 941,16), to_unsigned( 944,16),
        to_unsigned( 946,16), to_unsigned( 948,16), to_unsigned( 951,16), to_unsigned( 953,16), to_unsigned( 955,16), to_unsigned( 958,16), to_unsigned( 960,16), to_unsigned( 962,16),
        to_unsigned( 964,16), to_unsigned( 966,16), to_unsigned( 968,16), to_unsigned( 970,16), to_unsigned( 972,16), to_unsigned( 974,16), to_unsigned( 976,16), to_unsigned( 978,16),
        to_unsigned( 980,16), to_unsigned( 982,16), to_unsigned( 983,16), to_unsigned( 985,16), to_unsigned( 987,16), to_unsigned( 989,16), to_unsigned( 990,16), to_unsigned( 992,16),
        to_unsigned( 993,16), to_unsigned( 995,16), to_unsigned( 996,16), to_unsigned( 998,16), to_unsigned( 999,16), to_unsigned(1000,16), to_unsigned(1002,16), to_unsigned(1003,16),
        to_unsigned(1004,16), to_unsigned(1006,16), to_unsigned(1007,16), to_unsigned(1008,16), to_unsigned(1009,16), to_unsigned(1010,16), to_unsigned(1011,16), to_unsigned(1012,16),
        to_unsigned(1013,16), to_unsigned(1014,16), to_unsigned(1015,16), to_unsigned(1016,16), to_unsigned(1016,16), to_unsigned(1017,16), to_unsigned(1018,16), to_unsigned(1018,16),
        to_unsigned(1019,16), to_unsigned(1020,16), to_unsigned(1020,16), to_unsigned(1021,16), to_unsigned(1021,16), to_unsigned(1022,16), to_unsigned(1022,16), to_unsigned(1022,16),
        to_unsigned(1023,16), to_unsigned(1023,16), to_unsigned(1023,16), to_unsigned(1024,16), to_unsigned(1024,16), to_unsigned(1024,16), to_unsigned(1024,16), to_unsigned(1024,16));

    -- Clamp into the 10-bit luma swing.  Returns UNSIGNED on purpose:
    -- unsigned(resize(v,10)) of a signed value saturates at the SIGNED range,
    -- so anything >= 512 wraps to black (the penrose lesson).
    function f_cy(v : signed) return unsigned is
    begin
        if    v < 0    then return to_unsigned(0, 10);
        elsif v > 1023 then return to_unsigned(1023, 10);
        else                return resize(unsigned(v(9 downto 0)), 10);
        end if;
    end function;

    -- Clamp a tone into 0..255 (the thickness/phase domain).
    function f_ct(v : signed) return unsigned is
    begin
        if    v < 0   then return to_unsigned(0, 8);
        elsif v > 255 then return to_unsigned(255, 8);
        else               return resize(unsigned(v(7 downto 0)), 8);
        end if;
    end function;

    -- Resolution scaling: per-mode steps from the video timing ID.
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

    -- x-step scaling of a per-pixel term: x1 / x1.5 / x2 (|v| <= 16880).  In v + v/2
    -- the sign would be added to itself, a cell the router can hang on: the sum of the
    -- low 15 bits carries out the result's sign instead.
    function f_sx(v : signed(17 downto 0); xs : unsigned(2 downto 0)) return signed is
        variable s : unsigned(15 downto 0);
    begin
        case to_integer(xs) is
            when 3      => s := resize(unsigned(v(14 downto 0)), 16) + resize(unsigned(v(15 downto 1)), 16);
                           return resize(signed(s), 18);
            when 4      => return shift_left(v, 1);
            when others => return v;
        end case;
    end function;

    function f_abs20(v : signed) return unsigned is
        variable r : signed(19 downto 0);
    begin
        r := resize(v, 20);
        if r < 0 then r := -r; end if;
        return unsigned(r);
    end function;

    -- phase advance (8.8) -> whole phase units, rounded up, 1 .. half a period
    function f_adv(v : unsigned(19 downto 0)) return unsigned is
        variable r : unsigned(19 downto 0);
    begin
        r := v + 255;
        if    r(19 downto 15) /= 0 then return to_unsigned(128, 8);
        elsif r(14 downto 8) = 0   then return to_unsigned(1, 8);
        else                            return resize(r(14 downto 8), 8); end if;
    end function;

    -- Rule weight 0..256 (a = one sample's phase advance): thinner than half a
    -- sample -> none, else at least one sample; the same for the paper between.
    function f_lim(w : unsigned(7 downto 0); a : unsigned(7 downto 0)) return unsigned is
        variable w9, a9, h9 : unsigned(8 downto 0);
    begin
        w9 := resize(w, 9);
        a9 := resize(a, 9);
        h9 := shift_right(a9, 1);
        if    w9 < h9                        then return to_unsigned(0, 9);
        elsif w9 < a9                        then return a9;
        elsif w9 >= to_unsigned(256, 9) - h9 then return to_unsigned(256, 9);
        elsif w9 >  to_unsigned(256, 9) - a9 then return to_unsigned(256, 9) - a9;
        else                                      return w9;
        end if;
    end function;

    -- Pitch / Angle: pot noise of one count does not move the plate.  A larger
    -- move opens the control for 16 fields, in which every count counts.
    function f_moved(a, b : unsigned(9 downto 0)) return std_logic is
        variable d : signed(10 downto 0);
    begin
        d := signed('0' & a) - signed('0' & b);
        if d > 1 or d < -1 then return '1'; else return '0'; end if;
    end function;

    ----------------------------------------------------------------------
    -- frame-latched controls
    ----------------------------------------------------------------------
    signal s_k1_ink   : unsigned(9 downto 0) := to_unsigned(512, 10);   -- K1 Ink
    signal s_k2_con   : unsigned(9 downto 0) := to_unsigned(256, 10);   -- K2 Contrast
    signal s_k3_pit   : unsigned(9 downto 0) := to_unsigned(480, 10);   -- K3 Pitch
    signal s_k4_ang   : unsigned(9 downto 0) := (others => '0');        -- K4 Angle
    signal s_k5_wav   : unsigned(9 downto 0) := (others => '0');        -- K5 Waver
    signal s_scheme   : unsigned(9 downto 0) := (others => '0');        -- K6 Scheme
    signal s_p12      : unsigned(9 downto 0) := (others => '0');        -- P12 Relief
    signal s_cross    : std_logic := '0';                               -- S7  Cross
    signal s_invert   : std_logic := '0';                               -- S8  Invert
    signal s_tint     : std_logic := '0';                               -- S9  Tint
    signal s_wmod     : std_logic := '1';                               -- S10 Width
    signal s_k3_lv, s_k4_lv : unsigned(3 downto 0) := (others => '1');  -- fields the knob stays open
    signal s_k6_live  : std_logic := '0';                               -- K6 has sent a knob position

    ----------------------------------------------------------------------
    -- per-frame resolved terms
    ----------------------------------------------------------------------
    signal s_cos, s_sin : signed(17 downto 0) := (others => '0');     -- 1.0 = 1024
    signal s_step   : unsigned(14 downto 0) := to_unsigned(8192, 15);
    signal s_dpx, s_dpy : signed(17 downto 0) := (others => '0');

    -- Resolution scaling: virtual 1080-line steps from the timing ID.  The
    -- accumulators step by these mode-scaled terms: per pixel dpx*sx / -dpy*sx,
    -- per FIELD line dpy*sy / dpx*sy (sy via a serial shift-add in vblank).
    signal s_xs     : unsigned(2 downto 0)  := to_unsigned(2, 3);     -- half units/pixel
    signal s_ys     : unsigned(11 downto 0) := to_unsigned(256, 12);  -- Q4.8 units/field line
    signal s_dpxv, s_dqxv : signed(17 downto 0) := (others => '0');
    signal s_dpyv, s_dqyv : signed(19 downto 0) := (others => '0');
    -- one serial shift-add pair (MSB first): s_mlp = s_mcp * s_ysh, s_mlq = s_mcq * s_ysh
    signal s_mlp, s_mlq   : signed(31 downto 0) := (others => '0');
    signal s_mcp, s_mcq   : signed(17 downto 0) := (others => '0');
    signal s_ysh    : unsigned(14 downto 0) := (others => '0');
    -- one sample's phase advance (the larger of the per-pixel and per-line step)
    signal s_a1, s_a2, s_a3, s_a4 : unsigned(19 downto 0) := (others => '0');
    signal s_fp, s_fq : unsigned(19 downto 0) := (others => '0');
    signal s_advp, s_advq : unsigned(7 downto 0) := to_unsigned(1, 8);
    -- plate origin: the phases at the first pixel, so that the middle of the
    -- screen keeps its phase whatever pitch and angle do
    signal s_orgp, s_orgq : signed(23 downto 0) := (others => '0');
    signal s_org_ld : std_logic := '0';
    signal s_reld   : unsigned(8 downto 0) := (others => '0');   -- Relief depth x contrast gain / 16
    signal s_white  : signed(10 downto 0) := to_signed(255, 11); -- 255 + Ink bias
    signal s_bias   : signed(9 downto 0)  := (others => '0');   -- Ink, +/-256
    signal s_gain   : unsigned(6 downto 0) := to_unsigned(16, 7);
    signal s_gpix   : unsigned(6 downto 0) := to_unsigned(16, 7);   -- the picture's gain (Inks: half the span)
    signal s_depth6 : unsigned(5 downto 0) := (others => '0');
    signal s_wav4   : unsigned(3 downto 0) := (others => '0');
    signal s_fixedw : unsigned(7 downto 0) := to_unsigned(64, 8);
    signal s_fixedl : unsigned(8 downto 0) := to_unsigned(64, 9);    -- the same, at least one sample

    signal s_fixi   : unsigned(7 downto 0) := to_unsigned(128, 8);   -- Inks, Width = Fixed
    signal s_inks   : std_logic := '0';                              -- K6 = Inks

    signal s_ink_y, s_ink_u, s_ink_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_pap_y, s_pap_u, s_pap_v : unsigned(9 downto 0) := to_unsigned(512, 10);

    ----------------------------------------------------------------------
    -- vblank sequencer
    ----------------------------------------------------------------------
    signal s_seq   : unsigned(6 downto 0) := (others => '0');
    signal s_diag  : std_logic := '0';     -- first run: the pair of screens 45 degrees on (R, S)
    signal s_ang   : unsigned(9 downto 0) := (others => '0');
    signal s_rom_a : unsigned(7 downto 0) := (others => '0');
    signal s_rom_q, s_rom_r : unsigned(15 downto 0) := (others => '0');
    signal s_one, s_neg : std_logic := '0';
    signal s_mag   : signed(17 downto 0) := (others => '0');

    signal s_prev_vsync_n : std_logic := '1';
    signal s_vs_pulse : std_logic := '0';
    signal s_saw   : std_logic := '0';     -- active video seen since last acted vsync
    signal s_sch3  : unsigned(2 downto 0) := (others => '0');
    signal s_fpar  : std_logic := '0';
    signal s_ilace : std_logic := '0';
    signal s_dracc : unsigned(11 downto 0) := (others => '0');
    signal s_rk    : unsigned(3 downto 0) := to_unsigned(8, 4);   -- motion per field in eighths of a 30 Hz step

    ----------------------------------------------------------------------
    -- screen-coordinate accumulators.  24 bits with 8 fractional bits; the
    -- phase byte is acc(15 downto 8).  A 24-bit wrap is a multiple of 2^16,
    -- so the phase is continuous across the wrap and the width is free.
    ----------------------------------------------------------------------
    signal s_accp, s_accq : signed(23 downto 0) := (others => '0');
    signal s_linp, s_linq : signed(23 downto 0) := (others => '0');
    -- the second pair, P and Q turned by 45 degrees: yellow and black of Inks
    signal s_accr, s_accs : signed(23 downto 0) := (others => '0');
    signal s_linr, s_lins : signed(23 downto 0) := (others => '0');
    signal s_orgr, s_orgs : signed(23 downto 0) := (others => '0');
    signal s_drxv, s_dsxv : signed(17 downto 0) := (others => '0');
    signal s_dryv, s_dsyv : signed(19 downto 0) := (others => '0');
    signal s_advr, s_advs : unsigned(7 downto 0) := to_unsigned(2, 8);
    signal s_avid_p : std_logic := '0';

    ----------------------------------------------------------------------
    -- pixel pipeline
    ----------------------------------------------------------------------
    signal r1_ydiff : signed(10 downto 0) := (others => '0');
    signal r1_gain  : signed(7 downto 0)  := (others => '0');
    signal r1_qsa   : unsigned(9 downto 0) := (others => '0');
    signal r1_p, r1_q, r1_r, r1_s : unsigned(7 downto 0) := (others => '0');
    -- Inks: R, G and B minus luma, x2.5
    signal r1_dr, r1_db, r1_g1, r1_g2 : signed(13 downto 0) := (others => '0');
    signal r2_dr, r2_db, r2_dg        : signed(13 downto 0) := (others => '0');
    signal r3_c8, r3_m8, r3_e8        : unsigned(7 downto 0) := (others => '0');
    signal r4_tc, r4_tm, r4_te        : unsigned(7 downto 0) := (others => '0');
    signal r5_tc, r5_tm, r5_te        : unsigned(7 downto 0) := (others => '0');

    signal r2_yp    : signed(18 downto 0) := (others => '0');
    signal r2_qs    : signed(9 downto 0)  := (others => '0');
    signal r2_p, r2_q, r2_r, r2_s : unsigned(7 downto 0) := (others => '0');

    signal r3_y8    : unsigned(7 downto 0) := (others => '0');
    signal r3_qs    : signed(9 downto 0)  := (others => '0');
    signal r3_p, r3_q, r3_r, r3_s : unsigned(7 downto 0) := (others => '0');

    signal r4_wob   : signed(11 downto 0) := (others => '0');
    signal r4_t     : unsigned(7 downto 0) := (others => '0');
    signal r4_p, r4_q, r4_r, r4_s : unsigned(7 downto 0) := (others => '0');

    signal r5_ph1, r5_ph2, r5_ph3, r5_ph4 : unsigned(7 downto 0) := (others => '0');
    signal r5_w1, r5_w2   : unsigned(7 downto 0) := (others => '0');

    signal r6_ph1, r6_ph2, r6_ph3, r6_ph4 : unsigned(7 downto 0) := (others => '0');
    signal r6_w1, r6_w2, r6_w3, r6_w4     : unsigned(7 downto 0) := (others => '0');

    signal r7_ph1, r7_ph2, r7_ph3, r7_ph4 : unsigned(7 downto 0) := (others => '0');
    signal r7_w1, r7_w2, r7_w3, r7_w4     : unsigned(8 downto 0) := (others => '0');

    signal r8_1, r8_2, r8_3, r8_4 : std_logic := '0';
    signal r9_y, r9_u, r9_v       : unsigned(9 downto 0) := (others => '0');
    signal r10_y, r10_u, r10_v    : unsigned(9 downto 0) := (others => '0');
    signal r11_y, r11_u, r11_v    : unsigned(9 downto 0) := (others => '0');
    signal r11_su, r11_sv         : unsigned(10 downto 0) := (others => '0');

    ----------------------------------------------------------------------
    -- softened luma for Relief: blocks of 4 (SD 2) pixels, averaged down the
    -- picture through one line of block RAM, then 4 blocks wide with a straight
    -- run between blocks
    ----------------------------------------------------------------------
    type t_soft is array(0 to 511) of std_logic_vector(15 downto 0);
    signal r_soft  : t_soft := (others => (others => '0'));
    attribute no_rw_check : boolean;
    attribute no_rw_check of r_soft : signal is true;
    signal s_sf_q, s_sf_r : std_logic_vector(15 downto 0) := (others => '0');
    signal s_blk2  : std_logic := '0';                             -- blocks of 2 pixels (SD)
    signal s_vk    : unsigned(1 downto 0) := to_unsigned(3, 2);    -- vertical share 1/2^k
    signal s_first : std_logic := '1';                             -- first active line of the field
    signal s_fseen : std_logic := '0';
    signal s_bpx   : unsigned(1 downto 0) := (others => '0');
    signal s_col, s_c1, s_c2, s_c3 : unsigned(8 downto 0) := (others => '0');
    signal s_bsum, s_in1 : unsigned(11 downto 0) := (others => '0');
    signal s_b1, s_b2, s_b3 : std_logic := '0';
    signal s_sdif  : signed(16 downto 0) := (others => '0');
    signal s_sold  : unsigned(15 downto 0) := (others => '0');
    signal s_snew  : unsigned(15 downto 0) := (others => '0');
    type t_n4 is array(0 to 3) of unsigned(11 downto 0);
    signal s_n     : t_n4 := (others => (others => '0'));
    signal s_ddif  : signed(13 downto 0) := (others => '0');
    signal s_dleft : unsigned(2 downto 0) := (others => '0');
    signal s_soft  : unsigned(15 downto 0) := (others => '0');     -- 10-bit luma, 6 more bits
    signal s_rl    : unsigned(16 downto 0) := (others => '0');     -- the two halves of the product
    signal s_rh    : unsigned(15 downto 0) := (others => '0');
    signal s_rel   : unsigned(7 downto 0) := (others => '0');

    signal s_out_y, s_out_u, s_out_v : unsigned(9 downto 0) := (others => '0');

    -- a line's active part has left the soft-copy stages (a clock count of its own,
    -- not the output latency)
    constant C_SOFT_LAG : integer := 8;

    -- chroma delay to the colour resolve
    type t_c is array(0 to 7) of unsigned(9 downto 0);
    signal s_ud, s_vd : t_c := (others => (others => '0'));

    ----------------------------------------------------------------------
    -- sync delay
    ----------------------------------------------------------------------
    signal s_avid_sr    : std_logic_vector(0 to C_LATENCY - 1) := (others => '0');
    signal s_hsync_n_sr : std_logic_vector(0 to C_LATENCY - 1) := (others => '1');
    signal s_vsync_n_sr : std_logic_vector(0 to C_LATENCY - 1) := (others => '1');
    signal s_field_n_sr : std_logic_vector(0 to C_LATENCY - 1) := (others => '0');

begin

    ------------------------------------------------------------------------
    -- per-frame control latch + vblank sequencer.
    ------------------------------------------------------------------------
    p_frame : process(clk)
        variable v_t : signed(11 downto 0);
        variable v_s : signed(31 downto 0);
    begin
        if rising_edge(clk) then
            s_prev_vsync_n <= data_in.vsync_n;
            -- Resolution scaling: per-mode steps, free-running from the timing
            -- ID (static while a mode runs).
            s_xs <= f_vstep_x(registers_in(8)(3 downto 0));
            s_ys <= f_vstep_y(registers_in(8)(3 downto 0));
            -- the plate moves at the same speed in every format (1080p30 = 8/8)
            case to_integer(unsigned(registers_in(8)(3 downto 0))) is
                when 0 | 2 | 4 | 6 | 10 | 14 => s_rk <= to_unsigned(4, 4);
                when 1 | 5 | 8 | 12          => s_rk <= to_unsigned(5, 4);
                when 3 | 9 | 11              => s_rk <= to_unsigned(10, 4);
                when others                  => s_rk <= to_unsigned(8, 4);
            end case;
            -- soft copy: 16 px x about 8 lines at 1080p, the same share of the
            -- picture elsewhere
            if s_xs = 4 then s_blk2 <= '1'; else s_blk2 <= '0'; end if;
            if    s_ys >= 960 then s_vk <= to_unsigned(1, 2);
            elsif s_ys >= 384 then s_vk <= to_unsigned(2, 2);
            else                   s_vk <= to_unsigned(3, 2);
            end if;
            -- angle table port (block RAM, then a fabric register)
            s_rom_q <= C_ANGROM(to_integer(s_rom_a));
            s_rom_r <= s_rom_q;

            if unsigned(registers_in(5)) >= 7 then
                s_k6_live <= '1';
            end if;

            s_vs_pulse <= '0';
            s_org_ld   <= '0';

            if data_in.avid = '1' then
                s_saw <= '1';
            end if;

            -- act on the FIRST vsync edge after active video only: analog
            -- vsync serrates into several edges per field.
            if data_in.vsync_n = '0' and s_prev_vsync_n = '1' and s_saw = '1' then
                s_saw <= '0';
                s_vs_pulse <= '1';

                s_k1_ink <= unsigned(registers_in(0));
                s_k2_con <= unsigned(registers_in(1));
                if f_moved(unsigned(registers_in(2)), s_k3_pit) = '1' then
                    s_k3_lv  <= (others => '1');
                    s_k3_pit <= unsigned(registers_in(2));
                elsif s_k3_lv /= 0 then
                    s_k3_lv  <= s_k3_lv - 1;
                    s_k3_pit <= unsigned(registers_in(2));
                end if;
                if f_moved(unsigned(registers_in(3)), s_k4_ang) = '1' then
                    s_k4_lv  <= (others => '1');
                    s_k4_ang <= unsigned(registers_in(3));
                elsif s_k4_lv /= 0 or unsigned(registers_in(3)) = 0 then
                    if s_k4_lv /= 0 then s_k4_lv <= s_k4_lv - 1; end if;
                    s_k4_ang <= unsigned(registers_in(3));
                end if;
                s_k5_wav <= unsigned(registers_in(4));
                s_scheme <= unsigned(registers_in(5));
                s_p12    <= unsigned(registers_in(7));
                s_cross  <= registers_in(6)(0);      -- S7
                s_invert <= registers_in(6)(1);      -- S8
                s_tint   <= registers_in(6)(2);      -- S9
                s_wmod   <= registers_in(6)(3);      -- S10

                -- interlace detect: did the field parity toggle since last vsync?
                s_fpar <= data_in.field_n;
                if data_in.field_n /= s_fpar then
                    s_ilace <= '1';
                else
                    s_ilace <= '0';
                end if;

                if registers_in(6)(4) = '1' then
                    s_dracc <= s_dracc + s_rk;  -- S11: one period per 32 frames at 30 Hz
                end if;

                -- two runs: first the pair 45 degrees on (R, S), then P and Q
                s_seq  <= to_unsigned(95, 7);
                s_diag <= '1';

            elsif s_seq /= 0 and data_in.avid = '0' then
                s_seq <= s_seq - 1;

                case to_integer(s_seq) is

                    -- cos and sin of Angle: cos a = sin(a + 90 degrees)
                    when 95 =>
                        if s_diag = '1' then s_ang <= s_k4_ang + to_unsigned(384, 10);
                        else                 s_ang <= s_k4_ang + to_unsigned(256, 10); end if;
                        -- Contrast: 1.0x .. 4.9x about mid-grey; Inks 1.0x .. 2.9x, or
                        -- three inks on top of each other close the shadows
                        s_gain <= to_unsigned(16, 7) + resize(s_k2_con(9 downto 4), 7);
                        if s_inks = '1' then s_gpix <= to_unsigned(16, 7) + resize(s_k2_con(9 downto 5), 7);
                        else                 s_gpix <= to_unsigned(16, 7) + resize(s_k2_con(9 downto 4), 7); end if;
                    when 94 | 89 =>
                        if s_ang(8) = '0' then s_rom_a <= s_ang(7 downto 0);
                        else                   s_rom_a <= not s_ang(7 downto 0) + 1; end if;
                        if s_ang(8) = '1' and s_ang(7 downto 0) = 0 then s_one <= '1';
                        else                                             s_one <= '0'; end if;
                        s_neg    <= s_ang(9);
                        s_depth6 <= s_p12(9 downto 4);
                    when 91 | 86 =>
                        if s_one = '1' then s_mag <= to_signed(1024, 18);
                        else                s_mag <= signed(resize(s_rom_r, 18)); end if;
                    when 90 =>
                        if s_neg = '1' then s_cos <= -s_mag; else s_cos <= s_mag; end if;
                        if s_diag = '1' then s_ang <= s_k4_ang + to_unsigned(128, 10);
                        else                 s_ang <= s_k4_ang; end if;
                    when 85 =>
                        if s_neg = '1' then s_sin <= -s_mag; else s_sin <= s_mag; end if;
                        -- Pitch is linear in FREQUENCY: 512 (period 128 px) up to
                        -- 16880 (period ~4 px).  Phase unit 256 = one line period,
                        -- 8 fractional bits.
                        s_step <= to_unsigned(512, 15)
                                  + shift_left(resize(s_k3_pit, 15), 4);

                    -- step * cos, step * sin (15 bits).  Angle 0 must give Penrose's
                    -- HORIZONTAL rules, so cos drives the per-LINE step and sin the
                    -- per-pixel one.
                    when 84 =>
                        s_mcp <= s_cos;
                        s_mcq <= s_sin;
                        s_ysh <= s_step;
                    when 68 =>
                        s_dpy <= resize(shift_right(s_mlp, 10), 18);
                        s_dpx <= resize(shift_right(s_mlq, 10), 18);

                    -- Resolution scaling.  Per-pixel terms scale by the x step
                    -- (shift/add), per-line terms by the Q4.8 y step.  Q is P
                    -- rotated 90 degrees: dqx = -dpy, dqy = dpx.
                    when 67 =>
                        s_dpxv <= f_sx(s_dpx, s_xs);
                        s_dqxv <= -f_sx(s_dpy, s_xs);
                        s_mcp  <= s_dpy;
                        s_mcq  <= s_dpx;
                        s_ysh  <= s_ys & "000";
                    when 54 =>
                        s_dpyv <= resize(shift_right(s_mlp, 8), 20);   -- dpy * sy
                        s_dqyv <= resize(shift_right(s_mlq, 8), 20);   -- dqy * sy
                    -- one sample's phase advance in this mode
                    when 53 =>
                        s_a1 <= f_abs20(s_dpxv); s_a2 <= f_abs20(s_dpyv);
                        s_a3 <= f_abs20(s_dqxv); s_a4 <= f_abs20(s_dqyv);
                    when 52 =>
                        if s_a1 > s_a2 then s_fp <= s_a1; else s_fp <= s_a2; end if;
                        if s_a3 > s_a4 then s_fq <= s_a3; else s_fq <= s_a4; end if;
                    when 51 =>
                        s_advp <= f_adv(s_fp);
                        s_advq <= f_adv(s_fq);

                    -- Relief depth: slider x contrast gain, so that the reach
                    -- follows Contrast as the sharp luma did
                    when 50 =>
                        s_mcp <= signed(resize(s_gain, 18));
                        -- Inks: half.  Where the bend cancels a screen's own pitch one ink
                        -- floods a patch, and three screens have three such places.
                        if s_inks = '1' then s_ysh <= '0' & s_depth6 & "00000000";
                        else                 s_ysh <= s_depth6 & "000000000"; end if;
                    when 43 => s_reld <= unsigned(s_mlp(12 downto 4));

                    -- origin = -(half width * per-pixel step + half height * per-line
                    -- step), in virtual units (SD is 1440 wide), plus Drift
                    when 42 =>
                        s_mcp <= s_dpx;
                        s_mcq <= -s_dpy;
                        if s_xs = 4 then s_ysh <= to_unsigned(720, 10) & "00000";
                        else             s_ysh <= to_unsigned(960, 10) & "00000"; end if;
                    when 31 =>
                        s_orgp <= -s_mlp(23 downto 0);
                        s_orgq <= -s_mlq(23 downto 0);
                        s_mcp  <= s_dpy;
                        s_mcq  <= s_dpx;
                        s_ysh  <= to_unsigned(540, 10) & "00000";
                    when 20 =>
                        s_orgp <= s_orgp - s_mlp(23 downto 0);
                        s_orgq <= s_orgq - s_mlq(23 downto 0);
                    when 19 =>
                        s_orgp <= s_orgp + shift_left(resize(signed('0' & s_dracc), 24), 8);
                        -- Inks: every screen crawls
                        if s_inks = '1' then
                            s_orgq <= s_orgq + shift_left(resize(signed('0' & s_dracc), 24), 8);
                        end if;
                    when 18 =>
                        -- interlaced source, BOTTOM field (field_n = '0', odd frame
                        -- rows): half a field step further down
                        if s_ilace = '1' and data_in.field_n = '0' then
                            s_orgp <= s_orgp + shift_right(resize(s_dpyv, 24), 1);
                            s_orgq <= s_orgq + shift_right(resize(s_dqyv, 24), 1);
                        end if;
                    when 17 =>
                        if s_diag = '1' then
                            s_drxv <= s_dpxv; s_dryv <= s_dpyv; s_orgr <= s_orgp; s_advr <= s_advp;
                            s_dsxv <= s_dqxv; s_dsyv <= s_dqyv; s_orgs <= s_orgq; s_advs <= s_advq;
                        else
                            s_org_ld <= '1';
                        end if;

                    when 16 =>      -- Ink: a bias on the whole tone ramp
                        s_bias <= signed(resize(shift_right(s_k1_ink, 1), 10))
                                  - to_signed(256, 10);
                    when 15 =>
                        s_white <= to_signed(255, 11) + resize(s_bias, 11);
                        s_wav4 <= s_k5_wav(9 downto 6);
                        -- K6 Scheme: the firmware loads a labelled default as its raw
                        -- label INDEX (0..6) until the knob or a preset has sent a
                        -- position (0..1023).
                        if    s_scheme < 7 and s_k6_live = '0' then s_sch3 <= s_scheme(2 downto 0);
                        elsif s_scheme < 147 then s_sch3 <= "000";   -- Parchment
                        elsif s_scheme < 293 then s_sch3 <= "001";   -- Gallery
                        elsif s_scheme < 439 then s_sch3 <= "010";   -- Night
                        elsif s_scheme < 586 then s_sch3 <= "011";   -- Blueprint
                        elsif s_scheme < 732 then s_sch3 <= "100";   -- Cyanotype
                        elsif s_scheme < 878 then s_sch3 <= "101";   -- Copper
                        else                      s_sch3 <= "110";   -- Inks
                        end if;

                    when 14 =>      -- constant rule weight when Width is Fixed
                        -- floored at 8 so Ink can never blank the plate
                        v_t := to_signed(64, 12) + resize(shift_right(s_bias, 2), 12);
                        if v_t < 8 then v_t := to_signed(8, 12); end if;
                        s_fixedw <= f_ct(v_t);
                    when 13 =>      -- ... and at least one sample wide
                        if s_fixedw < s_advp then s_fixedl <= resize(s_advp, 9);
                        else                      s_fixedl <= f_lim(s_fixedw, s_advp); end if;
                        -- Inks: twice that (white paper has to show between three
                        -- inks), at least one sample wide on both pairs of screens
                        if s_diag = '1' then
                            if    s_fixedw >= 104        then s_fixi <= to_unsigned(208, 8);
                            elsif s_fixedw(6 downto 0) & '0' < s_advp then s_fixi <= s_advp;
                            else                              s_fixi <= s_fixedw(6 downto 0) & '0'; end if;
                        elsif s_fixi < s_advp then
                            s_fixi <= s_advp;
                        end if;

                    when 12 =>      -- print scheme (K6), authored standard
                                    -- BT.601 and U/V-swapped at the compose
                        if s_sch3 = 6 then s_inks <= '1'; else s_inks <= '0'; end if;
                        if s_sch3 = 0 then                      -- Parchment
                            s_pap_y <= to_unsigned(740, 10);
                            s_pap_u <= to_unsigned(470, 10); s_pap_v <= to_unsigned(540, 10);
                            s_ink_y <= to_unsigned(30, 10);
                            s_ink_u <= to_unsigned(495, 10); s_ink_v <= to_unsigned(522, 10);
                        elsif s_sch3 = 1 then                   -- Gallery
                            s_pap_y <= to_unsigned(830, 10);
                            s_pap_u <= C_CHROMA_MID;         s_pap_v <= C_CHROMA_MID;
                            s_ink_y <= to_unsigned(40, 10);
                            s_ink_u <= C_CHROMA_MID;         s_ink_v <= C_CHROMA_MID;
                        elsif s_sch3 = 2 then                   -- Night
                            s_pap_y <= to_unsigned(120, 10);
                            s_pap_u <= C_CHROMA_MID;         s_pap_v <= C_CHROMA_MID;
                            s_ink_y <= to_unsigned(750, 10);
                            s_ink_u <= C_CHROMA_MID;         s_ink_v <= C_CHROMA_MID;
                        elsif s_sch3 = 3 then                   -- Blueprint
                            s_pap_y <= to_unsigned(300, 10);
                            s_pap_u <= to_unsigned(700, 10); s_pap_v <= to_unsigned(450, 10);
                            s_ink_y <= to_unsigned(850, 10);
                            s_ink_u <= to_unsigned(500, 10); s_ink_v <= to_unsigned(506, 10);
                        elsif s_sch3 = 4 then                   -- Cyanotype
                            s_pap_y <= to_unsigned(200, 10);
                            s_pap_u <= to_unsigned(640, 10); s_pap_v <= to_unsigned(470, 10);
                            s_ink_y <= to_unsigned(880, 10);
                            s_ink_u <= to_unsigned(520, 10); s_ink_v <= to_unsigned(505, 10);
                        else                                    -- Copper
                            s_pap_y <= to_unsigned(800, 10);
                            s_pap_u <= to_unsigned(480, 10); s_pap_v <= to_unsigned(530, 10);
                            s_ink_y <= to_unsigned(300, 10);
                            s_ink_u <= to_unsigned(430, 10); s_ink_v <= to_unsigned(600, 10);
                        end if;

                    when 1 =>
                        if s_diag = '1' then
                            s_diag <= '0';
                            s_seq  <= to_unsigned(95, 7);
                        end if;

                    when others => null;
                end case;

                -- the serial shift-add: cleared where a factor is loaded, one
                -- factor bit in every other state
                if s_seq = 84 or s_seq = 67 or s_seq = 50 or s_seq = 42 or s_seq = 31 then
                    s_mlp <= (others => '0');
                    s_mlq <= (others => '0');
                elsif (s_seq < 84 and s_seq > 68) or (s_seq < 67 and s_seq > 54)
                      or (s_seq < 50 and s_seq > 43) or (s_seq < 42 and s_seq > 31)
                      or (s_seq < 31 and s_seq > 20) then
                    v_s := shift_left(s_mlp, 1);
                    if s_ysh(14) = '1' then v_s := v_s + s_mcp; end if;
                    s_mlp <= v_s;
                    v_s := shift_left(s_mlq, 1);
                    if s_ysh(14) = '1' then v_s := v_s + s_mcq; end if;
                    s_mlq <= v_s;
                    s_ysh <= shift_left(s_ysh, 1);
                end if;
            end if;
        end if;
    end process p_frame;

    ------------------------------------------------------------------------
    -- Screen accumulators.  They start each field from the origin resolved in
    -- vblank, so the middle of the screen keeps its phase; Drift walks the origin
    -- so the rules crawl.
    ------------------------------------------------------------------------
    p_acc : process(clk)
    begin
        if rising_edge(clk) then
            s_avid_p <= data_in.avid;

            if s_org_ld = '1' then
                s_linp <= s_orgp;
                s_linq <= s_orgq;
                s_linr <= s_orgr;
                s_lins <= s_orgs;
            elsif data_in.avid = '1' and s_avid_p = '0' then
                s_accp <= s_linp;
                s_accq <= s_linq;
                s_linp <= s_linp + resize(s_dpyv, 24);
                s_linq <= s_linq + resize(s_dqyv, 24);
                s_accr <= s_linr;
                s_accs <= s_lins;
                s_linr <= s_linr + resize(s_dryv, 24);
                s_lins <= s_lins + resize(s_dsyv, 24);
            elsif data_in.avid = '1' then
                s_accp <= s_accp + resize(s_dpxv, 24);
                s_accq <= s_accq + resize(s_dqxv, 24);
                s_accr <= s_accr + resize(s_drxv, 24);
                s_accs <= s_accs + resize(s_dsxv, 24);
            end if;
        end if;
    end process p_acc;

    ------------------------------------------------------------------------
    -- R1: capture.  The contrast multiply's operands are registered here.
    -- The waver argument is Q's HIGH byte pair, so one sine period spans four
    -- line spacings along the rule -- a slow wander, not a buzz.
    -- For Inks the colour differences are taken here too: R - Y = 1.402 Cr,
    -- B - Y = 1.772 Cb, Y - G = 0.344 Cb + 0.714 Cr, all x2.5 as shift-adds.  The
    -- hardware's u carries Cr and its v carries Cb.
    ------------------------------------------------------------------------
    p_r1 : process(clk)
        variable v_cr, v_cb : signed(13 downto 0);
        variable v_s : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            r1_ydiff <= signed('0' & unsigned(data_in.y)) - to_signed(512, 11);
            r1_gain  <= signed('0' & s_gpix);
            v_cr := resize(signed(std_logic_vector'((not data_in.u(9)) & data_in.u(8 downto 0))), 14);
            v_cb := resize(signed(std_logic_vector'((not data_in.v(9)) & data_in.v(8 downto 0))), 14);
            r1_dr <= shift_left(v_cr, 2) - shift_right(v_cr, 1);    -- 3.5   Cr
            -- 4.5 Cb = 4 Cb + Cb / 2 (as in f_sx: the sign is not added to itself)
            v_s := ('0' & unsigned(v_cb(8 downto 0)) & "00") + ('0' & unsigned(v_cb(11 downto 1)));
            r1_db <= resize(signed(std_logic_vector'(v_cb(9) & std_logic_vector(v_s))), 14);
            r1_g1 <= v_cb - shift_right(v_cb, 3);                   -- 0.875 Cb
            r1_g2 <= shift_left(v_cr, 1) - shift_right(v_cr, 2);    -- 1.75  Cr
            r1_p     <= unsigned(s_accp(15 downto 8));
            r1_q     <= unsigned(s_accq(15 downto 8));
            r1_r     <= unsigned(s_accr(15 downto 8));
            r1_s     <= unsigned(s_accs(15 downto 8));
            r1_qsa   <= unsigned(s_accq(17 downto 8));
            s_ud(0)  <= unsigned(data_in.u);
            s_vd(0)  <= unsigned(data_in.v);
            for i in 1 to 7 loop
                s_ud(i) <= s_ud(i - 1);
                s_vd(i) <= s_vd(i - 1);
            end loop;
        end if;
    end process p_r1;

    ------------------------------------------------------------------------
    -- R2: contrast multiply + the sine tap.
    ------------------------------------------------------------------------
    p_r2 : process(clk)
    begin
        if rising_edge(clk) then
            r2_yp <= r1_ydiff * r1_gain;
            r2_qs <= f_qsin(r1_qsa);
            r2_p  <= r1_p;
            r2_q  <= r1_q;
            r2_r  <= r1_r;
            r2_s  <= r1_s;
            r2_dr <= r1_dr;
            r2_db <= r1_db;
            r2_dg <= r1_g1 + r1_g2;
        end if;
    end process p_r2;

    ------------------------------------------------------------------------
    -- R3: clamp the stretched luma back into the legal swing and take the
    -- top 8 bits as the working tone.  Inks: the same for R, G and B, which are
    -- what cyan, magenta and yellow leave out.
    ------------------------------------------------------------------------
    p_r3 : process(clk)
        variable v_y : signed(13 downto 0);
        variable v_c : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            v_y := to_signed(512, 14) + resize(shift_right(r2_yp, 4), 14);
            v_c := f_cy(v_y);
            r3_y8 <= v_c(9 downto 2);
            v_c := f_cy(resize(v_y, 15) + r2_dr);
            r3_c8 <= v_c(9 downto 2);
            v_c := f_cy(resize(v_y, 15) - r2_dg);
            r3_m8 <= v_c(9 downto 2);
            v_c := f_cy(resize(v_y, 15) + r2_db);
            r3_e8 <= v_c(9 downto 2);
            r3_qs <= r2_qs;
            r3_p  <= r2_p;
            r3_q  <= r2_q;
            r3_r  <= r2_r;
            r3_s  <= r2_s;
        end if;
    end process p_r3;

    ------------------------------------------------------------------------
    -- Soft copy of the picture for Relief.  Each block of 4 pixels (SD 2) is
    -- summed; one line of block RAM holds a running average down the picture,
    -- new = old + (in - old) / 2^k (the field's first line starts it afresh);
    -- s_soft is the mean of the last 4 blocks, run straight from block to block.
    -- In blanking the run is reloaded from column 0, so no error can outlive a
    -- line and every line starts with the value of the line above.
    -- The write follows the read of the same column by 5 clocks, when the read
    -- address has moved on: never the same address in one clock (no_rw_check).
    ------------------------------------------------------------------------
    p_soft : process(clk)
        variable v_last : std_logic;
        variable v_d    : signed(16 downto 0);
        variable v_n    : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- field's first active line
            if s_vs_pulse = '1' then
                s_first <= '1';
                s_fseen <= '0';
            elsif s_b3 = '1' then
                s_fseen <= '1';
            elsif s_fseen = '1' and s_avid_sr(C_SOFT_LAG - 1) = '0' and data_in.avid = '0' then
                s_first <= '0';
            end if;

            -- block sum, scaled to 4 pixels
            if s_blk2 = '1' then v_last := s_bpx(0); else v_last := s_bpx(0) and s_bpx(1); end if;
            s_b1 <= '0';
            if data_in.avid = '1' then
                if s_bpx = 0 then
                    s_bsum <= resize(unsigned(data_in.y), 12);
                else
                    s_bsum <= s_bsum + unsigned(data_in.y);
                end if;
                if v_last = '1' then
                    s_bpx <= (others => '0');
                    s_b1  <= '1';
                    s_c1  <= s_col;
                    s_col <= s_col + 1;
                else
                    s_bpx <= s_bpx + 1;
                end if;
            else
                s_bpx <= (others => '0');
                if s_avid_sr(C_SOFT_LAG - 1) = '0' then s_col <= (others => '0'); end if;
            end if;

            -- block RAM: read, fabric register
            s_sf_q <= r_soft(to_integer(s_col));
            s_sf_r <= s_sf_q;

            -- running average down the picture
            if s_blk2 = '1' then
                s_in1  <= s_bsum(10 downto 0) & '0';
                s_sdif <= signed(std_logic_vector'('0' & std_logic_vector(s_bsum(10 downto 0)) & "00000")) - signed('0' & s_sf_r);
            else
                s_in1  <= s_bsum;
                s_sdif <= signed(std_logic_vector'('0' & std_logic_vector(s_bsum) & "0000")) - signed('0' & s_sf_r);
            end if;
            s_sold <= unsigned(s_sf_r);
            s_b2   <= s_b1;
            s_c2   <= s_c1;
            case to_integer(s_vk) is
                when 1      => v_d := shift_right(s_sdif, 1);
                when 2      => v_d := shift_right(s_sdif, 2);
                when others => v_d := shift_right(s_sdif, 3);
            end case;
            if s_first = '1' then
                s_snew <= s_in1 & "0000";
            else
                s_snew <= s_sold + unsigned(v_d(15 downto 0));
            end if;
            s_b3 <= s_b2;
            s_c3 <= s_c2;
            if s_b3 = '1' then
                r_soft(to_integer(s_c3)) <= std_logic_vector(s_snew);
            end if;

            -- mean of 4 blocks: a block's step is spread over its pixels
            v_n := s_snew(15 downto 4);
            if data_in.avid = '0' and s_avid_sr(C_SOFT_LAG - 1) = '0' then
                for i in 0 to 3 loop s_n(i) <= unsigned(s_sf_r(15 downto 4)); end loop;
                s_soft  <= unsigned(s_sf_r(15 downto 4)) & "0000";
                s_dleft <= (others => '0');
            else
                if s_dleft /= 0 then
                    s_soft  <= s_soft + unsigned(resize(s_ddif, 16));
                    s_dleft <= s_dleft - 1;
                end if;
                if s_b3 = '1' then
                    s_n(0) <= v_n;
                    for i in 1 to 3 loop s_n(i) <= s_n(i - 1); end loop;
                    if s_blk2 = '1' then
                        s_ddif  <= shift_left(signed(resize(v_n, 14)) - signed(resize(s_n(3), 14)), 1);
                        s_dleft <= to_unsigned(2, 3);
                    else
                        s_ddif  <= signed(resize(v_n, 14)) - signed(resize(s_n(3), 14));
                        s_dleft <= to_unsigned(4, 3);
                    end if;
                end if;
            end if;

            -- soft luma (10.2) x depth / 256, in two halves; whole periods drop out
            s_rl  <= s_soft(15 downto 4) * s_reld(4 downto 0);
            s_rh  <= s_soft(15 downto 4) * s_reld(8 downto 5);
            s_rel <= resize(shift_right(resize(s_rl, 18) + shift_left(resize(s_rh, 18), 5), 8), 8);
        end if;
    end process p_soft;

    ------------------------------------------------------------------------
    -- R4: the ink tone (255 = black = full ink, Penrose's `not luma`, plus the
    -- Ink bias) and the waver,
    --   wob = sin(Q) * Waver -- up to ~+/-60, a quarter period of wander.
    ------------------------------------------------------------------------
    p_r4 : process(clk)
        variable v_t : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            r4_wob <= resize(shift_right(r3_qs * signed('0' & s_wav4), 7), 12);
            v_t    := s_white - signed(resize(r3_y8, 11));
            r4_t   <= f_ct(v_t);
            v_t    := s_white - signed(resize(r3_c8, 11));
            r4_tc  <= f_ct(v_t);
            v_t    := s_white - signed(resize(r3_m8, 11));
            r4_tm  <= f_ct(v_t);
            v_t    := s_white - signed(resize(r3_e8, 11));
            r4_te  <= f_ct(v_t);
            r4_p   <= r3_p;
            r4_q   <= r3_q;
            r4_r   <= r3_r;
            r4_s   <= r3_s;
        end if;
    end process p_r4;

    ------------------------------------------------------------------------
    -- R5: displace the fields; only the low 8 bits of the sum matter.
    -- Rule weights: the first field's is the tone itself.  With Cross on it grows
    -- at 3/8 of the pace above 96, and the second field starts at tone 64 and
    -- catches up with it: black is two open sets of rules at 60 % each.
    ------------------------------------------------------------------------
    p_r5 : process(clk)
        variable v_b : unsigned(7 downto 0);
        variable v_c : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            v_b := s_rel + unsigned(r4_wob(7 downto 0));
            r5_ph1 <= r4_p + v_b;
            r5_ph2 <= r4_q + v_b;
            r5_ph3 <= r4_r + v_b;
            r5_ph4 <= r4_s + v_b;
            r5_tc  <= r4_tc;
            r5_tm  <= r4_tm;
            r5_te  <= r4_te;
            v_c := shift_right(r4_t, 2) + shift_right(r4_t, 3);
            if s_cross = '1' and r4_t > 96 then
                r5_w1 <= v_c + 60;
            else
                r5_w1 <= r4_t;
            end if;
            if r4_t < 64 then
                r5_w2 <= (others => '0');
            elsif r4_t < 160 then
                r5_w2 <= r4_t - 64;
            else
                r5_w2 <= shift_right(r4_t, 1) + shift_right(r4_t, 3) - 4;
            end if;
        end if;
    end process p_r5;

    ------------------------------------------------------------------------
    -- R6: the weights of Inks.  Cyan, magenta and yellow are as heavy as the picture
    -- needs them.  Cross prints black over the darker tones (r5_w2) and takes half
    -- of it off the three, so their hues stay and the shadows open into a weave of
    -- four inks.  Width = Fixed: an ink is there, at one weight, or it is not.
    ------------------------------------------------------------------------
    p_inks : process(clk)
        function f_ink(t, k : unsigned(7 downto 0); cross, wmod : std_logic;
                       f : unsigned(7 downto 0)) return unsigned is
            variable d : signed(9 downto 0);
        begin
            if cross = '1' then
                d := signed(resize(t, 10)) - signed(resize(k(7 downto 1), 10));
            else
                d := signed(resize(t, 10));
            end if;
            if wmod = '0' then
                if t >= 96 then return f; else return to_unsigned(0, 8); end if;
            elsif d < 0 then
                return to_unsigned(0, 8);
            else
                return unsigned(d(7 downto 0));
            end if;
        end function;
    begin
        if rising_edge(clk) then
            if s_inks = '1' then
                r6_w1 <= f_ink(r5_tc, r5_w2, s_cross, s_wmod, s_fixi);
                r6_w2 <= f_ink(r5_tm, r5_w2, s_cross, s_wmod, s_fixi);
            else
                r6_w1 <= r5_w1;
                r6_w2 <= r5_w2;
            end if;
            r6_w3  <= f_ink(r5_te, r5_w2, s_cross, s_wmod, s_fixi);
            r6_w4  <= r5_w2;
            r6_ph1 <= r5_ph1;
            r6_ph2 <= r5_ph2;
            r6_ph3 <= r5_ph3;
            r6_ph4 <= r5_ph4;
        end if;
    end process p_inks;

    ------------------------------------------------------------------------
    -- R7: no rule and no paper gap thinner than one sample of this mode.
    ------------------------------------------------------------------------
    p_lim : process(clk)
    begin
        if rising_edge(clk) then
            if s_wmod = '1' or s_inks = '1' then
                r7_w1 <= f_lim(r6_w1, s_advp);
            else
                r7_w1 <= s_fixedl;
            end if;
            if s_cross = '1' or s_inks = '1' then
                r7_w2 <= f_lim(r6_w2, s_advq);
            else
                r7_w2 <= (others => '0');
            end if;
            r7_w3 <= f_lim(r6_w3, s_advr);
            if s_cross = '1' then
                r7_w4 <= f_lim(r6_w4, s_advs);
            else
                r7_w4 <= (others => '0');
            end if;
            r7_ph1 <= r6_ph1;
            r7_ph2 <= r6_ph2;
            r7_ph3 <= r6_ph3;
            r7_ph4 <= r6_ph4;
        end if;
    end process p_lim;

    ------------------------------------------------------------------------
    -- R8: the compare that has been the whole point since Penrose --
    -- phase-within-period < thickness.
    ------------------------------------------------------------------------
    p_r8 : process(clk)
        function f_on(p : unsigned(7 downto 0); w : unsigned(8 downto 0)) return std_logic is
        begin
            if resize(p, 9) < w then return '1'; else return '0'; end if;
        end function;
    begin
        if rising_edge(clk) then
            r8_1 <= f_on(r7_ph1, r7_w1);
            r8_2 <= f_on(r7_ph2, r7_w2);
            r8_3 <= f_on(r7_ph3, r7_w3);
            r8_4 <= f_on(r7_ph4, r7_w4);
        end if;
    end process p_r8;

    ------------------------------------------------------------------------
    -- R9: ink or paper.  Tint hands BOTH ink and paper the source's own
    -- chroma, so the print takes the colour of whatever it is cutting (the
    -- paper carries it visibly; dark ink alone clips to black on hardware).
    -- Inks: the eight colours three transparent inks make on white paper; black
    -- covers them all, and Invert is the negative.  Tint keeps their brightness
    -- and takes the source's chroma, as in every scheme.
    -- Generated colours are U/V-SWAPPED here (the hardware swaps U/V); the
    -- Tint chroma is a dry path and is not.
    ------------------------------------------------------------------------
    p_r9 : process(clk)
        variable v_i : std_logic_vector(2 downto 0);
        variable v_y, v_cb, v_cr : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            v_i := (r8_3 or r8_4) & (r8_2 or r8_4) & (r8_1 or r8_4);
            if s_invert = '1' then v_i := not v_i; end if;
            if s_inks = '1' then
                case v_i is
                    when "000"  => v_y := to_unsigned(826, 10); v_cb := to_unsigned(512, 10); v_cr := to_unsigned(512, 10);  -- paper
                    when "001"  => v_y := to_unsigned(539, 10); v_cb := to_unsigned(678, 10); v_cr := to_unsigned(185, 10);  -- cyan
                    when "010"  => v_y := to_unsigned(377, 10); v_cb := to_unsigned(683, 10); v_cr := to_unsigned(840, 10);  -- magenta
                    when "011"  => v_y := to_unsigned(157, 10); v_cb := to_unsigned(810, 10); v_cr := to_unsigned(463, 10);  -- blue
                    when "100"  => v_y := to_unsigned(720, 10); v_cb := to_unsigned(149, 10); v_cr := to_unsigned(590, 10);  -- yellow
                    when "101"  => v_y := to_unsigned(436, 10); v_cb := to_unsigned(312, 10); v_cr := to_unsigned(260, 10);  -- green
                    when "110"  => v_y := to_unsigned(310, 10); v_cb := to_unsigned(385, 10); v_cr := to_unsigned(888, 10);  -- red
                    when others => v_y := to_unsigned( 90, 10); v_cb := to_unsigned(512, 10); v_cr := to_unsigned(512, 10);  -- black
                end case;
            elsif ((r8_1 or r8_2) xor s_invert) = '1' then
                v_y := s_ink_y; v_cb := s_ink_u; v_cr := s_ink_v;
            else
                v_y := s_pap_y; v_cb := s_pap_u; v_cr := s_pap_v;
            end if;
            r9_y <= v_y;
            if s_tint = '1' then
                r9_u <= s_ud(7);
                r9_v <= s_vd(7);
            else
                r9_u <= v_cr;
                r9_v <= v_cb;
            end if;
        end if;
    end process p_r9;

    ------------------------------------------------------------------------
    -- R10..R12: chroma of Inks through [1 2 1]/4 (the picture's outer pixels are
    -- their own neighbours), everything else straight through.  Blanking gate at
    -- the output register: neutral outside active video.
    ------------------------------------------------------------------------
    p_out : process(clk)
        variable v_l, v_r : unsigned(9 downto 0);
        variable v_s : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            r10_y <= r9_y;   r10_u <= r9_u;   r10_v <= r9_v;
            r11_y <= r10_y;  r11_u <= r10_u;  r11_v <= r10_v;
            -- avid of r9 / r10 / r11 = s_avid_sr(8 / 9 / 10)
            if s_avid_sr(10) = '1' then v_l := r11_u; else v_l := r10_u; end if;
            if s_avid_sr(8)  = '1' then v_r := r9_u;  else v_r := r10_u; end if;
            r11_su <= resize(v_l, 11) + resize(v_r, 11);
            if s_avid_sr(10) = '1' then v_l := r11_v; else v_l := r10_v; end if;
            if s_avid_sr(8)  = '1' then v_r := r9_v;  else v_r := r10_v; end if;
            r11_sv <= resize(v_l, 11) + resize(v_r, 11);

            if s_avid_sr(C_LATENCY - 2) = '0' then
                s_out_y <= to_unsigned(64, 10);
                s_out_u <= C_CHROMA_MID;
                s_out_v <= C_CHROMA_MID;
            else
                s_out_y <= r11_y;
                if s_inks = '1' then
                    v_s := resize(r11_su, 12) + (r11_u & '0');
                    s_out_u <= v_s(11 downto 2);
                    v_s := resize(r11_sv, 12) + (r11_v & '0');
                    s_out_v <= v_s(11 downto 2);
                else
                    s_out_u <= r11_u;
                    s_out_v <= r11_v;
                end if;
            end if;
        end if;
    end process p_out;

    ------------------------------------------------------------------------
    -- sync delay + output
    ------------------------------------------------------------------------
    p_sync : process(clk)
    begin
        if rising_edge(clk) then
            s_avid_sr    <= data_in.avid    & s_avid_sr   (0 to C_LATENCY - 2);
            s_hsync_n_sr <= data_in.hsync_n & s_hsync_n_sr(0 to C_LATENCY - 2);
            s_vsync_n_sr <= data_in.vsync_n & s_vsync_n_sr(0 to C_LATENCY - 2);
            s_field_n_sr <= data_in.field_n & s_field_n_sr(0 to C_LATENCY - 2);
        end if;
    end process p_sync;

    data_out.y       <= std_logic_vector(s_out_y);
    data_out.u       <= std_logic_vector(s_out_u);
    data_out.v       <= std_logic_vector(s_out_v);
    data_out.avid    <= s_avid_sr(C_LATENCY - 1);
    data_out.hsync_n <= s_hsync_n_sr(C_LATENCY - 1);
    data_out.vsync_n <= s_vsync_n_sr(C_LATENCY - 1);
    data_out.field_n <= s_field_n_sr(C_LATENCY - 1);

end architecture videosky;
