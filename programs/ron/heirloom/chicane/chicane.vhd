-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Chicane v0.2.0 -- Heirloom photo set 2, program 3, rebuilt from the photo WIN_20221124_23_23_55.
-- v0.2.0 (2026-12-15, uniform Heirloom controls): K4 Motion (was K5), K5 Palette (10 steps: Photo = the old S10
--   CMYK, Mono = the old S10 Mono, then eight shared palettes through C_KPAL), S10 Rings Photo / Wide (was the K4
--   knob: Photo = the old 512, Wide = 800, through the same glide and LFO), S11 Source defaults to Osc (TOML),
--   the Osc drift counter 11 bits (no lurch every 256 fields).  Latency 20 -> 24.
--
-- The photo: white, grey, black, cyan, magenta and yellow bands; wide diagonals crossed by thin-banded
-- ribbons that run in a stepped track and fall over curved edges, nested crescents at the lower left and a
-- yellow disc with a lens at the lower right.  The picture is a SUM OF SEPARATELY QUANTIZED TERMS read
-- through a cyclic staircase of eight colours (white, cyan, magenta, yellow, black, dark / mid / light grey):
--
--   qd  diagonal: floor(min(gn |sigma| + Kd, TOP)), sigma = g (s + slide), s = a X + b Y + c Y^2 + d X Y - s0
--       (folded: gn = 35/32 on the negative side; the clip TOP is the yellow disc; K1 pivots about the clip)
--   u   ribbons: max over k = 1, 2 of floor(max(0, h - |min(v_k, a_k)|)) (tents, h = P12)
--       v_k = (y - track_k(x)) / 15.7, track = c_k + A_k (net x + zigzag), a_k = (X_k - kappa_k w^2 - x) / ra
--   qc  crescents: min(floor((xc - x) / cra + (w / crb)^2 + phi) - 1, floor(max(q_2, 0) / 2)) left of xc
--   ql  lens: +1 inside |x - lx| / lw + ((y - ly) / lh)^2 < 1
--   cam camera: (L - mean) K6^2 / 8 rounded to eighths of a level, a smooth luma term (posterized contours)
--   index = 8 (qd + u + qc + ql) + cam + the palette LFO, mod 128 eighths, through the palette ROM
--
--   K1  Bands   diagonal band density 0.25x .. 4x (pivot at the disc's edge, so the disc keeps its colour)
--   K2  Tilt    diagonal angle, bipolar +-8 deadband: band slope -0.7 .. 0.3 (photo) .. 1.3 lines per px
--   K3  Steps   track step height, square law: 0 straight ribbons .. the photo .. 4x zigzag
--   K4  Motion  depth of the LFO bank (palette phase, band slide, track run, steps, cliff, radius,
--               ring wander, lens drift)
--   K5  Palette Photo (CMYK) / Mono (eight greys) / Vega / Ultra / Moss / Mint / Terra / Ember / Ocean / Gold
--               (C_KPAL: the finished Photo picture recoloured by tone and warm / cool)
--   K6  Camera  (square law) the camera luma as a fourth term: posterized contours woven through the bands
--   S7  Track   Chicane / Wave (a symmetric zigzag at twice the frequency, no mean descent)
--   S8  Arcs    Round / Diamond (16 |w| for w^2 / 32 in the falls and crescents: straight chevrons that lean
--               more than the arcs near the centre row and less far from it, nested chevron crescents;
--               8 |w| in the lens: a diamond)
--   S9  Stairs  Cycle / Bounce (the staircase folds 0..7..0)
--   S10 Rings   ring system radius about (330, 781): falls, crescents, lens size.  Photo (the old K4 at 512,
--               1x) / Wide (800, 1.94x: the right-hand fall leaves the frame, the checker arc and the
--               crescents move right, the lens doubles)
--   S11 Source  Video / Osc (default Osc)
--   P12 Cliff   ribbon tent height h: 2 (one stripe) .. 6 (the photo) .. 25 (three cycles), each 1/256 level
--               under the whole level so a tent peak is never a 1-px ridge line at the defaults
--
-- Engine: vblank-zone sequencer on one serial multiplier (shared glide, LFO bank, field constants), a
-- per-line serial multiplier (the next line's ring / lens / diagonal terms), per-pixel accumulators (no
-- per-pixel multiply), a 22-stage pixel path (the K5 palette stage at 11..14).  Virtual 1080-line coordinates (SD shows the centre 4:3).
-- Colour: 512-entry palette ROM (photo / mono x cycle / bounce x 128 eighths).  Output conditioning: chroma
-- [1 2 2 2 2 2 2 2 1]/16 (8-sample delay in block RAM, per-line resync), luma [1 2 1]/4 and x 13/16,
-- blanking gate.  Colours in the hardware convention (u = Cr).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.chicane_pkg.all;
use work.all;

architecture chicane of program_top is
    -- IO-align pad: 3 register stages after the program's own output so the
    -- data_in -> data_out latency (21 + 3 = 24 clocks) is a multiple of 4,
    -- as the SDK requires; must match processing_delay_clks in the TOML.
    constant C_PROCESSING_DELAY_CLKS : natural := 24;
    signal s_io_align_in : t_video_stream_yuv444_30b;
    type t_io_align_pad is array (0 to 2) of t_video_stream_yuv444_30b;
    signal s_io_align_pad : t_io_align_pad;
    constant C_LAT : integer := 21;   -- the program's own latency (v0.2.0: + 4 for the K5 palette stage)

    function f_vstep_y(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(1138, 12);
            when 4          => return to_unsigned(576, 12);
            when 8          => return to_unsigned(960, 12);
            when 12         => return to_unsigned(480, 12);
            when 5 | 6 | 14 => return to_unsigned(384, 12);
            when 1 | 2 | 10 => return to_unsigned(512, 12);
            when others     => return to_unsigned(256, 12);
        end case;
    end function;
    -- x step in h (half virtual px) per pixel: 1080 = 2, 720p = 3, SD = 4 (SD = the centre 1440 virtual px)
    function f_vstep_x(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(4, 3);
            when 5 | 6 | 14     => return to_unsigned(3, 3);
            when others         => return to_unsigned(2, 3);
        end case;
    end function;
    -- oscillator lattice: y step per line = ys * 121 / 256
    function f_oys(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(537, 10);
            when 4          => return to_unsigned(272, 10);
            when 8          => return to_unsigned(453, 10);
            when 12         => return to_unsigned(226, 10);
            when 5 | 6 | 14 => return to_unsigned(181, 10);
            when 1 | 2 | 10 => return to_unsigned(242, 10);
            when others     => return to_unsigned(121, 10);
        end case;
    end function;
    -- 2^30 / (8-px cells per field), for the field mean of the camera luma
    function f_rc(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(49710, 16);
            when 8          => return to_unsigned(41425, 16);
            when 4          => return to_unsigned(24855, 16);
            when 12         => return to_unsigned(20712, 16);
            when 1 | 2 | 10 => return to_unsigned(8285, 16);
            when 5 | 6 | 14 => return to_unsigned(9321, 16);
            when others     => return to_unsigned(4143, 16);
        end case;
    end function;
    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;
    function f_abs(v : signed) return signed is
    begin
        if v(v'high) = '1' then return (not v) + 1; else return v; end if;
    end function;
    function f_neg(v : signed) return signed is
    begin
        return (not v) + 1;
    end function;
    -- a 10-bit knob value minus 512, as a signed value (no adder: the top bit flips)
    function f_flip(k : unsigned(9 downto 0)) return signed is
        variable v : signed(9 downto 0);
    begin
        v := signed((not k(9)) & k(8 downto 0));
        return v;
    end function;
    function f_clamp10(v : signed(11 downto 0)) return unsigned is
    begin
        if v(11) = '1' then return to_unsigned(0, 10);
        elsif v(10) = '1' then return to_unsigned(1023, 10);
        else return unsigned(v(9 downto 0)); end if;
    end function;
    -- 2^(e/256) in Q12 from the ROM mantissa (Q15) and the octave sh = e >> 8 (-4 .. 3)
    function f_exs(m : unsigned(15 downto 0); sh : signed(2 downto 0)) return unsigned is
    begin
        case to_integer(sh) is
            when 3      => return m;
            when 2      => return shift_right(m, 1);
            when 1      => return shift_right(m, 2);
            when 0      => return shift_right(m, 3);
            when -1     => return shift_right(m, 4);
            when -2     => return shift_right(m, 5);
            when -3     => return shift_right(m, 6);
            when others => return shift_right(m, 7);
        end case;
    end function;

    attribute no_rw_check : boolean;
    -- camera cell store: the vertical one-pole state (14 bits) per 8-pixel cell (read 2 clocks before its write)
    type t_ram is array (0 to 255) of std_logic_vector(31 downto 0);
    signal lb : t_ram := (others => (others => '0'));
    attribute no_rw_check of lb : signal is true;
    signal s_lb_wa, s_lb_ra : unsigned(7 downto 0) := (others => '0');
    signal s_lb_wd : std_logic_vector(31 downto 0) := (others => '0');
    signal s_lb_we : std_logic := '0';
    signal s_lb_q  : std_logic_vector(31 downto 0) := (others => '0');
    -- chroma box delay (written every clock at rc + 6, read rc)
    type t_cring is array (0 to 255) of std_logic_vector(15 downto 0);
    signal cru, crv : t_cring := (others => (others => '0'));
    attribute no_rw_check of cru : signal is true;
    attribute no_rw_check of crv : signal is true;
    signal r_cru, r_crv : std_logic_vector(15 downto 0) := (others => '0');
    signal s_csu8, s_csv8 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal rc : unsigned(7 downto 0) := (others => '0');

    -- ROMs (registered address and data)
    signal r_ex_a  : unsigned(7 downto 0) := (others => '0');
    signal r_ex_q  : unsigned(15 downto 0) := (others => '0');
    signal r_pal_a : unsigned(8 downto 0) := (others => '0');
    signal r_pal_q : std_logic_vector(31 downto 0) := (others => '0');

    -- source side: oscillator lattice and the camera filter
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(10 downto 0) := (others => '0');   -- 11 bits (v0.2.0): 2048 x 128 / x 96 = whole periods
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_lav, s_f1, s_f2, s_first, s_ffirst : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal s_oldv, s_newv : unsigned(13 downto 0) := (others => '0');
    signal s_lvv : unsigned(13 downto 0) := (others => '0');
    signal s_hh  : unsigned(16 downto 0) := (others => '0');
    signal s_dl  : signed(9 downto 0) := (others => '0');
    signal s_sa, s_sb : unsigned(9 downto 0) := (others => '0');
    signal s_sn, s_sn2 : std_logic := '0';
    signal s_cq  : signed(12 downto 0) := (others => '0');
    signal s_cam : unsigned(6 downto 0) := (others => '0');
    signal p5_co : unsigned(6 downto 0) := (others => '0');   -- camera + palette LFO, eighths
    signal p6_co : unsigned(6 downto 0) := (others => '0');
    signal s_sum : unsigned(25 downto 0) := (others => '0');

    -- timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_sd   : std_logic := '0';                                 -- SD: x0 = 480 h
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(11 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- knobs: glided (Q3), switches
    signal s_g1 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g2 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g3 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g4 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g5 : unsigned(12 downto 0) := to_unsigned(358 * 8, 13);
    signal s_g6 : unsigned(12 downto 0) := to_unsigned(1023 * 8, 13);
    signal s_gp : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_gm : unsigned(12 downto 0) := (others => '0');
    signal s_gd : signed(14 downto 0) := (others => '0');
    signal s_gr : unsigned(9 downto 0) := (others => '0');
    signal s_wave, s_dia, s_bnc, s_mono, s_src : std_logic := '0';
    signal s_wide : std_logic := '0';                             -- S10 Rings: Photo (512) / Wide (800) into the K4 glide
    -- K5 Palette (10 steps, v0.2.0): 0 Photo (CMYK), 1 Mono (s_mono), 2..9 the shared steps (s_kpon) through C_KPAL
    signal s_pali : unsigned(3 downto 0) := (others => '0');
    signal s_k5p  : unsigned(13 downto 0) := (others => '0');   -- K5 x 10: step = bits 13..10
    signal s_kpon : std_logic := '0';
    signal kp_a : unsigned(8 downto 0) := (others => '0');
    signal kp_q, kp_f : std_logic_vector(15 downto 0) := (others => '0');
    signal kp_y1, kp_y2, kp_y3, kp_yo : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal kp_u1, kp_u2, kp_u3, kp_uo : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal kp_v1, kp_v2, kp_v3, kp_vo : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- the serial multiplier (right-shifting accumulator), shared by the field sequencer (vblank zone) and the
    -- per-line engine (active lines), and the sequencer's scratch
    signal f_a   : unsigned(19 downto 0) := (others => '0');
    signal f_b   : unsigned(15 downto 0) := (others => '0');
    signal f_acc : unsigned(35 downto 0) := (others => '0');
    signal z_fa  : unsigned(19 downto 0) := (others => '0');
    signal z_fb  : signed(16 downto 0) := (others => '0');      -- signed operand; |z_fb| loads f_b
    signal z_neg, z_sgn : std_logic := '0';
    signal z_mx  : unsigned(15 downto 0) := (others => '0');    -- 2^(e/256) Q12 from the ROM (one shared shift)
    signal z_vs  : unsigned(10 downto 0) := (others => '0');    -- v_s(28 downto 18), registered (LFO outputs)
    signal z_sel : unsigned(5 downto 0) := (others => '0');
    signal z_pre, z_ld : std_logic := '0';
    signal z_gp  : std_logic_vector(1 downto 0) := "00";
    signal z_gc  : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';
    signal s_fc  : unsigned(15 downto 0) := (others => '0');     -- field counter (LFO phase = fc * inc)
    signal z_ph  : unsigned(15 downto 0) := (others => '0');
    signal z_r   : unsigned(19 downto 0) := (others => '0');     -- chained product (parabola, k3e^2, q^2)
    signal z_ke  : unsigned(9 downto 0) := (others => '0');      -- clamped knob + LFO (K3, K4, P12)
    signal z_d2  : signed(11 downto 0) := (others => '0');
    signal z_esh : signed(2 downto 0) := (others => '0');
    signal z_g   : unsigned(15 downto 0) := to_unsigned(4096, 16);
    signal z_t5  : signed(13 downto 0) := (others => '0');
    signal z_tv  : signed(13 downto 0) := (others => '0');      -- the diagonal's inner term
    signal z_p   : unsigned(12 downto 0) := (others => '0');
    signal z_kmd1, z_kmd2 : unsigned(12 downto 0) := (others => '0');
    signal z_ir, z_rr : unsigned(15 downto 0) := to_unsigned(4096, 16);
    signal z_ri  : unsigned(12 downto 0) := (others => '0');     -- 1/R x (IRA | IRC | IRL)
    signal z_sv  : signed(11 downto 0) := (others => '0');      -- x0 - ring centre, then x0 - lens centre
    signal z_qa  : unsigned(9 downto 0) := (others => '0');
    signal z_qn  : std_logic := '0';

    -- field constants
    signal c_off8 : signed(3 downto 0) := (others => '0');
    signal c_al   : signed(15 downto 0) := (others => '0');
    signal c_g0   : signed(27 downto 0) := (others => '0');
    signal c_kd   : signed(13 downto 0) := (others => '0');
    signal c_ms1, c_ms2 : unsigned(15 downto 0) := (others => '0');
    signal c_wr1, c_wr2 : signed(23 downto 0) := (others => '0');
    signal c_z01, c_z02 : signed(23 downto 0) := (others => '0');
    signal c_dist0 : unsigned(10 downto 0) := (others => '0');
    signal c_dir0 : std_logic := '0';
    signal c_ph   : unsigned(10 downto 0) := to_unsigned(960, 11);
    signal c_xa0  : signed(25 downto 0) := (others => '0');
    signal c_xc0, c_xl0 : signed(23 downto 0) := (others => '0');
    signal c_xas  : unsigned(14 downto 0) := (others => '0');
    signal c_xcs  : unsigned(11 downto 0) := (others => '0');
    signal c_xls  : unsigned(12 downto 0) := (others => '0');
    signal c_h    : unsigned(12 downto 0) := to_unsigned(1535, 13);
    signal c_k6   : unsigned(5 downto 0) := (others => '0');
    signal c_mean : unsigned(7 downto 0) := (others => '0');
    signal c_cy, c_cly : signed(11 downto 0) := (others => '0');
    signal c_l1s, c_l2s : signed(23 downto 0) := (others => '0');
    signal c_l1d, c_l2d : unsigned(11 downto 0) := (others => '0');
    -- the per-line engine's multiplicand constants (written by the sequencer at the PL slot's address)
    type t_cram is array (0 to 15) of std_logic_vector(15 downto 0);
    signal cram : t_cram := (others => (others => '0'));
    attribute no_rw_check of cram : signal is true;
    signal s_cr_wa, s_cr_ra : unsigned(3 downto 0) := (others => '0');
    signal s_cr_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal s_cr_we : std_logic := '0';
    signal r_crq   : std_logic_vector(15 downto 0) := (others => '0');

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_start : std_logic := '0';

    -- per-line engine (on the shared multiplier: the next line's values) and the line registers
    signal e_yn   : unsigned(19 downto 0) := (others => '0');
    signal pl_go, pl_run, pl_pre, pl_ld : std_logic := '0';
    signal pl_slot : unsigned(3 downto 0) := (others => '0');
    signal pl_ph  : unsigned(4 downto 0) := (others => '0');
    signal pl_y   : unsigned(10 downto 0) := (others => '0');
    signal pl_awr, pl_awl : unsigned(10 downto 0) := (others => '0');
    signal p_aw, p_al, p_y2 : unsigned(15 downto 0) := (others => '0');
    signal p_tgc  : unsigned(23 downto 0) := (others => '0');
    signal p_tgb  : unsigned(25 downto 0) := (others => '0');
    signal p_slope : signed(16 downto 0) := (others => '0');
    signal p_s1   : signed(27 downto 0) := (others => '0');
    signal r_al1, r_al2 : signed(17 downto 0) := (others => '0');
    signal r_wc   : unsigned(16 downto 0) := (others => '0');      -- wc + CX - 256
    signal r_wl   : unsigned(8 downto 0) := (others => '0');
    signal r_yr   : unsigned(14 downto 0) := (others => '0');
    signal r_ss   : signed(27 downto 0) := (others => '0');
    signal r_sd   : signed(19 downto 0) := (others => '0');
    signal p_sdt  : signed(19 downto 0) := (others => '0');  -- 2x / 4x slope, staged (x + 2x on one sign net hangs router1)
    signal l_al1, l_al2 : signed(17 downto 0) := (others => '0');
    signal l_wc   : unsigned(16 downto 0) := (others => '0');
    signal l_wl   : unsigned(8 downto 0) := (others => '0');
    signal l_yr   : unsigned(14 downto 0) := (others => '0');
    signal l_sd   : signed(19 downto 0) := (others => '0');

    -- per-pixel accumulators (stage 0)
    signal a_s    : signed(27 downto 0) := (others => '0');
    signal a_l1, a_l2 : signed(23 downto 0) := (others => '0');
    signal a_z1, a_z2 : signed(23 downto 0) := (others => '0');
    signal a_dist : unsigned(10 downto 0) := (others => '0');
    signal a_dir  : std_logic := '0';
    signal a_xa   : signed(25 downto 0) := (others => '0');
    signal a_xc, a_xl : signed(23 downto 0) := (others => '0');

    -- pixel path
    signal p1_sa  : unsigned(14 downto 0) := (others => '0');
    signal p1_sn, p1_gate : std_logic := '0';
    signal p1_v1, p1_v2, p1_a1, p1_a2, p1_uc : signed(18 downto 0) := (others => '0');
    signal p1_lx  : unsigned(8 downto 0) := (others => '0');
    signal p2_d1  : unsigned(15 downto 0) := (others => '0');
    signal p2_q1, p2_q2 : signed(18 downto 0) := (others => '0');
    signal p2_cf  : signed(10 downto 0) := (others => '0');
    signal p2_gate, p2_ql : std_logic := '0';
    signal p3_t   : signed(16 downto 0) := (others => '0');
    signal p3_aq1, p3_aq2 : unsigned(18 downto 0) := (others => '0');
    signal p3_c2  : unsigned(9 downto 0) := (others => '0');
    signal p3_cf  : signed(10 downto 0) := (others => '0');
    signal p3_gate, p3_ql, p4_ql : std_logic := '0';
    signal p4_qd, p4_qc : unsigned(3 downto 0) := (others => '0');
    signal p4_e1, p4_e2 : signed(19 downto 0) := (others => '0');
    signal p5_u   : unsigned(4 downto 0) := (others => '0');
    signal p5_s   : unsigned(3 downto 0) := (others => '0');
    signal p6_l   : unsigned(3 downto 0) := (others => '0');
    signal p9_pal : std_logic_vector(29 downto 0) := (others => '0');
    signal s_y10  : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u10, s_v10 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_bxh  : std_logic_vector(7 downto 0) := (others => '0');

    -- output conditioning
    signal s_boxu, s_boxv, s_boxud, s_boxvd : unsigned(13 downto 0) := to_unsigned(4096, 14);
    signal s_y11, s_y12, s_y13, s_y14, s_y15, s_y16x : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_yf  : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u16, s_v16 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_yo  : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_uo, s_vo : unsigned(9 downto 0) := to_unsigned(512, 10);

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift := (others => '1');
    signal s_vsync_sr : t_bit_shift := (others => '1');
    signal s_field_sr : t_bit_shift := (others => '1');
    signal s_gav_sr   : t_bit_shift := (others => '0');   -- s_gav_sr(k) = generated avid of the stage-(k+1) pixel

begin

    ---------------------------------------------------------------------------
    -- Block RAMs (collision-free: reads run a cell / six addresses away from the
    -- write) and ROMs
    ---------------------------------------------------------------------------
    p_lb : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_lb;

    -- chroma box-filter delay: written every clock with the K5 palette stage's U / V at rc + 6, read at rc,
    -- RAM register, fabric register = the value of 8 clocks before (never the write address)
    p_cring : process(clk)
    begin
        if rising_edge(clk) then
            cru(to_integer(rc + 6)) <= "000000" & std_logic_vector(kp_uo);
            crv(to_integer(rc + 6)) <= "000000" & std_logic_vector(kp_vo);
            r_cru <= cru(to_integer(rc));
            r_crv <= crv(to_integer(rc));
            s_csu8 <= unsigned(r_cru(9 downto 0));
            s_csv8 <= unsigned(r_crv(9 downto 0));
        end if;
    end process p_cring;

    p_ring : process(clk)
    begin
        if rising_edge(clk) then
            rc <= rc + 1;
        end if;
    end process p_ring;

    -- the per-line engine's constants: written in the zone, read on active lines (never the same clock)
    p_cram : process(clk)
    begin
        if rising_edge(clk) then
            r_crq <= cram(to_integer(s_cr_ra));
            if s_cr_we = '1' then cram(to_integer(s_cr_wa)) <= s_cr_wd; end if;
        end if;
    end process p_cram;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_ex_q  <= unsigned(C_CH_EXP2(to_integer(r_ex_a)));
            r_pal_q <= C_CH_PAL(to_integer(r_pal_a));
        end if;
    end process p_rom;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, per-field sequencer: shared glide, then 61 serial
    -- products (32-clock slots: operands pre-muxed at phase 31, load at 0, 16
    -- steps, result stored at 20 through one shared negation, LFO outputs taken
    -- at 21 from a registered copy, small preparation steps at 22..26)
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_k   : signed(11 downto 0);
        variable v_ph  : unsigned(4 downto 0);
        variable v_sl  : unsigned(6 downto 0);
        variable v_p   : unsigned(35 downto 0);
        variable v_s   : unsigned(35 downto 0);
        variable v_gn  : unsigned(12 downto 0);
        variable v_t   : signed(13 downto 0);
        variable v_ix  : integer range 0 to 7;
        variable v_dk  : signed(11 downto 0);
        variable v_kn  : unsigned(9 downto 0);
        variable v_ko  : signed(11 downto 0);
        variable v_c   : unsigned(13 downto 0);
        variable v_d   : signed(14 downto 0);
        variable v_ms  : unsigned(15 downto 0);
        variable v_wr  : signed(23 downto 0);
        variable v_st  : unsigned(14 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_ys  <= f_vstep_y(s_tid);
            s_xsr <= f_vstep_x(s_tid);
            s_oys <= f_oys(s_tid);

            -- vblank zone: no avid for 1024 clocks
            if data_in.avid = '1' then
                s_idle <= (others => '0');
            elsif s_idle /= 1023 then
                s_idle <= s_idle + 1;
            end if;
            if s_idle = 1023 then s_zone <= '1'; else s_zone <= '0'; end if;
            s_zone_d <= s_zone;
            s_zgo <= s_zone and not s_zone_d;
            if s_zone = '0' then
                s_zc <= (others => '0');
            elsif s_zc /= 4095 then
                s_zc <= s_zc + 1;
            end if;

            -- width: source avid pixels per line, max over the field
            s_avq <= data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;

            -- K5 x 10 (step = the top 4 bits), registered every clock, read in the per-field block
            s_k5p <= shift_left(resize(unsigned(registers_in(4)), 14), 3) + shift_left(resize(unsigned(registers_in(4)), 14), 1);
            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                s_wave <= registers_in(6)(0);
                s_dia  <= registers_in(6)(1);
                s_bnc  <= registers_in(6)(2);
                s_wide <= registers_in(6)(3);
                s_src  <= registers_in(6)(4);
                -- K5 Palette: ten steps (step = knob x 10 / 1024); a new step is taken only an eighth of a step
                -- (13 counts) inside it, the two ends excepted.  The label index the firmware loads at start
                -- (0 = Photo) reads as step 0.
                if s_k5p(13 downto 10) /= s_pali
                   and (s_k5p(9 downto 7) /= "000" or s_k5p(13 downto 10) = 0)
                   and (s_k5p(9 downto 7) /= "111" or s_k5p(13 downto 10) = 9) then
                    s_pali <= s_k5p(13 downto 10);
                end if;
                if s_pali = 1 then s_mono <= '1'; else s_mono <= '0'; end if;
                if s_pali >= 2 then s_kpon <= '1'; else s_kpon <= '0'; end if;
                s_xs   <= s_xsr;
                if s_xsr = 4 then s_oxs <= to_unsigned(204, 9); s_sd <= '1';
                elsif s_xsr = 3 then s_oxs <= to_unsigned(153, 9); s_sd <= '0';
                else s_oxs <= to_unsigned(102, 9); s_sd <= '0'; end if;
            end if;
            -- ribbon track line terms by (S7, format), and the zigzag half period
            if s_zone = '1' and s_zc = 4 then
                if s_xs = 4 then v_ix := 2; elsif s_xs = 3 then v_ix := 1; else v_ix := 0; end if;
                if s_wave = '1' then v_ix := v_ix + 4; end if;
                c_l1s <= signed(C_CH_L1S(v_ix)); c_l1d <= unsigned(C_CH_L1D(v_ix)(11 downto 0));
                c_l2s <= signed(C_CH_L2S(v_ix)); c_l2d <= unsigned(C_CH_L2D(v_ix)(11 downto 0));
                if s_wave = '1' then c_ph <= to_unsigned(480, 11); else c_ph <= to_unsigned(960, 11); end if;
            end if;

            -- shared glide (1/8 of the gap per field, +-2 deadband), four clocks per channel
            if s_zgo = '1' then
                z_gp <= "00"; z_gc <= "000"; z_grun <= '1';
            elsif z_grun = '1' then
                case z_gp is
                    when "00" =>
                        case to_integer(z_gc) is
                            when 0      => s_gm <= s_g1; s_gr <= unsigned(registers_in(0));
                            when 1      => s_gm <= s_g2; s_gr <= unsigned(registers_in(1));
                            when 2      => s_gm <= s_g3; s_gr <= unsigned(registers_in(2));
                            when 3      =>                                  -- S10 Rings: Photo 512 / Wide 800
                                s_gm <= s_g4;
                                if s_wide = '1' then s_gr <= to_unsigned(800, 10); else s_gr <= to_unsigned(512, 10); end if;
                            when 4      => s_gm <= s_g5; s_gr <= unsigned(registers_in(3));   -- K4 Motion
                            when 5      => s_gm <= s_g6; s_gr <= unsigned(registers_in(5));
                            when others => s_gm <= s_gp; s_gr <= unsigned(registers_in(7));
                        end case;
                        z_gp <= "11";
                    when "11" =>
                        s_gd <= signed(resize(s_gr & "000", 15)) - signed(resize(s_gm, 15));
                        z_gp <= "01";
                    when "01" =>
                        if s_gd > 16 or s_gd < -16 then
                            s_gd <= shift_right(s_gd, 3);
                        else
                            s_gd <= (others => '0');
                        end if;
                        z_gp <= "10";
                    when others =>
                        v_gn := unsigned(signed(s_gm) + s_gd(12 downto 0));
                        case to_integer(z_gc) is
                            when 0      => s_g1 <= v_gn;
                            when 1      => s_g2 <= v_gn;
                            when 2      => s_g3 <= v_gn;
                            when 3      => s_g4 <= v_gn;
                            when 4      => s_g5 <= v_gn;
                            when 5      => s_g6 <= v_gn;
                            when others => s_gp <= v_gn;
                        end case;
                        z_gp <= "00";
                        if z_gc = 6 then z_grun <= '0'; end if;
                        z_gc <= z_gc + 1;
                end case;
            end if;

            v_ph := s_zc(4 downto 0);
            v_sl := s_zc(11 downto 5);
            z_mx <= f_exs(r_ex_q, z_esh);

            -- slot j: z_sel = j decoded at phase 30 of period j + 1, operands pre-muxed at 31 (p_mul), product in
            -- period j + 2
            z_pre <= '0';
            if s_zone = '1' and v_ph = 30 and v_sl >= 1 and v_sl <= 61 then
                z_sel <= resize(v_sl - 1, 6); z_pre <= '1';
            end if;

            v_p := f_acc;
            if z_sgn = '1' then v_s := (not f_acc) + 1; else v_s := f_acc; end if;
            z_vs <= v_s(28 downto 18);
            s_cr_we <= '0';
            if s_zone = '1' and v_sl >= 2 and v_sl <= 62 then
                -- products (phase 20 of period z_sel + 2), through the shared negation
                if v_ph = 20 then
                    case to_integer(z_sel) is
                        when 0 | 3 | 12 | 15 | 27 | 32 | 38 | 41 | 46 | 53 => z_ph <= v_p(15 downto 0);
                        when 1 | 4 | 13 | 16 | 28 | 33 | 39 | 42 | 47 | 54 =>
                            if v_p(35 downto 28) /= 0 then z_r <= to_unsigned(32767, 20);
                            else z_r <= resize(v_p(28 downto 13), 20); end if;
                        when 2  => c_off8 <= signed(v_s(28 downto 25));
                        when 6  => c_g0   <= signed(v_s(27 downto 0));
                        when 7  => c_al   <= signed(v_s(27 downto 12));
                        when 8  => s_cr_we <= '1'; s_cr_wa <= to_unsigned(9, 4);  s_cr_wd <= std_logic_vector(v_p(27 downto 12));
                        when 9  => s_cr_we <= '1'; s_cr_wa <= to_unsigned(8, 4);  s_cr_wd <= std_logic_vector(v_p(27 downto 12));
                        when 10 => s_cr_we <= '1'; s_cr_wa <= to_unsigned(10, 4); s_cr_wd <= std_logic_vector(v_p(27 downto 12));
                        when 11 => c_kd   <= to_signed(C_CH_TOP, 14) - signed(resize(v_p(24 downto 12), 14));
                        when 18 | 57 => z_r <= v_p(19 downto 0);
                        when 19 =>
                            if s_wave = '1' then z_kmd1 <= v_p(29 downto 18) & '0'; else z_kmd1 <= '0' & v_p(29 downto 18); end if;
                        when 20 =>
                            if s_wave = '1' then z_kmd2 <= v_p(29 downto 18) & '0'; else z_kmd2 <= '0' & v_p(29 downto 18); end if;
                        when 21 => c_ms1  <= v_p(15 downto 0);
                        when 22 => c_ms2  <= v_p(15 downto 0);
                        when 23 | 24 =>                  -- wrap = ms - kmd x half period (one shared subtractor)
                            if z_sel(0) = '1' then v_ms := c_ms1; else v_ms := c_ms2; end if;
                            v_wr := signed(resize(v_ms, 24)) - signed(v_p(23 downto 0));
                            if z_sel(0) = '1' then c_wr1 <= v_wr; else c_wr2 <= v_wr; end if;
                        when 25 => c_z01  <= signed(v_s(23 downto 0));
                        when 26 => c_z02  <= signed(v_s(23 downto 0));
                        when 30 =>                       -- ne = -0.852 e4: look up 2^(ne/256) (1/R)
                            r_ex_a <= v_s(15 downto 8); z_esh <= signed(v_s(18 downto 16));
                        when 31 => z_ri   <= v_p(24 downto 12);
                        when 36 => z_ri   <= resize(v_p(22 downto 12), 13);
                        when 44 => z_ri   <= resize(v_p(23 downto 12), 13);
                        when 35 => c_xa0  <= signed(v_s(25 downto 0));
                        when 37 => c_xc0  <= signed(v_s(23 downto 0));
                        when 45 => c_xl0  <= signed(v_s(23 downto 0));
                        when 49 => s_cr_we <= '1'; s_cr_wa <= to_unsigned(3, 4); s_cr_wd <= std_logic_vector(v_p(27 downto 12));
                        when 50 => s_cr_we <= '1'; s_cr_wa <= to_unsigned(4, 4); s_cr_wd <= std_logic_vector(v_p(27 downto 12));
                        when 51 => s_cr_we <= '1'; s_cr_wa <= to_unsigned(5, 4); s_cr_wd <= std_logic_vector(v_p(27 downto 12));
                        when 52 => s_cr_we <= '1'; s_cr_wa <= to_unsigned(6, 4); s_cr_wd <= std_logic_vector(v_p(27 downto 12));
                        when 56 => z_qa   <= v_p(9 downto 0); z_qn <= z_sgn;
                        when 58 =>
                            v_t := to_signed(1535, 14) + shift_left(resize(f_flip(z_ke), 14), 2) + signed(resize(v_p(21 downto 10), 14));
                            c_h <= unsigned(v_t(12 downto 0));
                        when 59 => c_k6   <= v_p(19 downto 14);
                        when 60 =>
                            if v_p(35 downto 32) /= 0 then c_mean <= (others => '1');
                            else c_mean <= v_p(31 downto 24); end if;
                        when others => null;
                    end case;
                end if;
                -- LFO outputs (phase 21, from the registered v_s(28 downto 18))
                if v_ph = 21 then
                    case to_integer(z_sel) is
                        when 5  =>                       -- band slide: inner = sl - IN0 - 5.625 d2
                            z_tv <= resize(signed(z_vs(10 downto 1)), 14) - to_signed(C_CH_IN0, 14) - z_t5;
                        when 14 =>                       -- track run: p = x0 - xb - tr (+ 2 periods)
                            if s_sd = '1' then v_t := to_signed(480 + 3840 - C_CH_XB, 14);
                            else v_t := to_signed(3840 - C_CH_XB, 14); end if;
                            v_t := v_t - resize(signed(z_vs(10 downto 0)), 14);
                            z_p <= unsigned(v_t(12 downto 0));
                        when 17 | 29 | 55 =>             -- K3 / K4 / P12 + LFO, clamped (one shared unit)
                            if z_sel = 17 then v_kn := s_g3(12 downto 3); v_ko := resize(signed(z_vs(10 downto 2)), 12);
                            elsif z_sel = 29 then v_kn := s_g4(12 downto 3); v_ko := resize(signed(z_vs(10 downto 3)), 12);
                            else v_kn := s_gp(12 downto 3); v_ko := resize(signed(z_vs(10 downto 3)), 12); end if;
                            v_k := signed(resize(v_kn, 12)) + v_ko;
                            z_ke <= f_clamp10(v_k);
                        when 34 =>                       -- ring centre wander: x0 - XR - wx
                            if s_sd = '1' then v_k := to_signed(240 - C_CH_XR, 12); else v_k := to_signed(-C_CH_XR, 12); end if;
                            z_sv <= v_k - resize(signed(z_vs(10 downto 2)), 12);
                        when 43 =>                       -- lens drift: x0 - LX - lx
                            if s_sd = '1' then v_k := to_signed(240 - C_CH_LX, 12); else v_k := to_signed(-C_CH_LX, 12); end if;
                            z_sv <= v_k - resize(signed(z_vs(10 downto 2)), 12);
                        when 40 => c_cy  <= to_signed(C_CH_CY, 12) + resize(signed(z_vs(10 downto 3)), 12);
                        when 48 => c_cly <= to_signed(C_CH_LY, 12) + resize(signed(z_vs(10 downto 3)), 12);
                        when others => null;
                    end case;
                end if;

                -- preparation steps (phases 22..26 of period z_sel + 2, for the slots that follow)
                case to_integer(z_sel) is
                    when 0 =>                        -- K1: g = 2^((k1 - 512) / 256); K2: tilt deadband, 5.625 d2
                        case to_integer(v_ph) is
                            when 22 =>
                                r_ex_a <= s_g1(10 downto 3);
                                z_esh <= (2 => not s_g1(12), 1 => not s_g1(12), 0 => s_g1(11));
                                v_dk := resize(f_flip(s_g2(12 downto 3)), 12);
                                if v_dk > 8 then z_d2 <= v_dk - 8;
                                elsif v_dk < -8 then z_d2 <= v_dk + 8;
                                else z_d2 <= (others => '0'); end if;
                            when 23 =>
                                z_t5 <= shift_left(resize(z_d2, 14), 2) + resize(z_d2, 14)
                                        + resize(shift_right(z_d2, 1), 14) + resize(shift_right(z_d2, 3), 14);
                            when 25 => z_g <= z_mx;
                            when others => null;
                        end case;
                    when 14 =>                       -- track phase mod the period (one shared compare-subtract),
                        if v_ph >= 22 and v_ph <= 25 then    -- direction, distance to the next bend
                            case to_integer(v_ph) is
                                when 22 => v_c := to_unsigned(3840, 14);
                                when 23 => v_c := to_unsigned(1920, 14);
                                when 24 =>
                                    if s_wave = '1' then v_c := to_unsigned(960, 14); else v_c := to_unsigned(8191, 14); end if;
                                when others => v_c := resize(c_ph, 14);
                            end case;
                            v_d := signed(resize(z_p, 15)) - signed(resize(v_c, 15));
                            if v_d(14) = '0' then z_p <= unsigned(v_d(12 downto 0)); end if;
                            if v_ph = 25 then c_dir0 <= v_d(14); end if;
                        elsif v_ph = 26 then
                            c_dist0 <= c_ph - resize(z_p, 11);
                        end if;
                    when 30 =>                       -- 1/R; then 1/R^2 (ellipse) or 1/R (diamond)
                        case to_integer(v_ph) is
                            when 23 =>
                                z_ir <= z_mx;
                                r_ex_a <= v_s(14 downto 8) & '0'; z_esh <= signed(v_s(17 downto 15));
                            when 26 =>
                                if s_dia = '1' then z_rr <= z_ir; else z_rr <= z_mx; end if;
                            when others => null;
                        end case;
                    when 31 | 36 | 44 =>             -- x steps: (1/R x const) x xs / 2 (one shared unit)
                        if v_ph = 22 then
                            if s_xs = 4 then v_st := resize(shift_left(z_ri, 1), 15);
                            elsif s_xs = 3 then v_st := resize(z_ri, 15) + resize(shift_right(z_ri, 1), 15);
                            else v_st := resize(z_ri, 15); end if;
                            if z_sel = 31 then c_xas <= v_st;
                            elsif z_sel = 36 then c_xcs <= v_st(11 downto 0);
                            else c_xls <= v_st(12 downto 0); end if;
                        end if;
                    when others => null;
                end case;
            end if;

            -- camera field sum reset (p_src), LFO field count: after the mean slot took the sum
            if s_zone = '1' and s_zc = 2040 then s_fc <= s_fc + 1; end if;

            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            s_field_sr(0) <= data_in.field_n; s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_field_sr(i) <= s_field_sr(i - 1); s_gav_sr(i) <= s_gav_sr(i - 1);
            end loop;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- The shared serial multiplier: operands pre-muxed (sequencer slot j at phase
    -- 31, loaded at 0, steps at 1..16; per-line slot at its phase 2, loaded at 3,
    -- steps at 4..19); |z_fb| loads the shift register, its sign joins z_neg
    ---------------------------------------------------------------------------
    p_mul : process(clk)
        variable v_hi : unsigned(20 downto 0);
        variable v_ab : signed(16 downto 0);
        variable v_ph : unsigned(4 downto 0);
        variable v_sl : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            if z_pre = '1' then
                z_neg <= '0';
                case to_integer(z_sel) is
                    -- LFOs: phase = fc * inc (the figure-8 y's at twice the increment), parabola, depth x K5 (x 8)
                    when 0  => z_fa <= resize(s_fc, 20); z_fb <= to_signed(27, 17);
                    when 3  => z_fa <= resize(s_fc, 20); z_fb <= to_signed(37, 17);
                    when 12 => z_fa <= resize(s_fc, 20); z_fb <= to_signed(44, 17);
                    when 15 => z_fa <= resize(s_fc, 20); z_fb <= to_signed(57, 17);
                    when 27 => z_fa <= resize(s_fc, 20); z_fb <= to_signed(78, 17);
                    when 32 => z_fa <= resize(s_fc, 20); z_fb <= to_signed(98, 17);
                    when 38 => z_fa <= resize(s_fc, 20); z_fb <= to_signed(196, 17);
                    when 41 => z_fa <= resize(s_fc, 20); z_fb <= to_signed(105, 17);
                    when 46 => z_fa <= resize(s_fc, 20); z_fb <= to_signed(210, 17);
                    when 53 => z_fa <= resize(s_fc, 20); z_fb <= to_signed(64, 17);
                    when 1 | 4 | 13 | 16 | 28 | 33 | 39 | 42 | 47 | 54 =>
                        z_fa <= resize(z_ph(14 downto 0), 20);
                        z_fb <= to_signed(32768, 17) - signed(resize(z_ph(14 downto 0), 17));
                    when 2 | 5 | 14 | 17 | 29 | 34 | 40 | 43 | 48 | 55 =>
                        z_fa <= z_r; z_fb <= signed(resize(s_g5(12 downto 3) & "000", 17));
                        z_neg <= z_ph(15);
                    -- diagonal: g x inner, g x (da + tilt), g x db, g x dc, g x dd, g x 7.2
                    when 6  => z_fa <= resize(z_g, 20); z_fb <= resize(z_tv, 17);
                    when 7  =>
                        z_fa <= resize(z_g, 20);
                        z_fb <= to_signed(C_CH_TA0, 17) + shift_left(resize(z_d2, 17), 3) + shift_left(resize(z_d2, 17), 2);
                    when 8  => z_fa <= resize(z_g, 20); z_fb <= to_signed(C_CH_GB, 17);
                    when 9  => z_fa <= resize(z_g, 20); z_fb <= to_signed(C_CH_GC, 17);
                    when 10 => z_fa <= resize(z_g, 20); z_fb <= to_signed(C_CH_BE, 17);
                    when 11 => z_fa <= resize(z_g, 20); z_fb <= to_signed(C_CH_KDG, 17);
                    -- zigzag: k3e^2, gains, x steps, wraps, start values
                    when 18 => z_fa <= resize(z_ke, 20); z_fb <= signed(resize(z_ke, 17));
                    when 19 => z_fa <= z_r; z_fb <= to_signed(C_CH_KA1, 17);
                    when 20 => z_fa <= z_r; z_fb <= to_signed(C_CH_KA2, 17);
                    when 21 => z_fa <= resize(z_kmd1, 20); z_fb <= signed(resize(s_xs, 17));
                    when 22 => z_fa <= resize(z_kmd2, 20); z_fb <= signed(resize(s_xs, 17));
                    when 23 => z_fa <= resize(z_kmd1, 20); z_fb <= signed(resize(c_ph, 17));
                    when 24 => z_fa <= resize(z_kmd2, 20); z_fb <= signed(resize(c_ph, 17));
                    when 25 => z_fa <= resize(z_kmd1, 20);
                               z_fb <= signed(resize(z_p, 17)) - signed(resize(shift_right(c_ph, 1), 17));
                    when 26 => z_fa <= resize(z_kmd2, 20);
                               z_fb <= signed(resize(z_p, 17)) - signed(resize(shift_right(c_ph, 1), 17));
                    -- rings: -218 e4 (exponent), 1/R x constants, x start values, 1/R^2 (or 1/R) x curvatures
                    when 30 => z_fa <= to_unsigned(218, 20); z_fb <= resize(f_flip(z_ke), 17); z_neg <= '1';
                    when 31 => z_fa <= resize(z_ir, 20); z_fb <= to_signed(C_CH_IRA, 17);
                    when 36 => z_fa <= resize(z_ir, 20); z_fb <= to_signed(C_CH_IRC, 17);
                    when 44 => z_fa <= resize(z_ir, 20); z_fb <= to_signed(C_CH_IRL, 17);
                    when 35 | 37 | 45 => z_fa <= resize(z_ri, 20); z_fb <= resize(z_sv, 17);
                    when 49 => z_fa <= resize(z_rr, 20); z_fb <= to_signed(C_CH_KQ1, 17);
                    when 50 => z_fa <= resize(z_rr, 20); z_fb <= to_signed(C_CH_KQ2, 17);
                    when 51 => z_fa <= resize(z_rr, 20); z_fb <= to_signed(C_CH_KC, 17);
                    when 52 =>
                        z_fa <= resize(z_rr, 20);
                        if s_dia = '1' then z_fb <= to_signed(C_CH_KLD, 17); else z_fb <= to_signed(C_CH_KLE, 17); end if;
                    -- cliff: |q|, q^2, (4 or 11) q^2
                    when 56 => z_fa <= to_unsigned(1, 20); z_fb <= resize(f_flip(z_ke), 17);
                    when 57 => z_fa <= resize(z_qa, 20); z_fb <= signed(resize(z_qa, 17));
                    when 58 =>
                        z_fa <= z_r;
                        if z_qn = '1' then z_fb <= to_signed(4, 17); else z_fb <= to_signed(11, 17); end if;
                    when 59 => z_fa <= resize(s_g6(12 downto 3), 20); z_fb <= signed(resize(s_g6(12 downto 3), 17));
                    when others => z_fa <= s_sum(25 downto 6); z_fb <= signed(resize(f_rc(s_tid), 17));
                end case;
            elsif pl_pre = '1' then
                z_neg <= '0';
                case to_integer(pl_slot) is
                    when 1         => z_fa <= resize(pl_awr, 20); z_fb <= signed(resize(pl_awr, 17));
                    when 2         => z_fa <= resize(pl_awl, 20); z_fb <= signed(resize(pl_awl, 17));
                    when 3 | 4 | 5 => z_fa <= resize(p_aw, 20); z_fb <= signed(resize(unsigned(r_crq), 17));
                    when 6         => z_fa <= resize(p_al, 20); z_fb <= signed(resize(unsigned(r_crq), 17));
                    when 7         => z_fa <= resize(pl_y, 20); z_fb <= signed(resize(pl_y, 17));
                    when 8         => z_fa <= resize(p_y2, 20); z_fb <= signed(resize(unsigned(r_crq), 17));
                    when 9 | 10    => z_fa <= resize(pl_y, 20); z_fb <= signed(resize(unsigned(r_crq), 17));
                    when others    => z_fa <= resize(pl_y, 20); z_fb <= to_signed(C_CH_KR, 17);
                end case;
            end if;
            z_ld <= z_pre;
            v_ph := s_zc(4 downto 0);
            v_sl := s_zc(11 downto 5);
            if z_ld = '1' or pl_ld = '1' then
                f_acc <= (others => '0');
                v_ab := f_abs(z_fb);
                f_a <= z_fa; f_b <= unsigned(v_ab(15 downto 0)); z_sgn <= z_neg xor z_fb(16);
            elsif (s_zone = '1' and v_sl <= 62 and v_ph >= 1 and v_ph <= 16) or
                  (pl_run = '1' and pl_ph >= 4 and pl_ph <= 19) then
                if f_b(0) = '1' then v_hi := ('0' & f_acc(35 downto 16)) + ('0' & f_a);
                else v_hi := '0' & f_acc(35 downto 16); end if;
                f_acc <= v_hi & f_acc(15 downto 1);
                f_b <= '0' & f_b(15 downto 1);
            end if;
        end if;
    end process p_mul;

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start 3/4 clocks after the source's avid
    -- rise, field-latched width)
    ---------------------------------------------------------------------------
    p_gavid : process(clk)
    begin
        if rising_edge(clk) then
            g_hsq <= data_in.hsync_n;
            g_hsr <= g_hsq and not data_in.hsync_n;
            g_avq <= data_in.avid;
            g_avr <= data_in.avid and not g_avq;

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

            if g_start = '1' then
                g_avid <= '1';
                g_cnt  <= to_unsigned(1, 12);
            elsif g_avid = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = s_w or g_hsr = '1' then
                    g_avid <= '0';
                end if;
            end if;
        end if;
    end process p_gavid;
    g_start <= '1' when (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') else '0';

    ---------------------------------------------------------------------------
    -- Source side: oscillator (2-D triangle lattice, drifting) or camera luma
    -- ((Y >> 2) - 16), 8-pixel cell sums, one vertical one-pole state per cell
    -- (1/8 per line, in the cell store; the first line of a field loads it),
    -- one horizontal one-pole (1/8 per pixel), minus the last field's mean,
    -- x K6^2 / 8 (Osc / 4), rounded to levels: the camera term
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_d : signed(17 downto 0);
        variable v_e : signed(18 downto 0);
        variable v_dl : signed(9 downto 0);
        variable v_a : unsigned(7 downto 0);
        variable v_q : unsigned(13 downto 0);
        variable v_c : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            if data_in.avid = '1' then
                s_ox <= s_ox + s_oxs;
            elsif s_avq = '1' then
                s_ox <= shift_left(resize(s_ot, 16), 7);
                s_oy <= s_oy + s_oys;
            end if;
            if s_zone = '1' then s_oy <= shift_left(resize(s_ot, 16), 6) + shift_left(resize(s_ot, 16), 5); end if;
            if s_zgo = '1' then s_ot <= s_ot + 1; end if;
            v_s := resize(f_tri7(s_ox(15 downto 8)), 8) + resize(f_tri7(s_oy(15 downto 8)), 8);
            s_osum <= v_s - shift_right(v_s, 3);

            -- 1: sample
            if s_src = '1' then
                s_lin <= s_osum;
            else
                v_l := unsigned(data_in.y(9 downto 2));
                if v_l > 16 then s_lin <= v_l - 16; else s_lin <= (others => '0'); end if;
            end if;
            s_lav   <= data_in.avid;
            s_lc    <= s_wcol(2 downto 0);
            s_lcell <= s_wcol(10 downto 3);
            if data_in.avid = '1' then
                s_wcol  <= s_wcol + 1;
                s_lb_ra <= s_wcol(10 downto 3);
            else
                s_wcol  <= (others => '0');
                s_lb_ra <= (others => '0');
            end if;
            if s_zone = '1' then s_first <= '1';
            elsif s_avq = '1' and data_in.avid = '0' then s_first <= '0'; end if;
            -- 2: sum eight; at the eighth, the cell's state (read 2 clocks before; the write is 2 clocks later)
            s_f1 <= '0';
            if s_lav = '1' then
                if s_lc = 0 then s_acc <= resize(s_lin, 11); else s_acc <= s_acc + s_lin; end if;
                if s_lc = 7 then
                    s_sum8  <= s_acc + s_lin;
                    s_oldv  <= unsigned(s_lb_q(13 downto 0));
                    s_fcell <= s_lcell;
                    s_ffirst <= s_first;
                    s_f1    <= '1';
                end if;
            end if;
            -- 3: V += (sum * 8 - V) / 8 (loaded on a field's first line)
            if s_ffirst = '1' then
                s_newv <= s_sum8 & "000";
            else
                v_d := signed(resize(s_sum8 & "000", 18)) - signed(resize(s_oldv, 18));
                v_d := signed(resize(s_oldv, 18)) + shift_right(v_d, 3);
                s_newv <= unsigned(v_d(13 downto 0));
            end if;
            s_wcell <= s_fcell;
            s_f2    <= s_f1;
            -- 4: write; field sum of the luma (V >> 6 = the cell mean)
            s_lb_we <= s_f2;
            s_lb_wa <= s_wcell;
            s_lb_wd <= "000000000000000000" & std_logic_vector(s_newv);
            if s_zone = '1' and s_zc = 2040 then          -- after the mean slot read it (zc 1983)
                s_sum <= (others => '0');
            elsif s_f2 = '1' then
                s_sum <= s_sum + s_newv(13 downto 6);
            end if;

            -- pixel side: the cell stream (the line above's states), slewed across
            s_lvv <= unsigned(s_lb_q(13 downto 0));
            v_e   := signed(resize(s_lvv & "000", 19)) - signed(resize(s_hh, 19));
            v_e   := signed(resize(s_hh, 19)) + shift_right(v_e, 3);
            s_hh  <= unsigned(v_e(16 downto 0));
            -- camera term: +-(|L - mean| * k6) >> 3 (Osc >> 2) in Q8 levels, rounded to EIGHTHS of a level (mod 128):
            -- it crossfades through the palette like the palette LFO, so a weak (low K6) term still shows
            s_dl <= signed(resize(s_hh(16 downto 9), 10)) - signed(resize(c_mean, 10));
            v_dl := f_abs(s_dl);
            v_a  := unsigned(v_dl(7 downto 0));
            s_sa <= v_a(3 downto 0) * c_k6;
            s_sb <= v_a(7 downto 4) * c_k6;
            s_sn <= s_dl(9);
            v_q  := resize(s_sa, 14) + shift_left(resize(s_sb, 14), 4);
            if s_src = '1' then v_c := signed(resize(v_q(13 downto 2), 13));
            else v_c := signed(resize(v_q(13 downto 3), 13)); end if;
            if s_sn = '1' then s_cq <= f_neg(v_c); else s_cq <= v_c; end if;
            v_c := s_cq + 16;
            s_cam <= unsigned(v_c(11 downto 5));
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- Per-line engine: 13 slots of 24 clocks on the shared multiplier compute the
    -- NEXT line's terms (started in the zone for line 0, and at each line start);
    -- the line registers take them at the line start
    ---------------------------------------------------------------------------
    p_pl : process(clk)
        variable v_p  : unsigned(35 downto 0);
        variable v_t  : signed(27 downto 0);
        variable v_c, v_w : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            if s_zone = '1' and s_zc = 2060 then
                e_yn <= (others => '0');
            elsif g_start = '1' then
                e_yn <= e_yn + s_ys;
            end if;
            if (s_zone = '1' and s_zc = 2062) or g_start = '1' then pl_go <= '1'; else pl_go <= '0'; end if;

            if pl_go = '1' then
                pl_run <= '1'; pl_slot <= (others => '0'); pl_ph <= (others => '0');
                pl_y <= e_yn(18 downto 8);
            elsif pl_run = '1' then
                if pl_ph = 23 then
                    pl_ph <= (others => '0');
                    if pl_slot = 12 then pl_run <= '0'; end if;
                    pl_slot <= pl_slot + 1;
                else
                    pl_ph <= pl_ph + 1;
                end if;
            end if;
            s_cr_ra <= pl_slot;                                   -- the slot's constant, valid from phase 2
            if pl_run = '1' and pl_ph = 1 then pl_pre <= '1'; else pl_pre <= '0'; end if;
            pl_ld <= pl_pre;

            -- slot 0: set-up; slots 1..11: results at phase 20; slot 12: the diagonal's line start / step
            if pl_run = '1' then
                v_p := f_acc;
                if pl_slot = 0 then
                    -- |y - ring centre y| at phase 1, |y - lens centre y| at phase 2 (one shared unit)
                    if pl_ph(0) = '1' then v_c := c_cy; else v_c := c_cly; end if;
                    v_w := signed(resize(pl_y, 12)) - v_c;
                    v_w := f_abs(v_w);
                    if pl_ph = 1 then pl_awr <= unsigned(v_w(10 downto 0)); end if;
                    if pl_ph = 2 then pl_awl <= unsigned(v_w(10 downto 0)); end if;
                elsif pl_slot = 12 then
                    case to_integer(pl_ph) is
                        when 0 => p_s1 <= c_g0 + signed(resize(p_tgb, 28));
                        when 1 =>
                            p_s1 <= p_s1 - signed(resize(p_tgc, 28));
                            if s_xs = 4 then p_sdt <= shift_left(resize(p_slope, 20), 2);
                            else p_sdt <= shift_left(resize(p_slope, 20), 1); end if;
                        when 2 =>
                            if s_sd = '1' then
                                v_t := shift_left(resize(p_slope, 28), 9) - shift_left(resize(p_slope, 28), 5);
                            else
                                v_t := (others => '0');
                            end if;
                            r_ss <= p_s1 + v_t;
                            if s_xs = 3 then r_sd <= p_sdt + resize(p_slope, 20);
                            else r_sd <= p_sdt; end if;
                        when others => null;
                    end case;
                elsif pl_ph = 20 then
                    case to_integer(pl_slot) is
                        when 1 =>
                            if s_dia = '1' then p_aw <= resize(shift_left(resize(pl_awr, 16), 4), 16);   -- 16 |w| (crosses w^2/32 at |w| 512)
                            else p_aw <= v_p(20 downto 5); end if;
                        when 2 =>
                            if s_dia = '1' then p_al <= resize(shift_left(resize(pl_awl, 16), 3), 16);
                            else p_al <= v_p(20 downto 5); end if;
                        when 3 => r_al1 <= to_signed(C_CH_X10, 18) - signed(resize(v_p(30 downto 14), 18));
                        when 4 => r_al2 <= to_signed(C_CH_X20, 18) - signed(resize(v_p(30 downto 14), 18));
                        when 5 => r_wc  <= v_p(30 downto 14) + to_unsigned(C_CH_CX - 256, 17);
                        when 6 =>
                            if v_p(31 downto 20) /= 0 then r_wl <= to_unsigned(256, 9);
                            else r_wl <= v_p(20 downto 12); end if;
                        when 7 => p_y2  <= v_p(20 downto 5);
                        when 8 => p_tgc <= v_p(27 downto 4);
                        when 9 => p_tgb <= v_p(25 downto 0);
                        when 10 => p_slope <= resize(c_al, 17) + signed(resize(v_p(23 downto 12), 17));
                        when others => r_yr <= v_p(25 downto 11);
                    end case;
                end if;
            end if;

            -- line registers
            if g_start = '1' then
                l_al1 <= r_al1; l_al2 <= r_al2; l_wc <= r_wc; l_wl <= r_wl; l_yr <= r_yr; l_sd <= r_sd;
            end if;
        end if;
    end process p_pl;

    ---------------------------------------------------------------------------
    -- Per-pixel accumulators (loaded at the line start = pixel 0, stepped on
    -- the generated avid): diagonal, ribbon track lines, zigzags (exact, with the
    -- bend counter), fall / crescent / lens x terms
    ---------------------------------------------------------------------------
    p_acc : process(clk)
        variable v_d : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            if g_start = '1' then
                a_s <= r_ss; a_l1 <= c_l1s; a_l2 <= c_l2s;
                a_z1 <= c_z01; a_z2 <= c_z02; a_dist <= c_dist0; a_dir <= c_dir0;
                a_xa <= c_xa0; a_xc <= c_xc0; a_xl <= c_xl0;
            elsif g_avid = '1' then
                a_s  <= a_s + resize(l_sd, 28);
                a_l1 <= a_l1 + signed(resize(c_l1d, 24));
                a_l2 <= a_l2 + signed(resize(c_l2d, 24));
                v_d := signed(resize(a_dist, 12)) - signed(resize(s_xs, 12));
                if v_d(11) = '1' then
                    a_dist <= unsigned(v_d(10 downto 0)) + c_ph;
                    a_dir  <= not a_dir;
                    a_z1 <= a_z1 + c_wr1;
                    a_z2 <= a_z2 + c_wr2;
                else
                    a_dist <= unsigned(v_d(10 downto 0));
                    a_z1 <= a_z1 + signed(resize(c_ms1, 24));
                    a_z2 <= a_z2 + signed(resize(c_ms2, 24));
                end if;
                a_xa <= a_xa + signed(resize(c_xas, 26));
                a_xc <= a_xc + signed(resize(c_xcs, 24));
                a_xl <= a_xl + signed(resize(c_xls, 24));
            end if;
        end if;
    end process p_acc;

    ---------------------------------------------------------------------------
    -- Pixel path (stage 0 = the accumulators)
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_sa : signed(27 downto 0);
        variable v_x  : signed(23 downto 0);
        variable v_l  : unsigned(15 downto 0);
        variable v_m  : signed(16 downto 0);
        variable v_u1, v_u2 : unsigned(4 downto 0);
        variable v_f  : unsigned(6 downto 0);
        variable v_cf : signed(11 downto 0);
        variable v_z  : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            -- 1: |sigma| (one's complement), ribbon distances v = yr - L +- Z (-Z - 1 on the falling legs), fall
            --    distances, crescent term, lens x
            v_sa := a_s xor (27 downto 0 => a_s(27));
            p1_sa <= unsigned(v_sa(26 downto 12));
            p1_sn <= a_s(27);
            v_z := a_z1(23 downto 8) xor (15 downto 0 => a_dir);
            p1_v1 <= signed(resize(l_yr, 19)) - resize(a_l1(23 downto 8), 19) + resize(v_z, 19);
            v_z := a_z2(23 downto 8) xor (15 downto 0 => a_dir);
            p1_v2 <= signed(resize(l_yr, 19)) - resize(a_l2(23 downto 8), 19) + resize(v_z, 19);
            p1_a1 <= resize(l_al1, 19) - resize(a_xa(25 downto 8), 19);
            p1_a2 <= resize(l_al2, 19) - resize(a_xa(25 downto 8), 19);
            p1_uc <= signed(resize(l_wc, 19)) - resize(a_xc(23 downto 8), 19);
            if a_xc(23 downto 8) < to_signed(C_CH_CG, 16) then p1_gate <= '1'; else p1_gate <= '0'; end if;
            v_x := a_xl xor (23 downto 0 => a_xl(23));
            v_l := unsigned(v_x(23 downto 8));
            if v_l > 256 then p1_lx <= to_unsigned(256, 9); else p1_lx <= v_l(8 downto 0); end if;
            -- 2: fold gain 35/32; unit distances q = min(v, a); crescent level; lens test
            if p1_sn = '1' then
                p2_d1 <= resize(p1_sa, 16) + resize(shift_right(p1_sa, 4), 16) + resize(shift_right(p1_sa, 5), 16);
            else
                p2_d1 <= resize(p1_sa, 16);
            end if;
            if p1_v1 < p1_a1 then p2_q1 <= p1_v1; else p2_q1 <= p1_a1; end if;
            if p1_v2 < p1_a2 then p2_q2 <= p1_v2; else p2_q2 <= p1_a2; end if;
            p2_cf <= p1_uc(18 downto 8);
            p2_gate <= p1_gate;
            if resize(p1_lx, 10) + resize(l_wl, 10) < 256 then p2_ql <= '1'; else p2_ql <= '0'; end if;
            -- 3: diagonal + Kd, |q| (one's complement), the crescent's depth limit
            p3_t <= signed(resize(p2_d1, 17)) + resize(c_kd, 17);
            p3_aq1 <= unsigned(p2_q1 xor (18 downto 0 => p2_q1(18)));
            p3_aq2 <= unsigned(p2_q2 xor (18 downto 0 => p2_q2(18)));
            if p2_q2(18) = '1' then p3_c2 <= (others => '0'); else p3_c2 <= unsigned(p2_q2(18 downto 9)); end if;
            p3_cf <= p2_cf; p3_gate <= p2_gate; p3_ql <= p2_ql;
            -- 4: diagonal level (clipped at the disc); tents h - |q|; crescents
            if p3_t > to_signed(C_CH_TOP, 17) then
                v_m := to_signed(C_CH_TOP, 17);
            else
                v_m := p3_t;
            end if;
            p4_qd <= unsigned(v_m(11 downto 8));
            p4_e1 <= signed(resize(c_h, 20)) - signed(resize(p3_aq1, 20));
            p4_e2 <= signed(resize(c_h, 20)) - signed(resize(p3_aq2, 20));
            if p3_gate = '1' then
                v_cf := resize(p3_cf, 12);
                if v_cf < signed(resize(p3_c2, 12)) then p4_qc <= unsigned(v_cf(3 downto 0));
                else p4_qc <= p3_c2(3 downto 0); end if;
            else
                p4_qc <= (others => '0');
            end if;
            p4_ql <= p3_ql;
            -- 5: u = max(u1, u2); the other terms + the camera
            if p4_e1(19) = '1' then v_u1 := (others => '0'); else v_u1 := unsigned(p4_e1(12 downto 8)); end if;
            if p4_e2(19) = '1' then v_u2 := (others => '0'); else v_u2 := unsigned(p4_e2(12 downto 8)); end if;
            if v_u1 > v_u2 then p5_u <= v_u1; else p5_u <= v_u2; end if;
            if p4_ql = '1' then
                p5_s <= p4_qd + p4_qc + 1;
            else
                p5_s <= p4_qd + p4_qc;
            end if;
            p5_co <= s_cam + unsigned(resize(c_off8, 7));
            -- 6: level (mod 16)
            p6_l <= p5_u(3 downto 0) + p5_s;
            p6_co <= p5_co;
            -- 7: palette address (eighths + the palette LFO)
            v_f := shift_left(resize(p6_l, 7), 3) + p6_co;
            r_pal_a <= s_mono & s_bnc & v_f;
            -- 8: ROM data; 9: fabric copy
            p9_pal <= r_pal_q(29 downto 0);
            -- 10: compose; neutral black outside the generated avid
            if s_gav_sr(8) = '0' then
                s_y10 <= to_unsigned(64, 10); s_u10 <= to_unsigned(512, 10); s_v10 <= to_unsigned(512, 10);
            else
                s_y10 <= unsigned(p9_pal(9 downto 0));
                s_u10 <= unsigned(p9_pal(19 downto 10));
                s_v10 <= unsigned(p9_pal(29 downto 20));
            end if;
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- K5 Palette (v0.2.0, uniform Heirloom controls): steps 2..9 recolour the
    -- finished Photo picture from C_KPAL (step & warm & tone band); Photo and
    -- Mono pass it through.  Four clocks in every mode (stages 11..14); black
    -- off the generated avid, so the chroma box still snaps back in every
    -- blanking interval.
    ---------------------------------------------------------------------------
    p_kprom : process(clk)
    begin
        if rising_edge(clk) then
            kp_q <= C_KPAL(to_integer(kp_a));
        end if;
    end process p_kprom;

    p_kpal : process(clk)
        variable v_d : unsigned(9 downto 0);
        variable v_e : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- 11: address; band = 1.25 (Y - 64) / 32 (0 .. 31), warm = U >= 512
            if s_y10 > 64 then v_d := s_y10 - 64; else v_d := (others => '0'); end if;
            v_e := resize(v_d, 11) + resize(v_d(9 downto 2), 11);
            if v_e(10) = '1' then kp_a <= s_pali(2 downto 0) & s_u10(9) & "11111";
            else kp_a <= s_pali(2 downto 0) & s_u10(9) & v_e(9 downto 5); end if;
            kp_y1 <= s_y10; kp_u1 <= s_u10; kp_v1 <= s_v10;
            -- 12: table read (p_kprom); 13: fabric copy
            kp_y2 <= kp_y1; kp_u2 <= kp_u1; kp_v2 <= kp_v1;
            kp_f <= kp_q;
            kp_y3 <= kp_y2; kp_u3 <= kp_u2; kp_v3 <= kp_v2;
            -- 14: the step's colour or the picture; black off the generated avid
            if s_gav_sr(12) = '0' then
                kp_yo <= to_unsigned(64, 10); kp_uo <= to_unsigned(512, 10); kp_vo <= to_unsigned(512, 10);
            elsif s_kpon = '1' then
                kp_yo <= unsigned(kp_f(15 downto 10)) & "0000";
                kp_uo <= unsigned(kp_f(9 downto 5)) & "00000";
                kp_vo <= unsigned(kp_f(4 downto 0)) & "00000";
            else
                kp_yo <= kp_y3; kp_uo <= kp_u3; kp_vo <= kp_v3;
            end if;
            s_bxh <= s_bxh(6 downto 0) & s_gav_sr(12);
        end if;
    end process p_kpal;

    ---------------------------------------------------------------------------
    -- Output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16 (two adjacent 8-sums),
    -- luma [1 2 1]/4, luma x 13/16, the blanking gate.  The running sums snap
    -- back to neutral once 8 blank samples are in, so a glitched sample can't
    -- offset the chroma for good.
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_sc : unsigned(14 downto 0);
        variable v_sy : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            if s_bxh = "00000000" then
                s_boxu <= to_unsigned(4096, 14); s_boxv <= to_unsigned(4096, 14);
            else
                s_boxu <= s_boxu + kp_uo - s_csu8;
                s_boxv <= s_boxv + kp_vo - s_csv8;
            end if;
            s_boxud <= s_boxu; s_boxvd <= s_boxv;
            v_sc := resize(s_boxu, 15) + s_boxud; s_u16 <= v_sc(13 downto 4);   -- centre = stage 20
            v_sc := resize(s_boxv, 15) + s_boxvd; s_v16 <= v_sc(13 downto 4);
            s_y11 <= kp_yo; s_y12 <= s_y11; s_y13 <= s_y12; s_y14 <= s_y13; s_y15 <= s_y14; s_y16x <= s_y15;
            v_sy := resize(s_y14, 12) + shift_left(resize(s_y15, 12), 1) + resize(s_y16x, 12);
            s_yf <= v_sy(11 downto 2);                                            -- centre = stage 20
            -- 21: luma toward black (x 13/16); blanking gate (the stage-20 pixel's avid)
            if s_yf > 64 then v_dl := s_yf - 64; else v_dl := (others => '0'); end if;
            if s_gav_sr(19) = '1' then
                s_yo <= s_yf - shift_right(v_dl, 3) - shift_right(v_dl, 4);
                s_uo <= s_u16; s_vo <= s_v16;
            else
                s_yo <= to_unsigned(64, 10); s_uo <= to_unsigned(512, 10); s_vo <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    s_io_align_in.y       <= std_logic_vector(s_yo);
    s_io_align_in.u       <= std_logic_vector(s_uo);
    s_io_align_in.v       <= std_logic_vector(s_vo);
    s_io_align_in.hsync_n <= s_hsync_sr(C_LAT - 1);
    s_io_align_in.vsync_n <= s_vsync_sr(C_LAT - 1);
    s_io_align_in.field_n <= s_field_sr(C_LAT - 1);
    s_io_align_in.avid    <= s_gav_sr(C_LAT - 1);

    -- IO-align pad: video and syncs delayed together, so only the total
    -- latency changes (21 -> 24).
    p_io_align_pad : process(clk)
    begin
        if rising_edge(clk) then
            s_io_align_pad(0) <= s_io_align_in;
            for i in 1 to 2 loop
                s_io_align_pad(i) <= s_io_align_pad(i - 1);
            end loop;
        end if;
    end process p_io_align_pad;

    data_out <= s_io_align_pad(2);

end architecture chicane;
