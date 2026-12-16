-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Motley v0.3.0 -- Heirloom photo set 2, pilot 2, built from the photo WIN_20220510_23_20_26_Pro.
-- v0.3.0 (2026-12-15, uniform Heirloom controls): K4 Motion (was K5), K5 Palette (10 steps: Photo, Harvest = the
--   old S10, then eight shared palettes through C_KPAL), S10 Weave Photo / Bricks (was the K4 knob: Photo = the old
--   512, Bricks = 1023, through the same glide and LFO), S11 Source defaults to Osc (TOML), the Osc drift counter
--   11 bits (no lurch every 256 fields).  The camera now comes through: besides the smoothed bends, every pixel's
--   luma (a 4-px box, against the field mean) moves the row phase there, up to about a half-row, so the rows and
--   their gradients are redrawn displaced by the picture (a scan-line relief of the subject in the funnel's own
--   rows, the subject readable at K6 100 %).  Latency 32 -> 36.
--
-- The photo: a harlequin funnel.  V-shaped channels (0.42 px per line) converge on a centre line at
-- x 973 and are cut by horizontal rows (tall magenta-family rows, shorter green-family rows).  In each
-- row the channels alternate two colours inside u = 698 px (A / B) and two others outside (C / D); every
-- cell is a vertical gradient.  The top row is a one-way ramp (the row oscillator is reset at the field
-- top), and the innermost channel closes in a rounded dark-red tip at y 584.
--
-- The patch, as fitted (motley.py has every table, notes.md the measurements):
--   u     = gL/R * max(|x - 973|, 10.5) + s (y - 540) + 227.8        (s = 0.422 at the photo; Q4 px)
--   theta = K * (u + knee(u) - 127.9)                                  (knee: 0.00053 (710 - u)^2 inside)
--   type  = 2 * (u > Z) + parity(theta)                                A / B inside, C / D outside
--   psi   = psi0 + y * dpsi (reset at the field top), r = psi on the first segment, then a triangle
--   row   = magenta family where r > T + bow |x - 973|, green below; shade = distance past T / half-row
--   colour= one of eight 64-step ramps (family x type), stored polar (Y, chroma, hue) so the hue turns
--
--   K1  Channels  channel pitch x1/4 .. x4 (exponential; 512 = the photo)
--   K2  Rows      row density x1/4 .. x4 (512 = the photo)
--   K3  Split     green share of each row 0 .. 100 % (395 = the photo's 38.6 %)
--   K4  Motion    depth of an 8-LFO bank (hue, roll, flow, split, slope, zone, weave, bow); 0 = still
--   K5  Palette   Photo / Harvest (magenta family -> orange / blue, green family -> yellow / violet) / Vega /
--                 Ultra / Moss / Mint / Terra / Ember / Ocean / Gold (C_KPAL: the finished picture recoloured
--                 by tone band and warm / cool)
--   K6  Camera    how far the picture (or the Osc) displaces the rows pixel by pixel (a relief of the subject),
--                 bends the channels and rows and swells the magenta rows (geometry only: no camera value
--                 reaches a colour, a shade or a ramp index; it moves where the drawing is sampled)
--   S7  Fold      V (the photo) / Diamond (the channels fold again at the centre row)
--   S8  Shade     Triangle (the photo: dark edges, bright middles) / Ramp (one-way sawtooth rows)
--   S9  Zones     Two (the photo) / One (the inner pair everywhere)
--   S10 Weave     Photo (no weave, the old K4 at 512) / Bricks (the old K4 at 1023: the magenta rows' channels
--                 slide one way, the green rows' the other, half a channel apart)
--   S11 Source    Video / Osc (default Osc)
--   P12 FUNNEL    channel slope: -0.42 (0 %), columns (25 %), the photo (50 %), 1.3 (100 %); pivot row 540
--
-- Engine: vblank-zone sequencer (shared glide, an 8-LFO bank and every per-field constant on one serial
-- multiplier), a per-line engine kicked at each line start (computes the NEXT line's vertical term and
-- row phase), a camera cell engine (8-px cells, two block-RAM cell stores, one cell update every 8
-- clocks), a 25-stage pixel path, the K5 palette stage (4 clocks), output conditioning (luma [1 2 1],
-- chroma [1 2 2 2 2 2 2 2 1]/16, luma 13/16) and the blanking gate.  Virtual 1080-line coordinates (SD shows the centre 1440 virtual
-- px).  Generated avid.  Colours in the hardware convention (u = Cr, v = Cb).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.motley_pkg.all;
use work.all;

architecture motley of program_top is
    -- IO-align pad: 1 register stage after the program's own output so the
    -- data_in -> data_out latency (35 + 1 = 36 clocks) is a multiple of 4,
    -- as the SDK requires; must match processing_delay_clks in the TOML.
    constant C_PROCESSING_DELAY_CLKS : natural := 36;
    signal s_io_align_in : t_video_stream_yuv444_30b;
    type t_io_align_pad is array (0 to 0) of t_video_stream_yuv444_30b;
    signal s_io_align_pad : t_io_align_pad;
    constant C_LAT : integer := 35;   -- the program's own latency (v0.3.0: + 4 for the K5 palette stage; final output register = stage 36)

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
    -- osc lattice y step = ys * 121 >> 8 (a table: ys takes seven values)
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
    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;
    -- zone snap edge tests on the channel fraction's top 5 bits: < 384 / 4096, >= 3712 / 4096
    function f_snap_lo(f : signed(4 downto 0)) return std_logic is
    begin
        if f(4 downto 2) = "000" and not (f(1) = '1' and f(0) = '1') then return '1'; else return '0'; end if;
    end function;
    function f_snap_hi(f : signed(4 downto 0)) return std_logic is
    begin
        if f(4 downto 2) = "111" and (f(1) = '1' or f(0) = '1') then return '1'; else return '0'; end if;
    end function;
    function f_clamp10(v : signed(11 downto 0)) return unsigned is
    begin
        if v < 0 then return to_unsigned(0, 10);
        elsif v > 1023 then return to_unsigned(1023, 10);
        else return unsigned(v(9 downto 0)); end if;
    end function;

    attribute no_rw_check : boolean;

    -- camera cell stores (8-pixel cells): A = the vertical one-pole state (Q4, read a cell ahead of the
    -- update), B = the slewed bend signal (one read port, time-shared: the update's own-cell read once per
    -- cell, the pixel stream's read-ahead cell otherwise)
    type t_la is array (0 to 255) of std_logic_vector(11 downto 0);
    type t_lb is array (0 to 255) of std_logic_vector(7 downto 0);
    signal la : t_la := (others => x"000");
    attribute no_rw_check of la : signal is true;
    signal s_la_wa, s_la_ra : unsigned(7 downto 0) := (others => '0');
    signal s_la_wd : std_logic_vector(11 downto 0) := x"000";
    signal s_la_we : std_logic := '0';
    signal s_la_q  : std_logic_vector(11 downto 0) := x"000";
    signal lb : t_lb := (others => x"00");
    attribute no_rw_check of lb : signal is true;
    signal s_lb_wa, s_lb_ra : unsigned(7 downto 0) := (others => '0');
    signal s_lb_wd : std_logic_vector(7 downto 0) := x"00";
    signal s_lb_we : std_logic := '0';
    signal s_lb_q  : std_logic_vector(7 downto 0) := x"00";
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_lav   : std_logic := '0';
    signal s_f1, s_f2, s_f3, s_f4, s_f5, s_f6 : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal s_curA, s_oldA, s_newA : unsigned(11 downto 0) := (others => '0');
    signal s_ucell : unsigned(7 downto 0) := (others => '0');
    signal s_hsum  : unsigned(25 downto 0) := (others => '0');
    signal s_sdm   : unsigned(3 downto 0) := (others => '0');
    signal s_sdn, s_sn4 : std_logic := '0';
    signal s_mpl, s_mph : unsigned(9 downto 0) := (others => '0');
    signal s_tk    : signed(7 downto 0) := (others => '0');
    signal s_rk, s_rk2, s_pok : std_logic := '0';
    signal s_vb    : signed(7 downto 0) := (others => '0');
    signal s_hb    : signed(12 downto 0) := (others => '0');
    signal s_bk    : unsigned(3 downto 0) := (others => '0');
    -- the bends, in offset form (no signed self-adds): T' = 5/16 (4095 - hb) (Q4 px; the line constant
    -- carries -1278), pc' = 24 hbo + 786432 (Q20 row phase, hbo = hb x 2^(K2 octave)), m9 = the magenta
    -- rows' swell, max(hbo, 0) x 9 / 2048 (in 2^11 steps of the threshold)
    signal s_T     : unsigned(11 downto 0) := to_unsigned(1278, 12);
    signal s_pc    : unsigned(20 downto 0) := to_unsigned(786432, 21);
    signal s_m9    : unsigned(7 downto 0) := (others => '0');
    -- the per-pixel row bend (v0.3.0): level = the field mean x 1.04 (c_mb x 7/8); a 4-px box of the sample,
    -- d4 = 4 level - box (Q2, + where dark) clipped +-255; the row phase moves by d4 x K6/16 x 64 (Q20, up to
    -- +-0.98 of a half-row, the same fraction of a row at any K2); s_pcx = the smoothed row push + this
    signal c_lvl   : unsigned(8 downto 0) := (others => '0');
    signal s_lq    : unsigned(7 downto 0) := (others => '0');
    signal s_ls2, s_l2a, s_l2b : unsigned(8 downto 0) := (others => '0');
    signal s_ls4   : unsigned(9 downto 0) := (others => '0');
    signal s_rd    : signed(11 downto 0) := (others => '0');
    signal s_rc    : signed(8 downto 0) := (others => '0');
    signal s_rpl, s_rph : signed(12 downto 0) := (others => '0');
    signal s_rp    : signed(15 downto 0) := (others => '0');
    signal s_pcx   : signed(22 downto 0) := to_signed(786432, 23);

    -- ROMs (registered address and data; one read port each)
    signal r_kn_a : unsigned(9 downto 0) := (others => '0');
    signal r_kn_q : std_logic_vector(15 downto 0) := (others => '0');
    signal r_rp_a : unsigned(8 downto 0) := (others => '0');
    signal r_rp_q : std_logic_vector(31 downto 0) := (others => '0');
    signal r_cs_a : unsigned(7 downto 0) := (others => '0');
    signal r_cs_q : std_logic_vector(15 downto 0) := (others => '0');
    signal r_rc_a, r_ex_a : unsigned(7 downto 0) := (others => '0');
    signal r_rc_q, r_ex_q : std_logic_vector(15 downto 0) := (others => '0');

    -- oscillator source (Source = Osc): 2-D triangle lattice, drifting
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(10 downto 0) := (others => '0');   -- 11 bits (v0.3.0): 2048 x 128 / x 96 = whole periods
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');

    -- timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_x0   : unsigned(11 downto 0) := (others => '0');
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(10 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- knobs: glided (Q3), switches
    signal s_g1 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g2 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g3 : unsigned(12 downto 0) := to_unsigned(395 * 8, 13);
    signal s_g4 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g5 : unsigned(12 downto 0) := to_unsigned(358 * 8, 13);
    signal s_g6 : unsigned(12 downto 0) := to_unsigned(1023 * 8, 13);
    signal s_gp : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_gm : unsigned(12 downto 0) := (others => '0');
    signal s_gd : signed(14 downto 0) := (others => '0');
    signal s_gr : unsigned(9 downto 0) := (others => '0');
    signal s_grail : std_logic := '0';
    signal z_gp  : std_logic_vector(1 downto 0) := "00";
    signal z_gc  : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';
    signal s_fold, s_ramp, s_one, s_harv, s_src : std_logic := '0';
    signal s_weave : std_logic := '0';                          -- S10 Weave: Photo (512) / Bricks (1023) into the weave glide
    -- K5 Palette (10 steps, v0.3.0): 0 Photo, 1 Harvest (s_harv), 2..9 the shared steps (s_kpon) through C_KPAL
    signal s_pali : unsigned(3 downto 0) := (others => '0');
    signal s_k5p  : unsigned(13 downto 0) := (others => '0');   -- K5 x 10: step = bits 13..10
    signal s_kpon : std_logic := '0';
    signal kp_a : unsigned(8 downto 0) := (others => '0');
    signal kp_q, kp_f : std_logic_vector(15 downto 0) := (others => '0');
    signal kp_y1, kp_y2, kp_y3, kp_yo : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal kp_u1, kp_u2, kp_u3, kp_uo : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal kp_v1, kp_v2, kp_v3, kp_vo : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- LFO bank: a field counter; one 72-clock window per LFO (three products on the shared multiplier:
    -- phase = count * increment, the parabolic half sine, its depth)
    signal l_fc  : unsigned(15 downto 0) := (others => '0');
    signal l_phc : unsigned(15 downto 0) := (others => '0');
    signal l_t   : unsigned(6 downto 0) := (others => '0');
    signal l_i   : unsigned(2 downto 0) := (others => '0');
    signal l_run : std_logic := '0';
    signal l_dq  : unsigned(13 downto 0) := (others => '0');
    signal l_sd  : signed(15 downto 0) := (others => '0');
    signal z_sh  : unsigned(14 downto 0) := (others => '0');
    signal o_hue   : signed(7 downto 0) := (others => '0');
    signal o_roll  : signed(15 downto 0) := (others => '0');
    signal o_flow  : signed(14 downto 0) := (others => '0');
    signal o_split : signed(9 downto 0) := (others => '0');
    signal o_slope : signed(8 downto 0) := (others => '0');
    signal o_zone  : signed(9 downto 0) := (others => '0');
    signal o_weave : signed(9 downto 0) := (others => '0');
    signal o_bow   : signed(11 downto 0) := (others => '0');

    -- per-field constants
    signal z_k3e, z_k4e, z_p12e : unsigned(9 downto 0) := (others => '0');
    signal z_bfa  : unsigned(10 downto 0) := (others => '0');
    signal z_bf25 : unsigned(14 downto 0) := (others => '0');
    signal z_d4   : signed(10 downto 0) := (others => '0');
    signal z_wa   : unsigned(8 downto 0) := (others => '0');
    signal z_wz, z_wn : std_logic := '0';
    signal z_bt8  : unsigned(7 downto 0) := (others => '0');
    signal z_dpv  : unsigned(14 downto 0) := (others => '0');
    signal z_ez   : signed(9 downto 0) := (others => '0');
    signal c_T20  : signed(21 downto 0) := to_signed(404848, 22);
    signal c_rg   : unsigned(9 downto 0) := to_unsigned(83, 10);   -- 1 / T, Q5 (the shade scale per family)
    signal c_rm   : unsigned(9 downto 0) := to_unsigned(52, 10);
    signal c_rt   : unsigned(9 downto 0) := to_unsigned(83, 10);
    signal c_bm   : unsigned(6 downto 0) := to_unsigned(23, 7);
    signal c_bn   : std_logic := '0';
    signal c_s    : signed(13 downto 0) := to_signed(1728, 14);
    signal c_sm   : unsigned(12 downto 0) := to_unsigned(1728, 13);
    signal c_sn   : std_logic := '0';
    signal c_Z    : unsigned(10 downto 0) := to_unsigned(698, 11);
    signal c_K    : unsigned(11 downto 0) := to_unsigned(551, 12);  -- channel gain (Q12 channels per px, x 32)
    signal c_dps  : unsigned(16 downto 0) := to_unsigned(4522, 17);
    -- camera constants: K6 / 4 (linear law), the field mean x 19/16 (the silhouette level), per mode: the
    -- vertical pole shift, the B fall per line, the 1080 half-rate poles (and their doubled slew), the
    -- read-ahead, the last cell, the mean's reciprocal x 19/16; the field's K2 octave
    signal c_kc   : unsigned(7 downto 0) := to_unsigned(255, 8);
    signal c_mb   : unsigned(8 downto 0) := (others => '0');
    signal c_bv   : unsigned(1 downto 0) := "11";
    signal c_db   : unsigned(2 downto 0) := to_unsigned(1, 3);
    signal c_half : std_logic := '1';
    signal c_l48  : std_logic := '0';
    signal c_ka   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal c_last : unsigned(7 downto 0) := to_unsigned(239, 8);
    signal c_rmn  : unsigned(11 downto 0) := to_unsigned(308, 12);
    signal c_oct  : unsigned(1 downto 0) := "10";
    signal c_fp, c_fn : signed(15 downto 0) := (others => '0');
    signal c_psi0 : signed(25 downto 0) := to_signed(-1394186, 26);
    signal c_hm, c_hg : unsigned(7 downto 0) := (others => '0');

    -- field serial multiplier
    signal f_a   : unsigned(15 downto 0) := (others => '0');
    signal f_acc : unsigned(31 downto 0) := (others => '0');   -- {accumulator, multiplier bits}: the product when f_n = 0
    signal f_n   : unsigned(4 downto 0) := (others => '0');
    signal z_fa  : unsigned(15 downto 0) := (others => '0');
    signal z_fb  : unsigned(15 downto 0) := (others => '0');
    signal z_sel : unsigned(3 downto 0) := (others => '0');
    signal z_pre, z_ld : std_logic := '0';

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    -- line engine
    signal e_lc   : unsigned(7 downto 0) := to_unsigned(255, 8);
    signal e_zk   : std_logic := '0';
    signal e_vy   : unsigned(18 downto 0) := (others => '0');
    signal e_dq   : unsigned(17 downto 0) := (others => '0');
    signal e_neg, e_sn : std_logic := '0';
    signal e_psi  : signed(25 downto 0) := (others => '0');
    signal m_a    : unsigned(17 downto 0) := (others => '0');
    signal m_acc  : unsigned(30 downto 0) := (others => '0');   -- {accumulator, multiplier bits}
    signal m_n    : unsigned(3 downto 0) := (others => '0');
    signal n_sy   : signed(16 downto 0) := to_signed(2368, 17);

    -- beam (stage 1) and line constants
    signal b_hx   : unsigned(11 downto 0) := (others => '0');
    signal b_yp   : std_logic := '0';
    signal l_sy   : signed(16 downto 0) := to_signed(2368, 17);
    signal l_psi  : signed(25 downto 0) := (others => '0');

    -- pixel path
    signal p2_dx  : signed(12 downto 0) := (others => '0');
    signal p3_adx : unsigned(11 downto 0) := (others => '0');
    signal p3_lf, p4_lf : std_logic := '0';
    signal p4_at  : unsigned(11 downto 0) := (others => '0');
    signal p4_bpx : unsigned(9 downto 0) := (others => '0');
    signal p5_ax  : unsigned(15 downto 0) := (others => '0');
    signal p5_bl  : unsigned(13 downto 0) := (others => '0');
    signal p5_bh  : unsigned(12 downto 0) := (others => '0');
    signal p6_u   : signed(17 downto 0) := (others => '0');
    signal p6_bow : unsigned(17 downto 0) := (others => '0');
    signal p7_u, p8_u, p9_u, p10_u, p11_u : signed(17 downto 0) := (others => '0');
    signal p7_psi : signed(25 downto 0) := (others => '0');
    signal p7_te, p8_te, p9_te : signed(21 downto 0) := (others => '0');
    signal p7_m9, p8_m9 : unsigned(7 downto 0) := (others => '0');
    signal p9_dx, p10_dx : unsigned(9 downto 0) := (others => '0');
    signal p9_sw, p10_sw : std_logic := '0';
    signal p8_d   : signed(14 downto 0) := (others => '0');
    signal p8_phi, p9_phi : unsigned(20 downto 0) := (others => '0');
    signal p8_zone, p9_zone, p10_zone, p11_zone, p12_zone, p13_zone, p14_zone, p15_zone : std_logic := '0';
    signal p8_top, p9_top, p10_top : std_logic := '0';
    signal p9_r   : unsigned(20 downto 0) := (others => '0');
    signal p10_mag, p11_mag, p12_mag, p13_mag, p14_mag, p15_mag : std_logic := '0';
    signal p8_dt, p9_dt, p10_dt, p10_dm, p10_dn : unsigned(9 downto 0) := (others => '0');
    signal p11_kn : unsigned(15 downto 0) := (others => '0');
    signal p11_d  : unsigned(9 downto 0) := (others => '0');
    signal p11_rc : unsigned(9 downto 0) := (others => '0');
    signal p12_g  : signed(17 downto 0) := (others => '0');
    signal p12_sl, p12_sh : unsigned(14 downto 0) := (others => '0');
    signal p13_tl, p13_th : signed(19 downto 0) := (others => '0');
    signal p13_sd, p14_sd, p15_sd, p16_sd : unsigned(7 downto 0) := (others => '0');
    signal p14_thr : signed(19 downto 0) := (others => '0');
    signal p15_th : signed(19 downto 0) := (others => '0');
    -- zone snap: per family, the parity of the channel the zone boundary cut in this field's first 0 -> 1
    -- step, and whether the cut sat within 3/32 of the channel's start (fo: that channel's part goes to zone 1)
    -- or end (fi: zone 0); acts within a window of the boundary scaled by K1 (only the cut channel has that
    -- parity there); enabled by a step in the field before
    signal z_p, z_fo, z_fi, z_seen, z_val : std_logic_vector(1 downto 0) := "00";
    signal z_pz, z_av, p15_zp, p15_zo, p15_zi : std_logic := '0';
    signal p8_nr, p9_nr, p10_nr, p11_nr, p12_nr, p13_nr, p14_nr, p15_nr : std_logic := '0';
    signal p16_typ : unsigned(1 downto 0) := (others => '0');
    signal p16_fam, p19_fam, p20_fam, p21_fam : std_logic := '0';
    signal p19_xt : std_logic := '0';
    signal p21_w  : std_logic_vector(31 downto 0) := (others => '0');
    signal p22_y, p23_y, p24_y, p25_y, p26_y : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal p22_c, p23_c, p24_c : unsigned(5 downto 0) := (others => '0');
    signal p24_cs : std_logic_vector(15 downto 0) := (others => '0');
    signal p25_cl, p25_ch, p25_sl, p25_sh : signed(11 downto 0) := (others => '0');
    signal p26_cb, p26_cr : signed(10 downto 0) := (others => '0');

    -- output conditioning
    signal s_y27 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u27, s_v27 : unsigned(9 downto 0) := to_unsigned(512, 10);
    type t_cring is array (0 to 255) of std_logic_vector(15 downto 0);
    signal cru, crv : t_cring := (others => (others => '0'));
    attribute no_rw_check of cru : signal is true;
    attribute no_rw_check of crv : signal is true;
    signal r_cru, r_crv : std_logic_vector(15 downto 0) := (others => '0');
    signal s_csu8, s_csv8 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal rc : unsigned(7 downto 0) := (others => '0');
    signal s_boxu, s_boxv, s_boxud, s_boxvd : unsigned(13 downto 0) := to_unsigned(4096, 14);
    signal s_bxh : std_logic_vector(7 downto 0) := (others => '0');
    signal s_y28, s_y29, s_y30, s_y31, s_y32, s_y33x, s_yf33 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u33, s_v33 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y34 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u34, s_v34 : unsigned(9 downto 0) := to_unsigned(512, 10);

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_gav_sr : t_bit_shift := (others => '0');   -- s_gav_sr(k) = generated avid of the stage-(k+2) pixel
    -- syncs delayed C_LAT in a 256 x 4 block-RAM ring (write at rc + C_LAT - 2, read rc, RAM + fabric registers)
    type t_sring is array (0 to 255) of std_logic_vector(3 downto 0);
    signal sr : t_sring := (others => (others => '1'));
    attribute no_rw_check of sr : signal is true;
    signal r_sr, s_so : std_logic_vector(3 downto 0) := (others => '1');

begin

    ---------------------------------------------------------------------------
    -- ROMs, camera cell store, delay rings
    ---------------------------------------------------------------------------
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_kn_q <= C_MT_KNEE(to_integer(r_kn_a));
            r_rp_q <= C_MT_RAMP(to_integer(r_rp_a));
            r_cs_q <= C_MT_CS(to_integer(r_cs_a));
            r_rc_q <= C_MT_RCP(to_integer(r_rc_a));
            r_ex_q <= C_MT_EXP2(to_integer(r_ex_a));
        end if;
    end process p_rom;

    p_la : process(clk)
    begin
        if rising_edge(clk) then
            s_la_q <= la(to_integer(s_la_ra));
            if s_la_we = '1' then la(to_integer(s_la_wa)) <= s_la_wd; end if;
        end if;
    end process p_la;

    p_lb : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_lb;

    -- chroma box-filter delay: written every clock with the K5 palette stage's U / V at rc + 6, read at rc, RAM
    -- register, fabric register = the value of 8 clocks before (never the write address); syncs likewise
    p_cring : process(clk)
    begin
        if rising_edge(clk) then
            cru(to_integer(rc + 6)) <= "000000" & std_logic_vector(kp_uo);
            crv(to_integer(rc + 6)) <= "000000" & std_logic_vector(kp_vo);
            r_cru <= cru(to_integer(rc));
            r_crv <= crv(to_integer(rc));
            s_csu8 <= unsigned(r_cru(9 downto 0));
            s_csv8 <= unsigned(r_crv(9 downto 0));
            sr(to_integer(rc + (C_LAT - 2))) <= '1' & data_in.hsync_n & data_in.vsync_n & data_in.field_n;
            r_sr <= sr(to_integer(rc));
            s_so <= r_sr;
        end if;
    end process p_cring;

    p_ring : process(clk)
    begin
        if rising_edge(clk) then
            rc <= rc + 1;
        end if;
    end process p_ring;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, per-field sequencer (one small operation per zone
    -- clock; the zone is quasi-static but timed at the pixel clock)
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_s12 : signed(11 downto 0);
        variable v_t   : unsigned(16 downto 0);
        variable v_ts  : signed(21 downto 0);
        variable v_sd  : signed(15 downto 0);
        variable v_su  : unsigned(14 downto 0);
        variable v_so  : unsigned(8 downto 0);
        variable v_bf  : signed(11 downto 0);
        variable v_cs  : signed(13 downto 0);
        variable v_hi  : unsigned(16 downto 0);
        variable v_w   : unsigned(11 downto 0);
        variable v_stp : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_ys  <= f_vstep_y(s_tid);
            s_xsr <= f_vstep_x(s_tid);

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
            elsif s_zc /= 2047 then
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
                s_fold  <= registers_in(6)(0);
                s_ramp  <= registers_in(6)(1);
                s_one   <= registers_in(6)(2);
                s_weave <= registers_in(6)(3);
                s_src   <= registers_in(6)(4);
                -- K5 Palette: ten steps (step = knob x 10 / 1024); a new step is taken only an eighth of a step
                -- (13 counts) inside it, the two ends excepted.  The label index the firmware loads at start
                -- (0 = Photo) reads as step 0.  The step flags follow the new step in the same field.
                v_stp := s_pali;
                if s_k5p(13 downto 10) /= s_pali
                   and (s_k5p(9 downto 7) /= "000" or s_k5p(13 downto 10) = 0)
                   and (s_k5p(9 downto 7) /= "111" or s_k5p(13 downto 10) = 9) then
                    v_stp := s_k5p(13 downto 10);
                end if;
                s_pali <= v_stp;
                if v_stp = 1 then s_harv <= '1'; else s_harv <= '0'; end if;
                if v_stp >= 2 then s_kpon <= '1'; else s_kpon <= '0'; end if;
                s_xs   <= s_xsr;
                case to_integer(s_xsr) is
                    when 4      => s_x0 <= to_unsigned(480, 12); s_oxs <= to_unsigned(204, 9);
                    when 3      => s_x0 <= (others => '0');      s_oxs <= to_unsigned(153, 9);
                    when others => s_x0 <= (others => '0');      s_oxs <= to_unsigned(102, 9);
                end case;
                -- camera, per mode (by the line step): vertical pole 1/32 (1080p) / 1/8 (SD) / 1/16; B falls
                -- by 1 .. 4 per line (24 x 32 x fall < 0.7 of the row step per line: no fold); 1080 poles at
                -- half rate and read 8 cells ahead (4 elsewhere); the mean's reciprocal 19/16 x 2^26 / (cells x lines)
                if s_ys = 256 then c_bv <= "11"; elsif s_ys(11 downto 6) >= 15 then c_bv <= "01"; else c_bv <= "10"; end if;
                case to_integer(unsigned(s_tid)) is
                    when 0          => c_db <= to_unsigned(4, 3); c_rmn <= to_unsigned(3644, 12);   -- 480i: 90 x 243
                    when 8          => c_db <= to_unsigned(3, 3); c_rmn <= to_unsigned(3074, 12);   -- 576i: 90 x 288
                    when 4          => c_db <= to_unsigned(2, 3); c_rmn <= to_unsigned(1844, 12);   -- 480p: 90 x 480
                    when 12         => c_db <= to_unsigned(1, 3); c_rmn <= to_unsigned(1538, 12);   -- 576p: 90 x 576
                    when 1 | 2 | 10 => c_db <= to_unsigned(2, 3); c_rmn <= to_unsigned(615, 12);    -- 1080i: 240 x 540
                    when 5 | 6 | 14 => c_db <= to_unsigned(1, 3); c_rmn <= to_unsigned(692, 12);    -- 720p: 160 x 720
                    when others     => c_db <= to_unsigned(1, 3); c_rmn <= to_unsigned(308, 12);    -- 1080p: 240 x 1080
                end case;
                if s_xsr = 2 then c_half <= '1'; c_ka <= to_unsigned(8, 4); else c_half <= '0'; c_ka <= to_unsigned(4, 4); end if;
                if s_xsr = 3 then c_l48 <= '1'; else c_l48 <= '0'; end if;
                c_kc  <= s_g6(12 downto 5);
                c_oct <= s_g2(12 downto 11);
            end if;
            if s_zone = '1' and s_zc = 4 then
                c_last <= s_w(10 downto 3) - 1;
            end if;
            g_wm1 <= s_w - 1;
            s_oys <= f_oys(s_tid);

            -- shared glide (1/8 of the gap per field, +-2 deadband; a target within 2 of a rail snaps to
            -- the rail): four clocks per channel, run from the zone start by its own counters
            if s_zgo = '1' then
                z_gp <= "00"; z_gc <= "000"; z_grun <= '1';
            elsif z_grun = '1' then
                case z_gp is
                    when "00" =>
                        case to_integer(z_gc) is
                            when 0      => s_gm <= s_g1; v_w := resize(unsigned(registers_in(0)), 12);
                            when 1      => s_gm <= s_g2; v_w := resize(unsigned(registers_in(1)), 12);
                            when 2      => s_gm <= s_g3; v_w := resize(unsigned(registers_in(2)), 12);
                            when 3      =>                                  -- S10 Weave: Photo 512 / Bricks 1023
                                s_gm <= s_g4;
                                if s_weave = '1' then v_w := to_unsigned(1023, 12); else v_w := to_unsigned(512, 12); end if;
                            when 4      => s_gm <= s_g5; v_w := resize(unsigned(registers_in(3)), 12);   -- K4 Motion
                            when 5      => s_gm <= s_g6; v_w := resize(unsigned(registers_in(5)), 12);
                            when others => s_gm <= s_gp; v_w := resize(unsigned(registers_in(7)), 12);
                        end case;
                        if v_w >= 1021 then
                            s_gr <= to_unsigned(1023, 10); s_grail <= '1';
                        elsif v_w <= 2 then
                            s_gr <= to_unsigned(0, 10); s_grail <= '1';
                        else
                            s_gr <= v_w(9 downto 0); s_grail <= '0';
                        end if;
                        z_gp <= "11";
                    when "11" =>
                        s_gd <= signed(resize(s_gr & "000", 15)) - signed(resize(s_gm, 15));
                        z_gp <= "01";
                    when "01" =>
                        if s_gd > 16 or s_gd < -16 then
                            s_gd <= shift_right(s_gd, 3);
                        elsif s_grail = '0' then
                            s_gd <= (others => '0');
                        end if;
                        z_gp <= "10";
                    when others =>
                        case to_integer(z_gc) is
                            when 0      => s_g1 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 1      => s_g2 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 2      => s_g3 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 3      => s_g4 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 4      => s_g5 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 5      => s_g6 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when others => s_gp <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                        end case;
                        z_gp <= "00";
                        if z_gc = 6 then z_grun <= '0'; end if;
                        z_gc <= z_gc + 1;
                end case;
            end if;

            -- LFO bank (zc 40 .. 616): window i (72 clocks) makes LFO i's phase = field count * increment
            -- (8:11:13:17:19:23:29:31), sh = q (32768 - q) >> 14 (a parabolic half sine), dq = sh * K5 >> 10,
            -- sd = +-dq by the phase's top bit, and stores sd's shifted form; the count advances after the bank.
            if s_zone = '1' and s_zc = 40 then
                l_run <= '1'; l_t <= (others => '0'); l_i <= (others => '0');
            elsif l_run = '1' then
                if l_t = 71 then
                    l_t <= (others => '0');
                    l_i <= l_i + 1;
                    if l_i = 7 then l_run <= '0'; l_fc <= l_fc + 1; end if;
                else
                    l_t <= l_t + 1;
                end if;
                case to_integer(l_t) is
                    when 20 => l_phc <= f_acc(15 downto 0);
                    when 44 => z_sh <= f_acc(28 downto 14);
                    when 68 => l_dq <= f_acc(23 downto 10);
                    when 69 =>
                        if l_phc(15) = '1' then l_sd <= -signed(resize(l_dq, 16));
                        else l_sd <= signed(resize(l_dq, 16)); end if;
                    when 70 =>
                        v_sd := l_sd;
                        case to_integer(l_i) is
                            when 0 => o_hue   <= resize(shift_right(v_sd, 9) - shift_right(v_sd, 12), 8);
                            when 1 => o_roll  <= v_sd;
                            when 2 => o_flow  <= resize(shift_right(v_sd, 1), 15);
                            when 3 => o_split <= resize(shift_right(v_sd, 6), 10);
                            when 4 =>
                                -- (v >> 8) + (v >> 9) on the offset form v + 16384 (|v| < 16384), less 96: no
                                -- sign net on both inputs of an adder bit (router1 self-add trap); bit-exact
                                v_su := (not v_sd(14)) & unsigned(v_sd(13 downto 0));
                                v_so := resize(v_su(14 downto 8), 9) + resize(v_su(14 downto 9), 9);
                                o_slope <= signed(v_so) - to_signed(96, 9);
                            when 5 => o_zone  <= resize(shift_right(v_sd, 6), 10);
                            when 6 => o_weave <= resize(shift_right(v_sd, 6), 10);
                            when others => o_bow <= resize(shift_right(v_sd, 4), 12);
                        end case;
                    when others => null;
                end case;
            end if;

            -- serial products (16 x 16, one add per clock): decode at D, operands pre-muxed at D + 1, load at
            -- D + 2, 16 iterations, product stable from D + 19 (stored at D + 20).  No zc decode sits on the
            -- multiplier's path.
            z_pre <= '0';
            if l_run = '1' then
                if l_t = 0 then z_sel <= to_unsigned(0, 4); z_pre <= '1';
                elsif l_t = 24 then z_sel <= to_unsigned(1, 4); z_pre <= '1';
                elsif l_t = 48 then z_sel <= to_unsigned(11, 4); z_pre <= '1'; end if;
            elsif s_zone = '1' then
                case to_integer(s_zc) is
                    when 638 => z_sel <= to_unsigned(2, 4);  z_pre <= '1';
                    when 662 => z_sel <= to_unsigned(3, 4);  z_pre <= '1';
                    when 686 => z_sel <= to_unsigned(4, 4);  z_pre <= '1';
                    when 710 => z_sel <= to_unsigned(5, 4);  z_pre <= '1';
                    when 734 => z_sel <= to_unsigned(6, 4);  z_pre <= '1';
                    when 758 => z_sel <= to_unsigned(7, 4);  z_pre <= '1';
                    when 782 => z_sel <= to_unsigned(8, 4);  z_pre <= '1';
                    when 806 => z_sel <= to_unsigned(9, 4);  z_pre <= '1';
                    when 830 => z_sel <= to_unsigned(10, 4); z_pre <= '1';
                    when others => null;
                end case;
            end if;
            z_ld <= z_pre;
            if z_pre = '1' then
                case to_integer(z_sel) is
                    when 0  =>                                                                              -- LFO phase
                        z_fa <= l_fc;
                        case to_integer(l_i) is
                            when 0 => z_fb <= to_unsigned(32, 16);
                            when 1 => z_fb <= to_unsigned(44, 16);
                            when 2 => z_fb <= to_unsigned(52, 16);
                            when 3 => z_fb <= to_unsigned(68, 16);
                            when 4 => z_fb <= to_unsigned(76, 16);
                            when 5 => z_fb <= to_unsigned(92, 16);
                            when 6 => z_fb <= to_unsigned(116, 16);
                            when others => z_fb <= to_unsigned(124, 16);
                        end case;
                    when 1  => z_fa <= resize(l_phc(14 downto 0), 16);                                     -- q (32768 - q)
                               z_fb <= to_unsigned(32768, 16) - resize(l_phc(14 downto 0), 16);
                    when 11 => z_fa <= resize(z_sh, 16);           z_fb <= resize(s_g5(12 downto 3), 16);   -- sh * K5
                    when 2  => z_fa <= resize(z_k3e, 16);          z_fb <= resize(not z_k3e, 16);           -- k (1023 - k)
                    when 3  => z_fa <= resize(z_bf25, 16);         z_fb <= resize(z_bt8, 16);               -- 25 |bow| * bt8
                    when 4  =>                                                                              -- slope
                        if z_p12e <= 512 then z_fa <= resize(z_p12e, 16); z_fb <= to_unsigned(3448, 16);
                        else z_fa <= resize(z_p12e - 512, 16); z_fb <= to_unsigned(7208, 16); end if;
                    when 5  => z_fa <= to_unsigned(698, 16);       z_fb <= unsigned(r_ex_q);                -- zone
                    when 6  => z_fa <= to_unsigned(2205, 16);      z_fb <= unsigned(r_ex_q);                -- channel gain
                    when 7  => z_fa <= to_unsigned(4522, 16);      z_fb <= unsigned(r_ex_q);                -- row step
                    when 8  => z_fa <= resize(z_dpv, 16);          z_fb <= resize(s_ys, 16);                -- x line step
                    when 9  => z_fa <= s_hsum(25 downto 10);       z_fb <= resize(c_rmn, 16);               -- field mean
                    when others => z_fa <= resize(z_wa, 16);       z_fb <= to_unsigned(4169, 16);           -- weave
                end case;
            end if;
            if z_ld = '1' then
                f_a <= z_fa; f_acc <= x"0000" & z_fb; f_n <= to_unsigned(16, 5);
            elsif f_n /= 0 then
                if f_acc(0) = '1' then v_hi := ('0' & f_acc(31 downto 16)) + ('0' & f_a);
                else v_hi := '0' & f_acc(31 downto 16); end if;
                f_acc <= v_hi & f_acc(15 downto 1);
                f_n <= f_n - 1;
            end if;

            if s_zone = '1' then
                case to_integer(s_zc) is
                    -- effective knobs (glide + LFO), clamped
                    when 630 =>
                        z_k3e  <= f_clamp10(signed(resize(s_g3(12 downto 3), 12)) + resize(o_split, 12));
                        z_k4e  <= f_clamp10(signed(resize(s_g4(12 downto 3), 12)) + resize(o_weave, 12));
                        z_p12e <= f_clamp10(signed(resize(s_gp(12 downto 3), 12)) + resize(o_slope, 12));
                        v_bf := o_bow + 256;
                        c_bn <= v_bf(11);
                        v_bf := abs(v_bf);
                        z_bfa <= unsigned(v_bf(10 downto 0));
                        z_ez <= o_zone;
                    when 631 =>
                        r_rc_a <= z_k3e(9 downto 2);
                        -- T20 = (66 k3e - 767) * 16: 0.3861 at the photo's 395, < 0 at 11, > 1 at 1013
                        v_t := shift_left(resize(z_k3e, 17), 6) + shift_left(resize(z_k3e, 17), 1);
                        v_ts := signed(resize(v_t, 22)) - to_signed(767, 22);
                        c_T20 <= shift_left(v_ts, 4);
                        z_d4 <= signed(resize(z_k4e, 11)) - to_signed(512, 11);
                        z_bf25 <= shift_left(resize(z_bfa, 15), 4) + shift_left(resize(z_bfa, 15), 3) + resize(z_bfa, 15);
                    when 632 =>
                        -- weave: |d| - 8 past the +-8 deadband
                        z_wn <= z_d4(10);
                        if z_d4 > -9 and z_d4 < 9 then
                            z_wz <= '1'; z_wa <= (others => '0');
                        elsif z_d4(10) = '1' then
                            z_wz <= '0'; v_s12 := -resize(z_d4, 12) - to_signed(8, 12); z_wa <= unsigned(v_s12(8 downto 0));
                        else
                            z_wz <= '0'; v_s12 := resize(z_d4, 12) - to_signed(8, 12); z_wa <= unsigned(v_s12(8 downto 0));
                        end if;
                    when 633 =>
                        c_rg <= unsigned(r_rc_q(12 downto 3));
                        r_rc_a <= not z_k3e(9 downto 2);
                    when 634 =>
                        if c_rg > 128 then c_rt <= to_unsigned(128, 10); else c_rt <= c_rg; end if;
                    when 635 =>
                        c_rm <= unsigned(r_rc_q(12 downto 3));
                    when 658 => z_bt8 <= f_acc(17 downto 10);
                    when 682 => c_bm <= f_acc(22 downto 16);
                    when 706 =>
                        if z_p12e <= 512 then
                            c_s <= signed(resize(f_acc(20 downto 9), 14)) - to_signed(1720, 14);
                        else
                            c_s <= signed(resize(f_acc(21 downto 10), 14)) + to_signed(1728, 14);
                        end if;
                        r_ex_a <= unsigned(z_ez(7 downto 0));
                    when 707 =>
                        c_sn <= c_s(13);
                        v_cs := abs(c_s);
                        c_sm <= unsigned(v_cs(12 downto 0));
                    when 730 =>
                        if z_ez(9) = '1' then c_Z <= f_acc(26 downto 16); else c_Z <= f_acc(25 downto 15); end if;
                        r_ex_a <= s_g1(10 downto 3);                -- (k1 - 512) mod 256
                    when 754 =>
                        -- K12 = 2205 * exp2 >> (17 - e1 >> 8)
                        case s_g1(12 downto 11) is                  -- (k1 - 512) >> 8 = -2 .. 1
                            when "00"   => c_K <= resize(f_acc(30 downto 19), 12);
                            when "01"   => c_K <= f_acc(29 downto 18);
                            when "10"   => c_K <= f_acc(28 downto 17);
                            when others => c_K <= f_acc(27 downto 16);
                        end case;
                        r_ex_a <= s_g2(10 downto 3);
                    when 778 =>
                        case s_g2(12 downto 11) is
                            when "00"   => z_dpv <= resize(f_acc(31 downto 17), 15);
                            when "01"   => z_dpv <= f_acc(30 downto 16);
                            when "10"   => z_dpv <= f_acc(29 downto 15);
                            when others => z_dpv <= f_acc(28 downto 14);
                        end case;
                    when 802 => c_dps <= f_acc(24 downto 8);
                    when 826 =>
                        -- the camera's field mean (a8 per cell) x 19/16, saturated: the silhouette level
                        if f_acc(27 downto 25) /= "000" then c_mb <= (others => '1');
                        else c_mb <= f_acc(24 downto 16); end if;
                    when 828 =>
                        -- the per-pixel row bend's level: c_mb x 7/8 = the field mean x 1.04
                        c_lvl <= c_mb - shift_right(c_mb, 3);
                    when 850 =>
                        if z_wz = '1' then
                            c_fp <= resize(o_flow, 16); c_fn <= resize(o_flow, 16);
                        elsif z_wn = '1' then
                            c_fp <= resize(o_flow, 16) - signed(resize(f_acc(21 downto 10), 16));
                            c_fn <= resize(o_flow, 16) + signed(resize(f_acc(21 downto 10), 16));
                        else
                            c_fp <= resize(o_flow, 16) + signed(resize(f_acc(21 downto 10), 16));
                            c_fn <= resize(o_flow, 16) - signed(resize(f_acc(21 downto 10), 16));
                        end if;
                    when 852 =>
                        c_psi0 <= to_signed(-1394186, 26) + shift_left(resize(o_roll, 26), 6);
                        if s_harv = '1' then
                            c_hm <= unsigned(to_signed(57, 8) + o_hue);
                            c_hg <= unsigned(to_signed(-46, 8) - o_hue);
                        else
                            c_hm <= unsigned(o_hue);
                            c_hg <= unsigned(-o_hue);
                        end if;
                    when others => null;
                end case;
            end if;

            s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop
                s_gav_sr(i) <= s_gav_sr(i - 1);
            end loop;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start 2/3 clocks after the source's avid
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
                g_cnt  <= (others => '0');
            elsif g_avid = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = g_wm1 or g_hsr = '1' then
                    g_avid <= '0';
                end if;
            end if;
        end if;
    end process p_gavid;
    g_start <= '1' when (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') else '0';

    ---------------------------------------------------------------------------
    -- Source side (the camera moves geometry only): oscillator or camera luma
    -- ((Y >> 2) - 16), summed over 8-pixel cells.  The update pipeline (one
    -- cell every 8 clocks, U0 .. U7), per cell and line:
    --   A  += (2 sum - A) >> BV        a vertical one-pole (Q4): 1/32 (1080p),
    --                                  1/16, 1/8 (SD) per line (A store)
    --   d  = (A >> 4) - level          level = the field before's mean x 19/16:
    --                                  AC coupled, a black input gives d = 0;
    --                                  clipped +-15
    --   B  follows -(d * K6/4 >> 5) (linear in K6; dark cells push positive),
    --        rising by 8, falling by 1 .. 4 per line by mode (the fall is the
    --        row fold limit)                             (B store)
    -- Pixel side: the line above's B read 4 cells ahead (8 at 1080), held past
    -- the line's last cell; one horizontal one-pole (1/32 per pixel, 1/64 at
    -- 1080), each step clipped to +-48 (720p) / 32 (1080, SD): the channel
    -- fold limit; loaded in the blanking.  T' = -5/16 hb (the channel
    -- bend, Q4 px); hbo = hb x 2^(K2 octave): pc' = 24 hbo (the row phase
    -- push), m9 = 9 hbo / 2^11 where hbo > 0 (the magenta rows' swell, in
    -- 2^11 threshold steps); offset forms, so no signed self-adds.  Every
    -- filter decays, so none needs a resync.
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l  : unsigned(7 downto 0);
        variable v_s  : unsigned(7 downto 0);
        variable v_d  : signed(12 downto 0);
        variable v_h  : signed(9 downto 0);
        variable v_p  : unsigned(11 downto 0);
        variable v_bo : signed(7 downto 0);
        variable v_eb, v_ec : signed(8 downto 0);
        variable v_pb : signed(13 downto 0);
        variable v_st : signed(8 downto 0);
        variable v_ho : signed(15 downto 0);
        variable v_hu : unsigned(12 downto 0);
        variable v_bu : unsigned(15 downto 0);
        variable v_hp : unsigned(14 downto 0);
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
            s_lav <= data_in.avid;
            s_lc  <= s_wcol(2 downto 0);

            -- the per-pixel row bend (v0.3.0), R1 .. R7 from the sample: s_lin holds pixel x after edge t0 + x and
            -- stage 7 reads s_pcx after edge t0 + 8 + x (t0 + 9 + x on the other avid parity), which then holds the
            -- term of pixels x - 2 .. x + 1 (x - 1 .. x + 2): the box is centred half a pixel off.  A black input
            -- gives level 0, box 0: no bend (the photo).
            -- R1: pairs
            s_lq  <= s_lin;
            s_ls2 <= resize(s_lin, 9) + resize(s_lq, 9);
            -- R2: four
            s_l2a <= s_ls2; s_l2b <= s_l2a;
            s_ls4 <= resize(s_ls2, 10) + resize(s_l2b, 10);
            -- R3: d4 = 4 level - box (Q2; + where the picture is darker than the level)
            s_rd <= signed(shift_left(resize(c_lvl, 12), 2)) - signed(resize(s_ls4, 12));
            -- R4: clipped +-255
            if s_rd > 255 then s_rc <= to_signed(255, 9);
            elsif s_rd < -255 then s_rc <= to_signed(-255, 9);
            else s_rc <= s_rd(8 downto 0); end if;
            -- R5: d4 x K6/16 partials (signed x 3-bit slices of K6/16)
            s_rpl <= s_rc * signed('0' & c_kc(4 downto 2));
            s_rph <= s_rc * signed('0' & c_kc(7 downto 5));
            -- R6: p = d4 K6/16 (|p| <= 16065)
            s_rp <= resize(s_rpl, 16) + shift_left(resize(s_rph, 16), 3);
            -- R7: + 64 p (Q20 row phase, |64 p| <= 1028160; dark pushes the rows the same way as the smoothed
            -- bend) on the smoothed row push (its offset form, 786432 + 24 hbo)
            s_pcx <= signed(resize(s_pc, 23)) + shift_left(resize(s_rp, 23), 6);
            if data_in.avid = '1' then
                s_wcol  <= s_wcol + 1;
                s_la_ra <= s_wcol(10 downto 3) + 1;
            else
                s_wcol  <= (others => '0');
                s_la_ra <= (others => '0');
            end if;
            -- the B store's port: the update's own-cell read at U4, else the pixel stream's cell
            if s_f4 = '1' then
                s_lb_ra <= s_ucell; s_rk <= '0';
            elsif data_in.avid = '1' then
                s_lb_ra <= s_wcol(10 downto 3) + c_ka; s_rk <= '1';
            else
                s_lb_ra <= resize(c_ka, 8); s_rk <= '1';
            end if;
            s_rk2 <= s_rk;
            if s_lb_ra > c_last then s_pok <= '0'; else s_pok <= '1'; end if;

            -- U0: sum eight; at the eighth, the cell's old A (read a cell ahead)
            s_f1 <= '0';
            if s_lav = '0' then
                s_curA <= unsigned(s_la_q);
            else
                if s_lc = 0 then s_acc <= resize(s_lin, 11); else s_acc <= s_acc + s_lin; end if;
                if s_lc = 7 then
                    s_sum8 <= s_acc + s_lin;
                    s_oldA <= s_curA;
                    s_curA <= unsigned(s_la_q);
                    s_f1   <= '1';
                end if;
            end if;
            -- U1: A += (2 sum - A) >> BV (Q4: a8 = A >> 4)
            v_d := signed(resize(s_sum8 & '0', 13)) - signed(resize(s_oldA, 13));
            case c_bv is
                when "11"   => v_d := shift_right(v_d, 5);
                when "10"   => v_d := shift_right(v_d, 4);
                when others => v_d := shift_right(v_d, 3);
            end case;
            v_d := signed(resize(s_oldA, 13)) + v_d;
            s_newA <= unsigned(v_d(11 downto 0));
            s_f2 <= s_f1;
            -- U2: A to the store
            s_la_we <= s_f2;
            s_la_wa <= s_ucell;
            s_la_wd <= std_logic_vector(s_newA);
            s_f3 <= s_f2;
            -- U3: the field sum of a8 (cleared in the zone after the mean's product); d = a8 - level, clipped +-15
            if e_zk = '1' then
                s_hsum <= (others => '0');
            elsif s_f3 = '1' then
                s_hsum <= s_hsum + s_newA(11 downto 4);
            end if;
            v_h := signed(resize(s_newA(11 downto 4), 10)) - signed(resize(c_mb, 10));
            if v_h > 15 then
                s_sdm <= to_unsigned(15, 4); s_sdn <= '0';
            elsif v_h < -15 then
                s_sdm <= to_unsigned(15, 4); s_sdn <= '1';
            elsif v_h(9) = '1' then
                v_h := -v_h; s_sdm <= unsigned(v_h(3 downto 0)); s_sdn <= '1';
            else
                s_sdm <= unsigned(v_h(3 downto 0)); s_sdn <= '0';
            end if;
            s_f4 <= s_f3;
            -- U4: |d| x kc partials
            s_mpl <= s_sdm(1 downto 0) * c_kc;
            s_mph <= s_sdm(3 downto 2) * c_kc;
            s_sn4 <= s_sdn;
            s_f5 <= s_f4;
            -- U5: the target -Sk = -+(|d| kc >> 5) (dark cells push positive)
            v_p := resize(s_mpl, 12) + shift_left(resize(s_mph, 12), 2);
            if s_sn4 = '1' then s_tk <= signed(resize(v_p(11 downto 5), 8));
            else s_tk <= -signed(resize(v_p(11 downto 5), 8)); end if;
            s_f6 <= s_f5;
            -- U6: B slews to the target on the cell's old B (the U4 read): up by 8, down by DB a line; U7: write
            v_bo := signed(s_lb_q);
            v_eb := resize(s_tk, 9) - resize(v_bo, 9);
            if v_eb > 8 then v_ec := to_signed(8, 9);
            elsif v_eb < -signed(resize(c_db, 9)) then v_ec := -signed(resize(c_db, 9));
            else v_ec := v_eb; end if;
            s_lb_we <= s_f6;
            s_lb_wa <= s_ucell;
            s_lb_wd <= std_logic_vector(v_bo + v_ec(7 downto 0));
            if g_avr = '1' then
                s_ucell <= (others => '0');
            elsif s_f6 = '1' then
                s_ucell <= s_ucell + 1;
            end if;

            -- pixel side: the line above's B at the read-ahead cell (latched once per cell, every clock in the
            -- blanking), held past the line's last cell
            if s_rk2 = '1' and s_pok = '1' and (s_lav = '0' or s_lc = 3) then
                s_vb <= signed(s_lb_q);
            end if;
            -- one horizontal one-pole (1/32 a pixel, 1/64 at 1080), each step slew-limited to +-48 (720p), +-32
            -- (1080, SD) so a channel edge never folds (T moves at most 0.63 x u's own slope, 0.31 at SD);
            -- held over the line's last pixels (the first 15 clocks of the blanking), then settled on the next
            -- line's first value
            if s_lav = '1' then s_bk <= (others => '0'); elsif s_bk /= 15 then s_bk <= s_bk + 1; end if;
            if s_lav = '0' then
                if s_bk = 15 then s_hb <= shift_left(resize(s_vb, 13), 5); end if;
            else
                v_pb := shift_left(resize(s_vb, 14), 5) - resize(s_hb, 14);
                if c_half = '1' then v_st := resize(v_pb(13 downto 6), 9); else v_st := v_pb(13 downto 5); end if;
                if c_l48 = '1' then
                    if v_st(8) = '0' and (v_st(7 downto 6) /= "00" or (v_st(5 downto 4) = "11" and v_st(3 downto 0) /= "0000")) then
                        v_st := to_signed(48, 9);
                    elsif v_st(8) = '1' and (v_st(7 downto 6) /= "11" or v_st(5 downto 4) = "00") then
                        v_st := to_signed(-48, 9);
                    end if;
                else
                    if v_st(8) = '0' and v_st(7 downto 5) /= "000" then v_st := to_signed(32, 9);
                    elsif v_st(8) = '1' and v_st(7 downto 5) /= "111" then v_st := to_signed(-32, 9); end if;
                end if;
                s_hb <= s_hb + resize(v_st, 13);
            end if;
            -- the bends (offset forms): the channels from hb, the rows and the swell from hb x 2^(K2 octave)
            v_hu := unsigned(s_hb(12) & not std_logic_vector(s_hb(11 downto 0)));           -- 4095 - hb
            s_T  <= resize(v_hu(12 downto 2), 12) + resize(v_hu(12 downto 4), 12);         -- 5/16 (4095 - hb)
            case c_oct is
                when "00"   => v_ho := resize(s_hb, 16);
                when "01"   => v_ho := shift_left(resize(s_hb, 16), 1);
                when "10"   => v_ho := shift_left(resize(s_hb, 16), 2);
                when others => v_ho := shift_left(resize(s_hb, 16), 3);
            end case;
            v_bu := unsigned(not v_ho(15) & std_logic_vector(v_ho(14 downto 0)));          -- hbo + 32768
            s_pc <= shift_left(resize(v_bu, 21), 4) + shift_left(resize(v_bu, 21), 3);    -- 24 hbo + 786432
            if v_ho(15) = '0' then v_hp := unsigned(v_ho(14 downto 0)); else v_hp := (others => '0'); end if;
            s_m9 <= resize(v_hp(14 downto 8), 8) + resize(v_hp(14 downto 11), 8);          -- 9 max(hbo, 0) / 2^11
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- Line engine: kicked at each line start (and once in the zone for line
    -- 0), computes the NEXT line: Sy = U0 +- |vy - 540| * |s| (one serial
    -- product, result at load + 17) and the row phase psi = psi0 + j dpsi
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_d : signed(19 downto 0);
        variable v_p : unsigned(15 downto 0);
        variable v_hi : unsigned(18 downto 0);
    begin
        if rising_edge(clk) then
            e_zk <= '0';
            if s_zone = '1' and s_zc = 900 then e_zk <= '1'; end if;

            if e_zk = '1' then
                e_vy  <= (others => '0');
                e_lc  <= (others => '0');
                e_psi <= c_psi0;
            elsif g_start = '1' then
                e_vy  <= e_vy + resize(s_ys, 19);
                e_lc  <= (others => '0');
                e_psi <= e_psi + signed(resize(c_dps, 26));
            elsif e_lc /= 255 then
                e_lc <= e_lc + 1;
            end if;

            -- serial |dv| * |s| (13 iterations, one 19-bit add per clock)
            if m_n /= 0 then
                if m_acc(0) = '1' then v_hi := ('0' & m_acc(30 downto 13)) + ('0' & m_a);
                else v_hi := '0' & m_acc(30 downto 13); end if;
                m_acc <= v_hi & m_acc(12 downto 1);
                m_n <= m_n - 1;
            end if;

            case to_integer(e_lc) is
                when 1 =>
                    v_d := signed(resize(e_vy, 20)) - to_signed(138240, 20);
                    e_neg <= v_d(19);
                    v_d := abs(v_d);
                    e_dq <= unsigned(v_d(17 downto 0));
                when 2 =>
                    m_a <= e_dq; m_acc <= resize(c_sm, 31); m_n <= to_unsigned(13, 4);
                    if s_fold = '1' then e_sn <= c_sn; else e_sn <= c_sn xor e_neg; end if;
                when 19 =>
                    v_p := resize(m_acc(30 downto 16), 16);
                    if e_sn = '1' then n_sy <= to_signed(2368, 17) - signed(resize(v_p, 17));
                    else n_sy <= to_signed(2368, 17) + signed(resize(v_p, 17)); end if;
                when others => null;
            end case;
        end if;
    end process p_line;

    ---------------------------------------------------------------------------
    -- Beam (stage 1): x in h units, line parity; line constants at the line start
    ---------------------------------------------------------------------------
    p_beam : process(clk)
    begin
        if rising_edge(clk) then
            if e_zk = '1' then b_yp <= '1'; end if;
            if g_start = '1' then
                b_hx  <= s_x0;
                b_yp  <= not b_yp;
                l_sy  <= n_sy;
                l_psi <= e_psi;
            elsif g_avid = '1' then
                b_hx <= b_hx + s_xs;
            end if;
        end if;
    end process p_beam;

    ---------------------------------------------------------------------------
    -- Pixel path
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_upx : signed(13 downto 0);
        variable v_zd  : signed(14 downto 0);
        variable v_n8, v_n7, v_n6 : std_logic;
        variable v_r   : signed(21 downto 0);
        variable v_te  : signed(22 downto 0);
        variable v_ph  : signed(22 downto 0);
        variable v_a   : signed(22 downto 0);
        variable v_ad  : signed(12 downto 0);
        variable v_cr  : signed(10 downto 0);
        variable v_g0  : signed(12 downto 0);
        variable v_sh  : unsigned(20 downto 0);
        variable v_th  : signed(26 downto 0);
        variable v_dt  : signed(26 downto 0);
        variable v_ix  : unsigned(9 downto 0);
        variable v_dd  : unsigned(1 downto 0);
        variable v_cb  : signed(17 downto 0);
        variable v_typ : unsigned(1 downto 0);
        variable v_z   : std_logic;
    begin
        if rising_edge(clk) then
            -- 2: dx from the funnel centre (973 px = 1946 h)
            p2_dx <= signed(resize(b_hx, 13)) - to_signed(1946, 13);
            -- 3: |dx|, side
            v_ad := abs(p2_dx);
            p3_adx <= unsigned(v_ad(11 downto 0));
            p3_lf  <= p2_dx(12);
            -- 4: the tip floor (10.5 px = 21 h); bow distance in px
            if p3_adx < 21 then p4_at <= to_unsigned(21, 12); else p4_at <= p3_adx; end if;
            p4_bpx <= p3_adx(10 downto 1);
            p4_lf  <= p3_lf;
            -- 5: x term (Q4 px), left gain 1 - 1/64, right 1 + 1/64; bow partials
            if p4_lf = '1' then
                p5_ax <= shift_left(resize(p4_at, 16), 3) - shift_right(resize(p4_at, 16), 3);
            else
                p5_ax <= shift_left(resize(p4_at, 16), 3) + shift_right(resize(p4_at, 16), 3);
            end if;
            p5_bl <= p4_bpx * c_bm(3 downto 0);
            p5_bh <= p4_bpx * c_bm(6 downto 4);
            -- 6: u = x term + the line's y term; bow
            p6_u   <= signed(resize(p5_ax, 18)) + resize(l_sy, 18);
            p6_bow <= resize(p5_bl, 18) + shift_left(resize(p5_bh, 18), 4);
            -- 7: camera bends (offset forms: the line constants carry -1280 and -786432); threshold with the bow
            p7_u   <= p6_u + signed(resize(s_T, 18));
            p7_psi <= l_psi + resize(s_pcx, 26);
            p7_m9  <= s_m9;
            if c_bn = '1' then
                p7_te <= c_T20 - signed(shift_left(resize(p6_bow, 22), 1));
            else
                p7_te <= c_T20 + signed(shift_left(resize(p6_bow, 22), 1));
            end if;
            -- 8: knee distance, zone, row phase (folded at 2^20), top-row flag and distance (>> 11, saturated)
            v_upx := resize(shift_right(p7_u, 4), 14);
            p8_d  <= to_signed(710, 15) - resize(v_upx, 15);
            -- zone: upx > Z  (d = upx - Z - 1 >= 0)
            v_zd := resize(v_upx, 15) + (not signed(resize(c_Z, 15)));
            if v_zd(14) = '0' and s_one = '0' then p8_zone <= '1'; else p8_zone <= '0'; end if;
            -- the snap window: |d| within 256 / 128 / 64 / 32 px by K1's quarter (about a third of the narrowest
            -- channel there, and wider than 3/32 of the widest)
            if v_zd(14 downto 8) = "0000000" or v_zd(14 downto 8) = "1111111" then v_n8 := '1'; else v_n8 := '0'; end if;
            v_n7 := v_n8 and (v_zd(7) xnor v_zd(14));
            v_n6 := v_n7 and (v_zd(6) xnor v_zd(14));
            case s_g1(12 downto 11) is
                when "00"   => p8_nr <= v_n8;
                when "01"   => p8_nr <= v_n7;
                when "10"   => p8_nr <= v_n6;
                when others => p8_nr <= v_n6 and (v_zd(5) xnor v_zd(14));
            end case;
            p8_phi <= (not p7_psi(20)) & unsigned(p7_psi(19 downto 0));
            if p7_psi < to_signed(1048576, 26) and p7_psi < resize(p7_te, 26) then p8_top <= '1'; else p8_top <= '0'; end if;
            v_dt := resize(p7_te, 27) - resize(p7_psi, 27);
            if v_dt(26) = '1' then p8_dt <= (others => '0');
            elsif v_dt(25 downto 21) /= "00000" then p8_dt <= (others => '1');
            else p8_dt <= unsigned(v_dt(20 downto 11)); end if;
            p8_u <= p7_u; p8_te <= p7_te;
            -- the magenta rows' swell (2^11 steps), at most half the plain Te (a green row never shrinks below
            -- half), none where Te < 0 (the top row and its distance keep the plain Te)
            if p7_te(21) = '1' then p8_m9 <= (others => '0');
            elsif resize(p7_m9, 9) > unsigned(p7_te(20 downto 12)) then p8_m9 <= unsigned(p7_te(19 downto 12));
            else p8_m9 <= p7_m9; end if;
            -- 9: knee address; triangle r = |phi - 2^20|
            if p8_d < 0 then r_kn_a <= (others => '0');
            elsif p8_d > 1023 then r_kn_a <= (others => '1');
            else r_kn_a <= unsigned(p8_d(9 downto 0)); end if;
            v_r := signed(resize(p8_phi, 22)) - to_signed(1048576, 22);
            v_r := abs(v_r);
            p9_r <= unsigned(v_r(20 downto 0));
            -- the swollen threshold; the magenta distance cap where swollen: the plain row's largest distance
            -- (2^20 - Te) >> 11 (ramp: >> 10), less one where Te is a multiple of the step (no new ramp steps)
            p9_te <= (p8_te(21 downto 11) - signed(resize(p8_m9, 11))) & p8_te(10 downto 0);
            if p8_m9 /= 0 then p9_sw <= '1'; else p9_sw <= '0'; end if;
            if p8_te(20) = '1' then p9_dx <= (others => '0');
            elsif s_ramp = '1' then p9_dx <= unsigned(not p8_te(19 downto 10));
            else p9_dx <= '0' & unsigned(not p8_te(19 downto 11)); end if;
            p9_u <= p8_u; p9_phi <= p8_phi; p9_dt <= p8_dt;
            p9_zone <= p8_zone; p9_top <= p8_top; p9_nr <= p8_nr;
            -- 10: family; distances past the threshold (triangle or ramp), >> 11
            v_te := resize(p9_te, 23);
            if signed(resize(p9_r, 23)) > v_te and p9_top = '0' then p10_mag <= '1'; else p10_mag <= '0'; end if;
            v_ph := signed(resize(p9_phi, 23));
            if s_ramp = '1' then
                v_a := to_signed(1048576, 23) - v_te - v_ph;
                p10_dm <= unsigned(v_a(20 downto 11));                 -- mod 2^21
                v_a := to_signed(1048576, 23) + v_te - v_ph;
                if v_a(22) = '1' then p10_dn <= (others => '0');
                elsif v_a(21) = '1' then p10_dn <= (others => '1');
                else p10_dn <= unsigned(v_a(20 downto 11)); end if;
            else
                v_a := signed(resize(p9_r, 23)) - v_te;
                p10_dm <= unsigned(v_a(20 downto 11));
                v_a := v_te - signed(resize(p9_r, 23));
                p10_dn <= unsigned(v_a(20 downto 11));
            end if;
            p10_dt <= p9_dt; p10_dx <= p9_dx; p10_sw <= p9_sw;
            p10_u <= p9_u; p10_zone <= p9_zone; p10_top <= p9_top; p10_nr <= p9_nr;
            -- 11: knee (fabric copy); the cell's distance and its family's 1 / T
            p11_kn <= unsigned(r_kn_q);
            if p10_top = '1' then p11_d <= p10_dt; p11_rc <= c_rt;
            elsif p10_mag = '1' then
                if p10_sw = '1' and p10_dm > p10_dx then p11_d <= p10_dx; else p11_d <= p10_dm; end if;
                p11_rc <= c_rm;
            else p11_d <= p10_dn; p11_rc <= c_rg; end if;
            p11_u <= p10_u; p11_zone <= p10_zone; p11_mag <= p10_mag; p11_nr <= p10_nr;
            -- 12: g = u + knee - 127.9 px (Q4); shade partials
            p12_g  <= p11_u + signed(resize(p11_kn, 18)) - to_signed(2046, 18);
            p12_sl <= p11_d * p11_rc(4 downto 0);
            p12_sh <= p11_d * p11_rc(9 downto 5);
            p12_zone <= p11_zone; p12_mag <= p11_mag; p12_nr <= p11_nr;
            -- 13: channel phase partials (g >> 4) * K12; shade = d * rc >> 7, saturated
            v_g0 := resize(shift_right(p12_g, 4), 13);
            p13_tl <= resize(v_g0 * signed('0' & c_K(5 downto 0)), 20);
            p13_th <= resize(v_g0 * signed('0' & c_K(11 downto 6)), 20);
            v_sh := resize(p12_sl, 21) + shift_left(resize(p12_sh, 21), 5);
            if v_sh(20 downto 15) /= "000000" then p13_sd <= (others => '1'); else p13_sd <= v_sh(14 downto 7); end if;
            p13_zone <= p12_zone; p13_mag <= p12_mag; p13_nr <= p12_nr;
            -- 14: channel phase (Q12 channels) = (g0 K12) >> 5
            v_th := resize(p13_tl, 27) + shift_left(resize(p13_th, 27), 6);
            p14_thr <= resize(shift_right(v_th, 5), 20);
            p14_sd <= p13_sd; p14_zone <= p13_zone; p14_mag <= p13_mag; p14_nr <= p13_nr;
            -- 15: + flow +- weave (the weave slides the two families apart)
            if p14_mag = '1' then p15_th <= p14_thr + resize(c_fp, 20);
            else p15_th <= p14_thr + resize(c_fn, 20); end if;
            if p14_mag = '1' then
                p15_zp <= z_p(1); p15_zo <= z_fo(1) and z_val(1) and not s_one; p15_zi <= z_fi(1) and z_val(1) and not s_one;
            else
                p15_zp <= z_p(0); p15_zo <= z_fo(0) and z_val(0) and not s_one; p15_zi <= z_fi(0) and z_val(0) and not s_one;
            end if;
            p15_nr <= p14_nr;
            p15_sd <= p14_sd; p15_zone <= p14_zone; p15_mag <= p14_mag;
            -- 16: zone snap; channel type
            v_z := p15_zone;
            if p15_nr = '1' and p15_th(12) = p15_zp then
                if p15_zo = '1' then v_z := '1'; elsif p15_zi = '1' then v_z := '0'; end if;
            end if;
            v_typ := v_z & p15_th(12);
            -- the snap latch: the field's first 0 -> 1 zone step between two pixels of a line, per family
            z_pz <= p15_zone; z_av <= s_gav_sr(13);
            if s_gav_sr(13) = '1' and z_av = '1' and p15_zone = '1' and z_pz = '0' then
                if p15_mag = '1' then
                    if z_seen(1) = '0' then
                        z_p(1) <= p15_th(12); z_seen(1) <= '1';
                        z_fo(1) <= f_snap_lo(p15_th(11 downto 7)); z_fi(1) <= f_snap_hi(p15_th(11 downto 7));
                    end if;
                else
                    if z_seen(0) = '0' then
                        z_p(0) <= p15_th(12); z_seen(0) <= '1';
                        z_fo(0) <= f_snap_lo(p15_th(11 downto 7)); z_fi(0) <= f_snap_hi(p15_th(11 downto 7));
                    end if;
                end if;
            end if;
            if s_zgo = '1' then z_val <= z_seen; z_seen <= "00"; end if;
            p16_typ <= v_typ;
            p16_fam <= p15_mag;
            p16_sd  <= p15_sd;
            -- (from here the signal names keep v0.1.0's stage numbers: p19_ .. p26_ / s_y27 sit at stages
            -- 17 .. 25, two earlier, since the camera tone's two stages are gone)
            -- 17: ramp index (2x2 ordered dither), ramp address
            -- x parity of the stage-16 pixel (0 at the line's first pixel)
            if s_gav_sr(14) = '1' then v_dd := b_yp & p19_xt; p19_xt <= not p19_xt;
            else v_dd := b_yp & '0'; p19_xt <= '0'; end if;
            case v_dd is
                when "00"   => v_ix := resize(p16_sd, 10);
                when "01"   => v_ix := resize(p16_sd, 10) + 2;
                when "10"   => v_ix := resize(p16_sd, 10) + 3;
                when others => v_ix := resize(p16_sd, 10) + 1;
            end case;
            if v_ix(9 downto 8) /= "00" then
                r_rp_a <= p16_fam & p16_typ & "111111";
            else
                r_rp_a <= p16_fam & p16_typ & v_ix(7 downto 2);
            end if;
            p19_fam <= p16_fam;
            -- 18: ramp ROM; 19: fabric copy
            p20_fam <= p19_fam;
            p21_w <= r_rp_q; p21_fam <= p20_fam;
            -- 20: hue turn (Harvest + the hue LFO, per family) -> sin / cos address
            if p21_fam = '1' then r_cs_a <= unsigned(p21_w(13 downto 6)) + c_hm;
            else r_cs_a <= unsigned(p21_w(13 downto 6)) + c_hg; end if;
            p22_y <= unsigned(p21_w(31 downto 22)); p22_c <= unsigned(p21_w(19 downto 14));
            -- 21: sin / cos ROM; 22: fabric copy
            p23_y <= p22_y; p23_c <= p22_c;
            p24_y <= p23_y; p24_c <= p23_c; p24_cs <= r_cs_q;
            -- 23: chroma partials C * cos, C * sin (C 6 bits, cos / sin +-32)
            p25_cl <= resize(signed('0' & p24_c(2 downto 0)) * signed(p24_cs(14 downto 8)), 12);
            p25_ch <= resize(signed('0' & p24_c(5 downto 3)) * signed(p24_cs(14 downto 8)), 12);
            p25_sl <= resize(signed('0' & p24_c(2 downto 0)) * signed(p24_cs(6 downto 0)), 12);
            p25_sh <= resize(signed('0' & p24_c(5 downto 3)) * signed(p24_cs(6 downto 0)), 12);
            p25_y <= p24_y;
            -- 24: Cb = (C cos + 2) >> 2, Cr = (C sin + 2) >> 2
            v_cb := resize(p25_cl, 18) + shift_left(resize(p25_ch, 18), 3) + to_signed(2, 18);
            p26_cb <= resize(shift_right(v_cb, 2), 11);
            v_cb := resize(p25_sl, 18) + shift_left(resize(p25_sh, 18), 3) + to_signed(2, 18);
            p26_cr <= resize(shift_right(v_cb, 2), 11);
            p26_y <= p25_y;
            -- 25: compose (u = Cr, v = Cb); black / neutral off the generated avid
            if s_gav_sr(22) = '1' then
                s_y27 <= p26_y;
                v_cr := p26_cr + to_signed(512, 11); s_u27 <= unsigned(v_cr(9 downto 0));
                v_cr := p26_cb + to_signed(512, 11); s_v27 <= unsigned(v_cr(9 downto 0));
            else
                s_y27 <= to_unsigned(64, 10); s_u27 <= to_unsigned(512, 10); s_v27 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- K5 Palette (v0.3.0, uniform Heirloom controls): steps 2..9 recolour the
    -- finished picture from C_KPAL (step & warm & tone band); Photo and
    -- Harvest pass it through.  Four clocks in every mode (stages 26..29);
    -- black off the generated avid, so the chroma box still snaps back in
    -- every blanking interval.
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
            -- 26: address; band = 1.25 (Y - 64) / 32 (0 .. 31), warm = U >= 512
            if s_y27 > 64 then v_d := s_y27 - 64; else v_d := (others => '0'); end if;
            v_e := resize(v_d, 11) + resize(v_d(9 downto 2), 11);
            if v_e(10) = '1' then kp_a <= s_pali(2 downto 0) & s_u27(9) & "11111";
            else kp_a <= s_pali(2 downto 0) & s_u27(9) & v_e(9 downto 5); end if;
            kp_y1 <= s_y27; kp_u1 <= s_u27; kp_v1 <= s_v27;
            -- 27: table read (p_kprom); 28: fabric copy
            kp_y2 <= kp_y1; kp_u2 <= kp_u1; kp_v2 <= kp_v1;
            kp_f <= kp_q;
            kp_y3 <= kp_y2; kp_u3 <= kp_u2; kp_v3 <= kp_v2;
            -- 29: the step's colour or the picture; black off the generated avid
            if s_gav_sr(26) = '0' then
                kp_yo <= to_unsigned(64, 10); kp_uo <= to_unsigned(512, 10); kp_vo <= to_unsigned(512, 10);
            elsif s_kpon = '1' then
                kp_yo <= unsigned(kp_f(15 downto 10)) & "0000";
                kp_uo <= unsigned(kp_f(9 downto 5)) & "00000";
                kp_vo <= unsigned(kp_f(4 downto 0)) & "00000";
            else
                kp_yo <= kp_y3; kp_uo <= kp_u3; kp_vo <= kp_v3;
            end if;
            s_bxh <= s_bxh(6 downto 0) & s_gav_sr(26);
        end if;
    end process p_kpal;

    ---------------------------------------------------------------------------
    -- Output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16 (two adjacent 8-sums),
    -- luma [1 2 1]/4, luma 13/16, the blanking gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_sc : unsigned(14 downto 0);
        variable v_sy : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- the running 8-sums snap back to neutral once 8 blank samples are in, so a glitched sample
            -- can't offset the chroma for good; s_csu8 / s_csv8 = kp_uo / kp_vo of 8 clocks before
            if s_bxh = "00000000" then
                s_boxu <= to_unsigned(4096, 14); s_boxv <= to_unsigned(4096, 14);
            else
                s_boxu <= s_boxu + kp_uo - s_csu8;
                s_boxv <= s_boxv + kp_vo - s_csv8;
            end if;
            s_boxud <= s_boxu; s_boxvd <= s_boxv;
            v_sc := resize(s_boxu, 15) + s_boxud; s_u33 <= v_sc(13 downto 4);
            v_sc := resize(s_boxv, 15) + s_boxvd; s_v33 <= v_sc(13 downto 4);
            s_y28 <= kp_yo; s_y29 <= s_y28; s_y30 <= s_y29; s_y31 <= s_y30; s_y32 <= s_y31; s_y33x <= s_y32;
            v_sy := resize(s_y31, 12) + shift_left(resize(s_y32, 12), 1) + resize(s_y33x, 12);
            s_yf33 <= v_sy(11 downto 2);
            -- 36: luma toward black (x 13/16); blanking gate
            if s_yf33 > 64 then v_dl := s_yf33 - 64; else v_dl := (others => '0'); end if;
            if s_gav_sr(33) = '1' then
                s_y34 <= s_yf33 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
                s_u34 <= s_u33; s_v34 <= s_v33;
            else
                s_y34 <= to_unsigned(64, 10); s_u34 <= to_unsigned(512, 10); s_v34 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    s_io_align_in.y       <= std_logic_vector(s_y34);
    s_io_align_in.u       <= std_logic_vector(s_u34);
    s_io_align_in.v       <= std_logic_vector(s_v34);
    s_io_align_in.hsync_n <= s_so(2);
    s_io_align_in.vsync_n <= s_so(1);
    s_io_align_in.field_n <= s_so(0);
    s_io_align_in.avid    <= s_gav_sr(C_LAT - 1);

    -- IO-align pad: video and syncs delayed together, so only the total
    -- latency changes (35 -> 36).
    p_io_align_pad : process(clk)
    begin
        if rising_edge(clk) then
            s_io_align_pad(0) <= s_io_align_in;
        end if;
    end process p_io_align_pad;

    data_out <= s_io_align_pad(0);

end architecture motley;
