-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Bobbin v0.3.0 -- Heirloom photo set 2, program 6, rebuilt from the photo WIN_20221124_23_13_07.
-- v0.3.0 (2026-12-15): uniform Heirloom controls (K4 Motion, K5 Palette 10 steps, S10 Columns, S11 default Osc).
--
-- The photo: black turned bulbs on blue posts, stacked in two columns, with an almond eye (yellow, olive,
-- magenta and cream slices, a dark pupil, blue arrowheads at its tips) on every second row between them,
-- ladders of cream / olive / maroon dashes, blue bars around the bulb rows and thin pinched bands, on a cream
-- ground.  The picture is a 2-D tiling drawn in tile coordinates:
--   across  u = (x - 520) mod 948 virtual px (half px here; u = 0 at the bulb axis, the eye axis at 462)
--   down    s = (y - 7) mod 522; yf = min(s, 522 - s) (Mirror) or s / 2 (Run), ve = 261 - yf, se = |s - 255|
--   columns 16 regions between 15 edges (base x K4 spread + pinch weight x profile(ve) x K3), merged so no
--           region is narrower than 12 px; each region is a solid, a ladder (dash bits of one line phase), a
--           quad (two dash bits) or a bar, with other inks in the eye zone, the lens and its core
--   eye     lids se / He < g(|dx|) (a parabola, S8 a diamond), the pupil, arrowheads, chevrons (edge terms)
--   bulb    half-width A + B f(yf / Hb) (the measured profile) x the bulb's camera latch, soft 28 px; the post
--   stack   the post / bulb / pupil inks change with absolute y (black block, magenta band, red mound, blue slab)
--
--   K1  Eye      lid half-height 6 .. 76 (the photo) .. 271 lines (exponential), the pupil follows
--   K2  Ladders  ladder pitch 0.35x .. 2.8x (exponential)
--   K3  Pinch    bipolar +-8 deadband: bands bowed out .. straight .. the photo .. 3x deep, with the chevrons
--   K4  Motion   depth of the LFO bank (bead travel, two ladder runs, blink, pupil, pinch breath, column
--                spread, mound level + ink tint)
--   K5  Palette  10 steps: Photo (cream) / Night (the cream and the dark inks swapped, a black ground) / Vega /
--                Ultra / Moss / Mint / Terra / Ember / Ocean / Gold (the shared steps recolour the finished
--                picture from C_KPAL by tone band and warm / cool)
--   K6  Camera   geometry only (no camera value reaches an ink, a level or a blend): the smoothed camera luma
--                minus the last field's mean, x a gain (0 .. 63, linear + a little square law): one tap T
--                (+-80 px) used three ways: a warp (every x-driven element slides sideways through a
--                slew-limited tracker), each bulb's width (latched per bulb where the line crosses its axis,
--                x (1 +- 1/2)) and the lid opening (a camera blink, per eye, smaller on tall lids)
--   S7  Tiling   Mirror / Run (sawtooth rows: half bulbs and half eyes)
--   S8  Lids     Lens / Diamond (straight lids, twice as tall and longer, pointed; the bulbs faceted)
--   S9  Ladders  Rungs / Barber (the tile x added into the dash phase: diagonal dashes)
--   S10 Columns  Photo / Narrow: the column edges' spread about the eye axis, the old K4 knob at 512 (1x) or
--                128 (0.70x: the stripes gather round the eye, cream margins open beside the bulbs); through
--                the knob's glide, the spread LFO on top
--   S11 Source   Video / Osc
--   P12 Lathe    0 straight black posts .. 50 % the photo .. 100 % bulbs swollen until they meet at the eyes
--
-- Engine: vblank-zone sequencer on one serial multiplier (shared glide, nine LFOs, field constants, the 15
-- spread column edges); a per-line engine on the same multiplier (eight products, the 15-edge merge into a
-- two-bank edge list, then the two camera bulb widths after the active part); a column walker (one
-- comparator) and per-pixel accumulators (no per-pixel multiply); ROMs for the lids, region patterns and a
-- 512-entry blend palette; the camera's one vertical pole per 8-px cell in block RAM (+ the first line's
-- copy) and one horizontal pole.  Virtual 1080-line coordinates (SD shows the centre 4:3).  Output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16 (8-sample delay in block RAM, per-line
-- resync), luma [1 2 1]/4 and x 13/16, blanking gate.  Colours in the hardware convention (u = Cr).
-- The K5 palette stage sits between the compose and the output conditioning (4 clocks; latency 24 -> 28).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.bobbin_pkg.all;
use work.all;

architecture bobbin of program_top is
    constant C_LAT : integer := 28;   -- = processing_delay_clks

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
    -- LFO increments per field: bead, run even, run odd, blink, pupil, pinch, spread, tint / level, tint y
    function f_inc(g : unsigned(3 downto 0)) return integer is
    begin
        case to_integer(g) is
            when 0      => return 57;
            when 1      => return 78;
            when 2      => return 98;
            when 3      => return 64;
            when 4      => return 105;
            when 5      => return 44;
            when 6      => return 37;
            when 7      => return 27;
            when others => return 54;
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
    -- one's complement |v| (-v - 1 for negative v)
    function f_oabs(v : signed) return unsigned is
        variable r : signed(v'length - 1 downto 0);
    begin
        r := v;
        if r(r'high) = '1' then r := not r; end if;
        return unsigned(r);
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
    -- 0 .. 7 from a signed value already shifted: negative -> 0, above 7 -> 7
    function f_clip7(v : signed) return unsigned is
    begin
        if v(v'high) = '1' then return to_unsigned(0, 3);
        elsif v > 7 then return to_unsigned(7, 3);
        else return unsigned(v(2 downto 0)); end if;
    end function;
    -- the folded 7-bit distance of one dash window: w = ph(15 + o .. 8 + o)
    function f_dist(ph : unsigned(19 downto 0); o : unsigned(2 downto 0)) return unsigned is
        variable w : unsigned(7 downto 0);
    begin
        case to_integer(o) is
            when 0      => w := ph(15 downto 8);
            when 1      => w := ph(16 downto 9);
            when 2      => w := ph(17 downto 10);
            when 3      => w := ph(18 downto 11);
            when others => w := ph(19 downto 12);
        end case;
        if w(7) = '1' then return not w(6 downto 0); else return w(6 downto 0); end if;
    end function;

    attribute no_rw_check : boolean;
    -- camera cell store: one vertical pole state per 8-pixel cell (32 x the cell sum, 16 bits); the top store
    -- keeps the first line's states (the pixel side of line 0 reads them: the main store still holds the last
    -- field's bottom).  The read port is shared (update at a cell's 7th pixel, else the pixel side's read-ahead);
    -- a cell is written ~5 clocks after its 8th pixel, never while it is read
    type t_ram is array (0 to 255) of std_logic_vector(15 downto 0);
    signal lb : t_ram := (others => (others => '0'));
    attribute no_rw_check of lb : signal is true;
    signal tp : t_ram := (others => (others => '0'));
    attribute no_rw_check of tp : signal is true;
    signal s_lb_wa, s_lb_ra : unsigned(7 downto 0) := (others => '0');
    signal s_lb_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal s_lb_we, s_tp_we : std_logic := '0';
    signal s_lb_q, s_tp_q : std_logic_vector(15 downto 0) := (others => '0');
    -- chroma box delay (written every clock at rc + 6, read rc)
    type t_cring is array (0 to 255) of std_logic_vector(15 downto 0);
    signal cru, crv : t_cring := (others => (others => '0'));
    attribute no_rw_check of cru : signal is true;
    attribute no_rw_check of crv : signal is true;
    signal r_cru, r_crv : std_logic_vector(15 downto 0) := (others => '0');
    signal s_csu8, s_csv8 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal rc : unsigned(7 downto 0) := (others => '0');
    -- the spread column edges E_i (written by the sequencer in the zone, read by the line engine)
    type t_cram is array (0 to 15) of std_logic_vector(15 downto 0);
    signal cram : t_cram := (others => (others => '0'));
    attribute no_rw_check of cram : signal is true;
    signal s_cr_wa, s_cr_ra : unsigned(3 downto 0) := (others => '0');
    signal s_cr_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal s_cr_we : std_logic := '0';
    signal r_crq   : std_logic_vector(15 downto 0) := (others => '0');
    -- merged edge list, two banks of 16 (pos 11 | region 4); the line engine writes one bank while the walker
    -- reads the other
    type t_eram is array (0 to 31) of std_logic_vector(15 downto 0);
    signal eram : t_eram := (others => (others => '0'));
    attribute no_rw_check of eram : signal is true;
    signal e_wa, w_ra : unsigned(4 downto 0) := (others => '0');
    signal e_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal e_we : std_logic := '0';
    signal e_q, e_qq : std_logic_vector(15 downto 0) := (others => '0');

    -- ROMs (registered address and data)
    signal r_ex_a  : unsigned(7 downto 0) := (others => '0');
    signal r_ex_q  : unsigned(15 downto 0) := (others => '0');
    signal r_lr_a  : unsigned(9 downto 0) := (others => '0');
    signal r_lr_q, r_lr_qq : unsigned(7 downto 0) := (others => '0');
    signal r_gl_a  : unsigned(8 downto 0) := (others => '0');
    signal r_gl_q  : std_logic_vector(8 downto 0) := (others => '0');
    signal r_oct_a : unsigned(6 downto 0) := (others => '0');
    signal r_oct_q : std_logic_vector(3 downto 0) := (others => '0');
    signal r_pat_a : unsigned(8 downto 0) := (others => '0');
    signal r_pat_q : std_logic_vector(2 downto 0) := (others => '0');
    signal r_pal_a : unsigned(8 downto 0) := (others => '0');
    signal r_pal_q : std_logic_vector(31 downto 0) := (others => '0');

    -- source side: oscillator lattice and the camera filters
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(10 downto 0) := (others => '0');   -- 11 bits: 2048 x 128 / x 96 = whole lattice periods
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_lav, s_f1, s_f2, s_first, s_ffirst : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    -- the vertical update (one stage per op: difference, shifted + clamped step, add), the cell / first flags
    signal s_curm, s_oldm, s_oldb, s_newm : unsigned(15 downto 0) := (others => '0');
    signal s_dvr  : signed(16 downto 0) := (others => '0');
    signal s_cellb, s_cellc : unsigned(7 downto 0) := (others => '0');
    signal s_firstb, s_firstc : std_logic := '0';
    signal s_f3 : std_logic := '0';
    signal s_pv, s_tsel : std_logic_vector(1 downto 0) := (others => '0');
    -- the pixel side: one horizontal pole, d = Lm - mean, d x kg (signed nibble partials), the tap
    signal s_lvm, s_hm1 : unsigned(15 downto 0) := (others => '0');
    signal s_dm  : signed(9 downto 0) := (others => '0');
    signal s_mlo : unsigned(9 downto 0) := (others => '0');
    signal s_mhi : signed(12 downto 0) := (others => '0');
    signal s_ms  : signed(15 downto 0) := (others => '0');
    -- the camera tap T = clip(d kg / 32, +-160) (floor): the warp target in h; the bulb latch takes
    -- clip(T / 2, +-63) (1/128 of hw2), the lid T / 2^(1 + lsh) (uv)
    signal s_tw  : signed(9 downto 0) := (others => '0');
    signal s_sum : unsigned(25 downto 0) := (others => '0');
    -- per-mode filter constants (field-latched from the timing ID): vertical pole shift 4 / 3 / 2 (bv; its
    -- step clamp 1024 / 2048 / 4096), horizontal pole shift 5 (1080) or 4 (bh5 = '0'), read-ahead 4 or 2 cells
    signal c_bv   : unsigned(1 downto 0) := "00";              -- 0: >> 4, 1: >> 3, 2: >> 2
    signal c_bh5  : std_logic := '1';
    signal c_cra  : unsigned(3 downto 0) := to_unsigned(4, 4);
    signal s_ncell : unsigned(7 downto 0) := to_unsigned(239, 8);

    -- timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_sd   : std_logic := '0';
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
    signal s_run, s_dia, s_brb, s_night, s_src : std_logic := '0';
    -- K5 Palette (10 steps, v0.3.0): 0 Photo, 1 Night (s_night), 2..9 the shared steps (s_kpon) through C_KPAL
    signal s_pali : unsigned(3 downto 0) := (others => '0');
    signal s_k5p  : unsigned(13 downto 0) := (others => '0');   -- K5 x 10: step = bits 13..10
    signal s_kpon : std_logic := '0';
    signal kp_a : unsigned(8 downto 0) := (others => '0');
    signal kp_q, kp_f : std_logic_vector(15 downto 0) := (others => '0');
    signal kp_y1, kp_y2, kp_y3, kp_yo : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal kp_u1, kp_u2, kp_u3, kp_uo : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal kp_v1, kp_v2, kp_v3, kp_vo : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- the serial multiplier (right-shifting accumulator), shared by the field sequencer (vblank zone) and the
    -- per-line engine
    signal f_a   : unsigned(19 downto 0) := (others => '0');
    signal f_b   : unsigned(15 downto 0) := (others => '0');
    signal f_acc : unsigned(35 downto 0) := (others => '0');
    signal s_vs  : unsigned(35 downto 0);                       -- the product with its sign (two's complement)
    signal z_fa  : unsigned(19 downto 0) := (others => '0');
    signal z_fb  : signed(16 downto 0) := (others => '0');      -- signed operand; |z_fb| loads f_b
    signal z_neg, z_sgn : std_logic := '0';
    signal z_mx  : unsigned(15 downto 0) := (others => '0');    -- 2^(e/256) Q12 from the ROM
    signal z_vs  : unsigned(10 downto 0) := (others => '0');    -- s_vs(28 downto 18), registered (LFO outputs)
    signal z_sel : unsigned(5 downto 0) := (others => '0');
    signal z_pre, z_ld : std_logic := '0';
    signal z_gp  : std_logic_vector(1 downto 0) := "00";
    signal z_gc  : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';
    signal s_fc  : unsigned(15 downto 0) := (others => '0');     -- field counter (LFO phase = fc * inc)
    signal z_ph  : unsigned(15 downto 0) := (others => '0');
    signal z_r   : unsigned(19 downto 0) := (others => '0');
    signal z_ke  : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal z_d   : signed(10 downto 0) := (others => '0');
    signal z_ne  : signed(10 downto 0) := (others => '0');      -- exponent for the next 2^(e/256) lookup
    signal z_esh : signed(2 downto 0) := (others => '0');
    signal z_s4  : unsigned(15 downto 0) := to_unsigned(4096, 16);

    -- field constants
    signal c_bead : signed(7 downto 0) := (others => '0');
    signal c_re, c_ro : signed(11 downto 0) := (others => '0');      -- ladder run depths (even, odd)
    signal c_px2  : signed(9 downto 0) := to_signed(38, 10);
    signal c_level : unsigned(10 downto 0) := to_unsigned(985, 11);
    signal c_tu, c_tv : signed(6 downto 0) := (others => '0');
    signal c_invhe : unsigned(15 downto 0) := to_unsigned(862, 16);
    signal c_invhp : unsigned(15 downto 0) := to_unsigned(2486, 16);
    signal c_g3   : signed(9 downto 0) := to_signed(48, 10);
    signal c_g2   : unsigned(12 downto 0) := to_unsigned(2731, 13);
    signal c_kbs  : unsigned(13 downto 0) := (others => '0');
    signal c_b0, c_kbw : unsigned(19 downto 0) := (others => '0');
    signal c_a2   : unsigned(7 downto 0) := (others => '0');
    signal c_b2   : unsigned(8 downto 0) := to_unsigned(282, 9);
    signal c_invhb : unsigned(8 downto 0) := to_unsigned(333, 9);
    signal c_kg   : unsigned(5 downto 0) := (others => '0');   -- camera gain K6 (3072 + K6) / 65536
    signal c_lsh  : unsigned(1 downto 0) := (others => '0');   -- lid tap extra shift (tall lids)
    signal c_mean : unsigned(7 downto 0) := (others => '0');
    signal c_u0   : unsigned(10 downto 0) := to_unsigned(856, 11);

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_start : std_logic := '0';

    -- per-line engine (the NEXT line's values) and the line registers
    signal e_yn   : unsigned(19 downto 0) := (others => '0');
    signal e_sq   : unsigned(17 downto 0) := to_unsigned(515 * 256, 18);
    signal pl_go, pl_run, pl_pre, pl_ld : std_logic := '0';
    signal pl_slot : unsigned(3 downto 0) := (others => '0');
    signal pl_ph  : unsigned(4 downto 0) := (others => '0');
    signal pl_s, pl_sb : unsigned(9 downto 0) := (others => '0');
    signal pl_sbs : signed(11 downto 0) := (others => '0');
    signal pl_y   : unsigned(10 downto 0) := (others => '0');
    signal pl_yf, pl_yfb, pl_se, pl_ve : unsigned(8 downto 0) := (others => '0');
    signal pl_m   : unsigned(6 downto 0) := (others => '0');
    signal pl_ez, pl_inner, pl_pup : std_logic := '0';
    signal pl_post, pl_bulb : unsigned(1 downto 0) := (others => '0');
    signal pl_tb  : signed(11 downto 0) := (others => '0');
    signal r_ta, r_ta2 : unsigned(11 downto 0) := (others => '0');
    signal r_plr1, r_plr2 : unsigned(7 downto 0) := (others => '0');
    signal r_ph0, r_phe, r_pho : unsigned(19 downto 0) := (others => '0');
    signal r_hw2  : unsigned(9 downto 0) := (others => '0');
    signal r_uv   : unsigned(8 downto 0) := (others => '0');
    signal r_wl2p : unsigned(7 downto 0) := (others => '0');
    signal r_plk, r_plr, r_psk : signed(9 downto 0) := (others => '0');
    -- the bulb products run after the line's active part (slots 12, 13): pl_go2 starts them
    signal pl_go2, g_avq1 : std_logic := '0';
    -- the edge loop pipeline and the merge
    signal ed_v0, ed_v1, ed_v2, ed_v3, ed_v4 : std_logic := '0';
    signal ed_i0, ed_i1, ed_i2, ed_i3, ed_i4 : unsigned(3 downto 0) := (others => '0');
    signal ed_t1, ed_t2 : signed(9 downto 0) := (others => '0');
    signal ed_e2 : signed(11 downto 0) := (others => '0');
    signal ed_t  : signed(10 downto 0) := (others => '0');
    signal ed_s  : signed(12 downto 0) := (others => '0');
    signal ed_e  : unsigned(10 downto 0) := (others => '0');
    signal m_first, r_hit, r_cset : std_logic := '0';
    signal m_lpos, m_lp24 : unsigned(10 downto 0) := (others => '0');
    signal m_lra, m_reg0, m_cnt, r_k0, r_rs : unsigned(3 downto 0) := (others => '0');
    signal r_c, r_e0 : unsigned(14 downto 0) := (others => '1');
    -- line registers (taken at the line start)
    signal l_bank, l_ez, l_inner, l_pup : std_logic := '0';
    signal l_post, l_bulb : unsigned(1 downto 0) := (others => '0');
    signal l_phe, l_pho : unsigned(11 downto 0) := (others => '0');
    signal l_hw2  : unsigned(9 downto 0) := (others => '0');
    signal l_uv   : unsigned(8 downto 0) := (others => '0');
    signal l_wl2p : unsigned(7 downto 0) := (others => '0');
    signal l_ta2  : unsigned(11 downto 0) := (others => '0');
    signal l_tb   : signed(11 downto 0) := (others => '0');
    signal l_reg0 : unsigned(3 downto 0) := (others => '0');
    signal l_e0   : unsigned(14 downto 0) := (others => '1');
    -- each bulb's half-width hw2 (1 + c / 128) for the next line (written by slots 12 / 13 after the line)
    signal l_hp0, l_hp1 : unsigned(10 downto 0) := (others => '0');

    -- warp tracker: tq (h) follows the warp target, +-xs at most every other pixel; t_st = the next pixel's
    -- step in h (0, xs or 2 xs)
    signal tq     : signed(9 downto 0) := (others => '0');
    signal t_mv   : std_logic := '0';
    signal t_st   : unsigned(3 downto 0) := to_unsigned(2, 4);
    -- stage 0: tile x accumulator and its wrap parity; stage 1: the barber phase (one step per pixel, the
    -- wrap's drop at the warped wrap); the bulb latches (per wrap parity); the walker (stage 1)
    signal a_u    : unsigned(10 downto 0) := (others => '0');
    signal a_wr, a_par, a_stp, a_gs1 : std_logic := '0';
    signal a_b    : unsigned(19 downto 0) := (others => '0');
    signal lat0, lat1, top0, top1 : signed(6 downto 0) := (others => '0');   -- top: line 0's copies
    signal l_first, l_fpend : std_logic := '0';                  -- the generated line is the field's first
    signal w_reg, w_cra : unsigned(3 downto 0) := (others => '0');
    signal w_cpos : unsigned(10 downto 0) := (others => '1');

    -- pixel path
    signal p1_dx2, p1_db2, p1_dp2 : signed(11 downto 0) := (others => '0');
    signal p2_b   : unsigned(11 downto 0) := (others => '0');
    signal p1_par, p2_par, p3_par : std_logic := '0';         -- the pixel's bulb (parity of its nearest wrap)
    signal p2_ph12 : unsigned(11 downto 0) := (others => '0');
    signal p2_reg, p3_reg, p4_reg, p5_reg, p6_reg, p7_reg, p8_reg : unsigned(3 downto 0) := (others => '0');
    signal p2_adx, p3_adx : unsigned(9 downto 0) := (others => '0');
    signal p2_adb, p3_adb, p4_adb, p5_adb, p2_adp : unsigned(9 downto 0) := (others => '0');
    signal p2_dpx : signed(11 downto 0) := (others => '0');
    signal p3_ph, p4_ph, p5_ph, p6_ph, p7_ph : unsigned(19 downto 0) := (others => '0');   -- bits 7..0 zero
    signal p3_adpx : unsigned(10 downto 0) := (others => '0');
    signal p3_td  : signed(7 downto 0) := (others => '0');
    signal p3_bar, p4_bar, p5_bar, p6_bar, p7_bar, p8_bar : std_logic := '0';
    signal p3_a1  : signed(12 downto 0) := (others => '0');
    signal p3_a2, p3_an : signed(11 downto 0) := (others => '0');
    signal p4_g   : unsigned(8 downto 0) := (others => '0');
    signal p4_uvb : signed(10 downto 0) := (others => '0');
    signal p4_wb  : signed(11 downto 0) := (others => '0');
    signal p4_apt : signed(11 downto 0) := (others => '0');
    signal p4_aa, p5_aa, p6_aa, p7_aa, p4_an, p5_an, p6_an, p7_an : unsigned(2 downto 0) := (others => '0');
    signal p5_z, p6_z, p7_z, p8_z, p9_z, p10_z, p11_z : unsigned(1 downto 0) := (others => '0');
    signal p5_wpos, p6_wpos : std_logic := '0';
    signal p5_wc  : signed(11 downto 0) := (others => '0');
    signal p6_abt : signed(12 downto 0) := (others => '0');
    signal p5_ap, p6_ap, p7_ap, p7_ab : unsigned(2 downto 0) := (others => '0');
    signal p7_oc  : std_logic_vector(3 downto 0) := (others => '0');
    signal p8_w0, p8_w1 : unsigned(6 downto 0) := (others => '0');
    signal p8_duty : unsigned(7 downto 0) := (others => '0');
    -- layering: use the pattern ink (or a fixed ink), the overlay ink code, the blend step
    signal p8_use, p9_use, p10_use, p11_use, p12_use : std_logic := '0';
    signal p8_fix, p9_fix, p10_fix, p11_fix, p12_fix : unsigned(2 downto 0) := (others => '0');
    signal p8_ib, p9_ib, p10_ib, p11_ib : unsigned(1 downto 0) := (others => '0');
    signal p8_kk, p9_kk, p10_kk, p11_kk : unsigned(2 downto 0) := (others => '0');
    signal p11_ink, p12_ink : unsigned(2 downto 0) := (others => '0');
    signal p12_lo : unsigned(4 downto 0) := (others => '0');
    signal p15_pal : std_logic_vector(29 downto 0) := (others => '0');
    signal p16_y  : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal p16_u, p16_v : unsigned(9 downto 0) := to_unsigned(512, 10);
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
    -- Block RAMs (collision-free) and ROMs
    ---------------------------------------------------------------------------
    p_lb : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_lb;

    -- the first line's states (written on line 0 with the main store, read at the main store's address)
    p_tp : process(clk)
    begin
        if rising_edge(clk) then
            s_tp_q <= tp(to_integer(s_lb_ra));
            if s_tp_we = '1' then tp(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_tp;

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

    -- written in the zone, read on the line engine's edge loop (never the same clock)
    p_cram : process(clk)
    begin
        if rising_edge(clk) then
            r_crq <= cram(to_integer(s_cr_ra));
            if s_cr_we = '1' then cram(to_integer(s_cr_wa)) <= s_cr_wd; end if;
        end if;
    end process p_cram;

    -- the edge list: the engine writes the bank the walker is not reading
    p_eram : process(clk)
    begin
        if rising_edge(clk) then
            e_q <= eram(to_integer(w_ra));
            if e_we = '1' then eram(to_integer(e_wa)) <= e_wd; end if;
            e_qq <= e_q;
        end if;
    end process p_eram;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_ex_q  <= unsigned(C_BB_EXP2(to_integer(r_ex_a)));
            r_lr_q  <= unsigned(C_BB_LROM(to_integer(r_lr_a)));
            r_lr_qq <= r_lr_q;
            r_gl_q  <= C_BB_GLEN(to_integer(r_gl_a));
            r_oct_q <= C_BB_OCT(to_integer(r_oct_a));
            r_pat_q <= C_BB_PAT(to_integer(r_pat_a));
            r_pal_q <= C_BB_PAL(to_integer(r_pal_a));
        end if;
    end process p_rom;

    s_vs <= (not f_acc) + 1 when z_sgn = '1' else f_acc;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, per-field sequencer: shared glide, then 63 serial
    -- products (32-clock slots: operands pre-muxed at phase 31, load at 0, 16
    -- steps, result at 20, LFO outputs at 21 from a registered copy, small
    -- preparation steps at 22..25).  Slots: 0..35 nine LFOs (phase, parabola,
    -- depth, one dependent product each), 36..44 ladders / lathe / mean,
    -- 48..62 the spread column edges.
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_ph  : unsigned(4 downto 0);
        variable v_sl  : unsigned(6 downto 0);
        variable v_gn  : unsigned(12 downto 0);
        variable v_k   : signed(11 downto 0);
        variable v_dk  : signed(10 downto 0);
        variable v_grp : integer range 0 to 15;
        variable v_st  : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            -- K5 x 10 (step = the top 4 bits), registered every clock, read in the per-field block
            s_k5p <= shift_left(resize(unsigned(registers_in(4)), 14), 3) + shift_left(resize(unsigned(registers_in(4)), 14), 1);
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

            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                s_ncell <= s_wmax(10 downto 3) - 1;
                if s_ys <= 384 then c_bv <= "00";
                elsif s_ys <= 576 then c_bv <= "01";
                else c_bv <= "10"; end if;
                if s_xsr = 2 then c_bh5 <= '1'; c_cra <= to_unsigned(4, 4);
                else c_bh5 <= '0'; c_cra <= to_unsigned(2, 4); end if;
                s_run   <= registers_in(6)(0);
                s_dia   <= registers_in(6)(1);
                s_brb   <= registers_in(6)(2);
                s_src   <= registers_in(6)(4);
                -- K5 Palette: ten steps (step = knob x 10 / 1024); a new step is taken only an eighth of a step
                -- (13 counts) inside it, the two ends excepted.  The label index the firmware loads at start
                -- (0 = Photo) reads as step 0.  The Night / shared flags follow the new step in the same field.
                v_st := s_pali;
                if s_k5p(13 downto 10) /= s_pali
                   and (s_k5p(9 downto 7) /= "000" or s_k5p(13 downto 10) = 0)
                   and (s_k5p(9 downto 7) /= "111" or s_k5p(13 downto 10) = 9) then
                    v_st := s_k5p(13 downto 10);
                end if;
                s_pali <= v_st;
                if v_st = 1 then s_night <= '1'; else s_night <= '0'; end if;
                if v_st >= 2 then s_kpon <= '1'; else s_kpon <= '0'; end if;
                s_xs    <= s_xsr;
                if s_xsr = 4 then
                    s_oxs <= to_unsigned(204, 9); s_sd <= '1'; c_u0 <= to_unsigned(1336, 11);
                elsif s_xsr = 3 then
                    s_oxs <= to_unsigned(153, 9); s_sd <= '0'; c_u0 <= to_unsigned(856, 11);
                else
                    s_oxs <= to_unsigned(102, 9); s_sd <= '0'; c_u0 <= to_unsigned(856, 11);
                end if;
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
                            when 3      =>                  -- S10 Columns: Photo = 512 (1x), Narrow = 128 (0.70x)
                                s_gm <= s_g4;
                                if registers_in(6)(3) = '1' then s_gr <= to_unsigned(128, 10);
                                else s_gr <= to_unsigned(512, 10); end if;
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
            v_grp := to_integer(z_sel(5 downto 2));

            -- slot j: z_sel = j decoded at phase 30 of period j + 1, operands pre-muxed at 31 (p_mul), product in
            -- period j + 2
            z_pre <= '0';
            if s_zone = '1' and v_ph = 30 and v_sl >= 1 and v_sl <= 63 then
                z_sel <= resize(v_sl - 1, 6); z_pre <= '1';
            end if;

            z_vs <= s_vs(28 downto 18);
            s_cr_we <= '0';
            if s_zone = '1' and v_sl >= 2 and v_sl <= 64 then
                if v_ph = 20 then
                    if z_sel < 36 then
                        case z_sel(1 downto 0) is
                            when "00" => z_ph <= f_acc(15 downto 0);
                            when "01" =>
                                if f_acc(35 downto 28) /= 0 then z_r <= to_unsigned(32767, 20);
                                else z_r <= resize(f_acc(28 downto 13), 20); end if;
                            when "11" =>
                                case v_grp is
                                    when 3 => z_ne <= f_neg(signed(s_vs(20 downto 10)));             -- -x1
                                    when 4 => c_invhe <= f_acc(27 downto 12);
                                    when 5 => c_g3 <= to_signed(48, 10) + signed(s_vs(19 downto 10));
                                    when 6 => z_ne <= signed(s_vs(20 downto 10));                    -- x4
                                    when 7 => c_invhp <= f_acc(25 downto 10);
                                    when 8 => c_kg <= f_acc(21 downto 16);                           -- gain
                                    when others => null;
                                end case;
                            when others => null;
                        end case;
                    elsif z_sel >= 48 then
                        s_cr_we <= '1'; s_cr_wa <= z_sel(3 downto 0);
                        s_cr_wd <= "0000" & std_logic_vector(to_signed(924, 12) + signed(s_vs(23 downto 12)));
                    else
                        case to_integer(z_sel) is
                            when 36 => z_ne <= f_neg(signed(s_vs(20 downto 10)));                   -- -x2
                            when 37 => c_g2 <= f_acc(24 downto 12);
                            when 38 => c_b0 <= f_acc(20 downto 1);
                            when 39 => c_kbw <= resize(c_kbs, 20) - f_acc(19 downto 0);
                            when 40 => c_a2 <= f_acc(16 downto 9);
                            when 41 =>
                                if s_gp(12) = '1' and s_gp(11 downto 3) /= 0 then
                                    c_b2 <= to_unsigned(282, 9) + f_acc(17 downto 9);
                                else
                                    c_b2 <= f_acc(17 downto 9);
                                end if;
                            when 42 => z_ne <= f_neg(signed(s_vs(19 downto 9)));                    -- -x12
                            when 43 => c_invhb <= f_acc(20 downto 12);
                            when 44 =>
                                if f_acc(35 downto 32) /= 0 then c_mean <= (others => '1');
                                else c_mean <= f_acc(31 downto 24); end if;
                            when others => null;
                        end case;
                    end if;
                end if;
                if v_ph = 21 then
                    r_ex_a <= unsigned(z_ne(7 downto 0)); z_esh <= z_ne(10 downto 8);
                    if z_sel < 36 and z_sel(1 downto 0) = "10" then
                        case v_grp is
                            when 0 => c_bead <= signed(z_vs(10 downto 3));
                            when 1 => c_re <= resize(signed(z_vs), 12);
                            when 2 => c_ro <= f_neg(resize(signed(z_vs), 12));
                            when 3 =>
                                v_k := signed(resize(s_g1(12 downto 3), 12)) + resize(signed(z_vs(10 downto 2)), 12);
                                z_ke <= f_clamp10(v_k);
                            when 4 => c_px2 <= to_signed(38, 10) + resize(signed(z_vs(10 downto 2)), 10);
                            when 5 =>
                                v_k := signed(resize(s_g3(12 downto 3), 12)) + resize(signed(z_vs(10 downto 2)), 12);
                                z_ke <= f_clamp10(v_k);
                            when 6 =>
                                v_k := signed(resize(s_g4(12 downto 3), 12)) + resize(signed(z_vs(10 downto 3)), 12);
                                z_ke <= f_clamp10(v_k);
                            when 7 =>
                                v_k := to_signed(985, 12) + resize(signed(z_vs(10 downto 3)), 12);
                                c_level <= unsigned(v_k(10 downto 0));
                                c_tu <= signed(z_vs(10 downto 4));
                            when others => c_tv <= signed(z_vs(10 downto 4));
                        end case;
                    end if;
                end if;
                if v_ph = 22 then
                    if z_sel < 36 and z_sel(1 downto 0) = "10" then
                        v_dk := resize(f_flip(z_ke), 11);
                        if v_grp = 3 then
                            z_d <= v_dk;
                        elsif v_dk > 8 then
                            z_d <= v_dk - 8;
                        elsif v_dk < -8 then
                            z_d <= v_dk + 8;
                        else
                            z_d <= (others => '0');
                        end if;
                    end if;
                    if z_sel = 38 then                  -- barber x step (g2 xs) / 2
                        if s_xs = 4 then c_kbs <= shift_left(resize(c_g2, 14), 1);
                        elsif s_xs = 3 then c_kbs <= resize(c_g2, 14) + resize(shift_right(c_g2, 1), 14);
                        else c_kbs <= resize(c_g2, 14); end if;
                    end if;
                    if z_sel = 40 then                  -- the lid tap's extra shift (tall lids: no fold)
                        if c_invhe >= 862 then c_lsh <= "00";
                        elsif c_invhe >= 431 then c_lsh <= "01";
                        else c_lsh <= "10"; end if;
                    end if;
                end if;
                if v_ph = 25 and z_sel = 27 then z_s4 <= z_mx; end if;
            end if;

            -- camera field sum reset (p_src), LFO field count: after the mean slot took the sum
            if s_zone = '1' and s_zc = 2100 then s_fc <= s_fc + 1; end if;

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
        variable v_e  : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            if z_pre = '1' then
                z_neg <= '0';
                if z_sel < 36 then
                    case z_sel(1 downto 0) is
                        when "00" =>
                            z_fa <= resize(s_fc, 20); z_fb <= to_signed(f_inc(z_sel(5 downto 2)), 17);
                        when "01" =>
                            z_fa <= resize(z_ph(14 downto 0), 20);
                            z_fb <= to_signed(32768, 17) - signed(resize(z_ph(14 downto 0), 17));
                        when "10" =>
                            z_fa <= z_r; z_fb <= signed(resize(s_g5(12 downto 3) & "000", 17));
                            z_neg <= z_ph(15);
                        when others =>
                            case to_integer(z_sel(5 downto 2)) is
                                when 3 =>
                                    if z_d(10) = '1' then z_fa <= to_unsigned(1873, 20);
                                    else z_fa <= to_unsigned(943, 20); end if;
                                    z_fb <= resize(z_d, 17);
                                when 4 => z_fa <= resize(z_mx, 20); z_fb <= to_signed(862, 17);
                                when 5 => z_fa <= to_unsigned(195, 20); z_fb <= resize(z_d, 17);
                                when 6 => z_fa <= to_unsigned(353, 20); z_fb <= resize(z_d, 17);
                                when 7 => z_fa <= resize(c_invhe, 20); z_fb <= to_signed(2954, 17);
                                when others =>      -- camera gain: k6 (3072 + k6)
                                    z_fa <= resize(s_g6(12 downto 3), 20); z_fb <= signed(resize("11" & s_g6(12 downto 3), 17));
                            end case;
                    end case;
                elsif z_sel >= 48 then
                    z_fa <= resize(z_s4, 20); z_fb <= resize(signed(C_BB_EBD(to_integer(z_sel(3 downto 0)))), 17);
                else
                    if s_gp(12) = '1' then v_e := '0' & s_gp(11 downto 3); else v_e := (others => '0'); end if;
                    case to_integer(z_sel) is
                        when 36 => z_fa <= to_unsigned(768, 20); z_fb <= resize(f_flip(s_g2(12 downto 3)), 17);
                        when 37 => z_fa <= resize(z_mx, 20); z_fb <= to_signed(2731, 17);
                        when 38 => z_fa <= resize(c_g2, 20); z_fb <= signed(resize(c_u0, 17));
                        when 39 => z_fa <= resize(c_g2, 20); z_fb <= to_signed(948, 17);
                        when 40 =>
                            z_fa <= to_unsigned(168, 20);
                            if s_gp(12) = '1' then z_fb <= (others => '0');
                            else z_fb <= to_signed(512, 17) - signed(resize(s_gp(12 downto 3), 17)); end if;
                        when 41 =>
                            if s_gp(12) = '1' and s_gp(11 downto 3) /= 0 then
                                z_fa <= to_unsigned(113, 20); z_fb <= signed(resize(v_e, 17));
                            else
                                z_fa <= to_unsigned(282, 20); z_fb <= signed(resize(s_gp(12 downto 3), 17));
                            end if;
                        when 42 => z_fa <= to_unsigned(105, 20); z_fb <= signed(resize(v_e, 17));
                        when 43 => z_fa <= resize(z_mx, 20); z_fb <= to_signed(333, 17);
                        when others => z_fa <= s_sum(25 downto 6); z_fb <= signed(resize(f_rc(s_tid), 17));
                    end case;
                end if;
            elsif pl_pre = '1' then
                z_neg <= '0';
                case to_integer(pl_slot) is
                    when 1 => z_fa <= resize(pl_yf, 20);  z_fb <= signed(resize(c_g2, 17));
                    when 2 => z_fa <= resize(pl_yfb, 20); z_fb <= signed(resize(c_invhb, 17));
                    when 3 => z_fa <= resize(c_b2, 20);   z_fb <= signed(resize(r_lr_qq, 17));
                    when 4 => z_fa <= resize(pl_se, 20);  z_fb <= signed(resize(c_invhe, 17));
                    when 5 => z_fa <= resize(pl_se, 20);  z_fb <= signed(resize(c_invhp, 17));
                    when 6 => z_fa <= resize(r_plr1, 20); z_fb <= resize(c_g3, 17);
                    when 7 => z_fa <= resize(r_plr2, 20); z_fb <= resize(c_g3, 17);
                    when 9 => z_fa <= resize(pl_m, 20); z_fb <= resize(c_re, 17);
                    when 10 => z_fa <= resize(pl_m, 20); z_fb <= resize(c_ro, 17);
                    when 12 => z_fa <= resize(r_hw2, 20); z_fb <= resize(lat0, 17);     -- bulb widths x latch
                    when 13 => z_fa <= resize(r_hw2, 20); z_fb <= resize(lat1, 17);
                    when others =>
                        if pl_se(8 downto 4) = 0 then
                            z_fa <= resize(to_unsigned(16, 5) - resize(pl_se(3 downto 0), 5), 20);
                        else
                            z_fa <= (others => '0');
                        end if;
                        z_fb <= resize(c_g3, 17);
                end case;
            end if;
            z_ld <= z_pre;
            v_ph := s_zc(4 downto 0);
            v_sl := s_zc(11 downto 5);
            if z_ld = '1' or pl_ld = '1' then
                f_acc <= (others => '0');
                v_ab := f_abs(z_fb);
                f_a <= z_fa; f_b <= unsigned(v_ab(15 downto 0)); z_sgn <= z_neg xor z_fb(16);
            elsif (s_zone = '1' and v_sl <= 64 and v_ph >= 1 and v_ph <= 16) or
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
    -- (32 x the cell sum; 1/2^BV per line, the step clamped at +-VC; the first
    -- line of a field loads it).  The store's read port is shared: each cell's
    -- 7th pixel reads the next cell's state for the update, the other pixels
    -- read the line above's state CRA cells ahead (held at the last cell) for
    -- the pixel side (line 0: the top store): one horizontal one-pole at
    -- 1/2^BH per pixel, AC-coupled to the last field's mean (a black or flat
    -- input changes nothing): the tap T = clip((Lm - mean) KG / 32, +-160)
    -- (floor): the warp target in h; the bulb latch takes clip(T / 2, +-63)
    -- (1/128 of hw2), the lid term T / 2^(1 + lsh) uv.
    -- All the filters decay or reload, so none needs a resync.
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l  : unsigned(7 downto 0);
        variable v_s  : unsigned(7 downto 0);
        variable v_ah : unsigned(8 downto 0);
        variable v_d  : signed(16 downto 0);
        variable v_e  : signed(17 downto 0);
        variable v_t  : signed(15 downto 0);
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

            -- 1: sample; the store address (update read at a cell's 7th pixel, else the pixel side's)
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
                s_wcol <= s_wcol + 1;
                if s_wcol(2 downto 0) = 6 then
                    s_lb_ra <= s_wcol(10 downto 3) + 1; s_pv(0) <= '0';
                else
                    v_ah := resize(s_wcol(10 downto 3), 9) + resize(c_cra, 9) + 1;
                    if v_ah > s_ncell then s_lb_ra <= s_ncell; else s_lb_ra <= v_ah(7 downto 0); end if;
                    s_pv(0) <= '1';
                end if;
                s_tsel(0) <= s_first;
            else
                s_wcol  <= (others => '0');
                s_lb_ra <= (others => '0'); s_pv(0) <= '1'; s_tsel(0) <= '0';
            end if;
            s_pv(1) <= s_pv(0); s_tsel(1) <= s_tsel(0);
            if s_zone = '1' then s_first <= '1';
            elsif s_avq = '1' and data_in.avid = '0' then s_first <= '0'; end if;
            -- 2: sum eight; at the eighth, take the cell's state (read at the 7th) for the update
            s_f1 <= '0';
            if s_lav = '0' then
                s_curm <= unsigned(s_lb_q);
            else
                if s_lc = 0 then s_acc <= resize(s_lin, 11); else s_acc <= s_acc + s_lin; end if;
                if s_lc = 7 then
                    s_sum8   <= s_acc + s_lin;
                    s_oldm   <= s_curm;
                    s_curm   <= unsigned(s_lb_q);
                    s_fcell  <= s_lcell;
                    s_ffirst <= s_first;
                    s_f1     <= '1';
                end if;
            end if;
            -- 3: the difference x = 32 sum - state; 4: state + (x clamped at +-16384) >> BV (= the step >> BV
            -- clamped at +-VC: VC << BV is 16384 in every mode); the first line loads (state + x = 32 sum)
            s_dvr <= signed(resize(s_sum8 & "00000", 17)) - signed(resize(s_oldm, 17));
            s_oldb <= s_oldm; s_cellb <= s_fcell; s_firstb <= s_ffirst; s_f2 <= s_f1;
            if s_firstb = '1' then
                v_d := s_dvr;
            else
                if s_dvr(16) = '0' and s_dvr(15 downto 14) /= "00" then
                    v_d := to_signed(16384, 17);
                elsif s_dvr(16) = '1' and s_dvr(15 downto 14) /= "11" then
                    v_d := to_signed(-16384, 17);
                else
                    v_d := s_dvr;
                end if;
                case c_bv is
                    when "00"   => v_d := shift_right(v_d, 4);
                    when "01"   => v_d := shift_right(v_d, 3);
                    when others => v_d := shift_right(v_d, 2);
                end case;
            end if;
            s_newm <= s_oldb + unsigned(v_d(15 downto 0));
            s_cellc <= s_cellb; s_firstc <= s_firstb; s_f3 <= s_f2;
            -- 5: write (the first line into the top store too); field sum of the states (>> 8 = the cell mean)
            s_lb_we <= s_f3;
            s_tp_we <= s_f3 and s_firstc;
            s_lb_wa <= s_cellc;
            s_lb_wd <= std_logic_vector(s_newm);
            if s_zone = '1' and s_zc = 2100 then          -- after the mean slot read it
                s_sum <= (others => '0');
            elsif s_f3 = '1' then
                s_sum <= s_sum + s_newm(15 downto 8);
            end if;

            -- pixel side: the line above's states (read ahead), one pole across
            if s_pv(1) = '1' then
                if s_tsel(1) = '1' then s_lvm <= unsigned(s_tp_q); else s_lvm <= unsigned(s_lb_q); end if;
            end if;
            v_e := signed(resize(s_lvm, 18)) - signed(resize(s_hm1, 18));
            if c_bh5 = '1' then v_e := shift_right(v_e, 5); else v_e := shift_right(v_e, 4); end if;
            v_e := signed(resize(s_hm1, 18)) + v_e;
            s_hm1 <= unsigned(v_e(15 downto 0));
            -- minus the last field's mean; x the gain (signed nibble partials); the tap clip(d kg / 32, +-160)
            s_dm  <= signed(resize(s_hm1(15 downto 8), 10)) - signed(resize(c_mean, 10));
            s_mlo <= unsigned(s_dm(3 downto 0)) * c_kg;
            s_mhi <= s_dm(9 downto 4) * signed('0' & c_kg);
            s_ms  <= signed(resize(s_mlo, 16)) + shift_left(resize(s_mhi, 16), 4);
            v_t   := shift_right(s_ms, 5);
            if v_t > 160 then s_tw <= to_signed(160, 10);
            elsif v_t < -160 then s_tw <= to_signed(-160, 10);
            else s_tw <= v_t(9 downto 0); end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- Per-line engine (started in the zone for line 0 and at each line start;
    -- computes the NEXT line): slot 0 the fold (yf, the bead row, se, ve) and
    -- the pinch profile reads; slots 1..10 serial products (phase, bulb index,
    -- bulb width, lid, pupil, pinch x2, chevron, the two ladder runs x the run
    -- window); slot 11 the 15 column edges,
    -- clamped and merged (a region narrower than 12 px is absorbed) into the
    -- other bank of the edge list, with the walker's start state at x = 0
    ---------------------------------------------------------------------------
    p_pl : process(clk)
        variable v_p  : unsigned(35 downto 0);
        variable v_q  : unsigned(18 downto 0);
        variable v_t  : signed(11 downto 0);
        variable v_w  : std_logic_vector(8 downto 0);
        variable v_v, v_x1, v_x2 : signed(9 downto 0);
        variable v_cm : boolean;
        variable v_cp : unsigned(10 downto 0);
        variable v_cr : unsigned(3 downto 0);
        variable v_e  : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            if s_zone = '1' and s_zc = 2110 then
                e_yn <= (others => '0'); e_sq <= to_unsigned(515 * 256, 18);
            elsif g_start = '1' then
                e_yn <= e_yn + s_ys;
                v_q := resize(e_sq, 19) + s_ys;
                if v_q >= 522 * 256 then e_sq <= resize(v_q - 522 * 256, 18); else e_sq <= v_q(17 downto 0); end if;
            end if;
            if (s_zone = '1' and s_zc = 2112) or g_start = '1' then pl_go <= '1'; else pl_go <= '0'; end if;
            -- the bulb products: after the generated line's active part (the line's latches are final), or in
            -- the zone after line 0's engine run
            g_avq1 <= g_avid;
            if (s_zone = '1' and s_zc = 2408) or (g_avq1 = '1' and g_avid = '0') then pl_go2 <= '1'; else pl_go2 <= '0'; end if;

            if pl_go = '1' then
                pl_run <= '1'; pl_slot <= (others => '0'); pl_ph <= (others => '0');
                pl_s <= e_sq(17 downto 8); pl_y <= e_yn(18 downto 8);
            elsif pl_go2 = '1' then
                pl_run <= '1'; pl_slot <= to_unsigned(12, 4); pl_ph <= (others => '0');
            elsif pl_run = '1' then
                if pl_ph = 23 then
                    pl_ph <= (others => '0');
                    if pl_slot = 11 or pl_slot = 13 then pl_run <= '0'; end if;
                    pl_slot <= pl_slot + 1;
                else
                    pl_ph <= pl_ph + 1;
                end if;
            end if;
            if pl_run = '1' and pl_ph = 1 and pl_slot /= 0 and pl_slot /= 11 then pl_pre <= '1'; else pl_pre <= '0'; end if;
            pl_ld <= pl_pre;

            v_p := f_acc;
            if pl_run = '1' and pl_slot = 0 then
                case to_integer(pl_ph) is
                    when 0 => pl_sbs <= signed(resize(pl_s, 12)) + resize(c_bead, 12);
                    when 1 =>
                        if pl_sbs(11) = '1' then v_t := pl_sbs + to_signed(522, 12);
                        elsif pl_sbs >= 522 then v_t := pl_sbs - to_signed(522, 12);
                        else v_t := pl_sbs; end if;
                        pl_sb <= unsigned(v_t(9 downto 0));
                    when 2 =>
                        if s_run = '0' then
                            if pl_s < 261 then pl_yf <= pl_s(8 downto 0);
                            else v_t := to_signed(522, 12) - signed(resize(pl_s, 12)); pl_yf <= unsigned(v_t(8 downto 0)); end if;
                            if pl_sb < 261 then pl_yfb <= pl_sb(8 downto 0);
                            else v_t := to_signed(522, 12) - signed(resize(pl_sb, 12)); pl_yfb <= unsigned(v_t(8 downto 0)); end if;
                            v_t := signed(resize(pl_s, 12)) - to_signed(255, 12);
                        else
                            pl_yf <= pl_s(9 downto 1); pl_yfb <= pl_sb(9 downto 1);
                            v_t := signed(resize(pl_s(9 downto 1), 12)) - to_signed(255, 12);
                        end if;
                        v_t := f_abs(v_t);
                        pl_se <= unsigned(v_t(8 downto 0));
                    when 3 =>
                        pl_ve <= to_unsigned(261, 9) - pl_yf;
                        v_t := to_signed(189, 12) - signed(resize(pl_yf, 12));
                        if pl_yf < 95 then pl_m <= pl_yf(6 downto 0);
                        elsif v_t(11) = '1' then pl_m <= (others => '0');
                        else pl_m <= unsigned(v_t(6 downto 0)); end if;
                        v_t := signed(resize(pl_yf, 12)) - to_signed(100, 12);
                        pl_tb <= shift_left(v_t, 3);
                        r_ta <= shift_left(resize(pl_se, 12), 2) + shift_left(resize(pl_se, 12), 1);
                        if pl_y < 700 then pl_post <= "01"; pl_pup <= '0';
                        elsif pl_y < 840 then pl_post <= "00"; pl_pup <= '1';
                        else pl_post <= "10"; pl_pup <= '1'; end if;
                        if pl_y < 790 then pl_bulb <= "00";
                        elsif pl_y < c_level then pl_bulb <= "11";
                        else pl_bulb <= "01"; end if;
                    when 4 =>
                        r_ta <= r_ta + resize(pl_se(8 downto 1), 12);
                        if pl_ve < 72 then pl_ez <= '1'; else pl_ez <= '0'; end if;
                        if pl_se < 16 then pl_inner <= '1'; else pl_inner <= '0'; end if;
                    when 5 => r_ta2 <= r_ta + resize(pl_se(8 downto 3), 12) + to_unsigned(480, 12);
                    when 6 => r_lr_a <= "10" & pl_ve(8 downto 1);
                    when 9 => r_plr1 <= r_lr_qq;
                    when 10 => r_lr_a <= "10" & pl_ve(8 downto 4) & "000";
                    when 13 => r_plr2 <= r_lr_qq;
                    when others => null;
                end case;
            elsif pl_run = '1' and pl_slot /= 11 then
                if pl_ph = 20 then
                    case to_integer(pl_slot) is
                        when 1 => r_ph0 <= v_p(19 downto 0) + to_unsigned(8192, 20);
                        when 2 =>                       -- bulb profile (S8: the faceted taper at 768)
                            if v_p(35 downto 16) /= 0 then r_lr_a <= s_dia & s_dia & "11111111";
                            else r_lr_a <= s_dia & s_dia & v_p(15 downto 8); end if;
                        when 3 => r_hw2 <= resize(c_a2, 10) + v_p(17 downto 8);
                        when 4 =>
                            if v_p(35 downto 17) /= 0 then r_uv <= (others => '1');
                            else r_uv <= v_p(16 downto 8); end if;
                        when 5 =>
                            if v_p(35 downto 16) /= 0 then r_lr_a <= "0111111111";
                            else r_lr_a <= "01" & v_p(15 downto 8); end if;
                        when 6 => r_plk <= signed(s_vs(17 downto 8));
                        when 7 => r_plr <= signed(s_vs(17 downto 8));
                        when 8 =>
                            if pl_se(8 downto 4) = 0 then r_psk <= signed(s_vs(12 downto 3));
                            else r_psk <= (others => '0'); end if;
                        when 9 => r_phe <= r_ph0 + s_vs(20 downto 1);       -- + run window x depth / 2
                        when 10 => r_pho <= r_ph0 + s_vs(20 downto 1);
                        -- each bulb's half-width for the next line: hw2 (1 + c / 128) (floor)
                        when 12 => l_hp0 <= resize(r_hw2, 11) + unsigned(s_vs(17 downto 7));
                        when others => l_hp1 <= resize(r_hw2, 11) + unsigned(s_vs(17 downto 7));
                    end case;
                elsif pl_ph = 23 and pl_slot = 5 then
                    -- pupil half-width: r 124 / 256, plus the 20 of the alpha ramp
                    r_wl2p <= resize(shift_right(shift_left(resize(r_lr_qq, 16), 7) - shift_left(resize(r_lr_qq, 16), 2), 8), 8)
                              + to_unsigned(20, 8);
                end if;
            end if;

            -- slot 11: the edge loop (issue edge k at phase k, merged at phase k + 5)
            if pl_run = '1' and pl_slot = 11 and pl_ph <= 14 then
                ed_v0 <= '1'; ed_i0 <= pl_ph(3 downto 0); s_cr_ra <= pl_ph(3 downto 0);
            else
                ed_v0 <= '0';
            end if;
            ed_v1 <= ed_v0; ed_i1 <= ed_i0;
            -- A: the weight terms of the edge's pinch source (r_crq = E_k now)
            v_w := C_BB_EW(to_integer(ed_i1));
            case v_w(8 downto 7) is
                when "01"   => v_v := r_plk;
                when "10"   => v_v := r_plr;
                when "11"   => v_v := r_psk;
                when others => v_v := (others => '0');
            end case;
            v_x1 := shift_right(v_v, to_integer(unsigned(v_w(5 downto 4))));
            v_x2 := shift_right(v_v, to_integer(unsigned(v_w(1 downto 0))));
            if v_w(6) = '1' then ed_t1 <= f_neg(v_x1); else ed_t1 <= v_x1; end if;
            if v_w(3) = '0' then ed_t2 <= (others => '0');
            elsif v_w(2) = '1' then ed_t2 <= f_neg(v_x2);
            else ed_t2 <= v_x2; end if;
            ed_e2 <= signed(r_crq(11 downto 0));
            ed_v2 <= ed_v1; ed_i2 <= ed_i1;
            -- B: t = t1 + t2 (E carried); C: e = E + t, clamped 0 .. 1895
            ed_t <= resize(ed_t1, 11) + resize(ed_t2, 11);
            ed_s <= resize(ed_e2, 13);
            ed_v3 <= ed_v2; ed_i3 <= ed_i2;
            v_e := ed_s + resize(ed_t, 13);
            if v_e(12) = '1' then
                ed_e <= (others => '0');
            elsif v_e > 1895 then
                ed_e <= to_unsigned(1895, 11);
            else
                ed_e <= unsigned(v_e(10 downto 0));
            end if;
            ed_v4 <= ed_v3; ed_i4 <= ed_i3;

            -- E: merge
            v_cm := false; v_cp := m_lpos; v_cr := m_lra;
            e_we <= '0';
            if pl_go = '1' then
                m_first <= '1'; m_reg0 <= (others => '0'); m_cnt <= (others => '0');
                r_hit <= '0'; r_cset <= '0'; r_k0 <= (others => '0');
            elsif ed_v4 = '1' then
                if m_first = '1' then
                    if ed_e < 24 then
                        m_reg0 <= ed_i4 + 1;
                    else
                        m_lpos <= ed_e; m_lp24 <= ed_e + 24; m_lra <= ed_i4 + 1; m_first <= '0';
                    end if;
                elsif ed_e < m_lp24 then
                    m_lra <= ed_i4 + 1;
                else
                    v_cm := true;
                    m_lpos <= ed_e; m_lp24 <= ed_e + 24; m_lra <= ed_i4 + 1;
                end if;
            elsif pl_run = '1' and pl_slot = 11 and pl_ph = 21 then
                if m_first = '0' and m_lpos <= 1872 then v_cm := true; end if;
            elsif pl_run = '1' and pl_slot = 11 and pl_ph = 22 then
                e_we <= '1'; e_wa <= (not l_bank) & m_cnt; e_wd <= "0111111111110000";
                if m_cnt = 0 then r_e0 <= (others => '1'); end if;
                if r_cset = '0' then r_c <= (others => '1'); end if;
                if r_hit = '0' then r_rs <= m_reg0; end if;
            end if;
            if v_cm then
                e_we <= '1'; e_wa <= (not l_bank) & m_cnt; e_wd <= '0' & std_logic_vector(v_cp) & std_logic_vector(v_cr);
                m_cnt <= m_cnt + 1;
                if m_cnt = 0 then r_e0 <= v_cp & v_cr; end if;
                if v_cp <= c_u0 then
                    r_k0 <= m_cnt + 1; r_rs <= v_cr; r_hit <= '1';
                elsif r_cset = '0' then
                    r_c <= v_cp & v_cr; r_cset <= '1';
                end if;
            end if;

            -- line registers
            if g_start = '1' then
                l_bank <= not l_bank;
                l_ez <= pl_ez; l_inner <= pl_inner; l_pup <= pl_pup; l_post <= pl_post; l_bulb <= pl_bulb;
                l_phe <= r_phe(19 downto 8); l_pho <= r_pho(19 downto 8); l_hw2 <= r_hw2; l_uv <= r_uv; l_wl2p <= r_wl2p;
                l_ta2 <= r_ta2; l_tb <= pl_tb; l_reg0 <= m_reg0; l_e0 <= r_e0;
            end if;
        end if;
    end process p_pl;

    ---------------------------------------------------------------------------
    -- Warp tracker: the displacement tq (h) follows the camera's warp target,
    -- one pixel step (+-xs h) at most every other pixel, so every x-driven
    -- element steps 0, 1 or 2 pixel steps (a column held, kept or skipped; the
    -- local scale stays within 0.5 .. 1.5) and the drawing never folds.  t_st
    -- is the next pixel's step (pixel 1's is always one step).
    ---------------------------------------------------------------------------
    p_trk : process(clk)
        variable v_e : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            v_e := resize(s_tw, 11) - resize(tq, 11);
            if g_start = '1' then
                tq <= (others => '0'); t_mv <= '0'; t_st <= resize(s_xs, 4);
            elsif g_avid = '1' then
                if t_mv = '0' and ((s_xs(2) = '1' and v_e > 2) or (s_xs(2) = '0' and v_e > 1)) then
                    t_st <= shift_left(resize(s_xs, 4), 1); tq <= tq + signed(resize(s_xs, 10)); t_mv <= '1';
                elsif t_mv = '0' and ((s_xs(2) = '1' and v_e < -2) or (s_xs(2) = '0' and v_e < -1)) then
                    t_st <= (others => '0'); tq <= tq - signed(resize(s_xs, 10)); t_mv <= '1';
                else
                    t_st <= resize(s_xs, 4); t_mv <= '0';
                end if;
            end if;
        end if;
    end process p_trk;

    ---------------------------------------------------------------------------
    -- Stage 0: the tile x accumulator (half px, wraps at 1896; t_st per pixel)
    -- and its wrap parity; stage 1: the barber phase (g2 xs / 2 per pixel,
    -- minus g2 948 at each (warped) wrap) and the bulb latches (at each wrap,
    -- clip(T / 2, +-63) into the latch of that wrap's parity; on the field's
    -- first line into its copy too, which the zone loads back for line 0)
    ---------------------------------------------------------------------------
    p_acc : process(clk)
        variable v_u : unsigned(11 downto 0);
        variable v_h : signed(8 downto 0);
    begin
        if rising_edge(clk) then
            a_gs1 <= g_start;
            if g_start = '1' then
                a_u <= c_u0; a_wr <= '0'; a_par <= '0'; a_stp <= '0';
            elsif g_avid = '1' then
                v_u := resize(a_u, 12) + t_st;
                if v_u >= 1896 then
                    a_u <= resize(v_u - 1896, 11); a_wr <= '1'; a_par <= not a_par;
                else
                    a_u <= v_u(10 downto 0); a_wr <= '0';
                end if;
                a_stp <= '1';
            else
                a_wr <= '0'; a_stp <= '0';
            end if;
            if a_gs1 = '1' then
                a_b <= c_b0;
            elsif a_stp = '1' then
                if a_wr = '1' then a_b <= a_b + c_kbw; else a_b <= a_b + resize(c_kbs, 20); end if;
            end if;
            v_h := s_tw(9 downto 1);
            if v_h > 63 then v_h := to_signed(63, 9);
            elsif v_h < -63 then v_h := to_signed(-63, 9); end if;
            if s_zone = '1' then
                lat0 <= top0; lat1 <= top1;               -- line 0 draws with the last field's line-0 latches
            elsif a_wr = '1' then
                if a_par = '1' then lat1 <= v_h(6 downto 0); else lat0 <= v_h(6 downto 0); end if;
            end if;
            if a_wr = '1' and l_first = '1' then
                if a_par = '1' then top1 <= v_h(6 downto 0); else top0 <= v_h(6 downto 0); end if;
            end if;
            if s_zone = '1' then l_fpend <= '1'; end if;
            if g_start = '1' then l_first <= l_fpend; l_fpend <= '0'; end if;
        end if;
    end process p_acc;

    ---------------------------------------------------------------------------
    -- Pixel path
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_z   : unsigned(1 downto 0);
        variable v_lens : boolean;
        variable v_m   : signed(12 downto 0);
        variable v_o   : unsigned(2 downto 0);
        variable v_ink : unsigned(2 downto 0);
    begin
        if rising_edge(clk) then
            -- 1: the walker (region of the stage-1 pixel), offsets from the eye / bulb / post axes
            if g_start = '1' then
                w_reg <= r_rs; w_cpos <= r_c(14 downto 4); w_cra <= r_c(3 downto 0);
            elsif g_avid = '1' then
                if a_wr = '1' then
                    w_reg <= l_reg0; w_cpos <= l_e0(14 downto 4); w_cra <= l_e0(3 downto 0);
                    w_ra <= l_bank & "0001";
                elsif a_u >= w_cpos then
                    w_reg <= w_cra; w_cpos <= unsigned(e_qq(14 downto 4)); w_cra <= unsigned(e_qq(3 downto 0));
                    w_ra(3 downto 0) <= w_ra(3 downto 0) + 1;
                end if;
            elsif pl_run = '0' then
                w_ra <= (not l_bank) & (r_k0 + 1);
            end if;
            p1_dx2 <= signed(resize(a_u, 12)) - to_signed(924, 12);
            if a_u < 948 then
                p1_db2 <= signed(resize(a_u, 12));
                p1_dp2 <= signed(resize(a_u, 12)) + to_signed(42, 12);
                p1_par <= a_par;
            else
                p1_db2 <= signed(resize(a_u, 12)) - to_signed(1896, 12);
                p1_dp2 <= signed(resize(a_u, 12)) - to_signed(1854, 12);
                p1_par <= not a_par;
            end if;
            -- 2: |offsets| (one's complement), the lid ROM address, the ladder phase by region parity, the
            -- barber phase (S9)
            p2_reg <= w_reg; p2_par <= p1_par;
            if s_brb = '1' then p2_b <= a_b(19 downto 8); else p2_b <= (others => '0'); end if;
            p2_adx <= resize(f_oabs(p1_dx2), 10);
            p2_adb <= resize(f_oabs(p1_db2), 10);
            p2_adp <= resize(f_oabs(p1_dp2), 10);
            p2_dpx <= p1_dx2 - resize(c_px2, 12);
            r_gl_a <= s_dia & resize(shift_right(f_oabs(p1_dx2), 2), 8);
            if w_reg(0) = '1' then p2_ph12 <= l_pho; else p2_ph12 <= l_phe; end if;
            -- 3: phase + barber; the lid term T / 2^(1 + lsh); bar, arrow and neck distances
            p3_reg <= p2_reg; p3_adx <= p2_adx; p3_adb <= p2_adb; p3_par <= p2_par;
            p3_adpx <= resize(f_oabs(p2_dpx), 11);
            p3_ph <= (p2_ph12 + p2_b) & x"00";
            case c_lsh is
                when "00"   => p3_td <= s_tw(8 downto 1);
                when "01"   => p3_td <= resize(s_tw(9 downto 2), 8);
                when others => p3_td <= resize(s_tw(9 downto 3), 8);
            end case;
            if signed(resize(p2_adx, 12)) > l_tb then p3_bar <= '1'; else p3_bar <= '0'; end if;
            p3_a1 <= signed(resize(p2_adx, 13)) - signed(resize(l_ta2, 13));
            p3_a2 <= to_signed(620, 12) - signed(resize(p2_adx, 12));
            p3_an <= to_signed(190, 12) - signed(resize(p2_adp, 12));
            -- 4: lid value; lid threshold - the lid tap; the bulb's half-width; pupil, arrow, neck alphas
            p4_g <= unsigned(r_gl_q);
            p4_uvb <= signed(resize(l_uv, 11)) - resize(p3_td, 11);
            if p3_par = '1' then p4_wb <= signed(resize(l_hp1, 12)); else p4_wb <= signed(resize(l_hp0, 12)); end if;
            p4_apt <= signed(resize(l_wl2p, 12)) - signed(resize(p3_adpx, 12));
            if p3_a1 < resize(p3_a2, 13) then v_m := p3_a1; else v_m := resize(p3_a2, 13); end if;
            p4_aa <= f_clip7(shift_right(v_m, 2));
            p4_an <= f_clip7(shift_right(p3_an, 3));
            p4_reg <= p3_reg; p4_adb <= p3_adb; p4_ph <= p3_ph; p4_bar <= p3_bar;
            -- 5: lens -> zone; the region pattern ROM address
            v_lens := p4_g /= 0 and p4_uvb < signed(resize(p4_g, 11));
            if v_lens then
                if l_inner = '1' then v_z := "11"; else v_z := "10"; end if;
            elsif l_ez = '1' then
                v_z := "01";
            else
                v_z := "00";
            end if;
            r_oct_a <= s_night & p4_reg & v_z;
            p5_z <= v_z;
            if p4_wb > 0 then p5_wpos <= '1'; else p5_wpos <= '0'; end if;
            if p4_wb < 30 then p5_wc <= shift_left(p4_wb, 1);
            else p5_wc <= p4_wb + to_signed(30, 12); end if;
            p5_ap <= f_clip7(shift_right(p4_apt, 3));
            p5_reg <= p4_reg; p5_adb <= p4_adb; p5_ph <= p4_ph; p5_bar <= p4_bar;
            p5_aa <= p4_aa; p5_an <= p4_an;
            -- 6: bulb distance; pupil only inside the lens
            p6_abt <= resize(p5_wc, 13) - signed(resize(p5_adb, 13));
            p6_wpos <= p5_wpos;
            if p5_z(1) = '1' then p6_ap <= p5_ap; else p6_ap <= (others => '0'); end if;
            p6_reg <= p5_reg; p6_z <= p5_z; p6_ph <= p5_ph; p6_bar <= p5_bar;
            p6_aa <= p5_aa; p6_an <= p5_an;
            -- 7: octave / solid (fabric copy); bulb alpha
            p7_oc <= r_oct_q;
            if p6_wpos = '1' then p7_ab <= f_clip7(shift_right(p6_abt, 3)); else p7_ab <= (others => '0'); end if;
            p7_reg <= p6_reg; p7_z <= p6_z; p7_ph <= p6_ph; p7_bar <= p6_bar;
            p7_aa <= p6_aa; p7_an <= p6_an; p7_ap <= p6_ap;
            -- 8: the two dash windows, the duty (solid 128, ladder 64), the layering
            v_o := '0' & unsigned(p7_oc(1 downto 0));
            p8_w0 <= f_dist(p7_ph, v_o);
            p8_w1 <= f_dist(p7_ph, v_o + 1);
            p8_duty <= p7_oc(2) & (not p7_oc(2)) & "000000";
            if p7_ab /= 0 then
                if p7_an(2) = '0' then p8_use <= '1'; else p8_use <= '0'; end if;
                p8_fix <= l_post(1) & '1' & l_post(0); p8_ib <= l_bulb; p8_kk <= p7_ab;
            elsif p7_ap /= 0 then
                p8_use <= '1'; p8_fix <= "000"; p8_ib <= "0" & l_pup; p8_kk <= p7_ap;
            elsif p7_an /= 0 then
                if p7_aa(2) = '0' then p8_use <= '1'; else p8_use <= '0'; end if;
                p8_fix <= "011"; p8_ib <= l_post; p8_kk <= p7_an;
            else
                p8_use <= '1'; p8_fix <= "000"; p8_kk <= p7_aa;
                if p7_aa /= 0 then p8_ib <= "01"; else p8_ib <= "00"; end if;
            end if;
            p8_reg <= p7_reg; p8_z <= p7_z; p8_bar <= p7_bar;
            -- 9: dash bits -> the pattern ROM address
            if p8_w0 < p8_duty then v_ink(0) := '1'; else v_ink(0) := '0'; end if;
            if p8_w1 < p8_duty then v_ink(1) := '1'; else v_ink(1) := '0'; end if;
            r_pat_a <= p8_reg & p8_z & p8_bar & v_ink(1) & v_ink(0);
            p9_z <= p8_z;
            p9_use <= p8_use; p9_fix <= p8_fix; p9_ib <= p8_ib; p9_kk <= p8_kk;
            -- 10: ROM; 11: fabric copy
            p10_z <= p9_z;
            p10_use <= p9_use; p10_fix <= p9_fix; p10_ib <= p9_ib; p10_kk <= p9_kk;
            p11_ink <= unsigned(r_pat_q);
            p11_z <= p10_z;
            p11_use <= p10_use; p11_fix <= p10_fix; p11_ib <= p10_ib; p11_kk <= p10_kk;
            -- 12: register (the stage the v0.1.0 tone used; the latency stays 24)
            p12_ink <= p11_ink;
            p12_use <= p11_use; p12_fix <= p11_fix;
            p12_lo <= p11_ib & p11_kk;
            -- 13: the palette address: blend (night, ink a, overlay ink, alpha)
            if p12_use = '1' then v_ink := p12_ink; else v_ink := p12_fix; end if;
            r_pal_a <= s_night & v_ink & p12_lo;
            -- 14: ROM; 15: fabric copy; 16: ink tint
            p15_pal <= r_pal_q(29 downto 0);
            p16_y <= unsigned(p15_pal(9 downto 0));
            p16_u <= unsigned(signed(p15_pal(19 downto 10)) + resize(c_tu, 10));
            p16_v <= unsigned(signed(p15_pal(29 downto 20)) + resize(c_tv, 10));
            -- 17: compose (clamped tint); neutral black outside the generated avid
            if s_gav_sr(15) = '0' then
                s_y10 <= to_unsigned(64, 10); s_u10 <= to_unsigned(512, 10); s_v10 <= to_unsigned(512, 10);
            else
                s_y10 <= p16_y; s_u10 <= p16_u; s_v10 <= p16_v;
            end if;
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- K5 Palette (v0.3.0, uniform Heirloom controls): steps 2..9 recolour the
    -- finished picture from C_KPAL (step & warm & tone band); Photo and Night
    -- pass it through.  Four clocks in every mode; black off the generated
    -- avid, so the output box still snaps back in every blanking interval.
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
            -- 18: address; band = 1.25 (Y - 64) / 32 (0 .. 31), warm = U >= 512
            if s_y10 > 64 then v_d := s_y10 - 64; else v_d := (others => '0'); end if;
            v_e := resize(v_d, 11) + resize(v_d(9 downto 2), 11);
            if v_e(10) = '1' then kp_a <= s_pali(2 downto 0) & s_u10(9) & "11111";
            else kp_a <= s_pali(2 downto 0) & s_u10(9) & v_e(9 downto 5); end if;
            kp_y1 <= s_y10; kp_u1 <= s_u10; kp_v1 <= s_v10;
            -- 19: table read (p_kprom); 20: fabric copy
            kp_y2 <= kp_y1; kp_u2 <= kp_u1; kp_v2 <= kp_v1;
            kp_f <= kp_q;
            kp_y3 <= kp_y2; kp_u3 <= kp_u2; kp_v3 <= kp_v2;
            -- 21: the step's colour or the picture; black off the generated avid
            if s_gav_sr(19) = '0' then
                kp_yo <= to_unsigned(64, 10); kp_uo <= to_unsigned(512, 10); kp_vo <= to_unsigned(512, 10);
            elsif s_kpon = '1' then
                kp_yo <= unsigned(kp_f(15 downto 10)) & "0000";
                kp_uo <= unsigned(kp_f(9 downto 5)) & "00000";
                kp_vo <= unsigned(kp_f(4 downto 0)) & "00000";
            else
                kp_yo <= kp_y3; kp_uo <= kp_u3; kp_vo <= kp_v3;
            end if;
            s_bxh <= s_bxh(6 downto 0) & s_gav_sr(19);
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
            v_sc := resize(s_boxu, 15) + s_boxud; s_u16 <= v_sc(13 downto 4);
            v_sc := resize(s_boxv, 15) + s_boxvd; s_v16 <= v_sc(13 downto 4);
            s_y11 <= kp_yo; s_y12 <= s_y11; s_y13 <= s_y12; s_y14 <= s_y13; s_y15 <= s_y14; s_y16x <= s_y15;
            v_sy := resize(s_y14, 12) + shift_left(resize(s_y15, 12), 1) + resize(s_y16x, 12);
            s_yf <= v_sy(11 downto 2);
            -- luma toward black (x 13/16); blanking gate
            if s_yf > 64 then v_dl := s_yf - 64; else v_dl := (others => '0'); end if;
            if s_gav_sr(26) = '1' then
                s_yo <= s_yf - shift_right(v_dl, 3) - shift_right(v_dl, 4);
                s_uo <= s_u16; s_vo <= s_v16;
            else
                s_yo <= to_unsigned(64, 10); s_uo <= to_unsigned(512, 10); s_vo <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_yo);
    data_out.u       <= std_logic_vector(s_uo);
    data_out.v       <= std_logic_vector(s_vo);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_sr(C_LAT - 1);
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture bobbin;
