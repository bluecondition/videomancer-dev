-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Poincare v0.1.0 -- Tenbit: hyperbolic tilings of the (2,4,6) reflection group, folded per pixel.
--
-- The machine:
--   per field   a microcoded engine (48-bit accumulator, one serial shift-add multiplier, a block-RAM register file,
--               1024-word microcode ROM) glides the knobs (1/8 per field, 4-count deadband), runs three LFOs and the
--               knob laws, builds the lift matrix (zoom, turn, boost along the travel axis, disc or half-plane) and the
--               start values of four DDAs.  It runs in the background through the field and commits at the vblank zone.
--   per line    a line engine advances the four DDA seeds by second differences and loads the DDAs (no muxes: Q and D
--               are reset and filled through their own adders from the A register), then the committed draw values;
--               after a commit it rewrites the eight product tables (T[k] = (k c + 128) >> 8).
--   per pixel   the DDAs give the lifted, boosted point V = (x, y, tt) (tt = T / sqrt3; Lorentz form x^2 + y^2 - 3 tt^2,
--               V scaled so a unit-normal form reads virtual px) and w = 1 - r^2 (scaled).  Six single-stage fold steps
--               (|x| then the x = tt reflection, alternating x and y) and the D4 sort carry V into the fundamental
--               triangle O = (0,0,1), M = (1,0,1), P = (1,1,1) with exact integer arithmetic, counting mirror parities.
--               The draw: the Wythoff edge forms through the generator G (products by table lookup), or the mirror
--               lines; region, parity, distance, coverage; the palette (Woodcut inks or Aurora hue rings by the
--               hyperbolic distance from the view centre), the rim glow (by |w|, by fold depth, unconverged pixels),
--               the camera as light in the tiles and weight in the lines.
--   Shell (heirloom/lozenge, onevolt/gyre): generated avid, one latency, the slewed camera path, the Source oscillator,
--   [1 2 1]/4 output conditioning, luma 13/16, blanking gate, virtual-1080 coordinates (in the DDA constants).
--
--   K1 Mode   Squares / Hexagons / Truncated / Rectified / Rhombitri / Omni / Rhombi / Triangles
--   K2 Turn   0 .. 45 degrees (half-plane: slide along the horizon)
--   K3 Radius disc radius 300 .. 1530 virtual px (log)
--   K4 Line   line half-width 2.2 .. 11.2 px
--   K5 Morph  the generator along the Mode's path (mirror Modes: which mirror families thin or thicken)
--   K6 Camera camera light in the tiles and weight in the lines (0 = the black-input picture)
--   S7 Model  Disc / Half-plane     S8 Fill Lines / Parity     S9 Outside Mirror / Halo
--   S10 Palette Woodcut / Aurora    S11 Source Video / Osc     P12 TRAVEL the boost (viewpoint) along the axis

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.poincare_pkg.all;
use work.all;

architecture poincare of program_top is
    -- IO-align pad: 2 register stages after the program's own output so the
    -- data_in -> data_out latency (26 + 2 = 28 clocks) is a multiple of 4,
    -- as the SDK requires; must match processing_delay_clks in the TOML.
    constant C_PROCESSING_DELAY_CLKS : natural := 28;
    signal s_io_align_in : t_video_stream_yuv444_30b;
    type t_io_align_pad is array (0 to 1) of t_video_stream_yuv444_30b;
    signal s_io_align_pad : t_io_align_pad;
    constant WF    : integer := 22;          -- fold word width (px / 256)
    constant NST   : integer := 6;           -- fold steps (one stage each)
    constant S     : integer := NST + 2;     -- the sort register's stage (stage 0 = the DDA outputs, 1 = the fold entry)
    constant D     : integer := S - 19;      -- the draw / colour stages are written 19 + D .. 37 + D below (19 + D = S)
    constant C_LAT : integer := S + 18;      -- = processing_delay_clks: the output register holds the stage-C_LAT pixel
    -- an odd step count leaves a and o relabelled once more (the b mirror): it joins the sort-swap parity
    function f_odd(n : integer) return std_logic is begin if n mod 2 = 1 then return '1'; else return '0'; end if; end function;
    constant C_ODD : std_logic := f_odd(NST);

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
    function f_vstep_x(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(4, 3);
            when 5 | 6 | 14     => return to_unsigned(3, 3);
            when others         => return to_unsigned(2, 3);
        end case;
    end function;
    function f_class(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(3, 3);
            when 4          => return to_unsigned(4, 3);
            when 8          => return to_unsigned(5, 3);
            when 12         => return to_unsigned(6, 3);
            when 5 | 6 | 14 => return to_unsigned(2, 3);
            when 1 | 2 | 10 => return to_unsigned(1, 3);
            when others     => return to_unsigned(0, 3);
        end case;
    end function;
    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;
    -- the leading-one log: 8 e + (the three bits after the leading one), 0 for v = 0
    function f_log8(v : unsigned(17 downto 0)) return unsigned is
        variable r : unsigned(7 downto 0) := (others => '0');
    begin
        for e in 0 to 17 loop
            if v(e) = '1' then
                r(7 downto 3) := to_unsigned(e, 5);
                if e >= 3 then
                    r(2 downto 0) := v(e - 1 downto e - 3);
                elsif e = 2 then
                    r(2 downto 0) := v(1 downto 0) & '0';
                elsif e = 1 then
                    r(2 downto 0) := v(0) & "00";
                else
                    r(2 downto 0) := "000";
                end if;
            end if;
        end loop;
        return r;
    end function;
    -- (k / 4) v, k in quarters -2 .. 4 (per-mode constant), as shift-adds; v signed
    function f_q4(k : integer; v : signed) return signed is
        variable r : signed(v'length + 1 downto 0);
        variable w : signed(v'length + 1 downto 0);
    begin
        w := resize(v, v'length + 2);
        case k is
            when 1      => r := shift_right(w, 2);
            when 2      => r := shift_right(w, 1);
            when 3      => r := shift_right(shift_left(w, 2) - w, 2);
            when 4      => r := w;
            when -1     => r := shift_right(-w, 2);
            when -2     => r := shift_right(-w, 1);
            when 8      => r := shift_left(w, 1);
            when others => r := (others => '0');
        end case;
        return r;
    end function;
    -- k v for small integer k (-6 .. 6), as shift-adds; v signed
    function f_mk(k : integer; v : signed) return signed is
        variable w : signed(v'length + 3 downto 0);
        variable r : signed(v'length + 3 downto 0);
    begin
        w := resize(v, v'length + 4);
        case k is
            when 1 => r := w; when 2 => r := shift_left(w, 1); when 3 => r := shift_left(w, 2) - w;
            when 6 => r := shift_left(w, 3) - shift_left(w, 1); when -1 => r := -w; when -2 => r := -shift_left(w, 1);
            when -3 => r := w - shift_left(w, 2); when -6 => r := shift_left(w, 1) - shift_left(w, 3);
            when others => r := (others => '0');
        end case;
        return r;
    end function;
    type t_c10 is array (0 to 2) of unsigned(9 downto 0);
    function f_y(w : std_logic_vector(31 downto 0)) return unsigned is begin return unsigned(w(31 downto 22)); end function;
    function f_u(w : std_logic_vector(31 downto 0)) return unsigned is begin return unsigned(w(21 downto 12)); end function;
    function f_v(w : std_logic_vector(31 downto 0)) return unsigned is begin return unsigned(w(11 downto 2)); end function;

    -- per-mode generator paths in quarters (g0x, g0y, dgx, dgy)
    type t_gp is array (0 to 7, 0 to 3) of integer;
    constant C_GP : t_gp := ((4, 4, 0, -2), (0, 0, 3, 0), (1, 0, 2, 2), (4, 0, -2, 2), (1, 1, 2, 2),
                             (0, 0, 0, 0), (0, 0, 0, 0), (0, 0, 0, 0));

    ---------------------------------------------------------------------------
    -- memories
    ---------------------------------------------------------------------------
    attribute no_rw_check : boolean;
    attribute ram_style : string;
    signal rf : t_pc_rf := C_PC_RF;                                   -- register file 256 x 48
    attribute no_rw_check of rf : signal is true;
    signal rf_ra, rf_wa : unsigned(7 downto 0) := (others => '0');
    signal rf_q, rf_wd : std_logic_vector(47 downto 0) := (others => '0');
    signal rf_we : std_logic := '0';
    signal rom_a : unsigned(9 downto 0) := (others => '0');
    signal rom_q : std_logic_vector(15 downto 0) := (others => '0');
    type t_tab is array (0 to 255) of std_logic_vector(15 downto 0);
    signal tg0, tg1, tg2, tg3, th0, th1, th2, th3 : t_tab := (others => (others => '0'));   -- gx k, gy k
    attribute no_rw_check of tg0 : signal is true;
    attribute no_rw_check of tg1 : signal is true;
    attribute no_rw_check of tg2 : signal is true;
    attribute no_rw_check of tg3 : signal is true;
    attribute no_rw_check of th0 : signal is true;
    attribute no_rw_check of th1 : signal is true;
    attribute no_rw_check of th2 : signal is true;
    attribute no_rw_check of th3 : signal is true;
    signal q_g0, q_g1, q_g2, q_g3, q_h0, q_h1, q_h2, q_h3 : std_logic_vector(15 downto 0) := (others => '0');
    signal hue_a : unsigned(7 downto 0) := (others => '0');
    signal hue_q : std_logic_vector(31 downto 0) := (others => '0');
    type t_sr is array (0 to 255) of std_logic_vector(15 downto 0);
    signal sr : t_sr := (others => (others => '0'));                 -- side ring: log8(t'), camera
    attribute no_rw_check of sr : signal is true;
    signal sr_q : std_logic_vector(15 downto 0) := (others => '0');
    signal sr_rp : unsigned(7 downto 0) := (others => '0');

    -- camera cell store (shell)
    type t_lb is array (0 to 255) of std_logic_vector(15 downto 0);
    signal lb : t_lb := (others => x"0000");
    attribute no_rw_check of lb : signal is true;
    signal s_lb_wa, s_lb_ra : unsigned(7 downto 0) := (others => '0');
    signal s_lb_wd : std_logic_vector(15 downto 0) := x"0000";
    signal s_lb_we : std_logic := '0';
    signal s_lb_q  : std_logic_vector(15 downto 0) := x"0000";
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_lav, s_f1, s_f2 : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal s_cur, s_old, s_new : unsigned(11 downto 0) := (others => '0');
    signal s_lv    : unsigned(11 downto 0) := (others => '0');
    signal s_h1, s_h2 : unsigned(11 downto 0) := (others => '0');
    signal s_lk    : unsigned(12 downto 0) := (others => '0');
    signal s_lumk  : unsigned(7 downto 0) := (others => '0');
    signal s_cfirst, s_cf1 : std_logic := '0';
    signal z_vsh   : unsigned(3 downto 0) := to_unsigned(6, 4);

    -- oscillator source (shell)
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');

    -- timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_cls  : unsigned(2 downto 0) := (others => '0');
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- knobs: glided in the microcode (K6 for the camera comes back through the line engine), switches latched per
    -- field, the stepped mode
    signal k6r : unsigned(4 downto 0) := (others => '1');
    signal c_hp, c_par, c_halo, c_pal, c_osc : std_logic := '0';
    signal s_mode, c_mode, c_pmode, c_dmode : unsigned(2 downto 0) := to_unsigned(2, 3);

    -- generated avid (shell)
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start, g_end : std_logic := '0';

    -- dav(n) = generated avid of the pixel in stage n (stage 0 = the DDA outputs); fabric taps and a ring for the late ones
    type t_bit_shift is array (0 to C_LAT + 1) of std_logic;
    signal dav   : t_bit_shift := (others => '0');
    type t_ar is array (0 to 255) of std_logic_vector(1 downto 0);
    signal ar : t_ar := (others => "00");
    attribute no_rw_check of ar : signal is true;
    signal a_rp : unsigned(7 downto 0) := (others => '0');
    signal a_q  : std_logic_vector(1 downto 0) := "00";
    type t_yr is array (0 to 255) of std_logic_vector(3 downto 0);
    signal yr : t_yr := (others => "1111");
    attribute no_rw_check of yr : signal is true;
    signal y_wp, y_rp : unsigned(7 downto 0) := (others => '0');
    signal y_q  : std_logic_vector(3 downto 0) := "1111";

    ---------------------------------------------------------------------------
    -- the microcoded engine
    ---------------------------------------------------------------------------
    type t_cst is (C_IDLE, C_F0, C_F1, C_F2, C_F3, C_F4, C_EX, C_MUL, C_SH);
    signal cst : t_cst := C_IDLE;
    attribute fsm_encoding : string;
    attribute fsm_encoding of cst : signal is "none";
    signal pc : unsigned(9 downto 0) := (others => '0');
    signal ir : std_logic_vector(15 downto 0) := (others => '0');
    signal acc : signed(47 downto 0) := (others => '0');
    signal mq, mb : unsigned(23 downto 0) := (others => '0');
    signal opr : signed(47 downto 0) := (others => '0');
    signal cnt : unsigned(4 downto 0) := (others => '0');
    signal comp : unsigned(1 downto 0) := (others => '0');
    signal c_shl, c_sar : std_logic := '0';
    -- the adder's second operand and carry-in, registered a cycle ahead (opr, not opr + 1, or 0) ; acc takes the sum
    -- this cycle (aadd), shifted right by one (ash1: multiply / arithmetic-shift steps)
    signal r_b : signed(48 downto 0) := (others => '0');
    signal r_ci, r_aadd, r_ash1 : std_logic := '0';
    signal zone_pend, cpu_started, cpu_done : std_logic := '0';
    signal cqa, cqb : unsigned(15 downto 0) := (others => '0');
    signal le_cm : std_logic := '0';
    signal h1a : signed(11 downto 0) := (others => '0');
    signal oa_r, ob_r, oc_r : signed(7 downto 0) := (others => '0');     -- per-family line offsets, |o| <= 103 quarter px
    signal huea : unsigned(7 downto 0) := (others => '0');

    -- line engine
    signal le_go, le_busy : std_logic := '0';
    signal le_t  : unsigned(6 downto 0) := (others => '0');
    signal le_q, le_qa : signed(47 downto 0) := (others => '0');
    signal le_ra : unsigned(7 downto 0) := (others => '0');
    signal le_rd, le_wr : std_logic := '0';
    signal le_wa : unsigned(7 downto 0) := (others => '0');
    signal le_wd : signed(47 downto 0) := (others => '0');
    -- DDA controls per component: a_ld, q_rst, d_rst, q_en, d_en
    type t_ctl is array (0 to 3) of std_logic_vector(4 downto 0);
    signal dctl : t_ctl := (others => "00000");

    -- table writer
    signal tw_run : std_logic := '0';
    signal tw_k : unsigned(8 downto 0) := (others => '0');
    signal tw_acca, tw_accb : unsigned(24 downto 0) := (others => '0');

    -- DDAs: X' (0), T' (1) 48 bits, Y' (2) 37 bits (first order: its second difference is 0), W (3) 38 bits.
    -- Q keeps only the bits the output needs plus 12 (X', T'), 7 (Y'), 14 (W) guard bits: Q += D >> 12 / 6 / 8.
    signal dx, ax, dt, at : signed(47 downto 0) := (others => '0');
    signal qx, qt : signed(35 downto 0) := (others => '0');          -- Q(47 .. 12)
    signal dy : signed(36 downto 0) := (others => '0');
    signal qy : signed(30 downto 0) := (others => '0');              -- Q(36 .. 6)
    signal dw, aw_r : signed(37 downto 0) := (others => '0');
    signal qw : signed(29 downto 0) := (others => '0');              -- Q(37 .. 8)

    ---------------------------------------------------------------------------
    -- pixel path
    ---------------------------------------------------------------------------
    type t_fw is array (0 to NST) of signed(WF - 1 downto 0);
    signal fa, fo, ftn : t_fw := (others => (others => '0'));          -- step inputs (a = |active|, o = |other|, tn = not t)
    type t_par is array (0 to NST) of std_logic_vector(1 downto 0);   -- pa, pc
    signal fpar : t_par := (others => "00");
    signal fovf : std_logic_vector(0 to NST) := (others => '0');
    signal e_lt : unsigned(7 downto 0) := (others => '0');
    -- sort (stage S)
    signal s18_x, s18_y, s18_t : unsigned(13 downto 0) := (others => '0');
    signal s18_p : std_logic_vector(2 downto 0) := "000";              -- pa, pb, pc
    signal s18_u : std_logic := '0';
    -- draw (signal dNN_ holds the stage NN + D pixel)
    signal d20_x, d20_y, d21_x, d21_y : unsigned(13 downto 0) := (others => '0');
    signal d19_aw : unsigned(15 downto 0) := (others => '0');
    signal d19_wn : std_logic := '0';
    type t_p3 is array (20 + D to 25 + D) of std_logic_vector(2 downto 0);
    signal dp : t_p3 := (others => "000");
    type t_u1 is array (20 + D to 26 + D) of std_logic;
    signal du : t_u1 := (others => '0');
    type t_a8 is array (20 + D to 22 + D) of unsigned(7 downto 0);
    signal daw : t_a8 := (others => (others => '0'));                  -- |w| (quarter px) saturated to a byte
    signal dho : std_logic_vector(20 + D to 22 + D) := (others => '0'); -- Halo and outside the disc
    signal f_g0, f_g2, f_h0, f_h2 : unsigned(13 downto 0) := (others => '0');   -- T[hi] (hi < 64)
    signal f_g1, f_g3, f_h1, f_h3 : unsigned(8 downto 0) := (others => '0');    -- T[lo] >> 7
    signal d22_xo, d22_s1o, d22_xmo, d22_y3o : signed(17 downto 0) := (others => '0');
    signal d22_pxt, d22_pyt, d22_pxy, d22_pyx, d23_pyt : signed(17 downto 0) := (others => '0');
    signal d23_la, d23_lb1, d23_lc1, d23_p3 : signed(19 downto 0) := (others => '0');
    signal d24_la, d24_lb, d24_lc : signed(19 downto 0) := (others => '0');
    signal d25_aa, d25_ab, d25_ac : unsigned(6 downto 0) := (others => '0');      -- saturated at 127
    signal d25_oa, d25_ob, d25_mc : std_logic := '0';
    signal d26_d : unsigned(6 downto 0) := (others => '0');
    signal d26_hp : signed(13 downto 0) := (others => '0');
    signal d26_reg, d27_reg : unsigned(1 downto 0) := (others => '0');
    signal d26_par, d27_par : std_logic := '0';
    signal d27_cov : unsigned(4 downto 0) := (others => '0');
    signal d20_lw, d21_lw : unsigned(7 downto 0) := (others => '0');
    signal d22_hue, d23_hue, d24_hue, d25_hue : unsigned(7 downto 0) := (others => '0');
    signal d22_gd : unsigned(3 downto 0) := (others => '0');
    type t_lk is array (22 + D to 27 + D) of unsigned(7 downto 0);
    signal dlk : t_lk := (others => (others => '0'));
    signal c_mir : std_logic := '0';
    -- late ring: the |w| byte, Halo-outside, unconverged and the depth glow, written at stage 22 + D, read as 28 + D
    type t_lr is array (0 to 255) of std_logic_vector(15 downto 0);
    signal lr : t_lr := (others => (others => '0'));
    attribute no_rw_check of lr : signal is true;
    signal lr_q : std_logic_vector(15 downto 0) := (others => '0');
    signal lr_rp : unsigned(7 downto 0) := (others => '0');
    signal c30_g, c30_hh : unsigned(3 downto 0) := (others => '0');
    signal c30_ho, c30_un, c29_ho, c29_un, c30_kill : std_logic := '0';
    signal c29_aw : unsigned(7 downto 0) := (others => '0');
    signal c29_gd : unsigned(3 downto 0) := (others => '0');
    -- colour
    signal c28_fy, c28_ly, c28_u, c28_v : unsigned(9 downto 0) := (others => '0');
    signal c28_c3, c29_c3 : unsigned(3 downto 0) := (others => '0');
    signal c29_dy, c30_gfy : signed(11 downto 0) := (others => '0');
    signal c29_fy, c30_fy : unsigned(9 downto 0) := (others => '0');
    signal c29_u, c29_v, c30_u, c30_v, c31_u, c31_v, c32_u, c32_v : unsigned(9 downto 0) := (others => '0');
    signal c30_pa, c32_pa : signed(15 downto 0) := (others => '0');
    signal c31_y, c32_y : unsigned(9 downto 0) := (others => '0');
    signal c31_gy : signed(11 downto 0) := (others => '0');
    signal c31_au, c31_av : unsigned(9 downto 0) := (others => '0');       -- (C + G) / 2 chroma
    signal c31_g : unsigned(3 downto 0) := (others => '0');
    signal c33_k2 : t_c10 := (others => (others => '0'));
    signal s_y35, s_u35, s_v35 : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- output conditioning: [1 2 1]/4 on Y, U, V, luma 13/16, the blanking gate
    signal o_y1, o_y2, o_u1, o_u2, o_v1, o_v2 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y36, s_u36, s_v36 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_yo : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_uo, s_vo : unsigned(9 downto 0) := to_unsigned(512, 10);
    constant C_KY : unsigned(9 downto 0) := unsigned(C_PC_MISC(3)(31 downto 22));
    constant C_KU : unsigned(9 downto 0) := unsigned(C_PC_MISC(3)(21 downto 12));
    constant C_KV : unsigned(9 downto 0) := unsigned(C_PC_MISC(3)(11 downto 2));

begin

    ---------------------------------------------------------------------------
    -- memories
    ---------------------------------------------------------------------------
    p_rf : process(clk)
    begin
        if rising_edge(clk) then
            rf_q <= rf(to_integer(rf_ra));
            if rf_we = '1' then rf(to_integer(rf_wa)) <= rf_wd; end if;
        end if;
    end process p_rf;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            rom_q <= C_PC_CODE(to_integer(rom_a));
            hue_q <= C_PC_HUE(to_integer(hue_a));
        end if;
    end process p_rom;

    p_tab : process(clk)
    begin
        if rising_edge(clk) then
            -- addressed by the sort registers (stage S = 19 + D): the data are stage 20 + D
            q_g0 <= tg0(to_integer(s18_t(13 downto 8))); q_g1 <= tg1(to_integer(s18_t(7 downto 0)));
            q_g2 <= tg2(to_integer(s18_y(13 downto 8))); q_g3 <= tg3(to_integer(s18_y(7 downto 0)));
            q_h0 <= th0(to_integer(s18_t(13 downto 8))); q_h1 <= th1(to_integer(s18_t(7 downto 0)));
            q_h2 <= th2(to_integer(s18_x(13 downto 8))); q_h3 <= th3(to_integer(s18_x(7 downto 0)));
            if tw_run = '1' then                      -- T[k] = (k c + 128) >> 8: the accumulator bits 23 .. 8
                tg0(to_integer(tw_k(7 downto 0))) <= std_logic_vector(tw_acca(23 downto 8));
                tg1(to_integer(tw_k(7 downto 0))) <= std_logic_vector(tw_acca(23 downto 8));
                tg2(to_integer(tw_k(7 downto 0))) <= std_logic_vector(tw_acca(23 downto 8));
                tg3(to_integer(tw_k(7 downto 0))) <= std_logic_vector(tw_acca(23 downto 8));
                th0(to_integer(tw_k(7 downto 0))) <= std_logic_vector(tw_accb(23 downto 8));
                th1(to_integer(tw_k(7 downto 0))) <= std_logic_vector(tw_accb(23 downto 8));
                th2(to_integer(tw_k(7 downto 0))) <= std_logic_vector(tw_accb(23 downto 8));
                th3(to_integer(tw_k(7 downto 0))) <= std_logic_vector(tw_accb(23 downto 8));
            end if;
        end if;
    end process p_tab;

    p_sr : process(clk)
    begin
        if rising_edge(clk) then
            sr_q <= sr(to_integer(sr_rp));
            sr(to_integer(y_wp)) <= std_logic_vector(e_lt) & std_logic_vector(s_lumk);
            sr_rp <= y_wp - (18 + D);                 -- written with the stage-1 log8 t', read back as a stage 21 + D signal
        end if;
    end process p_sr;

    p_lr : process(clk)
    begin
        if rising_edge(clk) then
            lr_q <= lr(to_integer(lr_rp));
            lr(to_integer(y_wp)) <= "00" & std_logic_vector(d22_gd) & du(22 + D) & dho(22 + D) & std_logic_vector(daw(22 + D));
            lr_rp <= y_wp - 4;                        -- written with the stage 22 + D pixel, read back as 28 + D
        end if;
    end process p_lr;

    p_ar : process(clk)
    begin
        if rising_edge(clk) then
            a_q <= ar(to_integer(a_rp));
            ar(to_integer(y_wp)) <= '0' & g_avid;
            a_rp <= y_wp - (30 + D);                  -- g_avid read back as dav(33 + D)
        end if;
    end process p_ar;

    p_yr : process(clk)
    begin
        if rising_edge(clk) then
            y_q <= yr(to_integer(y_rp));
            yr(to_integer(y_wp)) <= '0' & data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            y_wp <= y_wp + 1;
            y_rp <= y_wp - (C_LAT - 2);
        end if;
    end process p_yr;

    p_lb : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_lb;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, width, glide, switches, stepped mode
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_k : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_xsr <= f_vstep_x(s_tid);
            s_cls <= f_class(s_tid);
            -- vblank zone: no avid for 1024 clocks
            if data_in.avid = '1' then
                s_idle <= (others => '0');
            elsif s_idle /= 1023 then
                s_idle <= s_idle + 1;
            end if;
            if s_idle = 1023 then s_zone <= '1'; else s_zone <= '0'; end if;
            s_zone_d <= s_zone;
            s_zgo <= s_zone and not s_zone_d;
            -- width
            s_avq <= data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;
            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                c_hp   <= registers_in(6)(0);
                c_par  <= registers_in(6)(1);
                c_halo <= registers_in(6)(2);
                c_pal  <= registers_in(6)(3);
                c_osc  <= registers_in(6)(4);
                c_mode <= s_mode;
                case to_integer(s_xsr) is
                    when 4      => s_oxs <= to_unsigned(204, 9); z_vsh <= to_unsigned(4, 4);
                    when 3      => s_oxs <= to_unsigned(153, 9); z_vsh <= to_unsigned(5, 4);
                    when others => s_oxs <= to_unsigned(102, 9); z_vsh <= to_unsigned(6, 4);
                end case;
            end if;
            g_wm1 <= s_w - 1;
            s_oys <= f_oys(s_tid);
            -- stepped K1: equal eighths, a new zone latched only 8 counts inside it, the two ends always
            v_k := unsigned(registers_in(0));
            if v_k < 8 then
                s_mode <= (others => '0');
            elsif v_k > 1015 then
                s_mode <= (others => '1');
            elsif v_k(6 downto 3) /= "0000" and v_k(6 downto 3) /= "1111" then
                s_mode <= v_k(9 downto 7);
            end if;
            -- dav: the generated avid per stage (fabric taps to S; 33 + D .. from the ring)
            dav(0) <= '0';
            dav(1) <= g_avid;
            for i in 2 to S loop dav(i) <= dav(i - 1); end loop;
            dav(33 + D) <= a_q(0);
            for i in 34 + D to C_LAT + 1 loop dav(i) <= dav(i - 1); end loop;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- Generated avid (shell): parity-locked start 3/4 clocks after the source's avid rise, field-latched width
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
            g_end <= '0';
            if g_start = '1' then
                g_avid <= '1';
                g_cnt  <= (others => '0');
            elsif g_avid = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = g_wm1 or g_hsr = '1' then
                    g_avid <= '0';
                    g_end <= '1';
                end if;
            end if;
        end if;
    end process p_gavid;
    g_start <= '1' when (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') else '0';

    ---------------------------------------------------------------------------
    -- Source side (shell): oscillator lattice or camera luma -> 8-px cells, vertical slew, two horizontal slews, x K6
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_d : signed(12 downto 0);
        variable v_e : signed(12 downto 0);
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
            if c_osc = '1' then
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
                s_lb_ra <= s_wcol(10 downto 3) + 1;
            else
                s_wcol  <= (others => '0');
                s_lb_ra <= (others => '0');
            end if;
            if s_zone = '1' then s_cfirst <= '1';
            elsif s_lav = '1' and data_in.avid = '0' then s_cfirst <= '0'; end if;
            s_f1 <= '0';
            if s_lav = '0' then
                s_cur <= unsigned(s_lb_q(11 downto 0));
            else
                if s_lc = 0 then s_acc <= resize(s_lin, 11); else s_acc <= s_acc + s_lin; end if;
                if s_lc = 7 then
                    s_sum8  <= s_acc + s_lin;
                    s_old   <= s_cur;
                    s_cur   <= unsigned(s_lb_q(11 downto 0));
                    s_fcell <= s_lcell;
                    s_f1    <= '1';
                end if;
            end if;
            s_cf1 <= s_cfirst;
            v_d := signed(resize(s_sum8 & '0', 13)) - signed(resize(s_old, 13));
            case to_integer(z_vsh) is
                when 4      => v_d := signed(resize(s_old, 13)) + shift_right(v_d, 4);
                when 5      => v_d := signed(resize(s_old, 13)) + shift_right(v_d, 5);
                when others => v_d := signed(resize(s_old, 13)) + shift_right(v_d, 6);
            end case;
            if s_cf1 = '1' then s_new <= s_sum8 & '0'; else s_new <= unsigned(v_d(11 downto 0)); end if;
            s_wcell <= s_fcell;
            s_f2    <= s_f1;
            s_lb_we <= s_f2;
            s_lb_wa <= s_wcell;
            s_lb_wd <= "0000" & std_logic_vector(s_new);
            if s_cfirst = '1' then s_lv <= s_sum8 & '0'; else s_lv <= unsigned(s_lb_q(11 downto 0)); end if;
            v_e  := signed(resize(s_lv, 13)) - signed(resize(s_h1, 13));
            v_e  := signed(resize(s_h1, 13)) + shift_right(v_e, 4);
            s_h1 <= unsigned(v_e(11 downto 0));
            v_e  := signed(resize(s_h1, 13)) - signed(resize(s_h2, 13));
            v_e  := signed(resize(s_h2, 13)) + shift_right(v_e, 4);
            s_h2 <= unsigned(v_e(11 downto 0));
            s_lk <= s_h2(11 downto 4) * k6r;                                   -- luma x K6 (5 bits, glided)
            if c_osc = '1' then                                                 -- Osc at 2x the camera's level
                if s_lk(12) = '1' then s_lumk <= to_unsigned(255, 8);
                else s_lumk <= s_lk(11 downto 4); end if;
            else
                s_lumk <= s_lk(12 downto 5);
            end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- The microcoded per-field engine (runs in the background; yields the register file to the line engine)
    ---------------------------------------------------------------------------
    p_cpu : process(clk)
        variable v_op : integer range 0 to 15;
        variable v_ad : unsigned(7 downto 0);
        variable v_n  : unsigned(3 downto 0);
        variable v_b  : signed(48 downto 0);
        variable v_s  : signed(48 downto 0);
        variable v_ci : signed(48 downto 0);
        variable v_take : boolean;
        variable v_in : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            cpu_done <= '0';
            rf_we <= '0';
            v_op := to_integer(unsigned(ir(15 downto 12)));
            v_ad := unsigned(ir(11 downto 4));
            v_n  := unsigned(ir(3 downto 0));
            -- the one adder: ADD / SUB in C_EX, the multiply / arithmetic-shift step in C_MUL ((acc + b) >> 1); its controls
            -- come from registers set a cycle ahead (no state decode in front of the carry chain)
            v_ci := (others => '0'); v_ci(0) := r_ci;
            v_s := resize(acc, 49) + r_b + v_ci;
            r_aadd <= '0'; r_ash1 <= '0'; r_ci <= '0'; r_b <= (others => '0');
            case cst is
                when C_IDLE => null;
                when C_F0 =>
                    rom_a <= pc;
                    cst <= C_F1;
                when C_F1 =>
                    cst <= C_F2;
                when C_F2 =>
                    ir <= rom_q;
                    -- operand address (class / component indexed); the line engine owns the read port while busy
                    if le_busy = '0' and le_go = '0' then
                        if rom_q(3) = '1' then
                            rf_ra <= unsigned(rom_q(11 downto 4)) + shift_left(resize(s_cls, 8), 3);
                        elsif rom_q(2) = '1' and rom_q(15 downto 12) /= "1101" then
                            rf_ra <= unsigned(rom_q(11 downto 4)) + shift_left(resize(comp, 8), 4);
                        else
                            rf_ra <= unsigned(rom_q(11 downto 4));
                        end if;
                        cst <= C_F3;
                    end if;
                when C_F3 =>
                    cst <= C_F4;
                when C_F4 =>
                    opr <= signed(rf_q);
                    cst <= C_EX;
                    if v_op = 2 then r_aadd <= '1'; r_b <= resize(signed(rf_q), 49); end if;
                    if v_op = 3 then r_aadd <= '1'; r_b <= not resize(signed(rf_q), 49); r_ci <= '1'; end if;
                when C_EX =>
                    pc <= pc + 1;
                    cst <= C_F0;
                    case v_op is
                        when 0 =>                                   -- HLT: commit done; the next field's run starts at once
                            cpu_done <= '1'; pc <= (others => '0');
                        when 1 =>                                   -- LDA
                            acc <= opr; mq <= (others => '0');
                        when 2 | 3 =>                               -- ADD / SUB (acc from the adder, below)
                            mq <= (others => '0');
                        when 4 =>                                   -- STA (waits while the line engine owns the ports)
                            if le_busy = '1' or le_go = '1' then
                                pc <= pc; cst <= C_EX;
                            else
                                rf_we <= '1'; rf_wd <= std_logic_vector(acc);
                                if v_n(2) = '1' then rf_wa <= v_ad + shift_left(resize(comp, 8), 4); else rf_wa <= v_ad; end if;
                            end if;
                        when 5 =>                                   -- LDB
                            mb <= unsigned(opr(23 downto 0));
                        when 6 =>                                   -- MUL
                            acc <= (others => '0'); mq <= mb; cnt <= to_unsigned(23, 5); c_sar <= '0'; cst <= C_MUL;
                            r_aadd <= '1'; r_ash1 <= '1';
                            if mb(0) = '1' then r_b <= resize(opr, 49); end if;
                        when 7 =>                                   -- SHL n
                            cnt <= resize(v_n, 5); c_shl <= '1'; cst <= C_SH;
                        when 8 =>                                   -- SAR n (through the multiply step with b = 0)
                            cnt <= resize(v_n, 5); c_sar <= '1'; mq <= (others => '0'); cst <= C_MUL;
                            r_aadd <= '1'; r_ash1 <= '1';
                        when 9 =>                                   -- SLV a
                            if opr(3 downto 0) /= "0000" then
                                cnt <= resize(unsigned(opr(3 downto 0)) - 1, 5); c_shl <= '1'; cst <= C_SH;
                            end if;
                        when 10 =>                                  -- SETC
                            comp <= unsigned(acc(1 downto 0));
                        when 11 =>                                  -- INP
                            case to_integer(v_ad(2 downto 0)) is
                                when 1      => v_in := unsigned(registers_in(1));
                                when 2      => v_in := unsigned(registers_in(2));
                                when 3      => v_in := unsigned(registers_in(3));
                                when 4      => v_in := unsigned(registers_in(4));
                                when 5      => v_in := unsigned(registers_in(5));
                                when 6      => v_in := unsigned(registers_in(7));
                                when others => v_in := resize(c_mode, 10); c_pmode <= c_mode;
                            end case;
                            acc <= signed(resize(v_in, 48)); mq <= (others => '0');
                        when 13 =>                                  -- JMP
                            case to_integer(v_n(1 downto 0)) is
                                when 0      => v_take := true;
                                when 1      => v_take := c_hp = '1';
                                when 2      => v_take := acc(47) = '1';
                                when others => v_take := zone_pend = '0';
                            end case;
                            if v_take then pc <= v_n(3 downto 2) & v_ad; end if;
                            if v_n(1 downto 0) = "11" and zone_pend = '1' then zone_pend <= '0'; end if;
                        when others => null;
                    end case;
                when C_MUL =>
                    if c_sar = '0' then mq <= v_s(0) & mq(23 downto 1); end if;
                    if cnt = 0 then cst <= C_F0;
                    else
                        cnt <= cnt - 1;
                        r_aadd <= '1'; r_ash1 <= '1';
                        if mq(1) = '1' and c_sar = '0' then r_b <= resize(opr, 49); end if;   -- the next step adds on the next mq(0)
                    end if;
                when C_SH =>
                    acc <= acc(46 downto 0) & mq(23);
                    mq  <= mq(22 downto 0) & '0';
                    if cnt = 0 then cst <= C_F0; else cnt <= cnt - 1; end if;
            end case;
            if r_aadd = '1' then
                if r_ash1 = '1' then acc <= v_s(48 downto 1); else acc <= v_s(47 downto 0); end if;
            end if;
            -- zone events: start the engine on the first one; afterwards flag the zone for the WAIT; watchdog
            if s_zgo = '1' then
                if cpu_started = '0' then
                    cpu_started <= '1';
                    pc <= (others => '0'); cst <= C_F0; r_aadd <= '0';
                elsif zone_pend = '1' then
                    zone_pend <= '0';
                    pc <= (others => '0'); cst <= C_F0; r_aadd <= '0';      -- missed a whole field: restart
                else
                    zone_pend <= '1';
                end if;
            end if;
            -- the line engine's register-file accesses (it has priority)
            if le_rd = '1' then rf_ra <= le_ra; end if;
            if le_wr = '1' then rf_we <= '1'; rf_wa <= le_wa; rf_wd <= std_logic_vector(le_wd); end if;
        end if;
    end process p_cpu;

    ---------------------------------------------------------------------------
    -- After the commit: the tables s k (or cosh k), the active ports; the line engine loads line 0
    -- Line engine: at each line end, load the DDAs (X', T', Y' at once, W after its delayed run), then advance the
    -- seeds: SEED += E, E += EV2 for the four components.  Register-file reads give data two clocks later (le_q).
    ---------------------------------------------------------------------------
    p_le : process(clk)
        variable v_t : integer range 0 to 127;
        variable v_c : integer range 0 to 3;
        variable v_s : signed(47 downto 0);
    begin
        if rising_edge(clk) then
            le_go <= '0';
            if cpu_done = '1' or (g_end = '1' and cpu_started = '1') then le_go <= '1'; end if;
            if cpu_done = '1' then le_cm <= '1'; end if;
            -- table writer: T[k] = (k c + 128) >> 8 (the accumulators start at 128; p_tab writes their bits 23 .. 8)
            if tw_run = '1' then
                tw_acca <= tw_acca + resize(cqa, 25);
                tw_accb <= tw_accb + resize(cqb, 25);
                tw_k <= tw_k + 1;
                if tw_k = 255 then tw_run <= '0'; end if;
            end if;
            -- line engine sequence
            le_rd <= '0'; le_wr <= '0';
            for c in 0 to 3 loop dctl(c) <= "00000"; end loop;
            le_q <= signed(rf_q); le_qa <= le_q;
            if le_busy = '1' then
                le_t <= le_t + 1;
                v_t := to_integer(le_t);
                -- reads: component c (0..2) starts at 2c? interleave: X at 0, T at 1, Y at 6, W at 32
                case v_t is
                    when 0  => le_rd <= '1'; le_ra <= to_unsigned(16 * 0 + 11, 8);   -- X SEED
                    when 1  => le_rd <= '1'; le_ra <= to_unsigned(16 * 1 + 11, 8);   -- T SEED
                    when 2  => le_rd <= '1'; le_ra <= to_unsigned(16 * 0 + 14, 8);   -- X D0
                    when 3  => le_rd <= '1'; le_ra <= to_unsigned(16 * 1 + 14, 8);   -- T D0
                    when 4  => le_rd <= '1'; le_ra <= to_unsigned(16 * 0 + 15, 8);   -- X A2
                    when 5  => le_rd <= '1'; le_ra <= to_unsigned(16 * 1 + 15, 8);   -- T A2
                    when 6  => le_rd <= '1'; le_ra <= to_unsigned(16 * 2 + 11, 8);   -- Y SEED
                    when 8  => le_rd <= '1'; le_ra <= to_unsigned(16 * 2 + 14, 8);   -- Y D0
                    when 10 => le_rd <= '1'; le_ra <= to_unsigned(16 * 2 + 15, 8);   -- Y A2
                    when 32 => le_rd <= '1'; le_ra <= to_unsigned(16 * 3 + 11, 8);   -- W SEED
                    when 34 => le_rd <= '1'; le_ra <= to_unsigned(16 * 3 + 14, 8);   -- W D0
                    when 36 => le_rd <= '1'; le_ra <= to_unsigned(16 * 3 + 15, 8);   -- W A2
                    -- seed updates: read SEED, E -> write SEED + E ; read E, EV2 -> write E + EV2   (from 40)
                    when others =>
                        if v_t >= 40 and v_t < 72 then
                            v_c := (v_t - 40) / 8;
                            case (v_t - 40) mod 8 is
                                when 0 => le_rd <= '1'; le_ra <= to_unsigned(16 * v_c + 11, 8);
                                when 1 => le_rd <= '1'; le_ra <= to_unsigned(16 * v_c + 12, 8);
                                when 2 => le_rd <= '1'; le_ra <= to_unsigned(16 * v_c + 12, 8);
                                when 3 => le_rd <= '1'; le_ra <= to_unsigned(16 * v_c + 13, 8);
                                when others => null;
                            end case;
                        end if;
                end case;
                -- DDA control: component c with reads at s, s + 2, s + 4 -> a_ld s+3, d_en s+4, q_en/d_rst/a_ld s+5, d_en s+6, a_ld s+7
                --   (bits: 4 a_ld, 3 q_rst, 2 d_rst, 1 q_en, 0 d_en)
                case v_t is
                    when 3  => dctl(0) <= "11100";
                    when 4  => dctl(0) <= "00001"; dctl(1) <= "11100";
                    when 5  => dctl(0) <= "10110"; dctl(1) <= "00001";
                    when 6  => dctl(0) <= "00001"; dctl(1) <= "10110";
                    when 7  => dctl(0) <= "10000"; dctl(1) <= "00001";
                    when 8  => dctl(1) <= "10000";
                    when 9  => dctl(2) <= "11000";         -- Y': D <- SEED, Q <- 0
                    when 10 => dctl(2) <= "00010";         --     Q <- 0 + D
                    when 11 => dctl(2) <= "10000";         --     D <- D0
                    when 35 => dctl(3) <= "11100";
                    when 36 => dctl(3) <= "00001";
                    when 37 => dctl(3) <= "10110";
                    when 38 => dctl(3) <= "00001";
                    when 39 => dctl(3) <= "10000";
                    when others => null;
                end case;
                -- seed-update writes: data of reads at s (SEED), s+1 (E) arrive on le_qa / le_q at s + 3
                if v_t >= 45 and v_t < 77 then
                    v_c := (v_t - 45) / 8;
                    case (v_t - 45) mod 8 is
                        when 0 => le_wr <= '1'; le_wa <= to_unsigned(16 * v_c + 11, 8); le_wd <= le_qa + le_q;   -- SEED + E
                        when 2 => le_wr <= '1'; le_wa <= to_unsigned(16 * v_c + 12, 8); le_wd <= le_qa + le_q;   -- E + EV2
                        when others => null;
                    end case;
                end if;
                -- after a commit: read the committed draw values (thresholds, table constants, hue phase), then the tables
                if le_cm = '1' then
                    case v_t is
                        when 80 => le_rd <= '1'; le_ra <= to_unsigned(C_RF_LH1, 8);
                        when 81 => le_rd <= '1'; le_ra <= to_unsigned(C_RF_LOA, 8);
                        when 82 => le_rd <= '1'; le_ra <= to_unsigned(C_RF_LOB, 8);
                        when 83 => le_rd <= '1'; le_ra <= to_unsigned(C_RF_LOC, 8);
                        when 84 => le_rd <= '1'; le_ra <= to_unsigned(C_RF_LCA, 8);
                        when 85 => le_rd <= '1'; le_ra <= to_unsigned(C_RF_LCB, 8);
                        when 86 => le_rd <= '1'; le_ra <= to_unsigned(C_RF_LHUE, 8);
                        when 87 => le_rd <= '1'; le_ra <= to_unsigned(C_RF_KG6, 8);
                        when others => null;
                    end case;
                    case v_t is
                        when 84 => h1a <= le_q(11 downto 0);
                        when 85 => oa_r <= le_q(7 downto 0);
                        when 86 => ob_r <= le_q(7 downto 0);
                        when 87 => oc_r <= le_q(7 downto 0);
                        when 88 => cqa <= unsigned(le_q(15 downto 0));
                        when 89 => cqb <= unsigned(le_q(15 downto 0));
                        when 90 => huea <= unsigned(le_q(7 downto 0)); c_dmode <= c_pmode;
                        when 91 => k6r <= unsigned(le_q(12 downto 8));
                        when 92 => tw_run <= '1'; tw_k <= (others => '0'); tw_acca <= to_unsigned(128, 25); tw_accb <= to_unsigned(128, 25);
                                   le_cm <= '0'; le_busy <= '0';
                        when others => null;
                    end case;
                elsif v_t = 80 then
                    le_busy <= '0';
                end if;
            end if;
            if le_go = '1' then le_busy <= '1'; le_t <= (others => '0'); end if;
        end if;
    end process p_le;

    ---------------------------------------------------------------------------
    -- DDAs: Q += D, D += A while running (X', T', Y' on the generated avid, W 18 clocks later); loads from the A register
    ---------------------------------------------------------------------------
    p_dda : process(clk)
    begin
        if rising_edge(clk) then
            -- X'
            if dctl(0)(4) = '1' then ax <= le_q; end if;
            if dctl(0)(3) = '1' then qx <= (others => '0'); elsif dctl(0)(1) = '1' or g_avid = '1' then qx <= qx + dx(47 downto 12); end if;
            if dctl(0)(2) = '1' then dx <= (others => '0'); elsif dctl(0)(0) = '1' or g_avid = '1' then dx <= dx + ax; end if;
            -- T'
            if dctl(1)(4) = '1' then at <= le_q; end if;
            if dctl(1)(3) = '1' then qt <= (others => '0'); elsif dctl(1)(1) = '1' or g_avid = '1' then qt <= qt + dt(47 downto 12); end if;
            if dctl(1)(2) = '1' then dt <= (others => '0'); elsif dctl(1)(0) = '1' or g_avid = '1' then dt <= dt + at; end if;
            -- Y' (first order: D is loaded straight from the register file)
            if dctl(2)(4) = '1' then dy <= le_q(36 downto 0); end if;
            if dctl(2)(3) = '1' then qy <= (others => '0'); elsif dctl(2)(1) = '1' or g_avid = '1' then qy <= qy + dy(36 downto 6); end if;
            -- W (runs S - 1 clocks after the generated avid: its output is the stage S - 1 pixel's)
            if dctl(3)(4) = '1' then aw_r <= le_q(37 downto 0); end if;
            if dctl(3)(3) = '1' then qw <= (others => '0'); elsif dctl(3)(1) = '1' or dav(S - 1) = '1' then qw <= qw + dw(37 downto 8); end if;
            if dctl(3)(2) = '1' then dw <= (others => '0'); elsif dctl(3)(0) = '1' or dav(S - 1) = '1' then dw <= dw + aw_r; end if;
        end if;
    end process p_dda;

    ---------------------------------------------------------------------------
    -- Fold: entry (stage 1), NST single-stage steps (stage 1 + k), the D4 sort and the draw format (stage S)
    --   step: vs = a - t = a + tn + 1 ; a < t (vs < 0): (a, o, tn) -> (o, a, tn) ;
    --         else the x = tt reflection: tn' = tn + vs, s = tn + 2 vs = not x', (a, o, tn) -> (o, |x'|, tn')
    --   (vs, tn + vs and tn + 2 vs ripple together; the 2-stage form's s = tn + (not vs) + 1 = not a in the first case)
    ---------------------------------------------------------------------------
    p_fold : process(clk)
        variable vx, vy, vt : signed(WF - 1 downto 0);
        variable v1, w1, s2 : signed(WF - 1 downto 0);
        variable xs, ys, tt : signed(WF - 1 downto 0);
    begin
        if rising_edge(clk) then
            vx := qx(33 downto 12); vy := qy(28 downto 7); vt := qt(33 downto 12);
            -- overflow: the fold input range is +-8192 px
            if (qx(35) = qx(34) and qx(34) = qx(33)) and (qt(35) = qt(34) and qt(34) = qt(33)) and (qy(30) = qy(29) and qy(29) = qy(28)) then
                fovf(0) <= '0';
            else
                fovf(0) <= '1';
            end if;
            if vx(WF - 1) = '1' then fa(0) <= not vx; else fa(0) <= vx; end if;
            if vy(WF - 1) = '1' then fo(0) <= not vy; else fo(0) <= vy; end if;
            ftn(0) <= not vt;
            fpar(0) <= (vx(WF - 1) xor vy(WF - 1)) & '0';
            -- hue: log8 of t' (quarter px) at stage 1, into the side ring with the camera
            if vt(WF - 1) = '1' then e_lt <= (others => '0'); else e_lt <= f_log8(resize(unsigned(vt(WF - 2 downto 6)), 18)); end if;
            for k in 0 to NST - 1 loop
                v1 := fa(k) + ftn(k) + 1;
                w1 := ftn(k) + v1;
                s2 := ftn(k) + shift_left(v1, 1);
                if v1(WF - 1) = '1' then
                    ftn(k + 1) <= ftn(k); fo(k + 1) <= fa(k); fpar(k + 1) <= fpar(k);
                else
                    ftn(k + 1) <= w1;
                    if s2(WF - 1) = '1' then fo(k + 1) <= not s2; else fo(k + 1) <= s2; end if;
                    fpar(k + 1) <= (fpar(k)(1) xor (not s2(WF - 1))) & (not fpar(k)(0));
                end if;
                fa(k + 1) <= fo(k);
                fovf(k + 1) <= fovf(k);
            end loop;
            -- stage S: sort, unconverged, draw format (quarter px, saturated)
            tt := not ftn(NST);
            if fo(NST) > fa(NST) then xs := fo(NST); ys := fa(NST); s18_p(1) <= not C_ODD; else xs := fa(NST); ys := fo(NST); s18_p(1) <= C_ODD; end if;
            s18_p(2) <= fpar(NST)(1); s18_p(0) <= fpar(NST)(0);
            if fa(NST) > tt or fo(NST) > tt or fovf(NST) = '1' then s18_u <= '1'; else s18_u <= '0'; end if;
            if xs(WF - 1 downto WF - 2) /= "00" then s18_x <= (others => '1'); else s18_x <= unsigned(xs(WF - 3 downto 6)); end if;
            if ys(WF - 1 downto WF - 2) /= "00" then s18_y <= (others => '1'); else s18_y <= unsigned(ys(WF - 3 downto 6)); end if;
            if tt(WF - 1) = '1' then s18_t <= (others => '0');
            elsif tt(WF - 2) = '1' then s18_t <= (others => '1');
            else s18_t <= unsigned(tt(WF - 3 downto 6)); end if;
        end if;
    end process p_fold;

    ---------------------------------------------------------------------------
    -- Draw (stages 19 + D .. 27 + D; the block comments give the stage without + D)
    ---------------------------------------------------------------------------
    p_draw : process(clk)
        variable vw : signed(15 downto 0);
        variable v_d : signed(19 downto 0);
        variable vcv : signed(13 downto 0);
        variable vhl : signed(9 downto 0);
        variable vh2 : signed(13 downto 0);
        variable vab, vac, vbc : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            if c_dmode(2 downto 1) = "11" then c_mir <= '1'; else c_mir <= '0'; end if;
            -- 19 (= stage S, beside the sort): |w| (quarter px) and its sign (W runs a clock early: qw is stage S - 1)
            vw := qw(29 downto 14);
            if vw(15) = '1' then d19_aw <= unsigned(-vw); d19_wn <= '1'; else d19_aw <= unsigned(vw); d19_wn <= '0'; end if;
            -- 20: log8 |w| ; the |w| byte ; Halo-outside ; carry (the tables read the sort registers at 19)
            d20_x <= s18_x; d20_y <= s18_y;
            if d19_aw = 0 then d20_lw <= (others => '0'); else d20_lw <= f_log8(resize(d19_aw, 18)); end if;
            if d19_aw > 255 then daw(20 + D) <= (others => '1'); else daw(20 + D) <= d19_aw(7 downto 0); end if;
            dho(20 + D) <= c_halo and d19_wn;
            dp(20 + D) <= s18_p; du(20 + D) <= s18_u;
            -- 21: table data -> fabric (T[hi] < 2^14 ; only T[lo] >> 7 reaches the products)
            f_g0 <= unsigned(q_g0(13 downto 0)); f_g1 <= unsigned(q_g1(15 downto 7));
            f_g2 <= unsigned(q_g2(13 downto 0)); f_g3 <= unsigned(q_g3(15 downto 7));
            f_h0 <= unsigned(q_h0(13 downto 0)); f_h1 <= unsigned(q_h1(15 downto 7));
            f_h2 <= unsigned(q_h2(13 downto 0)); f_h3 <= unsigned(q_h3(15 downto 7));
            d21_x <= d20_x; d21_y <= d20_y; d21_lw <= d20_lw;
            daw(21 + D) <= daw(20 + D); dho(21 + D) <= dho(20 + D);
            dp(21 + D) <= dp(20 + D); du(21 + D) <= du(20 + D);
            -- 22: the four products ((T[hi] << 8) + T[lo]) >> 7 = 2 T[hi] + T[lo] >> 7 ; the per-family line offsets into
            --     the forms ; depth = log8 t' - log8 |w| -> hue, depth glow ; the camera from the side ring
            d22_pxt <= signed(resize(shift_left(resize(f_g0, 17), 1) + resize(f_g1, 17), 18));
            d22_pyt <= signed(resize(shift_left(resize(f_h0, 17), 1) + resize(f_h1, 17), 18));
            d22_pxy <= signed(resize(shift_left(resize(f_g2, 17), 1) + resize(f_g3, 17), 18));
            d22_pyx <= signed(resize(shift_left(resize(f_h2, 17), 1) + resize(f_h3, 17), 18));
            d22_xo  <= resize(oa_r, 18) - signed(resize(d21_x, 18));
            d22_s1o <= signed(resize(d21_x, 18)) + signed(resize(d21_y, 18)) + resize(ob_r, 18);
            d22_xmo <= signed(resize(d21_x, 18)) - signed(resize(d21_y, 18)) + resize(ob_r, 18);
            d22_y3o <= signed(shift_left(resize(d21_y, 18), 1)) + signed(resize(d21_y, 18)) + resize(oc_r, 18);
            vhl := signed(resize(unsigned(sr_q(15 downto 8)), 10)) - signed(resize(d21_lw, 10));
            vh2 := shift_left(resize(vhl, 14), 3) + shift_left(resize(vhl, 14), 2) + resize(vhl, 14) + resize(shift_right(vhl, 1), 14);
            d22_hue <= huea - unsigned(vh2(7 downto 0));
            vhl := vhl - 26;
            if vhl(9) = '1' then d22_gd <= (others => '0'); elsif vhl > 7 then d22_gd <= "1111"; else d22_gd <= unsigned(vhl(2 downto 0)) & '0'; end if;
            dlk(22 + D) <= unsigned(sr_q(7 downto 0));
            daw(22 + D) <= daw(21 + D); dho(22 + D) <= dho(21 + D);
            dp(22 + D) <= dp(21 + D); du(22 + D) <= du(21 + D);
            -- 23: La = Pxt + (oA - x) ; Lb partial (mirror: x - y + oB) ; Lc partial ; 3 Pyt
            d23_la <= resize(d22_pxt, 20) + resize(d22_xo, 20);
            if c_mir = '1' then d23_lb1 <= resize(d22_xmo, 20); else d23_lb1 <= resize(d22_s1o, 20) - resize(d22_pxt, 20); end if;
            d23_lc1 <= resize(d22_y3o, 20) + resize(d22_pyx, 20) - resize(d22_pxy, 20);
            d23_p3 <= shift_left(resize(d22_pyt, 20), 2) - resize(d22_pyt, 20);
            d23_pyt <= d22_pyt;
            d23_hue <= d22_hue;
            dp(23 + D) <= dp(22 + D); du(23 + D) <= du(22 + D);
            dlk(23 + D) <= dlk(22 + D);
            -- 24: Lb = s1 + oB - Pxt - Pyt (Wythoff) ; Lc = 3y + oC + Pyx - Pxy - 3 Pyt
            d24_la <= d23_la;
            if c_mir = '1' then d24_lb <= d23_lb1; else d24_lb <= d23_lb1 - resize(d23_pyt, 20); end if;
            d24_lc <= d23_lc1 - d23_p3;
            d24_hue <= d23_hue;
            dp(24 + D) <= dp(23 + D); du(24 + D) <= du(23 + D);
            dlk(24 + D) <= dlk(23 + D);
            -- 25: signs ; |forms| scaled and saturated at 127 (coverage is 0 from d = 127 on)
            d25_oa <= not d24_la(19);
            if d24_lb(19) = '1' or d24_lb = 0 then d25_ob <= '1'; else d25_ob <= '0'; end if;
            if d24_lc(19) = '1' or d24_lc = 0 then d25_mc <= '1'; else d25_mc <= '0'; end if;
            v_d := abs(d24_la);
            if v_d(19 downto 7) /= 0 then d25_aa <= (others => '1'); else d25_aa <= unsigned(v_d(6 downto 0)); end if;
            v_d := abs(d24_lb); v_d := v_d - shift_right(v_d, 2);
            if v_d(19 downto 7) /= 0 then d25_ab <= (others => '1'); else d25_ab <= unsigned(v_d(6 downto 0)); end if;
            v_d := abs(d24_lc); v_d := shift_right(v_d, 1) - shift_right(v_d, 4);
            if v_d(19 downto 7) /= 0 then d25_ac <= (others => '1'); else d25_ac <= unsigned(v_d(6 downto 0)); end if;
            d25_hue <= d24_hue;
            dp(25 + D) <= dp(24 + D); du(25 + D) <= du(24 + D);
            dlk(25 + D) <= dlk(24 + D);
            -- 26: pairwise minima ; region (Wythoff) or all three (mirror modes) ; parity ; h + 1.5 lumk ; hue ROM address
            if d25_aa < d25_ab then vab := d25_aa; else vab := d25_ab; end if;
            if d25_aa < d25_ac then vac := d25_aa; else vac := d25_ac; end if;
            if d25_ab < d25_ac then vbc := d25_ab; else vbc := d25_ac; end if;
            if c_mir = '1' then
                if d25_aa < d25_ab and d25_aa < d25_ac then d26_d <= d25_aa; else d26_d <= vbc; end if;
                d26_reg <= "00";
                if c_dmode(0) = '0' then d26_par <= dp(25 + D)(2) xor dp(25 + D)(0); else d26_par <= dp(25 + D)(2) xor dp(25 + D)(1) xor dp(25 + D)(0); end if;
            elsif d25_oa = '1' and d25_ob = '1' then
                d26_reg <= "00"; d26_par <= dp(25 + D)(0); d26_d <= vab;
            elsif d25_oa = '0' and d25_mc = '1' then
                d26_reg <= "01"; d26_par <= dp(25 + D)(1); d26_d <= vac;
            else
                d26_reg <= "10"; d26_par <= dp(25 + D)(2); d26_d <= vbc;
            end if;
            d26_hp <= resize(h1a, 14) + signed(resize(dlk(25 + D), 14)) + signed(resize(dlk(25 + D)(7 downto 1), 14));
            hue_a <= d25_hue;
            du(26 + D) <= du(25 + D);
            dlk(26 + D) <= dlk(25 + D);
            -- 27: coverage = clamp(((h + 1.5 lumk - 16 d) >> 2) + 8, 0, 16)  (0 when unconverged)
            vcv := shift_right(d26_hp - signed(resize(shift_left(resize(d26_d, 11), 4), 14)), 2) + 8;
            if du(26 + D) = '1' or vcv(13) = '1' then d27_cov <= (others => '0');
            elsif vcv > 16 then d27_cov <= to_unsigned(16, 5);
            else d27_cov <= unsigned(vcv(4 downto 0)); end if;
            d27_reg <= d26_reg; d27_par <= d26_par;
            dlk(27 + D) <= dlk(26 + D);
        end if;
    end process p_draw;

    ---------------------------------------------------------------------------
    -- Colour (stages 28 + D .. 34 + D): fill + camera light, line blend by coverage, rim (glow / halo)
    ---------------------------------------------------------------------------
    p_col : process(clk)
        variable vi : integer range 0 to 15;
        variable vf, vgl : std_logic_vector(31 downto 0);
        variable vy, vu, vv : signed(11 downto 0);
        variable vl : unsigned(7 downto 0);
        variable vd : signed(15 downto 0);
        variable vg : unsigned(3 downto 0);
        variable vby, vbu, vbv : unsigned(9 downto 0);
        variable v_aw : unsigned(7 downto 0);
        variable v_gw, v_gd : unsigned(3 downto 0);
        variable v_h : unsigned(10 downto 0);
        variable vpa, vpb : signed(15 downto 0);
        variable vl_c : std_logic_vector(31 downto 0);
    begin
        if rising_edge(clk) then
            -- 28: fill colour + camera light ; line colour ; c3
            if c_par = '1' then vi := to_integer(unsigned'(c_pal & d27_reg & d27_par)); else vi := to_integer(unsigned'(c_pal & "110")); end if;
            vf := C_PC_FILL(vi);
            vl := dlk(27 + D);
            vy := signed(resize(f_y(vf), 12)); vu := signed(resize(f_u(vf), 12)); vv := signed(resize(f_v(vf), 12));
            if c_pal = '1' then                                  -- Aurora: Y + 2 l, U - l / 8, V + l / 4
                vy := vy + signed(resize(shift_left(resize(vl, 11), 1), 12));
                vu := vu - signed(resize(shift_right(vl, 3), 12));
                vv := vv + signed(resize(shift_right(vl, 2), 12));
            else                                                 -- Woodcut: Y - 3 l / 4, U + l / 4, V - l / 8
                vy := vy - signed(resize(shift_right(shift_left(resize(vl, 11), 1) + resize(vl, 11), 2), 12));
                vu := vu + signed(resize(shift_right(vl, 2), 12));
                vv := vv - signed(resize(shift_right(vl, 3), 12));
            end if;
            -- (no clamps: Woodcut fills have Y >= 281 and lose <= 191, Aurora fills Y <= 348 and gain <= 510; chroma moves
            --  <= 63 from 313 .. 744: poincare.py asserts it)
            -- line colour (Aurora: the hue ROM, address at 26 ; Woodcut: the ink) ; chroma: the line's from half coverage
            if c_pal = '1' then vl_c := hue_q; else vl_c := C_PC_MISC(2); end if;
            c28_fy <= unsigned(vy(9 downto 0)); c28_ly <= f_y(vl_c);
            if d27_cov(4 downto 3) /= "00" then c28_u <= f_u(vl_c); c28_v <= f_v(vl_c);
            else c28_u <= unsigned(vu(9 downto 0)); c28_v <= unsigned(vv(9 downto 0)); end if;
            c28_c3 <= d27_cov(4 downto 1);
            -- 29: luma line - fill ; chroma switches at half coverage
            c29_dy <= signed(resize(c28_ly, 12)) - signed(resize(c28_fy, 12));
            c29_fy <= c28_fy; c29_c3 <= c28_c3;
            c29_aw <= unsigned(lr_q(7 downto 0)); c29_ho <= lr_q(8); c29_un <= lr_q(9); c29_gd <= unsigned(lr_q(13 downto 10));   -- ring -> fabric
            c29_u <= c28_u; c29_v <= c28_v;
            -- 30: dy c3 (two partials and their sum)
            vd := resize(c29_dy, 16);
            if c29_c3(1 downto 0) = "11" then vpa := vd + shift_left(vd, 1);
            elsif c29_c3(1 downto 0) = "10" then vpa := shift_left(vd, 1);
            elsif c29_c3(1 downto 0) = "01" then vpa := vd;
            else vpa := (others => '0'); end if;
            if c29_c3(3 downto 2) = "11" then vpb := shift_left(vd, 2) + shift_left(vd, 3);
            elsif c29_c3(3 downto 2) = "01" then vpb := shift_left(vd, 2);
            elsif c29_c3(3 downto 2) = "10" then vpb := shift_left(vd, 3);
            else vpb := (others => '0'); end if;
            c30_pa <= vpa + vpb;
            -- the base the line blends into and the glow starts from: Halo outside the dark field, unconverged the glow
            -- colour (no line), else the fill ; G - base (luma)
            if c_pal = '1' then vgl := C_PC_MISC(1); else vgl := C_PC_MISC(0); end if;
            if c29_ho = '1' then
                c30_fy <= f_y(C_PC_MISC(4)); c30_u <= f_u(C_PC_MISC(4)); c30_v <= f_v(C_PC_MISC(4));
                c30_gfy <= signed(resize(f_y(vgl), 12)) - signed(resize(f_y(C_PC_MISC(4)), 12));
            elsif c29_un = '1' then
                c30_fy <= f_y(vgl); c30_u <= f_u(vgl); c30_v <= f_v(vgl);
                c30_gfy <= (others => '0');
            else
                c30_fy <= c29_fy; c30_u <= c29_u; c30_v <= c29_v;
                c30_gfy <= signed(resize(f_y(vgl), 12)) - signed(resize(c29_fy, 12));
            end if;
            c30_kill <= c29_ho or c29_un;
            -- 30: the late ring -> the glow g = max(|w| glow, depth glow, 15 if unconverged), the halo law, flags
            v_aw := c29_aw; v_gd := c29_gd;
            if v_aw >= 36 then v_gw := (others => '0');
            else v_h := shift_right(to_unsigned(36, 11) - resize(v_aw, 11), 1);
                 if v_h > 15 then v_gw := "1111"; else v_gw := v_h(3 downto 0); end if; end if;
            if c29_un = '1' then c30_g <= "1111"; elsif v_gd > v_gw then c30_g <= v_gd; else c30_g <= v_gw; end if;
            if v_aw > 180 then c30_hh <= (others => '0');
            else v_h := to_unsigned(180, 11) - resize(v_aw, 11); v_h := shift_right(shift_left(v_h, 2) + v_h, 6);
                 if v_h > 15 then c30_hh <= "1111"; else c30_hh <= v_h(3 downto 0); end if; end if;
            c30_ho <= c29_ho; c30_un <= c29_un;
            -- 31: C = base + (L - F) c3 / 8 (0 off the fill) ; G - C ; (C + G) / 2 chroma
            vd := shift_right(c30_pa, 3);                                        -- (L - F) c3 / 8
            if c30_kill = '1' then vd := (others => '0'); end if;
            vy := signed(resize(c30_fy, 12)) + vd(11 downto 0);                  -- in 64 .. 1023
            c31_y <= unsigned(vy(9 downto 0)); c31_u <= c30_u; c31_v <= c30_v;
            c31_gy <= c30_gfy - vd(11 downto 0);                                 -- G - C = (G - base) - (L - F) c3 / 8
            vbu := resize(shift_right(resize(f_u(vgl), 11) + resize(c30_u, 11), 1), 10); c31_au <= vbu;
            vbv := resize(shift_right(resize(f_v(vgl), 11) + resize(c30_v, 11), 1), 10); c31_av <= vbv;
            if c30_ho = '1' then c31_g <= c30_hh; else c31_g <= c30_g; end if;
            -- 32: (G - C) g (luma, 4 bits: two partials and their sum) ; chroma C / (C + G) / 2 / G by g < 8 / < 12 / else
            vg := c31_g;
            vd := resize(c31_gy, 16);
            if vg(1 downto 0) = "11" then vpa := vd + shift_left(vd, 1);
            elsif vg(1 downto 0) = "10" then vpa := shift_left(vd, 1);
            elsif vg(1 downto 0) = "01" then vpa := vd;
            else vpa := (others => '0'); end if;
            if vg(3 downto 2) = "11" then vpb := shift_left(vd, 2) + shift_left(vd, 3);
            elsif vg(3 downto 2) = "01" then vpb := shift_left(vd, 2);
            elsif vg(3 downto 2) = "10" then vpb := shift_left(vd, 3);
            else vpb := (others => '0'); end if;
            c32_pa <= vpa + vpb;
            if vg(3) = '0' then c32_u <= c31_u; c32_v <= c31_v;
            elsif vg(2) = '0' then c32_u <= c31_au; c32_v <= c31_av;
            else c32_u <= f_u(vgl); c32_v <= f_v(vgl); end if;
            c32_y <= c31_y;
            -- 33: R = C + ((G - C) g) >> 4 (luma) ; chroma as chosen
            vd := signed(resize(c32_y, 16)) + shift_right(c32_pa, 4);               -- between C and G: no clamp needed
            c33_k2(0) <= unsigned(vd(9 downto 0));
            c33_k2(1) <= c32_u; c33_k2(2) <= c32_v;
            -- 34: black off the generated avid
            if dav(33 + D) = '0' then
                s_y35 <= C_KY; s_u35 <= C_KU; s_v35 <= C_KV;
            else
                s_y35 <= c33_k2(0); s_u35 <= c33_k2(1); s_v35 <= c33_k2(2);
            end if;
        end if;
    end process p_col;

    ---------------------------------------------------------------------------
    -- Output conditioning (shell): [1 2 1]/4 on Y, U, V (centred on stage 36 + D), luma 13/16, the blanking gate
    -- (stage 37 + D = C_LAT)
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s  : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
        variable v_y  : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- [1 2 1]/4 (the input is black off the generated avid)
            o_y1 <= s_y35; o_y2 <= o_y1; o_u1 <= s_u35; o_u2 <= o_u1; o_v1 <= s_v35; o_v2 <= o_v1;
            v_s := resize(s_y35, 12) + shift_left(resize(o_y1, 12), 1) + resize(o_y2, 12); s_y36 <= v_s(11 downto 2);
            v_s := resize(s_u35, 12) + shift_left(resize(o_u1, 12), 1) + resize(o_u2, 12); s_u36 <= v_s(11 downto 2);
            v_s := resize(s_v35, 12) + shift_left(resize(o_v1, 12), 1) + resize(o_v2, 12); s_v36 <= v_s(11 downto 2);
            -- luma 13/16 toward black and the blanking gate (output register)
            if s_y36 > 64 then v_dl := s_y36 - 64; else v_dl := (others => '0'); end if;
            v_y := s_y36 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            if dav(C_LAT - 1) = '1' then
                s_yo <= v_y; s_uo <= s_u36; s_vo <= s_v36;
            else
                s_yo <= to_unsigned(64, 10); s_uo <= to_unsigned(512, 10); s_vo <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    s_io_align_in.y       <= std_logic_vector(s_yo);
    s_io_align_in.u       <= std_logic_vector(s_uo);
    s_io_align_in.v       <= std_logic_vector(s_vo);
    s_io_align_in.hsync_n <= y_q(0);
    s_io_align_in.vsync_n <= y_q(1);
    s_io_align_in.field_n <= y_q(2);
    s_io_align_in.avid    <= dav(C_LAT);

    -- IO-align pad: video and syncs delayed together, so only the total
    -- latency changes (26 -> 28).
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

end architecture poincare;
