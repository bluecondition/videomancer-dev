-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Cabana v0.3.0 -- Heirloom photo set 2, program 7, rebuilt from the photo WIN_20220311_00_56_10.
-- v0.3.0 (2026-12-15): uniform Heirloom controls (K4 Motion, K5 Palette 10 steps, S7 Pillar, S9 Teeth,
-- S10 Wash Photo / Rings = the old K4 knob, S11 default Osc); latency 32.
--
-- The photo: cyan / orange awning stripes in three tiers (a comb of straight teeth under an arch with glowing
-- tips, a drape whose stripes fan out to the right below the first seam, a coarser lower drape) over a soft pastel
-- wash (pink, lime, a green rounded frame at the right, a green block at the upper left, a lime haze band with
-- teal / red ticks at the top), a black-to-grey pillar at the left, dotted seams.  Two generators and a key:
--
--   stripes  ONE oscillator.  phi = smax(phiL, phiR) (a smooth max with a 1.2-cycle knee), phiL / phiR linear in x
--            per line (two per-pixel accumulators), phiR shifted by the slide E(d) of the tier depth d:
--            E = gP (0.6288 d + 57.13 (1 - (1 - min(d, 120) / 120)^2)) + S-curve; the comb tier is straight bars
--            under an arch envelope (a second-order DDA) with tip / fade / glow from a ROM
--   wash     max of a rounded-rect frame ring, a rounded-rect block with a cyan lean and a wavy haze band, times the
--            S10 Wash gain, through a lerped 16-level pastel palette; inks keyed over it
--
--   K1  Stripes  oscillator pitch 0.25x .. 4x (all tiers keep their ratios)
--   K2  Tiers    seam height and tier period (left: a tall comb; centre: the photo; right: six stacked tiers)
--   K3  Arch     the comb envelope (0 a flat fringe .. 1023 organ pipes to the top)
--   K4  Motion   depth of the LFO bank (frame figure-8 / block against it, drape sway, lower-tier lean, seams,
--                haze drift, pillar breath, tooth bob wave, palette phase + tick crawl)
--   K5  Palette  10 steps: Photo / Candy (magenta and white on mint / lemon) / Vega / Ultra / Moss / Mint / Terra /
--                Ember / Ocean / Gold (steps 2..9 recolour the finished picture from C_KPAL: step & warm & tone band)
--   K6  Camera   ((K6 + K6^2) / 2 law) geometry only: a smooth copy of the picture (8-px cells, a 16-line and
--                two 32-px one-poles, read ahead) warps every x-driven element sideways (stripes, ticks, haze,
--                wash blobs, block, pillar edge, seam dots; a slew-limited column skip / repeat, never folding),
--                holds each comb tooth's height at its wrap (floored at 16 lines) and swells / thins the orange
--                fraction along every stripe
--   S7  Pillar   Left / Pair
--   S8  Lean     Fan / Tent (the stripes mirror about the centre and lean outward; no slow pattern)
--   S9  Teeth    Round / Pennant (pointed teeth, and every drape stripe a pennant with the wash between)
--   S10 Wash     Photo / Rings: the wash's contour gain (the old K4 knob at 512 = the photo, or at 1023 = 4x,
--                dense contour rings); instant
--   S11 Source   Video / Osc
--   P12 Drape    the slide: 0 straight bars .. 50 % the photo .. 100 % the stripes curl into S-curves
--
-- Engine: keyhole's microcoded field machine (256 x 52 program ROM, 256 x 16 register file, one serial multiplier,
-- exp ROM, restoring divider, plus a chained-K mode and the divider write-back) runs the glides, 8 LFOs and every
-- field constant; a 27-slot per-line engine on its own multiplier reads its operands from the same register file
-- and computes the next line's tier, slide, phases, duties, envelopes, blob rows and pillar edge; a 21-stage pixel
-- path, then the K5 palette stage (4 clocks).  Virtual 1080-line coordinates (SD shows the centre 4:3 = the photo).
-- Output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16 (8-sample delay in block RAM, per-line resync), luma
-- [1 2 1]/4 and x 13/16, blanking gate.
-- Colours in the hardware convention (u = Cr).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.cabana_pkg.all;
use work.all;

architecture cabana of program_top is
    constant C_LAT : integer := 32;   -- = processing_delay_clks (v0.3.0: +4 for the K5 palette stage)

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
    -- ones'-complement magnitude (x xor sign): |x| for x >= 0, |x| - 1 below
    function f_oabs(v : signed) return unsigned is
    begin
        if v(v'high) = '1' then return unsigned(not v); else return unsigned(v); end if;
    end function;

    -- comparisons with a constant as plain logic (no carry chain): x >= k by the LSB-first recurrence
    -- r(i) = x(i..0) >= k(i..0); the others derive from it (signed: the sign bit, then the low bits)
    function f_uge(x : unsigned; k : integer) return boolean is
        variable xv : unsigned(x'length - 1 downto 0) := x;
        variable r  : std_logic := '1';
        variable kk : integer := k;
    begin
        if k <= 0 then return true; end if;
        for i in 0 to x'length - 1 loop
            if kk mod 2 = 1 then r := xv(i) and r; else r := xv(i) or r; end if;
            kk := kk / 2;
        end loop;
        if kk /= 0 then return false; end if;
        return r = '1';
    end function;
    function f_ugt(x : unsigned; k : integer) return boolean is begin return f_uge(x, k + 1); end function;
    function f_ult(x : unsigned; k : integer) return boolean is begin return not f_uge(x, k); end function;
    function f_ule(x : unsigned; k : integer) return boolean is begin return not f_uge(x, k + 1); end function;
    function f_sge(x : signed; k : integer) return boolean is
        variable xv : signed(x'length - 1 downto 0) := x;
    begin
        if k >= 0 then
            return xv(x'length - 1) = '0' and f_uge(unsigned(xv(x'length - 2 downto 0)), k);
        else
            return xv(x'length - 1) = '0' or f_uge(unsigned(xv(x'length - 2 downto 0)), k + 2 ** (x'length - 1));
        end if;
    end function;
    function f_sgt(x : signed; k : integer) return boolean is begin return f_sge(x, k + 1); end function;
    function f_slt(x : signed; k : integer) return boolean is begin return not f_sge(x, k); end function;
    function f_sle(x : signed; k : integer) return boolean is begin return not f_sge(x, k + 1); end function;

    -- one partial product of (ink - wash) x alpha: d << k where the alpha bit is set
    function f_gate(d : signed(10 downto 0); b : std_logic; k : natural) return signed is
        variable v : signed(14 downto 0);
    begin
        if b = '1' then v := shift_left(resize(d, 15), k); else v := (others => '0'); end if;
        return v;
    end function;

    -- field machine clamp limits (post 2..7)
    function f_lim(p : unsigned(2 downto 0)) return signed is
    begin
        case to_integer(p) is
            when 2      => return to_signed(15, 34);
            when 3      => return to_signed(255, 34);
            when 4      => return to_signed(1023, 34);
            when 5      => return to_signed(511, 34);
            when 6      => return to_signed(4095, 34);
            when others => return to_signed(40960, 34);
        end case;
    end function;

    function f_gtlim(r : signed(33 downto 0); p : unsigned(2 downto 0)) return boolean is
        variable u : unsigned(32 downto 0) := unsigned(r(32 downto 0));
    begin
        if r(33) = '1' then return false; end if;
        case to_integer(p) is
            when 2      => return f_ugt(u, 15);
            when 3      => return f_ugt(u, 255);
            when 4      => return f_ugt(u, 1023);
            when 5      => return f_ugt(u, 511);
            when 6      => return f_ugt(u, 4095);
            when others => return f_ugt(u, 40960);
        end case;
    end function;

    attribute no_rw_check : boolean;
    -- camera cell store: one vertical one-pole state (16 bits) per 8-pixel cell (the update reads a cell ahead,
    -- the pixel side C_CB_CRA cells further)
    type t_ram is array (0 to 255) of std_logic_vector(15 downto 0);
    signal lb : t_ram := (others => (others => '0'));
    attribute no_rw_check of lb : signal is true;
    signal s_lb_ra : unsigned(7 downto 0) := (others => '0');
    signal s_lb_q  : std_logic_vector(15 downto 0) := (others => '0');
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
    signal r_kn_a  : unsigned(7 downto 0) := (others => '0');
    signal r_kn_q  : std_logic_vector(15 downto 0) := (others => '0');
    signal r_bob_a : unsigned(7 downto 0) := (others => '0');
    signal r_bob_q : std_logic_vector(7 downto 0) := (others => '0');
    signal r_cm_a  : unsigned(8 downto 0) := (others => '0');
    signal r_cm_q  : std_logic_vector(15 downto 0) := (others => '0');
    signal r_pf_a, r_pb_a : unsigned(8 downto 0) := (others => '0');
    signal r_pf_q, r_pb_q : std_logic_vector(7 downto 0) := (others => '0');
    signal r_pal_a : unsigned(7 downto 0) := (others => '0');
    signal r_ink_a : unsigned(6 downto 0) := (others => '0');
    signal r_pal_q, r_ink_q : std_logic_vector(31 downto 0) := (others => '0');

    -- source side: oscillator lattice and the camera filter (one signal, three taps)
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(10 downto 0) := (others => '0');   -- 11 bits: 2048 x 128 / 2048 x 96 whole lattice periods
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_lav, s_f1, s_f2 : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal s_curm, s_oldm, s_newm : unsigned(15 downto 0) := (others => '0');
    signal s_ncell : unsigned(7 downto 0) := to_unsigned(239, 8);   -- last cell of a line (field-latched width / 8 - 1)
    signal s_pv    : std_logic_vector(1 downto 0) := (others => '0'); -- the read 1 / 2 clocks ago was the pixel side's
    signal s_lvm : unsigned(15 downto 0) := (others => '0');
    signal s_hm1, s_hm2 : unsigned(15 downto 0) := (others => '0');
    signal s_dm : signed(9 downto 0) := (others => '0');
    -- camera product M = |L - mean| x KB from a block-RAM table (T[i] = i KB, rebuilt after each field program)
    type t_tab is array (0 to 255) of std_logic_vector(15 downto 0);
    signal tbm : t_tab := (others => (others => '0'));
    attribute no_rw_check of tbm : signal is true;
    signal tb_run : std_logic := '0';
    signal tb_i   : unsigned(7 downto 0) := (others => '0');
    signal tb_vm  : unsigned(15 downto 0) := (others => '0');
    signal r_tbm_a : unsigned(7 downto 0) := (others => '0');
    signal r_tbm_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_tbm  : unsigned(15 downto 0) := (others => '0');
    signal s_bn1, s_bn2, s_bn3 : std_logic := '0';
    -- the three camera terms (one stream, read by each user at its own stage): warp target (h), tooth height
    -- (virtual lines), orange fraction (fr8)
    signal s_cw   : signed(9 downto 0) := (others => '0');
    signal s_ct   : signed(7 downto 0) := (others => '0');
    signal s_cd   : signed(8 downto 0) := (others => '0');
    signal s_sum : unsigned(25 downto 0) := (others => '0');
    -- warp tracker: displacement tq (h) follows s_cw by one pixel step a pixel at most; t_d = the step of the
    -- next pixel ("00" single, "01" double, "10" none), t_dsr = t_d delayed for the later accumulators
    signal tq    : signed(9 downto 0) := (others => '0');
    signal t_d   : std_logic_vector(1 downto 0) := (others => '0');
    type t_dsr_a is array (0 to 16) of std_logic_vector(1 downto 0);
    signal t_dsr : t_dsr_a := (others => (others => '0'));

    -- timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_sd   : std_logic := '0';                                 -- SD: x0 = 480 h
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

    signal s_teeth, s_s8, s_pair, s_wash, s_src : std_logic := '0';   -- S9 Teeth, S8 Lean, S7 Pillar, S10 Wash, S11
    -- K5 Palette (10 steps, v0.3.0): 0 Photo, 1 Candy (s_pal), 2..9 the shared steps (s_kpon) through C_KPAL
    signal s_pali : unsigned(3 downto 0) := (others => '0');
    signal s_k5p  : unsigned(13 downto 0) := (others => '0');   -- K5 x 10: step = bits 13..10
    signal s_pal, s_kpon : std_logic := '0';
    signal kp_a : unsigned(8 downto 0) := (others => '0');
    signal kp_q, kp_f : std_logic_vector(15 downto 0) := (others => '0');
    signal kp_y1, kp_y2, kp_y3, kp_yo : signed(11 downto 0) := to_signed(64, 12);
    signal kp_u1, kp_u2, kp_u3, kp_uo : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal kp_v1, kp_v2, kp_v3, kp_vo : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_fc  : unsigned(15 downto 0) := (others => '0');     -- field counter (LFO phase = fc * inc)

    -- the machine (field program in the vblank zone, line program at each line start)
    constant C_SNAP : boolean := false;                          -- sim copies: the glide jumps to the knob
    constant ST_IDLE : unsigned(3 downto 0) := x"0";
    constant ST_INIT : unsigned(3 downto 0) := x"1";
    constant ST_DEC  : unsigned(3 downto 0) := x"2";
    constant ST_RB   : unsigned(3 downto 0) := x"3";
    constant ST_RK   : unsigned(3 downto 0) := x"4";
    constant ST_LA   : unsigned(3 downto 0) := x"5";
    constant ST_LB   : unsigned(3 downto 0) := x"6";
    constant ST_MUL  : unsigned(3 downto 0) := x"7";
    constant ST_EXW  : unsigned(3 downto 0) := x"8";
    constant ST_DIV  : unsigned(3 downto 0) := x"9";
    constant ST_SHF  : unsigned(3 downto 0) := x"A";
    constant ST_ADD  : unsigned(3 downto 0) := x"B";
    constant ST_P1   : unsigned(3 downto 0) := x"C";
    constant ST_P2   : unsigned(3 downto 0) := x"D";
    constant ST_WR   : unsigned(3 downto 0) := x"E";
    constant ST_FET  : unsigned(3 downto 0) := x"F";
    signal rf    : t_c_cb_rf0 := C_CB_RF0;
    attribute no_rw_check of rf : signal is true;
    signal rf_q  : std_logic_vector(15 downto 0) := (others => '0');
    signal fm_ra, rf_wa : unsigned(7 downto 0) := (others => '0');
    signal rf_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal rf_we : std_logic := '0';
    signal pc    : unsigned(7 downto 0) := (others => '0');
    signal uc_q  : std_logic_vector(56 downto 0) := (others => '0');
    signal m_st  : unsigned(3 downto 0) := ST_IDLE;
    signal m_line : std_logic := '0';
    signal m_cnt : unsigned(2 downto 0) := (others => '0');
    signal m_s4  : unsigned(2 downto 0) := (others => '0');
    signal m_s1  : unsigned(1 downto 0) := (others => '0');
    signal u_op  : unsigned(1 downto 0) := (others => '0');
    signal u_ldx : unsigned(3 downto 0) := (others => '0');
    signal u_b, u_k, u_d : unsigned(7 downto 0) := (others => '0');
    signal u_sh  : unsigned(4 downto 0) := (others => '0');
    signal u_am  : unsigned(1 downto 0) := (others => '0');
    signal u_ng, u_nm, u_pk : std_logic := '0';
    signal u_post : unsigned(2 downto 0) := (others => '0');
    signal u_o   : unsigned(5 downto 0) := (others => '0');
    signal m_af  : std_logic_vector(15 downto 0) := (others => '0');
    signal m_a   : unsigned(15 downto 0) := (others => '0');      -- |A|
    signal m_sa  : std_logic := '0';                              -- sign of A
    signal m_a3  : unsigned(17 downto 0) := (others => '0');      -- 3 |A|
    signal m_p   : unsigned(33 downto 0) := (others => '0');
    signal m_k, m_k1 : signed(33 downto 0) := (others => '0');
    signal m_res : signed(33 downto 0) := (others => '0');
    signal m_neg, m_gt : std_logic := '0';
    signal m_oct : signed(2 downto 0) := (others => '0');
    signal m_done, m_done1, m_done2 : std_logic := '0';
    signal m_comb, m_par : std_logic := '0';                     -- line program flags
    -- reciprocal unit: floor(2^n / d)
    signal dv_d  : unsigned(15 downto 0) := (others => '1');
    signal dv_r  : unsigned(16 downto 0) := (others => '0');
    signal dv_q  : unsigned(23 downto 0) := (others => '0');
    signal dv_n  : unsigned(4 downto 0) := (others => '0');

    -- field constants (the machine's output registers)
    signal c_y1    : unsigned(10 downto 0) := to_unsigned(414, 11);
    signal c_env0  : signed(27 downto 0) := (others => '0');
    signal c_d0    : signed(25 downto 0) := (others => '0');
    signal c_dd    : signed(17 downto 0) := (others => '0');
    signal c_uf0, c_ub0 : signed(21 downto 0) := (others => '0');
    signal c_ufs, c_ubs : unsigned(9 downto 0) := (others => '0');
    signal c_hzx   : unsigned(7 downto 0) := (others => '0');
    signal c_g4    : unsigned(7 downto 0) := (others => '0');
    signal c_k6    : unsigned(7 downto 0) := (others => '0');     -- camera gain KB (0..159)
    signal c_mean  : unsigned(7 downto 0) := (others => '0');
    signal c_off   : unsigned(6 downto 0) := (others => '0');
    signal c_tcr, c_tcr38 : unsigned(7 downto 0) := (others => '0');
    signal c_bamp  : signed(5 downto 0) := (others => '0');
    signal c_bam   : unsigned(5 downto 0) := (others => '0');
    signal c_bas   : std_logic := '0';
    signal c_psi   : unsigned(7 downto 0) := (others => '0');

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_start : std_logic := '0';

    -- line program: the virtual line, the next line's values (written by the machine), the line registers
    signal e_yn   : unsigned(19 downto 0) := (others => '0');
    signal pl_go  : std_logic := '0';
    signal r_phr0 : unsigned(21 downto 0) := (others => '0');
    signal r_dlr0 : signed(26 downto 0) := (others => '0');
    signal r_ddlr : signed(15 downto 0) := (others => '0');
    signal r_frp  : unsigned(15 downto 0) := (others => '0');
    signal r_du, r_ho, r_hc : unsigned(7 downto 0) := (others => '0');
    signal r_xe   : unsigned(11 downto 0) := (others => '0');
    signal r_vyf, r_vyb : unsigned(8 downto 0) := (others => '0');
    signal r_hzs  : signed(17 downto 0) := (others => '0');
    signal r_xep  : unsigned(10 downto 0) := (others => '0');
    signal r_ls4  : signed(19 downto 0) := (others => '0');
    signal r_stp4 : unsigned(7 downto 0) := (others => '0');
    signal r_seam : std_logic := '0';
    signal r_ht8  : signed(11 downto 0) := (others => '0');
    signal l_ddlr : signed(15 downto 0) := (others => '0');
    signal l_frp  : unsigned(15 downto 0) := (others => '0');
    signal l_frpn : unsigned(21 downto 0) := (others => '0');    -- -frp at the accumulator's width
    signal l_du, l_ho, l_hc : unsigned(7 downto 0) := (others => '0');
    signal l_xe   : unsigned(11 downto 0) := (others => '0');
    signal l_vyf, l_vyb : unsigned(8 downto 0) := (others => '0');
    signal l_xep  : unsigned(10 downto 0) := (others => '0');
    signal l_stp, l_stpn : signed(8 downto 0) := (others => '0');
    signal l_comb, l_seam : std_logic := '0';
    signal l_ht8  : signed(11 downto 0) := (others => '0');

    -- per-pixel accumulators (stage 0; the pillar's at stage 17)
    signal a_X    : unsigned(11 downto 0) := (others => '0');
    signal a_phr  : unsigned(21 downto 0) := (others => '0');
    signal a_dlr  : signed(26 downto 0) := (others => '0');
    signal a_env  : signed(27 downto 0) := (others => '0');
    signal a_D    : signed(25 downto 0) := (others => '0');
    signal a_uf, a_ub : signed(21 downto 0) := (others => '0');
    signal a_hz   : signed(21 downto 0) := (others => '0');
    signal a_dc   : unsigned(5 downto 0) := (others => '0');
    signal b_X    : unsigned(11 downto 0) := (others => '0');
    signal b_lp   : signed(19 downto 0) := (others => '0');

    -- pixel path: stripe / comb side (p*), wash side (w*)
    signal p1_s16, p2_s16, p3_s16, p4_s16 : unsigned(15 downto 0) := (others => '0');
    signal p5_t8 : signed(15 downto 0) := (others => '0');
    signal p1_xt  : unsigned(11 downto 0) := (others => '0');
    signal p11_dot : std_logic := '0';
    signal p2_ae  : signed(13 downto 0) := (others => '0');
    signal p3_ae, p4_ae, p5_ae, p6_ae, p7_ae, p8_ae, p9_ae, p10_ae : unsigned(3 downto 0) := (others => '0');
    signal p3_kn, p4_kn : unsigned(9 downto 0) := (others => '0');
    signal p3_sb  : signed(7 downto 0) := (others => '0');
    signal p4_bl, p4_bh : unsigned(9 downto 0) := (others => '0');
    signal p4_bs, p4_ws, p5_bs : std_logic := '0';
    signal p4_m11 : unsigned(10 downto 0) := (others => '0');
    signal p5_fr8, p6_fr8 : unsigned(7 downto 0) := (others => '0');
    signal p5_du  : unsigned(7 downto 0) := (others => '0');      -- orange fraction with the camera term
    signal p5_th  : signed(7 downto 0) := (others => '0');        -- tooth height term, held per tooth
    signal p5_q   : std_logic_vector(1 downto 0) := (others => '0');  -- the previous pixel's phase quadrant
    signal p5_bm  : unsigned(5 downto 0) := (others => '0');
    signal p6_tp  : signed(15 downto 0) := (others => '0');
    signal p6_or, p7_or, p8_or, p9_or, p10_or, p11_or : std_logic := '0';
    signal p6_dco, p6_dcc : signed(8 downto 0) := (others => '0');
    signal p6_tph : unsigned(7 downto 0) := (others => '0');
    signal p7_ado, p7_adc, p8_adc, p9_adc : unsigned(7 downto 0) := (others => '0');
    signal p7_tk, p7_red, p7_win, p8_tk, p8_red, p8_win, p9_tk, p9_red, p9_win : std_logic := '0';
    signal p10_tk, p10_red, p10_win, p11_tk, p11_red, p11_win : std_logic := '0';
    signal p8_dino, p9_dino, p10_dino, p10_dinc : std_logic := '0';
    signal p9_hw  : unsigned(7 downto 0) := (others => '0');
    signal p9_aor, p10_aor : unsigned(3 downto 0) := (others => '0');
    signal p9_gl, p10_gl, p11_gl : unsigned(2 downto 0) := (others => '0');
    signal p11_a, p12_a, p13_a, p14_a, p15_a : unsigned(3 downto 0) := (others => '0');
    signal w1_uf7, w1_ub7, w2_uf7, w2_ub7 : unsigned(8 downto 0) := (others => '0');
    signal w4_hz : signed(6 downto 0) := (others => '0');
    signal w5_hzw : signed(7 downto 0) := (others => '0');
    signal w1_xr8, w2_xr8, w3_xr8, w4_xr8, w5_xr8 : unsigned(4 downto 0) := (others => '0');
    signal w1_lv  : unsigned(10 downto 0) := (others => '0');
    signal w2_ln, w3_ln, w4_ln, w5_ln : unsigned(4 downto 0) := (others => '0');
    signal w2_df, w2_db : signed(10 downto 0) := (others => '0');
    signal w3_mf, w3_mb : unsigned(8 downto 0) := (others => '0');
    signal w3_ddf, w3_ddb : unsigned(5 downto 0) := (others => '0');
    signal w4_rf, w4_rb : unsigned(8 downto 0) := (others => '0');
    signal w5_ab  : unsigned(3 downto 0) := (others => '0');
    signal w5_ins : unsigned(4 downto 0) := (others => '0');
    signal w6_wa, w7_wa : unsigned(4 downto 0) := (others => '0');
    signal w6_win : std_logic := '0';
    signal w6_lm, w7_lm : unsigned(4 downto 0) := (others => '0');
    signal w6_abm, w7_abm, w8_abm, w9_abm, w10_abm : unsigned(3 downto 0) := (others => '0');
    signal w7_wf, w7_wb : unsigned(5 downto 0) := (others => '0');
    signal w8_m1, w8_wb2, w9_w : unsigned(5 downto 0) := (others => '0');
    signal w10_pl, w10_ph : unsigned(10 downto 0) := (others => '0');
    signal w11_wg : unsigned(7 downto 0) := (others => '0');
    signal p14_wash, p15_wash, p16_wash, p17_wash : std_logic_vector(29 downto 0) := (others => '0');
    signal p14_ink : std_logic_vector(29 downto 0) := (others => '0');
    signal p15_dy, p15_du, p15_dv : signed(10 downto 0) := (others => '0');
    signal p16_py, p16_pu, p16_pv, p16_qy, p16_qu, p16_qv : signed(14 downto 0) := (others => '0');
    signal p17_my, p17_mu, p17_mv : signed(14 downto 0) := (others => '0');
    signal p18_y, p18_u, p18_v, p19_y, p19_u, p19_v : unsigned(9 downto 0) := (others => '0');
    signal p18_xp : unsigned(11 downto 0) := (others => '0');
    signal p18_xb : std_logic := '0';                             -- Pair: past the canvas's right edge (mirrors < 0)
    signal p18_grey, p19_grey : unsigned(9 downto 0) := (others => '0');
    signal p19_pil : std_logic := '0';
    signal p20_y, p20_u, p20_v : unsigned(9 downto 0) := (others => '0');
    signal s_y10  : signed(11 downto 0) := to_signed(64, 12);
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
    -- sync delay (C_LAT clocks) in block RAM: written at rc, read at rc - 30, RAM register + fabric register
    type t_sring is array (0 to 255) of std_logic_vector(3 downto 0);
    signal sring : t_sring := (others => (others => '1'));
    attribute no_rw_check of sring : signal is true;
    signal rc30  : unsigned(7 downto 0) := to_unsigned(226, 8);
    signal r_sr_q : std_logic_vector(3 downto 0) := (others => '1');
    signal s_syo  : std_logic_vector(3 downto 0) := (others => '1');
    signal s_gav_sr   : t_bit_shift := (others => '0');   -- s_gav_sr(k) = generated avid of the stage-(k+1) pixel
    signal s_gs_sr    : std_logic_vector(16 downto 0) := (others => '0');   -- g_start, k + 1 clocks late

begin

    ---------------------------------------------------------------------------
    -- Block RAMs (collision-free: reads run a cell / six addresses away from the
    -- write) and ROMs
    ---------------------------------------------------------------------------
    p_lb : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_f2 = '1' then lb(to_integer(s_wcell)) <= std_logic_vector(s_newm); end if;
        end if;
    end process p_lb;

    -- camera product table T[i] = i x KB, written in the 256 clocks after each field program
    p_tab : process(clk)
    begin
        if rising_edge(clk) then
            if m_done = '1' then
                tb_run <= '1'; tb_i <= (others => '0'); tb_vm <= (others => '0');
            elsif tb_run = '1' then
                tb_i <= tb_i + 1; tb_vm <= tb_vm + c_k6;
                if tb_i = 255 then tb_run <= '0'; end if;
            end if;
            if tb_run = '1' then
                tbm(to_integer(tb_i)) <= std_logic_vector(tb_vm);
            end if;
            r_tbm_q <= tbm(to_integer(r_tbm_a));
        end if;
    end process p_tab;

    -- chroma box-filter delay: written every clock with the palette-stage U / V at rc + 6, read at rc, RAM
    -- register, fabric register = the value of 8 clocks before (never the write address).  The spare bits
    -- carry the warp step and the generated start / avid 8 clocks on (stage 0 -> 8 in cru, 8 -> 16 in crv)
    -- in place of 16-deep flip-flop chains
    p_cring : process(clk)
    begin
        if rising_edge(clk) then
            cru(to_integer(rc + 6)) <= t_dsr(0) & s_gs_sr(0) & s_gav_sr(0) & "00" & std_logic_vector(kp_uo);
            crv(to_integer(rc + 6)) <= t_dsr(8) & s_gs_sr(8) & s_gav_sr(8) & "00" & std_logic_vector(kp_vo);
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
            rc30 <= rc30 + 1;
        end if;
    end process p_ring;

    -- syncs: C_LAT = 30 (ring) + RAM register + fabric register
    p_sring : process(clk)
    begin
        if rising_edge(clk) then
            sring(to_integer(rc)) <= data_in.field_n & data_in.vsync_n & data_in.hsync_n & '1';
            r_sr_q <= sring(to_integer(rc30));
            s_syo <= r_sr_q;
        end if;
    end process p_sring;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_ex_q  <= unsigned(C_CB_EXP2(to_integer(r_ex_a)));
            r_kn_q  <= C_CB_KNEE(to_integer(r_kn_a));
            r_bob_q <= C_CB_BOB(to_integer(r_bob_a));
            r_cm_q  <= C_CB_COMB(to_integer(r_cm_a));
            r_pf_q  <= C_CB_PROFF(to_integer(r_pf_a));
            r_pb_q  <= C_CB_PROFB(to_integer(r_pb_a));
            r_pal_q <= C_CB_PAL(to_integer(r_pal_a));
            r_ink_q <= C_CB_INK(to_integer(r_ink_a));
        end if;
    end process p_rom;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, switch latch, sync delays
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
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

            -- width: source avid pixels per line, max over the field
            s_avq <= data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;

            -- K5 x 10 (step = the top 4 bits), registered every clock; the step's flags follow it one clock
            -- later (in the vblank zone, so every field reads the new step's slot and flags together)
            s_k5p <= shift_left(resize(unsigned(registers_in(4)), 14), 3) + shift_left(resize(unsigned(registers_in(4)), 14), 1);
            if s_pali = 1 then s_pal <= '1'; else s_pal <= '0'; end if;
            if s_pali >= 2 then s_kpon <= '1'; else s_kpon <= '0'; end if;
            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                s_ncell <= s_wmax(10 downto 3) - 1;
                s_pair  <= registers_in(6)(0);   -- S7 Pillar
                s_s8    <= registers_in(6)(1);   -- S8 Lean
                s_teeth <= registers_in(6)(2);   -- S9 Teeth
                s_wash  <= registers_in(6)(3);   -- S10 Wash
                s_src   <= registers_in(6)(4);   -- S11 Source
                -- K5 Palette: ten steps (step = knob x 10 / 1024); a new step is taken only an eighth of a step
                -- (13 counts) inside it, the two ends excepted.  The label index the firmware loads at start
                -- (0 = Photo) reads as step 0.
                if s_k5p(13 downto 10) /= s_pali
                   and (s_k5p(9 downto 7) /= "000" or s_k5p(13 downto 10) = 0)
                   and (s_k5p(9 downto 7) /= "111" or s_k5p(13 downto 10) = 9) then
                    s_pali <= s_k5p(13 downto 10);
                end if;
                s_xs  <= s_xsr;
                if s_xsr = 4 then s_oxs <= to_unsigned(204, 9); s_sd <= '1';
                elsif s_xsr = 3 then s_oxs <= to_unsigned(153, 9); s_sd <= '0';
                else s_oxs <= to_unsigned(102, 9); s_sd <= '0'; end if;
            end if;

            -- LFO field count: after the field program read it
            if m_done = '1' then s_fc <= s_fc + 1; end if;

            -- stages 1..3 and 17.. as flip-flops; 8 and 16 from the chroma rings (4..7 and 10..15 unused)
            s_gav_sr(0) <= g_avid;
            for i in 1 to 3 loop
                s_gav_sr(i) <= s_gav_sr(i - 1);
            end loop;
            for i in 4 to 7 loop
                s_gav_sr(i) <= '0';
            end loop;
            s_gav_sr(8) <= r_cru(12);
            s_gav_sr(9) <= s_gav_sr(8);
            for i in 10 to 15 loop
                s_gav_sr(i) <= '0';
            end loop;
            s_gav_sr(16) <= r_crv(12);
            for i in 17 to C_LAT - 1 loop
                s_gav_sr(i) <= s_gav_sr(i - 1);
            end loop;
            s_gs_sr(4 downto 0) <= s_gs_sr(3 downto 0) & g_start;
            s_gs_sr(7 downto 5) <= "000";
            s_gs_sr(8) <= r_cru(13);
            s_gs_sr(9) <= s_gs_sr(8);
            s_gs_sr(15 downto 10) <= (others => '0');
            s_gs_sr(16) <= r_crv(13);
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- The machine.  Register file in one block RAM (constants preloaded), program
    -- in block RAM (cabana.py field_asm + line_asm; imodel runs the same programs
    -- through run_prog).  The field program runs from PC 0 at the vblank zone's
    -- first clock and ends at LPC; the line program runs from LPC (to the end) at
    -- each line start, for the next line.  One instruction: res = post(K +- (|A| x
    -- B) >> sh) with A's sign folded into the +-, a 34-bit result, the low 16 bits
    -- written back, an output register loaded from a slice; k = 255: K is the
    -- previous result.  Radix-4 multiply (8 clocks), shifts of 4 or 1 bit a clock.
    -- EXP: the exp ROM mantissa >> (3 - octave); DIV: floor(2^sh / A), restoring.
    -- Line program: cond skips (comb / stripe tier / comb or Tent), operand pairs
    -- picked by the tier parity, the comb / parity / seam flags.
    ---------------------------------------------------------------------------
    p_rf : process(clk)
    begin
        if rising_edge(clk) then
            rf_q <= rf(to_integer(fm_ra));
            if rf_we = '1' then rf(to_integer(rf_wa)) <= rf_wd; end if;
        end if;
    end process p_rf;

    p_fm : process(clk)
        variable v_w  : std_logic_vector(56 downto 0);
        variable v_hi : unsigned(17 downto 0);
        variable v_sel : unsigned(17 downto 0);
        variable v_ld : unsigned(15 downto 0);
        variable v_r2 : unsigned(16 downto 0);
        variable v_x  : signed(33 downto 0);
        variable v_kk : signed(33 downto 0);
        variable v_c  : unsigned(1 downto 0);
        variable v_skip : boolean;
        variable v_par : unsigned(7 downto 0);
        variable v_12 : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            uc_q <= C_CB_UC(to_integer(pc));
            rf_we <= '0'; m_done <= '0';
            m_done1 <= m_done; m_done2 <= m_done1;
            m_k1 <= m_k + 1;
            v_par := "0000000" & m_par;

            -- reciprocal unit: r = 2r; subtract d when it fits (one quotient bit per clock)
            if dv_n /= 0 then
                v_r2 := dv_r(15 downto 0) & '0';
                if v_r2 >= resize(dv_d, 17) then
                    dv_r <= v_r2 - resize(dv_d, 17); dv_q <= dv_q(22 downto 0) & '1';
                else
                    dv_r <= v_r2; dv_q <= dv_q(22 downto 0) & '0';
                end if;
                dv_n <= dv_n - 1;
            end if;

            -- line start (and the first line after the field program): the virtual line, the line program
            if m_done = '1' then
                e_yn <= (others => '0');
            elsif g_start = '1' then
                e_yn <= e_yn + s_ys;
            end if;
            if m_done2 = '1' or g_start = '1' then pl_go <= '1'; else pl_go <= '0'; end if;

            if s_zgo = '1' then
                pc <= (others => '0'); m_st <= ST_INIT; m_cnt <= (others => '0'); m_line <= '0';
            elsif pl_go = '1' then
                pc <= to_unsigned(C_CB_LPC, 8); m_st <= ST_INIT; m_cnt <= (others => '0'); m_line <= '1';
            else
                case m_st is
                    when ST_INIT =>                                   -- uc_q = the first word after two clocks
                        if m_cnt = 2 then m_st <= ST_DEC; end if;
                        m_cnt <= m_cnt + 1;
                    when ST_FET =>                                    -- after a skip: the next word
                        m_st <= ST_DEC;
                    when ST_DEC =>
                        v_w := uc_q;
                        v_c := unsigned(v_w(53 downto 52));
                        v_skip := (v_c = 1 and m_comb = '1') or (v_c = 2 and m_comb = '0')
                                  or (v_c = 3 and m_comb = '0' and s_s8 = '0');
                        if (m_line = '0' and pc = C_CB_LPC) or pc = C_CB_UCN then
                            m_st <= ST_IDLE;
                            if m_line = '0' then m_done <= '1'; end if;
                        elsif v_skip then
                            pc <= pc + 1; m_st <= ST_FET;
                        else
                            u_op  <= unsigned(v_w(1 downto 0));
                            u_ldx <= unsigned(v_w(5 downto 2));
                            if v_w(54) = '1' then fm_ra <= unsigned(v_w(9 downto 2)) xor v_par;
                            else fm_ra <= unsigned(v_w(9 downto 2)); end if;
                            if v_w(55) = '1' then u_b <= unsigned(v_w(17 downto 10)) xor v_par;
                            else u_b <= unsigned(v_w(17 downto 10)); end if;
                            u_k   <= unsigned(v_w(25 downto 18));
                            u_pk  <= v_w(56);
                            u_d   <= unsigned(v_w(33 downto 26));
                            if C_SNAP and to_integer(unsigned(v_w(51 downto 46))) = C_CB_O_GLIDE then
                                u_sh <= (others => '0');
                            else
                                u_sh <= unsigned(v_w(38 downto 34));
                            end if;
                            u_am   <= unsigned(v_w(40 downto 39));
                            u_ng   <= v_w(41);
                            u_nm   <= v_w(42);
                            u_post <= unsigned(v_w(45 downto 43));
                            u_o    <= unsigned(v_w(51 downto 46));
                            pc <= pc + 1;
                            m_st <= ST_RB;
                        end if;
                    when ST_RB =>
                        fm_ra <= u_b; m_st <= ST_RK;
                    when ST_RK =>                                     -- rf_q = R[a]
                        if u_pk = '1' then fm_ra <= u_k xor v_par; else fm_ra <= u_k; end if;
                        m_af <= rf_q; m_st <= ST_LA;
                    when ST_LA =>                                     -- rf_q = R[b]
                        if u_op = 1 then
                            case to_integer(u_ldx) is
                                when 0      => v_ld := resize(unsigned(registers_in(0)), 16);
                                when 1      => v_ld := resize(unsigned(registers_in(1)), 16);
                                when 2      => v_ld := resize(unsigned(registers_in(2)), 16);
                                -- v0.3.0: 'K4' = the S10 Wash setting (the old K4 knob at 512 / 1023, no glide),
                                -- 'K5' = the K4 Motion knob
                                when 3      => if s_wash = '1' then v_ld := to_unsigned(1023, 16);
                                               else v_ld := to_unsigned(512, 16); end if;
                                when 4      => v_ld := resize(unsigned(registers_in(3)), 16);
                                when 5      => v_ld := resize(unsigned(registers_in(5)), 16);
                                when 6      => v_ld := resize(unsigned(registers_in(7)), 16);
                                when 7      => v_ld := s_fc;
                                when 8      => v_ld := s_sum(25 downto 10);
                                when 9      => v_ld := f_rc(s_tid);
                                when 10     => v_ld := resize(s_xs, 16);
                                when 11     => v_ld := (0 => s_sd, others => '0');
                                when 12     => v_ld := (0 => s_src, others => '0');
                                when 13     => v_ld := resize(e_yn(18 downto 8), 16);
                                when others => v_ld := (0 => s_s8, others => '0');
                            end case;
                            m_a <= v_ld; m_sa <= '0';
                        elsif u_am = 1 then
                            m_a <= unsigned(m_af); m_sa <= '0';
                        else
                            m_a <= unsigned(f_abs(signed(m_af)));
                            if u_am = 0 then m_sa <= m_af(15); else m_sa <= '0'; end if;
                        end if;
                        m_p <= (others => '0');
                        m_p(15 downto 0) <= unsigned(rf_q);
                        fm_ra <= (others => '0');
                        m_st <= ST_LB;
                    when ST_LB =>                                     -- rf_q = R[k]
                        if u_k = 255 then m_k <= m_res; else m_k <= resize(signed(rf_q), 34); end if;
                        m_cnt <= (others => '0');
                        m_s4 <= u_sh(4 downto 2); m_s1 <= u_sh(1 downto 0);
                        m_a3 <= resize(m_a, 18) + shift_left(resize(m_a, 18), 1);
                        if u_op = 2 then
                            m_neg <= u_ng;
                            r_ex_a <= unsigned(m_af(7 downto 0)); m_oct <= signed(m_af(10 downto 8));
                            m_st <= ST_EXW;
                        elsif u_op = 3 then
                            dv_d <= unsigned(m_af); dv_r <= to_unsigned(1, 17); dv_q <= (others => '0');
                            dv_n <= u_sh;
                            m_st <= ST_DIV;
                        else
                            m_neg <= u_ng xor m_sa;
                            if u_nm = '1' then
                                m_p <= resize(m_a, 34); m_st <= ST_SHF;
                            else
                                m_st <= ST_MUL;
                            end if;
                        end if;
                    when ST_MUL =>                                    -- hi += {0, A, 2A, 3A}, >> 2
                        case m_p(1 downto 0) is
                            when "01"   => v_sel := resize(m_a, 18);
                            when "10"   => v_sel := shift_left(resize(m_a, 18), 1);
                            when "11"   => v_sel := m_a3;
                            when others => v_sel := (others => '0');
                        end case;
                        v_hi := m_p(33 downto 16) + v_sel;
                        m_p <= "00" & v_hi & m_p(15 downto 2);
                        if m_cnt = 7 then m_st <= ST_SHF; end if;
                        m_cnt <= m_cnt + 1;
                    when ST_EXW =>                                    -- exp ROM: address, ROM, fabric copy
                        m_cnt <= m_cnt + 1;
                        if m_cnt = 2 then
                            m_p <= resize(r_ex_q, 34);
                            if u_nm = '0' then
                                v_12 := to_signed(3, 12) - resize(m_oct, 12);
                                m_s4 <= unsigned(v_12(4 downto 2)); m_s1 <= unsigned(v_12(1 downto 0));
                            else
                                m_s4 <= (others => '0'); m_s1 <= (others => '0');
                            end if;
                            m_st <= ST_SHF;
                        end if;
                    when ST_DIV =>                                    -- the quotient is the result
                        if dv_n = 0 then
                            m_res <= signed(resize(dv_q, 34));
                            m_st <= ST_WR;
                        end if;
                    when ST_SHF =>
                        if m_s4 /= 0 then
                            m_p <= "0000" & m_p(33 downto 4); m_s4 <= m_s4 - 1;
                        elsif m_s1 /= 0 then
                            m_p <= '0' & m_p(33 downto 1); m_s1 <= m_s1 - 1;
                        else
                            m_st <= ST_ADD;
                        end if;
                    when ST_ADD =>                                    -- K + P, or K + 1 + not P = K - P
                        if m_neg = '1' then v_x := signed(not m_p); v_kk := m_k1;
                        else v_x := signed(m_p); v_kk := m_k; end if;
                        m_res <= v_x + v_kk;
                        if u_post = 0 then m_st <= ST_WR; else m_st <= ST_P1; end if;
                    when ST_P1 =>
                        m_neg <= m_res(33);
                        if f_gtlim(m_res, u_post) then m_gt <= '1'; else m_gt <= '0'; end if;
                        m_st <= ST_P2;
                    when ST_P2 =>
                        if m_neg = '1' then
                            m_res <= (others => '0');
                        elsif u_post /= 1 and m_gt = '1' then
                            m_res <= f_lim(u_post);
                        end if;
                        m_st <= ST_WR;
                    when ST_WR =>
                        if u_d /= 0 then
                            rf_we <= '1'; rf_wa <= u_d; rf_wd <= std_logic_vector(m_res(15 downto 0));
                        end if;
                        v_12 := m_res(11 downto 0);
                        case to_integer(u_o) is
                            when C_CB_O_Y1   => c_y1   <= unsigned(m_res(10 downto 0));
                            when C_CB_O_ENV0 => c_env0 <= m_res(27 downto 0);
                            when C_CB_O_D0   => c_d0   <= m_res(25 downto 0);
                            when C_CB_O_DD   => c_dd   <= m_res(17 downto 0);
                            when C_CB_O_UF0  => c_uf0  <= m_res(21 downto 0);
                            when C_CB_O_UFS  => c_ufs  <= unsigned(m_res(9 downto 0));
                            when C_CB_O_UB0  => c_ub0  <= m_res(21 downto 0);
                            when C_CB_O_UBS  => c_ubs  <= unsigned(m_res(9 downto 0));
                            when C_CB_O_HZX  => c_hzx  <= unsigned(m_res(7 downto 0));
                            when C_CB_O_G4   => c_g4   <= unsigned(m_res(7 downto 0));
                            when C_CB_O_K6   => c_k6   <= unsigned(m_res(7 downto 0));
                            when C_CB_O_MEAN => c_mean <= unsigned(m_res(7 downto 0));
                            when C_CB_O_OFF  => c_off  <= unsigned(m_res(6 downto 0));
                            when C_CB_O_TCR  => c_tcr  <= unsigned(m_res(7 downto 0));
                            when C_CB_O_BAMP => c_bamp <= m_res(5 downto 0);
                            when C_CB_O_PSI  => c_psi  <= unsigned(m_res(7 downto 0));
                            when C_CB_O_HT8  =>
                                r_ht8 <= v_12;
                                if f_sge(v_12, -7) then m_comb <= '1'; else m_comb <= '0'; end if;
                            when C_CB_O_QC   => m_par <= m_res(0);
                            when C_CB_O_D    =>
                                if m_comb = '0' and m_res(10 downto 3) = 0 and f_ult(unsigned(m_res(2 downto 0)), C_CB_SEAMH) then
                                    r_seam <= '1';
                                else
                                    r_seam <= '0';
                                end if;
                            when C_CB_O_PHR0 => r_phr0 <= unsigned(m_res(21 downto 0));
                            when C_CB_O_DDLR => r_ddlr <= m_res(15 downto 0);
                            when C_CB_O_FRP  => r_frp  <= unsigned(m_res(15 downto 0));
                            when C_CB_O_DLR0 => r_dlr0 <= m_res(26 downto 0);
                            when C_CB_O_DU   => r_du   <= unsigned(m_res(7 downto 0));
                            when C_CB_O_HO   => r_ho   <= unsigned(m_res(7 downto 0));
                            when C_CB_O_HC   => r_hc   <= unsigned(m_res(7 downto 0));
                            when C_CB_O_XE   => r_xe   <= unsigned(m_res(11 downto 0));
                            when C_CB_O_VYF  => r_vyf  <= unsigned(m_res(8 downto 0));
                            when C_CB_O_VYB  => r_vyb  <= unsigned(m_res(8 downto 0));
                            when C_CB_O_HZS  => r_hzs  <= m_res(17 downto 0);
                            when C_CB_O_XEP  => r_xep  <= unsigned(m_res(10 downto 0));
                            when C_CB_O_LS4  => r_ls4  <= m_res(19 downto 0);
                            when C_CB_O_STP4 => r_stp4 <= unsigned(m_res(7 downto 0));
                            when others      => null;
                        end case;
                        m_st <= ST_DEC;
                    when others => null;                              -- ST_IDLE
                end case;
            end if;
            -- derived field registers
            c_tcr38 <= c_tcr + 38;
            c_bam <= unsigned(f_abs(c_bamp));
            c_bas <= c_bamp(5);

            -- line registers (the line start); comb: the comb duty / cyan centre, no pennants
            if g_start = '1' then
                l_ddlr <= r_ddlr; l_frp <= r_frp; l_frpn <= (not resize(r_frp, 22)) + 1;
                l_du <= r_du;
                if m_comb = '1' or s_teeth = '0' then l_ho <= (others => '1'); l_hc <= (others => '1');
                else l_ho <= r_ho; l_hc <= r_hc; end if;
                l_xe <= r_xe; l_vyf <= r_vyf; l_vyb <= r_vyb; l_xep <= r_xep;
                l_stp <= signed('0' & r_stp4); l_stpn <= f_neg(signed('0' & r_stp4));
                l_comb <= m_comb; l_seam <= r_seam; l_ht8 <= r_ht8;
            end if;
        end if;
    end process p_fm;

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
    -- ((Y >> 2) - 16), 8-pixel cell sums, one vertical one-pole state per cell in
    -- the cell store (32 x the cell sum, 1/2^BV = 1/16 per line; no field load:
    -- the states slew on from the last field).  The store's one read port is
    -- shared: each cell's 7th pixel reads the next cell's state for the update,
    -- the other pixels read the line above's state CRA cells ahead (held at the
    -- last cell) for the pixel side: two horizontal one-poles at 1/2^BH = 1/32
    -- per pixel, AC-coupled to the last field's mean (a black or flat input
    -- changes nothing):
    --   M = |Lm - mean| x KB (product table), signed by Lm - mean, three taps:
    --   warp target +-min(M >> CSW, CTWM) h, tooth +-min(M >> CST, 127) lines,
    --   orange fraction +-min(M >> CSD, 255).
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_d : signed(17 downto 0);
        variable v_e : signed(17 downto 0);
        variable v_dl : signed(9 downto 0);
        variable v_a : unsigned(7 downto 0);
        variable v_ah : unsigned(8 downto 0);
        variable v_mw : unsigned(9 downto 0);
        variable v_md : unsigned(7 downto 0);
        variable v_sd : signed(8 downto 0);
        variable v_ms : unsigned(8 downto 0);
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
                if f_ugt(v_l, 16) then s_lin <= v_l - 16; else s_lin <= (others => '0'); end if;
            end if;
            s_lav   <= data_in.avid;
            s_lc    <= s_wcol(2 downto 0);
            s_lcell <= s_wcol(10 downto 3);
            if data_in.avid = '1' then
                s_wcol  <= s_wcol + 1;
                if s_wcol(2 downto 0) = 6 then
                    s_lb_ra <= s_wcol(10 downto 3) + 1; s_pv(0) <= '0';
                else
                    v_ah := resize(s_wcol(10 downto 3), 9) + (1 + C_CB_CRA);
                    if v_ah > s_ncell then s_lb_ra <= s_ncell; else s_lb_ra <= v_ah(7 downto 0); end if;
                    s_pv(0) <= '1';
                end if;
            else
                s_wcol  <= (others => '0');
                s_lb_ra <= (others => '0'); s_pv(0) <= '1';
            end if;
            s_pv(1) <= s_pv(0);
            -- 2: sum eight; at the eighth, take the cell's state (read at the 7th) for the update
            s_f1 <= '0';
            if s_lav = '0' then
                s_curm <= unsigned(s_lb_q);
            else
                if s_lc = 0 then s_acc <= resize(s_lin, 11); else s_acc <= s_acc + s_lin; end if;
                if s_lc = 7 then
                    s_sum8  <= s_acc + s_lin;
                    s_oldm  <= s_curm;
                    s_curm  <= unsigned(s_lb_q);
                    s_fcell <= s_lcell;
                    s_f1    <= '1';
                end if;
            end if;
            -- 3: state += (sum x 32 - state) / 2^BV
            v_d := signed(resize(s_sum8 & "00000", 18)) - signed(resize(s_oldm, 18));
            v_d := signed(resize(s_oldm, 18)) + shift_right(v_d, C_CB_BV);
            s_newm  <= unsigned(v_d(15 downto 0));
            s_wcell <= s_fcell;
            s_f2    <= s_f1;
            -- 4: write; field sum of the states
            if m_done = '1' then                          -- after the field program read it
                s_sum <= (others => '0');
            elsif s_f2 = '1' then
                s_sum <= s_sum + s_newm(15 downto 8);
            end if;

            -- pixel side: the line above's states (read ahead), slews across
            if s_pv(1) = '1' then s_lvm <= unsigned(s_lb_q); end if;
            v_e   := signed(resize(s_lvm, 18)) - signed(resize(s_hm1, 18));
            v_e   := signed(resize(s_hm1, 18)) + shift_right(v_e, C_CB_BH);
            s_hm1 <= unsigned(v_e(15 downto 0));
            v_e   := signed(resize(s_hm1, 18)) - signed(resize(s_hm2, 18));
            v_e   := signed(resize(s_hm2, 18)) + shift_right(v_e, C_CB_BH);
            s_hm2 <= unsigned(v_e(15 downto 0));
            s_dm <= signed(resize(s_hm2(15 downto 8), 10)) - signed(resize(c_mean, 10));
            v_dl := f_abs(s_dm);
            v_a  := unsigned(v_dl(7 downto 0));
            r_tbm_a <= v_a; s_bn1 <= s_dm(9);
            s_bn2 <= s_bn1;
            s_tbm <= unsigned(r_tbm_q); s_bn3 <= s_bn2;
            -- the three taps
            v_mw := resize(s_tbm(15 downto C_CB_CSW), 10);
            if f_ugt(v_mw, C_CB_CTWM) then v_mw := to_unsigned(C_CB_CTWM, 10); end if;
            -- (tooth and orange share M >> 7, CST = CSD: the tooth term is the orange term held to +-127)
            v_ms := resize(s_tbm(15 downto C_CB_CSD), 9);
            if f_ugt(v_ms, 255) then v_md := (others => '1'); else v_md := v_ms(7 downto 0); end if;
            v_sd := signed(resize(v_md, 9));
            if s_bn3 = '1' then
                s_cw <= f_neg(signed(v_mw));
                v_sd := f_neg(v_sd);
            else
                s_cw <= signed(v_mw);
            end if;
            s_cd <= v_sd;
            if f_ugt(v_ms, 127) then
                if s_bn3 = '1' then s_ct <= to_signed(-127, 8); else s_ct <= to_signed(127, 8); end if;
            else
                s_ct <= v_sd(7 downto 0);
            end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- Warp tracker: the displacement tq (h) follows the camera's warp target,
    -- one pixel step (+-xs h) a pixel at most, so every warped x accumulator
    -- steps 0, 1 or 2 pixel steps (a column repeated, kept or skipped) and the
    -- drawing never folds.  t_d is the next pixel's step.
    ---------------------------------------------------------------------------
    p_trk : process(clk)
        variable v_e : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            v_e := resize(s_cw, 11) - resize(tq, 11);
            if g_start = '1' then
                tq <= (others => '0'); t_d <= "00";
            elsif g_avid = '1' then
                if (s_xs(2) = '1' and f_sgt(v_e, 2)) or (s_xs(2) = '0' and f_sgt(v_e, 1)) then
                    t_d <= "01"; tq <= tq + signed(resize(s_xs, 10));
                elsif (s_xs(2) = '1' and f_slt(v_e, -2)) or (s_xs(2) = '0' and f_slt(v_e, -1)) then
                    t_d <= "10"; tq <= tq - signed(resize(s_xs, 10));
                else
                    t_d <= "00";
                end if;
            end if;
            -- 0..2 as flip-flops, 8 and 16 from the chroma rings (3..7 and 10..15 unused)
            t_dsr(0) <= t_d;
            t_dsr(1) <= t_dsr(0);
            t_dsr(2) <= t_dsr(1);
            for i in 3 to 7 loop
                t_dsr(i) <= "00";
            end loop;
            t_dsr(8) <= r_cru(15 downto 14);
            t_dsr(9) <= t_dsr(8);
            for i in 10 to 15 loop
                t_dsr(i) <= "00";
            end loop;
            t_dsr(16) <= r_crv(15 downto 14);
        end if;
    end process p_trk;

    ---------------------------------------------------------------------------
    -- Per-pixel accumulators: stage 0 (loaded at the line start = pixel 0,
    -- stepped on the generated avid); the pillar's at stage 17.  Every x-driven
    -- step is taken 0, 1 or 2 times by the warp tracker (t_d, delayed to each
    -- accumulator's stage); the comb arch is not warped.
    ---------------------------------------------------------------------------
    p_acc : process(clk)
        variable v_c  : unsigned(6 downto 0);
        variable v_cs : unsigned(3 downto 0);
        variable v_f  : unsigned(21 downto 0);
        variable v_st : signed(8 downto 0);
        variable v_xs : unsigned(11 downto 0);
        variable v_fw : unsigned(21 downto 0);
        variable v_dw : signed(26 downto 0);
        variable v_uw, v_bw, v_hw : signed(21 downto 0);
        variable v_lw : signed(19 downto 0);
    begin
        if rising_edge(clk) then
            -- stage 0 (t_d(1): repeat = hold; t_d(0): skip = the step doubled)
            if s_s8 = '1' and f_ult(a_X, 1920) then v_f := l_frpn; else v_f := resize(l_frp, 22); end if;
            if t_d(0) = '1' then
                v_xs := shift_left(resize(s_xs, 12), 1);
                v_fw := shift_left(v_f, 1);
                v_dw := shift_left(resize(l_ddlr, 27), 1);
                v_uw := shift_left(signed(resize(c_ufs, 22)), 1);
                v_bw := shift_left(signed(resize(c_ubs, 22)), 1);
            else
                v_xs := resize(s_xs, 12); v_fw := v_f; v_dw := resize(l_ddlr, 27);
                v_uw := signed(resize(c_ufs, 22)); v_bw := signed(resize(c_ubs, 22));
            end if;
            if g_start = '1' then
                if s_sd = '1' then a_X <= to_unsigned(480, 12); else a_X <= (others => '0'); end if;
                a_phr <= r_phr0; a_dlr <= r_dlr0;
                a_uf <= c_uf0; a_ub <= c_ub0;
            elsif g_avid = '1' and t_d(1) = '0' then
                a_X <= a_X + v_xs;
                a_phr <= a_phr + v_fw;
                a_dlr <= a_dlr + v_dw;
                a_uf <= a_uf + v_uw;
                a_ub <= a_ub + v_bw;
            end if;
            -- stage 3: haze
            if t_dsr(2)(0) = '1' then v_hw := shift_left(signed(resize(c_hzx, 22)), 1);
            else v_hw := signed(resize(c_hzx, 22)); end if;
            if s_gs_sr(2) = '1' then
                a_hz <= shift_left(resize(r_hzs, 22), 4);
            elsif s_gav_sr(2) = '1' and t_dsr(2)(1) = '0' then
                a_hz <= a_hz + v_hw;
            end if;
            -- stage 4: comb arch (second-order DDA)
            if s_gs_sr(3) = '1' then
                a_env <= c_env0; a_D <= c_d0;
            elsif s_gav_sr(3) = '1' then
                a_env <= a_env + resize(shift_right(a_D, 8), 28);
                a_D <= a_D + resize(c_dd, 26);
            end if;
            -- stage 10: seam dots (36 h period)
            if t_dsr(9)(0) = '1' then v_cs := shift_left(resize(s_xs, 4), 1); else v_cs := resize(s_xs, 4); end if;
            if s_gs_sr(9) = '1' then
                if s_sd = '1' then a_dc <= to_unsigned(12, 6); else a_dc <= (others => '0'); end if;
            elsif s_gav_sr(9) = '1' and t_dsr(9)(1) = '0' then
                v_c := resize(a_dc, 7) + v_cs;
                if f_uge(v_c, 36) then a_dc <= resize(v_c - 36, 6); else a_dc <= v_c(5 downto 0); end if;
            end if;
            -- stage 17: pillar
            if s_pair = '1' and f_uge(b_X, 1920) then v_st := l_stpn; else v_st := l_stp; end if;
            if t_dsr(16)(0) = '1' then
                v_xs := shift_left(resize(s_xs, 12), 1); v_lw := shift_left(resize(v_st, 20), 1);
            else
                v_xs := resize(s_xs, 12); v_lw := resize(v_st, 20);
            end if;
            if s_gs_sr(16) = '1' then
                if s_sd = '1' then b_X <= to_unsigned(480, 12); else b_X <= (others => '0'); end if;
                b_lp <= r_ls4;
            elsif s_gav_sr(16) = '1' and t_dsr(16)(1) = '0' then
                b_X <= b_X + v_xs;
                b_lp <= b_lp + v_lw;
            end if;
        end if;
    end process p_acc;

    ---------------------------------------------------------------------------
    -- Pixel path.  Stripe side: phase (1..5: knee ROM), comb tip (1..9: bob
    -- ROM, arch, tip ROM), keys and alpha (6..12), ink ROM (12..14).  Wash side:
    -- rounded-rect fields (1..7: profile ROMs), haze (1..6), max, Wash gain (10, 11),
    -- palette ROM (12..14).  Blend (15..18), pillar (17..20), compose (21).
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_13 : signed(12 downto 0);
        variable v_u  : unsigned(21 downto 0);
        variable v_k  : unsigned(26 downto 0);
        variable v_g  : unsigned(13 downto 0);
        variable v_s  : signed(15 downto 0);
        variable v_a4 : unsigned(3 downto 0);
        variable v_ink : unsigned(2 downto 0);
        variable v_10 : signed(9 downto 0);
        variable v_14 : signed(14 downto 0);
        variable v_w  : unsigned(5 downto 0);
        variable v_x  : unsigned(12 downto 0);
        variable v_t6 : unsigned(6 downto 0);
        variable v_e16 : signed(15 downto 0);
        variable v_f8 : signed(7 downto 0);
        variable v_dd : signed(9 downto 0);
        variable v_tb : signed(9 downto 0);
        variable v_cc : unsigned(8 downto 0);
        variable v_g3 : unsigned(2 downto 0);
    begin
        if rising_edge(clk) then
            -- 1
            if a_dlr(26) = '0' then p1_s16 <= a_phr(15 downto 0) + unsigned(a_dlr(15 downto 0));
            else p1_s16 <= a_phr(15 downto 0); end if;
            v_k := f_oabs(a_dlr);
            if v_k(26 downto 17) /= 0 then r_kn_a <= (others => '1'); else r_kn_a <= v_k(16 downto 9); end if;
            r_bob_a <= a_phr(18 downto 11) + c_psi;
            v_u := f_oabs(a_uf);
            if v_u(20 downto 18) /= 0 then w1_uf7 <= (others => '1'); else w1_uf7 <= v_u(17 downto 9); end if;
            v_u := f_oabs(a_ub);
            if v_u(20 downto 18) /= 0 then w1_ub7 <= (others => '1'); else w1_ub7 <= v_u(17 downto 9); end if;
            if f_ult(a_X, 1600) then w1_xr8 <= (others => '0');
            elsif f_uge(a_X, 1708) then w1_xr8 <= to_unsigned(27, 5);
            else v_x := resize(a_X - 1600, 13); w1_xr8 <= v_x(6 downto 2); end if;
            if f_ugt(a_X, 1060) then w1_lv <= (others => '0'); else w1_lv <= resize(1060 - a_X, 11); end if;
            if s_s8 = '1' and f_ult(a_X, 1920) then p1_xt <= 3840 - a_X; else p1_xt <= a_X; end if;
            -- 2
            p2_s16 <= p1_s16;
            w2_df <= signed(resize(w1_uf7, 11)) - signed(resize(l_vyf, 11));
            w2_db <= signed(resize(w1_ub7, 11)) - signed(resize(l_vyb, 11));
            w2_uf7 <= w1_uf7; w2_ub7 <= w1_ub7; w2_xr8 <= w1_xr8;
            v_x := resize(shift_right(w1_lv, 4), 13) + resize(shift_right(w1_lv, 5), 13);
            if f_ugt(v_x, 18) then w2_ln <= to_unsigned(18, 5); else w2_ln <= v_x(4 downto 0); end if;
            p2_ae <= signed(shift_left(resize(l_xe, 14), 1)) - signed(resize(p1_xt, 14));
            -- 3
            p3_kn <= unsigned(r_kn_q(9 downto 0));
            p3_sb <= signed(r_bob_q);
            p3_s16 <= p2_s16;
            if w2_df(10) = '0' then
                w3_mf <= w2_uf7;
                if f_sgt(w2_df, 63) then w3_ddf <= (others => '1'); else w3_ddf <= unsigned(w2_df(5 downto 0)); end if;
            else
                w3_mf <= l_vyf;
                if f_sgt(not w2_df, 63) then w3_ddf <= (others => '1'); else w3_ddf <= unsigned(not w2_df(5 downto 0)); end if;
            end if;
            if w2_db(10) = '0' then
                w3_mb <= w2_ub7;
                if f_sgt(w2_db, 63) then w3_ddb <= (others => '1'); else w3_ddb <= unsigned(w2_db(5 downto 0)); end if;
            else
                w3_mb <= l_vyb;
                if f_sgt(not w2_db, 63) then w3_ddb <= (others => '1'); else w3_ddb <= unsigned(not w2_db(5 downto 0)); end if;
            end if;
            w3_xr8 <= w2_xr8; w3_ln <= w2_ln;
            v_10 := a_hz(21 downto 12);
            if f_slt(v_10, -8) then w4_hz <= to_signed(-8, 7);
            elsif f_sgt(v_10, 40) then w4_hz <= to_signed(40, 7);
            else w4_hz <= v_10(6 downto 0); end if;
            if p2_ae(13) = '1' then p3_ae <= (others => '0');
            elsif f_uge(unsigned(p2_ae(12 downto 4)), 8) then p3_ae <= to_unsigned(8, 4);
            else p3_ae <= unsigned(p2_ae(7 downto 4)); end if;
            -- 4
            p4_s16 <= p3_s16;
            p4_kn <= p3_kn;
            p4_bl <= resize(unsigned(f_abs(p3_sb)(6 downto 0)) * c_bam(2 downto 0), 10);
            p4_bh <= resize(unsigned(f_abs(p3_sb)(6 downto 0)) * c_bam(5 downto 3), 10);
            p4_bs <= p3_sb(7) xor c_bas;
            p4_m11 <= resize(unsigned(f_abs(p3_sb)(6 downto 0)) & "000", 11) + resize(unsigned(f_abs(p3_sb)(6 downto 0)) & '0', 11)
                      + resize(unsigned(f_abs(p3_sb)(6 downto 0)), 11);
            p4_ws <= p3_sb(7);
            v_x := resize(w3_mf, 13) + resize(f_cb_kb7(w3_ddf), 13);
            if f_ugt(v_x, 511) then w4_rf <= (others => '1'); else w4_rf <= v_x(8 downto 0); end if;
            v_x := resize(w3_mb, 13) + resize(f_cb_kb7(w3_ddb), 13);
            if f_ugt(v_x, 511) then w4_rb <= (others => '1'); else w4_rb <= v_x(8 downto 0); end if;
            w4_xr8 <= w3_xr8; w4_ln <= w3_ln;
            p4_ae <= p3_ae;
            p5_t8 <= a_env(27 downto 12) - resize(l_ht8, 16);
            -- tooth height: the camera term taken at each phase wrap (and the line start), held for the tooth;
            -- a lowering never takes a tooth below CTF lines (nor one already shorter)
            p5_q <= std_logic_vector(p4_s16(15 downto 14));
            if s_gs_sr(4) = '1' or (p5_q = "11" and p4_s16(15 downto 14) = "00")
                                or (p5_q = "00" and p4_s16(15 downto 14) = "11") then
                -- floor CTF - env: >= 0 at env <= CTF, below -127 (never above the term) at env >= CTF + 128,
                -- else exact in 8 bits
                v_e16 := a_env(27 downto 12);
                v_f8  := to_signed(C_CB_CTF, 8) - v_e16(7 downto 0);
                if s_ct(7) = '0' then p5_th <= s_ct;
                elsif f_sle(v_e16, C_CB_CTF) then p5_th <= (others => '0');
                elsif f_sge(v_e16, C_CB_CTF + 128) then p5_th <= s_ct;
                elsif v_f8 > s_ct then p5_th <= v_f8;
                else p5_th <= s_ct; end if;
            end if;
            -- orange fraction with the camera term, clamped
            v_dd := signed(resize(l_du, 10)) + resize(s_cd, 10);
            if f_slt(v_dd, C_CB_CDLO) then p5_du <= to_unsigned(C_CB_CDLO, 8);
            elsif f_sgt(v_dd, C_CB_CDHI) then p5_du <= to_unsigned(C_CB_CDHI, 8);
            else p5_du <= unsigned(v_dd(7 downto 0)); end if;
            -- 5
            v_s := signed(p4_s16 + shift_left(resize(p4_kn, 16), 6));
            p5_fr8 <= unsigned(v_s(15 downto 8));
            v_x := resize(p4_bl, 13) + shift_left(resize(p4_bh, 13), 3);
            p5_bm <= v_x(12 downto 7);
            p5_bs <= p4_bs;
            if p4_ws = '1' then w5_hzw <= resize(w4_hz, 8) - signed(resize(p4_m11(10 downto 8), 8));
            else w5_hzw <= resize(w4_hz, 8) + signed(resize(p4_m11(10 downto 8), 8)); end if;
            r_pf_a <= w4_rf; r_pb_a <= w4_rb;
            if f_ult(w4_rb, 115) then w5_ab <= (others => '0');
            elsif f_uge(w4_rb, 243) then w5_ab <= to_unsigned(8, 4);
            else v_x := resize(w4_rb - 115, 13); w5_ab <= v_x(7 downto 4); end if;
            if f_uge(w4_rb, 128) then w5_ins <= (others => '0');
            elsif f_ule(w4_rb, 110) then w5_ins <= to_unsigned(18, 5);
            else v_x := resize(128 - w4_rb, 13); w5_ins <= v_x(4 downto 0); end if;
            w5_xr8 <= w4_xr8; w5_ln <= w4_ln;
            p5_ae <= p4_ae;
            -- 6
            if p5_bs = '1' then v_tb := resize(p5_th, 10) - signed(resize(p5_bm, 10));
            else v_tb := resize(p5_th, 10) + signed(resize(p5_bm, 10)); end if;
            p6_tp <= p5_t8 + resize(v_tb, 16);
            p6_fr8 <= p5_fr8;
            if f_slt(w5_hzw, 0) then v_w := (others => '0');
            elsif f_sgt(w5_hzw, 27) then v_w := to_unsigned(27, 6);
            else v_w := unsigned(w5_hzw(5 downto 0)); end if;
            if v_w(4 downto 0) < w5_xr8 then w6_wa <= v_w(4 downto 0); else w6_wa <= w5_xr8; end if;
            -- tick window: haze level 6..18, shortened toward the haze's left end (ticks grow in over its ramp)
            v_t6 := resize(v_w, 7) + resize(w5_xr8, 7);
            if f_uge(v_w, 6) and f_ule(v_w, 18) and f_uge(v_t6, 30) then w6_win <= '1'; else w6_win <= '0'; end if;
            if w5_ln < w5_ins then w6_lm <= w5_ln; else w6_lm <= w5_ins; end if;
            if f_ult(w5_ab, 3) then w6_abm <= to_unsigned(3, 4); else w6_abm <= w5_ab; end if;
            if p5_fr8 < p5_du then p6_or <= '1'; else p6_or <= '0'; end if;
            p6_dco <= signed(resize(p5_fr8, 9)) - signed(resize(p5_du(7 downto 1), 9));
            v_cc := "01" & p5_du(7 downto 1);
            p6_dcc <= signed(resize(p5_fr8, 9)) - signed(v_cc);
            p6_tph <= p5_fr8 + c_tcr38;
            p6_ae <= p5_ae;
            -- 7
            if f_slt(p6_tp, 0) then r_cm_a <= s_teeth & x"00";
            elsif f_sgt(p6_tp, 255) then r_cm_a <= s_teeth & x"FF";
            else r_cm_a <= s_teeth & unsigned(p6_tp(7 downto 0)); end if;
            w7_wf <= unsigned(r_pf_q(5 downto 0)); w7_wb <= unsigned(r_pb_q(5 downto 0));
            w7_wa <= w6_wa; w7_lm <= w6_lm; w7_abm <= w6_abm;
            p7_ado <= f_oabs(p6_dco)(7 downto 0);
            p7_adc <= f_oabs(p6_dcc)(7 downto 0);
            p7_or <= p6_or;
            if f_ult(p6_tph, 102) then p7_tk <= '1'; else p7_tk <= '0'; end if;
            if f_ult(p6_tph, 23) then p7_red <= '1'; else p7_red <= '0'; end if;
            p7_win <= w6_win;
            p7_ae <= p6_ae;
            -- 8
            w8_wb2 <= w7_wb + resize(w7_lm, 6);
            if w7_wf > w7_wa then w8_m1 <= w7_wf; else w8_m1 <= resize(w7_wa, 6); end if;
            w8_abm <= w7_abm;
            if p7_ado < l_ho then p8_dino <= '1'; else p8_dino <= '0'; end if;
            p8_adc <= p7_adc; p8_or <= p7_or; p8_tk <= p7_tk; p8_red <= p7_red; p8_win <= p7_win;
            p8_ae <= p7_ae;
            -- 9
            if w8_m1 > w8_wb2 then w9_w <= w8_m1; else w9_w <= w8_wb2; end if;
            w9_abm <= w8_abm;
            p9_hw <= unsigned(r_cm_q(7 downto 0)); p9_aor <= unsigned(r_cm_q(11 downto 8));
            p9_gl <= unsigned(r_cm_q(14 downto 12));
            p9_adc <= p8_adc; p9_dino <= p8_dino; p9_or <= p8_or; p9_tk <= p8_tk; p9_red <= p8_red;
            p9_win <= p8_win; p9_ae <= p8_ae;
            -- 10
            w10_pl <= resize(w9_w(2 downto 0) * c_g4, 11);
            w10_ph <= resize(w9_w(5 downto 3) * c_g4, 11);
            w10_abm <= w9_abm;
            if l_comb = '1' then
                if p9_adc < p9_hw then p10_dinc <= '1'; else p10_dinc <= '0'; end if;
            else
                if p9_adc < l_hc then p10_dinc <= '1'; else p10_dinc <= '0'; end if;
            end if;
            p10_dino <= p9_dino; p10_or <= p9_or; p10_aor <= p9_aor; p10_gl <= p9_gl;
            p10_tk <= p9_tk; p10_red <= p9_red; p10_win <= p9_win; p10_ae <= p9_ae;
            -- 11
            v_g := resize(w10_pl, 14) + shift_left(resize(w10_ph, 14), 3);
            w11_wg <= v_g(13 downto 6);
            if l_comb = '1' then
                if p10_or = '0' and p10_dinc = '1' then
                    v_a4 := to_unsigned(8, 4); p11_gl <= p10_gl;
                elsif p10_or = '1' then
                    v_a4 := p10_aor; p11_gl <= (others => '0');
                else
                    v_a4 := (others => '0'); p11_gl <= (others => '0');
                end if;
                if v_a4 > w10_abm then p11_a <= w10_abm; else p11_a <= v_a4; end if;
            else
                p11_gl <= (others => '0');
                if (p10_or = '1' and p10_dino = '1') or (p10_or = '0' and p10_dinc = '1') then p11_a <= p10_ae;
                else p11_a <= (others => '0'); end if;
            end if;
            p11_or <= p10_or; p11_tk <= p10_tk; p11_red <= p10_red; p11_win <= p10_win;
            if f_ult(a_dc, 14) then p11_dot <= '1'; else p11_dot <= '0'; end if;
            -- 12: palette address; ink, alpha, shade (ticks where nothing shows, seams on top)
            r_pal_a <= s_pal & (w11_wg(6 downto 0) + c_off);
            v_g3 := p11_gl;
            if l_seam = '1' then
                v_g3 := "000";
                if p11_dot = '1' then v_ink := "100"; p12_a <= to_unsigned(8, 4);
                else v_ink := "101"; p12_a <= to_unsigned(4, 4); end if;
            elsif p11_win = '1' and p11_tk = '1' and p11_a(3 downto 2) = "00" then
                if p11_red = '1' then v_ink := "011"; else v_ink := "010"; end if;
                p12_a <= to_unsigned(8, 4);
            else
                v_ink := "00" & p11_or; p12_a <= p11_a;
            end if;
            r_ink_a <= s_pal & v_ink & v_g3;
            -- 13: ROMs; 14: fabric copies
            p13_a <= p12_a;
            p14_wash <= r_pal_q(29 downto 0); p14_ink <= r_ink_q(29 downto 0); p14_a <= p13_a;
            -- 15: ink - wash
            p15_dy <= signed(resize(unsigned(p14_ink(9 downto 0)), 11)) - signed(resize(unsigned(p14_wash(9 downto 0)), 11));
            p15_du <= signed(resize(unsigned(p14_ink(19 downto 10)), 11)) - signed(resize(unsigned(p14_wash(19 downto 10)), 11));
            p15_dv <= signed(resize(unsigned(p14_ink(29 downto 20)), 11)) - signed(resize(unsigned(p14_wash(29 downto 20)), 11));
            p15_wash <= p14_wash; p15_a <= p14_a;
            -- 16: (ink - wash) x alpha, two partial sums per channel
            p16_py <= f_gate(p15_dy, p15_a(0), 0) + f_gate(p15_dy, p15_a(1), 1);
            p16_qy <= f_gate(p15_dy, p15_a(2), 2) or f_gate(p15_dy, p15_a(3), 3);
            p16_pu <= f_gate(p15_du, p15_a(0), 0) + f_gate(p15_du, p15_a(1), 1);
            p16_qu <= f_gate(p15_du, p15_a(2), 2) or f_gate(p15_du, p15_a(3), 3);
            p16_pv <= f_gate(p15_dv, p15_a(0), 0) + f_gate(p15_dv, p15_a(1), 1);
            p16_qv <= f_gate(p15_dv, p15_a(2), 2) or f_gate(p15_dv, p15_a(3), 3);
            p16_wash <= p15_wash;
            -- 17
            p17_my <= p16_py + p16_qy; p17_mu <= p16_pu + p16_qu; p17_mv <= p16_pv + p16_qv;
            p17_wash <= p16_wash;
            -- 18: wash + (ink - wash) alpha / 8; pillar coordinate and grey
            v_14 := signed(resize(unsigned(p17_wash(9 downto 0)), 15)) + shift_right(p17_my, 3);
            p18_y <= unsigned(v_14(9 downto 0));
            v_14 := signed(resize(unsigned(p17_wash(19 downto 10)), 15)) + shift_right(p17_mu, 3);
            p18_u <= unsigned(v_14(9 downto 0));
            v_14 := signed(resize(unsigned(p17_wash(29 downto 20)), 15)) + shift_right(p17_mv, 3);
            p18_v <= unsigned(v_14(9 downto 0));
            if s_pair = '1' and f_uge(b_X, 1920) then p18_xp <= 3840 - b_X; else p18_xp <= b_X; end if;
            if s_pair = '1' and f_ugt(b_X, 3840) then p18_xb <= '1'; else p18_xb <= '0'; end if;
            if f_slt(b_lp(19 downto 4), C_CB_LMIN) then p18_grey <= to_unsigned(C_CB_LMIN, 10);
            elsif f_sgt(b_lp(19 downto 4), C_CB_LMAX) then p18_grey <= to_unsigned(C_CB_LMAX, 10);
            else p18_grey <= unsigned(b_lp(13 downto 4)); end if;
            -- 19
            if p18_xp < (l_xep & '0') or p18_xb = '1' then p19_pil <= '1'; else p19_pil <= '0'; end if;
            p19_grey <= p18_grey; p19_y <= p18_y; p19_u <= p18_u; p19_v <= p18_v;
            -- 20
            if p19_pil = '1' then
                p20_y <= p19_grey; p20_u <= to_unsigned(512, 10); p20_v <= to_unsigned(512, 10);
            else
                p20_y <= p19_y; p20_u <= p19_u; p20_v <= p19_v;
            end if;
            -- 21: compose; neutral black outside the generated avid
            if s_gav_sr(19) = '0' then
                s_y10 <= to_signed(64, 12); s_u10 <= to_unsigned(512, 10); s_v10 <= to_unsigned(512, 10);
            else
                s_y10 <= signed(resize(p20_y, 12)); s_u10 <= p20_u; s_v10 <= p20_v;
            end if;
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- K5 Palette (v0.3.0, uniform Heirloom controls): steps 2..9 recolour the
    -- finished picture from C_KPAL (step & warm & tone band); Photo and Candy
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
            -- 22: address; band = 1.25 (Y - 64) / 32 (0 .. 31), warm = U >= 512
            if f_sgt(s_y10, 64) then v_d := unsigned(s_y10(9 downto 0)) - 64; else v_d := (others => '0'); end if;
            v_e := resize(v_d, 11) + resize(v_d(9 downto 2), 11);
            if v_e(10) = '1' then kp_a <= s_pali(2 downto 0) & s_u10(9) & "11111";
            else kp_a <= s_pali(2 downto 0) & s_u10(9) & v_e(9 downto 5); end if;
            kp_y1 <= s_y10; kp_u1 <= s_u10; kp_v1 <= s_v10;
            -- 23: table read (p_kprom); 24: fabric copy
            kp_y2 <= kp_y1; kp_u2 <= kp_u1; kp_v2 <= kp_v1;
            kp_f <= kp_q;
            kp_y3 <= kp_y2; kp_u3 <= kp_u2; kp_v3 <= kp_v2;
            -- 25: the step's colour or the picture; black off the generated avid
            if s_gav_sr(23) = '0' then
                kp_yo <= to_signed(64, 12); kp_uo <= to_unsigned(512, 10); kp_vo <= to_unsigned(512, 10);
            elsif s_kpon = '1' then
                kp_yo <= signed(resize(unsigned(kp_f(15 downto 10)) & "0000", 12));
                kp_uo <= unsigned(kp_f(9 downto 5)) & "00000";
                kp_vo <= unsigned(kp_f(4 downto 0)) & "00000";
            else
                kp_yo <= kp_y3; kp_uo <= kp_u3; kp_vo <= kp_v3;
            end if;
            s_bxh <= s_bxh(6 downto 0) & s_gav_sr(23);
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
            if f_slt(kp_yo, 64) then s_y11 <= to_unsigned(64, 10);
            elsif f_sgt(kp_yo, 940) then s_y11 <= to_unsigned(940, 10);
            else s_y11 <= unsigned(kp_yo(9 downto 0)); end if;
            s_y12 <= s_y11; s_y13 <= s_y12; s_y14 <= s_y13; s_y15 <= s_y14; s_y16x <= s_y15;
            v_sy := resize(s_y14, 12) + shift_left(resize(s_y15, 12), 1) + resize(s_y16x, 12);
            s_yf <= v_sy(11 downto 2);
            -- luma toward black (x 13/16); blanking gate
            if f_ugt(s_yf, 64) then v_dl := s_yf - 64; else v_dl := (others => '0'); end if;
            if s_gav_sr(30) = '1' then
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
    data_out.hsync_n <= s_syo(1);
    data_out.vsync_n <= s_syo(2);
    data_out.field_n <= s_syo(3);
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture cabana;
