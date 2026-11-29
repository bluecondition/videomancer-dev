-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Orb v0.1.0 -- Hardline.  Vasarely's striped sphere: one ball that exists only because its black and white
-- stripes curve against a ground of straight stripes at a counter angle.  The ball is cut by parallel planes
-- spaced evenly over its surface, so the stripes curve round it and crowd toward the limb; the slider rolls the
-- planes through 180 degrees.  Black and white only: U = V = 512 on every pixel.
--
-- On the unit sphere p = (X, Y, Z) the plane normal is n = cos(th) z + sin(th) e (e in the picture plane, at a
-- right angle to the roll axis), u = n . p, and the stripe phase is K F(u) + drift + camera with
-- F(u) = asin(k u) / asin(k) (k = 0.985) and K = (pi / 2) R / lambda: stripes evenly spaced over the surface.
--
--   K1  X        the ball's centre                  K2  Y        the ball's centre
--   K3  Period   the stripe spacing (ball and ground together), 32 .. 256 virtual px, exponential
--   K4  Size     the ball's radius, 0.2 .. 1.3 screen heights, exponential
--   K5  Drift    bipolar speed: the stripes stream over the ball, the ground slides the other way at 1/3
--   K6  Camera   luma adds to both phases (7 cycles at full white) and widens the white stripes (engraving tone)
--   S7  Glide    Off = the knob values of this field start / On = eased
--   S8  Ground   Stripes / Black (the ball alone)
--   S9  Angle    Counter (the ground stripes at a counter angle) / With (along the ball's bands: the
--                ball dissolves into the ground and exists only where its stripes curve)
--   S10 Weight   Bold (equal bands) / Fine (white lines of 1/6 duty)
--   S11 Source   Video / Osc
--   P12 ROLL     0 = planes facing (a bull's-eye), 50 % = edge-on (latitude bands), 100 % = facing from the far
--                side, tilted 30 degrees (the rings pushed toward the limb)
--
-- Chassis: the Kinetic riley shell via hardline/guilloche (timing-ID virtual-1080 steps, generated avid with the
-- parity-locked start, glides, source field with the dazzle line-0 Osc fix, luma conditioning).
--   [A] TIMING AND VIRTUAL COORDINATES   [B] CONTROLS   [C] ENGINE: per-field sequencer (one serial multiplier),
--   line engine (its own serial multiplier), beam DDAs   [D] SOURCE FIELD   [E] BALL / GROUND (one AA path)
--   [F] OUTPUT
--
-- Stage numbering: stage 1 is the generated avid's own clock; a register "at stage S" holds pixel n at
-- T + S + n (T = the g_start clock).  Pixel n sits at x = -dxm + (n + 1) xs half virtual px (h).  The output
-- luma register is at stage 41 and the output register 9 clocks later (C_LAT = 52) in every mode.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.orb_pkg.all;
use work.all;

architecture orb of program_top is
    constant C_LAT : integer := 52;   -- = processing_delay_clks

    -- TOML defaults: the glides and holds start there
    constant C_DEF_K1  : integer := 468;
    constant C_DEF_K2  : integer := 512;
    constant C_DEF_K3  : integer := 280;
    constant C_DEF_K4  : integer := 380;
    constant C_DEF_K6  : integer := 1023;
    constant C_DEF_P12 : integer := 614;
    constant C_DEF_K5  : integer := 690;

    ---------------------------------------------------------------------------
    -- [A] timing-ID steps
    ---------------------------------------------------------------------------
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
    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;
    -- a + b or a - b on ONE carry chain (the low column makes the carry-in)
    function f_addsub(a, b : unsigned; sub : std_logic) return unsigned is
        variable v_a, v_b, v_r : unsigned(a'length + 1 downto 0);
    begin
        v_a := '0' & a & '1';
        if sub = '1' then v_b := '0' & (not b) & '1'; else v_b := '0' & b & '0'; end if;
        v_r := v_a + v_b;
        return v_r(a'length downto 1);
    end function;

    attribute no_rw_check : boolean;


    -- [A] timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(10 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal s_dxm  : unsigned(10 downto 0) := to_unsigned(1922, 11);

    -- [A] generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift := (others => '1');
    signal s_vsync_sr : t_bit_shift := (others => '1');
    signal s_gav_sr   : t_bit_shift := (others => '0');   -- s_gav_sr(k): pixels 0 .. W - 1 at stage k + 2
    signal s_field_q  : std_logic := '1';
    signal s_st       : std_logic_vector(0 to 29) := (others => '0');   -- s_st(k) = g_start delayed k + 1

    -- [B] knobs: +-1-count holds, glide accumulators (Q10.6), switches
    signal s_hx : unsigned(9 downto 0) := to_unsigned(C_DEF_K1, 10);
    signal s_hy : unsigned(9 downto 0) := to_unsigned(C_DEF_K2, 10);
    signal s_hp : unsigned(9 downto 0) := to_unsigned(C_DEF_K3, 10);
    signal s_hs : unsigned(9 downto 0) := to_unsigned(C_DEF_K4, 10);
    signal s_hc : unsigned(9 downto 0) := to_unsigned(C_DEF_K6, 10);
    signal s_ht : unsigned(9 downto 0) := to_unsigned(C_DEF_P12, 10);
    signal s_hv : unsigned(9 downto 0) := to_unsigned(C_DEF_K5, 10);
    signal s_ax : unsigned(15 downto 0) := to_unsigned(C_DEF_K1 * 64, 16);
    signal s_ay : unsigned(15 downto 0) := to_unsigned(C_DEF_K2 * 64, 16);
    signal s_ap : unsigned(15 downto 0) := to_unsigned(C_DEF_K3 * 64, 16);
    signal s_as : unsigned(15 downto 0) := to_unsigned(C_DEF_K4 * 64, 16);
    signal s_ac : unsigned(15 downto 0) := to_unsigned(C_DEF_K6 * 64, 16);
    signal s_at : unsigned(15 downto 0) := to_unsigned(C_DEF_P12 * 64, 16);
    signal s_av : unsigned(15 downto 0) := to_unsigned(C_DEF_K5 * 64, 16);
    signal s_gm : unsigned(15 downto 0) := (others => '0');
    signal s_gr, s_gh, s_gt : unsigned(9 downto 0) := (others => '0');
    signal s_hd : signed(10 downto 0) := (others => '0');
    signal s_gd : signed(16 downto 0) := (others => '0');
    signal z_gp : unsigned(2 downto 0) := (others => '0');
    signal z_gc : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';
    signal s_glide : std_logic := '1';
    signal s_black, s_with, s_fine, s_src : std_logic := '0';

    -- [C] ROMs read by the sequencer
    signal r_ex_a : unsigned(7 downto 0) := (others => '0');
    signal r_ex_q, r_exf : unsigned(15 downto 0) := (others => '0');
    signal r_sn_a : unsigned(7 downto 0) := (others => '0');
    signal r_sn_q, r_snf : unsigned(15 downto 0) := (others => '0');

    -- [C] drift decode (zc 50 .. 56)
    signal z_vneg, z_vzero : std_logic := '1';
    signal z_va   : unsigned(9 downto 0) := (others => '0');
    signal z_u    : unsigned(9 downto 0) := (others => '0');
    signal z_ls   : unsigned(9 downto 0) := (others => '0');
    signal s_spd  : unsigned(19 downto 0) := (others => '0');
    signal s_ssh  : unsigned(3 downto 0) := (others => '0');
    signal s_dA, s_dG : unsigned(19 downto 0) := (others => '0');   -- drift: ball / ground phase, Q0.20

    -- [C] the engine: microcode (orb_pkg f_uc), one serial multiplier (24 x 16 -> 40), a serial shift, a
    -- normaliser, an adder, and a 64 x 32 register file in block RAM.  Fabric copies of the results the pixel
    -- path, the line hand-over and the engine's own control need.
    type t_rf is array (0 to 63) of std_logic_vector(31 downto 0);
    signal rf_ram : t_rf := (others => (others => '0'));
    attribute no_rw_check of rf_ram : signal is true;
    signal rf_ra, rf_wa : unsigned(5 downto 0) := (others => '0');
    signal rf_q, rf_f, rf_wd : std_logic_vector(31 downto 0) := (others => '0');
    signal rf_we  : std_logic := '0';
    signal u_pc   : unsigned(5 downto 0) := (others => '0');
    signal u_st   : unsigned(2 downto 0) := (others => '0');
    signal u_cnt  : unsigned(4 downto 0) := (others => '0');
    signal u_w    : std_logic_vector(63 downto 0) := (others => '0');
    signal u_lcnt : unsigned(1 downto 0) := (others => '0');
    signal uc_a   : unsigned(6 downto 0) := (others => '0');
    signal uc_q, uc_f : std_logic_vector(31 downto 0) := (others => '0');
    signal u_av   : signed(24 downto 0) := (others => '0');
    signal u_bv   : signed(16 downto 0) := (others => '0');
    signal m_A    : unsigned(23 downto 0) := (others => '0');
    signal m_B    : unsigned(15 downto 0) := (others => '0');
    signal m_C    : unsigned(31 downto 0) := (others => '0');
    signal m_acc  : unsigned(39 downto 0) := (others => '0');
    signal m_sh   : unsigned(4 downto 0) := (others => '0');
    signal m_sa, m_sb, m_neg : std_logic := '0';
    signal n_k    : unsigned(4 downto 0) := (others => '0');
    -- fabric copies
    signal q_octP, q_octR : unsigned(9 downto 0) := (others => '0');
    signal q_th   : unsigned(9 downto 0) := (others => '0');
    signal q_shP  : unsigned(2 downto 0) := (others => '0');
    signal q_shR, q_jn : unsigned(1 downto 0) := (others => '0');
    signal c_gdx  : unsigned(23 downto 0) := (others => '0');
    signal c_gain : unsigned(7 downto 0) := (others => '0');
    signal c_x0s  : unsigned(10 downto 0) := to_unsigned(1920, 11);
    signal c_ytop : unsigned(17 downto 0) := to_unsigned(138112, 18);
    signal c_ym1b : unsigned(17 downto 0) := to_unsigned(138368, 18);
    signal c_yini : unsigned(17 downto 0) := to_unsigned(138304, 18);
    signal c_cm   : unsigned(13 downto 0) := to_unsigned(5670, 14);
    signal c_sgc  : std_logic := '0';
    signal c_dU   : unsigned(28 downto 0) := (others => '0');
    signal c_Mx   : unsigned(9 downto 0) := (others => '0');
    signal c_base : unsigned(4 downto 0) := (others => '0');
    signal c_st2  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal c_S0   : unsigned(25 downto 0) := (others => '0');
    signal c_D0   : unsigned(17 downto 0) := (others => '0');
    signal c_K64  : unsigned(11 downto 0) := (others => '0');
    signal n_Q, cur_Q : signed(26 downto 0) := (others => '0');
    signal n_U0   : unsigned(28 downto 0) := (others => '0');
    signal n_G0   : unsigned(23 downto 0) := (others => '0');

    -- [C] beam DDAs
    signal b_S : unsigned(25 downto 0) := (others => '0');
    signal b_D : signed(17 downto 0) := (others => '0');
    signal b_U : unsigned(28 downto 0) := (others => '0');
    signal b_G : unsigned(23 downto 0) := (others => '0');

    -- [D] source field
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    signal s_sl  : unsigned(5 downto 0) := (others => '0');
    signal s_avd : std_logic_vector(1 to 5) := (others => '0');
    signal s_col, s_pcol, s_bcol, s_ecol : unsigned(10 downto 0) := (others => '0');
    signal s_p, s_pfirst : unsigned(13 downto 0) := (others => '0');
    signal c_bn  : unsigned(6 downto 0) := to_unsigned(48, 7);
    signal c_brp : unsigned(7 downto 0) := to_unsigned(209, 8);
    signal c_iir : unsigned(2 downto 0) := to_unsigned(5, 3);
    type t_bx is array (0 to 255) of unsigned(15 downto 0);
    signal bx_ram : t_bx := (others => (others => '0'));
    attribute no_rw_check of bx_ram : signal is true;
    signal bx_wp, bx_rp : unsigned(7 downto 0) := (others => '0');
    signal bx_q : unsigned(15 downto 0) := (others => '0');
    signal s_bcnt : unsigned(6 downto 0) := (others => '0');
    signal s_bsum : unsigned(18 downto 0) := (others => '0');
    signal s_ev, s_fl : std_logic := '0';
    signal s_eb, s_eq : unsigned(15 downto 0) := (others => '0');
    type t_lb is array (0 to 1023) of unsigned(15 downto 0);
    signal lb_ram : t_lb := (others => (others => '0'));
    attribute no_rw_check of lb_ram : signal is true;
    signal lb_q1, lb_wd : unsigned(15 downto 0) := (others => '0');
    signal lb_dd : signed(13 downto 0) := (others => '0');
    signal lb_wa : unsigned(9 downto 0) := (others => '0');
    signal lb_we : std_logic := '0';
    signal h_cur, h_prev, s8_q : unsigned(15 downto 0) := (others => '0');
    signal h_dy, s8_dy : signed(13 downto 0) := (others => '0');
    signal h_ph : std_logic := '0';
    signal s9_D  : unsigned(15 downto 0) := (others => '0');
    signal s9_Dy : signed(13 downto 0) := (others => '0');

    -- [E] ball geometry (4 .. 16)
    signal p_cls  : std_logic_vector(5 to 29) := (others => '0');   -- inside the ball, per stage
    signal p4_t   : signed(26 downto 0) := (others => '0');
    signal p5_v   : unsigned(23 downto 0) := (others => '0');
    signal p6_v   : unsigned(23 downto 0) := (others => '0');
    signal p6_c   : unsigned(4 downto 0) := (others => '0');
    signal p6_tq  : unsigned(4 downto 0) := (others => '0');
    signal p7_vn  : unsigned(14 downto 0) := (others => '0');
    signal p7_c   : unsigned(4 downto 0) := (others => '0');
    signal p7_lc  : unsigned(4 downto 0) := (others => '0');
    signal p8_a   : unsigned(9 downto 0) := (others => '0');
    signal p8_f, p9_f : unsigned(2 downto 0) := (others => '0');
    signal p8_e2, p9_e2, p10_e2 : unsigned(3 downto 0) := (others => '0');
    signal p9_sl  : unsigned(4 downto 0) := (others => '0');
    signal p9_sq, p10_sq : unsigned(15 downto 0) := (others => '0');
    signal p10_pi : unsigned(7 downto 0) := (others => '0');
    signal p11_sm : unsigned(11 downto 0) := (others => '0');
    signal p11_sh, p12_sh, p13_sh, p14_sh, p15_sh : unsigned(4 downto 0) := (others => '0');
    signal p12_pp0, p12_pp1, p12_pp2, p13_pp2 : unsigned(13 downto 0) := (others => '0');
    signal p13_q  : unsigned(17 downto 0) := (others => '0');
    signal p14_P, p15_P : unsigned(21 downto 0) := (others => '0');
    signal p16_Y  : unsigned(16 downto 0) := (others => '0');
    -- [E] ball phase (17 .. 27)
    signal p17_u  : signed(19 downto 0) := (others => '0');
    signal p18_a  : unsigned(8 downto 0) := (others => '0');
    signal p18_fr, p19_fr, p20_fr : unsigned(4 downto 0) := (others => '0');
    signal p_su   : std_logic_vector(18 to 26) := (others => '0');
    signal p19_ft, p19_fs, p20_ft, p20_fs, p21_ft, p22_ft : unsigned(15 downto 0) := (others => '0');
    signal p22_F  : unsigned(15 downto 0) := (others => '0');
    signal p21_si : unsigned(13 downto 0) := (others => '0');
    signal p23_F  : unsigned(11 downto 0) := (others => '0');
    signal p24_pp0, p24_pp1, p24_pp2, p25_pp2 : unsigned(15 downto 0) := (others => '0');
    signal p25_q  : unsigned(19 downto 0) := (others => '0');
    signal p26_P  : unsigned(17 downto 0) := (others => '0');
    signal p27_x  : unsigned(15 downto 0) := (others => '0');
    -- [E] the shared phase (28 ..): the ball's inside, the ground's outside
    signal p28_s, p29_s, p30_s : unsigned(15 downto 0) := (others => '0');
    signal p28_g  : unsigned(15 downto 0) := (others => '0');
    signal p28_D : unsigned(15 downto 0) := (others => '0');
    signal p29_W, p30_W : unsigned(11 downto 0) := (others => '0');
    signal p29_tg, p30_tg : unsigned(3 downto 0) := (others => '0');
    type t_ps is array (0 to 2047) of unsigned(11 downto 0);
    signal ps_ram : t_ps := (others => (others => '0'));
    attribute no_rw_check of ps_ram : signal is true;
    signal ps_q   : unsigned(11 downto 0) := (others => '0');
    signal ps_f   : unsigned(11 downto 0) := (others => '0');
    signal ps_ra, ps_wa1, ps_wa2, ps_wa : unsigned(10 downto 0) := (others => '0');
    signal ps_we  : std_logic := '0';
    signal ps_wd  : unsigned(11 downto 0) := (others => '0');
    signal s_f1p, s_f1 : std_logic := '0';
    signal p29_hb, p29_vb, p30_mx, p30_mn : unsigned(15 downto 0) := (others => '0');
    signal p29_hok, p29_vok : std_logic := '0';
    signal p_cg   : std_logic_vector(29 to 38) := (others => '0');   -- the hard ground (white), per stage
    signal ab_fp  : unsigned(15 downto 0) := (others => '0');
    signal ab_d0  : unsigned(10 downto 0) := (others => '0');
    signal ab_in0 : std_logic := '0';
    signal ab_tg0 : unsigned(3 downto 0) := (others => '0');
    signal g29_d  : unsigned(10 downto 0) := (others => '0');
    signal g29_in : std_logic := '0';
    -- long delay of the limb coverage and the class (stage 7 -> 38) in a block-RAM ring
    type t_dl is array (0 to 255) of unsigned(7 downto 0);
    signal dl_ram : t_dl := (others => (others => '0'));
    attribute no_rw_check of dl_ram : signal is true;
    signal dl_wp, dl_rp : unsigned(7 downto 0) := (others => '0');
    signal dl_q, dl_f : unsigned(7 downto 0) := (others => '0');
    signal p39_pr : signed(11 downto 0) := (others => '0');
    signal p39_cb, p39_cg : unsigned(4 downto 0) := (others => '0');
    signal p39_in : std_logic := '0';
    signal p40_o  : unsigned(4 downto 0) := (others => '0');
    signal p41_y, p42_y, p43_y : unsigned(9 downto 0) := to_unsigned(64, 10);

    -- [F] output conditioning
    type t_u10 is array (natural range <>) of unsigned(9 downto 0);
    signal s_yd : t_u10(1 to 3) := (others => to_unsigned(64, 10));
    signal s47_ya : unsigned(11 downto 0) := (others => '0');
    signal s47_yb : unsigned(9 downto 0) := (others => '0');
    signal s48_y, s49_y, s50_y : unsigned(9 downto 0) := to_unsigned(64, 10);

    -- AA unit stages (per path): normalise, reciprocal, shift, product, coverage, fade
    type t_aa is record
        n    : unsigned(15 downto 0);
        c    : unsigned(3 downto 0);
        fp   : unsigned(15 downto 0);
        d    : unsigned(10 downto 0);
        ins  : std_logic;
        tg   : unsigned(3 downto 0);
        rr   : unsigned(4 downto 0);
        x    : unsigned(5 downto 0);
        f    : unsigned(2 downto 0);
        dpx  : unsigned(5 downto 0);
        cov  : unsigned(4 downto 0);
        pf   : signed(7 downto 0);
    end record;
    constant C_AA0 : t_aa := (n => (others => '0'), c => (others => '0'), fp => (others => '0'),
                              d => (others => '0'), ins => '0', tg => (others => '0'), rr => (others => '0'),
                              x => (others => '0'), f => (others => '0'), dpx => (others => '0'),
                              cov => (others => '0'), pf => (others => '0'));
    type t_aas is array (0 to 6) of t_aa;
    signal ab : t_aas := (others => C_AA0);

    -- the AA unit, one stage per call (k = 0 .. 6)
    procedure aa_step(signal a : inout t_aas; fp : unsigned(15 downto 0); d : unsigned(10 downto 0);
                      ins : std_logic; tg : unsigned(3 downto 0)) is
        variable v_n  : unsigned(15 downto 0);
        variable v_c  : unsigned(3 downto 0);
        variable v_x  : unsigned(14 downto 0);
        variable v_pr : unsigned(10 downto 0);
        variable v_e  : signed(5 downto 0);
        variable v_t, v_tn : signed(5 downto 0);
        variable v_a  : unsigned(3 downto 0);
        variable v_m  : unsigned(5 downto 0);
        variable v_s  : signed(7 downto 0);
    begin
        -- 0: normalise by 8 and 4
        v_n := fp; v_c := "0000";
        if v_n(15 downto 8) = 0 then v_n := v_n(7 downto 0) & x"00"; v_c := "1000"; end if;
        if v_n(15 downto 12) = 0 then v_n := v_n(11 downto 0) & x"0"; v_c := v_c + 4; end if;
        a(0).n <= v_n; a(0).c <= v_c; a(0).d <= d; a(0).ins <= ins; a(0).tg <= tg;
        if fp <= 1024 then a(0).f <= "000";
        elsif fp >= 2048 then a(0).f <= "100";
        else
            v_x := resize(fp - 1024, 15);
            a(0).f <= v_x(10 downto 8);
        end if;
        -- 1: by 2 and 1 -> L = 15 - c, the mantissa -> 1 / mantissa
        v_n := a(0).n; v_c := a(0).c;
        if v_n(15 downto 14) = 0 then v_n := v_n(13 downto 0) & "00"; v_c := v_c + 2; end if;
        if v_n(15) = '0' then v_n := v_n(14 downto 0) & '0'; v_c := v_c + 1; end if;
        a(1) <= a(0);
        a(1).c <= v_c; a(1).rr <= f_rr(v_n(14 downto 11));
        -- 2: x = (d << 4) >> L, saturating at 63; the fade in quarters
        v_x := a(1).d & "0000";
        v_c := not a(1).c;                                   -- L = 15 - c
        if v_c(3) = '1' then v_x := x"00" & v_x(14 downto 8); end if;
        if v_c(2) = '1' then v_x := x"0" & v_x(14 downto 4); end if;
        if v_c(1) = '1' then v_x := "00" & v_x(14 downto 2); end if;
        if v_c(0) = '1' then v_x := '0' & v_x(14 downto 1); end if;
        a(2) <= a(1);
        if v_x(14 downto 6) /= 0 then a(2).x <= "111111"; else a(2).x <= v_x(5 downto 0); end if;
        -- 3: x rr -> the distance in 1/16 px
        v_pr := a(2).x * a(2).rr;
        a(3) <= a(2);
        a(3).dpx <= v_pr(9 downto 4);
        -- 4: coverage 0 .. 16
        a(4) <= a(3);
        if a(3).ins = '1' then
            if a(3).dpx >= 8 then a(4).cov <= to_unsigned(16, 5); else a(4).cov <= resize(a(3).dpx, 5) + 8; end if;
        else
            if a(3).dpx >= 8 then a(4).cov <= (others => '0'); else a(4).cov <= to_unsigned(8, 5) - resize(a(3).dpx, 5); end if;
        end if;
        -- 5: f x (target - cov), on the magnitude, then the sign
        v_t := signed(resize(a(4).tg, 6)) - signed(resize(a(4).cov, 6));
        v_tn := -v_t;
        if v_t(5) = '1' then v_a := unsigned(v_tn(3 downto 0)); else v_a := unsigned(v_t(3 downto 0)); end if;
        case to_integer(a(4).f) is
            when 1      => v_m := resize(v_a, 6);
            when 2      => v_m := resize(v_a, 6) sll 1;
            when 3      => v_m := (resize(v_a, 6) sll 1) + resize(v_a, 6);
            when 4      => v_m := resize(v_a, 6) sll 2;
            when others => v_m := (others => '0');
        end case;
        a(5) <= a(4);
        if v_t(5) = '1' then a(5).pf <= -signed(resize(v_m, 8)); else a(5).pf <= signed(resize(v_m, 8)); end if;
        -- 6: cov + pf / 4 (floor)
        v_s := signed(resize(a(5).cov, 8)) + shift_right(a(5).pf, 2);
        a(6) <= a(5);
        a(6).cov <= unsigned(v_s(4 downto 0));
    end procedure;

    -- the stripe distance: frac -> distance to the stripe centre dc, the edge W = base + min(D >> 5, 768),
    -- inside = dc < W, d = |dc - W|, the fade target (W + 64) >> 7
    procedure stripe(ph : unsigned(15 downto 0); w : unsigned(11 downto 0);
                     signal d : out unsigned(10 downto 0); signal ins : out std_logic) is
        variable v_fr : unsigned(11 downto 0);
        variable v_dc : unsigned(11 downto 0);
        variable v_t  : unsigned(12 downto 0);
    begin
        v_fr := ph(11 downto 0);
        if v_fr(11) = '0' then v_dc := v_fr; else v_dc := not v_fr; end if;      -- 4095 - fr (fr >= 2048)
        v_t := ('0' & v_dc) - ('0' & w);
        ins <= v_t(12);
        if v_t(12) = '1' then v_t := not v_t; end if;                            -- w - dc - 1 inside
        d <= v_t(10 downto 0);
    end procedure;

begin

    ---------------------------------------------------------------------------
    -- ROMs and RAMs (one write statement each; registered reads)
    ---------------------------------------------------------------------------
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_ex_q <= C_OR_EXP(to_integer(r_ex_a));
            r_exf  <= r_ex_q;
            r_sn_q <= C_OR_SIN(to_integer(r_sn_a));
            r_snf  <= r_sn_q;
            p9_sq  <= C_OR_SQI(to_integer(p8_a));
            uc_q   <= std_logic_vector(C_OR_UC(to_integer(uc_a)));
            uc_f   <= uc_q;
            p19_ft <= C_OR_FT(to_integer(p18_a));
            p19_fs <= C_OR_FS(to_integer(p18_a));
        end if;
    end process p_rom;

    -- box delay: read (box length) samples behind the write
    p_bxram : process(clk)
    begin
        if rising_edge(clk) then
            bx_q <= bx_ram(to_integer(bx_rp));
            if s_avd(2) = '1' then bx_ram(to_integer(bx_wp)) <= resize(s_p, 16); end if;
        end if;
    end process p_bxram;

    -- camera-field line store (half horizontal resolution): read 3 pixels ahead of the write
    p_lbram : process(clk)
    begin
        if rising_edge(clk) then
            lb_q1 <= lb_ram(to_integer(s_pcol(10 downto 1)));
            if lb_we = '1' then lb_ram(to_integer(lb_wa)) <= lb_wd; end if;
        end if;
    end process p_lbram;

    -- shared-phase line store: read at stage 26 (address n), written at stage 29 (address n)
    p_psram : process(clk)
    begin
        if rising_edge(clk) then
            ps_q <= ps_ram(to_integer(ps_ra));
            if ps_we = '1' then ps_ram(to_integer(ps_wa)) <= ps_wd; end if;
        end if;
    end process p_psram;

    -- long delay ring: written at stage 7, read 29 clocks behind -> the data at stage 38 (+ fabric register)
    p_dlram : process(clk)
    begin
        if rising_edge(clk) then
            dl_q <= dl_ram(to_integer(dl_rp));
            dl_ram(to_integer(dl_wp)) <= "00" & p_cls(7) & p7_lc;
        end if;
    end process p_dlram;


    ---------------------------------------------------------------------------
    -- [A] TIMING + [B] CONTROLS + drift decode
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_st  : signed(16 downto 0);
        variable v_11, v_11n : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            -- [A] timing ID -> steps (decoded free-running)
            s_tid <= registers_in(8)(3 downto 0);
            s_ys  <= f_vstep_y(s_tid);
            s_xsr <= f_vstep_x(s_tid);

            -- [A] vblank zone: no avid for 1024 clocks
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

            -- [A] width: source avid pixels per line, max over the field
            s_avq <= data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;

            -- [A][B] per-field latches
            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                s_glide <= registers_in(6)(0);
                s_black <= registers_in(6)(1);
                s_with  <= registers_in(6)(2);
                s_fine  <= registers_in(6)(3);
                s_src   <= registers_in(6)(4);
                s_xs    <= s_xsr;
                case to_integer(s_xsr) is              -- Osc step, box (48 virtual px), read offset, gain, pre-pixel
                    when 4      => s_oxs <= to_unsigned(204, 9); c_bn <= to_unsigned(24, 7); c_brp <= to_unsigned(233, 8);
                                   c_cm <= to_unsigned(11340, 14); s_dxm <= to_unsigned(1444, 11);
                                   c_x0s <= to_unsigned(1440, 11);
                    when 3      => s_oxs <= to_unsigned(153, 9); c_bn <= to_unsigned(32, 7); c_brp <= to_unsigned(225, 8);
                                   c_cm <= to_unsigned(8505, 14); s_dxm <= to_unsigned(1923, 11);
                                   c_x0s <= to_unsigned(1920, 11);
                    when others => s_oxs <= to_unsigned(102, 9); c_bn <= to_unsigned(48, 7); c_brp <= to_unsigned(209, 8);
                                   c_cm <= to_unsigned(5670, 14); s_dxm <= to_unsigned(1922, 11);
                                   c_x0s <= to_unsigned(1920, 11);
                end case;
                -- the vertical IIR's shift: about 32 .. 48 virtual lines in every mode
                if s_ys >= 960 then c_iir <= to_unsigned(3, 3);
                elsif s_ys >= 480 then c_iir <= to_unsigned(4, 3);
                else c_iir <= to_unsigned(5, 3); end if;
                c_ytop <= to_unsigned(138240, 18) - resize(shift_right(s_ys, 1), 18);
                c_ym1b <= to_unsigned(138240, 18) + resize(shift_right(s_ys, 1), 18);
                c_yini <= to_unsigned(138176, 18) + resize(shift_right(s_ys, 1), 18);
            end if;
            g_wm1 <= s_w - 1;
            case to_integer(unsigned(s_tid)) is                     -- the Osc's line step, ys * 121 / 256
                when 0          => s_oys <= to_unsigned(537, 10);
                when 4          => s_oys <= to_unsigned(272, 10);
                when 8          => s_oys <= to_unsigned(453, 10);
                when 12         => s_oys <= to_unsigned(226, 10);
                when 5 | 6 | 14 => s_oys <= to_unsigned(181, 10);
                when 1 | 2 | 10 => s_oys <= to_unsigned(242, 10);
                when others     => s_oys <= to_unsigned(121, 10);
            end case;

            -- [B] shared hold + glide, six clocks per channel (X, Y, Period, Size, Camera, P12, Drift):
            --   hold: the knob is re-read only when it has moved more than one count (pot jitter)
            --   glide On: 1/16 of the gap per field (Drift's speed 1/8), never slower than one count, landing
            --   exactly.  Glide Off: the accumulator takes the held value of THIS field start (no easing, no lag)
            if s_zgo = '1' then
                z_gp <= "000"; z_gc <= "000"; z_grun <= '1';
            elsif z_grun = '1' then
                z_gp <= z_gp + 1;
                case to_integer(z_gp) is
                    when 0 =>
                        case to_integer(z_gc) is
                            when 0      => s_gm <= s_ax; s_gh <= s_hx; s_gr <= unsigned(registers_in(0));
                            when 1      => s_gm <= s_ay; s_gh <= s_hy; s_gr <= unsigned(registers_in(1));
                            when 2      => s_gm <= s_ap; s_gh <= s_hp; s_gr <= unsigned(registers_in(2));
                            when 3      => s_gm <= s_as; s_gh <= s_hs; s_gr <= unsigned(registers_in(3));
                            when 4      => s_gm <= s_ac; s_gh <= s_hc; s_gr <= unsigned(registers_in(5));
                            when 5      => s_gm <= s_at; s_gh <= s_ht; s_gr <= unsigned(registers_in(7));
                            when others => s_gm <= s_av; s_gh <= s_hv; s_gr <= unsigned(registers_in(4));
                        end case;
                    when 1 =>
                        s_hd <= signed(resize(s_gr, 11)) - signed(resize(s_gh, 11));
                    when 2 =>
                        if s_hd > 1 or s_hd < -1 then s_gt <= s_gr; else s_gt <= s_gh; end if;
                    when 3 =>
                        s_gd <= signed(resize(s_gt & "000000", 17)) - signed(resize(s_gm, 17));
                        case to_integer(z_gc) is
                            when 0      => s_hx <= s_gt;
                            when 1      => s_hy <= s_gt;
                            when 2      => s_hp <= s_gt;
                            when 3      => s_hs <= s_gt;
                            when 4      => s_hc <= s_gt;
                            when 5      => s_ht <= s_gt;
                            when others => s_hv <= s_gt;
                        end case;
                    when 4 =>
                        if s_glide = '0' or (s_gd <= 64 and s_gd >= -64) then
                            null;                                          -- the whole gap
                        elsif z_gc = 6 then                                -- Drift: 1/8
                            if s_gd < 512 and s_gd > -512 then
                                if s_gd(16) = '1' then s_gd <= to_signed(-64, 17); else s_gd <= to_signed(64, 17); end if;
                            else
                                s_gd <= shift_right(s_gd, 3);
                            end if;
                        elsif s_gd < 1024 and s_gd > -1024 then
                            if s_gd(16) = '1' then s_gd <= to_signed(-64, 17); else s_gd <= to_signed(64, 17); end if;
                        else
                            s_gd <= shift_right(s_gd, 4);
                        end if;
                    when others =>
                        v_st := signed(resize(s_gm, 17)) + s_gd;
                        case to_integer(z_gc) is
                            when 0      => s_ax <= unsigned(v_st(15 downto 0));
                            when 1      => s_ay <= unsigned(v_st(15 downto 0));
                            when 2      => s_ap <= unsigned(v_st(15 downto 0));
                            when 3      => s_as <= unsigned(v_st(15 downto 0));
                            when 4      => s_ac <= unsigned(v_st(15 downto 0));
                            when 5      => s_at <= unsigned(v_st(15 downto 0));
                            when others => s_av <= unsigned(v_st(15 downto 0));
                        end case;
                        z_gp <= "000";
                        if z_gc = 6 then z_grun <= '0'; end if;
                        z_gc <= z_gc + 1;
                end case;
            end if;

            -- [C] the Drift decode (Hypnos): |v| < 24 still; else 2^-11 .. 2^-3.2 cycle per field, exponential,
            -- the mantissa from the ROM (zc 50 .. 56, after the glides, before the sequencer)
            if s_zone = '1' then
                case to_integer(s_zc) is
                    when 50 =>
                        v_11 := signed('0' & s_av(15 downto 6)) - to_signed(512, 11);
                        v_11n := -v_11;
                        z_vneg <= v_11(10);
                        if v_11(10) = '1' then z_va <= unsigned(v_11n(9 downto 0)); else z_va <= unsigned(v_11(9 downto 0)); end if;
                    when 51 =>
                        if z_va < 24 then z_vzero <= '1'; z_u <= (others => '0');
                        else z_vzero <= '0'; z_u <= z_va - 24; end if;
                    when 52 =>
                        z_ls <= z_u + shift_right(z_u, 5);
                    when 56 =>
                        if z_vzero = '1' then s_spd <= (others => '0');
                        else s_spd <= resize(r_exf(15 downto 7), 20); end if;
                        s_ssh <= resize(z_ls(9 downto 6), 4) + 1;
                    when others => null;
                end case;
            end if;
            if s_ssh /= 0 then                                    -- the speed: mantissa << (octave + 1)
                s_spd <= shift_left(s_spd, 1);
                s_ssh <= s_ssh - 1;
            end if;

            -- [A] sync delay, generated-avid and start-pulse shift registers (field_n is tied high by the
            -- core on every input, so it only gets a register)
            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_gav_sr(i) <= s_gav_sr(i - 1);
            end loop;
            s_field_q <= data_in.field_n;
            s_st <= g_start & s_st(0 to 28);
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- [A] Generated avid (parity-locked start 3/4 clocks after the source's
    -- avid rise, field-latched width)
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
    -- [C] THE ENGINE.  At zone clock 64 of every field it runs the field
    -- program (microcode steps 0 .. 37), then the line program (38 .. 45) twice
    -- (lines -1 and 0); at every line start it runs the line program once (the
    -- next line).  A step: select (8 clocks: the microword, three register-file
    -- reads, a ROM read, the operands' magnitudes and signs), 16 shift-add
    -- iterations (acc = |A| |B|), a serial right shift, an optional normalise,
    -- store: res = C +- acc, into the register file and the named fabric copy.
    ---------------------------------------------------------------------------
    p_rfram : process(clk)
    begin
        if rising_edge(clk) then
            rf_q <= rf_ram(to_integer(rf_ra));
            if rf_we = '1' then rf_ram(to_integer(rf_wa)) <= rf_wd; end if;
        end if;
    end process p_rfram;
    -- the store: res = C +- P, written in the store clock
    rf_we <= '1' when u_st = "101" else '0';
    rf_wa <= unsigned(u_w(5 downto 0));
    rf_wd <= std_logic_vector(f_addsub(m_C, to_unsigned(4095, 32), m_sa xor m_sb xor m_neg))
             when u_w(57) = '1' and m_acc(39 downto 12) /= 0 else
             std_logic_vector(f_addsub(m_C, m_acc(31 downto 0), m_sa xor m_sb xor m_neg));

    p_ucpu : process(clk)
        variable v_i   : unsigned(9 downto 0);
        variable v_e   : unsigned(7 downto 0);
        variable v_a   : signed(24 downto 0);
        variable v_b   : signed(16 downto 0);
        variable v_41  : unsigned(40 downto 0);
        variable v_P   : unsigned(31 downto 0);
        variable v_res : unsigned(31 downto 0);
        variable v_ng  : std_logic;
        variable v_d   : integer range 0 to 63;
        variable v_o   : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            rf_f <= rf_q;
            if s_st(0) = '1' then cur_Q <= n_Q; end if;
            -- the drift's EXP read for the decode (zc 53), before the engine starts
            if s_zone = '1' and s_zc = 53 then r_ex_a <= z_ls(5 downto 0) & "00"; end if;

            if s_zone = '1' and s_zc = 64 then                          -- every field: restart
                u_pc <= (others => '0'); u_lcnt <= "10"; u_st <= "001"; u_cnt <= (others => '0');
            else
                case to_integer(u_st) is
                    when 0 =>                                               -- idle: wait for a line start
                        if s_st(0) = '1' then
                            u_pc <= to_unsigned(C_LINE_START, 6); u_lcnt <= "01"; u_st <= "001"; u_cnt <= (others => '0');
                        end if;
                    when 1 =>                                               -- select
                        u_cnt <= u_cnt + 1;
                        case to_integer(u_cnt) is
                            when 0 => uc_a <= u_pc & '0';
                            when 1 => uc_a <= u_pc & '1';
                            when 2 => null;
                            when 3 => u_w(31 downto 0) <= uc_f;
                            when 4 =>
                                u_w(63 downto 32) <= uc_f;
                            when 5 =>
                                rf_ra <= unsigned(u_w(12 downto 7));
                                case to_integer(unsigned(u_w(60 downto 58))) is
                                    when 1 => v_e := (not q_octP(7 downto 0)) + 1; r_ex_a <= v_e;
                                    when 2 => r_ex_a <= q_octR(7 downto 0);
                                    when 3 => v_e := (not q_octR(7 downto 0)) + 1; r_ex_a <= v_e;
                                    when 4 => if q_th(8) = '0' then r_sn_a <= q_th(7 downto 0); else r_sn_a <= not q_th(7 downto 0); end if;
                                    when 5 =>
                                        v_i := q_th + 256;
                                        if v_i(8) = '0' then r_sn_a <= v_i(7 downto 0); else r_sn_a <= not v_i(7 downto 0); end if;
                                    when others => null;
                                end case;
                            when 6 => rf_ra <= unsigned(u_w(20 downto 15));
                            when 7 => rf_ra <= unsigned(u_w(43 downto 38));
                            when 8 =>                                       -- A (RF[a] arrives now) or external
                                if u_w(6) = '0' then
                                    u_av <= resize(signed(rf_f), 25);
                                else
                                    case to_integer(unsigned(u_w(10 downto 7))) is
                                        when 0      => v_a := signed(resize(s_ap, 25));
                                        when 1      => v_a := signed(resize(s_as, 25));
                                        when 2      => v_a := signed(resize(s_at, 25));
                                        when 3      => v_a := resize(signed(s_ax xor x"8000"), 25);
                                        when 4      => v_a := resize(signed(s_ay xor x"8000"), 25);
                                        when 5      => v_a := signed(resize(s_ac, 25));
                                        when 6      => v_a := signed(resize(s_spd, 25));
                                        when 7      => v_a := signed(resize(r_exf, 25));
                                        when 8      => v_a := signed(resize(r_snf(14 downto 0), 25));
                                        when 9      => v_a := signed(resize(s_ys, 25));
                                        when 10     => v_a := signed(resize(s_xs, 25));
                                        when 11     => v_a := signed(resize(c_x0s, 25));
                                        when 12     => v_a := signed(resize(c_ytop, 25));
                                        when 13     => v_a := signed(resize(c_ym1b, 25));
                                        when others => v_a := signed(resize(c_yini, 25));
                                    end case;
                                    u_av <= v_a;
                                end if;
                            when 9 =>                                       -- B (RF[b] arrives now); |A|
                                case to_integer(unsigned(u_w(14 downto 13))) is
                                    when 0 => v_b := signed('0' & u_w(36 downto 21));
                                    when 1 => v_b := resize(signed(rf_f), 17);
                                    when others =>
                                        case to_integer(unsigned(u_w(17 downto 15))) is
                                            when 0      => v_b := signed(resize(s_xs, 17));
                                            when 1      => v_b := signed(resize(s_ys, 17));
                                            when 2      => v_b := signed(resize(c_x0s, 17));
                                            when 3      => v_b := signed(resize(c_cm, 17));
                                            when 4      => v_b := signed(resize(shift_left(resize(s_xs, 5), 1), 17));
                                            when 5      => if s_with = '1' then v_b := to_signed(12275, 17); else v_b := to_signed(28932, 17); end if;
                                            when others => if s_with = '1' then v_b := to_signed(30381, 17); else v_b := to_signed(15384, 17); end if;
                                        end case;
                                end case;
                                u_bv <= v_b;
                                m_sa <= u_av(24);
                                if u_av(24) = '1' then v_a := -u_av; else v_a := u_av; end if;
                                m_A <= unsigned(v_a(23 downto 0));
                            when others =>                                  -- 10: C (RF[c] arrives now), |B|, shift, sign; go
                                m_sb <= u_bv(16);
                                if u_bv(16) = '1' then v_b := -u_bv; else v_b := u_bv; end if;
                                if u_w(55) = '1' and z_vzero = '1' then m_B <= (others => '0');
                                else m_B <= unsigned(v_b(15 downto 0)); end if;
                                if u_w(37) = '1' then m_C <= unsigned(rf_f); else m_C <= (others => '0'); end if;
                                case to_integer(unsigned(u_w(50 downto 49))) is
                                    when 1      => m_sh <= unsigned(u_w(48 downto 44)) + resize(q_shP, 5);
                                    when 2      => m_sh <= unsigned(u_w(48 downto 44)) + resize(q_shR, 5);
                                    when 3      => m_sh <= unsigned(u_w(48 downto 44)) + resize(q_jn, 5);
                                    when others => m_sh <= unsigned(u_w(48 downto 44));
                                end case;
                                case to_integer(unsigned(u_w(54 downto 51))) is
                                    when 0      => v_ng := '0';
                                    when 1      => v_ng := '1';
                                    when 2      => v_ng := not q_th(9);
                                    when 3      => v_ng := q_th(9);
                                    when 4      => v_ng := q_th(9);
                                    when 5      => v_ng := not q_th(9);
                                    when 6      => v_ng := s_with;
                                    when 7      => v_ng := not s_with;
                                    when 8      => v_ng := z_vneg;
                                    when others => v_ng := not z_vneg;
                                end case;
                                m_neg <= v_ng;
                                m_acc <= (others => '0');
                                u_cnt <= to_unsigned(15, 5);
                                u_st <= "010";
                        end case;
                    when 2 =>                                               -- 16 shift-add iterations
                        if m_B(0) = '1' then v_41 := ('0' & m_acc) + ('0' & m_A & x"0000");
                        else v_41 := '0' & m_acc; end if;
                        m_acc <= v_41(40 downto 1);
                        m_B <= '0' & m_B(15 downto 1);
                        if u_cnt = 0 then u_st <= "011"; else u_cnt <= u_cnt - 1; end if;
                    when 3 =>                                               -- serial right shift
                        if m_sh /= 0 then
                            m_acc <= '0' & m_acc(39 downto 1);
                            m_sh <= m_sh - 1;
                        elsif u_w(56) = '1' then
                            n_k <= (others => '0'); u_st <= "100";
                        else
                            u_st <= "101";
                        end if;
                    when 4 =>                                               -- normalise to bit 29
                        if m_acc(29) = '0' and n_k /= 31 then
                            m_acc <= m_acc(38 downto 0) & '0'; n_k <= n_k + 1;
                        else
                            u_st <= "101";
                        end if;
                    when 5 =>                                               -- store
                        if u_w(57) = '1' and m_acc(39 downto 12) /= 0 then v_P := to_unsigned(4095, 32);
                        else v_P := m_acc(31 downto 0); end if;
                        v_res := unsigned(rf_wd);
                        v_d := to_integer(unsigned(u_w(5 downto 0)));
                        case v_d is
                            when C_D_OP =>
                                q_octP <= v_res(9 downto 0);
                                v_o := resize(v_res(9 downto 0), 11) + 255;
                                q_shP <= v_o(10 downto 8);
                            when C_D_OR =>
                                q_octR <= v_res(9 downto 0);
                                v_o := resize(v_res(9 downto 0), 11) + 255;
                                q_shR <= v_o(9 downto 8);
                                q_jn <= 2 - v_res(9 downto 8);
                            when C_D_TH =>
                                q_th <= v_res(9 downto 0);
                                v_i := v_res(9 downto 0) + 256;
                                c_sgc <= v_i(9);
                            when C_D_GDX  => c_gdx <= v_res(23 downto 0);
                            when C_D_GAIN => c_gain <= v_res(7 downto 0);
                            when C_D_DA   => s_dA <= v_res(19 downto 0);
                            when C_D_MX   =>
                                c_Mx <= m_acc(29 downto 20);
                                c_base <= resize(q_shR, 5) + n_k + 12;
                            when C_D_DU   => c_dU <= v_res(28 downto 0);
                            when C_D_NN   =>                          -- the limb ramp: st2 = 26 - k (+1)
                                v_o := resize(to_unsigned(26, 5) - n_k, 11);
                                if m_acc(28) = '1' then v_o := v_o + 1; end if;
                                c_st2 <= v_o(3 downto 0);
                            when C_D_S0   => c_S0 <= v_res(25 downto 0);
                            when C_D_D0   => c_D0 <= v_res(17 downto 0);
                            when C_D_K64  => c_K64 <= v_P(11 downto 0);
                            when C_D_NQ   => n_Q <= signed(v_res(26 downto 0));
                            when C_D_NU   => n_U0 <= v_res(28 downto 0);
                            when C_D_NG   => n_G0 <= v_res(23 downto 0);
                            when others   => null;
                        end case;
                        u_st <= "001"; u_cnt <= (others => '0');
                        if u_pc = C_FIELD_END then
                            u_pc <= to_unsigned(C_LINE_START, 6);
                        elsif u_pc = C_LINE_END then
                            if u_lcnt = 2 then u_lcnt <= "01"; u_pc <= to_unsigned(C_LINE_START, 6);
                            else u_st <= "000"; end if;
                        else
                            u_pc <= u_pc + 1;
                        end if;
                    when others => u_st <= "000";
                end case;
            end if;
        end if;
    end process p_ucpu;

    ---------------------------------------------------------------------------
    -- [C] BEAM DDAs: x'^2 by second differences (pixel 0 at stage 3), the plane
    -- height U (pixel 0 at stage 16), the ground phase G (pixel 0 at stage 27).
    ---------------------------------------------------------------------------
    p_dda : process(clk)
        variable v_d2 : signed(17 downto 0);
    begin
        if rising_edge(clk) then
            v_d2 := signed(resize(shift_left(resize(s_xs * s_xs, 6), 1), 18));
            if s_st(1) = '1' then
                b_S <= c_S0; b_D <= signed(c_D0);
            else
                b_S <= unsigned(signed(b_S) + resize(b_D, 26));
                b_D <= b_D + v_d2;
            end if;
            if s_st(14) = '1' then b_U <= n_U0; else b_U <= b_U + c_dU; end if;
            if s_st(25) = '1' then b_G <= n_G0; else b_G <= b_G + c_gdx; end if;
        end if;
    end process p_dda;

    ---------------------------------------------------------------------------
    -- [D] SOURCE FIELD: luma (or the Osc lattice) x camera gain -> box over 48
    -- virtual px, edge-replicated and reloaded at every line start -> vertical
    -- one-pole IIR in the line store (half horizontal resolution; the first
    -- line of a field loads it).  c0 is a phase in cycles (Q4.12).
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l6  : unsigned(5 downto 0);
        variable v_s   : unsigned(7 downto 0);
        variable v_pr  : unsigned(13 downto 0);
        variable v_tap : unsigned(13 downto 0);
        variable v_nf  : unsigned(18 downto 0);
        variable v_d   : signed(16 downto 0);
        variable v_dd  : signed(16 downto 0);
        variable v_n   : signed(16 downto 0);
        variable v_m   : unsigned(16 downto 0);
    begin
        if rising_edge(clk) then
            -- oscillator: 2-D triangle lattice, 640 x 540 virtual px, drifting
            if data_in.avid = '1' then
                s_ox <= s_ox + s_oxs;
            elsif s_avq = '1' then
                s_ox <= shift_left(resize(s_ot, 16), 7);
                s_oy <= s_oy + s_oys;
            end if;
            if s_zone = '1' and data_in.avid = '0' then   -- both phases restart from this field's drift
                s_ox <= shift_left(resize(s_ot, 16), 7);
                s_oy <= shift_left(resize(s_ot, 16), 6) + shift_left(resize(s_ot, 16), 5);
            end if;
            if s_zgo = '1' then s_ot <= s_ot + 1; end if;
            v_s := resize(f_tri7(s_ox(15 downto 8)), 8) + resize(f_tri7(s_oy(15 downto 8)), 8);
            s_osum <= v_s - shift_right(v_s, 3);

            -- 1: the source sample: (luma >> 4) - 4, or the lattice >> 2 (6 bits)
            v_l6 := unsigned(data_in.y(9 downto 4));
            if s_src = '1' then s_sl <= s_osum(7 downto 2);
            elsif v_l6 > 4 then s_sl <= v_l6 - 4;
            else s_sl <= (others => '0'); end if;
            s_avd <= data_in.avid & s_avd(1 to 4);
            if s_avd(1) = '1' then s_col <= s_col + 1; else s_col <= (others => '0'); end if;

            -- 2: x camera gain (the one multiplier of the source path); the lattice goes in at half
            v_pr := s_sl * c_gain;
            if s_src = '1' then s_p <= resize(v_pr(13 downto 1), 14); else s_p <= v_pr(13 downto 0); end if;
            s_pcol <= s_col;

            -- 3: box: sum of the last N samples; the samples before the line start count as the first one
            if s_avd(2) = '1' then bx_wp <= bx_wp + 1; bx_rp <= bx_rp + 1;
            else bx_wp <= (others => '0'); bx_rp <= c_brp; end if;
            if s_bcnt /= c_bn then v_tap := s_pfirst; else v_tap := bx_q(13 downto 0); end if;
            case to_integer(s_xs) is
                when 4      => v_nf := shift_left(resize(s_p, 19), 4) + shift_left(resize(s_p, 19), 3);   -- 24
                when 3      => v_nf := shift_left(resize(s_p, 19), 5);                                    -- 32
                when others => v_nf := shift_left(resize(s_p, 19), 5) + shift_left(resize(s_p, 19), 4);   -- 48
            end case;
            if s_avd(2) = '1' and s_avd(3) = '0' then
                s_pfirst <= s_p;
                s_bsum <= v_nf;
                s_bcnt <= to_unsigned(1, 7);
            elsif s_avd(2) = '1' then
                s_bsum <= s_bsum + s_p - v_tap;
                if s_bcnt /= c_bn then s_bcnt <= s_bcnt + 1; end if;
            end if;
            s_bcol <= s_pcol;

            -- 4: fabric copies; 5: vertical IIR on the odd columns, q += (box - q) >> k (the first line: q = box)
            s_eb <= s_bsum(18 downto 3); s_eq <= lb_q1;
            s_ev <= s_avd(3) and s_bcol(0); s_ecol <= s_bcol;
            if s_zone = '1' then s_fl <= '1';
            elsif s_avd(5) = '1' and s_avd(4) = '0' then s_fl <= '0'; end if;
            v_d := signed(resize(s_eb, 17)) - signed(resize(s_eq, 17));
            case to_integer(c_iir) is
                when 3      => v_dd := shift_right(v_d, 3);
                when 4      => v_dd := shift_right(v_d, 4);
                when others => v_dd := shift_right(v_d, 5);
            end case;
            v_n := signed(resize(s_eq, 17)) + v_dd;
            if s_fl = '1' then
                lb_wd <= s_eb; lb_dd <= (others => '0');
            else
                lb_wd <= unsigned(v_n(15 downto 0)); lb_dd <= v_dd(13 downto 0);
            end if;
            lb_we <= s_ev; lb_wa <= s_ecol(10 downto 1);

            -- the pixel path's taps: the last two columns written; interpolated on the clock after a write
            if lb_we = '1' then
                h_cur <= lb_wd; h_prev <= h_cur; h_dy <= lb_dd; h_ph <= '1';
            else
                h_ph <= '0';
            end if;
            v_m := resize(h_cur, 17) + resize(h_prev, 17);
            if h_ph = '1' then s8_q <= v_m(16 downto 1); else s8_q <= h_cur; end if;
            s8_dy <= h_dy;
            s9_D  <= s8_q;
            s9_Dy <= s8_dy;
        end if;
    end process p_src;



    ---------------------------------------------------------------------------
    -- [E] BALL GEOMETRY (stages 4 .. 16)
    --   4   t = Q - x'^2          5   inside = t > 0; the square root's argument (t, 24 bits)
    --   6,7 normalise (leading one) | the limb: t >> st (saturating), x Kl -> lc 0 .. 16
    --   8   sqrt ROM address (parity, 9 bits), interpolation fraction, E2 = e >> 1
    --   9   ROM out, the step from the fabric table   10 fabric copy, fraction x step
    --   11  Sm = 1 + ROM + interpolation (Q1.12); the shift base - E2
    --   12 .. 14  Mx x Sm (three partial products, two sums)
    --   15, 16    >> (base - E2) by 16 / 8, then 4 / 2 / 1 -> u_z (Q1.16)
    ---------------------------------------------------------------------------
    p_geo : process(clk)
        variable v_v  : unsigned(23 downto 0);
        variable v_c  : unsigned(4 downto 0);
        variable v_e  : unsigned(4 downto 0);
        variable v_q  : unsigned(4 downto 0);
        variable v_sat : std_logic;
        variable v_st : integer range 0 to 15;
        variable v_lp : unsigned(11 downto 0);
        variable v_sm : unsigned(16 downto 0);
        variable v_P  : unsigned(21 downto 0);
    begin
        if rising_edge(clk) then
            -- 4
            p4_t <= cur_Q - signed(resize(b_S, 27));
            -- 5
            if p4_t > 0 then p_cls(5) <= '1'; else p_cls(5) <= '0'; end if;
            p5_v <= unsigned(p4_t(23 downto 0));
            for k in 6 to 29 loop p_cls(k) <= p_cls(k - 1); end loop;
            -- 6: normalise by 16 and 8 | the limb: t >> st, saturating at 63
            v_v := p5_v; v_c := "00010";                         -- 24 bits: e = 23 - (shifts)
            if v_v(23 downto 8) = 0 then v_v := v_v(7 downto 0) & x"0000"; v_c := v_c + 16; end if;
            if v_v(23 downto 16) = 0 then v_v := v_v(15 downto 0) & x"00"; v_c := v_c + 8; end if;
            p6_v <= v_v; p6_c <= v_c;
            v_st := to_integer(c_st2);
            v_sat := '0';
            for b in 11 to 23 loop
                if b >= v_st + 5 and p5_v(b) = '1' then v_sat := '1'; end if;
            end loop;
            case v_st is
                when 6      => v_q := p5_v(10 downto 6);
                when 7      => v_q := p5_v(11 downto 7);
                when 8      => v_q := p5_v(12 downto 8);
                when 9      => v_q := p5_v(13 downto 9);
                when 10     => v_q := p5_v(14 downto 10);
                when others => v_q := p5_v(15 downto 11);
            end case;
            if v_sat = '1' or v_q(4) = '1' then p6_tq <= to_unsigned(16, 5); else p6_tq <= v_q; end if;
            -- 7: normalise by 4, 2, 1 -> e = 25 - c | lc = min(16, (tq Kl) >> 4)
            v_v := p6_v; v_c := p6_c;
            if v_v(23 downto 20) = 0 then v_v := v_v(19 downto 0) & x"0"; v_c := v_c + 4; end if;
            if v_v(23 downto 22) = 0 then v_v := v_v(21 downto 0) & "00"; v_c := v_c + 2; end if;
            if v_v(23) = '0' then v_v := v_v(22 downto 0) & '0'; v_c := v_c + 1; end if;
            p7_vn <= v_v(22 downto 8); p7_c <= v_c;
            if p_cls(6) = '0' then p7_lc <= (others => '0'); else p7_lc <= p6_tq; end if;
            -- 8: e = 25 - c; the ROM address (parity, 9 mantissa bits), the fraction, E2
            v_e := to_unsigned(25, 5) - p7_c;
            p8_a <= v_e(0) & p7_vn(14 downto 6);
            p8_f <= p7_vn(5 downto 3);
            p8_e2 <= resize(v_e(4 downto 1), 4);
            -- 9: (ROM out in p_rom) the step
            p9_sl <= f_sqsl(p8_a(9 downto 5));
            p9_f <= p8_f; p9_e2 <= p8_e2;
            -- 10
            p10_sq <= p9_sq;
            p10_pi <= p9_f * p9_sl;
            p10_e2 <= p9_e2;
            -- 11: Sm (Q1.12, 13 bits) and the shift
            v_sm := to_unsigned(65536, 17) + resize(p10_sq, 17) + resize(p10_pi(7 downto 1), 17);
            p11_sm <= v_sm(16 downto 5);
            p11_sh <= c_base - resize(p10_e2, 5);
            -- 12: Mx x Sm in three partial products (10 x 4 each)
            p12_pp0 <= c_Mx * p11_sm(3 downto 0);
            p12_pp1 <= c_Mx * p11_sm(7 downto 4);
            p12_pp2 <= c_Mx * p11_sm(11 downto 8);
            p12_sh <= p11_sh;
            -- 13
            p13_q <= resize(p12_pp0, 18) + shift_left(resize(p12_pp1, 18), 4);
            p13_pp2 <= p12_pp2; p13_sh <= p12_sh;
            -- 14
            p14_P <= resize(p13_q, 22) + shift_left(resize(p13_pp2, 22), 8);
            p14_sh <= p13_sh;
            -- 15: >> 16, >> 8
            v_P := p14_P;
            if p14_sh(4) = '1' then v_P := x"0000" & v_P(21 downto 16); end if;
            if p14_sh(3) = '1' then v_P := x"00" & v_P(21 downto 8); end if;
            p15_P <= v_P; p15_sh <= p14_sh;
            -- 16: >> 4, 2, 1
            v_P := p15_P;
            if p15_sh(2) = '1' then v_P := x"0" & v_P(21 downto 4); end if;
            if p15_sh(1) = '1' then v_P := "00" & v_P(21 downto 2); end if;
            if p15_sh(0) = '1' then v_P := '0' & v_P(21 downto 1); end if;
            p16_Y <= v_P(16 downto 0);
        end if;
    end process p_geo;

    ---------------------------------------------------------------------------
    -- [E] BALL PHASE (stages 17 .. 27)
    --   17  u = U (the plane height DDA, Q2.16) +- u_z (inside)
    --   18  |u| clamped, sign; the F ROM address (|u| >> 7), the fraction
    --   19  ROM out   20  fabric copies   21, 22  the interpolation (two partial products, one sum)
    --   23  F = (T + S fr / 128) >> 4 (Q0.12)   24 .. 26  K x F (three partial products, two sums) >> 6
    --   27  drift +- K F (Q4.12, mod 16 cycles)
    ---------------------------------------------------------------------------
    p_phase : process(clk)
        variable v_uu : signed(18 downto 0);
        variable v_u  : signed(19 downto 0);
        variable v_z  : signed(19 downto 0);
        variable v_au : unsigned(19 downto 0);
        variable v_F  : unsigned(15 downto 0);
        variable v_P  : unsigned(23 downto 0);
    begin
        if rising_edge(clk) then
            -- 17
            v_uu := signed(b_U(28 downto 10));
            if p_cls(16) = '1' then v_z := signed(resize(p16_Y, 20)); else v_z := (others => '0'); end if;
            p17_u <= signed(f_addsub(unsigned(resize(v_uu, 20)), unsigned(v_z), c_sgc));
            -- 18
            if p17_u(19) = '1' then v_au := unsigned(not p17_u); else v_au := unsigned(p17_u); end if;
            if v_au(19 downto 16) /= 0 then v_au := x"0FFFF"; end if;
            p18_a <= v_au(15 downto 7); p18_fr <= v_au(6 downto 2); p_su(18) <= p17_u(19);
            for k in 19 to 26 loop p_su(k) <= p_su(k - 1); end loop;
            -- 19 (ROM out in p_rom)
            p19_fr <= p18_fr;
            -- 20
            p20_ft <= p19_ft; p20_fs <= p19_fs; p20_fr <= p19_fr;
            -- 21
            p21_si <= p20_fs(8 downto 0) * p20_fr;
            p21_ft <= p20_ft;
            -- 22
            p22_F <= p21_ft + resize(p21_si(13 downto 5), 16);
            -- 23
            p23_F <= p22_F(15 downto 4);
            -- 24: K x F (12 x 12) in three partial products
            p24_pp0 <= c_K64 * p23_F(3 downto 0);
            p24_pp1 <= c_K64 * p23_F(7 downto 4);
            p24_pp2 <= c_K64 * p23_F(11 downto 8);
            -- 25
            p25_q <= resize(p24_pp0, 20) + shift_left(resize(p24_pp1, 20), 4);
            p25_pp2 <= p24_pp2;
            -- 26
            v_P := resize(p25_q, 24) + shift_left(resize(p25_pp2, 24), 8);
            p26_P <= v_P(23 downto 6);
            -- 27: drift +- K F (mod 16 cycles)
            p27_x <= f_addsub(resize(s_dA(19 downto 8), 16), p26_P(15 downto 0), p_su(26));
        end if;
    end process p_phase;

    ---------------------------------------------------------------------------
    -- [E] THE SHARED PHASE (28 ..): the ball's phase inside, the ground's
    -- outside (+ c0); the line store of it (read at 26, written at 29); the
    -- footprint from the horizontal difference and the line store, each used
    -- only across pixels of the same class (inside / outside), else the other
    -- one; the hard ground for the limb band; the AA unit (32 .. 38); the blend.
    ---------------------------------------------------------------------------
    p_psctl : process(clk)
    begin
        if rising_edge(clk) then
            if s_st(24) = '1' then ps_ra <= (others => '0'); else ps_ra <= ps_ra + 1; end if;
            ps_wa1 <= ps_ra; ps_wa2 <= ps_wa1; ps_wa <= ps_wa2;
            ps_f <= ps_q;
            ps_we <= s_gav_sr(26) or s_gav_sr(28);           -- the line, and 2 pixels past its end (the [1 2 1] tap)
            ps_wd <= p_cls(28) & p28_s(14 downto 4);
            if s_zone = '1' then s_f1p <= '1';
            elsif s_st(27) = '1' then s_f1 <= s_f1p; s_f1p <= '0'; end if;
        end if;
    end process p_psctl;

    p_fp : process(clk)
        variable v_d  : signed(15 downto 0);
        variable v_dv : unsigned(10 downto 0);
        variable v_h, v_v : unsigned(15 downto 0);
        variable v_s  : unsigned(16 downto 0);
        variable v_cw : unsigned(10 downto 0);
        variable v_w  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- 28
            if p_cls(27) = '1' then p28_s <= p27_x + s9_D; else p28_s <= b_G(23 downto 8) + s9_D; end if;
            p28_g <= b_G(23 downto 8) + s9_D;
            p28_D <= s9_D;
            -- 29: the stripe width: base + min(c0 >> 5, 768); the fade target (W + 64) >> 7
            p29_s <= p28_s;
            if p28_D(15 downto 5) > 768 then v_cw := to_unsigned(768, 11); else v_cw := p28_D(15 downto 5); end if;
            if s_fine = '1' then v_w := to_unsigned(341, 12) + resize(v_cw, 12);
            else v_w := to_unsigned(1024, 12) + resize(v_cw, 12); end if;
            p29_W <= v_w;
            stripe(p28_g, v_w, g29_d, g29_in);                    -- the hard ground for the limb band
            v_w := v_w + 64;
            p29_tg <= v_w(10 downto 7);
            v_d := signed(p28_s - p29_s);
            if v_d(15) = '1' then p29_hb <= unsigned(not v_d); else p29_hb <= unsigned(v_d); end if;
            if s_st(27) = '0' and p_cls(28) = p_cls(29) then p29_hok <= '1'; else p29_hok <= '0'; end if;
            v_dv := p28_s(14 downto 4) - ps_f(10 downto 0);
            if v_dv(10) = '1' then v_dv := (not v_dv) + 1; end if;
            p29_vb <= resize(v_dv, 16) sll 4;
            if ps_f(11) = p_cls(28) then p29_vok <= '1'; else p29_vok <= '0'; end if;
            -- 30
            if p29_hok = '1' then v_h := p29_hb; else v_h := p29_vb; end if;
            if p29_vok = '1' and s_f1 = '0' then v_v := p29_vb; else v_v := v_h; end if;
            if v_v > v_h then p30_mx <= v_v; p30_mn <= v_h; else p30_mx <= v_h; p30_mn <= v_v; end if;
            p30_s <= p29_s; p30_W <= p29_W; p30_tg <= p29_tg;
            p_cg(30) <= g29_in and not s_black;
            for k in 31 to 38 loop p_cg(k) <= p_cg(k - 1); end loop;
            -- 31
            stripe(p30_s, p30_W, ab_d0, ab_in0);
            ab_tg0 <= p30_tg;
            v_s := resize(p30_mx, 17) + resize(shift_right(p30_mn, 1), 17);
            if v_s(16) = '1' then ab_fp <= (others => '1'); else ab_fp <= v_s(15 downto 0); end if;
        end if;
    end process p_fp;

    -- the AA unit (stages 32 .. 38)
    p_aa : process(clk)
    begin
        if rising_edge(clk) then
            aa_step(ab, ab_fp, ab_d0, ab_in0, ab_tg0);
        end if;
    end process p_aa;

    ---------------------------------------------------------------------------
    -- [E] BLEND (39 .. 41): inside, the AA'd ball over the hard ground by the
    -- limb coverage; outside, the AA'd ground (or black); luma 64 + o 876 / 16
    ---------------------------------------------------------------------------
    p_blend : process(clk)
        variable v_cg : unsigned(4 downto 0);
        variable v_dl : signed(5 downto 0);
        variable v_pr : signed(11 downto 0);
        variable v_o  : signed(11 downto 0);
        variable v_y  : unsigned(14 downto 0);
    begin
        if rising_edge(clk) then
            -- the delay ring: write pointer runs free, read 28 behind (+ 2 clocks of registers) -> stage 38
            dl_wp <= dl_wp + 1;
            dl_rp <= dl_wp - 28;
            dl_f <= dl_q;
            -- 39: (cb - cg) x lc
            if p_cg(38) = '1' then v_cg := to_unsigned(16, 5); else v_cg := (others => '0'); end if;
            v_dl := signed(resize(ab(6).cov, 6)) - signed(resize(v_cg, 6));
            v_pr := v_dl * signed('0' & dl_f(4 downto 0));
            p39_pr <= v_pr; p39_cg <= v_cg; p39_cb <= ab(6).cov; p39_in <= dl_f(5);
            -- 40
            v_o := signed(resize(p39_cg, 12)) + shift_right(p39_pr, 4);
            if p39_in = '1' then p40_o <= unsigned(v_o(4 downto 0));
            elsif s_black = '1' then p40_o <= (others => '0');
            else p40_o <= p39_cb; end if;
            -- 41: o * 876 / 16 = ((o << 10) - (o << 7) - (o << 4) - (o << 2)) >> 4
            v_y := shift_left(resize(p40_o, 15), 10) - shift_left(resize(p40_o, 15), 7)
                   - shift_left(resize(p40_o, 15), 4) - shift_left(resize(p40_o, 15), 2);
            p41_y <= to_unsigned(64, 10) + resize(v_y(14 downto 4), 10);
            p42_y <= p41_y;
            p43_y <= p42_y;
        end if;
    end process p_blend;


    ---------------------------------------------------------------------------
    -- [F] OUTPUT CONDITIONING (42 .. 50): luma [1 2 1]/4, luma 13/16 toward
    -- black (white 776), blanking gate.  Chroma is 512 on every pixel.
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_dl : unsigned(9 downto 0);
        variable v_y  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            s_yd(1) <= p43_y;
            for i in 2 to 3 loop s_yd(i) <= s_yd(i - 1); end loop;
            s47_ya <= resize(s_yd(1), 12) + resize(s_yd(3), 12) + 2;
            s47_yb <= s_yd(2);
            v_y := s47_ya + shift_left(resize(s47_yb, 12), 1);
            s48_y <= v_y(11 downto 2);
            if s48_y > 64 then v_dl := s48_y - 64; else v_dl := (others => '0'); end if;
            s49_y <= s48_y - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            if s_gav_sr(C_LAT - 2) = '1' then
                s50_y <= s49_y;
            else
                s50_y <= to_unsigned(64, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s50_y);
    data_out.u       <= std_logic_vector(to_unsigned(512, 10));
    data_out.v       <= std_logic_vector(to_unsigned(512, 10));
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_q;
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture orb;
