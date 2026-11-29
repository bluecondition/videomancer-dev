-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Magnet v0.1.0 -- Patchbay: Nam June Paik's "Magnet TV" (1965) as a patch.
--
-- The patch:
--   V ramp -> stepper -> scan lines (a soft tube profile and a white core from the fraction of the displaced V)
--   H ramp -> colour-bar colourizer (SMPTE bars, or a smooth hue ramp)
--   both deflection ramps -> MAGNET field module: q = p + f(r) A R(phi) (p - m), f = h^2 / (r^2 + h^2), round a
--        pole that wanders on two slow LFOs; a 5.3 s LFO breathes the pole size (the pulse)
--   camera luma (8-px cells, slewed down and across) -> + V deflection (the subject bends the raster) and the
--        trace's beam current (bright = a wider, whiter trace)
--
--   K1  Lines      visible scan lines 30 .. 165
--   K2  Strength   field gain x0.35 .. x1 .. x2.8
--   K3  Wander     the pole's travel along its path, bipolar, square law, +-8 deadband (centre = held still)
--   K4  Twist      rotation of the displacement 0 .. 170 deg: a pinch -> a swirl -> nested loops
--   K5  Colour     bars across the screen 2.9 .. 29 (the colourizer's ramp frequency)
--   K6  Camera     camera / Osc strength (0 = the black-input picture)
--   S7  Content    Bars / Ramp           S8  Raster    Lines / Solid
--   S9  Scan       Upright / Sideways (H and V deflection exchanged: vertical lines, horizontal bars)
--   S10 Polarity   Attract / Repel       S11 Source    Video / Osc
--   P12 PULL       the magnet's distance from the glass: pole size 430 .. 129 px, gain 0.6 .. 9.6
--
-- Engine: vblank-zone sequencer (one 32-bit serial multiplier, 15 slots, shared knob glide); a grid engine that,
-- a line ahead, evaluates the displacement at every 16th pixel (r^2 by second differences, log2(r^2 / h^2) from
-- the leading one + a mantissa table, the falloff from a ROM, two products on a quarter-speed 21 x 16 multiplier)
-- into a two-bank line store; a pixel path that interpolates the grid over each 16-px cell, adds the camera, and
-- draws the trace and the bars.  Virtual 1080-line coordinates.  Generated avid; output conditioning (Y, U and V
-- through two [1 2 2 2 2 2 2 2 1]/16 boxes, luma 13/16) before the blanking gate.  Colours in the hardware
-- convention (u = Cr).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.magnet_pkg.all;
use work.all;

architecture magnet of program_top is
    constant C_LAT : integer := 24;   -- = processing_delay_clks
    constant ZE    : integer := 432;  -- zone clock: the grid engine's run for the first line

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
    -- the Osc lattice's line step: (ys x 121) >> 8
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
    -- bipolar knob: |k - 512| - 8 outside a +-8 deadband
    function f_bm(k : unsigned(9 downto 0)) return unsigned is
        variable v_s : signed(10 downto 0);
        variable v_m : unsigned(9 downto 0);
    begin
        v_s := signed(resize(k, 11)) - 512;
        if v_s > -9 and v_s < 9 then
            v_m := (others => '0');
        elsif v_s(10) = '1' then
            v_m := unsigned(not v_s(9 downto 0)) - 7;
        else
            v_m := unsigned(v_s(9 downto 0)) - 8;
        end if;
        return v_m(8 downto 0);
    end function;
    -- falloff ROM index of u (u = log2(r^2 / h^2) in 1/128 octaves): clamp to -1024 .. 1023
    function f_gidx(u : signed(12 downto 0)) return unsigned is
    begin
        if u > 1023 then return to_unsigned(2047, 11);
        elsif u < -1024 then return to_unsigned(0, 11);
        else return (not u(10)) & unsigned(u(9 downto 0)); end if;
    end function;
    -- sine fold: 11-bit angle -> quarter-wave ROM address
    function f_sadr(a : unsigned(10 downto 0)) return unsigned is
    begin
        if a(9) = '1' then return (not a(8 downto 0)) + 1; else return a(8 downto 0); end if;
    end function;

    -- ROMs (registered address and data)
    signal r_ga : unsigned(10 downto 0) := (others => '0');
    signal r_gq : unsigned(15 downto 0) := (others => '0');
    signal r_sa : unsigned(8 downto 0) := (others => '0');
    signal r_sq : unsigned(15 downto 0) := (others => '0');
    signal r_pa : unsigned(7 downto 0) := (others => '0');
    signal r_pq : std_logic_vector(31 downto 0) := (others => '0');

    attribute no_rw_check : boolean;

    -- grid line store (two banks of 128 points, one every 16 px: Dv 16 | Db 12 | alpha 4)
    type t_gb is array (0 to 255) of std_logic_vector(31 downto 0);
    signal gb : t_gb := (others => (others => '0'));
    attribute no_rw_check of gb : signal is true;
    signal r_ba : unsigned(7 downto 0) := (others => '0');
    signal r_bq : std_logic_vector(31 downto 0) := (others => '0');
    signal gb_we : std_logic := '0';
    signal gb_wa : unsigned(7 downto 0) := (others => '0');
    signal gb_wd : std_logic_vector(31 downto 0) := (others => '0');

    -- luma cell store: one 12-bit vertical-slew state per 8-pixel cell (read a cell ahead of the write)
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
    signal s_h1, s_h2 : unsigned(15 downto 0) := (others => '0');
    signal s_la, s_lbh : unsigned(12 downto 0) := (others => '0');
    signal s_camv  : unsigned(12 downto 0) := (others => '0');

    -- output filter stores (as the shell)
    type t_dl is array (0 to 15) of std_logic_vector(31 downto 0);
    signal da, db : t_dl := (others => (others => '0'));
    attribute no_rw_check of da : signal is true;
    attribute no_rw_check of db : signal is true;
    signal s_dp : unsigned(3 downto 0) := to_unsigned(0, 4);
    signal s_dr : unsigned(3 downto 0) := to_unsigned(10, 4);
    signal s_qa, s_qb, s_fa, s_fb : std_logic_vector(31 downto 0) := (others => '0');

    -- oscillator source (Source = Osc): 2-D triangle lattice, 640 x 540 virtual px, drifting
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');

    -- timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ysr  : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(12 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- knobs: glided (Q3), switches
    signal s_g1 : unsigned(12 downto 0) := to_unsigned(140 * 8, 13);
    signal s_g2 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g4 : unsigned(12 downto 0) := to_unsigned(760 * 8, 13);
    signal s_g5 : unsigned(12 downto 0) := to_unsigned(160 * 8, 13);
    signal s_g6 : unsigned(12 downto 0) := to_unsigned(1023 * 8, 13);
    signal s_gp : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_gm : unsigned(12 downto 0) := (others => '0');
    signal s_gd : signed(14 downto 0) := (others => '0');
    signal s_gr : unsigned(9 downto 0) := (others => '0');
    signal s_ramp, s_solid, s_side, s_rep, s_src : std_logic := '0';
    signal z_gp  : std_logic_vector(1 downto 0) := "00";
    signal z_gc  : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';

    -- zone sequencer: serial multiply acc = a x b (mod 2^32), slot / phase counters
    signal f_a   : unsigned(31 downto 0) := (others => '0');
    signal f_b   : unsigned(15 downto 0) := (others => '0');
    signal f_acc : unsigned(31 downto 0) := (others => '0');
    signal z_fa  : signed(24 downto 0) := (others => '0');
    signal z_fb  : unsigned(15 downto 0) := (others => '0');
    signal z_slot : unsigned(4 downto 0) := (others => '0');
    signal z_ph  : unsigned(4 downto 0) := (others => '0');
    signal z_seq : std_logic := '0';
    -- per-field values
    signal c_kn  : unsigned(15 downto 0) := to_unsigned(5881, 16);
    signal c_kb  : unsigned(12 downto 0) := to_unsigned(1092, 13);
    signal c_kl, c_kp : unsigned(15 downto 0) := (others => '0');
    signal z_st  : unsigned(11 downto 0) := to_unsigned(1024, 12);
    signal z_p2  : unsigned(19 downto 0) := (others => '0');
    signal z_s0  : unsigned(13 downto 0) := (others => '0');
    signal z_s1  : unsigned(15 downto 0) := (others => '0');
    signal z_pls : unsigned(10 downto 0) := to_unsigned(1024, 11);
    signal z_s2  : signed(16 downto 0) := (others => '0');
    signal c_hq  : unsigned(12 downto 0) := to_unsigned(4813, 13);
    signal z_phi : unsigned(9 downto 0) := (others => '0');
    signal z_ptri : unsigned(7 downto 0) := (others => '0');
    signal z_sph, z_cph : signed(10 downto 0) := (others => '0');
    signal z_can : signed(18 downto 0) := (others => '0');
    signal z_cab : signed(16 downto 0) := (others => '0');
    signal c_pnx, c_pny : signed(18 downto 0) := (others => '0');
    signal c_pbx, c_pby : signed(16 downto 0) := (others => '0');
    signal z_pl  : unsigned(14 downto 0) := (others => '0');
    signal z_ps  : signed(10 downto 0) := (others => '0');
    signal z_m3  : unsigned(8 downto 0) := (others => '0');
    signal z_n3  : std_logic := '0';
    signal z_v2  : unsigned(17 downto 0) := (others => '0');
    signal z_ph0 : unsigned(18 downto 0) := to_unsigned(50066, 19);
    signal z_ph1 : unsigned(18 downto 0) := to_unsigned(158544, 19);
    signal z_sx, z_sy : signed(10 downto 0) := (others => '0');
    signal c_mx, c_my : signed(12 downto 0) := (others => '0');
    signal c_xh0 : signed(12 downto 0) := to_signed(-1919, 13);
    signal c_dx  : signed(13 downto 0) := (others => '0');
    signal c_dq  : signed(19 downto 0) := (others => '0');
    signal c_ddn : signed(25 downto 0) := (others => '0');
    signal c_ddb : signed(23 downto 0) := (others => '0');
    signal c_ddq : unsigned(13 downto 0) := (others => '0');
    signal c_bb0 : unsigned(26 downto 0) := (others => '0');
    signal c_bbs : unsigned(17 downto 0) := (others => '0');
    signal c_cg  : unsigned(8 downto 0) := (others => '0');
    signal c_rst : unsigned(7 downto 0) := to_unsigned(74, 8);
    signal z_sc  : unsigned(17 downto 0) := (others => '0');
    signal c_scr : unsigned(11 downto 0) := (others => '0');
    signal z_rt  : unsigned(15 downto 0) := (others => '0');
    signal c_np  : unsigned(8 downto 0) := to_unsigned(121, 9);
    signal c_end : unsigned(11 downto 0) := to_unsigned(2000, 12);
    signal z_srq : std_logic := '0';
    signal z_sang : unsigned(10 downto 0) := (others => '0');
    signal e_zs  : signed(10 downto 0) := (others => '0');       -- the zone's sine result (+-1023)
    signal e_zf0, e_zf1 : std_logic_vector(1 downto 0) := "00";
    signal e_zrq0, e_zrq1 : std_logic := '0';

    -- grid engine multiplier: 21 x 16 signed, a quarter speed (one nibble of b a clock), a product per 4 clocks
    signal m_a  : signed(20 downto 0) := (others => '0');
    signal m_b  : signed(15 downto 0) := (others => '0');
    signal m_k, m_kd, m_kd2, m_kd3 : unsigned(1 downto 0) := "00";
    signal m_nb : signed(4 downto 0) := (others => '0');
    signal m_a2 : signed(20 downto 0) := (others => '0');
    signal m_pa : signed(23 downto 0) := (others => '0');
    signal m_pb : signed(23 downto 0) := (others => '0');
    signal m_pp : signed(25 downto 0) := (others => '0');
    signal m_acc : signed(36 downto 0) := (others => '0');

    -- grid engine
    signal e_c   : unsigned(11 downto 0) := (others => '0');
    signal e_run : std_logic := '0';
    signal e_wbank, d_bank : std_logic := '0';
    signal e_yv  : unsigned(19 downto 0) := (others => '0');
    signal e_yh  : signed(12 downto 0) := (others => '0');
    signal e_dy  : signed(13 downto 0) := (others => '0');
    signal e_t1  : signed(36 downto 0) := (others => '0');
    signal e_y2  : unsigned(24 downto 0) := (others => '0');
    signal e_lb, l_vb : unsigned(15 downto 0) := (others => '0');
    signal e_q   : unsigned(24 downto 0) := (others => '0');
    signal e_dq  : signed(19 downto 0) := (others => '0');
    signal e_un  : signed(30 downto 0) := (others => '0');
    signal e_ub  : signed(27 downto 0) := (others => '0');
    signal e_r2, e_sh : unsigned(24 downto 0) := (others => '0');
    signal e_sm  : std_logic := '0';
    signal e_e   : unsigned(4 downto 0) := (others => '0');
    signal e_j   : unsigned(4 downto 0) := (others => '0');
    signal e_fr  : unsigned(5 downto 0) := (others => '0');
    signal e_uo  : signed(14 downto 0) := (others => '0');
    signal e_ifr : unsigned(10 downto 0) := (others => '0');
    signal e_u   : signed(14 downto 0) := (others => '0');
    signal e_gz  : std_logic_vector(1 downto 0) := "00";
    signal e_f   : signed(15 downto 0) := (others => '0');
    signal e_dv  : unsigned(15 downto 0) := (others => '0');
    signal e_db0 : unsigned(11 downto 0) := (others => '0');
    signal e_ak  : unsigned(8 downto 0) := (others => '0');

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    -- pixel path
    signal s_gst : std_logic_vector(5 downto 0) := (others => '0');   -- s_gst(k) = g_start delayed k + 1
    signal b_px  : unsigned(10 downto 0) := (others => '0');
    signal p_j   : unsigned(15 downto 0) := (others => '0');            -- 4-bit j of stages 2 .. 5
    signal r_tag0, r_tag1 : std_logic_vector(1 downto 0) := "00";       -- 01 f0, 10 f1, 11 N2
    signal p_f0, p_f1, p_n2 : std_logic_vector(31 downto 0) := (others => '0');
    signal p_p0, p_p1 : std_logic_vector(31 downto 0) := (others => '0');
    signal p5_bv, p5_dv : unsigned(15 downto 0) := (others => '0');
    signal p5_bb, p5_db : unsigned(11 downto 0) := (others => '0');
    signal p6_av : unsigned(19 downto 0) := (others => '0');
    signal p6_ab : unsigned(15 downto 0) := (others => '0');
    signal p6_bb : unsigned(26 downto 0) := (others => '0');
    signal p7_v1, p7_v2 : unsigned(15 downto 0) := (others => '0');
    signal p7_b  : unsigned(11 downto 0) := (others => '0');
    signal p8_v  : unsigned(15 downto 0) := (others => '0');
    signal p8_b  : unsigned(11 downto 0) := (others => '0');
    signal p9_c  : unsigned(6 downto 0) := (others => '0');
    signal p10_bo, p10_co : unsigned(6 downto 0) := (others => '0');
    signal p11_bo, p11_co : unsigned(6 downto 0) := (others => '0');
    signal p9_b, p10_b, p11_b : unsigned(7 downto 0) := (others => '0');
    signal p12_bo, p12_co : unsigned(6 downto 0) := (others => '0');
    signal p13_bo, p13_co : unsigned(6 downto 0) := (others => '0');
    signal p14_w1 : unsigned(6 downto 0) := (others => '0');
    signal p14_w2 : unsigned(5 downto 0) := (others => '0');
    signal p14_dy, p14_du, p14_dv : signed(10 downto 0) := (others => '0');
    signal p15_yl, p15_ul, p15_vl : signed(16 downto 0) := (others => '0');
    signal p15_w  : unsigned(15 downto 0) := (others => '0');
    signal p16_y, p16_u, p16_v : signed(18 downto 0) := (others => '0');
    signal p17_y, p17_u, p17_v : unsigned(9 downto 0) := (others => '0');
    signal s_y18, s_u18, s_v18 : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- output conditioning
    signal s_bay, s_bau, s_bav, s_bayd, s_baud, s_bavd : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal s_bby, s_bbu, s_bbv, s_bbyd, s_bbud, s_bbvd : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal s_bah, s_bbh : std_logic_vector(7 downto 0) := (others => '0');
    signal s_y20, s_u20, s_v20 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y22, s_u22, s_v22 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y23, s_u23, s_v23 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y24, s_u24, s_v24 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y25 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u25, s_v25 : unsigned(9 downto 0) := to_unsigned(512, 10);
    constant C_KY : unsigned(9 downto 0) := unsigned(C_MG_K(31 downto 22));
    constant C_KU : unsigned(9 downto 0) := unsigned(C_MG_K(21 downto 12));
    constant C_KV : unsigned(9 downto 0) := unsigned(C_MG_K(11 downto 2));

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift := (others => '1');
    signal s_vsync_sr : t_bit_shift := (others => '1');
    signal s_field_sr : t_bit_shift := (others => '1');
    signal s_gav_sr   : t_bit_shift := (others => '0');   -- s_gav_sr(k) = generated avid of the stage-(k+2) pixel

begin

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_gq <= C_MG_GROM(to_integer(r_ga));
            r_sq <= C_MG_SIN(to_integer(r_sa));
            r_pq <= C_MG_PAL(to_integer(r_pa));
        end if;
    end process p_rom;

    p_gb : process(clk)
    begin
        if rising_edge(clk) then
            r_bq <= gb(to_integer(r_ba));
            if gb_we = '1' then gb(to_integer(gb_wa)) <= gb_wd; end if;
        end if;
    end process p_gb;

    p_lb : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_lb;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, per-field sequencer (one small operation per zone
    -- clock; the zone is quasi-static but timed at the pixel clock)
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_t  : signed(13 downto 0);
        variable v_d  : unsigned(18 downto 0);
        variable v_r  : unsigned(31 downto 0);
        variable v_ab : signed(13 downto 0);
        variable v_pl : signed(11 downto 0);
        variable v_cg : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_ysr <= f_vstep_y(s_tid);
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
            elsif s_zc /= 8191 then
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
                s_ramp  <= registers_in(6)(0);
                s_solid <= registers_in(6)(1);
                s_side  <= registers_in(6)(2);
                s_rep   <= registers_in(6)(3);
                s_src   <= registers_in(6)(4);
                s_xs    <= s_xsr;
                s_ys    <= s_ysr;
                z_pl    <= z_pl + 103;
                z_sc    <= z_sc + 12;
                z_rt    <= z_rt + 365;
                case to_integer(s_xsr) is
                    when 4      => s_oxs <= to_unsigned(204, 9);
                    when 3      => s_oxs <= to_unsigned(153, 9);
                    when others => s_oxs <= to_unsigned(102, 9);
                end case;
            end if;
            g_wm1 <= s_w - 1;
            s_oys <= f_oys(s_tid);

            -- shared glide (1/8 of the gap per field, +-2 deadband; +-4 on the camera channel): four clocks
            -- per channel, run from the zone start by its own phase / channel counters
            if s_zgo = '1' then
                z_gp <= "00"; z_gc <= "000"; z_grun <= '1';
            elsif z_grun = '1' then
                case z_gp is
                    when "00" =>
                        case to_integer(z_gc) is
                            when 0      => s_gm <= s_g1; s_gr <= unsigned(registers_in(0));
                            when 1      => s_gm <= s_g2; s_gr <= unsigned(registers_in(1));
                            when 2      => s_gm <= s_g4; s_gr <= unsigned(registers_in(3));
                            when 3      => s_gm <= s_g5; s_gr <= unsigned(registers_in(4));
                            when 4      => s_gm <= s_g6; s_gr <= unsigned(registers_in(5));
                            when others => s_gm <= s_gp; s_gr <= unsigned(registers_in(7));
                        end case;
                        z_gp <= "11";
                    when "11" =>
                        s_gd <= signed(resize(s_gr & "000", 15)) - signed(resize(s_gm, 15));
                        z_gp <= "01";
                    when "01" =>
                        if s_gd > 32 or s_gd < -32 or (z_gc /= 4 and (s_gd > 16 or s_gd < -16)) then
                            s_gd <= shift_right(s_gd, 3);
                        else
                            s_gd <= (others => '0');
                        end if;
                        z_gp <= "10";
                    when others =>
                        case to_integer(z_gc) is
                            when 0      => s_g1 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 1      => s_g2 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 2      => s_g4 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 3      => s_g5 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 4      => s_g6 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when others => s_gp <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                        end case;
                        z_gp <= "00";
                        if z_gc = 5 then z_grun <= '0'; end if;
                        z_gc <= z_gc + 1;
                end case;
            end if;

            -- zone sine requests (served by p_eng): sin / cos of the twist at zc 30 / 36; the two path phases in
            -- slots 13 / 14 (after their updates)
            z_srq <= '0';
            if s_zone = '1' and s_zc = 30 then z_srq <= '1'; z_sang <= '0' & z_phi; end if;
            if s_zone = '1' and s_zc = 36 then z_srq <= '1'; z_sang <= ('0' & z_phi) + 512; end if;
            if z_seq = '1' and z_ph = 5 then
                if z_slot = 13 then z_srq <= '1'; z_sang <= z_ph0(18 downto 8); end if;
                if z_slot = 14 then z_srq <= '1'; z_sang <= z_ph1(18 downto 8); end if;
            end if;
            if s_zone = '1' and s_zc = 34 then z_sph <= e_zs; end if;
            if s_zone = '1' and s_zc = 40 then z_cph <= e_zs; end if;
            if z_seq = '1' and z_ph = 10 then
                if z_slot = 13 then z_sx <= e_zs; end if;
                if z_slot = 14 then z_sy <= e_zs; end if;
            end if;

            -- serial multiply slots: slot k runs zone phases 0 .. 23 from zc 30 + 24 k: operands at phase 0,
            -- load at phase 1, the result stable from phase 18, stored at phase 19
            if s_zone = '0' then
                z_seq <= '0';
            elsif s_zc = 29 then
                z_seq <= '1'; z_slot <= (others => '0'); z_ph <= (others => '0');
            elsif z_seq = '1' then
                if z_ph = 23 then
                    z_ph <= (others => '0');
                    if z_slot = 14 then z_seq <= '0'; end if;
                    z_slot <= z_slot + 1;
                else
                    z_ph <= z_ph + 1;
                end if;
            end if;
            if z_seq = '1' and z_ph = 0 then
                case to_integer(z_slot) is
                    when 0  =>
                        if s_g2(12) = '0' then z_fa <= signed(resize(s_g2(12 downto 3), 25)); z_fb <= to_unsigned(1331, 16);
                        else z_fa <= signed(resize(s_g2(11 downto 3), 25)); z_fb <= to_unsigned(3686, 16); end if;
                    when 1  => z_fa <= signed(resize(s_gp(12 downto 3), 25));  z_fb <= resize(s_gp(12 downto 3), 16);
                    when 2  => z_fa <= signed(resize(z_p2, 25));               z_fb <= to_unsigned(577, 16);
                    when 3  => z_fa <= signed(resize(z_s0, 25));               z_fb <= resize(z_st, 16);
                    when 4  => z_fa <= signed(resize(s_gp(12 downto 3), 25));  z_fb <= to_unsigned(1741, 16);
                    when 5  => z_fa <= resize(z_s2, 25);                       z_fb <= c_kn;
                    when 6  => z_fa <= resize(z_s2, 25);                       z_fb <= resize(c_kb, 16);
                    -- the field's coefficients: upright uN = CAN (s dx + c dy), uB = CAB (c dx - s dy);
                    -- sideways (H and V exchanged) uN = CAN (c dx - s dy), uB = CAB (s dx + c dy)
                    when 7  => z_fa <= resize(z_can, 25);
                               if s_side = '1' then z_fb <= unsigned(abs(resize(z_cph, 16))); else z_fb <= unsigned(abs(resize(z_sph, 16))); end if;
                    when 8  => z_fa <= resize(z_can, 25);
                               if s_side = '1' then z_fb <= unsigned(abs(resize(z_sph, 16))); else z_fb <= unsigned(abs(resize(z_cph, 16))); end if;
                    when 9  => z_fa <= resize(z_cab, 25);
                               if s_side = '1' then z_fb <= unsigned(abs(resize(z_sph, 16))); else z_fb <= unsigned(abs(resize(z_cph, 16))); end if;
                    when 10 => z_fa <= resize(z_cab, 25);
                               if s_side = '1' then z_fb <= unsigned(abs(resize(z_cph, 16))); else z_fb <= unsigned(abs(resize(z_sph, 16))); end if;
                    when 11 => z_fa <= signed(resize(z_m3, 25));               z_fb <= resize(z_m3, 16);
                    when 12 => z_fa <= signed(resize(z_v2, 25));               z_fb <= to_unsigned(803, 16);
                    when 13 => z_fa <= signed(resize(z_v2, 25));               z_fb <= to_unsigned(1268, 16);
                    when others => z_fa <= signed(resize(c_kn, 25));           z_fb <= resize(s_g6(12 downto 3), 16);
                end case;
            end if;
            if z_seq = '1' and z_ph = 1 then
                f_acc <= (others => '0');
                f_a <= unsigned(resize(z_fa, 32));
                f_b <= z_fb;
            else
                if f_b(0) = '1' then f_acc <= f_acc + f_a; end if;
                f_a <= f_a(30 downto 0) & '0';
                f_b <= '0' & f_b(15 downto 1);
            end if;

            -- knob decodes and slot results
            if s_zone = '1' and s_zc = 28 then
                c_kn <= resize(shift_left(resize(s_g1(12 downto 3), 16), 4), 16) + 3641;
                c_kb <= resize(shift_left(resize(s_g5(12 downto 3), 13), 2), 13) + 452;
                z_m3 <= f_bm(unsigned(registers_in(2))); z_n3 <= not registers_in(2)(9);
                z_phi <= resize(s_g4(12 downto 3), 10) - resize(shift_right(s_g4(12 downto 3), 4), 10) + resize(shift_right(s_g4(12 downto 3), 7), 10);
                if z_pl(14) = '1' then z_ptri <= not z_pl(13 downto 6); else z_ptri <= z_pl(13 downto 6); end if;
                c_scr <= z_sc(17 downto 6);
                case to_integer(s_xs) is
                    when 4 => c_xh0 <= to_signed(-1438, 13); c_ddq <= to_unsigned(8192, 14); c_rst <= to_unsigned(148, 8);
                    when 3 => c_xh0 <= to_signed(-1919, 13); c_ddq <= to_unsigned(4608, 14); c_rst <= to_unsigned(111, 8);
                    when others => c_xh0 <= to_signed(-1919, 13); c_ddq <= to_unsigned(2048, 14); c_rst <= to_unsigned(74, 8);
                end case;
                c_np  <= resize(s_w(11 downto 4), 9) + 1;
            end if;
            if s_zone = '1' and s_zc = 29 then
                c_end <= shift_left(resize(c_np, 12), 4) + 48;
                if s_side = '1' then c_kl <= resize(c_kb, 16); c_kp <= c_kn; else c_kl <= c_kn; c_kp <= resize(c_kb, 16); end if;
            end if;
            if s_zone = '1' and s_zc = 30 then
                -- the pixel base DDA's start: (xh0 + 1920) KP = KP (1080 / 720), 482 KP (SD)
                if s_xs = 4 then c_bb0 <= resize(shift_left(resize(c_kp, 27), 9) - shift_left(resize(c_kp, 27), 5) + shift_left(resize(c_kp, 27), 1), 27);
                else c_bb0 <= resize(c_kp, 27); end if;
            end if;
            if z_seq = '1' and z_ph = 19 then
                v_r := f_acc;
                case to_integer(z_slot) is
                    when 0  =>
                        if s_g2(12) = '0' then z_st <= resize(v_r(20 downto 10), 12) + 358;
                        else z_st <= resize(v_r(21 downto 10), 12) + 1024; end if;
                    when 1  => z_p2 <= v_r(19 downto 0);
                    when 2  => z_s0 <= resize(v_r(29 downto 16), 14) + 614;
                    when 3  =>
                        if s_rep = '1' then z_s2 <= -signed(resize(v_r(25 downto 10), 17));
                        else z_s2 <= signed(resize(v_r(25 downto 10), 17)); end if;
                    when 4  => c_hq <= to_unsigned(4813 - 128, 13) - resize(v_r(20 downto 10), 13) + resize(z_ptri, 13);
                    when 5  => z_can <= resize(shift_right(signed(v_r), 12), 19);
                    when 6  => z_cab <= resize(shift_right(signed(v_r), 12), 17);
                    when 7  =>                                       -- Pnx: -(...) when sideways and cos < 0
                        if s_side = '1' and z_cph(10) = '1' then c_pnx <= -resize(shift_right(signed(v_r), 10), 19);
                        else c_pnx <= resize(shift_right(signed(v_r), 10), 19); end if;
                    when 8  =>                                       -- Pny: negated sideways, or upright with cos < 0
                        if (s_side = '1') or (z_cph(10) = '1') then c_pny <= -resize(shift_right(signed(v_r), 10), 19);
                        else c_pny <= resize(shift_right(signed(v_r), 10), 19); end if;
                    when 9  =>                                       -- Pbx: negated upright with cos < 0
                        if s_side = '0' and z_cph(10) = '1' then c_pbx <= -resize(shift_right(signed(v_r), 10), 17);
                        else c_pbx <= resize(shift_right(signed(v_r), 10), 17); end if;
                    when 10 =>                                       -- Pby: negated upright, or sideways with cos < 0
                        if (s_side = '0') or (z_cph(10) = '1') then c_pby <= -resize(shift_right(signed(v_r), 10), 17);
                        else c_pby <= resize(shift_right(signed(v_r), 10), 17); end if;
                    when 11 => z_v2 <= v_r(17 downto 0);
                    when 12 =>
                        if z_n3 = '1' then z_ph0 <= z_ph0 - resize(v_r(31 downto 16), 19);
                        else z_ph0 <= z_ph0 + resize(v_r(31 downto 16), 19); end if;
                    when 13 =>
                        if z_n3 = '1' then z_ph1 <= z_ph1 - resize(v_r(31 downto 16), 19);
                        else z_ph1 <= z_ph1 + resize(v_r(31 downto 16), 19); end if;
                    when others =>
                        if s_src = '1' then
                            -- Osc: 2.5 x the camera's deflection
                            v_cg := resize(v_r(25 downto 18), 9) + resize(v_r(25 downto 19), 9);
                            c_cg <= resize(shift_right(shift_left(resize(v_cg, 11), 2) + resize(v_cg, 11), 1), 9);
                        else
                            c_cg <= resize(v_r(25 downto 18), 9) + resize(v_r(25 downto 19), 9);
                        end if;
                end case;
            end if;
            -- after the path sines (slot 14's phase 10 = zc 376): the pole, its x offset of the first pixel, and
            -- the per-mode point steps (D = 16 xs half units a point)
            if s_zone = '1' and s_zc = 380 then
                c_mx <= to_signed(-840, 13) + resize(shift_right(shift_left(resize(z_sx, 21), 8) + shift_left(resize(z_sx, 21), 6), 10), 13);
                c_my <= to_signed(-60, 13) + resize(shift_right(z_sy, 2), 13);
                case to_integer(s_xs) is
                    when 4 =>      c_ddn <= shift_left(resize(c_pnx, 26), 6);
                                   c_ddb <= shift_left(resize(c_pbx, 24), 6);
                                   c_bbs <= resize(shift_left(resize(c_kp, 18), 2), 18);
                    when 3 =>      c_ddn <= shift_left(resize(c_pnx, 26), 5) + shift_left(resize(c_pnx, 26), 4);
                                   c_ddb <= shift_left(resize(c_pbx, 24), 5) + shift_left(resize(c_pbx, 24), 4);
                                   c_bbs <= resize(shift_left(resize(c_kp, 18), 1) + resize(c_kp, 18), 18);
                    when others => c_ddn <= shift_left(resize(c_pnx, 26), 5);
                                   c_ddb <= shift_left(resize(c_pbx, 24), 5);
                                   c_bbs <= resize(shift_left(resize(c_kp, 18), 1), 18);
                end case;
            end if;
            if s_zone = '1' and s_zc = 382 then
                c_dx <= resize(c_xh0, 14) - resize(c_mx, 14);
            end if;
            if s_zone = '1' and s_zc = 384 then
                -- Dq0 = 2 D dx0 + D^2
                case to_integer(s_xs) is
                    when 4 =>      c_dq <= resize(shift_left(resize(c_dx, 20), 7), 20) + 4096;
                    when 3 =>      c_dq <= resize(shift_left(resize(c_dx, 20), 6) + shift_left(resize(c_dx, 20), 5), 20) + 2304;
                    when others => c_dq <= resize(shift_left(resize(c_dx, 20), 6), 20) + 1024;
                end case;
            end if;

            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            s_field_sr(0) <= data_in.field_n; s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_field_sr(i) <= s_field_sr(i - 1); s_gav_sr(i) <= s_gav_sr(i - 1);
            end loop;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- Grid engine (a line ahead) and its multiplier, and the zone's sine reads.
    -- Every stage keys on its clock phase; see notes.md.
    ---------------------------------------------------------------------------
    p_eng : process(clk)
        variable v_m   : signed(16 downto 0);
        variable v_sh  : unsigned(24 downto 0);
        variable v_e   : unsigned(4 downto 0);
        variable v_u   : signed(12 downto 0);
        variable v_ma  : signed(20 downto 0);
        variable v_mb  : signed(15 downto 0);
        variable v_mld : std_logic;
        variable v_nb  : signed(4 downto 0);
    begin
        if rising_edge(clk) then
            -- the grid multiplier, a quarter speed: acc = (((a b3) 16 + a b2) 16 + a b1) 16 + a b0, one nibble a clock
            -- (b3 signed): nibble select, two partial products (digit bits 1..0 and 4..2), their sum, the
            -- accumulate; a product loaded at clock L is readable at L + 8
            case m_k is
                when "00"   => v_nb := resize(m_b(15 downto 12), 5);
                when "01"   => v_nb := signed('0' & std_logic_vector(m_b(11 downto 8)));
                when "10"   => v_nb := signed('0' & std_logic_vector(m_b(7 downto 4)));
                when others => v_nb := signed('0' & std_logic_vector(m_b(3 downto 0)));
            end case;
            m_nb <= v_nb; m_a2 <= m_a;
            m_pa <= m_a2 * signed('0' & std_logic_vector(m_nb(1 downto 0)));
            m_pb <= m_a2 * m_nb(4 downto 2);
            m_pp <= resize(m_pa, 26) + shift_left(resize(m_pb, 26), 2);
            m_k <= m_k + 1; m_kd <= m_k; m_kd2 <= m_kd; m_kd3 <= m_kd2;
            if m_kd3 = "00" then m_acc <= resize(m_pp, 37);
            else m_acc <= shift_left(m_acc, 4) + resize(m_pp, 37); end if;
            v_mld := '0'; v_ma := m_a; v_mb := m_b;

            -- zone sine requests (the pulse LFO, the twist, the path phases)
            e_zrq0 <= z_srq; e_zrq1 <= e_zrq0;
            e_zf0 <= z_sang(10) & '0'; e_zf1 <= e_zf0;
            if z_srq = '1' then
                r_sa <= f_sadr(z_sang);
                if z_sang(9) = '1' and z_sang(8 downto 0) = 0 then e_zf0(0) <= '1'; end if;
            end if;
            if e_zrq1 = '1' then
                if e_zf1(0) = '1' then v_m := to_signed(32767, 17); else v_m := signed(resize(r_sq, 17)); end if;
                if e_zf1(1) = '1' then v_m := -v_m; end if;
                e_zs <= v_m(15 downto 5);
            end if;

            -----------------------------------------------------------------
            -- grid engine: a run per line (kicked at the line start, or in the zone for the first line)
            -----------------------------------------------------------------
            if s_zone = '1' and s_zc = ZE - 8 then
                e_yv <= resize(shift_right(s_ys, 1), 20);
            end if;
            if (s_zone = '1' and s_zc = ZE) or g_start = '1' then
                e_run <= '1'; e_c <= (others => '0');
                e_wbank <= not e_wbank;
                e_ak <= (others => '0');
            elsif e_run = '1' then
                e_c <= e_c + 1;
                if e_c = c_end then e_run <= '0'; end if;
            end if;
            if g_start = '1' then
                d_bank <= e_wbank;
                l_vb <= e_lb;
                e_yv <= e_yv + resize(s_ys, 20);
            end if;
            gb_we <= '0';
            if e_run = '1' then
                -- setup: the line's offset from the pole and the products that start the point DDAs
                case to_integer(e_c) is
                    when 0 => e_yh <= signed(resize(e_yv(19 downto 7), 13)) - 1080;
                    when 1 => e_dy <= resize(e_yh, 14) - resize(c_my, 14);
                    when 2  => v_ma := resize(c_pnx, 21); v_mb := resize(c_dx, 16); v_mld := '1';
                    when 6  => v_ma := resize(c_pny, 21); v_mb := resize(e_dy, 16); v_mld := '1';
                    when 10 => v_ma := resize(c_pbx, 21); v_mb := resize(c_dx, 16); v_mld := '1';
                               e_t1 <= m_acc;
                    when 14 => v_ma := resize(c_pby, 21); v_mb := resize(e_dy, 16); v_mld := '1';
                               e_un <= resize(e_t1 + m_acc, 31);
                    when 18 => v_ma := resize(e_dy, 21); v_mb := resize(e_dy, 16); v_mld := '1';
                               e_t1 <= m_acc;
                    when 22 => v_ma := resize(c_dx, 21); v_mb := resize(c_dx, 16); v_mld := '1';
                               e_ub <= resize(e_t1 + m_acc, 28);
                    when 26 => v_ma := resize(e_yh, 21) + 1080; v_mb := signed(c_kl); v_mld := '1';
                               e_y2 <= unsigned(m_acc(24 downto 0));
                    when 30 => e_q <= unsigned(m_acc(24 downto 0)); e_dq <= c_dq;
                    when 34 => e_lb <= unsigned(m_acc(27 downto 12));
                    when others => null;
                end case;

                -- points: point k runs from T0 = 32 + 16 k, one stage a clock
                if e_c >= 32 then
                    -- DDAs: r^2 is read at T0, uN / uB at T0 + 11 / T0 + 15
                    if e_c(3 downto 0) = "0001" then
                        e_q <= unsigned(signed(e_q) + resize(e_dq, 25)); e_dq <= e_dq + signed(resize(c_ddq, 20));
                    end if;
                    if e_c(3 downto 0) = "0000" and e_c >= 48 then
                        e_un <= e_un + resize(c_ddn, 31); e_ub <= e_ub + resize(c_ddb, 28);
                    end if;
                    case e_c(3 downto 0) is
                        when "0000" =>                                         -- T0: r^2
                            e_r2 <= e_q + e_y2;
                        when "0001" =>                                         -- T0 + 1: normalise (shift by 8, 4)
                            v_sh := e_r2; v_e := to_unsigned(24, 5);
                            if v_sh(24 downto 17) = 0 then v_sh := v_sh(16 downto 0) & x"00"; v_e := v_e - 8; end if;
                            if v_sh(24 downto 21) = 0 then v_sh := v_sh(20 downto 0) & x"0"; v_e := v_e - 4; end if;
                            e_sh <= v_sh; e_e <= v_e; e_sm <= '0';
                            if e_r2(24 downto 10) = 0 then e_sm <= '1'; end if;
                        when "0010" =>                                         -- T0 + 2: normalise (shift by 2, 1): bin, fraction
                            v_sh := e_sh; v_e := e_e;
                            if v_sh(24 downto 23) = "00" then v_sh := v_sh(22 downto 0) & "00"; v_e := v_e - 2; end if;
                            if v_sh(24) = '0' then v_sh := v_sh(23 downto 0) & '0'; v_e := v_e - 1; end if;
                            if e_sm = '1' then
                                e_e <= to_unsigned(10, 5); e_j <= (others => '0'); e_fr <= (others => '0');
                            else
                                e_e <= v_e; e_j <= v_sh(23 downto 19); e_fr <= v_sh(18 downto 13);
                            end if;
                        when "0011" =>                                         -- T0 + 3: bin offset - log2 h^2; scaled fraction
                            e_uo <= signed(resize(shift_left(resize(e_e - 10, 15), 9), 15) + resize(shift_left(resize(e_j, 15), 4), 15)
                                   + resize(C_MG_CORR(to_integer(e_j)), 15)) - signed(resize(c_hq, 15));
                            e_ifr <= C_MG_INC(to_integer(e_j)) * e_fr;
                            e_dv <= unsigned(m_acc(30 downto 15));            -- (the previous point's f x uN, T0 + 19)
                        when "0100" =>                                         -- T0 + 4: log2(r^2 / h^2), Q4
                            e_u <= e_uo + signed(resize(e_ifr(10 downto 6), 15));
                        when "0101" =>                                         -- T0 + 5: falloff address
                            v_u := resize(shift_right(e_u, 2), 13);
                            r_ga <= f_gidx(v_u);
                            e_gz <= e_gz(0) & '0';
                            if v_u > 1023 then e_gz(0) <= '1'; end if;

                        when "0111" =>                                         -- T0 + 7: f
                            if e_gz(0) = '1' then e_f <= (others => '0'); else e_f <= signed(r_gq); end if;
                            e_db0 <= unsigned(m_acc(26 downto 15));            -- (the previous point's f x uB, T0 + 23)
                        when "1011" =>                                         -- T0 + 11: f x uN

                            v_ma := e_un(30 downto 10); v_mb := e_f; v_mld := '1';
                        when "1111" =>                                         -- T0 + 15: f x uB
                            v_ma := resize(e_ub(27 downto 10), 21); v_mb := e_f; v_mld := '1';
                        when others => null;
                    end case;
                end if;

                -- the line-store writes: point k's Dv is captured at T0 + 19, Db at T0 + 23
                if e_c >= 56 and e_c(3 downto 0) = "1000" then
                    if e_ak < c_np then
                        gb_we <= '1'; gb_wa <= e_wbank & e_ak(6 downto 0);
                        gb_wd <= std_logic_vector(e_dv) & std_logic_vector(e_db0) & "0000";
                    end if;
                    e_ak <= e_ak + 1;
                end if;
            end if;

            if v_mld = '1' then m_a <= v_ma; m_b <= v_mb; m_k <= "00"; end if;
        end if;
    end process p_eng;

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
    -- Source side: oscillator (2-D triangle lattice, drifting) or camera luma
    -- ((Y >> 2) - 16), averaged over 8-pixel cells, each cell slewed down the
    -- screen (one pole, 1/32 .. 1/8 per line by mode; the state lives in the
    -- cell store), then slewed across by a one-pole filter (1/16 per pixel), times
    -- the deflection gain (camv, line units Q6).  Both filters decay, so neither
    -- needs a resync.
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_d : signed(12 downto 0);
        variable v_e : signed(16 downto 0);
        variable v_p : unsigned(16 downto 0);
        variable v_q : unsigned(13 downto 0);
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
                s_lb_ra <= s_wcol(10 downto 3) + 1;
            else
                s_wcol  <= (others => '0');
                s_lb_ra <= (others => '0');
            end if;
            -- 2: sum eight; at the eighth, take the cell's state (read a cell ahead) for the update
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
            -- 3: state += (cell average * 16 - state) >> KV (KV = 5 at 1080p, 4 at 720p / 576p, 3 at 1080i / SD)
            v_d := signed(resize(s_sum8 & '0', 13)) - signed(resize(s_old, 13));
            if s_ys = 256 then v_d := shift_right(v_d, 5);
            elsif s_ys(11 downto 9) = "000" then v_d := shift_right(v_d, 4);
            else v_d := shift_right(v_d, 3); end if;
            v_d := signed(resize(s_old, 13)) + v_d;
            s_new   <= unsigned(v_d(11 downto 0));
            s_wcell <= s_fcell;
            s_f2    <= s_f1;
            -- 4: write
            s_lb_we <= s_f2;
            s_lb_wa <= s_wcell;
            s_lb_wd <= "0000" & std_logic_vector(s_new);

            -- pixel side: the cell stream (the line above's state), two slews across, the gains
            s_lv <= unsigned(s_lb_q(11 downto 0));
            v_e  := signed(resize(s_lv & "0000", 17)) - signed(resize(s_h1, 17));
            v_e  := signed(resize(s_h1, 17)) + shift_right(v_e, 4);
            s_h1 <= unsigned(v_e(15 downto 0));
            s_h2 <= s_h1;
            s_la  <= s_h2(11 downto 8) * c_cg;
            s_lbh <= s_h2(15 downto 12) * c_cg;
            v_p := resize(s_la, 17) + shift_left(resize(s_lbh, 17), 4);
            s_camv <= v_p(16 downto 4);
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- Pixel path (stage 1 = the beam; the grid points of the line arrive from
    -- the line store a cell ahead)
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_n0, v_n1 : std_logic_vector(31 downto 0);
        variable v_t   : unsigned(6 downto 0);
        variable v_bo  : signed(10 downto 0);
        variable v_co  : signed(10 downto 0);
        variable v_cu  : signed(10 downto 0);
        variable v_x   : unsigned(7 downto 0);
        variable v_w9  : unsigned(9 downto 0);
        variable v_r7  : unsigned(6 downto 0);
        variable v_rp  : signed(7 downto 0);
        variable v_b1  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- 1: beam
            if g_start = '1' then b_px <= (others => '0');
            elsif g_avid = '1' then b_px <= b_px + 1; end if;
            s_gst <= s_gst(4 downto 0) & g_start;
            p_j <= p_j(11 downto 0) & b_px(3 downto 0);  -- p_j(4k+3 .. 4k) = j of stage k + 2
            -- line-store reads: point 0 at the line start, point 1 next, point k + 2 at j = 2 of 16-px cell k
            r_tag0 <= "00";
            if g_start = '1' then
                r_ba <= e_wbank & "0000000"; r_tag0 <= "01";
            elsif s_gst(0) = '1' then
                r_ba <= d_bank & "0000001"; r_tag0 <= "10";
            elsif g_avid = '1' and b_px(3 downto 0) = "0010" then
                r_ba <= d_bank & (b_px(10 downto 4) + 2); r_tag0 <= "11";
            end if;
            r_tag1 <= r_tag0;
            case r_tag1 is
                when "01"   => p_f0 <= r_bq;
                when "10"   => p_f1 <= r_bq;
                when "11"   => p_n2 <= r_bq;
                when others => null;
            end case;
            -- 5: the cell's two points; base and delta
            v_n0 := p_p0; v_n1 := p_p1;
            if s_gst(3) = '1' then
                v_n0 := p_f0; v_n1 := p_f1;
            elsif p_j(11 downto 8) = "0000" then
                v_n0 := p_p1; v_n1 := p_n2;
            end if;
            p_p0 <= v_n0; p_p1 <= v_n1;
            p5_bv <= unsigned(v_n0(31 downto 16)); p5_dv <= unsigned(v_n1(31 downto 16)) - unsigned(v_n0(31 downto 16));
            p5_bb <= unsigned(v_n0(15 downto 4));  p5_db <= unsigned(v_n1(15 downto 4)) - unsigned(v_n0(15 downto 4));
            -- 6: interpolation accumulators (16 x value); the per-pixel base DDA; ripple phase
            if p_j(15 downto 12) = "0000" then
                p6_av <= p5_bv & "0000"; p6_ab <= p5_bb & "0000";
            else
                p6_av <= p6_av + unsigned(resize(signed(p5_dv), 20));
                p6_ab <= p6_ab + unsigned(resize(signed(p5_db), 16));
            end if;
            if s_gst(4) = '1' then
                p6_bb <= c_bb0;
            else
                p6_bb <= p6_bb + resize(c_bbs, 27);
            end if;
            -- 7: V parts, bars, alpha
            -- (sideways: the line base and the pixel base change places)
            if s_side = '1' then
                p7_v1 <= resize(p6_bb(26 downto 12), 16) + p6_av(19 downto 4);
                p7_b <= l_vb(11 downto 0) + p6_ab(15 downto 4) + c_scr;
            else
                p7_v1 <= l_vb + p6_av(19 downto 4);
                p7_b <= p6_bb(23 downto 12) + p6_ab(15 downto 4) + c_scr;
            end if;
            p7_v2 <= resize(s_camv, 16);
            -- 8: V
            p8_v <= p7_v1 + p7_v2; p8_b <= p7_b;
            -- 9: distance from the trace centre; colourizer address; density weight; camera widening
            v_t := p8_v(5 downto 0) & '0';
            if v_t >= 64 then p9_c <= v_t - 64; else p9_c <= to_unsigned(64, 7) - v_t; end if;
            p9_b <= s_ramp & p8_b(9 downto 3);
            -- 10: trace body and core
            v_bo := shift_left(to_signed(40, 11) - signed(resize(p9_c, 11)), 2);
            if v_bo < 0 then p10_bo <= (others => '0'); elsif v_bo > 64 then p10_bo <= to_unsigned(64, 7);
            else p10_bo <= unsigned(v_bo(6 downto 0)); end if;
            v_co := shift_left(to_signed(19, 11) - signed(resize(p9_c, 11)), 2);
            if v_co < 0 then p10_co <= (others => '0'); elsif v_co > 64 then p10_co <= to_unsigned(64, 7);
            else p10_co <= unsigned(v_co(6 downto 0)); end if;
            -- 11: Solid raster; colourizer copy
            if s_solid = '1' then
                p11_bo <= to_unsigned(64, 7) - shift_right(to_unsigned(64, 7) - p10_bo, 2);
                p11_co <= shift_right(p10_co, 1);
            else
                p11_bo <= p10_bo; p11_co <= p10_co;
            end if;
            p10_b <= p9_b; p11_b <= p10_b;
            -- 12: colourizer address (the ROM's registered output is read at 14); 13: (pipeline balance)
            r_pa <= p11_b;
            p12_bo <= p11_bo; p12_co <= p11_co;
            p13_bo <= p12_bo; p13_co <= p12_co;
            -- 14: weights (body / 8 - glow, glow; 0 .. 8) and the colour offsets
            v_w9 := shift_left(resize(p13_co, 10), 3) + resize(p13_co, 10);
            p14_w2 <= resize(shift_right(v_w9, 7), 6);
            p14_w1 <= resize(shift_right(p13_bo, 3), 7) - resize(shift_right(v_w9, 7), 7);
            p14_dy <= signed('0' & r_pq(31 downto 22));
            p14_du <= signed(r_pq(21 downto 11));
            p14_dv <= signed(r_pq(10 downto 0));
            -- 15: products
            p15_yl <= resize(p14_dy * signed('0' & std_logic_vector(p14_w1(3 downto 0))), 17);
            p15_ul <= resize(p14_du * signed('0' & std_logic_vector(p14_w1(3 downto 0))), 17);
            p15_vl <= resize(p14_dv * signed('0' & std_logic_vector(p14_w1(3 downto 0))), 17);
            p15_w  <= shift_left(resize(p14_w2, 16), 10) - shift_left(resize(p14_w2, 16), 7)
                      - shift_left(resize(p14_w2, 16), 4) - shift_left(resize(p14_w2, 16), 2);   -- x 876
            -- 16: sums
            p16_y <= resize(p15_yl, 19) + signed(resize(p15_w, 19));
            p16_u <= resize(p15_ul, 19);
            p16_v <= resize(p15_vl, 19);
            -- 17: colour
            p17_y <= unsigned(p16_y(12 downto 3)) + 64;
            v_cu := resize(shift_right(p16_u, 3), 11) + 512; p17_u <= unsigned(v_cu(9 downto 0));
            v_cu := resize(shift_right(p16_v, 3), 11) + 512; p17_v <= unsigned(v_cu(9 downto 0));
            -- 18: black off the generated avid
            if s_gav_sr(15) = '0' then
                s_y18 <= C_KY; s_u18 <= C_KU; s_v18 <= C_KV;
            else
                s_y18 <= p17_y; s_u18 <= p17_u; s_v18 <= p17_v;
            end if;
            s_bah <= s_bah(6 downto 0) & s_gav_sr(15);
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- Output filter stores
    ---------------------------------------------------------------------------
    p_dl : process(clk)
    begin
        if rising_edge(clk) then
            s_dp <= s_dp + 1; s_dr <= s_dr + 1;
            s_qa <= da(to_integer(s_dr));
            da(to_integer(s_dp)) <= "00" & std_logic_vector(s_y18) & std_logic_vector(s_u18) & std_logic_vector(s_v18);
            s_qb <= db(to_integer(s_dr));
            db(to_integer(s_dp)) <= "00" & std_logic_vector(s_y20) & std_logic_vector(s_u20) & std_logic_vector(s_v20);
            s_fa <= s_qa; s_fb <= s_qb;                 -- = the box inputs 8 pixels back
        end if;
    end process p_dl;

    ---------------------------------------------------------------------------
    -- Output conditioning: Y, U and V through two [1 2 2 2 2 2 2 2 1]/16 boxes
    -- (each two adjacent 8-sums; the rack's horizontal softness, and the HD
    -- HDMI bar fix), luma 13/16, a vertical [1 1]/2 with the line above (no
    -- single-row lines), and the blanking gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_sc : unsigned(13 downto 0);
        variable v_dl : unsigned(9 downto 0);
        variable v_mx : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- The running 8-sums snap back to the black (the off-avid input of both boxes) once
            -- 8 blank samples are in, so a glitched sample can't offset the colours for good.
            -- box A: stage 19 sums, stage 20 output
            if s_bah = "00000000" then
                s_bay <= C_KY & "000"; s_bau <= C_KU & "000"; s_bav <= C_KV & "000";
            else
                s_bay <= s_bay + s_y18 - unsigned(s_fa(29 downto 20));
                s_bau <= s_bau + s_u18 - unsigned(s_fa(19 downto 10));
                s_bav <= s_bav + s_v18 - unsigned(s_fa(9 downto 0));
            end if;
            s_bayd <= s_bay; s_baud <= s_bau; s_bavd <= s_bav;
            -- box B input: black off the generated avid (what box A gives there anyway)
            if s_gav_sr(17) = '1' then
                v_sc := resize(s_bay, 14) + s_bayd; s_y20 <= v_sc(13 downto 4);
                v_sc := resize(s_bau, 14) + s_baud; s_u20 <= v_sc(13 downto 4);
                v_sc := resize(s_bav, 14) + s_bavd; s_v20 <= v_sc(13 downto 4);
            else
                s_y20 <= C_KY; s_u20 <= C_KU; s_v20 <= C_KV;
            end if;
            s_bbh <= s_bbh(6 downto 0) & s_gav_sr(17);
            -- box B: stage 21 sums, stage 22 output
            if s_bbh = "00000000" then
                s_bby <= C_KY & "000"; s_bbu <= C_KU & "000"; s_bbv <= C_KV & "000";
            else
                s_bby <= s_bby + s_y20 - unsigned(s_fb(29 downto 20));
                s_bbu <= s_bbu + s_u20 - unsigned(s_fb(19 downto 10));
                s_bbv <= s_bbv + s_v20 - unsigned(s_fb(9 downto 0));
            end if;
            s_bbyd <= s_bby; s_bbud <= s_bbu; s_bbvd <= s_bbv;
            v_sc := resize(s_bby, 14) + s_bbyd; s_y22 <= v_sc(13 downto 4);
            v_sc := resize(s_bbu, 14) + s_bbud; s_u22 <= v_sc(13 downto 4);
            v_sc := resize(s_bbv, 14) + s_bbvd; s_v22 <= v_sc(13 downto 4);
            -- 23: luma 13/16
            if s_y22 > 64 then v_dl := s_y22 - 64; else v_dl := (others => '0'); end if;
            s_y23 <= s_y22 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            s_u23 <= s_u22; s_v23 <= s_v22;
            -- 24: (pipeline balance; the shell's vertical mix is not used)
            s_y24 <= s_y23; s_u24 <= s_u23; s_v24 <= s_v23;
            -- 25: blanking gate
            if s_gav_sr(C_LAT - 2) = '1' then
                s_y25 <= s_y24; s_u25 <= s_u24; s_v25 <= s_v24;
            else
                s_y25 <= to_unsigned(64, 10); s_u25 <= to_unsigned(512, 10); s_v25 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y25);
    data_out.u       <= std_logic_vector(s_u25);
    data_out.v       <= std_logic_vector(s_v25);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_sr(C_LAT - 1);
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture magnet;
