-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Helix v0.1.0 -- Patchbay: DNA double helices.
--
-- The patch:
--   H ramp -> sawtooth divider (Columns) -> one helix per column
--   V ramp -> two sine VCOs synced to it (Pitch), phase-shift network between them (Form: 130 / 180 degrees)
--          -> the two backbone x positions (x Radius); a quadrature VCO -> their depth
--   window comparators with a rounded soft-key profile -> two glowing tubes; a comparator on the depths picks
--          the strand in front and dims the one behind
--   pulse train synced to V (10 base pairs a turn; 5 in Ladder), gated by a comparator between the two strands
--          -> the base-pair bars, coloured by a four-step sequencer (A, T, G, C) clocked down the helix from a
--          noise-seeded shift register
--   slow LFOs: the helices turn (Spin), the columns detune against each other, the replication fork drifts, the
--          base sequence clocks on (one step every 48 fields)
--   P12 UNZIP: a replication fork travels down each helix; above it the strands splay apart into single helices
--          and the bars break into half-bars
--   camera luma (8-px cells, vertical and horizontal slews) -> swells each helix's radius (sampled at its axis),
--          and keys the base-pair pulse train out past the strands (the picture as a line screen) while the DNA
--          fades to a ghost where the picture is bright
--
--   K1  Pitch    turns per screen height, 0.8 .. 6.4 (linear)
--   K2  Columns  helices across the screen, 2 .. 8 (continuous spacing, one on the centre line)
--   K3  Spin     rotation, bipolar, square law, +-8 deadband
--   K4  Radius   helix width (0.30 .. 0.92 of the column's room)
--   K5  Colour   eight colourings of the drawn elements (U / V swap and inversions; the centre zone = the palette)
--   K6  Camera   camera / Osc strength
--   S7  Form     B-DNA (strands 130 degrees apart: major and minor grooves) / Ladder (180, 5 thick bars a turn)
--   S8  Bases    On / Off
--   S9  Lay      Parallel / Staggered (alternate helices mirrored, half a turn on, in the second colour pair)
--   S10 Colours  Neon / Textbook
--   S11 Source   Video / Osc
--   P12 UNZIP    replication fork: 0 % tight double helices .. 100 % every pair splayed apart into single helices
--
-- Engine: vblank-zone sequencer (one serial multiplier: 11 product slots and the 32-entry tube width table;
-- one serial divider; shared knob glide); a per-line engine (26 clocks a column, 9 columns, one pipelined
-- 12 x 12 multiplier) that computes the NEXT line's strand positions, depths, widths and bars into a ping-pong
-- column store; a 14-stage pixel path (two distances, two width products, the depth order, one colour-ROM read,
-- the camera fade).  Virtual 1080-line coordinates.  Generated avid; output conditioning (U and V through a
-- [1 2 2 2 2 2 2 2 1]/16 box, luma [1 2 1]/4 at the same delay, luma 13/16) before the blanking gate.  Colours
-- in the hardware convention (u = Cr).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.helix_pkg.all;
use work.all;

architecture helix of program_top is
    constant C_LAT : integer := 16;   -- = processing_delay_clks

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
    -- triangle of a 6-bit phase: 0 .. 31 .. 0
    function f_tri5(v : unsigned(5 downto 0)) return unsigned is
    begin
        if v(5) = '1' then return not v(4 downto 0); else return v(4 downto 0); end if;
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
    function f_clamp13(v : signed(14 downto 0)) return unsigned is
    begin
        if v < 0 then return to_unsigned(0, 13);
        elsif v > 8191 then return to_unsigned(8191, 13);
        else return unsigned(v(12 downto 0)); end if;
    end function;
    -- quarter-wave fold of a 10-bit angle: ROM index
    function f_fold(a : unsigned(9 downto 0)) return unsigned is
    begin
        if a(8) = '1' then return not a(7 downto 0); else return a(7 downto 0); end if;
    end function;

    ---------------------------------------------------------------------------
    -- memories
    ---------------------------------------------------------------------------
    attribute no_rw_check : boolean;
    -- luma cell store: one 12-bit vertical-slew state per 8-pixel cell (read a cell ahead of the write)
    type t_lb is array (0 to 255) of std_logic_vector(15 downto 0);
    signal lb : t_lb := (others => x"0000");
    attribute no_rw_check of lb : signal is true;
    signal s_lb_wa, s_lb_ra : unsigned(7 downto 0) := (others => '0');
    signal s_lb_wd : std_logic_vector(15 downto 0) := x"0000";
    signal s_lb_we : std_logic := '0';
    signal s_lb_q  : std_logic_vector(15 downto 0) := x"0000";
    -- column store: [bank * 16 + slot] 96-bit column records (ping-pong by line)
    type t_cr is array (0 to 31) of std_logic_vector(79 downto 0);
    signal cr : t_cr := (others => (others => '0'));
    attribute no_rw_check of cr : signal is true;
    signal cr_we : std_logic := '0';
    signal cr_wa, cr_ra : unsigned(4 downto 0) := (others => '0');
    signal cr_wd, cr_q : std_logic_vector(79 downto 0) := (others => '0');
    -- colour ROM address / data
    signal ct_rp : unsigned(8 downto 0) := (others => '0');
    signal ct_q  : std_logic_vector(31 downto 0) := (others => '0');
    -- tube width table (32 x 12) and the camera column samples ([bank * 16 + slot])
    type t_iv is array (0 to 31) of std_logic_vector(11 downto 0);
    signal ivt : t_iv := (others => (others => '0'));
    attribute no_rw_check of ivt : signal is true;
    signal iv_we : std_logic := '0';
    signal iv_wa, iv_ra : unsigned(4 downto 0) := (others => '0');
    signal iv_wd, iv_q : std_logic_vector(11 downto 0) := (others => '0');
    type t_cm is array (0 to 31) of std_logic_vector(7 downto 0);
    signal cm : t_cm := (others => (others => '0'));
    attribute no_rw_check of cm : signal is true;
    signal cm_we : std_logic := '0';
    signal cm_wa, cm_ra : unsigned(4 downto 0) := (others => '0');
    signal cm_wd, cm_q : std_logic_vector(7 downto 0) := (others => '0');
    -- ROMs
    signal ra_a, ra_e, ra_w : unsigned(7 downto 0) := (others => '0');
    signal ra_q : std_logic_vector(31 downto 0) := (others => '0');

    -- output filter stores (as the shell; chroma at 8 bits)
    type t_dl is array (0 to 15) of std_logic_vector(15 downto 0);
    signal da : t_dl := (others => (others => '0'));
    attribute no_rw_check of da : signal is true;
    signal s_dp : unsigned(3 downto 0) := to_unsigned(0, 4);
    signal s_dr : unsigned(3 downto 0) := to_unsigned(10, 4);
    signal s_qa, s_fa : std_logic_vector(15 downto 0) := (others => '0');

    -- oscillator source (Source = Osc): 2-D triangle lattice, 640 x 540 virtual px, drifting
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    -- camera path
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_lav, s_f1, s_f2 : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal s_cur, s_old, s_new : unsigned(11 downto 0) := (others => '0');
    signal s_lv    : unsigned(11 downto 0) := (others => '0');
    signal s_h1, s_h2 : unsigned(15 downto 0) := (others => '0');
    signal l_d   : unsigned(7 downto 0) := (others => '0');
    signal l_p   : unsigned(17 downto 0) := (others => '0');
    signal l_q, l_q2 : unsigned(7 downto 0) := (others => '0');
    signal l_thr : unsigned(4 downto 0) := (others => '1');

    -- timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(11 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- knobs: glided (Q3), switches
    signal s_g1 : unsigned(12 downto 0) := to_unsigned(292 * 8, 13);
    signal s_g2 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g4 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g6 : unsigned(12 downto 0) := to_unsigned(1023 * 8, 13);
    signal s_gp : unsigned(12 downto 0) := to_unsigned(0, 13);
    signal s_gm : unsigned(12 downto 0) := (others => '0');
    signal s_gd : signed(14 downto 0) := (others => '0');
    signal s_gr : unsigned(9 downto 0) := (others => '0');
    signal s_lad, s_boff, s_stag, s_pal, s_src : std_logic := '0';
    signal z_gp  : std_logic_vector(1 downto 0) := "00";
    signal z_gc  : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';

    -- per-field values
    signal z_srun : std_logic := '0';
    signal z_sk  : unsigned(3 downto 0) := (others => '0');
    signal z_sc  : unsigned(4 downto 0) := (others => '0');
    signal c_k20 : unsigned(12 downto 0) := (others => '0');
    signal c_dth : unsigned(15 downto 0) := (others => '0');
    signal c_n8  : unsigned(10 downto 0) := to_unsigned(1280, 11);
    signal c_ph16 : unsigned(14 downto 0) := to_unsigned(12288, 15);
    signal c_ph  : unsigned(10 downto 0) := to_unsigned(768, 11);
    signal c_wh  : unsigned(6 downto 0) := to_unsigned(64, 7);
    signal c_cap : unsigned(9 downto 0) := (others => '0');
    signal c_f4  : unsigned(9 downto 0) := (others => '0');
    signal c_r0, c_c0 : unsigned(9 downto 0) := (others => '0');
    signal z_t2  : unsigned(12 downto 0) := (others => '0');
    signal c_a32 : unsigned(8 downto 0) := (others => '0');
    signal c_invw : unsigned(11 downto 0) := (others => '0');
    signal c_inc : unsigned(13 downto 0) := (others => '0');
    signal c_cph0 : unsigned(23 downto 0) := (others => '0');
    signal c_bx0 : unsigned(9 downto 0) := (others => '0');
    signal z_m3  : unsigned(8 downto 0) := (others => '0');
    signal z_n3  : std_logic := '0';
    signal z_m3s : unsigned(17 downto 0) := (others => '0');
    signal c_sp  : unsigned(14 downto 0) := (others => '0');
    signal c_spin : unsigned(25 downto 0) := (others => '0');
    signal c_dacc : unsigned(13 downto 0) := (others => '0');
    signal c_phs : unsigned(19 downto 0) := to_unsigned(304087, 20);
    signal c_lfo : unsigned(15 downto 0) := (others => '0');
    signal c_spre : unsigned(5 downto 0) := (others => '0');
    signal c_seq : unsigned(7 downto 0) := (others => '0');
    signal c_yfb : signed(11 downto 0) := (others => '0');
    signal c_gu  : unsigned(7 downto 0) := (others => '0');
    signal c_dl  : unsigned(19 downto 0);
    signal c_gk  : unsigned(9 downto 0) := (others => '0');
    signal c_gnd, c_tint : std_logic_vector(31 downto 0);

    -- field serial multiply: acc = a x b (mod 2^32)
    signal f_a   : unsigned(31 downto 0) := (others => '0');
    signal f_b   : unsigned(15 downto 0) := (others => '0');
    signal f_acc : unsigned(31 downto 0) := (others => '0');
    signal z_fa  : unsigned(18 downto 0) := (others => '0');
    signal z_fb  : unsigned(15 downto 0) := (others => '0');
    signal z_ld  : std_logic := '0';
    -- field serial divider: q = num / den (24 / 12 bits)
    signal d_num : unsigned(23 downto 0) := (others => '0');
    signal d_den : unsigned(11 downto 0) := (others => '1');
    signal d_rem : unsigned(12 downto 0) := (others => '0');
    signal d_q   : unsigned(23 downto 0) := (others => '0');
    signal d_cnt : unsigned(4 downto 0) := (others => '0');
    signal d_run : std_logic := '0';

    -- tube width table loop (zone, on the serial multiplier)
    signal i_run : std_logic := '0';
    signal i_c   : unsigned(4 downto 0) := (others => '0');
    signal i_s   : unsigned(4 downto 0) := (others => '0');
    signal i_vacc : unsigned(13 downto 0) := (others => '0');
    signal i_ld  : std_logic := '0';
    signal c_k5z : unsigned(2 downto 0) := (others => '0');

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    -- line engine
    signal e_run, e_bank, p_bank : std_logic := '0';
    signal e_st  : unsigned(4 downto 0) := (others => '0');
    signal e_j   : unsigned(3 downto 0) := (others => '0');
    signal e_vy  : unsigned(19 downto 0) := (others => '0');
    signal e_thl, e_thc, e_th, e_thr : unsigned(25 downto 0) := (others => '0');
    signal e_thb : unsigned(19 downto 0) := (others => '0');
    signal e_xc16 : signed(18 downto 0) := (others => '0');
    signal e_lacc : unsigned(15 downto 0) := (others => '0');
    signal e_hj  : unsigned(7 downto 0) := (others => '0');
    signal e_mir : std_logic := '0';
    signal e_xc  : signed(14 downto 0) := (others => '0');
    signal e_yf, e_dy : signed(12 downto 0) := (others => '0');
    signal e_la  : unsigned(7 downto 0) := (others => '0');
    signal e_ang : unsigned(9 downto 0) := (others => '0');
    signal e_tsel : std_logic := '0';
    signal e_ng  : std_logic_vector(1 downto 0) := "00";
    signal e_sv  : signed(11 downto 0) := (others => '0');
    signal e_sina, e_cosa, e_sinb, e_cosb : signed(11 downto 0) := (others => '0');
    signal e_r, e_rs, e_smax, e_s : unsigned(9 downto 0) := (others => '0');
    signal e_tt  : unsigned(7 downto 0) := (others => '0');
    signal e_u8, e_v8 : unsigned(7 downto 0) := (others => '0');
    signal e_inva, e_invb : unsigned(7 downto 0) := (others => '0');
    signal e_xa, e_xb, e_pa, e_pb, e_dab : signed(12 downto 0) := (others => '0');
    signal e_xap, e_xbp : signed(14 downto 0) := (others => '0');
    signal e_half : unsigned(9 downto 0) := (others => '0');
    signal e_dir, e_front : std_logic := '0';
    signal e_depa, e_depb : unsigned(2 downto 0) := (others => '0');
    signal e_rdm, e_base : unsigned(1 downto 0) := (others => '0');
    signal e_tri5, e_trid : unsigned(4 downto 0) := (others => '0');
    signal e_xh, e_a1, e_a2, e_a3 : unsigned(7 downto 0) := (others => '0');
    signal e_sd  : unsigned(3 downto 0) := (others => '0');
    signal me_a  : signed(11 downto 0) := (others => '0');
    signal me_b  : signed(11 downto 0) := (others => '0');
    signal me_pl : signed(18 downto 0) := (others => '0');
    signal me_ph : signed(17 downto 0) := (others => '0');
    signal me_r  : signed(23 downto 0) := (others => '0');
    signal e_kz  : std_logic := '0';

    -- beam (stage 1) and pixel path
    signal b_x   : unsigned(12 downto 0) := (others => '0');
    signal b_c   : unsigned(23 downto 0) := (others => '0');
    signal b_pf, b_par : std_logic := '1';
    signal b_ps  : unsigned(3 downto 0) := (others => '0');
    signal p2_x, p3_x, p4_x : unsigned(12 downto 0) := (others => '0');
    signal p_ax2 : std_logic := '0';
    signal p_sl2 : unsigned(3 downto 0) := (others => '0');
    type t_pp is array (2 to 5) of std_logic_vector(1 downto 0);
    signal p_pp : t_pp := (others => "00");                       -- pair, pixel parity
    signal p4_c : std_logic_vector(79 downto 0) := (others => '0');
    signal p5_da, p5_db : signed(14 downto 0) := (others => '0');
    signal p5_c : std_logic_vector(71 downto 42) := (others => '0');
    signal p5_iva, p5_ivb : unsigned(7 downto 0) := (others => '0');
    signal p6_ada, p6_adb : unsigned(7 downto 0) := (others => '0');
    signal p7_sa, p7_sb : std_logic := '0';
    signal p6_sga, p6_sgb, p6_sta, p6_stb : std_logic := '0';
    signal p6_iva, p6_ivb : unsigned(7 downto 0) := (others => '0');
    signal p7_al, p7_ah, p7_bl, p7_bh : unsigned(11 downto 0) := (others => '0');
    signal p8_qa, p8_qb : unsigned(8 downto 0) := (others => '0');
    type t_fl is array (7 to 9) of std_logic_vector(5 downto 0);
    signal p_fl : t_fl := (others => (others => '0'));          -- pair, parity, sga, sgb, sta, stb
    signal p6_pp : std_logic_vector(1 downto 0) := "00";
    signal p9_da, p9_db : unsigned(1 downto 0) := (others => '0');
    type t_cf is array (6 to 9) of std_logic_vector(19 downto 0);
    signal p_cf : t_cf := (others => (others => '0'));          -- record bits 79 .. 60
    type t_td is array (6 to 13) of unsigned(3 downto 0);
    signal p_td : t_td := (others => (others => '0'));
    signal p9_ina, p9_inb, p9_gla, p9_glb, p9_usa : std_logic := '0';
    signal p9_qsa, p9_qsb : unsigned(3 downto 0) := (others => '0');
    signal p9_lva, p9_lvb : unsigned(2 downto 0) := (others => '0');
    signal p10_g, p11_g : std_logic := '0';
    signal p12_y, p12_u, p12_v : unsigned(9 downto 0) := (others => '0');
    signal p13_dy, p13_du, p13_dv : signed(10 downto 0) := (others => '0');
    signal p13_by, p13_bu, p13_bv : unsigned(9 downto 0) := (others => '0');
    signal p13_a : unsigned(1 downto 0) := (others => '0');
    signal s_y14, s_u14, s_v14 : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- output conditioning
    signal s_bau, s_bav, s_baud, s_bavd : unsigned(10 downto 0) := to_unsigned(1024, 11);
    signal s_bah : std_logic_vector(7 downto 0) := (others => '0');
    signal s_u16, s_v16, s_u17, s_v17 : unsigned(9 downto 0) := to_unsigned(512, 10);
    type t_ld is array (1 to 5) of unsigned(9 downto 0);
    signal s_ld : t_ld := (others => to_unsigned(64, 10));
    signal s_ya  : unsigned(10 downto 0) := (others => '0');
    signal s_yb  : unsigned(9 downto 0) := (others => '0');
    signal s_y16 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_y17 : unsigned(9 downto 0) := to_unsigned(64, 10);
    constant C_KY : unsigned(9 downto 0) := unsigned(C_HX_K(31 downto 22));
    constant C_KU : unsigned(9 downto 0) := unsigned(C_HX_K(21 downto 12));
    constant C_KV : unsigned(9 downto 0) := unsigned(C_HX_K(11 downto 2));

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift := (others => '1');
    signal s_vsync_sr : t_bit_shift := (others => '1');
    signal s_field_sr : t_bit_shift := (others => '1');
    signal s_gav_sr   : t_bit_shift := (others => '0');   -- s_gav_sr(k) = generated avid of the stage-(k+2) pixel

begin

    ---------------------------------------------------------------------------
    -- Memories (one write statement each; registered reads)
    ---------------------------------------------------------------------------
    p_mem : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_mem;

    p_cr : process(clk)
    begin
        if rising_edge(clk) then
            cr_q <= cr(to_integer(cr_ra));
            if cr_we = '1' then cr(to_integer(cr_wa)) <= cr_wd; end if;
        end if;
    end process p_cr;

    p_ct : process(clk)
    begin
        if rising_edge(clk) then
            ct_q <= C_HX_CT(to_integer(s_pal & ct_rp));
        end if;
    end process p_ct;

    p_iv : process(clk)
    begin
        if rising_edge(clk) then
            iv_q <= ivt(to_integer(iv_ra));
            if iv_we = '1' then ivt(to_integer(iv_wa)) <= iv_wd; end if;
        end if;
    end process p_iv;

    p_cm : process(clk)
    begin
        if rising_edge(clk) then
            cm_q <= cm(to_integer(cm_ra));
            if cm_we = '1' then cm(to_integer(cm_wa)) <= cm_wd; end if;
        end if;
    end process p_cm;

    ra_a <= ra_w when i_run = '1' else ra_e;
    -- palette ground / hatch tint and the phase-shift network (switch-selected constants)
    c_gnd  <= C_HX_GND1 when s_pal = '1' else C_HX_GND0;
    c_tint <= C_HX_TINT1 when s_pal = '1' else C_HX_TINT0;
    c_dl   <= to_unsigned(524288, 20) when s_lad = '1' else to_unsigned(378652, 20);
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            ra_q <= C_HX_ROMA(to_integer(ra_a));
        end if;
    end process p_rom;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, per-field sequencer (one small operation per zone
    -- clock; the zone is quasi-static but timed at the pixel clock)
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_t : unsigned(15 downto 0);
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
                s_lad  <= registers_in(6)(0);
                s_boff <= registers_in(6)(1);
                s_stag <= registers_in(6)(2);
                s_pal  <= registers_in(6)(3);
                s_src  <= registers_in(6)(4);
                s_xs   <= s_xsr;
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
                            when 3      => s_gm <= s_g6; s_gr <= unsigned(registers_in(5));
                            when others => s_gm <= s_gp; s_gr <= unsigned(registers_in(7));
                        end case;
                        z_gp <= "11";
                    when "11" =>
                        s_gd <= signed(resize(s_gr & "000", 15)) - signed(resize(s_gm, 15));
                        z_gp <= "01";
                    when "01" =>
                        if s_gd > 32 or s_gd < -32 or (z_gc /= 3 and (s_gd > 16 or s_gd < -16)) then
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
                            when 3      => s_g6 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when others => s_gp <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                        end case;
                        z_gp <= "00";
                        if z_gc = 4 then z_grun <= '0'; end if;
                        z_gc <= z_gc + 1;
                end case;
            end if;

            -- serial multiply slots (zc 32 ..): a slot counter (k) and its clock (0 .. 23): operands set at 0,
            -- loaded at 1, 16 iterations, the product stored at 19
            z_ld <= '0';
            if s_zone = '0' then
                z_srun <= '0';
            elsif s_zc = 32 then
                z_srun <= '1'; z_sk <= (others => '0'); z_sc <= (others => '0');
            elsif z_srun = '1' then
                if z_sc = 23 then
                    z_sc <= (others => '0'); z_sk <= z_sk + 1;
                    if z_sk = 10 then z_srun <= '0'; end if;
                else
                    z_sc <= z_sc + 1;
                end if;
                if z_sc = 0 then
                    z_ld <= '1';
                    case to_integer(z_sk) is
                        when 0      => z_fa <= resize(s_g1(12 downto 3), 19); z_fb <= to_unsigned(85, 16);
                        when 1      => z_fa <= resize(c_k20, 19);  z_fb <= resize(s_ys, 16);
                        when 2      =>
                            case to_integer(s_xs) is
                                when 4      => z_fa <= to_unsigned(279620, 19);
                                when 3      => z_fa <= to_unsigned(209715, 19);
                                when others => z_fa <= to_unsigned(139810, 19);
                            end case;
                            z_fb <= resize(c_n8, 16);
                        when 3      => z_fa <= resize(s_gp(12 downto 3), 19); z_fb <= to_unsigned(53, 16);
                        when 4      => z_fa <= resize(s_g6(12 downto 3), 19);
                                       if s_src = '1' then z_fb <= to_unsigned(27, 16); else z_fb <= to_unsigned(17, 16); end if;
                        when 5      => z_fa <= resize(s_gp(12 downto 3), 19); z_fb <= to_unsigned(77, 16);
                        when 6      => z_fa <= resize(c_cap, 19);  z_fb <= resize(c_f4, 16);
                        when 7      => z_fa <= resize(c_r0, 19);   z_fb <= resize(c_k20, 16);
                        when 8      => z_fa <= resize(z_t2, 19);   z_fb <= to_unsigned(101, 16);
                        when 9      => z_fa <= resize(z_m3, 19);   z_fb <= resize(z_m3, 16);
                        when others => z_fa <= resize(z_m3s, 19);              z_fb <= to_unsigned(211, 16);
                    end case;
                end if;
                if z_sc = 19 then
                    case to_integer(z_sk) is
                        when 0      => c_k20 <= to_unsigned(777, 13) + resize(f_acc(16 downto 4), 13);
                        when 1      => c_dth <= f_acc(23 downto 8);
                        when 2      => c_inc <= f_acc(29 downto 16);
                        when 3      => c_yfb <= signed(resize(f_acc(15 downto 5), 12)) - 200;
                        when 4      => c_gk  <= f_acc(14 downto 5);
                        when 5      => c_gu  <= to_unsigned(126, 8) - resize(f_acc(16 downto 10), 8);
                        when 6      => c_r0  <= f_acc(19 downto 10);
                        when 7      => z_t2  <= f_acc(22 downto 10);
                        when 8      => c_a32 <= f_acc(18 downto 10);
                        when 9      => z_m3s <= f_acc(17 downto 0);
                        when others => c_sp  <= f_acc(25 downto 11);
                    end case;
                end if;
            end if;
            if z_ld = '1' then
                f_acc <= (others => '0');
                f_a <= resize(z_fa, 32);
                f_b <= z_fb;
            elsif i_ld = '1' then
                -- tube width table: INV0[v] x invw
                f_acc <= (others => '0');
                f_a <= resize(c_invw, 32);
                f_b <= resize(unsigned(ra_q(19 downto 11)), 16);
            else
                if f_b(0) = '1' then f_acc <= f_acc + f_a; end if;
                f_a <= f_a(30 downto 0) & '0';
                f_b <= '0' & f_b(15 downto 1);
            end if;

            -- serial divider (restoring, 24 quotient bits); jobs: 30 Ph16 = 15728640 / N8, 70 invw = 131072 / wh
            if s_zone = '1' and (s_zc = 30 or s_zc = 70) then
                d_rem <= (others => '0'); d_q <= (others => '0'); d_cnt <= (others => '0'); d_run <= '1';
                if s_zc = 30 then
                    d_num <= to_unsigned(15728640, 24); d_den <= resize(c_n8, 12);
                else
                    d_num <= to_unsigned(131072, 24); d_den <= resize(c_wh, 12);
                end if;
            elsif d_run = '1' then
                if (d_rem(11 downto 0) & d_num(23)) >= ('0' & d_den) then
                    d_rem <= (d_rem(11 downto 0) & d_num(23)) - ('0' & d_den);
                    d_q <= d_q(22 downto 0) & '1';
                else
                    d_rem <= d_rem(11 downto 0) & d_num(23);
                    d_q <= d_q(22 downto 0) & '0';
                end if;
                d_num <= d_num(22 downto 0) & '0';
                d_cnt <= d_cnt + 1;
                if d_cnt = 23 then d_run <= '0'; end if;
            end if;

            if s_zone = '1' then
                case to_integer(s_zc) is
                    -- knob decodes (after the glide)
                    when 28 =>
                        c_n8 <= to_unsigned(512, 11) + resize(s_g2(12 downto 3), 11) + resize(s_g2(12 downto 4), 11);
                        z_m3 <= f_bm(unsigned(registers_in(2))); z_n3 <= not registers_in(2)(9);
                        c_f4 <= to_unsigned(307, 10) + resize(s_g4(12 downto 4), 10) + resize(s_g4(12 downto 6), 10);
                        -- Colour: 8 zones of 128 codes, latched 8 codes inside a zone; the two ends always select
                        -- the end zones; the transform code is the zone xor 4, so the centre zone is the palette
                        if unsigned(registers_in(4)) < 8 then c_k5z <= "100";
                        elsif unsigned(registers_in(4)) > 1015 then c_k5z <= "011";
                        elsif registers_in(4)(6 downto 3) /= "0000" and registers_in(4)(6 downto 3) /= "1111" then
                            c_k5z <= unsigned(registers_in(4)(9 downto 7)) xor "100";
                        end if;
                        -- the beam's x origin (SD shows the centre 1440 virtual px)
                        if s_xs = 4 then c_bx0 <= to_unsigned(480, 10); else c_bx0 <= (others => '0'); end if;
                    when 29 =>
                        -- the column phase at the beam's start: 8.5 columns - N8 / 512 (SD: - 3 N8 / 2048)
                        if s_xs = 4 then c_cph0 <= to_unsigned(8912896, 24) - resize(c_n8 & "0000000000", 24);
                        else c_cph0 <= to_unsigned(8912896, 24) - resize(c_n8 & "00000000000", 24); end if;
                    when 30 =>
                        if s_xs = 4 then c_cph0 <= c_cph0 - resize(c_n8 & "000000000", 24); end if;
                    when 60  =>                          -- column pitch (h units) and the tube width
                        c_ph16 <= d_q(14 downto 0);
                        c_ph   <= d_q(14 downto 4);
                    when 61  =>
                        v_t := resize(c_ph(10 downto 4), 16) + resize(c_ph(10 downto 6), 16) + resize(c_ph(10 downto 8), 16);
                        if v_t > 64 then c_wh <= to_unsigned(64, 7); else c_wh <= v_t(6 downto 0); end if;
                    when 62  => c_cap <= resize(c_ph(10 downto 1), 10) - shift_left(resize(c_wh, 10), 1);
                    when 96  => c_invw <= d_q(11 downto 0);
                    when 300 =>                          -- accumulators (once a field)
                        c_c0 <= c_r0 - shift_right(c_r0, 3) - shift_right(c_r0, 4);
                        if z_n3 = '1' then c_spin <= c_spin + unsigned(-signed(resize(c_sp, 26)));
                        else c_spin <= c_spin + resize(c_sp, 26); end if;
                        c_dacc <= c_dacc + 1;
                        c_lfo  <= c_lfo + 121;
                        if c_spre = 47 then
                            c_spre <= (others => '0'); c_seq <= c_seq + 1;
                        else
                            c_spre <= c_spre + 1;
                        end if;
                    when 301 => c_phs <= to_unsigned(304087, 20) + (c_dacc & "000000");
                    when others => null;
                end case;
            end if;

            -- tube width table (zc 400 ..): entry c = INV0[min(255, a32 c / 32)] x invw / 256, 24 clocks an entry
            i_ld <= '0'; iv_we <= '0';
            if s_zone = '0' then
                i_run <= '0';
            elsif s_zc = 400 then
                i_run <= '1'; i_c <= (others => '0'); i_s <= (others => '0'); i_vacc <= (others => '0');
            elsif i_run = '1' then
                case to_integer(i_s) is
                    when 0 =>
                        if i_vacc(13 downto 5) > 255 then ra_w <= (others => '1'); else ra_w <= i_vacc(12 downto 5); end if;
                    when 2 => i_ld <= '1';
                    when 21 =>
                        iv_we <= '1'; iv_wa <= i_c; iv_wd <= std_logic_vector(f_acc(19 downto 8));
                        i_vacc <= i_vacc + resize(c_a32, 14);
                    when others => null;
                end case;
                if i_s = 23 then
                    i_s <= (others => '0'); i_c <= i_c + 1;
                    if i_c = 31 then i_run <= '0'; end if;
                else
                    i_s <= i_s + 1;
                end if;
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
    -- screen (one pole, 1/32 per line; the state lives in the cell store), then
    -- slewed across by two one-pole filters (1/16 per pixel); then the knee
    -- and the camera gain: Lq = min(255, (lum - 55) G / 256).  All three filters
    -- decay, so none needs a resync.
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_d : signed(12 downto 0);
        variable v_e : signed(16 downto 0);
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
            -- 3: state += (cell average * 16 - state) / 32
            v_d := signed(resize(s_sum8 & '0', 13)) - signed(resize(s_old, 13));
            v_d := signed(resize(s_old, 13)) + shift_right(v_d, 5);
            s_new   <= unsigned(v_d(11 downto 0));
            s_wcell <= s_fcell;
            s_f2    <= s_f1;
            -- 4: write
            s_lb_we <= s_f2;
            s_lb_wa <= s_wcell;
            s_lb_wd <= "0000" & std_logic_vector(s_new);

            -- pixel side: the cell stream (the line above's state), two slews across
            s_lv <= unsigned(s_lb_q(11 downto 0));
            v_e  := signed(resize(s_lv & "0000", 17)) - signed(resize(s_h1, 17));
            v_e  := signed(resize(s_h1, 17)) + shift_right(v_e, 4);
            s_h1 <= unsigned(v_e(15 downto 0));
            v_e  := signed(resize(s_h1, 17)) - signed(resize(s_h2, 17));
            v_e  := signed(resize(s_h2, 17)) + shift_right(v_e, 4);
            s_h2 <= unsigned(v_e(15 downto 0));
            -- knee and gain
            if s_h2(15 downto 8) > 55 then l_d <= s_h2(15 downto 8) - 55; else l_d <= (others => '0'); end if;
            l_p <= l_d * c_gk;
            if l_p(17 downto 16) /= "00" then l_q <= (others => '1'); else l_q <= l_p(15 downto 8); end if;
            l_q2 <= l_q;
            -- the hatch threshold: max(5, 16 - Lq / 16)
            if l_q(7 downto 4) > 11 then l_thr <= to_unsigned(5, 5);
            else l_thr <= resize(to_unsigned(16, 6) - resize(l_q(7 downto 4), 6), 5); end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- Line engine: kicked at each line start (and once in the zone for line 0), it computes the NEXT line's
    -- nine column records into the other bank of the column store, 32 clocks a column, on one pipelined
    -- 14 x 12 multiplier (result 3 clocks after the operands are set).  ROM data arrive 2 clocks after the
    -- address and are copied before use.
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_t   : unsigned(25 downto 0);
        variable v_a   : unsigned(9 downto 0);
        variable v_s   : signed(23 downto 0);
        variable v_x   : signed(12 downto 0);
        variable v_d   : signed(14 downto 0);
        variable v_r   : unsigned(10 downto 0);
        variable v_u   : unsigned(3 downto 0);
        variable v_m   : signed(14 downto 0);
        variable v_c   : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- multiplier: signed 12 x signed 12, b split into an unsigned low and a signed high part
            me_pl <= me_a * signed('0' & std_logic_vector(me_b(5 downto 0)));
            me_ph <= me_a * me_b(11 downto 6);
            me_r  <= resize(me_pl, 24) + shift_left(resize(me_ph, 24), 6);
            -- sine ROM: one fold at the address, one sign at the data (data of the address set at step k is in
            -- e_sv during step k + 3)
            if e_tsel = '1' then ra_e <= e_tt; else ra_e <= f_fold(e_ang); end if;
            e_ng <= e_ng(0) & e_ang(9);
            if e_ng(1) = '1' then e_sv <= -signed(resize(unsigned(ra_q(10 downto 0)), 12));
            else e_sv <= signed(resize(unsigned(ra_q(10 downto 0)), 12)); end if;

            cr_we <= '0';
            e_tsel <= '0';
            e_kz <= '0';
            if s_zone = '1' and s_zc = 3100 then e_kz <= '1'; end if;
            if e_kz = '1' or g_start = '1' then
                if e_kz = '1' then
                    e_bank <= '0'; p_bank <= '1';
                    e_vy <= (others => '0');
                    v_t := c_spin;
                else
                    e_bank <= not e_bank; p_bank <= not p_bank;
                    e_vy <= e_vy + resize(s_ys, 20);
                    v_t := e_thl + resize(c_dth, 26);
                end if;
                e_thl  <= v_t;
                e_thc  <= v_t - shift_left(resize(c_phs, 26), 2);
                e_xc16 <= to_signed(30720, 19) - signed(resize(shift_left(resize(c_ph16, 17), 2), 19));
                e_lacc <= c_lfo;
                e_hj   <= to_unsigned(45, 8);
                e_j <= (others => '0'); e_st <= (others => '0'); e_run <= '1';
            elsif e_run = '1' then
                if e_st = 25 then
                    e_st   <= (others => '0');
                    e_thc  <= e_thc + resize(c_phs, 26);
                    e_xc16 <= e_xc16 + signed(resize(c_ph16, 19));
                    e_lacc <= e_lacc + 15073;
                    e_hj   <= e_hj + 91;
                    e_j    <= e_j + 1;
                    if e_j = 8 then e_run <= '0'; end if;
                else
                    e_st <= e_st + 1;
                end if;
            end if;

            if e_run = '1' then
                case to_integer(e_st) is
                    when 0 =>
                        if s_stag = '1' and e_j(0) = '1' then
                            e_th <= e_thc + to_unsigned(524288, 26); e_mir <= '1';
                        else
                            e_th <= e_thc; e_mir <= '0';
                        end if;
                        e_xc <= resize(shift_right(e_xc16, 4), 15) + 512;
                        cm_ra <= e_bank & e_j;
                    when 1 =>
                        e_ang <= e_th(19 downto 10);
                        e_thb <= e_th(19 downto 0) + c_dl;
                        if s_lad = '1' then e_thr <= shift_left(e_th, 2) + e_th;
                        else e_thr <= shift_left(e_th, 3) + shift_left(e_th, 1); end if;
                        -- the fork: the field's depth + a triangle LFO per column (+-64 lines)
                        if e_lacc(15) = '1' then v_x := signed(resize(not e_lacc(14 downto 8), 13));
                        else v_x := signed(resize(e_lacc(14 downto 8), 13)); end if;
                        e_yf <= resize(c_yfb, 13) + v_x - 64;
                    when 2 =>
                        e_ang <= e_th(19 downto 10) + 256;
                        e_la <= unsigned(cm_q);
                        e_dy <= e_yf - signed(resize(e_vy(19 downto 8), 13));
                    when 3 =>
                        e_ang <= e_thb(19 downto 10);
                        me_a <= signed(resize(c_c0, 12)); me_b <= signed(resize(e_la, 12));
                        e_tri5 <= f_tri5(e_thr(19 downto 14));
                        e_trid <= f_tri5((not e_thr(18)) & e_thr(17 downto 13));
                        e_xh <= resize(e_thr(25 downto 20), 8) + c_seq;
                    when 4 =>
                        e_ang <= e_thb(19 downto 10) + 256;
                        if e_dy > 0 then me_a <= resize(e_dy, 12); else me_a <= (others => '0'); end if;
                        me_b <= signed(resize(c_gu, 12));
                        e_sd <= C_HX_SHD(to_integer(s_lad & e_tri5));
                        e_a1 <= e_xh xor (e_xh(4 downto 0) & "000");
                    when 5 =>
                        e_sina <= e_sv;
                        e_a2 <= e_a1 + e_hj;
                    when 6 =>
                        e_cosa <= e_sv;
                        v_s := me_r;
                        v_r := resize(c_r0, 11) + resize(unsigned(v_s(17 downto 8)), 11);
                        if v_r > resize(c_cap, 11) then e_r <= c_cap; else e_r <= v_r(9 downto 0); end if;
                        e_a3 <= e_a2 xor (e_a2(2 downto 0) & e_a2(7 downto 3));
                    when 7 =>
                        e_sinb <= e_sv;
                        v_s := me_r;
                        if v_s(23 downto 16) /= 0 then e_tt <= (others => '1');
                        else e_tt <= unsigned(v_s(15 downto 8)); end if;
                        if e_cosa(11) = '1' then iv_ra <= unsigned(not e_cosa(10 downto 6));
                        else iv_ra <= unsigned(e_cosa(10 downto 6)); end if;
                        e_base <= e_a3(3 downto 2) xor e_a3(7 downto 6);
                    when 8 =>
                        e_cosb <= e_sv;
                        e_tsel <= '1';
                    when 9 =>
                        if e_cosb(11) = '1' then iv_ra <= unsigned(not e_cosb(10 downto 6));
                        else iv_ra <= unsigned(e_cosb(10 downto 6)); end if;
                    when 10 =>
                        e_inva <= unsigned(iv_q(11 downto 4));
                    when 11 =>
                        e_u8 <= unsigned(ra_q(27 downto 20));
                        e_invb <= unsigned(iv_q(11 downto 4));
                    when 12 =>
                        e_v8 <= shift_right(e_u8, 2) + shift_right(e_u8, 3) + shift_right(e_u8, 4);
                        v_d := resize(e_cosa, 15) - resize(e_cosb, 15) - signed(resize(e_u8 & "00000", 15));
                        e_front <= not v_d(14);
                        -- depth: (cos + 2048 + 512 x line parity) >> 10, at most 3 (cos + 2048 = the offset-binary cos)
                        -- depth: (cos + 2048) >> 9 = the offset-binary cos's top 3 bits (the pixel path dithers it to 2)
                        e_depa <= (not e_cosa(11)) & unsigned(e_cosa(10 downto 9));
                        e_depb <= (not e_cosb(11)) & unsigned(e_cosb(10 downto 9));
                        v_m := resize(e_cosa, 15) + resize(e_cosb, 15) + 4096;
                        if v_m(14 downto 11) > 3 then e_rdm <= "11"; else e_rdm <= unsigned(v_m(12 downto 11)); end if;
                    when 13 =>
                        me_a <= signed(resize(e_r, 12)); me_b <= signed(resize(e_v8, 12));
                    when 16 =>
                        v_s := me_r;
                        e_rs <= e_r - unsigned(v_s(17 downto 8));
                    when 17 =>
                        e_smax <= c_cap - e_rs;
                        me_a <= signed(resize(e_rs, 12)); me_b <= e_sina;
                    when 18 =>
                        me_a <= signed(resize(e_rs, 12)); me_b <= e_sinb;
                    when 19 =>
                        me_a <= signed(resize(e_smax, 12)); me_b <= signed(resize(e_u8, 12));
                    when 20 =>
                        e_xa <= resize(shift_right(me_r, 11), 13);
                    when 21 =>
                        e_xb <= resize(shift_right(me_r, 11), 13);
                        e_dab <= resize(shift_right(me_r, 11), 13) - e_xa;
                    when 22 =>
                        v_s := me_r;
                        e_s <= unsigned(v_s(17 downto 8));
                        if e_dab(12) = '1' then e_half <= unsigned(resize(shift_right(-e_dab, 1), 10)); e_dir <= e_mir;
                        else e_half <= unsigned(resize(shift_right(e_dab, 1), 10)); e_dir <= not e_mir; end if;
                    when 23 =>
                        e_pa <= e_xa - signed(resize(e_s, 13));
                        e_pb <= e_xb + signed(resize(e_s, 13));
                    when 24 =>
                        if e_mir = '1' then
                            e_xap <= e_xc - resize(e_pa, 15); e_xbp <= e_xc - resize(e_pb, 15);
                        else
                            e_xap <= e_xc + resize(e_pa, 15); e_xbp <= e_xc + resize(e_pb, 15);
                        end if;
                    when 25 =>
                        cr_we <= '1'; cr_wa <= e_bank & e_j;     -- written next clock (the fields below hold)
                    when others => null;
                end case;
            end if;
        end if;
    end process p_line;

    -- the column record (80 bits): 79..72 spare, 71..68 hatch phase, 67..66 bar depth, 65 dir, 64..63 base,
    -- 62..60 shade, 59 bar on, 58..56 depth B, 55..53 depth A, 52 front, 51..42 half-bar, 41..34 invB, 33..26 invA,
    -- 25..13 xB, 12..0 xA (positions + 512, h units)
    cr_wd <= x"00" & std_logic_vector(e_trid(4 downto 1)) & std_logic_vector(e_rdm) & e_dir & std_logic_vector(e_base)
             & std_logic_vector(e_sd(2 downto 0)) & (e_sd(3) and not s_boff) & std_logic_vector(e_depb)
             & std_logic_vector(e_depa) & e_front & std_logic_vector(e_half) & std_logic_vector(e_invb)
             & std_logic_vector(e_inva) & std_logic_vector(f_clamp13(e_xbp)) & std_logic_vector(f_clamp13(e_xap));

    -- camera column store: the axis samples (pixel side, the line's bank) or the zone's clear
    cm_we <= '1' when (s_zone = '1' and s_zc >= 900 and s_zc < 932) or (s_zone = '0' and p_ax2 = '1') else '0';
    cm_wa <= s_zc(4 downto 0) when s_zone = '1' else p_bank & p_sl2;
    cm_wd <= (others => '0') when s_zone = '1' else std_logic_vector(l_q2);

    ---------------------------------------------------------------------------
    -- Beam (stage 1): virtual x in h units and the column phase (Q20 columns, column = integer part - 4)
    ---------------------------------------------------------------------------
    p_beam : process(clk)
    begin
        if rising_edge(clk) then
            if g_start = '1' then
                b_x <= resize(c_bx0, 13); b_c <= c_cph0; b_pf <= '1'; b_par <= '0';
            elsif g_avid = '1' then
                b_x <= b_x + s_xs; b_c <= b_c + c_inc;
                b_pf <= b_c(19); b_ps <= b_c(23 downto 20); b_par <= not b_par;
            end if;
        end if;
    end process p_beam;

    ---------------------------------------------------------------------------
    -- Pixel path (stage 1 = beam values of the pixel)
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_d   : signed(14 downto 0);
        variable v_q   : unsigned(15 downto 0);
        variable v_t   : std_logic_vector(31 downto 0);
        variable v_b   : signed(13 downto 0);
        variable v_u, v_v : unsigned(9 downto 0);
        variable v_e   : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            -- 2: column store address (this line's bank, slot = column phase - 4); the axis crossing
            cr_ra <= p_bank & (b_c(23 downto 20) - 4);
            p2_x <= b_x;
            if b_c(19) = '1' and b_pf = '0' and b_c(23 downto 20) = b_ps then p_ax2 <= g_avid; else p_ax2 <= '0'; end if;
            p_sl2 <= b_c(23 downto 20) - 4;
            p_pp(2) <= (s_stag and b_c(20)) & b_par;
            for k in 3 to 5 loop p_pp(k) <= p_pp(k - 1); end loop;
            -- 3: column store (EBR)
            p3_x <= p2_x;
            -- 4: fabric copy
            p4_c <= cr_q; p4_x <= p3_x;
            -- 5: distances to strand A and strand B (h units)
            v_d := signed(resize(p4_x, 15)) + 512;
            p5_da <= v_d - signed(resize(unsigned(p4_c(12 downto 0)), 15));
            p5_db <= v_d - signed(resize(unsigned(p4_c(25 downto 13)), 15));
            p5_c <= p4_c(71 downto 42);
            p5_iva <= unsigned(p4_c(33 downto 26)); p5_ivb <= unsigned(p4_c(41 downto 34));
            -- 6: |d| / 2 (saturated at 255) and signs ; the half-bar windows: stub A: dir ? 0 <= dA : dA <= 0, and
            --    |dA| < half ; stub B: dir ? dB <= 0 : 0 <= dB, and |dB| < half
            if p5_da < 0 then v_d := -p5_da; else v_d := p5_da; end if;
            if v_d > 509 then p6_ada <= (others => '1'); else p6_ada <= unsigned(v_d(8 downto 1)); end if;
            if p5_c(59) = '1' and v_d < signed(resize(unsigned(p5_c(51 downto 42)), 15))
               and ((p5_c(65) = '1' and p5_da(14) = '0') or (p5_c(65) = '0' and p5_da <= 0)) then p6_sta <= '1';
            else p6_sta <= '0'; end if;
            if p5_db < 0 then v_d := -p5_db; else v_d := p5_db; end if;
            if v_d > 509 then p6_adb <= (others => '1'); else p6_adb <= unsigned(v_d(8 downto 1)); end if;
            if p5_c(59) = '1' and v_d < signed(resize(unsigned(p5_c(51 downto 42)), 15))
               and ((p5_c(65) = '1' and p5_db <= 0) or (p5_c(65) = '0' and p5_db(14) = '0')) then p6_stb <= '1';
            else p6_stb <= '0'; end if;
            p6_sga <= p5_da(14); p6_sgb <= p5_db(14);
            p6_iva <= p5_iva; p6_ivb <= p5_ivb;
            p_cf(6) <= p5_c(71 downto 52);
            for k in 7 to 9 loop p_cf(k) <= p_cf(k - 1); end loop;
            p_td(6) <= unsigned(p5_c(71 downto 68));
            for k in 7 to 13 loop p_td(k) <= p_td(k - 1); end loop;
            -- 7: |d| x inv, as partial products (and the saturation flags)
            p7_al <= p6_ada * p6_iva(3 downto 0); p7_ah <= p6_ada * p6_iva(7 downto 4);
            p7_bl <= p6_adb * p6_ivb(3 downto 0); p7_bh <= p6_adb * p6_ivb(7 downto 4);
            if p6_ada = 255 then p7_sa <= '1'; else p7_sa <= '0'; end if;
            if p6_adb = 255 then p7_sb <= '1'; else p7_sb <= '0'; end if;
            p_fl(7) <= p6_pp & p6_sga & p6_sgb & p6_sta & p6_stb;
            p6_pp <= p_pp(5);
            p_fl(8) <= p_fl(7); p_fl(9) <= p_fl(8);
            -- 8: q = |d| / half-width (Q8, 256 = the tube's edge), saturated at 511
            v_q := resize(p7_al, 16) + shift_left(resize(p7_ah, 16), 4);
            if p7_sa = '1' or v_q(15 downto 13) /= "000" then p8_qa <= (others => '1'); else p8_qa <= v_q(12 downto 4); end if;
            v_q := resize(p7_bl, 16) + shift_left(resize(p7_bh, 16), 4);
            if p7_sb = '1' or v_q(15 downto 13) /= "000" then p8_qb <= (others => '1'); else p8_qb <= v_q(12 downto 4); end if;
            -- 9: inside / signed profile / glow per strand (glow out to q = 2: level 7 - q(7 .. 5))
            p9_ina <= not p8_qa(8); p9_inb <= not p8_qb(8);
            p9_qsa <= p_fl(8)(3) & p8_qa(7 downto 5); p9_qsb <= p_fl(8)(2) & p8_qb(7 downto 5);
            if p8_qa /= 511 then p9_gla <= '1'; else p9_gla <= '0'; end if;
            if p8_qb /= 511 then p9_glb <= '1'; else p9_glb <= '0'; end if;
            p9_lva <= not p8_qa(7 downto 5); p9_lvb <= not p8_qb(7 downto 5);
            if p8_qa <= p8_qb then p9_usa <= '1'; else p9_usa <= '0'; end if;
            -- depth: (3-bit depth + pixel parity) / 2, at most 3 (the output filters average the dither)
            v_e := ('0' & unsigned(p_cf(8)(3 downto 1))) + ("000" & p_fl(8)(4));
            if v_e(3) = '1' then p9_da <= "11"; else p9_da <= v_e(2 downto 1); end if;
            v_e := ('0' & unsigned(p_cf(8)(6 downto 4))) + ("000" & p_fl(8)(4));
            if v_e(3) = '1' then p9_db <= "11"; else p9_db <= v_e(2 downto 1); end if;
            -- 10: the element and its colour address: front strand > half-bar B > half-bar A > back strand >
            --     glow > ground.  Record bits (p_cf index = bit - 52): 67..66 bar depth, 64..63 base, 62..60 shade,
            --     58..56 depth B, 55..53 depth A, 52 front
            p10_g <= '0';
            if (p_cf(9)(0) = '1' and p9_ina = '1') or (p_cf(9)(0) = '0' and p9_inb = '1') then
                if p_cf(9)(0) = '1' then
                    ct_rp <= unsigned'('0' & p_fl(9)(5) & '0' & p9_da & p9_qsa);
                else
                    ct_rp <= unsigned'('0' & p_fl(9)(5) & '1' & p9_db & p9_qsb);
                end if;
            elsif p_fl(9)(0) = '1' then
                ct_rp <= to_unsigned(320, 9) + ((unsigned(p_cf(9)(12 downto 11)) xor "01") & unsigned(p_cf(9)(10 downto 8))
                                                & unsigned(p_cf(9)(15 downto 14)));
            elsif p_fl(9)(1) = '1' then
                ct_rp <= to_unsigned(320, 9) + (unsigned(p_cf(9)(12 downto 11)) & unsigned(p_cf(9)(10 downto 8))
                                                & unsigned(p_cf(9)(15 downto 14)));
            elsif (p_cf(9)(0) = '1' and p9_inb = '1') or (p_cf(9)(0) = '0' and p9_ina = '1') then
                if p_cf(9)(0) = '1' then
                    ct_rp <= unsigned'('0' & p_fl(9)(5) & '1' & p9_db & p9_qsb);
                else
                    ct_rp <= unsigned'('0' & p_fl(9)(5) & '0' & p9_da & p9_qsa);
                end if;
            elsif p9_gla = '1' or p9_glb = '1' then
                if p9_usa = '1' then
                    ct_rp <= unsigned'("100" & p_fl(9)(5) & '0' & p9_da(1) & p9_lva);
                else
                    ct_rp <= unsigned'("100" & p_fl(9)(5) & '1' & p9_db(1) & p9_lvb);
                end if;
            else
                p10_g <= '1';
            end if;
            -- 11: colour ROM (EBR)
            p11_g <= p10_g;
            -- 12: fabric copy with the Colour transform (swap U / V, invert U, invert V), or the ground
            if p11_g = '1' then
                p12_y <= unsigned(c_gnd(31 downto 22)); p12_u <= unsigned(c_gnd(21 downto 12)); p12_v <= unsigned(c_gnd(11 downto 2));
            else
                v_u := unsigned(ct_q(21 downto 12)); v_v := unsigned(ct_q(11 downto 2));
                if c_k5z(0) = '1' then v_u := unsigned(ct_q(11 downto 2)); v_v := unsigned(ct_q(21 downto 12)); end if;
                if c_k5z(1) = '1' then v_u := not v_u; end if;
                if c_k5z(2) = '1' then v_v := not v_v; end if;
                p12_y <= unsigned(ct_q(31 downto 22)); p12_u <= v_u; p12_v <= v_v;
            end if;
            -- 13: the camera fade: towards the hatch tint (where the leaked pulse train is on) or the ground
            if s_boff = '0' and resize(p_td(12), 5) > l_thr then v_t := c_tint; else v_t := c_gnd; end if;
            p13_dy <= signed(resize(unsigned(v_t(31 downto 22)), 11)) - signed(resize(p12_y, 11));
            p13_du <= signed(resize(unsigned(v_t(21 downto 12)), 11)) - signed(resize(p12_u, 11));
            p13_dv <= signed(resize(unsigned(v_t(11 downto 2)), 11)) - signed(resize(p12_v, 11));
            p13_by <= p12_y; p13_bu <= p12_u; p13_bv <= p12_v;
            p13_a <= l_q(7 downto 6);
            -- 14: base + (target - base) a / 4 ; black off the generated avid
            if s_gav_sr(11) = '0' then
                s_y14 <= C_KY; s_u14 <= C_KU; s_v14 <= C_KV;
            else
                v_b := (others => '0');
                if p13_a(1) = '1' then v_b := shift_left(resize(p13_dy, 14), 1); end if;
                if p13_a(0) = '1' then v_b := v_b + resize(p13_dy, 14); end if;
                v_b := signed(resize(p13_by, 14)) + shift_right(v_b, 2); s_y14 <= unsigned(v_b(9 downto 0));
                v_b := (others => '0');
                if p13_a(1) = '1' then v_b := shift_left(resize(p13_du, 14), 1); end if;
                if p13_a(0) = '1' then v_b := v_b + resize(p13_du, 14); end if;
                v_b := signed(resize(p13_bu, 14)) + shift_right(v_b, 2); s_u14 <= unsigned(v_b(9 downto 0));
                v_b := (others => '0');
                if p13_a(1) = '1' then v_b := shift_left(resize(p13_dv, 14), 1); end if;
                if p13_a(0) = '1' then v_b := v_b + resize(p13_dv, 14); end if;
                v_b := signed(resize(p13_bv, 14)) + shift_right(v_b, 2); s_v14 <= unsigned(v_b(9 downto 0));
            end if;
            s_bah <= s_bah(6 downto 0) & s_gav_sr(11);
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
            da(to_integer(s_dp)) <= std_logic_vector(s_u14(9 downto 2)) & std_logic_vector(s_v14(9 downto 2));
            s_fa <= s_qa;                               -- = the box inputs 8 pixels back
        end if;
    end process p_dl;

    ---------------------------------------------------------------------------
    -- Output conditioning: U and V (8-bit) through a [1 2 2 2 2 2 2 2 1]/16 box (two adjacent 8-sums; the HD
    -- HDMI bar fix), luma [1 2 1]/4 at the same delay, luma 13/16, and the blanking gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_sc : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
        variable v_y  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- The running 8-sums snap back to the black (the box's off-avid input) once 8 blank samples are in,
            -- so a glitched sample can't offset the colours for good.
            -- chroma box: stage 15 sums, stage 16 output (8-bit samples, two adjacent 8-sums)
            if s_bah = "00000000" then
                s_bau <= C_KU(9 downto 2) & "000"; s_bav <= C_KV(9 downto 2) & "000";
            else
                s_bau <= s_bau + s_u14(9 downto 2) - unsigned(s_fa(15 downto 8));
                s_bav <= s_bav + s_v14(9 downto 2) - unsigned(s_fa(7 downto 0));
            end if;
            s_baud <= s_bau; s_bavd <= s_bav;
            v_sc := resize(s_bau, 12) + s_baud; s_u16 <= v_sc(11 downto 2);
            v_sc := resize(s_bav, 12) + s_bavd; s_v16 <= v_sc(11 downto 2);
            -- luma [1 2 1]/4 centred on the box (inputs 3, 4 and 5 back): stage 15 the outer pair, stage 16 the sum
            s_ld(1) <= s_y14;
            for k in 2 to 5 loop s_ld(k) <= s_ld(k - 1); end loop;
            s_ya <= resize(s_ld(3), 11) + resize(s_ld(5), 11) + 2;
            s_yb <= s_ld(4);
            v_y := resize(s_ya, 12) + shift_left(resize(s_yb, 12), 1);
            s_y16 <= v_y(11 downto 2);
            -- 17: luma 13/16 and the blanking gate
            if s_y16 > 64 then v_dl := s_y16 - 64; else v_dl := (others => '0'); end if;
            if s_gav_sr(C_LAT - 2) = '1' then
                s_y17 <= s_y16 - shift_right(v_dl, 3) - shift_right(v_dl, 4); s_u17 <= s_u16; s_v17 <= s_v16;
            else
                s_y17 <= to_unsigned(64, 10); s_u17 <= to_unsigned(512, 10); s_v17 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y17);
    data_out.u       <= std_logic_vector(s_u17);
    data_out.v       <= std_logic_vector(s_v17);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_sr(C_LAT - 1);
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture helix;
