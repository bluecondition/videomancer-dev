-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Sonogram v0.1.0 -- Patchbay: a scrolling spectrogram of an invented melody.
--
-- The patch:
--   clock (scroll ramp, K1 Tempo) -> 16-step shift-register sequencer, mutated by a noise source (one step re-rolled
--   per bar) -> slew limiter (P12 Glide) -> VCO pitch (K2 Pitch); sine LFO -> VCO (K4 Vibrato)
--   V ramp -> exponential converter (S7 Log) or straight (Linear) -> the row's frequency
--   row frequency - VCO pitch -> bank of window comparators on the harmonics k = 1 .. 13 (K3 Harmonics: count and
--   slope; S10 Look: Heat = soft filled peaks, Lines = thin traces) -> x a formant band-pass (slow LFO)
--   S8 Voice: Chord = two more VCOs a third and a fifth up
--   noise source -> VCAs gated by the sequencer's drum steps -> kick (low), snare (full height) and hat (high) smears (S9)
--   camera luma (8-px cells, slewed) -> energy mixer (K6; S11 Osc lattice) -> heat colouriser (K5 Colour rotation)
--
--   K1  Tempo      bipolar, square law, +-8 deadband: scroll speed (right = time forward); centre = frozen
--   K2  Pitch      transpose the melody, +-1.5 octaves
--   K3  Harmonics  overtone count and slope: a pure tone .. a rich buzz
--   K4  Vibrato    vibrato depth (3 cycles a note, growing over the note)
--   K5  Colour     heat colouriser rotation
--   K6  Camera     camera / Osc energy into the spectrogram, 0 .. 100 %
--   S7  Scale      Log / Linear frequency axis
--   S8  Voice      Single / Chord
--   S9  Drums      Off / On
--   S10 Look       Heat / Lines
--   S11 Source     Video / Osc
--   P12 GLIDE      0 % = crisp steps with gaps .. 50 % = swoops .. 100 % = continuous slides with arcs and deep vibrato
--
-- Engine: vblank-zone sequencer (glides, one serial multiplier, the shift register's step generation into a small
-- block RAM), the harmonic-table writer (three copies of a 1024-entry energy table per field) and the pitch writer
-- (the melody's pitch for every 2 virtual px of the screen per field, on one shared pipelined multiplier); a per-line
-- engine (the row's log frequency, formant, decay rate, drum bands, noise row key); an 18-stage pixel path (time
-- beam and column -> pitch -> three table look-ups -> energy -> drums -> camera -> colouriser).  Virtual 1080-line
-- coordinates.  Generated avid; output conditioning (Y, U and V through two [1 2 2 2 2 2 2 2 1]/16 boxes, luma 13/16,
-- a vertical [1 1]/2 with the line above) before the blanking gate.  Colours in the hardware convention (u = Cr).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.sonogram_pkg.all;
use work.all;

architecture sonogram of program_top is
    constant C_LAT : integer := 24;   -- = processing_delay_clks
    constant OFS   : integer := 4;    -- pixel path end (stage 18) - the shell's (stage 14)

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
    -- 155 x (ys / 2) and 155 x ys: the Log row DDA's start and step (Ly = 1310 - (155 y_q8) >> 15)
    function f_p0(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(88195, 27);
            when 4          => return to_unsigned(44640, 27);
            when 8          => return to_unsigned(74400, 27);
            when 12         => return to_unsigned(37200, 27);
            when 5 | 6 | 14 => return to_unsigned(29760, 27);
            when 1 | 2 | 10 => return to_unsigned(39680, 27);
            when others     => return to_unsigned(19840, 27);
        end case;
    end function;
    function f_ps(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(176390, 27);
            when 4          => return to_unsigned(89280, 27);
            when 8          => return to_unsigned(148800, 27);
            when 12         => return to_unsigned(74400, 27);
            when 5 | 6 | 14 => return to_unsigned(59520, 27);
            when 1 | 2 | 10 => return to_unsigned(79360, 27);
            when others     => return to_unsigned(39680, 27);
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
    -- camera gamma (a three-segment log-like curve): 0 .. 239 -> 0 .. 248
    function f_gam(x : unsigned(7 downto 0)) return unsigned is
        variable v_t : unsigned(7 downto 0);
    begin
        if x < 40 then
            return shift_left(x, 1);
        elsif x < 120 then
            return x + 40;
        else
            v_t := x - 120;
            return to_unsigned(160, 8) + shift_right(v_t, 1) + shift_right(v_t, 2);
        end if;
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
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_lav, s_f1, s_f2 : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal s_cur, s_old, s_new : unsigned(11 downto 0) := (others => '0');
    signal s_lv    : unsigned(11 downto 0) := (others => '0');
    signal s_h1, s_h2 : unsigned(15 downto 0) := (others => '0');
    signal s_gx    : unsigned(7 downto 0) := (others => '0');
    signal s_cam   : unsigned(7 downto 0) := (others => '0');

    -- harmonic energy tables (two copies, one per voice), rewritten every field in the zone
    type t_tab is array (0 to 1023) of std_logic_vector(7 downto 0);
    signal tab1, tab2 : t_tab := (others => (others => '0'));
    attribute no_rw_check of tab1 : signal is true;
    attribute no_rw_check of tab2 : signal is true;
    signal r_t1a, r_t2a : unsigned(9 downto 0) := (others => '0');
    signal r_t1q, r_t2q : std_logic_vector(7 downto 0) := (others => '0');
    signal wt_we : std_logic := '0';
    signal wt_a  : unsigned(9 downto 0) := (others => '0');
    signal wt_d  : std_logic_vector(7 downto 0) := (others => '0');

    -- the pitch table: per field, one entry per 2 virtual px: [12:0] pitch - 100 (signed), [13] the chord's minor third
    type t_lft is array (0 to 1023) of std_logic_vector(15 downto 0);
    signal lft : t_lft := (others => (others => '0'));
    attribute no_rw_check of lft : signal is true;
    signal r_lf_a : unsigned(9 downto 0) := (others => '0');
    signal r_lf_q : std_logic_vector(15 downto 0) := (others => '0');
    signal x_we   : std_logic := '0';
    signal x_wa   : unsigned(9 downto 0) := (others => '0');
    signal x_wd   : std_logic_vector(15 downto 0) := (others => '0');

    -- the shift register (64 steps of degree), written and read only in the zone
    type t_sq is array (0 to 255) of std_logic_vector(15 downto 0);
    function f_sqinit return t_sq is
        variable v : t_sq;
    begin
        for i in 0 to 255 loop v(i) := C_SG_SEQ(i); end loop;
        return v;
    end function;
    signal seqm : t_sq := f_sqinit;
    attribute no_rw_check of seqm : signal is true;
    signal r_sq_a : unsigned(7 downto 0) := (others => '0');
    signal r_sq_q : std_logic_vector(15 downto 0) := (others => '0');
    signal sq_we  : std_logic := '0';
    signal sq_wa  : unsigned(7 downto 0) := (others => '0');
    signal sq_wd  : std_logic_vector(15 downto 0) := (others => '0');

    -- ROMs (registered address and data)
    signal r_pal_a, r_phi_a : unsigned(7 downto 0) := (others => '0');
    signal r_pal_q : std_logic_vector(31 downto 0) := (others => '0');
    signal r_phi_q : std_logic_vector(15 downto 0) := (others => '0');
    signal r_ea_a, r_lp_a : unsigned(8 downto 0) := (others => '0');
    signal r_ea_q, r_lp_q : std_logic_vector(7 downto 0) := (others => '0');

    -- output filter stores (as the shell)
    type t_dl is array (0 to 15) of std_logic_vector(31 downto 0);
    signal da, db : t_dl := (others => (others => '0'));
    attribute no_rw_check of da : signal is true;
    attribute no_rw_check of db : signal is true;
    signal s_dp : unsigned(3 downto 0) := to_unsigned(0, 4);
    signal s_dr : unsigned(3 downto 0) := to_unsigned(10, 4);
    signal s_qa, s_qb, s_fa, s_fb : std_logic_vector(31 downto 0) := (others => '0');
    type t_vy is array (0 to 1023) of std_logic_vector(7 downto 0);
    type t_vc is array (0 to 511) of std_logic_vector(15 downto 0);
    signal vy : t_vy := (others => x"18");
    signal vc : t_vc := (others => x"8080");
    attribute no_rw_check of vy : signal is true;
    attribute no_rw_check of vc : signal is true;
    signal v_k17, v_k19 : unsigned(10 downto 0) := (others => '0');
    signal v_qy, v_fy, v_wyd : std_logic_vector(7 downto 0) := x"18";
    signal v_qc, v_fc, v_wcd : std_logic_vector(15 downto 0) := x"8080";
    signal v_wya : unsigned(9 downto 0) := (others => '0');
    signal v_wca : unsigned(8 downto 0) := (others => '0');
    signal v_wye, v_wce : std_logic := '0';
    signal v_py, v_pu, v_pv : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- oscillator source (Source = Osc): 2-D triangle lattice, 640 x 540 virtual px, drifting
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    signal s_osh  : unsigned(7 downto 0) := (others => '0');

    -- timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ysr  : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_p0, s_ps : unsigned(26 downto 0) := (others => '0');
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(11 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- knobs: glided (Q3), switches
    signal s_g2 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g3 : unsigned(12 downto 0) := to_unsigned(560 * 8, 13);
    signal s_g4 : unsigned(12 downto 0) := to_unsigned(420 * 8, 13);
    signal s_g5 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g6 : unsigned(12 downto 0) := to_unsigned(1023 * 8, 13);
    signal s_gp : unsigned(12 downto 0) := to_unsigned(420 * 8, 13);
    signal s_gm : unsigned(12 downto 0) := (others => '0');
    signal s_gd : signed(14 downto 0) := (others => '0');
    signal s_gr : unsigned(9 downto 0) := (others => '0');
    signal s_scale, s_voice, s_drums, s_look, s_src : std_logic := '0';
    signal z_gp  : std_logic_vector(1 downto 0) := "00";
    signal z_gc  : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';

    -- per-field values
    signal z_lfo : unsigned(10 downto 0) := (others => '0');
    signal z_d1  : unsigned(8 downto 0) := (others => '0');
    signal z_n1  : std_logic := '0';
    signal z_fm, z_bm, z_rm : unsigned(9 downto 0) := (others => '0');
    signal z_fn, z_bn, z_rn : std_logic := '0';
    signal z_n50a : unsigned(9 downto 0) := (others => '0');
    signal z_g5x : unsigned(11 downto 0) := (others => '0');
    signal z_sq3, z_sq4, z_q : unsigned(19 downto 0) := (others => '0');
    signal z_sig : unsigned(7 downto 0) := (others => '0');
    signal z_ex  : unsigned(3 downto 0) := (others => '0');
    signal c_sq  : unsigned(7 downto 0) := to_unsigned(28, 8);
    signal c_n50 : unsigned(9 downto 0) := to_unsigned(400, 10);
    signal c_dv  : unsigned(5 downto 0) := (others => '0');
    signal c_arc : unsigned(7 downto 0) := (others => '0');
    signal c_gapq : unsigned(7 downto 0) := (others => '0');
    signal c_invg : unsigned(10 downto 0) := to_unsigned(16, 11);
    signal c_bb  : signed(11 downto 0) := to_signed(50, 12);
    signal c_rot : signed(9 downto 0) := (others => '0');
    signal c_lf  : signed(11 downto 0) := to_signed(832, 12);
    signal c_inc : unsigned(13 downto 0) := to_unsigned(6554, 14);
    signal c_tp  : unsigned(17 downto 0) := (others => '0');
    signal z_t   : unsigned(31 downto 0) := to_unsigned(24 * 1048576, 32);
    signal z_fs, z_fsp : unsigned(11 downto 0) := (others => '0');
    signal z_fi  : unsigned(4 downto 0) := (others => '0');
    signal z_ff  : unsigned(1 downto 0) := (others => '0');
    signal z_frun : std_logic := '0';
    signal z_slot0, z_slot1, z_ra : unsigned(3 downto 0) := (others => '0');
    signal c_dprev : unsigned(3 downto 0) := (others => '0');
    signal c_coff : unsigned(7 downto 0) := (others => '0');
    signal h_in, h_s1, h_s3, h_out : unsigned(11 downto 0) := (others => '0');

    -- zone serial multiply: acc = a x a
    signal f_a   : unsigned(21 downto 0) := (others => '0');
    signal f_b   : unsigned(10 downto 0) := (others => '0');
    signal f_acc : unsigned(21 downto 0) := (others => '0');
    signal z_ma, z_mb : unsigned(10 downto 0) := (others => '0');
    signal z_q6  : unsigned(9 downto 0) := (others => '0');
    signal z_ld  : std_logic := '0';

    -- harmonic table writer
    signal w_go, w_run : std_logic := '0';
    signal w_ia  : unsigned(10 downto 0) := (others => '0');
    signal w_kr  : unsigned(3 downto 0) := to_unsigned(1, 4);
    signal w_sacc : unsigned(16 downto 0) := (others => '0');
    signal w_dd  : unsigned(15 downto 0) := (others => '0');
    signal w_c2  : signed(9 downto 0) := (others => '0');
    signal w_inv : unsigned(7 downto 0) := (others => '0');
    signal w1_v, w2_v, w3_v, w4_v, w5_vld : std_logic := '0';
    signal w1_kk : unsigned(3 downto 0) := (others => '0');
    signal w1_sl, w2_sl : unsigned(8 downto 0) := (others => '0');
    signal w1_pos, w2_pos, w3_pos, w4_pos : std_logic := '0';
    signal w2_co : unsigned(9 downto 0) := (others => '0');
    signal w2_slx : unsigned(9 downto 0) := (others => '0');
    signal w3_v0, w3_sk, w4_v0, w4_sk, w5_v : signed(12 downto 0) := (others => '0');
    signal w4_pr : unsigned(7 downto 0) := (others => '0');
    signal w_wa  : unsigned(9 downto 0) := (others => '0');

    -- pitch writer (4 clocks per entry; entry n fetched in period n, computed in n + 1 .. n + 3, written at n + 4)
    signal x_go, x_run, x_first : std_logic := '0';
    signal x_per : unsigned(10 downto 0) := (others => '0');
    signal x_q   : unsigned(1 downto 0) := (others => '0');
    signal x_t   : unsigned(25 downto 0) := (others => '0');
    signal x_sq  : unsigned(3 downto 0) := (others => '0');
    signal x_pq  : std_logic_vector(7 downto 0) := (others => '0');
    signal x_rq  : unsigned(7 downto 0) := (others => '0');
    signal e0_ph, e0_arc8 : unsigned(7 downto 0) := (others => '0');
    signal e0_s  : unsigned(5 downto 0) := (others => '0');
    signal e0_d1, e0_d0, e1_d1, e2_d1 : unsigned(3 downto 0) := (others => '0');
    signal e0_vib8 : signed(7 downto 0) := (others => '0');
    signal e0_dl, e1_dl : signed(10 downto 0) := (others => '0');
    signal e0_bp0, e1_bp0, e2_bav : signed(12 downto 0) := (others => '0');
    signal e1_full : std_logic := '0';
    signal e1_g  : unsigned(8 downto 0) := (others => '0');
    signal e1_arc : signed(9 downto 0) := (others => '0');
    signal e1_vib : signed(7 downto 0) := (others => '0');
    signal x_dg  : signed(21 downto 0) := (others => '0');
    signal m_a   : signed(11 downto 0) := (others => '0');
    signal m_b   : signed(9 downto 0) := (others => '0');
    signal m_pl  : signed(17 downto 0) := (others => '0');
    signal m_ph  : signed(16 downto 0) := (others => '0');
    signal m_p   : signed(21 downto 0) := (others => '0');

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    -- line engine: the next line's values, recomputed after each line's last use (static inputs, ~12 clocks)
    signal e_yq  : unsigned(19 downto 0) := (others => '0');
    signal e_p   : unsigned(26 downto 0) := (others => '0');
    signal ln1_llog : signed(12 downto 0) := (others => '0');
    signal ln1_r : unsigned(10 downto 0) := (others => '0');
    signal ln1_e, ln2_e, ln3_e : unsigned(3 downto 0) := (others => '0');
    signal ln1_rz : std_logic := '0';
    signal ln1_yk : unsigned(8 downto 0) := (others => '0');
    signal ln2_m8 : unsigned(7 downto 0) := (others => '0');
    signal ln4_e252 : signed(12 downto 0) := (others => '0');
    signal ln5_lg : unsigned(7 downto 0) := (others => '0');
    signal ln6_llin : signed(12 downto 0) := (others => '0');
    signal l_rk  : unsigned(15 downto 0) := (others => '0');
    signal l_ly : signed(12 downto 0) := (others => '0');
    signal ln8_lfd : signed(12 downto 0) := (others => '0');
    signal ln8_cc, ln8_dh : unsigned(9 downto 0) := (others => '0');
    signal ln9_df : unsigned(7 downto 0) := (others => '0');
    signal l_dy  : unsigned(7 downto 0) := (others => '0');
    signal l_fy  : signed(6 downto 0) := (others => '0');
    signal l_hb, l_kb : signed(10 downto 0) := (others => '0');

    -- beam and pixel path (pN_x = valid during clock N; clock 1 = the beam value of the pixel)
    signal b_t   : unsigned(26 downto 0) := (others => '0');
    signal b_cx  : unsigned(11 downto 0) := (others => '0');
    signal s_gst : std_logic_vector(5 downto 0) := (others => '0');   -- s_gst(k) = g_start delayed k + 1
    signal p2_ph, p3_ph, p4_ph, p5_ph, p6_ph, p7_ph : unsigned(7 downto 0) := (others => '0');
    signal p2_s4, p3_s4, p4_s4, p5_s4, p6_s4 : unsigned(3 downto 0) := (others => '0');
    signal p2_tc : unsigned(11 downto 0) := (others => '0');
    signal p3_x, p4_n1, p5_n2 : unsigned(15 downto 0) := (others => '0');
    signal p3_dec : unsigned(15 downto 0) := (others => '0');
    signal p3_gap, p4_gap, p5_gap, p6_gap, p7_gap : std_logic := '0';
    signal p4_lf : signed(12 downto 0) := (others => '0');
    signal p4_chq : std_logic := '0';
    signal p4_dec, p5_dec, p6_dec : unsigned(7 downto 0) := (others => '0');
    signal p5_ia : signed(13 downto 0) := (others => '0');
    signal p5_iv2 : unsigned(6 downto 0) := (others => '0');
    signal p6_ok1, p6_ok2, p7_ok1, p7_ok2 : std_logic := '0';
    signal p6_nz, p7_nz, p8_nz, p9_nz, p10_nz, p11_nz, p12_nz : unsigned(7 downto 0) := (others => '0');
    signal p7_k0 : signed(10 downto 0) := (others => '0');
    signal p7_ns : unsigned(7 downto 0) := (others => '0');
    signal p7_df, p8_df, p9_df : signed(10 downto 0) := (others => '0');
    signal p7_ph4 : unsigned(9 downto 0) := (others => '0');
    signal p7_typ, p8_typ : unsigned(1 downto 0) := (others => '0');
    signal p8_t1, p8_t2, p9_eh : unsigned(7 downto 0) := (others => '0');
    signal p8_ek, p8_es : signed(10 downto 0) := (others => '0');
    signal p8_eh : signed(11 downto 0) := (others => '0');
    signal p8_fa : unsigned(6 downto 0) := (others => '0');
    signal p9_ed, p10_ed, p11_ed : signed(11 downto 0) := (others => '0');
    signal p9_fl, p10_fl : unsigned(7 downto 0) := (others => '0');
    signal p10_e1, p11_e2 : signed(10 downto 0) := (others => '0');
    signal p12_e3 : signed(11 downto 0) := (others => '0');
    signal p13_e, p13_cg, p14_mx, p14_mn, p15_e5 : unsigned(7 downto 0) := (others => '0');
    signal s_yp, s_up, s_vp : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- output conditioning
    signal s_bay, s_bau, s_bav, s_bayd, s_baud, s_bavd : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal s_bby, s_bbu, s_bbv, s_bbyd, s_bbud, s_bbvd : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal s_bah, s_bbh : std_logic_vector(7 downto 0) := (others => '0');
    signal s_y16, s_u16, s_v16 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y18, s_u18, s_v18 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y19, s_u19, s_v19 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y20, s_u20, s_v20 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y21 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u21, s_v21 : unsigned(9 downto 0) := to_unsigned(512, 10);
    constant C_KY : unsigned(9 downto 0) := unsigned(C_SG_K(31 downto 22));
    constant C_KU : unsigned(9 downto 0) := unsigned(C_SG_K(21 downto 12));
    constant C_KV : unsigned(9 downto 0) := unsigned(C_SG_K(11 downto 2));

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift := (others => '1');
    signal s_vsync_sr : t_bit_shift := (others => '1');
    signal s_field_sr : t_bit_shift := (others => '1');
    signal s_gav_sr   : t_bit_shift := (others => '0');   -- s_gav_sr(k) = generated avid of the stage-(k+2) pixel

begin

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    p_lb : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_lb;

    -- the two table copies: written only in the zone (no pixel reads there)
    p_tab1 : process(clk)
    begin
        if rising_edge(clk) then
            r_t1q <= tab1(to_integer(r_t1a));
            if wt_we = '1' then tab1(to_integer(wt_a)) <= wt_d; end if;
        end if;
    end process p_tab1;
    p_tab2 : process(clk)
    begin
        if rising_edge(clk) then
            r_t2q <= tab2(to_integer(r_t2a));
            if wt_we = '1' then tab2(to_integer(wt_a)) <= wt_d; end if;
        end if;
    end process p_tab2;

    -- the pitch table: written only in the zone
    p_lft : process(clk)
    begin
        if rising_edge(clk) then
            r_lf_q <= lft(to_integer(r_lf_a));
            if x_we = '1' then lft(to_integer(x_wa)) <= x_wd; end if;
        end if;
    end process p_lft;

    -- the shift register store (zone only)
    p_sq : process(clk)
    begin
        if rising_edge(clk) then
            r_sq_q <= seqm(to_integer(r_sq_a));
            if sq_we = '1' then seqm(to_integer(sq_wa)) <= sq_wd; end if;
        end if;
    end process p_sq;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_pal_q <= C_SG_PAL(to_integer(r_pal_a));
            r_phi_q <= C_SG_PHI(to_integer(r_phi_a));
            r_ea_q  <= C_SG_EA(to_integer(r_ea_a));
            r_lp_q  <= C_SG_LP(to_integer(r_lp_a));
        end if;
    end process p_rom;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, per-field sequencer (one small operation per zone
    -- clock; the zone is quasi-static but timed at the pixel clock)
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_m  : unsigned(9 downto 0);
        variable v_s9 : unsigned(10 downto 0);
        variable v_x  : unsigned(11 downto 0);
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
                s_scale <= registers_in(6)(0);
                s_voice <= registers_in(6)(1);
                s_drums <= registers_in(6)(2);
                s_look  <= registers_in(6)(3);
                s_src   <= registers_in(6)(4);
                s_xs    <= s_xsr;
                s_ys    <= s_ysr;
                s_p0    <= f_p0(s_tid);
                s_ps    <= f_ps(s_tid);
                z_lfo   <= z_lfo + 1;
                case to_integer(s_xsr) is
                    when 4      => s_oxs <= to_unsigned(204, 9); c_inc <= to_unsigned(13107, 14);
                    when 3      => s_oxs <= to_unsigned(153, 9); c_inc <= to_unsigned(9830, 14);
                    when others => s_oxs <= to_unsigned(102, 9); c_inc <= to_unsigned(6554, 14);
                end case;
            end if;
            g_wm1 <= s_w - 1;
            s_oys <= f_oys(s_tid);

            -- shared glide (1/8 of the gap per field, +-2 deadband): four clocks per channel
            if s_zgo = '1' then
                z_gp <= "00"; z_gc <= "000"; z_grun <= '1';
            elsif z_grun = '1' then
                case z_gp is
                    when "00" =>
                        case to_integer(z_gc) is
                            when 0      => s_gm <= s_g2; s_gr <= unsigned(registers_in(1));
                            when 1      => s_gm <= s_g3; s_gr <= unsigned(registers_in(2));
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
                        if s_gd > 16 or s_gd < -16 then
                            s_gd <= shift_right(s_gd, 3);
                        else
                            s_gd <= (others => '0');
                        end if;
                        z_gp <= "10";
                    when others =>
                        case to_integer(z_gc) is
                            when 0      => s_g2 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
                            when 1      => s_g3 <= unsigned(signed(s_gm) + s_gd(12 downto 0));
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

            -- serial multiply: squares loaded at 40 / 60 / 80 / 100 / 120, product stable from load + 12
            z_ld <= '0';
            if s_zone = '1' then
                case to_integer(s_zc) is
                    when 39  => z_ma <= resize(to_unsigned(1023, 10) - s_g3(12 downto 3), 11); z_mb <= resize(to_unsigned(1023, 10) - s_g3(12 downto 3), 11); z_ld <= '1';
                    when 59  => z_ma <= resize(s_g4(12 downto 3), 11); z_mb <= resize(s_g4(12 downto 3), 11); z_ld <= '1';
                    when 79  => z_ma <= resize(z_d1, 11); z_mb <= resize(z_d1, 11); z_ld <= '1';
                    when 99  => z_ma <= resize(to_unsigned(1023, 10) - s_gp(12 downto 3), 11); z_mb <= resize(to_unsigned(1023, 10) - s_gp(12 downto 3), 11); z_ld <= '1';
                    when 119 => z_ma <= resize(z_q(9 downto 0), 11); z_mb <= resize(z_q(9 downto 0), 11); z_ld <= '1';
                    when 139 => z_ma <= resize(to_unsigned(1023, 10) - s_g6(12 downto 3), 11); z_mb <= resize(to_unsigned(1023, 10) - s_g6(12 downto 3), 11); z_ld <= '1';
                    when 159 => z_ma <= resize(z_q6, 11); z_mb <= resize(to_unsigned(1023, 10) - s_g6(12 downto 3), 11); z_ld <= '1';
                    when others => null;
                end case;
            end if;
            if z_ld = '1' then
                f_acc <= (others => '0');
                f_a <= resize(z_ma, 22);
                f_b <= z_mb;
            else
                if f_b(0) = '1' then f_acc <= f_acc + f_a; end if;
                f_a <= f_a(20 downto 0) & '0';
                f_b <= '0' & f_b(10 downto 1);
            end if;

            -- the step store's write strobe lasts one clock
            sq_we <= '0';
            -- the 12-bit step hash (three stages)
            h_s1 <= (h_in xor x"5A5") + shift_left(h_in xor x"5A5", 3) + x"03B";
            h_s3 <= (h_s1 xor shift_right(h_s1, 5)) + shift_left(h_s1 xor shift_right(h_s1, 5), 6);
            h_out <= h_s3 xor shift_right(h_s3, 4);

            -- the sequencer: degree d(s) = re-roll(s) on the bar's noise slot, or the one rolled a bar earlier on
            -- the previous bar's slot, else the 16-step pattern; filled for steps sL - 1 .. sL + 14 every field
            -- (four hashes a step, three clocks behind)
            if z_frun = '1' then
                z_ff <= z_ff + 1;
                case z_ff is
                    when "00"   => h_in <= "0000" & z_fs(11 downto 4);
                                   z_slot0 <= h_out(3 downto 0);
                    when "01"   => h_in <= "0000" & (z_fs(11 downto 4) - 1);
                                   z_slot1 <= h_out(3 downto 0);
                    when "10"   => h_in <= z_fs xor x"A5A";
                                   z_ra <= to_unsigned(1, 4) + resize(h_out(2 downto 0), 4) + resize(h_out(3 downto 3), 4);
                    when others => h_in <= (z_fs - 16) xor x"A5A";
                                   if z_fi /= 0 then
                                       sq_we <= '1'; sq_wa <= "00" & z_fsp(5 downto 0);
                                       if z_fsp(3 downto 0) = z_slot0 then
                                           sq_wd <= x"000" & std_logic_vector(z_ra);
                                           if z_fi = 1 then c_dprev <= z_ra; end if;
                                       elsif z_fsp(3 downto 0) = z_slot1 then
                                           sq_wd <= x"000" & std_logic_vector(to_unsigned(1, 4) + resize(h_out(2 downto 0), 4) + resize(h_out(3 downto 3), 4));
                                           if z_fi = 1 then c_dprev <= to_unsigned(1, 4) + resize(h_out(2 downto 0), 4) + resize(h_out(3 downto 3), 4); end if;
                                       else
                                           sq_wd <= x"000" & std_logic_vector(f_sg_base(z_fsp(3 downto 0)));
                                           if z_fi = 1 then c_dprev <= f_sg_base(z_fsp(3 downto 0)); end if;
                                       end if;
                                   end if;
                                   z_fsp <= z_fs; z_fs <= z_fs + 1; z_fi <= z_fi + 1;
                                   if z_fi = 16 then z_frun <= '0'; end if;
                end case;
            end if;

            if s_zone = '1' then
                case to_integer(s_zc) is
                    -- knob decodes (after the glide)
                    when 28 =>
                        z_d1 <= f_bm(unsigned(registers_in(0))); z_n1 <= not registers_in(0)(9);
                        z_n50a <= resize(s_g3(12 downto 4), 10) + resize(s_g3(12 downto 6), 10) + 50;
                        if s_gp(12) = '1' then
                            c_arc <= s_gp(11 downto 4);
                            z_ex  <= s_gp(11 downto 8);
                        else
                            c_arc <= (others => '0');
                            z_ex  <= (others => '0');
                        end if;
                        z_g5x <= shift_left(resize(s_gp(12 downto 3), 12), 2) + resize(s_gp(12 downto 3), 12);
                        -- pitch: B = -50 +- m / 2 (+-1 octave), m = |K2 - 512|; -50 = the table offset (-100) + 50
                        if s_g2(12) = '1' then z_bm <= resize(s_g2(11 downto 3), 10); z_bn <= '0';
                        else z_bm <= to_unsigned(512, 10) - s_g2(12 downto 3); z_bn <= '1'; end if;
                        -- colour rotation
                        if s_g5(12) = '1' then z_rm <= resize(s_g5(11 downto 3), 10); z_rn <= '0';
                        else z_rm <= to_unsigned(512, 10) - s_g5(12 downto 3); z_rn <= '1'; end if;
                        -- formant LFO: Lf = 832 +- 0.39 |tri - 512|
                        if z_lfo(10) = '1' then v_m := not z_lfo(9 downto 0); else v_m := z_lfo(9 downto 0); end if;
                        if v_m(9) = '1' then z_fm <= resize(v_m(8 downto 0), 10); z_fn <= '0';
                        else z_fm <= to_unsigned(512, 10) - v_m; z_fn <= '1'; end if;
                    when 29 =>
                        c_n50 <= z_n50a;
                        v_s9 := resize(z_g5x(11 downto 6), 11);
                        if v_s9 < 36 then c_gapq <= resize(to_unsigned(36, 8) - v_s9(7 downto 0), 8);
                        else c_gapq <= (others => '0'); end if;
                        v_s9 := resize(z_bm(9 downto 1), 11);
                        if z_bn = '1' then c_bb <= to_signed(-50, 12) - signed(resize(v_s9, 12));
                        else c_bb <= to_signed(-50, 12) + signed(resize(v_s9, 12)); end if;
                        if z_rn = '1' then
                            c_rot <= to_signed(0, 10) - signed(resize(z_rm(9 downto 2), 10) - resize(z_rm(9 downto 6), 10));
                        else
                            c_rot <= signed(resize(z_rm(9 downto 3), 10) + resize(z_rm(9 downto 4), 10));
                        end if;
                        v_x := resize(z_fm(9 downto 2), 12) + resize(z_fm(9 downto 3), 12);
                        if z_fn = '1' then c_lf <= to_signed(832, 12) - signed(v_x);
                        else c_lf <= to_signed(832, 12) + signed(v_x); end if;
                    when 54  => z_sq3 <= f_acc(19 downto 0);
                    when 55  => z_sig <= to_unsigned(8, 8) + resize(z_sq3(19 downto 13), 8) - resize(z_sq3(19 downto 15), 8);
                    when 56  => c_sq <= z_sig + resize(z_sig(7 downto 6), 8);
                    when 74  => z_sq4 <= f_acc(19 downto 0);
                    when 75  => c_dv <= resize(z_sq4(19 downto 15), 6) + resize(z_sq4(19 downto 17), 6) + resize(z_ex, 6);
                    when 94  => c_tp <= f_acc(19 downto 2);
                    when 95  =>
                        if z_n1 = '1' then z_t <= z_t - resize(c_tp, 32); else z_t <= z_t + resize(c_tp, 32); end if;
                    when 97  => z_fs <= z_t(31 downto 20) - 1; z_fi <= (others => '0'); z_ff <= "00"; z_frun <= '1';
                    when 114 => z_q <= resize(f_acc(19 downto 10), 20);
                    when 154 => z_q6 <= f_acc(19 downto 10);
                    when 174 => c_coff <= f_acc(19 downto 12);   -- camera offset (1023 - K6)^3 / 2^22: 255 .. 0
                    when 134 => c_invg <= to_unsigned(16, 11) + resize(f_acc(19 downto 10), 11) + resize(f_acc(19 downto 16), 11);
                    when others => null;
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
    -- Harmonic table writer (zone clocks 200 .. ~1235): for each index ia = 0 .. 1023 (a = ia - 100 pitch units
    -- above the voice's fundamental) the energy of the nearest harmonic k: 248 - profile(|a - c_k| / half-width_k)
    -- - slope x a - cutoff(k); in the Heat look the floor of the stack (the skirt) as well.  One 8 x 8 product per
    -- entry.  It also owns the log / profile ROM's address (the line engine's outside the writer's window).
    ---------------------------------------------------------------------------
    wt_we <= w5_vld;
    wt_a  <= w_wa;
    wt_d  <= std_logic_vector(w5_v(7 downto 0));

    p_wr : process(clk)
        variable v_kk : unsigned(3 downto 0);
        variable v_first : boolean;
        variable v_v  : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            w_go <= '0';
            if s_zone = '1' and s_zc = 240 then w_go <= '1'; end if;
            if w_go = '1' then
                w_ia <= (others => '0'); w_run <= '1'; w_kr <= to_unsigned(1, 4);
            elsif w_run = '1' then
                w_ia <= w_ia + 1;
                if w_ia = 1023 then w_run <= '0'; end if;
            end if;
            -- W0 -> W1: the harmonic number; |a - c_k| / half-width by accumulation (a counter c_k - a decides
            -- whether the entry approaches or leaves the harmonic's centre); the slope (accumulated before this entry)
            v_kk := w_kr; v_first := (w_ia = 0);
            if w_ia = f_sg_bndi(w_kr) then v_kk := w_kr + 1; v_first := true; end if;
            if w_run = '1' then w_kr <= v_kk; end if;
            if v_first then
                w_dd  <= f_sg_dd0(s_look & v_kk);
                w_c2  <= signed(resize(f_sg_d0(v_kk), 10)) - 1;
                w_inv <= f_sg_inv(s_look & v_kk);
            else
                if w_c2 >= 0 then w_dd <= w_dd - resize(w_inv, 16); else w_dd <= w_dd + resize(w_inv, 16); end if;
                w_c2 <= w_c2 - 1;
            end if;
            w1_kk <= v_kk;
            w1_sl <= w_sacc(16 downto 8);
            if w_go = '1' then
                w_sacc <= (others => '0');
            elsif w_run = '1' and w_ia >= 100 then
                w_sacc <= w_sacc + resize(c_sq, 17);
            end if;
            if w_ia >= 100 then w1_pos <= '1'; else w1_pos <= '0'; end if;
            w1_v <= w_run;
            -- W1: profile ROM address (saturated; the upper half of the log / profile ROM); cutoff; 1.31 x slope
            if s_zone = '1' and s_zc < 1280 then
                if w_dd(15 downto 12) /= 0 then r_lp_a <= '1' & to_unsigned(255, 8); else r_lp_a <= '1' & w_dd(11 downto 4); end if;
            else
                r_lp_a <= '0' & ln2_m8;
            end if;
            if f_sg_k50(w1_kk) > c_n50 then w2_co <= f_sg_k50(w1_kk) - c_n50; else w2_co <= (others => '0'); end if;
            w2_sl  <= w1_sl;
            w2_slx <= resize(w1_sl, 10) + resize(w1_sl(8 downto 2), 10) + resize(w1_sl(8 downto 4), 10);
            w2_pos <= w1_pos; w2_v <= w1_v;
            -- W2: the peak level and the skirt (Heat, above the fundamental) before the profile
            w3_v0 <= to_signed(248, 13) - signed(resize(w2_sl, 13)) - signed(resize(w2_co, 13));
            w3_sk <= to_signed(120, 13) - signed(resize(w2_slx, 13)) - signed(resize(w2_co, 13));
            w3_pos <= w2_pos; w3_v <= w2_v;
            -- W3: the ROM's fabric copy
            w4_pr <= unsigned(r_lp_q); w4_v0 <= w3_v0; w4_sk <= w3_sk; w4_pos <= w3_pos; w4_v <= w3_v;
            -- W4: peak - profile, the skirt, clamp; written next clock
            v_v := w4_v0 - signed(resize(w4_pr, 13));
            if s_look = '0' and w4_pos = '1' and w4_sk > v_v then v_v := w4_sk; end if;
            if v_v < 0 then
                w5_v <= (others => '0');
            elsif v_v > 255 then
                w5_v <= to_signed(255, 13);
            else
                w5_v <= v_v;
            end if;
            w5_vld <= w4_v;
            if w_go = '1' then w_wa <= (others => '0'); elsif w5_vld = '1' then w_wa <= w_wa + 1; end if;
        end if;
    end process p_wr;

    ---------------------------------------------------------------------------
    -- Pitch writer (zone clocks 200 .. ~4310): for every 2 virtual px of the screen (column c, time Tls + 13107 c)
    -- the melody's pitch: base + previous note + (interval x ease(phi / glide time)) + arc + vibrato, on one shared
    -- 12 x 10 multiplier (two partial products, latency 3).  Four clocks per entry: phase 0 phi x 1/glide, 1 arc,
    -- 2 vibrato, 3 interval x ease of the entry before.  Entry n is fetched in period n (addresses at phase 0,
    -- latched at phase 3), computed in periods n + 1 .. n + 3 and written at the start of period n + 4.
    ---------------------------------------------------------------------------
    p_xw : process(clk)
        variable v_a : unsigned(7 downto 0);
        variable v_l : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            x_go <= '0';
            if s_zone = '1' and s_zc = 240 then x_go <= '1'; end if;
            x_we <= '0';
            if x_go = '1' then
                x_run <= '1'; x_per <= (others => '0'); x_q <= "00"; x_t <= z_t(25 downto 0); x_first <= '1';
            elsif x_run = '1' then
                x_q <= x_q + 1;
                if x_q = 3 then
                    x_per <= x_per + 1;
                    if x_per = 1026 then x_run <= '0'; end if;
                end if;
            end if;
            -- shared memory addresses (the step store is the step generator's outside the writer)
            r_sq_a <= "00" & x_t(25 downto 20);
            -- fabric copies
            x_sq <= unsigned(r_sq_q(3 downto 0));
            x_pq <= r_phi_q(7 downto 0);
            x_rq <= unsigned(r_ea_q);
            -- the multiplier (operands -> partial products -> product)
            m_pl <= m_a * signed('0' & m_b(4 downto 0));
            m_ph <= m_a * m_b(9 downto 5);
            m_p  <= resize(m_pl, 22) + shift_left(resize(m_ph, 22), 5);
            if x_run = '1' then
                case to_integer(x_q) is
                    when 0 =>
                        r_ea_a <= '1' & x_t(19 downto 12);                                     -- the arc ROM (fetch)
                        m_a <= signed(resize(c_invg, 12)); m_b <= signed(resize(e0_ph, 10));    -- phi x 1 / glide time
                        -- arc of the entry in E1
                        v_a := unsigned(m_p(15 downto 8));
                        if e1_d1(0) = '1' then e1_arc <= to_signed(0, 10) - signed(resize(v_a(7 downto 1), 10));
                        else e1_arc <= signed(resize(v_a, 10)); end if;
                    when 1 =>
                        r_ea_a <= '1' & x_t(19 downto 12);
                        m_a <= signed(resize(c_arc, 12)); m_b <= signed(resize(e0_arc8, 10));   -- arc depth x arc
                        e0_dl  <= signed(resize(f_sg_sc21(e0_d1), 11)) - signed(resize(f_sg_sc21(e0_d0), 11));
                        e0_bp0 <= resize(c_bb, 13) + signed(resize(f_sg_sc21(e0_d0), 13));
                        e1_vib <= resize(shift_right(m_p, 7), 8);                                 -- vibrato of E1
                    when 2 =>
                        r_ea_a <= '1' & x_t(19 downto 12);
                        m_a <= signed(resize(c_dv, 12)); m_b <= resize(e0_vib8, 10);              -- depth x vibrato
                        if e1_full = '1' then e1_g <= to_unsigned(256, 9); else e1_g <= resize(x_rq, 9); end if;
                        x_dg <= m_p + 128;                                                        -- interval x ease of E2
                    when others =>
                        -- phi x 1 / glide time of E0 is ready: the ease ROM; shift E0 -> E1 -> E2; fetch latch
                        if m_p(18 downto 12) /= 0 then e1_full <= '1'; else e1_full <= '0'; end if;
                        r_ea_a <= '0' & unsigned(m_p(11 downto 4));
                        m_a <= resize(e1_dl, 12); m_b <= signed(resize(e1_g, 10));                -- interval x ease
                        v_l := e2_bav + resize(shift_right(x_dg, 8), 13);
                        x_wd <= "00" & std_logic_vector(f_sg_chq(e2_d1)) & std_logic_vector(v_l);
                        x_wa <= resize(x_per - 3, 10);
                        if x_per >= 3 then x_we <= '1'; end if;
                        e2_d1 <= e1_d1;
                        e2_bav <= e1_bp0 + resize(e1_arc, 13) + resize(e1_vib, 13);
                        e1_d1 <= e0_d1; e1_dl <= e0_dl; e1_bp0 <= e0_bp0;
                        e0_ph <= x_t(19 downto 12); e0_s <= x_t(25 downto 20);
                        e0_d1 <= x_sq; e0_arc8 <= x_rq; e0_vib8 <= signed(x_pq);
                        if x_first = '1' then
                            e0_d0 <= c_dprev;
                        elsif x_t(25 downto 20) /= e0_s then
                            e0_d0 <= e0_d1;
                        end if;
                        x_first <= '0';
                        x_t <= x_t + 13107;
                end case;
            end if;
        end if;
    end process p_xw;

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
    -- Source side: oscillator (2-D triangle lattice, drifting, shaped to flat-topped diamonds) or camera luma
    -- ((Y >> 2) - 16), averaged over 8-pixel cells, each cell slewed down the screen (one pole, 1/4 per line; the
    -- state lives in the cell store), slewed across by two one-pole filters (1/4 per pixel), through a log-like
    -- gamma and scaled by K6.  All three filters decay, so none needs a resync.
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
            if s_osum <= 96 then
                s_osh <= (others => '0');
            elsif s_osum >= 205 then
                s_osh <= to_unsigned(219, 8);
            else
                v_s := s_osum - 96;
                s_osh <= v_s(6 downto 0) & '0';
            end if;

            -- 1: sample
            if s_src = '1' then
                s_lin <= s_osh;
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
            -- 3: state += (cell average * 16 - state) / 4
            v_d := signed(resize(s_sum8 & '0', 13)) - signed(resize(s_old, 13));
            v_d := signed(resize(s_old, 13)) + shift_right(v_d, 2);
            s_new   <= unsigned(v_d(11 downto 0));
            s_wcell <= s_fcell;
            s_f2    <= s_f1;
            -- 4: write
            s_lb_we <= s_f2;
            s_lb_wa <= s_wcell;
            s_lb_wd <= "0000" & std_logic_vector(s_new);

            -- pixel side: the cell stream (the line above's state), two slews across, gamma, gain
            s_lv <= unsigned(s_lb_q(11 downto 0));
            v_e  := signed(resize(s_lv & "0000", 17)) - signed(resize(s_h1, 17));
            v_e  := signed(resize(s_h1, 17)) + shift_right(v_e, 2);
            s_h1 <= unsigned(v_e(15 downto 0));
            v_e  := signed(resize(s_h1, 17)) - signed(resize(s_h2, 17));
            v_e  := signed(resize(s_h2, 17)) + shift_right(v_e, 2);
            s_h2 <= unsigned(v_e(15 downto 0));
            s_gx  <= f_gam(s_h2(15 downto 8));
            if s_gx > c_coff then s_cam <= s_gx - c_coff; else s_cam <= (others => '0'); end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- Line engine: the row DDA (virtual rows from the top, Q8, and 155 x it) is set for line 0 in the zone and
    -- advanced once each line's last pixel has passed its last use of the line values (stage 10); the values then
    -- settle in ~12 clocks from these static inputs: the row's log frequency Ly (Log: 1310 - (155 y) >> 15; Linear:
    -- 252 log2(1080 - y) - 1481 through the log converter ROM), the formant gain, the note decay rate, the snare
    -- and hat bands and the noise row key
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_r  : signed(11 downto 0);
        variable v_e  : integer range 0 to 10;
        variable v_x  : unsigned(11 downto 0);
        variable v_a  : signed(12 downto 0);
        variable v_h  : unsigned(15 downto 0);
    begin
        if rising_edge(clk) then
            if s_zone = '1' and s_zc = 1300 then
                e_yq <= resize(s_ys(11 downto 1), 20);
                e_p  <= s_p0;
            elsif s_gav_sr(8) = '1' and s_gav_sr(7) = '0' then
                e_yq <= e_yq + resize(s_ys, 20);
                e_p  <= e_p + s_ps;
            end if;
            -- 1: Log; r = 1080 - y and its leading one; the noise row
            ln1_llog <= to_signed(1310, 13) - signed(resize(e_p(26 downto 15), 13));
            v_r := to_signed(1080, 12) - signed(resize(e_yq(18 downto 8), 12));
            if v_r(11) = '1' then v_r := (others => '0'); end if;
            ln1_r <= unsigned(v_r(10 downto 0));
            v_e := 0;
            for b in 0 to 10 loop
                if v_r(b) = '1' then v_e := b; end if;
            end loop;
            ln1_e <= to_unsigned(v_e, 4);
            if v_r = 0 then ln1_rz <= '1'; else ln1_rz <= '0'; end if;
            ln1_yk <= e_yq(18 downto 10);
            -- 2: mantissa (8 bits after the leading one) -> the log ROM (the writer process registers the address)
            v_x := shift_left(resize(ln1_r, 12), 10 - to_integer(ln1_e));
            ln2_m8 <= v_x(9 downto 2);
            ln2_e <= ln1_e;
            -- 3: 252 e - 1481 ; hash
            ln3_e <= ln2_e;
            ln4_e252 <= signed(resize(shift_left(resize(ln3_e, 12), 8) - shift_left(resize(ln3_e, 12), 2), 13)) - 1481;
            -- 5: ROM fabric copy (address at 3, data at 4) ; row key x 13
            ln5_lg <= unsigned(r_lp_q);
            v_h := resize(ln1_yk, 16);
            l_rk <= v_h + shift_left(v_h, 6) + shift_left(v_h, 11);
            -- 6: Linear ; 7: the scale switch
            ln6_llin <= ln4_e252 + signed(resize(ln5_lg, 13));
            if s_scale = '0' then l_ly <= ln1_llog;
            elsif ln1_rz = '1' then l_ly <= to_signed(-1481, 13);
            else l_ly <= ln6_llin; end if;
            -- 8: differences
            ln8_lfd <= l_ly - resize(c_lf, 13);
            if l_ly(12) = '1' then ln8_cc <= (others => '0');
            elsif l_ly > 1023 then ln8_cc <= to_unsigned(1023, 10);
            else ln8_cc <= unsigned(l_ly(9 downto 0)); end if;
            v_a := to_signed(1084, 13) - l_ly;
            if v_a(12) = '1' then ln8_dh <= (others => '0');
            elsif v_a > 1023 then ln8_dh <= to_unsigned(1023, 10);
            else ln8_dh <= unsigned(v_a(9 downto 0)); end if;
            -- 9: magnitudes
            if ln8_lfd(12) = '1' then v_a := to_signed(0, 13) - ln8_lfd; else v_a := ln8_lfd; end if;
            if v_a > 255 then ln9_df <= to_unsigned(255, 8); else ln9_df <= unsigned(v_a(7 downto 0)); end if;
            -- 10: decay rate, formant, band slopes ; 11: the bands
            l_dy <= to_unsigned(48, 8) + resize(ln8_cc(9 downto 3), 8);
            l_fy <= signed(resize(f_sg_form(ln9_df(7 downto 2)), 7)) - 15;
            l_hb <= to_signed(200, 11) - signed(resize(ln8_dh(9 downto 1), 11));
            l_kb <= to_signed(245, 11) - signed(resize(ln8_cc(9 downto 1), 11));
        end if;
    end process p_line;

    ---------------------------------------------------------------------------
    -- Beam: the time accumulator (2^20 per sequencer step = 160 virtual px) and the pitch-table column
    -- (2 virtual px, Q2)
    ---------------------------------------------------------------------------
    p_beam : process(clk)
    begin
        if rising_edge(clk) then
            if g_start = '1' then
                b_t <= z_t(26 downto 0);
                b_cx <= (others => '0');
            elsif g_avid = '1' then
                b_t <= b_t + resize(c_inc, 27);
                b_cx <= b_cx + resize(s_xs, 12);
            end if;
            s_gst <= s_gst(4 downto 0) & g_start;
        end if;
    end process p_beam;

    ---------------------------------------------------------------------------
    -- Pixel path (pN = valid during clock N; clock 1 = the beam value of the pixel)
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_x  : unsigned(15 downto 0);
        variable v_i2 : signed(13 downto 0);
        variable v_s  : unsigned(8 downto 0);
        variable v_m  : unsigned(8 downto 0);
        variable v_n  : unsigned(7 downto 0);
        variable v_t  : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            -- 2: the pitch table ; the phase ROM (the pitch writer's while it runs) ; phase, step, noise column
            r_lf_a <= b_cx(11 downto 2);
            if x_run = '1' then r_phi_a <= x_t(19 downto 12); else r_phi_a <= b_t(19 downto 12); end if;
            p2_ph <= b_t(19 downto 12); p2_s4 <= b_t(23 downto 20); p2_tc <= b_t(26 downto 15);
            -- 3: noise mix 0 ; note decay ; the staccato gap
            p3_x   <= resize(p2_tc, 16) xor l_rk;
            p3_dec <= p2_ph * l_dy;
            v_s := resize(p2_ph, 9) + resize(c_gapq, 9);
            if c_gapq /= 0 and v_s(8) = '1' then p3_gap <= '1'; else p3_gap <= '0'; end if;
            p3_ph <= p2_ph; p3_s4 <= p2_s4;
            -- 4: fabric copies (pitch, chord third) ; noise mix 1
            p4_lf   <= signed(r_lf_q(12 downto 0));
            p4_chq  <= r_lf_q(13);
            p4_n1   <= p3_x + shift_left(p3_x, 7) + x"03C6";
            p4_dec  <= p3_dec(15 downto 8);
            p4_gap <= p3_gap; p4_ph <= p3_ph; p4_s4 <= p3_s4;
            -- 5: table index of voice 1 (row frequency - (pitch - 100)) ; the chord's third ; noise mix 2
            p5_ia <= resize(l_ly, 14) - resize(p4_lf, 14);
            if p4_chq = '1' then p5_iv2 <= to_unsigned(63, 7); else p5_iv2 <= to_unsigned(84, 7); end if;
            v_x := p4_n1 xor shift_right(p4_n1, 8);
            p5_n2 <= v_x + shift_left(v_x, 3) + shift_left(v_x, 11);
            p5_dec <= p4_dec; p5_gap <= p4_gap; p5_ph <= p4_ph; p5_s4 <= p4_s4;
            -- 6: table addresses and range flags (voice 2 a third up, Chord only) ; noise
            v_i2 := p5_ia - signed(resize(p5_iv2, 14));
            r_t1a <= unsigned(p5_ia(9 downto 0));
            r_t2a <= unsigned(v_i2(9 downto 0));
            if p5_ia(13 downto 10) = "0000" then p6_ok1 <= '1'; else p6_ok1 <= '0'; end if;
            if v_i2(13 downto 10) = "0000" and s_voice = '1' then p6_ok2 <= '1'; else p6_ok2 <= '0'; end if;
            v_x := p5_n2 xor shift_right(p5_n2, 6);
            p6_nz <= v_x(7 downto 0);
            p6_dec <= p5_dec; p6_gap <= p5_gap; p6_ph <= p5_ph; p6_s4 <= p5_s4;
            -- 7: tables ; drum terms ; formant - decay
            p7_ok1 <= p6_ok1; p7_ok2 <= p6_ok2;
            p7_nz <= p6_nz;
            p7_k0 <= l_kb - signed(resize(p6_ph, 11)) - signed(resize(p6_ph(7 downto 2), 11));
            p7_ns <= resize(p6_nz(7 downto 2), 8) + resize(p6_nz(7 downto 4), 8);
            p7_df <= resize(l_fy, 11) - signed(resize(p6_dec, 11));
            p7_ph4 <= shift_left(resize(p6_ph, 10), 2) - resize(p6_ph(7 downto 1), 10);
            p7_typ <= f_sg_drum(p6_s4);
            p7_gap <= p6_gap; p7_ph <= p6_ph;
            -- 8: fabric copies of the tables ; drum energies ; floor terms ; the gap
            if p7_ok1 = '1' then p8_t1 <= unsigned(r_t1q); else p8_t1 <= (others => '0'); end if;
            if p7_ok2 = '1' then p8_t2 <= unsigned(r_t2q); else p8_t2 <= (others => '0'); end if;
            p8_ek <= p7_k0 - signed(resize(p7_nz(7 downto 3), 11));
            p8_es <= to_signed(165, 11) - signed(resize(p7_ph, 11)) + signed(resize(p7_ns, 11));
            p8_eh <= resize(l_hb, 12) + signed(resize(p7_nz(7 downto 2), 12)) - signed(resize(p7_ph4, 12));
            if p7_nz(7) = '1' then p8_fa <= resize(p7_nz(6 downto 1), 7); else p8_fa <= (others => '0'); end if;
            if p7_gap = '1' then p8_df <= p7_df - 255; else p8_df <= p7_df; end if;
            p8_typ <= p7_typ; p8_nz <= p7_nz;
            -- 9: the loudest voice ; the drum of this step ; the floor
            if p8_t1 >= p8_t2 then p9_eh <= p8_t1; else p9_eh <= p8_t2; end if;
            case p8_typ is
                when "01"   => p9_ed <= resize(p8_ek, 12);
                when "10"   => p9_ed <= resize(p8_es, 12);
                when "11"   => p9_ed <= p8_eh;
                when others => p9_ed <= to_signed(-512, 12);
            end case;
            p9_fl <= to_unsigned(10, 8) + resize(p8_fa, 8);
            p9_df <= p8_df; p9_nz <= p8_nz;
            -- 10: harmonic energy - decay + formant (- gap)
            p10_e1 <= signed(resize(p9_eh, 11)) + p9_df;
            p10_ed <= p9_ed; p10_fl <= p9_fl; p10_nz <= p9_nz;
            -- 11: the noise floor (Heat)
            if s_look = '0' and p10_e1 < signed(resize(p10_fl, 11)) then
                p11_e2 <= signed(resize(p10_fl, 11));
            else
                p11_e2 <= p10_e1;
            end if;
            p11_ed <= p10_ed; p11_nz <= p10_nz;
            -- 12: the drums
            if s_drums = '1' and p11_ed > resize(p11_e2, 12) then p12_e3 <= p11_ed; else p12_e3 <= resize(p11_e2, 12); end if;
            p12_nz <= p11_nz;
            -- 13: clamp ; the camera term with the noise grain
            if p12_e3(11) = '1' then p13_e <= (others => '0');
            elsif p12_e3 > 255 then p13_e <= to_unsigned(255, 8);
            else p13_e <= unsigned(p12_e3(7 downto 0)); end if;
            v_t := resize(p12_nz(7 downto 3), 8);
            if s_cam > v_t then p13_cg <= s_cam - v_t; else p13_cg <= (others => '0'); end if;
            -- 14, 15: energy mixer: max + min / 8
            if p13_e > p13_cg then p14_mx <= p13_e; p14_mn <= p13_cg; else p14_mx <= p13_cg; p14_mn <= p13_e; end if;
            v_m := resize(p14_mx, 9) + resize(p14_mn(7 downto 3), 9);
            if v_m(8) = '1' then p15_e5 <= to_unsigned(255, 8); else p15_e5 <= v_m(7 downto 0); end if;
            -- 16: colouriser address (energy + rotation, mod 512, halved) ; 17: ROM ; 18: black off the generated avid
            v_s := resize(p15_e5, 9) + unsigned(c_rot(8 downto 0));
            r_pal_a <= v_s(8 downto 1);
            if s_gav_sr(15) = '0' then
                s_yp <= C_KY; s_up <= C_KU; s_vp <= C_KV;
            else
                s_yp <= unsigned(r_pal_q(31 downto 22)); s_up <= unsigned(r_pal_q(21 downto 12)); s_vp <= unsigned(r_pal_q(11 downto 2));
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
            da(to_integer(s_dp)) <= "00" & std_logic_vector(s_yp) & std_logic_vector(s_up) & std_logic_vector(s_vp);
            s_qb <= db(to_integer(s_dr));
            db(to_integer(s_dp)) <= "00" & std_logic_vector(s_y16) & std_logic_vector(s_u16) & std_logic_vector(s_v16);
            s_fa <= s_qa; s_fb <= s_qb;                 -- = the box inputs 8 pixels back
        end if;
    end process p_dl;

    p_vs : process(clk)
        variable v_s : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            if s_gav_sr(15 + OFS) = '1' then v_k17 <= v_k17 + 1; else v_k17 <= (others => '0'); end if;
            if s_gav_sr(17 + OFS) = '1' then v_k19 <= v_k19 + 1; else v_k19 <= (others => '0'); end if;
            v_qy <= vy(to_integer(v_k17(10 downto 1)));
            v_qc <= vc(to_integer(v_k17(10 downto 2)));
            v_fy <= v_qy; v_fc <= v_qc;
            v_py <= s_y19; v_pu <= s_u19; v_pv <= s_v19;
            v_wye <= s_gav_sr(17 + OFS) and v_k19(0);
            v_wya <= v_k19(10 downto 1);
            v_s := resize(s_y19, 11) + resize(v_py, 11); v_wyd <= std_logic_vector(v_s(10 downto 3));
            if s_gav_sr(17 + OFS) = '1' and v_k19(1 downto 0) = "01" then v_wce <= '1'; else v_wce <= '0'; end if;
            v_wca <= v_k19(10 downto 2);
            v_s := resize(s_u19, 11) + resize(v_pu, 11); v_wcd(15 downto 8) <= std_logic_vector(v_s(10 downto 3));
            v_s := resize(s_v19, 11) + resize(v_pv, 11); v_wcd(7 downto 0) <= std_logic_vector(v_s(10 downto 3));
            if v_wye = '1' then vy(to_integer(v_wya)) <= v_wyd; end if;
            if v_wce = '1' then vc(to_integer(v_wca)) <= v_wcd; end if;
        end if;
    end process p_vs;

    ---------------------------------------------------------------------------
    -- Output conditioning: Y, U and V through two [1 2 2 2 2 2 2 2 1]/16 boxes
    -- (each two adjacent 8-sums; the rack's horizontal softness, and the HD
    -- HDMI bar fix), luma 13/16, a vertical [1 1]/2 with the line above (no
    -- single-row lines), and the blanking gate.  (Stage names are the shell's;
    -- the pixel path ends OFS stages later.)
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_sc : unsigned(13 downto 0);
        variable v_dl : unsigned(9 downto 0);
        variable v_mx : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- The running 8-sums snap back to the black (the off-avid input of both boxes) once
            -- 8 blank samples are in, so a glitched sample can't offset the colours for good.
            if s_bah = "00000000" then
                s_bay <= C_KY & "000"; s_bau <= C_KU & "000"; s_bav <= C_KV & "000";
            else
                s_bay <= s_bay + s_yp - unsigned(s_fa(29 downto 20));
                s_bau <= s_bau + s_up - unsigned(s_fa(19 downto 10));
                s_bav <= s_bav + s_vp - unsigned(s_fa(9 downto 0));
            end if;
            s_bayd <= s_bay; s_baud <= s_bau; s_bavd <= s_bav;
            if s_gav_sr(13 + OFS) = '1' then
                v_sc := resize(s_bay, 14) + s_bayd; s_y16 <= v_sc(13 downto 4);
                v_sc := resize(s_bau, 14) + s_baud; s_u16 <= v_sc(13 downto 4);
                v_sc := resize(s_bav, 14) + s_bavd; s_v16 <= v_sc(13 downto 4);
            else
                s_y16 <= C_KY; s_u16 <= C_KU; s_v16 <= C_KV;
            end if;
            s_bbh <= s_bbh(6 downto 0) & s_gav_sr(13 + OFS);
            if s_bbh = "00000000" then
                s_bby <= C_KY & "000"; s_bbu <= C_KU & "000"; s_bbv <= C_KV & "000";
            else
                s_bby <= s_bby + s_y16 - unsigned(s_fb(29 downto 20));
                s_bbu <= s_bbu + s_u16 - unsigned(s_fb(19 downto 10));
                s_bbv <= s_bbv + s_v16 - unsigned(s_fb(9 downto 0));
            end if;
            s_bbyd <= s_bby; s_bbud <= s_bbu; s_bbvd <= s_bbv;
            v_sc := resize(s_bby, 14) + s_bbyd; s_y18 <= v_sc(13 downto 4);
            v_sc := resize(s_bbu, 14) + s_bbud; s_u18 <= v_sc(13 downto 4);
            v_sc := resize(s_bbv, 14) + s_bbvd; s_v18 <= v_sc(13 downto 4);
            -- luma 13/16
            if s_y18 > 64 then v_dl := s_y18 - 64; else v_dl := (others => '0'); end if;
            s_y19 <= s_y18 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            s_u19 <= s_u18; s_v19 <= s_v18;
            -- vertical mix with the line above
            v_mx := resize(s_y19, 11) + resize(unsigned(v_fy) & "10", 11);             s_y20 <= v_mx(10 downto 1);
            v_mx := resize(s_u19, 11) + resize(unsigned(v_fc(15 downto 8)) & "10", 11); s_u20 <= v_mx(10 downto 1);
            v_mx := resize(s_v19, 11) + resize(unsigned(v_fc(7 downto 0)) & "10", 11);  s_v20 <= v_mx(10 downto 1);
            -- blanking gate
            if s_gav_sr(C_LAT - 2) = '1' then
                s_y21 <= s_y20; s_u21 <= s_u20; s_v21 <= s_v20;
            else
                s_y21 <= to_unsigned(64, 10); s_u21 <= to_unsigned(512, 10); s_v21 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y21);
    data_out.u       <= std_logic_vector(s_u21);
    data_out.v       <= std_logic_vector(s_v21);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_sr(C_LAT - 1);
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture sonogram;
