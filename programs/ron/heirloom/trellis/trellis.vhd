-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- trellis.vhd  (v0.2.0)
--
-- v0.2.0 (2026-12-15, uniform Heirloom controls): a camera.  K4 Speed (was K5), K5 Palette (10 steps: Photo,
--   Negative = the old S8, then the eight shared C_KPAL steps), K6 Camera (was Hue: the hue is frozen at its
--   default 0), S8 Width Fine / Bold (was the K4 knob: 100 / 512), S11 Source Video / Osc (was Stripes
--   Vertical / Diagonal: the diagonal grating now rides on S7 Mirror).  Now a processing program (it reads
--   data_in); latency 21 -> 24 in every mode.
--
-- TRELLIS: a three-oscillator colour synth.  Three independent 2-D wave
-- fields are drawn straight into the red, green and blue guns and summed
-- additively, the way a patched analog video synth would do it, so every
-- overlap makes a new colour (R+B pink, R+G yellow, G+B cyan, all = white).
--
--   RED    sin(wy*y + m*sin(wx*x) + c)      horizontal bands, FM-bent into
--                                            arcs by a column-rate modulator
--   GREEN  cos(wx*x) + ramp(y) + c/1024      vertical columns whose width
--                                            tapers down the screen
--   BLUE   sin(wy*y + m/2*sin(wx*x) + c/2) + a*cos(wx*x)
--                                            a lens lattice: the level set
--                                            of two summed sinusoids pinches
--                                            into eye-shaped holes, and a
--                                            fine vertical grating fills the
--                                            holes (stripes under glass)
--
--   c = the camera term: luma x Camera (K6).  It is a second FM input: the
--   bands and the lattice rows are pushed down by the picture's brightness
--   (bright = up to 0.86 of a band at full Camera, the lattice half as far)
--   and the columns swell where it is bright, so the subject is drawn as
--   bends in the trellis's own lines.  Source = Video: the camera's luma
--   (black = no bend); Source = Osc: a slowly drifting 2-D triangle lattice
--   (3 x 2 per screen, centred), the Heirloom set's standard Osc.
--
-- Each field is thresholded (Width) with a soft or hard knee, so the picture
-- is built from shapes, not gradients.  Warp (P12) drives all three
-- deformations at once: at 0 the bands, columns and lattice lines are
-- straight; at 100% the bands fold into deep S-curves, the lattice closes
-- into a diamond grid, and the columns fan from nothing at the top to the
-- full screen at the bottom.
--
-- ENGINE (no framebuffer, one pixel per clock)
--   Four 20-bit phase accumulators step per pixel (modulator, column,
--   lattice, grating) from a per-line start phase; two step per active line
--   (band and lattice rows) plus a taper ramp.  All increments are
--   cycles / measured raster width or height, from a 28-bit serial divider in
--   the vblank sequencer, so a pattern tiles the screen identically at SD
--   and HD.  Six 256 x 10 sine ROMs (one EBR each) supply the waves; three
--   256 x 32 colour ROMs turn each gun into its (Y, Cb, Cr) contribution so
--   RGB->YUV is three adds (x 127/128 on the chroma: the old hue rotation at
--   its default).  K5 Palette stage (C_KPAL, 2 EBR), then output
--   conditioning: [1 2 1]/4 on Y/U/V and luma capped at 764.
--   Camera: a 2048 x 8 line buffer (4 EBR) of the 4-pixel box of
--   (luma >> 2) - 16 (or the Osc lattice), written from the source line and
--   read back on the same line at the drawing's own (mirrored) column.
--
--   Clean avid: the program generates its own avid (cubist's HW-confirmed
--   recipe: start 2-3 clocks after the source rise at the voted hsync
--   parity, end after the field-latched width) and blanks outside it.
--
-- CONTROLS
--   K1  Bands     band rows per screen height, 1 .. 8
--   K2  Columns   columns per screen width, 1 .. 8 (also the bend rate)
--   K3  Stripes   grating lines per screen width, 8 .. 72
--   K4  Speed     motion, bipolar; centre = still.  Bands scroll, bends
--                 travel, the lattice counter-scrolls, stripes slide.
--   K5  Palette   Photo / Negative (every gun inverted) / Vega / Ultra /
--                 Moss / Mint / Terra / Ember / Ocean / Gold
--   K6  Camera    how far the camera (or the Osc) bends the bands, the
--                 lattice and the columns: 0 = none .. 100 %
--   S7  Mirror    Off / On: the right half reflects the left, and the
--                 grating turns diagonal (chevrons about the centre)
--   S8  Width     Fine (hairlines: the old Width 100) / Bold (half duty: 512)
--   S9  Grating   Holes (in the blue lattice only) / Screen (a line screen
--                 cut into every shape, width-modulated by the field)
--   S10 Edges     Soft / Hard
--   S11 Source    Video / Osc (default Osc)
--   P12 WARP      bend + lens pinch + column taper, straight -> folded
--
-- Latency 24 clocks, one for all modes (= processing_delay_clks).  No DSP.
-- Stages: 0 .. 4, 4b (the camera term joins), 5 .. 15, 16 (chroma x 127/128),
-- 17 (10-bit codes), 18 .. 21 (K5 Palette), 22 .. 23 (smoothing window),
-- output register: pipeline stage N >= 5 sits N + 1 clocks after stage 0.
--
-- Author: czartroniks

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

library work;
use work.all;
use work.core_pkg.all;
use work.video_stream_pkg.all;
use work.video_timing_pkg.all;
use work.trellis_pkg.all;

architecture trellis of program_top is
    -- data_in -> data_out sync latency = processing_delay_clks in the TOML
    -- (v0.2.0: 21 + 1 camera stage - 2 hue stages + 4 palette stages)
    constant C_LAT : integer := 24;

    constant C_MID : unsigned(9 downto 0) := to_unsigned(512, 10);
    constant C_BLK : unsigned(9 downto 0) := to_unsigned(64, 10);

    -- ---------------------------------------------------------------
    -- sine ROM: 256 x 16, low 10 bits = round(511*sin), sign-extended.
    -- Every registered read infers its own 256x16 EBR.
    -- ---------------------------------------------------------------
    type t_srom is array (0 to 255) of std_logic_vector(15 downto 0);
    function f_srom return t_srom is
        variable r : t_srom;
        variable s : integer;
    begin
        for i in 0 to 255 loop
            s := integer(round(511.0 * sin(real(i) * MATH_2_PI / 256.0)));
            r(i) := std_logic_vector(to_signed(s, 16));
        end loop;
        return r;
    end function;
    constant C_SIN : t_srom := f_srom;

    -- ---------------------------------------------------------------
    -- colour ROMs: 256 x 32 per gun, (29:20) = Y contribution (unsigned),
    -- (19:10) = Cb contribution, (9:0) = Cr contribution (signed), BT.601
    -- at 0.8 gain so white lands at Y 764 (hardware luma cap).
    -- ---------------------------------------------------------------
    type t_crom is array (0 to 255) of std_logic_vector(31 downto 0);
    function f_crom(ky, ku, kv : integer) return t_crom is
        variable r       : t_crom;
        variable y, u, v : integer;
    begin
        for i in 0 to 255 loop
            y := (ky * i + 128) / 256;
            u := (ku * i) / 256;
            v := (kv * i) / 256;
            r(i) := "00" & std_logic_vector(to_unsigned(y, 10))
                         & std_logic_vector(to_signed(u, 10))
                         & std_logic_vector(to_signed(v, 10));
        end loop;
        return r;
    end function;
    constant C_CR : t_crom := f_crom(210, -121,  360);
    constant C_CG : t_crom := f_crom(413, -238, -301);
    constant C_CB : t_crom := f_crom( 80,  360,  -58);

    -- knee: field units (+-511) -> 8-bit gun.  Soft spans 128 units, hard 16.
    function f_knee(x : signed(12 downto 0); hard : std_logic) return unsigned is
        variable r : unsigned(7 downto 0);
    begin
        if x < 0 then
            r := (others => '0');
        elsif hard = '1' then
            if x >= 16 then r := (others => '1');
            else r := unsigned(x(3 downto 0)) & "0000"; end if;
        else
            if x >= 128 then r := (others => '1');
            else r := unsigned(x(6 downto 0)) & '0'; end if;
        end if;
        return r;
    end function;

    -- one-pole knob glide, Q10.4 accumulator
    function f_glide(acc : unsigned(13 downto 0); k : unsigned(9 downto 0)) return unsigned is
        variable d : signed(15 downto 0);
        variable n : signed(15 downto 0);
    begin
        d := signed("00" & k & "0000") - signed("00" & acc);
        n := signed("00" & acc) + shift_right(d, 3);
        return unsigned(n(13 downto 0));
    end function;

    -- low 20 bits of a signed velocity: modular phase step
    function f_lo20(v : signed(20 downto 0)) return unsigned is
    begin
        return unsigned(v(19 downto 0));
    end function;

    -- Osc lattice: a 7-bit triangle of an 8-bit phase (the Heirloom set's Osc)
    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;

    signal s_timing : t_video_timing_port;

    -- ==== raster measurement ====
    signal s_hcnt   : unsigned(11 downto 0) := (others => '0');
    signal s_meas_h : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal s_vcnt   : unsigned(11 downto 0) := (others => '0');
    signal s_meas_v : unsigned(11 downto 0) := to_unsigned(1080, 12);
    signal s_saw, s_vs_go : std_logic := '0';

    -- ==== generated avid ====
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc    : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr   : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt   : unsigned(11 downto 0) := (others => '0');
    signal g_wm1   : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal s_halfm1 : unsigned(11 downto 0) := to_unsigned(959, 12);
    signal g_avd, g_avf : std_logic := '0';
    signal s_mir   : std_logic := '0';

    -- ==== camera: Osc lattice, write-side 4-box, line buffer ====
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(10 downto 0) := (others => '0');   -- drift: 2048 x 128 / 2048 x 96 = whole periods
    signal f_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal f_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    signal w_l0, w_l1, w_l2, w_l3 : unsigned(7 downto 0) := (others => '0');
    signal w_p0, w_p1 : unsigned(8 downto 0) := (others => '0');
    signal w_av2 : std_logic := '0';
    -- line buffer: box(4) of (luma >> 2) - 16, clipped at 0 (or the Osc lattice); a column is read 1-2 clocks
    -- after it is written and only inside the generated avid, never at the address being written (no_rw_check)
    type t_lb is array (0 to 2047) of std_logic_vector(7 downto 0);
    signal lb : t_lb := (others => x"00");
    attribute no_rw_check : boolean;
    attribute no_rw_check of lb : signal is true;
    signal s_lb_wa : unsigned(10 downto 0) := (others => '0');
    signal s_lb_wd : std_logic_vector(7 downto 0) := x"00";
    signal s_lb_we : std_logic := '0';
    signal s_lb_q  : std_logic_vector(7 downto 0) := x"00";
    signal c_rd    : unsigned(10 downto 0) := (others => '0');   -- the drawing's (mirrored) column

    -- ==== controls ====
    signal s_k1, s_k2, s_k3, s_kspd, s_kcam, s_k12 : unsigned(9 downto 0) := C_MID;
    signal s_sw : std_logic_vector(4 downto 0) := (others => '0');
    signal s_a1   : unsigned(13 downto 0) := to_unsigned(290 * 16, 14);
    signal s_a2   : unsigned(13 downto 0) := to_unsigned(146 * 16, 14);
    signal s_a3   : unsigned(13 downto 0) := to_unsigned(512 * 16, 14);
    signal s_aspd : unsigned(13 downto 0) := to_unsigned(512 * 16, 14);
    signal s_acam : unsigned(13 downto 0) := to_unsigned(1023 * 16, 14);
    signal s_a12  : unsigned(13 downto 0) := to_unsigned(400 * 16, 14);
    -- K5 Palette (10 steps): 0 Photo, 1 Negative (f_neg), 2..9 the shared steps (s_kpon) through C_KPAL
    signal s_k5p  : unsigned(13 downto 0) := (others => '0');   -- K5 x 10: step = bits 13..10
    signal s_pali : unsigned(3 downto 0) := (others => '0');
    signal s_kpon : std_logic := '0';

    -- ==== vblank sequencer ====
    signal q_st   : integer range 0 to 31 := 0;
    signal dv_go, dv_run : std_logic := '0';
    signal dv_cnt : unsigned(4 downto 0) := (others => '0');
    signal dv_n   : unsigned(27 downto 0) := (others => '0');
    signal dv_d   : unsigned(12 downto 0) := to_unsigned(1920, 13);
    signal dv_rem : unsigned(12 downto 0) := (others => '0');
    signal dv_q   : unsigned(27 downto 0) := (others => '0');
    signal mu_go, mu_run : std_logic := '0';
    signal mu_cnt : unsigned(3 downto 0) := (others => '0');
    signal mu_a   : unsigned(19 downto 0) := (others => '0');
    signal mu_b   : unsigned(9 downto 0) := (others => '0');
    signal mu_acc : unsigned(19 downto 0) := (others => '0');

    -- ==== per-frame constants ====
    signal f_c1, f_c2, f_c3 : unsigned(11 downto 0) := to_unsigned(47, 12);
    signal f_tA   : unsigned(9 downto 0) := (others => '0');
    signal f_t    : signed(10 downto 0) := to_signed(322, 11);
    signal f_tb   : signed(10 downto 0) := to_signed(66, 11);
    signal f_g3   : unsigned(11 downto 0) := to_unsigned(1200, 12);
    signal f_dep  : unsigned(11 downto 0) := to_unsigned(312, 12);
    signal f_pin  : unsigned(8 downto 0) := to_unsigned(200, 9);
    signal f_spd  : signed(10 downto 0) := (others => '0');
    signal f_vel  : signed(20 downto 0) := (others => '0');
    signal f_cg   : unsigned(9 downto 0) := to_unsigned(1023, 10);   -- camera gain (K6, glided)
    signal f_mirror, f_neg, f_screen, f_hard, f_diag, f_wide, f_src : std_logic := '0';
    signal f_incx, f_incxn, f_incs, f_incsn, f_incy, f_inct : unsigned(19 downto 0) := (others => '0');
    -- motion phases (advance once per field)
    signal ph_r, ph_by, ph_m, ph_g, ph_bx, ph_s : unsigned(19 downto 0) := (others => '0');
    -- per-line accumulators (advance at the end of each active line)
    signal y_r, y_b, y_s : unsigned(19 downto 0) := (others => '0');
    signal y_ramp : signed(21 downto 0) := (others => '0');
    -- line constants (latched at hsync)
    signal ly_r, ly_b : unsigned(19 downto 0) := (others => '0');
    signal l_ramp : signed(11 downto 0) := (others => '0');

    -- ==== pixel pipeline ====
    -- stage 0: x-phase accumulators
    signal p_m, p_g, p_bx, p_s : unsigned(19 downto 0) := (others => '0');
    -- stage 1: EBR outputs
    signal q_m, q_g, q_bx, q_s, q_r, q_b : std_logic_vector(15 downto 0) := (others => '0');
    signal q_cr, q_cg, q_cb : std_logic_vector(31 downto 0) := (others => '0');
    -- stage 2
    signal s2_m, s2_g, s2_bx, s2_s : signed(9 downto 0) := (others => '0');
    signal c2_lm : signed(8 downto 0) := (others => '0');
    -- stage 3
    signal s3_pmh, s3_pml : signed(16 downto 0) := (others => '0');
    signal s3_pnh : signed(15 downto 0) := (others => '0');
    signal s3_pnl : signed(14 downto 0) := (others => '0');
    signal s3_g, s3_s : signed(9 downto 0) := (others => '0');
    signal c3_h, c3_l : signed(14 downto 0) := (others => '0');
    -- stage 4
    signal s4_pm : signed(22 downto 0) := (others => '0');
    signal s4_pn : signed(19 downto 0) := (others => '0');
    signal s4_g, s4_s : signed(9 downto 0) := (others => '0');
    signal c4_d : signed(19 downto 0) := (others => '0');
    -- stage 4b: the camera term joins
    signal s4b_pmr, s4b_pmb : unsigned(19 downto 0) := (others => '0');
    signal s4b_pn : signed(19 downto 0) := (others => '0');
    signal s4b_g  : signed(11 downto 0) := (others => '0');
    signal s4b_s  : signed(9 downto 0) := (others => '0');
    -- stage 5
    signal s5_ar, s5_ab : unsigned(7 downto 0) := (others => '0');
    signal s5_pn, s5_gv : signed(11 downto 0) := (others => '0');
    signal s5_s : signed(9 downto 0) := (others => '0');
    -- stage 6
    signal s6_pn, s6_gv : signed(11 downto 0) := (others => '0');
    signal s6_s : signed(9 downto 0) := (others => '0');
    -- stage 7
    signal s7_r, s7_b : signed(9 downto 0) := (others => '0');
    signal s7_pn, s7_gv : signed(11 downto 0) := (others => '0');
    signal s7_s : signed(9 downto 0) := (others => '0');
    -- stage 8
    signal s8_rv, s8_gv, s8_bv, s8_ero : signed(12 downto 0) := (others => '0');
    signal s8_s : signed(9 downto 0) := (others => '0');
    -- stage 9
    signal s9_r, s9_g, s9_bp, s9_bn : signed(12 downto 0) := (others => '0');
    signal s9_s : signed(9 downto 0) := (others => '0');
    -- stage 10
    signal s10_r8, s10_g8, s10_bp8, s10_bn8, s10_st8 : unsigned(7 downto 0) := (others => '0');
    -- stage 11
    signal s11_hole : unsigned(15 downto 0) := (others => '0');
    signal s11_r8, s11_g8, s11_bp8 : unsigned(7 downto 0) := (others => '0');
    -- stage 12
    signal s12_r8, s12_g8, s12_b8 : unsigned(7 downto 0) := (others => '0');
    -- stage 14
    signal s14_cr, s14_cg, s14_cb : std_logic_vector(31 downto 0) := (others => '0');
    -- stage 15
    signal s15_y : unsigned(9 downto 0) := C_BLK;
    signal s15_u, s15_v : signed(10 downto 0) := (others => '0');
    -- stage 16: chroma x 127/128 (the old hue rotation at its default angle 0)
    signal s16_u, s16_v : signed(10 downto 0) := (others => '0');
    signal s16_y : unsigned(9 downto 0) := C_BLK;
    -- stage 17: 10-bit codes
    signal s17_y, s17_cb, s17_cr : unsigned(9 downto 0) := C_MID;
    -- stages 18..21: K5 Palette (address, table read, fabric copy, select)
    signal kp_a : unsigned(8 downto 0) := (others => '0');
    signal kp_q, kp_f : std_logic_vector(15 downto 0) := (others => '0');
    signal kp_y1, kp_y2, kp_y3, kp_yo : unsigned(9 downto 0) := C_BLK;
    signal kp_r1, kp_r2, kp_r3, kp_ro : unsigned(9 downto 0) := C_MID;   -- Cr
    signal kp_b1, kp_b2, kp_b3, kp_bo : unsigned(9 downto 0) := C_MID;   -- Cb
    -- stages 22, 23: smoothing window
    signal ow1_y, ow1_cb, ow1_cr : unsigned(9 downto 0) := C_MID;
    signal ow2_y, ow2_cb, ow2_cr : unsigned(9 downto 0) := C_MID;

    -- ==== sync delay ====
    type t_bsr is array (1 to C_LAT - 1) of std_logic;
    signal d_hs, d_vs, d_fl, d_gv : t_bsr := (others => '0');

    signal o_y, o_cb, o_cr : unsigned(9 downto 0) := C_MID;
    signal o_av, o_hs, o_vs, o_fl : std_logic := '0';

begin

    timing_gen_inst : entity work.video_timing_generator
        port map (clk => clk, ref_hsync_n => data_in.hsync_n,
                  ref_vsync_n => data_in.vsync_n, ref_avid => data_in.avid,
                  timing => s_timing);

    -- ====================================================================
    -- Raster measurement + generated avid (aurora / cubist recipe)
    -- ====================================================================
    p_gavid : process(clk)
    begin
        if rising_edge(clk) then
            g_hsq <= data_in.hsync_n;
            g_hsr <= g_hsq and not data_in.hsync_n;    -- hsync_n falling
            g_avq <= data_in.avid;
            g_avr <= data_in.avid and not g_avq;       -- avid rising
            g_avd <= g_avid;
            g_avf <= g_avd and not g_avid;             -- generated avid falling

            -- width: active pixels per line
            if g_hsr = '1' then
                if s_hcnt > 16 then s_meas_h <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            elsif data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            end if;
            -- height: active lines per field, latched on the guarded tick
            if s_vs_go = '1' then
                if s_vcnt > 8 then s_meas_v <= s_vcnt; end if;
                s_vcnt <= (others => '0');
            elsif g_avr = '1' then
                s_vcnt <= s_vcnt + 1;
            end if;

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

            if (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') then
                g_avid <= '1';
                g_cnt  <= (others => '0');
            elsif g_avid = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = g_wm1 or g_hsr = '1' then
                    g_avid <= '0';
                end if;
            end if;

            -- mirror: retrace the x phases from the centre column
            if g_hsr = '1' then
                s_mir <= '0';
            elsif g_cnt = s_halfm1 and g_avid = '1' and f_mirror = '1' then
                s_mir <= '1';
            end if;
        end if;
    end process p_gavid;

    -- ====================================================================
    -- Camera source (the Heirloom set's front end): the Osc lattice (a
    -- drifting 2-D triangle lattice) or the camera's (luma >> 2) - 16,
    -- boxed over 4 pixels and written into the line buffer by source column
    -- (pixel j is written 3 clocks after it arrives; the drawing reads it
    -- 1-2 clocks later, at its own column)
    -- ====================================================================
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_b : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            if data_in.avid = '1' then
                s_ox <= s_ox + f_oxs;
            elsif g_avq = '1' then
                s_ox <= shift_left(resize(s_ot, 16), 7);
                s_oy <= s_oy + f_oys;
            end if;
            if s_vs_go = '1' then
                s_oy <= shift_left(resize(s_ot, 16), 6) + shift_left(resize(s_ot, 16), 5);
                s_ot <= s_ot + 1;
            end if;
            v_s := resize(f_tri7(s_ox(15 downto 8)), 8) + resize(f_tri7(s_oy(15 downto 8)), 8);
            s_osum <= v_s - shift_right(v_s, 3);

            -- 4-pixel box on the write side
            if f_src = '1' then
                w_l0 <= s_osum;
            elsif data_in.avid = '1' then
                v_l := unsigned(data_in.y(9 downto 2));
                if v_l > 16 then w_l0 <= v_l - 16; else w_l0 <= (others => '0'); end if;
            else
                w_l0 <= (others => '0');
            end if;
            w_l1 <= w_l0;  w_l2 <= w_l1;  w_l3 <= w_l2;
            w_p0 <= resize(w_l0, 9) + w_l1;
            w_p1 <= resize(w_l2, 9) + w_l3;
            w_av2 <= g_avq;
            v_b := resize(w_p0, 10) + w_p1;
            s_lb_wd <= std_logic_vector(v_b(9 downto 2));
            s_lb_we <= w_av2;
            if s_lb_we = '1' then
                s_lb_wa <= s_lb_wa + 1;
            else
                s_lb_wa <= (others => '0');
            end if;
        end if;
    end process p_src;

    p_lb : process(clk)
    begin
        if rising_edge(clk) then
            if g_avid = '1' then s_lb_q <= lb(to_integer(c_rd)); end if;
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_lb;

    -- ====================================================================
    -- Frame tick, knob glides, vblank sequencer, serial divider/multiplier,
    -- motion phases and the per-line accumulators
    -- ====================================================================
    p_frame : process(clk)
        variable v_r   : unsigned(12 downto 0);
        variable v_d   : signed(10 downto 0);
        variable v_g1, v_g2, v_g3, v_gspd, v_gcam, v_g12 : unsigned(9 downto 0);
        variable v_m   : unsigned(13 downto 0);
        variable v_st  : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            -- once-per-field pulse: the first vsync edge after active video
            s_vs_go <= '0';
            if s_timing.avid = '1' then
                s_saw <= '1';
            elsif s_timing.vsync_start = '1' and s_saw = '1' then
                s_saw   <= '0';
                s_vs_go <= '1';
            end if;

            -- K5 x 10 (step = the top 4 bits), registered every clock, read in the per-field block
            s_k5p <= shift_left(resize(unsigned(registers_in(4)), 14), 3) + shift_left(resize(unsigned(registers_in(4)), 14), 1);

            -- serial restoring divider, 28 bits
            dv_go <= '0';
            if dv_go = '1' then
                dv_cnt <= to_unsigned(28, 5);
                dv_rem <= (others => '0');
                dv_q   <= (others => '0');
                dv_run <= '1';
            elsif dv_run = '1' then
                v_r  := dv_rem(11 downto 0) & dv_n(27);
                dv_n <= dv_n(26 downto 0) & '0';
                if v_r >= dv_d then
                    dv_rem <= v_r - dv_d;
                    dv_q   <= dv_q(26 downto 0) & '1';
                else
                    dv_rem <= v_r;
                    dv_q   <= dv_q(26 downto 0) & '0';
                end if;
                dv_cnt <= dv_cnt - 1;
                if dv_cnt = 1 then dv_run <= '0'; end if;
            end if;

            -- serial shift-add multiplier, 10 x 10
            mu_go <= '0';
            if mu_go = '1' then
                mu_cnt <= to_unsigned(10, 4);
                mu_acc <= (others => '0');
                mu_run <= '1';
            elsif mu_run = '1' then
                if mu_b(0) = '1' then mu_acc <= mu_acc + mu_a; end if;
                mu_a <= mu_a(18 downto 0) & '0';
                mu_b <= '0' & mu_b(9 downto 1);
                mu_cnt <= mu_cnt - 1;
                if mu_cnt = 1 then mu_run <= '0'; end if;
            end if;

            v_g1   := s_a1(13 downto 4);
            v_g2   := s_a2(13 downto 4);
            v_g3   := s_a3(13 downto 4);
            v_gspd := s_aspd(13 downto 4);
            v_gcam := s_acam(13 downto 4);
            v_g12  := s_a12(13 downto 4);

            case q_st is
                when 0 =>
                    if s_vs_go = '1' then q_st <= 1; end if;
                when 1 =>
                    s_k1   <= unsigned(registers_in(0));
                    s_k2   <= unsigned(registers_in(1));
                    s_k3   <= unsigned(registers_in(2));
                    s_kspd <= unsigned(registers_in(3));   -- K4 Speed (was K5)
                    s_kcam <= unsigned(registers_in(5));   -- K6 Camera
                    s_k12  <= unsigned(registers_in(7));
                    s_sw   <= registers_in(6)(4 downto 0);
                    g_wm1    <= s_meas_h - 1;
                    s_halfm1 <= ('0' & s_meas_h(11 downto 1)) - 1;
                    q_st <= 2;
                when 2 =>
                    s_a1   <= f_glide(s_a1, s_k1);
                    s_a2   <= f_glide(s_a2, s_k2);
                    s_a3   <= f_glide(s_a3, s_k3);
                    s_aspd <= f_glide(s_aspd, s_kspd);
                    s_acam <= f_glide(s_acam, s_kcam);
                    s_a12  <= f_glide(s_a12, s_k12);
                    f_mirror <= s_sw(0);
                    f_diag   <= s_sw(0);       -- the diagonal grating rides on Mirror (v0.2.0: S11 is Source)
                    f_wide   <= s_sw(1);       -- S8 Width
                    f_screen <= s_sw(2);
                    f_hard   <= s_sw(3);
                    f_src    <= s_sw(4);       -- S11 Source: 1 = Osc
                    -- K5 Palette: ten steps (step = knob x 10 / 1024); a new step is taken only an eighth of a
                    -- step (13 counts) inside it, the two ends excepted.  The label index the firmware loads at
                    -- start (0 = Photo) reads as step 0.  The flags follow the new step in the same field.
                    v_st := s_pali;
                    if s_k5p(13 downto 10) /= s_pali
                       and (s_k5p(9 downto 7) /= "000" or s_k5p(13 downto 10) = 0)
                       and (s_k5p(9 downto 7) /= "111" or s_k5p(13 downto 10) = 9) then
                        v_st := s_k5p(13 downto 10);
                    end if;
                    s_pali <= v_st;
                    if v_st = 1 then f_neg <= '1'; else f_neg <= '0'; end if;
                    if v_st >= 2 then s_kpon <= '1'; else s_kpon <= '0'; end if;
                    q_st <= 3;
                when 3 =>
                    -- cycles per screen, Q4: 1..8 bands/columns, 8..72 stripes
                    v_m  := (v_g1 & "000") - ("0000" & v_g1);           -- g*7
                    f_c1 <= to_unsigned(16, 12) + resize(v_m(13 downto 6), 12);
                    v_m  := (v_g2 & "000") - ("0000" & v_g2);
                    f_c2 <= to_unsigned(16, 12) + resize(v_m(13 downto 6), 12);
                    f_c3 <= to_unsigned(128, 12) + resize(v_g3, 12);
                    -- warp terms: g*3 (taper amplitude A = g*3/8), lens pinch
                    -- a = g/2 (Q8: 0 .. 2.0); PM depth = g^2/512 (state 9)
                    f_g3  <= (v_g12 & "0") + ("00" & v_g12);           -- g*3
                    f_pin <= v_g12(9 downto 1);
                    -- width threshold (S8): Fine = the old Width knob at 100 (+322: hairlines), Bold = at 512
                    -- (+64: half duty); the lattice runs 256 broader so the lens holes stay distinct
                    if f_wide = '1' then f_t <= to_signed(64, 11); else f_t <= to_signed(322, 11); end if;
                    -- camera gain
                    f_cg <= v_gcam;
                    -- speed: bipolar with a centre deadband
                    v_d := signed('0' & v_gspd) - to_signed(512, 11);
                    if v_d > 14 then
                        f_spd <= v_d - 14;
                    elsif v_d < -14 then
                        f_spd <= v_d + 14;
                    else
                        f_spd <= (others => '0');
                    end if;
                    q_st <= 4;
                when 4 =>
                    f_tA <= '0' & f_g3(11 downto 3);
                    f_tb <= f_t - 256;
                    if f_spd < 0 then
                        mu_a <= resize(unsigned(-f_spd), 20);
                        mu_b <= unsigned(resize(-f_spd, 10));
                    else
                        mu_a <= resize(unsigned(f_spd), 20);
                        mu_b <= unsigned(resize(f_spd, 10));
                    end if;
                    mu_go <= '1';
                    -- bands: cycles * 2^20 / H per line
                    dv_n  <= resize(f_c1, 12) & x"0000";
                    dv_d  <= '0' & s_meas_v;
                    dv_go <= '1';
                    q_st <= 5;
                when 5 =>
                    if dv_go = '0' and dv_run = '0' then
                        f_incy <= dv_q(19 downto 0);
                        dv_n   <= resize(f_c2, 12) & x"0000";
                        dv_d   <= '0' & s_meas_h;
                        dv_go  <= '1';
                        q_st <= 6;
                    end if;
                when 6 =>
                    if dv_go = '0' and dv_run = '0' then
                        f_incx <= dv_q(19 downto 0);
                        dv_n   <= resize(f_c3, 12) & x"0000";
                        dv_d   <= '0' & s_meas_h;
                        dv_go  <= '1';
                        q_st <= 7;
                    end if;
                when 7 =>
                    if dv_go = '0' and dv_run = '0' then
                        f_incs <= dv_q(19 downto 0);
                        -- taper ramp: 2*A*1024 / H per line
                        dv_n   <= "0000000" & f_tA & "00000000000";
                        dv_d   <= '0' & s_meas_v;
                        dv_go  <= '1';
                        q_st <= 8;
                    end if;
                when 8 =>
                    if dv_go = '0' and dv_run = '0' then
                        f_inct <= dv_q(19 downto 0);
                        -- Osc lattice: 3 periods across the measured width ...
                        dv_n   <= to_unsigned(196608, 28);
                        dv_d   <= '0' & s_meas_h;
                        dv_go  <= '1';
                        q_st <= 22;
                    end if;
                when 22 =>
                    if dv_go = '0' and dv_run = '0' then
                        f_oxs  <= dv_q(8 downto 0);
                        -- ... and 2 down the measured height
                        dv_n   <= to_unsigned(131072, 28);
                        dv_d   <= '0' & s_meas_v;
                        dv_go  <= '1';
                        q_st <= 23;
                    end if;
                when 23 =>
                    if dv_go = '0' and dv_run = '0' then
                        f_oys <= dv_q(9 downto 0);
                        q_st <= 9;
                    end if;
                when 9 =>
                    f_incxn <= (not f_incx) + 1;
                    f_incsn <= (not f_incs) + 1;
                    if mu_go = '0' and mu_run = '0' then
                        -- velocity = spd^2 / 16, signed (max ~15.4k/field)
                        if f_spd < 0 then
                            f_vel <= -signed(resize(mu_acc(19 downto 4), 21));
                        else
                            f_vel <= signed(resize(mu_acc(19 downto 4), 21));
                        end if;
                        mu_a  <= resize(v_g12, 20);
                        mu_b  <= v_g12;
                        mu_go <= '1';
                        q_st <= 10;
                    end if;
                when 10 => ph_r  <= ph_r  + f_lo20(shift_left(f_vel, 1));   q_st <= 11;
                when 11 => ph_m  <= ph_m  + f_lo20(f_vel);                  q_st <= 12;
                when 12 => ph_g  <= ph_g  - f_lo20(f_vel);                  q_st <= 13;
                when 13 => ph_bx <= ph_bx + f_lo20(shift_right(f_vel, 1));  q_st <= 14;
                when 14 => ph_by <= ph_by - f_lo20(f_vel)
                                          - f_lo20(shift_right(f_vel, 1));  q_st <= 15;
                when 15 => ph_s  <= ph_s  + f_lo20(shift_left(f_vel, 2));   q_st <= 20;
                when 20 =>
                    if mu_go = '0' and mu_run = '0' then
                        f_dep <= resize(mu_acc(19 downto 9), 12);      -- g^2/512, 0..2044
                        q_st <= 21;
                    end if;
                when 21 =>
                    -- restart the per-line accumulators for this field
                    y_r    <= ph_r;
                    y_b    <= ph_by;
                    y_s    <= (others => '0');
                    y_ramp <= -signed("00" & f_tA & "0000000000");
                    q_st <= 0;
                when others =>
                    q_st <= 0;
            end case;

            -- per-line accumulators: advance at the end of each active line
            if q_st /= 21 and g_avf = '1' then
                y_r    <= y_r + f_incy;
                y_b    <= y_b + f_incy;
                y_s    <= y_s + f_incs;
                y_ramp <= y_ramp + signed("00" & f_inct);
            end if;
        end if;
    end process p_frame;

    -- ====================================================================
    -- Pixel pipeline
    -- ====================================================================
    -- stage 0: x-phase accumulators (loaded at hsync, stepped per pixel of
    -- the generated avid, retraced after the centre column when mirrored);
    -- the camera column counter follows the same path
    p_acc : process(clk)
    begin
        if rising_edge(clk) then
            -- line constants for stage 5: latched as pixel 0 enters stage 0,
            -- so the previous line's tail (SD front porch is short) is drained
            if g_avid = '1' and g_avd = '0' then
                ly_r   <= y_r;
                ly_b   <= y_b;
                l_ramp <= y_ramp(21 downto 10);
            end if;
            if g_hsr = '1' then
                p_m  <= ph_m;
                p_g  <= ph_g;
                p_bx <= ph_bx;
                c_rd <= (others => '0');
                if f_diag = '1' then
                    p_s <= ph_s + y_s;
                else
                    p_s <= ph_s;
                end if;
            elsif g_avid = '1' then
                if s_mir = '1' then
                    p_m  <= p_m  + f_incxn;
                    p_g  <= p_g  + f_incxn;
                    p_bx <= p_bx + f_incxn;
                    p_s  <= p_s  + f_incsn;
                    c_rd <= c_rd - 1;
                else
                    p_m  <= p_m  + f_incx;
                    p_g  <= p_g  + f_incx;
                    p_bx <= p_bx + f_incx;
                    p_s  <= p_s  + f_incs;
                    c_rd <= c_rd + 1;
                end if;
            end if;
        end if;
    end process p_acc;

    -- ROMs (EBR): every address is a register, every read is registered
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            q_m  <= C_SIN(to_integer(p_m(19 downto 12)));
            q_g  <= C_SIN(to_integer(p_g(19 downto 12)));
            q_bx <= C_SIN(to_integer(p_bx(19 downto 12)));
            q_s  <= C_SIN(to_integer(p_s(19 downto 12)));
            q_r  <= C_SIN(to_integer(s5_ar));
            q_b  <= C_SIN(to_integer(s5_ab));
            q_cr <= C_CR(to_integer(s12_r8));
            q_cg <= C_CG(to_integer(s12_g8));
            q_cb <= C_CB(to_integer(s12_b8));
        end if;
    end process p_rom;

    p_kprom : process(clk)
    begin
        if rising_edge(clk) then
            kp_q <= C_KPAL(to_integer(kp_a));
        end if;
    end process p_kprom;

    p_pix : process(clk)
        variable v_sum : unsigned(19 downto 0);
        variable v_b9  : unsigned(8 downto 0);
        variable v_r8, v_g8, v_b8 : unsigned(7 downto 0);
        variable v_st  : signed(10 downto 0);
        variable v_sh  : signed(10 downto 0);
        variable v_c   : signed(10 downto 0);
        variable v_dr, v_db : signed(19 downto 0);
        variable v_lo  : signed(9 downto 0);
        variable v_x   : signed(16 downto 0);
        variable v_d   : unsigned(9 downto 0);
        variable v_e   : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- stage 2: fabric re-register of the EBR outputs; the camera
            -- (Osc: centred on its mean; Video: black = no bend)
            s2_m  <= signed(q_m(9 downto 0));
            s2_g  <= signed(q_g(9 downto 0));
            s2_bx <= signed(q_bx(9 downto 0));
            s2_s  <= signed(q_s(9 downto 0));
            if f_src = '1' then
                c2_lm <= signed(resize(unsigned(s_lb_q), 9)) - 110;
            else
                c2_lm <= signed(resize(unsigned(s_lb_q), 9));
            end if;

            -- stage 3: PM depth and lens pinch, split hi/lo; camera x gain
            s3_pmh <= s2_m  * signed('0' & f_dep(11 downto 6));
            s3_pml <= s2_m  * signed('0' & f_dep(5 downto 0));
            s3_pnh <= s2_bx * signed('0' & f_pin(8 downto 4));
            s3_pnl <= s2_bx * signed('0' & f_pin(3 downto 0));
            s3_g <= s2_g;
            s3_s <= s2_s;
            c3_h <= c2_lm * signed('0' & f_cg(9 downto 5));
            c3_l <= c2_lm * signed('0' & f_cg(4 downto 0));

            -- stage 4: recombine
            s4_pm <= shift_left(resize(s3_pmh, 23), 6) + resize(s3_pml, 23);
            s4_pn <= shift_left(resize(s3_pnh, 20), 4) + resize(s3_pnl, 20);
            s4_g <= s3_g;
            s4_s <= s3_s;
            c4_d <= shift_left(resize(c3_h, 20), 5) + resize(c3_l, 20);   -- luma x gain, |.| < 2^18

            -- stage 4b: the camera bends the bands (x4: white at full gain
            -- = 0.86 of a band), the lattice rows (x2) and the columns
            -- (/1024 field units: they swell where it is bright)
            v_dr := shift_left(c4_d, 2);   -- modular phase: the low 20 bits
            v_db := shift_left(c4_d, 1);
            s4b_pmr <= unsigned(s4_pm(19 downto 0)) + unsigned(v_dr);
            s4b_pmb <= unsigned(s4_pm(20 downto 1)) + unsigned(v_db);
            s4b_pn  <= s4_pn;
            s4b_g   <= resize(s4_g, 12) + resize(shift_right(c4_d, 10), 12);
            s4b_s   <= s4_s;

            -- stage 5: band / lattice row addresses, column value, pinch
            v_sum := ly_r + s4b_pmr;
            s5_ar <= v_sum(19 downto 12);
            v_sum := ly_b + s4b_pmb;
            s5_ab <= v_sum(19 downto 12);
            s5_pn <= resize(shift_right(s4b_pn, 8), 12);
            s5_gv <= s4b_g + l_ramp;
            s5_s  <= s4b_s;

            -- stage 6: (EBR reads of q_r / q_b)
            s6_pn <= s5_pn;
            s6_gv <= s5_gv;
            s6_s  <= s5_s;

            -- stage 7: fabric re-register
            s7_r  <= signed(q_r(9 downto 0));
            s7_b  <= signed(q_b(9 downto 0));
            s7_pn <= s6_pn;
            s7_gv <= s6_gv;
            s7_s  <= s6_s;

            -- stage 8: fields; line-screen erosion
            s8_rv <= resize(s7_r, 13);
            s8_bv <= resize(s7_b, 13) + resize(s7_pn, 13);
            s8_gv <= resize(s7_gv, 13);
            s8_s  <= s7_s;
            if f_screen = '1' then
                v_sh   := to_signed(511, 11) - resize(s7_s, 11);
                s8_ero <= resize(shift_right(v_sh, 1), 13);
            else
                s8_ero <= (others => '0');
            end if;

            -- stage 9: threshold (Width) and erosion
            s9_r  <= s8_rv - f_t - s8_ero;
            s9_g  <= s8_gv - f_t - s8_ero;
            s9_bp <= s8_bv - f_tb - s8_ero;
            s9_bn <= (-s8_bv) - f_tb - s8_ero;
            s9_s  <= s8_s;

            -- stage 10: knee -> 8-bit guns; grating 0..255
            s10_r8  <= f_knee(s9_r,  f_hard);
            s10_g8  <= f_knee(s9_g,  f_hard);
            s10_bp8 <= f_knee(s9_bp, f_hard);
            s10_bn8 <= f_knee(s9_bn, f_hard);
            if f_hard = '1' then
                if s9_s <= -64 then
                    s10_st8 <= (others => '0');
                elsif s9_s >= 64 then
                    s10_st8 <= (others => '1');
                else
                    v_st := resize(s9_s, 11) + 64;
                    s10_st8 <= unsigned(v_st(6 downto 0)) & '0';
                end if;
            else
                v_st := resize(s9_s, 11) + 512;
                s10_st8 <= unsigned(v_st(9 downto 2));
            end if;

            -- stage 11: grating fills the lattice holes
            s11_hole <= s10_bn8 * s10_st8;
            s11_r8   <= s10_r8;
            s11_g8   <= s10_g8;
            s11_bp8  <= s10_bp8;

            -- stage 12: blue = lattice + striped holes; Negative (K5 step 1)
            v_b9 := ('0' & s11_bp8) + ('0' & s11_hole(15 downto 8));
            if v_b9(8) = '1' then v_b8 := (others => '1');
            else                  v_b8 := v_b9(7 downto 0); end if;
            v_r8 := s11_r8;
            v_g8 := s11_g8;
            if f_neg = '1' then
                s12_r8 <= not v_r8;
                s12_g8 <= not v_g8;
                s12_b8 <= not v_b8;
            else
                s12_r8 <= v_r8;
                s12_g8 <= v_g8;
                s12_b8 <= v_b8;
            end if;

            -- stage 13: (EBR reads of the colour ROMs)
            -- stage 14: fabric re-register
            s14_cr <= q_cr;
            s14_cg <= q_cg;
            s14_cb <= q_cb;

            -- stage 15: RGB -> YUV is three adds
            s15_y <= C_BLK + unsigned(s14_cr(29 downto 20))
                           + unsigned(s14_cg(29 downto 20))
                           + unsigned(s14_cb(29 downto 20));
            s15_u <= resize(signed(s14_cr(19 downto 10)), 11)
                   + resize(signed(s14_cg(19 downto 10)), 11)
                   + resize(signed(s14_cb(19 downto 10)), 11);
            s15_v <= resize(signed(s14_cr(9 downto 0)), 11)
                   + resize(signed(s14_cg(9 downto 0)), 11)
                   + resize(signed(s14_cb(9 downto 0)), 11);

            -- stage 16: the hue rotation frozen at its default (angle 0:
            -- cos 127/128, sin 0), bit-exact: (128 c - c) >> 7.  |c| <= 358,
            -- so c(9 downto 0) carries it (and no carry cell sees one net twice)
            v_lo := s15_u(9 downto 0);
            v_x  := shift_left(resize(v_lo, 17), 7) - resize(s15_u, 17);
            s16_u <= resize(shift_right(v_x, 7), 11);
            v_lo := s15_v(9 downto 0);
            v_x  := shift_left(resize(v_lo, 17), 7) - resize(s15_v, 17);
            s16_v <= resize(shift_right(v_x, 7), 11);
            s16_y <= s15_y;

            -- stage 17: compose 10-bit codes
            s17_y  <= s16_y;
            v_c := signed('0' & C_MID) + s16_u;
            s17_cb <= unsigned(v_c(9 downto 0));
            v_c := signed('0' & C_MID) + s16_v;
            s17_cr <= unsigned(v_c(9 downto 0));

            -- stages 18..21: K5 Palette.  18: address; band = 1.25 (Y - 64) / 32
            -- (0 .. 31), warm = Cr >= 512 (the u register)
            if s17_y > 64 then v_d := s17_y - 64; else v_d := (others => '0'); end if;
            v_e := resize(v_d, 11) + resize(v_d(9 downto 2), 11);
            if v_e(10) = '1' then kp_a <= s_pali(2 downto 0) & s17_cr(9) & "11111";
            else kp_a <= s_pali(2 downto 0) & s17_cr(9) & v_e(9 downto 5); end if;
            kp_y1 <= s17_y; kp_r1 <= s17_cr; kp_b1 <= s17_cb;
            -- 19: table read (p_kprom); 20: fabric copy
            kp_y2 <= kp_y1; kp_r2 <= kp_r1; kp_b2 <= kp_b1;
            kp_f  <= kp_q;
            kp_y3 <= kp_y2; kp_r3 <= kp_r2; kp_b3 <= kp_b2;
            -- 21: the step's colour or the picture; black off the generated avid
            if d_gv(21) = '0' then
                kp_yo <= C_BLK; kp_ro <= C_MID; kp_bo <= C_MID;
            elsif s_kpon = '1' then
                kp_yo <= unsigned(kp_f(15 downto 10)) & "0000";
                kp_ro <= unsigned(kp_f(9 downto 5)) & "00000";
                kp_bo <= unsigned(kp_f(4 downto 0)) & "00000";
            else
                kp_yo <= kp_y3; kp_ro <= kp_r3; kp_bo <= kp_b3;
            end if;

            -- stages 22, 23: smoothing window
            ow1_y <= kp_yo;  ow1_cb <= kp_bo;  ow1_cr <= kp_ro;
            ow2_y <= ow1_y;  ow2_cb <= ow1_cb; ow2_cr <= ow1_cr;

            -- output register: [1 2 1]/4 on the centre pixel (ow1),
            -- blanked to neutral outside the generated avid
            if d_gv(C_LAT - 1) = '1' then
                o_y  <= resize(shift_right(resize(kp_yo, 12) + shift_left(resize(ow1_y, 12), 1)
                                           + resize(ow2_y, 12), 2), 10);
                o_cb <= resize(shift_right(resize(kp_bo, 12) + shift_left(resize(ow1_cb, 12), 1)
                                           + resize(ow2_cb, 12), 2), 10);
                o_cr <= resize(shift_right(resize(kp_ro, 12) + shift_left(resize(ow1_cr, 12), 1)
                                           + resize(ow2_cr, 12), 2), 10);
            else
                o_y  <= C_BLK;
                o_cb <= C_MID;
                o_cr <= C_MID;
            end if;
            o_av <= d_gv(C_LAT - 1);
            o_hs <= d_hs(C_LAT - 1);
            o_vs <= d_vs(C_LAT - 1);
            o_fl <= d_fl(C_LAT - 1);
        end if;
    end process p_pix;

    -- ====================================================================
    -- Sync delay (one latency for every mode)
    -- ====================================================================
    p_delay : process(clk)
    begin
        if rising_edge(clk) then
            d_hs(1) <= data_in.hsync_n;
            d_vs(1) <= data_in.vsync_n;
            d_fl(1) <= data_in.field_n;
            d_gv(1) <= g_avid;
            for i in 2 to C_LAT - 1 loop
                d_hs(i) <= d_hs(i - 1);
                d_vs(i) <= d_vs(i - 1);
                d_fl(i) <= d_fl(i - 1);
                d_gv(i) <= d_gv(i - 1);
            end loop;
        end if;
    end process p_delay;

    -- the u register carries BT.601 Cr on this hardware
    data_out.y       <= std_logic_vector(o_y);
    data_out.u       <= std_logic_vector(o_cr);
    data_out.v       <= std_logic_vector(o_cb);
    data_out.avid    <= o_av;
    data_out.hsync_n <= o_hs;
    data_out.vsync_n <= o_vs;
    data_out.field_n <= o_fl;

end architecture trellis;
