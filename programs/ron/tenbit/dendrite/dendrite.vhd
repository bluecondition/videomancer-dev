-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Dendrite v0.1.1 -- Tenbit 1: the Julia set, live.  z -> z^2 + c iterated per sample in an unrolled pipeline,
-- drawn from what each orbit touches: axis traps (Pickover stalks), the binary decomposition, escape bands.
--
-- The machine:
--   per pixel   a zoomed view of the complex plane (beam DDA, Q4.23); one sample per two pixels (even columns)
--   per sample  six iterations of z -> z^2 + c: three units of two clocks, every sample passing twice (a loop
--               register takes a new sample on even columns and the first pass coming back on odd ones).  A unit:
--               clock A: |x|, |y|, |x + y| (ones' complement) -> three truncated squarers (x^2, y^2, s^2), the
--               size test, the axis-trap candidate min(|x|, |y|); clock B: re = x^2 - y^2 + cr,
--               im = +-(s^2 - x^2 - y^2) + ci (the sign: Conjugate, and Ship's |2xy|), s' = re + im, the escape
--               test |z|^2 > 4, the statistics: the trap minimum and its depth, the escape count, and the last live
--               iterate's signs, min(|x|, |y|) and |z|^2
--   per sample  colour: the trap's level (x the Weight), its density fade (the trap's own gradient, a line store),
--               the band index (escape count + |z|^2), the mode's indices into one ground and one ink ROM; the
--               camera's luma lights the band layer (a luminous fill under the filaments, the ground giving way);
--               the odd pixel of a pair is the mean of its sample and the next; on progressive rasters each odd
--               line replays the line above's two ROM addresses (a line store), so nothing is one row tall
--   per field   the view (zoom, breathing), c on the P12 path + K2 / K3 + a small ellipse, the trap scale, on one
--               serial multiplier in the vblank zone
--   K1 Mode (Stalks / Cells / Lace / Bands / Rays / Bubbles / Biomorph / Glass), K2 Real, K3 Imag, K4 Zoom,
--   K5 Weight, K6 Camera (luma -> c per pixel, and the light of the bands), S7 Map (Julia / Ship), S8 Plane,
--   S9 Conjugate, S10 Palette (Phosphor / Enamel), S11 Source (Video / Osc), P12 Morph (c along the boundary of
--   the Mandelbrot set: cauliflower .. dendrite)
-- Shell (from heirloom/lozenge, onevolt/gyre): generated avid, one latency, slewed camera path, output conditioning
-- (U, V one [1 2 2 2 2 2 2 2 1]/16 box with the per-line resync; Y [1 2 1]/4, aligned with it; luma 13/16, folded
-- into the palettes),
-- blanking gate, virtual 1080-line coordinates, colours in the hardware convention (U = Cr).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.dendrite_pkg.all;
use work.all;

architecture dendrite of program_top is
    constant C_M   : integer := 3;                 -- iteration units (2 clocks each); every sample passes twice
    constant C_LAT : integer := 32;                -- = processing_delay_clks (output register = stage C_LAT + 1)
    constant C_SIMG  : boolean := false;           -- simulation only: knobs without the glide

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
    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;
    -- glided knob (Q3) -> bipolar, a +-8 deadband (x 1.219 follows: +-0.30 in Q.11 at full)
    function f_dead(g : unsigned(12 downto 0)) return signed is
        variable d : signed(13 downto 0);
    begin
        d := signed(resize(g(12 downto 3), 14)) - 512;
        if d >= -8 and d <= 8 then
            d := (others => '0');
        elsif d > 0 then
            d := d - 8;
        else
            d := d + 8;
        end if;
        return d;
    end function;
    function f_sat8(v : unsigned) return unsigned is
        variable r : unsigned(7 downto 0);
    begin
        if v(v'high downto v'low + 8) /= 0 then r := (others => '1'); else r := v(v'low + 7 downto v'low); end if;
        return r;
    end function;
    -- (a + b) >> 3, low 5 bits
    function f_tone(a : unsigned(10 downto 0)) return unsigned is
    begin
        return a(7 downto 3);
    end function;

    -- camera cell store
    type t_lb is array (0 to 255) of std_logic_vector(15 downto 0);
    signal lb : t_lb := (others => x"0000");
    attribute no_rw_check : boolean;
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
    signal s_h2 : unsigned(11 downto 0) := (others => '0');
    signal s_la    : unsigned(11 downto 0) := (others => '0');
    signal s_cam   : unsigned(9 downto 0) := (others => '0');
    signal s_cfirst, s_cf1 : std_logic := '0';

    -- the camera at the colour stage (s_cam as it stands then: 19 pixels on from the sample, invisible in the
    -- slewed camera term)
    signal k4_cl : unsigned(4 downto 0) := (others => '0');       -- the camera's fill level (CAMLEV)
    signal k4_l3 : unsigned(2 downto 0) := (others => '0');       -- l5 / 4: the ground's darkening

    -- line pairs (progressive rasters): the even line's two ROM addresses, replayed on the odd line
    type t_ps is array (0 to 1023) of std_logic_vector(15 downto 0);
    signal ps : t_ps := (others => x"0000");
    attribute no_rw_check of ps : signal is true;
    signal p_wa, p_ra : unsigned(9 downto 0) := (others => '0');
    signal p_we : std_logic := '0';
    signal p_q  : std_logic_vector(15 downto 0) := x"0000";
    signal p_row, c_pair, p_odd : std_logic := '0';
    signal r_gax, r_iax : unsigned(8 downto 0);

    -- level line store: one entry per sample
    type t_ts is array (0 to 1023) of std_logic_vector(7 downto 0);
    signal ts : t_ts := (others => x"00");
    attribute no_rw_check of ts : signal is true;
    signal t_wa, t_ra, t_sc : unsigned(9 downto 0) := (others => '0');
    signal t_we : std_logic := '0';
    signal t_wd : std_logic_vector(7 downto 0) := x"00";
    signal t_q  : std_logic_vector(7 downto 0) := x"00";

    -- path table (zone reads) and palettes
    signal r_pa : unsigned(6 downto 0) := (others => '0');
    signal r_pq : std_logic_vector(31 downto 0) := (others => '0');
    signal r_ga, r_ia : unsigned(8 downto 0) := (others => '0');
    signal r_gq, r_iq : std_logic_vector(31 downto 0) := (others => '0');
    signal r_gf, r_if : std_logic_vector(31 downto 0) := (others => '0');

    -- output filter stores (as the shell)
    type t_dl is array (0 to 15) of std_logic_vector(31 downto 0);
    signal da, db : t_dl := (others => (others => '0'));
    attribute no_rw_check of da : signal is true;
    attribute no_rw_check of db : signal is true;
    signal s_dp : unsigned(3 downto 0) := to_unsigned(0, 4);
    signal s_dr : unsigned(3 downto 0) := to_unsigned(10, 4);
    signal s_dr2 : unsigned(3 downto 0) := to_unsigned(13, 4);
    signal s_qa, s_qb, s_fa, s_fb : std_logic_vector(31 downto 0) := (others => '0');

    -- oscillator source
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_osum : unsigned(7 downto 0) := (others => '0');

    -- timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_ysr  : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(12 downto 0) := (others => '0');
    signal zr_zc  : unsigned(7 downto 0) := (others => '0');
    signal zr_zone, zr_hi : std_logic := '0';
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- knobs (glided, Q3), mode, switches
    signal s_g2 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g3 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g4 : unsigned(12 downto 0) := to_unsigned(160 * 8, 13);
    signal s_g5 : unsigned(12 downto 0) := to_unsigned(420 * 8, 13);
    signal s_g6 : unsigned(12 downto 0) := to_unsigned(1023 * 8, 13);
    signal s_gp : unsigned(12 downto 0) := to_unsigned(700 * 8, 13);
    signal s_gm : unsigned(12 downto 0) := (others => '0');
    signal s_gd : signed(14 downto 0) := (others => '0');
    signal s_gr : unsigned(9 downto 0) := (others => '0');
    signal z_gp  : std_logic_vector(1 downto 0) := "00";
    signal z_gc  : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';
    signal s_mode : unsigned(2 downto 0) := (others => '0');
    signal c_mode : unsigned(2 downto 0) := (others => '0');
    signal c_ship, c_mand, c_conj, c_pal, c_osc : std_logic := '0';
    signal c_fil : std_logic := '0';
    signal z_sd   : std_logic := '0';
    signal z_vsh  : unsigned(3 downto 0) := to_unsigned(6, 4);

    -- LFO phases
    signal z_ph1, z_ph2, z_phh : unsigned(15 downto 0) := (others => '0');

    -- per-field intermediates
    signal r_fa : unsigned(7 downto 0) := (others => '0');
    signal r_fq : std_logic_vector(31 downto 0) := (others => '0');
    signal z_r0, z_dz : unsigned(14 downto 0) := (others => '0');
    signal z_s23  : unsigned(14 downto 0) := to_unsigned(18641, 15);
    signal z_p0r, z_p0i : signed(12 downto 0) := (others => '0');
    signal z_dr, z_di : unsigned(12 downto 0) := (others => '0');
    signal z_drn, z_din : std_logic := '0';
    signal z_pr, z_pi : signed(13 downto 0) := (others => '0');
    signal z_ex, z_ey : signed(5 downto 0) := (others => '0');
    signal z_cr, z_ci : signed(13 downto 0) := (others => '0');
    signal z_b2, z_b3 : signed(13 downto 0) := (others => '0');

    -- per-field results
    signal c_du   : unsigned(15 downto 0) := (others => '0');
    signal c_dvl  : signed(17 downto 0) := (others => '0');
    signal c_u0, c_v0 : signed(27 downto 0) := (others => '0');
    signal c_kr, c_ki : signed(13 downto 0) := (others => '0');      -- Julia c / Mandelbrot z0, Q2.11
    signal c_w3   : unsigned(9 downto 0) := to_unsigned(300, 10);
    signal c_ph   : unsigned(7 downto 0) := (others => '0');
    signal c_g6   : unsigned(4 downto 0) := (others => '0');

    -- field serial multiply: acc = a x b (15 x 12)
    signal f_a   : unsigned(26 downto 0) := (others => '0');
    signal f_b   : unsigned(11 downto 0) := (others => '0');
    signal f_acc : unsigned(26 downto 0) := (others => '0');
    signal z_fa  : unsigned(14 downto 0) := (others => '0');
    signal z_fb  : unsigned(11 downto 0) := (others => '0');
    signal z_sel : unsigned(2 downto 0) := (others => '0');
    signal z_pre, z_ld : std_logic := '0';

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    -- line engine and beam
    signal l_v : signed(27 downto 0) := (others => '0');
    signal l_s1 : std_logic := '0';
    signal b_u : signed(27 downto 0) := (others => '0');

    -- engine: index 0 = the loop register E (stage 3), index u + 1 = unit u's clock-B output
    type t_z16 is array (0 to C_M) of signed(15 downto 0);
    type t_z14 is array (0 to C_M) of signed(13 downto 0);
    type t_u13 is array (0 to C_M) of unsigned(12 downto 0);
    type t_u15 is array (0 to C_M) of unsigned(14 downto 0);
    type t_u7  is array (0 to C_M) of unsigned(6 downto 0);
    type t_u3  is array (0 to C_M) of unsigned(2 downto 0);
    type t_d   is array (0 to C_M) of std_logic_vector(5 downto 0);
    signal ex, ey : t_z16 := (others => (others => '0'));
    signal es, ecr, eci : t_z14 := (others => (others => '0'));
    signal elv, eps : std_logic_vector(0 to C_M) := (others => '0');
    signal ett : t_u7 := (others => (others => '1'));
    signal ekt, enn : t_u3 := (others => (others => '0'));
    signal eds : t_d := (others => (others => '0'));
    signal aX, aY : t_u13 := (others => (others => '0'));
    signal aS : t_u15 := (others => (others => '0'));
    signal acr, aci, acs : t_z14 := (others => (others => '0'));
    signal abig, alv, aps, asy, asg, esg : std_logic_vector(0 to C_M) := (others => '0');
    signal acd, att : t_u7 := (others => (others => '0'));
    signal akt, ann : t_u3 := (others => (others => '0'));
    signal ads : t_d := (others => (others => '0'));
    signal ph2 : std_logic := '0';

    -- entry (stage 2)
    signal p2_x, p2_y : signed(15 downto 0) := (others => '0');
    signal p2_cr, p2_ci, p2_s : signed(13 downto 0) := (others => '0');
    -- the final statistics of a sample, held for its two pixels (stage 17)
    signal f_tt : unsigned(6 downto 0) := (others => '1');
    signal f_kt, f_nn : unsigned(2 downto 0) := (others => '0');
    signal f_ds : std_logic_vector(5 downto 0) := (others => '0');
    signal f_lv, f_l1, f_p1 : std_logic := '0';

    -- colour pipeline (stages 18 .. 27)
    signal fp18, fp19, fp20, fp21, fp22 : std_logic := '0';
    signal f_lu : unsigned(4 downto 0) := (others => '0');
    signal k1_up : unsigned(16 downto 0) := (others => '0');
    signal k1_big : std_logic := '0';
    signal k1_nu, k2_nu, k3_nu, k4_nu : unsigned(6 downto 0) := (others => '0');
    signal k1_kt, k2_kt, k3_kt, k4_kt : unsigned(2 downto 0) := (others => '0');
    signal k1_ds, k2_ds, k3_ds, k4_ds : std_logic_vector(5 downto 5) := (others => '0');
    signal k1_lv, k2_lv, k3_lv, k4_lv : std_logic := '0';
    signal k2_lev, k2_lpr, k3_lev, k4_lev, k4_levf : unsigned(4 downto 0) := (others => '0');
    signal k3_dg : unsigned(5 downto 0) := (others => '0');
    signal k3_lit : signed(2 downto 0) := (others => '0');
    signal k4_pb : unsigned(7 downto 0) := (others => '0');
    signal k4_hf : unsigned(2 downto 0) := (others => '0');
    signal k4_bt : unsigned(4 downto 0) := (others => '0');
    signal k4_le2 : unsigned(4 downto 0) := (others => '0');
    signal k4_lit : signed(2 downto 0) := (others => '0');
    signal k6_y, k6_u, k6_v, k7_y, k7_u, k7_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal tg26 : std_logic := '0';
    signal s_y46, s_u46, s_v46 : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- output conditioning
    signal s_bau, s_bav, s_baud, s_bavd : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal s_bah : std_logic_vector(7 downto 0) := (others => '0');
    signal s_u48, s_v48, s_u50, s_v50, s_u51, s_v51 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_yl1, s_yl2, s_yl3, s_yl4, s_y50, s_y51 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_y53 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u53, s_v53 : unsigned(9 downto 0) := to_unsigned(512, 10);
    constant C_KY : unsigned(9 downto 0) := to_unsigned(64, 10);
    constant C_KU : unsigned(9 downto 0) := to_unsigned(512, 10);
    constant C_KV : unsigned(9 downto 0) := to_unsigned(512, 10);

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_gav_sr   : t_bit_shift := (others => '0');   -- s_gav_sr(k) = generated avid of the stage-(k+2) pixel
    type t_yr is array (0 to 255) of std_logic_vector(3 downto 0);
    signal yr : t_yr := (others => "1111");
    attribute no_rw_check of yr : signal is true;
    signal y_wp, y_rp : unsigned(7 downto 0) := (others => '0');
    signal y_q  : std_logic_vector(3 downto 0) := "1111";

begin

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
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

    p_ts : process(clk)
    begin
        if rising_edge(clk) then
            t_q <= ts(to_integer(t_ra));
            if t_we = '1' then ts(to_integer(t_wa)) <= t_wd; end if;
        end if;
    end process p_ts;

    p_ps : process(clk)
    begin
        if rising_edge(clk) then
            p_q <= ps(to_integer(p_ra));
            if p_we = '1' then ps(to_integer(p_wa)) <= std_logic_vector(r_ga(7 downto 0)) & std_logic_vector(r_ia(7 downto 0)); end if;
        end if;
    end process p_ps;

    -- the palette ROM addresses: an odd line of a pair takes the even line's (the store's output, aligned)
    r_gax <= c_pal & unsigned(p_q(15 downto 8)) when p_odd = '1' else r_ga;
    r_iax <= c_pal & unsigned(p_q(7 downto 0)) when p_odd = '1' else r_ia;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_pq <= C_DD_PATH(to_integer(r_pa));
            r_fq <= C_DD_FLD(to_integer(r_fa));
            r_gq <= C_DD_GND(to_integer(r_gax));
            r_iq <= C_DD_INK(to_integer(r_iax));
        end if;
    end process p_rom;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, per-field sequencer (one small operation per zone clock)
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_k1 : unsigned(9 downto 0);
        variable v_gw : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_xsr <= f_vstep_x(s_tid);
            s_ysr <= f_vstep_y(s_tid);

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

            s_avq <= data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;

            -- K1 Mode: eight equal zones, edge hysteresis (8 counts) except at the two ends of the travel
            v_k1 := unsigned(registers_in(0));
            if v_k1(6 downto 3) /= "0000" or v_k1(9 downto 7) = "000" then
                if v_k1(6 downto 3) /= "1111" or v_k1(9 downto 7) = "111" then
                    s_mode <= v_k1(9 downto 7);
                end if;
            end if;

            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                c_mode <= s_mode;
                if s_mode = 0 or s_mode = 2 or s_mode = 3 or s_mode = 5 then c_fil <= '1'; else c_fil <= '0'; end if;
                -- line pairs on the progressive rasters only (an interlaced source shows each line twice already)
                case to_integer(unsigned(s_tid)) is
                    when 0 | 1 | 2 | 8 | 10 => c_pair <= '0';
                    when others             => c_pair <= '1';
                end case;
                c_ship <= registers_in(6)(0);
                c_mand <= registers_in(6)(1);
                c_conj <= registers_in(6)(2);
                c_pal  <= registers_in(6)(3);
                c_osc  <= registers_in(6)(4);
                z_ph1 <= z_ph1 + 99;
                z_ph2 <= z_ph2 + 64;
                z_phh <= z_phh + 156;
                if s_xsr = 4 then z_sd <= '1'; else z_sd <= '0'; end if;
                case to_integer(s_ysr) is
                    when 1138 | 960            => z_vsh <= to_unsigned(2, 4);
                    when 576 | 480 | 512       => z_vsh <= to_unsigned(3, 4);
                    when others                => z_vsh <= to_unsigned(4, 4);
                end case;
            end if;
            g_wm1 <= s_w - 1;

            -- shared glide (1/8 of the gap per field, +-2 deadband)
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
                        if C_SIMG then v_gw := s_gr & "000"; else v_gw := unsigned(signed(s_gm) + s_gd(12 downto 0)); end if;
                        case to_integer(z_gc) is
                            when 0      => s_g2 <= v_gw;
                            when 1      => s_g3 <= v_gw;
                            when 2      => s_g4 <= v_gw;
                            when 3      => s_g5 <= v_gw;
                            when 4      => s_g6 <= v_gw;
                            when others => s_gp <= v_gw;
                        end case;
                        z_gp <= "00";
                        if z_gc = 5 then z_grun <= '0'; end if;
                        z_gc <= z_gc + 1;
                end case;
            end if;

            -- the field ROM (registered address, data captured a clock later): the view scale at K4's index and
            -- the next, the trap scale at K5's index, the ellipse's two sines; the path table either side of P12
            r_fa <= (others => '0');
            if s_zone = '1' then
                case to_integer(s_zc) is
                    when 20 => r_fa <= s_g4(12 downto 5);
                    when 21 => if s_g4(12 downto 5) = 255 then r_fa <= s_g4(12 downto 5); else r_fa <= s_g4(12 downto 5) + 1; end if;
                    when 22 => r_fa <= s_g5(12 downto 5);
                    when 23 => r_fa <= z_ph1(15 downto 8) + 64;
                    when 24 => r_fa <= z_ph2(15 downto 8);
                    when others => null;
                end case;
                case to_integer(s_zc) is
                    when 22 => z_r0 <= unsigned(r_fq(31 downto 17));
                    when 23 => z_dz <= z_r0 - unsigned(r_fq(31 downto 17));
                    when 24 => c_w3 <= unsigned(r_fq(16 downto 7));
                    when 25 => z_ex <= signed(r_fq(5 downto 0));
                    when 26 => z_ey <= signed(r_fq(5 downto 0));
                    when others => null;
                end case;
            end if;
            if s_zone = '1' and s_zc = 30 then r_pa <= resize(s_gp(12 downto 7), 7); end if;
            if s_zone = '1' and s_zc = 31 then r_pa <= resize(s_gp(12 downto 7), 7) + 1; end if;
            if s_zone = '1' and s_zc = 32 then z_p0r <= signed(r_pq(25 downto 13)); z_p0i <= signed(r_pq(12 downto 0)); end if;
            if s_zone = '1' and s_zc = 33 then
                if signed(r_pq(25 downto 13)) >= z_p0r then z_dr <= unsigned(signed(r_pq(25 downto 13)) - z_p0r); z_drn <= '0';
                else z_dr <= unsigned(z_p0r - signed(r_pq(25 downto 13))); z_drn <= '1'; end if;
                if signed(r_pq(12 downto 0)) >= z_p0i then z_di <= unsigned(signed(r_pq(12 downto 0)) - z_p0i); z_din <= '0';
                else z_di <= unsigned(z_p0i - signed(r_pq(12 downto 0))); z_din <= '1'; end if;
            end if;

            -- serial multiply slots: slot k loads at zc = 48 + 32 k (16 iterations), the result is captured at
            -- sub-step 12 of zone slot k + 2, the laws follow at sub-step 13 (registered zone counter copy)
            z_pre <= '0';
            if s_zone = '1' and s_zc >= 46 and s_zc <= 46 + 32 * 5 and s_zc(4 downto 0) = "01110" then
                z_sel <= resize(shift_right(s_zc - 46, 5), 3); z_pre <= '1';
            end if;
            z_ld <= z_pre;
            if z_pre = '1' then
                case to_integer(z_sel) is
                    when 0  => z_fa <= resize(z_dz, 15); z_fb <= resize(s_g4(4 downto 0), 12);
                    when 1  => z_fa <= resize(z_dr, 15); z_fb <= resize(s_gp(6 downto 0), 12);
                    when 2  => z_fa <= resize(z_di, 15); z_fb <= resize(s_gp(6 downto 0), 12);
                    when 3  => z_fa <= z_s23; z_fb <= s_ysr;
                    when 4  => z_fa <= z_s23; if z_sd = '1' then z_fb <= to_unsigned(720, 12); else z_fb <= to_unsigned(960, 12); end if;
                    when others => z_fa <= z_s23; z_fb <= to_unsigned(540, 12);
                end case;
            end if;
            if z_ld = '1' then
                f_acc <= (others => '0');
                f_a <= resize(z_fa, 27);
                f_b <= z_fb;
            else
                if f_b(0) = '1' then f_acc <= f_acc + f_a; end if;
                f_a <= f_a(25 downto 0) & '0';
                f_b <= '0' & f_b(11 downto 1);
            end if;

            -- captures (sub-step 12 of zone slot k + 2) and laws (sub-step 13)
            zr_zone <= s_zone; zr_zc <= s_zc(7 downto 0); zr_hi <= '0';
            if s_zc(12 downto 8) = "00000" then zr_hi <= '1'; end if;
            if zr_zone = '1' and zr_hi = '1' then
                case to_integer(zr_zc(4 downto 0)) is
                    when 12 =>
                        case to_integer(zr_zc(7 downto 5)) is
                            when 2  => z_s23 <= z_r0 - f_acc(19 downto 5);
                            when 3  => if z_drn = '1' then z_pr <= resize(z_p0r, 14) - signed(resize(f_acc(19 downto 7), 14));
                                       else z_pr <= resize(z_p0r, 14) + signed(resize(f_acc(19 downto 7), 14)); end if;
                            when 4  => if z_din = '1' then z_pi <= resize(z_p0i, 14) - signed(resize(f_acc(19 downto 7), 14));
                                       else z_pi <= resize(z_p0i, 14) + signed(resize(f_acc(19 downto 7), 14)); end if;
                            when 5  => c_dvl <= -signed(resize(f_acc(24 downto 8), 18));
                            when 6  => c_u0 <= shift_left(resize(z_cr, 28), 12) - signed(resize(f_acc(24 downto 0), 28));
                            when 7  => c_v0 <= shift_left(resize(z_ci, 28), 12) + signed(resize(f_acc(24 downto 0), 28));
                            when others => null;
                        end case;
                    when 13 =>
                        case to_integer(zr_zc(7 downto 5)) is
                            when 1  =>
                                -- the K2 / K3 offsets, step 1: the deadband
                                z_b2 <= f_dead(s_g2); z_b3 <= f_dead(s_g3);
                            when 3  =>
                                -- step 2 (in place): x 1.219 (Q.11, +-0.30 at full); Ship (Julia plane) moves c 0.3 down
                                z_b2 <= z_b2 + shift_right(z_b2, 2) - shift_right(z_b2, 5);
                                if c_ship = '1' and c_mand = '0' then
                                    z_b3 <= z_b3 + shift_right(z_b3, 2) - shift_right(z_b3, 5) - 614;
                                else
                                    z_b3 <= z_b3 + shift_right(z_b3, 2) - shift_right(z_b3, 5);
                                end if;
                            when 2  =>
                                case to_integer(s_xsr) is
                                    when 4      => c_du <= resize(z_s23 & '0', 16);
                                    when 3      => c_du <= resize(z_s23, 16) + resize(z_s23(14 downto 1), 16);
                                    when others => c_du <= resize(z_s23, 16);
                                end case;
                            when 4  =>
                                -- Julia: c = path + offsets + ellipse; Mandelbrot: z0 = offsets + ellipse and the
                                -- view centre = path / 2 - 0.4
                                if c_mand = '1' then
                                    c_kr <= z_b2 + resize(z_ex, 14);
                                    c_ki <= z_b3 + resize(z_ey, 14);
                                    z_cr <= shift_right(z_pr, 1) - 819;
                                    z_ci <= shift_right(z_pi, 1);
                                else
                                    c_kr <= z_pr + z_b2 + resize(z_ex, 14);
                                    c_ki <= z_pi + z_b3 + resize(z_ey, 14);
                                    z_cr <= (others => '0'); z_ci <= (others => '0');
                                end if;
                            when others => null;
                        end case;
                    when others => null;
                end case;
            end if;
            c_ph <= z_phh(15 downto 8);
            c_g6 <= s_g6(12 downto 8);

            s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop s_gav_sr(i) <= s_gav_sr(i - 1); end loop;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start after the source's avid rise, field-latched width)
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
    -- Source side: camera luma ((Y >> 2) - 16, 8-px cells, vertical slew, two horizontal slews) x K6, or the
    -- Osc lattice at twice the level: s_cam, the per-pixel offset added to c
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_o : signed(15 downto 0);
        variable v_d : signed(12 downto 0);
        variable v_e : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            -- Osc: a slow diagonal triangle field of the view's own coordinates (u + v), drifting one step a field
            v_o := b_u(27 downto 12) + l_v(27 downto 12) + signed(resize(s_ot & "0000", 16));
            v_s := resize(f_tri7(unsigned(v_o(11 downto 4))), 8);
            v_s := v_s(6 downto 0) & '0';
            s_osum <= v_s;
            if s_zgo = '1' then s_ot <= s_ot + 1; end if;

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
                when 2      => v_d := signed(resize(s_old, 13)) + shift_right(v_d, 2);
                when 3      => v_d := signed(resize(s_old, 13)) + shift_right(v_d, 3);
                when others => v_d := signed(resize(s_old, 13)) + shift_right(v_d, 4);
            end case;
            if s_cf1 = '1' then s_new <= s_sum8 & '0'; else s_new <= unsigned(v_d(11 downto 0)); end if;
            s_wcell <= s_fcell;
            s_f2    <= s_f1;
            s_lb_we <= s_f2;
            s_lb_wa <= s_wcell;
            s_lb_wd <= "0000" & std_logic_vector(s_new);

            if s_cfirst = '1' then s_lv <= s_sum8 & '0'; else s_lv <= unsigned(s_lb_q(11 downto 0)); end if;
            v_e  := signed(resize(s_lv, 13)) - signed(resize(s_h2, 13));
            v_e  := signed(resize(s_h2, 13)) + shift_right(v_e, 3);
            s_h2 <= unsigned(v_e(11 downto 0));
            s_la  <= s_h2(11 downto 5) * c_g6;
            if c_osc = '1' then s_cam <= s_la(11 downto 2); else s_cam <= resize(s_la(11 downto 3), 10); end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- Line engine and beam: the zoomed view, Q4.23 (u along the line, v per line)
    ---------------------------------------------------------------------------
    p_beam : process(clk)
    begin
        if rising_edge(clk) then
            if s_zone = '1' and s_zc = 1000 then l_s1 <= '1'; else l_s1 <= '0'; end if;
            -- the line's v advances when the generated avid falls (after its last pixel entered the engine)
            if l_s1 = '1' then
                l_v <= c_v0;
            elsif g_avid = '0' and s_gav_sr(0) = '1' then
                l_v <= l_v + resize(c_dvl, 28);
            end if;
            if g_start = '1' then
                b_u <= c_u0;
            elsif g_avid = '1' then
                b_u <= b_u + signed(resize(c_du, 28));
            end if;
        end if;
    end process p_beam;

    ---------------------------------------------------------------------------
    -- Engine.  Stage 2: the entry (Julia: z0 = pixel, c = K + camera; Mandelbrot: z0 = K, c = pixel + camera)
    -- and s0 = x0 + y0.  Stage 3: the loop register E (a new sample on an even column, else the first pass coming
    -- back from the chain's end).  Unit u: clock A (stage 4 + 2u), clock B (stage 5 + 2u); pass 2 = 7 stages later.
    ---------------------------------------------------------------------------
    p_eng : process(clk)
        variable v_x0, v_y0 : signed(15 downto 0);
        variable v_ax, v_ay : unsigned(11 downto 0);
        variable v_as : unsigned(12 downto 0);
        variable v_mx, v_my, v_m : unsigned(6 downto 0);
        variable v_s8x, v_s8y : unsigned(7 downto 0);
        variable v_re, v_im : signed(15 downto 0);
        variable v_sn, v_ci, v_cs : signed(13 downto 0);
        variable v_ev, v_sg, v_big : std_logic;
        variable v_s17 : signed(16 downto 0);
        variable v_q : unsigned(13 downto 0);
        variable v_q6 : unsigned(4 downto 0);
        variable v_ok : std_logic;
    begin
        if rising_edge(clk) then
            -- 2: entry
            if c_mand = '1' then
                v_x0 := resize(c_kr, 16); v_y0 := resize(c_ki, 16);
                p2_cr <= b_u(25 downto 12) - signed(resize(s_cam, 14));
                p2_ci <= l_v(25 downto 12) + signed(resize(s_cam, 14));
            else
                v_x0 := b_u(27 downto 12); v_y0 := l_v(27 downto 12);
                p2_cr <= c_kr - signed(resize(s_cam, 14));
                p2_ci <= c_ki + signed(resize(s_cam, 14));
            end if;
            p2_x <= v_x0; p2_y <= v_y0;
            v_s17 := resize(v_x0, 17) + resize(v_y0, 17);
            p2_s <= v_s17(13 downto 0);
            -- ph2 = 0 when the stage-2 pixel is at an even column
            if g_avid = '1' and s_gav_sr(0) = '0' then ph2 <= '0'; else ph2 <= not ph2; end if;
            -- 3: the loop register
            if ph2 = '0' then
                ex(0) <= p2_x; ey(0) <= p2_y; es(0) <= p2_s; ecr(0) <= p2_cr; eci(0) <= p2_ci; esg(0) <= '0';
                elv(0) <= '1'; ett(0) <= (others => '1'); ekt(0) <= (others => '0'); enn(0) <= (others => '0');
                eds(0) <= (others => '0'); eps(0) <= '0';
            else
                ex(0) <= ex(C_M); ey(0) <= ey(C_M); es(0) <= es(C_M); ecr(0) <= ecr(C_M); eci(0) <= eci(C_M); esg(0) <= esg(C_M);
                elv(0) <= elv(C_M); ett(0) <= ett(C_M); ekt(0) <= ekt(C_M); enn(0) <= enn(C_M);
                eds(0) <= eds(C_M); eps(0) <= '1';
            end if;

            for k in 0 to C_M - 1 loop
                -- clock A: magnitudes (ones' complement), squares, size test, trap candidate, sign selection
                for b in 0 to 11 loop
                    v_ax(b) := ex(k)(b) xor ex(k)(15);
                    v_ay(b) := ey(k)(b) xor ey(k)(15);
                end loop;
                for b in 0 to 12 loop
                    v_as(b) := es(k)(b) xor es(k)(13);
                end loop;
                -- every unit squares the top bits (Q.10) and shifts back
                aX(k) <= f_sq11t(v_ax(11 downto 1)) & '0';
                aY(k) <= f_sq11t(v_ay(11 downto 1)) & '0';
                aS(k) <= f_sq12t(v_as(12 downto 1)) & '0';
                if (ex(k)(15 downto 12) = "0000" or ex(k)(15 downto 12) = "1111") and
                   (ey(k)(15 downto 12) = "0000" or ey(k)(15 downto 12) = "1111") then
                    v_big := '0';
                else
                    v_big := '1';
                end if;
                abig(k) <= v_big;
                v_s8x := f_sat8(v_ax); v_s8y := f_sat8(v_ay);          -- the trap: 7 bits, 2^-10
                v_mx := v_s8x(7 downto 1); v_my := v_s8y(7 downto 1);
                if v_big = '1' then v_m := (others => '1');            -- |x| or |y| >= 2: the magnitudes wrapped
                elsif v_mx < v_my then v_m := v_mx; else v_m := v_my; end if;
                acd(k) <= v_m;
                -- Ship and Conjugate as a conjugated c: Ship squares |x| + i|y| (= z^2, conjugated when x y < 0),
                -- Conjugate iterates conj(z)^2 + c (= z^2 + conj(c) on the even iterations); tracking the orbit in
                -- the conjugated frame, both become ci -> -ci (ones' complement) on the iterations named
                if k mod 2 = 0 then v_ev := not eps(k); else v_ev := eps(k); end if;     -- iteration u + 3 p even
                v_sg := (c_ship and (ex(k)(15) xor ey(k)(15))) xor (c_conj and v_ev);
                -- the carried ci may arrive complemented (esg): complement again where the two states differ
                if (v_sg xor esg(k)) = '1' then v_ci := not eci(k); else v_ci := eci(k); end if;
                asg(k) <= v_sg;
                asy(k) <= ey(k)(15);
                acr(k) <= ecr(k); aci(k) <= v_ci;
                v_cs := ecr(k) + v_ci;
                acs(k) <= v_cs;
                alv(k) <= elv(k); att(k) <= ett(k); akt(k) <= ekt(k); ann(k) <= enn(k); ads(k) <= eds(k); aps(k) <= eps(k);

                -- clock B: re = X - Y + cr; im = (S - X) + (ci - Y) = 2xy + ci; s' = re + im = (S - 2Y) + cs
                v_re := signed(resize(aX(k), 16)) - signed(resize(aY(k), 16)) + resize(acr(k), 16);
                v_im := (signed(resize(aS(k), 16)) - signed(resize(aX(k), 16))) + (resize(aci(k), 16) - signed(resize(aY(k), 16)));
                v_sn := (signed(aS(k)(13 downto 0)) - signed(aY(k)(12 downto 0) & '0')) + acs(k);
                ex(k + 1) <= v_re; ey(k + 1) <= v_im; es(k + 1) <= v_sn;
                ecr(k + 1) <= acr(k); eci(k + 1) <= aci(k); esg(k + 1) <= asg(k); eps(k + 1) <= aps(k);
                v_q := resize(aX(k), 14) + resize(aY(k), 14);
                if v_q(13) = '1' then v_q6 := (others => '1'); else v_q6 := v_q(12 downto 8); end if;
                if alv(k) = '1' and abig(k) = '0' and v_q <= 8192 then v_ok := '1'; else v_ok := '0'; end if;
                elv(k + 1) <= v_ok;
                if v_ok = '1' then
                    eds(k + 1) <= asy(k) & std_logic_vector(v_q6);
                    enn(k + 1) <= ann(k) + 1;
                else
                    eds(k + 1) <= ads(k); enn(k + 1) <= ann(k);
                end if;
                if (k >= 1 or aps(k) = '1') and alv(k) = '1' and acd(k) < att(k) then
                    ett(k + 1) <= acd(k);
                    if aps(k) = '1' then ekt(k + 1) <= to_unsigned(k + C_M, 3); else ekt(k + 1) <= to_unsigned(k, 3); end if;
                else
                    ett(k + 1) <= att(k); ekt(k + 1) <= akt(k);
                end if;
            end loop;

            -- 17: the second pass's results, held for the sample's two pixels; the sample to the left; the sample
            -- above (the trap line store)
            if eps(C_M) = '1' then
                f_tt <= ett(C_M); f_kt <= ekt(C_M); f_nn <= enn(C_M); f_ds <= eds(C_M); f_lv <= elv(C_M);
            end if;
            f_p1 <= eps(C_M);
        end if;
    end process p_eng;

    -- level line store: write each sample's level at its second clock (stage 19), read one sample ahead; f_l1
    -- marks the field's first line (no line above)
    p_tsa : process(clk)
    begin
        if rising_edge(clk) then
            t_we <= '0';
            if s_gav_sr(17) = '0' then
                t_sc <= (others => '0');
                if s_gav_sr(16) = '1' then t_ra <= to_unsigned(1, 10); else t_ra <= (others => '0'); end if;
            elsif fp19 = '1' then
                t_we <= '1'; t_wa <= t_sc; t_wd <= "000" & std_logic_vector(k2_lev);
                t_sc <= t_sc + 1; t_ra <= t_sc + 2;
            end if;
            if fp18 = '1' then f_lu <= unsigned(t_q(4 downto 0)); end if;
            if s_zone = '1' then f_l1 <= '1';
            elsif s_gav_sr(18) = '1' and s_gav_sr(17) = '0' then f_l1 <= '0'; end if;

            -- line pairs: p_ra = the sample at stage 22 (stepped on its first clock at 21, so the store's output
            -- is the even line's addresses while r_ga holds the sample); the even line writes r_ga / r_ia there
            p_we <= '0';
            if s_gav_sr(17) = '0' and s_gav_sr(23) = '0' then
                p_ra <= (others => '1');
            elsif fp20 = '1' then
                p_ra <= p_ra + 1;
            end if;
            if fp22 = '1' then                  -- the write lands a clock later, r_ga still holding the sample
                p_we <= c_pair and not p_row;
                p_wa <= p_ra;
            end if;
            if s_zone = '1' then p_row <= '0';
            elsif s_gav_sr(24) = '1' and s_gav_sr(23) = '0' then p_row <= not p_row; end if;
            p_odd <= c_pair and p_row;
        end if;
    end process p_tsa;

    ---------------------------------------------------------------------------
    -- Colour (stages 18 .. 27)
    ---------------------------------------------------------------------------
    p_col : process(clk)
        variable v_u3 : unsigned(7 downto 0);
        variable v_dx, v_dy, v_ax6, v_ay6 : signed(5 downto 0);
        variable v_dl : signed(11 downto 0);
        variable v_l  : signed(6 downto 0);
        variable v_nu : unsigned(6 downto 0);
        variable v_pb : unsigned(7 downto 0);
        variable v_tc : unsigned(3 downto 0);
        variable v_hf : unsigned(8 downto 0);
        variable v_b, v_sx : std_logic;
        variable v_tone : unsigned(4 downto 0);
        variable v_dk, v_sh : unsigned(2 downto 0);
        variable v_hue : unsigned(2 downto 0);
        variable v_il, v_le2 : unsigned(4 downto 0);
        variable v_lit : signed(6 downto 0);
        variable v_t10 : unsigned(10 downto 0);
        variable v_y  : signed(11 downto 0);
        variable v_w  : unsigned(10 downto 0);
        variable v_x6 : unsigned(6 downto 0);
        variable v_bb : unsigned(2 downto 0);
        variable v_s4 : signed(3 downto 0);
        variable v_dkw : unsigned(3 downto 0);
        variable v_l5 : unsigned(4 downto 0);
        variable v_bt : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            fp18 <= f_p1; fp19 <= fp18; fp20 <= fp19; fp21 <= fp20; fp22 <= fp21;
            -- 18: the level product (the 7-bit trap x the Weight), the band
            k1_up <= f_tt * c_w3;
            if f_tt = 127 then k1_big <= '1'; else k1_big <= '0'; end if;
            k1_nu <= resize(f_nn & "000", 7) + resize(C_DD_GQ(to_integer(unsigned(f_ds(4 downto 0)))), 7);
            k1_kt <= f_kt; k1_ds <= f_ds(5 downto 5); k1_lv <= f_lv;
            -- 19: the level (31 = on the trap .. 0)
            v_u3 := f_sat8(k1_up(16 downto 7));
            if k1_big = '1' then k2_lev <= (others => '0'); else k2_lev <= 31 - v_u3(7 downto 3); end if;
            k2_lpr <= k2_lev;
            k2_nu <= k1_nu; k2_kt <= k1_kt; k2_ds <= k1_ds; k2_lv <= k1_lv;
            -- 20 (loaded on a sample's first clock at 19): the level's slopes to the left and from above, folded
            -- at once into the density measure dg = |dx| / 2 + |dy| and the Glass bevel -(dx + dy)
            if s_gav_sr(17) = '1' and s_gav_sr(18) = '0' then
                v_dx := (others => '0');
            else
                v_dx := signed(resize(k2_lev, 6)) - signed(resize(k2_lpr, 6));
            end if;
            if f_l1 = '1' then
                v_dy := (others => '0');
            else
                v_dy := signed(resize(k2_lev, 6)) - signed(resize(f_lu, 6));
            end if;
            if fp19 = '1' then
                v_ax6 := abs(v_dx); v_ay6 := abs(v_dy);
                k3_dg <= resize(unsigned(v_ax6(5 downto 1)), 6) + unsigned(v_ay6);
                v_lit := -(resize(v_dx, 7) + resize(v_dy, 7));
                if v_lit < -3 then k3_lit <= to_signed(-3, 3); elsif v_lit > 3 then k3_lit <= to_signed(3, 3); else k3_lit <= v_lit(2 downto 0); end if;
                k3_lev <= k2_lev; k3_nu <= k2_nu; k3_kt <= k2_kt; k3_ds <= k2_ds; k3_lv <= k2_lv;
            end if;
            -- 21: density fade (filament modes: the level falls by more than ~4 per pixel), the band phase pb and
            -- the depth hue
            if c_fil = '1' then
                v_dl := signed(resize(k3_dg & "00", 12)) + signed(resize(k3_dg, 12)) - 15;
                v_dl := shift_right(v_dl, 1);
                if v_dl < 0 then v_dl := (others => '0'); elsif v_dl > 24 then v_dl := to_signed(24, 12); end if;
            else
                v_dl := (others => '0');
            end if;
            v_l := signed(resize(k3_lev, 7)) - v_dl(6 downto 0);
            if k3_lev = 0 then
                k4_levf <= (others => '0');
            elsif k3_lev <= 4 then
                if v_l < signed(resize(k3_lev, 7)) then k4_levf <= k3_lev; else k4_levf <= unsigned(v_l(4 downto 0)); end if;
            elsif v_l < 4 then
                k4_levf <= to_unsigned(4, 5);
            else
                k4_levf <= unsigned(v_l(4 downto 0));
            end if;
            v_pb := resize(k3_nu, 8) + resize(c_ph(7 downto 1), 8);
            k4_pb <= v_pb;
            v_hf := resize(k3_kt * to_unsigned(24, 5), 9) + resize(v_pb, 9);
            k4_hf <= v_hf(5 downto 3);
            v_x6 := resize(shift_right(resize(k3_lev, 7) * 3, 2), 7);
            k4_le2 <= v_x6(4 downto 0);
            -- Biomorph's pane tone: the closest approach's iteration x 6 + the drift
            v_bt := (k3_kt & "00") + (k3_kt & '0') + resize(v_pb(6 downto 5), 5);
            k4_bt <= v_bt;
            k4_lit <= k3_lit;
            k4_lev <= k3_lev; k4_nu <= k3_nu; k4_kt <= k3_kt; k4_ds <= k3_ds; k4_lv <= k3_lv;
            -- the camera (l5 = s_cam / 16, saturated): its fill level and the ground's darkening, held for the
            -- sample's two clocks at 22
            if fp20 = '1' then
                if s_cam(9) = '1' then v_l5 := (others => '1'); else v_l5 := s_cam(8 downto 4); end if;
                k4_cl <= resize(C_DD_CAM(to_integer(v_l5)), 5);
                k4_l3 <= v_l5(4 downto 2);
            end if;
            -- 22: the mode's palette indices -> the two ROM addresses (pb = the band index + the phase drift)
            v_nu := k4_nu;
            v_pb := k4_pb;
            v_tc := v_pb(5 downto 2);
            v_b := k4_ds(5); v_sx := k4_nu(3);              -- Rays: the band's parity stands in for sign x
            if v_b = '1' then v_bb := "001"; else v_bb := "000"; end if;
            v_hf := "000000" & k4_hf;
            v_le2 := k4_le2;
            v_hue := (others => '0'); v_il := (others => '0'); v_dk := (others => '0'); v_tone := (others => '0');
            case to_integer(c_mode) is
                when 0 =>       -- Stalks
                    if c_pal = '0' then
                        v_tone := to_unsigned(28, 5) + resize(v_pb(4 downto 2), 5);
                        if k4_lv = '1' then v_dk := to_unsigned(6, 3); else v_dk := to_unsigned(5, 3) - v_bb; end if;
                        v_hue := v_hf(2 downto 0); v_il := k4_levf;
                    else
                        v_tone := v_pb(5 downto 1);
                        if k4_levf >= 26 then v_dk := to_unsigned(7, 3); else v_dk := resize(shift_right(k4_levf + 2, 2), 3); end if;
                    end if;
                when 1 =>       -- Cells
                    v_tone := v_b & v_tc;
                    if c_pal = '0' then
                        if v_b = '1' then v_dk := to_unsigned(0, 3); else v_dk := to_unsigned(2, 3); end if;
                        v_hue := v_tc(2 downto 0); v_il := v_le2;
                    else                        -- flat enamel cells, the stalks only a shade
                        v_dk := ("00" & (not v_bb(0))) + ("00" & k4_lev(4));
                    end if;
                when 2 =>       -- Lace: stalks over the cell checker (the checker at a lower contrast)
                    v_tone := v_b & v_tc;
                    if c_pal = '0' then
                        if v_b = '1' then v_dk := to_unsigned(2, 3); else v_dk := to_unsigned(4, 3); end if;
                        v_hue := v_hf(2 downto 0); v_il := k4_levf;
                    else
                        if k4_levf >= 26 then v_dk := to_unsigned(7, 3);
                        elsif shift_right(k4_levf + 2, 2) > resize(not v_bb(0 downto 0), 5) then v_dk := resize(shift_right(k4_levf + 2, 2), 3);
                        else v_dk := "00" & (not v_bb(0)); end if;
                    end if;
                when 3 =>       -- Bands
                    v_tone := v_pb(4 downto 0);
                    v_dk := v_bb;
                when 4 =>       -- Rays
                    v_tone := v_sx & v_b & v_pb(5 downto 3);
                    if c_pal = '0' then
                        v_dk := to_unsigned(1, 3) - v_bb;
                        v_hue := (v_sx & v_b & '0') + resize(v_pb(7 downto 5), 3);
                        v_il := v_le2;
                    else
                        v_dk := resize(shift_right(k4_lev, 3), 3);
                    end if;
                when 5 =>       -- Bubbles
                    v_tone := v_pb(5 downto 1);
                    case to_integer(v_nu(2 downto 0)) is
                        when 0 | 7  => v_sh := to_unsigned(2, 3);
                        when 1 | 6  => v_sh := to_unsigned(4, 3);
                        when 2 | 5  => v_sh := to_unsigned(5, 3);
                        when others => v_sh := to_unsigned(6, 3);
                    end case;
                    if c_pal = '0' then
                        v_dk := 7 - v_sh;
                        v_hue := v_pb(5 downto 3) + 4;
                        if v_sh >= 6 then v_il := to_unsigned(12, 5); end if;
                    else
                        v_dk := shift_right(7 - v_sh, 1);
                    end if;
                when 6 =>       -- Biomorph (Pickover): dark bodies where the orbit came near an axis, on a flat
                                -- ground; the bodies' panes by the iteration of the closest approach
                    v_tone := k4_bt;
                    if c_pal = '0' then
                        if k4_levf >= 24 then v_dk := to_unsigned(7, 3); else v_dk := resize(shift_right(k4_levf, 2), 3) + 1; end if;
                        v_hue := v_hf(2 downto 0); v_il := resize(shift_right(k4_levf, 1), 5);
                    else
                        if k4_levf >= 26 then v_dk := to_unsigned(7, 3); else v_dk := resize(shift_right(k4_levf + 2, 2), 3); end if;
                    end if;
                when others =>  -- Glass
                    v_t10 := resize(v_pb, 11) + resize(v_pb(7 downto 1), 11);
                    v_tone := v_t10(4 downto 0);
                    if c_pal = '0' then
                        v_s4 := to_signed(3, 4) - resize(k4_lit, 4); v_dk := unsigned(v_s4(2 downto 0));
                        v_hue := v_hf(2 downto 0);
                        if k4_lev >= 24 then v_il := k4_lev - 16; end if;
                    else
                        v_s4 := to_signed(2, 4) - resize(k4_lit, 4);
                        if k4_lit > 2 then v_dk := (others => '0'); else v_dk := unsigned(v_s4(2 downto 0)); end if;
                    end if;
            end case;
            -- the camera lights the band layer: a luminous fill (CAMLEV) under the filaments, in the band's hue
            -- from four ink hues of near-equal luma (0, 3, 5, 7); the ground gives way under the light
            if k4_cl > v_il then
                v_il := k4_cl;
                v_hue := v_pb(4) & v_pb(3) & (v_pb(4) or v_pb(3));
            end if;
            v_dkw := resize(v_dk, 4) + resize(k4_l3, 4);
            if v_dkw > 7 then v_dk := to_unsigned(7, 3); else v_dk := v_dkw(2 downto 0); end if;
            r_ga <= c_pal & v_tone & v_dk;
            r_ia <= c_pal & v_hue & v_il;
            -- 23: block RAM; 24: fabric copies; 25: ground + ink, clamped
            r_gf <= r_gq; r_if <= r_iq;
            v_y := signed(resize(unsigned(r_gf(31 downto 22)), 12)) + signed(resize(unsigned(r_if(31 downto 22)), 12)) - 64;
            if v_y > 776 then k6_y <= to_unsigned(776, 10); else k6_y <= unsigned(v_y(9 downto 0)); end if;
            k6_u <= unsigned(r_gf(21 downto 12)) + unsigned(r_if(21 downto 12)) - 512;    -- the palettes never wrap
            k6_v <= unsigned(r_gf(11 downto 2)) + unsigned(r_if(11 downto 2)) - 512;
            -- 26: one pixel later; 27: the odd pixel of a pair = the mean of its sample's luma and the next (the
            -- chroma is held: the box after this blurs it anyway), black off the generated avid (tg26 = the parity
            -- of the stage-26 pixel)
            k7_y <= k6_y; k7_u <= k6_u; k7_v <= k6_v;
            if s_gav_sr(23) = '1' and s_gav_sr(24) = '0' then tg26 <= '0'; else tg26 <= not tg26; end if;
            if s_gav_sr(24) = '0' then
                s_y46 <= C_KY; s_u46 <= C_KU; s_v46 <= C_KV;
            else
                if tg26 = '1' and s_gav_sr(23) = '1' then
                    v_w := resize(k6_y, 11) + resize(k7_y, 11); s_y46 <= v_w(10 downto 1);
                else
                    s_y46 <= k7_y;
                end if;
                s_u46 <= k7_u; s_v46 <= k7_v;
            end if;
            s_bah <= s_bah(6 downto 0) & s_gav_sr(24);
        end if;
    end process p_col;

    ---------------------------------------------------------------------------
    -- Output filter stores
    ---------------------------------------------------------------------------
    p_dl : process(clk)
    begin
        if rising_edge(clk) then
            s_dp <= s_dp + 1; s_dr <= s_dr + 1; s_dr2 <= s_dr2 + 1;
            s_qa <= da(to_integer(s_dr));
            da(to_integer(s_dp)) <= "00" & std_logic_vector(s_y46) & std_logic_vector(s_u46) & std_logic_vector(s_v46);
            s_qb <= db(to_integer(s_dr2));
            db(to_integer(s_dp)) <= "000000000000" & std_logic_vector(s_u48) & std_logic_vector(s_v48);
            s_fa <= s_qa;                               -- = the box input 8 pixels back
            s_fb <= s_qb;                               -- = the box output 4 pixels back
        end if;
    end process p_dl;

    ---------------------------------------------------------------------------
    -- Output conditioning: U and V through a [1 2 2 2 2 2 2 2 1]/16 box (the running sums snap back to black
    -- once 8 blank samples are in) and 4 pixels of delay; Y through [1 2 1]/4 taken 8 pixels back (so luma and
    -- chroma stay aligned); the blanking gate (luma 13/16 is in the palettes: drawn luma at most 776)
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_sc : unsigned(13 downto 0);
        variable v_y  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- box A: stage 28 sums, stage 29 output
            if s_bah = "00000000" then
                s_bau <= C_KU & "000"; s_bav <= C_KV & "000";
            else
                s_bau <= s_bau + s_u46 - unsigned(s_fa(19 downto 10));
                s_bav <= s_bav + s_v46 - unsigned(s_fa(9 downto 0));
            end if;
            s_baud <= s_bau; s_bavd <= s_bav;
            if s_gav_sr(26) = '1' then
                v_sc := resize(s_bau, 14) + s_baud; s_u48 <= v_sc(13 downto 4);
                v_sc := resize(s_bav, 14) + s_bavd; s_v48 <= v_sc(13 downto 4);
            else
                s_u48 <= C_KU; s_v48 <= C_KV;
            end if;
            -- 31: the box output 4 pixels later (centred 8 pixels back, with the luma)
            s_u50 <= unsigned(s_fb(19 downto 10)); s_v50 <= unsigned(s_fb(9 downto 0));
            -- luma: [1 2 1] centred 8 pixels back (stage 31)
            s_yl1 <= unsigned(s_fa(29 downto 20)); s_yl2 <= s_yl1; s_yl3 <= s_yl2; s_yl4 <= s_yl3;
            v_y := resize(s_yl2, 12) + resize(s_yl3 & '0', 12) + resize(s_yl4, 12);
            s_y50 <= v_y(11 downto 2);
            -- 32: (the luma 13/16 is folded into the palettes)
            s_y51 <= s_y50;
            s_u51 <= s_u50; s_v51 <= s_v50;
            -- 33: blanking gate
            if s_gav_sr(C_LAT - 2) = '1' then
                s_y53 <= s_y51; s_u53 <= s_u51; s_v53 <= s_v51;
            else
                s_y53 <= to_unsigned(64, 10); s_u53 <= to_unsigned(512, 10); s_v53 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y53);
    data_out.u       <= std_logic_vector(s_u53);
    data_out.v       <= std_logic_vector(s_v53);
    data_out.hsync_n <= y_q(0);
    data_out.vsync_n <= y_q(1);
    data_out.field_n <= y_q(2);
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture dendrite;
