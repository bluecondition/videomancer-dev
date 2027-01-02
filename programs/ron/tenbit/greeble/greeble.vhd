-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Greeble v0.1.0 -- Tenbit 10: a flight through an endless panelled megastructure in true perspective.
--
-- The machine:
--   Two horizontal planes, a floor below the horizon and a ceiling above it (by mode: a vault, a deck under a sky,
--   a canopy over a dark reflecting floor, strakes, city blocks, girders, a flat facade, a ribbed shaft).  Depth is
--   constant along a scan line, so the perspective is per line: once per line (computed during the line before)
--   the reciprocal ROM gives r = 1 / |y - horizon|, and the shared serial multiplier gives the across coordinate's
--   start u0 = (x0 - cx) r and step du = sx r, and the along coordinate v = f r + travel; the scales (log2 px per
--   unit across and along), the fog, the v bits and the v-side distances to every possible panel edge are per-line
--   constants too (the distances go through the pixel path's own u window in the hblank before the line).  Per pixel
--   only u is new: a DDA, the cell hash, a four-level hashed k-d subdivision (the node's hash picks the split axis
--   and whether it stops; the pixel consumes one bit of u or v), the distance to the panel's low u edge in pixels,
--   anti-aliased seams and a lit bevel measured to the deepest edge that still resolves, panel types (light with a
--   hot core, lamp row, vent, framed plate), the edges' level (P12) and Nyquist fades, the camera as a light gain,
--   fog toward a glowing horizon band, the palette and the additive light ROM.
--
--   K1  Mode      Vault / Deck / Canopy / Strakes / Blocks / Girders / Wall / Shaft
--   K2  Travel    scrub along the flight (+-4 great panels), added to the autonomous flight
--   K3  Lens      telephoto .. wide (f = 2200 .. 380 virtual px)
--   K4  Steer     the vanishing point left .. right
--   K5  Lights    the fraction of small panels that are lit: a few pilot lights .. a blazing deck
--   K6  Camera    the camera lights the hull (AC-coupled gain, lit windows); 0 = the black-input picture
--   S7  Surface   Plate / Wire (luminous seams only)
--   S8  Symmetry  Free / Mirror
--   S9  End       Dark / Light
--   S10 Palette   Hull / Reactor
--   S11 Source    Video / Osc
--   P12 DETAIL    subdivision depth: bare great plates .. four levels and lights everywhere
--
-- Shell (from heirloom/lozenge, onevolt/gyre, onevolt/hachure): generated avid, one latency, the slewed camera
-- path (box + horizontal slews for the light gain), output conditioning ([1 2 1] FIRs on Y, U, V; luma 13/16), blanking
-- gate, virtual 1080.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.greeble_pkg.all;
use work.all;

architecture greeble of program_top is
    -- K1 has names: at program load the firmware writes the start name as its number (0 .. 7); a turned knob or a preset
    -- writes a 0 .. 1023 position. s_lbl1 = the position, or the middle of the named one's zone until a position has come.
    signal s_lbl1  : std_logic_vector(9 downto 0) := (others => '0');
    signal s_live1_n : std_logic := '0';
    constant C_LAT : integer := 24;   -- = processing_delay_clks (the output register is stage C_LAT + 1)
    constant C_E   : integer := 21;   -- the last engine stage (black off the generated avid at C_E + 1)

    function f_vstep_x(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(4, 3);
            when 5 | 6 | 14     => return to_unsigned(3, 3);
            when others         => return to_unsigned(2, 3);
        end case;
    end function;
    -- 16-bit node hash: (x + rotl(x, 5)) xor rotl(x, 11) (one add; siblings take m and rotl(m, 8))
    function f_mixc(x : unsigned(15 downto 0)) return unsigned is
    begin
        return (x + rotate_left(x, 5)) xor rotate_left(x, 11);
    end function;
    function f_rot8(x : unsigned(15 downto 0)) return unsigned is
    begin
        return x(7 downto 0) & x(15 downto 8);
    end function;
    function f_c15(v : signed) return unsigned is      -- clamp to 0 .. 15
    begin
        if v(v'high) = '1' then return to_unsigned(0, 4);
        elsif v > 15 then return to_unsigned(15, 4);
        else return unsigned(v(3 downto 0)); end if;
    end function;
    function f_c8(v : signed) return unsigned is       -- clamp to 0 .. 8 (one pixel of coverage in Q.3)
    begin
        if v(v'high) = '1' then return to_unsigned(0, 4);
        elsif v > 8 then return to_unsigned(8, 4);
        else return unsigned(v(3 downto 0)); end if;
    end function;
    function f_min4(a, b : unsigned(3 downto 0)) return unsigned is
    begin
        if a < b then return a; else return b; end if;
    end function;
    function f_max4(a, b : unsigned(3 downto 0)) return unsigned is
    begin
        if a > b then return a; else return b; end if;
    end function;
    -- distance window: (lo << il) >> 13, saturated at 127: seven bits picked out of lo by il, and a saturation flag
    -- when any bit of lo sits above the window
    function f_win(lo : unsigned(15 downto 0); il : unsigned(3 downto 0)) return unsigned is
        variable z : unsigned(29 downto 0);
        variable w : unsigned(6 downto 0);
        variable sat : std_logic;
    begin
        z := "0000000" & lo & "0000000";
        for j in 0 to 6 loop
            w(j) := z(20 - to_integer(il) + j);
        end loop;
        sat := '0';
        for k in 5 to 15 loop
            if to_integer(il) >= 20 - k and lo(k) = '1' then sat := '1'; end if;
        end loop;
        if sat = '1' then return to_unsigned(127, 7); end if;
        return w;
    end function;
    -- w x 2^(fl / 16) ~ w (1 + fl3/2 + fl2/4 + fl1/8), saturated at 127
    function f_mant(w : unsigned(6 downto 0); fl : unsigned(3 downto 0)) return unsigned is
        variable s8 : unsigned(8 downto 0);
    begin
        s8 := resize(w, 9);
        if fl(3) = '1' then s8 := s8 + resize(w(6 downto 1), 9); end if;
        if fl(2) = '1' then s8 := s8 + resize(w(6 downto 2), 9); end if;
        if fl(1) = '1' then s8 := s8 + resize(w(6 downto 3), 9); end if;
        if s8 > 127 then return to_unsigned(127, 7); end if;
        return s8(6 downto 0);
    end function;
    -- coverage (0 .. 8) x the edge's alpha (0 .. 15) ~ min(2 cov, alpha)
    function f_cva(c : unsigned(3 downto 0); a : unsigned(3 downto 0)) return unsigned is
        variable c2 : unsigned(4 downto 0);
    begin
        c2 := c & '0';
        if c2 < resize(a, 5) then return c2(3 downto 0); end if;
        return a;
    end function;
    -- the Nyquist alpha of panels at count c on an axis with log2 px per unit L (Q.4, minus the threshold, 0 .. 127):
    -- clamp(L - 16 c, 0, 15)
    function f_an(l : unsigned(6 downto 0); c : unsigned(2 downto 0)) return unsigned is
    begin
        if l(6 downto 4) > c then return to_unsigned(15, 4);
        elsif l(6 downto 4) = c then return l(3 downto 0);
        else return to_unsigned(0, 4); end if;
    end function;

    ---------------------------------------------------------------------------
    -- memories
    ---------------------------------------------------------------------------
    attribute no_rw_check : boolean;
    type t_lb is array (0 to 255) of std_logic_vector(15 downto 0);
    signal lb : t_lb := (others => x"0000");
    attribute no_rw_check of lb : signal is true;
    signal s_lb_wa, s_lb_ra : unsigned(7 downto 0) := (others => '0');
    signal s_lb_wd : std_logic_vector(15 downto 0) := x"0000";
    signal s_lb_we : std_logic := '0';
    signal s_lb_q  : std_logic_vector(15 downto 0) := x"0000";
    signal r_rcp_a : unsigned(7 downto 0) := (others => '0');
    signal r_rcp_q : std_logic_vector(31 downto 0) := (others => '0');
    signal r_exp_a : unsigned(7 downto 0) := (others => '0');
    signal r_exp_q : std_logic_vector(15 downto 0) := (others => '0');
    signal r_pal_a : unsigned(8 downto 0) := (others => '0');
    signal r_pal_q : std_logic_vector(31 downto 0) := (others => '0');
    signal r_lit_a : unsigned(6 downto 0) := (others => '0');
    signal r_lit_q : std_logic_vector(31 downto 0) := (others => '0');
    -- generated avid ring and sync ring
    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_gav_sr : t_bit_shift := (others => '0');   -- s_gav_sr(k) = generated avid of the stage-(k+2) pixel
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

    -- camera path (as gyre; slews per mode)
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_lav, s_f1, s_f2 : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal s_cur, s_old, s_new : unsigned(11 downto 0) := (others => '0');
    signal s_lv    : unsigned(11 downto 0) := (others => '0');
    signal s_h1, s_h2 : unsigned(11 downto 0) := (others => '0');
    signal s_lumk  : unsigned(12 downto 0) := (others => '0');
    signal s_cd    : signed(13 downto 0) := (others => '0');
    signal s_cm7   : unsigned(15 downto 0) := (others => '0');
    signal s_cgs   : signed(6 downto 0) := (others => '0');
    signal s_cfirst, s_cf1, s_cneg : std_logic := '0';
    signal s_csum  : unsigned(25 downto 0) := (others => '0');
    signal s_oph, s_opl, s_ofb : unsigned(11 downto 0) := (others => '0');
    signal s_otri  : unsigned(7 downto 0) := (others => '0');
    signal s_osum  : unsigned(7 downto 0) := (others => '0');

    -- timing / zone / controls
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(12 downto 0) := (others => '0');
    signal zr_zc  : unsigned(9 downto 0) := (others => '0');
    signal zr_zone, zr_hi : std_logic := '0';
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal m_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal m_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal m_x0q, m_y0q : signed(12 downto 0) := (others => '0');
    signal m_lnq  : unsigned(5 downto 0) := to_unsigned(25, 6);
    signal m_ws   : unsigned(5 downto 0) := to_unsigned(16, 6);
    signal m_vsh  : unsigned(2 downto 0) := to_unsigned(4, 3);
    signal m_rcm  : unsigned(9 downto 0) := to_unsigned(65, 10);
    signal m_oxs  : unsigned(5 downto 0) := to_unsigned(26, 6);
    signal m_oys  : unsigned(6 downto 0) := to_unsigned(15, 7);
    signal s_g2 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g3 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g4 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g5 : unsigned(12 downto 0) := to_unsigned(420 * 8, 13);
    signal s_g6 : unsigned(12 downto 0) := to_unsigned(1023 * 8, 13);
    signal s_gp : unsigned(12 downto 0) := to_unsigned(870 * 8, 13);
    signal s_gm : unsigned(12 downto 0) := (others => '0');
    signal s_gd : signed(14 downto 0) := (others => '0');
    signal s_gr : unsigned(9 downto 0) := (others => '0');
    signal z_gp : std_logic_vector(1 downto 0) := "00";
    signal z_gc : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';
    signal z_md : unsigned(2 downto 0) := (others => '0');
    signal z_mfirst : std_logic := '1';
    signal c_wire, c_mir, c_lend, c_pal, c_osc : std_logic := '0';
    signal z_p31, z_p47 : unsigned(15 downto 0) := (others => '0');
    signal z_tacc : unsigned(26 downto 0) := (others => '0');
    signal c_bph  : unsigned(9 downto 0) := (others => '0');
    signal z_lam  : unsigned(9 downto 0) := (others => '0');
    signal z_lam2 : signed(10 downto 0) := (others => '0');
    signal z_a    : unsigned(12 downto 0) := (others => '0');
    signal z_lf   : unsigned(7 downto 0) := (others => '0');
    signal z_inv  : unsigned(16 downto 0) := (others => '0');
    signal z_s    : signed(10 downto 0) := (others => '0');
    signal z_sm   : unsigned(9 downto 0) := (others => '0');
    signal z_sp31, z_sp47 : unsigned(15 downto 0) := (others => '0');
    signal z_sn31, z_sn47 : std_logic := '0';
    signal z_tv   : signed(15 downto 0) := (others => '0');
    signal z_cx1, z_cy1 : unsigned(12 downto 0) := (others => '0');
    signal z_sw31, z_sw47 : unsigned(9 downto 0) := (others => '0');
    signal z_s2   : unsigned(18 downto 0) := (others => '0');
    signal z_cxq, z_cyq : signed(13 downto 0) := (others => '0');
    signal z_dx0, z_dy0 : signed(14 downto 0) := (others => '0');
    signal z_pg   : unsigned(6 downto 0) := (others => '0');
    signal z_rho, z_pf : unsigned(8 downto 0) := (others => '0');
    signal z_rp   : unsigned(17 downto 0) := (others => '0');
    signal z_mean : unsigned(7 downto 0) := (others => '0');
    signal z_fa  : unsigned(18 downto 0) := (others => '0');
    signal z_fb  : unsigned(25 downto 0) := (others => '0');
    signal z_sel : unsigned(4 downto 0) := (others => '0');
    signal z_pre, z_ld : std_logic := '0';
    signal f_a   : unsigned(35 downto 0) := (others => '0');
    signal f_b   : unsigned(25 downto 0) := (others => '0');
    signal f_acc : unsigned(35 downto 0) := (others => '0');
    -- per-field constants
    signal z_b    : signed(12 downto 0) := (others => '0');
    signal c_f    : unsigned(11 downto 0) := to_unsigned(938, 12);
    signal c_xc   : unsigned(12 downto 0) := (others => '0');    -- |x0 - cx| (quarter px; x0 - cx < 0)
    signal c_dy0  : signed(18 downto 0) := (others => '0');      -- the first line's y - horizon (Q.8 px)
    signal c_t    : unsigned(26 downto 0) := (others => '0');
    signal c_lf   : unsigned(7 downto 0) := to_unsigned(157, 8);
    type t_ap is array (0 to 5) of unsigned(3 downto 0);
    signal c_ap   : t_ap := (others => (others => '0'));    -- P12: each level's alpha (index 0 = the root, 15)
    signal c_l0, c_l3 : unsigned(7 downto 0) := (others => '0');
    signal c_meank : unsigned(12 downto 0) := (others => '0');
    signal c_g6h  : unsigned(4 downto 0) := (others => '1');
    signal c_lnq  : unsigned(5 downto 0) := to_unsigned(25, 6);
    signal c_ws   : unsigned(5 downto 0) := to_unsigned(16, 6);
    signal c_wsv, c_wbv : unsigned(5 downto 0) := to_unsigned(16, 6);
    signal m_wsv, m_wbv : unsigned(5 downto 0) := to_unsigned(16, 6);
    signal c_ky, c_ku, c_kv : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal c_md   : unsigned(2 downto 0) := (others => '0');
    signal c_dk, c_cn, c_st, c_bl, c_gd, c_wal, c_sh : std_logic := '0';

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    -- line engine (computes the next line during the current one; the shared serial multiplier)
    signal e_st   : unsigned(6 downto 0) := (others => '0');
    signal e_run  : std_logic := '0';
    signal e_dy   : signed(18 downto 0) := (others => '0');
    signal e_a    : unsigned(17 downto 0) := (others => '0');
    signal e_e    : unsigned(3 downto 0) := (others => '0');
    signal e_flr, e_hz : std_logic := '0';
    signal e_rz   : unsigned(17 downto 0) := (others => '0');
    signal e_lg   : unsigned(3 downto 0) := (others => '0');
    signal e_sh   : unsigned(3 downto 0) := (others => '0');
    signal e_ln   : unsigned(7 downto 0) := (others => '0');
    signal e_nv   : unsigned(2 downto 0) := (others => '0');
    signal e_go, e_shf : std_logic := '0';
    signal e_av : unsigned(8 downto 0) := (others => '0');
    signal e_fa  : unsigned(18 downto 0) := (others => '0');
    signal e_fb  : unsigned(25 downto 0) := (others => '0');
    -- the next line's values
    signal n_u0, n_du : unsigned(31 downto 0) := (others => '0');
    signal n_v    : unsigned(26 downto 0) := (others => '0');
    signal n_flr, n_hz : std_logic := '0';
    signal n_lu, n_lv : unsigned(7 downto 0) := (others => '0');   -- Lu16, Lv16 + 16 (clamped 0 .. 255)
    signal n_ln   : unsigned(7 downto 0) := (others => '0');
    signal n_fog  : unsigned(3 downto 0) := (others => '0');
    signal n_av   : unsigned(8 downto 0) := (others => '0');
    type t_dv is array (0 to 7) of unsigned(6 downto 0);
    -- the current line's values
    signal l_flr, l_hz, l_sur, l_refl : std_logic := '0';
    signal l_fv   : unsigned(15 downto 0) := (others => '0');
    signal l_v0   : unsigned(9 downto 0) := (others => '0');
    signal l_lu, l_lv : unsigned(7 downto 0) := (others => '0');
    signal l_lua, l_lva : unsigned(6 downto 0) := (others => '0');
    signal l_nuv, l_nvv : unsigned(2 downto 0) := (others => '0');   -- the deepest resolvable count per axis
    signal l_ilu, l_flu : unsigned(3 downto 0) := (others => '0');
    signal l_fog  : unsigned(3 downto 0) := (others => '0');
    signal l_av   : unsigned(8 downto 0) := (others => '0');
    signal l_sky  : unsigned(7 downto 0) := (others => '0');
    signal l_dlv  : t_dv := (others => (others => '0'));
    signal l_du   : unsigned(31 downto 0) := (others => '0');

    -- pixel path
    signal b_u    : unsigned(31 downto 0) := (others => '0');    -- u, Q9.22 (two's complement)
    signal b_x    : unsigned(13 downto 0) := (others => '0');    -- x - cx, quarter px (two's complement)
    signal p2_key : unsigned(15 downto 0) := (others => '0');
    signal p2_fu  : unsigned(15 downto 0) := (others => '0');
    signal p2_g   : unsigned(4 downto 0) := (others => '0');
    signal p3_m1  : unsigned(15 downto 0) := (others => '0');
    type t_fu is array (3 to 10) of unsigned(15 downto 0);
    signal pq_fu  : t_fu := (others => (others => '0'));
    type t_g5 is array (3 to 22) of unsigned(4 downto 0);
    signal pq_g   : t_g5 := (others => (others => '0'));
    -- the tree: index 0 = the root (stage 4), level l (1 .. 4) at stage 4 + l
    type t_h  is array (0 to 5) of unsigned(15 downto 0);
    type t_n3 is array (0 to 5) of unsigned(2 downto 0);
    type t_b6 is array (0 to 5) of unsigned(5 downto 0);
    type t_bl is array (0 to 5) of std_logic;
    type t_o7 is array (0 to 5) of unsigned(6 downto 0);
    signal lv_h : t_h := (others => (others => '0'));
    signal lv_nu, lv_nv, lv_cu, lv_lu, lv_cv, lv_lv, lv_lev : t_n3 := (others => (others => '0'));
    signal lv_live : t_bl := (others => '0');
    signal lv_fu : t_b6 := (others => (others => '0'));
    signal lv_hb : t_o7 := (others => (others => '0'));          -- the great panel's tone (3) and blink (4)
    -- stages 9 .. 21
    signal q9_lou : unsigned(15 downto 0) := (others => '0');
    signal q9_alu, q9_alv, q9_an, q9_ap, q9_a0 : unsigned(3 downto 0) := (others => '0');
    signal q9_glu, q9_glv, q9_strip, q9_lamp, q9_in34, q9_in12, q9_ring, q9_vbit : std_logic := '0';
    signal q9_ml : signed(9 downto 0) := (others => '0');                 -- the panel's smaller side (16 log2 px)
    signal d_lnq32, d_lnq64 : signed(9 downto 0) := (others => '0');      -- per field: the core / vent fade offsets
    signal q9_hl  : unsigned(7 downto 0) := (others => '0');
    signal q9_typ : unsigned(2 downto 0) := (others => '0');
    signal q9_cnt : unsigned(3 downto 0) := (others => '0');
    signal q9_d0, q9_df : signed(4 downto 0) := (others => '0');
    signal q9_dlv : unsigned(6 downto 0) := (others => '0');
    signal q9_alm, q10_anl : unsigned(3 downto 0) := (others => '0');
    signal q10_wlu, q10_dlv : unsigned(6 downto 0) := (others => '0');
    signal q10_wb  : unsigned(5 downto 0) := (others => '0');
    signal q10_acore, q10_avent, q10_alu, q10_alv, q10_an, q10_ap : unsigned(3 downto 0) := (others => '0');
    signal q10_glu, q10_glv, q10_strip, q10_lamp, q10_in34, q10_in12, q10_ring, q10_vbit : std_logic := '0';
    signal q10_typ : unsigned(2 downto 0) := (others => '0');
    signal q10_hl  : unsigned(7 downto 0) := (others => '0');
    signal q10_lth : unsigned(8 downto 0) := (others => '0');
    signal q11_dlu : unsigned(6 downto 0) := (others => '0');
    signal q11_csv, q11_clv, q11_alu, q11_alv, q11_emis, q11_core, q11_vent, q11_frame : unsigned(3 downto 0) := (others => '0');
    signal q11_wsu, q11_wsub, q11_wsvb : signed(9 downto 0) := (others => '0');
    signal q11_dlv : unsigned(6 downto 0) := (others => '0');
    signal d_ws1, d_ws2, d_mx, d_wsu4, d_wsug4, d_wsv4, d_wsvg4 : signed(9 downto 0) := (others => '0');   -- per-field widths
    signal q12_csu, q12_clu, q12_csv, q12_clv, q12_alu, q12_alv, q12_emis : unsigned(3 downto 0) := (others => '0');
    signal q12_i0, q13_i0, q14_i1 : signed(9 downto 0) := (others => '0');
    signal q13_litr : unsigned(3 downto 0) := (others => '0');
    signal q14_ps : unsigned(7 downto 0) := (others => '0');
    signal q15_i2, q16_i3, q17_i3 : unsigned(7 downto 0) := (others => '0');
    signal q15_pc : signed(10 downto 0) := (others => '0');
    signal q17_pf : signed(12 downto 0) := (others => '0');
    signal q20_pal, q20_lit : std_logic_vector(31 downto 0) := (others => '0');
    signal s_y21, s_u21, s_v21 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal l_ie : unsigned(7 downto 0) := (others => '0');
    signal l_dk : unsigned(2 downto 0) := (others => '0');
    signal e_rdy, dl_run, dl_seen, dl_9, dl_10 : std_logic := '0';   -- the next line's v table on the u window
    signal dl_idle : unsigned(3 downto 0) := (others => '0');
    signal dl_k9, dl_k10 : unsigned(2 downto 0) := (others => '0');
    signal dl_il, dl_fl : unsigned(3 downto 0) := (others => '0');
    type t_r4 is array (10 to 17) of unsigned(3 downto 0);
    type t_rs7 is array (10 to 17) of signed(6 downto 0);
    type t_rt is array (10 to 17) of signed(8 downto 0);
    signal r_core, r_e, r_seam : t_r4 := (others => (others => '0'));
    signal r_cg : t_rs7 := (others => (others => '0'));
    signal r_tone : t_rt := (others => (others => '0'));

    -- output conditioning
    signal s_y26, s_u26, s_v26, s_y26d, s_u26d, s_v26d, s_y26e, s_u26e, s_v26e : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y27, s_u27, s_v27, s_y28, s_u28, s_v28 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y29 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u29, s_v29 : unsigned(9 downto 0) := to_unsigned(512, 10);

begin

    p_lbl1 : process(clk)
    begin
        if rising_edge(clk) then
            s_lbl1 <= registers_in(0);
            if unsigned(registers_in(0)) >= 8 then
                s_live1_n <= '1';
            elsif s_live1_n = '0' then
                s_lbl1 <= registers_in(0)(2 downto 0) & "1000000";
            end if;
        end if;
    end process p_lbl1;


    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    p_ar : process(clk)
    begin
        if rising_edge(clk) then
            a_q <= ar(to_integer(a_rp));
            ar(to_integer(y_wp)) <= '0' & g_avid;
            a_rp <= y_wp - (C_E - 4);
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


    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_rcp_q <= C_GB_RCP(to_integer(r_rcp_a));
            r_exp_q <= C_GB_EXP(to_integer(r_exp_a));
            r_pal_q <= C_GB_PAL(to_integer(r_pal_a));
            r_lit_q <= C_GB_LIT(to_integer(r_lit_a));
        end if;
    end process p_rom;

    p_ctrl : process(clk)
        variable v_tid : integer range 0 to 15;
        variable v_k1  : unsigned(9 downto 0);
        variable v_ok  : boolean;
        variable v_d   : signed(7 downto 0);
        variable v_lz  : signed(11 downto 0);
        variable v_il, v_fl : unsigned(3 downto 0);
        variable v_lvt : unsigned(7 downto 0);
        variable z_tm  : unsigned(14 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_xsr <= f_vstep_x(s_tid);
            v_tid := to_integer(unsigned(s_tid));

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
                c_wire <= registers_in(6)(0);
                c_mir  <= registers_in(6)(1);
                c_lend <= registers_in(6)(2);
                c_pal  <= registers_in(6)(3);
                c_osc  <= registers_in(6)(4);
                -- K1 Mode: eight equal zones; a new zone is taken only 8 codes inside it, except at the two ends
                -- (and unconditionally on the first field after configuration)
                v_k1 := unsigned(s_lbl1);
                v_ok := (v_k1(6 downto 3) /= "0000" and v_k1(6 downto 3) /= "1111")
                        or (v_k1(9 downto 7) = "000" and v_k1(6 downto 3) = "0000")
                        or (v_k1(9 downto 7) = "111" and v_k1(6 downto 3) = "1111");
                if v_ok or z_mfirst = '1' then z_md <= v_k1(9 downto 7); end if;
                z_mfirst <= '0';
                m_xs  <= to_unsigned(C_GB_XS(v_tid), 3);
                m_ys  <= to_unsigned(C_GB_YS(v_tid), 12);
                m_x0q <= to_signed(C_GB_X0Q(v_tid), 13);
                m_y0q <= to_signed(C_GB_Y0Q(v_tid), 13);
                m_lnq <= to_unsigned(C_GB_LNQ(v_tid), 6);
                m_ws  <= to_unsigned(C_GB_WS(v_tid), 6);
                m_wsv <= to_unsigned(C_GB_WSV(v_tid), 6); m_wbv <= to_unsigned(C_GB_WBV(v_tid), 6);
                m_vsh <= to_unsigned(C_GB_VSH(v_tid), 3);
                m_rcm <= to_unsigned(C_GB_RCM(v_tid), 10);
                m_oxs <= to_unsigned(C_GB_OXS(v_tid), 6);
                m_oys <= to_unsigned(C_GB_OYS(v_tid), 7);
                z_p31 <= z_p31 + 35;
                z_p47 <= z_p47 + 23;
                if z_md = 7 then z_tacc <= z_tacc - 874; else z_tacc <= z_tacc + 874; end if;
                c_bph <= c_bph + 1;
            end if;
            g_wm1 <= s_w - 1;

            -- shared glide (1/8 of the gap per field, +-2 deadband; +-4 on the camera channel)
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
                        if s_gd > 32 or s_gd < -32 or (z_gc /= 4 and (s_gd > 16 or s_gd < -16)) then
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


            -- the serial multiplier: the per-field slots (vblank zone) and the line engine (outside it) load it
            if z_ld = '1' then
                f_acc <= (others => '0'); f_a <= resize(z_fa, 36); f_b <= z_fb;
            elsif e_go = '1' then
                f_acc <= (others => '0'); f_a <= resize(e_fa, 36); f_b <= e_fb;
            elsif e_shf = '1' then
                f_acc <= '0' & f_acc(35 downto 1);
            else
                if f_b(0) = '1' then f_acc <= f_acc + f_a; end if;
                f_a <= f_a(34 downto 0) & '0';
                f_b <= '0' & f_b(25 downto 1);
            end if;

            -- per-field slots: slot k loads at zc = 48 + 32 k, captured at load + 29 (window k + 2, sub-step 12 of
            -- the registered zone counter); plain laws at sub-steps 13 .. 17
            z_pre <= '0';
            if s_zone = '1' and s_zc >= 46 and s_zc <= 206 and s_zc(4 downto 0) = "01110" then
                z_sel <= resize(shift_right(s_zc - 46, 5), 5); z_pre <= '1';
            end if;
            z_ld <= z_pre;
            if z_pre = '1' then
                case to_integer(z_sel) is
                    when 0  => z_fa <= resize(s_g3(12 downto 3), 19);   z_fb <= to_unsigned(649, 26);
                    when 1  => z_fa <= resize(s_gp(12 downto 3), 19);   z_fb <= to_unsigned(86, 26);
                    when 2  => z_fa <= resize(z_sm, 19);                z_fb <= to_unsigned(4960, 26);
                    when 3  => z_fa <= resize(s_g5(12 downto 3), 19);   z_fb <= to_unsigned(197, 26);
                    when 4  => z_fa <= resize(m_rcm, 19);               z_fb <= s_csum;
                    when others => z_fa <= resize(z_mean, 19);          z_fb <= resize(s_g6(12 downto 8), 26);
                end case;
            end if;

            zr_zone <= s_zone; zr_zc <= s_zc(9 downto 0); zr_hi <= '0';
            if s_zc(12 downto 10) = "000" then zr_hi <= '1'; end if;
            if zr_zone = '1' and zr_hi = '1' then
                case to_integer(zr_zc(4 downto 0)) is
                    when 12 =>
                        case to_integer(zr_zc(9 downto 5)) is
                            when 2  => z_lam <= f_acc(19 downto 10);
                            when 3  => z_pg <= f_acc(16 downto 10);
                            when 4  => z_cx1 <= f_acc(22 downto 10);
                            when 5  => if z_md = 5 then c_l0 <= shift_right(to_unsigned(6, 8) + resize(f_acc(17 downto 10), 8), 2);
                                       else c_l0 <= to_unsigned(6, 8) + resize(f_acc(17 downto 10), 8); end if;
                            when 6  => if f_acc(35 downto 32) /= 0 then z_mean <= (others => '1'); else z_mean <= f_acc(31 downto 24); end if;
                            when 7  => c_meank <= f_acc(12 downto 0);
                            when others => null;
                        end case;
                    when 13 =>
                        case to_integer(zr_zc(9 downto 5)) is
                            when 2  => if z_md = 7 then z_lam2 <= signed(resize(z_lam, 11)) + 106; else z_lam2 <= signed(resize(z_lam, 11)); end if;
                            when 3  =>   -- P12: each level's alpha = clamp(16 D - 16 (l - 1), 0, 15)
                                for l in 1 to 5 loop
                                    v_d := signed(resize(z_pg, 8)) - to_signed(16 * (l - 1), 8);
                                    c_ap(l) <= f_c15(v_d);
                                end loop;
                                c_ap(0) <= to_unsigned(15, 4);
                            when 4  => if z_s(10) = '1' then z_cxq <= -signed(resize(z_cx1, 14)); else z_cxq <= signed(resize(z_cx1, 14)); end if;
                                       -- the sway: a 31 s triangle, +-70 px: |tri - 16384| x 560 / 32768 by shifts
                                       if z_tv(15) = '1' then z_tm := unsigned(not z_tv(14 downto 0)); else z_tm := unsigned(z_tv(14 downto 0)); end if;
                                       z_sw31 <= resize(shift_right(z_tm, 6), 10) + resize(shift_right(z_tm, 10), 10) + resize(shift_right(z_tm, 11), 10);
                            when 5  => if z_tv(15) = '1' then z_cxq <= z_cxq - signed(resize(z_sw31, 14)); else z_cxq <= z_cxq + signed(resize(z_sw31, 14)); end if;
                                       c_l3 <= shift_right(c_l0, 2) + shift_right(c_l0, 4);
                            when others => null;
                        end case;
                    when 14 =>
                        case to_integer(zr_zc(9 downto 5)) is
                            when 2  => z_b <= to_signed(2842, 13) - resize(z_lam2, 13);     -- 256 log2 f
                            when 5  => c_xc <= unsigned(resize(z_cxq, 13) - resize(m_x0q, 13));   -- |x0 - cx|
                            when others => null;
                        end case;
                    when 15 =>
                        if zr_zc(9 downto 5) = 2 then
                            r_exp_a <= unsigned(z_b(7 downto 0));
                            z_lf <= unsigned(z_b(11 downto 4));
                        end if;
                    when 17 =>
                        if zr_zc(9 downto 5) = 2 then   -- f = 2^(b / 256) = EXP[b mod 256] >> (15 - b / 256)
                            case to_integer(unsigned(z_b(11 downto 8))) is
                                when 8      => c_f <= resize(shift_right(unsigned(r_exp_q), 7), 12);
                                when 9      => c_f <= resize(shift_right(unsigned(r_exp_q), 6), 12);
                                when 10     => c_f <= resize(shift_right(unsigned(r_exp_q), 5), 12);
                                when others => c_f <= resize(shift_right(unsigned(r_exp_q), 4), 12);
                            end case;
                        end if;
                    when others => null;
                end case;
            end if;

            -- per-field plain values (the steer magnitude, the LFO sign; the commit after the last slot)
            if s_zone = '1' then
                case to_integer(s_zc) is
                    when 8  => z_s <= signed('0' & s_g4(12 downto 3)) - 512;
                    when 9  => z_sm <= unsigned(abs(z_s(9 downto 0)));
                               if z_s = -512 then z_sm <= to_unsigned(512, 10); end if;
                    when 10 =>   -- the sway's triangle, centred: tri(p31) - 16384
                        if z_p31(15) = '1' then z_tv <= signed('0' & not z_p31(14 downto 0)) - 16384;
                        else z_tv <= signed('0' & z_p31(14 downto 0)) - 16384; end if;
                    when 760 =>  -- commit
                        c_lf <= z_lf;
                        if z_md = 7 then c_t <= z_tacc + shift_left(resize(unsigned(to_signed(512, 11) - signed('0' & s_g2(12 downto 3))), 27), 10);
                        else c_t <= z_tacc + shift_left(resize(unsigned(signed('0' & s_g2(12 downto 3)) - 512), 27), 10); end if;
                        c_g6h <= s_g6(12 downto 8);
                        c_lnq <= m_lnq; c_ws <= m_ws; c_wsv <= m_wsv; c_wbv <= m_wbv;
                        if c_pal = '1' then
                            c_ky <= unsigned(C_GB_PAL(256)(31 downto 22)); c_ku <= unsigned(C_GB_PAL(256)(21 downto 12)); c_kv <= unsigned(C_GB_PAL(256)(11 downto 2));
                        else
                            c_ky <= unsigned(C_GB_PAL(0)(31 downto 22)); c_ku <= unsigned(C_GB_PAL(0)(21 downto 12)); c_kv <= unsigned(C_GB_PAL(0)(11 downto 2));
                        end if;
                        c_md <= z_md;
                        c_dk <= '0'; c_cn <= '0'; c_st <= '0'; c_bl <= '0'; c_gd <= '0'; c_wal <= '0'; c_sh <= '0';
                        case to_integer(z_md) is
                            when 1      => c_dk <= '1'; c_dy0 <= shift_left(resize(m_y0q + 1080, 19), 6);
                            when 2      => c_cn <= '1'; c_dy0 <= shift_left(resize(m_y0q - 1080, 19), 6);
                            when 3      => c_st <= '1'; c_dy0 <= shift_left(resize(m_y0q, 19), 6);
                            when 4      => c_bl <= '1'; c_dy0 <= shift_left(resize(m_y0q, 19), 6);
                            when 5      => c_gd <= '1'; c_dy0 <= shift_left(resize(m_y0q, 19), 6);
                            when 6      => c_wal <= '1'; c_dy0 <= shift_left(resize(m_y0q, 19), 6);
                            when 7      => c_sh <= '1'; c_dy0 <= shift_left(resize(m_y0q, 19), 6);
                            when others => c_dy0 <= shift_left(resize(m_y0q, 19), 6);
                        end case;
                    when others => null;
                end case;
            end if;

            -- line engine: computes the next line's values during the current line (kicked in the zone for line 0
            -- and at every line start for the line after); one small step per state, the shared multiplier for
            -- the products and its accumulator for the right shifts
            e_go <= '0'; e_shf <= '0';
            if (s_zone = '1' and s_zc = 800) then
                e_dy <= c_dy0; e_st <= to_unsigned(1, 7); e_rdy <= '0';
            elsif g_start = '1' then
                e_dy <= e_dy + signed(resize(m_ys, 19)); e_st <= to_unsigned(1, 7); e_rdy <= '0';
            elsif e_st /= 0 then
                e_st <= e_st + 1;
                case to_integer(e_st) is
                    when 1 =>       -- |y - horizon| (one's complement), the face, the horizon band; Wall: a fixed depth
                        if e_dy(18) = '1' then e_a <= unsigned(not e_dy(17 downto 0)); e_flr <= '0';
                        else e_a <= unsigned(e_dy(17 downto 0)); e_flr <= '1'; end if;
                        e_e <= to_unsigned(8, 4);
                    when 2 =>
                        e_hz <= '0';
                        if e_a(17) = '1' then e_av <= (others => '1'); else e_av <= e_a(16 downto 8); end if;
                        if c_wal = '1' then e_a <= to_unsigned(65536, 18); e_av <= to_unsigned(256, 9);
                        elsif e_a < 2048 then e_a <= to_unsigned(2048, 18); e_hz <= '1'; e_av <= to_unsigned(8, 9);
                        elsif e_a(17) = '1' then e_a <= '0' & e_a(17 downto 1); e_e <= to_unsigned(9, 4); end if;   -- the far top / bottom rows
                    when 3 | 4 | 5 | 6 | 7 =>   -- normalise: the leading one to bit 16, e = log2 (px)
                        if e_a(16) = '0' then e_a <= e_a(16 downto 0) & '0'; e_e <= e_e - 1; end if;
                    when 8 =>
                        r_rcp_a <= e_a(15 downto 8);
                    when 10 =>      -- the reciprocal ROM word: interpolate R - slope x frac / 16
                        e_rz <= unsigned(r_rcp_q(31 downto 14)); e_lg <= unsigned(r_rcp_q(3 downto 0));
                        e_fa <= resize(unsigned(r_rcp_q(13 downto 4)), 19); e_fb <= resize(e_a(7 downto 4), 26); e_go <= '1';
                    when 16 =>
                        e_rz <= e_rz - resize(f_acc(13 downto 4), 18);
                        e_ln <= shift_left(resize(e_e, 8), 4) + resize(e_lg, 8);
                    when 17 =>      -- u0 = |x0 - cx| x Rz >> (e - 2)
                        e_fa <= resize(e_rz, 19); e_fb <= resize(c_xc, 26); e_go <= '1';
                        e_sh <= e_e - 2;
                    when 32 | 33 | 34 | 35 | 36 | 37 | 38 =>   -- (a shift set in state s lands at the end of s + 1:
                                                               --  each reader sits two states after its last shift state)
                        if e_sh /= 0 then e_shf <= '1'; e_sh <= e_sh - 1; end if;
                    when 40 =>      -- -u0 (one's complement), + 1 (half a cell) when Free; v = f x Rz >> (e + 1)
                        if c_mir = '1' then n_u0 <= not f_acc(31 downto 0);
                        else n_u0 <= (not f_acc(31 downto 0)) + x"00266666"; end if;   -- u + 0.6
                        e_fa <= resize(e_rz, 19); e_fb <= resize(c_f, 26); e_go <= '1';
                        e_sh <= e_e + 1;
                    when 54 | 55 | 56 | 57 | 58 | 59 | 60 | 61 | 62 | 63 =>
                        if e_sh /= 0 then e_shf <= '1'; e_sh <= e_sh - 1; end if;
                    when 65 =>      -- v (Wall: 2 (y - horizon)) + travel + half a panel on the ceiling; du = xs Rz >> (e - 3)
                        if c_wal = '1' then
                            n_v <= unsigned(resize(shift_left(e_dy, 1), 27)) + c_t;
                        elsif e_flr = '1' or c_mir = '1' then
                            n_v <= f_acc(26 downto 0) + c_t;
                        else
                            n_v <= f_acc(26 downto 0) + c_t + to_unsigned(65536, 27);
                        end if;
                        e_fa <= resize(e_rz, 19); e_fb <= resize(m_xs, 26); e_go <= '1';
                        e_sh <= e_e - 3;
                    when 70 | 71 | 72 | 73 | 74 | 75 =>
                        if e_sh /= 0 then e_shf <= '1'; e_sh <= e_sh - 1; end if;
                    when 77 =>      -- the scales and the fog
                        n_du <= f_acc(31 downto 0);
                        n_flr <= e_flr; n_hz <= e_hz; n_ln <= e_ln;
                        n_av <= e_av;
                        n_lu <= to_unsigned(16, 8) + e_ln;
                        if c_wal = '1' then n_lv <= e_ln + 16;
                        elsif shift_left(resize(e_ln, 10), 1) + 16 < resize(c_lf, 10) then n_lv <= (others => '0');
                        elsif shift_left(resize(e_ln, 10), 1) + 16 - resize(c_lf, 10) > 255 then n_lv <= (others => '1');
                        else n_lv <= resize(shift_left(resize(e_ln, 10), 1) + 16 - resize(c_lf, 10), 8); end if;
                        e_nv <= "000";
                    when 78 =>
                        v_lz := signed(resize(c_lf, 12)) - signed(resize(n_ln, 12)) - 37;
                        v_lz := shift_right(shift_left(v_lz, 3) + v_lz, 5);
                        if c_wal = '1' then n_fog <= (others => '0');
                        elsif n_hz = '1' or v_lz > 15 then n_fog <= to_unsigned(8, 4);
                        elsif v_lz < 0 then n_fog <= (others => '0');
                        else n_fog <= unsigned(v_lz(4 downto 1)); end if;
                    when 79 =>
                        e_st <= (others => '0'); e_rdy <= '1';
                    when others => null;
                end case;
            end if;

            s_gav_sr(0) <= g_avid; s_gav_sr(1) <= s_gav_sr(0);
            s_gav_sr(C_E - 2) <= a_q(0);
            for i in C_E - 1 to C_LAT - 1 loop s_gav_sr(i) <= s_gav_sr(i - 1); end loop;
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
    -- Source side: the Osc band or camera luma ((Y >> 2) - 16), 8-pixel cells,
    -- vertical slew per cell (1 / 2^VSH per line, the first line loads), two
    -- horizontal slews (1/8 per pixel); AC-coupled gain = (luma x K6 - the
    -- field mean x K6) x 14 / 1024 (x 42 for Osc), clamped to +-32
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_d : signed(12 downto 0);
        variable v_e : signed(12 downto 0);
        variable v_o : unsigned(8 downto 0);
        variable v_m : unsigned(15 downto 0);
    begin
        if rising_edge(clk) then
            -- Osc band: phase = x OXS + y OYS - 48 per field (12 b), triangle, soft band
            if data_in.avid = '1' then
                s_oph <= s_oph + m_oxs;
            elsif s_avq = '1' then
                s_opl <= s_opl + m_oys;
                s_oph <= s_opl + m_oys;
            end if;
            if s_zgo = '1' then
                s_ofb <= s_ofb - 48;
                s_opl <= s_ofb - 48; s_oph <= s_ofb - 48;
            end if;
            if s_oph(11) = '1' then s_otri <= s_oph(10 downto 3); else s_otri <= not s_oph(10 downto 3); end if;
            if s_otri < 128 then
                s_osum <= (others => '0');
            else
                v_o := shift_left(resize(s_otri - 128, 9), 1);   -- (a shift: router1 hangs on a self-add)
                if v_o > 219 then s_osum <= to_unsigned(219, 8); else s_osum <= v_o(7 downto 0); end if;
            end if;

            -- 1: sample
            if c_osc = '1' then
                s_lin <= s_osum;
            else
                v_l := unsigned(data_in.y(9 downto 2));
                if v_l > 16 then s_lin <= v_l - 16; else s_lin <= (others => '0'); end if;
            end if;
            s_lav   <= data_in.avid;
            s_lc    <= s_wcol(2 downto 0);
            s_lcell <= s_wcol(10 downto 3);
            if data_in.avid = '1' then s_wcol <= s_wcol + 1; else s_wcol <= (others => '0'); end if;
            -- 2: sum eight (the cell); the field sum of the cells for the mean
            if s_lav = '1' then
                if s_lc = 0 then s_acc <= resize(s_lin, 11); else s_acc <= s_acc + s_lin; end if;
                if s_lc = 7 then s_sum8 <= s_acc + s_lin; s_f1 <= '1'; else s_f1 <= '0'; end if;
            else
                s_f1 <= '0';
            end if;
            if s_zone = '1' and s_zc = 800 then
                s_csum <= (others => '0');
            elsif s_f1 = '1' then
                s_csum <= s_csum + resize(s_sum8(10 downto 3), 26);
            end if;
            -- pixel side: the cell stream (the line above's state; on the first line the latest cell sum), two
            -- slews across (1/8), x K6, minus the field mean x K6, x 14 (or 42) / 1024, clamped to +-32
            s_lv <= s_sum8 & '0';
            v_e  := signed(resize(s_lv, 13)) - signed(resize(s_h1, 13));
            v_e  := signed(resize(s_h1, 13)) + shift_right(v_e, 3);
            s_h1 <= unsigned(v_e(11 downto 0));
            s_lumk <= s_h1(11 downto 4) * c_g6h;
            s_cd <= signed(resize(s_lumk, 14)) - signed(resize(c_meank, 14));
            -- |d| x 7 (x 21 for Osc), then the sign; x 2 / 1024 = >> 9
            s_cneg <= s_cd(13);
            if c_osc = '1' then
                v_m := resize(unsigned(abs(s_cd)), 16);
                s_cm7 <= shift_left(v_m, 4) + shift_left(v_m, 2) + v_m;          -- x 21
            else
                v_m := resize(unsigned(abs(s_cd)), 16);
                s_cm7 <= shift_left(v_m, 3) - v_m;                                -- x 7
            end if;
            if s_cm7(15 downto 9) >= 32 then
                if s_cneg = '1' then s_cgs <= to_signed(-32, 7); else s_cgs <= to_signed(32, 7); end if;
            else
                if s_cneg = '1' then s_cgs <= -signed(resize(s_cm7(13 downto 9), 7)); else s_cgs <= signed(resize(s_cm7(13 downto 9), 7)); end if;
            end if;
        end if;
    end process p_src;


    ---------------------------------------------------------------------------
    -- Pixel path.  Stage 1: the u DDA; the line's constants swap in at each line start (the line before has left
    -- the engine by then: hblank >= 64 clocks > the 21 engine stages); the v-side distance table for nv = 0 .. 4 is
    -- filled in the line's first clocks, before its first pixel reaches stage 9
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        type t_kl is array (0 to 4) of unsigned(15 downto 0);
        constant C_KL : t_kl := (x"2F1B", x"51E3", x"7C85", x"C3A1", x"8E57");
        type t_st is array (1 to 5) of integer;
        constant K_STP : t_st := (0, 0, 1, 2, 2);        -- a node stops when its hash's top three bits fall below
        constant K_STB : t_st := (0, 2, 3, 3, 4);        -- Blocks: bigger panels
        type t_lt is array (0 to 15) of integer;
        constant C_LT : t_lt := (0, 5, 10, 16, 21, 26, 32, 37, 43, 48, 53, 59, 64, 69, 75, 80);   -- 86 lit / 16
        variable v_au  : unsigned(31 downto 0);
        variable v_x7  : unsigned(24 downto 0);
        variable v_uu  : signed(25 downto 0);
        variable v_fb  : std_logic;
        variable v_go, v_axu, v_b : std_logic;
        variable v_asp : signed(3 downto 0);
        variable v_m   : unsigned(15 downto 0);
        variable v_bp  : unsigned(9 downto 0);
        variable v_tr  : signed(10 downto 0);
        variable v_mu  : unsigned(15 downto 0);
        variable v_a0u, v_a0v : unsigned(3 downto 0);
        variable v_tu, v_tv : unsigned(2 downto 0);
        variable v_szu, v_szv : signed(9 downto 0);
        variable v_ws, v_wsv, v_wb, v_ws2, v_wbv : signed(9 downto 0);
        variable v_lth : unsigned(8 downto 0);
        variable v_isl, v_isv, v_isf : boolean;
        variable v_e   : unsigned(5 downto 0);
        variable v_i   : signed(11 downto 0);
        variable v_pr  : signed(9 downto 0);
        variable v_la  : signed(9 downto 0);
        variable v_g   : signed(9 downto 0);
        variable v_sk  : signed(9 downto 0);
        variable v_y, v_u, v_v : signed(11 downto 0);
        variable v_il, v_fl : unsigned(3 downto 0);
        variable v_e4  : unsigned(3 downto 0);
        variable v_m7  : unsigned(6 downto 0);
        variable v_wc  : signed(9 downto 0);
        variable v_nd  : unsigned(2 downto 0);
    begin
        if rising_edge(clk) then
            -- the deepest count whose edges still resolve (Nyquist alpha > 0), per axis: seams are measured to that
            -- ancestor's edge, so a faded fine cell never cuts a coarse seam short
            if l_lua = 0 then l_nuv <= "000"; elsif l_lua >= 65 then l_nuv <= "100";
            else l_nuv <= resize(shift_right(l_lua - 1, 4), 3); end if;
            if l_lva = 0 then l_nvv <= "000"; elsif l_lva >= 65 then l_nvv <= "100";
            else l_nvv <= resize(shift_right(l_lva - 1, 4), 3); end if;
            -- 1: the u DDA (Q9.22); the line's constants
            if g_start = '1' then
                b_u <= n_u0; l_du <= n_du;
                l_flr <= n_flr; l_hz <= n_hz; l_fog <= n_fog; l_av <= n_av;
                l_fv <= n_v(16 downto 1); l_v0 <= n_v(26 downto 17);
                l_lu <= n_lu; l_lv <= n_lv;
                v_la := signed(resize(n_lu, 10)) - signed(resize(c_lnq, 10));
                if v_la < 0 then l_lua <= (others => '0'); elsif v_la > 127 then l_lua <= to_unsigned(127, 7); else l_lua <= unsigned(v_la(6 downto 0)); end if;
                v_la := signed(resize(n_lv, 10)) - 32 - signed(resize(c_lnq, 10));   -- v (rows) fades an octave before u
                if v_la < 0 then l_lva <= (others => '0'); elsif v_la > 127 then l_lva <= to_unsigned(127, 7); else l_lva <= unsigned(v_la(6 downto 0)); end if;
                l_ilu <= n_lu(7 downto 4); l_flu <= n_lu(3 downto 0);
                if c_dk = '1' and n_flr = '0' then l_sur <= '0'; else l_sur <= '1'; end if;
                if c_cn = '1' and n_flr = '1' then l_refl <= '1'; else l_refl <= '0'; end if;
                v_sk := to_signed(70, 10) - signed(resize(n_av(8 downto 2), 10));
                if v_sk < 10 then v_sk := to_signed(10, 10); end if;
                if c_lend = '1' then l_sky <= resize(shift_right(resize(unsigned(v_sk(7 downto 0)), 9) + 224, 1), 8);
                else l_sky <= unsigned(v_sk(7 downto 0)); end if;
                -- the end level (Light): the haze plus a glow band at the horizon, 16 - |y - horizon| / 8
                v_g := to_signed(16, 10) - signed(resize(n_av(8 downto 3), 10));
                if v_g < 0 then v_g := (others => '0'); end if;
                if c_lend = '1' then l_ie <= to_unsigned(224, 8) + resize(shift_right(shift_left(resize(unsigned(v_g(4 downto 0)), 10), 5) - resize(unsigned(v_g(4 downto 0)), 10), 4), 8);
                else l_ie <= (others => '0'); end if;
            else
                if g_avid = '1' then b_u <= b_u + l_du; end if;
            end if;
            -- the NEXT line's v-side distances to the panel's low edge (nv = 0 .. 4), on the u window's hardware
            -- (stages 9 .. 11) once the line engine is done and the pipe has emptied (hblank)
            if g_avid = '1' then dl_idle <= (others => '0'); elsif dl_idle /= 15 then dl_idle <= dl_idle + 1; end if;
            if n_lv < 16 then dl_il <= (others => '0'); dl_fl <= (others => '0');
            else dl_il <= resize(shift_right(n_lv - 16, 4), 4); dl_fl <= resize(n_lv - 16, 4); end if;
            if e_rdy = '0' then dl_seen <= '0'; end if;
            if dl_run = '1' then
                if l_dk = 4 then dl_run <= '0'; end if;
                l_dk <= l_dk + 1;
            elsif e_rdy = '1' and dl_seen = '0' and dl_idle >= 12 then
                dl_run <= '1'; dl_seen <= '1'; l_dk <= "000";
            end if;
            dl_9 <= dl_run; dl_k9 <= l_dk; dl_10 <= dl_9; dl_k10 <= dl_k9;
            -- the seam widths' constant arithmetic, out of the pixel path (Girders doubles, streets +1 / Blocks +4
            -- virtual px, the v side's row minimum, + 4 = half the coverage ramp)
            v_wc := signed(resize(c_ws, 10));
            if c_gd = '1' then v_wc := shift_left(v_wc, 1); end if;
            d_ws1 <= v_wc;
            if c_bl = '1' then d_ws2 <= to_signed(32, 10); else d_ws2 <= to_signed(8, 10); end if;
            if v_wc > signed(resize(c_wsv, 10)) then d_mx <= v_wc; else d_mx <= signed(resize(c_wsv, 10)); end if;
            d_wsu4 <= d_ws1 + 4; d_wsug4 <= d_ws1 + d_ws2 + 4;
            d_wsv4 <= d_mx + 4;  d_wsvg4 <= d_mx + d_ws2 + 4;
            d_lnq32 <= signed(resize(c_lnq, 10)) + 32; d_lnq64 <= signed(resize(c_lnq, 10)) + 64;

            -- 2: |u| (one's complement); uu = u / 2 folded by Mirror; the cell key {face, U0, V0}
            if b_u(31) = '1' then v_au := not b_u; else v_au := b_u; end if;
            v_x7 := v_au(31 downto 7);
            if b_u(31) = '1' or c_mir = '1' then v_uu := -signed(resize(v_x7, 26)); else v_uu := signed(resize(v_x7, 26)); end if;
            if c_mir = '1' or l_refl = '1' then v_fb := '0'; else v_fb := l_flr; end if;
            p2_key <= v_fb & unsigned(v_uu(20 downto 16)) & l_v0;
            p2_fu <= unsigned(v_uu(15 downto 0));
            -- 3, 4: the cell hash
            p3_m1 <= f_mixc(p2_key xor x"5A3C");
            pq_fu(3) <= p2_fu;
            lv_h(0) <= f_mixc(p3_m1 xor x"93E7");
            lv_fu(0) <= pq_fu(3)(15 downto 10);
            lv_nu(0) <= "000"; lv_nv(0) <= "000"; lv_live(0) <= '1';
            lv_cu(0) <= "000"; lv_lu(0) <= "000"; lv_cv(0) <= "000"; lv_lv(0) <= "000"; lv_lev(0) <= "000";
            for k in 4 to 10 loop pq_fu(k) <= pq_fu(k - 1); end loop;
            -- 5 .. 9: level l from stage 4 + l - 1
            for l in 1 to 4 loop
                v_go := '0';
                if lv_live(l - 1) = '1' and c_ap(l) /= 0 then
                    if c_bl = '1' then
                        if to_integer(lv_h(l - 1)(15 downto 13)) >= K_STB(l) then v_go := '1'; end if;
                    else
                        if to_integer(lv_h(l - 1)(15 downto 13)) >= K_STP(l) then v_go := '1'; end if;
                    end if;
                end if;
                v_asp := signed(resize(lv_nu(l - 1), 4)) - signed(resize(lv_nv(l - 1), 4));
                v_axu := '0';
                if v_asp <= -2 then v_axu := '1';
                elsif v_asp = -1 then if lv_h(l - 1)(3 downto 2) /= "00" then v_axu := '1'; end if;
                elsif v_asp = 0 then v_axu := lv_h(l - 1)(2);
                elsif v_asp = 1 then if lv_h(l - 1)(3 downto 2) = "00" then v_axu := '1'; end if;
                end if;
                if c_st = '1' and l <= 4 then v_axu := '1'; end if;         -- Strakes: four splits across first
                if c_sh = '1' and l <= 3 then v_axu := '0'; end if;         -- Shaft: three splits along first
                if v_axu = '1' then v_b := lv_fu(l - 1)(5 - to_integer(lv_nu(l - 1)));
                else v_b := l_fv(15 - to_integer(lv_nv(l - 1))); end if;
                v_m := f_mixc(lv_h(l - 1) xor C_KL(l - 1));
                lv_live(l) <= v_go;
                lv_fu(l) <= lv_fu(l - 1);
                if l = 1 then           -- the great panel's tone and blink, from its hash (one stage after it)
                    v_bp := c_bph + shift_left(resize(lv_h(0)(11 downto 5), 10), 3);
                    v_tr := abs(signed(resize(v_bp(9 downto 1), 11)) - 256);
                    lv_hb(1) <= lv_h(0)(6 downto 4) & "1111";
                else
                    lv_hb(l) <= lv_hb(l - 1);
                end if;
                if v_go = '1' then
                    if v_b = '1' then lv_h(l) <= f_rot8(v_m); else lv_h(l) <= v_m; end if;
                    lv_lev(l) <= to_unsigned(l, 3);
                    if v_axu = '1' then
                        lv_nu(l) <= lv_nu(l - 1) + 1; lv_nv(l) <= lv_nv(l - 1);
                        if v_b = '1' and lv_nu(l - 1) < l_nuv then lv_cu(l) <= lv_nu(l - 1) + 1; lv_lu(l) <= to_unsigned(l, 3);
                        else lv_cu(l) <= lv_cu(l - 1); lv_lu(l) <= lv_lu(l - 1); end if;
                        lv_cv(l) <= lv_cv(l - 1); lv_lv(l) <= lv_lv(l - 1);
                    else
                        lv_nv(l) <= lv_nv(l - 1) + 1; lv_nu(l) <= lv_nu(l - 1);
                        if v_b = '1' and lv_nv(l - 1) < l_nvv then lv_cv(l) <= lv_nv(l - 1) + 1; lv_lv(l) <= to_unsigned(l, 3);
                        else lv_cv(l) <= lv_cv(l - 1); lv_lv(l) <= lv_lv(l - 1); end if;
                        lv_cu(l) <= lv_cu(l - 1); lv_lu(l) <= lv_lu(l - 1);
                    end if;
                else
                    lv_h(l) <= lv_h(l - 1); lv_lev(l) <= lv_lev(l - 1);
                    lv_nu(l) <= lv_nu(l - 1); lv_nv(l) <= lv_nv(l - 1);
                    lv_cu(l) <= lv_cu(l - 1); lv_lu(l) <= lv_lu(l - 1);
                    lv_cv(l) <= lv_cv(l - 1); lv_lv(l) <= lv_lv(l - 1);
                end if;
            end loop;

            -- 9: the end of the tree: the low u edge's mask, the edges' alphas (P12 level alpha, Nyquist alpha of the
            --    edge's count and of its maker's other axis), the final panel's alphas (both axes), the feature bits
            if lv_nu(4) < l_nuv then v_nd := lv_nu(4); else v_nd := l_nuv; end if;
            v_mu := shift_right(x"FFFF", to_integer(v_nd));
            if dl_run = '1' then q9_lou <= n_v(16 downto 1) and shift_right(x"FFFF", to_integer(l_dk));
            else q9_lou <= pq_fu(8) and v_mu; end if;
            v_a0u := f_an(l_lua, "000"); v_a0v := f_an(l_lva, "000");
            q9_a0 <= f_min4(v_a0u, v_a0v);
            if lv_cu(4) = 0 then q9_alu <= v_a0u; q9_glu <= '1';
            else q9_alu <= f_min4(f_min4(c_ap(to_integer(lv_lu(4))), f_an(l_lua, lv_cu(4))), f_an(l_lva, lv_lu(4) - lv_cu(4))); q9_glu <= '0'; end if;
            if lv_cv(4) = 0 then q9_alv <= v_a0v; q9_glv <= '1';
            else q9_alv <= f_min4(f_min4(c_ap(to_integer(lv_lv(4))), f_an(l_lva, lv_cv(4))), f_an(l_lua, lv_lv(4) - lv_cv(4))); q9_glv <= '0'; end if;
            q9_an <= f_min4(f_an(l_lua, lv_nu(4)), f_an(l_lva, lv_nv(4)));
            q9_ap <= c_ap(to_integer(lv_lev(4)));
            v_tu := resize(shift_right(pq_fu(8), 13 - to_integer(lv_nu(4))), 3);
            v_tv := resize(shift_right(l_fv, 13 - to_integer(lv_nv(4))), 3);
            if v_tu >= 1 and v_tu <= 6 and v_tv >= 1 and v_tv <= 6 then q9_in34 <= '1'; else q9_in34 <= '0'; end if;
            if v_tu >= 2 and v_tu <= 5 and v_tv >= 2 and v_tv <= 5 then q9_in12 <= '1'; else q9_in12 <= '0'; end if;
            if v_tu = 0 or v_tu = 7 or v_tv = 0 or v_tv = 7 then q9_ring <= '1'; else q9_ring <= '0'; end if;
            if resize(lv_nu(4), 4) >= resize(lv_nv(4), 4) + 2 or resize(lv_nv(4), 4) >= resize(lv_nu(4), 4) + 2 then q9_strip <= '1'; else q9_strip <= '0'; end if;
            if lv_nu(4) > lv_nv(4) then q9_lamp <= l_fv(16 - to_integer(lv_nu(4)));
            elsif lv_nv(4) /= 0 then q9_lamp <= pq_fu(8)(16 - to_integer(lv_nv(4)));
            else q9_lamp <= '0'; end if;
            v_szu := signed(resize(l_lu, 10)) - signed(resize(lv_nu(4) & "0000", 10));
            v_szv := signed(resize(l_lv, 10)) - 16 - signed(resize(lv_nv(4) & "0000", 10));
            if v_szu > v_szv then q9_ml <= v_szv; else q9_ml <= v_szu; end if;   -- the smaller side (shares vbit's compare)
            if v_szu > v_szv then q9_vbit <= l_fv(12 - to_integer(lv_nv(4)));
            else q9_vbit <= pq_fu(8)(12 - to_integer(lv_nu(4))); end if;
            q9_hl <= lv_h(4)(11 downto 4);
            q9_typ <= lv_h(4)(3 downto 1);
            q9_cnt <= resize(lv_nu(4), 4) + resize(lv_nv(4), 4);
            q9_d0 <= signed(resize(lv_hb(4)(6 downto 4) & '0', 5)) - 7;
            q9_df <= signed(resize(lv_h(4)(6 downto 4) & '0', 5)) - 7;
            if lv_nv(4) < l_nvv then v_nd := lv_nv(4); else v_nd := l_nvv; end if;
            q9_dlv <= l_dlv(to_integer(v_nd));
            -- a lamp row's own period must resolve too (along the strip: the count one coarser on the other axis)
            if lv_nu(4) > lv_nv(4) then q9_alm <= f_an(l_lva, lv_nu(4)); else q9_alm <= f_an(l_lua, lv_nv(4) + 2); end if;

            -- 10: the u window; the bevel width and feature alphas from the panel's smaller side; the tone; the light
            --     threshold; the camera
            if dl_9 = '1' then v_il := dl_il; else v_il := l_ilu; end if;
            q10_wlu <= f_win(q9_lou, v_il);
            v_szu := q9_ml;
            if v_szu < 65 then q10_wb <= to_unsigned(8, 6);
            elsif v_szu < 81 then q10_wb <= to_unsigned(8, 6) + resize(unsigned(shift_right(v_szu - 65, 1)), 6);
            elsif v_szu < 97 then q10_wb <= to_unsigned(16, 6) + resize(unsigned(v_szu - 81), 6);
            else q10_wb <= to_unsigned(32, 6); end if;
            q10_acore <= f_c15(v_szu - d_lnq32);
            q10_avent <= f_c15(v_szu - d_lnq64);
            q10_alu <= q9_alu; q10_alv <= q9_alv; q10_glu <= q9_glu; q10_glv <= q9_glv;
            q10_an <= q9_an; q10_ap <= q9_ap;
            q10_strip <= q9_strip; q10_lamp <= q9_lamp; q10_in34 <= q9_in34; q10_in12 <= q9_in12; q10_ring <= q9_ring;
            q10_vbit <= q9_vbit; q10_typ <= q9_typ; q10_hl <= q9_hl; q10_dlv <= q9_dlv;
            if q9_strip = '1' then q10_anl <= f_min4(q9_an, q9_alm); else q10_anl <= q9_an; end if;
            v_pr := resize(signed('0' & (q9_a0 and "1100")) * q9_d0, 10);
            r_tone(10) <= resize(shift_right(v_pr, 2), 9) + resize(shift_right(resize(signed('0' & (f_min4(q9_an, q9_ap) and "1100")) * q9_df, 10), 3), 9);
            r_cg(10) <= s_cgs;                          -- the camera (its slews' delay lines it up with this pixel)
            if q9_cnt >= 4 then q10_lth <= resize(c_l0, 9);
            elsif q9_cnt = 3 then q10_lth <= resize(c_l3, 9);
            else q10_lth <= (others => '0'); end if;

            -- 11: the u distance's mantissa; the v coverage clamps; the panel types (is it a light?)
            if dl_10 = '1' then v_fl := dl_fl; else v_fl := l_flu; end if;
            v_m7 := f_mant(q10_wlu, v_fl);
            q11_dlu <= v_m7;
            if dl_10 = '1' then l_dlv(to_integer(dl_k10)) <= v_m7; end if;
            -- the v side draws horizontal lines on the planes: seam >= ~2.2 rows, bevel >= 2 rows (the widths' +4 =
            -- half the coverage ramp; streets wider: the per-field constants below)
            if q10_glv = '1' then v_wsv := d_wsvg4; else v_wsv := d_wsv4; end if;
            v_wb := signed(resize(q10_wb, 10));
            if v_wb > signed(resize(c_wbv, 10)) then v_wbv := v_wb; else v_wbv := signed(resize(c_wbv, 10)); end if;
            q11_csv <= f_c8(v_wsv - signed(resize(q10_dlv, 10)));
            q11_wsvb <= v_wsv + v_wbv; q11_dlv <= q10_dlv;
            if q10_glu = '1' then v_ws := d_wsug4; else v_ws := d_wsu4; end if;
            q11_wsu <= v_ws; q11_wsub <= v_ws + v_wb;
            q11_alu <= q10_alu; q11_alv <= q10_alv;
            v_isl := resize(q10_hl, 9) < q10_lth;
            v_isv := (not v_isl) and q10_typ < 2;
            v_isf := (not v_isl) and (not v_isv) and q10_typ >= 4;
            if v_isl and (q10_strip = '0' or q10_lamp = '1') then q11_emis <= f_min4(q10_anl, q10_ap);
            else q11_emis <= (others => '0'); end if;
            if v_isl and q10_in12 = '1' and q10_strip = '0' then q11_core <= "00" & q10_acore(3 downto 2);   -- the core level
            else q11_core <= (others => '0'); end if;
            if v_isv and q10_vbit = '1' and q10_in34 = '1' then q11_vent <= q10_avent; else q11_vent <= (others => '0'); end if;
            if v_isf and q10_ring = '1' then q11_frame <= q10_avent; else q11_frame <= (others => '0'); end if;

            -- 12: the u coverage clamps; the intensity's base (I0)
            q12_csu <= f_c8(q11_wsu - signed(resize(q11_dlu, 10)));
            q12_clu <= f_c8(q11_wsub - signed(resize(q11_dlu, 10)));
            q12_csv <= q11_csv; q12_clv <= f_c8(q11_wsvb - signed(resize(q11_dlv, 10)));
            q12_alu <= q11_alu; q12_alv <= q11_alv;
            if c_wire = '1' then
                v_i := 8 + resize(shift_right(r_tone(11), 2), 12);
            else
                if l_flr = '1' and l_refl = '0' then v_i := to_signed(120, 12); else v_i := to_signed(92, 12); end if;
                if c_gd = '1' then v_i := v_i - 16; end if;
                v_i := v_i + resize(r_tone(11), 12)
                       - shift_right(signed(resize(q11_vent * to_unsigned(45, 6), 12)) + signed(resize(q11_frame * to_unsigned(24, 5), 12)), 4);
            end if;
            q12_i0 <= resize(v_i, 10);
            q12_emis <= q11_emis; r_core(12) <= q11_core;

            -- 13: seam and lit-bevel coverage x the edge alphas; the emission (Wire: the seams)
            r_seam(13) <= f_max4(f_cva(q12_csu, q12_alu), f_cva(q12_csv, q12_alv));
            q13_litr <= f_max4(f_cva(q12_clu, q12_alu), f_cva(q12_clv, q12_alv));
            q13_i0 <= q12_i0;
            if c_wire = '1' then
                r_e(13) <= f_max4(f_max4(f_cva(q12_csu, q12_alu), f_cva(q12_csv, q12_alv)), resize(shift_right(q12_emis * to_unsigned(10, 4), 4), 4));
            else
                r_e(13) <= q12_emis;
            end if;

            -- 14: I1 = I0 + 86 (litr - seam) / 16; the seam's darkening 12 seam; e, core x (8 - fog) / 8
            if c_wire = '1' then q14_i1 <= q13_i0; q14_ps <= (others => '0');
            else
                q14_i1 <= q13_i0 + to_signed(C_LT(to_integer(f_c15(signed(resize(q13_litr, 6)) - signed(resize(r_seam(13), 6))))), 10);
                q14_ps <= shift_left(resize(r_seam(13), 8), 3) + shift_left(resize(r_seam(13), 8), 2);
            end if;
            v_e4 := r_e(13);                            -- a light stops at its seams
            if c_wire = '0' and (not r_seam(13)) < v_e4 then v_e4 := not r_seam(13); end if;
            r_e(14) <= resize(shift_right(v_e4 * (to_unsigned(8, 4) - l_fog), 3), 4);
            r_core(14) <= r_core(13);

            -- 15: I2 = clamp(I1 - 12 seam, 0, 204); the camera term 3 cg; the camera halves the emission where dark
            v_i := resize(q14_i1, 12) - signed(resize(q14_ps, 12));
            if v_i < 0 then q15_i2 <= (others => '0'); elsif v_i > 204 then q15_i2 <= to_unsigned(204, 8);
            else q15_i2 <= unsigned(v_i(7 downto 0)); end if;
            if r_cg(14)(6) = '1' then q15_pc <= -signed(resize(shift_left(resize(unsigned(abs(r_cg(14))), 10), 1) + resize(unsigned(abs(r_cg(14))), 10), 11));
            else q15_pc <= signed(resize(shift_left(resize(unsigned(r_cg(14)), 10), 1) + resize(unsigned(r_cg(14)), 10), 11)); end if;
            if r_cg(14) < -8 then r_e(15) <= shift_right(r_e(14), 1); else r_e(15) <= r_e(14); end if;
            r_core(15) <= r_core(14);

            -- 16: I3 = clamp(I2 + 3 cg, 0, 204) (Canopy: the floor reflects at a quarter)
            v_i := signed(resize(q15_i2, 12)) + resize(q15_pc, 12);
            if v_i < 0 then v_i := (others => '0'); elsif v_i > 204 then v_i := to_signed(204, 12); end if;
            if l_refl = '1' then
                q16_i3 <= unsigned(v_i(9 downto 2)); r_e(16) <= shift_right(r_e(15), 2); r_core(16) <= (others => '0');
            else
                q16_i3 <= unsigned(v_i(7 downto 0)); r_e(16) <= r_e(15); r_core(16) <= r_core(15);
            end if;

            -- 17: (end - I3) x fog (eighths)
            q17_pf <= resize((signed(resize(l_ie, 10)) - signed(resize(q16_i3, 10))) * signed('0' & l_fog), 13);
            q17_i3 <= q16_i3;

            -- 18: I4 = I3 + the fog's share; the sky (Deck, above the horizon); the palette and light addresses
            v_i := signed(resize(q17_i3, 12)) + resize(shift_right(q17_pf, 3), 12);
            if l_sur = '0' then
                r_pal_a <= c_pal & l_sky;
                r_lit_a <= c_pal & "000000";
            else
                r_pal_a <= c_pal & unsigned(v_i(7 downto 0));
                r_lit_a <= c_pal & r_core(17)(1 downto 0) & r_e(17);
            end if;

            -- 19: the ROMs (EBR); 20: fabric copies; 21: palette + light, saturated
            q20_pal <= r_pal_q; q20_lit <= r_lit_q;
            v_y := signed(resize(unsigned(q20_pal(31 downto 22)), 12)) + resize(signed(q20_lit(31 downto 22)), 12);
            v_u := signed(resize(unsigned(q20_pal(21 downto 12)), 12)) + resize(signed(q20_lit(21 downto 12)), 12);
            v_v := signed(resize(unsigned(q20_pal(11 downto 2)), 12)) + resize(signed(q20_lit(11 downto 2)), 12);
            if v_y < 64 then s_y21 <= to_unsigned(64, 10); elsif v_y > 940 then s_y21 <= to_unsigned(940, 10); else s_y21 <= unsigned(v_y(9 downto 0)); end if;
            if v_u < 64 then s_u21 <= to_unsigned(64, 10); elsif v_u > 960 then s_u21 <= to_unsigned(960, 10); else s_u21 <= unsigned(v_u(9 downto 0)); end if;
            if v_v < 64 then s_v21 <= to_unsigned(64, 10); elsif v_v > 960 then s_v21 <= to_unsigned(960, 10); else s_v21 <= unsigned(v_v(9 downto 0)); end if;

            -- carries
            for k in 11 to 15 loop r_cg(k) <= r_cg(k - 1); end loop;
            r_tone(11) <= r_tone(10);
            r_e(17) <= r_e(16); r_core(13) <= r_core(12); r_core(17) <= r_core(16);
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- Output conditioning (plain FIRs before the gate, as the slimmed shell allows): [1 2 1]/4 on Y, U and V (the
    -- HD HDMI bar fix for crisp moving edges), luma scaled toward black (13/16), the blanking gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s  : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- 22: black off the generated avid (and the two samples before it for the FIR)
            if s_gav_sr(C_E - 2) = '0' then
                s_y26 <= c_ky; s_u26 <= c_ku; s_v26 <= c_kv;
            else
                s_y26 <= s_y21; s_u26 <= s_u21; s_v26 <= s_v21;
            end if;
            s_y26d <= s_y26; s_u26d <= s_u26; s_v26d <= s_v26;
            s_y26e <= s_y26d; s_u26e <= s_u26d; s_v26e <= s_v26d;
            -- 23: [1 2 1] / 4
            v_s := resize(s_y26, 12) + resize(s_y26e, 12) + shift_left(resize(s_y26d, 12), 1); s_y27 <= v_s(11 downto 2);
            v_s := resize(s_u26, 12) + resize(s_u26e, 12) + shift_left(resize(s_u26d, 12), 1); s_u27 <= v_s(11 downto 2);
            v_s := resize(s_v26, 12) + resize(s_v26e, 12) + shift_left(resize(s_v26d, 12), 1); s_v27 <= v_s(11 downto 2);
            -- 24: luma 13/16
            if s_y27 > 64 then v_dl := s_y27 - 64; else v_dl := (others => '0'); end if;
            s_y28 <= s_y27 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            s_u28 <= s_u27; s_v28 <= s_v27;
            -- 25: blanking gate
            if s_gav_sr(C_LAT - 2) = '1' then
                s_y29 <= s_y28; s_u29 <= s_u28; s_v29 <= s_v28;
            else
                s_y29 <= to_unsigned(64, 10); s_u29 <= to_unsigned(512, 10); s_v29 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y29);
    data_out.u       <= std_logic_vector(s_u29);
    data_out.v       <= std_logic_vector(s_v29);
    data_out.hsync_n <= y_q(0);
    data_out.vsync_n <= y_q(1);
    data_out.field_n <= y_q(2);
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture greeble;
