-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Circlet v0.1.0 -- Vellum.  Circles in circles: k equal circles inside a circle, mutually tangent and
-- tangent to it, each holding k more, down to dust (after Leibniz's packing and the Apollonian gasket),
-- on an endless zoom that dives into one child and lands one generation down every half period.  Every
-- generation one step darker or lighter in a four-grey ping-pong cycle.  Luma only (U = V = 512).
--
--   K1  X        zoom-centre offset across the screen (the picture expands from there)
--   K2  Y        the same, vertically
--   K3  Scale    zoom 1 .. 2.5 x (exponential)
--   K4  Children k = 2, 3, 4, 5, 6 (stepped; hysteresis with both ends reachable)
--   K5  Drift    the endless zoom, in (right) or out (left); still within 24 counts of the centre
--   K6  Camera   luma advances each region's generation tone (contour bands of the picture); square law
--   S7  Glide    Off / On
--   S8  Gaps     Open / Filled (an inscribed circle in every curved gap: rims and centre)
--   S9  Tone     Grey (ping-pong of four greys) / Ink (depth parity)
--   S10 Weight   Bold (discs) / Fine (outlines over a dim fill)
--   S11 Source   Video / Osc
--   P12 SPIN     the turn of every child inside its parent: centre = straight zoom, ends = the strongest
--                pinwheel (a quarter of the k-fold period per generation); the zoom spirals with it
--
-- Engine (a scanline renderer; the integer model .vellum_work/rb_circlet/imodel.py mirrors it):
--   per field  (vblank zone, "no avid for 1024 clocks"): histogram banks cleared; a step sequencer on the
--              shared pipelined multiplier / square root / divider works out the zoom similarity (fixed point
--              of "enter child 0", the zoom phase as a complex power), picks the seed disc (the deepest disc
--              on the zoom path that covers the canvas) and fills the 14-level table: per level and slot the
--              child (or gap leaf) offset in screen units, its radius and its fade weight (pixel cap).
--   per line   a breadth-first walk of the disc tree from the seed, culled to the next row (queue in block
--              RAM), feeds a chord unit: per disc 1, 2, 4 or 8 sub-lines (by edge slope and disc size), each
--              h = sqrt((R - |dy|)(R + |dy|)) on the shared multiplier and a ROM square root, and two edge
--              events with a box-filtered fraction into a depth histogram (8-bit, two parity banks, even /
--              odd pixel halves, read-modify-write with 3-deep forwarding).  The display pass prefix-sums the
--              other bank: depth (1/16 steps) -> grey tone (fraction = anti-aliasing), the camera's tone
--              offset, Fine outlines, luma [1 2 1] and 13/16 toward black, the blanking gate.
-- Virtual 1080-line coordinates from the timing ID; generated avid; one latency in every mode.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.circlet_pkg.all;
use work.all;

architecture circlet of program_top is
    constant C_LAT : integer := 16;    -- = processing_delay_clks

    constant C_DEF_K3  : integer := 300;
    constant C_DEF_P12 : integer := 660;

    ---------------------------------------------------------------------------
    -- [A] timing-ID constants
    ---------------------------------------------------------------------------
    function f_ystep(t : std_logic_vector(3 downto 0)) return unsigned is   -- x-px per field line, Q8
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(569, 10);
            when 4          => return to_unsigned(288, 10);
            when 8          => return to_unsigned(480, 10);
            when 12         => return to_unsigned(240, 10);
            when 1 | 2 | 10 => return to_unsigned(512, 10);
            when others     => return to_unsigned(256, 10);
        end case;
    end function;
    function f_sxh(t : std_logic_vector(3 downto 0)) return unsigned is     -- half virtual px per px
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
    -- ping-pong grey of a tone index (0..5), 10-bit luma
    function f_grey(i : unsigned(2 downto 0); ink : std_logic) return unsigned is
    begin
        if ink = '1' then
            if i(0) = '1' then return to_unsigned(940, 10); else return to_unsigned(64, 10); end if;
        end if;
        case to_integer(i) is
            when 0      => return to_unsigned(64, 10);
            when 1 | 5  => return to_unsigned(379, 10);
            when 2 | 4  => return to_unsigned(660, 10);
            when others => return to_unsigned(940, 10);
        end case;
    end function;
    -- (v mod 6) for v in 0 .. 63
    function f_mod6(v : unsigned(5 downto 0)) return unsigned is
    begin
        return to_unsigned(to_integer(v) mod 6, 3);
    end function;
    function f_abs21(v : signed(20 downto 0)) return unsigned is
    begin
        if v(20) = '1' then return unsigned(-v); else return unsigned(v); end if;
    end function;

    -- radius (product >> 17), saturated to 19 bits
    function f_sat19(p : signed(41 downto 0)) return unsigned is
        variable v : signed(41 downto 0);
    begin
        v := shift_right(p, 17);
        if v > 524287 then return to_unsigned(524287, 20); end if;
        if v < 0 then return to_unsigned(0, 20); end if;
        return unsigned(v(19 downto 0));
    end function;
    -- fade weight: clamp((R icap >> 16) - 16, 0, 16)
    function f_alpha(p : signed(41 downto 0)) return unsigned is
        variable v : signed(41 downto 0);
    begin
        v := shift_right(p, 16) - 16;
        if v <= 0 then return to_unsigned(0, 5); end if;
        if v >= 16 then return to_unsigned(16, 5); end if;
        return unsigned(v(4 downto 0));
    end function;

    function f_last(lg : unsigned(1 downto 0)) return unsigned is
    begin
        case to_integer(lg) is
            when 0 => return "000";
            when 1 => return "001";
            when 2 => return "011";
            when others => return "111";
        end case;
    end function;
    -- sub-line offset numerator n = 2 i + 1 - S: |n| and its sign
    function f_nmag(lg : unsigned(1 downto 0); i : unsigned(2 downto 0)) return unsigned is
        variable n : integer;
    begin
        case to_integer(lg) is
            when 0 => n := 0;
            when 1 => n := 2 * to_integer(i(0 downto 0)) - 1;
            when 2 => n := 2 * to_integer(i(1 downto 0)) - 3;
            when others => n := 2 * to_integer(i) - 7;
        end case;
        if n < 0 then n := -n; end if;
        return to_unsigned(n, 3);
    end function;
    function f_nneg(lg : unsigned(1 downto 0); i : unsigned(2 downto 0)) return std_logic is
    begin
        case to_integer(lg) is
            when 0 => return '0';
            when 1 => return not i(0);
            when 2 => return not i(1);
            when others => return not i(2);
        end case;
    end function;
    -- round(256 / g), g = 1 .. 63
    function f_invg(g : unsigned(5 downto 0)) return unsigned is
        variable v : integer;
    begin
        if g = 0 then return to_unsigned(256, 9); end if;
        v := (512 + to_integer(g)) / (2 * to_integer(g));
        return to_unsigned(v, 9);
    end function;

    attribute no_rw_check : boolean;

    ---------------------------------------------------------------------------
    -- [A] timing, zone, width, generated avid
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ysr  : unsigned(9 downto 0) := to_unsigned(256, 10);
    signal s_sxr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_ys   : unsigned(9 downto 0) := to_unsigned(256, 10);    -- field-latched
    signal s_sx   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(13 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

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
    signal s_gav_sr   : t_bit_shift := (others => '0');
    signal s_field_q  : std_logic := '1';

    ---------------------------------------------------------------------------
    -- [B] controls
    ---------------------------------------------------------------------------
    type t_g13 is array (0 to 4) of unsigned(12 downto 0);   -- X, Y, Scale, Camera, Spin (Q3)
    signal s_g : t_g13 := (to_unsigned(4096, 13), to_unsigned(4096, 13), to_unsigned(C_DEF_K3 * 8, 13),
                           to_unsigned(8184, 13), to_unsigned(C_DEF_P12 * 8, 13));
    signal z_gc : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';
    signal z_gm : unsigned(12 downto 0) := (others => '0');
    signal z_gd : signed(14 downto 0) := (others => '0');
    signal z_gr : unsigned(9 downto 0) := (others => '0');
    signal z_gp : unsigned(1 downto 0) := (others => '0');
    signal s_glide, s_filled, s_ink, s_fine, s_osc : std_logic := '0';
    signal s_kz   : unsigned(2 downto 0) := to_unsigned(1, 3);     -- children zone (k - 2)
    signal s_kval : std_logic := '0';
    signal s_k    : unsigned(2 downto 0) := to_unsigned(3, 3);
    -- drift
    signal s_spd  : signed(13 downto 0) := (others => '0');        -- phase step per field (Q16 of a period)
    signal s_tspd : signed(13 downto 0) := (others => '0');
    signal s_phi  : unsigned(15 downto 0) := (others => '0');
    signal s_toff : unsigned(2 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- [C] shared arithmetic: pipelined signed 21 x 21 multiplier, ROM square root, serial divider, ROMs
    ---------------------------------------------------------------------------
    signal m_a, m_b : signed(20 downto 0) := (others => '0');      -- operands (registered)
    signal m_p0, m_p1, m_p2 : signed(28 downto 0) := (others => '0');
    signal m_p  : signed(41 downto 0) := (others => '0');          -- product, valid 3 clocks after m_a / m_b
    signal fa, fb : signed(20 downto 0) := (others => '0');        -- engine operands
    signal ca, cb : signed(20 downto 0) := (others => '0');        -- chord operands
    signal fe_on : std_logic := '0';                               -- the engine owns the multiplier / sqrt

    -- square root: X (40 bits) -> floor-ish sqrt (20 bits); 9 stages
    signal q_x, fq_x, cq_x : unsigned(39 downto 0) := (others => '0');
    signal q1_x : unsigned(39 downto 0) := (others => '0');
    signal q1_e : unsigned(5 downto 0) := (others => '0');
    signal q1_z : std_logic := '0';
    signal q2_n : unsigned(39 downto 0) := (others => '0');
    signal q2_s : unsigned(4 downto 0) := (others => '0');         -- half shift
    signal q2_z, q3_z, q4_z, q5_z, q6_z : std_logic := '0';
    signal q3_fr, q4_fr, q3b_fr : unsigned(11 downto 0) := (others => '0');
    signal q3b_s : unsigned(4 downto 0) := (others => '0');
    signal q3b_z : std_logic := '0';
    signal q3_s, q4_s, q5_s, q6_s : unsigned(4 downto 0) := (others => '0');
    signal sq_a : unsigned(7 downto 0) := (others => '0');
    signal sq_q, q4_rom : unsigned(31 downto 0) := (others => '0');
    signal q5_v : unsigned(19 downto 0) := (others => '0');
    signal q5_i : unsigned(23 downto 0) := (others => '0');
    signal q6_v : unsigned(20 downto 0) := (others => '0');
    signal q_h  : unsigned(19 downto 0) := (others => '0');        -- result, 9 clocks after q_x

    -- divider
    signal d_go, d_busy : std_logic := '0';
    signal d_n : unsigned(34 downto 0) := (others => '0');
    signal d_d : unsigned(19 downto 0) := (others => '0');
    signal d_r : unsigned(20 downto 0) := (others => '0');
    signal d_q : unsigned(34 downto 0) := (others => '0');
    signal d_i : unsigned(5 downto 0) := (others => '0');

    -- ROMs: sine (quarter wave), exp2
    signal sn_a, ex_a : unsigned(7 downto 0) := (others => '0');
    signal sn_q, ex_q, sn_f, ex_f : unsigned(15 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- [C] per-field engine
    ---------------------------------------------------------------------------
    signal f_st : unsigned(6 downto 0) := (others => '0');         -- step
    signal f_ph : unsigned(2 downto 0) := (others => '0');         -- phase within a step (8 clocks)
    signal f_run : std_logic := '0';
    -- knob values for this field
    signal f_x, f_y, f_k3, f_k6, f_p : unsigned(9 downto 0) := (others => '0');
    -- trig / exp helper
    signal h_ang : unsigned(15 downto 0) := (others => '0');
    signal h_q   : unsigned(1 downto 0) := (others => '0');
    signal h_fr6 : unsigned(5 downto 0) := (others => '0');
    signal h_top : std_logic := '0';
    signal h_s0  : unsigned(15 downto 0) := (others => '0');
    signal h_v   : signed(16 downto 0) := (others => '0');
    signal h_ei  : signed(3 downto 0) := (others => '0');
    signal h_fr4 : unsigned(3 downto 0) := (others => '0');
    signal h_e0  : unsigned(16 downto 0) := (others => '0');
    signal h_m   : unsigned(16 downto 0) := (others => '0');       -- 2^frac, Q15
    -- geometry
    signal c_tw  : signed(15 downto 0) := (others => '0');
    signal c_ct, c_st : signed(16 downto 0) := (others => '0');
    signal c_mx, c_my : signed(20 downto 0) := (others => '0');    -- m, Q17
    signal c_ax, c_ay : signed(20 downto 0) := (others => '0');
    signal c_n2  : unsigned(19 downto 0) := (others => '0');
    signal c_t3  : signed(41 downto 0) := (others => '0');
    signal c_inv : unsigned(19 downto 0) := (others => '0');
    signal c_tx, c_ty, c_px, c_py : signed(20 downto 0) := (others => '0');
    signal c_apm : unsigned(17 downto 0) := (others => '0');
    signal c_g   : unsigned(15 downto 0) := (others => '0');
    signal c_xv, c_yv : signed(10 downto 0) := (others => '0');
    signal c_aa, c_bb : unsigned(11 downto 0) := (others => '0');
    signal c_dmax : unsigned(11 downto 0) := (others => '0');
    signal c_sc  : unsigned(16 downto 0) := (others => '0');
    signal c_r0  : unsigned(19 downto 0) := (others => '0');
    signal c_r0x : unsigned(19 downto 0) := (others => '0');
    signal c_e12 : signed(15 downto 0) := (others => '0');         -- zoom exponent (phi * L2) >> 16, Q12
    signal c_th  : unsigned(15 downto 0) := (others => '0');       -- B's angle
    signal c_n   : unsigned(1 downto 0) := (others => '0');        -- path level under test
    signal c_mag : unsigned(19 downto 0) := (others => '0');
    signal c_ex, c_ey : signed(20 downto 0) := (others => '0');
    signal c_sx, c_sy : signed(20 downto 0) := (others => '0');
    signal c_ux, c_uy : unsigned(16 downto 0) := (others => '0');
    signal c_d2 : unsigned(41 downto 0) := (others => '0');
    signal c_seed : unsigned(1 downto 0) := (others => '0');
    signal c_pzx, c_pzy : signed(20 downto 0) := (others => '0');
    signal c_gc  : unsigned(10 downto 0) := (others => '0');       -- camera gain
    signal c_wc, c_hc : unsigned(14 downto 0) := (others => '0');
    signal c_icap : unsigned(14 downto 0) := (others => '0');
    signal c_invsx : unsigned(12 downto 0) := (others => '0');
    signal c_hc8 : unsigned(17 downto 0) := (others => '0');
    -- per-field results used by the line engine / display
    signal r_sx, r_sy : signed(20 downto 0) := (others => '0');    -- seed centre
    signal r_s    : unsigned(1 downto 0) := (others => '0');       -- seed level
    signal r_k    : unsigned(2 downto 0) := to_unsigned(3, 3);
    signal r_kr, r_kc0, r_krho, r_kcen : unsigned(17 downto 0) := (others => '0');
    signal r_kl2  : unsigned(13 downto 0) := (others => '0');
    signal r_fill : std_logic := '0';
    signal r_ys   : unsigned(9 downto 0) := to_unsigned(256, 10);
    signal r_ys3, r_ys5, r_ys7 : unsigned(11 downto 0) := (others => '0');
    signal r_hrow : unsigned(4 downto 0) := (others => '0');
    signal r_h4, r_h12, r_h48 : unsigned(10 downto 0) := (others => '0');
    signal r_whalf : signed(15 downto 0) := to_signed(15360, 16);
    signal r_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal r_push : std_logic_vector(15 downto 0) := (others => '0');
    signal r_y0   : signed(19 downto 0) := (others => '0');        -- row 0 centre, Q8
    signal r_ink, r_fine : std_logic := '0';
    signal r_gc   : unsigned(10 downto 0) := (others => '0');
    signal r_toff : unsigned(2 downto 0) := (others => '0');
    -- table loop
    signal t_run  : std_logic := '0';
    signal t_lv   : unsigned(3 downto 0) := (others => '0');
    signal t_sl   : unsigned(3 downto 0) := (others => '0');       -- slot: 0..5 children, 8..13 rims, 14 centre, 15 scalars
    signal t_c    : unsigned(4 downto 0) := (others => '0');
    signal t_ph   : unsigned(1 downto 0) := (others => '0');
    signal t_ex, t_ey : signed(20 downto 0) := (others => '0');
    signal t_r    : unsigned(19 downto 0) := (others => '0');
    signal t_rch, t_rrim, t_rcen, t_rnx : unsigned(19 downto 0) := (others => '0');
    signal t_ach, t_arim, t_acen, t_anx : unsigned(4 downto 0) := (others => '0');
    signal t_kx, t_ky : signed(20 downto 0) := (others => '0');    -- constant operand of the CMUL
    signal t_p1, t_p2, t_p3 : signed(41 downto 0) := (others => '0');
    signal t_done : std_logic := '0';
    signal t_kick : std_logic := '0';
    -- V table: Vx (20) | Vy (20) | R (19) | alpha (5)
    type t_vt is array (0 to 255) of std_logic_vector(63 downto 0);
    signal vt_ram : t_vt := (others => (others => '0'));
    attribute no_rw_check of vt_ram : signal is true;
    signal vt_we : std_logic := '0';
    signal vt_wa, vt_ra : unsigned(7 downto 0) := (others => '0');
    signal vt_wd : std_logic_vector(63 downto 0) := (others => '0');
    signal vt_q, vt_f : std_logic_vector(63 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- [D] line engine: BFS queue, candidates, chord FIFO, chord unit, histogram
    ---------------------------------------------------------------------------
    type t_qr is array (0 to 255) of std_logic_vector(47 downto 0);
    signal qu_ram : t_qr := (others => (others => '0'));
    attribute no_rw_check of qu_ram : signal is true;
    signal qu_we : std_logic := '0';
    signal qu_wa, qu_ra : unsigned(7 downto 0) := (others => '0');
    signal qu_wd : std_logic_vector(47 downto 0) := (others => '0');
    signal qu_q, qu_f : std_logic_vector(47 downto 0) := (others => '0');
    signal b_run : std_logic := '0';
    signal b_kick : std_logic := '0';
    signal b_bank : std_logic := '0';                              -- bank being built
    signal b_head, b_tail : unsigned(8 downto 0) := (others => '0');
    signal b_yc  : signed(19 downto 0) := (others => '0');         -- row centre, Q4
    signal e_y   : signed(19 downto 0) := (others => '0');         -- row centre, Q8
    -- parent buffer
    signal p_req : std_logic_vector(2 downto 0) := (others => '0');-- queue read in flight
    signal p_nv  : std_logic := '0';                               -- next parent valid
    signal p_nx, p_ny : signed(20 downto 0) := (others => '0');
    signal p_nt  : unsigned(3 downto 0) := (others => '0');
    signal p_cv  : std_logic := '0';                               -- current parent valid
    signal p_cx, p_cy : signed(20 downto 0) := (others => '0');
    signal p_ct  : unsigned(3 downto 0) := (others => '0');
    signal p_sl  : unsigned(3 downto 0) := (others => '0');        -- next slot to issue
    signal p_last : std_logic := '0';
    -- candidate pipe: c1 (read issued) .. c5
    type t_cand is record
        v : std_logic;
        child : std_logic;
        t : unsigned(3 downto 0);
        px, py : signed(20 downto 0);
    end record;
    constant C_CAND0 : t_cand := ('0', '0', (others => '0'), (others => '0'), (others => '0'));
    type t_candp is array (1 to 3) of t_cand;
    signal cp : t_candp := (others => C_CAND0);
    signal c4_v, c4_ch, c5_v, c5_ch : std_logic := '0';
    signal c4_t, c5_t : unsigned(3 downto 0) := (others => '0');
    signal c4_x, c4_y, c5_x, c5_y, c5_dy : signed(20 downto 0) := (others => '0');
    signal c4_r, c5_r : unsigned(18 downto 0) := (others => '0');
    signal c4_a, c5_a : unsigned(4 downto 0) := (others => '0');
    signal c4_cu, c5_cu : unsigned(20 downto 0) := (others => '0');
    signal c5_xin : std_logic := '0';
    signal c6_v, c6_ch, c6_any : std_logic := '0';
    signal c6_t : unsigned(3 downto 0) := (others => '0');
    signal c6_x, c6_y, c6_dy : signed(20 downto 0) := (others => '0');
    signal c6_r : unsigned(18 downto 0) := (others => '0');
    signal c6_a : unsigned(4 downto 0) := (others => '0');
    signal c6_cu, c6_ady : unsigned(20 downto 0) := (others => '0');
    signal b_infl : unsigned(2 downto 0) := (others => '0');
    -- chord FIFO (8 deep): cx (21) | dy (21) | R (19) | alpha (5)
    type t_ff is array (0 to 7) of std_logic_vector(65 downto 0);
    signal ff_m : t_ff := (others => (others => '0'));
    signal ff_wp, ff_rp : unsigned(2 downto 0) := (others => '0');
    signal ff_n : unsigned(3 downto 0) := (others => '0');
    -- chord unit
    signal k_v  : std_logic := '0';                                -- a disc is being issued
    signal k_cx : signed(20 downto 0) := (others => '0');
    signal k_dy : signed(20 downto 0) := (others => '0');
    signal k_r  : unsigned(18 downto 0) := (others => '0');
    signal k_a  : unsigned(4 downto 0) := (others => '0');
    signal k_lg : unsigned(1 downto 0) := (others => '0');
    signal k_i  : unsigned(2 downto 0) := (others => '0');
    signal k_ph : std_logic := '0';
    signal k_pop : std_logic := '0';
    signal j_v  : std_logic := '0';                                -- disc staged for setup
    signal j_cx : signed(20 downto 0) := (others => '0');
    signal j_dy : signed(20 downto 0) := (others => '0');
    signal j_r  : unsigned(18 downto 0) := (others => '0');
    signal j_a  : unsigned(4 downto 0) := (others => '0');
    signal j_ac : unsigned(20 downto 0) := (others => '0');
    signal j_t1, j_t2, j_t3 : unsigned(18 downto 0) := (others => '0');
    signal j_rdy : std_logic := '0';
    signal j_lg : unsigned(1 downto 0) := (others => '0');
    -- issue pipe: i1 (sub-line dy) -> i2 (|dy|, test) -> multiplier -> sqrt -> event
    signal i1_v : std_logic := '0';
    signal i1_dy : signed(20 downto 0) := (others => '0');
    signal i1_r : unsigned(18 downto 0) := (others => '0');
    signal i1_cx : signed(20 downto 0) := (others => '0');
    signal i1_w : unsigned(4 downto 0) := (others => '0');
    signal i2_v : std_logic := '0';
    signal i2_a : unsigned(20 downto 0) := (others => '0');
    signal i2_r : unsigned(18 downto 0) := (others => '0');
    signal i2_cx : signed(20 downto 0) := (others => '0');
    signal i2_w : unsigned(4 downto 0) := (others => '0');
    constant C_TAGD : integer := 12;                               -- operands -> q_h
    type t_tag is record
        v : std_logic;
        bk : std_logic;
        cx : signed(20 downto 0);
        w : unsigned(4 downto 0);
    end record;
    constant C_TAG0 : t_tag := ('0', '0', (others => '0'), (others => '0'));
    type t_tagp is array (0 to C_TAGD) of t_tag;
    signal tg : t_tagp := (others => C_TAG0);
    -- events
    signal ev_v, ev2_v : std_logic := '0';
    signal ev_x, ev2_x : signed(20 downto 0) := (others => '0');
    signal ev_w, ev2_w : unsigned(4 downto 0) := (others => '0');
    signal ev_neg, ev_bk, ev2_bk : std_logic := '0';
    signal e1_v, e1_neg, e1_bk : std_logic := '0';
    signal e1_p : unsigned(11 downto 0) := (others => '0');
    signal e1_f : unsigned(3 downto 0) := (others => '0');
    signal e1_w : unsigned(4 downto 0) := (others => '0');
    -- histogram: four 1024 x 8 RAMs (bank 0 / 1, even / odd pixels)
    type t_hr is array (0 to 1023) of unsigned(7 downto 0);
    signal h0e, h0o, h1e, h1o : t_hr := (others => (others => '0'));
    attribute no_rw_check of h0e : signal is true;
    attribute no_rw_check of h0o : signal is true;
    attribute no_rw_check of h1e : signal is true;
    attribute no_rw_check of h1o : signal is true;
    type t_a10x4 is array (0 to 3) of unsigned(9 downto 0);
    type t_u8x4 is array (0 to 3) of unsigned(7 downto 0);
    signal h_ra, h_wa : t_a10x4 := (others => (others => '0'));
    signal h_wd, hq : t_u8x4 := (others => (others => '0'));
    signal h_we : std_logic_vector(3 downto 0) := (others => '0');
    -- RMW lanes (E = 0, O = 1)
    type t_a10x2 is array (0 to 1) of unsigned(9 downto 0);
    type t_s8x2 is array (0 to 1) of unsigned(7 downto 0);
    type t_hist3 is array (1 to 4) of t_a10x2;
    type t_histd3 is array (1 to 4) of t_s8x2;
    signal r0_v, r1_v, r2_v : std_logic := '0';
    signal r0_bk, r1_bk, r2_bk : std_logic := '0';
    signal r0_a, r1_a, r2_a : t_a10x2 := (others => (others => '0'));
    signal r0_d, r1_d, r2_d : t_s8x2 := (others => (others => '0'));
    signal r2_q : t_s8x2 := (others => (others => '0'));
    signal hf_a : t_hist3 := (others => (others => (others => '0')));
    signal hf_d : t_histd3 := (others => (others => (others => '0')));
    signal hf_v : std_logic_vector(1 to 4) := (others => '0');
    signal w_v : std_logic := '0';
    signal w_bk : std_logic := '0';
    signal w_a : t_a10x2 := (others => (others => '0'));
    signal w_d : t_s8x2 := (others => (others => '0'));
    -- display bank
    signal s_par : std_logic := '0';

    ---------------------------------------------------------------------------
    -- [E] display pass
    ---------------------------------------------------------------------------
    signal x_on : std_logic := '0';
    signal x_cnt : unsigned(11 downto 0) := (others => '0');
    signal x_sr : std_logic_vector(0 to 3) := (others => '0');
    signal x_odd : std_logic_vector(0 to 3) := (others => '0');
    signal x_ca : unsigned(9 downto 0) := (others => '0');
    signal x_cwe : std_logic_vector(1 downto 0) := (others => '0');
    signal d_hq : unsigned(7 downto 0) := (others => '0');
    signal d_acc : unsigned(7 downto 0) := (others => '0');
    signal d_first : std_logic := '0';
    signal d_l1, d_l2 : unsigned(7 downto 0) := (others => '0');
    -- fine line store (half resolution)
    type t_fl is array (0 to 1023) of unsigned(7 downto 0);
    signal fl_ram : t_fl := (others => (others => '0'));
    attribute no_rw_check of fl_ram : signal is true;
    signal fl_ra, fl_wa : unsigned(9 downto 0) := (others => '0');
    signal fl_q, fl_f, fl_wd : unsigned(7 downto 0) := (others => '0');
    signal fl_we : std_logic := '0';
    signal fl2_ram : t_fl := (others => (others => '0'));
    attribute no_rw_check of fl2_ram : signal is true;
    signal fl2_q, fl2_f, fl2_f2, fl2_wd : unsigned(7 downto 0) := (others => '0');
    signal s_row0 : std_logic := '1';
    signal s_rowc : unsigned(1 downto 0) := (others => '0');
    -- shading stages
    signal sa_acc, sb_acc : unsigned(7 downto 0) := (others => '0');
    signal sa_e : unsigned(8 downto 0) := (others => '0');
    signal sb_o : unsigned(4 downto 0) := (others => '0');
    signal sa_o64, sb_o64 : signed(11 downto 0) := (others => '0');
    signal sa_gx : unsigned(11 downto 0) := (others => '0');
    signal sb_oi : signed(3 downto 0) := (others => '0');
    signal sb_dd : signed(6 downto 0) := (others => '0');
    signal sb_gr : unsigned(5 downto 0) := (others => '0');
    signal sc_i0, sc_i1, sc_i2, sc_i3 : unsigned(2 downto 0) := (others => '0');
    signal sc_z0, sc_z1, sc_z2, sc_z3 : std_logic := '0';
    signal sc_f : unsigned(3 downto 0) := (others => '0');
    signal sc_c16 : unsigned(4 downto 0) := (others => '0');
    signal sc_o : unsigned(4 downto 0) := (others => '0');
    signal sc_par : std_logic := '0';
    signal sc_dd : signed(6 downto 0) := (others => '0');
    signal sc_inv : unsigned(8 downto 0) := (others => '0');
    signal sd_t0, sd_t1, sd_t2, sd_t3 : unsigned(9 downto 0) := (others => '0');
    signal sd_f, sd_o : unsigned(4 downto 0) := (others => '0');
    signal sd_c16 : unsigned(4 downto 0) := (others => '0');
    signal sd_par : std_logic := '0';
    signal se_lo, se_hi : unsigned(9 downto 0) := (others => '0');
    signal se_c16, se_o : unsigned(4 downto 0) := (others => '0');
    signal se_par : std_logic := '0';
    signal sf_y : unsigned(9 downto 0) := (others => '0');
    signal sf_o : unsigned(4 downto 0) := (others => '0');
    signal sf_par : std_logic := '0';
    signal sg_y : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_win : std_logic_vector(0 to 15) := (others => '0');
    signal so_y : unsigned(9 downto 0) := to_unsigned(64, 10);
    type t_u10x3 is array (1 to 3) of unsigned(9 downto 0);
    signal so_d : t_u10x3 := (others => to_unsigned(64, 10));
    signal so_f : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal so_c : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal so_out : unsigned(9 downto 0) := to_unsigned(64, 10);
    -- camera in the display: store reads (second copy), per-entry offset and gradient
    signal cm_ra : unsigned(7 downto 0) := (others => '0');
    signal cm_q, cm_f : unsigned(15 downto 0) := (others => '0');
    signal cm_o0, cm_o1 : signed(11 downto 0) := (others => '0');
    signal cm_g0, cm_g1 : unsigned(5 downto 0) := (others => '0');
    signal cm_dl : signed(13 downto 0) := (others => '0');
    signal cm_pr : signed(24 downto 0) := (others => '0');
    signal cm_gp : unsigned(14 downto 0) := (others => '0');
    signal cm_ph : unsigned(2 downto 0) := (others => '0');
    signal cm_px : signed(11 downto 0) := (others => '0');
    signal cm_tg : std_logic_vector(5 downto 0) := (others => '0');
    signal cm_tg2, cm_tg3 : std_logic_vector(1 downto 0) := (others => '0');
    signal cm_pre : std_logic := '0';
    signal cm_on, cm_onw : signed(11 downto 0) := (others => '0');
    signal cm_gn, cm_gnw, cm_g1x : unsigned(5 downto 0) := (others => '0');
    signal x_p1, x_p2, x_p3, x_p4 : unsigned(11 downto 0) := (others => '0');
    signal x_vis : std_logic_vector(0 to 15) := (others => '0');
    signal fl_f2 : unsigned(7 downto 0) := (others => '0');
    signal sa_g : unsigned(5 downto 0) := (others => '0');
    signal sa_first : std_logic := '0';

    ---------------------------------------------------------------------------
    -- [F] source: luma -> 32-px box -> horizontal slew -> vertical slew (eighth-res store)
    ---------------------------------------------------------------------------
    signal s_ox, s_oy : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    signal s_sl, s_sfirst : unsigned(7 downto 0) := (others => '0');
    signal s_sv, s_svd : std_logic := '0';
    signal s_col : unsigned(11 downto 0) := (others => '0');
    type t_bx is array (0 to 255) of unsigned(7 downto 0);
    signal bx_ram : t_bx := (others => (others => '0'));
    attribute no_rw_check of bx_ram : signal is true;
    signal bx_wp, bx_rp : unsigned(7 downto 0) := (others => '0');
    signal bx_q, bx_f : unsigned(7 downto 0) := (others => '0');
    signal s_bcnt : unsigned(5 downto 0) := (others => '0');
    signal s_bsum : unsigned(12 downto 0) := (others => '0');
    signal s_bv : std_logic := '0';
    signal s_bcol : unsigned(11 downto 0) := (others => '0');
    signal s_hv : unsigned(11 downto 0) := (others => '0');        -- horizontal slew, Q4
    signal s_hcol : unsigned(11 downto 0) := (others => '0');
    signal s_hvv : std_logic := '0';
    signal s_fl, s_seen : std_logic := '1';
    type t_ls is array (0 to 255) of unsigned(15 downto 0);
    signal la_ram, lb_ram : t_ls := (others => (others => '0'));
    attribute no_rw_check of la_ram : signal is true;
    attribute no_rw_check of lb_ram : signal is true;
    signal la_ra, l_wa : unsigned(7 downto 0) := (others => '0');
    signal la_q, la_f, l_wd : unsigned(15 downto 0) := (others => '0');
    signal l_we : std_logic := '0';
    signal s_lph : std_logic_vector(0 to 3) := (others => '0');
    signal s_lh  : unsigned(11 downto 0) := (others => '0');
    signal s_lfl : std_logic := '0';
    signal s_mean : unsigned(29 downto 0) := (others => '0');
    signal r_mean : unsigned(11 downto 0) := (others => '0');      -- Q4 luma

begin

    ---------------------------------------------------------------------------
    -- ROMs and RAMs (one write statement each; registered reads)
    ---------------------------------------------------------------------------
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            sn_q <= C_SIN(to_integer(sn_a));
            ex_q <= C_EXP(to_integer(ex_a));
            sq_q <= C_SQRT(to_integer(sq_a));
        end if;
    end process p_rom;

    p_vt : process(clk)
    begin
        if rising_edge(clk) then
            vt_q <= vt_ram(to_integer(vt_ra));
            if vt_we = '1' then vt_ram(to_integer(vt_wa)) <= vt_wd; end if;
        end if;
    end process p_vt;

    p_qu : process(clk)
    begin
        if rising_edge(clk) then
            qu_q <= qu_ram(to_integer(qu_ra));
            if qu_we = '1' then qu_ram(to_integer(qu_wa)) <= qu_wd; end if;
        end if;
    end process p_qu;

    p_h0e : process(clk)
    begin
        if rising_edge(clk) then
            hq(0) <= h0e(to_integer(h_ra(0)));
            if h_we(0) = '1' then h0e(to_integer(h_wa(0))) <= h_wd(0); end if;
        end if;
    end process p_h0e;
    p_h0o : process(clk)
    begin
        if rising_edge(clk) then
            hq(1) <= h0o(to_integer(h_ra(1)));
            if h_we(1) = '1' then h0o(to_integer(h_wa(1))) <= h_wd(1); end if;
        end if;
    end process p_h0o;
    p_h1e : process(clk)
    begin
        if rising_edge(clk) then
            hq(2) <= h1e(to_integer(h_ra(2)));
            if h_we(2) = '1' then h1e(to_integer(h_wa(2))) <= h_wd(2); end if;
        end if;
    end process p_h1e;
    p_h1o : process(clk)
    begin
        if rising_edge(clk) then
            hq(3) <= h1o(to_integer(h_ra(3)));
            if h_we(3) = '1' then h1o(to_integer(h_wa(3))) <= h_wd(3); end if;
        end if;
    end process p_h1o;

    p_fl : process(clk)
    begin
        if rising_edge(clk) then
            fl_q <= fl_ram(to_integer(fl_ra));
            if fl_we = '1' then fl_ram(to_integer(fl_wa)) <= fl_wd; end if;
        end if;
    end process p_fl;
    p_fl2 : process(clk)
    begin
        if rising_edge(clk) then
            fl2_q <= fl2_ram(to_integer(fl_ra));
            if fl_we = '1' then fl2_ram(to_integer(fl_wa)) <= fl2_wd; end if;
        end if;
    end process p_fl2;

    p_bx : process(clk)
    begin
        if rising_edge(clk) then
            bx_q <= bx_ram(to_integer(bx_rp));
            if s_sv = '1' then bx_ram(to_integer(bx_wp)) <= s_sl; end if;
        end if;
    end process p_bx;

    p_la : process(clk)
    begin
        if rising_edge(clk) then
            la_q <= la_ram(to_integer(la_ra));
            if l_we = '1' then la_ram(to_integer(l_wa)) <= l_wd; end if;
        end if;
    end process p_la;
    p_lb : process(clk)
    begin
        if rising_edge(clk) then
            cm_q <= lb_ram(to_integer(cm_ra));
            if l_we = '1' then lb_ram(to_integer(l_wa)) <= l_wd; end if;
        end if;
    end process p_lb;

    ---------------------------------------------------------------------------
    -- [A] TIMING, ZONE, WIDTH, LATCHES; [B] CONTROLS (glides, drift, children)
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_s  : signed(10 downto 0);
        variable v_z  : unsigned(12 downto 0);
        variable v_k  : unsigned(9 downto 0);
        variable v_lb : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_ysr <= f_ystep(s_tid);
            s_sxr <= f_sxh(s_tid);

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
            elsif s_zc /= 16383 then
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

            -- per-field latches (switch N = registers_in(6)(N - 7))
            if s_zgo = '1' then
                if s_wmax > 64 then s_w <= s_wmax; end if;
                s_wmax <= (others => '0');
                s_glide  <= registers_in(6)(0);
                s_filled <= registers_in(6)(1);
                s_ink    <= registers_in(6)(2);
                s_fine   <= registers_in(6)(3);
                s_osc    <= registers_in(6)(4);
                s_ys <= s_ysr; s_sx <= s_sxr;
                case to_integer(s_sxr) is
                    when 4      => s_oxs <= to_unsigned(204, 9);
                    when 3      => s_oxs <= to_unsigned(153, 9);
                    when others => s_oxs <= to_unsigned(102, 9);
                end case;
                -- children: five equal zones; a new zone is taken 8 counts inside it (the two ends always)
                v_k := unsigned(registers_in(3));
                v_z := resize(shift_right(resize(v_k, 13) * 5, 10), 13);
                v_lb := resize(shift_right(resize(v_z(2 downto 0), 11) * 1024 + 4, 0), 11);
                if s_kval = '0' or v_k < 8 or v_k > 1015 then
                    s_kz <= v_z(2 downto 0); s_kval <= '1';
                elsif v_z(2 downto 0) /= s_kz then
                    -- zone z spans [ceil(1024 z / 5), ceil(1024 (z + 1) / 5)); 8-count margins
                    case to_integer(v_z(2 downto 0)) is
                        when 0 => if v_k <= 197 then s_kz <= "000"; end if;
                        when 1 => if v_k >= 213 and v_k <= 401 then s_kz <= "001"; end if;
                        when 2 => if v_k >= 418 and v_k <= 606 then s_kz <= "010"; end if;
                        when 3 => if v_k >= 623 and v_k <= 811 then s_kz <= "011"; end if;
                        when others => if v_k >= 827 then s_kz <= "100"; end if;
                    end case;
                end if;
            end if;
            g_wm1 <= s_w - 1;
            s_oys <= resize(shift_right(resize(s_ys, 19) * resize(s_sx, 3) * to_unsigned(121, 7), 9), 10);

            -- glides: 1/16 of the gap per field (at least 1 count), +-1-count hold; Glide off = straight
            if s_zgo = '1' then
                z_gc <= (others => '0'); z_gp <= "00"; z_grun <= '1';
            elsif z_grun = '1' then
                case z_gp is
                    when "00" =>
                        z_gm <= s_g(to_integer(z_gc));
                        case to_integer(z_gc) is
                            when 0      => z_gr <= unsigned(registers_in(0));
                            when 1      => z_gr <= unsigned(registers_in(1));
                            when 2      => z_gr <= unsigned(registers_in(2));
                            when 3      => z_gr <= unsigned(registers_in(5));
                            when others => z_gr <= unsigned(registers_in(7));
                        end case;
                        z_gp <= "01";
                    when "01" =>
                        z_gd <= signed(resize(z_gr & "000", 15)) - signed(resize(z_gm, 15));
                        z_gp <= "10";
                    when "10" =>
                        if z_gd <= 8 and z_gd >= -8 then
                            z_gd <= (others => '0');
                        elsif s_glide = '1' then
                            if z_gd > 128 or z_gd < -128 then z_gd <= shift_right(z_gd, 4);
                            elsif z_gd > 0 then z_gd <= to_signed(8, 15);
                            else z_gd <= to_signed(-8, 15); end if;
                        end if;
                        z_gp <= "11";
                    when others =>
                        s_g(to_integer(z_gc)) <= unsigned(signed(z_gm) + z_gd(12 downto 0));
                        z_gp <= "00";
                        if z_gc = 4 then z_grun <= '0'; end if;
                        z_gc <= z_gc + 1;
                end case;
            end if;

            -- sync delay and generated-avid shift registers (field_n is tied high by the core)
            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_gav_sr(i) <= s_gav_sr(i - 1);
            end loop;
            s_field_q <= data_in.field_n;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- [A] Generated avid (parity-locked start 3/4 clocks after the source's avid rise)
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
    -- [C] shared multiplier: m_a x m_b, three 21 x 7 partial products, then their sum (3 clocks)
    ---------------------------------------------------------------------------
    p_mul : process(clk)
    begin
        if rising_edge(clk) then
            if fe_on = '1' then m_a <= fa; m_b <= fb; else m_a <= ca; m_b <= cb; end if;
            m_p0 <= resize(m_a * signed('0' & m_b(6 downto 0)), 29);
            m_p1 <= resize(m_a * signed('0' & m_b(13 downto 7)), 29);
            m_p2 <= resize(m_a * m_b(20 downto 14), 29);
            m_p  <= resize(m_p0, 42) + shift_left(resize(m_p1, 42), 7) + shift_left(resize(m_p2, 42), 14);
        end if;
    end process p_mul;

    ---------------------------------------------------------------------------
    -- [C] square root: X (40 bits) -> sqrt (20 bits): normalise to [2^38, 2^40) by an even shift, ROM value
    -- + slope x 12 fraction bits, shift back.  9 clocks from q_x to q_h.
    ---------------------------------------------------------------------------
    q_x <= fq_x when fe_on = '1' else cq_x;
    p_sqrt : process(clk)
        variable v_e : integer range 0 to 39;
        variable v_s : integer range 0 to 39;
        variable v_n : unsigned(39 downto 0);
        variable v_p : unsigned(23 downto 0);
    begin
        if rising_edge(clk) then
            -- 1: leading one
            q1_x <= q_x;
            v_e := 0;
            for i in 0 to 39 loop
                if q_x(i) = '1' then v_e := i; end if;
            end loop;
            q1_e <= to_unsigned(v_e, 6);
            if q_x = 0 then q1_z <= '1'; else q1_z <= '0'; end if;
            -- 2: even shift
            v_e := to_integer(q1_e);
            if (v_e mod 2) = 0 then v_s := -v_e + 38; else v_s := -v_e + 39; end if;
            q2_n <= shift_left(q1_x, v_s);
            q2_s <= to_unsigned(v_s / 2, 5);
            q2_z <= q1_z;
            -- 3: ROM address
            sq_a <= q2_n(39 downto 32);
            q3_fr <= q2_n(31 downto 20);
            q3_s <= q2_s; q3_z <= q2_z;
            -- 3b: wait for the ROM register (p_rom); 4: ROM word with its fraction
            q3b_fr <= q3_fr; q3b_s <= q3_s; q3b_z <= q3_z;
            q4_fr <= q3b_fr; q4_s <= q3b_s; q4_z <= q3b_z;
            q4_rom <= sq_q;
            -- 5: slope x fraction
            v_p := q4_rom(11 downto 0) * q4_fr;
            q5_i <= v_p;
            q5_v <= q4_rom(31 downto 12);
            q5_s <= q4_s; q5_z <= q4_z;
            -- 6: value + interpolation
            q6_v <= resize(q5_v, 21) + resize(q5_i(23 downto 12), 21);
            q6_s <= q5_s; q6_z <= q5_z;
            -- 7: shift back
            if q6_z = '1' then q_h <= (others => '0');
            else q_h <= resize(shift_right(q6_v, to_integer(q6_s)), 20); end if;
        end if;
    end process p_sqrt;

    ---------------------------------------------------------------------------
    -- [C] serial divider: d_q = d_n / d_d (restoring, 35 iterations)
    ---------------------------------------------------------------------------
    p_div : process(clk)
        variable v_t : unsigned(20 downto 0);
    begin
        if rising_edge(clk) then
            if d_go = '1' then
                d_busy <= '1'; d_i <= (others => '0'); d_r <= (others => '0'); d_q <= d_n;
            elsif d_busy = '1' then
                v_t := d_r(19 downto 0) & d_q(34);
                if v_t >= resize(d_d, 21) then
                    d_r <= v_t - resize(d_d, 21);
                    d_q <= d_q(33 downto 0) & '1';
                else
                    d_r <= v_t;
                    d_q <= d_q(33 downto 0) & '0';
                end if;
                if d_i = 34 then d_busy <= '0'; end if;
                d_i <= d_i + 1;
            end if;
        end if;
    end process p_div;

    ---------------------------------------------------------------------------
    -- [C] PER-FIELD ENGINE.  Zone clocks 0 .. 1023: the histogram banks are cleared (p_line).  From 1032 a
    -- step sequencer, 8 clocks per step: operands at phase 0, product captured at phase 5 (sqrt: 2 steps,
    -- divider: 5 steps, ROM helpers at phases 0 .. 5).  Then the table loop, then the row-0 kick.
    ---------------------------------------------------------------------------
    p_fe : process(clk)
        variable v_a   : unsigned(9 downto 0);
        variable v_s   : signed(11 downto 0);
        variable v_x   : unsigned(13 downto 0);
        variable v_i   : unsigned(8 downto 0);
        variable v_p   : signed(41 downto 0);
        variable v_e   : signed(15 downto 0);
        variable v_u   : unsigned(41 downto 0);
        variable v_t   : signed(16 downto 0);
        variable v_d   : signed(16 downto 0);
        variable v_m   : unsigned(33 downto 0);
        variable v_ph  : unsigned(16 downto 0);
        variable v_sp  : signed(14 downto 0);
        variable v_al  : signed(21 downto 0);
        variable v_kix : integer range 0 to 63;
        variable v_kk  : integer range 0 to 7;
    begin
        if rising_edge(clk) then
            d_go <= '0';
            vt_we <= '0';
            t_kick <= '0';
            -- the engine owns the multiplier from zone clock 1024 until the table is done
            if s_zone = '1' and s_zc = 8 then fe_on <= '1'; f_run <= '1'; f_st <= (others => '0'); f_ph <= (others => '0'); end if;
            if s_zone = '0' then fe_on <= '0'; f_run <= '0'; t_run <= '0'; end if;

            if f_run = '1' then
                f_ph <= f_ph + 1;
                if f_ph = 7 then f_st <= f_st + 1; end if;
            end if;

            -- trig / exp helper (used by ROM steps): at phase 0 the angle (or exponent) is set up; phase 1
            -- reads entry i, phase 2 entry i + 1, phase 4 interpolates, phase 5 the result is in h_v / h_m
            if f_run = '1' then
                case to_integer(f_ph) is
                    when 1 =>
                        v_x := h_ang(13 downto 0);
                        if h_ang(14) = '1' then v_x := to_unsigned(16384, 15)(13 downto 0) - v_x; end if;
                        -- index 256 (an exact quarter) is flagged by v_x = 0 with the odd quadrant
                        h_top <= '0';
                        if h_ang(14) = '1' and h_ang(13 downto 0) = 0 then h_top <= '1'; end if;
                        sn_a <= v_x(13 downto 6); h_fr6 <= v_x(5 downto 0);
                        if v_x(13 downto 6) = 255 then sn_a <= to_unsigned(255, 8); end if;
                        h_q <= unsigned(h_ang(15 downto 14));
                        ex_a <= unsigned(c_e12(11 downto 4)); h_fr4 <= unsigned(c_e12(3 downto 0));
                        h_ei <= c_e12(15 downto 12);
                    when 2 =>
                        if sn_a /= 255 then sn_a <= sn_a + 1; end if;
                        if ex_a /= 255 then ex_a <= ex_a + 1; end if;
                    when 3 =>
                        h_s0 <= sn_q;
                        h_e0 <= resize(ex_q, 17);
                    when 4 =>
                        -- sine: s0 + ((s1 - s0) * fr) >> 6 (s1 = 32767 past the table)
                        if h_top = '1' then
                            v_t := to_signed(32767, 17);
                        else
                            if sn_a = 255 and h_s0 = sn_q then v_d := to_signed(32767, 17) - signed(resize(h_s0, 17));
                            else v_d := signed(resize(sn_q, 17)) - signed(resize(h_s0, 17)); end if;
                            v_t := signed(resize(h_s0, 17)) + resize(shift_right(v_d * signed('0' & h_fr6), 6), 17);
                        end if;
                        if h_q(1) = '1' then h_v <= -v_t; else h_v <= v_t; end if;
                        -- exp: e0 + ((e1 - e0) * fr) >> 4 (e1 = 65536 past the table)
                        if ex_a = 255 and h_e0 = resize(ex_q, 17) then
                            h_m <= h_e0 + resize(shift_right((to_unsigned(65536, 17) - h_e0) * h_fr4, 4), 17);
                        else
                            h_m <= h_e0 + resize(shift_right((resize(ex_q, 17) - h_e0) * h_fr4, 4), 17);
                        end if;
                    when others => null;
                end case;
            end if;

            -- the steps
            if f_run = '1' and f_ph = 0 then
                case to_integer(f_st) is
                    -- knobs for this field
                    when 0 =>
                        f_x  <= s_g(0)(12 downto 3); f_y <= s_g(1)(12 downto 3); f_k3 <= s_g(2)(12 downto 3);
                        f_k6 <= s_g(3)(12 downto 3); f_p <= s_g(4)(12 downto 3);
                        r_k <= s_kz + 2; r_fill <= s_filled; r_ink <= s_ink; r_fine <= s_fine;
                        r_ys <= s_ys; r_w <= s_w;
                        case to_integer(s_sx) is
                            when 4 =>
                                c_invsx <= to_unsigned(2048, 13); c_hc8 <= to_unsigned(69120, 18);
                                c_wc <= to_unsigned(7680, 15); c_hc <= to_unsigned(4320, 15); c_icap <= to_unsigned(26214, 15);
                            when 3 =>
                                c_invsx <= to_unsigned(2731, 13); c_hc8 <= to_unsigned(92160, 18);
                                c_wc <= to_unsigned(10240, 15); c_hc <= to_unsigned(5760, 15); c_icap <= to_unsigned(21845, 15);
                            when others =>
                                c_invsx <= to_unsigned(4096, 13); c_hc8 <= to_unsigned(138240, 18);
                                c_wc <= to_unsigned(15360, 15); c_hc <= to_unsigned(8640, 15); c_icap <= to_unsigned(16384, 15);
                        end case;
                        -- drift: |k5 - 512| past a 24-count deadband -> exponent a * 67 (Q12)
                        v_s := signed(resize(unsigned(registers_in(4)), 12)) - 512;
                        if v_s > 24 then v_a := unsigned(v_s(9 downto 0)) - 24;
                        elsif v_s < -24 then v_a := unsigned(-v_s(9 downto 0)) - 24;
                        else v_a := (others => '0'); end if;
                        fa <= signed(resize(v_a, 21)); fb <= to_signed(67, 21);
                    when 1 =>
                        r_kr <= C_KR(to_integer(r_k)); r_kc0 <= C_KC0(to_integer(r_k)); r_krho <= C_KRHO(to_integer(r_k));
                        r_kcen <= C_KCEN(to_integer(r_k)); r_kl2 <= C_KL2(to_integer(r_k));
                        -- spin: (|p - 512| - 8) * c_k >> 6
                        v_s := signed(resize(f_p, 12)) - 512;
                        if v_s > 8 then fa <= resize(v_s - 8, 21);
                        elsif v_s < -8 then fa <= resize(-v_s - 8, 21);
                        else fa <= (others => '0'); end if;
                        case to_integer(r_k) is
                            when 2 => fb <= to_signed(1040, 21);
                            when 3 => fb <= to_signed(693, 21);
                            when 4 => fb <= to_signed(520, 21);
                            when 5 => fb <= to_signed(416, 21);
                            when others => fb <= to_signed(347, 21);
                        end case;
                    when 2 => h_ang <= unsigned(c_tw) + 16384;                     -- cos(tw)
                    when 3 => h_ang <= unsigned(c_tw);                             -- sin(tw)
                    when 4 => fa <= signed(resize(r_kr, 21)); fb <= resize(c_ct, 21);
                    when 5 => fa <= signed(resize(r_kr, 21)); fb <= resize(c_st, 21);
                    when 6 => fa <= c_ax; fb <= c_ax;
                    when 7 => fa <= c_ay; fb <= c_ay;
                    when 8 =>                                                     -- inv = 2^34 / n2
                        d_n <= shift_left(to_unsigned(1, 35), 34); d_d <= c_n2; d_go <= '1';
                        fa <= signed(resize(r_kc0, 21)); fb <= c_ax;
                    when 9 => fa <= signed(resize(r_kc0, 21)); fb <= c_ay;
                    when 10 => fa <= signed(resize(f_x, 21)) - 512; fb <= to_signed(600, 21);
                    when 11 => fa <= signed(resize(f_y, 21)) - 512; fb <= to_signed(340, 21);
                    when 12 => fa <= signed(resize(c_aa, 21)); fb <= signed(resize(c_aa, 21));
                    when 13 => fa <= signed(resize(c_bb, 21)); fb <= signed(resize(c_bb, 21));
                    -- 14: dmax = sqrt(a^2 + b^2) (issued at 13's capture), 15 waits
                    when 16 => fa <= signed(resize(c_tx, 21)); fb <= signed(resize(c_inv, 21));
                    when 17 => fa <= signed(resize(c_ty, 21)); fb <= signed(resize(c_inv, 21));
                    -- 18: sq = sqrt(inv << 17), 19 waits
                    when 20 => fa <= signed(resize(r_kc0, 21)); fb <= signed(resize(q_h, 21));
                    when 21 =>                                                    -- g = 2^29 / (1 - |p*|)
                        d_n <= shift_left(to_unsigned(1, 35), 29); d_d <= to_unsigned(131072, 20) - resize(c_apm, 20); d_go <= '1';
                        fa <= signed(resize(f_k3, 21)); fb <= to_signed(5407, 21);          -- scale exponent
                    when 22 => c_e12 <= signed(resize(shift_right(unsigned(m_p(23 downto 0)), 10), 16));  -- (from 21)
                    when 23 => fa <= signed(resize(f_k6, 21)); fb <= signed(resize(f_k6, 21)) + 1023; -- camera gain
                    when 24 => fa <= shift_left(resize(c_xv, 21), 4); fb <= signed(resize(c_invsx, 21));          -- Pz
                    when 25 => fa <= shift_left(resize(c_yv, 21), 4); fb <= signed(resize(c_invsx, 21));
                    when 27 => fa <= signed(resize(c_dmax, 21)); fb <= signed(resize(c_g, 21));     -- R0
                    when 28 => fa <= signed(resize(c_r0, 21)); fb <= signed(resize(c_sc, 21));
                    when 29 => fa <= signed(resize(c_r0, 21)); fb <= signed(resize(c_invsx, 21));
                    when 30 =>                                                    -- zoom exponent
                        fa <= signed(resize(s_phi, 21)); fb <= signed(resize(r_kl2, 21));
                    when 31 =>                                                    -- angle term 2 tw phi
                        fa <= resize(c_tw, 21); fb <= signed(resize(s_phi, 21));
                    -- path disc n (n = 2, then 1, then 0): steps 32 .. 41
                    when 32 =>                                                    -- exponent and angle
                        v_e := c_e12;
                        if c_n = 2 then v_e := v_e - signed(resize(r_kl2, 16));
                        elsif c_n = 1 then v_e := v_e - signed(resize(shift_right(r_kl2, 1), 16)); end if;
                        c_e12 <= v_e;
                        h_ang <= c_th + shift_left(resize(c_n, 16), 15) + unsigned(resize(c_tw * signed('0' & c_n), 16)) + 16384;
                    when 33 => fa <= signed(resize(c_r0x, 21)); fb <= signed(resize(h_m, 21));      -- |E_n|
                    when 34 => fa <= signed(resize(c_mag, 21)); fb <= resize(h_v, 21);              -- E_n x
                    when 35 => h_ang <= h_ang - 16384;                                               -- sin
                    when 36 => fa <= signed(resize(c_mag, 21)); fb <= resize(h_v, 21);              -- E_n y
                    when 37 => fa <= c_ex; fb <= c_px;
                    when 38 => fa <= c_ey; fb <= c_py;
                    when 39 => fa <= c_ex; fb <= c_py;
                    when 40 => fa <= c_ey; fb <= c_px;
                    when 41 => fa <= signed(resize(c_ux, 21)); fb <= signed(resize(c_ux, 21));
                    when 42 => fa <= signed(resize(c_uy, 21)); fb <= signed(resize(c_uy, 21));
                    when 43 => fa <= signed(resize(c_mag(19 downto 4), 21)); fb <= signed(resize(c_mag(19 downto 4), 21));
                    when others => null;
                end case;
            end if;

            -- captures (phase 5; ROM helper results are ready at phase 5 of their own step)
            if f_run = '1' and f_ph = 5 then
                v_p := m_p;
                case to_integer(f_st) is
                    when 0 =>
                        -- target speed 2^(4 + a * 67 / 4096) / 2^16 period per field (exp2 at step 1)
                        c_e12 <= signed(resize(unsigned(v_p(15 downto 0)), 16));
                    when 1 =>
                        v_s := signed(resize(f_p, 12)) - 512;
                        if v_s > 8 then c_tw <= resize(shift_right(v_p, 6), 16);
                        elsif v_s < -8 then c_tw <= -resize(shift_right(v_p, 6), 16);
                        else c_tw <= (others => '0'); end if;
                    when 2 =>
                        c_ct <= h_v;
                        -- drift speed from step 1's exp: m = 2^frac (Q15) << int, >> 11
                        v_m := shift_left(resize(h_m, 34), to_integer(unsigned(h_ei(2 downto 0))));
                        v_sp := signed(resize(shift_right(v_m, 11), 15));
                        if unsigned(registers_in(4)) >= 488 and unsigned(registers_in(4)) <= 536 then v_sp := (others => '0'); end if;
                        if registers_in(4)(9) = '0' then v_sp := -v_sp; end if;
                        s_tspd <= v_sp(13 downto 0);
                    when 3 => c_st <= h_v;
                    when 4 => c_mx <= -resize(shift_right(v_p, 15), 21);
                    when 5 =>
                        c_my <= -resize(shift_right(v_p, 15), 21);
                        c_ax <= to_signed(131072, 21) - c_mx;
                        c_ay <= resize(shift_right(v_p, 15), 21);
                    when 6 => c_t3 <= v_p;
                    when 7 => c_n2 <= resize(unsigned(shift_right(c_t3 + v_p, 17)), 20);
                    when 8 => c_tx <= resize(shift_right(v_p, 17), 21);
                    when 9 => c_ty <= resize(shift_right(v_p, 17), 21);
                    when 10 => c_xv <= resize(shift_right(v_p, 9), 11);
                               c_aa <= to_unsigned(960, 12) + resize(f_abs21(resize(shift_right(v_p, 9), 21)), 12);
                    when 11 => c_yv <= resize(shift_right(v_p, 9), 11);
                               c_bb <= to_unsigned(540, 12) + resize(f_abs21(resize(shift_right(v_p, 9), 21)), 12);
                    when 12 => c_t3 <= v_p;
                    when 13 =>
                        c_inv <= resize(d_q, 20);                                -- divider done (from step 8)
                        fq_x <= resize(unsigned(c_t3 + v_p), 40);                -- sqrt(a^2 + b^2)
                    when 15 =>
                        c_dmax <= resize(q_h, 12);
                        fq_x <= shift_left(resize(c_inv, 40), 17);               -- sqrt(inv << 17)
                    when 16 => c_px <= resize(shift_right(v_p, 17), 21);
                    when 17 => c_py <= -resize(shift_right(v_p, 17), 21);
                    when 20 => c_apm <= resize(unsigned(shift_right(v_p, 17)), 18);
                    when 21 => null;                                             -- (scale exponent read at 22)
                    when 23 =>
                        c_gc <= resize(unsigned(shift_right(v_p, 12)), 11);
                    when 24 => c_pzx <= resize(shift_right(v_p, 12), 21);
                    when 25 => c_pzy <= resize(shift_right(v_p, 12), 21);
                    when 26 =>
                        c_g <= resize(d_q, 16);                                  -- divider done (from step 21)
                        c_sc <= shift_left(h_m, to_integer(unsigned(h_ei(1 downto 0))));   -- 2^(scale exponent)
                    when 27 => c_r0 <= resize(unsigned(shift_right(v_p, 8)), 20);
                    when 28 =>
                        v_u := unsigned(shift_right(v_p, 15));
                        c_r0 <= resize(v_u, 20) + resize(shift_right(v_u, 5), 20);
                    when 29 => c_r0x <= resize(unsigned(shift_right(v_p, 12)), 20);
                    when 30 => c_e12 <= resize(shift_right(v_p, 16), 16);
                               c_n <= "10";
                    when 31 => c_th <= to_unsigned(49152, 16) - unsigned(resize(shift_right(v_p, 15), 16));
                    when 33 =>
                        v_u := unsigned(v_p);
                        -- |E_n| = (R0x * 2^frac) >> (15 - int); int in -4 .. 3
                        if h_ei(3) = '1' then
                            v_u := shift_right(v_u, 15 + to_integer(-h_ei));
                        else
                            v_u := shift_right(v_u, 15 - to_integer(h_ei));
                        end if;
                        if v_u > 1048575 then c_mag <= (others => '1'); else c_mag <= resize(v_u, 20); end if;
                    when 34 => c_ex <= resize(shift_right(v_p, 15), 21);
                    when 36 => c_ey <= resize(shift_right(v_p, 15), 21);
                    when 37 => c_t3 <= v_p;
                    when 38 => c_sx <= c_pzx - resize(shift_right(c_t3 - v_p, 17), 21);
                    when 39 => c_t3 <= v_p;
                    when 40 =>
                        c_sy <= c_pzy - resize(shift_right(c_t3 + v_p, 17), 21);
                    when 41 => c_t3 <= v_p;
                    when 42 => c_d2 <= unsigned(c_t3 + v_p);
                    when others => null;
                end case;
            end if;

            -- steps around the path tests (ux, uy need c_sx / c_sy one step before step 41)
            if f_run = '1' and f_ph = 7 and f_st = 40 then
                c_ux <= resize(shift_right(f_abs21(c_sx) + resize(c_wc, 21), 4), 17);
            end if;
            if f_run = '1' and f_ph = 6 and f_st = 40 then
                null;
            end if;
            if f_run = '1' and f_ph = 7 and f_st = 41 then
                c_uy <= resize(shift_right(f_abs21(c_sy) + resize(c_hc, 21), 4), 17);
            end if;
            -- step 43: does path disc n cover the canvas?  if so (or n = 0) it is the seed
            if f_run = '1' and f_ph = 6 and f_st = 43 then
                if c_d2 < unsigned(m_p) or c_n = 0 then
                    c_seed <= c_n;
                    r_sx <= c_sx; r_sy <= c_sy; r_s <= c_n;
                    t_ex <= c_ex; t_ey <= c_ey; t_r <= c_mag;
                    f_run <= '0'; t_run <= '1'; t_lv <= (others => '0'); t_sl <= (others => '0'); t_c <= (others => '0'); t_ph <= "00";
                else
                    -- next path disc: back to step 32 with the exponent restored
                    c_n <= c_n - 1;
                    f_st <= to_unsigned(31, 7); f_ph <= (others => '1');
                    if c_n = 2 then c_e12 <= c_e12 + signed(resize(r_kl2, 16));
                    else c_e12 <= c_e12 + signed(resize(shift_right(r_kl2, 1), 16)); end if;
                end if;
            end if;
            -- step 22: the scale exponent's exp2 (ROM helper uses c_e12 at phase 1 of step 22)
            -- step 0..1: drift exponent; s_phi / s_toff / s_spd once per field (step 3)
            if f_run = '1' and f_ph = 6 and f_st = 3 then
                if s_glide = '1' then
                    v_sp := resize(s_tspd, 15) - resize(s_spd, 15);
                    if v_sp > 8 or v_sp < -8 then s_spd <= s_spd + resize(shift_right(v_sp, 3), 14);
                    else s_spd <= s_tspd; end if;
                else
                    s_spd <= s_tspd;
                end if;
            end if;
            if f_run = '1' and f_ph = 6 and f_st = 4 then
                v_ph := resize(s_phi, 17) + unsigned(resize(s_spd, 17));
                s_phi <= v_ph(15 downto 0);
                if s_spd(13) = '0' and v_ph(16) = '1' then
                    if s_toff >= 4 then s_toff <= s_toff - 4; else s_toff <= s_toff + 2; end if;
                elsif s_spd(13) = '1' and v_ph(16) = '0' then
                    if s_toff < 2 then s_toff <= s_toff + 4; else s_toff <= s_toff - 2; end if;
                end if;
            end if;
            if f_run = '1' and f_ph = 6 and f_st = 5 then
                r_toff <= s_toff;
                r_ys3 <= resize(r_ys, 12) + shift_left(resize(r_ys, 12), 1);
                r_ys5 <= resize(r_ys, 12) + shift_left(resize(r_ys, 12), 2);
                r_ys7 <= shift_left(resize(r_ys, 12), 3) - resize(r_ys, 12);
                r_hrow <= r_ys(9 downto 5);
                r_h4 <= resize(r_ys(9 downto 5), 11) sll 2;
                r_h12 <= resize(shift_left(resize(r_ys(9 downto 5), 11), 4) - shift_left(resize(r_ys(9 downto 5), 11), 2), 11);
                r_h48 <= resize(shift_left(resize(r_ys(9 downto 5), 11), 6) - shift_left(resize(r_ys(9 downto 5), 11), 4), 11);
                r_whalf <= signed(resize(shift_left(resize(r_w, 16), 3), 16));
                r_y0 <= -signed(resize(c_hc8, 20)) + signed(resize(shift_right(r_ys, 1), 20));
            end if;
            if f_run = '1' and f_ph = 6 and f_st = 24 then
                if s_osc = '1' then r_gc <= shift_left(c_gc, 1); else r_gc <= c_gc; end if;
                r_mean <= s_mean(28 downto 17);
            end if;
            -- step 0 helper: the drift exponent goes through the exp ROM in step 1 (c_e12 set at step 0's capture)
            -- step 22's exponent: c_e12 (scale) read by the helper at phase 1 of step 22 -> h_m at 26 (held)

            -------------------------------------------------------------------
            -- table loop: for each level t: children slots 0 .. k-1, rims 8 .. 7+k, centre 14 (radii and
            -- fade weights in each word), then E <- E m, R <- R r.  A complex multiply is 4 products
            -- issued on consecutive clocks (t_c 0 .. 3), captured at 3 .. 6, written at 8.
            -------------------------------------------------------------------
            if t_run = '1' then
                v_kk := to_integer(r_k);
                v_kix := (v_kk - 2) * 8 + to_integer(t_sl(2 downto 0));
                if t_sl < 8 then
                    t_kx <= resize(C_CHX(v_kix), 21); t_ky <= resize(C_CHY(v_kix), 21);
                else
                    t_kx <= resize(C_RMX(v_kix), 21); t_ky <= resize(C_RMY(v_kix), 21);
                end if;
                t_c <= t_c + 1;
                case t_ph is
                    when "00" =>
                        -- scalars: Rch = R r, Rrim = R rho, Rcen = R cen, Rnx = Rch r, then the four alphas
                        -- (operands at t_c, product readable at t_c + 4)
                        case to_integer(t_c) is
                            when 0 => fa <= signed(resize(t_r, 21)); fb <= signed(resize(r_kr, 21));
                            when 1 => fa <= signed(resize(t_r, 21)); fb <= signed(resize(r_krho, 21));
                            when 2 => fa <= signed(resize(t_r, 21)); fb <= signed(resize(r_kcen, 21));
                            when 4 => t_rch <= f_sat19(m_p);
                            when 5 => t_rrim <= f_sat19(m_p);
                                      fa <= signed(resize(t_rch, 21)); fb <= signed(resize(r_kr, 21));
                            when 6 => t_rcen <= f_sat19(m_p);
                                      fa <= signed(resize(t_rch, 21)); fb <= signed(resize(c_icap, 21));
                            when 7 => fa <= signed(resize(t_rrim, 21)); fb <= signed(resize(c_icap, 21));
                            when 8 => fa <= signed(resize(t_rcen, 21)); fb <= signed(resize(c_icap, 21));
                            when 9 => t_rnx <= f_sat19(m_p);
                            when 10 => fa <= signed(resize(t_rnx, 21)); fb <= signed(resize(c_icap, 21));
                                       t_ach <= f_alpha(m_p);
                            when 11 => t_arim <= f_alpha(m_p);
                            when 12 => t_acen <= f_alpha(m_p);
                            when 14 => t_anx <= f_alpha(m_p);
                            when 15 =>
                                if t_anx /= 0 and t_lv /= 13 then r_push(to_integer(t_lv)) <= '1';
                                else r_push(to_integer(t_lv)) <= '0'; end if;
                                t_ph <= "01"; t_sl <= (others => '0'); t_c <= (others => '0');
                            when others => null;
                        end case;
                    when "01" =>
                        if t_sl = 14 then
                            -- centre leaf: offset 0, radius Rcen
                            vt_we <= '1'; vt_wa <= t_lv & t_sl;
                            vt_wd <= (others => '0');
                            vt_wd(23 downto 5) <= std_logic_vector(t_rcen(18 downto 0)); vt_wd(4 downto 0) <= std_logic_vector(t_acen);
                            t_ph <= "10"; t_c <= (others => '0');
                        else
                            -- slot offset = E x constant (constant loaded at t_c 0, operands at 1 .. 4)
                            case to_integer(t_c) is
                                when 1 => fa <= t_ex; fb <= t_kx;
                                when 2 => fa <= t_ey; fb <= t_ky;
                                when 3 => fa <= t_ex; fb <= t_ky;
                                when 4 => fa <= t_ey; fb <= t_kx;
                                when 5 => t_p1 <= m_p;
                                when 6 => t_p2 <= m_p;
                                when 7 => t_p3 <= m_p;
                                when 8 =>
                                    vt_we <= '1';
                                    vt_wa <= t_lv & t_sl;
                                    v_p := shift_right(t_p1 - t_p2, 17);
                                    vt_wd(63 downto 44) <= std_logic_vector(v_p(19 downto 0));
                                    v_p := shift_right(t_p3 + m_p, 17);
                                    vt_wd(43 downto 24) <= std_logic_vector(v_p(19 downto 0));
                                    if t_sl < 8 then
                                        vt_wd(23 downto 5) <= std_logic_vector(t_rch(18 downto 0)); vt_wd(4 downto 0) <= std_logic_vector(t_ach);
                                    else
                                        vt_wd(23 downto 5) <= std_logic_vector(t_rrim(18 downto 0)); vt_wd(4 downto 0) <= std_logic_vector(t_arim);
                                    end if;
                                    t_c <= (others => '0');
                                    if t_sl < 8 then
                                        if to_integer(t_sl) = v_kk - 1 then t_sl <= to_unsigned(8, 4); else t_sl <= t_sl + 1; end if;
                                    else
                                        if to_integer(t_sl) = v_kk + 7 then t_sl <= to_unsigned(14, 4); else t_sl <= t_sl + 1; end if;
                                    end if;
                                when others => null;
                            end case;
                        end if;
                    when others =>
                        -- E <- E m, R <- Rch, next level
                        case to_integer(t_c) is
                            when 1 => fa <= t_ex; fb <= c_mx;
                            when 2 => fa <= t_ey; fb <= c_my;
                            when 3 => fa <= t_ex; fb <= c_my;
                            when 4 => fa <= t_ey; fb <= c_mx;
                            when 5 => t_p1 <= m_p;
                            when 6 => t_p2 <= m_p;
                            when 7 => t_p3 <= m_p;
                            when 8 =>
                                t_ex <= resize(shift_right(t_p1 - t_p2, 17), 21);
                                t_ey <= resize(shift_right(t_p3 + m_p, 17), 21);
                                t_r <= t_rch;
                                t_c <= (others => '0'); t_ph <= "00";
                                if t_lv = 13 then
                                    t_run <= '0'; fe_on <= '0'; t_kick <= '1';
                                    -- synthesis translate_off
                                    report "FE s=" & integer'image(to_integer(r_s)) & " sx=" & integer'image(to_integer(r_sx)) &
                                        " sy=" & integer'image(to_integer(r_sy)) & " mag=" & integer'image(to_integer(c_mag)) &
                                        " r0x=" & integer'image(to_integer(c_r0x)) & " r0=" & integer'image(to_integer(c_r0)) &
                                        " g=" & integer'image(to_integer(c_g)) & " dmax=" & integer'image(to_integer(c_dmax)) &
                                        " inv=" & integer'image(to_integer(c_inv)) & " apm=" & integer'image(to_integer(c_apm)) &
                                        " sc=" & integer'image(to_integer(c_sc)) & " tw=" & integer'image(to_integer(c_tw)) &
                                        " mx=" & integer'image(to_integer(c_mx)) & " my=" & integer'image(to_integer(c_my)) &
                                        " px=" & integer'image(to_integer(c_px)) & " py=" & integer'image(to_integer(c_py)) &
                                        " ex=" & integer'image(to_integer(c_ex)) & " ey=" & integer'image(to_integer(c_ey)) &
                                        " phi=" & integer'image(to_integer(s_phi)) & " k=" & integer'image(to_integer(r_k));
                                    -- synthesis translate_on
                                end if;
                                t_lv <= t_lv + 1;
                            when others => null;
                        end case;
                end case;
            end if
;
        end if;
    end process p_fe;

    ---------------------------------------------------------------------------
    -- [D] LINE ENGINE.  At each g_start the display bank flips and the walk for the next row starts in the
    -- other bank (the zone builds row 0).  Candidates: c1 V-table read issued, c2 RAM register, c3 fabric
    -- copy, c4 child centre, c5 culls -> queue push / chord FIFO.
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_cu  : unsigned(20 downto 0);
        variable v_ady : unsigned(20 downto 0);
        variable v_go  : std_logic;
        variable v_n   : unsigned(3 downto 0);
        variable v_wr  : std_logic;
        variable v_rd  : std_logic;
        variable v_lim : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            qu_we <= '0';
            b_kick <= '0';
            -- kicks: row 0 from the engine, then every g_start
            if t_kick = '1' then
                b_kick <= '1'; e_y <= r_y0; s_par <= '0';
            elsif g_start = '1' then
                b_kick <= '1'; e_y <= e_y + signed(resize(r_ys, 20)); s_par <= not s_par;
                -- synthesis translate_off
                if b_head < b_tail or p_cv = '1' or p_nv = '1' or ff_n /= 0 or j_v = '1' or k_v = '1' or b_infl /= 0 then
                    report "OVERRUN at row y=" & integer'image(to_integer(e_y)) severity note;
                end if;
                -- synthesis translate_on
            end if;
            if s_zone = '1' and s_zc < 16 then s_par <= '0'; end if;

            if b_kick = '1' then
                -- seed into the queue (level code 15 = "-1": its children use table level 0)
                b_run <= '1';
                b_bank <= not s_par;
                b_yc <= shift_right(e_y, 4);
                qu_we <= '1'; qu_wa <= (others => '0');
                qu_wd <= std_logic_vector(r_sx) & std_logic_vector(r_sy) & "1111" & "00";
                b_head <= (others => '0'); b_tail <= to_unsigned(1, 9);
                p_req <= (others => '0'); p_nv <= '0'; p_cv <= '0'; p_sl <= (others => '0');
                cp <= (others => C_CAND0); c4_v <= '0'; c5_v <= '0'; c6_any <= '0';
            end if;

            -- parent fetch: keep the next-parent buffer full
            p_req <= p_req(1 downto 0) & '0';
            v_rd := '0';
            if b_run = '1' and b_kick = '0' and p_nv = '0' and p_req = "000" and b_head < b_tail then
                qu_ra <= b_head(7 downto 0); b_head <= b_head + 1; p_req(0) <= '1'; v_rd := '1';
            end if;
            qu_f <= qu_q;
            if p_req(2) = '1' then
                p_nv <= '1';
                p_nx <= signed(qu_f(47 downto 27)); p_ny <= signed(qu_f(26 downto 6)); p_nt <= unsigned(qu_f(5 downto 2)) + 1;
            end if;

            -- candidate issue: one V-table read per clock while the FIFO has room (credits)
            v_go := '0';
            cp(1) <= C_CAND0;
            if r_fill = '1' then v_lim := to_unsigned(14, 4); else v_lim := resize(r_k - 1, 4); end if;
            if b_run = '1' and b_kick = '0' then
                if p_cv = '0' and p_nv = '1' then
                    p_cv <= '1'; p_cx <= p_nx; p_cy <= p_ny; p_ct <= p_nt; p_nv <= '0'; p_sl <= (others => '0');
                elsif p_cv = '1' and (resize(ff_n, 5) + resize(b_infl, 5)) < 7 then
                    vt_ra <= p_ct & p_sl;
                    cp(1).v <= '1'; cp(1).t <= p_ct; cp(1).px <= p_cx; cp(1).py <= p_cy;
                    if p_sl < 8 then cp(1).child <= '1'; else cp(1).child <= '0'; end if;
                    v_go := '1';
                    -- next slot (children 0 .. k-1, then rims 8 .. 7+k and the centre 14 when Filled)
                    if p_sl = v_lim then
                        p_cv <= '0';
                    elsif p_sl < 8 and to_integer(p_sl) = to_integer(r_k) - 1 then
                        p_sl <= to_unsigned(8, 4);
                    elsif p_sl >= 8 and to_integer(p_sl) = to_integer(r_k) + 7 then
                        p_sl <= to_unsigned(14, 4);
                    else
                        p_sl <= p_sl + 1;
                    end if;
                end if;
            end if;
            cp(2) <= cp(1); cp(3) <= cp(2);
            vt_f <= vt_q;
            -- c4: child centre and cull radius
            c4_v <= cp(3).v; c4_ch <= cp(3).child; c4_t <= cp(3).t;
            c4_x <= cp(3).px + resize(signed(vt_f(63 downto 44)), 21);
            c4_y <= cp(3).py + resize(signed(vt_f(43 downto 24)), 21);
            c4_r <= unsigned(vt_f(23 downto 5)); c4_a <= unsigned(vt_f(4 downto 0));
            c4_cu <= resize(unsigned(vt_f(23 downto 5)), 21) + resize(r_hrow, 21) + 16;
            -- c5: dy, horizontal cull
            c5_v <= c4_v; c5_ch <= c4_ch; c5_t <= c4_t; c5_x <= c4_x; c5_y <= c4_y; c5_r <= c4_r; c5_a <= c4_a; c5_cu <= c4_cu;
            c5_dy <= resize(b_yc, 21) - c4_y;
            if (c4_x + signed(c4_cu) + resize(r_whalf, 21)) > 0 and (c4_x - signed(c4_cu) - resize(r_whalf, 21)) < 0 then
                c5_xin <= '1';
            else
                c5_xin <= '0';
            end if;
            -- c6: |dy|
            c6_v <= c5_v and c5_xin and not b_kick; c6_ch <= c5_ch; c6_t <= c5_t; c6_x <= c5_x; c6_y <= c5_y;
            c6_dy <= c5_dy; c6_r <= c5_r; c6_a <= c5_a; c6_cu <= c5_cu;
            c6_ady <= f_abs21(c5_dy);
            c6_any <= c5_v;
            -- c7 (combinational on c6): vertical cull, push and FIFO write
            v_wr := '0';
            if c6_v = '1' and c6_ady < c6_cu and b_run = '1' and b_kick = '0' then
                if c6_ch = '1' and r_push(to_integer(c6_t)) = '1' and b_tail < 256 then
                    qu_we <= '1'; qu_wa <= b_tail(7 downto 0);
                    qu_wd <= std_logic_vector(c6_x) & std_logic_vector(c6_y) & std_logic_vector(c6_t) & "00";
                    b_tail <= b_tail + 1;
                end if;
                if c6_a /= 0 then v_wr := '1'; end if;
            end if;
            if v_wr = '1' then
                ff_m(to_integer(ff_wp)) <= std_logic_vector(c6_x) & std_logic_vector(c6_dy) & std_logic_vector(c6_r) & std_logic_vector(c6_a);
                ff_wp <= ff_wp + 1;
            end if;
            -- in-flight candidates (issued, not yet past c6)
            v_n := resize(b_infl, 4);
            if v_go = '1' then v_n := v_n + 1; end if;
            if c6_any = '1' and b_kick = '0' then v_n := v_n - 1; end if;
            if b_kick = '1' then v_n := (others => '0'); end if;
            b_infl <= v_n(2 downto 0);
            if k_pop = '1' then ff_rp <= ff_rp + 1; end if;
            if b_kick = '1' then
                ff_wp <= (others => '0'); ff_rp <= (others => '0'); ff_n <= (others => '0');
            elsif v_wr = '1' and k_pop = '0' then
                ff_n <= ff_n + 1;
            elsif v_wr = '0' and k_pop = '1' then
                ff_n <= ff_n - 1;
            end if;
            -- a kick flushes the candidate pipe (only matters after an overrun)
            if b_kick = '1' then
                cp(2) <= C_CAND0; cp(3) <= C_CAND0; c4_v <= '0'; c5_v <= '0'; c6_v <= '0'; c6_any <= '0';
            end if;
        end if;
    end process p_line;

    ---------------------------------------------------------------------------
    -- [D] CHORD UNIT.  A disc from the FIFO is set up (|dy|, slope class, size cap -> 1 / 2 / 4 / 8
    -- sub-lines), then one sub-line every 2 clocks: dy_i = dy + ys (2i + 1 - S) / 2S, and if |dy_i| < R
    -- the product (R - |dy_i|)(R + |dy_i|) on the shared multiplier -> square root -> h -> two edge events
    -- (left +w, right -w) on consecutive clocks.  w_i spreads the fade weight evenly over the sub-lines.
    ---------------------------------------------------------------------------
    p_chord : process(clk)
        variable v_ff  : std_logic_vector(65 downto 0);
        variable v_lg  : unsigned(1 downto 0);
        variable v_cap : unsigned(1 downto 0);
        variable v_mag : unsigned(2 downto 0);
        variable v_o   : unsigned(11 downto 0);
        variable v_off : signed(13 downto 0);
        variable v_w1, v_w0 : unsigned(7 downto 0);
        variable v_a   : unsigned(20 downto 0);
        variable v_x   : signed(21 downto 0);
    begin
        if rising_edge(clk) then
            k_pop <= '0';
            -- stage j: pop and set up
            if b_kick = '1' then
                j_v <= '0'; j_rdy <= '0'; k_v <= '0';
            else
                if j_v = '0' and ff_n /= 0 and k_pop = '0' then
                    v_ff := ff_m(to_integer(ff_rp));
                    j_cx <= signed(v_ff(65 downto 45)); j_dy <= signed(v_ff(44 downto 24));
                    j_r <= unsigned(v_ff(23 downto 5)); j_a <= unsigned(v_ff(4 downto 0));
                    j_v <= '1'; j_rdy <= '0'; k_pop <= '1';
                elsif j_v = '1' and j_rdy = '0' then
                    j_ac <= f_abs21(j_dy);
                    j_t1 <= shift_right(j_r, 1) + shift_right(j_r, 3) + shift_right(j_r, 4) + shift_right(j_r, 6);
                    j_t2 <= j_r - shift_right(j_r, 3) + shift_right(j_r, 6);
                    j_t3 <= j_r - shift_right(j_r, 5);
                    j_rdy <= '1';
                end if;
                -- class: slope (pole row -> 8), capped by the disc size in rows
                if j_ac + resize(r_hrow, 21) >= resize(j_r, 21) or j_ac >= resize(j_t3, 21) then v_lg := "11";
                elsif j_ac >= resize(j_t2, 21) then v_lg := "10";
                elsif j_ac >= resize(j_t1, 21) then v_lg := "01";
                else v_lg := "00"; end if;
                if resize(j_r, 21) < resize(r_h4, 21) then v_cap := "00";
                elsif resize(j_r, 21) < resize(r_h12, 21) then v_cap := "01";
                elsif resize(j_r, 21) < resize(r_h48, 21) then v_cap := "10";
                else v_cap := "11"; end if;
                if v_cap < v_lg then v_lg := v_cap; end if;
            end if;

            -- issue: k_ph 0 = compute the sub-line, 1 = advance
            i1_v <= '0';
            if k_v = '1' and b_kick = '0' then
                k_ph <= not k_ph;
                if k_ph = '0' then
                    -- n = 2 i + 1 - S: its magnitude and sign by (S, i)
                    v_mag := f_nmag(k_lg, k_i);
                    case to_integer(v_mag) is
                        when 0      => v_o := (others => '0');
                        when 1      => v_o := resize(r_ys, 12);
                        when 3      => v_o := r_ys3;
                        when 5      => v_o := r_ys5;
                        when others => v_o := r_ys7;
                    end case;
                    if f_nneg(k_lg, k_i) = '1' then v_off := -signed(resize(v_o, 14)); else v_off := signed(resize(v_o, 14)); end if;
                    v_off := shift_right(v_off, to_integer(k_lg) + 5);
                    i1_v <= '1';
                    i1_dy <= k_dy + resize(v_off, 21);
                    i1_r <= k_r; i1_cx <= k_cx;
                    v_w1 := resize(shift_right(resize(k_a, 8) * resize(resize(k_i, 4) + 1, 4), to_integer(k_lg)), 8);
                    v_w0 := resize(shift_right(resize(k_a, 8) * resize(k_i, 4), to_integer(k_lg)), 8);
                    i1_w <= resize(v_w1 - v_w0, 5);
                else
                    k_i <= k_i + 1;
                end if;
            end if;
            if b_kick = '0' then
                -- hand over to the issue stage
                if j_v = '1' and j_rdy = '1' and (k_v = '0' or (k_ph = '1' and k_i = f_last(k_lg))) then
                    k_v <= '1'; k_cx <= j_cx; k_dy <= j_dy; k_r <= j_r; k_a <= j_a; k_lg <= v_lg; k_i <= (others => '0'); k_ph <= '0';
                    j_v <= '0'; j_rdy <= '0';
                elsif k_v = '1' and k_ph = '1' then
                    if k_i = f_last(k_lg) then k_v <= '0'; end if;
                end if;
            end if;
            -- i2: |dy_i| and the test; operands to the multiplier
            v_a := f_abs21(i1_dy);
            i2_v <= '0';
            if i1_v = '1' and v_a < resize(i1_r, 21) and b_kick = '0' then i2_v <= '1'; end if;
            ca <= signed(resize(i1_r, 21) - resize(v_a, 21));
            cb <= signed(resize(i1_r, 21) + resize(v_a, 21));
            tg(0).v <= '0';
            if i1_v = '1' and v_a < resize(i1_r, 21) and b_kick = '0' then tg(0).v <= '1'; end if;
            tg(0).bk <= b_bank; tg(0).cx <= i1_cx; tg(0).w <= i1_w;
            for i in 1 to C_TAGD loop tg(i) <= tg(i - 1); end loop;
            -- product -> square root input
            cq_x <= unsigned(m_p(39 downto 0));
            -- events: left edge now, right edge next clock
            ev_v <= '0';
            if tg(C_TAGD).v = '1' then
                ev_v <= '1'; ev_neg <= '0'; ev_bk <= tg(C_TAGD).bk; ev_w <= tg(C_TAGD).w;
                ev_x <= tg(C_TAGD).cx - signed(resize(q_h, 21));
                ev2_v <= '1'; ev2_bk <= tg(C_TAGD).bk; ev2_w <= tg(C_TAGD).w;
                ev2_x <= tg(C_TAGD).cx + signed(resize(q_h, 21));
            elsif ev2_v = '1' then
                ev_v <= '1'; ev_neg <= '1'; ev_bk <= ev2_bk; ev_w <= ev2_w; ev_x <= ev2_x;
                ev2_v <= '0';
            end if;
            -- e1: pixel and fraction
            e1_v <= '0';
            v_x := resize(ev_x, 22) + resize(r_whalf, 22);
            if ev_v = '1' and ev_bk = b_bank then
                if v_x < 0 then
                    e1_p <= (others => '0'); e1_f <= (others => '0'); e1_v <= '1';
                elsif unsigned(v_x(21 downto 4)) < resize(r_w, 18) then
                    e1_p <= unsigned(v_x(15 downto 4)); e1_f <= unsigned(v_x(3 downto 0)); e1_v <= '1';
                end if;
            end if;
            e1_neg <= ev_neg; e1_w <= ev_w; e1_bk <= ev_bk;
        end if;
    end process p_chord;

    ---------------------------------------------------------------------------
    -- [D] HISTOGRAM.  r0: the event's two words (A at pixel p, B at p + 1) and their lane addresses; r1 RAM
    -- read; r2 fabric copy; r3 sum (forwarded from the last three writes) -> write.  The display reads and
    -- clears its own bank; the zone clears everything.
    ---------------------------------------------------------------------------
    p_hist : process(clk)
        variable v_ab : unsigned(9 downto 0);
        variable v_A, v_B : unsigned(7 downto 0);
        variable v_base : unsigned(7 downto 0);
        variable v_sum : t_s8x2;
        variable v_disp : std_logic;
    begin
        if rising_edge(clk) then
            -- r0
            v_ab := resize(e1_w * (to_unsigned(16, 5) - resize(e1_f, 5)), 10);
            v_A := resize(shift_right(v_ab, 4), 8);
            v_B := resize(e1_w, 8) - v_A;
            if e1_neg = '1' then v_A := (not v_A) + 1; v_B := (not v_B) + 1; end if;
            r0_v <= e1_v; r0_bk <= e1_bk;
            if e1_p(0) = '0' then
                r0_a(0) <= e1_p(10 downto 1); r0_d(0) <= v_A;
                r0_a(1) <= e1_p(10 downto 1); r0_d(1) <= v_B;
            else
                r0_a(1) <= e1_p(10 downto 1); r0_d(1) <= v_A;
                r0_a(0) <= e1_p(10 downto 1) + 1; r0_d(0) <= v_B;
            end if;
            -- r1, r2
            r1_v <= r0_v; r1_bk <= r0_bk; r1_a <= r0_a; r1_d <= r0_d;
            r2_v <= r1_v; r2_bk <= r1_bk; r2_a <= r1_a; r2_d <= r1_d;
            if r1_bk = '0' then r2_q(0) <= hq(0); r2_q(1) <= hq(1);
            else r2_q(0) <= hq(2); r2_q(1) <= hq(3); end if;
            -- r3: sum with forwarding
            for l in 0 to 1 loop
                v_base := r2_q(l);
                if hf_v(4) = '1' and hf_a(4)(l) = r2_a(l) then v_base := hf_d(4)(l); end if;
                if hf_v(3) = '1' and hf_a(3)(l) = r2_a(l) then v_base := hf_d(3)(l); end if;
                if hf_v(2) = '1' and hf_a(2)(l) = r2_a(l) then v_base := hf_d(2)(l); end if;
                if hf_v(1) = '1' and hf_a(1)(l) = r2_a(l) then v_base := hf_d(1)(l); end if;
                v_sum(l) := v_base + r2_d(l);
            end loop;
            w_v <= r2_v and (r2_bk xnor b_bank); w_bk <= r2_bk; w_a <= r2_a; w_d <= v_sum;
            hf_v(1) <= r2_v and (r2_bk xnor b_bank); hf_a(1) <= r2_a; hf_d(1) <= v_sum;
            hf_v(2) <= hf_v(1); hf_a(2) <= hf_a(1); hf_d(2) <= hf_d(1);
            hf_v(3) <= hf_v(2); hf_a(3) <= hf_a(2); hf_d(3) <= hf_d(2);
            hf_v(4) <= hf_v(3); hf_a(4) <= hf_a(3); hf_d(4) <= hf_d(3);

            -- RAM ports: bank 0 = RAMs 0 (even), 1 (odd); bank 1 = RAMs 2, 3.  The display bank is s_par.
            for b in 0 to 1 loop
                if (b = 1) = (s_par = '1') then v_disp := '1'; else v_disp := '0'; end if;
                for l in 0 to 1 loop
                    if v_disp = '1' then
                        h_ra(2 * b + l) <= x_cnt(10 downto 1);
                        h_wa(2 * b + l) <= x_ca; h_wd(2 * b + l) <= (others => '0'); h_we(2 * b + l) <= x_cwe(l);
                    else
                        h_ra(2 * b + l) <= r0_a(l);
                        if e1_v = '1' then
                            if e1_p(0) = '0' then h_ra(2 * b + l) <= e1_p(10 downto 1);
                            elsif l = 1 then h_ra(2 * b + l) <= e1_p(10 downto 1);
                            else h_ra(2 * b + l) <= e1_p(10 downto 1) + 1; end if;
                        end if;
                        h_wa(2 * b + l) <= w_a(l); h_wd(2 * b + l) <= w_d(l);
                        h_we(2 * b + l) <= w_v and (w_bk xnor to_unsigned(b, 1)(0));
                    end if;
                    if s_zone = '1' and s_zc < 1024 then
                        h_wa(2 * b + l) <= s_zc(9 downto 0); h_wd(2 * b + l) <= (others => '0'); h_we(2 * b + l) <= '1';
                    end if;
                end loop;
            end loop;
        end if;
    end process p_hist;

    ---------------------------------------------------------------------------
    -- [E] DISPLAY PASS.  x issued at T + 1 + x (T = g_start); histogram word at +3; acc(x) at +4 (sa);
    -- shading sa .. sg; [1 2 1] and 13/16 (so); blanking gate; out at T + 1 + C_LAT.
    ---------------------------------------------------------------------------
    p_disp : process(clk)
        variable v_e1, v_e2 : unsigned(8 downto 0);
        variable v_e : unsigned(9 downto 0);
        variable v_o : signed(12 downto 0);
        variable v_k, v_r : signed(12 downto 0);
        variable v_g : unsigned(12 downto 0);
        variable v_b : signed(7 downto 0);
        variable v_t : signed(12 downto 0);
        variable v_tm : signed(12 downto 0);
        variable v_c : signed(16 downto 0);
        variable v_ix : unsigned(5 downto 0);
        variable v_y : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
        variable v_lo, v_hi : signed(11 downto 0);
        variable v_d : signed(15 downto 0);
        variable v_fill, v_lin : unsigned(9 downto 0);
        variable v_sum : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            -- pixel counter (x = 0 .. W, the last one only clears)
            if g_start = '1' then
                x_on <= '1'; x_cnt <= (others => '0');
            elsif x_on = '1' then
                x_cnt <= x_cnt + 1;
                if x_cnt = r_w then x_on <= '0'; end if;
            end if;
            x_sr <= x_on & x_sr(0 to 2);
            if x_on = '1' and x_cnt < r_w then x_vis(0) <= '1'; else x_vis(0) <= '0'; end if;
            x_vis(1 to 15) <= x_vis(0 to 14);
            x_odd <= x_cnt(0) & x_odd(0 to 2);
            -- clear behind the read (one clock later, same lane)
            x_ca <= x_cnt(10 downto 1);
            x_cwe <= "00";
            if x_on = '1' then
                if x_cnt(0) = '0' then x_cwe <= "01"; else x_cwe <= "10"; end if;
            end if;
            -- histogram word (RAM at x_sr(1), fabric copy at x_sr(2))
            if s_par = '0' then
                if x_odd(1) = '0' then d_hq <= hq(0); else d_hq <= hq(1); end if;
            else
                if x_odd(1) = '0' then d_hq <= hq(2); else d_hq <= hq(3); end if;
            end if;
            -- acc (x_sr(2) = the word of pixel x is in d_hq)
            if x_sr(2) = '1' then
                if d_first = '1' then d_acc <= d_hq; else d_acc <= d_acc + d_hq; end if;
                d_first <= '0';
            end if;
            if g_start = '1' then d_first <= '1'; end if;

            -- sa: acc(x); two pixels back; the line above (fine store, half resolution)
            sa_acc <= d_acc;
            d_l1 <= d_acc; d_l2 <= d_l1;
            if x_vis(3) = '1' and s_win(0) = '0' then d_l1 <= d_acc; d_l2 <= d_acc; end if;
            fl_ra <= x_cnt(10 downto 1);
            fl_f <= fl_q; fl_f2 <= fl_f;
            fl2_f <= fl2_q; fl2_f2 <= fl2_f;
            -- edge strength: |acc - acc(x-2)| + |acc - up|
            if s_win(0) = '0' then v_e1 := (others => '0');                            -- pixel 0: left of the line = acc(0)
            elsif d_acc > d_l2 then v_e1 := resize(d_acc - d_l2, 9); else v_e1 := resize(d_l2 - d_acc, 9); end if;
            if s_rowc /= 2 then v_e2 := (others => '0');
            elsif d_acc > fl2_f2 then v_e2 := resize(d_acc - fl2_f2, 9); else v_e2 := resize(fl2_f2 - d_acc, 9); end if;
            sa_e <= resize(v_e1 + v_e2, 9);
            fl_we <= '0';
            x_p4 <= x_p3;
            if x_vis(3) = '1' and x_p4(0) = '0' then
                fl_we <= '1'; fl_wa <= x_p4(10 downto 1); fl_wd <= d_acc; fl2_wd <= fl_f2;
            end if;
            s_win <= x_vis(3) & s_win(0 to 14);
            -- camera offset of this pixel (no step into the first pixel)
            sa_o64 <= cm_px; sa_g <= cm_g0;
            if x_vis(3) = '1' and s_win(0) = '0' then sa_gx <= (others => '0');
            else sa_gx <= resize(unsigned(abs(resize(cm_px, 13) - resize(sa_o64, 13))), 12); end if;

            -- sb: oi, dd, gr; outline amount
            sb_acc <= sa_acc;
            -- nearest step k = round(o / 64); r = position inside it (0 .. 63); blend with the neighbour on
            -- the near side: pair (k - 1, k) at distance r, or (k, k + 1) at distance r - 64
            v_o := resize(sa_o64, 13) + 32;
            v_k := shift_right(v_o, 6);
            v_r := v_o - shift_left(v_k, 6);
            if v_r < 32 then
                sb_oi <= resize(v_k, 4); sb_dd <= resize(v_r, 7);
            else
                sb_oi <= resize(v_k + 1, 4); sb_dd <= resize(v_r - 64, 7);
            end if;
            v_g := resize(sa_gx, 13) + resize(sa_g, 13);
            if v_g = 0 then sb_gr <= to_unsigned(1, 6); elsif v_g > 63 then sb_gr <= to_unsigned(63, 6); else sb_gr <= v_g(5 downto 0); end if;
            if sa_e > 7 then sb_o <= to_unsigned(16, 5); else sb_o <= resize(sa_e(3 downto 0) & '0', 5); end if;
            if r_gc = 0 then sb_oi <= (others => '0'); sb_dd <= to_signed(31, 7); end if;

            -- sc: tone indices for (n + oi - 1) and (n + oi), each with the next depth
            v_ix := resize(r_s, 6) + resize(sb_acc(7 downto 4), 6) + resize(r_toff, 6) + to_unsigned(36, 6);
            v_t := signed(resize(v_ix, 13)) + resize(sb_oi, 13);         -- (s + n + oi + toff + 36), offset oi
            v_tm := v_t - 1; sc_i0 <= f_mod6(unsigned(v_tm(5 downto 0)));   -- depth D0 = s + 1 + n + oi - 1
            sc_i1 <= f_mod6(unsigned(v_t(5 downto 0)));                         --          D0 + 1
            sc_i2 <= f_mod6(unsigned(v_t(5 downto 0)));                         -- offset oi: D1 = s + 1 + n + oi
            v_tm := v_t + 1; sc_i3 <= f_mod6(unsigned(v_tm(5 downto 0)));
            -- depths at or below zero are black (camera offsets only)
            v_t := signed(resize(r_s, 13)) + 1 + signed(resize(sb_acc(7 downto 4), 13)) + resize(sb_oi, 13);
            if v_t - 1 <= 0 then sc_z0 <= '1'; else sc_z0 <= '0'; end if;
            if v_t <= 0 then sc_z1 <= '1'; sc_z2 <= '1'; else sc_z1 <= '0'; sc_z2 <= '0'; end if;
            if v_t + 1 <= 0 then sc_z3 <= '1'; else sc_z3 <= '0'; end if;
            sc_f <= sb_acc(3 downto 0);
            sc_dd <= sb_dd;
            sc_inv <= f_invg(sb_gr);
            sc_o <= sb_o;
            sc_par <= sb_oi(0);

            -- sd: greys; camera blend weight
            if sc_z0 = '1' then sd_t0 <= to_unsigned(64, 10); else sd_t0 <= f_grey(sc_i0, r_ink); end if;
            if sc_z1 = '1' then sd_t1 <= to_unsigned(64, 10); else sd_t1 <= f_grey(sc_i1, r_ink); end if;
            if sc_z2 = '1' then sd_t2 <= to_unsigned(64, 10); else sd_t2 <= f_grey(sc_i2, r_ink); end if;
            if sc_z3 = '1' then sd_t3 <= to_unsigned(64, 10); else sd_t3 <= f_grey(sc_i3, r_ink); end if;
            sd_f <= resize(sc_f, 5); sd_o <= sc_o; sd_par <= sc_par;
            v_c := resize(shift_right(resize(sc_dd, 17) * 16 * signed('0' & sc_inv), 8), 17) + 8;
            if v_c < 0 then sd_c16 <= (others => '0'); elsif v_c > 16 then sd_c16 <= to_unsigned(16, 5); else sd_c16 <= unsigned(v_c(4 downto 0)); end if;

            -- se: anti-aliased tones (fraction f) for both offsets
            v_lo := signed(resize(sd_t1, 12)) - signed(resize(sd_t0, 12));
            v_d := resize(shift_right(v_lo * signed('0' & sd_f), 4), 16);
            v_sum := signed(resize(sd_t0, 16)) + v_d; se_lo <= unsigned(v_sum(9 downto 0));
            v_hi := signed(resize(sd_t3, 12)) - signed(resize(sd_t2, 12));
            v_d := resize(shift_right(v_hi * signed('0' & sd_f), 4), 16);
            v_sum := signed(resize(sd_t2, 16)) + v_d; se_hi <= unsigned(v_sum(9 downto 0));
            se_c16 <= sd_c16; se_o <= sd_o; se_par <= sd_par;

            -- sf: camera blend
            v_lo := signed(resize(se_hi, 12)) - signed(resize(se_lo, 12));
            v_d := resize(shift_right(v_lo * signed('0' & se_c16), 4), 16);
            v_sum := signed(resize(se_lo, 16)) + v_d; sf_y <= unsigned(v_sum(9 downto 0));
            sf_o <= se_o; sf_par <= se_par;

            -- sg: Weight Fine: outline over a dim fill (Ink: black / white, swapped where the offset is odd)
            if r_fine = '1' then
                if r_ink = '1' then
                    if sf_par = '1' and r_gc /= 0 then v_fill := to_unsigned(940, 10); v_lin := to_unsigned(64, 10);
                    else v_fill := to_unsigned(64, 10); v_lin := to_unsigned(940, 10); end if;
                else
                    v_fill := 64 + shift_right(sf_y - 64, 2); v_lin := to_unsigned(940, 10);
                end if;
                v_lo := signed(resize(v_lin, 12)) - signed(resize(v_fill, 12));
                v_d := resize(shift_right(v_lo * signed('0' & sf_o), 4), 16);
                v_sum := signed(resize(v_fill, 16)) + v_d; sg_y <= unsigned(v_sum(9 downto 0));
            else
                sg_y <= sf_y;
            end if;
            if s_win(5) = '0' then sg_y <= to_unsigned(64, 10); end if;

            -- so: [1 2 1] / 4 (ground outside the picture), 13/16 toward black
            so_d(1) <= sg_y; so_d(2) <= so_d(1); so_d(3) <= so_d(2);
            v_y := resize(so_d(1), 12) + shift_left(resize(so_d(2), 12), 1) + resize(so_d(3), 12) + 2;
            so_f <= v_y(11 downto 2);
            if so_f > 64 then v_dl := so_f - 64; else v_dl := (others => '0'); end if;
            so_c <= so_f - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            -- blanking gate (the generated avid at this stage)
            if s_gav_sr(C_LAT - 2) = '1' then so_out <= so_c; else so_out <= to_unsigned(64, 10); end if;

            -- first line of a field: no line above
            if t_kick = '1' then s_rowc <= "00";
            elsif x_on = '1' and x_cnt = r_w and s_rowc /= 2 then s_rowc <= s_rowc + 1; end if;
        end if;
    end process p_disp;

    ---------------------------------------------------------------------------
    -- [E] camera in the display: per store entry (8 px) the tone offset o = clamp(((v - mean) G) >> 11,
    -- +-320) (1/64 of a generation) and its row step g = (dv G) >> 11; per pixel o linearly interpolated.
    ---------------------------------------------------------------------------
    p_cam : process(clk)
        variable v_d : signed(12 downto 0);
        variable v_p : signed(24 downto 0);
        variable v_o : signed(24 downto 0);
        variable v_g : unsigned(14 downto 0);
        variable v_t : signed(12 downto 0);
        variable v_e : unsigned(7 downto 0);
        variable v_fr : unsigned(2 downto 0);
    begin
        if rising_edge(clk) then
            -- reads: entries 0 and 1 between lines (tags "cur" / "nxt"), then entry m + 1 at x = 8m - 4
            cm_tg <= "00" & cm_tg(5 downto 2);
            v_e := resize(shift_right(r_w, 3), 8) - 1;
            if (x_on = '1' and x_cnt = r_w) or t_kick = '1' then
                cm_ra <= (others => '0'); cm_tg(5 downto 4) <= "01"; cm_pre <= '1';
            elsif cm_pre = '1' then
                cm_ra <= to_unsigned(1, 8); cm_tg(5 downto 4) <= "10"; cm_pre <= '0';
            elsif x_on = '1' and x_cnt(2 downto 0) = "100" and x_cnt < r_w then
                if resize(shift_right(x_cnt, 3), 8) + 2 > v_e then cm_ra <= v_e;
                else cm_ra <= resize(shift_right(x_cnt, 3), 8) + 2; end if;
                cm_tg(5 downto 4) <= "11";
            end if;
            -- data (tag position 1 = cm_q, 0 = fabric copy); products; offset and row step
            cm_f <= cm_q;
            v_d := signed(resize(cm_f(15 downto 4), 13)) - signed(resize(r_mean, 13));
            v_p := v_d * signed('0' & r_gc);
            cm_pr <= v_p;
            cm_gp <= cm_f(3 downto 0) * r_gc;
            cm_tg2 <= cm_tg(1 downto 0);
            v_o := shift_right(cm_pr, 11);
            if v_o > 320 then cm_on <= to_signed(320, 12);
            elsif v_o < -320 then cm_on <= to_signed(-320, 12);
            else cm_on <= v_o(11 downto 0); end if;
            v_g := shift_right(cm_gp, 11);
            if v_g > 63 then cm_gn <= to_unsigned(63, 6); else cm_gn <= v_g(5 downto 0); end if;
            cm_tg3 <= cm_tg2;
            case cm_tg3 is
                when "01" => cm_o0 <= cm_on; cm_g1x <= cm_gn;
                when "10" => cm_o1 <= cm_on; cm_g1 <= cm_gn;
                when "11" => cm_onw <= cm_on; cm_gnw <= cm_gn;
                when others => null;
            end case;
            -- window shift at x = 8m + 4 (m >= 1), seen by the interpolation one clock later
            x_p1 <= x_cnt; x_p2 <= x_p1; x_p3 <= x_p2;
            if x_sr(1) = '1' and x_p2(2 downto 0) = "100" and x_p2 >= 12 then
                cm_o0 <= cm_o1; cm_g1x <= cm_g1;
                cm_o1 <= cm_onw; cm_g1 <= cm_gnw;
            end if;
            -- interpolation for pixel x_p3
            v_fr := x_p3(2 downto 0) - 4;
            v_t := resize(cm_o1, 13) - resize(cm_o0, 13);
            cm_px <= resize(cm_o0, 12) + resize(shift_right(v_t * signed('0' & v_fr), 3), 12);
            cm_g0 <= cm_g1x;
        end if;
    end process p_cam;

    ---------------------------------------------------------------------------
    -- [F] SOURCE: (luma >> 2) - 16 (or the Osc lattice) -> 32-px box -> horizontal 1/8 slew (Q4) ->
    -- vertical 1/16 slew in the eighth-resolution store (value 12 bits + |row step| 4 bits); two copies.
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_tap : unsigned(7 downto 0);
        variable v_d : signed(13 downto 0);
        variable v_dv : signed(13 downto 0);
        variable v_n : signed(13 downto 0);
        variable v_ad : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            -- oscillator: 2-D triangle lattice, 640 x 540 virtual px, drifting (both phases restart per field)
            if data_in.avid = '1' then
                s_ox <= s_ox + s_oxs;
            elsif s_avq = '1' then
                s_ox <= shift_left(resize(s_ot, 16), 7);
                s_oy <= s_oy + s_oys;
            end if;
            if s_zone = '1' and data_in.avid = '0' then
                s_ox <= shift_left(resize(s_ot, 16), 7);
                s_oy <= shift_left(resize(s_ot, 16), 6) + shift_left(resize(s_ot, 16), 5);
            end if;
            if s_zgo = '1' then s_ot <= s_ot + 1; end if;
            v_s := resize(f_tri7(s_ox(15 downto 8)), 8) + resize(f_tri7(s_oy(15 downto 8)), 8);
            s_osum <= v_s - shift_right(v_s, 3);
            v_l := unsigned(data_in.y(9 downto 2));
            if s_osc = '1' then s_sl <= s_osum;
            elsif v_l > 16 then s_sl <= v_l - 16;
            else s_sl <= (others => '0'); end if;
            s_sv <= data_in.avid; s_svd <= s_sv;
            if s_sv = '1' then s_col <= s_col + 1; else s_col <= (others => '0'); end if;
            -- 32-px box; the samples before the line start count as the first one
            if s_sv = '1' then bx_wp <= bx_wp + 1; bx_rp <= bx_rp + 1;
            else bx_wp <= (others => '0'); bx_rp <= to_unsigned(225, 8); end if;
            if s_bcnt < 32 then v_tap := s_sfirst; else v_tap := bx_q; end if;
            if s_sv = '1' and s_svd = '0' then
                s_sfirst <= s_sl;
                s_bsum <= shift_left(resize(s_sl, 13), 5);
                s_bcnt <= to_unsigned(1, 6);
            elsif s_sv = '1' then
                s_bsum <= s_bsum + s_sl - v_tap;
                if s_bcnt /= 32 then s_bcnt <= s_bcnt + 1; end if;
            end if;
            s_bv <= s_sv; s_bcol <= s_col;
            -- horizontal slew (starts at the line's first box value)
            if s_bv = '1' then
                if s_bcol = 0 then s_hv <= shift_left(resize(s_bsum(12 downto 5), 12), 4);
                else s_hv <= unsigned(signed(s_hv) + resize(shift_right(signed(resize(shift_left(resize(s_bsum(12 downto 5), 12), 4), 14)) - signed(resize(s_hv, 14)), 3), 12)); end if;
            end if;
            s_hvv <= s_bv; s_hcol <= s_bcol;
            -- the first line of a field loads the store instead of slewing it
            if s_zone = '1' then
                s_fl <= '1'; s_seen <= '0';
            elsif s_sv = '1' and s_svd = '0' then
                if s_seen = '1' then s_fl <= '0'; end if;
                s_seen <= '1';
            end if;
            -- store read at column 8e + 4 (data at + 2, fabric + 3), update at column 8e + 7
            if s_hvv = '1' and s_hcol(2 downto 0) = "100" then la_ra <= s_hcol(10 downto 3); end if;
            la_f <= la_q;
            l_we <= '0';
            if s_hvv = '1' and s_hcol(2 downto 0) = "111" then
                if s_fl = '1' then
                    v_dv := (others => '0'); v_n := signed(resize(s_hv, 14));
                else
                    v_d := signed(resize(s_hv, 14)) - signed(resize(la_f(15 downto 4), 14));
                    v_dv := shift_right(v_d, 4);
                    v_n := signed(resize(la_f(15 downto 4), 14)) + v_dv;
                end if;
                v_ad := unsigned(abs(v_dv));
                l_we <= '1'; l_wa <= s_hcol(10 downto 3);
                if v_ad > 15 then l_wd <= unsigned(v_n(11 downto 0)) & "1111";
                else l_wd <= unsigned(v_n(11 downto 0)) & v_ad(3 downto 0); end if;
                -- running mean of the store (about half a field)
                s_mean <= s_mean + resize(unsigned(v_n(11 downto 0)), 30) - resize(shift_right(s_mean, 17), 30);
            end if;
        end if;
    end process p_src;

    data_out.y       <= std_logic_vector(so_out);
    data_out.u       <= std_logic_vector(to_unsigned(512, 10));
    data_out.v       <= std_logic_vector(to_unsigned(512, 10));
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_q;
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture circlet;
