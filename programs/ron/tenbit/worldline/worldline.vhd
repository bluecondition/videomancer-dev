-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Worldline v0.1.0 -- Tenbit: the one-dimensional wave equation stepped down the screen.
--
-- Each row of the picture is one time step of a leapfrog scheme on a string of cells (960 at 1080p, 2 px each),
-- in the conservative (flux) form, so a varying medium leaves no tails and sum(u) is conserved:
--     F[j]  = c2[j] (u[j] - u[j-1])                (the flux through the interface left of cell j: one multiply)
--     u'[n] = 2 u[n] - u_old[n] + F[n+1] - F[n] + src[n] (- the sponge's damping at Open walls)
-- u lives in two block-RAM line stores used as ping-pong banks by row parity; the step for row t+1 runs in lockstep
-- with the beam drawing row t (one token per cell), the new value written back over u_old at the cell whose reads
-- are done.  Down the screen is time: pulses from the emitters along the top are slanted world-lines that cross,
-- reflect off the walls and bend in the medium.
--
--   K1  Mode     String / Horizon / Layers / Lens / Crystal / Glass / Taper / Cavity (the medium)
--   K2  Pitch    the emitters' pulse period (broad bands .. fine ripples)
--   K3  Slope    the wave speed (steep world-lines .. shallow fans)
--   K4  Decay    the waves fade down the screen (lossless .. gone by mid-screen)
--   K5  Grain    the medium's own parameter (stagger / horizon / stripe pitch / lens / period / taper / mirrors)
--   K6  Camera   camera luma slows the medium and exposes the waves (AC-coupled)
--   S7  Walls    Mirror (reflecting walls, emitters in mirror pairs) / Open (absorbing walls, golden positions)
--   S8  Display  Amplitude / Contour
--   S9  Emit     Pluck / Drive
--   S10 Palette  Sonar / Loom
--   S11 Source   Video / Osc
--   P12 SOURCES  the number of emitters, 1 .. 16
--
-- Engine: vblank sequencer (one serial multiplier: 12 slots + 3 per emitter); table writer (the medium c2tab and
-- the lens's x profile over 1024 virtual cells); line engine (the next row's decay, lens factor and 16 emitter
-- sources); the cell pipeline (one multiplier time-shared between the display gain and the flux); display
-- (interpolated, palette).  Shell (heirloom/lozenge, patchbay/separatrix, onevolt/gyre): generated avid, one
-- latency, slewed camera path, output conditioning with the per-line resync, blanking gate, virtual 1080-line
-- coordinates from the timing ID.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.worldline_pkg.all;
use work.all;

architecture worldline of program_top is
    -- IO-align pad: 1 register stage after the program's own output so the
    -- data_in -> data_out latency (15 + 1 = 16 clocks) is a multiple of 4,
    -- as the SDK requires; must match processing_delay_clks in the TOML.
    constant C_PROCESSING_DELAY_CLKS : natural := 16;
    signal s_io_align_in : t_video_stream_yuv444_30b;
    type t_io_align_pad is array (0 to 0) of t_video_stream_yuv444_30b;
    signal s_io_align_pad : t_io_align_pad;
    constant C_LAT : integer := 15;   -- = processing_delay_clks (the output register is stage C_LAT + 1)

    -- the Osc lattice's line step: (virtual lines per field line x 121) >> 8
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
    -- saturate to 16 bits by the overflow bits: in-range values pass, overflow gives +-32767
    function f_sat16(v : signed) return signed is
        variable w : signed(v'length - 1 downto 0);
    begin
        w := v;
        if w(w'high downto 15) = 0 or w(w'high downto 15) = -1 then return w(15 downto 0);
        elsif w(w'high) = '1' then return to_signed(-32767, 16);
        else return to_signed(32767, 16); end if;
    end function;
    -- the drive pulse (a quarter period): the rising half from the table, the falling half mirrored
    function f_pulse(fr : unsigned(7 downto 0)) return unsigned is
    begin
        if fr(7 downto 6) /= "00" then return to_unsigned(0, 10);
        elsif fr(5) = '0' then return C_WL_HANN(to_integer(fr(4 downto 0)));
        else return C_WL_HANN(to_integer(not fr(4 downto 0))); end if;
    end function;
    ---------------------------------------------------------------------------
    -- memories
    ---------------------------------------------------------------------------
    attribute no_rw_check : boolean;
    -- u line stores (ping-pong banks): a cell's read is always issued before its own write
    type t_u is array (0 to 1023) of std_logic_vector(15 downto 0);
    signal ua, ub : t_u := (others => (others => '0'));
    attribute no_rw_check of ua : signal is true;
    attribute no_rw_check of ub : signal is true;
    signal ua_ra, ub_ra, u_wa : unsigned(9 downto 0) := (others => '0');
    signal ua_q, ub_q : std_logic_vector(15 downto 0) := (others => '0');
    signal ua_we, ub_we : std_logic := '0';
    signal u_wd : std_logic_vector(15 downto 0) := (others => '0');
    -- the medium table {c2tab, lens x profile} (written in the vblank zone only)
    signal tb : t_u := (others => x"8000");
    attribute no_rw_check of tb : signal is true;
    signal tb_ra, tb_wa : unsigned(9 downto 0) := (others => '0');
    signal tb_q, tb_wd : std_logic_vector(15 downto 0) := x"8000";
    signal tb_we : std_logic := '0';
    -- emitter table: 0 .. 31 F (two row banks of 16 ranks), 32 .. 47 cells, 48 .. 63 phases P16
    type t_em is array (0 to 255) of std_logic_vector(15 downto 0);
    signal em : t_em := (others => (others => '0'));
    attribute no_rw_check of em : signal is true;
    signal em_ra, em_wa : unsigned(7 downto 0) := (others => '0');
    signal em_q, em_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal em_we : std_logic := '0';
    -- ROMs: palette, profile, per-mode constants
    signal r_pal_a : unsigned(8 downto 0) := (others => '0');
    signal r_pal_q : std_logic_vector(31 downto 0) := (others => '0');
    signal r_bp_a  : unsigned(7 downto 0) := (others => '0');
    signal r_bp_q  : unsigned(7 downto 0) := (others => '0');
    signal z_mra   : unsigned(7 downto 0) := (others => '0');
    signal z_mrq   : std_logic_vector(31 downto 0) := (others => '0');
    -- camera cell store (shell)
    type t_lb is array (0 to 255) of std_logic_vector(15 downto 0);
    signal lb : t_lb := (others => x"0000");
    attribute no_rw_check of lb : signal is true;
    signal s_lb_wa, s_lb_ra : unsigned(7 downto 0) := (others => '0');
    signal s_lb_wd : std_logic_vector(15 downto 0) := x"0000";
    signal s_lb_we : std_logic := '0';
    signal s_lb_q  : std_logic_vector(15 downto 0) := x"0000";
    ---------------------------------------------------------------------------
    -- camera path (shell)
    ---------------------------------------------------------------------------
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_lav, s_f1, s_f2 : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal s_cur, s_old, s_new : unsigned(11 downto 0) := (others => '0');
    signal s_lv    : unsigned(11 downto 0) := (others => '0');
    signal s_h1, s_h2 : unsigned(11 downto 0) := (others => '0');
    signal s_cfirst, s_cf1 : std_logic := '0';
    signal s_csum : unsigned(25 downto 0) := (others => '0');
    signal s_ox, s_oy : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    signal s_l8   : unsigned(7 downto 0) := (others => '0');          -- camera luma of the beam pixel
    signal s_pk   : unsigned(12 downto 0) := (others => '0');
    signal c_mk   : unsigned(12 downto 0) := (others => '0');
    signal s_gain : unsigned(8 downto 0) := to_unsigned(256, 9);     -- display gain x 256
    signal z_vsh  : unsigned(2 downto 0) := to_unsigned(6, 3);

    ---------------------------------------------------------------------------
    -- timing / zone / width / controls
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(12 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    -- glided knobs (Q3)
    signal s_g2 : unsigned(12 downto 0) := to_unsigned(300 * 8, 13);
    signal s_g3 : unsigned(12 downto 0) := to_unsigned(620 * 8, 13);
    signal s_g4 : unsigned(12 downto 0) := to_unsigned(160 * 8, 13);
    signal s_g5 : unsigned(12 downto 0) := to_unsigned(800 * 8, 13);
    signal s_g6 : unsigned(12 downto 0) := to_unsigned(1023 * 8, 13);
    signal s_gq : unsigned(12 downto 0) := to_unsigned(280 * 8, 13);
    signal s_gm : unsigned(12 downto 0) := (others => '0');
    signal s_gdf : signed(14 downto 0) := (others => '0');
    signal s_gr : unsigned(9 downto 0) := (others => '0');
    signal z_gp  : std_logic_vector(1 downto 0) := "00";
    signal z_gc  : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';
    -- switches and the Mode (latched per field)
    signal c_open, c_cont, c_drive, c_loom, c_osc : std_logic := '0';
    signal c_mode : unsigned(2 downto 0) := to_unsigned(3, 3);
    signal c_zone : unsigned(2 downto 0) := to_unsigned(0, 3);
    signal z_k1   : unsigned(9 downto 0) := to_unsigned(0, 10);

    ---------------------------------------------------------------------------
    -- per-field sequencer
    ---------------------------------------------------------------------------
    signal z_run, z_fin : std_logic := '0';
    signal z_sl   : unsigned(7 downto 0) := (others => '0');
    signal z_ss   : unsigned(4 downto 0) := (others => '0');
    signal f_a    : unsigned(19 downto 0) := (others => '0');
    signal f_b    : unsigned(19 downto 0) := (others => '0');
    signal f_acc  : unsigned(39 downto 0) := (others => '0');
    signal z_neg  : std_logic := '0';
    signal z_t    : unsigned(15 downto 0) := (others => '0');
    signal z_dr   : signed(17 downto 0) := (others => '0');              -- the emitters' common drift (Q16 of the width)
    signal z_ph0  : unsigned(23 downto 0) := (others => '0');          -- drive phase, Q8.16 periods
    signal z_sv   : signed(7 downto 0) := (others => '0');             -- the field-start sine
    signal z_sg1, z_sg2, z_sg3, z_sf1, z_sf2, z_sf3 : std_logic := '0';
    signal s_ra   : unsigned(7 downto 0) := (others => '0');           -- the sequencer ROM: address
    signal s_rq   : std_logic_vector(15 downto 0) := (others => '0');  --                    data
    signal z_rr   : unsigned(15 downto 0) := (others => '0');          --                    fabric copy
    signal z_br8  : signed(7 downto 0) := (others => '0');
    signal z_c10  : unsigned(9 downto 0) := to_unsigned(716, 10);       -- wave speed x 1024
    signal z_k5b  : unsigned(9 downto 0) := (others => '0');            -- K5 + breathing
    signal z_n6   : unsigned(10 downto 0) := to_unsigned(64, 11);       -- emitters x 64 (up to 16 x 64)
    signal z_l10  : unsigned(10 downto 0) := (others => '0');           -- lens / horizon strength x 1024
    signal z_tl8  : unsigned(7 downto 0) := (others => '0');            -- Taper: left speed x 256
    signal z_e, z_e5 : unsigned(7 downto 0) := (others => '0');         -- exponents (octaves x 64)
    signal z_a8   : unsigned(8 downto 0) := (others => '0');

    signal z_off24 : unsigned(23 downto 0) := (others => '0');

    signal z_stg  : unsigned(8 downto 0) := (others => '0');            -- String: stagger per rank (Q8.8 periods)
    signal z_k4sq : unsigned(9 downto 0) := (others => '0');
    signal z_c2g  : unsigned(15 downto 0) := to_unsigned(32000, 16);
    signal z_t8   : unsigned(7 downto 0) := to_unsigned(125, 8);

    signal z_rel  : signed(17 downto 0) := (others => '0');

    signal z_ew   : std_logic_vector(31 downto 0) := (others => '0');   -- the emitter ROM word of the rank
    signal z_xi   : unsigned(7 downto 0) := (others => '0');
    signal z_as, z_bs : unsigned(3 downto 0) := (others => '0');
    signal z_pm   : unsigned(15 downto 0) := (others => '0');
    signal z_pos  : signed(15 downto 0) := (others => '0');
    signal z_r15  : signed(22 downto 0) := (others => '0');
    signal c_pb   : signed(22 downto 0) := to_signed(7680, 23);
    -- results
    signal c_inc  : unsigned(15 downto 0) := to_unsigned(32768, 16);   -- cell DDA increment per pixel
    signal c_kinv : unsigned(16 downto 0) := to_unsigned(65536, 17);   -- mode cells per virtual cell (Q16)
    signal c_s8   : unsigned(10 downto 0) := to_unsigned(256, 11);     -- virtual lines per row (Q8)
    signal c_x016 : unsigned(10 downto 0) := (others => '0');
    signal c_x0   : unsigned(6 downto 0) := (others => '0');
    signal c_hw   : unsigned(1 downto 0) := to_unsigned(2, 2);
    signal c_spc  : unsigned(1 downto 0) := (others => '0');           -- sponge width code: 32 / 16 / 8 cells
    signal c_spw, c_spr : unsigned(10 downto 0) := (others => '0');    -- the sponge bands: n < spw, n > spr
    signal c_ncm1 : unsigned(10 downto 0) := to_unsigned(959, 11);     -- cells - 1
    signal c_kg5  : unsigned(4 downto 0) := (others => '0');           -- camera -> display gain (K6 >> 5)
    signal c_mean : unsigned(7 downto 0) := (others => '0');           -- camera field mean
    signal c_g16  : unsigned(11 downto 0) := (others => '0');          -- decay per row x 65536
    signal c_lc8  : unsigned(7 downto 0) := (others => '0');           -- lens / horizon strength x c2g x 256
    signal c_dq   : unsigned(23 downto 0) := (others => '0');          -- drive phase per row (Q24)
    signal c_akf, c_akn : unsigned(9 downto 0) := (others => '0');     -- emitter amplitudes
    signal c_ni   : unsigned(4 downto 0) := to_unsigned(1, 5);

    signal c_ipq  : unsigned(19 downto 0) := (others => '0');          -- medium phase per virtual cell (Q16)
    signal c_p0   : unsigned(23 downto 0) := (others => '0');
    signal c_span : unsigned(7 downto 0) := (others => '0');
    signal c_cx, c_cy : unsigned(10 downto 0) := (others => '0');      -- lens centre (virtual px, lines)



    ---------------------------------------------------------------------------
    -- table writer, line engine, rows
    ---------------------------------------------------------------------------
    signal w_run, w_done : std_logic := '0';
    signal w_r1, w_r2, w_r3 : std_logic := '0';
    signal w_v    : unsigned(10 downto 0) := (others => '0');
    signal w_ph   : unsigned(23 downto 0) := (others => '0');
    signal w_acc  : unsigned(26 downto 0) := (others => '0');
    signal w_prev : unsigned(10 downto 0) := (others => '1');
    signal w_v1, w_v2 : std_logic := '0';
    signal w_a1, w_a2 : unsigned(9 downto 0) := (others => '0');
    signal w_c1, w_c2 : unsigned(7 downto 0) := (others => '0');
    signal w_b1, w_b2 : unsigned(1 downto 0) := (others => '0');
    signal l_kz, l_kr : std_logic := '0';
    signal l_st   : unsigned(3 downto 0) := (others => '0');
    signal l_r    : unsigned(3 downto 0) := (others => '0');
    signal l_vl   : unsigned(19 downto 0) := (others => '0');          -- the row's virtual line (Q8)
    signal l_ma   : unsigned(23 downto 0) := (others => '0');
    signal l_mb   : unsigned(11 downto 0) := (others => '0');
    signal l_acc  : unsigned(23 downto 0) := (others => '0');
    signal l_it   : unsigned(3 downto 0) := (others => '0');
    signal l_dn   : unsigned(16 downto 0) := to_unsigned(65536, 17);
    signal l_ltn  : unsigned(7 downto 0) := (others => '0');
    signal l_dz   : std_logic := '0';
    signal l_bpa  : unsigned(7 downto 0) := (others => '0');
    signal l_ret  : unsigned(3 downto 0) := (others => '0');
    signal r_row  : unsigned(10 downto 0) := (others => '0');
    signal r_par  : std_logic := '0';
    signal r_fc, r_fo : std_logic := '1';                -- force cur / old to zero (rows 0, 0 .. 1)
    signal r_end  : std_logic := '0';
    signal r_d    : unsigned(16 downto 0) := to_unsigned(65536, 17);   -- the row's decay (Q16)
    signal r_lt   : unsigned(7 downto 0) := (others => '0');           -- the row's lens factor
    signal r_e    : unsigned(23 downto 0) := (others => '0');          -- the row's drive time t dq (Q8.16 periods)

    ---------------------------------------------------------------------------
    -- generated avid (shell)
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    ---------------------------------------------------------------------------
    -- beam, tokens and the engine
    ---------------------------------------------------------------------------
    signal b_acc  : unsigned(15 downto 0) := (others => '0');
    signal b_tk, b_ga : std_logic := '0';
    signal b_j    : unsigned(10 downto 0) := (others => '0');
    type t_fr is array (2 to 9) of unsigned(1 downto 0);
    signal p_fr   : t_fr := (others => "00");
    type t_tkv is array (2 to 12) of std_logic;
    signal t_tk, t_gh, t_z0 : t_tkv := (others => '0');
    signal e3_pk  : unsigned(12 downto 0) := (others => '0');
    signal e3_gn, e4_gn, e5_gn : unsigned(8 downto 0) := to_unsigned(256, 9);
    signal e3_sh, e4_sh, e5_sh : unsigned(2 downto 0) := (others => '0');
    signal e4_lc  : unsigned(12 downto 0) := (others => '0');
    signal e4_cur, e4_old : signed(15 downto 0) := (others => '0');
    signal e4_c2t, e4_bx : unsigned(7 downto 0) := (others => '0');
    signal s0, s1 : signed(15 downto 0) := (others => '0');
    signal e5_old : signed(15 downto 0) := (others => '0');
    signal e5_c2a : signed(11 downto 0) := (others => '0');
    signal e5_c2f : unsigned(9 downto 0) := (others => '0');
    signal e5_r   : unsigned(9 downto 0) := (others => '0');
    signal e6_dq  : signed(13 downto 0) := (others => '0');
    signal e6_w2, e7_w2, e8_w2, e9_w2 : signed(17 downto 0) := (others => '0');
    signal e6_c2b : signed(11 downto 0) := (others => '0');
    signal e6_c2f : unsigned(9 downto 0) := (others => '0');
    signal m1_a   : signed(13 downto 0) := (others => '0');
    signal m1_b   : unsigned(9 downto 0) := (others => '0');
    signal e6_sv  : signed(12 downto 0) := (others => '0');
    signal m1_ph, m1_pl : signed(19 downto 0) := (others => '0');
    signal m1_s   : signed(24 downto 0) := (others => '0');
    signal gs0, gs1 : signed(15 downto 0) := (others => '0');
    signal e10_f, e10_src : signed(16 downto 0) := (others => '0');
    signal e10_w2 : signed(17 downto 0) := (others => '0');
    signal e11_a1, e11_a2 : signed(19 downto 0) := (others => '0');
    signal f_last : signed(16 downto 0) := (others => '0');
    signal e12_un : signed(15 downto 0) := (others => '0');
    signal w_n    : unsigned(9 downto 0) := (others => '0');
    -- source scanner (runs with the token at stage 9)
    signal sc_st  : unsigned(3 downto 0) := (others => '0');
    signal sc_p   : unsigned(15 downto 0) := (others => '0');
    signal sc_k   : unsigned(3 downto 0) := (others => '0');
    signal sc_q1, sc_q0 : unsigned(23 downto 0) := (others => '0');
    signal sc_a1, sc_a0, sc_s1, sc_s0, sc_tn, sc_mt : std_logic := '0';
    signal sc_g1, sc_fd : signed(16 downto 0) := (others => '0');
    signal sc_r   : unsigned(3 downto 0) := (others => '0');
    signal sc_n   : signed(11 downto 0) := (others => '0');
    signal sc_pc, sc_pn : signed(10 downto 0) := (others => '0');
    signal sc_fc, sc_fn : signed(15 downto 0) := (others => '0');
    signal sc_vn, sc_go : std_logic := '0';

    ---------------------------------------------------------------------------
    -- display path
    ---------------------------------------------------------------------------
    signal d10_ud : signed(15 downto 0) := (others => '0');
    signal d11_l  : unsigned(5 downto 0) := (others => '0');
    signal d11_sg : std_logic := '0';
    signal s_y14, s_u14, s_v14 : unsigned(9 downto 0) := to_unsigned(512, 10);

    ---------------------------------------------------------------------------
    -- output conditioning
    ---------------------------------------------------------------------------
    signal s_ya, s_ua, s_va, s_yb, s_ub, s_vb : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y15, s_u15, s_v15 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y16 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u16, s_v16 : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- s_gav_sr(k) = generated avid of the stage-(k+2) pixel; syncs delayed C_LAT clocks
    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_gav_sr : t_bit_shift := (others => '0');
    signal s_hsync_sr, s_vsync_sr, s_field_sr : t_bit_shift := (others => '1');

begin

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    p_ua : process(clk)
    begin
        if rising_edge(clk) then
            ua_q <= ua(to_integer(ua_ra));
            if ua_we = '1' then ua(to_integer(u_wa)) <= u_wd; end if;
        end if;
    end process p_ua;

    p_ub : process(clk)
    begin
        if rising_edge(clk) then
            ub_q <= ub(to_integer(ub_ra));
            if ub_we = '1' then ub(to_integer(u_wa)) <= u_wd; end if;
        end if;
    end process p_ub;

    p_tb : process(clk)
    begin
        if rising_edge(clk) then
            tb_q <= tb(to_integer(tb_ra));
            if tb_we = '1' then tb(to_integer(tb_wa)) <= tb_wd; end if;
        end if;
    end process p_tb;

    p_em : process(clk)
    begin
        if rising_edge(clk) then
            em_q <= em(to_integer(em_ra));
            if em_we = '1' then em(to_integer(em_wa)) <= em_wd; end if;
        end if;
    end process p_em;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_pal_q <= C_WL_PAL(to_integer(r_pal_a));
            r_bp_q  <= C_WL_BUMP(to_integer(r_bp_a));
            z_mrq   <= C_WL_MROM(to_integer(z_mra));
            s_rq    <= C_WL_SROM(to_integer(s_ra));
        end if;
    end process p_rom;

    p_lb : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_lb;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone (no avid for 1024 clocks), glides, the per-field sequencer
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_k  : unsigned(3 downto 0);
        variable v_e  : std_logic_vector(31 downto 0);
        variable v_s  : signed(17 downto 0);
        variable v_b  : signed(10 downto 0);
        variable v_u  : unsigned(15 downto 0);
        variable v_w  : unsigned(39 downto 0);
        variable v_n  : unsigned(10 downto 0);
        variable v_a8 : unsigned(7 downto 0);
        variable v_x  : unsigned(9 downto 0);
        variable v_m  : unsigned(9 downto 0);
        variable v_h  : unsigned(20 downto 0);
        variable v_p  : signed(15 downto 0);
        variable v_p8 : unsigned(7 downto 0);
        variable v_sv : signed(7 downto 0);
        variable v_ew : std_logic_vector(31 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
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
            if s_zgo = '1' then
                c_open  <= registers_in(6)(0);
                c_cont  <= registers_in(6)(1);
                c_drive <= registers_in(6)(2);
                c_loom  <= registers_in(6)(3);
                c_osc   <= registers_in(6)(4);
                z_k1  <= unsigned(registers_in(0));
                z_t   <= z_t + 1;
                z_ph0 <= z_ph0 - 492;
            end if;
            -- K1 Mode: equal eighths, a new zone latched 8 counts inside it; the two ends always select
            -- (the panel order is Lens, Horizon, Layers, String, Crystal, Glass, Taper, Channel: zones 0 and 3 swap)
            if z_k1(9 downto 7) /= c_zone then
                if (z_k1(6 downto 3) /= "0000" and z_k1(6 downto 3) /= "1111") or z_k1 < 8 or z_k1 > 1015 then
                    c_zone <= z_k1(9 downto 7);
                end if;
            end if;
            case to_integer(c_zone) is
                when 0      => c_mode <= to_unsigned(3, 3);
                when 3      => c_mode <= to_unsigned(0, 3);
                when others => c_mode <= c_zone;
            end case;
            -- shared glide (1/8 of the gap per field)
            if s_zgo = '1' then
                z_gp <= "00"; z_gc <= "001"; z_grun <= '1';
            elsif z_grun = '1' then
                case z_gp is
                    when "00" =>
                        case to_integer(z_gc) is
                            when 1      => s_gm <= s_g2; s_gr <= unsigned(registers_in(1));
                            when 2      => s_gm <= s_g3; s_gr <= unsigned(registers_in(2));
                            when 3      => s_gm <= s_g4; s_gr <= unsigned(registers_in(3));
                            when 4      => s_gm <= s_g5; s_gr <= unsigned(registers_in(4));
                            when 5      => s_gm <= s_g6; s_gr <= unsigned(registers_in(5));
                            when others => s_gm <= s_gq; s_gr <= unsigned(registers_in(7));
                        end case;
                        z_gp <= "11";
                    when "11" =>
                        s_gdf <= signed(resize(s_gr & "000", 15)) - signed(resize(s_gm, 15));
                        z_gp <= "01";
                    when "01" =>
                        if s_gdf > 16 or s_gdf < -16 then s_gdf <= shift_right(s_gdf, 3); else s_gdf <= (others => '0'); end if;
                        z_gp <= "10";
                    when others =>
                        case to_integer(z_gc) is
                            when 1      => s_g2 <= unsigned(signed(s_gm) + s_gdf(12 downto 0));
                            when 2      => s_g3 <= unsigned(signed(s_gm) + s_gdf(12 downto 0));
                            when 3      => s_g4 <= unsigned(signed(s_gm) + s_gdf(12 downto 0));
                            when 4      => s_g5 <= unsigned(signed(s_gm) + s_gdf(12 downto 0));
                            when 5      => s_g6 <= unsigned(signed(s_gm) + s_gdf(12 downto 0));
                            when others => s_gq <= unsigned(signed(s_gm) + s_gdf(12 downto 0));
                        end case;
                        z_gp <= "00";
                        if z_gc = 6 then z_grun <= '0'; end if;
                        z_gc <= z_gc + 1;
                end case;
            end if;

            -- the sequencer ROM (block RAM): read address s_ra, data in s_rq two clocks later, a fabric copy z_rr
            z_rr <= unsigned(s_rq);
            z_sg2 <= z_sg1; z_sf2 <= z_sf1; z_sg3 <= z_sg2; z_sf3 <= z_sf2;
            -- the sine of the field-start laws: 127 sin(2 pi p / 256) from the quarter table (z_sv valid 3 clocks
            -- after its argument was issued)
            if z_sf3 = '1' then v_sv := to_signed(127, 8); else v_sv := signed('0' & z_rr(6 downto 0)); end if;
            if z_sg3 = '1' then z_sv <= -v_sv; else z_sv <= v_sv; end if;

            -- per-field constants of the timing class: MROM word 16 t + j at zc 16 + j, captured at zc 18 + j
            if s_zone = '1' and s_zc(12 downto 4) = 1 then
                z_mra <= unsigned(s_tid) & s_zc(3 downto 0);
            end if;
            if s_zone = '1' then
                v_e := z_mrq;
                case to_integer(s_zc) is
                    when 18 => c_inc <= unsigned(v_e(15 downto 0));
                    when 19 => c_s8 <= unsigned(v_e(10 downto 0));
                    when 21 => c_kinv <= unsigned(v_e(16 downto 0));
                    when 22 => c_x016 <= unsigned(v_e(10 downto 0));
                    when 25 => c_x0 <= unsigned(v_e(6 downto 0));
                    when 27 => c_spc <= unsigned(v_e(1 downto 0));
                    when 29 => z_vsh <= unsigned(v_e(2 downto 0));
                    when 30 => c_ncm1 <= unsigned(v_e(10 downto 0)) - 1;
                    when 31 =>
                        case to_integer(c_spc) is
                            when 0      => c_spw <= to_unsigned(32, 11);
                            when 1      => c_spw <= to_unsigned(16, 11);
                            when others => c_spw <= to_unsigned(8, 11);
                        end case;
                    when 32 => c_spr <= c_ncm1 - c_spw; g_wm1 <= unsigned(v_e(11 downto 0));
                               c_pb <= to_signed(7680, 23) - signed(resize(c_x016, 23));
                    when others => null;
                end case;
            end if;
            -- field-start laws (after the glide), one small step per clock; the sines issued at zc 32 .. 35
            z_sf1 <= '0'; z_sg1 <= '0';
            if s_zone = '1' then
                case to_integer(s_zc) is
                    when 32 | 33 | 34 | 35 =>
                        case to_integer(s_zc(1 downto 0)) is
                            when 0      => v_p8 := z_t(9 downto 2);                                -- 64 T
                            when 1      => v_p8 := z_t(10 downto 3) + z_t(11 downto 4);            -- 48 T
                            when 2      => v_p8 := z_t(10 downto 3) + 41;                          -- 32 T
                            when others => v_p8 := z_t(10 downto 3) + z_t(12 downto 5);            -- 40 T
                        end case;
                        if v_p8(6) = '0' then s_ra <= to_unsigned(96, 8) + resize(v_p8(5 downto 0), 8);
                        else s_ra <= to_unsigned(160, 8) - resize(v_p8(5 downto 0), 8); end if;
                        if v_p8(6) = '1' and v_p8(5 downto 0) = "000000" then z_sf1 <= '1'; end if;
                        z_sg1 <= v_p8(7);
                    when others => null;
                end case;
                case to_integer(s_zc) is
                    when 34 =>
                        z_c10 <= to_unsigned(251, 10) + s_g3(12 downto 3) - resize(s_g3(12 downto 5), 10);
                        z_n6  <= to_unsigned(64, 11) + resize(s_gq(12 downto 3), 11) - resize(s_gq(12 downto 7), 11);
                        z_e   <= resize(s_g2(12 downto 6), 8) + resize(s_g2(12 downto 7), 8) - resize(s_g2(12 downto 10), 8);
                        if c_mode = 0 then
                            z_stg <= resize(s_g5(12 downto 5), 9) + resize(s_g5(12 downto 6), 9);
                        else
                            z_stg <= (others => '0');
                        end if;
                        c_kg5 <= s_g6(12 downto 8);
                    when 36 =>
                        z_br8 <= z_sv;
                        c_ni <= z_n6(10 downto 6);
                        v_n := resize(z_n6 - 64, 11);
                        s_ra <= to_unsigned(160, 8) + resize(v_n(9 downto 4), 8);           -- AMP
                    when 37 =>
                        v_b := signed(resize(s_g5(12 downto 3), 11)) + resize(shift_right(z_br8, 1), 11);
                        if v_b < 0 then z_k5b <= (others => '0'); elsif v_b > 1023 then z_k5b <= (others => '1'); else z_k5b <= unsigned(v_b(9 downto 0)); end if;
                        c_cx <= unsigned(to_signed(960, 11) + resize(shift_right(z_sv, 1), 11) + resize(shift_right(z_sv, 4), 11));
                    when 38 =>
                        c_cy <= unsigned(to_signed(560, 11) + resize(shift_right(z_sv, 2), 11) + resize(shift_right(z_sv, 3), 11));
                        z_l10 <= to_unsigned(51, 11) + resize(z_k5b, 11) - resize(z_k5b(9 downto 3), 11) + resize(z_k5b(9 downto 5), 11);
                        v_n := to_unsigned(251, 11) - resize(z_k5b(9 downto 2), 11) + resize(z_k5b(9 downto 6), 11);
                        if v_n < 10 then z_tl8 <= to_unsigned(10, 8); else z_tl8 <= v_n(7 downto 0); end if;
                        if c_mode = 5 then
                            z_e5 <= resize(z_k5b(9 downto 3), 8) + resize(z_k5b(9 downto 4), 8);
                        else
                            z_e5 <= resize(z_k5b(9 downto 3), 8);
                        end if;
                    when 39 =>
                        if c_drive = '1' then z_a8 <= resize(z_rr(7 downto 0), 9); else z_a8 <= resize(z_rr(7 downto 0), 9) + resize(z_rr(7 downto 2), 9); end if;
                        v_s := shift_left(resize(z_sv, 18), 2) + shift_right(resize(z_sv, 18), 1) + shift_right(resize(z_sv, 18), 3);
                        z_dr <= v_s;
                    when others => null;
                end case;
            end if;

            -- the slot machine: a slot is 26 clocks: 0 ROM / MROM / emitter-ROM addresses and the operand selects,
            -- 2 the ROM copy, 3 the load, 4 .. 23 twenty iterations of a right-shifting accumulator, 24 the capture
            -- (each destination a fixed slice), 25 the plain laws and the next slot
            z_fin <= '0';
            if s_zgo = '1' then
                z_run <= '0';
            elsif s_zone = '1' and s_zc = 40 then
                z_run <= '1'; z_sl <= (others => '0'); z_ss <= (others => '0');
            elsif z_run = '1' then
                if z_ss = 25 then z_ss <= (others => '0'); else z_ss <= z_ss + 1; end if;
                if z_ss = 25 then
                    if z_sl = 11 then z_sl <= to_unsigned(64, 8);
                    elsif z_sl = 95 then z_sl <= to_unsigned(128, 8);
                    elsif z_sl = 191 then z_run <= '0'; z_fin <= '1';
                    else z_sl <= z_sl + 1; end if;
                end if;
            end if;
            if z_run = '1' and z_ss = 0 then
                case to_integer(z_sl) is
                    when 2      => v_k := x"5";      -- GS
                    when 3      => v_k := x"A";      -- R
                    when 5      => v_k := x"6";      -- DQS
                    when 11     => v_k := x"D";      -- XR
                    when others => v_k := x"3";      -- KINV (the emitter cell slots)
                end case;
                z_mra <= unsigned(s_tid) & v_k;
                v_ew := C_WL_EMIT(to_integer(c_open & z_sl(4 downto 1)));
                z_ew <= v_ew;
                if z_sl = 5 then s_ra <= resize(z_e(5 downto 0), 8);
                elsif z_sl = 10 then s_ra <= resize(z_e5(5 downto 0), 8);
                elsif z_sl(7) = '1' then s_ra <= "010" & z_sl(4 downto 0);                                -- HANN
                else s_ra <= "111" & c_open & unsigned(v_ew(31 downto 28));                                      -- PHK
                end if;
                case to_integer(z_sl) is
                    when 0      => z_as <= x"0"; z_bs <= x"0";     -- c10 x c10
                    when 1      => z_as <= x"1"; z_bs <= x"1";     -- k4 x k4
                    when 2      => z_as <= x"2"; z_bs <= x"2";     -- k4sq x GS
                    when 3      => z_as <= x"4"; z_bs <= x"4";     -- csum x R
                    when 4      => z_as <= x"3"; z_bs <= x"F";     -- mean x K6 (5 bits)
                    when 5      => z_as <= x"5"; z_bs <= x"5";     -- EXP2 x DQS
                    when 6      => z_as <= x"0"; z_bs <= x"6";     -- c10 x a8
                    when 7      => z_as <= x"6"; z_bs <= x"7";     -- akf x nf
                    when 8      => z_as <= x"7"; z_bs <= x"3";     -- L10 x c2g
                    when 9      => z_as <= x"8"; z_bs <= x"8";     -- T8 x (256 - tl8)
                    when 10     => z_as <= x"5"; z_bs <= x"9";     -- EXP2 x ipk
                    when 11     => z_as <= x"9"; z_bs <= x"A";     -- ipq x XR
                    when others =>
                        if z_sl(7) = '1' then
                            z_as <= x"5";                          -- HANN x akf / akn
                            if z_sl(5) = '0' then z_bs <= x"B"; else z_bs <= x"C"; end if;
                        elsif z_sl(0) = '0' then
                            z_as <= x"B"; z_bs <= x"D";            -- -stg x k (+ the phase base, preloaded)
                        else
                            z_as <= x"C"; z_bs <= x"E";            -- |pos| x KINV (+ 1/2, preloaded)
                        end if;
                end case;
            end if;
            -- the position of the rank (cell slots): 7680 - 16 X0 + 15 rel / 64 (ss 0), then sign and magnitude (ss 1)
            if z_run = '1' and z_ss = 0 then
                z_pos <= resize(c_pb + shift_right(z_r15, 6), 16);
            end if;
            if z_run = '1' and z_ss = 1 then
                z_pm <= unsigned(abs(z_pos)); z_neg <= z_pos(15);
            end if;
            if z_run = '1' and z_ss = 3 then
                v_e := z_mrq;
                -- the preload of the accumulator's high half comes out added to the product
                if z_sl(7 downto 6) = "01" and z_sl(0) = '0' then
                    if c_drive = '1' then f_acc <= x"0" & ((z_rr(7 downto 0) & x"00") + z_ph0(23 downto 8)) & x"00000";
                    else f_acc <= (others => '0'); end if;
                elsif z_sl(7 downto 6) = "01" then
                    f_acc <= x"8000000000";
                else
                    f_acc <= (others => '0');
                end if;
                case to_integer(z_as) is
                    when 0      => f_a <= resize(z_c10, 20);
                    when 1      => f_a <= resize(s_g4(12 downto 3), 20);
                    when 2      => f_a <= resize(z_k4sq, 20);
                    when 3      => f_a <= resize(c_mean, 20);
                    when 4      => f_a <= s_csum(25 downto 6);
                    when 5      => f_a <= resize(z_rr, 20);
                    when 6      => f_a <= resize(c_akf, 20);
                    when 7      => f_a <= resize(z_l10, 20);
                    when 8      => f_a <= resize(z_t8, 20);
                    when 9      => f_a <= c_ipq;
                    when 11     => f_a <= resize(to_unsigned(65536, 17) - z_stg, 20);
                    when others => f_a <= resize(z_pm, 20);
                end case;
                case to_integer(z_bs) is
                    when 0      => f_b <= resize(z_c10, 20);
                    when 1      => f_b <= resize(s_g4(12 downto 3), 20);
                    when 2      => f_b <= resize(unsigned(v_e(11 downto 0)), 20);
                    when 3      => f_b <= resize(z_c2g, 20);
                    when 4      => f_b <= resize(unsigned(v_e(9 downto 0)), 20);
                    when 5      => f_b <= unsigned(v_e(19 downto 0));
                    when 6      => f_b <= resize(z_a8, 20);
                    when 7      => f_b <= resize(z_n6(5 downto 0), 20);
                    when 8      => f_b <= resize(to_unsigned(256, 9) - z_tl8, 20);
                    when 9      =>
                        case to_integer(c_mode) is
                            when 2      => f_b <= to_unsigned(26214, 20);
                            when 4      => f_b <= to_unsigned(69905, 20);
                            when others => f_b <= to_unsigned(83886, 20);
                        end case;
                    when 10     => f_b <= resize(unsigned(v_e(8 downto 0)), 20);
                    when 11     => f_b <= resize(c_akf, 20);
                    when 12     => f_b <= resize(c_akn, 20);
                    when 13     => f_b <= resize(unsigned(z_ew(31 downto 28)), 20);
                    when 15     => f_b <= resize(c_kg5, 20);
                    when others => f_b <= resize(unsigned(v_e(16 downto 0)), 20);
                end case;
            elsif z_ss >= 4 and z_ss < 24 then
                if f_b(0) = '1' then
                    v_h := ('0' & f_acc(39 downto 20)) + ('0' & f_a);
                else
                    v_h := '0' & f_acc(39 downto 20);
                end if;
                f_acc <= v_h & f_acc(19 downto 1);
                f_b <= '0' & f_b(19 downto 1);
            end if;
            -- captures (sub-step 24)
            v_w := f_acc;
            em_we <= '0';
            if z_run = '1' and z_ss = 24 then
                case to_integer(z_sl) is
                    when 0  => z_c2g <= v_w(19 downto 4);
                    when 1  => z_k4sq <= v_w(19 downto 10);
                    when 2  => c_g16 <= v_w(21 downto 10);
                    when 3  => if v_w(39 downto 26) /= 0 then c_mean <= (others => '1'); else c_mean <= v_w(25 downto 18); end if;
                    when 4  => c_mk <= v_w(12 downto 0);
                    when 5  =>
                        case to_integer(z_e(7 downto 6)) is
                            when 0      => c_dq <= v_w(38 downto 15);
                            when 1      => c_dq <= v_w(37 downto 14);
                            when others => c_dq <= v_w(36 downto 13);
                        end case;
                    when 6  => c_akf <= v_w(17 downto 8);
                    when 7  => c_akn <= v_w(15 downto 6);
                    when 8  =>
                        if c_mode /= 1 and c_mode /= 3 and c_mode /= 7 then c_lc8 <= (others => '0');
                        elsif v_w(39 downto 26) /= 0 then c_lc8 <= (others => '1');
                        else c_lc8 <= v_w(25 downto 18); end if;
                    when 9  => c_span <= v_w(15 downto 8);
                    when 10 =>
                        if c_mode = 6 then
                            z_off24 <= ((z_t8 - c_span) & x"0000") + shift_left(resize(c_ipq, 24), 9) - shift_left(resize(c_ipq, 24), 5);
                        else
                            case to_integer(c_mode) is
                                when 2      => z_off24 <= to_unsigned(16384, 24);
                                when 4      => z_off24 <= to_unsigned(32768, 24);
                                when others => z_off24 <= to_unsigned(0, 24);
                            end case;
                            case to_integer(z_e5(7 downto 6)) is
                                when 0      => c_ipq <= resize(v_w(39 downto 23), 20);
                                when 1      => c_ipq <= resize(v_w(39 downto 22), 20);
                                when others => c_ipq <= resize(v_w(39 downto 21), 20);
                            end case;
                        end if;
                    when 11 => c_p0 <= z_off24 - v_w(23 downto 0);
                    when others =>
                      if z_sl(7) = '1' then
                        em_we <= '1'; em_wa <= "01" & z_sl(5 downto 0); em_wd <= std_logic_vector(v_w(21 downto 6));
                      elsif z_sl(0) = '0' then
                        -- P16 = the phase base + (-stg) k (mod 2^16); the drifted position rel = base - 1/2 +- the drift
                        em_we <= '1'; em_wa <= "0011" & z_sl(4 downto 1); em_wd <= std_logic_vector(v_w(15 downto 0));
                        if c_open = '0' and z_ew(31 downto 28) = "0000" then v_s := (others => '0');
                        elsif z_ew(11) = '1' then v_s := -z_dr;
                        else v_s := z_dr; end if;
                        z_rel <= signed(resize(unsigned(z_ew(27 downto 12)), 18)) - 32768 + v_s;
                      else
                        if z_neg = '1' then em_wd <= std_logic_vector(resize(-signed('0' & v_w(30 downto 20)), 16));
                        else em_wd <= std_logic_vector(resize(signed('0' & v_w(30 downto 20)), 16)); end if;
                        em_we <= '1'; em_wa <= "0010" & z_sl(4 downto 1);
                      end if;
                end case;
            end if;
            -- plain laws after the captures (sub-step 25)
            if z_run = '1' and z_ss = 25 then
                case to_integer(z_sl) is
                    when 0  => z_t8 <= z_c2g(15 downto 8);
                    when 5  => if c_drive = '0' then c_dq <= '0' & c_dq(23 downto 1); end if;
                    when 9  =>
                        if c_mode = 6 then
                            c_ipq <= resize(shift_left(resize(c_span, 16), 6) + shift_left(resize(c_span, 16), 2) + resize(c_span(7 downto 2), 16), 20);
                        end if;
                    when others =>
                        if z_sl(7 downto 6) = "01" and z_sl(0) = '0' then
                            z_r15 <= shift_left(resize(z_rel, 23), 4) - resize(z_rel, 23);       -- 15 rel
                        end if;
                end case;
            end if;
            -- delay lines
            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            s_field_sr(0) <= data_in.field_n; s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_field_sr(i) <= s_field_sr(i - 1); s_gav_sr(i) <= s_gav_sr(i - 1);
            end loop;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- Table writer (after the sequencer): walks virtual cells v = X0 .. X0 + 1023 and writes {c2tab, lens x
    -- profile} at each mode cell's first virtual cell (a DDA of 1 / K per virtual cell)
    ---------------------------------------------------------------------------
    p_tw : process(clk)
        variable v_c  : unsigned(7 downto 0);
        variable v_f  : unsigned(3 downto 0);
        variable v_d  : unsigned(10 downto 0);
        variable v_x  : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            w_v1 <= '0';
            if s_zgo = '1' then
                w_run <= '0';
            elsif z_fin = '1' then
                w_run <= '1';
                w_ph <= c_p0; w_acc <= (others => '0'); w_prev <= (others => '1');
                w_v <= resize(c_x0, 11);
            elsif w_run = '1' then
                -- stage A: the cell's c2tab (the levels are fixed shifts of T8), the profile address, the write decision
                v_f := w_ph(15 downto 12);
                case to_integer(c_mode) is
                    when 2 =>
                        if w_ph(15) = '1' then v_c := shift_right(z_t8, 2); else v_c := z_t8; end if;
                    when 4 =>
                        if v_f = "0111" or v_f = "1000" then v_c := shift_right(z_t8, 4); else v_c := z_t8; end if;
                    when 5 =>
                        case to_integer(C_WL_GL(to_integer(w_ph(23 downto 16)))) is
                            when 0      => v_c := z_t8;
                            when 1      => v_c := z_t8 - shift_right(z_t8, 2);
                            when 2      => v_c := shift_right(z_t8, 1);
                            when others => v_c := shift_right(z_t8, 3);
                        end case;
                    when 6 =>
                        v_c := w_ph(23 downto 16);
                    when others =>
                        v_c := z_t8;
                end case;
                if v_c = 0 then v_c := to_unsigned(1, 8); end if;
                w_c1 <= v_c;
                v_x := abs(signed(resize(w_v & '1', 13)) - signed(resize(c_cx, 13)));
                if v_x(12 downto 10) /= "000" then r_bp_a <= (others => '1'); else r_bp_a <= unsigned(v_x(9 downto 2)); end if;
                if c_mode = 3 or c_mode = 7 then w_b1 <= "10"; elsif c_mode = 1 then w_b1 <= "01"; else w_b1 <= "00"; end if;
                w_a1 <= w_acc(25 downto 16);
                if w_acc(26 downto 16) /= w_prev and w_acc(26) = '0' then
                    w_v1 <= '1'; w_prev <= w_acc(26 downto 16);
                end if;
                -- advance
                w_acc <= w_acc + c_kinv;
                w_ph <= w_ph + resize(c_ipq, 24);
                w_v <= w_v + 1;
                if w_v = 1023 then w_run <= '0'; end if;
            end if;
            -- the line engine's profile reads (the writer runs in the zone only, before it)
            if w_run = '0' and l_st = 3 then r_bp_a <= l_bpa; end if;
            -- stage B ; stage C: write
            w_c2 <= w_c1; w_a2 <= w_a1; w_v2 <= w_v1; w_b2 <= w_b1;
            tb_we <= w_v2; tb_wa <= w_a2;
            case w_b2 is
                when "10"   => tb_wd <= std_logic_vector(w_c2) & std_logic_vector(r_bp_q);
                when "01"   => tb_wd <= std_logic_vector(w_c2) & x"FF";
                when others => tb_wd <= std_logic_vector(w_c2) & x"00";
            end case;
            w_r1 <= w_run; w_r2 <= w_r1; w_r3 <= w_r2;
            w_done <= w_r3 and not w_r2;
        end if;
    end process p_tw;

    ---------------------------------------------------------------------------
    -- Line engine: at each row start the NEXT row's decay (r_d - (r_d >> 4) x g16 >> 12) and lens / horizon factor
    -- (Lc8 x the profile at the row's virtual line); once in the zone for row 0
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_y  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            l_kz <= w_done;
            l_kr <= g_start and not s_zone;
            l_dz <= '0';
            case to_integer(l_st) is
                when 0 =>
                    if l_kz = '1' then
                        l_vl <= (others => '0'); l_st <= to_unsigned(1, 4);
                    elsif l_kr = '1' then
                        l_vl <= l_vl + resize(c_s8, 20); l_st <= to_unsigned(1, 4);
                    end if;
                when 1 =>
                    l_ma <= resize(r_d(16 downto 4), 24); l_mb <= c_g16; l_acc <= (others => '0'); l_it <= (others => '0');
                    l_ret <= to_unsigned(2, 4); l_st <= to_unsigned(15, 4);
                when 2 =>
                    l_dn <= r_d - resize(l_acc(23 downto 12), 17);
                    if c_mode = 3 then
                        v_y := abs(signed('0' & l_vl(18 downto 8)) - signed('0' & c_cy));
                    else
                        v_y := to_signed(1080, 12) - signed('0' & l_vl(18 downto 8));
                        if v_y < 0 then v_y := (others => '0'); end if;
                    end if;
                    if v_y(11 downto 10) /= "00" then l_bpa <= (others => '1'); else l_bpa <= unsigned(v_y(9 downto 2)); end if;
                    l_st <= to_unsigned(3, 4);
                when 3 => l_st <= to_unsigned(4, 4);                -- (p_tw sets the profile address)
                when 4 => l_st <= to_unsigned(5, 4);
                when 5 =>
                    l_ma <= resize(c_lc8, 24); l_acc <= (others => '0'); l_it <= (others => '0');
                    if c_mode = 7 then l_mb <= to_unsigned(255, 12); else l_mb <= resize(r_bp_q, 12); end if;
                    l_ret <= to_unsigned(6, 4); l_st <= to_unsigned(15, 4);
                when 6 =>
                    l_ltn <= l_acc(15 downto 8); l_dz <= '1'; l_st <= to_unsigned(0, 4);
                when 15 =>
                    -- the serial multiplier, 12 iterations
                    if l_mb(0) = '1' then l_acc <= l_acc + l_ma; end if;
                    l_ma <= l_ma(22 downto 0) & '0'; l_mb <= '0' & l_mb(11 downto 1);
                    l_it <= l_it + 1;
                    if l_it = 11 then l_st <= l_ret; end if;
                when others => l_st <= to_unsigned(0, 4);
            end case;
        end if;
    end process p_line;

    ---------------------------------------------------------------------------
    -- Rows: parity (bank), the zero-forcing of the first rows, the row's decay and lens factor, the scanner start
    ---------------------------------------------------------------------------
    p_row : process(clk)
    begin
        if rising_edge(clk) then
            r_end <= t_gh(12);                                   -- the ghost token writes its cell this clock
            sc_go <= r_end or (l_dz and s_zone);
            if s_zone = '1' then
                r_row <= (others => '0'); r_par <= '0'; r_fc <= '1'; r_fo <= '1';
                r_d <= to_unsigned(65536, 17); r_e <= (others => '0');
                if l_dz = '1' then r_lt <= l_ltn; end if;
            elsif r_end = '1' then
                r_row <= r_row + 1;
                r_par <= not r_par;
                r_fc  <= '0';
                if r_row = 1 then r_fo <= '0'; end if;
                r_d <= l_dn;
                r_lt <= l_ltn;
                r_e <= r_e + c_dq(23 downto 8);
            end if;
        end if;
    end process p_row;

    ---------------------------------------------------------------------------
    -- Generated avid (shell: parity-locked start 3/4 clocks after the source's avid rise, field-latched width)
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
    -- Source side (shell): oscillator (drifting triangle lattice) or camera luma ((Y >> 2) - 16), averaged over
    -- 8-pixel cells, each cell slewed down the screen (one pole per line, 1/16 .. 1/64 by mode; the first line of a
    -- field loads; the state lives in the cell store), then slewed across by two one-pole filters (1/16 per pixel).
    -- The camera luma of the beam pixel slows the medium (c2) and sets the display gain, AC-coupled (the field mean
    -- of the cell states is the threshold): the row's decay + (lum - mean) x K6 / 4, clamped 0 .. 511.
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_d : signed(12 downto 0);
        variable v_e : signed(12 downto 0);
        variable v_g : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            case to_integer(unsigned(s_tid)) is
                when 0 | 4 | 8 | 12 => s_oxs <= to_unsigned(204, 9);
                when 5 | 6 | 14     => s_oxs <= to_unsigned(153, 9);
                when others         => s_oxs <= to_unsigned(102, 9);
            end case;
            s_oys <= f_oys(s_tid);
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
            s_cf1 <= s_cfirst;
            -- 3: state += (cell average x 16 - state) >> vsh (the first line of the field loads)
            v_d := signed(resize(s_sum8 & '0', 13)) - signed(resize(s_old, 13));
            case to_integer(z_vsh) is
                when 4      => v_d := signed(resize(s_old, 13)) + shift_right(v_d, 4);
                when 5      => v_d := signed(resize(s_old, 13)) + shift_right(v_d, 5);
                when others => v_d := signed(resize(s_old, 13)) + shift_right(v_d, 6);
            end case;
            if s_cf1 = '1' then s_new <= s_sum8 & '0'; else s_new <= unsigned(v_d(11 downto 0)); end if;
            s_wcell <= s_fcell;
            s_f2    <= s_f1;
            -- 4: write; the field sum of the cell states (8-bit) for the mean
            s_lb_we <= s_f2;
            s_lb_wa <= s_wcell;
            s_lb_wd <= "0000" & std_logic_vector(s_new);
            if s_zone = '1' and s_zc = 2000 then
                s_csum <= (others => '0');
            elsif s_f2 = '1' then
                s_csum <= s_csum + resize(s_new(11 downto 4), 26);
            end if;
            -- pixel side: the cell stream, two slews across
            if s_cfirst = '1' then s_lv <= s_sum8 & '0'; else s_lv <= unsigned(s_lb_q(11 downto 0)); end if;
            v_e  := signed(resize(s_lv, 13)) - signed(resize(s_h1, 13));
            v_e  := signed(resize(s_h1, 13)) + shift_right(v_e, 4);
            s_h1 <= unsigned(v_e(11 downto 0));
            v_e  := signed(resize(s_h1, 13)) - signed(resize(s_h2, 13));
            v_e  := signed(resize(s_h2, 13)) + shift_right(v_e, 4);
            s_h2 <= unsigned(v_e(11 downto 0));
            s_l8 <= s_h2(11 downto 4);
            -- P = luma x K6; the display gain = the row's decay + (P - mean x K6) / 4
            s_pk <= s_l8 * c_kg5;
            v_g := resize(shift_right(signed('0' & s_pk) - signed('0' & c_mk), 2), 16) + signed(resize(r_d(16 downto 8), 16));
            if v_g < 0 then s_gain <= to_unsigned(0, 9);
            elsif v_g > 511 then s_gain <= to_unsigned(511, 9);
            else s_gain <= unsigned(v_g(8 downto 0)); end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- Beam: the cell DDA (one token per cell, plus a ghost token two clocks after the line)
    ---------------------------------------------------------------------------
    p_beam : process(clk)
        variable v_a : unsigned(16 downto 0);
        variable v_n : unsigned(10 downto 0);
        variable v_d : unsigned(10 downto 0);
        variable v_q : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            if g_start = '1' then
                b_acc <= (others => '0'); b_tk <= '1'; b_j <= (others => '0');
            elsif g_avid = '1' then
                v_a := resize(b_acc, 17) + c_inc;
                b_acc <= v_a(15 downto 0);
                b_tk  <= v_a(16);
            end if;
            -- the token (cell j = b_j) and its reads
            t_tk(2) <= '0'; t_gh(2) <= '0';
            if (g_avid = '1' and b_tk = '1') or (s_gav_sr(1) = '1' and s_gav_sr(0) = '0') then
                t_tk(2) <= '1';
                t_gh(2) <= not g_avid;
                if b_j = 0 then t_z0(2) <= '1'; else t_z0(2) <= '0'; end if;
                b_j <= b_j + 1;
                if r_par = '0' then
                    ua_ra <= b_j(9 downto 0); ub_ra <= b_j(9 downto 0) - 1;
                else
                    ua_ra <= b_j(9 downto 0) - 1; ub_ra <= b_j(9 downto 0);
                end if;
                tb_ra <= b_j(9 downto 0);
                e3_pk <= s_pk;
                e3_gn <= s_gain;
                -- sponge (Open walls): cell n = j - 1 within the band at either wall
                v_n := b_j - 1;
                if c_open = '1' and b_j /= 0 and (v_n < c_spw or v_n > c_spr) then e3_sh <= "001"; else e3_sh <= "000"; end if;
            end if;
            if g_avid = '1' and g_start = '0' then p_fr(2) <= b_acc(15 downto 14); else p_fr(2) <= "00"; end if;
            for i in 3 to 9 loop p_fr(i) <= p_fr(i - 1); end loop;
            for i in 3 to 12 loop
                t_tk(i) <= t_tk(i - 1); t_gh(i) <= t_gh(i - 1); t_z0(i) <= t_z0(i - 1);
            end loop;
        end if;
    end process p_beam;

    ---------------------------------------------------------------------------
    -- Engine (the token's read addresses are registered with t_tk(2); t_tk(k) is high k - 1 clocks after the
    -- issue).  Multiplier 1 is time-shared over the cell's two clocks: the display gain x s0 (token at 6), then
    -- c2_eff x the difference (token at 7)
    ---------------------------------------------------------------------------
    p_eng : process(clk)
        variable v_c  : signed(12 downto 0);
        variable v_d  : signed(16 downto 0);
        variable v_e  : signed(16 downto 0);
        variable v_v  : signed(15 downto 0);
        variable v_a1 : signed(13 downto 0);
        variable v_b1 : unsigned(9 downto 0);
        variable v_t  : signed(20 downto 0);
        variable v_s  : signed(19 downto 0);
        variable v_q13 : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            -- camera -> c2 product; the fabric copies of the reads (zero-forced on the first rows and the ghost)
            e4_lc <= e3_pk;
            e4_sh <= e3_sh; e4_gn <= e3_gn;
            if r_fc = '1' or t_gh(3) = '1' then e4_cur <= (others => '0');
            elsif r_par = '0' then e4_cur <= signed(ua_q); else e4_cur <= signed(ub_q); end if;
            if r_fo = '1' then e4_old <= (others => '0');
            elsif r_par = '0' then e4_old <= signed(ub_q); else e4_old <= signed(ua_q); end if;
            e4_c2t <= unsigned(tb_q(15 downto 8));
            e4_bx  <= unsigned(tb_q(7 downto 0));
            -- 5: the stencil shifts with the token; c2 = 4 c2tab - the camera; the lens; the floor
            if g_start = '1' then
                s0 <= (others => '0');
            elsif t_tk(4) = '1' then
                s0 <= e4_cur; s1 <= s0; e5_old <= e4_old;
                if c_osc = '1' then
                    v_c := signed(resize(e4_c2t & "00", 13)) - signed(resize(e4_lc(12 downto 3), 13));
                else
                    v_c := signed(resize(e4_c2t & "00", 13)) - signed(resize(e4_lc(12 downto 4), 13));
                end if;
                e5_c2a <= v_c(11 downto 0);
                e5_c2f <= resize(e4_c2t(7 downto 1), 10);
                v_q13 := r_lt * e4_bx(7 downto 3);
                e5_r   <= resize(v_q13(12 downto 3), 10);
                e5_sh <= e4_sh; e5_gn <= e4_gn;
            end if;
            -- 6: the difference >> 2, 2 u - u_old minus the sponge's velocity term, c2 - lens
            v_d := resize(s0, 17) - resize(s1, 17);
            v_e := resize(f_sat16(v_d), 17);
            e6_dq <= v_e(15 downto 2);
            if e5_sh(0) = '1' then e6_sv <= resize(shift_right(s1, 4), 13) - resize(shift_right(e5_old, 4), 13);
            else e6_sv <= (others => '0'); end if;
            e6_w2 <= shift_left(resize(s1, 18), 1) - resize(e5_old, 18);
            e6_c2b <= e5_c2a - signed(resize(e5_r, 12));
            e6_c2f <= e5_c2f;
            -- 7: 2 u - u_old minus the sponge term
            e7_w2 <= e6_w2 - resize(e6_sv, 18);
            -- the multiplier's operands, registered: the gain x u (token at 5), then c2_eff = max(c2 - lens, floor) x
            -- the difference (token at 6)
            if t_tk(5) = '1' then
                m1_a <= s0(15 downto 2); m1_b <= '0' & e5_gn;
            elsif t_tk(6) = '1' then
                m1_a <= e6_dq;
                if e6_c2b < signed(resize(e6_c2f, 12)) then m1_b <= e6_c2f; else m1_b <= unsigned(e6_c2b(9 downto 0)); end if;
            end if;
            m1_ph <= m1_a * signed('0' & m1_b(9 downto 5));
            m1_pl <= resize(m1_a * signed('0' & m1_b(4 downto 0)), 20);
            m1_s <= shift_left(resize(m1_ph, 25), 5) + resize(m1_pl, 25);
            e8_w2 <= e7_w2; e9_w2 <= e8_w2; e10_w2 <= e9_w2;
            -- 8: the gained s0 for the display
            if t_tk(8) = '1' then
                gs1 <= gs0;
                gs0 <= f_sat16(resize(shift_right(m1_s, 6), 17));
            end if;
            -- 9 -> 10: F from the flux product
            e10_f <= resize(shift_right(m1_s, 8), 17);
            -- 11: two partial sums (Open: no flux through the walls)
            e11_a1 <= resize(e10_w2, 20);
            if c_open = '1' and (t_z0(10) = '1' or t_gh(10) = '1') then
                e11_a2 <= resize(e10_src, 20) - resize(f_last, 20);
            else
                e11_a2 <= resize(e10_f, 20) - resize(f_last, 20) + resize(e10_src, 20);
            end if;
            if t_tk(10) = '1' then
                if c_open = '1' and (t_z0(10) = '1' or t_gh(10) = '1') then f_last <= (others => '0'); else f_last <= e10_f; end if;
            end if;
            -- 12: u' saturated
            v_s := e11_a1 + e11_a2;
            e12_un <= f_sat16(v_s);
            -- 13: write u' into the old bank at cell j - 1 (not for the first token of the line)
            ua_we <= '0'; ub_we <= '0';
            if g_start = '1' then w_n <= (others => '0'); end if;
            if t_tk(12) = '1' and t_z0(12) = '0' then
                u_wa <= w_n; w_n <= w_n + 1;
                u_wd <= std_logic_vector(e12_un);
                if r_par = '0' then ub_we <= '1'; else ua_we <= '1'; end if;
            end if;
        end if;
    end process p_eng;

    ---------------------------------------------------------------------------
    -- Source scanner: the sorted emitter table, one emitter in hand and the next prefetched; the footprint
    -- [1 2 1] / 4 of the emitter's F around its cell, for the token at stage 9 (cell n = j - 1).  It owns the
    -- emitter table's read port and lends it to the line engine between its own fetches
    ---------------------------------------------------------------------------
    p_scan : process(clk)
        variable v_k  : signed(11 downto 0);
        variable v_fr : unsigned(7 downto 0);
        variable v_g  : signed(16 downto 0);
        variable v_f  : unsigned(18 downto 0);
    begin
        if rising_edge(clk) then
            if sc_go = '1' then
                sc_st <= to_unsigned(1, 4); sc_r <= (others => '0'); sc_vn <= '0';
                sc_pc <= to_signed(-64, 11); sc_fc <= (others => '0');
            end if;
            case to_integer(sc_st) is
                when 1 => em_ra <= "0010" & sc_r; sc_st <= to_unsigned(2, 4);              -- cell of rank r
                when 2 => em_ra <= "0011" & sc_r; sc_st <= to_unsigned(3, 4);              -- its phase P16
                when 3 => sc_pn <= signed(em_q(10 downto 0)); sc_st <= to_unsigned(4, 4);
                when 4 =>
                    sc_p <= unsigned(em_q);
                    sc_k <= C_WL_EK(to_integer(c_open & sc_r));
                    sc_st <= to_unsigned(5, 4);
                when 5 =>
                    sc_q1 <= r_e + (sc_p & x"00");
                    if resize(sc_k, 5) = c_ni then sc_tn <= '1'; else sc_tn <= '0'; end if;
                    if resize(sc_k, 5) > c_ni then sc_mt <= '1'; else sc_mt <= '0'; end if;
                    sc_st <= to_unsigned(6, 4);
                when 6 =>
                    sc_q0 <= sc_q1 - c_dq(23 downto 8);
                    v_fr := sc_q1(15 downto 8);
                    if v_fr(5) = '0' then em_ra <= "01" & sc_tn & v_fr(4 downto 0); else em_ra <= "01" & sc_tn & not v_fr(4 downto 0); end if;
                    if c_drive = '1' then
                        if sc_q1(23 downto 16) /= sc_p(15 downto 8) and v_fr(7 downto 6) = "00" then sc_a1 <= '1'; else sc_a1 <= '0'; end if;
                        sc_s1 <= sc_q1(16);
                    else
                        if sc_q1(23 downto 16) = 0 and v_fr(7 downto 6) = "00" then sc_a1 <= '1'; else sc_a1 <= '0'; end if;
                        sc_s1 <= '0';
                    end if;
                    sc_st <= to_unsigned(7, 4);
                when 7 =>
                    v_fr := sc_q0(15 downto 8);
                    if v_fr(5) = '0' then em_ra <= "01" & sc_tn & v_fr(4 downto 0); else em_ra <= "01" & sc_tn & not v_fr(4 downto 0); end if;
                    if c_drive = '1' then
                        if sc_q0(23 downto 16) /= sc_p(15 downto 8) and v_fr(7 downto 6) = "00" and r_fc = '0' then sc_a0 <= '1'; else sc_a0 <= '0'; end if;
                        sc_s0 <= sc_q0(16);
                    else
                        if sc_q0(23 downto 16) = 0 and v_fr(7 downto 6) = "00" then sc_a0 <= '1'; else sc_a0 <= '0'; end if;
                        sc_s0 <= '0';
                    end if;
                    sc_st <= to_unsigned(8, 4);
                when 8 =>
                    if sc_a1 = '0' then sc_g1 <= (others => '0');
                    elsif sc_s1 = '1' then sc_g1 <= -signed('0' & em_q);
                    else sc_g1 <= signed('0' & em_q); end if;
                    sc_st <= to_unsigned(9, 4);
                when 9 =>
                    if sc_a0 = '0' then v_g := (others => '0');
                    elsif sc_s0 = '1' then v_g := -signed('0' & em_q);
                    else v_g := signed('0' & em_q); end if;
                    sc_fd <= sc_g1 - v_g;
                    sc_st <= to_unsigned(10, 4);
                when 10 =>
                    if sc_mt = '1' then sc_fn <= (others => '0'); else sc_fn <= resize(sc_fd, 16); end if;
                    sc_vn <= '1'; sc_st <= to_unsigned(0, 4);
                when others => null;
            end case;
            if g_start = '1' then sc_n <= to_signed(-1, 12); end if;
            if t_tk(9) = '1' then
                sc_n <= sc_n + 1;
                v_k := sc_n - resize(sc_pc, 12);
                e10_src <= (others => '0');
                if v_k > 1 and sc_vn = '1' then
                    sc_pc <= sc_pn; sc_fc <= sc_fn; sc_vn <= '0';
                    if sc_r /= 15 then sc_r <= sc_r + 1; sc_st <= to_unsigned(1, 4); end if;
                    v_k := sc_n - resize(sc_pn, 12);
                    if v_k = 0 then e10_src <= resize(shift_right(sc_fn, 1), 17);
                    elsif v_k = 1 or v_k = -1 then e10_src <= resize(shift_right(sc_fn, 2), 17); end if;
                elsif v_k = 0 then e10_src <= resize(shift_right(sc_fc, 1), 17);
                elsif v_k = 1 or v_k = -1 then e10_src <= resize(shift_right(sc_fc, 2), 17); end if;
            end if;
        end if;
    end process p_scan;

    ---------------------------------------------------------------------------
    -- Display path: the gained stencil interpolated at the pixel's quarter fraction, the palette level and sign,
    -- the palette (Amplitude / Contour x Sonar / Loom)
    ---------------------------------------------------------------------------
    p_disp : process(clk)
        variable v_d  : signed(16 downto 0);
        variable v_u  : signed(16 downto 0);
        variable v_a  : unsigned(15 downto 0);
    begin
        if rising_edge(clk) then
            -- 10: lerp(gs1, gs0, fraction / 4)
            v_d := resize(gs0, 17) - resize(gs1, 17);
            if p_fr(9)(1) = '1' then v_u := resize(gs1, 17) + shift_right(v_d, 1); else v_u := resize(gs1, 17); end if;
            d10_ud <= f_sat16(v_u);
            -- 11: level and sign
            v_d := abs(resize(d10_ud, 17));
            v_a := unsigned(v_d(15 downto 0));
            if v_a(15 downto 13) /= "000" then d11_l <= (others => '1'); else d11_l <= v_a(12 downto 7); end if;
            d11_sg <= d10_ud(15);
            -- 12: palette address ; 13: ROM (EBR) ; 14: the ground colour off the generated avid
            r_pal_a <= c_loom & c_cont & d11_sg & d11_l;
            if s_gav_sr(11) = '1' then
                s_y14 <= unsigned(r_pal_q(31 downto 22)); s_u14 <= unsigned(r_pal_q(21 downto 12)); s_v14 <= unsigned(r_pal_q(11 downto 2));
            elsif c_loom = '1' then
                s_y14 <= unsigned(C_WL_K1(31 downto 22)); s_u14 <= unsigned(C_WL_K1(21 downto 12)); s_v14 <= unsigned(C_WL_K1(11 downto 2));
            else
                s_y14 <= unsigned(C_WL_K0(31 downto 22)); s_u14 <= unsigned(C_WL_K0(21 downto 12)); s_v14 <= unsigned(C_WL_K0(11 downto 2));
            end if;
        end if;
    end process p_disp;

    ---------------------------------------------------------------------------
    -- Output conditioning (against the HD HDMI bars): [1 2 1] / 4 on Y, U and V (plain FIRs over the ground colour
    -- off the generated avid, no running sums), luma scaled toward black (13/16), and the blanking gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            s_ya <= s_y14; s_ua <= s_u14; s_va <= s_v14;
            s_yb <= s_ya; s_ub <= s_ua; s_vb <= s_va;
            -- 15: [1 2 1] / 4 (the palette luma is already scaled toward black: whites at 777)
            v_s := resize(s_y14, 12) + shift_left(resize(s_ya, 12), 1) + resize(s_yb, 12); s_y15 <= v_s(11 downto 2);
            v_s := resize(s_u14, 12) + shift_left(resize(s_ua, 12), 1) + resize(s_ub, 12); s_u15 <= v_s(11 downto 2);
            v_s := resize(s_v14, 12) + shift_left(resize(s_va, 12), 1) + resize(s_vb, 12); s_v15 <= v_s(11 downto 2);
            -- 16: blanking gate
            if s_gav_sr(C_LAT - 2) = '1' then
                s_y16 <= s_y15; s_u16 <= s_u15; s_v16 <= s_v15;
            else
                s_y16 <= to_unsigned(64, 10); s_u16 <= to_unsigned(512, 10); s_v16 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    s_io_align_in.y       <= std_logic_vector(s_y16);
    s_io_align_in.u       <= std_logic_vector(s_u16);
    s_io_align_in.v       <= std_logic_vector(s_v16);
    s_io_align_in.hsync_n <= s_hsync_sr(C_LAT - 1);
    s_io_align_in.vsync_n <= s_vsync_sr(C_LAT - 1);
    s_io_align_in.field_n <= s_field_sr(C_LAT - 1);
    s_io_align_in.avid    <= s_gav_sr(C_LAT - 1);

    -- IO-align pad: video and syncs delayed together, so only the total
    -- latency changes (15 -> 16).
    p_io_align_pad : process(clk)
    begin
        if rising_edge(clk) then
            s_io_align_pad(0) <= s_io_align_in;
        end if;
    end process p_io_align_pad;

    data_out <= s_io_align_pad(0);

end architecture worldline;
