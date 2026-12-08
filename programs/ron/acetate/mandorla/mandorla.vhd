-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Mandorla v0.1.0 -- Acetate: rings of coloured film discs round a centre disc, alternate rings turning opposite
-- ways.  At every lock (every ~4 s by default) they line up into the exact Flower of Life, and between locks the
-- petals shear into swirling rosettes.  Field (the default) carries the rings to the corners: the whole screen.
--
--   K1  Rings    3 .. 7 rings (stepped); in Field the disc pitch     K2  Taper   disc size from the centre to the rim
--   K3  Count    3 4 5 6 7 8 10 12-fold rings (stepped)              K4  Colour  Jewel / Dusk / Lotus / Lagoon
--   K5  Turn     bipolar speed and direction; the centre holds a lock K6  Camera  how far the picture deepens films
--   S7  Glide    eases Bloom, Taper and Camera                       S8  Look    Medallion / Field
--   S9  Blend    Gel / Light      S10 Edge  Clean / Leaded           S11 Source  Video / Osc (a wave from the centre)
--   P12 Bloom    disc size against the spacing: dots .. coins .. the Flower of Life (65 %) .. dense lace
--
-- Engine:
--   per field (vblank sequencer, one serial multiplier, a 512 x 16 ROM): the glides, the turn (eased half steps
--     with a hold at each lock, real time from the timing ID), sin / cos of the turn, the corner vectors of both
--     turn senses (exact base angles from the ROM, rotated) and their side steps into the geometry RAM; the ring
--     radii (Bloom x spacing x 2^(Taper e_k), capped), the band, the Field's last ring, the films' steps and
--     base depth, the camera's mean.
--   per line (mandorla_rings.vhd, the NEXT row while this one shows, into the idle bank of a two-bank buffer of
--     2-px cells): the walker steps ring to ring and disc to disc with adds, the disc pipeline finds each hit's
--     two crossings (one square root from a table) and its film (palette by position, depth from the camera grid
--     cell under the disc's centre); each hit = 4 cell read-modify-writes (both edges, split by 1/4 cell).
--   per pixel: cell sums (mod 256 a channel), Gel = 10^-d (light-table tint) or Light = 1 - 10^-2d, each cell on
--     its two pixels, the matrix, Leaded (a cell differing from its left neighbour, or its hash from the row
--     above's), output conditioning and the blanking gate (bouquet's shell: generated parity-locked avid,
--     one latency 20).
--   camera: luma of the source, 32-px column boxes (16 at SD) with a vertical one-pole, into a 64 x 32 grid of
--     4-bit cells; the mean over the field.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.mandorla_pkg.all;
use work.all;

architecture mandorla of program_top is
    constant C_LAT : integer := 20;   -- = processing_delay_clks (the syncs; the picture's own avid is av(C_AV))
    constant C_AV  : integer := 14;   -- generated avid (6 after the source's) + 14 = the source avid + 20

    attribute no_rw_check : boolean;

    type t_u10x3 is array (0 to 2) of unsigned(9 downto 0);
    type t_i7 is array (0 to 6) of integer;
    constant C_DY : t_i7 := (16, 32, 24, 72, 60, 36, 30);
    constant C_Y0 : t_i7 := (8, 16, 12, 36, 30, 18, 15);
    constant C_AL : t_i7 := (3, 2, 2, 1, 1, 1, 1);
    type t_i8 is array (0 to 7) of integer;
    constant C_CNT : t_i8 := (3, 4, 5, 6, 7, 8, 10, 12);
    constant C_SDKN : t_i8 := (12, 12, 12, 12, 12, 12, 12, 12);
    constant C_SDCAP : t_i8 := (4, 5, 6, 7, 6, 5, 4, 3);
    constant C_HDCAP : t_i8 := (7, 7, 7, 7, 7, 7, 7, 6);
    type t_gel is array (0 to 2) of integer range 0 to 15;
    constant C_GEL : t_gel := (1, 1, 3);
    constant C_INK_Y : unsigned(9 downto 0) := to_unsigned(112, 10);
    constant C_INK_U : unsigned(9 downto 0) := to_unsigned(515, 10);
    constant C_INK_V : unsigned(9 downto 0) := to_unsigned(520, 10);

    function f_add24(a, b : std_logic_vector(23 downto 0)) return std_logic_vector is
        variable r : std_logic_vector(23 downto 0);
    begin
        for ch in 0 to 2 loop
            r(8 * ch + 7 downto 8 * ch) := std_logic_vector(unsigned(a(8 * ch + 7 downto 8 * ch)) +
                                                            unsigned(b(8 * ch + 7 downto 8 * ch)));
        end loop;
        return r;
    end function;

    -- the part of a film edge in this cell (q = its 1/4-cell position): next cell (e q + 2) >> 2, this cell the
    -- rest; negated for the right edge
    function f_part(w : std_logic_vector(14 downto 0); q : unsigned(1 downto 0); nxt, ng : std_logic)
        return std_logic_vector is
        variable r : std_logic_vector(23 downto 0);
        variable e, p, w1, o : unsigned(7 downto 0);
    begin
        for ch in 0 to 2 loop
            e := "000" & unsigned(w(5 * ch + 4 downto 5 * ch));
            p := to_unsigned(2, 8);
            if q(0) = '1' then p := p + e; end if;
            if q(1) = '1' then p := p + shift_left(e, 1); end if;
            w1 := shift_right(p, 2);
            if nxt = '1' then o := w1; else o := e - w1; end if;
            if ng = '1' then o := to_unsigned(0, 8) - o; end if;
            r(8 * ch + 7 downto 8 * ch) := std_logic_vector(o);
        end loop;
        return r;
    end function;

    -- stepped knob: the label index at load (v < n), else n zones latched 8 counts inside (the ends at once)
    function f_zone(v : unsigned(9 downto 0); n : integer; prev : unsigned(2 downto 0)) return unsigned is
        variable p : unsigned(12 downto 0);
        variable lo : unsigned(9 downto 0);
    begin
        if v < n then return v(2 downto 0); end if;
        if v < 16 then return to_unsigned(0, 3); end if;
        if v > 1007 then return to_unsigned(n - 1, 3); end if;
        p := resize(v * to_unsigned(n, 4), 13);
        lo := p(9 downto 0);
        if lo >= 8 * n and lo <= 1023 - 8 * n then return p(12 downto 10); end if;
        return prev;
    end function;

    -- glide: ease by the difference >> 3 a field (Q3)
    function f_gl(g : unsigned(12 downto 0); v : std_logic_vector(9 downto 0)) return unsigned is
        variable d, r : signed(14 downto 0);
    begin
        d := signed(resize(unsigned(v) & "000", 15)) - signed(resize(g, 15));
        r := signed(resize(g, 15)) + shift_right(d, 3);
        return unsigned(r(12 downto 0));
    end function;

    constant C_HOLD : integer := 11796;                 -- 0.18 of a half step, Q16

    ---------------------------------------------------------------------------
    -- [A] timing / zone / width / rows
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_cls  : integer range 0 to 7 := 0;
    signal s_sd   : std_logic := '0';
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(11 downto 0) := (others => '0');
    signal s_avq, s_avr, s_avf : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- [A] generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(4 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_start : std_logic := '0';

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift := (others => '1');
    signal s_vsync_sr : t_bit_shift := (others => '1');
    signal av : std_logic_vector(0 to C_LAT) := (others => '0');

    -- [B] controls (field latched by the sequencer)
    signal q_fld, q_light, q_lead, q_osc, q_gl : std_logic := '0';
    signal z_k1 : unsigned(2 downto 0) := to_unsigned(4, 3);
    signal z_k3 : unsigned(2 downto 0) := to_unsigned(3, 3);
    signal z_k4 : unsigned(2 downto 0) := to_unsigned(0, 3);
    signal q_ik, q_ic, q_kk : unsigned(2 downto 0) := (others => '0');
    signal q_c    : unsigned(3 downto 0) := to_unsigned(6, 4);
    signal q_pal  : unsigned(1 downto 0) := (others => '0');
    signal q_kxc  : unsigned(1 downto 0) := (others => '0');
    signal q_hd   : std_logic := '1';
    signal gl_p12, gl_k2, gl_k6 : unsigned(12 downto 0) := (others => '0');   -- Q3

    -- [S] the field engine (microcoded accumulator machine; mandorla.py assembles its program)
    type t_me is (ME_HALT, ME_F0, ME_F1, ME_O0, ME_O1, ME_EX, ME_MUL, ME_SH, ME_MM);
    signal me_gt, me_lt : std_logic := '0';                          -- MIN / MAX: the compare, a clock ahead
    signal me_st  : t_me := ME_HALT;
    signal me_go  : std_logic := '0';
    signal me_pc, me_oa, me_x, me_ra : unsigned(9 downto 0) := (others => '0');
    signal me_ir, me_md, me_q : std_logic_vector(15 downto 0) := (others => '0');
    signal me_acc : signed(33 downto 0) := (others => '0');
    signal me_mc  : signed(17 downto 0) := (others => '0');            -- the multiplicand (|ACC| < 2^17)
    signal me_hi  : signed(18 downto 0) := (others => '0');
    signal me_lo  : unsigned(15 downto 0) := (others => '0');
    signal me_cnt : unsigned(4 downto 0) := (others => '0');
    signal me_we  : std_logic := '0';
    signal me_wa  : unsigned(9 downto 0) := (others => '0');
    signal me_wd  : std_logic_vector(15 downto 0) := (others => '0');
    signal me_mem : t_c_md_seq := C_MD_SEQ;
    attribute no_rw_check of me_mem : signal is true;
    signal q_k5   : unsigned(9 downto 0) := to_unsigned(751, 10);
    signal gw_we  : std_logic := '0';
    signal gw_a   : unsigned(7 downto 0) := (others => '0');
    signal gw_d   : std_logic_vector(15 downto 0) := (others => '0');
    signal f_seq_done : std_logic := '0';
    -- to the line engine (per field)
    signal le_c   : unsigned(3 downto 0) := to_unsigned(6, 4);
    signal le_kn  : unsigned(5 downto 0) := to_unsigned(7, 6);
    signal le_kk  : unsigned(2 downto 0) := to_unsigned(7, 3);
    signal le_ry, le_hx : unsigned(11 downto 0) := (others => '0');
    signal le_hw  : unsigned(10 downto 0) := to_unsigned(960, 11);
    signal le_rtab : std_logic_vector(103 downto 0) := (others => '0');
    signal le_fpa, le_fpb : unsigned(10 downto 0) := (others => '0');
    signal le_ost : unsigned(13 downto 0) := (others => '0');
    signal le_gain : unsigned(4 downto 0) := (others => '0');
    signal le_mean : unsigned(7 downto 0) := (others => '0');
    signal le_gb  : unsigned(5 downto 0) := to_unsigned(16, 6);
    signal le_pal : unsigned(2 downto 0) := (others => '0');
    signal le_cam, le_neg : std_logic := '1';

    -- [E] line kicks
    signal e_kick, e_lpar, e_k0 : std_logic := '0';
    signal e_y    : unsigned(14 downto 0) := (others => '0');        -- the row's y, vpx Q4
    signal e_yrow, e_dyc : signed(20 downto 0) := (others => '0');
    signal le_gra : unsigned(7 downto 0);
    signal le_grq : std_logic_vector(15 downto 0) := (others => '0');
    signal le_cba : unsigned(10 downto 0);
    signal le_cbq : std_logic_vector(3 downto 0) := (others => '0');
    signal le_dv, le_busy : std_logic;
    signal le_dxl, le_dxr : signed(15 downto 0);
    signal le_dw  : std_logic_vector(14 downto 0);
    type t_geo is array (0 to 255) of std_logic_vector(15 downto 0);
    signal geo    : t_geo := (others => (others => '0'));
    attribute no_rw_check of geo : signal is true;

    -- [C] camera
    type t_grid is array (0 to 2047) of std_logic_vector(3 downto 0);
    signal grid   : t_grid := (others => (others => '0'));
    attribute no_rw_check of grid : signal is true;
    type t_col is array (0 to 63) of unsigned(7 downto 0);
    signal colr   : t_col := (others => (others => '0'));
    attribute no_rw_check of colr : signal is true;
    signal ca_x   : unsigned(11 downto 0) := (others => '0');
    signal ca_hs  : unsigned(12 downto 0) := (others => '0');
    signal ca_end : std_logic := '0';
    signal ca_v1, ca_v2, ca_v3 : unsigned(7 downto 0) := (others => '0');
    signal ca_c1, ca_c2, ca_c3 : unsigned(5 downto 0) := (others => '0');
    signal ca_e2, ca_e3 : std_logic := '0';
    signal ca_rq  : unsigned(7 downto 0) := (others => '0');
    signal ca_we  : std_logic := '0';
    signal ca_wa  : unsigned(5 downto 0) := (others => '0');
    signal ca_wd  : unsigned(7 downto 0) := (others => '0');
    signal ca_y   : unsigned(14 downto 0) := (others => '0');
    signal ca_row : unsigned(4 downto 0) := (others => '0');
    signal ca_lst : std_logic := '0';                                   -- the line is its grid row's last
    signal ca_r1, ca_r2, ca_r3 : unsigned(4 downto 0) := (others => '0');
    signal ca_l1, ca_l2, ca_l3 : std_logic := '0';
    signal ca_sum, ca_msum : unsigned(23 downto 0) := (others => '0');
    signal gr_we  : std_logic := '0';
    signal gr_wa  : unsigned(10 downto 0) := (others => '0');
    signal gr_wd  : std_logic_vector(3 downto 0) := (others => '0');

    -- [D] deposits: a hit = 4 read-modify-writes (left cell, left + 1, right cell, right + 1)
    signal s_cl, s_cr : unsigned(9 downto 0) := (others => '0');
    signal s_fl, s_fr : unsigned(1 downto 0) := (others => '0');
    signal s_vl, s_vr : std_logic := '0';
    signal s_wf   : std_logic_vector(14 downto 0) := (others => '0');
    signal s_ph   : unsigned(1 downto 0) := (others => '0');
    signal s_run  : std_logic := '0';
    signal r1_v   : std_logic := '0';
    signal r1_a   : unsigned(9 downto 0) := (others => '0');
    signal r1_d   : std_logic_vector(23 downto 0) := (others => '0');
    signal u2_v, u3_v, u4_v, u5_v : std_logic := '0';
    signal u2_a, u3_a, u4_a, u5_a : unsigned(9 downto 0) := (others => '0');
    signal u2_d, u3_d : std_logic_vector(23 downto 0) := (others => '0');
    signal u_m1, u_m2, u_m3 : std_logic := '0';
    signal u_qf, u_wd, u_wd2, u_wd3 : std_logic_vector(23 downto 0) := (others => '0');
    signal u_we   : std_logic := '0';
    signal u_wa   : unsigned(9 downto 0) := (others => '0');
    -- the cell buffer: two line banks of 1024 cells (B G R x 8)
    type t_cell is array (0 to 1023) of std_logic_vector(23 downto 0);
    signal cb0, cb1 : t_cell := (others => (others => '0'));
    attribute no_rw_check of cb0 : signal is true;
    attribute no_rw_check of cb1 : signal is true;
    signal cb0_q, cb1_q : std_logic_vector(23 downto 0) := (others => '0');
    signal cb0_ra, cb1_ra, cb0_wa, cb1_wa : unsigned(9 downto 0);
    signal cb0_wd, cb1_wd : std_logic_vector(23 downto 0);
    signal cb0_we, cb1_we : std_logic;
    signal z_swe  : std_logic := '0';
    signal z_swa  : unsigned(9 downto 0) := (others => '0');

    -- [P] pixel path
    signal p_x    : unsigned(11 downto 0) := (others => '0');
    signal p_ra, p_ra2, p_ra3, p_ra4, p_ra5 : unsigned(9 downto 0) := (others => '0');
    signal p_par  : std_logic_vector(1 to 14) := (others => '0');
    signal p3_q   : std_logic_vector(23 downto 0) := (others => '0');
    signal p_cwe  : std_logic := '0';
    signal p_cwa  : unsigned(9 downto 0) := (others => '0');
    signal p_acc, p_vals, p_prev : std_logic_vector(23 downto 0) := (others => '0');
    signal p_top  : std_logic := '1';
    signal p5_ta  : t_u10x3 := (others => (others => '0'));
    signal p5_h   : std_logic_vector(3 downto 0) := (others => '0');
    signal p5_e   : std_logic := '0';
    signal p_ik   : std_logic := '0';
    signal p_ink  : std_logic_vector(6 to 10) := (others => '0');
    type t_ls is array (0 to 1023) of std_logic_vector(3 downto 0);
    signal ls     : t_ls := (others => (others => '0'));
    attribute no_rw_check of ls : signal is true;
    signal ls_q, ls_f : std_logic_vector(3 downto 0) := (others => '0');
    signal ls_ra, ls_wa : unsigned(9 downto 0) := (others => '0');
    signal ls_we  : std_logic := '0';
    signal ls_wd  : std_logic_vector(3 downto 0) := (others => '0');
    signal t0_a, t1_a : unsigned(7 downto 0);
    signal t0_q, t1_q : std_logic_vector(9 downto 0) := (others => '0');
    signal tf_r, tf_g : unsigned(9 downto 0) := (others => '0');
    signal p8_t   : t_u10x3 := (others => (others => '0'));
    signal p9_y1, p9_y2, p9_y3, p9_u1, p9_u2, p9_u3, p9_v1, p9_v2, p9_v3 : signed(19 downto 0) := (others => '0');
    signal p10_y, p10_u, p10_v : unsigned(9 downto 0) := (others => '0');
    signal s_y11, s_y13, s_y14 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u11, s_u13, s_u14, s_v11, s_v13, s_v14 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_d1, s_d2 : t_u10x3 := (others => (others => '0'));
begin

    ---------------------------------------------------------------------------
    -- memories (one write statement each; registered reads)
    ---------------------------------------------------------------------------
    p_geo : process(clk)
    begin
        if rising_edge(clk) then
            le_grq <= geo(to_integer(le_gra));
            if gw_we = '1' then geo(to_integer(gw_a)) <= gw_d; end if;
        end if;
    end process p_geo;

    p_grid : process(clk)
    begin
        if rising_edge(clk) then
            le_cbq <= grid(to_integer(le_cba));
            if gr_we = '1' then grid(to_integer(gr_wa)) <= gr_wd; end if;
        end if;
    end process p_grid;

    p_colr : process(clk)
    begin
        if rising_edge(clk) then
            ca_rq <= colr(to_integer(ca_c1));
            if ca_we = '1' then colr(to_integer(ca_wa)) <= ca_wd; end if;
        end if;
    end process p_colr;

    p_cb0 : process(clk)
    begin
        if rising_edge(clk) then
            cb0_q <= cb0(to_integer(cb0_ra));
            if cb0_we = '1' then cb0(to_integer(cb0_wa)) <= cb0_wd; end if;
        end if;
    end process p_cb0;

    p_cb1 : process(clk)
    begin
        if rising_edge(clk) then
            cb1_q <= cb1(to_integer(cb1_ra));
            if cb1_we = '1' then cb1(to_integer(cb1_wa)) <= cb1_wd; end if;
        end if;
    end process p_cb1;

    p_lsram : process(clk)
    begin
        if rising_edge(clk) then
            ls_q <= ls(to_integer(ls_ra));
            if ls_we = '1' then ls(to_integer(ls_wa)) <= ls_wd; end if;
        end if;
    end process p_lsram;

    p_exp0 : process(clk)
    begin
        if rising_edge(clk) then
            t0_q <= C_MD_EXP(to_integer(t0_a));
        end if;
    end process p_exp0;
    p_exp1 : process(clk)
    begin
        if rising_edge(clk) then
            t1_q <= C_MD_EXP(to_integer(t1_a));
        end if;
    end process p_exp1;

    ---------------------------------------------------------------------------
    -- [A] TIMING + [B] the stepped knobs
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_t : integer range 0 to 15;
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            v_t := to_integer(unsigned(s_tid));
            s_cls <= C_MD_TCLASS(v_t);
            if C_MD_TCLASS(v_t) >= 3 then s_sd <= '1'; else s_sd <= '0'; end if;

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
            s_avr <= data_in.avid and not s_avq;
            s_avf <= s_avq and not data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;
            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
            end if;

            z_k1 <= f_zone(unsigned(registers_in(0)), 5, z_k1);
            z_k3 <= f_zone(unsigned(registers_in(2)), 8, z_k3);
            z_k4 <= f_zone(unsigned(registers_in(3)), 4, z_k4);

            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
            end loop;
            av(1 to C_LAT) <= av(0 to C_LAT - 1);
        end if;
    end process p_ctrl;
    av(0) <= g_avid;

    ---------------------------------------------------------------------------
    -- [A] Generated avid (bouquet's: parity-locked, 6 clocks after the source's
    -- first avid sample, 7 on a line whose hsync parity differs)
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
            g_rsr <= g_rsr(3 downto 0) & '0';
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
    g_start <= '1' when (g_sel = '0' and g_rsr(3) = '1') or (g_sel = '1' and g_rsr(4) = '1') else '0';

    ---------------------------------------------------------------------------
    -- [B] the field's controls (latched at the zone start) and the glides
    ---------------------------------------------------------------------------
    p_fld : process(clk)
    begin
        if rising_edge(clk) then
            me_go <= s_zgo;
            if s_zgo = '1' then
                q_gl <= registers_in(6)(0);
                q_fld <= registers_in(6)(1);
                q_light <= registers_in(6)(2);
                q_lead <= registers_in(6)(3);
                q_osc <= registers_in(6)(4);
                q_k5 <= unsigned(registers_in(4));
                q_ic <= z_k3; q_c <= to_unsigned(C_CNT(to_integer(z_k3)), 4);
                if s_sd = '1' and to_integer(z_k1) + 3 > C_SDCAP(to_integer(z_k3)) then
                    q_ik <= to_unsigned(C_SDCAP(to_integer(z_k3)) - 3, 3);
                elsif s_cls = 2 and to_integer(z_k1) + 3 > C_HDCAP(to_integer(z_k3)) then
                    q_ik <= to_unsigned(C_HDCAP(to_integer(z_k3)) - 3, 3);
                else
                    q_ik <= z_k1;
                end if;
                q_pal <= z_k4(1 downto 0);
                if s_cls <= 1 then q_kxc <= "00"; elsif s_cls = 2 then q_kxc <= "01"; else q_kxc <= "10"; end if;
                if s_cls <= 2 then q_hd <= '1'; else q_hd <= '0'; end if;
                if registers_in(6)(0) = '0' then
                    gl_p12 <= unsigned(registers_in(7)) & "000";
                    gl_k2 <= unsigned(registers_in(1)) & "000";
                    gl_k6 <= unsigned(registers_in(5)) & "000";
                else
                    gl_p12 <= f_gl(gl_p12, registers_in(7));
                    gl_k2 <= f_gl(gl_k2, registers_in(1));
                    gl_k6 <= f_gl(gl_k6, registers_in(5));
                end if;
            end if;
            if me_go = '1' then
                le_c <= q_c; le_kk <= q_ik + 3;
                le_gain <= gl_k6(12 downto 8);
                le_pal <= q_light & q_pal;
                le_cam <= not q_osc;
                le_neg <= not q_light;
                le_hw <= s_w(11 downto 1);
            end if;
        end if;
    end process p_fld;

    ---------------------------------------------------------------------------
    -- [S] THE FIELD ENGINE: started at every vblank zone (PC = C_MD_PROG), runs to HALT.  Fetch: F0 the RAM
    -- reads, F1 the word (operand address = a + X for indexed ops); O0 / O1 the operand, registered; EX.
    -- MUL: 16 steps of a right-shifting adder; SHR / SHL: 4 or 1 bits a clock.
    ---------------------------------------------------------------------------
    p_memr : process(clk)
    begin
        if rising_edge(clk) then
            me_q <= me_mem(to_integer(me_ra));
            if me_we = '1' then me_mem(to_integer(me_wa)) <= me_wd; end if;
        end if;
    end process p_memr;

    p_me : process(clk)
        variable v_op  : integer range 0 to 15;
        variable v_ext : signed(33 downto 0);
        variable v_s   : signed(19 downto 0);
        variable v_in  : unsigned(15 downto 0);
        variable v_br  : boolean;
    begin
        if rising_edge(clk) then
            me_we <= '0';
            gw_we <= '0';
            v_op := to_integer(unsigned(me_ir(15 downto 12)));
            if me_ir(10) = '1' then v_ext := signed(resize(unsigned(me_md), 34));
            else v_ext := resize(signed(me_md), 34); end if;
            case me_st is
                when ME_HALT =>
                    if me_go = '1' then
                        me_ra <= to_unsigned(C_MD_PROG, 10); me_pc <= to_unsigned(C_MD_PROG, 10);
                        me_st <= ME_F0;
                    end if;
                when ME_F0 =>
                    me_st <= ME_F1;
                when ME_F1 =>
                    me_ir <= me_q;
                    me_pc <= me_pc + 1;
                    v_op := to_integer(unsigned(me_q(15 downto 12)));
                    if me_q(11) = '1' and (v_op <= 4 or v_op = 6) then
                        me_oa <= unsigned(me_q(9 downto 0)) + me_x;
                        me_ra <= unsigned(me_q(9 downto 0)) + me_x;
                    else
                        me_oa <= unsigned(me_q(9 downto 0));
                        me_ra <= unsigned(me_q(9 downto 0));
                    end if;
                    if v_op <= 5 or (v_op = 7 and me_q(11) = '0') then me_st <= ME_O0; else me_st <= ME_EX; end if;
                when ME_O0 =>
                    me_st <= ME_O1;
                when ME_O1 =>
                    me_md <= me_q;
                    me_st <= ME_EX;
                when ME_EX =>
                    me_ra <= me_pc;
                    me_st <= ME_F0;
                    case v_op is
                        when 0 => me_acc <= v_ext;
                        when 1 => me_acc <= me_acc + v_ext;
                        when 2 => me_acc <= me_acc - v_ext;
                        when 3 =>
                            if v_ext(33) = '1' then
                                me_mc <= -me_acc(17 downto 0); me_lo <= unsigned(-signed(me_md));
                            else
                                me_mc <= me_acc(17 downto 0); me_lo <= unsigned(me_md);
                            end if;
                            me_hi <= (others => '0'); me_cnt <= (others => '0');
                            me_st <= ME_MUL;
                        when 4 => me_acc <= me_acc and signed(resize(unsigned(me_md), 34));
                        when 5 =>
                            -- the 34-bit compare registers here, the select follows in ME_MM (timing)
                            if v_ext > me_acc then me_gt <= '1'; else me_gt <= '0'; end if;
                            if v_ext < me_acc then me_lt <= '1'; else me_lt <= '0'; end if;
                            me_ra <= me_pc; me_st <= ME_MM;
                        when 6 => me_we <= '1'; me_wa <= me_oa; me_wd <= std_logic_vector(me_acc(15 downto 0));
                        when 7 =>
                            if me_ir(11) = '1' then me_x <= unsigned(me_acc(9 downto 0));
                            else me_x <= unsigned(me_md(9 downto 0)); end if;
                        when 8 | 9 =>
                            me_cnt <= unsigned(me_ir(4 downto 0));
                            me_st <= ME_SH;
                        when 10 => me_acc <= -me_acc;
                        when 11 =>
                            case to_integer(unsigned(me_ir(3 downto 0))) is
                                when 0 => v_in := resize(q_ik, 16);
                                when 1 => v_in := resize(q_ic, 16);
                                when 2 => v_in := resize(q_c, 16);
                                when 3 => v_in := resize(q_k5, 16);
                                when 4 => v_in := resize(gl_p12(12 downto 3), 16);
                                when 5 => v_in := resize(gl_k2(12 downto 3), 16);
                                when 6 => v_in := resize(s_w(11 downto 1), 16);
                                when 7 => v_in := (0 => s_sd, others => '0');
                                when 8 => v_in := (0 => q_fld, others => '0');
                                when 9 => v_in := resize(q_kxc, 16);
                                when 10 => v_in := ca_msum(23 downto 8);
                                when 11 => v_in := resize(unsigned(s_tid), 16);
                                when others => v_in := to_unsigned(s_cls, 16);
                            end case;
                            me_acc <= signed(resize(v_in, 34));
                        when 12 =>
                            case to_integer(unsigned(me_ir(3 downto 0))) is
                                when 0 => le_rtab <= std_logic_vector(me_acc(12 downto 0)) & le_rtab(103 downto 13);
                                when 1 => le_ry <= unsigned(me_acc(11 downto 0));
                                when 2 => le_hx <= unsigned(me_acc(11 downto 0));
                                when 3 => le_kn <= unsigned(me_acc(5 downto 0));
                                when 4 => le_fpa <= unsigned(me_acc(10 downto 0));
                                when 5 => le_fpb <= unsigned(me_acc(10 downto 0));
                                when 6 => le_gb <= unsigned(me_acc(5 downto 0));
                                when 7 => le_mean <= unsigned(me_acc(7 downto 0));
                                when 8 => le_ost <= unsigned(me_acc(13 downto 0));
                                when 9 => gw_we <= '1'; gw_d <= std_logic_vector(me_acc(15 downto 0));
                                when 10 => gw_a <= unsigned(me_acc(7 downto 0));
                                when others => null;
                            end case;
                        when 13 =>
                            case me_ir(11 downto 10) is
                                when "00" => v_br := true;
                                when "01" => v_br := me_acc(33) = '1';
                                when "10" => v_br := me_acc = 0;
                                when others => v_br := me_acc /= 0;
                            end case;
                            if v_br then
                                me_pc <= unsigned(me_ir(9 downto 0)); me_ra <= unsigned(me_ir(9 downto 0));
                            end if;
                        when others => me_st <= ME_HALT;
                    end case;
                when ME_MUL =>
                    if me_lo(0) = '1' then v_s := resize(me_hi, 20) + resize(me_mc, 20); else v_s := resize(me_hi, 20); end if;
                    me_hi <= v_s(19 downto 1);
                    me_lo <= v_s(0) & me_lo(15 downto 1);
                    me_cnt <= me_cnt + 1;
                    if me_cnt = 15 then
                        me_acc <= v_s(18 downto 0) & signed(me_lo(15 downto 1));
                        me_ra <= me_pc; me_st <= ME_F0;
                    end if;
                when ME_MM =>
                    if (me_ir(11) = '1' and me_gt = '1') or (me_ir(11) = '0' and me_lt = '1') then
                        me_acc <= v_ext;
                    end if;
                    me_st <= ME_F0;
                when ME_SH =>
                    if me_cnt >= 4 then
                        if me_ir(12) = '0' then me_acc <= shift_right(me_acc, 4); else me_acc <= shift_left(me_acc, 4); end if;
                        me_cnt <= me_cnt - 4;
                    elsif me_cnt /= 0 then
                        if me_ir(12) = '0' then me_acc <= shift_right(me_acc, 1); else me_acc <= shift_left(me_acc, 1); end if;
                        me_cnt <= me_cnt - 1;
                    else
                        me_ra <= me_pc; me_st <= ME_F0;
                    end if;
            end case;
            if gw_we = '1' then gw_a <= gw_a + 1; end if;
            if me_st = ME_EX and v_op = 12 and me_ir(3 downto 0) = "1011" then f_seq_done <= '1';
            elsif s_zgo = '1' then f_seq_done <= '0'; end if;
        end if;
    end process p_me;

    ---------------------------------------------------------------------------
    -- [E] LINE KICKS: row 0 in the vblank once the sequencer is done and the sweep has cleared the banks; then
    -- every source avid rise kicks the next row (the banks swap).
    ---------------------------------------------------------------------------
    p_kick : process(clk)
        variable v_y : unsigned(14 downto 0);
    begin
        if rising_edge(clk) then
            e_kick <= '0';
            if s_zgo = '1' then
                e_k0 <= '1';
            end if;
            if e_k0 = '1' and f_seq_done = '1' and s_zc > 1100 then
                e_k0 <= '0';
                e_kick <= '1'; e_lpar <= '0';
                v_y := to_unsigned(C_Y0(s_cls), 15);
                e_y <= v_y;
            elsif s_avr = '1' and e_k0 = '0' then
                e_kick <= '1'; e_lpar <= not e_lpar;
                v_y := e_y + to_unsigned(C_DY(s_cls), 15);
                e_y <= v_y;
            else
                v_y := e_y;
            end if;
            e_yrow <= signed(resize(v_y & "000", 21));
            e_dyc <= signed(resize(v_y & "000", 21)) - to_signed(69120, 21);
        end if;
    end process p_kick;

    u_le : entity work.mandorla_le port map (
        clk => clk, i_c => le_c, i_kn => le_kn, i_kk => le_kk, i_ry => le_ry, i_hx => le_hx, i_hw => le_hw,
        i_rtab => le_rtab, i_fpa => le_fpa, i_fpb => le_fpb, i_osd => to_unsigned(16, 6),
        i_ost => le_ost(13 downto 8), i_cam => le_cam, i_gain => le_gain, i_mean => le_mean, i_neg => le_neg,
        i_gb => le_gb, i_hd => q_hd, i_kxc => q_kxc, i_pal => le_pal,
        i_kick => e_kick, i_dyc => e_dyc, i_yrow => e_yrow,
        o_gra => le_gra, i_grq => le_grq, o_cba => le_cba, i_cbq => le_cbq,
        o_dv => le_dv, o_dxl => le_dxl, o_dxr => le_dxr, o_dw => le_dw, o_busy => le_busy);

    ---------------------------------------------------------------------------
    -- [C] CAMERA: luma 0..255, 32-px column boxes (SD 16), a vertical one-pole per column (1 / 2^al a line), the
    -- column's value into the grid (row = the line's y >> 5) every line; the field's sum for the mean.
    ---------------------------------------------------------------------------
    p_cam : process(clk)
        variable v_l  : unsigned(9 downto 0);
        variable v_cv : unsigned(7 downto 0);
        variable v_dd : signed(9 downto 0);
        variable v_n  : signed(9 downto 0);
        variable v_y  : unsigned(14 downto 0);
    begin
        if rising_edge(clk) then
            if unsigned(data_in.y) > 64 then v_l := unsigned(data_in.y) - 64; else v_l := (others => '0'); end if;
            if v_l > 1019 then v_l := to_unsigned(1019, 10); end if;
            ca_end <= '0';
            if data_in.avid = '0' then
                ca_x <= (others => '0'); ca_hs <= (others => '0');
            else
                ca_x <= ca_x + 1;
                if (q_hd = '1' and ca_x(4 downto 0) = "11111") or (q_hd = '0' and ca_x(3 downto 0) = "1111") then
                    ca_end <= '1';
                    ca_hs <= (others => '0');
                    if q_hd = '1' then v_cv := resize(shift_right(ca_hs + v_l(9 downto 2), 5), 8);
                    else v_cv := resize(shift_right(ca_hs + v_l(9 downto 2), 4), 8); end if;
                    ca_v1 <= v_cv;
                    if q_hd = '1' then ca_c1 <= ca_x(10 downto 5); else ca_c1 <= ca_x(9 downto 4); end if;
                    ca_r1 <= ca_row; ca_l1 <= ca_lst;
                else
                    ca_hs <= ca_hs + v_l(9 downto 2);
                end if;
            end if;
            -- the column RAM: read at the column's end (ca_c1), data 2 clocks on, written back a clock later
            ca_e2 <= ca_end; ca_e3 <= ca_e2;
            ca_v2 <= ca_v1; ca_v3 <= ca_v2; ca_c2 <= ca_c1; ca_c3 <= ca_c2;
            ca_r2 <= ca_r1; ca_r3 <= ca_r2; ca_l2 <= ca_l1; ca_l3 <= ca_l2;
            v_dd := signed(resize(ca_v3, 10)) - signed(resize(ca_rq, 10));
            v_n := signed(resize(ca_rq, 10)) + shift_right(v_dd, C_AL(s_cls));
            ca_we <= ca_e3;
            ca_wa <= ca_c3;
            ca_wd <= unsigned(v_n(7 downto 0));
            -- the grid row is written once, on its band's last line: a disc reads one value for its whole
            -- height (last field's until the raster finishes the row), never the one-pole part-way down
            gr_we <= ca_e3 and ca_l3;
            gr_wa <= ca_r3 & ca_c3;
            gr_wd <= std_logic_vector(v_n(7 downto 4));
            if ca_e3 = '1' then ca_sum <= ca_sum + ca_v3; end if;
            -- the line's y (vpx Q4) and grid row
            if s_zgo = '1' then
                ca_msum <= ca_sum; ca_sum <= (others => '0');
                v_y := to_unsigned(C_Y0(s_cls), 15);
                ca_y <= v_y;
            elsif s_avf = '1' then
                v_y := ca_y + to_unsigned(C_DY(s_cls), 15);
                ca_y <= v_y;
            else
                v_y := ca_y;
            end if;
            if v_y(14) = '1' then ca_row <= (others => '1'); else ca_row <= v_y(13 downto 9); end if;
            if v_y(14) = '0' and resize(v_y(8 downto 0), 10) + to_unsigned(C_DY(s_cls), 10) >= 512 then
                ca_lst <= '1';
            else
                ca_lst <= '0';
            end if;
        end if;
    end process p_cam;

    ---------------------------------------------------------------------------
    -- [D] DEPOSITS: latch the hit, then 4 read-modify-write issues; the RMW
    -- (1 address, 2 EBR, 3 fabric + sum with forwarding from the 3 before, 4 write)
    ---------------------------------------------------------------------------
    p_dep : process(clk)
        variable v_nxt, v_ng, v_ok : std_logic;
        variable v_c : unsigned(9 downto 0);
        variable v_q : unsigned(1 downto 0);
        variable v_sel : std_logic_vector(23 downto 0);
    begin
        if rising_edge(clk) then
            if le_dv = '1' then
                s_run <= '1'; s_ph <= "00"; s_wf <= le_dw;
                if le_dxl(15) = '1' then s_cl <= (others => '0'); s_fl <= "00";
                else s_cl <= unsigned(le_dxl(12 downto 3)); s_fl <= unsigned(le_dxl(2 downto 1)); end if;
                if le_dxl(15) = '0' and le_dxl(14 downto 13) /= "00" then s_vl <= '0'; else s_vl <= '1'; end if;
                if le_dxr(15) = '1' then s_cr <= (others => '0'); s_fr <= "00";
                else s_cr <= unsigned(le_dxr(12 downto 3)); s_fr <= unsigned(le_dxr(2 downto 1)); end if;
                if le_dxr(15) = '0' and le_dxr(14 downto 13) /= "00" then s_vr <= '0'; else s_vr <= '1'; end if;
            elsif s_run = '1' then
                s_ph <= s_ph + 1;
                if s_ph = 3 then s_run <= '0'; end if;
            end if;
            v_nxt := s_ph(0); v_ng := s_ph(1);
            if s_ph(1) = '0' then v_c := s_cl; v_q := s_fl; v_ok := s_vl;
            else v_c := s_cr; v_q := s_fr; v_ok := s_vr; end if;
            if v_nxt = '1' and v_c = 1023 then v_ok := '0'; end if;
            r1_v <= s_run and v_ok;
            if v_nxt = '1' then r1_a <= v_c + 1; else r1_a <= v_c; end if;
            r1_d <= f_part(s_wf, v_q, v_nxt, v_ng);

            u2_v <= r1_v; u2_a <= r1_a; u2_d <= r1_d;
            u3_v <= u2_v; u3_a <= u2_a; u3_d <= u2_d;
            if e_lpar = '0' then u_qf <= cb0_q; else u_qf <= cb1_q; end if;
            u4_v <= u3_v; u4_a <= u3_a; u5_v <= u4_v; u5_a <= u4_a;
            if u2_v = '1' and u3_v = '1' and u2_a = u3_a then u_m1 <= '1'; else u_m1 <= '0'; end if;
            if u2_v = '1' and u4_v = '1' and u2_a = u4_a then u_m2 <= '1'; else u_m2 <= '0'; end if;
            if u2_v = '1' and u5_v = '1' and u2_a = u5_a then u_m3 <= '1'; else u_m3 <= '0'; end if;
            if u_m1 = '1' then v_sel := u_wd; elsif u_m2 = '1' then v_sel := u_wd2;
            elsif u_m3 = '1' then v_sel := u_wd3; else v_sel := u_qf; end if;
            u_we <= u3_v; u_wd2 <= u_wd; u_wd3 <= u_wd2;
            if u3_v = '1' then u_wa <= u3_a; u_wd <= f_add24(v_sel, u3_d); end if;

            -- the zone sweep clears both banks
            if s_zone = '1' and s_zc >= 8 and s_zc < 1032 then z_swe <= '1'; else z_swe <= '0'; end if;
            z_swa <= resize(s_zc - 8, 10);
        end if;
    end process p_dep;

    cb0_ra <= r1_a when e_lpar = '0' else p_ra;
    cb1_ra <= r1_a when e_lpar = '1' else p_ra;
    cb0_wa <= z_swa when z_swe = '1' else u_wa when e_lpar = '0' else p_cwa;
    cb1_wa <= z_swa when z_swe = '1' else u_wa when e_lpar = '1' else p_cwa;
    cb0_wd <= (others => '0') when z_swe = '1' or e_lpar = '1' else u_wd;
    cb1_wd <= (others => '0') when z_swe = '1' or e_lpar = '0' else u_wd;
    cb0_we <= '1' when z_swe = '1' else u_we when e_lpar = '0' else p_cwe;
    cb1_we <= '1' when z_swe = '1' else u_we when e_lpar = '1' else p_cwe;

    ---------------------------------------------------------------------------
    -- [P] PIXEL PATH (stage k = av(k)): 0 column; 1 cell address; 2 EBR; 3 fabric (the cell is cleared);
    -- 4 the cell's sum; 5 wrap -> 0, the table index, hash, keyer; 6 table (two copies: R G, then B);
    -- 7 / 8 the cell's T; 9 / 10 matrix (Light inverts on the way in); 11 ink, film or black
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_sum : std_logic_vector(23 downto 0);
        variable v_ch  : unsigned(7 downto 0);
        variable v_i   : unsigned(8 downto 0);
        variable v_tn  : t_u10x3;
        variable v_c   : t_u10x3;
        variable v_r, v_g, v_bb : signed(19 downto 0);
        variable v_y, v_u, v_v : signed(19 downto 0);
    begin
        if rising_edge(clk) then
            if g_start = '1' then
                p_x <= (others => '0');
            elsif g_avid = '1' then
                p_x <= p_x + 1;
            end if;
            p_ra <= p_x(10 downto 1);
            p_ra2 <= p_ra; p_ra3 <= p_ra2; p_ra4 <= p_ra3; p_ra5 <= p_ra4;
            p_par(1) <= p_x(0);
            for k in 2 to 14 loop p_par(k) <= p_par(k - 1); end loop;
            if e_lpar = '0' then p3_q <= cb1_q; else p3_q <= cb0_q; end if;
            -- the clear (the cell's first pixel, stage 3)
            p_cwe <= av(2) and not p_par(2);
            p_cwa <= p_ra2;
            if s_zgo = '1' then p_top <= '1'; elsif s_avf = '1' then p_top <= '0'; end if;

            -- 3 -> 4: the running sum
            v_sum := f_add24(p_acc, p3_q);
            if g_start = '1' then
                p_acc <= (others => '0'); p_vals <= (others => '0');
            elsif av(3) = '1' and p_par(3) = '0' then
                p_acc <= v_sum;
                p_vals <= v_sum;
                p_prev <= p_vals;
            end if;

            -- 4 -> 5: wrapped negatives (>= 248) to 0, the table index (Gel: + the tint; Light: 2 S); the hash;
            -- the left-neighbour test
            for ch in 0 to 2 loop
                v_ch := unsigned(p_vals(8 * ch + 7 downto 8 * ch));
                if v_ch >= 248 then v_ch := (others => '0'); end if;
                if q_light = '0' then
                    v_i := resize(v_ch, 9) + to_unsigned(C_GEL(ch), 9);
                else
                    v_i := shift_left(resize(v_ch, 9), 1);
                end if;
                if v_i(8) = '1' then p5_ta(ch) <= to_unsigned(255, 10); else p5_ta(ch) <= resize(v_i(7 downto 0), 10); end if;
            end loop;
            p5_h <= p_vals(3 downto 0) xor p_vals(11 downto 8) xor p_vals(19 downto 16);
            if p_vals /= p_prev then p5_e <= '1'; else p5_e <= '0'; end if;
            ls_ra <= p_ra2;
            ls_f <= ls_q;
            -- 5 -> 6: the keyline (a changed cell, not right after an inked one; or the row above's hash differs)
            if p_par(5) = '0' then
                if av(5) = '1' and ((p5_e = '1' and p_ik = '0') or (p_top = '0' and p5_h /= ls_f)) then
                    p_ik <= '1'; p_ink(6) <= '1';
                else
                    p_ik <= '0'; p_ink(6) <= '0';
                end if;
            end if;
            for k in 7 to 10 loop p_ink(k) <= p_ink(k - 1); end loop;
            ls_we <= av(5) and not p_par(5);
            ls_wa <= p_ra5;
            ls_wd <= p5_h;
            -- 6 -> 7: R and G of the cell (its first pixel); 7 -> 8: the cell's T (B straight from the table)
            if p_par(6) = '0' then tf_r <= unsigned(t0_q); tf_g <= unsigned(t1_q); end if;
            v_tn(0) := tf_r; v_tn(1) := tf_g; v_tn(2) := unsigned(t0_q);
            if p_par(7) = '0' then p8_t <= v_tn; end if;
            -- 8 -> 9: Light: 1023 - T; the matrix (bouquet's two-term coefficients; U = Cr, V = Cb)
            for ch in 0 to 2 loop
                v_c(ch) := p8_t(ch) xor (9 downto 0 => q_light);
            end loop;
            v_r := signed(resize(v_c(0), 20)); v_g := signed(resize(v_c(1), 20)); v_bb := signed(resize(v_c(2), 20));
            p9_y1 <= shift_left(v_r, 6);
            p9_y2 <= shift_left(v_g, 7) + 16384;
            p9_y3 <= shift_left(v_bb, 4) + shift_left(v_bb, 3);
            v_r := signed(resize(v_c(0)(9 downto 2), 20)); v_g := signed(resize(v_c(1)(9 downto 2), 20));
            v_bb := signed(resize(v_c(2)(9 downto 2), 20));
            p9_u1 <= shift_left(v_r, 7) - shift_left(v_r, 4) + 32768;
            p9_u2 <= shift_left(v_g, 6) + shift_left(v_g, 5);
            p9_u3 <= shift_left(v_bb, 4);
            p9_v1 <= shift_left(v_r, 5);
            p9_v2 <= shift_left(v_g, 6) + shift_left(v_g, 4);
            p9_v3 <= shift_left(v_bb, 7) - shift_left(v_bb, 4) + 32768;
            v_y := p9_y1 + p9_y2 + p9_y3;
            v_u := p9_u1 - p9_u2 - p9_u3;
            v_v := p9_v3 - p9_v1 - p9_v2;
            p10_y <= unsigned(v_y(17 downto 8));
            p10_u <= unsigned(v_u(15 downto 6));
            p10_v <= unsigned(v_v(15 downto 6));
            -- 10 -> 11: ink or film; black outside the generated avid
            if av(10) = '0' then
                s_y11 <= to_unsigned(64, 10); s_u11 <= to_unsigned(512, 10); s_v11 <= to_unsigned(512, 10);
            elsif q_lead = '1' and p_ink(10) = '1' then
                s_y11 <= C_INK_Y; s_u11 <= C_INK_U; s_v11 <= C_INK_V;
            else
                s_y11 <= p10_y; s_u11 <= p10_u; s_v11 <= p10_v;
            end if;
        end if;
    end process p_pix;
    t0_a <= p5_ta(0)(7 downto 0) when p_par(5) = '0' else p5_ta(2)(7 downto 0);
    t1_a <= p5_ta(1)(7 downto 0);

    ---------------------------------------------------------------------------
    -- [F] Output conditioning (bouquet's / damier's): [1 2 1]/4 on Y, U and V, luma 13/16 above black, the
    -- blanking gate.  13 filter, 14 luma scale and gate = out.
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_d1(0) <= s_y11; s_d1(1) <= s_u11; s_d1(2) <= s_v11;
            s_d2 <= s_d1;
            v_s := resize(s_y11, 12) + shift_left(resize(s_d1(0), 12), 1) + resize(s_d2(0), 12);
            s_y13 <= v_s(11 downto 2);
            v_s := resize(s_u11, 12) + shift_left(resize(s_d1(1), 12), 1) + resize(s_d2(1), 12);
            s_u13 <= v_s(11 downto 2);
            v_s := resize(s_v11, 12) + shift_left(resize(s_d1(2), 12), 1) + resize(s_d2(2), 12);
            s_v13 <= v_s(11 downto 2);
            if s_y13 > 64 then v_dl := s_y13 - 64; else v_dl := (others => '0'); end if;
            if av(C_AV - 1) = '1' then
                s_y14 <= s_y13 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
                s_u14 <= s_u13; s_v14 <= s_v13;
            else
                s_y14 <= to_unsigned(64, 10); s_u14 <= to_unsigned(512, 10); s_v14 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y14);
    data_out.u       <= std_logic_vector(s_u14);
    data_out.v       <= std_logic_vector(s_v14);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= data_in.field_n;
    data_out.avid    <= av(C_AV);

end architecture mandorla;
