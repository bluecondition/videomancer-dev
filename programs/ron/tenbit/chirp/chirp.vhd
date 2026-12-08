-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Chirp v0.1.0 (Tenbit) -- gravitational waves from two merging black holes.
--
-- Two black holes circle ever faster; the waves they send out are a two-armed spiral of strain (retarded time:
-- a point at radius r sees the binary as it was r / c ago) that shakes a grid laid across the orbital plane, seen
-- in perspective. The grid is drawn where the strain pushes it sideways; the ground takes the strain's colour
-- (side warm / cold, size the brightness, emitted frequency the temperature); the horizons are shadow discs with
-- photon rings (no lens: cut for fit); a scope along the bottom draws the waveform.
--
--   K1  Mode     Binary, Neutron stars, Extreme mass ratio, Triple, Lab, Background, Precessing, Flyby
--   K2  Mass ratio   equal masses .. 1:10            K3  Grid    grid pitch: a few big cells .. a fine mesh
--   K4  Strain   straight lines .. half a cell of push  K5  View    straight down .. a grazing look
--   K6  Camera   how far the subject delays the waves (half a cycle at 100 %, with a bright seam)
--   S7  Palette  Ember / Aurora     S8  Grid  Grid / Rings     S9  Tint  On / Off     S10 Scope  On / Off
--   S11 Source   Video / Osc        P12 MERGER  the binary's life: early inspiral .. merger and ringdown
--
-- Engine
--   per field : a microcoded engine (16-bit words, 37-bit accumulator, serial 18 x 18 multiply and 17-bit divide,
--               normalise, a 3-deep call stack, a table interpolator) runs the binary's physics: the radius table
--               (128 entries over log r: retarded orbital phase, phase step, strain, push, frequency) into the
--               idle bank, the scope trace, and the field's constants into its register file; at the next zone
--               after it halts, the constants are copied out and the bank swaps.
--   per line  : the engine's LINE routine (a line request): T = N / den (the floor's reciprocal), X0, dX, Y, the grid's
--               y, the AA gradients (|Y|, dX, dY through the pixel log unit in hblank), the far fade, the
--               scope band, the horizons' rows, the Background wave's start and step.
--   per pixel : X DDA -> log2|X| -> u = log2|X| - log2|Y| -> g / theta (log-domain polar) -> log2 r, phi ->
--               radius table (interpolated phase) -> psi = 2 Phi - 2 phi (+ camera) -> shape, push (exp2 of
--               log sums) -> pushed grid coordinates -> line coverage (log distance - log gradient, AA ROM);
--               horizons: a square DDA of d^2 - R^2 per window; palette (side, frequency, brightness) and the
--               line colour; one max-weight mix (grid / seam / horizon / scope trace).
-- Output conditioning: [1 2 1]/4 on Y, U, V, luma 13/16, blanking gate; generated avid (parity-locked); the
-- syncs C_LAT + 4 clocks (the picture's first column is the frame's).  Colours in the hardware convention.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.chirp_pkg.all;
use work.all;

architecture chirp of program_top is
    constant C_LAT : integer := 48;   -- generated avid -> output avid (the picture rides with it; co at @45)
    constant C_SO  : integer := C_LAT + 4;

    ---------------------------------------------------------------------------
    -- per-timing tables
    ---------------------------------------------------------------------------
    function f_vy(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(1138, 11);
            when 4          => return to_unsigned(576, 11);
            when 8          => return to_unsigned(960, 11);
            when 12         => return to_unsigned(480, 11);
            when 5 | 6 | 14 => return to_unsigned(384, 11);
            when 1 | 2 | 10 => return to_unsigned(512, 11);
            when others     => return to_unsigned(256, 11);
        end case;
    end function;
    function f_vx(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(4, 3);
            when 5 | 6 | 14     => return to_unsigned(3, 3);
            when others         => return to_unsigned(2, 3);
        end case;
    end function;
    -- field period in 1/64 of a 60 Hz field (the engine's motion step)
    function f_dt(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 8 | 12 | 5 | 1 => return to_unsigned(77, 8);
            when 3 | 9          => return to_unsigned(160, 8);
            when 7 | 13         => return to_unsigned(128, 8);
            when 11             => return to_unsigned(154, 8);
            when others         => return to_unsigned(64, 8);
        end case;
    end function;

    ---------------------------------------------------------------------------
    -- bit helpers
    ---------------------------------------------------------------------------
    -- index of the highest set bit (0 for 0)
    function f_msb(v : unsigned) return unsigned is
        variable x : unsigned(v'length - 1 downto 0);
        variable n : integer range 0 to 31 := 0;
    begin
        x := v;
        for i in 0 to v'length - 1 loop
            if x(i) = '1' then n := i; end if;
        end loop;
        return to_unsigned(n, 5);
    end function;
    -- the three bits below bit n of v (zeros below bit 0)
    function f_m3(v : unsigned; n : unsigned(4 downto 0)) return unsigned is
        variable x : unsigned(v'length + 2 downto 0);
        variable r : unsigned(2 downto 0) := "000";
    begin
        x := v & "000";
        for i in 0 to v'length - 1 loop
            if to_integer(n) = i then r := x(i + 2 downto i); end if;
        end loop;
        return r;
    end function;
    -- 2^(v / 16) in Q10 (low 10 bits): mantissa 1.m, shift sh = min(v >> 4 + 3, 6)
    function f_exp10(m : std_logic_vector(6 downto 0); sh : signed(5 downto 0)) return unsigned is
        variable mm : unsigned(7 downto 0);
        variable x  : unsigned(23 downto 0);
    begin
        if sh < -8 then
            return to_unsigned(0, 10);
        end if;
        mm := '1' & unsigned(m);
        x := shift_left(resize(mm, 24), to_integer(sh) + 8);
        return x(17 downto 8);
    end function;

    attribute no_rw_check : boolean;

    ---------------------------------------------------------------------------
    -- memories
    ---------------------------------------------------------------------------
    -- radius table: bank & entry (2 x 128) x {G 9, dG 8, H 5, L_P 7, f 3}
    type t_rt is array (0 to 255) of std_logic_vector(31 downto 0);
    signal rt_ram : t_rt := (others => (others => '0'));
    attribute no_rw_check of rt_ram : signal is true;
    signal rt_we  : std_logic := '0';
    signal rt_wa, rt_ra : unsigned(7 downto 0) := (others => '0');
    signal rt_wd  : std_logic_vector(31 downto 0) := (others => '0');
    signal rt_q, rt_f : std_logic_vector(31 downto 0) := (others => '0');
    -- scope trace: one word per 8 px (y in 1/8 line); writes held off the read clocks. One bank of W / 8 + 2
    -- entries at HD and 720p (written before the band is drawn); at SD (a run spans fields there) two banks
    -- of 128, written idle and shown with the radius table's bank
    type t_sc is array (0 to 255) of std_logic_vector(15 downto 0);
    signal sc_ram : t_sc := (others => (others => '0'));
    attribute no_rw_check of sc_ram : signal is true;
    signal sc_we  : std_logic := '0';
    signal sc_wa  : unsigned(7 downto 0) := (others => '0');
    signal sc_wd  : std_logic_vector(15 downto 0) := (others => '0');
    signal sc_re  : std_logic;
    signal sc_ra  : unsigned(7 downto 0);
    signal sc_rj  : unsigned(7 downto 0);
    signal sc_ra7 : std_logic;
    signal s_scb  : std_logic := '0';     -- SD: the scope's two banks
    signal sc_q   : std_logic_vector(15 downto 0) := (others => '0');
    -- camera cell store (12-bit state per 8-px cell)
    type t_cs is array (0 to 255) of std_logic_vector(15 downto 0);
    signal cs_ram : t_cs := (others => x"0000");
    attribute no_rw_check of cs_ram : signal is true;
    signal cs_we  : std_logic := '0';
    signal cs_wa, cs_ra : unsigned(7 downto 0) := (others => '0');
    signal cs_wd, cs_q : std_logic_vector(15 downto 0) := x"0000";
    -- sync delay ring: hsync, vsync, field, generated avid
    type t_sr is array (0 to 255) of std_logic_vector(3 downto 0);
    signal sr_ram : t_sr := (others => "1110");
    attribute no_rw_check of sr_ram : signal is true;
    signal sr_wp  : unsigned(7 downto 0) := (others => '0');
    signal sr_rp  : unsigned(7 downto 0) := to_unsigned(256 - (C_LAT - 2), 8);
    signal sr_wd  : std_logic_vector(3 downto 0);
    signal sr_q, r_sync : std_logic_vector(3 downto 0) := "1110";
    -- pixel delay rings: written every clock at the sync ring's address, read D - 2 entries back (D clocks of
    -- delay at the fabric copy): R1 @14 -> @24 {x >= y, |u|, g, slant}, R2 @28 -> @39 {brightness, f, side,
    -- seam}, R3 @9 -> @13 {the larger log}; R4 @18 -> @23 at the block RAM's own register (read D - 1 back)
    -- {H, L_P, f}
    type t_rg is array (0 to 255) of std_logic_vector(15 downto 0);
    signal rg1_ram, rg2_ram, rg3_ram, rg4_ram : t_rg := (others => (others => '0'));
    attribute no_rw_check of rg1_ram : signal is true;
    attribute no_rw_check of rg2_ram : signal is true;
    attribute no_rw_check of rg3_ram : signal is true;
    attribute no_rw_check of rg4_ram : signal is true;
    signal rg1_rp  : unsigned(7 downto 0) := to_unsigned(256 - 8, 8);
    signal rg2_rp  : unsigned(7 downto 0) := to_unsigned(256 - 9, 8);
    signal rg3_rp  : unsigned(7 downto 0) := to_unsigned(256 - 2, 8);
    signal rg4_rp  : unsigned(7 downto 0) := to_unsigned(256 - 4, 8);
    signal rg1_wd, rg2_wd, rg3_wd, rg4_wd : std_logic_vector(15 downto 0);
    signal rg1_q, rg2_q, rg3_q, rg4_q, rg1_f, rg2_f, rg3_f : std_logic_vector(15 downto 0) := (others => '0');
    signal p40_seam : std_logic := '0';
    type t_so is array (1 to C_SO - C_LAT) of std_logic_vector(3 downto 1);
    signal r_so   : t_so := (others => "111");
    -- engine register file (256 x 32): registers 0 .. 191, output slots 192 + n
    signal rf_ram : t_c_rfi := C_RFI;
    attribute no_rw_check of rf_ram : signal is true;
    signal rf_re, rf_we : std_logic;
    signal rf_ra, rf_wa : unsigned(7 downto 0);
    signal rf_wd  : std_logic_vector(31 downto 0);
    signal rf_q   : std_logic_vector(31 downto 0) := (others => '0');

    -- ROM ports
    signal lg_a, gt_a, ps_a : unsigned(7 downto 0) := (others => '0');
    signal lg_q, lg_f : std_logic_vector(11 downto 0) := (others => '0');
    signal gt_q, gt_f : std_logic_vector(31 downto 0) := (others => '0');
    signal ps_q, ps_f : std_logic_vector(15 downto 0) := (others => '0');
    signal aa_a   : unsigned(9 downto 0) := (others => '0');
    signal aa_q, aa_f : std_logic_vector(3 downto 0) := (others => '0');
    signal pal_a  : unsigned(8 downto 0) := (others => '0');
    signal pal_q, pal_f : std_logic_vector(23 downto 0) := (others => '0');
    signal ft_adr : unsigned(7 downto 0) := (others => '0');
    signal ft_q   : std_logic_vector(15 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- timing, zone, controls
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vy   : unsigned(10 downto 0) := to_unsigned(256, 11);
    signal s_vx   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_dt   : unsigned(7 downto 0) := to_unsigned(64, 8);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_fc   : unsigned(3 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal s_mode : unsigned(2 downto 0) := (others => '0');
    signal s_pal, s_rng, s_tint, s_scope, s_osc : std_logic := '0';

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(11 downto 0) := (others => '0');
    signal g_start : std_logic := '0';
    type t_gsr is array (0 to 63) of std_logic;
    signal s_gav_sr : t_gsr := (others => '0');     -- s_gav_sr(k) = generated avid k + 1 clocks back (= avid @k+1)
    signal sv_first : std_logic_vector(1 to 63);    -- the line's first pixel is at stage k now

    ---------------------------------------------------------------------------
    -- per-field engine
    ---------------------------------------------------------------------------
    constant OP_LD   : std_logic_vector(3 downto 0) := x"0";
    constant OP_ADD  : std_logic_vector(3 downto 0) := x"1";
    constant OP_SUB  : std_logic_vector(3 downto 0) := x"2";
    constant OP_MUL  : std_logic_vector(3 downto 0) := x"3";
    constant OP_LDI  : std_logic_vector(3 downto 0) := x"4";
    constant OP_ADDI : std_logic_vector(3 downto 0) := x"5";
    constant OP_DIV  : std_logic_vector(3 downto 0) := x"6";
    constant OP_MULI : std_logic_vector(3 downto 0) := x"7";
    constant OP_ST   : std_logic_vector(3 downto 0) := x"8";
    constant OP_IN   : std_logic_vector(3 downto 0) := x"9";
    constant OP_OUT  : std_logic_vector(3 downto 0) := x"A";
    constant OP_MIN  : std_logic_vector(3 downto 0) := x"B";
    constant OP_SKIP : std_logic_vector(3 downto 0) := x"C";
    constant OP_JMP  : std_logic_vector(3 downto 0) := x"D";
    constant OP_CALL : std_logic_vector(3 downto 0) := x"E";
    constant OP_SPC  : std_logic_vector(3 downto 0) := x"F";
    signal e_run   : std_logic := '0';
    signal e_done  : std_logic := '1';     -- halted (or not yet started): the zone may copy and restart
    signal e_ph    : unsigned(1 downto 0) := "11";
    signal e_pc    : unsigned(10 downto 0) := (others => '0');
    type t_stk is array (0 to 2) of unsigned(10 downto 0);
    signal e_stk   : t_stk := (others => (others => '0'));
    signal e_ir0, e_ir1 : std_logic_vector(15 downto 0) := x"F100";
    signal e_hi    : std_logic := '0';
    signal e_ir    : std_logic_vector(15 downto 0);
    signal e_irf   : std_logic_vector(15 downto 0) := x"F100";
    signal x_mul, x_shr, x_nrm, x_halt, x_out, x_st, x_min, x_max0 : std_logic := '0';
    signal x_cz, x_ci : std_logic := '0';
    signal x_ash, x_clrh : std_logic := '0';                          -- the adder's A: acc / 2; MUL's 1st step
    signal e_dclr, e_dint, e_dri : std_logic := '0';                  -- decoded a clock early (phase 00)
    signal x_bm   : std_logic_vector(1 downto 0) := "00";          -- the adder's B: 0, b, not b, acc
    signal e_az   : std_logic := '0';                                -- acc = 0, a clock late (for SKIP)
    signal x_nr, x_nl : std_logic := '0';                             -- NORM's next step: right / left
    signal x_div, x_dph : std_logic := '0';
    signal x_cq   : std_logic := '0';                                -- carry-in = not acc's sign (DIV's shift)
    -- an OUT's target, decoded in phase 01: ADR TG TD TH TL TF TW SC HSEL RX RRDY, (11) a register-file slot
    signal x_oa    : std_logic_vector(0 to 11) := (others => '0');
    signal w_slow  : unsigned(15 downto 0) := (others => '0');   -- the slow IN sources, selected a phase early
    signal x_mph   : unsigned(1 downto 0) := "00";
    -- line routines: requests (frame at each zone, line after each record is read), the routine running,
    -- the record ready, the last zone swapped (IN SWP); the engine stands still while the copies read the file
    signal e_freq, e_lreq, e_inl, e_rrdy, e_swp : std_logic := '0';
    signal e_frz : std_logic;
    signal lc_rd : std_logic := '0';     -- the line record's copy reads the file (steps 48 .. 59), registered
    signal e_acc, e_b : signed(36 downto 0) := (others => '0');
    signal e_cnt   : unsigned(4 downto 0) := (others => '0');
    signal e_nc    : signed(6 downto 0) := (others => '0');
    signal e_nfl   : unsigned(1 downto 0) := "01";
    signal e_nf    : unsigned(1 downto 0) := "00";
    signal e_wd    : unsigned(2 downto 0) := (others => '0');
    signal w_in    : unsigned(15 downto 0);
    signal e_hsel  : std_logic := '0';
    signal e_bank  : std_logic := '0';     -- the displayed table bank
    signal e_tp    : unsigned(6 downto 0) := (others => '0');
    signal e_sp    : unsigned(7 downto 0) := (others => '0');
    signal tw_g    : std_logic_vector(8 downto 0) := (others => '0');
    signal tw_d    : std_logic_vector(7 downto 0) := (others => '0');
    signal tw_h    : std_logic_vector(4 downto 0) := (others => '0');
    signal tw_l    : std_logic_vector(6 downto 0) := (others => '0');
    signal tw_f    : std_logic_vector(2 downto 0) := (others => '0');
    signal sc_pend : std_logic := '0';
    signal sc_pa   : unsigned(7 downto 0) := (others => '0');
    signal sc_pd   : std_logic_vector(15 downto 0) := (others => '0');
    -- table interpolator: ri = T[i] + ((T[i + 1] - T[i]) f) >> 9 (f 9 bits; 9 serial steps)
    signal rx_st   : unsigned(3 downto 0) := (others => '0');
    signal rx_busy : std_logic := '0';
    signal rx_ia   : unsigned(7 downto 0) := (others => '0');
    signal rx_fr   : unsigned(8 downto 0) := (others => '0');
    signal rx_t0   : unsigned(15 downto 0) := (others => '0');
    signal rx_d    : signed(16 downto 0) := (others => '0');
    signal rx_h    : signed(17 downto 0) := (others => '0');
    signal rx_ri   : unsigned(15 downto 0) := (others => '0');
    -- copy of the field's constants out of the register file
    signal cp_run  : std_logic := '0';
    signal cp_i, cp_i1 : unsigned(3 downto 0) := (others => '0');
    signal cp_v1   : std_logic := '0';
    signal cp_ra   : unsigned(7 downto 0);
    signal z_prime : std_logic := '0';     -- the line engine's zone passes are due

    -- the field's constants
    signal c_roff  : signed(15 downto 0) := (others => '0');
    signal c_csl   : signed(17 downto 0) := (others => '0');
    signal c_camk  : unsigned(13 downto 0) := (others => '0');
    signal c_flg   : std_logic_vector(3 downto 0) := (others => '0');
    signal c_obx   : signed(12 downto 0) := (others => '0');
    type t_h12 is array (0 to 1) of unsigned(11 downto 0);
    type t_h13 is array (0 to 1) of unsigned(12 downto 0);
    type t_s17 is array (0 to 1) of signed(16 downto 0);
    type t_hs  is array (0 to 1) of std_logic_vector(5 downto 0);
    signal c_hw    : t_h12 := (others => (others => '1'));        -- the horizons' window start (real px)
    signal c_v2s   : t_h13 := (others => (others => '0'));        -- the DDA's second difference 2 vx^2 P2
    signal c_he    : t_s17 := (others => (others => '0'));        -- its first step
    signal c_hs    : t_hs := (others => (others => '0'));
    signal c_sc4   : unsigned(3 downto 0) := (others => '0');   -- seam weight
    signal c_pal   : std_logic := '0';

    ---------------------------------------------------------------------------
    -- the line record's copy (from 16 clocks before the end of the line before; once at the zone)
    ---------------------------------------------------------------------------
    signal le_c    : unsigned(6 downto 0) := (others => '0');       -- 0 idle, else the step (1 .. 104)
    signal s_wk    : unsigned(11 downto 0) := (others => '0');      -- the line's pixel count 16 clocks before its end
    -- this line's values (written in the hblank before it)
    signal dg_xg0  : unsigned(19 downto 0) := (others => '0');
    signal dg_ly   : unsigned(16 downto 0) := (others => '0');
    signal dg_hx, dg_hy : unsigned(7 downto 0) := (others => '0');
    signal dg_yn, dg_sky, dg_grat, dg_on, dg_band : std_logic := '0';
    signal dg_ylo  : unsigned(9 downto 0) := (others => '0');
    signal dg_f16b : unsigned(4 downto 0) := (others => '0');
    signal dg_oay  : unsigned(9 downto 0) := (others => '0');
    signal dg_l16  : unsigned(14 downto 0) := (others => '0');
    type t_s19 is array (0 to 1) of signed(18 downto 0);
    signal dg_t0   : t_s19 := (others => (others => '0'));          -- the horizons' t at the window start
    signal dg_hon  : std_logic_vector(0 to 1) := "00";
    signal dg_bsp  : unsigned(23 downto 0) := (others => '0');
    signal inj_on  : std_logic;
    signal inj_v   : unsigned(21 downto 0);

    ---------------------------------------------------------------------------
    -- pixel pipeline (pK_ = the value for the pixel at stage K)
    ---------------------------------------------------------------------------
    signal xr      : signed(33 downto 0) := (others => '0');
    signal xcd     : unsigned(22 downto 0) := (others => '0');
    signal xg      : unsigned(19 downto 0) := (others => '0');
    signal p1_ax   : unsigned(21 downto 0) := (others => '0');
    signal p2_m    : unsigned(21 downto 0) := (others => '0');
    signal p2_s    : unsigned(4 downto 0) := (others => '0');
    signal p3_v    : unsigned(21 downto 0) := (others => '0');
    signal p3_sl   : unsigned(2 downto 0) := (others => '0');
    type t_u5a is array (2 to 6) of unsigned(4 downto 0);
    signal p_e     : t_u5a := (others => (others => '0'));          -- exponent (= msb)
    signal p_z     : std_logic_vector(2 to 6) := (others => '0');
    signal p_xn    : std_logic_vector(1 to 14) := (others => '0');
    signal p4_f, p5_f : unsigned(2 downto 0) := (others => '0');
    signal p4_li   : unsigned(3 downto 0) := (others => '0');
    signal p5_ls   : unsigned(4 downto 0) := (others => '0');
    signal p6_lp   : unsigned(7 downto 0) := (others => '0');
    signal p7_L    : unsigned(16 downto 0) := (others => '0');
    signal p8_d    : signed(17 downto 0) := (others => '0');
    signal p8_L    : unsigned(16 downto 0) := (others => '0');
    signal p8_si   : unsigned(5 downto 0) := (others => '0');
    type t_u17a is array (9 to 9) of unsigned(16 downto 0);
    signal p_mx    : t_u17a := (others => (others => '0'));
    signal p_ge    : std_logic_vector(9 to 13) := (others => '0');
    type t_u3a is array (9 to 11) of unsigned(2 downto 0);
    signal p_gf    : t_u3a := (others => (others => '0'));
    type t_u7e is array (9 to 13) of unsigned(6 downto 0);
    signal p_ua    : t_u7e := (others => (others => '0'));          -- |u| in 1/16 octave (<= 127)
    type t_u4f is array (9 to 31) of unsigned(3 downto 0);
    signal p_sl    : t_u4f := (others => (others => '0'));          -- slant S(L + CSL), 1/4 octave (<= 15)
    signal p12_pg  : unsigned(7 downto 0) := (others => '0');
    signal p12_g, p12_t, p13_g, p13_t : unsigned(10 downto 0) := (others => '0');
    signal p14_lr  : unsigned(17 downto 0) := (others => '0');
    signal p14_a   : unsigned(12 downto 0) := (others => '0');
    signal p15_phi : unsigned(13 downto 0) := (others => '0');
    signal p15_q7  : signed(17 downto 0) := (others => '0');
    type t_u14a is array (16 to 18) of unsigned(13 downto 0);
    signal p_phi   : t_u14a := (others => (others => '0'));
    type t_slv12a is array (14 to 14) of std_logic_vector(11 downto 0);
    signal p_at    : t_slv12a := (others => (others => '0'));       -- x >= y, |u|, g (4 bits)
    signal p25_gu  : unsigned(7 downto 0) := (others => '0');
    signal p25_g2  : unsigned(3 downto 0) := (others => '0');
    signal p25_ge  : std_logic := '0';
    type t_u7a is array (16 to 18) of unsigned(6 downto 0);
    signal p_fr    : t_u7a := (others => (others => '0'));
    signal p19_pm  : unsigned(13 downto 0) := (others => '0');
    signal p19_g   : unsigned(13 downto 0) := (others => '0');
    type t_u7b is array (24 to 24) of unsigned(4 downto 0);
    signal p_h7    : t_u7b := (others => (others => '0'));
    type t_s8a is array (24 to 24) of signed(7 downto 0);
    signal p_lp88  : t_s8a := (others => (others => '0'));
    type t_u3b is array (24 to 28) of unsigned(2 downto 0);
    signal p_f3    : t_u3b := (others => (others => '0'));
    signal p20_g   : unsigned(13 downto 0) := (others => '0');
    signal p21_p1, p21_p2 : unsigned(13 downto 0) := (others => '0');
    signal p_sgn   : std_logic_vector(19 to 27) := (others => '0');  -- sin phi < 0
    signal p_cgn   : std_logic_vector(19 to 27) := (others => '0');  -- cos phi < 0
    signal p22_bi  : unsigned(4 downto 0) := (others => '0');
    type t_slv12 is array (23 to 24) of std_logic_vector(11 downto 0);
    signal p_bw    : t_slv12 := (others => (others => '0'));
    signal p25_a   : unsigned(9 downto 0) := (others => '0');
    signal p25_ep  : signed(9 downto 0) := (others => '0');
    signal p25_b4  : unsigned(4 downto 0) := (others => '0');
    signal p_cneg  : std_logic_vector(25 to 28) := (others => '0');
    signal p_sneg  : std_logic_vector(25 to 27) := (others => '0');
    signal p26_a4  : unsigned(3 downto 0) := (others => '0');
    signal p26_b4  : unsigned(4 downto 0) := (others => '0');
    type t_s10a is array (1 to 2) of signed(9 downto 0);
    signal p26_e   : t_s10a := (others => (others => '0'));
    type t_slv7 is array (1 to 2) of std_logic_vector(6 downto 0);
    signal p27_m   : t_slv7 := (others => (others => '0'));
    type t_s6a is array (1 to 2) of signed(5 downto 0);
    signal p27_sh  : t_s6a := (others => (others => '0'));
    signal p27_a4b : unsigned(3 downto 0) := (others => '0');
    type t_u10a is array (1 to 2) of unsigned(9 downto 0);
    signal p28_m   : t_u10a := (others => (others => '0'));
    signal p28_ng  : std_logic_vector(1 to 2) := (others => '0');
    type t_u4b is array (28 to 28) of unsigned(3 downto 0);
    signal p_a4f   : t_u4b := (others => (others => '0'));
    signal p29_gx, p29_gy : unsigned(9 downto 0) := (others => '0');
    -- grid AA
    signal p30_dx, p30_dy, p31_dx, p31_dy : unsigned(9 downto 0) := (others => '0');
    signal p31_ex, p31_ey : unsigned(4 downto 0) := (others => '0');
    signal p32_lx, p32_ly : unsigned(6 downto 0) := (others => '0');
    signal p32_sx  : unsigned(8 downto 0) := (others => '0');
    signal p33_ax, p33_ay : signed(9 downto 0) := (others => '0');
    signal p33_lxi, p33_lyi : unsigned(3 downto 0) := (others => '0');
    signal p33_lg  : unsigned(8 downto 0) := (others => '0');
    signal p34_dl  : signed(9 downto 0) := (others => '0');
    signal p34_lgi, p34_mi, p34_lri : unsigned(3 downto 0) := (others => '0');
    type t_u10b is array (35 to 36) of unsigned(9 downto 0);
    signal p_gaa   : t_u10b := (others => (others => '0'));
    type t_u4c is array (35 to 38) of unsigned(3 downto 0);
    signal p_mi    : t_u4c := (others => (others => '0'));
    type t_u4d is array (35 to 36) of unsigned(3 downto 0);
    signal p_lri   : t_u4d := (others => (others => '0'));
    type t_u9a is array (34 to 35) of unsigned(8 downto 0);
    signal p_lgm   : t_u9a := (others => (others => '0'));
    -- rings: a 16-gon distance from the node, |r - R|
    signal p31_mx, p31_mn : unsigned(8 downto 0) := (others => '0');
    signal p32_c1, p32_c2, p32_c3 : unsigned(9 downto 0) := (others => '0');
    signal p33_dr  : signed(10 downto 0) := (others => '0');
    signal p34_ar  : unsigned(9 downto 0) := (others => '0');
    signal p34_er  : unsigned(4 downto 0) := (others => '0');
    signal p35_ld  : unsigned(7 downto 0) := (others => '0');
    signal p36_rd  : signed(9 downto 0) := (others => '0');
    -- coverage and colour
    signal p38_mean, p39_mean : unsigned(3 downto 0) := (others => '0');
    signal p40_covf : unsigned(3 downto 0) := (others => '0');
    signal p40_k5, p41_k5 : unsigned(4 downto 0) := (others => '0');
    signal p40_sky, p41_sky, p42_sky : std_logic := '0';
    signal p41_w, p42_w : unsigned(3 downto 0) := (others => '0');
    signal p41_sel, p42_sel : unsigned(2 downto 0) := (others => '0');   -- 0 line, 1 seam, 2 shadow, 3 ring, 4 star, 5 scope
    type t_s9c is array (0 to 2) of signed(8 downto 0);
    type t_u8c is array (0 to 2) of unsigned(7 downto 0);
    type t_s11c is array (1 to 2) of signed(10 downto 0);
    signal p43_d   : t_s9c := (others => (others => '0'));
    signal p43_g, p44_g : t_u8c := (others => (others => '0'));
    signal p43_w5  : unsigned(4 downto 0) := (others => '0');
    signal p43_wq  : unsigned(1 downto 0) := (others => '0');
    signal p44_py  : signed(13 downto 0) := (others => '0');
    signal p44_pc  : t_s11c := (others => (others => '0'));
    signal co_y    : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal co_u, co_v : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- Background: the crossing plane wave's phase (Q24 turns), a DDA at @20
    signal bacc    : unsigned(23 downto 0) := (others => '0');

    -- horizons

    type t_s8b is array (0 to 1) of signed(7 downto 0);
    signal h_col   : unsigned(11 downto 0) := (others => '0');
    signal h_on    : std_logic_vector(0 to 1) := "00";
    signal h_t     : t_s19 := (others => (others => '0'));
    signal h_e     : t_s17 := (others => (others => '0'));
    signal h_ts    : t_s8b := (others => (others => '0'));
    signal h_ti    : unsigned(4 downto 0) := (others => '0');
    signal h_w     : unsigned(3 downto 0) := (others => '0');
    signal h_sel   : unsigned(2 downto 0) := (others => '0');       -- the mix select: 2 shadow, 3 ring, 4 star
    signal h_w4    : unsigned(3 downto 0) := (others => '0');
    signal h_gsc, h_nz, t_gsc, t_gh, t_nz : std_logic := '0';      -- the mix's early compares (@40)
    signal h_sel4  : unsigned(2 downto 0) := (others => '0');
    signal h_st    : std_logic := '0';

    -- scope trace and ticks
    signal t_fr    : unsigned(2 downto 0) := (others => '0');
    signal t_j     : unsigned(7 downto 0) := (others => '0');
    signal t_s0, t_s1, t_nx : unsigned(15 downto 0) := (others => '0');
    signal t_acc   : signed(14 downto 0) := (others => '0');
    signal t_ys    : signed(14 downto 0) := (others => '0');
    signal t_cls   : unsigned(1 downto 0) := (others => '0');
    signal t_dq    : unsigned(9 downto 0) := (others => '0');
    signal t_corr  : unsigned(1 downto 0) := (others => '0');
    signal t_d2    : unsigned(9 downto 0) := (others => '0');
    signal t_w     : unsigned(3 downto 0) := (others => '0');
    signal t_sel   : std_logic := '0';                               -- 1: the trace, 0: tick / graticule
    signal t_tk    : unsigned(7 downto 0) := (others => '0');
    signal t_rd    : std_logic := '0';

    -- camera
    signal s_ox    : signed(12 downto 0) := (others => '0');
    signal o1_ax   : unsigned(10 downto 0) := (others => '0');
    signal o3_d    : unsigned(11 downto 0) := (others => '0');
    signal s_osl   : unsigned(5 downto 0) := (others => '0');
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(5 downto 0) := (others => '0');
    signal s_lav   : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(8 downto 0) := (others => '0');
    signal s_cur, s_old, s_old2, s_new : unsigned(8 downto 0) := (others => '0');
    signal s_f1, s_f3 : std_logic := '0';
    signal s_lv, s_lo : unsigned(8 downto 0) := (others => '0');
    signal s_h1, s_ho : unsigned(8 downto 0) := (others => '0');
    signal s_lev   : std_logic_vector(0 to 2) := "000";
    signal s_seam, s_levo : std_logic := '0';
    type t_cam is array (0 to 8) of std_logic_vector(1 downto 0);
    signal s_camd  : t_cam := (others => "00");

    -- output conditioning
    signal q1_y, q2_y : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal q1_u, q2_u, q1_v, q2_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal f_y     : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal f_u, f_v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal o_y     : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal o_u, o_v : unsigned(9 downto 0) := to_unsigned(512, 10);

begin

    ---------------------------------------------------------------------------
    -- Memories: one write statement each, registered reads
    ---------------------------------------------------------------------------
    p_rt : process(clk)
    begin
        if rising_edge(clk) then
            rt_q <= rt_ram(to_integer(rt_ra));
            if rt_we = '1' then rt_ram(to_integer(rt_wa)) <= rt_wd; end if;
        end if;
    end process p_rt;

    p_scr : process(clk)
    begin
        if rising_edge(clk) then
            if sc_re = '1' then sc_q <= sc_ram(to_integer(sc_ra)); end if;
            if sc_we = '1' then sc_ram(to_integer(sc_wa)) <= sc_wd; end if;
        end if;
    end process p_scr;

    p_cs : process(clk)
    begin
        if rising_edge(clk) then
            cs_q <= cs_ram(to_integer(cs_ra));
            if cs_we = '1' then cs_ram(to_integer(cs_wa)) <= cs_wd; end if;
        end if;
    end process p_cs;

    p_rf : process(clk)
    begin
        if rising_edge(clk) then
            if rf_re = '1' then rf_q <= rf_ram(to_integer(rf_ra)); end if;
            if rf_we = '1' then rf_ram(to_integer(rf_wa)) <= rf_wd; end if;
        end if;
    end process p_rf;

    -- sync ring: written every clock, read C_LAT - 2 entries back (C_LAT - 1 clocks of delay at sr_q)
    sr_wd <= data_in.hsync_n & data_in.vsync_n & data_in.field_n & g_avid;
    p_sr : process(clk)
    begin
        if rising_edge(clk) then
            sr_q <= sr_ram(to_integer(sr_rp));
            sr_ram(to_integer(sr_wp)) <= sr_wd;
            sr_wp <= sr_wp + 1;
            sr_rp <= sr_rp + 1;
            r_sync <= sr_q;
            r_so(1) <= r_sync(3 downto 1);
            for i in 2 to C_SO - C_LAT loop r_so(i) <= r_so(i - 1); end loop;
        end if;
    end process p_sr;

    rg1_wd <= p_at(14) & std_logic_vector(p_sl(14));
    rg2_wd <= "0000000" & s_camd(8)(0) & p_cneg(28) & std_logic_vector(p_f3(28)) & std_logic_vector(p_a4f(28));
    rg3_wd <= std_logic_vector(p_mx(9)(16 downto 1));
    rg4_wd <= '0' & rt_f(14 downto 0);                          -- H 5, L_P 7, f 3
    p_rg1 : process(clk)
    begin
        if rising_edge(clk) then
            rg1_ram(to_integer(sr_wp)) <= rg1_wd;
            rg1_q <= rg1_ram(to_integer(rg1_rp));
            rg1_f <= rg1_q;
            rg1_rp <= rg1_rp + 1;
        end if;
    end process p_rg1;
    p_rg2 : process(clk)
    begin
        if rising_edge(clk) then
            rg2_ram(to_integer(sr_wp)) <= rg2_wd;
            rg2_q <= rg2_ram(to_integer(rg2_rp));
            rg2_f <= rg2_q;
            rg2_rp <= rg2_rp + 1;
        end if;
    end process p_rg2;
    p_rg3 : process(clk)
    begin
        if rising_edge(clk) then
            rg3_ram(to_integer(sr_wp)) <= rg3_wd;
            rg3_q <= rg3_ram(to_integer(rg3_rp));
            rg3_f <= rg3_q;
            rg3_rp <= rg3_rp + 1;
        end if;
    end process p_rg3;
    p_rg4 : process(clk)
    begin
        if rising_edge(clk) then
            rg4_ram(to_integer(sr_wp)) <= rg4_wd;
            rg4_q <= rg4_ram(to_integer(rg4_rp));
            rg4_rp <= rg4_rp + 1;
        end if;
    end process p_rg4;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            lg_q  <= C_LOG2T(to_integer(lg_a));
            gt_q  <= C_GT(to_integer(gt_a));
            ps_q  <= C_PSI(to_integer(ps_a));
            aa_q  <= C_AA(to_integer(aa_a));
            pal_q <= C_PALT(to_integer(pal_a));
            ft_q  <= C_FT(to_integer(ft_adr));
        end if;
    end process p_rom;

    ---------------------------------------------------------------------------
    -- Timing, vblank zone, width, Mode, switches
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_k : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            if s_tid(1 downto 0) = "00" then s_scb <= '1'; else s_scb <= '0'; end if;   -- 480i/p, 576i/p
            s_vy  <= f_vy(s_tid);
            s_vx  <= f_vx(s_tid);
            s_dt  <= f_dt(s_tid);

            -- vblank zone: no avid for 1024 clocks
            if data_in.avid = '1' then
                s_idle <= (others => '0');
            elsif s_idle /= 1023 then
                s_idle <= s_idle + 1;
            end if;
            if s_idle = 1023 then s_zone <= '1'; else s_zone <= '0'; end if;
            s_zone_d <= s_zone;
            s_zgo <= s_zone and not s_zone_d;

            -- width: source avid pixels per line, max over the field
            s_avq <= data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;

            -- K1 Mode: the label index for the first fields after load, then eight zones (a new zone only 8
            -- counts inside it, except at the two ends)
            v_k := unsigned(registers_in(0));
            if s_fc /= 15 and v_k < 8 then
                s_mode <= v_k(2 downto 0);
            elsif (v_k(6 downto 3) /= "0000" or v_k(9 downto 7) = "000") and
                  (v_k(6 downto 3) /= "1111" or v_k(9 downto 7) = "111") then
                s_mode <= v_k(9 downto 7);
            end if;

            if s_zgo = '1' then
                if s_fc /= 15 then s_fc <= s_fc + 1; end if;
                s_w <= s_wmax; s_wmax <= (others => '0');
                s_pal   <= registers_in(6)(0);
                s_rng   <= registers_in(6)(1);
                s_tint  <= registers_in(6)(2);
                s_scope <= registers_in(6)(3);
                s_osc   <= registers_in(6)(4);
            end if;

            s_gav_sr(0) <= g_avid;
            for i in 1 to 63 loop s_gav_sr(i) <= s_gav_sr(i - 1); end loop;
        end if;
    end process p_ctrl;

    g_first : for k in 1 to 63 generate
        sv_first(k) <= s_gav_sr(k - 1) and not s_gav_sr(k);
    end generate;

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start 3/4 clocks after the source's avid rise, field-latched width)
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
                g_cnt  <= to_unsigned(1, 12);
            elsif g_avid = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = s_w or g_hsr = '1' then
                    g_avid <= '0';
                end if;
            end if;
        end if;
    end process p_gavid;
    g_start <= '1' when (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') else '0';

    ---------------------------------------------------------------------------
    -- PER-FIELD ENGINE. Three clocks per micro-op (11/00 fetch + register-file read, 01 operand and next
    -- address, 10 execute; MUL 18 steps, SHR n steps, NORM until 2^15 <= acc < 2^16). Started at a zone,
    -- after the copy; a watchdog restarts it if it has not halted within 7 zones.
    ---------------------------------------------------------------------------
    e_ir <= e_ir1 when e_hi = '1' else e_ir0;

    -- IN: the slow sources (knobs, switches, timing, width, zone flags) are selected from the fetched word a clock
    -- before the operand is taken (phase 00 -> w_slow); ROM, CNT and RI are taken directly
    p_win : process(clk)
    begin
        if rising_edge(clk) then
            case to_integer(unsigned(e_ir(4 downto 0))) is
                when 0 to 7 => w_slow <= resize(unsigned(registers_in(to_integer(unsigned(e_ir(2 downto 0))))), 16);
                when 8      => w_slow <= resize(s_mode, 16);
                when 9      => w_slow <= resize(s_dt, 16);
                when 10     => w_slow <= resize(s_w, 16);
                when 11     => w_slow <= resize(s_vx, 16);
                when 12     => w_slow <= resize(s_vy, 16);
                when 18     => w_slow <= resize(unsigned'("" & e_swp), 16);
                when 19     => w_slow <= resize(e_nfl, 16);
                when others => w_slow <= (others => '0');
            end case;
        end if;
    end process p_win;
    with e_irf(4 downto 0) select w_in <=
        unsigned(ft_q)                        when "01101",
        unsigned(resize(e_nc + 16, 16))       when "01110",
        rx_ri                                 when "10001",
        w_slow                                when others;

    -- register file: the engine reads in phase 00, writes (ST, OUT to a slot) in phase 10; the zone's copy
    -- (cp_run) and the line record's copy (line steps 48 .. 58, slots 240 .. 250) read while it stands still
    e_frz <= cp_run or cp_v1 or lc_rd;
    rf_re <= '1' when (e_run = '1' and e_ph = "00") or e_frz = '1' else '0';
    rf_ra <= cp_ra when cp_run = '1' else "1111" & le_c(3 downto 0) when lc_rd = '1' else unsigned(e_ir(7 downto 0));
    p_rfw : process(e_run, e_ph, e_frz, x_st, x_oa, e_irf, e_hsel, e_acc)
        variable v_n : unsigned(5 downto 0);
    begin
        v_n := unsigned(e_irf(5 downto 0));
        rf_we <= '0';
        if e_run = '1' and e_ph = "10" and e_frz = '0' and (x_st = '1' or x_oa(11) = '1') then
            rf_we <= '1';
        end if;
        if x_st = '1' then
            rf_wa <= unsigned(e_irf(7 downto 0));
        elsif e_hsel = '1' and v_n >= 20 and v_n <= 25 then
            rf_wa <= resize(v_n, 8) + 212;
        else
            rf_wa <= resize(v_n, 8) + 192;
        end if;
        rf_wd <= std_logic_vector(e_acc(31 downto 0));
    end process p_rfw;

    -- the zone's copy slots (in order): ROFF CSL CAMK FLG OBX OBY, then HW HD HE HS for each horizon
    with cp_i select cp_ra <=
        to_unsigned(205, 8) when "0000", to_unsigned(208, 8) when "0001", to_unsigned(209, 8) when "0010",
        to_unsigned(223, 8) when "0011", to_unsigned(229, 8) when "0100", to_unsigned(230, 8) when "0101",
        to_unsigned(212, 8) when "0110", to_unsigned(213, 8) when "0111", to_unsigned(214, 8) when "1000",
        to_unsigned(217, 8) when "1001", to_unsigned(232, 8) when "1010", to_unsigned(233, 8) when "1011",
        to_unsigned(234, 8) when "1100", to_unsigned(237, 8) when others;

    p_eng : process(clk)
        variable v_op  : std_logic_vector(3 downto 0);
        variable v_arg : std_logic_vector(11 downto 0);
        variable v_sub8 : std_logic_vector(3 downto 0);
        variable v_last, v_cond, v_fetch : std_logic;
        variable v_en1, v_cl1, v_en2, v_cl2 : std_logic;              -- acc bits 36..17, 16..0
        variable v_ax  : signed(36 downto 0);
        variable v_op0 : std_logic_vector(3 downto 0);
        variable v_bx  : signed(36 downto 0);
        variable v_t   : signed(37 downto 0);
        variable v_sum : signed(36 downto 0);
        variable v_rx  : signed(17 downto 0);
        variable v_nf  : unsigned(1 downto 0);
        variable v_q   : std_logic_vector(31 downto 0);
        variable v_d   : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            v_op  := e_irf(15 downto 12);
            v_arg := e_irf(11 downto 0);
            v_sub8 := v_arg(11 downto 8);
            v_fetch := '0';
            rt_we <= '0';
            v_en1 := '0'; v_cl1 := '0'; v_en2 := '0'; v_cl2 := '0';
            -- the adder (the execute phase writes its sum straight into acc). A: the accumulator, or half of it
            -- (MUL, SHR and NORM's right steps shift before the add: (acc >> 1) + b 2^17 = (acc + b 2^18) >> 1;
            -- MUL's first step reads the multiplier alone, bits 17.. as 0). B, chosen a clock ahead: 0, b, not b
            -- (with carry-in 1: a subtraction) or the accumulator (a left shift: acc + acc + carry-in)
            if x_ash = '1' then v_ax := e_acc(36) & e_acc(36 downto 1); else v_ax := e_acc; end if;
            if x_clrh = '1' then v_ax(36 downto 17) := (others => '0'); end if;
            case x_bm is
                when "00"   => v_bx := (others => '0');
                when "01"   => v_bx := e_b;
                when "10"   => v_bx := not e_b;
                when others => v_bx := e_acc;
            end case;
            v_t := (v_ax & '1') + (v_bx & (x_ci or (x_cq and not e_acc(36))));
            v_sum := v_t(37 downto 1);

            -- seam weight from the camera strength: (min(15, K6 / 64 + 1) x 13) >> 4
            v_d := resize(c_camk(13 downto 9), 6) + 1;
            if v_d > 15 then v_d := to_unsigned(15, 6); end if;
            c_sc4 <= resize(shift_right(resize(v_d(3 downto 0), 8) * to_unsigned(13, 4), 4), 4);
            c_pal <= s_pal;

            -- the engine; it stands still while a copy reads the register file (an operand already read is read
            -- again). A line routine is taken in front of an LD, LDI, IN or HALT (the accumulator is dead there).
            if e_run = '1' and e_frz = '1' then
                if e_ph = "01" then e_ph <= "00"; end if;
            elsif e_run = '1' then
                case e_ph is
                    when "11" =>
                        v_fetch := '1';
                        e_ph <= "00";
                    when "00" =>
                        e_irf <= e_ir;
                        -- decoded a clock early: the decode's accumulator clear (LD LDI IN NEG), an op a line
                        -- routine may be taken in front of (LD LDI IN HALT), IN RI
                        v_op0 := e_ir(15 downto 12);
                        if v_op0 = OP_LD or v_op0 = OP_LDI or v_op0 = OP_IN or e_ir(15 downto 8) = x"F4" then
                            e_dclr <= '1';
                        else
                            e_dclr <= '0';
                        end if;
                        if v_op0 = OP_LD or v_op0 = OP_LDI or v_op0 = OP_IN or e_ir(15 downto 8) = x"F1" then
                            e_dint <= '1';
                        else
                            e_dint <= '0';
                        end if;
                        if v_op0 = OP_IN and e_ir(4 downto 0) = "10001" then e_dri <= '1'; else e_dri <= '0'; end if;
                        e_ph <= "01";
                    when "01" =>
                        if e_inl = '0' and (e_freq = '1' or e_lreq = '1') and e_dint = '1' then
                            e_stk(0) <= e_pc;
                            for i in 1 to 2 loop e_stk(i) <= e_stk(i - 1); end loop;
                            if e_freq = '1' then
                                e_pc <= to_unsigned(C_PC_FRAME, 11); e_freq <= '0';
                            else
                                e_pc <= to_unsigned(C_PC_LINE, 11);
                            end if;
                            e_lreq <= '0'; e_inl <= '1';
                            e_ph <= "11";
                        elsif e_dri = '1' and rx_busy = '1' then
                            null;                                   -- IN RI waits for the interpolator
                        else
                            case v_op is
                                when OP_LD | OP_ADD | OP_SUB | OP_MIN => e_b <= resize(signed(rf_q), 37);
                                when OP_LDI | OP_ADDI => e_b <= resize(signed(v_arg), 37);
                                when OP_DIV  => e_b <= shift_left(signed(resize(unsigned(rf_q(16 downto 0)), 37)), 16);
                                when OP_IN   => e_b <= signed(resize(w_in, 37));
                                when OP_MUL  => e_b <= shift_left(resize(signed(rf_q(17 downto 0)), 37), 17);
                                when OP_MULI => e_b <= shift_left(resize(signed(v_arg), 37), 17);
                                when OP_SPC  => e_b <= e_acc;
                                when others  => null;
                            end case;
                            if v_op = OP_MUL or v_op = OP_MULI then e_cnt <= to_unsigned(17, 5);
                            elsif v_op = OP_DIV then e_cnt <= to_unsigned(16, 5);
                            else e_cnt <= unsigned(v_arg(4 downto 0)) - 1; end if;
                            if v_op = OP_SPC and v_sub8 = x"2" then e_nc <= (others => '0'); end if;
                            -- next address (HALT parks: it is fetched again)
                            if v_arg(2 downto 0) = "000" then v_cond := e_acc(36);
                            elsif e_az = '1' then v_cond := '1';
                            else v_cond := '0'; end if;
                            v_cond := v_cond xor v_arg(3);
                            if v_op = OP_SKIP and v_cond = '1' then
                                e_pc <= e_pc + 2;
                            elsif v_op = OP_JMP then
                                e_pc <= unsigned(v_arg(10 downto 0));
                            elsif v_op = OP_CALL then
                                e_pc <= unsigned(v_arg(10 downto 0));
                                e_stk(0) <= e_pc + 1;
                                for i in 1 to 2 loop e_stk(i) <= e_stk(i - 1); end loop;
                            elsif v_op = OP_SPC and (v_sub8 = x"0" or v_sub8 = x"6") then
                                e_pc <= e_stk(0);
                                for i in 0 to 1 loop e_stk(i) <= e_stk(i + 1); end loop;
                                if v_sub8 = x"6" then e_inl <= '0'; end if;
                            elsif v_op = OP_SPC and v_sub8 = x"1" then
                                null;
                            else
                                e_pc <= e_pc + 1;
                            end if;
                            x_mul <= '0'; x_shr <= '0'; x_nrm <= '0'; x_halt <= '0'; x_out <= '0'; x_st <= '0';
                            x_min <= '0'; x_max0 <= '0'; x_div <= '0'; x_dph <= '0'; x_mph <= "00";
                            x_oa <= (others => '0');
                            x_bm <= "00"; x_ci <= '0'; x_cq <= '0'; x_ash <= '0'; x_clrh <= '0'; x_cz <= '0';
                            -- NORM's first step: shift right while bits 35..16 hold anything (positive only), left
                            -- while the value is below 2^15 and not 0
                            if e_acc(36) = '0' and e_acc(35 downto 16) /= 0 then x_nr <= '1'; else x_nr <= '0'; end if;
                            if e_acc(36 downto 15) = 0 and e_acc(14 downto 0) /= 0 then x_nl <= '1'; else x_nl <= '0'; end if;
                            case v_op is
                                when OP_LD | OP_ADD | OP_LDI | OP_ADDI | OP_IN => x_bm <= "01";
                                when OP_SUB  => x_bm <= "10"; x_ci <= '1';
                                when OP_DIV  => x_bm <= "10"; x_ci <= '1'; x_div <= '1';
                                when OP_MUL | OP_MULI =>
                                    x_mul <= '1'; x_ash <= '1'; x_clrh <= '1'; x_bm <= '0' & e_acc(0);
                                when OP_ST   => x_st <= '1';
                                when OP_OUT  =>
                                    x_out <= '1';
                                    case to_integer(unsigned(v_arg(5 downto 0))) is
                                        when 0  => x_oa(0) <= '1';
                                        when 1  => x_oa(1) <= '1';
                                        when 2  => x_oa(2) <= '1';
                                        when 3  => x_oa(3) <= '1';
                                        when 4  => x_oa(4) <= '1';
                                        when 5  => x_oa(5) <= '1';
                                        when 6  => x_oa(6) <= '1';
                                        when 7  => x_oa(7) <= '1';
                                        when 19 => x_oa(8) <= '1';
                                        when 39 => x_oa(9) <= '1';
                                        when 40 => x_oa(10) <= '1';
                                        when 8 to 18 | 20 to 25 | 31 to 38 => x_oa(11) <= '1';
                                        when others => null;
                                    end case;
                                when OP_MIN  => x_min <= '1'; x_bm <= "10"; x_ci <= '1';
                                when OP_SPC  =>
                                    case v_sub8 is
                                        when x"1" => x_halt <= '1';
                                        when x"2" =>
                                            x_nrm <= '1';
                                            if e_acc(36 downto 15) = 0 and e_acc(14 downto 0) /= 0 then
                                                x_bm <= "11";       -- a left step: acc + acc
                                            end if;
                                            if e_acc(36) = '0' and e_acc(35 downto 16) /= 0 then
                                                x_ash <= '1';       -- a right step: acc / 2
                                            end if;
                                        when x"3" => x_max0 <= '1';
                                        when x"4" => x_bm <= "10"; x_ci <= '1';
                                        when x"5" =>
                                            x_shr <= '1'; x_ash <= '1';
                                            if v_arg(4 downto 0) = "00001" then x_cz <= '1'; end if;
                                        when others => null;
                                    end case;
                                when others  => null;
                            end case;
                            e_ph <= "10";
                        end if;
                    when others =>                                  -- execute
                        v_last := '1';
                        v_en1 := '1'; v_en2 := '1';                   -- acc <= the sum, by default
                        if x_mul = '1' or x_shr = '1' then
                            if x_cz = '0' then v_last := '0'; end if;
                            e_cnt <= e_cnt - 1;
                            if e_cnt = 1 then x_cz <= '1'; end if;
                            if x_mul = '1' then
                                -- the next step adds b where the next multiplier bit (acc bit 1, shifted down by
                                -- this step) is set; the step after count 1 (the last, the sign bit's) subtracts it
                                if e_acc(1) = '0' then x_bm <= "00"; x_ci <= '0';
                                elsif e_cnt = 1 then x_bm <= "10"; x_ci <= '1';
                                else x_bm <= "01"; x_ci <= '0'; end if;
                                x_clrh <= '0';
                            end if;
                        elsif x_nrm = '1' then
                            -- NORM to 16 bits: the tests were made on the accumulator one clock ahead (in the
                            -- decode, then here on the value about to be shifted); a left step is acc + acc
                            if x_nr = '1' then
                                v_last := '0'; e_nc <= e_nc + 1;            -- (A = acc / 2, B = 0)
                                if e_acc(35 downto 17) /= 0 then x_nr <= '1'; x_ash <= '1';
                                else x_nr <= '0'; x_ash <= '0'; end if;
                            elsif x_nl = '1' then
                                v_last := '0'; e_nc <= e_nc - 1;
                                if e_acc(35 downto 14) = 0 and e_acc(13 downto 0) /= 0 then x_nl <= '1'; x_bm <= "11";
                                else x_nl <= '0'; x_bm <= "00"; end if;
                            end if;
                        end if;
                        if x_halt = '1' then e_done <= '1'; end if;
                        if x_div = '1' then
                            -- DIV, 17 non-restoring steps of two clocks: acc -/+ (D << 16) by the remainder's sign
                            -- (the quotient bit is 1 where the result is not negative, as in restoring division),
                            -- then acc + acc + the bit (a left shift through the adder); the last step leaves the
                            -- 17-bit quotient
                            -- (the bit and the next step's sign are read from the accumulator the step left)
                            if x_dph = '0' then
                                x_bm <= "11"; x_ci <= '0'; x_cq <= '1';                        -- + not sign
                                x_dph <= '1'; v_last := '0';
                            else
                                if e_cnt = 0 then v_cl1 := '1'; else v_last := '0'; end if;   -- (bits 36..17)
                                x_cq <= '0';
                                if e_acc(36) = '0' then x_bm <= "10"; x_ci <= '1';            -- subtract while not
                                else x_bm <= "01"; x_ci <= '0'; end if;                        -- negative
                                e_cnt <= e_cnt - 1; x_dph <= '0';
                            end if;
                        elsif x_min = '1' then
                            -- MIN in three steps through the adder: acc - b; 0 if that is not negative; + b
                            if x_mph = "00" then
                                x_mph <= "01"; v_last := '0';
                            elsif x_mph = "01" then
                                if e_acc(36) = '0' then v_cl1 := '1'; v_cl2 := '1';
                                else v_en1 := '0'; v_en2 := '0'; end if;
                                x_mph <= "10"; x_bm <= "01"; x_ci <= '0'; v_last := '0';
                            end if;
                        elsif x_max0 = '1' then
                            if e_acc(36) = '1' then v_cl1 := '1'; v_cl2 := '1';
                            else v_en1 := '0'; v_en2 := '0'; end if;
                        end if;
                        if v_last = '1' then
                            v_fetch := '1';
                            e_ph <= "00";
                        end if;
                end case;
            end if;
            -- the accumulator: one data input (the sum), a clear and an enable per bit group (36..17, 16..0). The
            -- decode clears it for LD LDI IN NEG (also in front of a line routine or an IN RI wait: it is dead there)
            if e_run = '1' and e_frz = '0' and e_ph = "01" and e_dclr = '1' then
                v_en1 := '1'; v_cl1 := '1'; v_en2 := '1'; v_cl2 := '1';
            end if;
            if v_en1 = '1' then
                if v_cl1 = '1' then e_acc(36 downto 17) <= (others => '0'); else e_acc(36 downto 17) <= v_sum(36 downto 17); end if;
            end if;
            if v_en2 = '1' then
                if v_cl2 = '1' then e_acc(16 downto 0) <= (others => '0'); else e_acc(16 downto 0) <= v_sum(16 downto 0); end if;
            end if;
            if e_acc = 0 then e_az <= '1'; else e_az <= '0'; end if;
            if v_fetch = '1' then
                e_ir0 <= C_UC0(to_integer(e_pc(9 downto 0)));
                e_ir1 <= C_UC1(to_integer(e_pc(8 downto 0)));
                e_hi  <= e_pc(10);
            end if;

            -- outputs (phase 10 of an OUT; the target was decoded in phase 01)
            if e_run = '1' and e_frz = '0' and e_ph = "10" then
                if x_oa(0) = '1' then ft_adr <= unsigned(e_acc(7 downto 0)); end if;
                if x_oa(1) = '1' then tw_g <= std_logic_vector(e_acc(15 downto 7)); end if;
                if x_oa(2) = '1' then tw_d <= std_logic_vector(e_acc(13 downto 6)); end if;
                if x_oa(3) = '1' then tw_h <= std_logic_vector(e_acc(6 downto 2)); end if;
                if x_oa(4) = '1' then tw_l <= std_logic_vector(e_acc(6 downto 0)); end if;
                if x_oa(5) = '1' then tw_f <= std_logic_vector(e_acc(2 downto 0)); end if;
                if x_oa(6) = '1' then
                    rt_we <= '1';
                    rt_wa <= (not e_bank) & e_tp;
                    rt_wd <= tw_g & tw_d & tw_h & tw_l & tw_f;
                    e_tp <= e_tp + 1;
                end if;
                if x_oa(7) = '1' then
                    sc_pend <= '1'; sc_pd <= std_logic_vector(e_acc(15 downto 0));
                    if s_scb = '1' then sc_pa <= (not e_bank) & e_sp(6 downto 0); else sc_pa <= e_sp; end if;
                    e_sp <= e_sp + 1;
                end if;
                if x_oa(8) = '1' then e_hsel <= e_acc(0); end if;
                if x_oa(9) = '1' then
                    rx_ia <= unsigned(e_acc(16 downto 9)); rx_fr <= unsigned(e_acc(8 downto 0));
                    ft_adr <= unsigned(e_acc(16 downto 9));
                    rx_busy <= '1'; rx_st <= to_unsigned(1, 4);
                end if;
                if x_oa(10) = '1' then e_rrdy <= '1'; end if;
            end if;
            -- scope writes wait for a clock the trace does not read
            if sc_pend = '1' and sc_re = '0' then sc_pend <= '0'; end if;

            -- the interpolator: T[i] at st 3, T[i + 1] at st 4 (ROM register), then 9 steps of d x f
            if rx_busy = '1' then
                rx_st <= rx_st + 1;
                case to_integer(rx_st) is
                    when 1 => ft_adr <= rx_ia + 1;
                    when 2 => rx_t0 <= unsigned(ft_q);                                   -- T[i]
                    when 3 => rx_d <= signed(resize(unsigned(ft_q), 17));                 -- T[i + 1]
                    when 4 =>
                        rx_d <= rx_d - signed(resize(rx_t0, 17));
                        rx_h <= (others => '0');
                    when 5 to 13 =>
                        if rx_fr(0) = '1' then v_rx := rx_h + resize(rx_d, 18); else v_rx := rx_h; end if;
                        rx_h  <= v_rx(17) & v_rx(17 downto 1);
                        rx_fr <= v_rx(0) & rx_fr(8 downto 1);
                    when others =>
                        v_rx := signed(resize(rx_t0, 18)) + rx_h;
                        rx_ri <= unsigned(v_rx(15 downto 0));
                        rx_busy <= '0';
                end case;
            end if;

            -- the line request after each record's copy (the engine stands still at step 58)
            if le_c = 58 then e_lreq <= '1'; end if;
            if le_c = 48 then e_rrdy <= '0'; end if;
            -- zone: the frame request; when the program has halted and no line routine runs, copy its constants
            -- out, then swap the bank and restart it (IN SWP tells the frame routine); the record's first copy
            -- follows the frame routine
            if s_zgo = '1' then
                e_freq <= '1'; e_rrdy <= '0'; z_prime <= '1';
                if e_nf /= 3 then v_nf := e_nf + 1; else v_nf := e_nf; end if;
                if e_done = '1' and e_inl = '0' then
                    cp_run <= '1'; cp_i <= (others => '0');
                    e_swp <= '1';
                    e_nf <= "00";
                    if v_nf = 0 then e_nfl <= "01"; else e_nfl <= v_nf; end if;
                else
                    e_swp <= '0';
                    e_nf <= v_nf;
                    if e_wd = 7 then             -- watchdog: restart without a copy
                        e_run <= '1'; e_pc <= (others => '0'); e_ph <= "11"; e_wd <= (others => '0');
                        e_tp <= (others => '0'); e_sp <= (others => '0'); e_inl <= '0';
                    else
                        e_wd <= e_wd + 1;
                    end if;
                end if;
            elsif le_c /= 0 then
                z_prime <= '0';
            end if;
            -- the zone's copy: slot cp_i read now, loaded from rf_q next clock
            if cp_run = '1' then
                cp_i1 <= cp_i; cp_v1 <= '1';
                if cp_i = 13 then cp_run <= '0'; else cp_i <= cp_i + 1; end if;
            else
                cp_v1 <= '0';
            end if;
            if cp_v1 = '1' then
                v_q := rf_q;
                case to_integer(cp_i1) is
                    when 0  => c_roff <= signed(v_q(15 downto 0));
                    when 1  => c_csl  <= signed(v_q(17 downto 0));
                    when 2  => c_camk <= unsigned(v_q(13 downto 0));
                    when 3  => c_flg  <= v_q(3 downto 0);
                    when 4  => c_obx  <= signed(v_q(12 downto 0));
                    when 5  => null;
                    when 6  =>
                        if v_q(15 downto 12) /= "0000" then c_hw(0) <= (others => '1');
                        else c_hw(0) <= unsigned(v_q(11 downto 0)); end if;
                    when 7  => c_v2s(0) <= unsigned(v_q(12 downto 0));
                    when 8  => c_he(0) <= signed(v_q(16 downto 0));
                    when 9  => c_hs(0) <= v_q(5 downto 0);
                    when 10 =>
                        if v_q(15 downto 12) /= "0000" then c_hw(1) <= (others => '1');
                        else c_hw(1) <= unsigned(v_q(11 downto 0)); end if;
                    when 11 => c_v2s(1) <= unsigned(v_q(12 downto 0));
                    when 12 => c_he(1) <= signed(v_q(16 downto 0));
                    when others =>
                        c_hs(1) <= v_q(5 downto 0);
                        -- the last slot: show the new table, restart the program from 0
                        e_bank <= not e_bank;
                        e_run <= '1'; e_done <= '0'; e_pc <= (others => '0'); e_ph <= "11"; e_inl <= '0';
                        e_wd <= (others => '0'); e_tp <= (others => '0'); e_sp <= (others => '0');
                end case;
            end if;
        end if;
    end process p_eng;
    sc_we <= sc_pend and not sc_re;
    sc_wa <= sc_pa;
    sc_wd <= sc_pd;

    ---------------------------------------------------------------------------
    -- THE LINE RECORD. The engine's line routine (chirp.py LINE / FRAME) leaves the next line's values in
    -- register-file slots 240 .. 250. A copy starts 16 clocks before line l's last pixel (once at the zone,
    -- after the frame routine): the slots are read at steps 48 .. 58 (the engine stands still) and loaded a
    -- clock later; |Y|, dX, |dY| go through the pixel log unit at 49 .. 51 (their logs at 56 .. 58); the next
    -- line's routine is requested at 58; the scope's first two samples are read at 100 and 102. Each value is
    -- written after the last line's last pixel has passed the stage that reads it and before the next line's
    -- first pixel reaches it, for any hblank of 64 clocks or more.
    ---------------------------------------------------------------------------
    inj_on <= '1' when le_c = 49 or le_c = 50 or le_c = 51 else '0';
    inj_v  <= resize(unsigned(rf_q(22 downto 2)), 22) when le_c(1 downto 0) = "10" else unsigned(rf_q(21 downto 0));

    p_line : process(clk)
        variable v_b : std_logic_vector(31 downto 0);
    begin
        if rising_edge(clk) then
            s_wk  <= s_w - 15;
            -- sequencing: the zone's copy once the frame routine is done; else 16 clocks before the line's end
            -- (or at its fall, for a line cut short by an early hsync)
            if le_c = 0 then
                if (z_prime = '1' and e_rrdy = '1' and cp_run = '0' and cp_v1 = '0') or
                   (g_avid = '1' and g_cnt = s_wk) or (s_gav_sr(0) = '1' and g_avid = '0') then
                    le_c <= to_unsigned(1, 7);
                end if;
            elsif le_c = 104 then
                le_c <= (others => '0');
            else
                le_c <= le_c + 1;
            end if;
            -- the record's read window, steps 48 .. 59 (le_c only counts up, so this is le_c in 48 .. 59)
            if le_c = 47 then lc_rd <= '1'; elsif le_c = 59 then lc_rd <= '0'; end if;

            -- the record (slot 240 + k read at step 48 + k, here a clock later)
            v_b := rf_q;
            case to_integer(le_c) is
                when 49 => dg_yn  <= v_b(30);                                         -- AYN: |Y_rel| >> 12, sign
                when 50 => dg_bsp <= unsigned(v_b(21 downto 0)) & "00";               -- DXN (xcd in p_pix)
                when 52 => dg_ylo <= unsigned(v_b(19 downto 10));                     -- Y
                when 54 => dg_xg0 <= unsigned(v_b(19 downto 0));                      -- XG0
                when 56 => dg_t0(0) <= signed(v_b(18 downto 0)); dg_hon(0) <= v_b(19) xnor v_b(18);   -- DYH0
                when 57 => dg_t0(1) <= signed(v_b(18 downto 0)); dg_hon(1) <= v_b(19) xnor v_b(18);   -- DYH1
                when 58 =>                                                            -- BAND
                    if v_b(2 downto 0) /= "000" then dg_band <= '1'; else dg_band <= '0'; end if;
                    dg_on <= v_b(3); dg_grat <= v_b(4);
                    dg_l16 <= unsigned(v_b(19 downto 5));
                when 59 =>                                                            -- FADE
                    dg_f16b <= unsigned(v_b(4 downto 0));
                    if v_b(4 downto 0) = "00000" then dg_sky <= '1'; else dg_sky <= '0'; end if;
                when 60 => dg_oay <= unsigned(v_b(17 downto 8));                      -- OAY: |y - OBY| / 2
                when others => null;
            end case;
            -- the logs of |Y|, dX, dY from the pixel log unit
            if le_c = 56 then dg_ly <= p7_L; end if;
            if le_c = 57 then dg_hx <= p7_L(16 downto 9); end if;
            if le_c = 58 then dg_hy <= p7_L(16 downto 9); end if;
        end if;
    end process p_line;

    ---------------------------------------------------------------------------
    -- PIXEL PIPELINE
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_a22 : unsigned(21 downto 0);
        variable v_d   : signed(17 downto 0);
        variable v_au  : unsigned(16 downto 0);
        variable v_si  : signed(18 downto 0);
        variable v_s5  : unsigned(4 downto 0);
        variable v_a   : unsigned(12 downto 0);
        variable v_ph  : unsigned(13 downto 0);
        variable v_q   : signed(17 downto 0);
        variable v_qi  : signed(10 downto 0);
        variable v_w6  : unsigned(5 downto 0);
        variable v_sp  : unsigned(14 downto 0);
        variable v_ps  : unsigned(13 downto 0);
        variable v_e   : signed(9 downto 0);
        variable v_x   : signed(5 downto 0);
        variable v_a4  : unsigned(8 downto 0);
        variable v_l   : signed(10 downto 0);
        variable v_c   : unsigned(3 downto 0);
        variable v_s10 : unsigned(9 downto 0);
        variable v_r   : unsigned(9 downto 0);
        variable v_at  : unsigned(9 downto 0);
        variable v_c1, v_c3, v_c6, v_bw, v_cw, v_dw : boolean;
        variable v_line, v_gnd, v_tc, v_pal : std_logic_vector(23 downto 0);
        variable v_k9  : unsigned(8 downto 0);
        variable v_s   : signed(12 downto 0);
        variable v_g   : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- @0: the plane's X (Q12 of 1/256 cell): X0 and its step from the line record, stepped along the line
            if le_c = 53 then
                xr <= resize(signed(rf_q), 34);
            elsif g_avid = '1' then
                xr <= xr + signed(resize(xcd, 34));
            end if;
            if le_c = 50 then xcd <= unsigned(rf_q(22 downto 0)); end if;
            -- the grid's X (unoffset, low 20 bits) at @28
            if sv_first(27) = '1' then xg <= dg_xg0; else xg <= xg + xcd(19 downto 0); end if;
            -- the Background wave's phase (Q24 turns) at @20
            if le_c = 55 then
                bacc <= unsigned(rf_q(23 downto 0));
            elsif s_gav_sr(19) = '1' then
                bacc <= bacc + dg_bsp;
            end if;

            -- @1 .. @7: L = log2 |X| (Q12), or an injected per-line magnitude
            if inj_on = '1' then
                p1_ax <= inj_v;
            else
                v_a22 := unsigned(xr(33 downto 12));
                if xr(33) = '1' then v_a22 := not v_a22; end if;
                p1_ax <= v_a22;
            end if;
            p_xn(1) <= xr(33);
            for i in 2 to 14 loop p_xn(i) <= p_xn(i - 1); end loop;
            p2_m <= p1_ax;
            p_e(2) <= f_msb(p1_ax);
            if p1_ax = 0 then p_z(2) <= '1'; else p_z(2) <= '0'; end if;
            p2_s <= to_unsigned(21, 5) - f_msb(p1_ax);
            case p2_s(4 downto 3) is
                when "01"   => p3_v <= shift_left(p2_m, 8);
                when "10"   => p3_v <= shift_left(p2_m, 16);
                when others => p3_v <= p2_m;
            end case;
            p3_sl <= p2_s(2 downto 0);
            for i in 3 to 6 loop p_e(i) <= p_e(i - 1); p_z(i) <= p_z(i - 1); end loop;
            v_a22 := shift_left(p3_v, to_integer(p3_sl));
            lg_a  <= v_a22(20 downto 13);
            p4_f  <= v_a22(12 downto 10);
            p4_li <= v_a22(20 downto 17);
            p5_f  <= p4_f;
            p5_ls <= unsigned(C_LS(to_integer(p4_li)));
            lg_f  <= lg_q;
            p6_lp <= resize(p5_ls * p5_f, 8);
            if p_z(6) = '1' then
                p7_L <= (others => '0');
            else
                p7_L <= shift_left(resize(p_e(6), 17), 12) + resize(unsigned(lg_f), 17) + resize(p6_lp(7 downto 3), 17);
            end if;

            -- @8, @9: u = L - LY, |u|, the larger log; the slant S(L + CSL) for the X lines' AA
            p8_d <= signed(resize(p7_L, 18)) - signed(resize(dg_ly, 18));
            p8_L <= p7_L;
            v_si := signed(resize(p7_L, 19)) + resize(c_csl, 19);
            if v_si < 0 then p8_si <= (others => '0');
            elsif v_si(18 downto 9) > 63 then p8_si <= (others => '1');
            else p8_si <= unsigned(v_si(14 downto 9)); end if;
            v_d := p8_d;
            if v_d(17) = '1' then v_au := unsigned(not v_d(16 downto 0)); else v_au := unsigned(v_d(16 downto 0)); end if;
            if v_au(16 downto 15) /= "00" then
                gt_a <= (others => '1'); p_gf(9) <= "000"; p_ua(9) <= (others => '1');
            else
                gt_a <= v_au(14 downto 7); p_gf(9) <= v_au(6 downto 4); p_ua(9) <= v_au(14 downto 8);
            end if;
            p_ge(9) <= not v_d(17);
            if v_d(17) = '0' then p_mx(9) <= p8_L; else p_mx(9) <= dg_ly; end if;
            v_s5 := unsigned(C_SLANT(to_integer(p8_si)));
            if v_s5 > 15 then p_sl(9) <= to_unsigned(15, 4); else p_sl(9) <= v_s5(3 downto 0); end if;
            for i in 10 to 13 loop p_ge(i) <= p_ge(i - 1); p_ua(i) <= p_ua(i - 1); end loop;
            for i in 10 to 11 loop p_gf(i) <= p_gf(i - 1); end loop;
            for i in 10 to 14 loop p_sl(i) <= p_sl(i - 1); end loop;
            p_sl(25) <= unsigned(rg1_f(3 downto 0));
            for i in 26 to 31 loop p_sl(i) <= p_sl(i - 1); end loop;

            -- @10 .. @13: g = 0.5 log2(1 + 4^-u) (Q11, 3-bit interpolation), theta = atan 2^-u
            gt_f <= gt_q;
            p12_pg <= resize(unsigned(gt_f(20 downto 16)) * p_gf(11), 8);
            p12_g  <= unsigned(gt_f(31 downto 21));
            p12_t  <= unsigned(gt_f(15 downto 5));
            p13_g  <= p12_g - resize(p12_pg(7 downto 3), 11);
            p13_t  <= p12_t;

            -- @14, @15: log2 r, phi (Q14 turns); -log2 |sin phi|, -log2 |cos phi| in 1/16 octave (the larger
            -- component's is g, the smaller's g + |u|)
            p14_lr <= resize(unsigned(rg3_f) & '0', 18) + shift_left(resize(p13_g, 18), 1);
            if p_ge(13) = '1' then p14_a <= resize(p13_t, 13);
            else p14_a <= to_unsigned(4096, 13) - resize(p13_t, 13); end if;
            p_at(14) <= p_ge(13) & std_logic_vector(p_ua(13)) & std_logic_vector(p13_g(10 downto 7));
            v_a := p14_a;
            if p_xn(14) = '0' and dg_yn = '0' then v_ph := resize(v_a, 14);
            elsif p_xn(14) = '1' and dg_yn = '0' then v_ph := to_unsigned(8192, 14) - resize(v_a, 14);
            elsif p_xn(14) = '1' then v_ph := to_unsigned(8192, 14) + resize(v_a, 14);
            else v_ph := (not resize(v_a, 14)) + 1; end if;
            p15_phi <= v_ph;
            p15_q7  <= signed(resize(p14_lr(17 downto 1), 18)) + resize(c_roff, 18);

            -- @16: radius table address (entry idx + 1, interpolated back by 128 - fr)
            v_q := p15_q7;
            v_qi := resize(v_q(17 downto 7), 11);
            if v_qi < 0 then
                rt_ra <= e_bank & "0000001"; p_fr(16) <= (others => '0');
            elsif v_qi > 126 then
                rt_ra <= e_bank & "1111111"; p_fr(16) <= (others => '1');
            else
                rt_ra <= e_bank & (unsigned(v_qi(6 downto 0)) + 1); p_fr(16) <= unsigned(v_q(6 downto 0));
            end if;
            p_phi(16) <= p15_phi;
            for i in 17 to 18 loop p_phi(i) <= p_phi(i - 1); end loop;
            for i in 17 to 18 loop p_fr(i) <= p_fr(i - 1); end loop;

            -- @17, @18: the table word, its fabric copy
            rt_f <= rt_q;
            -- @19: dG x (64 - fr / 2); unpack
            v_w6 := not p_fr(18)(6 downto 1);                                     -- 63 - fr / 2
            p19_pm <= unsigned(rt_f(22 downto 15)) * v_w6;
            p19_g  <= (unsigned(rt_f(31 downto 23)) & "00000") - shift_left(p_phi(18), 1);    -- G - 2 phi
            p_sgn(19) <= p_phi(18)(13);
            p_cgn(19) <= p_phi(18)(13) xor p_phi(18)(12);
            -- @24: H, L_P - 88, f out of R4
            p_h7(24)  <= unsigned(rg4_q(14 downto 10));
            p_lp88(24) <= signed(resize(unsigned(rg4_q(9 downto 3)), 8)) - 88;
            p_f3(24)  <= unsigned(rg4_q(2 downto 0));
            for i in 25 to 28 loop p_f3(i) <= p_f3(i - 1); end loop;
            -- @20: the retarded phase G - 2 phi (Q14 turns)
            p20_g <= p19_g + (p19_pm(11 downto 0) & "00");
            -- @21: psi = G - 2 phi (+ the camera's delay); Background's wave
            if s_camd(0)(1) = '1' then
                p21_p1 <= p20_g + c_camk;
            else
                p21_p1 <= p20_g;
            end if;
            p21_p2 <= bacc(23 downto 10);
            for i in 20 to 27 loop p_sgn(i) <= p_sgn(i - 1); p_cgn(i) <= p_cgn(i - 1); end loop;
            -- @22: Background: psi = (psi1 + psi2) / 2, beat = (psi1 - psi2) / 2; the psi ROM
            if c_flg(2) = '1' then
                v_sp := resize(p21_p1, 15) + resize(p21_p2, 15);
                v_ps := v_sp(14 downto 1);
                v_sp := resize(p21_p1, 15) - resize(p21_p2, 15);
                p22_bi <= v_sp(14 downto 10);
            else
                v_ps := p21_p1;
                p22_bi <= (others => '0');
            end if;
            ps_a <= v_ps(13 downto 6);
            -- @23, @24
            if c_flg(2) = '1' then p_bw(23) <= C_BENV(to_integer(p22_bi));
            else p_bw(23) <= "010000000000"; end if;                    -- b4 = 16, log 0, +
            ps_f <= ps_q;
            p_bw(24) <= p_bw(23);
            -- @25: strain size H |shape|; the push's log size (1/16 octave); the side
            p25_a  <= p_h7(24) * unsigned(ps_f(14 downto 10));
            -- -log2 |sin phi|, -log2 |cos phi| (1/16 octave): the larger component's is g, the smaller's g + |u|
            p25_gu <= resize(unsigned(rg1_f(14 downto 8)), 8) + resize(unsigned(rg1_f(7 downto 4)), 8);
            p25_g2 <= unsigned(rg1_f(7 downto 4));
            p25_ge <= rg1_f(15);
            p25_ep <= resize(p_lp88(24), 10) - signed(resize(unsigned(ps_f(7 downto 1)), 10))
                      - signed(resize(unsigned(p_bw(24)(5 downto 0)), 10));
            p25_b4 <= unsigned(p_bw(24)(10 downto 6));
            p_cneg(25) <= ps_f(15) xor p_bw(24)(11);
            p_sneg(25) <= ps_f(0);
            for i in 26 to 28 loop p_cneg(i) <= p_cneg(i - 1); end loop;
            for i in 26 to 27 loop p_sneg(i) <= p_sneg(i - 1); end loop;
            -- @26: brightness (4 bits); the push exponents along X (x sin phi) and Y (x cos phi)
            v_a4 := resize(shift_right(resize(p25_a, 11) + 24, 5), 9);
            if v_a4 > 15 then p26_a4 <= to_unsigned(15, 4); else p26_a4 <= v_a4(3 downto 0); end if;
            p26_b4 <= p25_b4;
            if p25_ge = '1' then
                p26_e(1) <= p25_ep - signed(resize(p25_gu, 10)); p26_e(2) <= p25_ep - signed(resize(p25_g2, 10));
            else
                p26_e(1) <= p25_ep - signed(resize(p25_g2, 10)); p26_e(2) <= p25_ep - signed(resize(p25_gu, 10));
            end if;
            -- @27: exp2 mantissas and shifts; Background's envelope on the brightness
            for k in 1 to 2 loop
                v_e := p26_e(k);
                p27_m(k) <= C_EXPM(to_integer(unsigned(v_e(3 downto 0))));
                v_x := resize(v_e(9 downto 4), 6) + 3;
                if v_x > 6 then v_x := to_signed(6, 6); end if;
                p27_sh(k) <= v_x;
            end loop;
            if p26_b4 >= 16 then
                p27_a4b <= p26_a4;
            else
                v_a4 := resize(p26_a4 * p26_b4(3 downto 0), 9);
                p27_a4b <= v_a4(7 downto 4);
            end if;
            -- @28: the push (Q10 cells, mod 1 cell) and its signs; the brightness x the far fade
            for k in 1 to 2 loop p28_m(k) <= f_exp10(p27_m(k), p27_sh(k)); end loop;
            p28_ng(1) <= p_sneg(27) xor p_sgn(27);
            p28_ng(2) <= not (p_sneg(27) xor p_cgn(27));
            v_a4 := resize(p27_a4b * dg_f16b, 9);
            p_a4f(28) <= v_a4(7 downto 4);
            -- @29: the pushed grid coordinates (cells, Q10, mod 1)
            if p28_ng(1) = '1' then p29_gx <= xg(19 downto 10) - p28_m(1); else p29_gx <= xg(19 downto 10) + p28_m(1); end if;
            if p28_ng(2) = '1' then p29_gy <= dg_ylo - p28_m(2); else p29_gy <= dg_ylo + p28_m(2); end if;

            -- grid: @30 distance to the nearest line (1/1024 cell), @31 msb, @32 8 log2 and the X lines'
            -- gradient (+ the slant), @33 log distance in px + 32 per axis, @34 the nearer axis, @35 AA index
            if p29_gx(9) = '1' then p30_dx <= (not p29_gx) + 1; else p30_dx <= p29_gx; end if;
            if p29_gy(9) = '1' then p30_dy <= (not p29_gy) + 1; else p30_dy <= p29_gy; end if;
            p31_dx <= p30_dx; p31_dy <= p30_dy;
            p31_ex <= f_msb(p30_dx); p31_ey <= f_msb(p30_dy);
            if p31_dx = 0 then p32_lx <= (others => '0');
            else p32_lx <= shift_left(resize(p31_ex, 7), 3) + resize(f_m3(p31_dx, p31_ex), 7); end if;
            if p31_dy = 0 then p32_ly <= (others => '0');
            else p32_ly <= shift_left(resize(p31_ey, 7), 3) + resize(f_m3(p31_dy, p31_ey), 7); end if;
            p32_sx <= resize(dg_hx, 9) + shift_left(resize(p_sl(31), 9), 1);              -- 8 log2 grad + 144
            p33_ax <= signed(resize(p32_lx, 10)) + 96 - signed(resize(p32_sx, 10));
            p33_ay <= signed(resize(p32_ly, 10)) + 96 - signed(resize(dg_hy, 10));
            v_l := signed(resize(p32_sx, 11)) - 112;
            if v_l < 0 then p33_lxi <= (others => '0'); elsif v_l > 31 then p33_lxi <= (others => '1');
            else p33_lxi <= unsigned(v_l(4 downto 1)); end if;
            v_l := signed(resize(dg_hy, 11)) - 112;
            if v_l < 0 then p33_lyi <= (others => '0'); elsif v_l > 31 then p33_lyi <= (others => '1');
            else p33_lyi <= unsigned(v_l(4 downto 1)); end if;
            if p32_sx > resize(dg_hy, 9) then p33_lg <= p32_sx; else p33_lg <= resize(dg_hy, 9); end if;
            if p33_ax <= p33_ay then
                p34_dl <= p33_ax; p34_lgi <= p33_lxi; p34_mi <= p33_lyi;
            else
                p34_dl <= p33_ay; p34_lgi <= p33_lyi; p34_mi <= p33_lxi;
            end if;
            if p33_lxi > p33_lyi then p34_lri <= p33_lxi; else p34_lri <= p33_lyi; end if;
            p_lgm(34) <= p33_lg; p_lgm(35) <= p_lgm(34);
            if p34_dl < 0 then p_gaa(35) <= p34_lgi & "000000";
            elsif p34_dl > 63 then p_gaa(35) <= p34_lgi & "111111";
            else p_gaa(35) <= p34_lgi & unsigned(p34_dl(5 downto 0)); end if;
            p_gaa(36) <= p_gaa(35);
            p_mi(35) <= p34_mi; p_lri(35) <= p34_lri;
            for i in 36 to 38 loop p_mi(i) <= p_mi(i - 1); end loop;
            p_lri(36) <= p_lri(35);

            -- rings: @30 |u|, |v| (the grid's, 1/512 cell), @31 max / min, @32 a 16-gon's supports, @33 r - R,
            -- @34 |r - R| and its msb, @35 8 log2, @36 log distance in px + 32
            if p30_dx(9 downto 1) >= p30_dy(9 downto 1) then p31_mx <= p30_dx(9 downto 1); p31_mn <= p30_dy(9 downto 1);
            else p31_mx <= p30_dy(9 downto 1); p31_mn <= p30_dx(9 downto 1); end if;
            p32_c1 <= resize(p31_mx, 10);
            p32_c2 <= resize(p31_mx, 10) - resize(p31_mx(8 downto 4), 10)
                      + resize(p31_mn(8 downto 2), 10) + resize(p31_mn(8 downto 3), 10);
            v_s10 := resize(p31_mx, 10) + resize(p31_mn, 10);
            p32_c3 <= v_s10 - resize(v_s10(9 downto 2), 10) - resize(v_s10(9 downto 5), 10);
            if p32_c1 >= p32_c2 and p32_c1 >= p32_c3 then v_r := p32_c1;
            elsif p32_c2 >= p32_c3 then v_r := p32_c2;
            else v_r := p32_c3; end if;
            p33_dr <= signed(resize(v_r, 11)) - 184;
            if p33_dr < 0 then v_at := unsigned(not p33_dr(9 downto 0)); else v_at := unsigned(p33_dr(9 downto 0)); end if;
            p34_ar <= v_at;
            p34_er <= f_msb(v_at);
            if p34_ar = 0 then p35_ld <= (others => '0');
            else p35_ld <= shift_left(resize(p34_er, 8), 3) + resize(f_m3(p34_ar, p34_er), 8); end if;
            p36_rd <= signed(resize(p35_ld, 10)) + 104 - signed(resize(p_lgm(35), 10));

            -- @37: the AA ROM address (grid or rings); @38 the crowded mean
            if (s_rng or c_flg(1)) = '1' then
                if p36_rd < 0 then aa_a <= p_lri(36) & "000000";
                elsif p36_rd > 63 then aa_a <= p_lri(36) & "111111";
                else aa_a <= p_lri(36) & unsigned(p36_rd(5 downto 0)); end if;
            else
                aa_a <= p_gaa(36);
            end if;
            p38_mean <= unsigned(C_MEAN(to_integer(p_mi(37))));
            aa_f <= aa_q; p39_mean <= p38_mean;
            -- @40: coverage x the far fade (none in the sky); the palette address and the line colour's index
            if (s_rng or c_flg(1)) = '0' and p39_mean > unsigned(aa_f) then v_c := p39_mean;
            else v_c := unsigned(aa_f); end if;
            v_a4 := resize(v_c * dg_f16b, 9);
            if dg_sky = '1' then p40_covf <= (others => '0'); else p40_covf <= v_a4(7 downto 4); end if;
            if s_tint = '1' then
                pal_a <= c_pal & rg2_f(7) & unsigned(rg2_f(6 downto 4)) & unsigned(rg2_f(3 downto 0));
            else
                v_c := unsigned(rg2_f(3 downto 0));
                v_a4 := resize(shift_left(resize(v_c, 9), 3) + resize(v_c, 9), 9);
                pal_a <= c_pal & rg2_f(7) & unsigned(rg2_f(6 downto 4)) & (to_unsigned(6, 4) + v_a4(7 downto 4));
            end if;
            p40_k5  <= unsigned(C_LK(to_integer(unsigned(rg2_f(3 downto 0)))));
            p40_seam <= rg2_f(8) and not dg_sky;          -- a seam (none in the sky)
            p40_sky <= dg_sky;

            -- @41: the one mix's candidate with the largest weight: line, seam, horizon, scope. A later candidate
            -- wins a tie (the seam only when strictly larger) and a zero horizon / scope weight never wins; the
            -- compares that do not involve the coverage were made a stage early (h_gsc, h_nz, t_gsc, t_gh, t_nz)
            v_c1 := c_sc4 > p40_covf; v_c3 := h_w >= p40_covf; v_c6 := t_w >= p40_covf;
            v_bw := p40_seam = '1' and v_c1;
            v_cw := h_nz = '1' and ((v_bw and h_gsc = '1') or (not v_bw and v_c3));
            v_dw := t_nz = '1' and ((v_cw and t_gh = '1') or (not v_cw and v_bw and t_gsc = '1') or
                                    (not v_cw and not v_bw and v_c6));
            if v_dw then p41_w <= t_w; p41_sel <= "101";
            elsif v_cw then p41_w <= h_w; p41_sel <= h_sel;                                  -- over the lines
            elsif v_bw then p41_w <= c_sc4; p41_sel <= "001";
            else p41_w <= p40_covf; p41_sel <= "000"; end if;
            p41_k5 <= p40_k5;
            p41_sky <= p40_sky;
            -- @42: the palette's fabric copy; a line's weight x its brightness (Tint: dim where the strain is weak)
            pal_f <= pal_q;
            if s_tint = '1' and p41_sel = "000" then
                v_k9 := p41_w * p41_k5;
                p42_w <= v_k9(7 downto 4);
            else
                p42_w <= p41_w;
            end if;
            p42_sel <= p41_sel; p42_sky <= p41_sky;
            -- @43: target - ground (8-bit codes), the luma weight (0 .. 16) and the chroma's (0, 1/4, 1/2, 1)
            v_pal := pal_f;
            if s_tint = '1' then v_line := C_LINE8(to_integer(unsigned'('0' & c_pal))); else v_line := v_pal; end if;
            if s_tint = '1' and p42_sky = '0' then v_gnd := v_pal;
            else v_gnd := C_ZERO8(to_integer(unsigned'('0' & c_pal))); end if;
            case p42_sel is
                when "000"  => v_tc := v_line;
                when "001"  => v_tc := C_LINE8(to_integer(unsigned'('0' & c_pal)));
                when "010"  => v_tc := x"108080";                                  -- 64, 512, 512
                when "011"  => v_tc := C_HCOL8(0);
                when "100"  => v_tc := C_HCOL8(1);
                when others => v_tc := C_SCOL8(to_integer(unsigned'('0' & c_pal)));
            end case;
            for ch in 0 to 2 loop
                p43_d(ch) <= signed(resize(unsigned(v_tc(23 - 8 * ch downto 16 - 8 * ch)), 9))
                             - signed(resize(unsigned(v_gnd(23 - 8 * ch downto 16 - 8 * ch)), 9));
                p43_g(ch) <= unsigned(v_gnd(23 - 8 * ch downto 16 - 8 * ch));
            end loop;
            p43_w5 <= resize(p42_w, 5) + resize(p42_w(3 downto 3), 5);
            if p42_w < 2 then p43_wq <= "00";
            elsif p42_w < 6 then p43_wq <= "01";
            elsif p42_w < 11 then p43_wq <= "10";
            else p43_wq <= "11"; end if;
            -- @44: (target - ground) x weight
            p44_py <= resize(p43_d(0) * signed('0' & p43_w5), 14);
            for ch in 1 to 2 loop
                case p43_wq is
                    when "00"   => p44_pc(ch) <= (others => '0');
                    when "01"   => p44_pc(ch) <= resize(p43_d(ch), 11);
                    when "10"   => p44_pc(ch) <= shift_left(resize(p43_d(ch), 11), 1);
                    when others => p44_pc(ch) <= shift_left(resize(p43_d(ch), 11), 2);
                end case;
            end loop;
            p44_g <= p43_g;
            -- @45: 4 ground + mix (a convex mix: in range); neutral outside the picture
            v_s := shift_left(signed(resize(p44_g(0), 13)), 2) + 2 + resize(shift_right(p44_py, 2), 13);
            v_g := unsigned(v_s(9 downto 0));
            if s_gav_sr(43) = '0' then v_g := to_unsigned(64, 10); end if;       -- avid @44: this pixel's
            co_y <= v_g;
            for ch in 1 to 2 loop
                v_s := shift_left(signed(resize(p44_g(ch), 13)), 2) + resize(p44_pc(ch), 13);
                v_g := unsigned(v_s(9 downto 0));
                if s_gav_sr(43) = '0' then v_g := to_unsigned(512, 10); end if;
                if ch = 1 then co_u <= v_g; else co_v <= v_g; end if;
            end loop;
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- Horizons: t = (d^2 - R^2) / 2^sh (2^-7 units) by a square DDA from each window's start (@36, from the line
    -- record's start value); the nearer horizon's index -> shadow and photon ring, or a neutron star (@40)
    ---------------------------------------------------------------------------
    p_hole : process(clk)
        variable v_n  : signed(19 downto 0);
        variable v_i  : signed(8 downto 0);
        variable v_k  : integer range 0 to 1;
        variable v_rs : std_logic_vector(7 downto 0);
        variable v_sw : std_logic_vector(3 downto 0);
    begin
        if rising_edge(clk) then
            -- the pixel index at @35
            if sv_first(34) = '1' then h_col <= (others => '0'); else h_col <= h_col + 1; end if;
            for k in 0 to 1 loop
                -- @36: t = d^2 - R^2 in 2^-7 index units: the line's start value at the window's first pixel, then
                -- + e, e + 2 vx^2 P2 (off once t passes 2^18, at the next line)
                if h_col = c_hw(k) then
                    h_t(k) <= dg_t0(k); h_e(k) <= c_he(k); h_on(k) <= dg_hon(k);
                elsif h_on(k) = '1' and sv_first(35) = '0' then
                    v_n := resize(h_t(k), 20) + resize(h_e(k), 20);
                    if v_n(19 downto 18) = "01" then h_on(k) <= '0'; end if;
                    h_t(k) <= v_n(18 downto 0);
                    h_e(k) <= h_e(k) + signed(resize(c_v2s(k), 17));
                else
                    h_on(k) <= '0';
                end if;
                -- @37: the index t >> 7, clipped to -32 .. 95 (a horizon that is off is far)
                if h_on(k) = '0' or c_hs(k)(4) = '0' or h_t(k) >= 96 * 128 then h_ts(k) <= to_signed(95, 8);
                elsif h_t(k) < -32 * 128 then h_ts(k) <= to_signed(-32, 8);
                else h_ts(k) <= h_t(k)(14 downto 7); end if;
            end loop;
            -- @38: the nearer horizon, its kind
            if h_ts(0) <= h_ts(1) then v_k := 0; else v_k := 1; end if;
            v_i := resize(h_ts(v_k), 9) + 32;
            h_ti <= unsigned(v_i(6 downto 2));
            h_st <= c_hs(v_k)(5);
            -- @39: its profile: the candidate (shadow or ring; a star); @40
            v_rs := C_RING(to_integer(h_ti));
            v_sw := C_STAR(to_integer(h_ti));
            if h_st = '1' then
                h_w4 <= unsigned(v_sw); h_sel4 <= "100";
            elsif unsigned(v_rs(7 downto 4)) >= unsigned(v_rs(3 downto 0)) then
                h_w4 <= unsigned(v_rs(7 downto 4)); h_sel4 <= "010";
            else
                h_w4 <= unsigned(v_rs(3 downto 0)); h_sel4 <= "011";
            end if;
            h_w <= h_w4; h_sel <= h_sel4;
            if h_w4 >= c_sc4 then h_gsc <= '1'; else h_gsc <= '0'; end if;     -- (for the mix at @41)
            if h_w4 /= 0 then h_nz <= '1'; else h_nz <= '0'; end if;
        end if;
    end process p_hole;

    ---------------------------------------------------------------------------
    -- Scope: the trace column at @36 (segment j, fraction fr: y = S[j] + ((S[j+1] - S[j]) fr) >> 3; S in 1/8
    -- line, bits 13 .. 0), the distance to it, slope-corrected by the segment's class (S[j+1] bits 15 .. 14,
    -- from the engine: x 1, 1/2, 1/4, 1/8), its weight (@40); the ticks every 80 virtual px, the graticule
    ---------------------------------------------------------------------------
    sc_re <= '1' when t_rd = '1' or le_c = 100 or le_c = 102 else '0';
    sc_rj  <= t_j + 2;
    sc_ra7 <= e_bank when s_scb = '1' else (sc_rj(7) and t_rd);
    sc_ra  <= sc_ra7 & sc_rj(6 downto 0) when t_rd = '1' else sc_ra7 & "000000" & le_c(1);
    p_scope : process(clk)
        variable v_dq : signed(15 downto 0);
        variable v_tk : unsigned(8 downto 0);
        variable v_tw, v_tn : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            -- @36
            t_rd <= '0';
            t_fr <= h_col(2 downto 0); t_j <= h_col(10 downto 3);         -- (the pixel index at @35)
            if sv_first(35) = '1' then
                t_acc <= (others => '0');
            elsif s_gav_sr(35) = '1' then
                if t_fr = 7 then
                    t_s0 <= t_s1; t_s1 <= t_nx; t_acc <= (others => '0');
                else
                    t_acc <= t_acc + (signed(resize(t_s1(13 downto 0), 15)) - signed(resize(t_s0(13 downto 0), 15)));
                end if;
                if t_fr = 0 then t_rd <= '1'; end if;                  -- read S[j + 2] (sc_q at fr 2)
            end if;
            if t_fr = 3 then t_nx <= unsigned(sc_q); end if;
            -- the prefetch of S[0], S[1] (read at line-engine steps 100 / 102)
            if le_c = 101 then t_s0 <= unsigned(sc_q); end if;
            if le_c = 103 then t_s1 <= unsigned(sc_q); end if;
            -- @37
            t_ys <= signed(resize(t_s0(13 downto 0), 15)) + shift_right(t_acc, 3);
            t_cls <= unsigned(t_s1(15 downto 14));
            -- @38 (1/8 line)
            v_dq := signed(resize(dg_l16(14 downto 1), 16)) - resize(t_ys, 16);
            if v_dq < 0 then v_dq := not v_dq; end if;
            if v_dq > 1023 then t_dq <= (others => '1'); else t_dq <= unsigned(v_dq(9 downto 0)); end if;
            t_corr <= t_cls;
            -- @39: dq x the slope's correction (about 1 / sqrt(1 + s^2))
            case t_corr is
                when "00"   => t_d2 <= t_dq;
                when "01"   => t_d2 <= shift_right(t_dq, 1);
                when "10"   => t_d2 <= shift_right(t_dq, 2);
                when others => t_d2 <= shift_right(t_dq, 3);
            end case;
            -- @40: the candidate: the trace's weight, else a tick or the graticule (toward the scope's colour)
            if t_d2(9 downto 7) /= "000" then v_tw := (others => '0');
            else v_tw := unsigned(C_TRACEW(to_integer(t_d2(6 downto 1)))); end if;
            if s_scope = '0' or dg_on = '0' then
                v_tn := (others => '0');
            elsif v_tw >= 3 then
                v_tn := v_tw;
            elsif dg_band = '1' and t_tk < s_vx then
                v_tn := to_unsigned(3, 4);
            elsif dg_band = '1' and dg_grat = '1' and v_tw < 1 then
                v_tn := to_unsigned(1, 4);
            else
                v_tn := v_tw;
            end if;
            t_w <= v_tn;
            -- the mix's compares against the seam and the horizon (@41 picks the winner)
            if v_tn >= c_sc4 then t_gsc <= '1'; else t_gsc <= '0'; end if;
            if v_tn >= h_w4 then t_gh <= '1'; else t_gh <= '0'; end if;
            if v_tn /= 0 then t_nz <= '1'; else t_nz <= '0'; end if;
            -- ticks: (px vx) mod 160 < vx, a counter at @39
            if sv_first(38) = '1' then
                t_tk <= (others => '0');
            else
                v_tk := resize(t_tk, 9) + resize(s_vx, 9);
                if v_tk >= 160 then t_tk <= resize(v_tk - 160, 8); else t_tk <= v_tk(7 downto 0); end if;
            end if;
        end if;
    end process p_scope;

    ---------------------------------------------------------------------------
    -- Camera (source pixels): luma (or the Osc blob) summed per 8-px cell, a vertical one-pole per cell in
    -- block RAM, horizontal slews of this line's and the last line's states; one level (bright / dark) and the
    -- seam where the level changes (from 2 px back, or from the last line). Delayed to the pixel at @20
    -- (level) and @40 (seam).
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_d  : signed(10 downto 0);
        variable v_e  : signed(10 downto 0);
        variable v_l  : unsigned(7 downto 0);
        variable v_o  : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            -- Osc: a diamond blob at (OBX, OBY) half-virtual: lin = clamp(300 - d, 0, 50); x runs relative to the
            -- blob (x0h - OBX at each line's start), |y - OBY| / 2 comes with the line record
            if data_in.avid = '1' then
                s_ox <= s_ox + signed(resize(s_vx, 13));
            elsif s_avq = '1' then
                s_ox <= c_obx;
            end if;
            if s_ox(12) = '1' then o1_ax <= unsigned(not s_ox(11 downto 1)); else o1_ax <= unsigned(s_ox(11 downto 1)); end if;
            o3_d <= resize(o1_ax, 12) + resize(dg_oay, 12);
            v_o := to_signed(300, 14) - signed(resize(o3_d, 14));
            if v_o <= 0 then s_osl <= (others => '0');
            elsif v_o >= 50 then s_osl <= to_unsigned(50, 6);
            else s_osl <= unsigned(v_o(5 downto 0)); end if;

            -- 1: sample (luma / 4, 0 .. 59)
            if s_osc = '1' then
                s_lin <= s_osl;
            else
                v_l := unsigned(data_in.y(9 downto 2));
                if v_l > 16 then v_l := v_l - 16; else v_l := (others => '0'); end if;
                s_lin <= v_l(7 downto 2);
            end if;
            s_lav   <= data_in.avid;
            s_lc    <= s_wcol(2 downto 0);
            s_lcell <= s_wcol(10 downto 3);
            if data_in.avid = '1' then
                s_wcol <= s_wcol + 1;
                cs_ra  <= s_wcol(10 downto 3) + 1;
            else
                s_wcol <= (others => '0');
                cs_ra  <= (others => '0');
            end if;
            -- 2: sum eight; at the eighth, the cell's state (read a cell ahead)
            s_f1 <= '0';
            if s_lav = '0' then
                s_cur <= unsigned(cs_q(8 downto 0));
            else
                if s_lc = 0 then s_acc <= resize(s_lin, 9); else s_acc <= s_acc + s_lin; end if;
                if s_lc = 7 then
                    s_sum8  <= s_acc + s_lin;
                    s_old   <= s_cur;
                    s_cur   <= unsigned(cs_q(8 downto 0));
                    s_fcell <= s_lcell;
                    s_f1    <= '1';
                end if;
            end if;
            -- 3: state += (sum - state) / 4
            s_f3 <= '0';
            if s_f1 = '1' then
                v_d := signed(resize(s_sum8, 11)) - signed(resize(s_old, 11));
                v_d := signed(resize(s_old, 11)) + shift_right(v_d, 2);
                s_new   <= unsigned(v_d(8 downto 0));
                s_old2  <= s_old;
                s_wcell <= s_fcell;
                s_f3    <= '1';
            end if;
            -- 4: write
            cs_we <= s_f3;
            cs_wa <= s_wcell;
            cs_wd <= "0000000" & std_logic_vector(s_new);
            -- slews toward this line's and the last line's state of the cell (jammed at the line's first cell)
            if s_f3 = '1' then s_lv <= s_new; s_lo <= s_old2; end if;
            if s_f3 = '1' and s_wcell = 0 then
                s_h1 <= s_new; s_ho <= s_old2;
            else
                v_e := signed(resize(s_lv, 11)) - signed(resize(s_h1, 11));
                v_e := signed(resize(s_h1, 11)) + shift_right(v_e, 3);
                s_h1 <= unsigned(v_e(8 downto 0));
                v_e := signed(resize(s_lo, 11)) - signed(resize(s_ho, 11));
                v_e := signed(resize(s_ho, 11)) + shift_right(v_e, 3);
                s_ho <= unsigned(v_e(8 downto 0));
            end if;
            -- level (bright / dark); the seam where it differs from 2 px back or from the last line's
            if s_h1 >= 219 then s_lev(0) <= '1'; else s_lev(0) <= '0'; end if;
            if s_ho >= 219 then s_levo <= '1'; else s_levo <= '0'; end if;
            s_lev(1) <= s_lev(0); s_lev(2) <= s_lev(1);
            s_seam <= (s_lev(0) xor s_lev(2)) or (s_lev(0) xor s_levo);
            s_camd(0) <= s_lev(1) & s_seam;
            for i in 1 to 8 loop s_camd(i) <= s_camd(i - 1); end loop;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- Output conditioning: [1 2 1]/4 on Y, U and V, blanking gate (luma is 13/16 toward black in the tables).
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_y  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            q1_y <= co_y; q2_y <= q1_y;
            q1_u <= co_u; q2_u <= q1_u;
            q1_v <= co_v; q2_v <= q1_v;
            v_y := resize(co_y, 12) + shift_left(resize(q1_y, 12), 1) + resize(q2_y, 12) + 2;
            f_y <= v_y(11 downto 2);
            v_y := resize(co_u, 12) + shift_left(resize(q1_u, 12), 1) + resize(q2_u, 12) + 2;
            f_u <= v_y(11 downto 2);
            v_y := resize(co_v, 12) + shift_left(resize(q1_v, 12), 1) + resize(q2_v, 12) + 2;
            f_v <= v_y(11 downto 2);
            if sr_q(0) = '1' then                          -- (luma is 13/16 toward black in the colour tables)
                o_y <= f_y; o_u <= f_u; o_v <= f_v;
            else
                o_y <= to_unsigned(64, 10); o_u <= to_unsigned(512, 10); o_v <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(o_y);
    data_out.u       <= std_logic_vector(o_u);
    data_out.v       <= std_logic_vector(o_v);
    data_out.hsync_n <= r_so(C_SO - C_LAT)(3);
    data_out.vsync_n <= r_so(C_SO - C_LAT)(2);
    data_out.field_n <= r_so(C_SO - C_LAT)(1);
    data_out.avid    <= r_sync(0);

end architecture chirp;
