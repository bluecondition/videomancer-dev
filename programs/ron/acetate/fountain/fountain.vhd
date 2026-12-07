-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Fountain v0.1.0 -- Acetate: mirror-image ribbons of coloured film thrown up from the bottom on true
-- parabolas, crossing into the bell of a fountain.
--
--   24 jets a side from the bottom centre (S8 Line: a row of nozzles, each side throwing inward), each a ribbon
--   of constant width along its parabola; the other side is the mirror image.  Every ribbon is a film: Gel =
--   its densities add over a lavender-to-cream sky (light out = sky x 10^-sum), Light = its light adds on black.
--   Where ribbons cross, the films stack and make new colours.  The camera is WIND: smoothed luma pushes every
--   ribbon sideways, more the higher the water; it is never shown as tone.
--
--   K1  Spread     nozzle spacing (Single: one point .. a wide bar; Line: how far apart the two rows start)
--   K2  Fan        the range of launch angles: a tight plume .. a wide vault
--   K3  Width      ribbon width 2 .. 48 virtual px (15 at the default)
--   K4  Colour     film sets across the fan: Dusk / Pool / Fire / Prism
--   K5  Pulse      droplet trains running out along the paths (off at 0)
--   K6  Camera     wind strength from the picture (0 = the clean fountain)
--   S7  Glide      eases Spread, Fan, Width and the slider (1/16 a field)
--   S8  Nozzles    Single / Line         S9  Blend   Gel / Light
--   S10 Edge       Clean / Leaded        S11 Source  Video / Osc (slow gusts)
--   P12 PRESSURE   apex of the steepest jet 0.20 H (a dribble) .. 1.15 H (towering off the top)
--
-- Engine:
--   per field: Hardline flute's microcoded engine (37-bit accumulator, 256 x 32 register file holding the
--     registers and the table, serial 18 x 18 multiplier; fountain.py assembles the microprogram).  Started at
--     every vblank zone, it writes one bank of the jet table while the line engine reads the other (the banks
--     swap at the zone: the picture shows the table of the field before).  Per jet: K1 +- the nib's half-width,
--     B and the nib's half-height, the right-side nozzle, the pulse's gain and phase, VX, and the film.
--   per line (computes the NEXT row while the current one is shown, into the idle bank of a two-bank cell
--     buffer of 2-px cells): 28 jet slots of 20 clocks (24 jets), the units in lockstep:
--       R  table reads (seven a slot, one adder: 5 j + offset)
--       Q2 S+- = sqrt((U + B +- Hy) 2^15) (two bit-serial units, 16 steps): the parabola at the top and the
--          bottom of a rectangular nib (U = 16 x the row's virtual y)
--       M2 VX S+-, G (S+ + S-)/2 (three serial multipliers): the edges' distances from K1, in real px Q2
--       E  the four edges K1-+ -+ VX S+-, the two spans (one where the legs overlap near the apex), the pulse
--          (each span drawn or not by the dash phase at its centre), the mirror: four span-sides
--       W  the wind at each span-side's centre (two cells of the camera store, interpolated, Q2)
--       D  16 deposits a jet: each edge +-film split across two cells by its 1/8-cell position (a right edge
--          subtracts: its word goes inverted with a carry in), the keyline flag on the nearer cell
--     deposits: read-modify-write, one a clock, forwarded from the three before; left of the screen into the
--     line-start register (latched for the pixel side at the next kick).
--   per pixel: cell sums (modulo 512 per channel; the word is cleared after it is read), 0.75 / 0.25 cell
--     interpolation, density + sky -> 10^-d table with a 3-bit fraction (Gel) or 1 - 10^-l (Light), the matrix
--     (U, V from the top 8 bits), the keyer (Leaded: the deposit flags across, a 3-bit film hash against the
--     row above down), output conditioning (chroma [1 2 2 2 2 2 2 2 1]/16, luma [1 2 1]/4 and 13/16) and the
--     blanking gate.  Generated avid (parity-locked); one latency, 28, at which the picture's first column
--     leaves with the output avid (= the source avid + 28); virtual 1080-line coordinates.  Colours in the
--     hardware convention (U = Cr).
--   camera: luma (or the Osc gusts) -> one horizontal one-pole -> 8-px cells -> x gain(row) -> vertical slew
--     in the cell store -> read by the line engine between the camera's own accesses.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.fountain_pkg.all;
use work.all;

architecture fountain of program_top is
    constant C_LAT : integer := 28;   -- = processing_delay_clks (the syncs; the picture's own avid is av(C_AV))
    constant C_AV  : integer := 24;   -- generated avid (4 after the source's) + 24 = the source avid + 28

    -- [A] timing-ID steps: virtual lines per real line (Q8), half virtual px per real px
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
    -- 9-bit modular film arithmetic, three channels in one 27-bit word
    function f_add27(a, b : std_logic_vector(26 downto 0)) return std_logic_vector is
    begin
        return std_logic_vector(unsigned(a(26 downto 18)) + unsigned(b(26 downto 18)))
             & std_logic_vector(unsigned(a(17 downto 9)) + unsigned(b(17 downto 9)))
             & std_logic_vector(unsigned(a(8 downto 0)) + unsigned(b(8 downto 0)));
    end function;

    -- the same with a sign: a + (b xor c) + c per channel (b arrives inverted when c = 1: a - b)
    function f_adds27(a, b : std_logic_vector(26 downto 0); c : std_logic) return std_logic_vector is
        variable v_r : std_logic_vector(26 downto 0);
        variable v_x, v_y, v_t : unsigned(9 downto 0);
    begin
        for ch in 0 to 2 loop
            v_x := unsigned(a(9 * ch + 8 downto 9 * ch)) & '1';
            v_y := unsigned(b(9 * ch + 8 downto 9 * ch)) & c;
            v_t := v_x + v_y;
            v_r(9 * ch + 8 downto 9 * ch) := std_logic_vector(v_t(9 downto 1));
        end loop;
        return v_r;
    end function;
    -- the Osc gusts' vertical step: 44 x the virtual lines a real line / 256
    function f_oys(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(195, 8);
            when 4          => return to_unsigned(99, 8);
            when 8          => return to_unsigned(165, 8);
            when 12         => return to_unsigned(82, 8);
            when 5 | 6 | 14 => return to_unsigned(66, 8);
            when 1 | 2 | 10 => return to_unsigned(88, 8);
            when others     => return to_unsigned(44, 8);
        end case;
    end function;

    attribute no_rw_check : boolean;

    ---------------------------------------------------------------------------
    -- [A] timing / zone / width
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
    signal s_ncell : unsigned(10 downto 0) := to_unsigned(960, 11);
    signal s_bank : std_logic := '0';                              -- the table bank the engine writes

    -- [A] generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_start : std_logic := '0';

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift := (others => '1');
    signal s_vsync_sr : t_bit_shift := (others => '1');
    signal s_field_sr : t_bit_shift := (others => '1');
    signal av : std_logic_vector(0 to C_LAT) := (others => '0');   -- av(k) = the generated avid k clocks back

    -- [B] switches (field latched)
    signal s_glide, s_line, s_light, s_lead, s_src : std_logic := '0';

    ---------------------------------------------------------------------------
    -- [C] the per-field engine (Hardline flute's)
    constant OP_LD   : std_logic_vector(3 downto 0) := x"0";
    constant OP_ADD  : std_logic_vector(3 downto 0) := x"1";
    constant OP_SUB  : std_logic_vector(3 downto 0) := x"2";
    constant OP_MUL  : std_logic_vector(3 downto 0) := x"3";
    constant OP_LDI  : std_logic_vector(3 downto 0) := x"4";
    constant OP_ADDI : std_logic_vector(3 downto 0) := x"5";
    constant OP_SUBI : std_logic_vector(3 downto 0) := x"6";
    constant OP_MULI : std_logic_vector(3 downto 0) := x"7";
    constant OP_ST   : std_logic_vector(3 downto 0) := x"8";
    constant OP_IN   : std_logic_vector(3 downto 0) := x"9";
    constant OP_OUT  : std_logic_vector(3 downto 0) := x"A";
    constant OP_SHR  : std_logic_vector(3 downto 0) := x"B";
    constant OP_SKIP : std_logic_vector(3 downto 0) := x"C";
    constant OP_JMP  : std_logic_vector(3 downto 0) := x"D";
    constant OP_CALL : std_logic_vector(3 downto 0) := x"E";
    constant OP_SPC  : std_logic_vector(3 downto 0) := x"F";      -- 0 return, 1 halt
    signal rf_ram : t_c_ft_rfi := C_FT_RFI;
    attribute no_rw_check of rf_ram : signal is true;
    signal rf_q  : std_logic_vector(31 downto 0) := (others => '0');
    signal rf_ra : unsigned(7 downto 0);
    signal e_run : std_logic := '0';
    signal e_ph  : unsigned(1 downto 0) := "11";
    signal e_pc, e_lr : unsigned(9 downto 0) := (others => '0');
    signal uca_q, ucb_q : std_logic_vector(15 downto 0) := x"F001";
    signal e_hi  : std_logic := '0';
    signal e_ir  : std_logic_vector(15 downto 0);
    signal e_irf : std_logic_vector(15 downto 0) := x"F001";
    signal x_mul, x_shr, x_halt, x_out, x_st : std_logic := '0';
    signal x_gate, x_subr, x_shift, x_cz : std_logic := '0';
    signal e_acc, e_b : signed(36 downto 0) := (others => '0');
    signal e_cnt : unsigned(4 downto 0) := (others => '0');
    signal e_out : std_logic;
    signal w_in  : signed(16 downto 0);
    signal r_ex_a : unsigned(7 downto 0) := (others => '0');

    -- [C][E] jet table: two banks of 128 words; the engine writes bank s_bank, the line engine reads the other
    type t_dt is array (0 to 255) of std_logic_vector(31 downto 0);
    signal dt_ram : t_dt := (others => (others => '0'));
    attribute no_rw_check of dt_ram : signal is true;
    signal dt_q, dt_f, dt_wd : std_logic_vector(31 downto 0) := (others => '0');
    signal dt_ra, dt_wa : unsigned(6 downto 0) := (others => '0');
    signal dt_we : std_logic := '0';

    -- [E] the field's constants (loaded from the drawn bank at the zone start)
    type t_s20x3 is array (0 to 2) of signed(19 downto 0);
    type t_s16x3 is array (0 to 2) of signed(15 downto 0);
    type t_s9x3 is array (0 to 2) of signed(8 downto 0);
    type t_u2x3 is array (0 to 2) of unsigned(1 downto 0);
    type t_u3x3 is array (0 to 2) of unsigned(2 downto 0);
    signal c_skyt : t_s9x3 := (others => (others => '0'));                -- sky density top (Q4)
    signal c_skys : t_s16x3 := (others => (others => '0'));               -- and its step a row (Q16)
    signal c_sh   : t_u2x3 := (others => (others => '0'));
    signal c_hash : t_u3x3 := (others => (others => '0'));
    signal c_light, c_dashed : std_logic := '0';
    signal c_duty : unsigned(7 downto 0) := (others => '1');
    signal c_gtop, c_gdec : unsigned(15 downto 0) := (others => '0');
    signal c_m2   : signed(16 downto 0) := to_signed(7680, 17);          -- 2 x the centre column (Q2: mirror)
    signal c_wcm  : unsigned(7 downto 0) := to_unsigned(239, 8);           -- the last wind cell
    signal z_ld   : unsigned(3 downto 0) := (others => '0');
    signal z_lrun : std_logic := '0';

    ---------------------------------------------------------------------------
    -- [E] line engine
    signal e_kick : std_logic := '0';
    signal e_kd   : std_logic_vector(1 downto 0) := (others => '0');   -- the kick, delayed to the slot start
    signal e_row  : unsigned(1 downto 0) := (others => '0');           -- the row being prepared (0, 1, 2+)
    signal e_y8   : unsigned(19 downto 0) := (others => '0');          -- its virtual y, Q8
    signal e_lpar : std_logic := '0';                                   -- its cell-buffer bank
    signal e_loop : std_logic := '0';
    signal e_sc   : unsigned(4 downto 0) := (others => '0');            -- clock in the jet slot (0 .. 19)
    signal e_si   : unsigned(4 downto 0) := (others => '0');            -- slot: jet si enters Q2 at its end
    signal e_jb   : unsigned(6 downto 0) := (others => '0');            -- 5 si (mod 128): jet si's table words
    -- Q2: S+- = sqrt(w+- x 2^15) (the radicands' top 17 bits; the rest are zeros)
    signal q2_radp, q2_radm : unsigned(16 downto 0) := (others => '0');
    signal q2_remp, q2_remm : unsigned(17 downto 0) := (others => '0');
    signal q2_rtp, q2_rtm : unsigned(15 downto 0) := (others => '0');
    signal q2_ok, q2_v : std_logic := '0';
    signal q2_base : signed(16 downto 0) := (others => '0');          -- U8 = Y16 + B8 of the jet loading next
    signal q2_hy  : unsigned(15 downto 0) := (others => '0');          -- its Hy8 (the nib's half height)
    -- M2: VX S+, VX S-, G Smid (16 steps, LSB first)
    signal m2_vx, m2_g : unsigned(15 downto 0) := (others => '0');
    signal m2_rp, m2_rm, m2_rs : unsigned(15 downto 0) := (others => '0');
    signal m2_hp, m2_hm, m2_hs : unsigned(16 downto 0) := (others => '0');
    signal m2_lp, m2_lm, m2_ls : unsigned(15 downto 0) := (others => '0');
    signal m2_ok, m2_v : std_logic := '0';
    -- E: the four edges, the pulse
    signal e_pp, e_pm : signed(15 downto 0) := (others => '0');          -- VX S+- (real px Q2)
    signal e_psi  : unsigned(15 downto 0) := (others => '0');
    signal e_ok, e_mg, e_v : std_logic := '0';
    signal e_a, e_bb, e_c, e_d, e_l1 : signed(16 downto 0) := (others => '0');   -- real px Q2
    signal e_cg, e_onr, e_onf, e_on2 : std_logic := '0';
    signal e_bp   : signed(16 downto 0) := (others => '0');             -- the jet's right-side nozzle (Q2)
    -- S: the span-sides, one every 4 clocks (positions, the wind at the centre)
    signal s1_xl, s1_xr, s5_xl, s5_xr : signed(16 downto 0) := (others => '0');
    signal s1_on, s5_on : std_logic := '0';
    signal s2_f, s5_f : unsigned(5 downto 0) := (others => '0');
    signal le_ra  : unsigned(7 downto 0) := (others => '0');
    signal w_w0, w_w1 : unsigned(13 downto 0) := (others => '0');
    signal w_d    : signed(11 downto 0) := (others => '0');
    signal w_pa, w_pb : signed(14 downto 0) := (others => '0');
    signal w_wind : unsigned(10 downto 0) := (others => '0');            -- real px Q2
    signal x_lo, x_hi : signed(16 downto 0) := (others => '0');
    signal x_on   : std_logic := '0';
    -- D: the edges, one every 2 clocks (cell, 1/8 fraction, the split)
    signal d_film : std_logic_vector(26 downto 0) := (others => '0');
    signal dd_cell, dp_cell : signed(13 downto 0) := (others => '0');
    signal dd_f, dp_f : unsigned(2 downto 0) := (others => '0');
    signal dd_r, dd_on, dp_r, dp_on : std_logic := '0';
    signal dp_part : std_logic_vector(26 downto 0) := (others => '0');
    -- deposit port
    signal q_v, q_l, q_f, q_s : std_logic := '0';                       -- q_s: subtract (right edges)
    signal q_a    : signed(13 downto 0) := (others => '0');
    signal q_d    : std_logic_vector(26 downto 0) := (others => '0');
    -- read-modify-write unit (one deposit a clock; forwarded from the three deposits before)
    signal u1_v, u2_v, u3_v, u4_v, u5_v : std_logic := '0';
    signal u1_a, u2_a, u3_a, u4_a, u5_a : unsigned(9 downto 0) := (others => '0');
    signal u1_d, u2_d, u3_d : std_logic_vector(26 downto 0) := (others => '0');
    signal u1_f, u2_f, u3_f, u1_s, u2_s, u3_s : std_logic := '0';
    signal u_m1, u_m2, u_m3 : std_logic := '0';
    signal u_qf   : std_logic_vector(27 downto 0) := (others => '0');
    signal u_wd, u_wd2, u_wd3 : std_logic_vector(27 downto 0) := (others => '0');
    signal u_wa   : unsigned(9 downto 0) := (others => '0');
    signal u_we   : std_logic := '0';
    signal l_next : std_logic_vector(26 downto 0) := (others => '0');   -- line start (deposits left of 0)
    signal l_cur  : std_logic_vector(26 downto 0) := (others => '0');   -- the displayed row's (latched at the kick)

    -- [D] cell buffers: two banks of 1024 x 28 (line engine bank e_lpar, pixel side the other)
    type t_cb is array (0 to 1023) of std_logic_vector(27 downto 0);
    signal cb0, cb1 : t_cb := (others => (others => '0'));
    attribute no_rw_check of cb0 : signal is true;
    attribute no_rw_check of cb1 : signal is true;
    signal cb0_ra, cb1_ra, cb0_wa, cb1_wa : unsigned(9 downto 0);
    signal cb0_wd, cb1_wd : std_logic_vector(27 downto 0);
    signal cb0_we, cb1_we : std_logic;
    signal cb0_q, cb1_q : std_logic_vector(27 downto 0) := (others => '0');
    signal z_swe : std_logic := '0';
    signal z_swa : unsigned(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- [S] camera: Osc gusts; the wind store (one 14-bit vertical-slew state per 8-pixel cell)
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(7 downto 0) := to_unsigned(64, 8);
    signal s_oys : unsigned(7 downto 0) := to_unsigned(44, 8);
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    type t_lb is array (0 to 255) of std_logic_vector(15 downto 0);
    signal lb : t_lb := (others => x"0000");
    attribute no_rw_check of lb : signal is true;
    signal lb_ra : unsigned(7 downto 0);
    signal s_lb_wa, s_cra : unsigned(7 downto 0) := (others => '0');
    signal s_lb_wd : std_logic_vector(15 downto 0) := x"0000";
    signal s_lb_we, s_crd : std_logic := '0';
    signal lb_q : std_logic_vector(15 downto 0) := x"0000";
    signal s_col   : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_lav, s_lav2 : std_logic := '0';
    signal s_lc    : unsigned(10 downto 0) := (others => '0');
    signal s_h1   : unsigned(15 downto 0) := (others => '0');
    signal s_ce    : std_logic_vector(0 to 10) := (others => '0');      -- cell end, delayed
    signal s_ccell : unsigned(7 downto 0) := (others => '0');            -- its cell
    signal s_cmd   : unsigned(12 downto 0) := (others => '0');
    signal s_cmr   : unsigned(6 downto 0) := (others => '0');
    signal s_cacc, s_cres : unsigned(19 downto 0) := (others => '0');
    signal s_cold  : unsigned(13 downto 0) := (others => '0');
    signal s_grow  : unsigned(12 downto 0) := (others => '0');
    signal s_gacc  : unsigned(20 downto 0) := (others => '0');
    signal s_cfirst, s_cseen : std_logic := '0';

    ---------------------------------------------------------------------------
    -- [P] pixel path (names: the stage whose avid av(k) the value belongs to)
    signal p_x    : unsigned(10 downto 0) := (others => '0');
    signal p_ra   : unsigned(9 downto 0) := (others => '0');
    type t_xp is array (1 to 16) of std_logic;
    signal p_par  : t_xp := (others => '0');                            -- pixel parity, delayed
    signal p_cwa  : unsigned(9 downto 0) := (others => '0');
    signal p_cwa2 : unsigned(9 downto 0) := (others => '0');
    signal p_cwe  : std_logic := '0';
    signal p3_q   : std_logic_vector(27 downto 0) := (others => '0');
    signal p_s, p_sp : std_logic_vector(26 downto 0) := (others => '0'); -- cell sum, the previous cell's
    signal p_kf   : std_logic := '0';                                   -- the cell's keyline flag
    type t_u11x3 is array (0 to 2) of unsigned(10 downto 0);
    type t_u4x3 is array (0 to 2) of unsigned(3 downto 0);
    type t_u10x3 is array (0 to 2) of unsigned(9 downto 0);
    type t_u6x3 is array (0 to 2) of unsigned(5 downto 0);
    type t_u8x3 is array (0 to 2) of unsigned(7 downto 0);
    signal p6_p4  : t_u11x3 := (others => (others => '0'));
    type t_s18x3 is array (0 to 2) of signed(17 downto 0);
    signal p7_ix  : t_s18x3 := (others => (others => '0'));
    signal p8_ta  : t_u8x3 := (others => (others => '0'));
    signal p8_fr, p9_fr, p10_fr : t_u3x3 := (others => (others => '0'));
    signal t_q, t_f : t_u10x3 := (others => (others => '0'));
    signal t_dq, t_df : t_u6x3 := (others => (others => '0'));
    signal p11_t  : t_u10x3 := (others => (others => '0'));
    signal p12_c  : t_u10x3 := (others => (others => '0'));
    type t_s17x3 is array (0 to 2) of signed(16 downto 0);
    signal p_sky  : t_s17x3 := (others => (others => '0'));               -- Q12 of the table index
    signal p_first : std_logic := '0';
    signal p_top  : std_logic := '0';
    signal p13_y1, p13_y2, p13_y3, p13_u1, p13_u2, p13_u3, p13_v1, p13_v2, p13_v3 : signed(19 downto 0)
        := (others => '0');
    signal p14_y, p14_u, p14_v : unsigned(9 downto 0) := (others => '0');
    -- keyer
    type t_ls is array (0 to 1023) of std_logic_vector(3 downto 0);
    signal ls : t_ls := (others => (others => '0'));
    attribute no_rw_check of ls : signal is true;
    signal ls_wa  : unsigned(9 downto 0) := (others => '0');
    signal ls_q, ls_f, ls_wd : std_logic_vector(3 downto 0) := (others => '0');
    signal ls_we  : std_logic := '0';
    signal p_kc   : std_logic := '0';
    signal p_ink  : std_logic_vector(6 to 15) := (others => '0');
    signal s_y16, s_u16, s_v16 : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- [F] output conditioning
    type t_u10 is array (natural range <>) of unsigned(9 downto 0);
    signal yd : t_u10(1 to 5) := (others => to_unsigned(64, 10));
    type t_cr is array (0 to 7) of std_logic_vector(15 downto 0);
    signal s_cr : t_cr := (others => x"8080");                         -- chroma box input, 8 samples back
    signal s_bah : std_logic_vector(7 downto 0) := (others => '0');
    signal s_bau, s_bav, s_baud, s_bavd : unsigned(10 downto 0) := to_unsigned(1024, 11);
    signal s_y17, s_y18, s_u18, s_v18 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y19, s_u19, s_v19 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y20, s_y21 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u20, s_v20, s_u21, s_v21 : unsigned(9 downto 0) := to_unsigned(512, 10);

    constant C_INK_Y : unsigned(9 downto 0) := to_unsigned(105, 10);   -- fountain.py INK through the matrix
    constant C_INK_U : unsigned(9 downto 0) := to_unsigned(513, 10);
    constant C_INK_V : unsigned(9 downto 0) := to_unsigned(528, 10);

begin

    ---------------------------------------------------------------------------
    -- ROMs and RAMs (one write statement each; registered reads)
    ---------------------------------------------------------------------------
    p_dtram : process(clk)
    begin
        if rising_edge(clk) then
            dt_q <= dt_ram(to_integer((not s_bank) & dt_ra));
            if dt_we = '1' then dt_ram(to_integer(s_bank & dt_wa)) <= dt_wd; end if;
        end if;
    end process p_dtram;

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

    p_lbram : process(clk)
    begin
        if rising_edge(clk) then
            lb_q <= lb(to_integer(lb_ra));
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_lbram;
    -- the camera's own read has the port; the line engine reads on the other clocks (it is told one clock ahead)
    lb_ra <= s_cra when s_crd = '1' else le_ra;

    p_lsram : process(clk)
    begin
        if rising_edge(clk) then
            ls_q <= ls(to_integer(p_ra));
            if ls_we = '1' then ls(to_integer(ls_wa)) <= ls_wd; end if;
        end if;
    end process p_lsram;

    p_exp0 : process(clk)
        variable v : std_logic_vector(15 downto 0);
    begin
        if rising_edge(clk) then
            v := C_FT_EXP(to_integer(p8_ta(0)));
            t_q(0) <= unsigned(v(9 downto 0)); t_dq(0) <= unsigned(v(15 downto 10));
        end if;
    end process p_exp0;
    p_exp1 : process(clk)
        variable v : std_logic_vector(15 downto 0);
    begin
        if rising_edge(clk) then
            v := C_FT_EXP(to_integer(p8_ta(1)));
            t_q(1) <= unsigned(v(9 downto 0)); t_dq(1) <= unsigned(v(15 downto 10));
        end if;
    end process p_exp1;
    p_exp2 : process(clk)
        variable v : std_logic_vector(15 downto 0);
    begin
        if rising_edge(clk) then
            v := C_FT_EXP(to_integer(p8_ta(2)));
            t_q(2) <= unsigned(v(9 downto 0)); t_dq(2) <= unsigned(v(15 downto 10));
        end if;
    end process p_exp2;

    ---------------------------------------------------------------------------
    -- [A] TIMING + [B] SWITCHES
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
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
                s_bank  <= not s_bank;
                s_glide <= registers_in(6)(0);
                s_line  <= registers_in(6)(1);
                s_light <= registers_in(6)(2);
                s_lead  <= registers_in(6)(3);
                s_src   <= registers_in(6)(4);
                s_xs    <= s_xsr;
                s_oxs   <= shift_left(resize(s_xsr, 8), 5);
            end if;
            s_ncell <= s_w(11 downto 1);
            s_oys <= f_oys(s_tid);

            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            s_field_sr(0) <= data_in.field_n;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_field_sr(i) <= s_field_sr(i - 1);
            end loop;
            av(1 to C_LAT) <= av(0 to C_LAT - 1);
        end if;
    end process p_ctrl;
    av(0) <= g_avid;

    ---------------------------------------------------------------------------
    -- [C] THE PER-FIELD ENGINE (Hardline flute's).  Started at every zone start
    -- from address 0; three clocks per micro-op (register-file read, operand,
    -- execute), serial multiply (18 steps) and shift.  ACC = 37 bits; MUL =
    -- ACC(17:0) x operand(17:0), both signed.  IN ROM loads the register file
    -- word at the address OUT ADR set (the table lives at its top).  A watchdog
    -- restarts it when a field passes without a start.
    ---------------------------------------------------------------------------
    with e_irf(3 downto 0) select w_in <=
        signed(resize(s_ys, 17))            when x"8",
        signed(resize(s_xs, 17))            when x"9",
        signed(resize(s_w, 17))             when x"C",
        (others => '0')                     when x"A" | x"B" | x"D" | x"E" | x"F",
        signed(resize(unsigned(registers_in(to_integer(unsigned(e_irf(2 downto 0))))), 17)) when others;

    e_out <= '1' when e_run = '1' and e_ph = "10" and x_out = '1' else '0';
    e_ir  <= ucb_q when e_hi = '1' else uca_q;
    rf_ra <= r_ex_a when e_ir(15 downto 12) = OP_IN and e_ir(3 downto 0) = x"B" else unsigned(e_ir(7 downto 0));

    p_eng : process(clk)
        variable v_op  : std_logic_vector(3 downto 0);
        variable v_arg : std_logic_vector(11 downto 0);
        variable v_shift, v_last, v_cond, v_fetch : std_logic;
        variable v_bx  : signed(36 downto 0);
        variable v_t   : signed(37 downto 0);
        variable v_sum : signed(36 downto 0);
    begin
        if rising_edge(clk) then
            v_op := e_irf(15 downto 12);
            v_arg := e_irf(11 downto 0);
            v_fetch := '0';
            if e_ph = "00" then
                rf_q <= rf_ram(to_integer(rf_ra));
            end if;
            if e_run = '1' and e_ph = "10" and x_st = '1' then
                rf_ram(to_integer(unsigned(e_irf(7 downto 0)))) <= std_logic_vector(e_acc(31 downto 0));
            end if;

            if s_zgo = '1' then
                e_run <= '1'; e_pc <= (others => '0'); e_ph <= "11";
            elsif e_run = '1' then
                case e_ph is
                    when "11" =>
                        v_fetch := '1';
                        e_ph <= "00";
                    when "00" =>
                        e_irf <= e_ir;
                        e_ph <= "01";
                    when "01" =>
                        case v_op is
                            when OP_LD | OP_ADD | OP_SUB => e_b <= resize(signed(rf_q), 37);
                            when OP_LDI | OP_ADDI | OP_SUBI => e_b <= resize(signed(v_arg), 37);
                            when OP_IN   =>
                                if v_arg(3 downto 0) = x"B" then e_b <= resize(signed(rf_q), 37);
                                else e_b <= resize(w_in, 37); end if;
                            when OP_MUL  => e_b <= shift_left(resize(signed(rf_q(17 downto 0)), 37), 18);
                            when OP_MULI => e_b <= shift_left(resize(signed(v_arg), 37), 18);
                            when others  => null;
                        end case;
                        if v_op = OP_LD or v_op = OP_LDI or v_op = OP_IN then
                            e_acc <= (others => '0');
                        elsif v_op = OP_MUL or v_op = OP_MULI then
                            e_acc(36 downto 18) <= (others => '0');
                        end if;
                        if v_op = OP_MUL or v_op = OP_MULI then e_cnt <= to_unsigned(17, 5);
                        elsif v_op = OP_SHR then e_cnt <= unsigned(v_arg(4 downto 0)) - 1; end if;
                        case v_arg(2 downto 0) is
                            when "000"  => v_cond := e_acc(36);
                            when "001"  => v_cond := s_glide;
                            when "010"  => v_cond := s_line;
                            when others => v_cond := s_light;
                        end case;
                        v_cond := v_cond xor v_arg(3);
                        if v_op = OP_SKIP and v_cond = '1' then e_pc <= e_pc + 2;
                        elsif v_op = OP_JMP then e_pc <= unsigned(v_arg(9 downto 0));
                        elsif v_op = OP_CALL then e_pc <= unsigned(v_arg(9 downto 0)); e_lr <= e_pc + 1;
                        elsif v_op = OP_SPC and v_arg(1 downto 0) = "00" then e_pc <= e_lr;
                        else e_pc <= e_pc + 1; end if;
                        x_mul <= '0'; x_shr <= '0'; x_halt <= '0'; x_out <= '0'; x_st <= '0';
                        x_gate <= '0'; x_subr <= '0'; x_shift <= '0'; x_cz <= '0';
                        case v_op is
                            when OP_LD | OP_ADD | OP_LDI | OP_ADDI | OP_IN => x_gate <= '1';
                            when OP_SUB | OP_SUBI => x_gate <= '1'; x_subr <= '1';
                            when OP_MUL | OP_MULI => x_mul <= '1'; x_shift <= '1'; x_gate <= e_acc(0);
                            when OP_SHR  =>
                                x_shr <= '1'; x_shift <= '1';
                                if v_arg(4 downto 0) = "00001" then x_cz <= '1'; end if;
                            when OP_ST   => x_st <= '1';
                            when OP_OUT  => x_out <= '1';
                            when OP_SPC  => x_halt <= v_arg(0);
                            when others  => null;
                        end case;
                        e_ph <= "10";
                    when others =>
                        v_shift := x_shift; v_last := '1';
                        if x_gate = '0' then v_bx := (others => '0');
                        elsif x_subr = '1' then v_bx := not e_b;
                        else v_bx := e_b; end if;
                        v_t := (e_acc & '1') + (v_bx & (x_subr and x_gate));
                        v_sum := v_t(37 downto 1);
                        if x_mul = '1' or x_shr = '1' then
                            if x_cz = '0' then v_last := '0'; end if;
                            e_cnt <= e_cnt - 1;
                            if e_cnt = 1 then x_cz <= '1'; x_subr <= x_mul; end if;
                            if x_mul = '1' then x_gate <= v_sum(1); end if;
                        end if;
                        if x_halt = '1' then e_run <= '0'; end if;
                        if v_shift = '1' then e_acc <= v_sum(36) & v_sum(36 downto 1);
                        else e_acc <= v_sum; end if;
                        if v_last = '1' then
                            v_fetch := '1';
                            e_ph <= "00";
                        end if;
                end case;
            end if;
            if v_fetch = '1' then
                uca_q <= C_FT_UCA(to_integer(e_pc(8 downto 0)));
                ucb_q <= C_FT_UCB(to_integer(e_pc(7 downto 0)));
                e_hi  <= e_pc(9);
            end if;

            -- outputs: the table address, the jet table's write address and data
            dt_we <= '0';
            if dt_we = '1' then dt_wa <= dt_wa + 1; end if;
            if e_out = '1' then
                case e_irf(1 downto 0) is
                    when "00"   => r_ex_a <= unsigned(e_acc(7 downto 0));
                    when "01"   => dt_wa <= unsigned(e_acc(6 downto 0));
                    when others => dt_wd <= std_logic_vector(e_acc(31 downto 0)); dt_we <= '1';
                end case;
            end if;
        end if;
    end process p_eng;

    ---------------------------------------------------------------------------
    -- [A] Generated avid (parity-locked: it starts 4 clocks after the source's
    -- first avid sample, 5 on a line whose hsync parity differs; field-latched
    -- width).  The output avid is this one + C_AV = the source avid + C_LAT.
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
    -- [E] LINE ENGINE.  Kicked in the zone (row 0, after the constants load and
    -- the buffer sweep) and at the first source avid rise of every line (the
    -- next row).  28 jet slots of 20 clocks; jet j's word 1 is read in slot j
    -- and the units run in lockstep (Q2 in slot j + 1, M2 j + 2, E, S and D
    -- j + 3), each loading straight from the one before at the slot's last
    -- clock.  The span-sides follow one every 4 clocks and their edges one
    -- every 2 (16 deposits a jet).  The slot loop starts 3 clocks after the
    -- avid rise: the camera owns the store port on two fixed clocks of every 8
    -- after that rise (its read, its write), and the engine's two reads per
    -- span-side land on the other phases.
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_rp, v_rm : unsigned(19 downto 0);
        variable v_tp, v_tm : unsigned(19 downto 0);
        variable v_u17  : unsigned(16 downto 0);
        variable v_wp, v_wm : signed(17 downto 0);
        variable v_km, v_kp : signed(16 downto 0);
        variable v_ph   : unsigned(15 downto 0);
        variable v_x    : signed(16 downto 0);
        variable v_on1, v_jn : std_logic;
        variable v_ol, v_oh : signed(16 downto 0);
        variable v_w    : signed(17 downto 0);
        variable v_q0, v_q1, v_q2 : signed(14 downto 0);
        variable v_s    : signed(17 downto 0);
        variable v_ds   : unsigned(11 downto 0);
        variable v_p0, v_p1, v_p2 : unsigned(11 downto 0);
        variable v_pp   : unsigned(11 downto 0);
        variable v_off  : signed(6 downto 0);
        variable v_mn   : std_logic_vector(26 downto 0);
        variable v_cl   : signed(14 downto 0);
        variable v_sel  : std_logic_vector(27 downto 0);
    begin
        if rising_edge(clk) then
            -- constants of the drawn bank, read at the zone start (words 120 .. 126)
            z_lrun <= '0';
            if s_zone = '1' and s_zc = 4 then z_ld <= (others => '0'); z_lrun <= '1'; end if;
            if z_lrun = '1' or z_ld /= 0 then
                if z_ld /= 15 then z_ld <= z_ld + 1; end if;
            end if;
            case to_integer(z_ld) is
                when 3 => c_m2 <= signed(resize(unsigned(dt_f(15 downto 1)), 17));   -- CX16 / 2 = 2 cx + 1 px (Q2)
                when 5 => c_skyt(0) <= signed(dt_f(24 downto 16)); c_skys(0) <= signed(dt_f(15 downto 0));
                when 6 => c_skyt(1) <= signed(dt_f(24 downto 16)); c_skys(1) <= signed(dt_f(15 downto 0));
                when 7 => c_skyt(2) <= signed(dt_f(24 downto 16)); c_skys(2) <= signed(dt_f(15 downto 0));
                when 8 =>
                    c_sh(0) <= unsigned(dt_f(1 downto 0)); c_sh(1) <= unsigned(dt_f(3 downto 2));
                    c_sh(2) <= unsigned(dt_f(5 downto 4)); c_light <= dt_f(6); c_dashed <= dt_f(7);
                    c_hash(0) <= unsigned(dt_f(10 downto 8)); c_hash(1) <= unsigned(dt_f(13 downto 11));
                    c_hash(2) <= unsigned(dt_f(16 downto 14)); c_duty <= unsigned(dt_f(24 downto 17));
                when 9 => c_gtop <= unsigned(dt_f(31 downto 16)); c_gdec <= unsigned(dt_f(15 downto 0));
                when others => null;
            end case;
            dt_f <= dt_q;
            c_wcm <= resize(s_w(11 downto 3), 8) - 1;                       -- the last wind cell on screen

            -- kick: the zone (row 0) or the line's first source avid rise (the next row)
            e_kick <= '0';
            if s_zone = '1' and s_zc = 1040 then
                e_kick <= '1'; e_row <= (others => '0'); e_y8 <= (others => '0'); e_lpar <= '0';
            elsif g_avr = '1' and g_arm = '1' then
                e_kick <= '1'; e_y8 <= e_y8 + resize(s_ys, 20); e_lpar <= not e_lpar;
                if e_row /= 2 then e_row <= e_row + 1; end if;
            end if;
            e_kd <= e_kd(0) & e_kick;

            -- table read address: the constants at the zone start, else per slot clock (word w of jet j at
            -- 5 j + w; a read set at clock n is in dt_f at n + 3)
            if z_lrun = '1' or (z_ld /= 0 and z_ld < 8) then
                dt_ra <= to_unsigned(120, 7) + resize(z_ld, 7);
            else
                case to_integer(e_sc) is
                    when 6      => v_off := to_signed(-12, 7);   -- word 3 (film) of jet si - 3: D
                    when 13     => v_off := to_signed(-1, 7);    -- word 4 (VX) of jet si - 1: M2
                    when 14     => v_off := to_signed(-3, 7);    -- word 2 (G) of jet si - 1: M2
                    when 15     => v_off := to_signed(1, 7);     -- word 1 (B, HY) of jet si: Q2
                    when 16     => v_off := to_signed(-8, 7);    -- word 2 (BP) of jet si - 2: E
                    when 17     => v_off := to_signed(-10, 7);   -- word 0 (K1+-) of jet si - 2: E
                    when others => v_off := to_signed(-6, 7);    -- word 4 (PH0) of jet si - 2: E (sc 18)
                end case;
                dt_ra <= e_jb + unsigned(v_off);
            end if;

            ---------------- slot loop
            if e_kd(1) = '1' then
                e_loop <= '1'; e_sc <= (others => '0'); e_si <= (others => '0'); e_jb <= (others => '0');
            elsif e_loop = '1' then
                if e_sc = 19 then
                    e_sc <= (others => '0'); e_jb <= e_jb + 5;
                    if e_si = 27 then e_loop <= '0'; else e_si <= e_si + 1; end if;
                else
                    e_sc <= e_sc + 1;
                end if;
            end if;

            -- operand words that arrive during the slot
            if e_sc = 9  then d_film <= dt_f(26 downto 0); end if;
            if e_sc = 16 then m2_vx <= unsigned(dt_f(15 downto 0)); end if;
            if e_sc = 17 then m2_g <= unsigned(dt_f(15 downto 0)); end if;
            if e_sc = 18 then
                q2_base <= signed(resize(e_y8(19 downto 4), 17)) + resize(signed(dt_f(31 downto 16)), 17);
                q2_hy <= unsigned(dt_f(15 downto 0));
            end if;

            ---------------- Q2: S+- (16 steps at sc 0 .. 15)
            if e_sc <= 15 then
                v_rp := q2_remp & q2_radp(16 downto 15);
                v_tp := "00" & q2_rtp & "01";
                if v_rp >= v_tp then
                    q2_remp <= resize(v_rp - v_tp, 18); q2_rtp <= q2_rtp(14 downto 0) & '1';
                else
                    q2_remp <= v_rp(17 downto 0); q2_rtp <= q2_rtp(14 downto 0) & '0';
                end if;
                q2_radp <= q2_radp(14 downto 0) & "00";
                v_rm := q2_remm & q2_radm(16 downto 15);
                v_tm := "00" & q2_rtm & "01";
                if v_rm >= v_tm then
                    q2_remm <= resize(v_rm - v_tm, 18); q2_rtm <= q2_rtm(14 downto 0) & '1';
                else
                    q2_remm <= v_rm(17 downto 0); q2_rtm <= q2_rtm(14 downto 0) & '0';
                end if;
                q2_radm <= q2_radm(14 downto 0) & "00";
            end if;

            ---------------- M2: three serial multiplies (16 steps at sc 0 .. 15)
            if e_sc <= 15 then
                if m2_rp(0) = '1' then v_u17 := resize(m2_hp(16 downto 1), 17) + resize(m2_vx, 17);
                else v_u17 := resize(m2_hp(16 downto 1), 17); end if;
                m2_hp <= v_u17; m2_lp <= m2_hp(0) & m2_lp(15 downto 1); m2_rp <= '0' & m2_rp(15 downto 1);
                if m2_rm(0) = '1' then v_u17 := resize(m2_hm(16 downto 1), 17) + resize(m2_vx, 17);
                else v_u17 := resize(m2_hm(16 downto 1), 17); end if;
                m2_hm <= v_u17; m2_lm <= m2_hm(0) & m2_lm(15 downto 1); m2_rm <= '0' & m2_rm(15 downto 1);
                if m2_rs(0) = '1' then v_u17 := resize(m2_hs(16 downto 1), 17) + resize(m2_g, 17);
                else v_u17 := resize(m2_hs(16 downto 1), 17); end if;
                m2_hs <= v_u17; m2_ls <= m2_hs(0) & m2_ls(15 downto 1); m2_rs <= '0' & m2_rs(15 downto 1);
            end if;

            ---------------- slot handover (sc 19): every unit loads from the one before
            if e_loop = '1' and e_sc = 19 then
                -- Q2 <- jet si: w+- = U8 +- Hy8 (the parabola at the nib's top and bottom); drawn if w+ > 0
                v_wp := resize(q2_base, 18) + signed(resize(q2_hy, 18));
                v_wm := resize(q2_base, 18) - signed(resize(q2_hy, 18));
                if v_wp > 0 then q2_ok <= '1'; else q2_ok <= '0'; end if;
                if v_wp <= 0 then q2_radp <= (others => '0'); else q2_radp <= unsigned(v_wp(16 downto 0)); end if;
                if v_wm <= 0 then q2_radm <= (others => '0'); else q2_radm <= unsigned(v_wm(16 downto 0)); end if;
                if e_si < 24 then q2_v <= '1'; else q2_v <= '0'; end if;
                q2_remp <= (others => '0'); q2_remm <= (others => '0');
                q2_rtp <= (others => '0'); q2_rtm <= (others => '0');
                -- M2 <- Q2: S+, S-, Smid
                m2_rp <= q2_rtp; m2_rm <= q2_rtm;
                v_u17 := resize(q2_rtp, 17) + resize(q2_rtm, 17);
                m2_rs <= v_u17(16 downto 1);
                m2_hp <= (others => '0'); m2_hm <= (others => '0'); m2_hs <= (others => '0');
                m2_lp <= (others => '0'); m2_lm <= (others => '0'); m2_ls <= (others => '0');
                m2_ok <= q2_ok; m2_v <= q2_v;
                -- E <- M2: h = P >> 15, so VX S >> 17 = h >> 2 (real px Q2); G Smid >> 9 mod 2^16; the nozzle
                -- (word 2 of jet si - 2, read at 16)
                e_pp <= signed(resize(m2_hp(16 downto 2), 16));
                e_pm <= signed(resize(m2_hm(16 downto 2), 16));
                e_bp <= resize(signed(dt_f(31 downto 16)), 17);
                e_psi <= m2_hs(9 downto 0) & m2_ls(15 downto 10);
                e_ok <= m2_ok; e_v <= m2_v;
            end if;

            ---------------- E: the edges K1+- -+ P+- (sc 0: word 0 in dt_f, K1 +- the nib's half-width); the pulse,
            ---------------- the left clamp, the overlap of the two legs (1)
            if e_sc = 0 then
                v_kp := resize(signed(dt_f(31 downto 16)), 17);
                v_km := resize(signed(dt_f(15 downto 0)), 17);
                e_a <= v_km - resize(e_pp, 17); e_c <= v_kp - resize(e_pm, 17);
                e_d <= v_km + resize(e_pm, 17); e_bb <= v_kp + resize(e_pp, 17);
            end if;
            if e_sc = 1 then
                v_ph := unsigned(dt_f(31 downto 16)) - e_psi;                -- word 4: PH0
                if c_dashed = '0' or v_ph(15 downto 8) < c_duty then e_onr <= '1'; else e_onr <= '0'; end if;
                v_ph := unsigned(dt_f(31 downto 16)) + e_psi;
                if c_dashed = '0' or v_ph(15 downto 8) < c_duty then e_onf <= '1'; else e_onf <= '0'; end if;
                if e_a < 0 then e_l1 <= (others => '0'); else e_l1 <= e_a; end if;
                if e_c > 0 then e_cg <= '1'; else e_cg <= '0'; end if;     -- c > a always: c > max(a, 0)
                if e_c >= e_d then e_mg <= '1'; else e_mg <= '0'; end if;   -- the legs overlap: one span
            end if;

            ---------------- S (one span-side every 4 clocks) and D (one edge every 2), by the slot clock's phase
            if e_loop = '1' then
                case e_sc(1 downto 0) is
                    when "10" =>
                        -- S0: the span-side's edges; k = sc / 4: 0 span 1 right, 1 its mirror, 2 span 2 right,
                        -- 3 its mirror, 4 none
                        v_on1 := e_ok and e_v and e_onr and e_cg;
                        v_jn := e_mg and v_on1 and e_onf;                     -- both halves of the cap: one span
                        if e_sc(3) = '0' then v_ol := e_l1; else v_ol := e_d; end if;
                        if e_sc(3) = '0' and v_jn = '0' then v_oh := e_c; else v_oh := e_bb; end if;
                        case to_integer(e_sc(4 downto 2)) is
                            when 0 | 2 =>
                                s1_xl <= e_bp + v_ol; s1_xr <= e_bp + v_oh;
                                if e_sc(3) = '0' then s1_on <= v_on1; else s1_on <= e_on2; end if;
                            when 1 | 3 =>
                                s1_xl <= c_m2 - s1_xr; s1_xr <= c_m2 - s1_xl;
                            when others =>
                                s1_on <= '0';
                        end case;
                        if e_sc(4 downto 2) = "000" then e_on2 <= e_ok and e_v and e_onf and not v_jn; end if;
                        s5_xl <= s1_xl; s5_xr <= s1_xr; s5_on <= s1_on; s5_f <= s2_f;
                        -- the second store word (S1 + 3); the edges with the wind (S0 + 8)
                        w_w1 <= unsigned(lb_q(13 downto 0));
                        x_lo <= s5_xl + signed(resize(w_wind, 17));
                        x_hi <= s5_xr + signed(resize(w_wind, 17));
                        x_on <= s5_on;
                    when "11" =>
                        -- S1: the centre's wind cell (8 px) and 1/64 position: the first store read
                        v_w := resize(s1_xl, 18) + resize(s1_xr, 18);         -- 2 x centre (Q2) = centre (Q3)
                        if v_w(17) = '1' then
                            le_ra <= (others => '0'); s2_f <= (others => '0');
                        elsif unsigned(v_w(16 downto 6)) >= resize(c_wcm, 11) then
                            le_ra <= c_wcm; s2_f <= (others => '0');
                        else
                            le_ra <= unsigned(v_w(13 downto 6)); s2_f <= unsigned(v_w(5 downto 0));
                        end if;
                        -- the store words are Q5: the interpolation runs on their top 11 bits (Q2)
                        w_d <= signed(resize(w_w1(13 downto 3), 12)) - signed(resize(w_w0(13 downto 3), 12));
                    when "00" =>
                        le_ra <= le_ra + 1;                                    -- the second read
                        -- (W1 - W0) x fr: the low and high 3 bits of fr
                        if s5_f(0) = '1' then v_q0 := resize(w_d, 15); else v_q0 := (others => '0'); end if;
                        if s5_f(1) = '1' then v_q1 := shift_left(resize(w_d, 15), 1); else v_q1 := (others => '0'); end if;
                        if s5_f(2) = '1' then v_q2 := shift_left(resize(w_d, 15), 2); else v_q2 := (others => '0'); end if;
                        w_pa <= (v_q0 + v_q1) + v_q2;
                        if s5_f(3) = '1' then v_q0 := resize(w_d, 15); else v_q0 := (others => '0'); end if;
                        if s5_f(4) = '1' then v_q1 := shift_left(resize(w_d, 15), 1); else v_q1 := (others => '0'); end if;
                        if s5_f(5) = '1' then v_q2 := shift_left(resize(w_d, 15), 2); else v_q2 := (others => '0'); end if;
                        w_pb <= (v_q0 + v_q1) + v_q2;
                    when others =>
                        w_w0 <= unsigned(lb_q(13 downto 0));                  -- the first store word (S1 + 2)
                        -- the wind = W0 + (W1 - W0) fr / 64 (w_w0 still holds this span-side's word)
                        v_s := resize(w_pa, 18) + shift_left(resize(w_pb, 18), 3);
                        v_s := signed(resize(w_w0(13 downto 3), 18)) + shift_right(v_s, 6);
                        w_wind <= unsigned(v_s(10 downto 0));
                end case;

                if e_sc(0) = '1' then
                    -- D1: the edge's cell and 1/8-cell position (phase 3: the left edge, phase 1: the right edge)
                    if e_sc(1) = '1' then v_x := x_lo; dd_r <= '0'; else v_x := x_hi; dd_r <= '1'; end if;
                    -- (positions carry + half a pixel: BP and c_m2 include it)
                    dd_cell <= v_x(16 downto 3); dd_f <= unsigned(v_x(2 downto 0)); dd_on <= x_on;
                else
                    -- D2: part = (film f) >> 3 per channel (the sign is applied at the deposit)
                    for ch in 0 to 2 loop
                        v_ds := resize(unsigned(d_film(9 * ch + 8 downto 9 * ch)), 12);
                        if dd_f(0) = '1' then v_p0 := v_ds; else v_p0 := (others => '0'); end if;
                        if dd_f(1) = '1' then v_p1 := shift_left(v_ds, 1); else v_p1 := (others => '0'); end if;
                        if dd_f(2) = '1' then v_p2 := shift_left(v_ds, 2); else v_p2 := (others => '0'); end if;
                        v_pp := (v_p0 + v_p1) + v_p2;
                        dp_part(9 * ch + 8 downto 9 * ch) <= std_logic_vector(v_pp(11 downto 3));
                    end loop;
                    dp_cell <= dd_cell; dp_f <= dd_f; dp_r <= dd_r; dp_on <= dd_on;
                end if;
            end if;

            ---------------- deposit port: odd clocks the edge's own cell (film - part; the keyline flag when the
            ---------------- edge sits in the cell's first half), even clocks the next cell (part); a right edge
            ---------------- subtracts (the word goes inverted, q_s carries the + 1)
            q_v <= '0'; q_l <= '0';
            if e_loop = '1' then
                if e_sc(0) = '1' then
                    for ch in 0 to 2 loop
                        v_mn(9 * ch + 8 downto 9 * ch) := std_logic_vector(unsigned(d_film(9 * ch + 8 downto 9 * ch))
                                                          - unsigned(dp_part(9 * ch + 8 downto 9 * ch)));
                    end loop;
                    q_a <= dp_cell;
                    if dp_f < 4 then q_f <= '1'; else q_f <= '0'; end if;
                    v_cl := resize(dp_cell, 15);
                else
                    v_mn := dp_part;
                    q_a <= dp_cell + 1;
                    if dp_f >= 4 then q_f <= '1'; else q_f <= '0'; end if;
                    v_cl := resize(dp_cell, 15) + 1;
                end if;
                q_d <= v_mn xor (26 downto 0 => dp_r);
                q_s <= dp_r;
                if dp_on = '1' then
                    if v_cl < 0 then q_l <= '1';
                    elsif v_cl < signed(resize(s_ncell, 15)) then q_v <= '1'; end if;
                end if;
            end if;

            if e_kick = '1' then
                q2_v <= '0'; m2_v <= '0'; e_v <= '0';
                s1_on <= '0'; s5_on <= '0'; x_on <= '0'; dd_on <= '0'; dp_on <= '0';
            end if;

            ---------------- read-modify-write: 1 address, 2 EBR data, 3 fabric + sum (forwarded from the
            ---------------- three deposits before), 4 write
            u1_v <= q_v; u1_a <= unsigned(q_a(9 downto 0)); u1_d <= q_d; u1_f <= q_f; u1_s <= q_s;
            u2_v <= u1_v; u2_a <= u1_a; u2_d <= u1_d; u2_f <= u1_f; u2_s <= u1_s;
            u3_v <= u2_v; u3_a <= u2_a; u3_d <= u2_d; u3_f <= u2_f; u3_s <= u2_s;
            if e_lpar = '0' then u_qf <= cb0_q; else u_qf <= cb1_q; end if;
            u4_v <= u3_v; u4_a <= u3_a; u5_v <= u4_v; u5_a <= u4_a;
            -- forwarding selects for the deposit entering stage 3 (compared with the three ahead of it)
            if u2_v = '1' and u3_v = '1' and u2_a = u3_a then u_m1 <= '1'; else u_m1 <= '0'; end if;
            if u2_v = '1' and u4_v = '1' and u2_a = u4_a then u_m2 <= '1'; else u_m2 <= '0'; end if;
            if u2_v = '1' and u5_v = '1' and u2_a = u5_a then u_m3 <= '1'; else u_m3 <= '0'; end if;
            if u_m1 = '1' then v_sel := u_wd;
            elsif u_m2 = '1' then v_sel := u_wd2;
            elsif u_m3 = '1' then v_sel := u_wd3;
            else v_sel := u_qf; end if;
            u_we <= u3_v;
            u_wd2 <= u_wd; u_wd3 <= u_wd2;
            if u3_v = '1' then
                u_wa <= u3_a;
                u_wd <= (v_sel(27) or u3_f) & f_adds27(v_sel(26 downto 0), u3_d, u3_s);
            end if;
            -- line start: deposits left of x = 0
            if q_l = '1' then l_next <= f_adds27(l_next, q_d, q_s); end if;
            if e_kick = '1' then l_next <= (others => '0'); l_cur <= l_next; end if;
        end if;
    end process p_line;


    -- cell buffer ports: the line engine's bank (e_lpar) gets the read-modify-write, the other the pixel
    -- side's read and clear; the zone sweep clears both
    p_sweep : process(clk)
    begin
        if rising_edge(clk) then
            if s_zone = '1' and s_zc >= 8 and s_zc < 1032 then z_swe <= '1'; else z_swe <= '0'; end if;
            z_swa <= resize(s_zc - 8, 10);
        end if;
    end process p_sweep;

    cb0_ra <= u1_a when e_lpar = '0' else p_ra;
    cb1_ra <= u1_a when e_lpar = '1' else p_ra;
    cb0_wa <= z_swa when z_swe = '1' else u_wa when e_lpar = '0' else p_cwa2;
    cb1_wa <= z_swa when z_swe = '1' else u_wa when e_lpar = '1' else p_cwa2;
    cb0_wd <= (others => '0') when z_swe = '1' or e_lpar = '1' else u_wd;
    cb1_wd <= (others => '0') when z_swe = '1' or e_lpar = '0' else u_wd;
    cb0_we <= '1' when z_swe = '1' else u_we when e_lpar = '0' else p_cwe;
    cb1_we <= '1' when z_swe = '1' else u_we when e_lpar = '1' else p_cwe;

    ---------------------------------------------------------------------------
    -- [S] Camera: luma (or the Osc gusts: two drifting triangle lattices) ->
    -- one horizontal one-pole -> 8-pixel cells -> x the row's gain -> the
    -- vertical slew in the store (loaded directly on the field's first row).
    -- Store port: the camera reads cell c 7 clocks after its end and writes it
    -- 10 clocks after (two fixed phases of 8 after the avid rise; the line
    -- engine's reads sit on the others).
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_e : signed(17 downto 0);
        variable v_t : unsigned(14 downto 0);
        variable v_d : signed(15 downto 0);
        variable v_n : signed(15 downto 0);
        variable v_a : unsigned(20 downto 0);
    begin
        if rising_edge(clk) then
            -- Osc
            if data_in.avid = '1' then
                s_ox <= s_ox + s_oxs;
            elsif s_avq = '1' then
                s_ox <= shift_left(resize(s_ot, 16), 7);
                s_oy <= s_oy + s_oys;
            end if;
            if s_zone = '1' then s_oy <= shift_left(resize(s_ot, 16), 6); end if;
            if s_zgo = '1' then s_ot <= s_ot + 1; end if;
            v_s := resize(f_tri7(s_ox(15 downto 8)), 8) + resize(f_tri7(s_oy(15 downto 8)), 8);
            s_osum <= v_s;

            -- 1: sample (luma above black, 0 .. 239) and its column
            if s_src = '1' then
                s_lin <= s_osum;
            else
                v_l := unsigned(data_in.y(9 downto 2));
                if v_l > 16 then s_lin <= v_l - 16; else s_lin <= (others => '0'); end if;
            end if;
            s_lav <= data_in.avid;
            if data_in.avid = '1' then s_col <= s_col + 1; else s_col <= (others => '0'); end if;
            s_lc <= s_col;
            -- 2: a one-pole across (1/64 a pixel at HD and 720p, 1/32 at SD), restarted at each line start
            s_lav2 <= s_lav;
            if s_lav = '1' and s_lav2 = '0' then
                s_h1 <= s_lin & x"00";
            elsif s_lav = '1' then
                v_e := signed(resize(s_lin & x"00", 18)) - signed(resize(s_h1, 18));
                if s_xs = 4 then v_e := shift_right(v_e, 5); else v_e := shift_right(v_e, 6); end if;
                v_e := signed(resize(s_h1, 18)) + v_e;
                s_h1 <= unsigned(v_e(15 downto 0));
            end if;
            -- 3: cell end (the cell's eighth pixel): the serial gain multiply L7 x g (7 steps, L7 = L / 2), the
            -- product captured at +8 (the next cell end reloads at the same clock)
            s_ce(1 to 10) <= s_ce(0 to 9);
            if s_lav2 = '1' and s_lc(2 downto 0) = "111" then
                s_ce(0) <= '1'; s_ccell <= s_lc(10 downto 3);
                s_cmd <= s_grow; s_cmr <= s_h1(15 downto 9); s_cacc <= (others => '0');
            else
                s_ce(0) <= '0';
                if s_cmr(0) = '1' then v_a := resize(s_cacc, 21) + shift_left(resize(s_cmd, 21), 7);
                else v_a := resize(s_cacc, 21); end if;
                s_cacc <= v_a(20 downto 1);
                s_cmr <= '0' & s_cmr(6 downto 1);
            end if;
            if s_ce(7) = '1' then s_cres <= s_cacc; end if;
            -- store read of the cell at +7, its word in the fabric at +9 (the line engine reads on other phases)
            s_crd <= s_ce(6);
            if s_ce(6) = '1' then s_cra <= s_ccell; end if;
            s_cold <= unsigned(lb_q(13 downto 0));
            -- +9: target T = L7 g >> 5 (>> 4 for Osc, Q5 real px), slew 1/32 a row (1/8 at SD); +10 write
            s_lb_we <= '0';
            if s_ce(9) = '1' then
                if s_src = '1' then v_t := resize(s_cres(19 downto 4), 15); else v_t := resize(s_cres(19 downto 5), 15); end if;
                v_d := signed(resize(v_t, 16)) - signed(resize(s_cold, 16));
                if s_xs = 4 then v_d := shift_right(v_d, 3); else v_d := shift_right(v_d, 5); end if;
                v_n := signed(resize(s_cold, 16)) + v_d;
                if s_cfirst = '1' then v_n := signed(resize(v_t, 16)); end if;
                s_lb_we <= '1'; s_lb_wa <= s_cra;
                s_lb_wd <= "00" & std_logic_vector(v_n(13 downto 0));
            end if;
            -- the row's gain: top at the zone, decreasing each row; the field's first row loads the store
            if s_zone = '1' then
                s_gacc <= resize(c_gtop & x"00", 21);
            elsif s_lav = '0' and s_lav2 = '1' then
                s_gacc <= s_gacc - resize(c_gdec, 21);                  -- 0.35 x the top at the bottom
            end if;
            if s_zgo = '1' then
                s_cfirst <= '1'; s_cseen <= '0';
            elsif s_lav = '1' and s_lav2 = '0' then
                if s_cseen = '1' then s_cfirst <= '0'; end if;
                s_cseen <= '1';
            end if;
            s_grow <= s_gacc(20 downto 8);
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- [P] PIXEL PATH
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_p4  : unsigned(10 downto 0);
        variable v_a, v_b : unsigned(8 downto 0);
        variable v_ix  : unsigned(16 downto 0);
        variable v_dt  : unsigned(8 downto 0);
        variable v_r, v_g, v_bb : signed(19 downto 0);
        variable v_y, v_u, v_v : signed(19 downto 0);
        variable v_h   : unsigned(2 downto 0);
        variable v_vd  : std_logic;
        variable v_ink : std_logic;
    begin
        if rising_edge(clk) then
            -- 0: beam column; 1: cell read (even pixels: the word is cleared two clocks later); 2: word; 3: fabric
            if g_start = '1' then p_x <= (others => '0'); elsif g_avid = '1' then p_x <= p_x + 1; end if;
            p_ra <= p_x(10 downto 1);
            p_par(1) <= p_x(0);
            for k in 2 to 16 loop p_par(k) <= p_par(k - 1); end loop;
            p_cwa <= p_ra; p_cwa2 <= p_cwa;
            p_cwe <= av(2) and not p_par(2);
            if e_lpar = '0' then p3_q <= cb1_q; else p3_q <= cb0_q; end if;
            ls_f <= ls_q;
            if e_row = 1 then p_top <= '1'; else p_top <= '0'; end if;   -- row 0 on screen (row 1 being prepared)
            -- 3 -> 4: the cell sum S (even pixels), modulo 512 per channel, the line starting from the line-start
            -- register; one more step after the line (the cell past the end reads 0: S(n) = S(n - 1))
            if g_start = '1' then
                p_s <= l_cur; p_sp <= l_cur; p_kf <= '0';
            elsif (av(3) = '1' or av(5) = '1') and p_par(3) = '0' then
                p_sp <= p_s;
                p_s <= f_add27(p_s, p3_q(26 downto 0));
                p_kf <= p3_q(27) and av(3);
            end if;
            -- keyer, at stage 4 of the even pixel (S, the deposit flag and the line store word of its cell): the
            -- cell's film hash against the row above's; the store keeps {hash, vertical step}
            if p_par(4) = '0' then
                v_h := resize(c_hash(0) * unsigned(p_s(20 downto 18)), 3) + resize(c_hash(1) * unsigned(p_s(11 downto 9)), 3)
                       + resize(c_hash(2) * unsigned(p_s(2 downto 0)), 3);
                if p_top = '0' and v_h /= unsigned(ls_f(3 downto 1)) then v_vd := '1'; else v_vd := '0'; end if;
                p_kc <= p_kf or v_vd or (ls_f(0) and not p_top);
                ls_wd <= std_logic_vector(v_h) & v_vd;
            end if;
            ls_we <= av(4) and not p_par(4);
            ls_wa <= p_cwa2;
            -- 5 (even pixel: this cell's sum, the one before; odd: the one after) -> 6: P4 = 3 S + S(neighbour), Q2
            -- (channel 0 = R = bits 26:18, 1 = G = 17:9, 2 = B = 8:0)
            for ch in 0 to 2 loop
                -- 3 a + b = 2 a + (S + S'), a = this pixel's own cell
                if p_par(5) = '0' then v_a := unsigned(p_s(26 - 9 * ch downto 18 - 9 * ch));
                else v_a := unsigned(p_sp(26 - 9 * ch downto 18 - 9 * ch)); end if;
                v_b := unsigned(p_s(26 - 9 * ch downto 18 - 9 * ch));
                v_p4 := resize(unsigned(p_sp(26 - 9 * ch downto 18 - 9 * ch)), 11) + resize(v_b, 11);
                p6_p4(ch) <= v_p4 + resize(v_a & '0', 11);
            end loop;
            -- 7: index (Q4) = (P4 << (sh + 2)) + the sky (Gel); 8: table address (saturated) and fraction
            for ch in 0 to 2 loop
                -- (the sky words are 0 in Light)
                v_ix := shift_left(resize(p6_p4(ch), 17), to_integer(c_sh(ch)) + 2);
                p7_ix(ch) <= signed(resize(v_ix, 18)) + resize(p_sky(ch)(16 downto 8), 18);
                if p7_ix(ch)(17) = '1' then
                    p8_ta(ch) <= (others => '0'); p8_fr(ch) <= (others => '0');
                elsif p7_ix(ch)(16 downto 12) /= "00000" then
                    p8_ta(ch) <= (others => '1'); p8_fr(ch) <= (others => '0');
                else
                    p8_ta(ch) <= unsigned(p7_ix(ch)(11 downto 4)); p8_fr(ch) <= unsigned(p7_ix(ch)(3 downto 1));
                end if;
                -- 9: table word (EBR); 10: fabric copy; 11: T - dT fr / 8 (fr = the index's 1/8 steps); 12: Light
                -- inverts
                p9_fr(ch) <= p8_fr(ch); p10_fr(ch) <= p9_fr(ch);
                t_f(ch) <= t_q(ch); t_df(ch) <= t_dq(ch);
                v_dt := resize(t_df(ch) * p10_fr(ch), 9);
                p11_t(ch) <= t_f(ch) - resize(v_dt(8 downto 3), 10);
                p12_c(ch) <= p11_t(ch) xor (9 downto 0 => c_light);           -- Light: 1023 - T
            end loop;
            -- 13: matrix partial products (Y x 256 from 10-bit RGB; U, V x 64 from its top 8 bits; U = Cr,
            -- V = Cb); 14: sums
            v_r := signed(resize(p12_c(0), 20)); v_g := signed(resize(p12_c(1), 20)); v_bb := signed(resize(p12_c(2), 20));
            p13_y1 <= shift_left(v_r, 6) + shift_left(v_r, 1);                     -- 66 R
            p13_y2 <= shift_left(v_g, 7) + v_g + 16384;                            -- 129 G + 64 x 256
            p13_y3 <= shift_left(v_bb, 4) + shift_left(v_bb, 3) + v_bb;            -- 25 B
            v_r := signed(resize(p12_c(0)(9 downto 2), 20)); v_g := signed(resize(p12_c(1)(9 downto 2), 20));
            v_bb := signed(resize(p12_c(2)(9 downto 2), 20));
            p13_u1 <= shift_left(v_r, 7) - shift_left(v_r, 4) + 32768;             -- 112 R + 512 x 64
            p13_u2 <= shift_left(v_g, 6) + shift_left(v_g, 5) - shift_left(v_g, 1);  -- 94 G
            p13_u3 <= shift_left(v_bb, 4) + shift_left(v_bb, 1);                   -- 18 B
            p13_v1 <= shift_left(v_r, 5) + shift_left(v_r, 2) + shift_left(v_r, 1);  -- 38 R
            p13_v2 <= shift_left(v_g, 6) + shift_left(v_g, 3) + shift_left(v_g, 1);  -- 74 G
            p13_v3 <= shift_left(v_bb, 7) - shift_left(v_bb, 4) + 32768;           -- 112 B + 512 x 64
            v_y := p13_y1 + p13_y2 + p13_y3;
            v_u := p13_u1 - p13_u2 - p13_u3;
            v_v := p13_v3 - p13_v1 - p13_v2;
            p14_y <= unsigned(v_y(17 downto 8));                                   -- (the offsets are in y2, u1, v3)
            p14_u <= unsigned(v_u(15 downto 6));
            p14_v <= unsigned(v_v(15 downto 6));
            -- the keyline (Leaded): the cell's key on both of its pixels, one more pixel to the right at HD
            p_ink(6) <= p_kc and av(5);
            for k in 7 to 15 loop p_ink(k) <= p_ink(k - 1); end loop;
            if s_xs = 2 then v_ink := p_ink(14) or p_ink(15); else v_ink := p_ink(14); end if;
            -- 14 -> s_*16: ink or film; black outside the generated avid
            if av(14) = '0' then
                s_y16 <= to_unsigned(64, 10); s_u16 <= to_unsigned(512, 10); s_v16 <= to_unsigned(512, 10);
            elsif s_lead = '1' and v_ink = '1' then
                s_y16 <= C_INK_Y; s_u16 <= C_INK_U; s_v16 <= C_INK_V;
            else
                s_y16 <= p14_y; s_u16 <= p14_u; s_v16 <= p14_v;
            end if;
            s_bah <= s_bah(6 downto 0) & av(14);
            -- the sky (Q12 of the table index): top at the zone, one step a row (the Q16 step >> 4)
            if s_zone = '1' then
                for ch in 0 to 2 loop p_sky(ch) <= shift_left(resize(c_skyt(ch), 17), 8); end loop;
                p_first <= '1';
            elsif g_start = '1' then
                if p_first = '0' then
                    for ch in 0 to 2 loop p_sky(ch) <= p_sky(ch) + resize(shift_right(c_skys(ch), 4), 17); end loop;
                end if;
                p_first <= '0';
            end if;
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- [F] Output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16 (two adjacent
    -- 8-sums, resynced to neutral once 8 blank samples are in), luma [1 2 1]/4
    -- at the same centre, luma 13/16, the blanking gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_cr(0) <= std_logic_vector(s_u16(9 downto 2)) & std_logic_vector(s_v16(9 downto 2));
            for k in 1 to 7 loop s_cr(k) <= s_cr(k - 1); end loop;
            yd(1) <= s_y16;
            for k in 2 to 5 loop yd(k) <= yd(k - 1); end loop;
            -- 17: chroma sums ; luma [1 2 1]
            if s_bah = "00000000" then
                s_bau <= to_unsigned(1024, 11); s_bav <= to_unsigned(1024, 11);
            else
                s_bau <= s_bau + s_u16(9 downto 2) - unsigned(s_cr(7)(15 downto 8));
                s_bav <= s_bav + s_v16(9 downto 2) - unsigned(s_cr(7)(7 downto 0));
            end if;
            s_baud <= s_bau; s_bavd <= s_bav;
            v_s := resize(yd(5), 12) + shift_left(resize(yd(4), 12), 1) + resize(yd(3), 12);
            s_y17 <= v_s(11 downto 2);
            -- 18: chroma out ; luma 13/16
            v_s := resize(s_bau, 12) + s_baud; s_u18 <= v_s(11 downto 2);
            v_s := resize(s_bav, 12) + s_bavd; s_v18 <= v_s(11 downto 2);
            if s_y17 > 64 then v_dl := s_y17 - 64; else v_dl := (others => '0'); end if;
            s_y18 <= s_y17 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            -- (the filters' centre runs three clocks behind the stage names from here: s_*18 holds the pixel of
            -- av(21))  19: a register; 20: the blanking gate; 21: out, with av(C_AV) (= the source avid + 28)
            s_y19 <= s_y18; s_u19 <= s_u18; s_v19 <= s_v18;
            if av(C_AV - 2) = '1' then
                s_y20 <= s_y19; s_u20 <= s_u19; s_v20 <= s_v19;
            else
                s_y20 <= to_unsigned(64, 10); s_u20 <= to_unsigned(512, 10); s_v20 <= to_unsigned(512, 10);
            end if;
            s_y21 <= s_y20; s_u21 <= s_u20; s_v21 <= s_v20;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_y21);
    data_out.u       <= std_logic_vector(s_u21);
    data_out.v       <= std_logic_vector(s_v21);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_sr(C_LAT - 1);
    data_out.avid    <= av(C_AV);

end architecture fountain;
