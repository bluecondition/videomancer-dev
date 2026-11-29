-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Ryoanji v0.1.0 -- Vellum.  The karesansui dry garden of Ryoan-ji, Kyoto: raked white gravel in straight
-- parallel furrows that ring each stone in concentric bands, the straight rake lines ending on the outermost ring.
-- Luma only: U = V = 512 on every pixel.
--
--   stones   up to five rounded ovals (fixed shape and tilt each; P12 grows them in, X / Y pan them, Drift makes
--            them creep on slow orbits).  Per stone the x-normalised metric Q = U^2 + V^2 (U = dx + b dy,
--            V = s dy) runs as a second-order DDA along the line (start values from the engine's per-line
--            program); d = sqrt(A) sqrt(Q) by leading-pair normalisation + a per-stone 256-entry table with
--            linear interpolation (the true distance along the minor axis); r = d - Rp (Rp < 0 = growing in)
--   field    g = min r (Q2 h = 1/8 virtual px).  Ring zone g < Z (K4): band phase = g / s + ring drift;
--            outside: the rake, (y - yc) / s - rake drift (+ the swell under S8 Waves)
--   camera   luma -> 8-pixel cells -> vertical one-pole slew (line store) -> horizontal one-pole slew -> L:
--            the band phase moves by L Gd (the furrows swerve) and the furrows' duty by (L - mean) Kd
--            (an engraving: bright gravel is raked wider, dark gravel deeper)
--   tone     4 steps per band (ridge, flank, groove, flank; Ink: 2; Fine: a groove line), anti-aliased over one
--            AA unit from a per-field coverage table; the zone's outer ring, the stones' rim and body as one
--            overlay; past 2 px per quarter band the furrows fade to their mean grey
--
--   K1  X        pan +-480 virtual px          K2  Y      pan +-270 virtual px
--   K3  Scale    furrow spacing 15 .. 85 virtual px (exponential)
--   K4  Rings    the ring zone's reach 38 .. 441 virtual px (exponential)
--   K5  Drift    bipolar (Hypnos): the rake flows (1), the rings stream out (3/4), the stones creep (-1/6 orbit)
--   K6  Camera   swerve 0.75 band per full swing + engraving 0.8 band about the field mean, at 100 %
--   S7  Glide    Off / On      S8 Rake  Straight / Waves      S9 Tone  Grey / Ink      S10 Weight  Bold / Fine
--   S11 Source   Video / Osc
--   P12 STONES   one small stone .. three (50 %) .. five large stones whose ring systems collide
--
-- The chassis is Vellum corolla's (Kinetic riley shell + Hardline flute's microcoded engine):
--   [A] TIMING AND VIRTUAL COORDINATES   timing-ID steps, vblank zone, width, generated avid, sync delay
--   [B][C] ENGINE                        flute's microcoded engine, run per field (zone start, address 0) and
--                                        per line (line start, address 1); the table fills
--   [D] SOURCE FIELD                     luma (or the Osc lattice) -> cells -> slews -> camera level
--   [E] GARDEN                           stones, zone, band phase, tone, overlay
--   [F] OUTPUT CONDITIONING              luma [1 2 1]/4, 13/16 toward black, blanking gate
--
-- Stage numbering: stage 1 is the generated avid's own clock; a register "at stage S" holds pixel n during the
-- clock T + S + n (T = the g_start clock).  The output register is at stage C_LAT - 3 and the generated avid lands
-- 4 clocks after the delayed source avid (the shell's parity-locked start), so output column j shows pixel j + 4
-- on screen column j + 4.  One latency (44) in every mode.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.ryoanji_pkg.all;
use work.all;

architecture ryoanji of program_top is
    constant C_LAT : integer := 44;   -- = processing_delay_clks

    ---------------------------------------------------------------------------
    -- [A] timing-ID steps
    ---------------------------------------------------------------------------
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
    -- clamp(16 + x, 0, 32)
    function f_cl32(x : signed(9 downto 0)) return unsigned is
        variable v : signed(10 downto 0);
    begin
        v := resize(x, 11) + 16;
        if v < 0 then return to_unsigned(0, 6);
        elsif v > 32 then return to_unsigned(32, 6);
        else return unsigned(v(5 downto 0)); end if;
    end function;

    attribute no_rw_check : boolean;

    -- tone levels (0 .. 219; luma = 64 + 4 tone)
    constant LV_R    : integer := 219;    -- Grey: ridge, flank, groove
    constant LV_F    : integer := 140;
    constant LV_G    : integer := 55;
    constant LV_GND  : integer := 188;    -- Fine: ground, line
    constant LV_LINE : integer := 39;
    constant LV_RIM  : integer := 105;    -- stones (Grey)
    constant LV_BODY : integer := 22;
    constant LV_W    : integer := 219;    -- Ink
    constant LV_MG   : integer := 138;    -- the band's mean: Grey, Ink
    constant LV_MI   : integer := 110;

    type t_u28x5 is array (0 to 3) of unsigned(27 downto 0);    -- (one per stone: four)
    type t_s19x5 is array (0 to 3) of signed(18 downto 0);
    type t_u24x5 is array (0 to 4) of unsigned(23 downto 0);
    type t_u13x5 is array (0 to 4) of unsigned(12 downto 0);
    type t_u4x5  is array (0 to 4) of unsigned(3 downto 0);
    type t_u5x5  is array (0 to 4) of unsigned(4 downto 0);
    type t_u8x5  is array (0 to 4) of unsigned(7 downto 0);
    type t_u9x5  is array (0 to 4) of unsigned(8 downto 0);
    type t_u12x5 is array (0 to 4) of unsigned(11 downto 0);
    type t_u14x5 is array (0 to 3) of unsigned(13 downto 0);
    type t_s15x5 is array (0 to 3) of signed(14 downto 0);
    type t_slv16x5 is array (0 to 4) of std_logic_vector(15 downto 0);

    -- [A] timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_wc   : unsigned(1 downto 0) := (others => '0');     -- AA unit: 1 / 1.5 / 2 / 3 virtual px
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal w_dxm  : unsigned(10 downto 0);     -- the beam's pre-pixel: its distance left of the centre (h)
    signal c_dd   : unsigned(7 downto 0) := to_unsigned(32, 8);   -- the stones' second difference 8 xs^2
    signal c_kv   : unsigned(2 downto 0) := to_unsigned(4, 3);    -- camera slews

    -- [A] generated avid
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
    signal s_gav_sr   : t_bit_shift := (others => '0');   -- s_gav_sr(k): pixels 0 .. W - 1 at stage k + 2
    signal s_field_q  : std_logic := '1';
    signal s_st       : std_logic_vector(0 to 15) := (others => '0');   -- s_st(k) = g_start delayed k + 1

    -- switches (latched at the zone start)
    signal s_glide : std_logic := '1';
    signal s_waves, s_ink, s_fine, s_src : std_logic := '0';
    signal c_Lm   : unsigned(7 downto 0) := (others => '0');       -- mean camera level of the last fields

    -- [B][C] THE ENGINE (Hardline flute's): micro-op = 4-bit opcode + 12-bit operand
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
    constant OP_SPC  : std_logic_vector(3 downto 0) := x"F";      -- 0 return, 1 halt, 2 normalise
    signal rf_ram : t_c_ry_rfi := C_RY_RFI;
    attribute no_rw_check of rf_ram : signal is true;
    signal rf_q  : std_logic_vector(31 downto 0) := (others => '0');
    signal e_run : std_logic := '0';
    signal e_ph  : unsigned(1 downto 0) := "11";
    signal e_pc, e_lr : unsigned(9 downto 0) := (others => '0');
    signal e_ir  : std_logic_vector(15 downto 0) := x"F001";
    signal e_irf : std_logic_vector(15 downto 0) := x"F001";
    signal x_mul, x_shr, x_nrm, x_halt, x_out, x_st : std_logic := '0';
    signal x_gate, x_subr, x_shift, x_cz : std_logic := '0';
    signal e_acc, e_b : signed(36 downto 0) := (others => '0');
    signal e_cnt : unsigned(4 downto 0) := (others => '0');
    signal e_out : std_logic;
    signal w_in  : unsigned(15 downto 0);
    signal ft_adr : unsigned(9 downto 0) := (others => '0');
    signal ft_q  : std_logic_vector(15 downto 0) := (others => '0');
    signal e_vy  : unsigned(18 downto 0) := (others => '0');       -- the next line's y (Q8 virtual lines)

    -- the engine's outputs
    signal c_MS   : unsigned(9 downto 0) := to_unsigned(910, 10);     -- 1 / s mantissa, and its shift
    signal c_ES   : unsigned(1 downto 0) := "10";                     -- the product's shift = c_ES
    signal c_PR   : unsigned(15 downto 0) := (others => '0');
    signal c_ZQ   : unsigned(11 downto 0) := to_unsigned(1040, 12);
    signal c_BW   : unsigned(7 downto 0) := to_unsigned(35, 8);
    signal c_RIM  : unsigned(7 downto 0) := to_unsigned(94, 8);
    signal c_WS, c_W0 : unsigned(19 downto 0) := (others => '0');
    signal c_GD, c_KD : unsigned(15 downto 0) := (others => '0');
    signal c_ET0  : signed(17 downto 0) := (others => '0');
    signal c_CST  : unsigned(15 downto 0) := to_unsigned(189, 16);
    signal c_CSH  : std_logic := '0';
    signal c_RP   : t_s15x5 := (others => (others => '0'));
    signal st_Q   : t_u28x5 := (others => (others => '1'));
    signal st_D   : t_s19x5 := (others => (others => '0'));
    signal st_RB  : unsigned(15 downto 0) := (others => '0');
    signal l_rb   : unsigned(15 downto 0) := (others => '0');

    -- [C] table fills (started by the engine's T0 output)
    signal f_run  : std_logic := '0';
    signal f_i    : unsigned(8 downto 0) := (others => '0');
    signal f_dt   : unsigned(15 downto 0) := (others => '0');
    signal f_et   : signed(18 downto 0) := (others => '0');
    signal f_ct   : unsigned(19 downto 0) := (others => '0');
    signal f_we   : std_logic := '0';
    signal f_wa   : unsigned(8 downto 0) := (others => '0');
    signal f_dwd, f_ewd : unsigned(15 downto 0) := (others => '0');
    signal f_cwd  : unsigned(7 downto 0) := (others => '0');
    type t_t16 is array (0 to 255) of unsigned(15 downto 0);
    signal dt_ram, et_ram : t_t16 := (others => (others => '0'));
    attribute no_rw_check of dt_ram : signal is true;
    attribute no_rw_check of et_ram : signal is true;
    signal dt_q, et_q, dt_f, et_f : unsigned(15 downto 0) := (others => '0');
    type t_ct is array (0 to 511) of unsigned(7 downto 0);
    signal ct_ram : t_ct := (others => (others => '0'));
    attribute no_rw_check of ct_ram : signal is true;
    signal ct_a : unsigned(8 downto 0) := (others => '0');
    signal ct_q, ct_f : unsigned(7 downto 0) := (others => '0');

    -- [D] source field
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    signal s_sl  : unsigned(7 downto 0) := (others => '0');
    signal s_avd : std_logic_vector(1 to 3) := (others => '0');    -- data_in.avid delayed
    signal c_cnt : unsigned(2 downto 0) := (others => '0');
    signal c_idx, c_ei : unsigned(7 downto 0) := (others => '0');
    signal c_sum : unsigned(10 downto 0) := (others => '0');
    signal c_val : unsigned(7 downto 0) := (others => '0');
    signal c_em, c_em2 : std_logic := '0';
    signal c_ei2 : unsigned(7 downto 0) := (others => '0');
    signal c_dq  : signed(12 downto 0) := (others => '0');
    signal c_v16 : unsigned(11 downto 0) := (others => '0');
    signal c_lf  : unsigned(11 downto 0) := (others => '0');
    signal s_fl  : std_logic := '0';
    type t_ls is array (0 to 255) of unsigned(15 downto 0);
    signal ls_ram : t_ls := (others => (others => '0'));
    attribute no_rw_check of ls_ram : signal is true;
    signal ls_ra, ls_wa : unsigned(7 downto 0) := (others => '0');
    signal ls_q, ls_wd : unsigned(15 downto 0) := (others => '0');
    signal ls_f  : unsigned(11 downto 0) := (others => '0');
    signal ls_we : std_logic := '0';
    signal q_cur, r_c0, h_s : unsigned(11 downto 0) := (others => '0');
    signal lm_acc : unsigned(27 downto 0) := (others => '0');      -- running mean of the camera level, Q20
    signal l_a   : unsigned(7 downto 0) := (others => '0');

    -- [E] stones (stages 2 .. 16): four DDAs; two square-root units (stones 0 + 1 and 2 + 3 share one each,
    -- on alternate pixels, the missing pixels interpolated)
    type t_u28x3 is array (0 to 1) of unsigned(27 downto 0);
    type t_u24x3 is array (0 to 1) of unsigned(23 downto 0);
    type t_u13x3 is array (0 to 1) of unsigned(12 downto 0);
    type t_u4x3  is array (0 to 2) of unsigned(3 downto 0);
    type t_u5x3  is array (0 to 2) of unsigned(4 downto 0);
    type t_u9x3  is array (0 to 2) of unsigned(8 downto 0);
    type t_u12x3 is array (0 to 1) of unsigned(11 downto 0);
    type t_u14x3 is array (0 to 1) of unsigned(13 downto 0);
    type t_slv16x3 is array (0 to 1) of std_logic_vector(15 downto 0);
    signal s2_q  : t_u28x5 := (others => (others => '1'));
    signal s2_d  : t_s19x5 := (others => (others => '0'));
    signal s2_par : std_logic := '0';                                -- pixel parity at stage 2
    signal s3_lo : t_u24x3 := (others => (others => '0'));
    signal s3_sat : std_logic_vector(0 to 1) := (others => '0');
    signal s3_k, s4_k, s5_k, s6_k, s7_k, s8_k : t_u4x3 := (others => (others => '0'));
    signal s3_p, s4_p, s5_p, s6_p, s7_p, s8_p, s9_p, s10_p, s11_p : std_logic := '0';
    signal s4_m  : t_u13x3 := (others => (others => '0'));
    signal sq_a  : t_u9x3 := (others => (others => '0'));
    signal sq_q  : t_slv16x3 := (others => (others => '0'));
    signal s5_f, s6_f, s7_f : t_u5x3 := (others => (others => '0'));
    signal s7_t  : t_u12x3 := (others => (others => '0'));
    signal s7_s  : t_u4x3 := (others => (others => '0'));
    signal s8_v, s9_d, s10_d, s11_d : t_u14x3 := (others => (others => '0'));
    signal s12_d : t_u14x5 := (others => (others => '0'));
    signal s12_x : t_u14x3 := (others => (others => '0'));
    signal s13_r : t_s15x5 := (others => (others => '0'));
    signal s14_m01, s14_m23, s15_g, s16_g : signed(14 downto 0) := (others => '0');

    -- [E] garden pixel path (stages 14 .. 31)
    signal s17_inz, s18_inz, s19_inz, s20_inz : std_logic := '0';
    signal s17_gc : unsigned(11 downto 0) := (others => '0');
    -- the overlay chain (stages 17 .. 23): region 0 = the ring zone's outer line, 1 = the rim edge, 2 = the body edge
    signal oa_tz, oa_tr, oa_g : signed(14 downto 0) := (others => '0');
    signal oa_b, oa_s : std_logic := '0';
    signal ob_rg, oc_rg, od_rg, oe_rg : unsigned(1 downto 0) := (others => '0');
    signal ob_atz : unsigned(6 downto 0) := (others => '0');
    signal ob_ng, ob_ntr : signed(7 downto 0) := (others => '0');
    signal oc_e   : signed(6 downto 0) := (others => '0');
    signal od_c, oe_c : unsigned(5 downto 0) := (others => '0');
    signal od_aa  : signed(9 downto 0) := (others => '0');
    signal od2_rg : unsigned(1 downto 0) := (others => '0');
    signal oe_pr  : signed(14 downto 0) := (others => '0');
    signal of_lo  : unsigned(7 downto 0) := (others => '0');
    signal of_ao  : unsigned(5 downto 0) := (others => '0');
    signal s18_ph, s18_pl : unsigned(15 downto 0) := (others => '0');
    signal s19_pp : unsigned(21 downto 0) := (others => '0');
    signal s20_fbr : unsigned(15 downto 0) := (others => '0');
    signal w_ph   : unsigned(19 downto 0) := (others => '0');      -- the swell's phase (pixel n at stage 14)
    signal wv_a   : unsigned(7 downto 0) := (others => '0');
    signal wv_q   : std_logic_vector(15 downto 0) := (others => '0');
    signal s18_wq, s19_wq : unsigned(1 downto 0) := (others => '0');
    signal s20_wv : unsigned(15 downto 0) := (others => '0');
    signal s21_fs, s21_cd, s22_fb, s23_a : unsigned(15 downto 0) := (others => '0');
    signal s21_dl, s22_dl, s23_dl : signed(15 downto 0) := (others => '0');
    signal s24_v  : signed(17 downto 0) := (others => '0');
    signal s25_dv : signed(17 downto 0) := (others => '0');
    signal s25_n, s25_f, s26_n, s26_f, s27_n, s27_f, s28_n, s28_f : unsigned(1 downto 0) := (others => '0');
    signal s26_x  : unsigned(16 downto 0) := (others => '0');
    signal s29_n, s29_f, s30_f, s31_t : unsigned(7 downto 0) := (others => '0');
    signal s30_p, s32_p : signed(14 downto 0) := (others => '0');
    signal s32_t : unsigned(7 downto 0) := (others => '0');
    signal s33_y, s34_y, s35_y : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal c_L0, c_L1, c_L2 : unsigned(7 downto 0) := (others => '0');
    signal c_EF   : unsigned(15 downto 0) := to_unsigned(29127, 16);
    -- the overlay's delay line (written at stage 17, read back at stage 28)
    type t_dl is array (0 to 255) of std_logic_vector(15 downto 0);
    signal dl_ram : t_dl := (others => (others => '0'));
    attribute no_rw_check of dl_ram : signal is true;
    signal dl_wp  : unsigned(7 downto 0) := (others => '0');
    signal dl_q, dl_f : std_logic_vector(15 downto 0) := (others => '0');

    -- [F] output conditioning
    type t_u10 is array (natural range <>) of unsigned(9 downto 0);
    signal s_yd : t_u10(1 to 3) := (others => to_unsigned(64, 10));
    signal so_ya : unsigned(11 downto 0) := (others => '0');
    signal so_yb : unsigned(9 downto 0) := (others => '0');
    signal so_y1, so_y2, so_y3 : unsigned(9 downto 0) := to_unsigned(64, 10);

begin

    ---------------------------------------------------------------------------
    -- ROMs and RAMs (one write statement each; registered reads)
    ---------------------------------------------------------------------------
    -- square-root tables (stage 5 address, stage 6 data)
    p_sq0 : process(clk) begin if rising_edge(clk) then sq_q(0) <= C_RY_SQP0(to_integer(sq_a(0))); end if; end process;
    p_sq1 : process(clk) begin if rising_edge(clk) then sq_q(1) <= C_RY_SQP1(to_integer(sq_a(1))); end if; end process;
    -- the swell (stage 18 address, stage 19 data)
    p_wav : process(clk) begin if rising_edge(clk) then wv_q <= C_RY_WAV(to_integer(wv_a)); end if; end process;

    -- camera tables (written in the vblank zone, read by the pixel path)
    p_dt : process(clk)
    begin
        if rising_edge(clk) then
            dt_q <= dt_ram(to_integer(l_a));
            if f_we = '1' and f_wa(8) = '0' then dt_ram(to_integer(f_wa(7 downto 0))) <= f_dwd; end if;
        end if;
    end process p_dt;
    p_et : process(clk)
    begin
        if rising_edge(clk) then
            et_q <= et_ram(to_integer(l_a));
            if f_we = '1' and f_wa(8) = '0' then et_ram(to_integer(f_wa(7 downto 0))) <= f_ewd; end if;
        end if;
    end process p_et;
    -- coverage table (stage 27 address, 28 data)
    p_ct : process(clk)
    begin
        if rising_edge(clk) then
            ct_q <= ct_ram(to_integer(ct_a));
            if f_we = '1' then ct_ram(to_integer(f_wa)) <= f_cwd; end if;
        end if;
    end process p_ct;
    -- camera cell line store: read at mid-cell, written after the cell (never the same address in one clock)
    p_ls : process(clk)
    begin
        if rising_edge(clk) then
            ls_q <= ls_ram(to_integer(ls_ra));
            if ls_we = '1' then ls_ram(to_integer(ls_wa)) <= ls_wd; end if;
        end if;
    end process p_ls;
    -- the overlay's delay line: 6 clocks between the write and the read address (written at 23, read at 31)
    p_dl : process(clk)
    begin
        if rising_edge(clk) then
            dl_q <= dl_ram(to_integer(dl_wp - 6));
            dl_ram(to_integer(dl_wp)) <= std_logic_vector(resize(of_ao, 8)) & std_logic_vector(of_lo);
        end if;
    end process p_dl;

    -- [A] the beam's pre-pixel by video mode
    w_dxm <= to_unsigned(1444, 11) when s_xs = 4 else to_unsigned(1923, 11) when s_xs = 3 else to_unsigned(1922, 11);

    ---------------------------------------------------------------------------
    -- [A] TIMING AND VIRTUAL COORDINATES, per-field latches
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_ys  <= f_vstep_y(s_tid);
            s_xsr <= f_vstep_x(s_tid);

            -- [A] vblank zone: no avid for 1024 clocks
            if data_in.avid = '1' then
                s_idle <= (others => '0');
            elsif s_idle /= 1023 then
                s_idle <= s_idle + 1;
            end if;
            if s_idle = 1023 then s_zone <= '1'; else s_zone <= '0'; end if;
            s_zone_d <= s_zone;
            s_zgo <= s_zone and not s_zone_d;

            -- [A] width: source avid pixels per line, max over the field
            s_avq <= data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
            end if;

            -- [A][B] per-field latches
            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                s_glide <= registers_in(6)(0);
                s_waves <= registers_in(6)(1);
                s_ink   <= registers_in(6)(2);
                s_fine  <= registers_in(6)(3);
                s_src   <= registers_in(6)(4);
                c_Lm    <= lm_acc(27 downto 20);
                s_xs    <= s_xsr;
                case to_integer(s_xsr) is                  -- Osc step, the stones' second difference
                    when 4      => s_oxs <= to_unsigned(204, 9); c_dd <= to_unsigned(128, 8);
                    when 3      => s_oxs <= to_unsigned(153, 9); c_dd <= to_unsigned(72, 8);
                    when others => s_oxs <= to_unsigned(102, 9); c_dd <= to_unsigned(32, 8);
                end case;
                -- the anti-aliasing unit: 1 v-px at 1080p, 1.5 at 1080i / 720p, 2 at 480p / 576p, 3 at 480i / 576i
                if s_xsr = 4 then
                    if s_ys >= 960 then s_wc <= "11"; else s_wc <= "10"; end if;
                elsif s_xsr = 3 or s_ys >= 512 then s_wc <= "01";
                else s_wc <= "00"; end if;
                -- the camera's vertical slew: 1/16 per line at 1080p, 1/8 at 720p / 1080i / 480p / 576p, 1/4 at 480i / 576i
                if s_ys < 320 then c_kv <= to_unsigned(4, 3);
                elsif s_ys < 640 then c_kv <= to_unsigned(3, 3);
                else c_kv <= to_unsigned(2, 3); end if;
            end if;
            g_wm1 <= s_w - 1;
            case to_integer(unsigned(s_tid)) is          -- Osc vertical step: ys * 121 / 256
                when 0          => s_oys <= to_unsigned(537, 10);
                when 4          => s_oys <= to_unsigned(272, 10);
                when 8          => s_oys <= to_unsigned(453, 10);
                when 12         => s_oys <= to_unsigned(226, 10);
                when 5 | 6 | 14 => s_oys <= to_unsigned(181, 10);
                when 1 | 2 | 10 => s_oys <= to_unsigned(242, 10);
                when others     => s_oys <= to_unsigned(121, 10);
            end case;

            -- [A] sync delay, generated-avid and start-pulse shift registers (field_n is tied high by the
            -- core on every input, so it only gets a register)
            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_gav_sr(i) <= s_gav_sr(i - 1);
            end loop;
            s_field_q <= data_in.field_n;
            s_st <= g_start & s_st(0 to 14);
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- [B][C] THE ENGINE (Hardline flute's).  Started at every zone start from
    -- address 0 (the per-field program, which ends with line 0) and at every
    -- line start from address 1 (the per-line program: the next line's rake
    -- phase and the stones' start values), so a stalled or garbled run cannot
    -- outlive a line.  Three clocks per micro-op, serial multiply (18 steps) and
    -- shift.  ACC = 37 bits; MUL = ACC(17:0) x operand(17:0), both signed.
    ---------------------------------------------------------------------------
    with e_irf(3 downto 0) select w_in <=
        resize(s_xs, 16)            when x"8",
        resize(s_ys, 16)            when x"9",
        resize(s_wc, 16)            when x"A",
        unsigned(ft_q)              when x"B",
        resize(e_cnt, 16)           when x"C",
        resize(c_Lm, 16)            when x"D",
        resize(w_dxm, 16)           when x"E",
        resize(e_vy(18 downto 6), 16) when x"F",
        resize(unsigned(registers_in(to_integer(unsigned(e_irf(2 downto 0))))), 16) when others;

    e_out <= '1' when e_run = '1' and e_ph = "10" and x_out = '1' else '0';

    p_eng : process(clk)
        variable v_op  : std_logic_vector(3 downto 0);
        variable v_arg : std_logic_vector(11 downto 0);
        variable v_gate, v_sub, v_shift, v_last, v_cond, v_fetch, v_nz : std_logic;
        variable v_bx  : signed(36 downto 0);
        variable v_t   : signed(37 downto 0);
        variable v_sum : signed(36 downto 0);
        variable v_u   : signed(18 downto 0);
        variable v_d   : signed(18 downto 0);
        variable v_is  : unsigned(16 downto 0);
    begin
        if rising_edge(clk) then
            v_op := e_irf(15 downto 12);
            v_arg := e_irf(11 downto 0);
            v_fetch := '0';
            ft_q <= C_RY_FT(to_integer(ft_adr));
            if e_ph = "00" then
                rf_q <= rf_ram(to_integer(unsigned(e_ir(7 downto 0))));
            end if;
            if e_run = '1' and e_ph = "10" and x_st = '1' then
                rf_ram(to_integer(unsigned(e_irf(7 downto 0)))) <= std_logic_vector(e_acc(31 downto 0));
            end if;

            -- the next line's y: cleared in the zone (line 0), stepped at every line start
            if s_zone = '1' then
                e_vy <= (others => '0');
            elsif g_start = '1' then
                e_vy <= e_vy + resize(s_ys, 19);
            end if;

            if s_zgo = '1' then
                e_run <= '1'; e_pc <= (others => '0'); e_ph <= "11";
            elsif g_start = '1' then
                e_run <= '1'; e_pc <= to_unsigned(1, 10); e_ph <= "11";
            elsif e_run = '1' then
                case e_ph is
                    when "11" =>                          -- fetch (first micro-op)
                        v_fetch := '1';
                        e_ph <= "00";
                    when "00" =>                          -- register-file read
                        e_irf <= e_ir;
                        e_ph <= "01";
                    when "01" =>                          -- operand, accumulator clear, next address
                        case v_op is
                            when OP_LD | OP_ADD | OP_SUB => e_b <= resize(signed(rf_q), 37);
                            when OP_LDI | OP_ADDI | OP_SUBI => e_b <= resize(signed(v_arg), 37);
                            when OP_IN   => e_b <= signed(resize(w_in, 37));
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
                        elsif v_op = OP_SHR then e_cnt <= unsigned(v_arg(4 downto 0)) - 1;
                        elsif v_op = OP_SPC then e_cnt <= (others => '0'); end if;
                        case v_arg(2 downto 0) is
                            when "000"  => v_cond := e_acc(36);
                            when "001"  => v_cond := s_glide;
                            when "010"  => v_cond := s_waves;
                            when "011"  => v_cond := s_fine;
                            when "100"  => v_cond := s_src;
                            when "101"  => v_cond := s_ink;
                            when others => v_cond := '0';
                        end case;
                        v_cond := v_cond xor v_arg(3);
                        if v_op = OP_SKIP and v_cond = '1' then e_pc <= e_pc + 2;
                        elsif v_op = OP_JMP then e_pc <= unsigned(v_arg(9 downto 0));
                        elsif v_op = OP_CALL then e_pc <= unsigned(v_arg(9 downto 0)); e_lr <= e_pc + 1;
                        elsif v_op = OP_SPC and v_arg(1 downto 0) = "00" then e_pc <= e_lr;
                        else e_pc <= e_pc + 1; end if;
                        x_mul <= '0'; x_shr <= '0'; x_nrm <= '0'; x_halt <= '0'; x_out <= '0'; x_st <= '0';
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
                            when OP_SPC  => x_nrm <= v_arg(1); x_halt <= v_arg(0) and not v_arg(1);
                            when others  => null;
                        end case;
                        e_ph <= "10";
                    when others =>                        -- execute (the adder sees registers only)
                        v_gate := x_gate; v_sub := x_subr; v_shift := x_shift; v_last := '1';
                        if e_acc(36 downto 5) = 0 then v_nz := '0'; else v_nz := '1'; end if;
                        if v_gate = '0' then v_bx := (others => '0');
                        elsif v_sub = '1' then v_bx := not e_b;
                        else v_bx := e_b; end if;
                        v_t := (e_acc & '1') + (v_bx & (v_sub and v_gate));
                        v_sum := v_t(37 downto 1);
                        if x_mul = '1' or x_shr = '1' then
                            if x_cz = '0' then v_last := '0'; end if;
                            e_cnt <= e_cnt - 1;
                            if e_cnt = 1 then x_cz <= '1'; x_subr <= x_mul; end if;
                            if x_mul = '1' then x_gate <= v_sum(1); end if;
                        elsif x_nrm = '1' and v_nz = '1' then
                            v_shift := '1'; v_last := '0';
                            e_cnt <= e_cnt + 1;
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
                e_ir <= C_RY_UC(to_integer(e_pc));
            end if;

            -- the engine's output registers
            if e_out = '1' then
                v_is := unsigned(e_acc(16 downto 0));
                v_u := e_acc(18 downto 0);
                case to_integer(s_xs) is              -- 4 xs u + 4 xs^2 (the DDA's first difference)
                    when 4      => v_d := shift_left(v_u, 4) + 64;
                    when 3      => v_d := shift_left(v_u, 3) + shift_left(v_u, 2) + 36;
                    when others => v_d := shift_left(v_u, 3) + 16;
                end case;
                case to_integer(unsigned(e_irf(4 downto 0))) is
                    when 0  => ft_adr <= unsigned(e_acc(9 downto 0));
                    when 1  =>                         -- 1 / s: a 12-bit mantissa and the product's shift
                        if v_is(16) = '1' then c_MS <= v_is(16 downto 7); c_ES <= "00";
                        elsif v_is(15) = '1' then c_MS <= v_is(15 downto 6); c_ES <= "01";
                        elsif v_is(14) = '1' then c_MS <= v_is(14 downto 5); c_ES <= "10";
                        else c_MS <= v_is(13 downto 4); c_ES <= "11"; end if;
                    when 2  => c_PR  <= unsigned(e_acc(15 downto 0));
                    when 3  => c_ZQ  <= unsigned(e_acc(11 downto 0));
                    when 4  => c_BW  <= unsigned(e_acc(7 downto 0));
                    when 5  => c_RIM <= unsigned(e_acc(7 downto 0));
                    when 6  => c_EF  <= to_unsigned(32768, 16) - unsigned(e_acc(15 downto 0));
                    when 7  => c_WS  <= unsigned(e_acc(19 downto 0));
                    when 8  => c_W0  <= unsigned(e_acc(19 downto 0));
                    when 9  => c_GD  <= unsigned(e_acc(15 downto 0));
                    when 10 => c_KD  <= unsigned(e_acc(15 downto 0));
                    when 11 => c_ET0 <= e_acc(17 downto 0);
                    when 12 => c_CST <= resize(unsigned(e_acc(14 downto 0)), 16); c_CSH <= e_acc(15);
                    when 14 => c_RP(0) <= e_acc(14 downto 0);
                    when 15 => c_RP(1) <= e_acc(14 downto 0);
                    when 16 => c_RP(2) <= e_acc(14 downto 0);
                    when 17 => c_RP(3) <= e_acc(14 downto 0);
                    when 19 => st_RB <= unsigned(e_acc(15 downto 0));
                    when 20 => st_D(0) <= v_d;
                    when 21 => st_D(1) <= v_d;
                    when 22 => st_D(2) <= v_d;
                    when 23 => st_D(3) <= v_d;
                    when 25 => st_Q(0) <= unsigned(e_acc(27 downto 0));
                    when 26 => st_Q(1) <= unsigned(e_acc(27 downto 0));
                    when 27 => st_Q(2) <= unsigned(e_acc(27 downto 0));
                    when 28 => st_Q(3) <= unsigned(e_acc(27 downto 0));
                    when 18 => c_L0 <= unsigned(e_acc(7 downto 0));
                    when 24 => c_L1 <= unsigned(e_acc(7 downto 0));
                    when 29 => c_L2 <= unsigned(e_acc(7 downto 0));
                    when others => null;
                end case;
            end if;
        end if;
    end process p_eng;

    ---------------------------------------------------------------------------
    -- [C] TABLE FILLS (vblank zone, started by the engine's T0 output), one
    -- entry per clock into all three tables:
    --   DT(L) = L Gd mod 1 band (the swerve),  ET(L) = clamp(ET0 + L Kd, +-1/4 band) (the engraving),
    --   CT(j) = min(32, (32768 + CST / 2 + j CST) / 2048) (the coverage of the near side, /32)
    ---------------------------------------------------------------------------
    p_fill : process(clk)
    begin
        if rising_edge(clk) then
            f_we <= '0';
            if e_out = '1' and e_irf(4 downto 0) = "01101" then
                f_run <= '1'; f_i <= (others => '0');
                f_dt <= (others => '0');
                f_et <= resize(c_ET0, 19);
                f_ct <= to_unsigned(32768, 20) + resize(c_CST(15 downto 1), 20);
            elsif f_run = '1' then
                f_we <= '1'; f_wa <= f_i;
                f_dwd <= f_dt;
                if f_et > 16383 then f_ewd <= to_unsigned(16383, 16);
                elsif f_et < -16384 then f_ewd <= unsigned(to_signed(-16384, 16));
                else f_ewd <= unsigned(f_et(15 downto 0)); end if;
                if f_ct(19 downto 11) >= 32 then f_cwd <= to_unsigned(32, 8);
                else f_cwd <= resize(f_ct(15 downto 11), 8); end if;
                f_dt <= f_dt + c_GD;
                f_et <= f_et + signed(resize(c_KD, 19));
                f_ct <= f_ct + resize(c_CST, 20);
                f_i <= f_i + 1;
                if f_i = 511 then f_run <= '0'; end if;
            end if;
        end if;
    end process p_fill;

    ---------------------------------------------------------------------------
    -- [A] Generated avid (parity-locked start 3/4 clocks after the source's
    -- avid rise, field-latched width)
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
    -- [D] SOURCE FIELD: luma (or the Osc lattice) -> 8-pixel cells -> vertical
    -- one-pole slew per cell in a line store (the first line of a field loads
    -- it) -> horizontal one-pole slew per pixel (restarted from the line above's
    -- first cell) -> camera level 0 .. 255.  The pixel path taps the slew (the
    -- camera is never shown, so it need not be aligned to the pixel).
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_n : unsigned(10 downto 0);
        variable v_d : signed(12 downto 0);
        variable v_q : signed(12 downto 0);
        variable v_h : signed(12 downto 0);
        variable v_g : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            -- oscillator: 2-D triangle lattice, 640 x 540 virtual px, drifting; both phases restart in the
            -- zone (Hardline dazzle's fix of riley's line-0 phase)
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

            -- 1: the source sample: (luma >> 2) - 16, or the lattice
            v_l := unsigned(data_in.y(9 downto 2));
            if s_src = '1' then s_sl <= s_osum;
            elsif v_l > 16 then s_sl <= v_l - 16;
            else s_sl <= (others => '0'); end if;
            s_avd <= data_in.avid & s_avd(1 to 2);

            -- 2: cells of 8 samples; the cell's line-store word is read at its 4th sample
            c_em <= '0';
            if s_avd(1) = '1' and s_avd(2) = '0' then
                c_sum <= resize(s_sl, 11); c_cnt <= to_unsigned(1, 3); c_idx <= (others => '0');
            elsif s_avd(1) = '1' then
                if c_cnt = 7 then
                    v_n := c_sum + s_sl;
                    c_val <= v_n(10 downto 3); c_em <= '1'; c_ei <= c_idx;
                    c_sum <= (others => '0'); c_idx <= c_idx + 1;
                else
                    c_sum <= c_sum + s_sl;
                end if;
                c_cnt <= c_cnt + 1;
            end if;
            if c_cnt = 3 then ls_ra <= c_idx; end if;
            ls_f <= ls_q(11 downto 0);

            -- 3: the vertical slew q += (16 cell - q) >> kv (the first line of a field loads 16 cell)
            if s_zone = '1' then s_fl <= '1';
            elsif s_avd(2) = '1' and s_avd(1) = '0' then s_fl <= '0'; end if;
            ls_we <= '0';
            c_em2 <= c_em; c_ei2 <= c_ei;
            if c_em = '1' then                                  -- the slew's step, then its sum
                v_d := signed(resize(c_val & "0000", 13)) - signed(resize(ls_f, 13));
                case to_integer(c_kv) is
                    when 4      => c_dq <= shift_right(v_d, 4);
                    when 3      => c_dq <= shift_right(v_d, 3);
                    when others => c_dq <= shift_right(v_d, 2);
                end case;
                c_v16 <= c_val & "0000"; c_lf <= ls_f;
            end if;
            if c_em2 = '1' then
                if s_fl = '1' then v_q := signed(resize(c_v16, 13));
                else v_q := signed(resize(c_lf, 13)) + c_dq; end if;
                q_cur <= unsigned(v_q(11 downto 0));
                ls_we <= '1'; ls_wa <= c_ei2; ls_wd <= resize(unsigned(v_q(11 downto 0)), 16);
                if c_ei2 = 0 then r_c0 <= unsigned(v_q(11 downto 0)); end if;
            end if;

            -- 4: the horizontal slew h += (q - h) / 8, restarted at the line start
            if s_avd(1) = '1' and s_avd(2) = '0' then
                h_s <= r_c0; q_cur <= r_c0;
            else
                v_d := signed(resize(q_cur, 13)) - signed(resize(h_s, 13));
                v_h := shift_right(v_d, 3);
                v_g := signed(resize(h_s, 13)) + v_h;
                h_s <= unsigned(v_g(11 downto 0));
            end if;

            -- the pixel path's tap (the camera tables' address); the running mean level
            l_a <= h_s(11 downto 4);
            if s_gav_sr(13) = '1' then lm_acc <= lm_acc + l_a - lm_acc(27 downto 20); end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- [E] STONES (stages 2 .. 16): the metric DDAs; per square-root unit the
    -- input (pair units: the even pixel's stone A, the odd pixel's stone B), the
    -- leading pair (with the saturation flag), the 13-bit mantissa, the table
    -- with linear interpolation (2 v-px between samples: d is smooth, the
    -- interpolation error is under 1/100 px past 10 px from a centre), the
    -- distance to the rim, and the minimum over the stones.
    ---------------------------------------------------------------------------
    p_stone : process(clk)
        variable v_k : integer range 5 to 11;
        variable v_q : unsigned(27 downto 0);
        variable v_s : unsigned(14 downto 0);
    begin
        if rising_edge(clk) then
            for i in 0 to 3 loop
                -- 2: Q (pixel n), its first difference
                if g_start = '1' then
                    s2_q(i) <= st_Q(i); s2_d(i) <= st_D(i);
                else
                    s2_q(i) <= unsigned(signed(s2_q(i)) + resize(s2_d(i), 28));
                    s2_d(i) <= s2_d(i) + signed(resize(c_dd, 19));
                end if;
            end loop;
            if g_start = '1' then s2_par <= '1'; else s2_par <= not s2_par; end if;   -- the pre-pixel is odd
            for u in 0 to 1 loop
                -- 3: the unit's input, saturation (Q >= 2^24) and the leading pair of the low 24 bits (5 .. 11)
                if s2_par = '1' then v_q := s2_q(2 * u + 1);
                else v_q := s2_q(2 * u); end if;
                if v_q(27 downto 24) /= "0000" then s3_sat(u) <= '1'; else s3_sat(u) <= '0'; end if;
                v_k := 5;
                for kk in 6 to 11 loop
                    if v_q(2 * kk + 1 downto 2 * kk) /= "00" then v_k := kk; end if;
                end loop;
                s3_k(u) <= to_unsigned(v_k, 4); s3_lo(u) <= v_q(23 downto 0);
                -- 4: the 13-bit mantissa (index 8 + fraction 5)
                if s3_sat(u) = '1' then
                    s4_m(u) <= (others => '1'); s4_k(u) <= to_unsigned(11, 4);
                else
                    case to_integer(s3_k(u)) is
                        when 5      => s4_m(u) <= s3_lo(u)(11 downto 0) & "0";
                        when 6      => s4_m(u) <= s3_lo(u)(13 downto 1);
                        when 7      => s4_m(u) <= s3_lo(u)(15 downto 3);
                        when 8      => s4_m(u) <= s3_lo(u)(17 downto 5);
                        when 9      => s4_m(u) <= s3_lo(u)(19 downto 7);
                        when 10     => s4_m(u) <= s3_lo(u)(21 downto 9);
                        when others => s4_m(u) <= s3_lo(u)(23 downto 11);
                    end case;
                    s4_k(u) <= s3_k(u);
                end if;
                -- 5: the table address (pair units: the stone in the top bit); 6: the table's register; 7: fabric
                sq_a(u) <= s4_p & s4_m(u)(12 downto 5);
                s5_f(u) <= s4_m(u)(4 downto 0); s5_k(u) <= s4_k(u);
                s6_f(u) <= s5_f(u); s6_k(u) <= s5_k(u);
                s7_t(u) <= unsigned(sq_q(u)(11 downto 0)); s7_s(u) <= unsigned(sq_q(u)(15 downto 12));
                s7_f(u) <= s6_f(u); s7_k(u) <= s6_k(u);
                -- 8: v = 2 T + slope x fraction / 16 (Q5; a 4 x 5 product)
                s8_v(u) <= resize(s7_t(u) & '0', 14) + resize(shift_right(s7_s(u) * s7_f(u), 4), 14);
                s8_k(u) <= s7_k(u);
                -- 9: d = v >> (11 - k) (Q2 h)
                case to_integer(s8_k(u)) is
                    when 5      => s9_d(u) <= resize(s8_v(u)(13 downto 6), 14);
                    when 6      => s9_d(u) <= resize(s8_v(u)(13 downto 5), 14);
                    when 7      => s9_d(u) <= resize(s8_v(u)(13 downto 4), 14);
                    when 8      => s9_d(u) <= resize(s8_v(u)(13 downto 3), 14);
                    when 9      => s9_d(u) <= resize(s8_v(u)(13 downto 2), 14);
                    when 10     => s9_d(u) <= resize(s8_v(u)(13 downto 1), 14);
                    when others => s9_d(u) <= s8_v(u);
                end case;
                -- 10, 11: delays
                s10_d(u) <= s9_d(u); s11_d(u) <= s10_d(u);
            end loop;
            s3_p <= s2_par; s4_p <= s3_p; s5_p <= s4_p; s6_p <= s5_p; s7_p <= s6_p; s8_p <= s7_p;
            s9_p <= s8_p; s10_p <= s9_p; s11_p <= s10_p;
            -- 12: each pair stone's own sample (pixel m, stage 11), or the mean of its two neighbours (pixels
            -- m + 1 at stage 10 and m - 1 at stage 12): the other parity's pixels
            for u in 0 to 1 loop
                v_s := ('0' & s10_d(u)) + ('0' & s12_x(u));
                if s11_p = '0' then
                    s12_d(2 * u) <= s11_d(u); s12_d(2 * u + 1) <= v_s(14 downto 1);
                else
                    s12_d(2 * u) <= v_s(14 downto 1); s12_d(2 * u + 1) <= s11_d(u);
                end if;
                s12_x(u) <= s11_d(u);
            end loop;
            -- 13: r = d - Rp
            for i in 0 to 3 loop
                s13_r(i) <= signed(resize(s12_d(i), 15)) - c_RP(i);
            end loop;
            -- 14, 15: g = the minimum; 16: a register
            if s13_r(0) < s13_r(1) then s14_m01 <= s13_r(0); else s14_m01 <= s13_r(1); end if;
            if s13_r(2) < s13_r(3) then s14_m23 <= s13_r(2); else s14_m23 <= s13_r(3); end if;
            if s14_m01 < s14_m23 then s15_g <= s14_m01; else s15_g <= s14_m23; end if;
            s16_g <= s15_g;
        end if;
    end process p_stone;

    ---------------------------------------------------------------------------
    -- [E] GARDEN (stages 14 .. 31)
    --   14  zone, ring distance clamp; the overlay's region (ring line / rim / body) and its edge distance
    --   15  g x (1/s) (two partial products); the overlay's coverage
    --   16  sum; the body edge blend         17  ring phase (+ ring drift); the overlay -> delay line;
    --       the swell and the camera tables (fabric)
    --   18  rake phase (+ swell) or ring phase   19  + swerve   20  |phase| (0 = ridge centre)
    --   21  - engraving   22  the nearest edge, near / far   23  its distance   24 .. 26  coverage table, levels
    --   27, 28  the band tone   29, 30  the overlay   31  luma
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_t  : signed(14 downto 0);
        variable v_e  : signed(14 downto 0);
        variable v_v  : signed(17 downto 0);
        variable v_ee : signed(17 downto 0);
        variable v_wi : unsigned(7 downto 0);
        variable v_dl : signed(8 downto 0);
        variable v_p  : signed(14 downto 0);
        variable v_s9 : signed(8 downto 0);
        variable v_x  : signed(17 downto 0);
        variable v_aa : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            -- 14
            if s16_g < signed(resize(c_ZQ, 15)) then s17_inz <= '1'; else s17_inz <= '0'; end if;
            if s16_g < 0 then s17_gc <= (others => '0');
            elsif s16_g > 4095 then s17_gc <= (others => '1');
            else s17_gc <= unsigned(s16_g(11 downto 0)); end if;
            -- the overlay (its own chain, 17 .. 23): A the edge offsets and the region tests
            oa_tz <= s16_g - signed(resize(c_ZQ, 15)); oa_tr <= s16_g + signed(resize(c_RIM, 15)); oa_g <= s16_g;
            if s16_g >= signed(resize(c_ZQ(11 downto 1), 15)) then oa_b <= '1'; else oa_b <= '0'; end if;
            if s16_g >= -signed(resize(c_RIM(7 downto 1), 15)) then oa_s <= '1'; else oa_s <= '0'; end if;
            -- B: the region; |g - Zq| (saturated to 127), -g and -(g + rim) (saturated to +-64)
            if oa_b = '1' then ob_rg <= "00"; elsif oa_s = '1' then ob_rg <= "01"; else ob_rg <= "10"; end if;
            if oa_tz > 127 or oa_tz < -127 then ob_atz <= to_unsigned(127, 7);
            elsif oa_tz < 0 then v_t := -oa_tz; ob_atz <= unsigned(v_t(6 downto 0));
            else ob_atz <= unsigned(oa_tz(6 downto 0)); end if;
            if oa_g > 64 then ob_ng <= to_signed(-64, 8); elsif oa_g < -64 then ob_ng <= to_signed(64, 8);
            else ob_ng <= -resize(oa_g(7 downto 0), 8); end if;
            if oa_tr > 64 then ob_ntr <= to_signed(-64, 8); elsif oa_tr < -64 then ob_ntr <= to_signed(64, 8);
            else ob_ntr <= -resize(oa_tr(7 downto 0), 8); end if;
            -- C: the edge distance, clamped to +-32
            if ob_rg = "00" then v_e := signed(resize(c_BW, 15)) - signed(resize(ob_atz, 15));
            elsif ob_rg = "01" then v_e := resize(ob_ng, 15);
            else v_e := resize(ob_ntr, 15); end if;
            if v_e > 32 then oc_e <= to_signed(32, 7);
            elsif v_e < -32 then oc_e <= to_signed(-32, 7);
            else oc_e <= v_e(6 downto 0); end if;
            oc_rg <= ob_rg;
            -- 15
            s18_ph <= s17_gc(11 downto 6) * c_MS; s18_pl <= s17_gc(5 downto 0) * c_MS;
            s18_inz <= s17_inz;
            -- (overlay D1: the distance in 1/32 AA units; D2: the coverage)
            od_rg <= oc_rg;
            v_aa := resize(oc_e, 10);
            case s_wc is
                when "00"   => od_aa <= shift_left(v_aa, 2);
                when "01"   => od_aa <= shift_left(v_aa, 1) + shift_right(v_aa, 1) + shift_right(v_aa, 3);
                when "10"   => od_aa <= shift_left(v_aa, 1);
                when others => od_aa <= v_aa + shift_right(v_aa, 2) + shift_right(v_aa, 4);
            end case;
            od2_rg <= od_rg;
            od_c <= f_cl32(od_aa);
            -- 16
            s19_pp <= shift_left(resize(s18_ph, 22), 6) + resize(s18_pl, 22);
            s19_inz <= s18_inz;
            -- (overlay E: the rim / body blend's product)
            oe_rg <= od2_rg; oe_c <= od_c;
            if s_ink = '1' then v_dl := to_signed(0, 9);
            else v_dl := to_signed(LV_BODY - LV_RIM, 9); end if;
            oe_pr <= resize(v_dl * signed('0' & od_c(5 downto 1)), 15);
            -- 17
            case c_ES is
                when "00"   => s20_fbr <= s19_pp(15 downto 0) + c_PR;
                when "01"   => s20_fbr <= s19_pp(16 downto 1) + c_PR;
                when "10"   => s20_fbr <= s19_pp(17 downto 2) + c_PR;
                when others => s20_fbr <= s19_pp(18 downto 3) + c_PR;
            end case;
            s20_inz <= s19_inz;
            -- (overlay F: its level and weight -> the delay line)
            if s_ink = '1' then
                of_lo <= (others => '0');
            elsif oe_rg = "10" then
                v_p := shift_right(oe_pr, 4);
                v_s9 := to_signed(LV_RIM, 9) + v_p(8 downto 0);
                of_lo <= unsigned(v_s9(7 downto 0));
            elsif oe_rg = "01" then
                of_lo <= to_unsigned(LV_RIM, 8);
            elsif s_fine = '1' then
                of_lo <= to_unsigned(LV_LINE, 8);
            else
                of_lo <= to_unsigned(LV_G, 8);
            end if;
            if oe_rg = "10" then of_ao <= to_unsigned(32, 6); else of_ao <= oe_c; end if;
            -- the swell: phase (pixel n at 14), quarter-wave address (15), data (16), signed (17)
            if s_st(14) = '1' then w_ph <= c_W0; else w_ph <= w_ph + c_WS; end if;
            if w_ph(18) = '1' then v_wi := not w_ph(17 downto 10); else v_wi := w_ph(17 downto 10); end if;
            wv_a <= v_wi; s18_wq <= w_ph(19 downto 18);
            s19_wq <= s18_wq;
            if s_waves = '0' then s20_wv <= (others => '0');
            elsif s19_wq(1) = '1' then s20_wv <= unsigned(-signed(wv_q));
            else s20_wv <= unsigned(wv_q); end if;
            -- the camera tables (address l_a, data, fabric)
            dt_f <= dt_q; et_f <= et_q;
            -- 18
            if s20_inz = '1' then s21_fs <= s20_fbr; else s21_fs <= l_rb + s20_wv; end if;
            s21_cd <= dt_f; s21_dl <= signed(et_f);
            -- 19
            s22_fb <= s21_fs + s21_cd; s22_dl <= s21_dl;
            -- 20: distance from the ridge centre, 0 .. 1/2 band
            if s22_fb(15) = '1' then s23_a <= (not s22_fb) + 1; else s23_a <= s22_fb; end if;
            s23_dl <= s22_dl;
            -- 21: minus the engraving
            s24_v <= signed(resize(s23_a, 18)) - resize(s23_dl, 18);
            -- 22: the nearest edge and the levels either side of it (0 = L0, 1 = L1, 2 = L2)
            v_v := s24_v;
            if s_fine = '1' then
                v_ee := signed(resize(c_EF, 18));
                if v_v > v_ee then s25_n <= "10"; s25_f <= "00"; else s25_n <= "00"; s25_f <= "10"; end if;
            elsif s_ink = '1' then
                v_ee := to_signed(16384, 18);
                if v_v < v_ee then s25_n <= "00"; s25_f <= "10"; else s25_n <= "10"; s25_f <= "00"; end if;
            elsif v_v < 16384 then
                v_ee := to_signed(8192, 18);
                if v_v < 8192 then s25_n <= "00"; s25_f <= "01"; else s25_n <= "01"; s25_f <= "00"; end if;
            else
                v_ee := to_signed(24576, 18);
                if v_v < 24576 then s25_n <= "01"; s25_f <= "10"; else s25_n <= "10"; s25_f <= "01"; end if;
            end if;
            s25_dv <= v_v - v_ee;
            -- 23
            if s25_dv < 0 then v_x := -s25_dv; else v_x := s25_dv; end if;
            s26_x <= unsigned(v_x(16 downto 0));
            s26_n <= s25_n; s26_f <= s25_f;
            -- 24: the coverage table's address (Q13 band, or Q12 below 8 px a band)
            if c_CSH = '1' then
                if s26_x(16 downto 13) /= "0000" then ct_a <= (others => '1'); else ct_a <= s26_x(12 downto 4); end if;
            else
                if s26_x(16 downto 12) /= "00000" then ct_a <= (others => '1'); else ct_a <= s26_x(11 downto 3); end if;
            end if;
            s27_n <= s26_n; s27_f <= s26_f;
            -- 25 (the table's register), 26 (fabric; the levels)
            s28_n <= s27_n; s28_f <= s27_f;
            ct_f <= ct_q;
            case s28_n is when "00" => s29_n <= c_L0; when "01" => s29_n <= c_L1; when others => s29_n <= c_L2; end case;
            case s28_f is when "00" => s29_f <= c_L0; when "01" => s29_f <= c_L1; when others => s29_f <= c_L2; end case;
            -- 27, 28: the band tone  far + (near - far) c / 32
            s30_p <= resize((signed(resize(s29_n, 9)) - signed(resize(s29_f, 9))) * signed('0' & ct_f(5 downto 1)), 15);
            s30_f <= s29_f;
            v_p := shift_right(s30_p, 4);
            v_s9 := signed(resize(s30_f, 9)) + v_p(8 downto 0);
            s31_t <= unsigned(v_s9(7 downto 0));
            -- 29, 30: the overlay (from the delay line, fabric copy at 28)
            dl_f <= dl_q;
            s32_p <= resize((signed(resize(unsigned(dl_f(7 downto 0)), 9)) - signed(resize(s31_t, 9)))
                            * signed('0' & unsigned(dl_f(13 downto 9))), 15);
            s32_t <= s31_t;
            v_p := shift_right(s32_p, 4);
            v_s9 := signed(resize(s32_t, 9)) + v_p(8 downto 0);
            s33_y <= to_unsigned(64, 10) + shift_left(resize(unsigned(v_s9(7 downto 0)), 10), 2);
            -- 31
            s34_y <= s33_y;
            s35_y <= s34_y;
            dl_wp <= dl_wp + 1;
        end if;
    end process p_pix;

    -- the per-line rake phase, latched at the line start
    p_lrb : process(clk)
    begin
        if rising_edge(clk) then
            if g_start = '1' then l_rb <= st_RB; end if;
        end if;
    end process p_lrb;

    ---------------------------------------------------------------------------
    -- [F] OUTPUT CONDITIONING (stages 36 .. 41): luma [1 2 1]/4, luma 13/16
    -- toward black (white 776), blanking gate.  Chroma is 512 on every pixel.
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_dl : unsigned(9 downto 0);
        variable v_y  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            s_yd(1) <= s35_y;
            for i in 2 to 3 loop s_yd(i) <= s_yd(i - 1); end loop;
            so_ya <= resize(s_yd(1), 12) + resize(s_yd(3), 12) + 2;
            so_yb <= s_yd(2);
            v_y := so_ya + shift_left(resize(so_yb, 12), 1);
            so_y1 <= v_y(11 downto 2);
            if so_y1 > 64 then v_dl := so_y1 - 64; else v_dl := (others => '0'); end if;
            so_y2 <= so_y1 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            if s_gav_sr(C_LAT - 2) = '1' then
                so_y3 <= so_y2;
            else
                so_y3 <= to_unsigned(64, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(so_y3);
    data_out.u       <= std_logic_vector(to_unsigned(512, 10));
    data_out.v       <= std_logic_vector(to_unsigned(512, 10));
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_q;
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture ryoanji;
