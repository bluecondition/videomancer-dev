-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- This file is part of Videomancer Community Programs.
-- See LICENSE file in the repository root for full license text.
--
-- baravelle.vhd  (Straightedge set, v0.1.0 -- the Baravelle spiral: squares inscribed in squares, the corner
-- triangles shaded into spiral arms that wind into the centre forever, zooming in endlessly)
--
-- The classic Baravelle (t = 1/2): square n + 1 joins the midpoints of square n's sides (turned 45 degrees,
-- scaled 1 / sqrt 2).  Between square n and n + 1 lie four corner triangles; triangle k of ring n is the one
-- beyond side k of square n + 1.  Every edge on the screen is a side of one of the squares: a straight line.
--
--   per field   Hardline flute's microcoded engine (baravelle.py assembles and emulates the microprogram):
--               knob holds and glides, Arms, the Drift's zoom phase, Scale, the eye radius, the Whirl's
--               turn-over ring and spin, the frame's sin / cos, the centre, the beam's start and steps, the
--               camera gain.  Started at every vblank zone start; it writes the pixel path's registers directly
--               (about 2.5 k clocks, done long before the field's first line).
--   per pixel   the beam (u, v) in square 0's frame (two DDAs, no multiplier); M = max(|u|, |v|) (the even
--               squares) and S = |u| + |v| (the odd squares, diamonds); the ring from floor(log2) of each by
--               leading one + mantissa compare; the edge distances from the mantissa differences; the
--               triangle = the facing side of square N + 1; tones, anti-aliasing, output conditioning.
--
-- Camera (K6): luma (or the Osc lattice) -> exact sums over 32 x 32 virtual px blocks -> a vertical one-pole
-- per block column -> x gain -> 4 steps -> a block-RAM grid, two banks swapped every field.  The next field reads
-- the pixel's own block: each triangle's flat tone moves toward that step's level (0 = the clean figure).
--
-- Author: czartroniks

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.all;
use work.core_pkg.all;
use work.video_stream_pkg.all;
use work.baravelle_pkg.all;

architecture baravelle of program_top is
    -- K4 has names: at program load the firmware writes the start name as its number (0 .. 2); a turned knob or a preset
    -- writes a 0 .. 1023 position. s_lbl4 = the position, or the middle of the named one's zone until a position has come.
    signal s_lbl4  : std_logic_vector(9 downto 0) := (others => '0');
    signal s_live4_n : std_logic := '0';
    -- data_in -> data_out sync latency; must match processing_delay_clks in the TOML
    constant C_PROCESSING_DELAY_CLKS : natural := 24;
    constant ST_OUT  : integer := 23;                 -- output register stage (g_avid rise = stage 0 of pixel 0)
    constant C_XS    : integer := ST_OUT - 4;         -- sync delay line read offset (written at stage -1)
    constant C_MID   : unsigned(9 downto 0) := to_unsigned(512, 10);
    attribute no_rw_check : boolean;

    ----------------------------------------------------------------------
    -- switches (latched per field) and the per-field registers the engine writes
    ----------------------------------------------------------------------
    signal s_glide : std_logic := '1';                          -- S7
    signal s_wind, s_ink, s_fine, s_src : std_logic := '0';     -- S8 S9 S10 S11
    signal s_zone  : unsigned(1 downto 0) := "01";              -- K4 Arms: 1 / 2 / All
    signal s_cnt4  : unsigned(1 downto 0) := (others => '0');   -- ring label offset mod 4
    signal s_gain  : unsigned(7 downto 0) := to_unsigned(207, 8);
    signal s_mean  : unsigned(7 downto 0) := to_unsigned(60, 8);
    signal s_hw    : unsigned(4 downto 0) := to_unsigned(20, 5);
    constant s_xf  : unsigned(4 downto 0) := (others => '0');   -- (no detent crossfade at fixed t: always 0)
    signal s_mr    : unsigned(14 downto 0) := to_unsigned(16384, 15);   -- the eye radius: mantissa, Q14
    signal s_er    : signed(5 downto 0) := to_signed(10, 6);            -- and exponent
    signal s_nth, s_ney : signed(7 downto 0) := (others => '0');        -- whirl turn-over ring, eye ring
    signal s_cs, s_sn : signed(16 downto 0) := (others => '0');         -- the beam's pixel step, Q15
    signal s_dul, s_dvl, s_u0, s_v0 : signed(27 downto 0) := (others => '0');   -- line step, start (px Q15)

    ----------------------------------------------------------------------
    -- the per-field engine (Hardline flute's): 37-bit accumulator, 256 x 32 register file, one adder,
    -- serial 18 x 18 multiplier, serial right shift; microprogram in block RAM
    ----------------------------------------------------------------------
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
    signal rf_ram : t_c_bv_rfi := C_BV_RFI;
    attribute no_rw_check of rf_ram : signal is true;
    signal rf_q  : std_logic_vector(31 downto 0) := (others => '0');
    signal e_run : std_logic := '0';
    signal e_ph  : unsigned(1 downto 0) := "11";
    signal e_pc, e_lr : unsigned(9 downto 0) := (others => '0');
    signal e_ir  : std_logic_vector(15 downto 0) := x"F001";      -- the microprogram ROM's output register
    signal e_irf : std_logic_vector(15 downto 0) := x"F001";      -- its fabric copy
    signal x_mul, x_shr, x_halt, x_out, x_st : std_logic := '0';
    signal x_gate, x_subr, x_shift, x_cz : std_logic := '0';
    signal e_acc, e_b : signed(36 downto 0) := (others => '0');
    signal e_cnt : unsigned(4 downto 0) := (others => '0');
    signal e_out : std_logic;
    signal w_in  : unsigned(15 downto 0);
    signal r_ex_a : unsigned(8 downto 0) := (others => '0');      -- the table ROM (2^(i/64), sine)
    signal r_ex_q : unsigned(15 downto 0) := (others => '0');
    signal s_idle : unsigned(9 downto 0) := (others => '0');      -- vblank zone: no avid for 1024 clocks
    signal s_vz, s_vz_d, s_zgo : std_logic := '0';

    ----------------------------------------------------------------------
    -- the norms (stages P0 .. P9)
    ----------------------------------------------------------------------
    signal s_nf    : std_logic := '1';
    signal p_u, p_v, p_ul, p_vl : signed(27 downto 0) := (others => '0');
    signal q1_au, q1_av : unsigned(27 downto 0) := (others => '0');
    signal q1_su, q1_sv, q2_su, q2_sv, q2_ug, q3_su, q3_sv, q3_ug, q4_su, q4_sv, q4_ug : std_logic := '0';
    signal q5_su, q5_sv, q5_ug, q4_z : std_logic := '0';
    signal q2_m, q2_s, q3_m, q3_s : unsigned(28 downto 0) := (others => '0');
    signal q3_em, q3_es, q4_em, q4_es : unsigned(4 downto 0) := (others => '0');
    signal q4_mm, q4_ms : unsigned(14 downto 0) := (others => '0');
    signal q3_lm, q3_ls : unsigned(4 downto 0) := (others => '0');
    signal q5_dm, q5_ds, q5_z, q6_ro, q6_ri, q6_lo, q6_li, q6_su, q6_sv, q6_ug, q7_ro, q7_ri : std_logic := '0';
    signal q5_mm, q5_ms : unsigned(14 downto 0) := (others => '0');
    signal q5_em, q5_es, q6_ao, q6_ai : unsigned(4 downto 0) := (others => '0');
    signal s_n17, q5_n0, q6_n, q7_n, q8_n : signed(7 downto 0) := (others => '0');
    signal q6_do, q6_di : signed(17 downto 0) := (others => '0');
    signal q7_xo, q7_xi : unsigned(7 downto 0) := (others => '0');
    signal q8_dp, q8_dn : unsigned(11 downto 0) := (others => '0');
    type t_k3 is array(0 to 2) of unsigned(1 downto 0);
    signal q7_k, q8_k : t_k3 := (others => "00");
    signal w2_N, w2_Np, w2_Nn : signed(6 downto 0) := (others => '0');
    signal w2_lab, w2_labp, w2_labn : unsigned(1 downto 0) := (others => '0');
    signal w2_eye, w2_eyep, w2_eyen : std_logic := '0';
    signal w2_dp, w2_dn : unsigned(11 downto 0) := (others => '0');
    signal w2_cp, w2_cn : unsigned(4 downto 0) := (others => '0');
    signal w2_sw   : std_logic_vector(2 downto 0) := (others => '0');

    ----------------------------------------------------------------------
    -- tones (S3 .. S10) and output (S11 .. S15)
    ----------------------------------------------------------------------
    type t_u4x3 is array(0 to 2) of unsigned(3 downto 0);
    type t_u2x3 is array(0 to 2) of unsigned(1 downto 0);
    type t_s9x3 is array(0 to 2) of signed(8 downto 0);
    signal s3_la, s3_lb : t_u4x3 := (others => (others => '0'));
    signal s3_wa, s3_wb, s3_ey : std_logic_vector(2 downto 0) := (others => '0');
    signal s3_ra, s3_rb : t_u2x3 := (others => (others => '0'));
    signal s3_pp, s3_pn : unsigned(19 downto 0) := (others => '0');
    signal s3_ep, s3_en : unsigned(2 downto 0) := (others => '0');
    signal s4_lv   : t_s9x3 := (others => (others => '0'));
    signal s4_wa, s4_wb, s4_ey : std_logic_vector(2 downto 0) := (others => '0');
    signal s4_ra, s4_rb : t_u2x3 := (others => (others => '0'));
    signal s4_dp, s4_dn : unsigned(6 downto 0) := (others => '0');
    signal s5_t    : t_s9x3 := (others => (others => '0'));
    signal s5_co, s5_ci : unsigned(3 downto 0) := (others => '0');
    signal s5_cl   : unsigned(4 downto 0) := (others => '0');
    signal s5_fw   : std_logic := '0';
    signal s5_q, s6_q, s7_q, s8_q : unsigned(1 downto 0) := (others => '0');
    signal s6_v    : signed(8 downto 0) := (others => '0');
    signal s6_do, s6_di : signed(9 downto 0) := (others => '0');
    signal s6_co, s6_ci : unsigned(3 downto 0) := (others => '0');
    signal s6_cl   : unsigned(4 downto 0) := (others => '0');
    signal s6_fw   : std_logic := '0';
    signal s7_v    : signed(8 downto 0) := (others => '0');
    signal s7_pa, s7_pb : signed(14 downto 0) := (others => '0');
    signal s7_cl   : unsigned(4 downto 0) := (others => '0');
    signal s7_fw   : std_logic := '0';
    signal s8_t    : signed(10 downto 0) := (others => '0');
    signal s8_cl   : unsigned(4 downto 0) := (others => '0');
    signal s8_fw   : std_logic := '0';
    signal s6_g    : signed(9 downto 0) := (others => '0');
    signal s9_d    : signed(9 downto 0) := (others => '0');
    signal s9_w    : signed(4 downto 0) := (others => '0');
    signal s9_b    : signed(10 downto 0) := (others => '0');
    signal s9_t    : unsigned(8 downto 0) := (others => '0');
    signal s10_t   : unsigned(8 downto 0) := (others => '0');
    signal s11_m, s12_m, s13_m : unsigned(8 downto 0) := (others => '0');
    signal s13_f   : unsigned(10 downto 0) := (others => '0');
    signal s14_y   : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal o_y     : unsigned(9 downto 0) := to_unsigned(64, 10);
    type t_dl4  is array(0 to 255) of std_logic_vector(3 downto 0);
    signal dls  : t_dl4;
    attribute no_rw_check of dls : signal is true;
    signal s_wa : unsigned(7 downto 0) := (others => '0');
    signal dls_q : std_logic_vector(3 downto 0) := "0110";
    type t_sy is array(ST_OUT - 3 to ST_OUT) of std_logic_vector(3 downto 0);
    signal s_sy : t_sy := (others => "0110");

    ----------------------------------------------------------------------
    -- raster measurement + generated avid
    ----------------------------------------------------------------------
    signal s_prev_vsync, s_vs_pulse, s_saw_avid : std_logic := '0';
    signal s_xcnt  : unsigned(11 downto 0) := (others => '0');
    signal s_W, s_Wl : unsigned(11 downto 0) := to_unsigned(720, 12);
    signal s_Wv    : std_logic := '0';
    signal s_Wp2, s_Wm2, s_Wlm : unsigned(11 downto 0) := to_unsigned(718, 12);
    signal s_lcnt  : unsigned(10 downto 0) := (others => '0');
    signal s_Hl    : unsigned(10 downto 0) := to_unsigned(480, 11);
    signal s_xs    : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_ys    : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_ush   : unsigned(1 downto 0) := "00";
    signal s_ystp  : unsigned(9 downto 0) := to_unsigned(256, 10);   -- px per field line, Q8
    signal s_nlkx  : unsigned(12 downto 0) := (others => '0');       -- -log2 (px per virtual px), Q12
    signal s_oxs   : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys   : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_avid_q, s_avid_r, s_hs_q, s_hs_r : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid, s_gav_p : std_logic := '0';
    signal g_rsr   : std_logic_vector(2 downto 0) := (others => '0');
    signal g_pc    : unsigned(3 downto 0) := "1000";
    signal g_cnt   : unsigned(11 downto 0) := (others => '0');

    ----------------------------------------------------------------------
    -- camera grid
    ----------------------------------------------------------------------
    signal s_bank  : std_logic := '0';
    signal s_ox, s_oy : unsigned(15 downto 0) := (others => '0');
    signal s_ot, s_osum, s_sl : unsigned(7 downto 0) := (others => '0');
    signal s_sv, s_fl, s_seen : std_logic := '0';
    signal w_ph    : unsigned(5 downto 0) := (others => '0');
    signal w_l     : unsigned(7 downto 0) := (others => '0');
    signal w_wa, w_wb : unsigned(2 downto 0) := (others => '0');
    signal w_cy, w_v1, w_cy2, w_v2, w_dv, w_v4, w_v5, w_v6 : std_logic := '0';
    signal w_pa, w_pb : unsigned(10 downto 0) := (others => '0');
    signal w_acc, w_dump, w_dd, w_qd, w_qn : unsigned(13 downto 0) := (others => '0');
    signal w_col, w_dcol, w_c4, w_c5, w_c6 : unsigned(5 downto 0) := (others => '0');
    signal w_diff  : signed(14 downto 0) := (others => '0');
    signal w_glo, w_ghi : unsigned(11 downto 0) := (others => '0');
    type t_iq is array (0 to 63) of unsigned(15 downto 0);
    signal iq_ram  : t_iq := (others => (others => '0'));
    attribute no_rw_check of iq_ram : signal is true;
    signal iq_q, iq_f : unsigned(15 downto 0) := (others => '0');
    signal iq_we   : std_logic := '0';
    type t_gr is array (0 to 4095) of unsigned(1 downto 0);
    signal gr_ram  : t_gr := (others => (others => '0'));
    attribute no_rw_check of gr_ram : signal is true;
    signal gr_ra, gr_wa : unsigned(11 downto 0) := (others => '0');
    signal gr_q, gr_f, gr_wd : unsigned(1 downto 0) := (others => '0');
    signal gr_we   : std_logic := '0';
    signal r_vy    : unsigned(12 downto 0) := (others => '0');
    signal r_rb    : unsigned(10 downto 0) := (others => '0');
    signal r_first : std_logic := '1';
    signal cm_run  : std_logic := '0';
    signal cm_ph, cm_col : unsigned(5 downto 0) := (others => '0');
    signal cm_sr   : std_logic_vector(7 downto 0) := (others => '0');

    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;
    function f_vstep_x(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(4, 3);
            when 5 | 6 | 14     => return to_unsigned(3, 3);
            when others         => return to_unsigned(2, 3);
        end case;
    end function;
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
    -- the triangle's grey level (0 .. 15): K4 Arms picks the lit chains; lit chains step down 2 on odd rings
    function f_level(z : unsigned(1 downto 0); k : unsigned(1 downto 0); p : std_logic) return unsigned is
        variable l : integer range 0 to 15;
    begin
        l := 0;
        case to_integer(z) is
            when 0 => if k = 0 then l := 11; end if;
            when 1 => if k = 0 then l := 11; elsif k = 2 then l := 6; end if;
            when others =>
                case to_integer(k) is
                    when 0 => l := 12; when 1 => l := 4; when 2 => l := 8; when others => l := 1;
                end case;
        end case;
        if l >= 4 and p = '1' then l := l - 2; end if;
        return to_unsigned(l, 4);
    end function;
    -- Ink: is the chain lit (white)?
    function f_lit(z : unsigned(1 downto 0); k : unsigned(1 downto 0); p : std_logic) return std_logic is
    begin
        case to_integer(z) is
            when 0      => if k = 0 then return '1'; end if;
            when 1      => if k = 0 or k = 2 then return '1'; end if;
            when others => if (k(0) xor p) = '0' then return '1'; end if;
        end case;
        return '0';
    end function;
    function f_cl(q : unsigned(1 downto 0)) return signed is
    begin
        case to_integer(q) is
            when 0 => return to_signed(0, 9); when 1 => return to_signed(80, 9);
            when 2 => return to_signed(160, 9); when others => return to_signed(240, 9);
        end case;
    end function;
    function f_cw(q : unsigned(1 downto 0)) return signed is
    begin
        case to_integer(q) is
            when 0 => return to_signed(0, 5); when 1 => return to_signed(10, 5);
            when 2 => return to_signed(11, 5); when others => return to_signed(13, 5);
        end case;
    end function;
    -- 2^(-f/4) x 128
    function f_am(f : unsigned(1 downto 0)) return unsigned is
    begin
        case to_integer(f) is
            when 0 => return to_unsigned(128, 8); when 1 => return to_unsigned(108, 8);
            when 2 => return to_unsigned(91, 8);  when others => return to_unsigned(76, 8);
        end case;
    end function;
    -- the Osc lattice's y step: (ys x 121) / 256 per mode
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

begin

    p_lbl4 : process(clk)
    begin
        if rising_edge(clk) then
            s_lbl4 <= registers_in(3);
            if unsigned(registers_in(3)) >= 3 then
                s_live4_n <= '1';
            elsif s_live4_n = '0' then
                case registers_in(3)(1 downto 0) is
                    when "00"   => s_lbl4 <= std_logic_vector(to_unsigned(170, 10));
                    when "01"   => s_lbl4 <= std_logic_vector(to_unsigned(512, 10));
                    when others => s_lbl4 <= std_logic_vector(to_unsigned(853, 10));
                end case;
            end if;
        end if;
    end process p_lbl4;


    ------------------------------------------------------------------------
    -- raster measurement + GENERATED AVID (Hypnos / cubist v0.3.3 parity lock), field line count, the
    -- line accumulator's restart, the per-field switch latch (guarded vsync edge) and the vblank zone
    ------------------------------------------------------------------------
    p_measure : process(clk)
        variable v_tid : std_logic_vector(3 downto 0);
    begin
        if rising_edge(clk) then
            s_avid_q <= data_in.avid;
            s_avid_r <= data_in.avid and not s_avid_q;
            s_hs_q   <= data_in.hsync_n;
            s_hs_r   <= s_hs_q and not data_in.hsync_n;
            v_tid := registers_in(8)(3 downto 0);
            case to_integer(unsigned(v_tid)) is      -- camera one-pole, px per field line, -log2 kx, AA weight
                when 0          => s_ush <= "10"; s_ystp <= to_unsigned(569, 10); s_nlkx <= to_unsigned(4096, 13); s_hw <= to_unsigned(20, 5);  -- 480i
                when 4          => s_ush <= "01"; s_ystp <= to_unsigned(288, 10); s_nlkx <= to_unsigned(4096, 13); s_hw <= to_unsigned(20, 5);  -- 480p
                when 8          => s_ush <= "10"; s_ystp <= to_unsigned(480, 10); s_nlkx <= to_unsigned(4096, 13); s_hw <= to_unsigned(20, 5);  -- 576i
                when 12         => s_ush <= "01"; s_ystp <= to_unsigned(240, 10); s_nlkx <= to_unsigned(4096, 13); s_hw <= to_unsigned(20, 5);  -- 576p
                when 5 | 6 | 14 => s_ush <= "01"; s_ystp <= to_unsigned(256, 10); s_nlkx <= to_unsigned(2396, 13); s_hw <= to_unsigned(20, 5);  -- 720p
                when 1 | 2 | 10 => s_ush <= "01"; s_ystp <= to_unsigned(512, 10); s_nlkx <= to_unsigned(0, 13);    s_hw <= to_unsigned(24, 5);  -- 1080i
                when others     => s_ush <= "00"; s_ystp <= to_unsigned(256, 10); s_nlkx <= to_unsigned(0, 13);    s_hw <= to_unsigned(24, 5);  -- 1080p
            end case;
            s_xs <= f_vstep_x(v_tid);
            s_ys <= f_vstep_y(v_tid);
            case to_integer(f_vstep_x(v_tid)) is
                when 4      => s_oxs <= to_unsigned(204, 9);
                when 3      => s_oxs <= to_unsigned(153, 9);
                when others => s_oxs <= to_unsigned(102, 9);
            end case;
            s_oys <= f_oys(v_tid);

            if data_in.avid = '1' then
                s_xcnt <= s_xcnt + 1;
            elsif s_avid_q = '1' then                 -- avid just fell
                if s_xcnt > 16 and (s_Wv = '0' or s_xcnt > s_Wp2 or s_xcnt < s_Wm2) then
                    s_W  <= s_xcnt;
                    s_Wv <= '1';
                end if;
                s_xcnt <= (others => '0');
                s_lcnt <= s_lcnt + 1;
            end if;
            if s_vs_pulse = '1' then
                if s_lcnt > 8 then s_Hl <= s_lcnt; end if;
                s_lcnt <= (others => '0');
            end if;

            if s_hs_r = '1' then
                g_ph  <= '0';
                g_arm <= '1';
            else
                g_ph <= not g_ph;
            end if;
            g_rsr <= g_rsr(1 downto 0) & '0';
            if s_avid_r = '1' and g_arm = '1' then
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
                if g_cnt >= s_Wlm then g_avid <= '0'; end if;
                g_cnt <= g_cnt + 1;
            end if;
            s_gav_p <= g_avid;
            s_Wp2 <= s_W + 2; s_Wm2 <= s_W - 2; s_Wlm <= s_Wl - 1;    -- (quasi-static compare thresholds)
            -- the line accumulator's restart
            if s_vs_pulse = '1' then s_nf <= '1'; elsif g_avid = '1' and s_gav_p = '0' then s_nf <= '0'; end if;

            -- the field tick: the first vsync edge after active video (switches, the width for the avid)
            s_prev_vsync <= data_in.vsync_n;
            s_vs_pulse   <= '0';
            if data_in.avid = '1' then s_saw_avid <= '1'; end if;
            if data_in.vsync_n = '0' and s_prev_vsync = '1' and s_saw_avid = '1' then
                s_vs_pulse <= '1';
                s_saw_avid <= '0';
                s_glide <= registers_in(6)(0);            -- S7 Glide
                s_wind  <= registers_in(6)(1);            -- S8 Wind: Spiral / Pinwheel (the arms' labelling)
                s_ink   <= registers_in(6)(2);            -- S9 Tone: Grey / Ink
                s_fine  <= registers_in(6)(3);            -- S10 Weight: Bold / Fine
                s_src   <= registers_in(6)(4);            -- S11 Source: Video / Osc
                s_Wl    <= s_W;
            end if;

            -- the vblank zone: no avid for 1024 clocks (starts the engine)
            if data_in.avid = '1' then
                s_idle <= (others => '0');
            elsif s_idle /= 1023 then
                s_idle <= s_idle + 1;
            end if;
            if s_idle = 1023 then s_vz <= '1'; else s_vz <= '0'; end if;
            s_vz_d <= s_vz;
            s_zgo  <= s_vz and not s_vz_d;

            -- the eye's grey (Grey: the mean of the lit chains; Ink: half white)
            if s_ink = '0' then
                case to_integer(s_zone) is
                    when 0 => s_mean <= to_unsigned(40, 8); when 1 => s_mean <= to_unsigned(60, 8);
                    when others => s_mean <= to_unsigned(88, 8);
                end case;
            else
                case to_integer(s_zone) is
                    when 0 => s_mean <= to_unsigned(63, 8); when others => s_mean <= to_unsigned(127, 8);
                end case;
            end if;
        end if;
    end process p_measure;

    ------------------------------------------------------------------------
    -- THE PER-FIELD ENGINE (Hardline flute's, as in Straightedge windrose / splinter).  Started at every
    -- vblank zone start from address 0 (so a stalled or garbled run cannot outlive a field); three clocks per
    -- micro-op (register-file read, operand, execute), serial multiply (18 steps) and shift.  ACC = 37 bits;
    -- MUL = ACC(17:0) x operand(17:0), both signed, by add-and-shift-right with the last step subtracting.
    -- OUT writes the table ROM's address or one of the pixel path's per-field registers.
    ------------------------------------------------------------------------
    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_ex_q <= unsigned(C_BV_TAB(to_integer(r_ex_a)));
        end if;
    end process p_rom;

    with e_irf(3 downto 0) select w_in <=
        resize(s_ystp, 16)          when x"8",
        resize(s_nlkx, 16)          when x"9",
        r_ex_q                      when x"B",
        resize(s_W, 16)             when x"C",
        resize(s_Hl, 16)            when x"D",
        (others => '0')             when x"A" | x"E" | x"F",
        resize(unsigned(s_lbl4), 16)    when x"3",
        resize(unsigned(registers_in(to_integer(unsigned(e_irf(2 downto 0))))), 16) when others;

    e_out <= '1' when e_run = '1' and e_ph = "10" and x_out = '1' else '0';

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
                rf_q <= rf_ram(to_integer(unsigned(e_ir(7 downto 0))));
            end if;
            if e_run = '1' and e_ph = "10" and x_st = '1' then
                rf_ram(to_integer(unsigned(e_irf(7 downto 0)))) <= std_logic_vector(e_acc(31 downto 0));
            end if;

            if s_zgo = '1' then
                e_run <= '1'; e_pc <= (others => '0'); e_ph <= "11";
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
                        elsif v_op = OP_SHR then e_cnt <= unsigned(v_arg(4 downto 0)) - 1; end if;
                        if v_arg(2 downto 0) = "000" then v_cond := e_acc(36); else v_cond := s_glide; end if;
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
                    when others =>                        -- execute (the adder sees registers only)
                        v_shift := x_shift; v_last := '1';
                        if x_gate = '0' then v_bx := (others => '0');
                        elsif x_subr = '1' then v_bx := not e_b;
                        else v_bx := e_b; end if;
                        v_t := (e_acc & '1') + (v_bx & (x_subr and x_gate));
                        v_sum := v_t(37 downto 1);
                        if x_mul = '1' or x_shr = '1' then
                            if x_cz = '0' then v_last := '0'; end if;
                            e_cnt <= e_cnt - 1;
                            if e_cnt = 1 then x_cz <= '1'; x_subr <= x_mul; end if;   -- the next step is the last
                            if x_mul = '1' then x_gate <= v_sum(1); end if;           -- the next multiplier bit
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
                e_ir <= C_BV_UC(to_integer(e_pc(8 downto 0)));
            end if;

            -- the engine's outputs: the table ROM's address and the pixel path's per-field registers
            if e_out = '1' then
                case to_integer(unsigned(e_irf(3 downto 0))) is
                    when 0      => r_ex_a <= unsigned(e_acc(8 downto 0));
                    when 1      => s_u0  <= e_acc(27 downto 0);
                    when 2      => s_v0  <= e_acc(27 downto 0);
                    when 3      => s_dul <= e_acc(27 downto 0);
                    when 4      => s_dvl <= e_acc(27 downto 0);
                    when 5      => s_cs  <= e_acc(16 downto 0);
                    when 6      => s_sn  <= e_acc(16 downto 0);
                    when 7      => s_mr  <= unsigned(e_acc(14 downto 0));
                    when 8      => s_er  <= e_acc(5 downto 0);
                    when 9      => s_nth <= e_acc(7 downto 0);
                    when 10     => s_ney <= e_acc(7 downto 0);
                    when 11     => s_cnt4 <= unsigned(e_acc(1 downto 0));
                    when 12     => s_zone <= unsigned(e_acc(1 downto 0));
                    when 13     => s_gain <= unsigned(e_acc(7 downto 0));
                    when others => null;
                end case;
            end if;
        end if;
    end process p_eng;

    ------------------------------------------------------------------------
    -- THE NORMS (stages P0 .. P9): the beam (u, v) in square 0's frame (two DDAs); M = max(|u|, |v|) (the
    -- even squares, axis-aligned in this frame) and S = |u| + |v| (the odd squares: diamonds); a = floor(log2(rho / M)),
    -- b = floor(log2(rho / S)) exactly from the leading one and a mantissa compare; ring N = a + b + 1; the two
    -- edges' distances (the even square: rho 2^-a - M; the diamond: (rho 2^-b - S) / sqrt 2) in 1/16 px; the
    -- triangle = the side of square N + 1 facing the pixel (its octant), and those of squares N and N + 2.
    ------------------------------------------------------------------------
    p_px : process(clk)
        variable v_n   : signed(7 downto 0);
        variable v_p   : std_logic;
        variable v_e, v_l : integer range 0 to 31;
        variable v_m   : unsigned(21 downto 0);
        variable v_sd  : signed(17 downto 0);
        variable v_d   : unsigned(16 downto 0);
        variable v_lx  : unsigned(24 downto 0);
        variable v_rx  : unsigned(16 downto 0);
        variable v_x   : unsigned(7 downto 0);
        variable v_k   : unsigned(1 downto 0);
        variable v_sx  : signed(7 downto 0);
        variable v_w   : unsigned(15 downto 0);
    begin
        if rising_edge(clk) then
            -- P0: the beam
            if g_avid = '1' and s_gav_p = '0' then
                if s_nf = '1' then p_ul <= s_u0; p_vl <= s_v0; p_u <= s_u0; p_v <= s_v0;
                else p_ul <= p_ul + s_dul; p_vl <= p_vl + s_dvl; p_u <= p_ul + s_dul; p_v <= p_vl + s_dvl; end if;
            elsif g_avid = '1' then
                p_u <= p_u + resize(s_cs, 28); p_v <= p_v - resize(s_sn, 28);
            end if;
            -- P1
            q1_au <= resize(unsigned(abs(resize(shift_right(p_u, 7), 21))), 28); q1_av <= resize(unsigned(abs(resize(shift_right(p_v, 7), 21))), 28);
            q1_su <= p_u(27); q1_sv <= p_v(27);
            -- P2
            if q1_au >= q1_av then q2_m <= resize(q1_au, 29); q2_ug <= '1'; else q2_m <= resize(q1_av, 29); q2_ug <= '0'; end if;
            q2_s <= resize(q1_au, 29) + resize(q1_av, 29);
            q2_su <= q1_su; q2_sv <= q1_sv;
            -- P3: leading ones, and the normalising shifts 21 - e (as constants of the encoder)
            v_e := 0; v_l := 21;
            for i in 0 to 21 loop if q2_m(i) = '1' then v_e := i; v_l := 21 - i; end if; end loop;
            q3_em <= to_unsigned(v_e, 5); q3_lm <= to_unsigned(v_l, 5);
            v_e := 0; v_l := 21;
            for i in 0 to 21 loop if q2_s(i) = '1' then v_e := i; v_l := 21 - i; end if; end loop;
            q3_es <= to_unsigned(v_e, 5); q3_ls <= to_unsigned(v_l, 5);
            q3_m <= q2_m; q3_s <= q2_s; q3_su <= q2_su; q3_sv <= q2_sv; q3_ug <= q2_ug;
            -- P4: mantissas (Q14, the leading one at bit 14)
            v_m := shift_left(q3_m(21 downto 0), to_integer(q3_lm)); q4_mm <= v_m(21 downto 7);
            v_m := shift_left(q3_s(21 downto 0), to_integer(q3_ls)); q4_ms <= v_m(21 downto 7);
            q4_em <= q3_em; q4_es <= q3_es; q4_su <= q3_su; q4_sv <= q3_sv; q4_ug <= q3_ug;
            q4_z <= '0'; if q3_m = 0 then q4_z <= '1'; end if;
            -- P5: the compares against the eye's mantissa; 2 er + 17 - eM - eS
            if q4_mm > s_mr then q5_dm <= '1'; else q5_dm <= '0'; end if;
            if q4_ms > s_mr then q5_ds <= '1'; else q5_ds <= '0'; end if;
            q5_n0 <= s_n17 - signed(resize(q4_em, 8)) - signed(resize(q4_es, 8));
            q5_mm <= q4_mm; q5_ms <= q4_ms; q5_em <= q4_em; q5_es <= q4_es;
            q5_su <= q4_su; q5_sv <= q4_sv; q5_ug <= q4_ug; q5_z <= q4_z;
            -- P6: a, b, the ring; the outer and inner edges' mantissa differences and distance shifts
            v_n := q5_n0;
            if q5_dm = '1' then v_n := v_n - 1; end if;
            if q5_ds = '1' then v_n := v_n - 1; end if;
            v_p := q5_n0(0) xor q5_dm xor q5_ds;
            if q5_z = '1' then v_n := to_signed(100, 8); v_p := '0'; end if;
            q6_n <= v_n;
            if v_p = '0' then         -- even ring: outer = the even square (M), inner = the diamond (S)
                if q5_dm = '1' then q6_do <= signed(resize(s_mr & '0', 18)) - signed(resize(q5_mm, 18));
                else                q6_do <= signed(resize(s_mr, 18)) - signed(resize(q5_mm, 18)); end if;
                if q5_ds = '1' then q6_di <= signed(resize(q5_ms, 18)) - signed(resize(s_mr, 18));
                else                q6_di <= signed(resize(q5_ms, 18)) - signed(resize(s_mr(14 downto 1), 18)); end if;
                v_e := to_integer(q5_em); v_l := to_integer(q5_es); q6_ro <= '0'; q6_ri <= '1';
            else                      -- odd ring: outer = the diamond, inner = the even square
                if q5_ds = '1' then q6_do <= signed(resize(s_mr & '0', 18)) - signed(resize(q5_ms, 18));
                else                q6_do <= signed(resize(s_mr, 18)) - signed(resize(q5_ms, 18)); end if;
                if q5_dm = '1' then q6_di <= signed(resize(q5_mm, 18)) - signed(resize(s_mr, 18));
                else                q6_di <= signed(resize(q5_mm, 18)) - signed(resize(s_mr(14 downto 1), 18)); end if;
                v_e := to_integer(q5_es); v_l := to_integer(q5_em); q6_ro <= '1'; q6_ri <= '0';
            end if;
            -- distance = difference x 2^(e - 18) (M, S in Q8 px; e <= 21): a left shift e - 18 or a right shift 18 - e
            if v_e >= 18 then q6_lo <= '1'; q6_ao <= to_unsigned(v_e - 18, 5); else q6_lo <= '0'; q6_ao <= to_unsigned(18 - v_e, 5); end if;
            if v_l >= 18 then q6_li <= '1'; q6_ai <= to_unsigned(v_l - 18, 5); else q6_li <= '0'; q6_ai <= to_unsigned(18 - v_l, 5); end if;
            q6_su <= q5_su; q6_sv <= q5_sv; q6_ug <= q5_ug;
            -- P7: distances, 1/16 px, saturated at 255 (before the diamond's 1 / sqrt 2)
            for j in 0 to 1 loop
                if j = 0 then v_sd := q6_do; else v_sd := q6_di; end if;
                if v_sd < 0 then v_d := (others => '0'); else v_d := unsigned(v_sd(16 downto 0)); end if;
                if (j = 0 and q6_lo = '1') or (j = 1 and q6_li = '1') then
                    if j = 0 then v_lx := shift_left(resize(v_d, 25), to_integer(q6_ao(2 downto 0)));
                    else          v_lx := shift_left(resize(v_d, 25), to_integer(q6_ai(2 downto 0))); end if;
                    if v_lx(24 downto 8) /= 0 then v_x := to_unsigned(255, 8); else v_x := v_lx(7 downto 0); end if;
                else
                    if j = 0 then v_rx := shift_right(v_d, to_integer(q6_ao));
                    else          v_rx := shift_right(v_d, to_integer(q6_ai)); end if;
                    if v_rx(16 downto 8) /= 0 then v_x := to_unsigned(255, 8); else v_x := v_rx(7 downto 0); end if;
                end if;
                if j = 0 then q7_xo <= v_x; else q7_xi <= v_x; end if;
            end loop;
            q7_ro <= q6_ro; q7_ri <= q6_ri; q7_n <= q6_n;
            -- the facing sides of squares N, N + 1, N + 2 (even squares: the axis; diamonds: the quadrant)
            for j in 0 to 2 loop
                v_sx := q6_n + j;
                if v_sx(0) = '0' then
                    if q6_ug = '1' then if q6_su = '1' then v_k := "10"; else v_k := "00"; end if;
                    else if q6_sv = '1' then v_k := "11"; else v_k := "01"; end if; end if;
                else
                    if q6_su = '0' and q6_sv = '0' then v_k := "00";
                    elsif q6_su = '1' and q6_sv = '0' then v_k := "01";
                    elsif q6_su = '1' then v_k := "10"; else v_k := "11"; end if;
                end if;
                q7_k(j) <= v_k - unsigned(v_sx(2 downto 1));
            end loop;
            -- P8: the diamond's distance x 181 / 256
            if q7_ro = '1' then v_w := q7_xo * to_unsigned(181, 8); q8_dp <= resize(v_w(15 downto 8), 12);
            else q8_dp <= resize(q7_xo, 12); end if;
            if q7_ri = '1' then v_w := q7_xi * to_unsigned(181, 8); q8_dn <= resize(v_w(15 downto 8), 12);
            else q8_dn <= resize(q7_xi, 12); end if;
            q8_n <= q7_n; q8_k <= q7_k;
            -- P9: the region outputs for the tone stages
            if q8_n > 63 then v_sx := to_signed(63, 8); elsif q8_n < -63 then v_sx := to_signed(-63, 8); else v_sx := q8_n; end if;
            w2_N <= v_sx(6 downto 0); w2_Np <= v_sx(6 downto 0) - 1; w2_Nn <= v_sx(6 downto 0) + 1;
            w2_labp <= q8_k(0); w2_lab <= q8_k(1); w2_labn <= q8_k(2);
            if q8_n > s_ney then w2_eye <= '1'; else w2_eye <= '0'; end if;
            if q8_n - 1 > s_ney then w2_eyep <= '1'; else w2_eyep <= '0'; end if;
            if q8_n + 1 > s_ney then w2_eyen <= '1'; else w2_eyen <= '0'; end if;
            if q8_n >= s_nth then w2_sw(0) <= '1'; else w2_sw(0) <= '0'; end if;
            if q8_n - 1 >= s_nth then w2_sw(1) <= '1'; else w2_sw(1) <= '0'; end if;
            if q8_n + 1 >= s_nth then w2_sw(2) <= '1'; else w2_sw(2) <= '0'; end if;
            w2_dp <= q8_dp; w2_dn <= q8_dn; w2_cp <= (others => '0'); w2_cn <= (others => '0');
            s_n17 <= shift_left(resize(s_er, 8), 1) + 17;
        end if;
    end process p_px;

    p_dls : process(clk)
    begin
        if rising_edge(clk) then
            s_wa <= s_wa + 1;
            dls(to_integer(s_wa)) <= g_avid & data_in.hsync_n & data_in.vsync_n & data_in.field_n;
            dls_q <= dls(to_integer(s_wa - C_XS));
        end if;
    end process p_dls;
    p_tone : process(clk)
        variable v_n   : signed(6 downto 0);
        variable v_lab : unsigned(1 downto 0);
        variable v_ng, v_a, v_b, v_t2 : unsigned(1 downto 0);
        variable v_p   : std_logic;
        variable v_d9  : signed(8 downto 0);
        variable v_lv  : signed(13 downto 0);
        variable v_x   : unsigned(19 downto 0);
        variable v_cnt : unsigned(5 downto 0);
        variable v_t13 : unsigned(12 downto 0);
        variable v_dm  : unsigned(6 downto 0);
        variable v_cd  : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            -- stage 2
            for i in 0 to 2 loop
                case i is
                    when 0      => v_n := w2_N;  v_lab := w2_lab;  s3_ey(i) <= w2_eye;
                    when 1      => v_n := w2_Np; v_lab := w2_labp; s3_ey(i) <= w2_eyep;
                    when others => v_n := w2_Nn; v_lab := w2_labn; s3_ey(i) <= w2_eyen;
                end case;
                v_ng := unsigned(v_n(1 downto 0)) + s_cnt4;
                v_p := v_ng(0);
                v_a := v_lab; v_b := v_lab + v_ng;
                if (s_wind xor w2_sw(i)) = '1' then v_t2 := v_a; v_a := v_b; v_b := v_t2; end if;
                s3_la(i) <= f_level(s_zone, v_a, v_p); s3_lb(i) <= f_level(s_zone, v_b, v_p);
                s3_wa(i) <= f_lit(s_zone, v_a, v_p);   s3_wb(i) <= f_lit(s_zone, v_b, v_p);
                if v_p = '1' then s3_ra(i) <= v_a + 2; s3_rb(i) <= v_b + 2; else s3_ra(i) <= v_a; s3_rb(i) <= v_b; end if;
            end loop;
            s3_pp <= w2_dp * f_am(w2_cp(1 downto 0)); s3_ep <= w2_cp(4 downto 2);
            s3_pn <= w2_dn * f_am(w2_cn(1 downto 0)); s3_en <= w2_cn(4 downto 2);
            -- stage 3
            for i in 0 to 2 loop
                v_d9 := signed(resize(s3_lb(i), 9)) - signed(resize(s3_la(i), 9));
                v_lv := shift_left(resize(signed(resize(s3_la(i), 9)), 14), 4) + resize(v_d9 * signed('0' & s_xf), 14);
                s4_lv(i) <= v_lv(8 downto 0);
            end loop;
            s4_wa <= s3_wa; s4_wb <= s3_wb; s4_ra <= s3_ra; s4_rb <= s3_rb; s4_ey <= s3_ey;
            v_x := shift_right(s3_pp, to_integer(s3_ep) + 7);
            if v_x > 127 then s4_dp <= to_unsigned(127, 7); else s4_dp <= v_x(6 downto 0); end if;
            v_x := shift_right(s3_pn, to_integer(s3_en) + 7);
            if v_x > 127 then s4_dn <= to_unsigned(127, 7); else s4_dn <= v_x(6 downto 0); end if;
            -- stage 4 (the camera step of this pixel's block is gr_f here)
            for i in 0 to 2 loop
                if s4_ey(i) = '1' then
                    s5_t(i) <= signed(resize(s_mean, 9));
                elsif s_ink = '1' then
                    v_cnt := (others => '0');
                    if s4_wa(i) = '1' or gr_f > s4_ra(i) then v_cnt := v_cnt + (16 - resize(s_xf, 6)); end if;
                    if s4_wb(i) = '1' or gr_f > s4_rb(i) then v_cnt := v_cnt + resize(s_xf, 6); end if;
                    v_t13 := shift_left(resize(v_cnt, 13), 8) - resize(v_cnt, 13);
                    s5_t(i) <= signed(resize(shift_right(v_t13, 4), 9));
                else
                    s5_t(i) <= s4_lv(i);
                end if;
            end loop;
            if s4_dp > 8 then s5_co <= (others => '0'); else s5_co <= resize(8 - s4_dp, 4); end if;
            if s4_dn > 8 then s5_ci <= (others => '0'); else s5_ci <= resize(8 - s4_dn, 4); end if;
            if s4_dp < s4_dn then v_dm := s4_dp; else v_dm := s4_dn; end if;
            if v_dm >= resize(s_hw, 7) + 8 then s5_cl <= (others => '0');
            elsif resize(s_hw, 7) + 8 - v_dm > 16 then s5_cl <= to_unsigned(16, 5);
            else s5_cl <= resize(resize(s_hw, 7) + 8 - v_dm, 5); end if;
            if gr_f > s4_ra(0) then s5_fw <= '1'; else s5_fw <= '0'; end if;
            s5_q <= gr_f;
            -- stage 5
            s6_v <= s5_t(0);
            s6_do <= resize(s5_t(1), 10) - resize(s5_t(0), 10);
            s6_di <= resize(s5_t(2), 10) - resize(s5_t(0), 10);
            s6_co <= s5_co; s6_ci <= s5_ci; s6_cl <= s5_cl; s6_fw <= s5_fw; s6_q <= s5_q;
            s6_g <= to_signed(240, 10) - resize(shift_right(s5_t(0), 2), 10);         -- (Fine, Grey: 240 - fill)
            -- stage 6: products (Fine: the outline over the fill)
            if s_fine = '0' then
                s7_v <= s6_v;
                s7_pa <= resize(s6_do * signed('0' & s6_co), 15);
                s7_pb <= resize(s6_di * signed('0' & s6_ci), 15);
            elsif s_ink = '1' then
                if s6_fw = '1' then s7_v <= to_signed(255, 9); s7_pa <= resize(to_signed(-255, 10) * signed('0' & s6_cl), 15);
                else                s7_v <= to_signed(0, 9);   s7_pa <= resize(to_signed(255, 10) * signed('0' & s6_cl), 15); end if;
                s7_pb <= (others => '0');
            else
                s7_v <= shift_right(s6_v, 2);
                s7_pa <= resize(s6_g * signed('0' & s6_cl), 15);
                s7_pb <= (others => '0');
            end if;
            s7_q <= s6_q;
            -- stage 7: blend
            s8_t <= resize(s7_v, 11) + resize(shift_right(s7_pa + s7_pb, 4), 11);
            s8_q <= s7_q;
            -- stage 8: the camera step's pull toward its level (Grey): the difference and the weight
            s9_d <= resize(resize(f_cl(s8_q), 11) - s8_t, 10);
            s9_w <= f_cw(s8_q);
            s9_b <= s8_t;
            -- stage 8b: the camera step on the blended level, b + (d w) / 16 = (16 b + d w) / 16
            if s_ink = '1' then
                s9_t <= unsigned(s9_b(8 downto 0));
            else
                v_cd := shift_left(resize(s9_b, 16), 4) + resize(s9_d * s9_w, 16);
                s9_t <= unsigned(v_cd(12 downto 4));
            end if;
            -- stage 9: 0 .. 255
            if s_ink = '1' then
                s10_t <= s9_t;
            else
                s10_t <= s9_t + shift_right(s9_t, 4);
            end if;
        end if;
    end process p_tone;

    ------------------------------------------------------------------------
    -- OUTPUT (stages 10 .. 14): [1 2 1] / 4 with replicated picture edges, 11/16 toward black (white 768),
    -- blanking gate.  U = V = 512 always.
    ------------------------------------------------------------------------
    p_out : process(clk)
        variable vl, vr : unsigned(8 downto 0);
        variable vf  : unsigned(17 downto 0);
    begin
        if rising_edge(clk) then
            s11_m <= s10_t; s12_m <= s11_m; s13_m <= s12_m;
            s_sy(ST_OUT - 3) <= dls_q;
            for i in ST_OUT - 2 to ST_OUT loop s_sy(i) <= s_sy(i - 1); end loop;
            if dls_q(3) = '1' then vr := s11_m; else vr := s12_m; end if;
            if s_sy(ST_OUT - 2)(3) = '1' then vl := s13_m; else vl := s12_m; end if;
            s13_f <= resize(vl, 11) + shift_left(resize(s12_m, 11), 1) + resize(vr, 11);
            vf := shift_left(resize(s13_f, 18), 3) + shift_left(resize(s13_f, 18), 1) + resize(s13_f, 18) + 8;
            s14_y <= to_unsigned(64, 10) + vf(13 downto 4);
            if s_sy(ST_OUT - 1)(3) = '1' then o_y <= s14_y; else o_y <= to_unsigned(64, 10); end if;
        end if;
    end process p_out;

    ------------------------------------------------------------------------
    -- CAMERA GRID (Straightedge windrose's source path): luma (or the Osc lattice) -> exact
    -- block sums over 64 h (32 virtual px; a pixel that straddles a border is split by its h
    -- weights) -> a vertical one-pole per block column (1/16 per line at 1080p, 1/8 at 2-px units,
    -- 1/4 at 480i / 576i; loaded on the field's first line) -> x gain -> 4 steps -> grid bank
    -- s_bank, rewritten on every line so the row keeps its last line's value.  The read side follows
    -- the pixel through the other bank: its own block.
    ------------------------------------------------------------------------
    p_iqram : process(clk)
    begin
        if rising_edge(clk) then
            iq_q <= iq_ram(to_integer(w_col));
            if iq_we = '1' then iq_ram(to_integer(w_c4)) <= resize(w_qn, 16); end if;
        end if;
    end process p_iqram;

    p_grram : process(clk)
    begin
        if rising_edge(clk) then
            gr_q <= gr_ram(to_integer(gr_ra));
            if gr_we = '1' then gr_ram(to_integer(gr_wa)) <= gr_wd; end if;
        end if;
    end process p_grram;

    p_src : process(clk)
        variable v_l  : unsigned(7 downto 0);
        variable v_s  : unsigned(7 downto 0);
        variable v_o  : unsigned(7 downto 0);
        variable v_np : unsigned(6 downto 0);
        variable v_r  : unsigned(2 downto 0);
        variable v_dq : signed(14 downto 0);
        variable v_n  : signed(15 downto 0);
        variable v_g  : unsigned(15 downto 0);
        variable v_cp : unsigned(6 downto 0);
        variable v_vy : unsigned(13 downto 0);
        variable v_pa, v_pb : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            if s_vs_pulse = '1' then s_bank <= not s_bank; end if;
            -- oscillator: 2-D triangle lattice, 640 x 540 virtual px, drifting
            if data_in.avid = '1' then
                s_ox <= s_ox + s_oxs;
            elsif s_avid_q = '1' then
                s_ox <= shift_left(resize(s_ot, 16), 7);                                      -- ot * 128
                s_oy <= s_oy + s_oys;
            end if;
            if s_vz = '1' and data_in.avid = '0' then   -- both phases restart from this field's drift (dazzle's
                s_ox <= shift_left(resize(s_ot, 16), 7);  -- line-0 fix: line 0 no longer carries the last field's x)
                s_oy <= shift_left(resize(s_ot, 16), 6) + shift_left(resize(s_ot, 16), 5);    -- ot * 96
            end if;
            if s_zgo = '1' then s_ot <= s_ot + 1; end if;
            v_s := resize(f_tri7(s_ox(15 downto 8)), 8) + resize(f_tri7(s_oy(15 downto 8)), 8);
            v_o := v_s - shift_right(v_s, 3);
            s_osum <= shift_right(v_o, 1) + shift_right(v_o, 2);                             -- Osc at 3/4

            -- the source sample: (luma >> 2) - 16, or the lattice
            v_l := unsigned(data_in.y(9 downto 2));
            if s_src = '1' then s_sl <= s_osum;
            elsif v_l > 16 then s_sl <= v_l - 16;
            else s_sl <= (others => '0'); end if;
            s_sv <= data_in.avid;

            -- the first line of a field loads the one-pole instead of stepping it
            if s_vs_pulse = '1' then
                s_fl <= '1'; s_seen <= '0';
            elsif w_v1 = '1' and w_v2 = '0' then
                if s_seen = '1' then s_fl <= '0'; end if;
                s_seen <= '1';
            end if;

            -- the line's block row (x 60): 32 virtual lines per row
            if s_vs_pulse = '1' then
                r_vy <= (others => '0'); r_rb <= (others => '0'); r_first <= '1';
            elsif g_avid = '1' and s_gav_p = '0' then
                if r_first = '1' then
                    r_first <= '0';
                else
                    v_vy := ('0' & r_vy) + resize(s_ys, 14);
                    r_vy <= v_vy(12 downto 0);
                    if v_vy(13) = '1' then r_rb <= r_rb + 60; end if;
                end if;
            end if;

            -- W1: the sample's weights in this block and the next
            if s_sv = '1' then
                v_np := ('0' & w_ph) + resize(s_xs, 7);
                w_ph <= v_np(5 downto 0);
                if v_np(6) = '1' then
                    v_r := v_np(2 downto 0);
                    w_cy <= '1'; w_wa <= s_xs - v_r; w_wb <= v_r;
                else
                    w_cy <= '0'; w_wa <= s_xs; w_wb <= (others => '0');
                end if;
            else
                w_ph <= (others => '0'); w_cy <= '0';
            end if;
            w_l <= s_sl; w_v1 <= s_sv;
            -- W2
            v_pa := (others => '0'); v_pb := (others => '0');
            if w_wa(2) = '1' then v_pa := resize(w_l & "00", 11); elsif w_wa(1) = '1' then v_pa := resize(w_l & '0', 11); end if;
            if w_wa(0) = '1' then v_pa := v_pa + resize(w_l, 11); end if;
            if w_wb(2) = '1' then v_pb := resize(w_l & "00", 11); elsif w_wb(1) = '1' then v_pb := resize(w_l & '0', 11); end if;
            if w_wb(0) = '1' then v_pb := v_pb + resize(w_l, 11); end if;
            w_pa <= v_pa; w_pb <= v_pb;
            w_cy2 <= w_cy and w_v1; w_v2 <= w_v1;
            -- W3: the block sum
            w_dv <= '0';
            if w_v2 = '1' then
                if w_cy2 = '1' then
                    w_dump <= w_acc + resize(w_pa, 14); w_acc <= resize(w_pb, 14);
                    w_dv <= '1'; w_dcol <= w_col; w_col <= w_col + 1;
                else
                    w_acc <= w_acc + resize(w_pa, 14);
                end if;
            else
                w_acc <= (others => '0'); w_col <= (others => '0');
            end if;
            -- W4: the one-pole's state of that column (read while the block was summed)
            iq_f <= iq_q;
            w_diff <= signed(resize(w_dump, 15)) - signed(resize(iq_f(13 downto 0), 15));
            w_dd <= w_dump; w_qd <= iq_f(13 downto 0); w_v4 <= w_dv; w_c4 <= w_dcol;
            -- W5
            case s_ush is
                when "00"   => v_dq := shift_right(w_diff, 4);
                when "01"   => v_dq := shift_right(w_diff, 3);
                when others => v_dq := shift_right(w_diff, 2);
            end case;
            v_n := signed(resize(w_qd, 16)) + resize(v_dq, 16);
            if s_fl = '1' then w_qn <= w_dd; else w_qn <= unsigned(v_n(13 downto 0)); end if;
            iq_we <= w_v4; w_v5 <= w_v4; w_c5 <= w_c4;
            -- W6: x the camera gain (two 8 x 4 products)
            w_glo <= w_qn(13 downto 6) * s_gain(3 downto 0);
            w_ghi <= w_qn(13 downto 6) * s_gain(7 downto 4);
            w_v6 <= w_v5; w_c6 <= w_c5;
            -- W7: the step, 0 .. 3
            v_g := resize(w_glo, 16) + shift_left(resize(w_ghi, 16), 4);
            if v_g(15) = '1' then gr_wd <= "11"; else gr_wd <= v_g(14 downto 13); end if;
            gr_we <= w_v6;
            gr_wa <= s_bank & (r_rb + resize(w_c6, 11));

            -- the read side: the block of the pixel at stage 0 (its value reaches gr_f with the pixel at stage 3)
            cm_sr <= cm_sr(6 downto 0) & (g_avid and not s_gav_p);
            if cm_sr(7) = '1' then
                cm_run <= '1'; cm_ph <= (others => '0'); cm_col <= (others => '0');
            elsif cm_run = '1' then
                v_cp := ('0' & cm_ph) + resize(s_xs, 7);
                cm_ph <= v_cp(5 downto 0);
                if v_cp(6) = '1' then cm_col <= cm_col + 1; end if;
            end if;
            gr_ra <= (not s_bank) & (r_rb + resize(cm_col, 11));
            gr_f <= gr_q;
        end if;
    end process p_src;

    data_out.y       <= std_logic_vector(o_y);
    data_out.u       <= std_logic_vector(C_MID);
    data_out.v       <= std_logic_vector(C_MID);
    data_out.avid    <= s_sy(ST_OUT)(3);
    data_out.hsync_n <= s_sy(ST_OUT)(2);
    data_out.vsync_n <= s_sy(ST_OUT)(1);
    data_out.field_n <= s_sy(ST_OUT)(0);

end architecture baravelle;
