-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Reuleaux v0.1.0 -- Vellum.  Franz Reuleaux's kinematic models (1870s): the Reuleaux triangle turning inside a
-- square and touching all four sides at every moment (the Watts square-hole drill), a curve of constant width.
-- A lattice of square cells fills the screen; in each a Reuleaux triangle of width w = r s rolls in a w-square
-- centred on its cell, its centroid wandering on a rounded-square path; each shape has a grey rim and a white
-- interior (its parallel inset, a second film).  Neighbouring cells turn in opposite senses (Gear) like meshed
-- gears, or all one way with alternate rows half a cycle apart (Wave).  Luma only: U = V = 512 on every pixel.
--
--   cell frame: u (h = half virtual px) from the beam DDA, wrapped into the cell; v (Q8 v-px) per line
--   E = G (w^2 - R^2 - |p|^2) + min(P, -P/2 - |Q|)      (1/16 px; p from the centroid; G = 1 / (2 w px))
--     P = 2GR p.e(phi + 90), Q = G sqrt3 R p.e(phi)      -> linear in u: DDAs  c u  (exact integer products)
--     G |p|^2 = G X^2 - 2 G cx X + G cx^2 + (row part)  -> G X^2 from a per-field table (two copies)
--   four cells per pixel (own, across x, across y, diagonal); each shape's interior is E > b (the rim band)
--   Bold   cov = clamp(8 + E + d)       Fine  cov = clamp(8 + h - |E + d|)      (d = the camera's dilation)
--   Grey   tone = triangle(19 sum cov_shape + 13 sum cov_interior) (films 0.6 / 0.4; Fine 26 / 18)
--   Ink    tone = triangle(32 sum cov)  (XOR, anti-aliased)
--
--   K1  X       lattice pan +-1.5 cells             K2  Y   the same, vertically
--   K3  Scale   cell 64 .. 476 virtual px (exponential)
--   K4  Nest    the rim band: no interior (0) .. an interior of about 0.9 of the shape (a thin rim)
--   K5  Drift   the turn: bipolar (Hypnos), centre still, 2^-12 .. 2^-3 of the 120-degree cycle per field
--   K6  Camera  the box-filtered luma swells (brighter than the field mean) or shrinks (darker) every shape
--   S7  Glide   Off / On      S8 Mesh  Gear / Wave      S9 Tone  Grey / Ink      S10 Weight  Bold / Fine
--   S11 Source  Video / Osc
--   P12 WIDTH   w / s: 0.55 (free spinning) .. 1.0 (the drill, a detent at 68 .. 72 %) .. 1.4 (lace)
--
-- (The spec's counter-rotating inner triangle was cut for fit, as its cut order says; K4 sets the rim band.)
--
-- Chassis: the Kinetic riley shell (via Vellum corolla) with Hardline flute's microcoded engine:
--   [A] TIMING AND VIRTUAL COORDINATES   timing-ID steps, vblank zone, width, generated avid, sync delay
--   [B][C] ENGINE                        the per-field program (holds, glides, Drift, pose, every constant)
--                                        and the per-line routine (the next line's row values), reuleaux.py
--   [L] LINE LOADER                      copies the routine's results into the row registers in the blanking
--   [T] TABLES                           G i^2 (two copies), the camera's dilation by level
--   [D] SOURCE FIELD                     luma (or Osc) -> box -> vertical IIR -> horizontal one-pole -> level
--   [P] PIXEL PATH                       beam DDAs, forms, minima, edge distances, coverage, films, tone
--   [F] OUTPUT CONDITIONING              luma [1 2 1]/4, 13/16 toward black, blanking gate
--
-- Stage numbering: a register "at stage S" holds pixel n at T + S + n (T = the g_start clock); s_gav_sr(k)
-- flags pixels 0 .. W - 1 at stage k + 2.  Pixels 0 .. W + 1 are rendered (the rest forced to black before
-- the [1 2 1] filter).  One latency (28) in every mode.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.reuleaux_pkg.all;
use work.all;

architecture reuleaux of program_top is
    constant C_LAT : integer := 28;   -- = processing_delay_clks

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
    -- a + b or a - b on ONE carry chain (the low column makes the carry-in)
    function f_as(a, b : signed; sub : std_logic) return signed is
        variable v_a, v_b, v_r : signed(a'length downto 0);
        variable v_o : signed(a'length - 1 downto 0);
    begin
        v_a := a & '1';
        if sub = '1' then v_b := (not b) & '1'; else v_b := b & '0'; end if;
        v_r := v_a + v_b;
        v_o := v_r(a'length downto 1);
        return v_o;
    end function;
    -- |x| as x xor sign (one's complement: -x - 1 for x < 0)
    function f_oabs(x : signed) return signed is
        variable v_x : signed(x'length - 1 downto 0);
    begin
        v_x := x;
        if v_x(v_x'high) = '1' then return not v_x; end if;
        return v_x;
    end function;
    -- saturate a 16-bit signed edge distance to 11 bits (+-1023 in 1/16 px)
    function f_sat11(x : signed(15 downto 0)) return signed is
    begin
        if x(15) = '0' and x(14 downto 10) /= "00000" then return to_signed(1023, 11);
        elsif x(15) = '1' and x(14 downto 10) /= "11111" then return to_signed(-1024, 11);
        else return x(10 downto 0);
        end if;
    end function;
    -- coverage 0 .. 16 of a 12-bit edge distance: Bold clamp(8 + x), Fine clamp(8 + h - |x|)
    function f_cov(x : signed(11 downto 0); h : unsigned(9 downto 0); fine : std_logic) return unsigned is
        variable v_t : signed(12 downto 0);
    begin
        if fine = '1' then
            v_t := signed(resize(h, 13)) + 8 - resize(f_oabs(x), 13);
        else
            v_t := resize(x, 13) + 8;
        end if;
        if v_t(12) = '1' then return to_unsigned(0, 5);
        elsif v_t > 16 then return to_unsigned(16, 5);
        else return unsigned(v_t(4 downto 0));
        end if;
    end function;

    attribute no_rw_check : boolean;
    attribute keep : boolean;

    type t_s16x4 is array (0 to 3) of signed(15 downto 0);
    type t_s12x4 is array (0 to 3) of signed(11 downto 0);
    type t_u5x4  is array (0 to 3) of unsigned(4 downto 0);

    -- [A] timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal w_dxm  : unsigned(10 downto 0);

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
    signal s_gav_sr   : t_bit_shift := (others => '0');
    signal s_field_q  : std_logic := '1';
    signal s_st       : std_logic_vector(0 to 3) := (others => '0');   -- s_st(k) = g_start delayed k + 1

    -- switches (latched at the zone start)
    signal s_glide : std_logic := '1';
    signal s_wave, s_ink, s_fine, s_src : std_logic := '0';
    signal c_Lm   : unsigned(7 downto 0) := (others => '0');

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
    signal rf_ram : t_c_rx_rfi := C_RX_RFI;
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

    -- the engine's outputs (per field)
    signal c_u0   : signed(11 downto 0) := (others => '0');
    signal c_par0 : std_logic := '0';
    signal c_sh   : unsigned(10 downto 0) := to_unsigned(302, 11);
    signal c_uhi  : signed(11 downto 0) := (others => '0');
    signal c_k1, c_k2 : signed(11 downto 0) := (others => '0');      -- wrap prediction thresholds
    signal c_xw   : signed(11 downto 0) := (others => '0');          -- xs - s_h
    signal c_IP, c_WP, c_P0, c_IQ, c_WQ, c_Q0 : signed(25 downto 0) := (others => '0');
    signal c_IC, c_WC, c_C0 : signed(23 downto 0) := (others => '0');
    signal c_aps, c_aqs : signed(25 downto 0) := (others => '0');
    signal c_c2s  : signed(23 downto 0) := (others => '0');
    signal c_G    : unsigned(16 downto 0) := (others => '0');
    signal c_hw   : unsigned(9 downto 0) := (others => '0');
    signal c_b    : signed(15 downto 0) := (others => '0');          -- the rim band's interior offset
    signal c_cg   : signed(15 downto 0) := (others => '0');
    signal c_cdo  : signed(15 downto 0) := (others => '0');

    -- [L] line loader and the row registers
    signal ld_rdy, ld_cons, ld_run : std_logic := '0';
    signal ld_a   : unsigned(3 downto 0) := (others => '0');
    signal ld_v   : std_logic := '0';
    signal ld_i   : unsigned(3 downto 0) := (others => '0');
    signal ld_kick : std_logic := '0';
    signal l_P0, l_P2, l_Q0, l_Q2, l_K0, l_K2 : signed(15 downto 0) := (others => '0');
    signal l_rp   : std_logic := '0';

    -- [T] tables
    type t_q is array (0 to 1023) of unsigned(15 downto 0);
    signal qa_ram, qb_ram : t_q := (others => (others => '0'));
    attribute no_rw_check of qa_ram : signal is true;
    attribute no_rw_check of qb_ram : signal is true;
    signal qa_q, qb_q, qa_f, qb_f : unsigned(15 downto 0) := (others => '0');
    signal qf_run : std_logic := '0';
    signal qf_i   : unsigned(9 downto 0) := (others => '0');
    signal qf_S   : unsigned(35 downto 0) := (others => '0');
    signal qf_D   : unsigned(26 downto 0) := (others => '0');
    signal qf_we  : std_logic := '0';
    signal qf_wa  : unsigned(9 downto 0) := (others => '0');
    signal qf_wd  : unsigned(15 downto 0) := (others => '0');
    type t_ct is array (0 to 255) of signed(15 downto 0);
    signal ct_ram : t_ct := (others => (others => '0'));
    attribute no_rw_check of ct_ram : signal is true;
    signal ct_q : signed(15 downto 0) := (others => '0');
    signal ct_a : unsigned(7 downto 0) := (others => '0');
    signal cf_run : std_logic := '0';
    signal cf_acc : signed(23 downto 0) := (others => '0');
    signal cf_we  : std_logic := '0';
    signal cf_wa  : unsigned(7 downto 0) := (others => '0');
    signal cf_wd  : signed(15 downto 0) := (others => '0');

    -- [D] source field
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    signal s_sl, s_p, s_pfirst : unsigned(7 downto 0) := (others => '0');
    signal s_avd : std_logic_vector(1 to 5) := (others => '0');
    signal s_col, s_pcol, s_bcol, s_ecol : unsigned(10 downto 0) := (others => '0');
    signal c_b64 : std_logic := '1';
    signal c_brp : unsigned(7 downto 0) := to_unsigned(193, 8);
    signal c_iir : unsigned(2 downto 0) := to_unsigned(4, 3);
    type t_bx is array (0 to 255) of unsigned(7 downto 0);
    signal bx_ram : t_bx := (others => (others => '0'));
    attribute no_rw_check of bx_ram : signal is true;
    signal bx_wp, bx_rp : unsigned(7 downto 0) := (others => '0');
    signal bx_q : unsigned(7 downto 0) := (others => '0');
    signal s_bcnt : unsigned(6 downto 0) := (others => '0');
    signal s_bsum : unsigned(13 downto 0) := (others => '0');
    signal s_ev, s_fl : std_logic := '0';
    signal s_eb, s_eq : unsigned(11 downto 0) := (others => '0');
    type t_lb is array (0 to 1023) of unsigned(11 downto 0);
    signal lb_ram : t_lb := (others => (others => '0'));
    attribute no_rw_check of lb_ram : signal is true;
    signal lb_q1, lb_wd : unsigned(11 downto 0) := (others => '0');
    signal lb_wa : unsigned(9 downto 0) := (others => '0');
    signal lb_we : std_logic := '0';
    signal h_cur, h_prev, s8_q, s_hq : unsigned(11 downto 0) := (others => '0');
    signal h_ph : std_logic := '0';
    signal lm_acc : unsigned(27 downto 0) := (others => '0');

    -- [P] pixel path
    signal b_u    : signed(11 downto 0) := (others => '0');
    signal b_par, b_w : std_logic := '0';
    signal b_w2, b_w3 : std_logic := '0';
    attribute keep of b_w2 : signal is true;
    attribute keep of b_w3 : signal is true;
    signal b_Lp, b_Lq : signed(25 downto 0) := (others => '0');
    signal b_Lc   : signed(23 downto 0) := (others => '0');
    signal s2_au, s2_tb : unsigned(9 downto 0) := (others => '0');
    signal s2_Ap, s2_Dp, s2_Aq, s2_Dq : signed(13 downto 0) := (others => '0');
    signal s2_Ac, s2_Dc : signed(11 downto 0) := (others => '0');
    signal s2_n   : std_logic_vector(3 downto 0) := (others => '0');
    signal s3_P, s3_Q : t_s16x4 := (others => (others => '0'));
    signal s3_Ac, s3_Dc, s4_Ac, s4_Dc, s5_Ac, s5_Dc : signed(11 downto 0) := (others => '0');
    signal s3_n, s4_n, s5_n : std_logic_vector(3 downto 0) := (others => '0');
    signal s4_P, s4_T : t_s16x4 := (others => (others => '0'));
    signal s5_m, s5_K : t_s16x4 := (others => (others => '0'));
    signal s6_H, s6_m : t_s16x4 := (others => (others => '0'));
    signal s7_E : t_s16x4 := (others => (others => '0'));
    signal s7_d, s7_db : signed(15 downto 0) := (others => '0');
    signal s8_Eo, s8_Ei : t_s12x4 := (others => (others => '0'));
    signal s9_c, s9_ci : t_u5x4 := (others => (others => '0'));
    signal s10_s01, s10_s23, s10_i01, s10_i23 : unsigned(5 downto 0) := (others => '0');
    signal s11_S, s11_Si : unsigned(6 downto 0) := (others => '0');
    signal s12_a, s12_b, s12_c : unsigned(11 downto 0) := (others => '0');
    signal s13_t : unsigned(11 downto 0) := (others => '0');
    signal s14_a : unsigned(17 downto 0) := (others => '0');
    signal s14_b : unsigned(11 downto 0) := (others => '0');
    signal s15_y : unsigned(9 downto 0) := to_unsigned(64, 10);

    -- [F] output conditioning
    type t_u10 is array (natural range <>) of unsigned(9 downto 0);
    signal s_yd : t_u10(16 to 21) := (others => to_unsigned(64, 10));
    signal s22_ya : unsigned(11 downto 0) := (others => '0');
    signal s22_yb : unsigned(9 downto 0) := (others => '0');
    signal s23_y, s24_y, s25_y : unsigned(9 downto 0) := to_unsigned(64, 10);

begin

    ---------------------------------------------------------------------------
    -- ROMs and RAMs (one write statement each; registered reads)
    ---------------------------------------------------------------------------
    p_bxram : process(clk)
    begin
        if rising_edge(clk) then
            bx_q <= bx_ram(to_integer(bx_rp));
            if s_avd(2) = '1' then bx_ram(to_integer(bx_wp)) <= s_p; end if;
        end if;
    end process p_bxram;

    p_lbram : process(clk)
    begin
        if rising_edge(clk) then
            lb_q1 <= lb_ram(to_integer(s_pcol(10 downto 1)));
            if lb_we = '1' then lb_ram(to_integer(lb_wa)) <= lb_wd; end if;
        end if;
    end process p_lbram;

    -- the quadratic table, two copies (own cell |u|, neighbour s_h - |u|): written in the vblank zone only
    p_qa : process(clk) begin
        if rising_edge(clk) then
            qa_q <= qa_ram(to_integer(s2_au));
            if qf_we = '1' then qa_ram(to_integer(qf_wa)) <= qf_wd; end if;
        end if;
    end process p_qa;
    p_qb : process(clk) begin
        if rising_edge(clk) then
            qb_q <= qb_ram(to_integer(s2_tb));
            if qf_we = '1' then qb_ram(to_integer(qf_wa)) <= qf_wd; end if;
        end if;
    end process p_qb;

    -- the camera's dilation by level: written in the vblank zone only (address at stage 5)
    p_ctram : process(clk)
    begin
        if rising_edge(clk) then
            ct_q <= ct_ram(to_integer(ct_a));
            if cf_we = '1' then ct_ram(to_integer(cf_wa)) <= cf_wd; end if;
        end if;
    end process p_ctram;

    w_dxm <= to_unsigned(1440, 11) when s_xs = 4 else to_unsigned(1920, 11);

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
                s_wave  <= registers_in(6)(1);
                s_ink   <= registers_in(6)(2);
                s_fine  <= registers_in(6)(3);
                s_src   <= registers_in(6)(4);
                c_Lm    <= lm_acc(27 downto 20);
                s_xs    <= s_xsr;
                case to_integer(s_xsr) is                  -- Osc step, box length, its read offset
                    when 4      => s_oxs <= to_unsigned(204, 9); c_b64 <= '0'; c_brp <= to_unsigned(225, 8);
                    when 3      => s_oxs <= to_unsigned(153, 9); c_b64 <= '0'; c_brp <= to_unsigned(225, 8);
                    when others => s_oxs <= to_unsigned(102, 9); c_b64 <= '1'; c_brp <= to_unsigned(193, 8);
                end case;
                -- the vertical IIR's shift: a time constant of about 16 .. 24 virtual lines in every mode
                if s_ys >= 960 then c_iir <= to_unsigned(2, 3);
                elsif s_ys >= 480 then c_iir <= to_unsigned(3, 3);
                else c_iir <= to_unsigned(4, 3); end if;
            end if;
            g_wm1 <= s_w - 1;
            s_oys <= resize(shift_right(resize(s_ys, 19) * to_unsigned(121, 7), 8), 10);

            -- [A] sync delay, generated-avid and start-pulse shift registers (field_n is tied high by the
            -- core on every input, so it only gets a register)
            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_gav_sr(i) <= s_gav_sr(i - 1);
            end loop;
            s_field_q <= data_in.field_n;
            s_st <= g_start & s_st(0 to 2);
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- [B][C] THE ENGINE (Hardline flute's).  Address 0 is started at every zone
    -- start (the per-field program, which ends with line 0's row values);
    -- address 1 by the line loader once per line (the next line's row values).
    -- Three clocks per micro-op, serial multiply (18 steps) and shift.
    ---------------------------------------------------------------------------
    with e_irf(3 downto 0) select w_in <=
        resize(s_xs, 16)            when x"8",
        resize(s_ys, 16)            when x"9",
        unsigned(ft_q)              when x"B",
        resize(e_cnt, 16)           when x"C",
        resize(c_Lm, 16)            when x"D",
        resize(w_dxm, 16)           when x"E",
        (others => '0')             when x"A" | x"F",
        resize(unsigned(registers_in(to_integer(unsigned(e_irf(2 downto 0))))), 16) when others;

    e_out <= '1' when e_run = '1' and e_ph = "10" and x_out = '1' else '0';

    p_eng : process(clk)
        variable v_op  : std_logic_vector(3 downto 0);
        variable v_arg : std_logic_vector(11 downto 0);
        variable v_gate, v_sub, v_shift, v_last, v_cond, v_fetch, v_nz : std_logic;
        variable v_bx  : signed(36 downto 0);
        variable v_t   : signed(37 downto 0);
        variable v_sum : signed(36 downto 0);
        variable v_ra  : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            v_op := e_irf(15 downto 12);
            v_arg := e_irf(11 downto 0);
            v_fetch := '0';
            ft_q <= C_RX_FT(to_integer(ft_adr));
            -- the register file's one read port: the engine (phase 0) or the line loader (engine halted)
            if ld_run = '1' then v_ra := resize(ld_a, 8); else v_ra := unsigned(e_ir(7 downto 0)); end if;
            if ld_run = '1' or e_ph = "00" then
                rf_q <= rf_ram(to_integer(v_ra));
            end if;
            if e_run = '1' and e_ph = "10" and x_st = '1' then
                rf_ram(to_integer(unsigned(e_irf(7 downto 0)))) <= std_logic_vector(e_acc(31 downto 0));
            end if;

            if s_zgo = '1' then
                e_run <= '1'; e_pc <= (others => '0'); e_ph <= "11";
            elsif ld_kick = '1' then
                e_run <= '1'; e_pc <= to_unsigned(1, 10); e_ph <= "11";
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
                            when "010"  => v_cond := s_wave;
                            when others => v_cond := s_fine;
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
                    when others =>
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
                e_ir <= C_RX_UC(to_integer(e_pc));
            end if;

            -- the engine's output registers
            if e_out = '1' then
                case to_integer(unsigned(e_irf(4 downto 0))) is
                    when 0  => ft_adr <= unsigned(e_acc(9 downto 0));
                    when 1  => c_u0(11) <= not e_acc(11); c_u0(10 downto 0) <= e_acc(10 downto 0);   -- u0 + 2048
                               c_par0 <= e_acc(12);
                    when 2  => c_sh <= unsigned(e_acc(10 downto 0));
                    when 3  => c_IP  <= e_acc(25 downto 0);
                    when 4  => c_WP  <= e_acc(25 downto 0);
                    when 5  => c_P0  <= e_acc(25 downto 0);
                    when 6  => c_IQ  <= e_acc(25 downto 0);
                    when 7  => c_WQ  <= e_acc(25 downto 0);
                    when 8  => c_Q0  <= e_acc(25 downto 0);
                    when 9  => c_IC  <= e_acc(23 downto 0);
                    when 10 => c_WC  <= e_acc(23 downto 0);
                    when 11 => c_C0  <= e_acc(23 downto 0);
                    when 12 => c_b   <= e_acc(15 downto 0);
                    when 18 => c_aps <= e_acc(25 downto 0);
                    when 19 => c_aqs <= e_acc(25 downto 0);
                    when 20 => c_c2s <= e_acc(23 downto 0);
                    when 21 => c_G   <= unsigned(e_acc(16 downto 0));
                    when 22 => c_hw <= unsigned(e_acc(9 downto 0));
                    when 23 => c_cg  <= e_acc(15 downto 0);
                    when 25 => c_cdo <= e_acc(15 downto 0);
                    when 28 => c_uhi <= e_acc(11 downto 0);
                    when others => null;
                end case;
            end if;
            -- the beam's wrap prediction thresholds (quasi-static)
            c_xw <= signed(resize(s_xs, 12)) - signed(resize(c_sh, 12));
            c_k1 <= c_uhi - signed(resize(s_xs, 12));
            c_k2 <= c_uhi - c_xw;
        end if;
    end process p_eng;

    ---------------------------------------------------------------------------
    -- [L] LINE LOADER: when the routine has the next line ready, the current
    -- line has started (consumed) and its pixels have left the stages that read
    -- the row registers, copy register-file words 0 .. 6 into them, then start
    -- the routine for the line after.  Reset at every zone start.
    ---------------------------------------------------------------------------
    p_load : process(clk)
        variable v_busy : std_logic;
    begin
        if rising_edge(clk) then
            v_busy := g_start or g_avid or s_gav_sr(6);
            ld_kick <= '0';
            ld_v <= '0';
            if s_zgo = '1' then
                ld_rdy <= '0'; ld_cons <= '1'; ld_run <= '0';
            else
                if e_out = '1' and e_irf(4 downto 0) = "11011" then ld_rdy <= '1'; end if;
                if g_start = '1' then ld_cons <= '1'; end if;
                if ld_run = '1' then
                    ld_v <= '1'; ld_i <= ld_a;
                    if ld_a = 6 then ld_run <= '0'; ld_kick <= '1'; end if;
                    ld_a <= ld_a + 1;
                elsif ld_rdy = '1' and ld_cons = '1' and e_run = '0' and v_busy = '0' and ld_kick = '0' then
                    ld_run <= '1'; ld_a <= (others => '0'); ld_rdy <= '0'; ld_cons <= '0';
                end if;
            end if;
            -- the read data arrives one clock after its address
            if ld_v = '1' then
                case to_integer(ld_i) is
                    when 0 => l_P0 <= signed(rf_q(15 downto 0));
                    when 1 => l_P2 <= signed(rf_q(15 downto 0));
                    when 2 => l_Q0 <= signed(rf_q(15 downto 0));
                    when 3 => l_Q2 <= signed(rf_q(15 downto 0));
                    when 4 => l_K0 <= signed(rf_q(15 downto 0));
                    when 5 => l_K2 <= signed(rf_q(15 downto 0));
                    when others => l_rp <= rf_q(0);
                end case;
            end if;
        end if;
    end process p_load;

    ---------------------------------------------------------------------------
    -- [T] TABLE FILLS (vblank zone): T(i) = G i^2 >> 20 by second differences
    -- (both copies); the camera's dilation d(L) = clamp((T0 + L g) >> 8, -2048,
    -- dmax_o)
    ---------------------------------------------------------------------------
    p_fill : process(clk)
        variable v_t : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            qf_we <= '0';
            if e_out = '1' and e_irf(4 downto 0) = "10101" then
                qf_run <= '1'; qf_i <= (others => '0');
                qf_S <= (others => '0'); qf_D <= resize(unsigned(e_acc(16 downto 0)), 27);
            elsif qf_run = '1' then
                qf_we <= '1'; qf_wa <= qf_i;
                qf_wd <= qf_S(35 downto 20);                       -- G i^2 < 2^36 for i < 1024
                qf_S <= qf_S + resize(qf_D, 36);
                qf_D <= qf_D + resize(c_G & '0', 27);
                qf_i <= qf_i + 1;
                if qf_i = 1023 then qf_run <= '0'; end if;
            end if;

            cf_we <= '0';
            if e_out = '1' and e_irf(4 downto 0) = "11000" then
                cf_run <= '1'; cf_wa <= (others => '1');
                cf_acc <= e_acc(23 downto 0);
            elsif cf_run = '1' then
                v_t := resize(shift_right(cf_acc, 8), 16);
                cf_we <= '1'; cf_wa <= cf_wa + 1;
                if v_t < -2048 then cf_wd <= to_signed(-2048, 16);
                elsif v_t > c_cdo then cf_wd <= c_cdo;
                else cf_wd <= v_t; end if;
                cf_acc <= cf_acc + resize(c_cg, 24);
                if cf_wa = 254 then cf_run <= '0'; end if;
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
    -- [D] SOURCE FIELD: luma (or the Osc lattice) -> box over 64 virtual px
    -- (48 at 720p), edge-replicated and reloaded at every line start (the box's
    -- resync) -> vertical one-pole IIR in a 12-bit line store (half horizontal
    -- resolution; the first line of a field loads it) -> horizontal one-pole
    -- (>> 3, reloaded at pixel 0) -> camera level 0 .. 255 (stage 5).
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l   : unsigned(7 downto 0);
        variable v_s   : unsigned(7 downto 0);
        variable v_tap : unsigned(7 downto 0);
        variable v_d   : signed(12 downto 0);
        variable v_dd  : signed(12 downto 0);
        variable v_n   : signed(12 downto 0);
        variable v_m   : unsigned(12 downto 0);
        variable v_h   : signed(12 downto 0);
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

            -- the source sample: (luma >> 2) - 16, or the lattice
            v_l := unsigned(data_in.y(9 downto 2));
            if s_src = '1' then s_sl <= s_osum;
            elsif v_l > 16 then s_sl <= v_l - 16;
            else s_sl <= (others => '0'); end if;
            s_avd <= data_in.avid & s_avd(1 to 4);
            if s_avd(1) = '1' then s_col <= s_col + 1; else s_col <= (others => '0'); end if;
            s_p <= s_sl;
            s_pcol <= s_col;

            -- box: sum of the last N samples; the samples before the line start count as the first one
            if s_avd(2) = '1' then bx_wp <= bx_wp + 1; bx_rp <= bx_rp + 1;
            else bx_wp <= (others => '0'); bx_rp <= c_brp; end if;
            if (c_b64 = '1' and s_bcnt /= 64) or (c_b64 = '0' and s_bcnt /= 32) then v_tap := s_pfirst; else v_tap := bx_q; end if;
            if s_avd(2) = '1' and s_avd(3) = '0' then
                s_pfirst <= s_p;
                if c_b64 = '1' then s_bsum <= shift_left(resize(s_p, 14), 6);
                else s_bsum <= shift_left(resize(s_p, 14), 5); end if;
                s_bcnt <= to_unsigned(1, 7);
            elsif s_avd(2) = '1' then
                s_bsum <= s_bsum + s_p - v_tap;
                if (c_b64 = '1' and s_bcnt /= 64) or (c_b64 = '0' and s_bcnt /= 32) then s_bcnt <= s_bcnt + 1; end if;
            end if;
            s_bcol <= s_pcol;

            -- vertical IIR on the odd columns, q += (box - q) >> k (the first line: q = box)
            if c_b64 = '1' then s_eb <= s_bsum(13 downto 2); else s_eb <= s_bsum(12 downto 1); end if;
            s_eq <= lb_q1;
            s_ev <= s_avd(3) and s_bcol(0); s_ecol <= s_bcol;
            if s_zone = '1' then s_fl <= '1';
            elsif s_avd(5) = '1' and s_avd(4) = '0' then s_fl <= '0'; end if;
            v_d := signed(resize(s_eb, 13)) - signed(resize(s_eq, 13));
            case to_integer(c_iir) is
                when 2      => v_dd := shift_right(v_d, 2);
                when 3      => v_dd := shift_right(v_d, 3);
                when others => v_dd := shift_right(v_d, 4);
            end case;
            v_n := signed(resize(s_eq, 13)) + v_dd;
            if s_fl = '1' then lb_wd <= s_eb; else lb_wd <= unsigned(v_n(11 downto 0)); end if;
            lb_we <= s_ev; lb_wa <= s_ecol(10 downto 1);

            -- the tap: the last two columns written, interpolated on the clock after a write
            if lb_we = '1' then
                h_cur <= lb_wd; h_prev <= h_cur; h_ph <= '1';
            else
                h_ph <= '0';
            end if;
            v_m := resize(h_cur, 13) + resize(h_prev, 13);
            if h_ph = '1' then s8_q <= v_m(12 downto 1); else s8_q <= h_cur; end if;
            -- horizontal one-pole (stage 4), reloaded with pixel 0's tap
            v_h := signed(resize(s8_q, 13)) - signed(resize(s_hq, 13));
            if s_st(2) = '1' then s_hq <= s8_q;
            else s_hq <= unsigned(signed(s_hq) + resize(shift_right(v_h, 3), 12)); end if;
            ct_a <= s_hq(11 downto 4);                                                   -- stage 5
            -- the camera's running mean level (about one field)
            if s_gav_sr(3) = '1' then lm_acc <= lm_acc + ct_a - lm_acc(27 downto 20); end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- [P] PIXEL PATH (edge distances E in 1/16 px)
    --   1   beam: u (h) wrapped into the cell, column parity, c u for the five forms (exact)
    --   2   |u|, s_h - |u| (table addresses); the neighbour-cell forms c (u - sgn(u) s_h); top 14 bits
    --   3   P_n, Q_n = row part +- column part (cells 0 .. 3: own, across x, across y, diagonal)
    --   4   T_n = -(P_n >> 1) - 1 - |Q_n|          5   m_n = min(P_n, T_n);  K_n = row K - G X^2 (table)
    --   6   H_n = K_n +- 2 G cx X                  7   E_n = H_n + m_n;  the dilation d and d - b (rim band)
    --   8   E + d, E + d - b, saturated            9   coverage of the shapes and their interiors
    --   10, 11  sums
    --   12, 13  films                              14, 15  tone -> luma
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_neg : std_logic;
        variable v_s   : std_logic;
        variable v_d26 : signed(25 downto 0);
        variable v_d24 : signed(23 downto 0);
        variable v_au  : unsigned(10 downto 0);
        variable v_rp  : signed(15 downto 0);
        variable v_z   : signed(15 downto 0);
        variable v_nb  : std_logic;
        variable v_t   : unsigned(11 downto 0);
        variable v_t9  : unsigned(8 downto 0);
        variable v_sum7   : unsigned(11 downto 0);
        variable v_ci  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- 1: the beam.  b_w = this pixel wraps into the next cell after it (predicted one pixel ahead)
            if g_start = '1' then
                b_u <= c_u0; b_par <= c_par0;
                if c_u0 >= c_uhi then b_w <= '1'; b_w2 <= '1'; b_w3 <= '1';
                else b_w <= '0'; b_w2 <= '0'; b_w3 <= '0'; end if;
                b_Lp <= c_P0; b_Lq <= c_Q0; b_Lc <= c_C0;
            else
                if b_w = '1' then
                    b_u <= b_u + c_xw; b_par <= not b_par;
                    if b_u >= c_k2 then b_w <= '1'; b_w2 <= '1'; b_w3 <= '1';
                    else b_w <= '0'; b_w2 <= '0'; b_w3 <= '0'; end if;
                else
                    b_u <= b_u + signed(resize(s_xs, 12));
                    if b_u >= c_k1 then b_w <= '1'; b_w2 <= '1'; b_w3 <= '1';
                    else b_w <= '0'; b_w2 <= '0'; b_w3 <= '0'; end if;
                end if;
                if b_w2 = '1' then b_Lp <= b_Lp + c_WP; b_Lq <= b_Lq + c_WQ;
                else b_Lp <= b_Lp + c_IP; b_Lq <= b_Lq + c_IQ; end if;
                if b_w3 = '1' then b_Lc <= b_Lc + c_WC; else b_Lc <= b_Lc + c_IC; end if;
            end if;

            -- 2: table addresses; the neighbour forms at full width, then the top bits
            v_neg := b_u(11);
            if v_neg = '1' then
                v_au := unsigned(resize(-b_u, 11));
                s2_tb <= resize(unsigned(signed(resize(c_sh, 12)) + b_u), 10);
            else
                v_au := unsigned(resize(b_u, 11));
                s2_tb <= resize(unsigned(signed(resize(c_sh, 12)) - b_u), 10);
            end if;
            s2_au <= v_au(9 downto 0);
            v_d26 := f_as(b_Lp, c_aps, not v_neg); s2_Dp <= v_d26(25 downto 12);
            v_d26 := f_as(b_Lq, c_aqs, not v_neg); s2_Dq <= v_d26(25 downto 12);
            v_d24 := f_as(b_Lc, c_c2s, not v_neg); s2_Dc <= v_d24(23 downto 12);
            s2_Ap <= b_Lp(25 downto 12); s2_Aq <= b_Lq(25 downto 12); s2_Ac <= b_Lc(23 downto 12);
            -- the cells' mirror signs: Gear = checkerboard x-mirror; Wave = rows alternately point-reflected
            if s_wave = '1' then
                s2_n <= (not l_rp) & (not l_rp) & l_rp & l_rp;
            else
                v_s := b_par xor l_rp;
                s2_n <= v_s & (not v_s) & (not v_s) & v_s;
            end if;

            -- 3: the forms of cells 0 .. 3 (own, across x, across y, diagonal)
            for n in 0 to 3 loop
                v_nb := s2_n(n);
                if n < 2 then v_rp := l_P0; else v_rp := l_P2; end if;
                if n = 0 or n = 2 then v_z := resize(s2_Ap, 16); else v_z := resize(s2_Dp, 16); end if;
                s3_P(n) <= f_as(v_rp, v_z, v_nb);
                if n < 2 then v_rp := l_Q0; else v_rp := l_Q2; end if;
                if n = 0 or n = 2 then v_z := resize(s2_Aq, 16); else v_z := resize(s2_Dq, 16); end if;
                s3_Q(n) <= f_as(v_rp, v_z, v_nb);
            end loop;
            s3_Ac <= s2_Ac; s3_Dc <= s2_Dc; s3_n <= s2_n;

            -- 4: T = -(P >> 1) - 1 - |Q|
            for n in 0 to 3 loop
                s4_T(n) <= (not shift_right(s3_P(n), 1)) - f_oabs(s3_Q(n));
                s4_P(n) <= s3_P(n);
            end loop;
            s4_Ac <= s3_Ac; s4_Dc <= s3_Dc; s4_n <= s3_n;
            qa_f <= qa_q; qb_f <= qb_q;

            -- 5: the minimum; the row constant less G X^2
            for n in 0 to 3 loop
                if s4_T(n) < s4_P(n) then s5_m(n) <= s4_T(n); else s5_m(n) <= s4_P(n); end if;
            end loop;
            s5_K(0) <= l_K0 - signed(qa_f);
            s5_K(1) <= l_K0 - signed(qb_f);
            s5_K(2) <= l_K2 - signed(qa_f);
            s5_K(3) <= l_K2 - signed(qb_f);
            s5_Ac <= s4_Ac; s5_Dc <= s4_Dc; s5_n <= s4_n;

            -- 6: the centroid's cross term
            for n in 0 to 3 loop
                if n = 0 or n = 2 then v_z := resize(s5_Ac, 16); else v_z := resize(s5_Dc, 16); end if;
                s6_H(n) <= f_as(s5_K(n), v_z, s5_n(n));
                s6_m(n) <= s5_m(n);
            end loop;

            -- 7: the edge distances; the camera's dilation (and less the rim band for the interiors)
            for n in 0 to 3 loop
                s7_E(n) <= s6_H(n) + s6_m(n);
            end loop;
            s7_d <= ct_q;
            s7_db <= ct_q - c_b;

            -- 8: dilated shape and interior distances, saturated to 11 bits
            for n in 0 to 3 loop
                s8_Eo(n) <= resize(f_sat11(s7_E(n) + s7_d), 12);
                s8_Ei(n) <= resize(f_sat11(s7_E(n) + s7_db), 12);
            end loop;

            -- 9: coverage (17 levels)
            for n in 0 to 3 loop
                s9_c(n) <= f_cov(s8_Eo(n), c_hw, s_fine);
                s9_ci(n) <= f_cov(s8_Ei(n), c_hw, s_fine);
            end loop;

            -- 10, 11: the sums
            s10_s01 <= resize(s9_c(0), 6) + resize(s9_c(1), 6);
            s10_s23 <= resize(s9_c(2), 6) + resize(s9_c(3), 6);
            s10_i01 <= resize(s9_ci(0), 6) + resize(s9_ci(1), 6);
            s10_i23 <= resize(s9_ci(2), 6) + resize(s9_ci(3), 6);
            s11_S <= resize(s10_s01, 7) + resize(s10_s23, 7);
            s11_Si <= resize(s10_i01, 7) + resize(s10_i23, 7);

            -- 12, 13: films: Grey Bold 19 S + 13 Si, Grey Fine 26 S + 18 Si, Ink 32 (S + Si)
            v_sum7 := resize(s11_S, 12); v_ci := resize(s11_Si, 12);
            if s_ink = '1' then
                s12_a <= shift_left(v_sum7, 5); s12_b <= shift_left(v_ci, 5); s12_c <= (others => '0');
            elsif s_fine = '1' then
                s12_a <= shift_left(v_sum7, 4) + shift_left(v_sum7, 3);
                s12_b <= shift_left(v_sum7, 1) + shift_left(v_ci, 4);
                s12_c <= shift_left(v_ci, 1);
            else
                s12_a <= shift_left(v_sum7, 4) + shift_left(v_sum7, 1);
                s12_b <= v_sum7 + shift_left(v_ci, 3);
                s12_c <= shift_left(v_ci, 2) + v_ci;
            end if;
            s13_t <= s12_a + s12_b + s12_c;

            -- 14, 15: the tone (triangle, period 1024) -> luma 64 + tone x 219 / 128 (white 938)
            v_t := s13_t;
            if v_t(9) = '1' then v_t9 := not v_t(8 downto 0); else v_t9 := v_t(8 downto 0); end if;
            s14_a <= shift_left(resize(v_t9, 18), 8) - shift_left(resize(v_t9, 18), 5);
            s14_b <= shift_left(resize(v_t9, 12), 2) + resize(v_t9, 12);
            v_t := resize(shift_right(s14_a - resize(s14_b, 18), 7), 12);
            s15_y <= resize(v_t, 10) + 64;
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- [F] OUTPUT CONDITIONING: black outside pixels 0 .. W + 1 (16), delays
    -- (17 .. 21), luma [1 2 1]/4 (22, 23), 13/16 toward black (24), blanking
    -- gate (25).  Chroma is 512 on every pixel.
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_dl : unsigned(9 downto 0);
        variable v_y  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            if s_gav_sr(13) = '1' or s_gav_sr(15) = '1' then s_yd(16) <= s15_y;
            else s_yd(16) <= to_unsigned(64, 10); end if;
            for i in 17 to 21 loop s_yd(i) <= s_yd(i - 1); end loop;
            s22_ya <= resize(s_yd(19), 12) + resize(s_yd(21), 12) + 2;
            s22_yb <= s_yd(20);
            v_y := s22_ya + shift_left(resize(s22_yb, 12), 1);
            s23_y <= v_y(11 downto 2);
            if s23_y > 64 then v_dl := s23_y - 64; else v_dl := (others => '0'); end if;
            s24_y <= s23_y - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            if s_gav_sr(C_LAT - 2) = '1' then
                s25_y <= s24_y;
            else
                s25_y <= to_unsigned(64, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s25_y);
    data_out.u       <= std_logic_vector(to_unsigned(512, 10));
    data_out.v       <= std_logic_vector(to_unsigned(512, 10));
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_q;
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture reuleaux;
