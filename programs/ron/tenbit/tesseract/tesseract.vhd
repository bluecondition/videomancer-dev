-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Tesseract v0.1.0 -- Tenbit 7: four-dimensional polytopes as HD vector wireframe, turning through W.
-- Third design: forked from bishop (programs/ron/bishop, HW-validated wireframe head): its active-edge-list
-- rasteriser (edge records + current_x DDA in block RAM, an edge walk that builds the active list, one sweep per
-- active edge and row) with the 4-D geometry in place of the head's morph engine.
--
-- The machine:
--   per field (vblank zone): the geometry engine rotates up to 64 vertices of the selected solid (4x4 matrix from
--     four plane rotations), projects them 4-D -> 2-D with one reciprocal (F = 1 / (1 - w p4 - z p3)), and writes
--     one record per edge: {ymin, ymax, x at the first cap row, slope, x extent, parity class, depth class}
--   per line (one row ahead, into the bank the display is not reading): bishop's edge walk and sweep stamping
--     into a 2-bit detail bank {depth class, line}, plus each edge's crossing XORed into a 2-bit toggle bank
--   per pixel: the display bank (read mirrored for Twin, cleared behind the beam), two parity accumulators (the
--     stained-glass fill), the palette, the camera ground, [1 2 1] on Y U V, luma 13/16, blanking gate.
--
--   K1 Mode   Tesseract / 5-Cell / 16-Cell / 24-Cell / Duo 3x8 / Duo 6x6 / Torus / Nested
--   K2 Tumble  K3 Depth  K4 Size  K5 Line  K6 Camera
--   S7 Wire / Glass   S8 Flat / Depth   S9 Single / Twin   S10 Vector / Blueprint   S11 Video / Osc
--   P12 4D TURN
-- Colours in the hardware convention (u = Cr, v = Cb).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.tesseract_pkg.all;
use work.all;

architecture tesseract of program_top is
    constant C_LAT : integer := 8;   -- = processing_delay_clks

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

    attribute no_rw_check : boolean;

    ---------------------------------------------------------------------------
    -- edge records (written by the geometry in the zone, read by the walk) and the DDA state
    ---------------------------------------------------------------------------
    type t_r16 is array (0 to 127) of std_logic_vector(15 downto 0);
    type t_r32 is array (0 to 127) of std_logic_vector(31 downto 0);
    signal rm_y0, rm_y1, rm_xl, rm_xh : t_r16 := (others => (others => '0'));
    signal rm_xt, rm_sl : t_r32 := (others => (others => '0'));
    attribute no_rw_check of rm_y0 : signal is true;
    attribute no_rw_check of rm_y1 : signal is true;
    attribute no_rw_check of rm_xl : signal is true;
    attribute no_rw_check of rm_xh : signal is true;
    attribute no_rw_check of rm_xt : signal is true;
    attribute no_rw_check of rm_sl : signal is true;
    signal rm_we : std_logic := '0';
    signal rm_wa, rm_ra : unsigned(6 downto 0) := (others => '0');
    signal rm_y0w, rm_y1w, rm_xlw, rm_xhw : std_logic_vector(15 downto 0) := (others => '0');
    signal rm_xtw, rm_slw : std_logic_vector(31 downto 0) := (others => '0');
    signal rm_y0_q, rm_y1_q, rm_xl_q, rm_xh_q : std_logic_vector(15 downto 0) := (others => '0');
    signal rm_y0_f, rm_y1_f : std_logic_vector(15 downto 0) := (others => '0');
    signal rm_xt_q, rm_sl_q, rm_xt_f, rm_sl_f : std_logic_vector(31 downto 0) := (others => '0');
    signal cxr : t_r32 := (others => (others => '0'));
    attribute no_rw_check of cxr : signal is true;
    -- (alr: written by the walk, read by the scan only after the walk's last write)
    signal cx_ra, cxw_a : unsigned(6 downto 0) := (others => '0');
    signal cxw_en : std_logic := '0';
    signal cxw_d, cx_q, cx_rd_f : std_logic_vector(31 downto 0) := (others => '0');
    type t_al is array (0 to 255) of std_logic_vector(7 downto 0);
    signal alr : t_al := (others => (others => '0'));
    attribute no_rw_check of alr : signal is true;
    signal al_we : std_logic := '0';
    signal al_wa, al_ra, al_cnt : unsigned(7 downto 0) := (others => '0');
    signal al_wd, al_rd : std_logic_vector(7 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- line-buffer banks: detail {depth class, line} and toggles {class 1, class 0}, 2048 x 2 each
    ---------------------------------------------------------------------------
    type t_lb is array (0 to 2047) of std_logic_vector(1 downto 0);
    signal ld0, ld1, lt0, lt1 : t_lb := (others => "00");
    attribute no_rw_check of ld0 : signal is true;
    attribute no_rw_check of ld1 : signal is true;
    attribute no_rw_check of lt0 : signal is true;
    attribute no_rw_check of lt1 : signal is true;
    signal ld0_we, ld1_we, lt0_we, lt1_we : std_logic := '0';
    signal ld0_wa, ld1_wa, lt0_wa, lt1_wa, lt0_ra, lt1_ra : unsigned(10 downto 0) := (others => '0');
    signal ld0_wd, ld1_wd, lt0_wd, lt1_wd : std_logic_vector(1 downto 0) := "00";
    signal ld0_q, ld1_q, lt0_q, lt1_q : std_logic_vector(1 downto 0) := "00";

    ---------------------------------------------------------------------------
    -- shell
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_ysr  : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal s_lcnt, s_hmax : unsigned(11 downto 0) := (others => '0');
    signal s_g2 : unsigned(12 downto 0) := to_unsigned(150 * 8, 13);
    signal s_g3 : unsigned(12 downto 0) := to_unsigned(800 * 8, 13);
    signal s_g4 : unsigned(12 downto 0) := to_unsigned(620 * 8, 13);
    signal s_g5 : unsigned(12 downto 0) := to_unsigned(340 * 8, 13);
    signal s_g6 : unsigned(12 downto 0) := to_unsigned(1023 * 8, 13);
    signal s_gp : unsigned(12 downto 0) := to_unsigned(300 * 8, 13);
    signal s_gm : unsigned(12 downto 0) := (others => '0');
    signal s_gd : signed(14 downto 0) := (others => '0');
    signal s_gr : unsigned(9 downto 0) := (others => '0');
    signal z_gp  : std_logic_vector(1 downto 0) := "00";
    signal z_gc  : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';
    signal s_mz  : unsigned(2 downto 0) := (others => '0');
    signal c_md  : unsigned(2 downto 0) := (others => '0');
    signal c_glass, c_depth, c_twin, c_blue, c_osc : std_logic := '0';
    signal c_xs  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal c_ys  : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal c_w   : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal c_wl  : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal c_hc  : unsigned(11 downto 0) := to_unsigned(960, 12);
    signal c_h2  : unsigned(11 downto 0) := to_unsigned(540, 12);
    signal c_ne  : unsigned(7 downto 0) := to_unsigned(32, 8);
    signal c_padx, c_pady : unsigned(2 downto 0) := "001";
    signal c_split, c_par : std_logic := '0';   -- SD interlaced: vertices in A fields (c_par 0), edges in B fields
    signal c_ph1, c_ph2 : unsigned(15 downto 0) := (others => '0');

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';

    -- camera / Osc
    signal s_ox  : signed(12 downto 0) := (others => '0');
    signal s_oy  : unsigned(19 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oax, s_oay : unsigned(11 downto 0) := (others => '0');
    signal s_or  : unsigned(11 downto 0) := (others => '0');
    signal s_lin : unsigned(7 downto 0) := (others => '0');
    type t_l4 is array (0 to 3) of unsigned(7 downto 0);
    signal s_l4  : t_l4 := (others => (others => '0'));
    signal s_box : unsigned(9 downto 0) := (others => '0');
    signal s_cl  : unsigned(12 downto 0) := (others => '0');
    type t_cd is array (0 to 3) of unsigned(7 downto 0);
    signal s_cd  : t_cd := (others => (others => '0'));

    ---------------------------------------------------------------------------
    -- geometry
    ---------------------------------------------------------------------------
    type t_u2a is array (0 to 15) of unsigned(1 downto 0);
    constant C_UIX : t_u2a := ("00", "01", "11", "10", "01", "00", "10", "11", "01", "00", "10", "11", "00", "01", "11", "10");
    constant C_VIX : t_u2a := ("10", "10", "11", "11", "00", "00", "01", "01", "01", "01", "00", "00", "11", "11", "10", "10");
    constant C_NEG : std_logic_vector(0 to 15) := "0111001000010100";
    signal q_st  : unsigned(7 downto 0) := to_unsigned(255, 8);
    signal q_k   : unsigned(7 downto 0) := (others => '0');
    signal q_ms  : unsigned(4 downto 0) := (others => '0');
    signal q_kick, q_r0 : std_logic := '0';
    signal q_clr : unsigned(11 downto 0) := (others => '0');   -- a sweep at power-up clears the banks
    signal q_vb  : unsigned(7 downto 0) := (others => '0');
    signal q_eb  : unsigned(8 downto 0) := (others => '0');
    signal q_nv  : unsigned(6 downto 0) := (others => '0');
    signal q_msc : unsigned(7 downto 0) := to_unsigned(128, 8);
    signal q_iax, q_iay : unsigned(15 downto 0) := (others => '0');
    signal q_idx : unsigned(7 downto 0) := (others => '0');
    signal q_fr  : unsigned(5 downto 0) := (others => '0');
    signal q_neg, q_top : std_logic := '0';
    signal q_s0  : unsigned(15 downto 0) := (others => '0');
    signal q_sv, q_su : signed(15 downto 0) := (others => '0');   -- the sin subroutine's result; the u factor
    signal q_col : unsigned(1 downto 0) := (others => '0');
    signal c_p4  : unsigned(15 downto 0) := (others => '0');
    signal q_sz  : unsigned(15 downto 0) := (others => '0');
    signal q_ky  : unsigned(16 downto 0) := (others => '0');
    signal c_kx, c_ky : signed(17 downto 0) := (others => '0');
    signal q_t1  : signed(17 downto 0) := (others => '0');
    signal q_rt  : signed(15 downto 0) := (others => '0');
    signal q_row : unsigned(1 downto 0) := (others => '0');
    signal q_cw  : signed(15 downto 0) := (others => '0');
    signal q_cwa : unsigned(3 downto 0) := (others => '0');
    signal q_vw  : std_logic_vector(31 downto 0) := (others => '0');
    signal q_ax, q_ay : signed(15 downto 0) := (others => '0');     -- X' >> 7, Y' >> 7
    signal q_ad, q_aw : signed(18 downto 0) := (others => '0');     -- D' >> 7, W' >> 7
    signal q_acc : signed(25 downto 0) := (others => '0');
    signal q_f   : unsigned(16 downto 0) := (others => '0');
    signal q_vx  : signed(15 downto 0) := (others => '0');
    signal q_dep : unsigned(5 downto 0) := (others => '0');
    signal q_mk  : std_logic_vector(1 downto 0) := "00";
    signal q_ea, q_eb2 : unsigned(5 downto 0) := (others => '0');
    signal q_xa, q_ya, q_xb, q_yb, q_mnx, q_mxx : signed(15 downto 0) := (others => '0');
    signal q_dA, q_dB : unsigned(5 downto 0) := (others => '0');
    signal q_dc, q_flat : std_logic := '0';
    signal q_ymn, q_ymx, q_xlo, q_xhi : signed(12 downto 0) := (others => '0');
    signal q_dx  : signed(16 downto 0) := (others => '0');
    signal q_dy  : unsigned(16 downto 0) := (others => '0');
    signal q_adx : unsigned(15 downto 0) := (others => '0');
    signal q_frac : unsigned(3 downto 0) := (others => '0');
    signal q_sl, q_xte : signed(31 downto 0) := (others => '0');
    signal q_xt4 : signed(37 downto 0) := (others => '0');
    signal q_tb  : std_logic_vector(15 downto 0) := (others => '0');
    signal q_j   : unsigned(3 downto 0) := (others => '0');
    signal q_dd  : unsigned(10 downto 0) := (others => '0');
    signal q_ytp : signed(13 downto 0) := (others => '0');
    -- multiplier / divider
    signal mu_go, mu_busy : std_logic := '0';
    signal mu_a  : signed(15 downto 0) := (others => '0');
    signal mu_b  : signed(17 downto 0) := (others => '0');
    signal mu_b2 : signed(18 downto 0) := (others => '0');
    signal mu_nd, mu_c : unsigned(2 downto 0) := (others => '0');
    signal mu_ar : unsigned(15 downto 0) := (others => '0');
    signal mu_p  : signed(35 downto 0) := (others => '0');
    signal mu_pp : signed(23 downto 0) := (others => '0');
    signal dv_go, dv_busy : std_logic := '0';
    signal dv_r0, dv_d, dv_dd : unsigned(19 downto 0) := (others => '0');
    signal dv_r  : unsigned(19 downto 0) := (others => '0');
    signal dv_nl, dv_n : unsigned(31 downto 0) := (others => '0');
    signal dv_nb, dv_c : unsigned(4 downto 0) := (others => '0');
    signal dv_q  : unsigned(30 downto 0) := (others => '0');
    -- ROMs and the geometry RAMs
    signal r_sn_a : unsigned(7 downto 0) := (others => '0');
    signal r_sn_q, r_sn_f : std_logic_vector(15 downto 0) := (others => '0');
    signal r_vx_a : unsigned(7 downto 0) := (others => '0');
    signal r_vx_q : std_logic_vector(31 downto 0) := (others => '0');
    signal r_ed_a : unsigned(8 downto 0) := (others => '0');
    signal r_ed_q, r_ed_f : std_logic_vector(15 downto 0) := (others => '0');
    type t_cf is array (0 to 255) of std_logic_vector(15 downto 0);
    signal cfr : t_cf := (others => (others => '0'));
    attribute no_rw_check of cfr : signal is true;
    signal cf_we : std_logic := '0';
    signal cf_ra : unsigned(3 downto 0) := (others => '0');
    signal cf_q  : std_logic_vector(15 downto 0) := (others => '0');
    type t_vr is array (0 to 255) of std_logic_vector(31 downto 0);
    signal vrr : t_vr := (others => (others => '0'));
    attribute no_rw_check of vrr : signal is true;
    signal vr_we : std_logic := '0';
    signal vr_wa, vr_ra : unsigned(6 downto 0) := (others => '0');
    signal vr_wd, vr_q : std_logic_vector(31 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- raster
    ---------------------------------------------------------------------------
    type t_rst is (R_IDLE, R_WALK, R_SCAN, R_SCAN2, R_PRE1, R_PRE1B, R_PRE2, R_PRE3, R_PRE4, R_PRE5, R_STAMP);
    signal rr_st   : t_rst := R_IDLE;
    signal rr_pend : std_logic := '0';
    signal rr_c    : unsigned(7 downto 0) := (others => '0');
    signal rr_yt   : signed(12 downto 0) := (others => '0');
    signal rr_ytp, rr_ytm : signed(12 downto 0) := (others => '0');   -- this row + / - pady
    signal rr_first : std_logic := '0';                                -- this row is the screen's top row
    signal rr_bank : std_logic := '0';
    signal w0_v, w1_v, w2_v : std_logic := '0';
    signal w0_i, w1_i, w2_i : unsigned(6 downto 0) := (others => '0');
    signal p_neg, p_big, p_dep, p_cross, p_fr : std_logic := '0';
    signal p_mk  : std_logic_vector(1 downto 0) := "00";
    signal p_as  : unsigned(9 downto 0) := (others => '0');
    signal p_ext : unsigned(11 downto 0) := (others => '0');
    signal p_cx, p_xt, p_base, p_end, p_lo1, p_hi1 : signed(15 downto 0) := (others => '0');
    signal p_x, p_hi : unsigned(10 downto 0) := (others => '0');
    signal p_emp : std_logic := '0';
    signal rs_we : std_logic := '0';
    signal rs_wa : unsigned(10 downto 0) := (others => '0');
    signal rs_wd : std_logic_vector(1 downto 0) := "00";
    -- toggle read-modify-write (raster bank): read at go, XOR and write two clocks later
    signal tq_go, tq_g1, tq_g2, tq_we : std_logic := '0';
    signal tq_a, tq_a1, tq_a2, tq_wa : unsigned(10 downto 0) := (others => '0');
    signal tq_mk, tq_m1, tq_m2 : std_logic_vector(1 downto 0) := "00";
    signal tq_wd : std_logic_vector(1 downto 0) := "00";
    signal tq_bk : std_logic := '0';

    ---------------------------------------------------------------------------
    -- display
    ---------------------------------------------------------------------------
    signal d_bank : std_logic := '0';
    signal d2_x, d3_ra, d4_ra, d2_c, d3_c : unsigned(11 downto 0) := (others => '0');
    signal d_clr_we : std_logic := '0';
    signal d5_det, d5_tg, d6_det, d6_st, d_par : std_logic_vector(1 downto 0) := "00";
    signal d6_cam : unsigned(7 downto 0) := (others => '0');
    signal d6_gy, d6_gu, d6_gv : signed(11 downto 0) := (others => '0');
    signal y7, u7, v7, y8a, u8a, v8a, y8b, u8b, v8b : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal f8y, f8u, f8v : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal o_y : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal o_u, o_v : unsigned(9 downto 0) := to_unsigned(512, 10);

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift := (others => '1');
    signal s_vsync_sr : t_bit_shift := (others => '1');
    signal s_field_sr : t_bit_shift := (others => '1');
    signal s_gav_sr   : t_bit_shift := (others => '0');   -- s_gav_sr(k) = generated avid of the stage-(k+2) pixel

begin

    ---------------------------------------------------------------------------
    -- Memories (registered reads, fabric copies, one write statement each)
    ---------------------------------------------------------------------------
    p_rm : process(clk)
    begin
        if rising_edge(clk) then
            if rm_we = '1' then
                rm_y0(to_integer(rm_wa)) <= rm_y0w; rm_y1(to_integer(rm_wa)) <= rm_y1w;
                rm_xl(to_integer(rm_wa)) <= rm_xlw; rm_xh(to_integer(rm_wa)) <= rm_xhw;
                rm_xt(to_integer(rm_wa)) <= rm_xtw; rm_sl(to_integer(rm_wa)) <= rm_slw;
            end if;
            rm_y0_q <= rm_y0(to_integer(rm_ra)); rm_y1_q <= rm_y1(to_integer(rm_ra));
            rm_xl_q <= rm_xl(to_integer(rm_ra)); rm_xh_q <= rm_xh(to_integer(rm_ra));
            rm_xt_q <= rm_xt(to_integer(rm_ra)); rm_sl_q <= rm_sl(to_integer(rm_ra));
            rm_y0_f <= rm_y0_q; rm_y1_f <= rm_y1_q;
            rm_xt_f <= rm_xt_q; rm_sl_f <= rm_sl_q;
        end if;
    end process p_rm;
    p_gm : process(clk)
    begin
        if rising_edge(clk) then
            r_sn_q <= C_TS_SIN(to_integer(r_sn_a));   r_sn_f <= r_sn_q;
            r_vx_q <= C_TS_VROM(to_integer(r_vx_a));
            r_ed_q <= C_TS_EROM(to_integer(r_ed_a));  r_ed_f <= r_ed_q;
            if cf_we = '1' then cfr(to_integer(q_cwa)) <= std_logic_vector(q_cw); end if;
            cf_q <= cfr(to_integer(cf_ra));
            if vr_we = '1' then vrr(to_integer(vr_wa)) <= vr_wd; end if;
            vr_q <= vrr(to_integer(vr_ra));
        end if;
    end process p_gm;
    p_cxm : process(clk)
    begin
        if rising_edge(clk) then
            if cxw_en = '1' then cxr(to_integer(cxw_a)) <= cxw_d; end if;
            cx_q <= cxr(to_integer(cx_ra)); cx_rd_f <= cx_q;
        end if;
    end process p_cxm;
    p_al : process(clk)
    begin
        if rising_edge(clk) then
            if al_we = '1' then alr(to_integer(al_wa)) <= al_wd; end if;
            al_rd <= alr(to_integer(al_ra));
        end if;
    end process p_al;
    p_ld0 : process(clk) begin if rising_edge(clk) then
        if ld0_we = '1' then ld0(to_integer(ld0_wa)) <= ld0_wd; end if; ld0_q <= ld0(to_integer(d3_ra(10 downto 0))); end if; end process;
    p_ld1 : process(clk) begin if rising_edge(clk) then
        if ld1_we = '1' then ld1(to_integer(ld1_wa)) <= ld1_wd; end if; ld1_q <= ld1(to_integer(d3_ra(10 downto 0))); end if; end process;
    p_lt0 : process(clk) begin if rising_edge(clk) then
        if lt0_we = '1' then lt0(to_integer(lt0_wa)) <= lt0_wd; end if; lt0_q <= lt0(to_integer(lt0_ra)); end if; end process;
    p_lt1 : process(clk) begin if rising_edge(clk) then
        if lt1_we = '1' then lt1(to_integer(lt1_wa)) <= lt1_wd; end if; lt1_q <= lt1(to_integer(lt1_ra)); end if; end process;

    -- port muxes: the zone sweeps everything to zero; the raster's writes / toggle reads go to its own bank
    -- (never the bank the display is reading); otherwise the display reads and clears behind the beam
    ld0_we <= '1' when q_clr(11) = '0' else '1' when rs_we = '1' and rr_bank = '0' else d_clr_we and not d_bank;
    ld1_we <= '1' when q_clr(11) = '0' else '1' when rs_we = '1' and rr_bank = '1' else d_clr_we and d_bank;
    ld0_wa <= q_clr(10 downto 0) when q_clr(11) = '0' else rs_wa when rs_we = '1' and rr_bank = '0' else d4_ra(10 downto 0);
    ld1_wa <= q_clr(10 downto 0) when q_clr(11) = '0' else rs_wa when rs_we = '1' and rr_bank = '1' else d4_ra(10 downto 0);
    ld0_wd <= rs_wd when q_clr(11) = '1' and rs_we = '1' and rr_bank = '0' else "00";
    ld1_wd <= rs_wd when q_clr(11) = '1' and rs_we = '1' and rr_bank = '1' else "00";
    lt0_we <= '1' when q_clr(11) = '0' else '1' when tq_we = '1' and tq_bk = '0' else d_clr_we and not d_bank;
    lt1_we <= '1' when q_clr(11) = '0' else '1' when tq_we = '1' and tq_bk = '1' else d_clr_we and d_bank;
    lt0_wa <= q_clr(10 downto 0) when q_clr(11) = '0' else tq_wa when tq_we = '1' and tq_bk = '0' else d4_ra(10 downto 0);
    lt1_wa <= q_clr(10 downto 0) when q_clr(11) = '0' else tq_wa when tq_we = '1' and tq_bk = '1' else d4_ra(10 downto 0);
    lt0_wd <= tq_wd when q_clr(11) = '1' and tq_we = '1' and tq_bk = '0' else "00";
    lt1_wd <= tq_wd when q_clr(11) = '1' and tq_we = '1' and tq_bk = '1' else "00";
    lt0_ra <= tq_a when tq_go = '1' and rr_bank = '0' else d3_ra(10 downto 0);
    lt1_ra <= tq_a when tq_go = '1' and rr_bank = '1' else d3_ra(10 downto 0);

    -- toggle read-modify-write: tq_go issues the read (this clock), the data is in ltX_q next clock, the XOR
    -- write follows (the next toggle is at least seven clocks later)
    p_tq : process(clk)
        variable v_q : std_logic_vector(1 downto 0);
    begin
        if rising_edge(clk) then
            tq_g1 <= tq_go; tq_a1 <= tq_a; tq_m1 <= tq_mk;
            tq_we <= '0';
            if tq_go = '1' then tq_bk <= rr_bank; end if;
            if tq_g1 = '1' then
                if tq_bk = '0' then v_q := lt0_q; else v_q := lt1_q; end if;
                tq_we <= '1'; tq_wa <= tq_a1; tq_wd <= v_q xor tq_m1;
            end if;
        end if;
    end process p_tq;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, glide, per-field latches
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_k : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_xsr <= f_vstep_x(s_tid);
            s_ysr <= f_vstep_y(s_tid);
            if data_in.avid = '1' then
                s_idle <= (others => '0');
            elsif s_idle /= 1023 then
                s_idle <= s_idle + 1;
            end if;
            if s_idle = 1023 then s_zone <= '1'; else s_zone <= '0'; end if;
            s_zone_d <= s_zone;
            s_zgo <= s_zone and not s_zone_d;
            -- width (max avid pixels per line) and height (lines with avid) of the field
            s_avq <= data_in.avid;
            if data_in.avid = '1' then
                s_hcnt <= s_hcnt + 1;
            elsif s_avq = '1' then
                if s_hcnt > s_wmax then s_wmax <= s_hcnt; end if;
                s_hcnt <= (others => '0');
                s_lcnt <= s_lcnt + 1;
            end if;
            -- K1 Mode: eight zones; a new zone latches only 8 counts inside it, except at the two ends
            v_k := unsigned(registers_in(0));
            if (v_k(6 downto 3) /= "0000" or v_k(9 downto 7) = "000") and
               (v_k(6 downto 3) /= "1111" or v_k(9 downto 7) = "111") then
                s_mz <= v_k(9 downto 7);
            end if;
            if s_zgo = '1' then
                s_w <= s_wmax; s_wmax <= (others => '0');
                s_hmax <= s_lcnt; s_lcnt <= (others => '0');
                -- SD interlaced (NTSC / PAL): the geometry is split over two fields (vertices, then edges), so
                -- the solid latches when an A field begins and the edge count and pads when its B field begins
                c_par   <= not c_par;
                if s_tid = "0000" or s_tid = "1000" then c_split <= '1'; else c_split <= '0'; end if;
                if c_split = '0' or c_par = '1' then c_md <= s_mz; end if;
                c_glass <= registers_in(6)(0);
                c_depth <= registers_in(6)(1);
                c_twin  <= registers_in(6)(2);
                c_blue  <= registers_in(6)(3);
                c_osc   <= registers_in(6)(4);
                c_xs    <= s_xsr;
                c_ys    <= s_ysr;
                c_w     <= s_wmax;
                c_hc    <= '0' & s_wmax(11 downto 1);
                c_h2    <= '0' & s_lcnt(11 downto 1);
                if registers_in(6)(2) = '1' then c_wl <= '0' & s_wmax(11 downto 1); else c_wl <= s_wmax; end if;
                if c_split = '0' then c_ne <= to_unsigned(C_TS_NE(to_integer(s_mz)), 8);
                elsif c_par = '0' then c_ne <= to_unsigned(C_TS_NE(to_integer(c_md)), 8); end if;
                c_ph1 <= c_ph1 + 18;
                c_ph2 <= c_ph2 + 11;
                -- K5 Line: half-width 1 .. 4 px at 1080 (stroke 3 .. 9 px), per axis scaled to the mode
                if c_split = '0' or c_par = '0' then
                    case to_integer(s_xsr) is
                        when 2 => c_padx <= "001" + resize(s_g5(12 downto 11), 3);
                        when 3 => c_padx <= "001" + resize(s_g5(12 downto 12), 3);
                        when others => c_padx <= "001";
                    end case;
                    if s_ysr = 256 then c_pady <= "001" + resize(s_g5(12 downto 11), 3);
                    elsif s_ysr = 384 then c_pady <= "001" + resize(s_g5(12 downto 12), 3);
                    else c_pady <= "000"; end if;
                end if;
            end if;
            g_wm1 <= s_w - 1;
            -- shared glide (1/8 of the gap per field, +-2 deadband): four clocks per channel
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
                        if s_gd > 16 or s_gd < -16 then s_gd <= shift_right(s_gd, 3);
                        else s_gd <= (others => '0'); end if;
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
            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            s_field_sr(0) <= data_in.field_n; s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_field_sr(i) <= s_field_sr(i - 1); s_gav_sr(i) <= s_gav_sr(i - 1);
            end loop;
        end if;
    end process p_ctrl;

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
            if g_hsr = '1' then g_ph <= '0'; g_arm <= '1'; else g_ph <= not g_ph; end if;
            g_rsr <= g_rsr(1 downto 0) & '0';
            if g_avr = '1' and g_arm = '1' then
                g_arm <= '0'; g_rsr(0) <= '1'; g_sel <= g_ph xor g_par;
                if g_ph = '1' then
                    if g_pc /= 15 then g_pc <= g_pc + 1; end if;
                else
                    if g_pc /= 0 then g_pc <= g_pc - 1; end if;
                end if;
            end if;
            if g_pc = 15 then g_par <= '1'; elsif g_pc = 0 then g_par <= '0'; end if;
            if g_start = '1' then
                g_avid <= '1'; g_cnt <= (others => '0');
            elsif g_avid = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = g_wm1 or g_hsr = '1' then g_avid <= '0'; end if;
            end if;
        end if;
    end process p_gavid;
    g_start <= '1' when (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') else '0';

    ---------------------------------------------------------------------------
    -- Camera: (Y >> 2) - 16 (or the Osc rings), a 4-pixel box, x K6 -> 0 .. 255, delayed to the compose stage
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_ax, v_ay, v_mx, v_mn : unsigned(11 downto 0);
        variable v_ph : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            if data_in.avid = '1' then
                s_ox <= s_ox + signed(resize(c_xs, 13));
            elsif s_avq = '1' then          -- one pixel ahead: the ring distance is pipelined over two stages
                if c_xs = 4 then s_ox <= to_signed(-1440, 13) + signed(resize(c_xs, 13));
                else s_ox <= to_signed(-1920, 13) + signed(resize(c_xs, 13)); end if;
                s_oy <= s_oy + resize(c_ys, 20);
            end if;
            if s_zone = '1' then s_oy <= (others => '0'); end if;
            if s_zgo = '1' then s_ot <= s_ot + 2; end if;
            if s_ox(12) = '1' then v_ax := resize(unsigned(-s_ox(12 downto 1)), 12); else v_ax := resize(unsigned(s_ox(12 downto 1)), 12); end if;
            if s_oy(19 downto 8) >= 540 then v_ay := s_oy(19 downto 8) - 540; else v_ay := 540 - s_oy(19 downto 8); end if;
            s_oax <= v_ax; s_oay <= v_ay;   -- stage A: |x|, |y|; stage B: the octagonal distance
            if s_oax > s_oay then v_mx := s_oax; v_mn := s_oay; else v_mx := s_oay; v_mn := s_oax; end if;
            s_or <= v_mx + shift_right(v_mn, 1) - shift_right(v_mn, 3);
            v_ph := s_or(7 downto 0) - s_ot;
            if c_osc = '1' then
                if v_ph(7) = '1' then s_lin <= (not v_ph(6 downto 0)) & '0'; else s_lin <= v_ph(6 downto 0) & '0'; end if;
            else
                v_l := unsigned(data_in.y(9 downto 2));
                if v_l > 16 then s_lin <= v_l - 16; else s_lin <= (others => '0'); end if;
            end if;
            s_l4(0) <= s_lin; s_l4(1) <= s_l4(0); s_l4(2) <= s_l4(1); s_l4(3) <= s_l4(2);
            s_box <= resize(s_l4(0), 10) + resize(s_l4(1), 10) + resize(s_l4(2), 10) + resize(s_l4(3), 10);
            s_cl <= s_box(9 downto 2) * s_g6(12 downto 8);
            s_cd(0) <= s_cl(12 downto 5); s_cd(1) <= s_cd(0); s_cd(2) <= s_cd(1); s_cd(3) <= s_cd(2);
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- Multiplier (digit-serial, MSB first, 4 bits a clock): p = a x b, a = 16-bit signed (nd digits of |a| used,
    -- nd = 2 for an 8-bit a), b = 18-bit signed.  Loads on mu_go; mu_p is final when mu_busy falls.
    ---------------------------------------------------------------------------
    p_mu : process(clk)
        variable v_a : unsigned(15 downto 0);
    begin
        if rising_edge(clk) then
            if mu_go = '1' then
                if mu_a(15) = '1' then v_a := unsigned(-mu_a); mu_b2 <= -resize(mu_b, 19);
                else v_a := unsigned(mu_a); mu_b2 <= resize(mu_b, 19); end if;
                if mu_nd = 2 then mu_ar <= v_a(7 downto 0) & x"00"; else mu_ar <= v_a; end if;
                mu_c <= mu_nd + 1; mu_p <= (others => '0'); mu_pp <= (others => '0');
            elsif mu_c /= 0 then               -- the digit's partial product is registered, accumulated a clock later
                mu_pp <= resize(mu_b2 * signed('0' & mu_ar(15 downto 12)), 24);
                mu_p <= shift_left(mu_p, 4) + resize(mu_pp, 36);
                mu_ar <= mu_ar(11 downto 0) & "0000";
                mu_c <= mu_c - 1;
            end if;
        end if;
    end process p_mu;
    mu_busy <= '1' when mu_go = '1' or mu_c /= 0 else '0';

    ---------------------------------------------------------------------------
    -- Divider (unsigned restoring, one quotient bit a clock): q = (R0 . NL) / D for nb bits; R0 < D.
    ---------------------------------------------------------------------------
    p_dv : process(clk)
        variable v_r : unsigned(20 downto 0);
        variable v_s : unsigned(20 downto 0);
    begin
        if rising_edge(clk) then
            if dv_go = '1' then
                dv_r <= dv_r0; dv_n <= dv_nl; dv_dd <= dv_d; dv_q <= (others => '0'); dv_c <= dv_nb;
            elsif dv_c /= 0 then
                v_r := dv_r(19 downto 0) & dv_n(31);
                v_s := v_r - ('0' & dv_dd);
                if v_r >= ('0' & dv_dd) then dv_r <= v_s(19 downto 0); dv_q <= dv_q(29 downto 0) & '1';
                else dv_r <= v_r(19 downto 0); dv_q <= dv_q(29 downto 0) & '0'; end if;
                dv_n <= dv_n(30 downto 0) & '0';
                dv_c <= dv_c - 1;
            end if;
        end if;
    end process p_dv;
    dv_busy <= '1' when dv_go = '1' or dv_c /= 0 else '0';

    ---------------------------------------------------------------------------
    -- Geometry (vblank zone): setup -> the 4 x 4 matrix folded into 16 coefficients (block RAM) -> vertices (16
    -- multiply-accumulates, F = 2^28 / D, X = X' F, Y = -Y' F) -> edge records (slope by division, the first-row
    -- x and the cap back-up by shift-adds) -> the row-0 kick.  One small operation per state; waits on busy.
    ---------------------------------------------------------------------------
    p_geo : process(clk)
        variable v_t, v_t2 : unsigned(15 downto 0);
        variable v_x  : signed(15 downto 0);
        variable v_s  : signed(35 downto 0);

        variable v_ui, v_vi : unsigned(1 downto 0);
        variable v_d  : signed(16 downto 0);
        variable v_y  : signed(12 downto 0);
        variable v_m  : unsigned(3 downto 0);
        variable v_acc : signed(25 downto 0);
        variable v_a38 : signed(37 downto 0);
        variable v_s20 : signed(19 downto 0);
        variable v_dd  : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            mu_go <= '0'; dv_go <= '0'; rm_we <= '0'; vr_we <= '0'; cf_we <= '0'; q_kick <= '0';
            -- the multiplier reads its operands only with mu_go, which every issuing state sets with both: no hold
            mu_a <= (others => '0'); mu_b <= (others => '0');
            if s_zgo = '1' then
                q_st <= (others => '0'); q_k <= (others => '0'); q_r0 <= '1'; q_clr <= (others => '0');
                case to_integer(c_xs) is
                    when 4 => q_iax <= to_unsigned(16384, 16);
                    when 3 => q_iax <= to_unsigned(21845, 16);
                    when others => q_iax <= to_unsigned(32768, 16);
                end case;
                case to_integer(c_ys) is
                    when 1138 => q_iay <= to_unsigned(58, 16);
                    when 576  => q_iay <= to_unsigned(114, 16);
                    when 960  => q_iay <= to_unsigned(68, 16);
                    when 480  => q_iay <= to_unsigned(137, 16);
                    when 384  => q_iay <= to_unsigned(171, 16);
                    when 512  => q_iay <= to_unsigned(128, 16);
                    when others => q_iay <= to_unsigned(256, 16);
                end case;
            else
                if q_clr(11) = '0' then q_clr <= q_clr + 1; end if;
                case to_integer(q_st) is
                    -- field entry: the solid's table bases; a B field (SD split) does the edges only
                    when 0 =>
                        q_vb <= to_unsigned(C_TS_VBASE(to_integer(c_md)), 8);
                        q_eb <= to_unsigned(C_TS_EBASE(to_integer(c_md)), 9);
                        q_nv <= to_unsigned(C_TS_NV(to_integer(c_md)), 7);
                        q_msc <= to_unsigned(C_TS_MSCALE(to_integer(c_md)), 8);
                        q_ytp <= to_signed(0, 14) - signed(resize(c_h2, 14)) + signed(resize(c_pady, 14));   -- top row + pady
                        if c_split = '1' and c_par = '1' then q_st <= to_unsigned(40, 8);
                        else q_st <= to_unsigned(8, 8); end if;
                    -- sin / cos subroutine (called by the matrix with phase index q_k, returns q_sv to state 19):
                    -- phase = base(k) + offset(k), S[i] + ((S[i+1] - S[i]) fr >> 6), Q.14
                    when 1 =>
                        case to_integer(q_k(2 downto 1)) is
                            when 0 => v_t := c_ph1;
                            when 1 => v_t := c_ph2;
                            when 2 => v_t := s_g2 & "000";
                            when others => v_t := s_gp & "000";
                        end case;
                        case to_integer(q_k) is
                            when 0 => v_t2 := to_unsigned(9360, 16);
                            when 1 => v_t2 := to_unsigned(9360 + 16384, 16);
                            when 2 => v_t2 := to_unsigned(5720, 16);
                            when 3 => v_t2 := to_unsigned(5720 + 16384, 16);
                            when 4 => v_t2 := to_unsigned(0, 16);
                            when 5 => v_t2 := to_unsigned(16384, 16);
                            when 6 => v_t2 := to_unsigned(65536 - 8192, 16);
                            when others => v_t2 := to_unsigned(8192, 16);
                        end case;
                        v_t := v_t + v_t2;
                        if v_t(14) = '1' then v_t(13 downto 0) := not v_t(13 downto 0); end if;
                        q_idx <= v_t(13 downto 6); q_fr <= v_t(5 downto 0); q_neg <= v_t(15);
                        if v_t(13 downto 6) = 255 then q_top <= '1'; else q_top <= '0'; end if;
                        q_st <= q_st + 1;
                    when 2 => r_sn_a <= q_idx; q_st <= q_st + 1;
                    when 3 => r_sn_a <= q_idx + 1; q_st <= q_st + 1;
                    when 4 => q_st <= q_st + 1;
                    when 5 => q_s0 <= unsigned(r_sn_f); q_st <= q_st + 1;
                    when 6 =>
                        if q_top = '1' then v_t := to_unsigned(32767, 16); else v_t := unsigned(r_sn_f); end if;
                        mu_a <= signed(resize(q_fr, 16)); mu_b <= signed(resize(v_t - q_s0, 18)); mu_nd <= to_unsigned(2, 3); mu_go <= '1';
                        q_st <= q_st + 1;
                    when 7 =>
                        if mu_busy = '0' then
                            v_t := q_s0 + unsigned(mu_p(21 downto 6));
                            v_x := signed('0' & v_t(15 downto 1));
                            if q_neg = '1' then v_x := -v_x; end if;
                            q_sv <= v_x; q_st <= to_unsigned(19, 8);
                        end if;
                    -- p4 = g3 x 4915 >> 10 ; size32 = 5440 + (u4^2 >> 13) x 33760 >> 13 ; comp = 2^30 / (65536 + p4 / 2)
                    when 8 => mu_a <= signed(resize(s_g3, 16)); mu_b <= to_signed(4915, 18); mu_nd <= "100"; mu_go <= '1'; q_st <= q_st + 1;
                    when 9 => if mu_busy = '0' then
                                  c_p4 <= unsigned(mu_p(25 downto 10));
                                  mu_a <= signed(resize(s_g4, 16)); mu_b <= signed(resize(s_g4, 18)); mu_go <= '1'; q_st <= q_st + 1;
                              end if;
                    when 10 => if mu_busy = '0' then
                                   mu_a <= signed(resize(unsigned(mu_p(25 downto 13)), 16)); mu_b <= to_signed(33760, 18); mu_go <= '1';
                                   dv_r0 <= to_unsigned(4096, 20); dv_nl <= (others => '0'); dv_nb <= to_unsigned(18, 5);
                                   dv_d <= to_unsigned(65536, 20) + resize(c_p4(15 downto 1), 20); dv_go <= '1';
                                   q_st <= q_st + 1;
                               end if;
                    when 11 => if mu_busy = '0' and dv_busy = '0' then
                                   q_sz <= to_unsigned(5440, 16) + resize(unsigned(mu_p(28 downto 13)), 16);
                                   q_st <= q_st + 1;
                               end if;
                    when 12 => mu_a <= signed(resize(dv_q(14 downto 0), 16)); mu_b <= signed(resize(q_sz, 18)); mu_go <= '1'; q_st <= q_st + 1;
                    when 13 => if mu_busy = '0' then                                              -- ky (Q.4) x mscale >> 7
                                   mu_a <= signed(resize(q_msc, 16)); mu_b <= signed(resize(unsigned(mu_p(31 downto 15)), 18)); mu_go <= '1'; q_st <= to_unsigned(15, 8);
                               end if;
                    when 15 => if mu_busy = '0' then                                              -- kx_d = ky iax >> 15
                                   q_ky <= unsigned(mu_p(23 downto 7));
                                   -- (iax reaches 32768 at 1080: it rides in the 18-bit b operand; ky < 2^15 in a)
                                   mu_a <= signed(mu_p(22 downto 7)); mu_b <= signed(resize(q_iax, 18)); mu_go <= '1'; q_st <= q_st + 1;
                               end if;
                    when 16 => if mu_busy = '0' then                                              -- ky_d = ky iay >> 8
                                   c_kx <= signed(resize(unsigned(mu_p(31 downto 15)), 18));
                                   mu_a <= signed(resize(q_iay, 16)); mu_b <= signed(resize(q_ky, 18)); mu_go <= '1'; q_st <= q_st + 1;
                               end if;
                    when 17 => if mu_busy = '0' then
                                   c_ky <= signed(resize(unsigned(mu_p(24 downto 8)), 18));
                                   q_col <= (others => '0'); q_ms <= (others => '0'); q_row <= (others => '0'); q_st <= to_unsigned(19, 8);
                               end if;
                    -- matrix: for column j = q_k and row = q_row: r = +-(u_i v_j) >> 14 (step 0 issue, 1 store), then (2) r x
                    -- kx / ky / 7864 / p4, (3) store: RX = kx r0 >> 14, RY = ky r1 >> 14, RD = (7864 r2 >> 16) + (p4 r3 >> 16),
                    -- RW = r3 -> coefficient RAM [4 j + row]
                    when 19 =>
                        if mu_busy = '0' then
                            q_ms <= q_ms + 1;
                            v_ui := C_UIX(to_integer(q_row & q_col));
                            v_vi := C_VIX(to_integer(q_row & q_col));
                            case to_integer(q_ms(2 downto 0)) is
                                when 0 =>                                  -- u_i = (c1, s1, c2, s2)(ui): phase k = ui xor 1
                                    q_k <= (others => '0'); q_k(1) <= v_ui(1); q_k(0) <= not v_ui(0); q_st <= to_unsigned(1, 8);
                                when 1 =>                                  -- v_j = (c3, s3, c4, s4)(vi): k = 4 + (vi xor 1)
                                    q_su <= q_sv; q_k <= (others => '0'); q_k(2) <= '1'; q_k(1) <= v_vi(1); q_k(0) <= not v_vi(0);
                                    q_st <= to_unsigned(1, 8);
                                when 2 =>
                                    mu_a <= q_su; mu_b <= resize(q_sv, 18); mu_nd <= "100"; mu_go <= '1';
                                when 3 =>
                                    v_x := mu_p(29 downto 14);             -- |u v| >> 14 <= 16384
                                    if C_NEG(to_integer(q_row & q_col)) = '1' then v_x := -v_x; end if;
                                    q_rt <= v_x;
                                when 4 =>
                                    mu_a <= q_rt; mu_go <= '1';
                                    case to_integer(q_row) is
                                        when 0 => mu_b <= c_kx;
                                        when 1 => mu_b <= c_ky;
                                        when 2 => mu_b <= to_signed(7864, 18);
                                        when others => mu_b <= signed(resize(c_p4, 18));
                                                       q_cw <= q_rt; q_cwa <= q_col & "11"; cf_we <= '1';
                                    end case;
                                when others =>
                                    case to_integer(q_row) is
                                        when 0 => q_cw <= resize(shift_right(mu_p, 14), 16); q_cwa <= q_col & "00"; cf_we <= '1';
                                        when 1 => q_cw <= resize(shift_right(mu_p, 14), 16); q_cwa <= q_col & "01"; cf_we <= '1';
                                        when 2 => q_t1 <= resize(shift_right(mu_p, 16), 18);
                                        when others => q_cw <= resize(q_t1 + resize(shift_right(mu_p, 16), 18), 16); q_cwa <= q_col & "10"; cf_we <= '1';
                                    end case;
                                    q_ms <= (others => '0'); q_row <= q_row + 1;
                                    if q_row = 3 then
                                        if q_col = 3 then q_k <= (others => '0'); q_st <= to_unsigned(24, 8);
                                        else q_col <= q_col + 1; end if;
                                    end if;
                            end case;
                        end if;
                    -- vertices: coordinates, 16 MACs (a = the byte, b = the coefficient), F = 2^28 / D, X, Y, depth
                    when 24 => r_vx_a <= q_vb + resize(q_k, 8); q_ms <= (others => '0'); cf_ra <= (others => '0'); q_st <= q_st + 1;
                    when 25 | 26 => q_st <= q_st + 1;
                    when 27 => q_vw <= r_vx_q; q_st <= q_st + 1;
                    -- MAC m = q_ms = 4 row + j (coefficient [4 j + row] is in cf_q; m + 1 is being read): one accumulator,
                    -- each row's sum stored (>> 7) when its fourth product arrives
                    when 28 =>
                        if mu_busy = '0' then
                            if q_ms /= 0 then
                                v_m := q_ms(3 downto 0) - 1;
                                if v_m(1 downto 0) = "00" then v_acc := resize(mu_p, 26); else v_acc := q_acc + resize(mu_p, 26); end if;
                                q_acc <= v_acc;
                                if v_m(1 downto 0) = "11" then
                                    case to_integer(v_m(3 downto 2)) is
                                        when 0 => q_ax <= v_acc(22 downto 7); when 1 => q_ay <= v_acc(22 downto 7);
                                        when 2 => q_ad <= v_acc(25 downto 7); when others => q_aw <= v_acc(25 downto 7);
                                    end case;
                                end if;
                            end if;
                            if q_ms = 16 then
                                q_st <= to_unsigned(31, 8);
                            else
                                case to_integer(q_ms(1 downto 0)) is
                                    when 0 => mu_a <= resize(signed(q_vw(31 downto 24)), 16);
                                    when 1 => mu_a <= resize(signed(q_vw(23 downto 16)), 16);
                                    when 2 => mu_a <= resize(signed(q_vw(15 downto 8)), 16);
                                    when others => mu_a <= resize(signed(q_vw(7 downto 0)), 16);
                                end case;
                                mu_b <= resize(signed(cf_q), 18); mu_nd <= "010"; mu_go <= '1';
                                q_ms <= q_ms + 1;
                                v_m := q_ms(3 downto 0) + 1; cf_ra <= v_m(1 downto 0) & v_m(3 downto 2);
                            end if;
                        end if;
                    when 31 =>                                         -- D, F
                        v_s20 := to_signed(16384, 20) - resize(q_ad, 20);
                        if v_s20 < 4097 then v_s20 := to_signed(4097, 20); end if;
                        dv_r0 <= to_unsigned(4096, 20); dv_nl <= (others => '0'); dv_nb <= to_unsigned(16, 5);
                        dv_d <= resize(unsigned(v_s20(17 downto 0)), 20); dv_go <= '1';
                        v_s20 := resize(q_aw, 20) + 16384;
                        if v_s20 < 0 then q_dep <= (others => '0'); elsif v_s20(19 downto 9) > 63 then q_dep <= (others => '1');
                        else q_dep <= unsigned(v_s20(14 downto 9)); end if;
                        q_st <= q_st + 1;
                    when 32 => if dv_busy = '0' then
                                   if dv_q(16) = '1' then q_f <= to_unsigned(65535, 17); else q_f <= dv_q(16 downto 0); end if;
                                   q_st <= to_unsigned(36, 8);
                               end if;
                    when 36 => mu_a <= q_ax; mu_b <= signed(resize(q_f, 18)); mu_nd <= "100"; mu_go <= '1'; q_st <= to_unsigned(33, 8);
                    when 33 => if mu_busy = '0' then
                                   v_s20 := to_signed(-16, 20) + resize(mu_p(32 downto 14), 20);   -- |X' F| < 2^31; -1 px for the [1 2 1]
                                   if v_s20 > 32767 then q_vx <= to_signed(32767, 16); elsif v_s20 < -32768 then q_vx <= to_signed(-32768, 16);
                                   else q_vx <= v_s20(15 downto 0); end if;
                                   mu_a <= q_ay; mu_b <= signed(resize(q_f, 18)); mu_go <= '1';
                                   q_st <= q_st + 1;
                               end if;
                    when 34 => if mu_busy = '0' then
                                   v_s20 := -resize(mu_p(32 downto 14), 20);
                                   if v_s20 > 32767 then v_x := to_signed(32767, 16); elsif v_s20 < -32768 then v_x := to_signed(-32768, 16);
                                   else v_x := v_s20(15 downto 0); end if;
                                   vr_we <= '1'; vr_wa <= q_k(5 downto 0) & '0';
                                   vr_wd <= std_logic_vector(q_vx) & std_logic_vector(v_x);
                                   q_st <= q_st + 1;
                               end if;
                    when 35 =>
                        vr_we <= '1'; vr_wa <= q_k(5 downto 0) & '1'; vr_wd <= x"000000" & "00" & std_logic_vector(q_dep);
                        if q_k + 1 = q_nv then
                            q_k <= (others => '0');
                            if c_split = '1' then q_st <= to_unsigned(60, 8); else q_st <= to_unsigned(40, 8); end if;
                        else
                            q_k <= q_k + 1; q_st <= to_unsigned(24, 8);
                        end if;
                    -- edges
                    when 40 => r_ed_a <= q_eb + resize(q_k, 9); q_st <= q_st + 1;
                    when 41 | 42 => q_st <= q_st + 1;
                    when 43 => q_mk <= r_ed_f(15 downto 14); q_ea <= unsigned(r_ed_f(13 downto 8)); q_eb2 <= unsigned(r_ed_f(7 downto 2));
                               vr_ra <= unsigned(r_ed_f(13 downto 8)) & '0'; q_st <= q_st + 1;
                    when 44 => vr_ra <= q_eb2 & '0'; q_st <= q_st + 1;
                    when 45 => vr_ra <= q_ea & '1'; q_xa <= signed(vr_q(31 downto 16)); q_ya <= signed(vr_q(15 downto 0)); q_st <= q_st + 1;
                    when 46 => vr_ra <= q_eb2 & '1'; q_xb <= signed(vr_q(31 downto 16)); q_yb <= signed(vr_q(15 downto 0)); q_st <= q_st + 1;
                    when 47 => q_dA <= unsigned(vr_q(5 downto 0)); q_st <= q_st + 1;
                    when 48 => q_dB <= unsigned(vr_q(5 downto 0)); q_st <= q_st + 1;
                    when 49 =>                                         -- order by y; the depth class
                        if resize(q_dA, 7) + resize(q_dB, 7) > 63 then q_dc <= '1'; else q_dc <= '0'; end if;
                        if q_ya > q_yb then q_xa <= q_xb; q_ya <= q_yb; q_xb <= q_xa; q_yb <= q_ya; end if;
                        q_st <= q_st + 1;
                    when 50 =>                                         -- rows, flat, dx, dy
                        q_ymn <= resize(shift_right(resize(q_ya, 17) + 15, 4), 13);
                        q_ymx <= resize(shift_right(resize(q_yb, 17) + 15, 4), 13);
                        q_dx <= resize(q_xb, 17) - resize(q_xa, 17);
                        q_dy <= unsigned(resize(q_yb, 17) - resize(q_ya, 17));
                        if q_xa < q_xb then q_mnx <= q_xa; q_mxx <= q_xb; else q_mnx <= q_xb; q_mxx <= q_xa; end if;
                        q_st <= q_st + 1;
                    when 51 =>
                        if q_ymn = q_ymx then q_flat <= '1'; else q_flat <= '0'; end if;
                        if q_dx(16) = '1' then q_adx <= unsigned(-q_dx(15 downto 0)); else q_adx <= unsigned(q_dx(15 downto 0)); end if;
                        v_d := shift_left(resize(q_ymn, 17), 4) - resize(q_ya, 17); q_frac <= unsigned(v_d(3 downto 0));   -- slice, not resize
                        q_xlo <= resize(shift_right(resize(q_mnx, 17), 4), 13) - signed(resize(c_padx, 13)) - 1;
                        q_xhi <= resize(shift_right(resize(q_mxx, 17) + 15, 4), 13) + signed(resize(c_padx, 13)) + 1;
                        q_st <= q_st + 1;
                    when 52 =>                                         -- slope magnitude = (|dx| << 13) / dy (29 bits)
                        q_xlo <= q_xlo + signed(resize(c_hc, 13)); q_xhi <= q_xhi + signed(resize(c_hc, 13));   -- screen x
                        if q_flat = '1' then
                            q_sl <= signed(resize(q_adx & "000000000", 32));
                            q_xte <= shift_left(resize(q_mnx, 32), 9);
                            q_st <= to_unsigned(58, 8);
                        else
                            dv_r0 <= (others => '0'); dv_nl <= q_adx & x"0000"; dv_nb <= to_unsigned(29, 5);
                            dv_d <= resize(q_dy, 20); dv_go <= '1';
                            q_st <= q_st + 1;
                        end if;
                    when 53 => if dv_busy = '0' then
                                   if q_dx(16) = '1' then q_sl <= -signed('0' & dv_q); else q_sl <= signed('0' & dv_q); end if;
                                   q_st <= q_st + 1;
                               end if;
                    -- x at the first row the walk loads it on: the first cap row (ymin - pady), or the screen's top row when
                    -- the edge starts above it (d rows later).  16 xte = (xa << 13) + slope m, m = frac - 16 pady + 16 d
                    -- (16-bit signed), by Horner over m MSB first on 4 slope (so the xa term enters as plain xa):
                    -- acc = xa - m15 4sl, then 15 x acc = 2 acc + m_i 4sl; xte = acc >> 6
                    when 54 =>                                         -- d = top row - (ymin - pady), clamped 0 .. 2047
                        v_dd := q_ytp - resize(q_ymn, 14);
                        if v_dd < 0 then q_dd <= (others => '0'); elsif v_dd > 2047 then q_dd <= to_unsigned(2047, 11);
                        else q_dd <= unsigned(v_dd(10 downto 0)); end if;
                        q_st <= to_unsigned(57, 8);
                    when 57 =>
                        q_tb <= std_logic_vector(signed(resize(q_frac, 16)) - signed(shift_left(resize(c_pady, 16), 4))
                                                 + signed(shift_left(resize(q_dd, 16), 4)));
                        q_j <= (others => '0'); q_st <= to_unsigned(59, 8);
                    when 59 =>                                         -- acc = xa - m15 4sl (m15 = the sign of m)
                        if q_tb(15) = '1' then q_xt4 <= resize(q_xa, 38) - shift_left(resize(q_sl, 38), 2);
                        else q_xt4 <= resize(q_xa, 38); end if;
                        q_tb <= q_tb(14 downto 0) & '0'; q_st <= to_unsigned(55, 8);
                    when 55 =>
                        if q_tb(15) = '1' then q_xt4 <= shift_left(q_xt4, 1) + shift_left(resize(q_sl, 38), 2);
                        else q_xt4 <= shift_left(q_xt4, 1); end if;
                        q_tb <= q_tb(14 downto 0) & '0'; q_j <= q_j + 1;
                        if q_j = 14 then q_st <= to_unsigned(56, 8); end if;
                    when 56 =>
                        v_a38 := shift_right(q_xt4, 6); q_xte <= v_a38(31 downto 0);
                        q_st <= to_unsigned(58, 8);
                    when 58 =>
                        rm_we <= '1'; rm_wa <= q_k(6 downto 0);
                        rm_y0w <= q_flat & q_dc & q_mk & std_logic_vector(q_ymn(11 downto 0));
                        rm_y1w <= "0000" & std_logic_vector(q_ymx(11 downto 0));
                        -- the box in screen pixels, clamped to the screen (left >= 0, right <= the width limit - 1)
                        if q_xlo < 0 then rm_xlw <= (others => '0'); else rm_xlw <= std_logic_vector(resize(q_xlo, 16)); end if;
                        if q_xhi >= signed(resize(c_wl, 13)) then rm_xhw <= std_logic_vector(resize(signed(resize(c_wl, 13)) - 1, 16));
                        else rm_xhw <= std_logic_vector(resize(q_xhi, 16)); end if;
                        rm_xtw <= std_logic_vector(q_xte); rm_slw <= std_logic_vector(q_sl);
                        if q_k + 1 = c_ne then q_k <= (others => '0'); q_st <= to_unsigned(60, 8);
                        else q_k <= q_k + 1; q_st <= to_unsigned(40, 8); end if;
                    -- row 0 (after the bank sweep), then idle
                    when 60 => if q_clr(11) = '1' then q_kick <= '1'; q_st <= q_st + 1; end if;
                    when 61 | 62 | 63 => q_st <= q_st + 1;
                    when 64 => if rr_st = R_IDLE and rr_pend = '0' then q_r0 <= '0'; q_st <= to_unsigned(255, 8); end if;
                    when others => null;
                end case;
            end if;
        end if;
    end process p_geo;

    ---------------------------------------------------------------------------
    -- Raster (bishop's active-edge-list rasteriser, adapted): one pass per row, kicked at the generated avid
    -- start of the row before (the zone kicks row 0).  R_WALK visits every record: the DDA (current_x in block
    -- RAM, x += slope per row, reloaded at the first cap row) and the active list.  Then per active edge the
    -- preload states and a sweep of |s| + 2 ext + 1 pixels clamped to the edge's [xlo, xhi], writing the detail
    -- bank; the edge's parity-class toggle is XORed into the toggle bank at its crossing (rows ymin .. ymax - 1).
    ---------------------------------------------------------------------------
    p_raster : process(clk)
        variable v_s    : signed(18 downto 0);
        variable v_as   : unsigned(18 downto 0);
        variable v_c16  : signed(15 downto 0);
        variable v_ext, v_e1, v_e2 : unsigned(11 downto 0);
        variable v_cx   : signed(18 downto 0);
        variable w_ymn, w_ymx : signed(11 downto 0);
        variable v_rl, v_in : std_logic;
    begin
        if rising_edge(clk) then
            rs_we <= '0'; al_we <= '0'; cxw_en <= '0'; tq_go <= '0';
            if s_zgo = '1' then
                rr_pend <= '0'; rr_yt <= -signed(resize(s_lcnt(11 downto 1), 13)) - 1; rr_bank <= '1'; rr_st <= R_IDLE;
            elsif q_kick = '1' or (g_start = '1' and q_r0 = '0') then
                rr_pend <= '1';
            end if;
            w0_v <= '0';
            w1_v <= w0_v; w1_i <= w0_i;
            w2_v <= w1_v; w2_i <= w1_i;
            case rr_st is
                when R_IDLE =>
                    if rr_pend = '1' and s_zgo = '0' then
                        rr_pend <= '0'; rr_st <= R_WALK; rr_c <= (others => '0');
                        rr_yt <= rr_yt + 1; rr_bank <= not rr_bank;
                        al_wa <= (others => '0');
                    end if;
                when R_WALK =>
                    rr_ytp <= rr_yt + signed(resize(c_pady, 13)); rr_ytm <= rr_yt - signed(resize(c_pady, 13));
                    if rr_yt = -signed(resize(c_h2, 13)) then rr_first <= '1'; else rr_first <= '0'; end if;
                    if rr_c < c_ne then
                        rm_ra <= rr_c(6 downto 0); cx_ra <= rr_c(6 downto 0); w0_v <= '1'; w0_i <= rr_c(6 downto 0);
                    end if;
                    if rr_c = c_ne + 5 then
                        rr_st <= R_SCAN; al_cnt <= al_wa; al_ra <= (others => '0');
                    end if;
                    rr_c <= rr_c + 1;
                when R_SCAN =>
                    if al_ra >= al_cnt or rr_pend = '1' then rr_st <= R_IDLE;
                    else rr_st <= R_SCAN2; end if;
                when R_SCAN2 =>
                    rm_ra <= unsigned(al_rd(6 downto 0)); cx_ra <= unsigned(al_rd(6 downto 0));
                    rr_st <= R_PRE1;
                when R_PRE1 => rr_st <= R_PRE1B;
                when R_PRE1B =>
                    p_lo1 <= resize(signed(rm_xl_q(12 downto 0)), 16); p_hi1 <= resize(signed(rm_xh_q(12 downto 0)), 16);
                    rr_st <= R_PRE2;
                when R_PRE2 =>                                 -- slope magnitude, flags, crossing test
                    v_s := signed(rm_sl_f(31 downto 13));
                    if v_s < 0 then v_as := unsigned(-v_s); p_neg <= '1';
                    else v_as := unsigned(v_s); p_neg <= '0'; end if;
                    p_as <= v_as(9 downto 0);
                    -- flat, or steeper than 1023 px a row (spans at most two rows): the stroke is the edge's box
                    if rm_y0_f(15) = '1' or v_as > 1023 then p_big <= '1'; else p_big <= '0'; end if;
                    p_dep <= rm_y0_f(14); p_mk <= rm_y0_f(13 downto 12);
                    if rm_y0_f(15) = '0' and resize(signed(rm_y0_f(11 downto 0)), 13) <= rr_yt
                       and rr_yt < resize(signed(rm_y1_f(11 downto 0)), 13) then
                        p_cross <= '1';
                    else
                        p_cross <= '0';
                    end if;
                    rr_st <= R_PRE3;
                when R_PRE3 =>                                 -- per-side extension (bishop's uniform stroke)
                    if p_as = 0 then
                        v_ext := resize(c_padx, 12);
                    else
                        -- pady x |s| + padx / 2 (pady 0 .. 4: bit 2 is never set with bits 1 .. 0)
                        if c_pady(2) = '1' then v_e1 := shift_left(resize(p_as, 12), 2);
                        elsif c_pady(1) = '1' then v_e1 := shift_left(resize(p_as, 12), 1);
                        else v_e1 := (others => '0'); end if;
                        if c_pady(0) = '1' then v_e2 := resize(p_as, 12) + resize(c_padx(2 downto 1), 12);
                        else v_e2 := resize(c_padx(2 downto 1), 12); end if;
                        v_ext := v_e1 + v_e2;
                    end if;
                    p_ext <= v_ext;
                    v_cx := signed(cx_rd_f(31 downto 13));
                    if v_cx > 16383 then v_c16 := to_signed(16383, 16);
                    elsif v_cx < -16384 then v_c16 := to_signed(-16384, 16);
                    else v_c16 := resize(v_cx, 16); end if;
                    p_cx <= v_c16 + signed(resize(c_hc, 16));       -- current_x in screen pixels
                    if cx_rd_f(12 downto 0) /= "0000000000000" then p_fr <= '1'; else p_fr <= '0'; end if;
                    rr_st <= R_PRE4;
                when R_PRE4 =>                                 -- the band [x(t - pady), x(t + pady + 1)]
                    if p_neg = '1' then
                        p_base <= p_cx - signed(resize(p_as, 16)) - signed(resize(p_ext, 16));
                        p_end <= p_cx + signed(resize(p_ext, 16));
                    else
                        p_base <= p_cx - signed(resize(p_ext, 16));
                        p_end <= p_cx + signed(resize(p_as, 16)) + signed(resize(p_ext, 16));
                    end if;
                    -- crossing pixel = ceil(current_x) (the line crosses the row centre at current_x)
                    if p_fr = '1' then p_xt <= p_cx + 1; else p_xt <= p_cx; end if;
                    rr_st <= R_PRE5;
                when R_PRE5 =>                                 -- the clamped sweep; the toggle (left of the screen -> 0)
                    -- (address and mask load unconditionally; only the go decides)
                    tq_mk <= p_mk;
                    if p_xt < 0 then tq_a <= (others => '0'); else tq_a <= unsigned(p_xt(10 downto 0)); end if;
                    if p_cross = '1' and p_xt <= signed(resize(c_wl, 16)) - 1 then tq_go <= '1'; end if;
                    -- the sweep [max(base, box left), min(end, box right)]: no clocks spent off the stroke
                    if p_base > p_lo1 and p_big = '0' then p_x <= unsigned(p_base(10 downto 0)); else p_x <= unsigned(p_lo1(10 downto 0)); end if;
                    if p_end < p_hi1 and p_big = '0' then p_hi <= unsigned(p_end(10 downto 0)); else p_hi <= unsigned(p_hi1(10 downto 0)); end if;
                    if p_lo1 > p_hi1 or (p_big = '0' and (p_base > p_hi1 or p_lo1 > p_end)) then p_emp <= '1'; else p_emp <= '0'; end if;
                    rr_st <= R_STAMP;
                when R_STAMP =>
                    if p_emp = '0' then
                        rs_we <= '1'; rs_wa <= p_x; rs_wd <= p_dep & '1';
                    end if;
                    if p_emp = '1' or p_x = p_hi then
                        al_ra <= al_ra + 1; rr_st <= R_SCAN;
                    else
                        p_x <= p_x + 1;
                    end if;
            end case;
            -- the walk's DDA update (record and current_x fabric copies three clocks after the address): reload at the
            -- first cap row (or at the top row for an edge that starts above the screen), else x += slope; no adders
            -- here (the row +- pady is per pass), and the data registers load unconditionally (only the enables decide)
            if w2_v = '1' then
                w_ymn := signed(rm_y0_f(11 downto 0));
                if rm_y0_f(15) = '1' then w_ymx := signed(rm_y0_f(11 downto 0)); else w_ymx := signed(rm_y1_f(11 downto 0)); end if;
                if rr_ytp = resize(w_ymn, 13) or (rr_first = '1' and rr_ytp > resize(w_ymn, 13)) then v_rl := '1'; else v_rl := '0'; end if;
                if rr_ytp >= resize(w_ymn, 13) and rr_ytm <= resize(w_ymx, 13) then v_in := '1'; else v_in := '0'; end if;
            else
                v_rl := '0'; v_in := '0';
            end if;
            cxw_a <= w2_i;
            if v_rl = '1' then cxw_d <= rm_xt_f; else cxw_d <= std_logic_vector(signed(cx_rd_f) + signed(rm_sl_f)); end if;
            cxw_en <= v_in and (v_rl or not rm_y0_f(15));
            al_we <= v_in; al_wd <= '0' & std_logic_vector(w2_i);
            if al_we = '1' then al_wa <= al_wa + 1; end if;
        end if;
    end process p_raster;

    ---------------------------------------------------------------------------
    -- Display (stage 1 = the generated avid's column)
    ---------------------------------------------------------------------------
    p_disp : process(clk)
        variable v_y, v_u, v_v : signed(11 downto 0);
        variable v_c : unsigned(7 downto 0);
        variable v_gi : std_logic_vector(3 downto 0);
        variable v_ly, v_lu, v_lv : unsigned(9 downto 0);
        variable v_s : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
        variable v_fy : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            if s_zone = '1' then d_bank <= '1';
            elsif g_start = '1' then d_bank <= not d_bank; end if;
            -- 2: mirrored column (Twin); 3: the bank address; 4: clear the address read last clock
            if c_twin = '1' and g_cnt >= c_wl then d2_x <= c_w - 1 - g_cnt; else d2_x <= g_cnt; end if;
            d3_ra <= d2_x;
            d4_ra <= d3_ra;
            d2_c <= g_cnt; d3_c <= d2_c;
            if s_gav_sr(1) = '1' and (c_twin = '0' or d3_c >= c_wl) then d_clr_we <= '1'; else d_clr_we <= '0'; end if;
            -- 5: bank data (fabric copy)
            if d_bank = '0' then d5_det <= ld0_q; d5_tg <= lt0_q; else d5_det <= ld1_q; d5_tg <= lt1_q; end if;
            -- 6: parity accumulators (this pixel's toggle included)
            if s_gav_sr(3) = '0' then
                d_par <= "00"; d6_st <= "00";
            else
                d_par <= d_par xor d5_tg; d6_st <= d_par xor d5_tg;
            end if;
            d6_det <= d5_det; d6_cam <= s_cd(3);
            -- the ground + tint constant for this pixel's cell state, looked up here (stage 6) from the state being
            -- registered, so stage 7 is one add, one clamp and the line mux
            if s_gav_sr(3) = '0' or c_glass = '0' then v_gi := c_blue & c_depth & "00";
            else v_gi := c_blue & c_depth & (d_par xor d5_tg); end if;
            d6_gy <= to_signed(C_TS_GT(3 * to_integer(unsigned(v_gi))), 12);
            d6_gu <= to_signed(C_TS_GT(3 * to_integer(unsigned(v_gi)) + 1), 12);
            d6_gv <= to_signed(C_TS_GT(3 * to_integer(unsigned(v_gi)) + 2), 12);
            -- 7: compose: ground = base + fill tint (Glass) + camera; the line replaces it
            -- ground + fill tint (one constant per palette, S8 and cell state; S7 Wire = state 0) + the camera
            v_y := d6_gy; v_u := d6_gu; v_v := d6_gv;
            v_c := d6_cam;                                     -- twice the prototype's gain, everywhere under the lines
            v_y := v_y + signed(resize(shift_left(resize(v_c, 12), 1), 12));
            if c_blue = '0' then
                v_u := v_u - signed(resize(shift_right(v_c, 3), 12));
                v_v := v_v + signed(resize(shift_right(v_c, 2), 12));
            else
                v_u := v_u - signed(resize(shift_right(v_c, 2), 12));
                v_v := v_v + signed(resize(shift_right(v_c, 1), 12));
            end if;
            -- the line colour: depth class (Depth) or one colour (Flat), per palette
            if d6_det(0) = '1' then
                if c_depth = '1' and d6_det(1) = '1' then
                    if c_blue = '0' then v_ly := to_unsigned(C_TS_LN0(0), 10); v_lu := to_unsigned(C_TS_LN0(1), 10); v_lv := to_unsigned(C_TS_LN0(2), 10);
                    else v_ly := to_unsigned(C_TS_LN1(0), 10); v_lu := to_unsigned(C_TS_LN1(1), 10); v_lv := to_unsigned(C_TS_LN1(2), 10); end if;
                elsif c_depth = '1' then
                    if c_blue = '0' then v_ly := to_unsigned(C_TS_LN0(3), 10); v_lu := to_unsigned(C_TS_LN0(4), 10); v_lv := to_unsigned(C_TS_LN0(5), 10);
                    else v_ly := to_unsigned(C_TS_LN1(3), 10); v_lu := to_unsigned(C_TS_LN1(4), 10); v_lv := to_unsigned(C_TS_LN1(5), 10); end if;
                else
                    if c_blue = '0' then v_ly := to_unsigned(C_TS_LN0(6), 10); v_lu := to_unsigned(C_TS_LN0(7), 10); v_lv := to_unsigned(C_TS_LN0(8), 10);
                    else v_ly := to_unsigned(C_TS_LN1(6), 10); v_lu := to_unsigned(C_TS_LN1(7), 10); v_lv := to_unsigned(C_TS_LN1(8), 10); end if;
                end if;
                y7 <= v_ly; u7 <= v_lu; v7 <= v_lv;
            else
                -- (the table keeps Y >= 75, U in 302 .. 644, V in 418 .. 871 with any camera: only Y's top clamps)
                if v_y > 940 then y7 <= to_unsigned(940, 10); else y7 <= unsigned(v_y(9 downto 0)); end if;
                u7 <= unsigned(v_u(9 downto 0)); v7 <= unsigned(v_v(9 downto 0));
            end if;
            if s_gav_sr(4) = '0' then y7 <= to_unsigned(64, 10); u7 <= to_unsigned(512, 10); v7 <= to_unsigned(512, 10); end if;
            -- 8: [1 2 1]/4 on Y U V (taps: this pixel, the stage-8 pixel, the one before)
            y8a <= y7; u8a <= u7; v8a <= v7; y8b <= y8a; u8b <= u8a; v8b <= v8a;
            v_s := resize(y7, 12) + shift_left(resize(y8a, 12), 1) + resize(y8b, 12); f8y <= v_s(11 downto 2);
            v_s := resize(u7, 12) + shift_left(resize(u8a, 12), 1) + resize(u8b, 12); f8u <= v_s(11 downto 2);
            v_s := resize(v7, 12) + shift_left(resize(v8a, 12), 1) + resize(v8b, 12); f8v <= v_s(11 downto 2);
            -- 9: luma 13/16 and the blanking gate
            if f8y > 64 then v_dl := f8y - 64; else v_dl := (others => '0'); end if;
            v_fy := f8y - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            if s_gav_sr(C_LAT - 2) = '1' then
                o_y <= v_fy; o_u <= f8u; o_v <= f8v;
            else
                o_y <= to_unsigned(64, 10); o_u <= to_unsigned(512, 10); o_v <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_disp;

    data_out.y       <= std_logic_vector(o_y);
    data_out.u       <= std_logic_vector(o_u);
    data_out.v       <= std_logic_vector(o_v);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_sr(C_LAT - 1);
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture tesseract;
