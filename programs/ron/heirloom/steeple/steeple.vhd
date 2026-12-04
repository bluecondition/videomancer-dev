-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Steeple v0.1.0 -- Heirloom photo set 2, pilot 1, rebuilt from the photo WIN_20220428_23_47_04.
--
-- The photo: a magenta spire inside nested roof-shaped bands, every other band cut into horizontal
-- bars with a thin rule between them, over a cyan-to-green wash.  One ramp (height minus the distance
-- from the centre line) cut into bands, a bar oscillator, and a colouriser fed by both plus slow x / y
-- ramps.  The 4:3 photo is the centre 1440 x 1080 of the 1920 x 1080 canvas; the side margins continue
-- the same ramps.
--
--   U    = (yv - 28.8 - k |x - xc_n|) / depth + 3 + phase + push     band n = max(floor U_e to even,
--          floor U_o to odd) (K4 Split gives even / odd bands their own centre line), ring = n mod 8
--   B    = (yv - 540) / P + 0.2665 + sag + scroll [+ 2 |U ramp| raked]   row type rule / bar / gap
--   RGB  = per class (ring, row type): clip(fold(a +- W)), B = min of two such ramps, at least the class
--          floor, + the camera shade in the plain bands; W = wash of y and |x - xc|; S10 Dusk remaps RGB
--
--   K1  Pitch    roof slope, bipolar: flat (left) .. the photo .. needle spires (right)
--   K2  Nest     band depth 0.25x .. 4x (scales about the spire's apex)
--   K3  Bars     bar pitch 0.25x .. 4x (2 .. 32 bars per screen), the rule stays 1/8 of the period
--   K4  Split    even / odd bands' centre lines slide apart, bipolar, up to +-250 px
--   K5  Motion   depth of the LFO bank (ascent, opposed bar scrolls, apex sway, split, slope, depth, hue)
--   K6  Camera   (square law) BEND: a smooth copy of the luma (~40 px x 32 lines) pushes the band edges
--                and sags the bars; TONE: the sharp 8-px luma shades the plain bands
--   S7  Point    Up / Down (the field mirrored vertically)
--   S8  Rungs    Level / Raked (bars bent into chevrons by twice the roof's distance term)
--   S9  Count    One / Two spires (x folded about the quarter lines)
--   S10 Palette  Photo / Dusk
--   S11 Source   Video / Osc
--   P12 Ascend   band phase: 0 % the apex below the frame .. 50 % the photo .. 100 % four bands higher
--
-- Engine: vblank-zone sequencer on one serial multiplier (shared glide, LFO bank, field constants, one
-- shared negation), line accumulators stepped at each line start, a beam DDA carrying G (x - 1920)
-- exactly, a 20-stage pixel path in Q12 band units (mod 64 bands; the |.| signs come from x compares on
-- an x counter running two pixels ahead).  Virtual 1080-line coordinates (SD shows the centre 4:3).
-- Colour: class ROM (ramps) + floor ROM, RGB -> YUV through three table ROMs.  Output conditioning: Y,
-- U and V through one [1 2 2 2 2 2 2 2 1]/16 box (8-sample delay in block RAM, per-line resync), luma
-- capped at 776, blanking gate.  Colours in the hardware convention (u = Cr).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.steeple_pkg.all;
use work.all;

architecture steeple of program_top is
    constant C_LAT : integer := 19;   -- = processing_delay_clks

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
    -- oscillator lattice: y step per line = ys * 121 / 256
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
    -- 2^30 / (8-px cells per field), for the field mean of the camera luma
    function f_rc(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(49710, 16);
            when 8          => return to_unsigned(41425, 16);
            when 4          => return to_unsigned(24855, 16);
            when 12         => return to_unsigned(20712, 16);
            when 1 | 2 | 10 => return to_unsigned(8285, 16);
            when 5 | 6 | 14 => return to_unsigned(9321, 16);
            when others     => return to_unsigned(4143, 16);
        end case;
    end function;
    function f_tri7(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return not v(6 downto 0); else return v(6 downto 0); end if;
    end function;
    function f_abs(v : signed) return signed is
    begin
        if v(v'high) = '1' then return (not v) + 1; else return v; end if;
    end function;
    function f_neg(v : signed) return signed is
    begin
        return (not v) + 1;
    end function;
    function f_clamp10(v : signed(11 downto 0)) return unsigned is
    begin
        if v(11) = '1' then return to_unsigned(0, 10);
        elsif v(10) = '1' then return to_unsigned(1023, 10);
        else return unsigned(v(9 downto 0)); end if;
    end function;
    function f_clip8(v : signed(11 downto 0)) return unsigned is
    begin
        if v(11) = '1' then return to_unsigned(0, 8);
        elsif v(10 downto 8) /= "000" then return to_unsigned(255, 8);
        else return unsigned(v(7 downto 0)); end if;
    end function;

    attribute no_rw_check : boolean;
    -- camera cell store: BEND state (16 bits) and TONE state (12 bits) per 8-pixel cell (read a cell ahead of the write)
    type t_ram is array (0 to 255) of std_logic_vector(31 downto 0);
    signal lb : t_ram := (others => (others => '0'));
    attribute no_rw_check of lb : signal is true;
    signal s_lb_wa, s_lb_ra : unsigned(7 downto 0) := (others => '0');
    signal s_lb_wd : std_logic_vector(31 downto 0) := (others => '0');
    signal s_lb_we : std_logic := '0';
    signal s_lb_q  : std_logic_vector(31 downto 0) := (others => '0');
    -- output box delay line (written every clock, read six addresses behind)
    signal bx : t_ram := (others => (others => '0'));
    attribute no_rw_check of bx : signal is true;
    signal s_bwa : unsigned(7 downto 0) := to_unsigned(6, 8);
    signal s_bra : unsigned(7 downto 0) := (others => '0');
    signal s_bx_q : std_logic_vector(31 downto 0) := (others => '0');

    -- ROMs (registered address and data)
    signal r_ex_a : unsigned(7 downto 0) := (others => '0');
    signal r_ex_q : unsigned(15 downto 0) := (others => '0');
    signal r_wx_a : unsigned(7 downto 0) := (others => '0');
    signal r_wx_q : std_logic_vector(31 downto 0) := (others => '0');
    signal r_cl_a : unsigned(7 downto 0) := (others => '0');
    signal r_cl_q : std_logic_vector(47 downto 0) := (others => '0');
    signal r_fl_a : unsigned(7 downto 0) := (others => '0');
    signal r_fl_q : std_logic_vector(31 downto 0) := (others => '0');
    signal r_yr_q, r_yg_q, r_yb_q : std_logic_vector(31 downto 0) := (others => '0');

    -- source side: oscillator lattice and camera filters
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_lav, s_f1, s_f2, s_first, s_ffirst : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal s_curm, s_oldm, s_newm : unsigned(15 downto 0) := (others => '0');
    signal s_curs, s_olds, s_news : unsigned(11 downto 0) := (others => '0');
    signal s_lvm : unsigned(15 downto 0) := (others => '0');
    signal s_lvs : unsigned(11 downto 0) := (others => '0');
    signal s_hm1, s_hm2, s_hs1 : unsigned(15 downto 0) := (others => '0');
    signal s_ma, s_mb : unsigned(9 downto 0) := (others => '0');
    signal s_m   : unsigned(10 downto 0) := (others => '0');
    signal s_dl  : signed(9 downto 0) := (others => '0');
    signal s_sa, s_sb : unsigned(9 downto 0) := (others => '0');
    signal s_sn  : std_logic := '0';
    signal s_sh  : signed(9 downto 0) := (others => '0');
    signal s_sum : unsigned(25 downto 0) := (others => '0');

    -- timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_x0   : unsigned(8 downto 0) := (others => '0');
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(11 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- knobs: glided (Q3), switches
    signal s_g1 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g2 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g3 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g4 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g5 : unsigned(12 downto 0) := to_unsigned(358 * 8, 13);
    signal s_g6 : unsigned(12 downto 0) := to_unsigned(1023 * 8, 13);
    signal s_gp : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_gm : unsigned(12 downto 0) := (others => '0');
    signal s_gd : signed(14 downto 0) := (others => '0');
    signal s_gr : unsigned(9 downto 0) := (others => '0');
    signal s_down, s_rake, s_two, s_dusk, s_src : std_logic := '0';

    -- field serial multiplier (right-shifting accumulator) and sequencer scratch
    signal f_a   : unsigned(19 downto 0) := (others => '0');
    signal f_b   : unsigned(15 downto 0) := (others => '0');
    signal f_acc : unsigned(35 downto 0) := (others => '0');
    signal z_fa  : unsigned(19 downto 0) := (others => '0');
    signal z_fb  : unsigned(15 downto 0) := (others => '0');
    signal z_neg : std_logic := '0';
    signal z_sel : unsigned(5 downto 0) := (others => '0');
    signal z_pre, z_ld : std_logic := '0';
    signal z_gp  : std_logic_vector(1 downto 0) := "00";
    signal z_gc  : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';
    signal s_fc  : unsigned(15 downto 0) := (others => '0');     -- field counter (LFO phase = fc * inc)
    signal z_ph  : unsigned(15 downto 0) := (others => '0');
    signal z_y   : unsigned(15 downto 0) := (others => '0');
    signal z_ke  : unsigned(9 downto 0) := (others => '0');
    signal z_dk, z_d1 : signed(11 downto 0) := (others => '0');
    signal z_e1  : signed(11 downto 0) := (others => '0');
    signal z_e2  : signed(10 downto 0) := (others => '0');
    signal z_sh  : signed(2 downto 0) := (others => '0');
    signal z_km  : unsigned(1 downto 0) := (others => '0');       -- k mode: 0 deadband, 1 right, 2 left
    signal z_mt  : unsigned(15 downto 0) := to_unsigned(32768, 16);
    signal z_q   : signed(10 downto 0) := (others => '0');
    signal z_qa  : unsigned(9 downto 0) := (others => '0');
    signal z_qn  : std_logic := '0';
    signal z_q2  : unsigned(19 downto 0) := (others => '0');
    signal z_sp, z_bs, z_xd : signed(12 downto 0) := (others => '0');
    signal z_spn : std_logic := '0';
    signal z_cea, z_coa, z_xda : unsigned(11 downto 0) := (others => '0');
    signal z_cen, z_con, z_xdn : std_logic := '0';
    signal z_tg  : signed(9 downto 0) := (others => '0');

    -- field constants
    signal c_scra, c_scrb : unsigned(11 downto 0) := (others => '0'); -- bar scrolls, Q12 periods
    signal c_sw, c_o4, c_o5, c_o6 : signed(8 downto 0) := (others => '0');   -- sway (h), knob offsets
    signal c_tr   : signed(7 downto 0) := (others => '0');            -- hue wash: R, G, B offsets (levels)
    signal c_tb   : signed(8 downto 0) := (others => '0');
    signal c_tg   : signed(8 downto 0) := (others => '0');
    signal c_k    : unsigned(15 downto 0) := to_unsigned(9000, 16);  -- slope, Q12 lines per px
    signal c_r24  : unsigned(16 downto 0) := to_unsigned(32590, 17); -- bands per line, Q24
    signal c_rb24 : unsigned(18 downto 0) := to_unsigned(124525, 19);-- bar periods per line, Q24
    signal c_g    : unsigned(15 downto 0) := (others => '0');        -- bands per h, Q20
    signal c_gs   : unsigned(17 downto 0) := (others => '0');        -- G * xs
    signal c_ce, c_co, c_nco : unsigned(17 downto 0) := (others => '0');  -- +-G (centre - 1920), Q12 (odd + 1 band)
    signal c_ce13, c_co13, c_cc : signed(12 downto 0) := (others => '0');       -- centres, wash centre - 1920 (h)
    signal c_l0   : unsigned(25 downto 0) := (others => '0');        -- G (x0 - 1920), Q20 mod 2^26
    signal c_k6   : unsigned(5 downto 0) := (others => '0');         -- K6^2 >> 14
    signal c_mean : unsigned(7 downto 0) := (others => '0');
    signal c_a0   : signed(25 downto 0) := to_signed(3 * 1048576, 26);
    signal c_b0   : unsigned(19 downto 0) := (others => '0');
    signal c_dus  : signed(25 downto 0) := (others => '0');
    signal c_dbs  : unsigned(19 downto 0) := (others => '0');
    signal c_xb0  : unsigned(11 downto 0) := to_unsigned(16, 12);

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_start, g_xld : std_logic := '0';

    -- line accumulators, the line's values and the wash's y-terms
    signal e_a    : signed(25 downto 0) := (others => '0');
    signal e_b    : unsigned(19 downto 0) := (others => '0');
    signal e_yv   : unsigned(19 downto 0) := (others => '0');
    signal l_a    : unsigned(17 downto 0) := (others => '0');
    signal l_b    : unsigned(11 downto 0) := (others => '0');
    signal l_yi, l_yd : unsigned(10 downto 0) := (others => '0');
    signal l_pr   : unsigned(7 downto 0) := (others => '0');
    signal l_pg   : unsigned(3 downto 0) := (others => '0');
    signal l_pb1  : unsigned(5 downto 0) := (others => '0');
    signal l_pb2  : unsigned(6 downto 0) := (others => '0');
    signal l_wr, l_wg, l_wb1, l_wb2 : signed(11 downto 0) := (others => '0');
    signal b_x    : unsigned(11 downto 0) := (others => '0');
    signal b_l    : unsigned(25 downto 0) := (others => '0');

    -- pixel path
    signal x_d0, x_xf : signed(12 downto 0) := (others => '0');
    signal x_fold : std_logic := '0';
    signal p2_l, p2_nl : unsigned(17 downto 0) := (others => '0');
    signal p2_se, p2_so, p2_fold : std_logic := '0';
    signal p2_dc  : signed(12 downto 0) := (others => '0');
    signal p3_pe, p3_po, p3_am : unsigned(17 downto 0) := (others => '0');
    signal p3_bs  : unsigned(11 downto 0) := (others => '0');
    signal p3_adx : unsigned(12 downto 0) := (others => '0');
    signal p4_ue, p4_uo : unsigned(17 downto 0) := (others => '0');
    signal p4_bs, p5_bs, p6_bf : unsigned(11 downto 0) := (others => '0');
    signal p4_wxa, p5_wxa : unsigned(7 downto 0) := (others => '0');
    signal p5_par : std_logic := '0';
    signal p5_ring, p6_ring : unsigned(2 downto 0) := (others => '0');
    signal p8_wx  : std_logic_vector(31 downto 0) := (others => '0');
    signal p8_ci  : unsigned(4 downto 0) := (others => '0');
    signal p9_cl  : std_logic_vector(43 downto 0) := (others => '0');
    signal p9_w0, p9_w1, p9_w2, p9_w3 : signed(11 downto 0) := (others => '0');
    signal p10_r, p10_g, p10_ba, p10_bb : signed(11 downto 0) := (others => '0');
    signal p10_fr, p10_fg, p10_odd, p11_odd, p12_odd : std_logic := '0';
    signal p11_r, p11_g, p11_b : signed(11 downto 0) := (others => '0');
    signal p11_fl : std_logic_vector(23 downto 0) := (others => '0');
    signal p12_r, p12_g, p12_b, p13_r, p13_g, p13_b, p14_r, p14_g, p14_b : unsigned(7 downto 0) := (others => '0');
    signal p16_yr, p16_yg, p16_yb : std_logic_vector(29 downto 0) := (others => '0');
    signal p17_y, p17_u, p17_v : unsigned(9 downto 0) := (others => '0');
    signal s_yc   : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_uc, s_vc : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- output conditioning
    signal s_tap  : std_logic_vector(29 downto 0) := (others => '0');
    signal s_by, s_byd : unsigned(12 downto 0) := to_unsigned(512, 13);
    signal s_bu, s_bv, s_bud, s_bvd : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal s_bah : std_logic_vector(7 downto 0) := (others => '0');
    signal s_yo  : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_uo, s_vo : unsigned(9 downto 0) := to_unsigned(512, 10);

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift := (others => '1');
    signal s_vsync_sr : t_bit_shift := (others => '1');
    signal s_field_sr : t_bit_shift := (others => '1');
    signal s_gav_sr   : t_bit_shift := (others => '0');   -- s_gav_sr(k) = generated avid of the stage-(k+2) pixel

begin

    ---------------------------------------------------------------------------
    -- Block RAMs (collision-free: reads run a cell / six addresses away from the
    -- write) and ROMs
    ---------------------------------------------------------------------------
    p_lb : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_lb;

    p_bx : process(clk)
    begin
        if rising_edge(clk) then
            s_bx_q <= bx(to_integer(s_bra));
            bx(to_integer(s_bwa)) <= "00" & std_logic_vector(s_yc) & std_logic_vector(s_uc) & std_logic_vector(s_vc);
        end if;
    end process p_bx;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_ex_q <= unsigned(C_ST_EXP2(to_integer(r_ex_a)));
            r_wx_q <= C_ST_WX(to_integer(r_wx_a));
            r_cl_q <= C_ST_CLS(to_integer(r_cl_a));
            r_fl_q <= C_ST_FL(to_integer(r_fl_a));
            r_yr_q <= C_ST_YR(to_integer(p14_r));
            r_yg_q <= C_ST_YG(to_integer(p14_g));
            r_yb_q <= C_ST_YB(to_integer(p14_b));
        end if;
    end process p_rom;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, per-field sequencer: shared glide, then 46 serial
    -- products (32-clock slots: operands pre-muxed at phase 31, load at 0, 16
    -- steps, result stored at 20 through one shared negation, small preparation
    -- steps at 22..30), then a few line-0 values
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_t   : signed(21 downto 0);
        variable v_k   : signed(11 downto 0);
        variable v_qa  : signed(10 downto 0);
        variable v_ph  : unsigned(4 downto 0);
        variable v_sl  : unsigned(6 downto 0);
        variable v_p   : unsigned(35 downto 0);
        variable v_s   : unsigned(35 downto 0);
        variable v_hi  : unsigned(20 downto 0);
        variable v_a0  : signed(25 downto 0);
        variable v_gn  : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_ys  <= f_vstep_y(s_tid);
            s_xsr <= f_vstep_x(s_tid);
            s_oys <= f_oys(s_tid);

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
                s_down <= registers_in(6)(0);
                s_rake <= registers_in(6)(1);
                s_two  <= registers_in(6)(2);
                s_dusk <= registers_in(6)(3);
                s_src  <= registers_in(6)(4);
                s_xs   <= s_xsr;
                case to_integer(s_xsr) is
                    when 4      => s_x0 <= to_unsigned(480, 9); s_oxs <= to_unsigned(204, 9);
                    when 3      => s_x0 <= (others => '0');     s_oxs <= to_unsigned(153, 9);
                    when others => s_x0 <= (others => '0');     s_oxs <= to_unsigned(102, 9);
                end case;
            end if;

            -- shared glide (1/8 of the gap per field, +-2 deadband), four clocks per channel
            if s_zgo = '1' then
                z_gp <= "00"; z_gc <= "000"; z_grun <= '1';
            elsif z_grun = '1' then
                case z_gp is
                    when "00" =>
                        case to_integer(z_gc) is
                            when 0      => s_gm <= s_g1; s_gr <= unsigned(registers_in(0));
                            when 1      => s_gm <= s_g2; s_gr <= unsigned(registers_in(1));
                            when 2      => s_gm <= s_g3; s_gr <= unsigned(registers_in(2));
                            when 3      => s_gm <= s_g4; s_gr <= unsigned(registers_in(3));
                            when 4      => s_gm <= s_g5; s_gr <= unsigned(registers_in(4));
                            when 5      => s_gm <= s_g6; s_gr <= unsigned(registers_in(5));
                            when others => s_gm <= s_gp; s_gr <= unsigned(registers_in(7));
                        end case;
                        z_gp <= "11";
                    when "11" =>
                        s_gd <= signed(resize(s_gr & "000", 15)) - signed(resize(s_gm, 15));
                        z_gp <= "01";
                    when "01" =>
                        if s_gd > 16 or s_gd < -16 then
                            s_gd <= shift_right(s_gd, 3);
                        else
                            s_gd <= (others => '0');
                        end if;
                        z_gp <= "10";
                    when others =>
                        v_gn := unsigned(signed(s_gm) + s_gd(12 downto 0));
                        case to_integer(z_gc) is
                            when 0      => s_g1 <= v_gn;
                            when 1      => s_g2 <= v_gn;
                            when 2      => s_g3 <= v_gn;
                            when 3      => s_g4 <= v_gn;
                            when 4      => s_g5 <= v_gn;
                            when 5      => s_g6 <= v_gn;
                            when others => s_gp <= v_gn;
                        end case;
                        z_gp <= "00";
                        if z_gc = 6 then z_grun <= '0'; end if;
                        z_gc <= z_gc + 1;
                end case;
            end if;

            v_ph := s_zc(4 downto 0);
            v_sl := s_zc(11 downto 5);

            -- slot j: z_sel = j decoded at phase 30 of the previous slot, operands pre-muxed at 31
            z_pre <= '0';
            if s_zone = '1' and v_ph = 30 and v_sl >= 1 and v_sl <= 46 then
                z_sel <= resize(v_sl - 1, 6); z_pre <= '1';
            end if;
            z_ld <= z_pre;
            if z_pre = '1' then
                z_neg <= '0';
                case to_integer(z_sel) is
                    -- LFO i (i = 0..8): phase = fc * inc, parabola, depth x K5 (x 8)
                    when 0  => z_fa <= resize(s_fc, 20); z_fb <= to_unsigned(27, 16);
                    when 3  => z_fa <= resize(s_fc, 20); z_fb <= to_unsigned(99, 16);
                    when 6  => z_fa <= resize(s_fc, 20); z_fb <= to_unsigned(106, 16);
                    when 9  => z_fa <= resize(s_fc, 20); z_fb <= to_unsigned(44, 16);
                    when 12 => z_fa <= resize(s_fc, 20); z_fb <= to_unsigned(58, 16);
                    when 15 => z_fa <= resize(s_fc, 20); z_fb <= to_unsigned(65, 16);
                    when 18 => z_fa <= resize(s_fc, 20); z_fb <= to_unsigned(78, 16);
                    when 21 | 24 => z_fa <= resize(s_fc, 20); z_fb <= to_unsigned(38, 16);
                    when 1 | 4 | 7 | 10 | 13 | 16 | 19 | 22 | 25 =>
                        z_fa <= resize(z_ph(14 downto 0), 20);
                        z_fb <= to_unsigned(32768, 16) - resize(z_ph(14 downto 0), 16);
                    when 2 | 5 | 8 | 11 | 14 | 17 | 20 | 23 | 26 =>
                        z_fa <= resize(z_y, 20); z_fb <= resize(s_g5(12 downto 3) & "000", 16);
                        if z_sel = 8 then z_neg <= not z_ph(15); else z_neg <= z_ph(15); end if;
                    when 27 =>                                            -- slope k (product >> 15)
                        case to_integer(z_km) is
                            when 1      =>
                                if z_sh(0) = '1' then z_fa <= to_unsigned(18000, 20); else z_fa <= to_unsigned(9000, 20); end if;
                                z_fb <= z_mt;
                            when 2      =>
                                if z_d1 > 503 then z_fa <= (others => '0');
                                else z_fa <= shift_left(resize(unsigned(to_signed(503, 12) - z_d1), 20), 5); end if;
                                z_fb <= to_unsigned(18322, 16);
                            when others => z_fa <= to_unsigned(9000, 20); z_fb <= to_unsigned(32768, 16);
                        end case;
                    when 28 =>                                            -- R = 32590 2^(e2 / 256) (product >> 17)
                        case to_integer(z_sh) is
                            when -2     => z_fa <= to_unsigned(32590, 20);
                            when -1     => z_fa <= to_unsigned(65180, 20);
                            when 0      => z_fa <= to_unsigned(130360, 20);
                            when others => z_fa <= to_unsigned(260720, 20);
                        end case;
                        z_fb <= z_mt;
                    when 29 =>                                            -- RB = 124525 2^(e3 / 256)
                        case to_integer(z_sh) is
                            when -2     => z_fa <= to_unsigned(124525, 20);
                            when -1     => z_fa <= to_unsigned(249050, 20);
                            when 0      => z_fa <= to_unsigned(498100, 20);
                            when others => z_fa <= to_unsigned(996200, 20);
                        end case;
                        z_fb <= z_mt;
                    when 30 => z_fa <= resize(c_r24, 20);  z_fb <= c_k;                 -- G
                    when 31 => z_fa <= resize(c_g, 20);    z_fb <= resize(s_xs, 16);    -- G xs
                    when 32 => z_fa <= resize(c_r24, 20);  z_fb <= resize(s_ys, 16); z_neg <= s_down;   -- dU
                    when 33 => z_fa <= resize(c_rb24, 20); z_fb <= resize(s_ys, 16); z_neg <= s_down;   -- dB
                    when 34 =>                                                          -- (y0 - 28.8) R
                        if s_down = '1' then z_fa <= to_unsigned(269107, 20); else z_fa <= to_unsigned(7373, 20); end if;
                        z_fb <= resize(c_r24(16 downto 4), 16); z_neg <= not s_down;
                    when 35 => z_fa <= resize(z_qa, 20); z_fb <= resize(z_qa, 16);      -- q^2
                    when 36 => z_fa <= z_q2; z_fb <= to_unsigned(823, 16);
                    when 37 => z_fa <= resize(z_qa & x"00", 20); z_fb <= to_unsigned(6566, 16); z_neg <= z_qn;
                    when 38 => z_fa <= to_unsigned(138240, 20); z_fb <= resize(c_rb24(18 downto 4), 16); z_neg <= not s_down;
                    when 39 => z_fa <= resize(c_g, 20); z_fb <= resize(z_cea, 16); z_neg <= z_cen;       -- G ce
                    when 41 => z_fa <= resize(c_g, 20); z_fb <= resize(z_coa, 16); z_neg <= z_con;       -- G co
                    when 42 => z_fa <= resize(c_g, 20); z_fb <= resize(z_coa, 16); z_neg <= not z_con;
                    when 43 => z_fa <= resize(c_g, 20); z_fb <= resize(z_xda, 16); z_neg <= z_xdn;       -- G (x0 - 1920)
                    when 44 => z_fa <= resize(s_g6(12 downto 3), 20); z_fb <= resize(s_g6(12 downto 3), 16);   -- K6^2
                    when others => z_fa <= s_sum(25 downto 6); z_fb <= f_rc(s_tid);                           -- mean
                end case;
            end if;
            if z_ld = '1' then
                f_acc <= (others => '0');
                f_a <= z_fa; f_b <= z_fb;
            elsif v_ph >= 1 and v_ph <= 16 then
                if f_b(0) = '1' then v_hi := ('0' & f_acc(35 downto 16)) + ('0' & f_a);
                else v_hi := '0' & f_acc(35 downto 16); end if;
                f_acc <= v_hi & f_acc(15 downto 1);
                f_b <= '0' & f_b(15 downto 1);
            end if;

            if s_zone = '1' then
                -- beam origin
                if s_zc = 20 then c_xb0 <= resize(s_x0, 12) + shift_left(resize(s_xs, 12), 3); end if;

                -- results (phase 20 of slot j = z_sel), through the shared negation
                if v_ph = 20 and v_sl >= 2 and v_sl <= 47 then
                    v_p := f_acc;
                    if z_neg = '1' then v_s := (not f_acc) + 1; else v_s := f_acc; end if;
                    if z_sel = 2 then v_a0 := to_signed(3 * 1048576, 26); else v_a0 := c_a0; end if;
                    v_a0 := v_a0 + signed(v_s(33 downto 8));
                    case to_integer(z_sel) is
                        when 0 | 3 | 6 | 9 | 12 | 15 | 18 | 21 => z_ph <= v_p(15 downto 0);
                        when 24 => z_ph <= v_p(15 downto 0) + to_unsigned(16384, 16);
                        when 1 | 4 | 7 | 10 | 13 | 16 | 19 | 22 | 25 =>
                            if v_p(35 downto 28) /= 0 then z_y <= to_unsigned(32767, 16);
                            else z_y <= v_p(28 downto 13); end if;
                        when 2 | 34 | 36 | 37 => c_a0 <= v_a0;        -- 3 + ascent LFO + (y0 - 28.8) R + Ascend
                        when 5  => c_scra <= v_s(27 downto 16);
                        when 8  => c_scrb <= v_s(27 downto 16);
                        when 11 => c_sw   <= signed(v_s(28 downto 20));
                        when 14 => c_o4   <= signed(v_s(28 downto 20));
                        when 17 => c_o5   <= signed(v_s(28 downto 20));
                        when 20 => c_o6   <= signed(v_s(28 downto 20));
                        when 23 => c_tr   <= resize(signed(v_s(28 downto 22)), 8);
                        when 26 =>
                            v_t := signed(resize(s_g5(12 downto 3) & "0000000000", 22)) - signed(v_s(29 downto 8));
                            c_tb <= resize(v_t(21 downto 14), 9);
                        when 27 => c_k    <= v_p(30 downto 15);
                        when 28 => c_r24  <= v_p(33 downto 17);
                        when 29 => c_rb24 <= v_p(35 downto 17);
                        when 30 => c_g   <= v_p(32 downto 17);
                        when 31 => c_gs  <= v_p(17 downto 0);
                        when 32 => c_dus <= resize(signed(v_s(35 downto 12)), 26);
                        when 33 => c_dbs <= v_s(31 downto 12);
                        when 35 => z_q2  <= v_p(19 downto 0);
                        when 38 => c_b0  <= v_s(27 downto 8) + to_unsigned(279449, 20);
                        when 39 => c_ce  <= v_s(25 downto 8);
                        when 41 => c_co  <= v_s(25 downto 8) + to_unsigned(4096, 18);
                        when 42 => c_nco <= v_s(25 downto 8) + to_unsigned(4096, 18);
                        when 43 => c_l0  <= v_s(25 downto 0);
                        when 44 => c_k6  <= v_p(19 downto 14);
                        when others =>
                            if v_p(35 downto 32) /= 0 then c_mean <= (others => '1');
                            else c_mean <= v_p(31 downto 24); end if;
                    end case;
                end if;

                -- preparation steps (phases 22..30 of slot z_sel, for the slots that follow)
                case to_integer(z_sel) is
                    when 26 =>                       -- slope: k1 + LFO, d1 = |k1e - 512| - 8, e1 = 0.953 d1
                        case to_integer(v_ph) is
                            when 22 =>
                                v_k := signed(resize(s_g1(12 downto 3), 12)) + resize(c_o5, 12);
                                z_ke <= f_clamp10(v_k);
                            when 23 => z_dk <= signed(resize(z_ke, 12)) - to_signed(512, 12);
                            when 24 => z_d1 <= f_abs(z_dk) - to_signed(8, 12);
                            when 26 =>
                                z_e1 <= z_d1 - shift_right(z_d1, 4);
                                if z_d1 <= 0 then z_km <= "00";
                                elsif z_dk > 0 then z_km <= "01";
                                else z_km <= "10"; end if;
                            when 27 => z_e1 <= z_e1 + shift_right(z_d1, 6);
                            when 28 => r_ex_a <= unsigned(z_e1(7 downto 0)); z_sh <= z_e1(10 downto 8);
                            when 30 => z_mt <= r_ex_q;
                            when others => null;
                        end case;
                    when 27 =>                       -- depth: e2 = k2 + LFO - 512
                        case to_integer(v_ph) is
                            when 22 =>
                                v_k := signed(resize(s_g2(12 downto 3), 12)) + resize(c_o6, 12);
                                z_ke <= f_clamp10(v_k);
                            when 23 => z_e2 <= signed(resize(z_ke, 11)) - to_signed(512, 11);
                            when 24 => r_ex_a <= unsigned(z_e2(7 downto 0)); z_sh <= z_e2(10 downto 8);
                            when 27 => z_mt <= r_ex_q;
                            when others => null;
                        end case;
                    when 28 =>                       -- bars: e3 = k3 - 512
                        case to_integer(v_ph) is
                            when 22 => z_e2 <= signed(resize(s_g3(12 downto 3), 11)) - to_signed(512, 11);
                            when 23 => r_ex_a <= unsigned(z_e2(7 downto 0)); z_sh <= z_e2(10 downto 8);
                            when 26 => z_mt <= r_ex_q;
                            when others => null;
                        end case;
                    when 34 =>                       -- ascend: q = p12 - 512
                        case to_integer(v_ph) is
                            when 22 => z_q <= signed(resize(s_gp(12 downto 3), 11)) - to_signed(512, 11);
                            when 23 =>               -- |q| reaches 512 at P12 = 0: slice, never a signed resize
                                v_qa := f_abs(z_q); z_qa <= unsigned(v_qa(9 downto 0)); z_qn <= z_q(10);
                            when others => null;
                        end case;
                    when 37 =>                       -- split: sp = +-(|k4 + LFO - 512| - 8); centres
                        case to_integer(v_ph) is
                            when 22 =>
                                v_k := signed(resize(s_g4(12 downto 3), 12)) + resize(c_o4, 12);
                                z_ke <= f_clamp10(v_k);
                            when 23 => z_dk <= signed(resize(z_ke, 12)) - to_signed(512, 12);
                            when 24 => z_d1 <= f_abs(z_dk) - to_signed(8, 12); z_spn <= z_dk(11);
                            when 26 =>
                                if z_d1 <= 0 then z_sp <= (others => '0');
                                elsif z_spn = '1' then z_sp <= resize(f_neg(z_d1), 13);
                                else z_sp <= resize(z_d1, 13); end if;
                            when 27 =>
                                if s_two = '1' then z_bs <= resize(shift_right(c_sw, 1), 13) + to_signed(960, 13);
                                else z_bs <= resize(c_sw, 13) + to_signed(10, 13); end if;
                            when others => null;
                        end case;
                    when 38 =>
                        case to_integer(v_ph) is
                            when 22 => c_ce13 <= z_bs + z_sp;
                            when 23 => c_co13 <= z_bs - z_sp;
                            when 24 => z_cea <= unsigned(resize(f_abs(c_ce13), 12)); z_cen <= c_ce13(12);
                            when 25 => z_coa <= unsigned(resize(f_abs(c_co13), 12)); z_con <= c_co13(12);
                            when 26 => c_cc <= z_bs;
                            when 27 => z_xd <= signed(resize(c_xb0, 13)) - to_signed(1920, 13);
                            when 28 => z_xda <= unsigned(resize(f_abs(z_xd), 12)); z_xdn <= z_xd(12);
                            when others => null;
                        end case;
                    when others => null;
                end case;

                -- hue-wash G offset, LFO field count
                case to_integer(s_zc) is
                    when 1700 => z_tg <= resize(c_tr, 10) + resize(c_tb, 10);
                    when 1701 => c_tg <= resize(f_neg(shift_right(z_tg, 1)), 9);
                    when 1712 => s_fc <= s_fc + 1;
                    when others => null;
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
    -- two clocks before g_start (sel = 0: the avid-rise clock itself, with the sel about to be latched)
    g_xld <= '1' when (g_avr = '1' and g_arm = '1' and (g_ph xor g_par) = '0') or (g_rsr(0) = '1' and g_sel = '1') else '0';

    ---------------------------------------------------------------------------
    -- Source side: oscillator (2-D triangle lattice, drifting) or camera luma
    -- ((Y >> 2) - 16), 8-pixel cell sums, two vertical one-pole states per cell
    -- in the cell store (the first line of a field loads them):
    --   BEND: 1/32 per line, then two horizontal one-poles at 1/16 per pixel
    --         (~40 px x 32 lines): push M = Lm K6^2 >> 18 (Q12 bands), the bar sag
    --   TONE: 1/2 per line, one horizontal one-pole at 1/4: the shade, AC-coupled
    --         to the last field's mean (a black or flat input shades nothing)
    -- Osc doubles both gains.  All filters decay, so none needs a resync.
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_d : signed(17 downto 0);
        variable v_e : signed(17 downto 0);
        variable v_dl : signed(9 downto 0);
        variable v_a : unsigned(7 downto 0);
        variable v_q : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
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
            if s_src = '1' then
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
            if s_zone = '1' then s_first <= '1';
            elsif s_avq = '1' and data_in.avid = '0' then s_first <= '0'; end if;
            -- 2: sum eight; at the eighth, take the cell's states (read a cell ahead) for the update
            s_f1 <= '0';
            if s_lav = '0' then
                s_curm <= unsigned(s_lb_q(15 downto 0));
                s_curs <= unsigned(s_lb_q(27 downto 16));
            else
                if s_lc = 0 then s_acc <= resize(s_lin, 11); else s_acc <= s_acc + s_lin; end if;
                if s_lc = 7 then
                    s_sum8  <= s_acc + s_lin;
                    s_oldm  <= s_curm;
                    s_olds  <= s_curs;
                    s_curm  <= unsigned(s_lb_q(15 downto 0));
                    s_curs  <= unsigned(s_lb_q(27 downto 16));
                    s_fcell <= s_lcell;
                    s_ffirst <= s_first;
                    s_f1    <= '1';
                end if;
            end if;
            -- 3: BEND += (sum * 32 - BEND) / 32, TONE += (sum * 2 - TONE) / 2 (loaded on a field's first line)
            if s_ffirst = '1' then
                s_newm <= s_sum8 & "00000";
                s_news <= s_sum8 & '0';
            else
                v_d := signed(resize(s_sum8 & "00000", 18)) - signed(resize(s_oldm, 18));
                v_d := signed(resize(s_oldm, 18)) + shift_right(v_d, 5);
                s_newm <= unsigned(v_d(15 downto 0));
                v_d := signed(resize(s_sum8 & '0', 18)) - signed(resize(s_olds, 18));
                v_d := signed(resize(s_olds, 18)) + shift_right(v_d, 1);
                s_news <= unsigned(v_d(11 downto 0));
            end if;
            s_wcell <= s_fcell;
            s_f2    <= s_f1;
            -- 4: write; field sum of the TONE luma
            s_lb_we <= s_f2;
            s_lb_wa <= s_wcell;
            s_lb_wd <= "0000" & std_logic_vector(s_news) & std_logic_vector(s_newm);
            if s_zone = '1' and s_zc = 1712 then
                s_sum <= (others => '0');
            elsif s_f2 = '1' then
                s_sum <= s_sum + s_news(11 downto 4);
            end if;

            -- pixel side: the cell stream (the line above's states), slews across
            s_lvm <= unsigned(s_lb_q(15 downto 0));
            s_lvs <= unsigned(s_lb_q(27 downto 16));
            v_e   := signed(resize(s_lvm, 18)) - signed(resize(s_hm1, 18));
            v_e   := signed(resize(s_hm1, 18)) + shift_right(v_e, 4);
            s_hm1 <= unsigned(v_e(15 downto 0));
            v_e   := signed(resize(s_hm1, 18)) - signed(resize(s_hm2, 18));
            v_e   := signed(resize(s_hm2, 18)) + shift_right(v_e, 4);
            s_hm2 <= unsigned(v_e(15 downto 0));
            v_e   := signed(resize(s_lvs & "0000", 18)) - signed(resize(s_hs1, 18));
            v_e   := signed(resize(s_hs1, 18)) + shift_right(v_e, 2);
            s_hs1 <= unsigned(v_e(15 downto 0));
            -- push / sag: M = Lm * k6 >> 4 (Q12 bands = Q12 bar periods; Osc >> 3)
            s_ma <= s_hm2(11 downto 8) * c_k6;
            s_mb <= s_hm2(15 downto 12) * c_k6;
            v_q  := resize(s_ma, 14) + shift_left(resize(s_mb, 14), 4);
            if s_src = '1' then s_m <= v_q(13 downto 3); else s_m <= '0' & v_q(13 downto 4); end if;
            -- shade: +-(|Ls - mean| * k6) >> 6 (RGB levels; Osc >> 5)
            s_dl <= signed(resize(s_hs1(15 downto 8), 10)) - signed(resize(c_mean, 10));
            v_dl := f_abs(s_dl);
            v_a  := unsigned(v_dl(7 downto 0));
            s_sa <= v_a(3 downto 0) * c_k6;
            s_sb <= v_a(7 downto 4) * c_k6;
            s_sn <= s_dl(9);
            v_q  := resize(s_sa, 14) + shift_left(resize(s_sb, 14), 4);
            if s_src = '1' then v_dl := signed(resize(v_q(13 downto 5), 10));
            else v_dl := signed(resize(v_q(13 downto 6), 10)); end if;
            if s_sn = '1' then s_sh <= f_neg(v_dl); else s_sh <= v_dl; end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- Line accumulators (loaded in the zone = line 0, stepped at each line
    -- start after the beam has taken the current line's values), the beam, and
    -- the wash's y-terms (settled three clocks after the line start)
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_y : unsigned(14 downto 0);
    begin
        if rising_edge(clk) then
            if s_zone = '1' and s_zc = 1714 then
                e_a <= c_a0; e_b <= c_b0; e_yv <= (others => '0');
            elsif g_start = '1' then
                e_a <= e_a + c_dus; e_b <= e_b + c_dbs; e_yv <= e_yv + s_ys;
            end if;
            -- x counter: loaded two clocks before the line starts and free-running, so it runs two pixels ahead
            if g_xld = '1' then b_x <= c_xb0; else b_x <= b_x + s_xs; end if;
            if g_start = '1' then
                b_l  <= c_l0;
                l_a  <= unsigned(e_a(25 downto 8));
                l_b  <= e_b(19 downto 8);
                l_yi <= e_yv(18 downto 8);
            elsif g_avid = '1' then
                b_l <= b_l + c_gs;
            end if;
            -- wash y-terms: R -13/64, G +3/256, B1 +7/128, B2 -17/256 per virtual line (mirrored for Down)
            if s_down = '1' then l_yd <= to_unsigned(1080, 11) - l_yi; else l_yd <= l_yi; end if;
            v_y := shift_left(resize(l_yd, 15), 3) + shift_left(resize(l_yd, 15), 2) + resize(l_yd, 15);
            l_pr <= v_y(13 downto 6);
            v_y := shift_left(resize(l_yd, 15), 1) + resize(l_yd, 15);
            l_pg <= v_y(11 downto 8);
            v_y := shift_left(resize(l_yd, 15), 3) - resize(l_yd, 15);
            l_pb1 <= v_y(12 downto 7);
            v_y := shift_left(resize(l_yd, 15), 4) + resize(l_yd, 15);
            l_pb2 <= v_y(14 downto 8);
            l_wr  <= resize(c_tr, 12) - signed(resize(l_pr, 12));
            l_wg  <= resize(c_tg, 12) + signed(resize(l_pg, 12));
            l_wb1 <= resize(c_tb, 12) + signed(resize(l_pb1, 12));
            l_wb2 <= resize(c_tb, 12) - signed(resize(l_pb2, 12));
        end if;
    end process p_line;

    ---------------------------------------------------------------------------
    -- Pixel path (stage 1 = the beam's values of the pixel; the x counter is two
    -- pixels ahead, so its stage-0 / 1 / 2 registers line up with the pixel)
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_cl : std_logic_vector(43 downto 0);
        variable v_w  : signed(11 downto 0);
        variable v_s  : signed(11 downto 0);
        variable v_le, v_lo, v_ce, v_co : unsigned(17 downto 0);
        variable v_a5, v_b5, v_df : unsigned(4 downto 0);
        variable v_y  : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- x path: d0 = x - 1920, xf = folded (two spires), signs against the centre lines, wash distance
            x_d0 <= signed(resize(b_x, 13)) - to_signed(1920, 13);
            if s_two = '1' then x_xf <= f_abs(x_d0); x_fold <= x_d0(12);
            else x_xf <= x_d0; x_fold <= '0'; end if;
            if x_xf < c_ce13 then p2_se <= '1'; else p2_se <= '0'; end if;
            if x_xf < c_co13 then p2_so <= '1'; else p2_so <= '0'; end if;
            p2_fold <= x_fold;
            p2_dc <= x_xf - c_cc;
            -- 2: L = G (x - 1920) in Q12 bands, and -L
            p2_l  <= b_l(25 downto 8);
            p2_nl <= unsigned(f_neg(signed(b_l(25 downto 8))));
            -- 3: P = |L' - C| for the even / odd centres (the odd carries + 1 band); A + push; bars + sag
            if (p2_se xor p2_fold) = '1' then v_le := p2_nl; else v_le := p2_l; end if;
            if p2_se = '1' then v_ce := c_ce; else v_ce := not c_ce; end if;
            p3_pe <= v_le + v_ce;
            if (p2_so xor p2_fold) = '1' then v_lo := p2_nl; else v_lo := p2_l; end if;
            if p2_so = '1' then v_co := c_co; else v_co := c_nco; end if;
            p3_po <= v_lo + v_co;
            p3_am <= l_a + resize(s_m, 18);
            p3_bs <= l_b + resize(s_m, 12);
            p3_adx <= unsigned(f_abs(p2_dc));
            -- 4: roof ramps; raked bars add 2 P_e; wash ROM address
            p4_ue <= p3_am - p3_pe;
            p4_uo <= p3_am - p3_po;
            if s_rake = '1' then p4_bs <= p3_bs + (p3_pe(10 downto 0) & '0'); else p4_bs <= p3_bs; end if;
            if p3_adx > 1450 then p4_wxa <= to_unsigned(181, 8); else p4_wxa <= p3_adx(10 downto 3); end if;
            -- 5: band n = 2a (a > b) or 2b + 1 (pairs mod 32); ring = n mod 8
            v_a5 := p4_ue(17 downto 13);
            v_b5 := p4_uo(17 downto 13);
            v_df := v_a5 - v_b5;
            if v_df(4) = '1' or v_df = 0 then
                p5_par <= '1'; p5_ring <= v_b5(1 downto 0) & '1';
            else
                p5_par <= '0'; p5_ring <= v_a5(1 downto 0) & '0';
            end if;
            p5_bs <= p4_bs; p5_wxa <= p4_wxa;
            -- 6: bar phase + scroll (even / odd bands opposed)
            if p5_par = '1' then p6_bf <= p5_bs + c_scrb; else p6_bf <= p5_bs + c_scra; end if;
            p6_ring <= p5_ring; r_wx_a <= p5_wxa;
            -- 7: row type -> class ROM address
            if p6_bf < 512 then r_cl_a <= "000" & p6_ring & "00";
            elsif p6_bf < 3040 then r_cl_a <= "000" & p6_ring & "01";
            else r_cl_a <= "000" & p6_ring & "10"; end if;
            -- 8: wash data copy, class index
            p8_wx <= r_wx_q; p8_ci <= r_cl_a(4 downto 0);
            -- 9: class data copy; wash sums; floor ROM address
            p9_cl <= r_cl_q(43 downto 0);
            p9_w0 <= l_wr - signed(resize(unsigned(p8_wx(7 downto 0)), 12));
            p9_w1 <= l_wg + signed(resize(unsigned(p8_wx(15 downto 8)), 12));
            p9_w2 <= l_wb1 - signed(resize(unsigned(p8_wx(23 downto 16)), 12));
            p9_w3 <= l_wb2 - signed(resize(unsigned(p8_wx(31 downto 24)) & '0', 12));
            r_fl_a <= "000" & p8_ci;
            -- 10: class ramps a +- W
            v_cl := p9_cl;
            v_s := resize(signed(v_cl(9 downto 0)), 12);
            if v_cl(10) = '1' then p10_r <= v_s - p9_w0; else p10_r <= v_s + p9_w0; end if;
            v_s := resize(signed(v_cl(19 downto 12)), 12);
            if v_cl(20) = '1' then p10_g <= v_s - p9_w1; else p10_g <= v_s + p9_w1; end if;
            v_s := signed(resize(unsigned(v_cl(30 downto 22)), 12));
            if v_cl(31) = '1' then p10_ba <= v_s - p9_w2; else p10_ba <= v_s + p9_w2; end if;
            v_s := resize(signed(v_cl(42 downto 32)), 12);
            if v_cl(43) = '1' then p10_bb <= v_s - p9_w3; else p10_bb <= v_s + p9_w3; end if;
            p10_fr <= v_cl(11); p10_fg <= v_cl(21);
            p10_odd <= r_fl_a(2);
            -- 11: folds, B = min of its two ramps; floor data copy
            if p10_fr = '1' then p11_r <= f_abs(p10_r); else p11_r <= p10_r; end if;
            if p10_fg = '1' then p11_g <= f_abs(p10_g); else p11_g <= p10_g; end if;
            if p10_ba < p10_bb then p11_b <= p10_ba; else p11_b <= p10_bb; end if;
            p11_fl <= r_fl_q(23 downto 0); p11_odd <= p10_odd;
            -- 12: clip, class floors
            if f_clip8(p11_r) < unsigned(p11_fl(7 downto 0)) then p12_r <= unsigned(p11_fl(7 downto 0)); else p12_r <= f_clip8(p11_r); end if;
            if f_clip8(p11_g) < unsigned(p11_fl(15 downto 8)) then p12_g <= unsigned(p11_fl(15 downto 8)); else p12_g <= f_clip8(p11_g); end if;
            if f_clip8(p11_b) < unsigned(p11_fl(23 downto 16)) then p12_b <= unsigned(p11_fl(23 downto 16)); else p12_b <= f_clip8(p11_b); end if;
            p12_odd <= p11_odd;
            -- 13: camera shade in the plain (odd) bands
            if p12_odd = '1' then
                p13_r <= f_clip8(signed(resize(p12_r, 12)) + resize(s_sh, 12));
                p13_g <= f_clip8(signed(resize(p12_g, 12)) + resize(s_sh, 12));
                p13_b <= f_clip8(signed(resize(p12_b, 12)) + resize(s_sh, 12));
            else
                p13_r <= p12_r; p13_g <= p12_g; p13_b <= p12_b;
            end if;
            -- 14: palette: Photo, or Dusk (R <- B, G <- 0.625 G, B <- 0.75 R); = the YUV ROM addresses
            if s_dusk = '1' then
                p14_r <= p13_b;
                p14_g <= p13_g - shift_right(p13_g, 2) - shift_right(p13_g, 3);
                p14_b <= p13_r - shift_right(p13_r, 2);
            else
                p14_r <= p13_r; p14_g <= p13_g; p14_b <= p13_b;
            end if;
            -- 15: ROM data; 16: fabric copy; 17: sums (mod 1024, never wrap)
            p16_yr <= r_yr_q(29 downto 0); p16_yg <= r_yg_q(29 downto 0); p16_yb <= r_yb_q(29 downto 0);
            p17_y <= unsigned(p16_yr(9 downto 0)) + unsigned(p16_yg(9 downto 0)) + unsigned(p16_yb(9 downto 0));
            p17_u <= unsigned(p16_yr(19 downto 10)) + unsigned(p16_yg(19 downto 10)) + unsigned(p16_yb(19 downto 10));
            p17_v <= unsigned(p16_yr(29 downto 20)) + unsigned(p16_yg(29 downto 20)) + unsigned(p16_yb(29 downto 20));
            -- 18: luma cap 776; neutral black outside the generated avid
            if s_gav_sr(15) = '0' then
                s_yc <= to_unsigned(64, 10); s_uc <= to_unsigned(512, 10); s_vc <= to_unsigned(512, 10);
            else
                v_y := p17_y;
                if v_y > 776 then s_yc <= to_unsigned(776, 10); else s_yc <= v_y; end if;
                s_uc <= p17_u; s_vc <= p17_v;
            end if;
            s_bah <= s_bah(6 downto 0) & s_gav_sr(15);
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- Output conditioning: Y, U and V through one [1 2 2 2 2 2 2 2 1]/16 box
    -- (two adjacent 8-sums; the photo's soft edges and the HD HDMI bar fix; the
    -- 8-back sample comes from block RAM), then the blanking gate.  The running
    -- sums snap back to neutral black once 8 blank samples are in, so a glitched
    -- sample can't offset the colours for good.
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_sc : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            s_bwa <= s_bwa + 1;
            s_bra <= s_bra + 1;
            s_tap <= s_bx_q(29 downto 0);
            -- 19: running 8-sums
            if s_bah = "00000000" then
                s_by <= to_unsigned(512, 13); s_bu <= to_unsigned(4096, 13); s_bv <= to_unsigned(4096, 13);
            else
                s_by <= s_by + s_yc - unsigned(s_tap(29 downto 20));
                s_bu <= s_bu + s_uc - unsigned(s_tap(19 downto 10));
                s_bv <= s_bv + s_vc - unsigned(s_tap(9 downto 0));
            end if;
            s_byd <= s_by; s_bud <= s_bu; s_bvd <= s_bv;
            -- 20: box output and the blanking gate
            if s_gav_sr(C_LAT - 2) = '1' then
                v_sc := resize(s_by, 14) + s_byd; s_yo <= v_sc(13 downto 4);
                v_sc := resize(s_bu, 14) + s_bud; s_uo <= v_sc(13 downto 4);
                v_sc := resize(s_bv, 14) + s_bvd; s_vo <= v_sc(13 downto 4);
            else
                s_yo <= to_unsigned(64, 10); s_uo <= to_unsigned(512, 10); s_vo <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;

    data_out.y       <= std_logic_vector(s_yo);
    data_out.u       <= std_logic_vector(s_uo);
    data_out.v       <= std_logic_vector(s_vo);
    data_out.hsync_n <= s_hsync_sr(C_LAT - 1);
    data_out.vsync_n <= s_vsync_sr(C_LAT - 1);
    data_out.field_n <= s_field_sr(C_LAT - 1);
    data_out.avid    <= s_gav_sr(C_LAT - 1);

end architecture steeple;
