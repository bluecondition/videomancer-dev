-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Hilbert v0.1.1 -- Tenbit 3: space-filling curves.  One endless line folded into a labyrinth, colour running
-- along it.
--
-- The machine: a digit-by-digit transducer.  The beam's 8-bit cell index holds 4 x 4 tiles of 64 x 64 cells (a tile
-- = 1080 virtual lines at the default zoom), chained left to right; each cell's 6 binary digits of x and y run
-- through six levels, two per pipeline stage; each level reads one bit of x and of y and a 3-bit state (a dihedral
-- transform of the canonical Hilbert square) and gives two bits of the curve position d, the next state and the
-- directions of the steps into / out of this child.  The cell's entry (exit) direction is the step at the deepest
-- level whose child index is not the first (last).  Top patterns (Moore, Meander, Spiral, Fret: an 8 x 8 block
-- path from a block-RAM table) replace the tile's levels 1 .. 3; bottom patterns (Meander, Spiral, Key,
-- Weave, Fret: a 4 x 4 path from a block-RAM table) replace the two deepest.  Snake is direct logic.  Each cell
-- draws its piece of the line (a straight run or a turn chamfered by K3) with one-pixel anti-aliasing from the
-- distance; colour is a function of d plus the position along the piece (palette ROM with the tints
-- precomputed), so the hue runs along the line.  The curves are self-similar, so P12 (Order) is a log zoom.
--
--   K1  Mode     Hilbert / Moore / Meander / Spiral / Key / Weave / Snake / Fret
--   K2  Weight   line weight: hairline .. the gaps become the hairlines
--   K3  Corner   corners: square .. a 45-degree chamfer across the whole cell
--   K4  Lean     the maze sheared left (0) .. upright (centre) .. right (100 %)
--   K5  Flow     colour wavelength along the line: half a spectrum per screen .. a band every ~8 cells
--   K6  Camera   luma (AC-coupled) -> line weight: a halftone made of one line
--   S7  Draw     Line / Wall (the walls between cells that are not consecutive: the iso-line half a cell out)
--   S8  Depth    Uniform / Adaptive (one level coarser in blocks picked by a slow drifting field)
--   S9  Fill     Stroke / Cell (a flat tone per cell from d, the line drawn dark)
--   S10 Palette  Spectrum (on a deep ground) / Duotone (two inks on paper)
--   S11 Source   Video / Osc
--   P12 ORDER    the visible recursion depth: a log zoom, one bold U .. a line every ~4 virtual px
--
-- Shell (heirloom/lozenge -> onevolt/gyre, hachure): generated avid, one latency (C_LAT 27), sync / avid rings,
-- slewed camera cells with the field mean, vblank sequencer with one serial multiplier and the shared glide,
-- output conditioning ([1 2 1] FIRs on Y, U, V, luma toward black), blanking gate, virtual 1080-line coordinates.  Colours in the hardware convention (U = Cr).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.hilbert_pkg.all;
use work.all;

architecture hilbert of program_top is
    -- IO-align pad: 1 register stage after the program's own output so the
    -- data_in -> data_out latency (27 + 1 = 28 clocks) is a multiple of 4,
    -- as the SDK requires; must match processing_delay_clks in the TOML.
    constant C_PROCESSING_DELAY_CLKS : natural := 28;
    signal s_io_align_in : t_video_stream_yuv444_30b;
    type t_io_align_pad is array (0 to 0) of t_video_stream_yuv444_30b;
    signal s_io_align_pad : t_io_align_pad;
    constant C_LAT : integer := 27;   -- = processing_delay_clks (the output register is stage C_LAT + 1)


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
    function f_duc(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(31068, 17);
            when 5 | 6 | 14     => return to_unsigned(23302, 17);
            when others         => return to_unsigned(15534, 17);
        end case;
    end function;
    function f_dvc(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(69055, 17);
            when 4          => return to_unsigned(34953, 17);
            when 8          => return to_unsigned(58254, 17);
            when 12         => return to_unsigned(29127, 17);
            when 5 | 6 | 14 => return to_unsigned(23302, 17);
            when 1 | 2 | 10 => return to_unsigned(31068, 17);
            when others     => return to_unsigned(15534, 17);
        end case;
    end function;
    function f_sac(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(540, 12);
            when 5 | 6 | 14     => return to_unsigned(720, 12);
            when others         => return to_unsigned(1080, 12);
        end case;
    end function;
    function f_mr(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(777, 10);
            when 4          => return to_unsigned(388, 10);
            when 8          => return to_unsigned(647, 10);
            when 12         => return to_unsigned(324, 10);
            when 5 | 6 | 14 => return to_unsigned(146, 10);
            when 1 | 2 | 10 => return to_unsigned(129, 10);
            when others     => return to_unsigned(65, 10);
        end case;
    end function;
    function f_vsh(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 8          => return to_unsigned(2, 3);
            when 4 | 12 | 1 | 2 | 10 => return to_unsigned(3, 3);
            when others         => return to_unsigned(4, 3);
        end case;
    end function;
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
    function f_tri8(v : unsigned(7 downto 0)) return unsigned is
    begin
        if v(7) = '1' then return (not v(6 downto 0)) & '1'; else return v(6 downto 0) & '0'; end if;
    end function;
    function f_abs(x : signed) return unsigned is
    begin
        if x(x'high) = '1' then return unsigned(-x); else return unsigned(x); end if;
    end function;



    function f_ezmin(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0 | 4 | 8 | 12 => return to_unsigned(197, 11);
            when 5 | 6 | 14     => return to_unsigned(91, 11);
            when others         => return to_unsigned(0, 11);
        end case;
    end function;

    -- transducer pipeline: index = stage - 5 (levels 2i - 1, 2i at stage 5 + i)
    type t_s4 is array (0 to 4) of unsigned(3 downto 0);
    type t_s3 is array (0 to 4) of unsigned(2 downto 0);
    type t_s2 is array (0 to 4) of unsigned(1 downto 0);
    type t_s8 is array (0 to 4) of unsigned(7 downto 0);
    type t_s16 is array (0 to 4) of unsigned(15 downto 0);
    signal tv_st, tv_sb : t_s3 := (others => (others => '0'));
    signal tv_g : t_s4 := (others => (others => '0'));
    signal tv_k, tv_E, tv_X : t_s2 := (others => (others => '0'));
    signal tv_eF, tv_xF : std_logic_vector(0 to 4) := (others => '0');
    signal tv_cx, tv_cy : t_s8 := (others => (others => '0'));
    signal tv_d16 : t_s16 := (others => (others => '0'));
    -- dragon orientation, alongside (stages 6 .. 10)
    signal dg_xs, dg_ys, dg_x, dg_y, dg_x8, dg_y8 : unsigned(15 downto 0) := (others => '0');
    signal dg_m : unsigned(3 downto 0) := (others => '0');
    signal dg_xb, dg_yb, dg_mm : unsigned(1 downto 0) := "00";
    signal dg_mz : std_logic := '0';
    signal dg_o : std_logic_vector(10 to 11) := (others => '0');

    -- top / bottom pattern ROMs
    signal r_top_a : unsigned(7 downto 0) := (others => '0');
    signal r_top_q, r_top_f, r_top_f2 : std_logic_vector(15 downto 0) := (others => '0');
    signal r_bot_a : unsigned(8 downto 0) := (others => '0');
    signal r_bot_q, r_bot_f : std_logic_vector(15 downto 0) := (others => '0');

    -- camera cell store (gyre): one 12-bit vertical-slew state per 8-pixel cell
    type t_lb is array (0 to 255) of std_logic_vector(15 downto 0);
    signal lb : t_lb := (others => x"0000");
    attribute no_rw_check : boolean;
    attribute no_rw_check of lb : signal is true;
    signal s_lb_wa, s_lb_ra : unsigned(7 downto 0) := (others => '0');
    signal s_lb_wd : std_logic_vector(15 downto 0) := x"0000";
    signal s_lb_we : std_logic := '0';
    signal s_lb_q  : std_logic_vector(15 downto 0) := x"0000";
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_lav, s_f1, s_f2 : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal s_cur, s_old, s_new : unsigned(11 downto 0) := (others => '0');
    signal s_lv    : unsigned(11 downto 0) := (others => '0');
    signal s_h1, s_h2 : unsigned(11 downto 0) := (others => '0');
    signal s_ld    : signed(8 downto 0) := (others => '0');
    signal s_lk    : signed(14 downto 0) := (others => '0');
    signal s_lcr, s_lcs : signed(9 downto 0) := (others => '0');   -- camera term: raw (bright +) and signed by mode
    signal s_cfirst, s_cf1 : std_logic := '0';
    signal s_csum : unsigned(25 downto 0) := (others => '0');

    -- ROMs
    signal r_ex_a : unsigned(7 downto 0) := (others => '0');
    signal r_ex_q : unsigned(15 downto 0) := (others => '0');
    signal r_pal_a : unsigned(9 downto 0) := (others => '0');
    signal r_pal_q, r_pal_f : std_logic_vector(31 downto 0) := (others => '0');
    signal r_cm_a : unsigned(7 downto 0) := (others => '0');
    signal r_cm_q, r_cm_f : std_logic_vector(15 downto 0) := (others => '0');


    -- oscillator source (Source = Osc): 2-D triangle lattice, 640 x 540 virtual px, drifting
    signal s_ox  : unsigned(15 downto 0) := (others => '0');
    signal s_oy  : unsigned(15 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_oxs : unsigned(8 downto 0) := to_unsigned(102, 9);
    signal s_oys : unsigned(9 downto 0) := to_unsigned(121, 10);
    signal s_osum : unsigned(7 downto 0) := (others => '0');

    -- timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(9 downto 0) := (others => '0');
    signal zr_zc  : unsigned(9 downto 0) := (others => '0');
    signal zr_zone : std_logic := '0';
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);

    -- knobs: glided (Q3), mode, switches (latched per field)
    signal s_g2 : unsigned(12 downto 0) := to_unsigned(380 * 8, 13);
    signal s_g3 : unsigned(12 downto 0) := to_unsigned(0, 13);
    signal s_g4 : unsigned(12 downto 0) := to_unsigned(512 * 8, 13);
    signal s_g5 : unsigned(12 downto 0) := to_unsigned(230 * 8, 13);
    signal s_g6 : unsigned(12 downto 0) := to_unsigned(1023 * 8, 13);
    signal s_gp : unsigned(12 downto 0) := to_unsigned(680 * 8, 13);
    signal s_gm : unsigned(12 downto 0) := (others => '0');
    signal s_gd : signed(14 downto 0) := (others => '0');
    signal s_gr : unsigned(9 downto 0) := (others => '0');
    signal z_gp  : std_logic_vector(1 downto 0) := "00";
    signal z_gc  : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';
    signal s_mode : unsigned(2 downto 0) := (others => '0');
    signal c_wall, c_adap, c_cell, c_duo, c_osc : std_logic := '0';

    -- per-mode constants
    signal c_top, c_bot, c_snake, c_drag, c_sk, c_half, c_q4, c_cmt : std_logic := '0';
    signal c_tsel, c_bsel : unsigned(1 downto 0) := (others => '0');
    signal c_csn  : std_logic := '0';                 -- camera sign: '1' = bright thins the drawn element

    -- motion phases
    signal z_ph, z_ct, z_pa, z_pb : unsigned(15 downto 0) := (others => '0');
    signal z_drift : unsigned(29 downto 0) := (others => '0');

    -- per-field intermediates and results
    signal z_ez   : unsigned(10 downto 0) := (others => '0');
    signal z_zv   : unsigned(16 downto 0) := to_unsigned(65536, 17);
    signal z_lam  : unsigned(7 downto 0) := (others => '0');
    signal z_lneg : std_logic := '0';
    signal z_uh, z_ul : unsigned(23 downto 0) := (others => '0');
    signal z_e5   : signed(12 downto 0) := (others => '0');
    signal z_mean : unsigned(7 downto 0) := (others => '0');
    signal c_dU   : unsigned(15 downto 0) := to_unsigned(15534, 16);
    signal c_dV   : unsigned(16 downto 0) := to_unsigned(15534, 17);
    signal c_dUl  : unsigned(15 downto 0) := (others => '0');
    signal c_U0   : unsigned(29 downto 0) := (others => '0');
    signal c_V0   : unsigned(23 downto 0) := (others => '0');
    signal c_h8   : unsigned(10 downto 0) := (others => '0');
    signal c_P0   : unsigned(10 downto 0) := (others => '0');
    signal c_rr   : unsigned(10 downto 0) := (others => '0');
    signal c_sh0, c_sh1 : unsigned(3 downto 0) := (others => '0');
    signal c_m8   : unsigned(3 downto 0) := (others => '0');
    signal c_s5   : signed(4 downto 0) := (others => '0');
    signal c_ph8, c_ct8, c_fa8 : unsigned(7 downto 0) := (others => '0');
    signal c_k6s  : unsigned(4 downto 0) := (others => '1');
    signal c_KY, c_KU, c_KV : unsigned(9 downto 0) := to_unsigned(512, 10);   -- the constant colour of the mode
    signal c_BY, c_BU, c_BV : unsigned(9 downto 0) := to_unsigned(512, 10);   -- off-avid (box) colour

    -- field serial multiply: acc = a x b (18 iterations)
    signal f_a   : unsigned(33 downto 0) := (others => '0');
    signal f_b   : unsigned(16 downto 0) := (others => '0');
    signal f_acc : unsigned(33 downto 0) := (others => '0');
    signal z_sel : unsigned(2 downto 0) := (others => '0');
    signal z_ld : std_logic := '0';

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_wm1 : unsigned(11 downto 0) := to_unsigned(1919, 12);
    signal g_start : std_logic := '0';
    signal g_ssr : std_logic_vector(11 downto 0) := (others => '0');

    -- beam (stage 1) and its late copy (stage 10); line starts
    signal b_U, b_U2, l_U, s_Ul : unsigned(29 downto 0) := (others => '0');
    signal b_V, b_V2, l_V : unsigned(23 downto 0) := (others => '0');

    -- pixel path
    type t_p8 is array (2 to 4) of unsigned(7 downto 0);
    signal p_cx, p_cy, p_tile : t_p8 := (others => (others => '0'));
    signal p2_bx, p2_by, p3_fa : unsigned(7 downto 0) := (others => '0');
    signal p4_hi : std_logic := '0';
    signal p10_ed, p10_xd, p11_ed, p11_xd, p12_ed, p12_xd : unsigned(1 downto 0) := "00";
    signal p12_ek, p12_xk : std_logic := '1';
    signal p10_d16, p11_d16, p12_d16 : unsigned(15 downto 0) := (others => '0');
    signal p10_k, p11_k, p12_k : unsigned(1 downto 0) := "00";
    signal p10_g, p11_g : unsigned(3 downto 0) := (others => '0');
    signal p11_a, p11_b, p12_a, p12_b : unsigned(11 downto 0) := (others => '0');
    signal p11_sx, p11_sr : unsigned(7 downto 0) := (others => '0');
    signal p11_c16 : unsigned(15 downto 0) := (others => '0');
    signal p11_tile, p12_tile : unsigned(7 downto 0) := (others => '0');
    -- drawing
    signal q13_turn, q13_str, q13_stub : std_logic := '0';
    signal q13_ap, q13_bp : unsigned(11 downto 0) := (others => '0');
    signal q13_pe, q13_px : signed(12 downto 0) := (others => '0');
    signal q14_ab, q14_aa : unsigned(11 downto 0) := (others => '0');
    signal q14_dg : unsigned(12 downto 0) := (others => '0');
    signal q14_lh, q14_lv : signed(12 downto 0) := (others => '0');
    signal q14_dd : unsigned(11 downto 0) := (others => '0');
    signal q14_na : std_logic := '0';
    signal q14_turn, q14_str, q14_stub : std_logic := '0';
    signal q15_dh, q15_dv, q15_dd, q15_ds : unsigned(12 downto 0) := (others => '0');
    signal q15_turn, q15_ln : std_logic := '0';
    signal q14_pg : signed(12 downto 0) := (others => '0');
    signal q15_pg : unsigned(7 downto 0) := (others => '0');
    signal q16_d  : unsigned(12 downto 0) := (others => '0');
    signal q17_df : signed(13 downto 0) := (others => '0');
    type t_cv is array (19 to 23) of unsigned(3 downto 0);
    signal q_cov : t_cv := (others => (others => '0'));
    type t_kc is array (13 to 18) of unsigned(1 downto 0);
    signal q_k : t_kc := (others => "00");
    type t_dc is array (13 to 15) of unsigned(15 downto 0);
    signal q_d16 : t_dc := (others => (others => '0'));
    type t_tc is array (13 to 15) of unsigned(7 downto 0);
    signal q_tile : t_tc := (others => (others => '0'));
    -- weight
    signal w13_h, w14_h, w15_h : unsigned(11 downto 0) := (others => '0');
    signal w15_w : signed(14 downto 0) := (others => '0');
    signal w16_w : unsigned(11 downto 0) := (others => '0');
    -- colour, compose
    signal k16_d  : unsigned(29 downto 0) := (others => '0');
    signal k17_w, k18_s1, k18_s2, k18_g0 : unsigned(11 downto 0) := (others => '0');
    signal b15_br, b16_br, b17_br, b18_br : unsigned(4 downto 0) := to_unsigned(16, 5);
    signal k23_xy, k23_xu, k23_xv, k23_dy, k23_du, k23_dv : signed(11 downto 0) := (others => '0');
    signal k24_xy, k24_xu, k24_xv : signed(11 downto 0) := (others => '0');
    signal k24_py, k24_pu, k24_pv : signed(15 downto 0) := (others => '0');
    signal k25_y, k25_u, k25_v : signed(12 downto 0) := (others => '0');
    signal s_y26, s_u26, s_v26 : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- output conditioning
    signal s_y27a, s_u27a, s_v27a, s_y27b, s_u27b, s_v27b : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y27, s_u27, s_v27, s_y28, s_u28, s_v28 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_y29 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u29, s_v29 : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- s_gav_sr(k) = generated avid of the stage-(k+2) pixel: taps 0 .. 8 in fabric, 23 .. 31 from a ring delay
    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_gav_sr : t_bit_shift := (others => '0');
    type t_ar is array (0 to 255) of std_logic_vector(1 downto 0);
    signal ar : t_ar := (others => "00");
    attribute no_rw_check of ar : signal is true;
    signal a_rp : unsigned(7 downto 0) := (others => '0');
    signal a_q  : std_logic_vector(1 downto 0) := "00";
    type t_yr is array (0 to 255) of std_logic_vector(3 downto 0);
    signal yr : t_yr := (others => "1111");
    attribute no_rw_check of yr : signal is true;
    signal y_wp, y_rp : unsigned(7 downto 0) := (others => '0');
    signal y_q  : std_logic_vector(3 downto 0) := "1111";

begin

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    p_ar : process(clk)
    begin
        if rising_edge(clk) then
            a_q <= ar(to_integer(a_rp));
            ar(to_integer(y_wp)) <= '0' & g_avid;
            a_rp <= y_wp - 20;
        end if;
    end process p_ar;

    p_yr : process(clk)
    begin
        if rising_edge(clk) then
            y_q <= yr(to_integer(y_rp));
            yr(to_integer(y_wp)) <= '0' & data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            y_wp <= y_wp + 1;
            y_rp <= y_wp - (C_LAT - 2);
        end if;
    end process p_yr;

    p_lb : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_lb;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_top_q <= C_HB_TOP(to_integer(r_top_a));
            r_bot_q <= C_HB_BOT(to_integer(r_bot_a));
            r_ex_q  <= unsigned(C_HB_EXP2(to_integer(r_ex_a)));
            r_pal_q <= C_HB_PAL(to_integer(r_pal_a));
            r_cm_q  <= C_HB_CMT(to_integer(r_cm_a));
        end if;
    end process p_rom;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, per-field sequencer (one small operation per zone
    -- clock; the zone is quasi-static but timed at the pixel clock)
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_k1 : unsigned(9 downto 0);
        variable v_x  : unsigned(10 downto 0);
        variable v_y  : unsigned(11 downto 0);
        variable v_d  : signed(10 downto 0);
        variable v_g  : unsigned(9 downto 0);
        variable v_i  : integer range 0 to 7;
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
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
            elsif s_zc /= 1023 then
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
                c_wall <= registers_in(6)(0);
                c_adap <= registers_in(6)(1);
                c_cell <= registers_in(6)(2);
                c_duo  <= registers_in(6)(3);
                c_osc  <= registers_in(6)(4);
                case to_integer(s_xsr) is
                    when 4      => s_oxs <= to_unsigned(204, 9);
                    when 3      => s_oxs <= to_unsigned(153, 9);
                    when others => s_oxs <= to_unsigned(102, 9);
                end case;
                -- K1 Mode: equal eighths, a new zone is taken 8 counts inside it; the two ends always select
                v_k1 := unsigned(registers_in(0));
                if v_k1 < 8 then
                    s_mode <= "000";
                elsif v_k1 >= 1016 then
                    s_mode <= "111";
                elsif v_k1(6 downto 3) /= "0000" and v_k1(6 downto 3) /= "1111" then
                    s_mode <= v_k1(9 downto 7);
                end if;
                -- motion (per field): colour phase (9 s / cycle), comets, the adaptive field, drift (0.375 px per
                -- field at any zoom)
                z_ph <= z_ph + 121;
                z_ct <= z_ct + 614;
                z_pa <= z_pa + 37;
                z_pb <= z_pb + 23;
                z_drift <= z_drift + resize(shift_right(c_dU, 2), 30) + resize(shift_right(c_dU, 3), 30);
            end if;
            g_wm1 <= s_w - 1;
            s_oys <= f_oys(s_tid);

            -- shared glide (1/8 of the gap per field, +-2 deadband; +-4 on the camera): four clocks per
            -- channel, run from the zone start by its own phase / channel counters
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
                        if s_gd > 32 or s_gd < -32 or (z_gc /= 4 and (s_gd > 16 or s_gd < -16)) then
                            s_gd <= shift_right(s_gd, 3);
                        else
                            s_gd <= (others => '0');
                        end if;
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

            -- serial multiply slots: slot k loads at zc = 64 + 32 k (k = 0 .. 7), 18 iterations, captured at load + 29
            -- (from the registered zone counter).  Slot number decoded at load - 2, operands pre-muxed at load - 1.
            if s_zone = '1' and s_zc >= 63 and s_zc < 287 and s_zc(4 downto 0) = "11111" then
                z_sel <= resize(shift_right(s_zc - 63, 5), 3); z_ld <= '1';
            else
                z_ld <= '0';
            end if;
            if z_ld = '1' then
                f_acc <= (others => '0');
                case to_integer(z_sel) is
                    when 0      => f_a <= resize(z_zv, 34); f_b <= f_duc(s_tid);                               -- dU
                    when 1      => f_a <= resize(z_zv, 34); f_b <= f_dvc(s_tid);                               -- dV
                    when 2      =>                                                                             -- U half
                        if s_xsr = 4 then f_a <= to_unsigned(43690, 34); else f_a <= to_unsigned(58254, 34); end if;
                        f_b <= z_zv;
                    when 3      => f_a <= resize(c_dV, 34); f_b <= resize(z_lam, 17);                          -- lean / line
                    when 4      => f_a <= resize(z_zv & "0000000", 34); f_b <= resize(z_lam, 17);              -- lean origin
                    when 5      => f_a <= resize(s_g5(12 downto 3), 34);                                      -- flow
                                   f_b <= resize(to_unsigned(3584, 12) - shift_left(resize(z_ez, 12), 1), 17);
                    when others => f_a <= resize(s_csum(25 downto 2), 34); f_b <= resize(f_mr(s_tid), 17);    -- mean
                end case;
            else
                if f_b(0) = '1' then f_acc <= f_acc + f_a; end if;
                f_a <= f_a(32 downto 0) & '0';
                f_b <= '0' & f_b(16 downto 1);
            end if;
            zr_zone <= s_zone; zr_zc <= s_zc;
            if zr_zone = '1' and zr_zc >= 92 and zr_zc < 316 and zr_zc(4 downto 0) = "11100" then
                v_i := to_integer(shift_right(zr_zc - 92, 5)(2 downto 0));
                case v_i is
                    when 0 => c_dU <= resize(shift_right(f_acc, 16), 16);
                    when 1 => c_dV <= resize(shift_right(f_acc, 16), 17);
                    when 2 => z_uh <= resize(shift_right(f_acc, 8), 24);
                    when 3 => c_dUl <= resize(shift_right(f_acc, 8), 16);
                    when 4 => z_ul <= resize(shift_right(f_acc, 8), 24);
                    when 5 => z_e5 <= signed(resize(shift_right(f_acc, 10), 13)) + signed(resize(shift_left(resize(z_ez, 12), 1), 13)) - 256;
                    when others =>
                        if f_acc(33 downto 30) /= 0 then z_mean <= (others => '1'); else z_mean <= f_acc(29 downto 22); end if;
                end case;
            end if;

            -- the plain per-field laws
            if s_zone = '1' then
                case to_integer(s_zc) is
                    when 40 =>                                  -- P12: zoom 2^ez, ez = 1.5 (1023 - p12) (Q8)
                        v_x := resize(1023 - s_gp(12 downto 3), 11);
                        v_x := v_x + shift_right(v_x, 1);
                        if v_x < f_ezmin(s_tid) then z_ez <= f_ezmin(s_tid); else z_ez <= v_x; end if;
                        -- K4 lean: lambda = 0.375 (|k4 - 512| - 8), +-8 deadband
                        v_d := signed(resize(s_g4(12 downto 3), 11)) - 512;
                        if v_d < 0 then z_lneg <= '1'; v_d := -v_d; else z_lneg <= '0'; end if;
                        if v_d <= 8 then z_lam <= (others => '0');
                        else z_lam <= resize(shift_right(unsigned(v_d(9 downto 0)) - 8 + shift_left(unsigned(v_d(9 downto 0)) - 8, 1), 3), 8); end if;
                        -- per-mode constants (top pattern 0 serpentine 1 spiral 2 Moore; bottom 0 serp 1 ring 2 key)
                        c_top <= '0'; c_bot <= '0'; c_snake <= '0'; c_tsel <= "00"; c_bsel <= "00";
                        case to_integer(s_mode) is
                            when 1 => c_top <= '1'; c_tsel <= "10";
                            when 2 => c_top <= '1'; c_tsel <= "00"; c_bot <= '1'; c_bsel <= "00";
                            when 3 => c_top <= '1'; c_tsel <= "01"; c_bot <= '1'; c_bsel <= "01";
                            when 4 => c_bot <= '1'; c_bsel <= "10";
                            when 5 => c_bot <= '1'; c_bsel <= "00";
                            when 6 => c_snake <= '1';
                            when 7 => c_top <= '1'; c_tsel <= "10"; c_bot <= '1'; c_bsel <= "10";
                            when others => null;
                        end case;
                        -- the camera's sign: bright fattens the drawn element when it is lighter than its ground
                        if (c_wall = '0' and c_cell = '1' and c_duo = '0') or (c_cell = '0' and c_duo = '1') or
                           (c_wall = '1' and c_cell = '1' and c_duo = '1') then
                            c_csn <= '1';
                        else
                            c_csn <= '0';
                        end if;
                        -- the compose: X (no coverage) / Y (full); the palette side at half level (Spectrum wall
                        -- corridors) or a quarter tint (Duotone wall corridors); comets lift the palette side
                        c_sk <= c_wall or c_cell;
                        c_half <= c_wall and not c_cell and not c_duo;
                        c_q4 <= c_wall and not c_cell and c_duo;
                        c_cmt <= not c_duo or (not c_wall and not c_cell);
                        if c_duo = '1' then
                            c_BY <= unsigned(C_HB_PAPER(31 downto 22)); c_BU <= unsigned(C_HB_PAPER(21 downto 12)); c_BV <= unsigned(C_HB_PAPER(11 downto 2));
                            c_KY <= unsigned(C_HB_PAPER(31 downto 22)); c_KU <= unsigned(C_HB_PAPER(21 downto 12)); c_KV <= unsigned(C_HB_PAPER(11 downto 2));
                        else
                            c_BY <= unsigned(C_HB_GROUND(31 downto 22)); c_BU <= unsigned(C_HB_GROUND(21 downto 12)); c_BV <= unsigned(C_HB_GROUND(11 downto 2));
                            if c_wall = '1' then
                                c_KY <= unsigned(C_HB_PALE(31 downto 22)); c_KU <= unsigned(C_HB_PALE(21 downto 12)); c_KV <= unsigned(C_HB_PALE(11 downto 2));
                            else
                                c_KY <= unsigned(C_HB_GROUND(31 downto 22)); c_KU <= unsigned(C_HB_GROUND(21 downto 12)); c_KV <= unsigned(C_HB_GROUND(11 downto 2));
                            end if;
                        end if;
                        c_ph8 <= z_ph(15 downto 8); c_ct8 <= z_ct(15 downto 8);
                        c_fa8 <= z_pa(15 downto 8);
                        c_k6s <= s_g6(12 downto 8);
                        -- K2: line weight linear; walls thin over the first half of the travel (2-segment law)
                        v_g := s_g2(12 downto 3);
                        if c_wall = '0' then
                            v_y := shift_left(resize(v_g, 12), 1);
                        elsif v_g < 512 then
                            v_y := resize(shift_right(v_g, 1), 12);
                        else
                            v_y := 256 + shift_left(resize(v_g - 512, 12), 1) + resize(v_g - 512, 12) + resize(shift_right(v_g - 512, 1), 12);
                        end if;
                        if v_y > 2047 then c_P0 <= to_unsigned(2047, 11); else c_P0 <= v_y(10 downto 0); end if;
                        -- K3: chamfer 0 .. 1/2 cell (Dragon 1/4 .. 1/2)
                        c_rr <= resize(shift_left(resize(s_g3(12 downto 3), 12), 1), 11);
                    when 41 =>                                  -- 1/z and z mantissas from the exp2 table
                        r_ex_a <= 0 - z_ez(7 downto 0);
                    when 43 =>
                        if z_ez(7 downto 0) = 0 then z_zv <= shift_right(to_unsigned(65536, 17), to_integer(z_ez(10 downto 8)));
                        else z_zv <= shift_right(resize(r_ex_q, 17), to_integer(z_ez(10 downto 8))); end if;
                        r_ex_a <= z_ez(7 downto 0);
                    when 360 =>                                 -- the beam's start values; the cell size
                        if z_lneg = '1' then
                            c_U0 <= (to_unsigned(37, 30) sll 21) + z_drift - resize(z_uh, 30) - resize(z_ul, 30);
                        else
                            c_U0 <= (to_unsigned(37, 30) sll 21) + z_drift - resize(z_uh, 30) + resize(z_ul, 30);
                        end if;
                        c_V0 <= to_unsigned(10485760, 24) - resize(z_zv & "0000000", 24);
                        if c_dU(15 downto 4) > 1024 then c_h8 <= to_unsigned(1024, 11); else c_h8 <= resize(c_dU(15 downto 4), 11); end if;
                        -- K5 flow: 2^s5 x (16 + m4) / 16 (a shift-add mantissa)
                        c_m8 <= unsigned(z_e5(7 downto 4));
                        c_s5 <= resize(shift_right(z_e5, 8), 5);
                    when 361 =>
                        -- the coverage shifts: msb(h) - 3, h = h8 (order 8) or min(2 h8, 1024) (order 7)
                        c_sh0 <= to_unsigned(0, 4); c_sh1 <= to_unsigned(0, 4);
                        for b in 3 to 10 loop
                            if c_h8(b) = '1' then c_sh0 <= to_unsigned(b - 3, 4); end if;
                            if b < 10 and c_h8(b) = '1' then c_sh1 <= to_unsigned(b - 2, 4); end if;
                        end loop;
                        if c_h8(10 downto 9) /= "00" then c_sh1 <= to_unsigned(7, 4); end if;
                    when others => null;
                end case;
            end if;

            -- generated avid taps: 0 .. 8 in fabric, 22 .. C_LAT - 1 from the ring
            s_gav_sr(0) <= g_avid;
            for i in 1 to 8 loop s_gav_sr(i) <= s_gav_sr(i - 1); end loop;
            s_gav_sr(22) <= a_q(0);
            for i in 23 to C_LAT - 1 loop s_gav_sr(i) <= s_gav_sr(i - 1); end loop;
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
                g_cnt  <= (others => '0');
            elsif g_avid = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = g_wm1 or g_hsr = '1' then
                    g_avid <= '0';
                end if;
            end if;
            g_ssr <= g_ssr(10 downto 0) & g_start;
        end if;
    end process p_gavid;
    g_start <= '1' when (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') else '0';

    ---------------------------------------------------------------------------
    -- Source side: oscillator (2-D triangle lattice, drifting) or camera luma
    -- ((Y >> 2) - 16), averaged over 8-pixel cells, each cell slewed down the
    -- screen (one pole per line; the first line of a field loads; the state
    -- lives in the cell store), then slewed across by two one-pole filters
    -- (1/16 per pixel).  The camera term is (luma - the field mean) x K6, x 2
    -- for the Osc: AC-coupled, so a black (or flat) input is the K6 = 0 picture.
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_d : signed(12 downto 0);
        variable v_e : signed(12 downto 0);
        variable v_c : signed(10 downto 0);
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
            -- 3: state += (cell average x 16 - state) >> vsh  (the first line of the field loads)
            v_d := signed(resize(s_sum8 & '0', 13)) - signed(resize(s_old, 13));
            case to_integer(f_vsh(s_tid)) is
                when 2      => v_d := signed(resize(s_old, 13)) + shift_right(v_d, 2);
                when 3      => v_d := signed(resize(s_old, 13)) + shift_right(v_d, 3);
                when others => v_d := signed(resize(s_old, 13)) + shift_right(v_d, 4);
            end case;
            if s_cf1 = '1' then s_new <= s_sum8 & '0'; else s_new <= unsigned(v_d(11 downto 0)); end if;
            s_wcell <= s_fcell;
            s_f2    <= s_f1;
            -- 4: write; the field sum of the cell states (8-bit) for the mean
            s_lb_we <= s_f2;
            s_lb_wa <= s_wcell;
            s_lb_wd <= "0000" & std_logic_vector(s_new);
            if s_zone = '1' and s_zc = 600 then
                s_csum <= (others => '0');
            elsif s_f2 = '1' then
                s_csum <= s_csum + resize(s_new(11 downto 4), 26);
            end if;

            -- pixel side: the cell stream (the line above's state; on the first line the latest cell sum), two
            -- slews across, minus the field mean, x K6 (5 bits)
            if s_cfirst = '1' then s_lv <= s_sum8 & '0'; else s_lv <= unsigned(s_lb_q(11 downto 0)); end if;
            v_e  := signed(resize(s_lv, 13)) - signed(resize(s_h1, 13));
            v_e  := signed(resize(s_h1, 13)) + shift_right(v_e, 4);
            s_h1 <= unsigned(v_e(11 downto 0));
            v_e  := signed(resize(s_h1, 13)) - signed(resize(s_h2, 13));
            v_e  := signed(resize(s_h2, 13)) + shift_right(v_e, 4);
            s_h2 <= unsigned(v_e(11 downto 0));
            s_ld <= signed(resize(s_h2(11 downto 4), 9)) - signed(resize(z_mean, 9));
            s_lk <= s_ld * signed('0' & c_k6s);
            v_c := resize(shift_right(s_lk, 5), 11);
            if c_osc = '1' then v_c := shift_left(v_c, 1); end if;
            if v_c > 255 then v_c := to_signed(255, 11); elsif v_c < -255 then v_c := to_signed(-255, 11); end if;
            s_lcr <= v_c(9 downto 0);
            if c_csn = '1' then s_lcs <= -s_lcr; else s_lcs <= s_lcr; end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- Beam: U (tile units Q24, 6 tile bits) per pixel, V (Q24, wraps) per
    -- line; the line start moves by the lean; a copy runs 9 clocks later
    -- (stage 10)
    ---------------------------------------------------------------------------
    p_beam : process(clk)
    begin
        if rising_edge(clk) then
            if s_zone = '1' and s_zc = 380 then
                l_U <= c_U0; l_V <= c_V0;
            elsif g_start = '1' then
                b_U <= l_U; b_V <= l_V; s_Ul <= l_U;
                if z_lneg = '1' then l_U <= l_U - resize(c_dUl, 30); else l_U <= l_U + resize(c_dUl, 30); end if;
                l_V <= l_V + resize(c_dV, 24);
            elsif g_avid = '1' then
                b_U <= b_U + resize(c_dU, 30);
            end if;
            if g_ssr(8) = '1' then
                b_U2 <= s_Ul; b_V2 <= b_V;
            elsif s_gav_sr(8) = '1' then
                b_U2 <= b_U2 + resize(c_dU, 30);
            end if;
        end if;
    end process p_beam;

    ---------------------------------------------------------------------------
    -- Pixel path
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_vf  : unsigned(23 downto 0);
        variable v_off : signed(9 downto 0);
        variable v_k   : unsigned(1 downto 0);
        variable v_st  : unsigned(2 downto 0);
        variable v_g   : unsigned(3 downto 0);
        variable v_tt  : unsigned(8 downto 0);
        variable v_kk  : unsigned(1 downto 0);
        variable v_tE, v_tX, v_sb : unsigned(2 downto 0);
        variable v_ed, v_xd : unsigned(1 downto 0);
        variable v_eF, v_xF : std_logic;
        variable v_d   : unsigned(15 downto 0);
        variable v_cx, v_cy : unsigned(7 downto 0);
        variable v_u16 : unsigned(15 downto 0);
        variable v_m   : unsigned(3 downto 0);
        variable v_f, v_ev, v_fx, v_lx : std_logic;
        variable v_x, v_r, v_n1 : unsigned(7 downto 0);
        variable v_tn, v_str, v_stb, v_hE, v_vN, v_sw : std_logic;
        variable v_sd  : unsigned(1 downto 0);
        variable v_a, v_b, v_t : unsigned(11 downto 0);
        variable v_s13 : signed(12 downto 0);
        variable v_s14 : signed(13 downto 0);
        variable v_u13 : unsigned(12 downto 0);
        variable v_dd  : unsigned(12 downto 0);
        variable v_sh  : integer range 0 to 15;
        variable v_cv  : signed(21 downto 0);
        variable v_h   : unsigned(13 downto 0);
        variable v_w   : signed(14 downto 0);
        variable v_tw  : signed(18 downto 0);
        variable v_pY, v_pU, v_pV : signed(11 downto 0);
        variable v_sY, v_sU, v_sV, v_kY, v_kU, v_kV : signed(11 downto 0);
        variable v_u8 : unsigned(7 downto 0);
        variable v_d28 : unsigned(27 downto 0);
        variable v_w12, v_m0, v_m1, v_m2, v_m3 : unsigned(11 downto 0);
        variable v_bri : signed(9 downto 0);
        variable v_cb : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            -- 2: cell coordinates (y up); the block coordinates at the adaptive block level
            v_vf := not b_V;
            p_cx(2) <= b_U(23 downto 16);
            p_cy(2) <= v_vf(23 downto 16);
            p2_bx <= b_U(28 downto 21); p2_by <= resize(v_vf(23 downto 21), 8);
            for i in 3 to 4 loop p_cx(i) <= p_cx(i - 1); p_cy(i) <= p_cy(i - 1); end loop;
            -- 3: two planar waves over the blocks, drifting
            p3_fa <= p2_bx + shift_left(p2_bx, 2) + shift_left(p2_bx, 4) + p2_by + shift_left(p2_by, 2) + shift_left(p2_by, 3) + shift_left(p2_by, 5) + c_fa8;
            -- 4: the wave's level; the top pattern's address (5 ROM, 6 fabric)
            if f_tri8(p3_fa) >= 160 then p4_hi <= '1'; else p4_hi <= '0'; end if;
            r_top_a <= c_tsel & p_cx(3)(5 downto 3) & p_cy(3)(5 downto 3);
            r_top_f <= r_top_q; r_top_f2 <= r_top_f;   -- (the tile's level 1 .. 3 = levels 3 .. 5: used at stage 8)
            -- 5: the block's coarsening k (order 8 - k), the level at which the piece is taken
            v_k := "00";
            if c_adap = '1' and p4_hi = '1' then v_k := "01"; end if;
            tv_k(0) <= v_k;
            if c_bot = '1' then tv_g(0) <= 6 - resize(v_k, 4); else tv_g(0) <= 8 - resize(v_k, 4); end if;
            tv_st(0) <= "000"; tv_cx(0) <= p_cx(4); tv_cy(0) <= p_cy(4);
            tv_d16(0) <= (others => '0'); tv_eF(0) <= '0'; tv_xF(0) <= '0'; tv_E(0) <= "00"; tv_X(0) <= "00";
            tv_sb(0) <= "000";

            -- 6 .. 9: the transducer, levels 2i - 1 and 2i at stage 5 + i
            for i in 1 to 4 loop
                v_st := tv_st(i - 1); v_d := tv_d16(i - 1); v_g := tv_g(i - 1);
                v_tE := '0' & tv_E(i - 1); v_tX := '0' & tv_X(i - 1); v_eF := tv_eF(i - 1); v_xF := tv_xF(i - 1);
                v_sb := tv_sb(i - 1);
                for h in 0 to 1 loop
                    v_tt := f_tt3(v_st & tv_cx(i - 1)(9 - 2 * i - h) & tv_cy(i - 1)(9 - 2 * i - h));
                    v_kk := v_tt(5 downto 4);
                    if 2 * i - 1 + h <= 2 then
                        -- levels 1, 2 address the 4 x 4 tiles inside the 8-bit cell index: not part of the curve
                        null;
                    elsif c_top = '1' and 2 * i - 1 + h = 5 then
                        -- the 8 x 8 block path replaces the tile's levels 1 .. 3
                        v_st := unsigned(r_top_f2(9 downto 7));
                        v_d := "0000" & unsigned(r_top_f2(15 downto 10)) & "000000";
                        v_tE := '0' & unsigned(r_top_f2(6 downto 5)); v_eF := '1';
                        v_tX := '0' & unsigned(r_top_f2(4 downto 3)); v_xF := '1';
                    elsif c_top = '0' or 2 * i - 1 + h > 5 then
                        v_d(17 - 2 * (2 * i - 1 + h) downto 16 - 2 * (2 * i - 1 + h)) := v_kk;
                        if 2 * i - 1 + h <= v_g then
                            if v_kk /= "00" then v_tE := '0' & v_tt(3 downto 2); v_eF := '1'; end if;
                            if v_kk /= "11" then v_tX := '0' & v_tt(1 downto 0); v_xF := '1'; end if;
                        end if;
                        if v_g = 2 * i - 1 + h then v_sb := v_tt(8 downto 6); end if;
                        v_st := v_tt(8 downto 6);
                    else
                        v_st := v_tt(8 downto 6);
                    end if;
                end loop;
                tv_st(i) <= v_st; tv_d16(i) <= v_d; tv_E(i) <= v_tE(1 downto 0); tv_X(i) <= v_tX(1 downto 0);
                tv_eF(i) <= v_eF; tv_xF(i) <= v_xF; tv_sb(i) <= v_sb;
                tv_cx(i) <= tv_cx(i - 1); tv_cy(i) <= tv_cy(i - 1);
                tv_k(i) <= tv_k(i - 1); tv_g(i) <= tv_g(i - 1);
            end loop;
            -- 9: the bottom pattern's address (10 ROM, 11 fabric): block state, the cell's place in the 4 x 4 block
            case to_integer(tv_g(3)) is
                when 4      => r_bot_a <= c_bsel & tv_sb(3) & tv_cx(3)(3 downto 2) & tv_cy(3)(3 downto 2);
                when 5      => r_bot_a <= c_bsel & tv_sb(3) & tv_cx(3)(2 downto 1) & tv_cy(3)(2 downto 1);
                when others => r_bot_a <= c_bsel & tv_sb(3) & tv_cx(3)(1 downto 0) & tv_cy(3)(1 downto 0);
            end case;
            r_bot_f <= r_bot_q;

            -- 10: directions (dir2: 0 E 1 N 2 W 3 S; the entry points back; the tile's start / end: west / east)
            if tv_eF(4) = '1' then p10_ed <= tv_E(4) + 2; else p10_ed <= "10"; end if;
            if tv_xF(4) = '1' then p10_xd <= tv_X(4); else p10_xd <= "00"; end if;
            case to_integer(tv_g(4)) is
                when 4      => p10_d16 <= tv_d16(4) and x"FF00";
                when 5      => p10_d16 <= tv_d16(4) and x"FFC0";
                when 6      => p10_d16 <= tv_d16(4) and x"FFF0";
                when 7      => p10_d16 <= tv_d16(4) and x"FFFC";
                when others => p10_d16 <= tv_d16(4);
            end case;
            p10_k <= tv_k(4); p10_g <= tv_g(4);
            -- 11: local coordinates (Q12) at order 8 - k; the Snake's column and row
            v_vf := not b_V2;
            v_cx := b_U2(23 downto 16); v_cy := v_vf(23 downto 16);
            if p10_k(0) = '0' then p11_a <= b_U2(15 downto 4); p11_b <= v_vf(15 downto 4); p11_sx <= "00" & v_cx(5 downto 0); p11_sr <= "00" & v_cy(5 downto 0);
            else p11_a <= b_U2(16 downto 5); p11_b <= v_vf(16 downto 5); p11_sx <= "000" & v_cx(5 downto 1); p11_sr <= "000" & v_cy(5 downto 1); end if;
            p11_c16 <= v_cx & v_cy;
            -- the tile index along the chain (64 x 64-cell tiles), rows offset by 5 tiles in colour
            case v_vf(23 downto 22) is
                when "00"   => p11_tile <= b_U2(29 downto 22);
                when "01"   => p11_tile <= b_U2(29 downto 22) + 5;
                when "10"   => p11_tile <= b_U2(29 downto 22) + 10;
                when others => p11_tile <= b_U2(29 downto 22) + 15;
            end case;
            p11_ed <= p10_ed; p11_xd <= p10_xd; p11_d16 <= p10_d16; p11_k <= p10_k; p11_g <= p10_g;
            -- 12: the piece: the bottom pattern's directions (and its cell index in d); the Snake; the Dragon's turn
            p12_a <= p11_a; p12_b <= p11_b; p12_k <= p11_k; p12_tile <= p11_tile;
            p12_ed <= p11_ed; p12_xd <= p11_xd; p12_ek <= '1'; p12_xk <= '1';
            p12_d16 <= p11_d16;
            if c_bot = '1' then
                if r_bot_f(1) = '0' then p12_ed <= unsigned(r_bot_f(5 downto 4)); end if;
                if r_bot_f(0) = '0' then p12_xd <= unsigned(r_bot_f(3 downto 2)); end if;
                v_d := p11_d16;
                case to_integer(p11_g) is
                    when 4      => v_d(7 downto 4) := unsigned(r_bot_f(9 downto 6));
                    when 5      => v_d(5 downto 2) := unsigned(r_bot_f(9 downto 6));
                    when others => v_d(3 downto 0) := unsigned(r_bot_f(9 downto 6));
                end case;
                p12_d16 <= v_d;
            end if;
            if c_snake = '1' then
                if p11_k(0) = '0' then v_n1 := x"3F"; else v_n1 := x"1F"; end if;
                v_x := p11_sx; v_r := p11_sr; v_ev := not v_r(0);
                if v_ev = '1' then
                    if v_x = 0 then v_fx := '1'; else v_fx := '0'; end if;
                    if v_x = v_n1 then v_lx := '1'; else v_lx := '0'; end if;
                else
                    if v_x = v_n1 then v_fx := '1'; else v_fx := '0'; end if;
                    if v_x = 0 then v_lx := '1'; else v_lx := '0'; end if;
                end if;
                if v_fx = '1' then p12_ed <= "11"; elsif v_ev = '1' then p12_ed <= "10"; else p12_ed <= "00"; end if;
                if v_lx = '1' then p12_xd <= "01"; elsif v_ev = '1' then p12_xd <= "00"; else p12_xd <= "10"; end if;
                if v_ev = '0' then v_x := v_n1 - v_x; end if;
                if p11_k(0) = '0' then p12_d16 <= "0000" & v_r(5 downto 0) & v_x(5 downto 0); else p12_d16 <= "0000" & v_r(4 downto 0) & v_x(4 downto 0) & "00"; end if;
            end if;

            -- 13: the piece's kind; the canonical frame (a turn toward +a, +b; a straight run / stub along +a)
            v_tn := '0'; v_str := '0'; v_stb := '0';
            if p12_ek = '1' and p12_xk = '1' then
                if (p12_ed(0) xor p12_xd(0)) = '1' then v_tn := '1'; else v_str := '1'; end if;
            elsif (p12_ek xor p12_xk) = '1' then
                v_stb := '1';
            end if;
            if p12_ek = '1' then v_sd := p12_ed; else v_sd := p12_xd; end if;
            if v_tn = '1' then
                if p12_ed = "00" or p12_xd = "00" then v_hE := '1'; else v_hE := '0'; end if;
                if p12_ed = "01" or p12_xd = "01" then v_vN := '1'; else v_vN := '0'; end if;
            elsif v_stb = '1' then
                if v_sd = "10" then v_hE := '0'; else v_hE := '1'; end if;
                if v_sd = "11" then v_vN := '0'; else v_vN := '1'; end if;
            else
                v_hE := '1'; v_vN := '1';
            end if;
            v_sw := (v_str and p12_ed(0)) or (v_stb and v_sd(0));
            if v_hE = '1' then v_a := p12_a; else v_a := 4095 - p12_a; end if;
            if v_vN = '1' then v_b := p12_b; else v_b := 4095 - p12_b; end if;
            if v_sw = '1' then q13_ap <= v_b; q13_bp <= v_a; else q13_ap <= v_a; q13_bp <= v_b; end if;
            q13_turn <= v_tn; q13_str <= v_str; q13_stub <= v_stb;
            -- progress inputs: the cell point along the entry / exit directions
            case to_integer(p12_ed) is
                when 0      => v_s13 := signed(resize(p12_a, 13)) - 2048;
                when 1      => v_s13 := signed(resize(p12_b, 13)) - 2048;
                when 2      => v_s13 := to_signed(2048, 13) - signed(resize(p12_a, 13));
                when others => v_s13 := to_signed(2048, 13) - signed(resize(p12_b, 13));
            end case;
            if p12_ek = '1' then q13_pe <= v_s13; else q13_pe <= (others => '0'); end if;
            case to_integer(p12_xd) is
                when 0      => v_s13 := signed(resize(p12_a, 13)) - 2048;
                when 1      => v_s13 := signed(resize(p12_b, 13)) - 2048;
                when 2      => v_s13 := to_signed(2048, 13) - signed(resize(p12_a, 13));
                when others => v_s13 := to_signed(2048, 13) - signed(resize(p12_b, 13));
            end case;
            if p12_xk = '1' then q13_px <= v_s13; else q13_px <= (others => '0'); end if;
            q_k(13) <= p12_k; q_d16(13) <= p12_d16; q_tile(13) <= p12_tile;
            for i in 14 to 18 loop q_k(i) <= q_k(i - 1); end loop;
            for i in 14 to 15 loop q_d16(i) <= q_d16(i - 1); q_tile(i) <= q_tile(i - 1); end loop;
            -- 14: |b - 1/2|, |a - 1/2|, the legs' ends, the chamfer's diagonal; progress (straight: 1/2 + exit;
            --     otherwise a mitre between the legs; flat in Cell and Dragon)
            v_s14 := signed(resize(q13_bp, 14)) - 2048; q14_ab <= resize(f_abs(v_s14), 12);
            v_s14 := signed(resize(q13_ap, 14)) - 2048; q14_aa <= resize(f_abs(v_s14), 12);
            if v_s14 < 0 then q14_na <= '1'; else q14_na <= '0'; end if;
            q14_lh <= signed(resize(c_rr, 13)) + 2048 - signed(resize(q13_ap, 13));
            q14_lv <= signed(resize(c_rr, 13)) + 2048 - signed(resize(q13_bp, 13));
            v_s14 := signed(resize(q13_ap, 14)) + signed(resize(q13_bp, 14)) - 4096 - signed(resize(c_rr, 14));
            q14_dg <= resize(f_abs(v_s14), 13);
            v_s14 := signed(resize(q13_ap, 14)) - signed(resize(q13_bp, 14));
            q14_dd <= resize(f_abs(v_s14), 12);
            q14_turn <= q13_turn; q14_str <= q13_str; q14_stub <= q13_stub;
            if c_cell = '1' then q14_pg <= (others => '0');
            elsif q13_str = '1' then q14_pg <= q13_px + 2048;
            elsif q13_pe > q13_px then q14_pg <= to_signed(2048, 13) - q13_pe;
            else q14_pg <= q13_px + 2048; end if;
            -- 15: leg distances (square ends at the chamfer), the chamfer's distance (x 0.6875 in its segment),
            --     the straight / stub distance; prog8
            if q14_lh <= 0 then q15_dh <= resize(q14_ab, 13);
            elsif q14_lh > signed(resize(q14_ab, 13)) then q15_dh <= unsigned(q14_lh);
            else q15_dh <= resize(q14_ab, 13); end if;
            if q14_lv <= 0 then q15_dv <= resize(q14_aa, 13);
            elsif q14_lv > signed(resize(q14_aa, 13)) then q15_dv <= unsigned(q14_lv);
            else q15_dv <= resize(q14_aa, 13); end if;
            if c_rr /= 0 and resize(q14_dd, 13) <= resize(c_rr, 13) + resize(shift_right(c_rr, 1), 13) then
                q15_dd <= shift_right(q14_dg, 1) + shift_right(q14_dg, 3) + shift_right(q14_dg, 4);
            else
                q15_dd <= to_unsigned(8191, 13);
            end if;
            if q14_str = '1' or q14_na = '0' then q15_ds <= resize(q14_ab, 13);
            elsif q14_aa > q14_ab then q15_ds <= resize(q14_aa, 13);
            else q15_ds <= resize(q14_ab, 13); end if;
            q15_turn <= q14_turn; q15_ln <= q14_str or q14_stub;
            if q14_pg < 0 then q15_pg <= (others => '0');
            elsif q14_pg > 4095 then q15_pg <= (others => '1');
            else q15_pg <= unsigned(q14_pg(11 downto 4)); end if;
            -- 16: the piece's distance
            if q15_turn = '1' then
                v_dd := q15_dh;
                if q15_dv < v_dd then v_dd := q15_dv; end if;
                if q15_dd < v_dd then v_dd := q15_dd; end if;
                q16_d <= v_dd;
            elsif q15_ln = '1' then
                q16_d <= q15_ds;
            else
                q16_d <= to_unsigned(8191, 13);
            end if;
            -- 17: wall = the iso-line half a cell out; w - D
            if c_wall = '1' then
                v_s14 := signed(resize(q16_d, 14)) - 2048;
                v_u13 := resize(f_abs(v_s14), 13);
            else
                v_u13 := q16_d;
            end if;
            q17_df <= signed(resize(w16_w, 14)) - signed(resize(v_u13, 14));
            -- 18: coverage 8 + (w - D) / (one pixel / 8, rounded to a power of 2), 0 .. 15
            if q_k(17)(0) = '0' then v_sh := to_integer(c_sh0); else v_sh := to_integer(c_sh1); end if;
            v_s14 := shift_right(q17_df, v_sh) + 8;
            if v_s14 < 0 then q_cov(19) <= (others => '0');
            elsif v_s14 > 15 then q_cov(19) <= (others => '1');
            else q_cov(19) <= unsigned(v_s14(3 downto 0)); end if;
            -- q_cov(i) = the stage-(i - 1) coverage; stage 19 applies the camera brightness (cov x bri / 16)
            v_cb := q_cov(19) * b18_br;
            q_cov(20) <= v_cb(7 downto 4);
            for i in 21 to 23 loop q_cov(i) <= q_cov(i - 1); end loop;

            -- weight (stages 13 .. 16): h = 1 px of the cell (x 2^k), clamp(K2 + camera x (1/2 cell - 2h) x 2.5, h,
            -- 1/2 cell - h)
            v_h := shift_left(resize(c_h8, 14), to_integer(p12_k));
            if v_h > 1024 then w13_h <= to_unsigned(1024, 12); else w13_h <= v_h(11 downto 0); end if;
            w14_h <= w13_h;
            w15_w <= signed(resize(c_P0, 15)) + shift_left(resize(s_lcs, 15), 5); w15_h <= w14_h;
            -- v0.1.1: the camera also scales the coverage (dark picture areas sink toward the ground)
            v_bri := shift_right(s_lcs, 2) + 16;
            if c_csn = '1' or v_bri > 16 then b15_br <= to_unsigned(16, 5);
            elsif v_bri < 4 then b15_br <= to_unsigned(4, 5);
            else b15_br <= unsigned(v_bri(4 downto 0)); end if;
            b16_br <= b15_br; b17_br <= b16_br; b18_br <= b17_br;
            if w15_w < signed(resize(w15_h, 15)) then w16_w <= w15_h;
            elsif w15_w > to_signed(2048, 15) - signed(resize(w15_h, 15)) then w16_w <= to_unsigned(2048, 12) - w15_h;
            else w16_w <= unsigned(w15_w(11 downto 0)); end if;

            -- colour: 16 the position (tile, d, the progress below the order's bits; Dragon (tile, x) + y / 2),
            -- 17 the window for the flow multiply, 18 partial products, 19 palette / comet addresses (20 ROM, 21 fabric)
            v_d28 := q_tile(15) & q_d16(15)(11 downto 0) & x"00";
            if q_k(15)(0) = '0' then k16_d <= resize(v_d28, 30) or resize(q15_pg, 30);
            else k16_d <= resize(v_d28, 30) or shift_left(resize(q15_pg, 30), 2); end if;
            k17_w <= resize(shift_right(k16_d, 16 - to_integer(c_s5)), 12);
            if c_m8(3) = '1' then v_m3 := shift_left(k17_w, 3); else v_m3 := (others => '0'); end if;
            if c_m8(2) = '1' then v_m2 := shift_left(k17_w, 2); else v_m2 := (others => '0'); end if;
            if c_m8(1) = '1' then v_m1 := shift_left(k17_w, 1); else v_m1 := (others => '0'); end if;
            if c_m8(0) = '1' then k18_g0 <= k17_w; else k18_g0 <= (others => '0'); end if;
            k18_s1 <= shift_left(k17_w, 4) + v_m3;
            k18_s2 <= v_m2 + v_m1;
            v_w12 := k18_s1 + k18_s2;
            v_m0 := v_w12 + (k18_g0 + (c_ph8 & "0000"));
            v_u8 := v_m0(11 downto 4);
            if c_duo = '0' then r_pal_a <= '0' & c_half & v_u8;
            elsif c_cell = '1' then r_pal_a <= "110" & v_u8(7) & "000000";
            else r_pal_a <= "10" & c_wall & v_u8(7) & "000000"; end if;
            v_m0 := v_w12 + (k18_g0 - ("00" & c_ct8 & "00"));
            r_cm_a <= v_m0(9 downto 2);
            r_pal_f <= r_pal_q; r_cm_f <= r_cm_q;

            -- 22: the palette side S (tints come precomputed from the ROM; comets lift its luma) and the constant
            --     side K (Duotone walls: the dark ink, picked by the ROM word's ink bit)
            v_sY := signed(resize(unsigned(r_pal_f(31 downto 22)), 12));
            v_sU := signed(resize(unsigned(r_pal_f(21 downto 12)), 12));
            v_sV := signed(resize(unsigned(r_pal_f(11 downto 2)), 12));
            if c_cmt = '1' then v_sY := v_sY + signed(resize(unsigned(r_cm_f(15 downto 10)), 12)); end if;
            if c_duo = '1' and c_wall = '1' then
                if r_pal_f(0) = '0' then
                    v_kY := signed(resize(unsigned(C_HB_DARKA(31 downto 22)), 12)); v_kU := signed(resize(unsigned(C_HB_DARKA(21 downto 12)), 12)); v_kV := signed(resize(unsigned(C_HB_DARKA(11 downto 2)), 12));
                else
                    v_kY := signed(resize(unsigned(C_HB_DARKB(31 downto 22)), 12)); v_kU := signed(resize(unsigned(C_HB_DARKB(21 downto 12)), 12)); v_kV := signed(resize(unsigned(C_HB_DARKB(11 downto 2)), 12));
                end if;
            else
                v_kY := signed(resize(c_KY, 12)); v_kU := signed(resize(c_KU, 12)); v_kV := signed(resize(c_KV, 12));
            end if;
            -- X (no coverage) and Y - X
            if c_sk = '1' then
                k23_xy <= v_sY; k23_xu <= v_sU; k23_xv <= v_sV;
                k23_dy <= v_kY - v_sY; k23_du <= v_kU - v_sU; k23_dv <= v_kV - v_sV;
            else
                k23_xy <= v_kY; k23_xu <= v_kU; k23_xv <= v_kV;
                k23_dy <= v_sY - v_kY; k23_du <= v_sU - v_kU; k23_dv <= v_sV - v_kV;
            end if;
            -- 23: (Y - X) x coverage; 24: X + that / 16; 25: clamp, the off-avid colour outside the generated avid
            k24_py <= resize(k23_dy * signed('0' & q_cov(23)), 16);
            k24_pu <= resize(k23_du * signed('0' & q_cov(23)), 16);
            k24_pv <= resize(k23_dv * signed('0' & q_cov(23)), 16);
            k24_xy <= k23_xy; k24_xu <= k23_xu; k24_xv <= k23_xv;
            k25_y <= resize(k24_xy, 13) + resize(shift_right(k24_py, 4), 13);
            k25_u <= resize(k24_xu, 13) + resize(shift_right(k24_pu, 4), 13);
            k25_v <= resize(k24_xv, 13) + resize(shift_right(k24_pv, 4), 13);
            if s_gav_sr(22) = '0' then
                s_y26 <= c_BY; s_u26 <= c_BU; s_v26 <= c_BV;
            else
                if k25_y < 64 then s_y26 <= to_unsigned(64, 10);
                elsif k25_y > 940 then s_y26 <= to_unsigned(940, 10);
                else s_y26 <= unsigned(k25_y(9 downto 0)); end if;
                if k25_u < 0 then s_u26 <= (others => '0');
                elsif k25_u > 1023 then s_u26 <= (others => '1');
                else s_u26 <= unsigned(k25_u(9 downto 0)); end if;
                if k25_v < 0 then s_v26 <= (others => '0');
                elsif k25_v > 1023 then s_v26 <= (others => '1');
                else s_v26 <= unsigned(k25_v(9 downto 0)); end if;
            end if;
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- Output conditioning: [1 2 1]/4 on Y, U and V (the HD HDMI bar fix; the
    -- off-avid colour feeds the taps outside the generated avid), luma scaled
    -- toward black (y - d/8 - d/16), the blanking gate.  Input = stage 25.
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s  : unsigned(11 downto 0);
        variable v_dl : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_y27a <= s_y26; s_u27a <= s_u26; s_v27a <= s_v26;
            s_y27b <= s_y27a; s_u27b <= s_u27a; s_v27b <= s_v27a;
            -- 27: [1 2 1]
            v_s := resize(s_y26, 12) + shift_left(resize(s_y27a, 12), 1) + resize(s_y27b, 12); s_y27 <= v_s(11 downto 2);
            v_s := resize(s_u26, 12) + shift_left(resize(s_u27a, 12), 1) + resize(s_u27b, 12); s_u27 <= v_s(11 downto 2);
            v_s := resize(s_v26, 12) + shift_left(resize(s_v27a, 12), 1) + resize(s_v27b, 12); s_v27 <= v_s(11 downto 2);
            -- 28: luma toward black
            if s_y27 > 64 then v_dl := s_y27 - 64; else v_dl := (others => '0'); end if;
            s_y28 <= s_y27 - shift_right(v_dl, 3) - shift_right(v_dl, 4);
            s_u28 <= s_u27; s_v28 <= s_v27;
            -- 29: blanking gate
            if s_gav_sr(C_LAT - 2) = '1' then
                s_y29 <= s_y28; s_u29 <= s_u28; s_v29 <= s_v28;
            else
                s_y29 <= to_unsigned(64, 10); s_u29 <= to_unsigned(512, 10); s_v29 <= to_unsigned(512, 10);
            end if;
        end if;
    end process p_out;


    s_io_align_in.y       <= std_logic_vector(s_y29);
    s_io_align_in.u       <= std_logic_vector(s_u29);
    s_io_align_in.v       <= std_logic_vector(s_v29);
    s_io_align_in.hsync_n <= y_q(0);
    s_io_align_in.vsync_n <= y_q(1);
    s_io_align_in.field_n <= y_q(2);
    s_io_align_in.avid    <= s_gav_sr(C_LAT - 1);

    -- IO-align pad: video and syncs delayed together, so only the total
    -- latency changes (27 -> 28).
    p_io_align_pad : process(clk)
    begin
        if rising_edge(clk) then
            s_io_align_pad(0) <= s_io_align_in;
        end if;
    end process p_io_align_pad;

    data_out <= s_io_align_pad(0);

end architecture hilbert;
