-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Citadel v0.1.0 -- Heirloom photo set 2, program 8, rebuilt from the photo WIN_20220409_02_13_40.
--
-- The photo: a glitching hot-pink / orange brick pyramid of nested diamond rings on black, a striped
-- pink wall at the left, pink scan bars at the upper right, zigzag-striped clouds with black holes in
-- purple halos, a grey glow off the pyramid's upper flanks and a striped comb along the bottom.  Every
-- glitch is a clean, steerable element: whole-band zigzags, rolling bars, a tidy brick mosaic.  The 4:3
-- photo is the centre 1440 x 1080 of the 1920 x 1080 canvas; the sides continue the layout.
--
--   pyramid  d = |x - 960| + K(y) (Terrace: max), K = 516/504 (576 - y) above the widest row and
--            516/384 (y - 576) below; core d < S (P12), skirt d < 2.2 S on the lower half, a grey glow
--            ramp outside the upper flanks
--   rings    the same field in ring units (pitch 63 px at K1 50 %) + ring travel + the camera BEND;
--            ring index -> base level, outline = the first 30 % of each ring (two levels up)
--   bricks   a sample-and-hold mosaic: 24.3 x 8.1 px at K2 50 %, odd rows staggered half a brick; each
--            brick takes its top-left pixel's value (ring level + a row-offset hash level + outline -
--            camera TONE + the palette LFO) on its first line and holds it through a line store
--   stripes  a 24.3 px x phase: the wall (latched per stripe), the comb, and the clouds (a triangle
--            zigzag per line, K4)
--   clouds   F = three soft blobs max(0, W - u^2 - v^2) + the camera BEND: cloud, a blue-gapped fringe,
--            a purple halo, a black hole
--   bars     a 512-line table of bars 4..19 lines thick, rolling, right of a sloping edge at the top
--
--   K1  Rings    ring pitch 0.4x .. 4x            K2  Bricks   brick size 0.5x .. 4x
--   K3  Wall     the wall's width and the comb's height: none .. the photo .. walls meeting the pyramid
--   K4  Zigzag   zigzag depth and band height together: straight stripes .. the photo .. a full period
--   K5  Motion   depth of the LFO bank (pyramid breath, cloud drift (figure 8), ring travel, brick scroll,
--                wall crawl, zigzag run, bar roll, glow width / hole size, palette)
--   K6  Camera   (square law) TONE: posterized brick values (eighths of a level, held per brick); BEND: a
--                smooth copy pushes the rings and the clouds
--   S7  Rings    Diamond / Terrace       S8  Bars    Scan / Smear (bar lines drag the pyramid's colour)
--   S9  Mirror   Off / On                S10 Palette Hot / Cold      S11 Source  Video / Osc
--   P12 Pyramid  size 0.25x (a jewel) .. the photo .. 2.5x (a tunnel of bricks)
--
-- Engine: vblank-zone sequencer on one serial multiplier (glide, the ten-LFO bank, 21 field products), a
-- per-line engine on the same multiplier (13 slots x 24 clocks: the next line's terms), per-pixel
-- accumulators (no per-pixel multiply), a 16-stage pixel path (square ROMs, hash ROM, brick store,
-- mirror RAM, smear hold, palette ROM; outside the generated avid the palette address is the neutral
-- entry 255).  Output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16 (8-sample delay in block RAM, per-line
-- resync), luma [1 2 1]/4 (the palette's luma is pre-scaled x 13/16 toward black), blanking gate.
-- Colours in the hardware convention (u = Cr).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.citadel_pkg.all;
use work.all;

architecture citadel of program_top is
    constant C_LAT : integer := 23;   -- = processing_delay_clks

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
    -- brick rows per source line (Q16) at K2 50 %: 65536 x virtual lines per line / 8.1
    function f_rs(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(35967, 16);
            when 4          => return to_unsigned(18205, 16);
            when 8          => return to_unsigned(30341, 16);
            when 12         => return to_unsigned(15170, 16);
            when 5 | 6 | 14 => return to_unsigned(12136, 16);
            when 1 | 2 | 10 => return to_unsigned(16182, 16);
            when others     => return to_unsigned(8091, 16);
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
    -- a 10-bit knob value minus 512, as a signed value (no adder: the top bit flips)
    function f_flip(k : unsigned(9 downto 0)) return signed is
        variable v : signed(9 downto 0);
    begin
        v := signed((not k(9)) & k(8 downto 0));
        return v;
    end function;
    function f_clamp10(v : signed(11 downto 0)) return unsigned is
    begin
        if v(11) = '1' then return to_unsigned(0, 10);
        elsif v(10) = '1' then return to_unsigned(1023, 10);
        else return unsigned(v(9 downto 0)); end if;
    end function;
    -- 2^(e/256) in Q12 from the ROM mantissa (Q15) and the octave sh = e >> 8 (-4 .. 3)
    function f_exs(m : unsigned(15 downto 0); sh : signed(2 downto 0)) return unsigned is
    begin
        case to_integer(sh) is
            when 3      => return m;
            when 2      => return shift_right(m, 1);
            when 1      => return shift_right(m, 2);
            when 0      => return shift_right(m, 3);
            when -1     => return shift_right(m, 4);
            when -2     => return shift_right(m, 5);
            when -3     => return shift_right(m, 6);
            when others => return shift_right(m, 7);
        end case;
    end function;
    -- blob x term: min(|u >> 8| (one's complement), 511) = the square ROM's address
    function f_ua(u : signed(21 downto 0)) return unsigned is
        variable v : signed(13 downto 0);
    begin
        v := u(21 downto 8) xor (13 downto 0 => u(21));
        if v(12 downto 9) /= "0000" then return to_unsigned(511, 9); else return unsigned(v(8 downto 0)); end if;
    end function;
    -- max(0, W(y) - u^2)
    function f_fpos(w : signed(11 downto 0); s : unsigned(9 downto 0)) return unsigned is
        variable v : signed(12 downto 0);
    begin
        v := resize(w, 13) - signed(resize(s, 13));
        if v(12) = '1' then return to_unsigned(0, 10); else return unsigned(v(9 downto 0)); end if;
    end function;

    attribute no_rw_check : boolean;
    -- camera cell store: BEND state (16 bits) and TONE state (12 bits) per 8-pixel cell
    type t_ram is array (0 to 255) of std_logic_vector(31 downto 0);
    signal lb : t_ram := (others => (others => '0'));
    attribute no_rw_check of lb : signal is true;
    signal s_lb_wa, s_lb_ra : unsigned(7 downto 0) := (others => '0');
    signal s_lb_wd : std_logic_vector(31 downto 0) := (others => '0');
    signal s_lb_we : std_logic := '0';
    signal s_lb_q  : std_logic_vector(31 downto 0) := (others => '0');
    -- chroma box delay (written every clock at rc + 6, read rc)
    type t_cring is array (0 to 255) of std_logic_vector(15 downto 0);
    signal cru, crv : t_cring := (others => (others => '0'));
    attribute no_rw_check of cru : signal is true;
    attribute no_rw_check of crv : signal is true;
    signal r_cru, r_crv : std_logic_vector(15 downto 0) := (others => '0');
    signal s_csu8, s_csv8 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal rc : unsigned(7 downto 0) := (others => '0');
    -- brick store: held value (7 bits) and tone (7 bits) per brick column (written on a brick row's first
    -- line, read on its other lines: never both on one line)
    signal st : t_cring := (others => (others => '0'));
    attribute no_rw_check of st : signal is true;
    signal s_st_wa, s_st_ra : unsigned(7 downto 0) := (others => '0');
    signal s_st_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal s_st_we : std_logic := '0';
    signal r_st_q  : std_logic_vector(15 downto 0) := (others => '0');
    -- mirror line (the left half's indices; pixel i writes i and reads W - 1 - i on the same clock)
    type t_mr is array (0 to 1023) of std_logic_vector(7 downto 0);
    signal mr : t_mr := (others => (others => '0'));
    attribute no_rw_check of mr : signal is true;
    signal m_wa, m_ra : unsigned(9 downto 0) := (others => '0');
    signal m_wd : std_logic_vector(7 downto 0) := (others => '0');
    signal m_we : std_logic := '0';
    signal r_m_q : std_logic_vector(7 downto 0) := (others => '0');

    -- ROMs (registered address and data)
    signal r_ex_a  : unsigned(7 downto 0) := (others => '0');
    signal r_ex_q  : unsigned(15 downto 0) := (others => '0');
    signal r_pal_a : unsigned(8 downto 0) := (others => '0');
    signal r_pal_q : std_logic_vector(31 downto 0) := (others => '0');
    signal r_bar_a : unsigned(8 downto 0) := (others => '0');
    signal r_bar_q : std_logic_vector(15 downto 0) := (others => '0');
    signal r_hj_a  : unsigned(7 downto 0) := (others => '0');
    signal r_hj_q  : std_logic_vector(15 downto 0) := (others => '0');
    signal r_sq1_a, r_sq2_a, r_sq3_a : unsigned(8 downto 0) := (others => '0');
    signal r_sq1_q, r_sq2_q, r_sq3_q : std_logic_vector(15 downto 0) := (others => '0');

    -- source side: oscillator lattice and camera filters (coronet)
    signal s_ox  : unsigned(11 downto 0) := (others => '0');
    signal s_oy  : unsigned(17 downto 0) := (others => '0');
    signal s_ot  : unsigned(7 downto 0) := (others => '0');
    signal s_osum : unsigned(7 downto 0) := (others => '0');
    signal s_wcol  : unsigned(10 downto 0) := (others => '0');
    signal s_lin   : unsigned(7 downto 0) := (others => '0');
    signal s_fs    : std_logic_vector(6 downto 0) := (others => '0');
    signal s_mq    : unsigned(10 downto 0) := (others => '0');
    signal s_mk    : unsigned(5 downto 0) := (others => '0');
    signal s_mac   : unsigned(16 downto 0) := (others => '0');
    signal s_lav, s_f1, s_f2, s_first, s_ffirst : std_logic := '0';
    signal s_lc    : unsigned(2 downto 0) := (others => '0');
    signal s_lcell, s_fcell, s_wcell : unsigned(7 downto 0) := (others => '0');
    signal s_acc, s_sum8 : unsigned(10 downto 0) := (others => '0');
    signal s_curm, s_oldm, s_newm : unsigned(15 downto 0) := (others => '0');
    signal s_curs, s_olds, s_news : unsigned(11 downto 0) := (others => '0');
    signal s_lvm : unsigned(15 downto 0) := (others => '0');
    signal s_lvs : unsigned(11 downto 0) := (others => '0');
    signal s_hm1, s_hs1 : unsigned(15 downto 0) := (others => '0');
    signal s_sum : unsigned(25 downto 0) := (others => '0');
    -- camera terms (magnitude forms, the sign applied last)
    signal s_bd, s_dl : signed(9 downto 0) := (others => '0');
    signal s_dm  : unsigned(7 downto 0) := (others => '0');
    signal s_ds, s_ds2 : std_logic := '0';
    signal s_t8m : unsigned(5 downto 0) := (others => '0');
    signal s_rb  : signed(11 downto 0) := (others => '0');
    signal s_cb  : signed(9 downto 0) := (others => '0');
    signal s_t8  : signed(6 downto 0) := (others => '0');

    -- timing / zone / width
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_ys   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_xsr  : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_xs   : unsigned(2 downto 0) := to_unsigned(2, 3);
    signal s_sd   : std_logic := '0';
    signal s_idle : unsigned(9 downto 0) := (others => '0');
    signal s_zone, s_zone_d, s_zgo : std_logic := '0';
    signal s_zc   : unsigned(11 downto 0) := (others => '0');
    signal s_avq  : std_logic := '0';
    signal s_hcnt, s_wmax : unsigned(11 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := to_unsigned(1920, 12);
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_wh   : unsigned(10 downto 0) := to_unsigned(960, 11);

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
    signal s_ter, s_smear, s_mirror, s_cold, s_src : std_logic := '0';

    -- the serial multiplier (right-shifting accumulator), shared by the field sequencer (vblank zone) and the
    -- per-line engine (active lines), and the sequencer's scratch
    signal f_a   : unsigned(19 downto 0) := (others => '0');
    signal f_b   : unsigned(15 downto 0) := (others => '0');
    signal f_acc : unsigned(35 downto 0) := (others => '0');
    signal z_fa  : unsigned(19 downto 0) := (others => '0');
    signal z_fb  : signed(16 downto 0) := (others => '0');      -- signed operand; |z_fb| loads f_b
    signal z_neg, z_sgn : std_logic := '0';
    signal z_mx  : unsigned(15 downto 0) := (others => '0');    -- 2^(e/256) Q12 from the ROM
    signal z_vs  : unsigned(10 downto 0) := (others => '0');    -- v_s(28 downto 18), registered (LFO outputs)
    signal z_sel : unsigned(5 downto 0) := (others => '0');
    signal z_pre, z_ld : std_logic := '0';
    signal z_gp  : std_logic_vector(1 downto 0) := "00";
    signal z_gc  : unsigned(2 downto 0) := (others => '0');
    signal z_grun : std_logic := '0';
    signal s_fc  : unsigned(15 downto 0) := (others => '0');     -- field counter (LFO phase = fc * inc)
    signal z_ph  : unsigned(15 downto 0) := (others => '0');
    signal z_r   : unsigned(19 downto 0) := (others => '0');
    signal z_ke  : unsigned(9 downto 0) := (others => '0');      -- P12 + breath, clamped
    signal z_esh : signed(2 downto 0) := (others => '0');
    signal z_qa  : unsigned(9 downto 0) := (others => '0');
    signal z_qn  : std_logic := '0';
    signal z_o0, z_o4 : signed(10 downto 0) := (others => '0');
    signal z_xd  : signed(16 downto 0) := (others => '0');      -- x0 - CXn - dx (blob x starts)
    signal s_fmt : unsigned(1 downto 0) := (others => '0');      -- xs 2 / 3 / 4 = 0 / 1 / 2
    -- the slot table: address = slot & f, registered data, fabric copy (constant, A / B sources, sign mode)
    signal r_sk_a : unsigned(7 downto 0) := (others => '0');
    signal r_sk_q : std_logic_vector(31 downto 0) := (others => '0');
    signal z_kc  : unsigned(15 downto 0) := (others => '0');
    signal z_ac, z_bc : unsigned(3 downto 0) := (others => '0');
    signal z_ncd : unsigned(2 downto 0) := (others => '0');
    signal z_xt  : signed(12 downto 0) := (others => '0');

    -- field constants
    signal c_S, c_S2 : unsigned(11 downto 0) := to_unsigned(516, 12);
    signal c_GXS : unsigned(13 downto 0) := to_unsigned(1040, 14);
    signal c_XG0 : signed(23 downto 0) := (others => '0');
    signal c_KUG, c_KDG : unsigned(11 downto 0) := to_unsigned(1065, 12);
    signal c_BXS : unsigned(13 downto 0) := to_unsigned(2696, 14);
    signal c_RS  : unsigned(16 downto 0) := to_unsigned(8091, 17);
    signal c_BX0 : unsigned(23 downto 0) := (others => '0');
    signal c_As  : unsigned(15 downto 0) := (others => '0');
    signal c_ZS  : unsigned(11 downto 0) := to_unsigned(2048, 12);
    signal c_cmb : unsigned(7 downto 0) := to_unsigned(80, 8);
    signal c_U01, c_U02, c_U03 : signed(21 downto 0) := (others => '0');
    signal c_US1, c_US2, c_US3 : unsigned(10 downto 0) := (others => '0');
    signal c_PHS : unsigned(12 downto 0) := to_unsigned(2696, 13);
    signal c_k6  : unsigned(5 downto 0) := (others => '0');
    signal c_mean : unsigned(7 downto 0) := (others => '0');
    signal c_dx  : signed(7 downto 0) := (others => '0');
    signal c_dy  : signed(6 downto 0) := (others => '0');
    signal c_rph : signed(7 downto 0) := (others => '0');
    signal c_cw12 : unsigned(11 downto 0) := (others => '0');
    signal c_run : unsigned(15 downto 0) := (others => '0');
    signal c_roll : signed(7 downto 0) := (others => '0');
    signal c_hole, c_hl : unsigned(9 downto 0) := to_unsigned(256, 10);
    signal c_gw  : unsigned(7 downto 0) := to_unsigned(190, 8);
    signal c_gS  : unsigned(11 downto 0) := to_unsigned(706, 12);
    signal c_off8 : signed(3 downto 0) := (others => '0');
    signal c_xsm : unsigned(11 downto 0) := to_unsigned(888, 12);

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc  : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt : unsigned(11 downto 0) := (others => '0');
    signal g_start : std_logic := '0';

    -- per-line engine (on the shared multiplier: the next line's values) and the line registers
    signal e_yn   : unsigned(19 downto 0) := (others => '0');
    signal e_rya  : unsigned(23 downto 0) := (others => '0');
    signal pl_go, pl_run, pl_pre, pl_ld, pl_first : std_logic := '0';
    signal pl_slot : unsigned(3 downto 0) := (others => '0');
    signal pl_ph  : unsigned(4 downto 0) := (others => '0');
    signal pl_y   : unsigned(10 downto 0) := (others => '0');
    signal pl_a   : unsigned(9 downto 0) := (others => '0');
    signal pl_lower : std_logic := '0';
    signal pl_t, pl_wh : unsigned(9 downto 0) := (others => '0');
    signal pl_B   : unsigned(9 downto 0) := (others => '0');
    signal pl_ysb : signed(11 downto 0) := (others => '0');
    signal pl_ysb150 : unsigned(9 downto 0) := (others => '0');
    signal pl_xb0 : signed(12 downto 0) := (others => '0');
    signal pl_tri : unsigned(14 downto 0) := (others => '0');
    signal pl_sv  : signed(12 downto 0) := (others => '0');
    signal pl_as  : unsigned(10 downto 0) := (others => '0');
    signal pl_v10 : unsigned(10 downto 0) := (others => '0');
    signal pl_j, pl_jprev : unsigned(7 downto 0) := (others => '0');
    signal nx_K, l_K   : unsigned(10 downto 0) := (others => '0');
    signal nx_Kg, l_Kg : unsigned(12 downto 0) := (others => '0');
    signal nx_zl, l_zl : unsigned(11 downto 0) := (others => '0');
    signal nx_eL, l_eL, nx_eR, l_eR : unsigned(11 downto 0) := (others => '0');
    signal nx_xb, l_xb : unsigned(12 downto 0) := (others => '0');
    signal nx_Wv1, nx_Wv2, nx_Wv3, l_Wv1, l_Wv2, l_Wv3 : signed(11 downto 0) := (others => '0');
    signal nx_comb, nx_bar, nx_bright, nx_sline, nx_lower, nx_rst : std_logic := '0';
    signal l_comb, l_bar, l_bright, l_sline, l_lower, l_rst : std_logic := '0';
    signal nx_bx0 : unsigned(23 downto 0) := (others => '0');
    signal nx_J, l_J : unsigned(7 downto 0) := (others => '0');
    signal s_gav_q : std_logic := '0';
    signal s_lrd : std_logic_vector(5 downto 0) := (others => '0');

    -- per-pixel accumulators (stage 0)
    signal a_vx  : signed(12 downto 0) := (others => '0');
    signal a_x   : unsigned(11 downto 0) := (others => '0');
    signal a_xg  : signed(23 downto 0) := (others => '0');
    signal a_bx  : unsigned(23 downto 0) := (others => '0');
    signal a_ph  : unsigned(15 downto 0) := (others => '0');
    signal a_u1, a_u2, a_u3 : signed(21 downto 0) := (others => '0');
    signal a_first : std_logic := '0';

    -- pixel path (pN = stage N)
    signal p1_dpx : unsigned(10 downto 0) := (others => '0');
    signal p1_axg : unsigned(14 downto 0) := (others => '0');
    signal p1_bi, p2_bi, p3_bi, p4_bi, p5_bi, p6_bi : unsigned(7 downto 0) := (others => '0');
    signal p1_bst, p2_bst, p3_bst, p4_bst, p5_bst, p6_bst : std_logic := '0';
    signal p1_w11, p1_wc, p1_wlL, p1_wlR : std_logic := '0';
    signal p1_cl, p2_cl, p3_cl, p4_cl, p5_cl, p6_cl, p7_cl : std_logic := '0';
    signal p2_wl, p3_wl, p4_wl, p5_wl, p6_wl, p7_wl : std_logic := '0';
    signal p2_wall, p3_wall, p4_wall, p5_wall, p6_wall, p7_wall : std_logic := '0';
    signal p1_bar, p2_bar, p3_bar, p4_bar, p5_bar, p6_bar, p7_bar : std_logic := '0';
    signal p1_sm, p2_sm, p3_sm, p4_sm, p5_sm, p6_sm, p7_sm, p8_sm, p9_sm, p10_sm, p11_sm, p12_sm : std_logic := '0';
    signal p2_d  : unsigned(11 downto 0) := (others => '0');
    signal p2_r, p2_q, p3_rb : unsigned(11 downto 0) := (others => '0');
    signal p3_core, p4_core, p5_core, p6_core, p7_core : std_logic := '0';
    signal p3_sk, p4_sk, p5_sk, p6_sk, p7_sk : std_logic := '0';
    signal p3_gl, p4_gl, p5_gl, p6_gl, p7_gl : std_logic := '0';
    signal p3_gi, p4_gi, p5_gi, p6_gi, p7_gi : unsigned(7 downto 0) := (others => '0');
    signal p3_hl : unsigned(1 downto 0) := (others => '0');
    signal p3_sq1, p3_sq2, p3_sq3 : unsigned(9 downto 0) := (others => '0');
    signal p4_lev : unsigned(3 downto 0) := (others => '0');
    signal p4_f1, p4_f2, p4_f3 : unsigned(9 downto 0) := (others => '0');
    signal p4_ot : signed(7 downto 0) := (others => '0');
    signal p4_t8, p5_t8, p6_t8 : signed(6 downto 0) := (others => '0');
    signal p4_cb : signed(9 downto 0) := (others => '0');
    signal p5_v  : signed(8 downto 0) := (others => '0');
    signal p5_f12 : unsigned(10 downto 0) := (others => '0');
    signal p5_f3b : signed(11 downto 0) := (others => '0');
    signal p6_v8 : unsigned(6 downto 0) := (others => '0');
    signal p6_F  : signed(11 downto 0) := (others => '0');
    signal p7_vh, p8_vh : unsigned(6 downto 0) := (others => '0');
    signal p7_th : signed(6 downto 0) := (others => '0');
    signal p7_cloud, p7_fr, p7_halo, p7_hole : std_logic := '0';
    signal p8_ti : unsigned(2 downto 0) := (others => '0');
    signal p8_gc : unsigned(5 downto 0) := (others => '0');
    signal p8_sel : std_logic_vector(1 downto 0) := "00";
    signal p8_ink : unsigned(3 downto 0) := (others => '0');
    signal p9_idx, p10_idx, p11_idx, p12_idx, p13_idx : unsigned(7 downto 0) := (others => '0');
    signal p9_cnt : unsigned(10 downto 0) := (others => '0');
    signal p9_rc  : unsigned(10 downto 0) := (others => '0');
    signal p10_ms, p11_ms : std_logic := '0';
    signal h_H   : unsigned(7 downto 0) := (others => '0');
    signal h_v, h_b : std_logic := '0';
    signal s_y16  : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u16, s_v16 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_bxh  : std_logic_vector(7 downto 0) := (others => '0');

    -- output conditioning
    signal s_boxu, s_boxv, s_boxud, s_boxvd : unsigned(13 downto 0) := to_unsigned(4096, 14);
    signal s_yd1, s_yd2, s_yd3, s_yd4, s_yd5, s_yd6 : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_yf  : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u22, s_v22 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_yo  : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_uo, s_vo : unsigned(9 downto 0) := to_unsigned(512, 10);

    type t_bit_shift is array (0 to C_LAT - 1) of std_logic;
    signal s_hsync_sr : t_bit_shift := (others => '1');
    signal s_vsync_sr : t_bit_shift := (others => '1');
    signal s_field_sr : t_bit_shift := (others => '1');
    signal s_gav_sr   : t_bit_shift := (others => '0');   -- s_gav_sr(k) = generated avid of the stage-(k+1) pixel

begin

    ---------------------------------------------------------------------------
    -- Block RAMs and ROMs
    ---------------------------------------------------------------------------
    p_lb : process(clk)
    begin
        if rising_edge(clk) then
            s_lb_q <= lb(to_integer(s_lb_ra));
            if s_lb_we = '1' then lb(to_integer(s_lb_wa)) <= s_lb_wd; end if;
        end if;
    end process p_lb;

    -- chroma box-filter delay: written every clock with the stage-16 U / V at rc + 6, read at rc, RAM
    -- register, fabric register = the value of 8 clocks before (never the write address)
    p_cring : process(clk)
    begin
        if rising_edge(clk) then
            cru(to_integer(rc + 6)) <= "000000" & std_logic_vector(s_u16);
            crv(to_integer(rc + 6)) <= "000000" & std_logic_vector(s_v16);
            r_cru <= cru(to_integer(rc));
            r_crv <= crv(to_integer(rc));
            s_csu8 <= unsigned(r_cru(9 downto 0));
            s_csv8 <= unsigned(r_crv(9 downto 0));
        end if;
    end process p_cring;

    p_ring : process(clk)
    begin
        if rising_edge(clk) then
            rc <= rc + 1;
        end if;
    end process p_ring;

    p_st : process(clk)
    begin
        if rising_edge(clk) then
            r_st_q <= st(to_integer(s_st_ra));
            if s_st_we = '1' then st(to_integer(s_st_wa)) <= s_st_wd; end if;
        end if;
    end process p_st;

    p_mr : process(clk)
    begin
        if rising_edge(clk) then
            r_m_q <= mr(to_integer(m_ra));
            if m_we = '1' then mr(to_integer(m_wa)) <= m_wd; end if;
        end if;
    end process p_mr;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            r_ex_q  <= unsigned(C_CI_EXP2(to_integer(r_ex_a)));
            r_pal_q <= C_CI_PAL(to_integer(r_pal_a));
            r_bar_q <= C_CI_BAR(to_integer(r_bar_a));
            r_hj_q  <= C_CI_HJ(to_integer(r_hj_a));
            r_sk_q  <= C_CI_SLOT(to_integer(r_sk_a));
        end if;
    end process p_rom;

    p_sq1 : process(clk)
    begin
        if rising_edge(clk) then
            r_sq1_q <= C_CI_SQ(to_integer(r_sq1_a));
        end if;
    end process p_sq1;
    p_sq2 : process(clk)
    begin
        if rising_edge(clk) then
            r_sq2_q <= C_CI_SQ(to_integer(r_sq2_a));
        end if;
    end process p_sq2;
    p_sq3 : process(clk)
    begin
        if rising_edge(clk) then
            r_sq3_q <= C_CI_SQ(to_integer(r_sq3_a));
        end if;
    end process p_sq3;

    ---------------------------------------------------------------------------
    -- Controls, vblank zone, per-field sequencer: shared glide, then 51 serial
    -- products (32-clock slots: the slot table read at phase 27, operands
    -- pre-muxed at 31, load at 0, 16 steps, result stored at 20 through one
    -- shared negation, LFO outputs taken at 21 from a registered copy, small
    -- preparation steps at 22..24)
    ---------------------------------------------------------------------------
    p_ctrl : process(clk)
        variable v_ph  : unsigned(4 downto 0);
        variable v_sl  : unsigned(6 downto 0);
        variable v_p   : unsigned(35 downto 0);
        variable v_s   : unsigned(35 downto 0);
        variable v_gn  : unsigned(12 downto 0);
        variable v_o   : signed(10 downto 0);
        variable v_om  : unsigned(9 downto 0);
        variable v_k   : signed(11 downto 0);
        variable v_q   : signed(10 downto 0);
        variable v_kn  : unsigned(9 downto 0);
        variable v_t   : signed(12 downto 0);
        variable v_b   : signed(23 downto 0);
        variable v_h   : signed(9 downto 0);
        variable v_g   : signed(8 downto 0);
        variable v_c   : integer range 0 to 2047;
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
                s_ter    <= registers_in(6)(0);
                s_smear  <= registers_in(6)(1);
                s_mirror <= registers_in(6)(2);
                s_cold   <= registers_in(6)(3);
                s_src    <= registers_in(6)(4);
                s_xs     <= s_xsr;
                if s_xsr = 4 then s_sd <= '1'; else s_sd <= '0'; end if;
            end if;
            -- per-format constants
            if s_zone = '1' and s_zc = 4 then
                s_wm1 <= resize(s_w - 1, 11);
                s_wh  <= s_w(11 downto 1);
                case to_integer(s_xs) is
                    when 4 =>
                        s_fmt <= "10";
                        c_PHS <= to_unsigned(C_CI_BXS * 4, 13);
                        c_US1 <= to_unsigned((C_CI_GU1 * 4) / 2, 11);
                        c_US2 <= to_unsigned((C_CI_GU2 * 4) / 2, 11);
                        c_US3 <= to_unsigned((C_CI_GU3 * 4) / 2, 11);
                    when 3 =>
                        s_fmt <= "01";
                        c_PHS <= to_unsigned(C_CI_BXS * 3, 13);
                        c_US1 <= to_unsigned((C_CI_GU1 * 3) / 2, 11);
                        c_US2 <= to_unsigned((C_CI_GU2 * 3) / 2, 11);
                        c_US3 <= to_unsigned((C_CI_GU3 * 3) / 2, 11);
                    when others =>
                        s_fmt <= "00";
                        c_PHS <= to_unsigned(C_CI_BXS * 2, 13);
                        c_US1 <= to_unsigned(C_CI_GU1, 11);
                        c_US2 <= to_unsigned(C_CI_GU2, 11);
                        c_US3 <= to_unsigned(C_CI_GU3, 11);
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
            z_mx <= f_exs(r_ex_q, z_esh);

            -- slot j: z_sel = j decoded at phase 30 of period j + 1, operands pre-muxed at 31 (p_mul), product in
            -- period j + 2
            z_pre <= '0';
            if s_zone = '1' and v_ph = 30 and v_sl >= 1 and v_sl <= 51 then
                z_sel <= resize(v_sl - 1, 6); z_pre <= '1';
            end if;

            v_p := f_acc;
            if z_sgn = '1' then v_s := (not f_acc) + 1; else v_s := f_acc; end if;
            z_vs <= v_s(28 downto 18);
            if s_zone = '1' and v_sl >= 2 and v_sl <= 52 then
                -- products (phase 20 of period z_sel + 2), through the shared negation
                if v_ph = 20 then
                    case to_integer(z_sel) is
                        when 0 | 3 | 6 | 9 | 12 | 15 | 18 | 21 | 24 | 27 => z_ph <= v_p(15 downto 0);
                        when 1 | 4 | 7 | 10 | 13 | 16 | 19 | 22 | 25 | 28 =>
                            z_r <= resize(v_p(27 downto 13), 20);        -- p (32767 - p) < 2^28
                        when 30 | 35 | 39 | 40 =>      -- exponents: look up 2^(e/256)
                            r_ex_a <= v_s(15 downto 8); z_esh <= signed(v_s(18 downto 16));
                        when 31 => c_GXS <= v_p(25 downto 12); z_r <= resize(v_p(25 downto 12), 20);
                        when 32 => c_XG0 <= signed(v_s(23 downto 0));
                        when 33 => c_KUG <= v_p(23 downto 12);
                        when 34 => c_KDG <= v_p(23 downto 12);
                        when 36 => c_BXS <= v_p(25 downto 12); z_r <= resize(v_p(25 downto 12), 20);
                        when 37 =>
                            v_b := signed(v_p(23 downto 0)) + shift_left(resize(z_o4, 24), 8);
                            c_BX0 <= unsigned(v_b);
                        when 38 => c_RS  <= v_p(28 downto 12);
                        when 41 => c_S   <= v_p(23 downto 12); z_r <= resize(v_p(23 downto 12), 20);
                        when 42 => c_S2  <= v_p(19 downto 8);
                        when 43 => z_r   <= resize(v_p(20 downto 4), 20);
                        when 44 => c_As  <= v_p(29 downto 14);
                        when 45 => c_cmb <= v_p(16 downto 9);
                        when 46 => c_U01 <= signed(v_s(21 downto 0));
                        when 47 => c_U02 <= signed(v_s(21 downto 0));
                        when 48 => c_U03 <= signed(v_s(21 downto 0));
                        when 49 => c_k6  <= v_p(19 downto 14);
                        when 50 =>
                            if v_p(35 downto 32) /= 0 then c_mean <= (others => '1');
                            else c_mean <= v_p(31 downto 24); end if;
                        when others => null;
                    end case;
                end if;
                -- LFO outputs (phase 21, from the registered v_s(28 downto 18))
                if v_ph = 21 then
                    v_o := signed(z_vs);
                    v_om := unsigned(z_vs(9 downto 0) xor (9 downto 0 => z_vs(10)));
                    case to_integer(z_sel) is
                        when 2  => z_o0 <= v_o;
                        -- drift x 3/32, 3/64 in one's-complement magnitude form (no shared sign net in the add)
                        when 5  => c_dx <= signed(resize(v_om(9 downto 4), 8) + resize(v_om(9 downto 5), 8))
                                           xor (7 downto 0 => v_o(10));
                        when 8  => c_dy <= signed(resize(v_om(9 downto 5), 7) + resize(v_om(9 downto 6), 7))
                                           xor (6 downto 0 => v_o(10));
                        when 11 => c_rph <= resize(shift_right(v_o, 3), 8);
                        when 14 => z_o4 <= v_o;
                        when 17 => c_cw12 <= unsigned(v_o(9 downto 0)) & "00";
                        when 20 => c_run <= unsigned(v_o(8 downto 0)) & "0000000";
                        when 23 => c_roll <= resize(shift_right(v_o, 3), 8);
                        when 26 =>
                            v_h := to_signed(C_CI_HOLE, 10) + resize(shift_right(v_o, 5), 10);
                            c_hole <= unsigned(v_h);
                            v_g := to_signed(C_CI_GW0, 9) + resize(shift_right(v_o, 4), 9);
                            c_gw <= unsigned(v_g(7 downto 0));
                        when 29 => c_off8 <= resize(shift_right(v_o, 7), 4);
                        when others => null;
                    end case;
                end if;

                -- preparation steps (period z_sel + 2, phases 22..24) for the slots that follow
                if v_ph = 22 and z_sel = 39 then           -- P12 + breath, clamped
                    v_k := signed(resize(s_gp(12 downto 3), 12)) + resize(shift_right(z_o0, 2), 12);
                    z_ke <= f_clamp10(v_k);
                end if;
                if v_ph = 24 then
                    case to_integer(z_sel) is
                        when 29 | 34 | 38 | 39 =>              -- |knob - 512| and its sign for the next exponent
                            case to_integer(z_sel) is
                                when 29     => v_kn := s_g1(12 downto 3);
                                when 34     => v_kn := s_g2(12 downto 3);
                                when 38     => v_kn := s_g4(12 downto 3);
                                when others => v_kn := z_ke;
                            end case;
                            v_q := resize(f_flip(v_kn), 11);
                            z_qn <= v_q(10);
                            v_q := f_abs(v_q);
                            z_qa <= unsigned(v_q(9 downto 0));
                            if z_sel = 39 then c_ZS <= z_mx(12 downto 1); end if;    -- ZS = 2048 x 2^(e4/256)
                        when 42 =>                              -- t = (k4 + 948) k4
                            z_r <= resize(s_g4(12 downto 3), 20) + 948;
                        when 45 | 46 | 47 =>                    -- x0 - CXn - dx
                            if z_sel = 45 then v_c := C_CI_CX1; elsif z_sel = 46 then v_c := C_CI_CX2; else v_c := C_CI_CX3; end if;
                            if s_sd = '1' then z_xd <= to_signed(240 - v_c, 17) - resize(c_dx, 17);
                            else z_xd <= to_signed(-v_c, 17) - resize(c_dx, 17); end if;
                        when others => null;
                    end case;
                end if;
            end if;

            -- derived constants once the products are in
            if s_zone = '1' and s_zc = 1700 then
                z_xt <= to_signed(1920, 13) - signed(shift_left(resize(c_S, 13), 1));
                c_gS <= resize(c_gw, 12) + c_S;
                c_hl <= c_hole - 31;
            end if;
            if s_zone = '1' and s_zc = 1701 then
                v_t := z_xt + resize(c_roll, 13);
                if v_t < 128 then c_xsm <= to_unsigned(128, 12); else c_xsm <= unsigned(v_t(11 downto 0)); end if;
            end if;
            -- LFO field count: after the LFO slots and the camera mean slot
            if s_zone = '1' and s_zc = 1840 then s_fc <= s_fc + 1; end if;

            s_hsync_sr(0) <= data_in.hsync_n; s_vsync_sr(0) <= data_in.vsync_n;
            s_field_sr(0) <= data_in.field_n; s_gav_sr(0) <= g_avid;
            for i in 1 to C_LAT - 1 loop
                s_hsync_sr(i) <= s_hsync_sr(i - 1); s_vsync_sr(i) <= s_vsync_sr(i - 1);
                s_field_sr(i) <= s_field_sr(i - 1); s_gav_sr(i) <= s_gav_sr(i - 1);
            end loop;
        end if;
    end process p_ctrl;

    ---------------------------------------------------------------------------
    -- The shared serial multiplier: the slot table names each slot's operand
    -- sources (A, B), its constant and its sign mode; operands pre-muxed
    -- (sequencer slot j at phase 31, loaded at 0, steps at 1..16; per-line slot
    -- at its phase 2, loaded at 3, steps at 4..19); |z_fb| loads the shift
    -- register, its sign joins z_neg
    ---------------------------------------------------------------------------
    p_mul : process(clk)
        variable v_hi : unsigned(20 downto 0);
        variable v_ab : signed(16 downto 0);
        variable v_ph : unsigned(4 downto 0);
        variable v_sl : unsigned(6 downto 0);
        variable v_j  : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            -- slot table address: zone slot j at phase 27 of period j + 1 (f = the exponent's sign on the exponent
            -- slots, else the format); line slot s at phase 23 of slot s - 1 (f = the lower half)
            v_ph := s_zc(4 downto 0);
            v_sl := s_zc(11 downto 5);
            if s_zone = '1' and v_ph = 27 and v_sl >= 1 and v_sl <= 51 then
                v_j := resize(v_sl - 1, 6);
                if v_j = 30 or v_j = 35 or v_j = 39 or v_j = 40 then
                    r_sk_a <= v_j & '0' & z_qn;
                else
                    r_sk_a <= v_j & s_fmt;
                end if;
            elsif pl_run = '1' and pl_ph = 23 and pl_slot <= 11 then
                r_sk_a <= (resize(pl_slot, 6) + 51) & '0' & pl_lower;
            end if;
            z_kc  <= unsigned(r_sk_q(15 downto 0));
            z_ac  <= unsigned(r_sk_q(19 downto 16));
            z_bc  <= unsigned(r_sk_q(23 downto 20));
            z_ncd <= unsigned(r_sk_q(26 downto 24));
            -- operands
            if z_pre = '1' or pl_pre = '1' then
                case to_integer(z_ac) is
                    when 0      => z_fa <= resize(z_kc, 20);
                    when 1      => z_fa <= resize(z_ph(14 downto 0), 20);
                    when 2      => z_fa <= z_r;
                    when 3      => z_fa <= resize(z_qa, 20);
                    when 4      => z_fa <= resize(z_mx, 20);
                    when 5      => z_fa <= resize(s_g6(12 downto 3), 20);
                    when 6      => z_fa <= s_sum(25 downto 6);
                    when 7      => z_fa <= resize(pl_a, 20);
                    when 8      => z_fa <= resize(pl_y, 20);
                    when 9      => z_fa <= resize(c_As, 20);
                    when 10     => z_fa <= resize(pl_wh, 20);
                    when 11     => z_fa <= resize(pl_ysb150, 20);
                    when 12     => z_fa <= resize(pl_as, 20);
                    when others => z_fa <= resize(pl_v10, 20);
                end case;
                case to_integer(z_bc) is
                    when 0      => z_fb <= signed(resize(z_kc, 17));
                    when 1      => z_fb <= signed(resize(s_fc, 17));
                    when 2      => z_fb <= signed(resize(not z_ph(14 downto 0), 17));       -- 32767 - p
                    when 3      => z_fb <= signed(resize(s_g5(12 downto 3) & "000", 17));
                    when 4      => z_fb <= signed(resize(f_rs(s_tid), 17));
                    when 5      => z_fb <= signed(resize(s_g4(12 downto 3), 17));
                    when 6      => z_fb <= z_xd;
                    when 7      => z_fb <= signed(resize(s_g6(12 downto 3), 17));
                    when 8      => z_fb <= signed(resize(f_rc(s_tid), 17));
                    when 9      =>
                        if pl_lower = '1' then z_fb <= signed(resize(c_KDG, 17)); else z_fb <= signed(resize(c_KUG, 17)); end if;
                    when 10     => z_fb <= signed(resize(c_ZS, 17));
                    when 11     => z_fb <= signed(resize(pl_tri, 17));
                    when 12     => z_fb <= signed(resize(s_g3(12 downto 3), 17));
                    when others => z_fb <= signed(resize(pl_v10, 17));
                end case;
                case to_integer(z_ncd) is
                    when 0      => z_neg <= '0';
                    when 1      => z_neg <= '1';
                    when 2      => z_neg <= not z_qn;
                    when 3      => z_neg <= z_qn;
                    when others => z_neg <= z_ph(15);
                end case;
            end if;
            z_ld <= z_pre;
            if z_ld = '1' or pl_ld = '1' then
                f_acc <= (others => '0');
                v_ab := f_abs(z_fb);
                f_a <= z_fa; f_b <= unsigned(v_ab(15 downto 0)); z_sgn <= z_neg xor z_fb(16);
            elsif (s_zone = '1' and v_sl <= 52 and v_ph >= 1 and v_ph <= 16) or
                  (pl_run = '1' and pl_ph >= 4 and pl_ph <= 19) then
                if f_b(0) = '1' then v_hi := ('0' & f_acc(35 downto 16)) + ('0' & f_a);
                else v_hi := '0' & f_acc(35 downto 16); end if;
                f_acc <= v_hi & f_acc(15 downto 1);
                f_b <= '0' & f_b(15 downto 1);
            end if;
        end if;
    end process p_mul;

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

    ---------------------------------------------------------------------------
    -- Source side (coronet): oscillator lattice or camera luma ((Y >> 2) - 16),
    -- 8-pixel cell sums times the camera gain K6^2 / 64, two vertical one-pole
    -- states per cell:
    --   BEND: 1/32 per line, then one horizontal one-pole at 1/16 (~40 px x 32
    --         lines); bend = (Lm >> 8) - mean
    --   TONE: 1/2 per line, one horizontal one-pole at 1/4; tone = Ls - mean,
    --         AC-coupled to the last field's mean
    -- then the gains: ring bend 4 b, cloud bend b (Video 2 b, b / 2), tone 1.5 t (Video 0.75 t)
    -- capped at 63 eighths of a level
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_l : unsigned(7 downto 0);
        variable v_s : unsigned(7 downto 0);
        variable v_d : signed(17 downto 0);
        variable v_e : signed(17 downto 0);
        variable v_mh : unsigned(11 downto 0);
        variable v_a : signed(9 downto 0);
        variable v_3d : unsigned(9 downto 0);
        variable v_tm : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            if data_in.avid = '1' then
                s_ox <= s_ox + resize(s_xs, 12);
            elsif s_avq = '1' then
                s_ox <= resize(s_ot & '0', 12);
                s_oy <= s_oy + resize(s_ys, 18);
            end if;
            if s_zone = '1' then s_oy <= resize(s_ot & x"00", 18); end if;
            if s_zgo = '1' then s_ot <= s_ot + 1; end if;
            v_s := resize(f_tri7(s_ox(9 downto 2)), 8) + resize(f_tri7(s_oy(16 downto 9)), 8);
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
                -- a field's first line has no line above: the update only loads, so from the fourth cell on the
                -- pixel side reads this line's own new states three cells back (already written, never the
                -- cell being written: cell k is written while the address points at cell k - 1)
                if s_first = '1' and (s_wcol(10 downto 5) /= 0 or s_wcol(4 downto 3) = "11") then
                    s_lb_ra <= s_wcol(10 downto 3) - 3;
                else
                    s_lb_ra <= s_wcol(10 downto 3) + 1;
                end if;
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
            -- 2b: the cell sum times the camera gain k6 / 64 (six serial steps)
            s_fs <= s_fs(5 downto 0) & s_f1;
            if s_f1 = '1' then
                s_mq <= s_sum8; s_mk <= c_k6; s_mac <= (others => '0');
            elsif s_fs(5 downto 0) /= "000000" then
                if s_mk(0) = '1' then v_mh := resize(s_mac(16 downto 6), 12) + resize(s_mq, 12);
                else v_mh := resize(s_mac(16 downto 6), 12); end if;
                s_mac <= v_mh & s_mac(5 downto 1);
                s_mk  <= '0' & s_mk(5 downto 1);
            end if;
            -- 3: BEND += (sum * 32 - BEND) / 32, TONE += (sum * 2 - TONE) / 2 (loaded on a field's first line)
            if s_ffirst = '1' then
                s_newm <= s_mac(16 downto 6) & "00000";
                s_news <= s_mac(16 downto 6) & '0';
            else
                v_d := signed(resize(s_mac(16 downto 6) & "00000", 18)) - signed(resize(s_oldm, 18));
                v_d := signed(resize(s_oldm, 18)) + shift_right(v_d, 5);
                s_newm <= unsigned(v_d(15 downto 0));
                v_d := signed(resize(s_mac(16 downto 6) & '0', 18)) - signed(resize(s_olds, 18));
                v_d := signed(resize(s_olds, 18)) + shift_right(v_d, 1);
                s_news <= unsigned(v_d(11 downto 0));
            end if;
            if s_fs(6) = '1' then s_wcell <= s_fcell; end if;
            s_f2    <= s_fs(6);
            -- 4: write; field sum of the TONE luma
            s_lb_we <= s_f2;
            s_lb_wa <= s_wcell;
            s_lb_wd <= "0000" & std_logic_vector(s_news) & std_logic_vector(s_newm);
            if s_zone = '1' and s_zc = 1840 then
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
            v_e   := signed(resize(s_lvs & "0000", 18)) - signed(resize(s_hs1, 18));
            v_e   := signed(resize(s_hs1, 18)) + shift_right(v_e, 2);
            s_hs1 <= unsigned(v_e(15 downto 0));
            -- bend and tone about the mean
            s_bd <= signed(resize(s_hm1(15 downto 8), 10)) - signed(resize(c_mean, 10));
            s_dl <= signed(resize(s_hs1(15 downto 8), 10)) - signed(resize(c_mean, 10));
            -- bend: rings 4 b, clouds b (Video 2 b, b / 2): shifts of the signed value
            if s_src = '1' then
                s_rb <= shift_left(resize(s_bd, 12), 2); s_cb <= s_bd;
            else
                s_rb <= shift_left(resize(s_bd, 12), 1); s_cb <= shift_right(s_bd, 1);
            end if;
            -- tone: 1.5 |t| (Video 0.75 |t|) capped at 63, in magnitude form (no self-add on a sign net)
            v_a := f_abs(s_dl); s_dm <= unsigned(v_a(7 downto 0)); s_ds <= s_dl(9);
            v_3d := shift_left(resize(s_dm, 10), 1) + resize(s_dm, 10);
            if s_src = '1' then v_tm := shift_right(v_3d, 1); else v_tm := shift_right(v_3d, 2); end if;
            if v_tm > 63 then s_t8m <= to_unsigned(63, 6); else s_t8m <= v_tm(5 downto 0); end if;
            s_ds2 <= s_ds;
            if s_ds2 = '1' then s_t8 <= signed(not resize(s_t8m, 7)) + 1;
            else s_t8 <= signed(resize(s_t8m, 7)); end if;
        end if;
    end process p_src;

    ---------------------------------------------------------------------------
    -- Per-line engine: 13 slots of 24 clocks on the shared multiplier compute the
    -- NEXT line's terms (started in the zone for line 0, and at each line start);
    -- the line registers take them at the line start
    ---------------------------------------------------------------------------
    p_pl : process(clk)
        variable v_p : unsigned(35 downto 0);
        variable v_w : signed(12 downto 0);
        variable v_u : unsigned(15 downto 0);
        variable v_e : signed(12 downto 0);
        variable v_c : integer range 0 to 2047;
    begin
        if rising_edge(clk) then
            s_gav_q <= g_avid;
            if s_zone = '1' and s_zc = 1858 then
                e_yn <= (others => '0');
            elsif g_start = '1' then
                e_yn <= e_yn + s_ys;
            end if;
            if (s_zone = '1' and s_zc = 1860) or g_start = '1' then pl_go <= '1'; else pl_go <= '0'; end if;

            if pl_go = '1' then
                pl_run <= '1'; pl_slot <= (others => '0'); pl_ph <= (others => '0');
                pl_y <= e_yn(18 downto 8); pl_first <= s_zone;
            elsif pl_run = '1' then
                if pl_ph = 23 then
                    pl_ph <= (others => '0');
                    if pl_slot = 12 then pl_run <= '0'; end if;
                    pl_slot <= pl_slot + 1;
                else
                    pl_ph <= pl_ph + 1;
                end if;
            end if;
            if pl_run = '1' and pl_ph = 1 then pl_pre <= '1'; else pl_pre <= '0'; end if;
            pl_ld <= pl_pre;

            -- the brick-row accumulator (reset with the line counter)
            if s_zone = '1' and s_zc = 1858 then
                e_rya <= (others => '0');
            elsif pl_run = '1' and pl_slot = 0 and pl_ph = 0 then
                e_rya <= e_rya + c_RS;
            end if;

            if pl_run = '1' then
                v_p := f_acc;
                if pl_slot = 0 then
                    -- set-up: |y - 576|, the brick row, the bar table, the wall's y term, the comb
                    case to_integer(pl_ph) is
                        when 0 =>
                            v_w := signed(resize(pl_y, 13)) - 576;
                            pl_lower <= not v_w(12);
                            v_w := f_abs(v_w);
                            pl_a <= unsigned(v_w(9 downto 0));
                            r_bar_a <= pl_y(8 downto 0) + unsigned(resize(c_roll, 9));
                            if pl_y > 600 then v_w := signed(resize(pl_y, 13)) - 600; else v_w := (others => '0'); end if;
                            pl_t <= unsigned(v_w(9 downto 0));
                            if resize(pl_y, 12) + c_cmb > 1080 then nx_comb <= '1'; else nx_comb <= '0'; end if;
                            pl_j <= e_rya(23 downto 16);
                            if pl_first = '1' or e_rya(23 downto 16) /= pl_jprev then nx_rst <= '1'; else nx_rst <= '0'; end if;
                            pl_jprev <= e_rya(23 downto 16);
                        when 1 =>
                            pl_wh <= pl_t - shift_right(pl_t, 2);
                            if pl_j(0) = '1' then nx_bx0 <= c_BX0 + to_unsigned(32768, 24); else nx_bx0 <= c_BX0; end if;
                            nx_lower <= pl_lower;
                        when 2 =>
                            pl_wh <= pl_wh + C_CI_WB;
                            pl_B <= unsigned(r_bar_q(9 downto 0));
                        when 3 =>
                            pl_ysb <= signed(resize(pl_y, 12)) - signed(resize(pl_B(9 downto 5), 12));
                        when 4 =>
                            if pl_B(0) = '1' and pl_ysb < C_CI_BYB then nx_bar <= '1'; else nx_bar <= '0'; end if;
                            nx_bright <= pl_B(1);
                            nx_sline  <= pl_B(0);
                            v_w := resize(pl_ysb, 13) - C_CI_BYT;
                            if v_w(12) = '1' then pl_ysb150 <= (others => '0'); else pl_ysb150 <= unsigned(v_w(9 downto 0)); end if;
                            pl_xb0 <= to_signed(C_CI_BXL, 13) + signed(shift_left(resize(pl_B(4 downto 2), 13), 6));
                        when 5 =>
                            pl_xb0 <= pl_xb0 + resize(c_roll, 13);
                        when others => null;
                    end case;
                elsif pl_ph = 20 then
                    case to_integer(pl_slot) is
                        when 1 => nx_K  <= v_p(22 downto 12);
                        when 2 => nx_Kg <= v_p(20 downto 8);
                        when 3 =>
                            v_u := v_p(15 downto 0) + c_run;
                            pl_tri <= v_u(14 downto 0) xor (14 downto 0 => v_u(15));
                        when 4 =>
                            v_u := v_p(29 downto 14) - c_As;
                            nx_zl <= v_u(15 downto 4);
                        when 5 => nx_eL <= v_p(19 downto 8);
                        when 6 =>
                            v_e := pl_xb0 + signed(resize(v_p(20 downto 8), 13));
                            nx_xb <= unsigned(v_e);
                        when 7 | 9 | 11 =>
                            if v_p(35 downto 17) /= 0 then pl_v10 <= (others => '1');
                            else pl_v10 <= v_p(16 downto 6); end if;
                        when 8  => nx_Wv1 <= to_signed(C_CI_W1, 12) - signed(resize(v_p(21 downto 12), 12));
                        when 10 => nx_Wv2 <= to_signed(C_CI_W2, 12) - signed(resize(v_p(21 downto 12), 12));
                        when others => nx_Wv3 <= to_signed(C_CI_W3, 12) - signed(resize(v_p(21 downto 12), 12));
                    end case;
                elsif pl_ph = 21 then
                    case to_integer(pl_slot) is
                        when 5 =>
                            if nx_eL > C_CI_WR then nx_eR <= to_unsigned(3840 + C_CI_WR, 13)(11 downto 0) - nx_eL;
                            else nx_eR <= to_unsigned(3840, 12); end if;
                        when 6 | 8 | 10 =>               -- the next blob's y distance: y - CY - dy
                            if pl_slot = 6 then v_c := C_CI_CY1; elsif pl_slot = 8 then v_c := C_CI_CY2; else v_c := C_CI_CY3; end if;
                            pl_sv <= signed(resize(pl_y, 13)) - to_signed(v_c, 13);
                        when others => null;
                    end case;
                elsif pl_ph = 22 then
                    case to_integer(pl_slot) is
                        when 6 | 8 | 10 => pl_sv <= pl_sv - resize(c_dy, 13);
                        when others => null;
                    end case;
                elsif pl_ph = 23 then
                    if pl_slot = 6 or pl_slot = 8 or pl_slot = 10 then
                        v_w := f_abs(pl_sv);
                        pl_as <= unsigned(v_w(10 downto 0));
                    end if;
                end if;
            end if;

            -- the next line's brick-row offset J from the hash ROM, in the blank after the line (s_lrd(3) takes
            -- the ROM's address; data two clocks later)
            if (s_gav_q = '1' and g_avid = '0') or (s_zone = '1' and s_zc = 2200) then
                s_lrd <= s_lrd(4 downto 0) & '1';
            else
                s_lrd <= s_lrd(4 downto 0) & '0';
            end if;
            if s_lrd(5) = '1' then nx_J <= unsigned(r_hj_q(7 downto 0)); end if;

            -- line registers
            if g_start = '1' then
                l_K <= nx_K; l_Kg <= nx_Kg; l_zl <= nx_zl; l_eL <= nx_eL; l_eR <= nx_eR; l_xb <= nx_xb;
                l_Wv1 <= nx_Wv1; l_Wv2 <= nx_Wv2; l_Wv3 <= nx_Wv3;
                l_comb <= nx_comb; l_bar <= nx_bar; l_bright <= nx_bright; l_sline <= nx_sline;
                l_lower <= nx_lower; l_rst <= nx_rst; l_J <= nx_J;
            end if;
        end if;
    end process p_pl;

    ---------------------------------------------------------------------------
    -- Per-pixel accumulators (loaded at the line start = pixel 0, stepped on
    -- the generated avid)
    ---------------------------------------------------------------------------
    p_acc : process(clk)
    begin
        if rising_edge(clk) then
            if g_start = '1' then
                if s_sd = '1' then
                    a_vx <= to_signed(480 - 1920, 13); a_x <= to_unsigned(480, 12);
                    a_ph <= to_unsigned((120 * C_CI_BXS * 4) mod 65536, 16);
                else
                    a_vx <= to_signed(-1920, 13); a_x <= (others => '0'); a_ph <= (others => '0');
                end if;
                a_xg <= c_XG0; a_bx <= nx_bx0;
                a_u1 <= c_U01; a_u2 <= c_U02; a_u3 <= c_U03; a_first <= '1';
            elsif g_avid = '1' then
                a_vx <= a_vx + signed(resize(s_xs, 13));
                a_x  <= a_x + s_xs;
                a_xg <= a_xg + signed(resize(c_GXS, 24));
                a_bx <= a_bx + c_BXS;
                a_ph <= a_ph + c_PHS;
                a_u1 <= a_u1 + signed(resize(c_US1, 22));
                a_u2 <= a_u2 + signed(resize(c_US2, 22));
                a_u3 <= a_u3 + signed(resize(c_US3, 22));
                a_first <= '0';
            end if;
        end if;
    end process p_acc;

    ---------------------------------------------------------------------------
    -- Pixel path (stage 0 = the accumulators)
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_vx : signed(12 downto 0);
        variable v_x16 : signed(15 downto 0);
        variable v_pw : unsigned(11 downto 0);
        variable v_r  : unsigned(15 downto 0);
        variable v_g  : unsigned(11 downto 0);
        variable v_l  : unsigned(3 downto 0);
        variable v_t  : signed(4 downto 0);
        variable v_gc : signed(7 downto 0);
    begin
        if rising_edge(clk) then
            -- 1: |x - 960| (px), |ring x| (one's complement), brick column and start, stripe phases, blob square
            --    ROM addresses, bar / wall / smear / mirror tests, the hash ROM address
            v_vx := a_vx xor (12 downto 0 => a_vx(12));
            p1_dpx <= unsigned(v_vx(11 downto 1));
            v_x16 := a_xg(23 downto 8) xor (15 downto 0 => a_xg(23));
            p1_axg <= unsigned(v_x16(14 downto 0));
            p1_bi <= a_bx(23 downto 16);
            if a_first = '1' or a_bx(23 downto 16) /= p1_bi then p1_bst <= '1'; else p1_bst <= '0'; end if;
            v_pw := a_ph(15 downto 4) + c_cw12;
            p1_w11 <= v_pw(11);
            if a_first = '1' or v_pw(11) /= p1_w11 then p1_wc <= '1'; else p1_wc <= '0'; end if;
            v_pw := a_ph(15 downto 4) + l_zl;
            p1_cl <= not v_pw(11);
            r_sq1_a <= f_ua(a_u1);
            r_sq2_a <= f_ua(a_u2);
            r_sq3_a <= f_ua(a_u3);
            if l_bar = '1' and s_smear = '0' and resize(a_x, 13) > l_xb then p1_bar <= '1'; else p1_bar <= '0'; end if;
            if a_x < l_eL then p1_wlL <= '1'; else p1_wlL <= '0'; end if;
            if a_x > l_eR then p1_wlR <= '1'; else p1_wlR <= '0'; end if;
            if a_x >= c_xsm then p1_sm <= '1'; else p1_sm <= '0'; end if;
            if s_lrd(3) = '1' then r_hj_a <= pl_j; else r_hj_a <= a_bx(23 downto 16) + l_J; end if;

            -- 2: pyramid field d, ring field r (Terrace: max), ring phase + the camera bend, wall latch
            if s_ter = '1' then
                if p1_dpx > l_K then p2_d <= resize(p1_dpx, 12); else p2_d <= resize(l_K, 12); end if;
                if p1_axg > l_Kg then v_r := resize(p1_axg, 16); else v_r := resize(l_Kg, 16); end if;
            else
                p2_d <= resize(p1_dpx, 12) + resize(l_K, 12);
                v_r := resize(p1_axg, 16) + resize(l_Kg, 16);
            end if;
            p2_r <= v_r(11 downto 0);
            p2_q <= unsigned(resize(c_rph, 12) + s_rb);
            if p1_wc = '1' then p2_wall <= p1_wlL or p1_wlR; end if;
            p2_wl <= not p1_w11; p2_cl <= p1_cl; p2_bi <= p1_bi; p2_bst <= p1_bst; p2_bar <= p1_bar; p2_sm <= p1_sm;

            -- 3: core / skirt / glow, glow distance, ring position, hash level, blob squares
            if p2_d < c_S then p3_core <= '1'; else p3_core <= '0'; end if;
            if l_lower = '1' and p2_d < c_S2 then p3_sk <= '1'; else p3_sk <= '0'; end if;
            if l_lower = '0' and p2_d >= c_S and p2_d < c_gS then p3_gl <= '1'; else p3_gl <= '0'; end if;
            v_g := c_gS - p2_d;
            p3_gi <= v_g(7 downto 0);
            p3_rb <= p2_r + p2_q;
            p3_hl <= unsigned(r_hj_q(9 downto 8));
            p3_sq1 <= unsigned(r_sq1_q(9 downto 0));
            p3_sq2 <= unsigned(r_sq2_q(9 downto 0));
            p3_sq3 <= unsigned(r_sq3_q(9 downto 0));
            p3_wall <= p2_wall; p3_wl <= p2_wl; p3_cl <= p2_cl; p3_bi <= p2_bi; p3_bst <= p2_bst;
            p3_bar <= p2_bar; p3_sm <= p2_sm;

            -- 4: brick level (ring base + hash + outline), blob terms, the camera tone and cloud bend
            v_l := unsigned(C_CI_BASE(to_integer(p3_rb(11 downto 8))));
            if p3_rb(7 downto 0) < C_CI_OUTL then
                p4_lev <= v_l + resize(p3_hl, 4) + 2;
            else
                p4_lev <= v_l + resize(p3_hl, 4);
            end if;
            p4_f1 <= f_fpos(l_Wv1, p3_sq1);
            p4_f2 <= f_fpos(l_Wv2, p3_sq2);
            p4_f3 <= f_fpos(l_Wv3, p3_sq3);
            p4_ot <= resize(c_off8, 8) - resize(s_t8, 8);
            p4_t8 <= s_t8;
            p4_cb <= s_cb;
            p4_core <= p3_core; p4_sk <= p3_sk; p4_gl <= p3_gl; p4_gi <= p3_gi;
            p4_wall <= p3_wall; p4_wl <= p3_wl; p4_cl <= p3_cl; p4_bi <= p3_bi; p4_bst <= p3_bst;
            p4_bar <= p3_bar; p4_sm <= p3_sm;

            -- 5: brick value (eighths), blob sums; the brick store's read address
            p5_v <= signed(shift_left(resize(p4_lev, 9), 3)) + resize(p4_ot, 9);
            p5_f12 <= resize(p4_f1, 11) + resize(p4_f2, 11);
            p5_f3b <= signed(resize(p4_f3, 12)) + resize(p4_cb, 12);
            s_st_ra <= p4_bi;
            p5_t8 <= p4_t8;
            p5_core <= p4_core; p5_sk <= p4_sk; p5_gl <= p4_gl; p5_gi <= p4_gi;
            p5_wall <= p4_wall; p5_wl <= p4_wl; p5_cl <= p4_cl; p5_bi <= p4_bi; p5_bst <= p4_bst;
            p5_bar <= p4_bar; p5_sm <= p4_sm;

            -- 6: clamp, the cloud field F
            if p5_v(8) = '1' then p6_v8 <= (others => '0');
            elsif p5_v(7) = '1' then p6_v8 <= (others => '1');
            else p6_v8 <= unsigned(p5_v(6 downto 0)); end if;
            p6_F <= signed(resize(p5_f12, 12)) + p5_f3b;
            p6_t8 <= p5_t8;
            p6_core <= p5_core; p6_sk <= p5_sk; p6_gl <= p5_gl; p6_gi <= p5_gi;
            p6_wall <= p5_wall; p6_wl <= p5_wl; p6_cl <= p5_cl; p6_bi <= p5_bi; p6_bst <= p5_bst;
            p6_bar <= p5_bar; p6_sm <= p5_sm;

            -- 7: brick hold (a row's first line holds each brick's first pixel and stores it; the other lines
            --    read the store); cloud contours
            if l_rst = '1' then
                if p6_bst = '1' then p7_vh <= p6_v8; p7_th <= p6_t8; end if;
            else
                p7_vh <= unsigned(r_st_q(6 downto 0)); p7_th <= signed(r_st_q(13 downto 7));
            end if;
            if p6_F > C_CI_T_CL then p7_cloud <= '1'; else p7_cloud <= '0'; end if;
            if p6_F <= C_CI_T_FR then p7_fr <= '1'; else p7_fr <= '0'; end if;
            if p6_F > signed(resize(c_hl, 12)) then p7_halo <= '1'; else p7_halo <= '0'; end if;
            if p6_F > signed(resize(c_hole, 12)) then p7_hole <= '1'; else p7_hole <= '0'; end if;
            p7_core <= p6_core; p7_sk <= p6_sk; p7_gl <= p6_gl; p7_gi <= p6_gi;
            p7_wall <= p6_wall; p7_wl <= p6_wl; p7_cl <= p6_cl;
            p7_bar <= p6_bar; p7_sm <= p6_sm;
            -- the store write (a row's first line, each brick's first pixel)
            s_st_we <= l_rst and p6_bst and s_gav_sr(5);
            s_st_wa <= p6_bi;
            s_st_wd <= "00" & std_logic_vector(p6_t8) & std_logic_vector(p6_v8);

            -- 8: ink tone step, glow index, the compose priority
            v_t := resize(shift_right(p7_th, 3), 5) + 4;
            if v_t(4) = '1' then p8_ti <= "000";
            elsif v_t(3) = '1' then p8_ti <= "111";
            else p8_ti <= unsigned(v_t(2 downto 0)); end if;
            v_gc := signed(resize(p7_gi(7 downto 2), 8)) + resize(shift_right(p7_th, 2), 8);
            if v_gc(7) = '1' then p8_gc <= (others => '0');
            elsif v_gc > 38 then p8_gc <= to_unsigned(38, 6);
            else p8_gc <= unsigned(v_gc(5 downto 0)); end if;
            p8_ink <= to_unsigned(10, 4);
            if p7_core = '1' then
                p8_sel <= "00";
            elsif p7_wall = '1' then
                p8_sel <= "01";
                if p7_wl = '1' then p8_ink <= to_unsigned(0, 4); else p8_ink <= to_unsigned(1, 4); end if;
            elsif p7_cloud = '1' and p7_halo = '0' then
                p8_sel <= "01";
                if p7_cl = '1' then p8_ink <= to_unsigned(2, 4);
                elsif p7_fr = '1' then p8_ink <= to_unsigned(9, 4);
                else p8_ink <= to_unsigned(3, 4); end if;
            elsif l_comb = '1' then
                p8_sel <= "01";
                if p7_wl = '1' then p8_ink <= to_unsigned(4, 4); else p8_ink <= to_unsigned(5, 4); end if;
            elsif p7_halo = '1' and p7_hole = '0' then
                p8_sel <= "01"; p8_ink <= to_unsigned(8, 4);
            elsif p7_bar = '1' then
                p8_sel <= "01";
                if l_bright = '1' then p8_ink <= to_unsigned(6, 4); else p8_ink <= to_unsigned(7, 4); end if;
            elsif p7_gl = '1' then
                p8_sel <= "10";
            elsif p7_hole = '1' then
                p8_sel <= "01";
            elsif p7_sk = '1' then
                p8_sel <= "00";
            else
                p8_sel <= "01";
            end if;
            p8_vh <= p7_vh; p8_sm <= p7_sm;

            -- 9: palette index (bricks 0..127, inks 128..215, glow 216..254); the stage-9 pixel's index
            case p8_sel is
                when "00"   => p9_idx <= '0' & p8_vh;
                when "10"   => p9_idx <= to_unsigned(216, 8) + p8_gc;
                when others => p9_idx <= '1' & p8_ink & p8_ti;
            end case;
            p9_sm <= p8_sm;
            if s_gav_sr(8) = '1' then
                p9_cnt <= p9_cnt + 1; p9_rc <= p9_rc - 1;
            else
                p9_cnt <= (others => '0'); p9_rc <= s_wm1;
            end if;

            -- 10: mirror line: write this pixel's index, read pixel W - 1 - i's
            m_we <= s_gav_sr(8) and not p9_cnt(10);
            m_wa <= p9_cnt(9 downto 0);
            m_wd <= std_logic_vector(p9_idx);
            m_ra <= p9_rc(9 downto 0);
            if s_mirror = '1' and p9_cnt >= s_wh then p10_ms <= '1'; else p10_ms <= '0'; end if;
            p10_idx <= p9_idx; p10_sm <= p9_sm;
            -- 11: RAM data
            p11_idx <= p10_idx; p11_ms <= p10_ms; p11_sm <= p10_sm;
            -- 12: the right half takes the mirrored index
            if p11_ms = '1' then p12_idx <= unsigned(r_m_q); else p12_idx <= p11_idx; end if;
            p12_sm <= p11_sm;
            -- 13: smear: on bar lines right of the pyramid's widest flank, hold the last brick colour
            if s_gav_sr(11) = '0' then
                h_v <= '0'; h_b <= '0';
                p13_idx <= p12_idx;
            elsif s_smear = '1' and l_sline = '1' and p12_sm = '1' and h_v = '1' then
                p13_idx <= h_H;
            else
                p13_idx <= p12_idx;
                if p12_idx(7) = '0' or h_b = '0' then h_H <= p12_idx; h_v <= '1'; end if;
                if p12_idx(7) = '0' then h_b <= '1'; end if;
            end if;
            -- 14: palette ROM address (entry 255: neutral black outside the generated avid); 15: ROM data;
            -- 16: fabric copy
            if s_gav_sr(12) = '1' then r_pal_a <= s_cold & p13_idx; else r_pal_a <= s_cold & x"FF"; end if;
            s_y16 <= unsigned(r_pal_q(9 downto 0));
            s_u16 <= unsigned(r_pal_q(19 downto 10));
            s_v16 <= unsigned(r_pal_q(29 downto 20));
            s_bxh <= s_bxh(6 downto 0) & s_gav_sr(14);
        end if;
    end process p_pix;

    ---------------------------------------------------------------------------
    -- Output conditioning: chroma [1 2 2 2 2 2 2 2 1]/16 (two adjacent 8-sums),
    -- luma [1 2 1]/4 (the palette's luma is already scaled x 13/16 toward
    -- black), the blanking gate.  The running sums snap
    -- back to neutral once 8 blank samples are in, so a glitched sample can't
    -- offset the chroma for good.
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_sc : unsigned(14 downto 0);
        variable v_sy : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            if s_bxh = "00000000" then
                s_boxu <= to_unsigned(4096, 14); s_boxv <= to_unsigned(4096, 14);
            else
                s_boxu <= s_boxu + s_u16 - s_csu8;
                s_boxv <= s_boxv + s_v16 - s_csv8;
            end if;
            s_boxud <= s_boxu; s_boxvd <= s_boxv;
            v_sc := resize(s_boxu, 15) + s_boxud; s_u22 <= v_sc(13 downto 4);   -- centre = stage 22
            v_sc := resize(s_boxv, 15) + s_boxvd; s_v22 <= v_sc(13 downto 4);
            s_yd1 <= s_y16; s_yd2 <= s_yd1; s_yd3 <= s_yd2; s_yd4 <= s_yd3; s_yd5 <= s_yd4; s_yd6 <= s_yd5;
            v_sy := resize(s_yd4, 12) + shift_left(resize(s_yd5, 12), 1) + resize(s_yd6, 12);
            s_yf <= v_sy(11 downto 2);                                            -- centre = stage 22
            -- 23: blanking gate (the stage-22 pixel's avid)
            if s_gav_sr(21) = '1' then
                s_yo <= s_yf;
                s_uo <= s_u22; s_vo <= s_v22;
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

end architecture citadel;
