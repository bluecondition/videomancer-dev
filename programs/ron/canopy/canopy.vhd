-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Canopy
-- Author:              czartroniks
--
-- Growth that lives in the bright and dies in the dark. Something grows down
-- the screen, one row of cells per generation (directed percolation): a cell
-- lives if one of the three cells above it lives and a random draw comes in
-- under the odds the camera sets for that spot, or, rarely, it is born from
-- nothing in the bright. In the bright the odds sit above the tipping point
-- and the growth fills in as lace that starts in fir-tree points; in the dark
-- they sit below it and threads that stray in from above thin out and stop.
-- Nothing is kept between frames: the screen is the whole history of one
-- growth, top to bottom, and the draws are the same every field, so the lace
-- holds still unless the camera moves or Fall scrolls the draws downward.
--
-- Engine (one stored line of cells, 1024 x 16: alive, above, age):
--   grid     cells of 2..8 1080-line units, a column DDA per pixel and a row
--            DDA per line with fixed steps per timing (SD and interlaced SD
--            clamp a cell to one field line)
--   camera   luma boxed over 8 pixels (4 at SD), sampled once per cell, a
--            one-pole slew down the screen per cell column (1024 x 16 line)
--   odds     tone = the level (inverted for Lives Dark), a curve of
--            steepness Contrast, scaled by Camera toward 'no camera' (curve
--            0), the odds window from Fertility
--   draws    a 32-bit hash per cell: (row x B) mixed once per row in blanking,
--            + column x A, mixed again (three shift-adds, three xor-shifts)
--   step     read three cells ahead; the new cell from the three parents
--            (shifted one cell sideways when Lean's draw says so)
--   display  white lace, the outline only, or an age palette (block RAM ROM)
--   output   luma drawn toward black, [1 2 1] on Y, U and V, blanking gate on
--            the program's own avid (parity-locked start; fixed width: the
--            longest source line of the previous field)
--
-- Latency: 32 clocks in every mode. processing_delay_clks = 32.
--
-- Register map:
--   registers_in(0)    K1 Cell      cell size 2 .. 8 (stepped)
--   registers_in(1)    K2 Contrast  how sharply the picture switches growth
--   registers_in(2)    K3 Sprout    births from nothing in the bright
--   registers_in(3)    K4 Lean      bipolar: the growth leans left / right
--   registers_in(4)    K5 Fall      bipolar: the draws stream down / up
--   registers_in(5)    K6 Camera    camera strength (0 = no camera: the bare threads)
--   registers_in(6)(0) S7  Fill     Lace / Outline
--   registers_in(6)(1) S8  Lives    Bright / Dark
--   registers_in(6)(2) S9  Colour   White / Age
--   registers_in(6)(3) S10 Roots    Top / Picture
--   registers_in(6)(4) S11 Source   Video / Osc
--   registers_in(7)    P12 Fertility the odds window across the tipping point
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture canopy of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 32;
    constant C_NRING : natural := 28;                     -- sync ring depth (latency 32)
    constant C_HA : unsigned(31 downto 0) := x"9E3779B1";   -- per-cell Weyl step
    constant C_HB : unsigned(31 downto 0) := x"85EBCA77";   -- per-row step

    ---------------------------------------------------------------------------
    -- Helpers
    ---------------------------------------------------------------------------
    -- a (signed) x g (unsigned), the full product: one add row per bit of g
    function f_mul(a : signed; g : unsigned) return signed is
        constant n : natural := a'length;
        constant m : natural := g'length;
        variable aa  : signed(n downto 0);
        variable gg  : unsigned(m - 1 downto 0);
        variable acc : signed(n downto 0);
        variable sh  : signed(n downto 0);
        variable p   : signed(n + m - 1 downto 0);
    begin
        aa  := resize(a, n + 1);
        gg  := g;
        acc := (others => '0');
        if gg(0) = '1' then
            acc := aa;
        end if;
        for k in 1 to m - 1 loop
            p(k - 1) := acc(0);
            sh := shift_right(acc, 1);
            if gg(k) = '1' then
                acc := sh + aa;
            else
                acc := sh;
            end if;
        end loop;
        p(n + m - 1 downto m - 1) := acc;
        return p;
    end function;

    -- a glide: 1/8 of the way to the knob each field (10.3)
    function f_glide(g : unsigned(12 downto 0); k : unsigned(9 downto 0)) return unsigned is
        variable d : signed(13 downto 0);
        variable n : signed(13 downto 0);
    begin
        d := signed(resize(k & "000", 14)) - signed(resize(g, 14));
        n := signed(resize(g, 14)) + shift_right(d, 3);
        return unsigned(n(12 downto 0));
    end function;

    type t_pal is array (0 to 255) of std_logic_vector(31 downto 0);
    constant C_PAL : t_pal := (
        x"3398959F", x"33888D9F", x"3368859F", x"33487D9F", x"333875A0", x"33186DA0", x"32F865A0", x"32D85DA0",
        x"32C855A0", x"32A84DA1", x"328845A1", x"32783DA1", x"325835A1", x"32382DA1", x"322825A1", x"32081DA2",
        x"31E815A2", x"31D80DA2", x"31B805A2", x"3197FDA2", x"3177F5A3", x"3167E9A3", x"3147E1A3", x"3127D9A3",
        x"3117D1A3", x"30F7C9A3", x"30D7C1A4", x"30C7B9A4", x"30A7B1A4", x"3087A9A4", x"3077A1A4", x"305799A5",
        x"303791A5", x"301789A5", x"300781A5", x"2FE779A5", x"2FC771A5", x"2FB769A6", x"2F9761A6", x"2F7759A6",
        x"2F6751A6", x"2F4749A6", x"2F2741A7", x"2F0739A7", x"2EF731A7", x"2ED729A7", x"2EB721A7", x"2EA719A8",
        x"2E8711A8", x"2E6709A8", x"2E5701A8", x"2E36F9A8", x"2E16F1A8", x"2E06E9A9", x"2DE6E1A9", x"2DC6D9A9",
        x"2DA6D1A9", x"2D96C9A9", x"2D76C1AA", x"2D56B9AA", x"2D46B1AA", x"2D26A9AA", x"2D06A1AA", x"2CF699AA",
        x"2CD691AB", x"2CB689AB", x"2CA67DAB", x"2C8675AB", x"2C666DAB", x"2C4665AC", x"2C365DAC", x"2C1655AC",
        x"2BF64DAC", x"2BE645AC", x"2BC63DAC", x"2BA635AD", x"2B962DAD", x"2B7625AD", x"2B561DAD", x"2B4615AD",
        x"2B260DAE", x"2B0605AE", x"2AE5FDAE", x"2AD5F5AE", x"2AB5EDAE", x"2A95E5AF", x"2A85DDAF", x"2A65D5AF",
        x"2A45CDAF", x"2A35C5AF", x"2A15BDAF", x"29F5B5B0", x"29E5ADB0", x"29C5A5B0", x"29A59DB0", x"298595B0",
        x"29758DB1", x"295585B1", x"29357DB1", x"292575B1", x"29056DB1", x"28E565B1", x"28D55DB2", x"28B555B2",
        x"28954DB2", x"287545B2", x"28653DB2", x"284535B3", x"28252DB3", x"281525B3", x"27F519B3", x"27D511B3",
        x"27C509B3", x"27A501B4", x"2784F9B4", x"2774F1B4", x"2754E9B4", x"2734E1B4", x"2714D9B5", x"2704D1B5",
        x"26E4C9B5", x"26C4C1B5", x"26B4B9B5", x"2694B1B6", x"2674A9B6", x"2664A1B6", x"264499B6", x"262491B6",
        x"260491B8", x"25E491BA", x"25C495BD", x"25A499C0", x"25749DC2", x"2554A1C5", x"2534A5C8", x"2504A9CB",
        x"24E4ADCD", x"24C4B1D0", x"24A4B1D3", x"2474B5D5", x"2454B9D8", x"2434BDDB", x"2414C1DD", x"23E4C5E0",
        x"23C4C9E3", x"23A4CDE5", x"2384D1E8", x"2354D1EB", x"2334D5ED", x"2314D9F0", x"22F4DDF3", x"22C4E1F6",
        x"22A4E5F8", x"2284E9FB", x"2264EDFE", x"2234F200", x"2214F203", x"21F4F606", x"21D4FA08", x"21A4FE0B",
        x"2185020E", x"21650610", x"21450A13", x"21150E16", x"20F51218", x"20D5161B", x"20B5161E", x"20851A21",
        x"20651E23", x"20452226", x"20252629", x"1FF52A2B", x"1FD52E2E", x"1FB53231", x"1F953633", x"1F653636",
        x"1F453A39", x"1F253E3B", x"1F05423E", x"1ED54641", x"1EB54A43", x"1E954E46", x"1E755249", x"1E45564C",
        x"1E25564E", x"1E055A51", x"1DE55E54", x"1DB56256", x"1D956659", x"1D756A5C", x"1D556E5E", x"1D257261",
        x"1D057664", x"1CE57666", x"1CC57A69", x"1C957E6C", x"1C75826E", x"1C558671", x"1C358A74", x"1C058E77",
        x"1BE59279", x"1BC5967C", x"1BA5967F", x"1B759A81", x"1B559E84", x"1B35A287", x"1B15A689", x"1AE5AA8C",
        x"1AC5AE8F", x"1AA5B291", x"1A85B694", x"1A55BA97", x"1A35BA99", x"1A15BE9C", x"19F5C29F", x"19C5C6A2",
        x"19A5CAA4", x"1985CEA7", x"1965D2AA", x"1935D6AC", x"1915DAAF", x"18F5DAB2", x"18D5DEB4", x"18A5E2B7",
        x"1885E6BA", x"1865EABC", x"1845EEBF", x"1815F2C2", x"17F5F6C5", x"17D5FAC7", x"17B5FACA", x"1785FECD",
        x"176602CF", x"174606D2", x"17260AD5", x"16F60ED7", x"16D612DA", x"16B616DD", x"16961ADF", x"16661AE2",
        x"16461EE5", x"162622E7", x"160626EA", x"15D62AED", x"15B62EF0", x"159632F2", x"157636F5", x"15463AF8",
        x"15263AFA", x"15063EFD", x"14D64300", x"14B64702", x"14964B05", x"14764F08", x"1446530A", x"1426570D");

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_line is array (0 to 1023) of std_logic_vector(15 downto 0);
    type t_ry   is array (0 to 255) of std_logic_vector(3 downto 0);

    signal r_c   : t_line := (others => (others => '0'));   -- the cells: age(10:2), above(1), alive(0)
    signal r_s   : t_line := (others => (others => '0'));   -- camera slew per cell column, 10.2
    signal r_ry  : t_ry   := (others => (others => '0'));   -- syncs

    signal s_cq   : std_logic_vector(15 downto 0) := (others => '0');
    signal s_sq   : std_logic_vector(15 downto 0) := (others => '0');
    signal s_ry_q : std_logic_vector(3 downto 0) := (others => '0');
    signal s_rom  : std_logic_vector(31 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_c  : signal is true;
    attribute no_rw_check of r_s  : signal is true;
    attribute no_rw_check of r_ry : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_sd      : std_logic := '0';
    signal s_sx      : unsigned(9 downto 0) := to_unsigned(256, 10);
    signal s_sy      : unsigned(10 downto 0) := to_unsigned(256, 11);
    signal s_ks      : unsigned(1 downto 0) := "11";
    signal s_slow, s_r50 : std_logic := '0';
    signal s_wm1     : unsigned(10 downto 0) := to_unsigned(1919, 11);   -- generated avid width - 1
    signal s_hc, s_hmax : unsigned(10 downto 0) := (others => '0');
    signal s_vstep_x : unsigned(2 downto 0) := (others => '0');
    signal s_vstep_y : unsigned(11 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Input side
    ---------------------------------------------------------------------------
    signal s1_y : unsigned(9 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn : std_logic := '1';
    signal s2_y : unsigned(9 downto 0) := (others => '0');
    signal s_av   : std_logic_vector(3 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_fc   : unsigned(9 downto 0) := (others => '0');

    -- camera box
    signal s_yd   : unsigned(9 downto 0) := (others => '0');
    signal s_p1, s_p1a, s_p1b : unsigned(10 downto 0) := (others => '0');
    signal s_p2, s_p2a, s_p2b, s_p2c, s_p2d : unsigned(11 downto 0) := (others => '0');
    signal s_p3   : unsigned(12 downto 0) := (others => '0');
    signal s_lc   : unsigned(9 downto 0) := (others => '0');

    -- generated avid (parity-locked start, fixed-width end)
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');
    signal gv     : std_logic_vector(0 to 3) := (others => '0');

    -- G-time stream (gv(3) = a pixel at G) and its delays
    signal d_acc  : unsigned(11 downto 0) := (others => '0');
    signal d_st   : std_logic := '0';
    signal d_c    : unsigned(9 downto 0) := (others => '0');
    signal t_rs, t_lt, t_in, t_px, t_p1 : std_logic_vector(0 to 22) := (others => '0');

    -- per line
    signal l_first, l_gen : std_logic := '1';
    signal l_racc : unsigned(11 downto 0) := (others => '0');
    signal l_rowb : unsigned(31 downto 0) := (others => '0');
    signal l_cl   : unsigned(9 downto 0) := (others => '0');
    signal s_yb   : unsigned(31 downto 0) := (others => '0');
    signal f_first, f_gen : std_logic := '1';
    signal f_cl, f_cl2 : unsigned(10 downto 0) := (others => '0');

    -- camera slew
    signal s_sa   : unsigned(9 downto 0) := (others => '0');
    type t_a10 is array (1 to 4) of unsigned(9 downto 0);
    signal s_sad  : t_a10 := (others => (others => '0'));
    signal s_lcd  : t_a10 := (others => (others => '0'));
    signal s_sqq  : unsigned(11 downto 0) := (others => '0');
    signal s_sdf  : signed(12 downto 0) := (others => '0');
    signal s_sold : unsigned(11 downto 0) := (others => '0');
    signal s_snew : unsigned(11 downto 0) := (others => '0');

    -- odds
    signal o_d    : signed(10 downto 0) := (others => '0');
    signal o_e0, o_e1, o_e2 : signed(14 downto 0) := (others => '0');
    signal o_vs, o_s1, o_u1 : signed(13 downto 0) := (others => '0');
    signal o_s    : unsigned(5 downto 0) := (others => '0');
    signal o_sb   : unsigned(5 downto 0) := (others => '0');
    signal o_pl, o_ph : signed(12 downto 0) := (others => '0');
    signal o_bl, o_bh : signed(10 downto 0) := (others => '0');
    signal o_p    : unsigned(9 downto 0) := (others => '0');
    signal o_bt   : unsigned(11 downto 0) := (others => '0');

    -- hash
    signal h_w    : unsigned(31 downto 0) := (others => '0');
    signal h_r    : unsigned(31 downto 0) := (others => '0');
    signal h_m1, h_m2, h_m3, h_m4, h_m5, h_m6 : unsigned(31 downto 0) := (others => '0');

    -- the stored line, the window and the step
    signal c_ra   : unsigned(9 downto 0) := (others => '0');
    signal c_gt, c_bz : std_logic := '0';
    signal c_bzd  : std_logic_vector(10 to 12) := (others => '0');
    signal c_qq   : std_logic_vector(10 downto 0) := (others => '0');
    type t_win is array (0 to 4) of std_logic_vector(10 downto 0);
    signal w      : t_win := (others => (others => '0'));
    signal x_par, x_opn, x_brn, x_rt, x_ab : std_logic := '0';
    signal x_a1, x_a2, x_a3 : unsigned(8 downto 0) := (others => '0');
    signal x_st   : std_logic_vector(10 downto 0) := (others => '0');
    signal y_al, y_par, y_ab : std_logic := '0';
    signal y_pag  : unsigned(8 downto 0) := (others => '0');
    signal y_st   : std_logic_vector(10 downto 0) := (others => '0');
    signal z_n    : std_logic_vector(10 downto 0) := (others => '0');
    signal z_st   : std_logic_vector(10 downto 0) := (others => '0');
    signal c_wa   : unsigned(9 downto 0) := (others => '0');
    type t_dw is array (0 to 2) of std_logic_vector(10 downto 0);
    signal dw     : t_dw := (others => (others => '0'));

    -- display
    signal v_vis  : std_logic_vector(16 to 18) := (others => '0');
    signal v_pa   : unsigned(7 downto 0) := (others => '0');
    signal v_rom  : std_logic_vector(31 downto 0) := (others => '0');
    signal s_d    : unsigned(9 downto 0) := (others => '0');
    signal s_iu, s_iv, s_iu1, s_iv1 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_yo, s_w1, s_w2, s_fy : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_u1, s_u2, s_fu : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_x1, s_x2, s_fv : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_ryf  : std_logic_vector(3 downto 0) := (others => '1');

    ---------------------------------------------------------------------------
    -- Controls, once a field
    ---------------------------------------------------------------------------
    signal s_sq_f : std_logic_vector(6 downto 1) := (others => '0');
    signal s_init : std_logic := '0';
    signal s_zone : unsigned(2 downto 0) := to_unsigned(1, 3);
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal g_k2, g_k3, g_k4, g_k5, g_k6, g_p12 : unsigned(12 downto 0) := (others => '0');
    signal f_gain : unsigned(8 downto 0) := (others => '0');
    signal f_v2   : unsigned(9 downto 0) := (others => '0');
    signal f_g    : unsigned(7 downto 0) := (others => '0');
    signal f_ga   : unsigned(16 downto 0) := (others => '0');
    signal f_g2   : unsigned(11 downto 0) := (others => '0');
    signal f_t63, f_t47 : unsigned(14 downto 0) := (others => '0');
    signal f_top, f_topb : unsigned(5 downto 0) := (others => '0');
    signal f_a, f_b : unsigned(9 downto 0) := (others => '0');
    signal f_lo, f_hi : unsigned(9 downto 0) := (others => '0');
    signal f_dw   : unsigned(8 downto 0) := (others => '0');
    signal f_spr  : unsigned(6 downto 0) := (others => '0');
    signal f_a4, f_a5 : unsigned(8 downto 0) := (others => '0');
    signal f_s4, f_s5, f_z4, f_z5 : std_logic := '0';
    signal f_lean : unsigned(7 downto 0) := (others => '0');
    signal f_c8   : unsigned(11 downto 0) := (others => '0');
    signal f_cs   : unsigned(11 downto 0) := to_unsigned(768, 12);
    signal f_inc  : unsigned(3 downto 0) := to_unsigned(3, 4);
    signal f_sp   : unsigned(13 downto 0) := (others => '0');
    signal f_facc : signed(15 downto 0) := (others => '0');
    signal f_sb   : unsigned(31 downto 0) := (others => '0');

    signal s_out : t_video_stream_yuv444_30b;

begin

    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4 | 8 | 12 => s_sd <= '1'; s_sx <= to_unsigned(512, 10);
                                       s_vstep_x <= "100";
                when 5 | 6 | 14     => s_sd <= '0'; s_sx <= to_unsigned(384, 10);
                                       s_vstep_x <= "011";
                when others         => s_sd <= '0'; s_sx <= to_unsigned(256, 10);
                                       s_vstep_x <= "010";
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0          => s_sy <= to_unsigned(1138, 11); s_ks <= "01";   -- 480i
                when 4          => s_sy <= to_unsigned(576, 11);  s_ks <= "10";   -- 480p
                when 8          => s_sy <= to_unsigned(960, 11);  s_ks <= "01";   -- 576i
                when 12         => s_sy <= to_unsigned(480, 11);  s_ks <= "10";   -- 576p
                when 5 | 6 | 14 => s_sy <= to_unsigned(384, 11);  s_ks <= "11";   -- 720p
                when 1 | 2 | 10 => s_sy <= to_unsigned(512, 11);  s_ks <= "10";   -- 1080i
                when others     => s_sy <= to_unsigned(256, 11);  s_ks <= "11";   -- 1080p
            end case;
            s_vstep_y <= resize(s_sy, 12);
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 => s_slow <= '0'; s_r50 <= '0';   -- 60 fields
                when 1 | 5 | 8 | 12          => s_slow <= '0'; s_r50 <= '1';   -- 50
                when 11 | 3 | 9              => s_slow <= '1'; s_r50 <= '1';   -- 25, 24
                when others                  => s_slow <= '1'; s_r50 <= '0';   -- 30
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Input side: latch, vertical blanking, Osc source, sync ring, camera box
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_ls : std_logic;
        variable v_xp, v_yi, v_u1, v_u2 : unsigned(11 downto 0);
        variable v_t1 : unsigned(7 downto 0);
        variable v_t2 : unsigned(6 downto 0);
        variable v_yb : unsigned(9 downto 0);
        variable v_p10 : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- c1: input latch
            s1_y  <= unsigned(data_in.y);
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s_av(1) <= data_in.avid;
            s_av(2) <= s_av(1);
            s_av(3) <= s_av(2);

            -- the line width: the longest source line of the field, taken in vertical blanking
            if s_av(1) = '1' then
                if s_hc /= 2047 then
                    s_hc <= s_hc + 1;
                end if;
            else
                s_hc <= (others => '0');
                if s_av(2) = '1' and s_hc > s_hmax then
                    s_hmax <= s_hc;
                end if;
            end if;
            if s_fld = '1' then
                if s_hmax /= 0 then
                    s_wm1 <= s_hmax - 1;
                end if;
                s_hmax <= (others => '0');
            end if;

            -- vertical blanking = no active video for 1024 clocks
            s_fld <= '0';
            if s_av(1) = '1' then
                s_nav <= (others => '0');
            elsif s_nav(10) = '0' then
                s_nav <= s_nav + 1;
                if s_nav = 1023 then
                    s_fld <= '1';
                end if;
            end if;

            -- virtual coordinates (1080-line units) for the Osc source
            v_ls := data_in.avid and not s_av(1);
            if v_ls = '1' then
                s_vx <= (others => '0');
                if s_nav(10) = '1' then
                    s_vy <= (others => '0');
                else
                    s_vy <= s_vy + resize(s_vstep_y, 19);
                end if;
            else
                s_vx <= s_vx + resize(s_vstep_x, 13);
            end if;
            v_yi := resize(s_vy(18 downto 8), 12);
            s_o1 <= v_yi + resize(s_fc, 12);
            s_o2 <= v_yi - resize(s_fc & '0', 12);

            -- c2: the source. Osc = two sets of slow diagonal bands
            v_xp := s_vx(12 downto 1);
            v_u1 := v_xp + s_o1;
            v_u2 := v_xp - s_o2;
            if v_u1(8) = '1' then v_t1 := not v_u1(7 downto 0); else v_t1 := v_u1(7 downto 0); end if;
            if v_u2(7) = '1' then v_t2 := not v_u2(6 downto 0); else v_t2 := v_u2(6 downto 0); end if;
            if s_sw(4) = '1' then
                s2_y <= to_unsigned(64, 10) + resize(v_t1 & '0', 10) + resize(v_t2 & '0', 10);
            else
                s2_y <= s1_y;
            end if;

            s_wp <= s_wp + 1;

            -- c3..c5: box of 8 (pair, four, eight; the middle four, doubled, at SD); black outside the line
            if s_av(2) = '1' then
                v_yb := s2_y;
            else
                v_yb := to_unsigned(64, 10);
            end if;
            s_yd  <= v_yb;
            s_p1  <= resize(v_yb, 11) + resize(s_yd, 11);
            s_p1a <= s_p1;
            s_p1b <= s_p1a;
            s_p2  <= resize(s_p1, 12) + resize(s_p1b, 12);
            s_p2a <= s_p2;
            s_p2b <= s_p2a;
            s_p2c <= s_p2b;
            s_p2d <= s_p2c;
            if s_sd = '1' then
                s_p3 <= s_p2b & '0';
            else
                s_p3 <= resize(s_p2, 13) + resize(s_p2d, 13);
            end if;
            -- c6: the level above black
            v_p10 := s_p3(12 downto 3);
            if v_p10 < 64 then
                s_lc <= (others => '0');
            else
                s_lc <= v_p10 - 64;
            end if;
        end if;
    end process;

    -- syncs: written at c1, out of the ring at c30, in fabric c31, at the output c32
    p_rry : process(clk)
    begin
        if rising_edge(clk) then
            r_ry(to_integer(s_wp)) <= '0' & s1_fn & s1_vs & s1_hs;
            s_ry_q <= r_ry(to_integer(s_wp - C_NRING));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Generated avid: starts 3 or 4 clocks after the source's avid rise,
    -- whichever keeps the hsync -> start parity at the source's usual value
    -- (saturating vote); ends after the width of the previous field's longest
    -- source line, or at hsync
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
            if (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') then
                g_avid <= '1';
                g_cnt  <= (others => '0');
            elsif g_avid = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = s_wm1 or g_hsr = '1' then
                    g_avid <= '0';
                end if;
            end if;
            gv(0) <= g_avid;
            gv(1 to 3) <= gv(0 to 2);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- G-time: the column DDA (gv(3) = a pixel), three pre-strobes before each
    -- line (gv(0..2) rising), the per-line latches, the row DDA at line end
    ---------------------------------------------------------------------------
    p_grid : process(clk)
        variable v_n  : unsigned(11 downto 0);
        variable v_r  : unsigned(12 downto 0);
        variable v_rs, v_lt, v_p1 : std_logic;
    begin
        if rising_edge(clk) then
            -- column DDA: d_st / d_c describe the pixel at G next clock
            if gv(2) = '1' and gv(3) = '0' then
                d_acc <= (others => '0');
                d_st  <= '1';
                d_c   <= (others => '0');
            elsif gv(2) = '1' then
                v_n := d_acc + resize(s_sx, 12);
                if v_n >= f_cs then
                    d_acc <= v_n - f_cs;
                    d_st  <= '1';
                    d_c   <= d_c + 1;
                else
                    d_acc <= v_n;
                    d_st  <= '0';
                end if;
            else
                d_st <= '0';
            end if;

            -- the G-time flags and their delays
            v_p1 := gv(0) and not gv(1);                                  -- pre-strobe -3
            v_lt := (gv(2) and not gv(3)) or gv(3);                       -- pre-strobe -1 or a pixel
            v_rs := (gv(0) and not gv(3)) or (gv(3) and d_st);            -- any strobe
            -- slew read address at G: 0 at pre-strobe -1, cell k + 1 at strobe k
            if v_lt = '0' then
                s_sa <= (others => '1');
            elsif v_rs = '1' then
                s_sa <= s_sa + 1;
            end if;
            t_rs(0) <= v_rs;
            t_lt(0) <= v_lt;
            t_in(0) <= gv(0) or gv(3);                                    -- pre-strobes and pixels
            t_px(0) <= gv(3);
            t_p1(0) <= v_p1;
            t_rs(1 to 22) <= t_rs(0 to 21);
            t_lt(1 to 22) <= t_lt(0 to 21);
            t_in(1 to 22) <= t_in(0 to 21);
            t_px(1 to 22) <= t_px(0 to 21);
            t_p1(1 to 22) <= t_p1(0 to 21);

            -- per-line latches at pre-strobe -3 (the pipeline has drained by then)
            if v_p1 = '1' then
                f_first <= l_first;
                f_gen   <= l_gen;
                f_cl    <= resize(l_cl, 11);
                f_cl2   <= resize(l_cl, 11) + 2;
            end if;

            -- row DDA, at the end of each line for the next; the field starts from row 0
            if s_fld = '1' then
                l_first <= '1';
                l_gen   <= '1';
                l_racc  <= (others => '0');
                l_rowb  <= (others => '0');
            elsif gv(3) = '1' and gv(2) = '0' then
                l_cl    <= d_c;
                l_first <= '0';
                v_r := resize(l_racc, 13) + resize(s_sy, 13);
                if v_r >= resize(f_cs, 13) then
                    l_racc <= resize(v_r - resize(f_cs, 13), 12);
                    l_gen  <= '1';
                    l_rowb <= l_rowb + C_HB;
                else
                    l_racc <= v_r(11 downto 0);
                    l_gen  <= '0';
                end if;
            end if;
            s_yb <= l_rowb - f_sb;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Camera slew: one value per cell column, read at G, written back at G+4
    -- (read address = cell + 1 at each strobe; the write is never at the read)
    ---------------------------------------------------------------------------
    p_sram : process(clk)
    begin
        if rising_edge(clk) then
            if t_rs(4) = '1' and t_lt(4) = '1' then
                r_s(to_integer(s_sad(4))) <= "0000" & std_logic_vector(s_snew);
            end if;
            s_sq <= r_s(to_integer(s_sa));
        end if;
    end process;

    p_slew2 : process(clk)
        variable v_l4 : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            -- G+1 .. G+4: addresses and samples ride along
            s_sad(1) <= s_sa;
            s_sad(2 to 4) <= s_sad(1 to 3);
            s_lcd(1) <= s_lc;
            s_lcd(2 to 4) <= s_lcd(1 to 3);
            -- G+2: fabric copy of the read
            s_sqq <= unsigned(s_sq(11 downto 0));
            -- G+3: the difference
            v_l4 := signed(resize(s_lcd(2) & "00", 13));
            s_sdf  <= v_l4 - signed(resize(s_sqq, 13));
            s_sold <= s_sqq;
            -- G+4: one pole (the first line of a field takes the sample as it is)
            case s_ks is
                when "01"   => v_l4 := signed(resize(s_sold, 13)) + shift_right(s_sdf, 1);
                when "10"   => v_l4 := signed(resize(s_sold, 13)) + shift_right(s_sdf, 2);
                when others => v_l4 := signed(resize(s_sold, 13)) + shift_right(s_sdf, 3);
            end case;
            if f_first = '1' then
                s_snew <= s_lcd(3) & "00";
            else
                s_snew <= unsigned(v_l4(11 downto 0));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Odds: the level at G+5 .. G+11 odds and birth threshold
    ---------------------------------------------------------------------------
    p_odds : process(clk)
        variable v_e  : signed(23 downto 0);
        variable v_q  : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            -- G+5: tone about the curve's middle (Lives Dark: the tone inverted)
            if s_sw(1) = '1' then
                o_d <= to_signed(451, 11) - signed(resize(s_snew(11 downto 2), 11));
            else
                o_d <= signed(resize(s_snew(11 downto 2), 11)) - to_signed(425, 11);
            end if;
            -- G+6: x (Contrast's gain x Camera), in three parts
            o_e0 <= f_mul(o_d, f_g2(3 downto 0));
            o_e1 <= f_mul(o_d, f_g2(7 downto 4));
            o_e2 <= f_mul(o_d, f_g2(11 downto 8));
            -- G+7
            v_e  := resize(o_e0, 24) + shift_left(resize(o_e1, 24), 4) + shift_left(resize(o_e2, 24), 8);
            o_vs <= v_e(23 downto 10);
            -- G+8: + the curve's middle and the birth curve's start (both x Camera)
            o_s1 <= o_vs + signed(resize(f_gain(8 downto 3), 14));
            o_u1 <= o_vs + signed(resize(f_gain(8 downto 4), 14));
            -- G+9: the curve (0 .. 63 x Camera) and the birth curve (0 .. 47 x Camera)
            if o_s1 < 0 then
                o_s <= (others => '0');
            elsif o_s1 > signed(resize(f_top, 14)) then
                o_s <= f_top;
            else
                o_s <= unsigned(o_s1(5 downto 0));
            end if;
            if o_u1 < 0 then
                o_sb <= (others => '0');
            elsif o_u1 > signed(resize(f_topb, 14)) then
                o_sb <= f_topb;
            else
                o_sb <= unsigned(o_u1(5 downto 0));
            end if;
            -- G+10: the window x curve, the sprout x curve, in halves
            o_pl <= f_mul(signed(resize(f_dw, 10)), o_s(2 downto 0));
            o_ph <= f_mul(signed(resize(f_dw, 10)), o_s(5 downto 3));
            o_bl <= f_mul(signed(resize(f_spr, 8)), o_sb(2 downto 0));
            o_bh <= f_mul(signed(resize(f_spr, 8)), o_sb(5 downto 3));
            -- G+11
            v_q  := resize(o_pl, 17) + shift_left(resize(o_ph, 17), 3);
            o_p  <= f_lo + resize(unsigned(v_q(15 downto 6)), 10);
            v_q  := resize(o_bl, 17) + shift_left(resize(o_bh, 17), 3);
            o_bt <= resize(unsigned(v_q(15 downto 5)), 12);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Draws: (row x B) mixed once per row in blanking, then (that + column x A)
    -- mixed per cell; hw at G+5, the draws at G+11
    ---------------------------------------------------------------------------
    p_hash : process(clk)
        variable v_x : unsigned(31 downto 0);
    begin
        if rising_edge(clk) then
            if t_rs(5) = '1' and t_lt(5) = '1' then
                h_w <= h_w + C_HA;
            elsif t_lt(5) = '0' then
                h_w <= h_r;
            end if;
            if t_p1(5) = '1' then
                h_r <= h_m6;
            end if;
            if t_in(5) = '0' then
                v_x := s_yb;
            else
                v_x := h_w;
            end if;
            h_m1 <= v_x + shift_left(v_x, 10);
            h_m2 <= h_m1 xor shift_right(h_m1, 6);
            h_m3 <= h_m2 + shift_left(h_m2, 3);
            h_m4 <= h_m3 xor shift_right(h_m3, 11);
            h_m5 <= h_m4 + shift_left(h_m4, 15);
            h_m6 <= h_m5 xor shift_right(h_m5, 13);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The stored line: read three cells ahead at G+8, the window at G+11
    ---------------------------------------------------------------------------
    p_cram : process(clk)
    begin
        if rising_edge(clk) then
            if f_gen = '1' and t_rs(14) = '1' and t_lt(14) = '1' then
                r_c(to_integer(c_wa)) <= "00000" & z_n;
            end if;
            s_cq <= r_c(to_integer(c_ra));
        end if;
    end process;

    p_step : process(clk)
        variable v_sh : std_logic;
        variable v_a, v_b, v_c : std_logic_vector(10 downto 0);
        variable v_al : std_logic;
        variable v_ag : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- G+8: read address = strobe + 3 (0, 1, 2 at the three pre-strobes)
            if t_in(7) = '0' then
                c_ra <= (others => '1');
            elsif t_rs(7) = '1' then
                c_ra <= c_ra + 1;
            end if;
            -- G+9: beyond the last cell? (reads, and the cell being made)
            if resize(c_ra, 11) > f_cl then c_gt <= '1'; else c_gt <= '0'; end if;
            if resize(c_ra, 11) > f_cl2 then c_bz <= '1'; else c_bz <= '0'; end if;
            c_bzd(10) <= c_bz;
            c_bzd(11 to 12) <= c_bzd(10 to 11);
            -- G+10: fabric copy, dead beyond the line and on a field's first line
            if c_gt = '1' or f_first = '1' then
                c_qq <= (others => '0');
            else
                c_qq <= s_cq(10 downto 0);
            end if;
            -- G+11: the window, cells k-1 .. k+3 (w(4) .. w(0))
            if t_in(10) = '0' then
                w <= (others => (others => '0'));
            elsif t_rs(10) = '1' then
                w(0) <= c_qq;
                w(1 to 4) <= w(0 to 3);
            end if;

            -- G+12: parents of cell k+1 (shifted one cell when Lean's draw says so), the draws
            if unsigned(h_m6(9 downto 2)) < f_lean then v_sh := '1'; else v_sh := '0'; end if;
            if v_sh = '1' and f_s4 = '1' then          -- lean right: parents up-left
                v_a := w(4); v_b := w(3); v_c := w(2);
            elsif v_sh = '1' then                      -- lean left: parents up-right
                v_a := w(2); v_b := w(1); v_c := w(0);
            else
                v_a := w(3); v_b := w(2); v_c := w(1);
            end if;
            x_par <= v_a(0) or v_b(0) or v_c(0);
            x_a1  <= unsigned(v_a(10 downto 2));
            x_a2  <= unsigned(v_b(10 downto 2));
            x_a3  <= unsigned(v_c(10 downto 2));
            if unsigned(h_m6(31 downto 22)) < o_p then x_opn <= '1'; else x_opn <= '0'; end if;
            if unsigned(h_m6(21 downto 10)) < o_bt then x_brn <= '1'; else x_brn <= '0'; end if;
            if unsigned(h_m6(31 downto 22)) < 307 then x_rt <= '1'; else x_rt <= '0'; end if;
            x_ab <= w(2)(0);
            x_st <= w(2);

            -- G+13: alive, the oldest parent
            if c_bzd(12) = '1' then
                v_al := '0';
            elsif f_first = '1' then
                v_al := (x_rt and not s_sw(3)) or x_brn;
            else
                v_al := (x_par and x_opn) or x_brn;
            end if;
            y_al  <= v_al;
            y_par <= x_par and not f_first;
            if x_a1 >= x_a2 and x_a1 >= x_a3 then
                y_pag <= x_a1;
            elsif x_a2 >= x_a3 then
                y_pag <= x_a2;
            else
                y_pag <= x_a3;
            end if;
            y_ab <= x_ab and not f_first;
            y_st <= x_st;

            -- G+14: the new cell: age = oldest parent + the cell height, 0 for a sprout without parents
            v_ag := resize(y_pag, 10) + resize(f_inc, 10);
            if y_al = '1' and y_par = '1' then
                if v_ag(9) = '1' then
                    z_n(10 downto 2) <= (others => '1');
                else
                    z_n(10 downto 2) <= std_logic_vector(v_ag(8 downto 0));
                end if;
            else
                z_n(10 downto 2) <= (others => '0');
            end if;
            z_n(1) <= y_ab;
            z_n(0) <= y_al;
            z_st <= y_st;

            -- write address at G+14 = cell k+1
            if t_lt(13) = '0' then
                c_wa <= (others => '1');
            elsif t_rs(13) = '1' then
                c_wa <= c_wa + 1;
            end if;

            -- G+15: the display window, cells k-1, k, k+1 (new on a generation line, stored otherwise)
            if t_in(14) = '0' then
                dw <= (others => (others => '0'));
            elsif t_rs(14) = '1' then
                if t_lt(14) = '0' then
                    dw(0) <= (others => '0');
                elsif f_gen = '1' then
                    dw(0) <= z_n;
                else
                    dw(0) <= z_st;
                end if;
                dw(1 to 2) <= dw(0 to 1);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Display and output
    ---------------------------------------------------------------------------
    p_pal : process(clk)
    begin
        if rising_edge(clk) then
            s_rom <= C_PAL(to_integer(v_pa));
        end if;
    end process;

    p_out : process(clk)
        variable v_s  : unsigned(11 downto 0);
        variable v_vs : std_logic;
    begin
        if rising_edge(clk) then
            -- G+16: drawn? (Outline: only cells with a dead neighbour left, right or above); palette address
            if s_sw(0) = '1' and dw(2)(0) = '1' and dw(0)(0) = '1' and dw(1)(1) = '1' then
                v_vs := '0';
            else
                v_vs := dw(1)(0);
            end if;
            v_vis(16) <= v_vs;
            v_pa <= unsigned(dw(1)(10 downto 3));
            v_vis(17 to 18) <= v_vis(16 to 17);
            -- G+17: the ROM; G+18: fabric copy
            v_rom <= s_rom;

            -- G+19: compose (black / neutral outside the line)
            if t_px(18) = '0' or v_vis(18) = '0' then
                s_d  <= (others => '0');
                s_iu <= to_unsigned(512, 10);
                s_iv <= to_unsigned(512, 10);
            elsif s_sw(2) = '1' then
                s_d  <= unsigned(v_rom(29 downto 20));
                s_iu <= unsigned(v_rom(19 downto 10));
                s_iv <= unsigned(v_rom(9 downto 0));
            else
                s_d  <= to_unsigned(876, 10);
                s_iu <= to_unsigned(512, 10);
                s_iv <= to_unsigned(512, 10);
            end if;

            -- G+20: luma drawn toward black (x 13/16); chroma waits
            s_yo  <= to_unsigned(64, 10) + s_d - resize(s_d(9 downto 3), 10) - resize(s_d(9 downto 4), 10);
            s_iu1 <= s_iu;
            s_iv1 <= s_iv;

            -- G+22: [1 2 1] / 4 on Y, U, V (centred on the pixel of G+20)
            s_w1 <= s_yo;
            s_w2 <= s_w1;
            v_s  := resize(s_yo, 12) + resize(s_w1 & '0', 12) + resize(s_w2, 12) + 2;
            s_fy <= v_s(11 downto 2);
            s_u1 <= s_iu1;
            s_u2 <= s_u1;
            v_s  := resize(s_iu1, 12) + resize(s_u1 & '0', 12) + resize(s_u2, 12) + 2;
            s_fu <= v_s(11 downto 2);
            s_x1 <= s_iv1;
            s_x2 <= s_x1;
            v_s  := resize(s_iv1, 12) + resize(s_x1 & '0', 12) + resize(s_x2, 12) + 2;
            s_fv <= v_s(11 downto 2);

            -- syncs: ring out c30, fabric c31
            s_ryf <= s_ry_q;

            -- G+23 = c32 (on a line whose avid is on its usual parity): gate on the program's own avid
            if t_px(22) = '1' then
                s_out.y <= std_logic_vector(s_fy);
                s_out.u <= std_logic_vector(s_fu);
                s_out.v <= std_logic_vector(s_fv);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= t_px(22);
            s_out.field_n <= s_ryf(2);
            s_out.vsync_n <= s_ryf(1);
            s_out.hsync_n <= s_ryf(0);
        end if;
    end process;

    data_out <= s_out;

    ---------------------------------------------------------------------------
    -- Controls: taken once a field in vertical blanking, one small step a clock
    ---------------------------------------------------------------------------
    p_fld : process(clk)
        variable v_k   : unsigned(9 downto 0);
        variable v_z   : unsigned(11 downto 0);
        variable v_in  : boolean;
        variable v_a   : unsigned(9 downto 0);
        variable v_sp  : unsigned(13 downto 0);
        variable v_c8  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            s_sq_f <= s_sq_f(5 downto 1) & s_fld;

            -- step 0: switches, the stepped Cell knob, the glides (1/8 a field; the first field loads)
            if s_fld = '1' then
                s_sw <= registers_in(6)(4 downto 0);
                v_k  := unsigned(registers_in(0));
                v_z  := resize(v_k & '0', 12) + resize(v_k, 12) + 256;          -- 3 k + 256
                v_in := (v_z(8 downto 0) >= 24 and v_z(8 downto 0) < 488) or v_k < 8 or v_k > 1015;
                if v_in or s_init = '0' then
                    s_zone <= v_z(11 downto 9);
                end if;
                s_init <= '1';
                if s_init = '0' then
                    g_k2  <= unsigned(registers_in(1)) & "000";
                    g_k3  <= unsigned(registers_in(2)) & "000";
                    g_k4  <= unsigned(registers_in(3)) & "000";
                    g_k5  <= unsigned(registers_in(4)) & "000";
                    g_k6  <= unsigned(registers_in(5)) & "000";
                    g_p12 <= unsigned(registers_in(7)) & "000";
                else
                    g_k2 <= f_glide(g_k2, unsigned(registers_in(1)));
                    g_k3 <= f_glide(g_k3, unsigned(registers_in(2)));
                    g_k4 <= f_glide(g_k4, unsigned(registers_in(3)));
                    g_k5 <= f_glide(g_k5, unsigned(registers_in(4)));
                    g_k6 <= f_glide(g_k6, unsigned(registers_in(5)));
                    g_p12 <= f_glide(g_p12, unsigned(registers_in(7)));
                end if;
                if s_slow = '1' then
                    s_fc <= s_fc + 2;
                else
                    s_fc <= s_fc + 1;
                end if;
            end if;

            -- step 1: gain, curve input, the P12 halves, sprout, Lean, Fall
            if s_sq_f(1) = '1' then
                f_c8   <= (resize(s_zone, 4) + 2) & "00000000";
                f_gain <= resize(g_k6(12 downto 5), 9) + resize(g_k6(12 downto 12), 9);
                f_v2   <= g_k2(12 downto 3) - resize(g_k2(12 downto 5), 10);
                if g_p12(12) = '1' then
                    f_a <= to_unsigned(512, 10);
                    f_b <= resize(g_p12(11 downto 3), 10);
                else
                    f_a <= g_p12(12 downto 3);
                    f_b <= (others => '0');
                end if;
                if g_k3(12 downto 3) < 384 then
                    f_spr <= resize(g_k3(12 downto 8), 7);
                else
                    f_spr <= to_unsigned(12, 7) + resize(g_k3(12 downto 6) - 48, 7);
                end if;
                if g_k4(12) = '1' then
                    f_s4 <= '1';
                    f_a4 <= g_k4(11 downto 3);
                else
                    f_s4 <= '0';
                    f_a4 <= not g_k4(11 downto 3);
                end if;
                if g_k5(12) = '1' then
                    f_s5 <= '1';
                    f_a5 <= g_k5(11 downto 3);
                else
                    f_s5 <= '0';
                    f_a5 <= not g_k5(11 downto 3);
                end if;
            end if;

            -- step 2: cell height, curve gain, Lean's odds, Fall's speed; P12 first terms
            if s_sq_f(2) = '1' then
                if f_c8 >= resize(s_sy, 12) then
                    f_cs <= f_c8;
                else
                    f_cs <= resize(s_sy, 12);
                end if;
                case to_integer(f_v2(9 downto 7)) is
                    when 0      => f_g <= resize(("1" & f_v2(6 downto 2)) srl 3, 8);
                    when 1      => f_g <= resize(("1" & f_v2(6 downto 2)) srl 2, 8);
                    when 2      => f_g <= resize(("1" & f_v2(6 downto 2)) srl 1, 8);
                    when 3      => f_g <= resize("1" & f_v2(6 downto 2), 8);
                    when 4      => f_g <= resize(("1" & f_v2(6 downto 2)) & "0", 8);
                    when 5      => f_g <= ("1" & f_v2(6 downto 2)) & "00";
                    when others => f_g <= to_unsigned(252, 8);      -- the knob's last count
                end case;
                -- distance from the centre: k - 512 above it, 511 - k below
                if f_a4 < 16 then
                    f_lean <= (others => '0');
                    f_z4 <= '1';
                else
                    f_lean <= resize(shift_right(f_a4 - 16, 1), 8);
                    f_z4 <= '0';
                end if;
                if f_a5 < 16 then
                    f_z5 <= '1';
                    f_sp <= (others => '0');
                else
                    f_z5 <= '0';
                    v_a  := resize(f_a5 - 16, 10);
                    v_sp := resize("1" & v_a(5 downto 1), 14);
                    f_sp <= shift_right(shift_left(v_sp, to_integer(v_a(8 downto 6))), 1);
                end if;
                f_lo <= to_unsigned(390, 10) + resize(f_a(9 downto 2), 10);
                f_hi <= to_unsigned(563, 10) + resize(f_a(9 downto 2), 10);
                -- Camera's curve top, 63 G
                f_t63 <= shift_left(resize(f_gain, 15), 6) - resize(f_gain, 15);
            end if;

            -- step 3: field-rate scaling of Fall; P12 second terms
            if s_sq_f(3) = '1' then
                if s_slow = '1' then
                    f_sp <= shift_left(f_sp, 1);
                end if;
                f_lo <= f_lo - resize(f_a(9 downto 6), 10);
                f_hi <= f_hi - resize(f_a(9 downto 5), 10);
                f_inc <= f_cs(11 downto 8);
                -- Contrast's gain x Camera, three bits of G a step; the birth curve's top, 47 G
                f_ga  <= resize(f_g * f_gain(2 downto 0), 17);
                f_t47 <= f_t63 - shift_left(resize(f_gain, 15), 4);
                f_top <= f_t63(13 downto 8);
            end if;

            -- step 4
            if s_sq_f(4) = '1' then
                if s_r50 = '1' then
                    f_sp <= f_sp + resize(f_sp(13 downto 2), 14);
                end if;
                f_lo <= f_lo + resize(f_b(9 downto 4), 10);
                f_hi <= f_hi + resize(f_b(9 downto 1), 10);
                f_ga <= f_ga + shift_left(resize(f_g * f_gain(5 downto 3), 17), 3);
                f_topb <= f_t47(13 downto 8);
            end if;

            -- step 5: the scroll moves on; P12 last terms
            if s_sq_f(5) = '1' then
                if f_z5 = '0' then
                    if f_s5 = '1' then
                        f_facc <= f_facc + signed(resize(f_sp, 16));
                    else
                        f_facc <= f_facc - signed(resize(f_sp, 16));
                    end if;
                end if;
                f_lo <= f_lo + resize(f_b(9 downto 7), 10);
                f_hi <= f_hi - resize(f_b(9 downto 3), 10);
                f_ga <= f_ga + shift_left(resize(f_g * f_gain(8 downto 6), 17), 6);
            elsif s_sq_f(6) = '1' then
                f_dw <= resize(f_hi - f_lo, 9);
                f_g2 <= f_ga(15 downto 4);
            -- the scroll, one cell row a clock until it is back in range
            elsif f_facc >= signed(resize(f_cs, 16)) then
                f_facc <= f_facc - signed(resize(f_cs, 16));
                f_sb   <= f_sb + C_HB;
            elsif f_facc < 0 then
                f_facc <= f_facc + signed(resize(f_cs, 16));
                f_sb   <= f_sb - C_HB;
            end if;
        end if;
    end process;

end architecture;
