-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Beads
-- Author:              czartroniks
--
-- A bead curtain with the picture on it. The picture is strung on hanging
-- threads; on each thread a bead runs downward for as long as the picture
-- keeps its colour, and the whole curtain swings.
--
-- Engine:
--   threads  the screen is ruled into threads (Threads, 11.5 .. 31.5 pixels of
--            a 1080-line screen apart) and into unit rows half a thread tall
--   measure  on every line each thread's middle 4, 8 or 16 pixels are
--            averaged; down a unit row the lines are averaged again (half the
--            new line, half the old). Camera strength applied
--   beads    on a unit row's last line each thread decides: the row joins
--            the thread's bead while its distance from the bead's own colour
--            (|dY| + (|dU| + |dV|) / 2) stays under Run, else it starts a new
--            bead in the row's colour. A bead is at most 63 rows (the joints
--            staggered thread to thread). Last field's breaks are kept, one bit
--            a decision, and move the threshold a quarter either way
--   draw     two unit rows behind. A row's entry holds the colour of the bead
--            in the row before and whether that row begins and ends a bead,
--            which is all the row before needs to be drawn. Per pixel:
--            x' = x - A(y) sin(kx x + phi(y)) (the swing), stepped as a place
--            in the thread; u = offset from the thread's middle / half width;
--            v = distance into a rounded end / radius (per line); lit when
--            u^2 + v^2 <= 1. The same sum darkens the bead toward its edge;
--            a highlight runs down its left side
--   colour   the picture's own or two inks blended by brightness, on a black
--            or white ground; [1 2 1] on Y, U and V, blanked outside a
--            generated avid (parity-locked start)
--
-- Latency: 24 clocks in every mode. processing_delay_clks = 24.
--
-- Register map:
--   registers_in(0)    K1 Threads  thread spacing
--   registers_in(1)    K2 Gap      space between threads and between beads
--   registers_in(2)    K3 Breeze   how far the curtain swings
--   registers_in(3)    K4 Speed    how fast the wave travels
--   registers_in(4)    K5 Palette  natural / vivid / glass / wood / bone / jade / amber / neon
--   registers_in(5)    K6 Video    camera strength
--   registers_in(6)(0) S7  Finish  Glass / Matte
--   registers_in(6)(1) S8  Thread  Shown / Hidden
--   registers_in(6)(2) S9  Ground  Black / White
--   registers_in(6)(3) S10 Beads   Discs / Pearls (shortest bead one row or two)
--   registers_in(6)(4) S11 Source  Video / Osc
--   registers_in(7)    P12 Run     how much the colour may change before a bead ends
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture beads of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 24;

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

    -- a held knob follows once it is 4 or more counts away
    function f_move(k, h : unsigned(9 downto 0)) return boolean is
        variable d : signed(10 downto 0);
    begin
        d := signed(resize(k, 11)) - signed(resize(h, 11));
        return not (d(10 downto 2) = "000000000" or d(10 downto 2) = "111111111");
    end function;

    -- a glide: g += (k - g) / 8, g in eighths of a count
    function f_glide(k : unsigned(9 downto 0); g : unsigned(12 downto 0)) return unsigned is
        variable d : signed(13 downto 0);
        variable s : signed(13 downto 0);
    begin
        d := signed('0' & k & "000") - signed('0' & g);
        s := signed('0' & g) + shift_right(d, 3);
        return unsigned(s(12 downto 0));
    end function;

    function f_vstep_y(t : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case to_integer(unsigned(t)) is
            when 0          => return to_unsigned(1138, 12);  -- 480i
            when 4          => return to_unsigned(576, 12);   -- 480p
            when 8          => return to_unsigned(960, 12);   -- 576i
            when 12         => return to_unsigned(480, 12);   -- 576p
            when 5 | 6 | 14 => return to_unsigned(384, 12);   -- 720p
            when 1 | 2 | 10 => return to_unsigned(512, 12);   -- 1080i
            when others     => return to_unsigned(256, 12);   -- 1080p
        end case;
    end function;

    function f_clamp10(v : signed) return unsigned is
    begin
        if v < 0 then
            return to_unsigned(0, 10);
        elsif v > 1023 then
            return to_unsigned(1023, 10);
        else
            return unsigned(v(9 downto 0));
        end if;
    end function;

    -- x squared as a lookup (a multiplier of x by x gives adders with both inputs on one net, which
    -- the stock router cannot route)
    function f_sqt(x : unsigned) return unsigned is
        variable v : unsigned(2 * x'length - 1 downto 0) := (others => '0');
    begin
        for i in 0 to 2 ** x'length - 1 loop
            if to_integer(x) = i then
                v := to_unsigned(i * i, 2 * x'length);
            end if;
        end loop;
        return v;
    end function;

    ---------------------------------------------------------------------------
    -- Tables
    --   C_ROM  a quarter sine wave; reciprocals
    --   C_PAL  the palettes
    ---------------------------------------------------------------------------
    -- 0 .. 255: a quarter sine wave (255 = 1); 256 + n: 2048 / n
    type t_rom is array (0 to 511) of std_logic_vector(7 downto 0);
    constant C_ROM : t_rom := (
        x"01", x"02", x"04", x"05", x"07", x"09", x"0A", x"0C", x"0D", x"0F", x"10", x"12", x"14", x"15", x"17", x"18",
        x"1A", x"1B", x"1D", x"1E", x"20", x"22", x"23", x"25", x"26", x"28", x"29", x"2B", x"2C", x"2E", x"2F", x"31",
        x"33", x"34", x"36", x"37", x"39", x"3A", x"3C", x"3D", x"3F", x"40", x"42", x"43", x"45", x"46", x"48", x"49",
        x"4B", x"4C", x"4E", x"4F", x"51", x"52", x"54", x"55", x"57", x"58", x"5A", x"5B", x"5D", x"5E", x"5F", x"61",
        x"62", x"64", x"65", x"67", x"68", x"69", x"6B", x"6C", x"6E", x"6F", x"71", x"72", x"73", x"75", x"76", x"78",
        x"79", x"7A", x"7C", x"7D", x"7E", x"80", x"81", x"82", x"84", x"85", x"86", x"88", x"89", x"8A", x"8C", x"8D",
        x"8E", x"90", x"91", x"92", x"93", x"95", x"96", x"97", x"99", x"9A", x"9B", x"9C", x"9E", x"9F", x"A0", x"A1",
        x"A2", x"A4", x"A5", x"A6", x"A7", x"A8", x"AA", x"AB", x"AC", x"AD", x"AE", x"AF", x"B0", x"B2", x"B3", x"B4",
        x"B5", x"B6", x"B7", x"B8", x"B9", x"BA", x"BB", x"BC", x"BD", x"BF", x"C0", x"C1", x"C2", x"C3", x"C4", x"C5",
        x"C6", x"C7", x"C8", x"C9", x"CA", x"CA", x"CB", x"CC", x"CD", x"CE", x"CF", x"D0", x"D1", x"D2", x"D3", x"D4",
        x"D4", x"D5", x"D6", x"D7", x"D8", x"D9", x"DA", x"DA", x"DB", x"DC", x"DD", x"DD", x"DE", x"DF", x"E0", x"E1",
        x"E1", x"E2", x"E3", x"E3", x"E4", x"E5", x"E6", x"E6", x"E7", x"E8", x"E8", x"E9", x"E9", x"EA", x"EB", x"EB",
        x"EC", x"EC", x"ED", x"EE", x"EE", x"EF", x"EF", x"F0", x"F0", x"F1", x"F1", x"F2", x"F2", x"F3", x"F3", x"F4",
        x"F4", x"F5", x"F5", x"F6", x"F6", x"F6", x"F7", x"F7", x"F8", x"F8", x"F8", x"F9", x"F9", x"F9", x"FA", x"FA",
        x"FA", x"FB", x"FB", x"FB", x"FB", x"FC", x"FC", x"FC", x"FC", x"FD", x"FD", x"FD", x"FD", x"FD", x"FE", x"FE",
        x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"E4", x"CD", x"BA", x"AB", x"9E", x"92", x"89",
        x"80", x"78", x"72", x"6C", x"66", x"62", x"5D", x"59", x"55", x"52", x"4F", x"4C", x"49", x"47", x"44", x"42",
        x"40", x"3E", x"3C", x"3B", x"39", x"37", x"36", x"35", x"33", x"32", x"31", x"30", x"2F", x"2E", x"2D", x"2C",
        x"2B", x"2A", x"29", x"28", x"27", x"27", x"26", x"25", x"25", x"24", x"23", x"23", x"22", x"22", x"21", x"21",
        x"20", x"20", x"1F", x"1F", x"1E", x"1E", x"1D", x"1D", x"1C", x"1C", x"1C", x"1B", x"1B", x"1B", x"1A", x"1A",
        x"1A", x"19", x"19", x"19", x"18", x"18", x"18", x"18", x"17", x"17", x"17", x"17", x"16", x"16", x"16", x"16",
        x"15", x"15", x"15", x"15", x"14", x"14", x"14", x"14", x"14", x"14", x"13", x"13", x"13", x"13", x"13", x"12",
        x"12", x"12", x"12", x"12", x"12", x"12", x"11", x"11", x"11", x"11", x"11", x"11", x"11", x"10", x"10", x"10",
        x"10", x"10", x"10", x"10", x"10", x"0F", x"0F", x"0F", x"0F", x"0F", x"0F", x"0F", x"0F", x"0F", x"0E", x"0E",
        x"0E", x"0E", x"0E", x"0E", x"0E", x"0E", x"0E", x"0E", x"0D", x"0D", x"0D", x"0D", x"0D", x"0D", x"0D", x"0D",
        x"0D", x"0D", x"0D", x"0D", x"0C", x"0C", x"0C", x"0C", x"0C", x"0C", x"0C", x"0C", x"0C", x"0C", x"0C", x"0C",
        x"0C", x"0C", x"0C", x"0B", x"0B", x"0B", x"0B", x"0B", x"0B", x"0B", x"0B", x"0B", x"0B", x"0B", x"0B", x"0B",
        x"0B", x"0B", x"0B", x"0B", x"0A", x"0A", x"0A", x"0A", x"0A", x"0A", x"0A", x"0A", x"0A", x"0A", x"0A", x"0A",
        x"0A", x"0A", x"0A", x"0A", x"0A", x"0A", x"0A", x"0A", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09",
        x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09", x"09",
        x"09", x"08", x"08", x"08", x"08", x"08", x"08", x"08", x"08", x"08", x"08", x"08", x"08", x"08", x"08", x"08");
    -- picture (1) / inks (0), vivid, ink at black Y U V, ink at white Y U V (BT.601)
    type t_pal is array (0 to 7, 0 to 7) of natural range 0 to 1023;
    constant C_PAL : t_pal := (
        (1, 0, 64, 512, 512, 828, 512, 512),    -- Natural
        (1, 1, 64, 512, 512, 828, 512, 512),    -- Vivid
        (1, 1, 300, 512, 512, 840, 512, 512),    -- Glass
        (0, 0, 153, 476, 556, 764, 361, 609),    -- Wood
        (0, 0, 110, 521, 511, 800, 471, 530),    -- Bone
        (0, 0, 167, 518, 443, 800, 470, 423),    -- Jade
        (0, 0, 178, 446, 607, 726, 231, 668),    -- Amber
        (0, 0, 437, 600, 879, 705, 648, 172));    -- Neon

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r32 is array (0 to 255) of std_logic_vector(31 downto 0);
    type t_e32 is array (0 to 511) of std_logic_vector(31 downto 0);
    type t_rhd is array (0 to 2047) of std_logic_vector(15 downto 0);

    signal r_m : t_r32 := (others => (others => '0'));     -- thread: the unit row's mean so far, Y U V
    signal r_s : t_r32 := (others => (others => '0'));     -- thread: bead colour Y U V & rows (6) & began last row (1)
    signal r_e : t_e32 := (others => (others => '0'));     -- row parity & thread: begins (1) & ends (1) & Y U V
    signal r_h : t_rhd := (others => (others => '0'));     -- last field's breaks, a bit a decision

    signal s_mq, s_sq, s_eq : std_logic_vector(31 downto 0) := (others => '0');
    signal s_hq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_rq : std_logic_vector(7 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_m : signal is true;
    attribute no_rw_check of r_s : signal is true;
    attribute no_rw_check of r_e : signal is true;
    attribute no_rw_check of r_h : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vstep_x : unsigned(2 downto 0) := "010";
    signal s_vstep_y : unsigned(11 downto 0) := (others => '0');
    signal s_wm1     : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_fstep   : unsigned(3 downto 0) := (others => '0');
    signal s_st4     : unsigned(4 downto 0) := to_unsigned(8, 5);        -- a pixel in quarter half-units
    signal s_dth     : unsigned(4 downto 0) := to_unsigned(14, 5);       -- the wave's angle a pixel, 1/16384 turn
    signal s_wvh     : unsigned(11 downto 0) := to_unsigned(3840, 12);   -- the screen's width in half units
    signal s_cls     : std_logic_vector(1 downto 0) := "00";

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start, fixed-width end): aurora / cubist
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Input side ("tN" = N clocks after data_in; g_avid is t4, s_av(i) is t(4 + i))
    ---------------------------------------------------------------------------
    signal s1_y, s1_u, s1_v, s2_y, s3_e : unsigned(9 downto 0) := (others => '0');
    signal s2_u, s2_v, s3_u, s3_v, s4_u, s4_v : unsigned(7 downto 0) := (others => '0');
    signal s4_l   : unsigned(8 downto 0) := (others => '0');
    signal s5_y, s5_u, s5_v : unsigned(7 downto 0) := (others => '0');
    type t_sy is array (natural range <>) of std_logic_vector(2 downto 0);
    signal s_sy   : t_sy(1 to 23) := (others => (others => '0'));
    signal s_av   : std_logic_vector(19 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Measure ("Ak" = k clocks after the last pixel of a thread's sample)
    ---------------------------------------------------------------------------
    signal s_pc   : unsigned(4 downto 0) := (others => '0');             -- pixel in the thread
    signal s_ju   : unsigned(7 downto 0) := (others => '0');             -- thread
    signal s_uph  : unsigned(6 downto 0) := (others => '0');             -- place in the thread, half units
    signal s_tv   : std_logic := '0';
    signal s_wc, s_nthr : unsigned(7 downto 0) := (others => '0');
    signal s_acy, s_acu, s_acv : unsigned(11 downto 0) := (others => '0');
    signal s_smy, s_smu, s_smv : unsigned(11 downto 0) := (others => '0');
    signal s_p    : std_logic_vector(7 downto 0) := (others => '0');
    signal s_j0, s_j1, s_j2, s_j3, s_j4, s_j5 : unsigned(7 downto 0) := (others => '0');
    signal s_my, s_mu, s_mv : unsigned(7 downto 0) := (others => '0');
    signal s_mq1, s_sq1, s_ref : std_logic_vector(31 downto 0) := (others => '0');
    signal s_ny, s_nu, s_nv : unsigned(7 downto 0) := (others => '0');
    signal s_xy, s_xu, s_xv : unsigned(7 downto 0) := (others => '0');
    signal s_ady, s_adu, s_adv : unsigned(7 downto 0) := (others => '0');
    signal s_hb   : std_logic := '0';
    signal s_d, s_te : unsigned(8 downto 0) := (others => '0');
    signal s_k    : unsigned(15 downto 0) := (others => '0');
    signal s_hq2, s_hnew : std_logic_vector(15 downto 0) := (others => '0');

    signal s_mwe, s_swe, s_ewe, s_hwe : std_logic := '0';
    signal s_mwa, s_swa : unsigned(7 downto 0) := (others => '0');
    signal s_ewa  : unsigned(8 downto 0) := (others => '0');
    signal s_hwa  : unsigned(10 downto 0) := (others => '0');
    signal s_mwd, s_swd, s_ewd : std_logic_vector(31 downto 0) := (others => '0');
    signal s_hwd  : std_logic_vector(15 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Lines and unit rows ("_n" = the next line's, "_l" = this line's)
    ---------------------------------------------------------------------------
    signal s_yan  : unsigned(12 downto 0) := (others => '0');            -- the line's top in its row, 1/256 unit
    signal s_rown : unsigned(8 downto 0) := (others => '0');
    signal s_fst_n, s_dec_n, s_top : std_logic := '0';
    signal s_fst_l, s_dec_l, s_row0_l, s_bkw_l, s_drw_l : std_logic := '0';
    signal s_lst  : unsigned(3 downto 0) := (others => '0');
    signal s_yy, s_yt, s_yo : unsigned(7 downto 0) := (others => '0');
    signal s_vyq  : unsigned(10 downto 0) := (others => '0');
    signal s_ma, s_mb : unsigned(7 downto 0) := (others => '0');
    signal s_ml, s_mh : signed(12 downto 0) := (others => '0');
    signal s_vb, s_vt, s_vo : unsigned(5 downto 0) := (others => '0');
    signal s_an   : unsigned(7 downto 0) := (others => '0');
    signal s_phn  : unsigned(9 downto 0) := (others => '0');
    signal s_v2t_n, s_v2b_n, s_v2o_n : unsigned(10 downto 0) := (others => '0');
    signal s_v2t_l, s_v2b_l, s_v2o_l : unsigned(10 downto 0) := (others => '0');
    signal s_app  : std_logic := '0';

    ---------------------------------------------------------------------------
    -- Draw
    ---------------------------------------------------------------------------
    signal s_th   : unsigned(13 downto 0) := (others => '0');
    signal s_ra   : unsigned(8 downto 0) := (others => '0');
    signal s4_sg, s5_sg, s6_sg, s7_sg : std_logic := '0';
    signal s6_sin : unsigned(7 downto 0) := (others => '0');
    signal s7_pl, s7_ph : signed(12 downto 0) := (others => '0');
    signal s8_dx, s9_dx : signed(10 downto 0) := (others => '0');
    signal s9_inc, s9_incm : signed(11 downto 0) := (others => '0');
    signal s10_ph : signed(11 downto 0) := (others => '0');
    signal s10_jd : signed(9 downto 0) := (others => '0');
    signal s_al   : unsigned(7 downto 0) := (others => '0');
    signal s_phl  : unsigned(9 downto 0) := (others => '0');
    signal s_nc   : unsigned(3 downto 0) := (others => '0');
    signal s_nld  : std_logic := '0';
    signal s11_lx : signed(8 downto 0) := (others => '0');
    signal s11_ea : unsigned(8 downto 0) := (others => '0');
    signal s11_ok, s12_ok, s13_ok, s14_ok, s15_ok : std_logic := '0';
    signal s12_th, s13_th, s14_th, s15_th, s16_th, s17_th, s18_th, s19_th, s20_th : std_logic := '0';
    signal s12_ul, s12_uh : signed(12 downto 0) := (others => '0');
    signal s13_e  : std_logic_vector(31 downto 0) := (others => '0');
    signal s13_u  : signed(6 downto 0) := (others => '0');
    signal s13_ua : unsigned(5 downto 0) := (others => '0');
    signal s14_sq : unsigned(11 downto 0) := (others => '0');
    signal s14_sm : unsigned(5 downto 0) := (others => '0');
    signal s14_v2 : unsigned(10 downto 0) := (others => '0');
    signal s14_c, s15_c, s16_c : std_logic_vector(23 downto 0) := (others => '0');
    signal s14_sp, s15_sp, s16_sp, s17_sp, s18_sp, s19_sp, s20_sp : unsigned(2 downto 0) := (others => '0');
    signal s15_s  : unsigned(12 downto 0) := (others => '0');
    signal s15_vh : unsigned(3 downto 0) := (others => '0');
    signal s16_lit, s17_lit, s18_lit, s19_lit, s20_lit : std_logic := '0';
    signal s16_g, s16_cg : unsigned(5 downto 0) := (others => '0');
    signal s17_ll, s17_lh : signed(11 downto 0) := (others => '0');
    signal s17_pu, s17_pv : signed(14 downto 0) := (others => '0');
    signal s18_l  : unsigned(7 downto 0) := (others => '0');
    signal s18_cu, s18_cv : signed(9 downto 0) := (others => '0');
    signal s19_yl, s19_yh : signed(14 downto 0) := (others => '0');
    signal s19_iu, s19_iv : signed(15 downto 0) := (others => '0');
    signal s19_cu, s19_cv : signed(11 downto 0) := (others => '0');
    signal s20_y, s20_u, s20_v : unsigned(9 downto 0) := (others => '0');
    signal s21_y, s21_u, s21_v, s22_y, s22_u, s22_v : unsigned(9 downto 0) := (others => '0');
    signal s23_y, s23_u, s23_v, s23_py, s23_pu, s23_pv : unsigned(9 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Controls and the field sequencer
    ---------------------------------------------------------------------------
    signal s_nf   : unsigned(3 downto 0) := (others => '0');
    signal s_h1, s_h2, s_h3, s_h4, s_h5, s_h6, s_h12 : unsigned(9 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_st   : unsigned(3 downto 0) := (others => '0');
    signal s_frst : std_logic := '0';
    signal s_ph6  : unsigned(5 downto 0) := to_unsigned(32, 6);          -- a thread in half units
    signal s_gk   : unsigned(4 downto 0) := to_unsigned(12, 5);
    signal s_gl   : signed(9 downto 0) := (others => '0');
    signal s_gh   : signed(8 downto 0) := (others => '0');
    signal s_g6   : unsigned(4 downto 0) := to_unsigned(6, 5);           -- the gap in half units
    signal s_hw2  : unsigned(5 downto 0) := to_unsigned(26, 6);          -- a bead's width in half units
    signal s_r1   : unsigned(7 downto 0) := to_unsigned(40, 8);          -- a one-row bead's half height, 1/16 unit
    signal s_p4   : unsigned(7 downto 0) := to_unsigned(128, 8);         -- a thread in quarter half-units
    signal s_p2   : unsigned(6 downto 0) := to_unsigned(64, 7);
    signal s_u256 : unsigned(11 downto 0) := to_unsigned(2048, 12);      -- a unit row in 1/256 unit
    signal s_ppx  : unsigned(4 downto 0) := to_unsigned(16, 5);
    signal s_wk   : unsigned(1 downto 0) := "10";
    signal s_w0, s_wend : unsigned(4 downto 0) := (others => '0');
    signal s_rem  : unsigned(11 downto 0) := (others => '0');
    signal s_m0   : std_logic := '1';
    signal s_mg4  : unsigned(6 downto 0) := (others => '0');
    signal s_uph0 : unsigned(6 downto 0) := (others => '0');
    signal s_stm  : signed(11 downto 0) := (others => '0');
    signal s_thw  : unsigned(3 downto 0) := to_unsigned(4, 4);
    signal s_rsel : std_logic := '0';
    signal s_rn   : unsigned(7 downto 0) := (others => '0');
    signal s_ru, s_r1v : unsigned(7 downto 0) := to_unsigned(79, 8);
    signal s_vk   : unsigned(4 downto 0) := (others => '1');
    signal s_vfull : std_logic := '1';
    signal s_tsq  : unsigned(19 downto 0) := (others => '0');
    signal s_tsm  : unsigned(9 downto 0) := (others => '0');
    signal s_t    : unsigned(7 downto 0) := to_unsigned(77, 8);
    signal s_thi, s_tlo : unsigned(8 downto 0) := (others => '0');
    signal s_zi   : unsigned(2 downto 0) := (others => '0');
    signal s_amx  : unsigned(7 downto 0) := (others => '0');
    signal s_spd  : unsigned(4 downto 0) := (others => '0');
    signal s_dph  : unsigned(8 downto 0) := (others => '0');
    signal s_pht  : unsigned(12 downto 0) := (others => '0');
    signal s_pic, s_viv : std_logic := '1';
    signal s_gy, s_gu, s_gv, s_ty : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_ay, s_au, s_av2 : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_by, s_bu, s_bv : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_dby, s_dbu, s_dbv : signed(10 downto 0) := (others => '0');
    signal s_fcq2 : unsigned(11 downto 0) := (others => '0');

    signal s_out : t_video_stream_yuv444_30b;

begin

    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            s_vstep_y <= f_vstep_y(s_tid);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4 | 8 | 12 =>
                    s_vstep_x <= "100"; s_wm1 <= to_unsigned(719, 11);
                    s_st4 <= to_unsigned(16, 5); s_dth <= to_unsigned(28, 5);
                    s_wvh <= to_unsigned(2880, 12); s_cls <= "10";
                when 5 | 6 | 14 =>
                    s_vstep_x <= "011"; s_wm1 <= to_unsigned(1279, 11);
                    s_st4 <= to_unsigned(12, 5); s_dth <= to_unsigned(21, 5);
                    s_wvh <= to_unsigned(3840, 12); s_cls <= "01";
                when others =>
                    s_vstep_x <= "010"; s_wm1 <= to_unsigned(1919, 11);
                    s_st4 <= to_unsigned(8, 5); s_dth <= to_unsigned(14, 5);
                    s_wvh <= to_unsigned(3840, 12); s_cls <= "00";
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 => s_fstep <= "0100";   -- 60 fields
                when 1 | 5 | 8 | 12          => s_fstep <= "0101";   -- 50
                when 11                      => s_fstep <= "1010";   -- 25
                when 3 | 9                   => s_fstep <= "1010";   -- 24
                when others                  => s_fstep <= "1000";   -- 30
            end case;
            s_thw <= s_st4(4 downto 1);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Generated avid. It starts 3 or 4 clocks after the source's first avid
    -- rise of the line, whichever keeps the hsync -> start parity at the
    -- source's usual value (saturating vote), and ends after the timing's
    -- width (or at hsync). The encoders pair Cb / Cr by counting from hsync.
    ---------------------------------------------------------------------------
    p_gavid : process(clk)
    begin
        if rising_edge(clk) then
            g_hsq <= data_in.hsync_n;
            g_hsr <= g_hsq and not data_in.hsync_n;    -- hsync_n falling
            g_avq <= data_in.avid;
            g_avr <= data_in.avid and not g_avq;       -- avid rising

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
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Input side: latch, field detect, 8-bit luma and chroma (or the Osc source)
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_go : std_logic;
        variable v_xp, v_yi, v_u1, v_u2 : unsigned(11 downto 0);
        variable v_t1, v_t4, v_t5 : unsigned(7 downto 0);
        variable v_t2 : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            -- t1: input latch (U/V swapped here and again at the output)
            s1_y  <= unsigned(data_in.y);
            s1_u  <= unsigned(data_in.v);
            s1_v  <= unsigned(data_in.u);
            s_sy(1) <= data_in.field_n & data_in.vsync_n & data_in.hsync_n;
            for i in 2 to 23 loop
                s_sy(i) <= s_sy(i - 1);
            end loop;
            s_av <= s_av(18 downto 1) & g_avid;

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

            -- virtual coordinates (1080-line units; x in half units), one clock ahead of g_avid
            v_go := '0';
            if (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') then
                v_go := '1';
            end if;
            if v_go = '1' then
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
            s_o1 <= v_yi + resize(s_fcq2(11 downto 2), 12);
            s_o2 <= v_yi - resize(s_fcq2(11 downto 1), 12);

            -- t2 .. t4: luma above black as 0 .. 255 (x 0.289); chroma to 8 bits
            s2_y <= s1_y; s2_u <= s1_u(9 downto 2); s2_v <= s1_v(9 downto 2);
            if s2_y > 64 then s3_e <= s2_y - 64; else s3_e <= (others => '0'); end if;
            s3_u <= s2_u; s3_v <= s2_v;
            s4_l <= resize(s3_e(9 downto 2), 9) + resize(s3_e(9 downto 5), 9) + resize(s3_e(9 downto 7), 9);
            s4_u <= s3_u; s4_v <= s3_v;

            -- t5: the source. Osc = two sets of slow diagonal bands
            v_xp := s_vx(12 downto 1);
            v_u1 := v_xp + s_o1;
            v_u2 := v_xp - s_o2;
            if v_u1(8) = '1' then v_t1 := not v_u1(7 downto 0); else v_t1 := v_u1(7 downto 0); end if;
            if v_u2(7) = '1' then v_t2 := not v_u2(6 downto 0); else v_t2 := v_u2(6 downto 0); end if;
            if v_u2(9) = '1' then v_t4 := not v_u2(8 downto 1); else v_t4 := v_u2(8 downto 1); end if;
            if v_u1(10) = '1' then v_t5 := not v_u1(9 downto 2); else v_t5 := v_u1(9 downto 2); end if;
            if s_sw(4) = '1' then
                s5_y <= resize(v_t1(7 downto 1), 8) + resize(v_t2, 8);
                s5_u <= to_unsigned(64, 8) + resize(v_t4(7 downto 1), 8);
                s5_v <= to_unsigned(64, 8) + resize(v_t5(7 downto 1), 8);
            else
                if s4_l(8) = '1' then
                    s5_y <= to_unsigned(255, 8);
                else
                    s5_y <= s4_l(7 downto 0);
                end if;
                s5_u <= s4_u;
                s5_v <= s4_v;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    p_rm : process(clk)
    begin
        if rising_edge(clk) then
            if s_mwe = '1' then
                r_m(to_integer(s_mwa)) <= s_mwd;
            end if;
            s_mq <= r_m(to_integer(s_ju));
        end if;
    end process;

    p_rs : process(clk)
    begin
        if rising_edge(clk) then
            if s_swe = '1' then
                r_s(to_integer(s_swa)) <= s_swd;
            end if;
            s_sq <= r_s(to_integer(s_ju));
        end if;
    end process;

    p_re : process(clk)
    begin
        if rising_edge(clk) then
            if s_ewe = '1' then
                r_e(to_integer(s_ewa)) <= s_ewd;
            end if;
            s_eq <= r_e(to_integer(s11_ea));
        end if;
    end process;

    p_rh : process(clk)
    begin
        if rising_edge(clk) then
            if s_hwe = '1' then
                r_h(to_integer(s_hwa)) <= s_hwd;
            end if;
            s_hq <= r_h(to_integer(s_k(14 downto 4)));
        end if;
    end process;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            s_rq <= C_ROM(to_integer(s_ra));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Measure: every thread's sample on every line; a bead decision per thread
    -- on a unit row's last line
    ---------------------------------------------------------------------------
    p_ana : process(clk)
        variable v_ls, v_le : std_logic;
        variable v_sy, v_su, v_sv : unsigned(11 downto 0);
        variable v_nx : unsigned(7 downto 0);
        variable v_m9 : unsigned(8 downto 0);
        variable v_ky, v_ku, v_kv : unsigned(7 downto 0);
        variable v_dd : signed(8 downto 0);
        variable v_pd : signed(13 downto 0);
        variable v_e  : signed(8 downto 0);
        variable v_ab : signed(8 downto 0);
        variable v_cs : unsigned(8 downto 0);
        variable v_brk, v_bo : std_logic;
        variable v_n, v_nn : unsigned(5 downto 0);
        variable v_w  : std_logic_vector(15 downto 0);
    begin
        if rising_edge(clk) then
            v_ls := g_avid and not s_av(1);
            v_le := s_av(2) and not s_av(1);

            s_p <= s_p(6 downto 0) & '0';

            -- t5: the pixel's place in its thread; the sample's sums
            if v_ls = '1' then
                s_pc <= (others => '0');
                s_ju <= (others => '0');
                s_wc <= (others => '0');
                if s_m0 = '1' then
                    s_tv  <= '1';
                    s_uph <= (others => '0');
                else
                    s_tv  <= '0';
                    s_uph <= s_uph0;
                end if;
            elsif s_av(1) = '1' then
                if s_pc = s_w0 then
                    v_sy := resize(s5_y, 12); v_su := resize(s5_u, 12); v_sv := resize(s5_v, 12);
                else
                    v_sy := s_acy + resize(s5_y, 12); v_su := s_acu + resize(s5_u, 12); v_sv := s_acv + resize(s5_v, 12);
                end if;
                s_acy <= v_sy; s_acu <= v_su; s_acv <= v_sv;
                if s_tv = '1' and s_pc = s_wend then
                    s_p(0) <= '1';
                    s_j0   <= s_ju;
                    s_smy  <= v_sy; s_smu <= v_su; s_smv <= v_sv;
                    s_wc   <= s_wc + 1;
                end if;
                v_nx := resize(s_uph, 8) + resize(s_vstep_x, 8);
                if v_nx >= resize(s_ph6, 8) then
                    v_nx  := v_nx - resize(s_ph6, 8);
                    s_uph <= v_nx(6 downto 0);
                    s_pc  <= (others => '0');
                    if s_tv = '1' then
                        s_ju <= s_ju + 1;
                    else
                        s_tv <= '1';
                    end if;
                else
                    s_uph <= v_nx(6 downto 0);
                    if s_pc /= 31 then
                        s_pc <= s_pc + 1;
                    end if;
                end if;
            end if;
            if v_le = '1' then
                s_nthr <= s_wc;
            end if;

            -- A1: the sample's mean (4, 8 or 16 pixels); the thread's memories, held
            s_j1 <= s_j0; s_j2 <= s_j1; s_j3 <= s_j2; s_j4 <= s_j3; s_j5 <= s_j4;
            if s_wk = "10" then
                s_my <= s_smy(11 downto 4); s_mu <= s_smu(11 downto 4); s_mv <= s_smv(11 downto 4);
            elsif s_wk = "01" then
                s_my <= s_smy(10 downto 3); s_mu <= s_smu(10 downto 3); s_mv <= s_smv(10 downto 3);
            else
                s_my <= s_smy(9 downto 2); s_mu <= s_smu(9 downto 2); s_mv <= s_smv(9 downto 2);
            end if;
            if s_p(0) = '1' then
                s_mq1 <= s_mq;
                s_sq1 <= s_sq;
            end if;

            -- A2: the row's mean so far (a row's first line starts it)
            if s_fst_l = '1' then
                v_ky := s_my; v_ku := s_mu; v_kv := s_mv;
            else
                v_m9 := resize(unsigned(s_mq1(23 downto 16)), 9) + resize(s_my, 9) + 1; v_ky := v_m9(8 downto 1);
                v_m9 := resize(unsigned(s_mq1(15 downto 8)), 9) + resize(s_mu, 9) + 1;  v_ku := v_m9(8 downto 1);
                v_m9 := resize(unsigned(s_mq1(7 downto 0)), 9) + resize(s_mv, 9) + 1;   v_kv := v_m9(8 downto 1);
            end if;
            s_ny <= v_ky; s_nu <= v_ku; s_nv <= v_kv;
            s_mwe <= s_p(1);
            s_mwa <= s_j1;
            s_mwd <= x"00" & std_logic_vector(v_ky) & std_logic_vector(v_ku) & std_logic_vector(v_kv);

            -- A3: camera strength about mid grey
            if s_p(2) = '1' then
                if s_vfull = '1' then
                    s_xy <= s_ny; s_xu <= s_nu; s_xv <= s_nv;
                else
                    v_dd := signed('0' & s_ny) - 128;
                    v_pd := f_mul(v_dd, s_vk);
                    v_dd := to_signed(128, 9) + resize(shift_right(v_pd, 5), 9);
                    s_xy <= unsigned(v_dd(7 downto 0));
                    v_dd := signed('0' & s_nu) - 128;
                    v_pd := f_mul(v_dd, s_vk);
                    v_dd := to_signed(128, 9) + resize(shift_right(v_pd, 5), 9);
                    s_xu <= unsigned(v_dd(7 downto 0));
                    v_dd := signed('0' & s_nv) - 128;
                    v_pd := f_mul(v_dd, s_vk);
                    v_dd := to_signed(128, 9) + resize(shift_right(v_pd, 5), 9);
                    s_xv <= unsigned(v_dd(7 downto 0));
                end if;
            end if;

            -- A4: the row against the bead's colour; last field's break here
            s_hq2 <= s_hq;
            if s_p(3) = '1' then
                s_ref <= s_sq1;
                v_e := signed('0' & s_xy) - signed('0' & unsigned(s_sq1(31 downto 24)));
                v_ab := abs(v_e);
                s_ady <= unsigned(v_ab(7 downto 0));
                v_e := signed('0' & s_xu) - signed('0' & unsigned(s_sq1(23 downto 16)));
                v_ab := abs(v_e);
                s_adu <= unsigned(v_ab(7 downto 0));
                v_e := signed('0' & s_xv) - signed('0' & unsigned(s_sq1(15 downto 8)));
                v_ab := abs(v_e);
                s_adv <= unsigned(v_ab(7 downto 0));
                s_hb <= s_hq2(to_integer(s_k(3 downto 0))) and not s_k(15);
            end if;

            -- A5: the distance; the threshold (a quarter lower where the last field broke)
            v_cs := resize(s_adu, 9) + resize(s_adv, 9);
            s_d  <= resize(s_ady, 9) + resize(v_cs(8 downto 1), 9);
            if s_hb = '1' then
                s_te <= s_tlo;
            else
                s_te <= s_thi;
            end if;

            -- A6: break or go on; the thread's bead; the row's entry for the draw; the break memory
            s_swe <= '0';
            s_ewe <= '0';
            s_hwe <= '0';
            if s_p(5) = '1' and s_dec_l = '1' then
                v_n   := unsigned(s_ref(7 downto 2));
                v_bo  := s_ref(1);
                v_brk := '0';
                if (s_d & "00") >= resize(s_te, 11) and not (s_sw(3) = '1' and v_bo = '1') then
                    v_brk := '1';
                end if;
                if v_n = 63 or s_row0_l = '1' then
                    v_brk := '1';
                end if;
                if s_row0_l = '1' then
                    for i in 0 to 5 loop
                        v_nn(i) := s_j5(5 - i);
                    end loop;
                elsif v_brk = '1' then
                    v_nn := to_unsigned(1, 6);
                else
                    v_nn := v_n + 1;
                end if;
                s_swe <= '1';
                s_swa <= s_j5;
                if v_brk = '1' then
                    s_swd <= std_logic_vector(s_xy) & std_logic_vector(s_xu) & std_logic_vector(s_xv)
                             & std_logic_vector(v_nn) & '1' & '0';
                else
                    s_swd <= s_ref(31 downto 8) & std_logic_vector(v_nn) & '0' & '0';
                end if;
                s_ewe <= '1';
                s_ewa <= s_bkw_l & s_j5;
                s_ewd <= "000000" & v_bo & v_brk & s_ref(31 downto 8);
                v_w := s_hnew;
                v_w(to_integer(s_k(3 downto 0))) := v_brk;
                s_hnew <= v_w;
                if s_k(15) = '0' then
                    if s_k(3 downto 0) = "1111" then
                        s_hwe <= '1';
                        s_hwa <= s_k(14 downto 4);
                        s_hwd <= v_w;
                    end if;
                    s_k <= s_k + 1;
                end if;
            end if;

            -- the field's last word; a new field
            if s_fld = '1' and s_k(15) = '0' then
                s_hwe <= '1';
                s_hwa <= s_k(14 downto 4);
                s_hwd <= s_hnew;
            end if;
            if s_frst = '1' then
                s_k <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Lines and unit rows. The next line's values are worked out while a
    -- line is drawn and taken over at the next line's first pixel
    ---------------------------------------------------------------------------
    p_line : process(clk)
        variable v_ls : std_logic;
        variable v_n  : unsigned(13 downto 0);
        variable v_pr : unsigned(16 downto 0);
        variable v_vy : unsigned(18 downto 0);
        variable v_d  : signed(8 downto 0);
        variable v_ab : signed(8 downto 0);
    begin
        if rising_edge(clk) then
            v_ls := g_avid and not s_av(1);
            s_app <= '0';

            -- one multiplier for the line's products, two clocks a product
            s_ml <= f_mul(signed('0' & s_ma), s_mb(3 downto 0));
            s_mh <= f_mul(signed('0' & s_ma), s_mb(7 downto 4));
            v_pr := unsigned(resize(s_ml, 17)) + shift_left(unsigned(resize(s_mh, 17)), 4);

            if s_frst = '1' then
                s_yan   <= (others => '0');
                s_rown  <= (others => '0');
                s_fst_n <= '1';
                s_top   <= '1';
                s_lst   <= to_unsigned(1, 4);
            elsif v_ls = '1' then
                s_fst_l <= s_fst_n;
                s_dec_l <= s_dec_n;
                if s_rown = 0 then s_row0_l <= '1'; else s_row0_l <= '0'; end if;
                if s_rown(8 downto 1) /= 0 then s_drw_l <= '1'; else s_drw_l <= '0'; end if;
                s_bkw_l <= s_rown(0);
                s_v2t_l <= s_v2t_n; s_v2b_l <= s_v2b_n; s_v2o_l <= s_v2o_n;
                v_n := resize(s_yan, 14) + resize(s_vstep_y, 14);
                if s_dec_n = '1' then
                    v_n     := v_n - resize(s_u256, 14);
                    s_rown  <= s_rown + 1;
                    s_fst_n <= '1';
                else
                    s_fst_n <= '0';
                end if;
                s_yan <= v_n(12 downto 0);
                s_top <= '0';
                s_lst <= to_unsigned(1, 4);
            else
                case to_integer(s_lst) is
                    when 1 =>
                        -- the line's middle in its row (1/16 unit); is it the row's last line; the line's height
                        v_n := resize(s_yan, 14) + resize(s_vstep_y(11 downto 1), 14);
                        if v_n(13 downto 4) > resize(s_p4, 10) then
                            s_yy <= s_p4;
                        else
                            s_yy <= v_n(11 downto 4);
                        end if;
                        v_n := resize(s_yan, 14) + resize(s_vstep_y, 14);
                        if v_n >= resize(s_u256, 14) then s_dec_n <= '1'; else s_dec_n <= '0'; end if;
                        if s_top = '1' then
                            s_vyq <= (others => '0');
                        else
                            v_vy  := s_vy + resize(s_vstep_y, 19);
                            s_vyq <= v_vy(18 downto 8);
                        end if;
                        s_lst <= to_unsigned(2, 4);
                    when 2 =>
                        -- from the row's top; from its bottom; from its middle
                        s_ma <= s_yy; s_mb <= s_ru;
                        s_yt <= s_p4 - s_yy;
                        v_d  := signed('0' & s_yy) - signed("00" & s_p4(7 downto 1));
                        v_ab := abs(v_d);
                        s_yo <= unsigned(v_ab(7 downto 0));
                        s_lst <= to_unsigned(3, 4);
                    when 3 =>
                        s_ma <= s_yt; s_mb <= s_ru;
                        s_lst <= to_unsigned(4, 4);
                    when 4 =>
                        s_ma <= s_yo; s_mb <= s_r1v;
                        if v_pr(16 downto 8) > 45 then s_vb <= to_unsigned(45, 6); else s_vb <= v_pr(13 downto 8); end if;
                        s_lst <= to_unsigned(5, 4);
                    when 5 =>
                        -- the swing's reach on this line
                        s_ma <= s_amx; s_mb <= s_vyq(10 downto 3);
                        if v_pr(16 downto 8) > 45 then s_vt <= to_unsigned(45, 6); else s_vt <= v_pr(13 downto 8); end if;
                        s_lst <= to_unsigned(6, 4);
                    when 6 =>
                        s_ma <= "00" & s_vb; s_mb <= "00" & s_vb;
                        if v_pr(16 downto 6) > 45 then s_vo <= to_unsigned(45, 6); else s_vo <= v_pr(11 downto 6); end if;
                        s_lst <= to_unsigned(7, 4);
                    when 7 =>
                        s_ma <= "00" & s_vt; s_mb <= "00" & s_vt;
                        if v_pr(16 downto 15) /= 0 then s_an <= (others => '1'); else s_an <= v_pr(14 downto 7); end if;
                        s_lst <= to_unsigned(8, 4);
                    when 8 =>
                        s_ma <= "00" & s_vo; s_mb <= "00" & s_vo;
                        s_v2b_n <= v_pr(10 downto 0);
                        s_lst <= to_unsigned(9, 4);
                    when 9 =>
                        s_v2t_n <= v_pr(10 downto 0);
                        s_lst <= to_unsigned(10, 4);
                    when 10 =>
                        s_v2o_n <= v_pr(10 downto 0);
                        -- the wave lags down the screen: 0.22 turn over the height
                        s_phn <= s_pht(12 downto 3) - resize(s_vyq(10 downto 2), 10) + resize(s_vyq(10 downto 5), 10);
                        s_app <= s_top;
                        s_lst <= to_unsigned(0, 4);
                    when others =>
                        null;
                end case;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Draw
    ---------------------------------------------------------------------------
    p_draw : process(clk)
        variable v_th  : unsigned(13 downto 0);
        variable v_ix  : unsigned(7 downto 0);
        variable v_pr  : unsigned(16 downto 0);
        variable v_i   : signed(11 downto 0);
        variable v_a, v_b : signed(11 downto 0);
        variable v_lx  : signed(9 downto 0);
        variable v_up  : signed(17 downto 0);
        variable v_u   : signed(10 downto 0);
        variable v_u7  : signed(6 downto 0);
        variable v_ua  : signed(6 downto 0);
        variable v_t   : signed(7 downto 0);
        variable v_ta  : signed(7 downto 0);
        variable v_g   : unsigned(5 downto 0);
        variable v_l   : unsigned(14 downto 0);
        variable v_y   : signed(15 downto 0);
        variable v_c   : signed(12 downto 0);
        variable v_hy  : unsigned(10 downto 0);
        variable v_nx, v_pv : unsigned(9 downto 0);
        variable v_f   : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- t4: the wave's angle at this pixel (outside a line: the angle at the line's left end, so the
            -- pipe below settles on the line's first offset); the sine table's address
            if g_avid = '0' then
                v_th := s_phl & "0000";
            else
                v_th := s_th + resize(s_dth, 14);
            end if;
            s_th <= v_th;
            if v_th(12) = '1' then
                v_ix := not v_th(11 downto 4);
            else
                v_ix := v_th(11 downto 4);
            end if;
            if s_rsel = '1' then
                s_ra <= '1' & s_rn;
            else
                s_ra <= '0' & v_ix;
            end if;
            s4_sg <= v_th(13);

            -- t5, t6: the sine (block RAM, then a register)
            s5_sg  <= s4_sg;
            s6_sin <= unsigned(s_rq);
            s6_sg  <= s5_sg;

            -- t7, t8: x the line's reach = the pixel's offset, quarter half-units
            s7_pl <= f_mul(signed('0' & s_al), s6_sin(3 downto 0));
            s7_ph <= f_mul(signed('0' & s_al), s6_sin(7 downto 4));
            s7_sg <= s6_sg;
            v_pr  := unsigned(resize(s7_pl, 17)) + shift_left(unsigned(resize(s7_ph, 17)), 4);
            if s7_sg = '1' then
                s8_dx <= -signed('0' & v_pr(15 downto 6));
            else
                s8_dx <= signed('0' & v_pr(15 downto 6));
            end if;

            -- t9: this pixel's step along the curtain (and the same less a thread)
            s9_dx   <= s8_dx;
            v_i     := resize(s9_dx, 12) - resize(s8_dx, 12);
            s9_inc  <= v_i + signed(resize(s_st4, 12));
            s9_incm <= v_i + s_stm;

            -- the line's reach and angle are taken over once the line before has left the stages above;
            -- ten clocks later the first offset has settled and the first place is loaded
            s_nld <= '0';
            if (s_av(7) = '1' and s_av(6) = '0') or s_app = '1' then
                s_al  <= s_an;
                s_phl <= s_phn;
                s_nc  <= to_unsigned(1, 4);
            elsif s_nc /= 0 then
                s_nc <= s_nc + 1;
                if s_nc = 9 then
                    s_nld <= '1';
                    s_nc  <= (others => '0');
                end if;
            end if;

            -- t10: the place in the thread (quarter half-units) and the thread. Between lines: the first
            -- pixel's place, brought into range a thread at a time
            if s_av(5) = '1' then
                if s_av(6) = '1' then
                    v_b := s10_ph + s9_incm;
                    if v_b(11) = '0' then
                        s10_ph <= v_b;
                        s10_jd <= s10_jd + 1;
                    else
                        s10_ph <= s10_ph + s9_inc;
                    end if;
                end if;
            elsif s_nld = '1' then
                s10_ph <= -resize(s8_dx, 12) - signed(resize(s_mg4, 12));
                s10_jd <= (others => '0');
            elsif s10_ph(11) = '1' then
                s10_ph <= s10_ph + signed(resize(s_p4, 12));
                s10_jd <= s10_jd - 1;
            else
                v_a := s10_ph - signed(resize(s_p4, 12));
                if v_a(11) = '0' then
                    s10_ph <= v_a;
                    s10_jd <= s10_jd + 1;
                end if;
            end if;

            -- t11: offset from the thread's middle; is there a thread here; the row's entry
            v_lx := signed("00" & unsigned(s10_ph(7 downto 0))) - signed("000" & s_p2);
            s11_lx <= v_lx(8 downto 0);
            if s10_jd(9) = '0' and unsigned(s10_jd(8 downto 0)) < resize(s_nthr, 9) then
                s11_ok <= '1';
            else
                s11_ok <= '0';
            end if;
            s11_ea <= (not s_bkw_l) & unsigned(s10_jd(7 downto 0));

            -- t12: x 2048 / bead width; the thread itself, one pixel wide
            s12_ul <= f_mul(s11_lx, s_ru(3 downto 0));
            s12_uh <= f_mul(s11_lx, s_ru(7 downto 4));
            s12_ok <= s11_ok;
            if s11_lx >= -signed(resize(s_thw, 9)) and s11_lx < signed(resize(s_thw, 9)) then
                s12_th <= '1';
            else
                s12_th <= '0';
            end if;

            -- t13: u, 32 = the bead's edge
            s13_e <= s_eq;
            v_up  := resize(s12_ul, 18) + shift_left(resize(s12_uh, 18), 4);
            v_u   := v_up(17 downto 7);
            if v_u > 63 then
                v_u7 := to_signed(63, 7);
            elsif v_u < -63 then
                v_u7 := to_signed(-63, 7);
            else
                v_u7 := v_u(6 downto 0);
            end if;
            s13_u  <= v_u7;
            v_ua   := abs(v_u7);
            s13_ua <= unsigned(v_ua(5 downto 0));
            s13_ok <= s12_ok;
            s13_th <= s12_th;

            -- t14: u squared in parts; v squared by what this row is to its bead (middle, top, bottom, all
            -- of it); the highlight's place
            s14_sq <= f_sqt(s13_ua(5 downto 3)) & f_sqt(s13_ua(2 downto 0));
            s14_sm <= s13_ua(5 downto 3) * s13_ua(2 downto 0);
            if s13_e(25) = '1' and s13_e(24) = '1' then
                s14_v2 <= s_v2o_l;
            elsif s13_e(25) = '1' then
                s14_v2 <= s_v2t_l;
            elsif s13_e(24) = '1' then
                s14_v2 <= s_v2b_l;
            else
                s14_v2 <= (others => '0');
            end if;
            s14_c <= s13_e(23 downto 0);
            v_t   := resize(s13_u, 8) + 12;
            v_ta  := abs(v_t);
            if v_ta < 7 then
                s14_sp <= to_unsigned(7, 3) - unsigned(v_ta(2 downto 0));
            else
                s14_sp <= (others => '0');
            end if;
            s14_ok <= s13_ok;
            s14_th <= s13_th;

            -- t15: u^2 + v^2, 1024 = the bead's edge
            s15_s  <= resize(s14_sq, 13) + shift_left(resize(s14_sm, 13), 4) + resize(s14_v2, 13);
            s15_vh <= s14_v2(10 downto 7);
            s15_c  <= s14_c;
            s15_sp <= s14_sp;
            s15_ok <= s14_ok;
            s15_th <= s14_th;

            -- t16: inside the bead; its shade (32 = 1; glass 1 .. 1/2 toward the edge, matte 1 .. 7/8);
            -- the highlight fades into the rounded ends
            if s15_ok = '1' and s_drw_l = '1' and s15_s <= 1024 then
                s16_lit <= '1';
            else
                s16_lit <= '0';
            end if;
            if s_sw(0) = '1' then
                v_g := to_unsigned(32, 6) - resize(s15_s(10 downto 8), 6);
                s16_sp <= (others => '0');
            else
                v_g := to_unsigned(32, 6) - resize(s15_s(10 downto 6), 6);
                if resize(s15_sp, 4) > s15_vh then
                    s16_sp <= s15_sp - s15_vh(2 downto 0);
                else
                    s16_sp <= (others => '0');
                end if;
            end if;
            s16_g <= v_g;
            if s_viv = '1' then
                s16_cg <= v_g + resize(v_g(5 downto 1), 6);
            else
                s16_cg <= v_g;
            end if;
            s16_th <= s15_th and s15_ok and not s_sw(1);
            s16_c  <= s15_c;

            -- t17, t18: the bead's colour x the shade
            s17_ll <= f_mul(signed('0' & unsigned(s16_c(23 downto 16))), s16_g(2 downto 0));
            s17_lh <= f_mul(signed('0' & unsigned(s16_c(23 downto 16))), s16_g(5 downto 3));
            s17_pu <= f_mul(signed('0' & unsigned(s16_c(15 downto 8))) - 128, s16_cg);
            s17_pv <= f_mul(signed('0' & unsigned(s16_c(7 downto 0))) - 128, s16_cg);
            s17_lit <= s16_lit; s17_th <= s16_th; s17_sp <= s16_sp;
            v_l := unsigned(resize(s17_ll, 15)) + shift_left(unsigned(resize(s17_lh, 15)), 3);
            if v_l(14 downto 13) /= 0 then s18_l <= (others => '1'); else s18_l <= v_l(12 downto 5); end if;
            s18_cu <= resize(shift_right(s17_pu, 5), 10);
            s18_cv <= resize(shift_right(s17_pv, 5), 10);
            s18_lit <= s17_lit; s18_th <= s17_th; s18_sp <= s17_sp;

            -- t19, t20: the palette. Luma between two levels by brightness; chroma the picture's (x 4, or x 6)
            -- or between two inks
            s19_yl <= f_mul(s_dby, s18_l(3 downto 0));
            s19_yh <= f_mul(s_dby, s18_l(7 downto 4));
            s19_iu <= f_mul(s_dbu, s18_l(7 downto 3));
            s19_iv <= f_mul(s_dbv, s18_l(7 downto 3));
            s19_cu <= shift_left(resize(s18_cu, 12), 2);
            s19_cv <= shift_left(resize(s18_cv, 12), 2);
            s19_lit <= s18_lit; s19_th <= s18_th; s19_sp <= s18_sp;
            v_y := signed(resize(s_ay, 16)) + resize(shift_right(resize(s19_yl, 20) + shift_left(resize(s19_yh, 20), 4), 8), 16);
            s20_y <= f_clamp10(v_y);
            if s_pic = '1' then
                v_c := to_signed(512, 13) + resize(s19_cu, 13);
            else
                v_c := signed(resize(s_au, 13)) + resize(shift_right(s19_iu, 5), 13);
            end if;
            if v_c < 16 then s20_u <= to_unsigned(16, 10); elsif v_c > 1007 then s20_u <= to_unsigned(1007, 10);
            else s20_u <= unsigned(v_c(9 downto 0)); end if;
            if s_pic = '1' then
                v_c := to_signed(512, 13) + resize(s19_cv, 13);
            else
                v_c := signed(resize(s_av2, 13)) + resize(shift_right(s19_iv, 5), 13);
            end if;
            if v_c < 16 then s20_v <= to_unsigned(16, 10); elsif v_c > 1007 then s20_v <= to_unsigned(1007, 10);
            else s20_v <= unsigned(v_c(9 downto 0)); end if;
            s20_lit <= s19_lit; s20_th <= s19_th; s20_sp <= s19_sp;

            -- t21: bead (with its highlight), thread or ground
            if s20_lit = '1' then
                v_hy := resize(s20_y, 11) + resize(s20_sp & "00000", 11);
                if v_hy > 812 then
                    s21_y <= to_unsigned(812, 10);
                else
                    s21_y <= v_hy(9 downto 0);
                end if;
                s21_u <= s20_u; s21_v <= s20_v;
            elsif s20_th = '1' then
                s21_y <= s_ty; s21_u <= s_gu; s21_v <= s_gv;
            else
                s21_y <= s_gy; s21_u <= s_gu; s21_v <= s_gv;
            end if;

            -- t23: [1 2 1] / 4 on Y, U and V, the line's end pixels repeated
            s22_y <= s21_y; s22_u <= s21_u; s22_v <= s21_v;
            s23_py <= s22_y; s23_pu <= s22_u; s23_pv <= s22_v;
            if s_av(17) = '1' then v_nx := s21_y; else v_nx := s22_y; end if;
            if s_av(19) = '1' then v_pv := s23_py; else v_pv := s22_y; end if;
            v_f := resize(v_nx, 12) + resize(s22_y & '0', 12) + resize(v_pv, 12) + 2;
            s23_y <= v_f(11 downto 2);
            if s_av(17) = '1' then v_nx := s21_u; else v_nx := s22_u; end if;
            if s_av(19) = '1' then v_pv := s23_pu; else v_pv := s22_u; end if;
            v_f := resize(v_nx, 12) + resize(s22_u & '0', 12) + resize(v_pv, 12) + 2;
            s23_u <= v_f(11 downto 2);
            if s_av(17) = '1' then v_nx := s21_v; else v_nx := s22_v; end if;
            if s_av(19) = '1' then v_pv := s23_pv; else v_pv := s22_v; end if;
            v_f := resize(v_nx, 12) + resize(s22_v & '0', 12) + resize(v_pv, 12) + 2;
            s23_v <= v_f(11 downto 2);

            -- t24: gate (U and V exchanged for the hardware)
            if s_av(19) = '1' then
                s_out.y <= std_logic_vector(s23_y);
                s_out.u <= std_logic_vector(s23_v);
                s_out.v <= std_logic_vector(s23_u);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(19);
            s_out.field_n <= s_sy(23)(2);
            s_out.vsync_n <= s_sy(23)(1);
            s_out.hsync_n <= s_sy(23)(0);
        end if;
    end process;

    data_out <= s_out;

    ---------------------------------------------------------------------------
    -- Sequencer: once a field, in vertical blanking
    ---------------------------------------------------------------------------
    p_seq : process(clk)
        variable v_k  : unsigned(9 downto 0);
        variable v_w  : unsigned(15 downto 0);
        variable v_t  : unsigned(20 downto 0);
        variable v_p  : unsigned(10 downto 0);
        variable v_g  : unsigned(10 downto 0);
        variable v_q  : unsigned(8 downto 0);
        variable v_r  : signed(8 downto 0);
        variable v_m  : unsigned(5 downto 0);
        variable v_w0 : unsigned(4 downto 0);
        variable v_zi : integer range 0 to 7;
    begin
        if rising_edge(clk) then
            v_zi   := to_integer(s_zi);
            s_frst <= '0';

            if s_fld = '1' then
                -- knobs hold inside +-3 counts (they follow freely for the first 15 fields)
                v_k := unsigned(registers_in(0));
                if s_nf /= 15 or f_move(v_k, s_h1) then s_h1 <= v_k; end if;
                v_k := unsigned(registers_in(1));
                if s_nf /= 15 or f_move(v_k, s_h2) then s_h2 <= v_k; end if;
                v_k := unsigned(registers_in(2));
                if s_nf /= 15 or f_move(v_k, s_h3) then s_h3 <= v_k; end if;
                v_k := unsigned(registers_in(3));
                if s_nf /= 15 or f_move(v_k, s_h4) then s_h4 <= v_k; end if;
                v_k := unsigned(registers_in(4));
                if s_nf /= 15 or f_move(v_k, s_h5) then s_h5 <= v_k; end if;
                v_k := unsigned(registers_in(5));
                if s_nf /= 15 or f_move(v_k, s_h6) then s_h6 <= v_k; end if;
                v_k := unsigned(registers_in(7));
                if s_nf /= 15 or f_move(v_k, s_h12) then s_h12 <= v_k; end if;
                if s_nf /= 15 then s_nf <= s_nf + 1; end if;
                s_sw   <= registers_in(6)(4 downto 0);
                s_fcq2 <= s_fcq2 + resize(s_fstep, 12);
                s_st   <= to_unsigned(1, 4);
            else
                case to_integer(s_st) is
                    when 1 =>
                        -- Threads 23 .. 63 half units; Gap 3 .. 31 sixty-fourths of a thread; Breeze 0 .. 191
                        -- half units at the foot of the screen; Speed; Video; Run squared
                        v_w := resize(s_h1 & "00000", 16) + resize(s_h1 & "000", 16) + resize(s_h1, 16);
                        s_ph6 <= to_unsigned(23, 6) + v_w(15 downto 10);
                        s_gk  <= to_unsigned(3, 5) + s_h2(9 downto 5) - resize(s_h2(9 downto 8), 5);
                        s_amx <= s_h3(9 downto 2) - resize(s_h3(9 downto 4), 8);
                        s_spd <= s_h4(9 downto 5);
                        s_zi  <= s_h5(9 downto 7);
                        s_vk  <= s_h6(9 downto 5);
                        if s_h6 >= 992 then s_vfull <= '1'; else s_vfull <= '0'; end if;
                        s_tsq <= f_sqt(s_h12(9 downto 5)) & f_sqt(s_h12(4 downto 0));
                        s_tsm <= s_h12(9 downto 5) * s_h12(4 downto 0);
                        s_st  <= to_unsigned(2, 4);
                    when 2 =>
                        s_gl <= f_mul(signed('0' & s_ph6), s_gk(2 downto 0));
                        s_gh <= f_mul(signed('0' & s_ph6), s_gk(4 downto 3));
                        v_t  := resize(s_tsq, 21) + shift_left(resize(s_tsm, 21), 6);
                        s_t  <= v_t(19 downto 12);
                        if C_PAL(v_zi, 0) = 1 then s_pic <= '1'; else s_pic <= '0'; end if;
                        if C_PAL(v_zi, 1) = 1 then s_viv <= '1'; else s_viv <= '0'; end if;
                        s_ay  <= to_unsigned(C_PAL(v_zi, 2), 10);
                        s_au  <= to_unsigned(C_PAL(v_zi, 3), 10);
                        s_av2 <= to_unsigned(C_PAL(v_zi, 4), 10);
                        s_by  <= to_unsigned(C_PAL(v_zi, 5), 10);
                        s_bu  <= to_unsigned(C_PAL(v_zi, 6), 10);
                        s_bv  <= to_unsigned(C_PAL(v_zi, 7), 10);
                        s_p4   <= s_ph6 & "00";
                        s_p2   <= s_ph6 & '0';
                        s_u256 <= s_ph6 & "000000";
                        -- pixels in a thread, rounded down
                        if s_cls = "00" then
                            s_ppx <= s_ph6(5 downto 1);
                        elsif s_cls = "10" then
                            s_ppx <= '0' & s_ph6(5 downto 2);
                        else
                            v_p := resize(s_ph6 & "0000", 11) + resize(s_ph6 & "00", 11) + resize(s_ph6, 11);
                            s_ppx <= v_p(10 downto 6);
                        end if;
                        -- the ground and the thread's own colour
                        if s_sw(2) = '1' then
                            s_gy <= to_unsigned(760, 10); s_gu <= to_unsigned(490, 10); s_gv <= to_unsigned(520, 10);
                            s_ty <= to_unsigned(470, 10);
                        else
                            s_gy <= to_unsigned(96, 10); s_gu <= to_unsigned(516, 10); s_gv <= to_unsigned(511, 10);
                            s_ty <= to_unsigned(330, 10);
                        end if;
                        s_st <= to_unsigned(3, 4);
                    when 3 =>
                        v_g  := unsigned(resize(s_gl, 11)) + shift_left(unsigned(resize(s_gh, 11)), 3);
                        s_g6 <= v_g(10 downto 6);
                        v_q   := resize(s_t, 9) + resize(s_t(7 downto 2), 9);
                        s_thi <= v_q;
                        v_q   := resize(s_t, 9) - resize(s_t(7 downto 2), 9);
                        s_tlo <= v_q;
                        s_dby <= signed(resize(s_by, 11)) - signed(resize(s_ay, 11));
                        s_dbu <= signed(resize(s_bu, 11)) - signed(resize(s_au, 11));
                        s_dbv <= signed(resize(s_bv, 11)) - signed(resize(s_av2, 11));
                        -- the sample: the middle 16, 8 or 4 pixels
                        if s_ppx(4) = '1' then
                            s_wk   <= "10";
                            v_w0   := "00" & s_ppx(3 downto 1);
                            s_wend <= v_w0 + 15;
                        elsif s_ppx(3) = '1' then
                            s_wk   <= "01";
                            v_w0   := "000" & s_ppx(2 downto 1);
                            s_wend <= v_w0 + 7;
                        else
                            s_wk   <= "00";
                            v_w0   := "0000" & s_ppx(1);
                            s_wend <= v_w0 + 3;
                        end if;
                        s_w0 <= v_w0;
                        s_rem <= s_wvh;
                        s_st  <= to_unsigned(4, 4);
                    when 4 =>
                        -- a bead's width; a one-row bead's half height; what is left of the screen's width
                        -- after whole threads (a state a thread)
                        s_hw2 <= s_ph6 - resize(s_g6, 6);
                        v_r := signed("00" & s_ph6 & '0') - signed("00" & s_g6 & "00");
                        if v_r < 1 then
                            s_r1 <= to_unsigned(1, 8);
                        else
                            s_r1 <= unsigned(v_r(7 downto 0));
                        end if;
                        if s_rem >= resize(s_ph6, 12) then
                            s_rem <= s_rem - resize(s_ph6, 12);
                        else
                            s_st <= to_unsigned(5, 4);
                        end if;
                    when 5 =>
                        -- half of it at each side; the wave's step a field
                        s_rsel <= '1';
                        s_rn   <= "00" & s_hw2;
                        v_m    := '0' & s_rem(5 downto 1);
                        if v_m < resize(s_vstep_x, 6) then
                            s_m0   <= '1';
                            s_mg4  <= (others => '0');
                            s_uph0 <= (others => '0');
                        else
                            s_m0   <= '0';
                            s_mg4  <= v_m(4 downto 0) & "00";
                            s_uph0 <= resize(s_ph6 - v_m, 7);
                        end if;
                        case to_integer(s_fstep) is
                            when 4      => s_dph <= resize(s_spd & "00", 9);
                            when 5      => s_dph <= resize(s_spd & "00", 9) + resize(s_spd, 9);
                            when 8      => s_dph <= resize(s_spd & "000", 9);
                            when others => s_dph <= resize(s_spd & "000", 9) + resize(s_spd & '0', 9);
                        end case;
                        s_stm <= signed(resize(s_st4, 12)) - signed(resize(s_p4, 12));
                        s_st  <= to_unsigned(6, 4);
                    when 6 =>
                        s_rn <= s_r1;
                        s_st <= to_unsigned(7, 4);
                    when 7 =>
                        s_st <= to_unsigned(8, 4);
                    when 8 =>
                        s_ru <= unsigned(s_rq);
                        s_st <= to_unsigned(9, 4);
                    when 9 =>
                        s_r1v  <= unsigned(s_rq);
                        s_rsel <= '0';
                        s_pht  <= s_pht + resize(s_dph, 13);
                        s_st   <= to_unsigned(10, 4);
                    when 10 =>
                        s_frst <= '1';
                        s_st   <= to_unsigned(0, 4);
                    when others =>
                        null;
                end case;
            end if;
        end if;
    end process;

end architecture beads;
