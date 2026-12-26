-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Laser
-- Author:              czartroniks
--
-- The picture as a laser show. Every outline is drawn as one unbroken line of light, and a projector below the
-- screen (or above it) lights the air on the way to it: a fan of beams that start at the outlines and run back
-- to their source.
--
--   outlines  the picture less its own surroundings (the plan), smoothed by two one-pole filters across and two
--             down; where that crosses zero is a closed line. Distance to it = |value| / slope, worked out as a
--             difference of two logarithms, gives the line's core and its halo
--   beams     a store of 512 beams for each projector. Going down the screen a beam takes the light of the
--             strongest outline it meets and fades; from above it starts lit and each outline takes some away.
--             The beam a pixel belongs to comes from one division a line and an adder a pixel
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it. s_av(N) = that stage holds a pixel.
--
--   t4        input and Osc            t10 s_l, s_u, s_v       t13 d_v (the plan)         t16 e_p
--   t10 .. t24 the filters, a pair of pixels every two clocks   t25 e_d2, e_gx              t26 .. t30 slope, logarithms
--   t31 e_z   distance and clearness   t33 e_c5, e_h5 (core and halo)                       t35 e_hl
--   t30 e_bc  place across each fan    t32 f (a beam's light)  t34 e_x                     t35 e_b (the brighter fan)
--   t36 e_k   through the smoke        t37 e_tt                t38 e_py .. t40 s_ey         t44 data_out

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture laser of program_top is

    constant C_E   : natural := 40;            -- the engine's last stage
    constant C_LAT : natural := C_E + 4;       -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)
    constant C_SAT : natural := 54;            -- colour gain in 1/32 (54 = 1.7)
    constant C_GY  : natural := 45;            -- plan rows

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

    -- 0 .. 63 -> its square / 32 (0 .. 124)
    function f_sq6(t : unsigned(5 downto 0)) return unsigned is
        type t_sq is array (0 to 63) of unsigned(6 downto 0);
        variable r : t_sq;
    begin
        for i in 0 to 63 loop
            r(i) := to_unsigned((i * i) / 32, 7);
        end loop;
        return r(to_integer(t));
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_plan is array (0 to 4095) of std_logic_vector(7 downto 0);
    type t_r28  is array (0 to 1023) of std_logic_vector(27 downto 0);
    type t_fan  is array (0 to 511)  of std_logic_vector(11 downto 0);

    -- TABLES
    type t_c6 is array (0 to 63) of natural range 0 to 63;
    -- share of the new value in a one-pole filter pair of width 12 x 2^(-j / 12)
    constant C_K : t_c6 := (
         7,  8,  8,  8,  9,  9, 10, 10, 11, 11, 12, 13, 13, 14, 15, 16,
        16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 30, 31, 32,
        33, 34, 36, 37, 38, 40, 41, 42, 43, 44, 46, 47, 48, 49, 50, 51,
        52, 53, 54, 55, 55, 56, 57, 58, 58, 59, 59, 60, 60, 60, 61, 61);
    -- how big a pixel is against the line's width, 1/8 octaves: 1080 / 720 / 576 / 480 lines x Power
    type t_zo is array (0 to 31) of integer range -12 to 6;
    constant C_ZO : t_zo := (
         -2,  -3,  -5,  -6,  -8,  -9, -11, -12,
          3,   2,   0,  -1,  -3,  -4,  -6,  -7,
          6,   5,   3,   2,   0,  -1,  -3,  -4,
          6,   5,   3,   2,   0,  -1,  -3,  -4);
    type t_halo is array (-32 to 31) of natural range 0 to 15;
    -- the halo's fall-off: 15 (1 - 2^(z / 8) / 4.8)^2
    constant C_HALO : t_halo := (
        15, 15, 15, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14,
        13, 13, 13, 13, 13, 13, 12, 12, 12, 12, 12, 11, 11, 11, 10, 10,
         9,  9,  8,  8,  7,  7,  6,  6,  5,  4,  4,  3,  3,  2,  1,  1,
         0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0);
    -- beam across: light (5 bits) and distance from its middle (6 bits)
    constant C_PROF : t_r16 := (
        x"0123", x"0122", x"0161", x"0160", x"019F", x"019E", x"01DD", x"021C",
        x"025B", x"025A", x"0299", x"02D8", x"0317", x"0356", x"0395", x"03D4",
        x"0413", x"0452", x"04D1", x"0510", x"054F", x"058E", x"05CD", x"060C",
        x"064B", x"068A", x"06C9", x"0708", x"0707", x"0746", x"0785", x"0784",
        x"0783", x"07C2", x"07C1", x"07C0", x"07C1", x"07C2", x"07C3", x"0784",
        x"0785", x"0746", x"0747", x"0708", x"06C9", x"068A", x"068A", x"064B",
        x"060C", x"05CD", x"054E", x"050F", x"04D0", x"0491", x"0452", x"0413",
        x"03D4", x"0395", x"0356", x"0317", x"02D8", x"0299", x"025A", x"021B",
        x"021C", x"01DD", x"019E", x"019F", x"0160", x"0121", x"0122", x"0123",
        x"00E4", x"00E5", x"00A6", x"00A7", x"00A8", x"00A9", x"006A", x"006B",
        x"006C", x"006D", x"006E", x"006F", x"0070", x"0031", x"0032", x"0033",
        x"0034", x"0035", x"0036", x"0037", x"0038", x"0039", x"003A", x"003B",
        x"003C", x"003D", x"003E", x"003F", x"003F", x"003F", x"003F", x"003F",
        x"003F", x"003F", x"003F", x"003F", x"003F", x"003F", x"003F", x"003F",
        x"003F", x"003F", x"003F", x"003F", x"003F", x"003F", x"003F", x"003F",
        x"003F", x"003F", x"003F", x"003F", x"003F", x"003F", x"003F", x"003F",
        x"019E", x"021C", x"025B", x"029A", x"02D9", x"02D8", x"0318", x"0317",
        x"0317", x"0317", x"0317", x"0317", x"0317", x"0317", x"0317", x"0317",
        x"04D0", x"0452", x"0413", x"03D4", x"0395", x"0396", x"0356", x"0356",
        x"068A", x"058D", x"0510", x"0491", x"0413", x"03D4", x"0395", x"0356",
        x"0743", x"0608", x"054C", x"04CF", x"0451", x"03D3", x"0394", x"0356",
        x"068A", x"058D", x"0510", x"0492", x"0413", x"03D4", x"0395", x"0356",
        x"04D1", x"0452", x"0413", x"03D4", x"0395", x"0396", x"0356", x"0356",
        x"0318", x"0317", x"0317", x"0317", x"0317", x"0317", x"0317", x"0317",
        x"019F", x"021C", x"025B", x"029A", x"02D9", x"02D8", x"0318", x"0317",
        x"00E5", x"01A2", x"01DF", x"025D", x"029B", x"02D9", x"02D8", x"0317",
        x"00AC", x"0167", x"01E3", x"021F", x"025D", x"029B", x"02D9", x"0318",
        x"00B3", x"012C", x"01E6", x"0222", x"025F", x"029C", x"02DA", x"0318",
        x"00BA", x"0131", x"01AA", x"0225", x"0261", x"029D", x"02DB", x"0318",
        x"00BA", x"0131", x"01AA", x"0225", x"0261", x"029D", x"02DB", x"0318",
        x"00BA", x"0131", x"01AA", x"0225", x"0261", x"029D", x"02DB", x"0318",
        x"00BA", x"0131", x"01AA", x"0225", x"0261", x"029D", x"02DB", x"0318");
    -- colour sets, 32 steps round: light (6 bits), Cb, Cr (5 bits, signed)
    constant C_COL : t_r16 := (
        x"5F6E", x"772C", x"930A", x"AAC8", x"C285", x"DA43", x"DA41", x"CE7E",
        x"C29B", x"B6B8", x"AAD6", x"A2F4", x"A753", x"ABB3", x"B3F2", x"B452",
        x"B8B2", x"A0F4", x"8916", x"6D58", x"559B", x"3DDD", x"3DDF", x"49A2",
        x"5585", x"6168", x"714A", x"752C", x"70CD", x"6C6D", x"682E", x"63CE",
        x"9C00", x"9C00", x"9C00", x"9C00", x"9C00", x"9C00", x"9C00", x"9C00",
        x"9C00", x"9C00", x"9C00", x"9C00", x"9C00", x"9C00", x"9C00", x"9C00",
        x"9C00", x"9C00", x"9C00", x"9C00", x"9C00", x"9C00", x"9C00", x"9C00",
        x"9C00", x"9C00", x"9C00", x"9C00", x"9C00", x"9C00", x"9C00", x"9C00",
        x"A333", x"A333", x"A333", x"A333", x"A333", x"A353", x"A753", x"A773",
        x"A773", x"AB93", x"AB93", x"AB93", x"ABB3", x"AFB3", x"AFB3", x"AFD3",
        x"AFD3", x"AFB3", x"AF94", x"AF74", x"B335", x"B316", x"B2D7", x"B2B8",
        x"B2B8", x"B2B8", x"B2D7", x"AED6", x"AAF5", x"A6F5", x"A314", x"A313",
        x"5F6F", x"5F6F", x"636E", x"676E", x"6B4D", x"732D", x"772C", x"7F0C",
        x"830B", x"86EB", x"8AEA", x"8EEA", x"8EEA", x"96EA", x"9EE9", x"AAC8",
        x"B6C6", x"C2C5", x"CAC5", x"CEC4", x"CAC5", x"BEE6", x"AB28", x"976A",
        x"83AB", x"77CC", x"77CC", x"73CD", x"6FAD", x"67AE", x"638E", x"5F8F",
        x"45BB", x"49BB", x"4DBA", x"519A", x"5999", x"6179", x"6978", x"7157",
        x"7936", x"8136", x"8915", x"8D15", x"9114", x"9114", x"94F5", x"9CF5",
        x"A8D7", x"B8B8", x"C499", x"D07A", x"D87B", x"DC5B", x"D47B", x"CC7B",
        x"BCBB", x"ACDB", x"98FB", x"853B", x"715B", x"617B", x"559B", x"49BB",
        x"6C6D", x"6C6D", x"6C6D", x"6C6D", x"6C6D", x"6C6D", x"6C6D", x"6C6D",
        x"6C6D", x"6C6D", x"6C6D", x"6C6D", x"6C6D", x"6C6D", x"708B", x"84A1",
        x"9CD6", x"A0F3", x"A0F3", x"A0F3", x"A0F3", x"A0F3", x"A0F3", x"A0F3",
        x"A0F3", x"A0F3", x"A0F3", x"A0F3", x"A0F3", x"A0F4", x"90DB", x"7887",
        x"5F6E", x"772C", x"930A", x"AAC8", x"C285", x"DA43", x"DA41", x"CE7E",
        x"C29B", x"B6B8", x"AAD6", x"A2F4", x"A753", x"ABB3", x"B3F2", x"B452",
        x"B8B2", x"A0F4", x"8916", x"6D58", x"559B", x"3DDD", x"3DDF", x"49A2",
        x"5585", x"6168", x"714A", x"752C", x"70CD", x"6C6D", x"682E", x"63CE",
        x"5F6E", x"772C", x"930A", x"AAC8", x"C285", x"DA43", x"DA41", x"CE7E",
        x"C29B", x"B6B8", x"AAD6", x"A2F4", x"A753", x"ABB3", x"B3F2", x"B452",
        x"B8B2", x"A0F4", x"8916", x"6D58", x"559B", x"3DDD", x"3DDF", x"49A2",
        x"5585", x"6168", x"714A", x"752C", x"70CD", x"6C6D", x"682E", x"63CE");
    -- END OF TABLES

    signal r_rs  : t_r16  := (others => (others => '0'));   -- syncs, and the picture's own colour
    signal r_pl  : t_plan := (others => (others => '0'));   -- the plan: row x 80 + column
    signal r_acc : t_r16  := (others => (others => '0'));   -- a cell row's running sums
    signal r_row : t_r16  := (others => (others => '0'));   -- the plan on this line and the next, two banks of 80

    signal r_v    : t_r28  := (others => (others => '0'));   -- the filters down the screen, 960 pairs of pixels
    signal r_col  : t_r16  := C_COL;

    signal s_rs_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_plq  : std_logic_vector(7 downto 0)  := (others => '0');
    signal s_acq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_rwq  : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_rs  : signal is true;
    attribute no_rw_check of r_pl  : signal is true;
    attribute no_rw_check of r_acc : signal is true;
    attribute no_rw_check of r_row : signal is true;
    attribute no_rw_check of r_v   : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";   -- lines a frame: 1080 / 720 / 576 / 480
    signal s_il   : std_logic := '0';                       -- interlaced: half the lines a field
    signal s_slow : std_logic := '0';                       -- 24 .. 30 fields a second (else 50 / 60)
    signal s_r50  : std_logic := '0';                       -- the 25 / 50 (24) family
    signal s_vstep : unsigned(2 downto 0) := "010";         -- 1080-line units a pixel, in halves
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_cm1  : unsigned(4 downto 0)  := to_unsigned(23, 5);     -- plan cell width - 1
    signal s_inc  : unsigned(15 downto 0) := to_unsigned(2731, 16);  -- plan rows a line, 0.16

    ---------------------------------------------------------------------------
    -- Generated avid
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_go   : std_logic;
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Input side
    ---------------------------------------------------------------------------
    signal s1_y, s2_y, s3_y, s4_y : unsigned(9 downto 0) := (others => '0');
    signal s1_u, s2_u, s3_u, s4_u : unsigned(9 downto 0) := (others => '0');
    signal s1_v, s2_v, s3_v, s4_v : unsigned(9 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s_av   : std_logic_vector(C_LAT - 1 downto 5) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '0');        -- the pixel at t5
    signal s_ln   : unsigned(10 downto 0) := (others => '0');        -- the active line, 0 at the top
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s

    -- Osc
    signal o_ph   : unsigned(1 downto 0) := "00";
    signal o_vx   : unsigned(12 downto 0) := (others => '0');
    signal o_ra, o_rb, o_rc, o_op : unsigned(11 downto 0) := (others => '0');
    signal o_t    : unsigned(5 downto 0) := (others => '0');
    signal o_n    : std_logic := '0';
    signal o_s    : signed(7 downto 0) := (others => '0');
    signal o_acc  : signed(10 downto 0) := (others => '0');
    signal o_r    : unsigned(7 downto 0) := (others => '0');
    signal o_a8   : signed(7 downto 0) := (others => '0');
    signal o_ma, o_mb : unsigned(7 downto 0) := (others => '0');
    signal o_ok   : std_logic := '0';
    signal s4_oy  : unsigned(7 downto 0) := to_unsigned(16, 8);
    signal s4_ou, s4_ov : signed(7 downto 0) := (others => '0');

    -- level
    signal s5_y   : unsigned(9 downto 0) := (others => '0');
    signal s5_u, s5_v, s6_c : signed(9 downto 0) := (others => '0');
    signal s6_d   : signed(10 downto 0) := (others => '0');
    signal s7_pa  : signed(15 downto 0) := (others => '0');
    signal s7_pb  : signed(14 downto 0) := (others => '0');
    signal s7_ca  : signed(13 downto 0) := (others => '0');
    signal s7_cb  : signed(12 downto 0) := (others => '0');
    signal s8_p   : unsigned(18 downto 0) := (others => '0');
    signal s9_l   : unsigned(13 downto 0) := (others => '0');
    signal s8_c, s9_c : signed(9 downto 0) := (others => '0');
    signal s_l    : unsigned(9 downto 0) := (others => '0');
    signal s_u, s_v : signed(9 downto 0) := (others => '0');

    -- the 2 % / 98 % points
    signal s_lo   : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_hi   : unsigned(9 downto 0) := to_unsigned(940, 10);
    signal s_lot, s_hit : unsigned(9 downto 0) := (others => '0');
    signal s_clo, s_chi : unsigned(10 downto 0) := (others => '0');
    signal s_flo, s_fhi, s_blo, s_bhi, s_smp : std_logic := '0';
    signal s_sel  : unsigned(2 downto 0) := (others => '0');
    signal s_vpar : unsigned(1 downto 0) := "00";
    signal s_rng  : unsigned(9 downto 0) := to_unsigned(876, 10);
    signal s_g    : unsigned(8 downto 0) := to_unsigned(74, 9);      -- gain x 64, camera strength in it
    signal s_cg   : unsigned(6 downto 0) := to_unsigned(C_SAT, 7);   -- colour gain x 32, camera strength in it
    signal s_off  : unsigned(8 downto 0) := (others => '0');         -- the grey the picture fades to at K6 = 0

    -- serial multiplier / divider: a x b, or b / a (with m_in: 2^28 x pixel size / a); m_n + 1 steps
    signal m_go, m_dv, m_in, m_busy : std_logic := '0';
    signal m_a, m_d, m_hi : unsigned(17 downto 0) := (others => '0');
    signal m_b, m_lo : unsigned(17 downto 0) := (others => '0');
    signal m_n, m_cnt : unsigned(4 downto 0) := (others => '0');

    -- control sequence
    signal st     : unsigned(5 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_h6   : unsigned(9 downto 0) := to_unsigned(1023, 10);
    signal s_k6   : unsigned(8 downto 0) := to_unsigned(256, 9);     -- camera strength 0 .. 256
    signal s_ff   : unsigned(1 downto 0) := "00";                    -- the first fields after power-up
    signal s_pgo  : std_logic := '0';

    -- plan: cells
    signal c_h    : unsigned(4 downto 0) := (others => '0');
    signal c_s    : unsigned(1 downto 0) := (others => '0');
    signal c_g, c_gp : unsigned(6 downto 0) := (others => '0');
    signal c_run, c_pre, c_v1, c_end, c_bk, c_q8, c_nr : std_logic := '0';
    signal c_ls   : unsigned(1 downto 0) := (others => '0');
    signal c_ln   : unsigned(3 downto 0) := (others => '0');
    signal c_cnt, c_fst, c_lst : std_logic := '0';
    signal s_fy   : unsigned(21 downto 0) := (others => '0');        -- plan rows, 6.16, of the line being prepared
    signal s_va, s_vb, s_vd : unsigned(11 downto 0) := (others => '0');
    signal s_adr, s_swa : unsigned(11 downto 0) := (others => '0');
    signal s_swd  : unsigned(7 downto 0) := (others => '0');
    signal s_swe  : std_logic := '0';
    signal s_cs   : unsigned(10 downto 0) := (others => '0');
    signal s_ac1, s_ca : unsigned(13 downto 0) := (others => '0');
    signal s_awe  : std_logic;
    signal s_sq1, s_sq2, s_rb : unsigned(7 downto 0) := (others => '0');
    signal s_df   : signed(8 downto 0) := (others => '0');
    signal s_stp  : signed(8 downto 0) := (others => '0');
    signal s_ma   : signed(8 downto 0) := (others => '0');
    signal s_mb   : unsigned(6 downto 0) := (others => '0');
    signal s_mp   : signed(15 downto 0) := (others => '0');
    signal s_wa, s_wc : unsigned(6 downto 0) := (others => '0');
    signal s_sum  : signed(17 downto 0) := (others => '0');
    signal s_rwa  : unsigned(7 downto 0) := (others => '0');
    signal s_rwd  : unsigned(9 downto 0) := (others => '0');
    signal s_rwe  : std_logic := '0';

    -- plan: the walk along the line
    signal d_g    : std_logic_vector(4 downto 1) := (others => '0');
    signal d_rp   : unsigned(6 downto 0) := (others => '0');
    signal d_rq, d_rl, d_r0 : unsigned(9 downto 0) := (others => '0');
    signal d_dn, d_dl : signed(10 downto 0) := (others => '0');
    signal d_en, d_ec : signed(11 downto 0) := (others => '0');
    signal d_es   : signed(12 downto 0) := (others => '0');
    signal d_t1, d_t2 : std_logic := '0';
    signal d_s    : signed(17 downto 0) := (others => '0');
    signal d_v    : signed(21 downto 0) := (others => '0');

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- the engine's light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- its colour, Cb and Cr
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_ou0, s_ou1, s_ou2, s_ouf : signed(9 downto 0) := (others => '0');
    signal s_ov0, s_ov1, s_ov2, s_ovf : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;

    ---------------------------------------------------------------------------
    -- ENGINE
    ---------------------------------------------------------------------------
    -- controls
    type t_kn is array (0 to 4) of unsigned(12 downto 0);
    signal e_kn   : t_kn := (others => (others => '0'));             -- Beams, Detail, Aim, Power, Colour: 10.3, gliding
    signal e_km   : std_logic_vector(4 downto 0) := (others => '0'); -- under way
    signal e_gi   : unsigned(2 downto 0) := "000";
    signal e_gd   : signed(13 downto 0) := (others => '0');
    signal e_t    : unsigned(18 downto 0) := (others => '0');        -- motion clock
    signal e_set  : unsigned(2 downto 0) := "000";
    signal e_f0   : unsigned(10 downto 0);                           -- beam density
    signal e_nh   : unsigned(7 downto 0) := to_unsigned(120, 8);     -- half the number of beams
    signal e_c1   : unsigned(10 downto 0) := to_unsigned(960, 11);   -- the projector's place, pixels (the second one mirrors it)
    signal e_aim  : unsigned(12 downto 0) := (others => '0');
    signal e_ka   : unsigned(4 downto 0) := to_unsigned(10, 5);      -- filters across, 1/32
    signal e_kb   : unsigned(5 downto 0) := to_unsigned(20, 6);      -- down, 1/64
    signal e_kc   : unsigned(4 downto 0) := to_unsigned(22, 5);      -- 32 - e_ka
    signal e_kbl  : unsigned(5 downto 0) := to_unsigned(63, 6);
    signal e_kj   : unsigned(6 downto 0) := (others => '0');
    signal e_kq   : unsigned(5 downto 0) := (others => '0');
    signal e_fad  : unsigned(10 downto 0) := (others => '0');        -- what a beam loses: a line (1/8 of a step), or to a full outline
    signal e_amt  : unsigned(10 downto 0) := (others => '0');
    signal e_zo   : signed(5 downto 0) := (others => '0');           -- pixel size against line width, 1/8 octaves
    signal e_lg0  : unsigned(6 downto 0) := to_unsigned(42, 7);      -- slope at which a line begins to show
    signal e_bg, e_hg : unsigned(5 downto 0) := (others => '0');
    signal e_pp   : unsigned(9 downto 0);
    signal e_sm   : unsigned(5 downto 0) := to_unsigned(25, 6);      -- smoke
    signal e_hz   : unsigned(5 downto 0) := (others => '0');

    -- outlines
    signal e_a0, e_a1, e_a2 : signed(11 downto 0) := (others => '0');
    signal e_p    : signed(11 downto 0) := (others => '0');          -- the plan at this pixel, 0 .. 1023
    signal e_l1   : unsigned(9 downto 0) := (others => '0');
    signal e_as   : unsigned(10 downto 0) := (others => '0');
    signal e_fx, e_fz : signed(13 downto 0) := (others => '0');      -- the filter pair across, and what goes into it
    signal e_m1, e_m2 : signed(18 downto 0) := (others => '0');
    signal e_m    : unsigned(9 downto 0) := (others => '0');         -- pair of pixels
    signal e_wa   : unsigned(9 downto 0) := (others => '0');
    signal e_we   : std_logic;
    signal e_vq   : std_logic_vector(27 downto 0) := (others => '0');
    signal e_va, e_vb, e_vs, e_vc, e_vd, e_vn, e_v1 : signed(13 downto 0) := (others => '0');
    signal e_dd   : signed(14 downto 0) := (others => '0');
    signal e_mp   : signed(20 downto 0) := (others => '0');
    signal e_gy   : signed(14 downto 0) := (others => '0');
    signal e_w0, e_w1 : signed(13 downto 0) := (others => '0');
    signal e_d2, e_gx : signed(14 downto 0) := (others => '0');
    signal e_top, e_ln0 : std_logic := '1';                          -- the first two lines, the first
    signal e_da, e_db, e_dc : unsigned(13 downto 0) := (others => '0');
    signal e_ax, e_ay, e_hi, e_lo : unsigned(13 downto 0) := (others => '0');
    signal e_g    : unsigned(14 downto 0) := (others => '0');
    signal e_dz, e_gz : unsigned(8 downto 0) := (others => '0');
    signal e_dl, e_gl : unsigned(6 downto 0) := (others => '0');
    signal e_z    : signed(8 downto 0) := (others => '0');
    signal e_fd, e_fe : unsigned(3 downto 0) := (others => '0');
    signal e_co, e_ha : unsigned(3 downto 0) := (others => '0');
    signal e_c5, e_c6, e_c7 : unsigned(4 downto 0) := (others => '0');   -- an outline's core here, 0 .. 28
    signal e_h5   : unsigned(3 downto 0) := (others => '0');         -- its halo
    signal e_hp   : unsigned(9 downto 0) := (others => '0');
    signal e_hl   : unsigned(6 downto 0) := (others => '0');
    signal e_lr   : signed(11 downto 0) := (others => '0');
    signal e_rl   : unsigned(5 downto 0) := (others => '0');         -- the smoothed picture's light
    signal e_rf   : unsigned(5 downto 0) := (others => '0');

    -- beams
    signal e_den  : unsigned(13 downto 0) := (others => '0');        -- height above (below) the projector, plan rows x 256
    signal e_yp   : unsigned(5 downto 0) := (others => '0');
    signal e_sb   : unsigned(16 downto 0) := (others => '0');        -- beams a pixel, 0.16
    signal e_su   : unsigned(8 downto 0) := (others => '0');         -- colour a pixel, 0.18
    type t_b28 is array (0 to 1) of signed(27 downto 0);
    signal e_bc   : t_b28 := (others => (others => '0'));            -- place across a fan, in beams from its middle: 12.16
    type t_u18 is array (0 to 1) of unsigned(17 downto 0);
    signal e_u    : t_u18 := (others => (others => '0'));            -- the same as a colour, 0.18
    signal e_ld, e_ldu : std_logic := '0';
    signal e_pw   : std_logic := '0';
    signal e_pl   : unsigned(2 downto 0) := (others => '0');
    signal e_clr  : std_logic := '0';
    signal e_base : unsigned(4 downto 0) := (others => '0');         -- what the beams start a field with
    type t_x7 is array (0 to 1) of unsigned(6 downto 0);
    signal e_x    : t_x7 := (others => (others => '0'));             -- light of the beam here, one a projector
    signal e_b    : unsigned(6 downto 0) := (others => '0');
    signal e_hue, e_h0 : unsigned(6 downto 0) := (others => '0');
    signal e_cq   : std_logic_vector(15 downto 0) := (others => '0');
    signal e_k    : unsigned(6 downto 0) := (others => '0');
    signal m_ok   : std_logic;

    -- light and colour
    signal e_cu, e_cv : signed(5 downto 0) := (others => '0');       -- the picture's colour for the ring
    signal e_cy   : unsigned(5 downto 0) := (others => '0');
    signal e_cb, e_cr : signed(5 downto 0) := (others => '0');
    signal e_tt   : unsigned(7 downto 0) := (others => '0');
    signal e_tc   : unsigned(5 downto 0);
    signal e_ex   : unsigned(5 downto 0) := (others => '0');
    signal e_w, e_wv : unsigned(4 downto 0) := (others => '0');
    signal e_py   : unsigned(13 downto 0) := (others => '0');
    signal e_pu, e_pv : signed(11 downto 0) := (others => '0');
    signal e_sy   : unsigned(12 downto 0) := (others => '0');
    signal e_su1, e_sv1 : signed(9 downto 0) := (others => '0');

    -- changes of beam among the last four pixels
    function f_cnt(v : std_logic_vector(3 downto 0)) return unsigned is
    begin
        case v is
            when "0000" => return "000";
            when "0001" | "0010" | "0100" | "1000" => return "001";
            when "0011" | "0101" | "1001" | "0110" | "1010" | "1100" => return "010";
            when "1111" => return "100";
            when others => return "011";
        end case;
    end function;
    function f_abs(v : signed(14 downto 0)) return unsigned is        -- |v|, to the last bit but one
    begin
        return unsigned(v(13 downto 0) xor (13 downto 0 => v(14)));
    end function;
    -- floor(8 log2 x), good to 1/12 of an octave, in two halves
    function f_lga(x : unsigned(15 downto 0)) return unsigned is      -- two leading decisions & 7 bits
        variable y : unsigned(10 downto 0);
        variable e : unsigned(1 downto 0);
        variable z : unsigned(6 downto 0);
    begin
        if x(15 downto 8) /= "00000000" then
            e(1) := '1'; y := x(15 downto 5);
        else
            e(1) := '0'; y := x(7 downto 0) & "000";
        end if;
        if y(10 downto 7) /= "0000" then
            e(0) := '1'; z := y(10 downto 4);
        else
            e(0) := '0'; z := y(6 downto 0);
        end if;
        return e & z;
    end function;
    function f_lgb(v : unsigned(8 downto 0)) return unsigned is
        variable u : unsigned(4 downto 0);
        variable e : unsigned(1 downto 0);
    begin
        if v(6 downto 5) /= "00" then
            e(1) := '1'; u := v(6 downto 2);
        else
            e(1) := '0'; u := v(4 downto 0);
        end if;
        if u(4) = '1' then
            e(0) := '1'; return v(8 downto 7) & e & u(3 downto 1);
        else
            e(0) := '0'; return v(8 downto 7) & e & u(2 downto 0);
        end if;
    end function;
    function f_umul(a, g : unsigned) return unsigned is               -- unsigned a x g
        variable p : signed(a'length + g'length downto 0);
    begin
        p := f_mul(signed('0' & a), g);
        return unsigned(p(a'length + g'length - 1 downto 0));
    end function;

begin

    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4      => s_vc <= "11"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);  s_cm1 <= to_unsigned(8, 5);    -- 480
                when 8 | 12     => s_vc <= "10"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);  s_cm1 <= to_unsigned(8, 5);    -- 576
                when 5 | 6 | 14 => s_vc <= "01"; s_vstep <= "011"; s_wm1 <= to_unsigned(1279, 11); s_cm1 <= to_unsigned(15, 5);   -- 720p
                when others     => s_vc <= "00"; s_vstep <= "010"; s_wm1 <= to_unsigned(1919, 11); s_cm1 <= to_unsigned(23, 5);   -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 | 1 | 2 | 10 => s_il <= '1';
                when others             => s_il <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 => s_slow <= '0'; s_r50 <= '0';   -- 60 fields
                when 1 | 5 | 8 | 12          => s_slow <= '0'; s_r50 <= '1';   -- 50
                when 11 | 3 | 9              => s_slow <= '1'; s_r50 <= '1';   -- 25, 24
                when others                  => s_slow <= '1'; s_r50 <= '0';   -- 30
            end case;
            case to_integer(unsigned(s_tid)) is                                -- 45 x 65536 / lines a field
                when 0          => s_inc <= to_unsigned(12288, 16);
                when 4          => s_inc <= to_unsigned(6144, 16);
                when 8          => s_inc <= to_unsigned(10240, 16);
                when 12         => s_inc <= to_unsigned(5120, 16);
                when 5 | 6 | 14 => s_inc <= to_unsigned(4096, 16);
                when 1 | 2 | 10 => s_inc <= to_unsigned(5461, 16);
                when others     => s_inc <= to_unsigned(2731, 16);
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Generated avid. It starts 3 or 4 clocks after the source's first avid
    -- rise of the line, whichever keeps the hsync -> start parity at the
    -- source's usual value (saturating vote), and ends after the timing's
    -- width (or at hsync). The encoders pair Cb / Cr by counting from hsync.
    ---------------------------------------------------------------------------
    g_go <= '1' when (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') else '0';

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

            if g_go = '1' then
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
    -- Input latch, field start, counters
    ---------------------------------------------------------------------------
    p_in : process(clk)
    begin
        if rising_edge(clk) then
            s1_y  <= unsigned(data_in.y);
            s1_u  <= unsigned(data_in.v);              -- the hardware carries Cr on u and Cb on v
            s1_v  <= unsigned(data_in.u);
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_y  <= s1_y;  s2_u <= s1_u;  s2_v <= s1_v;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
            s3_y  <= s2_y;  s3_u <= s2_u;  s3_v <= s2_v;
            s4_y  <= s3_y;  s4_u <= s3_u;  s4_v <= s3_v;
            s_av  <= s_av(C_LAT - 2 downto 5) & g_avid;

            s_fld <= '0';
            if g_avid = '1' then
                s_nav <= (others => '0');
            elsif s_nav(10) = '0' then
                s_nav <= s_nav + 1;
                if s_nav = 1023 then
                    s_fld <= '1';
                end if;
            end if;

            if g_avid = '1' and s_av(5) = '0' then
                s_x <= (others => '0');
            else
                s_x <= s_x + 1;                        -- (runs on after the line: later stages use its low bits)
            end if;
            if s_fld = '1' then
                s_ln <= (others => '0');
            elsif s_av(7) = '1' and s_av(6) = '0' then
                s_ln <= s_ln + 1;
            end if;

            s_wp <= s_wp + 1;
        end if;
    end process;

    -- syncs: written at t2, read so that s_rs_q is t(C_LAT - 1)
    p_rrs : process(clk)
    begin
        if rising_edge(clk) then
            r_rs(to_integer(s_wp)) <= '0' & std_logic_vector(e_cu) & std_logic_vector(e_cv) & s2_fn & s2_vs & s2_hs;
            s_rs_q <= r_rs(to_integer(s_wp - (C_LAT - 4)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Osc: three travelling waves on a 4-pixel grid, one square table shared, summed and clipped into lights.
    -- The value of the group of four that began 8 pixels ago; before that the value at the line's start.
    ---------------------------------------------------------------------------
    p_osc : process(clk)
        variable v_y, v_x, v_r : unsigned(11 downto 0);
        variable v_q  : unsigned(7 downto 0);
        variable v_a  : unsigned(10 downto 0);
        variable v_v  : signed(9 downto 0);
        variable v_m, v_l : unsigned(6 downto 0);
        variable v_n  : std_logic;
        variable v_f  : unsigned(12 downto 0);
        variable v_w  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            -- the three phases at the line's start (1024 a period; the plan's row count is the height)
            if s_sw(4) = '1' then                          -- Osc
                v_y := s_fy(21 downto 10);
                v_f := s_fc;
            else                                           -- smoke for the beams: half the size, drifts with Speed
                v_y := s_fy(20 downto 9);
                v_f := e_t(18 downto 6);
            end if;
            o_ra <= shift_right(v_y, 2) + v_f(11 downto 0);
            o_rb <= not shift_right(v_y, 1) - v_f(11 downto 0);
            o_rc <= shift_right(v_y, 1) + v_f(12 downto 1);

            if g_go = '1' then
                o_ph <= "00";
            else
                o_ph <= o_ph + 1;
            end if;
            if g_avid = '0' then
                o_vx <= (others => '0');
            else
                o_vx <= o_vx + resize(s_vstep, 13);
            end if;
            -- the group in the pipe when the line starts is dropped
            if g_go = '1' then
                o_ok <= '0';
            elsif o_ph = 1 and g_avid = '1' and s_av(5) = '1' and s_x(2) = '1' then
                o_ok <= '1';
            elsif g_avid = '0' then
                o_ok <= '1';
            end if;

            if s_sw(4) = '1' then v_w := o_vx(12 downto 1); else v_w := o_vx(11 downto 0); end if;
            case o_ph is
                when "00"   => v_r := o_ra; v_x := v_w;
                when "01"   => v_r := o_rb; v_x := shift_right(v_w, 1);
                when others => v_r := o_rc; v_x := shift_right(v_w, 2);
            end case;
            o_op <= v_r + v_x;

            -- up and down over half a period, then a parabola: 124 at the crest, 0 at the crossing
            if o_op(8) = '1' then v_q := not o_op(7 downto 0); else v_q := o_op(7 downto 0); end if;
            o_t <= not v_q(7 downto 2);
            o_n <= o_op(9);
            if o_n = '1' then
                o_s <= signed('1' & f_sq6(o_t)) + 4;                      -- -(124 - sq)
            else
                o_s <= to_signed(124, 8) - signed('0' & f_sq6(o_t));
            end if;
            -- colour: a slow up-and-down along the first two waves, as sign and size
            if o_ph = 1 then
                o_ma <= (o_op(9) xor o_op(10)) & (o_op(8 downto 2) xor (6 downto 0 => not o_op(9)));
            end if;
            if o_ph = 2 then
                o_mb <= (o_op(9) xor o_op(10)) & (o_op(8 downto 2) xor (6 downto 0 => not o_op(9)));
            end if;

            if o_ph = 2 then
                o_acc <= to_signed(13, 11);
            else
                o_acc <= o_acc + resize(o_s, 11);
            end if;
            -- the light's ramp, x 1.5, clipped at 0 and 160; the wave itself stays on it as a little shading
            v_a := resize(unsigned(o_acc(9 downto 0)), 11) + resize(unsigned(o_acc(9 downto 1)), 11);
            if o_ph = 2 then
                if o_acc(10) = '1' then
                    o_r <= (others => '0');
                elsif v_a(10 downto 8) /= "000" or (v_a(7) = '1' and v_a(6 downto 5) /= "00") then
                    o_r <= to_unsigned(160, 8);
                else
                    o_r <= v_a(7 downto 0);
                end if;
                o_a8 <= resize(shift_right(o_acc, 3), 8);
                e_sm <= to_unsigned(25, 6) + unsigned(o_acc(10 downto 5));
            end if;

            if o_ph = 3 then
                v_m := o_ma(6 downto 0); v_n := o_ma(7);
            else
                v_m := o_mb(6 downto 0); v_n := o_mb(7);
            end if;
            if o_r(7) = '1' or v_m < o_r(6 downto 0) then v_l := v_m; else v_l := o_r(6 downto 0); end if;
            if o_ok = '1' then
                if o_ph = 3 then
                    v_v := signed(resize(o_r, 10)) + resize(o_a8, 10) + 44;
                    if v_v < 16 then
                        s4_oy <= to_unsigned(16, 8);
                    elsif v_v > 235 then
                        s4_oy <= to_unsigned(235, 8);
                    else
                        s4_oy <= unsigned(v_v(7 downto 0));
                    end if;
                    s4_ou <= signed((not v_n) & (std_logic_vector(v_l) xor (6 downto 0 => not v_n)));
                end if;
                if o_ph = 0 then
                    s4_ov <= signed((not v_n) & (std_logic_vector(v_l) xor (6 downto 0 => not v_n)));
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Source, level, camera strength.  s_l = (y - lo) x gain + grey, 0 .. 1023 at t10; s_u, s_v beside it
    -- (one multiplier: u of the even pixel, v of the odd one, both held for the pair)
    ---------------------------------------------------------------------------
    p_lvl : process(clk)
        variable v_d : signed(10 downto 0);
        variable v_c : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            if s_sw(4) = '1' then
                s5_y <= s4_oy & "00";
                s5_u <= resize(s4_ou, 10);
                s5_v <= resize(s4_ov, 10);
            else
                s5_y <= s4_y;
                s5_u <= signed((not s4_u(9)) & s4_u(8 downto 0));
                s5_v <= signed((not s4_v(9)) & s4_v(8 downto 0));
            end if;

            v_d := signed(resize(s5_y, 11)) - signed(resize(s_lo, 11));
            if v_d(10) = '1' then
                s6_d <= (others => '0');
            else
                s6_d <= v_d;
            end if;
            if s_x(0) = '0' then s6_c <= s5_u; else s6_c <= s5_v; end if;

            s7_pa <= f_mul(s6_d, s_g(4 downto 0));
            s7_pb <= f_mul(s6_d, s_g(8 downto 5));
            s7_ca <= f_mul(s6_c, s_cg(3 downto 0));
            s7_cb <= f_mul(s6_c, s_cg(6 downto 4));

            s8_p  <= unsigned(resize(s7_pa, 19)) + unsigned(shift_left(resize(s7_pb, 19), 5));
            v_c   := resize(s7_ca, 17) + shift_left(resize(s7_cb, 17), 4);
            if v_c(16 downto 14) = "000" or v_c(16 downto 14) = "111" then
                s8_c <= v_c(14 downto 5);
            else
                s8_c <= (9 => v_c(16), others => not v_c(16));
            end if;

            s9_l <= resize(s8_p(18 downto 6), 14) + resize(s_off, 14);
            s9_c <= s8_c;
            if s9_l(13 downto 10) /= "0000" then
                s_l <= (others => '1');
            else
                s_l <= s9_l(9 downto 0);
            end if;
            if s_x(0) = '0' then                      -- pixel 2m at t9 (s_x is t5: 2m + 4)
                s_u <= s9_c;
                s_v <= s8_c;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Auto level: every 8th pixel of every 4th line. One field counts the samples beyond each bound (too many
    -- = the bound moves out by 32), the next those beyond a line 8 inside it, or 32 inside it every other time
    -- (too few = it moves in by as much).
    ---------------------------------------------------------------------------
    p_srv : process(clk)
    begin
        if rising_edge(clk) then
            -- "enough" is 1024 samples at 1080p, 512 at 1080i / 720p, 256 / 128 at SD; half that for moving in
            case s_vc is
                when "00"   => s_sel <= '0' & s_il & s_vpar(0);
                when "01"   => s_sel <= '0' & '1' & s_vpar(0);
                when others => s_sel <= '1' & s_il & s_vpar(0);
            end case;
            s_smp <= '0';
            if s_av(5) = '1' and s_x(2 downto 0) = "000" and s_ln(1 downto 0) = "00" then
                s_smp <= '1';
            end if;
            s_blo <= '0';
            if s5_y < s_lot then s_blo <= '1'; end if;
            s_bhi <= '0';
            if s5_y > s_hit then s_bhi <= '1'; end if;
            if s_fld = '1' then
                s_clo <= (others => '0');
                s_chi <= (others => '0');
            elsif s_smp = '1' then
                if s_blo = '1' then s_clo <= s_clo + 1; end if;
                if s_bhi = '1' then s_chi <= s_chi + 1; end if;
            end if;
            -- the flags hold what the field reached
            if st = 2 then
                s_flo <= '0';
                s_fhi <= '0';
            else
                case s_sel is
                    when "000"  => s_flo <= s_flo or s_clo(10); s_fhi <= s_fhi or s_chi(10);
                    when "001"  => s_flo <= s_flo or s_clo(9);  s_fhi <= s_fhi or s_chi(9);
                    when "010"  => s_flo <= s_flo or s_clo(9);  s_fhi <= s_fhi or s_chi(9);
                    when "011"  => s_flo <= s_flo or s_clo(8);  s_fhi <= s_fhi or s_chi(8);
                    when "100"  => s_flo <= s_flo or s_clo(8);  s_fhi <= s_fhi or s_chi(8);
                    when "101"  => s_flo <= s_flo or s_clo(7);  s_fhi <= s_fhi or s_chi(7);
                    when "110"  => s_flo <= s_flo or s_clo(7);  s_fhi <= s_fhi or s_chi(7);
                    when others => s_flo <= s_flo or s_clo(6);  s_fhi <= s_fhi or s_chi(6);
                end case;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Serial multiplier and divider. After n steps of a x b: m_hi = product / 2^n, the rest in the top of m_lo.
    -- b / a (18 steps) -> m_lo
    ---------------------------------------------------------------------------
    p_mu : process(clk)
        variable v_a : unsigned(18 downto 0);
        variable v_r : unsigned(19 downto 0);
        variable v_b : unsigned(17 downto 0);
        variable v_s : unsigned(18 downto 0);
    begin
        if rising_edge(clk) then
            if m_go = '1' then
                m_busy <= '1';
                m_cnt  <= m_n;
                m_hi   <= (others => '0');
                if m_in = '1' then                                -- 1024 x 1 / 1.5 / 1.875 / 2.25: how big a pixel is
                    case s_vc is
                        when "00"   => m_hi(11 downto 7) <= "01000";
                        when "01"   => m_hi(11 downto 7) <= "01100";
                        when "10"   => m_hi(11 downto 7) <= "01111";
                        when others => m_hi(11 downto 7) <= "10010";
                    end case;
                end if;
                m_lo   <= m_b;
                m_d    <= m_a;
            elsif m_busy = '1' then
                m_cnt <= m_cnt - 1;
                if m_cnt = 0 then
                    m_busy <= '0';
                end if;
                if m_dv = '1' then
                    v_a := m_hi & m_lo(17);
                    v_r := resize(v_a, 20) - resize(m_d, 20);
                    if v_r(19) = '0' then
                        m_hi <= v_r(17 downto 0);
                    else
                        m_hi <= v_a(17 downto 0);
                    end if;
                    m_lo <= m_lo(16 downto 0) & not v_r(19);
                else
                    v_b := (others => '0');
                    if m_lo(0) = '1' then
                        v_b := m_d;
                    end if;
                    v_s  := resize(m_hi, 19) + resize(v_b, 19);
                    m_hi <= v_s(18 downto 1);
                    m_lo <= v_s(0) & m_lo(17 downto 1);
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Once a field, in vertical blanking: the controls, the level's two bounds and its gain, the plan's first line
    ---------------------------------------------------------------------------
    e_pp <= e_kn(3)(12 downto 3);
    e_f0 <= resize(e_kn(0)(12 downto 3), 11) + 64;
    e_ld  <= '1' when st = 28 and m_ok = '1' else '0';
    e_ldu <= '1' when st = 29 and m_ok = '1' else '0';
    m_ok <= not m_go and not m_busy;

    p_ctl : process(clk)
        variable v_kt : unsigned(9 downto 0);
        variable v_gd : signed(12 downto 0);
        variable v_sp : unsigned(8 downto 0);
        variable v_dc : unsigned(13 downto 0);
        variable v_dt : unsigned(5 downto 0);
        variable v_z  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            m_go  <= '0';
            s_pgo <= '0';
            -- while a line is drawn s_fy is the next one's (and the first line's until the plan's first pass ends)
            if s_av(15) = '1' or st = 22 then
                if s_sw(1) = '1' then v_dc := to_unsigned(2880, 14); else v_dc := to_unsigned(14401, 14); end if;
                e_den <= (s_fy(21 downto 8) xor (13 downto 0 => not s_sw(1))) + v_dc;
            end if;
            if s_fld = '1' then
                st <= to_unsigned(1, 6);
            else
                case to_integer(st) is
                    when 0 =>
                        if s_av(31) = '1' and s_av(30) = '0' then
                            st <= to_unsigned(24, 6);
                        end if;
                    when 1 =>
                        if f_move(unsigned(registers_in(5)), s_h6) then
                            s_h6 <= unsigned(registers_in(5));
                        end if;
                        s_sw <= registers_in(6)(4 downto 0);
                        if s_slow = '1' then
                            s_fc <= s_fc + 2;
                        else
                            s_fc <= s_fc + 1;
                        end if;
                        if s_ff /= 3 then
                            s_ff <= s_ff + 1;
                        end if;
                        s_rng <= s_hi - s_lo;
                        st <= st + 1;
                    when 2 =>
                        s_k6 <= resize(s_h6(9 downto 2), 9) + resize(s_h6(9 downto 9), 9);
                        if s_vpar(0) = '0' then
                            if s_flo = '1' then
                                if s_lo < 96 then s_lo <= to_unsigned(64, 10); else s_lo <= s_lo - 32; end if;
                            end if;
                            if s_fhi = '1' then
                                if s_hi > 908 then s_hi <= to_unsigned(940, 10); else s_hi <= s_hi + 32; end if;
                            end if;
                        elsif s_vpar(1) = '0' then
                            if s_rng >= 212 then
                                if s_flo = '0' then s_lo <= s_lo + 8; end if;
                                if s_fhi = '0' then s_hi <= s_hi - 8; end if;
                            end if;
                        elsif s_rng >= 260 then
                            if s_flo = '0' then s_lo <= s_lo + 32; end if;
                            if s_fhi = '0' then s_hi <= s_hi - 32; end if;
                        end if;
                        s_vpar <= s_vpar + 1;
                        st <= st + 1;
                    when 3 =>
                        s_rng <= s_hi - s_lo;
                        if s_vpar(0) = '0' then
                            s_lot <= s_lo;
                            s_hit <= s_hi;
                        elsif s_vpar(1) = '0' then
                            s_lot <= s_lo + 8;
                            s_hit <= s_hi - 8;
                        else
                            s_lot <= s_lo + 32;
                            s_hit <= s_hi - 32;
                        end if;
                        st <= st + 1;
                    when 4 =>
                        m_a  <= resize(s_rng, 18);
                        m_b  <= to_unsigned(65472, 18);
                        m_n  <= to_unsigned(17, 5);
                        m_dv <= '1';
                        m_go <= '1';
                        st   <= st + 1;
                    when 5 =>                                             -- gain x camera strength
                        if m_go = '0' and m_busy = '0' then
                            m_a  <= resize(m_lo(8 downto 0), 18);
                            m_b  <= resize(s_k6, 18);
                            m_dv <= '0';
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 6 =>
                        if m_go = '0' and m_busy = '0' then
                            s_g  <= m_lo(16 downto 8);
                            m_a  <= to_unsigned(C_SAT, 18);
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 7 =>
                        if m_go = '0' and m_busy = '0' then
                            s_cg <= m_lo(14 downto 8);
                            m_a  <= to_unsigned(430, 18);
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 8 =>
                        if m_go = '0' and m_busy = '0' then
                            s_off <= to_unsigned(430, 9) - m_lo(16 downto 8);
                            s_pgo <= '1';                                 -- the plan's first line
                            st    <= st + 1;
                        end if;
                    ---------------------------------------------------------------
                    -- ENGINE: the five gliding knobs go round a ring, a quarter of the way a field
                    ---------------------------------------------------------------
                    when 9 =>
                        case e_gi is
                            when "000"  => v_kt := unsigned(registers_in(0));
                            when "001"  => v_kt := unsigned(registers_in(1));
                            when "010"  => v_kt := unsigned(registers_in(2));
                            when "011"  => v_kt := unsigned(registers_in(7));
                            when others => v_kt := unsigned(registers_in(3));
                        end case;
                        e_gd <= signed(unsigned'('0' & v_kt & "000")) - signed('0' & e_kn(0));
                        st <= st + 1;
                    when 10 =>
                        v_gd := (others => '0');
                        if s_ff /= 3 then
                            v_gd := e_gd(12 downto 0);
                        elsif e_km(0) = '1' then
                            v_gd := e_gd(13) & e_gd(13 downto 2);
                        end if;
                        e_kn <= e_kn(1 to 4) & unsigned(signed(e_kn(0)) + v_gd);
                        -- a knob starts to move once it is 4 counts away, and then goes all the way
                        e_km(3 downto 0) <= e_km(4 downto 1);
                        if e_gd(13 downto 2) = 0 then
                            e_km(4) <= '0';
                        elsif e_gd(13 downto 5) /= "000000000" and e_gd(13 downto 5) /= "111111111" then
                            e_km(4) <= '1';
                        else
                            e_km(4) <= e_km(0);
                        end if;
                        if e_gi = 4 then
                            e_gi <= (others => '0');
                            st   <= st + 1;
                        else
                            e_gi <= e_gi + 1;
                            st   <= to_unsigned(9, 6);
                        end if;
                    when 11 =>
                        -- motion clock
                        v_sp := '0' & unsigned(registers_in(4)(9 downto 2));
                        if s_slow = '1' then
                            v_sp := unsigned(registers_in(4)(9 downto 2)) & '0';
                        end if;
                        e_t <= e_t + v_sp;
                        v_z   := shift_left(resize(e_kn(4)(12 downto 3), 12), 1) + resize(e_kn(4)(12 downto 3), 12);
                        e_set <= v_z(11 downto 9);
                        -- filter widths: Detail, and the size of a pixel pair / a line
                        case std_logic_vector'(s_sw(0) & s_vc) is
                            when "000"  => e_kj <= to_unsigned(12, 7);
                            when "001"  => e_kj <= to_unsigned(19, 7);
                            when "010" | "011" => e_kj <= to_unsigned(24, 7);
                            when "100"  => e_kj <= to_unsigned(20, 7);
                            when "101"  => e_kj <= to_unsigned(27, 7);
                            when others => e_kj <= to_unsigned(32, 7);
                        end case;
                        m_a  <= resize(e_f0, 18);                         -- half the beams
                        m_b  <= to_unsigned(845, 18);
                        m_n  <= to_unsigned(11, 5);
                        m_go <= '1';
                        st   <= st + 1;
                    when 12 | 15 =>
                        v_dt := '0' & e_kn(1)(12 downto 8);
                        if s_sw(0) = '1' then                             -- Raster: finer, and twice the travel
                            v_dt := e_kn(1)(12 downto 8) & '0';
                        end if;
                        e_kj <= e_kj + v_dt;
                        st <= st + 1;
                    when 13 | 16 =>
                        if e_kj(6) = '1' then
                            e_kq <= to_unsigned(C_K(63), 6);
                        else
                            e_kq <= to_unsigned(C_K(to_integer(e_kj(5 downto 0))), 6);
                        end if;
                        st <= st + 1;
                    when 14 =>
                        e_ka <= e_kq(5 downto 1);
                        case std_logic_vector'(s_sw(0) & s_vc & s_il) is
                            when "0000" => e_kj <= to_unsigned(0, 7);
                            when "0001" => e_kj <= to_unsigned(12, 7);
                            when "0010" | "0011" => e_kj <= to_unsigned(7, 7);
                            when "0100" => e_kj <= to_unsigned(11, 7);
                            when "0101" => e_kj <= to_unsigned(23, 7);
                            when "0110" => e_kj <= to_unsigned(14, 7);
                            when "0111" => e_kj <= to_unsigned(26, 7);
                            when "1000" => e_kj <= to_unsigned(8, 7);
                            when "1001" => e_kj <= to_unsigned(20, 7);
                            when "1010" | "1011" => e_kj <= to_unsigned(15, 7);
                            when "1100" => e_kj <= to_unsigned(19, 7);
                            when "1101" => e_kj <= to_unsigned(31, 7);
                            when "1110" => e_kj <= to_unsigned(22, 7);
                            when others => e_kj <= to_unsigned(34, 7);
                        end case;
                        -- a line shows from this slope: lower for wide filters and for Osc, higher where a pixel is bigger
                        case std_logic_vector'(s_sw(4) & s_vc) is
                            when "000"  => v_dt := to_unsigned(33, 6);
                            when "001"  => v_dt := to_unsigned(38, 6);
                            when "010" | "011" => v_dt := to_unsigned(41, 6);
                            when "100"  => v_dt := to_unsigned(23, 6);
                            when "101"  => v_dt := to_unsigned(28, 6);
                            when others => v_dt := to_unsigned(31, 6);
                        end case;
                        e_lg0 <= resize(v_dt, 7) + resize(e_kn(1)(12 downto 9), 7) + resize(e_kn(1)(12 downto 11), 7);
                        if s_sw(0) = '1' then
                            v_dt := to_unsigned(20, 6);
                        else
                            v_dt := resize(e_pp(9 downto 6), 6) + 5;
                        end if;
                        e_bg <= resize(e_pp(9 downto 5), 6) + v_dt;
                        e_hg <= e_pp(9) & not e_pp(9) & e_pp(8 downto 5);
                        st <= st + 1;
                    when 17 =>
                        e_kb <= e_kq;
                        e_kc <= (not e_ka) + 1;                           -- 32 - e_ka
                        e_zo <= to_signed(C_ZO(to_integer(unsigned'(unsigned(s_vc) & e_pp(9 downto 7)))), 6);
                        if m_ok = '1' then
                            e_nh <= m_hi(7 downto 0);
                            -- sway: a slow swing either way
                            m_a  <= resize(e_t(14 downto 8), 18);
                            m_b  <= resize(not e_t(14 downto 8), 18);
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 18 =>
                        if m_ok = '1' then
                            e_aim <= resize(e_kn(2)(12 downto 3) & "00", 13) + ((not e_t(15)) & (m_lo(17 downto 10) xor (7 downto 0 => e_t(15))));
                            st <= st + 1;
                        end if;
                    when 19 =>
                        st <= st + 1;
                    when 20 =>
                        case s_vc is                                      -- 1.75 x the width
                            when "00"   => m_a <= to_unsigned(3360, 18);
                            when "01"   => m_a <= to_unsigned(2240, 18);
                            when others => m_a <= to_unsigned(1260, 18);
                        end case;
                        m_b  <= resize(e_aim, 18);
                        m_n  <= "011" & s_sw(2) & '0';                    -- two projectors: a quarter as far in, 13 .. 15 steps
                        m_go <= '1';
                        st   <= st + 1;
                    when 21 =>
                        if m_ok = '1' then
                            e_c1 <= m_hi(10 downto 0);
                            -- what a beam loses: (1 - Power)^2 a line, or this much to an outline (from above)
                            m_a  <= resize(not e_pp, 18);
                            m_b  <= resize((not e_pp) & "00", 18);
                            m_n  <= to_unsigned(11, 5);
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 22 =>
                        if m_ok = '1' then
                            m_a <= resize(s_inc, 18);
                            if s_sw(1) = '1' then
                                m_b <= resize(not e_pp(9 downto 2), 18);
                            else
                                m_b <= resize(m_hi(9 downto 0), 18);
                            end if;
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 23 =>
                        if m_ok = '1' then
                            if s_sw(1) = '1' then e_fad <= m_hi(10 downto 0); else e_fad <= m_hi(14 downto 4); end if;
                            st <= st + 1;
                        end if;
                    ---------------------------------------------------------------
                    -- the next line's beams, worked out after each line, 75 clocks. r = 2^28 x (pixel size) / height above the projector
                    ---------------------------------------------------------------
                    when 24 =>
                        m_a  <= resize(e_den, 18);
                        m_b  <= (others => '0');
                        m_dv <= '1';
                        m_in <= '1';
                        m_n  <= to_unsigned(17, 5);
                        m_go <= '1';
                        e_yp <= e_den(10 downto 5) - e_t(11 downto 6);
                        st   <= st + 1;
                    when 25 =>
                        if m_ok = '1' then
                            m_a  <= m_lo;
                            m_b  <= resize(e_f0, 18);
                            m_dv <= '0';
                            m_in <= '0';
                            m_n  <= to_unsigned(10, 5);
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 26 =>
                        if m_ok = '1' then
                            e_sb <= m_hi(16 downto 0);
                            m_b  <= to_unsigned(5, 18);
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 27 =>
                        if m_ok = '1' then
                            e_su <= m_hi(8 downto 0);
                            m_a  <= resize(e_sb, 18);
                            m_b  <= resize(e_c1, 18);
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 28 =>
                        if m_ok = '1' then                                -- e_bc <= - e_sb x e_c1
                            m_a  <= resize(e_su, 18);
                            m_go <= '1';
                            st   <= st + 1;
                        end if;
                    when 29 =>
                        if m_ok = '1' then                                -- e_u <= - e_su x e_c1
                            st <= (others => '0');
                        end if;
                    when others => st <= (others => '0');
                end case;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The plan. While a line is drawn the cells below it are summed (8 x 8 samples a cell; 8 x 4 on the
    -- interlaced SD timings), and the plan is worked out for the next line, a column at a time: 9 steps a cell.
    ---------------------------------------------------------------------------
    p_rpl : process(clk)
    begin
        if rising_edge(clk) then
            if s_swe = '1' then
                r_pl(to_integer(s_swa)) <= std_logic_vector(s_swd);
            end if;
            s_plq <= r_pl(to_integer(s_adr));
        end if;
    end process;

    s_awe <= '1' when c_h = 1 and c_v1 = '1' and c_cnt = '1' else '0';

    p_racc : process(clk)
    begin
        if rising_edge(clk) then
            if s_awe = '1' then
                r_acc(to_integer('0' & c_gp)) <= "00" & std_logic_vector(s_ca);
            end if;
            s_acq <= r_acc(to_integer('0' & c_g));
        end if;
    end process;

    p_rrow : process(clk)
    begin
        if rising_edge(clk) then
            if s_rwe = '1' then
                r_row(to_integer(s_rwa)) <= "000000" & std_logic_vector(s_rwd);
            end if;
            s_rwq <= r_row(to_integer(c_bk & d_rp));
        end if;
    end process;

    p_plan : process(clk)
        variable v_smp : std_logic;
        variable v_fy  : unsigned(22 downto 0);
        variable v_cy  : unsigned(16 downto 0);
        variable v_m8  : unsigned(7 downto 0);
        variable v_k   : signed(8 downto 0);
        variable v_e   : signed(8 downto 0);
        variable v_b   : unsigned(11 downto 0);
        variable v_t   : unsigned(6 downto 0);
        variable v_d   : signed(8 downto 0);
        variable v_ls  : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            -------------------------------------------------------------------
            -- cells: c_h = the clock within a cell, 0 when the cell's first pixel is at t10; c_g = the column
            -------------------------------------------------------------------
            c_end <= '0';
            c_q8  <= '0';
            if (s_av(9) = '1' and s_av(10) = '0') or s_pgo = '1' then
                c_h   <= (others => '0');
                c_s   <= (others => '0');
                c_g   <= (others => '0');
                c_v1  <= '0';
                c_run <= '1';
                c_pre <= s_pgo;
            else
                if c_h = s_cm1 then
                    c_h  <= (others => '0');
                    c_s  <= (others => '0');
                    c_gp <= c_g;
                    if c_run = '1' then
                        c_g  <= c_g + 1;
                        c_v1 <= not c_pre;
                    end if;
                else
                    c_h <= c_h + 1;
                    if c_s = 2 then c_s <= (others => '0'); else c_s <= c_s + 1; end if;
                end if;
                if c_h = 8 then
                    c_q8 <= '1';
                    if c_run = '1' and c_g(6) = '1' and c_g(4) = '1' then       -- one cell after the last
                        c_run <= '0';
                        c_v1  <= '0';
                        c_end <= '1';
                    end if;
                end if;
            end if;

            -------------------------------------------------------------------
            -- down the screen: s_fy is the line being prepared, one below the line being drawn
            -------------------------------------------------------------------
            v_cy := resize(s_fy(15 downto 0), 17) + resize(s_inc, 17);
            if s_fld = '1' then
                s_fy  <= resize(s_inc(15 downto 1), 22);
                s_va  <= (others => '0');
                s_vb  <= (others => '0');
                s_vd <= to_unsigned(80, 12);
                c_ls  <= (others => '0');
                c_ln  <= (others => '0');
                c_nr  <= '0';
            elsif c_end = '1' then
                c_bk <= not c_bk;
                s_fy <= (s_fy(21 downto 16) + v_cy(16 downto 16)) & v_cy(15 downto 0);
                if v_cy(16) = '1' then
                    s_va <= s_vb;
                    s_vb <= s_vd;
                    if s_fy(21 downto 16) /= C_GY - 2 then
                        s_vd <= s_vd + 80;
                    end if;
                end if;
                c_nr <= v_cy(16);
                if c_pre = '0' then
                    if c_nr = '1' then
                        c_ls <= (others => '0');
                        c_ln <= (others => '0');
                    elsif (s_vc = "00" and s_il = '0' and c_ls /= 2) or (s_vc = "01" and c_ls /= 1) then
                        c_ls <= c_ls + 1;
                    else
                        c_ls <= (others => '0');
                        if c_ln(3) = '0' then
                            c_ln <= c_ln + 1;
                        end if;
                    end if;
                end if;
            end if;
            c_cnt <= '0';
            if c_ls = 0 and c_ln(3) = '0' and not (s_vc(1) = '1' and s_il = '1' and c_ln(2) = '1') then
                c_cnt <= '1';
            end if;
            c_fst <= '0';
            if c_ln = 0 then c_fst <= '1'; end if;
            c_lst <= '0';
            if c_ln = 7 or (s_vc(1) = '1' and s_il = '1' and c_ln = 3) then c_lst <= '1'; end if;

            -------------------------------------------------------------------
            -- capture: a cell's eight samples on this line, then onto its sum over the lines above
            -------------------------------------------------------------------
            case s_vc is
                when "00"   => v_smp := c_s(0);
                when "01"   => v_smp := c_h(0);
                when others => v_smp := '1';
            end case;
            if c_h = 0 then
                s_cs <= (others => '0');
            elsif v_smp = '1' then
                s_cs <= s_cs + resize(s_l(9 downto 2), 11);
            end if;
            if c_fst = '1' then
                s_ac1 <= (others => '0');
            else
                s_ac1 <= unsigned(s_acq(13 downto 0));
            end if;
            if c_h = 0 then
                s_ca <= s_ac1 + resize(s_cs, 14);
            end if;

            -- ease: the store moves toward the new mean by 1/8 (1/4 at 24 .. 30 fields), and stays put within 2
            if s_vc(1) = '1' and s_il = '1' then v_m8 := s_ca(12 downto 5); else v_m8 := s_ca(13 downto 6); end if;
            s_df <= signed(resize(v_m8, 9)) - signed(resize(s_rb, 9));
            if s_df(8) = '1' then
                v_k := to_signed(2, 9);
            elsif s_slow = '1' then
                v_k := to_signed(1, 9);
            else
                v_k := to_signed(5, 9);
            end if;
            v_e := s_df + v_k;
            if s_slow = '1' then
                s_stp <= shift_right(v_e, 2);
            else
                s_stp <= shift_right(v_e, 3);
            end if;
            s_swe <= '0';
            if c_h = 3 then
                if s_ff /= 3 then
                    s_swd <= v_m8;
                else
                    s_swd <= s_rb + unsigned(s_stp(7 downto 0));
                end if;
                s_swa <= s_vb + resize(c_gp, 12);
                s_swe <= c_v1 and c_cnt and c_lst;
            end if;

            -------------------------------------------------------------------
            -- the next line, one column a cell: b + (a - b) (1 - t)^2 / 2 + (c - b) t^2 / 2, a / b / c = the rows
            -- above / at / below
            -------------------------------------------------------------------
            case to_integer(c_h) is
                when 0      => v_b := s_va;
                when 1      => v_b := s_vb;
                when others => v_b := s_vd;
            end case;
            s_adr <= v_b + resize(c_g, 12);
            s_sq1 <= unsigned(s_plq);
            s_sq2 <= s_sq1;
            if c_h = 4 then
                s_rb <= s_sq1;
            end if;
            v_t := s_fy(15 downto 9);
            v_d := signed(resize(s_sq2, 9)) - signed(resize(s_sq1, 9));
            case to_integer(c_h) is
                when 4      => s_ma <= v_d;                               s_mb <= s_wa;
                when 5      => s_ma <= not v_d;                           s_mb <= s_wc;
                when 6      => s_ma <= signed(resize(v_t, 9));            s_mb <= v_t;
                when others => s_ma <= signed(resize(not v_t, 9));        s_mb <= not v_t;
            end case;
            s_mp <= resize(f_mul(s_ma, s_mb), 16);
            if c_h = 5 then
                s_sum <= signed(resize(s_rb & "10000000", 18));
            else
                s_sum <= s_sum + resize(s_mp, 18);
            end if;
            if c_h = 8 then
                s_wc <= unsigned(s_mp(13 downto 7));
            end if;
            if c_q8 = '1' then
                s_wa <= unsigned(s_mp(13 downto 7));
            end if;
            s_rwe <= '0';
            if c_h = 8 then
                s_rwa <= (not c_bk) & c_g;
                s_rwd <= unsigned(s_sum(15 downto 6));
                if c_run = '1' and (c_g(6) and c_g(4)) = '0' then
                    s_rwe <= '1';
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The walk along the line. R = the plan's columns on this line (8.2). Inside a cell the slope changes evenly:
    --   d_v += d_s;  d_s += 2 e(g), or e(g) + e(g + 1) where a cell ends;  e(g) = R(g+1) - 2 R(g) + R(g-1)
    -- d_v = 2 N^2 x (value - d_r0) at t13, exact.
    ---------------------------------------------------------------------------
    p_walk : process(clk)
        variable v_tk : std_logic;
    begin
        if rising_edge(clk) then
            d_g <= d_g(3 downto 1) & g_go;                -- d_g(1) = pixel 0 at t4
            v_tk := '0';
            if c_h = 4 and s_av(14) = '1' then
                v_tk := '1';
            end if;
            if g_go = '1' then
                d_rp <= (others => '0');
            elsif (d_g(1) = '1' or d_g(2) = '1' or v_tk = '1') and d_rp /= 79 then
                d_rp <= d_rp + 1;
            end if;
            d_rq <= unsigned(s_rwq(9 downto 0));
            if d_g(3) = '1' then                          -- t6: column 0
                d_r0 <= d_rq;
            end if;
            if d_g(3) = '1' or d_g(4) = '1' or v_tk = '1' then
                d_rl <= d_rq;
                d_dn <= signed(resize(d_rq, 11)) - signed(resize(d_rl, 11));
            end if;
            d_t1 <= d_g(4) or v_tk;
            d_t2 <= d_t1;
            if d_g(3) = '1' then
                d_dl <= (others => '0');
            elsif d_t1 = '1' then
                d_dl <= d_dn;
                d_en <= resize(d_dn, 12) - resize(d_dl, 12);
            end if;
            if d_t2 = '1' then
                d_es <= resize(d_ec, 13) + resize(d_en, 13);
            end if;
            if s_av(12) = '0' then
                d_ec <= (others => '0');
                d_s  <= (others => '0');
            elsif c_h = 2 then
                d_ec <= d_en;
                d_s  <= d_s + resize(d_es, 18);
            else
                d_s  <= d_s + resize(d_ec & '0', 18);
            end if;
            if s_av(13) = '0' then
                d_v <= (others => '0');
            else
                d_v <= d_v + resize(d_s, 22);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Outlines. d = light - plan, summed over pairs of pixels; two one-pole filters across that share one register
    -- and one pair of multipliers (e_fx = the first filter's value and the second's in turn), two down that share
    -- a subtractor, a multiplier and an adder. T = the clock with pixels 2m and 2m + 1 at t11 and t10, s_x(0) = '0'.
    ---------------------------------------------------------------------------
    e_we <= s_av(20) and not s_x(0);

    p_rv : process(clk)
    begin
        if rising_edge(clk) then
            if e_we = '1' then
                r_v(to_integer(e_wa)) <= std_logic_vector(e_v1) & std_logic_vector(e_vn);
            end if;
            e_vq <= r_v(to_integer(e_m));
        end if;
    end process;

    p_flt : process(clk)
        variable v_x, v_y : signed(11 downto 0);
        variable v_d : signed(12 downto 0);
        variable v_a : signed(13 downto 0);
        variable v_s : signed(19 downto 0);
        variable v_n : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            -- the plan here: d_v / 1152, / 512 or / 162, onto the line's first value
            case s_vc is
                when "00"   => e_a0 <= d_v(21 downto 10);
                when "01"   => e_a0 <= d_v(20 downto 9);
                when others => e_a0 <= d_v(18 downto 7);
            end case;
            case s_vc is
                when "00"   => v_x := shift_right(e_a0, 3); v_y := shift_right(e_a0, 6);
                when "01"   => v_x := (others => '0');      v_y := (others => '0');
                when others => v_x := shift_right(e_a0, 2); v_y := shift_right(e_a0, 5);
            end case;
            e_a1 <= e_a0 - v_x;
            e_a2 <= signed(resize(d_r0, 12)) + v_y;
            e_p  <= e_a1 + e_a2;

            -- across. T: the pair's sum; T + 1: less the plan
            e_l1 <= s_l;
            e_as <= resize(e_l1, 11) + resize(s_l, 11);
            v_d  := signed(resize(e_as, 13)) - signed(e_p & '0');
            v_a  := v_d(11 downto 0) & "10";
            if s_x(0) = '1' then
                e_fz <= v_a;
            else
                e_fz <= e_fx;
            end if;
            e_m1 <= f_mul(e_fx, e_kc);
            e_m2 <= f_mul(e_fz, e_ka);
            v_s  := resize(e_m1, 20) + resize(e_m2, 20);
            if s_av(12) = '1' and s_av(13) = '0' then     -- both filters start at the line's first pair
                e_fx <= v_a;
            elsif not (s_av(13) = '1' and s_av(14) = '0') then
                e_fx <= v_s(18 downto 5);
            end if;

            -- down. T + 5: the second filter's value, and the two of the line above
            if s_x(0) = '0' then
                if s_av(13) = '1' and s_av(14) = '0' then
                    e_m <= (others => '0');
                else
                    e_m <= e_m + 1;
                end if;
            end if;
            if s_x(0) = '1' then
                e_va <= e_fx;
                e_vb <= signed(e_vq(27 downto 14));
            else
                if e_top = '0' then                       -- (at the top both start from the picture)
                    e_va <= e_vb;
                end if;
                e_vb <= e_vs;
            end if;
            e_vs <= signed(e_vq(13 downto 0));
            e_dd <= resize(e_va, 15) - resize(e_vb, 15);
            e_mp <= f_mul(e_dd, e_kbl);
            e_vc <= e_vb;
            e_vd <= e_vc;
            v_n  := resize(e_vd & '1', 16) + e_mp(20 downto 5);
            e_vn <= v_n(14 downto 1);
            if s_x(0) = '1' then
                e_v1 <= e_vn;
                e_gy <= e_mp(20 downto 6);
                e_wa <= e_m - 3;
            end if;
            if e_we = '1' then
                e_w0 <= e_w1;
                e_w1 <= e_vn;
            end if;

            -- the first two lines only load the filters
            e_top <= '0';
            e_ln0 <= '0';
            if s_ln(10 downto 1) = 0 then
                e_top <= '1';
                e_ln0 <= not s_ln(0);
            end if;
            if e_top = '1' then
                e_kbl <= to_unsigned(63, 6);
            else
                e_kbl <= e_kb;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Distance to the outline = |d| / slope, as a difference of logarithms; core, halo and how clear the outline is
    ---------------------------------------------------------------------------
    p_dst : process(clk)
        variable v_b : signed(13 downto 0);
        variable v_l : signed(8 downto 0);
        variable v_h : signed(5 downto 0);
    begin
        if rising_edge(clk) then
            -- t25: twice the value (between the pairs too), change a pair
            if s_x(0) = '1' then v_b := e_w0; else v_b := e_w1; end if;
            e_d2 <= resize(e_w0, 15) + resize(v_b, 15);
            e_gx <= resize(e_w1, 15) - resize(e_w0, 15);
            -- t26
            e_da <= f_abs(e_d2);
            e_ax <= f_abs(e_gx);
            if s_il = '1' then
                e_ay <= f_abs(e_gy);
            else
                e_ay <= f_abs(e_gy(13 downto 0) & '0');
            end if;
            e_lr <= resize(shift_right(e_d2, 4), 12) + e_p;
            -- t27
            if e_ax > e_ay then
                e_hi <= e_ax; e_lo <= e_ay;
            else
                e_hi <= e_ay; e_lo <= e_ax;
            end if;
            e_db <= e_da;
            if e_lr(11) = '1' then
                e_rl <= (others => '0');
            elsif e_lr(10) = '1' then
                e_rl <= (others => '1');
            else
                e_rl <= unsigned(e_lr(9 downto 4));
            end if;
            e_rf <= to_unsigned(22, 6) + resize(e_rl(5 downto 1), 6) + resize(e_rl(5 downto 3), 6);
            -- t28 .. t30
            e_g  <= resize(e_hi, 15) + resize(e_lo(13 downto 2), 15) + resize(e_lo(13 downto 3), 15);
            e_dc <= e_db;
            e_dz <= f_lga(resize(e_dc, 16));
            e_gz <= f_lga(resize(e_g, 16));
            e_dl <= f_lgb(e_dz);
            e_gl <= f_lgb(e_gz);
            -- t31
            e_z  <= signed(resize(e_dl, 9)) - signed(resize(e_gl, 9)) + resize(e_zo, 9);
            v_l  := signed(resize(e_gl, 9)) - signed(resize(e_lg0, 9));
            if v_l(8) = '1' then
                e_fd <= (others => '0');
            elsif v_l(7 downto 4) /= "0000" then
                e_fd <= (others => '1');
            else
                e_fd <= unsigned(v_l(3 downto 0));
            end if;
            -- t32
            if e_z(8) = '1' and e_z(7 downto 5) /= "111" then
                v_h := to_signed(-32, 6);
            elsif e_z(8) = '0' and e_z(7 downto 5) /= "000" then
                v_h := to_signed(31, 6);
            else
                v_h := e_z(5 downto 0);
            end if;
            e_ha <= to_unsigned(C_HALO(to_integer(v_h)), 4);
            case to_integer(v_h) is
                when -2     => e_co <= to_unsigned(13, 4);
                when -1     => e_co <= to_unsigned(11, 4);
                when 0      => e_co <= to_unsigned(8, 4);
                when 1      => e_co <= to_unsigned(5, 4);
                when 2      => e_co <= to_unsigned(2, 4);
                when others =>
                    if v_h(5) = '1' then e_co <= to_unsigned(15, 4); else e_co <= to_unsigned(0, 4); end if;
            end case;
            e_fe <= e_fd;
            -- t33
            if s_av(32) = '0' or e_top = '1' or s_sw(0) = '1' then
                e_c5 <= (others => '0');
                e_h5 <= (others => '0');
            else
                e_c5 <= f_umul(e_co, e_fe)(7 downto 3);
                e_h5 <= f_umul(e_ha, e_fe)(7 downto 4);
            end if;
            -- t34, t35: the outline's own light
            e_hp <= f_umul(e_hg, e_h5);
            e_c6 <= e_c5;
            e_hl <= resize(e_hp(9 downto 4), 7) + resize(e_c6, 7) + resize(e_c6(4 downto 3), 7);
            e_c7 <= e_c6;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Beams, once for each projector
    ---------------------------------------------------------------------------
    p_fan : process(clk)
        variable v_l : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            e_clr <= c_run and c_pre;
            -- from above the beams start lit; from below dark, but as the camera fades (K6 under a half) the bare fan comes up
            if s_sw(1) = '1' then
                e_base <= (others => '1');
            elsif s_k6(8 downto 7) = "00" then
                e_base <= not s_k6(6 downto 2);
            else
                e_base <= (others => '0');
            end if;
            -- far enough apart for a profile, or how much closer
            v_l  := e_sb(16 downto 11) - 5;
            e_pw <= '1';
            e_pl <= v_l(2 downto 0);
            if e_sb(16 downto 11) < 5 then
                e_pw <= '0';
            elsif v_l(5 downto 3) /= "000" then
                e_pl <= "111";
            end if;
            -- what a beam loses on this line (from below: in 1/8 steps, dithered from line to line)
            if s_sw(1) = '1' then
                e_amt <= e_fad;
            else
                e_amt <= resize(shift_right(resize(e_fad, 12) + unsigned'(s_ln(0) & s_ln(1) & s_ln(2)), 3), 11);
            end if;
            -- colour from the clock, and a 2 x 2 (x 4) dither for the 32 steps
            e_h0 <= e_t(18 downto 12) + to_unsigned(77, 7) + unsigned'((s_x(0) xor s_ln(0)) & (s_x(1) xor s_ln(0)));
        end if;
    end process;

    g_fan : for k in 0 to 1 generate
        signal r_f   : t_fan := (others => (others => '0'));                   -- light of each beam
        signal r_p   : t_r16 := C_PROF;
        signal s_fq  : std_logic_vector(11 downto 0) := (others => '0');
        signal s_pq  : std_logic_vector(15 downto 0) := (others => '0');
        signal s_pa  : unsigned(7 downto 0);
        signal b     : signed(27 downto 0);
        signal l     : std_logic_vector(3 downto 0) := (others => '0');        -- l(n): the pixel at t(31 + n) is the last of its beam
        signal i     : std_logic_vector(34 downto 31) := (others => '0');      -- inside the fan
        signal pu    : unsigned(5 downto 0) := (others => '0');
        signal lv    : std_logic_vector(1 downto 0) := "00";
        signal f, f2 : unsigned(11 downto 0) := (others => '0');
        signal p     : unsigned(4 downto 0) := (others => '0');
        signal o     : unsigned(5 downto 0) := (others => '0');
        signal m, m2 : unsigned(4 downto 0) := (others => '0');                -- strongest outline met on this line
        signal s     : unsigned(12 downto 0) := (others => '0');
        signal wd    : std_logic_vector(11 downto 0) := (others => '0');
        signal wa    : unsigned(8 downto 0) := (others => '0');
        signal we    : std_logic := '0';
        signal fs    : unsigned(5 downto 0) := (others => '0');
        signal ps    : unsigned(4 downto 0) := (others => '0');
        attribute no_rw_check of r_f : signal is true;
    begin
        b    <= e_bc(k);
        s_pa <= '0' & unsigned(b(15 downto 9)) when e_pw = '0' else '1' & unsigned(b(15 downto 12)) & e_pl;

        p_mem : process(clk)
        begin
            if rising_edge(clk) then
                if we = '1' then
                    r_f(to_integer(wa)) <= wd;
                end if;
                s_fq <= r_f(to_integer(unsigned(b(24 downto 16))));
            end if;
        end process;

        p_rom : process(clk)
        begin
            if rising_edge(clk) then
                s_pq <= r_p(to_integer(s_pa));
            end if;
        end process;

        p_beam : process(clk)
            variable v_n : signed(27 downto 0);
            variable v_a : unsigned(10 downto 0);
            variable v_f : unsigned(5 downto 0);
            variable v_r : unsigned(6 downto 0);
            variable v_t : std_logic;
            variable v_i : unsigned(10 downto 0);
        begin
            if rising_edge(clk) then
                -- t30: the beam's number and the place in it; t31
                v_n  := b + signed(resize(e_sb, 28));
                l    <= l(2 downto 0) & '0';
                if e_ld = '1' then                         -- the second fan mirrors where the first one ended a line ago
                    if k = 0 then
                        e_bc(k) <= signed(not unsigned'(m_hi(16 downto 0) & m_lo(17 downto 7)));
                    else
                        e_bc(k) <= not e_bc(0);
                    end if;
                elsif s_av(30) = '1' then
                    e_bc(k) <= v_n;
                    l(0)    <= v_n(16) xor b(16);
                end if;
                if e_ldu = '1' then
                    if k = 0 then
                        e_u(k) <= not unsigned'(m_hi(6 downto 0) & m_lo(17 downto 7));
                    else
                        e_u(k) <= not e_u(0);
                    end if;
                elsif s_av(30) = '1' then
                    e_u(k) <= e_u(k) + e_su;
                end if;
                i   <= i(33 downto 31) & '0';
                v_i := unsigned(b(26 downto 16) xor (10 downto 0 => b(27)));
                if v_i(10 downto 8) = "000" and v_i(7 downto 0) < e_nh and (k = 0 or (s_sw(2) = '1' and e_ln0 = '0')) then
                    i(31) <= '1';
                end if;
                pu <= e_yp + unsigned'(b(16) & b(17) & b(18) & b(19) & b(20) & b(21));
                -- t32
                f <= unsigned(s_fq);
                p <= unsigned(s_pq(10 downto 6));
                o <= unsigned(s_pq(5 downto 0));
                if s_sw(3) = '0' or pu(5 downto 4) = "11" then
                    lv <= "00";
                else
                    lv <= '1' & not pu(5);
                end if;
                -- t33: the light as shown, and the strongest outline so far
                if s_sw(0) = '1' then v_f := e_rf; else v_f := f(11 downto 6); end if;
                case lv is
                    when "10"   => fs <= shift_right(v_f, 1);
                    when "11"   => fs <= shift_right(v_f, 2);
                    when others => fs <= v_f;
                end case;
                v_r := ('0' & e_rl) - ('0' & o);
                if s_sw(0) = '0' then
                    ps <= p;
                elsif v_r(6) = '1' then
                    ps <= (others => '0');
                elsif v_r(5 downto 4) /= "00" then
                    ps <= (others => '1');
                else
                    ps <= v_r(3 downto 0) & '0';
                end if;
                if l(2) = '1' or s_av(33) = '0' or e_c5 > m then
                    m <= e_c5;
                end if;
                f2 <= f;
                -- t34: its light at the beam's edge, and what is left of the beam for the next line
                if i(33) = '1' then
                    e_x(k) <= f_umul(fs, ps)(10 downto 4);
                else
                    e_x(k) <= (others => '0');
                end if;
                v_a := e_amt;
                if s_sw(1) = '1' then
                    case m(4 downto 3) is
                        when "11"   => null;
                        when "10"   => v_a := shift_right(e_amt, 1);
                        when "01"   => v_a := shift_right(e_amt, 2);
                        when others => v_a := (others => '0');
                    end case;
                end if;
                s <= resize(f2, 13) - resize(v_a, 13);
                if s_sw(1) = '1' then m2 <= (others => '0'); else m2 <= m; end if;
                -- t35: from below a beam takes the light of the outline where that is stronger
                v_t := '0';
                if s(12) = '1' or s(11 downto 7) < m2 then
                    v_t := '1';
                end if;
                if e_clr = '1' then
                    wd <= std_logic_vector(e_base) & (6 downto 0 => s_sw(1));
                    wa <= s_x(8 downto 0);
                    we <= '1';
                else
                    if v_t = '1' then
                        wd <= std_logic_vector(m2) & "0000000";
                    else
                        wd <= std_logic_vector(s(11 downto 0));
                    end if;
                    wa <= unsigned(b(24 downto 16)) - f_cnt(l);
                    we <= i(34) and (l(3) or (s_av(34) and not s_av(33)));
                end if;
            end if;
        end process;
    end generate;

    ---------------------------------------------------------------------------
    -- Light and colour
    ---------------------------------------------------------------------------
    p_rcol : process(clk)
        variable v_h : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            v_h  := e_hue + e_h0;
            e_cq <= r_col(to_integer(e_set & v_h(6 downto 2)));
        end if;
    end process;

    e_tc <= (others => '1') when e_tt(7 downto 6) /= "00" else e_tt(5 downto 0);

    p_col : process(clk)
        variable v_t : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            -- the picture's own colour goes round with the syncs and comes back beside the outlines
            e_cu <= s_u(9 downto 4);
            e_cv <= s_v(9 downto 4);
            e_hz <= f_umul(e_sm, e_bg)(10 downto 5);
            -- t35: the brighter of the two beams
            if e_x(1) > e_x(0) then
                e_b   <= e_x(1);
                e_hue <= e_u(1)(17 downto 11);
            else
                e_b   <= e_x(0);
                e_hue <= e_u(0)(17 downto 11);
            end if;
            -- t36: through the smoke
            e_k  <= f_umul(e_b, e_hz)(12 downto 6);
            -- t37: with the outlines, 64 = full light
            e_tt <= resize(e_k, 8) + resize(e_hl, 8);
            e_w  <= e_c7;
            e_cy <= unsigned(e_cq(15 downto 10));
            if e_set = 1 then
                e_cb <= signed(s_rs_q(14 downto 9));
                e_cr <= signed(s_rs_q(8 downto 3));
            else
                e_cb <= signed(e_cq(9 downto 5) & '0');
                e_cr <= signed(e_cq(4 downto 0) & '0');
            end if;
            -- t38
            e_py <= f_umul(e_tt, e_cy);
            e_pu <= f_mul(e_cb, e_tc);
            e_pv <= f_mul(e_cr, e_tc);
            v_t  := resize(e_tt, 9) - 48;
            if v_t(8) = '1' then
                e_ex <= (others => '0');
            elsif v_t(7 downto 6) /= "00" then
                e_ex <= (others => '1');
            else
                e_ex <= v_t(5 downto 0);
            end if;
            e_wv  <= e_w;
            -- t39: white where the light is strongest
            e_sy  <= resize(e_py(13 downto 2), 13) + resize(e_wv & "0000", 13) + resize(e_ex & "000", 13);
            e_su1 <= e_pu(11 downto 2);
            e_sv1 <= e_pv(11 downto 2);
            -- t40
            if e_sy(12 downto 10) /= "000" then
                s_ey <= (others => '1');
            else
                s_ey <= e_sy(9 downto 0);
            end if;
            s_eu <= e_su1;
            s_ev <= e_sv1;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: luma x 11/16 of the range (white 767), black / neutral outside the line, [1 2 1] / 4, gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_y  : unsigned(13 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_c  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- C_E + 1
            if s_av(C_E) = '1' then                                           -- (outside the line the last pixel stays)
                v_y   := resize(s_ey, 14) + resize(s_ey & '0', 14) + resize(s_ey & "000", 14);
                s_oy0 <= v_y(13 downto 4);
                s_ou0 <= s_eu;
                s_ov0 <= s_ev;
            end if;
            -- C_E + 3
            s_oy1 <= s_oy0;
            v_s   := resize(s_oy0, 12) + resize(s_oy1 & '0', 12) + resize(s_oy2, 12) + 2;
            s_oyf <= v_s(11 downto 2);
            s_ou1 <= s_ou0;
            v_c   := resize(s_ou0, 12) + resize(s_ou1 & '0', 12) + resize(s_ou2, 12) + 2;
            s_ouf <= v_c(11 downto 2);
            s_ov1 <= s_ov0;
            v_c   := resize(s_ov0, 12) + resize(s_ov1 & '0', 12) + resize(s_ov2, 12) + 2;
            s_ovf <= v_c(11 downto 2);
            if s_av(C_E + 2) = '0' then                                       -- the first pixel is its own neighbour on the left, as the last is on the right
                s_oy2 <= s_oy0;
                s_ou2 <= s_ou0;
                s_ov2 <= s_ov0;
            else
                s_oy2 <= s_oy1;
                s_ou2 <= s_ou1;
                s_ov2 <= s_ov1;
            end if;

            -- C_E + 4 (inside the program U is Cb and V is Cr; the hardware has them the other way round)
            if s_av(C_LAT - 1) = '1' then
                s_out.y <= std_logic_vector(s_oyf + 64);
                s_out.u <= (not s_ovf(9)) & std_logic_vector(s_ovf(8 downto 0));
                s_out.v <= (not s_ouf(9)) & std_logic_vector(s_ouf(8 downto 0));
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(C_LAT - 1);
            s_out.field_n <= s_rs_q(2);
            s_out.vsync_n <= s_rs_q(1);
            s_out.hsync_n <= s_rs_q(0);
        end if;
    end process;

    data_out <= s_out;

end architecture;
