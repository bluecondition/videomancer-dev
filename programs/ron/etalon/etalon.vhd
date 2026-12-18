-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Etalon
-- Author:              czartroniks
--
-- The picture is a sheet of glass of uneven thickness and the screen is the
-- light trapped inside it. One stored line holds that light as a strength
-- and a phase for every pixel. Each scan line the light takes one more trip
-- through the glass: its phase turns by the picture's brightness, it spreads
-- a little sideways, and a lamp tops it up. Where the trips stay in step the
-- light builds; elsewhere it beats itself into fringes whose spacing follows
-- the brightness. No frame memory.
--
-- Engine (cN = N clocks after the generated avid, which is 4 after data_in):
--   level    luma boxed over 16 pixels (8 below 1080 lines), 0 .. 876 above
--            black (Glass Dark: below white)                       c2 .. c15
--   angle    ((level - Tune) x thickness) >> 7, 12 bits a turn     c16 .. c18
--   line     r_w: R & I per pixel, 16-bit signed, unit strength 4096
--   turn     quadrant, seven shift-and-add steps, gain taken out   c19 .. c29
--   spread   one symmetric step at reach 1, 2 or 4:
--              I += lap(R) >> a ; R -= lap(I) >> (a - 1) ; I += lap(R) >> a
--            a neighbour past the line's end counts as the pixel   c30 .. c50
--   soften   R += lap(R) >> 5 ; I += lap(I) >> 5  (reach 1)        c51 .. c54
--   lamp     R += ((lamp - R) x gm) >> gs, gm 4 .. 7, gs 3 .. 10   c55 .. c59
--   store    held at 16 bits; a field's first line is the lamp     c60
--   display  strength -> octave and five bits -> ROM (luma, chroma scale);
--            the two halves over the strength -> the two chroma    c61 .. c71
--   output   [1 2 1] on Y, [1 2 2 2 2 2 2 2 1] on U and V          c72 .. c80
-- Every shift right rounds to nearest unless it says floor.
--
-- Latency: 84 clocks in every mode. processing_delay_clks = 84.
--
-- Register map:
--   registers_in(0)    K1 Tune      the brightness whose light stays in step
--   registers_in(1)    K2 Finesse   how long light stays in the glass: soft .. sharp
--   registers_in(2)    K3 Spread    how far the light walks sideways each line
--   registers_in(3)    K4 Drift     the lamp's phase turns: the colours cycle
--   registers_in(4)    K5 Hue       the lamp's phase
--   registers_in(5)    K6 Camera    camera strength (scales Thickness)
--   registers_in(6)(0) S7  Colour   Colour / White
--   registers_in(6)(1) S8  Lamp     Even / Slits
--   registers_in(6)(2) S9  Glass    Bright / Dark (which end of the picture is thick)
--   registers_in(6)(3) S10 Sweep    Off / On (Tune swings slowly to and fro)
--   registers_in(6)(4) S11 Source   Video / Osc
--   registers_in(7)    P12 Thickness  broad washes .. fine fringes packed on every edge
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture etalon of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 84;

    constant C_N_S : natural := 80;    -- sync ring: t1 -> t82
    constant C_N_D : natural := 3;     -- the stored light on its way to the display: c60 -> c64
    constant C_W   : natural := 17;    -- width of a half inside the chain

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

    -- a + (t + b), or a - (t + b) when sub = '1', in one carry chain. t is a value already shifted right
    -- and b the bit just below the cut, so t + b is the shift rounded to nearest.
    function f_adr(a : signed; t : signed; b : std_logic; sub : std_logic) return signed is
        constant n : natural := a'length;
        variable a1, x, s : signed(n downto 0);
    begin
        x  := resize(t, n) & b;
        if sub = '1' then
            x := not x;
        end if;
        a1 := a & '1';
        s  := a1 + x;
        return s(n downto 1);
    end function;

    -- down to 16 bits, held at the rails
    function f_sat16(w : signed) return signed is
        constant n : natural := w'length;
        variable v  : signed(n - 1 downto 0);
        variable hi : signed(n - 16 downto 0);
    begin
        v  := w;
        hi := v(n - 1 downto 15);
        if v(n - 1) = '0' and hi /= 0 then
            return to_signed(32767, 16);
        elsif v(n - 1) = '1' and hi /= -1 then
            return to_signed(-32768, 16);
        end if;
        return v(15 downto 0);
    end function;

    type t_atan is array (1 to 7) of integer;
    constant C_ATAN : t_atan := (302, 160, 81, 41, 20, 10, 5);

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_wave is array (0 to 2047) of std_logic_vector(31 downto 0);
    type t_r16  is array (0 to 255) of std_logic_vector(15 downto 0);
    type t_r32  is array (0 to 255) of std_logic_vector(31 downto 0);

    signal r_w  : t_wave := (others => (others => '0'));   -- the light: R & I
    signal r_rs : t_r16  := (others => (others => '0'));   -- syncs alignment
    signal r_dd : t_r32  := (others => (others => '0'));   -- the stored light, three clocks on

    signal s_wq   : std_logic_vector(31 downto 0) := (others => '0');
    signal s_ddq  : std_logic_vector(31 downto 0) := (others => '0');
    signal s_rs_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_romq : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_w  : signal is true;
    attribute no_rw_check of r_rs : signal is true;
    attribute no_rw_check of r_dd : signal is true;

    -- display ROM: address = (octave - 6) & five bits below the leading one;
    -- word = (64 + luma) / 2 (9 bits) & chroma scale (7 bits). Generated by .etalon_work/gen.py.
    -- ROM BEGIN
    constant C_ROM : t_r16 := (
        x"2380", x"2481", x"2582", x"2682", x"2783", x"2803", x"2904", x"2A04",
        x"2A85", x"2B85", x"2C85", x"2D05", x"2E06", x"2E86", x"2F06", x"3006",
        x"3087", x"3187", x"3207", x"3287", x"3307", x"3407", x"3488", x"3508",
        x"3588", x"3608", x"3708", x"3788", x"3808", x"3888", x"3908", x"3988",
        x"3A11", x"3B11", x"3C11", x"3D11", x"3E12", x"3F12", x"4012", x"4092",
        x"4192", x"4292", x"4312", x"4412", x"4492", x"4592", x"4612", x"4692",
        x"4792", x"4812", x"4892", x"4992", x"4A12", x"4A91", x"4B11", x"4C11",
        x"4C91", x"4D11", x"4D91", x"4E11", x"4E91", x"4F11", x"4F91", x"5011",
        x"5121", x"5221", x"5321", x"5421", x"5520", x"55A0", x"56A0", x"579F",
        x"581F", x"591F", x"5A1E", x"5A9E", x"5B9E", x"5C1E", x"5D1D", x"5D9D",
        x"5E1D", x"5F1D", x"5F9C", x"601C", x"609C", x"619C", x"621B", x"629B",
        x"631B", x"639B", x"649A", x"651A", x"659A", x"661A", x"669A", x"6719",
        x"6832", x"68B1", x"69B0", x"6AB0", x"6BAF", x"6CAE", x"6DAE", x"6E2D",
        x"6F2C", x"702C", x"70AB", x"71AB", x"722A", x"7329", x"73A9", x"7428",
        x"7528", x"75A7", x"7627", x"7726", x"77A6", x"7826", x"78A5", x"79A5",
        x"7A24", x"7AA4", x"7B24", x"7BA3", x"7C23", x"7CA2", x"7D22", x"7DA2",
        x"7EC3", x"7FC1", x"80C0", x"81BF", x"82BE", x"833D", x"843C", x"853B",
        x"85BA", x"86B9", x"87B8", x"8837", x"8936", x"89B5", x"8AB4", x"8B34",
        x"8BB3", x"8CB2", x"8D32", x"8DB1", x"8EB0", x"8F30", x"8FAF", x"902E",
        x"90AE", x"912D", x"922D", x"92AC", x"932C", x"93AB", x"942B", x"94AA",
        x"95D3", x"96D1", x"9750", x"984E", x"994C", x"9A4B", x"9B4A", x"9BC8",
        x"9CC7", x"9DC6", x"9E44", x"9F43", x"9FC2", x"A0C1", x"A140", x"A1BF",
        x"A2BE", x"A33D", x"A3BC", x"A4BB", x"A53B", x"A5BA", x"A639", x"A738",
        x"A7B7", x"A837", x"A8B6", x"A935", x"A9B5", x"AA34", x"AAB3", x"ABB3",
        x"AC63", x"AD60", x"AE5D", x"AF5B", x"B058", x"B0D6", x"B1D4", x"B2D2",
        x"B3D0", x"B44E", x"B54C", x"B5CA", x"B6C8", x"B747", x"B845", x"B8C4",
        x"B943", x"BA41", x"BAC0", x"BB3F", x"BC3D", x"BCBC", x"BD3B", x"BDBA",
        x"BE39", x"BF38", x"BFB7", x"C036", x"C035", x"C034", x"C034", x"C033",
        x"C063", x"C060", x"C05D", x"C05B", x"C058", x"C056", x"C054", x"C052",
        x"C050", x"C04E", x"C04C", x"C04A", x"C048", x"C047", x"C045", x"C044",
        x"C043", x"C041", x"C040", x"C03F", x"C03D", x"C03C", x"C03B", x"C03A",
        x"C039", x"C038", x"C037", x"C036", x"C035", x"C034", x"C034", x"C033");
    -- ROM END

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid     : std_logic_vector(3 downto 0) := (others => '0');
    signal s_tc      : unsigned(2 downto 0) := (others => '0');   -- 1080p 1080i 720p 576p 576i 480p 480i
    signal s_slow    : std_logic := '0';
    signal s_b16     : std_logic := '1';
    signal s_wm1     : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_vstep_x : unsigned(2 downto 0) := (others => '0');
    signal s_vstep_y : unsigned(11 downto 0) := (others => '0');
    signal s_klo     : unsigned(8 downto 0) := to_unsigned(24, 9);
    signal s_kspan   : unsigned(8 downto 0) := to_unsigned(296, 9);
    signal s_cfo     : unsigned(5 downto 0) := to_unsigned(23, 6);
    signal s_soff    : unsigned(1 downto 0) := "10";
    signal s_pm1     : unsigned(4 downto 0) := to_unsigned(31, 5);
    signal s_swid    : unsigned(4 downto 0) := to_unsigned(4, 5);

    ---------------------------------------------------------------------------
    -- Generated avid (parity-locked start, fixed-width end): aurora / cubist
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Input side
    ---------------------------------------------------------------------------
    type t_y is array (natural range <>) of unsigned(9 downto 0);
    signal s_yq   : t_y(1 to 5) := (others => (others => '0'));
    signal s_sy1, s_syo : std_logic_vector(2 downto 0) := (others => '0');
    signal s_av   : std_logic_vector(79 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_first : std_logic := '1';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');
    signal s_osc  : unsigned(9 downto 0) := (others => '0');
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_fc   : unsigned(9 downto 0) := (others => '0');

    -- level and angle
    signal s_yb, s_yd : unsigned(9 downto 0) := (others => '0');
    signal s_p1, s_p1a, s_p1b : unsigned(10 downto 0) := (others => '0');
    signal s_p2   : unsigned(11 downto 0) := (others => '0');
    type t_p2d is array (1 to 4) of unsigned(11 downto 0);
    signal s_p2d  : t_p2d := (others => (others => '0'));
    signal s_p3   : unsigned(12 downto 0) := (others => '0');
    type t_p3d is array (1 to 8) of unsigned(12 downto 0);
    signal s_p3d  : t_p3d := (others => (others => '0'));
    signal s_p4   : unsigned(13 downto 0) := (others => '0');
    signal s_lv   : unsigned(9 downto 0) := (others => '0');
    signal s_d    : signed(11 downto 0) := (others => '0');
    signal s_ml   : signed(15 downto 0) := (others => '0');
    signal s_mh   : signed(16 downto 0) := (others => '0');
    signal s_ang  : unsigned(11 downto 0) := (others => '0');

    -- the line
    signal s_ra, s_wa : unsigned(10 downto 0) := (others => '0');
    signal s_wd   : std_logic_vector(31 downto 0) := (others => '0');
    signal s_wr, s_wi : signed(15 downto 0) := (others => '0');

    -- turn
    subtype t_h is signed(C_W - 1 downto 0);
    type t_ha is array (natural range <>) of t_h;
    signal s_cr, s_ci : t_ha(19 to 26) := (others => (others => '0'));
    type t_za is array (19 to 25) of signed(9 downto 0);
    signal s_cz   : t_za := (others => (others => '0'));
    signal s_g1r, s_g1i, s_g2r, s_g2i, s_g3r, s_g3i : t_h := (others => '0');
    signal s_gd1r, s_gd1i : signed(C_W - 1 downto 5) := (others => '0');
    signal s_gd2r, s_gd2i : signed(C_W - 1 downto 10) := (others => '0');

    -- spread
    type t_vl  is array (1 to 8) of t_h;
    type t_vls is array (0 to 2) of t_vl;
    signal s_v    : t_vls := (others => (others => (others => '0')));
    type t_wl  is array (1 to 6) of t_h;
    type t_wls is array (0 to 2) of t_wl;
    signal s_w    : t_wls := (others => (others => (others => '0')));
    type t_d1 is array (natural range <>) of signed(C_W downto 0);
    type t_d2 is array (natural range <>) of signed(C_W + 1 downto 0);
    signal s_dl, s_dr : t_d1(0 to 2) := (others => (others => '0'));
    signal s_lap  : t_d2(0 to 2) := (others => (others => '0'));
    signal s_wo   : t_ha(0 to 2) := (others => (others => '0'));

    -- soften
    type t_ql  is array (1 to 3) of t_h;
    type t_qls is array (0 to 1) of t_ql;
    signal s_q    : t_qls := (others => (others => (others => '0')));
    signal s_sdl, s_sdr : t_d1(0 to 1) := (others => (others => '0'));
    signal s_slap : t_d2(0 to 1) := (others => (others => '0'));
    signal s_so   : t_ha(0 to 1) := (others => (others => '0'));

    -- lamp mix
    signal s_sc   : unsigned(4 downto 0) := (others => '0');
    signal s_lit  : std_logic := '0';
    signal s_litd : std_logic_vector(59 downto 54) := (others => '0');
    signal s_sra, s_sia : signed(14 downto 0) := (others => '0');
    signal s_er, s_ei, s_edr, s_edi : signed(C_W downto 0) := (others => '0');
    signal s_mr, s_mi : t_ha(55 to 58) := (others => (others => '0'));
    signal s_tr, s_ti, s_pr, s_pi : signed(20 downto 0) := (others => '0');
    signal s_q1r, s_q1i, s_nr, s_ni : signed(18 downto 0) := (others => '0');

    -- display
    signal s_ar, s_ai, s_m, s_n, s_md : unsigned(15 downto 0) := (others => '0');
    signal s_dlt  : unsigned(14 downto 0) := (others => '0');
    signal s_amp  : unsigned(16 downto 0) := (others => '0');
    signal s_oc   : unsigned(2 downto 0) := (others => '0');
    signal s_low, s_low66, s_low67, s_oc2 : std_logic := '0';
    signal s_ampd : unsigned(11 downto 1) := (others => '0');
    signal s_dr65, s_di65 : signed(15 downto 0) := (others => '0');
    signal s_adr  : unsigned(7 downto 0) := (others => '0');
    signal s_xar, s_xai : signed(14 downto 0) := (others => '0');
    signal s_nr67, s_ni67, s_nr68, s_ni68 : signed(6 downto 0) := (others => '0');
    signal s_ry, s_y69, s_y70 : unsigned(8 downto 0) := (others => '0');
    signal s_rsc  : unsigned(6 downto 0) := (others => '0');
    signal s_par, s_pai : signed(10 downto 0) := (others => '0');
    signal s_pbr, s_pbi : signed(9 downto 0) := (others => '0');
    signal s_c70r, s_c70i : signed(9 downto 0) := (others => '0');
    signal s_yy   : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_uu, s_vv : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- output filters
    signal s_w1, s_w2 : unsigned(9 downto 0) := to_unsigned(64, 10);
    type t_fyd is array (73 to 79) of unsigned(9 downto 0);
    signal s_fy   : t_fyd := (others => to_unsigned(64, 10));
    signal s_ud, s_vd : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_ua2, s_ua2a, s_ua2b, s_va2, s_va2a, s_va2b : unsigned(10 downto 0) := to_unsigned(1024, 11);
    signal s_ua4, s_va4 : unsigned(11 downto 0) := to_unsigned(2048, 12);
    type t_a4d is array (1 to 4) of unsigned(11 downto 0);
    signal s_ua4d, s_va4d : t_a4d := (others => to_unsigned(2048, 12));
    signal s_ua8, s_ua8d, s_va8, s_va8d : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal s_fu, s_fv : unsigned(9 downto 0) := to_unsigned(512, 10);

    ---------------------------------------------------------------------------
    -- Controls, once a field
    ---------------------------------------------------------------------------
    signal s_sq   : std_logic_vector(20 downto 1) := (others => '0');
    signal s_h1, s_h2, s_h3, s_h6, s_h12 : unsigned(9 downto 0) := (others => '0');
    signal s_k4, s_k5 : unsigned(9 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_g    : unsigned(8 downto 0) := (others => '0');
    signal s_pa, s_pb : signed(13 downto 0) := (others => '0');
    signal s_t0   : unsigned(9 downto 0) := (others => '0');
    signal s_tri  : unsigned(8 downto 0) := (others => '0');
    signal s_z20  : unsigned(14 downto 0) := (others => '0');
    signal s_z5   : unsigned(12 downto 0) := (others => '0');
    signal s_kq0  : unsigned(8 downto 0) := (others => '0');
    signal s_swp  : signed(7 downto 0) := (others => '0');
    signal s_f    : unsigned(4 downto 0) := (others => '0');
    signal s_scd  : unsigned(2 downto 0) := (others => '0');
    signal s_qa   : signed(13 downto 0) := (others => '0');
    signal s_qb   : signed(14 downto 0) := (others => '0');
    signal s_tune : signed(10 downto 0) := (others => '0');
    signal s_b    : std_logic_vector(1 downto 0) := "00";
    signal s_c3   : unsigned(2 downto 0) := (others => '0');
    signal s_rch, s_str : std_logic_vector(1 downto 0) := "00";
    signal s_hue  : unsigned(11 downto 0) := (others => '0');
    signal s_dph  : unsigned(15 downto 0) := (others => '0');
    signal s_kq   : unsigned(8 downto 0) := (others => '0');
    signal s_cal  : std_logic := '0';
    signal s_lr, s_li : signed(14 downto 0) := to_signed(0, 15);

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
                when 4          => s_tc <= "101";   -- 480p
                when 0          => s_tc <= "110";   -- 480i
                when 12         => s_tc <= "011";   -- 576p
                when 8          => s_tc <= "100";   -- 576i
                when 5 | 6 | 14 => s_tc <= "010";   -- 720p
                when 1 | 2 | 10 => s_tc <= "001";   -- 1080i
                when others     => s_tc <= "000";   -- 1080p
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 1 | 2 | 4 | 5 | 6 | 8 | 10 | 12 | 14 => s_slow <= '0';   -- 60 / 50 fields
                when others                                   => s_slow <= '1';   -- 30, 25, 24
            end case;
            -- per class: thickness range (low, span), Finesse offset + 23, Spread offset, slit pitch - 1 and
            -- width, the level's box, line width - 1, the Osc source's steps
            case s_tc is
                when "000" =>   -- 1080p
                    s_klo <= to_unsigned(24, 9);  s_kspan <= to_unsigned(296, 9); s_cfo <= to_unsigned(23, 6);
                    s_soff <= "10"; s_pm1 <= to_unsigned(31, 5); s_swid <= to_unsigned(4, 5); s_b16 <= '1';
                    s_wm1 <= to_unsigned(1919, 11); s_vstep_x <= "010"; s_vstep_y <= to_unsigned(256, 12);
                when "001" =>   -- 1080i
                    s_klo <= to_unsigned(48, 9);  s_kspan <= to_unsigned(463, 9); s_cfo <= to_unsigned(27, 6);
                    s_soff <= "11"; s_pm1 <= to_unsigned(31, 5); s_swid <= to_unsigned(4, 5); s_b16 <= '1';
                    s_wm1 <= to_unsigned(1919, 11); s_vstep_x <= "010"; s_vstep_y <= to_unsigned(512, 12);
                when "010" =>   -- 720p
                    s_klo <= to_unsigned(36, 9);  s_kspan <= to_unsigned(444, 9); s_cfo <= to_unsigned(25, 6);
                    s_soff <= "01"; s_pm1 <= to_unsigned(20, 5); s_swid <= to_unsigned(3, 5); s_b16 <= '0';
                    s_wm1 <= to_unsigned(1279, 11); s_vstep_x <= "011"; s_vstep_y <= to_unsigned(384, 12);
                when "011" =>   -- 576p
                    s_klo <= to_unsigned(45, 9);  s_kspan <= to_unsigned(466, 9); s_cfo <= to_unsigned(27, 6);
                    s_soff <= "00"; s_pm1 <= to_unsigned(11, 5); s_swid <= to_unsigned(2, 5); s_b16 <= '0';
                    s_wm1 <= to_unsigned(719, 11); s_vstep_x <= "100"; s_vstep_y <= to_unsigned(480, 12);
                when "100" =>   -- 576i
                    s_klo <= to_unsigned(90, 9);  s_kspan <= to_unsigned(421, 9); s_cfo <= to_unsigned(31, 6);
                    s_soff <= "01"; s_pm1 <= to_unsigned(11, 5); s_swid <= to_unsigned(2, 5); s_b16 <= '0';
                    s_wm1 <= to_unsigned(719, 11); s_vstep_x <= "100"; s_vstep_y <= to_unsigned(960, 12);
                when "101" =>   -- 480p
                    s_klo <= to_unsigned(54, 9);  s_kspan <= to_unsigned(457, 9); s_cfo <= to_unsigned(28, 6);
                    s_soff <= "00"; s_pm1 <= to_unsigned(11, 5); s_swid <= to_unsigned(2, 5); s_b16 <= '0';
                    s_wm1 <= to_unsigned(719, 11); s_vstep_x <= "100"; s_vstep_y <= to_unsigned(576, 12);
                when others =>  -- 480i
                    s_klo <= to_unsigned(108, 9); s_kspan <= to_unsigned(403, 9); s_cfo <= to_unsigned(32, 6);
                    s_soff <= "01"; s_pm1 <= to_unsigned(11, 5); s_swid <= to_unsigned(2, 5); s_b16 <= '0';
                    s_wm1 <= to_unsigned(719, 11); s_vstep_x <= "100"; s_vstep_y <= to_unsigned(1138, 12);
            end case;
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
    -- Input side: latch, vertical blanking, Osc source, sync ring
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_xp, v_yi, v_u1, v_u2 : unsigned(11 downto 0);
        variable v_t1 : unsigned(7 downto 0);
        variable v_t2 : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            -- t1 .. t5: the luma (g_avid is t4 = c0, so s_yq(5) is c1)
            s_yq(1) <= unsigned(data_in.y);
            for i in 2 to 5 loop
                s_yq(i) <= s_yq(i - 1);
            end loop;
            s_sy1 <= data_in.field_n & data_in.vsync_n & data_in.hsync_n;

            s_av(1) <= g_avid;
            for i in 2 to 79 loop
                s_av(i) <= s_av(i - 1);
            end loop;

            -- vertical blanking = no active video for 1024 clocks
            s_fld <= '0';
            if g_avid = '1' then
                s_nav <= (others => '0');
            elsif s_nav(10) = '0' then
                s_nav <= s_nav + 1;
                if s_nav = 1023 then
                    s_fld <= '1';
                end if;
            end if;

            -- a field's first line (held until that line has been stored)
            if s_fld = '1' then
                s_first <= '1';
            elsif s_av(60) = '1' and s_av(59) = '0' then
                s_first <= '0';
            end if;

            -- virtual coordinates (1080-line units) for the Osc source
            if g_avid = '0' then
                s_vx <= (others => '0');
            else
                s_vx <= s_vx + resize(s_vstep_x, 13);
            end if;
            if s_nav(10) = '1' then
                s_vy <= (others => '0');
            elsif s_av(1) = '1' and g_avid = '0' then
                s_vy <= s_vy + resize(s_vstep_y, 19);
            end if;
            v_yi := resize(s_vy(18 downto 8), 12);
            s_o1 <= v_yi + resize(s_fc, 12);
            s_o2 <= v_yi - resize(s_fc & '0', 12);

            -- c1: Osc = two sets of slow diagonal bands
            v_xp := s_vx(12 downto 1);
            v_u1 := v_xp + s_o1;
            v_u2 := v_xp - s_o2;
            if v_u1(8) = '1' then v_t1 := not v_u1(7 downto 0); else v_t1 := v_u1(7 downto 0); end if;
            if v_u2(7) = '1' then v_t2 := not v_u2(6 downto 0); else v_t2 := v_u2(6 downto 0); end if;
            s_osc <= to_unsigned(64, 10) + resize(v_t1 & '0', 10) + resize(v_t2 & '0', 10);

            -- c2: the source; black outside the line
            if s_av(1) = '0' then
                s_yb <= to_unsigned(64, 10);
            elsif s_sw(4) = '1' then
                s_yb <= s_osc;
            else
                s_yb <= s_yq(5);
            end if;

            s_wp <= s_wp + 1;
        end if;
    end process;

    p_rrs : process(clk)
    begin
        if rising_edge(clk) then
            r_rs(to_integer(s_wp)) <= "0000000000000" & s_sy1;
            s_rs_q <= r_rs(to_integer(s_wp - C_N_S));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Level and angle
    ---------------------------------------------------------------------------
    p_lvl : process(clk)
        variable v_p10 : unsigned(9 downto 0);
        variable v_d   : signed(11 downto 0);
        variable v_sum : signed(18 downto 0);
    begin
        if rising_edge(clk) then
            -- c3 .. c14: box of 16 (two, four, eight, sixteen); below 1080 lines the middle eight, doubled
            s_yd  <= s_yb;
            s_p1  <= resize(s_yb, 11) + resize(s_yd, 11);
            s_p1a <= s_p1;
            s_p1b <= s_p1a;
            s_p2  <= resize(s_p1, 12) + resize(s_p1b, 12);
            s_p2d(1) <= s_p2;
            for i in 2 to 4 loop
                s_p2d(i) <= s_p2d(i - 1);
            end loop;
            s_p3  <= resize(s_p2, 13) + resize(s_p2d(4), 13);
            s_p3d(1) <= s_p3;
            for i in 2 to 8 loop
                s_p3d(i) <= s_p3d(i - 1);
            end loop;
            if s_b16 = '1' then
                s_p4 <= resize(s_p3, 14) + resize(s_p3d(8), 14);
            else
                s_p4 <= s_p3d(4) & '0';
            end if;

            -- c15: above black, or below white, 0 .. 876
            v_p10 := s_p4(13 downto 4);
            if s_sw(2) = '1' then
                v_d := to_signed(940, 12) - signed(resize(v_p10, 12));
            else
                v_d := signed(resize(v_p10, 12)) - to_signed(64, 12);
            end if;
            if v_d(11) = '1' then
                s_lv <= (others => '0');
            elsif v_d > 876 then
                s_lv <= to_unsigned(876, 10);
            else
                s_lv <= unsigned(v_d(9 downto 0));
            end if;

            -- c16: off the tuned level
            s_d <= signed(resize(s_lv, 12)) - resize(s_tune, 12);

            -- c17: x thickness, in halves
            s_ml <= f_mul(s_d, s_kq(3 downto 0));
            s_mh <= f_mul(s_d, s_kq(8 downto 4));

            -- c18: the angle (floor); in vertical blanking the lamp's hue goes through the same rotator
            v_sum := resize(s_ml, 19) + shift_left(resize(s_mh, 19), 4);
            if s_cal = '1' then
                s_ang <= s_hue;
            else
                s_ang <= unsigned(v_sum(18 downto 7));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The line: one write, one read. The read is for the pixel at c16.
    ---------------------------------------------------------------------------
    p_rw : process(clk)
    begin
        if rising_edge(clk) then
            if s_av(60) = '1' then
                r_w(to_integer(s_wa)) <= s_wd;
            end if;
            s_wq <= r_w(to_integer(s_ra));
        end if;
    end process;

    p_rdd : process(clk)
    begin
        if rising_edge(clk) then
            r_dd(to_integer(s_wp)) <= s_wd;
            s_ddq <= r_dd(to_integer(s_wp - C_N_D));
        end if;
    end process;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            s_romq <= C_ROM(to_integer(s_adr));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Turn: quadrant, seven steps, gain out
    ---------------------------------------------------------------------------
    p_turn : process(clk)
        variable v_a3  : unsigned(2 downto 0);
        variable v_z   : unsigned(9 downto 0);
        variable v_x, v_y : t_h;
        variable v_pos : std_logic;
    begin
        if rising_edge(clk) then
            if s_av(16) = '1' then
                s_ra <= s_ra + 1;
            else
                s_ra <= (others => '0');
            end if;

            -- c18: the stored light (the unit lamp in vertical blanking: 4096, or 3 x 4096 for Slits)
            if s_cal = '1' then
                s_wr <= (others => '0');
                s_wr(12) <= '1';
                s_wr(13) <= s_sw(1);
                s_wi <= (others => '0');
            else
                s_wr <= signed(s_wq(31 downto 16));
                s_wi <= signed(s_wq(15 downto 0));
            end if;

            -- c19: quadrant. angle + 1/8 turn: the top two bits pick the swap, the rest is +-1/8 turn
            v_a3 := s_ang(11 downto 9) + 1;
            v_z  := (not v_a3(0)) & s_ang(8 downto 0);
            s_cz(19) <= signed(v_z);
            if v_a3(1) = '0' then
                v_x := resize(s_wr, C_W);
                v_y := resize(s_wi, C_W);
            else
                v_x := resize(s_wi, C_W);
                v_y := resize(s_wr, C_W);
            end if;
            if v_a3(2) = '1' then
                v_x := -v_x;
            end if;
            if (v_a3(2) xor v_a3(1)) = '1' then
                v_y := -v_y;
            end if;
            s_cr(19) <= v_x;
            s_ci(19) <= v_y;

            -- c20 .. c26: R +- I >> i, I -+ R >> i, towards angle zero
            for i in 1 to 7 loop
                v_pos := not s_cz(18 + i)(9);
                s_cr(19 + i) <= f_adr(s_cr(18 + i), shift_right(s_ci(18 + i), i), s_ci(18 + i)(i - 1), not v_pos);
                s_ci(19 + i) <= f_adr(s_ci(18 + i), shift_right(s_cr(18 + i), i), s_cr(18 + i)(i - 1), v_pos);
                if i < 7 then
                    if v_pos = '1' then
                        s_cz(19 + i) <= s_cz(18 + i) - to_signed(C_ATAN(i), 10);
                    else
                        s_cz(19 + i) <= s_cz(18 + i) + to_signed(C_ATAN(i), 10);
                    end if;
                end if;
            end loop;

            -- c27 .. c29: x (1 - 1/8 - 1/64 - 1/2048), one subtraction a stage
            s_g1r  <= f_adr(s_cr(26), shift_right(s_cr(26), 3), s_cr(26)(2), '1');
            s_g1i  <= f_adr(s_ci(26), shift_right(s_ci(26), 3), s_ci(26)(2), '1');
            s_gd1r <= s_cr(26)(C_W - 1 downto 5);
            s_gd1i <= s_ci(26)(C_W - 1 downto 5);
            s_g2r  <= f_adr(s_g1r, s_gd1r(C_W - 1 downto 6), s_gd1r(5), '1');
            s_g2i  <= f_adr(s_g1i, s_gd1i(C_W - 1 downto 6), s_gd1i(5), '1');
            s_gd2r <= s_gd1r(C_W - 1 downto 10);
            s_gd2i <= s_gd1i(C_W - 1 downto 10);
            s_g3r  <= f_adr(s_g2r, s_gd2r(C_W - 1 downto 11), s_gd2r(10), '1');
            s_g3i  <= f_adr(s_g2i, s_gd2i(C_W - 1 downto 11), s_gd2i(10), '1');
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Spread: three half steps (I, R, I), each seven clocks: the pixel sits at
    -- K + 4 while its two neighbours are taken at K + 4 -+ reach; the two
    -- differences (K + 5), their sum (K + 6), the update (K + 7).
    -- Then soften, both halves at once.
    ---------------------------------------------------------------------------
    p_spr : process(clk)
        variable v_vin, v_win, v_ld, v_lg : t_h;
        variable v_avd, v_avg : std_logic;
        variable v_x, v_a1, v_s : signed(C_W downto 0);
    begin
        if rising_edge(clk) then
            for h in 0 to 2 loop
                if h = 0 then
                    v_vin := s_g3r;      v_win := s_g3i;         -- lap of R updates I
                elsif h = 1 then
                    v_vin := s_wo(0);    v_win := s_v(0)(7);     -- lap of I updates R
                else
                    v_vin := s_wo(1);    v_win := s_v(1)(7);     -- lap of R updates I
                end if;
                s_v(h)(1) <= v_vin;
                for j in 2 to 8 loop
                    s_v(h)(j) <= s_v(h)(j - 1);
                end loop;
                s_w(h)(1) <= v_win;
                for j in 2 to 6 loop
                    s_w(h)(j) <= s_w(h)(j - 1);
                end loop;

                case s_rch is
                    when "10" =>
                        v_ld := v_vin;      v_avd := s_av(29 + 7 * h);
                        v_lg := s_v(h)(8);  v_avg := s_av(37 + 7 * h);
                    when "01" =>
                        v_ld := s_v(h)(2);  v_avd := s_av(31 + 7 * h);
                        v_lg := s_v(h)(6);  v_avg := s_av(35 + 7 * h);
                    when others =>
                        v_ld := s_v(h)(3);  v_avd := s_av(32 + 7 * h);
                        v_lg := s_v(h)(5);  v_avg := s_av(34 + 7 * h);
                end case;
                if v_avd = '1' then
                    s_dr(h) <= resize(v_ld, C_W + 1) - resize(s_v(h)(4), C_W + 1);
                else
                    s_dr(h) <= (others => '0');
                end if;
                if v_avg = '1' then
                    s_dl(h) <= resize(v_lg, C_W + 1) - resize(s_v(h)(4), C_W + 1);
                else
                    s_dl(h) <= (others => '0');
                end if;

                if s_str = "00" then
                    s_lap(h) <= (others => '0');
                else
                    s_lap(h) <= resize(s_dl(h), C_W + 2) + resize(s_dr(h), C_W + 2);
                end if;

                -- the middle half step is a full step, the outer two are halves
                if h = 1 then
                    if s_str(1) = '1' then
                        v_x := resize(s_lap(h)(C_W + 1 downto 2), C_W + 1);    -- >> 3
                    else
                        v_x := resize(s_lap(h)(C_W + 1 downto 3), C_W + 1);    -- >> 4
                    end if;
                    v_x := not v_x;
                else
                    if s_str(1) = '1' then
                        v_x := resize(s_lap(h)(C_W + 1 downto 3), C_W + 1);    -- >> 4
                    else
                        v_x := resize(s_lap(h)(C_W + 1 downto 4), C_W + 1);    -- >> 5
                    end if;
                end if;
                v_a1 := s_w(h)(6) & '1';
                v_s  := v_a1 + v_x;
                s_wo(h) <= v_s(C_W downto 1);
            end loop;

            -- soften (K = 50): R is s_v(2)(7), I is s_wo(2)
            for h in 0 to 1 loop
                if h = 0 then
                    v_vin := s_v(2)(7);
                else
                    v_vin := s_wo(2);
                end if;
                s_q(h)(1) <= v_vin;
                s_q(h)(2) <= s_q(h)(1);
                s_q(h)(3) <= s_q(h)(2);
                if s_av(50) = '1' then
                    s_sdr(h) <= resize(v_vin, C_W + 1) - resize(s_q(h)(1), C_W + 1);
                else
                    s_sdr(h) <= (others => '0');
                end if;
                if s_av(52) = '1' then
                    s_sdl(h) <= resize(s_q(h)(2), C_W + 1) - resize(s_q(h)(1), C_W + 1);
                else
                    s_sdl(h) <= (others => '0');
                end if;
                s_slap(h) <= resize(s_sdl(h), C_W + 2) + resize(s_sdr(h), C_W + 2);
                v_x  := resize(s_slap(h)(C_W + 1 downto 4), C_W + 1);          -- >> 5
                v_a1 := s_q(h)(3) & '1';
                v_s  := v_a1 + v_x;
                s_so(h) <= v_s(C_W downto 1);
            end loop;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Lamp mix and store
    ---------------------------------------------------------------------------
    p_mix : process(clk)
        variable v_e  : signed(20 downto 0);
        variable v_q  : signed(18 downto 0);
        variable v_a  : signed(C_W downto 0);
        variable v_s  : signed(19 downto 0);
    begin
        if rising_edge(clk) then
            -- the slits: a counter across the line for the pixel at c52, lit at c53
            if s_av(52) = '1' then
                if s_sc = s_pm1 then
                    s_sc <= (others => '0');
                else
                    s_sc <= s_sc + 1;
                end if;
            else
                s_sc <= (others => '0');
            end if;
            if s_sw(1) = '0' or s_sc < s_swid then
                s_lit <= '1';
            else
                s_lit <= '0';
            end if;
            s_litd <= s_litd(58 downto 54) & s_lit;

            -- c54: the lamp for this pixel
            if s_lit = '1' then
                s_sra <= s_lr;
                s_sia <= s_li;
            else
                s_sra <= (others => '0');
                s_sia <= (others => '0');
            end if;

            -- c55: lamp - light
            s_er <= resize(s_sra, C_W + 1) - resize(s_so(0), C_W + 1);
            s_ei <= resize(s_sia, C_W + 1) - resize(s_so(1), C_W + 1);
            s_mr(55) <= s_so(0);
            s_mi(55) <= s_so(1);
            for i in 56 to 58 loop
                s_mr(i) <= s_mr(i - 1);
                s_mi(i) <= s_mi(i - 1);
            end loop;

            -- c56, c57: x gm = 4 + b
            if s_b(1) = '1' then
                v_e := shift_left(resize(s_er, 21), 1);
            else
                v_e := (others => '0');
            end if;
            s_tr <= shift_left(resize(s_er, 21), 2) + v_e;
            if s_b(1) = '1' then
                v_e := shift_left(resize(s_ei, 21), 1);
            else
                v_e := (others => '0');
            end if;
            s_ti <= shift_left(resize(s_ei, 21), 2) + v_e;
            s_edr <= s_er;
            s_edi <= s_ei;

            if s_b(0) = '1' then
                v_e := resize(s_edr, 21);
            else
                v_e := (others => '0');
            end if;
            s_pr <= s_tr + v_e;
            if s_b(0) = '1' then
                v_e := resize(s_edi, 21);
            else
                v_e := (others => '0');
            end if;
            s_pi <= s_ti + v_e;

            -- c58: >> 2 .. 5 (floor); c59: >> 0 or 4 more, then the last bit rounds into the sum
            case s_c3(1 downto 0) is
                when "00"   => s_q1r <= s_pr(20 downto 2);
                               s_q1i <= s_pi(20 downto 2);
                when "01"   => s_q1r <= resize(s_pr(20 downto 3), 19);
                               s_q1i <= resize(s_pi(20 downto 3), 19);
                when "10"   => s_q1r <= resize(s_pr(20 downto 4), 19);
                               s_q1i <= resize(s_pi(20 downto 4), 19);
                when others => s_q1r <= resize(s_pr(20 downto 5), 19);
                               s_q1i <= resize(s_pi(20 downto 5), 19);
            end case;

            if s_c3(2) = '1' then
                v_q := resize(s_q1r(18 downto 4), 19);
            else
                v_q := s_q1r;
            end if;
            v_a  := s_mr(58) & '1';
            v_s  := resize(v_a, 20) + resize(v_q, 20);
            s_nr <= v_s(19 downto 1);
            if s_c3(2) = '1' then
                v_q := resize(s_q1i(18 downto 4), 19);
            else
                v_q := s_q1i;
            end if;
            v_a  := s_mi(58) & '1';
            v_s  := resize(v_a, 20) + resize(v_q, 20);
            s_ni <= v_s(19 downto 1);

            -- c60: store. A field's first line is the lamp itself.
            if s_first = '1' then
                if s_litd(59) = '1' then
                    s_wd <= std_logic_vector(resize(s_lr, 16)) & std_logic_vector(resize(s_li, 16));
                else
                    s_wd <= (others => '0');
                end if;
            else
                s_wd <= std_logic_vector(f_sat16(s_nr)) & std_logic_vector(f_sat16(s_ni));
            end if;
            if s_av(60) = '1' then
                s_wa <= s_wa + 1;
            else
                s_wa <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Display
    ---------------------------------------------------------------------------
    p_dsp : process(clk)
        variable v_r, v_i : signed(15 downto 0);
        variable v_dd  : signed(16 downto 0);
        variable v_m5  : unsigned(4 downto 0);
        variable v_xa  : signed(14 downto 0);
        variable v_b14 : signed(13 downto 0);
        variable v_c   : signed(14 downto 0);
    begin
        if rising_edge(clk) then
            -- c61: sizes of the two halves
            v_r := signed(s_wd(31 downto 16));
            v_i := signed(s_wd(15 downto 0));
            if v_r(15) = '1' then s_ar <= unsigned(-v_r); else s_ar <= unsigned(v_r); end if;
            if v_i(15) = '1' then s_ai <= unsigned(-v_i); else s_ai <= unsigned(v_i); end if;

            -- c62: larger and smaller
            if s_ar >= s_ai then
                s_m <= s_ar;  s_n <= s_ai;
            else
                s_m <= s_ai;  s_n <= s_ar;
            end if;

            -- c63, c64: strength = larger + max(smaller / 2 - larger / 8, 0)
            v_dd := signed(resize(s_n(15 downto 1), 17)) - signed(resize(s_m(15 downto 3), 17));
            if v_dd(16) = '1' then
                s_dlt <= (others => '0');
            else
                s_dlt <= unsigned(v_dd(14 downto 0));
            end if;
            s_md  <= s_m;
            s_amp <= resize(s_md, 17) + resize(s_dlt, 17);

            -- c65: the octave, 6 .. 12; under and over apart
            s_low <= '0';
            if s_amp(16 downto 13) /= "0000" then s_oc <= "111";
            elsif s_amp(12) = '1' then s_oc <= "110";
            elsif s_amp(11) = '1' then s_oc <= "101";
            elsif s_amp(10) = '1' then s_oc <= "100";
            elsif s_amp(9) = '1'  then s_oc <= "011";
            elsif s_amp(8) = '1'  then s_oc <= "010";
            elsif s_amp(7) = '1'  then s_oc <= "001";
            elsif s_amp(6) = '1'  then s_oc <= "000";
            else
                s_oc  <= "000";
                s_low <= '1';
            end if;
            s_ampd <= s_amp(11 downto 1);
            s_dr65 <= signed(s_ddq(31 downto 16));
            s_di65 <= signed(s_ddq(15 downto 0));

            -- c66: ROM address; the halves >> 1 .. 4
            case s_oc is
                when "000"  => v_m5 := s_ampd(5 downto 1);
                when "001"  => v_m5 := s_ampd(6 downto 2);
                when "010"  => v_m5 := s_ampd(7 downto 3);
                when "011"  => v_m5 := s_ampd(8 downto 4);
                when "100"  => v_m5 := s_ampd(9 downto 5);
                when "101"  => v_m5 := s_ampd(10 downto 6);
                when "110"  => v_m5 := s_ampd(11 downto 7);
                when others => v_m5 := "11111";
            end case;
            if s_low = '1' then
                s_adr <= (others => '0');
            else
                s_adr <= s_oc & v_m5;
            end if;
            s_low66 <= s_low;
            s_oc2   <= s_oc(2);
            case s_oc(1 downto 0) is
                when "00"   => s_xar <= s_dr65(15 downto 1);
                               s_xai <= s_di65(15 downto 1);
                when "01"   => s_xar <= resize(s_dr65(15 downto 2), 15);
                               s_xai <= resize(s_di65(15 downto 2), 15);
                when "10"   => s_xar <= resize(s_dr65(15 downto 3), 15);
                               s_xai <= resize(s_di65(15 downto 3), 15);
                when others => s_xar <= resize(s_dr65(15 downto 4), 15);
                               s_xai <= resize(s_di65(15 downto 4), 15);
            end case;

            -- c67: >> 4 more for the top four octaves, held to seven bits
            if s_oc2 = '1' then
                v_xa := resize(s_xar(14 downto 4), 15);
            else
                v_xa := s_xar;
            end if;
            if v_xa(14 downto 6) = "000000000" or v_xa(14 downto 6) = "111111111" then
                s_nr67 <= v_xa(6 downto 0);
            elsif v_xa(14) = '0' then
                s_nr67 <= to_signed(63, 7);
            else
                s_nr67 <= to_signed(-64, 7);
            end if;
            if s_oc2 = '1' then
                v_xa := resize(s_xai(14 downto 4), 15);
            else
                v_xa := s_xai;
            end if;
            if v_xa(14 downto 6) = "000000000" or v_xa(14 downto 6) = "111111111" then
                s_ni67 <= v_xa(6 downto 0);
            elsif v_xa(14) = '0' then
                s_ni67 <= to_signed(63, 7);
            else
                s_ni67 <= to_signed(-64, 7);
            end if;
            s_low67 <= s_low66;

            -- c68: the ROM word in fabric
            s_ry <= unsigned(s_romq(15 downto 7));
            if s_low67 = '1' then
                s_rsc <= (others => '0');
            else
                s_rsc <= unsigned(s_romq(6 downto 0));
            end if;
            s_nr68 <= s_nr67;
            s_ni68 <= s_ni67;

            -- c69: half x chroma scale, in two parts
            s_par <= f_mul(s_nr68, s_rsc(3 downto 0));
            s_pbr <= f_mul(s_nr68, s_rsc(6 downto 4));
            s_pai <= f_mul(s_ni68, s_rsc(3 downto 0));
            s_pbi <= f_mul(s_ni68, s_rsc(6 downto 4));
            s_y69 <= s_ry;

            -- c70: (product + 4) >> 3; White has none
            v_b14 := s_pbr & "0100";
            v_c   := resize(s_par, 15) + resize(v_b14, 15);
            if s_sw(0) = '1' then
                s_c70r <= (others => '0');
            else
                s_c70r <= v_c(12 downto 3);
            end if;
            v_b14 := s_pbi & "0100";
            v_c   := resize(s_pai, 15) + resize(v_b14, 15);
            if s_sw(0) = '1' then
                s_c70i <= (others => '0');
            else
                s_c70i <= v_c(12 downto 3);
            end if;
            s_y70 <= s_y69;

            -- c71: compose; black / neutral outside the line
            if s_av(70) = '1' then
                s_yy <= s_y70 & '0';
                s_uu <= unsigned((not s_c70r(9)) & s_c70r(8 downto 0));
                s_vv <= unsigned((not s_c70i(9)) & s_c70i(8 downto 0));
            else
                s_yy <= to_unsigned(64, 10);
                s_uu <= to_unsigned(512, 10);
                s_vv <= to_unsigned(512, 10);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: [1 2 1] / 4 on Y (c73, then six clocks to wait for the chroma),
    -- [1 2 2 2 2 2 2 2 1] / 16 on U and V as sums of two, four, eight (c79)
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s : unsigned(11 downto 0);
        variable v_t : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            s_w1 <= s_yy;
            s_w2 <= s_w1;
            v_s  := resize(s_yy, 12) + resize(s_w1 & '0', 12) + resize(s_w2, 12) + 2;
            s_fy(73) <= v_s(11 downto 2);
            for i in 74 to 79 loop
                s_fy(i) <= s_fy(i - 1);
            end loop;

            s_ud   <= s_uu;
            s_ua2  <= resize(s_uu, 11) + resize(s_ud, 11);
            s_ua2a <= s_ua2;
            s_ua2b <= s_ua2a;
            s_ua4  <= resize(s_ua2, 12) + resize(s_ua2b, 12);
            s_ua4d(1) <= s_ua4;
            s_vd   <= s_vv;
            s_va2  <= resize(s_vv, 11) + resize(s_vd, 11);
            s_va2a <= s_va2;
            s_va2b <= s_va2a;
            s_va4  <= resize(s_va2, 12) + resize(s_va2b, 12);
            s_va4d(1) <= s_va4;
            for i in 2 to 4 loop
                s_ua4d(i) <= s_ua4d(i - 1);
                s_va4d(i) <= s_va4d(i - 1);
            end loop;
            s_ua8  <= resize(s_ua4, 13) + resize(s_ua4d(4), 13);
            s_ua8d <= s_ua8;
            s_va8  <= resize(s_va4, 13) + resize(s_va4d(4), 13);
            s_va8d <= s_va8;
            v_t  := resize(s_ua8, 14) + resize(s_ua8d, 14) + 8;
            s_fu <= v_t(13 downto 4);
            v_t  := resize(s_va8, 14) + resize(s_va8d, 14) + 8;
            s_fv <= v_t(13 downto 4);

            -- syncs: ring out t82
            s_syo <= s_rs_q(2 downto 0);

            -- c80 = t84: gate (inside the program U is Cb and V is Cr; the hardware has them the other way round)
            if s_av(79) = '1' then
                s_out.y <= std_logic_vector(s_fy(79));
                s_out.u <= std_logic_vector(s_fv);
                s_out.v <= std_logic_vector(s_fu);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(79);
            s_out.field_n <= s_syo(2);
            s_out.vsync_n <= s_syo(1);
            s_out.hsync_n <= s_syo(0);
        end if;
    end process;

    data_out <= s_out;

    ---------------------------------------------------------------------------
    -- Controls: taken once a field in vertical blanking, one small step a clock
    ---------------------------------------------------------------------------
    p_fld : process(clk)
        variable v_k   : unsigned(9 downto 0);
        variable v_sp  : signed(9 downto 0);
        variable v_p   : signed(17 downto 0);
        variable v_tr  : signed(9 downto 0);
        variable v_f   : unsigned(5 downto 0);
        variable v_z   : unsigned(2 downto 0);
        variable v_c   : unsigned(3 downto 0);
        variable v_kq  : signed(9 downto 0);
        variable v_q   : signed(18 downto 0);
        variable v_st  : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            s_sq <= s_sq(19 downto 1) & s_fld;

            -- step 0: the controls (the knobs that set the fringes hold still against converter noise)
            if s_fld = '1' then
                v_k := unsigned(registers_in(0));
                if f_move(v_k, s_h1) then s_h1 <= v_k; end if;
                v_k := unsigned(registers_in(1));
                if f_move(v_k, s_h2) then s_h2 <= v_k; end if;
                v_k := unsigned(registers_in(2));
                if f_move(v_k, s_h3) then s_h3 <= v_k; end if;
                v_k := unsigned(registers_in(5));
                if f_move(v_k, s_h6) then s_h6 <= v_k; end if;
                v_k := unsigned(registers_in(7));
                if f_move(v_k, s_h12) then s_h12 <= v_k; end if;
                s_k4 <= unsigned(registers_in(3));
                s_k5 <= unsigned(registers_in(4));
                s_sw <= registers_in(6)(4 downto 0);
                if s_slow = '1' then
                    s_fc <= s_fc + 2;
                else
                    s_fc <= s_fc + 1;
                end if;
            end if;

            -- step 1: Camera as a gain 0 .. 256; Thickness x its span, in halves; Tune; the zones
            if s_sq(1) = '1' then
                s_g   <= resize(s_h6(9 downto 2), 9) + resize(s_h6(9 downto 9), 9);
                v_sp  := signed(resize(s_kspan, 10));
                s_pa  <= f_mul(v_sp, s_h12(5 downto 2));
                s_pb  <= f_mul(v_sp, s_h12(9 downto 6));
                s_t0  <= s_h1 - resize(s_h1(9 downto 3), 10);
                if s_fc(9) = '1' then
                    s_tri <= not s_fc(8 downto 0);
                else
                    s_tri <= s_fc(8 downto 0);
                end if;
                s_z20 <= resize(s_h2 & "0000", 15) + resize(s_h2 & "00", 15);    -- Finesse x 20
                s_z5  <= resize(s_h3 & "00", 13) + resize(s_h3, 13);             -- Spread x 5
            end if;

            -- step 2
            if s_sq(2) = '1' then
                v_p   := resize(s_pa, 18) + shift_left(resize(s_pb, 18), 4);
                s_kq0 <= s_klo + unsigned(v_p(16 downto 8));
                if s_sw(3) = '1' then
                    v_tr  := signed(resize(s_tri, 10)) - to_signed(256, 10);
                    s_swp <= v_tr(8 downto 1);
                else
                    s_swp <= (others => '0');
                end if;
                v_f := s_cfo - resize(s_z20(14 downto 10), 6);
                if v_f(5) = '1' then
                    s_f <= (others => '1');
                else
                    s_f <= v_f(4 downto 0);
                end if;
                v_z := s_z5(12 downto 10);
                v_c := resize(v_z, 4) + resize(s_soff, 4);
                if v_z = 0 then
                    s_scd <= "000";
                elsif v_c > 6 then
                    s_scd <= "110";
                else
                    s_scd <= v_c(2 downto 0);
                end if;
            end if;

            -- step 3: thickness x Camera, in halves; the lamp's gain and reach
            if s_sq(3) = '1' then
                v_kq   := signed(resize(s_kq0, 10));
                s_qa   <= f_mul(v_kq, s_g(3 downto 0));
                s_qb   <= f_mul(v_kq, s_g(8 downto 4));
                s_tune <= signed(resize(s_t0, 11)) + resize(s_swp, 11);
                s_b    <= std_logic_vector(s_f(1 downto 0));
                s_c3   <= to_unsigned(7, 3) - s_f(4 downto 2);
                case s_scd is
                    when "000"  => s_str <= "00"; s_rch <= "00";
                    when "001"  => s_str <= "01"; s_rch <= "00";
                    when "010"  => s_str <= "10"; s_rch <= "00";
                    when "011"  => s_str <= "01"; s_rch <= "01";
                    when "100"  => s_str <= "10"; s_rch <= "01";
                    when "101"  => s_str <= "01"; s_rch <= "10";
                    when others => s_str <= "10"; s_rch <= "10";
                end case;
                s_hue  <= (s_k5 & "00") + s_dph(15 downto 4);
                if s_k4(9 downto 4) = "000000" then
                    v_st := (others => '0');
                elsif s_slow = '1' then
                    v_st := s_k4 & '0';
                else
                    v_st := resize(s_k4, 11);
                end if;
                s_dph  <= s_dph + resize(v_st, 16);
            end if;

            -- step 4, then the lamp through the rotator
            if s_sq(4) = '1' then
                v_q   := resize(s_qa, 19) + shift_left(resize(s_qb, 19), 4);
                s_kq  <= unsigned(v_q(16 downto 8));
                s_cal <= '1';
            end if;
            if s_sq(19) = '1' then
                s_lr <= s_g3r(14 downto 0);
                s_li <= s_g3i(14 downto 0);
            end if;
            if s_sq(20) = '1' then
                s_cal <= '0';
            end if;
        end if;
    end process;

end architecture;
