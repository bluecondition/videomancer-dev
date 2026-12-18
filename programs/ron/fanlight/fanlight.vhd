-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Fanlight
-- Author:              czartroniks
--
-- The picture is the lamp. One stored line holds light as a strength and a
-- phase for every pixel. Wherever the picture's brightness changes from the
-- line above (or wherever it is bright), light is put into the line, its
-- phase taken from the picture's own colour. Every scan line that light
-- spreads sideways as a wave, fades a little and is drawn: each edge hangs a
-- fan of fringes below itself. No frame memory.
--
-- Engine (cN = N clocks after the generated avid, which is 4 after data_in):
--   line     r_w: R & I per pixel, 15-bit signed in 16, unit strength 4096;
--            r_c: that light's strength, 6 bits, an eighth of an octave a step
--   read     the pixel's own place, or 1 / 2 further right (Slanted)   c0 .. c3
--   threads  R -= (I x tm) >> ts ; I += (R x tm) >> ts : the light turns by
--            its own strength (tm / 2^ts = strength^2 x Threads)       c4 .. c9
--   fade     R -= (R x gm) >> gs, gm 4 .. 7, gs 5 .. 12; strong light fades
--            by 1/32 at least, very strong and very weak by 1/8      c10 .. c12
--   source   luma boxed over 4 pixels (2 below 1080 lines), one value a
--            pixel pair; Edges: |this line - the line above| - threshold,
--            Bright: (level - threshold) / 2; 0 .. 31, x Camera        c2 .. c8
--   phase    chroma summed over 2 pixels, brought under 64, turned by
--            Hue + Spin x line: shear, 45-degree step, quarter turn   c3 .. c10
--   inject   light += vector x strength, held at 15 bits             c11 .. c13
--   spread   I += lap(R) >> n ; R -= lap(I) >> n at reach 1, 2 or 4;
--            no light past the line's ends                           c14 .. c27
--   store    held at 15 bits; a field's first line stays dark             c28
--   display  strength -> octave and five bits -> ROM (luma, chroma scale);
--            the two halves over the strength -> the two chroma      c29 .. c39
--   output   [1 2 1] on Y, [1 2 2 2 2 2 2 2 1] on U and V            c40 .. c48
-- Every shift right rounds to nearest unless it says floor.
--
-- Latency: 52 clocks in every mode. processing_delay_clks = 52.
--
-- Register map:
--   registers_in(0)    K1 Feed      how weak an edge still gives light
--   registers_in(1)    K2 Spread    how far the light walks sideways each line
--   registers_in(2)    K3 Threads   strong light pulls itself into threads
--   registers_in(3)    K4 Spin      the colours cycle down the trails; still at zero
--   registers_in(4)    K5 Hue       every colour moves round the wheel together
--   registers_in(5)    K6 Camera    camera strength (how much light an edge gives)
--   registers_in(6)(0) S7  Lamp     Edges / Bright areas
--   registers_in(6)(1) S8  Colour   From the picture / One colour
--   registers_in(6)(2) S9  Fall     Straight / Slanted
--   registers_in(6)(3) S10 Look     Glow / Ink
--   registers_in(6)(4) S11 Source   Video / Osc
--   registers_in(7)    P12 Reach    dies within a few lines .. never fades
--   registers_in(8)    timing ID (3 downto 0)

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture fanlight of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 52;

    constant C_N_S : natural := 48;    -- sync ring: t1 -> t50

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

    -- a + b, or a - b when sub = '1', in one carry chain (a and b the same length)
    function f_as(a : signed; b : signed; sub : std_logic) return signed is
        constant n : natural := a'length;
        variable bb : signed(n - 1 downto 0);
        variable a1, x, s : signed(n downto 0);
    begin
        bb := b;
        if sub = '1' then
            bb := not bb;
        end if;
        x  := bb & sub;
        a1 := a & '1';
        s  := a1 + x;
        return s(n downto 1);
    end function;

    -- a x (4 + m), m = 0 .. 3, as one sum: 4a, 4a + a, 4a + 2a, 8a - a
    function f_gm(a : signed(15 downto 0); m : std_logic_vector(1 downto 0)) return signed is
        variable x, va, vb : signed(18 downto 0);
        variable sub : std_logic;
    begin
        x := resize(a, 19);
        if m = "11" then
            va  := shift_left(x, 3);
            sub := '1';
        else
            va  := shift_left(x, 2);
            sub := '0';
        end if;
        case m is
            when "00"   => vb := (others => '0');
            when "10"   => vb := shift_left(x, 1);
            when others => vb := x;
        end case;
        return f_as(va, vb, sub);
    end function;

    -- p >> (11 - w), w = 0 .. 8 (floor): the bit below the cut stays as bit 0
    function f_bark(p : signed(18 downto 0); w : unsigned(3 downto 0); go : std_logic) return signed is
        variable v1, v2 : signed(18 downto 0);
    begin
        case w(1 downto 0) is
            when "00"   => v1 := shift_right(p, 3);
            when "01"   => v1 := shift_right(p, 2);
            when "10"   => v1 := shift_right(p, 1);
            when others => v1 := p;
        end case;
        case w(3 downto 2) is
            when "00"   => v2 := shift_right(v1, 8);
            when "01"   => v2 := shift_right(v1, 4);
            when others => v2 := v1;
        end case;
        if go = '0' then
            v2 := (others => '0');
        end if;
        return v2(15 downto 0);
    end function;

    -- p >> (4 + s), s = 0 .. 7 (floor): the bit below the cut stays as bit 0
    function f_barf(p : signed(18 downto 0); s : std_logic_vector(2 downto 0)) return signed is
        variable v1, v2 : signed(18 downto 0);
    begin
        case s(1 downto 0) is
            when "00"   => v1 := p;
            when "01"   => v1 := shift_right(p, 1);
            when "10"   => v1 := shift_right(p, 2);
            when others => v1 := shift_right(p, 3);
        end case;
        if s(2) = '1' then
            v2 := shift_right(v1, 8);
        else
            v2 := shift_right(v1, 4);
        end if;
        return v2(14 downto 0);
    end function;

    -- down to 15 bits (in 16), held at the rails
    function f_sat15(w : signed) return signed is
        constant n : natural := w'length;
        variable v  : signed(n - 1 downto 0);
        variable hi : signed(n - 15 downto 0);
    begin
        v  := w;
        hi := v(n - 1 downto 14);
        if v(n - 1) = '0' and hi /= 0 then
            return to_signed(16383, 16);
        elsif v(n - 1) = '1' and hi /= -1 then
            return to_signed(-16384, 16);
        end if;
        return resize(v(14 downto 0), 16);
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_wave is array (0 to 2047) of std_logic_vector(31 downto 0);
    type t_code is array (0 to 2047) of std_logic_vector(7 downto 0);
    type t_pair is array (0 to 1023) of std_logic_vector(7 downto 0);
    type t_r16  is array (0 to 255) of std_logic_vector(15 downto 0);

    signal r_w  : t_wave := (others => (others => '0'));   -- the light: R & I
    signal r_c  : t_code := (others => (others => '0'));   -- its strength code
    signal r_lp : t_pair := (others => (others => '0'));   -- the line above: boxed luma, one a pixel pair
    signal r_rs : t_r16  := (others => (others => '0'));   -- syncs alignment

    signal s_wq   : std_logic_vector(31 downto 0) := (others => '0');
    signal s_cq   : std_logic_vector(7 downto 0) := (others => '0');
    signal s_lpq  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_rs_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_romq : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_w  : signal is true;
    attribute no_rw_check of r_c  : signal is true;
    attribute no_rw_check of r_lp : signal is true;
    attribute no_rw_check of r_rs : signal is true;

    -- display ROM: address = (octave - 5) & five bits below the leading one;
    -- word = (64 + luma) / 2 (9 bits) & chroma scale (7 bits). Generated by .fanlight_work/gen.py.
    -- ROM BEGIN
    constant C_ROM : t_r16 := (
        x"2985", x"2985", x"2985", x"2A05", x"2A05", x"2A04", x"2A04", x"2A84",
        x"2A84", x"2A84", x"2A84", x"2B04", x"2B04", x"2B04", x"2B04", x"2B84",
        x"2B84", x"2B84", x"2B84", x"2C04", x"2C04", x"2C04", x"2C04", x"2C84",
        x"2C84", x"2C84", x"2C84", x"2D04", x"2D04", x"2D04", x"2D04", x"2D04",
        x"2D88", x"2D88", x"2E07", x"2E07", x"2E87", x"2E87", x"2E87", x"2F07",
        x"2F07", x"2F87", x"2F87", x"3007", x"3007", x"3007", x"3087", x"3087",
        x"3107", x"3107", x"3107", x"3187", x"3187", x"3207", x"3206", x"3206",
        x"3286", x"3286", x"3286", x"3306", x"3306", x"3386", x"3386", x"3386",
        x"340C", x"348C", x"348C", x"350C", x"358C", x"358C", x"360C", x"368C",
        x"368C", x"370B", x"378B", x"380B", x"380B", x"388B", x"390B", x"390B",
        x"398B", x"398B", x"3A0B", x"3A8B", x"3A8B", x"3B0B", x"3B8B", x"3B8A",
        x"3C0A", x"3C0A", x"3C8A", x"3D0A", x"3D0A", x"3D8A", x"3E0A", x"3E0A",
        x"3E94", x"3F14", x"3F94", x"4093", x"4113", x"4193", x"4213", x"4293",
        x"4313", x"4393", x"4412", x"4492", x"4592", x"4612", x"4692", x"4712",
        x"4792", x"4812", x"4892", x"4911", x"4991", x"4A11", x"4A91", x"4B11",
        x"4B91", x"4C11", x"4C91", x"4D11", x"4D91", x"4E11", x"4E90", x"4F10",
        x"4FA1", x"50A0", x"51A0", x"52A0", x"539F", x"549F", x"559F", x"569F",
        x"571E", x"581E", x"591E", x"5A1E", x"5A9E", x"5B9D", x"5C9D", x"5D9D",
        x"5E1D", x"5F1D", x"601C", x"609C", x"619C", x"629C", x"631C", x"641C",
        x"651C", x"659B", x"669B", x"679B", x"681B", x"691B", x"699B", x"6A9B",
        x"6BB5", x"6D34", x"6F34", x"70B3", x"7233", x"73B3", x"7532", x"76B2",
        x"7831", x"7931", x"7AB1", x"7C30", x"7DB0", x"7F30", x"80AF", x"822F",
        x"832F", x"84AF", x"862E", x"87AE", x"88AE", x"8A2D", x"8BAD", x"8CAD",
        x"8E2D", x"8FAD", x"90AC", x"922C", x"93AC", x"94AC", x"962B", x"972B",
        x"9956", x"9BD5", x"9E54", x"A0D4", x"A353", x"A5D2", x"A852", x"AAD1",
        x"AC50", x"ACCE", x"AD4C", x"ADCA", x"AE48", x"AF47", x"AFC5", x"B044",
        x"B0C3", x"B141", x"B1C0", x"B2BF", x"B33D", x"B3BC", x"B43B", x"B4BA",
        x"B539", x"B638", x"B6B7", x"B736", x"B7B5", x"B834", x"B8B4", x"B9B3",
        x"BA63", x"BBE0", x"BCDD", x"BDDB", x"BED8", x"C056", x"C054", x"C052",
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
    signal s_four    : std_logic := '1';
    signal s_two     : std_logic := '0';
    signal s_b720    : std_logic := '0';
    signal s_wm1     : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_vstep_x : unsigned(2 downto 0) := (others => '0');
    signal s_vstep_y : unsigned(11 downto 0) := (others => '0');
    signal s_cfo     : unsigned(5 downto 0) := to_unsigned(30, 6);
    signal s_soff    : unsigned(1 downto 0) := "10";
    signal s_a2c     : std_logic_vector(1 downto 0) := "00";
    signal s_bsh     : std_logic_vector(1 downto 0) := "11";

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
    signal s_uq, s_vq : t_y(1 to 5) := (others => to_unsigned(512, 10));
    signal s_sy1, s_syo : std_logic_vector(2 downto 0) := (others => '0');
    signal s_av   : std_logic_vector(47 downto 1) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';
    signal s_first : std_logic := '1';
    signal s_le   : std_logic := '0';
    signal s_vx   : unsigned(12 downto 0) := (others => '0');
    signal s_vy   : unsigned(18 downto 0) := (others => '0');
    signal s_o1, s_o2 : unsigned(11 downto 0) := (others => '0');
    signal s_oy   : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_ou, s_ov : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_yb   : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_ub, s_vb : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_fc   : unsigned(9 downto 0) := (others => '0');

    -- the source: boxed luma a pixel pair against the line above
    signal s_pc3  : unsigned(10 downto 0) := (others => '0');
    signal s_lwa  : unsigned(9 downto 0) := (others => '0');
    signal s_od   : std_logic_vector(6 downto 4) := (others => '0');
    signal s_yd   : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_p1, s_p1a, s_p1b : unsigned(10 downto 0) := to_unsigned(128, 11);
    signal s_p2   : unsigned(11 downto 0) := to_unsigned(256, 12);
    signal s_ybp, s_lpf, s_dab : unsigned(7 downto 0) := (others => '0');
    signal s_lbd  : signed(9 downto 0) := (others => '0');
    signal s_e, s_eg : unsigned(4 downto 0) := (others => '0');
    signal s_ef   : unsigned(5 downto 0) := (others => '0');

    -- the phase: the picture's colour as a small vector, turned by the hue
    signal s_ud, s_vd : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_zr, s_zi : signed(11 downto 0) := (others => '0');
    signal s_za, s_zb, s_za5, s_zb5 : unsigned(10 downto 0) := (others => '0');
    signal s_sr, s_si, s_sr5, s_si5, s_sr6, s_si6 : std_logic := '0';
    signal s_sh   : std_logic_vector(2 downto 0) := (others => '0');
    signal s_an, s_bn : unsigned(5 downto 0) := (others => '0');
    signal s_x7, s_y7, s_x8, s_y8 : signed(6 downto 0) := (others => '0');
    signal s_k7, s_k8, s_k9 : std_logic_vector(1 downto 0) := "00";
    signal s_ppx, s_ppy : signed(10 downto 0) := (others => '0');
    signal s_x9, s_y9 : signed(7 downto 0) := (others => '0');
    signal s_vr, s_vi : signed(8 downto 0) := (others => '0');
    signal s_plr, s_phr, s_pli, s_phi : signed(11 downto 0) := (others => '0');
    signal s_ir, s_ii : signed(14 downto 0) := (others => '0');
    signal s_tneg : std_logic := '0';
    signal s_tmag : unsigned(3 downto 0) := (others => '0');
    signal s_oct  : std_logic_vector(2 downto 0) := (others => '0');

    -- the line
    signal s_ra, s_ra1, s_wa, s_ca : unsigned(10 downto 0) := (others => '0');
    signal s_wen  : std_logic := '0';
    signal s_wd   : std_logic_vector(31 downto 0) := (others => '0');
    signal s_la   : unsigned(5 downto 0) := (others => '0');
    subtype t_h is signed(15 downto 0);
    signal s_wr, s_wi : t_h := (others => '0');

    -- threads and fade
    signal s_ktm, s_ktm4, s_ktm5, s_ktm6 : std_logic_vector(1 downto 0) := "00";
    signal s_kw, s_kw4, s_kw5, s_kw6, s_kw7 : unsigned(3 downto 0) := (others => '0');
    signal s_kon, s_kon4, s_kon5, s_kon6, s_kon7 : std_logic := '0';
    type t_hc is array (3 to 8) of std_logic_vector(1 downto 0);
    signal s_hc   : t_hc := (others => "00");
    signal s_k1p, s_k2p, s_fpr, s_fpi : signed(18 downto 0) := (others => '0');
    signal s_k1q, s_k2q : signed(15 downto 0) := (others => '0');
    signal s_fqr, s_fqi : signed(14 downto 0) := (others => '0');
    type t_ha is array (natural range <>) of t_h;
    signal s_cr, s_ci : t_ha(4 to 13) := (others => (others => '0'));
    signal s_gm9  : std_logic_vector(1 downto 0) := "00";
    signal s_gz9  : std_logic := '1';
    signal s_gfs9, s_gfs10 : std_logic_vector(2 downto 0) := "000";

    -- spread
    type t_vl  is array (1 to 8) of t_h;
    type t_vls is array (0 to 1) of t_vl;
    signal s_v    : t_vls := (others => (others => (others => '0')));
    type t_wl  is array (1 to 6) of t_h;
    type t_wls is array (0 to 1) of t_wl;
    signal s_w    : t_wls := (others => (others => (others => '0')));
    type t_d1 is array (0 to 1) of signed(16 downto 0);
    type t_d2 is array (0 to 1) of signed(17 downto 0);
    signal s_dl, s_dr : t_d1 := (others => (others => '0'));
    signal s_lap  : t_d2 := (others => (others => '0'));
    signal s_wo0  : t_h := (others => '0');
    signal s_rout : signed(16 downto 0) := (others => '0');
    signal s_alt  : std_logic := '0';

    -- display
    type t_dd is array (29 to 33) of std_logic_vector(31 downto 0);
    signal s_dd   : t_dd := (others => (others => '0'));
    signal s_ar, s_ai, s_m, s_n, s_md : unsigned(14 downto 0) := (others => '0');
    signal s_dlt  : unsigned(13 downto 0) := (others => '0');
    signal s_amp  : unsigned(15 downto 0) := (others => '0');
    signal s_oc   : unsigned(2 downto 0) := (others => '0');
    signal s_low, s_top, s_low34, s_low35, s_oc2 : std_logic := '0';
    signal s_ampd : unsigned(11 downto 0) := (others => '0');
    signal s_adr  : unsigned(7 downto 0) := (others => '0');
    signal s_xar, s_xai : signed(15 downto 0) := (others => '0');
    signal s_nr35, s_ni35, s_nr36, s_ni36 : signed(6 downto 0) := (others => '0');
    signal s_ry, s_y37, s_y38 : unsigned(8 downto 0) := (others => '0');
    signal s_rsc  : unsigned(6 downto 0) := (others => '0');
    signal s_par, s_pai : signed(10 downto 0) := (others => '0');
    signal s_pbr, s_pbi : signed(9 downto 0) := (others => '0');
    signal s_c38r, s_c38i : signed(9 downto 0) := (others => '0');
    signal s_yy   : unsigned(9 downto 0) := to_unsigned(64, 10);
    signal s_uu, s_vv : unsigned(9 downto 0) := to_unsigned(512, 10);

    -- output filters
    signal s_w1, s_w2 : unsigned(9 downto 0) := to_unsigned(64, 10);
    type t_fyd is array (41 to 47) of unsigned(9 downto 0);
    signal s_fy   : t_fyd := (others => to_unsigned(64, 10));
    signal s_udl, s_vdl : unsigned(9 downto 0) := to_unsigned(512, 10);
    signal s_ua2, s_ua2a, s_ua2b, s_va2, s_va2a, s_va2b : unsigned(10 downto 0) := to_unsigned(1024, 11);
    signal s_ua4, s_va4 : unsigned(11 downto 0) := to_unsigned(2048, 12);
    type t_a4d is array (1 to 4) of unsigned(11 downto 0);
    signal s_ua4d, s_va4d : t_a4d := (others => to_unsigned(2048, 12));
    signal s_ua8, s_ua8d, s_va8, s_va8d : unsigned(12 downto 0) := to_unsigned(4096, 13);
    signal s_fu, s_fv : unsigned(9 downto 0) := to_unsigned(512, 10);

    ---------------------------------------------------------------------------
    -- Controls, once a field
    ---------------------------------------------------------------------------
    signal s_sq   : std_logic_vector(4 downto 1) := (others => '0');
    signal s_h1, s_h2, s_h3, s_h4, s_h5, s_h6, s_h12 : unsigned(9 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_thr  : unsigned(4 downto 0) := to_unsigned(7, 5);
    signal s_thre : unsigned(7 downto 0) := to_unsigned(7, 8);
    signal s_thb16 : unsigned(7 downto 0) := to_unsigned(136, 8);
    signal s_cam  : unsigned(4 downto 0) := to_unsigned(16, 5);
    signal s_z5m  : unsigned(12 downto 0) := (others => '0');
    signal s_f    : unsigned(4 downto 0) := (others => '0');
    signal s_nodec : std_logic := '0';
    signal s_gmf  : std_logic_vector(1 downto 0) := "00";
    signal s_fsf  : std_logic_vector(2 downto 0) := "111";
    signal s_use1, s_use2 : std_logic := '0';
    signal s_kk1  : unsigned(4 downto 0) := to_unsigned(1, 5);
    signal s_koff : std_logic := '1';
    signal s_k4q  : unsigned(6 downto 0) := (others => '0');
    signal s_rinc : unsigned(11 downto 0) := (others => '0');
    signal s_sph, s_hue0, s_hrow : unsigned(15 downto 0) := (others => '0');
    signal s_rch, s_str : std_logic_vector(1 downto 0) := "00";
    signal s_lean : unsigned(1 downto 0) := "00";
    signal s_bshq : std_logic_vector(1 downto 0) := "00";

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
            -- per class: Reach offset + 30, Spread offset, what a line is worth (x 1, 1.5, 2, 4), the Bright
            -- areas shift, the luma box, line width - 1, the Osc source's steps
            s_four <= '0';
            s_two  <= '0';
            s_b720 <= '0';
            case s_tc is
                when "000" =>   -- 1080p
                    s_cfo <= to_unsigned(30, 6); s_soff <= "10"; s_a2c <= "00"; s_bsh <= "11"; s_four <= '1';
                    s_wm1 <= to_unsigned(1919, 11); s_vstep_x <= "010"; s_vstep_y <= to_unsigned(256, 12);
                when "001" =>   -- 1080i
                    s_cfo <= to_unsigned(34, 6); s_soff <= "11"; s_a2c <= "10"; s_bsh <= "10"; s_four <= '1';
                    s_two <= '1';
                    s_wm1 <= to_unsigned(1919, 11); s_vstep_x <= "010"; s_vstep_y <= to_unsigned(512, 12);
                when "010" =>   -- 720p
                    s_cfo <= to_unsigned(32, 6); s_soff <= "01"; s_a2c <= "01"; s_bsh <= "10"; s_b720 <= '1';
                    s_wm1 <= to_unsigned(1279, 11); s_vstep_x <= "011"; s_vstep_y <= to_unsigned(384, 12);
                when "011" =>   -- 576p
                    s_cfo <= to_unsigned(34, 6); s_soff <= "00"; s_a2c <= "10"; s_bsh <= "10";
                    s_wm1 <= to_unsigned(719, 11); s_vstep_x <= "100"; s_vstep_y <= to_unsigned(480, 12);
                when "100" =>   -- 576i
                    s_cfo <= to_unsigned(38, 6); s_soff <= "01"; s_a2c <= "11"; s_bsh <= "01"; s_two <= '1';
                    s_wm1 <= to_unsigned(719, 11); s_vstep_x <= "100"; s_vstep_y <= to_unsigned(960, 12);
                when "101" =>   -- 480p
                    s_cfo <= to_unsigned(35, 6); s_soff <= "00"; s_a2c <= "10"; s_bsh <= "10";
                    s_wm1 <= to_unsigned(719, 11); s_vstep_x <= "100"; s_vstep_y <= to_unsigned(576, 12);
                when others =>  -- 480i
                    s_cfo <= to_unsigned(39, 6); s_soff <= "01"; s_a2c <= "11"; s_bsh <= "01"; s_two <= '1';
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
        variable v_sq : std_logic_vector(1 downto 0);
    begin
        if rising_edge(clk) then
            -- t1 .. t5: the picture (g_avid is t4 = c0, so s_yq(5) is c1)
            s_yq(1) <= unsigned(data_in.y);
            s_uq(1) <= unsigned(data_in.u);
            s_vq(1) <= unsigned(data_in.v);
            for i in 2 to 5 loop
                s_yq(i) <= s_yq(i - 1);
                s_uq(i) <= s_uq(i - 1);
                s_vq(i) <= s_vq(i - 1);
            end loop;
            s_sy1 <= data_in.field_n & data_in.vsync_n & data_in.hsync_n;

            s_av(1) <= g_avid;
            for i in 2 to 47 loop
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

            -- the end of a line: its last pixel has just been stored
            s_le <= s_av(28) and not s_av(27);

            -- a field's first line (held until that line has been stored)
            if s_fld = '1' then
                s_first <= '1';
            elsif s_le = '1' then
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

            -- c1: Osc = two sets of hard diagonal bands that drift, coloured by where they are
            v_xp := s_vx(12 downto 1);
            v_u1 := v_xp + s_o1;
            v_u2 := v_xp - s_o2;
            if v_u1(8) = '1' then v_t1 := not v_u1(7 downto 0); else v_t1 := v_u1(7 downto 0); end if;
            if v_u2(7) = '1' then v_t2 := not v_u2(6 downto 0); else v_t2 := v_u2(6 downto 0); end if;
            v_sq := v_u1(8) & v_u2(7);
            case v_sq is
                when "00"   => s_oy <= to_unsigned(64, 10);
                when "01"   => s_oy <= to_unsigned(320, 10);
                when "10"   => s_oy <= to_unsigned(448, 10);
                when others => s_oy <= to_unsigned(704, 10);
            end case;
            s_ou <= to_unsigned(256, 10) + resize(v_t1 & '0', 10);
            s_ov <= to_unsigned(256, 10) + resize(v_t2 & "00", 10);

            -- c2: the source; black outside the line
            if s_av(1) = '0' then
                s_yb <= to_unsigned(64, 10);
                s_ub <= to_unsigned(512, 10);
                s_vb <= to_unsigned(512, 10);
            elsif s_sw(4) = '1' then
                s_yb <= s_oy;
                s_ub <= s_ou;
                s_vb <= s_ov;
            else
                s_yb <= s_yq(5);
                s_ub <= s_uq(5);
                s_vb <= s_vq(5);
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
    -- Memories: one write, one read each
    ---------------------------------------------------------------------------
    -- the light. The read is for the pixel at c1; the write runs two pixels past the line's end with no
    -- light, so that a slanted read finds none there
    s_wen <= s_av(28) or s_av(30);

    p_rw : process(clk)
    begin
        if rising_edge(clk) then
            if s_wen = '1' then
                r_w(to_integer(s_wa)) <= s_wd;
            end if;
            s_wq <= r_w(to_integer(s_ra1));
        end if;
    end process;

    -- its strength code, written at c34 and read for the pixel at c0
    p_rc : process(clk)
    begin
        if rising_edge(clk) then
            if s_av(34) = '1' then
                r_c(to_integer(s_ca)) <= "00" & std_logic_vector(s_adr(7 downto 2));
            end if;
            s_cq <= r_c(to_integer(s_ra));
        end if;
    end process;

    -- the line above, one value a pixel pair: read for the pixel at c3, written when the pair's second
    -- pixel is at c4
    p_rlp : process(clk)
    begin
        if rising_edge(clk) then
            if s_av(4) = '1' and s_od(4) = '1' then
                r_lp(to_integer(s_lwa)) <= std_logic_vector(s_p2(11 downto 4));
            end if;
            s_lpq <= r_lp(to_integer(s_pc3(10 downto 1)));
        end if;
    end process;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            s_romq <= C_ROM(to_integer(s_adr));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The source: how much light this pixel pair gives, and in which phase
    ---------------------------------------------------------------------------
    p_src : process(clk)
        variable v_d9  : signed(8 downto 0);
        variable v_n9  : signed(8 downto 0);
        variable v_er  : signed(9 downto 0);
        variable v_e6  : signed(5 downto 0);
        variable v_p11 : signed(10 downto 0);
        variable v_p12 : signed(11 downto 0);
        variable v_n12 : signed(11 downto 0);
        variable v_or  : unsigned(10 downto 0);
        variable v_x7  : signed(6 downto 0);
        variable v_lg  : unsigned(5 downto 0);
        variable v_t11 : signed(10 downto 0);
        variable v_px, v_py : signed(7 downto 0);
        variable v_x3, v_y3 : signed(8 downto 0);
        variable v_row : unsigned(1 downto 0);
        variable v_sel : std_logic_vector(3 downto 0);
        variable v_fb  : unsigned(5 downto 0);
        variable v_i   : signed(14 downto 0);
        variable v_fine : std_logic_vector(3 downto 0);
    begin
        if rising_edge(clk) then
            -- the pixel at c3 counted along the line: its low bit says which of a pair it is
            if s_av(3) = '1' then
                s_pc3 <= s_pc3 + 1;
            else
                s_pc3 <= (others => '0');
            end if;
            s_od(4) <= s_pc3(0);
            s_od(5) <= s_od(4);
            s_od(6) <= s_od(5);
            s_lwa   <= s_pc3(10 downto 1);

            -- c3, c4: luma over two pixels, then over four (1080 lines) or the two doubled
            s_yd  <= s_yb;
            s_p1  <= resize(s_yb, 11) + resize(s_yd, 11);
            s_p1a <= s_p1;
            s_p1b <= s_p1a;
            if s_four = '1' then
                s_p2 <= resize(s_p1, 12) + resize(s_p1b, 12);
            else
                s_p2 <= s_p1 & '0';
            end if;

            -- c5: this pair and the same pair on the line above, both in fabric
            s_ybp <= s_p2(11 downto 4);
            s_lpf <= unsigned(s_lpq);

            -- c6: how far apart they are; the level above the Bright areas threshold
            v_d9 := signed(resize(s_ybp, 9)) - signed(resize(s_lpf, 9));
            v_n9 := -v_d9;
            if v_d9(8) = '1' then
                s_dab <= unsigned(v_n9(7 downto 0));
            else
                s_dab <= unsigned(v_d9(7 downto 0));
            end if;
            s_lbd <= signed(resize(s_ybp, 10)) - signed(resize(s_thb16, 10));

            -- c7: the pair's strength, 0 .. 31, taken when the pair's second pixel is at c6
            if s_av(6) = '1' and s_od(6) = '1' then
                if s_sw(0) = '1' then
                    v_er := shift_right(s_lbd, 1);
                else
                    v_er := signed(resize(s_dab, 10)) - signed(resize(s_thre, 10));
                end if;
                if v_er(9) = '1' then
                    s_e <= (others => '0');
                elsif v_er(8 downto 5) /= "0000" then
                    s_e <= (others => '1');
                else
                    s_e <= unsigned(v_er(4 downto 0));
                end if;
            end if;

            -- c8: x Camera (1 .. 16 sixteenths)
            v_e6  := signed(resize(s_e, 6));
            v_p11 := f_mul(v_e6, s_cam);
            s_eg  <= unsigned(v_p11(8 downto 4));

            -- c3: chroma over two pixels, about zero (One colour: a fixed vector)
            s_ud <= s_ub;
            s_vd <= s_vb;
            if s_sw(1) = '1' then
                s_zr <= to_signed(45, 12);
                s_zi <= (others => '0');
            else
                s_zr <= signed(resize(s_vb, 12)) + signed(resize(s_vd, 12)) - 1024;
                s_zi <= signed(resize(s_ub, 12)) + signed(resize(s_ud, 12)) - 1024;
            end if;

            -- c4: sizes and signs
            v_n12 := -s_zr;
            if s_zr(11) = '1' then
                s_za <= unsigned(v_n12(10 downto 0));
            else
                s_za <= unsigned(s_zr(10 downto 0));
            end if;
            v_n12 := -s_zi;
            if s_zi(11) = '1' then
                s_zb <= unsigned(v_n12(10 downto 0));
            else
                s_zb <= unsigned(s_zi(10 downto 0));
            end if;
            s_sr <= s_zr(11);
            s_si <= s_zi(11);

            -- c5: the shift that brings the larger under 64
            v_or := s_za or s_zb;
            if v_or(10) = '1' then s_sh <= "101";
            elsif v_or(9) = '1' then s_sh <= "100";
            elsif v_or(8) = '1' then s_sh <= "011";
            elsif v_or(7) = '1' then s_sh <= "010";
            elsif v_or(6) = '1' then s_sh <= "001";
            else s_sh <= "000";
            end if;
            s_za5 <= s_za;
            s_zb5 <= s_zb;
            s_sr5 <= s_sr;
            s_si5 <= s_si;

            -- c6
            case s_sh is
                when "000"  => s_an <= s_za5(5 downto 0);  s_bn <= s_zb5(5 downto 0);
                when "001"  => s_an <= s_za5(6 downto 1);  s_bn <= s_zb5(6 downto 1);
                when "010"  => s_an <= s_za5(7 downto 2);  s_bn <= s_zb5(7 downto 2);
                when "011"  => s_an <= s_za5(8 downto 3);  s_bn <= s_zb5(8 downto 3);
                when "100"  => s_an <= s_za5(9 downto 4);  s_bn <= s_zb5(9 downto 4);
                when others => s_an <= s_za5(10 downto 5); s_bn <= s_zb5(10 downto 5);
            end case;
            s_sr6 <= s_sr5;
            s_si6 <= s_si5;

            -- c7: the vector, and which quarter of its octave the larger half is in
            v_x7 := signed(resize(s_an, 7));
            if s_sr6 = '1' then
                s_x7 <= -v_x7;
            else
                s_x7 <= v_x7;
            end if;
            v_x7 := signed(resize(s_bn, 7));
            if s_si6 = '1' then
                s_y7 <= -v_x7;
            else
                s_y7 <= v_x7;
            end if;
            if s_an >= s_bn then
                v_lg := s_an;
            else
                v_lg := s_bn;
            end if;
            if v_lg(5) = '1' then
                s_k7 <= std_logic_vector(v_lg(4 downto 3));
            else
                s_k7 <= "00";
            end if;

            -- c8: the shear's two products
            s_ppx <= f_mul(s_y7, s_tmag);
            s_ppy <= f_mul(s_x7, s_tmag);
            s_x8  <= s_x7;
            s_y8  <= s_y7;
            s_k8  <= s_k7;

            -- c9: the fine turn, up to +-21 degrees
            v_t11 := s_ppx + 16;
            v_px  := resize(v_t11(10 downto 5), 8);
            v_t11 := s_ppy + 16;
            v_py  := resize(v_t11(10 downto 5), 8);
            s_x9  <= f_as(resize(s_x8, 8), v_px, not s_tneg);
            s_y9  <= f_as(resize(s_y8, 8), v_py, s_tneg);
            s_k9  <= s_k8;

            -- c10: the 45-degree step, then the quarter turns
            if s_oct(0) = '1' then
                v_x3 := resize(s_x9, 9) - resize(s_y9, 9);
                v_y3 := resize(s_x9, 9) + resize(s_y9, 9);
            else
                v_x3 := resize(s_x9, 9);
                v_y3 := resize(s_y9, 9);
            end if;
            case s_oct(2 downto 1) is
                when "00"   => s_vr <= v_x3;   s_vi <= v_y3;
                when "01"   => s_vr <= -v_y3;  s_vi <= v_x3;
                when "10"   => s_vr <= -v_x3;  s_vi <= -v_y3;
                when others => s_vr <= v_y3;   s_vi <= -v_x3;
            end case;

            -- c10: strength x a factor that takes the vector's size out (40 x 32 / size; 3/4 of it on the
            -- 45-degree step; 3/4 again for Bright areas at 720 lines)
            v_row := "00";
            if s_oct(0) = '1' then
                v_row := v_row + 1;
            end if;
            if s_b720 = '1' and s_sw(0) = '1' then
                v_row := v_row + 1;
            end if;
            v_sel := std_logic_vector(v_row) & s_k9;
            case v_sel is
                when "0000" => v_fb := to_unsigned(40, 6);
                when "0001" => v_fb := to_unsigned(35, 6);
                when "0010" => v_fb := to_unsigned(30, 6);
                when "0011" => v_fb := to_unsigned(25, 6);
                when "0100" => v_fb := to_unsigned(30, 6);
                when "0101" => v_fb := to_unsigned(26, 6);
                when "0110" => v_fb := to_unsigned(22, 6);
                when "0111" => v_fb := to_unsigned(19, 6);
                when "1000" => v_fb := to_unsigned(22, 6);
                when "1001" => v_fb := to_unsigned(20, 6);
                when "1010" => v_fb := to_unsigned(16, 6);
                when others => v_fb := to_unsigned(14, 6);
            end case;
            v_e6  := signed(resize(s_eg, 6));
            v_p12 := f_mul(v_e6, v_fb);
            s_ef  <= unsigned(v_p12(10 downto 5));

            -- c11: vector x strength, in halves
            s_plr <= f_mul(s_vr, s_ef(2 downto 0));
            s_phr <= f_mul(s_vr, s_ef(5 downto 3));
            s_pli <= f_mul(s_vi, s_ef(2 downto 0));
            s_phi <= f_mul(s_vi, s_ef(5 downto 3));

            -- c12: the light to add (Bright areas: a line's share of it, floor)
            v_i := resize(s_plr, 15) + shift_left(resize(s_phr, 15), 3);
            case s_bshq is
                when "00"   => s_ir <= v_i;
                when "01"   => s_ir <= shift_right(v_i, 1);
                when "10"   => s_ir <= shift_right(v_i, 2);
                when others => s_ir <= shift_right(v_i, 3);
            end case;
            v_i := resize(s_pli, 15) + shift_left(resize(s_phi, 15), 3);
            case s_bshq is
                when "00"   => s_ii <= v_i;
                when "01"   => s_ii <= shift_right(v_i, 1);
                when "10"   => s_ii <= shift_right(v_i, 2);
                when others => s_ii <= shift_right(v_i, 3);
            end case;

            -- the line's hue: a shear of tan((f - 7.5) x 2.8 degrees) x 32, the 45-degree steps above it
            v_fine := std_logic_vector(s_hrow(12 downto 9));
            s_tneg <= not v_fine(3);
            case v_fine is
                when "0000" | "1111" => s_tmag <= to_unsigned(12, 4);
                when "0001" | "1110" => s_tmag <= to_unsigned(11, 4);
                when "0010" | "1101" => s_tmag <= to_unsigned(9, 4);
                when "0011" | "1100" => s_tmag <= to_unsigned(7, 4);
                when "0100" | "1011" => s_tmag <= to_unsigned(6, 4);
                when "0101" | "1010" => s_tmag <= to_unsigned(4, 4);
                when "0110" | "1001" => s_tmag <= to_unsigned(2, 4);
                when others          => s_tmag <= to_unsigned(1, 4);
            end case;
            s_oct <= std_logic_vector(s_hrow(15 downto 13));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The stored light: read, threads, fade, and the new light added
    ---------------------------------------------------------------------------
    p_head : process(clk)
        variable v_f  : unsigned(6 downto 0);
        variable v_w  : unsigned(4 downto 0);
        variable v_s  : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            -- c0: the address; Slanted starts 1 or 2 further right
            if g_avid = '1' then
                s_ra <= s_ra + 1;
            else
                s_ra <= resize(s_lean, 11);
            end if;
            s_ra1 <= s_ra;

            -- c2: the strength code in fabric
            s_la <= unsigned(s_cq(5 downto 0));

            -- c3: the light in fabric (none outside the line); what its strength asks for
            if s_av(2) = '1' then
                s_wr <= signed(s_wq(31 downto 16));
                s_wi <= signed(s_wq(15 downto 0));
            else
                s_wr <= (others => '0');
                s_wi <= (others => '0');
            end if;
            -- threads: angle = (4 + f(1..0)) / 2^(23 - f / 4), f = strength code + Threads; none under 2^-12
            v_f := resize(s_la, 7) + resize(s_kk1, 7);
            v_w := v_f(6 downto 2) - 11;
            s_ktm <= std_logic_vector(v_f(1 downto 0));
            s_kw  <= v_w(3 downto 0);
            if v_f(6 downto 2) >= 11 and s_koff = '0' then
                s_kon <= '1';
            else
                s_kon <= '0';
            end if;
            -- hold: 1/8 from one and a half of unit strength and under 64, 1/32 from half of unit strength
            if s_la(5 downto 2) = "1111" or s_la(5 downto 3) = "000" then
                s_hc(3) <= "10";
            elsif s_la(5 downto 4) = "11" then
                s_hc(3) <= "01";
            else
                s_hc(3) <= "00";
            end if;
            for i in 4 to 8 loop
                s_hc(i) <= s_hc(i - 1);
            end loop;

            -- c4 .. c6: R -= (I x tm) >> ts
            s_k1p   <= f_gm(s_wi, s_ktm);
            s_cr(4) <= s_wr;
            s_ci(4) <= s_wi;
            s_ktm4  <= s_ktm;  s_kw4 <= s_kw;  s_kon4 <= s_kon;
            s_k1q   <= f_bark(s_k1p, s_kw4, s_kon4);
            s_cr(5) <= s_cr(4);
            s_ci(5) <= s_ci(4);
            s_ktm5  <= s_ktm4; s_kw5 <= s_kw4; s_kon5 <= s_kon4;
            s_cr(6) <= f_adr(s_cr(5), s_k1q(15 downto 1), s_k1q(0), '1');
            s_ci(6) <= s_ci(5);
            s_ktm6  <= s_ktm5; s_kw6 <= s_kw5; s_kon6 <= s_kon5;

            -- c7 .. c9: I += (R x tm) >> ts
            s_k2p   <= f_gm(s_cr(6), s_ktm6);
            s_cr(7) <= s_cr(6);
            s_ci(7) <= s_ci(6);
            s_kw7   <= s_kw6;  s_kon7 <= s_kon6;
            s_k2q   <= f_bark(s_k2p, s_kw7, s_kon7);
            s_cr(8) <= s_cr(7);
            s_ci(8) <= s_ci(7);
            s_cr(9) <= s_cr(8);
            s_ci(9) <= f_adr(s_ci(8), s_k2q(15 downto 1), s_k2q(0), '0');

            -- c9: this pixel's fade: Reach's, or the hold's if that is stronger
            s_gz9 <= '0';
            case s_hc(8) is
                when "10" =>
                    if s_use2 = '1' then
                        s_gm9 <= s_gmf;  s_gfs9 <= "000";
                    else
                        s_gm9 <= "00";   s_gfs9 <= "000";
                    end if;
                when "01" =>
                    if s_use1 = '1' then
                        s_gm9 <= s_gmf;  s_gfs9 <= s_fsf;
                    else
                        s_gm9 <= "00";   s_gfs9 <= "010";
                    end if;
                when others =>
                    s_gm9  <= s_gmf;
                    s_gfs9 <= s_fsf;
                    s_gz9  <= s_nodec;
            end case;

            -- c10 .. c12: R -= (R x gm) >> gs, I the same
            if s_gz9 = '1' then
                s_fpr <= (others => '0');
                s_fpi <= (others => '0');
            else
                s_fpr <= f_gm(s_cr(9), s_gm9);
                s_fpi <= f_gm(s_ci(9), s_gm9);
            end if;
            s_cr(10) <= s_cr(9);
            s_ci(10) <= s_ci(9);
            s_gfs10  <= s_gfs9;
            s_fqr    <= f_barf(s_fpr, s_gfs10);
            s_fqi    <= f_barf(s_fpi, s_gfs10);
            s_cr(11) <= s_cr(10);
            s_ci(11) <= s_ci(10);
            s_cr(12) <= f_adr(s_cr(11), s_fqr(14 downto 1), s_fqr(0), '1');
            s_ci(12) <= f_adr(s_ci(11), s_fqi(14 downto 1), s_fqi(0), '1');

            -- c13: the new light added, held at 15 bits; none outside the line
            if s_av(12) = '1' then
                v_s := resize(s_cr(12), 17) + resize(s_ir, 17);
                s_cr(13) <= f_sat15(v_s);
                v_s := resize(s_ci(12), 17) + resize(s_ii, 17);
                s_ci(13) <= f_sat15(v_s);
            else
                s_cr(13) <= (others => '0');
                s_ci(13) <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Spread: two half steps (I, then R), each seven clocks: the pixel sits at
    -- K + 4 while its two neighbours are taken at K + 4 -+ reach; the two
    -- differences (K + 5), their sum (K + 6), the update (K + 7). Then store.
    ---------------------------------------------------------------------------
    p_spr : process(clk)
        variable v_vin, v_win, v_ld, v_lg : t_h;
        variable v_t  : signed(15 downto 0);
        variable v_b, v_lo : std_logic;
    begin
        if rising_edge(clk) then
            for h in 0 to 1 loop
                if h = 0 then
                    v_vin := s_cr(13);   v_win := s_ci(13);      -- lap of R updates I
                else
                    v_vin := s_wo0;      v_win := s_v(0)(7);     -- lap of I updates R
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
                        v_ld := v_vin;      v_lg := s_v(h)(8);
                    when "01" =>
                        v_ld := s_v(h)(2);  v_lg := s_v(h)(6);
                    when others =>
                        v_ld := s_v(h)(3);  v_lg := s_v(h)(5);
                end case;
                s_dr(h) <= resize(v_ld, 17) - resize(s_v(h)(4), 17);
                s_dl(h) <= resize(v_lg, 17) - resize(s_v(h)(4), 17);

                if s_str = "00" then
                    s_lap(h) <= (others => '0');
                else
                    s_lap(h) <= resize(s_dl(h), 18) + resize(s_dr(h), 18);
                end if;

                -- >> 4, 3 or 2; a tie rounds up on even lines and down on odd ones
                case s_str is
                    when "11" =>
                        v_t  := s_lap(h)(17 downto 2);
                        v_b  := s_lap(h)(1);
                        v_lo := s_lap(h)(0);
                    when "10" =>
                        v_t  := resize(s_lap(h)(17 downto 3), 16);
                        v_b  := s_lap(h)(2);
                        v_lo := s_lap(h)(1) or s_lap(h)(0);
                    when others =>
                        v_t  := resize(s_lap(h)(17 downto 4), 16);
                        v_b  := s_lap(h)(3);
                        v_lo := s_lap(h)(2) or s_lap(h)(1) or s_lap(h)(0);
                end case;
                if s_alt = '1' and v_lo = '0' then
                    v_b := '0';
                end if;
                if h = 0 then
                    if s_av(19) = '1' then
                        s_wo0 <= f_adr(s_w(0)(6), v_t, v_b, '0');
                    else
                        s_wo0 <= (others => '0');
                    end if;
                else
                    s_rout <= f_adr(resize(s_w(1)(6), 17), v_t, v_b, '1');
                end if;
            end loop;

            -- c28: store. A field's first line stays dark; so do the two places past the line's end.
            if s_first = '1' or s_av(27) = '0' then
                s_wd <= (others => '0');
            else
                s_wd <= std_logic_vector(f_sat15(s_rout)) & std_logic_vector(f_sat15(s_v(1)(7)));
            end if;
            if s_wen = '1' then
                s_wa <= s_wa + 1;
            else
                s_wa <= (others => '0');
            end if;
            if s_av(34) = '1' then
                s_ca <= s_ca + 1;
            else
                s_ca <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Display
    ---------------------------------------------------------------------------
    p_dsp : process(clk)
        variable v_r, v_i : signed(15 downto 0);
        variable v_dd  : signed(15 downto 0);
        variable v_m5  : unsigned(4 downto 0);
        variable v_xa  : signed(15 downto 0);
        variable v_b14 : signed(13 downto 0);
        variable v_c   : signed(14 downto 0);
    begin
        if rising_edge(clk) then
            -- the stored light on its way to the chroma: c29 .. c33
            s_dd(29) <= s_wd;
            for i in 30 to 33 loop
                s_dd(i) <= s_dd(i - 1);
            end loop;

            -- c29: sizes of the two halves
            v_r := signed(s_wd(31 downto 16));
            v_i := signed(s_wd(15 downto 0));
            if v_r(15) = '1' then v_dd := -v_r; else v_dd := v_r; end if;
            s_ar <= unsigned(v_dd(14 downto 0));
            if v_i(15) = '1' then v_dd := -v_i; else v_dd := v_i; end if;
            s_ai <= unsigned(v_dd(14 downto 0));

            -- c30: larger and smaller
            if s_ar >= s_ai then
                s_m <= s_ar;  s_n <= s_ai;
            else
                s_m <= s_ai;  s_n <= s_ar;
            end if;

            -- c31, c32: strength = larger + max(smaller / 2 - larger / 8, 0)
            v_dd := signed(resize(s_n(14 downto 1), 16)) - signed(resize(s_m(14 downto 3), 16));
            if v_dd(15) = '1' then
                s_dlt <= (others => '0');
            else
                s_dlt <= unsigned(v_dd(13 downto 0));
            end if;
            s_md  <= s_m;
            s_amp <= resize(s_md, 16) + resize(s_dlt, 16);

            -- c33: the octave, 5 .. 12; under and over apart
            s_low <= '0';
            s_top <= '0';
            if s_amp(15 downto 13) /= "000" then
                s_oc  <= "111";
                s_top <= '1';
            elsif s_amp(12) = '1' then s_oc <= "111";
            elsif s_amp(11) = '1' then s_oc <= "110";
            elsif s_amp(10) = '1' then s_oc <= "101";
            elsif s_amp(9) = '1'  then s_oc <= "100";
            elsif s_amp(8) = '1'  then s_oc <= "011";
            elsif s_amp(7) = '1'  then s_oc <= "010";
            elsif s_amp(6) = '1'  then s_oc <= "001";
            elsif s_amp(5) = '1'  then s_oc <= "000";
            else
                s_oc  <= "000";
                s_low <= '1';
            end if;
            s_ampd <= s_amp(11 downto 0);

            -- c34: ROM address (its top six bits are the strength code); the halves >> 0 .. 3
            case s_oc is
                when "000"  => v_m5 := s_ampd(4 downto 0);
                when "001"  => v_m5 := s_ampd(5 downto 1);
                when "010"  => v_m5 := s_ampd(6 downto 2);
                when "011"  => v_m5 := s_ampd(7 downto 3);
                when "100"  => v_m5 := s_ampd(8 downto 4);
                when "101"  => v_m5 := s_ampd(9 downto 5);
                when "110"  => v_m5 := s_ampd(10 downto 6);
                when others => v_m5 := s_ampd(11 downto 7);
            end case;
            if s_top = '1' then
                v_m5 := "11111";
            end if;
            if s_low = '1' then
                s_adr <= (others => '0');
            else
                s_adr <= s_oc & v_m5;
            end if;
            s_low34 <= s_low;
            s_oc2   <= s_oc(2);
            v_r := signed(s_dd(33)(31 downto 16));
            v_i := signed(s_dd(33)(15 downto 0));
            case s_oc(1 downto 0) is
                when "00"   => s_xar <= v_r;
                               s_xai <= v_i;
                when "01"   => s_xar <= shift_right(v_r, 1);
                               s_xai <= shift_right(v_i, 1);
                when "10"   => s_xar <= shift_right(v_r, 2);
                               s_xai <= shift_right(v_i, 2);
                when others => s_xar <= shift_right(v_r, 3);
                               s_xai <= shift_right(v_i, 3);
            end case;

            -- c35: >> 4 more for the top four octaves, held to seven bits
            if s_oc2 = '1' then
                v_xa := shift_right(s_xar, 4);
            else
                v_xa := s_xar;
            end if;
            if v_xa(15 downto 6) = "0000000000" or v_xa(15 downto 6) = "1111111111" then
                s_nr35 <= v_xa(6 downto 0);
            elsif v_xa(15) = '0' then
                s_nr35 <= to_signed(63, 7);
            else
                s_nr35 <= to_signed(-64, 7);
            end if;
            if s_oc2 = '1' then
                v_xa := shift_right(s_xai, 4);
            else
                v_xa := s_xai;
            end if;
            if v_xa(15 downto 6) = "0000000000" or v_xa(15 downto 6) = "1111111111" then
                s_ni35 <= v_xa(6 downto 0);
            elsif v_xa(15) = '0' then
                s_ni35 <= to_signed(63, 7);
            else
                s_ni35 <= to_signed(-64, 7);
            end if;
            s_low35 <= s_low34;

            -- c36: the ROM word in fabric
            s_ry <= unsigned(s_romq(15 downto 7));
            if s_low35 = '1' then
                s_rsc <= (others => '0');
            else
                s_rsc <= unsigned(s_romq(6 downto 0));
            end if;
            s_nr36 <= s_nr35;
            s_ni36 <= s_ni35;

            -- c37: half x chroma scale, in two parts
            s_par <= f_mul(s_nr36, s_rsc(3 downto 0));
            s_pbr <= f_mul(s_nr36, s_rsc(6 downto 4));
            s_pai <= f_mul(s_ni36, s_rsc(3 downto 0));
            s_pbi <= f_mul(s_ni36, s_rsc(6 downto 4));
            s_y37 <= s_ry;

            -- c38: (product + 4) >> 3
            v_b14 := s_pbr & "0100";
            v_c   := resize(s_par, 15) + resize(v_b14, 15);
            s_c38r <= v_c(12 downto 3);
            v_b14 := s_pbi & "0100";
            v_c   := resize(s_pai, 15) + resize(v_b14, 15);
            s_c38i <= v_c(12 downto 3);
            s_y38 <= s_y37;

            -- c39: compose (Ink: the light is dark on a pale ground); black / neutral outside the line
            if s_av(38) = '1' then
                if s_sw(3) = '1' then
                    s_yy <= to_unsigned(896, 10) - (s_y38 & '0');
                else
                    s_yy <= s_y38 & '0';
                end if;
                s_uu <= unsigned((not s_c38r(9)) & s_c38r(8 downto 0));
                s_vv <= unsigned((not s_c38i(9)) & s_c38i(8 downto 0));
            else
                s_yy <= to_unsigned(64, 10);
                s_uu <= to_unsigned(512, 10);
                s_vv <= to_unsigned(512, 10);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: [1 2 1] / 4 on Y (c41, then six clocks to wait for the chroma),
    -- [1 2 2 2 2 2 2 2 1] / 16 on U and V as sums of two, four, eight (c47)
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s : unsigned(11 downto 0);
        variable v_t : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            s_w1 <= s_yy;
            s_w2 <= s_w1;
            v_s  := resize(s_yy, 12) + resize(s_w1 & '0', 12) + resize(s_w2, 12) + 2;
            s_fy(41) <= v_s(11 downto 2);
            for i in 42 to 47 loop
                s_fy(i) <= s_fy(i - 1);
            end loop;

            s_udl  <= s_uu;
            s_ua2  <= resize(s_uu, 11) + resize(s_udl, 11);
            s_ua2a <= s_ua2;
            s_ua2b <= s_ua2a;
            s_ua4  <= resize(s_ua2, 12) + resize(s_ua2b, 12);
            s_ua4d(1) <= s_ua4;
            s_vdl  <= s_vv;
            s_va2  <= resize(s_vv, 11) + resize(s_vdl, 11);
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

            -- syncs: ring out t50
            s_syo <= s_rs_q(2 downto 0);

            -- c48 = t52: gate. The chroma made from R (fed by the V input) leaves on V, the one from I on U,
            -- so the picture's colours come out as they went in whichever way round the hardware has them.
            if s_av(47) = '1' then
                s_out.y <= std_logic_vector(s_fy(47));
                s_out.u <= std_logic_vector(s_fv);
                s_out.v <= std_logic_vector(s_fu);
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(47);
            s_out.field_n <= s_syo(2);
            s_out.vsync_n <= s_syo(1);
            s_out.hsync_n <= s_syo(0);
        end if;
    end process;

    data_out <= s_out;

    ---------------------------------------------------------------------------
    -- Controls: taken once a field in vertical blanking, one small step a clock;
    -- the line's hue and the rounding's turn move on at the end of every line
    ---------------------------------------------------------------------------
    p_fld : process(clk)
        variable v_k   : unsigned(9 downto 0);
        variable v_t   : unsigned(5 downto 0);
        variable v_t5  : unsigned(8 downto 0);
        variable v_f7  : signed(6 downto 0);
        variable v_th3 : unsigned(7 downto 0);
        variable v_z   : unsigned(2 downto 0);
        variable v_c   : unsigned(3 downto 0);
        variable v_k3  : unsigned(8 downto 0);
        variable v_st  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            s_sq <= s_sq(3 downto 1) & s_fld;

            -- step 0: the controls (each knob holds still against converter noise)
            if s_fld = '1' then
                v_k := unsigned(registers_in(0));
                if f_move(v_k, s_h1) then s_h1 <= v_k; end if;
                v_k := unsigned(registers_in(1));
                if f_move(v_k, s_h2) then s_h2 <= v_k; end if;
                v_k := unsigned(registers_in(2));
                if f_move(v_k, s_h3) then s_h3 <= v_k; end if;
                v_k := unsigned(registers_in(3));
                if f_move(v_k, s_h4) then s_h4 <= v_k; end if;
                v_k := unsigned(registers_in(4));
                if f_move(v_k, s_h5) then s_h5 <= v_k; end if;
                v_k := unsigned(registers_in(5));
                if f_move(v_k, s_h6) then s_h6 <= v_k; end if;
                v_k := unsigned(registers_in(7));
                if f_move(v_k, s_h12) then s_h12 <= v_k; end if;
                s_sw <= registers_in(6)(4 downto 0);
                if s_slow = '1' then
                    s_fc <= s_fc + 2;
                else
                    s_fc <= s_fc + 1;
                end if;
            end if;

            -- step 1: Feed as two thresholds, Camera, the Spread zone, Reach, Threads, Spin
            if s_sq(1) = '1' then
                v_t   := not s_h1(9 downto 4);
                s_thr <= resize(v_t(5 downto 2), 5) + 1;
                v_t5  := resize(v_t & "00", 9) + resize(v_t, 9);
                s_thb16 <= to_unsigned(76, 8) + resize(v_t5(8 downto 1), 8);
                s_cam <= resize(s_h6(9 downto 6), 5) + 1;
                s_z5m <= resize(s_h2 & "00", 13) + resize(s_h2, 13);             -- Spread x 5
                v_f7  := signed(resize(s_cfo, 7)) - signed(resize(s_h12(9 downto 5), 7));
                if v_f7(6) = '1' then
                    s_f <= (others => '0');
                elsif v_f7(5) = '1' then
                    s_f <= (others => '1');
                else
                    s_f <= unsigned(v_f7(4 downto 0));
                end if;
                if s_h12(9 downto 5) = "11111" then
                    s_nodec <= '1';
                else
                    s_nodec <= '0';
                end if;
                s_kk1 <= resize(s_h3(9 downto 6), 5) + 1;
                if s_h3(9 downto 6) = "0000" then
                    s_koff <= '1';
                else
                    s_koff <= '0';
                end if;
                s_k4q <= s_h4(9 downto 3);
            end if;

            -- step 2
            if s_sq(2) = '1' then
                -- the Edges threshold and Spin's step a line, x what a line is worth
                v_th3 := resize(s_thr & '0', 8) + resize(s_thr, 8);
                v_k3  := resize(s_k4q & '0', 9) + resize(s_k4q, 9);
                case s_a2c is
                    when "00"   => s_thre <= resize(s_thr, 8);
                                   v_st   := resize(s_k4q & "000", 12);
                    when "01"   => s_thre <= resize(v_th3(7 downto 1), 8);
                                   v_st   := resize(v_k3 & "00", 12);
                    when "10"   => s_thre <= resize(s_thr & '0', 8);
                                   v_st   := resize(s_k4q & "0000", 12);
                    when others => s_thre <= resize(s_thr & "00", 8);
                                   v_st   := s_k4q & "00000";
                end case;
                if s_k4q(6 downto 1) = "000000" then
                    s_rinc <= (others => '0');
                else
                    s_rinc <= v_st;
                    -- the bands also walk down the screen
                    if s_slow = '1' then
                        s_sph <= s_sph - resize(s_k4q & "00000", 16);
                    else
                        s_sph <= s_sph - resize(s_k4q & "0000", 16);
                    end if;
                end if;

                -- Reach: gm = 4 + f(1..0), gs = 12 - f / 4
                s_gmf <= std_logic_vector(s_f(1 downto 0));
                s_fsf <= not std_logic_vector(s_f(4 downto 2));
                if s_nodec = '0' and s_f(4 downto 2) >= 5 then
                    s_use1 <= '1';
                else
                    s_use1 <= '0';
                end if;
                if s_nodec = '0' and s_f(4 downto 2) = 7 then
                    s_use2 <= '1';
                else
                    s_use2 <= '0';
                end if;

                -- Spread: zone 0 is off, zones 1 .. 4 give code zone + the timing's offset
                v_z := s_z5m(12 downto 10);
                v_c := resize(v_z, 4) + resize(s_soff, 4);
                if v_z = 0 then
                    s_str <= "00"; s_rch <= "00";
                else
                    case v_c(2 downto 0) is
                        when "001"  => s_str <= "01"; s_rch <= "00";    -- reach 1, 1/16
                        when "010"  => s_str <= "10"; s_rch <= "00";    -- reach 1, 1/8
                        when "011"  => s_str <= "11"; s_rch <= "00";    -- reach 1, 1/4
                        when "100"  => s_str <= "10"; s_rch <= "01";    -- reach 2, 1/8
                        when "101"  => s_str <= "11"; s_rch <= "01";    -- reach 2, 1/4
                        when "110"  => s_str <= "10"; s_rch <= "10";    -- reach 4, 1/8
                        when others => s_str <= "11"; s_rch <= "10";    -- reach 4, 1/4
                    end case;
                end if;

                if s_sw(2) = '0' then
                    s_lean <= "00";
                elsif s_two = '1' then
                    s_lean <= "10";
                else
                    s_lean <= "01";
                end if;
                if s_sw(0) = '1' then
                    s_bshq <= s_bsh;
                else
                    s_bshq <= "00";
                end if;
            end if;

            -- step 3: the hue of the field's first line (+ half a 45-degree step: the shear has no zero)
            if s_sq(3) = '1' then
                s_hue0 <= (s_h5 & "000000") + s_sph + 4096;
            end if;

            -- step 4, and every line's end
            if s_sq(4) = '1' then
                s_hrow <= s_hue0;
                s_alt  <= '0';
            elsif s_le = '1' then
                s_hrow <= s_hrow + resize(s_rinc, 16);
                s_alt  <= not s_alt;
            end if;
        end if;
    end process;

end architecture;
