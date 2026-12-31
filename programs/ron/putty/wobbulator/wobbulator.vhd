-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Wobbulator
-- Author:              czartroniks
--
-- The picture on an old television tube, and somebody holds magnets to it. Two waves push the beam up and down and from side to side, and the lines it draws,
-- thicker where the picture is light, show how it bends. The slider curls the whole raster from a sheet into a fan, a ring, and at last a ring in the middle of the screen.
--
-- Engine:
--   picture  stored whole at 128 x 128 points (4 bits, sharpened, dithered; colour 64 x 32), read anywhere, straight lines in between
--   curl     the raster lies on a circle whose middle is far below a flat picture and in the middle of a closed ring. For every 16th pixel a small unit (CORDIC: 15 turns by
--            fixed angles, one a clock) finds how far the pixel lies from that middle and how far round, straight in points of the picture: the table r_kn holds its angles times
--            the radius. In between straight lines, as running sums. Further copies of the two sums run where the pipeline needs them again
--   waves    two sines by turns up and down (the wave and its fine ripple), two from side to side
--   magnet   fixed to the glass: a bell across from block RAM times the bell down from the processor
--   beam     lines whose thickness follows the brightness, their mean where they crowd; coloured by the phosphor
--
-- Latency: 56 clocks in every mode. processing_delay_clks = 56.
--
-- Controls:
--   registers_in(0)     K1  Side Wave     how far the lines are pushed to the sides, in long S-curves
--   registers_in(1)     K2  Speed         how fast the waves run
--   registers_in(2)     K3  Upright Wave  how far they are pushed up and down
--   registers_in(3)     K4  Phosphor      colour of the tube. At 0 a colour tube, then once round the wheel
--   registers_in(4)     K5  Beam Lines    from no lines at all, through many fine ones, to a few thick ones
--   registers_in(5)     K6  Camera        strength of the camera over the printed test sheet
--   registers_in(6)(0)  S7  Turn          Still / Turning: the whole raster turns
--   registers_in(6)(1)  S8  Magnet        Off / On: a magnet wanders over the tube and drags the picture round
--   registers_in(6)(2)  S9  Ripple        Off / On: a second wave, three times as fine
--   registers_in(6)(3)  S10 Raster        Endless / Edges: the picture goes on in mirror images, or the raster ends and the dark tube shows
--   registers_in(6)(4)  S11 Source        Video / Osc: the test sheet alone
--   registers_in(7)     P12 Curl          from a flat sheet through a fan to a closed ring of two mirrored pictures
--   registers_in(8)     timing ID (3 downto 0)
--
-- This file is written by a small compiler (programs/ron/putty/_tools): the pixel pipeline (signals n_*, one register a clock; _dN = N clocks
-- later) from a list of formulas, the table r_cm from the program of the little processor, which is printed in front of it.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture wobbulator of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 56;
    constant C_T  : natural := 52;    -- the pipeline's last clock
    constant C_TW : natural := 6;    -- where the picture goes into the stores
    constant C_CM : natural := 1024;

    -- a number brought to n bits: sign kept / zeros in front / a processor word shifted up by sh bits
    function f_sx(a : unsigned; n : natural) return unsigned is
        variable v : unsigned(a'length - 1 downto 0);
        variable r : unsigned(n - 1 downto 0);
    begin
        v := a;
        for i in 0 to n - 1 loop
            if i < a'length then r(i) := v(i); else r(i) := v(a'length - 1); end if;
        end loop;
        return r;
    end function;
    function f_zx(a : unsigned; n : natural) return unsigned is
        variable v : unsigned(a'length - 1 downto 0);
        variable r : unsigned(n - 1 downto 0);
    begin
        v := a;
        for i in 0 to n - 1 loop
            if i < a'length then r(i) := v(i); else r(i) := '0'; end if;
        end loop;
        return r;
    end function;
    function f_put(a : unsigned; n : natural; sh : natural) return unsigned is
        variable v : unsigned(a'length - 1 downto 0);
        variable r : unsigned(n - 1 downto 0);
    begin
        v := a;
        for i in 0 to n - 1 loop
            if i < sh then r(i) := '0';
            elsif i - sh < a'length then r(i) := v(i - sh);
            else r(i) := v(a'length - 1); end if;
        end loop;
        return r;
    end function;
    -- a x g, a row of adders for each bit of g (sa, sg: signed); n bits of the product
    function f_row(a : unsigned; sa : std_logic; g : unsigned; sg : std_logic; n : natural) return unsigned is
        constant m : natural := g'length;
        constant k : natural := a'length + 2 - boolean'pos(sa = '1');          -- room for twice a
        variable av, gv : unsigned(a'length - 1 downto 0);
        variable gg  : unsigned(m - 1 downto 0);
        variable aa, acc, sh : signed(k - 1 downto 0);
        variable p   : signed(k + m - 2 downto 0);
    begin
        av := a;
        gg := g;
        aa := signed(f_sx((sa and av(a'length - 1)) & av, k));
        acc := (others => '0');
        if gg(0) = '1' then
            if m = 1 and sg = '1' then acc := -aa; else acc := aa; end if;
        end if;
        for i in 1 to m - 1 loop
            p(i - 1) := acc(0);
            sh := shift_right(acc, 1);
            if gg(i) = '1' then
                if i = m - 1 and sg = '1' then acc := sh - aa; else acc := sh + aa; end if;
            else
                acc := sh;
            end if;
        end loop;
        p(k + m - 2 downto m - 1) := acc;
        return f_sx(unsigned(p), n);
    end function;

    -- timing class: 0 = 1080p, 1 = 1080i, 2 = 720p, 3 = 480p, 4 = 480i, 5 = 576p, 6 = 576i; length of a field in 1/40 of 1/60 s
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_cls  : unsigned(2 downto 0) := (others => '0');
    signal s_sd, s_md : std_logic := '0';
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_fs   : unsigned(6 downto 0) := to_unsigned(40, 7);

    -- the program's own picture window: its start keeps the parity hsync -> start that the source usually has (vote), its width is fixed
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel  : std_logic := '0';
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');
    signal p_av   : std_logic_vector(0 to C_T + 1) := (others => '0');  -- p_av(t): the pixel at time t of the pipeline lies in the picture
    signal p_ax   : std_logic_vector(3 to C_T) := (others => '0');      -- the same with two more pixels on either side
    signal p_axq  : std_logic := '0';

    -- input: brightness 8 bits (black = 0), colour as one stream (even pixels Cr, odd pixels Cb, signed)
    signal i1_y, i1_u, i1_v : unsigned(9 downto 0) := (others => '0');
    signal i2_y, i2_u, i2_v : unsigned(7 downto 0) := (others => '0');
    signal i3_y, i3_c : unsigned(7 downto 0) := (others => '0');
    signal i_par  : std_logic := '0';
    signal i1_s   : std_logic_vector(2 downto 0) := (others => '0');

    -- the syncs: every edge waits on a counter of its own (the same edge of a sync never comes twice within the latency). field_n is not used by the
    -- encoders and goes straight through
    type t_ec is array (0 to 3) of std_logic_vector(7 downto 0);
    signal e_c    : t_ec := (others => (others => '0'));                   -- 0, 1: hsync, vsync going down; 2, 3: going up
    signal e_p    : std_logic_vector(3 downto 0) := (others => '0');
    signal i2_s   : std_logic_vector(1 downto 0) := (others => '1');
    signal s_syo  : std_logic_vector(2 downto 0) := (others => '1');

    -- vertical blanking = no picture for 1024 clocks
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld, s_tick : std_logic := '0';
    signal s_lp   : unsigned(0 downto 0) := "0";                         -- odd line

    -- The processor's program (Python's way of writing; a * b = a b / 32768; it runs once in vertical blanking, then once a line):
    --| lpt = [128, 256, 192, 288, 576, 240, 480]
    --| x0t = [28800, 28800, 28800, 16200, 16200, 16200, 16200]
    --| i = tc
    --| lp = lpt[i]
    --| x0 = x0t[i]
    --| cam = 0
    --| if s11 >= 0:
    --|     cam = ((k6 >> 1) + 400) >> 10
    --| sht = sht - (fs >> 6)
    --| srt = srt - (fs >> 9)
    --|
    --| XA = [-15352, -15352, -15348, -11504, -11504, -11504, -11504]
    --| KS = [4096, 4096, 6144, 8192, 8192, 8192, 8192]
    --| AT = [25736, 30386, 32110, 32597, 16363, 8189, 4096, 2048]
    --| TY = [77, 227, 150, 179, 29, 106, 77]
    --| TR = [124, 21, -107, -124, -21, 107, 124]
    --| TB = [-43, -124, -85, 43, 124, 85, -43]
    --| xa = XA[i]
    --| ks = KS[i]
    --| g1 = g1 + ((k1 - g1) >> 2)
    --| g3 = g3 + ((k3 - g3) >> 2)
    --| g4 = g4 + ((k4 - g4) >> 2)
    --| g5 = g5 + ((k5 - g5) >> 2)
    --| g12 = g12 + ((p12 - g12) >> 2)
    --| # e: how far the raster is curled (1 = a closed ring), s: how far the ring's middle still lies off the screen's
    --| e = ease(min(g12 * 1.041 + max(g12 - 16384, 0) * 0.88, 32767)) * 0.98138 + 610
    --| s = 32767 - ease(min(max(g12 - 24552, 0) * 3.99, 32767))
    --| # pk: a point across in 1/15 units (narrower in SD, but for the closed ring), fk = 1/2 / pk
    --| pk = 32767
    --| fk = 16384
    --| if i >= 3:
    --|     pk = 24576 + (e >> 2)
    --|     fk = 21845 - e * 0.1667
    --| # the waves: how strong, how many, how far they have run. gy: the picture is squeezed a little, so that less of its mirror images shows
    --| z = g3 * g3
    --| q = z * 0.00695 + 2
    --| if s9 < 0:
    --|     bb = q * 256 + 57
    --| else:
    --|     bb = q * 256
    --| gy = 32767
    --| if s10 >= 0:
    --|     z = z * 0.2444 + 67
    --|     gy = 32767 - z + ((z * e) >> 1)
    --| qh = (gy >> 1) + (gy * e) * 0.0319
    --| q = ((g1 * g1) * 0.00976 + 4) * fk
    --| cd = q * 256 + q * 0.35
    --| z = 17203 + (g1 >> 2)
    --| q = (z + (28672 - z) * e) * pk
    --| nw = q + 64
    --| zz = raw(q * 3.969)
    --| r = ((k2 * k2) * 0.0840 + 139) * fs
    --| pa = raw(pa + r * 0.8)
    --| pb = raw(pb + r * 1.7)
    --| pc = raw(pc + r)
    --| pd = raw(pd + r * 1.6)
    --| a1 = raw(0 - pa - zz)
    --| a2 = raw(0 - pb - zz - zz - zz)
    --| a3 = pc
    --| a4 = raw(0 - pd)
    --| # the magnet, out of reach when it is off
    --| m1 = raw(m1 + fs * 0.00952)
    --| m2 = raw(m2 + fs * 0.00729)
    --| q = 1500
    --| if s8 < 0:
    --|     q = xa * 0.125 - ks * 0.000977 - sin(m1) * 0.03784
    --| mx = q
    --| my = sin(raw(m2 + 16384)) * 0.3125
    --| f1 = fk * 0.02224
    --| f2 = fk * 0.002264
    --| th = raw(th + fs * 0.003925)
    --| if s7 >= 0:
    --|     th = 0
    --| # the ring: rv its radius (1/8 points down, 1/16 when it is well curled), ru the radius for the angle (1/8, 1/32 points across), kq: points a unit, less what the turning adds
    --| i = 0
    --| kq = qh * KA
    --| q = qh * 0.07074
    --| z = 1304
    --| m = 9949
    --| if e < 2048:
    --|     i = 4
    --|     kq = qh * KB
    --|     q = q >> 1
    --|     z = 326
    --|     m = 32683
    --| rv = div(q, e)
    --| ru = div(z, e * pk)
    --| ar = (rv * m) * s
    --| rc = raw(rv * 4 + 4064)
    --| if i > 0:
    --|     rc = raw(rc + rv * 4)
    --| cl = i >> 2
    --| fl = cl
    --| qc = sin(raw(th + 16384)) * kq
    --| qs = sin(th) * kq
    --| cq = qc >> 2
    --| ax = (xa * qs) >> 1
    --| bx = (xa * qc) * 2
    --| sb = qc * ks
    --| sa = 0 - qs * ks
    --| # the angles of its steps, times the radius
    --| n = 15
    --| j = 0
    --| while j < 15:
    --|     q = i
    --|     if i < 8:
    --|         q = AT[i]
    --|     else:
    --|         q = w2 >> 1
    --|     w2 = q
    --|     c = ru * q
    --|     if i < 3:
    --|         q = i
    --|         while q < 3:
    --|             c = raw(c + c)
    --|             q = q + 1
    --|     if cl > 0:
    --|         c = raw(c * 4)
    --|     cn_a = n
    --|     cn_d = c
    --|     n = j
    --|     j = j + 1
    --|     i = i + 1
    --| # the lines
    --| z = min(320 - lp * 0.417, 230)
    --| q = z - g5 * (z - 38)
    --| nn = q
    --| sl = div(1, (q * 128) * (lp * 32))
    --| m = 32767
    --| if g5 < 12600:
    --|     m = g5 * 2.6
    --| gp = (32767 - m) * 0.0018
    --| gq = (m * (19333 + (g5 >> 3))) >> 9
    --| fg2 = 0
    --| if s10 < 0:
    --|     fg2 = 1
    --|     if e < 31784:
    --|         fg2 = 3
    --| # the phosphor's colour
    --| kr = 0
    --| kb = 0
    --| if g4 >= 655:
    --|     fg2 = fg2 + 4
    --|     q = g4 * 0.1874
    --|     j = q >> 10
    --|     q = raw(q * 32)
    --|     if q < 0:
    --|         q = raw(q - 32768)
    --|     m = j + 1
    --|     z = TY[j]
    --|     ky = (z + (TY[m] - z) * q) * 0.4276
    --|     z = TR[j]
    --|     kr = (z + (TR[m] - z) * q) * 0.357
    --|     z = TB[j]
    --|     kb = (z + (TB[m] - z) * q) * 0.357
    --| fg = fg2
    --| y = (lp >> 3) - 17280
    --| while True:
    --|     a9 = ax + y * cq
    --|     b9 = bx - y * qs
    --|     w = 0
    --|     z = 0
    --|     q = y - my
    --|     if abs(q) < 16190:
    --|         w = q * 2.0237
    --|         z = 32767 - w * w
    --|         z = z * z
    --|         z = z * z
    --|         w = w * z
    --|     v1 = w * f1
    --|     v2 = z * f2
    --|     v3 = z * 0.00494
    --|     v4 = w * 0.00805
    --|     sqv = y * y + x0 + srt
    --|     wait()
    --|     rg_c = rc
    --|     rg_a = ar + ar + ar + ar - a9
    --|     rg_b = b9
    --|     sy = y
    --|     sh = y + sht
    --|     sq = sqv
    --|     c1 = v1
    --|     c2 = v2
    --|     c3 = v3
    --|     c4 = v4
    --|     y = y + (lp >> 2)
    --| def ease(a):
    --|     return ((a * a) * (24574 - (a >> 1))) << 2
    --| def div(a, b):
    --|     q = 0
    --|     i = 15
    --|     while i > 0:
    --|         q = q + q
    --|         t = a + a - b
    --|         if t >= 0:
    --|             a = t
    --|             q = q + 1
    --|         else:
    --|             a = a + a
    --|         i = i - 1
    --|     return q
    --|
    --| def sin(p):
    --|     if p >= 16384:
    --|         p = 32767 - p
    --|     elif p < -16384:
    --|         p = -32768 - p
    --|     p = p + p
    --|     q = p * p
    --|     r = 25724 - (10539 - q * 0.036355) * q
    --|     return (p * r) << 1

    -- the processor (program below as a listing; one memory for program and numbers)
    type t_cm is array (0 to C_CM - 1) of std_logic_vector(15 downto 0);
    signal r_cm   : t_cm := (
        x"080D", x"83C7", x"8803", x"07F8", x"83CF", x"07F0", x"83D7", x"035B",  -- 000
        x"880A", x"080C", x"D010", x"0805", x"435C", x"135D", x"435E", x"880A",  -- 008
        x"0807", x"435F", x"83E7", x"03EF", x"33E7", x"83EF", x"0807", x"4360",  -- 016
        x"83E7", x"03F7", x"33E7", x"83F7", x"03C7", x"8803", x"07E8", x"83FF",  -- 024
        x"07E0", x"8318", x"0800", x"3319", x"4361", x"1319", x"8319", x"0802",  -- 032
        x"331A", x"4361", x"131A", x"831A", x"0803", x"331B", x"4361", x"131B",  -- 040
        x"831B", x"0804", x"331C", x"4361", x"131C", x"831C", x"0806", x"331D",  -- 048
        x"4361", x"131D", x"831D", x"335C", x"E03E", x"035B", x"4362", x"83E7",  -- 056
        x"031D", x"4363", x"131D", x"13E7", x"3364", x"D047", x"035B", x"1364",  -- 064
        x"831F", x"0365", x"82DB", x"C2D0", x"4366", x"1367", x"8320", x"031D",  -- 072
        x"3368", x"E053", x"035B", x"83E7", x"4369", x"13E7", x"1810", x"3364",  -- 080
        x"D05A", x"035B", x"1364", x"831F", x"036A", x"82DB", x"C2D0", x"8321",  -- 088
        x"0364", x"3321", x"8322", x"0364", x"8323", x"035C", x"8324", x"03C7",  -- 096
        x"336B", x"D074", x"0320", x"4361", x"136C", x"8323", x"0320", x"436D",  -- 104
        x"83E7", x"036E", x"33E7", x"8324", x"031A", x"431A", x"8325", x"436F",  -- 112
        x"1370", x"8326", x"080A", x"E088", x"0326", x"1810", x"1810", x"1810",  -- 120
        x"1810", x"1810", x"1810", x"1810", x"1810", x"1371", x"8824", x"C092",  -- 128
        x"0326", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 136
        x"1810", x"8824", x"0364", x"8327", x"080B", x"D0A1", x"0325", x"4372",  -- 144
        x"1373", x"8325", x"4320", x"435C", x"83E7", x"0364", x"3325", x"13E7",  -- 152
        x"8327", x"0327", x"4320", x"4374", x"83E7", x"0327", x"435C", x"13E7",  -- 160
        x"8328", x"0319", x"4319", x"4375", x"1376", x"4324", x"8326", x"4377",  -- 168
        x"83E7", x"0326", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 176
        x"1810", x"1810", x"13E7", x"8842", x"0319", x"4361", x"1378", x"8325",  -- 184
        x"0379", x"3325", x"4320", x"1325", x"4323", x"8326", x"1360", x"8828",  -- 192
        x"0326", x"437A", x"1326", x"1810", x"83E7", x"03E7", x"8329", x"0801",  -- 200
        x"4801", x"437B", x"137C", x"4807", x"832A", x"437D", x"132B", x"83E7",  -- 208
        x"03E7", x"832B", x"032A", x"437E", x"132A", x"132C", x"83E7", x"03E7",  -- 216
        x"832C", x"032D", x"132A", x"83E7", x"03E7", x"832D", x"032A", x"437F",  -- 224
        x"132A", x"132E", x"83E7", x"03E7", x"832E", x"035B", x"332B", x"3329",  -- 232
        x"83E7", x"03E7", x"8844", x"035B", x"332C", x"3329", x"3329", x"3329",  -- 240
        x"83E7", x"03E7", x"8882", x"032D", x"8901", x"035B", x"332E", x"83E7",  -- 248
        x"03E7", x"8830", x"0807", x"4380", x"132F", x"83E7", x"03E7", x"832F",  -- 256
        x"0807", x"4381", x"1330", x"83E7", x"03E7", x"8330", x"0382", x"8326",  -- 264
        x"0809", x"E121", x"032F", x"8331", x"0383", x"82FA", x"C2DC", x"4384",  -- 272
        x"83E7", x"0318", x"435E", x"831E", x"03FF", x"4385", x"331E", x"33E7",  -- 280
        x"8326", x"0326", x"8848", x"0330", x"135C", x"83E7", x"03E7", x"8331",  -- 288
        x"0386", x"82FA", x"C2DC", x"4387", x"8332", x"0324", x"4388", x"8333",  -- 296
        x"0324", x"4389", x"8334", x"0807", x"438A", x"1335", x"83E7", x"03E7",  -- 304
        x"8335", x"0808", x"D13D", x"035B", x"8335", x"035B", x"83C7", x"0328",  -- 312
        x"438B", x"8336", x"0328", x"438C", x"8326", x"038D", x"8325", x"038E",  -- 320
        x"8337", x"0320", x"338F", x"E158", x"0376", x"83C7", x"0328", x"4390",  -- 328
        x"8336", x"0326", x"435C", x"8326", x"0391", x"8325", x"0392", x"8337",  -- 336
        x"0326", x"8338", x"0320", x"8339", x"0393", x"8317", x"C2FB", x"833A",  -- 344
        x"0325", x"83E7", x"0320", x"4323", x"8339", x"03E7", x"8338", x"0394",  -- 352
        x"8317", x"C2FB", x"833B", x"033A", x"4337", x"4322", x"833C", x"033A",  -- 360
        x"1810", x"1810", x"1395", x"83E7", x"03E7", x"833D", x"035B", x"33C7",  -- 368
        x"E180", x"033A", x"1810", x"1810", x"133D", x"83E7", x"03E7", x"833D",  -- 376
        x"03C7", x"4361", x"833E", x"8812", x"0335", x"135C", x"83E7", x"03E7",  -- 384
        x"8331", x"0396", x"82FA", x"C2DC", x"4336", x"833F", x"0335", x"8331",  -- 392
        x"0397", x"82FA", x"C2DC", x"4336", x"8340", x"033F", x"4361", x"8341",  -- 400
        x"03FF", x"4340", x"435C", x"8342", x"03FF", x"433F", x"1810", x"8343",  -- 408
        x"033F", x"4318", x"880C", x"0340", x"4318", x"83E7", x"035B", x"33E7",  -- 416
        x"8811", x"0398", x"8344", x"035B", x"8345", x"0345", x"3398", x"E1E7",  -- 424
        x"03C7", x"8326", x"3399", x"E1B9", x"03C7", x"8803", x"07D8", x"8326",  -- 432
        x"C1BC", x"0346", x"435C", x"8326", x"0326", x"8346", x"033B", x"4326",  -- 440
        x"8347", x"03C7", x"336B", x"E1D2", x"03C7", x"8326", x"0326", x"336B",  -- 448
        x"E1D2", x"0347", x"1347", x"83E7", x"03E7", x"8347", x"0326", x"139A",  -- 456
        x"8326", x"C1C6", x"035B", x"333E", x"E1DB", x"0347", x"1810", x"1810",  -- 464
        x"83E7", x"03E7", x"8347", x"0344", x"8841", x"0347", x"8818", x"0345",  -- 472
        x"8344", x"139A", x"8345", x"03C7", x"139A", x"83C7", x"C1AD", x"03CF",  -- 480
        x"439B", x"83E7", x"0375", x"33E7", x"339C", x"D1EF", x"035B", x"139C",  -- 488
        x"8325", x"339D", x"431C", x"83E7", x"0325", x"33E7", x"8326", x"8904",  -- 496
        x"039A", x"83E7", x"03CF", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 504
        x"831E", x"0326", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 512
        x"1810", x"431E", x"8339", x"03E7", x"8338", x"039E", x"8317", x"C2FB",  -- 520
        x"8860", x"0364", x"8337", x"031C", x"339F", x"E21B", x"031C", x"43A0",  -- 528
        x"131C", x"1810", x"8337", x"0364", x"3337", x"43A1", x"8890", x"031C",  -- 536
        x"4385", x"13A2", x"4337", x"4360", x"8908", x"035B", x"8348", x"080B",  -- 544
        x"E230", x"039A", x"8348", x"0320", x"33A3", x"E230", x"036B", x"8348",  -- 552
        x"035B", x"88C0", x"8910", x"031B", x"33A4", x"D273", x"0348", x"1376",  -- 560
        x"8348", x"031B", x"43A5", x"8326", x"435E", x"8345", x"0326", x"1810",  -- 568
        x"1810", x"1810", x"1810", x"1810", x"83E7", x"03E7", x"8326", x"E24C",  -- 576
        x"33A6", x"83E7", x"03E7", x"8326", x"0345", x"139A", x"8337", x"0345",  -- 584
        x"8803", x"07D0", x"8325", x"0337", x"8803", x"07D0", x"3325", x"4326",  -- 592
        x"1325", x"43A7", x"88A0", x"0345", x"8803", x"07C8", x"8325", x"0337",  -- 600
        x"8803", x"07C8", x"3325", x"4326", x"1325", x"43A8", x"88C0", x"0345",  -- 608
        x"8803", x"07C0", x"8325", x"0337", x"8803", x"07C0", x"3325", x"4326",  -- 616
        x"1325", x"43A8", x"8910", x"0348", x"8881", x"03CF", x"4385", x"33A9",  -- 624
        x"8349", x"0349", x"4341", x"1342", x"834A", x"0349", x"4340", x"83E7",  -- 632
        x"0343", x"33E7", x"834B", x"035B", x"834C", x"8325", x"0349", x"3332",  -- 640
        x"8326", x"E28D", x"83E7", x"035B", x"33E7", x"33AA", x"E2A0", x"0326",  -- 648
        x"43AB", x"1326", x"1810", x"834C", x"434C", x"83E7", x"0364", x"33E7",  -- 656
        x"8325", x"4325", x"8325", x"4325", x"8325", x"034C", x"4325", x"834C",  -- 664
        x"034C", x"4333", x"834D", x"0325", x"4334", x"834E", x"0325", x"43AC",  -- 672
        x"834F", x"034C", x"43AD", x"8350", x"0349", x"4349", x"13D7", x"13F7",  -- 680
        x"8351", x"A000", x"033D", x"8814", x"033C", x"133C", x"133C", x"133C",  -- 688
        x"334A", x"8821", x"034B", x"8822", x"0349", x"8806", x"13EF", x"8805",  -- 696
        x"0351", x"8809", x"034D", x"8902", x"034E", x"8888", x"034F", x"8850",  -- 704
        x"0350", x"8884", x"03CF", x"4361", x"1349", x"8349", x"C279", x"C2CF",  -- 712
        x"031F", x"435C", x"8352", x"03AE", x"3352", x"8353", x"031F", x"431F",  -- 720
        x"4353", x"1810", x"1810", x"C2D0", x"0331", x"335C", x"D2E3", x"0364",  -- 728
        x"3331", x"8331", x"C2E9", x"0331", x"33AF", x"E2E9", x"03A6", x"3331",  -- 736
        x"8331", x"0331", x"1331", x"8331", x"4331", x"8354", x"43B0", x"8355",  -- 744
        x"03B1", x"3355", x"4354", x"8356", x"03B2", x"3356", x"8357", x"0331",  -- 752
        x"4357", x"1810", x"C2DC", x"035B", x"8358", x"0398", x"8359", x"035B",  -- 760
        x"3359", x"E316", x"0358", x"1358", x"8358", x"0338", x"1338", x"3339",  -- 768
        x"835A", x"D30F", x"8338", x"0358", x"139A", x"8358", x"C312", x"0338",  -- 776
        x"1338", x"8338", x"0359", x"339A", x"8359", x"C2FF", x"0358", x"C2FB",  -- 784
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 792
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 800
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 808
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 816
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 824
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 832
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 840
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 848
        x"0000", x"0000", x"0000", x"0000", x"4000", x"0190", x"0020", x"0200",  -- 856
        x"0040", x"2000", x"70A4", x"053F", x"7FFF", x"C04C", x"7D9E", x"0262",  -- 864
        x"5FE8", x"7F5C", x"C05F", x"0003", x"6000", x"1556", x"5555", x"00E4",  -- 872
        x"0002", x"0039", x"1F48", x"0043", x"0415", x"0140", x"0004", x"2CCD",  -- 880
        x"4333", x"7000", x"7E04", x"0AC1", x"008B", x"6666", x"599A", x"4CCD",  -- 888
        x"0138", x"00EF", x"05DC", x"C117", x"04D8", x"1000", x"C12B", x"2800",  -- 896
        x"02D9", x"004A", x"0081", x"49B3", x"090E", x"0518", x"26DD", x"0800",  -- 904
        x"790C", x"0146", x"7FAB", x"C15F", x"C16A", x"0FE0", x"C18C", x"C193",  -- 912
        x"000F", x"0008", x"0001", x"3560", x"00E6", x"0026", x"C210", x"3138",  -- 920
        x"2666", x"003B", x"4B85", x"7C28", x"028F", x"17FD", x"8000", x"36BC",  -- 928
        x"2DB2", x"4380", x"3F3E", x"0184", x"00A2", x"0108", x"5FFE", x"C000",  -- 936
        x"04A7", x"292B", x"647C", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 944
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 952
        x"FFD5", x"FF84", x"FFAB", x"002B", x"007C", x"0055", x"FFD5", x"0000",  -- 960
        x"007C", x"0015", x"FF95", x"FF84", x"FFEB", x"006B", x"007C", x"0000",  -- 968
        x"004D", x"00E3", x"0096", x"00B3", x"001D", x"006A", x"004D", x"0000",  -- 976
        x"6488", x"76B2", x"7D6E", x"7F55", x"3FEB", x"1FFD", x"1000", x"0800",  -- 984
        x"1000", x"1000", x"1800", x"2000", x"2000", x"2000", x"2000", x"0000",  -- 992
        x"C408", x"C408", x"C40C", x"D310", x"D310", x"D310", x"D310", x"0000",  -- 1000
        x"7080", x"7080", x"7080", x"3F48", x"3F48", x"3F48", x"3F48", x"0000",  -- 1008
        x"0080", x"0100", x"00C0", x"0120", x"0240", x"00F0", x"01E0", x"0000"   -- 1016
    );
    signal c_q    : unsigned(15 downto 0) := (others => '0');
    signal c_ra, c_pcs, c_pc, c_wa : unsigned(9 downto 0) := (others => '0');
    signal c_ir   : unsigned(15 downto 0) := (others => '0');
    signal c_in, c_m : unsigned(15 downto 0) := (others => '0');
    signal c_a    : unsigned(17 downto 0) := (others => '0');
    signal c_mq   : unsigned(15 downto 0) := (others => '0');
    signal c_x    : unsigned(5 downto 0) := (others => '0');
    signal c_mc   : unsigned(2 downto 0) := (others => '0');
    signal c_on, c_ph, c_n, c_mu, c_go, c_we, c_ow, c_pend, c_take, c_ng : std_logic := '0';      -- c_on: it stands still until the first field starts

    -- the stored picture: 128 x 128 points of 4 bits in four banks (even / odd row, even / odd column), colour 64 x 32 points (Cr, Cb: 4 bits each) likewise
    type t_st is array (0 to 4095) of std_logic_vector(3 downto 0);
    type t_sc is array (0 to 511) of std_logic_vector(7 downto 0);
    signal r_s00, r_s01, r_s10, r_s11 : t_st := (others => (others => '0'));
    signal r_c00, r_c01, r_c10, r_c11 : t_sc := (others => (others => '0'));
    signal q_s00, q_s01, q_s10, q_s11 : std_logic_vector(3 downto 0) := (others => '0');
    signal q_c00, q_c01, q_c10, q_c11 : std_logic_vector(7 downto 0) := (others => '0');
    signal a_sr0, a_sr1, a_sc0, a_sc1 : unsigned(5 downto 0);              -- read addresses: row / 2 and column / 2 in the even and in the odd banks
    signal a_cr0, a_cr1 : unsigned(3 downto 0);
    signal a_cc0, a_cc1 : unsigned(4 downto 0);
    signal h_s, h_c : std_logic_vector(3 downto 0) := (others => '0');     -- the bank was just written where it is read: its last number is kept
    signal x_c    : std_logic := '0';                                      -- which colour of the word

    -- its writer
    type t_wb is array (0 to 255) of std_logic_vector(31 downto 0);
    signal r_wb   : t_wb := (others => (others => '0'));
    signal w_q    : std_logic_vector(31 downto 0) := (others => '0');
    signal w_rq, w_wd : unsigned(31 downto 0) := (others => '0');
    signal w_ra, w_wa : unsigned(7 downto 0) := (others => '0');
    signal w_we   : std_logic := '0';
    signal w_av, w_avq, w_odd, w_end, w_e1, w_e2, w_e3, w_e4 : std_logic := '0';
    signal w_ph   : unsigned(5 downto 0) := (others => '0');
    signal w_f    : std_logic := '1';
    signal w_col, k_col : unsigned(7 downto 0) := (others => '0');
    signal w_sy, k_y : unsigned(10 downto 0) := (others => '0');
    signal w_su, w_sv, k_c, k_u : signed(10 downto 0) := (others => '0');
    signal w_cc   : unsigned(5 downto 0) := (others => '0');
    signal w_va, w_vi : unsigned(18 downto 0) := (others => '0');
    signal w_ro   : unsigned(6 downto 0) := (others => '1');
    signal w_ln   : unsigned(3 downto 0) := (others => '0');
    signal w_cn   : unsigned(5 downto 0) := (others => '0');
    signal w_nr, w_nc, w_tl, w_tc, w_fst, w_edge : std_logic := '0';
    signal w_ls   : std_logic_vector(2 downto 0) := (others => '0');
    signal w_old  : unsigned(7 downto 0);
    signal w_c0, w_c1, w_c2 : unsigned(7 downto 0) := (others => '0');
    signal w_ud0, w_ud1, w_lr : unsigned(8 downto 0) := (others => '0');
    signal w_s4   : unsigned(9 downto 0) := (others => '0');
    signal w_dd, w_so : signed(10 downto 0) := (others => '0');
    signal w_p    : std_logic_vector(1 to 5) := (others => '0');
    signal w_pc   : unsigned(7 downto 0) := (others => '0');
    signal w_rw   : unsigned(6 downto 0) := (others => '0');
    signal w_crw  : unsigned(4 downto 0) := (others => '0');
    signal w_v4   : unsigned(3 downto 0) := (others => '0');
    signal w_vc   : signed(8 downto 0) := (others => '0');
    signal st_we, sc_we : std_logic_vector(3 downto 0) := (others => '0');
    signal st_wa  : unsigned(11 downto 0) := (others => '0');
    signal st_wd  : unsigned(3 downto 0) := (others => '0');
    signal sc_wa  : unsigned(8 downto 0) := (others => '0');
    signal sc_wd  : unsigned(7 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_cm : signal is true;
    attribute no_rw_check of r_s00 : signal is true;
    attribute no_rw_check of r_s01 : signal is true;
    attribute no_rw_check of r_s10 : signal is true;
    attribute no_rw_check of r_s11 : signal is true;
    attribute no_rw_check of r_c00 : signal is true;
    attribute no_rw_check of r_c01 : signal is true;
    attribute no_rw_check of r_c10 : signal is true;
    attribute no_rw_check of r_c11 : signal is true;
    attribute no_rw_check of r_wb : signal is true;

    -- outputs of the processor
    signal o_x : std_logic;
    signal o_sh : std_logic;
    signal o_sy : std_logic;
    signal o_sq : std_logic;
    signal o_cam : std_logic;
    signal o_sa : std_logic;
    signal o_sb : std_logic;
    signal o_fl : std_logic;
    signal o_rg_a : std_logic;
    signal o_rg_c : std_logic;
    signal o_rg_b : std_logic;
    signal o_cn_a : std_logic;
    signal o_cn_d : std_logic;
    signal o_bb : std_logic;
    signal o_cd : std_logic;
    signal o_fg : std_logic;
    signal o_nw : std_logic;
    signal o_a1 : std_logic;
    signal o_a2 : std_logic;
    signal o_a3 : std_logic;
    signal o_a4 : std_logic;
    signal o_mx : std_logic;
    signal o_c4 : std_logic;
    signal o_c1 : std_logic;
    signal o_c3 : std_logic;
    signal o_c2 : std_logic;
    signal o_nn : std_logic;
    signal o_sl : std_logic;
    signal o_gp : std_logic;
    signal o_gq : std_logic;
    signal o_ky : std_logic;
    signal o_kb : std_logic;
    signal o_kr : std_logic;

    -- the pixel pipeline
    signal p_sh : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_sy : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_cam : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_sa : unsigned(23 downto 0) := to_unsigned(0, 24);
    signal p_sb : unsigned(23 downto 0) := to_unsigned(0, 24);
    signal p_fl : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_bb : unsigned(15 downto 0) := to_unsigned(0, 16);
    signal p_cd : unsigned(15 downto 0) := to_unsigned(0, 16);
    signal p_fg : unsigned(2 downto 0) := to_unsigned(0, 3);
    signal p_nw : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_a1 : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_a2 : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_a3 : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_a4 : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_mx : unsigned(12 downto 0) := to_unsigned(0, 13);
    signal p_c4 : unsigned(11 downto 0) := to_unsigned(0, 12);
    signal p_c1 : unsigned(11 downto 0) := to_unsigned(0, 12);
    signal p_c3 : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_c2 : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_nn : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_sl : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_gp : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_gq : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_ky : unsigned(6 downto 0) := to_unsigned(0, 7);
    signal p_kb : unsigned(6 downto 0) := to_unsigned(0, 7);
    signal p_kr : unsigned(6 downto 0) := to_unsigned(0, 7);
    signal i3_y_d1 : unsigned(7 downto 0) := (others => '0');
    signal i3_y_d2 : unsigned(7 downto 0) := (others => '0');
    signal i3_y_d3 : unsigned(7 downto 0) := (others => '0');
    signal i3_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal i3_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal i3_c_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_sx : unsigned(12 downto 0) := (others => '0');
    signal n_sx_i : unsigned(2 downto 0) := "010";
    signal n_sq : unsigned(18 downto 0) := (others => '0');
    signal r_sq : unsigned(11 downto 0) := (others => '0');
    signal n_sq_d : unsigned(14 downto 0) := (others => '0');
    signal n_sq_i : unsigned(5 downto 0) := "001000";
    signal n_xs : unsigned(0 downto 0) := (others => '0');
    signal n_s_z : unsigned(6 downto 0) := (others => '0');
    signal w0 : unsigned(10 downto 0);
    signal w1 : unsigned(12 downto 0);
    signal w2 : unsigned(10 downto 0);
    signal w3 : unsigned(0 downto 0);
    signal w4 : unsigned(0 downto 0);
    signal w5 : unsigned(5 downto 0);
    signal w6 : unsigned(6 downto 0);
    signal w7 : unsigned(0 downto 0);
    signal w8 : unsigned(0 downto 0);
    signal w9 : unsigned(0 downto 0);
    signal w10 : unsigned(0 downto 0);
    signal w11 : unsigned(6 downto 0);
    signal n_s_zl : unsigned(6 downto 0) := (others => '0');
    signal w12 : unsigned(0 downto 0);
    signal w13 : unsigned(0 downto 0);
    signal w14 : unsigned(5 downto 0);
    signal w15 : unsigned(6 downto 0);
    signal w16 : unsigned(0 downto 0);
    signal w17 : unsigned(0 downto 0);
    signal w18 : unsigned(0 downto 0);
    signal w19 : unsigned(0 downto 0);
    signal w20 : unsigned(6 downto 0);
    signal n_s_bar : unsigned(0 downto 0) := (others => '0');
    signal w21 : unsigned(0 downto 0);
    signal n_s_g : unsigned(0 downto 0) := (others => '0');
    signal w22 : unsigned(2 downto 0);
    signal w23 : unsigned(0 downto 0);
    signal w24 : unsigned(0 downto 0);
    signal w25 : unsigned(6 downto 0);
    signal w26 : unsigned(6 downto 0);
    signal w27 : unsigned(6 downto 0);
    signal w28 : unsigned(2 downto 0);
    signal w29 : unsigned(0 downto 0);
    signal w30 : unsigned(0 downto 0);
    signal w31 : unsigned(0 downto 0);
    signal n_s_r : unsigned(0 downto 0) := (others => '0');
    signal w32 : unsigned(1 downto 0);
    signal w33 : unsigned(0 downto 0);
    signal w34 : unsigned(0 downto 0);
    signal n_s_y : unsigned(7 downto 0) := (others => '0');
    signal w35 : unsigned(3 downto 0);
    signal w36 : unsigned(7 downto 0);
    signal w37 : unsigned(6 downto 0);
    signal w38 : unsigned(7 downto 0);
    signal w39 : unsigned(8 downto 0);
    signal w40 : unsigned(8 downto 0);
    signal w41 : unsigned(7 downto 0);
    signal w42 : unsigned(7 downto 0);
    signal w43 : unsigned(7 downto 0);
    signal n_s_y_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_s_y_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_s_y_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_s_c : unsigned(6 downto 0) := (others => '0');
    signal w44 : unsigned(0 downto 0);
    signal w45 : unsigned(0 downto 0);
    signal w46 : unsigned(6 downto 0);
    signal w47 : unsigned(6 downto 0);
    signal w48 : unsigned(7 downto 0);
    signal w49 : unsigned(7 downto 0);
    signal w50 : unsigned(6 downto 0);
    signal w51 : unsigned(6 downto 0);
    signal n_s_c_d1 : unsigned(6 downto 0) := (others => '0');
    signal n_s_c_d2 : unsigned(6 downto 0) := (others => '0');
    signal n_s_c_d3 : unsigned(6 downto 0) := (others => '0');
    signal n_x_dy : unsigned(8 downto 0) := (others => '0');
    signal w52 : unsigned(8 downto 0);
    signal n_x_dy_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_x_dc : unsigned(8 downto 0) := (others => '0');
    signal w53 : unsigned(8 downto 0);
    signal n_x_dc_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_kv : unsigned(18 downto 0) := (others => '0');
    type t_kn is array (0 to 255) of std_logic_vector(15 downto 0);
    signal r_kn : t_kn := (others => (others => '0'));      -- the steps' angles times the ring's radius
    attribute no_rw_check of r_kn : signal is true;
    signal kn_wa, kn_c : unsigned(3 downto 0) := "0001";         -- kn_c: 0 takes a knot over and starts the next one, 1 .. 15 the steps
    signal kn_p : unsigned(1 downto 0) := "10";                  -- the run-up: first knot, second knot, ready
    signal kn_m : unsigned(4 downto 0) := (others => '0');
    signal kn_a : unsigned(23 downto 0) := (others => '0');
    signal kn_b : unsigned(18 downto 0) := (others => '0');
    signal kn_x, kn_y : unsigned(17 downto 0) := (others => '0');  -- the vector: along the axis; beside it, times 2 ** step
    signal kn_s, kn_h : unsigned(17 downto 0);
    signal kn_xn, kn_yn : unsigned(18 downto 0);
    signal kn_z, kn_cq, kn_cr : unsigned(15 downto 0) := (others => '0');
    signal kn_zn : unsigned(16 downto 0);
    signal kn_vp, kn_dv : unsigned(14 downto 0) := (others => '0');
    signal kn_up, kn_du : unsigned(15 downto 0) := (others => '0');
    signal kn_n, kn_o, kn_r : std_logic := '0';
    signal kn_l, kn_e, kn_d, kn_t : std_logic;
    signal n_ku : unsigned(19 downto 0) := (others => '0');
    signal n_xoxx : unsigned(1 downto 0) := (others => '0');
    signal n_x_my : unsigned(12 downto 0) := (others => '0');
    signal w54 : unsigned(3 downto 0);
    signal w55 : unsigned(12 downto 0);
    signal n_x_mc : unsigned(12 downto 0) := (others => '0');
    signal w56 : unsigned(3 downto 0);
    signal w57 : unsigned(12 downto 0);
    signal n_wn_0 : unsigned(15 downto 0) := (others => '0');
    signal w58 : unsigned(11 downto 0);
    signal w59 : unsigned(3 downto 0);
    signal w60 : unsigned(15 downto 0);
    signal n_wn_1 : unsigned(15 downto 0) := (others => '0');
    signal w61 : unsigned(3 downto 0);
    signal w62 : unsigned(15 downto 0);
    signal n_pc : unsigned(10 downto 0) := (others => '0');
    signal w63 : unsigned(18 downto 0);
    signal w64 : unsigned(11 downto 0);
    signal w65 : unsigned(0 downto 0);
    signal w66 : unsigned(13 downto 0);
    signal w67 : unsigned(13 downto 0);
    signal w68 : unsigned(14 downto 0);
    signal w69 : unsigned(0 downto 0);
    signal w70 : unsigned(11 downto 0);
    signal w71 : unsigned(15 downto 0);
    signal w72 : unsigned(10 downto 0);
    signal n_xoxxx : unsigned(1 downto 0) := (others => '0');
    signal n_x_ty : unsigned(8 downto 0) := (others => '0');
    signal w73 : unsigned(12 downto 0);
    signal w74 : unsigned(0 downto 0);
    signal w75 : unsigned(12 downto 0);
    signal w76 : unsigned(8 downto 0);
    signal n_x_tc : unsigned(8 downto 0) := (others => '0');
    signal w77 : unsigned(12 downto 0);
    signal w78 : unsigned(0 downto 0);
    signal w79 : unsigned(12 downto 0);
    signal w80 : unsigned(8 downto 0);
    signal n_wn : unsigned(19 downto 0) := (others => '0');
    signal w81 : unsigned(19 downto 0);
    signal w82 : unsigned(19 downto 0);
    signal n_pb : unsigned(10 downto 0) := (others => '0');
    signal w83 : unsigned(0 downto 0);
    signal w84 : unsigned(10 downto 0);
    signal w85 : unsigned(11 downto 0);
    signal w86 : unsigned(10 downto 0);
    signal n_x_wy : unsigned(7 downto 0) := (others => '0');
    signal w87 : unsigned(9 downto 0);
    signal w88 : unsigned(7 downto 0);
    signal n_x_wc : unsigned(7 downto 0) := (others => '0');
    signal w89 : unsigned(8 downto 0);
    signal w90 : unsigned(7 downto 0);
    signal n_h3 : unsigned(10 downto 0) := (others => '0');
    signal w91 : unsigned(10 downto 0);
    signal w92 : unsigned(11 downto 0);
    signal w93 : unsigned(12 downto 0);
    signal w94 : unsigned(10 downto 0);
    signal n_h1 : unsigned(10 downto 0) := (others => '0');
    signal n_xo : unsigned(1 downto 0) := (others => '0');
    signal n_xs_a : unsigned(7 downto 0) := (others => '0');
    signal w95 : unsigned(0 downto 0);
    signal w96 : unsigned(0 downto 0);
    signal w97 : unsigned(0 downto 0);
    signal w98 : unsigned(13 downto 0);
    signal w99 : unsigned(11 downto 0);
    signal w100 : unsigned(0 downto 0);
    signal w101 : unsigned(11 downto 0);
    signal w102 : unsigned(3 downto 0);
    signal w103 : unsigned(7 downto 0);
    signal n_xs_a_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_xs_a_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_xs_s : unsigned(4 downto 0) := (others => '0');
    signal w104 : unsigned(3 downto 0);
    signal w105 : unsigned(4 downto 0);
    signal n_xs_f : unsigned(5 downto 0) := (others => '0');
    signal w106 : unsigned(5 downto 0);
    signal n_xs_n : unsigned(0 downto 0) := (others => '0');
    signal w107 : unsigned(0 downto 0);
    signal n_xs_n_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_xs_n_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_xs_n_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_xs_n_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_xs_n_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_xs_n_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_xs_n_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_pa : unsigned(10 downto 0) := (others => '0');
    signal w108 : unsigned(0 downto 0);
    signal w109 : unsigned(10 downto 0);
    signal w110 : unsigned(10 downto 0);
    signal w111 : unsigned(11 downto 0);
    signal w112 : unsigned(10 downto 0);
    signal n_xs_m_0 : unsigned(9 downto 0) := (others => '0');
    signal w113 : unsigned(3 downto 0);
    signal w114 : unsigned(9 downto 0);
    signal n_xs_m_1 : unsigned(5 downto 0) := (others => '0');
    signal w115 : unsigned(0 downto 0);
    signal w116 : unsigned(5 downto 0);
    signal n_vs_a : unsigned(7 downto 0) := (others => '0');
    signal w117 : unsigned(0 downto 0);
    signal w118 : unsigned(0 downto 0);
    signal w119 : unsigned(0 downto 0);
    signal w120 : unsigned(13 downto 0);
    signal w121 : unsigned(11 downto 0);
    signal w122 : unsigned(0 downto 0);
    signal w123 : unsigned(11 downto 0);
    signal w124 : unsigned(3 downto 0);
    signal w125 : unsigned(7 downto 0);
    signal n_vs_a_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_vs_a_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_vs_s : unsigned(4 downto 0) := (others => '0');
    signal w126 : unsigned(3 downto 0);
    signal w127 : unsigned(4 downto 0);
    signal n_vs_f : unsigned(5 downto 0) := (others => '0');
    signal w128 : unsigned(5 downto 0);
    signal n_vs_n : unsigned(0 downto 0) := (others => '0');
    signal w129 : unsigned(0 downto 0);
    signal n_vs_n_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_vs_n_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_vs_n_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_vs_n_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_vs_n_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_xs_m : unsigned(4 downto 0) := (others => '0');
    signal w130 : unsigned(9 downto 0);
    signal w131 : unsigned(10 downto 0);
    signal w132 : unsigned(4 downto 0);
    signal n_vs_m_0 : unsigned(9 downto 0) := (others => '0');
    signal w133 : unsigned(3 downto 0);
    signal w134 : unsigned(9 downto 0);
    signal n_vs_m_1 : unsigned(5 downto 0) := (others => '0');
    signal w135 : unsigned(0 downto 0);
    signal w136 : unsigned(5 downto 0);
    signal n_xsx : unsigned(7 downto 0) := (others => '0');
    signal w137 : unsigned(8 downto 0);
    signal w138 : unsigned(7 downto 0);
    signal n_xsx_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_xsx_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_xox : unsigned(1 downto 0) := (others => '0');
    signal n_vs_m : unsigned(4 downto 0) := (others => '0');
    signal w139 : unsigned(9 downto 0);
    signal w140 : unsigned(10 downto 0);
    signal w141 : unsigned(4 downto 0);
    signal n_xoxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_mq : unsigned(12 downto 0) := (others => '0');
    signal n_mq_i : unsigned(2 downto 0) := "010";
    signal n_bh : unsigned(7 downto 0) := (others => '0');
    signal w142 : unsigned(7 downto 0);
    signal w143 : unsigned(0 downto 0);
    signal w144 : unsigned(7 downto 0);
    signal w145 : unsigned(7 downto 0);
    signal n_vs : unsigned(7 downto 0) := (others => '0');
    signal w146 : unsigned(8 downto 0);
    signal w147 : unsigned(7 downto 0);
    signal n_ch : unsigned(7 downto 0) := (others => '0');
    signal w148 : unsigned(7 downto 0);
    signal w149 : unsigned(0 downto 0);
    signal w150 : unsigned(7 downto 0);
    signal w151 : unsigned(7 downto 0);
    signal n_mm : unsigned(11 downto 0) := (others => '0');
    signal w152 : unsigned(0 downto 0);
    signal w153 : unsigned(12 downto 0);
    signal w154 : unsigned(11 downto 0);
    signal n_mn : unsigned(0 downto 0) := (others => '0');
    signal w155 : unsigned(0 downto 0);
    signal n_mn_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_mn_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_mn_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_mn_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_mn_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_vm_0 : unsigned(11 downto 0) := (others => '0');
    signal w156 : unsigned(3 downto 0);
    signal w157 : unsigned(11 downto 0);
    signal n_vm_1 : unsigned(11 downto 0) := (others => '0');
    signal w158 : unsigned(3 downto 0);
    signal w159 : unsigned(11 downto 0);
    signal n_xm_0 : unsigned(11 downto 0) := (others => '0');
    signal w160 : unsigned(3 downto 0);
    signal w161 : unsigned(11 downto 0);
    signal n_xm_1 : unsigned(11 downto 0) := (others => '0');
    signal w162 : unsigned(3 downto 0);
    signal w163 : unsigned(11 downto 0);
    signal n_ma : unsigned(7 downto 0) := (others => '0');
    signal w164 : unsigned(0 downto 0);
    signal w165 : unsigned(9 downto 0);
    signal w166 : unsigned(1 downto 0);
    signal w167 : unsigned(0 downto 0);
    signal w168 : unsigned(7 downto 0);
    signal n_vm : unsigned(9 downto 0) := (others => '0');
    signal w169 : unsigned(15 downto 0);
    signal w170 : unsigned(15 downto 0);
    signal w171 : unsigned(9 downto 0);
    signal n_xm : unsigned(8 downto 0) := (others => '0');
    signal w172 : unsigned(15 downto 0);
    signal w173 : unsigned(15 downto 0);
    signal w174 : unsigned(8 downto 0);
    signal n_xoxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_vz : unsigned(10 downto 0) := (others => '0');
    signal w175 : unsigned(10 downto 0);
    signal w176 : unsigned(10 downto 0);
    signal n_vz_d1 : unsigned(10 downto 0) := (others => '0');
    signal n_xz : unsigned(9 downto 0) := (others => '0');
    signal w177 : unsigned(9 downto 0);
    signal w178 : unsigned(9 downto 0);
    signal n_xz_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_bl : unsigned(15 downto 0) := (others => '0');
    type t_bl is array (0 to 255) of std_logic_vector(15 downto 0);
    constant C_bl : t_bl := (
        "1111111100000010", "1111111100000110", "1111111100001010", "1111111100001110", "1111111100010010", "1111111100010110",
        "1111111000011010", "1111111000011110", "1111111000100010", "1111111000100110", "1111110100101010", "1111110100101110",
        "1111110100110010", "1111110000110110", "1111110000111010", "1111101100111110", "1111101101000010", "1111101001000101",
        "1111101001001001", "1111100101001101", "1111100001010001", "1111100001010101", "1111011101011000", "1111011001011100",
        "1111011001011111", "1111010101100011", "1111010001100111", "1111001101101010", "1111001001101110", "1111000101110001",
        "1111000001110100", "1111000001111000", "1110111101111011", "1110111001111110", "1110110110000010", "1110110010000101",
        "1110101010001000", "1110100110001011", "1110100010001110", "1110011110010001", "1110011010010100", "1110010110010111",
        "1110001110011001", "1110001010011100", "1110000110011111", "1110000010100001", "1101111010100100", "1101110110100111",
        "1101110010101001", "1101101010101011", "1101100110101110", "1101011110110000", "1101011010110010", "1101010010110100",
        "1101001110110110", "1101000110111000", "1101000010111010", "1100111010111100", "1100110110111110", "1100101111000000",
        "1100100111000001", "1100100011000011", "1100011011000101", "1100010111000110", "1100001111001000", "1100000111001001",
        "1100000011001010", "1011111011001011", "1011110011001100", "1011101011001110", "1011100111001111", "1011011111001111",
        "1011010111010000", "1011001111010001", "1011000111010010", "1011000011010010", "1010111011010011", "1010110011010100",
        "1010101011010100", "1010100011010100", "1010011011010101", "1010010111010101", "1010001111010101", "1010000111010101",
        "1001111111010101", "1001110111010101", "1001101111010101", "1001100111010101", "1001011111010101", "1001010111010100",
        "1001001111010100", "1001001011010011", "1001000011010011", "1000111011010010", "1000110011010010", "1000101011010001",
        "1000100011010000", "1000011011001111", "1000010011001111", "1000001011001110", "1000000011001101", "0111111011001100",
        "0111110011001011", "0111101111001001", "0111100111001000", "0111011111000111", "0111010111000110", "0111001111000100",
        "0111000111000011", "0110111111000001", "0110110111000000", "0110101110111110", "0110101010111101", "0110100010111011",
        "0110011010111001", "0110010010111000", "0110001010110110", "0110000010110100", "0101111110110010", "0101110110110000",
        "0101101110101110", "0101100110101100", "0101100010101010", "0101011010101000", "0101010010100110", "0101001010100100",
        "0101000110100010", "0100111110100000", "0100110110011110", "0100110010011011", "0100101010011001", "0100100010010111",
        "0100011110010101", "0100010110010010", "0100010010010000", "0100001010001110", "0100000010001100", "0011111110001001",
        "0011110110000111", "0011110010000100", "0011101010000010", "0011100110000000", "0011011101111101", "0011011001111011",
        "0011010101111001", "0011001101110110", "0011001001110100", "0011000001110001", "0010111101101111", "0010111001101101",
        "0010110001101010", "0010101101101000", "0010101001100101", "0010100101100011", "0010011101100001", "0010011001011110",
        "0010010101011100", "0010010001011010", "0010001101010111", "0010001001010101", "0010000101010011", "0001111101010001",
        "0001111001001110", "0001110101001100", "0001110001001010", "0001101101001000", "0001101001000110", "0001100101000011",
        "0001100001000001", "0001100000111111", "0001011100111101", "0001011000111011", "0001010100111001", "0001010000110111",
        "0001001100110101", "0001001000110011", "0001001000110010", "0001000100110000", "0001000000101110", "0001000000101100",
        "0000111100101010", "0000111000101001", "0000110100100111", "0000110100100101", "0000110000100100", "0000110000100010",
        "0000101100100001", "0000101100011111", "0000101000011110", "0000100100011100", "0000100100011011", "0000100000011010",
        "0000100000011000", "0000100000010111", "0000011100010110", "0000011100010101", "0000011000010100", "0000011000010011",
        "0000011000010010", "0000010100010001", "0000010100010000", "0000010100001111", "0000010000001110", "0000010000001101",
        "0000010000001100", "0000001100001011", "0000001100001010", "0000001100001010", "0000001100001001", "0000001000001000",
        "0000001000001000", "0000001000000111", "0000001000000110", "0000001000000110", "0000001000000101", "0000000100000101",
        "0000000100000101", "0000000100000100", "0000000100000100", "0000000100000011", "0000000100000011", "0000000100000011",
        "0000000100000010", "0000000100000010", "0000000100000010", "0000000000000010", "0000000000000001", "0000000000000001",
        "0000000000000001", "0000000000000001", "0000000000000001", "0000000000000001", "0000000000000001", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000");
    signal q_bl : unsigned(15 downto 0) := (others => '0');
    signal n_mc : unsigned(11 downto 0) := (others => '0');
    signal w179 : unsigned(0 downto 0);
    signal w180 : unsigned(11 downto 0);
    signal n_md : unsigned(10 downto 0) := (others => '0');
    signal w181 : unsigned(10 downto 0);
    signal n_vp : unsigned(11 downto 0) := (others => '0');
    signal w182 : unsigned(11 downto 0);
    signal n_vp_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_xp : unsigned(10 downto 0) := (others => '0');
    signal w183 : unsigned(10 downto 0);
    signal n_xp_d1 : unsigned(10 downto 0) := (others => '0');
    signal n_m1_0 : unsigned(15 downto 0) := (others => '0');
    signal w184 : unsigned(7 downto 0);
    signal w185 : unsigned(3 downto 0);
    signal w186 : unsigned(15 downto 0);
    signal n_m1_1 : unsigned(15 downto 0) := (others => '0');
    signal w187 : unsigned(3 downto 0);
    signal w188 : unsigned(15 downto 0);
    signal n_m2_0 : unsigned(14 downto 0) := (others => '0');
    signal w189 : unsigned(7 downto 0);
    signal w190 : unsigned(3 downto 0);
    signal w191 : unsigned(14 downto 0);
    signal n_m2_1 : unsigned(14 downto 0) := (others => '0');
    signal w192 : unsigned(3 downto 0);
    signal w193 : unsigned(14 downto 0);
    signal n_m1 : unsigned(13 downto 0) := (others => '0');
    signal w194 : unsigned(19 downto 0);
    signal w195 : unsigned(19 downto 0);
    signal w196 : unsigned(13 downto 0);
    signal n_m2 : unsigned(12 downto 0) := (others => '0');
    signal w197 : unsigned(18 downto 0);
    signal w198 : unsigned(18 downto 0);
    signal w199 : unsigned(12 downto 0);
    signal n_xoxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_va : unsigned(12 downto 0) := (others => '0');
    signal w200 : unsigned(12 downto 0);
    signal n_kw : unsigned(18 downto 0) := (others => '0');
    signal n_kw_s : unsigned(14 downto 0) := (others => '0');
    signal n_xa : unsigned(11 downto 0) := (others => '0');
    signal w201 : unsigned(11 downto 0);
    signal n_kx : unsigned(19 downto 0) := (others => '0');
    signal n_kx_s : unsigned(15 downto 0) := (others => '0');
    signal n_mz : unsigned(14 downto 0) := (others => '0');
    signal w202 : unsigned(13 downto 0);
    signal w203 : unsigned(0 downto 0);
    signal w204 : unsigned(0 downto 0);
    signal w205 : unsigned(13 downto 0);
    signal w206 : unsigned(14 downto 0);
    signal n_xoxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_xoxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_y1 : unsigned(14 downto 0) := (others => '0');
    signal w207 : unsigned(18 downto 0);
    signal w208 : unsigned(13 downto 0);
    signal w209 : unsigned(11 downto 0);
    signal w210 : unsigned(14 downto 0);
    signal n_x1 : unsigned(12 downto 0) := (others => '0');
    signal w211 : unsigned(11 downto 0);
    signal w212 : unsigned(10 downto 0);
    signal w213 : unsigned(12 downto 0);
    signal n_dx : unsigned(13 downto 0) := (others => '0');
    signal w214 : unsigned(13 downto 0);
    signal w215 : unsigned(0 downto 0);
    signal w216 : unsigned(0 downto 0);
    signal w217 : unsigned(13 downto 0);
    signal n_dy : unsigned(14 downto 0) := (others => '0');
    signal w218 : unsigned(0 downto 0);
    signal w219 : unsigned(14 downto 0);
    signal n_x2 : unsigned(14 downto 0) := (others => '0');
    signal w220 : unsigned(14 downto 0);
    signal n_y2 : unsigned(15 downto 0) := (others => '0');
    signal w221 : unsigned(15 downto 0);
    signal n_xoxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_xoxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_ot : unsigned(0 downto 0) := (others => '0');
    signal w222 : unsigned(10 downto 0);
    signal w223 : unsigned(3 downto 0);
    signal w224 : unsigned(0 downto 0);
    signal w225 : unsigned(0 downto 0);
    signal w226 : unsigned(0 downto 0);
    signal w227 : unsigned(0 downto 0);
    signal w228 : unsigned(0 downto 0);
    signal w229 : unsigned(10 downto 0);
    signal w230 : unsigned(0 downto 0);
    signal w231 : unsigned(0 downto 0);
    signal w232 : unsigned(0 downto 0);
    signal w233 : unsigned(0 downto 0);
    signal n_ot_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d12 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d13 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d14 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d15 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d16 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d17 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d18 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d19 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d20 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d21 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d22 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d23 : unsigned(0 downto 0) := (others => '0');
    signal n_ot_d24 : unsigned(0 downto 0) := (others => '0');
    signal n_ga : unsigned(4 downto 0) := (others => '0');
    signal w234 : unsigned(0 downto 0);
    signal w235 : unsigned(10 downto 0);
    signal w236 : unsigned(0 downto 0);
    signal w237 : unsigned(2 downto 0);
    signal w238 : unsigned(3 downto 0);
    signal w239 : unsigned(0 downto 0);
    signal w240 : unsigned(0 downto 0);
    signal w241 : unsigned(0 downto 0);
    signal w242 : unsigned(3 downto 0);
    signal w243 : unsigned(4 downto 0);
    signal n_c_u : unsigned(14 downto 0) := (others => '0');
    signal w244 : unsigned(1 downto 0);
    signal w245 : unsigned(0 downto 0);
    signal w246 : unsigned(3 downto 0);
    signal w247 : unsigned(2 downto 0);
    signal w248 : unsigned(15 downto 0);
    signal w249 : unsigned(14 downto 0);
    signal n_c_v : unsigned(14 downto 0) := (others => '0');
    signal w250 : unsigned(14 downto 0);
    signal w251 : unsigned(1 downto 0);
    signal w252 : unsigned(0 downto 0);
    signal w253 : unsigned(3 downto 0);
    signal w254 : unsigned(2 downto 0);
    signal w255 : unsigned(15 downto 0);
    signal w256 : unsigned(14 downto 0);
    signal n_c_cu : unsigned(13 downto 0) := (others => '0');
    signal w257 : unsigned(13 downto 0);
    signal w258 : unsigned(1 downto 0);
    signal w259 : unsigned(0 downto 0);
    signal w260 : unsigned(4 downto 0);
    signal w261 : unsigned(3 downto 0);
    signal w262 : unsigned(14 downto 0);
    signal w263 : unsigned(13 downto 0);
    signal n_c_cv : unsigned(12 downto 0) := (others => '0');
    signal w264 : unsigned(12 downto 0);
    signal w265 : unsigned(2 downto 0);
    signal w266 : unsigned(0 downto 0);
    signal w267 : unsigned(4 downto 0);
    signal w268 : unsigned(4 downto 0);
    signal w269 : unsigned(13 downto 0);
    signal w270 : unsigned(12 downto 0);
    signal n_ln_0 : unsigned(19 downto 0) := (others => '0');
    signal w271 : unsigned(3 downto 0);
    signal w272 : unsigned(19 downto 0);
    signal n_ln_1 : unsigned(19 downto 0) := (others => '0');
    signal w273 : unsigned(3 downto 0);
    signal w274 : unsigned(19 downto 0);
    signal n_gl : unsigned(4 downto 0) := (others => '0');
    signal w275 : unsigned(4 downto 0);
    signal n_c_ve : unsigned(5 downto 0) := (others => '0');
    signal w276 : unsigned(11 downto 0);
    signal w277 : unsigned(5 downto 0);
    signal w278 : unsigned(5 downto 0);
    signal w279 : unsigned(0 downto 0);
    signal w280 : unsigned(0 downto 0);
    signal w281 : unsigned(6 downto 0);
    signal w282 : unsigned(5 downto 0);
    signal w283 : unsigned(5 downto 0);
    signal n_c_vo : unsigned(5 downto 0) := (others => '0');
    signal w284 : unsigned(5 downto 0);
    signal w285 : unsigned(5 downto 0);
    signal n_c_vf : unsigned(4 downto 0) := (others => '0');
    signal w286 : unsigned(0 downto 0);
    signal w287 : unsigned(6 downto 0);
    signal w288 : unsigned(6 downto 0);
    signal w289 : unsigned(0 downto 0);
    signal w290 : unsigned(3 downto 0);
    signal w291 : unsigned(3 downto 0);
    signal w292 : unsigned(0 downto 0);
    signal w293 : unsigned(3 downto 0);
    signal w294 : unsigned(0 downto 0);
    signal w295 : unsigned(4 downto 0);
    signal n_c_vf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_ue : unsigned(5 downto 0) := (others => '0');
    signal w296 : unsigned(11 downto 0);
    signal w297 : unsigned(5 downto 0);
    signal w298 : unsigned(5 downto 0);
    signal w299 : unsigned(0 downto 0);
    signal w300 : unsigned(0 downto 0);
    signal w301 : unsigned(6 downto 0);
    signal w302 : unsigned(5 downto 0);
    signal w303 : unsigned(5 downto 0);
    signal n_c_uo : unsigned(5 downto 0) := (others => '0');
    signal w304 : unsigned(5 downto 0);
    signal w305 : unsigned(5 downto 0);
    signal n_c_uf : unsigned(4 downto 0) := (others => '0');
    signal w306 : unsigned(0 downto 0);
    signal w307 : unsigned(6 downto 0);
    signal w308 : unsigned(6 downto 0);
    signal w309 : unsigned(0 downto 0);
    signal w310 : unsigned(3 downto 0);
    signal w311 : unsigned(3 downto 0);
    signal w312 : unsigned(0 downto 0);
    signal w313 : unsigned(3 downto 0);
    signal w314 : unsigned(0 downto 0);
    signal w315 : unsigned(4 downto 0);
    signal n_c_uf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qe : unsigned(3 downto 0) := (others => '0');
    signal w316 : unsigned(9 downto 0);
    signal w317 : unsigned(3 downto 0);
    signal w318 : unsigned(3 downto 0);
    signal w319 : unsigned(0 downto 0);
    signal w320 : unsigned(0 downto 0);
    signal w321 : unsigned(4 downto 0);
    signal w322 : unsigned(3 downto 0);
    signal w323 : unsigned(3 downto 0);
    signal n_c_qo : unsigned(3 downto 0) := (others => '0');
    signal w324 : unsigned(3 downto 0);
    signal w325 : unsigned(3 downto 0);
    signal n_c_qf : unsigned(4 downto 0) := (others => '0');
    signal w326 : unsigned(0 downto 0);
    signal w327 : unsigned(4 downto 0);
    signal w328 : unsigned(4 downto 0);
    signal w329 : unsigned(0 downto 0);
    signal w330 : unsigned(3 downto 0);
    signal w331 : unsigned(3 downto 0);
    signal w332 : unsigned(0 downto 0);
    signal w333 : unsigned(3 downto 0);
    signal w334 : unsigned(0 downto 0);
    signal w335 : unsigned(4 downto 0);
    signal n_c_qf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pe : unsigned(4 downto 0) := (others => '0');
    signal w336 : unsigned(10 downto 0);
    signal w337 : unsigned(4 downto 0);
    signal w338 : unsigned(4 downto 0);
    signal w339 : unsigned(0 downto 0);
    signal w340 : unsigned(0 downto 0);
    signal w341 : unsigned(5 downto 0);
    signal w342 : unsigned(4 downto 0);
    signal w343 : unsigned(4 downto 0);
    signal n_c_po : unsigned(4 downto 0) := (others => '0');
    signal w344 : unsigned(4 downto 0);
    signal w345 : unsigned(4 downto 0);
    signal n_c_pf : unsigned(4 downto 0) := (others => '0');
    signal w346 : unsigned(0 downto 0);
    signal w347 : unsigned(5 downto 0);
    signal w348 : unsigned(5 downto 0);
    signal w349 : unsigned(0 downto 0);
    signal w350 : unsigned(3 downto 0);
    signal w351 : unsigned(3 downto 0);
    signal w352 : unsigned(0 downto 0);
    signal w353 : unsigned(3 downto 0);
    signal w354 : unsigned(0 downto 0);
    signal w355 : unsigned(4 downto 0);
    signal n_c_pf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_ln : unsigned(18 downto 0) := (others => '0');
    signal w356 : unsigned(23 downto 0);
    signal w357 : unsigned(23 downto 0);
    signal w358 : unsigned(18 downto 0);
    signal n_ln_d1 : unsigned(18 downto 0) := (others => '0');
    signal n_xoxxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_dl : unsigned(6 downto 0) := (others => '0');
    signal w359 : unsigned(6 downto 0);
    signal w360 : unsigned(6 downto 0);
    signal w361 : unsigned(7 downto 0);
    signal w362 : unsigned(6 downto 0);
    signal n_xoxxxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_gm : unsigned(4 downto 0) := (others => '0');
    signal w363 : unsigned(0 downto 0);
    signal w364 : unsigned(4 downto 0);
    signal n_gm_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_gm_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_gm_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_gm_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_gm_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_gm_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_gm_d7 : unsigned(4 downto 0) := (others => '0');
    signal n_gm_d8 : unsigned(4 downto 0) := (others => '0');
    signal n_gm_d9 : unsigned(4 downto 0) := (others => '0');
    signal n_gm_d10 : unsigned(4 downto 0) := (others => '0');
    signal n_gm_d11 : unsigned(4 downto 0) := (others => '0');
    signal n_gm_d12 : unsigned(4 downto 0) := (others => '0');
    signal n_gm_d13 : unsigned(4 downto 0) := (others => '0');
    signal n_gm_d14 : unsigned(4 downto 0) := (others => '0');
    signal n_gm_d15 : unsigned(4 downto 0) := (others => '0');
    signal n_gm_d16 : unsigned(4 downto 0) := (others => '0');
    signal n_gm_d17 : unsigned(4 downto 0) := (others => '0');
    signal n_gm_d18 : unsigned(4 downto 0) := (others => '0');
    signal n_gm_d19 : unsigned(4 downto 0) := (others => '0');
    signal n_st00 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st01 : unsigned(3 downto 0) := (others => '0');
    signal n_st10 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st11 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00 : unsigned(3 downto 0) := (others => '0');
    signal w365 : unsigned(0 downto 0);
    signal n_sc00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc01 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc11 : unsigned(3 downto 0) := (others => '0');
    signal n_tr : unsigned(5 downto 0) := (others => '0');
    signal w366 : unsigned(6 downto 0);
    signal w367 : unsigned(5 downto 0);
    signal w368 : unsigned(0 downto 0);
    signal w369 : unsigned(0 downto 0);
    signal w370 : unsigned(5 downto 0);
    signal n_tr_d1 : unsigned(5 downto 0) := (others => '0');
    signal n_tr_d2 : unsigned(5 downto 0) := (others => '0');
    signal n_tr_d3 : unsigned(5 downto 0) := (others => '0');
    signal n_tr_d4 : unsigned(5 downto 0) := (others => '0');
    signal n_tr_d5 : unsigned(5 downto 0) := (others => '0');
    signal n_tr_d6 : unsigned(5 downto 0) := (others => '0');
    signal n_tr_d7 : unsigned(5 downto 0) := (others => '0');
    signal n_tr_d8 : unsigned(5 downto 0) := (others => '0');
    signal n_ls : unsigned(0 downto 0) := (others => '0');
    signal w371 : unsigned(0 downto 0);
    signal w372 : unsigned(0 downto 0);
    signal w373 : unsigned(0 downto 0);
    signal w374 : unsigned(0 downto 0);
    signal w375 : unsigned(2 downto 0);
    signal w376 : unsigned(0 downto 0);
    signal w377 : unsigned(0 downto 0);
    signal w378 : unsigned(2 downto 0);
    signal w379 : unsigned(2 downto 0);
    signal w380 : unsigned(0 downto 0);
    signal w381 : unsigned(0 downto 0);
    signal w382 : unsigned(0 downto 0);
    signal w383 : unsigned(0 downto 0);
    signal n_ls_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_ls_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_ls_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_ls_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_ls_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_ls_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_ls_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_ls_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_ls_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_ls_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_ls_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_l_yd0 : unsigned(4 downto 0) := (others => '0');
    signal w384 : unsigned(4 downto 0);
    signal n_l_yd1 : unsigned(4 downto 0) := (others => '0');
    signal w385 : unsigned(4 downto 0);
    signal n_l_cd0 : unsigned(4 downto 0) := (others => '0');
    signal w386 : unsigned(4 downto 0);
    signal n_l_cd1 : unsigned(4 downto 0) := (others => '0');
    signal w387 : unsigned(4 downto 0);
    signal n_l_ym0 : unsigned(8 downto 0) := (others => '0');
    signal w388 : unsigned(9 downto 0);
    signal w389 : unsigned(8 downto 0);
    signal n_l_ym1 : unsigned(8 downto 0) := (others => '0');
    signal w390 : unsigned(9 downto 0);
    signal w391 : unsigned(8 downto 0);
    signal n_l_cm0 : unsigned(8 downto 0) := (others => '0');
    signal w392 : unsigned(9 downto 0);
    signal w393 : unsigned(8 downto 0);
    signal n_l_cm1 : unsigned(8 downto 0) := (others => '0');
    signal w394 : unsigned(9 downto 0);
    signal w395 : unsigned(8 downto 0);
    signal n_l_yh0 : unsigned(7 downto 0) := (others => '0');
    signal w396 : unsigned(7 downto 0);
    signal w397 : unsigned(9 downto 0);
    signal w398 : unsigned(7 downto 0);
    signal n_l_yh0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh1 : unsigned(7 downto 0) := (others => '0');
    signal w399 : unsigned(7 downto 0);
    signal w400 : unsigned(9 downto 0);
    signal w401 : unsigned(7 downto 0);
    signal n_l_ch0 : unsigned(7 downto 0) := (others => '0');
    signal w402 : unsigned(7 downto 0);
    signal w403 : unsigned(9 downto 0);
    signal w404 : unsigned(7 downto 0);
    signal n_l_ch0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch1 : unsigned(7 downto 0) := (others => '0');
    signal w405 : unsigned(7 downto 0);
    signal w406 : unsigned(9 downto 0);
    signal w407 : unsigned(7 downto 0);
    signal n_l_ye : unsigned(8 downto 0) := (others => '0');
    signal w408 : unsigned(8 downto 0);
    signal n_l_ce : unsigned(8 downto 0) := (others => '0');
    signal w409 : unsigned(8 downto 0);
    signal n_l_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w410 : unsigned(2 downto 0);
    signal w411 : unsigned(11 downto 0);
    signal n_l_yg_1 : unsigned(10 downto 0) := (others => '0');
    signal w412 : unsigned(1 downto 0);
    signal w413 : unsigned(10 downto 0);
    signal n_l_cg_0 : unsigned(11 downto 0) := (others => '0');
    signal w414 : unsigned(2 downto 0);
    signal w415 : unsigned(11 downto 0);
    signal n_l_cg_1 : unsigned(10 downto 0) := (others => '0');
    signal w416 : unsigned(1 downto 0);
    signal w417 : unsigned(10 downto 0);
    signal n_l_yg : unsigned(8 downto 0) := (others => '0');
    signal w418 : unsigned(13 downto 0);
    signal w419 : unsigned(13 downto 0);
    signal w420 : unsigned(8 downto 0);
    signal n_l_cg : unsigned(8 downto 0) := (others => '0');
    signal w421 : unsigned(13 downto 0);
    signal w422 : unsigned(13 downto 0);
    signal w423 : unsigned(8 downto 0);
    signal n_l_y : unsigned(7 downto 0) := (others => '0');
    signal w424 : unsigned(9 downto 0);
    signal w425 : unsigned(7 downto 0);
    signal n_l_y_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_y_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_y_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_y_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_l_c : unsigned(7 downto 0) := (others => '0');
    signal w426 : unsigned(9 downto 0);
    signal w427 : unsigned(7 downto 0);
    signal n_l_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_c_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_xoxxxxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_tk : unsigned(5 downto 0) := (others => '0');
    signal w428 : unsigned(4 downto 0);
    signal w429 : unsigned(5 downto 0);
    signal n_tk_d1 : unsigned(5 downto 0) := (others => '0');
    signal n_tk_d2 : unsigned(5 downto 0) := (others => '0');
    signal n_tk_d3 : unsigned(5 downto 0) := (others => '0');
    signal n_pl : unsigned(6 downto 0) := (others => '0');
    signal w430 : unsigned(5 downto 0);
    signal w431 : unsigned(6 downto 0);
    signal n_kh : unsigned(6 downto 0) := (others => '0');
    signal w432 : unsigned(0 downto 0);
    signal w433 : unsigned(6 downto 0);
    signal n_td : unsigned(6 downto 0) := (others => '0');
    signal w434 : unsigned(6 downto 0);
    signal n_yp_0 : unsigned(10 downto 0) := (others => '0');
    signal w435 : unsigned(3 downto 0);
    signal w436 : unsigned(10 downto 0);
    signal n_yp_1 : unsigned(9 downto 0) := (others => '0');
    signal w437 : unsigned(2 downto 0);
    signal w438 : unsigned(9 downto 0);
    signal n_kp_0 : unsigned(10 downto 0) := (others => '0');
    signal w439 : unsigned(3 downto 0);
    signal w440 : unsigned(10 downto 0);
    signal n_kp_1 : unsigned(9 downto 0) := (others => '0');
    signal w441 : unsigned(2 downto 0);
    signal w442 : unsigned(9 downto 0);
    signal n_tm_0 : unsigned(10 downto 0) := (others => '0');
    signal w443 : unsigned(3 downto 0);
    signal w444 : unsigned(10 downto 0);
    signal n_tm_1 : unsigned(8 downto 0) := (others => '0');
    signal w445 : unsigned(1 downto 0);
    signal w446 : unsigned(8 downto 0);
    signal n_yp : unsigned(8 downto 0) := (others => '0');
    signal w447 : unsigned(13 downto 0);
    signal w448 : unsigned(13 downto 0);
    signal w449 : unsigned(8 downto 0);
    signal n_yw : unsigned(8 downto 0) := (others => '0');
    signal w450 : unsigned(6 downto 0);
    signal w451 : unsigned(8 downto 0);
    signal n_kp : unsigned(8 downto 0) := (others => '0');
    signal w452 : unsigned(13 downto 0);
    signal w453 : unsigned(13 downto 0);
    signal w454 : unsigned(8 downto 0);
    signal n_tm : unsigned(9 downto 0) := (others => '0');
    signal w455 : unsigned(12 downto 0);
    signal w456 : unsigned(12 downto 0);
    signal w457 : unsigned(9 downto 0);
    signal n_yq : unsigned(9 downto 0) := (others => '0');
    signal w458 : unsigned(0 downto 0);
    signal w459 : unsigned(0 downto 0);
    signal w460 : unsigned(0 downto 0);
    signal w461 : unsigned(6 downto 0);
    signal w462 : unsigned(9 downto 0);
    signal n_k3 : unsigned(7 downto 0) := (others => '0');
    signal w463 : unsigned(0 downto 0);
    signal w464 : unsigned(7 downto 0);
    signal w465 : unsigned(0 downto 0);
    signal w466 : unsigned(6 downto 0);
    signal w467 : unsigned(7 downto 0);
    signal n_k3_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_k3_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_k3_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_k3_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_k3_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_k3_d6 : unsigned(7 downto 0) := (others => '0');
    signal n_k3_d7 : unsigned(7 downto 0) := (others => '0');
    signal n_k3_d8 : unsigned(7 downto 0) := (others => '0');
    signal n_ta : unsigned(4 downto 0) := (others => '0');
    signal w468 : unsigned(4 downto 0);
    signal w469 : unsigned(4 downto 0);
    signal w470 : unsigned(9 downto 0);
    signal w471 : unsigned(0 downto 0);
    signal w472 : unsigned(3 downto 0);
    signal w473 : unsigned(0 downto 0);
    signal w474 : unsigned(4 downto 0);
    signal w475 : unsigned(4 downto 0);
    signal n_y3 : unsigned(7 downto 0) := (others => '0');
    signal w476 : unsigned(0 downto 0);
    signal w477 : unsigned(1 downto 0);
    signal w478 : unsigned(0 downto 0);
    signal w479 : unsigned(7 downto 0);
    signal w480 : unsigned(7 downto 0);
    signal n_y3_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_y3_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_y3_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_y3_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_tg_0 : unsigned(9 downto 0) := (others => '0');
    signal w481 : unsigned(3 downto 0);
    signal w482 : unsigned(9 downto 0);
    signal n_tg_1 : unsigned(5 downto 0) := (others => '0');
    signal w483 : unsigned(0 downto 0);
    signal w484 : unsigned(5 downto 0);
    signal n_tg : unsigned(6 downto 0) := (others => '0');
    signal w485 : unsigned(9 downto 0);
    signal w486 : unsigned(10 downto 0);
    signal w487 : unsigned(6 downto 0);
    signal n_gg : unsigned(7 downto 0) := (others => '0');
    signal w488 : unsigned(7 downto 0);
    signal n_gh : unsigned(7 downto 0) := (others => '0');
    signal w489 : unsigned(0 downto 0);
    signal w490 : unsigned(7 downto 0);
    signal n_gh_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_y_0 : unsigned(11 downto 0) := (others => '0');
    signal w491 : unsigned(3 downto 0);
    signal w492 : unsigned(11 downto 0);
    signal n_sh_y_1 : unsigned(11 downto 0) := (others => '0');
    signal w493 : unsigned(3 downto 0);
    signal w494 : unsigned(11 downto 0);
    signal n_gs : unsigned(8 downto 0) := (others => '0');
    signal w495 : unsigned(8 downto 0);
    signal n_xoxxxxxxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_sh_y : unsigned(9 downto 0) := (others => '0');
    signal w496 : unsigned(15 downto 0);
    signal w497 : unsigned(15 downto 0);
    signal w498 : unsigned(9 downto 0);
    signal n_gk : unsigned(8 downto 0) := (others => '0');
    signal w499 : unsigned(0 downto 0);
    signal w500 : unsigned(0 downto 0);
    signal w501 : unsigned(8 downto 0);
    signal n_sh_ys : unsigned(7 downto 0) := (others => '0');
    signal w502 : unsigned(0 downto 0);
    signal w503 : unsigned(9 downto 0);
    signal w504 : unsigned(1 downto 0);
    signal w505 : unsigned(0 downto 0);
    signal w506 : unsigned(7 downto 0);
    signal w507 : unsigned(0 downto 0);
    signal w508 : unsigned(7 downto 0);
    signal n_sh_ys_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d6 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d7 : unsigned(7 downto 0) := (others => '0');
    signal n_xoxxxxxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_sh_c_0 : unsigned(11 downto 0) := (others => '0');
    signal w509 : unsigned(6 downto 0);
    signal w510 : unsigned(3 downto 0);
    signal w511 : unsigned(11 downto 0);
    signal n_sh_c_1 : unsigned(10 downto 0) := (others => '0');
    signal w512 : unsigned(2 downto 0);
    signal w513 : unsigned(10 downto 0);
    signal n_kf : unsigned(3 downto 0) := (others => '0');
    signal w514 : unsigned(0 downto 0);
    signal w515 : unsigned(6 downto 0);
    signal w516 : unsigned(3 downto 0);
    signal n_sh_c : unsigned(9 downto 0) := (others => '0');
    signal w517 : unsigned(14 downto 0);
    signal w518 : unsigned(14 downto 0);
    signal w519 : unsigned(9 downto 0);
    signal n_sh_cs : unsigned(7 downto 0) := (others => '0');
    signal w520 : unsigned(0 downto 0);
    signal w521 : unsigned(7 downto 0);
    signal w522 : unsigned(7 downto 0);
    signal n_z_k : unsigned(7 downto 0) := (others => '0');
    signal w523 : unsigned(0 downto 0);
    signal w524 : unsigned(7 downto 0);
    signal n_z_k_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_k_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_k_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_z_l : unsigned(7 downto 0) := (others => '0');
    signal w525 : unsigned(0 downto 0);
    signal w526 : unsigned(7 downto 0);
    signal n_z_m : unsigned(7 downto 0) := (others => '0');
    signal w527 : unsigned(0 downto 0);
    signal w528 : unsigned(7 downto 0);
    signal n_z_a : unsigned(8 downto 0) := (others => '0');
    signal w529 : unsigned(8 downto 0);
    signal n_z_ca : unsigned(8 downto 0) := (others => '0');
    signal w530 : unsigned(8 downto 0);
    signal n_z_s : unsigned(9 downto 0) := (others => '0');
    signal w531 : unsigned(8 downto 0);
    signal w532 : unsigned(9 downto 0);
    signal n_z_c : unsigned(7 downto 0) := (others => '0');
    signal w533 : unsigned(8 downto 0);
    signal w534 : unsigned(9 downto 0);
    signal w535 : unsigned(7 downto 0);
    signal n_z_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_3 : unsigned(11 downto 0) := (others => '0');
    signal w536 : unsigned(10 downto 0);
    signal w537 : unsigned(11 downto 0);
    signal n_z_0 : unsigned(8 downto 0) := (others => '0');
    signal w538 : unsigned(8 downto 0);
    signal n_xoxxxxxxxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_oy : unsigned(9 downto 0) := (others => '0');
    signal w539 : unsigned(12 downto 0);
    signal w540 : unsigned(12 downto 0);
    signal w541 : unsigned(9 downto 0);
    signal w542 : unsigned(12 downto 0);
    signal w543 : unsigned(9 downto 0);
    signal w544 : unsigned(0 downto 0);
    signal w545 : unsigned(6 downto 0);
    signal w546 : unsigned(9 downto 0);
    signal n_ou : unsigned(9 downto 0) := (others => '0');
    signal w547 : unsigned(0 downto 0);
    signal w548 : unsigned(7 downto 0);
    signal w549 : unsigned(0 downto 0);
    signal w550 : unsigned(0 downto 0);
    signal w551 : unsigned(6 downto 0);
    signal w552 : unsigned(0 downto 0);
    signal w553 : unsigned(0 downto 0);
    signal w554 : unsigned(9 downto 0);
    signal w555 : unsigned(9 downto 0);
    signal w556 : unsigned(9 downto 0);
    signal n_ov : unsigned(9 downto 0) := (others => '0');
    signal w557 : unsigned(7 downto 0);
    signal w558 : unsigned(0 downto 0);
    signal w559 : unsigned(0 downto 0);
    signal w560 : unsigned(6 downto 0);
    signal w561 : unsigned(0 downto 0);
    signal w562 : unsigned(0 downto 0);
    signal w563 : unsigned(9 downto 0);
    signal w564 : unsigned(9 downto 0);
    signal w565 : unsigned(9 downto 0);

begin

    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0          => s_cls <= "100";
                when 4          => s_cls <= "011";
                when 8          => s_cls <= "110";
                when 12         => s_cls <= "101";
                when 5 | 6 | 14 => s_cls <= "010";
                when 1 | 2 | 10 => s_cls <= "001";
                when others     => s_cls <= "000";
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 4 | 8 | 12 => s_sd <= '1'; s_md <= '0'; s_wm1 <= to_unsigned(719, 11);
                when 5 | 6 | 14     => s_sd <= '0'; s_md <= '1'; s_wm1 <= to_unsigned(1279, 11);
                when others         => s_sd <= '0'; s_md <= '0'; s_wm1 <= to_unsigned(1919, 11);
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 => s_fs <= to_unsigned(40, 7);     -- 60 fields a second
                when 1 | 5 | 8 | 12          => s_fs <= to_unsigned(48, 7);     -- 50
                when 11                      => s_fs <= to_unsigned(96, 7);     -- 25
                when 3 | 9                   => s_fs <= to_unsigned(100, 7);    -- 24
                when others                  => s_fs <= to_unsigned(80, 7);     -- 30
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The picture window. It starts 3 or 4 clocks after the source's first avid of the line, whichever keeps the hsync -> start parity at the
    -- source's usual value (the encoders pair Cb / Cr by counting from hsync), and ends after the timing's width (or at hsync)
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
                p_av(0) <= '1';
                g_cnt   <= (others => '0');
            elsif p_av(0) = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = s_wm1 or g_hsr = '1' then
                    p_av(0) <= '0';
                end if;
            end if;
            p_av(1 to C_T + 1) <= p_av(0 to C_T);
            for i in 3 to C_T loop
                p_ax(i) <= p_av(i - 3) or p_av(i - 1) or p_av(i + 1);
            end loop;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Input side
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_y : signed(8 downto 0);
    begin
        if rising_edge(clk) then
            i1_y <= unsigned(data_in.y);
            i1_u <= unsigned(data_in.u);
            i1_v <= unsigned(data_in.v);
            i1_s <= data_in.field_n & data_in.vsync_n & data_in.hsync_n;

            v_y := signed('0' & i1_y(9 downto 2)) - 16;
            if v_y < 0 then
                i2_y <= (others => '0');
            else
                i2_y <= unsigned(v_y(7 downto 0));
            end if;
            i2_u <= not i1_u(9) & i1_u(8 downto 2);
            i2_v <= not i1_v(9) & i1_v(8 downto 2);
            if g_avr = '1' then
                i_par <= '0';
            else
                i_par <= not i_par;
            end if;

            i3_y <= i2_y;
            if (i_par xor g_sel) = '0' then
                i3_c <= i2_u;
            else
                i3_c <= i2_v;
            end if;

            i2_s <= i1_s(1 downto 0);
            for i in 0 to 1 loop
                for j in 0 to 1 loop
                    e_p(2 * j + i) <= e_c(2 * j + i)(7);
                    if (j = 1 and i1_s(i) = '1' and i2_s(i) = '0') or (j = 0 and i1_s(i) = '0' and i2_s(i) = '1') then
                        e_c(2 * j + i) <= std_logic_vector(to_unsigned(255 - C_T, 8));
                    elsif e_c(2 * j + i)(7) = '1' then
                        e_c(2 * j + i) <= std_logic_vector(unsigned(e_c(2 * j + i)) + 1);
                    end if;
                    if e_p(2 * j + i) = '1' and e_c(2 * j + i)(7) = '0' then
                        if j = 1 then s_syo(i) <= '1'; else s_syo(i) <= '0'; end if;
                    end if;
                end loop;
            end loop;
            s_syo(2) <= i1_s(2);

            s_fld <= '0';
            if p_av(0) = '1' then
                s_nav <= (others => '0');
            elsif s_nav(10) = '0' then
                s_nav <= s_nav + 1;
                if s_nav = 1023 then
                    s_fld <= '1';
                end if;
            end if;
            p_axq  <= p_ax(C_T);
            s_tick <= p_axq and not p_ax(C_T);
            if s_fld = '1' then
                s_lp <= "0";
            elsif s_tick = '1' then
                s_lp <= not s_lp;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The processor: 16-bit numbers, 18-bit accumulator, 2 clocks an instruction (a product: 10).
    --   ph 0: fetch; the number of the instruction before arrives.  ph 1: the number's address; the instruction before is carried out
    ---------------------------------------------------------------------------
    c_go   <= '0' when c_mu = '1' and c_mc /= 0 else '1';
    c_take <= '1' when c_ir(15 downto 14) = "11" and ((c_ir(13) = '0' and c_ir(12) = '0') or (c_ir(12) = '1' and c_a(17) = '1') or (c_ir(13) = '1' and c_a(17) = '0')) else '0';
    c_pcs  <= c_ir(9 downto 0) when c_take = '1' else c_pc;
    c_ng   <= c_a(15) when c_ir(14) = '1' else c_ir(13);

    p_cra : process(c_ph, c_pcs, c_q, c_x)
    begin
        if c_ph = '0' then
            c_ra <= c_pcs;
        else
            c_ra <= c_q(9 downto 0);
            for i in 0 to 5 loop
                c_ra(i) <= c_q(i) or (c_q(10) and c_x(i));
            end loop;
        end if;
    end process;

    p_cmem : process(clk)
    begin
        if rising_edge(clk) then
            if c_we = '1' then
                r_cm(to_integer(c_wa)) <= std_logic_vector(c_a(15 downto 0));
            end if;
            if c_go = '1' then
                c_q <= unsigned(r_cm(to_integer(c_ra)));
            end if;
        end if;
    end process;

    p_cpu : process(clk)
        variable v_a : unsigned(18 downto 0);
        variable v_1, v_2 : unsigned(17 downto 0);
        variable v_m : unsigned(17 downto 0);
    begin
        if rising_edge(clk) then
            -- numbers from outside
            case to_integer(c_q(3 downto 0)) is
                when 0 => c_in <= '0' & unsigned(registers_in(0)) & "00000";  -- k1
                when 1 => c_in <= '0' & unsigned(registers_in(1)) & "00000";  -- k2
                when 2 => c_in <= '0' & unsigned(registers_in(2)) & "00000";  -- k3
                when 3 => c_in <= '0' & unsigned(registers_in(3)) & "00000";  -- k4
                when 4 => c_in <= '0' & unsigned(registers_in(4)) & "00000";  -- k5
                when 5 => c_in <= '0' & unsigned(registers_in(5)) & "00000";  -- k6
                when 6 => c_in <= '0' & unsigned(registers_in(7)) & "00000";  -- p12
                when 7 => c_in <= "0" & s_fs & x"00";  -- fs
                when 8 => c_in <= registers_in(6)(0) & (14 downto 0 => '0');  -- s7
                when 9 => c_in <= registers_in(6)(1) & (14 downto 0 => '0');  -- s8
                when 10 => c_in <= registers_in(6)(2) & (14 downto 0 => '0');  -- s9
                when 11 => c_in <= registers_in(6)(3) & (14 downto 0 => '0');  -- s10
                when 12 => c_in <= registers_in(6)(4) & (14 downto 0 => '0');  -- s11
                when 13 => c_in <= (15 downto 3 => '0') & s_cls;  -- tc
                when others => c_in <= (others => '0');
            end case;

            if c_go = '1' then
                c_wa <= c_ra;
            end if;
            c_we <= c_ph and c_go and c_q(15) and not c_q(14) and not c_q(13) and not c_q(11);
            c_ow <= c_ph and c_go and c_q(15) and not c_q(14) and not c_q(13) and c_q(11);

            if s_fld = '1' then
                c_on   <= '1';
                c_ph   <= '0';
                c_pc   <= (others => '0');
                c_ir   <= (others => '0');
                c_mu   <= '0';
                c_pend <= '1';
            else
                if s_tick = '1' then
                    c_pend <= '1';
                end if;
                if c_ph = '0' then
                    if c_on = '0' or (c_ir(15 downto 13) = "101" and c_pend = '0') then
                        null;                                                   -- wait
                    else
                        if c_ir(15 downto 13) = "101" then
                            c_pend <= s_tick;
                        end if;
                        c_ph <= '1';
                        c_pc <= c_pcs + 1;
                    end if;
                    if c_ir(15 downto 14) = "01" then
                        c_mu <= '1';
                        c_mc <= "111";
                    end if;
                elsif c_go = '1' then
                    c_ph <= '0';
                    c_ir <= c_q;
                    c_mu <= '0';
                end if;
                if c_mu = '1' and c_mc /= 0 then
                    c_mc <= c_mc - 1;
                end if;
            end if;

            -- the number, upside down for a subtraction (and for the product with a negative accumulator)
            if c_ph = '0' then
                if c_ir(11) = '1' and c_ir(4) = '1' then
                    c_m <= c_a(15 downto 0) xor (15 downto 0 => c_ng);          -- the accumulator itself
                elsif c_ir(11) = '1' then
                    c_m <= c_in xor (15 downto 0 => c_ng);
                else
                    c_m <= c_q xor (15 downto 0 => c_ng);
                end if;
                c_n <= c_ng;
            end if;

            -- accumulator. A product adds two rows a clock
            v_m := (17 downto 16 => c_m(15)) & c_m;
            v_a := (c_a & '1') + (v_m & c_n);
            if c_mu = '1' and c_mq(0) = '0' then
                v_1 := c_a;
            else
                v_1 := v_a(18 downto 1);
            end if;
            v_2 := v_1(17) & v_1(17 downto 1);
            if c_mq(1) = '1' then
                v_2 := v_2 + v_m;
            end if;
            if c_ph = '0' and (c_ir(15 downto 12) = "0000" or c_ir(15 downto 14) = "01") then
                c_a <= (others => '0');
            elsif c_mu = '1' then
                c_a <= v_2(17) & v_2(17 downto 1);
            elsif c_ph = '1' and c_ir(15 downto 14) = "00" then
                c_a <= v_1;
            end if;
            if c_ph = '0' then
                c_mq <= (c_a(14 downto 0) xor (14 downto 0 => c_a(15))) & '0';
            else
                c_mq <= "00" & c_mq(15 downto 2);
            end if;

            if o_x = '1' then
                c_x <= c_a(5 downto 0);
            end if;
        end if;
    end process;

    o_x <= c_ow and c_ir(1) and c_ir(0);
    o_sh <= c_ow and c_ir(2) and c_ir(0);
    o_sy <= c_ow and c_ir(2) and c_ir(1);
    o_sq <= c_ow and c_ir(3) and c_ir(0);
    o_cam <= c_ow and c_ir(3) and c_ir(1);
    o_sa <= c_ow and c_ir(4) and c_ir(0);
    o_sb <= c_ow and c_ir(3) and c_ir(2);
    o_fl <= c_ow and c_ir(4) and c_ir(1);
    o_rg_a <= c_ow and c_ir(5) and c_ir(0);
    o_rg_c <= c_ow and c_ir(4) and c_ir(2);
    o_rg_b <= c_ow and c_ir(5) and c_ir(1);
    o_cn_a <= c_ow and c_ir(6) and c_ir(0);
    o_cn_d <= c_ow and c_ir(4) and c_ir(3);
    o_bb <= c_ow and c_ir(5) and c_ir(2);
    o_cd <= c_ow and c_ir(6) and c_ir(1);
    o_fg <= c_ow and c_ir(7) and c_ir(0);
    o_nw <= c_ow and c_ir(5) and c_ir(3);
    o_a1 <= c_ow and c_ir(6) and c_ir(2);
    o_a2 <= c_ow and c_ir(7) and c_ir(1);
    o_a3 <= c_ow and c_ir(8) and c_ir(0);
    o_a4 <= c_ow and c_ir(5) and c_ir(4);
    o_mx <= c_ow and c_ir(6) and c_ir(3);
    o_c4 <= c_ow and c_ir(7) and c_ir(2);
    o_c1 <= c_ow and c_ir(8) and c_ir(1);
    o_c3 <= c_ow and c_ir(6) and c_ir(4);
    o_c2 <= c_ow and c_ir(7) and c_ir(3);
    o_nn <= c_ow and c_ir(8) and c_ir(2);
    o_sl <= c_ow and c_ir(6) and c_ir(5);
    o_gp <= c_ow and c_ir(7) and c_ir(4);
    o_gq <= c_ow and c_ir(8) and c_ir(3);
    o_ky <= c_ow and c_ir(7) and c_ir(5);
    o_kb <= c_ow and c_ir(8) and c_ir(4);
    o_kr <= c_ow and c_ir(7) and c_ir(6);

    ---------------------------------------------------------------------------
    -- The stored picture: means of the live one. A point is 15 units wide (HD: 8 of its 15 pixels, 720p 8 of 10, SD 4 of 5.6) and 8.4 high (1 to 8 lines).
    -- Sums and the two rows before wait in block RAM; a finished row is sharpened (twice its difference from its four neighbours) and dithered to 4 bits
    ---------------------------------------------------------------------------
    w_av <= p_av(C_TW);
    with s_cls select w_vi <=
        to_unsigned(971, 19) when "001", to_unsigned(728, 19) when "010", to_unsigned(1092, 19) when "011", to_unsigned(2184, 19) when "100",
        to_unsigned(910, 19) when "101", to_unsigned(1820, 19) when "110", to_unsigned(485, 19) when others;
    with s_cls select w_old <=                                              -- the mean from the sum
        w_rq(12 downto 5) when "001" | "010", w_rq(10 downto 3) when "011" | "110", w_rq(9 downto 2) when "100", w_rq(11 downto 4) when "101",
        w_rq(13 downto 6) when others;
    w_ra <= '0' & w_col(6 downto 0) when w_end = '1' else '1' & w_cc & k_col(0);

    p_wr : process(clk)
        variable v_p, v_q : unsigned(6 downto 0);
        variable v_t  : std_logic;
        variable v_k  : unsigned(13 downto 0);
        variable v_d  : unsigned(3 downto 0);
        variable v_s  : signed(11 downto 0);
        variable v_4  : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            -- across: which pixels count, sums of a point
            w_avq <= w_av;
            w_odd <= w_av and not w_odd;
            v_p := ('0' & w_ph) + 1;
            v_q := v_p - 15;
            if s_md = '1' then v_q := v_p - 10; end if;
            if s_sd = '1' then
                v_p := ('0' & w_ph) + 8;
                v_q := ('0' & w_ph) - 37;
            end if;
            w_end <= '0';
            if w_av = '0' then
                w_ph <= (others => '0');
                w_f  <= '1';
            elsif v_q(6) = '0' then
                w_ph  <= v_q(5 downto 0);
                w_f   <= '1';
                w_end <= '1';
            else
                w_ph <= v_p(5 downto 0);
                w_f  <= '0';
            end if;
            v_t := (s_sd and not w_ph(5)) or (s_md and not w_ph(3)) or (not s_sd and not s_md and not w_ph(1));
            if w_av = '1' then
                if w_f = '1' then
                    w_sy <= "000" & n_x_wy;
                elsif v_t = '1' then
                    w_sy <= w_sy + n_x_wy;
                end if;
                if v_t = '1' then
                    if w_odd = '0' then w_su <= w_su + signed(n_x_wc); else w_sv <= w_sv + signed(n_x_wc); end if;
                end if;
            end if;
            if w_end = '1' and w_col(0) = '1' then                            -- (a colour point is two points wide)
                if w_av = '1' and w_odd = '0' then w_su <= resize(signed(n_x_wc), 11); else w_su <= (others => '0'); end if;
                if w_av = '1' and w_odd = '1' then w_sv <= resize(signed(n_x_wc), 11); else w_sv <= (others => '0'); end if;
            end if;

            -- down: rows of 8.4 units, colour rows of 33.75
            w_ls <= w_ls(1 downto 0) & (w_av and not w_avq);
            if s_fld = '1' then
                w_fst <= '1';
            end if;
            if w_ls(0) = '1' then
                w_fst <= '0';
                if w_fst = '1' then w_va <= (others => '0'); w_ro <= (others => '1'); else w_va <= w_va + w_vi; end if;
            end if;
            if w_ls(1) = '1' then
                w_ro <= w_va(18 downto 12);
                if w_va(12) /= w_ro(0) then w_nr <= '1'; w_ln <= (others => '0'); else w_nr <= '0'; w_ln <= w_ln + 1; end if;
                if w_va(14) /= w_ro(2) then w_nc <= '1'; w_cn <= (others => '0'); else w_nc <= '0'; w_cn <= w_cn + 1; end if;
            end if;
            case to_integer(s_cls) is
                when 1 | 2 | 5 => w_tl <= not w_ln(2); w_tc <= not (w_cn(4) or w_cn(1) or w_cn(0));
                when 3 | 6     => w_tl <= not w_ln(1); w_tc <= not (w_cn(3) or w_cn(1) or w_cn(0));
                when 4         => w_tl <= not w_ln(0); w_tc <= not (w_cn(2) or w_cn(1) or w_cn(0));
                when others    => w_tl <= not w_ln(3); w_tc <= not (w_cn(5) or w_cn(1) or w_cn(0));
            end case;
            w_rw  <= (w_ro(6 downto 1) - 1) & w_ro(0);
            w_crw <= w_ro(6 downto 2) - 1;

            -- a point is complete: its sum joins the column's (one clock later its colour: Cb with odd columns, Cr with the even one after)
            if w_av = '1' and w_avq = '0' then
                w_col <= (others => '0');
            elsif w_end = '1' then
                w_col <= w_col + 1;
            elsif p_av(C_TW + 8) = '1' and p_av(C_TW + 7) = '0' then
                w_end <= '1';                                                 -- one more after the line, for the last column
            end if;
            if w_end = '1' then
                k_y   <= w_sy;
                k_col <= w_col;
                if w_col(0) = '1' then
                    k_c  <= w_sv;
                    k_u  <= w_su;
                    w_cc <= w_col(6 downto 1);
                else
                    k_c  <= k_u;
                end if;
            end if;
            w_e1 <= w_end;
            w_e2 <= w_e1;
            w_e3 <= w_e2;
            w_e4 <= w_e3;
            w_rq <= unsigned(w_q);
            if w_e2 = '1' then v_k := "000" & k_y; else v_k := unsigned(resize(k_c, 14)); end if;
            if (w_e2 = '1' and w_nr = '1') or (w_e2 = '0' and w_nc = '1') then
                w_wd(13 downto 0) <= v_k;
            else
                w_wd(13 downto 0) <= w_rq(13 downto 0) + v_k;
            end if;
            if w_nr = '1' then
                w_wd(31 downto 16) <= w_rq(23 downto 16) & w_old;
            else
                w_wd(31 downto 16) <= w_rq(31 downto 16);
            end if;
            w_we <= '0';
            if w_e2 = '1' then
                w_wa <= '0' & k_col(6 downto 0);
                w_we <= w_tl and not k_col(7);
            else
                w_wa <= '1' & w_cc & k_col(0);
                if w_e3 = '1' and k_col /= 0 then w_we <= w_tc; end if;
            end if;

            -- sharpening: the row two above the one that starts now, one column behind
            w_p <= (w_e2 and w_nr) & w_p(1 to 4);
            if w_e2 = '1' then
                w_c0  <= w_rq(23 downto 16);
                w_c1  <= w_c0;
                w_c2  <= w_c1;
                w_ud0 <= ('0' & w_rq(31 downto 24)) + w_old;
                w_ud1 <= w_ud0;
                w_pc  <= k_col - 1;
                if k_col = 1 or k_col(7) = '1' or w_ro = 1 or w_ro = 2 then w_edge <= '1'; else w_edge <= '0'; end if;
            end if;
            w_lr <= ('0' & w_c0) + w_c2;
            w_s4 <= ('0' & w_ud1) + w_lr;
            w_dd <= signed('0' & w_c1 & "00") - signed('0' & w_s4);
            if w_edge = '1' then
                w_so <= signed("000" & w_c1);
            else
                w_so <= signed("000" & w_c1) + shift_right(w_dd, 1);
            end if;
            v_d := (w_pc(0) xor w_rw(0)) & w_rw(0) & "10";
            v_s := resize(w_so, 12) + signed("00000000" & v_d);
            if v_s(11) = '1' then st_wd <= "0000";
            elsif v_s(10 downto 8) /= 0 then st_wd <= "1111";
            else st_wd <= unsigned(v_s(7 downto 4)); end if;
            st_wa <= w_rw(6 downto 1) & w_pc(6 downto 1);
            st_we <= (others => '0');
            if w_p(5) = '1' and w_pc(7) = '0' then
                st_we(to_integer(unsigned'(w_rw(0) & w_pc(0)))) <= '1';
            end if;

            -- colour: steps of 32 (of 1024), 16 of them
            w_vc <= resize(signed(w_old), 9) + signed'("000000" & (w_cc(0) xor w_crw(0)) & w_crw(0) & '1');
            if w_vc > 63 then v_4 := "0111"; elsif w_vc < -64 then v_4 := "1000"; else v_4 := unsigned(w_vc(6 downto 3)); end if;
            sc_we <= (others => '0');
            if w_e4 = '1' and w_nc = '1' then
                if k_col(0) = '1' then
                    w_v4 <= v_4;
                elsif k_col /= 0 then
                    sc_wd <= v_4 & w_v4;
                    sc_wa <= w_crw(4 downto 1) & w_cc(5 downto 1);
                    sc_we(to_integer(unsigned'(w_crw(0) & w_cc(0)))) <= '1';
                end if;
            end if;
        end if;
    end process;

    p_wb : process(clk)
    begin
        if rising_edge(clk) then
            if w_we = '1' then r_wb(to_integer(w_wa)) <= std_logic_vector(w_wd); end if;
            w_q <= r_wb(to_integer(w_ra));
        end if;
    end process;

    p_st : process(clk)
    begin
        if rising_edge(clk) then
            if st_we(0) = '1' then r_s00(to_integer(st_wa)) <= std_logic_vector(st_wd); end if;
            if st_we(1) = '1' then r_s01(to_integer(st_wa)) <= std_logic_vector(st_wd); end if;
            if st_we(2) = '1' then r_s10(to_integer(st_wa)) <= std_logic_vector(st_wd); end if;
            if st_we(3) = '1' then r_s11(to_integer(st_wa)) <= std_logic_vector(st_wd); end if;
            q_s00 <= r_s00(to_integer(a_sr0 & a_sc0));
            q_s01 <= r_s01(to_integer(a_sr0 & a_sc1));
            q_s10 <= r_s10(to_integer(a_sr1 & a_sc0));
            q_s11 <= r_s11(to_integer(a_sr1 & a_sc1));
            if sc_we(0) = '1' then r_c00(to_integer(sc_wa)) <= std_logic_vector(sc_wd); end if;
            if sc_we(1) = '1' then r_c01(to_integer(sc_wa)) <= std_logic_vector(sc_wd); end if;
            if sc_we(2) = '1' then r_c10(to_integer(sc_wa)) <= std_logic_vector(sc_wd); end if;
            if sc_we(3) = '1' then r_c11(to_integer(sc_wa)) <= std_logic_vector(sc_wd); end if;
            q_c00 <= r_c00(to_integer(a_cr0 & a_cc0));
            q_c01 <= r_c01(to_integer(a_cr0 & a_cc1));
            q_c10 <= r_c10(to_integer(a_cr1 & a_cc0));
            q_c11 <= r_c11(to_integer(a_cr1 & a_cc1));
        end if;
    end process;

    p_hit : process(clk)
        variable v_r0, v_r1, v_c0, v_c1 : std_logic;
    begin
        if rising_edge(clk) then
            v_r0 := '0'; v_r1 := '0'; v_c0 := '0'; v_c1 := '0';
            if a_sr0 = st_wa(11 downto 6) then v_r0 := '1'; end if;
            if a_sr1 = st_wa(11 downto 6) then v_r1 := '1'; end if;
            if a_sc0 = st_wa(5 downto 0) then v_c0 := '1'; end if;
            if a_sc1 = st_wa(5 downto 0) then v_c1 := '1'; end if;
            h_s <= (st_we(3) and v_r1 and v_c1) & (st_we(2) and v_r1 and v_c0) & (st_we(1) and v_r0 and v_c1) & (st_we(0) and v_r0 and v_c0);
            v_r0 := '0'; v_r1 := '0'; v_c0 := '0'; v_c1 := '0';
            if a_cr0 = sc_wa(8 downto 5) then v_r0 := '1'; end if;
            if a_cr1 = sc_wa(8 downto 5) then v_r1 := '1'; end if;
            if a_cc0 = sc_wa(4 downto 0) then v_c0 := '1'; end if;
            if a_cc1 = sc_wa(4 downto 0) then v_c1 := '1'; end if;
            h_c <= (sc_we(3) and v_r1 and v_c1) & (sc_we(2) and v_r1 and v_c0) & (sc_we(1) and v_r0 and v_c1) & (sc_we(0) and v_r0 and v_c0);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The pixel pipeline
    ---------------------------------------------------------------------------
    w0 <= f_sx(n_sx(12 downto 1), 11);
    w1 <= f_sx(w0, 13) + f_zx(p_sh, 13);
    w2 <= w1(10 downto 0);
    w3 <= w2(9 downto 9);
    w4 <= w3 xor n_xs;
    w5 <= w2(8 downto 3);
    w6 <= w4 & w5;
    w7 <= w2(10 downto 10);
    w8 <= w2(9 downto 9);
    w9 <= w8 and n_xs;
    w10 <= w7 xor w9;
    w11 <= w6 xor (6 downto 0 => w10(0));
    w12 <= w2(9 downto 9);
    w13 <= not w12;
    w14 <= w2(8 downto 3);
    w15 <= w13 & w14;
    w16 <= w2(10 downto 10);
    w17 <= w2(9 downto 9);
    w18 <= w16 xor w17;
    w19 <= not w18;
    w20 <= w15 xor (6 downto 0 => w19(0));
    w21 <= n_sx(9 downto 9);
    w22 <= n_sx(7 downto 5);
    w23 <= "0";
    w24 <= "1" when w22 = f_zx(w23, 3) else "0";
    w25 <= p_sy(6 downto 0);
    w26 <= "1000000";
    w27 <= w25 xor w26;
    w28 <= w27(6 downto 4);
    w29 <= "0";
    w30 <= "1" when w28 = f_zx(w29, 3) else "0";
    w31 <= w24 or w30;
    w32 <= n_sq(18 downto 17);
    w33 <= "0";
    w34 <= "1" when w32 = f_zx(w33, 2) else "0";
    w35 <= "1100";
    w36 <= "11011000";
    w37 <= "1001000";
    w38 <= f_zx(n_s_zl, 8) + f_zx(w37, 8);
    w39 <= w38 & "0";
    w40 <= f_zx(w38, 9) when n_s_bar(0) = '1' else w39;
    w41 <= w40(8 downto 1);
    w42 <= w36 when n_s_r(0) = '1' else w41;
    w43 <= f_zx(w35, 8) when n_s_g(0) = '1' else w42;
    w44 <= "0";
    w45 <= n_s_g or n_s_r;
    w46 <= "1000000";
    w47 <= n_s_z - w46;
    w48 <= w47 & "0";
    w49 <= f_sx(w47, 8) when n_s_bar(0) = '1' else w48;
    w50 <= w49(7 downto 1);
    w51 <= f_zx(w44, 7) when w45(0) = '1' else w50;
    w52 <= f_zx(i3_y_d3, 9) - f_zx(n_s_y, 9);
    w53 <= f_sx(i3_c_d3, 9) - f_sx(n_s_c, 9);
    kn_l <= '1' when kn_c = 0 else '0';
    kn_e <= p_av(3) or not kn_p(1) or kn_l;
    kn_d <= kn_y(17);
    kn_t <= kn_d xor kn_n;
    with kn_m select kn_s <= kn_y(16 downto 0) & "0" when "00000", f_sx(kn_y(17 downto 1), 18) when "00001", f_sx(kn_y(17 downto 3), 18) when "00010", f_sx(kn_y(17 downto 5), 18) when "00011", f_sx(kn_y(17 downto 7), 18) when "00100", f_sx(kn_y(17 downto 9), 18) when "00101", f_sx(kn_y(17 downto 11), 18) when "00110", f_sx(kn_y(17 downto 13), 18) when "00111", f_sx(kn_y(17 downto 15), 18) when "01000", f_sx(kn_y(17 downto 17), 18) when "01001", (others => '0') when others;
    kn_h <= "00000" & kn_x(17 downto 5) when p_fl(0) = '1' else "0" & kn_x(17 downto 1);
    kn_xn <= (kn_x & "1") + ((kn_s xor (17 downto 0 => kn_d)) & kn_d);
    kn_yn <= (kn_y & "1") + ((kn_h xor (17 downto 0 => not kn_d)) & not kn_d);
    kn_zn <= (kn_z & "1") + ((kn_cr xor (15 downto 0 => kn_t)) & kn_t);
    w54 <= p_cam(3 downto 0);
    w55 <= f_row(n_x_dy, '1', w54, '0', 13);
    w56 <= p_cam(3 downto 0);
    w57 <= f_row(n_x_dc, '1', w56, '0', 13);
    w58 <= n_ku(19 downto 8);
    w59 <= p_nw(3 downto 0);
    w60 <= f_row(w58, '0', w59, '0', 16);
    w61 <= p_nw(7 downto 4);
    w62 <= f_row(w58, '0', w61, '0', 16);
    w63 <= not n_kv;
    w64 <= w63(18 downto 7);
    w65 <= n_xoxx(0 downto 0);
    w66 <= w64 & "00";
    w67 <= f_sx(w64, 14) when w65(0) = '1' else w66;
    w68 <= w67 & "0";
    w69 <= not w65;
    w70 <= w64 xor (11 downto 0 => w69(0));
    w71 <= f_sx(w68, 16) + f_sx(w70, 16);
    w72 <= w71(10 downto 0);
    w73 <= n_x_dy_d1 & "0000";
    w74 <= p_cam(4 downto 4);
    w75 <= w73 when w74(0) = '1' else n_x_my;
    w76 <= w75(12 downto 4);
    w77 <= n_x_dc_d1 & "0000";
    w78 <= p_cam(4 downto 4);
    w79 <= w77 when w78(0) = '1' else n_x_mc;
    w80 <= w79(12 downto 4);
    w81 <= n_wn_1 & "0000";
    w82 <= f_zx(n_wn_0, 20) + w81;
    w83 <= n_xoxxx(0 downto 0);
    w84 <= p_a3 when w83(0) = '1' else p_a4;
    w85 <= f_zx(n_pc, 12) + f_zx(w84, 12);
    w86 <= w85(10 downto 0);
    w87 <= f_zx(n_s_y_d3, 10) + f_sx(n_x_ty, 10);
    w88 <= w87(7 downto 0);
    w89 <= f_sx(n_s_c_d3, 9) + n_x_tc;
    w90 <= w89(7 downto 0);
    w91 <= n_wn(16 downto 6);
    w92 <= w91 & "0";
    w93 <= f_zx(w91, 13) + f_zx(w92, 13);
    w94 <= w93(10 downto 0);
    w95 <= "0";
    w96 <= "0";
    w97 <= "0";
    w98 <= n_pb & w95 & w96 & w97;
    w99 <= w98(11 downto 0);
    w100 <= w98(12 downto 12);
    w101 <= w99 xor (11 downto 0 => w100(0));
    w102 <= w101(11 downto 8);
    with w102 select w103 <= "00000000" when "0000", "00011001" when "0001", "00110010" when "0010", "01001010" when "0011", "01100010" when "0100", "01111000" when "0101", "10001110" when "0110", "10100010" when "0111", "10110100" when "1000", "11000101" when "1001", "11010100" when "1010", "11100001" when "1011", "11101100" when "1100", "11110100" when "1101", "11111010" when "1110", "11111110" when "1111", (others => '0') when others;
    w104 <= w101(11 downto 8);
    with w104 select w105 <= "11001" when "0000", "11001" when "0001", "11000" when "0010", "11000" when "0011", "10111" when "0100", "10101" when "0101", "10100" when "0110", "10011" when "0111", "10001" when "1000", "01111" when "1001", "01101" when "1010", "01011" when "1011", "01000" when "1100", "00110" when "1101", "00100" when "1110", "00001" when "1111", (others => '0') when others;
    w106 <= w101(7 downto 2);
    w107 <= w98(13 downto 13);
    w108 <= n_xo(0 downto 0);
    w109 <= n_h1 when w108(0) = '1' else n_h3;
    w110 <= p_a1 when w108(0) = '1' else p_a2;
    w111 <= f_zx(w109, 12) + f_zx(w110, 12);
    w112 <= w111(10 downto 0);
    w113 <= n_xs_s(3 downto 0);
    w114 <= f_row(n_xs_f, '0', w113, '0', 10);
    w115 <= n_xs_s(4 downto 4);
    w116 <= f_row(n_xs_f, '0', w115, '0', 6);
    w117 <= "0";
    w118 <= "0";
    w119 <= "0";
    w120 <= n_pa & w117 & w118 & w119;
    w121 <= w120(11 downto 0);
    w122 <= w120(12 downto 12);
    w123 <= w121 xor (11 downto 0 => w122(0));
    w124 <= w123(11 downto 8);
    with w124 select w125 <= "00000000" when "0000", "00011001" when "0001", "00110010" when "0010", "01001010" when "0011", "01100010" when "0100", "01111000" when "0101", "10001110" when "0110", "10100010" when "0111", "10110100" when "1000", "11000101" when "1001", "11010100" when "1010", "11100001" when "1011", "11101100" when "1100", "11110100" when "1101", "11111010" when "1110", "11111110" when "1111", (others => '0') when others;
    w126 <= w123(11 downto 8);
    with w126 select w127 <= "11001" when "0000", "11001" when "0001", "11000" when "0010", "11000" when "0011", "10111" when "0100", "10101" when "0101", "10100" when "0110", "10011" when "0111", "10001" when "1000", "01111" when "1001", "01101" when "1010", "01011" when "1011", "01000" when "1100", "00110" when "1101", "00100" when "1110", "00001" when "1111", (others => '0') when others;
    w128 <= w123(7 downto 2);
    w129 <= w120(13 downto 13);
    w130 <= n_xs_m_1 & "0000";
    w131 <= f_zx(n_xs_m_0, 11) + f_zx(w130, 11);
    w132 <= w131(10 downto 6);
    w133 <= n_vs_s(3 downto 0);
    w134 <= f_row(n_vs_f, '0', w133, '0', 10);
    w135 <= n_vs_s(4 downto 4);
    w136 <= f_row(n_vs_f, '0', w135, '0', 6);
    w137 <= f_zx(n_xs_a_d2, 9) + f_zx(n_xs_m, 9);
    w138 <= w137(7 downto 0);
    w139 <= n_vs_m_1 & "0000";
    w140 <= f_zx(n_vs_m_0, 11) + f_zx(w139, 11);
    w141 <= w140(10 downto 6);
    w142 <= p_bb(15 downto 8);
    w143 <= n_xox(0 downto 0);
    w144 <= p_bb(7 downto 0);
    w145 <= w142 when w143(0) = '1' else w144;
    w146 <= f_zx(n_vs_a_d2, 9) + f_zx(n_vs_m, 9);
    w147 <= w146(7 downto 0);
    w148 <= p_cd(15 downto 8);
    w149 <= n_xoxxxx(0 downto 0);
    w150 <= p_cd(7 downto 0);
    w151 <= w148 when w149(0) = '1' else w150;
    w152 <= n_mq(12 downto 12);
    w153 <= n_mq xor (12 downto 0 => w152(0));
    w154 <= w153(11 downto 0);
    w155 <= n_mq(12 downto 12);
    w156 <= n_bh(3 downto 0);
    w157 <= f_row(n_vs, '0', w156, '0', 12);
    w158 <= n_bh(7 downto 4);
    w159 <= f_row(n_vs, '0', w158, '0', 12);
    w160 <= n_ch(3 downto 0);
    w161 <= f_row(n_xsx_d2, '0', w160, '0', 12);
    w162 <= n_ch(7 downto 4);
    w163 <= f_row(n_xsx_d2, '0', w162, '0', 12);
    w164 <= "0";
    w165 <= n_mm(11 downto 2);
    w166 <= w165(9 downto 8);
    w167 <= "0" when w166 = 0 else "1";
    w168 <= (others => '0') when w164(0) = '1' else (others => '1') when w167(0) = '1' else f_zx(w165, 8);
    w169 <= n_vm_1 & "0000";
    w170 <= f_zx(n_vm_0, 16) + w169;
    w171 <= w170(15 downto 6);
    w172 <= n_xm_1 & "0000";
    w173 <= f_zx(n_xm_0, 16) + w172;
    w174 <= w173(15 downto 7);
    w175 <= f_zx(n_vm, 11);
    w176 <= w175 xor (10 downto 0 => n_vs_n_d5(0));
    w177 <= f_zx(n_xm, 10);
    w178 <= w177 xor (9 downto 0 => n_xs_n_d7(0));
    w179 <= n_xoxxxxx(0 downto 0);
    w180 <= p_c4 when w179(0) = '1' else p_c1;
    w181 <= p_c3 when w179(0) = '1' else p_c2;
    w182 <= f_sx(n_vz, 12) + f_sx(n_vz_d1, 12);
    w183 <= f_sx(n_xz, 11) + f_sx(n_xz_d1, 11);
    w184 <= n_bl(15 downto 8);
    w185 <= w184(3 downto 0);
    w186 <= f_row(n_mc, '1', w185, '0', 16);
    w187 <= w184(7 downto 4);
    w188 <= f_row(n_mc, '1', w187, '0', 16);
    w189 <= n_bl(7 downto 0);
    w190 <= w189(3 downto 0);
    w191 <= f_row(n_md, '0', w190, '0', 15);
    w192 <= w189(7 downto 4);
    w193 <= f_row(n_md, '0', w192, '0', 15);
    w194 <= n_m1_1 & "0000";
    w195 <= f_sx(n_m1_0, 20) + w194;
    w196 <= w195(19 downto 6);
    w197 <= n_m2_1 & "0000";
    w198 <= f_zx(n_m2_0, 19) + w197;
    w199 <= w198(18 downto 6);
    w200 <= f_sx(n_vp_d1, 13) + f_sx(n_vp, 13);
    w201 <= f_sx(n_xp_d1, 12) + f_sx(n_xp, 12);
    w202 <= f_zx(n_m2, 14);
    w203 <= n_xoxxxxxx(0 downto 0);
    w204 <= n_mn_d5 xor w203;
    w205 <= w202 xor (13 downto 0 => w204(0));
    w206 <= f_sx(n_m1, 15) + f_sx(w205, 15);
    w207 <= not n_kw;
    w208 <= w207(18 downto 5);
    w209 <= n_va(12 downto 1);
    w210 <= f_sx(w208, 15) - f_sx(w209, 15);
    w211 <= n_kx(19 downto 8);
    w212 <= n_xa(11 downto 1);
    w213 <= f_sx(w211, 13) - f_sx(w212, 13);
    w214 <= n_mz(14 downto 1);
    w215 <= n_xoxxxxxxx(0 downto 0);
    w216 <= not w215;
    w217 <= w214 when w216(0) = '1' else n_dx;
    w218 <= n_xoxxxxxxxx(0 downto 0);
    w219 <= n_mz when w218(0) = '1' else n_dy;
    w220 <= f_sx(n_x1, 15) + f_sx(n_dx, 15);
    w221 <= f_sx(n_y1, 16) + f_sx(n_dy, 16);
    w222 <= n_y2(15 downto 5);
    w223 <= w222(10 downto 7);
    w224 <= "0";
    w225 <= "1" when w223 = f_zx(w224, 4) else "0";
    w226 <= not w225;
    w227 <= p_fg(0 downto 0);
    w228 <= w226 and w227;
    w229 <= n_x2(14 downto 4);
    w230 <= w229(7 downto 7);
    w231 <= p_fg(1 downto 1);
    w232 <= w230 and w231;
    w233 <= w228 or w232;
    w234 <= n_y2(15 downto 15);
    w235 <= w222 xor (10 downto 0 => w234(0));
    w236 <= w235(8 downto 8);
    w237 <= w235(6 downto 4);
    w238 <= w236 & w237;
    w239 <= "0";
    w240 <= "1" when w238 = f_zx(w239, 4) else "0";
    w241 <= not w240;
    w242 <= w235(3 downto 0);
    w243 <= w241 & w242;
    w244 <= "11";
    w245 <= n_xoxxxxxxxxx(0 downto 0);
    w246 <= "1100";
    w247 <= f_zx(w244, 3) when w245(0) = '1' else f_sx(w246, 3);
    w248 <= (n_x2 & "1") + (f_sx(w247, 15) & w245);
    w249 <= w248(15 downto 1);
    w250 <= n_y2(15 downto 1);
    w251 <= "11";
    w252 <= w245 xor s_lp;
    w253 <= "1100";
    w254 <= f_zx(w251, 3) when w252(0) = '1' else f_sx(w253, 3);
    w255 <= (w250 & "1") + (f_sx(w254, 15) & w252);
    w256 <= w255(15 downto 1);
    w257 <= n_x2(14 downto 1);
    w258 <= "11";
    w259 <= n_xoxxxxxxxxxx(1 downto 1);
    w260 <= "11000";
    w261 <= f_sx(w258, 4) when w259(0) = '1' else f_sx(w260, 4);
    w262 <= (w257 & "1") + (f_sx(w261, 14) & w259);
    w263 <= w262(14 downto 1);
    w264 <= w250(14 downto 2);
    w265 <= "101";
    w266 <= w259 xor s_lp;
    w267 <= "10110";
    w268 <= f_sx(w265, 5) when w266(0) = '1' else w267;
    w269 <= (w264 & "1") + (f_sx(w268, 13) & w266);
    w270 <= w269(13 downto 1);
    w271 <= p_nn(3 downto 0);
    w272 <= f_row(n_y2, '1', w271, '0', 20);
    w273 <= p_nn(7 downto 4);
    w274 <= f_row(n_y2, '1', w273, '0', 20);
    with n_ga select w275 <= "10011" when "00000", "10000" when "00001", "01110" when "00010", "01101" when "00011", "01011" when "00100", "01010" when "00101", "01001" when "00110", "01001" when "00111", "01000" when "01000", "01000" when "01001", "00111" when "01010", "00111" when "01011", "00111" when "01100", "00111" when "01101", "00111" when "01110", "00110" when "01111", "00110" when "10000", "00110" when "10001", "00110" when "10010", "00110" when "10011", "00110" when "10100", "00110" when "10101", "00110" when "10110", "00110" when "10111", "00110" when "11000", "00110" when "11001", "00110" when "11010", "00110" when "11011", "00110" when "11100", "00110" when "11101", "00110" when "11110", "00110" when "11111", (others => '0') when others;
    w276 <= n_c_v(11 downto 0);
    w277 <= w276(10 downto 5);
    w278 <= not w277;
    w279 <= w276(11 downto 11);
    w280 <= w276(4 downto 4);
    w281 <= f_zx(w277, 7) + f_zx(w280, 7);
    w282 <= w281(5 downto 0);
    w283 <= w278 when w279(0) = '1' else w282;
    w284 <= not w282;
    w285 <= w284 when w279(0) = '1' else w277;
    w286 <= "0";
    w287 <= w276(10 downto 4);
    w288 <= "1111111";
    w289 <= "1" when w287 = w288 else "0";
    w290 <= w276(3 downto 0);
    w291 <= f_zx(w286, 4) when w289(0) = '1' else w290;
    w292 <= w280 xor w279;
    w293 <= w291 xor (3 downto 0 => w292(0));
    w294 <= "1";
    w295 <= w293 & w294;
    w296 <= n_c_u(11 downto 0);
    w297 <= w296(10 downto 5);
    w298 <= not w297;
    w299 <= w296(11 downto 11);
    w300 <= w296(4 downto 4);
    w301 <= f_zx(w297, 7) + f_zx(w300, 7);
    w302 <= w301(5 downto 0);
    w303 <= w298 when w299(0) = '1' else w302;
    w304 <= not w302;
    w305 <= w304 when w299(0) = '1' else w297;
    w306 <= "0";
    w307 <= w296(10 downto 4);
    w308 <= "1111111";
    w309 <= "1" when w307 = w308 else "0";
    w310 <= w296(3 downto 0);
    w311 <= f_zx(w306, 4) when w309(0) = '1' else w310;
    w312 <= w300 xor w299;
    w313 <= w311 xor (3 downto 0 => w312(0));
    w314 <= "1";
    w315 <= w313 & w314;
    w316 <= n_c_cv(9 downto 0);
    w317 <= w316(8 downto 5);
    w318 <= not w317;
    w319 <= w316(9 downto 9);
    w320 <= w316(4 downto 4);
    w321 <= f_zx(w317, 5) + f_zx(w320, 5);
    w322 <= w321(3 downto 0);
    w323 <= w318 when w319(0) = '1' else w322;
    w324 <= not w322;
    w325 <= w324 when w319(0) = '1' else w317;
    w326 <= "0";
    w327 <= w316(8 downto 4);
    w328 <= "11111";
    w329 <= "1" when w327 = w328 else "0";
    w330 <= w316(3 downto 0);
    w331 <= f_zx(w326, 4) when w329(0) = '1' else w330;
    w332 <= w320 xor w319;
    w333 <= w331 xor (3 downto 0 => w332(0));
    w334 <= "1";
    w335 <= w333 & w334;
    w336 <= n_c_cu(10 downto 0);
    w337 <= w336(9 downto 5);
    w338 <= not w337;
    w339 <= w336(10 downto 10);
    w340 <= w336(4 downto 4);
    w341 <= f_zx(w337, 6) + f_zx(w340, 6);
    w342 <= w341(4 downto 0);
    w343 <= w338 when w339(0) = '1' else w342;
    w344 <= not w342;
    w345 <= w344 when w339(0) = '1' else w337;
    w346 <= "0";
    w347 <= w336(9 downto 4);
    w348 <= "111111";
    w349 <= "1" when w347 = w348 else "0";
    w350 <= w336(3 downto 0);
    w351 <= f_zx(w346, 4) when w349(0) = '1' else w350;
    w352 <= w340 xor w339;
    w353 <= w351 xor (3 downto 0 => w352(0));
    w354 <= "1";
    w355 <= w353 & w354;
    w356 <= n_ln_1 & "0000";
    w357 <= f_sx(n_ln_0, 24) + w356;
    w358 <= w357(23 downto 5);
    w359 <= n_ln(6 downto 0);
    w360 <= n_ln_d1(6 downto 0);
    w361 <= f_zx(w359, 8) - f_zx(w360, 8);
    w362 <= w361(6 downto 0);
    w363 <= "0";
    w364 <= n_gl when n_ot_d1(0) = '1' else f_zx(w363, 5);
    a_sr0 <= n_c_ve;
    a_sc0 <= n_c_ue;
    a_sc1 <= n_c_uo;
    a_sr1 <= n_c_vo;
    a_cr0 <= n_c_qe;
    a_cc0 <= n_c_pe;
    w365 <= n_xoxxxxxxxxxxx(0 downto 0);
    a_cc1 <= n_c_po;
    a_cr1 <= n_c_qo;
    w366 <= n_ln_d1(6 downto 0);
    w367 <= w366(5 downto 0);
    w368 <= w366(6 downto 6);
    w369 <= not w368;
    w370 <= w367 xor (5 downto 0 => w369(0));
    w371 <= n_dl(6 downto 6);
    w372 <= n_dl(5 downto 5);
    w373 <= w371 xor w372;
    w374 <= n_xoxxxxxxxxxxxx(0 downto 0);
    w375 <= n_dl(6 downto 4);
    w376 <= "0";
    w377 <= "1" when w375 = f_zx(w376, 3) else "0";
    w378 <= n_dl(6 downto 4);
    w379 <= "111";
    w380 <= "1" when w378 = w379 else "0";
    w381 <= w377 or w380;
    w382 <= not w381;
    w383 <= w373 when w374(0) = '1' else w382;
    w384 <= f_zx(n_st01, 5) - f_zx(n_st00, 5);
    w385 <= f_zx(n_st11, 5) - f_zx(n_st10, 5);
    w386 <= f_sx(n_sc01, 5) - f_sx(n_sc00, 5);
    w387 <= f_sx(n_sc11, 5) - f_sx(n_sc10, 5);
    w388 <= f_row(n_l_yd0, '1', n_c_uf_d3, '0', 10);
    w389 <= w388(9 downto 1);
    w390 <= f_row(n_l_yd1, '1', n_c_uf_d3, '0', 10);
    w391 <= w390(9 downto 1);
    w392 <= f_row(n_l_cd0, '1', n_c_pf_d3, '0', 10);
    w393 <= w392(9 downto 1);
    w394 <= f_row(n_l_cd1, '1', n_c_pf_d3, '0', 10);
    w395 <= w394(9 downto 1);
    w396 <= n_st00_d2 & "0000";
    w397 <= f_zx(w396, 10) + f_sx(n_l_ym0, 10);
    w398 <= w397(7 downto 0);
    w399 <= n_st10_d2 & "0000";
    w400 <= f_zx(w399, 10) + f_sx(n_l_ym1, 10);
    w401 <= w400(7 downto 0);
    w402 <= n_sc00_d2 & "0000";
    w403 <= f_sx(w402, 10) + f_sx(n_l_cm0, 10);
    w404 <= w403(7 downto 0);
    w405 <= n_sc10_d2 & "0000";
    w406 <= f_sx(w405, 10) + f_sx(n_l_cm1, 10);
    w407 <= w406(7 downto 0);
    w408 <= f_zx(n_l_yh1, 9) - f_zx(n_l_yh0, 9);
    w409 <= f_sx(n_l_ch1, 9) - f_sx(n_l_ch0, 9);
    w410 <= n_c_vf_d6(2 downto 0);
    w411 <= f_row(n_l_ye, '1', w410, '0', 12);
    w412 <= n_c_vf_d6(4 downto 3);
    w413 <= f_row(n_l_ye, '1', w412, '0', 11);
    w414 <= n_c_qf_d6(2 downto 0);
    w415 <= f_row(n_l_ce, '1', w414, '0', 12);
    w416 <= n_c_qf_d6(4 downto 3);
    w417 <= f_row(n_l_ce, '1', w416, '0', 11);
    w418 <= n_l_yg_1 & "000";
    w419 <= f_sx(n_l_yg_0, 14) + w418;
    w420 <= w419(13 downto 5);
    w421 <= n_l_cg_1 & "000";
    w422 <= f_sx(n_l_cg_0, 14) + w421;
    w423 <= w422(13 downto 5);
    w424 <= f_zx(n_l_yh0_d3, 10) + f_sx(n_l_yg, 10);
    w425 <= w424(7 downto 0);
    w426 <= f_sx(n_l_ch0_d3, 10) + f_sx(n_l_cg, 10);
    w427 <= w426(7 downto 0);
    w428 <= n_l_y(7 downto 3);
    with w428 select w429 <= "010011" when "00000", "010111" when "00001", "011011" when "00010", "011101" when "00011", "011111" when "00100", "100001" when "00101", "100011" when "00110", "100101" when "00111", "100110" when "01000", "101000" when "01001", "101001" when "01010", "101010" when "01011", "101100" when "01100", "101101" when "01101", "101110" when "01110", "101111" when "01111", "110000" when "10000", "110001" when "10001", "110010" when "10010", "110011" when "10011", "110100" when "10100", "110101" when "10101", "110110" when "10110", "110111" when "10111", "111000" when "11000", "111000" when "11001", "111000" when "11010", "111000" when "11011", "111000" when "11100", "111000" when "11101", "111000" when "11110", "111000" when "11111", (others => '0') when others;
    w430 <= n_l_y(7 downto 2);
    with w430 select w431 <= "0000011" when "000000", "0000100" when "000001", "0000100" when "000010", "0000101" when "000011", "0000101" when "000100", "0000110" when "000101", "0000110" when "000110", "0000111" when "000111", "0001000" when "001000", "0001000" when "001001", "0001001" when "001010", "0001010" when "001011", "0001011" when "001100", "0001100" when "001101", "0001101" when "001110", "0001110" when "001111", "0001111" when "010000", "0010000" when "010001", "0010010" when "010010", "0010011" when "010011", "0010100" when "010100", "0010110" when "010101", "0010111" when "010110", "0011001" when "010111", "0011010" when "011000", "0011100" when "011001", "0011110" when "011010", "0011111" when "011011", "0100001" when "011100", "0100011" when "011101", "0100101" when "011110", "0100111" when "011111", "0101001" when "100000", "0101011" when "100001", "0101101" when "100010", "0101111" when "100011", "0110001" when "100100", "0110100" when "100101", "0110110" when "100110", "0111000" when "100111", "0111011" when "101000", "0111101" when "101001", "1000000" when "101010", "1000010" when "101011", "1000101" when "101100", "1001000" when "101101", "1001010" when "101110", "1001101" when "101111", "1010000" when "110000", "1010011" when "110001", "1010110" when "110010", "1011001" when "110011", "1011100" when "110100", "1011111" when "110101", "1100010" when "110110", "1100110" when "110111", "1101001" when "111000", "1101100" when "111001", "1110000" when "111010", "1110011" when "111011", "1110111" when "111100", "1111010" when "111101", "1111110" when "111110", "1111111" when "111111", (others => '0') when others;
    w432 <= n_xoxxxxxxxxxxxxx(0 downto 0);
    w433 <= p_kb when w432(0) = '1' else p_kr;
    w434 <= f_zx(n_tk, 7) - f_zx(n_tr_d8, 7);
    w435 <= p_ky(3 downto 0);
    w436 <= f_row(n_pl, '0', w435, '0', 11);
    w437 <= p_ky(6 downto 4);
    w438 <= f_row(n_pl, '0', w437, '0', 10);
    w439 <= n_pl(3 downto 0);
    w440 <= f_row(n_kh, '1', w439, '0', 11);
    w441 <= n_pl(6 downto 4);
    w442 <= f_row(n_kh, '1', w441, '0', 10);
    w443 <= p_sl(3 downto 0);
    w444 <= f_row(n_td, '1', w443, '0', 11);
    w445 <= p_sl(5 downto 4);
    w446 <= f_row(n_td, '1', w445, '0', 9);
    w447 <= n_yp_1 & "0000";
    w448 <= f_zx(n_yp_0, 14) + w447;
    w449 <= w448(13 downto 5);
    w450 <= "1100100";
    w451 <= f_zx(n_l_y_d2, 9) - f_zx(w450, 9);
    w452 <= n_kp_1 & "0000";
    w453 <= f_sx(n_kp_0, 14) + w452;
    w454 <= w453(13 downto 5);
    w455 <= n_tm_1 & "0000";
    w456 <= f_sx(n_tm_0, 13) + w455;
    w457 <= w456(12 downto 3);
    w458 <= n_yw(8 downto 8);
    w459 <= n_yw(7 downto 7);
    w460 <= "0" when w459 = 0 else "1";
    w461 <= (others => '0') when w458(0) = '1' else (others => '1') when w460(0) = '1' else f_sx(n_yw, 7);
    w462 <= f_zx(n_yp, 10) + f_zx(w461, 10);
    w463 <= "0" when n_kp(8 downto 7) = 0 or n_kp(8 downto 7) = 3 else "1";
    w464 <= f_sx(n_kp, 8) when w463 = "0" else n_kp(8) & (6 downto 0 => not n_kp(8));
    w465 <= p_fg(2 downto 2);
    w466 <= n_l_c_d3(7 downto 1);
    w467 <= w464 when w465(0) = '1' else f_sx(w466, 8);
    w468 <= n_tk_d3(5 downto 1);
    w469 <= "10000";
    w470 <= n_tm + f_zx(w469, 10);
    w471 <= w470(9 downto 9);
    w472 <= w470(8 downto 5);
    w473 <= "0" when w472 = 0 else "1";
    w474 <= (others => '0') when w471(0) = '1' else (others => '1') when w473(0) = '1' else f_sx(w470, 5);
    w475 <= w468 when n_ls_d11(0) = '1' else w474;
    w476 <= "0";
    w477 <= n_yq(9 downto 8);
    w478 <= "0" when w477 = 0 else "1";
    w479 <= (others => '0') when w476(0) = '1' else (others => '1') when w478(0) = '1' else f_zx(n_yq, 8);
    w480 <= w479 when w465(0) = '1' else n_l_y_d4;
    w481 <= n_ta(3 downto 0);
    w482 <= f_row(p_gq, '0', w481, '0', 10);
    w483 <= n_ta(4 downto 4);
    w484 <= f_row(p_gq, '0', w483, '0', 6);
    w485 <= n_tg_1 & "0000";
    w486 <= f_zx(n_tg_0, 11) + f_zx(w485, 11);
    w487 <= w486(10 downto 4);
    w488 <= f_zx(p_gp, 8) + f_zx(n_tg, 8);
    w489 <= "0";
    w490 <= f_zx(w489, 8) when n_ot_d18(0) = '1' else n_gg;
    w491 <= n_gh(3 downto 0);
    w492 <= f_row(n_y3_d4, '0', w491, '0', 12);
    w493 <= n_gh(7 downto 4);
    w494 <= f_row(n_y3_d4, '0', w493, '0', 12);
    w495 <= f_zx(n_gh_d1, 9) + f_zx(n_gh, 9);
    w496 <= n_sh_y_1 & "0000";
    w497 <= f_zx(n_sh_y_0, 16) + w496;
    w498 <= w497(15 downto 6);
    w499 <= n_xoxxxxxxxxxxxxxxx(0 downto 0);
    w500 <= not w499;
    w501 <= n_gs when w500(0) = '1' else n_gk;
    w502 <= "0";
    w503 <= n_sh_y + f_zx(n_gm_d19, 10);
    w504 <= w503(9 downto 8);
    w505 <= "0" when w504 = 0 else "1";
    w506 <= (others => '0') when w502(0) = '1' else (others => '1') when w505(0) = '1' else f_zx(w503, 8);
    w507 <= (0 => p_av(41));
    w508 <= w506 when w507(0) = '1' else n_sh_ys;
    w509 <= n_gk(8 downto 2);
    w510 <= w509(3 downto 0);
    w511 <= f_row(n_k3_d8, '1', w510, '0', 12);
    w512 <= w509(6 downto 4);
    w513 <= f_row(n_k3_d8, '1', w512, '0', 11);
    w514 <= n_xoxxxxxxxxxxxxxx(0 downto 0);
    w515 <= p_kb when w514(0) = '1' else p_kr;
    w516 <= w515(6 downto 3);
    w517 <= n_sh_c_1 & "0000";
    w518 <= f_sx(n_sh_c_0, 15) + w517;
    w519 <= w518(14 downto 5);
    w520 <= "0" when n_sh_c(9 downto 7) = 0 or n_sh_c(9 downto 7) = 7 else "1";
    w521 <= f_sx(n_sh_c, 8) when w520 = "0" else n_sh_c(9) & (6 downto 0 => not n_sh_c(9));
    w522 <= f_sx(n_kf, 8) when n_ot_d24(0) = '1' else w521;
    w523 <= (0 => p_av(45));
    w524 <= n_sh_cs when w523(0) = '1' else n_z_k_d1;
    w525 <= (0 => p_av(48));
    w526 <= n_sh_ys_d6 when w525(0) = '1' else n_sh_ys_d5;
    w527 <= (0 => p_av(49));
    w528 <= n_z_k_d3 when w527(0) = '1' else n_z_k_d1;
    w529 <= f_zx(n_sh_ys_d5, 9) + f_zx(n_z_l, 9);
    w530 <= f_sx(n_z_k, 9) + f_sx(n_z_m, 9);
    w531 <= n_sh_ys_d7 & "0";
    w532 <= f_zx(n_z_a, 10) + f_zx(w531, 10);
    w533 <= n_z_k_d3 & "0";
    w534 <= f_sx(n_z_ca, 10) + f_sx(w533, 10);
    w535 <= w534(9 downto 2);
    w536 <= n_z_s & "0";
    w537 <= f_zx(w536, 12) + f_zx(n_z_s, 12);
    w538 <= n_z_s(9 downto 1);
    w539 <= n_z_3 & "0";
    w540 <= w539 + f_zx(n_z_0, 13);
    w541 <= "1000000000";
    w542 <= w540 + f_zx(w541, 13);
    w543 <= w542(12 downto 3);
    w544 <= (0 => p_av(51));
    w545 <= "1000000";
    w546 <= w543 when w544(0) = '1' else f_zx(w545, 10);
    w547 <= n_xoxxxxxxxxxxxxxxxx(0 downto 0);
    w548 <= n_z_c_d2 when w547(0) = '1' else n_z_c_d1;
    w549 <= w548(7 downto 7);
    w550 <= not w549;
    w551 <= w548(6 downto 0);
    w552 <= "0";
    w553 <= "0";
    w554 <= w550 & w551 & w552 & w553;
    w555 <= "1000000000";
    w556 <= w554 when w544(0) = '1' else w555;
    w557 <= n_z_c_d1 when w547(0) = '1' else n_z_c;
    w558 <= w557(7 downto 7);
    w559 <= not w558;
    w560 <= w557(6 downto 0);
    w561 <= "0";
    w562 <= "0";
    w563 <= w559 & w560 & w561 & w562;
    w564 <= "1000000000";
    w565 <= w563 when w544(0) = '1' else w564;

    p_pipe : process(clk)
    begin
        if rising_edge(clk) then
            if o_sh = '1' then p_sh <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_sy = '1' then p_sy <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_cam = '1' then p_cam <= f_put(c_a, 5, 0); end if;
            if o_sa = '1' then p_sa <= f_put(c_a, 24, 0); end if;
            if o_sb = '1' then p_sb <= f_put(c_a, 24, 0); end if;
            if o_fl = '1' then p_fl <= f_put(c_a, 1, 0); end if;
            if o_bb = '1' then p_bb <= f_put(c_a, 16, 0); end if;
            if o_cd = '1' then p_cd <= f_put(c_a, 16, 0); end if;
            if o_fg = '1' then p_fg <= f_put(c_a, 3, 0); end if;
            if o_nw = '1' then p_nw <= f_put(c_a(17 downto 7), 8, 0); end if;
            if o_a1 = '1' then p_a1 <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_a2 = '1' then p_a2 <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_a3 = '1' then p_a3 <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_a4 = '1' then p_a4 <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_mx = '1' then p_mx <= f_put(c_a, 13, 0); end if;
            if o_c4 = '1' then p_c4 <= f_put(c_a, 12, 0); end if;
            if o_c1 = '1' then p_c1 <= f_put(c_a, 12, 0); end if;
            if o_c3 = '1' then p_c3 <= f_put(c_a, 11, 0); end if;
            if o_c2 = '1' then p_c2 <= f_put(c_a, 11, 0); end if;
            if o_nn = '1' then p_nn <= f_put(c_a, 8, 0); end if;
            if o_sl = '1' then p_sl <= f_put(c_a, 6, 0); end if;
            if o_gp = '1' then p_gp <= f_put(c_a, 6, 0); end if;
            if o_gq = '1' then p_gq <= f_put(c_a, 6, 0); end if;
            if o_ky = '1' then p_ky <= f_put(c_a, 7, 0); end if;
            if o_kb = '1' then p_kb <= f_put(c_a, 7, 0); end if;
            if o_kr = '1' then p_kr <= f_put(c_a, 7, 0); end if;
            i3_y_d1 <= i3_y;
            i3_y_d2 <= i3_y_d1;
            i3_y_d3 <= i3_y_d2;
            i3_c_d1 <= i3_c;
            i3_c_d2 <= i3_c_d1;
            i3_c_d3 <= i3_c_d2;
            if s_sd = '1' then n_sx_i <= to_unsigned(4, 3); elsif s_md = '1' then n_sx_i <= to_unsigned(3, 3); else n_sx_i <= to_unsigned(2, 3); end if;
            if p_av(0) = '1' then
                n_sx <= n_sx + n_sx_i;
            elsif s_sd = '1' then n_sx <= to_unsigned(8192 - 1440, 13); else n_sx <= to_unsigned(8192 - 1920, 13);
            end if;
            if o_sq = '1' then r_sq <= c_a(11 downto 0); end if;
            if s_sd = '1' then n_sq_i <= to_unsigned(32, 6); elsif s_md = '1' then n_sq_i <= to_unsigned(18, 6); else n_sq_i <= to_unsigned(8, 6); end if;
            if p_av(0) = '1' then
                n_sq <= n_sq + f_sx(n_sq_d, 19);
                n_sq_d <= n_sq_d + n_sq_i;
            else
                n_sq <= r_sq & "0000000";
                if s_sd = '1' or s_md = '1' then n_sq_d <= to_unsigned(32768 - 11520, 15); else n_sq_d <= to_unsigned(32768 - 7676, 15); end if;
            end if;
            if p_av(0) = '1' then
                n_xs <= n_xs + 1;
            else
                n_xs <= to_unsigned(0, 1);
            end if;
            n_s_z <= w11;
            n_s_zl <= w20;
            n_s_bar <= w21;
            n_s_g <= w31;
            n_s_r <= w34;
            n_s_y <= w43;
            n_s_y_d1 <= n_s_y;
            n_s_y_d2 <= n_s_y_d1;
            n_s_y_d3 <= n_s_y_d2;
            n_s_c <= w51;
            n_s_c_d1 <= n_s_c;
            n_s_c_d2 <= n_s_c_d1;
            n_s_c_d3 <= n_s_c_d2;
            n_x_dy <= w52;
            n_x_dy_d1 <= n_x_dy;
            n_x_dc <= w53;
            n_x_dc_d1 <= n_x_dc;
            if o_cn_a = '1' then kn_wa <= c_a(3 downto 0); end if;
            if o_cn_d = '1' then r_kn(to_integer("0000" & kn_wa)) <= std_logic_vector(c_a(15 downto 0)); end if;
            if kn_e = '1' or kn_c = 15 then kn_cq <= unsigned(r_kn(to_integer("0000" & kn_c))); kn_cr <= kn_cq; end if;   -- (15: the first step's angle waits there for a line's start)
            if o_rg_b = '1' then kn_c <= "0000"; kn_p <= "00";
            elsif o_rg_c = '1' then kn_c <= "1111";
            elsif kn_e = '1' then
                kn_c <= kn_c + 1;
                if kn_c = 15 and kn_p(1) = '0' then kn_p <= kn_p + 1; end if;
            end if;
            if o_rg_a = '1' then kn_a <= f_put(c_a, 24, 5); elsif kn_l = '1' then kn_a <= kn_a + f_sx(p_sa, 24); end if;
            if o_rg_b = '1' then kn_b <= f_put(c_a, 19, 3); elsif kn_l = '1' then kn_b <= kn_b + f_sx(p_sb, 19); end if;
            if kn_l = '1' then
                kn_x <= kn_a(21 downto 4) xor (17 downto 0 => kn_a(23));
                kn_y <= f_sx(kn_b(18 downto 5), 18);
                kn_z <= kn_a(23) & "011111110000000";      -- half a turn; 63.5 points
                kn_n <= kn_a(23);
                kn_m <= "000" & p_fl & "0";
            elsif kn_e = '1' then
                kn_x <= kn_xn(18 downto 1);
                kn_y <= kn_yn(17 downto 1) & "0";
                kn_z <= kn_zn(16 downto 1);
                kn_m <= kn_m + 1;
            end if;
            if kn_p = "00" then
                kn_dv <= (others => '0'); kn_du <= (others => '0'); kn_up <= (others => '0');
            elsif kn_l = '1' then
                kn_dv <= kn_x(14 downto 0) - kn_vp; kn_du <= kn_z - kn_up; kn_up <= kn_z;
            end if;
            if o_rg_c = '1' then kn_vp <= c_a(14 downto 0); elsif kn_l = '1' and kn_p /= "00" then kn_vp <= kn_x(14 downto 0); end if;
            kn_o <= not kn_p(1) or (kn_l and not p_av(3));               -- for the copies: running up / starting, a clock later
            kn_r <= not kn_p(1) and not kn_p(0);
            if kn_p = "00" then n_kv <= (others => '0'); elsif kn_e = '1' then n_kv <= n_kv + f_sx(kn_dv, 19); end if;
            if kn_p = "00" then n_ku <= (others => '0'); elsif kn_e = '1' then n_ku <= n_ku + f_sx(kn_du, 20); end if;
            if p_ax(3) = '1' then
                n_xoxx <= n_xoxx + 1;
            else
                n_xoxx <= to_unsigned(2, 2);
            end if;
            n_x_my <= w55;
            n_x_mc <= w57;
            n_wn_0 <= w60;
            n_wn_1 <= w62;
            n_pc <= w72;
            if p_ax(4) = '1' then
                n_xoxxx <= n_xoxxx + 1;
            else
                n_xoxxx <= to_unsigned(2, 2);
            end if;
            n_x_ty <= w76;
            n_x_tc <= w80;
            n_wn <= w82;
            n_pb <= w86;
            n_x_wy <= w88;
            n_x_wc <= w90;
            n_h3 <= w94;
            n_h1 <= w91;
            if p_ax(6) = '1' then
                n_xo <= n_xo + 1;
            else
                n_xo <= to_unsigned(2, 2);
            end if;
            n_xs_a <= w103;
            n_xs_a_d1 <= n_xs_a;
            n_xs_a_d2 <= n_xs_a_d1;
            n_xs_s <= w105;
            n_xs_f <= w106;
            n_xs_n <= w107;
            n_xs_n_d1 <= n_xs_n;
            n_xs_n_d2 <= n_xs_n_d1;
            n_xs_n_d3 <= n_xs_n_d2;
            n_xs_n_d4 <= n_xs_n_d3;
            n_xs_n_d5 <= n_xs_n_d4;
            n_xs_n_d6 <= n_xs_n_d5;
            n_xs_n_d7 <= n_xs_n_d6;
            n_pa <= w112;
            n_xs_m_0 <= w114;
            n_xs_m_1 <= w116;
            n_vs_a <= w125;
            n_vs_a_d1 <= n_vs_a;
            n_vs_a_d2 <= n_vs_a_d1;
            n_vs_s <= w127;
            n_vs_f <= w128;
            n_vs_n <= w129;
            n_vs_n_d1 <= n_vs_n;
            n_vs_n_d2 <= n_vs_n_d1;
            n_vs_n_d3 <= n_vs_n_d2;
            n_vs_n_d4 <= n_vs_n_d3;
            n_vs_n_d5 <= n_vs_n_d4;
            n_xs_m <= w132;
            n_vs_m_0 <= w134;
            n_vs_m_1 <= w136;
            n_xsx <= w138;
            n_xsx_d1 <= n_xsx;
            n_xsx_d2 <= n_xsx_d1;
            if p_ax(10) = '1' then
                n_xox <= n_xox + 1;
            else
                n_xox <= to_unsigned(2, 2);
            end if;
            n_vs_m <= w141;
            if p_ax(10) = '1' then
                n_xoxxxx <= n_xoxxxx + 1;
            else
                n_xoxxxx <= to_unsigned(2, 2);
            end if;
            if s_sd = '1' then n_mq_i <= to_unsigned(4, 3); elsif s_md = '1' then n_mq_i <= to_unsigned(3, 3); else n_mq_i <= to_unsigned(2, 3); end if;
            if p_ax(10) = '1' then n_mq <= n_mq + n_mq_i; else n_mq <= p_mx; end if;
            n_bh <= w145;
            n_vs <= w147;
            n_ch <= w151;
            n_mm <= w154;
            n_mn <= w155;
            n_mn_d1 <= n_mn;
            n_mn_d2 <= n_mn_d1;
            n_mn_d3 <= n_mn_d2;
            n_mn_d4 <= n_mn_d3;
            n_mn_d5 <= n_mn_d4;
            n_vm_0 <= w157;
            n_vm_1 <= w159;
            n_xm_0 <= w161;
            n_xm_1 <= w163;
            n_ma <= w168;
            n_vm <= w171;
            n_xm <= w174;
            if p_ax(13) = '1' then
                n_xoxxxxx <= n_xoxxxxx + 1;
            else
                n_xoxxxxx <= to_unsigned(2, 2);
            end if;
            n_vz <= w176;
            n_vz_d1 <= n_vz;
            n_xz <= w178;
            n_xz_d1 <= n_xz;
            q_bl <= unsigned(C_bl(to_integer(n_ma)));
            n_bl <= q_bl;
            n_mc <= w180;
            n_md <= w181;
            n_vp <= w182;
            n_vp_d1 <= n_vp;
            n_xp <= w183;
            n_xp_d1 <= n_xp;
            n_m1_0 <= w186;
            n_m1_1 <= w188;
            n_m2_0 <= w191;
            n_m2_1 <= w193;
            n_m1 <= w196;
            n_m2 <= w199;
            if p_ax(16) = '1' then
                n_xoxxxxxx <= n_xoxxxxxx + 1;
            else
                n_xoxxxxxx <= to_unsigned(2, 2);
            end if;
            n_va <= w200;
            if kn_o = '1' or kn_c = 14 then n_kw_s <= kn_dv; end if;
            if kn_r = '1' then n_kw <= (others => '0'); elsif kn_o = '1' or p_av(17) = '1' then n_kw <= n_kw + f_sx(n_kw_s, 19); end if;
            n_xa <= w201;
            if kn_o = '1' or kn_c = 14 then n_kx_s <= kn_du; end if;
            if kn_r = '1' then n_kx <= (others => '0'); elsif kn_o = '1' or p_av(17) = '1' then n_kx <= n_kx + f_sx(n_kx_s, 20); end if;
            n_mz <= w206;
            if p_ax(17) = '1' then
                n_xoxxxxxxx <= n_xoxxxxxxx + 1;
            else
                n_xoxxxxxxx <= to_unsigned(2, 2);
            end if;
            if p_ax(17) = '1' then
                n_xoxxxxxxxx <= n_xoxxxxxxxx + 1;
            else
                n_xoxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_y1 <= w210;
            n_x1 <= w213;
            n_dx <= w217;
            n_dy <= w219;
            n_x2 <= w220;
            n_y2 <= w221;
            if p_ax(19) = '1' then
                n_xoxxxxxxxxx <= n_xoxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            if p_ax(19) = '1' then
                n_xoxxxxxxxxxx <= n_xoxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_ot <= w233;
            n_ot_d1 <= n_ot;
            n_ot_d2 <= n_ot_d1;
            n_ot_d3 <= n_ot_d2;
            n_ot_d4 <= n_ot_d3;
            n_ot_d5 <= n_ot_d4;
            n_ot_d6 <= n_ot_d5;
            n_ot_d7 <= n_ot_d6;
            n_ot_d8 <= n_ot_d7;
            n_ot_d9 <= n_ot_d8;
            n_ot_d10 <= n_ot_d9;
            n_ot_d11 <= n_ot_d10;
            n_ot_d12 <= n_ot_d11;
            n_ot_d13 <= n_ot_d12;
            n_ot_d14 <= n_ot_d13;
            n_ot_d15 <= n_ot_d14;
            n_ot_d16 <= n_ot_d15;
            n_ot_d17 <= n_ot_d16;
            n_ot_d18 <= n_ot_d17;
            n_ot_d19 <= n_ot_d18;
            n_ot_d20 <= n_ot_d19;
            n_ot_d21 <= n_ot_d20;
            n_ot_d22 <= n_ot_d21;
            n_ot_d23 <= n_ot_d22;
            n_ot_d24 <= n_ot_d23;
            n_ga <= w243;
            n_c_u <= w249;
            n_c_v <= w256;
            n_c_cu <= w263;
            n_c_cv <= w270;
            n_ln_0 <= w272;
            n_ln_1 <= w274;
            n_gl <= w275;
            n_c_ve <= w283;
            n_c_vo <= w285;
            n_c_vf <= w295;
            n_c_vf_d1 <= n_c_vf;
            n_c_vf_d2 <= n_c_vf_d1;
            n_c_vf_d3 <= n_c_vf_d2;
            n_c_vf_d4 <= n_c_vf_d3;
            n_c_vf_d5 <= n_c_vf_d4;
            n_c_vf_d6 <= n_c_vf_d5;
            n_c_ue <= w303;
            n_c_uo <= w305;
            n_c_uf <= w315;
            n_c_uf_d1 <= n_c_uf;
            n_c_uf_d2 <= n_c_uf_d1;
            n_c_uf_d3 <= n_c_uf_d2;
            n_c_qe <= w323;
            n_c_qo <= w325;
            n_c_qf <= w335;
            n_c_qf_d1 <= n_c_qf;
            n_c_qf_d2 <= n_c_qf_d1;
            n_c_qf_d3 <= n_c_qf_d2;
            n_c_qf_d4 <= n_c_qf_d3;
            n_c_qf_d5 <= n_c_qf_d4;
            n_c_qf_d6 <= n_c_qf_d5;
            n_c_pe <= w343;
            n_c_po <= w345;
            n_c_pf <= w355;
            n_c_pf_d1 <= n_c_pf;
            n_c_pf_d2 <= n_c_pf_d1;
            n_c_pf_d3 <= n_c_pf_d2;
            n_ln <= w358;
            n_ln_d1 <= n_ln;
            if p_ax(22) = '1' then
                n_xoxxxxxxxxxxx <= n_xoxxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_dl <= w362;
            if p_ax(22) = '1' then
                n_xoxxxxxxxxxxxx <= n_xoxxxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_gm <= w364;
            n_gm_d1 <= n_gm;
            n_gm_d2 <= n_gm_d1;
            n_gm_d3 <= n_gm_d2;
            n_gm_d4 <= n_gm_d3;
            n_gm_d5 <= n_gm_d4;
            n_gm_d6 <= n_gm_d5;
            n_gm_d7 <= n_gm_d6;
            n_gm_d8 <= n_gm_d7;
            n_gm_d9 <= n_gm_d8;
            n_gm_d10 <= n_gm_d9;
            n_gm_d11 <= n_gm_d10;
            n_gm_d12 <= n_gm_d11;
            n_gm_d13 <= n_gm_d12;
            n_gm_d14 <= n_gm_d13;
            n_gm_d15 <= n_gm_d14;
            n_gm_d16 <= n_gm_d15;
            n_gm_d17 <= n_gm_d16;
            n_gm_d18 <= n_gm_d17;
            n_gm_d19 <= n_gm_d18;
            if h_s(0) = '0' then n_st00 <= unsigned(q_s00); end if;
            n_st00_d1 <= n_st00;
            n_st00_d2 <= n_st00_d1;
            if h_s(1) = '0' then n_st01 <= unsigned(q_s01); end if;
            if h_s(2) = '0' then n_st10 <= unsigned(q_s10); end if;
            n_st10_d1 <= n_st10;
            n_st10_d2 <= n_st10_d1;
            if h_s(3) = '0' then n_st11 <= unsigned(q_s11); end if;
            if h_c(0) = '0' and w365(0) = '1' then n_sc00 <= unsigned(q_c00(3 downto 0)); elsif h_c(0) = '0' and w365(0) = '0' then n_sc00 <= unsigned(q_c00(7 downto 4)); end if;
            n_sc00_d1 <= n_sc00;
            n_sc00_d2 <= n_sc00_d1;
            if h_c(1) = '0' and w365(0) = '1' then n_sc01 <= unsigned(q_c01(3 downto 0)); elsif h_c(1) = '0' and w365(0) = '0' then n_sc01 <= unsigned(q_c01(7 downto 4)); end if;
            if h_c(2) = '0' and w365(0) = '1' then n_sc10 <= unsigned(q_c10(3 downto 0)); elsif h_c(2) = '0' and w365(0) = '0' then n_sc10 <= unsigned(q_c10(7 downto 4)); end if;
            n_sc10_d1 <= n_sc10;
            n_sc10_d2 <= n_sc10_d1;
            if h_c(3) = '0' and w365(0) = '1' then n_sc11 <= unsigned(q_c11(3 downto 0)); elsif h_c(3) = '0' and w365(0) = '0' then n_sc11 <= unsigned(q_c11(7 downto 4)); end if;
            n_tr <= w370;
            n_tr_d1 <= n_tr;
            n_tr_d2 <= n_tr_d1;
            n_tr_d3 <= n_tr_d2;
            n_tr_d4 <= n_tr_d3;
            n_tr_d5 <= n_tr_d4;
            n_tr_d6 <= n_tr_d5;
            n_tr_d7 <= n_tr_d6;
            n_tr_d8 <= n_tr_d7;
            n_ls <= w383;
            n_ls_d1 <= n_ls;
            n_ls_d2 <= n_ls_d1;
            n_ls_d3 <= n_ls_d2;
            n_ls_d4 <= n_ls_d3;
            n_ls_d5 <= n_ls_d4;
            n_ls_d6 <= n_ls_d5;
            n_ls_d7 <= n_ls_d6;
            n_ls_d8 <= n_ls_d7;
            n_ls_d9 <= n_ls_d8;
            n_ls_d10 <= n_ls_d9;
            n_ls_d11 <= n_ls_d10;
            n_l_yd0 <= w384;
            n_l_yd1 <= w385;
            n_l_cd0 <= w386;
            n_l_cd1 <= w387;
            n_l_ym0 <= w389;
            n_l_ym1 <= w391;
            n_l_cm0 <= w393;
            n_l_cm1 <= w395;
            n_l_yh0 <= w398;
            n_l_yh0_d1 <= n_l_yh0;
            n_l_yh0_d2 <= n_l_yh0_d1;
            n_l_yh0_d3 <= n_l_yh0_d2;
            n_l_yh1 <= w401;
            n_l_ch0 <= w404;
            n_l_ch0_d1 <= n_l_ch0;
            n_l_ch0_d2 <= n_l_ch0_d1;
            n_l_ch0_d3 <= n_l_ch0_d2;
            n_l_ch1 <= w407;
            n_l_ye <= w408;
            n_l_ce <= w409;
            n_l_yg_0 <= w411;
            n_l_yg_1 <= w413;
            n_l_cg_0 <= w415;
            n_l_cg_1 <= w417;
            n_l_yg <= w420;
            n_l_cg <= w423;
            n_l_y <= w425;
            n_l_y_d1 <= n_l_y;
            n_l_y_d2 <= n_l_y_d1;
            n_l_y_d3 <= n_l_y_d2;
            n_l_y_d4 <= n_l_y_d3;
            n_l_c <= w427;
            n_l_c_d1 <= n_l_c;
            n_l_c_d2 <= n_l_c_d1;
            n_l_c_d3 <= n_l_c_d2;
            if p_ax(30) = '1' then
                n_xoxxxxxxxxxxxxx <= n_xoxxxxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_tk <= w429;
            n_tk_d1 <= n_tk;
            n_tk_d2 <= n_tk_d1;
            n_tk_d3 <= n_tk_d2;
            n_pl <= w431;
            n_kh <= w433;
            n_td <= w434;
            n_yp_0 <= w436;
            n_yp_1 <= w438;
            n_kp_0 <= w440;
            n_kp_1 <= w442;
            n_tm_0 <= w444;
            n_tm_1 <= w446;
            n_yp <= w449;
            n_yw <= w451;
            n_kp <= w454;
            n_tm <= w457;
            n_yq <= w462;
            n_k3 <= w467;
            n_k3_d1 <= n_k3;
            n_k3_d2 <= n_k3_d1;
            n_k3_d3 <= n_k3_d2;
            n_k3_d4 <= n_k3_d3;
            n_k3_d5 <= n_k3_d4;
            n_k3_d6 <= n_k3_d5;
            n_k3_d7 <= n_k3_d6;
            n_k3_d8 <= n_k3_d7;
            n_ta <= w475;
            n_y3 <= w480;
            n_y3_d1 <= n_y3;
            n_y3_d2 <= n_y3_d1;
            n_y3_d3 <= n_y3_d2;
            n_y3_d4 <= n_y3_d3;
            n_tg_0 <= w482;
            n_tg_1 <= w484;
            n_tg <= w487;
            n_gg <= w488;
            n_gh <= w490;
            n_gh_d1 <= n_gh;
            n_sh_y_0 <= w492;
            n_sh_y_1 <= w494;
            n_gs <= w495;
            if p_ax(41) = '1' then
                n_xoxxxxxxxxxxxxxxx <= n_xoxxxxxxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_sh_y <= w498;
            n_gk <= w501;
            n_sh_ys <= w508;
            n_sh_ys_d1 <= n_sh_ys;
            n_sh_ys_d2 <= n_sh_ys_d1;
            n_sh_ys_d3 <= n_sh_ys_d2;
            n_sh_ys_d4 <= n_sh_ys_d3;
            n_sh_ys_d5 <= n_sh_ys_d4;
            n_sh_ys_d6 <= n_sh_ys_d5;
            n_sh_ys_d7 <= n_sh_ys_d6;
            if p_ax(43) = '1' then
                n_xoxxxxxxxxxxxxxx <= n_xoxxxxxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_sh_c_0 <= w511;
            n_sh_c_1 <= w513;
            n_kf <= w516;
            n_sh_c <= w519;
            n_sh_cs <= w522;
            n_z_k <= w524;
            n_z_k_d1 <= n_z_k;
            n_z_k_d2 <= n_z_k_d1;
            n_z_k_d3 <= n_z_k_d2;
            n_z_l <= w526;
            n_z_m <= w528;
            n_z_a <= w529;
            n_z_ca <= w530;
            n_z_s <= w532;
            n_z_c <= w535;
            n_z_c_d1 <= n_z_c;
            n_z_c_d2 <= n_z_c_d1;
            n_z_3 <= w537;
            n_z_0 <= w538;
            if p_ax(51) = '1' then
                n_xoxxxxxxxxxxxxxxxx <= n_xoxxxxxxxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_oy <= w546;
            n_ou <= w556;
            n_ov <= w565;
        end if;
    end process;

    data_out.y       <= std_logic_vector(n_oy);
    data_out.u       <= std_logic_vector(n_ou);
    data_out.v       <= std_logic_vector(n_ov);
    data_out.avid    <= p_av(C_T);
    data_out.field_n <= s_syo(2);
    data_out.vsync_n <= s_syo(1);
    data_out.hsync_n <= s_syo(0);

end architecture wobbulator;
