-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Planetoid
-- Author:              czartroniks
--
-- The camera lifts off, looks down, and the picture bends round until it is the surface of a small world, with a glowing sky and stars. The other way round it
-- is a tunnel, with the sky at the end.
--
-- Engine:
--   picture   stored whole at 128 x 128 points (4 bits, sharpened, dithered; colour 64 x 32), read anywhere, straight lines in between
--   the world a ball seen from above its south pole (stereographic: circles stay circles). Where the camera looks is a matter of where that pole lies on the
--             screen; seen from the pole two sums of the second order along the line hold everything: the distance squared, and how far a place lies "ahead"
--   round it  atan2 of two such numbers; up: log of the distance squared less log of the two numbers' own distance (a small table), then the same arc tangent table.
--             Logarithms by shift and small tables, no block RAM. Round on even pixels, up on odd ones, through one table and one multiplier
--   sky       brightness halves with the height above the horizon (a shift and straight lines), the same glow lies on the ground; stars from the bits of the place
--
-- Latency: 64 clocks in every mode. processing_delay_clks = 64.
--
-- Controls:
--   registers_in(0)     K1  Copies        how many times the picture goes round the world, one to five (each time with its mirror image)
--   registers_in(1)     K2  Spin          how fast the world turns
--   registers_in(2)     K3  Closeness     from a small world far away to one that fills the screen
--   registers_in(3)     K4  Sky           colour of the sky and the glow of the horizon. At 0 a pale grey-blue
--   registers_in(4)     K5  Height        how high the picture reaches up into the sky
--   registers_in(5)     K6  Camera        strength of the camera over the printed test sheet
--   registers_in(6)(0)  S7  View          Look Down / Look Up: the world below, or a tunnel with the sky at its end
--   registers_in(6)(1)  S8  Tumble        Steady / Tumble: the camera sways and rolls
--   registers_in(6)(2)  S9  Corkscrew     Off / On: the world is wound up like a screw
--   registers_in(6)(3)  S10 Sun           Day / Night Side: daylight everywhere, or a sun that goes round
--   registers_in(6)(4)  S11 Source        Video / Osc: the test sheet alone
--   registers_in(7)     P12 Lift Off      from a hand's width above the picture to high over the world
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

architecture planetoid of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 64;
    constant C_T  : natural := 60;    -- the pipeline's last clock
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
    --| XS = [-30768, -30768, -30792, -23136, -23136, -23136, -23136]
    --| QC = [28890, 28890, 28935, 16335, 16335, 16335, 16335]
    --| LN = [0, 2048, 3246, 4096, 4755]
    --| LR = [15503, 17371, 18506, 19324, 19964]
    --| SX = [27034, 27034, 27034, 19661, 19661]
    --| NP = [6553, 13107, 19660, 26214, 32767]
    --| TY = [77, 227, 150, 179, 29, 106, 77]
    --| TR = [124, 21, -107, -124, -21, 107, 124]
    --| TB = [-43, -124, -85, 43, 124, 85, -43]
    --| xs = XS[i]
    --| qc = QC[i]
    --| g3 = g3 + ((k3 - g3) >> 2)
    --| g4 = g4 + ((k4 - g4) >> 2)
    --| g5 = g5 + ((k5 - g5) >> 2)
    --| g12 = g12 + ((p12 - g12) >> 2)
    --| if abs(k1 - h1) >= 160:
    --|     h1 = k1
    --| # e: how far the camera has lifted off (32768 = all the way). ln: log2 of the copies round the world (2048 = an octave), at the start only one
    --| j = (h1 * 0.1559) >> 10
    --| p = g12 * 0.998
    --| e = ((p * p) * (24574 - (p >> 1))) << 2
    --| s = min((e * SX[j]) << 1, 16383) << 1
    --| ln = LN[j] * s
    --| # lr: log2 of the world's radius in units
    --| z = g3 * 0.05105 - 586 - (g3 * g3) * 0.0095
    --| l0 = 21003 + z + ln
    --| j = g3 >> 13
    --| l1 = LR[j]
    --| l1 = l1 + (LR[j + 1] - l1) * ((g3 - (j << 13)) << 2)
    --| lr = l0 + (l1 - l0) * e
    --| # the camera's pitch a and roll
    --| a = e >> 1
    --| ro = 0
    --| pha = raw(pha + fs * 0.00458)
    --| phb = raw(phb + fs * 0.003209)
    --| phs = raw(phs + fs * 0.00407)
    --| if s8 < 0:
    --|     a = a + (sin(phb) * e) * 0.17508
    --|     ro = sin(pha) * (e * 0.85 + 4915) * 0.25465
    --| sa = sin(a)
    --| ca = sin(raw(a + 16384))
    --| sr = sin(ro)
    --| cr = sin(raw(ro + 16384))
    --| # where the pole lies: rd from the middle of the screen (1/8 unit)
    --| t = div(abs(ca) >> 1, (sa >> 1) + 16384)
    --| rd = ex(lr + 6144) * t
    --| if ca < 0:
    --|     rd = 0 - rd
    --| kk = (ca * ex(22528 - lr + 22528)) << 2
    --| lc = (lr >> 1) + 6144 - sa * 0.04208 + (sa * sa) * 0.01083
    --| px = 0 - rd * sr
    --| px = (px >> 1) << 1
    --| py = rd * cr
    --| w = (xs >> 2) - px
    --| q = px << 2
    --| qh = (qc >> 1) - (xs * q) + ((q * q) >> 1) + 1
    --| dn = w + 4
    --| sx = cr >> 3
    --| z = sr >> 1
    --| tq = 0 - (kk >> 4)
    --| if tc >= 2:
    --|     dn = w + ((w + 1) >> 1) + 9
    --|     sx = cr * 0.1875
    --|     z = sr * 0.75
    --|     tq = 0 - kk * 0.140625
    --|     if tc >= 3:
    --|         dn = w + w + 16
    --|         sx = cr >> 2
    --|         z = sr
    --|         tq = 0 - (kk >> 2)
    --| wx = w * cr
    --| wm = w * sr
    --| md = z
    --| dk = dn * kk
    --| # up: v = A - B x height; round: copies
    --| l1 = 0 - 822 - g5 * 0.0825 + (g5 * g5) * 0.02069
    --| q = ex(l1 + 30006)
    --| if s7 >= 0:
    --|     q = 16384 - q
    --| z = 8192 + (q - 8192) * e
    --| q = ln - 1682
    --| q = ex(q + (l1 - q) * e + 17717)
    --| if s7 >= 0:
    --|     q = 0 - q
    --| bv = q
    --| v0 = (z >> 3) - 8 - (q << 3)
    --| bu = ex(ln + 16384)
    --| q = 0
    --| if s9 < 0:
    --|     q = e * 0.0045
    --| tw = q
    --| # it turns
    --| r = (((k2 * k2) * 0.411 + 333) * fs) * NP[j]
    --| fr = fr + r
    --| q = fr >> 3
    --| fr = fr - (q << 3)
    --| u16 = raw(u16 + q)
    --| u0 = raw(u16 + 16256)
    --| sn = (phs >> 8)
    --| # the colour of the sky
    --| if g4 >= 328:
    --|     q = g4 * 0.1874
    --|     j = q >> 10
    --|     q = (q - (j << 10)) << 5
    --|     m = j + 1
    --|     z = TY[j]
    --|     ky = (z + (TY[m] - z) * q) >> 3
    --|     z = TR[j]
    --|     kr = (z + (TR[m] - z) * q) >> 2
    --|     z = TB[j]
    --|     kb = (z + (TB[m] - z) * q) >> 2
    --| else:
    --|     ky = 22
    --|     kr = 0 - 3
    --|     kb = 4
    --| y = (lp >> 3) - 17280
    --| dy = lp >> 2
    --| yg = y
    --| dg = dy
    --| if s7 < 0:
    --|     yg = 0 - y
    --|     dg = 0 - dy
    --| while True:
    --|     yy = (yg >> 2) - py
    --|     q = abs(yy)
    --|     if q < 8190:
    --|         q = q << 2
    --|         q = q * q
    --|         n1 = q
    --|         n8 = 0
    --|         q = q >> 3
    --|     else:
    --|         q = (q * q) << 1
    --|         n1 = 0
    --|         n8 = q
    --|     q = ((qh >> 2) + q) * kk
    --|     m1 = wm - q - q - yy * cr
    --|     x1 = wx + yy * sr
    --|     sqv = y * y + x0 + srt
    --|     wait()
    --|     sy = y
    --|     sh = y + sht
    --|     sq = sqv
    --|     n_0 = qh + qh + n1 + n8 + n8 + n8 + n8 + n8 + n8 + n8 + n8 + 7
    --|     n_d = dn
    --|     m_0 = m1
    --|     m_d = md - dk - dk - dk - dk
    --|     x_0 = x1
    --|     x_s = sx
    --|     y = y + dy
    --|     yg = yg + dg
    --| def ex(v):
    --|     # 2 to the power of v / 2048
    --|     i = v >> 11
    --|     f = (v - (i << 11)) << 4
    --|     m = f * 0.32829 + (f * f) * 0.17171 + 16384
    --|     while i < 14:
    --|         m = m >> 1
    --|         i = i + 1
    --|     return m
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
        x"080D", x"83AF", x"8803", x"07F8", x"83B7", x"07F0", x"83BF", x"033B",  -- 000
        x"880A", x"080C", x"D010", x"0805", x"433C", x"133D", x"433E", x"880A",  -- 008
        x"0807", x"433F", x"83C7", x"03C6", x"33C7", x"83C6", x"0807", x"4340",  -- 016
        x"83C7", x"03C5", x"33C7", x"83C5", x"03AF", x"8803", x"07E8", x"83CF",  -- 024
        x"07E0", x"83CE", x"0802", x"33CD", x"4341", x"13CD", x"83CD", x"0803",  -- 032
        x"33D7", x"4341", x"13D7", x"83D7", x"0804", x"33D6", x"4341", x"13D6",  -- 040
        x"83D6", x"0806", x"33D5", x"4341", x"13D5", x"83D5", x"0800", x"33DF",  -- 048
        x"E03C", x"83C7", x"033B", x"33C7", x"3342", x"D040", x"0800", x"83DF",  -- 056
        x"03DF", x"4343", x"433E", x"83DE", x"03D5", x"4344", x"83DD", x"433C",  -- 064
        x"83C7", x"0345", x"33C7", x"83E7", x"03DD", x"43DD", x"43E7", x"1810",  -- 072
        x"1810", x"83EF", x"03DE", x"8803", x"03EF", x"47C8", x"1810", x"3346",  -- 080
        x"D05A", x"033B", x"1346", x"1810", x"83F7", x"03DE", x"8803", x"07D8",  -- 088
        x"43F7", x"83FF", x"03CD", x"43CD", x"4347", x"83C7", x"03CD", x"4348",  -- 096
        x"3349", x"33C7", x"8303", x"034A", x"1303", x"13FF", x"8304", x"03CD",  -- 104
        x"434B", x"83DE", x"8803", x"07D0", x"8305", x"03DE", x"1810", x"1810",  -- 112
        x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 120
        x"1810", x"1810", x"1810", x"83C7", x"03CD", x"33C7", x"1810", x"1810",  -- 128
        x"83E7", x"03DE", x"134C", x"8803", x"07D0", x"3305", x"43E7", x"1305",  -- 136
        x"8305", x"3304", x"43EF", x"1304", x"8306", x"03EF", x"433C", x"8307",  -- 144
        x"033B", x"8308", x"0807", x"434D", x"1309", x"83C7", x"03C7", x"8309",  -- 152
        x"0807", x"434E", x"130A", x"83C7", x"03C7", x"830A", x"0807", x"434F",  -- 160
        x"130B", x"83C7", x"03C7", x"830B", x"0809", x"E0C3", x"030A", x"830C",  -- 168
        x"0350", x"82BB", x"C29D", x"43EF", x"4351", x"1307", x"8307", x"03EF",  -- 176
        x"4352", x"1353", x"83C7", x"0309", x"830C", x"0354", x"82BB", x"C29D",  -- 184
        x"43C7", x"4355", x"8308", x"0307", x"830C", x"0356", x"82BB", x"C29D",  -- 192
        x"830D", x"0307", x"133C", x"83C7", x"03C7", x"830C", x"0357", x"82BB",  -- 200
        x"C29D", x"830E", x"0308", x"830C", x"0358", x"82BB", x"C29D", x"830F",  -- 208
        x"0308", x"133C", x"83C7", x"03C7", x"830C", x"0359", x"82BB", x"C29D",  -- 216
        x"8310", x"030E", x"E0E6", x"83C7", x"033B", x"33C7", x"433C", x"83E7",  -- 224
        x"030D", x"433C", x"133C", x"8311", x"03E7", x"8312", x"035A", x"82D8",  -- 232
        x"C2BC", x"8313", x"0306", x"135B", x"8314", x"035C", x"8302", x"C2D9",  -- 240
        x"4313", x"8315", x"030E", x"E0FF", x"033B", x"3315", x"8315", x"035D",  -- 248
        x"3306", x"135D", x"8314", x"035E", x"8302", x"C2D9", x"430E", x"1810",  -- 256
        x"1810", x"8316", x"030D", x"430D", x"435F", x"83C7", x"030D", x"4360",  -- 264
        x"83E7", x"0306", x"433C", x"135B", x"33E7", x"13C7", x"8818", x"0315",  -- 272
        x"430F", x"83C7", x"033B", x"33C7", x"8317", x"433C", x"1810", x"8317",  -- 280
        x"0315", x"4310", x"8318", x"03CF", x"4341", x"3317", x"8319", x"0317",  -- 288
        x"1810", x"1810", x"831A", x"431A", x"433C", x"83C7", x"03CF", x"431A",  -- 296
        x"83E7", x"03CE", x"433C", x"33E7", x"13C7", x"134C", x"831B", x"0319",  -- 304
        x"134B", x"831C", x"0310", x"4361", x"831D", x"030F", x"433C", x"8303",  -- 312
        x"0316", x"4362", x"83C7", x"033B", x"33C7", x"8812", x"080D", x"3363",  -- 320
        x"D16D", x"0319", x"134C", x"433C", x"1319", x"1364", x"831C", x"0310",  -- 328
        x"435B", x"831D", x"030F", x"4365", x"8303", x"0316", x"4366", x"83C7",  -- 336
        x"033B", x"33C7", x"8812", x"080D", x"3367", x"D16D", x"0319", x"1319",  -- 344
        x"1368", x"831C", x"0310", x"4341", x"831D", x"030F", x"8303", x"0316",  -- 352
        x"4341", x"83C7", x"033B", x"33C7", x"8812", x"0319", x"4310", x"831E",  -- 360
        x"0319", x"430F", x"831F", x"0303", x"8320", x"031C", x"4316", x"8321",  -- 368
        x"03D6", x"43D6", x"4369", x"83C7", x"03D6", x"436A", x"83E7", x"036B",  -- 376
        x"33E7", x"13C7", x"8305", x"136C", x"8314", x"036D", x"8302", x"C2D9",  -- 384
        x"831A", x"0808", x"D18E", x"033C", x"331A", x"831A", x"031A", x"3341",  -- 392
        x"43EF", x"1341", x"8303", x"03FF", x"336E", x"831A", x"0305", x"331A",  -- 400
        x"43EF", x"131A", x"136F", x"8314", x"0370", x"8302", x"C2D9", x"831A",  -- 408
        x"0808", x"D1A5", x"033B", x"331A", x"831A", x"031A", x"8842", x"1810",  -- 416
        x"1810", x"1810", x"83C7", x"0303", x"4361", x"3371", x"33C7", x"8828",  -- 424
        x"03FF", x"133C", x"8314", x"0372", x"8302", x"C2D9", x"8881", x"033B",  -- 432
        x"831A", x"080A", x"E1BE", x"03EF", x"4373", x"831A", x"031A", x"8824",  -- 440
        x"03DE", x"8803", x"0801", x"4801", x"4374", x"1375", x"4807", x"47C0",  -- 448
        x"8322", x"0323", x"1322", x"8323", x"4361", x"831A", x"1810", x"1810",  -- 456
        x"1810", x"83C7", x"0323", x"33C7", x"8323", x"0324", x"131A", x"83C7",  -- 464
        x"03C7", x"8324", x"1376", x"83C7", x"03C7", x"8844", x"030B", x"4377",  -- 472
        x"8848", x"03D7", x"3378", x"D224", x"03D7", x"4379", x"831A", x"433E",  -- 480
        x"83DE", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 488
        x"1810", x"1810", x"1810", x"83C7", x"031A", x"33C7", x"1810", x"1810",  -- 496
        x"1810", x"1810", x"1810", x"831A", x"03DE", x"134C", x"8325", x"03DE",  -- 504
        x"8803", x"07B8", x"8303", x"0325", x"8803", x"07B8", x"3303", x"431A",  -- 512
        x"1303", x"4361", x"8882", x"03DE", x"8803", x"07B0", x"8303", x"0325",  -- 520
        x"8803", x"07B0", x"3303", x"431A", x"1303", x"4341", x"8830", x"03DE",  -- 528
        x"8803", x"07A8", x"8303", x"0325", x"8803", x"07A8", x"3303", x"431A",  -- 536
        x"1303", x"4341", x"8901", x"C22A", x"037A", x"8882", x"037B", x"8830",  -- 544
        x"034B", x"8901", x"03B7", x"4361", x"337C", x"8326", x"03B7", x"4341",  -- 552
        x"8327", x"0326", x"8328", x"0327", x"8329", x"0808", x"E23D", x"033B",  -- 560
        x"3326", x"8328", x"033B", x"3327", x"8329", x"0328", x"4341", x"3318",  -- 568
        x"832A", x"E245", x"83C7", x"033B", x"33C7", x"831A", x"337D", x"E255",  -- 576
        x"031A", x"1810", x"1810", x"831A", x"431A", x"831A", x"832B", x"033B",  -- 584
        x"832C", x"031A", x"4361", x"831A", x"C25D", x"031A", x"431A", x"1810",  -- 592
        x"831A", x"033B", x"832B", x"031A", x"832C", x"031B", x"4341", x"131A",  -- 600
        x"4316", x"831A", x"032A", x"4310", x"83C7", x"031F", x"331A", x"331A",  -- 608
        x"33C7", x"832D", x"032A", x"430F", x"131E", x"832E", x"0326", x"4326",  -- 616
        x"13BF", x"13C5", x"832F", x"A000", x"0326", x"8806", x"13C6", x"8805",  -- 624
        x"032F", x"8809", x"031B", x"131B", x"132B", x"132C", x"132C", x"132C",  -- 632
        x"132C", x"132C", x"132C", x"132C", x"132C", x"137E", x"8811", x"031C",  -- 640
        x"880C", x"032D", x"8821", x"0320", x"3321", x"3321", x"3321", x"3321",  -- 648
        x"8814", x"032E", x"8822", x"031D", x"8841", x"0326", x"1327", x"8326",  -- 656
        x"0328", x"1329", x"8328", x"C23D", x"C29C", x"030C", x"333C", x"D2A4",  -- 664
        x"037F", x"330C", x"830C", x"C2AA", x"030C", x"3380", x"E2AA", x"0381",  -- 672
        x"330C", x"830C", x"030C", x"130C", x"830C", x"430C", x"8330", x"4382",  -- 680
        x"8331", x"0383", x"3331", x"4330", x"8332", x"0384", x"3332", x"8333",  -- 688
        x"030C", x"4333", x"1810", x"C29D", x"033B", x"8334", x"0385", x"8335",  -- 696
        x"033B", x"3335", x"E2D7", x"0334", x"1334", x"8334", x"0312", x"1312",  -- 704
        x"3311", x"8336", x"D2D0", x"8312", x"0334", x"134C", x"8334", x"C2D3",  -- 712
        x"0312", x"1312", x"8312", x"0335", x"334C", x"8335", x"C2C0", x"0334",  -- 720
        x"C2BC", x"0314", x"4368", x"8337", x"1810", x"1810", x"1810", x"1810",  -- 728
        x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"8338",  -- 736
        x"0314", x"3338", x"1810", x"1810", x"1810", x"1810", x"8339", x"4339",  -- 744
        x"4386", x"8338", x"0339", x"4387", x"1338", x"133C", x"833A", x"0337",  -- 752
        x"3388", x"E301", x"033A", x"433C", x"833A", x"0337", x"134C", x"8337",  -- 760
        x"C2F7", x"033A", x"C2D9", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 768
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 776
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 784
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 792
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 800
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 808
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 816
        x"0000", x"0000", x"0000", x"0000", x"4000", x"0190", x"0020", x"0200",  -- 824
        x"0040", x"2000", x"00A0", x"13F5", x"7FBE", x"5FFE", x"3FFF", x"0137",  -- 832
        x"0689", x"024A", x"520B", x"0004", x"0001", x"0096", x"0069", x"0085",  -- 840
        x"C0B3", x"1669", x"6CCD", x"1333", x"C0C0", x"2098", x"C0C8", x"C0D1",  -- 848
        x"C0D7", x"C0E0", x"C0F1", x"1800", x"C0F8", x"5800", x"C106", x"0163",  -- 856
        x"0563", x"1000", x"0800", x"0002", x"0009", x"6000", x"1200", x"0003",  -- 864
        x"0010", x"02A6", x"0A8F", x"FCCA", x"7536", x"C188", x"0692", x"4535",  -- 872
        x"C19F", x"0008", x"C1B6", x"0093", x"349C", x"014D", x"3F80", x"0080",  -- 880
        x"0148", x"17FD", x"0016", x"FFFD", x"4380", x"1FFE", x"0007", x"7FFF",  -- 888
        x"C000", x"8000", x"04A7", x"292B", x"647C", x"000F", x"15FB", x"2A05",  -- 896
        x"000E", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 904
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 912
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 920
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 928
        x"FFD5", x"FF84", x"FFAB", x"002B", x"007C", x"0055", x"FFD5", x"0000",  -- 936
        x"007C", x"0015", x"FF95", x"FF84", x"FFEB", x"006B", x"007C", x"0000",  -- 944
        x"004D", x"00E3", x"0096", x"00B3", x"001D", x"006A", x"004D", x"0000",  -- 952
        x"1999", x"3333", x"4CCC", x"6666", x"7FFF", x"0000", x"0000", x"0000",  -- 960
        x"699A", x"699A", x"699A", x"4CCD", x"4CCD", x"0000", x"0000", x"0000",  -- 968
        x"3C8F", x"43DB", x"484A", x"4B7C", x"4DFC", x"0000", x"0000", x"0000",  -- 976
        x"0000", x"0800", x"0CAE", x"1000", x"1293", x"0000", x"0000", x"0000",  -- 984
        x"70DA", x"70DA", x"7107", x"3FCF", x"3FCF", x"3FCF", x"3FCF", x"0000",  -- 992
        x"87D0", x"87D0", x"87B8", x"A5A0", x"A5A0", x"A5A0", x"A5A0", x"0000",  -- 1000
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

    signal s_up, s_nt : unsigned(0 downto 0) := "0";
    signal s_dd : unsigned(14 downto 0) := (others => '0');      -- the second step of the distance squared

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
    signal o_n_0 : std_logic;
    signal o_n_d : std_logic;
    signal o_tq : std_logic;
    signal o_m_0 : std_logic;
    signal o_m_d : std_logic;
    signal o_x_0 : std_logic;
    signal o_x_s : std_logic;
    signal o_lc : std_logic;
    signal o_tw : std_logic;
    signal o_bv : std_logic;
    signal o_bu : std_logic;
    signal o_v0 : std_logic;
    signal o_u0 : std_logic;
    signal o_ky : std_logic;
    signal o_kb : std_logic;
    signal o_kr : std_logic;
    signal o_sn : std_logic;

    -- the pixel pipeline
    signal p_sh : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_sy : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_cam : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_tq : unsigned(15 downto 0) := to_unsigned(0, 16);
    signal p_lc : unsigned(14 downto 0) := to_unsigned(0, 15);
    signal p_tw : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_bv : unsigned(11 downto 0) := to_unsigned(0, 12);
    signal p_bu : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_v0 : unsigned(14 downto 0) := to_unsigned(0, 15);
    signal p_u0 : unsigned(12 downto 0) := to_unsigned(0, 13);
    signal p_ky : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_kb : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_kr : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_sn : unsigned(7 downto 0) := to_unsigned(0, 8);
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
    signal n_x_my : unsigned(12 downto 0) := (others => '0');
    signal w54 : unsigned(3 downto 0);
    signal w55 : unsigned(12 downto 0);
    signal n_x_mc : unsigned(12 downto 0) := (others => '0');
    signal w56 : unsigned(3 downto 0);
    signal w57 : unsigned(12 downto 0);
    signal n_x_ty : unsigned(8 downto 0) := (others => '0');
    signal w58 : unsigned(12 downto 0);
    signal w59 : unsigned(0 downto 0);
    signal w60 : unsigned(12 downto 0);
    signal w61 : unsigned(8 downto 0);
    signal n_x_tc : unsigned(8 downto 0) := (others => '0');
    signal w62 : unsigned(12 downto 0);
    signal w63 : unsigned(0 downto 0);
    signal w64 : unsigned(12 downto 0);
    signal w65 : unsigned(8 downto 0);
    signal n_x_wy : unsigned(7 downto 0) := (others => '0');
    signal w66 : unsigned(9 downto 0);
    signal w67 : unsigned(7 downto 0);
    signal n_x_wc : unsigned(7 downto 0) := (others => '0');
    signal w68 : unsigned(8 downto 0);
    signal w69 : unsigned(7 downto 0);
    signal n_m : unsigned(22 downto 0) := (others => '0');
    signal r_m : unsigned(23 downto 0) := (others => '0');
    signal n_x : unsigned(23 downto 0) := (others => '0');
    signal r_x : unsigned(23 downto 0) := (others => '0');
    signal r_x_l : std_logic := '0';
    signal n_xo : unsigned(1 downto 0) := (others => '0');
    signal n_xb : unsigned(14 downto 0) := (others => '0');
    signal w70 : unsigned(15 downto 0);
    signal w71 : unsigned(0 downto 0);
    signal w72 : unsigned(15 downto 0);
    signal w73 : unsigned(14 downto 0);
    signal w74 : unsigned(0 downto 0);
    signal w75 : unsigned(14 downto 0);
    signal w76 : unsigned(0 downto 0);
    signal w77 : unsigned(14 downto 0);
    signal w78 : unsigned(13 downto 0);
    signal w79 : unsigned(14 downto 0);
    signal n_ms : unsigned(0 downto 0) := (others => '0');
    signal w80 : unsigned(0 downto 0);
    signal n_ms_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_ms_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_ms_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_ms_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_ms_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_ms_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_ms_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_ms_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_ms_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_ms_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_ms_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_ms_d12 : unsigned(0 downto 0) := (others => '0');
    signal n_ms_d13 : unsigned(0 downto 0) := (others => '0');
    signal n_ms_d14 : unsigned(0 downto 0) := (others => '0');
    signal n_ms_d15 : unsigned(0 downto 0) := (others => '0');
    signal n_ms_d16 : unsigned(0 downto 0) := (others => '0');
    signal n_ms_d17 : unsigned(0 downto 0) := (others => '0');
    signal n_ms_d18 : unsigned(0 downto 0) := (others => '0');
    signal n_xsx : unsigned(0 downto 0) := (others => '0');
    signal w81 : unsigned(0 downto 0);
    signal n_xsx_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_xsx_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_xsx_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_xsx_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_xsx_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_xsx_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_xsx_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_xsx_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_xsx_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_xsx_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_xsx_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_xsx_d12 : unsigned(0 downto 0) := (others => '0');
    signal n_xsx_d13 : unsigned(0 downto 0) := (others => '0');
    signal n_xsx_d14 : unsigned(0 downto 0) := (others => '0');
    signal n_xsx_d15 : unsigned(0 downto 0) := (others => '0');
    signal n_xsx_d16 : unsigned(0 downto 0) := (others => '0');
    signal n_xsx_d17 : unsigned(0 downto 0) := (others => '0');
    signal n_xsx_d18 : unsigned(0 downto 0) := (others => '0');
    signal n_lb_x1 : unsigned(13 downto 0) := (others => '0');
    signal w82 : unsigned(6 downto 0);
    signal w83 : unsigned(7 downto 0);
    signal w84 : unsigned(14 downto 0);
    signal w85 : unsigned(7 downto 0);
    signal w86 : unsigned(0 downto 0);
    signal w87 : unsigned(0 downto 0);
    signal w88 : unsigned(14 downto 0);
    signal w89 : unsigned(10 downto 0);
    signal w90 : unsigned(3 downto 0);
    signal w91 : unsigned(14 downto 0);
    signal w92 : unsigned(3 downto 0);
    signal w93 : unsigned(0 downto 0);
    signal w94 : unsigned(0 downto 0);
    signal w95 : unsigned(14 downto 0);
    signal w96 : unsigned(13 downto 0);
    signal n_lb_s1 : unsigned(1 downto 0) := (others => '0');
    signal w97 : unsigned(1 downto 0);
    signal n_lb_s1_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_lb_x3 : unsigned(10 downto 0) := (others => '0');
    signal w98 : unsigned(11 downto 0);
    signal w99 : unsigned(1 downto 0);
    signal w100 : unsigned(13 downto 0);
    signal w101 : unsigned(1 downto 0);
    signal w102 : unsigned(0 downto 0);
    signal w103 : unsigned(0 downto 0);
    signal w104 : unsigned(13 downto 0);
    signal w105 : unsigned(11 downto 0);
    signal w106 : unsigned(10 downto 0);
    signal w107 : unsigned(0 downto 0);
    signal w108 : unsigned(11 downto 0);
    signal w109 : unsigned(0 downto 0);
    signal w110 : unsigned(0 downto 0);
    signal w111 : unsigned(0 downto 0);
    signal w112 : unsigned(11 downto 0);
    signal w113 : unsigned(10 downto 0);
    signal n_lb_s3 : unsigned(1 downto 0) := (others => '0');
    signal w114 : unsigned(1 downto 0);
    signal n_n : unsigned(24 downto 0) := (others => '0');
    signal r_n : unsigned(14 downto 0) := (others => '0');
    signal n_lb_k : unsigned(6 downto 0) := (others => '0');
    signal w115 : unsigned(9 downto 0);
    signal w116 : unsigned(5 downto 0);
    signal w117 : unsigned(6 downto 0);
    signal n_lb_c : unsigned(2 downto 0) := (others => '0');
    signal w118 : unsigned(2 downto 0);
    signal w119 : unsigned(2 downto 0);
    signal w120 : unsigned(5 downto 0);
    signal w121 : unsigned(2 downto 0);
    signal n_lb_v : unsigned(13 downto 0) := (others => '0');
    signal w122 : unsigned(3 downto 0);
    signal w123 : unsigned(3 downto 0);
    signal w124 : unsigned(13 downto 0);
    signal n_lb_v_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_la_x1 : unsigned(17 downto 0) := (others => '0');
    signal w125 : unsigned(22 downto 0);
    signal w126 : unsigned(6 downto 0);
    signal w127 : unsigned(15 downto 0);
    signal w128 : unsigned(22 downto 0);
    signal w129 : unsigned(15 downto 0);
    signal w130 : unsigned(0 downto 0);
    signal w131 : unsigned(0 downto 0);
    signal w132 : unsigned(22 downto 0);
    signal w133 : unsigned(14 downto 0);
    signal w134 : unsigned(7 downto 0);
    signal w135 : unsigned(22 downto 0);
    signal w136 : unsigned(7 downto 0);
    signal w137 : unsigned(0 downto 0);
    signal w138 : unsigned(0 downto 0);
    signal w139 : unsigned(22 downto 0);
    signal w140 : unsigned(17 downto 0);
    signal n_la_s1 : unsigned(1 downto 0) := (others => '0');
    signal w141 : unsigned(1 downto 0);
    signal n_la_s1_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_la_s1_d2 : unsigned(1 downto 0) := (others => '0');
    signal n_lb_kc : unsigned(7 downto 0) := (others => '0');
    signal w142 : unsigned(7 downto 0);
    signal n_nr : unsigned(0 downto 0) := (others => '0');
    signal w143 : unsigned(13 downto 0);
    signal w144 : unsigned(0 downto 0);
    signal w145 : unsigned(0 downto 0);
    signal n_nr_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_nr_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_nr_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_nr_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_nr_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_nr_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_nr_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_la_x3 : unsigned(11 downto 0) := (others => '0');
    signal w146 : unsigned(13 downto 0);
    signal w147 : unsigned(3 downto 0);
    signal w148 : unsigned(17 downto 0);
    signal w149 : unsigned(3 downto 0);
    signal w150 : unsigned(0 downto 0);
    signal w151 : unsigned(0 downto 0);
    signal w152 : unsigned(17 downto 0);
    signal w153 : unsigned(13 downto 0);
    signal w154 : unsigned(11 downto 0);
    signal w155 : unsigned(1 downto 0);
    signal w156 : unsigned(13 downto 0);
    signal w157 : unsigned(1 downto 0);
    signal w158 : unsigned(0 downto 0);
    signal w159 : unsigned(0 downto 0);
    signal w160 : unsigned(13 downto 0);
    signal w161 : unsigned(11 downto 0);
    signal n_la_s3 : unsigned(1 downto 0) := (others => '0');
    signal w162 : unsigned(1 downto 0);
    signal n_la_s3_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_lb : unsigned(13 downto 0) := (others => '0');
    signal w163 : unsigned(15 downto 0);
    signal w164 : unsigned(13 downto 0);
    signal n_lb_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_lb_d2 : unsigned(13 downto 0) := (others => '0');
    signal n_lb_d3 : unsigned(13 downto 0) := (others => '0');
    signal n_la_x4 : unsigned(10 downto 0) := (others => '0');
    signal w165 : unsigned(10 downto 0);
    signal w166 : unsigned(0 downto 0);
    signal w167 : unsigned(11 downto 0);
    signal w168 : unsigned(0 downto 0);
    signal w169 : unsigned(0 downto 0);
    signal w170 : unsigned(0 downto 0);
    signal w171 : unsigned(11 downto 0);
    signal w172 : unsigned(10 downto 0);
    signal n_la_s4 : unsigned(0 downto 0) := (others => '0');
    signal w173 : unsigned(0 downto 0);
    signal n_xox : unsigned(1 downto 0) := (others => '0');
    signal n_dt_d : unsigned(14 downto 0) := (others => '0');
    signal w174 : unsigned(14 downto 0);
    signal n_la_k : unsigned(6 downto 0) := (others => '0');
    signal w175 : unsigned(9 downto 0);
    signal w176 : unsigned(5 downto 0);
    signal w177 : unsigned(6 downto 0);
    signal n_la_c : unsigned(2 downto 0) := (others => '0');
    signal w178 : unsigned(2 downto 0);
    signal w179 : unsigned(2 downto 0);
    signal w180 : unsigned(5 downto 0);
    signal w181 : unsigned(2 downto 0);
    signal n_la_v : unsigned(14 downto 0) := (others => '0');
    signal w182 : unsigned(4 downto 0);
    signal w183 : unsigned(4 downto 0);
    signal w184 : unsigned(14 downto 0);
    signal n_la_v_d1 : unsigned(14 downto 0) := (others => '0');
    signal n_dt : unsigned(14 downto 0) := (others => '0');
    signal w185 : unsigned(0 downto 0);
    signal w186 : unsigned(14 downto 0);
    signal n_dt_d1 : unsigned(14 downto 0) := (others => '0');
    signal n_dt_d2 : unsigned(14 downto 0) := (others => '0');
    signal n_dt_d3 : unsigned(14 downto 0) := (others => '0');
    signal n_dt_d4 : unsigned(14 downto 0) := (others => '0');
    signal n_la_kc : unsigned(7 downto 0) := (others => '0');
    signal w187 : unsigned(7 downto 0);
    signal n_lh : unsigned(13 downto 0) := (others => '0');
    signal w188 : unsigned(0 downto 0);
    signal w189 : unsigned(13 downto 0);
    signal n_lh_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_la : unsigned(14 downto 0) := (others => '0');
    signal w190 : unsigned(16 downto 0);
    signal w191 : unsigned(14 downto 0);
    signal n_gt : unsigned(7 downto 0) := (others => '0');
    type t_gt is array (0 to 511) of std_logic_vector(7 downto 0);
    constant C_gt : t_gt := (
        "11111111", "11111110", "11111100", "11111010", "11111000", "11110110", "11110100", "11110010", "11110000", "11101110",
        "11101101", "11101011", "11101001", "11100111", "11100101", "11100011", "11100001", "11100000", "11011110", "11011100",
        "11011010", "11011000", "11010111", "11010101", "11010011", "11010001", "11010000", "11001110", "11001100", "11001011",
        "11001001", "11000111", "11000110", "11000100", "11000010", "11000001", "10111111", "10111101", "10111100", "10111010",
        "10111001", "10110111", "10110101", "10110100", "10110010", "10110001", "10101111", "10101110", "10101100", "10101011",
        "10101001", "10101000", "10100110", "10100101", "10100100", "10100010", "10100001", "10011111", "10011110", "10011101",
        "10011011", "10011010", "10011000", "10010111", "10010110", "10010100", "10010011", "10010010", "10010000", "10001111",
        "10001110", "10001101", "10001011", "10001010", "10001001", "10001000", "10000110", "10000101", "10000100", "10000011",
        "10000010", "10000000", "01111111", "01111110", "01111101", "01111100", "01111011", "01111010", "01111000", "01110111",
        "01110110", "01110101", "01110100", "01110011", "01110010", "01110001", "01110000", "01101111", "01101110", "01101101",
        "01101100", "01101011", "01101010", "01101001", "01101000", "01100111", "01100110", "01100101", "01100100", "01100011",
        "01100010", "01100001", "01100000", "01011111", "01011110", "01011101", "01011101", "01011100", "01011011", "01011010",
        "01011001", "01011000", "01010111", "01010111", "01010110", "01010101", "01010100", "01010011", "01010010", "01010010",
        "01010001", "01010000", "01001111", "01001110", "01001110", "01001101", "01001100", "01001011", "01001011", "01001010",
        "01001001", "01001001", "01001000", "01000111", "01000110", "01000110", "01000101", "01000100", "01000100", "01000011",
        "01000010", "01000010", "01000001", "01000000", "01000000", "00111111", "00111111", "00111110", "00111101", "00111101",
        "00111100", "00111100", "00111011", "00111010", "00111010", "00111001", "00111001", "00111000", "00110111", "00110111",
        "00110110", "00110110", "00110101", "00110101", "00110100", "00110100", "00110011", "00110011", "00110010", "00110010",
        "00110001", "00110001", "00110000", "00110000", "00101111", "00101111", "00101110", "00101110", "00101101", "00101101",
        "00101100", "00101100", "00101100", "00101011", "00101011", "00101010", "00101010", "00101001", "00101001", "00101000",
        "00101000", "00101000", "00100111", "00100111", "00100110", "00100110", "00100110", "00100101", "00100101", "00100101",
        "00100100", "00100100", "00100011", "00100011", "00100011", "00100010", "00100010", "00100010", "00100001", "00100001",
        "00100001", "00100000", "00100000", "00100000", "00011111", "00011111", "00011111", "00011110", "00011110", "00011110",
        "00011101", "00011101", "00011101", "00011100", "00011100", "00011100", "00011100", "00011011", "00011011", "00011011",
        "00011010", "00011010", "00011010", "00011010", "00011001", "00011001", "00011001", "00011001", "00011000", "00011000",
        "00011000", "00011000", "00010111", "00010111", "00010111", "00010111", "00010110", "00010110", "00010110", "00010110",
        "00010101", "00010101", "00010101", "00010101", "00010101", "00010100", "00010100", "00010100", "00010100", "00010100",
        "00010011", "00010011", "00010011", "00010011", "00010011", "00010010", "00010010", "00010010", "00010010", "00010010",
        "00010001", "00010001", "00010001", "00010001", "00010001", "00010000", "00010000", "00010000", "00010000", "00010000",
        "00010000", "00001111", "00001111", "00001111", "00001111", "00001111", "00001111", "00001111", "00001110", "00001110",
        "00001110", "00001110", "00001110", "00001110", "00001101", "00001101", "00001101", "00001101", "00001101", "00001101",
        "00001101", "00001101", "00001100", "00001100", "00001100", "00001100", "00001100", "00001100", "00001100", "00001011",
        "00001011", "00001011", "00001011", "00001011", "00001011", "00001011", "00001011", "00001011", "00001010", "00001010",
        "00001010", "00001010", "00001010", "00001010", "00001010", "00001010", "00001010", "00001001", "00001001", "00001001",
        "00001001", "00001001", "00001001", "00001001", "00001001", "00001001", "00001001", "00001001", "00001000", "00001000",
        "00001000", "00001000", "00001000", "00001000", "00001000", "00001000", "00001000", "00001000", "00001000", "00000111",
        "00000111", "00000111", "00000111", "00000111", "00000111", "00000111", "00000111", "00000111", "00000111", "00000111",
        "00000111", "00000111", "00000111", "00000110", "00000110", "00000110", "00000110", "00000110", "00000110", "00000110",
        "00000110", "00000110", "00000110", "00000110", "00000110", "00000110", "00000110", "00000110", "00000101", "00000101",
        "00000101", "00000101", "00000101", "00000101", "00000101", "00000101", "00000101", "00000101", "00000101", "00000101",
        "00000101", "00000101", "00000101", "00000101", "00000101", "00000101", "00000101", "00000100", "00000100", "00000100",
        "00000100", "00000100", "00000100", "00000100", "00000100", "00000100", "00000100", "00000100", "00000100", "00000100",
        "00000100", "00000100", "00000100", "00000100", "00000100", "00000100", "00000100", "00000100", "00000100", "00000100",
        "00000011", "00000011", "00000011", "00000011", "00000011", "00000011", "00000011", "00000011", "00000011", "00000011",
        "00000011", "00000011", "00000011", "00000011", "00000011", "00000011", "00000011", "00000011", "00000011", "00000011",
        "00000011", "00000011", "00000011", "00000011", "00000011", "00000011", "00000011", "00000011", "00000011", "00000011",
        "00000011", "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000010",
        "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000010",
        "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000010",
        "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000010",
        "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000001",
        "00000001", "00000001");
    signal q_gt : unsigned(7 downto 0) := (others => '0');
    signal w192 : unsigned(0 downto 0);
    signal w193 : unsigned(0 downto 0);
    signal w194 : unsigned(14 downto 0);
    signal w195 : unsigned(13 downto 0);
    signal w196 : unsigned(10 downto 0);
    signal w197 : unsigned(1 downto 0);
    signal w198 : unsigned(0 downto 0);
    signal w199 : unsigned(8 downto 0);
    signal n_l1 : unsigned(15 downto 0) := (others => '0');
    signal w200 : unsigned(15 downto 0);
    signal n_gl : unsigned(15 downto 0) := (others => '0');
    signal w201 : unsigned(8 downto 0);
    signal w202 : unsigned(15 downto 0);
    signal n_l2 : unsigned(16 downto 0) := (others => '0');
    signal w203 : unsigned(16 downto 0);
    signal n_xoxx : unsigned(1 downto 0) := (others => '0');
    signal n_tt : unsigned(16 downto 0) := (others => '0');
    signal w204 : unsigned(14 downto 0);
    signal w205 : unsigned(16 downto 0);
    signal w206 : unsigned(0 downto 0);
    signal w207 : unsigned(16 downto 0);
    signal n_tt_d1 : unsigned(16 downto 0) := (others => '0');
    signal n_tt_d2 : unsigned(16 downto 0) := (others => '0');
    signal n_tt_d3 : unsigned(16 downto 0) := (others => '0');
    signal n_tt_d4 : unsigned(16 downto 0) := (others => '0');
    signal n_tt_d5 : unsigned(16 downto 0) := (others => '0');
    signal n_an_m : unsigned(12 downto 0) := (others => '0');
    signal w208 : unsigned(0 downto 0);
    signal w209 : unsigned(0 downto 0);
    signal w210 : unsigned(16 downto 0);
    signal w211 : unsigned(15 downto 0);
    signal w212 : unsigned(2 downto 0);
    signal w213 : unsigned(0 downto 0);
    signal w214 : unsigned(12 downto 0);
    signal n_an_m_d1 : unsigned(12 downto 0) := (others => '0');
    signal n_an_m_d2 : unsigned(12 downto 0) := (others => '0');
    signal n_an_r : unsigned(15 downto 0) := (others => '0');
    type t_an_r is array (0 to 255) of std_logic_vector(15 downto 0);
    constant C_an_r : t_an_r := (
        "0000000000011100", "0000001110011100", "0000011100011100", "0000101010111100", "0000111000111100", "0001000110111100",
        "0001010100111100", "0001100010111100", "0001110000111100", "0001111110111100", "0010001100011100", "0010011010011011",
        "0010100111111011", "0010110101011011", "0011000010111011", "0011010000011011", "0011011101111011", "0011101011011010",
        "0011111000011010", "0100000101011010", "0100010010011010", "0100011111011001", "0100101011111001", "0100111000011001",
        "0101000100111001", "0101010001011000", "0101011101011000", "0101101001011000", "0101110101011000", "0110000001010111",
        "0110001100110111", "0110011000010111", "0110100011110110", "0110101110110110", "0110111010010110", "0111000100110110",
        "0111001111110101", "0111011010010101", "0111100100110101", "0111101111010100", "0111111001010100", "1000000011010100",
        "1000001101010011", "1000010110110011", "1000100000010011", "1000101001110011", "1000110011010010", "1000111100010010",
        "1001000101010010", "1001001101110001", "1001010110110001", "1001011111010001", "1001100111010000", "1001101111110000",
        "1001110111110000", "1001111111110000", "1010000111001111", "1010001111001111", "1010010110101111", "1010011101101110",
        "1010100101001110", "1010101100001110", "1010110011001110", "1010111010001101", "1011000000101101", "1011000111001101",
        "1011001101101101", "1011010100001100", "1011011010001100", "1011100000101100", "1011100110001100", "1011101100001011",
        "1011110010001011", "1011110111101011", "1011111101001011", "1100000010101011", "1100000111101010", "1100001101001010",
        "1100010010001010", "1100010111001010", "1100011100001010", "1100100000101001", "1100100101101001", "1100101010001001",
        "1100101110101001", "1100110011001001", "1100110111001000", "1100111011101000", "1100111111101000", "1101000011101000",
        "1101000111101000", "1101001011101000", "1101001111100111", "1101010011000111", "1101010111000111", "1101011010100111",
        "1101011110000111", "1101100001100111", "1101100100100111", "1101101000000110", "1101101011000110", "1101101110100110",
        "1101110001100110", "1101110100100110", "1101110111100110", "1101111010100110", "1101111101000110", "1110000000000101",
        "1110000010100101", "1110000101100101", "1110001000000101", "1110001010100101", "1110001101000101", "1110001111100101",
        "1110010010000101", "1110010100100101", "1110010110100100", "1110011001000100", "1110011011000100", "1110011101000100",
        "1110011111100100", "1110100001100100", "1110100011100100", "1110100101100100", "1110100111100100", "1110101001000100",
        "1110101011000100", "1110101101000100", "1110101110100011", "1110110000100011", "1110110010000011", "1110110011100011",
        "1110110101100011", "1110110111000011", "1110111000100011", "1110111010000011", "1110111011100011", "1110111101000011",
        "1110111110100011", "1111000000000011", "1111000001000011", "1111000010100011", "1111000100000011", "1111000101000011",
        "1111000110100010", "1111000111100010", "1111001001000010", "1111001010000010", "1111001011000010", "1111001100100010",
        "1111001101100010", "1111001110100010", "1111001111100010", "1111010000100010", "1111010001100010", "1111010010100010",
        "1111010011100010", "1111010100100010", "1111010101100010", "1111010110100010", "1111010111100010", "1111011000000010",
        "1111011001000010", "1111011010000010", "1111011010100010", "1111011011100010", "1111011100000010", "1111011101000001",
        "1111011101100001", "1111011110100001", "1111011111000001", "1111100000000001", "1111100000100001", "1111100001100001",
        "1111100010000001", "1111100010100001", "1111100011000001", "1111100100000001", "1111100100100001", "1111100101000001",
        "1111100101100001", "1111100110000001", "1111100110100001", "1111100111000001", "1111101000000001", "1111101000100001",
        "1111101001000001", "1111101001100001", "1111101010000001", "1111101010100001", "1111101010100001", "1111101011000001",
        "1111101011100001", "1111101100000001", "1111101100100001", "1111101101000001", "1111101101100001", "1111101101100001",
        "1111101110000001", "1111101110100001", "1111101111000001", "1111101111000001", "1111101111100001", "1111110000000001",
        "1111110000100001", "1111110000100001", "1111110001000001", "1111110001100001", "1111110001100001", "1111110010000001",
        "1111110010000001", "1111110010100001", "1111110011000001", "1111110011000001", "1111110011100001", "1111110011100001",
        "1111110100000001", "1111110100000001", "1111110100100000", "1111110100100000", "1111110101000000", "1111110101000000",
        "1111110101100000", "1111110101100000", "1111110110000000", "1111110110000000", "1111110110000000", "1111110110100000",
        "1111110110100000", "1111110111000000", "1111110111000000", "1111110111000000", "1111110111100000", "1111110111100000",
        "1111111000000000", "1111111000000000", "1111111000000000", "1111111000100000", "1111111000100000", "1111111000100000",
        "1111111001000000", "1111111001000000", "1111111001000000", "1111111001100000", "1111111001100000", "1111111001100000",
        "1111111001100000", "1111111010000000", "1111111010000000", "1111111010000000", "1111111010000000", "1111111010100000",
        "1111111010100000", "1111111010100000", "1111111010100000", "1111111011000000");
    signal q_an_r : unsigned(15 downto 0) := (others => '0');
    signal w215 : unsigned(7 downto 0);
    signal n_an_r_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_an_i : unsigned(9 downto 0) := (others => '0');
    signal w216 : unsigned(4 downto 0);
    signal w217 : unsigned(4 downto 0);
    signal w218 : unsigned(9 downto 0);
    signal n_an_q : unsigned(12 downto 0) := (others => '0');
    signal w219 : unsigned(10 downto 0);
    signal w220 : unsigned(11 downto 0);
    signal w221 : unsigned(5 downto 0);
    signal w222 : unsigned(12 downto 0);
    signal n_xoxxx : unsigned(1 downto 0) := (others => '0');
    signal n_xoxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_an_t : unsigned(13 downto 0) := (others => '0');
    signal w223 : unsigned(13 downto 0);
    signal w224 : unsigned(0 downto 0);
    signal w225 : unsigned(0 downto 0);
    signal w226 : unsigned(0 downto 0);
    signal w227 : unsigned(0 downto 0);
    signal w228 : unsigned(11 downto 0);
    signal w229 : unsigned(14 downto 0);
    signal w230 : unsigned(12 downto 0);
    signal w231 : unsigned(0 downto 0);
    signal w232 : unsigned(13 downto 0);
    signal n_an : unsigned(14 downto 0) := (others => '0');
    signal w233 : unsigned(14 downto 0);
    signal w234 : unsigned(0 downto 0);
    signal w235 : unsigned(0 downto 0);
    signal w236 : unsigned(0 downto 0);
    signal w237 : unsigned(14 downto 0);
    signal w238 : unsigned(0 downto 0);
    signal w239 : unsigned(0 downto 0);
    signal w240 : unsigned(13 downto 0);
    signal w241 : unsigned(14 downto 0);
    signal w242 : unsigned(0 downto 0);
    signal w243 : unsigned(0 downto 0);
    signal w244 : unsigned(0 downto 0);
    signal w245 : unsigned(14 downto 0);
    signal n_an_d1 : unsigned(14 downto 0) := (others => '0');
    signal n_an_d2 : unsigned(14 downto 0) := (others => '0');
    signal n_an_d3 : unsigned(14 downto 0) := (others => '0');
    signal n_an_d4 : unsigned(14 downto 0) := (others => '0');
    signal n_tm_0 : unsigned(17 downto 0) := (others => '0');
    signal w246 : unsigned(13 downto 0);
    signal w247 : unsigned(3 downto 0);
    signal w248 : unsigned(17 downto 0);
    signal n_tm_1 : unsigned(17 downto 0) := (others => '0');
    signal w249 : unsigned(3 downto 0);
    signal w250 : unsigned(17 downto 0);
    signal n_tm : unsigned(15 downto 0) := (others => '0');
    signal w251 : unsigned(21 downto 0);
    signal w252 : unsigned(21 downto 0);
    signal w253 : unsigned(15 downto 0);
    signal n_xoxxxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_ia : unsigned(14 downto 0) := (others => '0');
    signal w254 : unsigned(16 downto 0);
    signal w255 : unsigned(14 downto 0);
    signal n_xoxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_xoxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_ih : unsigned(7 downto 0) := (others => '0');
    signal w256 : unsigned(0 downto 0);
    signal w257 : unsigned(14 downto 0);
    signal w258 : unsigned(7 downto 0);
    signal n_aa : unsigned(14 downto 0) := (others => '0');
    signal w259 : unsigned(13 downto 0);
    signal w260 : unsigned(14 downto 0);
    signal w261 : unsigned(0 downto 0);
    signal w262 : unsigned(14 downto 0);
    signal n_bb : unsigned(11 downto 0) := (others => '0');
    signal w263 : unsigned(0 downto 0);
    signal w264 : unsigned(11 downto 0);
    signal n_zn : unsigned(7 downto 0) := (others => '0');
    signal w265 : unsigned(8 downto 0);
    signal w266 : unsigned(7 downto 0);
    signal n_pr_0 : unsigned(18 downto 0) := (others => '0');
    signal w267 : unsigned(3 downto 0);
    signal w268 : unsigned(18 downto 0);
    signal n_pr_1 : unsigned(18 downto 0) := (others => '0');
    signal w269 : unsigned(3 downto 0);
    signal w270 : unsigned(18 downto 0);
    signal n_pr_2 : unsigned(18 downto 0) := (others => '0');
    signal w271 : unsigned(3 downto 0);
    signal w272 : unsigned(18 downto 0);
    signal n_pr_2_d1 : unsigned(18 downto 0) := (others => '0');
    signal n_ng : unsigned(5 downto 0) := (others => '0');
    signal w273 : unsigned(1 downto 0);
    signal w274 : unsigned(6 downto 0);
    signal w275 : unsigned(6 downto 0);
    signal w276 : unsigned(0 downto 0);
    signal w277 : unsigned(6 downto 0);
    signal w278 : unsigned(7 downto 0);
    signal w279 : unsigned(1 downto 0);
    signal w280 : unsigned(0 downto 0);
    signal w281 : unsigned(5 downto 0);
    signal w282 : unsigned(5 downto 0);
    signal w283 : unsigned(0 downto 0);
    signal w284 : unsigned(7 downto 0);
    signal w285 : unsigned(7 downto 0);
    signal w286 : unsigned(5 downto 0);
    signal w287 : unsigned(5 downto 0);
    signal w288 : unsigned(5 downto 0);
    signal n_ng_d1 : unsigned(5 downto 0) := (others => '0');
    signal n_ng_d2 : unsigned(5 downto 0) := (others => '0');
    signal n_ng_d3 : unsigned(5 downto 0) := (others => '0');
    signal n_ng_d4 : unsigned(5 downto 0) := (others => '0');
    signal n_ng_d5 : unsigned(5 downto 0) := (others => '0');
    signal n_ng_d6 : unsigned(5 downto 0) := (others => '0');
    signal n_ng_d7 : unsigned(5 downto 0) := (others => '0');
    signal n_ng_d8 : unsigned(5 downto 0) := (others => '0');
    signal n_ng_d9 : unsigned(5 downto 0) := (others => '0');
    signal n_ng_d10 : unsigned(5 downto 0) := (others => '0');
    signal n_ng_d11 : unsigned(5 downto 0) := (others => '0');
    signal n_ng_d12 : unsigned(5 downto 0) := (others => '0');
    signal n_ng_d13 : unsigned(5 downto 0) := (others => '0');
    signal n_ng_d14 : unsigned(5 downto 0) := (others => '0');
    signal n_ng_d15 : unsigned(5 downto 0) := (others => '0');
    signal n_ng_d16 : unsigned(5 downto 0) := (others => '0');
    signal n_ng_d17 : unsigned(5 downto 0) := (others => '0');
    signal n_ng_d18 : unsigned(5 downto 0) := (others => '0');
    signal n_ng_d19 : unsigned(5 downto 0) := (others => '0');
    signal n_ng_d20 : unsigned(5 downto 0) := (others => '0');
    signal n_pr_s77 : unsigned(22 downto 0) := (others => '0');
    signal w289 : unsigned(22 downto 0);
    signal w290 : unsigned(22 downto 0);
    signal n_pr : unsigned(16 downto 0) := (others => '0');
    signal w291 : unsigned(26 downto 0);
    signal w292 : unsigned(26 downto 0);
    signal w293 : unsigned(16 downto 0);
    signal n_v1 : unsigned(15 downto 0) := (others => '0');
    signal w294 : unsigned(14 downto 0);
    signal w295 : unsigned(15 downto 0);
    signal n_v1_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_u1 : unsigned(11 downto 0) := (others => '0');
    signal w296 : unsigned(14 downto 0);
    signal w297 : unsigned(15 downto 0);
    signal w298 : unsigned(11 downto 0);
    signal n_u1_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_u1_d2 : unsigned(11 downto 0) := (others => '0');
    signal n_xoxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_uu : unsigned(11 downto 0) := (others => '0');
    signal w299 : unsigned(0 downto 0);
    signal w300 : unsigned(11 downto 0);
    signal n_uu_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_uu_d2 : unsigned(11 downto 0) := (others => '0');
    signal n_vv : unsigned(14 downto 0) := (others => '0');
    signal w301 : unsigned(14 downto 0);
    signal w302 : unsigned(14 downto 0);
    signal w303 : unsigned(14 downto 0);
    signal n_vv_d1 : unsigned(14 downto 0) := (others => '0');
    signal n_vv_d2 : unsigned(14 downto 0) := (others => '0');
    signal n_xoxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_xoxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_c_u : unsigned(13 downto 0) := (others => '0');
    signal w304 : unsigned(1 downto 0);
    signal w305 : unsigned(0 downto 0);
    signal w306 : unsigned(3 downto 0);
    signal w307 : unsigned(2 downto 0);
    signal w308 : unsigned(14 downto 0);
    signal w309 : unsigned(13 downto 0);
    signal n_c_v : unsigned(12 downto 0) := (others => '0');
    signal w310 : unsigned(0 downto 0);
    signal w311 : unsigned(2 downto 0);
    signal w312 : unsigned(0 downto 0);
    signal w313 : unsigned(10 downto 0);
    signal w314 : unsigned(1 downto 0);
    signal w315 : unsigned(0 downto 0);
    signal w316 : unsigned(3 downto 0);
    signal w317 : unsigned(2 downto 0);
    signal w318 : unsigned(13 downto 0);
    signal w319 : unsigned(12 downto 0);
    signal n_c_cu : unsigned(11 downto 0) := (others => '0');
    signal w320 : unsigned(10 downto 0);
    signal w321 : unsigned(1 downto 0);
    signal w322 : unsigned(0 downto 0);
    signal w323 : unsigned(4 downto 0);
    signal w324 : unsigned(3 downto 0);
    signal w325 : unsigned(12 downto 0);
    signal w326 : unsigned(11 downto 0);
    signal n_c_cv : unsigned(9 downto 0) := (others => '0');
    signal w327 : unsigned(8 downto 0);
    signal w328 : unsigned(2 downto 0);
    signal w329 : unsigned(0 downto 0);
    signal w330 : unsigned(4 downto 0);
    signal w331 : unsigned(4 downto 0);
    signal w332 : unsigned(10 downto 0);
    signal w333 : unsigned(9 downto 0);
    signal n_ww : unsigned(15 downto 0) := (others => '0');
    signal w334 : unsigned(14 downto 0);
    signal w335 : unsigned(7 downto 0);
    signal w336 : unsigned(0 downto 0);
    signal w337 : unsigned(7 downto 0);
    signal w338 : unsigned(11 downto 0);
    signal w339 : unsigned(15 downto 0);
    signal n_c_ve : unsigned(5 downto 0) := (others => '0');
    signal w340 : unsigned(11 downto 0);
    signal w341 : unsigned(5 downto 0);
    signal w342 : unsigned(5 downto 0);
    signal w343 : unsigned(0 downto 0);
    signal w344 : unsigned(0 downto 0);
    signal w345 : unsigned(6 downto 0);
    signal w346 : unsigned(5 downto 0);
    signal w347 : unsigned(5 downto 0);
    signal n_c_vo : unsigned(5 downto 0) := (others => '0');
    signal w348 : unsigned(5 downto 0);
    signal w349 : unsigned(5 downto 0);
    signal n_c_vf : unsigned(4 downto 0) := (others => '0');
    signal w350 : unsigned(0 downto 0);
    signal w351 : unsigned(6 downto 0);
    signal w352 : unsigned(6 downto 0);
    signal w353 : unsigned(0 downto 0);
    signal w354 : unsigned(3 downto 0);
    signal w355 : unsigned(3 downto 0);
    signal w356 : unsigned(0 downto 0);
    signal w357 : unsigned(3 downto 0);
    signal w358 : unsigned(0 downto 0);
    signal w359 : unsigned(4 downto 0);
    signal n_c_vf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_ue : unsigned(5 downto 0) := (others => '0');
    signal w360 : unsigned(11 downto 0);
    signal w361 : unsigned(5 downto 0);
    signal w362 : unsigned(5 downto 0);
    signal w363 : unsigned(0 downto 0);
    signal w364 : unsigned(0 downto 0);
    signal w365 : unsigned(6 downto 0);
    signal w366 : unsigned(5 downto 0);
    signal w367 : unsigned(5 downto 0);
    signal n_c_uo : unsigned(5 downto 0) := (others => '0');
    signal w368 : unsigned(5 downto 0);
    signal w369 : unsigned(5 downto 0);
    signal n_c_uf : unsigned(4 downto 0) := (others => '0');
    signal w370 : unsigned(0 downto 0);
    signal w371 : unsigned(6 downto 0);
    signal w372 : unsigned(6 downto 0);
    signal w373 : unsigned(0 downto 0);
    signal w374 : unsigned(3 downto 0);
    signal w375 : unsigned(3 downto 0);
    signal w376 : unsigned(0 downto 0);
    signal w377 : unsigned(3 downto 0);
    signal w378 : unsigned(0 downto 0);
    signal w379 : unsigned(4 downto 0);
    signal n_c_uf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qe : unsigned(3 downto 0) := (others => '0');
    signal w380 : unsigned(3 downto 0);
    signal w381 : unsigned(3 downto 0);
    signal w382 : unsigned(0 downto 0);
    signal w383 : unsigned(0 downto 0);
    signal w384 : unsigned(4 downto 0);
    signal w385 : unsigned(3 downto 0);
    signal w386 : unsigned(3 downto 0);
    signal n_c_qo : unsigned(3 downto 0) := (others => '0');
    signal w387 : unsigned(3 downto 0);
    signal w388 : unsigned(3 downto 0);
    signal n_c_qf : unsigned(4 downto 0) := (others => '0');
    signal w389 : unsigned(0 downto 0);
    signal w390 : unsigned(4 downto 0);
    signal w391 : unsigned(4 downto 0);
    signal w392 : unsigned(0 downto 0);
    signal w393 : unsigned(3 downto 0);
    signal w394 : unsigned(3 downto 0);
    signal w395 : unsigned(0 downto 0);
    signal w396 : unsigned(3 downto 0);
    signal w397 : unsigned(0 downto 0);
    signal w398 : unsigned(4 downto 0);
    signal n_c_qf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pe : unsigned(4 downto 0) := (others => '0');
    signal w399 : unsigned(10 downto 0);
    signal w400 : unsigned(4 downto 0);
    signal w401 : unsigned(4 downto 0);
    signal w402 : unsigned(0 downto 0);
    signal w403 : unsigned(0 downto 0);
    signal w404 : unsigned(5 downto 0);
    signal w405 : unsigned(4 downto 0);
    signal w406 : unsigned(4 downto 0);
    signal n_c_po : unsigned(4 downto 0) := (others => '0');
    signal w407 : unsigned(4 downto 0);
    signal w408 : unsigned(4 downto 0);
    signal n_c_pf : unsigned(4 downto 0) := (others => '0');
    signal w409 : unsigned(0 downto 0);
    signal w410 : unsigned(5 downto 0);
    signal w411 : unsigned(5 downto 0);
    signal w412 : unsigned(0 downto 0);
    signal w413 : unsigned(3 downto 0);
    signal w414 : unsigned(3 downto 0);
    signal w415 : unsigned(0 downto 0);
    signal w416 : unsigned(3 downto 0);
    signal w417 : unsigned(0 downto 0);
    signal w418 : unsigned(4 downto 0);
    signal n_c_pf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_sk : unsigned(0 downto 0) := (others => '0');
    signal w419 : unsigned(0 downto 0);
    signal n_sk_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_sk_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_sk_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_sk_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_sk_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_sk_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_sk_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_sk_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_sk_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_fa : unsigned(0 downto 0) := (others => '0');
    signal w420 : unsigned(0 downto 0);
    signal w421 : unsigned(15 downto 0);
    signal w422 : unsigned(14 downto 0);
    signal w423 : unsigned(2 downto 0);
    signal w424 : unsigned(0 downto 0);
    signal w425 : unsigned(0 downto 0);
    signal w426 : unsigned(0 downto 0);
    signal n_w3 : unsigned(13 downto 0) := (others => '0');
    signal w427 : unsigned(0 downto 0);
    signal w428 : unsigned(15 downto 0);
    signal w429 : unsigned(14 downto 0);
    signal w430 : unsigned(12 downto 0);
    signal w431 : unsigned(0 downto 0);
    signal w432 : unsigned(15 downto 0);
    signal w433 : unsigned(14 downto 0);
    signal w434 : unsigned(12 downto 0);
    signal w435 : unsigned(13 downto 0);
    signal w436 : unsigned(13 downto 0);
    signal n_sr : unsigned(9 downto 0) := (others => '0');
    signal w437 : unsigned(5 downto 0);
    signal w438 : unsigned(0 downto 0);
    signal w439 : unsigned(4 downto 0);
    signal w440 : unsigned(0 downto 0);
    signal w441 : unsigned(0 downto 0);
    signal w442 : unsigned(0 downto 0);
    signal w443 : unsigned(0 downto 0);
    signal w444 : unsigned(0 downto 0);
    signal w445 : unsigned(0 downto 0);
    signal w446 : unsigned(0 downto 0);
    signal w447 : unsigned(0 downto 0);
    signal w448 : unsigned(0 downto 0);
    signal w449 : unsigned(0 downto 0);
    signal w450 : unsigned(0 downto 0);
    signal w451 : unsigned(0 downto 0);
    signal w452 : unsigned(0 downto 0);
    signal w453 : unsigned(0 downto 0);
    signal w454 : unsigned(0 downto 0);
    signal w455 : unsigned(0 downto 0);
    signal w456 : unsigned(0 downto 0);
    signal w457 : unsigned(0 downto 0);
    signal w458 : unsigned(0 downto 0);
    signal w459 : unsigned(0 downto 0);
    signal w460 : unsigned(0 downto 0);
    signal w461 : unsigned(0 downto 0);
    signal w462 : unsigned(0 downto 0);
    signal w463 : unsigned(0 downto 0);
    signal w464 : unsigned(0 downto 0);
    signal w465 : unsigned(0 downto 0);
    signal w466 : unsigned(0 downto 0);
    signal w467 : unsigned(0 downto 0);
    signal w468 : unsigned(0 downto 0);
    signal w469 : unsigned(0 downto 0);
    signal w470 : unsigned(0 downto 0);
    signal w471 : unsigned(0 downto 0);
    signal w472 : unsigned(0 downto 0);
    signal w473 : unsigned(0 downto 0);
    signal w474 : unsigned(0 downto 0);
    signal w475 : unsigned(0 downto 0);
    signal w476 : unsigned(0 downto 0);
    signal w477 : unsigned(0 downto 0);
    signal w478 : unsigned(0 downto 0);
    signal w479 : unsigned(0 downto 0);
    signal w480 : unsigned(0 downto 0);
    signal w481 : unsigned(0 downto 0);
    signal w482 : unsigned(0 downto 0);
    signal w483 : unsigned(0 downto 0);
    signal w484 : unsigned(0 downto 0);
    signal w485 : unsigned(0 downto 0);
    signal w486 : unsigned(0 downto 0);
    signal w487 : unsigned(0 downto 0);
    signal w488 : unsigned(0 downto 0);
    signal w489 : unsigned(0 downto 0);
    signal w490 : unsigned(0 downto 0);
    signal w491 : unsigned(0 downto 0);
    signal w492 : unsigned(0 downto 0);
    signal w493 : unsigned(0 downto 0);
    signal w494 : unsigned(0 downto 0);
    signal w495 : unsigned(0 downto 0);
    signal w496 : unsigned(0 downto 0);
    signal w497 : unsigned(0 downto 0);
    signal w498 : unsigned(0 downto 0);
    signal w499 : unsigned(0 downto 0);
    signal w500 : unsigned(0 downto 0);
    signal w501 : unsigned(0 downto 0);
    signal w502 : unsigned(0 downto 0);
    signal w503 : unsigned(0 downto 0);
    signal w504 : unsigned(0 downto 0);
    signal w505 : unsigned(0 downto 0);
    signal w506 : unsigned(0 downto 0);
    signal w507 : unsigned(0 downto 0);
    signal w508 : unsigned(0 downto 0);
    signal w509 : unsigned(0 downto 0);
    signal w510 : unsigned(0 downto 0);
    signal w511 : unsigned(0 downto 0);
    signal w512 : unsigned(0 downto 0);
    signal w513 : unsigned(0 downto 0);
    signal w514 : unsigned(0 downto 0);
    signal w515 : unsigned(0 downto 0);
    signal w516 : unsigned(0 downto 0);
    signal w517 : unsigned(0 downto 0);
    signal w518 : unsigned(0 downto 0);
    signal w519 : unsigned(0 downto 0);
    signal w520 : unsigned(0 downto 0);
    signal w521 : unsigned(0 downto 0);
    signal w522 : unsigned(0 downto 0);
    signal w523 : unsigned(0 downto 0);
    signal w524 : unsigned(0 downto 0);
    signal w525 : unsigned(0 downto 0);
    signal w526 : unsigned(0 downto 0);
    signal w527 : unsigned(0 downto 0);
    signal w528 : unsigned(0 downto 0);
    signal w529 : unsigned(0 downto 0);
    signal w530 : unsigned(0 downto 0);
    signal w531 : unsigned(0 downto 0);
    signal w532 : unsigned(0 downto 0);
    signal w533 : unsigned(9 downto 0);
    signal n_xoxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_we : unsigned(14 downto 0) := (others => '0');
    signal w534 : unsigned(6 downto 0);
    signal w535 : unsigned(13 downto 0);
    signal w536 : unsigned(15 downto 0);
    signal w537 : unsigned(15 downto 0);
    signal w538 : unsigned(14 downto 0);
    signal n_we_d1 : unsigned(14 downto 0) := (others => '0');
    signal n_st : unsigned(0 downto 0) := (others => '0');
    signal w539 : unsigned(3 downto 0);
    signal w540 : unsigned(3 downto 0);
    signal w541 : unsigned(3 downto 0);
    signal w542 : unsigned(0 downto 0);
    signal w543 : unsigned(0 downto 0);
    signal w544 : unsigned(3 downto 0);
    signal w545 : unsigned(3 downto 0);
    signal w546 : unsigned(3 downto 0);
    signal w547 : unsigned(0 downto 0);
    signal w548 : unsigned(0 downto 0);
    signal w549 : unsigned(0 downto 0);
    signal w550 : unsigned(0 downto 0);
    signal w551 : unsigned(0 downto 0);
    signal w552 : unsigned(0 downto 0);
    signal n_st_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_st_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_st_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_st_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_st_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_st_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_st_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_st_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_st00 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st01 : unsigned(3 downto 0) := (others => '0');
    signal n_st10 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st11 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00 : unsigned(3 downto 0) := (others => '0');
    signal w553 : unsigned(0 downto 0);
    signal n_sc00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc01 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc11 : unsigned(3 downto 0) := (others => '0');
    signal n_e1 : unsigned(7 downto 0) := (others => '0');
    signal w554 : unsigned(0 downto 0);
    signal w555 : unsigned(6 downto 0);
    signal w556 : unsigned(6 downto 0);
    signal w557 : unsigned(7 downto 0);
    signal w558 : unsigned(6 downto 0);
    signal w559 : unsigned(0 downto 0);
    signal w560 : unsigned(7 downto 0);
    signal w561 : unsigned(5 downto 0);
    signal w562 : unsigned(0 downto 0);
    signal w563 : unsigned(7 downto 0);
    signal n_l_yd0 : unsigned(4 downto 0) := (others => '0');
    signal w564 : unsigned(4 downto 0);
    signal n_l_yd1 : unsigned(4 downto 0) := (others => '0');
    signal w565 : unsigned(4 downto 0);
    signal n_l_cd0 : unsigned(4 downto 0) := (others => '0');
    signal w566 : unsigned(4 downto 0);
    signal n_l_cd1 : unsigned(4 downto 0) := (others => '0');
    signal w567 : unsigned(4 downto 0);
    signal n_e2 : unsigned(7 downto 0) := (others => '0');
    signal w568 : unsigned(3 downto 0);
    signal w569 : unsigned(0 downto 0);
    signal w570 : unsigned(7 downto 0);
    signal w571 : unsigned(4 downto 0);
    signal w572 : unsigned(0 downto 0);
    signal w573 : unsigned(0 downto 0);
    signal w574 : unsigned(0 downto 0);
    signal w575 : unsigned(7 downto 0);
    signal n_e2_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_e2_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_e2_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_e2_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ym0 : unsigned(8 downto 0) := (others => '0');
    signal w576 : unsigned(9 downto 0);
    signal w577 : unsigned(8 downto 0);
    signal n_l_ym1 : unsigned(8 downto 0) := (others => '0');
    signal w578 : unsigned(9 downto 0);
    signal w579 : unsigned(8 downto 0);
    signal n_l_cm0 : unsigned(8 downto 0) := (others => '0');
    signal w580 : unsigned(9 downto 0);
    signal w581 : unsigned(8 downto 0);
    signal n_l_cm1 : unsigned(8 downto 0) := (others => '0');
    signal w582 : unsigned(9 downto 0);
    signal w583 : unsigned(8 downto 0);
    signal n_l_yh0 : unsigned(7 downto 0) := (others => '0');
    signal w584 : unsigned(7 downto 0);
    signal w585 : unsigned(9 downto 0);
    signal w586 : unsigned(7 downto 0);
    signal n_l_yh0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh1 : unsigned(7 downto 0) := (others => '0');
    signal w587 : unsigned(7 downto 0);
    signal w588 : unsigned(9 downto 0);
    signal w589 : unsigned(7 downto 0);
    signal n_l_ch0 : unsigned(7 downto 0) := (others => '0');
    signal w590 : unsigned(7 downto 0);
    signal w591 : unsigned(9 downto 0);
    signal w592 : unsigned(7 downto 0);
    signal n_l_ch0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch1 : unsigned(7 downto 0) := (others => '0');
    signal w593 : unsigned(7 downto 0);
    signal w594 : unsigned(9 downto 0);
    signal w595 : unsigned(7 downto 0);
    signal n_l_ye : unsigned(8 downto 0) := (others => '0');
    signal w596 : unsigned(8 downto 0);
    signal n_l_ce : unsigned(8 downto 0) := (others => '0');
    signal w597 : unsigned(8 downto 0);
    signal n_xoxxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_l_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w598 : unsigned(2 downto 0);
    signal w599 : unsigned(11 downto 0);
    signal n_l_yg_1 : unsigned(10 downto 0) := (others => '0');
    signal w600 : unsigned(1 downto 0);
    signal w601 : unsigned(10 downto 0);
    signal n_l_cg_0 : unsigned(11 downto 0) := (others => '0');
    signal w602 : unsigned(2 downto 0);
    signal w603 : unsigned(11 downto 0);
    signal n_l_cg_1 : unsigned(10 downto 0) := (others => '0');
    signal w604 : unsigned(1 downto 0);
    signal w605 : unsigned(10 downto 0);
    signal n_kc : unsigned(5 downto 0) := (others => '0');
    signal w606 : unsigned(0 downto 0);
    signal w607 : unsigned(5 downto 0);
    signal n_l_yg : unsigned(8 downto 0) := (others => '0');
    signal w608 : unsigned(13 downto 0);
    signal w609 : unsigned(13 downto 0);
    signal w610 : unsigned(8 downto 0);
    signal n_l_cg : unsigned(8 downto 0) := (others => '0');
    signal w611 : unsigned(13 downto 0);
    signal w612 : unsigned(13 downto 0);
    signal w613 : unsigned(8 downto 0);
    signal n_gy_0 : unsigned(11 downto 0) := (others => '0');
    signal w614 : unsigned(3 downto 0);
    signal w615 : unsigned(11 downto 0);
    signal n_gy_1 : unsigned(9 downto 0) := (others => '0');
    signal w616 : unsigned(1 downto 0);
    signal w617 : unsigned(9 downto 0);
    signal n_gc_0 : unsigned(11 downto 0) := (others => '0');
    signal w618 : unsigned(3 downto 0);
    signal w619 : unsigned(11 downto 0);
    signal n_gc_1 : unsigned(9 downto 0) := (others => '0');
    signal w620 : unsigned(1 downto 0);
    signal w621 : unsigned(9 downto 0);
    signal n_l_y : unsigned(7 downto 0) := (others => '0');
    signal w622 : unsigned(9 downto 0);
    signal w623 : unsigned(7 downto 0);
    signal n_l_c : unsigned(7 downto 0) := (others => '0');
    signal w624 : unsigned(9 downto 0);
    signal w625 : unsigned(7 downto 0);
    signal n_gy : unsigned(7 downto 0) := (others => '0');
    signal w626 : unsigned(13 downto 0);
    signal w627 : unsigned(13 downto 0);
    signal w628 : unsigned(7 downto 0);
    signal n_gc : unsigned(7 downto 0) := (others => '0');
    signal w629 : unsigned(13 downto 0);
    signal w630 : unsigned(13 downto 0);
    signal w631 : unsigned(7 downto 0);
    signal n_y1 : unsigned(7 downto 0) := (others => '0');
    signal w632 : unsigned(0 downto 0);
    signal w633 : unsigned(7 downto 0);
    signal w634 : unsigned(0 downto 0);
    signal w635 : unsigned(7 downto 0);
    signal w636 : unsigned(7 downto 0);
    signal w637 : unsigned(8 downto 0);
    signal w638 : unsigned(0 downto 0);
    signal w639 : unsigned(0 downto 0);
    signal w640 : unsigned(7 downto 0);
    signal n_k1 : unsigned(7 downto 0) := (others => '0');
    signal w641 : unsigned(0 downto 0);
    signal w642 : unsigned(7 downto 0);
    signal w643 : unsigned(8 downto 0);
    signal w644 : unsigned(0 downto 0);
    signal w645 : unsigned(7 downto 0);
    signal n_sh_y_0 : unsigned(11 downto 0) := (others => '0');
    signal w646 : unsigned(6 downto 0);
    signal w647 : unsigned(3 downto 0);
    signal w648 : unsigned(11 downto 0);
    signal n_sh_y_1 : unsigned(10 downto 0) := (others => '0');
    signal w649 : unsigned(2 downto 0);
    signal w650 : unsigned(10 downto 0);
    signal n_sh_c_0 : unsigned(11 downto 0) := (others => '0');
    signal w651 : unsigned(3 downto 0);
    signal w652 : unsigned(11 downto 0);
    signal n_sh_c_1 : unsigned(9 downto 0) := (others => '0');
    signal w653 : unsigned(1 downto 0);
    signal w654 : unsigned(9 downto 0);
    signal n_sh_y : unsigned(7 downto 0) := (others => '0');
    signal w655 : unsigned(14 downto 0);
    signal w656 : unsigned(14 downto 0);
    signal w657 : unsigned(7 downto 0);
    signal n_sh_c : unsigned(7 downto 0) := (others => '0');
    signal w658 : unsigned(13 downto 0);
    signal w659 : unsigned(13 downto 0);
    signal w660 : unsigned(7 downto 0);
    signal n_sh_ys : unsigned(7 downto 0) := (others => '0');
    signal w661 : unsigned(0 downto 0);
    signal w662 : unsigned(7 downto 0);
    signal n_sh_ys_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_cs : unsigned(7 downto 0) := (others => '0');
    signal n_xoxxxxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_nk : unsigned(7 downto 0) := (others => '0');
    signal w663 : unsigned(5 downto 0);
    signal w664 : unsigned(4 downto 0);
    signal w665 : unsigned(0 downto 0);
    signal w666 : unsigned(0 downto 0);
    signal w667 : unsigned(0 downto 0);
    signal w668 : unsigned(4 downto 0);
    signal w669 : unsigned(3 downto 0);
    signal w670 : unsigned(8 downto 0);
    signal w671 : unsigned(0 downto 0);
    signal w672 : unsigned(7 downto 0);
    signal n_z_k : unsigned(7 downto 0) := (others => '0');
    signal w673 : unsigned(0 downto 0);
    signal w674 : unsigned(7 downto 0);
    signal n_z_k_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_k_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_k_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_z_l : unsigned(7 downto 0) := (others => '0');
    signal w675 : unsigned(0 downto 0);
    signal w676 : unsigned(7 downto 0);
    signal n_z_m : unsigned(7 downto 0) := (others => '0');
    signal w677 : unsigned(0 downto 0);
    signal w678 : unsigned(7 downto 0);
    signal n_z_a : unsigned(8 downto 0) := (others => '0');
    signal w679 : unsigned(8 downto 0);
    signal n_z_ca : unsigned(8 downto 0) := (others => '0');
    signal w680 : unsigned(8 downto 0);
    signal n_z_s : unsigned(9 downto 0) := (others => '0');
    signal w681 : unsigned(8 downto 0);
    signal w682 : unsigned(9 downto 0);
    signal n_z_c : unsigned(7 downto 0) := (others => '0');
    signal w683 : unsigned(8 downto 0);
    signal w684 : unsigned(9 downto 0);
    signal w685 : unsigned(6 downto 0);
    signal w686 : unsigned(7 downto 0);
    signal n_z_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_3 : unsigned(11 downto 0) := (others => '0');
    signal w687 : unsigned(10 downto 0);
    signal w688 : unsigned(11 downto 0);
    signal n_z_0 : unsigned(8 downto 0) := (others => '0');
    signal w689 : unsigned(8 downto 0);
    signal n_xoxxxxxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_oy : unsigned(9 downto 0) := (others => '0');
    signal w690 : unsigned(12 downto 0);
    signal w691 : unsigned(12 downto 0);
    signal w692 : unsigned(9 downto 0);
    signal w693 : unsigned(12 downto 0);
    signal w694 : unsigned(9 downto 0);
    signal w695 : unsigned(0 downto 0);
    signal w696 : unsigned(6 downto 0);
    signal w697 : unsigned(9 downto 0);
    signal n_ou : unsigned(9 downto 0) := (others => '0');
    signal w698 : unsigned(0 downto 0);
    signal w699 : unsigned(6 downto 0);
    signal w700 : unsigned(7 downto 0);
    signal w701 : unsigned(0 downto 0);
    signal w702 : unsigned(0 downto 0);
    signal w703 : unsigned(6 downto 0);
    signal w704 : unsigned(0 downto 0);
    signal w705 : unsigned(0 downto 0);
    signal w706 : unsigned(9 downto 0);
    signal w707 : unsigned(9 downto 0);
    signal w708 : unsigned(9 downto 0);
    signal n_ov : unsigned(9 downto 0) := (others => '0');
    signal w709 : unsigned(6 downto 0);
    signal w710 : unsigned(7 downto 0);
    signal w711 : unsigned(0 downto 0);
    signal w712 : unsigned(0 downto 0);
    signal w713 : unsigned(6 downto 0);
    signal w714 : unsigned(0 downto 0);
    signal w715 : unsigned(0 downto 0);
    signal w716 : unsigned(9 downto 0);
    signal w717 : unsigned(9 downto 0);
    signal w718 : unsigned(9 downto 0);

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
    o_n_0 <= c_ow and c_ir(4) and c_ir(0);
    o_n_d <= c_ow and c_ir(3) and c_ir(2);
    o_tq <= c_ow and c_ir(4) and c_ir(1);
    o_m_0 <= c_ow and c_ir(5) and c_ir(0);
    o_m_d <= c_ow and c_ir(4) and c_ir(2);
    o_x_0 <= c_ow and c_ir(5) and c_ir(1);
    o_x_s <= c_ow and c_ir(6) and c_ir(0);
    o_lc <= c_ow and c_ir(4) and c_ir(3);
    o_tw <= c_ow and c_ir(5) and c_ir(2);
    o_bv <= c_ow and c_ir(6) and c_ir(1);
    o_bu <= c_ow and c_ir(7) and c_ir(0);
    o_v0 <= c_ow and c_ir(5) and c_ir(3);
    o_u0 <= c_ow and c_ir(6) and c_ir(2);
    o_ky <= c_ow and c_ir(7) and c_ir(1);
    o_kb <= c_ow and c_ir(8) and c_ir(0);
    o_kr <= c_ow and c_ir(5) and c_ir(4);
    o_sn <= c_ow and c_ir(6) and c_ir(3);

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

    s_up(0) <= registers_in(6)(0) when rising_edge(clk);
    s_nt(0) <= registers_in(6)(3) when rising_edge(clk);
    s_dd <= to_unsigned(32, 15) when s_sd = '1' else to_unsigned(18, 15) when s_md = '1' else to_unsigned(8, 15);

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
    w54 <= p_cam(3 downto 0);
    w55 <= f_row(n_x_dy, '1', w54, '0', 13);
    w56 <= p_cam(3 downto 0);
    w57 <= f_row(n_x_dc, '1', w56, '0', 13);
    w58 <= n_x_dy_d1 & "0000";
    w59 <= p_cam(4 downto 4);
    w60 <= w58 when w59(0) = '1' else n_x_my;
    w61 <= w60(12 downto 4);
    w62 <= n_x_dc_d1 & "0000";
    w63 <= p_cam(4 downto 4);
    w64 <= w62 when w63(0) = '1' else n_x_mc;
    w65 <= w64(12 downto 4);
    w66 <= f_zx(n_s_y_d3, 10) + f_sx(n_x_ty, 10);
    w67 <= w66(7 downto 0);
    w68 <= f_sx(n_s_c_d3, 9) + n_x_tc;
    w69 <= w68(7 downto 0);
    w70 <= n_m(22 downto 7);
    w71 <= w70(15 downto 15);
    w72 <= w70 xor (15 downto 0 => w71(0));
    w73 <= w72(14 downto 0);
    w74 <= n_xo(0 downto 0);
    w75 <= n_x(23 downto 9);
    w76 <= w75(14 downto 14);
    w77 <= w75 xor (14 downto 0 => w76(0));
    w78 <= w77(13 downto 0);
    w79 <= w73 when w74(0) = '1' else f_zx(w78, 15);
    w80 <= w70(15 downto 15);
    w81 <= w75(14 downto 14);
    w82 <= n_xb(6 downto 0);
    w83 <= "00000000";
    w84 <= w82 & w83;
    w85 <= n_xb(14 downto 7);
    w86 <= "0";
    w87 <= "1" when w85 = f_zx(w86, 8) else "0";
    w88 <= w84 when w87(0) = '1' else n_xb;
    w89 <= w88(10 downto 0);
    w90 <= "0000";
    w91 <= w89 & w90;
    w92 <= w88(14 downto 11);
    w93 <= "0";
    w94 <= "1" when w92 = f_zx(w93, 4) else "0";
    w95 <= w91 when w94(0) = '1' else w88;
    w96 <= w95(14 downto 1);
    w97 <= w87 & w94;
    w98 <= n_lb_x1(11 downto 0);
    w99 <= "00";
    w100 <= w98 & w99;
    w101 <= n_lb_x1(13 downto 12);
    w102 <= "0";
    w103 <= "1" when w101 = f_zx(w102, 2) else "0";
    w104 <= w100 when w103(0) = '1' else n_lb_x1;
    w105 <= w104(13 downto 2);
    w106 <= w105(10 downto 0);
    w107 <= "0";
    w108 <= w106 & w107;
    w109 <= w105(11 downto 11);
    w110 <= "0";
    w111 <= "1" when w109 = w110 else "0";
    w112 <= w108 when w111(0) = '1' else w105;
    w113 <= w112(11 downto 1);
    w114 <= w103 & w111;
    w115 <= n_lb_x3(9 downto 0);
    w116 <= w115(9 downto 4);
    with w116 select w117 <= "0000011" when "000000", "0001010" when "000001", "0010001" when "000010", "0010111" when "000011", "0011100" when "000100", "0100010" when "000101", "0100111" when "000110", "0101100" when "000111", "0110000" when "001000", "0110100" when "001001", "0111000" when "001010", "0111100" when "001011", "1000000" when "001100", "1000011" when "001101", "1000110" when "001110", "1001000" when "001111", "1001011" when "010000", "1001101" when "010001", "1001111" when "010010", "1010001" when "010011", "1010011" when "010100", "1010100" when "010101", "1010101" when "010110", "1010110" when "010111", "1010111" when "011000", "1010111" when "011001", "1011000" when "011010", "1011000" when "011011", "1011000" when "011100", "1011000" when "011101", "1011000" when "011110", "1010111" when "011111", "1010111" when "100000", "1010110" when "100001", "1010101" when "100010", "1010100" when "100011", "1010011" when "100100", "1010001" when "100101", "1010000" when "100110", "1001110" when "100111", "1001100" when "101000", "1001010" when "101001", "1001000" when "101010", "1000110" when "101011", "1000100" when "101100", "1000001" when "101101", "0111111" when "101110", "0111100" when "101111", "0111001" when "110000", "0110110" when "110001", "0110011" when "110010", "0110000" when "110011", "0101101" when "110100", "0101010" when "110101", "0100110" when "110110", "0100010" when "110111", "0011111" when "111000", "0011011" when "111001", "0010111" when "111010", "0010011" when "111011", "0001111" when "111100", "0001011" when "111101", "0000111" when "111110", "0000010" when "111111", (others => '0') when others;
    w118 <= w115(9 downto 7);
    w119 <= w115(3 downto 1);
    w120 <= w118 & w119;
    with w120 select w121 <= "101" when "000000", "110" when "000001", "111" when "000010", "000" when "000011", "000" when "000100", "001" when "000101", "010" when "000110", "011" when "000111", "110" when "001000", "111" when "001001", "111" when "001010", "000" when "001011", "000" when "001100", "001" when "001101", "001" when "001110", "010" when "001111", "111" when "010000", "000" when "010001", "000" when "010010", "000" when "010011", "000" when "010100", "000" when "010101", "000" when "010110", "001" when "010111", "000" when "011000", "000" when "011001", "000" when "011010", "000" when "011011", "000" when "011100", "000" when "011101", "000" when "011110", "000" when "011111", "001" when "100000", "000" when "100001", "000" when "100010", "000" when "100011", "000" when "100100", "000" when "100101", "000" when "100110", "111" when "100111", "001" when "101000", "001" when "101001", "000" when "101010", "000" when "101011", "000" when "101100", "000" when "101101", "111" when "101110", "111" when "101111", "001" when "110000", "001" when "110001", "001" when "110010", "000" when "110011", "000" when "110100", "111" when "110101", "111" when "110110", "111" when "110111", "010" when "111000", "001" when "111001", "001" when "111010", "000" when "111011", "000" when "111100", "111" when "111101", "111" when "111110", "110" when "111111", (others => '0') when others;
    w122 <= n_lb_s1_d1 & n_lb_s3;
    w123 <= not w122;
    w124 <= w123 & w115;
    w125 <= n_n(24 downto 2);
    w126 <= w125(6 downto 0);
    w127 <= "0000000000000000";
    w128 <= w126 & w127;
    w129 <= w125(22 downto 7);
    w130 <= "0";
    w131 <= "1" when w129 = f_zx(w130, 16) else "0";
    w132 <= w128 when w131(0) = '1' else w125;
    w133 <= w132(14 downto 0);
    w134 <= "00000000";
    w135 <= w133 & w134;
    w136 <= w132(22 downto 15);
    w137 <= "0";
    w138 <= "1" when w136 = f_zx(w137, 8) else "0";
    w139 <= w135 when w138(0) = '1' else w132;
    w140 <= w139(22 downto 5);
    w141 <= w131 & w138;
    w142 <= f_zx(n_lb_k, 8) + f_sx(n_lb_c, 8);
    w143 <= w125(22 downto 9);
    w144 <= "0";
    w145 <= "1" when w143 = f_zx(w144, 14) else "0";
    w146 <= n_la_x1(13 downto 0);
    w147 <= "0000";
    w148 <= w146 & w147;
    w149 <= n_la_x1(17 downto 14);
    w150 <= "0";
    w151 <= "1" when w149 = f_zx(w150, 4) else "0";
    w152 <= w148 when w151(0) = '1' else n_la_x1;
    w153 <= w152(17 downto 4);
    w154 <= w153(11 downto 0);
    w155 <= "00";
    w156 <= w154 & w155;
    w157 <= w153(13 downto 12);
    w158 <= "0";
    w159 <= "1" when w157 = f_zx(w158, 2) else "0";
    w160 <= w156 when w159(0) = '1' else w153;
    w161 <= w160(13 downto 2);
    w162 <= w151 & w159;
    w163 <= f_zx(n_lb_v_d1, 16) + f_sx(n_lb_kc, 16);
    w164 <= w163(13 downto 0);
    w165 <= n_la_x3(10 downto 0);
    w166 <= "0";
    w167 <= w165 & w166;
    w168 <= n_la_x3(11 downto 11);
    w169 <= "0";
    w170 <= "1" when w168 = w169 else "0";
    w171 <= w167 when w170(0) = '1' else n_la_x3;
    w172 <= w171(11 downto 1);
    w173 <= w170;
    w174 <= f_zx(n_lb, 15) - f_zx(n_lb_d1, 15);
    w175 <= n_la_x4(9 downto 0);
    w176 <= w175(9 downto 4);
    with w176 select w177 <= "0000011" when "000000", "0001010" when "000001", "0010001" when "000010", "0010111" when "000011", "0011100" when "000100", "0100010" when "000101", "0100111" when "000110", "0101100" when "000111", "0110000" when "001000", "0110100" when "001001", "0111000" when "001010", "0111100" when "001011", "1000000" when "001100", "1000011" when "001101", "1000110" when "001110", "1001000" when "001111", "1001011" when "010000", "1001101" when "010001", "1001111" when "010010", "1010001" when "010011", "1010011" when "010100", "1010100" when "010101", "1010101" when "010110", "1010110" when "010111", "1010111" when "011000", "1010111" when "011001", "1011000" when "011010", "1011000" when "011011", "1011000" when "011100", "1011000" when "011101", "1011000" when "011110", "1010111" when "011111", "1010111" when "100000", "1010110" when "100001", "1010101" when "100010", "1010100" when "100011", "1010011" when "100100", "1010001" when "100101", "1010000" when "100110", "1001110" when "100111", "1001100" when "101000", "1001010" when "101001", "1001000" when "101010", "1000110" when "101011", "1000100" when "101100", "1000001" when "101101", "0111111" when "101110", "0111100" when "101111", "0111001" when "110000", "0110110" when "110001", "0110011" when "110010", "0110000" when "110011", "0101101" when "110100", "0101010" when "110101", "0100110" when "110110", "0100010" when "110111", "0011111" when "111000", "0011011" when "111001", "0010111" when "111010", "0010011" when "111011", "0001111" when "111100", "0001011" when "111101", "0000111" when "111110", "0000010" when "111111", (others => '0') when others;
    w178 <= w175(9 downto 7);
    w179 <= w175(3 downto 1);
    w180 <= w178 & w179;
    with w180 select w181 <= "101" when "000000", "110" when "000001", "111" when "000010", "000" when "000011", "000" when "000100", "001" when "000101", "010" when "000110", "011" when "000111", "110" when "001000", "111" when "001001", "111" when "001010", "000" when "001011", "000" when "001100", "001" when "001101", "001" when "001110", "010" when "001111", "111" when "010000", "000" when "010001", "000" when "010010", "000" when "010011", "000" when "010100", "000" when "010101", "000" when "010110", "001" when "010111", "000" when "011000", "000" when "011001", "000" when "011010", "000" when "011011", "000" when "011100", "000" when "011101", "000" when "011110", "000" when "011111", "001" when "100000", "000" when "100001", "000" when "100010", "000" when "100011", "000" when "100100", "000" when "100101", "000" when "100110", "111" when "100111", "001" when "101000", "001" when "101001", "000" when "101010", "000" when "101011", "000" when "101100", "000" when "101101", "111" when "101110", "111" when "101111", "001" when "110000", "001" when "110001", "001" when "110010", "000" when "110011", "000" when "110100", "111" when "110101", "111" when "110110", "111" when "110111", "010" when "111000", "001" when "111001", "001" when "111010", "000" when "111011", "000" when "111100", "111" when "111101", "111" when "111110", "110" when "111111", (others => '0') when others;
    w182 <= n_la_s1_d2 & n_la_s3_d1 & n_la_s4;
    w183 <= not w182;
    w184 <= w183 & w175;
    w185 <= n_xox(0 downto 0);
    w186 <= n_dt_d xor (14 downto 0 => w185(0));
    w187 <= f_zx(n_la_k, 8) + f_sx(n_la_c, 8);
    w188 <= n_dt(14 downto 14);
    w189 <= n_lb_d2 when w188(0) = '1' else n_lb_d3;
    w190 <= f_zx(n_la_v_d1, 17) + f_sx(n_la_kc, 17);
    w191 <= w190(14 downto 0);
    w192 <= "0";
    w193 <= n_dt(14 downto 14);
    w194 <= n_dt xor (14 downto 0 => w193(0));
    w195 <= w194(13 downto 0);
    w196 <= w195(13 downto 3);
    w197 <= w196(10 downto 9);
    w198 <= "0" when w197 = 0 else "1";
    w199 <= (others => '0') when w192(0) = '1' else (others => '1') when w198(0) = '1' else f_zx(w196, 9);
    w200 <= f_zx(n_la, 16) - f_zx(n_lh_d1, 16);
    w201 <= n_gt & "0";
    w202 <= f_zx(w201, 16) + f_zx(p_lc, 16);
    w203 <= f_sx(n_l1, 17) - f_zx(n_gl, 17);
    w204 <= "110000000000000";
    w205 <= f_sx(w204, 17) when n_nr_d7(0) = '1' else n_l2;
    w206 <= n_xoxx(0 downto 0);
    w207 <= w205 when w206(0) = '1' else f_sx(n_dt_d4, 17);
    w208 <= "0";
    w209 <= n_tt(16 downto 16);
    w210 <= n_tt xor (16 downto 0 => w209(0));
    w211 <= w210(15 downto 0);
    w212 <= w211(15 downto 13);
    w213 <= "0" when w212 = 0 else "1";
    w214 <= (others => '0') when w208(0) = '1' else (others => '1') when w213(0) = '1' else f_zx(w211, 13);
    w215 <= n_an_m(12 downto 5);
    w216 <= n_an_r(4 downto 0);
    w217 <= n_an_m_d2(4 downto 0);
    w218 <= f_row(w216, '0', w217, '0', 10);
    w219 <= n_an_r_d1(15 downto 5);
    w220 <= w219 & "0";
    w221 <= n_an_i(9 downto 4);
    w222 <= f_zx(w220, 13) + f_zx(w221, 13);
    w223 <= "10000000000000";
    w224 <= "0";
    w225 <= n_an_q(12 downto 12);
    w226 <= n_an_q(12 downto 12);
    w227 <= not w226;
    w228 <= n_an_q(11 downto 0);
    w229 <= w224 & w225 & w227 & w228;
    w230 <= f_zx(w223, 13) - f_zx(w229, 13);
    w231 <= n_tt_d5(16 downto 16);
    w232 <= f_zx(w230, 14) when w231(0) = '1' else f_zx(w229, 14);
    w233 <= f_zx(n_an_t, 15);
    w234 <= n_xoxxx(0 downto 0);
    w235 <= not w234;
    w236 <= n_ms_d18 and w235;
    w237 <= w233 xor (14 downto 0 => w236(0));
    w238 <= w237(14 downto 14);
    w239 <= w238 xor w236;
    w240 <= w237(13 downto 0);
    w241 <= w239 & w240;
    w242 <= n_xoxxxx(0 downto 0);
    w243 <= not w242;
    w244 <= n_xsx_d18 and w243;
    w245 <= w241 xor (14 downto 0 => w244(0));
    w246 <= n_an(13 downto 0);
    w247 <= p_tw(3 downto 0);
    w248 <= f_row(w246, '0', w247, '0', 18);
    w249 <= p_tw(7 downto 4);
    w250 <= f_row(w246, '0', w249, '0', 18);
    w251 <= n_tm_1 & "0000";
    w252 <= f_zx(n_tm_0, 22) + w251;
    w253 <= w252(21 downto 6);
    w254 <= f_zx(n_an_d3, 17) + f_zx(n_tm, 17);
    w255 <= w254(14 downto 0);
    w256 <= n_xoxxxxxxxxxxxx(0 downto 0);
    w257 <= n_an_d4 when w256(0) = '1' else n_an_d3;
    w258 <= w257(14 downto 7);
    w259 <= n_an_d4(13 downto 0);
    w260 <= f_zx(w259, 15);
    w261 <= n_xoxxxxx(0 downto 0);
    w262 <= w260 when w261(0) = '1' else n_ia;
    w263 <= n_xoxxxxxx(0 downto 0);
    w264 <= p_bv when w263(0) = '1' else f_zx(p_bu, 12);
    w265 <= f_zx(n_ih, 9) - f_zx(p_sn, 9);
    w266 <= w265(7 downto 0);
    w267 <= n_bb(3 downto 0);
    w268 <= f_row(n_aa, '1', w267, '0', 19);
    w269 <= n_bb(7 downto 4);
    w270 <= f_row(n_aa, '1', w269, '0', 19);
    w271 <= n_bb(11 downto 8);
    w272 <= f_row(n_aa, '1', w271, '1', 19);
    w273 <= "11";
    w274 <= "1001101";
    w275 <= n_zn(6 downto 0);
    w276 <= n_zn(7 downto 7);
    w277 <= w275 xor (6 downto 0 => w276(0));
    w278 <= f_zx(w274, 8) - f_zx(w277, 8);
    w279 <= "11";
    w280 <= "1" when signed(w278) < signed(f_zx(w279, 8)) else "0";
    w281 <= "100000";
    w282 <= "100000";
    w283 <= "1" when signed(f_zx(w282, 8)) < signed(w278) else "0";
    w284 <= f_zx(w281, 8) when w283(0) = '1' else w278;
    w285 <= f_zx(w273, 8) when w280(0) = '1' else w284;
    w286 <= f_sx(w285, 6);
    w287 <= "100000";
    w288 <= w286 when s_nt(0) = '1' else w287;
    w289 <= n_pr_1 & "0000";
    w290 <= f_sx(n_pr_0, 23) + w289;
    w291 <= n_pr_2_d1 & "00000000";
    w292 <= f_sx(n_pr_s77, 27) + w291;
    w293 <= f_sx(w292(26 downto 9), 17);
    w294 <= n_pr(14 downto 0);
    w295 <= f_sx(w294, 16) + f_sx(p_v0, 16);
    w296 <= n_pr(16 downto 2);
    w297 <= f_sx(w296, 16) + f_zx(p_u0, 16);
    w298 <= w297(11 downto 0);
    w299 <= n_xoxxxxxxx(0 downto 0);
    w300 <= n_u1_d2 when w299(0) = '1' else n_u1_d1;
    w301 <= n_v1_d1(14 downto 0);
    w302 <= n_v1(14 downto 0);
    w303 <= w301 when w299(0) = '1' else w302;
    w304 <= "11";
    w305 <= n_xoxxxxxxxx(0 downto 0);
    w306 <= "1100";
    w307 <= f_zx(w304, 3) when w305(0) = '1' else f_sx(w306, 3);
    w308 <= (f_zx(n_uu, 14) & "1") + (f_sx(w307, 14) & w305);
    w309 <= w308(14 downto 1);
    w310 <= n_vv(14 downto 14);
    w311 <= n_vv(13 downto 11);
    w312 <= "0" when w311 = 0 else "1";
    w313 <= (others => '0') when w310(0) = '1' else (others => '1') when w312(0) = '1' else f_sx(n_vv, 11);
    w314 <= "11";
    w315 <= w305 xor s_lp;
    w316 <= "1100";
    w317 <= f_zx(w314, 3) when w315(0) = '1' else f_sx(w316, 3);
    w318 <= (f_zx(w313, 13) & "1") + (f_sx(w317, 13) & w315);
    w319 <= w318(13 downto 1);
    w320 <= n_uu(11 downto 1);
    w321 <= "11";
    w322 <= n_xoxxxxxxxxx(1 downto 1);
    w323 <= "11000";
    w324 <= f_sx(w321, 4) when w322(0) = '1' else f_sx(w323, 4);
    w325 <= (f_zx(w320, 12) & "1") + (f_sx(w324, 12) & w322);
    w326 <= w325(12 downto 1);
    w327 <= w313(10 downto 2);
    w328 <= "101";
    w329 <= w322 xor s_lp;
    w330 <= "10110";
    w331 <= f_sx(w328, 5) when w329(0) = '1' else w330;
    w332 <= (f_zx(w327, 10) & "1") + (f_sx(w331, 10) & w329);
    w333 <= w332(10 downto 1);
    w334 <= n_vv xor (14 downto 0 => s_up(0));
    w335 <= "10000000";
    w336 <= "0";
    w337 <= w335 when s_up(0) = '1' else f_zx(w336, 8);
    w338 <= w337 & "0000";
    w339 <= f_sx(w334, 16) + f_zx(w338, 16);
    w340 <= n_c_v(11 downto 0);
    w341 <= w340(10 downto 5);
    w342 <= not w341;
    w343 <= w340(11 downto 11);
    w344 <= w340(4 downto 4);
    w345 <= f_zx(w341, 7) + f_zx(w344, 7);
    w346 <= w345(5 downto 0);
    w347 <= w342 when w343(0) = '1' else w346;
    w348 <= not w346;
    w349 <= w348 when w343(0) = '1' else w341;
    w350 <= "0";
    w351 <= w340(10 downto 4);
    w352 <= "1111111";
    w353 <= "1" when w351 = w352 else "0";
    w354 <= w340(3 downto 0);
    w355 <= f_zx(w350, 4) when w353(0) = '1' else w354;
    w356 <= w344 xor w343;
    w357 <= w355 xor (3 downto 0 => w356(0));
    w358 <= "1";
    w359 <= w357 & w358;
    w360 <= n_c_u(11 downto 0);
    w361 <= w360(10 downto 5);
    w362 <= not w361;
    w363 <= w360(11 downto 11);
    w364 <= w360(4 downto 4);
    w365 <= f_zx(w361, 7) + f_zx(w364, 7);
    w366 <= w365(5 downto 0);
    w367 <= w362 when w363(0) = '1' else w366;
    w368 <= not w366;
    w369 <= w368 when w363(0) = '1' else w361;
    w370 <= "0";
    w371 <= w360(10 downto 4);
    w372 <= "1111111";
    w373 <= "1" when w371 = w372 else "0";
    w374 <= w360(3 downto 0);
    w375 <= f_zx(w370, 4) when w373(0) = '1' else w374;
    w376 <= w364 xor w363;
    w377 <= w375 xor (3 downto 0 => w376(0));
    w378 <= "1";
    w379 <= w377 & w378;
    w380 <= n_c_cv(8 downto 5);
    w381 <= not w380;
    w382 <= n_c_cv(9 downto 9);
    w383 <= n_c_cv(4 downto 4);
    w384 <= f_zx(w380, 5) + f_zx(w383, 5);
    w385 <= w384(3 downto 0);
    w386 <= w381 when w382(0) = '1' else w385;
    w387 <= not w385;
    w388 <= w387 when w382(0) = '1' else w380;
    w389 <= "0";
    w390 <= n_c_cv(8 downto 4);
    w391 <= "11111";
    w392 <= "1" when w390 = w391 else "0";
    w393 <= n_c_cv(3 downto 0);
    w394 <= f_zx(w389, 4) when w392(0) = '1' else w393;
    w395 <= w383 xor w382;
    w396 <= w394 xor (3 downto 0 => w395(0));
    w397 <= "1";
    w398 <= w396 & w397;
    w399 <= n_c_cu(10 downto 0);
    w400 <= w399(9 downto 5);
    w401 <= not w400;
    w402 <= w399(10 downto 10);
    w403 <= w399(4 downto 4);
    w404 <= f_zx(w400, 6) + f_zx(w403, 6);
    w405 <= w404(4 downto 0);
    w406 <= w401 when w402(0) = '1' else w405;
    w407 <= not w405;
    w408 <= w407 when w402(0) = '1' else w400;
    w409 <= "0";
    w410 <= w399(9 downto 4);
    w411 <= "111111";
    w412 <= "1" when w410 = w411 else "0";
    w413 <= w399(3 downto 0);
    w414 <= f_zx(w409, 4) when w412(0) = '1' else w413;
    w415 <= w403 xor w402;
    w416 <= w414 xor (3 downto 0 => w415(0));
    w417 <= "1";
    w418 <= w416 & w417;
    w419 <= n_ww(15 downto 15);
    w420 <= n_ww(15 downto 15);
    w421 <= n_ww xor (15 downto 0 => w420(0));
    w422 <= w421(14 downto 0);
    w423 <= w422(9 downto 7);
    w424 <= "0";
    w425 <= "1" when w423 = f_zx(w424, 3) else "0";
    w426 <= not w425;
    w427 <= n_ww(15 downto 15);
    w428 <= n_ww xor (15 downto 0 => w427(0));
    w429 <= w428(14 downto 0);
    w430 <= w429(14 downto 2);
    w431 <= n_ww(15 downto 15);
    w432 <= n_ww xor (15 downto 0 => w431(0));
    w433 <= w432(14 downto 0);
    w434 <= w433(14 downto 2);
    w435 <= w434 & "0";
    w436 <= f_zx(w430, 14) + w435;
    w437 <= n_uu_d1(11 downto 6);
    w438 <= w437(0 downto 0);
    w439 <= n_vv_d1(10 downto 6);
    w440 <= w439(1 downto 1);
    w441 <= w438 xor w440;
    w442 <= w437(2 downto 2);
    w443 <= w439(3 downto 3);
    w444 <= w442 and w443;
    w445 <= w441 xor w444;
    w446 <= w437(1 downto 1);
    w447 <= w437(4 downto 4);
    w448 <= w446 and w447;
    w449 <= w445 xor w448;
    w450 <= w437(1 downto 1);
    w451 <= w439(2 downto 2);
    w452 <= w450 xor w451;
    w453 <= w437(3 downto 3);
    w454 <= w439(4 downto 4);
    w455 <= w453 and w454;
    w456 <= w452 xor w455;
    w457 <= w437(2 downto 2);
    w458 <= w437(5 downto 5);
    w459 <= w457 and w458;
    w460 <= w456 xor w459;
    w461 <= w437(2 downto 2);
    w462 <= w439(3 downto 3);
    w463 <= w461 xor w462;
    w464 <= w437(4 downto 4);
    w465 <= w439(0 downto 0);
    w466 <= w464 and w465;
    w467 <= w463 xor w466;
    w468 <= w437(3 downto 3);
    w469 <= w437(0 downto 0);
    w470 <= w468 and w469;
    w471 <= w467 xor w470;
    w472 <= w437(3 downto 3);
    w473 <= w439(4 downto 4);
    w474 <= w472 xor w473;
    w475 <= w437(5 downto 5);
    w476 <= w439(1 downto 1);
    w477 <= w475 and w476;
    w478 <= w474 xor w477;
    w479 <= w437(4 downto 4);
    w480 <= w437(1 downto 1);
    w481 <= w479 and w480;
    w482 <= w478 xor w481;
    w483 <= w437(4 downto 4);
    w484 <= w439(0 downto 0);
    w485 <= w483 xor w484;
    w486 <= w437(0 downto 0);
    w487 <= w439(2 downto 2);
    w488 <= w486 and w487;
    w489 <= w485 xor w488;
    w490 <= w437(5 downto 5);
    w491 <= w437(2 downto 2);
    w492 <= w490 and w491;
    w493 <= w489 xor w492;
    w494 <= w437(5 downto 5);
    w495 <= w439(1 downto 1);
    w496 <= w494 xor w495;
    w497 <= w437(1 downto 1);
    w498 <= w439(3 downto 3);
    w499 <= w497 and w498;
    w500 <= w496 xor w499;
    w501 <= w437(0 downto 0);
    w502 <= w437(3 downto 3);
    w503 <= w501 and w502;
    w504 <= w500 xor w503;
    w505 <= w439(0 downto 0);
    w506 <= w437(3 downto 3);
    w507 <= w505 xor w506;
    w508 <= w439(2 downto 2);
    w509 <= w437(1 downto 1);
    w510 <= w508 or w509;
    w511 <= w507 xor w510;
    w512 <= w439(1 downto 1);
    w513 <= w437(4 downto 4);
    w514 <= w512 xor w513;
    w515 <= w439(3 downto 3);
    w516 <= w437(2 downto 2);
    w517 <= w515 or w516;
    w518 <= w514 xor w517;
    w519 <= w439(2 downto 2);
    w520 <= w437(5 downto 5);
    w521 <= w519 xor w520;
    w522 <= w439(4 downto 4);
    w523 <= w437(3 downto 3);
    w524 <= w522 or w523;
    w525 <= w521 xor w524;
    w526 <= w439(3 downto 3);
    w527 <= w437(0 downto 0);
    w528 <= w526 xor w527;
    w529 <= w439(0 downto 0);
    w530 <= w437(4 downto 4);
    w531 <= w529 or w530;
    w532 <= w528 xor w531;
    w533 <= w449 & w460 & w471 & w482 & w493 & w504 & w511 & w518 & w525 & w532;
    w534 <= "1100000";
    w535 <= n_w3 + f_zx(w534, 14);
    w536 <= w535 & "00";
    w537 <= f_zx(n_w3, 16) when n_sk(0) = '1' else w536;
    w538 <= w537(15 downto 1);
    w539 <= n_uu_d2(5 downto 2);
    w540 <= n_sr(9 downto 6);
    w541 <= w539 xor w540;
    w542 <= "0";
    w543 <= "1" when w541 = f_zx(w542, 4) else "0";
    w544 <= n_vv_d2(5 downto 2);
    w545 <= n_sr(3 downto 0);
    w546 <= w544 xor w545;
    w547 <= "0";
    w548 <= "1" when w546 = f_zx(w547, 4) else "0";
    w549 <= w543 and w548;
    w550 <= n_sr(4 downto 4);
    w551 <= w549 and w550;
    w552 <= w551 and n_fa;
    a_sr0 <= n_c_ve;
    a_sc0 <= n_c_ue;
    a_sc1 <= n_c_uo;
    a_sr1 <= n_c_vo;
    a_cr0 <= n_c_qe;
    a_cc0 <= n_c_pe;
    w553 <= n_xoxxxxxxxxxx(0 downto 0);
    a_cc1 <= n_c_po;
    a_cr1 <= n_c_qo;
    w554 <= "1";
    w555 <= n_we(6 downto 0);
    w556 <= not w555;
    w557 <= w554 & w556;
    w558 <= w557(7 downto 1);
    w559 <= n_we(7 downto 7);
    w560 <= f_zx(w558, 8) when w559(0) = '1' else w557;
    w561 <= w560(7 downto 2);
    w562 <= n_we(8 downto 8);
    w563 <= f_zx(w561, 8) when w562(0) = '1' else w560;
    w564 <= f_zx(n_st01, 5) - f_zx(n_st00, 5);
    w565 <= f_zx(n_st11, 5) - f_zx(n_st10, 5);
    w566 <= f_sx(n_sc01, 5) - f_sx(n_sc00, 5);
    w567 <= f_sx(n_sc11, 5) - f_sx(n_sc10, 5);
    w568 <= n_e1(7 downto 4);
    w569 <= n_we_d1(9 downto 9);
    w570 <= f_zx(w568, 8) when w569(0) = '1' else n_e1;
    w571 <= n_we_d1(14 downto 10);
    w572 <= "0";
    w573 <= "1" when w571 = f_zx(w572, 5) else "0";
    w574 <= "0";
    w575 <= w570 when w573(0) = '1' else f_zx(w574, 8);
    w576 <= f_row(n_l_yd0, '1', n_c_uf_d3, '0', 10);
    w577 <= w576(9 downto 1);
    w578 <= f_row(n_l_yd1, '1', n_c_uf_d3, '0', 10);
    w579 <= w578(9 downto 1);
    w580 <= f_row(n_l_cd0, '1', n_c_pf_d3, '0', 10);
    w581 <= w580(9 downto 1);
    w582 <= f_row(n_l_cd1, '1', n_c_pf_d3, '0', 10);
    w583 <= w582(9 downto 1);
    w584 <= n_st00_d2 & "0000";
    w585 <= f_zx(w584, 10) + f_sx(n_l_ym0, 10);
    w586 <= w585(7 downto 0);
    w587 <= n_st10_d2 & "0000";
    w588 <= f_zx(w587, 10) + f_sx(n_l_ym1, 10);
    w589 <= w588(7 downto 0);
    w590 <= n_sc00_d2 & "0000";
    w591 <= f_sx(w590, 10) + f_sx(n_l_cm0, 10);
    w592 <= w591(7 downto 0);
    w593 <= n_sc10_d2 & "0000";
    w594 <= f_sx(w593, 10) + f_sx(n_l_cm1, 10);
    w595 <= w594(7 downto 0);
    w596 <= f_zx(n_l_yh1, 9) - f_zx(n_l_yh0, 9);
    w597 <= f_sx(n_l_ch1, 9) - f_sx(n_l_ch0, 9);
    w598 <= n_c_vf_d6(2 downto 0);
    w599 <= f_row(n_l_ye, '1', w598, '0', 12);
    w600 <= n_c_vf_d6(4 downto 3);
    w601 <= f_row(n_l_ye, '1', w600, '0', 11);
    w602 <= n_c_qf_d6(2 downto 0);
    w603 <= f_row(n_l_ce, '1', w602, '0', 12);
    w604 <= n_c_qf_d6(4 downto 3);
    w605 <= f_row(n_l_ce, '1', w604, '0', 11);
    w606 <= n_xoxxxxxxxxxxx(0 downto 0);
    w607 <= p_kb when w606(0) = '1' else p_kr;
    w608 <= n_l_yg_1 & "000";
    w609 <= f_sx(n_l_yg_0, 14) + w608;
    w610 <= w609(13 downto 5);
    w611 <= n_l_cg_1 & "000";
    w612 <= f_sx(n_l_cg_0, 14) + w611;
    w613 <= w612(13 downto 5);
    w614 <= p_ky(3 downto 0);
    w615 <= f_row(n_e2_d4, '0', w614, '0', 12);
    w616 <= p_ky(5 downto 4);
    w617 <= f_row(n_e2_d4, '0', w616, '0', 10);
    w618 <= n_kc(3 downto 0);
    w619 <= f_row(n_e2_d4, '0', w618, '0', 12);
    w620 <= n_kc(5 downto 4);
    w621 <= f_row(n_e2_d4, '0', w620, '1', 10);
    w622 <= f_zx(n_l_yh0_d3, 10) + f_sx(n_l_yg, 10);
    w623 <= w622(7 downto 0);
    w624 <= f_sx(n_l_ch0_d3, 10) + f_sx(n_l_cg, 10);
    w625 <= w624(7 downto 0);
    w626 <= n_gy_1 & "0000";
    w627 <= f_zx(n_gy_0, 14) + w626;
    w628 <= f_zx(w627(13 downto 5), 8);
    w629 <= n_gc_1 & "0000";
    w630 <= f_zx(n_gc_0, 14) + w629;
    w631 <= w630(13 downto 6);
    w632 <= "0";
    w633 <= "10111110";
    w634 <= "0";
    w635 <= w633 when n_st_d8(0) = '1' else f_zx(w634, 8);
    w636 <= w635 when n_sk_d9(0) = '1' else n_l_y;
    w637 <= f_zx(w636, 9) + f_zx(n_gy, 9);
    w638 <= w637(8 downto 8);
    w639 <= "0" when w638 = 0 else "1";
    w640 <= (others => '0') when w632(0) = '1' else (others => '1') when w639(0) = '1' else f_zx(w637, 8);
    w641 <= "0";
    w642 <= f_zx(w641, 8) when n_sk_d9(0) = '1' else n_l_c;
    w643 <= f_sx(w642, 9) + f_sx(n_gc, 9);
    w644 <= "0" when w643(8 downto 7) = 0 or w643(8 downto 7) = 3 else "1";
    w645 <= f_sx(w643, 8) when w644 = "0" else w643(8) & (6 downto 0 => not w643(8));
    w646 <= n_ng_d17 & "0";
    w647 <= w646(3 downto 0);
    w648 <= f_row(n_y1, '0', w647, '0', 12);
    w649 <= w646(6 downto 4);
    w650 <= f_row(n_y1, '0', w649, '0', 11);
    w651 <= n_ng_d17(3 downto 0);
    w652 <= f_row(n_k1, '1', w651, '0', 12);
    w653 <= n_ng_d17(5 downto 4);
    w654 <= f_row(n_k1, '1', w653, '0', 10);
    w655 <= n_sh_y_1 & "0000";
    w656 <= f_zx(n_sh_y_0, 15) + w655;
    w657 <= f_zx(w656(14 downto 6), 8);
    w658 <= n_sh_c_1 & "0000";
    w659 <= f_sx(n_sh_c_0, 14) + w658;
    w660 <= f_sx(w659(13 downto 5), 8);
    w661 <= (0 => p_av(51));
    w662 <= n_sh_y when w661(0) = '1' else n_sh_ys;
    w663 <= "100000";
    w664 <= f_zx(w663, 5) - f_zx(n_ng_d20, 5);
    w665 <= n_xoxxxxxxxxxxxxx(0 downto 0);
    w666 <= s_nt and w665;
    w667 <= "0";
    w668 <= w664 when w666(0) = '1' else f_zx(w667, 5);
    w669 <= w668(4 downto 1);
    w670 <= f_sx(n_sh_cs, 9) + f_zx(w669, 9);
    w671 <= "0" when w670(8 downto 7) = 0 or w670(8 downto 7) = 3 else "1";
    w672 <= f_sx(w670, 8) when w671 = "0" else w670(8) & (6 downto 0 => not w670(8));
    w673 <= (0 => p_av(53));
    w674 <= n_nk when w673(0) = '1' else n_z_k_d1;
    w675 <= (0 => p_av(56));
    w676 <= n_sh_ys_d4 when w675(0) = '1' else n_sh_ys_d3;
    w677 <= (0 => p_av(57));
    w678 <= n_z_k_d3 when w677(0) = '1' else n_z_k_d1;
    w679 <= f_zx(n_sh_ys_d3, 9) + f_zx(n_z_l, 9);
    w680 <= f_sx(n_z_k, 9) + f_sx(n_z_m, 9);
    w681 <= n_sh_ys_d5 & "0";
    w682 <= f_zx(n_z_a, 10) + f_zx(w681, 10);
    w683 <= n_z_k_d3 & "0";
    w684 <= f_sx(n_z_ca, 10) + f_sx(w683, 10);
    w685 <= w684(9 downto 3);
    w686 <= f_sx(w685, 8);
    w687 <= n_z_s & "0";
    w688 <= f_zx(w687, 12) + f_zx(n_z_s, 12);
    w689 <= n_z_s(9 downto 1);
    w690 <= n_z_3 & "0";
    w691 <= w690 + f_zx(n_z_0, 13);
    w692 <= "1000000000";
    w693 <= w691 + f_zx(w692, 13);
    w694 <= w693(12 downto 3);
    w695 <= (0 => p_av(59));
    w696 <= "1000000";
    w697 <= w694 when w695(0) = '1' else f_zx(w696, 10);
    w698 <= n_xoxxxxxxxxxxxxxx(0 downto 0);
    w699 <= f_sx(n_z_c_d2, 7) when w698(0) = '1' else f_sx(n_z_c_d1, 7);
    w700 <= f_sx(w699, 8);
    w701 <= w700(7 downto 7);
    w702 <= not w701;
    w703 <= w700(6 downto 0);
    w704 <= "0";
    w705 <= "0";
    w706 <= w702 & w703 & w704 & w705;
    w707 <= "1000000000";
    w708 <= w706 when w695(0) = '1' else w707;
    w709 <= f_sx(n_z_c_d1, 7) when w698(0) = '1' else f_sx(n_z_c, 7);
    w710 <= f_sx(w709, 8);
    w711 <= w710(7 downto 7);
    w712 <= not w711;
    w713 <= w710(6 downto 0);
    w714 <= "0";
    w715 <= "0";
    w716 <= w712 & w713 & w714 & w715;
    w717 <= "1000000000";
    w718 <= w716 when w695(0) = '1' else w717;

    p_pipe : process(clk)
    begin
        if rising_edge(clk) then
            if o_sh = '1' then p_sh <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_sy = '1' then p_sy <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_cam = '1' then p_cam <= f_put(c_a, 5, 0); end if;
            if o_tq = '1' then p_tq <= f_put(c_a, 16, 0); end if;
            if o_lc = '1' then p_lc <= f_put(c_a, 15, 0); end if;
            if o_tw = '1' then p_tw <= f_put(c_a, 8, 0); end if;
            if o_bv = '1' then p_bv <= f_put(c_a, 12, 0); end if;
            if o_bu = '1' then p_bu <= f_put(c_a, 11, 0); end if;
            if o_v0 = '1' then p_v0 <= f_put(c_a, 15, 0); end if;
            if o_u0 = '1' then p_u0 <= f_put(c_a(17 downto 4), 13, 0); end if;
            if o_ky = '1' then p_ky <= f_put(c_a, 6, 0); end if;
            if o_kb = '1' then p_kb <= f_put(c_a, 6, 0); end if;
            if o_kr = '1' then p_kr <= f_put(c_a, 6, 0); end if;
            if o_sn = '1' then p_sn <= f_put(c_a, 8, 0); end if;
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
            n_x_my <= w55;
            n_x_mc <= w57;
            n_x_ty <= w61;
            n_x_tc <= w65;
            n_x_wy <= w67;
            n_x_wc <= w69;
            if o_m_0 = '1' then n_m <= f_put(c_a, 23, 7); elsif p_ax(6) = '1' then n_m <= n_m + f_sx(r_m(23 downto 10), 23); end if;
            if o_m_d = '1' then r_m <= f_put(c_a, 24, 6); elsif p_ax(6) = '1' then r_m <= r_m + f_sx(p_tq, 24); end if;
            r_x_l <= o_x_0;
            if o_x_0 = '1' then
                r_x <= f_put(c_a, 24, 9);
            elsif o_x_s = '1' then
                r_x <= f_put(c_a, 24, 0);
            end if;
            if r_x_l = '1' or p_ax(6) = '1' then
                if r_x_l = '1' then
                    n_x <= r_x;
                else
                    n_x <= n_x + r_x;
                end if;
            end if;
            if p_ax(6) = '1' then
                n_xo <= n_xo + 1;
            else
                n_xo <= to_unsigned(2, 2);
            end if;
            n_xb <= w79;
            n_ms <= w80;
            n_ms_d1 <= n_ms;
            n_ms_d2 <= n_ms_d1;
            n_ms_d3 <= n_ms_d2;
            n_ms_d4 <= n_ms_d3;
            n_ms_d5 <= n_ms_d4;
            n_ms_d6 <= n_ms_d5;
            n_ms_d7 <= n_ms_d6;
            n_ms_d8 <= n_ms_d7;
            n_ms_d9 <= n_ms_d8;
            n_ms_d10 <= n_ms_d9;
            n_ms_d11 <= n_ms_d10;
            n_ms_d12 <= n_ms_d11;
            n_ms_d13 <= n_ms_d12;
            n_ms_d14 <= n_ms_d13;
            n_ms_d15 <= n_ms_d14;
            n_ms_d16 <= n_ms_d15;
            n_ms_d17 <= n_ms_d16;
            n_ms_d18 <= n_ms_d17;
            n_xsx <= w81;
            n_xsx_d1 <= n_xsx;
            n_xsx_d2 <= n_xsx_d1;
            n_xsx_d3 <= n_xsx_d2;
            n_xsx_d4 <= n_xsx_d3;
            n_xsx_d5 <= n_xsx_d4;
            n_xsx_d6 <= n_xsx_d5;
            n_xsx_d7 <= n_xsx_d6;
            n_xsx_d8 <= n_xsx_d7;
            n_xsx_d9 <= n_xsx_d8;
            n_xsx_d10 <= n_xsx_d9;
            n_xsx_d11 <= n_xsx_d10;
            n_xsx_d12 <= n_xsx_d11;
            n_xsx_d13 <= n_xsx_d12;
            n_xsx_d14 <= n_xsx_d13;
            n_xsx_d15 <= n_xsx_d14;
            n_xsx_d16 <= n_xsx_d15;
            n_xsx_d17 <= n_xsx_d16;
            n_xsx_d18 <= n_xsx_d17;
            n_lb_x1 <= w96;
            n_lb_s1 <= w97;
            n_lb_s1_d1 <= n_lb_s1;
            n_lb_x3 <= w113;
            n_lb_s3 <= w114;
            if o_n_0 = '1' then n_n <= f_put(c_a, 25, 7); elsif p_ax(10) = '1' then n_n <= n_n + f_sx(r_n(14 downto 0), 25); end if;
            if o_n_d = '1' then r_n <= f_put(c_a, 15, 0); elsif p_ax(10) = '1' then r_n <= r_n + s_dd; end if;
            n_lb_k <= w117;
            n_lb_c <= w121;
            n_lb_v <= w124;
            n_lb_v_d1 <= n_lb_v;
            n_la_x1 <= w140;
            n_la_s1 <= w141;
            n_la_s1_d1 <= n_la_s1;
            n_la_s1_d2 <= n_la_s1_d1;
            n_lb_kc <= w142;
            n_nr <= w145;
            n_nr_d1 <= n_nr;
            n_nr_d2 <= n_nr_d1;
            n_nr_d3 <= n_nr_d2;
            n_nr_d4 <= n_nr_d3;
            n_nr_d5 <= n_nr_d4;
            n_nr_d6 <= n_nr_d5;
            n_nr_d7 <= n_nr_d6;
            n_la_x3 <= w161;
            n_la_s3 <= w162;
            n_la_s3_d1 <= n_la_s3;
            n_lb <= w164;
            n_lb_d1 <= n_lb;
            n_lb_d2 <= n_lb_d1;
            n_lb_d3 <= n_lb_d2;
            n_la_x4 <= w172;
            n_la_s4 <= w173;
            if p_ax(13) = '1' then
                n_xox <= n_xox + 1;
            else
                n_xox <= to_unsigned(2, 2);
            end if;
            n_dt_d <= w174;
            n_la_k <= w177;
            n_la_c <= w181;
            n_la_v <= w184;
            n_la_v_d1 <= n_la_v;
            n_dt <= w186;
            n_dt_d1 <= n_dt;
            n_dt_d2 <= n_dt_d1;
            n_dt_d3 <= n_dt_d2;
            n_dt_d4 <= n_dt_d3;
            n_la_kc <= w187;
            n_lh <= w189;
            n_lh_d1 <= n_lh;
            n_la <= w191;
            q_gt <= unsigned(C_gt(to_integer(w199)));
            n_gt <= q_gt;
            n_l1 <= w200;
            n_gl <= w202;
            n_l2 <= w203;
            if p_ax(18) = '1' then
                n_xoxx <= n_xoxx + 1;
            else
                n_xoxx <= to_unsigned(2, 2);
            end if;
            n_tt <= w207;
            n_tt_d1 <= n_tt;
            n_tt_d2 <= n_tt_d1;
            n_tt_d3 <= n_tt_d2;
            n_tt_d4 <= n_tt_d3;
            n_tt_d5 <= n_tt_d4;
            n_an_m <= w214;
            n_an_m_d1 <= n_an_m;
            n_an_m_d2 <= n_an_m_d1;
            q_an_r <= unsigned(C_an_r(to_integer(w215)));
            n_an_r <= q_an_r;
            n_an_r_d1 <= n_an_r;
            n_an_i <= w218;
            n_an_q <= w222;
            if p_ax(25) = '1' then
                n_xoxxx <= n_xoxxx + 1;
            else
                n_xoxxx <= to_unsigned(2, 2);
            end if;
            if p_ax(25) = '1' then
                n_xoxxxx <= n_xoxxxx + 1;
            else
                n_xoxxxx <= to_unsigned(2, 2);
            end if;
            n_an_t <= w232;
            n_an <= w245;
            n_an_d1 <= n_an;
            n_an_d2 <= n_an_d1;
            n_an_d3 <= n_an_d2;
            n_an_d4 <= n_an_d3;
            n_tm_0 <= w248;
            n_tm_1 <= w250;
            n_tm <= w253;
            if p_ax(29) = '1' then
                n_xoxxxxxxxxxxxx <= n_xoxxxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_ia <= w255;
            if p_ax(30) = '1' then
                n_xoxxxxx <= n_xoxxxxx + 1;
            else
                n_xoxxxxx <= to_unsigned(2, 2);
            end if;
            if p_ax(30) = '1' then
                n_xoxxxxxx <= n_xoxxxxxx + 1;
            else
                n_xoxxxxxx <= to_unsigned(2, 2);
            end if;
            n_ih <= w258;
            n_aa <= w262;
            n_bb <= w264;
            n_zn <= w266;
            n_pr_0 <= w268;
            n_pr_1 <= w270;
            n_pr_2 <= w272;
            n_pr_2_d1 <= n_pr_2;
            n_ng <= w288;
            n_ng_d1 <= n_ng;
            n_ng_d2 <= n_ng_d1;
            n_ng_d3 <= n_ng_d2;
            n_ng_d4 <= n_ng_d3;
            n_ng_d5 <= n_ng_d4;
            n_ng_d6 <= n_ng_d5;
            n_ng_d7 <= n_ng_d6;
            n_ng_d8 <= n_ng_d7;
            n_ng_d9 <= n_ng_d8;
            n_ng_d10 <= n_ng_d9;
            n_ng_d11 <= n_ng_d10;
            n_ng_d12 <= n_ng_d11;
            n_ng_d13 <= n_ng_d12;
            n_ng_d14 <= n_ng_d13;
            n_ng_d15 <= n_ng_d14;
            n_ng_d16 <= n_ng_d15;
            n_ng_d17 <= n_ng_d16;
            n_ng_d18 <= n_ng_d17;
            n_ng_d19 <= n_ng_d18;
            n_ng_d20 <= n_ng_d19;
            n_pr_s77 <= w290;
            n_pr <= w293;
            n_v1 <= w295;
            n_v1_d1 <= n_v1;
            n_u1 <= w298;
            n_u1_d1 <= n_u1;
            n_u1_d2 <= n_u1_d1;
            if p_ax(36) = '1' then
                n_xoxxxxxxx <= n_xoxxxxxxx + 1;
            else
                n_xoxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_uu <= w300;
            n_uu_d1 <= n_uu;
            n_uu_d2 <= n_uu_d1;
            n_vv <= w303;
            n_vv_d1 <= n_vv;
            n_vv_d2 <= n_vv_d1;
            if p_ax(37) = '1' then
                n_xoxxxxxxxx <= n_xoxxxxxxxx + 1;
            else
                n_xoxxxxxxxx <= to_unsigned(2, 2);
            end if;
            if p_ax(37) = '1' then
                n_xoxxxxxxxxx <= n_xoxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_c_u <= w309;
            n_c_v <= w319;
            n_c_cu <= w326;
            n_c_cv <= w333;
            n_ww <= w339;
            n_c_ve <= w347;
            n_c_vo <= w349;
            n_c_vf <= w359;
            n_c_vf_d1 <= n_c_vf;
            n_c_vf_d2 <= n_c_vf_d1;
            n_c_vf_d3 <= n_c_vf_d2;
            n_c_vf_d4 <= n_c_vf_d3;
            n_c_vf_d5 <= n_c_vf_d4;
            n_c_vf_d6 <= n_c_vf_d5;
            n_c_ue <= w367;
            n_c_uo <= w369;
            n_c_uf <= w379;
            n_c_uf_d1 <= n_c_uf;
            n_c_uf_d2 <= n_c_uf_d1;
            n_c_uf_d3 <= n_c_uf_d2;
            n_c_qe <= w386;
            n_c_qo <= w388;
            n_c_qf <= w398;
            n_c_qf_d1 <= n_c_qf;
            n_c_qf_d2 <= n_c_qf_d1;
            n_c_qf_d3 <= n_c_qf_d2;
            n_c_qf_d4 <= n_c_qf_d3;
            n_c_qf_d5 <= n_c_qf_d4;
            n_c_qf_d6 <= n_c_qf_d5;
            n_c_pe <= w406;
            n_c_po <= w408;
            n_c_pf <= w418;
            n_c_pf_d1 <= n_c_pf;
            n_c_pf_d2 <= n_c_pf_d1;
            n_c_pf_d3 <= n_c_pf_d2;
            n_sk <= w419;
            n_sk_d1 <= n_sk;
            n_sk_d2 <= n_sk_d1;
            n_sk_d3 <= n_sk_d2;
            n_sk_d4 <= n_sk_d3;
            n_sk_d5 <= n_sk_d4;
            n_sk_d6 <= n_sk_d5;
            n_sk_d7 <= n_sk_d6;
            n_sk_d8 <= n_sk_d7;
            n_sk_d9 <= n_sk_d8;
            n_fa <= w426;
            n_w3 <= w436;
            n_sr <= w533;
            if p_ax(40) = '1' then
                n_xoxxxxxxxxxx <= n_xoxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_we <= w538;
            n_we_d1 <= n_we;
            n_st <= w552;
            n_st_d1 <= n_st;
            n_st_d2 <= n_st_d1;
            n_st_d3 <= n_st_d2;
            n_st_d4 <= n_st_d3;
            n_st_d5 <= n_st_d4;
            n_st_d6 <= n_st_d5;
            n_st_d7 <= n_st_d6;
            n_st_d8 <= n_st_d7;
            if h_s(0) = '0' then n_st00 <= unsigned(q_s00); end if;
            n_st00_d1 <= n_st00;
            n_st00_d2 <= n_st00_d1;
            if h_s(1) = '0' then n_st01 <= unsigned(q_s01); end if;
            if h_s(2) = '0' then n_st10 <= unsigned(q_s10); end if;
            n_st10_d1 <= n_st10;
            n_st10_d2 <= n_st10_d1;
            if h_s(3) = '0' then n_st11 <= unsigned(q_s11); end if;
            if h_c(0) = '0' and w553(0) = '1' then n_sc00 <= unsigned(q_c00(3 downto 0)); elsif h_c(0) = '0' and w553(0) = '0' then n_sc00 <= unsigned(q_c00(7 downto 4)); end if;
            n_sc00_d1 <= n_sc00;
            n_sc00_d2 <= n_sc00_d1;
            if h_c(1) = '0' and w553(0) = '1' then n_sc01 <= unsigned(q_c01(3 downto 0)); elsif h_c(1) = '0' and w553(0) = '0' then n_sc01 <= unsigned(q_c01(7 downto 4)); end if;
            if h_c(2) = '0' and w553(0) = '1' then n_sc10 <= unsigned(q_c10(3 downto 0)); elsif h_c(2) = '0' and w553(0) = '0' then n_sc10 <= unsigned(q_c10(7 downto 4)); end if;
            n_sc10_d1 <= n_sc10;
            n_sc10_d2 <= n_sc10_d1;
            if h_c(3) = '0' and w553(0) = '1' then n_sc11 <= unsigned(q_c11(3 downto 0)); elsif h_c(3) = '0' and w553(0) = '0' then n_sc11 <= unsigned(q_c11(7 downto 4)); end if;
            n_e1 <= w563;
            n_l_yd0 <= w564;
            n_l_yd1 <= w565;
            n_l_cd0 <= w566;
            n_l_cd1 <= w567;
            n_e2 <= w575;
            n_e2_d1 <= n_e2;
            n_e2_d2 <= n_e2_d1;
            n_e2_d3 <= n_e2_d2;
            n_e2_d4 <= n_e2_d3;
            n_l_ym0 <= w577;
            n_l_ym1 <= w579;
            n_l_cm0 <= w581;
            n_l_cm1 <= w583;
            n_l_yh0 <= w586;
            n_l_yh0_d1 <= n_l_yh0;
            n_l_yh0_d2 <= n_l_yh0_d1;
            n_l_yh0_d3 <= n_l_yh0_d2;
            n_l_yh1 <= w589;
            n_l_ch0 <= w592;
            n_l_ch0_d1 <= n_l_ch0;
            n_l_ch0_d2 <= n_l_ch0_d1;
            n_l_ch0_d3 <= n_l_ch0_d2;
            n_l_ch1 <= w595;
            n_l_ye <= w596;
            n_l_ce <= w597;
            if p_ax(45) = '1' then
                n_xoxxxxxxxxxxx <= n_xoxxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_l_yg_0 <= w599;
            n_l_yg_1 <= w601;
            n_l_cg_0 <= w603;
            n_l_cg_1 <= w605;
            n_kc <= w607;
            n_l_yg <= w610;
            n_l_cg <= w613;
            n_gy_0 <= w615;
            n_gy_1 <= w617;
            n_gc_0 <= w619;
            n_gc_1 <= w621;
            n_l_y <= w623;
            n_l_c <= w625;
            n_gy <= w628;
            n_gc <= w631;
            n_y1 <= w640;
            n_k1 <= w645;
            n_sh_y_0 <= w648;
            n_sh_y_1 <= w650;
            n_sh_c_0 <= w652;
            n_sh_c_1 <= w654;
            n_sh_y <= w657;
            n_sh_c <= w660;
            n_sh_ys <= w662;
            n_sh_ys_d1 <= n_sh_ys;
            n_sh_ys_d2 <= n_sh_ys_d1;
            n_sh_ys_d3 <= n_sh_ys_d2;
            n_sh_ys_d4 <= n_sh_ys_d3;
            n_sh_ys_d5 <= n_sh_ys_d4;
            n_sh_cs <= n_sh_c;
            if p_ax(52) = '1' then
                n_xoxxxxxxxxxxxxx <= n_xoxxxxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_nk <= w672;
            n_z_k <= w674;
            n_z_k_d1 <= n_z_k;
            n_z_k_d2 <= n_z_k_d1;
            n_z_k_d3 <= n_z_k_d2;
            n_z_l <= w676;
            n_z_m <= w678;
            n_z_a <= w679;
            n_z_ca <= w680;
            n_z_s <= w682;
            n_z_c <= w686;
            n_z_c_d1 <= n_z_c;
            n_z_c_d2 <= n_z_c_d1;
            n_z_3 <= w688;
            n_z_0 <= w689;
            if p_ax(59) = '1' then
                n_xoxxxxxxxxxxxxxx <= n_xoxxxxxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_oy <= w697;
            n_ou <= w708;
            n_ov <= w718;
        end if;
    end process;

    data_out.y       <= std_logic_vector(n_oy);
    data_out.u       <= std_logic_vector(n_ou);
    data_out.v       <= std_logic_vector(n_ov);
    data_out.avid    <= p_av(C_T);
    data_out.field_n <= s_syo(2);
    data_out.vsync_n <= s_syo(1);
    data_out.hsync_n <= s_syo(0);

end architecture planetoid;
