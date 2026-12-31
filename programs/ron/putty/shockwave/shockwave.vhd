-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Shockwave
-- Author:              czartroniks
--
-- Blasts run out through the picture. Where a front passes, everything is thrown aside, squeezed in front of it and torn open behind it, and falls back
-- into place. Four blasts are on their way at any time; where they meet they add up.
--
-- Engine:
--   picture  stored whole at 128 x 128 points (4 bits, sharpened, dithered; colour 64 x 32), read anywhere, straight lines in between; where nothing moves
--            the live picture stands in its place, in full sharpness
--   blasts   every pixel looks at one of the four: its distance from the middle (two squares, a square root), how far from the front, a table for the shape
--            of the wave, two products. The four are added up and joined by straight lines from every fourth pixel to the next
--   colours  Cr and Cb are read at other distances than the brightness: the edges come apart like in a cheap lens
--
-- Latency: 76 clocks in every mode. processing_delay_clks = 76.
--
-- Controls:
--   registers_in(0)     K1  Tempo         how often there is a blast: one in two seconds to three a second
--   registers_in(1)     K2  Speed         how the front runs: evenly, or off like a shot and then slower and slower
--   registers_in(2)     K3  Width         the width of the wave, a thin ring to half the picture
--   registers_in(3)     K4  Colour Fringes how far the colours come apart in the wave
--   registers_in(4)     K5  Light         light and shade on the wave, and a bright line along the front
--   registers_in(5)     K6  Camera        strength of the camera over the printed test sheet
--   registers_in(6)(0)  S7  Blasts        Middle / Anywhere: all in the middle of the picture, or each one somewhere else
--   registers_in(6)(1)  S8  Shape         Round / Square: round waves or square ones
--   registers_in(6)(2)  S9  Way           Outwards / Inwards: the front runs out, or in to the middle
--   registers_in(6)(3)  S10 Aftershocks   Off / On: two smaller waves follow every front
--   registers_in(6)(4)  S11 Source        Video / Osc: the test sheet alone
--   registers_in(7)     P12 Force         how far everything is thrown aside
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

architecture shockwave of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 76;
    constant C_T  : natural := 72;    -- the pipeline's last clock
    constant C_TW : natural := 6;    -- where the picture goes into the stores
    constant C_CM : natural := 768;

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
    -- rows l .. m of a's square (each pair of bits once), n bits from bit 2 l on
    function f_sqr(a : unsigned; l, m, n : natural) return unsigned is
        variable av : unsigned(a'length - 1 downto 0);
        variable s, r : unsigned(n - 1 downto 0);
    begin
        av := a;
        s := (others => '0');
        for i in l to m loop
            r := (others => '0');
            r(2 * (i - l)) := '1';
            for j in i + 1 to a'length - 1 loop
                if i + j + 1 - 2 * l < n then r(i + j + 1 - 2 * l) := av(j); end if;
            end loop;
            if av(i) = '1' then s(n - 1 downto 2 * (i - l)) := s(n - 1 downto 2 * (i - l)) + r(n - 1 downto 2 * (i - l)); end if;
        end loop;
        return s;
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
    --| T1 = [0, 1024, 2435, 4043, 5792, 7656, 9616, 11659, 13777, 15962, 18209, 20513, 22870, 25276, 27730, 30227, 32767]
    --| T2 = [0, 5873, 9027, 11606, 13873, 15931, 17838, 19627, 21321, 22936, 24484, 25974, 27414, 28809, 30163, 31482, 32767]
    --| HR = [15, 2, -11, -13, -3, 12, 15]
    --| HB = [-5, -12, -9, 4, 17, 10, -5]
    --| RN = [9000, -21000, 26000, -4000]
    --| RM = [-15000, 8000, 21000, -26000]
    --| FO = [0] * 4
    --| OC = [0] * 4
    --| OR = [0] * 4
    --| OI = [0] * 4
    --| OK = [0] * 4
    --| g2 = g2 + ((k2 - g2) >> 2)
    --| g3 = g3 + ((k3 - g3) >> 2)
    --| g4 = g4 + ((k4 - g4) >> 2)
    --| g5 = g5 + ((k5 - g5) >> 2)
    --| g12 = g12 + ((p12 - g12) >> 2)
    --| # force x size (/ 4), width (1/32 unit)
    --| pa = g12 * (g12 * 0.6 + 9011)
    --| wd = g3 * 0.1875 + 1216
    --| oc = 0
    --| if i >= 3:
    --|     oc = -7680
    --| # every blast: f = how old it is, 0 .. 1
    --| ph = raw(ph + ((k1 * k1) * 0.07363 + 385) * fs)
    --| q = ph
    --| j = 0
    --| while j < 4:
    --|     f = (q >> 1) + 16384
    --|     if f < FO[j]:
    --|         # a new one, somewhere
    --|         RN[j] = rand()
    --|         RM[j] = rand()
    --|     FO[j] = f
    --|     q = raw(q + 16384)
    --|     # where its middle is
    --|     a = 4
    --|     if s7 < 0:
    --|         a = 95
    --|     OC[j] = ((RN[j] * a) << 8) + RM[j] * a + oc
    --|     # how far the front has got (1/2 unit), how loud it is
    --|     if s9 < 0:
    --|         p = 32767 - f
    --|         a = p
    --|         e = (min(f, 11460) * 2.8592) * (min(p, 4587) * 7.143)
    --|     else:
    --|         n = f >> 11
    --|         b = (f - (n << 11)) << 4
    --|         m = T1[n]
    --|         p = m + (T1[n + 1] - m) * b
    --|         m = T2[n]
    --|         m = m + (T2[n + 1] - m) * b
    --|         p = p + (m - p) * g2
    --|         a = f
    --|         e = ((min(f, 1638) * 20) * (32767 - f)) * (32767 - f * 0.23)
    --|     rr = p * 0.0915527
    --|     w = (wd * (a * 0.375 + 9011)) << 1
    --|     # which part of the numbers counts
    --|     t = rr + w * 0.16875
    --|     x2 = 0
    --|     a = ((pa * e) * w) >> 2
    --|     if t >= 1022:
    --|         x2 = 4096
    --|         a = a + a
    --|     if t >= 2044:
    --|         x2 = 8192
    --|         a = a + a
    --|     OR[j] = rr + x2
    --|     b = max(rr, w * 0.05) << 3
    --|     OK[j] = min(div(min(a, b - 1), b) >> 5, 1023)
    --|     a = div(16, w)
    --|     if s10 < 0:
    --|         a = a >> 1
    --|     OI[j] = a + ((e >> 11) << 10)
    --|     j = j + 1
    --| ca = OC[0]
    --| cb = OC[1]
    --| cc = OC[2]
    --| cd = OC[3]
    --| ra = OR[0]
    --| rb = OR[1]
    --| rc = OR[2]
    --| rd = OR[3]
    --| ia = OI[0]
    --| ib = OI[1]
    --| ic = OI[2]
    --| id = OI[3]
    --| ka = OK[0]
    --| kb = OK[1]
    --| kc = OK[2]
    --| kd = OK[3]
    --| # light, the bright line and its colour, the fringes
    --| m = min(g12 * 2.2 + 3277, 32767)
    --| b = max((pa * wd) << 2, 64)
    --| a = (g5 * 0.0562 + 276) * m
    --| a = (div(min(a, b - 1), b) + 512) >> 10
    --| if s9 >= 0:
    --|     a = 0 - a
    --| kl = a
    --| rg = ((g5 * g5) * m) * 0.00763
    --| hot = 0
    --| if g12 >= 1600:
    --|     hot = 1
    --| q = g4 * 0.0915 + 992
    --| j = q >> 10
    --| q = (q - (j << 10)) << 5
    --| hr = HR[j] + (HR[j + 1] - HR[j]) * q
    --| hb = HB[j] + (HB[j + 1] - HB[j]) * q
    --| kf = g4 * 0.00046
    --| y = (lp >> 3) - 17280
    --| dy = lp >> 2
    --| while True:
    --|     sqv = y * y + x0 + srt
    --|     t = y * 0.0592593 + 1016
    --|     wait()
    --|     sy = y
    --|     sh = y + sht
    --|     sq = sqv
    --|     vy = t
    --|     y = y + dy
    --|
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
    --| def rand():
    --|     global rn
    --|     rn = raw((rn << 2) + rn + 77)
    --|     rn = raw((rn << 4) + rn + 12345)
    --|     return rn

    -- the processor (program below as a listing; one memory for program and numbers)
    type t_cm is array (0 to C_CM - 1) of std_logic_vector(15 downto 0);
    signal r_cm   : t_cm := (
        x"080D", x"82A7", x"8803", x"06B8", x"82AF", x"06B0", x"82B7", x"024B",  -- 000
        x"880A", x"080C", x"D010", x"0805", x"424C", x"124D", x"424E", x"880A",  -- 008
        x"0807", x"424F", x"82BF", x"02DF", x"32BF", x"82DF", x"0807", x"4250",  -- 016
        x"82BF", x"02DE", x"32BF", x"82DE", x"0801", x"32DD", x"4251", x"12DD",  -- 024
        x"82DD", x"0802", x"32DC", x"4251", x"12DC", x"82DC", x"0803", x"32DB",  -- 032
        x"4251", x"12DB", x"82DB", x"0804", x"32DA", x"4251", x"12DA", x"82DA",  -- 040
        x"0806", x"32D9", x"4251", x"12D9", x"82D9", x"4252", x"1253", x"42D9",  -- 048
        x"82D8", x"02DC", x"4254", x"1255", x"82D7", x"024B", x"82D6", x"02A7",  -- 056
        x"3256", x"D044", x"0257", x"82D6", x"0800", x"4800", x"4258", x"1259",  -- 064
        x"4807", x"12D5", x"82BF", x"02BF", x"82D5", x"82D4", x"024B", x"82D3",  -- 072
        x"02D3", x"325A", x"E160", x"02D4", x"424C", x"124C", x"82D2", x"02D3",  -- 080
        x"8803", x"02D2", x"3694", x"E06C", x"025B", x"8225", x"C214", x"82BF",  -- 088
        x"02D3", x"8803", x"02BF", x"869C", x"025C", x"8225", x"C214", x"82BF",  -- 096
        x"02D3", x"8803", x"02BF", x"8698", x"02D3", x"8803", x"02D2", x"8694",  -- 104
        x"02D4", x"124C", x"82BF", x"02BF", x"82D4", x"025A", x"82D1", x"0808",  -- 112
        x"E07B", x"025D", x"82D1", x"02D3", x"8803", x"0698", x"42D1", x"82BF",  -- 120
        x"069C", x"42D1", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 128
        x"1810", x"1810", x"12BF", x"12D6", x"8690", x"080A", x"E0A9", x"025E",  -- 136
        x"32D2", x"82FE", x"82D1", x"325F", x"D096", x"024B", x"125F", x"82FF",  -- 144
        x"4260", x"12FF", x"1810", x"1810", x"82FD", x"02D2", x"3261", x"D0A1",  -- 152
        x"024B", x"1261", x"82FB", x"4262", x"12FB", x"1810", x"42FD", x"82FA",  -- 160
        x"C0F4", x"02D2", x"4263", x"82F9", x"1810", x"1810", x"1810", x"1810",  -- 168
        x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"82BF",  -- 176
        x"02D2", x"32BF", x"1810", x"1810", x"1810", x"1810", x"82F8", x"02F9",  -- 184
        x"8803", x"06E0", x"82F7", x"02F9", x"1264", x"8803", x"06E0", x"32F7",  -- 192
        x"42F8", x"12F7", x"82FE", x"02F9", x"8803", x"06C0", x"82F7", x"02F9",  -- 200
        x"1264", x"8803", x"06C0", x"32F7", x"42F8", x"12F7", x"82F7", x"32FE",  -- 208
        x"42DD", x"12FE", x"82FE", x"02D2", x"82D1", x"4265", x"82BF", x"025E",  -- 216
        x"32BF", x"82FF", x"025E", x"32D2", x"82FD", x"02D2", x"3266", x"D0E9",  -- 224
        x"024B", x"1266", x"82FB", x"4251", x"12FB", x"1810", x"1810", x"1810",  -- 232
        x"1810", x"42FD", x"42FF", x"82FA", x"02FE", x"4267", x"82F6", x"02D1",  -- 240
        x"4268", x"1253", x"42D7", x"1810", x"82F5", x"4269", x"12F6", x"82F4",  -- 248
        x"024B", x"82F3", x"02D8", x"42FA", x"42F5", x"4251", x"82D1", x"02F4",  -- 256
        x"326A", x"D10F", x"026B", x"82F3", x"02D1", x"12D1", x"82D1", x"02F4",  -- 264
        x"326C", x"D117", x"0251", x"82F3", x"02D1", x"12D1", x"82D1", x"02D3",  -- 272
        x"8803", x"02F6", x"12F3", x"868C", x"02F5", x"4266", x"82BF", x"02F6",  -- 280
        x"32BF", x"E123", x"024B", x"12BF", x"1810", x"1810", x"1810", x"82F8",  -- 288
        x"3264", x"82BF", x"02D1", x"32BF", x"D12E", x"024B", x"12BF", x"82F2",  -- 296
        x"02F8", x"82F1", x"026D", x"8242", x"C226", x"426E", x"326F", x"D139",  -- 304
        x"024B", x"126F", x"82FC", x"02D3", x"8803", x"02FC", x"8684", x"0263",  -- 312
        x"82F2", x"02F5", x"82F1", x"0270", x"8242", x"C226", x"82D1", x"080B",  -- 320
        x"E14C", x"02D1", x"424C", x"82D1", x"02D3", x"8803", x"02FA", x"4263",  -- 328
        x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 336
        x"1810", x"1810", x"12D1", x"8688", x"02D3", x"1264", x"82D3", x"C050",  -- 344
        x"0290", x"8811", x"0291", x"880C", x"0292", x"8812", x"0293", x"8821",  -- 352
        x"028C", x"8814", x"028D", x"8822", x"028E", x"8841", x"028F", x"8818",  -- 360
        x"0288", x"8824", x"0289", x"8842", x"028A", x"8881", x"028B", x"8828",  -- 368
        x"0284", x"8844", x"0285", x"8882", x"0286", x"8901", x"0287", x"8830",  -- 376
        x"02D9", x"4271", x"12D9", x"1810", x"1271", x"325E", x"D188", x"024B",  -- 384
        x"125E", x"82F7", x"02D8", x"42D7", x"1810", x"1810", x"3250", x"E191",  -- 392
        x"024B", x"1250", x"82F8", x"02DA", x"4272", x"1273", x"42F7", x"82D1",  -- 400
        x"02F8", x"3264", x"82BF", x"02D1", x"32BF", x"D19F", x"024B", x"12BF",  -- 408
        x"82F2", x"02F8", x"82F1", x"0274", x"8242", x"C226", x"124F", x"424E",  -- 416
        x"82D1", x"080A", x"D1AE", x"024B", x"32D1", x"82D1", x"02D1", x"8850",  -- 424
        x"02DA", x"42DA", x"42F7", x"4275", x"8888", x"024B", x"8848", x"02D9",  -- 432
        x"3276", x"D1BC", x"0264", x"8848", x"02DB", x"4277", x"1278", x"82D4",  -- 440
        x"424E", x"82D3", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 448
        x"1810", x"1810", x"1810", x"1810", x"82BF", x"02D4", x"32BF", x"1810",  -- 456
        x"1810", x"1810", x"1810", x"1810", x"82D4", x"02D3", x"8803", x"06A8",  -- 464
        x"82BF", x"02D3", x"1264", x"8803", x"06A8", x"32BF", x"42D4", x"82FF",  -- 472
        x"02D3", x"8803", x"06A8", x"12FF", x"8860", x"06A0", x"82BF", x"02D3",  -- 480
        x"1264", x"8803", x"06A0", x"32BF", x"42D4", x"82FF", x"02D3", x"8803",  -- 488
        x"06A0", x"12FF", x"8904", x"02DB", x"4279", x"8884", x"02AF", x"426B",  -- 496
        x"327A", x"8243", x"02AF", x"4251", x"8244", x"0243", x"4243", x"12B7",  -- 504
        x"12DE", x"8245", x"0243", x"427B", x"127C", x"82F4", x"A000", x"0243",  -- 512
        x"8806", x"12DF", x"8805", x"0245", x"8809", x"02F4", x"8902", x"0243",  -- 520
        x"1244", x"8243", x"C1FD", x"C213", x"0246", x"1810", x"1810", x"1246",  -- 528
        x"127D", x"8247", x"0247", x"8246", x"1810", x"1810", x"1810", x"1810",  -- 536
        x"1246", x"127E", x"8247", x"0247", x"8246", x"C214", x"024B", x"8248",  -- 544
        x"0279", x"8249", x"024B", x"3249", x"E241", x"0248", x"1248", x"8248",  -- 552
        x"02F2", x"12F2", x"32F1", x"824A", x"D23A", x"82F2", x"0248", x"1264",  -- 560
        x"8248", x"C23D", x"02F2", x"12F2", x"82F2", x"0249", x"3264", x"8249",  -- 568
        x"C22A", x"0248", x"C226", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 576
        x"0000", x"0000", x"0000", x"0000", x"4000", x"0190", x"0020", x"0200",  -- 584
        x"0040", x"2000", x"4CCD", x"2333", x"1800", x"04C0", x"0003", x"E200",  -- 592
        x"096D", x"0181", x"0004", x"C05F", x"C067", x"005F", x"7FFF", x"11EB",  -- 600
        x"6493", x"2CC4", x"36FD", x"0010", x"0001", x"1D71", x"0666", x"0BB8",  -- 608
        x"3000", x"159A", x"03FE", x"1000", x"07FC", x"C135", x"0400", x"03FF",  -- 616
        x"C146", x"0CCD", x"0732", x"0114", x"C1A6", x"00FA", x"0640", x"0BB6",  -- 624
        x"03E0", x"000F", x"4380", x"0796", x"03F8", x"004D", x"3039", x"0000",  -- 632
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 640
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 648
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 656
        x"C568", x"1F40", x"5208", x"9A70", x"2328", x"ADF8", x"6590", x"F060",  -- 664
        x"FFFB", x"FFF4", x"FFF7", x"0004", x"0011", x"000A", x"FFFB", x"0000",  -- 672
        x"000F", x"0002", x"FFF5", x"FFF3", x"FFFD", x"000C", x"000F", x"0000",  -- 680
        x"7080", x"7080", x"7080", x"3F48", x"3F48", x"3F48", x"3F48", x"0000",  -- 688
        x"0080", x"0100", x"00C0", x"0120", x"0240", x"00F0", x"01E0", x"0000",  -- 696
        x"0000", x"16F1", x"2343", x"2D56", x"3631", x"3E3B", x"45AE", x"4CAB",  -- 704
        x"5349", x"5998", x"5FA4", x"6576", x"6B16", x"7089", x"75D3", x"7AFA",  -- 712
        x"7FFF", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 720
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 728
        x"0000", x"0400", x"0983", x"0FCB", x"16A0", x"1DE8", x"2590", x"2D8B",  -- 736
        x"35D1", x"3E5A", x"4721", x"5021", x"5956", x"62BC", x"6C52", x"7613",  -- 744
        x"7FFF", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 752
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"   -- 760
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

    signal s_s8, s_s9, s_s10, s_sdv : unsigned(0 downto 0) := "0";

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
    signal o_ca : std_logic;
    signal o_cb : std_logic;
    signal o_cc : std_logic;
    signal o_cd : std_logic;
    signal o_ra : std_logic;
    signal o_rb : std_logic;
    signal o_rc : std_logic;
    signal o_rd : std_logic;
    signal o_ia : std_logic;
    signal o_ib : std_logic;
    signal o_ic : std_logic;
    signal o_id : std_logic;
    signal o_ka : std_logic;
    signal o_kb : std_logic;
    signal o_kc : std_logic;
    signal o_kd : std_logic;
    signal o_hot : std_logic;
    signal o_kf : std_logic;
    signal o_vy : std_logic;
    signal o_kl : std_logic;
    signal o_rg : std_logic;
    signal o_hb : std_logic;
    signal o_hr : std_logic;

    -- the pixel pipeline
    signal p_sh : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_sy : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_cam : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_hot : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_kf : unsigned(3 downto 0) := to_unsigned(0, 4);
    signal p_vy : unsigned(12 downto 0) := to_unsigned(0, 13);
    signal p_kl : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_rg : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_hb : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_hr : unsigned(5 downto 0) := to_unsigned(0, 6);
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
    signal n_xa : unsigned(11 downto 0) := (others => '0');
    signal n_xa_i : unsigned(2 downto 0) := "010";
    signal n_cxa : unsigned(7 downto 0) := (others => '0');
    signal r_ca_0 : unsigned(15 downto 0) := (others => '0');
    signal r_ca_1 : unsigned(15 downto 0) := (others => '0');
    signal r_ca_2 : unsigned(15 downto 0) := (others => '0');
    signal r_ca_3 : unsigned(15 downto 0) := (others => '0');
    signal n_cya : unsigned(7 downto 0) := (others => '0');
    signal n_dxa : unsigned(11 downto 0) := (others => '0');
    signal w70 : unsigned(10 downto 0);
    signal w71 : unsigned(10 downto 0);
    signal w72 : unsigned(11 downto 0);
    signal n_dya : unsigned(11 downto 0) := (others => '0');
    signal w73 : unsigned(9 downto 0);
    signal w74 : unsigned(11 downto 0);
    signal n_cm : unsigned(0 downto 0) := (others => '0');
    signal w75 : unsigned(0 downto 0);
    signal w76 : unsigned(11 downto 0);
    signal w77 : unsigned(10 downto 0);
    signal w78 : unsigned(10 downto 0);
    signal w79 : unsigned(0 downto 0);
    signal w80 : unsigned(10 downto 0);
    signal w81 : unsigned(9 downto 0);
    signal w82 : unsigned(0 downto 0);
    signal n_cm_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d12 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d13 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d14 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d15 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d16 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d17 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d18 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d19 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d20 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d21 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d22 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d23 : unsigned(0 downto 0) := (others => '0');
    signal n_cm_d24 : unsigned(0 downto 0) := (others => '0');
    signal n_ax : unsigned(10 downto 0) := (others => '0');
    signal w83 : unsigned(0 downto 0);
    signal w84 : unsigned(11 downto 0);
    signal w85 : unsigned(10 downto 0);
    signal n_ay : unsigned(9 downto 0) := (others => '0');
    signal w86 : unsigned(0 downto 0);
    signal w87 : unsigned(10 downto 0);
    signal w88 : unsigned(9 downto 0);
    signal n_bx : unsigned(10 downto 0) := (others => '0');
    signal w89 : unsigned(0 downto 0);
    signal w90 : unsigned(0 downto 0);
    signal w91 : unsigned(10 downto 0);
    signal n_bx_d1 : unsigned(10 downto 0) := (others => '0');
    signal n_by : unsigned(9 downto 0) := (others => '0');
    signal w92 : unsigned(0 downto 0);
    signal w93 : unsigned(0 downto 0);
    signal w94 : unsigned(0 downto 0);
    signal w95 : unsigned(9 downto 0);
    signal n_by_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_x2_1 : unsigned(11 downto 0) := (others => '0');
    signal w96 : unsigned(11 downto 0);
    signal n_x2_2 : unsigned(5 downto 0) := (others => '0');
    signal w97 : unsigned(5 downto 0);
    signal n_x2_0 : unsigned(15 downto 0) := (others => '0');
    signal w98 : unsigned(15 downto 0);
    signal n_x2_h : unsigned(13 downto 0) := (others => '0');
    signal w99 : unsigned(13 downto 0);
    signal w100 : unsigned(13 downto 0);
    signal n_y2_0 : unsigned(14 downto 0) := (others => '0');
    signal w101 : unsigned(14 downto 0);
    signal n_y2_1 : unsigned(11 downto 0) := (others => '0');
    signal w102 : unsigned(11 downto 0);
    signal n_x2 : unsigned(21 downto 0) := (others => '0');
    signal w103 : unsigned(21 downto 0);
    signal w104 : unsigned(21 downto 0);
    signal n_y2 : unsigned(19 downto 0) := (others => '0');
    signal w105 : unsigned(19 downto 0);
    signal w106 : unsigned(19 downto 0);
    signal n_q2 : unsigned(22 downto 0) := (others => '0');
    signal w107 : unsigned(22 downto 0);
    signal n_rt_x1 : unsigned(17 downto 0) := (others => '0');
    signal w108 : unsigned(21 downto 0);
    signal w109 : unsigned(5 downto 0);
    signal w110 : unsigned(15 downto 0);
    signal w111 : unsigned(21 downto 0);
    signal w112 : unsigned(15 downto 0);
    signal w113 : unsigned(0 downto 0);
    signal w114 : unsigned(0 downto 0);
    signal w115 : unsigned(21 downto 0);
    signal w116 : unsigned(13 downto 0);
    signal w117 : unsigned(7 downto 0);
    signal w118 : unsigned(21 downto 0);
    signal w119 : unsigned(7 downto 0);
    signal w120 : unsigned(0 downto 0);
    signal w121 : unsigned(0 downto 0);
    signal w122 : unsigned(21 downto 0);
    signal w123 : unsigned(17 downto 0);
    signal n_rt_k1 : unsigned(1 downto 0) := (others => '0');
    signal w124 : unsigned(1 downto 0);
    signal n_rt_k1_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_rt_k1_d2 : unsigned(1 downto 0) := (others => '0');
    signal n_rt_k1_d3 : unsigned(1 downto 0) := (others => '0');
    signal n_rt_k1_d4 : unsigned(1 downto 0) := (others => '0');
    signal n_rt_k1_d5 : unsigned(1 downto 0) := (others => '0');
    signal n_rt_k1_d6 : unsigned(1 downto 0) := (others => '0');
    signal n_rt_x3 : unsigned(11 downto 0) := (others => '0');
    signal w125 : unsigned(13 downto 0);
    signal w126 : unsigned(3 downto 0);
    signal w127 : unsigned(17 downto 0);
    signal w128 : unsigned(3 downto 0);
    signal w129 : unsigned(0 downto 0);
    signal w130 : unsigned(0 downto 0);
    signal w131 : unsigned(17 downto 0);
    signal w132 : unsigned(13 downto 0);
    signal w133 : unsigned(11 downto 0);
    signal w134 : unsigned(1 downto 0);
    signal w135 : unsigned(13 downto 0);
    signal w136 : unsigned(1 downto 0);
    signal w137 : unsigned(0 downto 0);
    signal w138 : unsigned(0 downto 0);
    signal w139 : unsigned(13 downto 0);
    signal w140 : unsigned(11 downto 0);
    signal n_rt_x3_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_rt_x3_d2 : unsigned(11 downto 0) := (others => '0');
    signal n_rt_k3 : unsigned(1 downto 0) := (others => '0');
    signal w141 : unsigned(1 downto 0);
    signal n_rt_k3_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_rt_k3_d2 : unsigned(1 downto 0) := (others => '0');
    signal n_rt_k3_d3 : unsigned(1 downto 0) := (others => '0');
    signal n_rt_k3_d4 : unsigned(1 downto 0) := (others => '0');
    signal n_rt_k3_d5 : unsigned(1 downto 0) := (others => '0');
    signal n_rt_r : unsigned(15 downto 0) := (others => '0');
    type t_rt_r is array (0 to 255) of std_logic_vector(15 downto 0);
    constant C_rt_r : t_rt_r := (
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000100000", "0000001000100000",
        "0000010000011111", "0000011000011111", "0000100000011111", "0000100111011111", "0000101111011110", "0000110111011110",
        "0000111110011110", "0001000110011110", "0001001101011110", "0001010101011101", "0001011100011101", "0001100011011101",
        "0001101010011101", "0001110010011101", "0001111001011101", "0010000000011100", "0010000111011100", "0010001110011100",
        "0010010101011100", "0010011100011100", "0010100011011100", "0010101010011011", "0010110001011011", "0010111000011011",
        "0010111110011011", "0011000101011011", "0011001100011011", "0011010010011010", "0011011001011010", "0011100000011010",
        "0011100110011010", "0011101101011010", "0011110011011010", "0011111010011010", "0100000000011010", "0100000110011001",
        "0100001101011001", "0100010011011001", "0100011001011001", "0100100000011001", "0100100110011001", "0100101100011001",
        "0100110010011001", "0100111000011000", "0100111110011000", "0101000101011000", "0101001011011000", "0101010001011000",
        "0101010111011000", "0101011101011000", "0101100011011000", "0101101001011000", "0101101110011000", "0101110100010111",
        "0101111010010111", "0110000000010111", "0110000110010111", "0110001100010111", "0110010001010111", "0110010111010111",
        "0110011101010111", "0110100010010111", "0110101000010111", "0110101110010110", "0110110011010110", "0110111001010110",
        "0110111111010110", "0111000100010110", "0111001010010110", "0111001111010110", "0111010101010110", "0111011010010110",
        "0111100000010110", "0111100101010110", "0111101011010110", "0111110000010110", "0111110101010101", "0111111011010101",
        "1000000000010101", "1000000101010101", "1000001011010101", "1000010000010101", "1000010101010101", "1000011010010101",
        "1000100000010101", "1000100101010101", "1000101010010101", "1000101111010101", "1000110100010101", "1000111010010101",
        "1000111111010100", "1001000100010100", "1001001001010100", "1001001110010100", "1001010011010100", "1001011000010100",
        "1001011101010100", "1001100010010100", "1001100111010100", "1001101100010100", "1001110001010100", "1001110110010100",
        "1001111011010100", "1010000000010100", "1010000101010100", "1010001010010100", "1010001111010011", "1010010100010011",
        "1010011000010011", "1010011101010011", "1010100010010011", "1010100111010011", "1010101100010011", "1010110001010011",
        "1010110101010011", "1010111010010011", "1010111111010011", "1011000100010011", "1011001000010011", "1011001101010011",
        "1011010010010011", "1011010110010011", "1011011011010011", "1011100000010011", "1011100100010011", "1011101001010010",
        "1011101110010010", "1011110010010010", "1011110111010010", "1011111011010010", "1100000000010010", "1100000101010010",
        "1100001001010010", "1100001110010010", "1100010010010010", "1100010111010010", "1100011011010010", "1100100000010010",
        "1100100100010010", "1100101001010010", "1100101101010010", "1100110010010010", "1100110110010010", "1100111010010010",
        "1100111111010010", "1101000011010010", "1101001000010010", "1101001100010010", "1101010000010001", "1101010101010001",
        "1101011001010001", "1101011110010001", "1101100010010001", "1101100110010001", "1101101011010001", "1101101111010001",
        "1101110011010001", "1101110111010001", "1101111100010001", "1110000000010001", "1110000100010001", "1110001001010001",
        "1110001101010001", "1110010001010001", "1110010101010001", "1110011001010001", "1110011110010001", "1110100010010001",
        "1110100110010001", "1110101010010001", "1110101110010001", "1110110011010001", "1110110111010001", "1110111011010001",
        "1110111111010001", "1111000011010000", "1111000111010000", "1111001011010000", "1111001111010000", "1111010100010000",
        "1111011000010000", "1111011100010000", "1111100000010000", "1111100100010000", "1111101000010000", "1111101100010000",
        "1111110000010000", "1111110100010000", "1111111000010000", "1111111100010000");
    signal q_rt_r : unsigned(15 downto 0) := (others => '0');
    signal w142 : unsigned(7 downto 0);
    signal n_rt_m : unsigned(9 downto 0) := (others => '0');
    signal w143 : unsigned(5 downto 0);
    signal w144 : unsigned(3 downto 0);
    signal w145 : unsigned(9 downto 0);
    signal n_rt_1 : unsigned(0 downto 0) := (others => '0');
    signal w146 : unsigned(1 downto 0);
    signal w147 : unsigned(0 downto 0);
    signal w148 : unsigned(0 downto 0);
    signal w149 : unsigned(0 downto 0);
    signal n_rt_v : unsigned(9 downto 0) := (others => '0');
    signal w150 : unsigned(9 downto 0);
    signal n_rt_y : unsigned(11 downto 0) := (others => '0');
    signal w151 : unsigned(10 downto 0);
    signal w152 : unsigned(3 downto 0);
    signal w153 : unsigned(11 downto 0);
    signal n_rt_a : unsigned(11 downto 0) := (others => '0');
    signal w154 : unsigned(10 downto 0);
    signal w155 : unsigned(0 downto 0);
    signal w156 : unsigned(11 downto 0);
    signal w157 : unsigned(3 downto 0);
    signal w158 : unsigned(11 downto 0);
    signal w159 : unsigned(3 downto 0);
    signal w160 : unsigned(0 downto 0);
    signal w161 : unsigned(11 downto 0);
    signal w162 : unsigned(7 downto 0);
    signal w163 : unsigned(11 downto 0);
    signal w164 : unsigned(0 downto 0);
    signal w165 : unsigned(11 downto 0);
    signal n_rt : unsigned(11 downto 0) := (others => '0');
    signal w166 : unsigned(9 downto 0);
    signal w167 : unsigned(11 downto 0);
    signal w168 : unsigned(3 downto 0);
    signal w169 : unsigned(0 downto 0);
    signal w170 : unsigned(11 downto 0);
    signal w171 : unsigned(10 downto 0);
    signal w172 : unsigned(11 downto 0);
    signal w173 : unsigned(0 downto 0);
    signal w174 : unsigned(11 downto 0);
    signal n_ra : unsigned(11 downto 0) := (others => '0');
    signal r_ra_0 : unsigned(13 downto 0) := (others => '0');
    signal r_ra_1 : unsigned(13 downto 0) := (others => '0');
    signal r_ra_2 : unsigned(13 downto 0) := (others => '0');
    signal r_ra_3 : unsigned(13 downto 0) := (others => '0');
    signal n_rd : unsigned(12 downto 0) := (others => '0');
    signal w175 : unsigned(12 downto 0);
    signal w176 : unsigned(12 downto 0);
    signal n_iw : unsigned(9 downto 0) := (others => '0');
    signal r_ia_0 : unsigned(13 downto 0) := (others => '0');
    signal r_ia_1 : unsigned(13 downto 0) := (others => '0');
    signal r_ia_2 : unsigned(13 downto 0) := (others => '0');
    signal r_ia_3 : unsigned(13 downto 0) := (others => '0');
    signal n_sm_0 : unsigned(16 downto 0) := (others => '0');
    signal w177 : unsigned(3 downto 0);
    signal w178 : unsigned(16 downto 0);
    signal n_sm_1 : unsigned(16 downto 0) := (others => '0');
    signal w179 : unsigned(3 downto 0);
    signal w180 : unsigned(16 downto 0);
    signal n_sm_2 : unsigned(14 downto 0) := (others => '0');
    signal w181 : unsigned(1 downto 0);
    signal w182 : unsigned(14 downto 0);
    signal n_sm_2_d1 : unsigned(14 downto 0) := (others => '0');
    signal n_sm_s56 : unsigned(20 downto 0) := (others => '0');
    signal w183 : unsigned(20 downto 0);
    signal w184 : unsigned(20 downto 0);
    signal n_sm : unsigned(15 downto 0) := (others => '0');
    signal w185 : unsigned(22 downto 0);
    signal w186 : unsigned(22 downto 0);
    signal w187 : unsigned(15 downto 0);
    signal n_s : unsigned(10 downto 0) := (others => '0');
    signal w188 : unsigned(0 downto 0);
    signal w189 : unsigned(10 downto 0);
    signal n_s_d1 : unsigned(10 downto 0) := (others => '0');
    signal n_s_d2 : unsigned(10 downto 0) := (others => '0');
    signal n_wv : unsigned(15 downto 0) := (others => '0');
    type t_wv is array (0 to 255) of std_logic_vector(15 downto 0);
    constant C_wv : t_wv := (
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "1111111110000000", "1111111110000000", "1111111110000000",
        "1111111110000000", "1111111100000000", "1111111010000000", "1111111011111111", "1111110111111111", "1111110101111111",
        "1111110001111111", "1111101101111111", "1111100111111110", "1111011111111110", "1111010111111101", "1111001101111101",
        "1111000001111100", "1110110001111100", "1110100001111011", "1110001111111011", "1101111001111010", "1101100001111010",
        "1101001001111001", "1100101101111001", "1100010001111001", "1011110011111001", "1011010101111001", "1010110111111001",
        "1010011011111010", "1010000001111011", "1001101011111100", "1001011011111101", "1001001111111111", "1001001000000001",
        "1001001010000011", "1001010100000101", "1001101000000111", "1010000010001001", "1010100110001011", "1011010010001101",
        "1100000110001110", "1100111110001111", "1101111100010000", "1110111110010001", "0000000000010001", "0001000010010000",
        "0010000100001111", "0011000010001110", "0011111010001101", "0100101110001011", "0101011010001001", "0101111110000111",
        "0110011000000101", "0110101100000011", "0110110110000001", "0110111001111111", "0110110011111101", "0110100111111100",
        "0110010111111011", "0110000001111010", "0101100111111001", "0101001011111001", "0100101101111001", "0100001111111001",
        "0011110001111001", "0011010101111001", "0010111001111010", "0010100001111010", "0010001001111011", "0001110011111011",
        "0001100001111100", "0001010001111100", "0001000001111101", "0000110101111101", "0000101011111110", "0000100011111110",
        "0000011011111111", "0000010101111111", "0000010001111111", "0000001101111111", "0000001011111111", "0000000110000000",
        "0000000110000000", "0000000100000000", "0000000010000000", "0000000010000000", "0000000010000000", "0000000010000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "1111111110000000", "1111111111111111", "1111111101111111", "1111111001111111", "1111110101111110",
        "1111101101111110", "1111100101111101", "1111011001111100", "1111001001111100", "1110111001111100", "1110100111111100",
        "1110010101111100", "1110000111111110", "1101111110000000", "1101111100000010", "1110000110000101", "1110011000000111",
        "1110110100001001", "1111011000001010", "1111111110001001", "0000100100001000", "0001000100000110", "0001011010000011",
        "0001100111111111", "0001100011111100", "0001010011111001", "0000110101110110", "0000001101110100", "1111011101110011",
        "1110101011110100", "1101111001110101", "1101001111111000", "1100110001111100", "1100100010000001", "1100101000000111",
        "1101000010001011", "1101101110001111", "1110101100010001", "1111110010010010", "0000111000010000", "0001111010001101",
        "0010101100001000", "0011001100000010", "0011010101111100", "0011000111110111", "0010100011110010", "0001101011101110",
        "0000100101101100", "1111010011101010", "1101111011101010", "1100100101101100", "1011010011110000", "1010010011110101",
        "1001101001111101", "1001011010000110", "1001110010001111", "1010101100010111", "1100001000011101", "1101111110100001",
        "0000000000100001", "0010000100011110", "0011111100011000", "0101011010010000", "0110011000000111", "0110110111111111",
        "0110110011111001", "0110010111110100", "0101100111110010", "0100101101110001", "0011110001110010", "0010111001110100",
        "0010001001110110", "0001100001111000", "0001000001111010", "0000101011111100", "0000011011111101", "0000010001111110",
        "0000001011111111", "0000000111111111", "0000000010000000", "0000000010000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000");
    signal q_wv : unsigned(15 downto 0) := (others => '0');
    signal w190 : unsigned(0 downto 0);
    signal w191 : unsigned(0 downto 0);
    signal w192 : unsigned(5 downto 0);
    signal w193 : unsigned(7 downto 0);
    signal n_wv_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_wm_0 : unsigned(10 downto 0) := (others => '0');
    signal w194 : unsigned(6 downto 0);
    signal w195 : unsigned(3 downto 0);
    signal w196 : unsigned(10 downto 0);
    signal n_ra0 : unsigned(4 downto 0) := (others => '0');
    signal w197 : unsigned(0 downto 0);
    signal w198 : unsigned(0 downto 0);
    signal w199 : unsigned(10 downto 0);
    signal w200 : unsigned(9 downto 0);
    signal w201 : unsigned(10 downto 0);
    signal w202 : unsigned(0 downto 0);
    signal w203 : unsigned(10 downto 0);
    signal w204 : unsigned(9 downto 0);
    signal w205 : unsigned(10 downto 0);
    signal w206 : unsigned(8 downto 0);
    signal w207 : unsigned(3 downto 0);
    signal w208 : unsigned(0 downto 0);
    signal w209 : unsigned(4 downto 0);
    signal n_g : unsigned(9 downto 0) := (others => '0');
    signal w210 : unsigned(8 downto 0);
    signal w211 : unsigned(7 downto 0);
    signal w212 : unsigned(9 downto 0);
    signal n_kk : unsigned(9 downto 0) := (others => '0');
    signal r_ka_0 : unsigned(9 downto 0) := (others => '0');
    signal r_ka_1 : unsigned(9 downto 0) := (others => '0');
    signal r_ka_2 : unsigned(9 downto 0) := (others => '0');
    signal r_ka_3 : unsigned(9 downto 0) := (others => '0');
    signal n_rl : unsigned(3 downto 0) := (others => '0');
    signal w213 : unsigned(3 downto 0);
    signal n_rl_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_rl_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_rl_d3 : unsigned(3 downto 0) := (others => '0');
    signal n_rl_d4 : unsigned(3 downto 0) := (others => '0');
    signal n_rl_d5 : unsigned(3 downto 0) := (others => '0');
    signal n_rl_d6 : unsigned(3 downto 0) := (others => '0');
    signal n_rl_d7 : unsigned(3 downto 0) := (others => '0');
    signal n_rl_d8 : unsigned(3 downto 0) := (others => '0');
    signal n_rl_d9 : unsigned(3 downto 0) := (others => '0');
    signal n_rl_d10 : unsigned(3 downto 0) := (others => '0');
    signal n_rl_d11 : unsigned(3 downto 0) := (others => '0');
    signal n_rl_d12 : unsigned(3 downto 0) := (others => '0');
    signal n_rl_d13 : unsigned(3 downto 0) := (others => '0');
    signal n_rl_d14 : unsigned(3 downto 0) := (others => '0');
    signal n_rl_d15 : unsigned(3 downto 0) := (others => '0');
    signal n_rl_d16 : unsigned(3 downto 0) := (others => '0');
    signal n_rl_d17 : unsigned(3 downto 0) := (others => '0');
    signal n_rl_d18 : unsigned(3 downto 0) := (others => '0');
    signal n_gk_0 : unsigned(13 downto 0) := (others => '0');
    signal w214 : unsigned(8 downto 0);
    signal w215 : unsigned(3 downto 0);
    signal w216 : unsigned(13 downto 0);
    signal n_gk_1 : unsigned(13 downto 0) := (others => '0');
    signal w217 : unsigned(3 downto 0);
    signal w218 : unsigned(13 downto 0);
    signal n_gk_2 : unsigned(10 downto 0) := (others => '0');
    signal w219 : unsigned(0 downto 0);
    signal w220 : unsigned(10 downto 0);
    signal n_gk_2_d1 : unsigned(10 downto 0) := (others => '0');
    signal n_xb : unsigned(11 downto 0) := (others => '0');
    signal n_xb_i : unsigned(2 downto 0) := "010";
    signal n_cxb : unsigned(7 downto 0) := (others => '0');
    signal n_cyb : unsigned(7 downto 0) := (others => '0');
    signal n_gk_s66 : unsigned(17 downto 0) := (others => '0');
    signal w221 : unsigned(17 downto 0);
    signal w222 : unsigned(17 downto 0);
    signal n_dxb : unsigned(11 downto 0) := (others => '0');
    signal w223 : unsigned(10 downto 0);
    signal w224 : unsigned(10 downto 0);
    signal w225 : unsigned(11 downto 0);
    signal n_dyb : unsigned(11 downto 0) := (others => '0');
    signal w226 : unsigned(9 downto 0);
    signal w227 : unsigned(11 downto 0);
    signal n_ex : unsigned(1 downto 0) := (others => '0');
    signal n_gk : unsigned(11 downto 0) := (others => '0');
    signal w228 : unsigned(18 downto 0);
    signal w229 : unsigned(18 downto 0);
    signal w230 : unsigned(11 downto 0);
    signal n_nx : unsigned(9 downto 0) := (others => '0');
    signal w231 : unsigned(0 downto 0);
    signal w232 : unsigned(0 downto 0);
    signal w233 : unsigned(9 downto 0);
    signal w234 : unsigned(0 downto 0);
    signal w235 : unsigned(10 downto 0);
    signal w236 : unsigned(9 downto 0);
    signal w237 : unsigned(0 downto 0);
    signal w238 : unsigned(9 downto 0);
    signal w239 : unsigned(9 downto 0);
    signal w240 : unsigned(9 downto 0);
    signal w241 : unsigned(9 downto 0);
    signal n_ny : unsigned(9 downto 0) := (others => '0');
    signal w242 : unsigned(0 downto 0);
    signal w243 : unsigned(0 downto 0);
    signal w244 : unsigned(0 downto 0);
    signal w245 : unsigned(10 downto 0);
    signal w246 : unsigned(8 downto 0);
    signal w247 : unsigned(9 downto 0);
    signal w248 : unsigned(0 downto 0);
    signal w249 : unsigned(9 downto 0);
    signal w250 : unsigned(0 downto 0);
    signal w251 : unsigned(9 downto 0);
    signal w252 : unsigned(9 downto 0);
    signal w253 : unsigned(9 downto 0);
    signal w254 : unsigned(9 downto 0);
    signal n_px_0 : unsigned(15 downto 0) := (others => '0');
    signal w255 : unsigned(3 downto 0);
    signal w256 : unsigned(15 downto 0);
    signal n_px_1 : unsigned(15 downto 0) := (others => '0');
    signal w257 : unsigned(3 downto 0);
    signal w258 : unsigned(15 downto 0);
    signal n_px_2 : unsigned(12 downto 0) := (others => '0');
    signal w259 : unsigned(1 downto 0);
    signal w260 : unsigned(12 downto 0);
    signal n_px_2_d1 : unsigned(12 downto 0) := (others => '0');
    signal n_py_0 : unsigned(15 downto 0) := (others => '0');
    signal w261 : unsigned(3 downto 0);
    signal w262 : unsigned(15 downto 0);
    signal n_py_1 : unsigned(15 downto 0) := (others => '0');
    signal w263 : unsigned(3 downto 0);
    signal w264 : unsigned(15 downto 0);
    signal n_py_2 : unsigned(12 downto 0) := (others => '0');
    signal w265 : unsigned(1 downto 0);
    signal w266 : unsigned(12 downto 0);
    signal n_py_2_d1 : unsigned(12 downto 0) := (others => '0');
    signal n_px_s78 : unsigned(19 downto 0) := (others => '0');
    signal w267 : unsigned(19 downto 0);
    signal w268 : unsigned(19 downto 0);
    signal n_py_s85 : unsigned(19 downto 0) := (others => '0');
    signal w269 : unsigned(19 downto 0);
    signal w270 : unsigned(19 downto 0);
    signal n_px : unsigned(12 downto 0) := (others => '0');
    signal w271 : unsigned(20 downto 0);
    signal w272 : unsigned(21 downto 0);
    signal w273 : unsigned(12 downto 0);
    signal n_py : unsigned(12 downto 0) := (others => '0');
    signal w274 : unsigned(20 downto 0);
    signal w275 : unsigned(21 downto 0);
    signal w276 : unsigned(12 downto 0);
    signal n_sxx : unsigned(12 downto 0) := (others => '0');
    signal w277 : unsigned(10 downto 0);
    signal n_sxx_a, n_sxx_p : unsigned(10 downto 0) := (others => '0');      -- the sum so far, the block before
    signal n_sxx_g : unsigned(11 downto 0) := (others => '0');            -- how much more the block had than the one before it
    signal n_sxx_n : unsigned(1 downto 0) := (others => '0');
    signal n_syx : unsigned(12 downto 0) := (others => '0');
    signal w278 : unsigned(10 downto 0);
    signal n_syx_a, n_syx_p : unsigned(10 downto 0) := (others => '0');      -- the sum so far, the block before
    signal n_syx_g : unsigned(11 downto 0) := (others => '0');            -- how much more the block had than the one before it
    signal n_syx_n : unsigned(1 downto 0) := (others => '0');
    signal n_su : unsigned(11 downto 0) := (others => '0');
    signal w279 : unsigned(11 downto 0);
    signal w280 : unsigned(8 downto 0);
    signal w281 : unsigned(11 downto 0);
    signal w282 : unsigned(12 downto 0);
    signal w283 : unsigned(13 downto 0);
    signal w284 : unsigned(11 downto 0);
    signal n_sv : unsigned(12 downto 0) := (others => '0');
    signal w285 : unsigned(8 downto 0);
    signal w286 : unsigned(13 downto 0);
    signal w287 : unsigned(12 downto 0);
    signal n_up : unsigned(24 downto 0) := (others => '0');
    signal n_up_i : unsigned(13 downto 0) := (others => '0');
    signal n_m0 : unsigned(10 downto 0) := (others => '0');
    signal w288 : unsigned(0 downto 0);
    signal w289 : unsigned(12 downto 0);
    signal w290 : unsigned(11 downto 0);
    signal w291 : unsigned(9 downto 0);
    signal w292 : unsigned(0 downto 0);
    signal w293 : unsigned(12 downto 0);
    signal w294 : unsigned(11 downto 0);
    signal w295 : unsigned(9 downto 0);
    signal w296 : unsigned(10 downto 0);
    signal n_lt : unsigned(11 downto 0) := (others => '0');
    signal w297 : unsigned(10 downto 0);
    signal w298 : unsigned(10 downto 0);
    signal w299 : unsigned(11 downto 0);
    signal n_xo : unsigned(1 downto 0) := (others => '0');
    signal n_fu_0 : unsigned(15 downto 0) := (others => '0');
    signal w300 : unsigned(15 downto 0);
    signal n_fv_0 : unsigned(15 downto 0) := (others => '0');
    signal w301 : unsigned(15 downto 0);
    signal n_u : unsigned(13 downto 0) := (others => '0');
    signal w302 : unsigned(12 downto 0);
    signal w303 : unsigned(13 downto 0);
    signal n_v : unsigned(13 downto 0) := (others => '0');
    signal w304 : unsigned(13 downto 0);
    signal n_xox : unsigned(1 downto 0) := (others => '0');
    signal n_m1 : unsigned(3 downto 0) := (others => '0');
    signal w305 : unsigned(0 downto 0);
    signal w306 : unsigned(6 downto 0);
    signal w307 : unsigned(0 downto 0);
    signal w308 : unsigned(3 downto 0);
    signal n_m1_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_m1_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_m1_d3 : unsigned(3 downto 0) := (others => '0');
    signal n_m1_d4 : unsigned(3 downto 0) := (others => '0');
    signal n_m1_d5 : unsigned(3 downto 0) := (others => '0');
    signal n_m1_d6 : unsigned(3 downto 0) := (others => '0');
    signal n_m1_d7 : unsigned(3 downto 0) := (others => '0');
    signal n_m1_d8 : unsigned(3 downto 0) := (others => '0');
    signal n_m1_d9 : unsigned(3 downto 0) := (others => '0');
    signal n_m1_d10 : unsigned(3 downto 0) := (others => '0');
    signal n_m1_d11 : unsigned(3 downto 0) := (others => '0');
    signal n_lm_0 : unsigned(13 downto 0) := (others => '0');
    signal w309 : unsigned(9 downto 0);
    signal w310 : unsigned(3 downto 0);
    signal w311 : unsigned(13 downto 0);
    signal n_lm_1 : unsigned(11 downto 0) := (others => '0');
    signal w312 : unsigned(1 downto 0);
    signal w313 : unsigned(11 downto 0);
    signal n_uc : unsigned(13 downto 0) := (others => '0');
    signal w314 : unsigned(12 downto 0);
    signal w315 : unsigned(11 downto 0);
    signal w316 : unsigned(0 downto 0);
    signal w317 : unsigned(11 downto 0);
    signal w318 : unsigned(14 downto 0);
    signal w319 : unsigned(13 downto 0);
    signal n_vc : unsigned(13 downto 0) := (others => '0');
    signal w320 : unsigned(12 downto 0);
    signal w321 : unsigned(11 downto 0);
    signal w322 : unsigned(11 downto 0);
    signal w323 : unsigned(14 downto 0);
    signal w324 : unsigned(13 downto 0);
    signal n_xoxx : unsigned(1 downto 0) := (others => '0');
    signal n_c_u : unsigned(13 downto 0) := (others => '0');
    signal w325 : unsigned(1 downto 0);
    signal w326 : unsigned(0 downto 0);
    signal w327 : unsigned(3 downto 0);
    signal w328 : unsigned(2 downto 0);
    signal w329 : unsigned(14 downto 0);
    signal w330 : unsigned(13 downto 0);
    signal n_c_v : unsigned(13 downto 0) := (others => '0');
    signal w331 : unsigned(1 downto 0);
    signal w332 : unsigned(0 downto 0);
    signal w333 : unsigned(3 downto 0);
    signal w334 : unsigned(2 downto 0);
    signal w335 : unsigned(14 downto 0);
    signal w336 : unsigned(13 downto 0);
    signal n_lm : unsigned(10 downto 0) := (others => '0');
    signal w337 : unsigned(15 downto 0);
    signal w338 : unsigned(15 downto 0);
    signal w339 : unsigned(10 downto 0);
    signal n_c_cu : unsigned(12 downto 0) := (others => '0');
    signal w340 : unsigned(12 downto 0);
    signal w341 : unsigned(11 downto 0);
    signal w342 : unsigned(1 downto 0);
    signal w343 : unsigned(0 downto 0);
    signal w344 : unsigned(4 downto 0);
    signal w345 : unsigned(3 downto 0);
    signal w346 : unsigned(13 downto 0);
    signal w347 : unsigned(12 downto 0);
    signal n_c_cv : unsigned(11 downto 0) := (others => '0');
    signal w348 : unsigned(12 downto 0);
    signal w349 : unsigned(10 downto 0);
    signal w350 : unsigned(2 downto 0);
    signal w351 : unsigned(0 downto 0);
    signal w352 : unsigned(4 downto 0);
    signal w353 : unsigned(4 downto 0);
    signal w354 : unsigned(12 downto 0);
    signal w355 : unsigned(11 downto 0);
    signal n_c_ve : unsigned(5 downto 0) := (others => '0');
    signal w356 : unsigned(11 downto 0);
    signal w357 : unsigned(5 downto 0);
    signal w358 : unsigned(5 downto 0);
    signal w359 : unsigned(0 downto 0);
    signal w360 : unsigned(0 downto 0);
    signal w361 : unsigned(6 downto 0);
    signal w362 : unsigned(5 downto 0);
    signal w363 : unsigned(5 downto 0);
    signal n_c_vo : unsigned(5 downto 0) := (others => '0');
    signal w364 : unsigned(5 downto 0);
    signal w365 : unsigned(5 downto 0);
    signal n_c_vf : unsigned(4 downto 0) := (others => '0');
    signal w366 : unsigned(0 downto 0);
    signal w367 : unsigned(6 downto 0);
    signal w368 : unsigned(6 downto 0);
    signal w369 : unsigned(0 downto 0);
    signal w370 : unsigned(3 downto 0);
    signal w371 : unsigned(3 downto 0);
    signal w372 : unsigned(0 downto 0);
    signal w373 : unsigned(3 downto 0);
    signal w374 : unsigned(0 downto 0);
    signal w375 : unsigned(4 downto 0);
    signal n_c_vf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_ue : unsigned(5 downto 0) := (others => '0');
    signal w376 : unsigned(11 downto 0);
    signal w377 : unsigned(5 downto 0);
    signal w378 : unsigned(5 downto 0);
    signal w379 : unsigned(0 downto 0);
    signal w380 : unsigned(0 downto 0);
    signal w381 : unsigned(6 downto 0);
    signal w382 : unsigned(5 downto 0);
    signal w383 : unsigned(5 downto 0);
    signal n_c_uo : unsigned(5 downto 0) := (others => '0');
    signal w384 : unsigned(5 downto 0);
    signal w385 : unsigned(5 downto 0);
    signal n_c_uf : unsigned(4 downto 0) := (others => '0');
    signal w386 : unsigned(0 downto 0);
    signal w387 : unsigned(6 downto 0);
    signal w388 : unsigned(6 downto 0);
    signal w389 : unsigned(0 downto 0);
    signal w390 : unsigned(3 downto 0);
    signal w391 : unsigned(3 downto 0);
    signal w392 : unsigned(0 downto 0);
    signal w393 : unsigned(3 downto 0);
    signal w394 : unsigned(0 downto 0);
    signal w395 : unsigned(4 downto 0);
    signal n_c_uf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_lg : unsigned(6 downto 0) := (others => '0');
    signal w396 : unsigned(6 downto 0);
    signal w397 : unsigned(11 downto 0);
    signal w398 : unsigned(0 downto 0);
    signal w399 : unsigned(3 downto 0);
    signal w400 : unsigned(0 downto 0);
    signal w401 : unsigned(6 downto 0);
    signal n_lg_d1 : unsigned(6 downto 0) := (others => '0');
    signal n_lg_d2 : unsigned(6 downto 0) := (others => '0');
    signal n_lg_d3 : unsigned(6 downto 0) := (others => '0');
    signal n_lg_d4 : unsigned(6 downto 0) := (others => '0');
    signal n_lg_d5 : unsigned(6 downto 0) := (others => '0');
    signal n_lg_d6 : unsigned(6 downto 0) := (others => '0');
    signal n_lg_d7 : unsigned(6 downto 0) := (others => '0');
    signal n_lg_d8 : unsigned(6 downto 0) := (others => '0');
    signal n_lg_d9 : unsigned(6 downto 0) := (others => '0');
    signal n_lg_d10 : unsigned(6 downto 0) := (others => '0');
    signal n_lg_d11 : unsigned(6 downto 0) := (others => '0');
    signal n_lg_d12 : unsigned(6 downto 0) := (others => '0');
    signal n_lg_d13 : unsigned(6 downto 0) := (others => '0');
    signal n_c_qe : unsigned(3 downto 0) := (others => '0');
    signal w402 : unsigned(9 downto 0);
    signal w403 : unsigned(3 downto 0);
    signal w404 : unsigned(3 downto 0);
    signal w405 : unsigned(0 downto 0);
    signal w406 : unsigned(0 downto 0);
    signal w407 : unsigned(4 downto 0);
    signal w408 : unsigned(3 downto 0);
    signal w409 : unsigned(3 downto 0);
    signal n_c_qo : unsigned(3 downto 0) := (others => '0');
    signal w410 : unsigned(3 downto 0);
    signal w411 : unsigned(3 downto 0);
    signal n_c_qf : unsigned(4 downto 0) := (others => '0');
    signal w412 : unsigned(0 downto 0);
    signal w413 : unsigned(4 downto 0);
    signal w414 : unsigned(4 downto 0);
    signal w415 : unsigned(0 downto 0);
    signal w416 : unsigned(3 downto 0);
    signal w417 : unsigned(3 downto 0);
    signal w418 : unsigned(0 downto 0);
    signal w419 : unsigned(3 downto 0);
    signal w420 : unsigned(0 downto 0);
    signal w421 : unsigned(4 downto 0);
    signal n_c_qf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pe : unsigned(4 downto 0) := (others => '0');
    signal w422 : unsigned(10 downto 0);
    signal w423 : unsigned(4 downto 0);
    signal w424 : unsigned(4 downto 0);
    signal w425 : unsigned(0 downto 0);
    signal w426 : unsigned(0 downto 0);
    signal w427 : unsigned(5 downto 0);
    signal w428 : unsigned(4 downto 0);
    signal w429 : unsigned(4 downto 0);
    signal n_c_po : unsigned(4 downto 0) := (others => '0');
    signal w430 : unsigned(4 downto 0);
    signal w431 : unsigned(4 downto 0);
    signal n_c_pf : unsigned(4 downto 0) := (others => '0');
    signal w432 : unsigned(0 downto 0);
    signal w433 : unsigned(5 downto 0);
    signal w434 : unsigned(5 downto 0);
    signal w435 : unsigned(0 downto 0);
    signal w436 : unsigned(3 downto 0);
    signal w437 : unsigned(3 downto 0);
    signal w438 : unsigned(0 downto 0);
    signal w439 : unsigned(3 downto 0);
    signal w440 : unsigned(0 downto 0);
    signal w441 : unsigned(4 downto 0);
    signal n_c_pf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_st00 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st01 : unsigned(3 downto 0) := (others => '0');
    signal n_st10 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st11 : unsigned(3 downto 0) := (others => '0');
    signal n_xoxxx : unsigned(1 downto 0) := (others => '0');
    signal n_l_yd0 : unsigned(4 downto 0) := (others => '0');
    signal w442 : unsigned(4 downto 0);
    signal n_l_yd1 : unsigned(4 downto 0) := (others => '0');
    signal w443 : unsigned(4 downto 0);
    signal n_sc00 : unsigned(3 downto 0) := (others => '0');
    signal w444 : unsigned(0 downto 0);
    signal n_sc00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc01 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc11 : unsigned(3 downto 0) := (others => '0');
    signal n_l_ym0 : unsigned(8 downto 0) := (others => '0');
    signal w445 : unsigned(9 downto 0);
    signal w446 : unsigned(8 downto 0);
    signal n_l_ym1 : unsigned(8 downto 0) := (others => '0');
    signal w447 : unsigned(9 downto 0);
    signal w448 : unsigned(8 downto 0);
    signal n_l_cd0 : unsigned(4 downto 0) := (others => '0');
    signal w449 : unsigned(4 downto 0);
    signal n_l_cd1 : unsigned(4 downto 0) := (others => '0');
    signal w450 : unsigned(4 downto 0);
    signal n_l_yh0 : unsigned(7 downto 0) := (others => '0');
    signal w451 : unsigned(7 downto 0);
    signal w452 : unsigned(9 downto 0);
    signal w453 : unsigned(7 downto 0);
    signal n_l_yh0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh1 : unsigned(7 downto 0) := (others => '0');
    signal w454 : unsigned(7 downto 0);
    signal w455 : unsigned(9 downto 0);
    signal w456 : unsigned(7 downto 0);
    signal n_l_cm0 : unsigned(8 downto 0) := (others => '0');
    signal w457 : unsigned(9 downto 0);
    signal w458 : unsigned(8 downto 0);
    signal n_l_cm1 : unsigned(8 downto 0) := (others => '0');
    signal w459 : unsigned(9 downto 0);
    signal w460 : unsigned(8 downto 0);
    signal n_l_ye : unsigned(8 downto 0) := (others => '0');
    signal w461 : unsigned(8 downto 0);
    signal n_l_ch0 : unsigned(7 downto 0) := (others => '0');
    signal w462 : unsigned(7 downto 0);
    signal w463 : unsigned(9 downto 0);
    signal w464 : unsigned(7 downto 0);
    signal n_l_ch0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch1 : unsigned(7 downto 0) := (others => '0');
    signal w465 : unsigned(7 downto 0);
    signal w466 : unsigned(9 downto 0);
    signal w467 : unsigned(7 downto 0);
    signal n_en : unsigned(3 downto 0) := (others => '0');
    signal n_l_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w468 : unsigned(2 downto 0);
    signal w469 : unsigned(11 downto 0);
    signal n_l_yg_1 : unsigned(10 downto 0) := (others => '0');
    signal w470 : unsigned(1 downto 0);
    signal w471 : unsigned(10 downto 0);
    signal n_l_ce : unsigned(8 downto 0) := (others => '0');
    signal w472 : unsigned(8 downto 0);
    signal n_rm_0 : unsigned(7 downto 0) := (others => '0');
    signal w473 : unsigned(7 downto 0);
    signal n_l_yg : unsigned(8 downto 0) := (others => '0');
    signal w474 : unsigned(13 downto 0);
    signal w475 : unsigned(13 downto 0);
    signal w476 : unsigned(8 downto 0);
    signal n_l_cg_0 : unsigned(11 downto 0) := (others => '0');
    signal w477 : unsigned(2 downto 0);
    signal w478 : unsigned(11 downto 0);
    signal n_l_cg_1 : unsigned(10 downto 0) := (others => '0');
    signal w479 : unsigned(1 downto 0);
    signal w480 : unsigned(10 downto 0);
    signal n_ri : unsigned(8 downto 0) := (others => '0');
    signal w481 : unsigned(4 downto 0);
    signal n_ri_a, n_ri_p : unsigned(6 downto 0) := (others => '0');      -- the sum so far, the block before
    signal n_ri_g : unsigned(7 downto 0) := (others => '0');            -- how much more the block had than the one before it
    signal n_ri_n : unsigned(1 downto 0) := (others => '0');
    signal n_l_y : unsigned(7 downto 0) := (others => '0');
    signal w482 : unsigned(9 downto 0);
    signal w483 : unsigned(7 downto 0);
    signal n_l_y_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_cg : unsigned(8 downto 0) := (others => '0');
    signal w484 : unsigned(13 downto 0);
    signal w485 : unsigned(13 downto 0);
    signal w486 : unsigned(8 downto 0);
    signal n_rc : unsigned(4 downto 0) := (others => '0');
    signal w487 : unsigned(0 downto 0);
    signal w488 : unsigned(5 downto 0);
    signal w489 : unsigned(0 downto 0);
    signal w490 : unsigned(0 downto 0);
    signal w491 : unsigned(4 downto 0);
    signal n_rc_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_rc_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_l_c : unsigned(7 downto 0) := (others => '0');
    signal w492 : unsigned(9 downto 0);
    signal w493 : unsigned(7 downto 0);
    signal n_m2 : unsigned(5 downto 0) := (others => '0');
    signal w494 : unsigned(4 downto 0);
    signal w495 : unsigned(0 downto 0);
    signal w496 : unsigned(4 downto 0);
    signal w497 : unsigned(5 downto 0);
    signal n_lv : unsigned(15 downto 0) := (others => '0');
    type t_lr is array (0 to 255) of std_logic_vector(15 downto 0);
    signal r_lr : t_lr := (others => (others => '0'));
    signal q_lr : std_logic_vector(15 downto 0) := (others => '0');
    attribute no_rw_check of r_lr : signal is true;
    signal s_lw : unsigned(7 downto 0) := (others => '0');
    signal s_lr : unsigned(6 downto 0) := (others => '0');
    signal s_lo : unsigned(0 downto 0) := "0";
    signal n_lv_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_lv_d2 : unsigned(15 downto 0) := (others => '0');
    signal n_m : unsigned(3 downto 0) := (others => '0');
    signal w498 : unsigned(0 downto 0);
    signal w499 : unsigned(1 downto 0);
    signal w500 : unsigned(0 downto 0);
    signal w501 : unsigned(3 downto 0);
    signal n_my : unsigned(8 downto 0) := (others => '0');
    signal w502 : unsigned(7 downto 0);
    signal w503 : unsigned(8 downto 0);
    signal n_mc : unsigned(8 downto 0) := (others => '0');
    signal w504 : unsigned(7 downto 0);
    signal w505 : unsigned(0 downto 0);
    signal w506 : unsigned(6 downto 0);
    signal w507 : unsigned(7 downto 0);
    signal w508 : unsigned(8 downto 0);
    signal n_mm_0 : unsigned(12 downto 0) := (others => '0');
    signal w509 : unsigned(12 downto 0);
    signal n_mn_0 : unsigned(12 downto 0) := (others => '0');
    signal w510 : unsigned(12 downto 0);
    signal n_y1 : unsigned(7 downto 0) := (others => '0');
    signal w511 : unsigned(7 downto 0);
    signal w512 : unsigned(8 downto 0);
    signal w513 : unsigned(9 downto 0);
    signal w514 : unsigned(7 downto 0);
    signal n_k1 : unsigned(7 downto 0) := (others => '0');
    signal w515 : unsigned(7 downto 0);
    signal w516 : unsigned(0 downto 0);
    signal w517 : unsigned(6 downto 0);
    signal w518 : unsigned(7 downto 0);
    signal w519 : unsigned(8 downto 0);
    signal w520 : unsigned(9 downto 0);
    signal w521 : unsigned(7 downto 0);
    signal n_rg0_0 : unsigned(11 downto 0) := (others => '0');
    signal w522 : unsigned(3 downto 0);
    signal w523 : unsigned(11 downto 0);
    signal n_rg0_1 : unsigned(7 downto 0) := (others => '0');
    signal w524 : unsigned(0 downto 0);
    signal w525 : unsigned(7 downto 0);
    signal n_xoxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_rg0 : unsigned(7 downto 0) := (others => '0');
    signal w526 : unsigned(11 downto 0);
    signal w527 : unsigned(12 downto 0);
    signal w528 : unsigned(7 downto 0);
    signal n_rg0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_y_0 : unsigned(11 downto 0) := (others => '0');
    signal w529 : unsigned(3 downto 0);
    signal w530 : unsigned(11 downto 0);
    signal n_sh_y_1 : unsigned(10 downto 0) := (others => '0');
    signal w531 : unsigned(2 downto 0);
    signal w532 : unsigned(10 downto 0);
    signal n_sh_c_0 : unsigned(11 downto 0) := (others => '0');
    signal w533 : unsigned(5 downto 0);
    signal w534 : unsigned(3 downto 0);
    signal w535 : unsigned(11 downto 0);
    signal n_sh_c_1 : unsigned(9 downto 0) := (others => '0');
    signal w536 : unsigned(1 downto 0);
    signal w537 : unsigned(9 downto 0);
    signal n_hu : unsigned(5 downto 0) := (others => '0');
    signal w538 : unsigned(0 downto 0);
    signal w539 : unsigned(5 downto 0);
    signal n_sh_y : unsigned(8 downto 0) := (others => '0');
    signal w540 : unsigned(14 downto 0);
    signal w541 : unsigned(14 downto 0);
    signal w542 : unsigned(8 downto 0);
    signal n_sh_c : unsigned(8 downto 0) := (others => '0');
    signal w543 : unsigned(13 downto 0);
    signal w544 : unsigned(13 downto 0);
    signal w545 : unsigned(8 downto 0);
    signal n_rh_0 : unsigned(9 downto 0) := (others => '0');
    signal w546 : unsigned(4 downto 0);
    signal w547 : unsigned(3 downto 0);
    signal w548 : unsigned(9 downto 0);
    signal n_rh_1 : unsigned(5 downto 0) := (others => '0');
    signal w549 : unsigned(0 downto 0);
    signal w550 : unsigned(5 downto 0);
    signal n_sh_ys : unsigned(7 downto 0) := (others => '0');
    signal w551 : unsigned(0 downto 0);
    signal w552 : unsigned(9 downto 0);
    signal w553 : unsigned(1 downto 0);
    signal w554 : unsigned(0 downto 0);
    signal w555 : unsigned(7 downto 0);
    signal n_sh_ys_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_cs : unsigned(7 downto 0) := (others => '0');
    signal w556 : unsigned(0 downto 0);
    signal w557 : unsigned(7 downto 0);
    signal n_rh : unsigned(8 downto 0) := (others => '0');
    signal w558 : unsigned(9 downto 0);
    signal w559 : unsigned(10 downto 0);
    signal w560 : unsigned(8 downto 0);
    signal n_k2 : unsigned(7 downto 0) := (others => '0');
    signal w561 : unsigned(9 downto 0);
    signal w562 : unsigned(0 downto 0);
    signal w563 : unsigned(7 downto 0);
    signal n_k2_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_k2_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_k2_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_k2_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_z_a : unsigned(8 downto 0) := (others => '0');
    signal w564 : unsigned(8 downto 0);
    signal n_z_ca : unsigned(8 downto 0) := (others => '0');
    signal w565 : unsigned(8 downto 0);
    signal n_z_s : unsigned(9 downto 0) := (others => '0');
    signal w566 : unsigned(8 downto 0);
    signal w567 : unsigned(9 downto 0);
    signal n_z_c : unsigned(7 downto 0) := (others => '0');
    signal w568 : unsigned(8 downto 0);
    signal w569 : unsigned(9 downto 0);
    signal w570 : unsigned(6 downto 0);
    signal w571 : unsigned(7 downto 0);
    signal n_z_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_3 : unsigned(11 downto 0) := (others => '0');
    signal w572 : unsigned(10 downto 0);
    signal w573 : unsigned(11 downto 0);
    signal n_z_0 : unsigned(8 downto 0) := (others => '0');
    signal w574 : unsigned(8 downto 0);
    signal n_xoxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_oy : unsigned(9 downto 0) := (others => '0');
    signal w575 : unsigned(12 downto 0);
    signal w576 : unsigned(12 downto 0);
    signal w577 : unsigned(9 downto 0);
    signal w578 : unsigned(12 downto 0);
    signal w579 : unsigned(9 downto 0);
    signal w580 : unsigned(0 downto 0);
    signal w581 : unsigned(6 downto 0);
    signal w582 : unsigned(9 downto 0);
    signal n_ou : unsigned(9 downto 0) := (others => '0');
    signal w583 : unsigned(0 downto 0);
    signal w584 : unsigned(6 downto 0);
    signal w585 : unsigned(7 downto 0);
    signal w586 : unsigned(0 downto 0);
    signal w587 : unsigned(0 downto 0);
    signal w588 : unsigned(6 downto 0);
    signal w589 : unsigned(0 downto 0);
    signal w590 : unsigned(0 downto 0);
    signal w591 : unsigned(9 downto 0);
    signal w592 : unsigned(9 downto 0);
    signal w593 : unsigned(9 downto 0);
    signal n_ov : unsigned(9 downto 0) := (others => '0');
    signal w594 : unsigned(6 downto 0);
    signal w595 : unsigned(7 downto 0);
    signal w596 : unsigned(0 downto 0);
    signal w597 : unsigned(0 downto 0);
    signal w598 : unsigned(6 downto 0);
    signal w599 : unsigned(0 downto 0);
    signal w600 : unsigned(0 downto 0);
    signal w601 : unsigned(9 downto 0);
    signal w602 : unsigned(9 downto 0);
    signal w603 : unsigned(9 downto 0);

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
    o_ca <= c_ow and c_ir(4) and c_ir(0);
    o_cb <= c_ow and c_ir(3) and c_ir(2);
    o_cc <= c_ow and c_ir(4) and c_ir(1);
    o_cd <= c_ow and c_ir(5) and c_ir(0);
    o_ra <= c_ow and c_ir(4) and c_ir(2);
    o_rb <= c_ow and c_ir(5) and c_ir(1);
    o_rc <= c_ow and c_ir(6) and c_ir(0);
    o_rd <= c_ow and c_ir(4) and c_ir(3);
    o_ia <= c_ow and c_ir(5) and c_ir(2);
    o_ib <= c_ow and c_ir(6) and c_ir(1);
    o_ic <= c_ow and c_ir(7) and c_ir(0);
    o_id <= c_ow and c_ir(5) and c_ir(3);
    o_ka <= c_ow and c_ir(6) and c_ir(2);
    o_kb <= c_ow and c_ir(7) and c_ir(1);
    o_kc <= c_ow and c_ir(8) and c_ir(0);
    o_kd <= c_ow and c_ir(5) and c_ir(4);
    o_hot <= c_ow and c_ir(6) and c_ir(3);
    o_kf <= c_ow and c_ir(7) and c_ir(2);
    o_vy <= c_ow and c_ir(8) and c_ir(1);
    o_kl <= c_ow and c_ir(6) and c_ir(4);
    o_rg <= c_ow and c_ir(7) and c_ir(3);
    o_hb <= c_ow and c_ir(8) and c_ir(2);
    o_hr <= c_ow and c_ir(6) and c_ir(5);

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

    s_s8(0) <= registers_in(6)(1) when rising_edge(clk);
    s_s9(0) <= registers_in(6)(2) when rising_edge(clk);
    s_s10(0) <= registers_in(6)(3) when rising_edge(clk);
    s_sdv(0) <= s_sd;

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
    n_cxa <= r_ca_0(15 downto 8);
    n_cya <= r_ca_0(7 downto 0);
    w70 <= n_xa(11 downto 1);
    w71 <= n_cxa & "000";
    w72 <= f_sx(w70, 12) - f_sx(w71, 12);
    w73 <= n_cya & "00";
    w74 <= f_sx(p_sy, 12) - f_sx(w73, 12);
    w75 <= n_dxa(11 downto 11);
    w76 <= n_dxa xor (11 downto 0 => w75(0));
    w77 <= w76(10 downto 0);
    w78 <= n_dya(10 downto 0);
    w79 <= w78(10 downto 10);
    w80 <= w78 xor (10 downto 0 => w79(0));
    w81 <= w80(9 downto 0);
    w82 <= "1" when w77 < f_zx(w81, 11) else "0";
    w83 <= n_dxa(11 downto 11);
    w84 <= n_dxa xor (11 downto 0 => w83(0));
    w85 <= w84(10 downto 0);
    w86 <= w78(10 downto 10);
    w87 <= w78 xor (10 downto 0 => w86(0));
    w88 <= w87(9 downto 0);
    w89 <= "0";
    w90 <= s_s8 and n_cm;
    w91 <= f_zx(w89, 11) when w90(0) = '1' else n_ax;
    w92 <= "0";
    w93 <= not n_cm;
    w94 <= s_s8 and w93;
    w95 <= f_zx(w92, 10) when w94(0) = '1' else n_ay;
    w96 <= f_sqr(n_bx, 4, 7, 12);
    w97 <= f_sqr(n_bx, 8, 10, 6);
    w98 <= f_sqr(n_bx_d1, 0, 3, 16);
    w99 <= n_x2_2 & "00000000";
    w100 <= f_zx(n_x2_1, 14) + w99;
    w101 <= f_sqr(n_by_d1, 0, 3, 15);
    w102 <= f_sqr(n_by_d1, 4, 9, 12);
    w103 <= n_x2_h & "00000000";
    w104 <= f_zx(n_x2_0, 22) + w103;
    w105 <= n_y2_1 & "00000000";
    w106 <= f_zx(n_y2_0, 20) + w105;
    w107 <= f_zx(n_x2, 23) + f_zx(n_y2, 23);
    w108 <= n_q2(21 downto 0);
    w109 <= w108(5 downto 0);
    w110 <= "0000000000000000";
    w111 <= w109 & w110;
    w112 <= w108(21 downto 6);
    w113 <= "0";
    w114 <= "1" when w112 = f_zx(w113, 16) else "0";
    w115 <= w111 when w114(0) = '1' else w108;
    w116 <= w115(13 downto 0);
    w117 <= "00000000";
    w118 <= w116 & w117;
    w119 <= w115(21 downto 14);
    w120 <= "0";
    w121 <= "1" when w119 = f_zx(w120, 8) else "0";
    w122 <= w118 when w121(0) = '1' else w115;
    w123 <= w122(21 downto 4);
    w124 <= w114 & w121;
    w125 <= n_rt_x1(13 downto 0);
    w126 <= "0000";
    w127 <= w125 & w126;
    w128 <= n_rt_x1(17 downto 14);
    w129 <= "0";
    w130 <= "1" when w128 = f_zx(w129, 4) else "0";
    w131 <= w127 when w130(0) = '1' else n_rt_x1;
    w132 <= w131(17 downto 4);
    w133 <= w132(11 downto 0);
    w134 <= "00";
    w135 <= w133 & w134;
    w136 <= w132(13 downto 12);
    w137 <= "0";
    w138 <= "1" when w136 = f_zx(w137, 2) else "0";
    w139 <= w135 when w138(0) = '1' else w132;
    w140 <= w139(13 downto 2);
    w141 <= w130 & w138;
    w142 <= n_rt_x3(11 downto 4);
    w143 <= n_rt_r(5 downto 0);
    w144 <= n_rt_x3_d2(3 downto 0);
    w145 <= f_row(w143, '0', w144, '0', 10);
    w146 <= n_rt_x3_d2(11 downto 10);
    w147 <= "0";
    w148 <= "1" when w146 = f_zx(w147, 2) else "0";
    w149 <= not w148;
    w150 <= n_rt_r(15 downto 6);
    w151 <= n_rt_1 & n_rt_v;
    w152 <= n_rt_m(9 downto 6);
    w153 <= f_zx(w151, 12) + f_zx(w152, 12);
    w154 <= n_rt_y(10 downto 0);
    w155 <= "0";
    w156 <= w154 & w155;
    w157 <= w156(11 downto 8);
    w158 <= f_zx(w157, 12);
    w159 <= n_rt_k1_d5 & n_rt_k3_d4;
    w160 <= w159(3 downto 3);
    w161 <= w158 when w160(0) = '1' else w156;
    w162 <= w161(11 downto 4);
    w163 <= f_zx(w162, 12);
    w164 <= w159(2 downto 2);
    w165 <= w163 when w164(0) = '1' else w161;
    w166 <= n_rt_a(11 downto 2);
    w167 <= f_zx(w166, 12);
    w168 <= n_rt_k1_d6 & n_rt_k3_d5;
    w169 <= w168(1 downto 1);
    w170 <= w167 when w169(0) = '1' else n_rt_a;
    w171 <= w170(11 downto 1);
    w172 <= f_zx(w171, 12);
    w173 <= w168(0 downto 0);
    w174 <= w172 when w173(0) = '1' else w170;
    n_ra <= r_ra_1(11 downto 0);
    w175 <= f_zx(n_rt, 13) - f_zx(n_ra, 13);
    w176 <= w175 xor (12 downto 0 => s_s9(0));
    n_iw <= r_ia_0(9 downto 0);
    w177 <= n_iw(3 downto 0);
    w178 <= f_row(n_rd, '1', w177, '0', 17);
    w179 <= n_iw(7 downto 4);
    w180 <= f_row(n_rd, '1', w179, '0', 17);
    w181 <= n_iw(9 downto 8);
    w182 <= f_row(n_rd, '1', w181, '0', 15);
    w183 <= n_sm_1 & "0000";
    w184 <= f_sx(n_sm_0, 21) + w183;
    w185 <= n_sm_2_d1 & "00000000";
    w186 <= f_sx(n_sm_s56, 23) + w185;
    w187 <= w186(22 downto 7);
    w188 <= "0" when n_sm(15 downto 10) = 0 or n_sm(15 downto 10) = 63 else "1";
    w189 <= f_sx(n_sm, 11) when w188 = "0" else n_sm(15) & (9 downto 0 => not n_sm(15));
    w190 <= n_s(10 downto 10);
    w191 <= not w190;
    w192 <= n_s(9 downto 4);
    w193 <= s_s10 & w191 & w192;
    w194 <= n_wv(6 downto 0);
    w195 <= n_s_d2(3 downto 0);
    w196 <= f_row(w194, '1', w195, '0', 11);
    w197 <= "0";
    w198 <= n_s_d2(10 downto 10);
    w199 <= n_s_d2 xor (10 downto 0 => w198(0));
    w200 <= w199(9 downto 0);
    w201 <= w200 & "0";
    w202 <= n_s_d2(10 downto 10);
    w203 <= n_s_d2 xor (10 downto 0 => w202(0));
    w204 <= w203(9 downto 0);
    w205 <= w201 when s_s10(0) = '1' else f_zx(w204, 11);
    w206 <= w205(10 downto 2);
    w207 <= w206(8 downto 5);
    w208 <= "0" when w207 = 0 else "1";
    w209 <= (others => '0') when w197(0) = '1' else (others => '1') when w208(0) = '1' else f_zx(w206, 5);
    w210 <= n_wv_d1(15 downto 7);
    w211 <= n_wm_0(10 downto 3);
    w212 <= f_sx(w210, 10) + f_sx(w211, 10);
    n_kk <= r_ka_0(9 downto 0);
    with n_ra0 select w213 <= "1111" when "00000", "1111" when "00001", "1111" when "00010", "1110" when "00011", "1110" when "00100", "1101" when "00101", "1101" when "00110", "1100" when "00111", "1011" when "01000", "1010" when "01001", "1001" when "01010", "1000" when "01011", "1000" when "01100", "0111" when "01101", "0110" when "01110", "0101" when "01111", "0101" when "10000", "0100" when "10001", "0011" when "10010", "0011" when "10011", "0010" when "10100", "0010" when "10101", "0010" when "10110", "0001" when "10111", "0001" when "11000", "0001" when "11001", "0001" when "11010", "0001" when "11011", "0000" when "11100", "0000" when "11101", "0000" when "11110", "0000" when "11111", (others => '0') when others;
    w214 <= n_g(8 downto 0);
    w215 <= w214(3 downto 0);
    w216 <= f_row(n_kk, '0', w215, '0', 14);
    w217 <= w214(7 downto 4);
    w218 <= f_row(n_kk, '0', w217, '0', 14);
    w219 <= w214(8 downto 8);
    w220 <= f_row(n_kk, '0', w219, '1', 11);
    n_cxb <= r_ca_3(15 downto 8);
    n_cyb <= r_ca_3(7 downto 0);
    w221 <= n_gk_1 & "0000";
    w222 <= f_zx(n_gk_0, 18) + w221;
    w223 <= n_xb(11 downto 1);
    w224 <= n_cxb & "000";
    w225 <= f_sx(w223, 12) - f_sx(w224, 12);
    w226 <= n_cyb & "00";
    w227 <= f_sx(p_sy, 12) - f_sx(w226, 12);
    n_ex <= r_ra_2(13 downto 12);
    w228 <= n_gk_2_d1 & "00000000";
    w229 <= f_zx(n_gk_s66, 19) + w228;
    w230 <= w229(18 downto 7);
    w231 <= "0";
    w232 <= s_s8 and n_cm_d24;
    w233 <= n_dxb(11 downto 2);
    w234 <= n_ex(1 downto 1);
    w235 <= n_dxb(11 downto 1);
    w236 <= w235(9 downto 0);
    w237 <= n_ex(0 downto 0);
    w238 <= n_dxb(9 downto 0);
    w239 <= w236 when w237(0) = '1' else w238;
    w240 <= w233 when w234(0) = '1' else w239;
    w241 <= f_zx(w231, 10) when w232(0) = '1' else w240;
    w242 <= "0";
    w243 <= not n_cm_d24;
    w244 <= s_s8 and w243;
    w245 <= n_dyb(10 downto 0);
    w246 <= w245(10 downto 2);
    w247 <= f_sx(w246, 10);
    w248 <= n_ex(1 downto 1);
    w249 <= w245(10 downto 1);
    w250 <= n_ex(0 downto 0);
    w251 <= w245(9 downto 0);
    w252 <= w249 when w250(0) = '1' else w251;
    w253 <= w247 when w248(0) = '1' else w252;
    w254 <= f_zx(w242, 10) when w244(0) = '1' else w253;
    w255 <= n_nx(3 downto 0);
    w256 <= f_row(n_gk, '1', w255, '0', 16);
    w257 <= n_nx(7 downto 4);
    w258 <= f_row(n_gk, '1', w257, '0', 16);
    w259 <= n_nx(9 downto 8);
    w260 <= f_row(n_gk, '1', w259, '1', 13);
    w261 <= n_ny(3 downto 0);
    w262 <= f_row(n_gk, '1', w261, '0', 16);
    w263 <= n_ny(7 downto 4);
    w264 <= f_row(n_gk, '1', w263, '0', 16);
    w265 <= n_ny(9 downto 8);
    w266 <= f_row(n_gk, '1', w265, '1', 13);
    w267 <= n_px_1 & "0000";
    w268 <= f_sx(n_px_0, 20) + w267;
    w269 <= n_py_1 & "0000";
    w270 <= f_sx(n_py_0, 20) + w269;
    w271 <= n_px_2_d1 & "00000000";
    w272 <= f_sx(n_px_s78, 22) + f_sx(w271, 22);
    w273 <= f_sx(w272(21 downto 8), 13);
    w274 <= n_py_2_d1 & "00000000";
    w275 <= f_sx(n_py_s85, 22) + f_sx(w274, 22);
    w276 <= f_sx(w275(21 downto 8), 13);
    w277 <= n_px(10 downto 0);
    w278 <= n_py(10 downto 0);
    w279 <= n_sxx(12 downto 1);
    w280 <= n_sxx(12 downto 4);
    w281 <= w279 when s_sdv(0) = '1' else f_sx(w280, 12);
    w282 <= ("0" & n_sxx(11 downto 0)) + ("0" & w281(11 downto 0));
    w283 <= (0 downto 0 => n_sxx(12)) & w282;
    w284 <= w283(13 downto 2);
    w285 <= n_syx(12 downto 4);
    w286 <= f_sx(n_syx, 14) - f_sx(w285, 14);
    w287 <= w286(13 downto 1);
    w288 <= n_sxx(12 downto 12);
    w289 <= n_sxx xor (12 downto 0 => w288(0));
    w290 <= w289(11 downto 0);
    w291 <= w290(11 downto 2);
    w292 <= n_syx(12 downto 12);
    w293 <= n_syx xor (12 downto 0 => w292(0));
    w294 <= w293(11 downto 0);
    w295 <= w294(11 downto 2);
    w296 <= f_zx(w291, 11) + f_zx(w295, 11);
    w297 <= n_sxx(12 downto 2);
    w298 <= n_syx(12 downto 2);
    w299 <= f_sx(w297, 12) + f_sx(w298, 12);
    w300 <= f_row(n_su, '1', p_kf, '0', 16);
    w301 <= f_row(n_sv, '1', p_kf, '0', 16);
    w302 <= n_up(24 downto 12);
    w303 <= f_sx(w302, 14) - f_sx(n_su, 14);
    w304 <= f_sx(p_vy, 14) - f_sx(n_sv, 14);
    w305 <= "0";
    w306 <= n_m0(10 downto 4);
    w307 <= "0" when w306 = 0 else "1";
    w308 <= (others => '0') when w305(0) = '1' else (others => '1') when w307(0) = '1' else f_zx(n_m0, 4);
    w309 <= n_lt(11 downto 2);
    w310 <= p_kl(3 downto 0);
    w311 <= f_row(w309, '1', w310, '0', 14);
    w312 <= p_kl(5 downto 4);
    w313 <= f_row(w309, '1', w312, '1', 12);
    w314 <= n_u(12 downto 0);
    w315 <= n_fu_0(15 downto 4);
    w316 <= n_xo(0 downto 0);
    w317 <= w315 xor (11 downto 0 => w316(0));
    w318 <= (f_sx(w314, 14) & "1") + (f_sx(w317, 14) & w316);
    w319 <= w318(14 downto 1);
    w320 <= n_v(12 downto 0);
    w321 <= n_fv_0(15 downto 4);
    w322 <= w321 xor (11 downto 0 => w316(0));
    w323 <= (f_sx(w320, 14) & "1") + (f_sx(w322, 14) & w316);
    w324 <= w323(14 downto 1);
    w325 <= "11";
    w326 <= n_xox(0 downto 0);
    w327 <= "1100";
    w328 <= f_zx(w325, 3) when w326(0) = '1' else f_sx(w327, 3);
    w329 <= (f_sx(w314, 14) & "1") + (f_sx(w328, 14) & w326);
    w330 <= w329(14 downto 1);
    w331 <= "11";
    w332 <= w326 xor s_lp;
    w333 <= "1100";
    w334 <= f_zx(w331, 3) when w332(0) = '1' else f_sx(w333, 3);
    w335 <= (f_sx(w320, 14) & "1") + (f_sx(w334, 14) & w332);
    w336 <= w335(14 downto 1);
    w337 <= n_lm_1 & "0000";
    w338 <= f_sx(n_lm_0, 16) + w337;
    w339 <= f_sx(w338(15 downto 4), 11);
    w340 <= n_uc(12 downto 0);
    w341 <= w340(12 downto 1);
    w342 <= "11";
    w343 <= n_xoxx(1 downto 1);
    w344 <= "11000";
    w345 <= f_sx(w342, 4) when w343(0) = '1' else f_sx(w344, 4);
    w346 <= (f_sx(w341, 13) & "1") + (f_sx(w345, 13) & w343);
    w347 <= w346(13 downto 1);
    w348 <= n_vc(12 downto 0);
    w349 <= w348(12 downto 2);
    w350 <= "101";
    w351 <= w343 xor s_lp;
    w352 <= "10110";
    w353 <= f_sx(w350, 5) when w351(0) = '1' else w352;
    w354 <= (f_sx(w349, 12) & "1") + (f_sx(w353, 12) & w351);
    w355 <= w354(12 downto 1);
    w356 <= n_c_v(11 downto 0);
    w357 <= w356(10 downto 5);
    w358 <= not w357;
    w359 <= w356(11 downto 11);
    w360 <= w356(4 downto 4);
    w361 <= f_zx(w357, 7) + f_zx(w360, 7);
    w362 <= w361(5 downto 0);
    w363 <= w358 when w359(0) = '1' else w362;
    w364 <= not w362;
    w365 <= w364 when w359(0) = '1' else w357;
    w366 <= "0";
    w367 <= w356(10 downto 4);
    w368 <= "1111111";
    w369 <= "1" when w367 = w368 else "0";
    w370 <= w356(3 downto 0);
    w371 <= f_zx(w366, 4) when w369(0) = '1' else w370;
    w372 <= w360 xor w359;
    w373 <= w371 xor (3 downto 0 => w372(0));
    w374 <= "1";
    w375 <= w373 & w374;
    w376 <= n_c_u(11 downto 0);
    w377 <= w376(10 downto 5);
    w378 <= not w377;
    w379 <= w376(11 downto 11);
    w380 <= w376(4 downto 4);
    w381 <= f_zx(w377, 7) + f_zx(w380, 7);
    w382 <= w381(5 downto 0);
    w383 <= w378 when w379(0) = '1' else w382;
    w384 <= not w382;
    w385 <= w384 when w379(0) = '1' else w377;
    w386 <= "0";
    w387 <= w376(10 downto 4);
    w388 <= "1111111";
    w389 <= "1" when w387 = w388 else "0";
    w390 <= w376(3 downto 0);
    w391 <= f_zx(w386, 4) when w389(0) = '1' else w390;
    w392 <= w380 xor w379;
    w393 <= w391 xor (3 downto 0 => w392(0));
    w394 <= "1";
    w395 <= w393 & w394;
    w396 <= "1000000";
    w397 <= f_sx(n_lm, 12) + f_zx(w396, 12);
    w398 <= w397(11 downto 11);
    w399 <= w397(10 downto 7);
    w400 <= "0" when w399 = 0 else "1";
    w401 <= (others => '0') when w398(0) = '1' else (others => '1') when w400(0) = '1' else f_sx(w397, 7);
    w402 <= n_c_cv(9 downto 0);
    w403 <= w402(8 downto 5);
    w404 <= not w403;
    w405 <= w402(9 downto 9);
    w406 <= w402(4 downto 4);
    w407 <= f_zx(w403, 5) + f_zx(w406, 5);
    w408 <= w407(3 downto 0);
    w409 <= w404 when w405(0) = '1' else w408;
    w410 <= not w408;
    w411 <= w410 when w405(0) = '1' else w403;
    w412 <= "0";
    w413 <= w402(8 downto 4);
    w414 <= "11111";
    w415 <= "1" when w413 = w414 else "0";
    w416 <= w402(3 downto 0);
    w417 <= f_zx(w412, 4) when w415(0) = '1' else w416;
    w418 <= w406 xor w405;
    w419 <= w417 xor (3 downto 0 => w418(0));
    w420 <= "1";
    w421 <= w419 & w420;
    w422 <= n_c_cu(10 downto 0);
    w423 <= w422(9 downto 5);
    w424 <= not w423;
    w425 <= w422(10 downto 10);
    w426 <= w422(4 downto 4);
    w427 <= f_zx(w423, 6) + f_zx(w426, 6);
    w428 <= w427(4 downto 0);
    w429 <= w424 when w425(0) = '1' else w428;
    w430 <= not w428;
    w431 <= w430 when w425(0) = '1' else w423;
    w432 <= "0";
    w433 <= w422(9 downto 4);
    w434 <= "111111";
    w435 <= "1" when w433 = w434 else "0";
    w436 <= w422(3 downto 0);
    w437 <= f_zx(w432, 4) when w435(0) = '1' else w436;
    w438 <= w426 xor w425;
    w439 <= w437 xor (3 downto 0 => w438(0));
    w440 <= "1";
    w441 <= w439 & w440;
    a_sr0 <= n_c_ve;
    a_sc0 <= n_c_ue;
    a_sc1 <= n_c_uo;
    a_sr1 <= n_c_vo;
    w442 <= f_zx(n_st01, 5) - f_zx(n_st00, 5);
    w443 <= f_zx(n_st11, 5) - f_zx(n_st10, 5);
    a_cr0 <= n_c_qe;
    a_cc0 <= n_c_pe;
    w444 <= n_xoxxx(0 downto 0);
    a_cc1 <= n_c_po;
    a_cr1 <= n_c_qo;
    w445 <= f_row(n_l_yd0, '1', n_c_uf_d3, '0', 10);
    w446 <= w445(9 downto 1);
    w447 <= f_row(n_l_yd1, '1', n_c_uf_d3, '0', 10);
    w448 <= w447(9 downto 1);
    w449 <= f_sx(n_sc01, 5) - f_sx(n_sc00, 5);
    w450 <= f_sx(n_sc11, 5) - f_sx(n_sc10, 5);
    w451 <= n_st00_d2 & "0000";
    w452 <= f_zx(w451, 10) + f_sx(n_l_ym0, 10);
    w453 <= w452(7 downto 0);
    w454 <= n_st10_d2 & "0000";
    w455 <= f_zx(w454, 10) + f_sx(n_l_ym1, 10);
    w456 <= w455(7 downto 0);
    w457 <= f_row(n_l_cd0, '1', n_c_pf_d3, '0', 10);
    w458 <= w457(9 downto 1);
    w459 <= f_row(n_l_cd1, '1', n_c_pf_d3, '0', 10);
    w460 <= w459(9 downto 1);
    w461 <= f_zx(n_l_yh1, 9) - f_zx(n_l_yh0, 9);
    w462 <= n_sc00_d2 & "0000";
    w463 <= f_sx(w462, 10) + f_sx(n_l_cm0, 10);
    w464 <= w463(7 downto 0);
    w465 <= n_sc10_d2 & "0000";
    w466 <= f_sx(w465, 10) + f_sx(n_l_cm1, 10);
    w467 <= w466(7 downto 0);
    n_en <= r_ia_2(13 downto 10);
    w468 <= n_c_vf_d6(2 downto 0);
    w469 <= f_row(n_l_ye, '1', w468, '0', 12);
    w470 <= n_c_vf_d6(4 downto 3);
    w471 <= f_row(n_l_ye, '1', w470, '0', 11);
    w472 <= f_sx(n_l_ch1, 9) - f_sx(n_l_ch0, 9);
    w473 <= f_row(n_rl_d18, '0', n_en, '0', 8);
    w474 <= n_l_yg_1 & "000";
    w475 <= f_sx(n_l_yg_0, 14) + w474;
    w476 <= w475(13 downto 5);
    w477 <= n_c_qf_d6(2 downto 0);
    w478 <= f_row(n_l_ce, '1', w477, '0', 12);
    w479 <= n_c_qf_d6(4 downto 3);
    w480 <= f_row(n_l_ce, '1', w479, '0', 11);
    w481 <= n_rm_0(7 downto 3);
    w482 <= f_zx(n_l_yh0_d3, 10) + f_sx(n_l_yg, 10);
    w483 <= w482(7 downto 0);
    w484 <= n_l_cg_1 & "000";
    w485 <= f_sx(n_l_cg_0, 14) + w484;
    w486 <= w485(13 downto 5);
    w487 <= "0";
    w488 <= f_zx(n_ri(8 downto 2), 6);
    w489 <= w488(5 downto 5);
    w490 <= "0" when w489 = 0 else "1";
    w491 <= (others => '0') when w487(0) = '1' else (others => '1') when w490(0) = '1' else f_zx(w488, 5);
    w492 <= f_sx(n_l_ch0_d3, 10) + f_sx(n_l_cg, 10);
    w493 <= w492(7 downto 0);
    w494 <= f_zx(n_ri(8 downto 3), 5);
    w495 <= "0";
    w496 <= w494 when p_hot(0) = '1' else f_zx(w495, 5);
    w497 <= f_zx(n_m1_d11, 6) + f_zx(w496, 6);
    w498 <= "0";
    w499 <= n_m2(5 downto 4);
    w500 <= "0" when w499 = 0 else "1";
    w501 <= (others => '0') when w498(0) = '1' else (others => '1') when w500(0) = '1' else f_zx(n_m2, 4);
    w502 <= n_lv(15 downto 8);
    w503 <= f_zx(n_l_y_d1, 9) - f_zx(w502, 9);
    w504 <= n_lv(7 downto 0);
    w505 <= "0" when w504(7 downto 6) = 0 or w504(7 downto 6) = 3 else "1";
    w506 <= f_sx(w504, 7) when w505 = "0" else w504(7) & (5 downto 0 => not w504(7));
    w507 <= w506 & "0";
    w508 <= f_sx(n_l_c, 9) - f_sx(w507, 9);
    w509 <= f_row(n_my, '1', n_m, '0', 13);
    w510 <= f_row(n_mc, '1', n_m, '0', 13);
    w511 <= n_lv_d2(15 downto 8);
    w512 <= n_mm_0(12 downto 4);
    w513 <= f_zx(w511, 10) + f_sx(w512, 10);
    w514 <= w513(7 downto 0);
    w515 <= n_lv_d2(7 downto 0);
    w516 <= "0" when w515(7 downto 6) = 0 or w515(7 downto 6) = 3 else "1";
    w517 <= f_sx(w515, 7) when w516 = "0" else w515(7) & (5 downto 0 => not w515(7));
    w518 <= w517 & "0";
    w519 <= n_mn_0(12 downto 4);
    w520 <= f_sx(w518, 10) + f_sx(w519, 10);
    w521 <= w520(7 downto 0);
    w522 <= n_rc_d2(3 downto 0);
    w523 <= f_row(p_rg, '0', w522, '0', 12);
    w524 <= n_rc_d2(4 downto 4);
    w525 <= f_row(p_rg, '0', w524, '0', 8);
    w526 <= n_rg0_1 & "0000";
    w527 <= f_zx(n_rg0_0, 13) + f_zx(w526, 13);
    w528 <= w527(12 downto 5);
    w529 <= n_lg_d13(3 downto 0);
    w530 <= f_row(n_y1, '0', w529, '0', 12);
    w531 <= n_lg_d13(6 downto 4);
    w532 <= f_row(n_y1, '0', w531, '0', 11);
    w533 <= n_lg_d13(6 downto 1);
    w534 <= w533(3 downto 0);
    w535 <= f_row(n_k1, '1', w534, '0', 12);
    w536 <= w533(5 downto 4);
    w537 <= f_row(n_k1, '1', w536, '0', 10);
    w538 <= n_xoxxxx(0 downto 0);
    w539 <= p_hb when w538(0) = '1' else p_hr;
    w540 <= n_sh_y_1 & "0000";
    w541 <= f_zx(n_sh_y_0, 15) + w540;
    w542 <= w541(14 downto 6);
    w543 <= n_sh_c_1 & "0000";
    w544 <= f_sx(n_sh_c_0, 14) + w543;
    w545 <= w544(13 downto 5);
    w546 <= n_rg0(7 downto 3);
    w547 <= w546(3 downto 0);
    w548 <= f_row(n_hu, '1', w547, '0', 10);
    w549 <= w546(4 downto 4);
    w550 <= f_row(n_hu, '1', w549, '0', 6);
    w551 <= "0";
    w552 <= f_zx(n_sh_y, 10) + f_zx(n_rg0_d1, 10);
    w553 <= w552(9 downto 8);
    w554 <= "0" when w553 = 0 else "1";
    w555 <= (others => '0') when w551(0) = '1' else (others => '1') when w554(0) = '1' else f_zx(w552, 8);
    w556 <= "0" when n_sh_c(8 downto 7) = 0 or n_sh_c(8 downto 7) = 3 else "1";
    w557 <= f_sx(n_sh_c, 8) when w556 = "0" else n_sh_c(8) & (6 downto 0 => not n_sh_c(8));
    w558 <= n_rh_1 & "0000";
    w559 <= f_sx(n_rh_0, 11) + f_sx(w558, 11);
    w560 <= w559(10 downto 2);
    w561 <= f_sx(n_sh_cs, 10) + f_sx(n_rh, 10);
    w562 <= "0" when w561(9 downto 7) = 0 or w561(9 downto 7) = 7 else "1";
    w563 <= f_sx(w561, 8) when w562 = "0" else w561(9) & (6 downto 0 => not w561(9));
    w564 <= f_zx(n_sh_ys_d2, 9) + f_zx(n_sh_ys_d4, 9);
    w565 <= f_sx(n_k2, 9) + f_sx(n_k2_d4, 9);
    w566 <= n_sh_ys_d4 & "0";
    w567 <= f_zx(n_z_a, 10) + f_zx(w566, 10);
    w568 <= n_k2_d3 & "0";
    w569 <= f_sx(n_z_ca, 10) + f_sx(w568, 10);
    w570 <= w569(9 downto 3);
    w571 <= f_sx(w570, 8);
    w572 <= n_z_s & "0";
    w573 <= f_zx(w572, 12) + f_zx(n_z_s, 12);
    w574 <= n_z_s(9 downto 1);
    w575 <= n_z_3 & "0";
    w576 <= w575 + f_zx(n_z_0, 13);
    w577 <= "1000000000";
    w578 <= w576 + f_zx(w577, 13);
    w579 <= w578(12 downto 3);
    w580 <= (0 => p_av(71));
    w581 <= "1000000";
    w582 <= w579 when w580(0) = '1' else f_zx(w581, 10);
    w583 <= n_xoxxxxx(0 downto 0);
    w584 <= f_sx(n_z_c_d2, 7) when w583(0) = '1' else f_sx(n_z_c_d1, 7);
    w585 <= f_sx(w584, 8);
    w586 <= w585(7 downto 7);
    w587 <= not w586;
    w588 <= w585(6 downto 0);
    w589 <= "0";
    w590 <= "0";
    w591 <= w587 & w588 & w589 & w590;
    w592 <= "1000000000";
    w593 <= w591 when w580(0) = '1' else w592;
    w594 <= f_sx(n_z_c_d1, 7) when w583(0) = '1' else f_sx(n_z_c, 7);
    w595 <= f_sx(w594, 8);
    w596 <= w595(7 downto 7);
    w597 <= not w596;
    w598 <= w595(6 downto 0);
    w599 <= "0";
    w600 <= "0";
    w601 <= w597 & w598 & w599 & w600;
    w602 <= "1000000000";
    w603 <= w601 when w580(0) = '1' else w602;

    p_pipe : process(clk)
    begin
        if rising_edge(clk) then
            if o_sh = '1' then p_sh <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_sy = '1' then p_sy <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_cam = '1' then p_cam <= f_put(c_a, 5, 0); end if;
            if o_hot = '1' then p_hot <= f_put(c_a, 1, 0); end if;
            if o_kf = '1' then p_kf <= f_put(c_a, 4, 0); end if;
            if o_vy = '1' then p_vy <= f_put(c_a, 13, 0); end if;
            if o_kl = '1' then p_kl <= f_put(c_a, 6, 0); end if;
            if o_rg = '1' then p_rg <= f_put(c_a, 8, 0); end if;
            if o_hb = '1' then p_hb <= f_put(c_a, 6, 0); end if;
            if o_hr = '1' then p_hr <= f_put(c_a, 6, 0); end if;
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
            if s_sd = '1' then n_xa_i <= to_unsigned(4, 3); elsif s_md = '1' then n_xa_i <= to_unsigned(3, 3); else n_xa_i <= to_unsigned(2, 3); end if;
            if p_ax(6) = '1' or p_ax(14) = '1' then n_xa <= n_xa + n_xa_i; else n_xa <= to_unsigned(4096 - 1924, 12); end if;
            if o_ca = '1' then r_ca_0 <= f_put(c_a, 16, 0); elsif p_ax(6) = '1' or p_ax(58) = '1' then r_ca_0 <= r_ca_1; end if;
            if o_cb = '1' then r_ca_1 <= f_put(c_a, 16, 0); elsif p_ax(6) = '1' or p_ax(58) = '1' then r_ca_1 <= r_ca_2; end if;
            if o_cc = '1' then r_ca_2 <= f_put(c_a, 16, 0); elsif p_ax(6) = '1' or p_ax(58) = '1' then r_ca_2 <= r_ca_3; end if;
            if o_cd = '1' then r_ca_3 <= f_put(c_a, 16, 0); elsif p_ax(6) = '1' or p_ax(58) = '1' then r_ca_3 <= r_ca_0; end if;
            n_dxa <= w72;
            n_dya <= w74;
            n_cm <= w82;
            n_cm_d1 <= n_cm;
            n_cm_d2 <= n_cm_d1;
            n_cm_d3 <= n_cm_d2;
            n_cm_d4 <= n_cm_d3;
            n_cm_d5 <= n_cm_d4;
            n_cm_d6 <= n_cm_d5;
            n_cm_d7 <= n_cm_d6;
            n_cm_d8 <= n_cm_d7;
            n_cm_d9 <= n_cm_d8;
            n_cm_d10 <= n_cm_d9;
            n_cm_d11 <= n_cm_d10;
            n_cm_d12 <= n_cm_d11;
            n_cm_d13 <= n_cm_d12;
            n_cm_d14 <= n_cm_d13;
            n_cm_d15 <= n_cm_d14;
            n_cm_d16 <= n_cm_d15;
            n_cm_d17 <= n_cm_d16;
            n_cm_d18 <= n_cm_d17;
            n_cm_d19 <= n_cm_d18;
            n_cm_d20 <= n_cm_d19;
            n_cm_d21 <= n_cm_d20;
            n_cm_d22 <= n_cm_d21;
            n_cm_d23 <= n_cm_d22;
            n_cm_d24 <= n_cm_d23;
            n_ax <= w85;
            n_ay <= w88;
            n_bx <= w91;
            n_bx_d1 <= n_bx;
            n_by <= w95;
            n_by_d1 <= n_by;
            n_x2_1 <= w96;
            n_x2_2 <= w97;
            n_x2_0 <= w98;
            n_x2_h <= w100;
            n_y2_0 <= w101;
            n_y2_1 <= w102;
            n_x2 <= w104;
            n_y2 <= w106;
            n_q2 <= w107;
            n_rt_x1 <= w123;
            n_rt_k1 <= w124;
            n_rt_k1_d1 <= n_rt_k1;
            n_rt_k1_d2 <= n_rt_k1_d1;
            n_rt_k1_d3 <= n_rt_k1_d2;
            n_rt_k1_d4 <= n_rt_k1_d3;
            n_rt_k1_d5 <= n_rt_k1_d4;
            n_rt_k1_d6 <= n_rt_k1_d5;
            n_rt_x3 <= w140;
            n_rt_x3_d1 <= n_rt_x3;
            n_rt_x3_d2 <= n_rt_x3_d1;
            n_rt_k3 <= w141;
            n_rt_k3_d1 <= n_rt_k3;
            n_rt_k3_d2 <= n_rt_k3_d1;
            n_rt_k3_d3 <= n_rt_k3_d2;
            n_rt_k3_d4 <= n_rt_k3_d3;
            n_rt_k3_d5 <= n_rt_k3_d4;
            q_rt_r <= unsigned(C_rt_r(to_integer(w142)));
            n_rt_r <= q_rt_r;
            n_rt_m <= w145;
            n_rt_1 <= w149;
            n_rt_v <= w150;
            n_rt_y <= w153;
            n_rt_a <= w165;
            n_rt <= w174;
            if o_ra = '1' then r_ra_0 <= f_put(c_a, 14, 0); elsif p_ax(6) = '1' or p_ax(58) = '1' then r_ra_0 <= r_ra_1; end if;
            if o_rb = '1' then r_ra_1 <= f_put(c_a, 14, 0); elsif p_ax(6) = '1' or p_ax(58) = '1' then r_ra_1 <= r_ra_2; end if;
            if o_rc = '1' then r_ra_2 <= f_put(c_a, 14, 0); elsif p_ax(6) = '1' or p_ax(58) = '1' then r_ra_2 <= r_ra_3; end if;
            if o_rd = '1' then r_ra_3 <= f_put(c_a, 14, 0); elsif p_ax(6) = '1' or p_ax(58) = '1' then r_ra_3 <= r_ra_0; end if;
            n_rd <= w176;
            if o_ia = '1' then r_ia_0 <= f_put(c_a, 14, 0); elsif p_ax(6) = '1' or p_ax(58) = '1' then r_ia_0 <= r_ia_1; end if;
            if o_ib = '1' then r_ia_1 <= f_put(c_a, 14, 0); elsif p_ax(6) = '1' or p_ax(58) = '1' then r_ia_1 <= r_ia_2; end if;
            if o_ic = '1' then r_ia_2 <= f_put(c_a, 14, 0); elsif p_ax(6) = '1' or p_ax(58) = '1' then r_ia_2 <= r_ia_3; end if;
            if o_id = '1' then r_ia_3 <= f_put(c_a, 14, 0); elsif p_ax(6) = '1' or p_ax(58) = '1' then r_ia_3 <= r_ia_0; end if;
            n_sm_0 <= w178;
            n_sm_1 <= w180;
            n_sm_2 <= w182;
            n_sm_2_d1 <= n_sm_2;
            n_sm_s56 <= w184;
            n_sm <= w187;
            n_s <= w189;
            n_s_d1 <= n_s;
            n_s_d2 <= n_s_d1;
            q_wv <= unsigned(C_wv(to_integer(w193)));
            n_wv <= q_wv;
            n_wv_d1 <= n_wv;
            n_wm_0 <= w196;
            n_ra0 <= w209;
            n_g <= w212;
            if o_ka = '1' then r_ka_0 <= f_put(c_a, 10, 0); elsif p_ax(6) = '1' or p_ax(58) = '1' then r_ka_0 <= r_ka_1; end if;
            if o_kb = '1' then r_ka_1 <= f_put(c_a, 10, 0); elsif p_ax(6) = '1' or p_ax(58) = '1' then r_ka_1 <= r_ka_2; end if;
            if o_kc = '1' then r_ka_2 <= f_put(c_a, 10, 0); elsif p_ax(6) = '1' or p_ax(58) = '1' then r_ka_2 <= r_ka_3; end if;
            if o_kd = '1' then r_ka_3 <= f_put(c_a, 10, 0); elsif p_ax(6) = '1' or p_ax(58) = '1' then r_ka_3 <= r_ka_0; end if;
            n_rl <= w213;
            n_rl_d1 <= n_rl;
            n_rl_d2 <= n_rl_d1;
            n_rl_d3 <= n_rl_d2;
            n_rl_d4 <= n_rl_d3;
            n_rl_d5 <= n_rl_d4;
            n_rl_d6 <= n_rl_d5;
            n_rl_d7 <= n_rl_d6;
            n_rl_d8 <= n_rl_d7;
            n_rl_d9 <= n_rl_d8;
            n_rl_d10 <= n_rl_d9;
            n_rl_d11 <= n_rl_d10;
            n_rl_d12 <= n_rl_d11;
            n_rl_d13 <= n_rl_d12;
            n_rl_d14 <= n_rl_d13;
            n_rl_d15 <= n_rl_d14;
            n_rl_d16 <= n_rl_d15;
            n_rl_d17 <= n_rl_d16;
            n_rl_d18 <= n_rl_d17;
            n_gk_0 <= w216;
            n_gk_1 <= w218;
            n_gk_2 <= w220;
            n_gk_2_d1 <= n_gk_2;
            if s_sd = '1' then n_xb_i <= to_unsigned(4, 3); elsif s_md = '1' then n_xb_i <= to_unsigned(3, 3); else n_xb_i <= to_unsigned(2, 3); end if;
            if p_ax(31) = '1' or p_ax(39) = '1' then n_xb <= n_xb + n_xb_i; else n_xb <= to_unsigned(4096 - 1924, 12); end if;
            n_gk_s66 <= w222;
            n_dxb <= w225;
            n_dyb <= w227;
            n_gk <= w230;
            n_nx <= w241;
            n_ny <= w254;
            n_px_0 <= w256;
            n_px_1 <= w258;
            n_px_2 <= w260;
            n_px_2_d1 <= n_px_2;
            n_py_0 <= w262;
            n_py_1 <= w264;
            n_py_2 <= w266;
            n_py_2_d1 <= n_py_2;
            n_px_s78 <= w268;
            n_py_s85 <= w270;
            n_px <= w273;
            n_py <= w276;
            if p_ax(36) = '1' or p_ax(44) = '1' then
                n_sxx_n <= n_sxx_n + 1;
                n_sxx <= n_sxx + f_sx(n_sxx_g, 13);
                if n_sxx_n = 0 then
                    n_sxx_a <= f_sx(w277, 11);
                    n_sxx_g <= f_sx(n_sxx_a, 11 + 1) - f_sx(n_sxx_p, 11 + 1);
                    n_sxx_p <= n_sxx_a;
                else
                    n_sxx_a <= n_sxx_a + f_sx(w277, 11);
                end if;
            else
                n_sxx_n <= (others => '0');
                n_sxx <= (others => '0');
                n_sxx_g <= (others => '0');
                n_sxx_a <= (others => '0');
                n_sxx_p <= (others => '0');
            end if;
            if p_ax(36) = '1' or p_ax(44) = '1' then
                n_syx_n <= n_syx_n + 1;
                n_syx <= n_syx + f_sx(n_syx_g, 13);
                if n_syx_n = 0 then
                    n_syx_a <= f_sx(w278, 11);
                    n_syx_g <= f_sx(n_syx_a, 11 + 1) - f_sx(n_syx_p, 11 + 1);
                    n_syx_p <= n_syx_a;
                else
                    n_syx_a <= n_syx_a + f_sx(w278, 11);
                end if;
            else
                n_syx_n <= (others => '0');
                n_syx <= (others => '0');
                n_syx_g <= (others => '0');
                n_syx_a <= (others => '0');
                n_syx_p <= (others => '0');
            end if;
            n_su <= w284;
            n_sv <= w287;
            if s_sd = '1' then n_up_i <= to_unsigned(11651, 14); elsif s_md = '1' then n_up_i <= to_unsigned(6554, 14); else n_up_i <= to_unsigned(4369, 14); end if;
            if p_ax(46) = '1' then n_up <= n_up + n_up_i; else n_up <= to_unsigned(33554432 - 45056, 25); end if;
            n_m0 <= w296;
            n_lt <= w299;
            if p_ax(47) = '1' then
                n_xo <= n_xo + 1;
            else
                n_xo <= to_unsigned(2, 2);
            end if;
            n_fu_0 <= w300;
            n_fv_0 <= w301;
            n_u <= w303;
            n_v <= w304;
            if p_ax(47) = '1' then
                n_xox <= n_xox + 1;
            else
                n_xox <= to_unsigned(2, 2);
            end if;
            n_m1 <= w308;
            n_m1_d1 <= n_m1;
            n_m1_d2 <= n_m1_d1;
            n_m1_d3 <= n_m1_d2;
            n_m1_d4 <= n_m1_d3;
            n_m1_d5 <= n_m1_d4;
            n_m1_d6 <= n_m1_d5;
            n_m1_d7 <= n_m1_d6;
            n_m1_d8 <= n_m1_d7;
            n_m1_d9 <= n_m1_d8;
            n_m1_d10 <= n_m1_d9;
            n_m1_d11 <= n_m1_d10;
            n_lm_0 <= w311;
            n_lm_1 <= w313;
            n_uc <= w319;
            n_vc <= w324;
            if p_ax(48) = '1' then
                n_xoxx <= n_xoxx + 1;
            else
                n_xoxx <= to_unsigned(2, 2);
            end if;
            n_c_u <= w330;
            n_c_v <= w336;
            n_lm <= w339;
            n_c_cu <= w347;
            n_c_cv <= w355;
            n_c_ve <= w363;
            n_c_vo <= w365;
            n_c_vf <= w375;
            n_c_vf_d1 <= n_c_vf;
            n_c_vf_d2 <= n_c_vf_d1;
            n_c_vf_d3 <= n_c_vf_d2;
            n_c_vf_d4 <= n_c_vf_d3;
            n_c_vf_d5 <= n_c_vf_d4;
            n_c_vf_d6 <= n_c_vf_d5;
            n_c_ue <= w383;
            n_c_uo <= w385;
            n_c_uf <= w395;
            n_c_uf_d1 <= n_c_uf;
            n_c_uf_d2 <= n_c_uf_d1;
            n_c_uf_d3 <= n_c_uf_d2;
            n_lg <= w401;
            n_lg_d1 <= n_lg;
            n_lg_d2 <= n_lg_d1;
            n_lg_d3 <= n_lg_d2;
            n_lg_d4 <= n_lg_d3;
            n_lg_d5 <= n_lg_d4;
            n_lg_d6 <= n_lg_d5;
            n_lg_d7 <= n_lg_d6;
            n_lg_d8 <= n_lg_d7;
            n_lg_d9 <= n_lg_d8;
            n_lg_d10 <= n_lg_d9;
            n_lg_d11 <= n_lg_d10;
            n_lg_d12 <= n_lg_d11;
            n_lg_d13 <= n_lg_d12;
            n_c_qe <= w409;
            n_c_qo <= w411;
            n_c_qf <= w421;
            n_c_qf_d1 <= n_c_qf;
            n_c_qf_d2 <= n_c_qf_d1;
            n_c_qf_d3 <= n_c_qf_d2;
            n_c_qf_d4 <= n_c_qf_d3;
            n_c_qf_d5 <= n_c_qf_d4;
            n_c_qf_d6 <= n_c_qf_d5;
            n_c_pe <= w429;
            n_c_po <= w431;
            n_c_pf <= w441;
            n_c_pf_d1 <= n_c_pf;
            n_c_pf_d2 <= n_c_pf_d1;
            n_c_pf_d3 <= n_c_pf_d2;
            if h_s(0) = '0' then n_st00 <= unsigned(q_s00); end if;
            n_st00_d1 <= n_st00;
            n_st00_d2 <= n_st00_d1;
            if h_s(1) = '0' then n_st01 <= unsigned(q_s01); end if;
            if h_s(2) = '0' then n_st10 <= unsigned(q_s10); end if;
            n_st10_d1 <= n_st10;
            n_st10_d2 <= n_st10_d1;
            if h_s(3) = '0' then n_st11 <= unsigned(q_s11); end if;
            if p_ax(51) = '1' then
                n_xoxxx <= n_xoxxx + 1;
            else
                n_xoxxx <= to_unsigned(2, 2);
            end if;
            n_l_yd0 <= w442;
            n_l_yd1 <= w443;
            if h_c(0) = '0' and w444(0) = '1' then n_sc00 <= unsigned(q_c00(3 downto 0)); elsif h_c(0) = '0' and w444(0) = '0' then n_sc00 <= unsigned(q_c00(7 downto 4)); end if;
            n_sc00_d1 <= n_sc00;
            n_sc00_d2 <= n_sc00_d1;
            if h_c(1) = '0' and w444(0) = '1' then n_sc01 <= unsigned(q_c01(3 downto 0)); elsif h_c(1) = '0' and w444(0) = '0' then n_sc01 <= unsigned(q_c01(7 downto 4)); end if;
            if h_c(2) = '0' and w444(0) = '1' then n_sc10 <= unsigned(q_c10(3 downto 0)); elsif h_c(2) = '0' and w444(0) = '0' then n_sc10 <= unsigned(q_c10(7 downto 4)); end if;
            n_sc10_d1 <= n_sc10;
            n_sc10_d2 <= n_sc10_d1;
            if h_c(3) = '0' and w444(0) = '1' then n_sc11 <= unsigned(q_c11(3 downto 0)); elsif h_c(3) = '0' and w444(0) = '0' then n_sc11 <= unsigned(q_c11(7 downto 4)); end if;
            n_l_ym0 <= w446;
            n_l_ym1 <= w448;
            n_l_cd0 <= w449;
            n_l_cd1 <= w450;
            n_l_yh0 <= w453;
            n_l_yh0_d1 <= n_l_yh0;
            n_l_yh0_d2 <= n_l_yh0_d1;
            n_l_yh0_d3 <= n_l_yh0_d2;
            n_l_yh1 <= w456;
            n_l_cm0 <= w458;
            n_l_cm1 <= w460;
            n_l_ye <= w461;
            n_l_ch0 <= w464;
            n_l_ch0_d1 <= n_l_ch0;
            n_l_ch0_d2 <= n_l_ch0_d1;
            n_l_ch0_d3 <= n_l_ch0_d2;
            n_l_ch1 <= w467;
            n_l_yg_0 <= w469;
            n_l_yg_1 <= w471;
            n_l_ce <= w472;
            n_rm_0 <= w473;
            n_l_yg <= w476;
            n_l_cg_0 <= w478;
            n_l_cg_1 <= w480;
            if p_ax(49) = '1' or p_ax(57) = '1' then
                n_ri_n <= n_ri_n + 1;
                n_ri <= n_ri + f_sx(n_ri_g, 9);
                if n_ri_n = 0 then
                    n_ri_a <= f_zx(w481, 7);
                    n_ri_g <= f_sx(n_ri_a, 7 + 1) - f_sx(n_ri_p, 7 + 1);
                    n_ri_p <= n_ri_a;
                else
                    n_ri_a <= n_ri_a + f_zx(w481, 7);
                end if;
            else
                n_ri_n <= (others => '0');
                n_ri <= (others => '0');
                n_ri_g <= (others => '0');
                n_ri_a <= (others => '0');
                n_ri_p <= (others => '0');
            end if;
            n_l_y <= w483;
            n_l_y_d1 <= n_l_y;
            n_l_cg <= w486;
            n_rc <= w491;
            n_rc_d1 <= n_rc;
            n_rc_d2 <= n_rc_d1;
            n_l_c <= w493;
            n_m2 <= w497;
            if p_av(C_TW) = '1' then r_lr(to_integer(s_lw)) <= std_logic_vector(n_x_wy & n_x_wc); s_lw <= s_lw + 1; else s_lw <= (others => '0'); end if;
            q_lr <= r_lr(to_integer(s_lr & s_lo));                             -- (by pairs: the two pixels outside on either side repeat the outermost pair)
            if p_ax(57) = '1' then
                s_lo <= not s_lo;
                if s_lo = 1 and p_av(57) = '1' and p_av(56) = '1' then s_lr <= s_lr + 1; end if;
            else
                s_lo <= "0"; s_lr <= (others => '0');
            end if;
            n_lv <= unsigned(q_lr);
            n_lv_d1 <= n_lv;
            n_lv_d2 <= n_lv_d1;
            n_m <= w501;
            n_my <= w503;
            n_mc <= w508;
            n_mm_0 <= w509;
            n_mn_0 <= w510;
            n_y1 <= w514;
            n_k1 <= w521;
            n_rg0_0 <= w523;
            n_rg0_1 <= w525;
            if p_ax(62) = '1' then
                n_xoxxxx <= n_xoxxxx + 1;
            else
                n_xoxxxx <= to_unsigned(2, 2);
            end if;
            n_rg0 <= w528;
            n_rg0_d1 <= n_rg0;
            n_sh_y_0 <= w530;
            n_sh_y_1 <= w532;
            n_sh_c_0 <= w535;
            n_sh_c_1 <= w537;
            n_hu <= w539;
            n_sh_y <= w542;
            n_sh_c <= w545;
            n_rh_0 <= w548;
            n_rh_1 <= w550;
            n_sh_ys <= w555;
            n_sh_ys_d1 <= n_sh_ys;
            n_sh_ys_d2 <= n_sh_ys_d1;
            n_sh_ys_d3 <= n_sh_ys_d2;
            n_sh_ys_d4 <= n_sh_ys_d3;
            n_sh_cs <= w557;
            n_rh <= w560;
            n_k2 <= w563;
            n_k2_d1 <= n_k2;
            n_k2_d2 <= n_k2_d1;
            n_k2_d3 <= n_k2_d2;
            n_k2_d4 <= n_k2_d3;
            n_z_a <= w564;
            n_z_ca <= w565;
            n_z_s <= w567;
            n_z_c <= w571;
            n_z_c_d1 <= n_z_c;
            n_z_c_d2 <= n_z_c_d1;
            n_z_3 <= w573;
            n_z_0 <= w574;
            if p_ax(71) = '1' then
                n_xoxxxxx <= n_xoxxxxx + 1;
            else
                n_xoxxxxx <= to_unsigned(2, 2);
            end if;
            n_oy <= w582;
            n_ou <= w593;
            n_ov <= w603;
        end if;
    end process;

    data_out.y       <= std_logic_vector(n_oy);
    data_out.u       <= std_logic_vector(n_ou);
    data_out.v       <= std_logic_vector(n_ov);
    data_out.avid    <= p_av(C_T);
    data_out.field_n <= s_syo(2);
    data_out.vsync_n <= s_syo(1);
    data_out.hsync_n <= s_syo(0);

end architecture shockwave;
