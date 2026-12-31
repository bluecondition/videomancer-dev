-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Globule
-- Author:              czartroniks
--
-- Two to eight blobs of glass float over the picture, melt together and part again like the wax in a lava lamp. In each of them the picture stands magnified and bent;
-- light runs round the rim, a highlight sits at the top left, and each one throws a shadow on the picture behind it.
--
-- Engine:
--   picture  stored whole at 128 x 128 points (4 bits, sharpened, dithered; colour 64 x 32), read anywhere, straight lines in between; outside the glass the live picture
--            stands in its place, in full sharpness
--   blobs    every pixel looks at one of the eight, so each has its turn on every eighth pixel. A table (one block RAM) says how much a blob counts at a pixel, by the square of the
--            distance; where the eight add up to more than one there is glass. The same sums, weighted with the way from the blob's middle, say where in the glass the pixel lies
--   lens     one table, written anew in every field, says how far the picture is moved, by how deep the pixel lies in the glass
--
-- Latency: 68 clocks in every mode. processing_delay_clks = 68.
--
-- Controls:
--   registers_in(0)     K1  Blobs         two to eight; the next one drifts in from the right
--   registers_in(1)     K2  Heat          how fast they rise, sink and wobble
--   registers_in(2)     K3  Bend          how the glass bends the picture: 0 % makes it smaller, 33 % leaves it, 100 % magnifies most
--   registers_in(3)     K4  Glass Colour  0 %: clear glass. Then once round the colour wheel
--   registers_in(4)     K5  Shine         light on the rim, the highlights and the glow at the bottom
--   registers_in(5)     K6  Camera        strength of the camera over the printed test sheet
--   registers_in(6)(0)  S7  Blobs Are     Lenses / Mirrors: they bend what is behind them, or each one mirrors the whole picture like a ball of mercury
--   registers_in(6)(1)  S8  Room          Light / Dark: the picture behind them is there, or nearly dark
--   registers_in(6)(2)  S9  Skin          Glass / Soap: solid glass, or thin soap bubbles with rainbow skins that bend nothing
--   registers_in(6)(3)  S10 Colour Fringes Off / On: red is bent more than blue
--   registers_in(6)(4)  S11 Source        Video / Osc: the test sheet alone
--   registers_in(7)     P12 Size          how big they are: from drops to blobs that fill the picture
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

architecture globule of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 68;
    constant C_T  : natural := 64;    -- the pipeline's last clock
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
    --| i = tc
    --| lp = lpt[i]
    --| x0 = 28800
    --| cam = 0
    --| if s11 >= 0:
    --|     cam = ((k6 >> 1) + 400) >> 10
    --| sht = sht - (fs >> 6)
    --| srt = srt - (fs >> 9)
    --|
    --| KT = [32767, 27582, 24837, 20901, 15877, 10531, 7724, 6010, 5149, 4505, 32767, 30840, 29126, 26214, 21845, 16384, 13107, 10922, 9362, 8192, 31129, 23821, 20943, 17108, 12230, 6418, 2718, 20, 0, 0]
    --| SL = [0, 8192, 8192, 4096, 2048, 1024, 1024, 1024, 1024, 1024]
    --| EN = [0, 2, 2, 4, 8, 16, 16, 16, 16, 16]
    --| HY = [80, 153, 115, 130, 56, 94, 80]
    --| HR = [27, 4, -23, -27, -4, 23, 27]
    --| HB = [-9, -27, -18, 9, 27, 18, -9]
    --| FP = [-2840, 16986, -673, 30641, 15507, 31286, 24432, 20631]
    --| FS = [30161, 32308, 15665, 19262, 14656, 20143, 16913, 16748]
    --| QS = [14563, 10923, 18204, 14563, 10923, 14563, 14563, 10923]
    --| CY = [0] * 8
    --| CQ = [0] * 8
    --| OV = [0] * 8
    --| g1 = g1 + ((k1 - g1) >> 2)
    --| g3 = g3 + ((k3 - g3) >> 2)
    --| g4 = g4 + ((k4 - g4) >> 2)
    --| g12 = g12 + ((p12 - g12) >> 2)
    --| # the size (1/16 unit) and one over it
    --| nq = g1 * 0.75 + 8192
    --| r0 = ((g12 * 0.1169 + 1030) * (19333 - g1 * 0.2202)) << 1
    --| ir = div(720, r0)
    --| kd = 5825
    --| kc = 23302
    --| am = 16602
    --| if i == 2:
    --|     kd = 8738
    --| if i >= 3:
    --|     kd = 11651
    --|     kc = 17476
    --|     x0 = 16200
    --|     am = 22136
    --| dx = ir * kd
    --| sp = div(1750, nq)
    --| p = 680 + (sp >> 1)
    --| q = r0 * 0.2717 + 7520
    --| # the blobs
    --| v = (((k2 * k2) * 0.0622 + 139) * fs) * 3.2
    --| j = 0
    --| while j < 8:
    --|     a = raw(FP[j] + ((v * FS[j]) >> 4))
    --|     FP[j] = a
    --|     h = sin(a)
    --|     b = raw(a + a)
    --|     CY[j] = sin(b) * q
    --|     CQ[j] = (ir * (26214 - sin(raw(b + 16384)) * 0.112 - h * 0.072)) * QS[j]
    --|     c_in = ((raw(h * 0.0171 + p) * ir) * kc) << 1
    --|     p = raw(p + sp)
    --|     j = j + 1
    --| # the lens
    --| am = (r0 * (g3 * 1.3 - 13926)) * am
    --| n = 0
    --| po = 0
    --| cf = 32767
    --| hf = 0
    --| if s10 < 0:
    --|     cf = 13500
    --|     am = am * 1.4
    --| if s7 < 0:
    --|     n = 10
    --|     am = 0 - 7552
    --|     hf = 1
    --| if s9 < 0:
    --|     n = 20
    --|     am = 32767
    --|     cf = 32767
    --|     po = FP[1]
    --| tb_a = 64
    --| j = 0
    --| while j < 10:
    --|     b = raw(((KT[n] * am) << 2) + po)
    --|     d = raw(b - a) * SL[j]
    --|     e = EN[j]
    --|     while e > 0:
    --|         tb_d = a * cf
    --|         a = raw(a + d)
    --|         tb_d = a
    --|         a = raw(a + d)
    --|         e = e - 1
    --|     a = b
    --|     n = n + 1
    --|     j = j + 1
    --| # colour
    --| a = 128
    --| b = 0
    --| d = 0
    --| if g4 >= 655:
    --|     hf = 1
    --|     j = 0
    --|     q = g4
    --|     while q >= 5456:
    --|         q = q - 5456
    --|         j = j + 1
    --|     q = q * 6
    --|     a = HY[j]
    --|     a = (HY[j + 1] - a) * q + a
    --|     b = HR[j]
    --|     b = (HR[j + 1] - b) * q + b
    --|     d = HB[j]
    --|     d = (HB[j + 1] - d) * q + d
    --| ty = a
    --| hr = b
    --| hb = d
    --| go = 128
    --| if s8 < 0:
    --|     go = 14
    --| kl = k5 * 0.00035 + 4
    --| y = (lp >> 3) - 17280
    --| dy = lp >> 2
    --| while True:
    --|     sqv = y * y + x0 + srt
    --|     t = 4064
    --|     if s7 >= 0:
    --|         t = t + y * 0.237037
    --|     e = y >> 1
    --|     j = 0
    --|     while j < 8:
    --|         OV[j] = min(max((e - CY[j]) * CQ[j], 0 - 511), 511)
    --|         j = j + 1
    --|     wait()
    --|     sy = y
    --|     sh = y + sht
    --|     sq = sqv
    --|     v0 = OV[0]
    --|     v1 = OV[1]
    --|     v2 = OV[2]
    --|     v3 = OV[3]
    --|     v4 = OV[4]
    --|     v5 = OV[5]
    --|     v6 = OV[6]
    --|     v7 = OV[7]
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
        x"080D", x"82A7", x"8803", x"06B8", x"82AF", x"0228", x"82B7", x"0229",  -- 000
        x"880A", x"080C", x"D010", x"0805", x"422A", x"122B", x"422C", x"880A",  -- 008
        x"0807", x"422D", x"82BF", x"02CF", x"32BF", x"82CF", x"0807", x"422E",  -- 016
        x"82BF", x"02CE", x"32BF", x"82CE", x"0800", x"32CD", x"422F", x"12CD",  -- 024
        x"82CD", x"0802", x"32CC", x"422F", x"12CC", x"82CC", x"0803", x"32CB",  -- 032
        x"422F", x"12CB", x"82CB", x"0806", x"32CA", x"422F", x"12CA", x"82CA",  -- 040
        x"02CD", x"4230", x"122F", x"82DF", x"02CD", x"4231", x"82BF", x"0232",  -- 048
        x"32BF", x"82DE", x"02CA", x"4233", x"1234", x"42DE", x"1810", x"82DD",  -- 056
        x"0235", x"82DC", x"02DD", x"82DB", x"0236", x"81EB", x"C1CF", x"82DA",  -- 064
        x"0237", x"82FF", x"0238", x"82FE", x"0239", x"820B", x"02A7", x"323A",  -- 072
        x"D053", x"023B", x"82FF", x"02A7", x"323C", x"D05E", x"023D", x"82FF",  -- 080
        x"023E", x"82FE", x"023F", x"82B7", x"0240", x"820B", x"02DA", x"42FF",  -- 088
        x"8812", x"0241", x"82DC", x"02DF", x"82DB", x"0242", x"81EB", x"C1CF",  -- 096
        x"820C", x"422A", x"1243", x"820D", x"02DD", x"4244", x"1245", x"820E",  -- 104
        x"0801", x"4801", x"4246", x"1247", x"4807", x"82BF", x"4248", x"12BF",  -- 112
        x"1810", x"820F", x"0229", x"8210", x"0210", x"3249", x"E0CA", x"0210",  -- 120
        x"8803", x"020F", x"4690", x"424A", x"82BF", x"0698", x"12BF", x"82DE",  -- 128
        x"02DE", x"8211", x"8698", x"8212", x"024B", x"820A", x"C1EC", x"8213",  -- 136
        x"0211", x"1211", x"82BF", x"02BF", x"8214", x"8212", x"024C", x"820A",  -- 144
        x"C1EC", x"420E", x"82BF", x"0210", x"8803", x"02BF", x"8680", x"0688",  -- 152
        x"82BF", x"0213", x"424D", x"82DE", x"0214", x"122A", x"8215", x"0215",  -- 160
        x"8212", x"024E", x"820A", x"C1EC", x"424F", x"8216", x"0250", x"3216",  -- 168
        x"32DE", x"42DA", x"42BF", x"8217", x"0210", x"8803", x"0217", x"8678",  -- 176
        x"0213", x"4251", x"120D", x"82BF", x"02BF", x"42DA", x"42FE", x"1810",  -- 184
        x"8811", x"020D", x"120C", x"82BF", x"02BF", x"820D", x"0210", x"1252",  -- 192
        x"8210", x"C07C", x"02CC", x"4253", x"12CC", x"3254", x"42DD", x"420B",  -- 200
        x"820B", x"0229", x"8218", x"8219", x"0255", x"821A", x"0229", x"8841",  -- 208
        x"080B", x"E0E0", x"0256", x"821A", x"020B", x"4257", x"120B", x"820B",  -- 216
        x"0808", x"E0E8", x"0258", x"8218", x"0259", x"820B", x"0252", x"8841",  -- 224
        x"080A", x"E0F1", x"025A", x"8218", x"0255", x"820B", x"821A", x"0299",  -- 232
        x"8219", x"022E", x"8821", x"0229", x"8210", x"0210", x"3258", x"E12B",  -- 240
        x"0218", x"8803", x"06E0", x"420B", x"1810", x"1810", x"1219", x"82BF",  -- 248
        x"02BF", x"8214", x"0210", x"8803", x"06D0", x"82BF", x"0214", x"3211",  -- 256
        x"82DE", x"02DE", x"42BF", x"821B", x"06C0", x"821C", x"0229", x"321C",  -- 264
        x"E122", x"0211", x"421A", x"8814", x"0211", x"121B", x"82BF", x"02BF",  -- 272
        x"8211", x"8814", x"121B", x"82BF", x"02BF", x"8211", x"021C", x"3252",  -- 280
        x"821C", x"C10E", x"0214", x"8211", x"0218", x"1252", x"8218", x"0210",  -- 288
        x"1252", x"8210", x"C0F5", x"025B", x"8211", x"0229", x"8214", x"821B",  -- 296
        x"02CB", x"325C", x"D16D", x"0252", x"8841", x"0229", x"8210", x"02CB",  -- 304
        x"820E", x"020E", x"325D", x"D143", x"020E", x"325D", x"820E", x"0210",  -- 312
        x"1252", x"8210", x"C139", x"020E", x"422A", x"120E", x"1810", x"1810",  -- 320
        x"820E", x"0210", x"8803", x"06B0", x"8211", x"0210", x"1252", x"8803",  -- 328
        x"06B0", x"3211", x"420E", x"1211", x"8211", x"0210", x"8803", x"06A8",  -- 336
        x"8214", x"0210", x"1252", x"8803", x"06A8", x"3214", x"420E", x"1214",  -- 344
        x"8214", x"0210", x"8803", x"06A0", x"821B", x"0210", x"1252", x"8803",  -- 352
        x"06A0", x"321B", x"420E", x"121B", x"821B", x"0211", x"8842", x"0214",  -- 360
        x"8824", x"021B", x"8818", x"025B", x"8881", x"0809", x"E179", x"025E",  -- 368
        x"8881", x"0804", x"425F", x"1260", x"8828", x"02AF", x"4261", x"3262",  -- 376
        x"821D", x"02AF", x"422F", x"821E", x"021D", x"421D", x"12B7", x"12CE",  -- 384
        x"821F", x"0263", x"8220", x"0808", x"D191", x"021D", x"4264", x"1220",  -- 392
        x"8220", x"021D", x"422A", x"821C", x"0229", x"8210", x"0210", x"3249",  -- 400
        x"E1B1", x"0210", x"8803", x"0678", x"82BF", x"021C", x"3680", x"42BF",  -- 408
        x"3265", x"E1A3", x"0229", x"1265", x"3266", x"D1A7", x"0229", x"1266",  -- 416
        x"8216", x"0210", x"8803", x"0216", x"8670", x"0210", x"1252", x"8210",  -- 424
        x"C196", x"A000", x"021D", x"8806", x"12CF", x"8805", x"021F", x"8809",  -- 432
        x"0270", x"880C", x"0271", x"880C", x"0272", x"880C", x"0273", x"880C",  -- 440
        x"0274", x"880C", x"0275", x"880C", x"0276", x"880C", x"0277", x"880C",  -- 448
        x"0220", x"8822", x"021D", x"121E", x"821D", x"C184", x"C1CE", x"0229",  -- 456
        x"8221", x"0267", x"8222", x"0229", x"3222", x"E1EA", x"0221", x"1221",  -- 464
        x"8221", x"02DC", x"12DC", x"32DB", x"8223", x"D1E3", x"82DC", x"0221",  -- 472
        x"1252", x"8221", x"C1E6", x"02DC", x"12DC", x"82DC", x"0222", x"3252",  -- 480
        x"8222", x"C1D3", x"0221", x"C1CF", x"0212", x"322A", x"D1F3", x"0255",  -- 488
        x"3212", x"8212", x"C1F9", x"0212", x"3268", x"E1F9", x"0269", x"3212",  -- 496
        x"8212", x"0212", x"1212", x"8212", x"4212", x"8224", x"426A", x"8225",  -- 504
        x"026B", x"3225", x"4224", x"8226", x"026C", x"3226", x"8227", x"0212",  -- 512
        x"4227", x"1810", x"C1EC", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 520
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 528
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 536
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 544
        x"7080", x"0000", x"4000", x"0190", x"0020", x"0200", x"0040", x"2000",  -- 552
        x"6000", x"1C30", x"4B85", x"0EF7", x"0406", x"02D0", x"C047", x"16C1",  -- 560
        x"5B06", x"40DA", x"0002", x"2222", x"0003", x"2D83", x"4444", x"3F48",  -- 568
        x"5678", x"06D6", x"C068", x"02A8", x"22C7", x"1D60", x"07F6", x"008B",  -- 576
        x"4CCD", x"0008", x"0800", x"C08F", x"C099", x"0937", x"C0AC", x"0E56",  -- 584
        x"6666", x"0230", x"0001", x"2666", x"3666", x"7FFF", x"34BC", x"3333",  -- 592
        x"000A", x"E280", x"0014", x"0080", x"028F", x"1550", x"000E", x"000B",  -- 600
        x"0004", x"1000", x"4380", x"0FE0", x"1E57", x"FE01", x"01FF", x"000F",  -- 608
        x"C000", x"8000", x"04A7", x"292B", x"647C", x"0000", x"0000", x"0000",  -- 616
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 624
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 632
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 640
        x"38E3", x"2AAB", x"471C", x"38E3", x"2AAB", x"38E3", x"38E3", x"2AAB",  -- 648
        x"75D1", x"7E34", x"3D31", x"4B3E", x"3940", x"4EAF", x"4211", x"416C",  -- 656
        x"F4E8", x"425A", x"FD5F", x"77B1", x"3C93", x"7A36", x"5F70", x"5097",  -- 664
        x"FFF7", x"FFE5", x"FFEE", x"0009", x"001B", x"0012", x"FFF7", x"0000",  -- 672
        x"001B", x"0004", x"FFE9", x"FFE5", x"FFFC", x"0017", x"001B", x"0000",  -- 680
        x"0050", x"0099", x"0073", x"0082", x"0038", x"005E", x"0050", x"0000",  -- 688
        x"0080", x"0100", x"00C0", x"0120", x"0240", x"00F0", x"01E0", x"0000",  -- 696
        x"0000", x"0002", x"0002", x"0004", x"0008", x"0010", x"0010", x"0010",  -- 704
        x"0010", x"0010", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 712
        x"0000", x"2000", x"2000", x"1000", x"0800", x"0400", x"0400", x"0400",  -- 720
        x"0400", x"0400", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 728
        x"7FFF", x"6BBE", x"6105", x"51A5", x"3E05", x"2923", x"1E2C", x"177A",  -- 736
        x"141D", x"1199", x"7FFF", x"7878", x"71C6", x"6666", x"5555", x"4000",  -- 744
        x"3333", x"2AAA", x"2492", x"2000", x"7999", x"5D0D", x"51CF", x"42D4",  -- 752
        x"2FC6", x"1912", x"0A9E", x"0014", x"0000", x"0000", x"0000", x"0000"   -- 760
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

    signal s_s7, s_s8, s_s9, s_s10, s_sdv : unsigned(0 downto 0) := "0";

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
    signal o_c_in : std_logic;
    signal o_v_in : std_logic;
    signal o_dx : std_logic;
    signal o_tb_a : std_logic;
    signal o_tb_d : std_logic;
    signal o_vy : std_logic;
    signal o_hf : std_logic;
    signal o_hb : std_logic;
    signal o_hr : std_logic;
    signal o_ty : std_logic;
    signal o_go : std_logic;
    signal o_kl : std_logic;

    -- the pixel pipeline
    signal p_sh : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_sy : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_cam : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_dx : unsigned(13 downto 0) := to_unsigned(0, 14);
    signal p_vy : unsigned(14 downto 0) := to_unsigned(0, 15);
    signal p_hf : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_hb : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_hr : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_ty : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_go : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_kl : unsigned(3 downto 0) := to_unsigned(0, 4);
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
    signal n_xr : unsigned(23 downto 0) := (others => '0');
    signal n_cc : unsigned(15 downto 0) := (others => '0');
    signal r_c0_0 : unsigned(15 downto 0) := (others => '0');
    signal r_c0_1 : unsigned(15 downto 0) := (others => '0');
    signal r_c0_2 : unsigned(15 downto 0) := (others => '0');
    signal r_c0_3 : unsigned(15 downto 0) := (others => '0');
    signal r_c0_4 : unsigned(15 downto 0) := (others => '0');
    signal r_c0_5 : unsigned(15 downto 0) := (others => '0');
    signal r_c0_6 : unsigned(15 downto 0) := (others => '0');
    signal r_c0_7 : unsigned(15 downto 0) := (others => '0');
    signal n_tn : unsigned(2 downto 0) := (others => '0');
    signal n_d0 : unsigned(15 downto 0) := (others => '0');
    signal w70 : unsigned(14 downto 0);
    signal w71 : unsigned(16 downto 0);
    signal w72 : unsigned(15 downto 0);
    signal n_sz : unsigned(1 downto 0) := (others => '0');
    signal w73 : unsigned(1 downto 0);
    signal n_far : unsigned(0 downto 0) := (others => '0');
    signal w74 : unsigned(3 downto 0);
    signal w75 : unsigned(0 downto 0);
    signal w76 : unsigned(3 downto 0);
    signal w77 : unsigned(3 downto 0);
    signal w78 : unsigned(0 downto 0);
    signal w79 : unsigned(0 downto 0);
    signal w80 : unsigned(0 downto 0);
    signal n_u1 : unsigned(11 downto 0) := (others => '0');
    signal w81 : unsigned(11 downto 0);
    signal w82 : unsigned(9 downto 0);
    signal w83 : unsigned(0 downto 0);
    signal w84 : unsigned(0 downto 0);
    signal w85 : unsigned(9 downto 0);
    signal w86 : unsigned(11 downto 0);
    signal w87 : unsigned(0 downto 0);
    signal w88 : unsigned(11 downto 0);
    signal w89 : unsigned(0 downto 0);
    signal w90 : unsigned(13 downto 0);
    signal w91 : unsigned(12 downto 0);
    signal w92 : unsigned(11 downto 0);
    signal n_u1_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_u1_d2 : unsigned(11 downto 0) := (others => '0');
    signal n_u1_d3 : unsigned(11 downto 0) := (others => '0');
    signal n_u1_d4 : unsigned(11 downto 0) := (others => '0');
    signal n_u1_d5 : unsigned(11 downto 0) := (others => '0');
    signal n_u1_d6 : unsigned(11 downto 0) := (others => '0');
    signal n_u1_d7 : unsigned(11 downto 0) := (others => '0');
    signal n_u1_d8 : unsigned(11 downto 0) := (others => '0');
    signal n_vv : unsigned(9 downto 0) := (others => '0');
    signal r_v0_0 : unsigned(9 downto 0) := (others => '0');
    signal r_v0_1 : unsigned(9 downto 0) := (others => '0');
    signal r_v0_2 : unsigned(9 downto 0) := (others => '0');
    signal r_v0_3 : unsigned(9 downto 0) := (others => '0');
    signal r_v0_4 : unsigned(9 downto 0) := (others => '0');
    signal r_v0_5 : unsigned(9 downto 0) := (others => '0');
    signal r_v0_6 : unsigned(9 downto 0) := (others => '0');
    signal r_v0_7 : unsigned(9 downto 0) := (others => '0');
    signal n_um : unsigned(8 downto 0) := (others => '0');
    signal w93 : unsigned(0 downto 0);
    signal w94 : unsigned(0 downto 0);
    signal w95 : unsigned(11 downto 0);
    signal w96 : unsigned(10 downto 0);
    signal w97 : unsigned(11 downto 0);
    signal w98 : unsigned(2 downto 0);
    signal w99 : unsigned(0 downto 0);
    signal w100 : unsigned(8 downto 0);
    signal n_vm : unsigned(8 downto 0) := (others => '0');
    signal w101 : unsigned(0 downto 0);
    signal w102 : unsigned(9 downto 0);
    signal w103 : unsigned(8 downto 0);
    signal n_uq_0 : unsigned(13 downto 0) := (others => '0');
    signal w104 : unsigned(13 downto 0);
    signal n_uq_1 : unsigned(9 downto 0) := (others => '0');
    signal w105 : unsigned(9 downto 0);
    signal n_vq_0 : unsigned(13 downto 0) := (others => '0');
    signal w106 : unsigned(13 downto 0);
    signal n_vq_1 : unsigned(9 downto 0) := (others => '0');
    signal w107 : unsigned(9 downto 0);
    signal n_uq : unsigned(10 downto 0) := (others => '0');
    signal w108 : unsigned(17 downto 0);
    signal w109 : unsigned(17 downto 0);
    signal w110 : unsigned(10 downto 0);
    signal n_vq : unsigned(10 downto 0) := (others => '0');
    signal w111 : unsigned(17 downto 0);
    signal w112 : unsigned(17 downto 0);
    signal w113 : unsigned(10 downto 0);
    signal n_zz : unsigned(10 downto 0) := (others => '0');
    signal w114 : unsigned(0 downto 0);
    signal w115 : unsigned(11 downto 0);
    signal w116 : unsigned(0 downto 0);
    signal w117 : unsigned(0 downto 0);
    signal w118 : unsigned(10 downto 0);
    signal n_zz_d1 : unsigned(10 downto 0) := (others => '0');
    signal n_zz_d2 : unsigned(10 downto 0) := (others => '0');
    signal n_kv : unsigned(15 downto 0) := (others => '0');
    type t_kv is array (0 to 255) of std_logic_vector(15 downto 0);
    constant C_kv : t_kv := (
        "1100011001101101", "1100001011101011", "1011111101101010", "1011101111101000", "1011100011100110", "1011010111100100",
        "1011001001100011", "1010111101100001", "1010110001011111", "1010100101011110", "1010011001011100", "1010001101011011",
        "1010000011011001", "1001110111010111", "1001101101010110", "1001100001010100", "1001010111010011", "1001001101010010",
        "1001000011010000", "1000111001001111", "1000101111001110", "1000100101001100", "1000011011001011", "1000010011001010",
        "1000001001001000", "0111111111000111", "0111110111000110", "0111101111000101", "0111100101000100", "0111011101000010",
        "0111010101000001", "0111001101000000", "0111000100111111", "0110111100111110", "0110110100111101", "0110101100111100",
        "0110100110111011", "0110011110111010", "0110010110111001", "0110010000111000", "0110001000110111", "0110000010110110",
        "0101111010110101", "0101110100110100", "0101101110110011", "0101101000110010", "0101100000110010", "0101011010110001",
        "0101010100110000", "0101001110101111", "0101001000101110", "0101000010101110", "0100111110101101", "0100111000101100",
        "0100110010101011", "0100101100101010", "0100101000101010", "0100100010101001", "0100011110101000", "0100011000101000",
        "0100010100100111", "0100001110100110", "0100001010100110", "0100000100100101", "0100000000100100", "0011111100100100",
        "0011110110100011", "0011110010100011", "0011101110100010", "0011101010100001", "0011100110100001", "0011100010100000",
        "0011011110100000", "0011011010011111", "0011010110011111", "0011010010011110", "0011001110011110", "0011001010011101",
        "0011000110011101", "0011000100011100", "0011000000011100", "0010111100011011", "0010111000011011", "0010110110011010",
        "0010110010011010", "0010110000011001", "0010101100011001", "0010101000011001", "0010100110011000", "0010100010011000",
        "0010100000010111", "0010011100010111", "0010011010010110", "0010011000010110", "0010010100010110", "0010010010010101",
        "0010010000010101", "0010001100010101", "0010001010010100", "0010001000010100", "0010000100010100", "0010000010010011",
        "0010000000010011", "0001111110010011", "0001111100010010", "0001111000010010", "0001110110010010", "0001110100010001",
        "0001110010010001", "0001110000010001", "0001101110010001", "0001101100010000", "0001101010010000", "0001101000010000",
        "0001100110001111", "0001100100001111", "0001100010001111", "0001100000001111", "0001011110001110", "0001011100001110",
        "0001011010001110", "0001011010001110", "0001011000001101", "0001010110001101", "0001010100001101", "0001010010001101",
        "0001010000001101", "0001010000001100", "0001001110001100", "0001001100001100", "0001001010001100", "0001001010001100",
        "0001001000001011", "0001000110001011", "0001000110001011", "0001000100001011", "0001000010001011", "0001000010001010",
        "0001000000001010", "0000111110001010", "0000111110001010", "0000111100001010", "0000111010001010", "0000111010001001",
        "0000111000001001", "0000111000001001", "0000110110001001", "0000110110001001", "0000110100001001", "0000110010001000",
        "0000110010001000", "0000110000001000", "0000110000001000", "0000101110001000", "0000101110001000", "0000101100001000",
        "0000101100000111", "0000101010000111", "0000101010000111", "0000101010000111", "0000101000000111", "0000101000000111",
        "0000100110000111", "0000100110000111", "0000100100000111", "0000100100000110", "0000100100000110", "0000100010000110",
        "0000100010000110", "0000100000000110", "0000100000000110", "0000100000000110", "0000011110000110", "0000011110000110",
        "0000011110000101", "0000011100000101", "0000011100000101", "0000011100000101", "0000011010000101", "0000011010000101",
        "0000011010000101", "0000011000000101", "0000011000000101", "0000011000000101", "0000010110000101", "0000010110000101",
        "0000010110000100", "0000010110000100", "0000010100000100", "0000010100000100", "0000010100000100", "0000010100000100",
        "0000010010000100", "0000010010000100", "0000010010000100", "0000010010000100", "0000010000000100", "0000010000000100",
        "0000010000000100", "0000010000000100", "0000001110000100", "0000001110000011", "0000001110000011", "0000001110000011",
        "0000001110000011", "0000001100000011", "0000001100000011", "0000001100000011", "0000001100000011", "0000001100000011",
        "0000001010000011", "0000001010000011", "0000001010000011", "0000001010000011", "0000001010000011", "0000001000000011",
        "0000001000000011", "0000001000000011", "0000001000000011", "0000001000000011", "0000001000000010", "0000000110000010",
        "0000000110000010", "0000000110000010", "0000000110000010", "0000000110000010", "0000000110000010", "0000000110000010",
        "0000000100000010", "0000000100000010", "0000000100000010", "0000000100000010", "0000000100000010", "0000000100000010",
        "0000000100000010", "0000000100000010", "0000000010000010", "0000000010000010", "0000000010000010", "0000000010000010",
        "0000000010000010", "0000000010000010", "0000000010000010", "0000000010000010", "0000000010000010", "0000000000000010",
        "0000000000000010", "0000000000000010", "0000000000000010", "0000000000000001", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000");
    signal q_kv : unsigned(15 downto 0) := (others => '0');
    signal w119 : unsigned(7 downto 0);
    signal n_kv_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_km_0 : unsigned(9 downto 0) := (others => '0');
    signal w120 : unsigned(6 downto 0);
    signal w121 : unsigned(2 downto 0);
    signal w122 : unsigned(9 downto 0);
    signal n_aa : unsigned(10 downto 0) := (others => '0');
    signal w123 : unsigned(8 downto 0);
    signal w124 : unsigned(11 downto 0);
    signal w125 : unsigned(5 downto 0);
    signal w126 : unsigned(12 downto 0);
    signal w127 : unsigned(10 downto 0);
    signal n_vw : unsigned(9 downto 0) := (others => '0');
    signal n_xo : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d2 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d3 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d4 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d5 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d6 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d7 : unsigned(1 downto 0) := (others => '0');
    signal n_ff : unsigned(15 downto 0) := (others => '0');
    signal w128 : unsigned(9 downto 0);
    signal n_ff_a, n_ff_p : unsigned(12 downto 0) := (others => '0');      -- the sum so far, the block before
    signal n_ff_g : unsigned(13 downto 0) := (others => '0');            -- how much more the block had than the one before it
    signal n_ff_n : unsigned(2 downto 0) := (others => '0');
    signal n_ff_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_ff_d2 : unsigned(15 downto 0) := (others => '0');
    signal n_ff_d3 : unsigned(15 downto 0) := (others => '0');
    signal n_ff_d4 : unsigned(15 downto 0) := (others => '0');
    signal n_au_0 : unsigned(13 downto 0) := (others => '0');
    signal w129 : unsigned(9 downto 0);
    signal w130 : unsigned(3 downto 0);
    signal w131 : unsigned(13 downto 0);
    signal n_au_1 : unsigned(13 downto 0) := (others => '0');
    signal w132 : unsigned(3 downto 0);
    signal w133 : unsigned(13 downto 0);
    signal n_au_2 : unsigned(11 downto 0) := (others => '0');
    signal w134 : unsigned(1 downto 0);
    signal w135 : unsigned(11 downto 0);
    signal n_au_2_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_av_0 : unsigned(13 downto 0) := (others => '0');
    signal w136 : unsigned(3 downto 0);
    signal w137 : unsigned(13 downto 0);
    signal n_av_1 : unsigned(13 downto 0) := (others => '0');
    signal w138 : unsigned(3 downto 0);
    signal w139 : unsigned(13 downto 0);
    signal n_av_2 : unsigned(11 downto 0) := (others => '0');
    signal w140 : unsigned(1 downto 0);
    signal w141 : unsigned(11 downto 0);
    signal n_av_2_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_au_s45 : unsigned(17 downto 0) := (others => '0');
    signal w142 : unsigned(17 downto 0);
    signal w143 : unsigned(17 downto 0);
    signal n_av_s52 : unsigned(17 downto 0) := (others => '0');
    signal w144 : unsigned(17 downto 0);
    signal w145 : unsigned(17 downto 0);
    signal n_fi : unsigned(7 downto 0) := (others => '0');
    signal w146 : unsigned(0 downto 0);
    signal w147 : unsigned(11 downto 0);
    signal w148 : unsigned(0 downto 0);
    signal w149 : unsigned(0 downto 0);
    signal w150 : unsigned(1 downto 0);
    signal w151 : unsigned(12 downto 0);
    signal w152 : unsigned(10 downto 0);
    signal w153 : unsigned(2 downto 0);
    signal w154 : unsigned(0 downto 0);
    signal w155 : unsigned(7 downto 0);
    signal n_au : unsigned(11 downto 0) := (others => '0');
    signal w156 : unsigned(19 downto 0);
    signal w157 : unsigned(19 downto 0);
    signal w158 : unsigned(11 downto 0);
    signal n_av : unsigned(11 downto 0) := (others => '0');
    signal w159 : unsigned(19 downto 0);
    signal w160 : unsigned(19 downto 0);
    signal w161 : unsigned(11 downto 0);
    signal n_su : unsigned(13 downto 0) := (others => '0');
    signal w162 : unsigned(9 downto 0);
    signal n_su_a, n_su_p : unsigned(10 downto 0) := (others => '0');      -- the sum so far, the block before
    signal n_su_g : unsigned(11 downto 0) := (others => '0');            -- how much more the block had than the one before it
    signal n_su_n : unsigned(2 downto 0) := (others => '0');
    signal n_sv : unsigned(13 downto 0) := (others => '0');
    signal w163 : unsigned(9 downto 0);
    signal n_sv_a, n_sv_p : unsigned(10 downto 0) := (others => '0');      -- the sum so far, the block before
    signal n_sv_g : unsigned(11 downto 0) := (others => '0');            -- how much more the block had than the one before it
    signal n_sv_n : unsigned(2 downto 0) := (others => '0');
    signal n_tb : unsigned(15 downto 0) := (others => '0');
    type t_tb is array (0 to 255) of std_logic_vector(15 downto 0);
    signal r_tb : t_tb := (others => (others => '0'));
    attribute no_rw_check of r_tb : signal is true;
    signal q_tb : unsigned(15 downto 0) := (others => '0');
    signal a_tb : unsigned(7 downto 0) := (others => '0');
    signal w164 : unsigned(6 downto 0);
    signal w165 : unsigned(0 downto 0);
    signal w166 : unsigned(0 downto 0);
    signal w167 : unsigned(0 downto 0);
    signal w168 : unsigned(7 downto 0);
    signal n_fx : unsigned(8 downto 0) := (others => '0');
    signal w169 : unsigned(8 downto 0);
    signal w170 : unsigned(7 downto 0);
    signal w171 : unsigned(0 downto 0);
    signal w172 : unsigned(8 downto 0);
    signal n_fy : unsigned(9 downto 0) := (others => '0');
    signal w173 : unsigned(7 downto 0);
    signal w174 : unsigned(0 downto 0);
    signal w175 : unsigned(7 downto 0);
    signal w176 : unsigned(9 downto 0);
    signal n_mvx_0 : unsigned(14 downto 0) := (others => '0');
    signal w177 : unsigned(10 downto 0);
    signal w178 : unsigned(9 downto 0);
    signal w179 : unsigned(3 downto 0);
    signal w180 : unsigned(14 downto 0);
    signal n_mvx_1 : unsigned(14 downto 0) := (others => '0');
    signal w181 : unsigned(3 downto 0);
    signal w182 : unsigned(14 downto 0);
    signal n_mvx_2 : unsigned(11 downto 0) := (others => '0');
    signal w183 : unsigned(1 downto 0);
    signal w184 : unsigned(11 downto 0);
    signal n_mvx_2_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_mvy_0 : unsigned(14 downto 0) := (others => '0');
    signal w185 : unsigned(10 downto 0);
    signal w186 : unsigned(3 downto 0);
    signal w187 : unsigned(14 downto 0);
    signal n_mvy_1 : unsigned(14 downto 0) := (others => '0');
    signal w188 : unsigned(3 downto 0);
    signal w189 : unsigned(14 downto 0);
    signal n_mvy_2 : unsigned(11 downto 0) := (others => '0');
    signal w190 : unsigned(1 downto 0);
    signal w191 : unsigned(11 downto 0);
    signal n_mvy_2_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_ph : unsigned(4 downto 0) := (others => '0');
    signal w192 : unsigned(4 downto 0);
    signal w193 : unsigned(0 downto 0);
    signal w194 : unsigned(0 downto 0);
    signal w195 : unsigned(0 downto 0);
    signal w196 : unsigned(0 downto 0);
    signal w197 : unsigned(0 downto 0);
    signal w198 : unsigned(0 downto 0);
    signal w199 : unsigned(0 downto 0);
    signal w200 : unsigned(2 downto 0);
    signal w201 : unsigned(4 downto 0);
    signal w202 : unsigned(6 downto 0);
    signal w203 : unsigned(4 downto 0);
    signal w204 : unsigned(5 downto 0);
    signal w205 : unsigned(4 downto 0);
    signal n_ph_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_ph_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_ex : unsigned(10 downto 0) := (others => '0');
    signal w206 : unsigned(8 downto 0);
    signal w207 : unsigned(10 downto 0);
    signal n_ey : unsigned(10 downto 0) := (others => '0');
    signal w208 : unsigned(8 downto 0);
    signal w209 : unsigned(10 downto 0);
    signal n_bs : unsigned(9 downto 0) := (others => '0');
    signal w210 : unsigned(8 downto 0);
    signal w211 : unsigned(8 downto 0);
    signal w212 : unsigned(9 downto 0);
    signal n_mvx_s60 : unsigned(18 downto 0) := (others => '0');
    signal w213 : unsigned(18 downto 0);
    signal w214 : unsigned(18 downto 0);
    signal n_mvy_s65 : unsigned(18 downto 0) := (others => '0');
    signal w215 : unsigned(18 downto 0);
    signal w216 : unsigned(18 downto 0);
    signal n_zc : unsigned(9 downto 0) := (others => '0');
    signal w217 : unsigned(0 downto 0);
    signal w218 : unsigned(12 downto 0);
    signal w219 : unsigned(2 downto 0);
    signal w220 : unsigned(0 downto 0);
    signal w221 : unsigned(9 downto 0);
    signal n_zc_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_zc_d2 : unsigned(9 downto 0) := (others => '0');
    signal n_zc_d3 : unsigned(9 downto 0) := (others => '0');
    signal n_zc_d4 : unsigned(9 downto 0) := (others => '0');
    signal n_zc_d5 : unsigned(9 downto 0) := (others => '0');
    signal n_zc_d6 : unsigned(9 downto 0) := (others => '0');
    signal n_zc_d7 : unsigned(9 downto 0) := (others => '0');
    signal n_zc_d8 : unsigned(9 downto 0) := (others => '0');
    signal n_zc_d9 : unsigned(9 downto 0) := (others => '0');
    signal n_zc_d10 : unsigned(9 downto 0) := (others => '0');
    signal n_zc_d11 : unsigned(9 downto 0) := (others => '0');
    signal n_zc_d12 : unsigned(9 downto 0) := (others => '0');
    signal n_zc_d13 : unsigned(9 downto 0) := (others => '0');
    signal n_zc_d14 : unsigned(9 downto 0) := (others => '0');
    signal n_zc_d15 : unsigned(9 downto 0) := (others => '0');
    signal n_zc_d16 : unsigned(9 downto 0) := (others => '0');
    signal n_zc_d17 : unsigned(9 downto 0) := (others => '0');
    signal n_exm : unsigned(4 downto 0) := (others => '0');
    signal w222 : unsigned(0 downto 0);
    signal w223 : unsigned(5 downto 0);
    signal w224 : unsigned(0 downto 0);
    signal w225 : unsigned(5 downto 0);
    signal w226 : unsigned(4 downto 0);
    signal n_eym : unsigned(4 downto 0) := (others => '0');
    signal w227 : unsigned(0 downto 0);
    signal w228 : unsigned(5 downto 0);
    signal w229 : unsigned(0 downto 0);
    signal w230 : unsigned(5 downto 0);
    signal w231 : unsigned(4 downto 0);
    signal n_bl : unsigned(4 downto 0) := (others => '0');
    signal w232 : unsigned(9 downto 0);
    signal w233 : unsigned(11 downto 0);
    signal w234 : unsigned(0 downto 0);
    signal w235 : unsigned(5 downto 0);
    signal w236 : unsigned(0 downto 0);
    signal w237 : unsigned(4 downto 0);
    signal n_bl_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_bl_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_bl_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_bl_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_bl_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_bl_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_bl_d7 : unsigned(4 downto 0) := (others => '0');
    signal n_bl_d8 : unsigned(4 downto 0) := (others => '0');
    signal n_bl_d9 : unsigned(4 downto 0) := (others => '0');
    signal n_bl_d10 : unsigned(4 downto 0) := (others => '0');
    signal n_bl_d11 : unsigned(4 downto 0) := (others => '0');
    signal n_bl_d12 : unsigned(4 downto 0) := (others => '0');
    signal n_bl_d13 : unsigned(4 downto 0) := (others => '0');
    signal n_bl_d14 : unsigned(4 downto 0) := (others => '0');
    signal n_bl_d15 : unsigned(4 downto 0) := (others => '0');
    signal n_bl_d16 : unsigned(4 downto 0) := (others => '0');
    signal n_bl_d17 : unsigned(4 downto 0) := (others => '0');
    signal n_mvx : unsigned(12 downto 0) := (others => '0');
    signal w238 : unsigned(19 downto 0);
    signal w239 : unsigned(20 downto 0);
    signal w240 : unsigned(12 downto 0);
    signal n_mvx_d1 : unsigned(12 downto 0) := (others => '0');
    signal n_mvy : unsigned(12 downto 0) := (others => '0');
    signal w241 : unsigned(19 downto 0);
    signal w242 : unsigned(20 downto 0);
    signal w243 : unsigned(12 downto 0);
    signal n_hd7 : unsigned(0 downto 0) := (others => '0');
    signal w244 : unsigned(0 downto 0);
    signal w245 : unsigned(0 downto 0);
    signal w246 : unsigned(0 downto 0);
    signal n_g2x : unsigned(5 downto 0) := (others => '0');
    signal w247 : unsigned(5 downto 0);
    signal n_g2y : unsigned(5 downto 0) := (others => '0');
    signal w248 : unsigned(5 downto 0);
    signal n_mvz : unsigned(13 downto 0) := (others => '0');
    signal w249 : unsigned(11 downto 0);
    signal w250 : unsigned(12 downto 0);
    signal w251 : unsigned(12 downto 0);
    signal w252 : unsigned(0 downto 0);
    signal w253 : unsigned(9 downto 0);
    signal w254 : unsigned(9 downto 0);
    signal w255 : unsigned(9 downto 0);
    signal w256 : unsigned(14 downto 0);
    signal w257 : unsigned(13 downto 0);
    signal n_up : unsigned(24 downto 0) := (others => '0');
    signal n_up_i : unsigned(13 downto 0) := (others => '0');
    signal n_co : unsigned(5 downto 0) := (others => '0');
    signal w258 : unsigned(3 downto 0);
    signal w259 : unsigned(0 downto 0);
    signal w260 : unsigned(3 downto 0);
    signal w261 : unsigned(5 downto 0);
    signal n_gr : unsigned(7 downto 0) := (others => '0');
    signal w262 : unsigned(6 downto 0);
    signal w263 : unsigned(7 downto 0);
    signal n_u : unsigned(13 downto 0) := (others => '0');
    signal w264 : unsigned(12 downto 0);
    signal w265 : unsigned(11 downto 0);
    signal w266 : unsigned(13 downto 0);
    signal n_v : unsigned(13 downto 0) := (others => '0');
    signal w267 : unsigned(12 downto 0);
    signal w268 : unsigned(13 downto 0);
    signal n_xox : unsigned(1 downto 0) := (others => '0');
    signal n_xoxx : unsigned(1 downto 0) := (others => '0');
    signal n_hu : unsigned(5 downto 0) := (others => '0');
    signal w269 : unsigned(0 downto 0);
    signal w270 : unsigned(5 downto 0);
    signal w271 : unsigned(5 downto 0);
    signal w272 : unsigned(0 downto 0);
    signal w273 : unsigned(0 downto 0);
    signal w274 : unsigned(5 downto 0);
    signal n_hu_d1 : unsigned(5 downto 0) := (others => '0');
    signal n_hu_d2 : unsigned(5 downto 0) := (others => '0');
    signal n_hu_d3 : unsigned(5 downto 0) := (others => '0');
    signal n_hu_d4 : unsigned(5 downto 0) := (others => '0');
    signal n_hu_d5 : unsigned(5 downto 0) := (others => '0');
    signal n_hu_d6 : unsigned(5 downto 0) := (others => '0');
    signal n_hu_d7 : unsigned(5 downto 0) := (others => '0');
    signal n_hu_d8 : unsigned(5 downto 0) := (others => '0');
    signal n_hu_d9 : unsigned(5 downto 0) := (others => '0');
    signal n_hu_d10 : unsigned(5 downto 0) := (others => '0');
    signal n_hu_d11 : unsigned(5 downto 0) := (others => '0');
    signal n_hu_d12 : unsigned(5 downto 0) := (others => '0');
    signal n_hu_d13 : unsigned(5 downto 0) := (others => '0');
    signal n_hu_d14 : unsigned(5 downto 0) := (others => '0');
    signal n_gl : unsigned(3 downto 0) := (others => '0');
    signal w275 : unsigned(3 downto 0);
    signal w276 : unsigned(5 downto 0);
    signal w277 : unsigned(5 downto 0);
    signal w278 : unsigned(8 downto 0);
    signal w279 : unsigned(0 downto 0);
    signal w280 : unsigned(3 downto 0);
    signal w281 : unsigned(0 downto 0);
    signal w282 : unsigned(3 downto 0);
    signal n_gl_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_gl_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_gl_d3 : unsigned(3 downto 0) := (others => '0');
    signal n_gl_d4 : unsigned(3 downto 0) := (others => '0');
    signal n_gl_d5 : unsigned(3 downto 0) := (others => '0');
    signal n_gl_d6 : unsigned(3 downto 0) := (others => '0');
    signal n_gl_d7 : unsigned(3 downto 0) := (others => '0');
    signal n_gl_d8 : unsigned(3 downto 0) := (others => '0');
    signal n_gl_d9 : unsigned(3 downto 0) := (others => '0');
    signal n_gl_d10 : unsigned(3 downto 0) := (others => '0');
    signal n_gl_d11 : unsigned(3 downto 0) := (others => '0');
    signal n_gl_d12 : unsigned(3 downto 0) := (others => '0');
    signal n_gl_d13 : unsigned(3 downto 0) := (others => '0');
    signal n_c_u : unsigned(13 downto 0) := (others => '0');
    signal w283 : unsigned(12 downto 0);
    signal w284 : unsigned(1 downto 0);
    signal w285 : unsigned(0 downto 0);
    signal w286 : unsigned(3 downto 0);
    signal w287 : unsigned(2 downto 0);
    signal w288 : unsigned(14 downto 0);
    signal w289 : unsigned(13 downto 0);
    signal n_c_v : unsigned(13 downto 0) := (others => '0');
    signal w290 : unsigned(12 downto 0);
    signal w291 : unsigned(1 downto 0);
    signal w292 : unsigned(0 downto 0);
    signal w293 : unsigned(3 downto 0);
    signal w294 : unsigned(2 downto 0);
    signal w295 : unsigned(14 downto 0);
    signal w296 : unsigned(13 downto 0);
    signal n_c_cu : unsigned(12 downto 0) := (others => '0');
    signal w297 : unsigned(11 downto 0);
    signal w298 : unsigned(1 downto 0);
    signal w299 : unsigned(0 downto 0);
    signal w300 : unsigned(4 downto 0);
    signal w301 : unsigned(3 downto 0);
    signal w302 : unsigned(13 downto 0);
    signal w303 : unsigned(12 downto 0);
    signal n_c_cv : unsigned(11 downto 0) := (others => '0');
    signal w304 : unsigned(10 downto 0);
    signal w305 : unsigned(2 downto 0);
    signal w306 : unsigned(0 downto 0);
    signal w307 : unsigned(4 downto 0);
    signal w308 : unsigned(4 downto 0);
    signal w309 : unsigned(12 downto 0);
    signal w310 : unsigned(11 downto 0);
    signal n_c_ve : unsigned(5 downto 0) := (others => '0');
    signal w311 : unsigned(11 downto 0);
    signal w312 : unsigned(5 downto 0);
    signal w313 : unsigned(5 downto 0);
    signal w314 : unsigned(0 downto 0);
    signal w315 : unsigned(0 downto 0);
    signal w316 : unsigned(6 downto 0);
    signal w317 : unsigned(5 downto 0);
    signal w318 : unsigned(5 downto 0);
    signal n_c_vo : unsigned(5 downto 0) := (others => '0');
    signal w319 : unsigned(5 downto 0);
    signal w320 : unsigned(5 downto 0);
    signal n_c_vf : unsigned(4 downto 0) := (others => '0');
    signal w321 : unsigned(0 downto 0);
    signal w322 : unsigned(6 downto 0);
    signal w323 : unsigned(6 downto 0);
    signal w324 : unsigned(0 downto 0);
    signal w325 : unsigned(3 downto 0);
    signal w326 : unsigned(3 downto 0);
    signal w327 : unsigned(0 downto 0);
    signal w328 : unsigned(3 downto 0);
    signal w329 : unsigned(0 downto 0);
    signal w330 : unsigned(4 downto 0);
    signal n_c_vf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_ue : unsigned(5 downto 0) := (others => '0');
    signal w331 : unsigned(11 downto 0);
    signal w332 : unsigned(5 downto 0);
    signal w333 : unsigned(5 downto 0);
    signal w334 : unsigned(0 downto 0);
    signal w335 : unsigned(0 downto 0);
    signal w336 : unsigned(6 downto 0);
    signal w337 : unsigned(5 downto 0);
    signal w338 : unsigned(5 downto 0);
    signal n_c_uo : unsigned(5 downto 0) := (others => '0');
    signal w339 : unsigned(5 downto 0);
    signal w340 : unsigned(5 downto 0);
    signal n_c_uf : unsigned(4 downto 0) := (others => '0');
    signal w341 : unsigned(0 downto 0);
    signal w342 : unsigned(6 downto 0);
    signal w343 : unsigned(6 downto 0);
    signal w344 : unsigned(0 downto 0);
    signal w345 : unsigned(3 downto 0);
    signal w346 : unsigned(3 downto 0);
    signal w347 : unsigned(0 downto 0);
    signal w348 : unsigned(3 downto 0);
    signal w349 : unsigned(0 downto 0);
    signal w350 : unsigned(4 downto 0);
    signal n_c_uf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qe : unsigned(3 downto 0) := (others => '0');
    signal w351 : unsigned(9 downto 0);
    signal w352 : unsigned(3 downto 0);
    signal w353 : unsigned(3 downto 0);
    signal w354 : unsigned(0 downto 0);
    signal w355 : unsigned(0 downto 0);
    signal w356 : unsigned(4 downto 0);
    signal w357 : unsigned(3 downto 0);
    signal w358 : unsigned(3 downto 0);
    signal n_c_qo : unsigned(3 downto 0) := (others => '0');
    signal w359 : unsigned(3 downto 0);
    signal w360 : unsigned(3 downto 0);
    signal n_c_qf : unsigned(4 downto 0) := (others => '0');
    signal w361 : unsigned(0 downto 0);
    signal w362 : unsigned(4 downto 0);
    signal w363 : unsigned(4 downto 0);
    signal w364 : unsigned(0 downto 0);
    signal w365 : unsigned(3 downto 0);
    signal w366 : unsigned(3 downto 0);
    signal w367 : unsigned(0 downto 0);
    signal w368 : unsigned(3 downto 0);
    signal w369 : unsigned(0 downto 0);
    signal w370 : unsigned(4 downto 0);
    signal n_c_qf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pe : unsigned(4 downto 0) := (others => '0');
    signal w371 : unsigned(10 downto 0);
    signal w372 : unsigned(4 downto 0);
    signal w373 : unsigned(4 downto 0);
    signal w374 : unsigned(0 downto 0);
    signal w375 : unsigned(0 downto 0);
    signal w376 : unsigned(5 downto 0);
    signal w377 : unsigned(4 downto 0);
    signal w378 : unsigned(4 downto 0);
    signal n_c_po : unsigned(4 downto 0) := (others => '0');
    signal w379 : unsigned(4 downto 0);
    signal w380 : unsigned(4 downto 0);
    signal n_c_pf : unsigned(4 downto 0) := (others => '0');
    signal w381 : unsigned(0 downto 0);
    signal w382 : unsigned(5 downto 0);
    signal w383 : unsigned(5 downto 0);
    signal w384 : unsigned(0 downto 0);
    signal w385 : unsigned(3 downto 0);
    signal w386 : unsigned(3 downto 0);
    signal w387 : unsigned(0 downto 0);
    signal w388 : unsigned(3 downto 0);
    signal w389 : unsigned(0 downto 0);
    signal w390 : unsigned(4 downto 0);
    signal n_c_pf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_xoxxx : unsigned(1 downto 0) := (others => '0');
    signal n_st00 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st01 : unsigned(3 downto 0) := (others => '0');
    signal n_st10 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st11 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00 : unsigned(3 downto 0) := (others => '0');
    signal w391 : unsigned(0 downto 0);
    signal n_sc00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc01 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc11 : unsigned(3 downto 0) := (others => '0');
    signal n_l_yd0 : unsigned(4 downto 0) := (others => '0');
    signal w392 : unsigned(4 downto 0);
    signal n_l_yd1 : unsigned(4 downto 0) := (others => '0');
    signal w393 : unsigned(4 downto 0);
    signal n_l_cd0 : unsigned(4 downto 0) := (others => '0');
    signal w394 : unsigned(4 downto 0);
    signal n_l_cd1 : unsigned(4 downto 0) := (others => '0');
    signal w395 : unsigned(4 downto 0);
    signal n_l_ym0 : unsigned(8 downto 0) := (others => '0');
    signal w396 : unsigned(9 downto 0);
    signal w397 : unsigned(8 downto 0);
    signal n_l_ym1 : unsigned(8 downto 0) := (others => '0');
    signal w398 : unsigned(9 downto 0);
    signal w399 : unsigned(8 downto 0);
    signal n_l_cm0 : unsigned(8 downto 0) := (others => '0');
    signal w400 : unsigned(9 downto 0);
    signal w401 : unsigned(8 downto 0);
    signal n_l_cm1 : unsigned(8 downto 0) := (others => '0');
    signal w402 : unsigned(9 downto 0);
    signal w403 : unsigned(8 downto 0);
    signal n_l_yh0 : unsigned(7 downto 0) := (others => '0');
    signal w404 : unsigned(7 downto 0);
    signal w405 : unsigned(9 downto 0);
    signal w406 : unsigned(7 downto 0);
    signal n_l_yh0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh1 : unsigned(7 downto 0) := (others => '0');
    signal w407 : unsigned(7 downto 0);
    signal w408 : unsigned(9 downto 0);
    signal w409 : unsigned(7 downto 0);
    signal n_l_ch0 : unsigned(7 downto 0) := (others => '0');
    signal w410 : unsigned(7 downto 0);
    signal w411 : unsigned(9 downto 0);
    signal w412 : unsigned(7 downto 0);
    signal n_l_ch0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch1 : unsigned(7 downto 0) := (others => '0');
    signal w413 : unsigned(7 downto 0);
    signal w414 : unsigned(9 downto 0);
    signal w415 : unsigned(7 downto 0);
    signal n_l_ye : unsigned(8 downto 0) := (others => '0');
    signal w416 : unsigned(8 downto 0);
    signal n_l_ce : unsigned(8 downto 0) := (others => '0');
    signal w417 : unsigned(8 downto 0);
    signal n_l_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w418 : unsigned(2 downto 0);
    signal w419 : unsigned(11 downto 0);
    signal n_l_yg_1 : unsigned(10 downto 0) := (others => '0');
    signal w420 : unsigned(1 downto 0);
    signal w421 : unsigned(10 downto 0);
    signal n_l_cg_0 : unsigned(11 downto 0) := (others => '0');
    signal w422 : unsigned(2 downto 0);
    signal w423 : unsigned(11 downto 0);
    signal n_l_cg_1 : unsigned(10 downto 0) := (others => '0');
    signal w424 : unsigned(1 downto 0);
    signal w425 : unsigned(10 downto 0);
    signal n_l_yg : unsigned(8 downto 0) := (others => '0');
    signal w426 : unsigned(13 downto 0);
    signal w427 : unsigned(13 downto 0);
    signal w428 : unsigned(8 downto 0);
    signal n_l_cg : unsigned(8 downto 0) := (others => '0');
    signal w429 : unsigned(13 downto 0);
    signal w430 : unsigned(13 downto 0);
    signal w431 : unsigned(8 downto 0);
    signal n_l_y : unsigned(7 downto 0) := (others => '0');
    signal w432 : unsigned(9 downto 0);
    signal w433 : unsigned(7 downto 0);
    signal n_l_c : unsigned(7 downto 0) := (others => '0');
    signal w434 : unsigned(9 downto 0);
    signal w435 : unsigned(7 downto 0);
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
    signal w436 : unsigned(3 downto 0);
    signal w437 : unsigned(4 downto 0);
    signal w438 : unsigned(0 downto 0);
    signal w439 : unsigned(0 downto 0);
    signal w440 : unsigned(0 downto 0);
    signal w441 : unsigned(3 downto 0);
    signal w442 : unsigned(3 downto 0);
    signal w443 : unsigned(0 downto 0);
    signal w444 : unsigned(0 downto 0);
    signal w445 : unsigned(0 downto 0);
    signal w446 : unsigned(0 downto 0);
    signal w447 : unsigned(3 downto 0);
    signal n_my : unsigned(8 downto 0) := (others => '0');
    signal w448 : unsigned(7 downto 0);
    signal w449 : unsigned(8 downto 0);
    signal n_mc : unsigned(8 downto 0) := (others => '0');
    signal w450 : unsigned(6 downto 0);
    signal w451 : unsigned(7 downto 0);
    signal w452 : unsigned(7 downto 0);
    signal w453 : unsigned(0 downto 0);
    signal w454 : unsigned(6 downto 0);
    signal w455 : unsigned(7 downto 0);
    signal w456 : unsigned(8 downto 0);
    signal n_ix : unsigned(4 downto 0) := (others => '0');
    signal w457 : unsigned(4 downto 0);
    signal w458 : unsigned(0 downto 0);
    signal w459 : unsigned(4 downto 0);
    signal w460 : unsigned(4 downto 0);
    signal n_ix_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_mm_0 : unsigned(12 downto 0) := (others => '0');
    signal w461 : unsigned(12 downto 0);
    signal n_mc2_0 : unsigned(12 downto 0) := (others => '0');
    signal w462 : unsigned(12 downto 0);
    signal n_rd : unsigned(5 downto 0) := (others => '0');
    signal w463 : unsigned(5 downto 0);
    signal n_gb : unsigned(4 downto 0) := (others => '0');
    signal w464 : unsigned(4 downto 0);
    signal n_rl : unsigned(5 downto 0) := (others => '0');
    signal w465 : unsigned(5 downto 0);
    signal n_y1 : unsigned(7 downto 0) := (others => '0');
    signal w466 : unsigned(7 downto 0);
    signal w467 : unsigned(8 downto 0);
    signal w468 : unsigned(9 downto 0);
    signal w469 : unsigned(7 downto 0);
    signal n_y1_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_k1 : unsigned(7 downto 0) := (others => '0');
    signal w470 : unsigned(7 downto 0);
    signal w471 : unsigned(0 downto 0);
    signal w472 : unsigned(6 downto 0);
    signal w473 : unsigned(7 downto 0);
    signal w474 : unsigned(8 downto 0);
    signal w475 : unsigned(9 downto 0);
    signal w476 : unsigned(7 downto 0);
    signal n_k1_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_am : unsigned(5 downto 0) := (others => '0');
    signal w477 : unsigned(5 downto 0);
    signal n_dd : unsigned(5 downto 0) := (others => '0');
    signal w478 : unsigned(0 downto 0);
    signal w479 : unsigned(5 downto 0);
    signal w480 : unsigned(0 downto 0);
    signal w481 : unsigned(0 downto 0);
    signal w482 : unsigned(0 downto 0);
    signal w483 : unsigned(0 downto 0);
    signal w484 : unsigned(5 downto 0);
    signal w485 : unsigned(5 downto 0);
    signal n_l1 : unsigned(7 downto 0) := (others => '0');
    signal w486 : unsigned(6 downto 0);
    signal w487 : unsigned(7 downto 0);
    signal n_am2 : unsigned(5 downto 0) := (others => '0');
    signal w488 : unsigned(5 downto 0);
    signal n_fr : unsigned(8 downto 0) := (others => '0');
    signal w489 : unsigned(8 downto 0);
    signal w490 : unsigned(0 downto 0);
    signal w491 : unsigned(0 downto 0);
    signal w492 : unsigned(0 downto 0);
    signal w493 : unsigned(0 downto 0);
    signal w494 : unsigned(0 downto 0);
    signal w495 : unsigned(8 downto 0);
    signal n_tc_0 : unsigned(9 downto 0) := (others => '0');
    signal w496 : unsigned(5 downto 0);
    signal w497 : unsigned(5 downto 0);
    signal w498 : unsigned(3 downto 0);
    signal w499 : unsigned(9 downto 0);
    signal n_tc_1 : unsigned(7 downto 0) := (others => '0');
    signal w500 : unsigned(1 downto 0);
    signal w501 : unsigned(7 downto 0);
    signal n_g : unsigned(8 downto 0) := (others => '0');
    signal w502 : unsigned(7 downto 0);
    signal w503 : unsigned(8 downto 0);
    signal n_g_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_l2 : unsigned(7 downto 0) := (others => '0');
    signal w504 : unsigned(4 downto 0);
    signal w505 : unsigned(4 downto 0);
    signal w506 : unsigned(7 downto 0);
    signal w507 : unsigned(0 downto 0);
    signal w508 : unsigned(7 downto 0);
    signal n_k2 : unsigned(7 downto 0) := (others => '0');
    signal w509 : unsigned(7 downto 0);
    signal w510 : unsigned(8 downto 0);
    signal w511 : unsigned(0 downto 0);
    signal w512 : unsigned(7 downto 0);
    signal n_tc : unsigned(9 downto 0) := (others => '0');
    signal w513 : unsigned(11 downto 0);
    signal w514 : unsigned(11 downto 0);
    signal w515 : unsigned(9 downto 0);
    signal n_tc_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_tc_d2 : unsigned(9 downto 0) := (others => '0');
    signal n_ls_0 : unsigned(11 downto 0) := (others => '0');
    signal w516 : unsigned(11 downto 0);
    signal n_sh_y_0 : unsigned(11 downto 0) := (others => '0');
    signal w517 : unsigned(7 downto 0);
    signal w518 : unsigned(3 downto 0);
    signal w519 : unsigned(11 downto 0);
    signal n_sh_y_1 : unsigned(11 downto 0) := (others => '0');
    signal w520 : unsigned(3 downto 0);
    signal w521 : unsigned(11 downto 0);
    signal n_s : unsigned(7 downto 0) := (others => '0');
    signal w522 : unsigned(0 downto 0);
    signal w523 : unsigned(9 downto 0);
    signal w524 : unsigned(1 downto 0);
    signal w525 : unsigned(0 downto 0);
    signal w526 : unsigned(7 downto 0);
    signal n_sh_y : unsigned(8 downto 0) := (others => '0');
    signal w527 : unsigned(15 downto 0);
    signal w528 : unsigned(15 downto 0);
    signal w529 : unsigned(8 downto 0);
    signal n_sh_c_0 : unsigned(11 downto 0) := (others => '0');
    signal w530 : unsigned(7 downto 0);
    signal w531 : unsigned(5 downto 0);
    signal w532 : unsigned(3 downto 0);
    signal w533 : unsigned(11 downto 0);
    signal n_sh_c_1 : unsigned(9 downto 0) := (others => '0');
    signal w534 : unsigned(1 downto 0);
    signal w535 : unsigned(9 downto 0);
    signal n_ys : unsigned(7 downto 0) := (others => '0');
    signal w536 : unsigned(0 downto 0);
    signal w537 : unsigned(9 downto 0);
    signal w538 : unsigned(1 downto 0);
    signal w539 : unsigned(0 downto 0);
    signal w540 : unsigned(7 downto 0);
    signal n_ys_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_ys_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_ys_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_ys_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_c : unsigned(7 downto 0) := (others => '0');
    signal w541 : unsigned(13 downto 0);
    signal w542 : unsigned(13 downto 0);
    signal w543 : unsigned(7 downto 0);
    signal n_ks : unsigned(7 downto 0) := (others => '0');
    signal w544 : unsigned(7 downto 0);
    signal w545 : unsigned(8 downto 0);
    signal w546 : unsigned(0 downto 0);
    signal w547 : unsigned(7 downto 0);
    signal n_ks_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_ks_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_ks_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_ks_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_z_a : unsigned(8 downto 0) := (others => '0');
    signal w548 : unsigned(8 downto 0);
    signal n_z_ca : unsigned(8 downto 0) := (others => '0');
    signal w549 : unsigned(8 downto 0);
    signal n_z_s : unsigned(9 downto 0) := (others => '0');
    signal w550 : unsigned(8 downto 0);
    signal w551 : unsigned(9 downto 0);
    signal n_z_c : unsigned(7 downto 0) := (others => '0');
    signal w552 : unsigned(8 downto 0);
    signal w553 : unsigned(9 downto 0);
    signal w554 : unsigned(7 downto 0);
    signal n_z_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_3 : unsigned(11 downto 0) := (others => '0');
    signal w555 : unsigned(10 downto 0);
    signal w556 : unsigned(11 downto 0);
    signal n_z_0 : unsigned(8 downto 0) := (others => '0');
    signal w557 : unsigned(8 downto 0);
    signal n_xoxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_oy : unsigned(9 downto 0) := (others => '0');
    signal w558 : unsigned(12 downto 0);
    signal w559 : unsigned(12 downto 0);
    signal w560 : unsigned(9 downto 0);
    signal w561 : unsigned(12 downto 0);
    signal w562 : unsigned(9 downto 0);
    signal w563 : unsigned(0 downto 0);
    signal w564 : unsigned(6 downto 0);
    signal w565 : unsigned(9 downto 0);
    signal n_ou : unsigned(9 downto 0) := (others => '0');
    signal w566 : unsigned(0 downto 0);
    signal w567 : unsigned(7 downto 0);
    signal w568 : unsigned(0 downto 0);
    signal w569 : unsigned(0 downto 0);
    signal w570 : unsigned(6 downto 0);
    signal w571 : unsigned(0 downto 0);
    signal w572 : unsigned(0 downto 0);
    signal w573 : unsigned(9 downto 0);
    signal w574 : unsigned(9 downto 0);
    signal w575 : unsigned(9 downto 0);
    signal n_ov : unsigned(9 downto 0) := (others => '0');
    signal w576 : unsigned(7 downto 0);
    signal w577 : unsigned(0 downto 0);
    signal w578 : unsigned(0 downto 0);
    signal w579 : unsigned(6 downto 0);
    signal w580 : unsigned(0 downto 0);
    signal w581 : unsigned(0 downto 0);
    signal w582 : unsigned(9 downto 0);
    signal w583 : unsigned(9 downto 0);
    signal w584 : unsigned(9 downto 0);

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
    o_c_in <= c_ow and c_ir(4) and c_ir(0);
    o_v_in <= c_ow and c_ir(3) and c_ir(2);
    o_dx <= c_ow and c_ir(4) and c_ir(1);
    o_tb_a <= c_ow and c_ir(5) and c_ir(0);
    o_tb_d <= c_ow and c_ir(4) and c_ir(2);
    o_vy <= c_ow and c_ir(5) and c_ir(1);
    o_hf <= c_ow and c_ir(6) and c_ir(0);
    o_hb <= c_ow and c_ir(4) and c_ir(3);
    o_hr <= c_ow and c_ir(5) and c_ir(2);
    o_ty <= c_ow and c_ir(6) and c_ir(1);
    o_go <= c_ow and c_ir(7) and c_ir(0);
    o_kl <= c_ow and c_ir(5) and c_ir(3);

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

    s_s7(0) <= registers_in(6)(0) when rising_edge(clk);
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
    n_cc <= r_c0_0(15 downto 0);
    w70 <= n_xr(23 downto 9);
    w71 <= f_zx(w70, 17) - f_sx(n_cc, 17);
    w72 <= w71(15 downto 0);
    with n_tn select w73 <= "00" when "000", "11" when "001", "01" when "010", "00" when "011", "11" when "100", "00" when "101", "00" when "110", "11" when "111", (others => '0') when others;
    w74 <= n_d0(14 downto 11);
    w75 <= n_d0(15 downto 15);
    w76 <= w75 & w75 & w75 & w75;
    w77 <= w74 xor w76;
    w78 <= "0";
    w79 <= "1" when w77 = f_zx(w78, 4) else "0";
    w80 <= not w79;
    w81 <= n_d0(11 downto 0);
    w82 <= w81(11 downto 2);
    w83 <= n_sz(0 downto 0);
    w84 <= "0";
    w85 <= w82 when w83(0) = '1' else f_zx(w84, 10);
    w86 <= f_sx(w85, 12);
    w87 <= n_sz(1 downto 1);
    w88 <= w86 xor (11 downto 0 => w87(0));
    w89 <= n_sz(1 downto 1);
    w90 <= (f_sx(w81, 13) & "1") + (f_sx(w88, 13) & w89);
    w91 <= w90(13 downto 1);
    w92 <= w91(12 downto 1);
    n_vv <= r_v0_6(9 downto 0);
    w93 <= "0";
    w94 <= n_u1(11 downto 11);
    w95 <= n_u1 xor (11 downto 0 => w94(0));
    w96 <= w95(10 downto 0);
    w97 <= n_far & w96;
    w98 <= w97(11 downto 9);
    w99 <= "0" when w98 = 0 else "1";
    w100 <= (others => '0') when w93(0) = '1' else (others => '1') when w99(0) = '1' else f_zx(w97, 9);
    w101 <= n_vv(9 downto 9);
    w102 <= n_vv xor (9 downto 0 => w101(0));
    w103 <= w102(8 downto 0);
    w104 <= f_sqr(n_um, 0, 3, 14);
    w105 <= f_sqr(n_um, 4, 8, 10);
    w106 <= f_sqr(n_vm, 0, 3, 14);
    w107 <= f_sqr(n_vm, 4, 8, 10);
    w108 <= n_uq_1 & "00000000";
    w109 <= f_zx(n_uq_0, 18) + w108;
    w110 <= w109(17 downto 7);
    w111 <= n_vq_1 & "00000000";
    w112 <= f_zx(n_vq_0, 18) + w111;
    w113 <= w112(17 downto 7);
    w114 <= "0";
    w115 <= f_zx(n_uq, 12) + f_zx(n_vq, 12);
    w116 <= w115(11 downto 11);
    w117 <= "0" when w116 = 0 else "1";
    w118 <= (others => '0') when w114(0) = '1' else (others => '1') when w117(0) = '1' else f_zx(w115, 11);
    w119 <= n_zz(10 downto 3);
    w120 <= n_kv(6 downto 0);
    w121 <= n_zz_d2(2 downto 0);
    w122 <= f_row(w120, '0', w121, '0', 10);
    w123 <= n_kv_d1(15 downto 7);
    w124 <= w123 & "000";
    w125 <= n_km_0(9 downto 4);
    w126 <= f_zx(w124, 13) - f_zx(w125, 13);
    w127 <= w126(12 downto 2);
    n_vw <= r_v0_6(9 downto 0);
    w128 <= n_aa(9 downto 0);
    w129 <= n_u1_d8(9 downto 0);
    w130 <= w129(3 downto 0);
    w131 <= f_row(w128, '0', w130, '0', 14);
    w132 <= w129(7 downto 4);
    w133 <= f_row(w128, '0', w132, '0', 14);
    w134 <= w129(9 downto 8);
    w135 <= f_row(w128, '0', w134, '1', 12);
    w136 <= n_vw(3 downto 0);
    w137 <= f_row(w128, '0', w136, '0', 14);
    w138 <= n_vw(7 downto 4);
    w139 <= f_row(w128, '0', w138, '0', 14);
    w140 <= n_vw(9 downto 8);
    w141 <= f_row(w128, '0', w140, '1', 12);
    w142 <= n_au_1 & "0000";
    w143 <= f_zx(n_au_0, 18) + w142;
    w144 <= n_av_1 & "0000";
    w145 <= f_zx(n_av_0, 18) + w144;
    w146 <= "0";
    w147 <= f_zx(n_ff(15 downto 3), 12);
    w148 <= n_xo(0 downto 0);
    w149 <= w148 xor s_lp;
    w150 <= w149 & s_lp;
    w151 <= f_zx(w147, 13) + f_zx(w150, 13);
    w152 <= w151(12 downto 2);
    w153 <= w152(10 downto 8);
    w154 <= "0" when w153 = 0 else "1";
    w155 <= (others => '0') when w146(0) = '1' else (others => '1') when w154(0) = '1' else f_zx(w152, 8);
    w156 <= n_au_2_d1 & "00000000";
    w157 <= f_zx(n_au_s45, 20) + w156;
    w158 <= w157(19 downto 8);
    w159 <= n_av_2_d1 & "00000000";
    w160 <= f_zx(n_av_s52, 20) + w159;
    w161 <= w160(19 downto 8);
    w162 <= n_au(9 downto 0);
    w163 <= n_av(9 downto 0);
    w164 <= n_fi(7 downto 1);
    w165 <= n_xo_d1(0 downto 0);
    w166 <= n_fi(0 downto 0);
    w167 <= w165 when s_s10(0) = '1' else w166;
    w168 <= w164 & w167;
    w169 <= f_zx(n_ff_d2(15 downto 6), 9);
    w170 <= w169(8 downto 1);
    w171 <= n_xo_d2(0 downto 0);
    w172 <= f_zx(w170, 9) when w171(0) = '1' else w169;
    w173 <= w169(8 downto 1);
    w174 <= "0";
    w175 <= w173 when w171(0) = '1' else f_zx(w174, 8);
    w176 <= f_zx(w169, 10) + f_zx(w175, 10);
    w177 <= n_su(13 downto 3);
    w178 <= n_tb(15 downto 6);
    w179 <= w178(3 downto 0);
    w180 <= f_row(w177, '1', w179, '0', 15);
    w181 <= w178(7 downto 4);
    w182 <= f_row(w177, '1', w181, '0', 15);
    w183 <= w178(9 downto 8);
    w184 <= f_row(w177, '1', w183, '1', 12);
    w185 <= n_sv(13 downto 3);
    w186 <= w178(3 downto 0);
    w187 <= f_row(w185, '1', w186, '0', 15);
    w188 <= w178(7 downto 4);
    w189 <= f_row(w185, '1', w188, '0', 15);
    w190 <= w178(9 downto 8);
    w191 <= f_row(w185, '1', w190, '1', 12);
    w192 <= w178(9 downto 5);
    w193 <= w192(4 downto 4);
    w194 <= w192(3 downto 3);
    w195 <= n_xo_d3(0 downto 0);
    w196 <= w194 and w195;
    w197 <= w193 xor w196;
    w198 <= w192(3 downto 3);
    w199 <= w198 xor w195;
    w200 <= w192(2 downto 0);
    w201 <= w197 & w199 & w200;
    w202 <= n_sv(13 downto 7);
    w203 <= w202(4 downto 0);
    w204 <= f_zx(w201, 6) + f_zx(w203, 6);
    w205 <= w204(4 downto 0);
    w206 <= n_su(13 downto 5);
    w207 <= f_sx(w206, 11) + f_zx(n_fx, 11);
    w208 <= n_sv(13 downto 5);
    w209 <= f_sx(w208, 11) + f_zx(n_fy, 11);
    w210 <= n_su(13 downto 5);
    w211 <= n_sv(13 downto 5);
    w212 <= f_sx(w210, 10) + f_sx(w211, 10);
    w213 <= n_mvx_1 & "0000";
    w214 <= f_sx(n_mvx_0, 19) + w213;
    w215 <= n_mvy_1 & "0000";
    w216 <= f_sx(n_mvy_0, 19) + w215;
    w217 <= "0";
    w218 <= f_zx(n_ff_d4(15 downto 2), 13);
    w219 <= w218(12 downto 10);
    w220 <= "0" when w219 = 0 else "1";
    w221 <= (others => '0') when w217(0) = '1' else (others => '1') when w220(0) = '1' else f_zx(w218, 10);
    w222 <= "0" when n_ex(10 downto 5) = 0 or n_ex(10 downto 5) = 63 else "1";
    w223 <= f_sx(n_ex, 6) when w222 = "0" else n_ex(10) & (4 downto 0 => not n_ex(10));
    w224 <= w223(5 downto 5);
    w225 <= w223 xor (5 downto 0 => w224(0));
    w226 <= w225(4 downto 0);
    w227 <= "0" when n_ey(10 downto 5) = 0 or n_ey(10 downto 5) = 63 else "1";
    w228 <= f_sx(n_ey, 6) when w227 = "0" else n_ey(10) & (4 downto 0 => not n_ey(10));
    w229 <= w228(5 downto 5);
    w230 <= w228 xor (5 downto 0 => w229(0));
    w231 <= w230(4 downto 0);
    w232 <= f_zx(n_ff_d4(15 downto 5), 10);
    w233 <= f_sx(n_bs, 12) - f_zx(w232, 12);
    w234 <= w233(11 downto 11);
    w235 <= w233(10 downto 5);
    w236 <= "0" when w235 = 0 else "1";
    w237 <= (others => '0') when w234(0) = '1' else (others => '1') when w236(0) = '1' else f_sx(w233, 5);
    w238 <= n_mvx_2_d1 & "00000000";
    w239 <= f_sx(n_mvx_s60, 21) + f_sx(w238, 21);
    w240 <= f_sx(w239(20 downto 7), 13);
    w241 <= n_mvy_2_d1 & "00000000";
    w242 <= f_sx(n_mvy_s65, 21) + f_sx(w241, 21);
    w243 <= f_sx(w242(20 downto 7), 13);
    w244 <= not s_sdv;
    w245 <= not s_s7;
    w246 <= w244 and w245;
    with n_exm select w247 <= "000000" when "00000", "000000" when "00001", "000000" when "00010", "000001" when "00011", "000001" when "00100", "000010" when "00101", "000011" when "00110", "000100" when "00111", "000101" when "01000", "000110" when "01001", "000111" when "01010", "001000" when "01011", "001010" when "01100", "001011" when "01101", "001101" when "01110", "001111" when "01111", "010001" when "10000", "010011" when "10001", "010101" when "10010", "011000" when "10011", "011010" when "10100", "011101" when "10101", "100000" when "10110", "100011" when "10111", "100110" when "11000", "101001" when "11001", "101100" when "11010", "101111" when "11011", "101111" when "11100", "101111" when "11101", "101111" when "11110", "101111" when "11111", (others => '0') when others;
    with n_eym select w248 <= "000000" when "00000", "000000" when "00001", "000000" when "00010", "000001" when "00011", "000001" when "00100", "000010" when "00101", "000011" when "00110", "000100" when "00111", "000101" when "01000", "000110" when "01001", "000111" when "01010", "001000" when "01011", "001010" when "01100", "001011" when "01101", "001101" when "01110", "001111" when "01111", "010001" when "10000", "010011" when "10001", "010101" when "10010", "011000" when "10011", "011010" when "10100", "011101" when "10101", "100000" when "10110", "100011" when "10111", "100110" when "11000", "101001" when "11001", "101100" when "11010", "101111" when "11011", "101111" when "11100", "101111" when "11101", "101111" when "11110", "101111" when "11111", (others => '0') when others;
    w249 <= n_mvy(11 downto 0);
    w250 <= w249 & "0";
    w251 <= w250 when n_hd7(0) = '1' else f_sx(w249, 13);
    w252 <= "0";
    w253 <= w249(11 downto 2);
    w254 <= f_zx(w252, 10) when s_s7(0) = '1' else w253;
    w255 <= w254 xor (9 downto 0 => n_hd7(0));
    w256 <= (f_sx(w251, 14) & "1") + (f_sx(w255, 14) & n_hd7);
    w257 <= w256(14 downto 1);
    w258 <= n_ph_d2(3 downto 0);
    w259 <= n_ph_d2(4 downto 4);
    w260 <= w258 xor (3 downto 0 => w259(0));
    with w260 select w261 <= "011111" when "0000", "011110" when "0001", "011011" when "0010", "011000" when "0011", "010100" when "0100", "001111" when "0101", "001001" when "0110", "000011" when "0111", "111101" when "1000", "110111" when "1001", "110001" when "1010", "101100" when "1011", "101000" when "1100", "100101" when "1101", "100010" when "1110", "100001" when "1111", (others => '0') when others;
    w262 <= n_g2y & "0";
    w263 <= f_zx(n_g2x, 8) + f_zx(w262, 8);
    w264 <= n_up(24 downto 12);
    w265 <= n_mvx_d1(11 downto 0);
    w266 <= f_sx(w264, 14) - f_sx(w265, 14);
    w267 <= p_vy(14 downto 2);
    w268 <= f_sx(w267, 14) - n_mvz;
    w269 <= n_xo_d7(0 downto 0);
    w270 <= p_hb when w269(0) = '1' else p_hr;
    w271 <= n_co when s_s9(0) = '1' else w270;
    w272 <= n_zc_d2(9 downto 9);
    w273 <= "0";
    w274 <= w271 when w272(0) = '1' else f_zx(w273, 6);
    w275 <= "1000";
    w276 <= "100010";
    w277 <= f_zx(w275, 6) when w269(0) = '1' else w276;
    w278 <= f_zx(w277, 9) - f_zx(n_gr, 9);
    w279 <= w278(8 downto 8);
    w280 <= w278(7 downto 4);
    w281 <= "0" when w280 = 0 else "1";
    w282 <= (others => '0') when w279(0) = '1' else (others => '1') when w281(0) = '1' else f_sx(w278, 4);
    w283 <= n_u(12 downto 0);
    w284 <= "11";
    w285 <= n_xox(0 downto 0);
    w286 <= "1100";
    w287 <= f_zx(w284, 3) when w285(0) = '1' else f_sx(w286, 3);
    w288 <= (f_sx(w283, 14) & "1") + (f_sx(w287, 14) & w285);
    w289 <= w288(14 downto 1);
    w290 <= n_v(12 downto 0);
    w291 <= "11";
    w292 <= w285 xor s_lp;
    w293 <= "1100";
    w294 <= f_zx(w291, 3) when w292(0) = '1' else f_sx(w293, 3);
    w295 <= (f_sx(w290, 14) & "1") + (f_sx(w294, 14) & w292);
    w296 <= w295(14 downto 1);
    w297 <= w283(12 downto 1);
    w298 <= "11";
    w299 <= n_xoxx(1 downto 1);
    w300 <= "11000";
    w301 <= f_sx(w298, 4) when w299(0) = '1' else f_sx(w300, 4);
    w302 <= (f_sx(w297, 13) & "1") + (f_sx(w301, 13) & w299);
    w303 <= w302(13 downto 1);
    w304 <= w290(12 downto 2);
    w305 <= "101";
    w306 <= w299 xor s_lp;
    w307 <= "10110";
    w308 <= f_sx(w305, 5) when w306(0) = '1' else w307;
    w309 <= (f_sx(w304, 12) & "1") + (f_sx(w308, 12) & w306);
    w310 <= w309(12 downto 1);
    w311 <= n_c_v(11 downto 0);
    w312 <= w311(10 downto 5);
    w313 <= not w312;
    w314 <= w311(11 downto 11);
    w315 <= w311(4 downto 4);
    w316 <= f_zx(w312, 7) + f_zx(w315, 7);
    w317 <= w316(5 downto 0);
    w318 <= w313 when w314(0) = '1' else w317;
    w319 <= not w317;
    w320 <= w319 when w314(0) = '1' else w312;
    w321 <= "0";
    w322 <= w311(10 downto 4);
    w323 <= "1111111";
    w324 <= "1" when w322 = w323 else "0";
    w325 <= w311(3 downto 0);
    w326 <= f_zx(w321, 4) when w324(0) = '1' else w325;
    w327 <= w315 xor w314;
    w328 <= w326 xor (3 downto 0 => w327(0));
    w329 <= "1";
    w330 <= w328 & w329;
    w331 <= n_c_u(11 downto 0);
    w332 <= w331(10 downto 5);
    w333 <= not w332;
    w334 <= w331(11 downto 11);
    w335 <= w331(4 downto 4);
    w336 <= f_zx(w332, 7) + f_zx(w335, 7);
    w337 <= w336(5 downto 0);
    w338 <= w333 when w334(0) = '1' else w337;
    w339 <= not w337;
    w340 <= w339 when w334(0) = '1' else w332;
    w341 <= "0";
    w342 <= w331(10 downto 4);
    w343 <= "1111111";
    w344 <= "1" when w342 = w343 else "0";
    w345 <= w331(3 downto 0);
    w346 <= f_zx(w341, 4) when w344(0) = '1' else w345;
    w347 <= w335 xor w334;
    w348 <= w346 xor (3 downto 0 => w347(0));
    w349 <= "1";
    w350 <= w348 & w349;
    w351 <= n_c_cv(9 downto 0);
    w352 <= w351(8 downto 5);
    w353 <= not w352;
    w354 <= w351(9 downto 9);
    w355 <= w351(4 downto 4);
    w356 <= f_zx(w352, 5) + f_zx(w355, 5);
    w357 <= w356(3 downto 0);
    w358 <= w353 when w354(0) = '1' else w357;
    w359 <= not w357;
    w360 <= w359 when w354(0) = '1' else w352;
    w361 <= "0";
    w362 <= w351(8 downto 4);
    w363 <= "11111";
    w364 <= "1" when w362 = w363 else "0";
    w365 <= w351(3 downto 0);
    w366 <= f_zx(w361, 4) when w364(0) = '1' else w365;
    w367 <= w355 xor w354;
    w368 <= w366 xor (3 downto 0 => w367(0));
    w369 <= "1";
    w370 <= w368 & w369;
    w371 <= n_c_cu(10 downto 0);
    w372 <= w371(9 downto 5);
    w373 <= not w372;
    w374 <= w371(10 downto 10);
    w375 <= w371(4 downto 4);
    w376 <= f_zx(w372, 6) + f_zx(w375, 6);
    w377 <= w376(4 downto 0);
    w378 <= w373 when w374(0) = '1' else w377;
    w379 <= not w377;
    w380 <= w379 when w374(0) = '1' else w372;
    w381 <= "0";
    w382 <= w371(9 downto 4);
    w383 <= "111111";
    w384 <= "1" when w382 = w383 else "0";
    w385 <= w371(3 downto 0);
    w386 <= f_zx(w381, 4) when w384(0) = '1' else w385;
    w387 <= w375 xor w374;
    w388 <= w386 xor (3 downto 0 => w387(0));
    w389 <= "1";
    w390 <= w388 & w389;
    a_sr0 <= n_c_ve;
    a_sc0 <= n_c_ue;
    a_sc1 <= n_c_uo;
    a_sr1 <= n_c_vo;
    a_cr0 <= n_c_qe;
    a_cc0 <= n_c_pe;
    w391 <= n_xoxxx(0 downto 0);
    a_cc1 <= n_c_po;
    a_cr1 <= n_c_qo;
    w392 <= f_zx(n_st01, 5) - f_zx(n_st00, 5);
    w393 <= f_zx(n_st11, 5) - f_zx(n_st10, 5);
    w394 <= f_sx(n_sc01, 5) - f_sx(n_sc00, 5);
    w395 <= f_sx(n_sc11, 5) - f_sx(n_sc10, 5);
    w396 <= f_row(n_l_yd0, '1', n_c_uf_d3, '0', 10);
    w397 <= w396(9 downto 1);
    w398 <= f_row(n_l_yd1, '1', n_c_uf_d3, '0', 10);
    w399 <= w398(9 downto 1);
    w400 <= f_row(n_l_cd0, '1', n_c_pf_d3, '0', 10);
    w401 <= w400(9 downto 1);
    w402 <= f_row(n_l_cd1, '1', n_c_pf_d3, '0', 10);
    w403 <= w402(9 downto 1);
    w404 <= n_st00_d2 & "0000";
    w405 <= f_zx(w404, 10) + f_sx(n_l_ym0, 10);
    w406 <= w405(7 downto 0);
    w407 <= n_st10_d2 & "0000";
    w408 <= f_zx(w407, 10) + f_sx(n_l_ym1, 10);
    w409 <= w408(7 downto 0);
    w410 <= n_sc00_d2 & "0000";
    w411 <= f_sx(w410, 10) + f_sx(n_l_cm0, 10);
    w412 <= w411(7 downto 0);
    w413 <= n_sc10_d2 & "0000";
    w414 <= f_sx(w413, 10) + f_sx(n_l_cm1, 10);
    w415 <= w414(7 downto 0);
    w416 <= f_zx(n_l_yh1, 9) - f_zx(n_l_yh0, 9);
    w417 <= f_sx(n_l_ch1, 9) - f_sx(n_l_ch0, 9);
    w418 <= n_c_vf_d6(2 downto 0);
    w419 <= f_row(n_l_ye, '1', w418, '0', 12);
    w420 <= n_c_vf_d6(4 downto 3);
    w421 <= f_row(n_l_ye, '1', w420, '0', 11);
    w422 <= n_c_qf_d6(2 downto 0);
    w423 <= f_row(n_l_ce, '1', w422, '0', 12);
    w424 <= n_c_qf_d6(4 downto 3);
    w425 <= f_row(n_l_ce, '1', w424, '0', 11);
    w426 <= n_l_yg_1 & "000";
    w427 <= f_sx(n_l_yg_0, 14) + w426;
    w428 <= w427(13 downto 5);
    w429 <= n_l_cg_1 & "000";
    w430 <= f_sx(n_l_cg_0, 14) + w429;
    w431 <= w430(13 downto 5);
    w432 <= f_zx(n_l_yh0_d3, 10) + f_sx(n_l_yg, 10);
    w433 <= w432(7 downto 0);
    w434 <= f_sx(n_l_ch0_d3, 10) + f_sx(n_l_cg, 10);
    w435 <= w434(7 downto 0);
    w436 <= n_zc_d14(3 downto 0);
    w437 <= n_zc_d14(8 downto 4);
    w438 <= "0";
    w439 <= "1" when w437 = f_zx(w438, 5) else "0";
    w440 <= not w439;
    w441 <= w440 & w440 & w440 & w440;
    w442 <= w436 or w441;
    w443 <= n_zc_d14(9 downto 9);
    w444 <= not s_s9;
    w445 <= w443 and w444;
    w446 <= "0";
    w447 <= w442 when w445(0) = '1' else f_zx(w446, 4);
    w448 <= n_lv(15 downto 8);
    w449 <= f_zx(n_l_y, 9) - f_zx(w448, 9);
    w450 <= n_l_c(7 downto 1);
    w451 <= f_sx(w450, 8) when p_hf(0) = '1' else n_l_c;
    w452 <= n_lv(7 downto 0);
    w453 <= "0" when w452(7 downto 6) = 0 or w452(7 downto 6) = 3 else "1";
    w454 <= f_sx(w452, 7) when w453 = "0" else w452(7) & (5 downto 0 => not w452(7));
    w455 <= w454 & "0";
    w456 <= f_sx(w451, 9) - f_sx(w455, 9);
    w457 <= n_zc_d14(7 downto 3);
    w458 <= n_zc_d14(8 downto 8);
    w459 <= w458 & w458 & w458 & w458 & w458;
    w460 <= w457 or w459;
    w461 <= f_row(n_my, '1', n_m, '0', 13);
    w462 <= f_row(n_mc, '1', n_m, '0', 13);
    with n_ix select w463 <= "100111" when "00000", "100000" when "00001", "011100" when "00010", "011001" when "00011", "010111" when "00100", "010101" when "00101", "010011" when "00110", "010010" when "00111", "010001" when "01000", "010000" when "01001", "001111" when "01010", "001110" when "01011", "001101" when "01100", "001100" when "01101", "001011" when "01110", "001011" when "01111", "001010" when "10000", "001001" when "10001", "001001" when "10010", "001000" when "10011", "001000" when "10100", "000111" when "10101", "000111" when "10110", "000111" when "10111", "000110" when "11000", "000110" when "11001", "000110" when "11010", "000101" when "11011", "000101" when "11100", "000101" when "11101", "000101" when "11110", "000100" when "11111", (others => '0') when others;
    w464 <= f_zx(n_gl_d12, 5) + f_zx(n_gl_d13, 5);
    with n_ix select w465 <= "110001" when "00000", "100100" when "00001", "011101" when "00010", "011000" when "00011", "010100" when "00100", "010010" when "00101", "001111" when "00110", "001101" when "00111", "001100" when "01000", "001010" when "01001", "001001" when "01010", "001000" when "01011", "000111" when "01100", "000111" when "01101", "000110" when "01110", "000101" when "01111", "000101" when "10000", "000100" when "10001", "000100" when "10010", "000100" when "10011", "000011" when "10100", "000011" when "10101", "000011" when "10110", "000011" when "10111", "000010" when "11000", "000010" when "11001", "000010" when "11010", "000010" when "11011", "000010" when "11100", "000001" when "11101", "000001" when "11110", "000001" when "11111", (others => '0') when others;
    w466 <= n_lv_d2(15 downto 8);
    w467 <= n_mm_0(12 downto 4);
    w468 <= f_zx(w466, 10) + f_sx(w467, 10);
    w469 <= w468(7 downto 0);
    w470 <= n_lv_d2(7 downto 0);
    w471 <= "0" when w470(7 downto 6) = 0 or w470(7 downto 6) = 3 else "1";
    w472 <= f_sx(w470, 7) when w471 = "0" else w470(7) & (5 downto 0 => not w470(7));
    w473 <= w472 & "0";
    w474 <= n_mc2_0(12 downto 4);
    w475 <= f_sx(w473, 10) + f_sx(w474, 10);
    w476 <= w475(7 downto 0);
    with n_ix_d1 select w477 <= "110100" when "00000", "101111" when "00001", "101011" when "00010", "101000" when "00011", "100101" when "00100", "100011" when "00101", "100001" when "00110", "100000" when "00111", "011110" when "01000", "011101" when "01001", "011100" when "01010", "011011" when "01011", "011010" when "01100", "011001" when "01101", "011000" when "01110", "010111" when "01111", "010110" when "10000", "010101" when "10001", "010101" when "10010", "010100" when "10011", "010011" when "10100", "010011" when "10101", "010010" when "10110", "010010" when "10111", "010001" when "11000", "010001" when "11001", "010000" when "11010", "010000" when "11011", "001111" when "11100", "001111" when "11101", "001111" when "11110", "001110" when "11111", (others => '0') when others;
    w478 <= n_zc_d16(9 downto 9);
    w479 <= n_zc_d16(7 downto 2);
    w480 <= n_zc_d16(8 downto 8);
    w481 <= not s_s8;
    w482 <= w480 and w481;
    w483 <= "0";
    w484 <= w479 when w482(0) = '1' else f_zx(w483, 6);
    w485 <= n_rd when w478(0) = '1' else w484;
    w486 <= n_gb & "00";
    w487 <= f_zx(n_rl, 8) + f_zx(w486, 8);
    with n_ix_d1 select w488 <= "110100" when "00000", "101111" when "00001", "101011" when "00010", "101000" when "00011", "100101" when "00100", "100011" when "00101", "100001" when "00110", "100000" when "00111", "011110" when "01000", "011101" when "01001", "011100" when "01010", "011011" when "01011", "011010" when "01100", "011001" when "01101", "011000" when "01110", "010111" when "01111", "010110" when "10000", "010101" when "10001", "010101" when "10010", "010100" when "10011", "010011" when "10100", "010011" when "10101", "010010" when "10110", "010010" when "10111", "010001" when "11000", "010001" when "11001", "010000" when "11010", "010000" when "11011", "001111" when "11100", "001111" when "11101", "001111" when "11110", "001110" when "11111", (others => '0') when others;
    w489 <= f_zx(n_y1, 9) - f_zx(n_y1_d1, 9);
    w490 <= n_zc_d17(9 downto 9);
    w491 <= s_s10 and w490;
    w492 <= not s_s9;
    w493 <= w491 and w492;
    w494 <= "0";
    w495 <= w489 when w493(0) = '1' else f_zx(w494, 9);
    w496 <= n_y1(7 downto 2);
    w497 <= n_am when s_s9(0) = '1' else w496;
    w498 <= n_hu_d14(3 downto 0);
    w499 <= f_row(w497, '0', w498, '0', 10);
    w500 <= n_hu_d14(5 downto 4);
    w501 <= f_row(w497, '0', w500, '1', 8);
    w502 <= p_ty when w490(0) = '1' else p_go;
    w503 <= f_zx(w502, 9) - f_zx(n_dd, 9);
    w504 <= n_am2(5 downto 1);
    w505 <= w504 when s_s9(0) = '1' else n_bl_d17;
    w506 <= n_l1 + f_zx(w505, 8);
    w507 <= "0";
    w508 <= w506 when w490(0) = '1' else f_zx(w507, 8);
    w509 <= n_fr(8 downto 1);
    w510 <= f_sx(n_k1_d1, 9) + f_sx(w509, 9);
    w511 <= "0" when w510(8 downto 7) = 0 or w510(8 downto 7) = 3 else "1";
    w512 <= f_sx(w510, 8) when w511 = "0" else w510(8) & (6 downto 0 => not w510(8));
    w513 <= n_tc_1 & "0000";
    w514 <= f_zx(n_tc_0, 12) + w513;
    w515 <= w514(11 downto 2);
    w516 <= f_row(n_l2, '0', p_kl, '0', 12);
    w517 <= n_g(7 downto 0);
    w518 <= w517(3 downto 0);
    w519 <= f_row(n_y1_d1, '0', w518, '0', 12);
    w520 <= w517(7 downto 4);
    w521 <= f_row(n_y1_d1, '0', w520, '0', 12);
    w522 <= "0";
    w523 <= n_ls_0(11 downto 2);
    w524 <= w523(9 downto 8);
    w525 <= "0" when w524 = 0 else "1";
    w526 <= (others => '0') when w522(0) = '1' else (others => '1') when w525(0) = '1' else f_zx(w523, 8);
    w527 <= n_sh_y_1 & "0000";
    w528 <= f_zx(n_sh_y_0, 16) + w527;
    w529 <= w528(15 downto 7);
    w530 <= n_g_d1(7 downto 0);
    w531 <= w530(7 downto 2);
    w532 <= w531(3 downto 0);
    w533 <= f_row(n_k2, '1', w532, '0', 12);
    w534 <= w531(5 downto 4);
    w535 <= f_row(n_k2, '1', w534, '0', 10);
    w536 <= "0";
    w537 <= f_zx(n_sh_y, 10) + f_zx(n_s, 10);
    w538 <= w537(9 downto 8);
    w539 <= "0" when w538 = 0 else "1";
    w540 <= (others => '0') when w536(0) = '1' else (others => '1') when w539(0) = '1' else f_zx(w537, 8);
    w541 <= n_sh_c_1 & "0000";
    w542 <= f_sx(n_sh_c_0, 14) + w541;
    w543 <= w542(13 downto 6);
    w544 <= n_tc_d2(9 downto 2);
    w545 <= f_sx(n_sh_c, 9) + f_sx(w544, 9);
    w546 <= "0" when w545(8 downto 7) = 0 or w545(8 downto 7) = 3 else "1";
    w547 <= f_sx(w545, 8) when w546 = "0" else w545(8) & (6 downto 0 => not w545(8));
    w548 <= f_zx(n_ys_d2, 9) + f_zx(n_ys_d4, 9);
    w549 <= f_sx(n_ks, 9) + f_sx(n_ks_d4, 9);
    w550 <= n_ys_d4 & "0";
    w551 <= f_zx(n_z_a, 10) + f_zx(w550, 10);
    w552 <= n_ks_d3 & "0";
    w553 <= f_sx(n_z_ca, 10) + f_sx(w552, 10);
    w554 <= w553(9 downto 2);
    w555 <= n_z_s & "0";
    w556 <= f_zx(w555, 12) + f_zx(n_z_s, 12);
    w557 <= n_z_s(9 downto 1);
    w558 <= n_z_3 & "0";
    w559 <= w558 + f_zx(n_z_0, 13);
    w560 <= "1000000000";
    w561 <= w559 + f_zx(w560, 13);
    w562 <= w561(12 downto 3);
    w563 <= (0 => p_av(63));
    w564 <= "1000000";
    w565 <= w562 when w563(0) = '1' else f_zx(w564, 10);
    w566 <= n_xoxxxx(0 downto 0);
    w567 <= n_z_c_d2 when w566(0) = '1' else n_z_c_d1;
    w568 <= w567(7 downto 7);
    w569 <= not w568;
    w570 <= w567(6 downto 0);
    w571 <= "0";
    w572 <= "0";
    w573 <= w569 & w570 & w571 & w572;
    w574 <= "1000000000";
    w575 <= w573 when w563(0) = '1' else w574;
    w576 <= n_z_c_d1 when w566(0) = '1' else n_z_c;
    w577 <= w576(7 downto 7);
    w578 <= not w577;
    w579 <= w576(6 downto 0);
    w580 <= "0";
    w581 <= "0";
    w582 <= w578 & w579 & w580 & w581;
    w583 <= "1000000000";
    w584 <= w582 when w563(0) = '1' else w583;

    p_pipe : process(clk)
    begin
        if rising_edge(clk) then
            if o_sh = '1' then p_sh <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_sy = '1' then p_sy <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_cam = '1' then p_cam <= f_put(c_a, 5, 0); end if;
            if o_dx = '1' then p_dx <= f_put(c_a, 14, 0); end if;
            if o_vy = '1' then p_vy <= f_put(c_a, 15, 0); end if;
            if o_hf = '1' then p_hf <= f_put(c_a, 1, 0); end if;
            if o_hb = '1' then p_hb <= f_put(c_a, 6, 0); end if;
            if o_hr = '1' then p_hr <= f_put(c_a, 6, 0); end if;
            if o_ty = '1' then p_ty <= f_put(c_a, 8, 0); end if;
            if o_go = '1' then p_go <= f_put(c_a, 8, 0); end if;
            if o_kl = '1' then p_kl <= f_put(c_a, 4, 0); end if;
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
            if p_ax(4) = '1' or p_ax(20) = '1' then n_xr <= n_xr + p_dx; else n_xr <= (others => '0'); end if;
            if o_c_in = '1' or p_ax(4) = '1' or p_ax(32) = '1' then
                r_c0_0 <= r_c0_1;
                r_c0_1 <= r_c0_2;
                r_c0_2 <= r_c0_3;
                r_c0_3 <= r_c0_4;
                r_c0_4 <= r_c0_5;
                r_c0_5 <= r_c0_6;
                r_c0_6 <= r_c0_7;
                if o_c_in = '1' then r_c0_7 <= f_put(c_a, 16, 0); else r_c0_7 <= r_c0_0; end if;
            end if;
            if p_ax(4) = '1' or p_ax(20) = '1' then n_tn <= n_tn + 1; else n_tn <= (others => '0'); end if;
            n_d0 <= w72;
            n_sz <= w73;
            n_far <= w80;
            n_u1 <= w92;
            n_u1_d1 <= n_u1;
            n_u1_d2 <= n_u1_d1;
            n_u1_d3 <= n_u1_d2;
            n_u1_d4 <= n_u1_d3;
            n_u1_d5 <= n_u1_d4;
            n_u1_d6 <= n_u1_d5;
            n_u1_d7 <= n_u1_d6;
            n_u1_d8 <= n_u1_d7;
            if o_v_in = '1' or p_ax(4) = '1' or p_ax(32) = '1' then
                r_v0_0 <= r_v0_1;
                r_v0_1 <= r_v0_2;
                r_v0_2 <= r_v0_3;
                r_v0_3 <= r_v0_4;
                r_v0_4 <= r_v0_5;
                r_v0_5 <= r_v0_6;
                r_v0_6 <= r_v0_7;
                if o_v_in = '1' then r_v0_7 <= f_put(c_a, 10, 0); else r_v0_7 <= r_v0_0; end if;
            end if;
            n_um <= w100;
            n_vm <= w103;
            n_uq_0 <= w104;
            n_uq_1 <= w105;
            n_vq_0 <= w106;
            n_vq_1 <= w107;
            n_uq <= w110;
            n_vq <= w113;
            n_zz <= w118;
            n_zz_d1 <= n_zz;
            n_zz_d2 <= n_zz_d1;
            q_kv <= unsigned(C_kv(to_integer(w119)));
            n_kv <= q_kv;
            n_kv_d1 <= n_kv;
            n_km_0 <= w122;
            n_aa <= w127;
            if p_ax(31) = '1' then
                n_xo <= n_xo + 1;
            else
                n_xo <= to_unsigned(2, 2);
            end if;
            n_xo_d1 <= n_xo;
            n_xo_d2 <= n_xo_d1;
            n_xo_d3 <= n_xo_d2;
            n_xo_d4 <= n_xo_d3;
            n_xo_d5 <= n_xo_d4;
            n_xo_d6 <= n_xo_d5;
            n_xo_d7 <= n_xo_d6;
            if p_ax(14) = '1' or p_ax(30) = '1' then
                n_ff_n <= n_ff_n + 1;
                n_ff <= n_ff + f_sx(n_ff_g, 16);
                if n_ff_n = 0 then
                    n_ff_g <= f_sx(n_ff_a, 13 + 1) - f_sx(n_ff_p, 13 + 1);
                    n_ff_p <= n_ff_a;
                end if;
                if n_ff_n = 0 then
                    n_ff_a <= f_zx(w128, 13);
                else
                    n_ff_a <= n_ff_a + f_zx(w128, 13);
                end if;
            else
                n_ff_n <= (others => '0');
                n_ff <= (others => '0');
                n_ff_g <= (others => '0');
                n_ff_a <= (others => '0');
                n_ff_p <= (others => '0');
            end if;
            n_ff_d1 <= n_ff;
            n_ff_d2 <= n_ff_d1;
            n_ff_d3 <= n_ff_d2;
            n_ff_d4 <= n_ff_d3;
            n_au_0 <= w131;
            n_au_1 <= w133;
            n_au_2 <= w135;
            n_au_2_d1 <= n_au_2;
            n_av_0 <= w137;
            n_av_1 <= w139;
            n_av_2 <= w141;
            n_av_2_d1 <= n_av_2;
            n_au_s45 <= w143;
            n_av_s52 <= w145;
            n_fi <= w155;
            n_au <= w158;
            n_av <= w161;
            if p_ax(17) = '1' or p_ax(33) = '1' then
                n_su_n <= n_su_n + 1;
                n_su <= n_su + f_sx(n_su_g, 14);
                if n_su_n = 0 then
                    n_su_g <= f_sx(n_su_a, 11 + 1) - f_sx(n_su_p, 11 + 1);
                    n_su_p <= n_su_a;
                end if;
                if n_su_n = 0 then
                    n_su_a <= f_sx(w162, 11);
                else
                    n_su_a <= n_su_a + f_sx(w162, 11);
                end if;
            else
                n_su_n <= (others => '0');
                n_su <= (others => '0');
                n_su_g <= (others => '0');
                n_su_a <= (others => '0');
                n_su_p <= (others => '0');
            end if;
            if p_ax(17) = '1' or p_ax(33) = '1' then
                n_sv_n <= n_sv_n + 1;
                n_sv <= n_sv + f_sx(n_sv_g, 14);
                if n_sv_n = 0 then
                    n_sv_g <= f_sx(n_sv_a, 11 + 1) - f_sx(n_sv_p, 11 + 1);
                    n_sv_p <= n_sv_a;
                end if;
                if n_sv_n = 0 then
                    n_sv_a <= f_sx(w163, 11);
                else
                    n_sv_a <= n_sv_a + f_sx(w163, 11);
                end if;
            else
                n_sv_n <= (others => '0');
                n_sv <= (others => '0');
                n_sv_g <= (others => '0');
                n_sv_a <= (others => '0');
                n_sv_p <= (others => '0');
            end if;
            if o_tb_a = '1' then a_tb <= f_put(c_a, 8, 0); elsif o_tb_d = '1' then a_tb <= a_tb + 1; end if;
            if o_tb_d = '1' then r_tb(to_integer(a_tb)) <= std_logic_vector(c_a(15 downto 0)); end if;
            q_tb <= unsigned(r_tb(to_integer(w168)));
            n_tb <= q_tb;
            n_fx <= w172;
            n_fy <= w176;
            n_mvx_0 <= w180;
            n_mvx_1 <= w182;
            n_mvx_2 <= w184;
            n_mvx_2_d1 <= n_mvx_2;
            n_mvy_0 <= w187;
            n_mvy_1 <= w189;
            n_mvy_2 <= w191;
            n_mvy_2_d1 <= n_mvy_2;
            n_ph <= w205;
            n_ph_d1 <= n_ph;
            n_ph_d2 <= n_ph_d1;
            n_ex <= w207;
            n_ey <= w209;
            n_bs <= w212;
            n_mvx_s60 <= w214;
            n_mvy_s65 <= w216;
            n_zc <= w221;
            n_zc_d1 <= n_zc;
            n_zc_d2 <= n_zc_d1;
            n_zc_d3 <= n_zc_d2;
            n_zc_d4 <= n_zc_d3;
            n_zc_d5 <= n_zc_d4;
            n_zc_d6 <= n_zc_d5;
            n_zc_d7 <= n_zc_d6;
            n_zc_d8 <= n_zc_d7;
            n_zc_d9 <= n_zc_d8;
            n_zc_d10 <= n_zc_d9;
            n_zc_d11 <= n_zc_d10;
            n_zc_d12 <= n_zc_d11;
            n_zc_d13 <= n_zc_d12;
            n_zc_d14 <= n_zc_d13;
            n_zc_d15 <= n_zc_d14;
            n_zc_d16 <= n_zc_d15;
            n_zc_d17 <= n_zc_d16;
            n_exm <= w226;
            n_eym <= w231;
            n_bl <= w237;
            n_bl_d1 <= n_bl;
            n_bl_d2 <= n_bl_d1;
            n_bl_d3 <= n_bl_d2;
            n_bl_d4 <= n_bl_d3;
            n_bl_d5 <= n_bl_d4;
            n_bl_d6 <= n_bl_d5;
            n_bl_d7 <= n_bl_d6;
            n_bl_d8 <= n_bl_d7;
            n_bl_d9 <= n_bl_d8;
            n_bl_d10 <= n_bl_d9;
            n_bl_d11 <= n_bl_d10;
            n_bl_d12 <= n_bl_d11;
            n_bl_d13 <= n_bl_d12;
            n_bl_d14 <= n_bl_d13;
            n_bl_d15 <= n_bl_d14;
            n_bl_d16 <= n_bl_d15;
            n_bl_d17 <= n_bl_d16;
            n_mvx <= w240;
            n_mvx_d1 <= n_mvx;
            n_mvy <= w243;
            n_hd7 <= w246;
            n_g2x <= w247;
            n_g2y <= w248;
            n_mvz <= w257;
            if s_sd = '1' then n_up_i <= to_unsigned(11651, 14); elsif s_md = '1' then n_up_i <= to_unsigned(6554, 14); else n_up_i <= to_unsigned(4369, 14); end if;
            if s_s7(0) = '1' then n_up <= to_unsigned(4161536, 25); elsif p_ax(38) = '1' then n_up <= n_up + n_up_i; else n_up <= to_unsigned(33554432 - 45056, 25); end if;
            n_co <= w261;
            n_gr <= w263;
            n_u <= w266;
            n_v <= w268;
            if p_ax(39) = '1' then
                n_xox <= n_xox + 1;
            else
                n_xox <= to_unsigned(2, 2);
            end if;
            if p_ax(39) = '1' then
                n_xoxx <= n_xoxx + 1;
            else
                n_xoxx <= to_unsigned(2, 2);
            end if;
            n_hu <= w274;
            n_hu_d1 <= n_hu;
            n_hu_d2 <= n_hu_d1;
            n_hu_d3 <= n_hu_d2;
            n_hu_d4 <= n_hu_d3;
            n_hu_d5 <= n_hu_d4;
            n_hu_d6 <= n_hu_d5;
            n_hu_d7 <= n_hu_d6;
            n_hu_d8 <= n_hu_d7;
            n_hu_d9 <= n_hu_d8;
            n_hu_d10 <= n_hu_d9;
            n_hu_d11 <= n_hu_d10;
            n_hu_d12 <= n_hu_d11;
            n_hu_d13 <= n_hu_d12;
            n_hu_d14 <= n_hu_d13;
            n_gl <= w282;
            n_gl_d1 <= n_gl;
            n_gl_d2 <= n_gl_d1;
            n_gl_d3 <= n_gl_d2;
            n_gl_d4 <= n_gl_d3;
            n_gl_d5 <= n_gl_d4;
            n_gl_d6 <= n_gl_d5;
            n_gl_d7 <= n_gl_d6;
            n_gl_d8 <= n_gl_d7;
            n_gl_d9 <= n_gl_d8;
            n_gl_d10 <= n_gl_d9;
            n_gl_d11 <= n_gl_d10;
            n_gl_d12 <= n_gl_d11;
            n_gl_d13 <= n_gl_d12;
            n_c_u <= w289;
            n_c_v <= w296;
            n_c_cu <= w303;
            n_c_cv <= w310;
            n_c_ve <= w318;
            n_c_vo <= w320;
            n_c_vf <= w330;
            n_c_vf_d1 <= n_c_vf;
            n_c_vf_d2 <= n_c_vf_d1;
            n_c_vf_d3 <= n_c_vf_d2;
            n_c_vf_d4 <= n_c_vf_d3;
            n_c_vf_d5 <= n_c_vf_d4;
            n_c_vf_d6 <= n_c_vf_d5;
            n_c_ue <= w338;
            n_c_uo <= w340;
            n_c_uf <= w350;
            n_c_uf_d1 <= n_c_uf;
            n_c_uf_d2 <= n_c_uf_d1;
            n_c_uf_d3 <= n_c_uf_d2;
            n_c_qe <= w358;
            n_c_qo <= w360;
            n_c_qf <= w370;
            n_c_qf_d1 <= n_c_qf;
            n_c_qf_d2 <= n_c_qf_d1;
            n_c_qf_d3 <= n_c_qf_d2;
            n_c_qf_d4 <= n_c_qf_d3;
            n_c_qf_d5 <= n_c_qf_d4;
            n_c_qf_d6 <= n_c_qf_d5;
            n_c_pe <= w378;
            n_c_po <= w380;
            n_c_pf <= w390;
            n_c_pf_d1 <= n_c_pf;
            n_c_pf_d2 <= n_c_pf_d1;
            n_c_pf_d3 <= n_c_pf_d2;
            if p_ax(42) = '1' then
                n_xoxxx <= n_xoxxx + 1;
            else
                n_xoxxx <= to_unsigned(2, 2);
            end if;
            if h_s(0) = '0' then n_st00 <= unsigned(q_s00); end if;
            n_st00_d1 <= n_st00;
            n_st00_d2 <= n_st00_d1;
            if h_s(1) = '0' then n_st01 <= unsigned(q_s01); end if;
            if h_s(2) = '0' then n_st10 <= unsigned(q_s10); end if;
            n_st10_d1 <= n_st10;
            n_st10_d2 <= n_st10_d1;
            if h_s(3) = '0' then n_st11 <= unsigned(q_s11); end if;
            if h_c(0) = '0' and w391(0) = '1' then n_sc00 <= unsigned(q_c00(3 downto 0)); elsif h_c(0) = '0' and w391(0) = '0' then n_sc00 <= unsigned(q_c00(7 downto 4)); end if;
            n_sc00_d1 <= n_sc00;
            n_sc00_d2 <= n_sc00_d1;
            if h_c(1) = '0' and w391(0) = '1' then n_sc01 <= unsigned(q_c01(3 downto 0)); elsif h_c(1) = '0' and w391(0) = '0' then n_sc01 <= unsigned(q_c01(7 downto 4)); end if;
            if h_c(2) = '0' and w391(0) = '1' then n_sc10 <= unsigned(q_c10(3 downto 0)); elsif h_c(2) = '0' and w391(0) = '0' then n_sc10 <= unsigned(q_c10(7 downto 4)); end if;
            n_sc10_d1 <= n_sc10;
            n_sc10_d2 <= n_sc10_d1;
            if h_c(3) = '0' and w391(0) = '1' then n_sc11 <= unsigned(q_c11(3 downto 0)); elsif h_c(3) = '0' and w391(0) = '0' then n_sc11 <= unsigned(q_c11(7 downto 4)); end if;
            n_l_yd0 <= w392;
            n_l_yd1 <= w393;
            n_l_cd0 <= w394;
            n_l_cd1 <= w395;
            n_l_ym0 <= w397;
            n_l_ym1 <= w399;
            n_l_cm0 <= w401;
            n_l_cm1 <= w403;
            n_l_yh0 <= w406;
            n_l_yh0_d1 <= n_l_yh0;
            n_l_yh0_d2 <= n_l_yh0_d1;
            n_l_yh0_d3 <= n_l_yh0_d2;
            n_l_yh1 <= w409;
            n_l_ch0 <= w412;
            n_l_ch0_d1 <= n_l_ch0;
            n_l_ch0_d2 <= n_l_ch0_d1;
            n_l_ch0_d3 <= n_l_ch0_d2;
            n_l_ch1 <= w415;
            n_l_ye <= w416;
            n_l_ce <= w417;
            n_l_yg_0 <= w419;
            n_l_yg_1 <= w421;
            n_l_cg_0 <= w423;
            n_l_cg_1 <= w425;
            n_l_yg <= w428;
            n_l_cg <= w431;
            n_l_y <= w433;
            n_l_c <= w435;
            if p_av(C_TW) = '1' then r_lr(to_integer(s_lw)) <= std_logic_vector(n_x_wy & n_x_wc); s_lw <= s_lw + 1; else s_lw <= (others => '0'); end if;
            q_lr <= r_lr(to_integer(s_lr & s_lo));                             -- (by pairs: the two pixels outside on either side repeat the outermost pair)
            if p_ax(48) = '1' then
                s_lo <= not s_lo;
                if s_lo = 1 and p_av(48) = '1' and p_av(47) = '1' then s_lr <= s_lr + 1; end if;
            else
                s_lo <= "0"; s_lr <= (others => '0');
            end if;
            n_lv <= unsigned(q_lr);
            n_lv_d1 <= n_lv;
            n_lv_d2 <= n_lv_d1;
            n_m <= w447;
            n_my <= w449;
            n_mc <= w456;
            n_ix <= w460;
            n_ix_d1 <= n_ix;
            n_mm_0 <= w461;
            n_mc2_0 <= w462;
            n_rd <= w463;
            n_gb <= w464;
            n_rl <= w465;
            n_y1 <= w469;
            n_y1_d1 <= n_y1;
            n_k1 <= w476;
            n_k1_d1 <= n_k1;
            n_am <= w477;
            n_dd <= w485;
            n_l1 <= w487;
            n_am2 <= w488;
            n_fr <= w495;
            n_tc_0 <= w499;
            n_tc_1 <= w501;
            n_g <= w503;
            n_g_d1 <= n_g;
            n_l2 <= w508;
            n_k2 <= w512;
            n_tc <= w515;
            n_tc_d1 <= n_tc;
            n_tc_d2 <= n_tc_d1;
            n_ls_0 <= w516;
            n_sh_y_0 <= w519;
            n_sh_y_1 <= w521;
            n_s <= w526;
            n_sh_y <= w529;
            n_sh_c_0 <= w533;
            n_sh_c_1 <= w535;
            n_ys <= w540;
            n_ys_d1 <= n_ys;
            n_ys_d2 <= n_ys_d1;
            n_ys_d3 <= n_ys_d2;
            n_ys_d4 <= n_ys_d3;
            n_sh_c <= w543;
            n_ks <= w547;
            n_ks_d1 <= n_ks;
            n_ks_d2 <= n_ks_d1;
            n_ks_d3 <= n_ks_d2;
            n_ks_d4 <= n_ks_d3;
            n_z_a <= w548;
            n_z_ca <= w549;
            n_z_s <= w551;
            n_z_c <= w554;
            n_z_c_d1 <= n_z_c;
            n_z_c_d2 <= n_z_c_d1;
            n_z_3 <= w556;
            n_z_0 <= w557;
            if p_ax(63) = '1' then
                n_xoxxxx <= n_xoxxxx + 1;
            else
                n_xoxxxx <= to_unsigned(2, 2);
            end if;
            n_oy <= w565;
            n_ou <= w575;
            n_ov <= w584;
        end if;
    end process;

    data_out.y       <= std_logic_vector(n_oy);
    data_out.u       <= std_logic_vector(n_ou);
    data_out.v       <= std_logic_vector(n_ov);
    data_out.avid    <= p_av(C_T);
    data_out.field_n <= s_syo(2);
    data_out.vsync_n <= s_syo(1);
    data_out.hsync_n <= s_syo(0);

end architecture globule;
