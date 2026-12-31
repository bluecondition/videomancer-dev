-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Barley
-- Author:              czartroniks
--
-- The picture printed on a field of stalks. Each stalk carries its own narrow strip of it. Gusts run through the field: the stalks lean over, more towards their
-- tips, lie across each other and swing back, and light runs over them where they bend. Every line keeps its full sharpness: it is only moved sideways.
--
-- Engine:
--   picture  the line before the one that is drawn, in block RAM, read at any place (every pixel's brightness; colour by groups of four)
--   stalks   while a line is shown, a second small pipeline works out one stalk after the other for the next line: three waves of wind at its foot, how far it leans at this
--            height, how thick it is, how much light it gets. A painter writes the stalk's number over the pixels between its two ends, eight pixels a clock, into a line
--            bank (255: no stalk there)
--   pixels   the number of the stalk on top picks two words: its middle, its place in the picture, its light and its thickness
--   behind   a second row fills the gaps: a counter along the line, all of it leaning alike
--
-- Latency: 40 clocks in every mode. processing_delay_clks = 40.
--
-- Controls:
--   registers_in(0)     K1  Stalks        28 thick ones to 120 thin ones
--   registers_in(1)     K2  Wind Speed    how fast the gusts run through the field
--   registers_in(2)     K3  Gust Size     one long swell, or many short gusts
--   registers_in(3)     K4  Sunlight      white light, or light of any colour
--   registers_in(4)     K5  Thickness     thin stalks with dark between them, or thick ones that cover each other
--   registers_in(5)     K6  Camera        strength of the camera over the printed test sheet
--   registers_in(6)(0)  S7  Field         Standing / Hanging: stalks that stand, or strings that hang from above
--   registers_in(6)(1)  S8  Wind From     Left / Right: where the wind comes from
--   registers_in(6)(2)  S9  Second Row    Off / On: a second row behind the first
--   registers_in(6)(3)  S10 Ears          Off / On: rows of grains towards the tips
--   registers_in(6)(4)  S11 Source        Video / Osc: the test sheet alone
--   registers_in(7)     P12 Wind          how hard it blows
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

architecture barley of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 40;
    constant C_T  : natural := 36;    -- the pipeline's last clock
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
    --| pxq = [240, 240, 160, 90, 90, 90, 90]
    --| w4t = [7680, 7680, 5120, 2880, 2880, 2880, 2880]
    --| mst = [2185, 2185, 3277, 5825, 5825, 5825, 5825]
    --| iut = [273, 273, 410, 728, 728, 728, 728]
    --| kbt = [24, 24, 37, 65, 65, 65, 65]
    --| TY = [77, 227, 150, 179, 29, 106, 77]
    --| TR = [124, 21, -107, -124, -21, 107, 124]
    --| TB = [-43, -124, -85, 43, 124, 85, -43]
    --| g2 = g2 + ((k2 - g2) >> 3)
    --| g3 = g3 + ((k3 - g3) >> 3)
    --| g4 = g4 + ((k4 - g4) >> 3)
    --| g5 = g5 + ((k5 - g5) >> 3)
    --| g12 = g12 + ((p12 - g12) >> 3)
    --| if abs(k1 - h1) >= 160:
    --|     h1 = k1
    --| # how many stalks, how far apart they stand (x 16), how thick they are
    --| n = ((h1 * 0.35976) >> 7) + 28
    --| n8 = n << 8
    --| ws = div(pxq[i], n8)
    --| pw = ws
    --| m_s = n8 * mst[i]
    --| iu = n8 * iut[i]
    --| kb = kbt[i]
    --| q = g5 * 0.58 + 5571
    --| w8 = (q * ws) >> 1
    --| s0 = div(2048, q)
    --| pit = max((w8 * 0.2975 + 9) >> 3, 2)
    --| nm = 254
    --| if i >= 3:
    --|     nm = 212
    --| # the wind, in parts of the picture's width
    --| a = (g12 * g12) * 0.29167 + g12 * 0.11979 + 119
    --| al = min(a, 9728 - g3 * 0.20937)
    --| q = al * w4t[i]
    --| c1 = q * 0.62
    --| c2 = q * 0.3
    --| c3 = q * 0.06
    --| c0 = (a * w4t[i]) * 0.52
    --| bh = a * 0.593 + al * 1.117
    --| bl = a * 0.447 - al * 1.117
    --| # its waves: turns from stalk to stalk
    --| q = div(480, 1900 - g3 * 0.040894) * div(2560, n8)
    --| t = ((g2 * g2) * 0.08335 + 167) * (fs >> 1)
    --| t1 = t1 - t * 1.55
    --| t2 = t2 - t * 2.35
    --| t3 = t3 - (t << 2)
    --| t4 = t4 + t * 0.31
    --| t5 = t5 - t * 2.1
    --| bk = (al * sin(t5)) * 0.62 + a * 0.52
    --| fl = 0
    --| if s8 < 0:
    --|     q = 0 - q
    --|     fl = 1
    --|     bk = 0 - bk
    --|     t = bh
    --|     bh = 0 - bl
    --|     bl = 0 - t
    --| al1 = q * 0.576
    --| al2 = q * 1.288
    --| al3 = q * 2.96
    --| w1 = sin(t4) * 0.35 + t1
    --| w2 = t2 + 9000
    --| w3 = t3
    --| rh = bh * n8
    --| rl = bl * n8
    --| rb = bk * n8
    --| cb = bk * w4t[i]
    --| # the sun
    --| q = 0
    --| j = 0
    --| k = 0
    --| f = 0
    --| gy = 64
    --| if g4 >= 640:
    --|     q = g4 * 0.375
    --|     j = q >> 11
    --|     k = j + 1
    --|     f = raw(q << 4)
    --|     if f < 0:
    --|         f = f + -32768
    --|     gy = tint(TY[j], TY[k]) * 0.0955 + 44
    --|     j = tint(TR[j], TR[k]) * 0.44
    --|     k = tint(TB[k - 1], TB[k]) * 0.44
    --| tr = j
    --| tb = k
    --| ks = min(g12 * 0.00147, 16)
    --| # the first line is painted, the second one worked out
    --| y = (lp >> 3) - 17280
    --| dy = lp >> 2
    --| yn = y
    --| calc()
    --| send()
    --| pr = 1
    --| keep()
    --| calc()
    --| while True:
    --|     sqv = y * y + x0 + srt
    --|     wait()
    --|     sy = y
    --|     sh = y + sht
    --|     sq = sqv
    --|     sc = d1
    --|     bb = d2
    --|     m_0 = d3
    --|     gb = d4
    --|     send()
    --|     keep()
    --|     y = y + dy
    --|     calc()
    --| def send():
    --|     # the painter's numbers for the next line
    --|     global pr
    --|     fi = e1
    --|     nit = e2
    --|     a1 = e3
    --|     a2 = e4
    --|     a3 = e5
    --|     b0 = e6
    --|     hw = e7
    --|     gl = e8
    --|     ge = e9
    --|     ey = ea
    --|     go = pr
    --|     pr = 1 - pr
    --| def keep():
    --|     global d1, d2, d3, d4
    --|     d1 = f1
    --|     d2 = f2
    --|     d3 = f3
    --|     d4 = f4
    --| def calc():
    --|     # the line at yn: how high it is on the stalks, how far they lean there
    --|     global yn, e1, e2, e3, e4, e5, e6, e7, e8, e9, ea, f1, f2, f3, f4
    --|     v = yn * 0.948 + 16384
    --|     ea = yn * 0.04545
    --|     yn = yn + dy
    --|     h = v
    --|     if s7 >= 0:
    --|         h = 32767 - v
    --|     h2 = h * h
    --|     hp = (3604 - h * 0.2504) * h2 + h2 + h * 0.1404
    --|     q = ((rh * hp) >> 10) + 1
    --|     q = 0 - (q << 2)
    --|     e1 = q
    --|     e2 = min(n + 3 - ((rl * hp) >> 8) - q, nm)
    --|     e3 = c1 * hp
    --|     e4 = c2 * hp
    --|     e5 = c3 * hp
    --|     e6 = c0 * hp
    --|     e7 = w8 - (h2 * 0.304) * w8
    --|     f1 = (((h2 * 0.137 + 9830) * h2) * s0 + s0) >> 6
    --|     f2 = 0 - cb * hp
    --|     f3 = 0 - rb * hp
    --|     q = min(h * 0.8635 + 10158, 16384) * gy
    --|     e8 = q + q
    --|     f4 = 0
    --|     if s9 < 0:
    --|         f4 = q * 0.68
    --|     e9 = 0
    --|     if s10 < 0:
    --|         e9 = min(max(h - 18022, 0), 6553) * q
    --|         e9 = e9 * 10
    --| def tint(a, b):
    --|     return (b - a) * f + a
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
        x"080D", x"83B7", x"8803", x"07F8", x"83BF", x"07F0", x"83C7", x"0303",  -- 000
        x"880A", x"080C", x"D010", x"0805", x"4304", x"1305", x"4306", x"880A",  -- 008
        x"0807", x"4307", x"83CF", x"03D7", x"33CF", x"83D7", x"0807", x"4308",  -- 016
        x"83CF", x"03DF", x"33CF", x"83DF", x"0801", x"33E7", x"4309", x"13E7",  -- 024
        x"83E7", x"0802", x"33EF", x"4309", x"13EF", x"83EF", x"0803", x"33F7",  -- 032
        x"4309", x"13F7", x"83F7", x"0804", x"33FF", x"4309", x"13FF", x"83FF",  -- 040
        x"0806", x"32B7", x"4309", x"12B7", x"82B7", x"0800", x"32B8", x"E039",  -- 048
        x"430A", x"330B", x"D03D", x"0800", x"82B8", x"02B8", x"430C", x"430D",  -- 056
        x"130E", x"82B9", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 064
        x"1810", x"1810", x"82BA", x"03B7", x"8803", x"07E8", x"82BB", x"02BA",  -- 072
        x"82BC", x"030F", x"81E8", x"C1CC", x"82BD", x"8904", x"03B7", x"8803",  -- 080
        x"02BA", x"47D8", x"8821", x"02BA", x"47D0", x"8814", x"07C8", x"8908",  -- 088
        x"03FF", x"4310", x"1311", x"82BE", x"42BD", x"4304", x"82BF", x"0312",  -- 096
        x"82BB", x"02BE", x"82BC", x"0313", x"81E8", x"C1CC", x"82C0", x"02BF",  -- 104
        x"4314", x"1315", x"4309", x"3316", x"E076", x"0303", x"1316", x"8824",  -- 112
        x"0317", x"82C1", x"03B7", x"3318", x"D07F", x"0319", x"82C1", x"02B7",  -- 120
        x"431A", x"83CF", x"02B7", x"42B7", x"431B", x"13CF", x"131C", x"82C2",  -- 128
        x"03EF", x"431D", x"83CF", x"031E", x"33CF", x"82C3", x"02C2", x"32C3",  -- 136
        x"D092", x"0303", x"12C3", x"82C5", x"03B7", x"8803", x"02C5", x"47E0",  -- 144
        x"82BE", x"431F", x"82C6", x"02BE", x"4320", x"82C7", x"02BE", x"4321",  -- 152
        x"82C8", x"02C2", x"47E0", x"4322", x"82C9", x"02C5", x"4323", x"12C5",  -- 160
        x"83CF", x"02C2", x"4324", x"13CF", x"82CA", x"02C5", x"4323", x"12C5",  -- 168
        x"83CF", x"02C2", x"4325", x"33CF", x"82CB", x"0326", x"82BB", x"02BA",  -- 176
        x"82BC", x"0327", x"81E8", x"C1CC", x"83CF", x"0328", x"82C3", x"03EF",  -- 184
        x"4329", x"82C4", x"032A", x"32C4", x"82BC", x"02C3", x"82BB", x"032B",  -- 192
        x"81E8", x"C1CC", x"43CF", x"82BE", x"0807", x"4304", x"83CF", x"03E7",  -- 200
        x"43E7", x"432C", x"132D", x"43CF", x"82CC", x"432E", x"12CC", x"83CF",  -- 208
        x"02CD", x"33CF", x"82CD", x"02CC", x"432F", x"12CC", x"1810", x"83CF",  -- 216
        x"02CE", x"33CF", x"82CE", x"02CC", x"1810", x"1810", x"83CF", x"02CF",  -- 224
        x"33CF", x"82CF", x"02CC", x"4330", x"12D0", x"82D0", x"02CC", x"4331",  -- 232
        x"12CC", x"1810", x"83CF", x"02D1", x"33CF", x"82D1", x"02C2", x"4322",  -- 240
        x"83CF", x"02D1", x"82D2", x"0332", x"8207", x"C1E9", x"42C5", x"431F",  -- 248
        x"13CF", x"82D3", x"0303", x"8860", x"0809", x"E116", x"0303", x"32BE",  -- 256
        x"82BE", x"0333", x"8860", x"0303", x"32D3", x"82D3", x"02CA", x"82CC",  -- 264
        x"0303", x"32CB", x"82CA", x"0303", x"32CC", x"82CB", x"02BE", x"4334",  -- 272
        x"8901", x"02BE", x"4335", x"12BE", x"8830", x"02BE", x"4336", x"12BE",  -- 280
        x"1810", x"8848", x"02D0", x"82D2", x"0337", x"8207", x"C1E9", x"4338",  -- 288
        x"12CD", x"8828", x"02CE", x"1339", x"8844", x"02CF", x"8882", x"02CA",  -- 296
        x"42BA", x"82D4", x"02CB", x"42BA", x"82D5", x"02D3", x"42BA", x"82D6",  -- 304
        x"03B7", x"8803", x"02D3", x"47E0", x"82D7", x"0303", x"82BE", x"82D8",  -- 312
        x"82D9", x"82DA", x"0308", x"82DB", x"03F7", x"333A", x"D188", x"03F7",  -- 320
        x"433B", x"82BE", x"433C", x"82D8", x"1333", x"82D9", x"02BE", x"1810",  -- 328
        x"1810", x"1810", x"1810", x"83CF", x"03CF", x"82DA", x"E159", x"130A",  -- 336
        x"82DA", x"02D8", x"8803", x"07C0", x"83CF", x"02D9", x"8803", x"07C0",  -- 344
        x"82DC", x"03CF", x"82DD", x"033D", x"820C", x"C208", x"433E", x"133F",  -- 352
        x"82DB", x"02D8", x"8803", x"07B8", x"83CF", x"02D9", x"8803", x"07B8",  -- 360
        x"82DC", x"03CF", x"82DD", x"0340", x"820C", x"C208", x"4341", x"82D8",  -- 368
        x"02D9", x"3333", x"8803", x"07B0", x"83CF", x"02D9", x"8803", x"07B0",  -- 376
        x"82DC", x"03CF", x"82DD", x"0342", x"820C", x"C208", x"4341", x"82D9",  -- 384
        x"02D8", x"8818", x"02D9", x"8841", x"02B7", x"4343", x"333C", x"D191",  -- 392
        x"0303", x"133C", x"88A0", x"03BF", x"4309", x"3344", x"82DE", x"03BF",  -- 400
        x"4345", x"82DF", x"02DE", x"82E0", x"0346", x"8293", x"C20D", x"0347",  -- 408
        x"82AD", x"C294", x"0333", x"82E1", x"0348", x"82B6", x"C2AE", x"0349",  -- 416
        x"8293", x"C20D", x"02DE", x"42DE", x"13C7", x"13DF", x"82E2", x"A000",  -- 424
        x"02DE", x"8806", x"13D7", x"8805", x"02E2", x"8809", x"02E3", x"8811",  -- 432
        x"02E4", x"880C", x"02E5", x"8812", x"02E6", x"8822", x"034A", x"82AD",  -- 440
        x"C294", x"034B", x"82B6", x"C2AE", x"02DE", x"12DF", x"82DE", x"034C",  -- 448
        x"8293", x"C20D", x"C1AA", x"C1CB", x"0303", x"82E7", x"034D", x"82E8",  -- 456
        x"0303", x"32E8", x"E1E7", x"02E7", x"12E7", x"82E7", x"02BB", x"12BB",  -- 464
        x"32BC", x"82E9", x"D1E0", x"82BB", x"02E7", x"1333", x"82E7", x"C1E3",  -- 472
        x"02BB", x"12BB", x"82BB", x"02E8", x"3333", x"82E8", x"C1D0", x"02E7",  -- 480
        x"C1CC", x"02D2", x"3304", x"D1F0", x"034E", x"32D2", x"82D2", x"C1F6",  -- 488
        x"02D2", x"334F", x"E1F6", x"030A", x"32D2", x"82D2", x"02D2", x"12D2",  -- 496
        x"82D2", x"42D2", x"82EA", x"4350", x"82EB", x"0351", x"32EB", x"42EA",  -- 504
        x"82EC", x"0352", x"32EC", x"82ED", x"02D2", x"42ED", x"1810", x"C1E9",  -- 512
        x"02DC", x"32DD", x"42DA", x"12DD", x"C208", x"02E0", x"4353", x"1304",  -- 520
        x"82EE", x"02E0", x"4354", x"82EF", x"02E0", x"12DF", x"82E0", x"02EE",  -- 528
        x"82F0", x"0808", x"D21E", x"034E", x"32EE", x"82F0", x"02F0", x"42F0",  -- 536
        x"82F1", x"02F0", x"4355", x"82F2", x"02F0", x"4356", x"82F3", x"0357",  -- 544
        x"32F3", x"42F1", x"12F1", x"12F2", x"82F4", x"02D4", x"42F4", x"4306",  -- 552
        x"1333", x"82F5", x"1810", x"1810", x"82F2", x"0303", x"32F2", x"82F5",  -- 560
        x"82F6", x"02D5", x"42F4", x"4358", x"82F2", x"02B9", x"1318", x"32F2",  -- 568
        x"32F5", x"32C1", x"D244", x"0303", x"12C1", x"82F7", x"02C6", x"42F4",  -- 576
        x"82F8", x"02C7", x"42F4", x"82F9", x"02C8", x"42F4", x"82FA", x"02C9",  -- 584
        x"42F4", x"82FB", x"02F1", x"4359", x"42BF", x"82F2", x"02BF", x"32F2",  -- 592
        x"82FC", x"02F1", x"435A", x"1320", x"42F1", x"42C0", x"12C0", x"4307",  -- 600
        x"82FD", x"02D7", x"42F4", x"82F2", x"0303", x"32F2", x"82FE", x"02D6",  -- 608
        x"42F4", x"82F2", x"0303", x"32F2", x"82FF", x"02F0", x"435B", x"1330",  -- 616
        x"3304", x"D273", x"0303", x"1304", x"42DB", x"82F5", x"12F5", x"8300",  -- 624
        x"0303", x"8301", x"080A", x"E27F", x"02F5", x"435C", x"8301", x"0303",  -- 632
        x"8302", x"080B", x"E293", x"02F0", x"332E", x"E287", x"0303", x"335D",  -- 640
        x"D28A", x"0303", x"135D", x"42F5", x"8302", x"4345", x"1302", x"1810",  -- 648
        x"1810", x"1810", x"8302", x"C20D", x"02F6", x"8881", x"02F7", x"8842",  -- 656
        x"02F8", x"8884", x"02F9", x"8902", x"02FA", x"8850", x"02FB", x"8888",  -- 664
        x"02FC", x"8890", x"0300", x"88C0", x"0302", x"8920", x"02EF", x"8910",  -- 672
        x"02E1", x"8940", x"0333", x"32E1", x"82E1", x"C294", x"02FD", x"82E3",  -- 680
        x"02FE", x"82E4", x"02FF", x"82E5", x"0301", x"82E6", x"C2AE", x"0000",  -- 688
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 696
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 704
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 712
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 720
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 728
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 736
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 744
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 752
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 760
        x"0000", x"0000", x"0000", x"0000", x"4000", x"0190", x"0020", x"0200",  -- 768
        x"0040", x"1000", x"8000", x"00A0", x"2E0D", x"0100", x"001C", x"C054",  -- 776
        x"4A3D", x"15C3", x"0800", x"C06E", x"2614", x"0009", x"0002", x"00FE",  -- 784
        x"0003", x"00D4", x"0F55", x"2555", x"0077", x"1ACD", x"2600", x"4F5C",  -- 792
        x"2666", x"07AE", x"428F", x"0EFA", x"4BE7", x"3937", x"0A00", x"C0BC",  -- 800
        x"01E0", x"053C", x"076C", x"C0CA", x"0AAB", x"00A7", x"4666", x"1666",  -- 808
        x"27AE", x"0666", x"C0FE", x"0001", x"49BA", x"24DD", x"3D71", x"C127",  -- 816
        x"2CCD", x"2328", x"0280", x"3000", x"0010", x"C166", x"0C39", x"002C",  -- 824
        x"C176", x"3852", x"C186", x"0030", x"4380", x"2000", x"C19F", x"C1A2",  -- 832
        x"C1A7", x"C1AA", x"C1C1", x"C1C4", x"C1CA", x"000F", x"7FFF", x"C000",  -- 840
        x"04A7", x"292B", x"647C", x"7958", x"05D1", x"11F9", x"200D", x"0E14",  -- 848
        x"0080", x"26E9", x"1189", x"6E87", x"570A", x"1999", x"0000", x"0000",  -- 856
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 864
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 872
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 880
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 888
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 896
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 904
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 912
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 920
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 928
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 936
        x"FFD5", x"FF84", x"FFAB", x"002B", x"007C", x"0055", x"FFD5", x"0000",  -- 944
        x"007C", x"0015", x"FF95", x"FF84", x"FFEB", x"006B", x"007C", x"0000",  -- 952
        x"004D", x"00E3", x"0096", x"00B3", x"001D", x"006A", x"004D", x"0000",  -- 960
        x"0018", x"0018", x"0025", x"0041", x"0041", x"0041", x"0041", x"0000",  -- 968
        x"0111", x"0111", x"019A", x"02D8", x"02D8", x"02D8", x"02D8", x"0000",  -- 976
        x"0889", x"0889", x"0CCD", x"16C1", x"16C1", x"16C1", x"16C1", x"0000",  -- 984
        x"1E00", x"1E00", x"1400", x"0B40", x"0B40", x"0B40", x"0B40", x"0000",  -- 992
        x"00F0", x"00F0", x"00A0", x"005A", x"005A", x"005A", x"005A", x"0000",  -- 1000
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

    -- two lines of the picture: the one that arrives is written, the one before it is read. Brightness of every pixel (even and odd ones apart), and the
    -- means of four pixels (SD: two) of brightness, Cr and Cb (even and odd groups apart; the first group is number 1)
    type t_ly is array (0 to 2047) of std_logic_vector(7 downto 0);
    type t_lk is array (0 to 511) of std_logic_vector(15 downto 0);
    signal r_l0, r_l1 : t_ly := (others => (others => '0'));
    signal r_k0, r_k1 : t_lk := (others => (others => '0'));
    signal q_l0, q_l1 : std_logic_vector(7 downto 0) := (others => '0');
    signal q_k0, q_k1 : std_logic_vector(15 downto 0) := (others => '0');
    signal a_l0, a_l1 : unsigned(9 downto 0);
    signal a_k0, a_k1 : unsigned(7 downto 0);
    signal l_x    : unsigned(10 downto 0) := (others => '0');
    signal l_wa   : unsigned(10 downto 0) := (others => '0');
    signal l_wd   : std_logic_vector(7 downto 0) := (others => '0');
    signal l_w0, l_w1, l_ge, l_kw : std_logic := '0';
    signal l_sy   : unsigned(9 downto 0) := (others => '0');
    signal l_su, l_sv : signed(8 downto 0) := (others => '0');
    signal l_ka   : unsigned(8 downto 0) := to_unsigned(1, 9);
    signal l_kd   : std_logic_vector(23 downto 0) := (others => '0');
    signal s_l0   : unsigned(0 downto 0) := "1";                          -- first line of the field: there is no line before it
    signal s_sdv, s_mdv : unsigned(0 downto 0) := "0";

    -- the painter: works out one strip after the other for the next line (a pipeline of its own, signals k_*; a strip has C_PITCH clocks or more) and writes its
    -- number over the pixels it covers, eight pixels a clock. Two lines: one is painted while the other is shown
    type t_sp is array (0 to 511) of std_logic_vector(7 downto 0);
    signal r_p0, r_p1, r_p2, r_p3, r_p4, r_p5, r_p6, r_p7 : t_sp := (others => (others => '1'));
    type t_sq is array (0 to 7) of unsigned(7 downto 0);
    signal q_p    : t_sq := (others => (others => '0'));
    signal p_pwe  : std_logic_vector(7 downto 0) := (others => '0');
    signal p_pwa  : unsigned(8 downto 0) := (others => '0');
    signal p_pwd  : std_logic_vector(7 downto 0) := (others => '1');
    signal p_pra  : unsigned(8 downto 0);
    signal p_pcn  : unsigned(10 downto 0) := (others => '0');
    signal p_psl  : unsigned(2 downto 0) := (others => '0');
    signal i_half : unsigned(0 downto 0) := "0";
    signal p_clr, p_cl0 : std_logic := '0';
    signal p_cw   : unsigned(7 downto 0) := (others => '0');
    signal i_slot : unsigned(5 downto 0) := (others => '0');
    signal i_item : unsigned(7 downto 0) := (others => '0');
    signal i_run  : unsigned(0 downto 0) := "0";
    signal p_a, p_b : unsigned(10 downto 0) := (others => '0');
    signal p_new, p_bsy, p_fst : std_logic := '0';
    signal p_id   : std_logic_vector(7 downto 0) := (others => '0');
    signal p_wd, p_wl : unsigned(7 downto 0) := (others => '0');
    signal p_ml, p_mh : std_logic_vector(7 downto 0) := (others => '0');
    signal p_eql  : std_logic;
    signal p_idb  : std_logic_vector(7 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_cm : signal is true;
    attribute no_rw_check of r_l0 : signal is true;
    attribute no_rw_check of r_l1 : signal is true;
    attribute no_rw_check of r_k0 : signal is true;
    attribute no_rw_check of r_k1 : signal is true;
    attribute no_rw_check of r_p0 : signal is true;
    attribute no_rw_check of r_p1 : signal is true;
    attribute no_rw_check of r_p2 : signal is true;
    attribute no_rw_check of r_p3 : signal is true;
    attribute no_rw_check of r_p4 : signal is true;
    attribute no_rw_check of r_p5 : signal is true;
    attribute no_rw_check of r_p6 : signal is true;
    attribute no_rw_check of r_p7 : signal is true;

    -- outputs of the processor
    signal o_x : std_logic;
    signal o_sh : std_logic;
    signal o_sy : std_logic;
    signal o_sq : std_logic;
    signal o_cam : std_logic;
    signal o_sc : std_logic;
    signal o_bb : std_logic;
    signal o_m_0 : std_logic;
    signal o_m_s : std_logic;
    signal o_iu : std_logic;
    signal o_gb : std_logic;
    signal o_tb : std_logic;
    signal o_tr : std_logic;
    signal o_pit : std_logic;
    signal o_nit : std_logic;
    signal o_fi : std_logic;
    signal o_w1 : std_logic;
    signal o_w2 : std_logic;
    signal o_w3 : std_logic;
    signal o_al1 : std_logic;
    signal o_al2 : std_logic;
    signal o_al3 : std_logic;
    signal o_a1 : std_logic;
    signal o_a2 : std_logic;
    signal o_a3 : std_logic;
    signal o_b0 : std_logic;
    signal o_pw : std_logic;
    signal o_fl : std_logic;
    signal o_hw : std_logic;
    signal o_kb : std_logic;
    signal o_ks : std_logic;
    signal o_ey : std_logic;
    signal o_gl : std_logic;
    signal o_ge : std_logic;
    signal o_go : std_logic;

    -- the pixel pipeline
    signal p_sh : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_sy : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_cam : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_sc : unsigned(9 downto 0) := to_unsigned(0, 10);
    signal p_bb : unsigned(12 downto 0) := to_unsigned(0, 13);
    signal p_iu : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_gb : unsigned(6 downto 0) := to_unsigned(0, 7);
    signal p_tb : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_tr : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal i3_y_d1 : unsigned(7 downto 0) := (others => '0');
    signal i3_y_d2 : unsigned(7 downto 0) := (others => '0');
    signal i3_y_d3 : unsigned(7 downto 0) := (others => '0');
    signal i3_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal i3_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal i3_c_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_sx : unsigned(12 downto 0) := (others => '0');
    signal n_sq : unsigned(18 downto 0) := (others => '0');
    signal r_sq : unsigned(11 downto 0) := (others => '0');
    signal n_sq_d : unsigned(14 downto 0) := (others => '0');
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
    signal n_id : unsigned(7 downto 0) := (others => '0');
    signal n_id_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d6 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d7 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d8 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d9 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d10 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d11 : unsigned(7 downto 0) := (others => '0');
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
    signal n_xv : unsigned(15 downto 0) := (others => '0');
    type t_xv is array (0 to 511) of std_logic_vector(15 downto 0);
    signal r_xv : t_xv := (others => (others => '0'));
    attribute no_rw_check of r_xv : signal is true;
    signal q_xv : unsigned(15 downto 0) := (others => '0');
    signal w70 : unsigned(8 downto 0);
    signal n_xv_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_xv_d2 : unsigned(15 downto 0) := (others => '0');
    signal n_iz : unsigned(7 downto 0) := (others => '0');
    signal w71 : unsigned(3 downto 0);
    signal w72 : unsigned(7 downto 0);
    signal n_xw : unsigned(15 downto 0) := (others => '0');
    type t_xw is array (0 to 511) of std_logic_vector(15 downto 0);
    signal r_xw : t_xw := (others => (others => '0'));
    attribute no_rw_check of r_xw : signal is true;
    signal q_xw : unsigned(15 downto 0) := (others => '0');
    signal w73 : unsigned(8 downto 0);
    signal n_xp : unsigned(11 downto 0) := (others => '0');
    signal n_k_0 : unsigned(12 downto 0) := (others => '0');
    signal w74 : unsigned(3 downto 0);
    signal w75 : unsigned(12 downto 0);
    signal n_k_1 : unsigned(12 downto 0) := (others => '0');
    signal w76 : unsigned(3 downto 0);
    signal w77 : unsigned(12 downto 0);
    signal n_d : unsigned(8 downto 0) := (others => '0');
    signal w78 : unsigned(13 downto 0);
    signal w79 : unsigned(8 downto 0);
    signal w80 : unsigned(13 downto 0);
    signal w81 : unsigned(8 downto 0);
    signal n_k : unsigned(9 downto 0) := (others => '0');
    signal w82 : unsigned(16 downto 0);
    signal w83 : unsigned(16 downto 0);
    signal w84 : unsigned(9 downto 0);
    signal n_pa : unsigned(11 downto 0) := (others => '0');
    signal w85 : unsigned(7 downto 0);
    signal w86 : unsigned(0 downto 0);
    signal w87 : unsigned(11 downto 0);
    signal w88 : unsigned(11 downto 0);
    signal n_pa_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_pa_d2 : unsigned(11 downto 0) := (others => '0');
    signal n_pa_d3 : unsigned(11 downto 0) := (others => '0');
    signal n_pa_d4 : unsigned(11 downto 0) := (others => '0');
    signal n_gs : unsigned(6 downto 0) := (others => '0');
    signal w89 : unsigned(6 downto 0);
    signal w90 : unsigned(6 downto 0);
    signal n_gs_d1 : unsigned(6 downto 0) := (others => '0');
    signal n_gs_d2 : unsigned(6 downto 0) := (others => '0');
    signal n_gs_d3 : unsigned(6 downto 0) := (others => '0');
    signal n_gs_d4 : unsigned(6 downto 0) := (others => '0');
    signal n_gs_d5 : unsigned(6 downto 0) := (others => '0');
    signal n_gs_d6 : unsigned(6 downto 0) := (others => '0');
    signal n_gs_d7 : unsigned(6 downto 0) := (others => '0');
    signal n_gs_d8 : unsigned(6 downto 0) := (others => '0');
    signal n_o_0 : unsigned(12 downto 0) := (others => '0');
    signal w91 : unsigned(3 downto 0);
    signal w92 : unsigned(12 downto 0);
    signal n_o_1 : unsigned(12 downto 0) := (others => '0');
    signal w93 : unsigned(3 downto 0);
    signal w94 : unsigned(12 downto 0);
    signal n_o_2 : unsigned(9 downto 0) := (others => '0');
    signal w95 : unsigned(0 downto 0);
    signal w96 : unsigned(9 downto 0);
    signal n_o_2_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_o_s32 : unsigned(16 downto 0) := (others => '0');
    signal w97 : unsigned(16 downto 0);
    signal w98 : unsigned(16 downto 0);
    signal n_o : unsigned(12 downto 0) := (others => '0');
    signal w99 : unsigned(17 downto 0);
    signal w100 : unsigned(17 downto 0);
    signal w101 : unsigned(12 downto 0);
    signal n_pb : unsigned(13 downto 0) := (others => '0');
    signal w102 : unsigned(13 downto 0);
    signal w103 : unsigned(0 downto 0);
    signal w104 : unsigned(10 downto 0);
    signal w105 : unsigned(13 downto 0);
    signal n_um_0 : unsigned(13 downto 0) := (others => '0');
    signal w106 : unsigned(0 downto 0);
    signal w107 : unsigned(10 downto 0);
    signal w108 : unsigned(9 downto 0);
    signal w109 : unsigned(7 downto 0);
    signal w110 : unsigned(3 downto 0);
    signal w111 : unsigned(13 downto 0);
    signal n_um_1 : unsigned(13 downto 0) := (others => '0');
    signal w112 : unsigned(3 downto 0);
    signal w113 : unsigned(13 downto 0);
    signal n_pl : unsigned(15 downto 0) := (others => '0');
    signal w114 : unsigned(14 downto 0);
    signal w115 : unsigned(15 downto 0);
    signal n_m : unsigned(15 downto 0) := (others => '0');
    signal r_m, r_m0 : unsigned(15 downto 0) := (others => '0');
    signal n_um : unsigned(10 downto 0) := (others => '0');
    signal w116 : unsigned(17 downto 0);
    signal w117 : unsigned(17 downto 0);
    signal w118 : unsigned(10 downto 0);
    signal n_fo_d : unsigned(16 downto 0) := (others => '0');
    signal w119 : unsigned(13 downto 0);
    signal w120 : unsigned(0 downto 0);
    signal w121 : unsigned(0 downto 0);
    signal w122 : unsigned(15 downto 0);
    signal w123 : unsigned(0 downto 0);
    signal w124 : unsigned(0 downto 0);
    signal w125 : unsigned(17 downto 0);
    signal w126 : unsigned(16 downto 0);
    signal n_u2 : unsigned(5 downto 0) := (others => '0');
    signal w127 : unsigned(5 downto 0);
    signal w128 : unsigned(0 downto 0);
    signal w129 : unsigned(0 downto 0);
    signal w130 : unsigned(5 downto 0);
    signal w131 : unsigned(4 downto 0);
    signal w132 : unsigned(2 downto 0);
    signal w133 : unsigned(5 downto 0);
    signal n_u : unsigned(4 downto 0) := (others => '0');
    signal w134 : unsigned(0 downto 0);
    signal w135 : unsigned(5 downto 0);
    signal w136 : unsigned(0 downto 0);
    signal w137 : unsigned(4 downto 0);
    signal n_fo_r : unsigned(13 downto 0) := (others => '0');
    signal w138 : unsigned(13 downto 0);
    signal w139 : unsigned(14 downto 0);
    signal w140 : unsigned(0 downto 0);
    signal w141 : unsigned(0 downto 0);
    signal w142 : unsigned(14 downto 0);
    signal w143 : unsigned(0 downto 0);
    signal w144 : unsigned(0 downto 0);
    signal w145 : unsigned(16 downto 0);
    signal w146 : unsigned(15 downto 0);
    signal w147 : unsigned(13 downto 0);
    signal n_uu : unsigned(5 downto 0) := (others => '0');
    signal w148 : unsigned(0 downto 0);
    signal w149 : unsigned(5 downto 0);
    signal n_lye : unsigned(9 downto 0) := (others => '0');
    signal w150 : unsigned(10 downto 0);
    signal w151 : unsigned(9 downto 0);
    signal w152 : unsigned(0 downto 0);
    signal w153 : unsigned(10 downto 0);
    signal w154 : unsigned(9 downto 0);
    signal n_lyo : unsigned(9 downto 0) := (others => '0');
    signal w155 : unsigned(9 downto 0);
    signal n_lyf : unsigned(3 downto 0) := (others => '0');
    signal w156 : unsigned(2 downto 0);
    signal w157 : unsigned(0 downto 0);
    signal w158 : unsigned(2 downto 0);
    signal w159 : unsigned(0 downto 0);
    signal w160 : unsigned(3 downto 0);
    signal n_lyf_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_lyf_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_lyf_d3 : unsigned(3 downto 0) := (others => '0');
    signal n_lc_t : unsigned(12 downto 0) := (others => '0');
    signal w161 : unsigned(12 downto 0);
    signal w162 : unsigned(13 downto 0);
    signal w163 : unsigned(3 downto 0);
    signal w164 : unsigned(3 downto 0);
    signal w165 : unsigned(3 downto 0);
    signal w166 : unsigned(14 downto 0);
    signal w167 : unsigned(12 downto 0);
    signal n_rd : unsigned(5 downto 0) := (others => '0');
    signal w168 : unsigned(5 downto 0);
    signal n_lce : unsigned(7 downto 0) := (others => '0');
    signal w169 : unsigned(8 downto 0);
    signal w170 : unsigned(7 downto 0);
    signal w171 : unsigned(0 downto 0);
    signal w172 : unsigned(8 downto 0);
    signal w173 : unsigned(7 downto 0);
    signal n_lco : unsigned(7 downto 0) := (others => '0');
    signal w174 : unsigned(7 downto 0);
    signal n_lcf : unsigned(4 downto 0) := (others => '0');
    signal w175 : unsigned(3 downto 0);
    signal w176 : unsigned(0 downto 0);
    signal w177 : unsigned(3 downto 0);
    signal w178 : unsigned(0 downto 0);
    signal w179 : unsigned(4 downto 0);
    signal n_lcf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_lcf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_lcf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_gn_0 : unsigned(10 downto 0) := (others => '0');
    signal w180 : unsigned(3 downto 0);
    signal w181 : unsigned(10 downto 0);
    signal n_gn_1 : unsigned(8 downto 0) := (others => '0');
    signal w182 : unsigned(1 downto 0);
    signal w183 : unsigned(8 downto 0);
    signal n_lyq0 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq1 : unsigned(7 downto 0) := (others => '0');
    signal n_xo : unsigned(1 downto 0) := (others => '0');
    signal n_xox : unsigned(1 downto 0) := (others => '0');
    signal n_gn : unsigned(7 downto 0) := (others => '0');
    signal w184 : unsigned(12 downto 0);
    signal w185 : unsigned(12 downto 0);
    signal w186 : unsigned(7 downto 0);
    signal n_gn_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_gn_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_gn_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_gn_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_gn_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_ly_d : unsigned(8 downto 0) := (others => '0');
    signal w187 : unsigned(8 downto 0);
    signal n_lc0 : unsigned(7 downto 0) := (others => '0');
    signal w188 : unsigned(0 downto 0);
    signal n_lc0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_lc0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_lc0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_lc1 : unsigned(7 downto 0) := (others => '0');
    signal w189 : unsigned(0 downto 0);
    signal n_ly_m_0 : unsigned(10 downto 0) := (others => '0');
    signal w190 : unsigned(1 downto 0);
    signal w191 : unsigned(10 downto 0);
    signal n_ly_m_1 : unsigned(10 downto 0) := (others => '0');
    signal w192 : unsigned(1 downto 0);
    signal w193 : unsigned(10 downto 0);
    signal n_lc_d : unsigned(8 downto 0) := (others => '0');
    signal w194 : unsigned(8 downto 0);
    signal n_ly_m : unsigned(8 downto 0) := (others => '0');
    signal w195 : unsigned(12 downto 0);
    signal w196 : unsigned(12 downto 0);
    signal w197 : unsigned(8 downto 0);
    signal n_lc_m_0 : unsigned(11 downto 0) := (others => '0');
    signal w198 : unsigned(2 downto 0);
    signal w199 : unsigned(11 downto 0);
    signal n_lc_m_1 : unsigned(10 downto 0) := (others => '0');
    signal w200 : unsigned(1 downto 0);
    signal w201 : unsigned(10 downto 0);
    signal n_ly : unsigned(7 downto 0) := (others => '0');
    signal w202 : unsigned(9 downto 0);
    signal w203 : unsigned(7 downto 0);
    signal n_lc_m : unsigned(8 downto 0) := (others => '0');
    signal w204 : unsigned(13 downto 0);
    signal w205 : unsigned(13 downto 0);
    signal w206 : unsigned(8 downto 0);
    signal n_lc : unsigned(7 downto 0) := (others => '0');
    signal w207 : unsigned(9 downto 0);
    signal w208 : unsigned(7 downto 0);
    signal n_y5 : unsigned(8 downto 0) := (others => '0');
    signal w209 : unsigned(2 downto 0);
    signal w210 : unsigned(8 downto 0);
    signal n_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w211 : unsigned(3 downto 0);
    signal w212 : unsigned(11 downto 0);
    signal n_yg_1 : unsigned(11 downto 0) := (others => '0');
    signal w213 : unsigned(3 downto 0);
    signal w214 : unsigned(11 downto 0);
    signal n_cg_0 : unsigned(11 downto 0) := (others => '0');
    signal w215 : unsigned(3 downto 0);
    signal w216 : unsigned(11 downto 0);
    signal n_cg_1 : unsigned(11 downto 0) := (others => '0');
    signal w217 : unsigned(3 downto 0);
    signal w218 : unsigned(11 downto 0);
    signal n_yg : unsigned(9 downto 0) := (others => '0');
    signal w219 : unsigned(15 downto 0);
    signal w220 : unsigned(16 downto 0);
    signal w221 : unsigned(9 downto 0);
    signal n_cg : unsigned(8 downto 0) := (others => '0');
    signal w222 : unsigned(15 downto 0);
    signal w223 : unsigned(15 downto 0);
    signal w224 : unsigned(8 downto 0);
    signal n_cg_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_cg_d2 : unsigned(8 downto 0) := (others => '0');
    signal n_cg_d3 : unsigned(8 downto 0) := (others => '0');
    signal n_yo : unsigned(7 downto 0) := (others => '0');
    signal w225 : unsigned(0 downto 0);
    signal w226 : unsigned(1 downto 0);
    signal w227 : unsigned(0 downto 0);
    signal w228 : unsigned(7 downto 0);
    signal n_yo_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_yo_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_yo_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_yo_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_yo_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_yo_d6 : unsigned(7 downto 0) := (others => '0');
    signal n_xoxx : unsigned(1 downto 0) := (others => '0');
    signal n_ct_0 : unsigned(11 downto 0) := (others => '0');
    signal w229 : unsigned(0 downto 0);
    signal w230 : unsigned(7 downto 0);
    signal w231 : unsigned(3 downto 0);
    signal w232 : unsigned(11 downto 0);
    signal n_ct_1 : unsigned(11 downto 0) := (others => '0');
    signal w233 : unsigned(3 downto 0);
    signal w234 : unsigned(11 downto 0);
    signal n_ct : unsigned(6 downto 0) := (others => '0');
    signal w235 : unsigned(15 downto 0);
    signal w236 : unsigned(15 downto 0);
    signal w237 : unsigned(6 downto 0);
    signal n_co : unsigned(7 downto 0) := (others => '0');
    signal w238 : unsigned(9 downto 0);
    signal w239 : unsigned(0 downto 0);
    signal w240 : unsigned(7 downto 0);
    signal n_co_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_co_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_co_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_co_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_z_a : unsigned(8 downto 0) := (others => '0');
    signal w241 : unsigned(8 downto 0);
    signal n_z_ca : unsigned(8 downto 0) := (others => '0');
    signal w242 : unsigned(8 downto 0);
    signal n_z_s : unsigned(9 downto 0) := (others => '0');
    signal w243 : unsigned(8 downto 0);
    signal w244 : unsigned(9 downto 0);
    signal n_z_c : unsigned(7 downto 0) := (others => '0');
    signal w245 : unsigned(8 downto 0);
    signal w246 : unsigned(9 downto 0);
    signal w247 : unsigned(7 downto 0);
    signal n_z_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_3 : unsigned(11 downto 0) := (others => '0');
    signal w248 : unsigned(10 downto 0);
    signal w249 : unsigned(11 downto 0);
    signal n_z_0 : unsigned(8 downto 0) := (others => '0');
    signal w250 : unsigned(8 downto 0);
    signal n_xoxxx : unsigned(1 downto 0) := (others => '0');
    signal n_oy : unsigned(9 downto 0) := (others => '0');
    signal w251 : unsigned(12 downto 0);
    signal w252 : unsigned(12 downto 0);
    signal w253 : unsigned(9 downto 0);
    signal w254 : unsigned(12 downto 0);
    signal w255 : unsigned(9 downto 0);
    signal w256 : unsigned(0 downto 0);
    signal w257 : unsigned(0 downto 0);
    signal w258 : unsigned(0 downto 0);
    signal w259 : unsigned(6 downto 0);
    signal w260 : unsigned(9 downto 0);
    signal n_ou : unsigned(9 downto 0) := (others => '0');
    signal w261 : unsigned(0 downto 0);
    signal w262 : unsigned(7 downto 0);
    signal w263 : unsigned(0 downto 0);
    signal w264 : unsigned(0 downto 0);
    signal w265 : unsigned(6 downto 0);
    signal w266 : unsigned(0 downto 0);
    signal w267 : unsigned(0 downto 0);
    signal w268 : unsigned(9 downto 0);
    signal w269 : unsigned(9 downto 0);
    signal w270 : unsigned(9 downto 0);
    signal n_ov : unsigned(9 downto 0) := (others => '0');
    signal w271 : unsigned(7 downto 0);
    signal w272 : unsigned(0 downto 0);
    signal w273 : unsigned(0 downto 0);
    signal w274 : unsigned(6 downto 0);
    signal w275 : unsigned(0 downto 0);
    signal w276 : unsigned(0 downto 0);
    signal w277 : unsigned(9 downto 0);
    signal w278 : unsigned(9 downto 0);
    signal w279 : unsigned(9 downto 0);

    -- the strips' pipeline
    signal p_pit : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_nit : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_fi : unsigned(8 downto 0) := to_unsigned(0, 9);
    signal p_w1 : unsigned(11 downto 0) := to_unsigned(0, 12);
    signal p_w2 : unsigned(11 downto 0) := to_unsigned(0, 12);
    signal p_w3 : unsigned(11 downto 0) := to_unsigned(0, 12);
    signal p_al1 : unsigned(12 downto 0) := to_unsigned(0, 13);
    signal p_al2 : unsigned(12 downto 0) := to_unsigned(0, 13);
    signal p_al3 : unsigned(12 downto 0) := to_unsigned(0, 13);
    signal p_a1 : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_a2 : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_a3 : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_b0 : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_pw : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_fl : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_hw : unsigned(9 downto 0) := to_unsigned(0, 10);
    signal p_kb : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_ks : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_ey : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_gl : unsigned(6 downto 0) := to_unsigned(0, 7);
    signal p_ge : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal i_slot_d1 : unsigned(5 downto 0) := (others => '0');
    signal i_slot_d2 : unsigned(5 downto 0) := (others => '0');
    signal i_slot_d3 : unsigned(5 downto 0) := (others => '0');
    signal i_slot_d4 : unsigned(5 downto 0) := (others => '0');
    signal i_slot_d5 : unsigned(5 downto 0) := (others => '0');
    signal i_slot_d6 : unsigned(5 downto 0) := (others => '0');
    signal i_run_d1 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d2 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d3 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d4 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d5 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d6 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d7 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d8 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d9 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d10 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d11 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d12 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d13 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d14 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d15 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d16 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d17 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d18 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d19 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d20 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d21 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d22 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d23 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d24 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d25 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d26 : unsigned(0 downto 0) := (others => '0');
    signal k_i : unsigned(8 downto 0) := (others => '0');
    signal v0 : unsigned(9 downto 0);
    signal v1 : unsigned(8 downto 0);
    signal k_i_d1 : unsigned(8 downto 0) := (others => '0');
    signal k_i_d2 : unsigned(8 downto 0) := (others => '0');
    signal k_i_d3 : unsigned(8 downto 0) := (others => '0');
    signal k_i_d4 : unsigned(8 downto 0) := (others => '0');
    signal k_i_d5 : unsigned(8 downto 0) := (others => '0');
    signal k_i_d6 : unsigned(8 downto 0) := (others => '0');
    signal k_i_d7 : unsigned(8 downto 0) := (others => '0');
    signal k_i_d8 : unsigned(8 downto 0) := (others => '0');
    signal k_i_d9 : unsigned(8 downto 0) := (others => '0');
    signal k_i_d10 : unsigned(8 downto 0) := (others => '0');
    signal k_i_d11 : unsigned(8 downto 0) := (others => '0');
    signal k_i_d12 : unsigned(8 downto 0) := (others => '0');
    signal k_i_d13 : unsigned(8 downto 0) := (others => '0');
    signal k_i_d14 : unsigned(8 downto 0) := (others => '0');
    signal k_i_d15 : unsigned(8 downto 0) := (others => '0');
    signal k_i_d16 : unsigned(8 downto 0) := (others => '0');
    signal k_i_d17 : unsigned(8 downto 0) := (others => '0');
    signal k_i_d18 : unsigned(8 downto 0) := (others => '0');
    signal k_i_d19 : unsigned(8 downto 0) := (others => '0');
    signal k_i_d20 : unsigned(8 downto 0) := (others => '0');
    signal k_i_d21 : unsigned(8 downto 0) := (others => '0');
    signal k_i_d22 : unsigned(8 downto 0) := (others => '0');
    signal k_al : unsigned(12 downto 0) := (others => '0');
    signal v2 : unsigned(1 downto 0);
    signal v3 : unsigned(0 downto 0);
    signal v4 : unsigned(0 downto 0);
    signal v5 : unsigned(12 downto 0);
    signal v6 : unsigned(12 downto 0);
    signal k_al_d1 : unsigned(12 downto 0) := (others => '0');
    signal k_am_0 : unsigned(16 downto 0) := (others => '0');
    signal v7 : unsigned(3 downto 0);
    signal v8 : unsigned(16 downto 0);
    signal k_am_1 : unsigned(16 downto 0) := (others => '0');
    signal v9 : unsigned(3 downto 0);
    signal v10 : unsigned(16 downto 0);
    signal k_am_2 : unsigned(13 downto 0) := (others => '0');
    signal v11 : unsigned(0 downto 0);
    signal v12 : unsigned(13 downto 0);
    signal k_am_s9 : unsigned(20 downto 0) := (others => '0');
    signal v13 : unsigned(20 downto 0);
    signal v14 : unsigned(20 downto 0);
    signal k_w : unsigned(11 downto 0) := (others => '0');
    signal v15 : unsigned(1 downto 0);
    signal v16 : unsigned(0 downto 0);
    signal v17 : unsigned(0 downto 0);
    signal v18 : unsigned(11 downto 0);
    signal v19 : unsigned(11 downto 0);
    signal k_am : unsigned(21 downto 0) := (others => '0');
    signal v20 : unsigned(21 downto 0);
    signal v21 : unsigned(21 downto 0);
    signal k_ph : unsigned(11 downto 0) := (others => '0');
    signal v22 : unsigned(12 downto 0);
    signal v23 : unsigned(11 downto 0);
    signal v24 : unsigned(12 downto 0);
    signal v25 : unsigned(11 downto 0);
    signal k_ph_d1 : unsigned(11 downto 0) := (others => '0');
    signal k_ph_d2 : unsigned(11 downto 0) := (others => '0');
    signal k_ph_d3 : unsigned(11 downto 0) := (others => '0');
    signal k_ph_d4 : unsigned(11 downto 0) := (others => '0');
    signal k_ph_d5 : unsigned(11 downto 0) := (others => '0');
    signal k_s2_0 : unsigned(14 downto 0) := (others => '0');
    signal v26 : unsigned(9 downto 0);
    signal v27 : unsigned(0 downto 0);
    signal v28 : unsigned(0 downto 0);
    signal v29 : unsigned(9 downto 0);
    signal v30 : unsigned(14 downto 0);
    signal k_s2_1 : unsigned(11 downto 0) := (others => '0');
    signal v31 : unsigned(11 downto 0);
    signal k_s2 : unsigned(10 downto 0) := (others => '0');
    signal v32 : unsigned(19 downto 0);
    signal v33 : unsigned(19 downto 0);
    signal v34 : unsigned(10 downto 0);
    signal k_aa : unsigned(10 downto 0) := (others => '0');
    signal v35 : unsigned(1 downto 0);
    signal v36 : unsigned(0 downto 0);
    signal v37 : unsigned(0 downto 0);
    signal v38 : unsigned(10 downto 0);
    signal v39 : unsigned(10 downto 0);
    signal k_z_0 : unsigned(14 downto 0) := (others => '0');
    signal v40 : unsigned(10 downto 0);
    signal v41 : unsigned(3 downto 0);
    signal v42 : unsigned(14 downto 0);
    signal k_z_1 : unsigned(14 downto 0) := (others => '0');
    signal v43 : unsigned(3 downto 0);
    signal v44 : unsigned(14 downto 0);
    signal k_z_2 : unsigned(13 downto 0) := (others => '0');
    signal v45 : unsigned(2 downto 0);
    signal v46 : unsigned(13 downto 0);
    signal k_z_2_d1 : unsigned(13 downto 0) := (others => '0');
    signal k_z_s19 : unsigned(18 downto 0) := (others => '0');
    signal v47 : unsigned(18 downto 0);
    signal v48 : unsigned(18 downto 0);
    signal k_z : unsigned(10 downto 0) := (others => '0');
    signal v49 : unsigned(21 downto 0);
    signal v50 : unsigned(21 downto 0);
    signal v51 : unsigned(10 downto 0);
    signal k_zs : unsigned(11 downto 0) := (others => '0');
    signal v52 : unsigned(0 downto 0);
    signal v53 : unsigned(11 downto 0);
    signal v54 : unsigned(0 downto 0);
    signal v55 : unsigned(11 downto 0);
    signal k_zs_d1 : unsigned(11 downto 0) := (others => '0');
    signal k_zs_d2 : unsigned(11 downto 0) := (others => '0');
    signal k_zs_d3 : unsigned(11 downto 0) := (others => '0');
    signal k_z2 : unsigned(12 downto 0) := (others => '0');
    signal v56 : unsigned(12 downto 0);
    signal k_z3 : unsigned(13 downto 0) := (others => '0');
    signal v57 : unsigned(13 downto 0);
    signal k_ra : unsigned(12 downto 0) := (others => '0');
    signal v58 : unsigned(3 downto 0);
    signal v59 : unsigned(12 downto 0);
    signal k_rb : unsigned(12 downto 0) := (others => '0');
    signal v60 : unsigned(3 downto 0);
    signal v61 : unsigned(12 downto 0);
    signal k_b1 : unsigned(13 downto 0) := (others => '0');
    signal v62 : unsigned(13 downto 0);
    signal k_b1_d1 : unsigned(13 downto 0) := (others => '0');
    signal k_rn : unsigned(12 downto 0) := (others => '0');
    signal v63 : unsigned(12 downto 0);
    signal k_rn_d1 : unsigned(12 downto 0) := (others => '0');
    signal k_rn_d2 : unsigned(12 downto 0) := (others => '0');
    signal k_rn_d3 : unsigned(12 downto 0) := (others => '0');
    signal k_rn_d4 : unsigned(12 downto 0) := (others => '0');
    signal k_rn_d5 : unsigned(12 downto 0) := (others => '0');
    signal k_rn_d6 : unsigned(12 downto 0) := (others => '0');
    signal k_rn_d7 : unsigned(12 downto 0) := (others => '0');
    signal k_rn_d8 : unsigned(12 downto 0) := (others => '0');
    signal k_rn_d9 : unsigned(12 downto 0) := (others => '0');
    signal k_rn_d10 : unsigned(12 downto 0) := (others => '0');
    signal k_rn_d11 : unsigned(12 downto 0) := (others => '0');
    signal k_rn_d12 : unsigned(12 downto 0) := (others => '0');
    signal k_bj_0 : unsigned(16 downto 0) := (others => '0');
    signal v64 : unsigned(3 downto 0);
    signal v65 : unsigned(3 downto 0);
    signal v66 : unsigned(3 downto 0);
    signal v67 : unsigned(16 downto 0);
    signal k_bn : unsigned(12 downto 0) := (others => '0');
    signal v68 : unsigned(10 downto 0);
    signal v69 : unsigned(14 downto 0);
    signal v70 : unsigned(12 downto 0);
    signal k_bn_d1 : unsigned(12 downto 0) := (others => '0');
    signal k_bn_d2 : unsigned(12 downto 0) := (others => '0');
    signal k_bn_d3 : unsigned(12 downto 0) := (others => '0');
    signal k_bn_d4 : unsigned(12 downto 0) := (others => '0');
    signal k_bn_d5 : unsigned(12 downto 0) := (others => '0');
    signal k_bn_d6 : unsigned(12 downto 0) := (others => '0');
    signal k_bn_d7 : unsigned(12 downto 0) := (others => '0');
    signal k_bn_d8 : unsigned(12 downto 0) := (others => '0');
    signal k_bn_d9 : unsigned(12 downto 0) := (others => '0');
    signal k_bp : unsigned(7 downto 0) := (others => '0');
    signal v71 : unsigned(0 downto 0);
    signal v72 : unsigned(0 downto 0);
    signal v73 : unsigned(11 downto 0);
    signal v74 : unsigned(7 downto 0);
    signal k_v_0 : unsigned(11 downto 0) := (others => '0');
    signal v75 : unsigned(3 downto 0);
    signal v76 : unsigned(11 downto 0);
    signal k_v_1 : unsigned(11 downto 0) := (others => '0');
    signal v77 : unsigned(3 downto 0);
    signal v78 : unsigned(11 downto 0);
    signal k_v : unsigned(8 downto 0) := (others => '0');
    signal v79 : unsigned(15 downto 0);
    signal v80 : unsigned(15 downto 0);
    signal v81 : unsigned(8 downto 0);
    signal k_v1 : unsigned(9 downto 0) := (others => '0');
    signal v82 : unsigned(4 downto 0);
    signal v83 : unsigned(9 downto 0);
    signal k_v2 : unsigned(4 downto 0) := (others => '0');
    signal v84 : unsigned(4 downto 0);
    signal v85 : unsigned(0 downto 0);
    signal v86 : unsigned(9 downto 0);
    signal v87 : unsigned(8 downto 0);
    signal v88 : unsigned(9 downto 0);
    signal v89 : unsigned(0 downto 0);
    signal v90 : unsigned(3 downto 0);
    signal v91 : unsigned(0 downto 0);
    signal v92 : unsigned(4 downto 0);
    signal k_sh_0 : unsigned(9 downto 0) := (others => '0');
    signal v93 : unsigned(9 downto 0);
    signal k_sh_1 : unsigned(0 downto 0) := (others => '0');
    signal v94 : unsigned(0 downto 0);
    signal k_el : unsigned(4 downto 0) := (others => '0');
    signal v95 : unsigned(4 downto 0);
    signal v96 : unsigned(5 downto 0);
    signal v97 : unsigned(4 downto 0);
    signal v98 : unsigned(4 downto 0);
    signal k_xi_0 : unsigned(14 downto 0) := (others => '0');
    signal v99 : unsigned(3 downto 0);
    signal v100 : unsigned(14 downto 0);
    signal k_xi_1 : unsigned(14 downto 0) := (others => '0');
    signal v101 : unsigned(3 downto 0);
    signal v102 : unsigned(14 downto 0);
    signal k_sh : unsigned(4 downto 0) := (others => '0');
    signal v103 : unsigned(8 downto 0);
    signal v104 : unsigned(9 downto 0);
    signal v105 : unsigned(4 downto 0);
    signal k_ge2_0 : unsigned(9 downto 0) := (others => '0');
    signal v106 : unsigned(3 downto 0);
    signal v107 : unsigned(9 downto 0);
    signal k_ge2_1 : unsigned(6 downto 0) := (others => '0');
    signal v108 : unsigned(0 downto 0);
    signal v109 : unsigned(6 downto 0);
    signal k_xi_2 : unsigned(11 downto 0) := (others => '0');
    signal v110 : unsigned(0 downto 0);
    signal v111 : unsigned(11 downto 0);
    signal k_xi_s33 : unsigned(18 downto 0) := (others => '0');
    signal v112 : unsigned(18 downto 0);
    signal v113 : unsigned(18 downto 0);
    signal k_wf : unsigned(5 downto 0) := (others => '0');
    signal v114 : unsigned(3 downto 0);
    signal v115 : unsigned(5 downto 0);
    signal k_sk_0 : unsigned(8 downto 0) := (others => '0');
    signal v116 : unsigned(3 downto 0);
    signal v117 : unsigned(8 downto 0);
    signal k_sk_1 : unsigned(4 downto 0) := (others => '0');
    signal v118 : unsigned(0 downto 0);
    signal v119 : unsigned(4 downto 0);
    signal k_ge2 : unsigned(6 downto 0) := (others => '0');
    signal v120 : unsigned(10 downto 0);
    signal v121 : unsigned(10 downto 0);
    signal v122 : unsigned(6 downto 0);
    signal k_xi : unsigned(17 downto 0) := (others => '0');
    signal v123 : unsigned(19 downto 0);
    signal v124 : unsigned(19 downto 0);
    signal v125 : unsigned(17 downto 0);
    signal k_xi_d1 : unsigned(17 downto 0) := (others => '0');
    signal k_wd_0 : unsigned(12 downto 0) := (others => '0');
    signal v126 : unsigned(3 downto 0);
    signal v127 : unsigned(12 downto 0);
    signal k_wd_1 : unsigned(10 downto 0) := (others => '0');
    signal v128 : unsigned(1 downto 0);
    signal v129 : unsigned(10 downto 0);
    signal k_sk : unsigned(4 downto 0) := (others => '0');
    signal v130 : unsigned(8 downto 0);
    signal v131 : unsigned(9 downto 0);
    signal v132 : unsigned(4 downto 0);
    signal k_g1 : unsigned(8 downto 0) := (others => '0');
    signal v133 : unsigned(8 downto 0);
    signal k_xs : unsigned(18 downto 0) := (others => '0');
    signal v134 : unsigned(12 downto 0);
    signal v135 : unsigned(18 downto 0);
    signal k_wd : unsigned(8 downto 0) := (others => '0');
    signal v136 : unsigned(14 downto 0);
    signal v137 : unsigned(14 downto 0);
    signal v138 : unsigned(8 downto 0);
    signal k_g2 : unsigned(6 downto 0) := (others => '0');
    signal v139 : unsigned(8 downto 0);
    signal v140 : unsigned(0 downto 0);
    signal v141 : unsigned(0 downto 0);
    signal v142 : unsigned(0 downto 0);
    signal v143 : unsigned(6 downto 0);
    signal k_late : unsigned(13 downto 0) := (others => '0');
    signal k_late_r : std_logic := '0';
    signal k_xw_wd : unsigned(15 downto 0) := (others => '0');
    signal v144 : unsigned(8 downto 0);
    signal v145 : unsigned(15 downto 0);
    signal k_xw_wa : unsigned(8 downto 0) := (others => '0');
    signal v146 : unsigned(7 downto 0);
    signal v147 : unsigned(8 downto 0);
    signal k_xw_we : unsigned(0 downto 0) := (others => '0');
    signal v148 : unsigned(5 downto 0);
    signal v149 : unsigned(1 downto 0);
    signal v150 : unsigned(0 downto 0);
    signal v151 : unsigned(0 downto 0);
    signal k_xv_wd : unsigned(15 downto 0) := (others => '0');
    signal v152 : unsigned(15 downto 0);
    signal v153 : unsigned(11 downto 0);
    signal v154 : unsigned(3 downto 0);
    signal v155 : unsigned(15 downto 0);
    signal k_xv_wa : unsigned(8 downto 0) := (others => '0');
    signal v156 : unsigned(8 downto 0);
    signal k_xv_we : unsigned(0 downto 0) := (others => '0');
    signal v157 : unsigned(1 downto 0);
    signal v158 : unsigned(0 downto 0);
    signal v159 : unsigned(0 downto 0);
    signal k_sx0 : unsigned(12 downto 0) := (others => '0');
    signal v160 : unsigned(18 downto 0);
    signal v161 : unsigned(16 downto 0);
    signal v162 : unsigned(12 downto 0);
    signal k_sx1 : unsigned(12 downto 0) := (others => '0');
    signal v163 : unsigned(18 downto 0);
    signal v164 : unsigned(16 downto 0);
    signal v165 : unsigned(12 downto 0);
    signal k_sid : unsigned(7 downto 0) := (others => '0');
    signal k_go : unsigned(0 downto 0) := (others => '0');
    signal v166 : unsigned(1 downto 0);
    signal v167 : unsigned(0 downto 0);
    signal v168 : unsigned(0 downto 0);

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
    o_sc <= c_ow and c_ir(4) and c_ir(0);
    o_bb <= c_ow and c_ir(3) and c_ir(2);
    o_m_0 <= c_ow and c_ir(4) and c_ir(1);
    o_m_s <= c_ow and c_ir(5) and c_ir(0);
    o_iu <= c_ow and c_ir(4) and c_ir(2);
    o_gb <= c_ow and c_ir(5) and c_ir(1);
    o_tb <= c_ow and c_ir(6) and c_ir(0);
    o_tr <= c_ow and c_ir(4) and c_ir(3);
    o_pit <= c_ow and c_ir(5) and c_ir(2);
    o_nit <= c_ow and c_ir(6) and c_ir(1);
    o_fi <= c_ow and c_ir(7) and c_ir(0);
    o_w1 <= c_ow and c_ir(5) and c_ir(3);
    o_w2 <= c_ow and c_ir(6) and c_ir(2);
    o_w3 <= c_ow and c_ir(7) and c_ir(1);
    o_al1 <= c_ow and c_ir(8) and c_ir(0);
    o_al2 <= c_ow and c_ir(5) and c_ir(4);
    o_al3 <= c_ow and c_ir(6) and c_ir(3);
    o_a1 <= c_ow and c_ir(7) and c_ir(2);
    o_a2 <= c_ow and c_ir(8) and c_ir(1);
    o_a3 <= c_ow and c_ir(6) and c_ir(4);
    o_b0 <= c_ow and c_ir(7) and c_ir(3);
    o_pw <= c_ow and c_ir(8) and c_ir(2);
    o_fl <= c_ow and c_ir(6) and c_ir(5);
    o_hw <= c_ow and c_ir(7) and c_ir(4);
    o_kb <= c_ow and c_ir(8) and c_ir(3);
    o_ks <= c_ow and c_ir(7) and c_ir(5);
    o_ey <= c_ow and c_ir(8) and c_ir(4);
    o_gl <= c_ow and c_ir(7) and c_ir(6);
    o_ge <= c_ow and c_ir(8) and c_ir(5);
    o_go <= c_ow and c_ir(8) and c_ir(6);

    ---------------------------------------------------------------------------
    -- The two lines
    ---------------------------------------------------------------------------
    s_sdv(0) <= s_sd;
    s_mdv(0) <= s_md;

    p_lw : process(clk)
        variable v_g : std_logic;
    begin
        if rising_edge(clk) then
            if p_av(C_TW) = '1' then l_x <= l_x + 1; else l_x <= (others => '0'); end if;
            l_wa <= s_lp & l_x(10 downto 1);
            l_wd <= std_logic_vector(n_x_wy);
            l_w0 <= p_av(C_TW) and not l_x(0);
            l_w1 <= p_av(C_TW) and l_x(0);
            v_g := s_sd or not l_x(1);                                      -- first pair of a group
            if l_x(0) = '0' then
                if v_g = '1' then l_su <= resize(signed(n_x_wc), 9); else l_su <= l_su + signed(n_x_wc); end if;
            else
                if v_g = '1' then l_sv <= resize(signed(n_x_wc), 9); else l_sv <= l_sv + signed(n_x_wc); end if;
            end if;
            if l_x(0) = '0' and v_g = '1' then l_sy <= "00" & n_x_wy; else l_sy <= l_sy + n_x_wy; end if;
            l_ge <= p_av(C_TW) and l_x(0) and (s_sd or l_x(1));
            l_kw <= l_ge;
            if s_sd = '1' then
                l_kd <= std_logic_vector(l_sy(8 downto 1)) & std_logic_vector(l_su(7 downto 0)) & std_logic_vector(l_sv(7 downto 0));
            else
                l_kd <= std_logic_vector(l_sy(9 downto 2)) & std_logic_vector(l_su(8 downto 1)) & std_logic_vector(l_sv(8 downto 1));
            end if;
            if s_tick = '1' then
                l_ka <= to_unsigned(1, 9);
            elsif l_kw = '1' then
                l_ka <= l_ka + 1;
            end if;
            if s_fld = '1' then
                s_l0 <= "1";
            elsif s_tick = '1' then
                s_l0 <= "0";
            end if;
        end if;
    end process;

    p_lm : process(clk)
    begin
        if rising_edge(clk) then
            if l_w0 = '1' then r_l0(to_integer(l_wa)) <= l_wd; end if;
            if l_w1 = '1' then r_l1(to_integer(l_wa)) <= l_wd; end if;
            -- (an even group also goes to the place after it, group 1 also to place 0: so the first and the last group stand twice)
            if l_kw = '1' and (l_ka(0) = '0' or l_ka(8 downto 1) = 0) then r_k0(to_integer(s_lp & l_ka(8 downto 1))) <= l_kd(15 downto 0); end if;
            if l_kw = '1' then r_k1(to_integer(s_lp & l_ka(8 downto 1))) <= l_kd(15 downto 0); end if;
            q_l0 <= r_l0(to_integer(not s_lp & a_l0));
            q_l1 <= r_l1(to_integer(not s_lp & a_l1));
            q_k0 <= r_k0(to_integer(not s_lp & a_k0));
            q_k1 <= r_k1(to_integer(not s_lp & a_k1));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The painter: the line is emptied (255 = nothing), then strip after strip is painted over what is there. The processor starts it (port go: which half)
    ---------------------------------------------------------------------------
    p_paint : process(clk)
        variable v_n : unsigned(7 + 2 downto 0);
    begin
        if rising_edge(clk) then
            if o_go = '1' then
                i_half <= c_a(0 downto 0);
                p_clr  <= '1';
                p_cw   <= (others => '0');
                i_run  <= "0";
            elsif p_clr = '1' then
                p_cw <= p_cw + 1;
                if p_cw = s_wm1(10 downto 3) then
                    p_clr  <= '0';
                    i_run  <= "1";
                    i_slot <= (others => '0');
                    i_item <= (others => '0');
                end if;
            elsif i_run = 1 then
                if i_slot = p_pit then
                    i_slot <= (others => '0');
                    v_n := ("00" & i_item) + 4;
                    if v_n < ("00" & p_nit) then
                        i_item <= v_n(7 downto 0);
                    elsif i_item(1 downto 0) /= 3 then
                        i_item <= to_unsigned(0, 6) & (i_item(1 downto 0) + 1);
                    else
                        i_run <= "0";
                    end if;
                else
                    i_slot <= i_slot + 1;
                end if;
            end if;
            p_cl0 <= p_clr;

            -- the strip's ends, cut at the edges of the store
            p_new <= '0';
            if k_go(0) = '1' and k_sx1(12) = '0' and (k_sx0(12) = '1' or k_sx0(11) = '0') then
                p_new <= '1';
                if k_sx0(12) = '1' then p_a <= (others => '0'); else p_a <= k_sx0(10 downto 0); end if;
                if k_sx1(11) = '1' then p_b <= (others => '1'); else p_b <= k_sx1(10 downto 0); end if;
                p_id <= std_logic_vector(k_sid);
            end if;
            p_pwe <= (others => '0');
            if p_clr = '1' then
                p_pwe <= (others => '1');
                p_pwa <= i_half & p_cw;
                p_pwd <= (others => '1');
            elsif p_bsy = '1' then
                for i in 0 to 7 loop
                    p_pwe(i) <= (p_ml(i) or not p_fst) and (p_mh(i) or not p_eql);
                end loop;
                p_pwa <= i_half & p_wd;
                p_pwd <= p_idb;
            end if;
            p_fst <= '0';
            if p_new = '1' then
                p_bsy <= '1';
                p_fst <= '1';
                p_wd  <= p_a(10 downto 3);
                p_wl  <= p_b(10 downto 3);
                p_idb <= p_id;
                for i in 0 to 7 loop
                    if i >= to_integer(p_a(2 downto 0)) then p_ml(i) <= '1'; else p_ml(i) <= '0'; end if;
                    if i <= to_integer(p_b(2 downto 0)) then p_mh(i) <= '1'; else p_mh(i) <= '0'; end if;
                end loop;
            elsif p_eql = '1' then
                p_bsy <= '0';
            else
                p_wd <= p_wd + 1;
            end if;
        end if;
    end process;
    p_eql <= '1' when p_wd = p_wl else '0';

    p_pmem : process(clk)
    begin
        if rising_edge(clk) then
            if p_pwe(0) = '1' then r_p0(to_integer(p_pwa)) <= p_pwd; end if;
            q_p(0) <= unsigned(r_p0(to_integer(p_pra)));
            if p_pwe(1) = '1' then r_p1(to_integer(p_pwa)) <= p_pwd; end if;
            q_p(1) <= unsigned(r_p1(to_integer(p_pra)));
            if p_pwe(2) = '1' then r_p2(to_integer(p_pwa)) <= p_pwd; end if;
            q_p(2) <= unsigned(r_p2(to_integer(p_pra)));
            if p_pwe(3) = '1' then r_p3(to_integer(p_pwa)) <= p_pwd; end if;
            q_p(3) <= unsigned(r_p3(to_integer(p_pra)));
            if p_pwe(4) = '1' then r_p4(to_integer(p_pwa)) <= p_pwd; end if;
            q_p(4) <= unsigned(r_p4(to_integer(p_pra)));
            if p_pwe(5) = '1' then r_p5(to_integer(p_pwa)) <= p_pwd; end if;
            q_p(5) <= unsigned(r_p5(to_integer(p_pra)));
            if p_pwe(6) = '1' then r_p6(to_integer(p_pwa)) <= p_pwd; end if;
            q_p(6) <= unsigned(r_p6(to_integer(p_pra)));
            if p_pwe(7) = '1' then r_p7(to_integer(p_pwa)) <= p_pwd; end if;
            q_p(7) <= unsigned(r_p7(to_integer(p_pra)));
        end if;
    end process;

    v0 <= f_zx(i_item, 10) + f_sx(p_fi, 10);
    v1 <= v0(8 downto 0);
    v2 <= i_slot(1 downto 0);
    v3 <= v2(1 downto 1);
    v4 <= v2(0 downto 0);
    v5 <= p_al2 when v4(0) = '1' else p_al1;
    v6 <= p_al3 when v3(0) = '1' else v5;
    v7 <= k_i(3 downto 0);
    v8 <= f_row(k_al, '0', v7, '0', 17);
    v9 <= k_i(7 downto 4);
    v10 <= f_row(k_al, '0', v9, '0', 17);
    v11 <= k_i_d1(8 downto 8);
    v12 <= f_row(k_al_d1, '0', v11, '1', 14);
    v13 <= k_am_1 & "0000";
    v14 <= f_zx(k_am_0, 21) + v13;
    v15 <= i_slot_d3(1 downto 0);
    v16 <= v15(1 downto 1);
    v17 <= v15(0 downto 0);
    v18 <= p_w2 when v17(0) = '1' else p_w1;
    v19 <= p_w3 when v16(0) = '1' else v18;
    v20 <= k_am_2 & "00000000";
    v21 <= f_zx(k_am_s9, 22) + v20;
    v22 <= k_am(12 downto 0);
    v23 <= v22(12 downto 1);
    v24 <= f_zx(k_w, 13) + f_zx(v23, 13);
    v25 <= v24(11 downto 0);
    v26 <= k_ph(9 downto 0);
    v27 <= k_ph(10 downto 10);
    v28 <= not v27;
    v29 <= v26 xor (9 downto 0 => v28(0));
    v30 <= f_sqr(v29, 0, 3, 15);
    v31 <= f_sqr(v29, 4, 9, 12);
    v32 <= k_s2_1 & "00000000";
    v33 <= f_zx(k_s2_0, 20) + v32;
    v34 <= v33(19 downto 9);
    v35 <= i_slot_d6(1 downto 0);
    v36 <= v35(1 downto 1);
    v37 <= v35(0 downto 0);
    v38 <= p_a2 when v37(0) = '1' else p_a1;
    v39 <= p_a3 when v36(0) = '1' else v38;
    v40 <= not k_s2;
    v41 <= k_aa(3 downto 0);
    v42 <= f_row(v40, '0', v41, '0', 15);
    v43 <= k_aa(7 downto 4);
    v44 <= f_row(v40, '0', v43, '0', 15);
    v45 <= k_aa(10 downto 8);
    v46 <= f_row(v40, '0', v45, '0', 14);
    v47 <= k_z_1 & "0000";
    v48 <= f_zx(k_z_0, 19) + v47;
    v49 <= k_z_2_d1 & "00000000";
    v50 <= f_zx(k_z_s19, 22) + v49;
    v51 <= v50(21 downto 11);
    v52 <= "0";
    v53 <= v52 & k_z;
    v54 <= k_ph_d5(11 downto 11);
    v55 <= v53 xor (11 downto 0 => v54(0));
    v56 <= f_sx(k_zs, 13) + f_sx(k_zs_d1, 13);
    v57 <= f_sx(k_z2, 14) + f_sx(k_zs_d3, 14);
    v58 <= k_i_d11(3 downto 0);
    with v58 select v59 <= "1000011101000" when "0000", "1011011001000" when "0001", "0101100000000" when "0010", "1100000100000" when "0011", "1110100101101" when "0100", "1010001101101" when "0101", "1111000001010" when "0110", "0000101001010" when "0111", "0111111010010" when "1000", "0110001010100" when "1001", "0001110001100" when "1010", "1001110101101" when "1011", "1101010101011" when "1100", "0100101101100" when "1101", "0011111111000" when "1110", "0010010010011" when "1111", (others => '0') when others;
    v60 <= k_i_d11(7 downto 4);
    with v60 select v61 <= "0000100100001" when "0000", "0101010111010" when "0001", "0110110110111" when "0010", "0010010011000" when "0011", "1100011100000" when "0100", "0100111011100" when "0101", "0001001000010" when "0110", "1110101101011" when "0111", "1010100001100" when "1000", "1101101000111" when "1001", "0111000101111" when "1010", "1000000011101" when "1011", "1111111110110" when "1100", "1011110010110" when "1101", "1001011010000" when "1110", "0011001111101" when "1111", (others => '0') when others;
    v62 <= k_z3 + f_zx(p_b0, 14);
    v63 <= k_ra xor k_rb;
    v64 <= k_rn(8 downto 5);
    v65 <= "1000";
    v66 <= v64 xor v65;
    v67 <= f_row(k_b1, '1', v66, '1', 17);
    v68 <= k_bj_0(16 downto 6);
    v69 <= f_sx(k_b1_d1, 15) + f_sx(v68, 15);
    v70 <= v69(12 downto 0);
    v71 <= k_bn(12 downto 12);
    v72 <= "0";
    v73 <= (others => '0') when v71(0) = '1' else (others => '1') when v72(0) = '1' else f_sx(k_bn, 12);
    v74 <= v73(11 downto 4);
    v75 <= p_kb(3 downto 0);
    v76 <= f_row(k_bp, '0', v75, '0', 12);
    v77 <= p_kb(7 downto 4);
    v78 <= f_row(k_bp, '0', v77, '0', 12);
    v79 <= k_v_1 & "0000";
    v80 <= f_zx(k_v_0, 16) + v79;
    v81 <= f_zx(v80(15 downto 6), 9);
    v82 <= "11110";
    v83 <= f_zx(k_v, 10) - f_zx(v82, 10);
    v84 <= "11111";
    v85 <= k_v1(9 downto 9);
    v86 <= k_v1 xor (9 downto 0 => v85(0));
    v87 <= v86(8 downto 0);
    v88 <= f_zx(v84, 10) - f_zx(v87, 10);
    v89 <= v88(9 downto 9);
    v90 <= v88(8 downto 5);
    v91 <= "0" when v90 = 0 else "1";
    v92 <= (others => '0') when v89(0) = '1' else (others => '1') when v91(0) = '1' else f_sx(v88, 5);
    v93 <= f_sqr(k_v2, 0, 3, 10);
    v94 <= f_sqr(k_v2, 4, 4, 1);
    v95 <= k_rn_d7(4 downto 0);
    v96 <= f_zx(p_ey, 6) + f_zx(v95, 6);
    v97 <= v96(4 downto 0);
    with v97 select v98 <= "11010" when "00000", "11010" when "00001", "11010" when "00010", "11011" when "00011", "11101" when "00100", "11111" when "00101", "00001" when "00110", "00011" when "00111", "00101" when "01000", "00111" when "01001", "01001" when "01010", "01010" when "01011", "01010" when "01100", "01010" when "01101", "01010" when "01110", "01010" when "01111", "01010" when "10000", "01010" when "10001", "01010" when "10010", "01010" when "10011", "01010" when "10100", "01001" when "10101", "00111" when "10110", "00101" when "10111", "00011" when "11000", "00001" when "11001", "11111" when "11010", "11101" when "11011", "11011" when "11100", "11010" when "11101", "11010" when "11110", "11010" when "11111", (others => '0') when others;
    v99 <= k_i_d21(3 downto 0);
    v100 <= f_row(p_pw, '0', v99, '0', 15);
    v101 <= k_i_d21(7 downto 4);
    v102 <= f_row(p_pw, '0', v101, '0', 15);
    v103 <= k_sh_1 & "00000000";
    v104 <= k_sh_0 + f_zx(v103, 10);
    v105 <= v104(9 downto 5);
    v106 <= k_el(3 downto 0);
    v107 <= f_row(p_ge, '0', v106, '0', 10);
    v108 <= k_el(4 downto 4);
    v109 <= f_row(p_ge, '0', v108, '1', 7);
    v110 <= k_i_d22(8 downto 8);
    v111 <= f_row(p_pw, '0', v110, '1', 12);
    v112 <= k_xi_1 & "0000";
    v113 <= f_zx(k_xi_0, 19) + v112;
    v114 <= k_rn_d9(12 downto 9);
    with v114 select v115 <= "010111" when "0000", "011000" when "0001", "011001" when "0010", "011010" when "0011", "011011" when "0100", "011100" when "0101", "011101" when "0110", "011110" when "0111", "011111" when "1000", "100000" when "1001", "100001" when "1010", "100010" when "1011", "100011" when "1100", "100100" when "1101", "100101" when "1110", "100110" when "1111", (others => '0') when others;
    v116 <= p_ks(3 downto 0);
    v117 <= f_row(k_sh, '0', v116, '0', 9);
    v118 <= p_ks(4 downto 4);
    v119 <= f_row(k_sh, '0', v118, '0', 5);
    v120 <= k_ge2_1 & "0000";
    v121 <= f_zx(k_ge2_0, 11) + v120;
    v122 <= v121(10 downto 4);
    v123 <= k_xi_2 & "00000000";
    v124 <= f_zx(k_xi_s33, 20) + v123;
    v125 <= v124(19 downto 2);
    v126 <= k_wf(3 downto 0);
    v127 <= f_row(p_hw, '0', v126, '0', 13);
    v128 <= k_wf(5 downto 4);
    v129 <= f_row(p_hw, '0', v128, '0', 11);
    v130 <= k_sk_1 & "0000";
    v131 <= f_zx(k_sk_0, 10) + f_zx(v130, 10);
    v132 <= v131(9 downto 5);
    v133 <= f_zx(p_gl, 9) + f_sx(k_ge2, 9);
    v134 <= k_bn_d9 xor (12 downto 0 => p_fl(0));
    v135 <= f_sx(k_xi, 19) + f_sx(v134, 19);
    v136 <= k_wd_1 & "0000";
    v137 <= f_zx(k_wd_0, 15) + v136;
    v138 <= v137(14 downto 6);
    v139 <= k_g1 + f_zx(k_sk, 9);
    v140 <= v139(8 downto 8);
    v141 <= v139(7 downto 7);
    v142 <= "0" when v141 = 0 else "1";
    v143 <= (others => '0') when v140(0) = '1' else (others => '1') when v142(0) = '1' else f_sx(v139, 7);
    v144 <= k_xs(8 downto 0);
    v145 <= v144 & k_g2;
    v146 <= k_late(13 downto 6);
    v147 <= i_half & v146;
    v148 <= k_late(5 downto 0);
    v149 <= "10";
    v150 <= "1" when v148 = f_zx(v149, 6) else "0";
    v151 <= v150 and i_run_d26;
    v152 <= k_xi_d1(17 downto 2);
    v153 <= v152(11 downto 0);
    v154 <= k_rn_d12(12 downto 9);
    v155 <= v153 & v154;
    v156 <= i_half & v146;
    v157 <= "10";
    v158 <= "1" when v148 = f_zx(v157, 6) else "0";
    v159 <= v158 and i_run_d26;
    v160 <= k_xs - f_zx(k_wd, 19);
    v161 <= v160(18 downto 2);
    v162 <= v161(12 downto 0);
    v163 <= k_xs + f_zx(k_wd, 19);
    v164 <= v163(18 downto 2);
    v165 <= v164(12 downto 0);
    v166 <= "10";
    v167 <= "1" when v148 = f_zx(v166, 6) else "0";
    v168 <= v167 and i_run_d26;

    p_item : process(clk)
    begin
        if rising_edge(clk) then
            if o_pit = '1' then p_pit <= f_put(c_a, 6, 0); end if;
            if o_nit = '1' then p_nit <= f_put(c_a, 8, 0); end if;
            if o_fi = '1' then p_fi <= f_put(c_a, 9, 0); end if;
            if o_w1 = '1' then p_w1 <= f_put(c_a(17 downto 4), 12, 0); end if;
            if o_w2 = '1' then p_w2 <= f_put(c_a(17 downto 4), 12, 0); end if;
            if o_w3 = '1' then p_w3 <= f_put(c_a(17 downto 4), 12, 0); end if;
            if o_al1 = '1' then p_al1 <= f_put(c_a(17 downto 3), 13, 0); end if;
            if o_al2 = '1' then p_al2 <= f_put(c_a(17 downto 3), 13, 0); end if;
            if o_al3 = '1' then p_al3 <= f_put(c_a(17 downto 3), 13, 0); end if;
            if o_a1 = '1' then p_a1 <= f_put(c_a, 11, 0); end if;
            if o_a2 = '1' then p_a2 <= f_put(c_a, 11, 0); end if;
            if o_a3 = '1' then p_a3 <= f_put(c_a, 11, 0); end if;
            if o_b0 = '1' then p_b0 <= f_put(c_a, 11, 0); end if;
            if o_pw = '1' then p_pw <= f_put(c_a, 11, 0); end if;
            if o_fl = '1' then p_fl <= f_put(c_a, 1, 0); end if;
            if o_hw = '1' then p_hw <= f_put(c_a, 10, 0); end if;
            if o_kb = '1' then p_kb <= f_put(c_a, 8, 0); end if;
            if o_ks = '1' then p_ks <= f_put(c_a, 5, 0); end if;
            if o_ey = '1' then p_ey <= f_put(c_a, 5, 0); end if;
            if o_gl = '1' then p_gl <= f_put(c_a, 7, 0); end if;
            if o_ge = '1' then p_ge <= f_put(c_a, 6, 0); end if;
            i_slot_d1 <= i_slot;
            i_slot_d2 <= i_slot_d1;
            i_slot_d3 <= i_slot_d2;
            i_slot_d4 <= i_slot_d3;
            i_slot_d5 <= i_slot_d4;
            i_slot_d6 <= i_slot_d5;
            i_run_d1 <= i_run;
            i_run_d2 <= i_run_d1;
            i_run_d3 <= i_run_d2;
            i_run_d4 <= i_run_d3;
            i_run_d5 <= i_run_d4;
            i_run_d6 <= i_run_d5;
            i_run_d7 <= i_run_d6;
            i_run_d8 <= i_run_d7;
            i_run_d9 <= i_run_d8;
            i_run_d10 <= i_run_d9;
            i_run_d11 <= i_run_d10;
            i_run_d12 <= i_run_d11;
            i_run_d13 <= i_run_d12;
            i_run_d14 <= i_run_d13;
            i_run_d15 <= i_run_d14;
            i_run_d16 <= i_run_d15;
            i_run_d17 <= i_run_d16;
            i_run_d18 <= i_run_d17;
            i_run_d19 <= i_run_d18;
            i_run_d20 <= i_run_d19;
            i_run_d21 <= i_run_d20;
            i_run_d22 <= i_run_d21;
            i_run_d23 <= i_run_d22;
            i_run_d24 <= i_run_d23;
            i_run_d25 <= i_run_d24;
            i_run_d26 <= i_run_d25;
            k_i <= v1;
            k_i_d1 <= k_i;
            k_i_d2 <= k_i_d1;
            k_i_d3 <= k_i_d2;
            k_i_d4 <= k_i_d3;
            k_i_d5 <= k_i_d4;
            k_i_d6 <= k_i_d5;
            k_i_d7 <= k_i_d6;
            k_i_d8 <= k_i_d7;
            k_i_d9 <= k_i_d8;
            k_i_d10 <= k_i_d9;
            k_i_d11 <= k_i_d10;
            k_i_d12 <= k_i_d11;
            k_i_d13 <= k_i_d12;
            k_i_d14 <= k_i_d13;
            k_i_d15 <= k_i_d14;
            k_i_d16 <= k_i_d15;
            k_i_d17 <= k_i_d16;
            k_i_d18 <= k_i_d17;
            k_i_d19 <= k_i_d18;
            k_i_d20 <= k_i_d19;
            k_i_d21 <= k_i_d20;
            k_i_d22 <= k_i_d21;
            k_al <= v6;
            k_al_d1 <= k_al;
            k_am_0 <= v8;
            k_am_1 <= v10;
            k_am_2 <= v12;
            k_am_s9 <= v14;
            k_w <= v19;
            k_am <= v21;
            k_ph <= v25;
            k_ph_d1 <= k_ph;
            k_ph_d2 <= k_ph_d1;
            k_ph_d3 <= k_ph_d2;
            k_ph_d4 <= k_ph_d3;
            k_ph_d5 <= k_ph_d4;
            k_s2_0 <= v30;
            k_s2_1 <= v31;
            k_s2 <= v34;
            k_aa <= v39;
            k_z_0 <= v42;
            k_z_1 <= v44;
            k_z_2 <= v46;
            k_z_2_d1 <= k_z_2;
            k_z_s19 <= v48;
            k_z <= v51;
            k_zs <= v55;
            k_zs_d1 <= k_zs;
            k_zs_d2 <= k_zs_d1;
            k_zs_d3 <= k_zs_d2;
            k_z2 <= v56;
            k_z3 <= v57;
            k_ra <= v59;
            k_rb <= v61;
            k_b1 <= v62;
            k_b1_d1 <= k_b1;
            k_rn <= v63;
            k_rn_d1 <= k_rn;
            k_rn_d2 <= k_rn_d1;
            k_rn_d3 <= k_rn_d2;
            k_rn_d4 <= k_rn_d3;
            k_rn_d5 <= k_rn_d4;
            k_rn_d6 <= k_rn_d5;
            k_rn_d7 <= k_rn_d6;
            k_rn_d8 <= k_rn_d7;
            k_rn_d9 <= k_rn_d8;
            k_rn_d10 <= k_rn_d9;
            k_rn_d11 <= k_rn_d10;
            k_rn_d12 <= k_rn_d11;
            k_bj_0 <= v67;
            k_bn <= v70;
            k_bn_d1 <= k_bn;
            k_bn_d2 <= k_bn_d1;
            k_bn_d3 <= k_bn_d2;
            k_bn_d4 <= k_bn_d3;
            k_bn_d5 <= k_bn_d4;
            k_bn_d6 <= k_bn_d5;
            k_bn_d7 <= k_bn_d6;
            k_bn_d8 <= k_bn_d7;
            k_bn_d9 <= k_bn_d8;
            k_bp <= v74;
            k_v_0 <= v76;
            k_v_1 <= v78;
            k_v <= v81;
            k_v1 <= v83;
            k_v2 <= v92;
            k_sh_0 <= v93;
            k_sh_1 <= v94;
            k_el <= v98;
            k_xi_0 <= v100;
            k_xi_1 <= v102;
            k_sh <= v105;
            k_ge2_0 <= v107;
            k_ge2_1 <= v109;
            k_xi_2 <= v111;
            k_xi_s33 <= v113;
            k_wf <= v115;
            k_sk_0 <= v117;
            k_sk_1 <= v119;
            k_ge2 <= v122;
            k_xi <= v125;
            k_xi_d1 <= k_xi;
            k_wd_0 <= v127;
            k_wd_1 <= v129;
            k_sk <= v132;
            k_g1 <= v133;
            k_xs <= v135;
            k_wd <= v138;
            k_g2 <= v143;
            k_late_r <= i_run_d25(0);
            if k_late_r = '0' then
                k_late <= (others => '0');
            elsif k_late(5 downto 0) = p_pit then
                k_late(5 downto 0) <= (others => '0');
                if ("00" & k_late(13 downto 6)) + 4 < ("00" & p_nit) then
                    k_late(13 downto 6) <= k_late(13 downto 6) + 4;
                else
                    k_late(13 downto 6) <= to_unsigned(0, 6) & (k_late(7 downto 6) + 1);
                end if;
            else
                k_late(5 downto 0) <= k_late(5 downto 0) + 1;
            end if;
            k_xw_wd <= v145;
            k_xw_wa <= v147;
            k_xw_we <= v151;
            k_xv_wd <= v155;
            k_xv_wa <= v156;
            k_xv_we <= v159;
            k_sx0 <= v162;
            k_sx1 <= v165;
            k_sid <= v146;
            k_go <= v168;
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
    w54 <= p_cam(3 downto 0);
    w55 <= f_row(n_x_dy, '1', w54, '0', 13);
    w56 <= p_cam(3 downto 0);
    w57 <= f_row(n_x_dc, '1', w56, '0', 13);
    p_pra <= s_lp & p_pcn(10 downto 3);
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
    w70 <= s_lp & n_id;
    w71 <= n_xv(3 downto 0);
    with w71 select w72 <= "10110010" when "0000", "10101011" when "0001", "10100100" when "0010", "10011110" when "0011", "10011000" when "0100", "10010010" when "0101", "10001101" when "0110", "10001001" when "0111", "10000100" when "1000", "10000000" when "1001", "01111100" when "1010", "01111000" when "1011", "01110101" when "1100", "01110010" when "1101", "01101111" when "1110", "01101100" when "1111", (others => '0') when others;
    w73 <= s_lp & n_id_d2;
    w74 <= n_iz(3 downto 0);
    w75 <= f_row(p_sc, '0', w74, '0', 13);
    w76 <= n_iz(7 downto 4);
    w77 <= f_row(p_sc, '0', w76, '0', 13);
    w78 <= n_xp & "00";
    w79 <= n_xw(15 downto 7);
    w80 <= w78 - f_sx(w79, 14);
    w81 <= w80(8 downto 0);
    w82 <= n_k_1 & "0000";
    w83 <= f_zx(n_k_0, 17) + w82;
    w84 <= w83(16 downto 7);
    w85 <= "11111111";
    w86 <= "1" when n_id_d4 = w85 else "0";
    w87 <= n_xv_d2(15 downto 4);
    w88 <= n_xp when w86(0) = '1' else w87;
    w89 <= n_xw(6 downto 0);
    w90 <= p_gb when w86(0) = '1' else w89;
    w91 <= n_d(3 downto 0);
    w92 <= f_row(n_k, '0', w91, '0', 13);
    w93 <= n_d(7 downto 4);
    w94 <= f_row(n_k, '0', w93, '0', 13);
    w95 <= n_d(8 downto 8);
    w96 <= f_row(n_k, '0', w95, '1', 10);
    w97 <= n_o_1 & "0000";
    w98 <= f_zx(n_o_0, 17) + w97;
    w99 <= n_o_2_d1 & "00000000";
    w100 <= f_zx(n_o_s32, 18) + w99;
    w101 <= w100(17 downto 5);
    w102 <= p_bb & "0";
    w103 <= "1" when n_id_d8 = w85 else "0";
    w104 <= n_o(10 downto 0);
    w105 <= w102 when w103(0) = '1' else f_sx(w104, 14);
    w106 <= w104(10 downto 10);
    w107 <= w104 xor (10 downto 0 => w106(0));
    w108 <= w107(9 downto 0);
    w109 <= w108(9 downto 2);
    w110 <= w109(3 downto 0);
    w111 <= f_row(p_iu, '0', w110, '0', 14);
    w112 <= w109(7 downto 4);
    w113 <= f_row(p_iu, '0', w112, '0', 14);
    w114 <= n_pa_d4 & "000";
    w115 <= f_sx(w114, 16) + f_sx(n_pb, 16);
    w116 <= n_um_1 & "0000";
    w117 <= f_zx(n_um_0, 18) + w116;
    w118 <= w117(17 downto 7);
    w119 <= s_wm1 & "000";
    w120 <= n_pl(15 downto 15);
    w121 <= not w120;
    w122 <= n_pl xor (15 downto 0 => w121(0));
    w123 <= n_pl(15 downto 15);
    w124 <= not w123;
    w125 <= (f_zx(w119, 17) & "1") + (f_sx(w122, 17) & w124);
    w126 <= w125(17 downto 1);
    w127 <= n_m(13 downto 8);
    w128 <= n_m(14 downto 14);
    w129 <= not w128;
    w130 <= w127 xor (5 downto 0 => w129(0));
    w131 <= w130(5 downto 1);
    w132 <= w130(5 downto 3);
    w133 <= f_zx(w131, 6) + f_zx(w132, 6);
    w134 <= "0";
    w135 <= n_um(10 downto 5);
    w136 <= "0" when w135 = 0 else "1";
    w137 <= (others => '0') when w134(0) = '1' else (others => '1') when w136(0) = '1' else f_zx(n_um, 5);
    w138 <= s_wm1 & "000";
    w139 <= n_fo_d(14 downto 0);
    w140 <= w139(14 downto 14);
    w141 <= not w140;
    w142 <= w139 xor (14 downto 0 => w141(0));
    w143 <= w139(14 downto 14);
    w144 <= not w143;
    w145 <= (f_zx(w138, 16) & "1") + (f_sx(w142, 16) & w144);
    w146 <= w145(16 downto 1);
    w147 <= w146(13 downto 0);
    w148 <= "1" when n_id_d11 = w85 else "0";
    w149 <= n_u2 when w148(0) = '1' else f_zx(n_u, 6);
    w150 <= n_fo_r(13 downto 3);
    w151 <= w150(10 downto 1);
    w152 <= w150(0 downto 0);
    w153 <= f_zx(w151, 11) + f_zx(w152, 11);
    w154 <= w153(9 downto 0);
    w155 <= w150(10 downto 1);
    w156 <= n_fo_r(2 downto 0);
    w157 <= w150(0 downto 0);
    w158 <= w156 xor (2 downto 0 => w157(0));
    w159 <= "1";
    w160 <= w158 & w159;
    w161 <= n_fo_r(13 downto 1);
    w162 <= n_fo_r when s_sdv(0) = '1' else f_zx(w161, 14);
    w163 <= "1100";
    w164 <= "1010";
    w165 <= w163 when s_sdv(0) = '1' else w164;
    w166 <= f_zx(w162, 15) + f_zx(w165, 15);
    w167 <= w166(12 downto 0);
    with n_uu select w168 <= "100100" when "000000", "100100" when "000001", "100100" when "000010", "100100" when "000011", "100100" when "000100", "100011" when "000101", "100011" when "000110", "100011" when "000111", "100011" when "001000", "100011" when "001001", "100011" when "001010", "100010" when "001011", "100010" when "001100", "100010" when "001101", "100001" when "001110", "100001" when "001111", "100001" when "010000", "100000" when "010001", "100000" when "010010", "011111" when "010011", "011110" when "010100", "011110" when "010101", "011101" when "010110", "011100" when "010111", "011100" when "011000", "011011" when "011001", "011010" when "011010", "011001" when "011011", "010111" when "011100", "010110" when "011101", "010100" when "011110", "010001" when "011111", "000000" when "100000", "000000" when "100001", "000000" when "100010", "000000" when "100011", "000000" when "100100", "000000" when "100101", "000000" when "100110", "000000" when "100111", "000000" when "101000", "000000" when "101001", "000000" when "101010", "000000" when "101011", "000000" when "101100", "000000" when "101101", "000000" when "101110", "000000" when "101111", "000000" when "110000", "000000" when "110001", "000000" when "110010", "000000" when "110011", "000000" when "110100", "000000" when "110101", "000000" when "110110", "000000" when "110111", "000000" when "111000", "000000" when "111001", "000000" when "111010", "000000" when "111011", "000000" when "111100", "000000" when "111101", "000000" when "111110", "000000" when "111111", (others => '0') when others;
    w169 <= n_lc_t(12 downto 4);
    w170 <= w169(8 downto 1);
    w171 <= w169(0 downto 0);
    w172 <= f_zx(w170, 9) + f_zx(w171, 9);
    w173 <= w172(7 downto 0);
    w174 <= w169(8 downto 1);
    w175 <= n_lc_t(3 downto 0);
    w176 <= w169(0 downto 0);
    w177 <= w175 xor (3 downto 0 => w176(0));
    w178 <= "1";
    w179 <= w177 & w178;
    w180 <= n_rd(3 downto 0);
    w181 <= f_row(n_gs_d8, '0', w180, '0', 11);
    w182 <= n_rd(5 downto 4);
    w183 <= f_row(n_gs_d8, '0', w182, '0', 9);
    a_l0 <= n_lye;
    a_l1 <= n_lyo;
    w184 <= n_gn_1 & "0000";
    w185 <= f_zx(n_gn_0, 13) + w184;
    w186 <= w185(12 downto 5);
    w187 <= f_zx(n_lyq1, 9) - f_zx(n_lyq0, 9);
    a_k0 <= n_lce;
    w188 <= n_xo(0 downto 0);
    a_k1 <= n_lco;
    w189 <= n_xox(0 downto 0);
    w190 <= n_lyf_d3(1 downto 0);
    w191 <= f_row(n_ly_d, '1', w190, '0', 11);
    w192 <= n_lyf_d3(3 downto 2);
    w193 <= f_row(n_ly_d, '1', w192, '0', 11);
    w194 <= f_sx(n_lc1, 9) - f_sx(n_lc0, 9);
    w195 <= n_ly_m_1 & "00";
    w196 <= f_sx(n_ly_m_0, 13) + w195;
    w197 <= w196(12 downto 4);
    w198 <= n_lcf_d3(2 downto 0);
    w199 <= f_row(n_lc_d, '1', w198, '0', 12);
    w200 <= n_lcf_d3(4 downto 3);
    w201 <= f_row(n_lc_d, '1', w200, '0', 11);
    w202 <= f_zx(n_lyq0_d3, 10) + f_sx(n_ly_m, 10);
    w203 <= w202(7 downto 0);
    w204 <= n_lc_m_1 & "000";
    w205 <= f_sx(n_lc_m_0, 14) + w204;
    w206 <= w205(13 downto 5);
    w207 <= f_sx(n_lc0_d3, 10) + f_sx(n_lc_m, 10);
    w208 <= w207(7 downto 0);
    w209 <= "101";
    w210 <= f_zx(n_ly, 9) + f_zx(w209, 9);
    w211 <= n_gn_d5(3 downto 0);
    w212 <= f_row(n_y5, '0', w211, '0', 12);
    w213 <= n_gn_d5(7 downto 4);
    w214 <= f_row(n_y5, '0', w213, '0', 12);
    w215 <= n_gn_d5(3 downto 0);
    w216 <= f_row(n_lc, '1', w215, '0', 12);
    w217 <= n_gn_d5(7 downto 4);
    w218 <= f_row(n_lc, '1', w217, '0', 12);
    w219 <= n_yg_1 & "0000";
    w220 <= f_zx(n_yg_0, 17) + f_zx(w219, 17);
    w221 <= f_zx(w220(16 downto 6), 10);
    w222 <= n_cg_1 & "0000";
    w223 <= f_sx(n_cg_0, 16) + w222;
    w224 <= f_sx(w223(15 downto 6), 9);
    w225 <= "0";
    w226 <= n_yg(9 downto 8);
    w227 <= "0" when w226 = 0 else "1";
    w228 <= (others => '0') when w225(0) = '1' else (others => '1') when w227(0) = '1' else f_zx(n_yg, 8);
    w229 <= n_xoxx(0 downto 0);
    w230 <= p_tb when w229(0) = '1' else p_tr;
    w231 <= w230(3 downto 0);
    w232 <= f_row(n_yo, '0', w231, '0', 12);
    w233 <= w230(7 downto 4);
    w234 <= f_row(n_yo, '0', w233, '1', 12);
    w235 <= n_ct_1 & "0000";
    w236 <= f_zx(n_ct_0, 16) + w235;
    w237 <= f_sx(w236(15 downto 8), 7);
    w238 <= f_sx(n_cg_d3, 10) + f_sx(n_ct, 10);
    w239 <= "0" when w238(9 downto 7) = 0 or w238(9 downto 7) = 7 else "1";
    w240 <= f_sx(w238, 8) when w239 = "0" else w238(9) & (6 downto 0 => not w238(9));
    w241 <= f_zx(n_yo_d4, 9) + f_zx(n_yo_d6, 9);
    w242 <= f_sx(n_co, 9) + f_sx(n_co_d4, 9);
    w243 <= n_yo_d6 & "0";
    w244 <= f_zx(n_z_a, 10) + f_zx(w243, 10);
    w245 <= n_co_d3 & "0";
    w246 <= f_sx(n_z_ca, 10) + f_sx(w245, 10);
    w247 <= w246(9 downto 2);
    w248 <= n_z_s & "0";
    w249 <= f_zx(w248, 12) + f_zx(n_z_s, 12);
    w250 <= n_z_s(9 downto 1);
    w251 <= n_z_3 & "0";
    w252 <= w251 + f_zx(n_z_0, 13);
    w253 <= "1000000000";
    w254 <= w252 + f_zx(w253, 13);
    w255 <= w254(12 downto 3);
    w256 <= (0 => p_av(35));
    w257 <= not s_l0;
    w258 <= w256 and w257;
    w259 <= "1000000";
    w260 <= w255 when w258(0) = '1' else f_zx(w259, 10);
    w261 <= n_xoxxx(0 downto 0);
    w262 <= n_z_c_d2 when w261(0) = '1' else n_z_c_d1;
    w263 <= w262(7 downto 7);
    w264 <= not w263;
    w265 <= w262(6 downto 0);
    w266 <= "0";
    w267 <= "0";
    w268 <= w264 & w265 & w266 & w267;
    w269 <= "1000000000";
    w270 <= w268 when w258(0) = '1' else w269;
    w271 <= n_z_c_d1 when w261(0) = '1' else n_z_c;
    w272 <= w271(7 downto 7);
    w273 <= not w272;
    w274 <= w271(6 downto 0);
    w275 <= "0";
    w276 <= "0";
    w277 <= w273 & w274 & w275 & w276;
    w278 <= "1000000000";
    w279 <= w277 when w258(0) = '1' else w278;

    p_pipe : process(clk)
    begin
        if rising_edge(clk) then
            if o_sh = '1' then p_sh <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_sy = '1' then p_sy <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_cam = '1' then p_cam <= f_put(c_a, 5, 0); end if;
            if o_sc = '1' then p_sc <= f_put(c_a, 10, 0); end if;
            if o_bb = '1' then p_bb <= f_put(c_a, 13, 0); end if;
            if o_iu = '1' then p_iu <= f_put(c_a, 11, 0); end if;
            if o_gb = '1' then p_gb <= f_put(c_a, 7, 0); end if;
            if o_tb = '1' then p_tb <= f_put(c_a, 8, 0); end if;
            if o_tr = '1' then p_tr <= f_put(c_a, 8, 0); end if;
            i3_y_d1 <= i3_y;
            i3_y_d2 <= i3_y_d1;
            i3_y_d3 <= i3_y_d2;
            i3_c_d1 <= i3_c;
            i3_c_d2 <= i3_c_d1;
            i3_c_d3 <= i3_c_d2;
            if p_av(0) = '1' then
                if s_sd = '1' then n_sx <= n_sx + 4; elsif s_md = '1' then n_sx <= n_sx + 3; else n_sx <= n_sx + 2; end if;
            elsif s_sd = '1' then n_sx <= to_unsigned(8192 - 1440, 13); else n_sx <= to_unsigned(8192 - 1920, 13);
            end if;
            if o_sq = '1' then r_sq <= c_a(11 downto 0); end if;
            if p_av(0) = '1' then
                n_sq <= n_sq + f_sx(n_sq_d, 19);
                if s_sd = '1' then n_sq_d <= n_sq_d + 32; elsif s_md = '1' then n_sq_d <= n_sq_d + 18; else n_sq_d <= n_sq_d + 8; end if;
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
            if p_av(2) = '1' then p_pcn <= p_pcn + 1; else p_pcn <= (others => '0'); end if;
            p_psl <= p_pcn(2 downto 0);
            if p_av(3) = '1' or p_ax(3) = '0' then n_id <= q_p(to_integer(p_psl)); end if;
            n_id_d1 <= n_id;
            n_id_d2 <= n_id_d1;
            n_id_d3 <= n_id_d2;
            n_id_d4 <= n_id_d3;
            n_id_d5 <= n_id_d4;
            n_id_d6 <= n_id_d5;
            n_id_d7 <= n_id_d6;
            n_id_d8 <= n_id_d7;
            n_id_d9 <= n_id_d8;
            n_id_d10 <= n_id_d9;
            n_id_d11 <= n_id_d10;
            n_x_ty <= w61;
            n_x_tc <= w65;
            n_x_wy <= w67;
            n_x_wc <= w69;
            if k_xv_we(0) = '1' then r_xv(to_integer(k_xv_wa)) <= std_logic_vector(k_xv_wd); end if;
            q_xv <= unsigned(r_xv(to_integer(w70)));
            n_xv <= q_xv;
            n_xv_d1 <= n_xv;
            n_xv_d2 <= n_xv_d1;
            n_iz <= w72;
            if k_xw_we(0) = '1' then r_xw(to_integer(k_xw_wa)) <= std_logic_vector(k_xw_wd); end if;
            q_xw <= unsigned(r_xw(to_integer(w73)));
            n_xw <= q_xw;
            if p_ax(8) = '1' then n_xp <= n_xp + 1; else n_xp <= (0 => '0', others => '1'); end if;
            n_k_0 <= w75;
            n_k_1 <= w77;
            n_d <= w81;
            n_k <= w84;
            n_pa <= w88;
            n_pa_d1 <= n_pa;
            n_pa_d2 <= n_pa_d1;
            n_pa_d3 <= n_pa_d2;
            n_pa_d4 <= n_pa_d3;
            n_gs <= w90;
            n_gs_d1 <= n_gs;
            n_gs_d2 <= n_gs_d1;
            n_gs_d3 <= n_gs_d2;
            n_gs_d4 <= n_gs_d3;
            n_gs_d5 <= n_gs_d4;
            n_gs_d6 <= n_gs_d5;
            n_gs_d7 <= n_gs_d6;
            n_gs_d8 <= n_gs_d7;
            n_o_0 <= w92;
            n_o_1 <= w94;
            n_o_2 <= w96;
            n_o_2_d1 <= n_o_2;
            n_o_s32 <= w98;
            n_o <= w101;
            n_pb <= w105;
            n_um_0 <= w111;
            n_um_1 <= w113;
            n_pl <= w115;
            if o_m_0 = '1' then r_m0 <= f_put(c_a, 16, 7); end if;
            if o_m_s = '1' then r_m <= f_put(c_a, 16, 0); end if;
            if p_ax(14) = '1' then n_m <= n_m + r_m; else n_m <= r_m0; end if;
            n_um <= w118;
            n_fo_d <= w126;
            n_u2 <= w133;
            n_u <= w137;
            n_fo_r <= w147;
            n_uu <= w149;
            n_lye <= w154;
            n_lyo <= w155;
            n_lyf <= w160;
            n_lyf_d1 <= n_lyf;
            n_lyf_d2 <= n_lyf_d1;
            n_lyf_d3 <= n_lyf_d2;
            n_lc_t <= w167;
            n_rd <= w168;
            n_lce <= w173;
            n_lco <= w174;
            n_lcf <= w179;
            n_lcf_d1 <= n_lcf;
            n_lcf_d2 <= n_lcf_d1;
            n_lcf_d3 <= n_lcf_d2;
            n_gn_0 <= w181;
            n_gn_1 <= w183;
            n_lyq0 <= unsigned(q_l0);
            n_lyq0_d1 <= n_lyq0;
            n_lyq0_d2 <= n_lyq0_d1;
            n_lyq0_d3 <= n_lyq0_d2;
            n_lyq1 <= unsigned(q_l1);
            if p_ax(19) = '1' then
                n_xo <= n_xo + 1;
            else
                n_xo <= to_unsigned(2, 2);
            end if;
            if p_ax(19) = '1' then
                n_xox <= n_xox + 1;
            else
                n_xox <= to_unsigned(2, 2);
            end if;
            n_gn <= w186;
            n_gn_d1 <= n_gn;
            n_gn_d2 <= n_gn_d1;
            n_gn_d3 <= n_gn_d2;
            n_gn_d4 <= n_gn_d3;
            n_gn_d5 <= n_gn_d4;
            n_ly_d <= w187;
            if w188(0) = '1' then n_lc0 <= unsigned(q_k0(7 downto 0)); elsif w188(0) = '0' then n_lc0 <= unsigned(q_k0(15 downto 8)); end if;
            n_lc0_d1 <= n_lc0;
            n_lc0_d2 <= n_lc0_d1;
            n_lc0_d3 <= n_lc0_d2;
            if w189(0) = '1' then n_lc1 <= unsigned(q_k1(7 downto 0)); elsif w189(0) = '0' then n_lc1 <= unsigned(q_k1(15 downto 8)); end if;
            n_ly_m_0 <= w191;
            n_ly_m_1 <= w193;
            n_lc_d <= w194;
            n_ly_m <= w197;
            n_lc_m_0 <= w199;
            n_lc_m_1 <= w201;
            n_ly <= w203;
            n_lc_m <= w206;
            n_lc <= w208;
            n_y5 <= w210;
            n_yg_0 <= w212;
            n_yg_1 <= w214;
            n_cg_0 <= w216;
            n_cg_1 <= w218;
            n_yg <= w221;
            n_cg <= w224;
            n_cg_d1 <= n_cg;
            n_cg_d2 <= n_cg_d1;
            n_cg_d3 <= n_cg_d2;
            n_yo <= w228;
            n_yo_d1 <= n_yo;
            n_yo_d2 <= n_yo_d1;
            n_yo_d3 <= n_yo_d2;
            n_yo_d4 <= n_yo_d3;
            n_yo_d5 <= n_yo_d4;
            n_yo_d6 <= n_yo_d5;
            if p_ax(27) = '1' then
                n_xoxx <= n_xoxx + 1;
            else
                n_xoxx <= to_unsigned(2, 2);
            end if;
            n_ct_0 <= w232;
            n_ct_1 <= w234;
            n_ct <= w237;
            n_co <= w240;
            n_co_d1 <= n_co;
            n_co_d2 <= n_co_d1;
            n_co_d3 <= n_co_d2;
            n_co_d4 <= n_co_d3;
            n_z_a <= w241;
            n_z_ca <= w242;
            n_z_s <= w244;
            n_z_c <= w247;
            n_z_c_d1 <= n_z_c;
            n_z_c_d2 <= n_z_c_d1;
            n_z_3 <= w249;
            n_z_0 <= w250;
            if p_ax(35) = '1' then
                n_xoxxx <= n_xoxxx + 1;
            else
                n_xoxxx <= to_unsigned(2, 2);
            end if;
            n_oy <= w260;
            n_ou <= w270;
            n_ov <= w279;
        end if;
    end process;

    data_out.y       <= std_logic_vector(n_oy);
    data_out.u       <= std_logic_vector(n_ou);
    data_out.v       <= std_logic_vector(n_ov);
    data_out.avid    <= p_av(C_T);
    data_out.field_n <= s_syo(2);
    data_out.vsync_n <= s_syo(1);
    data_out.hsync_n <= s_syo(0);

end architecture barley;
