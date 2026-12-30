-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Funhouse
-- Author:              czartroniks
--
-- A row of one to six bent mirrors. Every one of them pulls the picture wide in one place and narrow in another, and leans it over; the bends wander. Light lies
-- in long shines on them. Every line keeps its full sharpness: it is only read faster, slower or backwards.
--
-- Engine:
--   picture  the line before the one that is drawn, in block RAM, read at any place (every pixel's brightness; colour and a softer brightness by groups of four)
--   mirrors  for every mirror two numbers a line: how much of the picture lies in its width, and how far it is pushed to the side. The processor works them out for every
--            fourth line, one knot ahead, in turns; the pipeline reads two knots by turns and goes from one to the other in four steps
--   light    a shine and a thin second one that follow the bend and grow thin where the picture is squeezed; dark where the mirror turns away
--   frames   the distance to the edge of the mirror picks the gap, the gilt moulding (a table) and the shadow beside it
--
-- Latency: 64 clocks in every mode. processing_delay_clks = 64.
--
-- Controls:
--   registers_in(0)     K1  Mirrors       one to six of them
--   registers_in(1)     K2  Wobble Speed  how fast the bends wander
--   registers_in(2)     K3  Curves        half a bend from top to bottom, or three
--   registers_in(3)     K4  Tints         clear glass, or coloured glass: another colour for every mirror, the knob turns them
--   registers_in(4)     K5  Sheen         light and shade on the bends
--   registers_in(5)     K6  Camera        strength of the camera over the printed test sheet
--   registers_in(6)(0)  S7  Each Shows    Its Part / All: every mirror shows its own part of the picture, or the whole of it
--   registers_in(6)(1)  S8  Every Other   Alike / Reversed: every other mirror shows left and right the other way round
--   registers_in(6)(2)  S9  Frames        Plain / Gilt: gilt frames
--   registers_in(6)(3)  S10 Middle        Flat / Bulging: every mirror also bulges in the middle
--   registers_in(6)(4)  S11 Source        Video / Osc: the test sheet alone
--   registers_in(7)     P12 Bend          how much the mirrors are bent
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

architecture funhouse of program_top is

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
    --| pw = [0, 0, 0, 0, 0, 0, 0, 256, 512, 1024, 2048, 4096, 8192, 16384, 32767]
    --| stp = [544, 544, 816, 1448, 1448, 1448, 1448]
    --| kst = [16384, 8192, 5461, 4096, 3277, 2731]
    --| kwt = [10, 21, 31, 42, 52, 62]
    --| knt = [240, 120, 80, 60, 48, 40]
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
    --| # how many mirrors there are, how wide they are
    --| st = stp[i]
    --| n = (h1 * 0.18685) >> 10
    --| q = knt[n]
    --| if i >= 3:
    --|     q = q * 0.75
    --| kn = q
    --| q = 0
    --| k = n
    --| if n >= 1:
    --|     q = 10
    --| if s9 < 0:
    --|     q = q + 26
    --| elif n < 1:
    --|     q = 0 - 64
    --| fo = q
    --| gf = 0
    --| if s9 < 0:
    --|     gf = 1
    --| rv = 0
    --| if s8 < 0:
    --|     rv = 1
    --| if s7 < 0:
    --|     k = 0
    --| ks = kst[k]
    --| kw = kwt[k]
    --| q = 0
    --| if s10 < 0:
    --|     q = g12 * 0.001075 + 14
    --| bb = q
    --| kd = g5 * 0.00096
    --| # every mirror's middle and colour (the glass lets .39 + .82 x a pure colour through)
    --| kt = 0
    --| if g4 >= 640:
    --|     kt = 1
    --| hu = g4 * 0.9
    --| md = ks >> 1
    --| sp = 0
    --| z = 0
    --| while z < 6:
    --|     sp = sp + st
    --|     if z <= n:
    --|         m_s = sp
    --|         m_0 = sp >> 1
    --|     tc_a = z
    --|     tc_d = md
    --|     if s7 >= 0:
    --|         md = md + ks
    --|     q = hu * 0.375
    --|     j = q >> 11
    --|     q = frac(q)
    --|     k = j + 1
    --|     gy = tint(TY[j], TY[k]) * 0.4116 + 50
    --|     tt_a = z + z
    --|     tt_d = pack(gy, tint(TR[j], TR[k]) * 0.823)
    --|     tt_a = z + z + 1
    --|     tt_d = pack(gy, tint(TB[j], TB[k]) * 0.823)
    --|     hu = hu + 5571
    --|     if hu >= 32767:
    --|         hu = hu - 32767
    --|     z = z + 1
    --| # time
    --| t = ((g2 * g2) * 0.0967 + 167) * (fs >> 1)
    --| ph1 = ph1 + t
    --| ph2 = ph2 - t * 0.7
    --| ph3 = ph3 - t * 0.8
    --| # the bends: turns in four lines, strengths
    --| t = lp << 5
    --| d1 = (t * (g3 * 0.5875 + 4506)) * 0.23704
    --| d2 = d1 * 1.73
    --| d3 = d1 * 0.62
    --| a1 = ph1 - d1
    --| a2 = ph2 - d2 + 10430
    --| a3 = ph3 - d3
    --| b1 = g12 * 0.1306
    --| b2 = g12 * 0.05676
    --| b3 = g12 * 0.341
    --| b4 = g12 * 0.11
    --| k5a = g5 * 0.0039 + 1
    --| k5b = g5 * 0.00239
    --| k5c = g5 * 0.0063
    --| # the first two knots, then one while four lines are drawn
    --| kb = 0
    --| while kb < 16:
    --|     waves()
    --|     wavet()
    --|     mira()
    --|     mirb()
    --| j = 0
    --| y = (lp >> 3) - 17280
    --| dy = lp >> 2
    --| while True:
    --|     sqv = y * y + x0 + srt
    --|     wait()
    --|     sy = y
    --|     sh = y + sht
    --|     sq = sqv
    --|     rp = y * 0.00833
    --|     y = y + dy
    --|     j = j + 1
    --|     if j < 3:
    --|         if j < 2:
    --|             waves()
    --|         else:
    --|             wavet()
    --|     elif j < 4:
    --|         mira()
    --|     else:
    --|         mirb()
    --|         j = 0
    --| def waves():
    --|     global a1, a2, s1, c1, s2, c2
    --|     a1 = a1 + d1
    --|     s1 = sin(a1)
    --|     c1 = sin(a1 + 16384)
    --|     a2 = a2 + d2
    --|     s2 = sin(a2)
    --| def wavet():
    --|     global a3, x1, y1, x2, y2, x3, y3, x4, y4, q0, q1, q2, q3
    --|     c = sin(a2 + 16384)
    --|     x2 = s2 * b2
    --|     y2 = c * b2
    --|     x4 = s2 * b4
    --|     y4 = c * b4
    --|     a3 = a3 + d3
    --|     x3 = sin(a3) * b3
    --|     y3 = sin(a3 + 16384) * b3
    --|     x1 = s1 * b1
    --|     y1 = c1 * b1
    --|     z = s1 * k5b
    --|     e = 128 - abs(y1) * k5c
    --|     q0 = pack(k5a + z, e)
    --|     q2 = pack(k5a - z, e)
    --|     z = c1 * k5b
    --|     e = 128 - abs(x1) * k5c
    --|     q1 = pack(k5a + z, e)
    --|     q3 = pack(k5a - z, e)
    --| def mira():
    --|     ts_a = kb
    --|     ts_d = mir(24576 - x1 - x2)
    --|     ta_d = x3 + x4
    --|     tm_d = q0
    --|     ts_d = mir(24576 - y1 + x2)
    --|     ta_d = y3 - x4
    --|     tm_d = q1
    --|     ts_d = mir(24576 + x1 - y2)
    --|     ta_d = 0 - x3 + y4
    --|     tm_d = q2
    --| def mirb():
    --|     global kb
    --|     ts_d = mir(24576 + y1 + y2)
    --|     ta_d = x3 - y4
    --|     tm_d = q3
    --|     ts_d = mir(24576 - y1 - y2)
    --|     ta_d = 0 - y3 + y4
    --|     tm_d = q1
    --|     ts_d = mir(24576 + x1 - x2)
    --|     ta_d = y3 + x4
    --|     tm_d = q2
    --|     kb = kb + 8
    --| def mir(v):
    --|     # how much of the picture lies in the mirror's width: 2 to the power of v / 2048 - 12, by the mirror's width
    --|     f = frac(v)
    --|     f = (f * 0.17171 + 10757) * f + 16384
    --|     i = v >> 11
    --|     return ((f * pw[i]) * ks) << 2
    --| def frac(v):
    --|     # what v / 2048 has behind the point
    --|     f = raw(v << 4)
    --|     if f < 0:
    --|         f = f + -32768
    --|     return f
    --| def tint(a, b):
    --|     return (b - a) * q + a
    --| def pack(a, b):
    --|     return (a << 8) + b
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
        x"080D", x"83AF", x"8803", x"07E8", x"83B7", x"07E0", x"83BF", x"030A",  -- 000
        x"880A", x"080C", x"D010", x"0805", x"430B", x"130C", x"430D", x"880A",  -- 008
        x"0807", x"430E", x"83C7", x"03C6", x"33C7", x"83C6", x"0807", x"430F",  -- 016
        x"83C7", x"03CF", x"33C7", x"83CF", x"0801", x"33CE", x"4310", x"13CE",  -- 024
        x"83CE", x"0802", x"33D7", x"4310", x"13D7", x"83D7", x"0803", x"33D6",  -- 032
        x"4310", x"13D6", x"83D6", x"0804", x"33DF", x"4310", x"13DF", x"83DF",  -- 040
        x"0806", x"33E7", x"4310", x"13E7", x"83E7", x"0800", x"33EF", x"E039",  -- 048
        x"4311", x"3312", x"D03D", x"0800", x"83EF", x"03AF", x"8803", x"07D8",  -- 056
        x"83FF", x"03EF", x"4313", x"430D", x"82C8", x"8803", x"07C0", x"82C9",  -- 064
        x"03AF", x"3314", x"D04E", x"02C9", x"4315", x"82C9", x"02C9", x"8844",  -- 072
        x"030A", x"82C9", x"02C8", x"82CA", x"3316", x"D058", x"0317", x"82C9",  -- 080
        x"080A", x"E05E", x"02C9", x"1318", x"82C9", x"C063", x"02C8", x"3316",  -- 088
        x"E063", x"0319", x"82C9", x"02C9", x"8882", x"030A", x"8902", x"080A",  -- 096
        x"E06B", x"0316", x"8902", x"030A", x"8841", x"0809", x"E071", x"0316",  -- 104
        x"8841", x"0808", x"E075", x"030A", x"82CA", x"02CA", x"8803", x"07D0",  -- 112
        x"82CB", x"07C8", x"8842", x"030A", x"82C9", x"080B", x"E083", x"03E7",  -- 120
        x"431A", x"131B", x"82C9", x"02C9", x"8822", x"03DF", x"431C", x"8828",  -- 128
        x"030A", x"8848", x"03D6", x"331D", x"D08F", x"0316", x"8848", x"03D6",  -- 136
        x"431E", x"82CC", x"02CB", x"430B", x"82CD", x"030A", x"82CE", x"82CF",  -- 144
        x"02CF", x"331F", x"E10D", x"02CE", x"13FF", x"82CE", x"02C8", x"32CF",  -- 152
        x"D0A5", x"02CE", x"880C", x"430B", x"8811", x"02CF", x"8818", x"02CD",  -- 160
        x"8824", x"0808", x"D0AE", x"02CD", x"12CB", x"82CD", x"02CC", x"4320",  -- 168
        x"82C9", x"4321", x"82D0", x"02C9", x"82D1", x"0322", x"81AF", x"C1A3",  -- 176
        x"82C9", x"02D0", x"1316", x"82CA", x"02D0", x"8803", x"07B8", x"83C7",  -- 184
        x"02CA", x"8803", x"07B8", x"82D2", x"03C7", x"82D3", x"0323", x"81B4",  -- 192
        x"C1B0", x"4324", x"1325", x"82D4", x"02CF", x"12CF", x"8901", x"02D4",  -- 200
        x"83C7", x"02D0", x"8803", x"07B0", x"82D5", x"02CA", x"8803", x"07B0",  -- 208
        x"82D2", x"02D5", x"82D3", x"0326", x"81B4", x"C1B0", x"4327", x"82D6",  -- 216
        x"03C7", x"82D7", x"0328", x"81BF", x"C1B5", x"8830", x"02CF", x"12CF",  -- 224
        x"1316", x"8901", x"02D4", x"83C7", x"02D0", x"8803", x"07A8", x"82D5",  -- 232
        x"02CA", x"8803", x"07A8", x"82D2", x"02D5", x"82D3", x"0329", x"81B4",  -- 240
        x"C1B0", x"4327", x"82D6", x"03C7", x"82D7", x"032A", x"81BF", x"C1B5",  -- 248
        x"8830", x"02CC", x"132B", x"82CC", x"332C", x"D109", x"02CC", x"332C",  -- 256
        x"82CC", x"02CF", x"1316", x"82CF", x"C098", x"0807", x"430B", x"83C7",  -- 264
        x"03CE", x"43CE", x"432D", x"132E", x"43C7", x"82D8", x"02D9", x"12D8",  -- 272
        x"82D9", x"02D8", x"432F", x"83C7", x"02DA", x"33C7", x"82DA", x"02D8",  -- 280
        x"4330", x"83C7", x"02DB", x"33C7", x"82DB", x"03B7", x"1810", x"1810",  -- 288
        x"1810", x"1810", x"1810", x"82D8", x"03D7", x"4331", x"1332", x"42D8",  -- 296
        x"4333", x"82DC", x"4334", x"12DC", x"82DD", x"02DC", x"4335", x"82DE",  -- 304
        x"02D9", x"32DC", x"82DF", x"02DA", x"32DD", x"1336", x"82E0", x"02DB",  -- 312
        x"32DE", x"82E1", x"03E7", x"4337", x"82E2", x"03E7", x"4338", x"82E3",  -- 320
        x"03E7", x"4339", x"82E4", x"03E7", x"433A", x"82E5", x"03DF", x"433B",  -- 328
        x"1316", x"82E6", x"03DF", x"433C", x"82E7", x"03DF", x"433D", x"82E8",  -- 336
        x"030A", x"82E9", x"02E9", x"3321", x"E16A", x"033E", x"81D7", x"C1C0",  -- 344
        x"033F", x"823C", x"C1D8", x"0340", x"8267", x"C23D", x"0341", x"8293",  -- 352
        x"C268", x"C15A", x"030A", x"82D0", x"03B7", x"4310", x"3342", x"82EA",  -- 360
        x"03B7", x"4343", x"82EB", x"02EA", x"42EA", x"13BF", x"13CF", x"82EC",  -- 368
        x"A000", x"02EA", x"8806", x"13C6", x"8805", x"02EC", x"8809", x"02EA",  -- 376
        x"4344", x"8884", x"02EA", x"12EB", x"82EA", x"02D0", x"1316", x"82D0",  -- 384
        x"3314", x"E195", x"02D0", x"3345", x"E191", x"0346", x"81D7", x"C1C0",  -- 392
        x"C194", x"0347", x"823C", x"C1D8", x"C1A1", x"02D0", x"3348", x"E19C",  -- 400
        x"0349", x"8267", x"C23D", x"C1A1", x"034A", x"8293", x"C268", x"030A",  -- 408
        x"82D0", x"C173", x"C1A2", x"02D1", x"1810", x"1810", x"1810", x"1810",  -- 416
        x"82ED", x"02ED", x"82EE", x"E1AE", x"1311", x"82EE", x"02EE", x"C1A3",  -- 424
        x"02D2", x"32D3", x"42C9", x"12D3", x"C1B0", x"02D7", x"1810", x"1810",  -- 432
        x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"12D6", x"C1B5",  -- 440
        x"02DF", x"12DC", x"82DF", x"82EF", x"034B", x"82B2", x"C294", x"82F0",  -- 448
        x"02DF", x"130B", x"82EF", x"034C", x"82B2", x"C294", x"82F1", x"02E0",  -- 456
        x"12DD", x"82E0", x"82EF", x"034D", x"82B2", x"C294", x"82F2", x"C1C0",  -- 464
        x"02E0", x"130B", x"82EF", x"034E", x"82B2", x"C294", x"82F3", x"02F2",  -- 472
        x"42E3", x"82F4", x"02F3", x"42E3", x"82F5", x"02F2", x"42E5", x"82F6",  -- 480
        x"02F3", x"42E5", x"82F7", x"02E1", x"12DE", x"82E1", x"82EF", x"034F",  -- 488
        x"82B2", x"C294", x"42E4", x"82F8", x"02E1", x"130B", x"82EF", x"0350",  -- 496
        x"82B2", x"C294", x"42E4", x"82F9", x"02F0", x"42E2", x"82FA", x"02F1",  -- 504
        x"42E2", x"82FB", x"02F0", x"42E7", x"82FC", x"02FB", x"E208", x"4311",  -- 512
        x"42E8", x"82FD", x"033B", x"32FD", x"82FE", x"02E6", x"12FC", x"82D7",  -- 520
        x"02FE", x"82D6", x"0351", x"81BF", x"C1B5", x"82FF", x"02E6", x"32FC",  -- 528
        x"82D7", x"02FE", x"82D6", x"0352", x"81BF", x"C1B5", x"8300", x"02F1",  -- 536
        x"42E7", x"82FC", x"02FA", x"E225", x"4311", x"42E8", x"82FD", x"033B",  -- 544
        x"32FD", x"82FE", x"02E6", x"12FC", x"82D7", x"02FE", x"82D6", x"0353",  -- 552
        x"81BF", x"C1B5", x"8301", x"02E6", x"32FC", x"82D7", x"02FE", x"82D6",  -- 560
        x"0354", x"81BF", x"C1B5", x"8302", x"C1D8", x"02E9", x"8812", x"0315",  -- 568
        x"32FA", x"32F4", x"8303", x"0355", x"82C7", x"C2B3", x"8821", x"02F8",  -- 576
        x"12F6", x"8814", x"02FF", x"8881", x"0315", x"32FB", x"12F4", x"8303",  -- 584
        x"0356", x"82C7", x"C2B3", x"8821", x"02F9", x"32F6", x"8814", x"0301",  -- 592
        x"8881", x"0315", x"12FA", x"32F5", x"8303", x"0357", x"82C7", x"C2B3",  -- 600
        x"8821", x"030A", x"32F8", x"12F7", x"8814", x"0300", x"8881", x"C23D",  -- 608
        x"0315", x"12FB", x"12F5", x"8303", x"0358", x"82C7", x"C2B3", x"8821",  -- 616
        x"02F8", x"32F7", x"8814", x"0302", x"8881", x"0315", x"32FB", x"32F5",  -- 624
        x"8303", x"0359", x"82C7", x"C2B3", x"8821", x"030A", x"32F9", x"12F7",  -- 632
        x"8814", x"0301", x"8881", x"0315", x"12FA", x"32F4", x"8303", x"035A",  -- 640
        x"82C7", x"C2B3", x"8821", x"02F9", x"12F6", x"8814", x"0300", x"8881",  -- 648
        x"02E9", x"135B", x"82E9", x"C268", x"02EF", x"330B", x"D29B", x"032C",  -- 656
        x"32EF", x"82EF", x"C2A1", x"02EF", x"335C", x"E2A1", x"0311", x"32EF",  -- 664
        x"82EF", x"02EF", x"12EF", x"82EF", x"42EF", x"8304", x"435D", x"8305",  -- 672
        x"035E", x"3305", x"4304", x"8306", x"035F", x"3306", x"8307", x"02EF",  -- 680
        x"4307", x"1810", x"C294", x"0303", x"82D1", x"0360", x"81AF", x"C1A3",  -- 688
        x"8308", x"4361", x"1362", x"4308", x"130B", x"8308", x"0303", x"4321",  -- 696
        x"8309", x"8803", x"0308", x"47F0", x"42CB", x"1810", x"1810", x"C2B3",  -- 704
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 712
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 720
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 728
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 736
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 744
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 752
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 760
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 768
        x"0000", x"0000", x"0000", x"4000", x"0190", x"0020", x"0200", x"0040",  -- 776
        x"1000", x"8000", x"00A0", x"17EB", x"0003", x"6000", x"0001", x"000A",  -- 784
        x"001A", x"FFC0", x"0023", x"000E", x"001F", x"0280", x"7333", x"0006",  -- 792
        x"3000", x"0010", x"C0B8", x"C0C9", x"34AF", x"0032", x"C0DE", x"6958",  -- 800
        x"C0E5", x"C0F9", x"C100", x"15C3", x"7FFF", x"0C61", x"00A7", x"599A",  -- 808
        x"6666", x"4B33", x"119A", x"1E57", x"5D71", x"4F5C", x"28BE", x"10B8",  -- 816
        x"0744", x"2BA6", x"0E14", x"0080", x"004E", x"00CE", x"C160", x"C163",  -- 824
        x"C166", x"C169", x"4380", x"2000", x"0111", x"0002", x"C190", x"C194",  -- 832
        x"0004", x"C19B", x"C19F", x"C1C7", x"C1CE", x"C1D6", x"C1DE", x"C1F2",  -- 840
        x"C1FA", x"C215", x"C21E", x"C232", x"C23B", x"C246", x"C253", x"C260",  -- 848
        x"C26F", x"C27C", x"C28A", x"0008", x"C000", x"04A7", x"292B", x"647C",  -- 856
        x"C2B8", x"15FB", x"2A05", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 864
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 872
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 880
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 888
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 896
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 904
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 912
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 920
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 928
        x"FFD5", x"FF84", x"FFAB", x"002B", x"007C", x"0055", x"FFD5", x"0000",  -- 936
        x"007C", x"0015", x"FF95", x"FF84", x"FFEB", x"006B", x"007C", x"0000",  -- 944
        x"004D", x"00E3", x"0096", x"00B3", x"001D", x"006A", x"004D", x"0000",  -- 952
        x"00F0", x"0078", x"0050", x"003C", x"0030", x"0028", x"0000", x"0000",  -- 960
        x"000A", x"0015", x"001F", x"002A", x"0034", x"003E", x"0000", x"0000",  -- 968
        x"4000", x"2000", x"1555", x"1000", x"0CCD", x"0AAB", x"0000", x"0000",  -- 976
        x"0220", x"0220", x"0330", x"05A8", x"05A8", x"05A8", x"05A8", x"0000",  -- 984
        x"7080", x"7080", x"7080", x"3F48", x"3F48", x"3F48", x"3F48", x"0000",  -- 992
        x"0080", x"0100", x"00C0", x"0120", x"0240", x"00F0", x"01E0", x"0000",  -- 1000
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0100",  -- 1008
        x"0200", x"0400", x"0800", x"1000", x"2000", x"4000", x"7FFF", x"0000"   -- 1016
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
    type t_lk is array (0 to 511) of std_logic_vector(23 downto 0);
    signal r_l0, r_l1 : t_ly := (others => (others => '0'));
    signal r_k0, r_k1 : t_lk := (others => (others => '0'));
    signal q_l0, q_l1 : std_logic_vector(7 downto 0) := (others => '0');
    signal q_k0, q_k1 : std_logic_vector(23 downto 0) := (others => '0');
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

    -- the line's number: four lines from knot to knot
    signal s_kl   : unsigned(3 downto 0) := (others => '0');
    signal s_k0, s_k1, s_kf : unsigned(1 downto 0);

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_cm : signal is true;
    attribute no_rw_check of r_l0 : signal is true;
    attribute no_rw_check of r_l1 : signal is true;
    attribute no_rw_check of r_k0 : signal is true;
    attribute no_rw_check of r_k1 : signal is true;

    -- outputs of the processor
    signal o_x : std_logic;
    signal o_sh : std_logic;
    signal o_sy : std_logic;
    signal o_sq : std_logic;
    signal o_cam : std_logic;
    signal o_m_0 : std_logic;
    signal o_m_s : std_logic;
    signal o_ts_a : std_logic;
    signal o_ts_d : std_logic;
    signal o_ta_d : std_logic;
    signal o_bb : std_logic;
    signal o_rv : std_logic;
    signal o_tc_a : std_logic;
    signal o_tc_d : std_logic;
    signal o_kw : std_logic;
    signal o_tm_d : std_logic;
    signal o_kd : std_logic;
    signal o_kn : std_logic;
    signal o_fo : std_logic;
    signal o_tt_a : std_logic;
    signal o_tt_d : std_logic;
    signal o_kt : std_logic;
    signal o_rp : std_logic;
    signal o_gf : std_logic;

    -- the pixel pipeline
    signal p_sh : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_sy : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_cam : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_bb : unsigned(6 downto 0) := to_unsigned(0, 7);
    signal p_rv : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_kw : unsigned(6 downto 0) := to_unsigned(0, 7);
    signal p_kd : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_kn : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_fo : unsigned(6 downto 0) := to_unsigned(0, 7);
    signal p_kt : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_rp : unsigned(2 downto 0) := to_unsigned(0, 3);
    signal p_gf : unsigned(0 downto 0) := to_unsigned(0, 1);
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
    signal n_m : unsigned(22 downto 0) := (others => '0');
    signal r_m, r_m0 : unsigned(22 downto 0) := (others => '0');
    signal n_m_d1 : unsigned(22 downto 0) := (others => '0');
    signal n_m_d2 : unsigned(22 downto 0) := (others => '0');
    signal n_m_d3 : unsigned(22 downto 0) := (others => '0');
    signal n_m_d4 : unsigned(22 downto 0) := (others => '0');
    signal n_m_d5 : unsigned(22 downto 0) := (others => '0');
    signal n_m_d6 : unsigned(22 downto 0) := (others => '0');
    signal n_m_d7 : unsigned(22 downto 0) := (others => '0');
    signal n_m_d8 : unsigned(22 downto 0) := (others => '0');
    signal n_m_d9 : unsigned(22 downto 0) := (others => '0');
    signal n_m_d10 : unsigned(22 downto 0) := (others => '0');
    signal n_m_d11 : unsigned(22 downto 0) := (others => '0');
    signal n_m_d12 : unsigned(22 downto 0) := (others => '0');
    signal n_x_wy : unsigned(7 downto 0) := (others => '0');
    signal w66 : unsigned(9 downto 0);
    signal w67 : unsigned(7 downto 0);
    signal n_x_wc : unsigned(7 downto 0) := (others => '0');
    signal w68 : unsigned(8 downto 0);
    signal w69 : unsigned(7 downto 0);
    signal n_ua : unsigned(10 downto 0) := (others => '0');
    signal w70 : unsigned(11 downto 0);
    signal w71 : unsigned(11 downto 0);
    signal w72 : unsigned(11 downto 0);
    signal w73 : unsigned(0 downto 0);
    signal w74 : unsigned(11 downto 0);
    signal w75 : unsigned(10 downto 0);
    signal n_ua_d1 : unsigned(10 downto 0) := (others => '0');
    signal n_ua_d2 : unsigned(10 downto 0) := (others => '0');
    signal n_xo : unsigned(1 downto 0) := (others => '0');
    signal n_tb : unsigned(14 downto 0) := (others => '0');
    type t_tb is array (0 to 255) of std_logic_vector(14 downto 0);
    constant C_tb : t_tb := (
        "000000000001000", "000000100001000", "000001000001000", "000001100001000", "000010000001000", "000010100001000",
        "000011000001000", "000011100001000", "000100000001000", "000100100001000", "000101000001000", "000101100001000",
        "000110000001000", "000110100001000", "000111000001000", "000111100001000", "001000000000111", "001000011101000",
        "001000111101000", "001001011101000", "001001111101000", "001010011101000", "001010111101000", "001011011100111",
        "001011111001000", "001100011001000", "001100111001000", "001101011000111", "001101110101000", "001110010101000",
        "001110110100111", "001111010001000", "001111110001000", "010000010000111", "010000101101000", "010001001100111",
        "010001101001000", "010010001000111", "010010100101000", "010011000100111", "010011100001000", "010100000000111",
        "010100011100111", "010100111001000", "010101011000111", "010101110100111", "010110010000111", "010110101100111",
        "010111001001000", "010111101000111", "011000000100111", "011000100000111", "011000111100111", "011001011000111",
        "011001110100111", "011010010000111", "011010101100110", "011011000100111", "011011100000111", "011011111100111",
        "011100011000110", "011100110000111", "011101001100110", "011101100100111", "011110000000110", "011110011000111",
        "011110110100110", "011111001100111", "011111101000110", "100000000000110", "100000011000110", "100000110000110",
        "100001001000111", "100001100100110", "100001111100110", "100010010100101", "100010101000110", "100011000000110",
        "100011011000110", "100011110000110", "100100001000101", "100100011100110", "100100110100101", "100101001000110",
        "100101100000101", "100101110100101", "100110001000110", "100110100000101", "100110110100101", "100111001000101",
        "100111011100101", "100111110000101", "101000000100101", "101000011000101", "101000101100100", "101000111100101",
        "101001010000101", "101001100100100", "101001110100101", "101010001000100", "101010011000100", "101010101000100",
        "101010111000101", "101011001100100", "101011011100100", "101011101100100", "101011111100011", "101100001000100",
        "101100011000100", "101100101000100", "101100111000011", "101101000100011", "101101010000100", "101101100000011",
        "101101101100011", "101101111000011", "101110000100011", "101110010000011", "101110011100011", "101110101000011",
        "101110110100011", "101111000000010", "101111001000011", "101111010100010", "101111011100011", "101111101000010",
        "101111110000010", "101111111000010", "110000000000010", "110000001000010", "110000010000010", "110000011000001",
        "110000011100010", "110000100100001", "110000101000010", "110000110000001", "110000110100001", "110000111000001",
        "110000111100001", "110001000000001", "110001000100001", "110001001000000", "110001001000001", "110001001100001",
        "110001010000000", "110001010000000", "110001010000000", "110001010000000", "110001010000000", "110001010000000",
        "110001010000000", "110001010011111", "110001001100000", "110001001111111", "110001001011111", "110001000100000",
        "110001000111111", "110001000011111", "110000111111110", "110000110111111", "110000110011111", "110000101111110",
        "110000100111110", "110000011111111", "110000011011110", "110000010011110", "110000001011101", "101111111111110",
        "101111110111110", "101111101111101", "101111100011110", "101111011011101", "101111001111101", "101111000011101",
        "101110110111101", "101110101011100", "101110011011101", "101110001111101", "101110000011100", "101101110011100",
        "101101100011100", "101101010011100", "101101000011100", "101100110011100", "101100100011011", "101100001111011",
        "101011111011100", "101011101011011", "101011010111011", "101011000011011", "101010101111010", "101010010111011",
        "101010000011010", "101001101011011", "101001010111010", "101000111111010", "101000100111010", "101000001111001",
        "100111110011010", "100111011011001", "100110111111010", "100110100111001", "100110001011001", "100101101111001",
        "100101010011000", "100100110011001", "100100010111000", "100011110111001", "100011011011000", "100010111011000",
        "100010011010111", "100001110111000", "100001010110111", "100000110011000", "100000010010111", "011111101110111",
        "011111001010111", "011110100110110", "011101111110111", "011101011010110", "011100110010110", "011100001010110",
        "011011100010110", "011010111010110", "011010010010110", "011001101010101", "011000111110101", "011000010010101",
        "010111100110101", "010110111010101", "010110001110100", "010101011110101", "010100110010100", "010100000010100",
        "010011010010100", "010010100010011", "010001101110100", "010000111110011", "010000001010100", "001111011010010",
        "001110100010011", "001101101110011", "001100111010010", "001100000010011", "001011001110010", "001010010110010",
        "001001011110001", "001000100010010", "000111101010001", "000110101110010", "000101110110001", "000100111010001",
        "000011111110000", "000010111110001", "000010000010000", "000001000010000");
    signal q_tb : unsigned(14 downto 0) := (others => '0');
    signal w76 : unsigned(7 downto 0);
    signal n_tb_d1 : unsigned(14 downto 0) := (others => '0');
    signal n_ts : unsigned(15 downto 0) := (others => '0');
    type t_ts is array (0 to 31) of std_logic_vector(15 downto 0);
    signal r_ts : t_ts := (others => (others => '0'));
    attribute no_rw_check of r_ts : signal is true;
    signal q_ts : unsigned(15 downto 0) := (others => '0');
    signal a_ts : unsigned(4 downto 0) := (others => '0');
    signal w77 : unsigned(0 downto 0);
    signal w78 : unsigned(1 downto 0);
    signal w79 : unsigned(2 downto 0);
    signal w80 : unsigned(4 downto 0);
    signal n_xox : unsigned(1 downto 0) := (others => '0');
    signal n_ta : unsigned(15 downto 0) := (others => '0');
    type t_ta is array (0 to 31) of std_logic_vector(15 downto 0);
    signal r_ta : t_ta := (others => (others => '0'));
    attribute no_rw_check of r_ta : signal is true;
    signal q_ta : unsigned(15 downto 0) := (others => '0');
    signal w81 : unsigned(4 downto 0);
    signal n_xoxx : unsigned(1 downto 0) := (others => '0');
    signal n_tm3_0 : unsigned(7 downto 0) := (others => '0');
    signal w82 : unsigned(4 downto 0);
    signal w83 : unsigned(2 downto 0);
    signal w84 : unsigned(7 downto 0);
    signal n_sq0 : unsigned(15 downto 0) := (others => '0');
    signal w85 : unsigned(0 downto 0);
    signal w86 : unsigned(0 downto 0);
    signal w87 : unsigned(0 downto 0);
    signal w88 : unsigned(0 downto 0);
    signal w89 : unsigned(0 downto 0);
    signal w90 : unsigned(15 downto 0);
    signal n_sq0_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_sq0_d2 : unsigned(15 downto 0) := (others => '0');
    signal n_sq1 : unsigned(15 downto 0) := (others => '0');
    signal w91 : unsigned(0 downto 0);
    signal w92 : unsigned(0 downto 0);
    signal w93 : unsigned(0 downto 0);
    signal w94 : unsigned(15 downto 0);
    signal n_ln0 : unsigned(12 downto 0) := (others => '0');
    signal w95 : unsigned(12 downto 0);
    signal w96 : unsigned(0 downto 0);
    signal w97 : unsigned(0 downto 0);
    signal w98 : unsigned(0 downto 0);
    signal w99 : unsigned(0 downto 0);
    signal w100 : unsigned(0 downto 0);
    signal w101 : unsigned(12 downto 0);
    signal n_ln0_d1 : unsigned(12 downto 0) := (others => '0');
    signal n_ln0_d2 : unsigned(12 downto 0) := (others => '0');
    signal n_ln1 : unsigned(12 downto 0) := (others => '0');
    signal w102 : unsigned(0 downto 0);
    signal w103 : unsigned(0 downto 0);
    signal w104 : unsigned(0 downto 0);
    signal w105 : unsigned(12 downto 0);
    signal n_t3 : unsigned(9 downto 0) := (others => '0');
    signal w106 : unsigned(9 downto 0);
    signal w107 : unsigned(12 downto 0);
    signal w108 : unsigned(14 downto 0);
    signal w109 : unsigned(11 downto 0);
    signal w110 : unsigned(9 downto 0);
    signal n_sqd : unsigned(16 downto 0) := (others => '0');
    signal w111 : unsigned(16 downto 0);
    signal n_lnd : unsigned(13 downto 0) := (others => '0');
    signal w112 : unsigned(13 downto 0);
    signal n_bt_0 : unsigned(13 downto 0) := (others => '0');
    signal w113 : unsigned(3 downto 0);
    signal w114 : unsigned(13 downto 0);
    signal n_bt_1 : unsigned(12 downto 0) := (others => '0');
    signal w115 : unsigned(2 downto 0);
    signal w116 : unsigned(12 downto 0);
    signal n_sqm_0 : unsigned(18 downto 0) := (others => '0');
    signal w117 : unsigned(18 downto 0);
    signal n_lnm_0 : unsigned(15 downto 0) := (others => '0');
    signal w118 : unsigned(15 downto 0);
    signal n_bt : unsigned(9 downto 0) := (others => '0');
    signal w119 : unsigned(16 downto 0);
    signal w120 : unsigned(16 downto 0);
    signal w121 : unsigned(9 downto 0);
    signal n_sqx : unsigned(15 downto 0) := (others => '0');
    signal w122 : unsigned(16 downto 0);
    signal w123 : unsigned(17 downto 0);
    signal w124 : unsigned(15 downto 0);
    signal n_sqx_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_ln : unsigned(11 downto 0) := (others => '0');
    signal w125 : unsigned(13 downto 0);
    signal w126 : unsigned(14 downto 0);
    signal w127 : unsigned(11 downto 0);
    signal n_w : unsigned(11 downto 0) := (others => '0');
    signal w128 : unsigned(11 downto 0);
    signal w129 : unsigned(11 downto 0);
    signal w130 : unsigned(0 downto 0);
    signal w131 : unsigned(10 downto 0);
    signal w132 : unsigned(0 downto 0);
    signal w133 : unsigned(0 downto 0);
    signal w134 : unsigned(10 downto 0);
    signal w135 : unsigned(13 downto 0);
    signal w136 : unsigned(12 downto 0);
    signal w137 : unsigned(11 downto 0);
    signal n_wa : unsigned(12 downto 0) := (others => '0');
    signal w138 : unsigned(10 downto 0);
    signal w139 : unsigned(12 downto 0);
    signal n_q_0 : unsigned(19 downto 0) := (others => '0');
    signal w140 : unsigned(3 downto 0);
    signal w141 : unsigned(19 downto 0);
    signal n_q_1 : unsigned(19 downto 0) := (others => '0');
    signal w142 : unsigned(3 downto 0);
    signal w143 : unsigned(19 downto 0);
    signal n_q_2 : unsigned(19 downto 0) := (others => '0');
    signal w144 : unsigned(3 downto 0);
    signal w145 : unsigned(19 downto 0);
    signal n_q_3 : unsigned(16 downto 0) := (others => '0');
    signal w146 : unsigned(0 downto 0);
    signal w147 : unsigned(16 downto 0);
    signal n_q_s49 : unsigned(23 downto 0) := (others => '0');
    signal w148 : unsigned(23 downto 0);
    signal w149 : unsigned(23 downto 0);
    signal n_q_s50 : unsigned(20 downto 0) := (others => '0');
    signal w150 : unsigned(20 downto 0);
    signal w151 : unsigned(20 downto 0);
    signal n_q : unsigned(17 downto 0) := (others => '0');
    signal w152 : unsigned(28 downto 0);
    signal w153 : unsigned(28 downto 0);
    signal w154 : unsigned(17 downto 0);
    signal n_tc : unsigned(13 downto 0) := (others => '0');
    type t_tc is array (0 to 7) of std_logic_vector(13 downto 0);
    signal r_tc : t_tc := (others => (others => '0'));
    attribute no_rw_check of r_tc : signal is true;
    signal q_tc : unsigned(13 downto 0) := (others => '0');
    signal a_tc : unsigned(2 downto 0) := (others => '0');
    signal w155 : unsigned(2 downto 0);
    signal n_t : unsigned(14 downto 0) := (others => '0');
    signal w156 : unsigned(14 downto 0);
    signal w157 : unsigned(2 downto 0);
    signal w158 : unsigned(0 downto 0);
    signal w159 : unsigned(0 downto 0);
    signal w160 : unsigned(14 downto 0);
    signal w161 : unsigned(16 downto 0);
    signal w162 : unsigned(15 downto 0);
    signal w163 : unsigned(14 downto 0);
    signal n_x9 : unsigned(17 downto 0) := (others => '0');
    signal w164 : unsigned(13 downto 0);
    signal w165 : unsigned(0 downto 0);
    signal w166 : unsigned(13 downto 0);
    signal w167 : unsigned(16 downto 0);
    signal w168 : unsigned(17 downto 0);
    signal w169 : unsigned(17 downto 0);
    signal n_x45 : unsigned(22 downto 0) := (others => '0');
    signal w170 : unsigned(19 downto 0);
    signal w171 : unsigned(19 downto 0);
    signal w172 : unsigned(0 downto 0);
    signal w173 : unsigned(21 downto 0);
    signal w174 : unsigned(22 downto 0);
    signal w175 : unsigned(22 downto 0);
    signal n_xr : unsigned(13 downto 0) := (others => '0');
    signal w176 : unsigned(15 downto 0);
    signal w177 : unsigned(13 downto 0);
    signal w178 : unsigned(19 downto 0);
    signal w179 : unsigned(13 downto 0);
    signal w180 : unsigned(18 downto 0);
    signal w181 : unsigned(13 downto 0);
    signal w182 : unsigned(13 downto 0);
    signal w183 : unsigned(13 downto 0);
    signal n_r : unsigned(13 downto 0) := (others => '0');
    signal w184 : unsigned(4 downto 0);
    signal w185 : unsigned(14 downto 0);
    signal w186 : unsigned(13 downto 0);
    signal n_r_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_r_d2 : unsigned(13 downto 0) := (others => '0');
    signal n_r_d3 : unsigned(13 downto 0) := (others => '0');
    signal n_r_d4 : unsigned(13 downto 0) := (others => '0');
    signal n_r_d5 : unsigned(13 downto 0) := (others => '0');
    signal n_r_d6 : unsigned(13 downto 0) := (others => '0');
    signal n_r_d7 : unsigned(13 downto 0) := (others => '0');
    signal n_r_d8 : unsigned(13 downto 0) := (others => '0');
    signal n_r_d9 : unsigned(13 downto 0) := (others => '0');
    signal n_r_d10 : unsigned(13 downto 0) := (others => '0');
    signal n_r_d11 : unsigned(13 downto 0) := (others => '0');
    signal n_r_d12 : unsigned(13 downto 0) := (others => '0');
    signal n_r_d13 : unsigned(13 downto 0) := (others => '0');
    signal n_r_d14 : unsigned(13 downto 0) := (others => '0');
    signal n_r_d15 : unsigned(13 downto 0) := (others => '0');
    signal n_mg : unsigned(22 downto 0) := (others => '0');
    signal n_mg_d1 : unsigned(22 downto 0) := (others => '0');
    signal n_mg_d2 : unsigned(22 downto 0) := (others => '0');
    signal n_mg_d3 : unsigned(22 downto 0) := (others => '0');
    signal n_mg_d4 : unsigned(22 downto 0) := (others => '0');
    signal n_mg_d5 : unsigned(22 downto 0) := (others => '0');
    signal n_mg_d6 : unsigned(22 downto 0) := (others => '0');
    signal n_mg_d7 : unsigned(22 downto 0) := (others => '0');
    signal n_en : unsigned(0 downto 0) := (others => '0');
    signal w187 : unsigned(2 downto 0);
    signal w188 : unsigned(2 downto 0);
    signal w189 : unsigned(0 downto 0);
    signal n_lye : unsigned(9 downto 0) := (others => '0');
    signal w190 : unsigned(10 downto 0);
    signal w191 : unsigned(9 downto 0);
    signal w192 : unsigned(0 downto 0);
    signal w193 : unsigned(10 downto 0);
    signal w194 : unsigned(9 downto 0);
    signal n_lyo : unsigned(9 downto 0) := (others => '0');
    signal w195 : unsigned(9 downto 0);
    signal n_lyf : unsigned(3 downto 0) := (others => '0');
    signal w196 : unsigned(2 downto 0);
    signal w197 : unsigned(0 downto 0);
    signal w198 : unsigned(2 downto 0);
    signal w199 : unsigned(0 downto 0);
    signal w200 : unsigned(3 downto 0);
    signal n_lyf_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_lyf_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_lyf_d3 : unsigned(3 downto 0) := (others => '0');
    signal n_lc_t : unsigned(12 downto 0) := (others => '0');
    signal w201 : unsigned(12 downto 0);
    signal w202 : unsigned(13 downto 0);
    signal w203 : unsigned(3 downto 0);
    signal w204 : unsigned(3 downto 0);
    signal w205 : unsigned(3 downto 0);
    signal w206 : unsigned(14 downto 0);
    signal w207 : unsigned(12 downto 0);
    signal n_st : unsigned(14 downto 0) := (others => '0');
    signal w208 : unsigned(14 downto 0);
    signal n_la : unsigned(8 downto 0) := (others => '0');
    signal w209 : unsigned(8 downto 0);
    signal w210 : unsigned(0 downto 0);
    signal w211 : unsigned(0 downto 0);
    signal w212 : unsigned(0 downto 0);
    signal w213 : unsigned(8 downto 0);
    signal n_sl : unsigned(11 downto 0) := (others => '0');
    signal w214 : unsigned(11 downto 0);
    signal w215 : unsigned(0 downto 0);
    signal w216 : unsigned(0 downto 0);
    signal w217 : unsigned(0 downto 0);
    signal w218 : unsigned(11 downto 0);
    signal n_lce : unsigned(7 downto 0) := (others => '0');
    signal w219 : unsigned(8 downto 0);
    signal w220 : unsigned(7 downto 0);
    signal w221 : unsigned(0 downto 0);
    signal w222 : unsigned(8 downto 0);
    signal w223 : unsigned(7 downto 0);
    signal n_lco : unsigned(7 downto 0) := (others => '0');
    signal w224 : unsigned(7 downto 0);
    signal n_lcf : unsigned(4 downto 0) := (others => '0');
    signal w225 : unsigned(3 downto 0);
    signal w226 : unsigned(0 downto 0);
    signal w227 : unsigned(3 downto 0);
    signal w228 : unsigned(0 downto 0);
    signal w229 : unsigned(4 downto 0);
    signal n_lcf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_lcf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_lcf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_sm : unsigned(2 downto 0) := (others => '0');
    signal w230 : unsigned(0 downto 0);
    signal w231 : unsigned(0 downto 0);
    signal w232 : unsigned(14 downto 0);
    signal w233 : unsigned(13 downto 0);
    signal w234 : unsigned(10 downto 0);
    signal w235 : unsigned(7 downto 0);
    signal w236 : unsigned(0 downto 0);
    signal w237 : unsigned(2 downto 0);
    signal n_wm_0 : unsigned(15 downto 0) := (others => '0');
    signal w238 : unsigned(3 downto 0);
    signal w239 : unsigned(15 downto 0);
    signal n_wm_1 : unsigned(14 downto 0) := (others => '0');
    signal w240 : unsigned(2 downto 0);
    signal w241 : unsigned(14 downto 0);
    signal n_l9 : unsigned(9 downto 0) := (others => '0');
    signal w242 : unsigned(5 downto 0);
    signal w243 : unsigned(8 downto 0);
    signal w244 : unsigned(9 downto 0);
    signal n_lyq0 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq1 : unsigned(7 downto 0) := (others => '0');
    signal n_xoxxx : unsigned(1 downto 0) := (others => '0');
    signal n_xoxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_sk : unsigned(2 downto 0) := (others => '0');
    signal w245 : unsigned(2 downto 0);
    signal n_sk_d1 : unsigned(2 downto 0) := (others => '0');
    signal n_sk_d2 : unsigned(2 downto 0) := (others => '0');
    signal n_sk_d3 : unsigned(2 downto 0) := (others => '0');
    signal n_sk_d4 : unsigned(2 downto 0) := (others => '0');
    signal n_sk_d5 : unsigned(2 downto 0) := (others => '0');
    signal n_sk_d6 : unsigned(2 downto 0) := (others => '0');
    signal n_wm : unsigned(11 downto 0) := (others => '0');
    signal w246 : unsigned(18 downto 0);
    signal w247 : unsigned(18 downto 0);
    signal w248 : unsigned(11 downto 0);
    signal n_h : unsigned(11 downto 0) := (others => '0');
    signal w249 : unsigned(10 downto 0);
    signal w250 : unsigned(10 downto 0);
    signal w251 : unsigned(10 downto 0);
    signal w252 : unsigned(10 downto 0);
    signal w253 : unsigned(11 downto 0);
    signal n_h_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_h_d2 : unsigned(11 downto 0) := (others => '0');
    signal n_h_d3 : unsigned(11 downto 0) := (others => '0');
    signal n_ly_d : unsigned(8 downto 0) := (others => '0');
    signal w254 : unsigned(8 downto 0);
    signal n_lc0 : unsigned(7 downto 0) := (others => '0');
    signal w255 : unsigned(0 downto 0);
    signal n_lc0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_lc0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_lc0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_lc1 : unsigned(7 downto 0) := (others => '0');
    signal w256 : unsigned(0 downto 0);
    signal n_lk0 : unsigned(7 downto 0) := (others => '0');
    signal n_lk0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_lk0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_lk0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_lk1 : unsigned(7 downto 0) := (others => '0');
    signal n_wr : unsigned(9 downto 0) := (others => '0');
    signal w257 : unsigned(9 downto 0);
    signal w258 : unsigned(5 downto 0);
    signal w259 : unsigned(9 downto 0);
    signal n_wr_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_wr_d2 : unsigned(9 downto 0) := (others => '0');
    signal n_wr_d3 : unsigned(9 downto 0) := (others => '0');
    signal n_hq : unsigned(6 downto 0) := (others => '0');
    signal w260 : unsigned(0 downto 0);
    signal w261 : unsigned(0 downto 0);
    signal w262 : unsigned(11 downto 0);
    signal w263 : unsigned(10 downto 0);
    signal w264 : unsigned(0 downto 0);
    signal w265 : unsigned(0 downto 0);
    signal w266 : unsigned(9 downto 0);
    signal w267 : unsigned(6 downto 0);
    signal n_ly_m_0 : unsigned(10 downto 0) := (others => '0');
    signal w268 : unsigned(1 downto 0);
    signal w269 : unsigned(10 downto 0);
    signal n_ly_m_1 : unsigned(10 downto 0) := (others => '0');
    signal w270 : unsigned(1 downto 0);
    signal w271 : unsigned(10 downto 0);
    signal n_lc_d : unsigned(8 downto 0) := (others => '0');
    signal w272 : unsigned(8 downto 0);
    signal n_lk_d : unsigned(8 downto 0) := (others => '0');
    signal w273 : unsigned(8 downto 0);
    signal n_w2 : unsigned(6 downto 0) := (others => '0');
    signal w274 : unsigned(0 downto 0);
    signal w275 : unsigned(1 downto 0);
    signal w276 : unsigned(0 downto 0);
    signal w277 : unsigned(7 downto 0);
    signal w278 : unsigned(6 downto 0);
    signal n_h2_0 : unsigned(11 downto 0) := (others => '0');
    signal w279 : unsigned(11 downto 0);
    signal n_h2_1 : unsigned(5 downto 0) := (others => '0');
    signal w280 : unsigned(5 downto 0);
    signal n_e_0 : unsigned(13 downto 0) := (others => '0');
    signal w281 : unsigned(9 downto 0);
    signal w282 : unsigned(0 downto 0);
    signal w283 : unsigned(9 downto 0);
    signal w284 : unsigned(3 downto 0);
    signal w285 : unsigned(13 downto 0);
    signal n_e_1 : unsigned(13 downto 0) := (others => '0');
    signal w286 : unsigned(3 downto 0);
    signal w287 : unsigned(13 downto 0);
    signal n_ly_m : unsigned(8 downto 0) := (others => '0');
    signal w288 : unsigned(12 downto 0);
    signal w289 : unsigned(12 downto 0);
    signal w290 : unsigned(8 downto 0);
    signal n_lc_m_0 : unsigned(11 downto 0) := (others => '0');
    signal w291 : unsigned(2 downto 0);
    signal w292 : unsigned(11 downto 0);
    signal n_lc_m_1 : unsigned(10 downto 0) := (others => '0');
    signal w293 : unsigned(1 downto 0);
    signal w294 : unsigned(10 downto 0);
    signal n_lk_m_0 : unsigned(11 downto 0) := (others => '0');
    signal w295 : unsigned(2 downto 0);
    signal w296 : unsigned(11 downto 0);
    signal n_lk_m_1 : unsigned(10 downto 0) := (others => '0');
    signal w297 : unsigned(1 downto 0);
    signal w298 : unsigned(10 downto 0);
    signal n_ho : unsigned(8 downto 0) := (others => '0');
    signal w299 : unsigned(8 downto 0);
    signal w300 : unsigned(7 downto 0);
    signal w301 : unsigned(8 downto 0);
    signal w302 : unsigned(7 downto 0);
    signal w303 : unsigned(8 downto 0);
    signal n_h2 : unsigned(13 downto 0) := (others => '0');
    signal w304 : unsigned(13 downto 0);
    signal w305 : unsigned(13 downto 0);
    signal n_e : unsigned(9 downto 0) := (others => '0');
    signal w306 : unsigned(17 downto 0);
    signal w307 : unsigned(17 downto 0);
    signal w308 : unsigned(9 downto 0);
    signal n_xoxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_ly : unsigned(7 downto 0) := (others => '0');
    signal w309 : unsigned(9 downto 0);
    signal w310 : unsigned(7 downto 0);
    signal n_ly_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_ly_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_ly_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_lc_m : unsigned(8 downto 0) := (others => '0');
    signal w311 : unsigned(13 downto 0);
    signal w312 : unsigned(13 downto 0);
    signal w313 : unsigned(8 downto 0);
    signal n_lk_m : unsigned(8 downto 0) := (others => '0');
    signal w314 : unsigned(13 downto 0);
    signal w315 : unsigned(13 downto 0);
    signal w316 : unsigned(8 downto 0);
    signal n_h1 : unsigned(12 downto 0) := (others => '0');
    signal w317 : unsigned(9 downto 0);
    signal w318 : unsigned(12 downto 0);
    signal n_dk_0 : unsigned(11 downto 0) := (others => '0');
    signal w319 : unsigned(7 downto 0);
    signal w320 : unsigned(3 downto 0);
    signal w321 : unsigned(11 downto 0);
    signal n_dk_1 : unsigned(9 downto 0) := (others => '0');
    signal w322 : unsigned(1 downto 0);
    signal w323 : unsigned(9 downto 0);
    signal n_es : unsigned(11 downto 0) := (others => '0');
    signal w324 : unsigned(11 downto 0);
    signal n_es_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_es_d2 : unsigned(11 downto 0) := (others => '0');
    signal n_es_d3 : unsigned(11 downto 0) := (others => '0');
    signal n_es_d4 : unsigned(11 downto 0) := (others => '0');
    signal n_es_d5 : unsigned(11 downto 0) := (others => '0');
    signal n_es_d6 : unsigned(11 downto 0) := (others => '0');
    signal n_lc : unsigned(7 downto 0) := (others => '0');
    signal w325 : unsigned(9 downto 0);
    signal w326 : unsigned(7 downto 0);
    signal n_lc_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_lc_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_lc_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_lk : unsigned(7 downto 0) := (others => '0');
    signal w327 : unsigned(9 downto 0);
    signal w328 : unsigned(7 downto 0);
    signal n_p_0 : unsigned(15 downto 0) := (others => '0');
    signal w329 : unsigned(11 downto 0);
    signal w330 : unsigned(3 downto 0);
    signal w331 : unsigned(15 downto 0);
    signal n_p_1 : unsigned(15 downto 0) := (others => '0');
    signal w332 : unsigned(3 downto 0);
    signal w333 : unsigned(15 downto 0);
    signal n_p_2 : unsigned(12 downto 0) := (others => '0');
    signal w334 : unsigned(1 downto 0);
    signal w335 : unsigned(12 downto 0);
    signal n_p_2_d1 : unsigned(12 downto 0) := (others => '0');
    signal n_tm : unsigned(15 downto 0) := (others => '0');
    type t_tm is array (0 to 31) of std_logic_vector(15 downto 0);
    signal r_tm : t_tm := (others => (others => '0'));
    attribute no_rw_check of r_tm : signal is true;
    signal q_tm : unsigned(15 downto 0) := (others => '0');
    signal w336 : unsigned(2 downto 0);
    signal w337 : unsigned(4 downto 0);
    signal n_tm_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_tm_d2 : unsigned(15 downto 0) := (others => '0');
    signal n_tm_d3 : unsigned(15 downto 0) := (others => '0');
    signal n_tm_d4 : unsigned(15 downto 0) := (others => '0');
    signal n_tm_d5 : unsigned(15 downto 0) := (others => '0');
    signal n_dk : unsigned(4 downto 0) := (others => '0');
    signal w338 : unsigned(13 downto 0);
    signal w339 : unsigned(13 downto 0);
    signal w340 : unsigned(4 downto 0);
    signal n_ec : unsigned(5 downto 0) := (others => '0');
    signal w341 : unsigned(0 downto 0);
    signal w342 : unsigned(4 downto 0);
    signal w343 : unsigned(0 downto 0);
    signal w344 : unsigned(5 downto 0);
    signal n_tt : unsigned(15 downto 0) := (others => '0');
    type t_tt is array (0 to 15) of std_logic_vector(15 downto 0);
    signal r_tt : t_tt := (others => (others => '0'));
    attribute no_rw_check of r_tt : signal is true;
    signal q_tt : unsigned(15 downto 0) := (others => '0');
    signal a_tt : unsigned(3 downto 0) := (others => '0');
    signal w345 : unsigned(0 downto 0);
    signal w346 : unsigned(3 downto 0);
    signal n_tt_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_tt_d2 : unsigned(15 downto 0) := (others => '0');
    signal n_tt_d3 : unsigned(15 downto 0) := (others => '0');
    signal n_tt_d4 : unsigned(15 downto 0) := (others => '0');
    signal n_ye : unsigned(8 downto 0) := (others => '0');
    signal w347 : unsigned(8 downto 0);
    signal n_p_s110 : unsigned(19 downto 0) := (others => '0');
    signal w348 : unsigned(19 downto 0);
    signal w349 : unsigned(19 downto 0);
    signal n_bd : unsigned(7 downto 0) := (others => '0');
    signal w350 : unsigned(7 downto 0);
    signal w351 : unsigned(8 downto 0);
    signal w352 : unsigned(7 downto 0);
    signal n_shx : unsigned(5 downto 0) := (others => '0');
    signal w353 : unsigned(5 downto 0);
    signal n_ym_0 : unsigned(11 downto 0) := (others => '0');
    signal w354 : unsigned(11 downto 0);
    signal n_p : unsigned(13 downto 0) := (others => '0');
    signal w355 : unsigned(20 downto 0);
    signal w356 : unsigned(21 downto 0);
    signal w357 : unsigned(13 downto 0);
    signal n_gn_0 : unsigned(10 downto 0) := (others => '0');
    signal w358 : unsigned(3 downto 0);
    signal w359 : unsigned(10 downto 0);
    signal n_gn_1 : unsigned(8 downto 0) := (others => '0');
    signal w360 : unsigned(1 downto 0);
    signal w361 : unsigned(8 downto 0);
    signal n_ys : unsigned(7 downto 0) := (others => '0');
    signal w362 : unsigned(9 downto 0);
    signal w363 : unsigned(10 downto 0);
    signal w364 : unsigned(7 downto 0);
    signal n_pa : unsigned(7 downto 0) := (others => '0');
    signal w365 : unsigned(6 downto 0);
    signal w366 : unsigned(13 downto 0);
    signal w367 : unsigned(0 downto 0);
    signal w368 : unsigned(4 downto 0);
    signal w369 : unsigned(0 downto 0);
    signal w370 : unsigned(7 downto 0);
    signal n_gn : unsigned(7 downto 0) := (others => '0');
    signal w371 : unsigned(12 downto 0);
    signal w372 : unsigned(12 downto 0);
    signal w373 : unsigned(7 downto 0);
    signal n_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w374 : unsigned(3 downto 0);
    signal w375 : unsigned(11 downto 0);
    signal n_yg_1 : unsigned(11 downto 0) := (others => '0');
    signal w376 : unsigned(3 downto 0);
    signal w377 : unsigned(11 downto 0);
    signal n_cg_0 : unsigned(11 downto 0) := (others => '0');
    signal w378 : unsigned(3 downto 0);
    signal w379 : unsigned(11 downto 0);
    signal n_cg_1 : unsigned(11 downto 0) := (others => '0');
    signal w380 : unsigned(3 downto 0);
    signal w381 : unsigned(11 downto 0);
    signal n_hr : unsigned(7 downto 0) := (others => '0');
    type t_hr is array (0 to 255) of std_logic_vector(7 downto 0);
    constant C_hr : t_hr := (
        "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000",
        "00000000", "00000000", "00000000", "00000001", "00000001", "00000001", "00000001", "00000001", "00000001", "00000001",
        "00000001", "00000001", "00000001", "00000010", "00000010", "00000010", "00000010", "00000011", "00000011", "00000011",
        "00000011", "00000100", "00000100", "00000101", "00000101", "00000110", "00000110", "00000111", "00000111", "00001000",
        "00001001", "00001010", "00001010", "00001011", "00001100", "00001101", "00001110", "00010000", "00010001", "00010010",
        "00010100", "00010101", "00010111", "00011001", "00011010", "00011100", "00011110", "00100000", "00100011", "00100101",
        "00100111", "00101010", "00101100", "00101111", "00110010", "00110101", "00111000", "00111011", "00111110", "01000001",
        "01000101", "01001000", "01001100", "01001111", "01010011", "01010111", "01011011", "01011111", "01100010", "01100110",
        "01101010", "01101110", "01110010", "01110110", "01111010", "01111110", "10000010", "10000110", "10001010", "10001101",
        "10010001", "10010100", "10011000", "10011011", "10011110", "10100001", "10100100", "10100111", "10101001", "10101100",
        "10101110", "10110000", "10110010", "10110011", "10110101", "10110110", "10110111", "10110111", "10111000", "10111000",
        "10111000", "10111000", "10110111", "10110111", "10110110", "10110101", "10110011", "10110010", "10110000", "10101110",
        "10101100", "10101001", "10100111", "10100100", "10100001", "10011110", "10011011", "10011000", "10010100", "10010001",
        "10001101", "10001010", "10000110", "10000010", "01111110", "01111010", "01110110", "01110010", "01101110", "01101010",
        "01100110", "01100010", "01011111", "01011011", "01010111", "01010011", "01001111", "01001100", "01001000", "01000101",
        "01000001", "00111110", "00111011", "00111000", "00110101", "00110010", "00101111", "00101100", "00101010", "00100111",
        "00100101", "00100011", "00100001", "00011111", "00011101", "00011011", "00011010", "00011000", "00010111", "00010111",
        "00010110", "00010111", "00010111", "00011000", "00011010", "00011101", "00100000", "00100101", "00101011", "00110010",
        "00111010", "01000100", "01001111", "01011011", "01101000", "01110111", "10000110", "10010110", "10100110", "10110110",
        "11000101", "11010011", "11100000", "11101011", "11110100", "11111010", "11111110", "11111110", "11111100", "11110111",
        "11110000", "11100110", "11011010", "11001100", "10111101", "10101101", "10011101", "10001100", "01111100", "01101101",
        "01011110", "01010000", "01000100", "00111001", "00101111", "00100110", "00011111", "00011001", "00010011", "00001111",
        "00001100", "00001001", "00000111", "00000101", "00000100", "00000011", "00000010", "00000001", "00000001", "00000001",
        "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000",
        "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000",
        "00000000", "00000000", "00000000", "00000000", "00000000", "00000000");
    signal q_hr : unsigned(7 downto 0) := (others => '0');
    signal n_yg : unsigned(7 downto 0) := (others => '0');
    signal w382 : unsigned(15 downto 0);
    signal w383 : unsigned(15 downto 0);
    signal w384 : unsigned(7 downto 0);
    signal n_cg : unsigned(7 downto 0) := (others => '0');
    signal w385 : unsigned(15 downto 0);
    signal w386 : unsigned(15 downto 0);
    signal w387 : unsigned(7 downto 0);
    signal n_gy : unsigned(7 downto 0) := (others => '0');
    signal w388 : unsigned(7 downto 0);
    signal w389 : unsigned(7 downto 0);
    signal w390 : unsigned(7 downto 0);
    signal n_gt : unsigned(7 downto 0) := (others => '0');
    signal w391 : unsigned(7 downto 0);
    signal w392 : unsigned(0 downto 0);
    signal w393 : unsigned(7 downto 0);
    signal n_hl_0 : unsigned(11 downto 0) := (others => '0');
    signal w394 : unsigned(7 downto 0);
    signal w395 : unsigned(3 downto 0);
    signal w396 : unsigned(11 downto 0);
    signal n_hl_1 : unsigned(11 downto 0) := (others => '0');
    signal w397 : unsigned(3 downto 0);
    signal w398 : unsigned(11 downto 0);
    signal n_ck : unsigned(7 downto 0) := (others => '0');
    signal w399 : unsigned(8 downto 0);
    signal w400 : unsigned(8 downto 0);
    signal w401 : unsigned(9 downto 0);
    signal w402 : unsigned(6 downto 0);
    signal w403 : unsigned(7 downto 0);
    signal n_ck_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_ct_0 : unsigned(11 downto 0) := (others => '0');
    signal w404 : unsigned(3 downto 0);
    signal w405 : unsigned(11 downto 0);
    signal n_ct_1 : unsigned(11 downto 0) := (others => '0');
    signal w406 : unsigned(3 downto 0);
    signal w407 : unsigned(11 downto 0);
    signal n_yt_0 : unsigned(11 downto 0) := (others => '0');
    signal w408 : unsigned(3 downto 0);
    signal w409 : unsigned(11 downto 0);
    signal n_yt_1 : unsigned(11 downto 0) := (others => '0');
    signal w410 : unsigned(3 downto 0);
    signal w411 : unsigned(11 downto 0);
    signal n_ng : unsigned(0 downto 0) := (others => '0');
    signal w412 : unsigned(0 downto 0);
    signal n_ng_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_ng_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_gd : unsigned(0 downto 0) := (others => '0');
    signal w413 : unsigned(6 downto 0);
    signal w414 : unsigned(6 downto 0);
    signal w415 : unsigned(0 downto 0);
    signal w416 : unsigned(0 downto 0);
    signal n_gd_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_gd_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_hl : unsigned(7 downto 0) := (others => '0');
    signal w417 : unsigned(15 downto 0);
    signal w418 : unsigned(15 downto 0);
    signal w419 : unsigned(7 downto 0);
    signal n_ct : unsigned(7 downto 0) := (others => '0');
    signal w420 : unsigned(15 downto 0);
    signal w421 : unsigned(15 downto 0);
    signal w422 : unsigned(7 downto 0);
    signal n_yt : unsigned(8 downto 0) := (others => '0');
    signal w423 : unsigned(15 downto 0);
    signal w424 : unsigned(15 downto 0);
    signal w425 : unsigned(8 downto 0);
    signal n_gr : unsigned(15 downto 0) := (others => '0');
    type t_gr is array (0 to 255) of std_logic_vector(15 downto 0);
    constant C_gr : t_gr := (
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0011001100010011", "0011010100010100", "0011010100010100", "0011010000010100", "0011001100010011", "0011000100010011",
        "0011000100010011", "0011000100010011", "0100011100011011", "0100101000011100", "0100101100011101", "0100100100011100",
        "0100010100011010", "0100001000011001", "0100000100011001", "0100001100011001", "0101100000100010", "0101110100100011",
        "0101110100100100", "0101101000100010", "0101010000100000", "0100111100011110", "0100111000011110", "0101001000011111",
        "0110100000101000", "0110111000101010", "0110111000101010", "0110100000101000", "0110000000100101", "0101101100100011",
        "0101101100100011", "0110000000100101", "0111011100101101", "0111110100110000", "0111110000101111", "0111010000101100",
        "0110101100101001", "0110010100100111", "0110011000100111", "0110111000101010", "1000010100110011", "1000101000110101",
        "1000100000110100", "0111111100110000", "0111010000101100", "0110111000101010", "0111000100101011", "0111101000101111",
        "1001001000110111", "1001011100111001", "1001001100111000", "1000100000110011", "0111110100101111", "0111100000101101",
        "0111110000101111", "1000011100110011", "1010111000111100", "1011001000111101", "1010110000111011", "1010000000110110",
        "1001010000110010", "1001000000110000", "1001011000110010", "1010001100110111", "1111100100111111", "1111110001000000",
        "1111010000111101", "1110011000111000", "1101101000110011", "1101100000110010", "1110000000110101", "1110110100111011",
        "1111111101000010", "1111111101000011", "1111111100111111", "1111111100111001", "1111111100110101", "1111111100110101",
        "1111111100111000", "1111111100111110", "1111011001000100", "1111011001000100", "1110101101000000", "1101101100111010",
        "1101000100110110", "1101000100110110", "1101110100111011", "1110110001000000", "1100001101000110", "1100000101000101",
        "1011010001000000", "1010010000111010", "1001101100110111", "1001110100111000", "1010101000111101", "1011101001000010",
        "1011101001000111", "1011011001000101", "1010100001000000", "1001100100111010", "1001000100110111", "1001010100111001",
        "1010001100111110", "1011001101000100", "1011101001000111", "1011010001000101", "1010011000111111", "1001011100111001",
        "1001000000110111", "1001011000111001", "1010010100111111", "1011010001000101", "1011100001000110", "1011000101000011",
        "1010001000111110", "1001010000111000", "1000111100110111", "1001011100111001", "1010011000111111", "1011010001000100",
        "1011010101000101", "1010110001000001", "1001110100111100", "1001000000110111", "1000110100110110", "1001011000111001",
        "1010010100111111", "1011001001000100", "1010111101000011", "1010010100111111", "1001011000111001", "1000101100110101",
        "1000101000110101", "1001010000111000", "1010001100111110", "1010111001000010", "1010011101000000", "1001110100111100",
        "1000111100110110", "1000010100110011", "1000011000110011", "1001000000110111", "1001111000111100", "1010100001000000",
        "1001111000111100", "1001001100111000", "1000011000110011", "0111111000110000", "1000000100110001", "1000101100110101",
        "1001100000111010", "1010000000111101", "1001001100111000", "1000100000110100", "0111110100101111", "0111011100101101",
        "0111101000101111", "1000010100110011", "1001000000110111", "1001011000111001", "1000011000110011", "0111110000101111",
        "0111001000101100", "0110111000101010", "0111001000101100", "0111110100101111", "1000011100110011", "1000101100110101",
        "0111100100101110", "0110111100101010", "0110011100100111", "0110010100100110", "0110100100101000", "0111001100101100",
        "0111101100101111", "0111110100110000", "0110100100101000", "0110001000100101", "0101101100100011", "0101101000100010",
        "0101111100100100", "0110011100100111", "0110110100101001", "0110111000101010", "0101100100100010", "0101001100100000",
        "0100111100011110", "0100111000011110", "0101001100011111", "0101100100100010", "0101110100100011", "0101110100100100",
        "0100011100011011", "0100001100011010", "0100000100011001", "0100000100011001", "0100010000011010", "0100100000011100",
        "0100101100011101", "0100101100011100", "0011001100010100", "0011001000010011", "0011000100010011", "0011000100010011",
        "0011001000010011", "0011010000010100", "0011010100010100", "0011010100010100");
    signal q_gr : unsigned(15 downto 0) := (others => '0');
    signal w426 : unsigned(4 downto 0);
    signal w427 : unsigned(7 downto 0);
    signal n_gr_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_xoxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_yo : unsigned(7 downto 0) := (others => '0');
    signal w428 : unsigned(0 downto 0);
    signal w429 : unsigned(9 downto 0);
    signal w430 : unsigned(1 downto 0);
    signal w431 : unsigned(0 downto 0);
    signal w432 : unsigned(7 downto 0);
    signal n_co : unsigned(7 downto 0) := (others => '0');
    signal w433 : unsigned(8 downto 0);
    signal w434 : unsigned(0 downto 0);
    signal w435 : unsigned(7 downto 0);
    signal n_gc : unsigned(7 downto 0) := (others => '0');
    signal w436 : unsigned(0 downto 0);
    signal w437 : unsigned(6 downto 0);
    signal w438 : unsigned(7 downto 0);
    signal w439 : unsigned(0 downto 0);
    signal w440 : unsigned(5 downto 0);
    signal w441 : unsigned(3 downto 0);
    signal w442 : unsigned(6 downto 0);
    signal w443 : unsigned(7 downto 0);
    signal n_yf : unsigned(7 downto 0) := (others => '0');
    signal w444 : unsigned(7 downto 0);
    signal w445 : unsigned(0 downto 0);
    signal w446 : unsigned(7 downto 0);
    signal w447 : unsigned(7 downto 0);
    signal n_yf_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_yf_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_yf_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_cf : unsigned(7 downto 0) := (others => '0');
    signal w448 : unsigned(0 downto 0);
    signal w449 : unsigned(7 downto 0);
    signal w450 : unsigned(7 downto 0);
    signal n_cf_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_cf_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_cf_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_cf_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_z_a : unsigned(8 downto 0) := (others => '0');
    signal w451 : unsigned(8 downto 0);
    signal n_z_ca : unsigned(8 downto 0) := (others => '0');
    signal w452 : unsigned(8 downto 0);
    signal n_z_s : unsigned(9 downto 0) := (others => '0');
    signal w453 : unsigned(8 downto 0);
    signal w454 : unsigned(9 downto 0);
    signal n_z_c : unsigned(7 downto 0) := (others => '0');
    signal w455 : unsigned(8 downto 0);
    signal w456 : unsigned(9 downto 0);
    signal w457 : unsigned(7 downto 0);
    signal n_z_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_3 : unsigned(11 downto 0) := (others => '0');
    signal w458 : unsigned(10 downto 0);
    signal w459 : unsigned(11 downto 0);
    signal n_z_0 : unsigned(8 downto 0) := (others => '0');
    signal w460 : unsigned(8 downto 0);
    signal n_xoxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_oy : unsigned(9 downto 0) := (others => '0');
    signal w461 : unsigned(12 downto 0);
    signal w462 : unsigned(12 downto 0);
    signal w463 : unsigned(9 downto 0);
    signal w464 : unsigned(12 downto 0);
    signal w465 : unsigned(9 downto 0);
    signal w466 : unsigned(0 downto 0);
    signal w467 : unsigned(0 downto 0);
    signal w468 : unsigned(0 downto 0);
    signal w469 : unsigned(6 downto 0);
    signal w470 : unsigned(9 downto 0);
    signal n_ou : unsigned(9 downto 0) := (others => '0');
    signal w471 : unsigned(0 downto 0);
    signal w472 : unsigned(7 downto 0);
    signal w473 : unsigned(0 downto 0);
    signal w474 : unsigned(0 downto 0);
    signal w475 : unsigned(6 downto 0);
    signal w476 : unsigned(0 downto 0);
    signal w477 : unsigned(0 downto 0);
    signal w478 : unsigned(9 downto 0);
    signal w479 : unsigned(9 downto 0);
    signal w480 : unsigned(9 downto 0);
    signal n_ov : unsigned(9 downto 0) := (others => '0');
    signal w481 : unsigned(7 downto 0);
    signal w482 : unsigned(0 downto 0);
    signal w483 : unsigned(0 downto 0);
    signal w484 : unsigned(6 downto 0);
    signal w485 : unsigned(0 downto 0);
    signal w486 : unsigned(0 downto 0);
    signal w487 : unsigned(9 downto 0);
    signal w488 : unsigned(9 downto 0);
    signal w489 : unsigned(9 downto 0);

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
    o_m_0 <= c_ow and c_ir(4) and c_ir(0);
    o_m_s <= c_ow and c_ir(3) and c_ir(2);
    o_ts_a <= c_ow and c_ir(4) and c_ir(1);
    o_ts_d <= c_ow and c_ir(5) and c_ir(0);
    o_ta_d <= c_ow and c_ir(4) and c_ir(2);
    o_bb <= c_ow and c_ir(5) and c_ir(1);
    o_rv <= c_ow and c_ir(6) and c_ir(0);
    o_tc_a <= c_ow and c_ir(4) and c_ir(3);
    o_tc_d <= c_ow and c_ir(5) and c_ir(2);
    o_kw <= c_ow and c_ir(6) and c_ir(1);
    o_tm_d <= c_ow and c_ir(7) and c_ir(0);
    o_kd <= c_ow and c_ir(5) and c_ir(3);
    o_kn <= c_ow and c_ir(6) and c_ir(2);
    o_fo <= c_ow and c_ir(7) and c_ir(1);
    o_tt_a <= c_ow and c_ir(8) and c_ir(0);
    o_tt_d <= c_ow and c_ir(5) and c_ir(4);
    o_kt <= c_ow and c_ir(6) and c_ir(3);
    o_rp <= c_ow and c_ir(7) and c_ir(2);
    o_gf <= c_ow and c_ir(8) and c_ir(1);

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
            if l_kw = '1' and (l_ka(0) = '0' or l_ka(8 downto 1) = 0) then r_k0(to_integer(s_lp & l_ka(8 downto 1))) <= l_kd(23 downto 0); end if;
            if l_kw = '1' then r_k1(to_integer(s_lp & l_ka(8 downto 1))) <= l_kd(23 downto 0); end if;
            q_l0 <= r_l0(to_integer(not s_lp & a_l0));
            q_l1 <= r_l1(to_integer(not s_lp & a_l1));
            q_k0 <= r_k0(to_integer(not s_lp & a_k0));
            q_k1 <= r_k1(to_integer(not s_lp & a_k1));
        end if;
    end process;

    p_kl : process(clk)
    begin
        if rising_edge(clk) then
            if s_fld = '1' then s_kl <= (others => '0'); elsif s_tick = '1' then s_kl <= s_kl + 1; end if;
        end if;
    end process;
    s_k0 <= s_kl(3 downto 2);
    s_k1 <= s_kl(3 downto 2) + 1;
    s_kf <= s_kl(1 downto 0);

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
    w70 <= n_m(19 downto 8);
    w71 <= "100000000000";
    w72 <= w70 xor w71;
    w73 <= w72(11 downto 11);
    w74 <= w72 xor (11 downto 0 => w73(0));
    w75 <= w74(10 downto 0);
    w76 <= n_ua(10 downto 3);
    w77 <= n_xo(0 downto 0);
    w78 <= s_k1 when w77(0) = '1' else s_k0;
    w79 <= n_m_d2(22 downto 20);
    w80 <= w78 & w79;
    w81 <= w78 & w79;
    w82 <= n_tb(4 downto 0);
    w83 <= n_ua_d2(2 downto 0);
    w84 <= f_row(w82, '1', w83, '0', 8);
    w85 <= n_xox(0 downto 0);
    w86 <= not w85;
    w87 <= (0 => p_av(9));
    w88 <= not w87;
    w89 <= w86 or w88;
    w90 <= n_ts when w89(0) = '1' else n_sq0;
    w91 <= (0 => p_av(9));
    w92 <= not w91;
    w93 <= w85 or w92;
    w94 <= n_ts when w93(0) = '1' else n_sq1;
    w95 <= n_ta(15 downto 3);
    w96 <= n_xoxx(0 downto 0);
    w97 <= not w96;
    w98 <= (0 => p_av(9));
    w99 <= not w98;
    w100 <= w97 or w99;
    w101 <= w95 when w100(0) = '1' else n_ln0;
    w102 <= (0 => p_av(9));
    w103 <= not w102;
    w104 <= w96 or w103;
    w105 <= w95 when w104(0) = '1' else n_ln1;
    w106 <= n_tb_d1(14 downto 5);
    w107 <= w106 & "000";
    w108 <= f_zx(w107, 15) + f_sx(n_tm3_0, 15);
    w109 <= w108(14 downto 3);
    w110 <= w109(9 downto 0);
    w111 <= f_zx(n_sq1, 17) - f_zx(n_sq0, 17);
    w112 <= f_sx(n_ln1, 14) - f_sx(n_ln0, 14);
    w113 <= p_bb(3 downto 0);
    w114 <= f_row(n_t3, '0', w113, '0', 14);
    w115 <= p_bb(6 downto 4);
    w116 <= f_row(n_t3, '0', w115, '0', 13);
    w117 <= f_row(n_sqd, '1', s_kf, '0', 19);
    w118 <= f_row(n_lnd, '1', s_kf, '0', 16);
    w119 <= n_bt_1 & "0000";
    w120 <= f_zx(n_bt_0, 17) + w119;
    w121 <= f_zx(w120(16 downto 6), 10);
    w122 <= n_sqm_0(18 downto 2);
    w123 <= f_zx(n_sq0_d2, 18) + f_sx(w122, 18);
    w124 <= w123(15 downto 0);
    w125 <= n_lnm_0(15 downto 2);
    w126 <= f_sx(n_ln0_d2, 15) + f_sx(w125, 15);
    w127 <= w126(11 downto 0);
    w128 <= n_m_d7(19 downto 8);
    w129 <= w128 xor w71;
    w130 <= "0";
    w131 <= w130 & n_bt;
    w132 <= w129(11 downto 11);
    w133 <= not w132;
    w134 <= w131 xor (10 downto 0 => w133(0));
    w135 <= (f_sx(w129, 13) & "1") + (f_sx(w134, 13) & w133);
    w136 <= w135(13 downto 1);
    w137 <= w136(11 downto 0);
    w138 <= n_ln(11 downto 1);
    w139 <= f_sx(n_w, 13) + f_sx(w138, 13);
    w140 <= n_wa(3 downto 0);
    w141 <= f_row(n_sqx_d1, '0', w140, '0', 20);
    w142 <= n_wa(7 downto 4);
    w143 <= f_row(n_sqx_d1, '0', w142, '0', 20);
    w144 <= n_wa(11 downto 8);
    w145 <= f_row(n_sqx_d1, '0', w144, '0', 20);
    w146 <= n_wa(12 downto 12);
    w147 <= f_row(n_sqx_d1, '0', w146, '1', 17);
    w148 <= n_q_1 & "0000";
    w149 <= f_zx(n_q_0, 24) + w148;
    w150 <= n_q_3 & "0000";
    w151 <= f_zx(n_q_2, 21) + w150;
    w152 <= n_q_s50 & "00000000";
    w153 <= f_zx(n_q_s49, 29) + w152;
    w154 <= w153(28 downto 11);
    w155 <= n_m_d10(22 downto 20);
    w156 <= n_q(14 downto 0);
    w157 <= n_m_d12(22 downto 20);
    w158 <= w157(0 downto 0);
    w159 <= p_rv and w158;
    w160 <= w156 xor (14 downto 0 => w159(0));
    w161 <= (f_zx(n_tc, 16) & "1") + (f_zx(w160, 16) & w159);
    w162 <= w161(16 downto 1);
    w163 <= w162(14 downto 0);
    w164 <= n_t(13 downto 0);
    w165 <= n_t(14 downto 14);
    w166 <= w164 xor (13 downto 0 => w165(0));
    w167 <= w166 & "000";
    w168 <= f_zx(w166, 18) + f_zx(w167, 18);
    w169 <= w168 when s_sdv(0) = '1' else f_zx(w166, 18);
    w170 <= n_x9 & "00";
    w171 <= w170 + f_zx(n_x9, 20);
    w172 <= s_sdv or s_mdv;
    w173 <= n_x9 & "0000";
    w174 <= f_zx(w173, 23) - f_zx(n_x9, 23);
    w175 <= f_zx(w171, 23) when w172(0) = '1' else w174;
    w176 <= n_x45(22 downto 7);
    w177 <= w176(13 downto 0);
    w178 <= n_x45(22 downto 3);
    w179 <= w178(13 downto 0);
    w180 <= n_x45(22 downto 4);
    w181 <= w180(13 downto 0);
    w182 <= w179 when s_mdv(0) = '1' else w181;
    w183 <= w177 when s_sdv(0) = '1' else w182;
    w184 <= n_xr(13 downto 9);
    w185 <= f_zx(n_xr, 15) - f_zx(w184, 15);
    w186 <= w185(13 downto 0);
    w187 <= n_m_d7(22 downto 20);
    w188 <= n_mg(22 downto 20);
    w189 <= "1" when w187 = w188 else "0";
    w190 <= n_r_d15(13 downto 3);
    w191 <= w190(10 downto 1);
    w192 <= w190(0 downto 0);
    w193 <= f_zx(w191, 11) + f_zx(w192, 11);
    w194 <= w193(9 downto 0);
    w195 <= w190(10 downto 1);
    w196 <= n_r_d15(2 downto 0);
    w197 <= w190(0 downto 0);
    w198 <= w196 xor (2 downto 0 => w197(0));
    w199 <= "1";
    w200 <= w198 & w199;
    w201 <= n_r_d15(13 downto 1);
    w202 <= n_r_d15 when s_sdv(0) = '1' else f_zx(w201, 14);
    w203 <= "1100";
    w204 <= "1010";
    w205 <= w203 when s_sdv(0) = '1' else w204;
    w206 <= f_zx(w202, 15) + f_zx(w205, 15);
    w207 <= w206(12 downto 0);
    w208 <= f_zx(n_r_d14, 15) - f_zx(n_r_d15, 15);
    w209 <= n_ln(11 downto 3);
    w210 <= (0 => p_av(37));
    w211 <= not w210;
    w212 <= n_en or w211;
    w213 <= w209 when w212(0) = '1' else n_la;
    w214 <= n_sqx(15 downto 4);
    w215 <= (0 => p_av(37));
    w216 <= not w215;
    w217 <= n_en or w216;
    w218 <= w214 when w217(0) = '1' else n_sl;
    w219 <= n_lc_t(12 downto 4);
    w220 <= w219(8 downto 1);
    w221 <= w219(0 downto 0);
    w222 <= f_zx(w220, 9) + f_zx(w221, 9);
    w223 <= w222(7 downto 0);
    w224 <= w219(8 downto 1);
    w225 <= n_lc_t(3 downto 0);
    w226 <= w219(0 downto 0);
    w227 <= w225 xor (3 downto 0 => w226(0));
    w228 <= "1";
    w229 <= w227 & w228;
    w230 <= "0";
    w231 <= n_st(14 downto 14);
    w232 <= n_st xor (14 downto 0 => w231(0));
    w233 <= w232(13 downto 0);
    w234 <= w233(13 downto 3);
    w235 <= w234(10 downto 3);
    w236 <= "0" when w235 = 0 else "1";
    w237 <= (others => '0') when w230(0) = '1' else (others => '1') when w236(0) = '1' else f_zx(w234, 3);
    w238 <= p_kw(3 downto 0);
    w239 <= f_row(n_sl, '0', w238, '0', 16);
    w240 <= p_kw(6 downto 4);
    w241 <= f_row(n_sl, '0', w240, '0', 15);
    w242 <= n_la(8 downto 3);
    w243 <= ("0" & n_la(7 downto 0)) + ("0" & f_sx(w242, 8));
    w244 <= (0 downto 0 => n_la(8)) & w243;
    a_l0 <= n_lye;
    a_l1 <= n_lyo;
    with n_sm select w245 <= "000" when "000", "000" when "001", "001" when "010", "011" when "011", "100" when "100", "100" when "101", "100" when "110", "100" when "111", (others => '0') when others;
    w246 <= n_wm_1 & "0000";
    w247 <= f_zx(n_wm_0, 19) + w246;
    w248 <= f_zx(w247(18 downto 6), 12);
    w249 <= n_mg_d3(19 downto 9);
    w250 <= "10000000000";
    w251 <= w249 xor w250;
    w252 <= n_l9 & "0";
    w253 <= f_sx(w251, 12) - f_sx(w252, 12);
    w254 <= f_zx(n_lyq1, 9) - f_zx(n_lyq0, 9);
    a_k0 <= n_lce;
    w255 <= n_xoxxx(0 downto 0);
    a_k1 <= n_lco;
    w256 <= n_xoxxxx(0 downto 0);
    w257 <= n_wm(9 downto 0);
    w258 <= "101101";
    w259 <= w257 + f_zx(w258, 10);
    w260 <= "0";
    w261 <= n_h(11 downto 11);
    w262 <= n_h xor (11 downto 0 => w261(0));
    w263 <= w262(10 downto 0);
    w264 <= w263(10 downto 10);
    w265 <= "0" when w264 = 0 else "1";
    w266 <= (others => '0') when w260(0) = '1' else (others => '1') when w265(0) = '1' else f_zx(w263, 10);
    w267 <= w266(9 downto 3);
    w268 <= n_lyf_d3(1 downto 0);
    w269 <= f_row(n_ly_d, '1', w268, '0', 11);
    w270 <= n_lyf_d3(3 downto 2);
    w271 <= f_row(n_ly_d, '1', w270, '0', 11);
    w272 <= f_sx(n_lc1, 9) - f_sx(n_lc0, 9);
    w273 <= f_zx(n_lk1, 9) - f_zx(n_lk0, 9);
    w274 <= "0";
    w275 <= n_wr(9 downto 8);
    w276 <= "0" when w275 = 0 else "1";
    w277 <= (others => '0') when w274(0) = '1' else (others => '1') when w276(0) = '1' else f_zx(n_wr, 8);
    w278 <= w277(7 downto 1);
    w279 <= f_sqr(n_hq, 0, 3, 12);
    w280 <= f_sqr(n_hq, 4, 6, 6);
    w281 <= n_mg_d5(18 downto 9);
    w282 <= n_mg_d5(19 downto 19);
    w283 <= w281 xor (9 downto 0 => w282(0));
    w284 <= p_kn(3 downto 0);
    w285 <= f_row(w283, '0', w284, '0', 14);
    w286 <= p_kn(7 downto 4);
    w287 <= f_row(w283, '0', w286, '0', 14);
    w288 <= n_ly_m_1 & "00";
    w289 <= f_sx(n_ly_m_0, 13) + w288;
    w290 <= w289(12 downto 4);
    w291 <= n_lcf_d3(2 downto 0);
    w292 <= f_row(n_lc_d, '1', w291, '0', 12);
    w293 <= n_lcf_d3(4 downto 3);
    w294 <= f_row(n_lc_d, '1', w293, '0', 11);
    w295 <= n_lcf_d3(2 downto 0);
    w296 <= f_row(n_lk_d, '1', w295, '0', 12);
    w297 <= n_lcf_d3(4 downto 3);
    w298 <= f_row(n_lk_d, '1', w297, '0', 11);
    w299 <= "101101100";
    w300 <= n_w2 & "0";
    w301 <= f_zx(n_w2, 9) + f_zx(w300, 9);
    w302 <= w301(8 downto 1);
    w303 <= w299 - f_zx(w302, 9);
    w304 <= n_h2_1 & "00000000";
    w305 <= f_zx(n_h2_0, 14) + w304;
    w306 <= n_e_1 & "0000";
    w307 <= f_zx(n_e_0, 18) + w306;
    w308 <= w307(17 downto 8);
    w309 <= f_zx(n_lyq0_d3, 10) + f_sx(n_ly_m, 10);
    w310 <= w309(7 downto 0);
    w311 <= n_lc_m_1 & "000";
    w312 <= f_sx(n_lc_m_0, 14) + w311;
    w313 <= w312(13 downto 5);
    w314 <= n_lk_m_1 & "000";
    w315 <= f_sx(n_lk_m_0, 14) + w314;
    w316 <= w315(13 downto 5);
    w317 <= n_ho & "0";
    w318 <= f_sx(n_h_d3, 13) + f_zx(w317, 13);
    w319 <= n_h2(13 downto 6);
    w320 <= p_kd(3 downto 0);
    w321 <= f_row(w319, '0', w320, '0', 12);
    w322 <= p_kd(5 downto 4);
    w323 <= f_row(w319, '0', w322, '0', 10);
    w324 <= f_zx(n_e, 12) - f_sx(p_fo, 12);
    w325 <= f_sx(n_lc0_d3, 10) + f_sx(n_lc_m, 10);
    w326 <= w325(7 downto 0);
    w327 <= f_zx(n_lk0_d3, 10) + f_sx(n_lk_m, 10);
    w328 <= w327(7 downto 0);
    w329 <= n_h1(12 downto 1);
    w330 <= n_wr_d3(3 downto 0);
    w331 <= f_row(w329, '1', w330, '0', 16);
    w332 <= n_wr_d3(7 downto 4);
    w333 <= f_row(w329, '1', w332, '0', 16);
    w334 <= n_wr_d3(9 downto 8);
    w335 <= f_row(w329, '1', w334, '0', 13);
    w336 <= n_mg_d7(22 downto 20);
    w337 <= s_k0 & w336;
    w338 <= n_dk_1 & "0000";
    w339 <= f_zx(n_dk_0, 14) + w338;
    w340 <= f_zx(w339(13 downto 8), 5);
    w341 <= n_es(11 downto 11);
    w342 <= n_es(10 downto 6);
    w343 <= "0" when w342 = 0 else "1";
    w344 <= (others => '0') when w341(0) = '1' else (others => '1') when w343(0) = '1' else f_sx(n_es, 6);
    w345 <= n_xoxxxxx(0 downto 0);
    w346 <= w336 & w345;
    w347 <= f_zx(n_lk, 9) - f_zx(n_ly_d1, 9);
    w348 <= n_p_1 & "0000";
    w349 <= f_sx(n_p_0, 20) + w348;
    w350 <= n_tm(7 downto 0);
    w351 <= f_zx(w350, 9) - f_zx(n_dk, 9);
    w352 <= w351(7 downto 0);
    with n_ec select w353 <= "000000" when "000000", "000001" when "000001", "000011" when "000010", "000110" when "000011", "001010" when "000100", "001110" when "000101", "010010" when "000110", "010110" when "000111", "011000" when "001000", "011001" when "001001", "011001" when "001010", "011001" when "001011", "011001" when "001100", "011010" when "001101", "011010" when "001110", "011010" when "001111", "011010" when "010000", "011011" when "010001", "011011" when "010010", "011011" when "010011", "011011" when "010100", "011100" when "010101", "011100" when "010110", "011100" when "010111", "011101" when "011000", "011101" when "011001", "011101" when "011010", "011101" when "011011", "011110" when "011100", "011110" when "011101", "011110" when "011110", "011110" when "011111", "011111" when "100000", "011111" when "100001", "011111" when "100010", "011111" when "100011", "011111" when "100100", "011111" when "100101", "100000" when "100110", "100000" when "100111", "100000" when "101000", "100000" when "101001", "100000" when "101010", "100000" when "101011", "100000" when "101100", "100000" when "101101", "100000" when "101110", "100000" when "101111", "100000" when "110000", "100000" when "110001", "100000" when "110010", "100000" when "110011", "100000" when "110100", "100000" when "110101", "100000" when "110110", "100000" when "110111", "100000" when "111000", "100000" when "111001", "100000" when "111010", "100000" when "111011", "100000" when "111100", "100000" when "111101", "100000" when "111110", "100000" when "111111", (others => '0') when others;
    w354 <= f_row(n_ye, '1', n_sk_d6, '0', 12);
    w355 <= n_p_2_d1 & "00000000";
    w356 <= f_sx(n_p_s110, 22) + f_sx(w355, 22);
    w357 <= f_sx(w356(21 downto 7), 14);
    w358 <= n_shx(3 downto 0);
    w359 <= f_row(n_bd, '0', w358, '0', 11);
    w360 <= n_shx(5 downto 4);
    w361 <= f_row(n_bd, '0', w360, '0', 9);
    w362 <= n_ym_0(11 downto 2);
    w363 <= f_zx(n_ly_d3, 11) + f_sx(w362, 11);
    w364 <= w363(7 downto 0);
    w365 <= "1101110";
    w366 <= n_p + f_zx(w365, 14);
    w367 <= w366(13 downto 13);
    w368 <= w366(12 downto 8);
    w369 <= "0" when w368 = 0 else "1";
    w370 <= (others => '0') when w367(0) = '1' else (others => '1') when w369(0) = '1' else f_sx(w366, 8);
    w371 <= n_gn_1 & "0000";
    w372 <= f_zx(n_gn_0, 13) + w371;
    w373 <= w372(12 downto 5);
    w374 <= n_gn(3 downto 0);
    w375 <= f_row(n_ys, '0', w374, '0', 12);
    w376 <= n_gn(7 downto 4);
    w377 <= f_row(n_ys, '0', w376, '0', 12);
    w378 <= n_gn(3 downto 0);
    w379 <= f_row(n_lc_d3, '1', w378, '0', 12);
    w380 <= n_gn(7 downto 4);
    w381 <= f_row(n_lc_d3, '1', w380, '0', 12);
    w382 <= n_yg_1 & "0000";
    w383 <= f_zx(n_yg_0, 16) + w382;
    w384 <= f_zx(w383(15 downto 7), 8);
    w385 <= n_cg_1 & "0000";
    w386 <= f_sx(n_cg_0, 16) + w385;
    w387 <= f_sx(w386(15 downto 7), 8);
    w388 <= n_tt_d4(15 downto 8);
    w389 <= "10000000";
    w390 <= w388 when p_kt(0) = '1' else w389;
    w391 <= n_tt_d4(7 downto 0);
    w392 <= "0";
    w393 <= w391 when p_kt(0) = '1' else f_zx(w392, 8);
    w394 <= n_tm_d5(15 downto 8);
    w395 <= w394(3 downto 0);
    w396 <= f_row(n_hr, '0', w395, '0', 12);
    w397 <= w394(7 downto 4);
    w398 <= f_row(n_hr, '0', w397, '0', 12);
    w399 <= n_cg & "0";
    w400 <= ("0" & n_cg(7 downto 0)) + ("0" & w399(7 downto 0));
    w401 <= (0 downto 0 => n_cg(7)) & w400;
    w402 <= w401(9 downto 3);
    w403 <= f_sx(w402, 8) when p_kt(0) = '1' else n_cg;
    w404 <= n_gt(3 downto 0);
    w405 <= f_row(n_yg, '0', w404, '0', 12);
    w406 <= n_gt(7 downto 4);
    w407 <= f_row(n_yg, '0', w406, '1', 12);
    w408 <= n_gy(3 downto 0);
    w409 <= f_row(n_yg, '0', w408, '0', 12);
    w410 <= n_gy(7 downto 4);
    w411 <= f_row(n_yg, '0', w410, '0', 12);
    w412 <= n_es_d6(11 downto 11);
    w413 <= n_es_d6(11 downto 5);
    w414 <= "1111111";
    w415 <= "1" when w413 = w414 else "0";
    w416 <= w415 and p_gf;
    w417 <= n_hl_1 & "0000";
    w418 <= f_zx(n_hl_0, 16) + w417;
    w419 <= w418(15 downto 8);
    w420 <= n_ct_1 & "0000";
    w421 <= f_zx(n_ct_0, 16) + w420;
    w422 <= w421(15 downto 8);
    w423 <= n_yt_1 & "0000";
    w424 <= f_zx(n_yt_0, 16) + w423;
    w425 <= w424(15 downto 7);
    w426 <= n_es_d6(4 downto 0);
    w427 <= w426 & p_rp;
    w428 <= "0";
    w429 <= f_zx(n_yt, 10) + f_zx(n_hl, 10);
    w430 <= w429(9 downto 8);
    w431 <= "0" when w430 = 0 else "1";
    w432 <= (others => '0') when w428(0) = '1' else (others => '1') when w431(0) = '1' else f_zx(w429, 8);
    w433 <= f_sx(n_ck_d1, 9) + f_sx(n_ct, 9);
    w434 <= "0" when w433(8 downto 7) = 0 or w433(8 downto 7) = 3 else "1";
    w435 <= f_sx(w433, 8) when w434 = "0" else w433(8) & (6 downto 0 => not w433(8));
    w436 <= "0";
    w437 <= n_gr(6 downto 0);
    w438 <= f_zx(w436, 8) - f_zx(w437, 8);
    w439 <= n_xoxxxxxx(0 downto 0);
    w440 <= w437(6 downto 1);
    w441 <= w437(6 downto 3);
    w442 <= f_zx(w440, 7) + f_zx(w441, 7);
    w443 <= w438 when w439(0) = '1' else f_zx(w442, 8);
    w444 <= n_gr_d1(15 downto 8);
    w445 <= "0";
    w446 <= w444 when n_gd_d2(0) = '1' else f_zx(w445, 8);
    w447 <= w446 when n_ng_d2(0) = '1' else n_yo;
    w448 <= "0";
    w449 <= n_gc when n_gd_d2(0) = '1' else f_zx(w448, 8);
    w450 <= w449 when n_ng_d2(0) = '1' else n_co;
    w451 <= f_zx(n_yf_d1, 9) + f_zx(n_yf_d3, 9);
    w452 <= f_sx(n_cf, 9) + f_sx(n_cf_d4, 9);
    w453 <= n_yf_d3 & "0";
    w454 <= f_zx(n_z_a, 10) + f_zx(w453, 10);
    w455 <= n_cf_d3 & "0";
    w456 <= f_sx(n_z_ca, 10) + f_sx(w455, 10);
    w457 <= w456(9 downto 2);
    w458 <= n_z_s & "0";
    w459 <= f_zx(w458, 12) + f_zx(n_z_s, 12);
    w460 <= n_z_s(9 downto 1);
    w461 <= n_z_3 & "0";
    w462 <= w461 + f_zx(n_z_0, 13);
    w463 <= "1000000000";
    w464 <= w462 + f_zx(w463, 13);
    w465 <= w464(12 downto 3);
    w466 <= (0 => p_av(59));
    w467 <= not s_l0;
    w468 <= w466 and w467;
    w469 <= "1000000";
    w470 <= w465 when w468(0) = '1' else f_zx(w469, 10);
    w471 <= n_xoxxxxxxx(0 downto 0);
    w472 <= n_z_c_d2 when w471(0) = '1' else n_z_c_d1;
    w473 <= w472(7 downto 7);
    w474 <= not w473;
    w475 <= w472(6 downto 0);
    w476 <= "0";
    w477 <= "0";
    w478 <= w474 & w475 & w476 & w477;
    w479 <= "1000000000";
    w480 <= w478 when w468(0) = '1' else w479;
    w481 <= n_z_c_d1 when w471(0) = '1' else n_z_c;
    w482 <= w481(7 downto 7);
    w483 <= not w482;
    w484 <= w481(6 downto 0);
    w485 <= "0";
    w486 <= "0";
    w487 <= w483 & w484 & w485 & w486;
    w488 <= "1000000000";
    w489 <= w487 when w468(0) = '1' else w488;

    p_pipe : process(clk)
    begin
        if rising_edge(clk) then
            if o_sh = '1' then p_sh <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_sy = '1' then p_sy <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_cam = '1' then p_cam <= f_put(c_a, 5, 0); end if;
            if o_bb = '1' then p_bb <= f_put(c_a, 7, 0); end if;
            if o_rv = '1' then p_rv <= f_put(c_a, 1, 0); end if;
            if o_kw = '1' then p_kw <= f_put(c_a, 7, 0); end if;
            if o_kd = '1' then p_kd <= f_put(c_a, 6, 0); end if;
            if o_kn = '1' then p_kn <= f_put(c_a, 8, 0); end if;
            if o_fo = '1' then p_fo <= f_put(c_a, 7, 0); end if;
            if o_kt = '1' then p_kt <= f_put(c_a, 1, 0); end if;
            if o_rp = '1' then p_rp <= f_put(c_a, 3, 0); end if;
            if o_gf = '1' then p_gf <= f_put(c_a, 1, 0); end if;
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
            n_x_ty <= w61;
            n_x_tc <= w65;
            if o_m_0 = '1' then r_m0 <= f_put(c_a, 23, 0); end if;
            if o_m_s = '1' then r_m <= f_put(c_a, 23, 0); end if;
            if p_ax(5) = '1' then n_m <= n_m + r_m; else n_m <= r_m0; end if;
            n_m_d1 <= n_m;
            n_m_d2 <= n_m_d1;
            n_m_d3 <= n_m_d2;
            n_m_d4 <= n_m_d3;
            n_m_d5 <= n_m_d4;
            n_m_d6 <= n_m_d5;
            n_m_d7 <= n_m_d6;
            n_m_d8 <= n_m_d7;
            n_m_d9 <= n_m_d8;
            n_m_d10 <= n_m_d9;
            n_m_d11 <= n_m_d10;
            n_m_d12 <= n_m_d11;
            n_x_wy <= w67;
            n_x_wc <= w69;
            n_ua <= w75;
            n_ua_d1 <= n_ua;
            n_ua_d2 <= n_ua_d1;
            if p_ax(7) = '1' then
                n_xo <= n_xo + 1;
            else
                n_xo <= to_unsigned(2, 2);
            end if;
            q_tb <= unsigned(C_tb(to_integer(w76)));
            n_tb <= q_tb;
            n_tb_d1 <= n_tb;
            if o_ts_a = '1' then a_ts <= f_put(c_a, 5, 0); elsif o_tm_d = '1' then a_ts <= a_ts + 1; end if;
            if o_ts_d = '1' then r_ts(to_integer(a_ts)) <= std_logic_vector(c_a(15 downto 0)); end if;
            q_ts <= unsigned(r_ts(to_integer(w80)));
            n_ts <= q_ts;
            if p_ax(9) = '1' then
                n_xox <= n_xox + 1;
            else
                n_xox <= to_unsigned(2, 2);
            end if;
            if o_ta_d = '1' then r_ta(to_integer(a_ts)) <= std_logic_vector(c_a(15 downto 0)); end if;
            q_ta <= unsigned(r_ta(to_integer(w81)));
            n_ta <= q_ta;
            if p_ax(9) = '1' then
                n_xoxx <= n_xoxx + 1;
            else
                n_xoxx <= to_unsigned(2, 2);
            end if;
            n_tm3_0 <= w84;
            n_sq0 <= w90;
            n_sq0_d1 <= n_sq0;
            n_sq0_d2 <= n_sq0_d1;
            n_sq1 <= w94;
            n_ln0 <= w101;
            n_ln0_d1 <= n_ln0;
            n_ln0_d2 <= n_ln0_d1;
            n_ln1 <= w105;
            n_t3 <= w110;
            n_sqd <= w111;
            n_lnd <= w112;
            n_bt_0 <= w114;
            n_bt_1 <= w116;
            n_sqm_0 <= w117;
            n_lnm_0 <= w118;
            n_bt <= w121;
            n_sqx <= w124;
            n_sqx_d1 <= n_sqx;
            n_ln <= w127;
            n_w <= w137;
            n_wa <= w139;
            n_q_0 <= w141;
            n_q_1 <= w143;
            n_q_2 <= w145;
            n_q_3 <= w147;
            n_q_s49 <= w149;
            n_q_s50 <= w151;
            n_q <= w154;
            if o_tc_a = '1' then a_tc <= f_put(c_a, 3, 0); end if;
            if o_tc_d = '1' then r_tc(to_integer(a_tc)) <= std_logic_vector(c_a(13 downto 0)); end if;
            q_tc <= unsigned(r_tc(to_integer(w155)));
            n_tc <= q_tc;
            n_t <= w163;
            n_x9 <= w169;
            n_x45 <= w175;
            n_xr <= w183;
            n_r <= w186;
            n_r_d1 <= n_r;
            n_r_d2 <= n_r_d1;
            n_r_d3 <= n_r_d2;
            n_r_d4 <= n_r_d3;
            n_r_d5 <= n_r_d4;
            n_r_d6 <= n_r_d5;
            n_r_d7 <= n_r_d6;
            n_r_d8 <= n_r_d7;
            n_r_d9 <= n_r_d8;
            n_r_d10 <= n_r_d9;
            n_r_d11 <= n_r_d10;
            n_r_d12 <= n_r_d11;
            n_r_d13 <= n_r_d12;
            n_r_d14 <= n_r_d13;
            n_r_d15 <= n_r_d14;
            if p_ax(36) = '1' then n_mg <= n_mg + r_m; else n_mg <= r_m0; end if;
            n_mg_d1 <= n_mg;
            n_mg_d2 <= n_mg_d1;
            n_mg_d3 <= n_mg_d2;
            n_mg_d4 <= n_mg_d3;
            n_mg_d5 <= n_mg_d4;
            n_mg_d6 <= n_mg_d5;
            n_mg_d7 <= n_mg_d6;
            n_en <= w189;
            n_lye <= w194;
            n_lyo <= w195;
            n_lyf <= w200;
            n_lyf_d1 <= n_lyf;
            n_lyf_d2 <= n_lyf_d1;
            n_lyf_d3 <= n_lyf_d2;
            n_lc_t <= w207;
            n_st <= w208;
            n_la <= w213;
            n_sl <= w218;
            n_lce <= w223;
            n_lco <= w224;
            n_lcf <= w229;
            n_lcf_d1 <= n_lcf;
            n_lcf_d2 <= n_lcf_d1;
            n_lcf_d3 <= n_lcf_d2;
            n_sm <= w237;
            n_wm_0 <= w239;
            n_wm_1 <= w241;
            n_l9 <= w244;
            n_lyq0 <= unsigned(q_l0);
            n_lyq0_d1 <= n_lyq0;
            n_lyq0_d2 <= n_lyq0_d1;
            n_lyq0_d3 <= n_lyq0_d2;
            n_lyq1 <= unsigned(q_l1);
            if p_ax(40) = '1' then
                n_xoxxx <= n_xoxxx + 1;
            else
                n_xoxxx <= to_unsigned(2, 2);
            end if;
            if p_ax(40) = '1' then
                n_xoxxxx <= n_xoxxxx + 1;
            else
                n_xoxxxx <= to_unsigned(2, 2);
            end if;
            n_sk <= w245;
            n_sk_d1 <= n_sk;
            n_sk_d2 <= n_sk_d1;
            n_sk_d3 <= n_sk_d2;
            n_sk_d4 <= n_sk_d3;
            n_sk_d5 <= n_sk_d4;
            n_sk_d6 <= n_sk_d5;
            n_wm <= w248;
            n_h <= w253;
            n_h_d1 <= n_h;
            n_h_d2 <= n_h_d1;
            n_h_d3 <= n_h_d2;
            n_ly_d <= w254;
            if w255(0) = '1' then n_lc0 <= unsigned(q_k0(7 downto 0)); elsif w255(0) = '0' then n_lc0 <= unsigned(q_k0(15 downto 8)); end if;
            n_lc0_d1 <= n_lc0;
            n_lc0_d2 <= n_lc0_d1;
            n_lc0_d3 <= n_lc0_d2;
            if w256(0) = '1' then n_lc1 <= unsigned(q_k1(7 downto 0)); elsif w256(0) = '0' then n_lc1 <= unsigned(q_k1(15 downto 8)); end if;
            n_lk0 <= unsigned(q_k0(23 downto 16));
            n_lk0_d1 <= n_lk0;
            n_lk0_d2 <= n_lk0_d1;
            n_lk0_d3 <= n_lk0_d2;
            n_lk1 <= unsigned(q_k1(23 downto 16));
            n_wr <= w259;
            n_wr_d1 <= n_wr;
            n_wr_d2 <= n_wr_d1;
            n_wr_d3 <= n_wr_d2;
            n_hq <= w267;
            n_ly_m_0 <= w269;
            n_ly_m_1 <= w271;
            n_lc_d <= w272;
            n_lk_d <= w273;
            n_w2 <= w278;
            n_h2_0 <= w279;
            n_h2_1 <= w280;
            n_e_0 <= w285;
            n_e_1 <= w287;
            n_ly_m <= w290;
            n_lc_m_0 <= w292;
            n_lc_m_1 <= w294;
            n_lk_m_0 <= w296;
            n_lk_m_1 <= w298;
            n_ho <= w303;
            n_h2 <= w305;
            n_e <= w308;
            if p_ax(43) = '1' then
                n_xoxxxxx <= n_xoxxxxx + 1;
            else
                n_xoxxxxx <= to_unsigned(2, 2);
            end if;
            n_ly <= w310;
            n_ly_d1 <= n_ly;
            n_ly_d2 <= n_ly_d1;
            n_ly_d3 <= n_ly_d2;
            n_lc_m <= w313;
            n_lk_m <= w316;
            n_h1 <= w318;
            n_dk_0 <= w321;
            n_dk_1 <= w323;
            n_es <= w324;
            n_es_d1 <= n_es;
            n_es_d2 <= n_es_d1;
            n_es_d3 <= n_es_d2;
            n_es_d4 <= n_es_d3;
            n_es_d5 <= n_es_d4;
            n_es_d6 <= n_es_d5;
            n_lc <= w326;
            n_lc_d1 <= n_lc;
            n_lc_d2 <= n_lc_d1;
            n_lc_d3 <= n_lc_d2;
            n_lk <= w328;
            n_p_0 <= w331;
            n_p_1 <= w333;
            n_p_2 <= w335;
            n_p_2_d1 <= n_p_2;
            if o_tm_d = '1' then r_tm(to_integer(a_ts)) <= std_logic_vector(c_a(15 downto 0)); end if;
            q_tm <= unsigned(r_tm(to_integer(w337)));
            n_tm <= q_tm;
            n_tm_d1 <= n_tm;
            n_tm_d2 <= n_tm_d1;
            n_tm_d3 <= n_tm_d2;
            n_tm_d4 <= n_tm_d3;
            n_tm_d5 <= n_tm_d4;
            n_dk <= w340;
            n_ec <= w344;
            if o_tt_a = '1' then a_tt <= f_put(c_a, 4, 0); end if;
            if o_tt_d = '1' then r_tt(to_integer(a_tt)) <= std_logic_vector(c_a(15 downto 0)); end if;
            q_tt <= unsigned(r_tt(to_integer(w346)));
            n_tt <= q_tt;
            n_tt_d1 <= n_tt;
            n_tt_d2 <= n_tt_d1;
            n_tt_d3 <= n_tt_d2;
            n_tt_d4 <= n_tt_d3;
            n_ye <= w347;
            n_p_s110 <= w349;
            n_bd <= w352;
            n_shx <= w353;
            n_ym_0 <= w354;
            n_p <= w357;
            n_gn_0 <= w359;
            n_gn_1 <= w361;
            n_ys <= w364;
            n_pa <= w370;
            n_gn <= w373;
            n_yg_0 <= w375;
            n_yg_1 <= w377;
            n_cg_0 <= w379;
            n_cg_1 <= w381;
            q_hr <= unsigned(C_hr(to_integer(n_pa)));
            n_hr <= q_hr;
            n_yg <= w384;
            n_cg <= w387;
            n_gy <= w390;
            n_gt <= w393;
            n_hl_0 <= w396;
            n_hl_1 <= w398;
            n_ck <= w403;
            n_ck_d1 <= n_ck;
            n_ct_0 <= w405;
            n_ct_1 <= w407;
            n_yt_0 <= w409;
            n_yt_1 <= w411;
            n_ng <= w412;
            n_ng_d1 <= n_ng;
            n_ng_d2 <= n_ng_d1;
            n_gd <= w416;
            n_gd_d1 <= n_gd;
            n_gd_d2 <= n_gd_d1;
            n_hl <= w419;
            n_ct <= w422;
            n_yt <= w425;
            q_gr <= unsigned(C_gr(to_integer(w427)));
            n_gr <= q_gr;
            n_gr_d1 <= n_gr;
            if p_ax(52) = '1' then
                n_xoxxxxxx <= n_xoxxxxxx + 1;
            else
                n_xoxxxxxx <= to_unsigned(2, 2);
            end if;
            n_yo <= w432;
            n_co <= w435;
            n_gc <= w443;
            n_yf <= w447;
            n_yf_d1 <= n_yf;
            n_yf_d2 <= n_yf_d1;
            n_yf_d3 <= n_yf_d2;
            n_cf <= w450;
            n_cf_d1 <= n_cf;
            n_cf_d2 <= n_cf_d1;
            n_cf_d3 <= n_cf_d2;
            n_cf_d4 <= n_cf_d3;
            n_z_a <= w451;
            n_z_ca <= w452;
            n_z_s <= w454;
            n_z_c <= w457;
            n_z_c_d1 <= n_z_c;
            n_z_c_d2 <= n_z_c_d1;
            n_z_3 <= w459;
            n_z_0 <= w460;
            if p_ax(59) = '1' then
                n_xoxxxxxxx <= n_xoxxxxxxx + 1;
            else
                n_xoxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_oy <= w470;
            n_ou <= w480;
            n_ov <= w489;
        end if;
    end process;

    data_out.y       <= std_logic_vector(n_oy);
    data_out.u       <= std_logic_vector(n_ou);
    data_out.v       <= std_logic_vector(n_ov);
    data_out.avid    <= p_av(C_T);
    data_out.field_n <= s_syo(2);
    data_out.vsync_n <= s_syo(1);
    data_out.hsync_n <= s_syo(0);

end architecture funhouse;
