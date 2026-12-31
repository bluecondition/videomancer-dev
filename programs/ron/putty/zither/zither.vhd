-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Zither
-- Author:              czartroniks
--
-- The picture strung on upright strings. A hand goes across and plucks one after the other: they swing out to both sides, cross each other and come to rest again.
-- Whatever moves in the picture plucks the strings it is on. Every line keeps its full sharpness: a string only carries its strip of it sideways.
--
-- Engine:
--   picture  the line before the one that is drawn, in block RAM, read at any place (every pixel's brightness; colour by groups of four)
--   strings  the processor keeps every string's phase and how loud it still is. While a line is shown, a second small pipeline works out one string after the other for the
--            next line: three ways of swinging at once, by turns through one sine and one product. A painter writes the string's number over the pixels between its two
--            edges, eight pixels a clock, into a line bank (255: no string there); the strings beside the hand come last, so the loudest lie on top
--   pixels   the number of the string on top picks two words: its middle, its place in the picture, how loud it is
--   gaps     the number of the string that belongs there picks the blurred picture it leaves (Blur)
--
-- Latency: 40 clocks in every mode. processing_delay_clks = 40.
--
-- Controls:
--   registers_in(0)     K1  Strings       18 thick ones to 96 thin ones
--   registers_in(1)     K2  Tension       how fast they swing, and how often the hand comes by
--   registers_in(2)     K3  Ring          how long a string goes on after it was plucked
--   registers_in(3)     K4  Glow          a plucked string lights up: off, then the light's hue
--   registers_in(4)     K5  Thickness     wires with dark between them, or a closed curtain
--   registers_in(5)     K6  Camera        strength of the camera over the printed test sheet
--   registers_in(6)(0)  S7  Plucked By    Hand / Movement: a hand that goes across, or only what moves in the picture
--   registers_in(6)(1)  S8  Fan           Off / On: the strings run together towards the bottom, as on a harp
--   registers_in(6)(2)  S9  Octave        Off / Up: they swing twice as fast, with a still point in the middle
--   registers_in(6)(3)  S10 Blur          Off / On: a swinging string leaves a blurred picture where it was
--   registers_in(6)(4)  S11 Source        Video / Osc: the test sheet alone
--   registers_in(7)     P12 Pluck         how far the strings swing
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

architecture zither of program_top is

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
    --| w2t = [3840, 3840, 2560, 1440, 1440, 1440, 1440]
    --| ph = [0] * 96
    --| ep = [0] * 96
    --| pu = [0] * 32
    --| g5 = g5 + ((k5 - g5) >> 3)
    --| g12 = g12 + ((p12 - g12) >> 3)
    --| if abs(k1 - h1) >= 160:
    --|     h1 = k1
    --| # how many strings, how far apart they hang (1/256 pixels), how thick they are (1/4 pixels to either side)
    --| n = h1 * 0.0024109 + 18
    --| nn = n
    --| nit = n
    --| n8 = n << 8
    --| w2 = w2t[i]
    --| wp = div(w2, n8)
    --| pw = wp
    --| xo = wp >> 7
    --| ms = div(512, wp)
    --| iu = ms >> 4
    --| q = g5 * 0.44 + 2621
    --| hw0 = (wp * q) >> 6
    --| sc0 = div(64, q)
    --| pit = max((hw0 + 16) >> 4, 4)
    --| # how far they swing (1/4 pixels), three ways at once
    --| a = (g12 * g12) * 0.17188 + g12 * 0.036459 + 43
    --| hk = 0
    --| if s10 < 0:
    --|     hk = a + a
    --| a = (a * w2) << 1
    --| m1 = a * 0.77
    --| m2 = a * 0.52
    --| m3 = a * 0.26
    --| # the hand goes across and comes back: every string it passes starts anew
    --| up = up + (k2 * 0.01172 + 175) * fs
    --| p = raw(up)
    --| j = 0
    --| if p < 0:
    --|     j = -32768
    --|     p = -1 - p
    --| t = min((p * (n8 + 300)) >> 8, n)
    --| if s7 >= 0:
    --|     while hs < t:
    --|         ph[hs] = 0
    --|         ep[hs] = 32767
    --|         hs = hs + 1
    --|     while hs > t:
    --|         hs = hs - 1
    --|         ph[hs] = -32768
    --|         ep[hs] = 32767
    --| # painted towards the hand, the side it has passed last
    --| if j < 0:
    --|     ng = hs
    --|     f1 = 0
    --|     o1 = 0
    --|     o2 = n + hs
    --| else:
    --|     ng = n - hs
    --|     f1 = 1
    --|     o1 = n
    --|     o2 = hs - n
    --| # all strings swing on and grow quiet; what moves in their column makes them louder
    --| w = ((k2 * k2) * 0.5363 + 3558) * (fs >> 1)
    --| if s9 < 0:
    --|     w = w + w
    --| dw = w * 0.00293
    --| w = w * 0.86
    --| q = 9612 - k3 * 0.271
    --| dc = 32767 - q * fs
    --| dq = wp >> 4
    --| if i >= 3:
    --|     dq = dq + dq
    --| j = 0
    --| c = 0
    --| sg_a = 0
    --| while j < n:
    --|     ph[j] = ph[j] + w
    --|     sg_d = ph[j]
    --|     w = w + dw
    --|     q = ep[j] * dc
    --|     k = c >> 10
    --|     e = pu[k]
    --|     if e > q:
    --|         q = q + ((e - q) >> 2)
    --|     ep[j] = q
    --|     sg_d = q
    --|     c = c + dq
    --|     j = j + 1
    --| c = 31
    --| # how round they look; the glow
    --| s0 = g5 * 0.000275
    --| s1 = 17 - s0
    --| h0 = k4 * 0.00664 + 146
    --| q = 0
    --| if k4 >= 640:
    --|     q = (g12 >> 12) + 6
    --| ka = q
    --| # the first line is painted, the second one worked out
    --| y = (lp >> 3) - 17280
    --| dy = lp >> 2
    --| yn = y
    --| r = 8192
    --| pr = 0
    --| calc()
    --| send()
    --| while True:
    --|     sqv = y * y + x0 + srt
    --|     # the numbers of the line that comes next, for the pixels
    --|     d1 = sc0 * r
    --|     d5 = ms * r
    --|     q = n8 >> 1
    --|     d6 = q - ((q * r) << 2) - (d5 >> 5) + 8
    --|     d2 = s0
    --|     d3 = s1
    --|     d4 = 0
    --|     q = abs(y) + -16768
    --|     if q >= 0:
    --|         # the bridges
    --|         d4 = 110 - abs(q + -256) * 0.3
    --|         d2 = 0
    --|         d3 = 0
    --|     calc()
    --|     wait()
    --|     sy = y
    --|     sh = y + sht
    --|     sq = sqv
    --|     wy = y
    --|     by = d4
    --|     r0 = d2
    --|     r1 = d3
    --|     sc = d1
    --|     m_0 = d6
    --|     m_s = d5
    --|     send()
    --|     # what moved on the line before, in the column that was its turn
    --|     pu[c] = max(pu[c] * 0.97, ext)
    --|     c = c + 1
    --|     if c >= 32:
    --|         c = 0
    --|     y = y + dy
    --| def calc():
    --|     # the numbers of the line after it, for the painter
    --|     global v, r, yn, e1, e2, e3, e4, e5, e6, e7
    --|     p = yn * 0.948 + 16384
    --|     yn = yn + dy
    --|     f = 32767
    --|     if s8 < 0:
    --|         f = 32767 - p * 0.66
    --|     r = (((8192 - f * r) * r) << 2) + r
    --|     if s9 < 0:
    --|         p = p + p
    --|     q = sin(p)
    --|     e1 = (q * m1) * f
    --|     e4 = min(max(abs(q) + -1600, 0) * hk, 1536)
    --|     e2 = (sin(p + p) * m2) * f
    --|     t = (q * q) * q
    --|     q = q + (q >> 1) - t - t
    --|     e3 = (q * m3) * f
    --|     e5 = wp * f
    --|     e6 = w2 - w2 * f + (e5 >> 7)
    --|     e7 = hw0 * f
    --| def send():
    --|     global pr
    --|     a1 = e1
    --|     a2 = e2
    --|     a3 = e3
    --|     hl = e4
    --|     pf = e5
    --|     xf = e6
    --|     hw = e7
    --|     go = pr
    --|     pr = 1 - pr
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
        x"080D", x"82CF", x"8803", x"06D8", x"82D7", x"06D0", x"82DF", x"0269",  -- 000
        x"880A", x"080C", x"D010", x"0805", x"426A", x"126B", x"426C", x"880A",  -- 008
        x"0807", x"426D", x"837F", x"037E", x"337F", x"837E", x"0807", x"426E",  -- 016
        x"837F", x"037D", x"337F", x"837D", x"0804", x"337C", x"426F", x"137C",  -- 024
        x"837C", x"0806", x"337B", x"426F", x"137B", x"837B", x"0800", x"337A",  -- 032
        x"E02A", x"4270", x"3271", x"D02E", x"0800", x"837A", x"037A", x"4272",  -- 040
        x"1273", x"8379", x"8812", x"8844", x"1810", x"1810", x"1810", x"1810",  -- 048
        x"1810", x"1810", x"1810", x"1810", x"8378", x"02CF", x"8803", x"06C8",  -- 056
        x"8377", x"8376", x"0378", x"8375", x"0274", x"81D5", x"C1B9", x"8374",  -- 064
        x"8908", x"4275", x"8910", x"026D", x"8376", x"0374", x"8375", x"0276",  -- 072
        x"81D5", x"C1B9", x"8373", x"4277", x"8814", x"037C", x"4278", x"1279",  -- 080
        x"8372", x"0374", x"4372", x"426D", x"8371", x"026E", x"8376", x"0372",  -- 088
        x"8375", x"027A", x"81D5", x"C1B9", x"8370", x"0371", x"127B", x"4277",  -- 096
        x"327C", x"E06B", x"0269", x"127C", x"8828", x"037B", x"427D", x"837F",  -- 104
        x"037B", x"437B", x"427E", x"137F", x"127F", x"836F", x"0269", x"836E",  -- 112
        x"080B", x"E07D", x"036F", x"136F", x"836E", x"036F", x"4377", x"1810",  -- 120
        x"836F", x"4280", x"836D", x"036F", x"4281", x"836C", x"036F", x"4282",  -- 128
        x"836B", x"0801", x"4283", x"1284", x"4807", x"136A", x"836A", x"837F",  -- 136
        x"037F", x"8369", x"0269", x"8368", x"0369", x"E09B", x"0270", x"8368",  -- 144
        x"0285", x"3369", x"8369", x"0378", x"1286", x"4369", x"4287", x"3379",  -- 152
        x"D0A2", x"0269", x"1379", x"8367", x"0808", x"D0BF", x"0366", x"3367",  -- 160
        x"E0B3", x"0366", x"8803", x"0269", x"8780", x"0288", x"8700", x"0366",  -- 168
        x"1289", x"8366", x"C0A6", x"0367", x"3366", x"E0BF", x"0366", x"3289",  -- 176
        x"8366", x"8803", x"0270", x"8780", x"0288", x"8700", x"C0B3", x"0368",  -- 184
        x"E0CA", x"0366", x"8882", x"0269", x"8901", x"8830", x"0379", x"1366",  -- 192
        x"8848", x"C0D4", x"0379", x"3366", x"8882", x"0289", x"8901", x"0379",  -- 200
        x"8830", x"0366", x"3379", x"8848", x"0807", x"426A", x"837F", x"0801",  -- 208
        x"4801", x"428A", x"128B", x"437F", x"8365", x"080A", x"E0E2", x"0365",  -- 216
        x"1365", x"8365", x"0365", x"428C", x"8364", x"0365", x"428D", x"8365",  -- 224
        x"0802", x"428E", x"837F", x"028F", x"337F", x"8372", x"4807", x"837F",  -- 232
        x"0288", x"337F", x"8363", x"0374", x"4277", x"8362", x"02CF", x"3290",  -- 240
        x"D0FC", x"0362", x"1362", x"8362", x"0269", x"8368", x"8361", x"8884",  -- 248
        x"0368", x"3379", x"E129", x"0368", x"8803", x"0780", x"1365", x"8780",  -- 256
        x"8902", x"0365", x"1364", x"8365", x"0700", x"4363", x"8372", x"0361",  -- 264
        x"426C", x"8360", x"8803", x"06E0", x"83FF", x"0372", x"33FF", x"E11D",  -- 272
        x"03FF", x"3372", x"4291", x"1372", x"8372", x"0368", x"8803", x"0372",  -- 280
        x"8700", x"8902", x"0361", x"1362", x"8361", x"0368", x"1289", x"8368",  -- 288
        x"C100", x"0292", x"8361", x"037C", x"4293", x"83FE", x"0294", x"33FE",  -- 296
        x"83FD", x"0803", x"4295", x"1296", x"8824", x"0269", x"8372", x"0803",  -- 304
        x"3297", x"D13E", x"037B", x"4298", x"1299", x"8372", x"0372", x"8842",  -- 312
        x"02D7", x"426F", x"329A", x"83FC", x"02D7", x"4291", x"83FB", x"03FC",  -- 320
        x"83FA", x"0291", x"83F9", x"0269", x"83F8", x"029B", x"8230", x"C1D6",  -- 328
        x"029C", x"8244", x"C231", x"03FC", x"43FC", x"12DF", x"137D", x"83F7",  -- 336
        x"0370", x"43F9", x"83F6", x"0373", x"43F9", x"83F5", x"0378", x"426A",  -- 344
        x"8372", x"03F5", x"429D", x"837F", x"0372", x"43F9", x"1810", x"1810",  -- 352
        x"83F4", x"0372", x"33F4", x"337F", x"1298", x"83F3", x"03FE", x"83F2",  -- 360
        x"03FD", x"83F1", x"0269", x"83F0", x"03FC", x"E177", x"4270", x"129E",  -- 368
        x"8372", x"D185", x"129F", x"E17D", x"4270", x"42A0", x"83F4", x"02A1",  -- 376
        x"33F4", x"83F0", x"0269", x"83F2", x"83F1", x"02A2", x"8230", x"C1D6",  -- 384
        x"A000", x"03FC", x"8806", x"137E", x"8805", x"03F7", x"8809", x"03FC",  -- 392
        x"8822", x"03F0", x"8881", x"03F2", x"8818", x"03F1", x"8841", x"03F6",  -- 400
        x"8821", x"03F3", x"8811", x"03F5", x"880C", x"02A3", x"8244", x"C231",  -- 408
        x"0361", x"8803", x"06E0", x"42A4", x"380F", x"E1A7", x"0269", x"180F",  -- 416
        x"83F4", x"0361", x"8803", x"03F4", x"86E0", x"0361", x"1289", x"8361",  -- 424
        x"326C", x"D1B4", x"0269", x"8361", x"03FC", x"13FB", x"83FC", x"C153",  -- 432
        x"C1B8", x"0269", x"83EF", x"02A5", x"83EE", x"0269", x"33EE", x"E1D4",  -- 440
        x"03EF", x"13EF", x"83EF", x"0376", x"1376", x"3375", x"83ED", x"D1CD",  -- 448
        x"8376", x"03EF", x"1289", x"83EF", x"C1D0", x"0376", x"1376", x"8376",  -- 456
        x"03EE", x"3289", x"83EE", x"C1BD", x"03EF", x"C1B9", x"03FA", x"42A6",  -- 464
        x"126A", x"83EC", x"03FA", x"13FB", x"83FA", x"0288", x"83EB", x"0809",  -- 472
        x"E1E7", x"03EC", x"42A7", x"83EA", x"0288", x"33EA", x"83EB", x"03EB",  -- 480
        x"43F9", x"83EA", x"0291", x"33EA", x"43F9", x"1810", x"1810", x"13F9",  -- 488
        x"83F9", x"080A", x"E1F6", x"03EC", x"13EC", x"83EC", x"03EC", x"83E9",  -- 496
        x"02A8", x"8263", x"C245", x"83E8", x"436D", x"43EB", x"83E7", x"03E8",  -- 504
        x"E202", x"4270", x"12A9", x"E205", x"0269", x"436E", x"32AA", x"D209",  -- 512
        x"0269", x"12AA", x"83E5", x"03EC", x"13EC", x"83E9", x"02AB", x"8263",  -- 520
        x"C245", x"436C", x"43EB", x"83E4", x"03E8", x"43E8", x"43E8", x"83E3",  -- 528
        x"03E8", x"426A", x"13E8", x"33E3", x"33E3", x"83E8", x"436B", x"43EB",  -- 536
        x"83E2", x"0374", x"43EB", x"83E1", x"4275", x"83EA", x"0377", x"43EB",  -- 544
        x"83E6", x"0377", x"33E6", x"13EA", x"83E0", x"0371", x"43EB", x"8264",  -- 552
        x"C1D6", x"03E7", x"8860", x"03E4", x"8904", x"03E2", x"8888", x"03E5",  -- 560
        x"8850", x"03E1", x"8890", x"03E0", x"88A0", x"0264", x"88C0", x"03F8",  -- 568
        x"8920", x"0289", x"33F8", x"83F8", x"C231", x"03E9", x"326A", x"D24C",  -- 576
        x"0288", x"33E9", x"83E9", x"C252", x"03E9", x"32AC", x"E252", x"0270",  -- 584
        x"33E9", x"83E9", x"03E9", x"13E9", x"83E9", x"43E9", x"8265", x"42AD",  -- 592
        x"8266", x"02AE", x"3266", x"4265", x"8267", x"02AF", x"3267", x"8268",  -- 600
        x"03E9", x"4268", x"1810", x"C245", x"0000", x"0000", x"0000", x"0000",  -- 608
        x"0000", x"0000", x"4000", x"0190", x"0020", x"0200", x"0040", x"1000",  -- 616
        x"8000", x"00A0", x"004F", x"0012", x"C047", x"0100", x"C052", x"0800",  -- 624
        x"3852", x"0A3D", x"C064", x"0010", x"0004", x"04AB", x"1600", x"002B",  -- 632
        x"628F", x"428F", x"2148", x"0180", x"00AF", x"FFFF", x"012C", x"0080",  -- 640
        x"7FFF", x"0001", x"44A5", x"0DE6", x"0060", x"6E14", x"22B0", x"258C",  -- 648
        x"0003", x"2000", x"001F", x"0009", x"0011", x"00DA", x"0092", x"0280",  -- 656
        x"0008", x"0006", x"4380", x"C150", x"C153", x"0400", x"BE80", x"FF00",  -- 664
        x"2666", x"006E", x"C188", x"C1A0", x"7C29", x"000F", x"7958", x"547B",  -- 672
        x"C1FB", x"F9C0", x"0600", x"C211", x"C000", x"04A7", x"292B", x"647C",  -- 680
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 688
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 696
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 704
        x"0F00", x"0F00", x"0A00", x"05A0", x"05A0", x"05A0", x"05A0", x"0000",  -- 712
        x"7080", x"7080", x"7080", x"3F48", x"3F48", x"3F48", x"3F48", x"0000",  -- 720
        x"0080", x"0100", x"00C0", x"0120", x"0240", x"00F0", x"01E0", x"0000",  -- 728
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 736
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 744
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 752
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 760
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 768
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 776
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 784
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 792
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 800
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 808
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 816
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 824
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 832
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 840
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 848
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 856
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
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 944
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 952
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 960
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 968
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 976
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 984
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 992
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 1000
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 1008
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"   -- 1016
    );
    signal c_q    : unsigned(15 downto 0) := (others => '0');
    signal c_ra, c_pcs, c_pc, c_wa : unsigned(9 downto 0) := (others => '0');
    signal c_ir   : unsigned(15 downto 0) := (others => '0');
    signal c_in, c_m : unsigned(15 downto 0) := (others => '0');
    signal c_a    : unsigned(17 downto 0) := (others => '0');
    signal c_mq   : unsigned(15 downto 0) := (others => '0');
    signal c_x    : unsigned(6 downto 0) := (others => '0');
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
    signal i_slot : unsigned(3 downto 0) := (others => '0');
    signal i_item : unsigned(6 downto 0) := (others => '0');
    signal i_run  : unsigned(0 downto 0) := "0";
    signal p_a, p_b : unsigned(10 downto 0) := (others => '0');
    signal p_new, p_bsy, p_fst : std_logic := '0';
    signal p_id   : std_logic_vector(7 downto 0) := (others => '0');
    signal p_wd, p_wl : unsigned(7 downto 0) := (others => '0');
    signal p_ml, p_mh : std_logic_vector(7 downto 0) := (others => '0');
    signal p_eql  : std_logic;
    signal p_idb  : std_logic_vector(7 downto 0) := (others => '0');

    -- where it moves: a mean of 16 pixels in every column (64 pixels wide, SD: 32) on eight lines, against the one two fields before. One place a line; the
    -- processor reads what the line before gave (ext)
    type t_mv is array (0 to 511) of std_logic_vector(7 downto 0);
    signal r_mv   : t_mv := (others => (others => '0'));
    signal q_mv   : std_logic_vector(7 downto 0) := (others => '0');
    signal m_ad, m_a1 : unsigned(8 downto 0) := (others => '0');
    signal m_sum  : unsigned(11 downto 0) := (others => '0');
    signal m_new, m_old : unsigned(7 downto 0) := (others => '0');
    signal m_d    : signed(8 downto 0) := (others => '0');
    signal m_m    : unsigned(3 downto 0) := (others => '0');
    signal m_f, m_go, m_at, m_e0, m_e1, m_e2 : std_logic := '0';
    signal m_ln   : unsigned(10 downto 0) := (others => '0');
    signal m_row  : unsigned(3 downto 0) := (others => '0');
    signal s_ext  : unsigned(15 downto 0) := (others => '0');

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
    attribute no_rw_check of r_mv : signal is true;

    -- outputs of the processor
    signal o_x : std_logic;
    signal o_sh : std_logic;
    signal o_sy : std_logic;
    signal o_sq : std_logic;
    signal o_cam : std_logic;
    signal o_m_0 : std_logic;
    signal o_m_s : std_logic;
    signal o_nn : std_logic;
    signal o_sc : std_logic;
    signal o_iu : std_logic;
    signal o_wy : std_logic;
    signal o_r1 : std_logic;
    signal o_r0 : std_logic;
    signal o_h0 : std_logic;
    signal o_ka : std_logic;
    signal o_by : std_logic;
    signal o_pit : std_logic;
    signal o_nit : std_logic;
    signal o_ng : std_logic;
    signal o_f1 : std_logic;
    signal o_o1 : std_logic;
    signal o_o2 : std_logic;
    signal o_sg_a : std_logic;
    signal o_sg_d : std_logic;
    signal o_hl : std_logic;
    signal o_a3 : std_logic;
    signal o_a2 : std_logic;
    signal o_a1 : std_logic;
    signal o_pf : std_logic;
    signal o_pw : std_logic;
    signal o_xf : std_logic;
    signal o_xo : std_logic;
    signal o_hw : std_logic;
    signal o_go : std_logic;

    -- the pixel pipeline
    signal p_sh : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_sy : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_cam : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_nn : unsigned(6 downto 0) := to_unsigned(0, 7);
    signal p_sc : unsigned(9 downto 0) := to_unsigned(0, 10);
    signal p_iu : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_wy : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_r1 : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_r0 : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_h0 : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_ka : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_by : unsigned(6 downto 0) := to_unsigned(0, 7);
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
    signal n_x_wy : unsigned(7 downto 0) := (others => '0');
    signal w66 : unsigned(9 downto 0);
    signal w67 : unsigned(7 downto 0);
    signal n_x_wc : unsigned(7 downto 0) := (others => '0');
    signal w68 : unsigned(8 downto 0);
    signal w69 : unsigned(7 downto 0);
    signal n_id : unsigned(7 downto 0) := (others => '0');
    signal n_m : unsigned(21 downto 0) := (others => '0');
    signal r_m : unsigned(21 downto 0) := (others => '0');
    signal r_m_l : std_logic := '0';
    signal n_m_d1 : unsigned(21 downto 0) := (others => '0');
    signal n_m_d2 : unsigned(21 downto 0) := (others => '0');
    signal n_m_d3 : unsigned(21 downto 0) := (others => '0');
    signal n_m_d4 : unsigned(21 downto 0) := (others => '0');
    signal n_a : unsigned(7 downto 0) := (others => '0');
    signal w70 : unsigned(6 downto 0);
    signal w71 : unsigned(7 downto 0);
    signal w72 : unsigned(0 downto 0);
    signal w73 : unsigned(6 downto 0);
    signal w74 : unsigned(6 downto 0);
    signal w75 : unsigned(7 downto 0);
    signal n_a_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_a_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_a_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_a_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_n1 : unsigned(0 downto 0) := (others => '0');
    signal n_n1_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_n1_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_n1_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_n1_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_n1_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_n1_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_n2 : unsigned(0 downto 0) := (others => '0');
    signal n_n2_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_n2_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_n2_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_n2_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_n2_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_n2_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_n2_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_n2_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_n2_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_n2_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_n2_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_n2_d12 : unsigned(0 downto 0) := (others => '0');
    signal n_n2_d13 : unsigned(0 downto 0) := (others => '0');
    signal n_n2_d14 : unsigned(0 downto 0) := (others => '0');
    signal n_xw : unsigned(15 downto 0) := (others => '0');
    type t_xw is array (0 to 255) of std_logic_vector(15 downto 0);
    signal r_xw : t_xw := (others => (others => '0'));
    attribute no_rw_check of r_xw : signal is true;
    signal q_xw : unsigned(15 downto 0) := (others => '0');
    signal n_xp : unsigned(11 downto 0) := (others => '0');
    signal n_hw1 : unsigned(3 downto 0) := (others => '0');
    signal w76 : unsigned(3 downto 0);
    signal w77 : unsigned(0 downto 0);
    signal w78 : unsigned(3 downto 0);
    signal w79 : unsigned(2 downto 0);
    signal w80 : unsigned(0 downto 0);
    signal w81 : unsigned(3 downto 0);
    signal w82 : unsigned(0 downto 0);
    signal w83 : unsigned(0 downto 0);
    signal w84 : unsigned(0 downto 0);
    signal w85 : unsigned(0 downto 0);
    signal w86 : unsigned(3 downto 0);
    signal w87 : unsigned(3 downto 0);
    signal n_d : unsigned(8 downto 0) := (others => '0');
    signal w88 : unsigned(13 downto 0);
    signal w89 : unsigned(8 downto 0);
    signal w90 : unsigned(13 downto 0);
    signal w91 : unsigned(8 downto 0);
    signal n_d_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_hm : unsigned(3 downto 0) := (others => '0');
    signal w92 : unsigned(3 downto 0);
    signal w93 : unsigned(0 downto 0);
    signal w94 : unsigned(3 downto 0);
    signal n_o_0 : unsigned(13 downto 0) := (others => '0');
    signal w95 : unsigned(3 downto 0);
    signal w96 : unsigned(13 downto 0);
    signal n_o_1 : unsigned(13 downto 0) := (others => '0');
    signal w97 : unsigned(3 downto 0);
    signal w98 : unsigned(13 downto 0);
    signal n_hz : unsigned(3 downto 0) := (others => '0');
    signal w99 : unsigned(0 downto 0);
    signal w100 : unsigned(0 downto 0);
    signal w101 : unsigned(6 downto 0);
    signal w102 : unsigned(0 downto 0);
    signal w103 : unsigned(0 downto 0);
    signal w104 : unsigned(0 downto 0);
    signal w105 : unsigned(3 downto 0);
    signal n_hz_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_hz_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_hz_d3 : unsigned(3 downto 0) := (others => '0');
    signal n_hz_d4 : unsigned(3 downto 0) := (others => '0');
    signal n_hz_d5 : unsigned(3 downto 0) := (others => '0');
    signal n_hz_d6 : unsigned(3 downto 0) := (others => '0');
    signal n_hz_d7 : unsigned(3 downto 0) := (others => '0');
    signal n_hz_d8 : unsigned(3 downto 0) := (others => '0');
    signal n_hz_d9 : unsigned(3 downto 0) := (others => '0');
    signal n_hz_d10 : unsigned(3 downto 0) := (others => '0');
    signal n_o_2 : unsigned(10 downto 0) := (others => '0');
    signal w106 : unsigned(0 downto 0);
    signal w107 : unsigned(10 downto 0);
    signal n_o_s30 : unsigned(17 downto 0) := (others => '0');
    signal w108 : unsigned(17 downto 0);
    signal w109 : unsigned(17 downto 0);
    signal n_xv : unsigned(15 downto 0) := (others => '0');
    type t_xv is array (0 to 255) of std_logic_vector(15 downto 0);
    signal r_xv : t_xv := (others => (others => '0'));
    attribute no_rw_check of r_xv : signal is true;
    signal q_xv : unsigned(15 downto 0) := (others => '0');
    signal n_xv_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_xv_d2 : unsigned(15 downto 0) := (others => '0');
    signal n_xv_d3 : unsigned(15 downto 0) := (others => '0');
    signal n_xv_d4 : unsigned(15 downto 0) := (others => '0');
    signal n_xv_d5 : unsigned(15 downto 0) := (others => '0');
    signal n_xv_d6 : unsigned(15 downto 0) := (others => '0');
    signal n_xv_d7 : unsigned(15 downto 0) := (others => '0');
    signal n_xv_d8 : unsigned(15 downto 0) := (others => '0');
    signal n_xv_d9 : unsigned(15 downto 0) := (others => '0');
    signal n_xv_d10 : unsigned(15 downto 0) := (others => '0');
    signal n_o : unsigned(14 downto 0) := (others => '0');
    signal w110 : unsigned(18 downto 0);
    signal w111 : unsigned(18 downto 0);
    signal w112 : unsigned(14 downto 0);
    signal n_pl : unsigned(15 downto 0) := (others => '0');
    signal w113 : unsigned(0 downto 0);
    signal w114 : unsigned(10 downto 0);
    signal w115 : unsigned(10 downto 0);
    signal w116 : unsigned(10 downto 0);
    signal w117 : unsigned(13 downto 0);
    signal w118 : unsigned(15 downto 0);
    signal n_um_0 : unsigned(13 downto 0) := (others => '0');
    signal w119 : unsigned(8 downto 0);
    signal w120 : unsigned(3 downto 0);
    signal w121 : unsigned(13 downto 0);
    signal n_um_1 : unsigned(13 downto 0) := (others => '0');
    signal w122 : unsigned(3 downto 0);
    signal w123 : unsigned(13 downto 0);
    signal n_um_2 : unsigned(10 downto 0) := (others => '0');
    signal w124 : unsigned(0 downto 0);
    signal w125 : unsigned(10 downto 0);
    signal n_um_2_d1 : unsigned(10 downto 0) := (others => '0');
    signal n_fo_d : unsigned(15 downto 0) := (others => '0');
    signal w126 : unsigned(13 downto 0);
    signal w127 : unsigned(0 downto 0);
    signal w128 : unsigned(0 downto 0);
    signal w129 : unsigned(15 downto 0);
    signal w130 : unsigned(0 downto 0);
    signal w131 : unsigned(0 downto 0);
    signal w132 : unsigned(16 downto 0);
    signal w133 : unsigned(15 downto 0);
    signal n_um_s62 : unsigned(17 downto 0) := (others => '0');
    signal w134 : unsigned(17 downto 0);
    signal w135 : unsigned(17 downto 0);
    signal n_fo_r : unsigned(13 downto 0) := (others => '0');
    signal w136 : unsigned(13 downto 0);
    signal w137 : unsigned(14 downto 0);
    signal w138 : unsigned(0 downto 0);
    signal w139 : unsigned(0 downto 0);
    signal w140 : unsigned(14 downto 0);
    signal w141 : unsigned(0 downto 0);
    signal w142 : unsigned(0 downto 0);
    signal w143 : unsigned(16 downto 0);
    signal w144 : unsigned(15 downto 0);
    signal w145 : unsigned(13 downto 0);
    signal n_um : unsigned(11 downto 0) := (others => '0');
    signal w146 : unsigned(18 downto 0);
    signal w147 : unsigned(18 downto 0);
    signal w148 : unsigned(11 downto 0);
    signal n_lye : unsigned(9 downto 0) := (others => '0');
    signal w149 : unsigned(10 downto 0);
    signal w150 : unsigned(9 downto 0);
    signal w151 : unsigned(0 downto 0);
    signal w152 : unsigned(10 downto 0);
    signal w153 : unsigned(9 downto 0);
    signal n_lyo : unsigned(9 downto 0) := (others => '0');
    signal w154 : unsigned(9 downto 0);
    signal n_lyf : unsigned(3 downto 0) := (others => '0');
    signal w155 : unsigned(2 downto 0);
    signal w156 : unsigned(0 downto 0);
    signal w157 : unsigned(2 downto 0);
    signal w158 : unsigned(0 downto 0);
    signal w159 : unsigned(3 downto 0);
    signal n_lyf_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_lyf_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_lyf_d3 : unsigned(3 downto 0) := (others => '0');
    signal n_lc_t : unsigned(12 downto 0) := (others => '0');
    signal w160 : unsigned(12 downto 0);
    signal w161 : unsigned(13 downto 0);
    signal w162 : unsigned(3 downto 0);
    signal w163 : unsigned(3 downto 0);
    signal w164 : unsigned(3 downto 0);
    signal w165 : unsigned(14 downto 0);
    signal w166 : unsigned(12 downto 0);
    signal n_u : unsigned(5 downto 0) := (others => '0');
    signal w167 : unsigned(0 downto 0);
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
    signal n_wi : unsigned(5 downto 0) := (others => '0');
    signal w180 : unsigned(7 downto 0);
    signal w181 : unsigned(5 downto 0);
    signal n_rd : unsigned(5 downto 0) := (others => '0');
    signal w182 : unsigned(5 downto 0);
    signal n_lyq0 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq1 : unsigned(7 downto 0) := (others => '0');
    signal n_xo : unsigned(1 downto 0) := (others => '0');
    signal n_xox : unsigned(1 downto 0) := (others => '0');
    signal n_rw : unsigned(5 downto 0) := (others => '0');
    signal w183 : unsigned(2 downto 0);
    signal w184 : unsigned(0 downto 0);
    signal w185 : unsigned(2 downto 0);
    signal w186 : unsigned(5 downto 0);
    signal n_ly_d : unsigned(8 downto 0) := (others => '0');
    signal w187 : unsigned(8 downto 0);
    signal n_lc0 : unsigned(7 downto 0) := (others => '0');
    signal w188 : unsigned(0 downto 0);
    signal n_lc0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_lc0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_lc0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_lc1 : unsigned(7 downto 0) := (others => '0');
    signal w189 : unsigned(0 downto 0);
    signal n_gr_0 : unsigned(9 downto 0) := (others => '0');
    signal w190 : unsigned(3 downto 0);
    signal w191 : unsigned(9 downto 0);
    signal n_gr_1 : unsigned(5 downto 0) := (others => '0');
    signal w192 : unsigned(0 downto 0);
    signal w193 : unsigned(5 downto 0);
    signal n_ly_m_0 : unsigned(10 downto 0) := (others => '0');
    signal w194 : unsigned(1 downto 0);
    signal w195 : unsigned(10 downto 0);
    signal n_ly_m_1 : unsigned(10 downto 0) := (others => '0');
    signal w196 : unsigned(1 downto 0);
    signal w197 : unsigned(10 downto 0);
    signal n_lc_d : unsigned(8 downto 0) := (others => '0');
    signal w198 : unsigned(8 downto 0);
    signal n_gr : unsigned(6 downto 0) := (others => '0');
    signal w199 : unsigned(9 downto 0);
    signal w200 : unsigned(10 downto 0);
    signal w201 : unsigned(6 downto 0);
    signal n_xoxx : unsigned(1 downto 0) := (others => '0');
    signal n_hu : unsigned(7 downto 0) := (others => '0');
    signal w202 : unsigned(3 downto 0);
    signal w203 : unsigned(0 downto 0);
    signal w204 : unsigned(0 downto 0);
    signal w205 : unsigned(0 downto 0);
    signal w206 : unsigned(6 downto 0);
    signal w207 : unsigned(8 downto 0);
    signal w208 : unsigned(7 downto 0);
    signal n_ld : unsigned(3 downto 0) := (others => '0');
    signal w209 : unsigned(3 downto 0);
    signal n_ly_m : unsigned(8 downto 0) := (others => '0');
    signal w210 : unsigned(12 downto 0);
    signal w211 : unsigned(12 downto 0);
    signal w212 : unsigned(8 downto 0);
    signal n_lc_m_0 : unsigned(11 downto 0) := (others => '0');
    signal w213 : unsigned(2 downto 0);
    signal w214 : unsigned(11 downto 0);
    signal n_lc_m_1 : unsigned(10 downto 0) := (others => '0');
    signal w215 : unsigned(1 downto 0);
    signal w216 : unsigned(10 downto 0);
    signal n_g : unsigned(6 downto 0) := (others => '0');
    signal w217 : unsigned(4 downto 0);
    signal w218 : unsigned(6 downto 0);
    signal w219 : unsigned(7 downto 0);
    signal w220 : unsigned(6 downto 0);
    signal w221 : unsigned(6 downto 0);
    signal n_g_d1 : unsigned(6 downto 0) := (others => '0');
    signal n_g_d2 : unsigned(6 downto 0) := (others => '0');
    signal n_g_d3 : unsigned(6 downto 0) := (others => '0');
    signal n_g_d4 : unsigned(6 downto 0) := (others => '0');
    signal n_g_d5 : unsigned(6 downto 0) := (others => '0');
    signal n_hz1 : unsigned(6 downto 0) := (others => '0');
    signal w222 : unsigned(0 downto 0);
    signal w223 : unsigned(0 downto 0);
    signal w224 : unsigned(0 downto 0);
    signal w225 : unsigned(5 downto 0);
    signal w226 : unsigned(6 downto 0);
    signal w227 : unsigned(0 downto 0);
    signal w228 : unsigned(0 downto 0);
    signal w229 : unsigned(0 downto 0);
    signal w230 : unsigned(0 downto 0);
    signal w231 : unsigned(6 downto 0);
    signal w232 : unsigned(6 downto 0);
    signal w233 : unsigned(6 downto 0);
    signal n_am_0 : unsigned(7 downto 0) := (others => '0');
    signal w234 : unsigned(7 downto 0);
    signal n_am_0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_ly : unsigned(7 downto 0) := (others => '0');
    signal w235 : unsigned(9 downto 0);
    signal w236 : unsigned(7 downto 0);
    signal n_lc_m : unsigned(8 downto 0) := (others => '0');
    signal w237 : unsigned(13 downto 0);
    signal w238 : unsigned(13 downto 0);
    signal w239 : unsigned(8 downto 0);
    signal n_tt_0 : unsigned(10 downto 0) := (others => '0');
    signal w240 : unsigned(4 downto 0);
    signal w241 : unsigned(3 downto 0);
    signal w242 : unsigned(10 downto 0);
    signal n_tt_1 : unsigned(6 downto 0) := (others => '0');
    signal w243 : unsigned(0 downto 0);
    signal w244 : unsigned(6 downto 0);
    signal n_lc : unsigned(7 downto 0) := (others => '0');
    signal w245 : unsigned(9 downto 0);
    signal w246 : unsigned(7 downto 0);
    signal n_lc_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_lc_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_tt : unsigned(7 downto 0) := (others => '0');
    signal w247 : unsigned(10 downto 0);
    signal w248 : unsigned(11 downto 0);
    signal w249 : unsigned(7 downto 0);
    signal n_y3 : unsigned(8 downto 0) := (others => '0');
    signal w250 : unsigned(3 downto 0);
    signal w251 : unsigned(0 downto 0);
    signal w252 : unsigned(0 downto 0);
    signal w253 : unsigned(0 downto 0);
    signal w254 : unsigned(6 downto 0);
    signal w255 : unsigned(8 downto 0);
    signal n_y2 : unsigned(7 downto 0) := (others => '0');
    signal w256 : unsigned(0 downto 0);
    signal w257 : unsigned(4 downto 0);
    signal w258 : unsigned(8 downto 0);
    signal w259 : unsigned(0 downto 0);
    signal w260 : unsigned(0 downto 0);
    signal w261 : unsigned(7 downto 0);
    signal n_ct_0 : unsigned(12 downto 0) := (others => '0');
    signal w262 : unsigned(3 downto 0);
    signal w263 : unsigned(12 downto 0);
    signal n_ct_1 : unsigned(12 downto 0) := (others => '0');
    signal w264 : unsigned(3 downto 0);
    signal w265 : unsigned(12 downto 0);
    signal n_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w266 : unsigned(3 downto 0);
    signal w267 : unsigned(11 downto 0);
    signal n_yg_1 : unsigned(10 downto 0) := (others => '0');
    signal w268 : unsigned(2 downto 0);
    signal w269 : unsigned(10 downto 0);
    signal n_ct : unsigned(8 downto 0) := (others => '0');
    signal w270 : unsigned(16 downto 0);
    signal w271 : unsigned(16 downto 0);
    signal w272 : unsigned(8 downto 0);
    signal n_yg : unsigned(8 downto 0) := (others => '0');
    signal w273 : unsigned(14 downto 0);
    signal w274 : unsigned(14 downto 0);
    signal w275 : unsigned(8 downto 0);
    signal n_c2 : unsigned(7 downto 0) := (others => '0');
    signal w276 : unsigned(9 downto 0);
    signal w277 : unsigned(0 downto 0);
    signal w278 : unsigned(7 downto 0);
    signal n_yo : unsigned(7 downto 0) := (others => '0');
    signal w279 : unsigned(0 downto 0);
    signal w280 : unsigned(9 downto 0);
    signal w281 : unsigned(1 downto 0);
    signal w282 : unsigned(0 downto 0);
    signal w283 : unsigned(7 downto 0);
    signal n_yo_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_yo_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_yo_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_yo_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_yo_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_yo_d6 : unsigned(7 downto 0) := (others => '0');
    signal n_cg_0 : unsigned(11 downto 0) := (others => '0');
    signal w284 : unsigned(3 downto 0);
    signal w285 : unsigned(11 downto 0);
    signal n_cg_1 : unsigned(10 downto 0) := (others => '0');
    signal w286 : unsigned(2 downto 0);
    signal w287 : unsigned(10 downto 0);
    signal n_xoxxx : unsigned(1 downto 0) := (others => '0');
    signal n_cg : unsigned(8 downto 0) := (others => '0');
    signal w288 : unsigned(14 downto 0);
    signal w289 : unsigned(14 downto 0);
    signal w290 : unsigned(8 downto 0);
    signal n_bc : unsigned(5 downto 0) := (others => '0');
    signal w291 : unsigned(0 downto 0);
    signal w292 : unsigned(4 downto 0);
    signal w293 : unsigned(5 downto 0);
    signal w294 : unsigned(0 downto 0);
    signal w295 : unsigned(5 downto 0);
    signal n_co : unsigned(7 downto 0) := (others => '0');
    signal w296 : unsigned(9 downto 0);
    signal w297 : unsigned(0 downto 0);
    signal w298 : unsigned(7 downto 0);
    signal n_co_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_co_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_co_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_co_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_z_a : unsigned(8 downto 0) := (others => '0');
    signal w299 : unsigned(8 downto 0);
    signal n_z_ca : unsigned(8 downto 0) := (others => '0');
    signal w300 : unsigned(8 downto 0);
    signal n_z_s : unsigned(9 downto 0) := (others => '0');
    signal w301 : unsigned(8 downto 0);
    signal w302 : unsigned(9 downto 0);
    signal n_z_c : unsigned(7 downto 0) := (others => '0');
    signal w303 : unsigned(8 downto 0);
    signal w304 : unsigned(9 downto 0);
    signal w305 : unsigned(7 downto 0);
    signal n_z_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_3 : unsigned(11 downto 0) := (others => '0');
    signal w306 : unsigned(10 downto 0);
    signal w307 : unsigned(11 downto 0);
    signal n_z_0 : unsigned(8 downto 0) := (others => '0');
    signal w308 : unsigned(8 downto 0);
    signal n_xoxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_oy : unsigned(9 downto 0) := (others => '0');
    signal w309 : unsigned(12 downto 0);
    signal w310 : unsigned(12 downto 0);
    signal w311 : unsigned(9 downto 0);
    signal w312 : unsigned(12 downto 0);
    signal w313 : unsigned(9 downto 0);
    signal w314 : unsigned(0 downto 0);
    signal w315 : unsigned(0 downto 0);
    signal w316 : unsigned(0 downto 0);
    signal w317 : unsigned(6 downto 0);
    signal w318 : unsigned(9 downto 0);
    signal n_ou : unsigned(9 downto 0) := (others => '0');
    signal w319 : unsigned(0 downto 0);
    signal w320 : unsigned(7 downto 0);
    signal w321 : unsigned(0 downto 0);
    signal w322 : unsigned(0 downto 0);
    signal w323 : unsigned(6 downto 0);
    signal w324 : unsigned(0 downto 0);
    signal w325 : unsigned(0 downto 0);
    signal w326 : unsigned(9 downto 0);
    signal w327 : unsigned(9 downto 0);
    signal w328 : unsigned(9 downto 0);
    signal n_ov : unsigned(9 downto 0) := (others => '0');
    signal w329 : unsigned(7 downto 0);
    signal w330 : unsigned(0 downto 0);
    signal w331 : unsigned(0 downto 0);
    signal w332 : unsigned(6 downto 0);
    signal w333 : unsigned(0 downto 0);
    signal w334 : unsigned(0 downto 0);
    signal w335 : unsigned(9 downto 0);
    signal w336 : unsigned(9 downto 0);
    signal w337 : unsigned(9 downto 0);

    -- the strips' pipeline
    signal p_pit : unsigned(3 downto 0) := to_unsigned(0, 4);
    signal p_nit : unsigned(6 downto 0) := to_unsigned(0, 7);
    signal p_ng : unsigned(6 downto 0) := to_unsigned(0, 7);
    signal p_f1 : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_o1 : unsigned(6 downto 0) := to_unsigned(0, 7);
    signal p_o2 : unsigned(6 downto 0) := to_unsigned(0, 7);
    signal p_hl : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_a3 : unsigned(11 downto 0) := to_unsigned(0, 12);
    signal p_a2 : unsigned(11 downto 0) := to_unsigned(0, 12);
    signal p_a1 : unsigned(11 downto 0) := to_unsigned(0, 12);
    signal p_pf : unsigned(14 downto 0) := to_unsigned(0, 15);
    signal p_pw : unsigned(14 downto 0) := to_unsigned(0, 15);
    signal p_xf : unsigned(14 downto 0) := to_unsigned(0, 15);
    signal p_xo : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_hw : unsigned(8 downto 0) := to_unsigned(0, 9);
    signal i_slot_d1 : unsigned(3 downto 0) := (others => '0');
    signal i_slot_d2 : unsigned(3 downto 0) := (others => '0');
    signal i_slot_d3 : unsigned(3 downto 0) := (others => '0');
    signal i_slot_d4 : unsigned(3 downto 0) := (others => '0');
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
    signal k_s : unsigned(6 downto 0) := (others => '0');
    signal v0 : unsigned(0 downto 0);
    signal v1 : unsigned(0 downto 0);
    signal v2 : unsigned(0 downto 0);
    signal v3 : unsigned(6 downto 0);
    signal v4 : unsigned(6 downto 0);
    signal v5 : unsigned(7 downto 0);
    signal v6 : unsigned(6 downto 0);
    signal k_sg : unsigned(15 downto 0) := (others => '0');
    type t_sg is array (0 to 255) of std_logic_vector(15 downto 0);
    signal r_sg : t_sg := (others => (others => '0'));
    attribute no_rw_check of r_sg : signal is true;
    signal q_sg : unsigned(15 downto 0) := (others => '0');
    signal a_sg : unsigned(7 downto 0) := (others => '0');
    signal v7 : unsigned(2 downto 0);
    signal v8 : unsigned(0 downto 0);
    signal v9 : unsigned(7 downto 0);
    signal k_fh : unsigned(11 downto 0) := (others => '0');
    signal v10 : unsigned(11 downto 0);
    signal v11 : unsigned(2 downto 0);
    signal v12 : unsigned(0 downto 0);
    signal v13 : unsigned(0 downto 0);
    signal v14 : unsigned(11 downto 0);
    signal k_eh : unsigned(7 downto 0) := (others => '0');
    signal v15 : unsigned(7 downto 0);
    signal v16 : unsigned(0 downto 0);
    signal v17 : unsigned(0 downto 0);
    signal v18 : unsigned(7 downto 0);
    signal k_eh_d1 : unsigned(7 downto 0) := (others => '0');
    signal k_eh_d2 : unsigned(7 downto 0) := (others => '0');
    signal k_eh_d3 : unsigned(7 downto 0) := (others => '0');
    signal k_eh_d4 : unsigned(7 downto 0) := (others => '0');
    signal k_eh_d5 : unsigned(7 downto 0) := (others => '0');
    signal k_eh_d6 : unsigned(7 downto 0) := (others => '0');
    signal k_eh_d7 : unsigned(7 downto 0) := (others => '0');
    signal k_eh_d8 : unsigned(7 downto 0) := (others => '0');
    signal k_eh_d9 : unsigned(7 downto 0) := (others => '0');
    signal k_eh_d10 : unsigned(7 downto 0) := (others => '0');
    signal k_ph_0 : unsigned(13 downto 0) := (others => '0');
    signal v19 : unsigned(2 downto 0);
    signal v20 : unsigned(1 downto 0);
    signal v21 : unsigned(13 downto 0);
    signal k_ph_0_d1 : unsigned(13 downto 0) := (others => '0');
    signal k_ph_0_d2 : unsigned(13 downto 0) := (others => '0');
    signal k_ph_0_d3 : unsigned(13 downto 0) := (others => '0');
    signal k_ph_0_d4 : unsigned(13 downto 0) := (others => '0');
    signal k_ph_0_d5 : unsigned(13 downto 0) := (others => '0');
    signal k_aa : unsigned(11 downto 0) := (others => '0');
    signal v22 : unsigned(0 downto 0);
    signal v23 : unsigned(0 downto 0);
    signal v24 : unsigned(11 downto 0);
    signal v25 : unsigned(0 downto 0);
    signal v26 : unsigned(11 downto 0);
    signal v27 : unsigned(11 downto 0);
    signal k_s2_0 : unsigned(14 downto 0) := (others => '0');
    signal v28 : unsigned(11 downto 0);
    signal v29 : unsigned(9 downto 0);
    signal v30 : unsigned(0 downto 0);
    signal v31 : unsigned(0 downto 0);
    signal v32 : unsigned(9 downto 0);
    signal v33 : unsigned(14 downto 0);
    signal k_s2_1 : unsigned(11 downto 0) := (others => '0');
    signal v34 : unsigned(11 downto 0);
    signal k_ea_0 : unsigned(15 downto 0) := (others => '0');
    signal v35 : unsigned(3 downto 0);
    signal v36 : unsigned(15 downto 0);
    signal k_ea_1 : unsigned(15 downto 0) := (others => '0');
    signal v37 : unsigned(3 downto 0);
    signal v38 : unsigned(15 downto 0);
    signal k_s2 : unsigned(10 downto 0) := (others => '0');
    signal v39 : unsigned(19 downto 0);
    signal v40 : unsigned(19 downto 0);
    signal v41 : unsigned(10 downto 0);
    signal k_ea : unsigned(11 downto 0) := (others => '0');
    signal v42 : unsigned(19 downto 0);
    signal v43 : unsigned(19 downto 0);
    signal v44 : unsigned(11 downto 0);
    signal k_z_0 : unsigned(15 downto 0) := (others => '0');
    signal v45 : unsigned(10 downto 0);
    signal v46 : unsigned(3 downto 0);
    signal v47 : unsigned(15 downto 0);
    signal k_z_1 : unsigned(15 downto 0) := (others => '0');
    signal v48 : unsigned(3 downto 0);
    signal v49 : unsigned(15 downto 0);
    signal k_z_2 : unsigned(14 downto 0) := (others => '0');
    signal v50 : unsigned(2 downto 0);
    signal v51 : unsigned(14 downto 0);
    signal k_z_2_d1 : unsigned(14 downto 0) := (others => '0');
    signal k_hv : unsigned(3 downto 0) := (others => '0');
    signal v52 : unsigned(6 downto 0);
    signal v53 : unsigned(0 downto 0);
    signal v54 : unsigned(1 downto 0);
    signal v55 : unsigned(0 downto 0);
    signal v56 : unsigned(3 downto 0);
    signal k_hv_d1 : unsigned(3 downto 0) := (others => '0');
    signal k_hv_d2 : unsigned(3 downto 0) := (others => '0');
    signal k_hv_d3 : unsigned(3 downto 0) := (others => '0');
    signal k_hv_d4 : unsigned(3 downto 0) := (others => '0');
    signal k_hv_d5 : unsigned(3 downto 0) := (others => '0');
    signal k_hv_d6 : unsigned(3 downto 0) := (others => '0');
    signal k_z_s18 : unsigned(19 downto 0) := (others => '0');
    signal v57 : unsigned(19 downto 0);
    signal v58 : unsigned(19 downto 0);
    signal k_late : unsigned(10 downto 0) := (others => '0');
    signal k_late_r : std_logic := '0';
    signal k_late_d1 : unsigned(10 downto 0) := (others => '0');
    signal k_late_d2 : unsigned(10 downto 0) := (others => '0');
    signal k_late_d3 : unsigned(10 downto 0) := (others => '0');
    signal k_late_d4 : unsigned(10 downto 0) := (others => '0');
    signal k_late_d5 : unsigned(10 downto 0) := (others => '0');
    signal k_z : unsigned(11 downto 0) := (others => '0');
    signal v59 : unsigned(22 downto 0);
    signal v60 : unsigned(22 downto 0);
    signal v61 : unsigned(11 downto 0);
    signal k_t : unsigned(6 downto 0) := (others => '0');
    signal v62 : unsigned(6 downto 0);
    signal v63 : unsigned(0 downto 0);
    signal v64 : unsigned(0 downto 0);
    signal v65 : unsigned(0 downto 0);
    signal v66 : unsigned(6 downto 0);
    signal v67 : unsigned(6 downto 0);
    signal v68 : unsigned(7 downto 0);
    signal v69 : unsigned(6 downto 0);
    signal k_t_d1 : unsigned(6 downto 0) := (others => '0');
    signal k_t_d2 : unsigned(6 downto 0) := (others => '0');
    signal k_t_d3 : unsigned(6 downto 0) := (others => '0');
    signal k_t_d4 : unsigned(6 downto 0) := (others => '0');
    signal k_zs : unsigned(11 downto 0) := (others => '0');
    signal v70 : unsigned(11 downto 0);
    signal v71 : unsigned(0 downto 0);
    signal v72 : unsigned(11 downto 0);
    signal k_zs_d1 : unsigned(11 downto 0) := (others => '0');
    signal k_zs_d2 : unsigned(11 downto 0) := (others => '0');
    signal k_zs_d3 : unsigned(11 downto 0) := (others => '0');
    signal k_pr_0 : unsigned(18 downto 0) := (others => '0');
    signal v73 : unsigned(3 downto 0);
    signal v74 : unsigned(0 downto 0);
    signal v75 : unsigned(14 downto 0);
    signal v76 : unsigned(3 downto 0);
    signal v77 : unsigned(18 downto 0);
    signal k_pr_1 : unsigned(17 downto 0) := (others => '0');
    signal v78 : unsigned(2 downto 0);
    signal v79 : unsigned(17 downto 0);
    signal k_z2 : unsigned(12 downto 0) := (others => '0');
    signal v80 : unsigned(12 downto 0);
    signal k_pr : unsigned(15 downto 0) := (others => '0');
    signal v81 : unsigned(21 downto 0);
    signal v82 : unsigned(21 downto 0);
    signal v83 : unsigned(15 downto 0);
    signal k_z3 : unsigned(13 downto 0) := (others => '0');
    signal v84 : unsigned(13 downto 0);
    signal k_xr : unsigned(14 downto 0) := (others => '0');
    signal v85 : unsigned(3 downto 0);
    signal v86 : unsigned(0 downto 0);
    signal v87 : unsigned(14 downto 0);
    signal v88 : unsigned(16 downto 0);
    signal v89 : unsigned(14 downto 0);
    signal k_xr_d1 : unsigned(14 downto 0) := (others => '0');
    signal k_xs : unsigned(15 downto 0) := (others => '0');
    signal v90 : unsigned(15 downto 0);
    signal k_xs_d1 : unsigned(15 downto 0) := (others => '0');
    signal k_sx0 : unsigned(12 downto 0) := (others => '0');
    signal v91 : unsigned(15 downto 0);
    signal v92 : unsigned(13 downto 0);
    signal v93 : unsigned(12 downto 0);
    signal k_sx1 : unsigned(12 downto 0) := (others => '0');
    signal v94 : unsigned(15 downto 0);
    signal v95 : unsigned(13 downto 0);
    signal v96 : unsigned(12 downto 0);
    signal k_sid : unsigned(7 downto 0) := (others => '0');
    signal v97 : unsigned(7 downto 0);
    signal k_go : unsigned(0 downto 0) := (others => '0');
    signal v98 : unsigned(3 downto 0);
    signal v99 : unsigned(1 downto 0);
    signal v100 : unsigned(0 downto 0);
    signal v101 : unsigned(0 downto 0);
    signal k_xw_wd : unsigned(15 downto 0) := (others => '0');
    signal v102 : unsigned(8 downto 0);
    signal v103 : unsigned(0 downto 0);
    signal v104 : unsigned(0 downto 0);
    signal v105 : unsigned(0 downto 0);
    signal v106 : unsigned(15 downto 0);
    signal k_xw_wa : unsigned(7 downto 0) := (others => '0');
    signal v107 : unsigned(7 downto 0);
    signal k_xw_we : unsigned(0 downto 0) := (others => '0');
    signal v108 : unsigned(2 downto 0);
    signal v109 : unsigned(0 downto 0);
    signal v110 : unsigned(0 downto 0);
    signal k_xv_wd : unsigned(15 downto 0) := (others => '0');
    signal v111 : unsigned(12 downto 0);
    signal v112 : unsigned(10 downto 0);
    signal v113 : unsigned(3 downto 0);
    signal v114 : unsigned(0 downto 0);
    signal v115 : unsigned(15 downto 0);
    signal k_xv_wa : unsigned(7 downto 0) := (others => '0');
    signal v116 : unsigned(7 downto 0);
    signal k_xv_we : unsigned(0 downto 0) := (others => '0');
    signal v117 : unsigned(2 downto 0);
    signal v118 : unsigned(0 downto 0);
    signal v119 : unsigned(0 downto 0);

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
            for i in 0 to 6 loop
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
                when 15 => c_in <= s_ext;  -- ext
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
                c_x <= c_a(6 downto 0);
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
    o_nn <= c_ow and c_ir(4) and c_ir(1);
    o_sc <= c_ow and c_ir(5) and c_ir(0);
    o_iu <= c_ow and c_ir(4) and c_ir(2);
    o_wy <= c_ow and c_ir(5) and c_ir(1);
    o_r1 <= c_ow and c_ir(6) and c_ir(0);
    o_r0 <= c_ow and c_ir(4) and c_ir(3);
    o_h0 <= c_ow and c_ir(5) and c_ir(2);
    o_ka <= c_ow and c_ir(6) and c_ir(1);
    o_by <= c_ow and c_ir(7) and c_ir(0);
    o_pit <= c_ow and c_ir(5) and c_ir(3);
    o_nit <= c_ow and c_ir(6) and c_ir(2);
    o_ng <= c_ow and c_ir(7) and c_ir(1);
    o_f1 <= c_ow and c_ir(8) and c_ir(0);
    o_o1 <= c_ow and c_ir(5) and c_ir(4);
    o_o2 <= c_ow and c_ir(6) and c_ir(3);
    o_sg_a <= c_ow and c_ir(7) and c_ir(2);
    o_sg_d <= c_ow and c_ir(8) and c_ir(1);
    o_hl <= c_ow and c_ir(6) and c_ir(4);
    o_a3 <= c_ow and c_ir(7) and c_ir(3);
    o_a2 <= c_ow and c_ir(8) and c_ir(2);
    o_a1 <= c_ow and c_ir(6) and c_ir(5);
    o_pf <= c_ow and c_ir(7) and c_ir(4);
    o_pw <= c_ow and c_ir(8) and c_ir(3);
    o_xf <= c_ow and c_ir(7) and c_ir(5);
    o_xo <= c_ow and c_ir(8) and c_ir(4);
    o_hw <= c_ow and c_ir(7) and c_ir(6);
    o_go <= c_ow and c_ir(8) and c_ir(5);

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
        variable v_n : unsigned(6 + 2 downto 0);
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
                    v_n := ("00" & i_item) + 1;
                    if v_n < ("00" & p_nit) then
                        i_item <= v_n(6 downto 0);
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

    v0 <= "1" when i_item < p_ng else "0";
    v1 <= not v0;
    v2 <= p_f1 xor v1;
    v3 <= i_item xor (6 downto 0 => v2(0));
    v4 <= p_o1 when v0(0) = '1' else p_o2;
    v5 <= f_zx(v3, 8) + f_zx(v4, 8);
    v6 <= v5(6 downto 0);
    v7 <= i_slot_d1(2 downto 0);
    v8 <= v7(0 downto 0);
    v9 <= k_s & v8;
    v10 <= k_sg(15 downto 4);
    v11 <= i_slot_d3(2 downto 0);
    v12 <= "0";
    v13 <= "1" when v11 = f_zx(v12, 3) else "0";
    v14 <= v10 when v13(0) = '1' else k_fh;
    v15 <= k_sg(14 downto 7);
    v16 <= "1";
    v17 <= "1" when v11 = f_zx(v16, 3) else "0";
    v18 <= v15 when v17(0) = '1' else k_eh;
    v19 <= i_slot_d4(2 downto 0);
    v20 <= v19(1 downto 0);
    v21 <= f_row(k_fh, '0', v20, '0', 14);
    v22 <= v19(2 downto 2);
    v23 <= v19(0 downto 0);
    v24 <= p_a3 when v23(0) = '1' else p_a2;
    v25 <= v19(1 downto 1);
    v26 <= v24 when v25(0) = '1' else p_a1;
    v27 <= f_zx(p_hl, 12) when v22(0) = '1' else v26;
    v28 <= k_ph_0(11 downto 0);
    v29 <= v28(9 downto 0);
    v30 <= v28(10 downto 10);
    v31 <= not v30;
    v32 <= v29 xor (9 downto 0 => v31(0));
    v33 <= f_sqr(v32, 0, 3, 15);
    v34 <= f_sqr(v32, 4, 9, 12);
    v35 <= k_eh_d1(3 downto 0);
    v36 <= f_row(k_aa, '1', v35, '0', 16);
    v37 <= k_eh_d1(7 downto 4);
    v38 <= f_row(k_aa, '1', v37, '0', 16);
    v39 <= k_s2_1 & "00000000";
    v40 <= f_zx(k_s2_0, 20) + v39;
    v41 <= v40(19 downto 9);
    v42 <= k_ea_1 & "0000";
    v43 <= f_sx(k_ea_0, 20) + v42;
    v44 <= v43(19 downto 8);
    v45 <= not k_s2;
    v46 <= v45(3 downto 0);
    v47 <= f_row(k_ea, '1', v46, '0', 16);
    v48 <= v45(7 downto 4);
    v49 <= f_row(k_ea, '1', v48, '0', 16);
    v50 <= v45(10 downto 8);
    v51 <= f_row(k_ea, '1', v50, '0', 15);
    v52 <= k_ea(11 downto 5);
    v53 <= v52(6 downto 6);
    v54 <= v52(5 downto 4);
    v55 <= "0" when v54 = 0 else "1";
    v56 <= (others => '0') when v53(0) = '1' else (others => '1') when v55(0) = '1' else f_sx(v52, 4);
    v57 <= k_z_1 & "0000";
    v58 <= f_sx(k_z_0, 20) + v57;
    v59 <= k_z_2_d1 & "00000000";
    v60 <= f_sx(k_z_s18, 23) + v59;
    v61 <= v60(22 downto 11);
    v62 <= k_late(10 downto 4);
    v63 <= "1" when v62 < p_ng else "0";
    v64 <= not v63;
    v65 <= p_f1 xor v64;
    v66 <= v62 xor (6 downto 0 => v65(0));
    v67 <= p_o1 when v63(0) = '1' else p_o2;
    v68 <= f_zx(v66, 8) + f_zx(v67, 8);
    v69 <= v68(6 downto 0);
    v70 <= k_ph_0_d5(11 downto 0);
    v71 <= v70(11 downto 11);
    v72 <= k_z xor (11 downto 0 => v71(0));
    v73 <= k_late_d1(3 downto 0);
    v74 <= v73(0 downto 0);
    v75 <= p_pf when v74(0) = '1' else p_pw;
    v76 <= k_t(3 downto 0);
    v77 <= f_row(v75, '0', v76, '0', 19);
    v78 <= k_t(6 downto 4);
    v79 <= f_row(v75, '0', v78, '0', 18);
    v80 <= f_sx(k_zs, 13) + f_sx(k_zs_d1, 13);
    v81 <= k_pr_1 & "0000";
    v82 <= f_zx(k_pr_0, 22) + v81;
    v83 <= v82(21 downto 6);
    v84 <= f_sx(k_z2, 14) + f_sx(k_zs_d3, 14);
    v85 <= k_late_d3(3 downto 0);
    v86 <= v85(0 downto 0);
    v87 <= p_xf when v86(0) = '1' else f_zx(p_xo, 15);
    v88 <= f_zx(k_pr, 17) + f_zx(v87, 17);
    v89 <= v88(14 downto 0);
    v90 <= f_zx(k_xr, 16) + f_sx(k_z3, 16);
    v91 <= k_xs - f_zx(p_hw, 16);
    v92 <= v91(15 downto 2);
    v93 <= v92(12 downto 0);
    v94 <= k_xs + f_zx(p_hw, 16);
    v95 <= v94(15 downto 2);
    v96 <= v95(12 downto 0);
    v97 <= f_zx(k_t_d4, 8);
    v98 <= k_late_d5(3 downto 0);
    v99 <= "11";
    v100 <= "1" when v98 = f_zx(v99, 4) else "0";
    v101 <= v100 and i_run_d14;
    v102 <= k_xs_d1(8 downto 0);
    v103 <= "0";
    v104 <= "0";
    v105 <= "0";
    v106 <= v102 & k_hv_d6 & v103 & v104 & v105;
    v107 <= i_half & k_t_d4;
    v108 <= "100";
    v109 <= "1" when v98 = f_zx(v108, 4) else "0";
    v110 <= v109 and i_run_d14;
    v111 <= k_xr_d1(14 downto 2);
    v112 <= v111(10 downto 0);
    v113 <= k_eh_d10(7 downto 4);
    v114 <= "0";
    v115 <= v112 & v113 & v114;
    v116 <= i_half & k_t_d4;
    v117 <= "100";
    v118 <= "1" when v98 = f_zx(v117, 4) else "0";
    v119 <= v118 and i_run_d14;

    p_item : process(clk)
    begin
        if rising_edge(clk) then
            if o_pit = '1' then p_pit <= f_put(c_a, 4, 0); end if;
            if o_nit = '1' then p_nit <= f_put(c_a, 7, 0); end if;
            if o_ng = '1' then p_ng <= f_put(c_a, 7, 0); end if;
            if o_f1 = '1' then p_f1 <= f_put(c_a, 1, 0); end if;
            if o_o1 = '1' then p_o1 <= f_put(c_a, 7, 0); end if;
            if o_o2 = '1' then p_o2 <= f_put(c_a, 7, 0); end if;
            if o_hl = '1' then p_hl <= f_put(c_a, 11, 0); end if;
            if o_a3 = '1' then p_a3 <= f_put(c_a, 12, 0); end if;
            if o_a2 = '1' then p_a2 <= f_put(c_a, 12, 0); end if;
            if o_a1 = '1' then p_a1 <= f_put(c_a, 12, 0); end if;
            if o_pf = '1' then p_pf <= f_put(c_a, 15, 0); end if;
            if o_pw = '1' then p_pw <= f_put(c_a, 15, 0); end if;
            if o_xf = '1' then p_xf <= f_put(c_a, 15, 0); end if;
            if o_xo = '1' then p_xo <= f_put(c_a, 11, 0); end if;
            if o_hw = '1' then p_hw <= f_put(c_a, 9, 0); end if;
            i_slot_d1 <= i_slot;
            i_slot_d2 <= i_slot_d1;
            i_slot_d3 <= i_slot_d2;
            i_slot_d4 <= i_slot_d3;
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
            k_s <= v6;
            if o_sg_a = '1' then a_sg <= f_put(c_a, 8, 0); elsif o_sg_d = '1' then a_sg <= a_sg + 1; end if;
            if o_sg_d = '1' then r_sg(to_integer(a_sg)) <= std_logic_vector(c_a(15 downto 0)); end if;
            q_sg <= unsigned(r_sg(to_integer(v9)));
            k_sg <= q_sg;
            k_fh <= v14;
            k_eh <= v18;
            k_eh_d1 <= k_eh;
            k_eh_d2 <= k_eh_d1;
            k_eh_d3 <= k_eh_d2;
            k_eh_d4 <= k_eh_d3;
            k_eh_d5 <= k_eh_d4;
            k_eh_d6 <= k_eh_d5;
            k_eh_d7 <= k_eh_d6;
            k_eh_d8 <= k_eh_d7;
            k_eh_d9 <= k_eh_d8;
            k_eh_d10 <= k_eh_d9;
            k_ph_0 <= v21;
            k_ph_0_d1 <= k_ph_0;
            k_ph_0_d2 <= k_ph_0_d1;
            k_ph_0_d3 <= k_ph_0_d2;
            k_ph_0_d4 <= k_ph_0_d3;
            k_ph_0_d5 <= k_ph_0_d4;
            k_aa <= v27;
            k_s2_0 <= v33;
            k_s2_1 <= v34;
            k_ea_0 <= v36;
            k_ea_1 <= v38;
            k_s2 <= v41;
            k_ea <= v44;
            k_z_0 <= v47;
            k_z_1 <= v49;
            k_z_2 <= v51;
            k_z_2_d1 <= k_z_2;
            k_hv <= v56;
            k_hv_d1 <= k_hv;
            k_hv_d2 <= k_hv_d1;
            k_hv_d3 <= k_hv_d2;
            k_hv_d4 <= k_hv_d3;
            k_hv_d5 <= k_hv_d4;
            k_hv_d6 <= k_hv_d5;
            k_z_s18 <= v58;
            k_late_r <= i_run_d8(0);
            if k_late_r = '0' then
                k_late <= (others => '0');
            elsif k_late(3 downto 0) = p_pit then
                k_late(3 downto 0) <= (others => '0');
                k_late(10 downto 4) <= k_late(10 downto 4) + 1;
            else
                k_late(3 downto 0) <= k_late(3 downto 0) + 1;
            end if;
            k_late_d1 <= k_late;
            k_late_d2 <= k_late_d1;
            k_late_d3 <= k_late_d2;
            k_late_d4 <= k_late_d3;
            k_late_d5 <= k_late_d4;
            k_z <= v61;
            k_t <= v69;
            k_t_d1 <= k_t;
            k_t_d2 <= k_t_d1;
            k_t_d3 <= k_t_d2;
            k_t_d4 <= k_t_d3;
            k_zs <= v72;
            k_zs_d1 <= k_zs;
            k_zs_d2 <= k_zs_d1;
            k_zs_d3 <= k_zs_d2;
            k_pr_0 <= v77;
            k_pr_1 <= v79;
            k_z2 <= v80;
            k_pr <= v83;
            k_z3 <= v84;
            k_xr <= v89;
            k_xr_d1 <= k_xr;
            k_xs <= v90;
            k_xs_d1 <= k_xs;
            k_sx0 <= v93;
            k_sx1 <= v96;
            k_sid <= v97;
            k_go <= v101;
            k_xw_wd <= v106;
            k_xw_wa <= v107;
            k_xw_we <= v110;
            k_xv_wd <= v115;
            k_xv_wa <= v116;
            k_xv_we <= v119;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Movement, column by column
    ---------------------------------------------------------------------------
    p_mv : process(clk)
        variable v_d : signed(8 downto 0);
    begin
        if rising_edge(clk) then
            if s_fld = '1' then m_ln <= (others => '0'); elsif s_tick = '1' then m_ln <= m_ln + 1; end if;
            case to_integer(s_cls) is                                       -- 32 lines of every 128 / 64 / 32
                when 0 | 2     => m_row <= m_ln(10 downto 7); m_go <= m_ln(6) and not m_ln(5);
                when 1 | 3 | 5 => m_row <= m_ln(9 downto 6); m_go <= m_ln(5);
                when others    => m_row <= m_ln(8 downto 5); m_go <= '1';
            end case;
            if (s_sd = '1' and l_x(9 downto 5) = m_ln(4 downto 0)) or (s_sd = '0' and l_x(10 downto 6) = m_ln(4 downto 0) and l_x(5) = '0') then m_at <= '1'; else m_at <= '0'; end if;
            m_ad <= m_f & m_row(2 downto 0) & m_ln(4 downto 0);
            if l_x(3 downto 0) = 0 then m_sum <= "0000" & n_x_wy; else m_sum <= m_sum + n_x_wy; end if;
            m_e0 <= '0';
            if p_av(C_TW) = '1' and l_x(4 downto 0) = 15 then m_e0 <= m_go and m_at and not m_row(3); end if;
            q_mv <= r_mv(to_integer(m_ad));
            m_e1 <= m_e0;
            if m_e0 = '1' then
                m_new <= m_sum(11 downto 4);
                m_old <= unsigned(q_mv);
                m_a1  <= m_ad;
            end if;
            if m_e1 = '1' then r_mv(to_integer(m_a1)) <= std_logic_vector(m_new); end if;
            m_e2 <= m_e1;
            m_d  <= signed('0' & m_new) - signed('0' & m_old);
            v_d  := (m_d xor (8 downto 0 => m_d(8))) - 3;                       -- noise does not count
            if s_fld = '1' then m_f <= not m_f; end if;
            if s_tick = '1' then
                s_ext <= "0" & m_m & "00000000000";
                m_m   <= (others => '0');
            elsif m_e2 = '1' then
                if v_d < 0 then m_m <= (others => '0'); elsif v_d > 15 then m_m <= (others => '1'); else m_m <= unsigned(v_d(3 downto 0)); end if;
            end if;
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
    p_pra <= s_lp & p_pcn(10 downto 3);
    w70 <= n_m(20 downto 14);
    w71 <= "11111111";
    w72 <= "1" when n_id = w71 else "0";
    w73 <= n_id(6 downto 0);
    w74 <= w70 when w72(0) = '1' else w73;
    w75 <= s_lp & w74;
    w76 <= n_m_d2(12 downto 9);
    w77 <= n_m_d2(13 downto 13);
    w78 <= w76 xor (3 downto 0 => w77(0));
    w79 <= w78(2 downto 0);
    w80 <= "1";
    w81 <= w79 & w80;
    w82 <= w78(3 downto 3);
    w83 <= w78(3 downto 3);
    w84 <= w78(3 downto 3);
    w85 <= w78(3 downto 3);
    w86 <= w82 & w83 & w84 & w85;
    w87 <= w81 or w86;
    w88 <= n_xp & "00";
    w89 <= n_xw(15 downto 7);
    w90 <= w88 - f_sx(w89, 14);
    w91 <= w90(8 downto 0);
    w92 <= n_xw(6 downto 3);
    w93 <= "1" when n_hw1 < w92 else "0";
    w94 <= n_hw1 when w93(0) = '1' else w92;
    w95 <= n_d(3 downto 0);
    w96 <= f_row(p_sc, '0', w95, '0', 14);
    w97 <= n_d(7 downto 4);
    w98 <= f_row(p_sc, '0', w97, '0', 14);
    w99 <= "0";
    w100 <= n_m_d4(21 downto 21);
    w101 <= n_m_d4(20 downto 14);
    w102 <= "1" when w101 < p_nn else "0";
    w103 <= not w102;
    w104 <= w100 or w103;
    w105 <= f_zx(w99, 4) when w104(0) = '1' else n_hm;
    w106 <= n_d_d1(8 downto 8);
    w107 <= f_row(p_sc, '0', w106, '1', 11);
    w108 <= n_o_1 & "0000";
    w109 <= f_zx(n_o_0, 18) + w108;
    w110 <= n_o_2 & "00000000";
    w111 <= f_zx(n_o_s30, 19) + w110;
    w112 <= w111(18 downto 4);
    w113 <= "0";
    w114 <= n_o(10 downto 0);
    w115 <= f_zx(w113, 11) when n_n1_d6(0) = '1' else w114;
    w116 <= n_xv(15 downto 5);
    w117 <= w116 & "000";
    w118 <= f_sx(w115, 16) + f_zx(w117, 16);
    w119 <= w114(10 downto 2);
    w120 <= w119(3 downto 0);
    w121 <= f_row(p_iu, '0', w120, '0', 14);
    w122 <= w119(7 downto 4);
    w123 <= f_row(p_iu, '0', w122, '0', 14);
    w124 <= w119(8 downto 8);
    w125 <= f_row(p_iu, '0', w124, '1', 11);
    w126 <= s_wm1 & "000";
    w127 <= n_pl(15 downto 15);
    w128 <= not w127;
    w129 <= n_pl xor (15 downto 0 => w128(0));
    w130 <= n_pl(15 downto 15);
    w131 <= not w130;
    w132 <= (f_zx(w126, 16) & "1") + (w129 & w131);
    w133 <= w132(16 downto 1);
    w134 <= n_um_1 & "0000";
    w135 <= f_zx(n_um_0, 18) + w134;
    w136 <= s_wm1 & "000";
    w137 <= n_fo_d(14 downto 0);
    w138 <= w137(14 downto 14);
    w139 <= not w138;
    w140 <= w137 xor (14 downto 0 => w139(0));
    w141 <= w137(14 downto 14);
    w142 <= not w141;
    w143 <= (f_zx(w136, 16) & "1") + (f_sx(w140, 16) & w142);
    w144 <= w143(16 downto 1);
    w145 <= w144(13 downto 0);
    w146 <= n_um_2_d1 & "00000000";
    w147 <= f_zx(n_um_s62, 19) + w146;
    w148 <= w147(18 downto 7);
    w149 <= n_fo_r(13 downto 3);
    w150 <= w149(10 downto 1);
    w151 <= w149(0 downto 0);
    w152 <= f_zx(w150, 11) + f_zx(w151, 11);
    w153 <= w152(9 downto 0);
    w154 <= w149(10 downto 1);
    w155 <= n_fo_r(2 downto 0);
    w156 <= w149(0 downto 0);
    w157 <= w155 xor (2 downto 0 => w156(0));
    w158 <= "1";
    w159 <= w157 & w158;
    w160 <= n_fo_r(13 downto 1);
    w161 <= n_fo_r when s_sdv(0) = '1' else f_zx(w160, 14);
    w162 <= "1100";
    w163 <= "1010";
    w164 <= w162 when s_sdv(0) = '1' else w163;
    w165 <= f_zx(w161, 15) + f_zx(w164, 15);
    w166 <= w165(12 downto 0);
    w167 <= "0" when n_um(11 downto 5) = 0 or n_um(11 downto 5) = 127 else "1";
    w168 <= f_sx(n_um, 6) when w167 = "0" else n_um(11) & (4 downto 0 => not n_um(11));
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
    w180 <= f_zx(p_wy, 8) + f_sx(n_u, 8);
    w181 <= w180(5 downto 0);
    with n_u select w182 <= "100010" when "000000", "100010" when "000001", "100010" when "000010", "100010" when "000011", "100010" when "000100", "100010" when "000101", "100001" when "000110", "100001" when "000111", "100001" when "001000", "100001" when "001001", "100001" when "001010", "100000" when "001011", "100000" when "001100", "100000" when "001101", "011111" when "001110", "011111" when "001111", "011111" when "010000", "011110" when "010001", "011110" when "010010", "011101" when "010011", "011101" when "010100", "011100" when "010101", "011011" when "010110", "011011" when "010111", "011010" when "011000", "011001" when "011001", "011000" when "011010", "010111" when "011011", "010101" when "011100", "010100" when "011101", "010010" when "011110", "001111" when "011111", "001111" when "100000", "010010" when "100001", "010100" when "100010", "010101" when "100011", "010111" when "100100", "011000" when "100101", "011001" when "100110", "011010" when "100111", "011011" when "101000", "011100" when "101001", "011101" when "101010", "011110" when "101011", "011111" when "101100", "100001" when "101101", "100010" when "101110", "100100" when "101111", "100110" when "110000", "101000" when "110001", "101010" when "110010", "101100" when "110011", "101110" when "110100", "101100" when "110101", "101011" when "110110", "101001" when "110111", "101000" when "111000", "100111" when "111001", "100110" when "111010", "100101" when "111011", "100100" when "111100", "100011" when "111101", "100011" when "111110", "100010" when "111111", (others => '0') when others;
    a_l0 <= n_lye;
    a_l1 <= n_lyo;
    w183 <= n_wi(4 downto 2);
    w184 <= n_wi(5 downto 5);
    w185 <= w183 xor (2 downto 0 => w184(0));
    w186 <= n_rd - f_zx(w185, 6);
    w187 <= f_zx(n_lyq1, 9) - f_zx(n_lyq0, 9);
    a_k0 <= n_lce;
    w188 <= n_xo(0 downto 0);
    a_k1 <= n_lco;
    w189 <= n_xox(0 downto 0);
    w190 <= p_r1(3 downto 0);
    w191 <= f_row(n_rw, '0', w190, '0', 10);
    w192 <= p_r1(4 downto 4);
    w193 <= f_row(n_rw, '0', w192, '0', 6);
    w194 <= n_lyf_d3(1 downto 0);
    w195 <= f_row(n_ly_d, '1', w194, '0', 11);
    w196 <= n_lyf_d3(3 downto 2);
    w197 <= f_row(n_ly_d, '1', w196, '0', 11);
    w198 <= f_sx(n_lc1, 9) - f_sx(n_lc0, 9);
    w199 <= n_gr_1 & "0000";
    w200 <= f_zx(n_gr_0, 11) + f_zx(w199, 11);
    w201 <= f_zx(w200(10 downto 3), 7);
    w202 <= n_xv_d7(4 downto 1);
    w203 <= "0";
    w204 <= "0";
    w205 <= "0";
    w206 <= w202 & w203 & w204 & w205;
    w207 <= f_zx(p_h0, 9) + f_zx(w206, 9);
    w208 <= w207(7 downto 0);
    with w202 select w209 <= "0001" when "0000", "0010" when "0001", "0100" when "0010", "0110" when "0011", "0111" when "0100", "1001" when "0101", "1010" when "0110", "1100" when "0111", "1110" when "1000", "1111" when "1001", "1111" when "1010", "1111" when "1011", "1111" when "1100", "1111" when "1101", "1111" when "1110", "1111" when "1111", (others => '0') when others;
    w210 <= n_ly_m_1 & "00";
    w211 <= f_sx(n_ly_m_0, 13) + w210;
    w212 <= w211(12 downto 4);
    w213 <= n_lcf_d3(2 downto 0);
    w214 <= f_row(n_lc_d, '1', w213, '0', 12);
    w215 <= n_lcf_d3(4 downto 3);
    w216 <= f_row(n_lc_d, '1', w215, '0', 11);
    w217 <= n_hz_d10 & "0";
    w218 <= p_r0 & "00";
    w219 <= f_zx(w218, 8) + f_zx(n_gr, 8);
    w220 <= w219(6 downto 0);
    w221 <= f_zx(w217, 7) when n_n2_d14(0) = '1' else w220;
    w222 <= n_hu(6 downto 6);
    w223 <= n_xoxx(0 downto 0);
    w224 <= w222 xor w223;
    w225 <= n_hu(5 downto 0);
    w226 <= w224 & w225;
    w227 <= n_hu(7 downto 7);
    w228 <= n_hu(6 downto 6);
    w229 <= w228 and w223;
    w230 <= w227 xor w229;
    w231 <= w226 xor (6 downto 0 => w230(0));
    w232 <= "1000000";
    w233 <= w231 xor w232;
    w234 <= f_row(p_ka, '0', n_ld, '0', 8);
    w235 <= f_zx(n_lyq0_d3, 10) + f_sx(n_ly_m, 10);
    w236 <= w235(7 downto 0);
    w237 <= n_lc_m_1 & "000";
    w238 <= f_sx(n_lc_m_0, 14) + w237;
    w239 <= w238(13 downto 5);
    w240 <= n_am_0(7 downto 3);
    w241 <= w240(3 downto 0);
    w242 <= f_row(n_hz1, '1', w241, '0', 11);
    w243 <= w240(4 downto 4);
    w244 <= f_row(n_hz1, '1', w243, '0', 7);
    w245 <= f_sx(n_lc0_d3, 10) + f_sx(n_lc_m, 10);
    w246 <= w245(7 downto 0);
    w247 <= n_tt_1 & "0000";
    w248 <= f_sx(n_tt_0, 12) + f_sx(w247, 12);
    w249 <= w248(11 downto 4);
    w250 <= n_xv_d10(4 downto 1);
    w251 <= "0";
    w252 <= "0";
    w253 <= "0";
    w254 <= w250 & w251 & w252 & w253;
    w255 <= f_zx(n_ly, 9) + f_zx(w254, 9);
    w256 <= "0";
    w257 <= n_am_0_d1(7 downto 3);
    w258 <= f_zx(n_ly, 9) + f_zx(w257, 9);
    w259 <= w258(8 downto 8);
    w260 <= "0" when w259 = 0 else "1";
    w261 <= (others => '0') when w256(0) = '1' else (others => '1') when w260(0) = '1' else f_zx(w258, 8);
    w262 <= n_tt(3 downto 0);
    w263 <= f_row(n_y3, '0', w262, '0', 13);
    w264 <= n_tt(7 downto 4);
    w265 <= f_row(n_y3, '0', w264, '1', 13);
    w266 <= n_g_d2(3 downto 0);
    w267 <= f_row(n_y2, '0', w266, '0', 12);
    w268 <= n_g_d2(6 downto 4);
    w269 <= f_row(n_y2, '0', w268, '0', 11);
    w270 <= n_ct_1 & "0000";
    w271 <= f_zx(n_ct_0, 17) + w270;
    w272 <= w271(16 downto 8);
    w273 <= n_yg_1 & "0000";
    w274 <= f_zx(n_yg_0, 15) + w273;
    w275 <= w274(14 downto 6);
    w276 <= f_sx(n_lc_d2, 10) + f_sx(n_ct, 10);
    w277 <= "0" when w276(9 downto 7) = 0 or w276(9 downto 7) = 7 else "1";
    w278 <= f_sx(w276, 8) when w277 = "0" else w276(9) & (6 downto 0 => not w276(9));
    w279 <= "0";
    w280 <= f_zx(n_yg, 10) + f_zx(p_by, 10);
    w281 <= w280(9 downto 8);
    w282 <= "0" when w281 = 0 else "1";
    w283 <= (others => '0') when w279(0) = '1' else (others => '1') when w282(0) = '1' else f_zx(w280, 8);
    w284 <= n_g_d5(3 downto 0);
    w285 <= f_row(n_c2, '1', w284, '0', 12);
    w286 <= n_g_d5(6 downto 4);
    w287 <= f_row(n_c2, '1', w286, '0', 11);
    w288 <= n_cg_1 & "0000";
    w289 <= f_sx(n_cg_0, 15) + w288;
    w290 <= w289(14 downto 6);
    w291 <= "0";
    w292 <= p_by(6 downto 2);
    w293 <= w291 & w292;
    w294 <= n_xoxxx(0 downto 0);
    w295 <= w293 xor (5 downto 0 => w294(0));
    w296 <= f_sx(n_cg, 10) + f_sx(n_bc, 10);
    w297 <= "0" when w296(9 downto 7) = 0 or w296(9 downto 7) = 7 else "1";
    w298 <= f_sx(w296, 8) when w297 = "0" else w296(9) & (6 downto 0 => not w296(9));
    w299 <= f_zx(n_yo_d4, 9) + f_zx(n_yo_d6, 9);
    w300 <= f_sx(n_co, 9) + f_sx(n_co_d4, 9);
    w301 <= n_yo_d6 & "0";
    w302 <= f_zx(n_z_a, 10) + f_zx(w301, 10);
    w303 <= n_co_d3 & "0";
    w304 <= f_sx(n_z_ca, 10) + f_sx(w303, 10);
    w305 <= w304(9 downto 2);
    w306 <= n_z_s & "0";
    w307 <= f_zx(w306, 12) + f_zx(n_z_s, 12);
    w308 <= n_z_s(9 downto 1);
    w309 <= n_z_3 & "0";
    w310 <= w309 + f_zx(n_z_0, 13);
    w311 <= "1000000000";
    w312 <= w310 + f_zx(w311, 13);
    w313 <= w312(12 downto 3);
    w314 <= (0 => p_av(35));
    w315 <= not s_l0;
    w316 <= w314 and w315;
    w317 <= "1000000";
    w318 <= w313 when w316(0) = '1' else f_zx(w317, 10);
    w319 <= n_xoxxxx(0 downto 0);
    w320 <= n_z_c_d2 when w319(0) = '1' else n_z_c_d1;
    w321 <= w320(7 downto 7);
    w322 <= not w321;
    w323 <= w320(6 downto 0);
    w324 <= "0";
    w325 <= "0";
    w326 <= w322 & w323 & w324 & w325;
    w327 <= "1000000000";
    w328 <= w326 when w316(0) = '1' else w327;
    w329 <= n_z_c_d1 when w319(0) = '1' else n_z_c;
    w330 <= w329(7 downto 7);
    w331 <= not w330;
    w332 <= w329(6 downto 0);
    w333 <= "0";
    w334 <= "0";
    w335 <= w331 & w332 & w333 & w334;
    w336 <= "1000000000";
    w337 <= w335 when w316(0) = '1' else w336;

    p_pipe : process(clk)
    begin
        if rising_edge(clk) then
            if o_sh = '1' then p_sh <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_sy = '1' then p_sy <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_cam = '1' then p_cam <= f_put(c_a, 5, 0); end if;
            if o_nn = '1' then p_nn <= f_put(c_a, 7, 0); end if;
            if o_sc = '1' then p_sc <= f_put(c_a, 10, 0); end if;
            if o_iu = '1' then p_iu <= f_put(c_a, 11, 0); end if;
            if o_wy = '1' then p_wy <= f_put(c_a(17 downto 2), 6, 0); end if;
            if o_r1 = '1' then p_r1 <= f_put(c_a, 5, 0); end if;
            if o_r0 = '1' then p_r0 <= f_put(c_a, 5, 0); end if;
            if o_h0 = '1' then p_h0 <= f_put(c_a, 8, 0); end if;
            if o_ka = '1' then p_ka <= f_put(c_a, 5, 0); end if;
            if o_by = '1' then p_by <= f_put(c_a, 7, 0); end if;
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
            n_x_wy <= w67;
            n_x_wc <= w69;
            if p_av(4) = '1' then p_pcn <= p_pcn + 1; else p_pcn <= (others => '0'); end if;
            p_psl <= p_pcn(2 downto 0);
            if p_av(5) = '1' or p_ax(5) = '0' then n_id <= q_p(to_integer(p_psl)); end if;
            r_m_l <= o_m_0;
            if o_m_0 = '1' then
                r_m <= f_put(c_a, 22, 6);
            elsif o_m_s = '1' then
                r_m <= f_put(c_a, 22, 0);
            end if;
            if r_m_l = '1' or p_ax(6) = '1' then
                if r_m_l = '1' then
                    n_m <= r_m;
                else
                    n_m <= n_m + r_m;
                end if;
            end if;
            n_m_d1 <= n_m;
            n_m_d2 <= n_m_d1;
            n_m_d3 <= n_m_d2;
            n_m_d4 <= n_m_d3;
            n_a <= w75;
            n_a_d1 <= n_a;
            n_a_d2 <= n_a_d1;
            n_a_d3 <= n_a_d2;
            n_a_d4 <= n_a_d3;
            n_n1 <= w72;
            n_n1_d1 <= n_n1;
            n_n1_d2 <= n_n1_d1;
            n_n1_d3 <= n_n1_d2;
            n_n1_d4 <= n_n1_d3;
            n_n1_d5 <= n_n1_d4;
            n_n1_d6 <= n_n1_d5;
            n_n2 <= w72;
            n_n2_d1 <= n_n2;
            n_n2_d2 <= n_n2_d1;
            n_n2_d3 <= n_n2_d2;
            n_n2_d4 <= n_n2_d3;
            n_n2_d5 <= n_n2_d4;
            n_n2_d6 <= n_n2_d5;
            n_n2_d7 <= n_n2_d6;
            n_n2_d8 <= n_n2_d7;
            n_n2_d9 <= n_n2_d8;
            n_n2_d10 <= n_n2_d9;
            n_n2_d11 <= n_n2_d10;
            n_n2_d12 <= n_n2_d11;
            n_n2_d13 <= n_n2_d12;
            n_n2_d14 <= n_n2_d13;
            if k_xw_we(0) = '1' then r_xw(to_integer(k_xw_wa)) <= std_logic_vector(k_xw_wd); end if;
            q_xw <= unsigned(r_xw(to_integer(n_a)));
            n_xw <= q_xw;
            if p_ax(9) = '1' then n_xp <= n_xp + 1; else n_xp <= (0 => '0', others => '1'); end if;
            n_hw1 <= w87;
            n_d <= w91;
            n_d_d1 <= n_d;
            n_hm <= w94;
            n_o_0 <= w96;
            n_o_1 <= w98;
            n_hz <= w105;
            n_hz_d1 <= n_hz;
            n_hz_d2 <= n_hz_d1;
            n_hz_d3 <= n_hz_d2;
            n_hz_d4 <= n_hz_d3;
            n_hz_d5 <= n_hz_d4;
            n_hz_d6 <= n_hz_d5;
            n_hz_d7 <= n_hz_d6;
            n_hz_d8 <= n_hz_d7;
            n_hz_d9 <= n_hz_d8;
            n_hz_d10 <= n_hz_d9;
            n_o_2 <= w107;
            n_o_s30 <= w109;
            if k_xv_we(0) = '1' then r_xv(to_integer(k_xv_wa)) <= std_logic_vector(k_xv_wd); end if;
            q_xv <= unsigned(r_xv(to_integer(n_a_d4)));
            n_xv <= q_xv;
            n_xv_d1 <= n_xv;
            n_xv_d2 <= n_xv_d1;
            n_xv_d3 <= n_xv_d2;
            n_xv_d4 <= n_xv_d3;
            n_xv_d5 <= n_xv_d4;
            n_xv_d6 <= n_xv_d5;
            n_xv_d7 <= n_xv_d6;
            n_xv_d8 <= n_xv_d7;
            n_xv_d9 <= n_xv_d8;
            n_xv_d10 <= n_xv_d9;
            n_o <= w112;
            n_pl <= w118;
            n_um_0 <= w121;
            n_um_1 <= w123;
            n_um_2 <= w125;
            n_um_2_d1 <= n_um_2;
            n_fo_d <= w133;
            n_um_s62 <= w135;
            n_fo_r <= w145;
            n_um <= w148;
            n_lye <= w153;
            n_lyo <= w154;
            n_lyf <= w159;
            n_lyf_d1 <= n_lyf;
            n_lyf_d2 <= n_lyf_d1;
            n_lyf_d3 <= n_lyf_d2;
            n_lc_t <= w166;
            n_u <= w168;
            n_lce <= w173;
            n_lco <= w174;
            n_lcf <= w179;
            n_lcf_d1 <= n_lcf;
            n_lcf_d2 <= n_lcf_d1;
            n_lcf_d3 <= n_lcf_d2;
            n_wi <= w181;
            n_rd <= w182;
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
            n_rw <= w186;
            n_ly_d <= w187;
            if w188(0) = '1' then n_lc0 <= unsigned(q_k0(7 downto 0)); elsif w188(0) = '0' then n_lc0 <= unsigned(q_k0(15 downto 8)); end if;
            n_lc0_d1 <= n_lc0;
            n_lc0_d2 <= n_lc0_d1;
            n_lc0_d3 <= n_lc0_d2;
            if w189(0) = '1' then n_lc1 <= unsigned(q_k1(7 downto 0)); elsif w189(0) = '0' then n_lc1 <= unsigned(q_k1(15 downto 8)); end if;
            n_gr_0 <= w191;
            n_gr_1 <= w193;
            n_ly_m_0 <= w195;
            n_ly_m_1 <= w197;
            n_lc_d <= w198;
            n_gr <= w201;
            if p_ax(21) = '1' then
                n_xoxx <= n_xoxx + 1;
            else
                n_xoxx <= to_unsigned(2, 2);
            end if;
            n_hu <= w208;
            n_ld <= w209;
            n_ly_m <= w212;
            n_lc_m_0 <= w214;
            n_lc_m_1 <= w216;
            n_g <= w221;
            n_g_d1 <= n_g;
            n_g_d2 <= n_g_d1;
            n_g_d3 <= n_g_d2;
            n_g_d4 <= n_g_d3;
            n_g_d5 <= n_g_d4;
            n_hz1 <= w233;
            n_am_0 <= w234;
            n_am_0_d1 <= n_am_0;
            n_ly <= w236;
            n_lc_m <= w239;
            n_tt_0 <= w242;
            n_tt_1 <= w244;
            n_lc <= w246;
            n_lc_d1 <= n_lc;
            n_lc_d2 <= n_lc_d1;
            n_tt <= w249;
            n_y3 <= w255;
            n_y2 <= w261;
            n_ct_0 <= w263;
            n_ct_1 <= w265;
            n_yg_0 <= w267;
            n_yg_1 <= w269;
            n_ct <= w272;
            n_yg <= w275;
            n_c2 <= w278;
            n_yo <= w283;
            n_yo_d1 <= n_yo;
            n_yo_d2 <= n_yo_d1;
            n_yo_d3 <= n_yo_d2;
            n_yo_d4 <= n_yo_d3;
            n_yo_d5 <= n_yo_d4;
            n_yo_d6 <= n_yo_d5;
            n_cg_0 <= w285;
            n_cg_1 <= w287;
            if p_ax(28) = '1' then
                n_xoxxx <= n_xoxxx + 1;
            else
                n_xoxxx <= to_unsigned(2, 2);
            end if;
            n_cg <= w290;
            n_bc <= w295;
            n_co <= w298;
            n_co_d1 <= n_co;
            n_co_d2 <= n_co_d1;
            n_co_d3 <= n_co_d2;
            n_co_d4 <= n_co_d3;
            n_z_a <= w299;
            n_z_ca <= w300;
            n_z_s <= w302;
            n_z_c <= w305;
            n_z_c_d1 <= n_z_c;
            n_z_c_d2 <= n_z_c_d1;
            n_z_3 <= w307;
            n_z_0 <= w308;
            if p_ax(35) = '1' then
                n_xoxxxx <= n_xoxxxx + 1;
            else
                n_xoxxxx <= to_unsigned(2, 2);
            end if;
            n_oy <= w318;
            n_ou <= w328;
            n_ov <= w337;
        end if;
    end process;

    data_out.y       <= std_logic_vector(n_oy);
    data_out.u       <= std_logic_vector(n_ou);
    data_out.v       <= std_logic_vector(n_ov);
    data_out.avid    <= p_av(C_T);
    data_out.field_n <= s_syo(2);
    data_out.vsync_n <= s_syo(1);
    data_out.hsync_n <= s_syo(0);

end architecture zither;
