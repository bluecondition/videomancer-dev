-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Streamer
-- Author:              czartroniks
--
-- The picture on a curtain of hanging strips. The wind turns every strip about its own middle, more towards its lower end: it grows narrow, turns over, shows its back
-- and comes round again. Light flashes on it as it turns. Every line keeps its full sharpness: it is only squeezed, turned over and moved sideways.
--
-- Engine:
--   picture  the line before the one that is drawn, in block RAM, read at any place (every pixel's brightness; colour by groups of four)
--   strips   while a line is shown, a second small pipeline works out one strip after the other for the next line: two waves for the turn, two for the sway, then the
--            two ends. A painter writes the strip's number over the pixels between them, eight pixels a clock, into a line bank (255: no strip there)
--   pixels   the number of the strip on top picks three words: its middle, its place in the picture, how much it is squeezed, its light and its back
--
-- Latency: 40 clocks in every mode. processing_delay_clks = 40.
--
-- Controls:
--   registers_in(0)     K1  Strips        seven wide ones to fifty-two narrow ones
--   registers_in(1)     K2  Wind Speed    how fast the wind turns them
--   registers_in(2)     K3  Sway          they only turn, or they also swing to the side and lie over each other
--   registers_in(3)     K4  Foil          the colour of the back: a darker print, then foil of every hue
--   registers_in(4)     K5  Shine         the flash of light on a strip as it turns
--   registers_in(5)     K6  Camera        strength of the camera over the printed test sheet
--   registers_in(6)(0)  S7  Back          Foil / Negative: what is on the back: coloured foil, or the picture's negative
--   registers_in(6)(1)  S8  Every Other   Alike / Turned: every other strip shows its back and turns the other way
--   registers_in(6)(2)  S9  Held          Above / Both Ends: they hang from above, or are also held below
--   registers_in(6)(3)  S10 Behind        Dark / Picture: dark behind the strips, or the still picture
--   registers_in(6)(4)  S11 Source        Video / Osc: the test sheet alone
--   registers_in(7)     P12 Twist         how far the wind turns them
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

architecture streamer of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 40;
    constant C_T  : natural := 36;    -- the pipeline's last clock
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
    --| pxq = [480, 480, 320, 180, 180, 180, 180]
    --| iut = [273, 273, 410, 728, 728, 728, 728]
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
    --| # how many strips, how wide they are (x 16), and what lies outside the picture on the left
    --| n = ((h1 * h1) * 0.17613 + 916) >> 7
    --| q = n << 9
    --| ws = div(pxq[i], q)
    --| pw = ws
    --| xo = 0 - ((ws * 0.75) >> 1)
    --| nit = n + 4
    --| pit = (ws >> 7) + 3
    --| iu = (q * iut[i]) >> 1
    --| # the sway: 1.1 strips and 26 units (1/4 pixels)
    --| sf = (ws * 0.275 + pxq[i] * 0.11667) * g3
    --| # the back
    --| bn = 0
    --| bf = 0
    --| fl = 0
    --| if s8 < 0:
    --|     fl = 1
    --| q = 0
    --| if s10 < 0:
    --|     q = 54
    --| g0 = q
    --| if s7 < 0:
    --|     bn = 1
    --|     hy = 128
    --|     hr = 127
    --|     hb = 127
    --| elif g4 < 640:
    --|     lo = 0
    --|     hy = 68
    --|     hr = 77
    --|     hb = 77
    --| else:
    --|     bf = 1
    --|     lo = 30
    --|     q = g4 * 0.375
    --|     j = q >> 11
    --|     k = j + 1
    --|     f = raw(q << 4)
    --|     if f < 0:
    --|         f = f + -32768
    --|     hy = tint(TY[j], TY[k]) >> 1
    --|     hr = tint(TR[j], TR[k]) >> 1
    --|     hb = tint(TB[j], TB[k]) >> 1
    --| k5a = g5 >> 10
    --| # the wind
    --| t = ((g2 * g2) * 0.13776 + 167) * (fs >> 1)
    --| t1 = t1 - t
    --| t2 = t2 - t * 1.7
    --| t3 = t3 - t * 0.8
    --| t4 = t4 - t * 1.3
    --| pr = 0
    --| y = (lp >> 3) - 17280
    --| dy = lp >> 2
    --| strips(y)
    --| while True:
    --|     sqv = y * y + x0 + srt
    --|     wait()
    --|     sy = y
    --|     sh = y + sht
    --|     sq = sqv
    --|     y = y + dy
    --|     strips(y)
    --| def strips(y):
    --|     # the line at y: how free the strips are there, then the waves
    --|     global pr
    --|     v = y * 0.948 + 16384
    --|     if s9 < 0:
    --|         h = sin(v)
    --|     else:
    --|         h = min(v * 0.59524, 8191) << 2
    --|         h = ((h * h) * (24575 - (h >> 1))) << 2
    --|     q = g12 * h
    --|     a0 = (q * v) * 1.7
    --|     a1 = q * 0.0616
    --|     a2 = q * 0.0337
    --|     q = sf * h
    --|     a3 = q
    --|     a4 = q * 0.4
    --|     w0 = v * 1.2 + t1
    --|     w1 = ((v * 0.7) << 2) + t2
    --|     w2 = v * 0.9 + t3
    --|     w3 = ((v * 0.55) << 2) + t4
    --|     go = pr
    --|     pr = 1 - pr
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
        x"080D", x"82CF", x"8803", x"06F8", x"82D7", x"06F0", x"82DF", x"01D9",  -- 000
        x"880A", x"080C", x"D010", x"0805", x"41DA", x"11DB", x"41DC", x"880A",  -- 008
        x"0807", x"41DD", x"82E7", x"02EF", x"32E7", x"82EF", x"0807", x"41DE",  -- 016
        x"82E7", x"02F7", x"32E7", x"82F7", x"0801", x"32FF", x"41DF", x"12FF",  -- 024
        x"82FF", x"0802", x"31B2", x"41DF", x"11B2", x"81B2", x"0803", x"31B3",  -- 032
        x"41DF", x"11B3", x"81B3", x"0804", x"31B4", x"41DF", x"11B4", x"81B4",  -- 040
        x"0806", x"31B5", x"41DF", x"11B5", x"81B5", x"0800", x"31B6", x"E039",  -- 048
        x"41E0", x"31E1", x"D03D", x"0800", x"81B6", x"01B6", x"41B6", x"41E2",  -- 056
        x"11E3", x"41E4", x"81B7", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 064
        x"1810", x"1810", x"1810", x"1810", x"81B8", x"02CF", x"8803", x"06E8",  -- 072
        x"81B9", x"01B8", x"81BA", x"01E5", x"813D", x"C121", x"81BB", x"8904",  -- 080
        x"41E6", x"41DA", x"82E7", x"01D9", x"32E7", x"8860", x"01B7", x"11E7",  -- 088
        x"8842", x"01BB", x"41E4", x"11E8", x"8824", x"02CF", x"8803", x"01B8",  -- 096
        x"46E0", x"41DA", x"8841", x"06E8", x"41E9", x"82E7", x"01BB", x"41EA",  -- 104
        x"12E7", x"41B2", x"81BC", x"01D9", x"8811", x"880C", x"8850", x"0809",  -- 112
        x"E07B", x"01EB", x"8850", x"01D9", x"81B8", x"080B", x"E081", x"01EC",  -- 120
        x"81B8", x"01B8", x"8818", x"0808", x"E08D", x"01EB", x"8811", x"01ED",  -- 128
        x"8821", x"01EE", x"8822", x"8814", x"C0DB", x"01B3", x"31EF", x"E098",  -- 136
        x"01D9", x"8812", x"01F0", x"8821", x"01F1", x"8822", x"8814", x"C0DB",  -- 144
        x"01EB", x"880C", x"01F2", x"8812", x"01B3", x"41F3", x"81B8", x"41F4",  -- 152
        x"81BD", x"11EB", x"81BE", x"01B8", x"1810", x"1810", x"1810", x"1810",  -- 160
        x"82E7", x"02E7", x"81BF", x"E0AE", x"11E0", x"81BF", x"01BD", x"8803",  -- 168
        x"06D8", x"82E7", x"01BE", x"8803", x"06D8", x"81C0", x"02E7", x"81C1",  -- 176
        x"01F5", x"8142", x"C13E", x"41DA", x"8821", x"01BD", x"8803", x"06D0",  -- 184
        x"82E7", x"01BE", x"8803", x"06D0", x"81C0", x"02E7", x"81C1", x"01F6",  -- 192
        x"8142", x"C13E", x"41DA", x"8822", x"01BD", x"8803", x"06C8", x"82E7",  -- 200
        x"01BE", x"8803", x"06C8", x"81C0", x"02E7", x"81C1", x"01F7", x"8142",  -- 208
        x"C13E", x"41DA", x"8814", x"01B4", x"41DC", x"8888", x"0807", x"41DA",  -- 216
        x"82E7", x"02FF", x"42FF", x"41F8", x"11F9", x"42E7", x"81C2", x"01C3",  -- 224
        x"31C2", x"81C3", x"01C2", x"41FA", x"11C2", x"82E7", x"01C4", x"32E7",  -- 232
        x"81C4", x"01C2", x"41FB", x"82E7", x"01C5", x"32E7", x"81C5", x"01C2",  -- 240
        x"41FC", x"11C2", x"82E7", x"01C6", x"32E7", x"81C6", x"01D9", x"81C7",  -- 248
        x"02D7", x"41DF", x"31FD", x"81C8", x"02D7", x"41FE", x"81C9", x"01C8",  -- 256
        x"81CA", x"01FF", x"8192", x"C143", x"01C8", x"41C8", x"12DF", x"12F7",  -- 264
        x"81CB", x"A000", x"01C8", x"8806", x"12EF", x"8805", x"01CB", x"8809",  -- 272
        x"01C8", x"11C9", x"81C8", x"81CA", x"0200", x"8192", x"C143", x"C10C",  -- 280
        x"C120", x"01D9", x"81CC", x"0201", x"81CD", x"01D9", x"31CD", x"E13C",  -- 288
        x"01CC", x"11CC", x"81CC", x"01B9", x"11B9", x"31BA", x"81CE", x"D135",  -- 296
        x"81B9", x"01CC", x"11EB", x"81CC", x"C138", x"01B9", x"11B9", x"81B9",  -- 304
        x"01CD", x"31EB", x"81CD", x"C125", x"01CC", x"C121", x"01C0", x"31C1",  -- 312
        x"41BF", x"11C1", x"C13E", x"01CA", x"4202", x"11DA", x"81CF", x"080A",  -- 320
        x"E150", x"01CF", x"81D0", x"0203", x"81B1", x"C193", x"81D1", x"C164",  -- 328
        x"01CF", x"4204", x"3205", x"D155", x"01D9", x"1205", x"1810", x"1810",  -- 336
        x"81D1", x"41DA", x"81D2", x"0206", x"31D2", x"81D3", x"01D1", x"41D1",  -- 344
        x"41D3", x"1810", x"1810", x"81D1", x"01B5", x"41D1", x"81D4", x"41CF",  -- 352
        x"81D2", x"41FA", x"11D2", x"8902", x"01D4", x"4207", x"8901", x"01D4",  -- 360
        x"4208", x"8830", x"01BC", x"41D1", x"81D4", x"8848", x"4209", x"8884",  -- 368
        x"01CF", x"420A", x"11CF", x"11C3", x"8881", x"01CF", x"41FA", x"1810",  -- 376
        x"1810", x"11C4", x"8828", x"01CF", x"420B", x"11C5", x"8844", x"01CF",  -- 384
        x"420C", x"1810", x"1810", x"11C6", x"8882", x"01C7", x"8890", x"01EB",  -- 392
        x"31C7", x"81C7", x"C143", x"01D0", x"31DA", x"D19A", x"020D", x"31D0",  -- 400
        x"81D0", x"C1A0", x"01D0", x"320E", x"E1A0", x"01E0", x"31D0", x"81D0",  -- 408
        x"01D0", x"11D0", x"81D0", x"41D0", x"81D5", x"420F", x"81D6", x"0210",  -- 416
        x"31D6", x"41D5", x"81D7", x"0211", x"31D7", x"81D8", x"01D0", x"41D8",  -- 424
        x"1810", x"C193", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 432
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 440
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 448
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 456
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 464
        x"0000", x"0000", x"4000", x"0190", x"0020", x"0200", x"0040", x"1000",  -- 472
        x"8000", x"00A0", x"168B", x"0394", x"0100", x"C056", x"6000", x"0004",  -- 480
        x"0003", x"0EEF", x"2333", x"0001", x"0036", x"0080", x"007F", x"0280",  -- 488
        x"0044", x"004D", x"001E", x"3000", x"0010", x"C0BB", x"C0CA", x"C0D9",  -- 496
        x"11A2", x"00A7", x"599A", x"6666", x"2666", x"4380", x"2000", x"C10C",  -- 504
        x"C11F", x"000F", x"7958", x"C14E", x"4C31", x"1FFF", x"5FFF", x"07E3",  -- 512
        x"0450", x"3333", x"199A", x"7333", x"4666", x"7FFF", x"C000", x"04A7",  -- 520
        x"292B", x"647C", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 528
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 536
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 544
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 552
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 560
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 568
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 576
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 584
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 592
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 600
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 608
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 616
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 624
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 632
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 640
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 648
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 656
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 664
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 672
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 680
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 688
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 696
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 704
        x"FFD5", x"FF84", x"FFAB", x"002B", x"007C", x"0055", x"FFD5", x"0000",  -- 712
        x"007C", x"0015", x"FF95", x"FF84", x"FFEB", x"006B", x"007C", x"0000",  -- 720
        x"004D", x"00E3", x"0096", x"00B3", x"001D", x"006A", x"004D", x"0000",  -- 728
        x"0111", x"0111", x"019A", x"02D8", x"02D8", x"02D8", x"02D8", x"0000",  -- 736
        x"01E0", x"01E0", x"0140", x"00B4", x"00B4", x"00B4", x"00B4", x"0000",  -- 744
        x"7080", x"7080", x"7080", x"3F48", x"3F48", x"3F48", x"3F48", x"0000",  -- 752
        x"0080", x"0100", x"00C0", x"0120", x"0240", x"00F0", x"01E0", x"0000"   -- 760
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
    signal i_item : unsigned(6 downto 0) := (others => '0');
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
    signal o_bn : std_logic;
    signal o_bf : std_logic;
    signal o_lo : std_logic;
    signal o_hy : std_logic;
    signal o_hb : std_logic;
    signal o_hr : std_logic;
    signal o_iu : std_logic;
    signal o_g0 : std_logic;
    signal o_pit : std_logic;
    signal o_nit : std_logic;
    signal o_w0 : std_logic;
    signal o_w1 : std_logic;
    signal o_w2 : std_logic;
    signal o_w3 : std_logic;
    signal o_a1 : std_logic;
    signal o_a2 : std_logic;
    signal o_a3 : std_logic;
    signal o_a4 : std_logic;
    signal o_a0 : std_logic;
    signal o_fl : std_logic;
    signal o_k5a : std_logic;
    signal o_pw : std_logic;
    signal o_xo : std_logic;
    signal o_go : std_logic;

    -- the pixel pipeline
    signal p_sh : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_sy : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_cam : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_bn : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_bf : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_lo : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_hy : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_hb : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_hr : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_iu : unsigned(9 downto 0) := to_unsigned(0, 10);
    signal p_g0 : unsigned(6 downto 0) := to_unsigned(0, 7);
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
    signal n_id_d12 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d13 : unsigned(7 downto 0) := (others => '0');
    signal n_xc : unsigned(15 downto 0) := (others => '0');
    type t_xc is array (0 to 255) of std_logic_vector(15 downto 0);
    signal r_xc : t_xc := (others => (others => '0'));
    attribute no_rw_check of r_xc : signal is true;
    signal q_xc : unsigned(15 downto 0) := (others => '0');
    signal w70 : unsigned(6 downto 0);
    signal w71 : unsigned(7 downto 0);
    signal n_xp : unsigned(11 downto 0) := (others => '0');
    signal n_xp_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_xp_d2 : unsigned(11 downto 0) := (others => '0');
    signal n_xp_d3 : unsigned(11 downto 0) := (others => '0');
    signal n_xp_d4 : unsigned(11 downto 0) := (others => '0');
    signal n_sg : unsigned(15 downto 0) := (others => '0');
    type t_sg is array (0 to 255) of std_logic_vector(15 downto 0);
    signal r_sg : t_sg := (others => (others => '0'));
    attribute no_rw_check of r_sg : signal is true;
    signal q_sg : unsigned(15 downto 0) := (others => '0');
    signal w72 : unsigned(6 downto 0);
    signal w73 : unsigned(7 downto 0);
    signal n_sg_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_sg_d2 : unsigned(15 downto 0) := (others => '0');
    signal n_sg_d3 : unsigned(15 downto 0) := (others => '0');
    signal n_sg_d4 : unsigned(15 downto 0) := (others => '0');
    signal n_sg_d5 : unsigned(15 downto 0) := (others => '0');
    signal n_sg_d6 : unsigned(15 downto 0) := (others => '0');
    signal n_sg_d7 : unsigned(15 downto 0) := (others => '0');
    signal n_sg_d8 : unsigned(15 downto 0) := (others => '0');
    signal n_sg_d9 : unsigned(15 downto 0) := (others => '0');
    signal n_d : unsigned(10 downto 0) := (others => '0');
    signal w74 : unsigned(13 downto 0);
    signal w75 : unsigned(10 downto 0);
    signal w76 : unsigned(13 downto 0);
    signal w77 : unsigned(10 downto 0);
    signal n_hn : unsigned(4 downto 0) := (others => '0');
    signal w78 : unsigned(0 downto 0);
    signal w79 : unsigned(0 downto 0);
    signal w80 : unsigned(4 downto 0);
    signal w81 : unsigned(4 downto 0);
    signal n_hn_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_hn_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_hn_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_hn_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_hn_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_hn_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_hn_d7 : unsigned(4 downto 0) := (others => '0');
    signal n_hn_d8 : unsigned(4 downto 0) := (others => '0');
    signal n_hn_d9 : unsigned(4 downto 0) := (others => '0');
    signal n_hn_d10 : unsigned(4 downto 0) := (others => '0');
    signal n_hn_d11 : unsigned(4 downto 0) := (others => '0');
    signal n_hn_d12 : unsigned(4 downto 0) := (others => '0');
    signal n_hn_d13 : unsigned(4 downto 0) := (others => '0');
    signal n_hn_d14 : unsigned(4 downto 0) := (others => '0');
    signal n_hn_d15 : unsigned(4 downto 0) := (others => '0');
    signal n_hn_d16 : unsigned(4 downto 0) := (others => '0');
    signal n_hn_d17 : unsigned(4 downto 0) := (others => '0');
    signal n_hn_d18 : unsigned(4 downto 0) := (others => '0');
    signal n_hn_d19 : unsigned(4 downto 0) := (others => '0');
    signal n_o_0 : unsigned(14 downto 0) := (others => '0');
    signal w82 : unsigned(0 downto 0);
    signal w83 : unsigned(6 downto 0);
    signal w84 : unsigned(7 downto 0);
    signal w85 : unsigned(3 downto 0);
    signal w86 : unsigned(14 downto 0);
    signal n_o_1 : unsigned(14 downto 0) := (others => '0');
    signal w87 : unsigned(3 downto 0);
    signal w88 : unsigned(14 downto 0);
    signal n_o : unsigned(12 downto 0) := (others => '0');
    signal w89 : unsigned(18 downto 0);
    signal w90 : unsigned(18 downto 0);
    signal w91 : unsigned(12 downto 0);
    signal n_xi : unsigned(15 downto 0) := (others => '0');
    type t_xi is array (0 to 255) of std_logic_vector(15 downto 0);
    signal r_xi : t_xi := (others => (others => '0'));
    attribute no_rw_check of r_xi : signal is true;
    signal q_xi : unsigned(15 downto 0) := (others => '0');
    signal w92 : unsigned(6 downto 0);
    signal w93 : unsigned(7 downto 0);
    signal n_of : unsigned(12 downto 0) := (others => '0');
    signal w94 : unsigned(13 downto 0);
    signal w95 : unsigned(0 downto 0);
    signal w96 : unsigned(13 downto 0);
    signal w97 : unsigned(12 downto 0);
    signal n_pl : unsigned(15 downto 0) := (others => '0');
    signal w98 : unsigned(14 downto 0);
    signal w99 : unsigned(0 downto 0);
    signal w100 : unsigned(11 downto 0);
    signal w101 : unsigned(14 downto 0);
    signal w102 : unsigned(0 downto 0);
    signal w103 : unsigned(12 downto 0);
    signal w104 : unsigned(15 downto 0);
    signal w105 : unsigned(15 downto 0);
    signal n_ba : unsigned(0 downto 0) := (others => '0');
    signal w106 : unsigned(0 downto 0);
    signal w107 : unsigned(0 downto 0);
    signal n_ba_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_ba_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_ba_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_ba_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_ba_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_ba_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_ba_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_ba_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_ba_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_ba_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_ba_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_ba_d12 : unsigned(0 downto 0) := (others => '0');
    signal n_ba_d13 : unsigned(0 downto 0) := (others => '0');
    signal n_um_0 : unsigned(12 downto 0) := (others => '0');
    signal w108 : unsigned(0 downto 0);
    signal w109 : unsigned(12 downto 0);
    signal w110 : unsigned(11 downto 0);
    signal w111 : unsigned(8 downto 0);
    signal w112 : unsigned(3 downto 0);
    signal w113 : unsigned(12 downto 0);
    signal n_um_1 : unsigned(12 downto 0) := (others => '0');
    signal w114 : unsigned(3 downto 0);
    signal w115 : unsigned(12 downto 0);
    signal n_um_2 : unsigned(9 downto 0) := (others => '0');
    signal w116 : unsigned(0 downto 0);
    signal w117 : unsigned(9 downto 0);
    signal n_um_2_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_fo_d : unsigned(16 downto 0) := (others => '0');
    signal w118 : unsigned(13 downto 0);
    signal w119 : unsigned(0 downto 0);
    signal w120 : unsigned(0 downto 0);
    signal w121 : unsigned(15 downto 0);
    signal w122 : unsigned(0 downto 0);
    signal w123 : unsigned(0 downto 0);
    signal w124 : unsigned(17 downto 0);
    signal w125 : unsigned(16 downto 0);
    signal n_um_s71 : unsigned(16 downto 0) := (others => '0');
    signal w126 : unsigned(16 downto 0);
    signal w127 : unsigned(16 downto 0);
    signal n_fo_r : unsigned(13 downto 0) := (others => '0');
    signal w128 : unsigned(13 downto 0);
    signal w129 : unsigned(14 downto 0);
    signal w130 : unsigned(0 downto 0);
    signal w131 : unsigned(0 downto 0);
    signal w132 : unsigned(14 downto 0);
    signal w133 : unsigned(0 downto 0);
    signal w134 : unsigned(0 downto 0);
    signal w135 : unsigned(16 downto 0);
    signal w136 : unsigned(15 downto 0);
    signal w137 : unsigned(13 downto 0);
    signal n_um : unsigned(11 downto 0) := (others => '0');
    signal w138 : unsigned(17 downto 0);
    signal w139 : unsigned(17 downto 0);
    signal w140 : unsigned(11 downto 0);
    signal n_lye : unsigned(9 downto 0) := (others => '0');
    signal w141 : unsigned(10 downto 0);
    signal w142 : unsigned(9 downto 0);
    signal w143 : unsigned(0 downto 0);
    signal w144 : unsigned(10 downto 0);
    signal w145 : unsigned(9 downto 0);
    signal n_lyo : unsigned(9 downto 0) := (others => '0');
    signal w146 : unsigned(9 downto 0);
    signal n_lyf : unsigned(3 downto 0) := (others => '0');
    signal w147 : unsigned(2 downto 0);
    signal w148 : unsigned(0 downto 0);
    signal w149 : unsigned(2 downto 0);
    signal w150 : unsigned(0 downto 0);
    signal w151 : unsigned(3 downto 0);
    signal n_lyf_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_lyf_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_lyf_d3 : unsigned(3 downto 0) := (others => '0');
    signal n_lc_t : unsigned(12 downto 0) := (others => '0');
    signal w152 : unsigned(12 downto 0);
    signal w153 : unsigned(13 downto 0);
    signal w154 : unsigned(3 downto 0);
    signal w155 : unsigned(3 downto 0);
    signal w156 : unsigned(3 downto 0);
    signal w157 : unsigned(14 downto 0);
    signal w158 : unsigned(12 downto 0);
    signal n_u : unsigned(4 downto 0) := (others => '0');
    signal w159 : unsigned(0 downto 0);
    signal w160 : unsigned(6 downto 0);
    signal w161 : unsigned(0 downto 0);
    signal w162 : unsigned(4 downto 0);
    signal n_lce : unsigned(7 downto 0) := (others => '0');
    signal w163 : unsigned(8 downto 0);
    signal w164 : unsigned(7 downto 0);
    signal w165 : unsigned(0 downto 0);
    signal w166 : unsigned(8 downto 0);
    signal w167 : unsigned(7 downto 0);
    signal n_lco : unsigned(7 downto 0) := (others => '0');
    signal w168 : unsigned(7 downto 0);
    signal n_lcf : unsigned(4 downto 0) := (others => '0');
    signal w169 : unsigned(3 downto 0);
    signal w170 : unsigned(0 downto 0);
    signal w171 : unsigned(3 downto 0);
    signal w172 : unsigned(0 downto 0);
    signal w173 : unsigned(4 downto 0);
    signal n_lcf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_lcf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_lcf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_ed : unsigned(3 downto 0) := (others => '0');
    signal w174 : unsigned(3 downto 0);
    signal n_lyq0 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq1 : unsigned(7 downto 0) := (others => '0');
    signal n_xo : unsigned(1 downto 0) := (others => '0');
    signal n_xox : unsigned(1 downto 0) := (others => '0');
    signal n_ge_0 : unsigned(11 downto 0) := (others => '0');
    signal w175 : unsigned(7 downto 0);
    signal w176 : unsigned(11 downto 0);
    signal n_ly_d : unsigned(8 downto 0) := (others => '0');
    signal w177 : unsigned(8 downto 0);
    signal n_lc0 : unsigned(7 downto 0) := (others => '0');
    signal w178 : unsigned(0 downto 0);
    signal n_lc0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_lc0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_lc0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_lc1 : unsigned(7 downto 0) := (others => '0');
    signal w179 : unsigned(0 downto 0);
    signal n_gd : unsigned(8 downto 0) := (others => '0');
    signal w180 : unsigned(7 downto 0);
    signal w181 : unsigned(5 downto 0);
    signal w182 : unsigned(8 downto 0);
    signal n_ly_m_0 : unsigned(10 downto 0) := (others => '0');
    signal w183 : unsigned(1 downto 0);
    signal w184 : unsigned(10 downto 0);
    signal n_ly_m_1 : unsigned(10 downto 0) := (others => '0');
    signal w185 : unsigned(1 downto 0);
    signal w186 : unsigned(10 downto 0);
    signal n_lc_d : unsigned(8 downto 0) := (others => '0');
    signal w187 : unsigned(8 downto 0);
    signal n_gn : unsigned(7 downto 0) := (others => '0');
    signal w188 : unsigned(0 downto 0);
    signal w189 : unsigned(8 downto 0);
    signal w190 : unsigned(7 downto 0);
    signal n_gn_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_gn_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_gn_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_gn_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_gn_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_gn_d6 : unsigned(7 downto 0) := (others => '0');
    signal n_gn_d7 : unsigned(7 downto 0) := (others => '0');
    signal n_ly_m : unsigned(8 downto 0) := (others => '0');
    signal w191 : unsigned(12 downto 0);
    signal w192 : unsigned(12 downto 0);
    signal w193 : unsigned(8 downto 0);
    signal n_lc_m_0 : unsigned(11 downto 0) := (others => '0');
    signal w194 : unsigned(2 downto 0);
    signal w195 : unsigned(11 downto 0);
    signal n_lc_m_1 : unsigned(10 downto 0) := (others => '0');
    signal w196 : unsigned(1 downto 0);
    signal w197 : unsigned(10 downto 0);
    signal n_ly : unsigned(7 downto 0) := (others => '0');
    signal w198 : unsigned(9 downto 0);
    signal w199 : unsigned(7 downto 0);
    signal n_ly_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_ly_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_ly_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_lc_m : unsigned(8 downto 0) := (others => '0');
    signal w200 : unsigned(13 downto 0);
    signal w201 : unsigned(13 downto 0);
    signal w202 : unsigned(8 downto 0);
    signal n_lc : unsigned(7 downto 0) := (others => '0');
    signal w203 : unsigned(9 downto 0);
    signal w204 : unsigned(7 downto 0);
    signal n_lc_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_lc_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_lc_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l : unsigned(8 downto 0) := (others => '0');
    signal w205 : unsigned(7 downto 0);
    signal w206 : unsigned(4 downto 0);
    signal w207 : unsigned(8 downto 0);
    signal w208 : unsigned(8 downto 0);
    signal w209 : unsigned(8 downto 0);
    signal n_lyx_0 : unsigned(12 downto 0) := (others => '0');
    signal w210 : unsigned(3 downto 0);
    signal w211 : unsigned(12 downto 0);
    signal n_lyx_1 : unsigned(12 downto 0) := (others => '0');
    signal w212 : unsigned(3 downto 0);
    signal w213 : unsigned(12 downto 0);
    signal n_ca : unsigned(9 downto 0) := (others => '0');
    signal w214 : unsigned(7 downto 0);
    signal w215 : unsigned(7 downto 0);
    signal w216 : unsigned(9 downto 0);
    signal n_xoxx : unsigned(1 downto 0) := (others => '0');
    signal n_lyx : unsigned(9 downto 0) := (others => '0');
    signal w217 : unsigned(16 downto 0);
    signal w218 : unsigned(16 downto 0);
    signal w219 : unsigned(9 downto 0);
    signal n_lc2_0 : unsigned(13 downto 0) := (others => '0');
    signal w220 : unsigned(0 downto 0);
    signal w221 : unsigned(7 downto 0);
    signal w222 : unsigned(3 downto 0);
    signal w223 : unsigned(13 downto 0);
    signal n_lc2_1 : unsigned(12 downto 0) := (others => '0');
    signal w224 : unsigned(3 downto 0);
    signal w225 : unsigned(12 downto 0);
    signal n_yb : unsigned(7 downto 0) := (others => '0');
    signal w226 : unsigned(0 downto 0);
    signal w227 : unsigned(9 downto 0);
    signal w228 : unsigned(1 downto 0);
    signal w229 : unsigned(0 downto 0);
    signal w230 : unsigned(7 downto 0);
    signal n_lc2 : unsigned(9 downto 0) := (others => '0');
    signal w231 : unsigned(16 downto 0);
    signal w232 : unsigned(16 downto 0);
    signal w233 : unsigned(9 downto 0);
    signal n_cb : unsigned(7 downto 0) := (others => '0');
    signal w234 : unsigned(9 downto 0);
    signal w235 : unsigned(0 downto 0);
    signal w236 : unsigned(7 downto 0);
    signal n_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w237 : unsigned(3 downto 0);
    signal w238 : unsigned(11 downto 0);
    signal n_yg_1 : unsigned(11 downto 0) := (others => '0');
    signal w239 : unsigned(3 downto 0);
    signal w240 : unsigned(11 downto 0);
    signal n_yg : unsigned(8 downto 0) := (others => '0');
    signal w241 : unsigned(15 downto 0);
    signal w242 : unsigned(15 downto 0);
    signal w243 : unsigned(8 downto 0);
    signal n_cg_0 : unsigned(11 downto 0) := (others => '0');
    signal w244 : unsigned(6 downto 0);
    signal w245 : unsigned(3 downto 0);
    signal w246 : unsigned(11 downto 0);
    signal n_cg_1 : unsigned(10 downto 0) := (others => '0');
    signal w247 : unsigned(2 downto 0);
    signal w248 : unsigned(10 downto 0);
    signal n_yo : unsigned(7 downto 0) := (others => '0');
    signal w249 : unsigned(0 downto 0);
    signal w250 : unsigned(6 downto 0);
    signal w251 : unsigned(9 downto 0);
    signal w252 : unsigned(1 downto 0);
    signal w253 : unsigned(0 downto 0);
    signal w254 : unsigned(7 downto 0);
    signal n_yo_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_yo_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_yo_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_yo_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_cg : unsigned(8 downto 0) := (others => '0');
    signal w255 : unsigned(14 downto 0);
    signal w256 : unsigned(14 downto 0);
    signal w257 : unsigned(8 downto 0);
    signal n_co : unsigned(7 downto 0) := (others => '0');
    signal w258 : unsigned(0 downto 0);
    signal w259 : unsigned(7 downto 0);
    signal n_co_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_co_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_co_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_co_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_z_a : unsigned(8 downto 0) := (others => '0');
    signal w260 : unsigned(8 downto 0);
    signal n_z_ca : unsigned(8 downto 0) := (others => '0');
    signal w261 : unsigned(8 downto 0);
    signal n_z_s : unsigned(9 downto 0) := (others => '0');
    signal w262 : unsigned(8 downto 0);
    signal w263 : unsigned(9 downto 0);
    signal n_z_c : unsigned(7 downto 0) := (others => '0');
    signal w264 : unsigned(8 downto 0);
    signal w265 : unsigned(9 downto 0);
    signal w266 : unsigned(7 downto 0);
    signal n_z_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_3 : unsigned(11 downto 0) := (others => '0');
    signal w267 : unsigned(10 downto 0);
    signal w268 : unsigned(11 downto 0);
    signal n_z_0 : unsigned(8 downto 0) := (others => '0');
    signal w269 : unsigned(8 downto 0);
    signal n_xoxxx : unsigned(1 downto 0) := (others => '0');
    signal n_oy : unsigned(9 downto 0) := (others => '0');
    signal w270 : unsigned(12 downto 0);
    signal w271 : unsigned(12 downto 0);
    signal w272 : unsigned(9 downto 0);
    signal w273 : unsigned(12 downto 0);
    signal w274 : unsigned(9 downto 0);
    signal w275 : unsigned(0 downto 0);
    signal w276 : unsigned(0 downto 0);
    signal w277 : unsigned(0 downto 0);
    signal w278 : unsigned(6 downto 0);
    signal w279 : unsigned(9 downto 0);
    signal n_ou : unsigned(9 downto 0) := (others => '0');
    signal w280 : unsigned(0 downto 0);
    signal w281 : unsigned(7 downto 0);
    signal w282 : unsigned(0 downto 0);
    signal w283 : unsigned(0 downto 0);
    signal w284 : unsigned(6 downto 0);
    signal w285 : unsigned(0 downto 0);
    signal w286 : unsigned(0 downto 0);
    signal w287 : unsigned(9 downto 0);
    signal w288 : unsigned(9 downto 0);
    signal w289 : unsigned(9 downto 0);
    signal n_ov : unsigned(9 downto 0) := (others => '0');
    signal w290 : unsigned(7 downto 0);
    signal w291 : unsigned(0 downto 0);
    signal w292 : unsigned(0 downto 0);
    signal w293 : unsigned(6 downto 0);
    signal w294 : unsigned(0 downto 0);
    signal w295 : unsigned(0 downto 0);
    signal w296 : unsigned(9 downto 0);
    signal w297 : unsigned(9 downto 0);
    signal w298 : unsigned(9 downto 0);

    -- the strips' pipeline
    signal p_pit : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_nit : unsigned(6 downto 0) := to_unsigned(0, 7);
    signal p_w0 : unsigned(11 downto 0) := to_unsigned(0, 12);
    signal p_w1 : unsigned(11 downto 0) := to_unsigned(0, 12);
    signal p_w2 : unsigned(11 downto 0) := to_unsigned(0, 12);
    signal p_w3 : unsigned(11 downto 0) := to_unsigned(0, 12);
    signal p_a1 : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_a2 : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_a3 : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_a4 : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_a0 : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_fl : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_k5a : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_pw : unsigned(12 downto 0) := to_unsigned(0, 13);
    signal p_xo : unsigned(12 downto 0) := to_unsigned(0, 13);
    signal i_slot_d1 : unsigned(5 downto 0) := (others => '0');
    signal i_slot_d2 : unsigned(5 downto 0) := (others => '0');
    signal i_slot_d3 : unsigned(5 downto 0) := (others => '0');
    signal i_slot_d4 : unsigned(5 downto 0) := (others => '0');
    signal i_slot_d5 : unsigned(5 downto 0) := (others => '0');
    signal i_item_d1 : unsigned(6 downto 0) := (others => '0');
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
    signal k_al : unsigned(7 downto 0) := (others => '0');
    signal v0 : unsigned(1 downto 0);
    signal v1 : unsigned(7 downto 0);
    signal k_as_0 : unsigned(11 downto 0) := (others => '0');
    signal v2 : unsigned(3 downto 0);
    signal v3 : unsigned(11 downto 0);
    signal k_as_1 : unsigned(10 downto 0) := (others => '0');
    signal v4 : unsigned(2 downto 0);
    signal v5 : unsigned(10 downto 0);
    signal k_w : unsigned(11 downto 0) := (others => '0');
    signal v6 : unsigned(1 downto 0);
    signal v7 : unsigned(0 downto 0);
    signal v8 : unsigned(11 downto 0);
    signal v9 : unsigned(0 downto 0);
    signal v10 : unsigned(0 downto 0);
    signal v11 : unsigned(11 downto 0);
    signal v12 : unsigned(11 downto 0);
    signal k_as : unsigned(14 downto 0) := (others => '0');
    signal v13 : unsigned(14 downto 0);
    signal v14 : unsigned(14 downto 0);
    signal k_ph : unsigned(11 downto 0) := (others => '0');
    signal v15 : unsigned(7 downto 0);
    signal v16 : unsigned(11 downto 0);
    signal v17 : unsigned(12 downto 0);
    signal v18 : unsigned(11 downto 0);
    signal k_ph_d1 : unsigned(11 downto 0) := (others => '0');
    signal k_ph_d2 : unsigned(11 downto 0) := (others => '0');
    signal k_ph_d3 : unsigned(11 downto 0) := (others => '0');
    signal k_ph_d4 : unsigned(11 downto 0) := (others => '0');
    signal k_ph_d5 : unsigned(11 downto 0) := (others => '0');
    signal k_s2_0 : unsigned(14 downto 0) := (others => '0');
    signal v19 : unsigned(9 downto 0);
    signal v20 : unsigned(0 downto 0);
    signal v21 : unsigned(0 downto 0);
    signal v22 : unsigned(9 downto 0);
    signal v23 : unsigned(14 downto 0);
    signal k_s2_1 : unsigned(11 downto 0) := (others => '0');
    signal v24 : unsigned(11 downto 0);
    signal k_s2 : unsigned(10 downto 0) := (others => '0');
    signal v25 : unsigned(19 downto 0);
    signal v26 : unsigned(19 downto 0);
    signal v27 : unsigned(10 downto 0);
    signal k_am : unsigned(10 downto 0) := (others => '0');
    signal v28 : unsigned(1 downto 0);
    signal v29 : unsigned(0 downto 0);
    signal v30 : unsigned(10 downto 0);
    signal v31 : unsigned(0 downto 0);
    signal v32 : unsigned(0 downto 0);
    signal v33 : unsigned(10 downto 0);
    signal v34 : unsigned(10 downto 0);
    signal k_z_0 : unsigned(14 downto 0) := (others => '0');
    signal v35 : unsigned(10 downto 0);
    signal v36 : unsigned(3 downto 0);
    signal v37 : unsigned(14 downto 0);
    signal k_z_1 : unsigned(14 downto 0) := (others => '0');
    signal v38 : unsigned(3 downto 0);
    signal v39 : unsigned(14 downto 0);
    signal k_z_2 : unsigned(13 downto 0) := (others => '0');
    signal v40 : unsigned(2 downto 0);
    signal v41 : unsigned(13 downto 0);
    signal k_z_2_d1 : unsigned(13 downto 0) := (others => '0');
    signal k_z_s16 : unsigned(18 downto 0) := (others => '0');
    signal v42 : unsigned(18 downto 0);
    signal v43 : unsigned(18 downto 0);
    signal k_z : unsigned(10 downto 0) := (others => '0');
    signal v44 : unsigned(21 downto 0);
    signal v45 : unsigned(21 downto 0);
    signal v46 : unsigned(10 downto 0);
    signal k_zs : unsigned(11 downto 0) := (others => '0');
    signal v47 : unsigned(0 downto 0);
    signal v48 : unsigned(11 downto 0);
    signal v49 : unsigned(0 downto 0);
    signal v50 : unsigned(11 downto 0);
    signal k_zs_d1 : unsigned(11 downto 0) := (others => '0');
    signal k_zz : unsigned(12 downto 0) := (others => '0');
    signal v51 : unsigned(12 downto 0);
    signal k_zz_d1 : unsigned(12 downto 0) := (others => '0');
    signal k_zz_d2 : unsigned(12 downto 0) := (others => '0');
    signal k_zz_d3 : unsigned(12 downto 0) := (others => '0');
    signal k_zz_d4 : unsigned(12 downto 0) := (others => '0');
    signal k_zz_d5 : unsigned(12 downto 0) := (others => '0');
    signal k_zz_d6 : unsigned(12 downto 0) := (others => '0');
    signal k_zz_d7 : unsigned(12 downto 0) := (others => '0');
    signal k_th : unsigned(10 downto 0) := (others => '0');
    signal v52 : unsigned(11 downto 0);
    signal v53 : unsigned(13 downto 0);
    signal v54 : unsigned(11 downto 0);
    signal v55 : unsigned(10 downto 0);
    signal k_th_d1 : unsigned(10 downto 0) := (others => '0');
    signal k_th_d2 : unsigned(10 downto 0) := (others => '0');
    signal k_th_d3 : unsigned(10 downto 0) := (others => '0');
    signal k_th_d4 : unsigned(10 downto 0) := (others => '0');
    signal k_th_d5 : unsigned(10 downto 0) := (others => '0');
    signal k_th_d6 : unsigned(10 downto 0) := (others => '0');
    signal k_th_d7 : unsigned(10 downto 0) := (others => '0');
    signal k_th_d8 : unsigned(10 downto 0) := (others => '0');
    signal k_th_d9 : unsigned(10 downto 0) := (others => '0');
    signal k_late : unsigned(12 downto 0) := (others => '0');
    signal k_late_r : std_logic := '0';
    signal k_late_d1 : unsigned(12 downto 0) := (others => '0');
    signal k_late_d2 : unsigned(12 downto 0) := (others => '0');
    signal k_late_d3 : unsigned(12 downto 0) := (others => '0');
    signal k_late_d4 : unsigned(12 downto 0) := (others => '0');
    signal k_late_d5 : unsigned(12 downto 0) := (others => '0');
    signal k_late_d6 : unsigned(12 downto 0) := (others => '0');
    signal k_late_d7 : unsigned(12 downto 0) := (others => '0');
    signal k_late_d8 : unsigned(12 downto 0) := (others => '0');
    signal k_late_d9 : unsigned(12 downto 0) := (others => '0');
    signal k_dl : unsigned(10 downto 0) := (others => '0');
    signal v56 : unsigned(0 downto 0);
    signal v57 : unsigned(9 downto 0);
    signal v58 : unsigned(6 downto 0);
    signal v59 : unsigned(0 downto 0);
    signal v60 : unsigned(0 downto 0);
    signal v61 : unsigned(9 downto 0);
    signal v62 : unsigned(10 downto 0);
    signal v63 : unsigned(10 downto 0);
    signal v64 : unsigned(0 downto 0);
    signal v65 : unsigned(0 downto 0);
    signal v66 : unsigned(0 downto 0);
    signal v67 : unsigned(0 downto 0);
    signal v68 : unsigned(7 downto 0);
    signal v69 : unsigned(10 downto 0);
    signal v70 : unsigned(11 downto 0);
    signal v71 : unsigned(10 downto 0);
    signal k_fh : unsigned(7 downto 0) := (others => '0');
    type t_fh is array (0 to 255) of std_logic_vector(7 downto 0);
    constant C_fh : t_fh := (
        "11111111", "11111111", "11111111", "11111111", "11111111", "11111111", "11111111", "11111110", "11111110", "11111101",
        "11111101", "11111100", "11111100", "11111011", "11111010", "11111001", "11111000", "11110111", "11110110", "11110101",
        "11110100", "11110011", "11110001", "11110000", "11101111", "11101101", "11101100", "11101010", "11101001", "11100111",
        "11100101", "11100100", "11100010", "11100000", "11011110", "11011100", "11011010", "11011000", "11010110", "11010100",
        "11010010", "11010000", "11001110", "11001100", "11001010", "11001000", "11000101", "11000011", "11000001", "10111111",
        "10111100", "10111010", "10111000", "10110101", "10110011", "10110000", "10101110", "10101100", "10101001", "10100111",
        "10100100", "10100010", "10011111", "10011101", "10011011", "10011000", "10010110", "10010011", "10010001", "10001110",
        "10001100", "10001001", "10000111", "10000101", "10000010", "10000000", "01111101", "01111011", "01111001", "01110110",
        "01110100", "01110010", "01101111", "01101101", "01101011", "01101001", "01100110", "01100100", "01100010", "01100000",
        "01011110", "01011100", "01011010", "01011000", "01010110", "01010100", "01010010", "01010000", "01001110", "01001100",
        "01001010", "01001000", "01000110", "01000100", "01000011", "01000001", "00111111", "00111101", "00111100", "00111010",
        "00111001", "00110111", "00110101", "00110100", "00110010", "00110001", "00110000", "00101110", "00101101", "00101011",
        "00101010", "00101001", "00101000", "00100110", "00100101", "00100100", "00100011", "00100010", "00100001", "00100000",
        "00011111", "00011110", "00011101", "00011100", "00011011", "00011010", "00011001", "00011000", "00010111", "00010110",
        "00010110", "00010101", "00010100", "00010011", "00010011", "00010010", "00010001", "00010001", "00010000", "00001111",
        "00001111", "00001110", "00001110", "00001101", "00001101", "00001100", "00001100", "00001011", "00001011", "00001010",
        "00001010", "00001001", "00001001", "00001001", "00001000", "00001000", "00001000", "00000111", "00000111", "00000111",
        "00000110", "00000110", "00000110", "00000101", "00000101", "00000101", "00000101", "00000101", "00000100", "00000100",
        "00000100", "00000100", "00000100", "00000011", "00000011", "00000011", "00000011", "00000011", "00000011", "00000010",
        "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000010", "00000001",
        "00000001", "00000001", "00000001", "00000001", "00000001", "00000001", "00000001", "00000001", "00000001", "00000001",
        "00000001", "00000001", "00000001", "00000001", "00000001", "00000001", "00000001", "00000000", "00000000", "00000000",
        "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000",
        "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000",
        "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000", "00000000",
        "00000000", "00000000", "00000000", "00000000", "00000000", "00000000");
    signal q_fh : unsigned(7 downto 0) := (others => '0');
    signal v72 : unsigned(0 downto 0);
    signal v73 : unsigned(0 downto 0);
    signal v74 : unsigned(10 downto 0);
    signal v75 : unsigned(9 downto 0);
    signal v76 : unsigned(1 downto 0);
    signal v77 : unsigned(0 downto 0);
    signal v78 : unsigned(7 downto 0);
    signal k_tn : unsigned(15 downto 0) := (others => '0');
    type t_tn is array (0 to 255) of std_logic_vector(15 downto 0);
    constant C_tn : t_tn := (
        "1111111100000000", "1111111100000000", "1111111100000000", "1111111100000000", "1111111100000000", "1111111100000000",
        "1111111100000000", "1111111100000000", "1111111100000000", "1111111100000000", "1111111100000000", "1111111100000000",
        "1111111100000000", "1111111100000000", "1111111100000001", "1111111100000001", "1111111100000001", "1111111100000001",
        "1111111000000001", "1111111000000001", "1111111000000001", "1111111000000001", "1111111000000001", "1111110100000001",
        "1111110100000001", "1111110100000010", "1111110100000010", "1111110000000010", "1111110000000010", "1111110000000010",
        "1111110000000010", "1111101100000010", "1111101100000011", "1111101100000011", "1111101000000011", "1111101000000011",
        "1111101000000011", "1111100100000011", "1111100100000100", "1111100100000100", "1111100000000100", "1111100000000100",
        "1111011100000100", "1111011100000101", "1111011100000101", "1111011000000101", "1111011000000101", "1111010100000110",
        "1111010100000110", "1111010000000110", "1111010000000110", "1111001100000111", "1111001100000111", "1111001000000111",
        "1111001000001000", "1111000100001000", "1111000100001000", "1111000000001000", "1111000000001001", "1110111100001001",
        "1110111100001001", "1110111000001010", "1110110100001010", "1110110100001010", "1110110000001011", "1110110000001011",
        "1110101100001011", "1110101000001100", "1110101000001100", "1110100100001101", "1110100000001101", "1110100000001101",
        "1110011100001110", "1110011000001110", "1110011000001111", "1110010100001111", "1110010000010000", "1110010000010000",
        "1110001100010000", "1110001000010001", "1110000100010001", "1110000100010010", "1110000000010010", "1101111100010011",
        "1101111000010011", "1101111000010100", "1101110100010100", "1101110000010101", "1101101100010110", "1101101000010110",
        "1101101000010111", "1101100100010111", "1101100000011000", "1101011100011000", "1101011000011001", "1101010100011010",
        "1101010000011010", "1101010000011011", "1101001100011100", "1101001000011100", "1101000100011101", "1101000000011110",
        "1100111100011110", "1100111000011111", "1100110100100000", "1100110000100000", "1100101100100001", "1100101000100010",
        "1100100100100011", "1100100000100100", "1100011100100100", "1100011000100101", "1100010100100110", "1100010000100111",
        "1100001100101000", "1100001000101001", "1100000100101001", "1100000000101010", "1011111100101011", "1011111000101100",
        "1011110100101101", "1011110000101110", "1011101100101111", "1011101000110000", "1011100100110001", "1011100000110010",
        "1011011100110011", "1011011000110100", "1011010000110110", "1011001100110111", "1011001000111000", "1011000100111001",
        "1011000000111010", "1010111100111011", "1010111000111101", "1010110100111110", "1010101100111111", "1010101001000001",
        "1010100101000010", "1010100001000011", "1010011101000101", "1010010101000110", "1010010001001000", "1010001101001001",
        "1010001001001011", "1010000101001100", "1001111101001110", "1001111001001111", "1001110101010001", "1001110001010011",
        "1001101001010100", "1001100101010110", "1001100001011000", "1001011101011010", "1001010101011011", "1001010001011101",
        "1001001101011111", "1001000101100001", "1001000001100011", "1000111101100101", "1000111001100111", "1000110001101010",
        "1000101101101100", "1000101001101110", "1000100001110000", "1000011101110011", "1000011001110101", "1000010001111000",
        "1000001101111010", "1000001001111101", "1000000001111111", "0111111110000001", "0111110110000011", "0111110010000100",
        "0111101110000101", "0111100110000111", "0111100010001001", "0111011110001010", "0111010110001100", "0111010010001101",
        "0111001010001111", "0111000110010001", "0111000010010011", "0110111010010101", "0110110110010111", "0110101110011001",
        "0110101010011011", "0110100010011101", "0110011110011111", "0110011010100001", "0110010010100100", "0110001110100110",
        "0110000110101000", "0110000010101011", "0101111010101110", "0101110110110000", "0101101110110011", "0101101010110110",
        "0101100010111001", "0101011110111100", "0101011011000000", "0101010011000011", "0101001111000111", "0101000111001010",
        "0101000011001110", "0100111011010010", "0100110111010110", "0100101111011010", "0100101011011111", "0100100011100011",
        "0100011111101000", "0100010111101101", "0100010011110011", "0100001011111000", "0100000011111110", "0011111111111111",
        "0011110111111111", "0011110011111111", "0011101011111111", "0011100111111111", "0011011111111111", "0011011011111111",
        "0011010011111111", "0011001111111111", "0011000111111111", "0011000011111111", "0010111011111111", "0010110111111111",
        "0010101111111111", "0010100111111111", "0010100011111111", "0010011011111111", "0010010111111111", "0010001111111111",
        "0010001011111111", "0010000011111111", "0001111111111111", "0001110111111111", "0001101111111111", "0001101011111111",
        "0001100011111111", "0001011111111111", "0001010111111111", "0001010011111111", "0001001011111111", "0001000011111111",
        "0000111111111111", "0000110111111111", "0000110011111111", "0000101011111111", "0000100111111111", "0000011111111111",
        "0000010111111111", "0000010011111111", "0000001011111111", "0000000111111111");
    signal q_tn : unsigned(15 downto 0) := (others => '0');
    signal v79 : unsigned(7 downto 0);
    signal v80 : unsigned(0 downto 0);
    signal v81 : unsigned(7 downto 0);
    signal k_tn_d1 : unsigned(15 downto 0) := (others => '0');
    signal k_tn_d2 : unsigned(15 downto 0) := (others => '0');
    signal k_tn_d3 : unsigned(15 downto 0) := (others => '0');
    signal k_ks_0 : unsigned(11 downto 0) := (others => '0');
    signal v82 : unsigned(3 downto 0);
    signal v83 : unsigned(11 downto 0);
    signal k_ks_1 : unsigned(7 downto 0) := (others => '0');
    signal v84 : unsigned(0 downto 0);
    signal v85 : unsigned(7 downto 0);
    signal k_xm_0 : unsigned(16 downto 0) := (others => '0');
    signal v86 : unsigned(6 downto 0);
    signal v87 : unsigned(3 downto 0);
    signal v88 : unsigned(16 downto 0);
    signal k_xm_1 : unsigned(15 downto 0) := (others => '0');
    signal v89 : unsigned(2 downto 0);
    signal v90 : unsigned(15 downto 0);
    signal k_ks : unsigned(6 downto 0) := (others => '0');
    signal v91 : unsigned(11 downto 0);
    signal v92 : unsigned(12 downto 0);
    signal v93 : unsigned(6 downto 0);
    signal k_ks_d1 : unsigned(6 downto 0) := (others => '0');
    signal k_ks_d2 : unsigned(6 downto 0) := (others => '0');
    signal k_ks_d3 : unsigned(6 downto 0) := (others => '0');
    signal k_ks_d4 : unsigned(6 downto 0) := (others => '0');
    signal k_g1 : unsigned(7 downto 0) := (others => '0');
    signal v94 : unsigned(7 downto 0);
    signal v95 : unsigned(6 downto 0);
    signal v96 : unsigned(4 downto 0);
    signal v97 : unsigned(7 downto 0);
    signal k_xm : unsigned(17 downto 0) := (others => '0');
    signal v98 : unsigned(19 downto 0);
    signal v99 : unsigned(19 downto 0);
    signal v100 : unsigned(17 downto 0);
    signal k_g2 : unsigned(8 downto 0) := (others => '0');
    signal v101 : unsigned(8 downto 0);
    signal k_xi : unsigned(14 downto 0) := (others => '0');
    signal v102 : unsigned(13 downto 0);
    signal v103 : unsigned(14 downto 0);
    signal k_xi_d1 : unsigned(14 downto 0) := (others => '0');
    signal k_g3 : unsigned(7 downto 0) := (others => '0');
    signal v104 : unsigned(5 downto 0);
    signal v105 : unsigned(8 downto 0);
    signal v106 : unsigned(7 downto 0);
    signal k_latex : unsigned(12 downto 0) := (others => '0');
    signal k_latex_r : std_logic := '0';
    signal k_h_0 : unsigned(16 downto 0) := (others => '0');
    signal v107 : unsigned(7 downto 0);
    signal v108 : unsigned(3 downto 0);
    signal v109 : unsigned(16 downto 0);
    signal k_h_1 : unsigned(16 downto 0) := (others => '0');
    signal v110 : unsigned(3 downto 0);
    signal v111 : unsigned(16 downto 0);
    signal k_xs : unsigned(14 downto 0) := (others => '0');
    signal v112 : unsigned(14 downto 0);
    signal k_sg_wd : unsigned(15 downto 0) := (others => '0');
    signal v113 : unsigned(7 downto 0);
    signal v114 : unsigned(15 downto 0);
    signal k_sg_wa : unsigned(7 downto 0) := (others => '0');
    signal v115 : unsigned(6 downto 0);
    signal v116 : unsigned(7 downto 0);
    signal k_sg_we : unsigned(0 downto 0) := (others => '0');
    signal v117 : unsigned(5 downto 0);
    signal v118 : unsigned(0 downto 0);
    signal v119 : unsigned(0 downto 0);
    signal v120 : unsigned(0 downto 0);
    signal k_h : unsigned(9 downto 0) := (others => '0');
    signal v121 : unsigned(20 downto 0);
    signal v122 : unsigned(20 downto 0);
    signal v123 : unsigned(9 downto 0);
    signal k_h_d1 : unsigned(9 downto 0) := (others => '0');
    signal k_xi_wd : unsigned(15 downto 0) := (others => '0');
    signal v124 : unsigned(12 downto 0);
    signal v125 : unsigned(11 downto 0);
    signal v126 : unsigned(0 downto 0);
    signal v127 : unsigned(0 downto 0);
    signal v128 : unsigned(0 downto 0);
    signal v129 : unsigned(6 downto 0);
    signal v130 : unsigned(0 downto 0);
    signal v131 : unsigned(0 downto 0);
    signal v132 : unsigned(0 downto 0);
    signal v133 : unsigned(0 downto 0);
    signal v134 : unsigned(0 downto 0);
    signal v135 : unsigned(0 downto 0);
    signal v136 : unsigned(15 downto 0);
    signal k_xi_wa : unsigned(7 downto 0) := (others => '0');
    signal v137 : unsigned(7 downto 0);
    signal k_xi_we : unsigned(0 downto 0) := (others => '0');
    signal v138 : unsigned(1 downto 0);
    signal v139 : unsigned(0 downto 0);
    signal v140 : unsigned(0 downto 0);
    signal k_xc_wd : unsigned(15 downto 0) := (others => '0');
    signal v141 : unsigned(10 downto 0);
    signal v142 : unsigned(4 downto 0);
    signal v143 : unsigned(15 downto 0);
    signal k_xc_wa : unsigned(7 downto 0) := (others => '0');
    signal v144 : unsigned(7 downto 0);
    signal k_xc_we : unsigned(0 downto 0) := (others => '0');
    signal v145 : unsigned(1 downto 0);
    signal v146 : unsigned(0 downto 0);
    signal v147 : unsigned(0 downto 0);
    signal k_sx0 : unsigned(12 downto 0) := (others => '0');
    signal v148 : unsigned(14 downto 0);
    signal v149 : unsigned(12 downto 0);
    signal k_sx1 : unsigned(12 downto 0) := (others => '0');
    signal v150 : unsigned(14 downto 0);
    signal v151 : unsigned(12 downto 0);
    signal k_sid : unsigned(7 downto 0) := (others => '0');
    signal v152 : unsigned(7 downto 0);
    signal k_go : unsigned(0 downto 0) := (others => '0');
    signal v153 : unsigned(1 downto 0);
    signal v154 : unsigned(0 downto 0);
    signal v155 : unsigned(0 downto 0);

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
    o_bn <= c_ow and c_ir(4) and c_ir(0);
    o_bf <= c_ow and c_ir(3) and c_ir(2);
    o_lo <= c_ow and c_ir(4) and c_ir(1);
    o_hy <= c_ow and c_ir(5) and c_ir(0);
    o_hb <= c_ow and c_ir(4) and c_ir(2);
    o_hr <= c_ow and c_ir(5) and c_ir(1);
    o_iu <= c_ow and c_ir(6) and c_ir(0);
    o_g0 <= c_ow and c_ir(4) and c_ir(3);
    o_pit <= c_ow and c_ir(5) and c_ir(2);
    o_nit <= c_ow and c_ir(6) and c_ir(1);
    o_w0 <= c_ow and c_ir(7) and c_ir(0);
    o_w1 <= c_ow and c_ir(5) and c_ir(3);
    o_w2 <= c_ow and c_ir(6) and c_ir(2);
    o_w3 <= c_ow and c_ir(7) and c_ir(1);
    o_a1 <= c_ow and c_ir(8) and c_ir(0);
    o_a2 <= c_ow and c_ir(5) and c_ir(4);
    o_a3 <= c_ow and c_ir(6) and c_ir(3);
    o_a4 <= c_ow and c_ir(7) and c_ir(2);
    o_a0 <= c_ow and c_ir(8) and c_ir(1);
    o_fl <= c_ow and c_ir(6) and c_ir(4);
    o_k5a <= c_ow and c_ir(7) and c_ir(3);
    o_pw <= c_ow and c_ir(8) and c_ir(2);
    o_xo <= c_ow and c_ir(6) and c_ir(5);
    o_go <= c_ow and c_ir(7) and c_ir(4);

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
                    v_n := ("00" & i_item) + 2;
                    if v_n < ("00" & p_nit) then
                        i_item <= v_n(6 downto 0);
                    elsif i_item(0 downto 0) /= 1 then
                        i_item <= to_unsigned(0, 6) & (i_item(0 downto 0) + 1);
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

    v0 <= i_slot(1 downto 0);
    with v0 select v1 <= "00011100" when "00", "11000101" when "01", "00010010" when "10", "00110001" when "11", (others => '0') when others;
    v2 <= i_item_d1(3 downto 0);
    v3 <= f_row(k_al, '0', v2, '0', 12);
    v4 <= i_item_d1(6 downto 4);
    v5 <= f_row(k_al, '0', v4, '0', 11);
    v6 <= i_slot_d2(1 downto 0);
    v7 <= v6(0 downto 0);
    v8 <= p_w3 when v7(0) = '1' else p_w2;
    v9 <= v6(1 downto 1);
    v10 <= v6(0 downto 0);
    v11 <= p_w1 when v10(0) = '1' else p_w0;
    v12 <= v8 when v9(0) = '1' else v11;
    v13 <= k_as_1 & "0000";
    v14 <= f_zx(k_as_0, 15) + v13;
    v15 <= k_as(7 downto 0);
    v16 <= v15 & "0000";
    v17 <= f_zx(k_w, 13) + f_zx(v16, 13);
    v18 <= v17(11 downto 0);
    v19 <= k_ph(9 downto 0);
    v20 <= k_ph(10 downto 10);
    v21 <= not v20;
    v22 <= v19 xor (9 downto 0 => v21(0));
    v23 <= f_sqr(v22, 0, 3, 15);
    v24 <= f_sqr(v22, 4, 9, 12);
    v25 <= k_s2_1 & "00000000";
    v26 <= f_zx(k_s2_0, 20) + v25;
    v27 <= v26(19 downto 9);
    v28 <= i_slot_d5(1 downto 0);
    v29 <= v28(0 downto 0);
    v30 <= p_a4 when v29(0) = '1' else p_a3;
    v31 <= v28(1 downto 1);
    v32 <= v28(0 downto 0);
    v33 <= p_a2 when v32(0) = '1' else p_a1;
    v34 <= v30 when v31(0) = '1' else v33;
    v35 <= not k_s2;
    v36 <= k_am(3 downto 0);
    v37 <= f_row(v35, '0', v36, '0', 15);
    v38 <= k_am(7 downto 4);
    v39 <= f_row(v35, '0', v38, '0', 15);
    v40 <= k_am(10 downto 8);
    v41 <= f_row(v35, '0', v40, '0', 14);
    v42 <= k_z_1 & "0000";
    v43 <= f_zx(k_z_0, 19) + v42;
    v44 <= k_z_2_d1 & "00000000";
    v45 <= f_zx(k_z_s16, 22) + v44;
    v46 <= v45(21 downto 11);
    v47 <= "0";
    v48 <= v47 & k_z;
    v49 <= k_ph_d5(11 downto 11);
    v50 <= v48 xor (11 downto 0 => v49(0));
    v51 <= f_sx(k_zs, 13) + f_sx(k_zs_d1, 13);
    v52 <= p_a0 & "0";
    v53 <= f_zx(v52, 14) + f_sx(k_zz, 14);
    v54 <= v53(11 downto 0);
    v55 <= v54(11 downto 1);
    v56 <= k_th(10 downto 10);
    v57 <= k_th(9 downto 0);
    v58 <= k_late(12 downto 6);
    v59 <= v58(0 downto 0);
    v60 <= p_fl and v59;
    v61 <= v57 xor (9 downto 0 => v60(0));
    v62 <= v56 & v61;
    v63 <= "10100110011";
    v64 <= k_th(10 downto 10);
    v65 <= k_th(9 downto 9);
    v66 <= v64 xor v65;
    v67 <= v66 xor v60;
    v68 <= "11110100";
    v69 <= v63 when v67(0) = '1' else f_zx(v68, 11);
    v70 <= f_zx(v62, 12) - f_zx(v69, 12);
    v71 <= v70(10 downto 0);
    v72 <= "0";
    v73 <= k_dl(10 downto 10);
    v74 <= k_dl xor (10 downto 0 => v73(0));
    v75 <= v74(9 downto 0);
    v76 <= v75(9 downto 8);
    v77 <= "0" when v76 = 0 else "1";
    v78 <= (others => '0') when v72(0) = '1' else (others => '1') when v77(0) = '1' else f_zx(v75, 8);
    v79 <= k_th_d2(8 downto 1);
    v80 <= k_th_d2(9 downto 9);
    v81 <= v79 xor (7 downto 0 => v80(0));
    v82 <= p_k5a(3 downto 0);
    v83 <= f_row(k_fh, '0', v82, '0', 12);
    v84 <= p_k5a(4 downto 4);
    v85 <= f_row(k_fh, '0', v84, '0', 8);
    v86 <= k_late_d3(12 downto 6);
    v87 <= v86(3 downto 0);
    v88 <= f_row(p_pw, '0', v87, '0', 17);
    v89 <= v86(6 downto 4);
    v90 <= f_row(p_pw, '0', v89, '0', 16);
    v91 <= k_ks_1 & "0000";
    v92 <= f_zx(k_ks_0, 13) + f_zx(v91, 13);
    v93 <= v92(12 downto 6);
    v94 <= k_tn(15 downto 8);
    v95 <= v94(7 downto 1);
    v96 <= v94(7 downto 3);
    v97 <= f_zx(v95, 8) - f_zx(v96, 8);
    v98 <= k_xm_1 & "0000";
    v99 <= f_zx(k_xm_0, 20) + v98;
    v100 <= v99(19 downto 2);
    v101 <= f_sx(k_g1, 9) + f_zx(k_ks, 9);
    v102 <= k_xm(13 downto 0);
    v103 <= f_zx(v102, 15) + f_sx(p_xo, 15);
    v104 <= "100110";
    v105 <= k_g2 + f_zx(v104, 9);
    v106 <= v105(7 downto 0);
    v107 <= k_tn_d2(15 downto 8);
    v108 <= v107(3 downto 0);
    v109 <= f_row(p_pw, '0', v108, '0', 17);
    v110 <= v107(7 downto 4);
    v111 <= f_row(p_pw, '0', v110, '0', 17);
    v112 <= k_xi + f_sx(k_zz_d7, 15);
    v113 <= k_tn_d3(7 downto 0);
    v114 <= v113 & k_g3;
    v115 <= k_latex(12 downto 6);
    v116 <= i_half & v115;
    v117 <= k_latex(5 downto 0);
    v118 <= "1";
    v119 <= "1" when v117 = f_zx(v118, 6) else "0";
    v120 <= v119 and i_run_d19;
    v121 <= k_h_1 & "0000";
    v122 <= f_zx(k_h_0, 21) + v121;
    v123 <= v122(20 downto 11);
    v124 <= k_xi_d1(14 downto 2);
    v125 <= v124(11 downto 0);
    v126 <= k_th_d9(10 downto 10);
    v127 <= k_th_d9(9 downto 9);
    v128 <= v126 xor v127;
    v129 <= k_late_d9(12 downto 6);
    v130 <= v129(0 downto 0);
    v131 <= p_fl and v130;
    v132 <= v128 xor v131;
    v133 <= "0";
    v134 <= "0";
    v135 <= "0";
    v136 <= v125 & v132 & v133 & v134 & v135;
    v137 <= i_half & v115;
    v138 <= "11";
    v139 <= "1" when v117 = f_zx(v138, 6) else "0";
    v140 <= v139 and i_run_d19;
    v141 <= k_xs(10 downto 0);
    v142 <= k_ks_d4(6 downto 2);
    v143 <= v141 & v142;
    v144 <= i_half & v115;
    v145 <= "11";
    v146 <= "1" when v117 = f_zx(v145, 6) else "0";
    v147 <= v146 and i_run_d19;
    v148 <= k_xs - f_zx(k_h_d1, 15);
    v149 <= v148(14 downto 2);
    v150 <= k_xs + f_zx(k_h_d1, 15);
    v151 <= v150(14 downto 2);
    v152 <= f_zx(v115, 8);
    v153 <= "11";
    v154 <= "1" when v117 = f_zx(v153, 6) else "0";
    v155 <= v154 and i_run_d19;

    p_item : process(clk)
    begin
        if rising_edge(clk) then
            if o_pit = '1' then p_pit <= f_put(c_a, 6, 0); end if;
            if o_nit = '1' then p_nit <= f_put(c_a, 7, 0); end if;
            if o_w0 = '1' then p_w0 <= f_put(c_a(17 downto 4), 12, 0); end if;
            if o_w1 = '1' then p_w1 <= f_put(c_a(17 downto 4), 12, 0); end if;
            if o_w2 = '1' then p_w2 <= f_put(c_a(17 downto 4), 12, 0); end if;
            if o_w3 = '1' then p_w3 <= f_put(c_a(17 downto 4), 12, 0); end if;
            if o_a1 = '1' then p_a1 <= f_put(c_a, 11, 0); end if;
            if o_a2 = '1' then p_a2 <= f_put(c_a, 11, 0); end if;
            if o_a3 = '1' then p_a3 <= f_put(c_a, 11, 0); end if;
            if o_a4 = '1' then p_a4 <= f_put(c_a, 11, 0); end if;
            if o_a0 = '1' then p_a0 <= f_put(c_a(17 downto 4), 11, 0); end if;
            if o_fl = '1' then p_fl <= f_put(c_a, 1, 0); end if;
            if o_k5a = '1' then p_k5a <= f_put(c_a, 5, 0); end if;
            if o_pw = '1' then p_pw <= f_put(c_a, 13, 0); end if;
            if o_xo = '1' then p_xo <= f_put(c_a, 13, 0); end if;
            i_slot_d1 <= i_slot;
            i_slot_d2 <= i_slot_d1;
            i_slot_d3 <= i_slot_d2;
            i_slot_d4 <= i_slot_d3;
            i_slot_d5 <= i_slot_d4;
            i_item_d1 <= i_item;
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
            k_al <= v1;
            k_as_0 <= v3;
            k_as_1 <= v5;
            k_w <= v12;
            k_as <= v14;
            k_ph <= v18;
            k_ph_d1 <= k_ph;
            k_ph_d2 <= k_ph_d1;
            k_ph_d3 <= k_ph_d2;
            k_ph_d4 <= k_ph_d3;
            k_ph_d5 <= k_ph_d4;
            k_s2_0 <= v23;
            k_s2_1 <= v24;
            k_s2 <= v27;
            k_am <= v34;
            k_z_0 <= v37;
            k_z_1 <= v39;
            k_z_2 <= v41;
            k_z_2_d1 <= k_z_2;
            k_z_s16 <= v43;
            k_z <= v46;
            k_zs <= v50;
            k_zs_d1 <= k_zs;
            k_zz <= v51;
            k_zz_d1 <= k_zz;
            k_zz_d2 <= k_zz_d1;
            k_zz_d3 <= k_zz_d2;
            k_zz_d4 <= k_zz_d3;
            k_zz_d5 <= k_zz_d4;
            k_zz_d6 <= k_zz_d5;
            k_zz_d7 <= k_zz_d6;
            k_th <= v55;
            k_th_d1 <= k_th;
            k_th_d2 <= k_th_d1;
            k_th_d3 <= k_th_d2;
            k_th_d4 <= k_th_d3;
            k_th_d5 <= k_th_d4;
            k_th_d6 <= k_th_d5;
            k_th_d7 <= k_th_d6;
            k_th_d8 <= k_th_d7;
            k_th_d9 <= k_th_d8;
            k_late_r <= i_run_d11(0);
            if k_late_r = '0' then
                k_late <= (others => '0');
            elsif k_late(5 downto 0) = p_pit then
                k_late(5 downto 0) <= (others => '0');
                if ("00" & k_late(12 downto 6)) + 2 < ("00" & p_nit) then
                    k_late(12 downto 6) <= k_late(12 downto 6) + 2;
                else
                    k_late(12 downto 6) <= to_unsigned(0, 6) & (k_late(6 downto 6) + 1);
                end if;
            else
                k_late(5 downto 0) <= k_late(5 downto 0) + 1;
            end if;
            k_late_d1 <= k_late;
            k_late_d2 <= k_late_d1;
            k_late_d3 <= k_late_d2;
            k_late_d4 <= k_late_d3;
            k_late_d5 <= k_late_d4;
            k_late_d6 <= k_late_d5;
            k_late_d7 <= k_late_d6;
            k_late_d8 <= k_late_d7;
            k_late_d9 <= k_late_d8;
            k_dl <= v71;
            q_fh <= unsigned(C_fh(to_integer(v78)));
            k_fh <= q_fh;
            q_tn <= unsigned(C_tn(to_integer(v81)));
            k_tn <= q_tn;
            k_tn_d1 <= k_tn;
            k_tn_d2 <= k_tn_d1;
            k_tn_d3 <= k_tn_d2;
            k_ks_0 <= v83;
            k_ks_1 <= v85;
            k_xm_0 <= v88;
            k_xm_1 <= v90;
            k_ks <= v93;
            k_ks_d1 <= k_ks;
            k_ks_d2 <= k_ks_d1;
            k_ks_d3 <= k_ks_d2;
            k_ks_d4 <= k_ks_d3;
            k_g1 <= v97;
            k_xm <= v100;
            k_g2 <= v101;
            k_xi <= v103;
            k_xi_d1 <= k_xi;
            k_g3 <= v106;
            k_latex_r <= i_run_d18(0);
            if k_latex_r = '0' then
                k_latex <= (others => '0');
            elsif k_latex(5 downto 0) = p_pit then
                k_latex(5 downto 0) <= (others => '0');
                if ("00" & k_latex(12 downto 6)) + 2 < ("00" & p_nit) then
                    k_latex(12 downto 6) <= k_latex(12 downto 6) + 2;
                else
                    k_latex(12 downto 6) <= to_unsigned(0, 6) & (k_latex(6 downto 6) + 1);
                end if;
            else
                k_latex(5 downto 0) <= k_latex(5 downto 0) + 1;
            end if;
            k_h_0 <= v109;
            k_h_1 <= v111;
            k_xs <= v112;
            k_sg_wd <= v114;
            k_sg_wa <= v116;
            k_sg_we <= v120;
            k_h <= v123;
            k_h_d1 <= k_h;
            k_xi_wd <= v136;
            k_xi_wa <= v137;
            k_xi_we <= v140;
            k_xc_wd <= v143;
            k_xc_wa <= v144;
            k_xc_we <= v147;
            k_sx0 <= v149;
            k_sx1 <= v151;
            k_sid <= v152;
            k_go <= v155;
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
    w70 <= n_id(6 downto 0);
    w71 <= s_lp & w70;
    w72 <= n_id_d1(6 downto 0);
    w73 <= s_lp & w72;
    w74 <= n_xp & "00";
    w75 <= n_xc(15 downto 5);
    w76 <= w74 - f_zx(w75, 14);
    w77 <= w76(10 downto 0);
    w78 <= "0";
    w79 <= n_id_d2(7 downto 7);
    w80 <= n_xc(4 downto 0);
    w81 <= f_zx(w78, 5) when w79(0) = '1' else w80;
    w82 <= "1";
    w83 <= n_sg(14 downto 8);
    w84 <= w82 & w83;
    w85 <= w84(3 downto 0);
    w86 <= f_row(n_d, '1', w85, '0', 15);
    w87 <= w84(7 downto 4);
    w88 <= f_row(n_d, '1', w87, '0', 15);
    w89 <= n_o_1 & "0000";
    w90 <= f_sx(n_o_0, 19) + w89;
    w91 <= w90(18 downto 6);
    w92 <= n_id_d4(6 downto 0);
    w93 <= s_lp & w92;
    w94 <= n_o & "0";
    w95 <= n_sg_d2(15 downto 15);
    w96 <= w94 when w95(0) = '1' else f_sx(n_o, 14);
    w97 <= w96(12 downto 0);
    w98 <= n_xp_d4 & "000";
    w99 <= n_id_d6(7 downto 7);
    w100 <= n_xi(15 downto 4);
    w101 <= w100 & "000";
    w102 <= n_xi(3 downto 3);
    w103 <= n_of xor (12 downto 0 => w102(0));
    w104 <= f_sx(w101, 16) + f_sx(w103, 16);
    w105 <= f_sx(w98, 16) when w99(0) = '1' else w104;
    w106 <= not w99;
    w107 <= w102 and w106;
    w108 <= n_of(12 downto 12);
    w109 <= n_of xor (12 downto 0 => w108(0));
    w110 <= w109(11 downto 0);
    w111 <= w110(11 downto 3);
    w112 <= w111(3 downto 0);
    w113 <= f_row(p_iu, '0', w112, '0', 13);
    w114 <= w111(7 downto 4);
    w115 <= f_row(p_iu, '0', w114, '0', 13);
    w116 <= w111(8 downto 8);
    w117 <= f_row(p_iu, '0', w116, '0', 10);
    w118 <= s_wm1 & "000";
    w119 <= n_pl(15 downto 15);
    w120 <= not w119;
    w121 <= n_pl xor (15 downto 0 => w120(0));
    w122 <= n_pl(15 downto 15);
    w123 <= not w122;
    w124 <= (f_zx(w118, 17) & "1") + (f_sx(w121, 17) & w123);
    w125 <= w124(17 downto 1);
    w126 <= n_um_1 & "0000";
    w127 <= f_zx(n_um_0, 17) + w126;
    w128 <= s_wm1 & "000";
    w129 <= n_fo_d(14 downto 0);
    w130 <= w129(14 downto 14);
    w131 <= not w130;
    w132 <= w129 xor (14 downto 0 => w131(0));
    w133 <= w129(14 downto 14);
    w134 <= not w133;
    w135 <= (f_zx(w128, 16) & "1") + (f_sx(w132, 16) & w134);
    w136 <= w135(16 downto 1);
    w137 <= w136(13 downto 0);
    w138 <= n_um_2_d1 & "00000000";
    w139 <= f_zx(n_um_s71, 18) + w138;
    w140 <= w139(17 downto 6);
    w141 <= n_fo_r(13 downto 3);
    w142 <= w141(10 downto 1);
    w143 <= w141(0 downto 0);
    w144 <= f_zx(w142, 11) + f_zx(w143, 11);
    w145 <= w144(9 downto 0);
    w146 <= w141(10 downto 1);
    w147 <= n_fo_r(2 downto 0);
    w148 <= w141(0 downto 0);
    w149 <= w147 xor (2 downto 0 => w148(0));
    w150 <= "1";
    w151 <= w149 & w150;
    w152 <= n_fo_r(13 downto 1);
    w153 <= n_fo_r when s_sdv(0) = '1' else f_zx(w152, 14);
    w154 <= "1100";
    w155 <= "1010";
    w156 <= w154 when s_sdv(0) = '1' else w155;
    w157 <= f_zx(w153, 15) + f_zx(w156, 15);
    w158 <= w157(12 downto 0);
    w159 <= "0";
    w160 <= n_um(11 downto 5);
    w161 <= "0" when w160 = 0 else "1";
    w162 <= (others => '0') when w159(0) = '1' else (others => '1') when w161(0) = '1' else f_zx(n_um, 5);
    w163 <= n_lc_t(12 downto 4);
    w164 <= w163(8 downto 1);
    w165 <= w163(0 downto 0);
    w166 <= f_zx(w164, 9) + f_zx(w165, 9);
    w167 <= w166(7 downto 0);
    w168 <= w163(8 downto 1);
    w169 <= n_lc_t(3 downto 0);
    w170 <= w163(0 downto 0);
    w171 <= w169 xor (3 downto 0 => w170(0));
    w172 <= "1";
    w173 <= w171 & w172;
    with n_u select w174 <= "0000" when "00000", "0000" when "00001", "0000" when "00010", "0000" when "00011", "0000" when "00100", "0000" when "00101", "0000" when "00110", "0000" when "00111", "0001" when "01000", "0001" when "01001", "0001" when "01010", "0001" when "01011", "0001" when "01100", "0001" when "01101", "0010" when "01110", "0010" when "01111", "0010" when "10000", "0011" when "10001", "0011" when "10010", "0011" when "10011", "0100" when "10100", "0100" when "10101", "0101" when "10110", "0101" when "10111", "0110" when "11000", "0110" when "11001", "0111" when "11010", "1000" when "11011", "1001" when "11100", "1010" when "11101", "1011" when "11110", "1101" when "11111", (others => '0') when others;
    a_l0 <= n_lye;
    a_l1 <= n_lyo;
    w175 <= n_sg_d8(7 downto 0);
    w176 <= f_row(w175, '0', n_ed, '0', 12);
    w177 <= f_zx(n_lyq1, 9) - f_zx(n_lyq0, 9);
    a_k0 <= n_lce;
    w178 <= n_xo(0 downto 0);
    a_k1 <= n_lco;
    w179 <= n_xox(0 downto 0);
    w180 <= n_sg_d9(7 downto 0);
    w181 <= n_ge_0(11 downto 6);
    w182 <= f_zx(w180, 9) - f_zx(w181, 9);
    w183 <= n_lyf_d3(1 downto 0);
    w184 <= f_row(n_ly_d, '1', w183, '0', 11);
    w185 <= n_lyf_d3(3 downto 2);
    w186 <= f_row(n_ly_d, '1', w185, '0', 11);
    w187 <= f_sx(n_lc1, 9) - f_sx(n_lc0, 9);
    w188 <= n_id_d13(7 downto 7);
    w189 <= f_zx(p_g0, 9) when w188(0) = '1' else n_gd;
    w190 <= w189(7 downto 0);
    w191 <= n_ly_m_1 & "00";
    w192 <= f_sx(n_ly_m_0, 13) + w191;
    w193 <= w192(12 downto 4);
    w194 <= n_lcf_d3(2 downto 0);
    w195 <= f_row(n_lc_d, '1', w194, '0', 12);
    w196 <= n_lcf_d3(4 downto 3);
    w197 <= f_row(n_lc_d, '1', w196, '0', 11);
    w198 <= f_zx(n_lyq0_d3, 10) + f_sx(n_ly_m, 10);
    w199 <= w198(7 downto 0);
    w200 <= n_lc_m_1 & "000";
    w201 <= f_sx(n_lc_m_0, 14) + w200;
    w202 <= w201(13 downto 5);
    w203 <= f_sx(n_lc0_d3, 10) + f_sx(n_lc_m, 10);
    w204 <= w203(7 downto 0);
    w205 <= not n_ly;
    w206 <= n_ly(7 downto 3);
    w207 <= f_zx(n_ly, 9) + f_zx(w206, 9);
    w208 <= w207 + f_zx(p_lo, 9);
    w209 <= f_zx(w205, 9) when p_bn(0) = '1' else w208;
    w210 <= p_hy(3 downto 0);
    w211 <= f_row(n_l, '0', w210, '0', 13);
    w212 <= p_hy(7 downto 4);
    w213 <= f_row(n_l, '0', w212, '0', 13);
    w214 <= not n_lc;
    w215 <= w214 when p_bn(0) = '1' else n_lc;
    w216 <= f_zx(n_l, 10) when p_bf(0) = '1' else f_sx(w215, 10);
    w217 <= n_lyx_1 & "0000";
    w218 <= f_zx(n_lyx_0, 17) + w217;
    w219 <= w218(16 downto 7);
    w220 <= n_xoxx(0 downto 0);
    w221 <= p_hb when w220(0) = '1' else p_hr;
    w222 <= w221(3 downto 0);
    w223 <= f_row(n_ca, '1', w222, '0', 14);
    w224 <= w221(7 downto 4);
    w225 <= f_row(n_ca, '1', w224, '1', 13);
    w226 <= "0";
    w227 <= n_lyx when n_ba_d12(0) = '1' else f_zx(n_ly_d3, 10);
    w228 <= w227(9 downto 8);
    w229 <= "0" when w228 = 0 else "1";
    w230 <= (others => '0') when w226(0) = '1' else (others => '1') when w229(0) = '1' else f_zx(w227, 8);
    w231 <= n_lc2_1 & "0000";
    w232 <= f_sx(n_lc2_0, 17) + w231;
    w233 <= w232(16 downto 7);
    w234 <= n_lc2 when n_ba_d13(0) = '1' else f_sx(n_lc_d3, 10);
    w235 <= "0" when w234(9 downto 7) = 0 or w234(9 downto 7) = 7 else "1";
    w236 <= f_sx(w234, 8) when w235 = "0" else w234(9) & (6 downto 0 => not w234(9));
    w237 <= n_gn_d6(3 downto 0);
    w238 <= f_row(n_yb, '0', w237, '0', 12);
    w239 <= n_gn_d6(7 downto 4);
    w240 <= f_row(n_yb, '0', w239, '0', 12);
    w241 <= n_yg_1 & "0000";
    w242 <= f_zx(n_yg_0, 16) + w241;
    w243 <= w242(15 downto 7);
    w244 <= n_gn_d7(7 downto 1);
    w245 <= w244(3 downto 0);
    w246 <= f_row(n_cb, '1', w245, '0', 12);
    w247 <= w244(6 downto 4);
    w248 <= f_row(n_cb, '1', w247, '0', 11);
    w249 <= "0";
    w250 <= n_hn_d19 & "00";
    w251 <= f_zx(n_yg, 10) + f_zx(w250, 10);
    w252 <= w251(9 downto 8);
    w253 <= "0" when w252 = 0 else "1";
    w254 <= (others => '0') when w249(0) = '1' else (others => '1') when w253(0) = '1' else f_zx(w251, 8);
    w255 <= n_cg_1 & "0000";
    w256 <= f_sx(n_cg_0, 15) + w255;
    w257 <= w256(14 downto 6);
    w258 <= "0" when n_cg(8 downto 7) = 0 or n_cg(8 downto 7) = 3 else "1";
    w259 <= f_sx(n_cg, 8) when w258 = "0" else n_cg(8) & (6 downto 0 => not n_cg(8));
    w260 <= f_zx(n_yo_d2, 9) + f_zx(n_yo_d4, 9);
    w261 <= f_sx(n_co, 9) + f_sx(n_co_d4, 9);
    w262 <= n_yo_d4 & "0";
    w263 <= f_zx(n_z_a, 10) + f_zx(w262, 10);
    w264 <= n_co_d3 & "0";
    w265 <= f_sx(n_z_ca, 10) + f_sx(w264, 10);
    w266 <= w265(9 downto 2);
    w267 <= n_z_s & "0";
    w268 <= f_zx(w267, 12) + f_zx(n_z_s, 12);
    w269 <= n_z_s(9 downto 1);
    w270 <= n_z_3 & "0";
    w271 <= w270 + f_zx(n_z_0, 13);
    w272 <= "1000000000";
    w273 <= w271 + f_zx(w272, 13);
    w274 <= w273(12 downto 3);
    w275 <= (0 => p_av(35));
    w276 <= not s_l0;
    w277 <= w275 and w276;
    w278 <= "1000000";
    w279 <= w274 when w277(0) = '1' else f_zx(w278, 10);
    w280 <= n_xoxxx(0 downto 0);
    w281 <= n_z_c_d2 when w280(0) = '1' else n_z_c_d1;
    w282 <= w281(7 downto 7);
    w283 <= not w282;
    w284 <= w281(6 downto 0);
    w285 <= "0";
    w286 <= "0";
    w287 <= w283 & w284 & w285 & w286;
    w288 <= "1000000000";
    w289 <= w287 when w277(0) = '1' else w288;
    w290 <= n_z_c_d1 when w280(0) = '1' else n_z_c;
    w291 <= w290(7 downto 7);
    w292 <= not w291;
    w293 <= w290(6 downto 0);
    w294 <= "0";
    w295 <= "0";
    w296 <= w292 & w293 & w294 & w295;
    w297 <= "1000000000";
    w298 <= w296 when w277(0) = '1' else w297;

    p_pipe : process(clk)
    begin
        if rising_edge(clk) then
            if o_sh = '1' then p_sh <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_sy = '1' then p_sy <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_cam = '1' then p_cam <= f_put(c_a, 5, 0); end if;
            if o_bn = '1' then p_bn <= f_put(c_a, 1, 0); end if;
            if o_bf = '1' then p_bf <= f_put(c_a, 1, 0); end if;
            if o_lo = '1' then p_lo <= f_put(c_a, 5, 0); end if;
            if o_hy = '1' then p_hy <= f_put(c_a, 8, 0); end if;
            if o_hb = '1' then p_hb <= f_put(c_a, 8, 0); end if;
            if o_hr = '1' then p_hr <= f_put(c_a, 8, 0); end if;
            if o_iu = '1' then p_iu <= f_put(c_a, 10, 0); end if;
            if o_g0 = '1' then p_g0 <= f_put(c_a, 7, 0); end if;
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
            n_id_d12 <= n_id_d11;
            n_id_d13 <= n_id_d12;
            if k_xc_we(0) = '1' then r_xc(to_integer(k_xc_wa)) <= std_logic_vector(k_xc_wd); end if;
            q_xc <= unsigned(r_xc(to_integer(w71)));
            n_xc <= q_xc;
            if p_ax(8) = '1' then n_xp <= n_xp + 1; else n_xp <= (0 => '0', others => '1'); end if;
            n_xp_d1 <= n_xp;
            n_xp_d2 <= n_xp_d1;
            n_xp_d3 <= n_xp_d2;
            n_xp_d4 <= n_xp_d3;
            if k_sg_we(0) = '1' then r_sg(to_integer(k_sg_wa)) <= std_logic_vector(k_sg_wd); end if;
            q_sg <= unsigned(r_sg(to_integer(w73)));
            n_sg <= q_sg;
            n_sg_d1 <= n_sg;
            n_sg_d2 <= n_sg_d1;
            n_sg_d3 <= n_sg_d2;
            n_sg_d4 <= n_sg_d3;
            n_sg_d5 <= n_sg_d4;
            n_sg_d6 <= n_sg_d5;
            n_sg_d7 <= n_sg_d6;
            n_sg_d8 <= n_sg_d7;
            n_sg_d9 <= n_sg_d8;
            n_d <= w77;
            n_hn <= w81;
            n_hn_d1 <= n_hn;
            n_hn_d2 <= n_hn_d1;
            n_hn_d3 <= n_hn_d2;
            n_hn_d4 <= n_hn_d3;
            n_hn_d5 <= n_hn_d4;
            n_hn_d6 <= n_hn_d5;
            n_hn_d7 <= n_hn_d6;
            n_hn_d8 <= n_hn_d7;
            n_hn_d9 <= n_hn_d8;
            n_hn_d10 <= n_hn_d9;
            n_hn_d11 <= n_hn_d10;
            n_hn_d12 <= n_hn_d11;
            n_hn_d13 <= n_hn_d12;
            n_hn_d14 <= n_hn_d13;
            n_hn_d15 <= n_hn_d14;
            n_hn_d16 <= n_hn_d15;
            n_hn_d17 <= n_hn_d16;
            n_hn_d18 <= n_hn_d17;
            n_hn_d19 <= n_hn_d18;
            n_o_0 <= w86;
            n_o_1 <= w88;
            n_o <= w91;
            if k_xi_we(0) = '1' then r_xi(to_integer(k_xi_wa)) <= std_logic_vector(k_xi_wd); end if;
            q_xi <= unsigned(r_xi(to_integer(w93)));
            n_xi <= q_xi;
            n_of <= w97;
            n_pl <= w105;
            n_ba <= w107;
            n_ba_d1 <= n_ba;
            n_ba_d2 <= n_ba_d1;
            n_ba_d3 <= n_ba_d2;
            n_ba_d4 <= n_ba_d3;
            n_ba_d5 <= n_ba_d4;
            n_ba_d6 <= n_ba_d5;
            n_ba_d7 <= n_ba_d6;
            n_ba_d8 <= n_ba_d7;
            n_ba_d9 <= n_ba_d8;
            n_ba_d10 <= n_ba_d9;
            n_ba_d11 <= n_ba_d10;
            n_ba_d12 <= n_ba_d11;
            n_ba_d13 <= n_ba_d12;
            n_um_0 <= w113;
            n_um_1 <= w115;
            n_um_2 <= w117;
            n_um_2_d1 <= n_um_2;
            n_fo_d <= w125;
            n_um_s71 <= w127;
            n_fo_r <= w137;
            n_um <= w140;
            n_lye <= w145;
            n_lyo <= w146;
            n_lyf <= w151;
            n_lyf_d1 <= n_lyf;
            n_lyf_d2 <= n_lyf_d1;
            n_lyf_d3 <= n_lyf_d2;
            n_lc_t <= w158;
            n_u <= w162;
            n_lce <= w167;
            n_lco <= w168;
            n_lcf <= w173;
            n_lcf_d1 <= n_lcf;
            n_lcf_d2 <= n_lcf_d1;
            n_lcf_d3 <= n_lcf_d2;
            n_ed <= w174;
            n_lyq0 <= unsigned(q_l0);
            n_lyq0_d1 <= n_lyq0;
            n_lyq0_d2 <= n_lyq0_d1;
            n_lyq0_d3 <= n_lyq0_d2;
            n_lyq1 <= unsigned(q_l1);
            if p_ax(18) = '1' then
                n_xo <= n_xo + 1;
            else
                n_xo <= to_unsigned(2, 2);
            end if;
            if p_ax(18) = '1' then
                n_xox <= n_xox + 1;
            else
                n_xox <= to_unsigned(2, 2);
            end if;
            n_ge_0 <= w176;
            n_ly_d <= w177;
            if w178(0) = '1' then n_lc0 <= unsigned(q_k0(7 downto 0)); elsif w178(0) = '0' then n_lc0 <= unsigned(q_k0(15 downto 8)); end if;
            n_lc0_d1 <= n_lc0;
            n_lc0_d2 <= n_lc0_d1;
            n_lc0_d3 <= n_lc0_d2;
            if w179(0) = '1' then n_lc1 <= unsigned(q_k1(7 downto 0)); elsif w179(0) = '0' then n_lc1 <= unsigned(q_k1(15 downto 8)); end if;
            n_gd <= w182;
            n_ly_m_0 <= w184;
            n_ly_m_1 <= w186;
            n_lc_d <= w187;
            n_gn <= w190;
            n_gn_d1 <= n_gn;
            n_gn_d2 <= n_gn_d1;
            n_gn_d3 <= n_gn_d2;
            n_gn_d4 <= n_gn_d3;
            n_gn_d5 <= n_gn_d4;
            n_gn_d6 <= n_gn_d5;
            n_gn_d7 <= n_gn_d6;
            n_ly_m <= w193;
            n_lc_m_0 <= w195;
            n_lc_m_1 <= w197;
            n_ly <= w199;
            n_ly_d1 <= n_ly;
            n_ly_d2 <= n_ly_d1;
            n_ly_d3 <= n_ly_d2;
            n_lc_m <= w202;
            n_lc <= w204;
            n_lc_d1 <= n_lc;
            n_lc_d2 <= n_lc_d1;
            n_lc_d3 <= n_lc_d2;
            n_l <= w209;
            n_lyx_0 <= w211;
            n_lyx_1 <= w213;
            n_ca <= w216;
            if p_ax(24) = '1' then
                n_xoxx <= n_xoxx + 1;
            else
                n_xoxx <= to_unsigned(2, 2);
            end if;
            n_lyx <= w219;
            n_lc2_0 <= w223;
            n_lc2_1 <= w225;
            n_yb <= w230;
            n_lc2 <= w233;
            n_cb <= w236;
            n_yg_0 <= w238;
            n_yg_1 <= w240;
            n_yg <= w243;
            n_cg_0 <= w246;
            n_cg_1 <= w248;
            n_yo <= w254;
            n_yo_d1 <= n_yo;
            n_yo_d2 <= n_yo_d1;
            n_yo_d3 <= n_yo_d2;
            n_yo_d4 <= n_yo_d3;
            n_cg <= w257;
            n_co <= w259;
            n_co_d1 <= n_co;
            n_co_d2 <= n_co_d1;
            n_co_d3 <= n_co_d2;
            n_co_d4 <= n_co_d3;
            n_z_a <= w260;
            n_z_ca <= w261;
            n_z_s <= w263;
            n_z_c <= w266;
            n_z_c_d1 <= n_z_c;
            n_z_c_d2 <= n_z_c_d1;
            n_z_3 <= w268;
            n_z_0 <= w269;
            if p_ax(35) = '1' then
                n_xoxxx <= n_xoxxx + 1;
            else
                n_xoxxx <= to_unsigned(2, 2);
            end if;
            n_oy <= w279;
            n_ou <= w289;
            n_ov <= w298;
        end if;
    end process;

    data_out.y       <= std_logic_vector(n_oy);
    data_out.u       <= std_logic_vector(n_ou);
    data_out.v       <= std_logic_vector(n_ov);
    data_out.avid    <= p_av(C_T);
    data_out.field_n <= s_syo(2);
    data_out.vsync_n <= s_syo(1);
    data_out.hsync_n <= s_syo(0);

end architecture streamer;
