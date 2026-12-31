-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Propeller
-- Author:              czartroniks
--
-- A slow camera films a picture that swings on a pivot. It reads one line after the other, and by the time it gets to the next line the picture has
-- turned on: every line shows it at another angle. The three colours are read one after the other as well, so their edges come apart.
--
-- Engine:
--   picture   stored whole at 128 x 128 points (4 bits, sharpened, dithered; colour 64 x 32), read anywhere, straight lines in between
--   turning   one unit for everything: four products give the place of a point in the turned picture. It works on four pixels in turn: brightness, Cr,
--             brightness, Cb. Sines and cosines of a line come from the processor
--   sideways  read column by column the angle changes along the line: its phase from a counter, a parabola for the swing, sine and cosine from two tables
--
-- Latency: 60 clocks in every mode. processing_delay_clks = 60.
--
-- Controls:
--   registers_in(0)     K1  Colour Lag    how far the colours are read after one another
--   registers_in(1)     K2  Speed         how fast the picture swings
--   registers_in(2)     K3  Centre        the pivot, from the left to the right
--   registers_in(3)     K4  Zoom          from far to near
--   registers_in(4)     K5  Scan Lines    the lines the camera reads, thin to coarse; their thickness is the brightness
--   registers_in(5)     K6  Camera        strength of the camera over the printed test sheet
--   registers_in(6)(0)  S7  Motion        Swing / Spin: the picture swings to and fro, or spins right round
--   registers_in(6)(1)  S8  Read          Downwards / Sideways: the camera reads line by line, or column by column
--   registers_in(6)(2)  S9  Order         Through / Bow Tie: from one side to the other, or from both ends to the middle
--   registers_in(6)(3)  S10 Blades        Smooth / Eighteen: the angle changes with every line, or in eighteen steps
--   registers_in(6)(4)  S11 Source        Video / Osc: the test sheet alone
--   registers_in(7)     P12 Swing         from a loose tripod to a propeller: how far it turns, and how much of it while one picture is read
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

architecture propeller of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 60;
    constant C_T  : natural := 56;    -- the pipeline's last clock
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
    --| ust = [1092, 1092, 1638, 2913, 2913, 2913, 2913]
    --| NY = [23, 12, 16, 11, 5, 13, 6]
    --| NX = [23, 23, 16, 12, 12, 12, 12]
    --| us = ust[i]
    --| g1 = g1 + ((k1 - g1) >> 2)
    --| g3 = g3 + ((k3 - g3) >> 2)
    --| g4 = g4 + ((k4 - g4) >> 2)
    --| g5 = g5 + ((k5 - g5) >> 2)
    --| g12 = g12 + ((p12 - g12) >> 2)
    --| r = ((k2 * k2) * 0.0531 + 70) * fs
    --| tq = raw(tq + r)
    --| ta = raw(ta + r * 1.143)
    --| tz = raw(tz + r * 0.381)
    --| zm = 25395 - g4 * 0.515
    --| zm = zm + (zm * ((g12 * 0.16) * sin(tz)))
    --| # the swing (32768 = half a turn), how much of it a picture takes, the colours' distance
    --| an = g12 * 0.748 + 469
    --| am = an
    --| kl = g12 * 0.3169
    --| q0 = tq - g12 * 0.66846
    --| q = tq
    --| kk = g12 * 0.3342
    --| dq = (g1 * g1) * 0.2801
    --| m1 = k1 - 650
    --| one = 0
    --| if m1 < 0:
    --|     one = 1
    --| if s7 < 0:
    --|     kl = g12 * 0.6655
    --|     q0 = raw(ta - g12 * 0.70188 - g12 * 0.70188)
    --|     q = ta
    --|     kk = g12 * 0.7018
    --|     dq = (g1 * g1) * 0.1751
    --| fl = q
    --| fa = q + dq
    --| fb = q - dq
    --| kw = kk
    --| # the scan lines: a whole number of the screen's lines (sideways: columns) each, 6 to 23 at 1080p
    --| n = NY[i]
    --| if s8 < 0:
    --|     n = NX[i]
    --| n = max(n >> 2, 3) + ((n * 0.78) * g5)
    --| q = 0
    --| t = 1
    --| j = 15
    --| while j > 0:
    --|     q = q + q
    --|     t = t + t - n
    --|     if t >= 0:
    --|         q = q + 1
    --|     else:
    --|         t = t + n
    --|     j = j - 1
    --| dph = q + q
    --| kx = g3 * 0.1406 + 1792
    --| yk = zm * 0.26667
    --| i = tc - 3
    --| if i >= 0:
    --|     kx = g3 * 0.1875 + 1024
    --|     yk = zm * 0.35556
    --| cu = kx - 32
    --| x_0 = 0 - ((kx + 6) * zm << 1)
    --| x_s = us * zm << 1
    --| w_0 = 0
    --| w_s = us * 0.03114
    --| m = min(g5 * 1.4, 32767)
    --| a0 = 31 - (m >> 10)
    --| gm = 16384 + m * 0.09
    --| ks = min(g1 * 3, 24000)
    --| gp = g12 * 0.12
    --| spin = 0
    --| if s7 < 0:
    --|     spin = 1
    --| side = 0
    --| if s8 < 0:
    --|     side = 1
    --| tie = 0
    --| if s9 < 0:
    --|     tie = 1
    --| steps = 0
    --| if s10 < 0:
    --|     steps = 1
    --| BL = [-16320, -14400, -12480, -10560, -8640, -6720, -4800, -2880, -960, 960, 2880, 4800, 6720, 8640, 10560, 12480, 14400, 16320]
    --| y = (lp >> 3) - 17280
    --| dy = lp >> 2
    --| ln_s = 0
    --| if s8 < 0:
    --|     ln_s = dph
    --|     dph = 0
    --| ph = dph
    --| odd = 0
    --| sn = 0
    --| # four passes for the first line before the picture starts: the colours' angles are worked out by turns
    --| pr = 4
    --| while True:
    --|     y2 = y
    --|     gl = gm
    --|     if s9 < 0:
    --|         y2 = 17280 - abs(y) - abs(y)
    --|     if s10 < 0:
    --|         e = (y2 >> 1) + 8640
    --|         k = e * 0.00103760
    --|         y2 = BL[k]
    --|         e = e - (y2 >> 1) - 8160
    --|         if min(e, 960 - e) < 67:
    --|             if s8 >= 0:
    --|                 gl = gl * 0.62
    --|     q = raw(q0 - ((y2 * kl) << 2))
    --|     if s8 >= 0:
    --|         p = q
    --|         if s7 >= 0:
    --|             sn = sin(q)
    --|             p = an * sn
    --|         s1 = sin(p)
    --|         c1 = sin(raw(p + 16384))
    --|         if m1 >= 0:
    --|             # the colours' angles take two lines each, by turns
    --|             if odd < 0:
    --|                 c2 = sin(raw(p2 + 16384))
    --|             else:
    --|                 dq = 0 - dq
    --|                 p2 = raw(q + dq)
    --|                 if s7 >= 0:
    --|                     p2 = an * sin(p2)
    --|                 s2 = sin(p2)
    --|     gl = gl + gl * (gp * sn)
    --|     yv = y * yk
    --|     sqv = y * y + x0 + srt
    --|     if pr <= 0:
    --|         wait()
    --|     cl = c1
    --|     sl = s1
    --|     if odd < 0:
    --|         if dq < 0:
    --|             cb = c2
    --|             sb = s2
    --|         else:
    --|             ca = c2
    --|             sa = s2
    --|     ys = yv
    --|     g = gl
    --|     gc = min(gl + gl * ks, 32400)
    --|     ln_0 = ph
    --|     sy = y
    --|     sh = y + sht
    --|     sq = sqv
    --|     odd = 0 - 1 - odd
    --|     if pr > 0:
    --|         pr = pr - 1
    --|     else:
    --|         y = y + dy
    --|         ph = raw(ph + dph)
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
        x"080D", x"82BF", x"8803", x"06D8", x"82C7", x"06D0", x"82CF", x"025E",  -- 000
        x"880A", x"080C", x"D010", x"0805", x"425F", x"1260", x"4261", x"880A",  -- 008
        x"0807", x"4262", x"82D7", x"02DF", x"32D7", x"82DF", x"0807", x"4263",  -- 016
        x"82D7", x"02FF", x"32D7", x"82FF", x"02BF", x"8803", x"06C8", x"82FE",  -- 024
        x"0800", x"32FD", x"4264", x"12FD", x"82FD", x"0802", x"32FC", x"4264",  -- 032
        x"12FC", x"82FC", x"0803", x"32FB", x"4264", x"12FB", x"82FB", x"0804",  -- 040
        x"32FA", x"4264", x"12FA", x"82FA", x"0806", x"32F9", x"4264", x"12F9",  -- 048
        x"82F9", x"0801", x"4801", x"4265", x"1266", x"4807", x"82F8", x"02F7",  -- 056
        x"12F8", x"82D7", x"02D7", x"82F7", x"02F8", x"4267", x"12F8", x"12F6",  -- 064
        x"82D7", x"02D7", x"82F6", x"02F8", x"4268", x"12F5", x"82D7", x"02D7",  -- 072
        x"82F5", x"02FB", x"4269", x"82D7", x"026A", x"32D7", x"82F4", x"02F5",  -- 080
        x"82F3", x"026B", x"8234", x"C216", x"82D7", x"02F9", x"426C", x"42D7",  -- 088
        x"42F4", x"12F4", x"82F4", x"02F9", x"426D", x"126E", x"82F2", x"8884",  -- 096
        x"02F9", x"426F", x"8235", x"02F9", x"4270", x"82D7", x"02F7", x"32D7",  -- 104
        x"8236", x"02F7", x"8237", x"02F9", x"4271", x"8238", x"02FD", x"42FD",  -- 112
        x"4272", x"8239", x"0800", x"3273", x"823A", x"025E", x"8811", x"023A",  -- 120
        x"E083", x"0274", x"8811", x"0808", x"E09D", x"02F9", x"4275", x"8235",  -- 128
        x"02F9", x"4276", x"82D7", x"02F9", x"4276", x"823B", x"02F6", x"323B",  -- 136
        x"32D7", x"823C", x"023C", x"8236", x"02F6", x"8237", x"02F9", x"4277",  -- 144
        x"8238", x"02FD", x"42FD", x"4278", x"8239", x"0237", x"8901", x"1239",  -- 152
        x"8830", x"0237", x"3239", x"8848", x"0238", x"8882", x"02BF", x"8803",  -- 160
        x"06C0", x"823D", x"0809", x"E0AE", x"06B8", x"823D", x"023D", x"4279",  -- 168
        x"42FA", x"82D7", x"023D", x"4264", x"327A", x"E0B7", x"025E", x"127A",  -- 176
        x"12D7", x"823D", x"025E", x"8237", x"0274", x"823E", x"027B", x"823F",  -- 184
        x"025E", x"323F", x"E0D6", x"0237", x"1237", x"8237", x"023E", x"123E",  -- 192
        x"323D", x"823E", x"D0CF", x"0237", x"1274", x"8237", x"C0D2", x"023E",  -- 200
        x"123D", x"823E", x"023F", x"3274", x"823F", x"C0C0", x"0237", x"1237",  -- 208
        x"8240", x"02FC", x"427C", x"127D", x"8241", x"02F4", x"427E", x"8242",  -- 216
        x"080D", x"327A", x"82BF", x"D0EB", x"02FC", x"427F", x"1280", x"8241",  -- 224
        x"02F4", x"4281", x"8242", x"0241", x"3261", x"8904", x"0241", x"1282",  -- 232
        x"42F4", x"1810", x"82D7", x"025E", x"32D7", x"8902", x"02FE", x"42F4",  -- 240
        x"1810", x"8850", x"025E", x"8828", x"02FE", x"4283", x"8844", x"02FA",  -- 248
        x"4284", x"12FA", x"3285", x"D105", x"025E", x"1285", x"8243", x"4261",  -- 256
        x"82D7", x"0286", x"32D7", x"8910", x"0243", x"4287", x"125F", x"8244",  -- 264
        x"02FD", x"425F", x"12FD", x"1810", x"3288", x"D117", x"025E", x"1288",  -- 272
        x"8245", x"02F9", x"4289", x"8246", x"025E", x"8818", x"0808", x"E122",  -- 280
        x"0274", x"8818", x"025E", x"8824", x"0809", x"E128", x"0274", x"8824",  -- 288
        x"025E", x"8842", x"080A", x"E12E", x"0274", x"8842", x"025E", x"8881",  -- 296
        x"080B", x"E134", x"0274", x"8881", x"02C7", x"428A", x"328B", x"8247",  -- 304
        x"02C7", x"4264", x"8248", x"025E", x"88A0", x"0809", x"E143", x"0240",  -- 312
        x"88A0", x"025E", x"8240", x"0240", x"8249", x"025E", x"824A", x"824B",  -- 320
        x"028C", x"824C", x"0247", x"824D", x"0244", x"824E", x"080A", x"E160",  -- 328
        x"0247", x"E155", x"82D7", x"025E", x"32D7", x"823B", x"0247", x"E15B",  -- 336
        x"823C", x"025E", x"323C", x"824F", x"028B", x"324F", x"323B", x"824D",  -- 344
        x"080B", x"E180", x"024D", x"425F", x"128D", x"8250", x"428E", x"8251",  -- 352
        x"8803", x"06E0", x"824D", x"425F", x"82D7", x"0250", x"32D7", x"328F",  -- 360
        x"8250", x"0290", x"3250", x"82D7", x"0250", x"32D7", x"D178", x"025E",  -- 368
        x"12D7", x"3291", x"E180", x"0809", x"D180", x"024E", x"4292", x"824E",  -- 376
        x"024D", x"4235", x"1810", x"1810", x"82D7", x"0236", x"32D7", x"823B",  -- 384
        x"023B", x"8237", x"0809", x"D1CD", x"0237", x"8252", x"0808", x"D199",  -- 392
        x"0237", x"82F3", x"0293", x"8234", x"C216", x"824B", x"02F2", x"424B",  -- 400
        x"8252", x"0252", x"82F3", x"0294", x"8234", x"C216", x"8253", x"0252",  -- 408
        x"125F", x"82D7", x"02D7", x"82F3", x"0295", x"8234", x"C216", x"8254",  -- 416
        x"023A", x"D1CD", x"024A", x"E1B6", x"0255", x"125F", x"82D7", x"02D7",  -- 424
        x"82F3", x"0296", x"8234", x"C216", x"8256", x"C1CD", x"025E", x"3239",  -- 432
        x"8239", x"0237", x"1239", x"82D7", x"02D7", x"8255", x"0808", x"D1C7",  -- 440
        x"0255", x"82F3", x"0297", x"8234", x"C216", x"42F2", x"8255", x"0255",  -- 448
        x"82F3", x"0298", x"8234", x"C216", x"8257", x"0246", x"424B", x"424E",  -- 456
        x"124E", x"824E", x"0247", x"4242", x"8258", x"0247", x"4247", x"12CF",  -- 464
        x"12FF", x"8259", x"025E", x"324C", x"D1DE", x"A000", x"0254", x"880C",  -- 472
        x"0253", x"8814", x"024A", x"E1EF", x"0239", x"E1EB", x"0256", x"8821",  -- 480
        x"0257", x"8841", x"C1EF", x"0256", x"8812", x"0257", x"8822", x"0258",  -- 488
        x"8888", x"024E", x"8860", x"4245", x"124E", x"3299", x"D1F8", x"025E",  -- 496
        x"1299", x"8890", x"0249", x"8908", x"0247", x"8806", x"12DF", x"8805",  -- 504
        x"0259", x"8809", x"029A", x"324A", x"824A", x"025E", x"324C", x"E20C",  -- 512
        x"024C", x"3274", x"824C", x"C214", x"0247", x"1248", x"8247", x"0249",  -- 520
        x"1240", x"82D7", x"02D7", x"8249", x"C14A", x"C215", x"02F3", x"325F",  -- 528
        x"D21D", x"0285", x"32F3", x"82F3", x"C223", x"02F3", x"329B", x"E223",  -- 536
        x"029C", x"32F3", x"82F3", x"02F3", x"12F3", x"82F3", x"42F3", x"825A",  -- 544
        x"429D", x"825B", x"029E", x"325B", x"425A", x"825C", x"029F", x"325C",  -- 552
        x"825D", x"02F3", x"425D", x"1810", x"C216", x"0000", x"0000", x"0000",  -- 560
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 568
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 576
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 584
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 592
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"4000",  -- 600
        x"0190", x"0020", x"0200", x"0040", x"2000", x"06CC", x"0046", x"124E",  -- 608
        x"30C5", x"41EC", x"6333", x"C05C", x"147B", x"5FBE", x"01D5", x"2890",  -- 616
        x"5590", x"2AC7", x"23DA", x"028A", x"0001", x"552F", x"59D7", x"59D5",  -- 624
        x"166A", x"63D7", x"0003", x"000F", x"11FF", x"0700", x"2222", x"1800",  -- 632
        x"0400", x"2D83", x"0006", x"03FC", x"3333", x"7FFF", x"001F", x"0B85",  -- 640
        x"5DC0", x"0F5C", x"1000", x"4380", x"0004", x"21C0", x"0022", x"1FE0",  -- 648
        x"03C0", x"0043", x"4F5C", x"C195", x"C19E", x"C1A7", x"C1B4", x"C1C5",  -- 656
        x"C1CC", x"7E90", x"FFFF", x"C000", x"8000", x"04A7", x"292B", x"647C",  -- 664
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 672
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 680
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 688
        x"0017", x"0017", x"0010", x"000C", x"000C", x"000C", x"000C", x"0000",  -- 696
        x"0017", x"000C", x"0010", x"000B", x"0005", x"000D", x"0006", x"0000",  -- 704
        x"0444", x"0444", x"0666", x"0B61", x"0B61", x"0B61", x"0B61", x"0000",  -- 712
        x"7080", x"7080", x"7080", x"3F48", x"3F48", x"3F48", x"3F48", x"0000",  -- 720
        x"0080", x"0100", x"00C0", x"0120", x"0240", x"00F0", x"01E0", x"0000",  -- 728
        x"C040", x"C7C0", x"CF40", x"D6C0", x"DE40", x"E5C0", x"ED40", x"F4C0",  -- 736
        x"FC40", x"03C0", x"0B40", x"12C0", x"1A40", x"21C0", x"2940", x"30C0",  -- 744
        x"3840", x"3FC0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 752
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

    signal s_sdv : unsigned(0 downto 0) := "0";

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
    signal o_one : std_logic;
    signal o_cl : std_logic;
    signal o_ca : std_logic;
    signal o_cb : std_logic;
    signal o_sl : std_logic;
    signal o_sa : std_logic;
    signal o_sb : std_logic;
    signal o_spin : std_logic;
    signal o_side : std_logic;
    signal o_tie : std_logic;
    signal o_steps : std_logic;
    signal o_w_0 : std_logic;
    signal o_w_s : std_logic;
    signal o_kw : std_logic;
    signal o_fl : std_logic;
    signal o_fa : std_logic;
    signal o_fb : std_logic;
    signal o_am : std_logic;
    signal o_x_0 : std_logic;
    signal o_x_s : std_logic;
    signal o_ys : std_logic;
    signal o_cu : std_logic;
    signal o_g : std_logic;
    signal o_gc : std_logic;
    signal o_ln_0 : std_logic;
    signal o_ln_s : std_logic;
    signal o_a0 : std_logic;

    -- the pixel pipeline
    signal p_sh : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_sy : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_cam : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_one : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_cl : unsigned(16 downto 0) := to_unsigned(0, 17);
    signal p_ca : unsigned(16 downto 0) := to_unsigned(0, 17);
    signal p_cb : unsigned(16 downto 0) := to_unsigned(0, 17);
    signal p_sl : unsigned(16 downto 0) := to_unsigned(0, 17);
    signal p_sa : unsigned(16 downto 0) := to_unsigned(0, 17);
    signal p_sb : unsigned(16 downto 0) := to_unsigned(0, 17);
    signal p_spin : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_side : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_tie : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_steps : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_kw : unsigned(14 downto 0) := to_unsigned(0, 15);
    signal p_fl : unsigned(16 downto 0) := to_unsigned(0, 17);
    signal p_fa : unsigned(16 downto 0) := to_unsigned(0, 17);
    signal p_fb : unsigned(16 downto 0) := to_unsigned(0, 17);
    signal p_am : unsigned(14 downto 0) := to_unsigned(0, 15);
    signal p_ys : unsigned(13 downto 0) := to_unsigned(0, 14);
    signal p_cu : unsigned(12 downto 0) := to_unsigned(0, 13);
    signal p_g : unsigned(14 downto 0) := to_unsigned(0, 15);
    signal p_gc : unsigned(14 downto 0) := to_unsigned(0, 15);
    signal p_a0 : unsigned(4 downto 0) := to_unsigned(0, 5);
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
    signal n_w : unsigned(15 downto 0) := (others => '0');
    signal r_w, r_w0 : unsigned(15 downto 0) := (others => '0');
    signal n_x_my : unsigned(12 downto 0) := (others => '0');
    signal w54 : unsigned(3 downto 0);
    signal w55 : unsigned(12 downto 0);
    signal n_x_mc : unsigned(12 downto 0) := (others => '0');
    signal w56 : unsigned(3 downto 0);
    signal w57 : unsigned(12 downto 0);
    signal n_w12 : unsigned(11 downto 0) := (others => '0');
    signal w58 : unsigned(11 downto 0);
    signal w59 : unsigned(0 downto 0);
    signal w60 : unsigned(11 downto 0);
    signal w61 : unsigned(11 downto 0);
    signal w62 : unsigned(11 downto 0);
    signal n_w12_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_w12_d2 : unsigned(11 downto 0) := (others => '0');
    signal n_x_ty : unsigned(8 downto 0) := (others => '0');
    signal w63 : unsigned(12 downto 0);
    signal w64 : unsigned(0 downto 0);
    signal w65 : unsigned(12 downto 0);
    signal w66 : unsigned(8 downto 0);
    signal n_x_tc : unsigned(8 downto 0) := (others => '0');
    signal w67 : unsigned(12 downto 0);
    signal w68 : unsigned(0 downto 0);
    signal w69 : unsigned(12 downto 0);
    signal w70 : unsigned(8 downto 0);
    signal n_e18 : unsigned(16 downto 0) := (others => '0');
    signal w71 : unsigned(14 downto 0);
    signal w72 : unsigned(15 downto 0);
    signal w73 : unsigned(16 downto 0);
    signal n_x_wy : unsigned(7 downto 0) := (others => '0');
    signal w74 : unsigned(9 downto 0);
    signal w75 : unsigned(7 downto 0);
    signal n_x_wc : unsigned(7 downto 0) := (others => '0');
    signal w76 : unsigned(8 downto 0);
    signal w77 : unsigned(7 downto 0);
    signal n_st : unsigned(11 downto 0) := (others => '0');
    signal w78 : unsigned(4 downto 0);
    signal w79 : unsigned(11 downto 0);
    signal n_edge : unsigned(0 downto 0) := (others => '0');
    signal w80 : unsigned(3 downto 0);
    signal w81 : unsigned(0 downto 0);
    signal w82 : unsigned(0 downto 0);
    signal w83 : unsigned(3 downto 0);
    signal w84 : unsigned(0 downto 0);
    signal w85 : unsigned(0 downto 0);
    signal w86 : unsigned(0 downto 0);
    signal w87 : unsigned(0 downto 0);
    signal n_edge_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d12 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d13 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d14 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d15 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d16 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d17 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d18 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d19 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d20 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d21 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d22 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d23 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d24 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d25 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d26 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d27 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d28 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d29 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d30 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d31 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d32 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d33 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d34 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d35 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d36 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d37 : unsigned(0 downto 0) := (others => '0');
    signal n_edge_d38 : unsigned(0 downto 0) := (others => '0');
    signal n_wq : unsigned(11 downto 0) := (others => '0');
    signal w88 : unsigned(11 downto 0);
    signal n_lag_0 : unsigned(15 downto 0) := (others => '0');
    signal w89 : unsigned(7 downto 0);
    signal w90 : unsigned(3 downto 0);
    signal w91 : unsigned(15 downto 0);
    signal n_lag_1 : unsigned(15 downto 0) := (others => '0');
    signal w92 : unsigned(3 downto 0);
    signal w93 : unsigned(15 downto 0);
    signal n_xo : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d2 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d3 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d4 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d5 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d6 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d7 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d8 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d9 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d10 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d11 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d12 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d13 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d14 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d15 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d16 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d17 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d18 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d19 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d20 : unsigned(1 downto 0) := (others => '0');
    signal n_xox : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d2 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d3 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d4 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d5 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d6 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d7 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d8 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d9 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d10 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d11 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d12 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d13 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d14 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d15 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d16 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d17 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d18 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d19 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d20 : unsigned(1 downto 0) := (others => '0');
    signal n_lag : unsigned(12 downto 0) := (others => '0');
    signal w94 : unsigned(19 downto 0);
    signal w95 : unsigned(19 downto 0);
    signal w96 : unsigned(12 downto 0);
    signal n_ph : unsigned(11 downto 0) := (others => '0');
    signal w97 : unsigned(12 downto 0);
    signal w98 : unsigned(0 downto 0);
    signal w99 : unsigned(12 downto 0);
    signal w100 : unsigned(12 downto 0);
    signal w101 : unsigned(0 downto 0);
    signal w102 : unsigned(0 downto 0);
    signal w103 : unsigned(0 downto 0);
    signal w104 : unsigned(12 downto 0);
    signal w105 : unsigned(12 downto 0);
    signal w106 : unsigned(13 downto 0);
    signal w107 : unsigned(11 downto 0);
    signal n_ph_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_ph_d2 : unsigned(11 downto 0) := (others => '0');
    signal n_ph_d3 : unsigned(11 downto 0) := (others => '0');
    signal n_ph_d4 : unsigned(11 downto 0) := (others => '0');
    signal n_ph_d5 : unsigned(11 downto 0) := (others => '0');
    signal n_ph_d6 : unsigned(11 downto 0) := (others => '0');
    signal n_pb_0 : unsigned(13 downto 0) := (others => '0');
    signal w108 : unsigned(9 downto 0);
    signal w109 : unsigned(9 downto 0);
    signal w110 : unsigned(3 downto 0);
    signal w111 : unsigned(13 downto 0);
    signal n_pb_1 : unsigned(13 downto 0) := (others => '0');
    signal w112 : unsigned(3 downto 0);
    signal w113 : unsigned(13 downto 0);
    signal n_pb_2 : unsigned(11 downto 0) := (others => '0');
    signal w114 : unsigned(9 downto 0);
    signal w115 : unsigned(9 downto 0);
    signal w116 : unsigned(1 downto 0);
    signal w117 : unsigned(11 downto 0);
    signal n_pb_s34 : unsigned(17 downto 0) := (others => '0');
    signal w118 : unsigned(17 downto 0);
    signal w119 : unsigned(17 downto 0);
    signal n_pb : unsigned(19 downto 0) := (others => '0');
    signal w120 : unsigned(19 downto 0);
    signal w121 : unsigned(19 downto 0);
    signal n_an_0 : unsigned(13 downto 0) := (others => '0');
    signal w122 : unsigned(9 downto 0);
    signal w123 : unsigned(9 downto 0);
    signal w124 : unsigned(3 downto 0);
    signal w125 : unsigned(13 downto 0);
    signal n_an_1 : unsigned(13 downto 0) := (others => '0');
    signal w126 : unsigned(3 downto 0);
    signal w127 : unsigned(13 downto 0);
    signal n_an_2 : unsigned(11 downto 0) := (others => '0');
    signal w128 : unsigned(1 downto 0);
    signal w129 : unsigned(11 downto 0);
    signal n_an_2_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_an_s39 : unsigned(17 downto 0) := (others => '0');
    signal w130 : unsigned(17 downto 0);
    signal w131 : unsigned(17 downto 0);
    signal n_an : unsigned(19 downto 0) := (others => '0');
    signal w132 : unsigned(19 downto 0);
    signal w133 : unsigned(19 downto 0);
    signal n_a : unsigned(11 downto 0) := (others => '0');
    signal w134 : unsigned(10 downto 0);
    signal w135 : unsigned(11 downto 0);
    signal w136 : unsigned(0 downto 0);
    signal w137 : unsigned(11 downto 0);
    signal w138 : unsigned(11 downto 0);
    signal n_ad : unsigned(11 downto 0) := (others => '0');
    signal w139 : unsigned(0 downto 0);
    signal w140 : unsigned(0 downto 0);
    signal w141 : unsigned(0 downto 0);
    signal w142 : unsigned(0 downto 0);
    signal w143 : unsigned(1 downto 0);
    signal w144 : unsigned(12 downto 0);
    signal w145 : unsigned(11 downto 0);
    signal n_ad_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_ad_d2 : unsigned(11 downto 0) := (others => '0');
    signal n_rs : unsigned(11 downto 0) := (others => '0');
    type t_rs is array (0 to 255) of std_logic_vector(11 downto 0);
    constant C_rs : t_rs := (
        "000000000110", "000000010011", "000000011111", "000000101100", "000000111001", "000001000101", "000001010010",
        "000001011110", "000001101011", "000001110111", "000010000100", "000010010000", "000010011101", "000010101001",
        "000010110110", "000011000010", "000011001111", "000011011011", "000011101000", "000011110100", "000100000001",
        "000100001101", "000100011010", "000100100110", "000100110011", "000100111111", "000101001011", "000101011000",
        "000101100100", "000101110001", "000101111101", "000110001001", "000110010110", "000110100010", "000110101110",
        "000110111010", "000111000111", "000111010011", "000111011111", "000111101011", "000111110111", "001000000100",
        "001000010000", "001000011100", "001000101000", "001000110100", "001001000000", "001001001100", "001001011000",
        "001001100100", "001001110000", "001001111100", "001010001000", "001010010100", "001010100000", "001010101100",
        "001010111000", "001011000011", "001011001111", "001011011011", "001011100111", "001011110010", "001011111110",
        "001100001010", "001100010101", "001100100001", "001100101100", "001100111000", "001101000011", "001101001111",
        "001101011010", "001101100110", "001101110001", "001101111100", "001110000111", "001110010011", "001110011110",
        "001110101001", "001110110100", "001110111111", "001111001010", "001111010110", "001111100001", "001111101011",
        "001111110110", "010000000001", "010000001100", "010000010111", "010000100010", "010000101100", "010000110111",
        "010001000010", "010001001100", "010001010111", "010001100010", "010001101100", "010001110110", "010010000001",
        "010010001011", "010010010110", "010010100000", "010010101010", "010010110100", "010010111110", "010011001000",
        "010011010010", "010011011100", "010011100110", "010011110000", "010011111010", "010100000100", "010100001110",
        "010100010111", "010100100001", "010100101011", "010100110100", "010100111110", "010101000111", "010101010001",
        "010101011010", "010101100011", "010101101101", "010101110110", "010101111111", "010110001000", "010110010001",
        "010110011010", "010110100011", "010110101100", "010110110101", "010110111101", "010111000110", "010111001111",
        "010111010111", "010111100000", "010111101001", "010111110001", "010111111001", "011000000010", "011000001010",
        "011000010010", "011000011010", "011000100010", "011000101010", "011000110010", "011000111010", "011001000010",
        "011001001010", "011001010010", "011001011001", "011001100001", "011001101000", "011001110000", "011001110111",
        "011001111111", "011010000110", "011010001101", "011010010100", "011010011011", "011010100011", "011010101001",
        "011010110000", "011010110111", "011010111110", "011011000101", "011011001011", "011011010010", "011011011001",
        "011011011111", "011011100101", "011011101100", "011011110010", "011011111000", "011011111110", "011100000100",
        "011100001010", "011100010000", "011100010110", "011100011100", "011100100010", "011100100111", "011100101101",
        "011100110010", "011100111000", "011100111101", "011101000010", "011101001000", "011101001101", "011101010010",
        "011101010111", "011101011100", "011101100001", "011101100110", "011101101010", "011101101111", "011101110100",
        "011101111000", "011101111101", "011110000001", "011110000101", "011110001001", "011110001110", "011110010010",
        "011110010110", "011110011010", "011110011110", "011110100001", "011110100101", "011110101001", "011110101100",
        "011110110000", "011110110011", "011110110111", "011110111010", "011110111101", "011111000000", "011111000011",
        "011111000110", "011111001001", "011111001100", "011111001111", "011111010001", "011111010100", "011111010110",
        "011111011001", "011111011011", "011111011110", "011111100000", "011111100010", "011111100100", "011111100110",
        "011111101000", "011111101010", "011111101100", "011111101101", "011111101111", "011111110000", "011111110010",
        "011111110011", "011111110101", "011111110110", "011111110111", "011111111000", "011111111001", "011111111010",
        "011111111011", "011111111100", "011111111100", "011111111101", "011111111101", "011111111110", "011111111110",
        "011111111111", "011111111111", "011111111111", "011111111111");
    signal q_rs : unsigned(11 downto 0) := (others => '0');
    signal w146 : unsigned(9 downto 0);
    signal w147 : unsigned(7 downto 0);
    signal w148 : unsigned(0 downto 0);
    signal w149 : unsigned(7 downto 0);
    signal n_rc : unsigned(11 downto 0) := (others => '0');
    type t_rc is array (0 to 255) of std_logic_vector(11 downto 0);
    constant C_rc : t_rc := (
        "000000000110", "000000010011", "000000011111", "000000101100", "000000111001", "000001000101", "000001010010",
        "000001011110", "000001101011", "000001110111", "000010000100", "000010010000", "000010011101", "000010101001",
        "000010110110", "000011000010", "000011001111", "000011011011", "000011101000", "000011110100", "000100000001",
        "000100001101", "000100011010", "000100100110", "000100110011", "000100111111", "000101001011", "000101011000",
        "000101100100", "000101110001", "000101111101", "000110001001", "000110010110", "000110100010", "000110101110",
        "000110111010", "000111000111", "000111010011", "000111011111", "000111101011", "000111110111", "001000000100",
        "001000010000", "001000011100", "001000101000", "001000110100", "001001000000", "001001001100", "001001011000",
        "001001100100", "001001110000", "001001111100", "001010001000", "001010010100", "001010100000", "001010101100",
        "001010111000", "001011000011", "001011001111", "001011011011", "001011100111", "001011110010", "001011111110",
        "001100001010", "001100010101", "001100100001", "001100101100", "001100111000", "001101000011", "001101001111",
        "001101011010", "001101100110", "001101110001", "001101111100", "001110000111", "001110010011", "001110011110",
        "001110101001", "001110110100", "001110111111", "001111001010", "001111010110", "001111100001", "001111101011",
        "001111110110", "010000000001", "010000001100", "010000010111", "010000100010", "010000101100", "010000110111",
        "010001000010", "010001001100", "010001010111", "010001100010", "010001101100", "010001110110", "010010000001",
        "010010001011", "010010010110", "010010100000", "010010101010", "010010110100", "010010111110", "010011001000",
        "010011010010", "010011011100", "010011100110", "010011110000", "010011111010", "010100000100", "010100001110",
        "010100010111", "010100100001", "010100101011", "010100110100", "010100111110", "010101000111", "010101010001",
        "010101011010", "010101100011", "010101101101", "010101110110", "010101111111", "010110001000", "010110010001",
        "010110011010", "010110100011", "010110101100", "010110110101", "010110111101", "010111000110", "010111001111",
        "010111010111", "010111100000", "010111101001", "010111110001", "010111111001", "011000000010", "011000001010",
        "011000010010", "011000011010", "011000100010", "011000101010", "011000110010", "011000111010", "011001000010",
        "011001001010", "011001010010", "011001011001", "011001100001", "011001101000", "011001110000", "011001110111",
        "011001111111", "011010000110", "011010001101", "011010010100", "011010011011", "011010100011", "011010101001",
        "011010110000", "011010110111", "011010111110", "011011000101", "011011001011", "011011010010", "011011011001",
        "011011011111", "011011100101", "011011101100", "011011110010", "011011111000", "011011111110", "011100000100",
        "011100001010", "011100010000", "011100010110", "011100011100", "011100100010", "011100100111", "011100101101",
        "011100110010", "011100111000", "011100111101", "011101000010", "011101001000", "011101001101", "011101010010",
        "011101010111", "011101011100", "011101100001", "011101100110", "011101101010", "011101101111", "011101110100",
        "011101111000", "011101111101", "011110000001", "011110000101", "011110001001", "011110001110", "011110010010",
        "011110010110", "011110011010", "011110011110", "011110100001", "011110100101", "011110101001", "011110101100",
        "011110110000", "011110110011", "011110110111", "011110111010", "011110111101", "011111000000", "011111000011",
        "011111000110", "011111001001", "011111001100", "011111001111", "011111010001", "011111010100", "011111010110",
        "011111011001", "011111011011", "011111011110", "011111100000", "011111100010", "011111100100", "011111100110",
        "011111101000", "011111101010", "011111101100", "011111101101", "011111101111", "011111110000", "011111110010",
        "011111110011", "011111110101", "011111110110", "011111110111", "011111111000", "011111111001", "011111111010",
        "011111111011", "011111111100", "011111111100", "011111111101", "011111111101", "011111111110", "011111111110",
        "011111111111", "011111111111", "011111111111", "011111111111");
    signal q_rc : unsigned(11 downto 0) := (others => '0');
    signal w150 : unsigned(7 downto 0);
    signal w151 : unsigned(0 downto 0);
    signal w152 : unsigned(0 downto 0);
    signal w153 : unsigned(7 downto 0);
    signal n_c : unsigned(12 downto 0) := (others => '0');
    signal w154 : unsigned(9 downto 0);
    signal w155 : unsigned(0 downto 0);
    signal w156 : unsigned(0 downto 0);
    signal w157 : unsigned(0 downto 0);
    signal w158 : unsigned(11 downto 0);
    signal w159 : unsigned(12 downto 0);
    signal w160 : unsigned(0 downto 0);
    signal w161 : unsigned(12 downto 0);
    signal w162 : unsigned(12 downto 0);
    signal w163 : unsigned(0 downto 0);
    signal w164 : unsigned(0 downto 0);
    signal w165 : unsigned(12 downto 0);
    signal w166 : unsigned(12 downto 0);
    signal w167 : unsigned(12 downto 0);
    signal n_c_d1 : unsigned(12 downto 0) := (others => '0');
    signal n_s : unsigned(12 downto 0) := (others => '0');
    signal w168 : unsigned(0 downto 0);
    signal w169 : unsigned(11 downto 0);
    signal w170 : unsigned(12 downto 0);
    signal w171 : unsigned(12 downto 0);
    signal w172 : unsigned(12 downto 0);
    signal w173 : unsigned(12 downto 0);
    signal w174 : unsigned(12 downto 0);
    signal w175 : unsigned(12 downto 0);
    signal n_s_d1 : unsigned(12 downto 0) := (others => '0');
    signal n_x : unsigned(22 downto 0) := (others => '0');
    signal r_x, r_x0 : unsigned(22 downto 0) := (others => '0');
    signal n_xc_0 : unsigned(16 downto 0) := (others => '0');
    signal w176 : unsigned(12 downto 0);
    signal w177 : unsigned(3 downto 0);
    signal w178 : unsigned(16 downto 0);
    signal n_xc_1 : unsigned(16 downto 0) := (others => '0');
    signal w179 : unsigned(3 downto 0);
    signal w180 : unsigned(16 downto 0);
    signal n_xc_2 : unsigned(16 downto 0) := (others => '0');
    signal w181 : unsigned(3 downto 0);
    signal w182 : unsigned(16 downto 0);
    signal n_xc_3 : unsigned(13 downto 0) := (others => '0');
    signal w183 : unsigned(0 downto 0);
    signal w184 : unsigned(13 downto 0);
    signal n_ysx_0 : unsigned(15 downto 0) := (others => '0');
    signal w185 : unsigned(11 downto 0);
    signal w186 : unsigned(3 downto 0);
    signal w187 : unsigned(15 downto 0);
    signal n_ysx_1 : unsigned(15 downto 0) := (others => '0');
    signal w188 : unsigned(3 downto 0);
    signal w189 : unsigned(15 downto 0);
    signal n_xsx_0 : unsigned(16 downto 0) := (others => '0');
    signal w190 : unsigned(3 downto 0);
    signal w191 : unsigned(16 downto 0);
    signal n_xsx_1 : unsigned(16 downto 0) := (others => '0');
    signal w192 : unsigned(3 downto 0);
    signal w193 : unsigned(16 downto 0);
    signal n_xsx_2 : unsigned(16 downto 0) := (others => '0');
    signal w194 : unsigned(3 downto 0);
    signal w195 : unsigned(16 downto 0);
    signal n_xsx_3 : unsigned(13 downto 0) := (others => '0');
    signal w196 : unsigned(0 downto 0);
    signal w197 : unsigned(13 downto 0);
    signal n_yc_0 : unsigned(15 downto 0) := (others => '0');
    signal w198 : unsigned(3 downto 0);
    signal w199 : unsigned(15 downto 0);
    signal n_yc_1 : unsigned(15 downto 0) := (others => '0');
    signal w200 : unsigned(3 downto 0);
    signal w201 : unsigned(15 downto 0);
    signal n_xc_s52 : unsigned(20 downto 0) := (others => '0');
    signal w202 : unsigned(20 downto 0);
    signal w203 : unsigned(20 downto 0);
    signal n_xc_s53 : unsigned(17 downto 0) := (others => '0');
    signal w204 : unsigned(17 downto 0);
    signal w205 : unsigned(17 downto 0);
    signal n_ysx_2 : unsigned(15 downto 0) := (others => '0');
    signal w206 : unsigned(3 downto 0);
    signal w207 : unsigned(15 downto 0);
    signal n_ysx_s58 : unsigned(19 downto 0) := (others => '0');
    signal w208 : unsigned(19 downto 0);
    signal w209 : unsigned(19 downto 0);
    signal n_xsx_s66 : unsigned(20 downto 0) := (others => '0');
    signal w210 : unsigned(20 downto 0);
    signal w211 : unsigned(20 downto 0);
    signal n_xsx_s67 : unsigned(17 downto 0) := (others => '0');
    signal w212 : unsigned(17 downto 0);
    signal w213 : unsigned(17 downto 0);
    signal n_yc_2 : unsigned(15 downto 0) := (others => '0');
    signal w214 : unsigned(3 downto 0);
    signal w215 : unsigned(15 downto 0);
    signal n_yc_s72 : unsigned(19 downto 0) := (others => '0');
    signal w216 : unsigned(19 downto 0);
    signal w217 : unsigned(19 downto 0);
    signal n_xc : unsigned(14 downto 0) := (others => '0');
    signal w218 : unsigned(25 downto 0);
    signal w219 : unsigned(25 downto 0);
    signal w220 : unsigned(14 downto 0);
    signal n_ysx : unsigned(12 downto 0) := (others => '0');
    signal w221 : unsigned(23 downto 0);
    signal w222 : unsigned(23 downto 0);
    signal w223 : unsigned(12 downto 0);
    signal n_xsx : unsigned(14 downto 0) := (others => '0');
    signal w224 : unsigned(25 downto 0);
    signal w225 : unsigned(25 downto 0);
    signal w226 : unsigned(14 downto 0);
    signal n_yc : unsigned(12 downto 0) := (others => '0');
    signal w227 : unsigned(23 downto 0);
    signal w228 : unsigned(23 downto 0);
    signal w229 : unsigned(12 downto 0);
    signal n_u0 : unsigned(14 downto 0) := (others => '0');
    signal w230 : unsigned(13 downto 0);
    signal w231 : unsigned(14 downto 0);
    signal n_q : unsigned(14 downto 0) := (others => '0');
    signal w232 : unsigned(13 downto 0);
    signal w233 : unsigned(14 downto 0);
    signal n_q_d1 : unsigned(14 downto 0) := (others => '0');
    signal n_u1 : unsigned(14 downto 0) := (others => '0');
    signal w234 : unsigned(11 downto 0);
    signal w235 : unsigned(14 downto 0);
    signal n_u1_d1 : unsigned(14 downto 0) := (others => '0');
    signal n_u1_d2 : unsigned(14 downto 0) := (others => '0');
    signal n_u1_d3 : unsigned(14 downto 0) := (others => '0');
    signal n_q1 : unsigned(14 downto 0) := (others => '0');
    signal w236 : unsigned(12 downto 0);
    signal w237 : unsigned(13 downto 0);
    signal w238 : unsigned(13 downto 0);
    signal w239 : unsigned(14 downto 0);
    signal n_v1 : unsigned(15 downto 0) := (others => '0');
    signal w240 : unsigned(10 downto 0);
    signal w241 : unsigned(12 downto 0);
    signal w242 : unsigned(12 downto 0);
    signal w243 : unsigned(15 downto 0);
    signal w244 : unsigned(10 downto 0);
    signal w245 : unsigned(15 downto 0);
    signal n_v1_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_v1_d2 : unsigned(15 downto 0) := (others => '0');
    signal n_v1_d3 : unsigned(15 downto 0) := (others => '0');
    signal n_ul : unsigned(12 downto 0) := (others => '0');
    signal w246 : unsigned(13 downto 0);
    signal w247 : unsigned(12 downto 0);
    signal w248 : unsigned(0 downto 0);
    signal w249 : unsigned(13 downto 0);
    signal w250 : unsigned(12 downto 0);
    signal w251 : unsigned(12 downto 0);
    signal n_vl : unsigned(12 downto 0) := (others => '0');
    signal w252 : unsigned(13 downto 0);
    signal w253 : unsigned(12 downto 0);
    signal w254 : unsigned(13 downto 0);
    signal w255 : unsigned(12 downto 0);
    signal w256 : unsigned(12 downto 0);
    signal n_xoxx : unsigned(1 downto 0) := (others => '0');
    signal n_uc : unsigned(12 downto 0) := (others => '0');
    signal w257 : unsigned(13 downto 0);
    signal w258 : unsigned(12 downto 0);
    signal w259 : unsigned(0 downto 0);
    signal w260 : unsigned(13 downto 0);
    signal w261 : unsigned(12 downto 0);
    signal w262 : unsigned(12 downto 0);
    signal w263 : unsigned(0 downto 0);
    signal w264 : unsigned(13 downto 0);
    signal w265 : unsigned(12 downto 0);
    signal w266 : unsigned(13 downto 0);
    signal w267 : unsigned(12 downto 0);
    signal w268 : unsigned(12 downto 0);
    signal w269 : unsigned(12 downto 0);
    signal n_uc_d1 : unsigned(12 downto 0) := (others => '0');
    signal n_c_u : unsigned(13 downto 0) := (others => '0');
    signal w270 : unsigned(1 downto 0);
    signal w271 : unsigned(0 downto 0);
    signal w272 : unsigned(3 downto 0);
    signal w273 : unsigned(2 downto 0);
    signal w274 : unsigned(14 downto 0);
    signal w275 : unsigned(13 downto 0);
    signal n_c_v : unsigned(13 downto 0) := (others => '0');
    signal w276 : unsigned(1 downto 0);
    signal w277 : unsigned(0 downto 0);
    signal w278 : unsigned(3 downto 0);
    signal w279 : unsigned(2 downto 0);
    signal w280 : unsigned(14 downto 0);
    signal w281 : unsigned(13 downto 0);
    signal n_vc : unsigned(12 downto 0) := (others => '0');
    signal w282 : unsigned(13 downto 0);
    signal w283 : unsigned(12 downto 0);
    signal w284 : unsigned(0 downto 0);
    signal w285 : unsigned(13 downto 0);
    signal w286 : unsigned(12 downto 0);
    signal w287 : unsigned(12 downto 0);
    signal w288 : unsigned(0 downto 0);
    signal w289 : unsigned(13 downto 0);
    signal w290 : unsigned(12 downto 0);
    signal w291 : unsigned(13 downto 0);
    signal w292 : unsigned(12 downto 0);
    signal w293 : unsigned(12 downto 0);
    signal w294 : unsigned(12 downto 0);
    signal n_xoxxx : unsigned(1 downto 0) := (others => '0');
    signal n_c_ve : unsigned(5 downto 0) := (others => '0');
    signal w295 : unsigned(11 downto 0);
    signal w296 : unsigned(5 downto 0);
    signal w297 : unsigned(5 downto 0);
    signal w298 : unsigned(0 downto 0);
    signal w299 : unsigned(0 downto 0);
    signal w300 : unsigned(6 downto 0);
    signal w301 : unsigned(5 downto 0);
    signal w302 : unsigned(5 downto 0);
    signal n_c_vo : unsigned(5 downto 0) := (others => '0');
    signal w303 : unsigned(5 downto 0);
    signal w304 : unsigned(5 downto 0);
    signal n_c_vf : unsigned(4 downto 0) := (others => '0');
    signal w305 : unsigned(0 downto 0);
    signal w306 : unsigned(6 downto 0);
    signal w307 : unsigned(6 downto 0);
    signal w308 : unsigned(0 downto 0);
    signal w309 : unsigned(3 downto 0);
    signal w310 : unsigned(3 downto 0);
    signal w311 : unsigned(0 downto 0);
    signal w312 : unsigned(3 downto 0);
    signal w313 : unsigned(0 downto 0);
    signal w314 : unsigned(4 downto 0);
    signal n_c_vf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_ue : unsigned(5 downto 0) := (others => '0');
    signal w315 : unsigned(11 downto 0);
    signal w316 : unsigned(5 downto 0);
    signal w317 : unsigned(5 downto 0);
    signal w318 : unsigned(0 downto 0);
    signal w319 : unsigned(0 downto 0);
    signal w320 : unsigned(6 downto 0);
    signal w321 : unsigned(5 downto 0);
    signal w322 : unsigned(5 downto 0);
    signal n_c_uo : unsigned(5 downto 0) := (others => '0');
    signal w323 : unsigned(5 downto 0);
    signal w324 : unsigned(5 downto 0);
    signal n_c_uf : unsigned(4 downto 0) := (others => '0');
    signal w325 : unsigned(0 downto 0);
    signal w326 : unsigned(6 downto 0);
    signal w327 : unsigned(6 downto 0);
    signal w328 : unsigned(0 downto 0);
    signal w329 : unsigned(3 downto 0);
    signal w330 : unsigned(3 downto 0);
    signal w331 : unsigned(0 downto 0);
    signal w332 : unsigned(3 downto 0);
    signal w333 : unsigned(0 downto 0);
    signal w334 : unsigned(4 downto 0);
    signal n_c_uf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_cu : unsigned(12 downto 0) := (others => '0');
    signal w335 : unsigned(11 downto 0);
    signal w336 : unsigned(1 downto 0);
    signal w337 : unsigned(0 downto 0);
    signal w338 : unsigned(4 downto 0);
    signal w339 : unsigned(3 downto 0);
    signal w340 : unsigned(13 downto 0);
    signal w341 : unsigned(12 downto 0);
    signal n_c_cv : unsigned(11 downto 0) := (others => '0');
    signal w342 : unsigned(10 downto 0);
    signal w343 : unsigned(2 downto 0);
    signal w344 : unsigned(0 downto 0);
    signal w345 : unsigned(4 downto 0);
    signal w346 : unsigned(4 downto 0);
    signal w347 : unsigned(12 downto 0);
    signal w348 : unsigned(11 downto 0);
    signal n_c_qe : unsigned(3 downto 0) := (others => '0');
    signal w349 : unsigned(9 downto 0);
    signal w350 : unsigned(3 downto 0);
    signal w351 : unsigned(3 downto 0);
    signal w352 : unsigned(0 downto 0);
    signal w353 : unsigned(0 downto 0);
    signal w354 : unsigned(4 downto 0);
    signal w355 : unsigned(3 downto 0);
    signal w356 : unsigned(3 downto 0);
    signal n_c_qo : unsigned(3 downto 0) := (others => '0');
    signal w357 : unsigned(3 downto 0);
    signal w358 : unsigned(3 downto 0);
    signal n_c_qf : unsigned(4 downto 0) := (others => '0');
    signal w359 : unsigned(0 downto 0);
    signal w360 : unsigned(4 downto 0);
    signal w361 : unsigned(4 downto 0);
    signal w362 : unsigned(0 downto 0);
    signal w363 : unsigned(3 downto 0);
    signal w364 : unsigned(3 downto 0);
    signal w365 : unsigned(0 downto 0);
    signal w366 : unsigned(3 downto 0);
    signal w367 : unsigned(0 downto 0);
    signal w368 : unsigned(4 downto 0);
    signal n_c_qf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pe : unsigned(4 downto 0) := (others => '0');
    signal w369 : unsigned(10 downto 0);
    signal w370 : unsigned(4 downto 0);
    signal w371 : unsigned(4 downto 0);
    signal w372 : unsigned(0 downto 0);
    signal w373 : unsigned(0 downto 0);
    signal w374 : unsigned(5 downto 0);
    signal w375 : unsigned(4 downto 0);
    signal w376 : unsigned(4 downto 0);
    signal n_c_po : unsigned(4 downto 0) := (others => '0');
    signal w377 : unsigned(4 downto 0);
    signal w378 : unsigned(4 downto 0);
    signal n_c_pf : unsigned(4 downto 0) := (others => '0');
    signal w379 : unsigned(0 downto 0);
    signal w380 : unsigned(5 downto 0);
    signal w381 : unsigned(5 downto 0);
    signal w382 : unsigned(0 downto 0);
    signal w383 : unsigned(3 downto 0);
    signal w384 : unsigned(3 downto 0);
    signal w385 : unsigned(0 downto 0);
    signal w386 : unsigned(3 downto 0);
    signal w387 : unsigned(0 downto 0);
    signal w388 : unsigned(4 downto 0);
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
    signal n_l_yd0 : unsigned(4 downto 0) := (others => '0');
    signal w389 : unsigned(4 downto 0);
    signal n_l_yd1 : unsigned(4 downto 0) := (others => '0');
    signal w390 : unsigned(4 downto 0);
    signal n_xoxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_l_ym0 : unsigned(8 downto 0) := (others => '0');
    signal w391 : unsigned(9 downto 0);
    signal w392 : unsigned(8 downto 0);
    signal n_l_ym1 : unsigned(8 downto 0) := (others => '0');
    signal w393 : unsigned(9 downto 0);
    signal w394 : unsigned(8 downto 0);
    signal n_sc00 : unsigned(3 downto 0) := (others => '0');
    signal w395 : unsigned(0 downto 0);
    signal n_sc00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc01 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc11 : unsigned(3 downto 0) := (others => '0');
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
    signal n_l_cd0 : unsigned(4 downto 0) := (others => '0');
    signal w402 : unsigned(4 downto 0);
    signal n_l_cd1 : unsigned(4 downto 0) := (others => '0');
    signal w403 : unsigned(4 downto 0);
    signal n_l_ye : unsigned(8 downto 0) := (others => '0');
    signal w404 : unsigned(8 downto 0);
    signal n_l_cm0 : unsigned(8 downto 0) := (others => '0');
    signal w405 : unsigned(9 downto 0);
    signal w406 : unsigned(8 downto 0);
    signal n_l_cm1 : unsigned(8 downto 0) := (others => '0');
    signal w407 : unsigned(9 downto 0);
    signal w408 : unsigned(8 downto 0);
    signal n_l_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w409 : unsigned(2 downto 0);
    signal w410 : unsigned(11 downto 0);
    signal n_l_yg_1 : unsigned(10 downto 0) := (others => '0');
    signal w411 : unsigned(1 downto 0);
    signal w412 : unsigned(10 downto 0);
    signal n_l_ch0 : unsigned(7 downto 0) := (others => '0');
    signal w413 : unsigned(7 downto 0);
    signal w414 : unsigned(9 downto 0);
    signal w415 : unsigned(7 downto 0);
    signal n_l_ch0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch1 : unsigned(7 downto 0) := (others => '0');
    signal w416 : unsigned(7 downto 0);
    signal w417 : unsigned(9 downto 0);
    signal w418 : unsigned(7 downto 0);
    signal n_l_yg : unsigned(8 downto 0) := (others => '0');
    signal w419 : unsigned(13 downto 0);
    signal w420 : unsigned(13 downto 0);
    signal w421 : unsigned(8 downto 0);
    signal n_l_ce : unsigned(8 downto 0) := (others => '0');
    signal w422 : unsigned(8 downto 0);
    signal n_l_y : unsigned(7 downto 0) := (others => '0');
    signal w423 : unsigned(9 downto 0);
    signal w424 : unsigned(7 downto 0);
    signal n_l_cg_0 : unsigned(11 downto 0) := (others => '0');
    signal w425 : unsigned(2 downto 0);
    signal w426 : unsigned(11 downto 0);
    signal n_l_cg_1 : unsigned(10 downto 0) := (others => '0');
    signal w427 : unsigned(1 downto 0);
    signal w428 : unsigned(10 downto 0);
    signal n_l_cg : unsigned(8 downto 0) := (others => '0');
    signal w429 : unsigned(13 downto 0);
    signal w430 : unsigned(13 downto 0);
    signal w431 : unsigned(8 downto 0);
    signal n_sh_y_0 : unsigned(11 downto 0) := (others => '0');
    signal w432 : unsigned(6 downto 0);
    signal w433 : unsigned(3 downto 0);
    signal w434 : unsigned(11 downto 0);
    signal n_sh_y_1 : unsigned(10 downto 0) := (others => '0');
    signal w435 : unsigned(2 downto 0);
    signal w436 : unsigned(10 downto 0);
    signal n_ln : unsigned(15 downto 0) := (others => '0');
    signal r_ln, r_ln0 : unsigned(15 downto 0) := (others => '0');
    signal n_l_c : unsigned(7 downto 0) := (others => '0');
    signal w437 : unsigned(9 downto 0);
    signal w438 : unsigned(7 downto 0);
    signal n_sh_y : unsigned(8 downto 0) := (others => '0');
    signal w439 : unsigned(14 downto 0);
    signal w440 : unsigned(14 downto 0);
    signal w441 : unsigned(8 downto 0);
    signal n_t5 : unsigned(4 downto 0) := (others => '0');
    signal w442 : unsigned(4 downto 0);
    signal w443 : unsigned(0 downto 0);
    signal w444 : unsigned(4 downto 0);
    signal n_sh_ys : unsigned(7 downto 0) := (others => '0');
    signal w445 : unsigned(0 downto 0);
    signal w446 : unsigned(0 downto 0);
    signal w447 : unsigned(0 downto 0);
    signal w448 : unsigned(7 downto 0);
    signal n_sh_ys_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_c_0 : unsigned(11 downto 0) := (others => '0');
    signal w449 : unsigned(5 downto 0);
    signal w450 : unsigned(3 downto 0);
    signal w451 : unsigned(11 downto 0);
    signal n_sh_c_1 : unsigned(9 downto 0) := (others => '0');
    signal w452 : unsigned(1 downto 0);
    signal w453 : unsigned(9 downto 0);
    signal n_l0 : unsigned(7 downto 0) := (others => '0');
    signal w454 : unsigned(7 downto 0);
    signal n_sh_c : unsigned(8 downto 0) := (others => '0');
    signal w455 : unsigned(13 downto 0);
    signal w456 : unsigned(13 downto 0);
    signal w457 : unsigned(8 downto 0);
    signal n_dl : unsigned(4 downto 0) := (others => '0');
    signal w458 : unsigned(8 downto 0);
    signal w459 : unsigned(0 downto 0);
    signal w460 : unsigned(2 downto 0);
    signal w461 : unsigned(0 downto 0);
    signal w462 : unsigned(4 downto 0);
    signal n_sh_cs : unsigned(7 downto 0) := (others => '0');
    signal w463 : unsigned(0 downto 0);
    signal w464 : unsigned(7 downto 0);
    signal n_sh_cs_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_gm : unsigned(4 downto 0) := (others => '0');
    signal w465 : unsigned(0 downto 0);
    signal w466 : unsigned(4 downto 0);
    signal n_gg : unsigned(5 downto 0) := (others => '0');
    signal w467 : unsigned(4 downto 0);
    signal w468 : unsigned(4 downto 0);
    signal w469 : unsigned(0 downto 0);
    signal w470 : unsigned(5 downto 0);
    signal n_ly_0 : unsigned(11 downto 0) := (others => '0');
    signal w471 : unsigned(3 downto 0);
    signal w472 : unsigned(11 downto 0);
    signal n_ly_1 : unsigned(9 downto 0) := (others => '0');
    signal w473 : unsigned(1 downto 0);
    signal w474 : unsigned(9 downto 0);
    signal n_lc_0 : unsigned(11 downto 0) := (others => '0');
    signal w475 : unsigned(3 downto 0);
    signal w476 : unsigned(11 downto 0);
    signal n_lc_1 : unsigned(9 downto 0) := (others => '0');
    signal w477 : unsigned(1 downto 0);
    signal w478 : unsigned(9 downto 0);
    signal n_ly : unsigned(7 downto 0) := (others => '0');
    signal w479 : unsigned(13 downto 0);
    signal w480 : unsigned(13 downto 0);
    signal w481 : unsigned(7 downto 0);
    signal n_lc : unsigned(7 downto 0) := (others => '0');
    signal w482 : unsigned(13 downto 0);
    signal w483 : unsigned(13 downto 0);
    signal w484 : unsigned(7 downto 0);
    signal n_yo : unsigned(7 downto 0) := (others => '0');
    signal w485 : unsigned(0 downto 0);
    signal w486 : unsigned(7 downto 0);
    signal n_yo_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_yo_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_yo_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_yo_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_yo_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_ko : unsigned(7 downto 0) := (others => '0');
    signal n_z_k : unsigned(7 downto 0) := (others => '0');
    signal w487 : unsigned(0 downto 0);
    signal w488 : unsigned(7 downto 0);
    signal n_z_k_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_k_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_k_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_z_k_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_z_l : unsigned(7 downto 0) := (others => '0');
    signal w489 : unsigned(0 downto 0);
    signal w490 : unsigned(7 downto 0);
    signal n_z_m : unsigned(7 downto 0) := (others => '0');
    signal w491 : unsigned(0 downto 0);
    signal w492 : unsigned(7 downto 0);
    signal n_z_a : unsigned(8 downto 0) := (others => '0');
    signal w493 : unsigned(8 downto 0);
    signal n_z_ca : unsigned(8 downto 0) := (others => '0');
    signal w494 : unsigned(8 downto 0);
    signal n_z_s : unsigned(9 downto 0) := (others => '0');
    signal w495 : unsigned(8 downto 0);
    signal w496 : unsigned(9 downto 0);
    signal n_z_c : unsigned(7 downto 0) := (others => '0');
    signal w497 : unsigned(8 downto 0);
    signal w498 : unsigned(9 downto 0);
    signal w499 : unsigned(6 downto 0);
    signal w500 : unsigned(7 downto 0);
    signal n_z_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_3 : unsigned(11 downto 0) := (others => '0');
    signal w501 : unsigned(10 downto 0);
    signal w502 : unsigned(11 downto 0);
    signal n_z_0 : unsigned(8 downto 0) := (others => '0');
    signal w503 : unsigned(8 downto 0);
    signal n_xoxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_oy : unsigned(9 downto 0) := (others => '0');
    signal w504 : unsigned(12 downto 0);
    signal w505 : unsigned(12 downto 0);
    signal w506 : unsigned(9 downto 0);
    signal w507 : unsigned(12 downto 0);
    signal w508 : unsigned(9 downto 0);
    signal w509 : unsigned(0 downto 0);
    signal w510 : unsigned(6 downto 0);
    signal w511 : unsigned(9 downto 0);
    signal n_ou : unsigned(9 downto 0) := (others => '0');
    signal w512 : unsigned(0 downto 0);
    signal w513 : unsigned(6 downto 0);
    signal w514 : unsigned(7 downto 0);
    signal w515 : unsigned(0 downto 0);
    signal w516 : unsigned(0 downto 0);
    signal w517 : unsigned(6 downto 0);
    signal w518 : unsigned(0 downto 0);
    signal w519 : unsigned(0 downto 0);
    signal w520 : unsigned(9 downto 0);
    signal w521 : unsigned(9 downto 0);
    signal w522 : unsigned(9 downto 0);
    signal n_ov : unsigned(9 downto 0) := (others => '0');
    signal w523 : unsigned(6 downto 0);
    signal w524 : unsigned(7 downto 0);
    signal w525 : unsigned(0 downto 0);
    signal w526 : unsigned(0 downto 0);
    signal w527 : unsigned(6 downto 0);
    signal w528 : unsigned(0 downto 0);
    signal w529 : unsigned(0 downto 0);
    signal w530 : unsigned(9 downto 0);
    signal w531 : unsigned(9 downto 0);
    signal w532 : unsigned(9 downto 0);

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
    o_one <= c_ow and c_ir(4) and c_ir(0);
    o_cl <= c_ow and c_ir(3) and c_ir(2);
    o_ca <= c_ow and c_ir(4) and c_ir(1);
    o_cb <= c_ow and c_ir(5) and c_ir(0);
    o_sl <= c_ow and c_ir(4) and c_ir(2);
    o_sa <= c_ow and c_ir(5) and c_ir(1);
    o_sb <= c_ow and c_ir(6) and c_ir(0);
    o_spin <= c_ow and c_ir(4) and c_ir(3);
    o_side <= c_ow and c_ir(5) and c_ir(2);
    o_tie <= c_ow and c_ir(6) and c_ir(1);
    o_steps <= c_ow and c_ir(7) and c_ir(0);
    o_w_0 <= c_ow and c_ir(5) and c_ir(3);
    o_w_s <= c_ow and c_ir(6) and c_ir(2);
    o_kw <= c_ow and c_ir(7) and c_ir(1);
    o_fl <= c_ow and c_ir(8) and c_ir(0);
    o_fa <= c_ow and c_ir(5) and c_ir(4);
    o_fb <= c_ow and c_ir(6) and c_ir(3);
    o_am <= c_ow and c_ir(7) and c_ir(2);
    o_x_0 <= c_ow and c_ir(8) and c_ir(1);
    o_x_s <= c_ow and c_ir(6) and c_ir(4);
    o_ys <= c_ow and c_ir(7) and c_ir(3);
    o_cu <= c_ow and c_ir(8) and c_ir(2);
    o_g <= c_ow and c_ir(6) and c_ir(5);
    o_gc <= c_ow and c_ir(7) and c_ir(4);
    o_ln_0 <= c_ow and c_ir(8) and c_ir(3);
    o_ln_s <= c_ow and c_ir(7) and c_ir(5);
    o_a0 <= c_ow and c_ir(8) and c_ir(4);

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
    w58 <= n_w(14 downto 3);
    w59 <= n_w(15 downto 15);
    w60 <= w58 xor (11 downto 0 => w59(0));
    w61 <= n_w(15 downto 4);
    w62 <= w60 when p_tie(0) = '1' else w61;
    w63 <= n_x_dy_d1 & "0000";
    w64 <= p_cam(4 downto 4);
    w65 <= w63 when w64(0) = '1' else n_x_my;
    w66 <= w65(12 downto 4);
    w67 <= n_x_dc_d1 & "0000";
    w68 <= p_cam(4 downto 4);
    w69 <= w67 when w68(0) = '1' else n_x_mc;
    w70 <= w69(12 downto 4);
    w71 <= n_w12 & "000";
    w72 <= f_zx(w71, 16) + f_zx(n_w12, 16);
    w73 <= w72 & "0";
    w74 <= f_zx(n_s_y_d3, 10) + f_sx(n_x_ty, 10);
    w75 <= w74(7 downto 0);
    w76 <= f_sx(n_s_c_d3, 9) + n_x_tc;
    w77 <= w76(7 downto 0);
    w78 <= n_e18(16 downto 12);
    with w78 select w79 <= "000001110010" when "00000", "000101010101" when "00001", "001000111001" when "00010", "001100011100" when "00011", "010000000000" when "00100", "010011100100" when "00101", "010111000111" when "00110", "011010101011" when "00111", "011110001110" when "01000", "100001110010" when "01001", "100101010101" when "01010", "101000111001" when "01011", "101100011100" when "01100", "110000000000" when "01101", "110011100100" when "01110", "110111000111" when "01111", "111010101011" when "10000", "111110001110" when "10001", "111110001110" when "10010", "111110001110" when "10011", "111110001110" when "10100", "111110001110" when "10101", "111110001110" when "10110", "111110001110" when "10111", "111110001110" when "11000", "111110001110" when "11001", "111110001110" when "11010", "111110001110" when "11011", "111110001110" when "11100", "111110001110" when "11101", "111110001110" when "11110", "111110001110" when "11111", (others => '0') when others;
    w80 <= n_e18(11 downto 8);
    w81 <= "0";
    w82 <= "1" when w80 = f_zx(w81, 4) else "0";
    w83 <= "1111";
    w84 <= "1" when w80 = w83 else "0";
    w85 <= w82 or w84;
    w86 <= w85 and p_steps;
    w87 <= w86 and p_side;
    w88 <= n_st when p_steps(0) = '1' else n_w12_d2;
    w89 <= p_kw(14 downto 7);
    w90 <= w89(3 downto 0);
    w91 <= f_row(n_wq, '0', w90, '0', 16);
    w92 <= w89(7 downto 4);
    w93 <= f_row(n_wq, '0', w92, '0', 16);
    w94 <= n_lag_1 & "0000";
    w95 <= f_zx(n_lag_0, 20) + w94;
    w96 <= w95(19 downto 7);
    w97 <= p_fb(16 downto 4);
    w98 <= n_xox(1 downto 1);
    w99 <= p_fa(16 downto 4);
    w100 <= w97 when w98(0) = '1' else w99;
    w101 <= n_xo(0 downto 0);
    w102 <= not p_one;
    w103 <= w101 and w102;
    w104 <= p_fl(16 downto 4);
    w105 <= w100 when w103(0) = '1' else w104;
    w106 <= f_zx(w105, 14) - f_zx(n_lag, 14);
    w107 <= w106(11 downto 0);
    w108 <= n_ph(10 downto 1);
    w109 <= not w108;
    w110 <= w109(3 downto 0);
    w111 <= f_row(w108, '0', w110, '0', 14);
    w112 <= w109(7 downto 4);
    w113 <= f_row(w108, '0', w112, '0', 14);
    w114 <= n_ph_d1(10 downto 1);
    w115 <= not w114;
    w116 <= w115(9 downto 8);
    w117 <= f_row(w114, '0', w116, '0', 12);
    w118 <= n_pb_1 & "0000";
    w119 <= f_zx(n_pb_0, 18) + w118;
    w120 <= n_pb_2 & "00000000";
    w121 <= f_zx(n_pb_s34, 20) + w120;
    w122 <= n_pb(17 downto 8);
    w123 <= p_am(14 downto 5);
    w124 <= w123(3 downto 0);
    w125 <= f_row(w122, '0', w124, '0', 14);
    w126 <= w123(7 downto 4);
    w127 <= f_row(w122, '0', w126, '0', 14);
    w128 <= w123(9 downto 8);
    w129 <= f_row(w122, '0', w128, '0', 12);
    w130 <= n_an_1 & "0000";
    w131 <= f_zx(n_an_0, 18) + w130;
    w132 <= n_an_2_d1 & "00000000";
    w133 <= f_zx(n_an_s39, 20) + w132;
    w134 <= n_an(19 downto 9);
    w135 <= f_zx(w134, 12);
    w136 <= n_ph_d6(11 downto 11);
    w137 <= w135 xor (11 downto 0 => w136(0));
    w138 <= n_ph_d6 when p_spin(0) = '1' else w137;
    w139 <= n_xox_d8(1 downto 1);
    w140 <= w139 xor s_lp;
    w141 <= n_xo_d8(0 downto 0);
    w142 <= s_lp xor w141;
    w143 <= w140 & w142;
    w144 <= f_zx(n_a, 13) + f_zx(w143, 13);
    w145 <= w144(11 downto 0);
    w146 <= n_ad(11 downto 2);
    w147 <= w146(7 downto 0);
    w148 <= w146(8 downto 8);
    w149 <= w147 xor (7 downto 0 => w148(0));
    w150 <= w146(7 downto 0);
    w151 <= w146(8 downto 8);
    w152 <= not w151;
    w153 <= w150 xor (7 downto 0 => w152(0));
    w154 <= n_ad_d2(11 downto 2);
    w155 <= w154(9 downto 9);
    w156 <= w154(8 downto 8);
    w157 <= w155 xor w156;
    w158 <= n_rc xor (11 downto 0 => w157(0));
    w159 <= p_cb(16 downto 4);
    w160 <= n_xox_d11(1 downto 1);
    w161 <= p_ca(16 downto 4);
    w162 <= w159 when w160(0) = '1' else w161;
    w163 <= n_xo_d11(0 downto 0);
    w164 <= w163 and w102;
    w165 <= p_cl(16 downto 4);
    w166 <= w162 when w164(0) = '1' else w165;
    w167 <= f_sx(w158, 13) when p_side(0) = '1' else w166;
    w168 <= w154(9 downto 9);
    w169 <= n_rs xor (11 downto 0 => w168(0));
    w170 <= p_sb(16 downto 4);
    w171 <= p_sa(16 downto 4);
    w172 <= w170 when w160(0) = '1' else w171;
    w173 <= p_sl(16 downto 4);
    w174 <= w172 when w164(0) = '1' else w173;
    w175 <= f_sx(w169, 13) when p_side(0) = '1' else w174;
    w176 <= n_x(22 downto 10);
    w177 <= n_c(3 downto 0);
    w178 <= f_row(w176, '1', w177, '0', 17);
    w179 <= n_c(7 downto 4);
    w180 <= f_row(w176, '1', w179, '0', 17);
    w181 <= n_c(11 downto 8);
    w182 <= f_row(w176, '1', w181, '0', 17);
    w183 <= n_c(12 downto 12);
    w184 <= f_row(w176, '1', w183, '1', 14);
    w185 <= p_ys(13 downto 2);
    w186 <= w185(3 downto 0);
    w187 <= f_row(n_s, '1', w186, '0', 16);
    w188 <= w185(7 downto 4);
    w189 <= f_row(n_s, '1', w188, '0', 16);
    w190 <= n_s(3 downto 0);
    w191 <= f_row(w176, '1', w190, '0', 17);
    w192 <= n_s(7 downto 4);
    w193 <= f_row(w176, '1', w192, '0', 17);
    w194 <= n_s(11 downto 8);
    w195 <= f_row(w176, '1', w194, '0', 17);
    w196 <= n_s(12 downto 12);
    w197 <= f_row(w176, '1', w196, '1', 14);
    w198 <= w185(3 downto 0);
    w199 <= f_row(n_c, '1', w198, '0', 16);
    w200 <= w185(7 downto 4);
    w201 <= f_row(n_c, '1', w200, '0', 16);
    w202 <= n_xc_1 & "0000";
    w203 <= f_sx(n_xc_0, 21) + w202;
    w204 <= n_xc_3 & "0000";
    w205 <= f_sx(n_xc_2, 18) + w204;
    w206 <= w185(11 downto 8);
    w207 <= f_row(n_s_d1, '1', w206, '1', 16);
    w208 <= n_ysx_1 & "0000";
    w209 <= f_sx(n_ysx_0, 20) + w208;
    w210 <= n_xsx_1 & "0000";
    w211 <= f_sx(n_xsx_0, 21) + w210;
    w212 <= n_xsx_3 & "0000";
    w213 <= f_sx(n_xsx_2, 18) + w212;
    w214 <= w185(11 downto 8);
    w215 <= f_row(n_c_d1, '1', w214, '1', 16);
    w216 <= n_yc_1 & "0000";
    w217 <= f_sx(n_yc_0, 20) + w216;
    w218 <= n_xc_s53 & "00000000";
    w219 <= f_sx(n_xc_s52, 26) + w218;
    w220 <= f_sx(w219(25 downto 10), 15);
    w221 <= n_ysx_2 & "00000000";
    w222 <= f_sx(n_ysx_s58, 24) + w221;
    w223 <= f_sx(w222(23 downto 10), 13);
    w224 <= n_xsx_s67 & "00000000";
    w225 <= f_sx(n_xsx_s66, 26) + w224;
    w226 <= f_sx(w225(25 downto 10), 15);
    w227 <= n_yc_2 & "00000000";
    w228 <= f_sx(n_yc_s72, 24) + w227;
    w229 <= f_sx(w228(23 downto 10), 13);
    w230 <= n_xc(13 downto 0);
    w231 <= f_sx(w230, 15) - f_sx(n_ysx, 15);
    w232 <= n_xsx(13 downto 0);
    w233 <= f_sx(w232, 15) + f_sx(n_yc, 15);
    w234 <= p_cu(12 downto 1);
    w235 <= f_zx(w234, 15) + n_u0;
    w236 <= n_q(14 downto 2);
    w237 <= n_q(14 downto 1);
    w238 <= f_sx(w236, 14) when s_sdv(0) = '1' else w237;
    w239 <= ("0" & n_q(13 downto 0)) + ("0" & w238(13 downto 0));
    w240 <= n_q_d1(14 downto 4);
    w241 <= n_q_d1(14 downto 2);
    w242 <= f_sx(w240, 13) when s_sdv(0) = '1' else w241;
    w243 <= f_sx(n_q1, 16) + f_sx(w242, 16);
    w244 <= "11111110000";
    w245 <= w243 + f_zx(w244, 16);
    w246 <= n_u1_d2(13 downto 0);
    w247 <= w246(13 downto 1);
    w248 <= n_xo_d18(0 downto 0);
    w249 <= n_u1_d1(13 downto 0);
    w250 <= w249(13 downto 1);
    w251 <= w247 when w248(0) = '1' else w250;
    w252 <= n_v1_d1(13 downto 0);
    w253 <= w252(13 downto 1);
    w254 <= n_v1(13 downto 0);
    w255 <= w254(13 downto 1);
    w256 <= w253 when w248(0) = '1' else w255;
    w257 <= n_u1_d2(13 downto 0);
    w258 <= w257(13 downto 1);
    w259 <= n_xo_d19(0 downto 0);
    w260 <= n_u1_d3(13 downto 0);
    w261 <= w260(13 downto 1);
    w262 <= w258 when w259(0) = '1' else w261;
    w263 <= n_xox_d19(1 downto 1);
    w264 <= n_u1(13 downto 0);
    w265 <= w264(13 downto 1);
    w266 <= n_u1_d1(13 downto 0);
    w267 <= w266(13 downto 1);
    w268 <= w265 when w259(0) = '1' else w267;
    w269 <= w262 when w263(0) = '1' else w268;
    w270 <= "11";
    w271 <= n_xoxx(0 downto 0);
    w272 <= "1100";
    w273 <= f_zx(w270, 3) when w271(0) = '1' else f_sx(w272, 3);
    w274 <= (f_sx(n_ul, 14) & "1") + (f_sx(w273, 14) & w271);
    w275 <= w274(14 downto 1);
    w276 <= "11";
    w277 <= w271 xor s_lp;
    w278 <= "1100";
    w279 <= f_zx(w276, 3) when w277(0) = '1' else f_sx(w278, 3);
    w280 <= (f_sx(n_vl, 14) & "1") + (f_sx(w279, 14) & w277);
    w281 <= w280(14 downto 1);
    w282 <= n_v1_d2(13 downto 0);
    w283 <= w282(13 downto 1);
    w284 <= n_xo_d20(0 downto 0);
    w285 <= n_v1_d3(13 downto 0);
    w286 <= w285(13 downto 1);
    w287 <= w283 when w284(0) = '1' else w286;
    w288 <= n_xox_d20(1 downto 1);
    w289 <= n_v1(13 downto 0);
    w290 <= w289(13 downto 1);
    w291 <= n_v1_d1(13 downto 0);
    w292 <= w291(13 downto 1);
    w293 <= w290 when w284(0) = '1' else w292;
    w294 <= w287 when w288(0) = '1' else w293;
    w295 <= n_c_v(11 downto 0);
    w296 <= w295(10 downto 5);
    w297 <= not w296;
    w298 <= w295(11 downto 11);
    w299 <= w295(4 downto 4);
    w300 <= f_zx(w296, 7) + f_zx(w299, 7);
    w301 <= w300(5 downto 0);
    w302 <= w297 when w298(0) = '1' else w301;
    w303 <= not w301;
    w304 <= w303 when w298(0) = '1' else w296;
    w305 <= "0";
    w306 <= w295(10 downto 4);
    w307 <= "1111111";
    w308 <= "1" when w306 = w307 else "0";
    w309 <= w295(3 downto 0);
    w310 <= f_zx(w305, 4) when w308(0) = '1' else w309;
    w311 <= w299 xor w298;
    w312 <= w310 xor (3 downto 0 => w311(0));
    w313 <= "1";
    w314 <= w312 & w313;
    w315 <= n_c_u(11 downto 0);
    w316 <= w315(10 downto 5);
    w317 <= not w316;
    w318 <= w315(11 downto 11);
    w319 <= w315(4 downto 4);
    w320 <= f_zx(w316, 7) + f_zx(w319, 7);
    w321 <= w320(5 downto 0);
    w322 <= w317 when w318(0) = '1' else w321;
    w323 <= not w321;
    w324 <= w323 when w318(0) = '1' else w316;
    w325 <= "0";
    w326 <= w315(10 downto 4);
    w327 <= "1111111";
    w328 <= "1" when w326 = w327 else "0";
    w329 <= w315(3 downto 0);
    w330 <= f_zx(w325, 4) when w328(0) = '1' else w329;
    w331 <= w319 xor w318;
    w332 <= w330 xor (3 downto 0 => w331(0));
    w333 <= "1";
    w334 <= w332 & w333;
    w335 <= n_uc_d1(12 downto 1);
    w336 <= "11";
    w337 <= n_xoxxx(1 downto 1);
    w338 <= "11000";
    w339 <= f_sx(w336, 4) when w337(0) = '1' else f_sx(w338, 4);
    w340 <= (f_sx(w335, 13) & "1") + (f_sx(w339, 13) & w337);
    w341 <= w340(13 downto 1);
    w342 <= n_vc(12 downto 2);
    w343 <= "101";
    w344 <= w337 xor s_lp;
    w345 <= "10110";
    w346 <= f_sx(w343, 5) when w344(0) = '1' else w345;
    w347 <= (f_sx(w342, 12) & "1") + (f_sx(w346, 12) & w344);
    w348 <= w347(12 downto 1);
    w349 <= n_c_cv(9 downto 0);
    w350 <= w349(8 downto 5);
    w351 <= not w350;
    w352 <= w349(9 downto 9);
    w353 <= w349(4 downto 4);
    w354 <= f_zx(w350, 5) + f_zx(w353, 5);
    w355 <= w354(3 downto 0);
    w356 <= w351 when w352(0) = '1' else w355;
    w357 <= not w355;
    w358 <= w357 when w352(0) = '1' else w350;
    w359 <= "0";
    w360 <= w349(8 downto 4);
    w361 <= "11111";
    w362 <= "1" when w360 = w361 else "0";
    w363 <= w349(3 downto 0);
    w364 <= f_zx(w359, 4) when w362(0) = '1' else w363;
    w365 <= w353 xor w352;
    w366 <= w364 xor (3 downto 0 => w365(0));
    w367 <= "1";
    w368 <= w366 & w367;
    w369 <= n_c_cu(10 downto 0);
    w370 <= w369(9 downto 5);
    w371 <= not w370;
    w372 <= w369(10 downto 10);
    w373 <= w369(4 downto 4);
    w374 <= f_zx(w370, 6) + f_zx(w373, 6);
    w375 <= w374(4 downto 0);
    w376 <= w371 when w372(0) = '1' else w375;
    w377 <= not w375;
    w378 <= w377 when w372(0) = '1' else w370;
    w379 <= "0";
    w380 <= w369(9 downto 4);
    w381 <= "111111";
    w382 <= "1" when w380 = w381 else "0";
    w383 <= w369(3 downto 0);
    w384 <= f_zx(w379, 4) when w382(0) = '1' else w383;
    w385 <= w373 xor w372;
    w386 <= w384 xor (3 downto 0 => w385(0));
    w387 <= "1";
    w388 <= w386 & w387;
    a_sr0 <= n_c_ve;
    a_sc0 <= n_c_ue;
    a_sc1 <= n_c_uo;
    a_sr1 <= n_c_vo;
    w389 <= f_zx(n_st01, 5) - f_zx(n_st00, 5);
    w390 <= f_zx(n_st11, 5) - f_zx(n_st10, 5);
    w391 <= f_row(n_l_yd0, '1', n_c_uf_d3, '0', 10);
    w392 <= w391(9 downto 1);
    w393 <= f_row(n_l_yd1, '1', n_c_uf_d3, '0', 10);
    w394 <= w393(9 downto 1);
    a_cr0 <= n_c_qe;
    a_cc0 <= n_c_pe;
    w395 <= n_xoxxxx(0 downto 0);
    a_cc1 <= n_c_po;
    a_cr1 <= n_c_qo;
    w396 <= n_st00_d2 & "0000";
    w397 <= f_zx(w396, 10) + f_sx(n_l_ym0, 10);
    w398 <= w397(7 downto 0);
    w399 <= n_st10_d2 & "0000";
    w400 <= f_zx(w399, 10) + f_sx(n_l_ym1, 10);
    w401 <= w400(7 downto 0);
    w402 <= f_sx(n_sc01, 5) - f_sx(n_sc00, 5);
    w403 <= f_sx(n_sc11, 5) - f_sx(n_sc10, 5);
    w404 <= f_zx(n_l_yh1, 9) - f_zx(n_l_yh0, 9);
    w405 <= f_row(n_l_cd0, '1', n_c_pf_d3, '0', 10);
    w406 <= w405(9 downto 1);
    w407 <= f_row(n_l_cd1, '1', n_c_pf_d3, '0', 10);
    w408 <= w407(9 downto 1);
    w409 <= n_c_vf_d6(2 downto 0);
    w410 <= f_row(n_l_ye, '1', w409, '0', 12);
    w411 <= n_c_vf_d6(4 downto 3);
    w412 <= f_row(n_l_ye, '1', w411, '0', 11);
    w413 <= n_sc00_d2 & "0000";
    w414 <= f_sx(w413, 10) + f_sx(n_l_cm0, 10);
    w415 <= w414(7 downto 0);
    w416 <= n_sc10_d2 & "0000";
    w417 <= f_sx(w416, 10) + f_sx(n_l_cm1, 10);
    w418 <= w417(7 downto 0);
    w419 <= n_l_yg_1 & "000";
    w420 <= f_sx(n_l_yg_0, 14) + w419;
    w421 <= w420(13 downto 5);
    w422 <= f_sx(n_l_ch1, 9) - f_sx(n_l_ch0, 9);
    w423 <= f_zx(n_l_yh0_d3, 10) + f_sx(n_l_yg, 10);
    w424 <= w423(7 downto 0);
    w425 <= n_c_qf_d6(2 downto 0);
    w426 <= f_row(n_l_ce, '1', w425, '0', 12);
    w427 <= n_c_qf_d6(4 downto 3);
    w428 <= f_row(n_l_ce, '1', w427, '0', 11);
    w429 <= n_l_cg_1 & "000";
    w430 <= f_sx(n_l_cg_0, 14) + w429;
    w431 <= w430(13 downto 5);
    w432 <= p_g(14 downto 8);
    w433 <= w432(3 downto 0);
    w434 <= f_row(n_l_y, '0', w433, '0', 12);
    w435 <= w432(6 downto 4);
    w436 <= f_row(n_l_y, '0', w435, '0', 11);
    w437 <= f_sx(n_l_ch0_d3, 10) + f_sx(n_l_cg, 10);
    w438 <= w437(7 downto 0);
    w439 <= n_sh_y_1 & "0000";
    w440 <= f_zx(n_sh_y_0, 15) + w439;
    w441 <= w440(14 downto 6);
    w442 <= n_ln(14 downto 10);
    w443 <= n_ln(15 downto 15);
    w444 <= w442 xor (4 downto 0 => w443(0));
    w445 <= "0";
    w446 <= n_sh_y(8 downto 8);
    w447 <= "0" when w446 = 0 else "1";
    w448 <= (others => '0') when w445(0) = '1' else (others => '1') when w447(0) = '1' else f_zx(n_sh_y, 8);
    w449 <= p_gc(14 downto 9);
    w450 <= w449(3 downto 0);
    w451 <= f_row(n_l_c, '1', w450, '0', 12);
    w452 <= w449(5 downto 4);
    w453 <= f_row(n_l_c, '1', w452, '0', 10);
    with n_t5 select w454 <= "10001000" when "00000", "01111000" when "00001", "01101001" when "00010", "01011011" when "00011", "01001111" when "00100", "01000011" when "00101", "00111000" when "00110", "00101110" when "00111", "00100101" when "01000", "00011101" when "01001", "00010110" when "01010", "00010000" when "01011", "00001011" when "01100", "00000111" when "01101", "00000100" when "01110", "00000001" when "01111", "00000000" when "10000", "00000000" when "10001", "00000000" when "10010", "00000000" when "10011", "00000000" when "10100", "00000000" when "10101", "00000000" when "10110", "00000000" when "10111", "00000000" when "11000", "00000000" when "11001", "00000000" when "11010", "00000000" when "11011", "00000000" when "11100", "00000000" when "11101", "00000000" when "11110", "00000000" when "11111", (others => '0') when others;
    w455 <= n_sh_c_1 & "0000";
    w456 <= f_sx(n_sh_c_0, 14) + w455;
    w457 <= w456(13 downto 5);
    w458 <= f_zx(n_sh_ys, 9) - f_zx(n_l0, 9);
    w459 <= w458(8 downto 8);
    w460 <= w458(7 downto 5);
    w461 <= "0" when w460 = 0 else "1";
    w462 <= (others => '0') when w459(0) = '1' else (others => '1') when w461(0) = '1' else f_sx(w458, 5);
    w463 <= "0" when n_sh_c(8 downto 7) = 0 or n_sh_c(8 downto 7) = 3 else "1";
    w464 <= f_sx(n_sh_c, 8) when w463 = "0" else n_sh_c(8) & (6 downto 0 => not n_sh_c(8));
    w465 <= "1" when n_dl < p_a0 else "0";
    w466 <= p_a0 when w465(0) = '1' else n_dl;
    w467 <= "10010";
    w468 <= w467 when n_edge_d38(0) = '1' else n_gm;
    w469 <= "1";
    w470 <= f_zx(w468, 6) + f_zx(w469, 6);
    w471 <= n_gg(3 downto 0);
    w472 <= f_row(n_sh_ys_d3, '0', w471, '0', 12);
    w473 <= n_gg(5 downto 4);
    w474 <= f_row(n_sh_ys_d3, '0', w473, '0', 10);
    w475 <= n_gg(3 downto 0);
    w476 <= f_row(n_sh_cs_d1, '1', w475, '0', 12);
    w477 <= n_gg(5 downto 4);
    w478 <= f_row(n_sh_cs_d1, '1', w477, '0', 10);
    w479 <= n_ly_1 & "0000";
    w480 <= f_zx(n_ly_0, 14) + w479;
    w481 <= f_zx(w480(13 downto 5), 8);
    w482 <= n_lc_1 & "0000";
    w483 <= f_sx(n_lc_0, 14) + w482;
    w484 <= f_sx(w483(13 downto 5), 8);
    w485 <= (0 => p_av(47));
    w486 <= n_ly when w485(0) = '1' else n_yo_d1;
    w487 <= (0 => p_av(48));
    w488 <= n_ko when w487(0) = '1' else n_z_k_d3;
    w489 <= (0 => p_av(52));
    w490 <= n_yo_d4 when w489(0) = '1' else n_yo_d2;
    w491 <= (0 => p_av(53));
    w492 <= n_z_k_d4 when w491(0) = '1' else n_z_k;
    w493 <= f_zx(n_yo_d3, 9) + f_zx(n_z_l, 9);
    w494 <= f_sx(n_z_k_d1, 9) + f_sx(n_z_m, 9);
    w495 <= n_yo_d5 & "0";
    w496 <= f_zx(n_z_a, 10) + f_zx(w495, 10);
    w497 <= n_z_k_d4 & "0";
    w498 <= f_sx(n_z_ca, 10) + f_sx(w497, 10);
    w499 <= w498(9 downto 3);
    w500 <= f_sx(w499, 8);
    w501 <= n_z_s & "0";
    w502 <= f_zx(w501, 12) + f_zx(n_z_s, 12);
    w503 <= n_z_s(9 downto 1);
    w504 <= n_z_3 & "0";
    w505 <= w504 + f_zx(n_z_0, 13);
    w506 <= "1000000000";
    w507 <= w505 + f_zx(w506, 13);
    w508 <= w507(12 downto 3);
    w509 <= (0 => p_av(55));
    w510 <= "1000000";
    w511 <= w508 when w509(0) = '1' else f_zx(w510, 10);
    w512 <= n_xoxxxxx(0 downto 0);
    w513 <= f_sx(n_z_c_d2, 7) when w512(0) = '1' else f_sx(n_z_c_d1, 7);
    w514 <= f_sx(w513, 8);
    w515 <= w514(7 downto 7);
    w516 <= not w515;
    w517 <= w514(6 downto 0);
    w518 <= "0";
    w519 <= "0";
    w520 <= w516 & w517 & w518 & w519;
    w521 <= "1000000000";
    w522 <= w520 when w509(0) = '1' else w521;
    w523 <= f_sx(n_z_c_d1, 7) when w512(0) = '1' else f_sx(n_z_c, 7);
    w524 <= f_sx(w523, 8);
    w525 <= w524(7 downto 7);
    w526 <= not w525;
    w527 <= w524(6 downto 0);
    w528 <= "0";
    w529 <= "0";
    w530 <= w526 & w527 & w528 & w529;
    w531 <= "1000000000";
    w532 <= w530 when w509(0) = '1' else w531;

    p_pipe : process(clk)
    begin
        if rising_edge(clk) then
            if o_sh = '1' then p_sh <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_sy = '1' then p_sy <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_cam = '1' then p_cam <= f_put(c_a, 5, 0); end if;
            if o_one = '1' then p_one <= f_put(c_a, 1, 0); end if;
            if o_cl = '1' then p_cl <= f_put(c_a, 17, 0); end if;
            if o_ca = '1' then p_ca <= f_put(c_a, 17, 0); end if;
            if o_cb = '1' then p_cb <= f_put(c_a, 17, 0); end if;
            if o_sl = '1' then p_sl <= f_put(c_a, 17, 0); end if;
            if o_sa = '1' then p_sa <= f_put(c_a, 17, 0); end if;
            if o_sb = '1' then p_sb <= f_put(c_a, 17, 0); end if;
            if o_spin = '1' then p_spin <= f_put(c_a, 1, 0); end if;
            if o_side = '1' then p_side <= f_put(c_a, 1, 0); end if;
            if o_tie = '1' then p_tie <= f_put(c_a, 1, 0); end if;
            if o_steps = '1' then p_steps <= f_put(c_a, 1, 0); end if;
            if o_kw = '1' then p_kw <= f_put(c_a, 15, 0); end if;
            if o_fl = '1' then p_fl <= f_put(c_a, 17, 0); end if;
            if o_fa = '1' then p_fa <= f_put(c_a, 17, 0); end if;
            if o_fb = '1' then p_fb <= f_put(c_a, 17, 0); end if;
            if o_am = '1' then p_am <= f_put(c_a, 15, 0); end if;
            if o_ys = '1' then p_ys <= f_put(c_a, 14, 0); end if;
            if o_cu = '1' then p_cu <= f_put(c_a, 13, 0); end if;
            if o_g = '1' then p_g <= f_put(c_a, 15, 0); end if;
            if o_gc = '1' then p_gc <= f_put(c_a, 15, 0); end if;
            if o_a0 = '1' then p_a0 <= f_put(c_a, 5, 0); end if;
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
            if o_w_0 = '1' then r_w0 <= f_put(c_a, 16, 0); end if;
            if o_w_s = '1' then r_w <= f_put(c_a, 16, 0); end if;
            if p_ax(3) = '1' then n_w <= n_w + r_w; else n_w <= r_w0; end if;
            n_x_my <= w55;
            n_x_mc <= w57;
            n_w12 <= w62;
            n_w12_d1 <= n_w12;
            n_w12_d2 <= n_w12_d1;
            n_x_ty <= w66;
            n_x_tc <= w70;
            n_e18 <= w73;
            n_x_wy <= w75;
            n_x_wc <= w77;
            n_st <= w79;
            n_edge <= w87;
            n_edge_d1 <= n_edge;
            n_edge_d2 <= n_edge_d1;
            n_edge_d3 <= n_edge_d2;
            n_edge_d4 <= n_edge_d3;
            n_edge_d5 <= n_edge_d4;
            n_edge_d6 <= n_edge_d5;
            n_edge_d7 <= n_edge_d6;
            n_edge_d8 <= n_edge_d7;
            n_edge_d9 <= n_edge_d8;
            n_edge_d10 <= n_edge_d9;
            n_edge_d11 <= n_edge_d10;
            n_edge_d12 <= n_edge_d11;
            n_edge_d13 <= n_edge_d12;
            n_edge_d14 <= n_edge_d13;
            n_edge_d15 <= n_edge_d14;
            n_edge_d16 <= n_edge_d15;
            n_edge_d17 <= n_edge_d16;
            n_edge_d18 <= n_edge_d17;
            n_edge_d19 <= n_edge_d18;
            n_edge_d20 <= n_edge_d19;
            n_edge_d21 <= n_edge_d20;
            n_edge_d22 <= n_edge_d21;
            n_edge_d23 <= n_edge_d22;
            n_edge_d24 <= n_edge_d23;
            n_edge_d25 <= n_edge_d24;
            n_edge_d26 <= n_edge_d25;
            n_edge_d27 <= n_edge_d26;
            n_edge_d28 <= n_edge_d27;
            n_edge_d29 <= n_edge_d28;
            n_edge_d30 <= n_edge_d29;
            n_edge_d31 <= n_edge_d30;
            n_edge_d32 <= n_edge_d31;
            n_edge_d33 <= n_edge_d32;
            n_edge_d34 <= n_edge_d33;
            n_edge_d35 <= n_edge_d34;
            n_edge_d36 <= n_edge_d35;
            n_edge_d37 <= n_edge_d36;
            n_edge_d38 <= n_edge_d37;
            n_wq <= w88;
            n_lag_0 <= w91;
            n_lag_1 <= w93;
            if p_ax(9) = '1' then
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
            n_xo_d8 <= n_xo_d7;
            n_xo_d9 <= n_xo_d8;
            n_xo_d10 <= n_xo_d9;
            n_xo_d11 <= n_xo_d10;
            n_xo_d12 <= n_xo_d11;
            n_xo_d13 <= n_xo_d12;
            n_xo_d14 <= n_xo_d13;
            n_xo_d15 <= n_xo_d14;
            n_xo_d16 <= n_xo_d15;
            n_xo_d17 <= n_xo_d16;
            n_xo_d18 <= n_xo_d17;
            n_xo_d19 <= n_xo_d18;
            n_xo_d20 <= n_xo_d19;
            if p_ax(9) = '1' then
                n_xox <= n_xox + 1;
            else
                n_xox <= to_unsigned(2, 2);
            end if;
            n_xox_d1 <= n_xox;
            n_xox_d2 <= n_xox_d1;
            n_xox_d3 <= n_xox_d2;
            n_xox_d4 <= n_xox_d3;
            n_xox_d5 <= n_xox_d4;
            n_xox_d6 <= n_xox_d5;
            n_xox_d7 <= n_xox_d6;
            n_xox_d8 <= n_xox_d7;
            n_xox_d9 <= n_xox_d8;
            n_xox_d10 <= n_xox_d9;
            n_xox_d11 <= n_xox_d10;
            n_xox_d12 <= n_xox_d11;
            n_xox_d13 <= n_xox_d12;
            n_xox_d14 <= n_xox_d13;
            n_xox_d15 <= n_xox_d14;
            n_xox_d16 <= n_xox_d15;
            n_xox_d17 <= n_xox_d16;
            n_xox_d18 <= n_xox_d17;
            n_xox_d19 <= n_xox_d18;
            n_xox_d20 <= n_xox_d19;
            n_lag <= w96;
            n_ph <= w107;
            n_ph_d1 <= n_ph;
            n_ph_d2 <= n_ph_d1;
            n_ph_d3 <= n_ph_d2;
            n_ph_d4 <= n_ph_d3;
            n_ph_d5 <= n_ph_d4;
            n_ph_d6 <= n_ph_d5;
            n_pb_0 <= w111;
            n_pb_1 <= w113;
            n_pb_2 <= w117;
            n_pb_s34 <= w119;
            n_pb <= w121;
            n_an_0 <= w125;
            n_an_1 <= w127;
            n_an_2 <= w129;
            n_an_2_d1 <= n_an_2;
            n_an_s39 <= w131;
            n_an <= w133;
            n_a <= w138;
            n_ad <= w145;
            n_ad_d1 <= n_ad;
            n_ad_d2 <= n_ad_d1;
            q_rs <= unsigned(C_rs(to_integer(w149)));
            n_rs <= q_rs;
            q_rc <= unsigned(C_rc(to_integer(w153)));
            n_rc <= q_rc;
            n_c <= w167;
            n_c_d1 <= n_c;
            n_s <= w175;
            n_s_d1 <= n_s;
            if o_x_0 = '1' then r_x0 <= f_put(c_a, 23, 8); end if;
            if o_x_s = '1' then r_x <= f_put(c_a, 23, 0); end if;
            if p_ax(21) = '1' then n_x <= n_x + r_x; else n_x <= r_x0; end if;
            n_xc_0 <= w178;
            n_xc_1 <= w180;
            n_xc_2 <= w182;
            n_xc_3 <= w184;
            n_ysx_0 <= w187;
            n_ysx_1 <= w189;
            n_xsx_0 <= w191;
            n_xsx_1 <= w193;
            n_xsx_2 <= w195;
            n_xsx_3 <= w197;
            n_yc_0 <= w199;
            n_yc_1 <= w201;
            n_xc_s52 <= w203;
            n_xc_s53 <= w205;
            n_ysx_2 <= w207;
            n_ysx_s58 <= w209;
            n_xsx_s66 <= w211;
            n_xsx_s67 <= w213;
            n_yc_2 <= w215;
            n_yc_s72 <= w217;
            n_xc <= w220;
            n_ysx <= w223;
            n_xsx <= w226;
            n_yc <= w229;
            n_u0 <= w231;
            n_q <= w233;
            n_q_d1 <= n_q;
            n_u1 <= w235;
            n_u1_d1 <= n_u1;
            n_u1_d2 <= n_u1_d1;
            n_u1_d3 <= n_u1_d2;
            n_q1 <= w239;
            n_v1 <= w245;
            n_v1_d1 <= n_v1;
            n_v1_d2 <= n_v1_d1;
            n_v1_d3 <= n_v1_d2;
            n_ul <= w251;
            n_vl <= w256;
            if p_ax(28) = '1' then
                n_xoxx <= n_xoxx + 1;
            else
                n_xoxx <= to_unsigned(2, 2);
            end if;
            n_uc <= w269;
            n_uc_d1 <= n_uc;
            n_c_u <= w275;
            n_c_v <= w281;
            n_vc <= w294;
            if p_ax(30) = '1' then
                n_xoxxx <= n_xoxxx + 1;
            else
                n_xoxxx <= to_unsigned(2, 2);
            end if;
            n_c_ve <= w302;
            n_c_vo <= w304;
            n_c_vf <= w314;
            n_c_vf_d1 <= n_c_vf;
            n_c_vf_d2 <= n_c_vf_d1;
            n_c_vf_d3 <= n_c_vf_d2;
            n_c_vf_d4 <= n_c_vf_d3;
            n_c_vf_d5 <= n_c_vf_d4;
            n_c_vf_d6 <= n_c_vf_d5;
            n_c_ue <= w322;
            n_c_uo <= w324;
            n_c_uf <= w334;
            n_c_uf_d1 <= n_c_uf;
            n_c_uf_d2 <= n_c_uf_d1;
            n_c_uf_d3 <= n_c_uf_d2;
            n_c_cu <= w341;
            n_c_cv <= w348;
            n_c_qe <= w356;
            n_c_qo <= w358;
            n_c_qf <= w368;
            n_c_qf_d1 <= n_c_qf;
            n_c_qf_d2 <= n_c_qf_d1;
            n_c_qf_d3 <= n_c_qf_d2;
            n_c_qf_d4 <= n_c_qf_d3;
            n_c_qf_d5 <= n_c_qf_d4;
            n_c_qf_d6 <= n_c_qf_d5;
            n_c_pe <= w376;
            n_c_po <= w378;
            n_c_pf <= w388;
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
            n_l_yd0 <= w389;
            n_l_yd1 <= w390;
            if p_ax(33) = '1' then
                n_xoxxxx <= n_xoxxxx + 1;
            else
                n_xoxxxx <= to_unsigned(2, 2);
            end if;
            n_l_ym0 <= w392;
            n_l_ym1 <= w394;
            if h_c(0) = '0' and w395(0) = '1' then n_sc00 <= unsigned(q_c00(3 downto 0)); elsif h_c(0) = '0' and w395(0) = '0' then n_sc00 <= unsigned(q_c00(7 downto 4)); end if;
            n_sc00_d1 <= n_sc00;
            n_sc00_d2 <= n_sc00_d1;
            if h_c(1) = '0' and w395(0) = '1' then n_sc01 <= unsigned(q_c01(3 downto 0)); elsif h_c(1) = '0' and w395(0) = '0' then n_sc01 <= unsigned(q_c01(7 downto 4)); end if;
            if h_c(2) = '0' and w395(0) = '1' then n_sc10 <= unsigned(q_c10(3 downto 0)); elsif h_c(2) = '0' and w395(0) = '0' then n_sc10 <= unsigned(q_c10(7 downto 4)); end if;
            n_sc10_d1 <= n_sc10;
            n_sc10_d2 <= n_sc10_d1;
            if h_c(3) = '0' and w395(0) = '1' then n_sc11 <= unsigned(q_c11(3 downto 0)); elsif h_c(3) = '0' and w395(0) = '0' then n_sc11 <= unsigned(q_c11(7 downto 4)); end if;
            n_l_yh0 <= w398;
            n_l_yh0_d1 <= n_l_yh0;
            n_l_yh0_d2 <= n_l_yh0_d1;
            n_l_yh0_d3 <= n_l_yh0_d2;
            n_l_yh1 <= w401;
            n_l_cd0 <= w402;
            n_l_cd1 <= w403;
            n_l_ye <= w404;
            n_l_cm0 <= w406;
            n_l_cm1 <= w408;
            n_l_yg_0 <= w410;
            n_l_yg_1 <= w412;
            n_l_ch0 <= w415;
            n_l_ch0_d1 <= n_l_ch0;
            n_l_ch0_d2 <= n_l_ch0_d1;
            n_l_ch0_d3 <= n_l_ch0_d2;
            n_l_ch1 <= w418;
            n_l_yg <= w421;
            n_l_ce <= w422;
            n_l_y <= w424;
            n_l_cg_0 <= w426;
            n_l_cg_1 <= w428;
            n_l_cg <= w431;
            n_sh_y_0 <= w434;
            n_sh_y_1 <= w436;
            if o_ln_0 = '1' then r_ln0 <= f_put(c_a, 16, 0); end if;
            if o_ln_s = '1' then r_ln <= f_put(c_a, 16, 0); end if;
            if p_ax(40) = '1' then n_ln <= n_ln + r_ln; else n_ln <= r_ln0; end if;
            n_l_c <= w438;
            n_sh_y <= w441;
            n_t5 <= w444;
            n_sh_ys <= w448;
            n_sh_ys_d1 <= n_sh_ys;
            n_sh_ys_d2 <= n_sh_ys_d1;
            n_sh_ys_d3 <= n_sh_ys_d2;
            n_sh_c_0 <= w451;
            n_sh_c_1 <= w453;
            n_l0 <= w454;
            n_sh_c <= w457;
            n_dl <= w462;
            n_sh_cs <= w464;
            n_sh_cs_d1 <= n_sh_cs;
            n_gm <= w466;
            n_gg <= w470;
            n_ly_0 <= w472;
            n_ly_1 <= w474;
            n_lc_0 <= w476;
            n_lc_1 <= w478;
            n_ly <= w481;
            n_lc <= w484;
            n_yo <= w486;
            n_yo_d1 <= n_yo;
            n_yo_d2 <= n_yo_d1;
            n_yo_d3 <= n_yo_d2;
            n_yo_d4 <= n_yo_d3;
            n_yo_d5 <= n_yo_d4;
            n_ko <= n_lc;
            n_z_k <= w488;
            n_z_k_d1 <= n_z_k;
            n_z_k_d2 <= n_z_k_d1;
            n_z_k_d3 <= n_z_k_d2;
            n_z_k_d4 <= n_z_k_d3;
            n_z_l <= w490;
            n_z_m <= w492;
            n_z_a <= w493;
            n_z_ca <= w494;
            n_z_s <= w496;
            n_z_c <= w500;
            n_z_c_d1 <= n_z_c;
            n_z_c_d2 <= n_z_c_d1;
            n_z_3 <= w502;
            n_z_0 <= w503;
            if p_ax(55) = '1' then
                n_xoxxxxx <= n_xoxxxxx + 1;
            else
                n_xoxxxxx <= to_unsigned(2, 2);
            end if;
            n_oy <= w511;
            n_ou <= w522;
            n_ov <= w532;
        end if;
    end process;

    data_out.y       <= std_logic_vector(n_oy);
    data_out.u       <= std_logic_vector(n_ou);
    data_out.v       <= std_logic_vector(n_ov);
    data_out.avid    <= p_av(C_T);
    data_out.field_n <= s_syo(2);
    data_out.vsync_n <= s_syo(1);
    data_out.hsync_n <= s_syo(0);

end architecture propeller;
