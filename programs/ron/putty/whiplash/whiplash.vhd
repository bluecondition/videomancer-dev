-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Whiplash
-- Author:              czartroniks
--
-- The picture cracked like a whip. The hand at its top jerks to one side, again and again, and the bend runs down the picture as a wave that swings and dies
-- away. Every line keeps its full sharpness; it is only moved sideways.
--
-- Engine:
--   picture  the line before the one that is drawn, in block RAM, read at any place (every pixel's brightness; colour and a softer brightness by groups of four)
--   whip     the hand is a spring that gets a blow: two numbers turned and damped 30 times a second. Its last 128 places are kept in the processor's memory. A line
--            lies where the hand was a moment ago: the further down, the longer ago. Smooth curves (quadratic B-splines) between the samples
--   split    red travels a little slower than the rest; blue is read as far to the other side
--
-- Latency: 32 clocks in every mode. processing_delay_clks = 32.
--
-- Controls:
--   registers_in(0)     K1  Tempo         how often it is cracked
--   registers_in(1)     K2  Wave Speed    a slow wave that winds down the picture, or a stiff one that is through in a moment
--   registers_in(2)     K3  Ringing       one soft swing, or a fast one that goes on and on
--   registers_in(3)     K4  Colour Split  red and blue run down slower and faster than the rest
--   registers_in(4)     K5  Loose End     held alike everywhere, or loose at the far end
--   registers_in(5)     K6  Camera        strength of the camera over the printed test sheet
--   registers_in(6)(0)  S7  Hand          Above / Below: where the hand is
--   registers_in(6)(1)  S8  Bands         One Strip / Crosswise: every other band of the picture swings the other way
--   registers_in(6)(2)  S9  Follow        Cracks Only / Movement: whatever moves in the picture shakes the hand
--   registers_in(6)(3)  S10 Shiver        Off / On: small ripples run down all the time
--   registers_in(6)(4)  S11 Source        Video / Osc: the test sheet alone
--   registers_in(7)     P12 Crack         how hard it is cracked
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

architecture whiplash of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 32;
    constant C_T  : natural := 28;    -- the pipeline's last clock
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

    -- the syncs wait in block RAM
    type t_sy is array (0 to 511) of std_logic_vector(2 downto 0);
    signal r_sy   : t_sy := (others => (others => '0'));
    signal q_sy, s_syo : std_logic_vector(2 downto 0) := (others => '1');
    signal s_wp   : unsigned(8 downto 0) := (others => '0');
    signal s_rp   : unsigned(8 downto 0) := to_unsigned(512 - C_T - 1, 9);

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
    --| hist = [0] * 128
    --| pxt = [32767, 32767, 21845, 12288, 12288, 12288, 12288]
    --| px = pxt[i]
    --| g1 = g1 + ((k1 - g1) >> 2)
    --| g2 = g2 + ((k2 - g2) >> 2)
    --| g3 = g3 + ((k3 - g3) >> 2)
    --| g4 = g4 + ((k4 - g4) >> 2)
    --| g5 = g5 + ((k5 - g5) >> 2)
    --| g12 = g12 + ((p12 - g12) >> 2)
    --| # the hand: a spring. How far it turns in 1/30 s (32768: half a turn), what is left of it after that
    --| an = g3 * 0.23343 + 2782
    --| q = g3 * 0.1231 + 27554
    --| sn = sin(an) * q
    --| cn = sin(16384 - an) * q
    --| ka = 5120 - g3 * 0.02812
    --| ci = (g1 * g1) * 0.06534 + 262
    --| mv = 0
    --| if s9 < 0:
    --|     mv = min(ext, 3277)
    --| ts = ts + (fs >> 1)
    --| while ts >= 10240:
    --|     ts = ts - 10240
    --|     p = sa * cn + sb * sn
    --|     sb = sb * cn - sa * sn
    --|     sa = p
    --|     rp = rp + ci
    --|     if rp >= 16384:
    --|         rp = rp + -32768
    --|         rn = raw(rn + 25173)
    --|         z = (abs(rn) * 0.38 + 20316) * ka
    --|         if rn < 0:
    --|             z = 0 - z
    --|         sb = sb + z
    --|     rm = raw(rm + 5910)
    --|     z = sin(rm) * mv + sa
    --|     if s10 < 0:
    --|         # the hand trembles
    --|         ph1 = raw(ph1 + 5024)
    --|         ph2 = raw(ph2 + 8956)
    --|         z = sin(ph1) * 0.022 + z
    --|         z = sin(ph2) * 0.01 + z
    --|     hp = hp + 1
    --|     hist[hp] = z
    --| # the wave: its speed (32768: 3.2 heights a second), samples a line (x 32768)
    --| c = (g2 * g2) * 0.86875 + 4301
    --| d1 = div(lp * 2.2227, c)
    --| d0 = (d1 * g4) * 0.1905 + d1
    --| tl = div(2400, c)
    --| tf = ts * 3.2
    --| if s7 < 0:
    --|     dr = 1
    --|     w0 = below((tl * g4) * 0.1905 + tl)
    --|     i0 = j
    --|     w1 = below(tl)
    --|     i1 = j
    --| else:
    --|     dr = 0 - 1
    --|     i0 = hp
    --|     i1 = hp
    --|     w0 = 0 - tf
    --|     w1 = w0
    --| w0 = w0 + (d0 >> 1)
    --| w1 = w1 + (d1 >> 1)
    --| # how far it swings (x 16): hardly more than the length of its wave allows; then in pixels x 32
    --| q = ((g12 * 0.30274 + 3360) * g12 + 48) >> 1
    --| p = div(c * 0.20543, g3 * 0.6875 + 8192)
    --| am = (div(q, q + (p >> 1)) * p) * 1.3
    --| kg = (am * tl) * 1.8207                # (and the light on the bend: the slope of the strip)
    --| am = (am * px) << 1
    --| lim = px * 0.23193
    --| lin = 0 - lim
    --| k5a = g5 * 0.75
    --| k5b = 16384 - g5 * 0.35
    --| bl = lp >> 1
    --| sg = 1
    --| y = (lp >> 3) - 17280
    --| dy = lp >> 2
    --| while True:
    --|     v = y * 0.94815 + 16383
    --|     if dr >= 0:
    --|         v = 32767 - v
    --|     v = (v * v) * k5a + k5b
    --|     e = 128
    --|     if s8 < 0:
    --|         # bands of 20 units, every other one the other way; a shadow along their upper edges
    --|         if sg < 0:
    --|             v = 0 - v
    --|         if bl < 256:
    --|             e = 72
    --|         bl = bl + lp
    --|         if bl >= 2560:
    --|             bl = bl - 2560
    --|             sg = 0 - sg
    --|     a = v * am
    --|     s0 = whip(i0, w0)
    --|     s1 = whip(i1, w1)
    --|     w0 = w0 + d0
    --|     if w0 >= 0:
    --|         w0 = w0 + -32768
    --|         i0 = i0 + dr
    --|     w1 = w1 + d1
    --|     if w1 >= 0:
    --|         w1 = w1 + -32768
    --|         i1 = i1 + dr
    --|     q = ((z + z) * v) * kg
    --|     h = abs(abs(q) - 38)
    --|     h = max(44 - h - h - h, 0)
    --|     q = max(min(0 - q, 58), -54) + e
    --|     p = q * 0.1161
    --|     f = min(abs(s1 - s0) * 0.55, 11)
    --|     sqv = y * y + x0 + srt
    --|     wait()
    --|     sy = y
    --|     sh = y + sht
    --|     sq = sqv
    --|     u_0 = -16 - s1 - s1
    --|     u_s = 8
    --|     pr = 0 - s0
    --|     pb = (s0 - s1) - s1
    --|     g = q
    --|     gk = p
    --|     hl = h
    --|     kf = f
    --|     y = y + dy
    --| def whip(i, w):
    --|     # where the strip is at sample i and w (-32768 .. 0) after it; z: half its slope
    --|     global z
    --|     p = hist[i]
    --|     i = i + dr
    --|     q = hist[i]
    --|     i = i + dr
    --|     r = hist[i]
    --|     f = r - q
    --|     z = (p - q + f) * w + f
    --|     return max(min(((z + f) * w + q + r) * a, lim), lin)
    --| def below(t):
    --|     # t samples (x 256) before the newest one -> sample j, w after it
    --|     global j
    --|     k = t >> 8
    --|     j = hp - 3 - k
    --|     w = tf - ((t - (k << 8)) << 7)
    --|     if w >= 0:
    --|         w = w + -32768
    --|         j = j + 1
    --|     return w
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
        x"080D", x"836F", x"8803", x"0778", x"8377", x"0770", x"837F", x"02D3",  -- 000
        x"880A", x"080C", x"D010", x"0805", x"42D4", x"12D5", x"42D6", x"880A",  -- 008
        x"0807", x"42D7", x"8284", x"0285", x"3284", x"8285", x"0807", x"42D8",  -- 016
        x"8284", x"0286", x"3284", x"8286", x"036F", x"8803", x"0768", x"8287",  -- 024
        x"0800", x"3288", x"42D9", x"1288", x"8288", x"0801", x"3289", x"42D9",  -- 032
        x"1289", x"8289", x"0802", x"328A", x"42D9", x"128A", x"828A", x"0803",  -- 040
        x"328B", x"42D9", x"128B", x"828B", x"0804", x"328C", x"42D9", x"128C",  -- 048
        x"828C", x"0806", x"328D", x"42D9", x"128D", x"828D", x"028A", x"42DA",  -- 056
        x"12DB", x"828E", x"028A", x"42DC", x"12DD", x"828F", x"028E", x"8290",  -- 064
        x"02DE", x"821A", x"C1FC", x"428F", x"8291", x"02D4", x"328E", x"8290",  -- 072
        x"02DF", x"821A", x"C1FC", x"428F", x"8292", x"028A", x"42E0", x"8284",  -- 080
        x"02E1", x"3284", x"8293", x"0288", x"4288", x"42E2", x"12E3", x"8294",  -- 088
        x"02D3", x"8295", x"080A", x"E06A", x"080F", x"32E4", x"D068", x"02D3",  -- 096
        x"12E4", x"8295", x"0807", x"42D4", x"1296", x"8296", x"0296", x"32E5",  -- 104
        x"D0CE", x"0296", x"32E5", x"8296", x"0297", x"4291", x"8284", x"0298",  -- 112
        x"4292", x"1284", x"8299", x"0298", x"4291", x"8284", x"0297", x"4292",  -- 120
        x"3284", x"8297", x"0299", x"8298", x"029A", x"1294", x"829A", x"32D4",  -- 128
        x"D09F", x"029A", x"12E6", x"829A", x"029B", x"12E7", x"8284", x"0284",  -- 136
        x"829B", x"E093", x"42E6", x"42E8", x"12E9", x"4293", x"829C", x"029B",  -- 144
        x"E09C", x"02D3", x"329C", x"829C", x"0297", x"129C", x"8297", x"029D",  -- 152
        x"12EA", x"8284", x"0284", x"829D", x"8290", x"02EB", x"821A", x"C1FC",  -- 160
        x"4295", x"1298", x"829C", x"080B", x"E0C7", x"029E", x"12EC", x"8284",  -- 168
        x"0284", x"829E", x"029F", x"12ED", x"8284", x"0284", x"829F", x"029E",  -- 176
        x"8290", x"02EE", x"821A", x"C1FC", x"42EF", x"129C", x"829C", x"029F",  -- 184
        x"8290", x"02F0", x"821A", x"C1FC", x"42F1", x"129C", x"829C", x"02A0",  -- 192
        x"12F2", x"82A0", x"8803", x"029C", x"8780", x"C06E", x"0289", x"4289",  -- 200
        x"42F3", x"12F4", x"82A1", x"0377", x"42F5", x"1377", x"1810", x"82A2",  -- 208
        x"02A1", x"82A3", x"02F6", x"8237", x"C21B", x"82A4", x"428B", x"42F7",  -- 216
        x"12A4", x"82A5", x"02F8", x"82A2", x"02A1", x"82A3", x"02F9", x"8237",  -- 224
        x"C21B", x"82A6", x"0296", x"42FA", x"1296", x"1810", x"82A7", x"0808",  -- 232
        x"E107", x"02F2", x"82A8", x"02A6", x"428B", x"42F7", x"12A6", x"82A9",  -- 240
        x"02FB", x"825D", x"C238", x"82AA", x"02AB", x"82AC", x"02A6", x"82A9",  -- 248
        x"02FC", x"825D", x"C238", x"82AD", x"02AB", x"82AE", x"C110", x"02FD",  -- 256
        x"82A8", x"02A0", x"82AC", x"82AE", x"02D3", x"32A7", x"82AA", x"82AD",  -- 264
        x"02A5", x"42D4", x"12AA", x"82AA", x"02A4", x"42D4", x"12AD", x"82AD",  -- 272
        x"028D", x"42FE", x"12FF", x"428D", x"1300", x"42D4", x"828F", x"02A1",  -- 280
        x"4301", x"8284", x"028A", x"4302", x"12D9", x"82A3", x"0284", x"82A2",  -- 288
        x"0303", x"8237", x"C21B", x"8299", x"028F", x"8284", x"0299", x"42D4",  -- 296
        x"128F", x"82A3", x"0284", x"82A2", x"0304", x"8237", x"C21B", x"4299",  -- 304
        x"82AF", x"4305", x"12AF", x"82B0", x"42A6", x"8284", x"4306", x"1284",  -- 312
        x"82B1", x"02B0", x"4287", x"1810", x"82B0", x"0287", x"4307", x"82B2",  -- 320
        x"02D3", x"32B2", x"82B3", x"028C", x"4308", x"82B4", x"028C", x"4309",  -- 328
        x"8284", x"02D4", x"3284", x"82B5", x"0377", x"42D4", x"82B6", x"02F2",  -- 336
        x"82B7", x"0377", x"430A", x"330B", x"82B8", x"0377", x"42D9", x"82B9",  -- 344
        x"02B8", x"430C", x"130D", x"82BA", x"02A8", x"D169", x"030E", x"32BA",  -- 352
        x"82BA", x"02BA", x"42BA", x"42B4", x"12B5", x"82BA", x"030F", x"82BB",  -- 360
        x"0809", x"E187", x"02B7", x"E177", x"02D3", x"32BA", x"82BA", x"02B6",  -- 368
        x"3310", x"E17C", x"0311", x"82BB", x"02B6", x"1377", x"82B6", x"3312",  -- 376
        x"D187", x"02B6", x"3312", x"82B6", x"02D3", x"32B7", x"82B7", x"02BA",  -- 384
        x"42B0", x"82BC", x"02AC", x"82BD", x"02AA", x"82BE", x"0313", x"8283",  -- 392
        x"C25E", x"82BF", x"02AE", x"82BD", x"02AD", x"82BE", x"0314", x"8283",  -- 400
        x"C25E", x"82C0", x"02AA", x"12A5", x"82AA", x"D1A3", x"12E6", x"82AA",  -- 408
        x"02AC", x"12A8", x"82AC", x"02AD", x"12A4", x"82AD", x"D1AC", x"12E6",  -- 416
        x"82AD", x"02AE", x"12A8", x"82AE", x"029C", x"129C", x"42BA", x"42B1",  -- 424
        x"828F", x"E1B3", x"42E6", x"3315", x"E1B6", x"42E6", x"82C1", x"0316",  -- 432
        x"32C1", x"32C1", x"32C1", x"E1BD", x"02D3", x"82C1", x"02D3", x"328F",  -- 440
        x"3317", x"D1C3", x"02D3", x"1317", x"3318", x"E1C7", x"02D3", x"1318",  -- 448
        x"12BB", x"828F", x"4319", x"8299", x"02C0", x"32BF", x"E1D0", x"42E6",  -- 456
        x"431A", x"331B", x"D1D4", x"02D3", x"131B", x"82C2", x"02B8", x"42B8",  -- 464
        x"137F", x"1286", x"82C3", x"A000", x"02B8", x"8806", x"1285", x"8805",  -- 472
        x"02C3", x"8809", x"031C", x"32C0", x"32C0", x"8811", x"031D", x"880C",  -- 480
        x"02D3", x"32BF", x"8821", x"02BF", x"32C0", x"32C0", x"8812", x"028F",  -- 488
        x"8822", x"0299", x"8841", x"02C1", x"8818", x"02C2", x"8814", x"02B8",  -- 496
        x"12B9", x"82B8", x"C160", x"C1FB", x"0290", x"32D4", x"D203", x"030E",  -- 504
        x"3290", x"8290", x"C209", x"0290", x"331E", x"E209", x"02E6", x"3290",  -- 512
        x"8290", x"0290", x"1290", x"8290", x"4290", x"82C4", x"431F", x"82C5",  -- 520
        x"0320", x"32C5", x"42C4", x"82C6", x"0321", x"32C6", x"82C7", x"0290",  -- 528
        x"42C7", x"1810", x"C1FC", x"02D3", x"82C8", x"0322", x"82C9", x"02D3",  -- 536
        x"32C9", x"E236", x"02C8", x"12C8", x"82C8", x"02A2", x"12A2", x"32A3",  -- 544
        x"82CA", x"D22F", x"82A2", x"02C8", x"12F2", x"82C8", x"C232", x"02A2",  -- 552
        x"12A2", x"82A2", x"02C9", x"32F2", x"82C9", x"C21F", x"02C8", x"C21B",  -- 560
        x"02A9", x"430F", x"82CB", x"02A0", x"3323", x"32CB", x"82AB", x"02CB",  -- 568
        x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 576
        x"82CC", x"02A9", x"32CC", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 584
        x"1810", x"1810", x"82CD", x"02A7", x"32CD", x"82CE", x"D25C", x"12E6",  -- 592
        x"82CE", x"02AB", x"12F2", x"82AB", x"02CE", x"C238", x"02BD", x"8803",  -- 600
        x"0780", x"82CF", x"02BD", x"12A8", x"82BD", x"8803", x"0780", x"82D0",  -- 608
        x"02BD", x"12A8", x"82BD", x"8803", x"0780", x"82D1", x"32D0", x"82D2",  -- 616
        x"02CF", x"32D0", x"12D2", x"42BE", x"12D2", x"829C", x"12D2", x"42BE",  -- 624
        x"12D0", x"12D1", x"42BC", x"32B2", x"D27E", x"02D3", x"12B2", x"32B3",  -- 632
        x"E282", x"02D3", x"12B3", x"C25E", x"0000", x"0000", x"0000", x"0000",  -- 640
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 648
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 656
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 664
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 672
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 680
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 688
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 696
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 704
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 712
        x"0000", x"0000", x"0000", x"0000", x"4000", x"0190", x"0020", x"0200",  -- 720
        x"0040", x"2000", x"1DE1", x"0ADE", x"0FC2", x"6BA2", x"C04B", x"C053",  -- 728
        x"0399", x"1400", x"085D", x"0106", x"0CCD", x"2800", x"8000", x"6255",  -- 736
        x"30A4", x"4F5C", x"1716", x"C0A8", x"13A0", x"22FC", x"C0BC", x"02D1",  -- 744
        x"C0C4", x"0148", x"0001", x"6F33", x"10CD", x"0E41", x"C0DD", x"1862",  -- 752
        x"0960", x"C0E9", x"4CCD", x"C0FB", x"C103", x"FFFF", x"26C0", x"0D20",  -- 760
        x"0030", x"1A4C", x"5800", x"C12B", x"C137", x"2666", x"690D", x"1DB0",  -- 768
        x"6000", x"2CCD", x"1000", x"4380", x"795D", x"3FFF", x"7FFF", x"0080",  -- 776
        x"0100", x"0048", x"0A00", x"C191", x"C199", x"0026", x"002C", x"003A",  -- 784
        x"FFCA", x"0EDC", x"4666", x"000B", x"FFF0", x"0008", x"C000", x"04A7",  -- 792
        x"292B", x"647C", x"000F", x"0003", x"0000", x"0000", x"0000", x"0000",  -- 800
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 808
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 816
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 824
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 832
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 840
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 848
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 856
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 864
        x"7FFF", x"7FFF", x"5555", x"3000", x"3000", x"3000", x"3000", x"0000",  -- 872
        x"7080", x"7080", x"7080", x"3F48", x"3F48", x"3F48", x"3F48", x"0000",  -- 880
        x"0080", x"0100", x"00C0", x"0120", x"0240", x"00F0", x"01E0", x"0000",  -- 888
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

    -- how much moves in the picture: means of 16 pixels in 20 to 30 places on 6 to 8 lines, against those of two fields before
    type t_mv is array (0 to 511) of std_logic_vector(7 downto 0);
    signal r_mv   : t_mv := (others => (others => '0'));
    signal q_mv   : std_logic_vector(7 downto 0) := (others => '0');
    signal m_ad, m_a1 : unsigned(8 downto 0) := (others => '0');
    signal m_sum  : unsigned(11 downto 0) := (others => '0');
    signal m_new, m_old : unsigned(7 downto 0) := (others => '0');
    signal m_d    : signed(8 downto 0) := (others => '0');
    signal m_m    : unsigned(5 downto 0) := (others => '0');
    signal m_acc  : unsigned(13 downto 0) := (others => '0');
    signal m_f, m_go, m_e0, m_e1, m_e2, m_e3 : std_logic := '0';
    signal m_ln   : unsigned(10 downto 0) := (others => '0');
    signal m_row  : unsigned(3 downto 0) := (others => '0');
    signal s_ext  : unsigned(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_sy : signal is true;
    attribute no_rw_check of r_cm : signal is true;
    attribute no_rw_check of r_l0 : signal is true;
    attribute no_rw_check of r_l1 : signal is true;
    attribute no_rw_check of r_k0 : signal is true;
    attribute no_rw_check of r_k1 : signal is true;
    attribute no_rw_check of r_mv : signal is true;

    -- outputs of the processor
    signal o_x : std_logic;
    signal o_sh : std_logic;
    signal o_sy : std_logic;
    signal o_sq : std_logic;
    signal o_cam : std_logic;
    signal o_u_0 : std_logic;
    signal o_u_s : std_logic;
    signal o_pb : std_logic;
    signal o_pr : std_logic;
    signal o_kf : std_logic;
    signal o_g : std_logic;
    signal o_gk : std_logic;
    signal o_hl : std_logic;

    -- the pixel pipeline
    signal p_sh : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_sy : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_cam : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_pb : unsigned(13 downto 0) := to_unsigned(0, 14);
    signal p_pr : unsigned(13 downto 0) := to_unsigned(0, 14);
    signal p_kf : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_g : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_gk : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_hl : unsigned(5 downto 0) := to_unsigned(0, 6);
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
    signal n_xo : unsigned(1 downto 0) := (others => '0');
    signal n_x_my : unsigned(12 downto 0) := (others => '0');
    signal w54 : unsigned(3 downto 0);
    signal w55 : unsigned(12 downto 0);
    signal n_x_mc : unsigned(12 downto 0) := (others => '0');
    signal w56 : unsigned(3 downto 0);
    signal w57 : unsigned(12 downto 0);
    signal n_xp : unsigned(11 downto 0) := (others => '0');
    signal n_po : unsigned(13 downto 0) := (others => '0');
    signal w58 : unsigned(0 downto 0);
    signal w59 : unsigned(13 downto 0);
    signal n_x_ty : unsigned(8 downto 0) := (others => '0');
    signal w60 : unsigned(12 downto 0);
    signal w61 : unsigned(0 downto 0);
    signal w62 : unsigned(12 downto 0);
    signal w63 : unsigned(8 downto 0);
    signal n_x_tc : unsigned(8 downto 0) := (others => '0');
    signal w64 : unsigned(12 downto 0);
    signal w65 : unsigned(0 downto 0);
    signal w66 : unsigned(12 downto 0);
    signal w67 : unsigned(8 downto 0);
    signal n_u : unsigned(15 downto 0) := (others => '0');
    signal r_u : unsigned(15 downto 0) := (others => '0');
    signal r_u_l : std_logic := '0';
    signal n_ua : unsigned(14 downto 0) := (others => '0');
    signal w68 : unsigned(13 downto 0);
    signal w69 : unsigned(14 downto 0);
    signal n_x_wy : unsigned(7 downto 0) := (others => '0');
    signal w70 : unsigned(9 downto 0);
    signal w71 : unsigned(7 downto 0);
    signal n_x_wc : unsigned(7 downto 0) := (others => '0');
    signal w72 : unsigned(8 downto 0);
    signal w73 : unsigned(7 downto 0);
    signal n_fu_d : unsigned(16 downto 0) := (others => '0');
    signal w74 : unsigned(13 downto 0);
    signal w75 : unsigned(0 downto 0);
    signal w76 : unsigned(0 downto 0);
    signal w77 : unsigned(15 downto 0);
    signal w78 : unsigned(0 downto 0);
    signal w79 : unsigned(0 downto 0);
    signal w80 : unsigned(17 downto 0);
    signal w81 : unsigned(16 downto 0);
    signal n_fa_d : unsigned(16 downto 0) := (others => '0');
    signal w82 : unsigned(13 downto 0);
    signal w83 : unsigned(15 downto 0);
    signal w84 : unsigned(0 downto 0);
    signal w85 : unsigned(0 downto 0);
    signal w86 : unsigned(15 downto 0);
    signal w87 : unsigned(0 downto 0);
    signal w88 : unsigned(0 downto 0);
    signal w89 : unsigned(17 downto 0);
    signal w90 : unsigned(16 downto 0);
    signal n_o0 : unsigned(12 downto 0) := (others => '0');
    signal w91 : unsigned(15 downto 0);
    signal w92 : unsigned(12 downto 0);
    signal w93 : unsigned(0 downto 0);
    signal w94 : unsigned(0 downto 0);
    signal w95 : unsigned(12 downto 0);
    signal n_fu_r : unsigned(13 downto 0) := (others => '0');
    signal w96 : unsigned(13 downto 0);
    signal w97 : unsigned(14 downto 0);
    signal w98 : unsigned(0 downto 0);
    signal w99 : unsigned(0 downto 0);
    signal w100 : unsigned(14 downto 0);
    signal w101 : unsigned(0 downto 0);
    signal w102 : unsigned(0 downto 0);
    signal w103 : unsigned(16 downto 0);
    signal w104 : unsigned(15 downto 0);
    signal w105 : unsigned(13 downto 0);
    signal n_fa_r : unsigned(13 downto 0) := (others => '0');
    signal w106 : unsigned(13 downto 0);
    signal w107 : unsigned(14 downto 0);
    signal w108 : unsigned(0 downto 0);
    signal w109 : unsigned(0 downto 0);
    signal w110 : unsigned(14 downto 0);
    signal w111 : unsigned(0 downto 0);
    signal w112 : unsigned(0 downto 0);
    signal w113 : unsigned(16 downto 0);
    signal w114 : unsigned(15 downto 0);
    signal w115 : unsigned(13 downto 0);
    signal n_o1 : unsigned(12 downto 0) := (others => '0');
    signal w116 : unsigned(14 downto 0);
    signal w117 : unsigned(11 downto 0);
    signal w118 : unsigned(0 downto 0);
    signal w119 : unsigned(12 downto 0);
    signal n_lye : unsigned(9 downto 0) := (others => '0');
    signal w120 : unsigned(10 downto 0);
    signal w121 : unsigned(9 downto 0);
    signal w122 : unsigned(0 downto 0);
    signal w123 : unsigned(10 downto 0);
    signal w124 : unsigned(9 downto 0);
    signal n_lyo : unsigned(9 downto 0) := (others => '0');
    signal w125 : unsigned(9 downto 0);
    signal n_lyf : unsigned(3 downto 0) := (others => '0');
    signal w126 : unsigned(2 downto 0);
    signal w127 : unsigned(0 downto 0);
    signal w128 : unsigned(2 downto 0);
    signal w129 : unsigned(0 downto 0);
    signal w130 : unsigned(3 downto 0);
    signal n_lyf_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_lyf_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_lyf_d3 : unsigned(3 downto 0) := (others => '0');
    signal n_lc_t : unsigned(12 downto 0) := (others => '0');
    signal w131 : unsigned(12 downto 0);
    signal w132 : unsigned(13 downto 0);
    signal w133 : unsigned(3 downto 0);
    signal w134 : unsigned(3 downto 0);
    signal w135 : unsigned(3 downto 0);
    signal w136 : unsigned(14 downto 0);
    signal w137 : unsigned(12 downto 0);
    signal n_o2 : unsigned(4 downto 0) := (others => '0');
    signal w138 : unsigned(0 downto 0);
    signal w139 : unsigned(13 downto 0);
    signal w140 : unsigned(13 downto 0);
    signal w141 : unsigned(7 downto 0);
    signal w142 : unsigned(0 downto 0);
    signal w143 : unsigned(5 downto 0);
    signal w144 : unsigned(4 downto 0);
    signal n_o2_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_o2_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_o2_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_o2_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_o2_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_o2_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_o2_d7 : unsigned(4 downto 0) := (others => '0');
    signal n_o2_d8 : unsigned(4 downto 0) := (others => '0');
    signal n_lce : unsigned(7 downto 0) := (others => '0');
    signal w145 : unsigned(8 downto 0);
    signal w146 : unsigned(7 downto 0);
    signal w147 : unsigned(0 downto 0);
    signal w148 : unsigned(8 downto 0);
    signal w149 : unsigned(7 downto 0);
    signal n_lco : unsigned(7 downto 0) := (others => '0');
    signal w150 : unsigned(7 downto 0);
    signal n_lcf : unsigned(4 downto 0) := (others => '0');
    signal w151 : unsigned(3 downto 0);
    signal w152 : unsigned(0 downto 0);
    signal w153 : unsigned(3 downto 0);
    signal w154 : unsigned(0 downto 0);
    signal w155 : unsigned(4 downto 0);
    signal n_lcf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_lcf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_lcf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_lyq0 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq1 : unsigned(7 downto 0) := (others => '0');
    signal n_xox : unsigned(1 downto 0) := (others => '0');
    signal n_xoxx : unsigned(1 downto 0) := (others => '0');
    signal n_ly_d : unsigned(8 downto 0) := (others => '0');
    signal w156 : unsigned(8 downto 0);
    signal n_lc0 : unsigned(7 downto 0) := (others => '0');
    signal w157 : unsigned(0 downto 0);
    signal n_lc0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_lc0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_lc0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_lc1 : unsigned(7 downto 0) := (others => '0');
    signal w158 : unsigned(0 downto 0);
    signal n_lk0 : unsigned(7 downto 0) := (others => '0');
    signal n_lk0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_lk0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_lk0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_lk1 : unsigned(7 downto 0) := (others => '0');
    signal n_ly_m_0 : unsigned(10 downto 0) := (others => '0');
    signal w159 : unsigned(1 downto 0);
    signal w160 : unsigned(10 downto 0);
    signal n_ly_m_1 : unsigned(10 downto 0) := (others => '0');
    signal w161 : unsigned(1 downto 0);
    signal w162 : unsigned(10 downto 0);
    signal n_lc_d : unsigned(8 downto 0) := (others => '0');
    signal w163 : unsigned(8 downto 0);
    signal n_lk_d : unsigned(8 downto 0) := (others => '0');
    signal w164 : unsigned(8 downto 0);
    signal n_ly_m : unsigned(8 downto 0) := (others => '0');
    signal w165 : unsigned(12 downto 0);
    signal w166 : unsigned(12 downto 0);
    signal w167 : unsigned(8 downto 0);
    signal n_lc_m_0 : unsigned(11 downto 0) := (others => '0');
    signal w168 : unsigned(2 downto 0);
    signal w169 : unsigned(11 downto 0);
    signal n_lc_m_1 : unsigned(10 downto 0) := (others => '0');
    signal w170 : unsigned(1 downto 0);
    signal w171 : unsigned(10 downto 0);
    signal n_lk_m_0 : unsigned(11 downto 0) := (others => '0');
    signal w172 : unsigned(2 downto 0);
    signal w173 : unsigned(11 downto 0);
    signal n_lk_m_1 : unsigned(10 downto 0) := (others => '0');
    signal w174 : unsigned(1 downto 0);
    signal w175 : unsigned(10 downto 0);
    signal n_ly : unsigned(7 downto 0) := (others => '0');
    signal w176 : unsigned(9 downto 0);
    signal w177 : unsigned(7 downto 0);
    signal n_ly_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_ly_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_ly_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_ly_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_ly_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_lc_m : unsigned(8 downto 0) := (others => '0');
    signal w178 : unsigned(13 downto 0);
    signal w179 : unsigned(13 downto 0);
    signal w180 : unsigned(8 downto 0);
    signal n_lk_m : unsigned(8 downto 0) := (others => '0');
    signal w181 : unsigned(13 downto 0);
    signal w182 : unsigned(13 downto 0);
    signal w183 : unsigned(8 downto 0);
    signal n_lc : unsigned(7 downto 0) := (others => '0');
    signal w184 : unsigned(9 downto 0);
    signal w185 : unsigned(7 downto 0);
    signal n_lc_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_lc_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_lc_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_lk : unsigned(7 downto 0) := (others => '0');
    signal w186 : unsigned(9 downto 0);
    signal w187 : unsigned(7 downto 0);
    signal n_ce : unsigned(8 downto 0) := (others => '0');
    signal w188 : unsigned(8 downto 0);
    signal n_cm_0 : unsigned(12 downto 0) := (others => '0');
    signal w189 : unsigned(3 downto 0);
    signal w190 : unsigned(12 downto 0);
    signal n_cm_1 : unsigned(8 downto 0) := (others => '0');
    signal w191 : unsigned(0 downto 0);
    signal w192 : unsigned(8 downto 0);
    signal n_og_0 : unsigned(7 downto 0) := (others => '0');
    signal w193 : unsigned(2 downto 0);
    signal w194 : unsigned(7 downto 0);
    signal n_og_1 : unsigned(6 downto 0) := (others => '0');
    signal w195 : unsigned(1 downto 0);
    signal w196 : unsigned(6 downto 0);
    signal n_cm : unsigned(8 downto 0) := (others => '0');
    signal w197 : unsigned(12 downto 0);
    signal w198 : unsigned(13 downto 0);
    signal w199 : unsigned(8 downto 0);
    signal n_cm_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_og : unsigned(6 downto 0) := (others => '0');
    signal w200 : unsigned(9 downto 0);
    signal w201 : unsigned(9 downto 0);
    signal w202 : unsigned(6 downto 0);
    signal n_cs : unsigned(7 downto 0) := (others => '0');
    signal w203 : unsigned(9 downto 0);
    signal w204 : unsigned(0 downto 0);
    signal w205 : unsigned(7 downto 0);
    signal n_cl : unsigned(9 downto 0) := (others => '0');
    signal w206 : unsigned(9 downto 0);
    signal n_gg : unsigned(8 downto 0) := (others => '0');
    signal w207 : unsigned(8 downto 0);
    signal n_gg_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_yc : unsigned(7 downto 0) := (others => '0');
    signal w208 : unsigned(7 downto 0);
    signal w209 : unsigned(9 downto 0);
    signal w210 : unsigned(0 downto 0);
    signal w211 : unsigned(0 downto 0);
    signal w212 : unsigned(0 downto 0);
    signal w213 : unsigned(7 downto 0);
    signal n_cg_0 : unsigned(11 downto 0) := (others => '0');
    signal w214 : unsigned(7 downto 0);
    signal w215 : unsigned(6 downto 0);
    signal w216 : unsigned(3 downto 0);
    signal w217 : unsigned(11 downto 0);
    signal n_cg_1 : unsigned(10 downto 0) := (others => '0');
    signal w218 : unsigned(2 downto 0);
    signal w219 : unsigned(10 downto 0);
    signal n_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w220 : unsigned(7 downto 0);
    signal w221 : unsigned(3 downto 0);
    signal w222 : unsigned(11 downto 0);
    signal n_yg_1 : unsigned(11 downto 0) := (others => '0');
    signal w223 : unsigned(3 downto 0);
    signal w224 : unsigned(11 downto 0);
    signal n_cg : unsigned(8 downto 0) := (others => '0');
    signal w225 : unsigned(14 downto 0);
    signal w226 : unsigned(14 downto 0);
    signal w227 : unsigned(8 downto 0);
    signal n_yg : unsigned(8 downto 0) := (others => '0');
    signal w228 : unsigned(15 downto 0);
    signal w229 : unsigned(15 downto 0);
    signal w230 : unsigned(8 downto 0);
    signal n_co : unsigned(7 downto 0) := (others => '0');
    signal w231 : unsigned(0 downto 0);
    signal w232 : unsigned(7 downto 0);
    signal n_co_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_co_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_co_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_co_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_yo : unsigned(7 downto 0) := (others => '0');
    signal w233 : unsigned(0 downto 0);
    signal w234 : unsigned(9 downto 0);
    signal w235 : unsigned(1 downto 0);
    signal w236 : unsigned(0 downto 0);
    signal w237 : unsigned(7 downto 0);
    signal n_yo_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_yo_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_a : unsigned(8 downto 0) := (others => '0');
    signal w238 : unsigned(8 downto 0);
    signal n_z_ca : unsigned(8 downto 0) := (others => '0');
    signal w239 : unsigned(8 downto 0);
    signal n_z_s : unsigned(9 downto 0) := (others => '0');
    signal w240 : unsigned(8 downto 0);
    signal w241 : unsigned(9 downto 0);
    signal n_z_c : unsigned(7 downto 0) := (others => '0');
    signal w242 : unsigned(8 downto 0);
    signal w243 : unsigned(9 downto 0);
    signal w244 : unsigned(7 downto 0);
    signal n_z_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_3 : unsigned(11 downto 0) := (others => '0');
    signal w245 : unsigned(10 downto 0);
    signal w246 : unsigned(11 downto 0);
    signal n_z_0 : unsigned(8 downto 0) := (others => '0');
    signal w247 : unsigned(8 downto 0);
    signal n_xoxxx : unsigned(1 downto 0) := (others => '0');
    signal n_oy : unsigned(9 downto 0) := (others => '0');
    signal w248 : unsigned(12 downto 0);
    signal w249 : unsigned(12 downto 0);
    signal w250 : unsigned(9 downto 0);
    signal w251 : unsigned(12 downto 0);
    signal w252 : unsigned(9 downto 0);
    signal w253 : unsigned(0 downto 0);
    signal w254 : unsigned(0 downto 0);
    signal w255 : unsigned(0 downto 0);
    signal w256 : unsigned(6 downto 0);
    signal w257 : unsigned(9 downto 0);
    signal n_ou : unsigned(9 downto 0) := (others => '0');
    signal w258 : unsigned(0 downto 0);
    signal w259 : unsigned(7 downto 0);
    signal w260 : unsigned(0 downto 0);
    signal w261 : unsigned(0 downto 0);
    signal w262 : unsigned(6 downto 0);
    signal w263 : unsigned(0 downto 0);
    signal w264 : unsigned(0 downto 0);
    signal w265 : unsigned(9 downto 0);
    signal w266 : unsigned(9 downto 0);
    signal w267 : unsigned(9 downto 0);
    signal n_ov : unsigned(9 downto 0) := (others => '0');
    signal w268 : unsigned(7 downto 0);
    signal w269 : unsigned(0 downto 0);
    signal w270 : unsigned(0 downto 0);
    signal w271 : unsigned(6 downto 0);
    signal w272 : unsigned(0 downto 0);
    signal w273 : unsigned(0 downto 0);
    signal w274 : unsigned(9 downto 0);
    signal w275 : unsigned(9 downto 0);
    signal w276 : unsigned(9 downto 0);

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

            s_wp <= s_wp + 1;
            s_rp <= s_rp + 1;
            r_sy(to_integer(s_wp)) <= i1_s;
            q_sy  <= r_sy(to_integer(s_rp));
            s_syo <= q_sy;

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
    o_u_0 <= c_ow and c_ir(4) and c_ir(0);
    o_u_s <= c_ow and c_ir(3) and c_ir(2);
    o_pb <= c_ow and c_ir(4) and c_ir(1);
    o_pr <= c_ow and c_ir(5) and c_ir(0);
    o_kf <= c_ow and c_ir(4) and c_ir(2);
    o_g <= c_ow and c_ir(5) and c_ir(1);
    o_gk <= c_ow and c_ir(6) and c_ir(0);
    o_hl <= c_ow and c_ir(4) and c_ir(3);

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

    ---------------------------------------------------------------------------
    -- Movement
    ---------------------------------------------------------------------------
    p_mv : process(clk)
        variable v_d : signed(8 downto 0);
    begin
        if rising_edge(clk) then
            if s_fld = '1' then m_ln <= (others => '0'); elsif s_tick = '1' then m_ln <= m_ln + 1; end if;
            m_go <= '0';
            case to_integer(s_cls) is                                       -- a line every 128 / 64 / 32
                when 0 | 2     => m_row <= m_ln(10 downto 7); if m_ln(6 downto 0) = 64 then m_go <= '1'; end if;
                when 1 | 3 | 5 => m_row <= m_ln(9 downto 6); if m_ln(5 downto 0) = 32 then m_go <= '1'; end if;
                when others    => m_row <= m_ln(8 downto 5); if m_ln(4 downto 0) = 16 then m_go <= '1'; end if;
            end case;
            if s_sd = '1' then m_ad <= m_f & m_row(2 downto 0) & l_x(9 downto 5); else m_ad <= m_f & m_row(2 downto 0) & l_x(10 downto 6); end if;
            if l_x(3 downto 0) = 0 then m_sum <= "0000" & n_x_wy; else m_sum <= m_sum + n_x_wy; end if;
            m_e0 <= '0';
            if p_av(C_TW) = '1' and l_x(4 downto 0) = 15 and (s_sd = '1' or l_x(5) = '0') then m_e0 <= m_go and not m_row(3); end if;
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
            if v_d < 0 then m_m <= (others => '0'); elsif v_d > 63 then m_m <= (others => '1'); else m_m <= unsigned(v_d(5 downto 0)); end if;
            m_e3 <= m_e2;
            if s_fld = '1' then
                m_f   <= not m_f;
                if m_acc(13 downto 12) = 0 then s_ext <= "00" & m_acc(11 downto 0) & "00"; else s_ext <= x"3FFF"; end if;
                m_acc <= (others => '0');
            elsif m_e3 = '1' then
                m_acc <= m_acc + m_m;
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
    w58 <= n_xo(0 downto 0);
    w59 <= p_pb when w58(0) = '1' else p_pr;
    w60 <= n_x_dy_d1 & "0000";
    w61 <= p_cam(4 downto 4);
    w62 <= w60 when w61(0) = '1' else n_x_my;
    w63 <= w62(12 downto 4);
    w64 <= n_x_dc_d1 & "0000";
    w65 <= p_cam(4 downto 4);
    w66 <= w64 when w65(0) = '1' else n_x_mc;
    w67 <= w66(12 downto 4);
    w68 <= n_xp & "00";
    w69 <= f_sx(w68, 15) + f_sx(n_po, 15);
    w70 <= f_zx(n_s_y_d3, 10) + f_sx(n_x_ty, 10);
    w71 <= w70(7 downto 0);
    w72 <= f_sx(n_s_c_d3, 9) + n_x_tc;
    w73 <= w72(7 downto 0);
    w74 <= s_wm1 & "000";
    w75 <= n_u(15 downto 15);
    w76 <= not w75;
    w77 <= n_u xor (15 downto 0 => w76(0));
    w78 <= n_u(15 downto 15);
    w79 <= not w78;
    w80 <= (f_zx(w74, 17) & "1") + (f_sx(w77, 17) & w79);
    w81 <= w80(17 downto 1);
    w82 <= s_wm1 & "000";
    w83 <= n_ua & "0";
    w84 <= w83(15 downto 15);
    w85 <= not w84;
    w86 <= w83 xor (15 downto 0 => w85(0));
    w87 <= w83(15 downto 15);
    w88 <= not w87;
    w89 <= (f_zx(w82, 17) & "1") + (f_sx(w86, 17) & w88);
    w90 <= w89(17 downto 1);
    w91 <= not n_u;
    w92 <= w91(15 downto 3);
    w93 <= n_u(15 downto 15);
    w94 <= "0";
    w95 <= w92 when w93(0) = '1' else f_zx(w94, 13);
    w96 <= s_wm1 & "000";
    w97 <= n_fu_d(14 downto 0);
    w98 <= w97(14 downto 14);
    w99 <= not w98;
    w100 <= w97 xor (14 downto 0 => w99(0));
    w101 <= w97(14 downto 14);
    w102 <= not w101;
    w103 <= (f_zx(w96, 16) & "1") + (f_sx(w100, 16) & w102);
    w104 <= w103(16 downto 1);
    w105 <= w104(13 downto 0);
    w106 <= s_wm1 & "000";
    w107 <= n_fa_d(14 downto 0);
    w108 <= w107(14 downto 14);
    w109 <= not w108;
    w110 <= w107 xor (14 downto 0 => w109(0));
    w111 <= w107(14 downto 14);
    w112 <= not w111;
    w113 <= (f_zx(w106, 16) & "1") + (f_sx(w110, 16) & w112);
    w114 <= w113(16 downto 1);
    w115 <= w114(13 downto 0);
    w116 <= not w107;
    w117 <= w116(14 downto 3);
    w118 <= w107(14 downto 14);
    w119 <= f_zx(w117, 13) when w118(0) = '1' else n_o0;
    w120 <= n_fu_r(13 downto 3);
    w121 <= w120(10 downto 1);
    w122 <= w120(0 downto 0);
    w123 <= f_zx(w121, 11) + f_zx(w122, 11);
    w124 <= w123(9 downto 0);
    w125 <= w120(10 downto 1);
    w126 <= n_fu_r(2 downto 0);
    w127 <= w120(0 downto 0);
    w128 <= w126 xor (2 downto 0 => w127(0));
    w129 <= "1";
    w130 <= w128 & w129;
    w131 <= n_fa_r(13 downto 1);
    w132 <= n_fa_r when s_sdv(0) = '1' else f_zx(w131, 14);
    w133 <= "1100";
    w134 <= "1010";
    w135 <= w133 when s_sdv(0) = '1' else w134;
    w136 <= f_zx(w132, 15) + f_zx(w135, 15);
    w137 <= w136(12 downto 0);
    w138 <= "0";
    w139 <= n_o1 & "0";
    w140 <= w139 when s_sdv(0) = '1' else f_zx(n_o1, 14);
    w141 <= w140(13 downto 6);
    w142 <= "0" when w141 = 0 else "1";
    w143 <= (others => '0') when w138(0) = '1' else (others => '1') when w142(0) = '1' else f_zx(w140, 6);
    w144 <= w143(5 downto 1);
    w145 <= n_lc_t(12 downto 4);
    w146 <= w145(8 downto 1);
    w147 <= w145(0 downto 0);
    w148 <= f_zx(w146, 9) + f_zx(w147, 9);
    w149 <= w148(7 downto 0);
    w150 <= w145(8 downto 1);
    w151 <= n_lc_t(3 downto 0);
    w152 <= w145(0 downto 0);
    w153 <= w151 xor (3 downto 0 => w152(0));
    w154 <= "1";
    w155 <= w153 & w154;
    a_l0 <= n_lye;
    a_l1 <= n_lyo;
    w156 <= f_zx(n_lyq1, 9) - f_zx(n_lyq0, 9);
    a_k0 <= n_lce;
    w157 <= n_xox(0 downto 0);
    a_k1 <= n_lco;
    w158 <= n_xoxx(0 downto 0);
    w159 <= n_lyf_d3(1 downto 0);
    w160 <= f_row(n_ly_d, '1', w159, '0', 11);
    w161 <= n_lyf_d3(3 downto 2);
    w162 <= f_row(n_ly_d, '1', w161, '0', 11);
    w163 <= f_sx(n_lc1, 9) - f_sx(n_lc0, 9);
    w164 <= f_zx(n_lk1, 9) - f_zx(n_lk0, 9);
    w165 <= n_ly_m_1 & "00";
    w166 <= f_sx(n_ly_m_0, 13) + w165;
    w167 <= w166(12 downto 4);
    w168 <= n_lcf_d3(2 downto 0);
    w169 <= f_row(n_lc_d, '1', w168, '0', 12);
    w170 <= n_lcf_d3(4 downto 3);
    w171 <= f_row(n_lc_d, '1', w170, '0', 11);
    w172 <= n_lcf_d3(2 downto 0);
    w173 <= f_row(n_lk_d, '1', w172, '0', 12);
    w174 <= n_lcf_d3(4 downto 3);
    w175 <= f_row(n_lk_d, '1', w174, '0', 11);
    w176 <= f_zx(n_lyq0_d3, 10) + f_sx(n_ly_m, 10);
    w177 <= w176(7 downto 0);
    w178 <= n_lc_m_1 & "000";
    w179 <= f_sx(n_lc_m_0, 14) + w178;
    w180 <= w179(13 downto 5);
    w181 <= n_lk_m_1 & "000";
    w182 <= f_sx(n_lk_m_0, 14) + w181;
    w183 <= w182(13 downto 5);
    w184 <= f_sx(n_lc0_d3, 10) + f_sx(n_lc_m, 10);
    w185 <= w184(7 downto 0);
    w186 <= f_zx(n_lk0_d3, 10) + f_sx(n_lk_m, 10);
    w187 <= w186(7 downto 0);
    w188 <= f_zx(n_lk, 9) - f_zx(n_ly_d1, 9);
    w189 <= p_kf(3 downto 0);
    w190 <= f_row(n_ce, '1', w189, '0', 13);
    w191 <= p_kf(4 downto 4);
    w192 <= f_row(n_ce, '1', w191, '0', 9);
    w193 <= n_o2_d8(2 downto 0);
    w194 <= f_row(p_gk, '0', w193, '0', 8);
    w195 <= n_o2_d8(4 downto 3);
    w196 <= f_row(p_gk, '0', w195, '0', 7);
    w197 <= n_cm_1 & "0000";
    w198 <= f_sx(n_cm_0, 14) + f_sx(w197, 14);
    w199 <= f_sx(w198(13 downto 4), 9);
    w200 <= n_og_1 & "000";
    w201 <= f_zx(n_og_0, 10) + w200;
    w202 <= w201(9 downto 3);
    w203 <= f_sx(n_lc_d3, 10) + f_sx(n_cm, 10);
    w204 <= "0" when w203(9 downto 7) = 0 or w203(9 downto 7) = 7 else "1";
    w205 <= f_sx(w203, 8) when w204 = "0" else w203(9) & (6 downto 0 => not w203(9));
    w206 <= f_sx(n_cm, 10) + f_sx(n_cm_d1, 10);
    w207 <= f_zx(p_g, 9) - f_zx(n_og, 9);
    w208 <= n_cl(9 downto 2);
    w209 <= f_zx(n_ly_d5, 10) + f_sx(w208, 10);
    w210 <= w209(9 downto 9);
    w211 <= w209(8 downto 8);
    w212 <= "0" when w211 = 0 else "1";
    w213 <= (others => '0') when w210(0) = '1' else (others => '1') when w212(0) = '1' else f_sx(w209, 8);
    w214 <= n_gg(7 downto 0);
    w215 <= w214(7 downto 1);
    w216 <= w215(3 downto 0);
    w217 <= f_row(n_cs, '1', w216, '0', 12);
    w218 <= w215(6 downto 4);
    w219 <= f_row(n_cs, '1', w218, '0', 11);
    w220 <= n_gg_d1(7 downto 0);
    w221 <= w220(3 downto 0);
    w222 <= f_row(n_yc, '0', w221, '0', 12);
    w223 <= w220(7 downto 4);
    w224 <= f_row(n_yc, '0', w223, '0', 12);
    w225 <= n_cg_1 & "0000";
    w226 <= f_sx(n_cg_0, 15) + w225;
    w227 <= w226(14 downto 6);
    w228 <= n_yg_1 & "0000";
    w229 <= f_zx(n_yg_0, 16) + w228;
    w230 <= w229(15 downto 7);
    w231 <= "0" when n_cg(8 downto 7) = 0 or n_cg(8 downto 7) = 3 else "1";
    w232 <= f_sx(n_cg, 8) when w231 = "0" else n_cg(8) & (6 downto 0 => not n_cg(8));
    w233 <= "0";
    w234 <= f_zx(n_yg, 10) + f_zx(p_hl, 10);
    w235 <= w234(9 downto 8);
    w236 <= "0" when w235 = 0 else "1";
    w237 <= (others => '0') when w233(0) = '1' else (others => '1') when w236(0) = '1' else f_zx(w234, 8);
    w238 <= f_zx(n_yo, 9) + f_zx(n_yo_d2, 9);
    w239 <= f_sx(n_co, 9) + f_sx(n_co_d4, 9);
    w240 <= n_yo_d2 & "0";
    w241 <= f_zx(n_z_a, 10) + f_zx(w240, 10);
    w242 <= n_co_d3 & "0";
    w243 <= f_sx(n_z_ca, 10) + f_sx(w242, 10);
    w244 <= w243(9 downto 2);
    w245 <= n_z_s & "0";
    w246 <= f_zx(w245, 12) + f_zx(n_z_s, 12);
    w247 <= n_z_s(9 downto 1);
    w248 <= n_z_3 & "0";
    w249 <= w248 + f_zx(n_z_0, 13);
    w250 <= "1000000000";
    w251 <= w249 + f_zx(w250, 13);
    w252 <= w251(12 downto 3);
    w253 <= (0 => p_av(27));
    w254 <= not s_l0;
    w255 <= w253 and w254;
    w256 <= "1000000";
    w257 <= w252 when w255(0) = '1' else f_zx(w256, 10);
    w258 <= n_xoxxx(0 downto 0);
    w259 <= n_z_c_d2 when w258(0) = '1' else n_z_c_d1;
    w260 <= w259(7 downto 7);
    w261 <= not w260;
    w262 <= w259(6 downto 0);
    w263 <= "0";
    w264 <= "0";
    w265 <= w261 & w262 & w263 & w264;
    w266 <= "1000000000";
    w267 <= w265 when w255(0) = '1' else w266;
    w268 <= n_z_c_d1 when w258(0) = '1' else n_z_c;
    w269 <= w268(7 downto 7);
    w270 <= not w269;
    w271 <= w268(6 downto 0);
    w272 <= "0";
    w273 <= "0";
    w274 <= w270 & w271 & w272 & w273;
    w275 <= "1000000000";
    w276 <= w274 when w255(0) = '1' else w275;

    p_pipe : process(clk)
    begin
        if rising_edge(clk) then
            if o_sh = '1' then p_sh <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_sy = '1' then p_sy <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_cam = '1' then p_cam <= f_put(c_a, 5, 0); end if;
            if o_pb = '1' then p_pb <= f_put(c_a, 14, 0); end if;
            if o_pr = '1' then p_pr <= f_put(c_a, 14, 0); end if;
            if o_kf = '1' then p_kf <= f_put(c_a, 5, 0); end if;
            if o_g = '1' then p_g <= f_put(c_a, 8, 0); end if;
            if o_gk = '1' then p_gk <= f_put(c_a, 6, 0); end if;
            if o_hl = '1' then p_hl <= f_put(c_a, 6, 0); end if;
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
            if p_ax(3) = '1' then
                n_xo <= n_xo + 1;
            else
                n_xo <= to_unsigned(2, 2);
            end if;
            n_x_my <= w55;
            n_x_mc <= w57;
            if p_ax(4) = '1' then n_xp <= n_xp + 1; else n_xp <= (0 => '0', others => '1'); end if;
            n_po <= w59;
            n_x_ty <= w63;
            n_x_tc <= w67;
            r_u_l <= o_u_0;
            if o_u_0 = '1' then
                r_u <= f_put(c_a, 16, 0);
            elsif o_u_s = '1' then
                r_u <= f_put(c_a, 16, 0);
            end if;
            if r_u_l = '1' or p_ax(5) = '1' then
                if r_u_l = '1' then
                    n_u <= r_u;
                else
                    n_u <= n_u + r_u;
                end if;
            end if;
            n_ua <= w69;
            n_x_wy <= w71;
            n_x_wc <= w73;
            n_fu_d <= w81;
            n_fa_d <= w90;
            n_o0 <= w95;
            n_fu_r <= w105;
            n_fa_r <= w115;
            n_o1 <= w119;
            n_lye <= w124;
            n_lyo <= w125;
            n_lyf <= w130;
            n_lyf_d1 <= n_lyf;
            n_lyf_d2 <= n_lyf_d1;
            n_lyf_d3 <= n_lyf_d2;
            n_lc_t <= w137;
            n_o2 <= w144;
            n_o2_d1 <= n_o2;
            n_o2_d2 <= n_o2_d1;
            n_o2_d3 <= n_o2_d2;
            n_o2_d4 <= n_o2_d3;
            n_o2_d5 <= n_o2_d4;
            n_o2_d6 <= n_o2_d5;
            n_o2_d7 <= n_o2_d6;
            n_o2_d8 <= n_o2_d7;
            n_lce <= w149;
            n_lco <= w150;
            n_lcf <= w155;
            n_lcf_d1 <= n_lcf;
            n_lcf_d2 <= n_lcf_d1;
            n_lcf_d3 <= n_lcf_d2;
            n_lyq0 <= unsigned(q_l0);
            n_lyq0_d1 <= n_lyq0;
            n_lyq0_d2 <= n_lyq0_d1;
            n_lyq0_d3 <= n_lyq0_d2;
            n_lyq1 <= unsigned(q_l1);
            if p_ax(10) = '1' then
                n_xox <= n_xox + 1;
            else
                n_xox <= to_unsigned(2, 2);
            end if;
            if p_ax(10) = '1' then
                n_xoxx <= n_xoxx + 1;
            else
                n_xoxx <= to_unsigned(2, 2);
            end if;
            n_ly_d <= w156;
            if w157(0) = '1' then n_lc0 <= unsigned(q_k0(7 downto 0)); elsif w157(0) = '0' then n_lc0 <= unsigned(q_k0(15 downto 8)); end if;
            n_lc0_d1 <= n_lc0;
            n_lc0_d2 <= n_lc0_d1;
            n_lc0_d3 <= n_lc0_d2;
            if w158(0) = '1' then n_lc1 <= unsigned(q_k1(7 downto 0)); elsif w158(0) = '0' then n_lc1 <= unsigned(q_k1(15 downto 8)); end if;
            n_lk0 <= unsigned(q_k0(23 downto 16));
            n_lk0_d1 <= n_lk0;
            n_lk0_d2 <= n_lk0_d1;
            n_lk0_d3 <= n_lk0_d2;
            n_lk1 <= unsigned(q_k1(23 downto 16));
            n_ly_m_0 <= w160;
            n_ly_m_1 <= w162;
            n_lc_d <= w163;
            n_lk_d <= w164;
            n_ly_m <= w167;
            n_lc_m_0 <= w169;
            n_lc_m_1 <= w171;
            n_lk_m_0 <= w173;
            n_lk_m_1 <= w175;
            n_ly <= w177;
            n_ly_d1 <= n_ly;
            n_ly_d2 <= n_ly_d1;
            n_ly_d3 <= n_ly_d2;
            n_ly_d4 <= n_ly_d3;
            n_ly_d5 <= n_ly_d4;
            n_lc_m <= w180;
            n_lk_m <= w183;
            n_lc <= w185;
            n_lc_d1 <= n_lc;
            n_lc_d2 <= n_lc_d1;
            n_lc_d3 <= n_lc_d2;
            n_lk <= w187;
            n_ce <= w188;
            n_cm_0 <= w190;
            n_cm_1 <= w192;
            n_og_0 <= w194;
            n_og_1 <= w196;
            n_cm <= w199;
            n_cm_d1 <= n_cm;
            n_og <= w202;
            n_cs <= w205;
            n_cl <= w206;
            n_gg <= w207;
            n_gg_d1 <= n_gg;
            n_yc <= w213;
            n_cg_0 <= w217;
            n_cg_1 <= w219;
            n_yg_0 <= w222;
            n_yg_1 <= w224;
            n_cg <= w227;
            n_yg <= w230;
            n_co <= w232;
            n_co_d1 <= n_co;
            n_co_d2 <= n_co_d1;
            n_co_d3 <= n_co_d2;
            n_co_d4 <= n_co_d3;
            n_yo <= w237;
            n_yo_d1 <= n_yo;
            n_yo_d2 <= n_yo_d1;
            n_z_a <= w238;
            n_z_ca <= w239;
            n_z_s <= w241;
            n_z_c <= w244;
            n_z_c_d1 <= n_z_c;
            n_z_c_d2 <= n_z_c_d1;
            n_z_3 <= w246;
            n_z_0 <= w247;
            if p_ax(27) = '1' then
                n_xoxxx <= n_xoxxx + 1;
            else
                n_xoxxx <= to_unsigned(2, 2);
            end if;
            n_oy <= w257;
            n_ou <= w267;
            n_ov <= w276;
        end if;
    end process;

    data_out.y       <= std_logic_vector(n_oy);
    data_out.u       <= std_logic_vector(n_ou);
    data_out.v       <= std_logic_vector(n_ov);
    data_out.avid    <= p_av(C_T);
    data_out.field_n <= s_syo(2);
    data_out.vsync_n <= s_syo(1);
    data_out.hsync_n <= s_syo(0);

end architecture whiplash;
