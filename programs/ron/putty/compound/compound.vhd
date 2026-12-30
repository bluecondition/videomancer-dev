-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Compound
-- Author:              czartroniks
--
-- The picture through the eye of a fly: rows of lenses, from four to twenty-two of them down the screen. Each lens shows its own piece of the picture, and the
-- further the slider goes the more every one takes in, until each holds the whole picture. A wave of zooming runs over the eye all the time.
--
-- Engine:
--   picture  stored whole at 128 x 128 points (4 bits, sharpened, dithered; colour 64 x 32), read anywhere, straight lines in between
--   lenses   a counter along the line gives the place inside a lens and the lens's number. Two rows of lenses mesh; the nearer middle wins. The lens's
--            magnification comes from a table over the wave's phase and the lens's class, written by the processor
--   glass    a bent profile (1 + k r r), light from above, beetle colours from a second table, a rim and a small bright spot
--
-- Latency: 52 clocks in every mode. processing_delay_clks = 52.
--
-- Controls:
--   registers_in(0)     K1  Lenses        from four rows of big lenses to twenty-two rows of small ones
--   registers_in(1)     K2  Wave          how much the wave of zooming that runs over the eye changes the lenses
--   registers_in(2)     K3  Lens Curve    flat glass to fisheyes
--   registers_in(3)     K4  Beetle Colours the shimmer of a beetle's back
--   registers_in(4)     K5  Rims          how thick the rims are, how round the light makes the lenses, how bright their spot is
--   registers_in(5)     K6  Camera        strength of the camera over the printed test sheet
--   registers_in(6)(0)  S7  Lens Shape    Six-Sided / Square: a honeycomb, or a wall of squares
--   registers_in(6)(1)  S8  Picture       Upright / Upside Down: as real lenses show it: upside down
--   registers_in(6)(2)  S9  Strengths     All Alike / Three: every lens is one of three strengths, thrown together
--   registers_in(6)(3)  S10 Rim           Black / Silver: dark rims or a silver net
--   registers_in(6)(4)  S11 Source        Video / Osc: the test sheet alone
--   registers_in(7)     P12 Zoom Out      from a picture that only shows the rims of the lenses to the whole picture in every lens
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

architecture compound of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 52;
    constant C_T  : natural := 48;    -- the pipeline's last clock
    constant C_TW : natural := 9;    -- where the picture goes into the stores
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
    signal p_av   : std_logic_vector(0 to C_T) := (others => '0');      -- p_av(t): the pixel at time t of the pipeline lies in the picture
    signal p_ax   : std_logic_vector(3 to C_T) := (others => '0');      -- the same with two more pixels on either side
    signal p_axq  : std_logic := '0';

    -- input: brightness 8 bits (black = 0), colour as one stream (even pixels Cr, odd pixels Cb, signed)
    signal i1_y, i1_u, i1_v : unsigned(9 downto 0) := (others => '0');
    signal i2_y, i2_u, i2_v : unsigned(7 downto 0) := (others => '0');
    signal i3_y, i3_c : unsigned(7 downto 0) := (others => '0');
    signal i_par  : std_logic := '0';
    signal i1_s   : std_logic_vector(2 downto 0) := (others => '0');

    -- the syncs wait in flip-flops (block RAM is short here)
    type t_sy is array (0 to C_T + 2) of std_logic_vector(2 downto 0);
    signal r_sy   : t_sy := (others => (others => '1'));
    signal s_syo  : std_logic_vector(2 downto 0);

    -- vertical blanking = no picture for 1024 clocks
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld, s_tick : std_logic := '0';
    signal s_lp   : unsigned(0 downto 0) := "0";                         -- odd line

    -- The processor's program (Python's way of writing; a * b = a b / 32768; it runs once in vertical blanking, then once a line):
    --| lpt = [128, 256, 192, 288, 576, 240, 480]
    --| x0t = [28920, 28920, 28980, 16380, 16380, 16380, 16380]
    --| i = tc
    --| lp = lpt[i]
    --| x0 = x0t[i]
    --| cam = 0
    --| if s11 >= 0:
    --|     cam = ((k6 >> 1) + 400) >> 10
    --| sht = sht - (fs >> 6)
    --| srt = srt - (fs >> 9)
    --|
    --| ust = [15534, 15534, 23302, 31069, 31069, 31069, 31069]
    --| us = ust[i]
    --| g1 = g1 + ((k1 - g1) >> 2)
    --| g2 = g2 + ((k2 - g2) >> 2)
    --| g3 = g3 + ((k3 - g3) >> 2)
    --| g4 = g4 + ((k4 - g4) >> 2)
    --| g5 = g5 + ((k5 - g5) >> 2)
    --| g12 = g12 + ((p12 - g12) >> 2)
    --| # lenses down the screen (x 1024), their width in 1/32 units and in points (x 512)
    --| n = 4096 + (g1 * g1) * 0.5625
    --| lz = div(1080, n)
    --| kc = 17476
    --| x4 = 0 - 3846
    --| if tc >= 3:
    --|     kc = 23302
    --|     x4 = 0 - 2892
    --| lx_0 = ((x4 << 3) * n) * 0.474
    --| lx_s = n * us
    --| lx0 = (lz * kc) >> 3
    --| wm = kc * 0.18311 - lx0
    --| # the lenses look at points nearer and nearer to the middle
    --| e = 32767 - min(g12, 20480) * 1.216
    --| kc = kc * e
    --| lh = (lx0 >> 1) * e
    --| rk = (n * us) >> 10
    --| n1 = n * 0.474
    --| pit = lz
    --| lm = 512
    --| stp = pit
    --| kst = 7
    --| square = 1
    --| if s7 >= 0:
    --|     lm = 887
    --|     pit = pit * 0.86603
    --|     stp = pit + pit
    --|     kst = 14
    --|     square = 0
    --| # the clocks: the wave, its middle, the colours
    --| r = ((k2 * k2) * 0.0628 + 66) * fs
    --| tw = raw(tw + r)
    --| tm1 = raw(tm1 + r * 0.2583)
    --| tm2 = raw(tm2 + r * 0.19167)
    --| tci = raw(tci + r * 0.3665)
    --| tl0 = tci >> 7
    --| z = x4 + (lz >> 4) - sin(tm1) * 0.036621
    --| wd = z * us
    --| tx = z * z - (tw >> 7)
    --| wy = sin(raw(tm2 + 16384)) * 0.036621
    --| # strengths
    --| q = min(g12, 5898)
    --| a = q + (q << 2) + 3277
    --| kb = (g3 * a) * 0.003711
    --| ka = g4 * a
    --| y0 = ka * 0.000611
    --| gs = ((g5 * 0.6 + 8192) * a) >> 10
    --| sk = (g5 * a) * 0.00072
    --| r0 = 257 - (g5 * 0.001 + n * 0.0009) * a
    --| wa = ((g2 * 0.34) * min(g12, 8191)) << 2
    --| co = 0
    --| if s9 < 0:
    --|     co = g12 * 0.3
    --| cya = 0
    --| kr = 0
    --| while cya >= 0 - 17280:
    --|     cya = cya - stp
    --|     kr = kr - kst
    --| y = (lp >> 3) - 17280
    --| dy = lp >> 2
    --| while True:
    --|     p1 = ((y - cya) << 1) * n1
    --|     if p1 >= lm:
    --|         cya = cya + stp
    --|         kr = kr + kst
    --|         p1 = ((y - cya) << 1) * n1
    --|     if p1 >= 0:
    --|         cyb = cya + pit
    --|         p2 = p1 - 887
    --|         kq = kr + 7
    --|     else:
    --|         cyb = cya - pit
    --|         p2 = p1 + 887
    --|         kq = kr - 7
    --|     t1 = 1023
    --|     if s7 >= 0:
    --|         t1 = 1023 - abs(p1) - abs(p1) * 0.73205
    --|     c1 = cya * kc
    --|     c2 = cyb * kc
    --|     z = (cya >> 3) - wy
    --|     a1 = z * z + tx
    --|     z = (cyb >> 3) - wy
    --|     b1 = z * z + tx
    --|     t2 = tl0 + y * 0.0136
    --|     # one entry of the lenses' table: the wave's height, the lens's strength
    --|     p = sin(raw(jj + jj - 16128)) * wa
    --|     if jj < 0:
    --|         p = p + co
    --|     elif jj < 16384:
    --|         p = p - co
    --|     p = max(min(p + g12, 32767), 0)
    --|     wo = ((p * p) * (p * 0.38 + 20316)) * wm + lx0
    --|     # one entry of the colours' table
    --|     e = 12508
    --|     if io < 0:
    --|         e = 0 - 3532
    --|     q = (sin(raw(e + jj)) * 0.7) * ka
    --|     co2 = (((sin(raw(jj - 31463)) * 0.3613 + 492) * ka) >> 8) + 128
    --|     co2 = (co2 << 8) + (q >> 8)
    --|     if q < 0:
    --|         co2 = co2 + 256
    --|     sqv = y * y + x0 + srt
    --|     wait()
    --|     pa = p1
    --|     pb = p2
    --|     th = t1
    --|     ca = c1
    --|     cb = c2
    --|     ra = kr
    --|     rb = kq
    --|     ta = a1
    --|     tb = b1
    --|     sy = y
    --|     sh = y + sht
    --|     sq = sqv
    --|     tl = t2
    --|     mt_a = nn
    --|     mt_d = wo
    --|     ir_d = co2
    --|     jj = raw(jj + 256)
    --|     nn = raw(nn + 1)
    --|     io = 0 - 1 - io
    --|     y = y + dy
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
        x"080D", x"82EF", x"8803", x"06F8", x"82F7", x"06F0", x"82FF", x"028C",  -- 000
        x"880A", x"080C", x"D010", x"0805", x"428D", x"128E", x"428F", x"880A",  -- 008
        x"0807", x"4290", x"8246", x"0247", x"3246", x"8247", x"0807", x"4291",  -- 016
        x"8246", x"0248", x"3246", x"8248", x"02EF", x"8803", x"06E8", x"8249",  -- 024
        x"0800", x"324A", x"4292", x"124A", x"824A", x"0801", x"324B", x"4292",  -- 032
        x"124B", x"824B", x"0802", x"324C", x"4292", x"124C", x"824C", x"0803",  -- 040
        x"324D", x"4292", x"124D", x"824D", x"0804", x"324E", x"4292", x"124E",  -- 048
        x"824E", x"0806", x"324F", x"4292", x"124F", x"824F", x"024A", x"424A",  -- 056
        x"4293", x"1294", x"8250", x"0295", x"8251", x"0250", x"8252", x"0296",  -- 064
        x"8226", x"C20A", x"8253", x"0297", x"8254", x"0298", x"8255", x"080D",  -- 072
        x"3299", x"D056", x"029A", x"8254", x"029B", x"8255", x"0255", x"1810",  -- 080
        x"1810", x"1810", x"4250", x"429C", x"8814", x"0250", x"4249", x"8822",  -- 088
        x"0253", x"4254", x"4294", x"8256", x"0254", x"429D", x"3256", x"8257",  -- 096
        x"024F", x"329E", x"D06C", x"028C", x"129E", x"8258", x"429F", x"1258",  -- 104
        x"8259", x"02A0", x"3259", x"825A", x"0254", x"425A", x"8254", x"0256",  -- 112
        x"428D", x"425A", x"8881", x"0250", x"4249", x"428F", x"8904", x"0250",  -- 120
        x"429C", x"825B", x"0253", x"825C", x"0290", x"825D", x"025C", x"825E",  -- 128
        x"02A1", x"825F", x"02A2", x"8811", x"0808", x"D099", x"02A3", x"825D",  -- 136
        x"025C", x"42A4", x"825C", x"125C", x"825E", x"02A5", x"825F", x"028C",  -- 144
        x"8811", x"0801", x"4801", x"42A6", x"12A7", x"4807", x"8260", x"0261",  -- 152
        x"1260", x"8246", x"0246", x"8261", x"0260", x"42A8", x"1262", x"8246",  -- 160
        x"0246", x"8262", x"0260", x"42A9", x"1263", x"8246", x"0246", x"8263",  -- 168
        x"0260", x"42AA", x"1264", x"8246", x"0246", x"8264", x"42AB", x"8265",  -- 176
        x"0262", x"8266", x"02AC", x"8245", x"C227", x"42AD", x"8246", x"0253",  -- 184
        x"42AE", x"1255", x"3246", x"8267", x"4249", x"8828", x"0261", x"42AB",  -- 192
        x"8246", x"0267", x"4267", x"3246", x"8268", x"0263", x"128D", x"8246",  -- 200
        x"0246", x"8266", x"02AF", x"8245", x"C227", x"42AD", x"8269", x"024F",  -- 208
        x"32B0", x"D0DB", x"028C", x"12B0", x"826A", x"1810", x"1810", x"126A",  -- 216
        x"12B1", x"826B", x"024C", x"426B", x"42B2", x"8848", x"024D", x"426B",  -- 224
        x"826C", x"42B3", x"8850", x"024E", x"42B4", x"1292", x"426B", x"428F",  -- 232
        x"8860", x"024E", x"426B", x"42B5", x"8890", x"0250", x"42B6", x"8246",  -- 240
        x"024E", x"42B7", x"1246", x"426B", x"8258", x"02B8", x"3258", x"8888",  -- 248
        x"024F", x"32B9", x"D104", x"028C", x"12B9", x"8258", x"024B", x"42BA",  -- 256
        x"4258", x"1810", x"1810", x"826D", x"028C", x"826E", x"080A", x"E113",  -- 264
        x"024F", x"42BB", x"826E", x"028C", x"826F", x"8270", x"026F", x"32BC",  -- 272
        x"D120", x"026F", x"325E", x"826F", x"0270", x"325F", x"8270", x"C116",  -- 280
        x"02F7", x"4294", x"32BD", x"8271", x"02F7", x"4292", x"8272", x"0271",  -- 288
        x"326F", x"1810", x"425B", x"8273", x"325D", x"D139", x"026F", x"125E",  -- 296
        x"826F", x"0270", x"125F", x"8270", x"0271", x"326F", x"1810", x"425B",  -- 304
        x"8273", x"0273", x"D145", x"026F", x"125C", x"8274", x"0273", x"32A3",  -- 312
        x"8275", x"0270", x"12A1", x"8276", x"C14E", x"026F", x"325C", x"8274",  -- 320
        x"0273", x"12A3", x"8275", x"0270", x"32A1", x"8276", x"02BE", x"8277",  -- 328
        x"0808", x"D15F", x"0273", x"E155", x"42BF", x"42C0", x"8258", x"0273",  -- 336
        x"E15A", x"42BF", x"8278", x"02BE", x"3278", x"3258", x"8277", x"026F",  -- 344
        x"4254", x"8279", x"0274", x"4254", x"827A", x"026F", x"4294", x"3269",  -- 352
        x"8267", x"4267", x"1268", x"827B", x"0274", x"4294", x"3269", x"8267",  -- 360
        x"4267", x"1268", x"827C", x"0271", x"42C1", x"1265", x"827D", x"027E",  -- 368
        x"127E", x"32C2", x"8246", x"0246", x"8266", x"02C3", x"8245", x"C227",  -- 376
        x"426D", x"827F", x"027E", x"E188", x"027F", x"126E", x"827F", x"C18E",  -- 384
        x"027E", x"328D", x"E18E", x"027F", x"326E", x"827F", x"027F", x"124F",  -- 392
        x"32A0", x"D193", x"028C", x"12A0", x"E196", x"028C", x"827F", x"42C4",  -- 400
        x"12C5", x"8246", x"027F", x"427F", x"4246", x"4257", x"1256", x"8280",  -- 408
        x"02C6", x"825A", x"0281", x"E1A6", x"02C7", x"825A", x"025A", x"127E",  -- 416
        x"8246", x"0246", x"8266", x"02C8", x"8245", x"C227", x"42C9", x"426C",  -- 424
        x"826A", x"027E", x"32CA", x"8246", x"0246", x"8266", x"02CB", x"8245",  -- 432
        x"C227", x"42CC", x"12CD", x"426C", x"42CE", x"12CE", x"8282", x"026A",  -- 440
        x"42CE", x"8246", x"0282", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 448
        x"1810", x"1810", x"1810", x"1246", x"8282", x"026A", x"E1D2", x"0282",  -- 456
        x"12AB", x"8282", x"0271", x"4271", x"12FF", x"1248", x"8283", x"A000",  -- 464
        x"0273", x"8812", x"0275", x"8821", x"0277", x"880C", x"0279", x"8818",  -- 472
        x"027A", x"8841", x"0270", x"8842", x"0276", x"8824", x"027B", x"8882",  -- 480
        x"027C", x"8844", x"0271", x"8806", x"1247", x"8805", x"0283", x"8809",  -- 488
        x"027D", x"8884", x"0284", x"8901", x"0280", x"8830", x"0282", x"8902",  -- 496
        x"027E", x"12AB", x"8246", x"0246", x"827E", x"0284", x"12A2", x"8246",  -- 504
        x"0246", x"8284", x"02CF", x"3281", x"8281", x"0271", x"1272", x"8271",  -- 512
        x"C127", x"C209", x"028C", x"8285", x"02D0", x"8286", x"028C", x"3286",  -- 520
        x"E225", x"0285", x"1285", x"8285", x"0251", x"1251", x"3252", x"8287",  -- 528
        x"D21E", x"8251", x"0285", x"12A2", x"8285", x"C221", x"0251", x"1251",  -- 536
        x"8251", x"0286", x"32A2", x"8286", x"C20E", x"0285", x"C20A", x"0266",  -- 544
        x"328D", x"D22E", x"02A0", x"3266", x"8266", x"C234", x"0266", x"32D1",  -- 552
        x"E234", x"02BF", x"3266", x"8266", x"0266", x"1266", x"8266", x"4266",  -- 560
        x"8288", x"42D2", x"8289", x"02D3", x"3289", x"4288", x"828A", x"02D4",  -- 568
        x"328A", x"828B", x"0266", x"428B", x"1810", x"C227", x"0000", x"0000",  -- 576
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 584
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 592
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 600
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 608
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 616
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 624
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 632
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 640
        x"0000", x"0000", x"0000", x"0000", x"0000", x"4000", x"0190", x"0020",  -- 648
        x"0200", x"0040", x"2000", x"4800", x"1000", x"0438", x"C04A", x"4444",  -- 656
        x"F0FA", x"0003", x"5B06", x"F4B4", x"3CAC", x"1770", x"5000", x"1BA6",  -- 664
        x"7FFF", x"0007", x"0001", x"0377", x"6EDA", x"000E", x"080A", x"0042",  -- 672
        x"2110", x"1889", x"2EE9", x"0100", x"C0BD", x"04B0", x"0800", x"C0D5",  -- 680
        x"170A", x"0CCD", x"007A", x"0014", x"4CCD", x"0018", x"001D", x"0021",  -- 688
        x"0101", x"1FFF", x"2B85", x"2666", x"BC80", x"4380", x"03FF", x"8000",  -- 696
        x"5DB4", x"01BE", x"3F00", x"C180", x"30A4", x"4F5C", x"30DC", x"F234",  -- 704
        x"C1AE", x"599A", x"7AE7", x"C1B9", x"2E3F", x"01EC", x"0080", x"FFFF",  -- 712
        x"000F", x"C000", x"04A7", x"292B", x"647C", x"0000", x"0000", x"0000",  -- 720
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 728
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 736
        x"3CAE", x"3CAE", x"5B06", x"795D", x"795D", x"795D", x"795D", x"0000",  -- 744
        x"70F8", x"70F8", x"7134", x"3FFC", x"3FFC", x"3FFC", x"3FFC", x"0000",  -- 752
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
    signal st_we, sc_we : std_logic_vector(3 downto 0) := (others => '0');
    signal st_wa  : unsigned(11 downto 0) := (others => '0');
    signal st_wd  : unsigned(3 downto 0) := (others => '0');
    signal sc_wa  : unsigned(8 downto 0) := (others => '0');
    signal sc_wd  : unsigned(7 downto 0) := (others => '0');

    signal s_sdv, s_ups, s_silver : unsigned(0 downto 0) := "0";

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
    signal o_square : std_logic;
    signal o_th : std_logic;
    signal o_pa : std_logic;
    signal o_pb : std_logic;
    signal o_lx_0 : std_logic;
    signal o_lx_s : std_logic;
    signal o_cb : std_logic;
    signal o_ca : std_logic;
    signal o_rb : std_logic;
    signal o_ra : std_logic;
    signal o_lh : std_logic;
    signal o_wd : std_logic;
    signal o_tb : std_logic;
    signal o_ta : std_logic;
    signal o_mt_a : std_logic;
    signal o_mt_d : std_logic;
    signal o_kb : std_logic;
    signal o_tl : std_logic;
    signal o_ir_d : std_logic;
    signal o_y0 : std_logic;
    signal o_r0 : std_logic;
    signal o_rk : std_logic;
    signal o_gs : std_logic;
    signal o_sk : std_logic;

    -- the pixel pipeline
    signal p_sh : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_sy : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_cam : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_square : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_th : unsigned(11 downto 0) := to_unsigned(0, 12);
    signal p_pa : unsigned(9 downto 0) := to_unsigned(0, 10);
    signal p_pb : unsigned(9 downto 0) := to_unsigned(0, 10);
    signal p_cb : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_ca : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_rb : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_ra : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_lh : unsigned(9 downto 0) := to_unsigned(0, 10);
    signal p_wd : unsigned(13 downto 0) := to_unsigned(0, 14);
    signal p_tb : unsigned(8 downto 0) := to_unsigned(0, 9);
    signal p_ta : unsigned(8 downto 0) := to_unsigned(0, 9);
    signal p_kb : unsigned(6 downto 0) := to_unsigned(0, 7);
    signal p_tl : unsigned(8 downto 0) := to_unsigned(0, 9);
    signal p_y0 : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_r0 : unsigned(8 downto 0) := to_unsigned(0, 9);
    signal p_rk : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_gs : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_sk : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal i3_y_d1 : unsigned(7 downto 0) := (others => '0');
    signal i3_y_d2 : unsigned(7 downto 0) := (others => '0');
    signal i3_y_d3 : unsigned(7 downto 0) := (others => '0');
    signal i3_y_d4 : unsigned(7 downto 0) := (others => '0');
    signal i3_y_d5 : unsigned(7 downto 0) := (others => '0');
    signal i3_y_d6 : unsigned(7 downto 0) := (others => '0');
    signal i3_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal i3_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal i3_c_d3 : unsigned(7 downto 0) := (others => '0');
    signal i3_c_d4 : unsigned(7 downto 0) := (others => '0');
    signal i3_c_d5 : unsigned(7 downto 0) := (others => '0');
    signal i3_c_d6 : unsigned(7 downto 0) := (others => '0');
    signal n_sx : unsigned(12 downto 0) := (others => '0');
    signal n_sq : unsigned(18 downto 0) := (others => '0');
    signal r_sq : unsigned(11 downto 0) := (others => '0');
    signal n_sq_d : unsigned(14 downto 0) := (others => '0');
    signal n_xo : unsigned(1 downto 0) := (others => '0');
    signal n_s_z : unsigned(6 downto 0) := (others => '0');
    signal w0 : unsigned(10 downto 0);
    signal w1 : unsigned(12 downto 0);
    signal w2 : unsigned(10 downto 0);
    signal w3 : unsigned(0 downto 0);
    signal w4 : unsigned(0 downto 0);
    signal w5 : unsigned(0 downto 0);
    signal w6 : unsigned(5 downto 0);
    signal w7 : unsigned(6 downto 0);
    signal w8 : unsigned(0 downto 0);
    signal w9 : unsigned(0 downto 0);
    signal w10 : unsigned(0 downto 0);
    signal w11 : unsigned(0 downto 0);
    signal w12 : unsigned(6 downto 0);
    signal n_s_zl : unsigned(6 downto 0) := (others => '0');
    signal w13 : unsigned(0 downto 0);
    signal w14 : unsigned(0 downto 0);
    signal w15 : unsigned(5 downto 0);
    signal w16 : unsigned(6 downto 0);
    signal w17 : unsigned(0 downto 0);
    signal w18 : unsigned(0 downto 0);
    signal w19 : unsigned(0 downto 0);
    signal w20 : unsigned(0 downto 0);
    signal w21 : unsigned(6 downto 0);
    signal n_s_bar : unsigned(0 downto 0) := (others => '0');
    signal w22 : unsigned(0 downto 0);
    signal n_s_g : unsigned(0 downto 0) := (others => '0');
    signal w23 : unsigned(2 downto 0);
    signal w24 : unsigned(0 downto 0);
    signal w25 : unsigned(0 downto 0);
    signal w26 : unsigned(6 downto 0);
    signal w27 : unsigned(6 downto 0);
    signal w28 : unsigned(6 downto 0);
    signal w29 : unsigned(2 downto 0);
    signal w30 : unsigned(0 downto 0);
    signal w31 : unsigned(0 downto 0);
    signal w32 : unsigned(0 downto 0);
    signal n_s_r : unsigned(0 downto 0) := (others => '0');
    signal w33 : unsigned(1 downto 0);
    signal w34 : unsigned(0 downto 0);
    signal w35 : unsigned(0 downto 0);
    signal n_s_y : unsigned(7 downto 0) := (others => '0');
    signal w36 : unsigned(3 downto 0);
    signal w37 : unsigned(7 downto 0);
    signal w38 : unsigned(6 downto 0);
    signal w39 : unsigned(7 downto 0);
    signal w40 : unsigned(8 downto 0);
    signal w41 : unsigned(8 downto 0);
    signal w42 : unsigned(7 downto 0);
    signal w43 : unsigned(7 downto 0);
    signal w44 : unsigned(7 downto 0);
    signal n_s_y_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_s_y_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_s_y_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_s_c : unsigned(6 downto 0) := (others => '0');
    signal w45 : unsigned(0 downto 0);
    signal w46 : unsigned(0 downto 0);
    signal w47 : unsigned(6 downto 0);
    signal w48 : unsigned(6 downto 0);
    signal w49 : unsigned(7 downto 0);
    signal w50 : unsigned(7 downto 0);
    signal w51 : unsigned(6 downto 0);
    signal w52 : unsigned(6 downto 0);
    signal n_s_c_d1 : unsigned(6 downto 0) := (others => '0');
    signal n_s_c_d2 : unsigned(6 downto 0) := (others => '0');
    signal n_s_c_d3 : unsigned(6 downto 0) := (others => '0');
    signal n_x_dy : unsigned(8 downto 0) := (others => '0');
    signal w53 : unsigned(8 downto 0);
    signal n_x_dy_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_x_dc : unsigned(8 downto 0) := (others => '0');
    signal w54 : unsigned(8 downto 0);
    signal n_x_dc_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_lx : unsigned(24 downto 0) := (others => '0');
    signal r_lx, r_lx0 : unsigned(24 downto 0) := (others => '0');
    signal n_lx_d1 : unsigned(24 downto 0) := (others => '0');
    signal n_wq : unsigned(19 downto 0) := (others => '0');
    signal n_wq_d : unsigned(13 downto 0) := (others => '0');
    signal n_x_my : unsigned(12 downto 0) := (others => '0');
    signal w55 : unsigned(3 downto 0);
    signal w56 : unsigned(12 downto 0);
    signal n_x_mc : unsigned(12 downto 0) := (others => '0');
    signal w57 : unsigned(3 downto 0);
    signal w58 : unsigned(12 downto 0);
    signal n_isb : unsigned(0 downto 0) := (others => '0');
    signal w59 : unsigned(9 downto 0);
    signal w60 : unsigned(8 downto 0);
    signal w61 : unsigned(0 downto 0);
    signal w62 : unsigned(8 downto 0);
    signal w63 : unsigned(0 downto 0);
    signal w64 : unsigned(0 downto 0);
    signal n_isb_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_isb_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_isb_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_isb_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_isb_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_isb_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_isb_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_isb_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_isb_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_isb_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_isb_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_isb_d12 : unsigned(0 downto 0) := (others => '0');
    signal n_fr : unsigned(9 downto 0) := (others => '0');
    signal n_fl : unsigned(5 downto 0) := (others => '0');
    signal w65 : unsigned(5 downto 0);
    signal n_ha : unsigned(8 downto 0) := (others => '0');
    signal w66 : unsigned(8 downto 0);
    signal w67 : unsigned(0 downto 0);
    signal w68 : unsigned(9 downto 0);
    signal w69 : unsigned(0 downto 0);
    signal w70 : unsigned(0 downto 0);
    signal w71 : unsigned(0 downto 0);
    signal w72 : unsigned(0 downto 0);
    signal w73 : unsigned(0 downto 0);
    signal w74 : unsigned(0 downto 0);
    signal w75 : unsigned(8 downto 0);
    signal n_hb : unsigned(8 downto 0) := (others => '0');
    signal w76 : unsigned(0 downto 0);
    signal w77 : unsigned(0 downto 0);
    signal w78 : unsigned(9 downto 0);
    signal w79 : unsigned(0 downto 0);
    signal w80 : unsigned(0 downto 0);
    signal w81 : unsigned(0 downto 0);
    signal w82 : unsigned(0 downto 0);
    signal w83 : unsigned(0 downto 0);
    signal w84 : unsigned(8 downto 0);
    signal n_x_ty : unsigned(8 downto 0) := (others => '0');
    signal w85 : unsigned(12 downto 0);
    signal w86 : unsigned(0 downto 0);
    signal w87 : unsigned(12 downto 0);
    signal w88 : unsigned(8 downto 0);
    signal n_x_tc : unsigned(8 downto 0) := (others => '0');
    signal w89 : unsigned(12 downto 0);
    signal w90 : unsigned(0 downto 0);
    signal w91 : unsigned(12 downto 0);
    signal w92 : unsigned(8 downto 0);
    signal n_px : unsigned(8 downto 0) := (others => '0');
    signal w93 : unsigned(0 downto 0);
    signal w94 : unsigned(0 downto 0);
    signal w95 : unsigned(7 downto 0);
    signal w96 : unsigned(8 downto 0);
    signal n_px_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_px_d2 : unsigned(8 downto 0) := (others => '0');
    signal n_px_d3 : unsigned(8 downto 0) := (others => '0');
    signal n_px_d4 : unsigned(8 downto 0) := (others => '0');
    signal n_px_d5 : unsigned(8 downto 0) := (others => '0');
    signal n_px_d6 : unsigned(8 downto 0) := (others => '0');
    signal n_px_d7 : unsigned(8 downto 0) := (others => '0');
    signal n_px_d8 : unsigned(8 downto 0) := (others => '0');
    signal n_px_d9 : unsigned(8 downto 0) := (others => '0');
    signal n_py : unsigned(9 downto 0) := (others => '0');
    signal w97 : unsigned(9 downto 0);
    signal n_py_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_py_d2 : unsigned(9 downto 0) := (others => '0');
    signal n_py_d3 : unsigned(9 downto 0) := (others => '0');
    signal n_py_d4 : unsigned(9 downto 0) := (others => '0');
    signal n_py_d5 : unsigned(9 downto 0) := (others => '0');
    signal n_py_d6 : unsigned(9 downto 0) := (others => '0');
    signal n_py_d7 : unsigned(9 downto 0) := (others => '0');
    signal n_py_d8 : unsigned(9 downto 0) := (others => '0');
    signal n_py_d9 : unsigned(9 downto 0) := (others => '0');
    signal n_i2 : unsigned(6 downto 0) := (others => '0');
    signal w98 : unsigned(0 downto 0);
    signal w99 : unsigned(0 downto 0);
    signal w100 : unsigned(0 downto 0);
    signal w101 : unsigned(6 downto 0);
    signal w102 : unsigned(5 downto 0);
    signal w103 : unsigned(6 downto 0);
    signal n_i2_d1 : unsigned(6 downto 0) := (others => '0');
    signal n_i2_d2 : unsigned(6 downto 0) := (others => '0');
    signal n_i2_d3 : unsigned(6 downto 0) := (others => '0');
    signal n_i2_d4 : unsigned(6 downto 0) := (others => '0');
    signal n_i2_d5 : unsigned(6 downto 0) := (others => '0');
    signal n_i2_d6 : unsigned(6 downto 0) := (others => '0');
    signal n_i2_d7 : unsigned(6 downto 0) := (others => '0');
    signal n_i2_d8 : unsigned(6 downto 0) := (others => '0');
    signal n_i2_d9 : unsigned(6 downto 0) := (others => '0');
    signal n_i2_d10 : unsigned(6 downto 0) := (others => '0');
    signal n_wp : unsigned(8 downto 0) := (others => '0');
    signal w104 : unsigned(8 downto 0);
    signal w105 : unsigned(8 downto 0);
    signal w106 : unsigned(9 downto 0);
    signal w107 : unsigned(8 downto 0);
    signal n_wp_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_wp_d2 : unsigned(8 downto 0) := (others => '0');
    signal n_wp_d3 : unsigned(8 downto 0) := (others => '0');
    signal n_wp_d4 : unsigned(8 downto 0) := (others => '0');
    signal n_wp_d5 : unsigned(8 downto 0) := (others => '0');
    signal n_x_wy : unsigned(7 downto 0) := (others => '0');
    signal w108 : unsigned(9 downto 0);
    signal w109 : unsigned(7 downto 0);
    signal n_x_wc : unsigned(7 downto 0) := (others => '0');
    signal w110 : unsigned(8 downto 0);
    signal w111 : unsigned(7 downto 0);
    signal n_ax : unsigned(7 downto 0) := (others => '0');
    signal w112 : unsigned(0 downto 0);
    signal w113 : unsigned(8 downto 0);
    signal w114 : unsigned(7 downto 0);
    signal n_ay : unsigned(8 downto 0) := (others => '0');
    signal w115 : unsigned(0 downto 0);
    signal w116 : unsigned(9 downto 0);
    signal w117 : unsigned(8 downto 0);
    signal n_xx_0 : unsigned(11 downto 0) := (others => '0');
    signal w118 : unsigned(6 downto 0);
    signal w119 : unsigned(11 downto 0);
    signal n_xx_1 : unsigned(5 downto 0) := (others => '0');
    signal w120 : unsigned(5 downto 0);
    signal n_yy_0 : unsigned(12 downto 0) := (others => '0');
    signal w121 : unsigned(7 downto 0);
    signal w122 : unsigned(12 downto 0);
    signal n_yy_1 : unsigned(7 downto 0) := (others => '0');
    signal w123 : unsigned(7 downto 0);
    signal n_xx : unsigned(5 downto 0) := (others => '0');
    signal w124 : unsigned(13 downto 0);
    signal w125 : unsigned(13 downto 0);
    signal w126 : unsigned(5 downto 0);
    signal n_yy : unsigned(6 downto 0) := (others => '0');
    signal w127 : unsigned(15 downto 0);
    signal w128 : unsigned(15 downto 0);
    signal w129 : unsigned(6 downto 0);
    signal n_rn : unsigned(4 downto 0) := (others => '0');
    signal w130 : unsigned(4 downto 0);
    signal n_r2 : unsigned(7 downto 0) := (others => '0');
    signal w131 : unsigned(7 downto 0);
    signal n_cls : unsigned(1 downto 0) := (others => '0');
    signal w132 : unsigned(4 downto 0);
    signal w133 : unsigned(4 downto 0);
    signal w134 : unsigned(1 downto 0);
    signal n_kr_0 : unsigned(10 downto 0) := (others => '0');
    signal w135 : unsigned(3 downto 0);
    signal w136 : unsigned(10 downto 0);
    signal n_kr_1 : unsigned(9 downto 0) := (others => '0');
    signal w137 : unsigned(2 downto 0);
    signal w138 : unsigned(9 downto 0);
    signal n_kr : unsigned(6 downto 0) := (others => '0');
    signal w139 : unsigned(13 downto 0);
    signal w140 : unsigned(13 downto 0);
    signal w141 : unsigned(6 downto 0);
    signal n_mt : unsigned(12 downto 0) := (others => '0');
    type t_mt is array (0 to 255) of std_logic_vector(12 downto 0);
    signal r_mt : t_mt := (others => (others => '0'));
    attribute no_rw_check of r_mt : signal is true;
    signal q_mt : unsigned(12 downto 0) := (others => '0');
    signal a_mt : unsigned(7 downto 0) := (others => '0');
    signal w142 : unsigned(5 downto 0);
    signal w143 : unsigned(0 downto 0);
    signal w144 : unsigned(0 downto 0);
    signal w145 : unsigned(0 downto 0);
    signal w146 : unsigned(5 downto 0);
    signal w147 : unsigned(7 downto 0);
    signal n_bn : unsigned(7 downto 0) := (others => '0');
    signal w148 : unsigned(5 downto 0);
    signal w149 : unsigned(7 downto 0);
    signal n_wb_0 : unsigned(16 downto 0) := (others => '0');
    signal w150 : unsigned(3 downto 0);
    signal w151 : unsigned(16 downto 0);
    signal n_wb_1 : unsigned(16 downto 0) := (others => '0');
    signal w152 : unsigned(3 downto 0);
    signal w153 : unsigned(16 downto 0);
    signal n_wb : unsigned(12 downto 0) := (others => '0');
    signal w154 : unsigned(20 downto 0);
    signal w155 : unsigned(20 downto 0);
    signal w156 : unsigned(12 downto 0);
    signal n_qx_0 : unsigned(16 downto 0) := (others => '0');
    signal w157 : unsigned(3 downto 0);
    signal w158 : unsigned(16 downto 0);
    signal n_qx_1 : unsigned(16 downto 0) := (others => '0');
    signal w159 : unsigned(3 downto 0);
    signal w160 : unsigned(16 downto 0);
    signal n_qx_2 : unsigned(13 downto 0) := (others => '0');
    signal w161 : unsigned(0 downto 0);
    signal w162 : unsigned(13 downto 0);
    signal n_qx_2_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_qy_0 : unsigned(16 downto 0) := (others => '0');
    signal w163 : unsigned(3 downto 0);
    signal w164 : unsigned(16 downto 0);
    signal n_qy_1 : unsigned(16 downto 0) := (others => '0');
    signal w165 : unsigned(3 downto 0);
    signal w166 : unsigned(16 downto 0);
    signal n_qy_2 : unsigned(14 downto 0) := (others => '0');
    signal w167 : unsigned(1 downto 0);
    signal w168 : unsigned(14 downto 0);
    signal n_qy_2_d1 : unsigned(14 downto 0) := (others => '0');
    signal n_cx_0 : unsigned(12 downto 0) := (others => '0');
    signal w169 : unsigned(3 downto 0);
    signal w170 : unsigned(12 downto 0);
    signal n_cx_1 : unsigned(11 downto 0) := (others => '0');
    signal w171 : unsigned(2 downto 0);
    signal w172 : unsigned(11 downto 0);
    signal n_qx_s57 : unsigned(20 downto 0) := (others => '0');
    signal w173 : unsigned(20 downto 0);
    signal w174 : unsigned(20 downto 0);
    signal n_qy_s62 : unsigned(20 downto 0) := (others => '0');
    signal w175 : unsigned(20 downto 0);
    signal w176 : unsigned(20 downto 0);
    signal n_cy : unsigned(10 downto 0) := (others => '0');
    signal w177 : unsigned(10 downto 0);
    signal n_cx : unsigned(12 downto 0) := (others => '0');
    signal w178 : unsigned(15 downto 0);
    signal w179 : unsigned(15 downto 0);
    signal w180 : unsigned(12 downto 0);
    signal n_qx : unsigned(13 downto 0) := (others => '0');
    signal w181 : unsigned(21 downto 0);
    signal w182 : unsigned(21 downto 0);
    signal w183 : unsigned(13 downto 0);
    signal n_qy : unsigned(13 downto 0) := (others => '0');
    signal w184 : unsigned(22 downto 0);
    signal w185 : unsigned(22 downto 0);
    signal w186 : unsigned(13 downto 0);
    signal n_u1 : unsigned(13 downto 0) := (others => '0');
    signal w187 : unsigned(10 downto 0);
    signal w188 : unsigned(11 downto 0);
    signal w189 : unsigned(13 downto 0);
    signal w190 : unsigned(14 downto 0);
    signal w191 : unsigned(13 downto 0);
    signal w192 : unsigned(9 downto 0);
    signal w193 : unsigned(13 downto 0);
    signal n_u1_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_u1_d2 : unsigned(13 downto 0) := (others => '0');
    signal n_v0 : unsigned(13 downto 0) := (others => '0');
    signal w194 : unsigned(11 downto 0);
    signal w195 : unsigned(13 downto 0);
    signal w196 : unsigned(14 downto 0);
    signal w197 : unsigned(13 downto 0);
    signal n_v0_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_v1 : unsigned(14 downto 0) := (others => '0');
    signal w198 : unsigned(12 downto 0);
    signal w199 : unsigned(13 downto 0);
    signal w200 : unsigned(11 downto 0);
    signal w201 : unsigned(12 downto 0);
    signal w202 : unsigned(14 downto 0);
    signal n_v2 : unsigned(14 downto 0) := (others => '0');
    signal w203 : unsigned(12 downto 0);
    signal w204 : unsigned(9 downto 0);
    signal w205 : unsigned(11 downto 0);
    signal w206 : unsigned(11 downto 0);
    signal w207 : unsigned(14 downto 0);
    signal w208 : unsigned(10 downto 0);
    signal w209 : unsigned(14 downto 0);
    signal n_xox : unsigned(1 downto 0) := (others => '0');
    signal n_xoxx : unsigned(1 downto 0) := (others => '0');
    signal n_c_u : unsigned(13 downto 0) := (others => '0');
    signal w210 : unsigned(12 downto 0);
    signal w211 : unsigned(1 downto 0);
    signal w212 : unsigned(0 downto 0);
    signal w213 : unsigned(3 downto 0);
    signal w214 : unsigned(2 downto 0);
    signal w215 : unsigned(14 downto 0);
    signal w216 : unsigned(13 downto 0);
    signal n_c_v : unsigned(13 downto 0) := (others => '0');
    signal w217 : unsigned(13 downto 0);
    signal w218 : unsigned(12 downto 0);
    signal w219 : unsigned(1 downto 0);
    signal w220 : unsigned(0 downto 0);
    signal w221 : unsigned(3 downto 0);
    signal w222 : unsigned(2 downto 0);
    signal w223 : unsigned(14 downto 0);
    signal w224 : unsigned(13 downto 0);
    signal n_c_cu : unsigned(12 downto 0) := (others => '0');
    signal w225 : unsigned(11 downto 0);
    signal w226 : unsigned(1 downto 0);
    signal w227 : unsigned(0 downto 0);
    signal w228 : unsigned(4 downto 0);
    signal w229 : unsigned(3 downto 0);
    signal w230 : unsigned(13 downto 0);
    signal w231 : unsigned(12 downto 0);
    signal n_c_cv : unsigned(11 downto 0) := (others => '0');
    signal w232 : unsigned(10 downto 0);
    signal w233 : unsigned(2 downto 0);
    signal w234 : unsigned(0 downto 0);
    signal w235 : unsigned(4 downto 0);
    signal w236 : unsigned(4 downto 0);
    signal w237 : unsigned(12 downto 0);
    signal w238 : unsigned(11 downto 0);
    signal n_c_ve : unsigned(5 downto 0) := (others => '0');
    signal w239 : unsigned(11 downto 0);
    signal w240 : unsigned(5 downto 0);
    signal w241 : unsigned(5 downto 0);
    signal w242 : unsigned(0 downto 0);
    signal w243 : unsigned(0 downto 0);
    signal w244 : unsigned(6 downto 0);
    signal w245 : unsigned(5 downto 0);
    signal w246 : unsigned(5 downto 0);
    signal n_c_vo : unsigned(5 downto 0) := (others => '0');
    signal w247 : unsigned(5 downto 0);
    signal w248 : unsigned(5 downto 0);
    signal n_c_vf : unsigned(4 downto 0) := (others => '0');
    signal w249 : unsigned(0 downto 0);
    signal w250 : unsigned(6 downto 0);
    signal w251 : unsigned(6 downto 0);
    signal w252 : unsigned(0 downto 0);
    signal w253 : unsigned(3 downto 0);
    signal w254 : unsigned(3 downto 0);
    signal w255 : unsigned(0 downto 0);
    signal w256 : unsigned(3 downto 0);
    signal w257 : unsigned(0 downto 0);
    signal w258 : unsigned(4 downto 0);
    signal n_c_vf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_ue : unsigned(5 downto 0) := (others => '0');
    signal w259 : unsigned(11 downto 0);
    signal w260 : unsigned(5 downto 0);
    signal w261 : unsigned(5 downto 0);
    signal w262 : unsigned(0 downto 0);
    signal w263 : unsigned(0 downto 0);
    signal w264 : unsigned(6 downto 0);
    signal w265 : unsigned(5 downto 0);
    signal w266 : unsigned(5 downto 0);
    signal n_c_uo : unsigned(5 downto 0) := (others => '0');
    signal w267 : unsigned(5 downto 0);
    signal w268 : unsigned(5 downto 0);
    signal n_c_uf : unsigned(4 downto 0) := (others => '0');
    signal w269 : unsigned(0 downto 0);
    signal w270 : unsigned(6 downto 0);
    signal w271 : unsigned(6 downto 0);
    signal w272 : unsigned(0 downto 0);
    signal w273 : unsigned(3 downto 0);
    signal w274 : unsigned(3 downto 0);
    signal w275 : unsigned(0 downto 0);
    signal w276 : unsigned(3 downto 0);
    signal w277 : unsigned(0 downto 0);
    signal w278 : unsigned(4 downto 0);
    signal n_c_uf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qe : unsigned(3 downto 0) := (others => '0');
    signal w279 : unsigned(9 downto 0);
    signal w280 : unsigned(3 downto 0);
    signal w281 : unsigned(3 downto 0);
    signal w282 : unsigned(0 downto 0);
    signal w283 : unsigned(0 downto 0);
    signal w284 : unsigned(4 downto 0);
    signal w285 : unsigned(3 downto 0);
    signal w286 : unsigned(3 downto 0);
    signal n_c_qo : unsigned(3 downto 0) := (others => '0');
    signal w287 : unsigned(3 downto 0);
    signal w288 : unsigned(3 downto 0);
    signal n_c_qf : unsigned(4 downto 0) := (others => '0');
    signal w289 : unsigned(0 downto 0);
    signal w290 : unsigned(4 downto 0);
    signal w291 : unsigned(4 downto 0);
    signal w292 : unsigned(0 downto 0);
    signal w293 : unsigned(3 downto 0);
    signal w294 : unsigned(3 downto 0);
    signal w295 : unsigned(0 downto 0);
    signal w296 : unsigned(3 downto 0);
    signal w297 : unsigned(0 downto 0);
    signal w298 : unsigned(4 downto 0);
    signal n_c_qf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pe : unsigned(4 downto 0) := (others => '0');
    signal w299 : unsigned(10 downto 0);
    signal w300 : unsigned(4 downto 0);
    signal w301 : unsigned(4 downto 0);
    signal w302 : unsigned(0 downto 0);
    signal w303 : unsigned(0 downto 0);
    signal w304 : unsigned(5 downto 0);
    signal w305 : unsigned(4 downto 0);
    signal w306 : unsigned(4 downto 0);
    signal n_c_po : unsigned(4 downto 0) := (others => '0');
    signal w307 : unsigned(4 downto 0);
    signal w308 : unsigned(4 downto 0);
    signal n_c_pf : unsigned(4 downto 0) := (others => '0');
    signal w309 : unsigned(0 downto 0);
    signal w310 : unsigned(5 downto 0);
    signal w311 : unsigned(5 downto 0);
    signal w312 : unsigned(0 downto 0);
    signal w313 : unsigned(3 downto 0);
    signal w314 : unsigned(3 downto 0);
    signal w315 : unsigned(0 downto 0);
    signal w316 : unsigned(3 downto 0);
    signal w317 : unsigned(0 downto 0);
    signal w318 : unsigned(4 downto 0);
    signal n_c_pf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_xoxxx : unsigned(1 downto 0) := (others => '0');
    signal n_lxg : unsigned(24 downto 0) := (others => '0');
    signal n_st00 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st01 : unsigned(3 downto 0) := (others => '0');
    signal n_st10 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st11 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00 : unsigned(3 downto 0) := (others => '0');
    signal w319 : unsigned(0 downto 0);
    signal n_sc00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc01 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc11 : unsigned(3 downto 0) := (others => '0');
    signal n_isbx : unsigned(0 downto 0) := (others => '0');
    signal w320 : unsigned(9 downto 0);
    signal w321 : unsigned(8 downto 0);
    signal w322 : unsigned(0 downto 0);
    signal w323 : unsigned(8 downto 0);
    signal w324 : unsigned(0 downto 0);
    signal w325 : unsigned(0 downto 0);
    signal n_frx : unsigned(9 downto 0) := (others => '0');
    signal n_l_yd0 : unsigned(4 downto 0) := (others => '0');
    signal w326 : unsigned(4 downto 0);
    signal n_l_yd1 : unsigned(4 downto 0) := (others => '0');
    signal w327 : unsigned(4 downto 0);
    signal n_l_cd0 : unsigned(4 downto 0) := (others => '0');
    signal w328 : unsigned(4 downto 0);
    signal n_l_cd1 : unsigned(4 downto 0) := (others => '0');
    signal w329 : unsigned(4 downto 0);
    signal n_pxx : unsigned(8 downto 0) := (others => '0');
    signal w330 : unsigned(0 downto 0);
    signal w331 : unsigned(0 downto 0);
    signal w332 : unsigned(7 downto 0);
    signal w333 : unsigned(8 downto 0);
    signal n_pxx_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_pxx_d2 : unsigned(8 downto 0) := (others => '0');
    signal n_pxx_d3 : unsigned(8 downto 0) := (others => '0');
    signal n_pxx_d4 : unsigned(8 downto 0) := (others => '0');
    signal n_pyx : unsigned(9 downto 0) := (others => '0');
    signal w334 : unsigned(9 downto 0);
    signal n_pyx_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_pyx_d2 : unsigned(9 downto 0) := (others => '0');
    signal n_pyx_d3 : unsigned(9 downto 0) := (others => '0');
    signal n_pyx_d4 : unsigned(9 downto 0) := (others => '0');
    signal n_pyx_d5 : unsigned(9 downto 0) := (others => '0');
    signal n_l_ym0 : unsigned(8 downto 0) := (others => '0');
    signal w335 : unsigned(9 downto 0);
    signal w336 : unsigned(8 downto 0);
    signal n_l_ym1 : unsigned(8 downto 0) := (others => '0');
    signal w337 : unsigned(9 downto 0);
    signal w338 : unsigned(8 downto 0);
    signal n_l_cm0 : unsigned(8 downto 0) := (others => '0');
    signal w339 : unsigned(9 downto 0);
    signal w340 : unsigned(8 downto 0);
    signal n_l_cm1 : unsigned(8 downto 0) := (others => '0');
    signal w341 : unsigned(9 downto 0);
    signal w342 : unsigned(8 downto 0);
    signal n_gx : unsigned(7 downto 0) := (others => '0');
    signal w343 : unsigned(0 downto 0);
    signal w344 : unsigned(8 downto 0);
    signal w345 : unsigned(7 downto 0);
    signal n_gx_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_gy : unsigned(8 downto 0) := (others => '0');
    signal w346 : unsigned(0 downto 0);
    signal w347 : unsigned(9 downto 0);
    signal w348 : unsigned(8 downto 0);
    signal n_l_yh0 : unsigned(7 downto 0) := (others => '0');
    signal w349 : unsigned(7 downto 0);
    signal w350 : unsigned(9 downto 0);
    signal w351 : unsigned(7 downto 0);
    signal n_l_yh0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh1 : unsigned(7 downto 0) := (others => '0');
    signal w352 : unsigned(7 downto 0);
    signal w353 : unsigned(9 downto 0);
    signal w354 : unsigned(7 downto 0);
    signal n_l_ch0 : unsigned(7 downto 0) := (others => '0');
    signal w355 : unsigned(7 downto 0);
    signal w356 : unsigned(9 downto 0);
    signal w357 : unsigned(7 downto 0);
    signal n_l_ch0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch1 : unsigned(7 downto 0) := (others => '0');
    signal w358 : unsigned(7 downto 0);
    signal w359 : unsigned(9 downto 0);
    signal w360 : unsigned(7 downto 0);
    signal n_hy : unsigned(9 downto 0) := (others => '0');
    signal w361 : unsigned(11 downto 0);
    signal w362 : unsigned(12 downto 0);
    signal w363 : unsigned(16 downto 0);
    signal w364 : unsigned(16 downto 0);
    signal w365 : unsigned(13 downto 0);
    signal w366 : unsigned(16 downto 0);
    signal w367 : unsigned(9 downto 0);
    signal w368 : unsigned(9 downto 0);
    signal n_gyy_0 : unsigned(12 downto 0) := (others => '0');
    signal w369 : unsigned(7 downto 0);
    signal w370 : unsigned(12 downto 0);
    signal n_gyy_1 : unsigned(7 downto 0) := (others => '0');
    signal w371 : unsigned(7 downto 0);
    signal n_gxx_0 : unsigned(11 downto 0) := (others => '0');
    signal w372 : unsigned(6 downto 0);
    signal w373 : unsigned(11 downto 0);
    signal n_gxx_1 : unsigned(5 downto 0) := (others => '0');
    signal w374 : unsigned(5 downto 0);
    signal n_l_ye : unsigned(8 downto 0) := (others => '0');
    signal w375 : unsigned(8 downto 0);
    signal n_l_ce : unsigned(8 downto 0) := (others => '0');
    signal w376 : unsigned(8 downto 0);
    signal n_xi : unsigned(13 downto 0) := (others => '0');
    signal n_rt : unsigned(9 downto 0) := (others => '0');
    signal w377 : unsigned(0 downto 0);
    signal w378 : unsigned(9 downto 0);
    signal w379 : unsigned(9 downto 0);
    signal n_gyy : unsigned(8 downto 0) := (others => '0');
    signal w380 : unsigned(15 downto 0);
    signal w381 : unsigned(15 downto 0);
    signal w382 : unsigned(8 downto 0);
    signal n_gyy_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_gxx : unsigned(7 downto 0) := (others => '0');
    signal w383 : unsigned(13 downto 0);
    signal w384 : unsigned(13 downto 0);
    signal w385 : unsigned(7 downto 0);
    signal n_l_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w386 : unsigned(2 downto 0);
    signal w387 : unsigned(11 downto 0);
    signal n_l_yg_1 : unsigned(10 downto 0) := (others => '0');
    signal w388 : unsigned(1 downto 0);
    signal w389 : unsigned(10 downto 0);
    signal n_l_cg_0 : unsigned(11 downto 0) := (others => '0');
    signal w390 : unsigned(2 downto 0);
    signal w391 : unsigned(11 downto 0);
    signal n_l_cg_1 : unsigned(10 downto 0) := (others => '0');
    signal w392 : unsigned(1 downto 0);
    signal w393 : unsigned(10 downto 0);
    signal n_irx : unsigned(10 downto 0) := (others => '0');
    signal w394 : unsigned(8 downto 0);
    signal w395 : unsigned(7 downto 0);
    signal w396 : unsigned(10 downto 0);
    signal n_iry : unsigned(10 downto 0) := (others => '0');
    signal w397 : unsigned(11 downto 0);
    signal w398 : unsigned(11 downto 0);
    signal w399 : unsigned(9 downto 0);
    signal w400 : unsigned(10 downto 0);
    signal n_r1 : unsigned(0 downto 0) := (others => '0');
    signal w401 : unsigned(0 downto 0);
    signal w402 : unsigned(0 downto 0);
    signal n_r1_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_r1_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_r1_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_r1_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_r1_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_r1_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_r2e : unsigned(0 downto 0) := (others => '0');
    signal w403 : unsigned(0 downto 0);
    signal w404 : unsigned(0 downto 0);
    signal n_r2e_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_r2e_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_r2e_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_r2e_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_r2e_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_r2e_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_gr : unsigned(9 downto 0) := (others => '0');
    signal w405 : unsigned(9 downto 0);
    signal n_la : unsigned(7 downto 0) := (others => '0');
    signal w406 : unsigned(6 downto 0);
    signal w407 : unsigned(11 downto 0);
    signal w408 : unsigned(11 downto 0);
    signal w409 : unsigned(12 downto 0);
    signal w410 : unsigned(6 downto 0);
    signal w411 : unsigned(7 downto 0);
    signal n_l_yg : unsigned(8 downto 0) := (others => '0');
    signal w412 : unsigned(13 downto 0);
    signal w413 : unsigned(13 downto 0);
    signal w414 : unsigned(8 downto 0);
    signal n_l_cg : unsigned(8 downto 0) := (others => '0');
    signal w415 : unsigned(13 downto 0);
    signal w416 : unsigned(13 downto 0);
    signal w417 : unsigned(8 downto 0);
    signal n_irp : unsigned(8 downto 0) := (others => '0');
    signal w418 : unsigned(11 downto 0);
    signal w419 : unsigned(8 downto 0);
    signal n_xoxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_lb : unsigned(7 downto 0) := (others => '0');
    signal w420 : unsigned(7 downto 0);
    signal w421 : unsigned(7 downto 0);
    signal w422 : unsigned(11 downto 0);
    signal w423 : unsigned(11 downto 0);
    signal w424 : unsigned(12 downto 0);
    signal w425 : unsigned(12 downto 0);
    signal w426 : unsigned(6 downto 0);
    signal w427 : unsigned(7 downto 0);
    signal w428 : unsigned(0 downto 0);
    signal w429 : unsigned(7 downto 0);
    signal n_sr : unsigned(5 downto 0) := (others => '0');
    signal w430 : unsigned(5 downto 0);
    signal w431 : unsigned(4 downto 0);
    signal w432 : unsigned(5 downto 0);
    signal n_sp0 : unsigned(11 downto 0) := (others => '0');
    signal w433 : unsigned(9 downto 0);
    signal w434 : unsigned(9 downto 0);
    signal w435 : unsigned(9 downto 0);
    signal w436 : unsigned(10 downto 0);
    signal w437 : unsigned(8 downto 0);
    signal w438 : unsigned(11 downto 0);
    signal n_l_y : unsigned(7 downto 0) := (others => '0');
    signal w439 : unsigned(9 downto 0);
    signal w440 : unsigned(7 downto 0);
    signal n_l_c : unsigned(7 downto 0) := (others => '0');
    signal w441 : unsigned(9 downto 0);
    signal w442 : unsigned(7 downto 0);
    signal n_l_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_c_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_ls_0 : unsigned(10 downto 0) := (others => '0');
    signal w443 : unsigned(6 downto 0);
    signal w444 : unsigned(3 downto 0);
    signal w445 : unsigned(10 downto 0);
    signal n_ls_1 : unsigned(7 downto 0) := (others => '0');
    signal w446 : unsigned(1 downto 0);
    signal w447 : unsigned(7 downto 0);
    signal n_sp1 : unsigned(11 downto 0) := (others => '0');
    signal w448 : unsigned(8 downto 0);
    signal w449 : unsigned(11 downto 0);
    signal w450 : unsigned(13 downto 0);
    signal w451 : unsigned(13 downto 0);
    signal w452 : unsigned(10 downto 0);
    signal w453 : unsigned(11 downto 0);
    signal n_ir : unsigned(15 downto 0) := (others => '0');
    type t_ir is array (0 to 255) of std_logic_vector(15 downto 0);
    signal r_ir : t_ir := (others => (others => '0'));
    attribute no_rw_check of r_ir : signal is true;
    signal q_ir : unsigned(15 downto 0) := (others => '0');
    signal w454 : unsigned(6 downto 0);
    signal w455 : unsigned(0 downto 0);
    signal w456 : unsigned(7 downto 0);
    signal n_yl : unsigned(7 downto 0) := (others => '0');
    signal w457 : unsigned(0 downto 0);
    signal w458 : unsigned(8 downto 0);
    signal w459 : unsigned(0 downto 0);
    signal w460 : unsigned(0 downto 0);
    signal w461 : unsigned(7 downto 0);
    signal n_ls : unsigned(6 downto 0) := (others => '0');
    signal w462 : unsigned(11 downto 0);
    signal w463 : unsigned(12 downto 0);
    signal w464 : unsigned(6 downto 0);
    signal n_sp2 : unsigned(2 downto 0) := (others => '0');
    signal w465 : unsigned(0 downto 0);
    signal w466 : unsigned(7 downto 0);
    signal w467 : unsigned(0 downto 0);
    signal w468 : unsigned(2 downto 0);
    signal n_sp2_d1 : unsigned(2 downto 0) := (others => '0');
    signal n_sp2_d2 : unsigned(2 downto 0) := (others => '0');
    signal n_sp2_d3 : unsigned(2 downto 0) := (others => '0');
    signal n_sp2_d4 : unsigned(2 downto 0) := (others => '0');
    signal n_sp2_d5 : unsigned(2 downto 0) := (others => '0');
    signal n_yt_0 : unsigned(11 downto 0) := (others => '0');
    signal w469 : unsigned(7 downto 0);
    signal w470 : unsigned(6 downto 0);
    signal w471 : unsigned(3 downto 0);
    signal w472 : unsigned(11 downto 0);
    signal n_yt_1 : unsigned(10 downto 0) := (others => '0');
    signal w473 : unsigned(2 downto 0);
    signal w474 : unsigned(10 downto 0);
    signal n_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w475 : unsigned(7 downto 0);
    signal w476 : unsigned(6 downto 0);
    signal w477 : unsigned(3 downto 0);
    signal w478 : unsigned(11 downto 0);
    signal n_yg_1 : unsigned(10 downto 0) := (others => '0');
    signal w479 : unsigned(2 downto 0);
    signal w480 : unsigned(10 downto 0);
    signal n_li : unsigned(6 downto 0) := (others => '0');
    signal w481 : unsigned(6 downto 0);
    signal w482 : unsigned(6 downto 0);
    signal n_yt : unsigned(9 downto 0) := (others => '0');
    signal w483 : unsigned(14 downto 0);
    signal w484 : unsigned(14 downto 0);
    signal w485 : unsigned(9 downto 0);
    signal n_yg : unsigned(8 downto 0) := (others => '0');
    signal w486 : unsigned(14 downto 0);
    signal w487 : unsigned(14 downto 0);
    signal w488 : unsigned(8 downto 0);
    signal n_lg_0 : unsigned(10 downto 0) := (others => '0');
    signal w489 : unsigned(3 downto 0);
    signal w490 : unsigned(10 downto 0);
    signal n_lg_1 : unsigned(8 downto 0) := (others => '0');
    signal w491 : unsigned(1 downto 0);
    signal w492 : unsigned(8 downto 0);
    signal n_kt : unsigned(7 downto 0) := (others => '0');
    signal w493 : unsigned(10 downto 0);
    signal w494 : unsigned(0 downto 0);
    signal w495 : unsigned(7 downto 0);
    signal n_yi : unsigned(7 downto 0) := (others => '0');
    signal w496 : unsigned(0 downto 0);
    signal w497 : unsigned(0 downto 0);
    signal w498 : unsigned(0 downto 0);
    signal w499 : unsigned(7 downto 0);
    signal n_lg : unsigned(6 downto 0) := (others => '0');
    signal w500 : unsigned(12 downto 0);
    signal w501 : unsigned(12 downto 0);
    signal w502 : unsigned(6 downto 0);
    signal n_yr : unsigned(7 downto 0) := (others => '0');
    signal w503 : unsigned(0 downto 0);
    signal w504 : unsigned(0 downto 0);
    signal w505 : unsigned(0 downto 0);
    signal w506 : unsigned(7 downto 0);
    signal w507 : unsigned(6 downto 0);
    signal w508 : unsigned(7 downto 0);
    signal w509 : unsigned(7 downto 0);
    signal w510 : unsigned(7 downto 0);
    signal n_kr2 : unsigned(7 downto 0) := (others => '0');
    signal w511 : unsigned(0 downto 0);
    signal w512 : unsigned(6 downto 0);
    signal w513 : unsigned(7 downto 0);
    signal w514 : unsigned(7 downto 0);
    signal n_lt : unsigned(6 downto 0) := (others => '0');
    signal w515 : unsigned(6 downto 0);
    signal w516 : unsigned(6 downto 0);
    signal n_sh_y_0 : unsigned(11 downto 0) := (others => '0');
    signal w517 : unsigned(3 downto 0);
    signal w518 : unsigned(11 downto 0);
    signal n_sh_y_1 : unsigned(10 downto 0) := (others => '0');
    signal w519 : unsigned(2 downto 0);
    signal w520 : unsigned(10 downto 0);
    signal n_sh_c_0 : unsigned(11 downto 0) := (others => '0');
    signal w521 : unsigned(5 downto 0);
    signal w522 : unsigned(3 downto 0);
    signal w523 : unsigned(11 downto 0);
    signal n_sh_c_1 : unsigned(9 downto 0) := (others => '0');
    signal w524 : unsigned(1 downto 0);
    signal w525 : unsigned(9 downto 0);
    signal n_sp_0 : unsigned(7 downto 0) := (others => '0');
    signal w526 : unsigned(7 downto 0);
    signal n_sh_y : unsigned(8 downto 0) := (others => '0');
    signal w527 : unsigned(14 downto 0);
    signal w528 : unsigned(14 downto 0);
    signal w529 : unsigned(8 downto 0);
    signal n_sh_c : unsigned(8 downto 0) := (others => '0');
    signal w530 : unsigned(13 downto 0);
    signal w531 : unsigned(13 downto 0);
    signal w532 : unsigned(8 downto 0);
    signal n_sh_ys : unsigned(7 downto 0) := (others => '0');
    signal w533 : unsigned(0 downto 0);
    signal w534 : unsigned(9 downto 0);
    signal w535 : unsigned(1 downto 0);
    signal w536 : unsigned(0 downto 0);
    signal w537 : unsigned(7 downto 0);
    signal n_sh_ys_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_cs : unsigned(7 downto 0) := (others => '0');
    signal w538 : unsigned(0 downto 0);
    signal w539 : unsigned(7 downto 0);
    signal n_sh_cs_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_cs_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_cs_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_cs_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_z_a : unsigned(8 downto 0) := (others => '0');
    signal w540 : unsigned(8 downto 0);
    signal n_z_ca : unsigned(8 downto 0) := (others => '0');
    signal w541 : unsigned(8 downto 0);
    signal n_z_s : unsigned(9 downto 0) := (others => '0');
    signal w542 : unsigned(8 downto 0);
    signal w543 : unsigned(9 downto 0);
    signal n_z_c : unsigned(7 downto 0) := (others => '0');
    signal w544 : unsigned(8 downto 0);
    signal w545 : unsigned(9 downto 0);
    signal w546 : unsigned(6 downto 0);
    signal w547 : unsigned(7 downto 0);
    signal n_z_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_3 : unsigned(11 downto 0) := (others => '0');
    signal w548 : unsigned(10 downto 0);
    signal w549 : unsigned(11 downto 0);
    signal n_z_0 : unsigned(8 downto 0) := (others => '0');
    signal w550 : unsigned(8 downto 0);
    signal n_xoxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_oy : unsigned(9 downto 0) := (others => '0');
    signal w551 : unsigned(12 downto 0);
    signal w552 : unsigned(12 downto 0);
    signal w553 : unsigned(9 downto 0);
    signal w554 : unsigned(12 downto 0);
    signal w555 : unsigned(9 downto 0);
    signal w556 : unsigned(0 downto 0);
    signal w557 : unsigned(6 downto 0);
    signal w558 : unsigned(9 downto 0);
    signal n_ou : unsigned(9 downto 0) := (others => '0');
    signal w559 : unsigned(0 downto 0);
    signal w560 : unsigned(6 downto 0);
    signal w561 : unsigned(7 downto 0);
    signal w562 : unsigned(0 downto 0);
    signal w563 : unsigned(0 downto 0);
    signal w564 : unsigned(6 downto 0);
    signal w565 : unsigned(0 downto 0);
    signal w566 : unsigned(0 downto 0);
    signal w567 : unsigned(9 downto 0);
    signal w568 : unsigned(0 downto 0);
    signal w569 : unsigned(9 downto 0);
    signal w570 : unsigned(9 downto 0);
    signal n_ov : unsigned(9 downto 0) := (others => '0');
    signal w571 : unsigned(6 downto 0);
    signal w572 : unsigned(7 downto 0);
    signal w573 : unsigned(0 downto 0);
    signal w574 : unsigned(0 downto 0);
    signal w575 : unsigned(6 downto 0);
    signal w576 : unsigned(0 downto 0);
    signal w577 : unsigned(0 downto 0);
    signal w578 : unsigned(9 downto 0);
    signal w579 : unsigned(0 downto 0);
    signal w580 : unsigned(9 downto 0);
    signal w581 : unsigned(9 downto 0);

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
            p_av(1 to C_T) <= p_av(0 to C_T - 1);
            p_ax(3)        <= p_av(0) or p_av(2) or p_av(4);
            p_ax(4 to C_T) <= p_ax(3 to C_T - 1);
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

            r_sy <= i1_s & r_sy(0 to C_T + 1);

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
    o_square <= c_ow and c_ir(4) and c_ir(0);
    o_th <= c_ow and c_ir(3) and c_ir(2);
    o_pa <= c_ow and c_ir(4) and c_ir(1);
    o_pb <= c_ow and c_ir(5) and c_ir(0);
    o_lx_0 <= c_ow and c_ir(4) and c_ir(2);
    o_lx_s <= c_ow and c_ir(5) and c_ir(1);
    o_cb <= c_ow and c_ir(6) and c_ir(0);
    o_ca <= c_ow and c_ir(4) and c_ir(3);
    o_rb <= c_ow and c_ir(5) and c_ir(2);
    o_ra <= c_ow and c_ir(6) and c_ir(1);
    o_lh <= c_ow and c_ir(7) and c_ir(0);
    o_wd <= c_ow and c_ir(5) and c_ir(3);
    o_tb <= c_ow and c_ir(6) and c_ir(2);
    o_ta <= c_ow and c_ir(7) and c_ir(1);
    o_mt_a <= c_ow and c_ir(8) and c_ir(0);
    o_mt_d <= c_ow and c_ir(5) and c_ir(4);
    o_kb <= c_ow and c_ir(6) and c_ir(3);
    o_tl <= c_ow and c_ir(7) and c_ir(2);
    o_ir_d <= c_ow and c_ir(8) and c_ir(1);
    o_y0 <= c_ow and c_ir(6) and c_ir(4);
    o_r0 <= c_ow and c_ir(7) and c_ir(3);
    o_rk <= c_ow and c_ir(8) and c_ir(2);
    o_gs <= c_ow and c_ir(6) and c_ir(5);
    o_sk <= c_ow and c_ir(7) and c_ir(4);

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
        variable v_c  : signed(8 downto 0);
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
            v_c := resize(signed(w_old), 9) + signed'("000000" & (w_cc(0) xor w_crw(0)) & w_crw(0) & '1');
            if v_c > 63 then v_4 := "0111"; elsif v_c < -64 then v_4 := "1000"; else v_4 := unsigned(v_c(6 downto 3)); end if;
            sc_we <= (others => '0');
            if w_e3 = '1' and w_nc = '1' then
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
    s_ups(0) <= registers_in(6)(1) when rising_edge(clk);
    s_silver(0) <= registers_in(6)(3) when rising_edge(clk);

    ---------------------------------------------------------------------------
    -- The pixel pipeline
    ---------------------------------------------------------------------------
    w0 <= f_sx(n_sx(12 downto 1), 11);
    w1 <= f_sx(w0, 13) + f_zx(p_sh, 13);
    w2 <= w1(10 downto 0);
    w3 <= w2(9 downto 9);
    w4 <= n_xo(0 downto 0);
    w5 <= w3 xor w4;
    w6 <= w2(8 downto 3);
    w7 <= w5 & w6;
    w8 <= w2(10 downto 10);
    w9 <= w2(9 downto 9);
    w10 <= w9 and w4;
    w11 <= w8 xor w10;
    w12 <= w7 xor (6 downto 0 => w11(0));
    w13 <= w2(9 downto 9);
    w14 <= not w13;
    w15 <= w2(8 downto 3);
    w16 <= w14 & w15;
    w17 <= w2(10 downto 10);
    w18 <= w2(9 downto 9);
    w19 <= w17 xor w18;
    w20 <= not w19;
    w21 <= w16 xor (6 downto 0 => w20(0));
    w22 <= n_sx(9 downto 9);
    w23 <= n_sx(7 downto 5);
    w24 <= "0";
    w25 <= "1" when w23 = f_zx(w24, 3) else "0";
    w26 <= p_sy(6 downto 0);
    w27 <= "1000000";
    w28 <= w26 xor w27;
    w29 <= w28(6 downto 4);
    w30 <= "0";
    w31 <= "1" when w29 = f_zx(w30, 3) else "0";
    w32 <= w25 or w31;
    w33 <= n_sq(18 downto 17);
    w34 <= "0";
    w35 <= "1" when w33 = f_zx(w34, 2) else "0";
    w36 <= "1100";
    w37 <= "11011000";
    w38 <= "1001000";
    w39 <= f_zx(n_s_zl, 8) + f_zx(w38, 8);
    w40 <= w39 & "0";
    w41 <= f_zx(w39, 9) when n_s_bar(0) = '1' else w40;
    w42 <= w41(8 downto 1);
    w43 <= w37 when n_s_r(0) = '1' else w42;
    w44 <= f_zx(w36, 8) when n_s_g(0) = '1' else w43;
    w45 <= "0";
    w46 <= n_s_g or n_s_r;
    w47 <= "1000000";
    w48 <= n_s_z - w47;
    w49 <= w48 & "0";
    w50 <= f_sx(w48, 8) when n_s_bar(0) = '1' else w49;
    w51 <= w50(7 downto 1);
    w52 <= f_zx(w45, 7) when w46(0) = '1' else w51;
    w53 <= f_zx(i3_y_d6, 9) - f_zx(n_s_y, 9);
    w54 <= f_sx(i3_c_d6, 9) - f_sx(n_s_c, 9);
    w55 <= p_cam(3 downto 0);
    w56 <= f_row(n_x_dy, '1', w55, '0', 13);
    w57 <= p_cam(3 downto 0);
    w58 <= f_row(n_x_dc, '1', w57, '0', 13);
    w59 <= n_lx(18 downto 9);
    w60 <= w59(8 downto 0);
    w61 <= w59(9 downto 9);
    w62 <= w60 xor (8 downto 0 => w61(0));
    w63 <= "1" when signed(f_zx(w62, 12)) < signed(p_th) else "0";
    w64 <= not w63;
    w65 <= n_lx(24 downto 19);
    w66 <= n_wq(19 downto 11);
    w67 <= w59(9 downto 9);
    w68 <= n_lx_d1(18 downto 9);
    w69 <= w68(9 downto 9);
    w70 <= not w69;
    w71 <= w67 and w70;
    w72 <= (0 => p_av(6));
    w73 <= not w72;
    w74 <= w71 or w73;
    w75 <= w66 when w74(0) = '1' else n_ha;
    w76 <= w59(9 downto 9);
    w77 <= not w76;
    w78 <= n_lx_d1(18 downto 9);
    w79 <= w78(9 downto 9);
    w80 <= w77 and w79;
    w81 <= (0 => p_av(6));
    w82 <= not w81;
    w83 <= w80 or w82;
    w84 <= w66 when w83(0) = '1' else n_hb;
    w85 <= n_x_dy_d1 & "0000";
    w86 <= p_cam(4 downto 4);
    w87 <= w85 when w86(0) = '1' else n_x_my;
    w88 <= w87(12 downto 4);
    w89 <= n_x_dc_d1 & "0000";
    w90 <= p_cam(4 downto 4);
    w91 <= w89 when w90(0) = '1' else n_x_mc;
    w92 <= w91(12 downto 4);
    w93 <= n_fr(9 downto 9);
    w94 <= w93 xor n_isb;
    w95 <= n_fr(8 downto 1);
    w96 <= w94 & w95;
    w97 <= p_pb when n_isb(0) = '1' else p_pa;
    w98 <= n_fr(9 downto 9);
    w99 <= not n_isb;
    w100 <= w98 and w99;
    w101 <= f_zx(n_fl, 7) + f_zx(w100, 7);
    w102 <= w101(5 downto 0);
    w103 <= w102 & n_isb;
    w104 <= n_hb when n_isb(0) = '1' else n_ha;
    w105 <= p_tb when n_isb(0) = '1' else p_ta;
    w106 <= f_zx(w104, 10) + f_zx(w105, 10);
    w107 <= w106(8 downto 0);
    w108 <= f_zx(n_s_y_d3, 10) + f_sx(n_x_ty, 10);
    w109 <= w108(7 downto 0);
    w110 <= f_sx(n_s_c_d3, 9) + n_x_tc;
    w111 <= w110(7 downto 0);
    w112 <= n_px(8 downto 8);
    w113 <= n_px xor (8 downto 0 => w112(0));
    w114 <= w113(7 downto 0);
    w115 <= n_py(9 downto 9);
    w116 <= n_py xor (9 downto 0 => w115(0));
    w117 <= w116(8 downto 0);
    w118 <= n_ax(7 downto 1);
    w119 <= f_sqr(w118, 0, 3, 12);
    w120 <= f_sqr(w118, 4, 6, 6);
    w121 <= n_ay(8 downto 1);
    w122 <= f_sqr(w121, 0, 3, 13);
    w123 <= f_sqr(w121, 4, 7, 8);
    w124 <= n_xx_1 & "00000000";
    w125 <= f_zx(n_xx_0, 14) + w124;
    w126 <= w125(13 downto 8);
    w127 <= n_yy_1 & "00000000";
    w128 <= f_zx(n_yy_0, 16) + w127;
    w129 <= f_zx(w128(15 downto 8), 7);
    w130 <= p_rb when n_isb_d4(0) = '1' else p_ra;
    w131 <= f_zx(n_xx, 8) + f_zx(n_yy, 8);
    w132 <= n_i2_d4(4 downto 0);
    w133 <= w132 xor n_rn;
    with w133 select w134 <= "00" when "00000", "01" when "00001", "10" when "00010", "10" when "00011", "01" when "00100", "00" when "00101", "01" when "00110", "10" when "00111", "00" when "01000", "10" when "01001", "01" when "01010", "00" when "01011", "00" when "01100", "01" when "01101", "10" when "01110", "01" when "01111", "10" when "10000", "00" when "10001", "00" when "10010", "10" when "10011", "01" when "10100", "01" when "10101", "00" when "10110", "10" when "10111", "01" when "11000", "00" when "11001", "10" when "11010", "00" when "11011", "10" when "11100", "01" when "11101", "00" when "11110", "01" when "11111", (others => '0') when others;
    w135 <= p_kb(3 downto 0);
    w136 <= f_row(n_r2, '0', w135, '0', 11);
    w137 <= p_kb(6 downto 4);
    w138 <= f_row(n_r2, '0', w137, '0', 10);
    w139 <= n_kr_1 & "0000";
    w140 <= f_zx(n_kr_0, 14) + w139;
    w141 <= w140(13 downto 7);
    w142 <= n_wp_d5(7 downto 2);
    w143 <= n_wp_d5(8 downto 8);
    w144 <= n_cls(0 downto 0);
    w145 <= w143 xor w144;
    w146 <= w142 xor (5 downto 0 => w145(0));
    w147 <= n_cls & w146;
    w148 <= "100000";
    w149 <= f_zx(n_kr, 8) + f_zx(w148, 8);
    w150 <= n_bn(3 downto 0);
    w151 <= f_row(n_mt, '0', w150, '0', 17);
    w152 <= n_bn(7 downto 4);
    w153 <= f_row(n_mt, '0', w152, '0', 17);
    w154 <= n_wb_1 & "0000";
    w155 <= f_zx(n_wb_0, 21) + w154;
    w156 <= f_zx(w155(20 downto 7), 13);
    w157 <= n_px_d9(3 downto 0);
    w158 <= f_row(n_wb, '0', w157, '0', 17);
    w159 <= n_px_d9(7 downto 4);
    w160 <= f_row(n_wb, '0', w159, '0', 17);
    w161 <= n_px_d9(8 downto 8);
    w162 <= f_row(n_wb, '0', w161, '1', 14);
    w163 <= n_py_d9(3 downto 0);
    w164 <= f_row(n_wb, '0', w163, '0', 17);
    w165 <= n_py_d9(7 downto 4);
    w166 <= f_row(n_wb, '0', w165, '0', 17);
    w167 <= n_py_d9(9 downto 8);
    w168 <= f_row(n_wb, '0', w167, '1', 15);
    w169 <= n_i2_d10(3 downto 0);
    w170 <= f_row(p_lh, '0', w169, '0', 13);
    w171 <= n_i2_d10(6 downto 4);
    w172 <= f_row(p_lh, '0', w171, '1', 12);
    w173 <= n_qx_1 & "0000";
    w174 <= f_zx(n_qx_0, 21) + w173;
    w175 <= n_qy_1 & "0000";
    w176 <= f_zx(n_qy_0, 21) + w175;
    w177 <= p_cb when n_isb_d12(0) = '1' else p_ca;
    w178 <= n_cx_1 & "0000";
    w179 <= f_zx(n_cx_0, 16) + w178;
    w180 <= w179(15 downto 3);
    w181 <= n_qx_2_d1 & "00000000";
    w182 <= f_zx(n_qx_s57, 22) + w181;
    w183 <= w182(21 downto 8);
    w184 <= n_qy_2_d1 & "00000000";
    w185 <= f_zx(n_qy_s62, 23) + w184;
    w186 <= f_sx(w185(22 downto 8), 14);
    w187 <= n_cx(10 downto 0);
    w188 <= w187 & "0";
    w189 <= n_qx xor (13 downto 0 => s_ups(0));
    w190 <= (f_sx(w188, 14) & "1") + (w189 & s_ups);
    w191 <= w190(14 downto 1);
    w192 <= "1111111000";
    w193 <= w191 + f_zx(w192, 14);
    w194 <= n_cy & "0";
    w195 <= n_qy xor (13 downto 0 => s_ups(0));
    w196 <= (f_sx(w194, 14) & "1") + (w195 & s_ups);
    w197 <= w196(14 downto 1);
    w198 <= n_v0(12 downto 0);
    w199 <= w198 & "0";
    w200 <= w198(12 downto 1);
    w201 <= f_sx(w200, 13) when s_sdv(0) = '1' else w198;
    w202 <= f_sx(w199, 15) + f_sx(w201, 15);
    w203 <= n_v0_d1(12 downto 0);
    w204 <= w203(12 downto 3);
    w205 <= w203(12 downto 1);
    w206 <= f_sx(w204, 12) when s_sdv(0) = '1' else w205;
    w207 <= n_v1 + f_sx(w206, 15);
    w208 <= "11111110000";
    w209 <= w207 + f_zx(w208, 15);
    w210 <= n_u1_d2(12 downto 0);
    w211 <= "11";
    w212 <= n_xox(0 downto 0);
    w213 <= "1100";
    w214 <= f_zx(w211, 3) when w212(0) = '1' else f_sx(w213, 3);
    w215 <= (f_sx(w210, 14) & "1") + (f_sx(w214, 14) & w212);
    w216 <= w215(14 downto 1);
    w217 <= n_v2(13 downto 0);
    w218 <= w217(13 downto 1);
    w219 <= "11";
    w220 <= w212 xor s_lp;
    w221 <= "1100";
    w222 <= f_zx(w219, 3) when w220(0) = '1' else f_sx(w221, 3);
    w223 <= (f_sx(w218, 14) & "1") + (f_sx(w222, 14) & w220);
    w224 <= w223(14 downto 1);
    w225 <= w210(12 downto 1);
    w226 <= "11";
    w227 <= n_xoxx(1 downto 1);
    w228 <= "11000";
    w229 <= f_sx(w226, 4) when w227(0) = '1' else f_sx(w228, 4);
    w230 <= (f_sx(w225, 13) & "1") + (f_sx(w229, 13) & w227);
    w231 <= w230(13 downto 1);
    w232 <= w218(12 downto 2);
    w233 <= "101";
    w234 <= w227 xor s_lp;
    w235 <= "10110";
    w236 <= f_sx(w233, 5) when w234(0) = '1' else w235;
    w237 <= (f_sx(w232, 12) & "1") + (f_sx(w236, 12) & w234);
    w238 <= w237(12 downto 1);
    w239 <= n_c_v(11 downto 0);
    w240 <= w239(10 downto 5);
    w241 <= not w240;
    w242 <= w239(11 downto 11);
    w243 <= w239(4 downto 4);
    w244 <= f_zx(w240, 7) + f_zx(w243, 7);
    w245 <= w244(5 downto 0);
    w246 <= w241 when w242(0) = '1' else w245;
    w247 <= not w245;
    w248 <= w247 when w242(0) = '1' else w240;
    w249 <= "0";
    w250 <= w239(10 downto 4);
    w251 <= "1111111";
    w252 <= "1" when w250 = w251 else "0";
    w253 <= w239(3 downto 0);
    w254 <= f_zx(w249, 4) when w252(0) = '1' else w253;
    w255 <= w243 xor w242;
    w256 <= w254 xor (3 downto 0 => w255(0));
    w257 <= "1";
    w258 <= w256 & w257;
    w259 <= n_c_u(11 downto 0);
    w260 <= w259(10 downto 5);
    w261 <= not w260;
    w262 <= w259(11 downto 11);
    w263 <= w259(4 downto 4);
    w264 <= f_zx(w260, 7) + f_zx(w263, 7);
    w265 <= w264(5 downto 0);
    w266 <= w261 when w262(0) = '1' else w265;
    w267 <= not w265;
    w268 <= w267 when w262(0) = '1' else w260;
    w269 <= "0";
    w270 <= w259(10 downto 4);
    w271 <= "1111111";
    w272 <= "1" when w270 = w271 else "0";
    w273 <= w259(3 downto 0);
    w274 <= f_zx(w269, 4) when w272(0) = '1' else w273;
    w275 <= w263 xor w262;
    w276 <= w274 xor (3 downto 0 => w275(0));
    w277 <= "1";
    w278 <= w276 & w277;
    w279 <= n_c_cv(9 downto 0);
    w280 <= w279(8 downto 5);
    w281 <= not w280;
    w282 <= w279(9 downto 9);
    w283 <= w279(4 downto 4);
    w284 <= f_zx(w280, 5) + f_zx(w283, 5);
    w285 <= w284(3 downto 0);
    w286 <= w281 when w282(0) = '1' else w285;
    w287 <= not w285;
    w288 <= w287 when w282(0) = '1' else w280;
    w289 <= "0";
    w290 <= w279(8 downto 4);
    w291 <= "11111";
    w292 <= "1" when w290 = w291 else "0";
    w293 <= w279(3 downto 0);
    w294 <= f_zx(w289, 4) when w292(0) = '1' else w293;
    w295 <= w283 xor w282;
    w296 <= w294 xor (3 downto 0 => w295(0));
    w297 <= "1";
    w298 <= w296 & w297;
    w299 <= n_c_cu(10 downto 0);
    w300 <= w299(9 downto 5);
    w301 <= not w300;
    w302 <= w299(10 downto 10);
    w303 <= w299(4 downto 4);
    w304 <= f_zx(w300, 6) + f_zx(w303, 6);
    w305 <= w304(4 downto 0);
    w306 <= w301 when w302(0) = '1' else w305;
    w307 <= not w305;
    w308 <= w307 when w302(0) = '1' else w300;
    w309 <= "0";
    w310 <= w299(9 downto 4);
    w311 <= "111111";
    w312 <= "1" when w310 = w311 else "0";
    w313 <= w299(3 downto 0);
    w314 <= f_zx(w309, 4) when w312(0) = '1' else w313;
    w315 <= w303 xor w302;
    w316 <= w314 xor (3 downto 0 => w315(0));
    w317 <= "1";
    w318 <= w316 & w317;
    a_sr0 <= n_c_ve;
    a_sc0 <= n_c_ue;
    a_sc1 <= n_c_uo;
    a_sr1 <= n_c_vo;
    a_cr0 <= n_c_qe;
    a_cc0 <= n_c_pe;
    w319 <= n_xoxxx(0 downto 0);
    a_cc1 <= n_c_po;
    a_cr1 <= n_c_qo;
    w320 <= n_lxg(18 downto 9);
    w321 <= w320(8 downto 0);
    w322 <= w320(9 downto 9);
    w323 <= w321 xor (8 downto 0 => w322(0));
    w324 <= "1" when signed(f_zx(w323, 12)) < signed(p_th) else "0";
    w325 <= not w324;
    w326 <= f_zx(n_st01, 5) - f_zx(n_st00, 5);
    w327 <= f_zx(n_st11, 5) - f_zx(n_st10, 5);
    w328 <= f_sx(n_sc01, 5) - f_sx(n_sc00, 5);
    w329 <= f_sx(n_sc11, 5) - f_sx(n_sc10, 5);
    w330 <= n_frx(9 downto 9);
    w331 <= w330 xor n_isbx;
    w332 <= n_frx(8 downto 1);
    w333 <= w331 & w332;
    w334 <= p_pb when n_isbx(0) = '1' else p_pa;
    w335 <= f_row(n_l_yd0, '1', n_c_uf_d3, '0', 10);
    w336 <= w335(9 downto 1);
    w337 <= f_row(n_l_yd1, '1', n_c_uf_d3, '0', 10);
    w338 <= w337(9 downto 1);
    w339 <= f_row(n_l_cd0, '1', n_c_pf_d3, '0', 10);
    w340 <= w339(9 downto 1);
    w341 <= f_row(n_l_cd1, '1', n_c_pf_d3, '0', 10);
    w342 <= w341(9 downto 1);
    w343 <= n_pxx(8 downto 8);
    w344 <= n_pxx xor (8 downto 0 => w343(0));
    w345 <= w344(7 downto 0);
    w346 <= n_pyx(9 downto 9);
    w347 <= n_pyx xor (9 downto 0 => w346(0));
    w348 <= w347(8 downto 0);
    w349 <= n_st00_d2 & "0000";
    w350 <= f_zx(w349, 10) + f_sx(n_l_ym0, 10);
    w351 <= w350(7 downto 0);
    w352 <= n_st10_d2 & "0000";
    w353 <= f_zx(w352, 10) + f_sx(n_l_ym1, 10);
    w354 <= w353(7 downto 0);
    w355 <= n_sc00_d2 & "0000";
    w356 <= f_sx(w355, 10) + f_sx(n_l_cm0, 10);
    w357 <= w356(7 downto 0);
    w358 <= n_sc10_d2 & "0000";
    w359 <= f_sx(w358, 10) + f_sx(n_l_cm1, 10);
    w360 <= w359(7 downto 0);
    w361 <= n_gy & "000";
    w362 <= f_zx(w361, 13) - f_zx(n_gy, 13);
    w363 <= w362 & "0000";
    w364 <= w363 - f_zx(n_gy, 17);
    w365 <= n_gx & "000000";
    w366 <= w364 + f_zx(w365, 17);
    w367 <= w366(16 downto 7);
    w368 <= f_zx(n_gy, 10) when p_square(0) = '1' else w367;
    w369 <= n_gy(8 downto 1);
    w370 <= f_sqr(w369, 0, 3, 13);
    w371 <= f_sqr(w369, 4, 7, 8);
    w372 <= n_gx(7 downto 1);
    w373 <= f_sqr(w372, 0, 3, 12);
    w374 <= f_sqr(w372, 4, 6, 6);
    w375 <= f_zx(n_l_yh1, 9) - f_zx(n_l_yh0, 9);
    w376 <= f_sx(n_l_ch1, 9) - f_sx(n_l_ch0, 9);
    w377 <= "1" when signed(n_hy) < signed(f_zx(n_gx_d1, 10)) else "0";
    w378 <= f_zx(n_gx_d1, 10) when w377(0) = '1' else n_hy;
    w379 <= w378 - f_zx(p_r0, 10);
    w380 <= n_gyy_1 & "00000000";
    w381 <= f_zx(n_gyy_0, 16) + w380;
    w382 <= f_zx(w381(15 downto 6), 9);
    w383 <= n_gxx_1 & "00000000";
    w384 <= f_zx(n_gxx_0, 14) + w383;
    w385 <= w384(13 downto 6);
    w386 <= n_c_vf_d6(2 downto 0);
    w387 <= f_row(n_l_ye, '1', w386, '0', 12);
    w388 <= n_c_vf_d6(4 downto 3);
    w389 <= f_row(n_l_ye, '1', w388, '0', 11);
    w390 <= n_c_qf_d6(2 downto 0);
    w391 <= f_row(n_l_ce, '1', w390, '0', 12);
    w392 <= n_c_qf_d6(4 downto 3);
    w393 <= f_row(n_l_ce, '1', w392, '0', 11);
    w394 <= n_xi(13 downto 5);
    w395 <= n_pxx_d3(8 downto 1);
    w396 <= f_zx(w394, 11) + f_sx(w395, 11);
    w397 <= n_pyx_d3 & "00";
    w398 <= w397 - f_sx(n_pyx_d3, 12);
    w399 <= w398(11 downto 2);
    w400 <= f_sx(w399, 11) + f_zx(p_tl, 11);
    w401 <= "1" when signed(n_rt) < signed(f_zx(p_rk, 10)) else "0";
    w402 <= not w401;
    w403 <= n_rt(9 downto 9);
    w404 <= not w403;
    w405 <= f_zx(n_gxx, 10) + f_zx(n_gyy, 10);
    w406 <= "1111010";
    w407 <= n_pxx_d3 & "000";
    w408 <= ("0" & w407(10 downto 0)) + ("0" & f_sx(n_pxx_d3, 11));
    w409 <= (0 downto 0 => w407(11)) & w408;
    w410 <= w409(12 downto 6);
    w411 <= f_zx(w406, 8) - f_sx(w410, 8);
    w412 <= n_l_yg_1 & "000";
    w413 <= f_sx(n_l_yg_0, 14) + w412;
    w414 <= w413(13 downto 5);
    w415 <= n_l_cg_1 & "000";
    w416 <= f_sx(n_l_cg_0, 14) + w415;
    w417 <= w416(13 downto 5);
    w418 <= f_sx(n_irx, 12) + f_sx(n_iry, 12);
    w419 <= w418(8 downto 0);
    w420 <= "10011010";
    w421 <= "10011010";
    w422 <= n_pyx_d4 & "00";
    w423 <= ("0" & w422(10 downto 0)) + ("0" & f_sx(n_pyx_d4, 11));
    w424 <= w423 & "0";
    w425 <= w424 + f_sx(n_pyx_d4, 13);
    w426 <= w425(12 downto 6);
    w427 <= n_la - f_sx(w426, 8);
    w428 <= "1" when w421 < w427 else "0";
    w429 <= w420 when w428(0) = '1' else w427;
    w430 <= n_gr(9 downto 4);
    w431 <= w430(4 downto 0);
    with w431 select w432 <= "111111" when "00000", "111110" when "00001", "111101" when "00010", "111100" when "00011", "111011" when "00100", "111001" when "00101", "111000" when "00110", "110111" when "00111", "110101" when "01000", "110100" when "01001", "110011" when "01010", "110001" when "01011", "110000" when "01100", "101110" when "01101", "101100" when "01110", "101011" when "01111", "101001" when "10000", "100111" when "10001", "100101" when "10010", "100011" when "10011", "100001" when "10100", "011111" when "10101", "011100" when "10110", "011001" when "10111", "010110" when "11000", "010011" when "11001", "001110" when "11010", "000111" when "11011", "000000" when "11100", "000000" when "11101", "000000" when "11110", "000000" when "11111", (others => '0') when others;
    w433 <= n_gr + f_zx(n_gyy_d1, 10);
    w434 <= n_pxx_d4 & "0";
    w435 <= ("0" & w434(8 downto 0)) + ("0" & n_pxx_d4(8 downto 0));
    w436 <= (0 downto 0 => w434(9)) & w435;
    w437 <= w436(10 downto 2);
    w438 <= f_zx(w433, 12) + f_sx(w437, 12);
    w439 <= f_zx(n_l_yh0_d3, 10) + f_sx(n_l_yg, 10);
    w440 <= w439(7 downto 0);
    w441 <= f_sx(n_l_ch0_d3, 10) + f_sx(n_l_cg, 10);
    w442 <= w441(7 downto 0);
    w443 <= n_lb(7 downto 1);
    w444 <= n_sr(3 downto 0);
    w445 <= f_row(w443, '0', w444, '0', 11);
    w446 <= n_sr(5 downto 4);
    w447 <= f_row(w443, '0', w446, '0', 8);
    w448 <= "101110101";
    w449 <= f_sx(w448, 12) - n_sp0;
    w450 <= n_pyx_d5 & "0000";
    w451 <= w450 - f_sx(n_pyx_d5, 14);
    w452 <= w451(13 downto 3);
    w453 <= w449 - f_sx(w452, 12);
    w454 <= n_irp(8 downto 2);
    w455 <= n_xoxxxx(0 downto 0);
    w456 <= w454 & w455;
    w457 <= "0";
    w458 <= f_zx(n_l_y, 9) + f_zx(p_y0, 9);
    w459 <= w458(8 downto 8);
    w460 <= "0" when w459 = 0 else "1";
    w461 <= (others => '0') when w457(0) = '1' else (others => '1') when w460(0) = '1' else f_zx(w458, 8);
    w462 <= n_ls_1 & "0000";
    w463 <= f_zx(n_ls_0, 13) + f_zx(w462, 13);
    w464 <= w463(12 downto 6);
    w465 <= n_sp1(11 downto 11);
    w466 <= n_sp1(10 downto 3);
    w467 <= "0" when w466 = 0 else "1";
    w468 <= (others => '0') when w465(0) = '1' else (others => '1') when w467(0) = '1' else f_sx(n_sp1, 3);
    w469 <= n_ir(7 downto 0);
    w470 <= w469(7 downto 1);
    w471 <= w470(3 downto 0);
    w472 <= f_row(n_yl, '0', w471, '0', 12);
    w473 <= w470(6 downto 4);
    w474 <= f_row(n_yl, '0', w473, '1', 11);
    w475 <= n_ir(15 downto 8);
    w476 <= w475(7 downto 1);
    w477 <= w476(3 downto 0);
    w478 <= f_row(n_yl, '0', w477, '0', 12);
    w479 <= w476(6 downto 4);
    w480 <= f_row(n_yl, '0', w479, '0', 11);
    w481 <= "1000000";
    w482 <= n_ls - w481;
    w483 <= n_yt_1 & "0000";
    w484 <= f_zx(n_yt_0, 15) + w483;
    w485 <= w484(14 downto 5);
    w486 <= n_yg_1 & "0000";
    w487 <= f_zx(n_yg_0, 15) + w486;
    w488 <= w487(14 downto 6);
    w489 <= p_gs(3 downto 0);
    w490 <= f_row(n_li, '1', w489, '0', 11);
    w491 <= p_gs(5 downto 4);
    w492 <= f_row(n_li, '1', w491, '0', 9);
    w493 <= f_sx(n_l_c_d3, 11) + f_sx(n_yt, 11);
    w494 <= "0" when w493(10 downto 7) = 0 or w493(10 downto 7) = 15 else "1";
    w495 <= f_sx(w493, 8) when w494 = "0" else w493(10) & (6 downto 0 => not w493(10));
    w496 <= "0";
    w497 <= n_yg(8 downto 8);
    w498 <= "0" when w497 = 0 else "1";
    w499 <= (others => '0') when w496(0) = '1' else (others => '1') when w498(0) = '1' else f_zx(n_yg, 8);
    w500 <= n_lg_1 & "0000";
    w501 <= f_sx(n_lg_0, 13) + w500;
    w502 <= f_sx(w501(12 downto 5), 7);
    w503 <= "0";
    w504 <= "0";
    w505 <= "0";
    w506 <= s_silver & s_silver & s_silver & w503 & s_silver & s_silver & w504 & w505;
    w507 <= n_yi(7 downto 1);
    w508 <= s_silver & w507;
    w509 <= w508 when n_r2e_d6(0) = '1' else n_yi;
    w510 <= w506 when n_r1_d6(0) = '1' else w509;
    w511 <= "0";
    w512 <= n_kt(7 downto 1);
    w513 <= f_sx(w512, 8) when n_r2e_d6(0) = '1' else n_kt;
    w514 <= f_zx(w511, 8) when n_r1_d6(0) = '1' else w513;
    w515 <= "1000000";
    w516 <= n_lg + w515;
    w517 <= n_lt(3 downto 0);
    w518 <= f_row(n_yr, '0', w517, '0', 12);
    w519 <= n_lt(6 downto 4);
    w520 <= f_row(n_yr, '0', w519, '0', 11);
    w521 <= n_lt(6 downto 1);
    w522 <= w521(3 downto 0);
    w523 <= f_row(n_kr2, '1', w522, '0', 12);
    w524 <= w521(5 downto 4);
    w525 <= f_row(n_kr2, '1', w524, '0', 10);
    w526 <= f_row(p_sk, '0', n_sp2_d5, '0', 8);
    w527 <= n_sh_y_1 & "0000";
    w528 <= f_zx(n_sh_y_0, 15) + w527;
    w529 <= w528(14 downto 6);
    w530 <= n_sh_c_1 & "0000";
    w531 <= f_sx(n_sh_c_0, 14) + w530;
    w532 <= w531(13 downto 5);
    w533 <= "0";
    w534 <= f_zx(n_sh_y, 10) + f_zx(n_sp_0, 10);
    w535 <= w534(9 downto 8);
    w536 <= "0" when w535 = 0 else "1";
    w537 <= (others => '0') when w533(0) = '1' else (others => '1') when w536(0) = '1' else f_zx(w534, 8);
    w538 <= "0" when n_sh_c(8 downto 7) = 0 or n_sh_c(8 downto 7) = 3 else "1";
    w539 <= f_sx(n_sh_c, 8) when w538 = "0" else n_sh_c(8) & (6 downto 0 => not n_sh_c(8));
    w540 <= f_zx(n_sh_ys_d1, 9) + f_zx(n_sh_ys_d3, 9);
    w541 <= f_sx(n_sh_cs, 9) + f_sx(n_sh_cs_d4, 9);
    w542 <= n_sh_ys_d3 & "0";
    w543 <= f_zx(n_z_a, 10) + f_zx(w542, 10);
    w544 <= n_sh_cs_d3 & "0";
    w545 <= f_sx(n_z_ca, 10) + f_sx(w544, 10);
    w546 <= w545(9 downto 3);
    w547 <= f_sx(w546, 8);
    w548 <= n_z_s & "0";
    w549 <= f_zx(w548, 12) + f_zx(n_z_s, 12);
    w550 <= n_z_s(9 downto 1);
    w551 <= n_z_3 & "0";
    w552 <= w551 + f_zx(n_z_0, 13);
    w553 <= "1000000000";
    w554 <= w552 + f_zx(w553, 13);
    w555 <= w554(12 downto 3);
    w556 <= (0 => p_av(47));
    w557 <= "1000000";
    w558 <= w555 when w556(0) = '1' else f_zx(w557, 10);
    w559 <= n_xoxxxxx(0 downto 0);
    w560 <= f_sx(n_z_c_d2, 7) when w559(0) = '1' else f_sx(n_z_c_d1, 7);
    w561 <= f_sx(w560, 8);
    w562 <= w561(7 downto 7);
    w563 <= not w562;
    w564 <= w561(6 downto 0);
    w565 <= "0";
    w566 <= "0";
    w567 <= w563 & w564 & w565 & w566;
    w568 <= (0 => p_av(47));
    w569 <= "1000000000";
    w570 <= w567 when w568(0) = '1' else w569;
    w571 <= f_sx(n_z_c_d1, 7) when w559(0) = '1' else f_sx(n_z_c, 7);
    w572 <= f_sx(w571, 8);
    w573 <= w572(7 downto 7);
    w574 <= not w573;
    w575 <= w572(6 downto 0);
    w576 <= "0";
    w577 <= "0";
    w578 <= w574 & w575 & w576 & w577;
    w579 <= (0 => p_av(47));
    w580 <= "1000000000";
    w581 <= w578 when w579(0) = '1' else w580;

    p_pipe : process(clk)
    begin
        if rising_edge(clk) then
            if o_sh = '1' then p_sh <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_sy = '1' then p_sy <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_cam = '1' then p_cam <= f_put(c_a, 5, 0); end if;
            if o_square = '1' then p_square <= f_put(c_a, 1, 0); end if;
            if o_th = '1' then p_th <= f_put(c_a, 12, 0); end if;
            if o_pa = '1' then p_pa <= f_put(c_a(17 downto 1), 10, 0); end if;
            if o_pb = '1' then p_pb <= f_put(c_a(17 downto 1), 10, 0); end if;
            if o_cb = '1' then p_cb <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_ca = '1' then p_ca <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_rb = '1' then p_rb <= f_put(c_a, 5, 0); end if;
            if o_ra = '1' then p_ra <= f_put(c_a, 5, 0); end if;
            if o_lh = '1' then p_lh <= f_put(c_a, 10, 0); end if;
            if o_wd = '1' then p_wd <= f_put(c_a, 14, 0); end if;
            if o_tb = '1' then p_tb <= f_put(c_a, 9, 0); end if;
            if o_ta = '1' then p_ta <= f_put(c_a, 9, 0); end if;
            if o_kb = '1' then p_kb <= f_put(c_a, 7, 0); end if;
            if o_tl = '1' then p_tl <= f_put(c_a, 9, 0); end if;
            if o_y0 = '1' then p_y0 <= f_put(c_a, 5, 0); end if;
            if o_r0 = '1' then p_r0 <= f_put(c_a, 9, 0); end if;
            if o_rk = '1' then p_rk <= f_put(c_a, 5, 0); end if;
            if o_gs = '1' then p_gs <= f_put(c_a, 6, 0); end if;
            if o_sk = '1' then p_sk <= f_put(c_a, 5, 0); end if;
            i3_y_d1 <= i3_y;
            i3_y_d2 <= i3_y_d1;
            i3_y_d3 <= i3_y_d2;
            i3_y_d4 <= i3_y_d3;
            i3_y_d5 <= i3_y_d4;
            i3_y_d6 <= i3_y_d5;
            i3_c_d1 <= i3_c;
            i3_c_d2 <= i3_c_d1;
            i3_c_d3 <= i3_c_d2;
            i3_c_d4 <= i3_c_d3;
            i3_c_d5 <= i3_c_d4;
            i3_c_d6 <= i3_c_d5;
            if p_ax(3) = '1' then
                if s_sd = '1' then n_sx <= n_sx + 4; elsif s_md = '1' then n_sx <= n_sx + 3; else n_sx <= n_sx + 2; end if;
            elsif s_sd = '1' then n_sx <= to_unsigned(8192 - 1448, 13); elsif s_md = '1' then n_sx <= to_unsigned(8192 - 1926, 13); else n_sx <= to_unsigned(8192 - 1924, 13);
            end if;
            if o_sq = '1' then r_sq <= c_a(11 downto 0); end if;
            if p_ax(3) = '1' then
                n_sq <= n_sq + f_sx(n_sq_d, 19);
                if s_sd = '1' then n_sq_d <= n_sq_d + 32; elsif s_md = '1' then n_sq_d <= n_sq_d + 18; else n_sq_d <= n_sq_d + 8; end if;
            else
                n_sq <= r_sq & "0000000";
                if s_sd = '1' then n_sq_d <= to_unsigned(32768 - 11568, 15); elsif s_md = '1' then n_sq_d <= to_unsigned(32768 - 11547, 15); else n_sq_d <= to_unsigned(32768 - 7692, 15); end if;
            end if;
            if p_ax(3) = '1' then
                n_xo <= n_xo + 1;
            else
                n_xo <= to_unsigned(2, 2);
            end if;
            n_s_z <= w12;
            n_s_zl <= w21;
            n_s_bar <= w22;
            n_s_g <= w32;
            n_s_r <= w35;
            n_s_y <= w44;
            n_s_y_d1 <= n_s_y;
            n_s_y_d2 <= n_s_y_d1;
            n_s_y_d3 <= n_s_y_d2;
            n_s_c <= w52;
            n_s_c_d1 <= n_s_c;
            n_s_c_d2 <= n_s_c_d1;
            n_s_c_d3 <= n_s_c_d2;
            n_x_dy <= w53;
            n_x_dy_d1 <= n_x_dy;
            n_x_dc <= w54;
            n_x_dc_d1 <= n_x_dc;
            if o_lx_0 = '1' then r_lx0 <= f_put(c_a, 25, 10); end if;
            if o_lx_s = '1' then r_lx <= f_put(c_a, 25, 0); end if;
            if p_ax(6) = '1' then n_lx <= n_lx + r_lx; else n_lx <= r_lx0; end if;
            n_lx_d1 <= n_lx;
            if p_ax(6) = '1' then
                n_wq <= n_wq + f_sx(n_wq_d, 20);
                if s_sd = '1' then n_wq_d <= n_wq_d + 8; elsif s_md = '1' then n_wq_d <= n_wq_d + 4; else n_wq_d <= n_wq_d + 2; end if;
            else
                n_wq <= (others => '0');
                n_wq_d <= p_wd;
            end if;
            n_x_my <= w56;
            n_x_mc <= w58;
            n_isb <= w64;
            n_isb_d1 <= n_isb;
            n_isb_d2 <= n_isb_d1;
            n_isb_d3 <= n_isb_d2;
            n_isb_d4 <= n_isb_d3;
            n_isb_d5 <= n_isb_d4;
            n_isb_d6 <= n_isb_d5;
            n_isb_d7 <= n_isb_d6;
            n_isb_d8 <= n_isb_d7;
            n_isb_d9 <= n_isb_d8;
            n_isb_d10 <= n_isb_d9;
            n_isb_d11 <= n_isb_d10;
            n_isb_d12 <= n_isb_d11;
            n_fr <= w59;
            n_fl <= w65;
            n_ha <= w75;
            n_hb <= w84;
            n_x_ty <= w88;
            n_x_tc <= w92;
            n_px <= w96;
            n_px_d1 <= n_px;
            n_px_d2 <= n_px_d1;
            n_px_d3 <= n_px_d2;
            n_px_d4 <= n_px_d3;
            n_px_d5 <= n_px_d4;
            n_px_d6 <= n_px_d5;
            n_px_d7 <= n_px_d6;
            n_px_d8 <= n_px_d7;
            n_px_d9 <= n_px_d8;
            n_py <= w97;
            n_py_d1 <= n_py;
            n_py_d2 <= n_py_d1;
            n_py_d3 <= n_py_d2;
            n_py_d4 <= n_py_d3;
            n_py_d5 <= n_py_d4;
            n_py_d6 <= n_py_d5;
            n_py_d7 <= n_py_d6;
            n_py_d8 <= n_py_d7;
            n_py_d9 <= n_py_d8;
            n_i2 <= w103;
            n_i2_d1 <= n_i2;
            n_i2_d2 <= n_i2_d1;
            n_i2_d3 <= n_i2_d2;
            n_i2_d4 <= n_i2_d3;
            n_i2_d5 <= n_i2_d4;
            n_i2_d6 <= n_i2_d5;
            n_i2_d7 <= n_i2_d6;
            n_i2_d8 <= n_i2_d7;
            n_i2_d9 <= n_i2_d8;
            n_i2_d10 <= n_i2_d9;
            n_wp <= w107;
            n_wp_d1 <= n_wp;
            n_wp_d2 <= n_wp_d1;
            n_wp_d3 <= n_wp_d2;
            n_wp_d4 <= n_wp_d3;
            n_wp_d5 <= n_wp_d4;
            n_x_wy <= w109;
            n_x_wc <= w111;
            n_ax <= w114;
            n_ay <= w117;
            n_xx_0 <= w119;
            n_xx_1 <= w120;
            n_yy_0 <= w122;
            n_yy_1 <= w123;
            n_xx <= w126;
            n_yy <= w129;
            n_rn <= w130;
            n_r2 <= w131;
            n_cls <= w134;
            n_kr_0 <= w136;
            n_kr_1 <= w138;
            n_kr <= w141;
            if o_mt_a = '1' then a_mt <= f_put(c_a, 8, 0); end if;
            if o_mt_d = '1' then r_mt(to_integer(a_mt)) <= std_logic_vector(c_a(12 downto 0)); end if;
            q_mt <= unsigned(r_mt(to_integer(w147)));
            n_mt <= q_mt;
            n_bn <= w149;
            n_wb_0 <= w151;
            n_wb_1 <= w153;
            n_wb <= w156;
            n_qx_0 <= w158;
            n_qx_1 <= w160;
            n_qx_2 <= w162;
            n_qx_2_d1 <= n_qx_2;
            n_qy_0 <= w164;
            n_qy_1 <= w166;
            n_qy_2 <= w168;
            n_qy_2_d1 <= n_qy_2;
            n_cx_0 <= w170;
            n_cx_1 <= w172;
            n_qx_s57 <= w174;
            n_qy_s62 <= w176;
            n_cy <= w177;
            n_cx <= w180;
            n_qx <= w183;
            n_qy <= w186;
            n_u1 <= w193;
            n_u1_d1 <= n_u1;
            n_u1_d2 <= n_u1_d1;
            n_v0 <= w197;
            n_v0_d1 <= n_v0;
            n_v1 <= w202;
            n_v2 <= w209;
            if p_ax(23) = '1' then
                n_xox <= n_xox + 1;
            else
                n_xox <= to_unsigned(2, 2);
            end if;
            if p_ax(23) = '1' then
                n_xoxx <= n_xoxx + 1;
            else
                n_xoxx <= to_unsigned(2, 2);
            end if;
            n_c_u <= w216;
            n_c_v <= w224;
            n_c_cu <= w231;
            n_c_cv <= w238;
            n_c_ve <= w246;
            n_c_vo <= w248;
            n_c_vf <= w258;
            n_c_vf_d1 <= n_c_vf;
            n_c_vf_d2 <= n_c_vf_d1;
            n_c_vf_d3 <= n_c_vf_d2;
            n_c_vf_d4 <= n_c_vf_d3;
            n_c_vf_d5 <= n_c_vf_d4;
            n_c_vf_d6 <= n_c_vf_d5;
            n_c_ue <= w266;
            n_c_uo <= w268;
            n_c_uf <= w278;
            n_c_uf_d1 <= n_c_uf;
            n_c_uf_d2 <= n_c_uf_d1;
            n_c_uf_d3 <= n_c_uf_d2;
            n_c_qe <= w286;
            n_c_qo <= w288;
            n_c_qf <= w298;
            n_c_qf_d1 <= n_c_qf;
            n_c_qf_d2 <= n_c_qf_d1;
            n_c_qf_d3 <= n_c_qf_d2;
            n_c_qf_d4 <= n_c_qf_d3;
            n_c_qf_d5 <= n_c_qf_d4;
            n_c_qf_d6 <= n_c_qf_d5;
            n_c_pe <= w306;
            n_c_po <= w308;
            n_c_pf <= w318;
            n_c_pf_d1 <= n_c_pf;
            n_c_pf_d2 <= n_c_pf_d1;
            n_c_pf_d3 <= n_c_pf_d2;
            if p_ax(26) = '1' then
                n_xoxxx <= n_xoxxx + 1;
            else
                n_xoxxx <= to_unsigned(2, 2);
            end if;
            if p_ax(26) = '1' then n_lxg <= n_lxg + r_lx; else n_lxg <= r_lx0; end if;
            if h_s(0) = '0' then n_st00 <= unsigned(q_s00); end if;
            n_st00_d1 <= n_st00;
            n_st00_d2 <= n_st00_d1;
            if h_s(1) = '0' then n_st01 <= unsigned(q_s01); end if;
            if h_s(2) = '0' then n_st10 <= unsigned(q_s10); end if;
            n_st10_d1 <= n_st10;
            n_st10_d2 <= n_st10_d1;
            if h_s(3) = '0' then n_st11 <= unsigned(q_s11); end if;
            if h_c(0) = '0' and w319(0) = '1' then n_sc00 <= unsigned(q_c00(3 downto 0)); elsif h_c(0) = '0' and w319(0) = '0' then n_sc00 <= unsigned(q_c00(7 downto 4)); end if;
            n_sc00_d1 <= n_sc00;
            n_sc00_d2 <= n_sc00_d1;
            if h_c(1) = '0' and w319(0) = '1' then n_sc01 <= unsigned(q_c01(3 downto 0)); elsif h_c(1) = '0' and w319(0) = '0' then n_sc01 <= unsigned(q_c01(7 downto 4)); end if;
            if h_c(2) = '0' and w319(0) = '1' then n_sc10 <= unsigned(q_c10(3 downto 0)); elsif h_c(2) = '0' and w319(0) = '0' then n_sc10 <= unsigned(q_c10(7 downto 4)); end if;
            n_sc10_d1 <= n_sc10;
            n_sc10_d2 <= n_sc10_d1;
            if h_c(3) = '0' and w319(0) = '1' then n_sc11 <= unsigned(q_c11(3 downto 0)); elsif h_c(3) = '0' and w319(0) = '0' then n_sc11 <= unsigned(q_c11(7 downto 4)); end if;
            n_isbx <= w325;
            n_frx <= w320;
            n_l_yd0 <= w326;
            n_l_yd1 <= w327;
            n_l_cd0 <= w328;
            n_l_cd1 <= w329;
            n_pxx <= w333;
            n_pxx_d1 <= n_pxx;
            n_pxx_d2 <= n_pxx_d1;
            n_pxx_d3 <= n_pxx_d2;
            n_pxx_d4 <= n_pxx_d3;
            n_pyx <= w334;
            n_pyx_d1 <= n_pyx;
            n_pyx_d2 <= n_pyx_d1;
            n_pyx_d3 <= n_pyx_d2;
            n_pyx_d4 <= n_pyx_d3;
            n_pyx_d5 <= n_pyx_d4;
            n_l_ym0 <= w336;
            n_l_ym1 <= w338;
            n_l_cm0 <= w340;
            n_l_cm1 <= w342;
            n_gx <= w345;
            n_gx_d1 <= n_gx;
            n_gy <= w348;
            n_l_yh0 <= w351;
            n_l_yh0_d1 <= n_l_yh0;
            n_l_yh0_d2 <= n_l_yh0_d1;
            n_l_yh0_d3 <= n_l_yh0_d2;
            n_l_yh1 <= w354;
            n_l_ch0 <= w357;
            n_l_ch0_d1 <= n_l_ch0;
            n_l_ch0_d2 <= n_l_ch0_d1;
            n_l_ch0_d3 <= n_l_ch0_d2;
            n_l_ch1 <= w360;
            n_hy <= w368;
            n_gyy_0 <= w370;
            n_gyy_1 <= w371;
            n_gxx_0 <= w373;
            n_gxx_1 <= w374;
            n_l_ye <= w375;
            n_l_ce <= w376;
            if p_ax(31) = '0' then n_xi <= (others => '0'); elsif s_sd = '1' then n_xi <= n_xi + 20; elsif s_md = '1' then n_xi <= n_xi + 15; else n_xi <= n_xi + 10; end if;
            n_rt <= w379;
            n_gyy <= w382;
            n_gyy_d1 <= n_gyy;
            n_gxx <= w385;
            n_l_yg_0 <= w387;
            n_l_yg_1 <= w389;
            n_l_cg_0 <= w391;
            n_l_cg_1 <= w393;
            n_irx <= w396;
            n_iry <= w400;
            n_r1 <= w402;
            n_r1_d1 <= n_r1;
            n_r1_d2 <= n_r1_d1;
            n_r1_d3 <= n_r1_d2;
            n_r1_d4 <= n_r1_d3;
            n_r1_d5 <= n_r1_d4;
            n_r1_d6 <= n_r1_d5;
            n_r2e <= w404;
            n_r2e_d1 <= n_r2e;
            n_r2e_d2 <= n_r2e_d1;
            n_r2e_d3 <= n_r2e_d2;
            n_r2e_d4 <= n_r2e_d3;
            n_r2e_d5 <= n_r2e_d4;
            n_r2e_d6 <= n_r2e_d5;
            n_gr <= w405;
            n_la <= w411;
            n_l_yg <= w414;
            n_l_cg <= w417;
            n_irp <= w419;
            if p_ax(33) = '1' then
                n_xoxxxx <= n_xoxxxx + 1;
            else
                n_xoxxxx <= to_unsigned(2, 2);
            end if;
            n_lb <= w429;
            n_sr <= w432;
            n_sp0 <= w438;
            n_l_y <= w440;
            n_l_c <= w442;
            n_l_c_d1 <= n_l_c;
            n_l_c_d2 <= n_l_c_d1;
            n_l_c_d3 <= n_l_c_d2;
            n_ls_0 <= w445;
            n_ls_1 <= w447;
            n_sp1 <= w453;
            if o_ir_d = '1' then r_ir(to_integer(a_mt)) <= std_logic_vector(c_a(15 downto 0)); end if;
            q_ir <= unsigned(r_ir(to_integer(w456)));
            n_ir <= q_ir;
            n_yl <= w461;
            n_ls <= w464;
            n_sp2 <= w468;
            n_sp2_d1 <= n_sp2;
            n_sp2_d2 <= n_sp2_d1;
            n_sp2_d3 <= n_sp2_d2;
            n_sp2_d4 <= n_sp2_d3;
            n_sp2_d5 <= n_sp2_d4;
            n_yt_0 <= w472;
            n_yt_1 <= w474;
            n_yg_0 <= w478;
            n_yg_1 <= w480;
            n_li <= w482;
            n_yt <= w485;
            n_yg <= w488;
            n_lg_0 <= w490;
            n_lg_1 <= w492;
            n_kt <= w495;
            n_yi <= w499;
            n_lg <= w502;
            n_yr <= w510;
            n_kr2 <= w514;
            n_lt <= w516;
            n_sh_y_0 <= w518;
            n_sh_y_1 <= w520;
            n_sh_c_0 <= w523;
            n_sh_c_1 <= w525;
            n_sp_0 <= w526;
            n_sh_y <= w529;
            n_sh_c <= w532;
            n_sh_ys <= w537;
            n_sh_ys_d1 <= n_sh_ys;
            n_sh_ys_d2 <= n_sh_ys_d1;
            n_sh_ys_d3 <= n_sh_ys_d2;
            n_sh_cs <= w539;
            n_sh_cs_d1 <= n_sh_cs;
            n_sh_cs_d2 <= n_sh_cs_d1;
            n_sh_cs_d3 <= n_sh_cs_d2;
            n_sh_cs_d4 <= n_sh_cs_d3;
            n_z_a <= w540;
            n_z_ca <= w541;
            n_z_s <= w543;
            n_z_c <= w547;
            n_z_c_d1 <= n_z_c;
            n_z_c_d2 <= n_z_c_d1;
            n_z_3 <= w549;
            n_z_0 <= w550;
            if p_ax(47) = '1' then
                n_xoxxxxx <= n_xoxxxxx + 1;
            else
                n_xoxxxxx <= to_unsigned(2, 2);
            end if;
            n_oy <= w558;
            n_ou <= w570;
            n_ov <= w581;
        end if;
    end process;
    s_syo <= r_sy(C_T + 2);

    data_out.y       <= std_logic_vector(n_oy);
    data_out.u       <= std_logic_vector(n_ou);
    data_out.v       <= std_logic_vector(n_ov);
    data_out.avid    <= p_av(C_T);
    data_out.field_n <= s_syo(2);
    data_out.vsync_n <= s_syo(1);
    data_out.hsync_n <= s_syo(0);

end architecture compound;
