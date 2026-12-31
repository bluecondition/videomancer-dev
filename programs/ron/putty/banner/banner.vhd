-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Banner
-- Author:              czartroniks
--
-- The picture is printed on a big flag. Folds run through the cloth from the pole to its free end and grow on the way; with more wind smaller waves cross them.
--
-- Engine:
--   picture  the last 32 rows of a picture of 480 x 360 points (4 bits, sharpened, dithered; colour 60 x 30 for the whole picture), read up to 300 units to the side and 37 up or down
--   cloth    four waves: the big fold with its first overtone and two that cross it. Two block RAMs hold a sine and its slope, each is read twice for every pair of pixels
--   light    one table by how steep the cloth is, written by the processor: how bright, and the shine of the satin
--
-- Latency: 48 clocks in every mode. processing_delay_clks = 48.
--
-- Controls:
--   registers_in(0)     K1  Folds         how many folds from the pole to the free end
--   registers_in(1)     K2  Wind Speed    how fast they run
--   registers_in(2)     K3  Slant         how the folds lean: to one side, upright (50 %), to the other
--   registers_in(3)     K4  Satin         from linen to satin: a sharper and stronger shine
--   registers_in(4)     K5  Depth Of Light how deep light and shadow are
--   registers_in(5)     K6  Camera        strength of the camera over the printed test sheet
--   registers_in(6)(0)  S7  Pole          Left / Right: which end of the cloth is held
--   registers_in(6)(1)  S8  Sun           In Front / Behind: light falls on the cloth, or shines through it
--   registers_in(6)(2)  S9  Threads       Off / On: the weave of the cloth
--   registers_in(6)(3)  S10 Hangs As      Flag / Curtain: a flag in the wind, or a stage curtain with deep upright folds
--   registers_in(6)(4)  S11 Source        Video / Osc: the test sheet alone
--   registers_in(7)     P12 Wind          how strong: from hardly any to a storm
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

architecture banner of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 48;
    constant C_T  : natural := 44;    -- the pipeline's last clock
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
    --| rst = [16, 24, 24, 24, 48, 24, 48]
    --| cft = [910, 1214, 910, 1365, 1365, 1214, 1214]
    --| nct = [16704, 12384, 16704, 10944, 10944, 13248, 13248]
    --| rs = rst[i]
    --| cf = cft[i]
    --| nc = nct[i]
    --| q = (rs >> 1) - 24
    --| o = 0
    --| g1 = g1 + ((k1 - g1) >> 2)
    --| g3 = g3 + ((k3 - g3) >> 2)
    --| g4 = g4 + ((k4 - g4) >> 2)
    --| g5 = g5 + ((k5 - g5) >> 2)
    --| g12 = g12 + ((p12 - g12) >> 2)
    --| ud = 4369
    --| n = 96
    --| if i == 2:
    --|     ud = 6554
    --| if i >= 3:
    --|     ud = 11651
    --|     n = 40
    --|     x0 = 16200
    --| # folds (x 2048; the other way round when the pole is on the right), slant (x 16384), the wind (150 units x 128)
    --| fo = g1 * 0.33155 + 2458
    --| if s7 < 0:
    --|     fo = 0 - fo
    --| s = g3 * 1.4007 - 22938
    --| ga = g12 * 0.5161 + 2304
    --| # the cross waves: how strong they are
    --| wq = g12 * 0.375 + 4423
    --| wcr = wq * 0.003125
    --| rcr = wq * 0.00214
    --| xc = (g12 * g12) * 0.001563
    --| sb = fo * ud
    --| gs = ga * 0.28
    --| ge = (ga * ud) * 1.44
    --| ra = 0 - 4096
    --| if s10 < 0:
    --|     fo = fo * 1.5
    --|     xc = 0
    --|     ra = 0 - 1434
    --|     ge = 0
    --|     gs = ga
    --| if s7 < 0:
    --|     gs = ga
    --|     ge = 0 - ge
    --| wsm = xc
    --| rsm = xc * 0.7379
    --| sa = fo * ud
    --| es = fo * s
    --| ka = es * 2.12384
    --| ks = (es * ud) * 0.84953
    --| sh_ = sb * 3.66
    --| sc = sb * 6.2
    --| # how fast
    --| v = (((k2 * k2) * 0.6118 + 834) * fs) * 1.6
    --| pa = raw(v * ra + pa)
    --| pb = raw(v * -0.085625 + pb)
    --| pd = raw(v * 0.03875 + pd)
    --| # the light, which always comes across the folds: how steep one step of the table is, how sharp the shine, how strong; how much the cross waves break it up
    --| e = (s * s) * 1.424
    --| dm = (((g5 * 0.7196 + 5888) * fo) * (e * 0.2175 + 16384)) * -1.82836
    --| nn = g4 * 0.3519 + 1792
    --| gk = (g4 * g4) * 0.004 + 3
    --| kq = ((dm * s) * wq) * (g4 * 0.00655 + 131)
    --| t1 = g5 * 0.0077 + 34
    --| t0 = 143
    --| l1 = 17695
    --| l0 = 0 - 14090
    --| if s8 < 0:
    --|     t0 = 171
    --|     t1 = 250
    --|     l1 = 0 - 9011
    --|     l0 = 2458
    --| # the table (a part of it in every field): for every slope the cosine and the sine of its angle (one step of Newton's from its neighbour's), the lamp's light, the shine
    --| lt_a = ja
    --| ja = raw(ja + n)
    --| while n > 0:
    --|     s = ((j * dm) * c) << 5
    --|     e = 8192 - c * c - s * s
    --|     c = max(c + ((c * e) << 1), 1000)
    --|     s = (s + ((s * e) << 1)) * 0.7379 + c * 0.6749
    --|     v = max(((((s + c) * 0.2732 - 8192) * nn) << 4) + 16300, 0)
    --|     v = v + v
    --|     v = v * v
    --|     v = v * v
    --|     v = v * v
    --|     v = v * v
    --|     s = min(max(((s * l1) << 1) + l0, 0 - 16384), 0) * t1 + t0
    --|     lt_d = s * 256 + v * gk
    --|     j = raw(j + 256)
    --|     n = n - 1
    --| y = (lp >> 3) - 17280
    --| while True:
    --|     sqv = y * y + x0 + srt
    --|     p = max((q - 48) >> 1, q - 720)
    --|     b = 1
    --|     if q < 72:
    --|         b = 0
    --|         p = 0
    --|         if q < 24:
    --|             p = 48
    --|     if p - o >= 2208:
    --|         o = o + 1440
    --|     d = max(min(min(p - 298, nc - p), 643), 0)
    --|     q = q + rs
    --|     # (names of the field's part serve again here)
    --|     wq = min(d * 0.16667, cf * -0.0735 + 167)
    --|     fo = (p - o) * 0.33334
    --|     ga = max(p * cf - 5, 4)
    --|     xc = o * 0.00069446
    --|     t = raw(y * 1.517 + pd)
    --|     e = sin(t) * 0.2
    --|     t = y * ka
    --|     e = raw((t << 3) + e + pa)
    --|     es = raw(t * -5.23 + pb)
    --|     v = raw((t << 5) + pa + pa)
    --|     s = (sa << 2) + y * ks
    --|     wait()
    --|     a_0 = e
    --|     a_s = s << 1
    --|     h_0 = es
    --|     h_s = sh_ << 1
    --|     c_0 = v
    --|     c_s = sc << 2
    --|     g_0 = gs
    --|     g_s = ge
    --|     sy = y
    --|     sh = y + sht
    --|     sq = sqv
    --|     bl = b
    --|     vb = fo
    --|     vc = ga
    --|     ky = wq
    --|     pk = xc
    --|     y = y + (lp >> 2)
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
        x"080D", x"82E7", x"8803", x"06F8", x"82EF", x"027F", x"82F7", x"0280",  -- 000
        x"880A", x"080C", x"D010", x"0805", x"4281", x"1282", x"4283", x"880A",  -- 008
        x"0807", x"4284", x"82FF", x"0246", x"32FF", x"8246", x"0807", x"4285",  -- 016
        x"82FF", x"0247", x"32FF", x"8247", x"02E7", x"8803", x"06F0", x"8248",  -- 024
        x"06E8", x"8249", x"06E0", x"824A", x"0248", x"4281", x"3286", x"824B",  -- 032
        x"0280", x"824C", x"0800", x"324D", x"4287", x"124D", x"824D", x"0802",  -- 040
        x"324E", x"4287", x"124E", x"824E", x"0803", x"324F", x"4287", x"124F",  -- 048
        x"824F", x"0804", x"3250", x"4287", x"1250", x"8250", x"0806", x"3251",  -- 056
        x"4287", x"1251", x"8251", x"0288", x"8252", x"0289", x"8253", x"02E7",  -- 064
        x"328A", x"D04C", x"028B", x"8252", x"02E7", x"328C", x"D055", x"028D",  -- 072
        x"8252", x"028E", x"8253", x"028F", x"82F7", x"024D", x"4290", x"1291",  -- 080
        x"8254", x"0808", x"E05E", x"0280", x"3254", x"8254", x"024E", x"4292",  -- 088
        x"124E", x"3293", x"8255", x"0251", x"4294", x"1295", x"8256", x"0251",  -- 096
        x"4296", x"1297", x"8257", x"4298", x"8841", x"0257", x"4299", x"8901",  -- 104
        x"0251", x"4251", x"429A", x"8258", x"0254", x"4252", x"8259", x"0256",  -- 112
        x"429B", x"825A", x"0256", x"4252", x"82FF", x"429C", x"12FF", x"825B",  -- 120
        x"029D", x"825C", x"080B", x"E090", x"0254", x"4281", x"1254", x"8254",  -- 128
        x"0280", x"8258", x"029E", x"825C", x"0280", x"825B", x"0256", x"825A",  -- 136
        x"0808", x"E097", x"0256", x"825A", x"0280", x"325B", x"825B", x"0258",  -- 144
        x"8818", x"429F", x"8830", x"0254", x"4252", x"825D", x"0254", x"4255",  -- 152
        x"825E", x"42A0", x"125E", x"1810", x"825F", x"025E", x"4252", x"42A1",  -- 160
        x"8260", x"0259", x"42A2", x"1259", x"1810", x"8261", x"0259", x"42A3",  -- 168
        x"1259", x"1810", x"1810", x"8262", x"0801", x"4801", x"42A4", x"12A5",  -- 176
        x"4807", x"82FF", x"42A6", x"12FF", x"8263", x"425C", x"1264", x"82FF",  -- 184
        x"02FF", x"8264", x"0263", x"42A7", x"1265", x"82FF", x"02FF", x"8265",  -- 192
        x"0263", x"42A8", x"1266", x"82FF", x"02FF", x"8266", x"0255", x"4255",  -- 200
        x"82FF", x"42A9", x"12FF", x"8267", x"42AA", x"1281", x"82FF", x"0250",  -- 208
        x"42AB", x"12AC", x"4254", x"42FF", x"8268", x"42AD", x"1268", x"8269",  -- 216
        x"0280", x"3269", x"826A", x"024F", x"42AE", x"12AF", x"826B", x"024F",  -- 224
        x"424F", x"42B0", x"128C", x"826C", x"024F", x"42B1", x"12B0", x"82FF",  -- 232
        x"026A", x"4255", x"4257", x"42FF", x"8902", x"0250", x"42B2", x"12B3",  -- 240
        x"826D", x"02B4", x"826E", x"02B5", x"826F", x"02B6", x"8270", x"0809",  -- 248
        x"E109", x"02B7", x"826E", x"02B8", x"826D", x"02B9", x"826F", x"0291",  -- 256
        x"8270", x"0271", x"8848", x"1253", x"82FF", x"02FF", x"8271", x"0280",  -- 264
        x"3253", x"E170", x"0273", x"426A", x"4272", x"1810", x"1810", x"1810",  -- 272
        x"1810", x"1810", x"8255", x"4255", x"82FF", x"0272", x"4272", x"8268",  -- 280
        x"0287", x"3268", x"32FF", x"8267", x"0272", x"4267", x"1810", x"1272",  -- 288
        x"32BA", x"E12B", x"0280", x"12BA", x"8272", x"42BB", x"82FF", x"0255",  -- 296
        x"4267", x"1810", x"1255", x"429F", x"12FF", x"8255", x"1272", x"42BC",  -- 304
        x"3287", x"426B", x"1810", x"1810", x"1810", x"1810", x"12BD", x"E141",  -- 312
        x"0280", x"8263", x"1263", x"8263", x"4263", x"8263", x"4263", x"8263",  -- 320
        x"4263", x"8263", x"4263", x"8263", x"0255", x"426F", x"1810", x"1270",  -- 328
        x"32BE", x"E153", x"0280", x"12BE", x"D156", x"0280", x"426D", x"126E",  -- 336
        x"8255", x"0263", x"426C", x"82FF", x"0255", x"1810", x"1810", x"1810",  -- 344
        x"1810", x"1810", x"1810", x"1810", x"1810", x"12FF", x"8884", x"0273",  -- 352
        x"12BF", x"82FF", x"02FF", x"8273", x"0253", x"32C0", x"8253", x"C10F",  -- 360
        x"02EF", x"42C1", x"32C2", x"8274", x"0274", x"4274", x"12F7", x"1247",  -- 368
        x"8275", x"024B", x"32C3", x"82FF", x"024B", x"32C4", x"4281", x"32FF",  -- 376
        x"E182", x"0280", x"12FF", x"8276", x"02C0", x"8277", x"024B", x"32C5",  -- 384
        x"E191", x"0280", x"8277", x"8276", x"024B", x"3286", x"E191", x"02C4",  -- 392
        x"8276", x"0276", x"324C", x"32C6", x"D198", x"024C", x"12C7", x"824C",  -- 400
        x"024A", x"3276", x"82FF", x"0276", x"32C8", x"32FF", x"D1A0", x"0280",  -- 408
        x"12FF", x"32C9", x"D1A4", x"0280", x"12C9", x"E1A7", x"0280", x"8278",  -- 416
        x"024B", x"1248", x"824B", x"0249", x"42CA", x"12CB", x"82FF", x"0278",  -- 424
        x"42CC", x"32FF", x"D1B4", x"0280", x"12FF", x"8257", x"0276", x"324C",  -- 432
        x"42CD", x"8254", x"0276", x"4249", x"32CE", x"32CF", x"E1C0", x"0280",  -- 440
        x"12CF", x"8256", x"024C", x"42D0", x"8258", x"0274", x"42D1", x"1274",  -- 448
        x"1266", x"82FF", x"02FF", x"8279", x"827A", x"02D2", x"8245", x"C227",  -- 456
        x"428B", x"8267", x"0274", x"425F", x"8279", x"1810", x"1810", x"1810",  -- 464
        x"1267", x"1264", x"82FF", x"02FF", x"8267", x"0279", x"42D3", x"1279",  -- 472
        x"1810", x"1810", x"82FF", x"0280", x"32FF", x"1265", x"8268", x"0268",  -- 480
        x"825E", x"0279", x"1810", x"1810", x"1810", x"1810", x"1810", x"1264",  -- 488
        x"1264", x"82FF", x"02FF", x"8263", x"0274", x"4260", x"82FF", x"025D",  -- 496
        x"1810", x"1810", x"12FF", x"8255", x"A000", x"0267", x"8811", x"0255",  -- 504
        x"1810", x"880C", x"025E", x"8812", x"0261", x"1810", x"8821", x"0263",  -- 512
        x"8814", x"0262", x"1810", x"1810", x"8822", x"025A", x"8824", x"025B",  -- 520
        x"8842", x"0274", x"8806", x"1246", x"8805", x"0275", x"8809", x"0277",  -- 528
        x"8844", x"0254", x"8828", x"0256", x"8882", x"0257", x"8881", x"0258",  -- 536
        x"8850", x"02EF", x"4287", x"1274", x"8274", x"C174", x"C226", x"027A",  -- 544
        x"3281", x"D22E", x"02D4", x"327A", x"827A", x"C234", x"027A", x"32BE",  -- 552
        x"E234", x"02D5", x"327A", x"827A", x"027A", x"127A", x"827A", x"427A",  -- 560
        x"827B", x"42D6", x"827C", x"02D7", x"327C", x"427B", x"827D", x"02D8",  -- 568
        x"327D", x"827E", x"027A", x"427E", x"1810", x"C227", x"0000", x"0000",  -- 576
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 584
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 592
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 600
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 608
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 616
        x"0000", x"0000", x"0000", x"8080", x"0000", x"0000", x"0000", x"0000",  -- 624
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"7080",  -- 632
        x"0000", x"4000", x"0190", x"0020", x"0200", x"0040", x"0018", x"2000",  -- 640
        x"1111", x"0060", x"0002", x"199A", x"0003", x"2D83", x"0028", x"3F48",  -- 648
        x"2A70", x"099A", x"334A", x"599A", x"4210", x"0900", x"3000", x"1147",  -- 656
        x"0066", x"0046", x"0033", x"23D7", x"3852", x"F000", x"FA66", x"5E74",  -- 664
        x"07ED", x"6CBD", x"6A3D", x"4666", x"4E4F", x"0342", x"4CCD", x"F50A",  -- 672
        x"04F6", x"3646", x"1BD7", x"5C1C", x"1700", x"6A08", x"2D0B", x"0700",  -- 680
        x"0083", x"00D7", x"00FC", x"0022", x"008F", x"451F", x"C8F6", x"00AB",  -- 688
        x"00FA", x"DCCD", x"03E8", x"5663", x"22F8", x"3FAC", x"C000", x"0100",  -- 696
        x"0001", x"1000", x"4380", x"02D0", x"0030", x"0048", x"08A0", x"05A0",  -- 704
        x"012A", x"0283", x"F698", x"00A7", x"1555", x"2AAB", x"0005", x"0004",  -- 712
        x"0017", x"422D", x"C1D0", x"275C", x"7FFF", x"8000", x"04A7", x"292B",  -- 720
        x"647C", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 728
        x"4140", x"3060", x"4140", x"2AC0", x"2AC0", x"33C0", x"33C0", x"0000",  -- 736
        x"038E", x"04BE", x"038E", x"0555", x"0555", x"04BE", x"04BE", x"0000",  -- 744
        x"0010", x"0018", x"0018", x"0018", x"0030", x"0018", x"0030", x"0000",  -- 752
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

    -- the stored picture, the sharp one: its last 30 rows and its first two, 480 columns (SD: 360) of 4 units, rows of 1 to 3 lines (3 to 4.5 units), 4 bits a point, in four
    -- banks (even / odd row, even / odd column). Row r stands in place r (0 and 1) or 2 + (r - 2) mod 30; column c in place c + 1. Colour: the whole picture, columns of
    -- 32 units, rows of 8 to 12 of the others (33.75 to 36 units), Cr and Cb 4 bits each, in four banks likewise; the first and the last column stand twice
    type t_st is array (0 to 4095) of std_logic_vector(3 downto 0);
    type t_sc is array (0 to 511) of std_logic_vector(7 downto 0);
    signal r_s00, r_s01, r_s10, r_s11 : t_st := (others => (others => '0'));
    signal r_c00, r_c01, r_c10, r_c11 : t_sc := (others => (others => '0'));
    signal q_s00, q_s01, q_s10, q_s11 : std_logic_vector(3 downto 0) := (others => '0');
    signal q_c00, q_c01, q_c10, q_c11 : std_logic_vector(7 downto 0) := (others => '0');
    signal a_sr0, a_sr1 : unsigned(3 downto 0);                            -- read addresses: row / 2 and column / 2 in the even and in the odd banks
    signal a_sc0, a_sc1 : unsigned(7 downto 0);
    signal a_cr0, a_cr1 : unsigned(3 downto 0);
    signal a_cc0, a_cc1 : unsigned(4 downto 0);
    signal h_c    : std_logic_vector(3 downto 0) := (others => '0');       -- the bank was just written where it is read: its last number is kept
    signal s_rw, s_rw4 : unsigned(10 downto 0) := (others => '0');         -- from the middle of the first column to the middle of the last, units (and 4 more)
    signal s_k12, s_sdv, s_mdv : unsigned(0 downto 0) := "0";              -- twelve rows to a row of colour; SD; 720p

    -- its writer: brightness
    type t_wl is array (0 to 511) of std_logic_vector(7 downto 0);
    signal r_wl   : t_wl := (others => (others => '0'));                   -- the row so far
    signal w_lq   : std_logic_vector(7 downto 0) := (others => '0');
    signal w_av, w_avq, w_l0, w_ll, w_end : std_logic := '0';
    signal w_e    : std_logic_vector(0 to 5) := (others => '0');
    signal w_ph   : unsigned(2 downto 0) := (others => '0');
    signal w_in   : unsigned(2 downto 0);
    signal w_pn   : unsigned(3 downto 0);
    signal w_sy   : unsigned(9 downto 0) := (others => '0');
    signal w_ys   : unsigned(9 downto 0);
    signal k_y    : unsigned(7 downto 0) := (others => '0');
    signal w_ca, w_cb, w_ck : unsigned(8 downto 0) := (others => '0');     -- columns: read, written back, stored
    signal w_mn   : unsigned(8 downto 0);
    signal w_c0, w_c1, w_c2 : unsigned(7 downto 0) := (others => '0');
    signal w_lr   : unsigned(8 downto 0) := (others => '0');
    signal w_so   : signed(9 downto 0) := (others => '0');
    signal st_wd  : unsigned(3 downto 0) := (others => '0');
    signal st_we  : std_logic_vector(3 downto 0) := (others => '0');
    -- rows
    signal w_f    : std_logic := '1';
    signal w_ln, w_lh : unsigned(1 downto 0) := (others => '0');           -- line of the row, its last line
    signal w_ro   : unsigned(4 downto 0) := (others => '0');
    signal w_cn, w_ch : unsigned(3 downto 0) := (others => '0');           -- row of the colour row, its last row
    signal w_cr   : unsigned(4 downto 0) := (others => '0');
    -- its writer: colour
    type t_wc is array (0 to 255) of std_logic_vector(15 downto 0);
    signal r_wc   : t_wc := (others => (others => '0'));                   -- the sums so far
    signal w_q    : std_logic_vector(15 downto 0) := (others => '0');
    signal w_rq, w_wd : signed(13 downto 0) := (others => '0');
    signal w_odd, w_px1, w_arm, w_go, w_on, w_s1, w_s2, w_s3, w_sw, w_wwe : std_logic := '0';
    signal w_c8   : unsigned(2 downto 0) := (others => '0');
    signal w_cp   : unsigned(4 downto 0) := "10000";
    signal w_ix   : unsigned(4 downto 0);
    signal w_sa, w_sb : signed(10 downto 0) := (others => '0');
    signal w_ra, w_wa : unsigned(6 downto 0) := (others => '0');
    signal w_vc   : signed(8 downto 0) := (others => '0');
    signal w_n4, w_v4 : unsigned(3 downto 0) := (others => '0');
    signal w_sk   : unsigned(5 downto 0) := (others => '0');
    signal sc_we  : std_logic_vector(3 downto 0);
    signal sc_wd  : unsigned(7 downto 0) := (others => '0');

    signal s_s8, s_s9, s_s10 : unsigned(0 downto 0) := "0";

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
    attribute no_rw_check of r_wl : signal is true;
    attribute no_rw_check of r_wc : signal is true;

    -- outputs of the processor
    signal o_x : std_logic;
    signal o_sh : std_logic;
    signal o_sy : std_logic;
    signal o_sq : std_logic;
    signal o_cam : std_logic;
    signal o_a_0 : std_logic;
    signal o_a_s : std_logic;
    signal o_h_0 : std_logic;
    signal o_h_s : std_logic;
    signal o_c_0 : std_logic;
    signal o_c_s : std_logic;
    signal o_wcr : std_logic;
    signal o_wsm : std_logic;
    signal o_g_0 : std_logic;
    signal o_g_s : std_logic;
    signal o_ky : std_logic;
    signal o_vb : std_logic;
    signal o_bl : std_logic;
    signal o_vc : std_logic;
    signal o_rcr : std_logic;
    signal o_rsm : std_logic;
    signal o_lt_a : std_logic;
    signal o_lt_d : std_logic;
    signal o_kq : std_logic;
    signal o_pk : std_logic;

    -- the pixel pipeline
    signal p_sh : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_sy : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_cam : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_wcr : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_wsm : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_ky : unsigned(6 downto 0) := to_unsigned(0, 7);
    signal p_vb : unsigned(9 downto 0) := to_unsigned(0, 10);
    signal p_bl : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_vc : unsigned(8 downto 0) := to_unsigned(0, 9);
    signal p_rcr : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_rsm : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_kq : unsigned(6 downto 0) := to_unsigned(0, 7);
    signal p_pk : unsigned(0 downto 0) := to_unsigned(0, 1);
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
    signal n_h : unsigned(21 downto 0) := (others => '0');
    signal r_h : unsigned(21 downto 0) := (others => '0');
    signal r_h_l : std_logic := '0';
    signal n_h_d1 : unsigned(21 downto 0) := (others => '0');
    signal n_h_d2 : unsigned(21 downto 0) := (others => '0');
    signal n_h_d3 : unsigned(21 downto 0) := (others => '0');
    signal n_h_d4 : unsigned(21 downto 0) := (others => '0');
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
    signal n_h1 : unsigned(5 downto 0) := (others => '0');
    signal w66 : unsigned(5 downto 0);
    signal w67 : unsigned(0 downto 0);
    signal w68 : unsigned(0 downto 0);
    signal w69 : unsigned(5 downto 0);
    signal n_x_wy : unsigned(7 downto 0) := (others => '0');
    signal w70 : unsigned(9 downto 0);
    signal w71 : unsigned(7 downto 0);
    signal n_x_wc : unsigned(7 downto 0) := (others => '0');
    signal w72 : unsigned(8 downto 0);
    signal w73 : unsigned(7 downto 0);
    signal n_h2_0 : unsigned(10 downto 0) := (others => '0');
    signal w74 : unsigned(10 downto 0);
    signal n_h2_1 : unsigned(3 downto 0) := (others => '0');
    signal w75 : unsigned(3 downto 0);
    signal n_h2 : unsigned(11 downto 0) := (others => '0');
    signal w76 : unsigned(11 downto 0);
    signal w77 : unsigned(11 downto 0);
    signal n_c : unsigned(21 downto 0) := (others => '0');
    signal r_c : unsigned(21 downto 0) := (others => '0');
    signal r_c_l : std_logic := '0';
    signal n_h3 : unsigned(6 downto 0) := (others => '0');
    signal w78 : unsigned(5 downto 0);
    signal w79 : unsigned(5 downto 0);
    signal w80 : unsigned(6 downto 0);
    signal n_a : unsigned(21 downto 0) := (others => '0');
    signal r_a : unsigned(21 downto 0) := (others => '0');
    signal r_a_l : std_logic := '0';
    signal n_c2 : unsigned(7 downto 0) := (others => '0');
    signal w81 : unsigned(7 downto 0);
    signal w82 : unsigned(8 downto 0);
    signal w83 : unsigned(5 downto 0);
    signal w84 : unsigned(7 downto 0);
    signal w85 : unsigned(0 downto 0);
    signal w86 : unsigned(7 downto 0);
    signal w87 : unsigned(0 downto 0);
    signal w88 : unsigned(9 downto 0);
    signal w89 : unsigned(8 downto 0);
    signal w90 : unsigned(7 downto 0);
    signal n_xo : unsigned(1 downto 0) := (others => '0');
    signal n_a2 : unsigned(7 downto 0) := (others => '0');
    signal w91 : unsigned(7 downto 0);
    signal w92 : unsigned(6 downto 0);
    signal w93 : unsigned(7 downto 0);
    signal w94 : unsigned(7 downto 0);
    signal w95 : unsigned(8 downto 0);
    signal w96 : unsigned(7 downto 0);
    signal n_wvh_a : unsigned(15 downto 0) := (others => '0');
    type t_wvh is array (0 to 255) of std_logic_vector(15 downto 0);
    constant C_wvh : t_wvh := (
        "0000000000110010", "0000001100110010", "0000011010110010", "0000100110110010", "0000110010110010", "0000111110110010",
        "0001001010110010", "0001011000110001", "0001100100110001", "0001110000110001", "0001111100110001", "0010001000110000",
        "0010010100110000", "0010100000110000", "0010101100101111", "0010111000101111", "0011000100101110", "0011001110101110",
        "0011011010101101", "0011100110101101", "0011110000101100", "0011111100101100", "0100000110101011", "0100010000101010",
        "0100011100101010", "0100100110101001", "0100110000101000", "0100111010100111", "0101000100100111", "0101001110100110",
        "0101010110100101", "0101100000100100", "0101101000100011", "0101110010100011", "0101111010100010", "0110000010100001",
        "0110001010100000", "0110010010011111", "0110011010011110", "0110100000011101", "0110101000011100", "0110101110011011",
        "0110110110011010", "0110111100011001", "0111000010011000", "0111001000010111", "0111001110010101", "0111010010010100",
        "0111011000010011", "0111011100010010", "0111100000010001", "0111100100010000", "0111101000001111", "0111101100001101",
        "0111101110001100", "0111110010001011", "0111110100001010", "0111110110001001", "0111111000000111", "0111111010000110",
        "0111111100000101", "0111111100000100", "0111111110000010", "0111111110000001", "0111111110000000", "0111111111111111",
        "0111111111111110", "0111111101111100", "0111111101111011", "0111111011111010", "0111111001111001", "0111110111110111",
        "0111110101110110", "0111110011110101", "0111101111110100", "0111101101110011", "0111101001110001", "0111100101110000",
        "0111100001101111", "0111011101101110", "0111011001101101", "0111010011101100", "0111001111101011", "0111001001101001",
        "0111000011101000", "0110111101100111", "0110110111100110", "0110101111100101", "0110101001100100", "0110100001100011",
        "0110011011100010", "0110010011100001", "0110001011100000", "0110000011011111", "0101111011011110", "0101110011011101",
        "0101101001011101", "0101100001011100", "0101010111011011", "0101001111011010", "0101000101011001", "0100111011011001",
        "0100110001011000", "0100100111010111", "0100011101010110", "0100010001010110", "0100000111010101", "0011111101010100",
        "0011110001010100", "0011100111010011", "0011011011010011", "0011001111010010", "0011000101010010", "0010111001010001",
        "0010101101010001", "0010100001010000", "0010010101010000", "0010001001010000", "0001111101001111", "0001110001001111",
        "0001100101001111", "0001011001001111", "0001001011001110", "0000111111001110", "0000110011001110", "0000100111001110",
        "0000011011001110", "0000001101001110", "0000000001001110", "1111110101001110", "1111100111001110", "1111011011001110",
        "1111001111001110", "1111000011001110", "1110110111001110", "1110101001001111", "1110011101001111", "1110010001001111",
        "1110000101001111", "1101111001010000", "1101101101010000", "1101100001010000", "1101010101010001", "1101001001010001",
        "1100111101010010", "1100110011010010", "1100100111010011", "1100011011010011", "1100010001010100", "1100000101010100",
        "1011111011010101", "1011110001010110", "1011100101010110", "1011011011010111", "1011010001011000", "1011000111011001",
        "1010111101011001", "1010110011011010", "1010101011011011", "1010100001011100", "1010011001011101", "1010001111011101",
        "1010000111011110", "1001111111011111", "1001110111100000", "1001101111100001", "1001100111100010", "1001100001100011",
        "1001011001100100", "1001010011100101", "1001001011100110", "1001000101100111", "1000111111101000", "1000111001101001",
        "1000110011101011", "1000101111101100", "1000101001101101", "1000100101101110", "1000100001101111", "1000011101110000",
        "1000011001110001", "1000010101110011", "1000010011110100", "1000001111110101", "1000001101110110", "1000001011110111",
        "1000001001111001", "1000000111111010", "1000000101111011", "1000000101111100", "1000000011111110", "1000000011111111",
        "1000000010000000", "1000000010000001", "1000000010000010", "1000000100000100", "1000000100000101", "1000000110000110",
        "1000001000000111", "1000001010001001", "1000001100001010", "1000001110001011", "1000010010001100", "1000010100001101",
        "1000011000001111", "1000011100010000", "1000100000010001", "1000100100010010", "1000101000010011", "1000101110010100",
        "1000110010010101", "1000111000010111", "1000111110011000", "1001000100011001", "1001001010011010", "1001010010011011",
        "1001011000011100", "1001100000011101", "1001100110011110", "1001101110011111", "1001110110100000", "1001111110100001",
        "1010000110100010", "1010001110100011", "1010011000100011", "1010100000100100", "1010101010100101", "1010110010100110",
        "1010111100100111", "1011000110100111", "1011010000101000", "1011011010101001", "1011100100101010", "1011110000101010",
        "1011111010101011", "1100000100101100", "1100010000101100", "1100011010101101", "1100100110101101", "1100110010101110",
        "1100111100101110", "1101001000101111", "1101010100101111", "1101100000110000", "1101101100110000", "1101111000110000",
        "1110000100110001", "1110010000110001", "1110011100110001", "1110101000110001", "1110110110110010", "1111000010110010",
        "1111001110110010", "1111011010110010", "1111100110110010", "1111110100110010");
    signal q_wvh : unsigned(15 downto 0) := (others => '0');
    signal g_wvh, h_wvh : std_logic := '0';
    signal w97 : unsigned(7 downto 0);
    signal w98 : unsigned(7 downto 0);
    signal n_wvh_a_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_de : unsigned(2 downto 0) := (others => '0');
    signal w99 : unsigned(2 downto 0);
    signal w100 : unsigned(0 downto 0);
    signal w101 : unsigned(0 downto 0);
    signal w102 : unsigned(0 downto 0);
    signal w103 : unsigned(0 downto 0);
    signal w104 : unsigned(0 downto 0);
    signal w105 : unsigned(2 downto 0);
    signal n_de_d1 : unsigned(2 downto 0) := (others => '0');
    signal n_wva_a : unsigned(15 downto 0) := (others => '0');
    type t_wva is array (0 to 255) of std_logic_vector(15 downto 0);
    constant C_wva : t_wva := (
        "0000000000110010", "0000001100110010", "0000011010110010", "0000100110110010", "0000110010110010", "0000111110110010",
        "0001001010110010", "0001011000110001", "0001100100110001", "0001110000110001", "0001111100110001", "0010001000110000",
        "0010010100110000", "0010100000110000", "0010101100101111", "0010111000101111", "0011000100101110", "0011001110101110",
        "0011011010101101", "0011100110101101", "0011110000101100", "0011111100101100", "0100000110101011", "0100010000101010",
        "0100011100101010", "0100100110101001", "0100110000101000", "0100111010100111", "0101000100100111", "0101001110100110",
        "0101010110100101", "0101100000100100", "0101101000100011", "0101110010100011", "0101111010100010", "0110000010100001",
        "0110001010100000", "0110010010011111", "0110011010011110", "0110100000011101", "0110101000011100", "0110101110011011",
        "0110110110011010", "0110111100011001", "0111000010011000", "0111001000010111", "0111001110010101", "0111010010010100",
        "0111011000010011", "0111011100010010", "0111100000010001", "0111100100010000", "0111101000001111", "0111101100001101",
        "0111101110001100", "0111110010001011", "0111110100001010", "0111110110001001", "0111111000000111", "0111111010000110",
        "0111111100000101", "0111111100000100", "0111111110000010", "0111111110000001", "0111111110000000", "0111111111111111",
        "0111111111111110", "0111111101111100", "0111111101111011", "0111111011111010", "0111111001111001", "0111110111110111",
        "0111110101110110", "0111110011110101", "0111101111110100", "0111101101110011", "0111101001110001", "0111100101110000",
        "0111100001101111", "0111011101101110", "0111011001101101", "0111010011101100", "0111001111101011", "0111001001101001",
        "0111000011101000", "0110111101100111", "0110110111100110", "0110101111100101", "0110101001100100", "0110100001100011",
        "0110011011100010", "0110010011100001", "0110001011100000", "0110000011011111", "0101111011011110", "0101110011011101",
        "0101101001011101", "0101100001011100", "0101010111011011", "0101001111011010", "0101000101011001", "0100111011011001",
        "0100110001011000", "0100100111010111", "0100011101010110", "0100010001010110", "0100000111010101", "0011111101010100",
        "0011110001010100", "0011100111010011", "0011011011010011", "0011001111010010", "0011000101010010", "0010111001010001",
        "0010101101010001", "0010100001010000", "0010010101010000", "0010001001010000", "0001111101001111", "0001110001001111",
        "0001100101001111", "0001011001001111", "0001001011001110", "0000111111001110", "0000110011001110", "0000100111001110",
        "0000011011001110", "0000001101001110", "0000000001001110", "1111110101001110", "1111100111001110", "1111011011001110",
        "1111001111001110", "1111000011001110", "1110110111001110", "1110101001001111", "1110011101001111", "1110010001001111",
        "1110000101001111", "1101111001010000", "1101101101010000", "1101100001010000", "1101010101010001", "1101001001010001",
        "1100111101010010", "1100110011010010", "1100100111010011", "1100011011010011", "1100010001010100", "1100000101010100",
        "1011111011010101", "1011110001010110", "1011100101010110", "1011011011010111", "1011010001011000", "1011000111011001",
        "1010111101011001", "1010110011011010", "1010101011011011", "1010100001011100", "1010011001011101", "1010001111011101",
        "1010000111011110", "1001111111011111", "1001110111100000", "1001101111100001", "1001100111100010", "1001100001100011",
        "1001011001100100", "1001010011100101", "1001001011100110", "1001000101100111", "1000111111101000", "1000111001101001",
        "1000110011101011", "1000101111101100", "1000101001101101", "1000100101101110", "1000100001101111", "1000011101110000",
        "1000011001110001", "1000010101110011", "1000010011110100", "1000001111110101", "1000001101110110", "1000001011110111",
        "1000001001111001", "1000000111111010", "1000000101111011", "1000000101111100", "1000000011111110", "1000000011111111",
        "1000000010000000", "1000000010000001", "1000000010000010", "1000000100000100", "1000000100000101", "1000000110000110",
        "1000001000000111", "1000001010001001", "1000001100001010", "1000001110001011", "1000010010001100", "1000010100001101",
        "1000011000001111", "1000011100010000", "1000100000010001", "1000100100010010", "1000101000010011", "1000101110010100",
        "1000110010010101", "1000111000010111", "1000111110011000", "1001000100011001", "1001001010011010", "1001010010011011",
        "1001011000011100", "1001100000011101", "1001100110011110", "1001101110011111", "1001110110100000", "1001111110100001",
        "1010000110100010", "1010001110100011", "1010011000100011", "1010100000100100", "1010101010100101", "1010110010100110",
        "1010111100100111", "1011000110100111", "1011010000101000", "1011011010101001", "1011100100101010", "1011110000101010",
        "1011111010101011", "1100000100101100", "1100010000101100", "1100011010101101", "1100100110101101", "1100110010101110",
        "1100111100101110", "1101001000101111", "1101010100101111", "1101100000110000", "1101101100110000", "1101111000110000",
        "1110000100110001", "1110010000110001", "1110011100110001", "1110101000110001", "1110110110110010", "1111000010110010",
        "1111001110110010", "1111011010110010", "1111100110110010", "1111110100110010");
    signal q_wva : unsigned(15 downto 0) := (others => '0');
    signal g_wva, h_wva : std_logic := '0';
    signal w106 : unsigned(7 downto 0);
    signal w107 : unsigned(7 downto 0);
    signal n_wva_a_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_wvh_b : unsigned(15 downto 0) := (others => '0');
    signal n_wva_b : unsigned(15 downto 0) := (others => '0');
    signal n_dm_0 : unsigned(9 downto 0) := (others => '0');
    signal w108 : unsigned(6 downto 0);
    signal w109 : unsigned(9 downto 0);
    signal n_m3_0 : unsigned(11 downto 0) := (others => '0');
    signal w110 : unsigned(8 downto 0);
    signal w111 : unsigned(7 downto 0);
    signal w112 : unsigned(3 downto 0);
    signal w113 : unsigned(11 downto 0);
    signal n_m3_1 : unsigned(9 downto 0) := (others => '0');
    signal w114 : unsigned(1 downto 0);
    signal w115 : unsigned(9 downto 0);
    signal n_m4_0 : unsigned(11 downto 0) := (others => '0');
    signal w116 : unsigned(8 downto 0);
    signal w117 : unsigned(7 downto 0);
    signal w118 : unsigned(3 downto 0);
    signal w119 : unsigned(11 downto 0);
    signal n_m4_1 : unsigned(9 downto 0) := (others => '0');
    signal w120 : unsigned(1 downto 0);
    signal w121 : unsigned(9 downto 0);
    signal n_m5_0 : unsigned(10 downto 0) := (others => '0');
    signal w122 : unsigned(6 downto 0);
    signal w123 : unsigned(3 downto 0);
    signal w124 : unsigned(10 downto 0);
    signal n_m5_1 : unsigned(8 downto 0) := (others => '0');
    signal w125 : unsigned(1 downto 0);
    signal w126 : unsigned(8 downto 0);
    signal n_m6_0 : unsigned(10 downto 0) := (others => '0');
    signal w127 : unsigned(6 downto 0);
    signal w128 : unsigned(3 downto 0);
    signal w129 : unsigned(10 downto 0);
    signal n_m6_1 : unsigned(8 downto 0) := (others => '0');
    signal w130 : unsigned(1 downto 0);
    signal w131 : unsigned(8 downto 0);
    signal n_q1_0 : unsigned(10 downto 0) := (others => '0');
    signal w132 : unsigned(6 downto 0);
    signal w133 : unsigned(3 downto 0);
    signal w134 : unsigned(10 downto 0);
    signal n_q1_1 : unsigned(9 downto 0) := (others => '0');
    signal w135 : unsigned(2 downto 0);
    signal w136 : unsigned(9 downto 0);
    signal n_s1 : unsigned(11 downto 0) := (others => '0');
    signal w137 : unsigned(8 downto 0);
    signal w138 : unsigned(14 downto 0);
    signal w139 : unsigned(15 downto 0);
    signal w140 : unsigned(11 downto 0);
    signal n_s2 : unsigned(9 downto 0) := (others => '0');
    signal w141 : unsigned(8 downto 0);
    signal w142 : unsigned(11 downto 0);
    signal w143 : unsigned(8 downto 0);
    signal w144 : unsigned(12 downto 0);
    signal w145 : unsigned(9 downto 0);
    signal n_m3 : unsigned(9 downto 0) := (others => '0');
    signal w146 : unsigned(13 downto 0);
    signal w147 : unsigned(13 downto 0);
    signal w148 : unsigned(9 downto 0);
    signal n_m4 : unsigned(9 downto 0) := (others => '0');
    signal w149 : unsigned(13 downto 0);
    signal w150 : unsigned(13 downto 0);
    signal w151 : unsigned(9 downto 0);
    signal n_c12 : unsigned(7 downto 0) := (others => '0');
    signal w152 : unsigned(6 downto 0);
    signal w153 : unsigned(6 downto 0);
    signal w154 : unsigned(9 downto 0);
    signal w155 : unsigned(6 downto 0);
    signal w156 : unsigned(10 downto 0);
    signal w157 : unsigned(6 downto 0);
    signal w158 : unsigned(7 downto 0);
    signal n_c12_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_m5 : unsigned(6 downto 0) := (others => '0');
    signal w159 : unsigned(12 downto 0);
    signal w160 : unsigned(12 downto 0);
    signal w161 : unsigned(6 downto 0);
    signal n_m6 : unsigned(7 downto 0) := (others => '0');
    signal w162 : unsigned(12 downto 0);
    signal w163 : unsigned(12 downto 0);
    signal w164 : unsigned(7 downto 0);
    signal n_q1 : unsigned(13 downto 0) := (others => '0');
    signal w165 : unsigned(13 downto 0);
    signal w166 : unsigned(13 downto 0);
    signal n_q1_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_q1_d2 : unsigned(13 downto 0) := (others => '0');
    signal n_s34 : unsigned(10 downto 0) := (others => '0');
    signal w167 : unsigned(10 downto 0);
    signal n_s12 : unsigned(11 downto 0) := (others => '0');
    signal w168 : unsigned(11 downto 0);
    signal n_c34 : unsigned(8 downto 0) := (others => '0');
    signal w169 : unsigned(8 downto 0);
    signal n_zz : unsigned(12 downto 0) := (others => '0');
    signal w170 : unsigned(12 downto 0);
    signal n_g : unsigned(23 downto 0) := (others => '0');
    signal r_g : unsigned(23 downto 0) := (others => '0');
    signal r_g_l : std_logic := '0';
    signal n_me : unsigned(9 downto 0) := (others => '0');
    signal w171 : unsigned(9 downto 0);
    signal n_dx_0 : unsigned(14 downto 0) := (others => '0');
    signal w172 : unsigned(11 downto 0);
    signal w173 : unsigned(8 downto 0);
    signal w174 : unsigned(3 downto 0);
    signal w175 : unsigned(14 downto 0);
    signal n_dx_1 : unsigned(14 downto 0) := (others => '0');
    signal w176 : unsigned(3 downto 0);
    signal w177 : unsigned(14 downto 0);
    signal n_dx_2 : unsigned(11 downto 0) := (others => '0');
    signal w178 : unsigned(0 downto 0);
    signal w179 : unsigned(11 downto 0);
    signal n_dx_2_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_mi_0 : unsigned(12 downto 0) := (others => '0');
    signal w180 : unsigned(8 downto 0);
    signal w181 : unsigned(7 downto 0);
    signal w182 : unsigned(3 downto 0);
    signal w183 : unsigned(12 downto 0);
    signal n_mi_1 : unsigned(12 downto 0) := (others => '0');
    signal w184 : unsigned(3 downto 0);
    signal w185 : unsigned(12 downto 0);
    signal n_q2_0 : unsigned(12 downto 0) := (others => '0');
    signal w186 : unsigned(9 downto 0);
    signal w187 : unsigned(7 downto 0);
    signal w188 : unsigned(3 downto 0);
    signal w189 : unsigned(12 downto 0);
    signal n_q2_1 : unsigned(12 downto 0) := (others => '0');
    signal w190 : unsigned(3 downto 0);
    signal w191 : unsigned(12 downto 0);
    signal n_dx_s52 : unsigned(19 downto 0) := (others => '0');
    signal w192 : unsigned(18 downto 0);
    signal w193 : unsigned(19 downto 0);
    signal n_mi : unsigned(16 downto 0) := (others => '0');
    signal w194 : unsigned(16 downto 0);
    signal w195 : unsigned(16 downto 0);
    signal n_xoxxx : unsigned(1 downto 0) := (others => '0');
    signal n_q2 : unsigned(10 downto 0) := (others => '0');
    signal w196 : unsigned(16 downto 0);
    signal w197 : unsigned(16 downto 0);
    signal w198 : unsigned(10 downto 0);
    signal n_dx : unsigned(12 downto 0) := (others => '0');
    signal w199 : unsigned(19 downto 0);
    signal w200 : unsigned(20 downto 0);
    signal w201 : unsigned(12 downto 0);
    signal n_dx_d1 : unsigned(12 downto 0) := (others => '0');
    signal n_dx_d2 : unsigned(12 downto 0) := (others => '0');
    signal n_li : unsigned(7 downto 0) := (others => '0');
    signal w202 : unsigned(11 downto 0);
    signal w203 : unsigned(0 downto 0);
    signal w204 : unsigned(0 downto 0);
    signal w205 : unsigned(1 downto 0);
    signal w206 : unsigned(11 downto 0);
    signal w207 : unsigned(9 downto 0);
    signal w208 : unsigned(0 downto 0);
    signal w209 : unsigned(7 downto 0);
    signal n_li_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_li_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_li_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_li_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_li_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_li_d6 : unsigned(7 downto 0) := (others => '0');
    signal n_li_d7 : unsigned(7 downto 0) := (others => '0');
    signal n_li_d8 : unsigned(7 downto 0) := (others => '0');
    signal n_li_d9 : unsigned(7 downto 0) := (others => '0');
    signal n_li_d10 : unsigned(7 downto 0) := (others => '0');
    signal n_q3 : unsigned(9 downto 0) := (others => '0');
    signal w210 : unsigned(0 downto 0);
    signal w211 : unsigned(10 downto 0);
    signal w212 : unsigned(9 downto 0);
    signal n_dy_0 : unsigned(12 downto 0) := (others => '0');
    signal w213 : unsigned(11 downto 0);
    signal w214 : unsigned(10 downto 0);
    signal w215 : unsigned(0 downto 0);
    signal w216 : unsigned(8 downto 0);
    signal w217 : unsigned(3 downto 0);
    signal w218 : unsigned(12 downto 0);
    signal n_dy_1 : unsigned(11 downto 0) := (others => '0');
    signal w219 : unsigned(2 downto 0);
    signal w220 : unsigned(11 downto 0);
    signal n_q4 : unsigned(4 downto 0) := (others => '0');
    signal w221 : unsigned(0 downto 0);
    signal w222 : unsigned(4 downto 0);
    signal w223 : unsigned(0 downto 0);
    signal w224 : unsigned(4 downto 0);
    signal n_dy : unsigned(8 downto 0) := (others => '0');
    signal w225 : unsigned(15 downto 0);
    signal w226 : unsigned(15 downto 0);
    signal w227 : unsigned(8 downto 0);
    signal n_al : unsigned(12 downto 0) := (others => '0');
    signal n_al_a, n_al_b, n_al_j : unsigned(4 downto 0) := (others => '0');
    signal n_al_o : std_logic := '0';
    signal n_al_0 : unsigned(12 downto 0) := (others => '0');
    signal n_q5 : unsigned(3 downto 0) := (others => '0');
    signal w228 : unsigned(3 downto 0);
    signal n_q5_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_q5_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_q5_d3 : unsigned(3 downto 0) := (others => '0');
    signal n_q5_d4 : unsigned(3 downto 0) := (others => '0');
    signal n_q5_d5 : unsigned(3 downto 0) := (others => '0');
    signal n_q5_d6 : unsigned(3 downto 0) := (others => '0');
    signal n_q5_d7 : unsigned(3 downto 0) := (others => '0');
    signal n_q5_d8 : unsigned(3 downto 0) := (others => '0');
    signal n_q5_d9 : unsigned(3 downto 0) := (others => '0');
    signal n_q5_d10 : unsigned(3 downto 0) := (others => '0');
    signal n_c_u : unsigned(13 downto 0) := (others => '0');
    signal w229 : unsigned(13 downto 0);
    signal w230 : unsigned(11 downto 0);
    signal w231 : unsigned(13 downto 0);
    signal n_xox : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d2 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d3 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d4 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d5 : unsigned(1 downto 0) := (others => '0');
    signal n_c_v : unsigned(10 downto 0) := (others => '0');
    signal w232 : unsigned(10 downto 0);
    signal n_c_dc : unsigned(5 downto 0) := (others => '0');
    signal w233 : unsigned(5 downto 0);
    signal w234 : unsigned(3 downto 0);
    signal w235 : unsigned(5 downto 0);
    signal w236 : unsigned(5 downto 0);
    signal w237 : unsigned(5 downto 0);
    signal w238 : unsigned(6 downto 0);
    signal w239 : unsigned(5 downto 0);
    signal n_c_dc_d1 : unsigned(5 downto 0) := (others => '0');
    signal n_c_d : unsigned(14 downto 0) := (others => '0');
    signal w240 : unsigned(12 downto 0);
    signal w241 : unsigned(0 downto 0);
    signal w242 : unsigned(0 downto 0);
    signal w243 : unsigned(13 downto 0);
    signal w244 : unsigned(0 downto 0);
    signal w245 : unsigned(0 downto 0);
    signal w246 : unsigned(15 downto 0);
    signal w247 : unsigned(14 downto 0);
    signal n_c_vv : unsigned(10 downto 0) := (others => '0');
    signal w248 : unsigned(9 downto 0);
    signal w249 : unsigned(1 downto 0);
    signal w250 : unsigned(0 downto 0);
    signal w251 : unsigned(0 downto 0);
    signal w252 : unsigned(3 downto 0);
    signal w253 : unsigned(2 downto 0);
    signal w254 : unsigned(0 downto 0);
    signal w255 : unsigned(2 downto 0);
    signal w256 : unsigned(0 downto 0);
    signal w257 : unsigned(11 downto 0);
    signal w258 : unsigned(10 downto 0);
    signal n_tx : unsigned(3 downto 0) := (others => '0');
    signal w259 : unsigned(3 downto 0);
    signal w260 : unsigned(0 downto 0);
    signal w261 : unsigned(0 downto 0);
    signal w262 : unsigned(0 downto 0);
    signal w263 : unsigned(0 downto 0);
    signal w264 : unsigned(3 downto 0);
    signal w265 : unsigned(3 downto 0);
    signal n_tx_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_tx_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_tx_d3 : unsigned(3 downto 0) := (others => '0');
    signal n_tx_d4 : unsigned(3 downto 0) := (others => '0');
    signal n_tx_d5 : unsigned(3 downto 0) := (others => '0');
    signal n_tx_d6 : unsigned(3 downto 0) := (others => '0');
    signal n_tx_d7 : unsigned(3 downto 0) := (others => '0');
    signal n_tx_d8 : unsigned(3 downto 0) := (others => '0');
    signal n_xoxx : unsigned(1 downto 0) := (others => '0');
    signal n_c_r : unsigned(12 downto 0) := (others => '0');
    signal w266 : unsigned(12 downto 0);
    signal w267 : unsigned(13 downto 0);
    signal w268 : unsigned(0 downto 0);
    signal w269 : unsigned(0 downto 0);
    signal w270 : unsigned(13 downto 0);
    signal w271 : unsigned(0 downto 0);
    signal w272 : unsigned(0 downto 0);
    signal w273 : unsigned(15 downto 0);
    signal w274 : unsigned(14 downto 0);
    signal w275 : unsigned(12 downto 0);
    signal n_c_ye : unsigned(4 downto 0) := (others => '0');
    signal w276 : unsigned(9 downto 0);
    signal w277 : unsigned(5 downto 0);
    signal w278 : unsigned(4 downto 0);
    signal w279 : unsigned(0 downto 0);
    signal w280 : unsigned(5 downto 0);
    signal w281 : unsigned(4 downto 0);
    signal n_c_yo : unsigned(4 downto 0) := (others => '0');
    signal w282 : unsigned(4 downto 0);
    signal n_c_yf : unsigned(4 downto 0) := (others => '0');
    signal w283 : unsigned(3 downto 0);
    signal w284 : unsigned(0 downto 0);
    signal w285 : unsigned(3 downto 0);
    signal w286 : unsigned(0 downto 0);
    signal w287 : unsigned(4 downto 0);
    signal n_c_yf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_yf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_yf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_yf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_yf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_yf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_yf_d7 : unsigned(4 downto 0) := (others => '0');
    signal n_c_cv : unsigned(10 downto 0) := (others => '0');
    signal w288 : unsigned(10 downto 0);
    signal n_c_xe : unsigned(7 downto 0) := (others => '0');
    signal w289 : unsigned(8 downto 0);
    signal w290 : unsigned(7 downto 0);
    signal w291 : unsigned(0 downto 0);
    signal w292 : unsigned(8 downto 0);
    signal w293 : unsigned(7 downto 0);
    signal n_c_xo : unsigned(7 downto 0) := (others => '0');
    signal w294 : unsigned(7 downto 0);
    signal n_c_xf : unsigned(4 downto 0) := (others => '0');
    signal w295 : unsigned(3 downto 0);
    signal w296 : unsigned(0 downto 0);
    signal w297 : unsigned(3 downto 0);
    signal w298 : unsigned(0 downto 0);
    signal w299 : unsigned(4 downto 0);
    signal n_c_xf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_xf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_xf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_cu : unsigned(10 downto 0) := (others => '0');
    signal w300 : unsigned(9 downto 0);
    signal w301 : unsigned(0 downto 0);
    signal w302 : unsigned(0 downto 0);
    signal w303 : unsigned(0 downto 0);
    signal w304 : unsigned(0 downto 0);
    signal w305 : unsigned(3 downto 0);
    signal w306 : unsigned(10 downto 0);
    signal n_c_ze : unsigned(3 downto 0) := (others => '0');
    signal w307 : unsigned(3 downto 0);
    signal w308 : unsigned(0 downto 0);
    signal w309 : unsigned(4 downto 0);
    signal w310 : unsigned(3 downto 0);
    signal n_c_zo : unsigned(3 downto 0) := (others => '0');
    signal w311 : unsigned(3 downto 0);
    signal w312 : unsigned(0 downto 0);
    signal w313 : unsigned(4 downto 0);
    signal w314 : unsigned(3 downto 0);
    signal n_c_cw : unsigned(10 downto 0) := (others => '0');
    signal w315 : unsigned(9 downto 0);
    signal w316 : unsigned(1 downto 0);
    signal w317 : unsigned(0 downto 0);
    signal w318 : unsigned(3 downto 0);
    signal w319 : unsigned(2 downto 0);
    signal w320 : unsigned(11 downto 0);
    signal w321 : unsigned(10 downto 0);
    signal n_c_pe : unsigned(4 downto 0) := (others => '0');
    signal w322 : unsigned(5 downto 0);
    signal w323 : unsigned(4 downto 0);
    signal w324 : unsigned(0 downto 0);
    signal w325 : unsigned(5 downto 0);
    signal w326 : unsigned(4 downto 0);
    signal n_c_po : unsigned(4 downto 0) := (others => '0');
    signal w327 : unsigned(4 downto 0);
    signal n_c_pf : unsigned(4 downto 0) := (others => '0');
    signal w328 : unsigned(3 downto 0);
    signal w329 : unsigned(0 downto 0);
    signal w330 : unsigned(3 downto 0);
    signal w331 : unsigned(0 downto 0);
    signal w332 : unsigned(4 downto 0);
    signal n_c_pf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qe : unsigned(3 downto 0) := (others => '0');
    signal w333 : unsigned(8 downto 0);
    signal w334 : unsigned(4 downto 0);
    signal w335 : unsigned(3 downto 0);
    signal w336 : unsigned(0 downto 0);
    signal w337 : unsigned(4 downto 0);
    signal w338 : unsigned(3 downto 0);
    signal n_c_qo : unsigned(3 downto 0) := (others => '0');
    signal w339 : unsigned(3 downto 0);
    signal n_c_qf : unsigned(4 downto 0) := (others => '0');
    signal w340 : unsigned(3 downto 0);
    signal w341 : unsigned(0 downto 0);
    signal w342 : unsigned(3 downto 0);
    signal w343 : unsigned(0 downto 0);
    signal w344 : unsigned(4 downto 0);
    signal n_c_qf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_st00 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st01 : unsigned(3 downto 0) := (others => '0');
    signal n_st10 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st11 : unsigned(3 downto 0) := (others => '0');
    signal n_l_yd0 : unsigned(4 downto 0) := (others => '0');
    signal w345 : unsigned(4 downto 0);
    signal n_l_yd1 : unsigned(4 downto 0) := (others => '0');
    signal w346 : unsigned(4 downto 0);
    signal n_sc00 : unsigned(3 downto 0) := (others => '0');
    signal w347 : unsigned(0 downto 0);
    signal n_sc00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc01 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc11 : unsigned(3 downto 0) := (others => '0');
    signal n_l_ym0 : unsigned(8 downto 0) := (others => '0');
    signal w348 : unsigned(9 downto 0);
    signal w349 : unsigned(8 downto 0);
    signal n_l_ym1 : unsigned(8 downto 0) := (others => '0');
    signal w350 : unsigned(9 downto 0);
    signal w351 : unsigned(8 downto 0);
    signal n_l_cd0 : unsigned(4 downto 0) := (others => '0');
    signal w352 : unsigned(4 downto 0);
    signal n_l_cd1 : unsigned(4 downto 0) := (others => '0');
    signal w353 : unsigned(4 downto 0);
    signal n_l_yh0 : unsigned(7 downto 0) := (others => '0');
    signal w354 : unsigned(7 downto 0);
    signal w355 : unsigned(9 downto 0);
    signal w356 : unsigned(7 downto 0);
    signal n_l_yh0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh1 : unsigned(7 downto 0) := (others => '0');
    signal w357 : unsigned(7 downto 0);
    signal w358 : unsigned(9 downto 0);
    signal w359 : unsigned(7 downto 0);
    signal n_l_cm0 : unsigned(8 downto 0) := (others => '0');
    signal w360 : unsigned(9 downto 0);
    signal w361 : unsigned(8 downto 0);
    signal n_l_cm1 : unsigned(8 downto 0) := (others => '0');
    signal w362 : unsigned(9 downto 0);
    signal w363 : unsigned(8 downto 0);
    signal n_l_ye : unsigned(8 downto 0) := (others => '0');
    signal w364 : unsigned(8 downto 0);
    signal n_l_ch0 : unsigned(7 downto 0) := (others => '0');
    signal w365 : unsigned(7 downto 0);
    signal w366 : unsigned(9 downto 0);
    signal w367 : unsigned(7 downto 0);
    signal n_l_ch0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch1 : unsigned(7 downto 0) := (others => '0');
    signal w368 : unsigned(7 downto 0);
    signal w369 : unsigned(9 downto 0);
    signal w370 : unsigned(7 downto 0);
    signal n_lt : unsigned(15 downto 0) := (others => '0');
    type t_lt is array (0 to 255) of std_logic_vector(15 downto 0);
    signal r_lt : t_lt := (others => (others => '0'));
    attribute no_rw_check of r_lt : signal is true;
    signal q_lt : unsigned(15 downto 0) := (others => '0');
    signal a_lt : unsigned(7 downto 0) := (others => '0');
    signal w371 : unsigned(0 downto 0);
    signal w372 : unsigned(0 downto 0);
    signal w373 : unsigned(6 downto 0);
    signal w374 : unsigned(7 downto 0);
    signal n_lt_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_l_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w375 : unsigned(2 downto 0);
    signal w376 : unsigned(11 downto 0);
    signal n_l_yg_1 : unsigned(10 downto 0) := (others => '0');
    signal w377 : unsigned(1 downto 0);
    signal w378 : unsigned(10 downto 0);
    signal n_l_ce : unsigned(8 downto 0) := (others => '0');
    signal w379 : unsigned(8 downto 0);
    signal n_gl_0 : unsigned(11 downto 0) := (others => '0');
    signal w380 : unsigned(7 downto 0);
    signal w381 : unsigned(11 downto 0);
    signal n_gl_0_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_gl_0_d2 : unsigned(11 downto 0) := (others => '0');
    signal n_gl_0_d3 : unsigned(11 downto 0) := (others => '0');
    signal n_gl_0_d4 : unsigned(11 downto 0) := (others => '0');
    signal n_th : unsigned(5 downto 0) := (others => '0');
    signal w382 : unsigned(5 downto 0);
    signal n_l_yg : unsigned(8 downto 0) := (others => '0');
    signal w383 : unsigned(13 downto 0);
    signal w384 : unsigned(13 downto 0);
    signal w385 : unsigned(8 downto 0);
    signal n_l_cg_0 : unsigned(11 downto 0) := (others => '0');
    signal w386 : unsigned(2 downto 0);
    signal w387 : unsigned(11 downto 0);
    signal n_l_cg_1 : unsigned(10 downto 0) := (others => '0');
    signal w388 : unsigned(1 downto 0);
    signal w389 : unsigned(10 downto 0);
    signal n_tw : unsigned(5 downto 0) := (others => '0');
    signal w390 : unsigned(0 downto 0);
    signal w391 : unsigned(5 downto 0);
    signal n_gt : unsigned(8 downto 0) := (others => '0');
    signal w392 : unsigned(7 downto 0);
    signal w393 : unsigned(7 downto 0);
    signal w394 : unsigned(6 downto 0);
    signal w395 : unsigned(8 downto 0);
    signal n_l_y : unsigned(7 downto 0) := (others => '0');
    signal w396 : unsigned(9 downto 0);
    signal w397 : unsigned(7 downto 0);
    signal n_l_cg : unsigned(8 downto 0) := (others => '0');
    signal w398 : unsigned(13 downto 0);
    signal w399 : unsigned(13 downto 0);
    signal w400 : unsigned(8 downto 0);
    signal n_gn : unsigned(7 downto 0) := (others => '0');
    signal w401 : unsigned(9 downto 0);
    signal w402 : unsigned(7 downto 0);
    signal n_gn_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_c : unsigned(7 downto 0) := (others => '0');
    signal w403 : unsigned(9 downto 0);
    signal w404 : unsigned(7 downto 0);
    signal n_sh_y_0 : unsigned(11 downto 0) := (others => '0');
    signal w405 : unsigned(3 downto 0);
    signal w406 : unsigned(11 downto 0);
    signal n_sh_y_1 : unsigned(11 downto 0) := (others => '0');
    signal w407 : unsigned(3 downto 0);
    signal w408 : unsigned(11 downto 0);
    signal n_sh_y : unsigned(8 downto 0) := (others => '0');
    signal w409 : unsigned(15 downto 0);
    signal w410 : unsigned(15 downto 0);
    signal w411 : unsigned(8 downto 0);
    signal n_sh_c_0 : unsigned(11 downto 0) := (others => '0');
    signal w412 : unsigned(5 downto 0);
    signal w413 : unsigned(3 downto 0);
    signal w414 : unsigned(11 downto 0);
    signal n_sh_c_1 : unsigned(9 downto 0) := (others => '0');
    signal w415 : unsigned(1 downto 0);
    signal w416 : unsigned(9 downto 0);
    signal n_ys : unsigned(7 downto 0) := (others => '0');
    signal w417 : unsigned(0 downto 0);
    signal w418 : unsigned(7 downto 0);
    signal w419 : unsigned(9 downto 0);
    signal w420 : unsigned(1 downto 0);
    signal w421 : unsigned(0 downto 0);
    signal w422 : unsigned(7 downto 0);
    signal n_ys_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_ys_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_ys_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_ys_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_ys_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_c : unsigned(7 downto 0) := (others => '0');
    signal w423 : unsigned(13 downto 0);
    signal w424 : unsigned(13 downto 0);
    signal w425 : unsigned(7 downto 0);
    signal n_sh_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_xoxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_tn : unsigned(5 downto 0) := (others => '0');
    signal w426 : unsigned(0 downto 0);
    signal w427 : unsigned(9 downto 0);
    signal w428 : unsigned(10 downto 0);
    signal w429 : unsigned(4 downto 0);
    signal w430 : unsigned(5 downto 0);
    signal w431 : unsigned(0 downto 0);
    signal w432 : unsigned(3 downto 0);
    signal w433 : unsigned(5 downto 0);
    signal n_ks : unsigned(7 downto 0) := (others => '0');
    signal w434 : unsigned(0 downto 0);
    signal w435 : unsigned(5 downto 0);
    signal w436 : unsigned(8 downto 0);
    signal w437 : unsigned(0 downto 0);
    signal w438 : unsigned(7 downto 0);
    signal n_ks_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_ks_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_ks_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_ks_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_z_a : unsigned(8 downto 0) := (others => '0');
    signal w439 : unsigned(8 downto 0);
    signal n_z_ca : unsigned(8 downto 0) := (others => '0');
    signal w440 : unsigned(8 downto 0);
    signal n_z_s : unsigned(9 downto 0) := (others => '0');
    signal w441 : unsigned(8 downto 0);
    signal w442 : unsigned(9 downto 0);
    signal n_z_c : unsigned(7 downto 0) := (others => '0');
    signal w443 : unsigned(8 downto 0);
    signal w444 : unsigned(9 downto 0);
    signal w445 : unsigned(7 downto 0);
    signal n_z_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_3 : unsigned(11 downto 0) := (others => '0');
    signal w446 : unsigned(10 downto 0);
    signal w447 : unsigned(11 downto 0);
    signal n_z_0 : unsigned(8 downto 0) := (others => '0');
    signal w448 : unsigned(8 downto 0);
    signal n_xoxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_oy : unsigned(9 downto 0) := (others => '0');
    signal w449 : unsigned(12 downto 0);
    signal w450 : unsigned(12 downto 0);
    signal w451 : unsigned(9 downto 0);
    signal w452 : unsigned(12 downto 0);
    signal w453 : unsigned(9 downto 0);
    signal w454 : unsigned(0 downto 0);
    signal w455 : unsigned(6 downto 0);
    signal w456 : unsigned(9 downto 0);
    signal n_ou : unsigned(9 downto 0) := (others => '0');
    signal w457 : unsigned(0 downto 0);
    signal w458 : unsigned(7 downto 0);
    signal w459 : unsigned(0 downto 0);
    signal w460 : unsigned(0 downto 0);
    signal w461 : unsigned(6 downto 0);
    signal w462 : unsigned(0 downto 0);
    signal w463 : unsigned(0 downto 0);
    signal w464 : unsigned(9 downto 0);
    signal w465 : unsigned(9 downto 0);
    signal w466 : unsigned(9 downto 0);
    signal n_ov : unsigned(9 downto 0) := (others => '0');
    signal w467 : unsigned(7 downto 0);
    signal w468 : unsigned(0 downto 0);
    signal w469 : unsigned(0 downto 0);
    signal w470 : unsigned(6 downto 0);
    signal w471 : unsigned(0 downto 0);
    signal w472 : unsigned(0 downto 0);
    signal w473 : unsigned(9 downto 0);
    signal w474 : unsigned(9 downto 0);
    signal w475 : unsigned(9 downto 0);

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
    o_a_0 <= c_ow and c_ir(4) and c_ir(0);
    o_a_s <= c_ow and c_ir(3) and c_ir(2);
    o_h_0 <= c_ow and c_ir(4) and c_ir(1);
    o_h_s <= c_ow and c_ir(5) and c_ir(0);
    o_c_0 <= c_ow and c_ir(4) and c_ir(2);
    o_c_s <= c_ow and c_ir(5) and c_ir(1);
    o_wcr <= c_ow and c_ir(6) and c_ir(0);
    o_wsm <= c_ow and c_ir(4) and c_ir(3);
    o_g_0 <= c_ow and c_ir(5) and c_ir(2);
    o_g_s <= c_ow and c_ir(6) and c_ir(1);
    o_ky <= c_ow and c_ir(7) and c_ir(0);
    o_vb <= c_ow and c_ir(5) and c_ir(3);
    o_bl <= c_ow and c_ir(6) and c_ir(2);
    o_vc <= c_ow and c_ir(7) and c_ir(1);
    o_rcr <= c_ow and c_ir(8) and c_ir(0);
    o_rsm <= c_ow and c_ir(5) and c_ir(4);
    o_lt_a <= c_ow and c_ir(6) and c_ir(3);
    o_lt_d <= c_ow and c_ir(7) and c_ir(2);
    o_kq <= c_ow and c_ir(8) and c_ir(1);
    o_pk <= c_ow and c_ir(6) and c_ir(4);

    ---------------------------------------------------------------------------
    -- The stored picture. Brightness: the mean of 4 pixels (720p, SD: 2) and of the lines of a row (each line counts as much as all before it), sharpened along the row and
    -- dithered to 4 bits. It is written on the row's last line, into the place of the row 30 before
    ---------------------------------------------------------------------------
    s_sdv(0) <= s_sd;
    s_mdv(0) <= s_md;
    s_k12(0) <= '1' when s_cls = 0 or s_cls = 2 else '0';
    s_rw     <= to_unsigned(1436, 11) when s_sd = '1' else to_unsigned(1916, 11);
    s_rw4    <= to_unsigned(1440, 11) when s_sd = '1' else to_unsigned(1920, 11);
    with s_cls select w_lh <= "10" when "000", "00" when "100" | "110", "01" when others;
    with s_cls select w_ch <= "1011" when "000" | "010", "0111" when "011" | "100", "1000" when others;
    w_av  <= p_av(C_TW);
    w_in  <= "100" when s_sd = '1' else "011" when s_md = '1' else "010";    -- a pixel in half units; a point has 8
    w_pn  <= ('0' & w_ph) + w_in;
    w_end <= w_av and w_pn(3);                                              -- the last pixel of a point
    w_ys  <= w_sy + n_x_wy;
    w_l0  <= '1' when w_ln = 0 else '0';
    w_ll  <= '1' when w_ln = w_lh else '0';
    w_mn  <= ('0' & k_y) + k_y when w_l0 = '1' else ('0' & unsigned(w_lq)) + k_y;

    p_wr : process(clk)
        variable v_s : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            w_avq <= w_av;
            if w_av = '1' then w_ph <= w_pn(2 downto 0); else w_ph <= (others => '0'); end if;
            if w_av = '0' or w_end = '1' then
                w_sy <= (others => '0');
            elsif s_md = '0' or w_ph(2 downto 1) /= 0 then                  -- (720p: the last two pixels of a point of three)
                w_sy <= w_ys;
            end if;
            if w_end = '1' then
                if s_sd = '1' or s_md = '1' then k_y <= w_ys(8 downto 1); else k_y <= w_ys(9 downto 2); end if;
            end if;
            -- a point is complete; one more after the line's last
            w_e(0) <= w_end or (p_av(C_TW + 3) and not p_av(C_TW + 2));
            w_e(1 to 5) <= w_e(0 to 4);
            if w_e(1) = '1' then
                w_c0 <= w_mn(8 downto 1);
                if w_cb = 0 then w_c1 <= w_mn(8 downto 1); else w_c1 <= w_c0; end if;
                w_c2 <= w_c1;
            end if;
            w_lr <= ('0' & w_c0) + w_c2;
            w_so <= signed("0" & w_c1 & "0") - signed("00" & w_lr(8 downto 1));
            v_s  := resize(w_so, 11) + signed'("0000000" & (w_ck(0) xor w_ro(0)) & w_ro(0) & "10");
            if v_s(10) = '1' then st_wd <= "0000";
            elsif v_s(9 downto 8) /= 0 then st_wd <= "1111";
            else st_wd <= unsigned(v_s(7 downto 4)); end if;
            st_we <= (others => '0');
            st_we(to_integer(unsigned'(w_ro(0) & w_ck(0)))) <= w_e(4) and w_ll;
            if w_av = '1' and w_avq = '0' then
                w_ca <= (others => '0');
                w_cb <= (others => '0');
                w_ck <= (others => '0');
            else
                if w_e(0) = '1' then w_ca <= w_ca + 1; end if;
                if w_e(2) = '1' then w_cb <= w_cb + 1; end if;
                if w_e(5) = '1' then w_ck <= w_ck + 1; end if;
            end if;

            -- down
            if s_fld = '1' then
                w_f <= '1';
            elsif w_av = '1' and w_avq = '0' then
                w_f <= '0';
                if w_f = '1' then
                    w_ln <= (others => '0');
                    w_ro <= (others => '0');
                    w_cn <= (others => '0');
                    w_cr <= (others => '0');
                elsif w_ll = '0' then
                    w_ln <= w_ln + 1;
                else
                    w_ln <= (others => '0');
                    if w_ro = 31 then w_ro <= "00010"; else w_ro <= w_ro + 1; end if;
                    if w_cn = w_ch then
                        w_cn <= (others => '0');
                        w_cr <= w_cr + 1;
                    else
                        w_cn <= w_cn + 1;
                    end if;
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Colour: the first 16 pixels of a column, on the first lines of the first eight rows; 16 steps of 32 (of 1024), dithered
    ---------------------------------------------------------------------------
    w_go  <= w_av when (w_px1 = '1' and w_c8 = 0 and w_odd = '0') or w_arm = '1' else '0';
    w_ix  <= "00000" when w_go = '1' else w_cp;                              -- the pixel's number in the column (16: outside)
    w_on  <= w_av and not w_ix(4);
    w_wwe <= (w_s1 or w_s2) and w_l0 and not w_cn(3);
    w_n4  <= "0111" when w_vc > 63 else "1000" when w_vc < -64 else unsigned(w_vc(6 downto 3));

    p_wc : process(clk)
    begin
        if rising_edge(clk) then
            if w_av = '0' then
                w_odd <= '0';
                w_px1 <= '1';
                w_c8  <= (others => '0');
                w_arm <= '0';
                w_cp  <= "10000";
            else
                w_odd <= not w_odd;
                w_px1 <= w_end;
                if w_end = '1' then w_c8 <= w_c8 + 1; end if;
                if w_px1 = '1' and w_c8 = 0 then w_arm <= w_odd; else w_arm <= '0'; end if;      -- (Cr first: a column starts with an even pixel)
                if w_ix(4) = '0' then w_cp <= w_ix + 1; end if;
            end if;
            -- the two sums take turns
            if w_on = '1' then w_sb <= w_sa + signed(n_x_wc); end if;
            if w_on = '0' or w_go = '1' or w_ix(3 downto 0) = 15 then w_sa <= (others => '0'); else w_sa <= w_sb; end if;
            if w_cn = 0 then w_rq <= (others => '0'); else w_rq <= signed(w_q(13 downto 0)); end if;
            w_wd <= w_rq + w_sb;
            if w_on = '1' and w_ix(3 downto 0) = 15 then w_s1 <= '1'; else w_s1 <= '0'; end if;
            w_s2 <= w_s1;
            w_s3 <= w_s2;
            if w_av = '1' and w_avq = '0' then
                w_ra <= (others => '0');
                w_wa <= (others => '0');
                w_sk <= (others => '0');
            else
                if w_on = '1' and (w_ix(3 downto 0) = 13 or w_ix(3 downto 0) = 14) then w_ra <= w_ra + 1; end if;
                if w_s1 = '1' or w_s2 = '1' then w_wa <= w_wa + 1; end if;
                if w_sw = '1' then w_sk <= w_sk + 1; end if;
            end if;
            -- a colour row is complete
            w_vc <= resize(w_wd(13 downto 6), 9) + signed'("000000" & (w_sk(0) xor w_cr(0)) & w_cr(0) & '1');
            w_v4 <= w_n4;
            if w_s3 = '1' then sc_wd <= w_v4 & w_n4; end if;
            w_sw <= '0';
            if w_s3 = '1' or (w_sw = '1' and w_sk = 0) or (p_av(C_TW + 8) = '1' and p_av(C_TW + 7) = '0') then w_sw <= '1'; end if;
        end if;
    end process;

    p_we : process(w_sw, w_l0, w_cn, w_cr, w_sk)
    begin
        sc_we <= (others => '0');
        if w_cn = 7 and w_l0 = '1' then sc_we(to_integer(unsigned'(w_cr(0) & w_sk(0)))) <= w_sw; end if;
    end process;

    p_st : process(clk)
        variable v_s : unsigned(11 downto 0);
        variable v_c : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            if w_e(2) = '1' then r_wl(to_integer(w_cb)) <= std_logic_vector(w_c0); end if;
            w_lq <= r_wl(to_integer(w_ca));
            if w_wwe = '1' then r_wc(to_integer('0' & w_wa)) <= "00" & std_logic_vector(w_wd); end if;
            w_q <= r_wc(to_integer('0' & w_ra));
            v_s := w_ro(4 downto 1) & w_ck(8 downto 1);
            if st_we(0) = '1' then r_s00(to_integer(v_s)) <= std_logic_vector(st_wd); end if;
            if st_we(1) = '1' then r_s01(to_integer(v_s)) <= std_logic_vector(st_wd); end if;
            if st_we(2) = '1' then r_s10(to_integer(v_s)) <= std_logic_vector(st_wd); end if;
            if st_we(3) = '1' then r_s11(to_integer(v_s)) <= std_logic_vector(st_wd); end if;
            q_s00 <= r_s00(to_integer(a_sr0 & a_sc0));
            q_s01 <= r_s01(to_integer(a_sr0 & a_sc1));
            q_s10 <= r_s10(to_integer(a_sr1 & a_sc0));
            q_s11 <= r_s11(to_integer(a_sr1 & a_sc1));
            v_c := w_cr(4 downto 1) & w_sk(5 downto 1);
            if sc_we(0) = '1' then r_c00(to_integer(v_c)) <= std_logic_vector(sc_wd); end if;
            if sc_we(1) = '1' then r_c01(to_integer(v_c)) <= std_logic_vector(sc_wd); end if;
            if sc_we(2) = '1' then r_c10(to_integer(v_c)) <= std_logic_vector(sc_wd); end if;
            if sc_we(3) = '1' then r_c11(to_integer(v_c)) <= std_logic_vector(sc_wd); end if;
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
            if a_cr0 = w_cr(4 downto 1) then v_r0 := '1'; end if;
            if a_cr1 = w_cr(4 downto 1) then v_r1 := '1'; end if;
            if a_cc0 = w_sk(5 downto 1) then v_c0 := '1'; end if;
            if a_cc1 = w_sk(5 downto 1) then v_c1 := '1'; end if;
            h_c <= (sc_we(3) and v_r1 and v_c1) & (sc_we(2) and v_r1 and v_c0) & (sc_we(1) and v_r0 and v_c1) & (sc_we(0) and v_r0 and v_c0);
        end if;
    end process;

    s_s8(0) <= registers_in(6)(1) when rising_edge(clk);
    s_s9(0) <= registers_in(6)(2) when rising_edge(clk);
    s_s10(0) <= registers_in(6)(3) when rising_edge(clk);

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
    w66 <= n_h(19 downto 14);
    w67 <= n_h(20 downto 20);
    w68 <= not w67;
    w69 <= w66 xor (5 downto 0 => w68(0));
    w70 <= f_zx(n_s_y_d3, 10) + f_sx(n_x_ty, 10);
    w71 <= w70(7 downto 0);
    w72 <= f_sx(n_s_c_d3, 9) + n_x_tc;
    w73 <= w72(7 downto 0);
    w74 <= f_sqr(n_h1, 0, 3, 11);
    w75 <= f_sqr(n_h1, 4, 5, 4);
    w76 <= n_h2_1 & "00000000";
    w77 <= f_zx(n_h2_0, 12) + w76;
    w78 <= "111110";
    w79 <= n_h2(11 downto 6);
    w80 <= f_zx(w78, 7) - f_zx(w79, 7);
    w81 <= n_c(21 downto 14);
    w82 <= f_zx(w81, 9);
    w83 <= n_h3(5 downto 0);
    w84 <= f_zx(w83, 8);
    w85 <= n_h_d4(21 downto 21);
    w86 <= w84 xor (7 downto 0 => w85(0));
    w87 <= n_h_d4(21 downto 21);
    w88 <= (w82 & "1") + (f_zx(w86, 9) & w87);
    w89 <= w88(9 downto 1);
    w90 <= w89(7 downto 0);
    w91 <= n_a(20 downto 13);
    w92 <= "1000000";
    w93 <= "10011000";
    w94 <= f_zx(w92, 8) when s_s10(0) = '1' else w93;
    w95 <= f_zx(w91, 9) + f_zx(w94, 9);
    w96 <= w95(7 downto 0);
    w97 <= n_h_d4(20 downto 13);
    w98 <= w97 when g_wvh = '1' else n_c2;
    w99 <= n_a(13 downto 11);
    w100 <= n_xo(0 downto 0);
    w101 <= not w100;
    w102 <= (0 => p_av(9));
    w103 <= not w102;
    w104 <= w101 or w103;
    w105 <= w99 when w104(0) = '1' else n_de;
    w106 <= n_a(21 downto 14);
    w107 <= w106 when g_wva = '1' else n_a2;
    w108 <= n_wva_a(6 downto 0);
    w109 <= f_row(w108, '1', n_de_d1, '0', 10);
    w110 <= n_wvh_a_d1(15 downto 7);
    w111 <= w110(8 downto 1);
    w112 <= p_wcr(3 downto 0);
    w113 <= f_row(w111, '1', w112, '0', 12);
    w114 <= p_wcr(5 downto 4);
    w115 <= f_row(w111, '1', w114, '0', 10);
    w116 <= n_wvh_b(15 downto 7);
    w117 <= w116(8 downto 1);
    w118 <= p_wsm(3 downto 0);
    w119 <= f_row(w117, '1', w118, '0', 12);
    w120 <= p_wsm(5 downto 4);
    w121 <= f_row(w117, '1', w120, '0', 10);
    w122 <= n_wvh_a_d1(6 downto 0);
    w123 <= p_rcr(3 downto 0);
    w124 <= f_row(w122, '1', w123, '0', 11);
    w125 <= p_rcr(5 downto 4);
    w126 <= f_row(w122, '1', w125, '0', 9);
    w127 <= n_wvh_b(6 downto 0);
    w128 <= p_rsm(3 downto 0);
    w129 <= f_row(w127, '1', w128, '0', 11);
    w130 <= p_rsm(5 downto 4);
    w131 <= f_row(w127, '1', w130, '0', 9);
    w132 <= n_wvh_a_d1(6 downto 0);
    w133 <= p_kq(3 downto 0);
    w134 <= f_row(w132, '1', w133, '0', 11);
    w135 <= p_kq(6 downto 4);
    w136 <= f_row(w132, '1', w135, '1', 10);
    w137 <= n_wva_a_d1(15 downto 7);
    w138 <= w137 & "000000";
    w139 <= f_sx(w138, 16) + f_sx(n_dm_0, 16);
    w140 <= w139(15 downto 4);
    w141 <= n_wva_b(15 downto 7);
    w142 <= w141 & "000";
    w143 <= n_wva_b(15 downto 7);
    w144 <= f_sx(w142, 13) - f_sx(w143, 13);
    w145 <= w144(12 downto 3);
    w146 <= n_m3_1 & "0000";
    w147 <= f_sx(n_m3_0, 14) + w146;
    w148 <= w147(13 downto 4);
    w149 <= n_m4_1 & "0000";
    w150 <= f_sx(n_m4_0, 14) + w149;
    w151 <= w150(13 downto 4);
    w152 <= n_wva_a_d1(6 downto 0);
    w153 <= n_wva_b(6 downto 0);
    w154 <= w153 & "000";
    w155 <= n_wva_b(6 downto 0);
    w156 <= f_sx(w154, 11) - f_sx(w155, 11);
    w157 <= w156(10 downto 4);
    w158 <= f_sx(w152, 8) + f_sx(w157, 8);
    w159 <= n_m5_1 & "0000";
    w160 <= f_sx(n_m5_0, 13) + w159;
    w161 <= w160(12 downto 6);
    w162 <= n_m6_1 & "0000";
    w163 <= f_sx(n_m6_0, 13) + w162;
    w164 <= w163(12 downto 5);
    w165 <= n_q1_1 & "0000";
    w166 <= f_sx(n_q1_0, 14) + w165;
    w167 <= f_sx(n_m3, 11) + f_sx(n_m4, 11);
    w168 <= n_s1 + f_sx(n_s2, 12);
    w169 <= f_sx(n_m5, 9) + f_sx(n_m6, 9);
    w170 <= f_sx(n_s12, 13) + f_sx(n_s34, 13);
    w171 <= f_sx(n_c12_d1, 10) + f_sx(n_c34, 10);
    w172 <= n_zz(12 downto 1);
    w173 <= n_g(23 downto 15);
    w174 <= w173(3 downto 0);
    w175 <= f_row(w172, '1', w174, '0', 15);
    w176 <= w173(7 downto 4);
    w177 <= f_row(w172, '1', w176, '0', 15);
    w178 <= w173(8 downto 8);
    w179 <= f_row(w172, '1', w178, '0', 12);
    w180 <= n_me(8 downto 0);
    w181 <= n_g(23 downto 16);
    w182 <= w181(3 downto 0);
    w183 <= f_row(w180, '1', w182, '0', 13);
    w184 <= w181(7 downto 4);
    w185 <= f_row(w180, '1', w184, '0', 13);
    w186 <= n_q1_d2(13 downto 4);
    w187 <= n_g(23 downto 16);
    w188 <= w187(3 downto 0);
    w189 <= f_row(w186, '1', w188, '0', 13);
    w190 <= w187(7 downto 4);
    w191 <= f_row(w186, '1', w190, '0', 13);
    w192 <= n_dx_1 & "0000";
    w193 <= f_sx(n_dx_0, 20) + f_sx(w192, 20);
    w194 <= n_mi_1 & "0000";
    w195 <= f_sx(n_mi_0, 17) + w194;
    w196 <= n_q2_1 & "0000";
    w197 <= f_sx(n_q2_0, 17) + w196;
    w198 <= w197(16 downto 6);
    w199 <= n_dx_2_d1 & "00000000";
    w200 <= f_sx(n_dx_s52, 21) + f_sx(w199, 21);
    w201 <= w200(20 downto 8);
    w202 <= n_mi(16 downto 5);
    w203 <= n_xoxxx(0 downto 0);
    w204 <= w203 xor s_lp;
    w205 <= w204 & s_lp;
    w206 <= w202 + f_zx(w205, 12);
    w207 <= w206(11 downto 2);
    w208 <= "0" when w207(9 downto 7) = 0 or w207(9 downto 7) = 7 else "1";
    w209 <= f_sx(w207, 8) when w208 = "0" else w207(9) & (6 downto 0 => not w207(9));
    w210 <= n_q2(10 downto 10);
    w211 <= n_q2 xor (10 downto 0 => w210(0));
    w212 <= w211(9 downto 0);
    w213 <= n_dx(11 downto 0);
    w214 <= w213(11 downto 1);
    w215 <= "0" when w214(10 downto 8) = 0 or w214(10 downto 8) = 7 else "1";
    w216 <= f_sx(w214, 9) when w215 = "0" else w214(10) & (7 downto 0 => not w214(10));
    w217 <= p_ky(3 downto 0);
    w218 <= f_row(w216, '1', w217, '0', 13);
    w219 <= p_ky(6 downto 4);
    w220 <= f_row(w216, '1', w219, '0', 12);
    w221 <= "0";
    w222 <= n_q3(9 downto 5);
    w223 <= "0" when w222 = 0 else "1";
    w224 <= (others => '0') when w221(0) = '1' else (others => '1') when w223(0) = '1' else f_zx(n_q3, 5);
    w225 <= n_dy_1 & "0000";
    w226 <= f_sx(n_dy_0, 16) + w225;
    w227 <= w226(15 downto 7);
    with n_q4 select w228 <= "1111" when "00000", "1111" when "00001", "1111" when "00010", "1110" when "00011", "1110" when "00100", "1101" when "00101", "1101" when "00110", "1100" when "00111", "1011" when "01000", "1011" when "01001", "1010" when "01010", "1001" when "01011", "1000" when "01100", "0111" when "01101", "0111" when "01110", "0110" when "01111", "0101" when "10000", "0101" when "10001", "0100" when "10010", "0011" when "10011", "0011" when "10100", "0010" when "10101", "0010" when "10110", "0010" when "10111", "0001" when "11000", "0001" when "11001", "0001" when "11010", "0001" when "11011", "0001" when "11100", "0001" when "11101", "0000" when "11110", "0000" when "11111", (others => '0') when others;
    w229 <= n_al & "0";
    w230 <= n_dx_d2(11 downto 0);
    w231 <= w229 + f_sx(w230, 14);
    w232 <= f_zx(p_vb, 11) + f_sx(n_dy, 11);
    w233 <= n_dy(8 downto 3);
    w234 <= n_dy(8 downto 5);
    w235 <= n_dy(8 downto 3);
    w236 <= f_sx(w234, 6) when s_k12(0) = '1' else w235;
    w237 <= ("0" & w233(4 downto 0)) + ("0" & w236(4 downto 0));
    w238 <= (0 downto 0 => w233(5)) & w237;
    w239 <= w238(6 downto 1);
    w240 <= s_rw & "00";
    w241 <= n_c_u(13 downto 13);
    w242 <= not w241;
    w243 <= n_c_u xor (13 downto 0 => w242(0));
    w244 <= n_c_u(13 downto 13);
    w245 <= not w244;
    w246 <= (f_zx(w240, 15) & "1") + (f_sx(w243, 15) & w245);
    w247 <= w246(15 downto 1);
    w248 <= n_c_v(9 downto 0);
    w249 <= "11";
    w250 <= n_xox(0 downto 0);
    w251 <= w250 xor s_lp;
    w252 <= "1100";
    w253 <= f_zx(w249, 3) when w251(0) = '1' else f_sx(w252, 3);
    w254 <= "0";
    w255 <= w253 when p_bl(0) = '1' else f_zx(w254, 3);
    w256 <= w251 and p_bl;
    w257 <= (f_zx(w248, 11) & "1") + (f_sx(w255, 11) & w256);
    w258 <= w257(11 downto 1);
    w259 <= n_c_u(4 downto 1);
    w260 <= n_c_u(5 downto 5);
    w261 <= w248(5 downto 5);
    w262 <= w260 xor w261;
    w263 <= w262 xor p_pk;
    w264 <= w248(4 downto 1);
    w265 <= w259 when w263(0) = '1' else w264;
    w266 <= s_rw4 & "00";
    w267 <= n_c_d(13 downto 0);
    w268 <= w267(13 downto 13);
    w269 <= not w268;
    w270 <= w267 xor (13 downto 0 => w269(0));
    w271 <= w267(13 downto 13);
    w272 <= not w271;
    w273 <= (f_zx(w266, 15) & "1") + (f_sx(w270, 15) & w272);
    w274 <= w273(15 downto 1);
    w275 <= w274(12 downto 0);
    w276 <= n_c_vv(9 downto 0);
    w277 <= w276(9 downto 4);
    w278 <= w277(5 downto 1);
    w279 <= w277(0 downto 0);
    w280 <= f_zx(w278, 6) + f_zx(w279, 6);
    w281 <= w280(4 downto 0);
    w282 <= w277(5 downto 1);
    w283 <= w276(3 downto 0);
    w284 <= w277(0 downto 0);
    w285 <= w283 xor (3 downto 0 => w284(0));
    w286 <= "1";
    w287 <= w285 & w286;
    w288 <= f_zx(p_vc, 11) + f_sx(n_c_dc_d1, 11);
    w289 <= n_c_r(12 downto 4);
    w290 <= w289(8 downto 1);
    w291 <= w289(0 downto 0);
    w292 <= f_zx(w290, 9) + f_zx(w291, 9);
    w293 <= w292(7 downto 0);
    w294 <= w289(8 downto 1);
    w295 <= n_c_r(3 downto 0);
    w296 <= w289(0 downto 0);
    w297 <= w295 xor (3 downto 0 => w296(0));
    w298 <= "1";
    w299 <= w297 & w298;
    w300 <= n_c_r(12 downto 3);
    w301 <= n_xoxx(1 downto 1);
    w302 <= not s_sdv;
    w303 <= not s_mdv;
    w304 <= "1";
    w305 <= w301 & w302 & w303 & w304;
    w306 <= f_zx(w300, 11) + f_zx(w305, 11);
    w307 <= n_c_ye(3 downto 0);
    w308 <= n_c_ye(4 downto 4);
    w309 <= f_zx(w307, 5) + f_zx(w308, 5);
    w310 <= w309(3 downto 0);
    w311 <= n_c_yo(3 downto 0);
    w312 <= n_c_yo(4 downto 4);
    w313 <= f_zx(w311, 5) + f_zx(w312, 5);
    w314 <= w313(3 downto 0);
    w315 <= n_c_cv(9 downto 0);
    w316 <= "11";
    w317 <= w301 xor s_lp;
    w318 <= "1100";
    w319 <= f_zx(w316, 3) when w317(0) = '1' else f_sx(w318, 3);
    w320 <= (f_zx(w315, 11) & "1") + (f_sx(w319, 11) & w317);
    w321 <= w320(11 downto 1);
    w322 <= n_c_cu(9 downto 4);
    w323 <= w322(5 downto 1);
    w324 <= w322(0 downto 0);
    w325 <= f_zx(w323, 6) + f_zx(w324, 6);
    w326 <= w325(4 downto 0);
    w327 <= w322(5 downto 1);
    w328 <= n_c_cu(3 downto 0);
    w329 <= w322(0 downto 0);
    w330 <= w328 xor (3 downto 0 => w329(0));
    w331 <= "1";
    w332 <= w330 & w331;
    w333 <= n_c_cw(8 downto 0);
    w334 <= w333(8 downto 4);
    w335 <= w334(4 downto 1);
    w336 <= w334(0 downto 0);
    w337 <= f_zx(w335, 5) + f_zx(w336, 5);
    w338 <= w337(3 downto 0);
    w339 <= w334(4 downto 1);
    w340 <= w333(3 downto 0);
    w341 <= w334(0 downto 0);
    w342 <= w340 xor (3 downto 0 => w341(0));
    w343 <= "1";
    w344 <= w342 & w343;
    a_sr0 <= n_c_ze;
    a_sc0 <= n_c_xe;
    a_sc1 <= n_c_xo;
    a_sr1 <= n_c_zo;
    w345 <= f_zx(n_st01, 5) - f_zx(n_st00, 5);
    w346 <= f_zx(n_st11, 5) - f_zx(n_st10, 5);
    a_cr0 <= n_c_qe;
    a_cc0 <= n_c_pe;
    w347 <= n_xox_d5(0 downto 0);
    a_cc1 <= n_c_po;
    a_cr1 <= n_c_qo;
    w348 <= f_row(n_l_yd0, '1', n_c_xf_d3, '0', 10);
    w349 <= w348(9 downto 1);
    w350 <= f_row(n_l_yd1, '1', n_c_xf_d3, '0', 10);
    w351 <= w350(9 downto 1);
    w352 <= f_sx(n_sc01, 5) - f_sx(n_sc00, 5);
    w353 <= f_sx(n_sc11, 5) - f_sx(n_sc10, 5);
    w354 <= n_st00_d2 & "0000";
    w355 <= f_zx(w354, 10) + f_sx(n_l_ym0, 10);
    w356 <= w355(7 downto 0);
    w357 <= n_st10_d2 & "0000";
    w358 <= f_zx(w357, 10) + f_sx(n_l_ym1, 10);
    w359 <= w358(7 downto 0);
    w360 <= f_row(n_l_cd0, '1', n_c_pf_d3, '0', 10);
    w361 <= w360(9 downto 1);
    w362 <= f_row(n_l_cd1, '1', n_c_pf_d3, '0', 10);
    w363 <= w362(9 downto 1);
    w364 <= f_zx(n_l_yh1, 9) - f_zx(n_l_yh0, 9);
    w365 <= n_sc00_d2 & "0000";
    w366 <= f_sx(w365, 10) + f_sx(n_l_cm0, 10);
    w367 <= w366(7 downto 0);
    w368 <= n_sc10_d2 & "0000";
    w369 <= f_sx(w368, 10) + f_sx(n_l_cm1, 10);
    w370 <= w369(7 downto 0);
    w371 <= n_li_d10(7 downto 7);
    w372 <= not w371;
    w373 <= n_li_d10(6 downto 0);
    w374 <= w372 & w373;
    w375 <= n_c_yf_d7(2 downto 0);
    w376 <= f_row(n_l_ye, '1', w375, '0', 12);
    w377 <= n_c_yf_d7(4 downto 3);
    w378 <= f_row(n_l_ye, '1', w377, '0', 11);
    w379 <= f_sx(n_l_ch1, 9) - f_sx(n_l_ch0, 9);
    w380 <= n_lt(7 downto 0);
    w381 <= f_row(w380, '0', n_q5_d10, '0', 12);
    with n_tx_d8 select w382 <= "110010" when "0000", "111010" when "0001", "000001" when "0010", "000111" when "0011", "001011" when "0100", "001110" when "0101", "010001" when "0110", "010010" when "0111", "010010" when "1000", "010001" when "1001", "001110" when "1010", "001011" when "1011", "000111" when "1100", "000001" when "1101", "111010" when "1110", "110010" when "1111", (others => '0') when others;
    w383 <= n_l_yg_1 & "000";
    w384 <= f_sx(n_l_yg_0, 14) + w383;
    w385 <= w384(13 downto 5);
    w386 <= n_c_qf_d6(2 downto 0);
    w387 <= f_row(n_l_ce, '1', w386, '0', 12);
    w388 <= n_c_qf_d6(4 downto 3);
    w389 <= f_row(n_l_ce, '1', w388, '0', 11);
    w390 <= "0";
    w391 <= n_th when s_s9(0) = '1' else f_zx(w390, 6);
    w392 <= n_lt_d1(15 downto 8);
    w393 <= n_gl_0(11 downto 4);
    w394 <= w393(7 downto 1);
    w395 <= f_zx(w392, 9) + f_zx(w394, 9);
    w396 <= f_zx(n_l_yh0_d3, 10) + f_sx(n_l_yg, 10);
    w397 <= w396(7 downto 0);
    w398 <= n_l_cg_1 & "000";
    w399 <= f_sx(n_l_cg_0, 14) + w398;
    w400 <= w399(13 downto 5);
    w401 <= f_zx(n_gt, 10) + f_sx(n_tw, 10);
    w402 <= w401(7 downto 0);
    w403 <= f_sx(n_l_ch0_d3, 10) + f_sx(n_l_cg, 10);
    w404 <= w403(7 downto 0);
    w405 <= n_gn(3 downto 0);
    w406 <= f_row(n_l_y, '0', w405, '0', 12);
    w407 <= n_gn(7 downto 4);
    w408 <= f_row(n_l_y, '0', w407, '0', 12);
    w409 <= n_sh_y_1 & "0000";
    w410 <= f_zx(n_sh_y_0, 16) + w409;
    w411 <= w410(15 downto 7);
    w412 <= n_gn_d1(7 downto 2);
    w413 <= w412(3 downto 0);
    w414 <= f_row(n_l_c, '1', w413, '0', 12);
    w415 <= w412(5 downto 4);
    w416 <= f_row(n_l_c, '1', w415, '0', 10);
    w417 <= "0";
    w418 <= n_gl_0_d4(11 downto 4);
    w419 <= f_zx(n_sh_y, 10) + f_zx(w418, 10);
    w420 <= w419(9 downto 8);
    w421 <= "0" when w420 = 0 else "1";
    w422 <= (others => '0') when w417(0) = '1' else (others => '1') when w421(0) = '1' else f_zx(w419, 8);
    w423 <= n_sh_c_1 & "0000";
    w424 <= f_sx(n_sh_c_0, 14) + w423;
    w425 <= w424(13 downto 6);
    w426 <= "0";
    w427 <= n_ys & "00";
    w428 <= f_zx(w427, 11) + f_zx(n_ys, 11);
    w429 <= w428(10 downto 6);
    w430 <= f_zx(w426, 6) - f_zx(w429, 6);
    w431 <= n_xoxxxx(0 downto 0);
    w432 <= n_ys(7 downto 4);
    w433 <= w430 when w431(0) = '1' else f_zx(w432, 6);
    w434 <= "0";
    w435 <= n_tn when s_s8(0) = '1' else f_zx(w434, 6);
    w436 <= f_sx(n_sh_c_d1, 9) + f_sx(w435, 9);
    w437 <= "0" when w436(8 downto 7) = 0 or w436(8 downto 7) = 3 else "1";
    w438 <= f_sx(w436, 8) when w437 = "0" else w436(8) & (6 downto 0 => not w436(8));
    w439 <= f_zx(n_ys_d3, 9) + f_zx(n_ys_d5, 9);
    w440 <= f_sx(n_ks, 9) + f_sx(n_ks_d4, 9);
    w441 <= n_ys_d5 & "0";
    w442 <= f_zx(n_z_a, 10) + f_zx(w441, 10);
    w443 <= n_ks_d3 & "0";
    w444 <= f_sx(n_z_ca, 10) + f_sx(w443, 10);
    w445 <= w444(9 downto 2);
    w446 <= n_z_s & "0";
    w447 <= f_zx(w446, 12) + f_zx(n_z_s, 12);
    w448 <= n_z_s(9 downto 1);
    w449 <= n_z_3 & "0";
    w450 <= w449 + f_zx(n_z_0, 13);
    w451 <= "1000000000";
    w452 <= w450 + f_zx(w451, 13);
    w453 <= w452(12 downto 3);
    w454 <= (0 => p_av(43));
    w455 <= "1000000";
    w456 <= w453 when w454(0) = '1' else f_zx(w455, 10);
    w457 <= n_xoxxxxx(0 downto 0);
    w458 <= n_z_c_d2 when w457(0) = '1' else n_z_c_d1;
    w459 <= w458(7 downto 7);
    w460 <= not w459;
    w461 <= w458(6 downto 0);
    w462 <= "0";
    w463 <= "0";
    w464 <= w460 & w461 & w462 & w463;
    w465 <= "1000000000";
    w466 <= w464 when w454(0) = '1' else w465;
    w467 <= n_z_c_d1 when w457(0) = '1' else n_z_c;
    w468 <= w467(7 downto 7);
    w469 <= not w468;
    w470 <= w467(6 downto 0);
    w471 <= "0";
    w472 <= "0";
    w473 <= w469 & w470 & w471 & w472;
    w474 <= "1000000000";
    w475 <= w473 when w454(0) = '1' else w474;

    p_pipe : process(clk)
    begin
        if rising_edge(clk) then
            if o_sh = '1' then p_sh <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_sy = '1' then p_sy <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_cam = '1' then p_cam <= f_put(c_a, 5, 0); end if;
            if o_wcr = '1' then p_wcr <= f_put(c_a, 6, 0); end if;
            if o_wsm = '1' then p_wsm <= f_put(c_a, 6, 0); end if;
            if o_ky = '1' then p_ky <= f_put(c_a, 7, 0); end if;
            if o_vb = '1' then p_vb <= f_put(c_a, 10, 0); end if;
            if o_bl = '1' then p_bl <= f_put(c_a, 1, 0); end if;
            if o_vc = '1' then p_vc <= f_put(c_a, 9, 0); end if;
            if o_rcr = '1' then p_rcr <= f_put(c_a, 6, 0); end if;
            if o_rsm = '1' then p_rsm <= f_put(c_a, 6, 0); end if;
            if o_kq = '1' then p_kq <= f_put(c_a, 7, 0); end if;
            if o_pk = '1' then p_pk <= f_put(c_a, 1, 0); end if;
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
            r_h_l <= o_h_0;
            if o_h_0 = '1' then
                r_h <= f_put(c_a, 22, 6);
            elsif o_h_s = '1' then
                r_h <= f_put(c_a, 22, 0);
            end if;
            if r_h_l = '1' or p_ax(4) = '1' then
                if r_h_l = '1' then
                    n_h <= r_h;
                else
                    n_h <= n_h + r_h;
                end if;
            end if;
            n_h_d1 <= n_h;
            n_h_d2 <= n_h_d1;
            n_h_d3 <= n_h_d2;
            n_h_d4 <= n_h_d3;
            n_x_ty <= w61;
            n_x_tc <= w65;
            n_h1 <= w69;
            n_x_wy <= w71;
            n_x_wc <= w73;
            n_h2_0 <= w74;
            n_h2_1 <= w75;
            n_h2 <= w77;
            r_c_l <= o_c_0;
            if o_c_0 = '1' then
                r_c <= f_put(c_a, 22, 6);
            elsif o_c_s = '1' then
                r_c <= f_put(c_a, 22, 0);
            end if;
            if r_c_l = '1' or p_ax(8) = '1' then
                if r_c_l = '1' then
                    n_c <= r_c;
                else
                    n_c <= n_c + r_c;
                end if;
            end if;
            n_h3 <= w80;
            r_a_l <= o_a_0;
            if o_a_0 = '1' then
                r_a <= f_put(c_a, 22, 6);
            elsif o_a_s = '1' then
                r_a <= f_put(c_a, 22, 0);
            end if;
            if r_a_l = '1' or p_ax(9) = '1' then
                if r_a_l = '1' then
                    n_a <= r_a;
                else
                    n_a <= n_a + r_a;
                end if;
            end if;
            n_c2 <= w90;
            if p_ax(9) = '1' then
                n_xo <= n_xo + 1;
            else
                n_xo <= to_unsigned(2, 2);
            end if;
            n_a2 <= w96;
            if p_ax(8) = '1' then g_wvh <= not g_wvh; else g_wvh <= '1'; end if;
            h_wvh <= g_wvh;
            q_wvh <= unsigned(C_wvh(to_integer(w98)));
            if h_wvh = '1' then n_wvh_a <= q_wvh; else n_wvh_b <= q_wvh; end if;
            n_wvh_a_d1 <= n_wvh_a;
            n_de <= w105;
            n_de_d1 <= n_de;
            if p_ax(9) = '1' then g_wva <= not g_wva; else g_wva <= '1'; end if;
            h_wva <= g_wva;
            q_wva <= unsigned(C_wva(to_integer(w107)));
            if h_wva = '1' then n_wva_a <= q_wva; else n_wva_b <= q_wva; end if;
            n_wva_a_d1 <= n_wva_a;
            n_dm_0 <= w109;
            n_m3_0 <= w113;
            n_m3_1 <= w115;
            n_m4_0 <= w119;
            n_m4_1 <= w121;
            n_m5_0 <= w124;
            n_m5_1 <= w126;
            n_m6_0 <= w129;
            n_m6_1 <= w131;
            n_q1_0 <= w134;
            n_q1_1 <= w136;
            n_s1 <= w140;
            n_s2 <= w145;
            n_m3 <= w148;
            n_m4 <= w151;
            n_c12 <= w158;
            n_c12_d1 <= n_c12;
            n_m5 <= w161;
            n_m6 <= w164;
            n_q1 <= w166;
            n_q1_d1 <= n_q1;
            n_q1_d2 <= n_q1_d1;
            n_s34 <= w167;
            n_s12 <= w168;
            n_c34 <= w169;
            n_zz <= w170;
            r_g_l <= o_g_0;
            if o_g_0 = '1' then
                r_g <= f_put(c_a, 24, 9);
            elsif o_g_s = '1' then
                r_g <= f_put(c_a, 24, 0);
            end if;
            if r_g_l = '1' or p_ax(15) = '1' then
                if r_g_l = '1' then
                    n_g <= r_g;
                else
                    n_g <= n_g + r_g;
                end if;
            end if;
            n_me <= w171;
            n_dx_0 <= w175;
            n_dx_1 <= w177;
            n_dx_2 <= w179;
            n_dx_2_d1 <= n_dx_2;
            n_mi_0 <= w183;
            n_mi_1 <= w185;
            n_q2_0 <= w189;
            n_q2_1 <= w191;
            n_dx_s52 <= w193;
            n_mi <= w195;
            if p_ax(17) = '1' then
                n_xoxxx <= n_xoxxx + 1;
            else
                n_xoxxx <= to_unsigned(2, 2);
            end if;
            n_q2 <= w198;
            n_dx <= w201;
            n_dx_d1 <= n_dx;
            n_dx_d2 <= n_dx_d1;
            n_li <= w209;
            n_li_d1 <= n_li;
            n_li_d2 <= n_li_d1;
            n_li_d3 <= n_li_d2;
            n_li_d4 <= n_li_d3;
            n_li_d5 <= n_li_d4;
            n_li_d6 <= n_li_d5;
            n_li_d7 <= n_li_d6;
            n_li_d8 <= n_li_d7;
            n_li_d9 <= n_li_d8;
            n_li_d10 <= n_li_d9;
            n_q3 <= w212;
            n_dy_0 <= w218;
            n_dy_1 <= w220;
            n_q4 <= w224;
            n_dy <= w227;
            if s_sd = '1' then n_al_a <= "01000"; n_al_b <= "00000"; elsif s_md = '1' then n_al_a <= "00111"; n_al_b <= "11111"; else n_al_a <= "00110"; n_al_b <= "11110"; end if;
            if s_sd = '1' then n_al_0 <= to_unsigned(8192 - 12, 13); elsif s_md = '1' then n_al_0 <= to_unsigned(8192 - 10, 13); else n_al_0 <= to_unsigned(8192 - 9, 13); end if;
            if p_ax(20) = '1' then
                n_al <= n_al + f_sx(n_al_j, 13);
                n_al_o <= not n_al_o;
                if n_al_o = '0' then n_al_j <= n_al_b; else n_al_j <= n_al_a; end if;
            else
                n_al <= n_al_0;
                n_al_o <= '0';
                n_al_j <= n_al_a;
            end if;
            n_q5 <= w228;
            n_q5_d1 <= n_q5;
            n_q5_d2 <= n_q5_d1;
            n_q5_d3 <= n_q5_d2;
            n_q5_d4 <= n_q5_d3;
            n_q5_d5 <= n_q5_d4;
            n_q5_d6 <= n_q5_d5;
            n_q5_d7 <= n_q5_d6;
            n_q5_d8 <= n_q5_d7;
            n_q5_d9 <= n_q5_d8;
            n_q5_d10 <= n_q5_d9;
            n_c_u <= w231;
            if p_ax(21) = '1' then
                n_xox <= n_xox + 1;
            else
                n_xox <= to_unsigned(2, 2);
            end if;
            n_xox_d1 <= n_xox;
            n_xox_d2 <= n_xox_d1;
            n_xox_d3 <= n_xox_d2;
            n_xox_d4 <= n_xox_d3;
            n_xox_d5 <= n_xox_d4;
            n_c_v <= w232;
            n_c_dc <= w239;
            n_c_dc_d1 <= n_c_dc;
            n_c_d <= w247;
            n_c_vv <= w258;
            n_tx <= w265;
            n_tx_d1 <= n_tx;
            n_tx_d2 <= n_tx_d1;
            n_tx_d3 <= n_tx_d2;
            n_tx_d4 <= n_tx_d3;
            n_tx_d5 <= n_tx_d4;
            n_tx_d6 <= n_tx_d5;
            n_tx_d7 <= n_tx_d6;
            n_tx_d8 <= n_tx_d7;
            if p_ax(23) = '1' then
                n_xoxx <= n_xoxx + 1;
            else
                n_xoxx <= to_unsigned(2, 2);
            end if;
            n_c_r <= w275;
            n_c_ye <= w281;
            n_c_yo <= w282;
            n_c_yf <= w287;
            n_c_yf_d1 <= n_c_yf;
            n_c_yf_d2 <= n_c_yf_d1;
            n_c_yf_d3 <= n_c_yf_d2;
            n_c_yf_d4 <= n_c_yf_d3;
            n_c_yf_d5 <= n_c_yf_d4;
            n_c_yf_d6 <= n_c_yf_d5;
            n_c_yf_d7 <= n_c_yf_d6;
            n_c_cv <= w288;
            n_c_xe <= w293;
            n_c_xo <= w294;
            n_c_xf <= w299;
            n_c_xf_d1 <= n_c_xf;
            n_c_xf_d2 <= n_c_xf_d1;
            n_c_xf_d3 <= n_c_xf_d2;
            n_c_cu <= w306;
            n_c_ze <= w310;
            n_c_zo <= w314;
            n_c_cw <= w321;
            n_c_pe <= w326;
            n_c_po <= w327;
            n_c_pf <= w332;
            n_c_pf_d1 <= n_c_pf;
            n_c_pf_d2 <= n_c_pf_d1;
            n_c_pf_d3 <= n_c_pf_d2;
            n_c_qe <= w338;
            n_c_qo <= w339;
            n_c_qf <= w344;
            n_c_qf_d1 <= n_c_qf;
            n_c_qf_d2 <= n_c_qf_d1;
            n_c_qf_d3 <= n_c_qf_d2;
            n_c_qf_d4 <= n_c_qf_d3;
            n_c_qf_d5 <= n_c_qf_d4;
            n_c_qf_d6 <= n_c_qf_d5;
            n_st00 <= unsigned(q_s00);
            n_st00_d1 <= n_st00;
            n_st00_d2 <= n_st00_d1;
            n_st01 <= unsigned(q_s01);
            n_st10 <= unsigned(q_s10);
            n_st10_d1 <= n_st10;
            n_st10_d2 <= n_st10_d1;
            n_st11 <= unsigned(q_s11);
            n_l_yd0 <= w345;
            n_l_yd1 <= w346;
            if h_c(0) = '0' and w347(0) = '1' then n_sc00 <= unsigned(q_c00(3 downto 0)); elsif h_c(0) = '0' and w347(0) = '0' then n_sc00 <= unsigned(q_c00(7 downto 4)); end if;
            n_sc00_d1 <= n_sc00;
            n_sc00_d2 <= n_sc00_d1;
            if h_c(1) = '0' and w347(0) = '1' then n_sc01 <= unsigned(q_c01(3 downto 0)); elsif h_c(1) = '0' and w347(0) = '0' then n_sc01 <= unsigned(q_c01(7 downto 4)); end if;
            if h_c(2) = '0' and w347(0) = '1' then n_sc10 <= unsigned(q_c10(3 downto 0)); elsif h_c(2) = '0' and w347(0) = '0' then n_sc10 <= unsigned(q_c10(7 downto 4)); end if;
            n_sc10_d1 <= n_sc10;
            n_sc10_d2 <= n_sc10_d1;
            if h_c(3) = '0' and w347(0) = '1' then n_sc11 <= unsigned(q_c11(3 downto 0)); elsif h_c(3) = '0' and w347(0) = '0' then n_sc11 <= unsigned(q_c11(7 downto 4)); end if;
            n_l_ym0 <= w349;
            n_l_ym1 <= w351;
            n_l_cd0 <= w352;
            n_l_cd1 <= w353;
            n_l_yh0 <= w356;
            n_l_yh0_d1 <= n_l_yh0;
            n_l_yh0_d2 <= n_l_yh0_d1;
            n_l_yh0_d3 <= n_l_yh0_d2;
            n_l_yh1 <= w359;
            n_l_cm0 <= w361;
            n_l_cm1 <= w363;
            n_l_ye <= w364;
            n_l_ch0 <= w367;
            n_l_ch0_d1 <= n_l_ch0;
            n_l_ch0_d2 <= n_l_ch0_d1;
            n_l_ch0_d3 <= n_l_ch0_d2;
            n_l_ch1 <= w370;
            if o_lt_a = '1' then a_lt <= f_put(c_a, 8, 0); elsif o_lt_d = '1' then a_lt <= a_lt + 1; end if;
            if o_lt_d = '1' then r_lt(to_integer(a_lt)) <= std_logic_vector(c_a(15 downto 0)); end if;
            q_lt <= unsigned(r_lt(to_integer(w374)));
            n_lt <= q_lt;
            n_lt_d1 <= n_lt;
            n_l_yg_0 <= w376;
            n_l_yg_1 <= w378;
            n_l_ce <= w379;
            n_gl_0 <= w381;
            n_gl_0_d1 <= n_gl_0;
            n_gl_0_d2 <= n_gl_0_d1;
            n_gl_0_d3 <= n_gl_0_d2;
            n_gl_0_d4 <= n_gl_0_d3;
            n_th <= w382;
            n_l_yg <= w385;
            n_l_cg_0 <= w387;
            n_l_cg_1 <= w389;
            n_tw <= w391;
            n_gt <= w395;
            n_l_y <= w397;
            n_l_cg <= w400;
            n_gn <= w402;
            n_gn_d1 <= n_gn;
            n_l_c <= w404;
            n_sh_y_0 <= w406;
            n_sh_y_1 <= w408;
            n_sh_y <= w411;
            n_sh_c_0 <= w414;
            n_sh_c_1 <= w416;
            n_ys <= w422;
            n_ys_d1 <= n_ys;
            n_ys_d2 <= n_ys_d1;
            n_ys_d3 <= n_ys_d2;
            n_ys_d4 <= n_ys_d3;
            n_ys_d5 <= n_ys_d4;
            n_sh_c <= w425;
            n_sh_c_d1 <= n_sh_c;
            if p_ax(36) = '1' then
                n_xoxxxx <= n_xoxxxx + 1;
            else
                n_xoxxxx <= to_unsigned(2, 2);
            end if;
            n_tn <= w433;
            n_ks <= w438;
            n_ks_d1 <= n_ks;
            n_ks_d2 <= n_ks_d1;
            n_ks_d3 <= n_ks_d2;
            n_ks_d4 <= n_ks_d3;
            n_z_a <= w439;
            n_z_ca <= w440;
            n_z_s <= w442;
            n_z_c <= w445;
            n_z_c_d1 <= n_z_c;
            n_z_c_d2 <= n_z_c_d1;
            n_z_3 <= w447;
            n_z_0 <= w448;
            if p_ax(43) = '1' then
                n_xoxxxxx <= n_xoxxxxx + 1;
            else
                n_xoxxxxx <= to_unsigned(2, 2);
            end if;
            n_oy <= w456;
            n_ou <= w466;
            n_ov <= w475;
        end if;
    end process;

    data_out.y       <= std_logic_vector(n_oy);
    data_out.u       <= std_logic_vector(n_ou);
    data_out.v       <= std_logic_vector(n_ov);
    data_out.avid    <= p_av(C_T);
    data_out.field_n <= s_syo(2);
    data_out.vsync_n <= s_syo(1);
    data_out.hsync_n <= s_syo(0);

end architecture banner;
