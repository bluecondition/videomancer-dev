-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Wormhole
-- Author:              czartroniks
--
-- A tunnel opens in the picture and one falls into it. Its walls are the picture, copy behind copy, and at the far end hangs the picture itself. The tunnel bends and
-- winds; it can be round, a triangle, a square, a honeycomb cell or a star.
--
-- Engine:
--   picture  stored whole at 128 x 128 points (4 bits, sharpened, dithered; colour 64 x 32), read anywhere, straight lines in between
--   bend     every depth of the tunnel has a middle of its own on the screen (a table, 32 depths, straight lines in between). How deep a pixel lies depends on where
--            that middle is, and the other way round: the pixel takes the depth found for it on the line above. A line later the answer is right to a hair, and
--            because the middle never moves faster than the tunnel narrows, it always settles
--   depth    log of the distance from that middle (two logs by turns, the hypotenuse by a small table in logic) plus the shape's own log for the angle; two to the power of it
--            is the depth in true perspective
--   round    arc tangent and the shapes share one table in block RAM
--
-- Latency: 80 clocks in every mode. processing_delay_clks = 80.
--
-- Controls:
--   registers_in(0)     K1  Copies        how many times the picture goes round the wall, one to four (each time with its mirror image)
--   registers_in(1)     K2  Speed         how fast one falls
--   registers_in(2)     K3  Twist         the wall winds round like the thread of a screw
--   registers_in(3)     K4  Shape         round, triangle, square, honeycomb cell, star
--   registers_in(4)     K5  Bend          how far the tunnel bends to the sides
--   registers_in(5)     K6  Camera        strength of the camera over the printed test sheet
--   registers_in(6)(0)  S7  End           Picture / Light: the picture hangs at the far end, or bright light comes in
--   registers_in(6)(1)  S8  Ribs          Off / On: frames across the wall, every half picture
--   registers_in(6)(2)  S9  Rainbow       Off / On: the wall in colours that change with the depth
--   registers_in(6)(3)  S10 Direction     Forwards / Backwards: falling in, or being pulled out
--   registers_in(6)(4)  S11 Source        Video / Osc: the test sheet alone
--   registers_in(7)     P12 Plunge        from a porthole at the edge of the screen to a long tunnel with a tiny end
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

architecture wormhole of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 80;
    constant C_T  : natural := 76;    -- the pipeline's last clock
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
    --| LW = LW_
    --| CV = CV_
    --| XE = [15392, 15392, 15408, 11584, 11584, 11584, 11584]
    --| NP = [8192, 16384, 24576, 32767]
    --| SI = [3, 3, 4, 6, 5]
    --| xe = XE[i]
    --| g3 = g3 + ((k3 - g3) >> 2)
    --| g5 = g5 + ((k5 - g5) >> 2)
    --| g12 = g12 + ((p12 - g12) >> 2)
    --| if abs(k1 - h1) >= 160:
    --|     h1 = k1
    --| if abs(k4 - h4) >= 160:
    --|     h4 = k4
    --| # how often the picture goes round, the shape
    --| j = (h1 * 0.1247) >> 10
    --| nc = j + 1
    --| nw = j + 1
    --| cv = CV[j]
    --| u0 = 0 - ((j + 1) << 14) - 256
    --| m = (h4 * 0.1559) >> 10
    --| ns = SI[m]
    --| ks = max(m - 1, 0)
    --| q = 0
    --| if m < 1:
    --|     q = 1
    --| ro = q
    --| # falling
    --| r = ((k2 * k2) * 0.0793 + 95) * fs
    --| q = (r << 2) * NP[j]
    --| if s10 < 0:
    --|     r = 0 - r
    --|     q = 0 - q
    --| phv = raw(phv + q)
    --| hh = raw(hh + r * 0.53)
    --| v0 = phv
    --| hb = hh
    --| kt = (g3 * 0.004484 + 1) >> 1
    --| # the end of the tunnel: log2 of its radius (2048 = an octave), and how much smaller the picture is there
    --| j = g12 >> 12
    --| q = LW[j]
    --| lr = q + (LW[j + 1] - q) * ((g12 - (j << 12)) << 3)
    --| lw = (lr >> 1) + 5120
    --| go = 80 - (lr >> 8)
    --| fo = g12 * 0.00111 - 27
    --| q = ex(max(18950 - lr, 0) + 22528)
    --| su = q + q * 0.066667
    --| sv = (q * 0.94815) << 1
    --| q = 0
    --| z = 0
    --| if s9 < 0:
    --|     q = 14
    --|     z = 1
    --| a4 = q
    --| wt = z
    --| # the middle of the tunnel for 32 depths, an eighth of an octave apart: it moves by a share of what the tunnel narrows, in a direction that turns with the depth
    --| phx = raw(phx + fs * 0.00784)
    --| phy = raw(phy + fs * 0.00592)
    --| q = ((min(g12, 13106) * 0.625) << 2) * g5
    --| z = q * 0.55
    --| e1 = sin(phx) * z
    --| e2 = sin(raw(phx + 16384)) * z
    --| z = q * 0.295
    --| e3 = sin(raw(phy + 16384)) * z
    --| e4 = 0 - sin(phy) * z
    --| rw = ex(lr + 8192)
    --| r = 16000
    --| ox = 0
    --| oy = 0
    --| j = 0
    --| while j < 64:
    --|     rn = r * 0.917004
    --|     d = max(r - max(rn, rw), 0)
    --|     r = rn
    --|     e = e1 * d
    --|     tc_a = j
    --|     q = (ox + 8) >> 4
    --|     ox = ox + e
    --|     z = (((ox + 8) >> 4) - q + 1) >> 1
    --|     if z < 0:
    --|         z = z + 64
    --|     tc_d = (q << 6) + z
    --|     e = e3 * d
    --|     j = j + 1
    --|     tc_a = j
    --|     q = (oy + 8) >> 4
    --|     oy = oy + e
    --|     z = (((oy + 8) >> 4) - q + 1) >> 1
    --|     if z < 0:
    --|         z = z + 64
    --|     tc_d = (q << 6) + z
    --|     j = j + 1
    --|     e1 = e1 + e2 * 0.06498
    --|     e2 = e2 - e1 * 0.06498
    --|     e3 = e3 + e4 * 0.08232
    --|     e4 = e4 - e3 * 0.08232
    --| us = 1016 - (xe + ox) * su
    --| ud = su >> 1
    --| if tc >= 2:
    --|     ud = su * 0.75
    --|     if tc >= 3:
    --|         ud = su
    --| y = (lp >> 3) - 17280
    --| dy = lp >> 2
    --| while True:
    --|     v2 = ((y >> 1) - oy) * sv + 1016
    --|     sqv = y * y + x0 + srt
    --|     wait()
    --|     sy = y
    --|     sh = y + sht
    --|     sq = sqv
    --|     yl = y >> 4
    --|     ve = v2
    --|     ue_0 = us
    --|     ue_s = ud
    --|     y = y + dy
    --| def ex(v):
    --|     # 2 to the power of v / 2048
    --|     i = v >> 11
    --|     f = (v - (i << 11)) << 4
    --|     m = f * 0.32829 + (f * f) * 0.17171 + 16384
    --|     while i < 14:
    --|         m = m >> 1
    --|         i = i + 1
    --|     return m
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
        x"080D", x"82D7", x"8803", x"06E8", x"82D6", x"06E0", x"82D5", x"024F",  -- 000
        x"880A", x"080C", x"D010", x"0805", x"4250", x"1251", x"4252", x"880A",  -- 008
        x"0807", x"4253", x"82DF", x"02E7", x"32DF", x"82E7", x"0807", x"4254",  -- 016
        x"82DF", x"02EF", x"32DF", x"82EF", x"02D7", x"8803", x"06D8", x"82FF",  -- 024
        x"0802", x"32FE", x"4255", x"12FE", x"82FE", x"0804", x"32FD", x"4255",  -- 032
        x"12FD", x"82FD", x"0806", x"32FC", x"4255", x"12FC", x"82FC", x"0800",  -- 040
        x"32FB", x"E035", x"82DF", x"024F", x"32DF", x"3256", x"D039", x"0800",  -- 048
        x"82FB", x"0803", x"32FA", x"E03F", x"82DF", x"024F", x"32DF", x"3256",  -- 056
        x"D043", x"0803", x"82FA", x"02FB", x"4257", x"4252", x"82F9", x"1258",  -- 064
        x"8814", x"02F9", x"1258", x"8830", x"02F9", x"8803", x"06CC", x"8881",  -- 072
        x"02F9", x"1258", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 080
        x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 088
        x"82DF", x"024F", x"32DF", x"3259", x"8842", x"02FA", x"425A", x"4252",  -- 096
        x"8228", x"8803", x"06D0", x"8821", x"0228", x"3258", x"E070", x"024F",  -- 104
        x"8822", x"024F", x"8229", x"0228", x"3258", x"E078", x"0258", x"8229",  -- 112
        x"0229", x"8841", x"0801", x"4801", x"425B", x"125C", x"4807", x"822A",  -- 120
        x"02F9", x"8803", x"022A", x"1810", x"1810", x"46C8", x"8229", x"080B",  -- 128
        x"E08F", x"024F", x"322A", x"822A", x"024F", x"3229", x"8229", x"022B",  -- 136
        x"1229", x"82DF", x"02DF", x"822B", x"022A", x"425D", x"122C", x"82DF",  -- 144
        x"02DF", x"822C", x"022B", x"8828", x"022C", x"8848", x"02FE", x"425E",  -- 152
        x"1258", x"4250", x"8824", x"02FC", x"425F", x"82F9", x"8803", x"06F0",  -- 160
        x"8229", x"02F9", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 168
        x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"82DF", x"02FC",  -- 176
        x"32DF", x"1810", x"1810", x"1810", x"822D", x"02F9", x"1258", x"8803",  -- 184
        x"06F0", x"3229", x"422D", x"1229", x"822E", x"4250", x"1260", x"8818",  -- 192
        x"022E", x"4261", x"82DF", x"0262", x"32DF", x"8888", x"02FC", x"4263",  -- 200
        x"3264", x"822F", x"0265", x"322E", x"E0D6", x"024F", x"1266", x"8230",  -- 208
        x"0267", x"8208", x"C1DF", x"8229", x"4268", x"1229", x"8231", x"0229",  -- 216
        x"4269", x"1810", x"8232", x"024F", x"8229", x"8233", x"080A", x"E0EC",  -- 224
        x"026A", x"8229", x"0258", x"8233", x"0229", x"8884", x"0233", x"8902",  -- 232
        x"0807", x"426B", x"1234", x"82DF", x"02DF", x"8234", x"0807", x"426C",  -- 240
        x"1235", x"82DF", x"02DF", x"8235", x"02FC", x"326D", x"D100", x"024F",  -- 248
        x"126D", x"426E", x"1810", x"1810", x"42FD", x"8229", x"426F", x"8233",  -- 256
        x"0234", x"8236", x"0270", x"8227", x"C209", x"4233", x"8237", x"0234",  -- 264
        x"1250", x"82DF", x"02DF", x"8236", x"0271", x"8227", x"C209", x"4233",  -- 272
        x"8238", x"0229", x"4272", x"8233", x"0235", x"1250", x"82DF", x"02DF",  -- 280
        x"8236", x"0273", x"8227", x"C209", x"4233", x"8239", x"0235", x"8236",  -- 288
        x"0274", x"8227", x"C209", x"4233", x"82DF", x"024F", x"32DF", x"823A",  -- 296
        x"022E", x"1255", x"8230", x"0275", x"8208", x"C1DF", x"823B", x"0276",  -- 304
        x"822A", x"024F", x"823C", x"823D", x"82F9", x"02F9", x"3254", x"E1A3",  -- 312
        x"022A", x"4277", x"823E", x"323B", x"E146", x"024F", x"123B", x"822D",  -- 320
        x"022A", x"322D", x"E14C", x"024F", x"823F", x"023E", x"822A", x"0237",  -- 328
        x"423F", x"8240", x"02F9", x"8811", x"023C", x"125F", x"4278", x"8229",  -- 336
        x"023C", x"1240", x"823C", x"125F", x"4278", x"3229", x"1258", x"4250",  -- 344
        x"8233", x"E164", x"1254", x"8233", x"0229", x"1810", x"1810", x"1810",  -- 352
        x"1810", x"1810", x"1810", x"1233", x"880C", x"0239", x"423F", x"8240",  -- 360
        x"02F9", x"1258", x"82F9", x"8811", x"023D", x"125F", x"4278", x"8229",  -- 368
        x"023D", x"1240", x"823D", x"125F", x"4278", x"3229", x"1258", x"4250",  -- 376
        x"8233", x"E184", x"1254", x"8233", x"0229", x"1810", x"1810", x"1810",  -- 384
        x"1810", x"1810", x"1810", x"1233", x"880C", x"02F9", x"1258", x"82F9",  -- 392
        x"0238", x"4279", x"1237", x"8237", x"4279", x"82DF", x"0238", x"32DF",  -- 400
        x"8238", x"023A", x"427A", x"1239", x"8239", x"427A", x"82DF", x"023A",  -- 408
        x"32DF", x"823A", x"C13D", x"02FF", x"123C", x"4231", x"82DF", x"027B",  -- 416
        x"32DF", x"8241", x"0231", x"4250", x"8242", x"080D", x"327C", x"D1B8",  -- 424
        x"0231", x"427D", x"8242", x"080D", x"327E", x"D1B8", x"0231", x"8242",  -- 432
        x"02D6", x"427F", x"3280", x"8243", x"02D6", x"4255", x"8244", x"0243",  -- 440
        x"4250", x"323D", x"4232", x"127B", x"8245", x"0243", x"4243", x"12D5",  -- 448
        x"12EF", x"8246", x"A000", x"0243", x"8806", x"12E7", x"8805", x"0246",  -- 456
        x"8809", x"0243", x"4278", x"8812", x"0245", x"8901", x"0241", x"8844",  -- 464
        x"0242", x"8882", x"0243", x"1244", x"8243", x"C1BF", x"C1DE", x"0230",  -- 472
        x"4281", x"8247", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 480
        x"1810", x"1810", x"1810", x"1810", x"1810", x"8248", x"0230", x"3248",  -- 488
        x"1810", x"1810", x"1810", x"1810", x"8249", x"4249", x"4282", x"8248",  -- 496
        x"0249", x"4283", x"1248", x"1250", x"824A", x"0247", x"326A", x"E207",  -- 504
        x"024A", x"4250", x"824A", x"0247", x"1258", x"8247", x"C1FD", x"024A",  -- 512
        x"C1DF", x"0236", x"3250", x"D210", x"0284", x"3236", x"8236", x"C216",  -- 520
        x"0236", x"3285", x"E216", x"0286", x"3236", x"8236", x"0236", x"1236",  -- 528
        x"8236", x"4236", x"824B", x"4287", x"824C", x"0288", x"324C", x"424B",  -- 536
        x"824D", x"0289", x"324D", x"824E", x"0236", x"424E", x"1810", x"C209",  -- 544
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 552
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 560
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 568
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 576
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 584
        x"4000", x"0190", x"0020", x"0200", x"0040", x"2000", x"00A0", x"0FF6",  -- 592
        x"0001", x"0100", x"13F5", x"0A27", x"005F", x"43D7", x"0093", x"0008",  -- 600
        x"1400", x"0080", x"0050", x"0024", x"001B", x"4A06", x"5800", x"C0DB",  -- 608
        x"0889", x"795D", x"000E", x"0101", x"00C2", x"3332", x"5000", x"4666",  -- 616
        x"C10D", x"C117", x"25C3", x"C124", x"C12B", x"C136", x"3E80", x"7560",  -- 624
        x"0800", x"0851", x"0A89", x"03F8", x"0002", x"6000", x"0003", x"1000",  -- 632
        x"4380", x"0010", x"15FB", x"2A05", x"7FFF", x"C000", x"8000", x"04A7",  -- 640
        x"292B", x"647C", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 648
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 656
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 664
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 672
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 680
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 688
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 696
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 704
        x"2000", x"4000", x"6000", x"7FFF", x"18B7", x"1CB7", x"1F0E", x"20B7",  -- 712
        x"0003", x"0003", x"0004", x"0006", x"0005", x"0000", x"0000", x"0000",  -- 720
        x"3C20", x"3C20", x"3C30", x"2D40", x"2D40", x"2D40", x"2D40", x"0000",  -- 728
        x"7080", x"7080", x"7080", x"3F48", x"3F48", x"3F48", x"3F48", x"0000",  -- 736
        x"0080", x"0100", x"00C0", x"0120", x"0240", x"00F0", x"01E0", x"0000",  -- 744
        x"52AA", x"4F35", x"4CD0", x"4A66", x"47C2", x"44B1", x"40DE", x"3B90",  -- 752
        x"3249", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"   -- 760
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

    signal s_rb, s_li : unsigned(0 downto 0) := "0";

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
    signal o_tc_a : std_logic;
    signal o_tc_d : std_logic;
    signal o_yl : std_logic;
    signal o_ns : std_logic;
    signal o_nc : std_logic;
    signal o_ks : std_logic;
    signal o_ro : std_logic;
    signal o_lw : std_logic;
    signal o_kt : std_logic;
    signal o_u0 : std_logic;
    signal o_cv : std_logic;
    signal o_v0 : std_logic;
    signal o_ue_0 : std_logic;
    signal o_ue_s : std_logic;
    signal o_ve : std_logic;
    signal o_nw : std_logic;
    signal o_hb : std_logic;
    signal o_a4 : std_logic;
    signal o_wt : std_logic;
    signal o_fox : std_logic;
    signal o_go : std_logic;

    -- the pixel pipeline
    signal p_sh : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_sy : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_cam : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_yl : unsigned(11 downto 0) := to_unsigned(0, 12);
    signal p_ns : unsigned(2 downto 0) := to_unsigned(0, 3);
    signal p_nc : unsigned(2 downto 0) := to_unsigned(0, 3);
    signal p_ks : unsigned(1 downto 0) := to_unsigned(0, 2);
    signal p_ro : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_lw : unsigned(14 downto 0) := to_unsigned(0, 15);
    signal p_kt : unsigned(6 downto 0) := to_unsigned(0, 7);
    signal p_u0 : unsigned(12 downto 0) := to_unsigned(0, 13);
    signal p_cv : unsigned(13 downto 0) := to_unsigned(0, 14);
    signal p_v0 : unsigned(12 downto 0) := to_unsigned(0, 13);
    signal p_ve : unsigned(12 downto 0) := to_unsigned(0, 13);
    signal p_nw : unsigned(2 downto 0) := to_unsigned(0, 3);
    signal p_hb : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_a4 : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_wt : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_fox : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_go : unsigned(6 downto 0) := to_unsigned(0, 7);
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
    signal n_xoxxx : unsigned(1 downto 0) := (others => '0');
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
    signal n_ix : unsigned(10 downto 0) := (others => '0');
    type t_ix is array (0 to 255) of std_logic_vector(15 downto 0);
    signal r_ix : t_ix := (others => (others => '0'));
    attribute no_rw_check of r_ix : signal is true;
    signal r_ix_q, r_ix_m : unsigned(15 downto 0) := (others => '0');
    signal r_ix_a : unsigned(6 downto 0) := (others => '0');
    signal r_ix_c : unsigned(3 downto 0) := (others => '0');
    signal r_ix_x : unsigned(14 downto 0) := (others => '0');
    signal r_ix_v : unsigned(14 downto 0);
    signal r_ix_s : unsigned(11 downto 0) := (others => '0');
    signal r_ix_0, r_ix_1, r_ix_t : std_logic := '1';      -- first / second line of the field
    signal n_xo : unsigned(1 downto 0) := (others => '0');
    signal n_if : unsigned(5 downto 0) := (others => '0');
    signal w70 : unsigned(5 downto 0);
    signal n_if_d1 : unsigned(5 downto 0) := (others => '0');
    signal n_tc : unsigned(15 downto 0) := (others => '0');
    type t_tc is array (0 to 63) of std_logic_vector(15 downto 0);
    signal r_tc : t_tc := (others => (others => '0'));
    attribute no_rw_check of r_tc : signal is true;
    signal q_tc : unsigned(15 downto 0) := (others => '0');
    signal a_tc : unsigned(5 downto 0) := (others => '0');
    signal w71 : unsigned(4 downto 0);
    signal w72 : unsigned(0 downto 0);
    signal w73 : unsigned(5 downto 0);
    signal n_tc_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_tc_d2 : unsigned(15 downto 0) := (others => '0');
    signal n_cm_0 : unsigned(9 downto 0) := (others => '0');
    signal w74 : unsigned(5 downto 0);
    signal w75 : unsigned(3 downto 0);
    signal w76 : unsigned(9 downto 0);
    signal n_cm_1 : unsigned(7 downto 0) := (others => '0');
    signal w77 : unsigned(1 downto 0);
    signal w78 : unsigned(7 downto 0);
    signal n_xx : unsigned(11 downto 0) := (others => '0');
    signal n_xx_i : unsigned(2 downto 0) := "010";
    signal n_cm : unsigned(7 downto 0) := (others => '0');
    signal w79 : unsigned(11 downto 0);
    signal w80 : unsigned(11 downto 0);
    signal w81 : unsigned(7 downto 0);
    signal n_xox : unsigned(1 downto 0) := (others => '0');
    signal n_xy : unsigned(11 downto 0) := (others => '0');
    signal w82 : unsigned(0 downto 0);
    signal w83 : unsigned(11 downto 0);
    signal n_ce : unsigned(10 downto 0) := (others => '0');
    signal w84 : unsigned(9 downto 0);
    signal w85 : unsigned(10 downto 0);
    signal w86 : unsigned(11 downto 0);
    signal w87 : unsigned(10 downto 0);
    signal n_xoxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_ao : unsigned(12 downto 0) := (others => '0');
    signal w88 : unsigned(12 downto 0);
    signal n_xoxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_sxx : unsigned(0 downto 0) := (others => '0');
    signal w89 : unsigned(0 downto 0);
    signal w90 : unsigned(0 downto 0);
    signal w91 : unsigned(0 downto 0);
    signal n_sxx_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_sxx_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_sxx_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_sxx_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_sxx_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_sxx_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_sxx_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_sxx_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_sxx_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_sxx_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_sxx_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_sxx_d12 : unsigned(0 downto 0) := (others => '0');
    signal n_sxx_d13 : unsigned(0 downto 0) := (others => '0');
    signal n_am : unsigned(11 downto 0) := (others => '0');
    signal w92 : unsigned(0 downto 0);
    signal w93 : unsigned(12 downto 0);
    signal w94 : unsigned(11 downto 0);
    signal n_syx : unsigned(0 downto 0) := (others => '0');
    signal w95 : unsigned(0 downto 0);
    signal w96 : unsigned(0 downto 0);
    signal w97 : unsigned(0 downto 0);
    signal n_syx_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_syx_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_syx_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_syx_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_syx_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_syx_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_syx_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_syx_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_syx_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_syx_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_syx_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_syx_d12 : unsigned(0 downto 0) := (others => '0');
    signal n_la_x1 : unsigned(11 downto 0) := (others => '0');
    signal w98 : unsigned(3 downto 0);
    signal w99 : unsigned(7 downto 0);
    signal w100 : unsigned(11 downto 0);
    signal w101 : unsigned(7 downto 0);
    signal w102 : unsigned(0 downto 0);
    signal w103 : unsigned(0 downto 0);
    signal w104 : unsigned(11 downto 0);
    signal w105 : unsigned(7 downto 0);
    signal w106 : unsigned(3 downto 0);
    signal w107 : unsigned(11 downto 0);
    signal w108 : unsigned(3 downto 0);
    signal w109 : unsigned(0 downto 0);
    signal w110 : unsigned(0 downto 0);
    signal w111 : unsigned(11 downto 0);
    signal n_la_s1 : unsigned(1 downto 0) := (others => '0');
    signal w112 : unsigned(1 downto 0);
    signal n_la_s1_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_la_x3 : unsigned(10 downto 0) := (others => '0');
    signal w113 : unsigned(9 downto 0);
    signal w114 : unsigned(1 downto 0);
    signal w115 : unsigned(11 downto 0);
    signal w116 : unsigned(1 downto 0);
    signal w117 : unsigned(0 downto 0);
    signal w118 : unsigned(0 downto 0);
    signal w119 : unsigned(11 downto 0);
    signal w120 : unsigned(10 downto 0);
    signal w121 : unsigned(0 downto 0);
    signal w122 : unsigned(11 downto 0);
    signal w123 : unsigned(0 downto 0);
    signal w124 : unsigned(0 downto 0);
    signal w125 : unsigned(0 downto 0);
    signal w126 : unsigned(11 downto 0);
    signal w127 : unsigned(10 downto 0);
    signal n_la_s3 : unsigned(1 downto 0) := (others => '0');
    signal w128 : unsigned(1 downto 0);
    signal n_la_k : unsigned(6 downto 0) := (others => '0');
    signal w129 : unsigned(9 downto 0);
    signal w130 : unsigned(5 downto 0);
    signal w131 : unsigned(6 downto 0);
    signal n_la_c : unsigned(2 downto 0) := (others => '0');
    signal w132 : unsigned(2 downto 0);
    signal w133 : unsigned(2 downto 0);
    signal w134 : unsigned(5 downto 0);
    signal w135 : unsigned(2 downto 0);
    signal n_la_v : unsigned(13 downto 0) := (others => '0');
    signal w136 : unsigned(3 downto 0);
    signal w137 : unsigned(3 downto 0);
    signal w138 : unsigned(13 downto 0);
    signal n_la_v_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_la_kc : unsigned(7 downto 0) := (others => '0');
    signal w139 : unsigned(7 downto 0);
    signal n_la : unsigned(13 downto 0) := (others => '0');
    signal w140 : unsigned(15 downto 0);
    signal w141 : unsigned(13 downto 0);
    signal n_la_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_la_d2 : unsigned(13 downto 0) := (others => '0');
    signal n_xoxx : unsigned(1 downto 0) := (others => '0');
    signal n_dt : unsigned(14 downto 0) := (others => '0');
    signal w142 : unsigned(14 downto 0);
    signal w143 : unsigned(0 downto 0);
    signal w144 : unsigned(14 downto 0);
    signal n_xoxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_lm : unsigned(13 downto 0) := (others => '0');
    signal w145 : unsigned(0 downto 0);
    signal w146 : unsigned(13 downto 0);
    signal w147 : unsigned(0 downto 0);
    signal w148 : unsigned(13 downto 0);
    signal n_lm_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_lm_d2 : unsigned(13 downto 0) := (others => '0');
    signal n_lm_d3 : unsigned(13 downto 0) := (others => '0');
    signal n_lm_d4 : unsigned(13 downto 0) := (others => '0');
    signal n_hy_a : unsigned(10 downto 0) := (others => '0');
    signal w149 : unsigned(0 downto 0);
    signal w150 : unsigned(0 downto 0);
    signal w151 : unsigned(14 downto 0);
    signal w152 : unsigned(13 downto 0);
    signal w153 : unsigned(12 downto 0);
    signal w154 : unsigned(1 downto 0);
    signal w155 : unsigned(0 downto 0);
    signal w156 : unsigned(10 downto 0);
    signal n_tm : unsigned(12 downto 0) := (others => '0');
    signal w157 : unsigned(0 downto 0);
    signal w158 : unsigned(0 downto 0);
    signal w159 : unsigned(14 downto 0);
    signal w160 : unsigned(13 downto 0);
    signal w161 : unsigned(0 downto 0);
    signal w162 : unsigned(0 downto 0);
    signal w163 : unsigned(12 downto 0);
    signal n_tm_d1 : unsigned(12 downto 0) := (others => '0');
    signal n_tm_d2 : unsigned(12 downto 0) := (others => '0');
    signal n_dg : unsigned(0 downto 0) := (others => '0');
    signal w164 : unsigned(0 downto 0);
    signal n_dg_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_dg_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_dg_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_dg_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_hy_v : unsigned(9 downto 0) := (others => '0');
    signal w165 : unsigned(4 downto 0);
    signal w166 : unsigned(9 downto 0);
    signal n_hy_v_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_hy_v_d2 : unsigned(9 downto 0) := (others => '0');
    signal n_hy_s : unsigned(5 downto 0) := (others => '0');
    signal w167 : unsigned(4 downto 0);
    signal w168 : unsigned(5 downto 0);
    signal n_hy_f : unsigned(5 downto 0) := (others => '0');
    signal w169 : unsigned(5 downto 0);
    signal n_hy_m_0 : unsigned(9 downto 0) := (others => '0');
    signal w170 : unsigned(3 downto 0);
    signal w171 : unsigned(9 downto 0);
    signal n_hy_m_1 : unsigned(7 downto 0) := (others => '0');
    signal w172 : unsigned(1 downto 0);
    signal w173 : unsigned(7 downto 0);
    signal n_tb_a : unsigned(15 downto 0) := (others => '0');
    type t_tb is array (0 to 255) of std_logic_vector(15 downto 0);
    constant C_tb : t_tb := (
        "0000000000011100", "0000011100011100", "0000111000111100", "0001010100111100", "0001110000111100", "0010001100011100",
        "0010100111111011", "0011000010111011", "0011011101111010", "0011111000011010", "0100010010011010", "0100101011111001",
        "0101000100111001", "0101011101011000", "0101110101011000", "0110001100110111", "0110100011110110", "0110111010010101",
        "0111001111110101", "0111100100110101", "0111111001010100", "1000001101010011", "1000100000010011", "1000110011010010",
        "1001000101010001", "1001010110110001", "1001100111010001", "1001110111110000", "1010000111001111", "1010010110101110",
        "1010100101001110", "1010110011001110", "1011000000101101", "1011001101101101", "1011011010001100", "1011100110001100",
        "1011110010001011", "1011111101001011", "1100000111101010", "1100010010001010", "1100011100001001", "1100100101101001",
        "1100101110101001", "1100110111001001", "1100111111101000", "1101000111101000", "1101001111100111", "1101010111000111",
        "1101011110000111", "1101100100100111", "1101101011000110", "1101110001100110", "1101110111100110", "1101111101000110",
        "1110000010100101", "1110001000000101", "1110001101000101", "1110010010000101", "1110010110100101", "1110011011000100",
        "1110011111100100", "1110100011100100", "1110100111100100", "1110101011000100", "1110101110100100", "1110110010000011",
        "1110110101100011", "1110111000100011", "1110111011100011", "1110111110100011", "1111000001000011", "1111000100000010",
        "1111000110100010", "1111001001000010", "1111001011000010", "1111001101100010", "1111001111100010", "1111010001100010",
        "1111010011100010", "1111010101100010", "1111010111100001", "1111011001000010", "1111011010100010", "1111011100000010",
        "1111011101100010", "1111011111000010", "1111100000100001", "1111100010000001", "1111100011000001", "1111100100100001",
        "1111100101100001", "1111100110100001", "1111101000000001", "1111101001000001", "1111101010000001", "1111101010100001",
        "1111101011100001", "1111101100100001", "1111101101100001", "1111101110000001", "1111101111000001", "1111101111100001",
        "1111110000100000", "1111110001000001", "1111110001100001", "1111110010000001", "1111110011000000", "1111110011100000",
        "1111110100000000", "1111110100100000", "1111110101000000", "1111110101100000", "1111110110000000", "1111110110000001",
        "1111110110100001", "1111110111000000", "1111110111100000", "1111111000000000", "1111111000000000", "1111111000100000",
        "1111111001000000", "1111111001000000", "1111111001100000", "1111111001100000", "1111111010000000", "1111111010000000",
        "1111111010100000", "1111111010100000", "0100010010000000", "0100010010000001", "0100010001000010", "0100001111000011",
        "0100001100000011", "0100001001000101", "0100000100000101", "0011111111000110", "0011111001000111", "0011110010001000",
        "0011101010001000", "0011100010001010", "0011011000001011", "0011001101001011", "0011000010001100", "0010110110001110",
        "0010101000001110", "0010011010010000", "0010001010010001", "0001111001010010", "0001100111010011", "0001010100010100",
        "0001000000010110", "0000101010011000", "0000010010011001", "1111111001011010", "1111011111011101", "1111000010011110",
        "1110100100100001", "1110000011100011", "1101100000100101", "1100111011101001", "0000111001000000", "0000111001000001",
        "0000111000000001", "0000110111000010", "0000110101000010", "0000110011000010", "0000110001000011", "0000101110000011",
        "0000101011000100", "0000100111000101", "0000100010000100", "0000011110000110", "0000011000000101", "0000010011000111",
        "0000001100000110", "0000000110001000", "1111111110000111", "1111110111001001", "1111101110001001", "1111100101001001",
        "1111011100001010", "1111010010001011", "1111000111001011", "1110111100001011", "1110110001001101", "1110100100001101",
        "1110010111001110", "1110001001001110", "1101111011010000", "1101101011010000", "1101011011010000", "1101001011010010",
        "0000111001000000", "0000111001000001", "0000111000000000", "0000111000000001", "0000110111000001", "0000110110000001",
        "0000110101000001", "0000110100000001", "0000110011000010", "0000110001000010", "0000101111000010", "0000101101000010",
        "0000101011000011", "0000101000000011", "0000100101000011", "0000100010000011", "0000011111000011", "0000011100000100",
        "0000011000000011", "0000010101000100", "0000010001000101", "0000001100000100", "0000001000000101", "0000000011000101",
        "1111111110000101", "1111111001000101", "1111110100000110", "1111101110000110", "1111101000000110", "1111100010000110",
        "1111011100000111", "1111010101000110", "0010011111000001", "0010011110000010", "0010011100000011", "0010011001000101",
        "0010010100000110", "0010001110001000", "0010000110001000", "0001111110001010", "0001110100001011", "0001101001001101",
        "0001011100001101", "0001001111001110", "0001000001001111", "0000110010010000", "0000100010010001", "0000010001010001",
        "0000000000010010", "1111101110010001", "1111011101010010", "1111001011010010", "1110111001010010", "1110100111010001",
        "1110010110010000", "1110000110001111", "1101110111001111", "1101101000001100", "1101011100001100", "1101010000001001",
        "1101000111001000", "1100111111000101", "1100111010000100", "1100110110000001");
    signal q_tb : unsigned(15 downto 0) := (others => '0');
    signal g_tb, h_tb : std_logic := '0';
    signal w174 : unsigned(0 downto 0);
    signal w175 : unsigned(6 downto 0);
    signal w176 : unsigned(7 downto 0);
    signal w177 : unsigned(0 downto 0);
    signal w178 : unsigned(4 downto 0);
    signal w179 : unsigned(7 downto 0);
    signal w180 : unsigned(7 downto 0);
    signal n_tb_a_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_hy_m : unsigned(5 downto 0) := (others => '0');
    signal w181 : unsigned(11 downto 0);
    signal w182 : unsigned(11 downto 0);
    signal w183 : unsigned(5 downto 0);
    signal n_ti : unsigned(10 downto 0) := (others => '0');
    signal w184 : unsigned(4 downto 0);
    signal w185 : unsigned(5 downto 0);
    signal w186 : unsigned(10 downto 0);
    signal n_hy : unsigned(9 downto 0) := (others => '0');
    signal w187 : unsigned(10 downto 0);
    signal w188 : unsigned(9 downto 0);
    signal n_tq : unsigned(11 downto 0) := (others => '0');
    signal w189 : unsigned(10 downto 0);
    signal w190 : unsigned(5 downto 0);
    signal w191 : unsigned(11 downto 0);
    signal n_lr : unsigned(14 downto 0) := (others => '0');
    signal w192 : unsigned(14 downto 0);
    signal n_lr_d1 : unsigned(14 downto 0) := (others => '0');
    signal n_lr_d2 : unsigned(14 downto 0) := (others => '0');
    signal n_lr_d3 : unsigned(14 downto 0) := (others => '0');
    signal n_lr_d4 : unsigned(14 downto 0) := (others => '0');
    signal n_lr_d5 : unsigned(14 downto 0) := (others => '0');
    signal n_lr_d6 : unsigned(14 downto 0) := (others => '0');
    signal n_lr_d7 : unsigned(14 downto 0) := (others => '0');
    signal n_lr_d8 : unsigned(14 downto 0) := (others => '0');
    signal n_tt : unsigned(12 downto 0) := (others => '0');
    signal w193 : unsigned(0 downto 0);
    signal w194 : unsigned(0 downto 0);
    signal w195 : unsigned(0 downto 0);
    signal w196 : unsigned(0 downto 0);
    signal w197 : unsigned(10 downto 0);
    signal w198 : unsigned(13 downto 0);
    signal w199 : unsigned(12 downto 0);
    signal w200 : unsigned(11 downto 0);
    signal w201 : unsigned(12 downto 0);
    signal n_be : unsigned(13 downto 0) := (others => '0');
    signal w202 : unsigned(13 downto 0);
    signal w203 : unsigned(13 downto 0);
    signal w204 : unsigned(0 downto 0);
    signal w205 : unsigned(0 downto 0);
    signal w206 : unsigned(12 downto 0);
    signal w207 : unsigned(13 downto 0);
    signal w208 : unsigned(13 downto 0);
    signal n_be_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_xoxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_mn : unsigned(2 downto 0) := (others => '0');
    signal w209 : unsigned(0 downto 0);
    signal w210 : unsigned(2 downto 0);
    signal n_pr_0 : unsigned(16 downto 0) := (others => '0');
    signal w211 : unsigned(16 downto 0);
    signal n_xoxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_fo : unsigned(12 downto 0) := (others => '0');
    signal w212 : unsigned(13 downto 0);
    signal w213 : unsigned(12 downto 0);
    signal w214 : unsigned(0 downto 0);
    signal w215 : unsigned(0 downto 0);
    signal w216 : unsigned(0 downto 0);
    signal w217 : unsigned(12 downto 0);
    signal n_xoxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_uc : unsigned(10 downto 0) := (others => '0');
    signal w218 : unsigned(10 downto 0);
    signal w219 : unsigned(0 downto 0);
    signal w220 : unsigned(0 downto 0);
    signal w221 : unsigned(10 downto 0);
    signal n_uc_d1 : unsigned(10 downto 0) := (others => '0');
    signal n_uc_d2 : unsigned(10 downto 0) := (others => '0');
    signal n_uc_d3 : unsigned(10 downto 0) := (others => '0');
    signal n_uc_d4 : unsigned(10 downto 0) := (others => '0');
    signal n_uc_d5 : unsigned(10 downto 0) := (others => '0');
    signal n_uc_d6 : unsigned(10 downto 0) := (others => '0');
    signal n_uc_d7 : unsigned(10 downto 0) := (others => '0');
    signal n_uc_d8 : unsigned(10 downto 0) := (others => '0');
    signal n_fr : unsigned(5 downto 0) := (others => '0');
    signal w222 : unsigned(5 downto 0);
    signal w223 : unsigned(0 downto 0);
    signal w224 : unsigned(5 downto 0);
    signal n_fr_d1 : unsigned(5 downto 0) := (others => '0');
    signal n_tb_b : unsigned(15 downto 0) := (others => '0');
    signal n_tb_b_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_tb_b_d2 : unsigned(15 downto 0) := (others => '0');
    signal n_sm_0 : unsigned(9 downto 0) := (others => '0');
    signal w225 : unsigned(5 downto 0);
    signal w226 : unsigned(3 downto 0);
    signal w227 : unsigned(9 downto 0);
    signal n_sm_1 : unsigned(7 downto 0) := (others => '0');
    signal w228 : unsigned(1 downto 0);
    signal w229 : unsigned(7 downto 0);
    signal n_sm : unsigned(6 downto 0) := (others => '0');
    signal w230 : unsigned(11 downto 0);
    signal w231 : unsigned(11 downto 0);
    signal w232 : unsigned(6 downto 0);
    signal n_lp : unsigned(14 downto 0) := (others => '0');
    signal w233 : unsigned(0 downto 0);
    signal w234 : unsigned(9 downto 0);
    signal w235 : unsigned(10 downto 0);
    signal w236 : unsigned(11 downto 0);
    signal w237 : unsigned(11 downto 0);
    signal w238 : unsigned(15 downto 0);
    signal w239 : unsigned(14 downto 0);
    signal n_dz : unsigned(14 downto 0) := (others => '0');
    signal w240 : unsigned(13 downto 0);
    signal w241 : unsigned(14 downto 0);
    signal n_le : unsigned(15 downto 0) := (others => '0');
    signal w242 : unsigned(15 downto 0);
    signal n_xoxxxxxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_xoxxxxxxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_dn : unsigned(10 downto 0) := (others => '0');
    signal w243 : unsigned(13 downto 0);
    signal w244 : unsigned(0 downto 0);
    signal w245 : unsigned(1 downto 0);
    signal w246 : unsigned(0 downto 0);
    signal w247 : unsigned(10 downto 0);
    signal n_in : unsigned(0 downto 0) := (others => '0');
    signal w248 : unsigned(0 downto 0);
    signal w249 : unsigned(0 downto 0);
    signal n_in_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d12 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d13 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d14 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d15 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d16 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d17 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d18 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d19 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d20 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d21 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d22 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d23 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d24 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d25 : unsigned(0 downto 0) := (others => '0');
    signal n_in_d26 : unsigned(0 downto 0) := (others => '0');
    signal n_kw_0 : unsigned(14 downto 0) := (others => '0');
    signal w250 : unsigned(11 downto 0);
    signal w251 : unsigned(10 downto 0);
    signal w252 : unsigned(3 downto 0);
    signal w253 : unsigned(14 downto 0);
    signal n_kw_1 : unsigned(13 downto 0) := (others => '0');
    signal w254 : unsigned(2 downto 0);
    signal w255 : unsigned(13 downto 0);
    signal n_ev : unsigned(13 downto 0) := (others => '0');
    signal w256 : unsigned(15 downto 0);
    signal w257 : unsigned(13 downto 0);
    signal n_dq : unsigned(7 downto 0) := (others => '0');
    signal w258 : unsigned(10 downto 0);
    signal w259 : unsigned(9 downto 0);
    signal w260 : unsigned(0 downto 0);
    signal w261 : unsigned(0 downto 0);
    signal w262 : unsigned(0 downto 0);
    signal w263 : unsigned(0 downto 0);
    signal w264 : unsigned(1 downto 0);
    signal w265 : unsigned(9 downto 0);
    signal w266 : unsigned(7 downto 0);
    signal n_dq_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_dq_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_dq_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_dq_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_dq_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_dq_d6 : unsigned(7 downto 0) := (others => '0');
    signal n_dq_d7 : unsigned(7 downto 0) := (others => '0');
    signal n_dq_d8 : unsigned(7 downto 0) := (others => '0');
    signal n_dq_d9 : unsigned(7 downto 0) := (others => '0');
    signal n_dq_d10 : unsigned(7 downto 0) := (others => '0');
    signal n_dq_d11 : unsigned(7 downto 0) := (others => '0');
    signal n_dq_d12 : unsigned(7 downto 0) := (others => '0');
    signal n_dq_d13 : unsigned(7 downto 0) := (others => '0');
    signal n_dq_d14 : unsigned(7 downto 0) := (others => '0');
    signal n_dq_d15 : unsigned(7 downto 0) := (others => '0');
    signal n_dq_d16 : unsigned(7 downto 0) := (others => '0');
    signal n_dq_d17 : unsigned(7 downto 0) := (others => '0');
    signal n_ix_w : unsigned(0 downto 0) := (others => '0');
    signal r_ix_k : unsigned(3 downto 0) := (others => '0');
    signal r_ix_w : unsigned(6 downto 0) := (others => '0');
    signal n_kw : unsigned(13 downto 0) := (others => '0');
    signal w267 : unsigned(17 downto 0);
    signal w268 : unsigned(17 downto 0);
    signal w269 : unsigned(13 downto 0);
    signal n_vz_q : unsigned(5 downto 0) := (others => '0');
    signal w270 : unsigned(9 downto 0);
    signal w271 : unsigned(5 downto 0);
    signal w272 : unsigned(0 downto 0);
    signal w273 : unsigned(0 downto 0);
    signal w274 : unsigned(5 downto 0);
    signal n_vz_r : unsigned(9 downto 0) := (others => '0');
    signal n_vz_r_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_vz_r_d2 : unsigned(9 downto 0) := (others => '0');
    signal n_vz_k : unsigned(2 downto 0) := (others => '0');
    signal w275 : unsigned(3 downto 0);
    signal w276 : unsigned(2 downto 0);
    signal w277 : unsigned(4 downto 0);
    signal w278 : unsigned(2 downto 0);
    signal n_vz_k_d1 : unsigned(2 downto 0) := (others => '0');
    signal n_vz_k_d2 : unsigned(2 downto 0) := (others => '0');
    signal n_vz_k_d3 : unsigned(2 downto 0) := (others => '0');
    signal n_vz_k_d4 : unsigned(2 downto 0) := (others => '0');
    signal n_vz_k_d5 : unsigned(2 downto 0) := (others => '0');
    signal n_u1 : unsigned(11 downto 0) := (others => '0');
    signal w279 : unsigned(11 downto 0);
    signal w280 : unsigned(13 downto 0);
    signal w281 : unsigned(14 downto 0);
    signal w282 : unsigned(11 downto 0);
    signal n_vz_s_0 : unsigned(10 downto 0) := (others => '0');
    signal w283 : unsigned(10 downto 0);
    signal n_vz_s_1 : unsigned(3 downto 0) := (others => '0');
    signal w284 : unsigned(3 downto 0);
    signal n_ue : unsigned(21 downto 0) := (others => '0');
    signal r_ue : unsigned(21 downto 0) := (others => '0');
    signal r_ue_l : std_logic := '0';
    signal n_vz_s : unsigned(11 downto 0) := (others => '0');
    signal w285 : unsigned(11 downto 0);
    signal w286 : unsigned(11 downto 0);
    signal n_uu : unsigned(11 downto 0) := (others => '0');
    signal w287 : unsigned(11 downto 0);
    signal w288 : unsigned(11 downto 0);
    signal n_uu_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_uu_d2 : unsigned(11 downto 0) := (others => '0');
    signal n_uu_d3 : unsigned(11 downto 0) := (others => '0');
    signal n_uu_d4 : unsigned(11 downto 0) := (others => '0');
    signal n_uu_d5 : unsigned(11 downto 0) := (others => '0');
    signal n_uu_d6 : unsigned(11 downto 0) := (others => '0');
    signal n_vz_t : unsigned(6 downto 0) := (others => '0');
    signal w289 : unsigned(13 downto 0);
    signal w290 : unsigned(14 downto 0);
    signal w291 : unsigned(6 downto 0);
    signal n_vz_b : unsigned(10 downto 0) := (others => '0');
    signal w292 : unsigned(9 downto 0);
    signal w293 : unsigned(10 downto 0);
    signal n_vz_m : unsigned(10 downto 0) := (others => '0');
    signal w294 : unsigned(10 downto 0);
    signal n_vz_a : unsigned(16 downto 0) := (others => '0');
    signal w295 : unsigned(14 downto 0);
    signal w296 : unsigned(0 downto 0);
    signal w297 : unsigned(14 downto 0);
    signal w298 : unsigned(16 downto 0);
    signal w299 : unsigned(0 downto 0);
    signal w300 : unsigned(16 downto 0);
    signal n_vz : unsigned(15 downto 0) := (others => '0');
    signal w301 : unsigned(17 downto 0);
    signal w302 : unsigned(0 downto 0);
    signal w303 : unsigned(17 downto 0);
    signal w304 : unsigned(15 downto 0);
    signal n_v1 : unsigned(11 downto 0) := (others => '0');
    signal w305 : unsigned(16 downto 0);
    signal w306 : unsigned(11 downto 0);
    signal n_rw : unsigned(9 downto 0) := (others => '0');
    signal w307 : unsigned(3 downto 0);
    signal w308 : unsigned(10 downto 0);
    signal w309 : unsigned(6 downto 0);
    signal w310 : unsigned(11 downto 0);
    signal w311 : unsigned(3 downto 0);
    signal w312 : unsigned(0 downto 0);
    signal w313 : unsigned(9 downto 0);
    signal w314 : unsigned(9 downto 0);
    signal w315 : unsigned(0 downto 0);
    signal w316 : unsigned(11 downto 0);
    signal w317 : unsigned(11 downto 0);
    signal w318 : unsigned(9 downto 0);
    signal n_rw_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_vv : unsigned(12 downto 0) := (others => '0');
    signal w319 : unsigned(12 downto 0);
    signal n_xoxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_xoxxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_rd : unsigned(8 downto 0) := (others => '0');
    signal w320 : unsigned(8 downto 0);
    signal w321 : unsigned(0 downto 0);
    signal w322 : unsigned(8 downto 0);
    signal n_c_u : unsigned(13 downto 0) := (others => '0');
    signal w323 : unsigned(1 downto 0);
    signal w324 : unsigned(0 downto 0);
    signal w325 : unsigned(3 downto 0);
    signal w326 : unsigned(2 downto 0);
    signal w327 : unsigned(14 downto 0);
    signal w328 : unsigned(13 downto 0);
    signal n_c_v : unsigned(13 downto 0) := (others => '0');
    signal w329 : unsigned(1 downto 0);
    signal w330 : unsigned(0 downto 0);
    signal w331 : unsigned(3 downto 0);
    signal w332 : unsigned(2 downto 0);
    signal w333 : unsigned(14 downto 0);
    signal w334 : unsigned(13 downto 0);
    signal n_c_cu : unsigned(11 downto 0) := (others => '0');
    signal w335 : unsigned(10 downto 0);
    signal w336 : unsigned(1 downto 0);
    signal w337 : unsigned(0 downto 0);
    signal w338 : unsigned(4 downto 0);
    signal w339 : unsigned(3 downto 0);
    signal w340 : unsigned(12 downto 0);
    signal w341 : unsigned(11 downto 0);
    signal n_c_cv : unsigned(10 downto 0) := (others => '0');
    signal w342 : unsigned(10 downto 0);
    signal w343 : unsigned(2 downto 0);
    signal w344 : unsigned(0 downto 0);
    signal w345 : unsigned(4 downto 0);
    signal w346 : unsigned(4 downto 0);
    signal w347 : unsigned(11 downto 0);
    signal w348 : unsigned(10 downto 0);
    signal n_r1 : unsigned(0 downto 0) := (others => '0');
    signal w349 : unsigned(0 downto 0);
    signal w350 : unsigned(0 downto 0);
    signal w351 : unsigned(0 downto 0);
    signal w352 : unsigned(0 downto 0);
    signal n_r1_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_r1_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_r1_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_r1_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_r1_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_r1_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_r1_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_r1_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_r1_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_r1_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_r1_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_r1_d12 : unsigned(0 downto 0) := (others => '0');
    signal n_r1_d13 : unsigned(0 downto 0) := (others => '0');
    signal n_r2 : unsigned(0 downto 0) := (others => '0');
    signal w353 : unsigned(9 downto 0);
    signal w354 : unsigned(0 downto 0);
    signal w355 : unsigned(0 downto 0);
    signal w356 : unsigned(0 downto 0);
    signal w357 : unsigned(0 downto 0);
    signal w358 : unsigned(0 downto 0);
    signal w359 : unsigned(0 downto 0);
    signal n_r2_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_r2_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_r2_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_r2_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_r2_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_r2_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_r2_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_r2_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_r2_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_r2_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_r2_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_r2_d12 : unsigned(0 downto 0) := (others => '0');
    signal n_r2_d13 : unsigned(0 downto 0) := (others => '0');
    signal n_c_ve : unsigned(5 downto 0) := (others => '0');
    signal w360 : unsigned(11 downto 0);
    signal w361 : unsigned(5 downto 0);
    signal w362 : unsigned(5 downto 0);
    signal w363 : unsigned(0 downto 0);
    signal w364 : unsigned(0 downto 0);
    signal w365 : unsigned(6 downto 0);
    signal w366 : unsigned(5 downto 0);
    signal w367 : unsigned(5 downto 0);
    signal n_c_vo : unsigned(5 downto 0) := (others => '0');
    signal w368 : unsigned(5 downto 0);
    signal w369 : unsigned(5 downto 0);
    signal n_c_vf : unsigned(4 downto 0) := (others => '0');
    signal w370 : unsigned(0 downto 0);
    signal w371 : unsigned(6 downto 0);
    signal w372 : unsigned(6 downto 0);
    signal w373 : unsigned(0 downto 0);
    signal w374 : unsigned(3 downto 0);
    signal w375 : unsigned(3 downto 0);
    signal w376 : unsigned(0 downto 0);
    signal w377 : unsigned(3 downto 0);
    signal w378 : unsigned(0 downto 0);
    signal w379 : unsigned(4 downto 0);
    signal n_c_vf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_ue : unsigned(5 downto 0) := (others => '0');
    signal w380 : unsigned(11 downto 0);
    signal w381 : unsigned(5 downto 0);
    signal w382 : unsigned(5 downto 0);
    signal w383 : unsigned(0 downto 0);
    signal w384 : unsigned(0 downto 0);
    signal w385 : unsigned(6 downto 0);
    signal w386 : unsigned(5 downto 0);
    signal w387 : unsigned(5 downto 0);
    signal n_c_uo : unsigned(5 downto 0) := (others => '0');
    signal w388 : unsigned(5 downto 0);
    signal w389 : unsigned(5 downto 0);
    signal n_c_uf : unsigned(4 downto 0) := (others => '0');
    signal w390 : unsigned(0 downto 0);
    signal w391 : unsigned(6 downto 0);
    signal w392 : unsigned(6 downto 0);
    signal w393 : unsigned(0 downto 0);
    signal w394 : unsigned(3 downto 0);
    signal w395 : unsigned(3 downto 0);
    signal w396 : unsigned(0 downto 0);
    signal w397 : unsigned(3 downto 0);
    signal w398 : unsigned(0 downto 0);
    signal w399 : unsigned(4 downto 0);
    signal n_c_uf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qe : unsigned(3 downto 0) := (others => '0');
    signal w400 : unsigned(9 downto 0);
    signal w401 : unsigned(3 downto 0);
    signal w402 : unsigned(3 downto 0);
    signal w403 : unsigned(0 downto 0);
    signal w404 : unsigned(0 downto 0);
    signal w405 : unsigned(4 downto 0);
    signal w406 : unsigned(3 downto 0);
    signal w407 : unsigned(3 downto 0);
    signal n_c_qo : unsigned(3 downto 0) := (others => '0');
    signal w408 : unsigned(3 downto 0);
    signal w409 : unsigned(3 downto 0);
    signal n_c_qf : unsigned(4 downto 0) := (others => '0');
    signal w410 : unsigned(0 downto 0);
    signal w411 : unsigned(4 downto 0);
    signal w412 : unsigned(4 downto 0);
    signal w413 : unsigned(0 downto 0);
    signal w414 : unsigned(3 downto 0);
    signal w415 : unsigned(3 downto 0);
    signal w416 : unsigned(0 downto 0);
    signal w417 : unsigned(3 downto 0);
    signal w418 : unsigned(0 downto 0);
    signal w419 : unsigned(4 downto 0);
    signal n_c_qf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pe : unsigned(4 downto 0) := (others => '0');
    signal w420 : unsigned(10 downto 0);
    signal w421 : unsigned(4 downto 0);
    signal w422 : unsigned(4 downto 0);
    signal w423 : unsigned(0 downto 0);
    signal w424 : unsigned(0 downto 0);
    signal w425 : unsigned(5 downto 0);
    signal w426 : unsigned(4 downto 0);
    signal w427 : unsigned(4 downto 0);
    signal n_c_po : unsigned(4 downto 0) := (others => '0');
    signal w428 : unsigned(4 downto 0);
    signal w429 : unsigned(4 downto 0);
    signal n_c_pf : unsigned(4 downto 0) := (others => '0');
    signal w430 : unsigned(0 downto 0);
    signal w431 : unsigned(5 downto 0);
    signal w432 : unsigned(5 downto 0);
    signal w433 : unsigned(0 downto 0);
    signal w434 : unsigned(3 downto 0);
    signal w435 : unsigned(3 downto 0);
    signal w436 : unsigned(0 downto 0);
    signal w437 : unsigned(3 downto 0);
    signal w438 : unsigned(0 downto 0);
    signal w439 : unsigned(4 downto 0);
    signal n_c_pf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_xoxxxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_st00 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st01 : unsigned(3 downto 0) := (others => '0');
    signal n_st10 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st11 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00 : unsigned(3 downto 0) := (others => '0');
    signal w440 : unsigned(0 downto 0);
    signal n_sc00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc01 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc11 : unsigned(3 downto 0) := (others => '0');
    signal n_l_yd0 : unsigned(4 downto 0) := (others => '0');
    signal w441 : unsigned(4 downto 0);
    signal n_l_yd1 : unsigned(4 downto 0) := (others => '0');
    signal w442 : unsigned(4 downto 0);
    signal n_l_cd0 : unsigned(4 downto 0) := (others => '0');
    signal w443 : unsigned(4 downto 0);
    signal n_l_cd1 : unsigned(4 downto 0) := (others => '0');
    signal w444 : unsigned(4 downto 0);
    signal n_l_ym0 : unsigned(8 downto 0) := (others => '0');
    signal w445 : unsigned(9 downto 0);
    signal w446 : unsigned(8 downto 0);
    signal n_l_ym1 : unsigned(8 downto 0) := (others => '0');
    signal w447 : unsigned(9 downto 0);
    signal w448 : unsigned(8 downto 0);
    signal n_l_cm0 : unsigned(8 downto 0) := (others => '0');
    signal w449 : unsigned(9 downto 0);
    signal w450 : unsigned(8 downto 0);
    signal n_l_cm1 : unsigned(8 downto 0) := (others => '0');
    signal w451 : unsigned(9 downto 0);
    signal w452 : unsigned(8 downto 0);
    signal n_l_yh0 : unsigned(7 downto 0) := (others => '0');
    signal w453 : unsigned(7 downto 0);
    signal w454 : unsigned(9 downto 0);
    signal w455 : unsigned(7 downto 0);
    signal n_l_yh0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh1 : unsigned(7 downto 0) := (others => '0');
    signal w456 : unsigned(7 downto 0);
    signal w457 : unsigned(9 downto 0);
    signal w458 : unsigned(7 downto 0);
    signal n_l_ch0 : unsigned(7 downto 0) := (others => '0');
    signal w459 : unsigned(7 downto 0);
    signal w460 : unsigned(9 downto 0);
    signal w461 : unsigned(7 downto 0);
    signal n_l_ch0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch1 : unsigned(7 downto 0) := (others => '0');
    signal w462 : unsigned(7 downto 0);
    signal w463 : unsigned(9 downto 0);
    signal w464 : unsigned(7 downto 0);
    signal n_l_ye : unsigned(8 downto 0) := (others => '0');
    signal w465 : unsigned(8 downto 0);
    signal n_l_ce : unsigned(8 downto 0) := (others => '0');
    signal w466 : unsigned(8 downto 0);
    signal n_xoxxxxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_h : unsigned(7 downto 0) := (others => '0');
    signal w467 : unsigned(4 downto 0);
    signal w468 : unsigned(0 downto 0);
    signal w469 : unsigned(0 downto 0);
    signal w470 : unsigned(0 downto 0);
    signal w471 : unsigned(7 downto 0);
    signal w472 : unsigned(8 downto 0);
    signal w473 : unsigned(7 downto 0);
    signal n_l_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w474 : unsigned(2 downto 0);
    signal w475 : unsigned(11 downto 0);
    signal n_l_yg_1 : unsigned(10 downto 0) := (others => '0');
    signal w476 : unsigned(1 downto 0);
    signal w477 : unsigned(10 downto 0);
    signal n_l_cg_0 : unsigned(11 downto 0) := (others => '0');
    signal w478 : unsigned(2 downto 0);
    signal w479 : unsigned(11 downto 0);
    signal n_l_cg_1 : unsigned(10 downto 0) := (others => '0');
    signal w480 : unsigned(1 downto 0);
    signal w481 : unsigned(10 downto 0);
    signal n_zz : unsigned(6 downto 0) := (others => '0');
    signal w482 : unsigned(0 downto 0);
    signal w483 : unsigned(0 downto 0);
    signal w484 : unsigned(0 downto 0);
    signal w485 : unsigned(5 downto 0);
    signal w486 : unsigned(6 downto 0);
    signal w487 : unsigned(0 downto 0);
    signal w488 : unsigned(0 downto 0);
    signal w489 : unsigned(0 downto 0);
    signal w490 : unsigned(0 downto 0);
    signal w491 : unsigned(6 downto 0);
    signal n_zl : unsigned(6 downto 0) := (others => '0');
    signal w492 : unsigned(0 downto 0);
    signal w493 : unsigned(0 downto 0);
    signal w494 : unsigned(5 downto 0);
    signal w495 : unsigned(6 downto 0);
    signal w496 : unsigned(0 downto 0);
    signal w497 : unsigned(0 downto 0);
    signal w498 : unsigned(0 downto 0);
    signal w499 : unsigned(0 downto 0);
    signal w500 : unsigned(6 downto 0);
    signal w501 : unsigned(6 downto 0);
    signal n_a4g : unsigned(4 downto 0) := (others => '0');
    signal w502 : unsigned(0 downto 0);
    signal w503 : unsigned(0 downto 0);
    signal w504 : unsigned(0 downto 0);
    signal w505 : unsigned(4 downto 0);
    signal n_a4g_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_a4g_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_fi : unsigned(5 downto 0) := (others => '0');
    signal w506 : unsigned(8 downto 0);
    signal w507 : unsigned(0 downto 0);
    signal w508 : unsigned(1 downto 0);
    signal w509 : unsigned(0 downto 0);
    signal w510 : unsigned(5 downto 0);
    signal n_xoxxxxxxxxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_gi : unsigned(4 downto 0) := (others => '0');
    signal w511 : unsigned(6 downto 0);
    signal w512 : unsigned(7 downto 0);
    signal w513 : unsigned(0 downto 0);
    signal w514 : unsigned(1 downto 0);
    signal w515 : unsigned(0 downto 0);
    signal w516 : unsigned(4 downto 0);
    signal n_gi_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_gi_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_gi_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_gi_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_gi_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_gi_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_gi_d7 : unsigned(4 downto 0) := (others => '0');
    signal n_l_yg : unsigned(8 downto 0) := (others => '0');
    signal w517 : unsigned(13 downto 0);
    signal w518 : unsigned(13 downto 0);
    signal w519 : unsigned(8 downto 0);
    signal n_l_cg : unsigned(8 downto 0) := (others => '0');
    signal w520 : unsigned(13 downto 0);
    signal w521 : unsigned(13 downto 0);
    signal w522 : unsigned(8 downto 0);
    signal n_ta_0 : unsigned(10 downto 0) := (others => '0');
    signal w523 : unsigned(6 downto 0);
    signal w524 : unsigned(6 downto 0);
    signal w525 : unsigned(3 downto 0);
    signal w526 : unsigned(10 downto 0);
    signal n_ta_1 : unsigned(6 downto 0) := (others => '0');
    signal w527 : unsigned(0 downto 0);
    signal w528 : unsigned(6 downto 0);
    signal n_tg_0 : unsigned(10 downto 0) := (others => '0');
    signal w529 : unsigned(9 downto 0);
    signal w530 : unsigned(10 downto 0);
    signal w531 : unsigned(6 downto 0);
    signal w532 : unsigned(3 downto 0);
    signal w533 : unsigned(10 downto 0);
    signal n_tg_1 : unsigned(6 downto 0) := (others => '0');
    signal w534 : unsigned(0 downto 0);
    signal w535 : unsigned(6 downto 0);
    signal n_fj : unsigned(5 downto 0) := (others => '0');
    signal w536 : unsigned(0 downto 0);
    signal w537 : unsigned(0 downto 0);
    signal w538 : unsigned(6 downto 0);
    signal w539 : unsigned(0 downto 0);
    signal w540 : unsigned(0 downto 0);
    signal w541 : unsigned(5 downto 0);
    signal n_l_y : unsigned(7 downto 0) := (others => '0');
    signal w542 : unsigned(9 downto 0);
    signal w543 : unsigned(7 downto 0);
    signal n_l_c : unsigned(7 downto 0) := (others => '0');
    signal w544 : unsigned(9 downto 0);
    signal w545 : unsigned(7 downto 0);
    signal n_ta : unsigned(5 downto 0) := (others => '0');
    signal w546 : unsigned(10 downto 0);
    signal w547 : unsigned(11 downto 0);
    signal w548 : unsigned(5 downto 0);
    signal n_tg : unsigned(6 downto 0) := (others => '0');
    signal w549 : unsigned(10 downto 0);
    signal w550 : unsigned(11 downto 0);
    signal w551 : unsigned(6 downto 0);
    signal n_fg : unsigned(5 downto 0) := (others => '0');
    signal w552 : unsigned(4 downto 0);
    signal w553 : unsigned(5 downto 0);
    signal n_gy : unsigned(6 downto 0) := (others => '0');
    signal w554 : unsigned(6 downto 0);
    signal w555 : unsigned(6 downto 0);
    signal n_ka : unsigned(7 downto 0) := (others => '0');
    signal w556 : unsigned(4 downto 0);
    signal w557 : unsigned(0 downto 0);
    signal w558 : unsigned(7 downto 0);
    signal n_ka_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_kb_0 : unsigned(11 downto 0) := (others => '0');
    signal w559 : unsigned(3 downto 0);
    signal w560 : unsigned(11 downto 0);
    signal n_kb_1 : unsigned(9 downto 0) := (others => '0');
    signal w561 : unsigned(1 downto 0);
    signal w562 : unsigned(9 downto 0);
    signal n_yr : unsigned(7 downto 0) := (others => '0');
    signal w563 : unsigned(7 downto 0);
    signal w564 : unsigned(3 downto 0);
    signal w565 : unsigned(7 downto 0);
    signal w566 : unsigned(7 downto 0);
    signal n_yr_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_yr_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_fh : unsigned(5 downto 0) := (others => '0');
    signal w567 : unsigned(5 downto 0);
    signal w568 : unsigned(5 downto 0);
    signal n_fh_d1 : unsigned(5 downto 0) := (others => '0');
    signal n_fh_d2 : unsigned(5 downto 0) := (others => '0');
    signal n_fh_d3 : unsigned(5 downto 0) := (others => '0');
    signal n_kb : unsigned(8 downto 0) := (others => '0');
    signal w569 : unsigned(13 downto 0);
    signal w570 : unsigned(13 downto 0);
    signal w571 : unsigned(8 downto 0);
    signal n_gg_0 : unsigned(10 downto 0) := (others => '0');
    signal w572 : unsigned(3 downto 0);
    signal w573 : unsigned(10 downto 0);
    signal n_gg_1 : unsigned(7 downto 0) := (others => '0');
    signal w574 : unsigned(1 downto 0);
    signal w575 : unsigned(7 downto 0);
    signal n_kt1 : unsigned(7 downto 0) := (others => '0');
    signal w576 : unsigned(9 downto 0);
    signal w577 : unsigned(0 downto 0);
    signal w578 : unsigned(7 downto 0);
    signal n_xoxxxxxxxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_gg : unsigned(6 downto 0) := (others => '0');
    signal w579 : unsigned(11 downto 0);
    signal w580 : unsigned(12 downto 0);
    signal w581 : unsigned(6 downto 0);
    signal n_kr : unsigned(7 downto 0) := (others => '0');
    signal w582 : unsigned(4 downto 0);
    signal w583 : unsigned(0 downto 0);
    signal w584 : unsigned(2 downto 0);
    signal w585 : unsigned(4 downto 0);
    signal w586 : unsigned(0 downto 0);
    signal w587 : unsigned(0 downto 0);
    signal w588 : unsigned(0 downto 0);
    signal w589 : unsigned(4 downto 0);
    signal w590 : unsigned(5 downto 0);
    signal w591 : unsigned(0 downto 0);
    signal w592 : unsigned(7 downto 0);
    signal n_sh_y_0 : unsigned(11 downto 0) := (others => '0');
    signal w593 : unsigned(3 downto 0);
    signal w594 : unsigned(11 downto 0);
    signal n_sh_y_1 : unsigned(10 downto 0) := (others => '0');
    signal w595 : unsigned(2 downto 0);
    signal w596 : unsigned(10 downto 0);
    signal n_sh_y : unsigned(7 downto 0) := (others => '0');
    signal w597 : unsigned(14 downto 0);
    signal w598 : unsigned(14 downto 0);
    signal w599 : unsigned(7 downto 0);
    signal n_sh_y_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_y_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_c_0 : unsigned(11 downto 0) := (others => '0');
    signal w600 : unsigned(4 downto 0);
    signal w601 : unsigned(3 downto 0);
    signal w602 : unsigned(11 downto 0);
    signal n_sh_c_1 : unsigned(7 downto 0) := (others => '0');
    signal w603 : unsigned(0 downto 0);
    signal w604 : unsigned(7 downto 0);
    signal n_gl : unsigned(7 downto 0) := (others => '0');
    signal w605 : unsigned(7 downto 0);
    signal n_sh_c : unsigned(7 downto 0) := (others => '0');
    signal w606 : unsigned(11 downto 0);
    signal w607 : unsigned(12 downto 0);
    signal w608 : unsigned(7 downto 0);
    signal n_gw : unsigned(7 downto 0) := (others => '0');
    signal w609 : unsigned(0 downto 0);
    signal w610 : unsigned(0 downto 0);
    signal w611 : unsigned(0 downto 0);
    signal w612 : unsigned(7 downto 0);
    signal n_sh_cs : unsigned(7 downto 0) := (others => '0');
    signal n_xoxxxxxxxxxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_sh_ys : unsigned(7 downto 0) := (others => '0');
    signal w613 : unsigned(0 downto 0);
    signal w614 : unsigned(8 downto 0);
    signal w615 : unsigned(0 downto 0);
    signal w616 : unsigned(0 downto 0);
    signal w617 : unsigned(7 downto 0);
    signal w618 : unsigned(0 downto 0);
    signal w619 : unsigned(7 downto 0);
    signal n_sh_ys_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_kg : unsigned(7 downto 0) := (others => '0');
    signal w620 : unsigned(0 downto 0);
    signal w621 : unsigned(5 downto 0);
    signal w622 : unsigned(6 downto 0);
    signal w623 : unsigned(0 downto 0);
    signal w624 : unsigned(4 downto 0);
    signal w625 : unsigned(6 downto 0);
    signal w626 : unsigned(8 downto 0);
    signal w627 : unsigned(0 downto 0);
    signal w628 : unsigned(7 downto 0);
    signal n_z_k : unsigned(7 downto 0) := (others => '0');
    signal w629 : unsigned(0 downto 0);
    signal w630 : unsigned(7 downto 0);
    signal n_z_k_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_k_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_k_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_z_l : unsigned(7 downto 0) := (others => '0');
    signal w631 : unsigned(0 downto 0);
    signal w632 : unsigned(7 downto 0);
    signal n_z_m : unsigned(7 downto 0) := (others => '0');
    signal w633 : unsigned(0 downto 0);
    signal w634 : unsigned(7 downto 0);
    signal n_z_a : unsigned(8 downto 0) := (others => '0');
    signal w635 : unsigned(8 downto 0);
    signal n_z_ca : unsigned(8 downto 0) := (others => '0');
    signal w636 : unsigned(8 downto 0);
    signal n_z_s : unsigned(9 downto 0) := (others => '0');
    signal w637 : unsigned(8 downto 0);
    signal w638 : unsigned(9 downto 0);
    signal n_z_c : unsigned(7 downto 0) := (others => '0');
    signal w639 : unsigned(8 downto 0);
    signal w640 : unsigned(9 downto 0);
    signal w641 : unsigned(6 downto 0);
    signal w642 : unsigned(7 downto 0);
    signal n_z_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_3 : unsigned(11 downto 0) := (others => '0');
    signal w643 : unsigned(10 downto 0);
    signal w644 : unsigned(11 downto 0);
    signal n_z_0 : unsigned(8 downto 0) := (others => '0');
    signal w645 : unsigned(8 downto 0);
    signal n_xoxxxxxxxxxxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_oy : unsigned(9 downto 0) := (others => '0');
    signal w646 : unsigned(12 downto 0);
    signal w647 : unsigned(12 downto 0);
    signal w648 : unsigned(9 downto 0);
    signal w649 : unsigned(12 downto 0);
    signal w650 : unsigned(9 downto 0);
    signal w651 : unsigned(0 downto 0);
    signal w652 : unsigned(6 downto 0);
    signal w653 : unsigned(9 downto 0);
    signal n_ou : unsigned(9 downto 0) := (others => '0');
    signal w654 : unsigned(0 downto 0);
    signal w655 : unsigned(6 downto 0);
    signal w656 : unsigned(7 downto 0);
    signal w657 : unsigned(0 downto 0);
    signal w658 : unsigned(0 downto 0);
    signal w659 : unsigned(6 downto 0);
    signal w660 : unsigned(0 downto 0);
    signal w661 : unsigned(0 downto 0);
    signal w662 : unsigned(9 downto 0);
    signal w663 : unsigned(9 downto 0);
    signal w664 : unsigned(9 downto 0);
    signal n_ov : unsigned(9 downto 0) := (others => '0');
    signal w665 : unsigned(6 downto 0);
    signal w666 : unsigned(7 downto 0);
    signal w667 : unsigned(0 downto 0);
    signal w668 : unsigned(0 downto 0);
    signal w669 : unsigned(6 downto 0);
    signal w670 : unsigned(0 downto 0);
    signal w671 : unsigned(0 downto 0);
    signal w672 : unsigned(9 downto 0);
    signal w673 : unsigned(9 downto 0);
    signal w674 : unsigned(9 downto 0);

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
    o_tc_a <= c_ow and c_ir(4) and c_ir(0);
    o_tc_d <= c_ow and c_ir(3) and c_ir(2);
    o_yl <= c_ow and c_ir(4) and c_ir(1);
    o_ns <= c_ow and c_ir(5) and c_ir(0);
    o_nc <= c_ow and c_ir(4) and c_ir(2);
    o_ks <= c_ow and c_ir(5) and c_ir(1);
    o_ro <= c_ow and c_ir(6) and c_ir(0);
    o_lw <= c_ow and c_ir(4) and c_ir(3);
    o_kt <= c_ow and c_ir(5) and c_ir(2);
    o_u0 <= c_ow and c_ir(6) and c_ir(1);
    o_cv <= c_ow and c_ir(7) and c_ir(0);
    o_v0 <= c_ow and c_ir(5) and c_ir(3);
    o_ue_0 <= c_ow and c_ir(6) and c_ir(2);
    o_ue_s <= c_ow and c_ir(7) and c_ir(1);
    o_ve <= c_ow and c_ir(8) and c_ir(0);
    o_nw <= c_ow and c_ir(5) and c_ir(4);
    o_hb <= c_ow and c_ir(6) and c_ir(3);
    o_a4 <= c_ow and c_ir(7) and c_ir(2);
    o_wt <= c_ow and c_ir(8) and c_ir(1);
    o_fox <= c_ow and c_ir(6) and c_ir(4);
    o_go <= c_ow and c_ir(7) and c_ir(3);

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

    s_rb(0) <= registers_in(6)(1) when rising_edge(clk);
    s_li(0) <= registers_in(6)(0) when rising_edge(clk);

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
    r_ix_v <= r_ix_x + f_sx(r_ix_s, 15);
    n_ix <= r_ix_x(14 downto 4);
    w70 <= n_ix(5 downto 0);
    w71 <= n_ix(10 downto 6);
    w72 <= n_xo(0 downto 0);
    w73 <= w71 & w72;
    w74 <= n_tc(5 downto 0);
    w75 <= n_if_d1(3 downto 0);
    w76 <= f_row(w74, '1', w75, '0', 10);
    w77 <= n_if_d1(5 downto 4);
    w78 <= f_row(w74, '1', w77, '0', 8);
    w79 <= n_cm_1 & "0000";
    w80 <= f_sx(n_cm_0, 12) + w79;
    w81 <= w80(11 downto 4);
    w82 <= n_xox(0 downto 0);
    w83 <= p_yl when w82(0) = '1' else n_xx;
    w84 <= n_tc_d2(15 downto 6);
    w85 <= w84 & "0";
    w86 <= f_sx(w85, 12) + f_sx(n_cm, 12);
    w87 <= w86(10 downto 0);
    w88 <= f_sx(n_xy, 13) - f_sx(n_ce, 13);
    w89 <= n_ao(12 downto 12);
    w90 <= n_xoxxxxxx(0 downto 0);
    w91 <= w89 when w90(0) = '1' else n_sxx;
    w92 <= n_ao(12 downto 12);
    w93 <= n_ao xor (12 downto 0 => w92(0));
    w94 <= w93(11 downto 0);
    w95 <= n_ao(12 downto 12);
    w96 <= n_xoxxxxx(0 downto 0);
    w97 <= w95 when w96(0) = '1' else n_syx;
    w98 <= n_am(3 downto 0);
    w99 <= "00000000";
    w100 <= w98 & w99;
    w101 <= n_am(11 downto 4);
    w102 <= "0";
    w103 <= "1" when w101 = f_zx(w102, 8) else "0";
    w104 <= w100 when w103(0) = '1' else n_am;
    w105 <= w104(7 downto 0);
    w106 <= "0000";
    w107 <= w105 & w106;
    w108 <= w104(11 downto 8);
    w109 <= "0";
    w110 <= "1" when w108 = f_zx(w109, 4) else "0";
    w111 <= w107 when w110(0) = '1' else w104;
    w112 <= w103 & w110;
    w113 <= n_la_x1(9 downto 0);
    w114 <= "00";
    w115 <= w113 & w114;
    w116 <= n_la_x1(11 downto 10);
    w117 <= "0";
    w118 <= "1" when w116 = f_zx(w117, 2) else "0";
    w119 <= w115 when w118(0) = '1' else n_la_x1;
    w120 <= w119(10 downto 0);
    w121 <= "0";
    w122 <= w120 & w121;
    w123 <= w119(11 downto 11);
    w124 <= "0";
    w125 <= "1" when w123 = w124 else "0";
    w126 <= w122 when w125(0) = '1' else w119;
    w127 <= w126(11 downto 1);
    w128 <= w118 & w125;
    w129 <= n_la_x3(9 downto 0);
    w130 <= w129(9 downto 4);
    with w130 select w131 <= "0000011" when "000000", "0001010" when "000001", "0010001" when "000010", "0010111" when "000011", "0011100" when "000100", "0100010" when "000101", "0100111" when "000110", "0101100" when "000111", "0110000" when "001000", "0110100" when "001001", "0111000" when "001010", "0111100" when "001011", "1000000" when "001100", "1000011" when "001101", "1000110" when "001110", "1001000" when "001111", "1001011" when "010000", "1001101" when "010001", "1001111" when "010010", "1010001" when "010011", "1010011" when "010100", "1010100" when "010101", "1010101" when "010110", "1010110" when "010111", "1010111" when "011000", "1010111" when "011001", "1011000" when "011010", "1011000" when "011011", "1011000" when "011100", "1011000" when "011101", "1011000" when "011110", "1010111" when "011111", "1010111" when "100000", "1010110" when "100001", "1010101" when "100010", "1010100" when "100011", "1010011" when "100100", "1010001" when "100101", "1010000" when "100110", "1001110" when "100111", "1001100" when "101000", "1001010" when "101001", "1001000" when "101010", "1000110" when "101011", "1000100" when "101100", "1000001" when "101101", "0111111" when "101110", "0111100" when "101111", "0111001" when "110000", "0110110" when "110001", "0110011" when "110010", "0110000" when "110011", "0101101" when "110100", "0101010" when "110101", "0100110" when "110110", "0100010" when "110111", "0011111" when "111000", "0011011" when "111001", "0010111" when "111010", "0010011" when "111011", "0001111" when "111100", "0001011" when "111101", "0000111" when "111110", "0000010" when "111111", (others => '0') when others;
    w132 <= w129(9 downto 7);
    w133 <= w129(3 downto 1);
    w134 <= w132 & w133;
    with w134 select w135 <= "101" when "000000", "110" when "000001", "111" when "000010", "000" when "000011", "000" when "000100", "001" when "000101", "010" when "000110", "011" when "000111", "110" when "001000", "111" when "001001", "111" when "001010", "000" when "001011", "000" when "001100", "001" when "001101", "001" when "001110", "010" when "001111", "111" when "010000", "000" when "010001", "000" when "010010", "000" when "010011", "000" when "010100", "000" when "010101", "000" when "010110", "001" when "010111", "000" when "011000", "000" when "011001", "000" when "011010", "000" when "011011", "000" when "011100", "000" when "011101", "000" when "011110", "000" when "011111", "001" when "100000", "000" when "100001", "000" when "100010", "000" when "100011", "000" when "100100", "000" when "100101", "000" when "100110", "111" when "100111", "001" when "101000", "001" when "101001", "000" when "101010", "000" when "101011", "000" when "101100", "000" when "101101", "111" when "101110", "111" when "101111", "001" when "110000", "001" when "110001", "001" when "110010", "000" when "110011", "000" when "110100", "111" when "110101", "111" when "110110", "111" when "110111", "010" when "111000", "001" when "111001", "001" when "111010", "000" when "111011", "000" when "111100", "111" when "111101", "111" when "111110", "110" when "111111", (others => '0') when others;
    w136 <= n_la_s1_d1 & n_la_s3;
    w137 <= not w136;
    w138 <= w137 & w129;
    w139 <= f_zx(n_la_k, 8) + f_sx(n_la_c, 8);
    w140 <= f_zx(n_la_v_d1, 16) + f_sx(n_la_kc, 16);
    w141 <= w140(13 downto 0);
    w142 <= f_zx(n_la, 15) - f_zx(n_la_d1, 15);
    w143 <= n_xoxx(0 downto 0);
    w144 <= w142 when w143(0) = '1' else n_dt;
    w145 <= n_dt(14 downto 14);
    w146 <= n_la_d2 when w145(0) = '1' else n_la_d1;
    w147 <= n_xoxxxx(0 downto 0);
    w148 <= w146 when w147(0) = '1' else n_lm;
    w149 <= "0";
    w150 <= n_dt(14 downto 14);
    w151 <= n_dt xor (14 downto 0 => w150(0));
    w152 <= w151(13 downto 0);
    w153 <= w152(13 downto 1);
    w154 <= w153(12 downto 11);
    w155 <= "0" when w154 = 0 else "1";
    w156 <= (others => '0') when w149(0) = '1' else (others => '1') when w155(0) = '1' else f_zx(w153, 11);
    w157 <= "0";
    w158 <= n_dt(14 downto 14);
    w159 <= n_dt xor (14 downto 0 => w158(0));
    w160 <= w159(13 downto 0);
    w161 <= w160(13 downto 13);
    w162 <= "0" when w161 = 0 else "1";
    w163 <= (others => '0') when w157(0) = '1' else (others => '1') when w162(0) = '1' else f_zx(w160, 13);
    w164 <= n_dt(14 downto 14);
    w165 <= n_hy_a(10 downto 6);
    with w165 select w166 <= "1000000000" when "00000", "0111000011" when "00001", "0110001011" when "00010", "0101011001" when "00011", "0100101100" when "00100", "0100000011" when "00101", "0011100000" when "00110", "0011000000" when "00111", "0010100101" when "01000", "0010001101" when "01001", "0001111000" when "01010", "0001100110" when "01011", "0001010111" when "01100", "0001001010" when "01101", "0000111111" when "01110", "0000110101" when "01111", "0000101101" when "10000", "0000100110" when "10001", "0000100000" when "10010", "0000011011" when "10011", "0000010111" when "10100", "0000010011" when "10101", "0000010000" when "10110", "0000001110" when "10111", "0000001011" when "11000", "0000001010" when "11001", "0000001000" when "11010", "0000000111" when "11011", "0000000110" when "11100", "0000000101" when "11101", "0000000100" when "11110", "0000000011" when "11111", (others => '0') when others;
    w167 <= n_hy_a(10 downto 6);
    with w167 select w168 <= "111101" when "00000", "111000" when "00001", "110010" when "00010", "101101" when "00011", "101001" when "00100", "100011" when "00101", "100000" when "00110", "011011" when "00111", "011000" when "01000", "010101" when "01001", "010010" when "01010", "001111" when "01011", "001101" when "01100", "001011" when "01101", "001010" when "01110", "001000" when "01111", "000111" when "10000", "000110" when "10001", "000101" when "10010", "000100" when "10011", "000100" when "10100", "000011" when "10101", "000010" when "10110", "000011" when "10111", "000001" when "11000", "000010" when "11001", "000001" when "11010", "000001" when "11011", "000001" when "11100", "000001" when "11101", "000001" when "11110", "000000" when "11111", (others => '0') when others;
    w169 <= n_hy_a(5 downto 0);
    w170 <= n_hy_s(3 downto 0);
    w171 <= f_row(n_hy_f, '0', w170, '0', 10);
    w172 <= n_hy_s(5 downto 4);
    w173 <= f_row(n_hy_f, '0', w172, '0', 8);
    w174 <= "0";
    w175 <= n_tm(12 downto 6);
    w176 <= w174 & w175;
    w177 <= "1";
    w178 <= n_fo(12 downto 8);
    w179 <= w177 & p_ks & w178;
    w180 <= w176 when g_tb = '1' else w179;
    w181 <= n_hy_m_1 & "0000";
    w182 <= f_zx(n_hy_m_0, 12) + w181;
    w183 <= w182(11 downto 6);
    w184 <= n_tb_a(4 downto 0);
    w185 <= n_tm_d2(5 downto 0);
    w186 <= f_row(w184, '0', w185, '0', 11);
    w187 <= f_zx(n_hy_v_d2, 11) - f_zx(n_hy_m, 11);
    w188 <= w187(9 downto 0);
    w189 <= n_tb_a_d1(15 downto 5);
    w190 <= n_ti(10 downto 5);
    w191 <= f_zx(w189, 12) + f_zx(w190, 12);
    w192 <= f_zx(n_lm_d4, 15) + f_zx(n_hy, 15);
    w193 <= "0";
    w194 <= n_tq(11 downto 11);
    w195 <= n_tq(11 downto 11);
    w196 <= not w195;
    w197 <= n_tq(10 downto 0);
    w198 <= w193 & w194 & w196 & w197;
    w199 <= "1000000000000";
    w200 <= f_zx(w199, 12) - f_zx(w198, 12);
    w201 <= f_zx(w198, 13) when n_dg_d4(0) = '1' else f_zx(w200, 13);
    w202 <= f_zx(n_tt, 14);
    w203 <= w202 xor (13 downto 0 => n_syx_d12(0));
    w204 <= w203(13 downto 13);
    w205 <= w204 xor n_syx_d12;
    w206 <= w203(12 downto 0);
    w207 <= w205 & w206;
    w208 <= w207 xor (13 downto 0 => n_sxx_d13(0));
    w209 <= n_xoxxxxxxx(0 downto 0);
    w210 <= p_ns when w209(0) = '1' else p_nc;
    w211 <= f_row(n_be_d1, '0', n_mn, '0', 17);
    w212 <= n_pr_0(13 downto 0);
    w213 <= w212(12 downto 0);
    w214 <= w212(13 downto 13);
    w215 <= p_ns(0 downto 0);
    w216 <= w214 xor w215;
    w217 <= w213 xor (12 downto 0 => w216(0));
    w218 <= n_pr_0(13 downto 3);
    w219 <= n_xoxxxxxxxxx(0 downto 0);
    w220 <= not w219;
    w221 <= w218 when w220(0) = '1' else n_uc;
    w222 <= n_fo(7 downto 2);
    w223 <= n_xoxxxxxxxx(0 downto 0);
    w224 <= w222 when w223(0) = '1' else n_fr;
    w225 <= n_tb_b(5 downto 0);
    w226 <= n_fr_d1(3 downto 0);
    w227 <= f_row(w225, '0', w226, '0', 10);
    w228 <= n_fr_d1(5 downto 4);
    w229 <= f_row(w225, '0', w228, '0', 8);
    w230 <= n_sm_1 & "0000";
    w231 <= f_zx(n_sm_0, 12) + w230;
    w232 <= w231(11 downto 5);
    w233 <= "0";
    w234 <= n_tb_b_d2(15 downto 6);
    w235 <= w234 & "0";
    w236 <= f_sx(w235, 12) - f_zx(n_sm, 12);
    w237 <= f_zx(w233, 12) when p_ro(0) = '1' else w236;
    w238 <= f_zx(n_lr_d8, 16) + f_sx(w237, 16);
    w239 <= w238(14 downto 0);
    w240 <= "11101111011101";
    w241 <= f_zx(w240, 15) - n_lp;
    w242 <= f_zx(p_lw, 16) - f_zx(n_lp, 16);
    w243 <= n_dz(14 downto 1);
    w244 <= w243(13 downto 13);
    w245 <= w243(12 downto 11);
    w246 <= "0" when w245 = 0 else "1";
    w247 <= (others => '0') when w244(0) = '1' else (others => '1') when w246(0) = '1' else f_sx(w243, 11);
    w248 <= n_le(15 downto 15);
    w249 <= not w248;
    w250 <= n_dz(14 downto 3);
    w251 <= w250(10 downto 0);
    w252 <= p_kt(3 downto 0);
    w253 <= f_row(w251, '1', w252, '0', 15);
    w254 <= p_kt(6 downto 4);
    w255 <= f_row(w251, '1', w254, '0', 14);
    w256 <= f_sx(n_dz, 16) + f_zx(p_cv, 16);
    w257 <= w256(13 downto 0);
    w258 <= n_dz(14 downto 4);
    w259 <= w258(9 downto 0);
    w260 <= n_xoxxxxxxxxxxxxxx(0 downto 0);
    w261 <= w260 xor s_lp;
    w262 <= n_xoxxxxxxxxxxxxxxx(1 downto 1);
    w263 <= s_lp xor w262;
    w264 <= w261 & w263;
    w265 <= w259 + f_zx(w264, 10);
    w266 <= w265(9 downto 2);
    w267 <= n_kw_1 & "0000";
    w268 <= f_sx(n_kw_0, 18) + w267;
    w269 <= f_sx(w268(17 downto 3), 14);
    w270 <= n_ev(9 downto 0);
    w271 <= w270(8 downto 3);
    w272 <= w270(9 downto 9);
    w273 <= not w272;
    w274 <= w271 xor (5 downto 0 => w273(0));
    w275 <= n_ev(13 downto 10);
    w276 <= "100";
    w277 <= f_zx(w275, 5) + f_zx(w276, 5);
    w278 <= w277(2 downto 0);
    w279 <= n_uc_d8 & "0";
    w280 <= f_zx(w279, 14) - n_kw;
    w281 <= f_sx(w280, 15) + f_zx(p_u0, 15);
    w282 <= w281(11 downto 0);
    w283 <= f_sqr(n_vz_q, 0, 3, 11);
    w284 <= f_sqr(n_vz_q, 4, 5, 4);
    w285 <= n_vz_s_1 & "00000000";
    w286 <= f_zx(n_vz_s_0, 12) + w285;
    w287 <= n_ue(21 downto 10);
    w288 <= w287 when n_in_d2(0) = '1' else n_u1;
    w289 <= n_vz_s & "00";
    w290 <= f_zx(n_vz_s, 15) + f_zx(w289, 15);
    w291 <= w290(14 downto 8);
    w292 <= "1110110000";
    w293 <= f_zx(n_vz_r_d2, 11) + f_zx(w292, 11);
    w294 <= n_vz_b + f_zx(n_vz_t, 11);
    w295 <= n_vz_m & "0000";
    w296 <= n_vz_k_d4(2 downto 2);
    w297 <= w295 when w296(0) = '1' else f_zx(n_vz_m, 15);
    w298 <= w297 & "00";
    w299 <= n_vz_k_d4(1 downto 1);
    w300 <= w298 when w299(0) = '1' else f_zx(w297, 17);
    w301 <= n_vz_a & "0";
    w302 <= n_vz_k_d5(0 downto 0);
    w303 <= w301 when w302(0) = '1' else f_zx(n_vz_a, 18);
    w304 <= w303(17 downto 2);
    w305 <= f_zx(n_vz, 17) + f_zx(p_v0, 17);
    w306 <= w305(11 downto 0);
    w307 <= "1000";
    w308 <= n_vz(15 downto 5);
    w309 <= p_nw & "0000";
    w310 <= f_zx(w308, 12) - f_zx(w309, 12);
    w311 <= "1000";
    w312 <= "1" when signed(w310) < signed(f_zx(w311, 12)) else "0";
    w313 <= "1000000000";
    w314 <= "1000000000";
    w315 <= "1" when signed(f_zx(w314, 12)) < signed(w310) else "0";
    w316 <= f_zx(w313, 12) when w315(0) = '1' else w310;
    w317 <= f_zx(w307, 12) when w312(0) = '1' else w316;
    w318 <= f_sx(w317, 10);
    w319 <= p_ve when n_in_d8(0) = '1' else f_zx(n_v1, 13);
    w320 <= n_v1(8 downto 0);
    w321 <= n_v1(9 downto 9);
    w322 <= w320 xor (8 downto 0 => w321(0));
    w323 <= "11";
    w324 <= n_xoxxxxxxxxxx(0 downto 0);
    w325 <= "1100";
    w326 <= f_zx(w323, 3) when w324(0) = '1' else f_sx(w325, 3);
    w327 <= (f_zx(n_uu_d6, 14) & "1") + (f_sx(w326, 14) & w324);
    w328 <= w327(14 downto 1);
    w329 <= "11";
    w330 <= w324 xor s_lp;
    w331 <= "1100";
    w332 <= f_zx(w329, 3) when w330(0) = '1' else f_sx(w331, 3);
    w333 <= (f_zx(n_vv, 14) & "1") + (f_sx(w332, 14) & w330);
    w334 <= w333(14 downto 1);
    w335 <= n_uu_d6(11 downto 1);
    w336 <= "11";
    w337 <= n_xoxxxxxxxxxxx(1 downto 1);
    w338 <= "11000";
    w339 <= f_sx(w336, 4) when w337(0) = '1' else f_sx(w338, 4);
    w340 <= (f_zx(w335, 12) & "1") + (f_sx(w339, 12) & w337);
    w341 <= w340(12 downto 1);
    w342 <= n_vv(12 downto 2);
    w343 <= "101";
    w344 <= w337 xor s_lp;
    w345 <= "10110";
    w346 <= f_sx(w343, 5) when w344(0) = '1' else w345;
    w347 <= (w342 & "1") + (f_sx(w346, 11) & w344);
    w348 <= w347(11 downto 1);
    w349 <= "1" when f_zx(n_rd, 10) < n_rw_d1 else "0";
    w350 <= w349 and s_rb;
    w351 <= not n_in_d9;
    w352 <= w350 and w351;
    w353 <= n_rd & "0";
    w354 <= "1" when w353 < n_rw_d1 else "0";
    w355 <= w354 and s_rb;
    w356 <= not n_in_d9;
    w357 <= w355 and w356;
    w358 <= n_in_d9 and s_li;
    w359 <= w357 or w358;
    w360 <= n_c_v(11 downto 0);
    w361 <= w360(10 downto 5);
    w362 <= not w361;
    w363 <= w360(11 downto 11);
    w364 <= w360(4 downto 4);
    w365 <= f_zx(w361, 7) + f_zx(w364, 7);
    w366 <= w365(5 downto 0);
    w367 <= w362 when w363(0) = '1' else w366;
    w368 <= not w366;
    w369 <= w368 when w363(0) = '1' else w361;
    w370 <= "0";
    w371 <= w360(10 downto 4);
    w372 <= "1111111";
    w373 <= "1" when w371 = w372 else "0";
    w374 <= w360(3 downto 0);
    w375 <= f_zx(w370, 4) when w373(0) = '1' else w374;
    w376 <= w364 xor w363;
    w377 <= w375 xor (3 downto 0 => w376(0));
    w378 <= "1";
    w379 <= w377 & w378;
    w380 <= n_c_u(11 downto 0);
    w381 <= w380(10 downto 5);
    w382 <= not w381;
    w383 <= w380(11 downto 11);
    w384 <= w380(4 downto 4);
    w385 <= f_zx(w381, 7) + f_zx(w384, 7);
    w386 <= w385(5 downto 0);
    w387 <= w382 when w383(0) = '1' else w386;
    w388 <= not w386;
    w389 <= w388 when w383(0) = '1' else w381;
    w390 <= "0";
    w391 <= w380(10 downto 4);
    w392 <= "1111111";
    w393 <= "1" when w391 = w392 else "0";
    w394 <= w380(3 downto 0);
    w395 <= f_zx(w390, 4) when w393(0) = '1' else w394;
    w396 <= w384 xor w383;
    w397 <= w395 xor (3 downto 0 => w396(0));
    w398 <= "1";
    w399 <= w397 & w398;
    w400 <= n_c_cv(9 downto 0);
    w401 <= w400(8 downto 5);
    w402 <= not w401;
    w403 <= w400(9 downto 9);
    w404 <= w400(4 downto 4);
    w405 <= f_zx(w401, 5) + f_zx(w404, 5);
    w406 <= w405(3 downto 0);
    w407 <= w402 when w403(0) = '1' else w406;
    w408 <= not w406;
    w409 <= w408 when w403(0) = '1' else w401;
    w410 <= "0";
    w411 <= w400(8 downto 4);
    w412 <= "11111";
    w413 <= "1" when w411 = w412 else "0";
    w414 <= w400(3 downto 0);
    w415 <= f_zx(w410, 4) when w413(0) = '1' else w414;
    w416 <= w404 xor w403;
    w417 <= w415 xor (3 downto 0 => w416(0));
    w418 <= "1";
    w419 <= w417 & w418;
    w420 <= n_c_cu(10 downto 0);
    w421 <= w420(9 downto 5);
    w422 <= not w421;
    w423 <= w420(10 downto 10);
    w424 <= w420(4 downto 4);
    w425 <= f_zx(w421, 6) + f_zx(w424, 6);
    w426 <= w425(4 downto 0);
    w427 <= w422 when w423(0) = '1' else w426;
    w428 <= not w426;
    w429 <= w428 when w423(0) = '1' else w421;
    w430 <= "0";
    w431 <= w420(9 downto 4);
    w432 <= "111111";
    w433 <= "1" when w431 = w432 else "0";
    w434 <= w420(3 downto 0);
    w435 <= f_zx(w430, 4) when w433(0) = '1' else w434;
    w436 <= w424 xor w423;
    w437 <= w435 xor (3 downto 0 => w436(0));
    w438 <= "1";
    w439 <= w437 & w438;
    a_sr0 <= n_c_ve;
    a_sc0 <= n_c_ue;
    a_sc1 <= n_c_uo;
    a_sr1 <= n_c_vo;
    a_cr0 <= n_c_qe;
    a_cc0 <= n_c_pe;
    w440 <= n_xoxxxxxxxxxxxx(0 downto 0);
    a_cc1 <= n_c_po;
    a_cr1 <= n_c_qo;
    w441 <= f_zx(n_st01, 5) - f_zx(n_st00, 5);
    w442 <= f_zx(n_st11, 5) - f_zx(n_st10, 5);
    w443 <= f_sx(n_sc01, 5) - f_sx(n_sc00, 5);
    w444 <= f_sx(n_sc11, 5) - f_sx(n_sc10, 5);
    w445 <= f_row(n_l_yd0, '1', n_c_uf_d3, '0', 10);
    w446 <= w445(9 downto 1);
    w447 <= f_row(n_l_yd1, '1', n_c_uf_d3, '0', 10);
    w448 <= w447(9 downto 1);
    w449 <= f_row(n_l_cd0, '1', n_c_pf_d3, '0', 10);
    w450 <= w449(9 downto 1);
    w451 <= f_row(n_l_cd1, '1', n_c_pf_d3, '0', 10);
    w452 <= w451(9 downto 1);
    w453 <= n_st00_d2 & "0000";
    w454 <= f_zx(w453, 10) + f_sx(n_l_ym0, 10);
    w455 <= w454(7 downto 0);
    w456 <= n_st10_d2 & "0000";
    w457 <= f_zx(w456, 10) + f_sx(n_l_ym1, 10);
    w458 <= w457(7 downto 0);
    w459 <= n_sc00_d2 & "0000";
    w460 <= f_sx(w459, 10) + f_sx(n_l_cm0, 10);
    w461 <= w460(7 downto 0);
    w462 <= n_sc10_d2 & "0000";
    w463 <= f_sx(w462, 10) + f_sx(n_l_cm1, 10);
    w464 <= w463(7 downto 0);
    w465 <= f_zx(n_l_yh1, 9) - f_zx(n_l_yh0, 9);
    w466 <= f_sx(n_l_ch1, 9) - f_sx(n_l_ch0, 9);
    w467 <= n_dq_d16(4 downto 0);
    w468 <= "0";
    w469 <= "0";
    w470 <= "0";
    w471 <= w467 & w468 & w469 & w470;
    w472 <= f_zx(w471, 9) + f_zx(p_hb, 9);
    w473 <= w472(7 downto 0);
    w474 <= n_c_vf_d6(2 downto 0);
    w475 <= f_row(n_l_ye, '1', w474, '0', 12);
    w476 <= n_c_vf_d6(4 downto 3);
    w477 <= f_row(n_l_ye, '1', w476, '0', 11);
    w478 <= n_c_qf_d6(2 downto 0);
    w479 <= f_row(n_l_ce, '1', w478, '0', 12);
    w480 <= n_c_qf_d6(4 downto 3);
    w481 <= f_row(n_l_ce, '1', w480, '0', 11);
    w482 <= n_h(6 downto 6);
    w483 <= n_xoxxxxxxxxxxxxx(0 downto 0);
    w484 <= w482 xor w483;
    w485 <= n_h(5 downto 0);
    w486 <= w484 & w485;
    w487 <= n_h(7 downto 7);
    w488 <= n_h(6 downto 6);
    w489 <= w488 and w483;
    w490 <= w487 xor w489;
    w491 <= w486 xor (6 downto 0 => w490(0));
    w492 <= n_h(6 downto 6);
    w493 <= not w492;
    w494 <= n_h(5 downto 0);
    w495 <= w493 & w494;
    w496 <= n_h(7 downto 7);
    w497 <= n_h(6 downto 6);
    w498 <= w496 xor w497;
    w499 <= not w498;
    w500 <= w495 xor (6 downto 0 => w499(0));
    w501 <= not w500;
    w502 <= "0";
    w503 <= n_in_d17 or n_r1_d7;
    w504 <= w503 or n_r2_d7;
    w505 <= f_zx(w502, 5) when w504(0) = '1' else p_a4;
    w506 <= f_sx(n_dq_d17, 9) + f_sx(p_fox, 9);
    w507 <= w506(8 downto 8);
    w508 <= w506(7 downto 6);
    w509 <= "0" when w508 = 0 else "1";
    w510 <= (others => '0') when w507(0) = '1' else (others => '1') when w509(0) = '1' else f_sx(w506, 6);
    w511 <= n_dq_d17(7 downto 1);
    w512 <= f_sx(p_go, 8) - f_sx(w511, 8);
    w513 <= w512(7 downto 7);
    w514 <= w512(6 downto 5);
    w515 <= "0" when w514 = 0 else "1";
    w516 <= (others => '0') when w513(0) = '1' else (others => '1') when w515(0) = '1' else f_sx(w512, 5);
    w517 <= n_l_yg_1 & "000";
    w518 <= f_sx(n_l_yg_0, 14) + w517;
    w519 <= w518(13 downto 5);
    w520 <= n_l_cg_1 & "000";
    w521 <= f_sx(n_l_cg_0, 14) + w520;
    w522 <= w521(13 downto 5);
    w523 <= "1000000";
    w524 <= n_zz - w523;
    w525 <= n_a4g(3 downto 0);
    w526 <= f_row(w524, '1', w525, '0', 11);
    w527 <= n_a4g(4 downto 4);
    w528 <= f_row(w524, '1', w527, '0', 7);
    w529 <= n_zl & "000";
    w530 <= f_zx(w529, 11) - f_zx(n_zl, 11);
    w531 <= w530(10 downto 4);
    w532 <= n_a4g(3 downto 0);
    w533 <= f_row(w531, '1', w532, '0', 11);
    w534 <= n_a4g(4 downto 4);
    w535 <= f_row(w531, '1', w534, '0', 7);
    w536 <= "0";
    w537 <= n_xoxxxxxxxxxxxxxxxxx(0 downto 0);
    w538 <= f_zx(n_fi, 7) + f_zx(w537, 7);
    w539 <= w538(6 downto 6);
    w540 <= "0" when w539 = 0 else "1";
    w541 <= (others => '0') when w536(0) = '1' else (others => '1') when w540(0) = '1' else f_zx(w538, 6);
    w542 <= f_zx(n_l_yh0_d3, 10) + f_sx(n_l_yg, 10);
    w543 <= w542(7 downto 0);
    w544 <= f_sx(n_l_ch0_d3, 10) + f_sx(n_l_cg, 10);
    w545 <= w544(7 downto 0);
    w546 <= n_ta_1 & "0000";
    w547 <= f_sx(n_ta_0, 12) + f_sx(w546, 12);
    w548 <= f_sx(w547(11 downto 5), 6);
    w549 <= n_tg_1 & "0000";
    w550 <= f_sx(n_tg_0, 12) + f_sx(w549, 12);
    w551 <= f_sx(w550(11 downto 4), 7);
    w552 <= n_fj(5 downto 1);
    with w552 select w553 <= "111111" when "00000", "111111" when "00001", "111111" when "00010", "111111" when "00011", "111111" when "00100", "111111" when "00101", "111101" when "00110", "111100" when "00111", "111010" when "01000", "111001" when "01001", "110111" when "01010", "110101" when "01011", "110011" when "01100", "110001" when "01101", "101111" when "01110", "101101" when "01111", "101011" when "10000", "101000" when "10001", "100110" when "10010", "100100" when "10011", "100001" when "10100", "011111" when "10101", "011101" when "10110", "011010" when "10111", "011000" when "11000", "010110" when "11001", "010100" when "11010", "010010" when "11011", "010001" when "11100", "001111" when "11101", "001110" when "11110", "001100" when "11111", (others => '0') when others;
    w554 <= "1000000";
    w555 <= w554 - n_tg;
    w556 <= n_l_c(7 downto 3);
    w557 <= n_a4g_d2(3 downto 3);
    w558 <= f_sx(w556, 8) when w557(0) = '1' else n_l_c;
    w559 <= n_ta(3 downto 0);
    w560 <= f_row(n_l_y, '0', w559, '0', 12);
    w561 <= n_ta(5 downto 4);
    w562 <= f_row(n_l_y, '0', w561, '1', 10);
    w563 <= "11111000";
    w564 <= "1000";
    w565 <= f_zx(w564, 8) when n_r1_d10(0) = '1' else n_l_y;
    w566 <= w563 when n_r2_d10(0) = '1' else w565;
    w567 <= "111111";
    w568 <= w567 when n_in_d20(0) = '1' else n_fg;
    w569 <= n_kb_1 & "0000";
    w570 <= f_zx(n_kb_0, 14) + w569;
    w571 <= w570(13 downto 5);
    w572 <= n_fh(3 downto 0);
    w573 <= f_row(n_gy, '0', w572, '0', 11);
    w574 <= n_fh(5 downto 4);
    w575 <= f_row(n_gy, '0', w574, '0', 8);
    w576 <= f_sx(n_ka_d1, 10) + f_sx(n_kb, 10);
    w577 <= "0" when w576(9 downto 7) = 0 or w576(9 downto 7) = 7 else "1";
    w578 <= f_sx(w576, 8) when w577 = "0" else w576(9) & (6 downto 0 => not w576(9));
    w579 <= n_gg_1 & "0000";
    w580 <= f_zx(n_gg_0, 13) + f_zx(w579, 13);
    w581 <= w580(12 downto 6);
    w582 <= "10111";
    w583 <= n_xoxxxxxxxxxxxxxxxx(0 downto 0);
    w584 <= "100";
    w585 <= w582 when w583(0) = '1' else f_zx(w584, 5);
    w586 <= not p_wt;
    w587 <= n_r2_d13 and w586;
    w588 <= "0";
    w589 <= w585 when w587(0) = '1' else f_zx(w588, 5);
    w590 <= w589 & "0";
    w591 <= n_r1_d13 or n_r2_d13;
    w592 <= f_sx(w590, 8) when w591(0) = '1' else n_kt1;
    w593 <= n_gg(3 downto 0);
    w594 <= f_row(n_yr_d2, '0', w593, '0', 12);
    w595 <= n_gg(6 downto 4);
    w596 <= f_row(n_yr_d2, '0', w595, '0', 11);
    w597 <= n_sh_y_1 & "0000";
    w598 <= f_zx(n_sh_y_0, 15) + w597;
    w599 <= f_zx(w598(14 downto 6), 8);
    w600 <= n_fh_d3(5 downto 1);
    w601 <= w600(3 downto 0);
    w602 <= f_row(n_kr, '1', w601, '0', 12);
    w603 <= w600(4 downto 4);
    w604 <= f_row(n_kr, '1', w603, '0', 8);
    with n_gi_d7 select w605 <= "10110111" when "00000", "10101010" when "00001", "10011101" when "00010", "10001111" when "00011", "10000010" when "00100", "01110101" when "00101", "01101000" when "00110", "01011011" when "00111", "01010000" when "01000", "01000100" when "01001", "00111010" when "01010", "00110000" when "01011", "00101000" when "01100", "00100000" when "01101", "00011001" when "01110", "00010100" when "01111", "00001111" when "10000", "00001011" when "10001", "00001000" when "10010", "00000110" when "10011", "00000100" when "10100", "00000010" when "10101", "00000010" when "10110", "00000001" when "10111", "00000001" when "11000", "00000000" when "11001", "00000000" when "11010", "00000000" when "11011", "00000000" when "11100", "00000000" when "11101", "00000000" when "11110", "00000000" when "11111", (others => '0') when others;
    w606 <= n_sh_c_1 & "0000";
    w607 <= f_sx(n_sh_c_0, 13) + f_sx(w606, 13);
    w608 <= w607(12 downto 5);
    w609 <= not n_in_d26;
    w610 <= s_li and w609;
    w611 <= "0";
    w612 <= n_gl when w610(0) = '1' else f_zx(w611, 8);
    w613 <= "0";
    w614 <= f_zx(n_sh_y_d2, 9) + f_zx(n_gw, 9);
    w615 <= w614(8 downto 8);
    w616 <= "0" when w615 = 0 else "1";
    w617 <= (others => '0') when w613(0) = '1' else (others => '1') when w616(0) = '1' else f_zx(w614, 8);
    w618 <= (0 => p_av(68));
    w619 <= w617 when w618(0) = '1' else n_sh_ys;
    w620 <= "0";
    w621 <= n_gw(7 downto 2);
    w622 <= f_zx(w620, 7) - f_zx(w621, 7);
    w623 <= n_xoxxxxxxxxxxxxxxxxxx(0 downto 0);
    w624 <= n_gw(7 downto 3);
    w625 <= w622 when w623(0) = '1' else f_zx(w624, 7);
    w626 <= f_sx(n_sh_cs, 9) + f_sx(w625, 9);
    w627 <= "0" when w626(8 downto 7) = 0 or w626(8 downto 7) = 3 else "1";
    w628 <= f_sx(w626, 8) when w627 = "0" else w626(8) & (6 downto 0 => not w626(8));
    w629 <= (0 => p_av(69));
    w630 <= n_kg when w629(0) = '1' else n_z_k_d1;
    w631 <= (0 => p_av(72));
    w632 <= n_sh_ys_d3 when w631(0) = '1' else n_sh_ys_d2;
    w633 <= (0 => p_av(73));
    w634 <= n_z_k_d3 when w633(0) = '1' else n_z_k_d1;
    w635 <= f_zx(n_sh_ys_d2, 9) + f_zx(n_z_l, 9);
    w636 <= f_sx(n_z_k, 9) + f_sx(n_z_m, 9);
    w637 <= n_sh_ys_d4 & "0";
    w638 <= f_zx(n_z_a, 10) + f_zx(w637, 10);
    w639 <= n_z_k_d3 & "0";
    w640 <= f_sx(n_z_ca, 10) + f_sx(w639, 10);
    w641 <= w640(9 downto 3);
    w642 <= f_sx(w641, 8);
    w643 <= n_z_s & "0";
    w644 <= f_zx(w643, 12) + f_zx(n_z_s, 12);
    w645 <= n_z_s(9 downto 1);
    w646 <= n_z_3 & "0";
    w647 <= w646 + f_zx(n_z_0, 13);
    w648 <= "1000000000";
    w649 <= w647 + f_zx(w648, 13);
    w650 <= w649(12 downto 3);
    w651 <= (0 => p_av(75));
    w652 <= "1000000";
    w653 <= w650 when w651(0) = '1' else f_zx(w652, 10);
    w654 <= n_xoxxxxxxxxxxxxxxxxxxx(0 downto 0);
    w655 <= f_sx(n_z_c_d2, 7) when w654(0) = '1' else f_sx(n_z_c_d1, 7);
    w656 <= f_sx(w655, 8);
    w657 <= w656(7 downto 7);
    w658 <= not w657;
    w659 <= w656(6 downto 0);
    w660 <= "0";
    w661 <= "0";
    w662 <= w658 & w659 & w660 & w661;
    w663 <= "1000000000";
    w664 <= w662 when w651(0) = '1' else w663;
    w665 <= f_sx(n_z_c_d1, 7) when w654(0) = '1' else f_sx(n_z_c, 7);
    w666 <= f_sx(w665, 8);
    w667 <= w666(7 downto 7);
    w668 <= not w667;
    w669 <= w666(6 downto 0);
    w670 <= "0";
    w671 <= "0";
    w672 <= w668 & w669 & w670 & w671;
    w673 <= "1000000000";
    w674 <= w672 when w651(0) = '1' else w673;

    p_pipe : process(clk)
    begin
        if rising_edge(clk) then
            if o_sh = '1' then p_sh <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_sy = '1' then p_sy <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_cam = '1' then p_cam <= f_put(c_a, 5, 0); end if;
            if o_yl = '1' then p_yl <= f_put(c_a, 12, 0); end if;
            if o_ns = '1' then p_ns <= f_put(c_a, 3, 0); end if;
            if o_nc = '1' then p_nc <= f_put(c_a, 3, 0); end if;
            if o_ks = '1' then p_ks <= f_put(c_a, 2, 0); end if;
            if o_ro = '1' then p_ro <= f_put(c_a, 1, 0); end if;
            if o_lw = '1' then p_lw <= f_put(c_a, 15, 0); end if;
            if o_kt = '1' then p_kt <= f_put(c_a, 7, 0); end if;
            if o_u0 = '1' then p_u0 <= f_put(c_a(17 downto 4), 13, 0); end if;
            if o_cv = '1' then p_cv <= f_put(c_a, 14, 0); end if;
            if o_v0 = '1' then p_v0 <= f_put(c_a(17 downto 4), 13, 0); end if;
            if o_ve = '1' then p_ve <= f_put(c_a, 13, 0); end if;
            if o_nw = '1' then p_nw <= f_put(c_a, 3, 0); end if;
            if o_hb = '1' then p_hb <= f_put(c_a(17 downto 8), 8, 0); end if;
            if o_a4 = '1' then p_a4 <= f_put(c_a, 5, 0); end if;
            if o_wt = '1' then p_wt <= f_put(c_a, 1, 0); end if;
            if o_fox = '1' then p_fox <= f_put(c_a, 6, 0); end if;
            if o_go = '1' then p_go <= f_put(c_a, 7, 0); end if;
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
            if p_ax(3) = '1' then
                n_xoxxx <= n_xoxxx + 1;
            else
                n_xoxxx <= to_unsigned(2, 2);
            end if;
            n_x_my <= w55;
            n_x_mc <= w57;
            n_x_ty <= w61;
            n_x_tc <= w65;
            n_x_wy <= w67;
            n_x_wc <= w69;
            if s_fld = '1' then r_ix_0 <= '1'; r_ix_1 <= '0'; elsif s_tick = '1' then r_ix_1 <= r_ix_0; r_ix_0 <= '0'; end if;
            r_ix_t <= r_ix_0 or r_ix_1;
            r_ix_q <= unsigned(r_ix(to_integer(r_ix_t & r_ix_a)));
            r_ix_m <= r_ix_q;
            if p_ax(6) = '0' then r_ix_a <= "0000000"; elsif p_ax(11) = '0' then r_ix_a <= "0000001"; elsif r_ix_c = 2 then r_ix_a <= r_ix_a + 1; end if;
            if p_ax(11) = '1' then r_ix_c <= r_ix_c + 1; else r_ix_c <= "1110"; end if;
            if p_ax(11) = '1' then r_ix_x <= r_ix_v; elsif p_ax(6) = '0' then r_ix_x <= r_ix_m(10 downto 0) & "0000"; end if;
            if p_ax(11) = '0' then r_ix_s <= (others => '0'); elsif r_ix_c = 0 then r_ix_s <= ("0" & r_ix_m(10 downto 0)) - ("0" & r_ix_v(14 downto 4)); end if;
            if p_ax(11) = '1' then
                n_xo <= n_xo + 1;
            else
                n_xo <= to_unsigned(2, 2);
            end if;
            n_if <= w70;
            n_if_d1 <= n_if;
            if o_tc_a = '1' then a_tc <= f_put(c_a, 6, 0); end if;
            if o_tc_d = '1' then r_tc(to_integer(a_tc)) <= std_logic_vector(c_a(15 downto 0)); end if;
            q_tc <= unsigned(r_tc(to_integer(w73)));
            n_tc <= q_tc;
            n_tc_d1 <= n_tc;
            n_tc_d2 <= n_tc_d1;
            n_cm_0 <= w76;
            n_cm_1 <= w78;
            if s_sd = '1' then n_xx_i <= to_unsigned(4, 3); elsif s_md = '1' then n_xx_i <= to_unsigned(3, 3); else n_xx_i <= to_unsigned(2, 3); end if;
            if p_ax(15) = '1' then
                n_xx <= n_xx + n_xx_i;
            elsif s_sd = '1' then n_xx <= to_unsigned(4096 - 1448, 12); else n_xx <= to_unsigned(4096 - 1924, 12);
            end if;
            n_cm <= w81;
            if p_ax(15) = '1' then
                n_xox <= n_xox + 1;
            else
                n_xox <= to_unsigned(2, 2);
            end if;
            n_xy <= w83;
            n_ce <= w87;
            if p_ax(16) = '1' then
                n_xoxxxxxx <= n_xoxxxxxx + 1;
            else
                n_xoxxxxxx <= to_unsigned(2, 2);
            end if;
            n_ao <= w88;
            if p_ax(17) = '1' then
                n_xoxxxxx <= n_xoxxxxx + 1;
            else
                n_xoxxxxx <= to_unsigned(2, 2);
            end if;
            n_sxx <= w91;
            n_sxx_d1 <= n_sxx;
            n_sxx_d2 <= n_sxx_d1;
            n_sxx_d3 <= n_sxx_d2;
            n_sxx_d4 <= n_sxx_d3;
            n_sxx_d5 <= n_sxx_d4;
            n_sxx_d6 <= n_sxx_d5;
            n_sxx_d7 <= n_sxx_d6;
            n_sxx_d8 <= n_sxx_d7;
            n_sxx_d9 <= n_sxx_d8;
            n_sxx_d10 <= n_sxx_d9;
            n_sxx_d11 <= n_sxx_d10;
            n_sxx_d12 <= n_sxx_d11;
            n_sxx_d13 <= n_sxx_d12;
            n_am <= w94;
            n_syx <= w97;
            n_syx_d1 <= n_syx;
            n_syx_d2 <= n_syx_d1;
            n_syx_d3 <= n_syx_d2;
            n_syx_d4 <= n_syx_d3;
            n_syx_d5 <= n_syx_d4;
            n_syx_d6 <= n_syx_d5;
            n_syx_d7 <= n_syx_d6;
            n_syx_d8 <= n_syx_d7;
            n_syx_d9 <= n_syx_d8;
            n_syx_d10 <= n_syx_d9;
            n_syx_d11 <= n_syx_d10;
            n_syx_d12 <= n_syx_d11;
            n_la_x1 <= w111;
            n_la_s1 <= w112;
            n_la_s1_d1 <= n_la_s1;
            n_la_x3 <= w127;
            n_la_s3 <= w128;
            n_la_k <= w131;
            n_la_c <= w135;
            n_la_v <= w138;
            n_la_v_d1 <= n_la_v;
            n_la_kc <= w139;
            n_la <= w141;
            n_la_d1 <= n_la;
            n_la_d2 <= n_la_d1;
            if p_ax(23) = '1' then
                n_xoxx <= n_xoxx + 1;
            else
                n_xoxx <= to_unsigned(2, 2);
            end if;
            n_dt <= w144;
            if p_ax(24) = '1' then
                n_xoxxxx <= n_xoxxxx + 1;
            else
                n_xoxxxx <= to_unsigned(2, 2);
            end if;
            n_lm <= w148;
            n_lm_d1 <= n_lm;
            n_lm_d2 <= n_lm_d1;
            n_lm_d3 <= n_lm_d2;
            n_lm_d4 <= n_lm_d3;
            n_hy_a <= w156;
            n_tm <= w163;
            n_tm_d1 <= n_tm;
            n_tm_d2 <= n_tm_d1;
            n_dg <= w164;
            n_dg_d1 <= n_dg;
            n_dg_d2 <= n_dg_d1;
            n_dg_d3 <= n_dg_d2;
            n_dg_d4 <= n_dg_d3;
            n_hy_v <= w166;
            n_hy_v_d1 <= n_hy_v;
            n_hy_v_d2 <= n_hy_v_d1;
            n_hy_s <= w168;
            n_hy_f <= w169;
            n_hy_m_0 <= w171;
            n_hy_m_1 <= w173;
            if p_ax(25) = '0' and p_ax(24) = '1' then g_tb <= '0'; else g_tb <= not g_tb; end if;
            h_tb <= g_tb;
            q_tb <= unsigned(C_tb(to_integer(w180)));
            if h_tb = '1' then n_tb_a <= q_tb; else n_tb_b <= q_tb; end if;
            n_tb_a_d1 <= n_tb_a;
            n_hy_m <= w183;
            n_ti <= w186;
            n_hy <= w188;
            n_tq <= w191;
            n_lr <= w192;
            n_lr_d1 <= n_lr;
            n_lr_d2 <= n_lr_d1;
            n_lr_d3 <= n_lr_d2;
            n_lr_d4 <= n_lr_d3;
            n_lr_d5 <= n_lr_d4;
            n_lr_d6 <= n_lr_d5;
            n_lr_d7 <= n_lr_d6;
            n_lr_d8 <= n_lr_d7;
            n_tt <= w201;
            n_be <= w208;
            n_be_d1 <= n_be;
            if p_ax(31) = '1' then
                n_xoxxxxxxx <= n_xoxxxxxxx + 1;
            else
                n_xoxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_mn <= w210;
            n_pr_0 <= w211;
            if p_ax(33) = '1' then
                n_xoxxxxxxxxx <= n_xoxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_fo <= w217;
            if p_ax(34) = '1' then
                n_xoxxxxxxxx <= n_xoxxxxxxxx + 1;
            else
                n_xoxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_uc <= w221;
            n_uc_d1 <= n_uc;
            n_uc_d2 <= n_uc_d1;
            n_uc_d3 <= n_uc_d2;
            n_uc_d4 <= n_uc_d3;
            n_uc_d5 <= n_uc_d4;
            n_uc_d6 <= n_uc_d5;
            n_uc_d7 <= n_uc_d6;
            n_uc_d8 <= n_uc_d7;
            n_fr <= w224;
            n_fr_d1 <= n_fr;
            n_tb_b_d1 <= n_tb_b;
            n_tb_b_d2 <= n_tb_b_d1;
            n_sm_0 <= w227;
            n_sm_1 <= w229;
            n_sm <= w232;
            n_lp <= w239;
            n_dz <= w241;
            n_le <= w242;
            if p_ax(40) = '1' then
                n_xoxxxxxxxxxxxxxx <= n_xoxxxxxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            if p_ax(40) = '1' then
                n_xoxxxxxxxxxxxxxxx <= n_xoxxxxxxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_dn <= w247;
            n_in <= w249;
            n_in_d1 <= n_in;
            n_in_d2 <= n_in_d1;
            n_in_d3 <= n_in_d2;
            n_in_d4 <= n_in_d3;
            n_in_d5 <= n_in_d4;
            n_in_d6 <= n_in_d5;
            n_in_d7 <= n_in_d6;
            n_in_d8 <= n_in_d7;
            n_in_d9 <= n_in_d8;
            n_in_d10 <= n_in_d9;
            n_in_d11 <= n_in_d10;
            n_in_d12 <= n_in_d11;
            n_in_d13 <= n_in_d12;
            n_in_d14 <= n_in_d13;
            n_in_d15 <= n_in_d14;
            n_in_d16 <= n_in_d15;
            n_in_d17 <= n_in_d16;
            n_in_d18 <= n_in_d17;
            n_in_d19 <= n_in_d18;
            n_in_d20 <= n_in_d19;
            n_in_d21 <= n_in_d20;
            n_in_d22 <= n_in_d21;
            n_in_d23 <= n_in_d22;
            n_in_d24 <= n_in_d23;
            n_in_d25 <= n_in_d24;
            n_in_d26 <= n_in_d25;
            n_kw_0 <= w253;
            n_kw_1 <= w255;
            n_ev <= w257;
            n_dq <= w266;
            n_dq_d1 <= n_dq;
            n_dq_d2 <= n_dq_d1;
            n_dq_d3 <= n_dq_d2;
            n_dq_d4 <= n_dq_d3;
            n_dq_d5 <= n_dq_d4;
            n_dq_d6 <= n_dq_d5;
            n_dq_d7 <= n_dq_d6;
            n_dq_d8 <= n_dq_d7;
            n_dq_d9 <= n_dq_d8;
            n_dq_d10 <= n_dq_d9;
            n_dq_d11 <= n_dq_d10;
            n_dq_d12 <= n_dq_d11;
            n_dq_d13 <= n_dq_d12;
            n_dq_d14 <= n_dq_d13;
            n_dq_d15 <= n_dq_d14;
            n_dq_d16 <= n_dq_d15;
            n_dq_d17 <= n_dq_d16;
            if p_ax(41) = '1' then r_ix_k <= r_ix_k + 1; else r_ix_k <= "1110"; end if;
            if p_ax(41) = '0' then r_ix_w <= (others => '0'); elsif r_ix_k = 0 then r_ix_w <= r_ix_w + 1; end if;
            if r_ix_k = 0 then r_ix(to_integer(r_ix_0 & r_ix_w)) <= std_logic_vector(f_zx(n_dn, 16)); end if;
            n_kw <= w269;
            n_vz_q <= w274;
            n_vz_r <= w270;
            n_vz_r_d1 <= n_vz_r;
            n_vz_r_d2 <= n_vz_r_d1;
            n_vz_k <= w278;
            n_vz_k_d1 <= n_vz_k;
            n_vz_k_d2 <= n_vz_k_d1;
            n_vz_k_d3 <= n_vz_k_d2;
            n_vz_k_d4 <= n_vz_k_d3;
            n_vz_k_d5 <= n_vz_k_d4;
            n_u1 <= w282;
            n_vz_s_0 <= w283;
            n_vz_s_1 <= w284;
            r_ue_l <= o_ue_0;
            if o_ue_0 = '1' then
                r_ue <= f_put(c_a, 22, 10);
            elsif o_ue_s = '1' then
                r_ue <= f_put(c_a, 22, 0);
            end if;
            if r_ue_l = '1' or p_ax(43) = '1' then
                if r_ue_l = '1' then
                    n_ue <= r_ue;
                else
                    n_ue <= n_ue + r_ue;
                end if;
            end if;
            n_vz_s <= w286;
            n_uu <= w288;
            n_uu_d1 <= n_uu;
            n_uu_d2 <= n_uu_d1;
            n_uu_d3 <= n_uu_d2;
            n_uu_d4 <= n_uu_d3;
            n_uu_d5 <= n_uu_d4;
            n_uu_d6 <= n_uu_d5;
            n_vz_t <= w291;
            n_vz_b <= w293;
            n_vz_m <= w294;
            n_vz_a <= w300;
            n_vz <= w304;
            n_v1 <= w306;
            n_rw <= w318;
            n_rw_d1 <= n_rw;
            n_vv <= w319;
            if p_ax(50) = '1' then
                n_xoxxxxxxxxxx <= n_xoxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            if p_ax(50) = '1' then
                n_xoxxxxxxxxxxx <= n_xoxxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_rd <= w322;
            n_c_u <= w328;
            n_c_v <= w334;
            n_c_cu <= w341;
            n_c_cv <= w348;
            n_r1 <= w352;
            n_r1_d1 <= n_r1;
            n_r1_d2 <= n_r1_d1;
            n_r1_d3 <= n_r1_d2;
            n_r1_d4 <= n_r1_d3;
            n_r1_d5 <= n_r1_d4;
            n_r1_d6 <= n_r1_d5;
            n_r1_d7 <= n_r1_d6;
            n_r1_d8 <= n_r1_d7;
            n_r1_d9 <= n_r1_d8;
            n_r1_d10 <= n_r1_d9;
            n_r1_d11 <= n_r1_d10;
            n_r1_d12 <= n_r1_d11;
            n_r1_d13 <= n_r1_d12;
            n_r2 <= w359;
            n_r2_d1 <= n_r2;
            n_r2_d2 <= n_r2_d1;
            n_r2_d3 <= n_r2_d2;
            n_r2_d4 <= n_r2_d3;
            n_r2_d5 <= n_r2_d4;
            n_r2_d6 <= n_r2_d5;
            n_r2_d7 <= n_r2_d6;
            n_r2_d8 <= n_r2_d7;
            n_r2_d9 <= n_r2_d8;
            n_r2_d10 <= n_r2_d9;
            n_r2_d11 <= n_r2_d10;
            n_r2_d12 <= n_r2_d11;
            n_r2_d13 <= n_r2_d12;
            n_c_ve <= w367;
            n_c_vo <= w369;
            n_c_vf <= w379;
            n_c_vf_d1 <= n_c_vf;
            n_c_vf_d2 <= n_c_vf_d1;
            n_c_vf_d3 <= n_c_vf_d2;
            n_c_vf_d4 <= n_c_vf_d3;
            n_c_vf_d5 <= n_c_vf_d4;
            n_c_vf_d6 <= n_c_vf_d5;
            n_c_ue <= w387;
            n_c_uo <= w389;
            n_c_uf <= w399;
            n_c_uf_d1 <= n_c_uf;
            n_c_uf_d2 <= n_c_uf_d1;
            n_c_uf_d3 <= n_c_uf_d2;
            n_c_qe <= w407;
            n_c_qo <= w409;
            n_c_qf <= w419;
            n_c_qf_d1 <= n_c_qf;
            n_c_qf_d2 <= n_c_qf_d1;
            n_c_qf_d3 <= n_c_qf_d2;
            n_c_qf_d4 <= n_c_qf_d3;
            n_c_qf_d5 <= n_c_qf_d4;
            n_c_qf_d6 <= n_c_qf_d5;
            n_c_pe <= w427;
            n_c_po <= w429;
            n_c_pf <= w439;
            n_c_pf_d1 <= n_c_pf;
            n_c_pf_d2 <= n_c_pf_d1;
            n_c_pf_d3 <= n_c_pf_d2;
            if p_ax(53) = '1' then
                n_xoxxxxxxxxxxxx <= n_xoxxxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            if h_s(0) = '0' then n_st00 <= unsigned(q_s00); end if;
            n_st00_d1 <= n_st00;
            n_st00_d2 <= n_st00_d1;
            if h_s(1) = '0' then n_st01 <= unsigned(q_s01); end if;
            if h_s(2) = '0' then n_st10 <= unsigned(q_s10); end if;
            n_st10_d1 <= n_st10;
            n_st10_d2 <= n_st10_d1;
            if h_s(3) = '0' then n_st11 <= unsigned(q_s11); end if;
            if h_c(0) = '0' and w440(0) = '1' then n_sc00 <= unsigned(q_c00(3 downto 0)); elsif h_c(0) = '0' and w440(0) = '0' then n_sc00 <= unsigned(q_c00(7 downto 4)); end if;
            n_sc00_d1 <= n_sc00;
            n_sc00_d2 <= n_sc00_d1;
            if h_c(1) = '0' and w440(0) = '1' then n_sc01 <= unsigned(q_c01(3 downto 0)); elsif h_c(1) = '0' and w440(0) = '0' then n_sc01 <= unsigned(q_c01(7 downto 4)); end if;
            if h_c(2) = '0' and w440(0) = '1' then n_sc10 <= unsigned(q_c10(3 downto 0)); elsif h_c(2) = '0' and w440(0) = '0' then n_sc10 <= unsigned(q_c10(7 downto 4)); end if;
            n_sc10_d1 <= n_sc10;
            n_sc10_d2 <= n_sc10_d1;
            if h_c(3) = '0' and w440(0) = '1' then n_sc11 <= unsigned(q_c11(3 downto 0)); elsif h_c(3) = '0' and w440(0) = '0' then n_sc11 <= unsigned(q_c11(7 downto 4)); end if;
            n_l_yd0 <= w441;
            n_l_yd1 <= w442;
            n_l_cd0 <= w443;
            n_l_cd1 <= w444;
            n_l_ym0 <= w446;
            n_l_ym1 <= w448;
            n_l_cm0 <= w450;
            n_l_cm1 <= w452;
            n_l_yh0 <= w455;
            n_l_yh0_d1 <= n_l_yh0;
            n_l_yh0_d2 <= n_l_yh0_d1;
            n_l_yh0_d3 <= n_l_yh0_d2;
            n_l_yh1 <= w458;
            n_l_ch0 <= w461;
            n_l_ch0_d1 <= n_l_ch0;
            n_l_ch0_d2 <= n_l_ch0_d1;
            n_l_ch0_d3 <= n_l_ch0_d2;
            n_l_ch1 <= w464;
            n_l_ye <= w465;
            n_l_ce <= w466;
            if p_ax(58) = '1' then
                n_xoxxxxxxxxxxxxx <= n_xoxxxxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_h <= w473;
            n_l_yg_0 <= w475;
            n_l_yg_1 <= w477;
            n_l_cg_0 <= w479;
            n_l_cg_1 <= w481;
            n_zz <= w491;
            n_zl <= w501;
            n_a4g <= w505;
            n_a4g_d1 <= n_a4g;
            n_a4g_d2 <= n_a4g_d1;
            n_fi <= w510;
            if p_ax(59) = '1' then
                n_xoxxxxxxxxxxxxxxxxx <= n_xoxxxxxxxxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_gi <= w516;
            n_gi_d1 <= n_gi;
            n_gi_d2 <= n_gi_d1;
            n_gi_d3 <= n_gi_d2;
            n_gi_d4 <= n_gi_d3;
            n_gi_d5 <= n_gi_d4;
            n_gi_d6 <= n_gi_d5;
            n_gi_d7 <= n_gi_d6;
            n_l_yg <= w519;
            n_l_cg <= w522;
            n_ta_0 <= w526;
            n_ta_1 <= w528;
            n_tg_0 <= w533;
            n_tg_1 <= w535;
            n_fj <= w541;
            n_l_y <= w543;
            n_l_c <= w545;
            n_ta <= w548;
            n_tg <= w551;
            n_fg <= w553;
            n_gy <= w555;
            n_ka <= w558;
            n_ka_d1 <= n_ka;
            n_kb_0 <= w560;
            n_kb_1 <= w562;
            n_yr <= w566;
            n_yr_d1 <= n_yr;
            n_yr_d2 <= n_yr_d1;
            n_fh <= w568;
            n_fh_d1 <= n_fh;
            n_fh_d2 <= n_fh_d1;
            n_fh_d3 <= n_fh_d2;
            n_kb <= w571;
            n_gg_0 <= w573;
            n_gg_1 <= w575;
            n_kt1 <= w578;
            if p_ax(64) = '1' then
                n_xoxxxxxxxxxxxxxxxx <= n_xoxxxxxxxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_gg <= w581;
            n_kr <= w592;
            n_sh_y_0 <= w594;
            n_sh_y_1 <= w596;
            n_sh_y <= w599;
            n_sh_y_d1 <= n_sh_y;
            n_sh_y_d2 <= n_sh_y_d1;
            n_sh_c_0 <= w602;
            n_sh_c_1 <= w604;
            n_gl <= w605;
            n_sh_c <= w608;
            n_gw <= w612;
            n_sh_cs <= n_sh_c;
            if p_ax(68) = '1' then
                n_xoxxxxxxxxxxxxxxxxxx <= n_xoxxxxxxxxxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_sh_ys <= w619;
            n_sh_ys_d1 <= n_sh_ys;
            n_sh_ys_d2 <= n_sh_ys_d1;
            n_sh_ys_d3 <= n_sh_ys_d2;
            n_sh_ys_d4 <= n_sh_ys_d3;
            n_kg <= w628;
            n_z_k <= w630;
            n_z_k_d1 <= n_z_k;
            n_z_k_d2 <= n_z_k_d1;
            n_z_k_d3 <= n_z_k_d2;
            n_z_l <= w632;
            n_z_m <= w634;
            n_z_a <= w635;
            n_z_ca <= w636;
            n_z_s <= w638;
            n_z_c <= w642;
            n_z_c_d1 <= n_z_c;
            n_z_c_d2 <= n_z_c_d1;
            n_z_3 <= w644;
            n_z_0 <= w645;
            if p_ax(75) = '1' then
                n_xoxxxxxxxxxxxxxxxxxxx <= n_xoxxxxxxxxxxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_oy <= w653;
            n_ou <= w664;
            n_ov <= w674;
        end if;
    end process;

    data_out.y       <= std_logic_vector(n_oy);
    data_out.u       <= std_logic_vector(n_ou);
    data_out.v       <= std_logic_vector(n_ov);
    data_out.avid    <= p_av(C_T);
    data_out.field_n <= s_syo(2);
    data_out.vsync_n <= s_syo(1);
    data_out.hsync_n <= s_syo(0);

end architecture wormhole;
