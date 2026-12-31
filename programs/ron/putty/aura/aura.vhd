-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Aura
-- Author:              czartroniks
--
-- Waves run along the shapes in the picture and bend it as they go. Glowing lines ride on them, like the height lines of a map whose hills are the bright parts.
--
-- Engine:
--   picture  the last 32 rows of a picture of 480 x 360 points (4 bits, sharpened, dithered; colour 60 x 30 for the whole picture)
--   map      brightness in 40 x 24 cells of 48 x 45 units, eased from field to field. A small unit with one multiplier mixes three rows of it for every line (weights from the
--            processor) and hands the pixels a smooth surface: its height and how steep it is, along and down. Along the line that is counting only
--   waves    height x number of waves is the wave's phase; a parabola makes the sine, the slope gives the direction in which the picture is pulled
--   light    from the slope and the wave's cosine; line, halo and the dark between the lines come from how far the pixel is from the wave's top
--
-- Latency: 48 clocks in every mode. processing_delay_clks = 48.
--
-- Controls:
--   registers_in(0)     K1  Lines         how many waves lie between black and white: 3 to 17
--   registers_in(1)     K2  Speed         how fast the waves run
--   registers_in(2)     K3  Reach         how far a wave pulls the picture to and fro
--   registers_in(3)     K4  Colour        the colour of the lines: white at 0 %, then round the colour wheel
--   registers_in(4)     K5  Glow          how bright the lines and their halo are
--   registers_in(5)     K6  Camera        strength of the camera over the printed test sheet
--   registers_in(6)(0)  S7  Other Way     Off / On: the waves run out of the light instead of into it
--   registers_in(6)(1)  S8  Negative Bands Off / On: every other half wave shows the picture as a negative
--   registers_in(6)(2)  S9  Colour By Height Off / On: the lines change colour from dark to light, nearly once round the wheel
--   registers_in(6)(3)  S10 Lines Only    Off / On: the picture goes dark between the lines
--   registers_in(6)(4)  S11 Source        Video / Osc: the test sheet alone
--   registers_in(7)     P12 Strength      how strongly the waves bend the picture and light it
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

architecture aura of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 48;
    constant C_T  : natural := 44;    -- the pipeline's last clock
    constant C_TW : natural := 6;    -- where the picture goes into the stores
    constant C_CM : natural := 512;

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
    --| rlt = [720, 528, 720, 480, 480, 576, 576]
    --| cat = [460, 856, 1036, 4142, 4142, 2876, 2876]
    --| cdt = [1381, 1926, 1941, 4143, 4143, 3452, 3452]
    --| w7t = [243, 498, 365, 548, 1096, 457, 914]
    --|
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
    --| rl = rlt[i]
    --| ca = cat[i]
    --| cd = cdt[i]
    --| w7 = w7t[i]
    --| kv = 455
    --| if i >= 2:
    --|     kv = 1024
    --| if i >= 3:
    --|     kv = 1820
    --|     x0 = 16200
    --| w6 = 1920
    --| if fs >= 20000:
    --|     w6 = 1792
    --|     w7 = w7 << 1
    --| cu = rs + 24
    --| t0 = rl << 5
    --| pb = 0
    --| mn = 0
    --| # the waves
    --| nw = g1 * 0.0079676 + 56
    --| v = ((k2 * k2) * 0.179 + 437) * fs
    --| if s7 >= 0:
    --|     v = v * -1.0
    --| tq = raw(tq + v)
    --| ta = tq
    --| am = ((g12 * (g12 * 0.4 + 19661)) * (g3 * 0.9333 + 2185)) * 0.0064087
    --| kd = min(g12 * 0.000537, 11)
    --| v = (g5 * min(g12 * 0.75 + 983, 8191)) * 0.003784
    --| if s8 < 0:
    --|     v = v >> 1
    --| kl = v
    --| v = g4 * 0.001953
    --| a = 1
    --| if s9 >= 0:
    --|     v = v - 4
    --|     if g4 < 655:
    --|         a = 0
    --| hb = v
    --| co = a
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
    --|     wq = min(d * 0.33334, cf * -0.147 + 334)
    --|     fo = (p - o) * 0.33334
    --|     ga = max(p * cf - 5, 4)
    --| # the weights of the three rows of cells, for the next line
    --|     v = p + cu - pb
    --|     if v >= rl:
    --|         v = v - rl
    --|         pb = pb + rl
    --|         mn = mn + 1
    --|     t = v << 5
    --|     s = t0 - t
    --|     a = (t * t) * ca
    --|     e = (s * s) * ca
    --|     h = t * cd
    --|     g = s * cd
    --|     wait()
    --|     sy = y
    --|     sh = y + sht
    --|     sq = sqv
    --|     bl = b
    --|     vb = fo
    --|     vc = ga
    --|     lm = wq
    --|     mw = e
    --|     mw = kv - e - a
    --|     mw = a
    --|     mw = 0 - g
    --|     mw = g - h
    --|     mw = h
    --|     mw = w6
    --|     mw = w7
    --|     mr = mn
    --|     y = y + (lp >> 2)

    -- the processor (program below as a listing; one memory for program and numbers)
    type t_cm is array (0 to C_CM - 1) of std_logic_vector(15 downto 0);
    signal r_cm   : t_cm := (
        x"080D", x"81C7", x"8803", x"05D8", x"81CF", x"0181", x"81D7", x"0182",  -- 000
        x"880A", x"080C", x"D010", x"0805", x"4183", x"1184", x"4185", x"880A",  -- 008
        x"0807", x"4186", x"81DF", x"01E7", x"31DF", x"81E7", x"0807", x"4187",  -- 016
        x"81DF", x"01EF", x"31DF", x"81EF", x"01C7", x"8803", x"05D0", x"81F7",  -- 024
        x"05C8", x"81FF", x"05C0", x"815F", x"01F7", x"4183", x"3188", x"8160",  -- 032
        x"0182", x"8161", x"0800", x"3162", x"4189", x"1162", x"8162", x"0802",  -- 040
        x"3163", x"4189", x"1163", x"8163", x"0803", x"3164", x"4189", x"1164",  -- 048
        x"8164", x"0804", x"3165", x"4189", x"1165", x"8165", x"0806", x"3166",  -- 056
        x"4189", x"1166", x"8166", x"05F8", x"8167", x"05F0", x"8168", x"05E8",  -- 064
        x"8169", x"05E0", x"816A", x"018A", x"816B", x"01C7", x"318B", x"D052",  -- 072
        x"018C", x"816B", x"01C7", x"318D", x"D059", x"018E", x"816B", x"018F",  -- 080
        x"81D7", x"0190", x"816C", x"0807", x"3191", x"D063", x"0192", x"816C",  -- 088
        x"016A", x"1810", x"816A", x"01F7", x"1188", x"816D", x"0167", x"1810",  -- 096
        x"1810", x"1810", x"1810", x"1810", x"816E", x"0182", x"816F", x"8170",  -- 104
        x"0162", x"4193", x"1194", x"8812", x"0801", x"4801", x"4195", x"1196",  -- 112
        x"4807", x"8171", x"0808", x"D07F", x"0171", x"4197", x"8171", x"0172",  -- 120
        x"1171", x"81DF", x"01DF", x"8172", x"8821", x"0163", x"4198", x"1199",  -- 128
        x"81DF", x"0166", x"419A", x"119B", x"4166", x"41DF", x"419C", x"8814",  -- 136
        x"0166", x"419D", x"319E", x"D095", x"0182", x"119E", x"8842", x"0166",  -- 144
        x"419F", x"11A0", x"31A1", x"D09D", x"0182", x"11A1", x"4165", x"41A2",  -- 152
        x"8171", x"0809", x"E0A6", x"0171", x"4183", x"8171", x"0171", x"8828",  -- 160
        x"0164", x"4187", x"8171", x"01A3", x"8173", x"080A", x"D0B7", x"0171",  -- 168
        x"31A4", x"8171", x"0164", x"31A5", x"E0B7", x"0182", x"8173", x"0171",  -- 176
        x"8881", x"0173", x"8844", x"01CF", x"41A6", x"31A7", x"8174", x"0174",  -- 184
        x"4174", x"11D7", x"11EF", x"8175", x"0160", x"31A8", x"81DF", x"0160",  -- 192
        x"31A9", x"4183", x"31DF", x"E0CD", x"0182", x"11DF", x"8176", x"01A3",  -- 200
        x"8177", x"0160", x"31AA", x"E0DC", x"0182", x"8177", x"8176", x"0160",  -- 208
        x"3188", x"E0DC", x"01A9", x"8176", x"0176", x"3161", x"31AB", x"D0E3",  -- 216
        x"0161", x"11AC", x"8161", x"015F", x"3176", x"81DF", x"0176", x"31AD",  -- 224
        x"31DF", x"D0EB", x"0182", x"11DF", x"31AE", x"D0EF", x"0182", x"11AE",  -- 232
        x"E0F2", x"0182", x"8178", x"0160", x"11F7", x"8160", x"01FF", x"41AF",  -- 240
        x"11B0", x"81DF", x"0178", x"41B1", x"31DF", x"D0FF", x"0182", x"11DF",  -- 248
        x"8179", x"0176", x"3161", x"41B1", x"817A", x"0176", x"41FF", x"31B2",  -- 256
        x"31A4", x"E10B", x"0182", x"11A4", x"817B", x"0176", x"116D", x"316F",  -- 264
        x"8171", x"3167", x"D11C", x"0171", x"3167", x"8171", x"016F", x"1167",  -- 272
        x"816F", x"0170", x"11A3", x"8170", x"0171", x"1810", x"1810", x"1810",  -- 280
        x"1810", x"1810", x"817C", x"016E", x"317C", x"817D", x"017C", x"417C",  -- 288
        x"4168", x"8173", x"017D", x"417D", x"4168", x"817E", x"017C", x"4169",  -- 296
        x"817F", x"017D", x"4169", x"8180", x"A000", x"0174", x"8806", x"11E7",  -- 304
        x"8805", x"0175", x"8809", x"0177", x"8818", x"017A", x"8841", x"017B",  -- 312
        x"8824", x"0179", x"8822", x"017E", x"8811", x"016B", x"317E", x"3173",  -- 320
        x"8811", x"0173", x"8811", x"0182", x"3180", x"8811", x"0180", x"317F",  -- 328
        x"8811", x"017F", x"8811", x"016C", x"8811", x"016A", x"8811", x"0170",  -- 336
        x"880C", x"01CF", x"4189", x"1174", x"8174", x"C0BF", x"C15E", x"0000",  -- 344
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 352
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 360
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 368
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 376
        x"0000", x"7080", x"0000", x"4000", x"0190", x"0020", x"0200", x"0040",  -- 384
        x"0018", x"2000", x"01C7", x"0002", x"0400", x"0003", x"071C", x"3F48",  -- 392
        x"0780", x"4E20", x"0700", x"0105", x"0038", x"16E9", x"01B5", x"8000",  -- 400
        x"7776", x"0889", x"3333", x"4CCD", x"00D2", x"0012", x"000B", x"6000",  -- 408
        x"03D7", x"1FFF", x"007C", x"0001", x"0004", x"028F", x"1000", x"4380",  -- 416
        x"02D0", x"0030", x"0048", x"08A0", x"05A0", x"012A", x"0283", x"ED2F",  -- 424
        x"014E", x"2AAB", x"0005", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 432
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 440
        x"4140", x"3060", x"4140", x"2AC0", x"2AC0", x"33C0", x"33C0", x"0000",  -- 448
        x"038E", x"04BE", x"038E", x"0555", x"0555", x"04BE", x"04BE", x"0000",  -- 456
        x"0010", x"0018", x"0018", x"0018", x"0030", x"0018", x"0030", x"0000",  -- 464
        x"0080", x"0100", x"00C0", x"0120", x"0240", x"00F0", x"01E0", x"0000",  -- 472
        x"00F3", x"01F2", x"016D", x"0224", x"0448", x"01C9", x"0392", x"0000",  -- 480
        x"0565", x"0786", x"0795", x"102F", x"102F", x"0D7C", x"0D7C", x"0000",  -- 488
        x"01CC", x"0358", x"040C", x"102E", x"102E", x"0B3C", x"0B3C", x"0000",  -- 496
        x"02D0", x"0210", x"02D0", x"01E0", x"01E0", x"0240", x"0240", x"0000"   -- 504
    );
    signal c_q    : unsigned(15 downto 0) := (others => '0');
    signal c_ra, c_pcs, c_pc, c_wa : unsigned(8 downto 0) := (others => '0');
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
    signal w_rq, w_wd : signed(15 downto 0) := (others => '0');       -- (16 bits for the map's sums)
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

    -- the map of brightness the waves follow: 40 x 24 cells (SD: 30 x 24) of 48 x 45 units, 12 bits. Row r, column c stands in word r & c, from column 32 on in "11" & r & c.
    -- Words 960 .. 975: the weights of three rows (three for the height, three for the slope down) and of old and new, for this line and for the next
    type t_mp is array (0 to 1023) of std_logic_vector(11 downto 0);
    signal r_mp   : t_mp := (others => (others => '0'));
    signal q_mp   : std_logic_vector(11 downto 0) := (others => '0');
    signal mp_ra, mp_ja, mp_wa : unsigned(9 downto 0) := (others => '0');
    signal mp_we  : std_logic;
    signal mp_wd  : unsigned(11 downto 0);
    signal mp_wc  : unsigned(2 downto 0) := (others => '0');
    -- its writer: every cell's sum over 12 points and all lines of the row, for three rows of cells by turns, in the ring's colour memory from word 128 on. On the first line of a
    -- row of cells the sum of three rows before is taken out and handed to the reader (column, row, sum), which eases the map towards it: at 1080p and 720p all three rows a line needs are of one age (elsewhere the picture
    -- hangs lower, and on a row's first half the uppermost of the three, the one that counts least there, is a field ahead)
    signal mp_e   : std_logic_vector(1 to 4) := (others => '0');
    signal mp_pc  : unsigned(3 downto 0) := (others => '0');
    signal mp_sm, mp_sv : unsigned(11 downto 0) := (others => '0');
    signal mp_tot : unsigned(9 downto 0) := (others => '0');
    signal mp_op  : signed(15 downto 0);
    signal mp_xr, mp_xw : unsigned(7 downto 0);
    signal mp_sa  : unsigned(6 downto 0);
    signal mp_cw, mp_jc, mp_ln, mp_lh : unsigned(5 downto 0) := (others => '0');
    signal mp_sl  : unsigned(1 downto 0) := (others => '0');
    signal mp_jr  : unsigned(4 downto 0) := (others => '0');
    signal mp_js  : unsigned(11 downto 0) := (others => '0');
    signal mp_on, mp_l0, mp_jv : std_logic := '0';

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
    attribute no_rw_check of r_mp : signal is true;

    -- outputs of the processor
    signal o_x : std_logic;
    signal o_sh : std_logic;
    signal o_sy : std_logic;
    signal o_sq : std_logic;
    signal o_cam : std_logic;
    signal o_mw : std_logic;
    signal o_mr : std_logic;
    signal o_nw : std_logic;
    signal o_ta : std_logic;
    signal o_am : std_logic;
    signal o_lm : std_logic;
    signal o_vb : std_logic;
    signal o_bl : std_logic;
    signal o_vc : std_logic;
    signal o_kd : std_logic;
    signal o_hb : std_logic;
    signal o_kl : std_logic;
    signal o_co : std_logic;

    -- the pixel pipeline
    signal p_sh : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_sy : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_cam : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_nw : unsigned(8 downto 0) := to_unsigned(0, 9);
    signal p_ta : unsigned(8 downto 0) := to_unsigned(0, 9);
    signal p_am : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_lm : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_vb : unsigned(9 downto 0) := to_unsigned(0, 10);
    signal p_bl : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_vc : unsigned(8 downto 0) := to_unsigned(0, 9);
    signal p_kd : unsigned(3 downto 0) := to_unsigned(0, 4);
    signal p_hb : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_kl : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_co : unsigned(0 downto 0) := to_unsigned(0, 1);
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
    signal n_map : unsigned(36 downto 0) := (others => '0');
    -- its reader: a pass for every column, the next but one of the cell that is being drawn. Ten slots of two clocks (the weight's address, the cell's address; then half of the weight in
    -- each clock): three rows for the height, three for the slope down, old and new for the easing; a slot between them clears the sum
    signal mp_j : unsigned(4 downto 0) := (others => '1');
    signal mp_k, mp_n1, mp_cc, mp_cl, mp_ac : unsigned(5 downto 0) := (others => '0');
    signal mp_r, mp_rn, mp_ar, mp_ro : unsigned(4 downto 0) := (others => '0');
    signal mp_go, mp_run, mp_st, mp_bd, mp_rep, mp_first, mp_set, mp_a0, mp_clr, mp_up, mp_dw : std_logic := '0';
    signal mp_aw : unsigned(2 downto 0) := (others => '0');
    signal mp_z  : std_logic_vector(1 to 5) := (others => '0');
    signal mp_w, mp_m : unsigned(11 downto 0) := (others => '0');
    signal mp_dg : unsigned(6 downto 0) := (others => '0');
    signal mp_p1 : unsigned(14 downto 0) := (others => '0');
    signal mp_p2 : unsigned(15 downto 0) := (others => '0');
    signal mp_p  : unsigned(18 downto 0) := (others => '0');
    signal mp_pa, mp_a : unsigned(17 downto 0) := (others => '0');
    -- the walk along the line: height += slope, slope += 2 x bend, the bend new for every cell; the slope down on straight lines
    signal mp_vn, mp_vc : unsigned(14 downto 0) := (others => '0');
    signal mp_dd, mp_d1 : unsigned(15 downto 0) := (others => '0');
    signal mp_ec : unsigned(16 downto 0) := (others => '0');
    signal mp_s  : unsigned(21 downto 0) := (others => '0');
    signal mp_v  : unsigned(24 downto 0) := (others => '0');
    signal mp_dn, mp_dc, mp_dp : unsigned(11 downto 0) := (others => '0');
    signal mp_g  : unsigned(12 downto 0) := (others => '0');
    signal mp_y  : unsigned(17 downto 0) := (others => '0');
    signal n_map_d1 : unsigned(36 downto 0) := (others => '0');
    signal n_map_d2 : unsigned(36 downto 0) := (others => '0');
    signal n_map_d3 : unsigned(36 downto 0) := (others => '0');
    signal n_map_d4 : unsigned(36 downto 0) := (others => '0');
    signal n_map_d5 : unsigned(36 downto 0) := (others => '0');
    signal n_x_my : unsigned(12 downto 0) := (others => '0');
    signal w54 : unsigned(3 downto 0);
    signal w55 : unsigned(12 downto 0);
    signal n_x_mc : unsigned(12 downto 0) := (others => '0');
    signal w56 : unsigned(3 downto 0);
    signal w57 : unsigned(12 downto 0);
    signal n_ux : unsigned(10 downto 0) := (others => '0');
    signal w58 : unsigned(13 downto 0);
    signal w59 : unsigned(0 downto 0);
    signal w60 : unsigned(14 downto 0);
    signal w61 : unsigned(14 downto 0);
    signal w62 : unsigned(11 downto 0);
    signal w63 : unsigned(0 downto 0);
    signal w64 : unsigned(13 downto 0);
    signal w65 : unsigned(8 downto 0);
    signal w66 : unsigned(12 downto 0);
    signal w67 : unsigned(10 downto 0);
    signal n_ux_d1 : unsigned(10 downto 0) := (others => '0');
    signal n_ux_d2 : unsigned(10 downto 0) := (others => '0');
    signal n_ux_d3 : unsigned(10 downto 0) := (others => '0');
    signal n_ux_d4 : unsigned(10 downto 0) := (others => '0');
    signal n_pw_0 : unsigned(15 downto 0) := (others => '0');
    signal w68 : unsigned(11 downto 0);
    signal w69 : unsigned(3 downto 0);
    signal w70 : unsigned(15 downto 0);
    signal n_pw_1 : unsigned(15 downto 0) := (others => '0');
    signal w71 : unsigned(3 downto 0);
    signal w72 : unsigned(15 downto 0);
    signal n_x_ty : unsigned(8 downto 0) := (others => '0');
    signal w73 : unsigned(12 downto 0);
    signal w74 : unsigned(0 downto 0);
    signal w75 : unsigned(12 downto 0);
    signal w76 : unsigned(8 downto 0);
    signal n_x_tc : unsigned(8 downto 0) := (others => '0');
    signal w77 : unsigned(12 downto 0);
    signal w78 : unsigned(0 downto 0);
    signal w79 : unsigned(12 downto 0);
    signal w80 : unsigned(8 downto 0);
    signal n_pw_2 : unsigned(11 downto 0) := (others => '0');
    signal w81 : unsigned(11 downto 0);
    signal w82 : unsigned(0 downto 0);
    signal w83 : unsigned(11 downto 0);
    signal n_pw_s25 : unsigned(19 downto 0) := (others => '0');
    signal w84 : unsigned(19 downto 0);
    signal w85 : unsigned(19 downto 0);
    signal n_ax : unsigned(9 downto 0) := (others => '0');
    signal w86 : unsigned(0 downto 0);
    signal w87 : unsigned(10 downto 0);
    signal w88 : unsigned(9 downto 0);
    signal n_ay : unsigned(9 downto 0) := (others => '0');
    signal w89 : unsigned(10 downto 0);
    signal w90 : unsigned(0 downto 0);
    signal w91 : unsigned(10 downto 0);
    signal w92 : unsigned(9 downto 0);
    signal n_x_wy : unsigned(7 downto 0) := (others => '0');
    signal w93 : unsigned(9 downto 0);
    signal w94 : unsigned(7 downto 0);
    signal n_x_wc : unsigned(7 downto 0) := (others => '0');
    signal w95 : unsigned(8 downto 0);
    signal w96 : unsigned(7 downto 0);
    signal n_pw : unsigned(13 downto 0) := (others => '0');
    signal w97 : unsigned(19 downto 0);
    signal w98 : unsigned(20 downto 0);
    signal w99 : unsigned(13 downto 0);
    signal n_big : unsigned(9 downto 0) := (others => '0');
    signal w100 : unsigned(0 downto 0);
    signal w101 : unsigned(9 downto 0);
    signal n_sml : unsigned(9 downto 0) := (others => '0');
    signal w102 : unsigned(9 downto 0);
    signal n_pa : unsigned(8 downto 0) := (others => '0');
    signal w103 : unsigned(8 downto 0);
    signal w104 : unsigned(9 downto 0);
    signal w105 : unsigned(8 downto 0);
    signal n_pa_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_pa_d2 : unsigned(8 downto 0) := (others => '0');
    signal n_pa_d3 : unsigned(8 downto 0) := (others => '0');
    signal n_len : unsigned(10 downto 0) := (others => '0');
    signal w106 : unsigned(8 downto 0);
    signal w107 : unsigned(10 downto 0);
    signal n_sd : unsigned(6 downto 0) := (others => '0');
    signal w108 : unsigned(6 downto 0);
    signal w109 : unsigned(0 downto 0);
    signal w110 : unsigned(0 downto 0);
    signal w111 : unsigned(6 downto 0);
    signal n_cd : unsigned(6 downto 0) := (others => '0');
    signal w112 : unsigned(6 downto 0);
    signal w113 : unsigned(0 downto 0);
    signal w114 : unsigned(6 downto 0);
    signal n_k1 : unsigned(0 downto 0) := (others => '0');
    signal w115 : unsigned(0 downto 0);
    signal w116 : unsigned(0 downto 0);
    signal w117 : unsigned(0 downto 0);
    signal w118 : unsigned(0 downto 0);
    signal w119 : unsigned(0 downto 0);
    signal n_k0 : unsigned(0 downto 0) := (others => '0');
    signal w120 : unsigned(0 downto 0);
    signal w121 : unsigned(0 downto 0);
    signal w122 : unsigned(0 downto 0);
    signal w123 : unsigned(0 downto 0);
    signal w124 : unsigned(0 downto 0);
    signal n_len2 : unsigned(10 downto 0) := (others => '0');
    signal n_st : unsigned(1 downto 0) := (others => '0');
    signal w125 : unsigned(1 downto 0);
    signal w126 : unsigned(0 downto 0);
    signal w127 : unsigned(0 downto 0);
    signal w128 : unsigned(0 downto 0);
    signal w129 : unsigned(0 downto 0);
    signal w130 : unsigned(0 downto 0);
    signal w131 : unsigned(0 downto 0);
    signal w132 : unsigned(1 downto 0);
    signal w133 : unsigned(1 downto 0);
    signal n_st_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_st_d2 : unsigned(1 downto 0) := (others => '0');
    signal n_st_d3 : unsigned(1 downto 0) := (others => '0');
    signal n_st_d4 : unsigned(1 downto 0) := (others => '0');
    signal n_st_d5 : unsigned(1 downto 0) := (others => '0');
    signal n_st_d6 : unsigned(1 downto 0) := (others => '0');
    signal n_st_d7 : unsigned(1 downto 0) := (others => '0');
    signal n_st_d8 : unsigned(1 downto 0) := (others => '0');
    signal n_st_d9 : unsigned(1 downto 0) := (others => '0');
    signal n_xoxxx : unsigned(1 downto 0) := (others => '0');
    signal n_sq1_0 : unsigned(11 downto 0) := (others => '0');
    signal w134 : unsigned(11 downto 0);
    signal n_sq1_1 : unsigned(5 downto 0) := (others => '0');
    signal w135 : unsigned(5 downto 0);
    signal n_sq2_0 : unsigned(11 downto 0) := (others => '0');
    signal w136 : unsigned(11 downto 0);
    signal n_sq2_1 : unsigned(5 downto 0) := (others => '0');
    signal w137 : unsigned(5 downto 0);
    signal n_ms : unsigned(4 downto 0) := (others => '0');
    signal w138 : unsigned(4 downto 0);
    signal w139 : unsigned(4 downto 0);
    signal w140 : unsigned(4 downto 0);
    signal w141 : unsigned(4 downto 0);
    signal w142 : unsigned(4 downto 0);
    signal w143 : unsigned(4 downto 0);
    signal w144 : unsigned(4 downto 0);
    signal w145 : unsigned(0 downto 0);
    signal w146 : unsigned(4 downto 0);
    signal w147 : unsigned(4 downto 0);
    signal n_vx : unsigned(7 downto 0) := (others => '0');
    signal w148 : unsigned(11 downto 0);
    signal w149 : unsigned(11 downto 0);
    signal w150 : unsigned(11 downto 0);
    signal w151 : unsigned(11 downto 0);
    signal w152 : unsigned(13 downto 0);
    signal w153 : unsigned(13 downto 0);
    signal w154 : unsigned(10 downto 0);
    signal w155 : unsigned(7 downto 0);
    signal n_vx_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_vy : unsigned(7 downto 0) := (others => '0');
    signal w156 : unsigned(10 downto 0);
    signal w157 : unsigned(11 downto 0);
    signal w158 : unsigned(11 downto 0);
    signal w159 : unsigned(11 downto 0);
    signal w160 : unsigned(11 downto 0);
    signal w161 : unsigned(13 downto 0);
    signal w162 : unsigned(13 downto 0);
    signal w163 : unsigned(10 downto 0);
    signal w164 : unsigned(7 downto 0);
    signal n_vy_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_hv : unsigned(5 downto 0) := (others => '0');
    signal w165 : unsigned(11 downto 0);
    signal w166 : unsigned(5 downto 0);
    signal w167 : unsigned(2 downto 0);
    signal w168 : unsigned(0 downto 0);
    signal w169 : unsigned(2 downto 0);
    signal w170 : unsigned(5 downto 0);
    signal n_fa : unsigned(5 downto 0) := (others => '0');
    signal w171 : unsigned(0 downto 0);
    signal w172 : unsigned(0 downto 0);
    signal w173 : unsigned(0 downto 0);
    signal w174 : unsigned(6 downto 0);
    signal w175 : unsigned(7 downto 0);
    signal w176 : unsigned(0 downto 0);
    signal w177 : unsigned(0 downto 0);
    signal w178 : unsigned(1 downto 0);
    signal w179 : unsigned(8 downto 0);
    signal w180 : unsigned(0 downto 0);
    signal w181 : unsigned(0 downto 0);
    signal w182 : unsigned(7 downto 0);
    signal w183 : unsigned(5 downto 0);
    signal n_fa_d1 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d2 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d3 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d4 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d5 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d6 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d7 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d8 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d9 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d10 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d11 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d12 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d13 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d14 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d15 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d16 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d17 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d18 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d19 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d20 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d21 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d22 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d23 : unsigned(5 downto 0) := (others => '0');
    signal n_fa_d24 : unsigned(5 downto 0) := (others => '0');
    signal n_sq1 : unsigned(13 downto 0) := (others => '0');
    signal w184 : unsigned(13 downto 0);
    signal w185 : unsigned(13 downto 0);
    signal n_sq2 : unsigned(13 downto 0) := (others => '0');
    signal w186 : unsigned(13 downto 0);
    signal w187 : unsigned(13 downto 0);
    signal n_un : unsigned(7 downto 0) := (others => '0');
    signal w188 : unsigned(7 downto 0);
    signal n_hh : unsigned(5 downto 0) := (others => '0');
    signal w189 : unsigned(6 downto 0);
    signal w190 : unsigned(5 downto 0);
    signal n_hh_d1 : unsigned(5 downto 0) := (others => '0');
    signal n_hh_d2 : unsigned(5 downto 0) := (others => '0');
    signal n_hh_d3 : unsigned(5 downto 0) := (others => '0');
    signal n_hh_d4 : unsigned(5 downto 0) := (others => '0');
    signal n_hh_d5 : unsigned(5 downto 0) := (others => '0');
    signal n_hh_d6 : unsigned(5 downto 0) := (others => '0');
    signal n_hh_d7 : unsigned(5 downto 0) := (others => '0');
    signal n_sn : unsigned(7 downto 0) := (others => '0');
    signal w191 : unsigned(0 downto 0);
    signal w192 : unsigned(6 downto 0);
    signal w193 : unsigned(6 downto 0);
    signal w194 : unsigned(7 downto 0);
    signal w195 : unsigned(0 downto 0);
    signal w196 : unsigned(7 downto 0);
    signal n_cs : unsigned(5 downto 0) := (others => '0');
    signal w197 : unsigned(0 downto 0);
    signal w198 : unsigned(4 downto 0);
    signal w199 : unsigned(4 downto 0);
    signal w200 : unsigned(5 downto 0);
    signal w201 : unsigned(0 downto 0);
    signal w202 : unsigned(0 downto 0);
    signal w203 : unsigned(0 downto 0);
    signal w204 : unsigned(5 downto 0);
    signal n_cs_d1 : unsigned(5 downto 0) := (others => '0');
    signal n_cs_d2 : unsigned(5 downto 0) := (others => '0');
    signal n_nx_0 : unsigned(11 downto 0) := (others => '0');
    signal w205 : unsigned(3 downto 0);
    signal w206 : unsigned(11 downto 0);
    signal n_nx_1 : unsigned(11 downto 0) := (others => '0');
    signal w207 : unsigned(3 downto 0);
    signal w208 : unsigned(11 downto 0);
    signal n_ny_0 : unsigned(11 downto 0) := (others => '0');
    signal w209 : unsigned(3 downto 0);
    signal w210 : unsigned(11 downto 0);
    signal n_ny_1 : unsigned(11 downto 0) := (others => '0');
    signal w211 : unsigned(3 downto 0);
    signal w212 : unsigned(11 downto 0);
    signal n_nx : unsigned(9 downto 0) := (others => '0');
    signal w213 : unsigned(15 downto 0);
    signal w214 : unsigned(15 downto 0);
    signal w215 : unsigned(9 downto 0);
    signal n_nx_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_ny : unsigned(9 downto 0) := (others => '0');
    signal w216 : unsigned(15 downto 0);
    signal w217 : unsigned(15 downto 0);
    signal w218 : unsigned(9 downto 0);
    signal n_ny_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_qa_0 : unsigned(11 downto 0) := (others => '0');
    signal w219 : unsigned(3 downto 0);
    signal w220 : unsigned(11 downto 0);
    signal n_qa_1 : unsigned(11 downto 0) := (others => '0');
    signal w221 : unsigned(3 downto 0);
    signal w222 : unsigned(11 downto 0);
    signal n_qa : unsigned(9 downto 0) := (others => '0');
    signal w223 : unsigned(15 downto 0);
    signal w224 : unsigned(15 downto 0);
    signal w225 : unsigned(9 downto 0);
    signal n_nl : unsigned(7 downto 0) := (others => '0');
    signal w226 : unsigned(7 downto 0);
    signal w227 : unsigned(7 downto 0);
    signal w228 : unsigned(8 downto 0);
    signal w229 : unsigned(7 downto 0);
    signal n_dx_0 : unsigned(13 downto 0) := (others => '0');
    signal w230 : unsigned(7 downto 0);
    signal w231 : unsigned(3 downto 0);
    signal w232 : unsigned(13 downto 0);
    signal n_dx_1 : unsigned(12 downto 0) := (others => '0');
    signal w233 : unsigned(3 downto 0);
    signal w234 : unsigned(12 downto 0);
    signal n_dyu_0 : unsigned(13 downto 0) := (others => '0');
    signal w235 : unsigned(7 downto 0);
    signal w236 : unsigned(3 downto 0);
    signal w237 : unsigned(13 downto 0);
    signal n_dyu_1 : unsigned(12 downto 0) := (others => '0');
    signal w238 : unsigned(3 downto 0);
    signal w239 : unsigned(12 downto 0);
    signal n_l1_0 : unsigned(11 downto 0) := (others => '0');
    signal w240 : unsigned(3 downto 0);
    signal w241 : unsigned(11 downto 0);
    signal n_l1_1 : unsigned(8 downto 0) := (others => '0');
    signal w242 : unsigned(1 downto 0);
    signal w243 : unsigned(8 downto 0);
    signal n_dx : unsigned(11 downto 0) := (others => '0');
    signal w244 : unsigned(16 downto 0);
    signal w245 : unsigned(17 downto 0);
    signal w246 : unsigned(11 downto 0);
    signal n_dx_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_dx_d2 : unsigned(11 downto 0) := (others => '0');
    signal n_dyu : unsigned(11 downto 0) := (others => '0');
    signal w247 : unsigned(16 downto 0);
    signal w248 : unsigned(17 downto 0);
    signal w249 : unsigned(11 downto 0);
    signal n_dyu_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_dyu_d2 : unsigned(11 downto 0) := (others => '0');
    signal n_l1 : unsigned(7 downto 0) := (others => '0');
    signal w250 : unsigned(12 downto 0);
    signal w251 : unsigned(12 downto 0);
    signal w252 : unsigned(7 downto 0);
    signal n_em : unsigned(10 downto 0) := (others => '0');
    signal w253 : unsigned(0 downto 0);
    signal w254 : unsigned(11 downto 0);
    signal w255 : unsigned(10 downto 0);
    signal n_l2_0 : unsigned(11 downto 0) := (others => '0');
    signal w256 : unsigned(11 downto 0);
    signal n_ey : unsigned(7 downto 0) := (others => '0');
    signal w257 : unsigned(0 downto 0);
    signal w258 : unsigned(8 downto 0);
    signal w259 : unsigned(0 downto 0);
    signal w260 : unsigned(8 downto 0);
    signal w261 : unsigned(11 downto 0);
    signal w262 : unsigned(3 downto 0);
    signal w263 : unsigned(0 downto 0);
    signal w264 : unsigned(7 downto 0);
    signal n_al : unsigned(12 downto 0) := (others => '0');
    signal n_al_a, n_al_b, n_al_j : unsigned(4 downto 0) := (others => '0');
    signal n_al_o : std_logic := '0';
    signal n_al_0 : unsigned(12 downto 0) := (others => '0');
    signal n_fl : unsigned(7 downto 0) := (others => '0');
    signal w265 : unsigned(7 downto 0);
    signal w266 : unsigned(8 downto 0);
    signal w267 : unsigned(9 downto 0);
    signal w268 : unsigned(7 downto 0);
    signal n_xoxx : unsigned(1 downto 0) := (others => '0');
    signal n_dy : unsigned(8 downto 0) := (others => '0');
    signal w269 : unsigned(0 downto 0);
    signal w270 : unsigned(7 downto 0);
    signal w271 : unsigned(8 downto 0);
    signal w272 : unsigned(0 downto 0);
    signal w273 : unsigned(8 downto 0);
    signal n_c_u : unsigned(13 downto 0) := (others => '0');
    signal w274 : unsigned(13 downto 0);
    signal w275 : unsigned(13 downto 0);
    signal n_ln : unsigned(7 downto 0) := (others => '0');
    signal w276 : unsigned(7 downto 0);
    signal w277 : unsigned(0 downto 0);
    signal w278 : unsigned(7 downto 0);
    signal n_ln_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_ln_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_ln_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_ln_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_ln_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_ln_d6 : unsigned(7 downto 0) := (others => '0');
    signal n_ln_d7 : unsigned(7 downto 0) := (others => '0');
    signal n_ln_d8 : unsigned(7 downto 0) := (others => '0');
    signal n_ln_d9 : unsigned(7 downto 0) := (others => '0');
    signal n_xo : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d2 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d3 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d4 : unsigned(1 downto 0) := (others => '0');
    signal n_c_d : unsigned(14 downto 0) := (others => '0');
    signal w279 : unsigned(12 downto 0);
    signal w280 : unsigned(0 downto 0);
    signal w281 : unsigned(0 downto 0);
    signal w282 : unsigned(13 downto 0);
    signal w283 : unsigned(0 downto 0);
    signal w284 : unsigned(0 downto 0);
    signal w285 : unsigned(15 downto 0);
    signal w286 : unsigned(14 downto 0);
    signal n_c_v : unsigned(10 downto 0) := (others => '0');
    signal w287 : unsigned(10 downto 0);
    signal n_c_dc : unsigned(5 downto 0) := (others => '0');
    signal w288 : unsigned(5 downto 0);
    signal w289 : unsigned(3 downto 0);
    signal w290 : unsigned(5 downto 0);
    signal w291 : unsigned(5 downto 0);
    signal w292 : unsigned(5 downto 0);
    signal w293 : unsigned(6 downto 0);
    signal w294 : unsigned(5 downto 0);
    signal n_xox : unsigned(1 downto 0) := (others => '0');
    signal n_c_r : unsigned(12 downto 0) := (others => '0');
    signal w295 : unsigned(12 downto 0);
    signal w296 : unsigned(13 downto 0);
    signal w297 : unsigned(0 downto 0);
    signal w298 : unsigned(0 downto 0);
    signal w299 : unsigned(13 downto 0);
    signal w300 : unsigned(0 downto 0);
    signal w301 : unsigned(0 downto 0);
    signal w302 : unsigned(15 downto 0);
    signal w303 : unsigned(14 downto 0);
    signal w304 : unsigned(12 downto 0);
    signal n_c_r_d1 : unsigned(12 downto 0) := (others => '0');
    signal n_c_vv : unsigned(10 downto 0) := (others => '0');
    signal w305 : unsigned(9 downto 0);
    signal w306 : unsigned(1 downto 0);
    signal w307 : unsigned(0 downto 0);
    signal w308 : unsigned(0 downto 0);
    signal w309 : unsigned(3 downto 0);
    signal w310 : unsigned(2 downto 0);
    signal w311 : unsigned(0 downto 0);
    signal w312 : unsigned(2 downto 0);
    signal w313 : unsigned(0 downto 0);
    signal w314 : unsigned(11 downto 0);
    signal w315 : unsigned(10 downto 0);
    signal n_c_cv : unsigned(10 downto 0) := (others => '0');
    signal w316 : unsigned(10 downto 0);
    signal n_c_cu : unsigned(10 downto 0) := (others => '0');
    signal w317 : unsigned(9 downto 0);
    signal w318 : unsigned(0 downto 0);
    signal w319 : unsigned(0 downto 0);
    signal w320 : unsigned(0 downto 0);
    signal w321 : unsigned(0 downto 0);
    signal w322 : unsigned(3 downto 0);
    signal w323 : unsigned(10 downto 0);
    signal n_c_ye : unsigned(4 downto 0) := (others => '0');
    signal w324 : unsigned(9 downto 0);
    signal w325 : unsigned(5 downto 0);
    signal w326 : unsigned(4 downto 0);
    signal w327 : unsigned(0 downto 0);
    signal w328 : unsigned(5 downto 0);
    signal w329 : unsigned(4 downto 0);
    signal n_c_yo : unsigned(4 downto 0) := (others => '0');
    signal w330 : unsigned(4 downto 0);
    signal n_c_yf : unsigned(4 downto 0) := (others => '0');
    signal w331 : unsigned(3 downto 0);
    signal w332 : unsigned(0 downto 0);
    signal w333 : unsigned(3 downto 0);
    signal w334 : unsigned(0 downto 0);
    signal w335 : unsigned(4 downto 0);
    signal n_c_yf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_yf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_yf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_yf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_yf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_yf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_yf_d7 : unsigned(4 downto 0) := (others => '0');
    signal n_c_cw : unsigned(10 downto 0) := (others => '0');
    signal w336 : unsigned(9 downto 0);
    signal w337 : unsigned(1 downto 0);
    signal w338 : unsigned(0 downto 0);
    signal w339 : unsigned(3 downto 0);
    signal w340 : unsigned(2 downto 0);
    signal w341 : unsigned(11 downto 0);
    signal w342 : unsigned(10 downto 0);
    signal n_c_xe : unsigned(7 downto 0) := (others => '0');
    signal w343 : unsigned(8 downto 0);
    signal w344 : unsigned(7 downto 0);
    signal w345 : unsigned(0 downto 0);
    signal w346 : unsigned(8 downto 0);
    signal w347 : unsigned(7 downto 0);
    signal n_c_xo : unsigned(7 downto 0) := (others => '0');
    signal w348 : unsigned(7 downto 0);
    signal n_c_xf : unsigned(4 downto 0) := (others => '0');
    signal w349 : unsigned(3 downto 0);
    signal w350 : unsigned(0 downto 0);
    signal w351 : unsigned(3 downto 0);
    signal w352 : unsigned(0 downto 0);
    signal w353 : unsigned(4 downto 0);
    signal n_c_xf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_xf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_xf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pe : unsigned(4 downto 0) := (others => '0');
    signal w354 : unsigned(5 downto 0);
    signal w355 : unsigned(4 downto 0);
    signal w356 : unsigned(0 downto 0);
    signal w357 : unsigned(5 downto 0);
    signal w358 : unsigned(4 downto 0);
    signal n_c_po : unsigned(4 downto 0) := (others => '0');
    signal w359 : unsigned(4 downto 0);
    signal n_c_pf : unsigned(4 downto 0) := (others => '0');
    signal w360 : unsigned(3 downto 0);
    signal w361 : unsigned(0 downto 0);
    signal w362 : unsigned(3 downto 0);
    signal w363 : unsigned(0 downto 0);
    signal w364 : unsigned(4 downto 0);
    signal n_c_pf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_ze : unsigned(3 downto 0) := (others => '0');
    signal w365 : unsigned(3 downto 0);
    signal w366 : unsigned(0 downto 0);
    signal w367 : unsigned(4 downto 0);
    signal w368 : unsigned(3 downto 0);
    signal n_c_zo : unsigned(3 downto 0) := (others => '0');
    signal w369 : unsigned(3 downto 0);
    signal w370 : unsigned(0 downto 0);
    signal w371 : unsigned(4 downto 0);
    signal w372 : unsigned(3 downto 0);
    signal n_c_qe : unsigned(3 downto 0) := (others => '0');
    signal w373 : unsigned(8 downto 0);
    signal w374 : unsigned(4 downto 0);
    signal w375 : unsigned(3 downto 0);
    signal w376 : unsigned(0 downto 0);
    signal w377 : unsigned(4 downto 0);
    signal w378 : unsigned(3 downto 0);
    signal n_c_qo : unsigned(3 downto 0) := (others => '0');
    signal w379 : unsigned(3 downto 0);
    signal n_c_qf : unsigned(4 downto 0) := (others => '0');
    signal w380 : unsigned(3 downto 0);
    signal w381 : unsigned(0 downto 0);
    signal w382 : unsigned(3 downto 0);
    signal w383 : unsigned(0 downto 0);
    signal w384 : unsigned(4 downto 0);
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
    signal n_sc00 : unsigned(3 downto 0) := (others => '0');
    signal w385 : unsigned(0 downto 0);
    signal n_sc00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc01 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc11 : unsigned(3 downto 0) := (others => '0');
    signal n_l_yd0 : unsigned(4 downto 0) := (others => '0');
    signal w386 : unsigned(4 downto 0);
    signal n_l_yd1 : unsigned(4 downto 0) := (others => '0');
    signal w387 : unsigned(4 downto 0);
    signal n_l_cd0 : unsigned(4 downto 0) := (others => '0');
    signal w388 : unsigned(4 downto 0);
    signal n_l_cd1 : unsigned(4 downto 0) := (others => '0');
    signal w389 : unsigned(4 downto 0);
    signal n_l_ym0 : unsigned(8 downto 0) := (others => '0');
    signal w390 : unsigned(9 downto 0);
    signal w391 : unsigned(8 downto 0);
    signal n_l_ym1 : unsigned(8 downto 0) := (others => '0');
    signal w392 : unsigned(9 downto 0);
    signal w393 : unsigned(8 downto 0);
    signal n_l_cm0 : unsigned(8 downto 0) := (others => '0');
    signal w394 : unsigned(9 downto 0);
    signal w395 : unsigned(8 downto 0);
    signal n_l_cm1 : unsigned(8 downto 0) := (others => '0');
    signal w396 : unsigned(9 downto 0);
    signal w397 : unsigned(8 downto 0);
    signal n_l_yh0 : unsigned(7 downto 0) := (others => '0');
    signal w398 : unsigned(7 downto 0);
    signal w399 : unsigned(9 downto 0);
    signal w400 : unsigned(7 downto 0);
    signal n_l_yh0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh1 : unsigned(7 downto 0) := (others => '0');
    signal w401 : unsigned(7 downto 0);
    signal w402 : unsigned(9 downto 0);
    signal w403 : unsigned(7 downto 0);
    signal n_l_ch0 : unsigned(7 downto 0) := (others => '0');
    signal w404 : unsigned(7 downto 0);
    signal w405 : unsigned(9 downto 0);
    signal w406 : unsigned(7 downto 0);
    signal n_l_ch0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch1 : unsigned(7 downto 0) := (others => '0');
    signal w407 : unsigned(7 downto 0);
    signal w408 : unsigned(9 downto 0);
    signal w409 : unsigned(7 downto 0);
    signal n_xoxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_xoxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_l_ye : unsigned(8 downto 0) := (others => '0');
    signal w410 : unsigned(8 downto 0);
    signal n_l_ce : unsigned(8 downto 0) := (others => '0');
    signal w411 : unsigned(8 downto 0);
    signal n_fe : unsigned(7 downto 0) := (others => '0');
    signal w412 : unsigned(0 downto 0);
    signal w413 : unsigned(0 downto 0);
    signal w414 : unsigned(7 downto 0);
    signal n_he : unsigned(7 downto 0) := (others => '0');
    signal w415 : unsigned(0 downto 0);
    signal w416 : unsigned(7 downto 0);
    signal n_he_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_he_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_he_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w417 : unsigned(2 downto 0);
    signal w418 : unsigned(11 downto 0);
    signal n_l_yg_1 : unsigned(10 downto 0) := (others => '0');
    signal w419 : unsigned(1 downto 0);
    signal w420 : unsigned(10 downto 0);
    signal n_l_cg_0 : unsigned(11 downto 0) := (others => '0');
    signal w421 : unsigned(2 downto 0);
    signal w422 : unsigned(11 downto 0);
    signal n_l_cg_1 : unsigned(10 downto 0) := (others => '0');
    signal w423 : unsigned(1 downto 0);
    signal w424 : unsigned(10 downto 0);
    signal n_kq_0 : unsigned(7 downto 0) := (others => '0');
    signal w425 : unsigned(1 downto 0);
    signal w426 : unsigned(4 downto 0);
    signal w427 : unsigned(3 downto 0);
    signal w428 : unsigned(7 downto 0);
    signal n_kq_1 : unsigned(4 downto 0) := (others => '0');
    signal w429 : unsigned(0 downto 0);
    signal w430 : unsigned(4 downto 0);
    signal n_gm : unsigned(6 downto 0) := (others => '0');
    signal w431 : unsigned(6 downto 0);
    signal w432 : unsigned(6 downto 0);
    signal w433 : unsigned(6 downto 0);
    signal n_gm_d1 : unsigned(6 downto 0) := (others => '0');
    signal n_gm_d2 : unsigned(6 downto 0) := (others => '0');
    signal n_l_yg : unsigned(8 downto 0) := (others => '0');
    signal w434 : unsigned(13 downto 0);
    signal w435 : unsigned(13 downto 0);
    signal w436 : unsigned(8 downto 0);
    signal n_l_cg : unsigned(8 downto 0) := (others => '0');
    signal w437 : unsigned(13 downto 0);
    signal w438 : unsigned(13 downto 0);
    signal w439 : unsigned(8 downto 0);
    signal n_kq : unsigned(8 downto 0) := (others => '0');
    signal w440 : unsigned(8 downto 0);
    signal w441 : unsigned(8 downto 0);
    signal n_gt : unsigned(5 downto 0) := (others => '0');
    signal w442 : unsigned(5 downto 0);
    signal n_l_y : unsigned(7 downto 0) := (others => '0');
    signal w443 : unsigned(9 downto 0);
    signal w444 : unsigned(7 downto 0);
    signal n_l_c : unsigned(7 downto 0) := (others => '0');
    signal w445 : unsigned(9 downto 0);
    signal w446 : unsigned(7 downto 0);
    signal n_lq_0 : unsigned(9 downto 0) := (others => '0');
    signal w447 : unsigned(5 downto 0);
    signal w448 : unsigned(3 downto 0);
    signal w449 : unsigned(9 downto 0);
    signal n_lq_1 : unsigned(7 downto 0) := (others => '0');
    signal w450 : unsigned(1 downto 0);
    signal w451 : unsigned(7 downto 0);
    signal n_xoxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_lq : unsigned(11 downto 0) := (others => '0');
    signal w452 : unsigned(11 downto 0);
    signal w453 : unsigned(11 downto 0);
    signal n_wyy : unsigned(4 downto 0) := (others => '0');
    signal w454 : unsigned(4 downto 0);
    signal w455 : unsigned(4 downto 0);
    signal w456 : unsigned(4 downto 0);
    signal w457 : unsigned(4 downto 0);
    signal n_wcc : unsigned(5 downto 0) := (others => '0');
    signal w458 : unsigned(0 downto 0);
    signal w459 : unsigned(4 downto 0);
    signal w460 : unsigned(5 downto 0);
    signal w461 : unsigned(5 downto 0);
    signal w462 : unsigned(0 downto 0);
    signal w463 : unsigned(5 downto 0);
    signal n_sh_y_0 : unsigned(11 downto 0) := (others => '0');
    signal w464 : unsigned(3 downto 0);
    signal w465 : unsigned(11 downto 0);
    signal n_sh_y_1 : unsigned(10 downto 0) := (others => '0');
    signal w466 : unsigned(2 downto 0);
    signal w467 : unsigned(10 downto 0);
    signal n_sh_c_0 : unsigned(10 downto 0) := (others => '0');
    signal w468 : unsigned(6 downto 0);
    signal w469 : unsigned(4 downto 0);
    signal w470 : unsigned(3 downto 0);
    signal w471 : unsigned(10 downto 0);
    signal n_sh_c_1 : unsigned(6 downto 0) := (others => '0');
    signal w472 : unsigned(0 downto 0);
    signal w473 : unsigned(6 downto 0);
    signal n_sh_y : unsigned(8 downto 0) := (others => '0');
    signal w474 : unsigned(14 downto 0);
    signal w475 : unsigned(14 downto 0);
    signal w476 : unsigned(8 downto 0);
    signal n_sh_c : unsigned(7 downto 0) := (others => '0');
    signal w477 : unsigned(10 downto 0);
    signal w478 : unsigned(11 downto 0);
    signal w479 : unsigned(7 downto 0);
    signal n_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w480 : unsigned(7 downto 0);
    signal w481 : unsigned(3 downto 0);
    signal w482 : unsigned(11 downto 0);
    signal n_yg_1 : unsigned(7 downto 0) := (others => '0');
    signal w483 : unsigned(0 downto 0);
    signal w484 : unsigned(7 downto 0);
    signal n_kg_0 : unsigned(11 downto 0) := (others => '0');
    signal w485 : unsigned(0 downto 0);
    signal w486 : unsigned(1 downto 0);
    signal w487 : unsigned(0 downto 0);
    signal w488 : unsigned(0 downto 0);
    signal w489 : unsigned(0 downto 0);
    signal w490 : unsigned(1 downto 0);
    signal w491 : unsigned(1 downto 0);
    signal w492 : unsigned(4 downto 0);
    signal w493 : unsigned(7 downto 0);
    signal w494 : unsigned(3 downto 0);
    signal w495 : unsigned(11 downto 0);
    signal n_kg_1 : unsigned(9 downto 0) := (others => '0');
    signal w496 : unsigned(1 downto 0);
    signal w497 : unsigned(9 downto 0);
    signal n_y2 : unsigned(8 downto 0) := (others => '0');
    signal w498 : unsigned(7 downto 0);
    signal w499 : unsigned(9 downto 0);
    signal w500 : unsigned(0 downto 0);
    signal w501 : unsigned(0 downto 0);
    signal w502 : unsigned(0 downto 0);
    signal w503 : unsigned(7 downto 0);
    signal w504 : unsigned(0 downto 0);
    signal w505 : unsigned(0 downto 0);
    signal w506 : unsigned(0 downto 0);
    signal w507 : unsigned(8 downto 0);
    signal n_k2 : unsigned(7 downto 0) := (others => '0');
    signal w508 : unsigned(7 downto 0);
    signal n_yg : unsigned(7 downto 0) := (others => '0');
    signal w509 : unsigned(11 downto 0);
    signal w510 : unsigned(12 downto 0);
    signal w511 : unsigned(7 downto 0);
    signal n_kg : unsigned(7 downto 0) := (others => '0');
    signal w512 : unsigned(13 downto 0);
    signal w513 : unsigned(13 downto 0);
    signal w514 : unsigned(7 downto 0);
    signal n_ys : unsigned(7 downto 0) := (others => '0');
    signal w515 : unsigned(0 downto 0);
    signal w516 : unsigned(9 downto 0);
    signal w517 : unsigned(1 downto 0);
    signal w518 : unsigned(0 downto 0);
    signal w519 : unsigned(7 downto 0);
    signal n_ys_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_ys_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_ys_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_ys_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_ys_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_ys_d6 : unsigned(7 downto 0) := (others => '0');
    signal n_ks : unsigned(7 downto 0) := (others => '0');
    signal w520 : unsigned(8 downto 0);
    signal w521 : unsigned(0 downto 0);
    signal w522 : unsigned(7 downto 0);
    signal n_ks_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_ks_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_ks_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_ks_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_z_ca : unsigned(8 downto 0) := (others => '0');
    signal w523 : unsigned(8 downto 0);
    signal n_z_c : unsigned(7 downto 0) := (others => '0');
    signal w524 : unsigned(8 downto 0);
    signal w525 : unsigned(9 downto 0);
    signal w526 : unsigned(7 downto 0);
    signal n_z_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_z_a : unsigned(8 downto 0) := (others => '0');
    signal w527 : unsigned(8 downto 0);
    signal n_z_s : unsigned(9 downto 0) := (others => '0');
    signal w528 : unsigned(8 downto 0);
    signal w529 : unsigned(9 downto 0);
    signal n_z_3 : unsigned(11 downto 0) := (others => '0');
    signal w530 : unsigned(10 downto 0);
    signal w531 : unsigned(11 downto 0);
    signal n_z_0 : unsigned(8 downto 0) := (others => '0');
    signal w532 : unsigned(8 downto 0);
    signal n_xoxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_oy : unsigned(9 downto 0) := (others => '0');
    signal w533 : unsigned(12 downto 0);
    signal w534 : unsigned(12 downto 0);
    signal w535 : unsigned(9 downto 0);
    signal w536 : unsigned(12 downto 0);
    signal w537 : unsigned(9 downto 0);
    signal w538 : unsigned(0 downto 0);
    signal w539 : unsigned(6 downto 0);
    signal w540 : unsigned(9 downto 0);
    signal n_ou : unsigned(9 downto 0) := (others => '0');
    signal w541 : unsigned(0 downto 0);
    signal w542 : unsigned(7 downto 0);
    signal w543 : unsigned(0 downto 0);
    signal w544 : unsigned(0 downto 0);
    signal w545 : unsigned(6 downto 0);
    signal w546 : unsigned(0 downto 0);
    signal w547 : unsigned(0 downto 0);
    signal w548 : unsigned(9 downto 0);
    signal w549 : unsigned(9 downto 0);
    signal w550 : unsigned(9 downto 0);
    signal n_ov : unsigned(9 downto 0) := (others => '0');
    signal w551 : unsigned(7 downto 0);
    signal w552 : unsigned(0 downto 0);
    signal w553 : unsigned(0 downto 0);
    signal w554 : unsigned(6 downto 0);
    signal w555 : unsigned(0 downto 0);
    signal w556 : unsigned(0 downto 0);
    signal w557 : unsigned(9 downto 0);
    signal w558 : unsigned(9 downto 0);
    signal w559 : unsigned(9 downto 0);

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
    c_pcs  <= c_ir(8 downto 0) when c_take = '1' else c_pc;
    c_ng   <= c_a(15) when c_ir(14) = '1' else c_ir(13);

    p_cra : process(c_ph, c_pcs, c_q, c_x)
    begin
        if c_ph = '0' then
            c_ra <= c_pcs;
        else
            c_ra <= c_q(8 downto 0);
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
    o_mw <= c_ow and c_ir(4) and c_ir(0);
    o_mr <= c_ow and c_ir(3) and c_ir(2);
    o_nw <= c_ow and c_ir(4) and c_ir(1);
    o_ta <= c_ow and c_ir(5) and c_ir(0);
    o_am <= c_ow and c_ir(4) and c_ir(2);
    o_lm <= c_ow and c_ir(5) and c_ir(1);
    o_vb <= c_ow and c_ir(6) and c_ir(0);
    o_bl <= c_ow and c_ir(4) and c_ir(3);
    o_vc <= c_ow and c_ir(5) and c_ir(2);
    o_kd <= c_ow and c_ir(6) and c_ir(1);
    o_hb <= c_ow and c_ir(7) and c_ir(0);
    o_kl <= c_ow and c_ir(5) and c_ir(3);
    o_co <= c_ow and c_ir(6) and c_ir(2);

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
            if (mp_e(2) = '1' and mp_l0 = '1') or (mp_e(2) = '0' and w_cn = 0) then w_rq <= (others => '0'); else w_rq <= signed(w_q); end if;
            w_wd <= w_rq + mp_op;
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
            if w_wwe = '1' or mp_e(4) = '1' then r_wc(to_integer(mp_xw)) <= std_logic_vector(w_wd); end if;
            w_q <= r_wc(to_integer(mp_xr));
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
    -- The map's writer
    ---------------------------------------------------------------------------
    with s_cls select mp_lh <= "101100" when "000", "010101" when "001", "011101" when "010", "010011" when "011", "001001" when "100", "010111" when "101", "001011" when others;
    mp_l0 <= '1' when mp_ln = 0 else '0';
    mp_sv <= mp_sm + k_y;
    mp_sa <= mp_sl & mp_cw(4 downto 0) when mp_cw(5) = '0' else "11" & mp_sl & mp_cw(2 downto 0);
    mp_xr <= '1' & mp_sa when mp_e(1) = '1' else '0' & w_ra;
    mp_xw <= '1' & mp_sa when mp_e(4) = '1' else '0' & w_wa;
    mp_op <= signed(f_zx(mp_tot, 16)) when mp_e(3) = '1' else resize(w_sb, 16);

    p_mw : process(clk)
    begin
        if rising_edge(clk) then
            mp_e <= '0' & mp_e(1 to 3);
            if w_e(0) = '1' then
                if mp_pc = 11 then
                    mp_tot  <= mp_sv(11 downto 2);                           -- (stands until it is added two clocks on; SD's next point is there by then)
                    mp_pc   <= (others => '0');
                    mp_sm   <= (others => '0');
                    mp_e(1) <= mp_on;
                else
                    mp_pc <= mp_pc + 1;
                    mp_sm <= mp_sv;
                end if;
            end if;
            if mp_e(4) = '1' then mp_cw <= mp_cw + 1; end if;
            if mp_e(2) = '1' and mp_l0 = '1' then
                mp_js <= unsigned(w_q(15 downto 4));
                mp_jc <= mp_cw;
                mp_jv <= '1';
            elsif mp_j = 22 then
                mp_jv <= '0';
            end if;
            if w_av = '1' and w_avq = '0' then
                mp_pc <= (others => '0');
                mp_sm <= (others => '0');
                mp_cw <= (others => '0');
                if w_f = '1' then
                    mp_ln <= (others => '0');
                    mp_sl <= (others => '0');
                    mp_jr <= to_unsigned(21, 5);
                    mp_on <= '1';
                elsif mp_ln /= mp_lh then
                    mp_ln <= mp_ln + 1;
                else
                    mp_ln <= (others => '0');
                    if mp_sl = 2 then mp_sl <= "00"; else mp_sl <= mp_sl + 1; end if;
                    if mp_jr = 23 then mp_jr <= (others => '0'); else mp_jr <= mp_jr + 1; end if;
                    if mp_jr = 20 then mp_on <= '0'; end if;                 -- (24 rows; 1080i has a few lines more)
                end if;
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
    mp_st <= mp_run or p_av(3);
    mp_n1 <= "010111" when s_sd = '1' else "011111" when s_md = '1' else "101111";
    mp_cl <= "011101" when s_sd = '1' else "100111";
    mp_bd <= mp_st when mp_k = mp_n1 else '0';
    mp_up <= '1' when mp_j(2 downto 1) = 0 and mp_r /= 0 else '0';
    mp_dw <= '1' when mp_j(2) = '1' and mp_r /= 23 else '0';
    mp_ro <= mp_r + (mp_up & mp_up & mp_up & mp_up & (mp_up or mp_dw));
    mp_pa <= f_sx(mp_p(18 downto 6), 18) when mp_j(0) = '1' else mp_p(17 downto 0);
    mp_we <= mp_z(5) or o_mw;
    mp_wa <= mp_ja when mp_z(5) = '1' else "111100" & (not mp_set) & mp_wc;
    mp_wd <= mp_a(16 downto 5) when mp_z(5) = '1' else c_a(11 downto 0);
    n_map <= mp_v(24 downto 13) & mp_s(21 downto 8) & mp_y(17 downto 7);
    w54 <= p_cam(3 downto 0);
    w55 <= f_row(n_x_dy, '1', w54, '0', 13);
    w56 <= p_cam(3 downto 0);
    w57 <= f_row(n_x_dc, '1', w56, '0', 13);
    w58 <= n_map(24 downto 11);
    w59 <= s_sdv or s_mdv;
    w60 <= w58 & "0";
    w61 <= f_sx(w58, 15) when w59(0) = '1' else w60;
    w62 <= w61(14 downto 3);
    w63 <= "0";
    w64 <= w58 when s_mdv(0) = '1' else f_zx(w63, 14);
    w65 <= w64(13 downto 5);
    w66 <= f_sx(w62, 13) + f_sx(w65, 13);
    w67 <= w66(10 downto 0);
    w68 <= n_map(36 downto 25);
    w69 <= p_nw(3 downto 0);
    w70 <= f_row(w68, '0', w69, '0', 16);
    w71 <= p_nw(7 downto 4);
    w72 <= f_row(w68, '0', w71, '0', 16);
    w73 <= n_x_dy_d1 & "0000";
    w74 <= p_cam(4 downto 4);
    w75 <= w73 when w74(0) = '1' else n_x_my;
    w76 <= w75(12 downto 4);
    w77 <= n_x_dc_d1 & "0000";
    w78 <= p_cam(4 downto 4);
    w79 <= w77 when w78(0) = '1' else n_x_mc;
    w80 <= w79(12 downto 4);
    w81 <= n_map_d1(36 downto 25);
    w82 <= p_nw(8 downto 8);
    w83 <= f_row(w81, '0', w82, '0', 12);
    w84 <= n_pw_1 & "0000";
    w85 <= f_zx(n_pw_0, 20) + w84;
    w86 <= n_ux(10 downto 10);
    w87 <= n_ux xor (10 downto 0 => w86(0));
    w88 <= w87(9 downto 0);
    w89 <= n_map_d1(10 downto 0);
    w90 <= w89(10 downto 10);
    w91 <= w89 xor (10 downto 0 => w90(0));
    w92 <= w91(9 downto 0);
    w93 <= f_zx(n_s_y_d3, 10) + f_sx(n_x_ty, 10);
    w94 <= w93(7 downto 0);
    w95 <= f_sx(n_s_c_d3, 9) + n_x_tc;
    w96 <= w95(7 downto 0);
    w97 <= n_pw_2 & "00000000";
    w98 <= f_zx(n_pw_s25, 21) + f_zx(w97, 21);
    w99 <= w98(20 downto 7);
    w100 <= "1" when n_ax < n_ay else "0";
    w101 <= n_ay when w100(0) = '1' else n_ax;
    w102 <= n_ax when w100(0) = '1' else n_ay;
    w103 <= n_pw(8 downto 0);
    w104 <= f_zx(w103, 10) + f_zx(p_ta, 10);
    w105 <= w104(8 downto 0);
    w106 <= n_sml(9 downto 1);
    w107 <= f_zx(n_big, 11) + f_zx(w106, 11);
    w108 <= n_pa(6 downto 0);
    w109 <= n_pa(7 downto 7);
    w110 <= not w109;
    w111 <= w108 xor (6 downto 0 => w110(0));
    w112 <= n_pa(6 downto 0);
    w113 <= n_pa(7 downto 7);
    w114 <= w112 xor (6 downto 0 => w113(0));
    w115 <= n_len(10 downto 10);
    w116 <= n_len(9 downto 9);
    w117 <= w115 or w116;
    w118 <= n_len(8 downto 8);
    w119 <= w117 or w118;
    w120 <= n_len(8 downto 8);
    w121 <= not w120;
    w122 <= n_len(7 downto 7);
    w123 <= w121 and w122;
    w124 <= w117 or w123;
    w125 <= n_len(6 downto 5);
    w126 <= n_len(8 downto 8);
    w127 <= w117 or w126;
    w128 <= n_len(7 downto 7);
    w129 <= w127 or w128;
    w130 <= n_len(6 downto 6);
    w131 <= w129 or w130;
    w132 <= w131 & w131;
    w133 <= w125 or w132;
    w134 <= f_sqr(n_sd, 0, 3, 12);
    w135 <= f_sqr(n_sd, 4, 6, 6);
    w136 <= f_sqr(n_cd, 0, 3, 12);
    w137 <= f_sqr(n_cd, 4, 6, 6);
    w138 <= n_len2(9 downto 5);
    w139 <= n_len2(8 downto 4);
    w140 <= w138 when n_k0(0) = '1' else w139;
    w141 <= n_len2(7 downto 3);
    w142 <= n_len2(6 downto 2);
    w143 <= w141 when n_k0(0) = '1' else w142;
    w144 <= w140 when n_k1(0) = '1' else w143;
    w145 <= n_len2(10 downto 10);
    w146 <= w145 & w145 & w145 & w145 & w145;
    w147 <= w144 or w146;
    w148 <= n_ux_d4 & "0";
    w149 <= f_sx(n_ux_d4, 12) when n_k0(0) = '1' else w148;
    w150 <= n_ux_d4 & "0";
    w151 <= f_sx(n_ux_d4, 12) when n_k0(0) = '1' else w150;
    w152 <= w151 & "00";
    w153 <= f_sx(w149, 14) when n_k1(0) = '1' else w152;
    w154 <= w153(13 downto 3);
    w155 <= w154(7 downto 0);
    w156 <= n_map_d5(10 downto 0);
    w157 <= w156 & "0";
    w158 <= f_sx(w156, 12) when n_k0(0) = '1' else w157;
    w159 <= w156 & "0";
    w160 <= f_sx(w156, 12) when n_k0(0) = '1' else w159;
    w161 <= w160 & "00";
    w162 <= f_sx(w158, 14) when n_k1(0) = '1' else w161;
    w163 <= w162(13 downto 3);
    w164 <= w163(7 downto 0);
    w165 <= n_map_d5(36 downto 25);
    w166 <= w165(11 downto 6);
    w167 <= w165(9 downto 7);
    w168 <= w165(10 downto 10);
    w169 <= w167 xor (2 downto 0 => w168(0));
    w170 <= w166 when s_s9(0) = '1' else f_zx(w169, 6);
    w171 <= "0";
    w172 <= n_pa_d1(8 downto 8);
    w173 <= n_pa_d1(8 downto 8);
    w174 <= n_sd xor (6 downto 0 => w173(0));
    w175 <= w172 & w174;
    w176 <= n_xoxxx(0 downto 0);
    w177 <= w176 xor s_lp;
    w178 <= w177 & s_lp;
    w179 <= f_zx(w175, 9) + f_zx(w178, 9);
    w180 <= w179(8 downto 8);
    w181 <= "0" when w180 = 0 else "1";
    w182 <= (others => '0') when w171(0) = '1' else (others => '1') when w181(0) = '1' else f_zx(w179, 8);
    w183 <= w182(7 downto 2);
    w184 <= n_sq1_1 & "00000000";
    w185 <= f_zx(n_sq1_0, 14) + w184;
    w186 <= n_sq2_1 & "00000000";
    w187 <= f_zx(n_sq2_0, 14) + w186;
    with n_ms select w188 <= "11111111" when "00000", "11111111" when "00001", "10111001" when "00010", "10010000" when "00011", "01111001" when "00100", "01101011" when "00101", "01100001" when "00110", "01011001" when "00111", "01010100" when "01000", "01001111" when "01001", "01001100" when "01010", "01001001" when "01011", "01000110" when "01100", "01000100" when "01101", "01000010" when "01110", "01000001" when "01111", "00111110" when "10000", "00111011" when "10001", "00110111" when "10010", "00110101" when "10011", "00110010" when "10100", "00110000" when "10101", "00101110" when "10110", "00101100" when "10111", "00101010" when "11000", "00101000" when "11001", "00100111" when "11010", "00100101" when "11011", "00100100" when "11100", "00100011" when "11101", "00100010" when "11110", "00100001" when "11111", (others => '0') when others;
    w189 <= f_zx(n_hv, 7) + f_zx(p_hb, 7);
    w190 <= w189(5 downto 0);
    w191 <= "0";
    w192 <= n_sq1(13 downto 7);
    w193 <= not w192;
    w194 <= w191 & w193;
    w195 <= n_pa_d3(8 downto 8);
    w196 <= w194 xor (7 downto 0 => w195(0));
    w197 <= "0";
    w198 <= n_sq2(13 downto 9);
    w199 <= not w198;
    w200 <= w197 & w199;
    w201 <= n_pa_d3(8 downto 8);
    w202 <= n_pa_d3(7 downto 7);
    w203 <= w201 xor w202;
    w204 <= w200 xor (5 downto 0 => w203(0));
    w205 <= n_un(3 downto 0);
    w206 <= f_row(n_vx_d1, '1', w205, '0', 12);
    w207 <= n_un(7 downto 4);
    w208 <= f_row(n_vx_d1, '1', w207, '0', 12);
    w209 <= n_un(3 downto 0);
    w210 <= f_row(n_vy_d1, '1', w209, '0', 12);
    w211 <= n_un(7 downto 4);
    w212 <= f_row(n_vy_d1, '1', w211, '0', 12);
    w213 <= n_nx_1 & "0000";
    w214 <= f_sx(n_nx_0, 16) + w213;
    w215 <= w214(15 downto 6);
    w216 <= n_ny_1 & "0000";
    w217 <= f_sx(n_ny_0, 16) + w216;
    w218 <= w217(15 downto 6);
    w219 <= p_am(3 downto 0);
    w220 <= f_row(n_sn, '1', w219, '0', 12);
    w221 <= p_am(7 downto 4);
    w222 <= f_row(n_sn, '1', w221, '0', 12);
    w223 <= n_qa_1 & "0000";
    w224 <= f_sx(n_qa_0, 16) + w223;
    w225 <= w224(15 downto 6);
    w226 <= n_nx(7 downto 0);
    w227 <= n_ny(7 downto 0);
    w228 <= f_sx(w226, 9) + f_sx(w227, 9);
    w229 <= w228(8 downto 1);
    w230 <= n_nx_d1(7 downto 0);
    w231 <= w230(3 downto 0);
    w232 <= f_row(n_qa, '1', w231, '0', 14);
    w233 <= w230(7 downto 4);
    w234 <= f_row(n_qa, '1', w233, '1', 13);
    w235 <= n_ny_d1(7 downto 0);
    w236 <= w235(3 downto 0);
    w237 <= f_row(n_qa, '1', w236, '0', 14);
    w238 <= w235(7 downto 4);
    w239 <= f_row(n_qa, '1', w238, '1', 13);
    w240 <= n_cs_d2(3 downto 0);
    w241 <= f_row(n_nl, '1', w240, '0', 12);
    w242 <= n_cs_d2(5 downto 4);
    w243 <= f_row(n_nl, '1', w242, '1', 9);
    w244 <= n_dx_1 & "0000";
    w245 <= f_sx(n_dx_0, 18) + f_sx(w244, 18);
    w246 <= f_sx(w245(17 downto 5), 12);
    w247 <= n_dyu_1 & "0000";
    w248 <= f_sx(n_dyu_0, 18) + f_sx(w247, 18);
    w249 <= f_sx(w248(17 downto 5), 12);
    w250 <= n_l1_1 & "0000";
    w251 <= f_sx(n_l1_0, 13) + w250;
    w252 <= w251(12 downto 5);
    w253 <= n_dyu(11 downto 11);
    w254 <= n_dyu xor (11 downto 0 => w253(0));
    w255 <= w254(10 downto 0);
    w256 <= f_row(n_l1, '1', p_kd, '0', 12);
    w257 <= "0";
    w258 <= n_em(10 downto 2);
    w259 <= "0";
    w260 <= w258 when s_k12(0) = '1' else f_zx(w259, 9);
    w261 <= f_zx(n_em, 12) + f_zx(w260, 12);
    w262 <= w261(11 downto 8);
    w263 <= "0" when w262 = 0 else "1";
    w264 <= (others => '0') when w257(0) = '1' else (others => '1') when w263(0) = '1' else f_zx(w261, 8);
    w265 <= "10000000";
    w266 <= n_l2_0(11 downto 3);
    w267 <= f_zx(w265, 10) - f_sx(w266, 10);
    w268 <= w267(7 downto 0);
    w269 <= "1" when n_ey < p_lm else "0";
    w270 <= n_ey when w269(0) = '1' else p_lm;
    w271 <= f_zx(w270, 9);
    w272 <= n_dyu_d2(11 downto 11);
    w273 <= w271 xor (8 downto 0 => w272(0));
    w274 <= n_al & "0";
    w275 <= w274 + f_sx(n_dx_d2, 14);
    w276 <= n_hh_d7 & n_st_d9;
    w277 <= n_xoxx(0 downto 0);
    w278 <= w276 when w277(0) = '1' else n_fl;
    w279 <= s_rw & "00";
    w280 <= n_c_u(13 downto 13);
    w281 <= not w280;
    w282 <= n_c_u xor (13 downto 0 => w281(0));
    w283 <= n_c_u(13 downto 13);
    w284 <= not w283;
    w285 <= (f_zx(w279, 15) & "1") + (f_sx(w282, 15) & w284);
    w286 <= w285(15 downto 1);
    w287 <= f_zx(p_vb, 11) + f_sx(n_dy, 11);
    w288 <= n_dy(8 downto 3);
    w289 <= n_dy(8 downto 5);
    w290 <= n_dy(8 downto 3);
    w291 <= f_sx(w289, 6) when s_k12(0) = '1' else w290;
    w292 <= ("0" & w288(4 downto 0)) + ("0" & w291(4 downto 0));
    w293 <= (0 downto 0 => w288(5)) & w292;
    w294 <= w293(6 downto 1);
    w295 <= s_rw4 & "00";
    w296 <= n_c_d(13 downto 0);
    w297 <= w296(13 downto 13);
    w298 <= not w297;
    w299 <= w296 xor (13 downto 0 => w298(0));
    w300 <= w296(13 downto 13);
    w301 <= not w300;
    w302 <= (f_zx(w295, 15) & "1") + (f_sx(w299, 15) & w301);
    w303 <= w302(15 downto 1);
    w304 <= w303(12 downto 0);
    w305 <= n_c_v(9 downto 0);
    w306 <= "11";
    w307 <= n_xo(0 downto 0);
    w308 <= w307 xor s_lp;
    w309 <= "1100";
    w310 <= f_zx(w306, 3) when w308(0) = '1' else f_sx(w309, 3);
    w311 <= "0";
    w312 <= w310 when p_bl(0) = '1' else f_zx(w311, 3);
    w313 <= w308 and p_bl;
    w314 <= (f_zx(w305, 11) & "1") + (f_sx(w312, 11) & w313);
    w315 <= w314(11 downto 1);
    w316 <= f_zx(p_vc, 11) + f_sx(n_c_dc, 11);
    w317 <= n_c_r(12 downto 3);
    w318 <= n_xox(1 downto 1);
    w319 <= not s_sdv;
    w320 <= not s_mdv;
    w321 <= "1";
    w322 <= w318 & w319 & w320 & w321;
    w323 <= f_zx(w317, 11) + f_zx(w322, 11);
    w324 <= n_c_vv(9 downto 0);
    w325 <= w324(9 downto 4);
    w326 <= w325(5 downto 1);
    w327 <= w325(0 downto 0);
    w328 <= f_zx(w326, 6) + f_zx(w327, 6);
    w329 <= w328(4 downto 0);
    w330 <= w325(5 downto 1);
    w331 <= w324(3 downto 0);
    w332 <= w325(0 downto 0);
    w333 <= w331 xor (3 downto 0 => w332(0));
    w334 <= "1";
    w335 <= w333 & w334;
    w336 <= n_c_cv(9 downto 0);
    w337 <= "11";
    w338 <= w318 xor s_lp;
    w339 <= "1100";
    w340 <= f_zx(w337, 3) when w338(0) = '1' else f_sx(w339, 3);
    w341 <= (f_zx(w336, 11) & "1") + (f_sx(w340, 11) & w338);
    w342 <= w341(11 downto 1);
    w343 <= n_c_r_d1(12 downto 4);
    w344 <= w343(8 downto 1);
    w345 <= w343(0 downto 0);
    w346 <= f_zx(w344, 9) + f_zx(w345, 9);
    w347 <= w346(7 downto 0);
    w348 <= w343(8 downto 1);
    w349 <= n_c_r_d1(3 downto 0);
    w350 <= w343(0 downto 0);
    w351 <= w349 xor (3 downto 0 => w350(0));
    w352 <= "1";
    w353 <= w351 & w352;
    w354 <= n_c_cu(9 downto 4);
    w355 <= w354(5 downto 1);
    w356 <= w354(0 downto 0);
    w357 <= f_zx(w355, 6) + f_zx(w356, 6);
    w358 <= w357(4 downto 0);
    w359 <= w354(5 downto 1);
    w360 <= n_c_cu(3 downto 0);
    w361 <= w354(0 downto 0);
    w362 <= w360 xor (3 downto 0 => w361(0));
    w363 <= "1";
    w364 <= w362 & w363;
    w365 <= n_c_ye(3 downto 0);
    w366 <= n_c_ye(4 downto 4);
    w367 <= f_zx(w365, 5) + f_zx(w366, 5);
    w368 <= w367(3 downto 0);
    w369 <= n_c_yo(3 downto 0);
    w370 <= n_c_yo(4 downto 4);
    w371 <= f_zx(w369, 5) + f_zx(w370, 5);
    w372 <= w371(3 downto 0);
    w373 <= n_c_cw(8 downto 0);
    w374 <= w373(8 downto 4);
    w375 <= w374(4 downto 1);
    w376 <= w374(0 downto 0);
    w377 <= f_zx(w375, 5) + f_zx(w376, 5);
    w378 <= w377(3 downto 0);
    w379 <= w374(4 downto 1);
    w380 <= w373(3 downto 0);
    w381 <= w374(0 downto 0);
    w382 <= w380 xor (3 downto 0 => w381(0));
    w383 <= "1";
    w384 <= w382 & w383;
    a_sr0 <= n_c_ze;
    a_sc0 <= n_c_xe;
    a_sc1 <= n_c_xo;
    a_sr1 <= n_c_zo;
    a_cr0 <= n_c_qe;
    a_cc0 <= n_c_pe;
    w385 <= n_xo_d4(0 downto 0);
    a_cc1 <= n_c_po;
    a_cr1 <= n_c_qo;
    w386 <= f_zx(n_st01, 5) - f_zx(n_st00, 5);
    w387 <= f_zx(n_st11, 5) - f_zx(n_st10, 5);
    w388 <= f_sx(n_sc01, 5) - f_sx(n_sc00, 5);
    w389 <= f_sx(n_sc11, 5) - f_sx(n_sc10, 5);
    w390 <= f_row(n_l_yd0, '1', n_c_xf_d3, '0', 10);
    w391 <= w390(9 downto 1);
    w392 <= f_row(n_l_yd1, '1', n_c_xf_d3, '0', 10);
    w393 <= w392(9 downto 1);
    w394 <= f_row(n_l_cd0, '1', n_c_pf_d3, '0', 10);
    w395 <= w394(9 downto 1);
    w396 <= f_row(n_l_cd1, '1', n_c_pf_d3, '0', 10);
    w397 <= w396(9 downto 1);
    w398 <= n_st00_d2 & "0000";
    w399 <= f_zx(w398, 10) + f_sx(n_l_ym0, 10);
    w400 <= w399(7 downto 0);
    w401 <= n_st10_d2 & "0000";
    w402 <= f_zx(w401, 10) + f_sx(n_l_ym1, 10);
    w403 <= w402(7 downto 0);
    w404 <= n_sc00_d2 & "0000";
    w405 <= f_sx(w404, 10) + f_sx(n_l_cm0, 10);
    w406 <= w405(7 downto 0);
    w407 <= n_sc10_d2 & "0000";
    w408 <= f_sx(w407, 10) + f_sx(n_l_cm1, 10);
    w409 <= w408(7 downto 0);
    w410 <= f_zx(n_l_yh1, 9) - f_zx(n_l_yh0, 9);
    w411 <= f_sx(n_l_ch1, 9) - f_sx(n_l_ch0, 9);
    w412 <= n_xoxxxx(0 downto 0);
    w413 <= not w412;
    w414 <= n_ln_d9 when w413(0) = '1' else n_fe;
    w415 <= n_xoxxxxx(0 downto 0);
    w416 <= n_ln_d9 when w415(0) = '1' else n_he;
    w417 <= n_c_yf_d7(2 downto 0);
    w418 <= f_row(n_l_ye, '1', w417, '0', 12);
    w419 <= n_c_yf_d7(4 downto 3);
    w420 <= f_row(n_l_ye, '1', w419, '0', 11);
    w421 <= n_c_qf_d6(2 downto 0);
    w422 <= f_row(n_l_ce, '1', w421, '0', 12);
    w423 <= n_c_qf_d6(4 downto 3);
    w424 <= f_row(n_l_ce, '1', w423, '0', 11);
    w425 <= n_he(1 downto 0);
    with w425 select w426 <= "01001" when "00", "01011" when "01", "01110" when "10", "10000" when "11", (others => '0') when others;
    w427 <= p_kl(3 downto 0);
    w428 <= f_row(w426, '0', w427, '0', 8);
    w429 <= p_kl(4 downto 4);
    w430 <= f_row(w426, '0', w429, '0', 5);
    with n_fa_d19 select w431 <= "1000111" when "000000", "1000110" when "000001", "1000110" when "000010", "1000110" when "000011", "1000101" when "000100", "1000100" when "000101", "1000011" when "000110", "1000010" when "000111", "1000001" when "001000", "1000000" when "001001", "0111110" when "001010", "0111101" when "001011", "0111011" when "001100", "0111001" when "001101", "0111000" when "001110", "0110110" when "001111", "0110100" when "010000", "0110010" when "010001", "0110000" when "010010", "0101111" when "010011", "0101101" when "010100", "0101011" when "010101", "0101001" when "010110", "0101000" when "010111", "0100110" when "011000", "0100100" when "011001", "0100011" when "011010", "0100001" when "011011", "0100000" when "011100", "0011111" when "011101", "0011101" when "011110", "0011100" when "011111", "0011011" when "100000", "0011010" when "100001", "0011001" when "100010", "0011000" when "100011", "0010111" when "100100", "0010110" when "100101", "0010110" when "100110", "0010101" when "100111", "0010101" when "101000", "0010100" when "101001", "0010100" when "101010", "0010011" when "101011", "0010011" when "101100", "0010010" when "101101", "0010010" when "101110", "0010010" when "101111", "0010010" when "110000", "0010001" when "110001", "0010001" when "110010", "0010001" when "110011", "0010001" when "110100", "0010001" when "110101", "0010001" when "110110", "0010001" when "110111", "0010001" when "111000", "0010000" when "111001", "0010000" when "111010", "0010000" when "111011", "0010000" when "111100", "0010000" when "111101", "0010000" when "111110", "0010000" when "111111", (others => '0') when others;
    w432 <= n_fe(7 downto 1);
    w433 <= w431 when s_s10(0) = '1' else w432;
    w434 <= n_l_yg_1 & "000";
    w435 <= f_sx(n_l_yg_0, 14) + w434;
    w436 <= w435(13 downto 5);
    w437 <= n_l_cg_1 & "000";
    w438 <= f_sx(n_l_cg_0, 14) + w437;
    w439 <= w438(13 downto 5);
    w440 <= n_kq_1 & "0000";
    w441 <= f_zx(n_kq_0, 9) + w440;
    with n_fa_d20 select w442 <= "111111" when "000000", "111111" when "000001", "111111" when "000010", "111100" when "000011", "110101" when "000100", "101101" when "000101", "100101" when "000110", "011111" when "000111", "011001" when "001000", "010100" when "001001", "010000" when "001010", "001101" when "001011", "001011" when "001100", "001010" when "001101", "001001" when "001110", "001000" when "001111", "000111" when "010000", "000110" when "010001", "000110" when "010010", "000101" when "010011", "000101" when "010100", "000100" when "010101", "000100" when "010110", "000100" when "010111", "000011" when "011000", "000011" when "011001", "000011" when "011010", "000010" when "011011", "000010" when "011100", "000010" when "011101", "000010" when "011110", "000001" when "011111", "000001" when "100000", "000001" when "100001", "000001" when "100010", "000001" when "100011", "000001" when "100100", "000001" when "100101", "000001" when "100110", "000000" when "100111", "000000" when "101000", "000000" when "101001", "000000" when "101010", "000000" when "101011", "000000" when "101100", "000000" when "101101", "000000" when "101110", "000000" when "101111", "000000" when "110000", "000000" when "110001", "000000" when "110010", "000000" when "110011", "000000" when "110100", "000000" when "110101", "000000" when "110110", "000000" when "110111", "000000" when "111000", "000000" when "111001", "000000" when "111010", "000000" when "111011", "000000" when "111100", "000000" when "111101", "000000" when "111110", "000000" when "111111", (others => '0') when others;
    w443 <= f_zx(n_l_yh0_d3, 10) + f_sx(n_l_yg, 10);
    w444 <= w443(7 downto 0);
    w445 <= f_sx(n_l_ch0_d3, 10) + f_sx(n_l_cg, 10);
    w446 <= w445(7 downto 0);
    w447 <= n_kq(8 downto 3);
    w448 <= w447(3 downto 0);
    w449 <= f_row(n_gt, '0', w448, '0', 10);
    w450 <= w447(5 downto 4);
    w451 <= f_row(n_gt, '0', w450, '0', 8);
    w452 <= n_lq_1 & "0000";
    w453 <= f_zx(n_lq_0, 12) + w452;
    w454 <= n_he_d3(7 downto 3);
    with w454 select w455 <= "01010" when "00000", "01101" when "00001", "10001" when "00010", "10100" when "00011", "11000" when "00100", "11011" when "00101", "11011" when "00110", "11001" when "00111", "11000" when "01000", "10110" when "01001", "10100" when "01010", "10011" when "01011", "10100" when "01100", "10100" when "01101", "10101" when "01110", "10110" when "01111", "10110" when "10000", "10011" when "10001", "01111" when "10010", "01100" when "10011", "01000" when "10100", "00101" when "10101", "00101" when "10110", "00111" when "10111", "01000" when "11000", "01010" when "11001", "01100" when "11010", "01101" when "11011", "01100" when "11100", "01100" when "11101", "01011" when "11110", "01010" when "11111", (others => '0') when others;
    w456 <= "11111";
    w457 <= w455 when p_co(0) = '1' else w456;
    w458 <= n_xoxxxxxx(0 downto 0);
    w459 <= n_he_d3(7 downto 3);
    w460 <= w458 & w459;
    with w460 select w461 <= "011111" when "000000", "011100" when "000001", "010110" when "000010", "010001" when "000011", "001100" when "000100", "000111" when "000101", "000001" when "000110", "111011" when "000111", "110101" when "001000", "101111" when "001001", "101001" when "001010", "100100" when "001011", "100011" when "001100", "100010" when "001101", "100001" when "001110", "100000" when "001111", "100000" when "010000", "100100" when "010001", "101010" when "010010", "101111" when "010011", "110100" when "010100", "111001" when "010101", "111111" when "010110", "000101" when "010111", "001011" when "011000", "010001" when "011001", "010111" when "011010", "011100" when "011011", "011101" when "011100", "011110" when "011101", "011111" when "011110", "011111" when "011111", "110101" when "100000", "110001" when "100001", "101101" when "100010", "101001" when "100011", "100101" when "100100", "100001" when "100101", "100001" when "100110", "100011" when "100111", "100101" when "101000", "100111" when "101001", "101001" when "101010", "101100" when "101011", "110011" when "101100", "111001" when "101101", "111111" when "101110", "000101" when "101111", "001011" when "110000", "001111" when "110001", "010011" when "110010", "010111" when "110011", "011011" when "110100", "011111" when "110101", "011111" when "110110", "011101" when "110111", "011011" when "111000", "011001" when "111001", "010111" when "111010", "010100" when "111011", "001101" when "111100", "000111" when "111101", "000001" when "111110", "111011" when "111111", (others => '0') when others;
    w462 <= "0";
    w463 <= w461 when p_co(0) = '1' else f_zx(w462, 6);
    w464 <= n_gm_d2(3 downto 0);
    w465 <= f_row(n_l_y, '0', w464, '0', 12);
    w466 <= n_gm_d2(6 downto 4);
    w467 <= f_row(n_l_y, '0', w466, '0', 11);
    w468 <= n_l_c(7 downto 1);
    w469 <= n_gm_d2(6 downto 2);
    w470 <= w469(3 downto 0);
    w471 <= f_row(w468, '1', w470, '0', 11);
    w472 <= w469(4 downto 4);
    w473 <= f_row(w468, '1', w472, '0', 7);
    w474 <= n_sh_y_1 & "0000";
    w475 <= f_zx(n_sh_y_0, 15) + w474;
    w476 <= w475(14 downto 6);
    w477 <= n_sh_c_1 & "0000";
    w478 <= f_sx(n_sh_c_0, 12) + f_sx(w477, 12);
    w479 <= w478(11 downto 4);
    w480 <= n_lq(11 downto 4);
    w481 <= n_wyy(3 downto 0);
    w482 <= f_row(w480, '0', w481, '0', 12);
    w483 <= n_wyy(4 downto 4);
    w484 <= f_row(w480, '0', w483, '0', 8);
    w485 <= w480(7 downto 7);
    w486 <= w480(6 downto 5);
    w487 <= n_fa_d23(5 downto 5);
    w488 <= not w487;
    w489 <= s_s8 and w488;
    w490 <= w489 & w489;
    w491 <= w486 or w490;
    w492 <= w480(4 downto 0);
    w493 <= w485 & w491 & w492;
    w494 <= n_wcc(3 downto 0);
    w495 <= f_row(w493, '0', w494, '0', 12);
    w496 <= n_wcc(5 downto 4);
    w497 <= f_row(w493, '0', w496, '1', 10);
    w498 <= "11011011";
    w499 <= f_zx(w498, 10) - f_zx(n_sh_y, 10);
    w500 <= w499(9 downto 9);
    w501 <= w499(8 downto 8);
    w502 <= "0" when w501 = 0 else "1";
    w503 <= (others => '0') when w500(0) = '1' else (others => '1') when w502(0) = '1' else f_sx(w499, 8);
    w504 <= n_fa_d24(5 downto 5);
    w505 <= not w504;
    w506 <= s_s8 and w505;
    w507 <= f_zx(w503, 9) when w506(0) = '1' else n_sh_y;
    w508 <= n_sh_c xor (7 downto 0 => w506(0));
    w509 <= n_yg_1 & "0000";
    w510 <= f_zx(n_yg_0, 13) + f_zx(w509, 13);
    w511 <= w510(12 downto 5);
    w512 <= n_kg_1 & "0000";
    w513 <= f_zx(n_kg_0, 14) + w512;
    w514 <= w513(13 downto 6);
    w515 <= "0";
    w516 <= f_zx(n_y2, 10) + f_zx(n_yg, 10);
    w517 <= w516(9 downto 8);
    w518 <= "0" when w517 = 0 else "1";
    w519 <= (others => '0') when w515(0) = '1' else (others => '1') when w518(0) = '1' else f_zx(w516, 8);
    w520 <= f_sx(n_k2, 9) + f_sx(n_kg, 9);
    w521 <= "0" when w520(8 downto 7) = 0 or w520(8 downto 7) = 3 else "1";
    w522 <= f_sx(w520, 8) when w521 = "0" else w520(8) & (6 downto 0 => not w520(8));
    w523 <= f_sx(n_ks, 9) + f_sx(n_ks_d4, 9);
    w524 <= n_ks_d3 & "0";
    w525 <= f_sx(n_z_ca, 10) + f_sx(w524, 10);
    w526 <= w525(9 downto 2);
    w527 <= f_zx(n_ys_d4, 9) + f_zx(n_ys_d6, 9);
    w528 <= n_ys_d6 & "0";
    w529 <= f_zx(n_z_a, 10) + f_zx(w528, 10);
    w530 <= n_z_s & "0";
    w531 <= f_zx(w530, 12) + f_zx(n_z_s, 12);
    w532 <= n_z_s(9 downto 1);
    w533 <= n_z_3 & "0";
    w534 <= w533 + f_zx(n_z_0, 13);
    w535 <= "1000000000";
    w536 <= w534 + f_zx(w535, 13);
    w537 <= w536(12 downto 3);
    w538 <= (0 => p_av(43));
    w539 <= "1000000";
    w540 <= w537 when w538(0) = '1' else f_zx(w539, 10);
    w541 <= n_xoxxxxxxx(0 downto 0);
    w542 <= n_z_c_d5 when w541(0) = '1' else n_z_c_d4;
    w543 <= w542(7 downto 7);
    w544 <= not w543;
    w545 <= w542(6 downto 0);
    w546 <= "0";
    w547 <= "0";
    w548 <= w544 & w545 & w546 & w547;
    w549 <= "1000000000";
    w550 <= w548 when w538(0) = '1' else w549;
    w551 <= n_z_c_d4 when w541(0) = '1' else n_z_c_d3;
    w552 <= w551(7 downto 7);
    w553 <= not w552;
    w554 <= w551(6 downto 0);
    w555 <= "0";
    w556 <= "0";
    w557 <= w553 & w554 & w555 & w556;
    w558 <= "1000000000";
    w559 <= w557 when w538(0) = '1' else w558;

    p_pipe : process(clk)
    begin
        if rising_edge(clk) then
            if o_sh = '1' then p_sh <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_sy = '1' then p_sy <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_cam = '1' then p_cam <= f_put(c_a, 5, 0); end if;
            if o_nw = '1' then p_nw <= f_put(c_a, 9, 0); end if;
            if o_ta = '1' then p_ta <= f_put(c_a(17 downto 7), 9, 0); end if;
            if o_am = '1' then p_am <= f_put(c_a, 8, 0); end if;
            if o_lm = '1' then p_lm <= f_put(c_a, 8, 0); end if;
            if o_vb = '1' then p_vb <= f_put(c_a, 10, 0); end if;
            if o_bl = '1' then p_bl <= f_put(c_a, 1, 0); end if;
            if o_vc = '1' then p_vc <= f_put(c_a, 9, 0); end if;
            if o_kd = '1' then p_kd <= f_put(c_a, 4, 0); end if;
            if o_hb = '1' then p_hb <= f_put(c_a, 6, 0); end if;
            if o_kl = '1' then p_kl <= f_put(c_a, 5, 0); end if;
            if o_co = '1' then p_co <= f_put(c_a, 1, 0); end if;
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
            mp_go <= (p_av(4) and not p_av(3)) or (mp_first and o_mr);
            if s_fld = '1' then
                mp_first <= '1';
                mp_set   <= '0';
            elsif p_av(4) = '1' and p_av(3) = '0' then
                mp_first <= '0';
                mp_set   <= not mp_set;
            end if;
            if o_mr = '1' then mp_rn <= c_a(4 downto 0); end if;
            if s_fld = '1' then mp_wc <= "000"; elsif o_mw = '1' then mp_wc <= mp_wc + 1; end if;
            if mp_go = '1' then
                mp_r   <= mp_rn;
                mp_run <= '1';
                mp_rep <= '1';
                mp_k   <= (others => '0');
                mp_cc  <= (others => '0');
            elsif mp_bd = '1' then
                mp_rep <= '0';
                mp_k   <= (others => '0');
                if mp_rep = '0' and mp_cc /= mp_cl then mp_cc <= mp_cc + 1; end if;
                if mp_cc = 1 then mp_run <= '0'; end if;
            elsif mp_st = '1' then
                mp_k <= mp_k + 1;
            end if;
            if mp_go = '1' or mp_bd = '1' then mp_j <= (others => '0'); elsif mp_j /= 31 then mp_j <= mp_j + 1; end if;
            -- addresses
            mp_a0 <= mp_j(0);
            case to_integer(mp_j(4 downto 1)) is
                when 1 => mp_aw <= "001";
                when 2 => mp_aw <= "010";
                when 4 => mp_aw <= "011";
                when 5 => mp_aw <= "100";
                when 6 => mp_aw <= "101";
                when 8 => mp_aw <= "110";
                when 9 => mp_aw <= "111";
                when others => mp_aw <= "000";
            end case;
            if mp_j(4) = '1' then mp_ar <= mp_jr; mp_ac <= mp_jc; else mp_ar <= mp_ro; mp_ac <= mp_cc; end if;
            if mp_a0 = '0' then mp_ra <= "111100" & (mp_set or mp_first) & mp_aw;
            elsif mp_ac(5) = '1' then mp_ra <= "11" & mp_ar & mp_ac(2 downto 0);
            else mp_ra <= mp_ar & mp_ac(4 downto 0); end if;
            if mp_j = 19 then mp_ja <= mp_ra; end if;
            if mp_we = '1' then r_mp(to_integer(mp_wa)) <= std_logic_vector(mp_wd); end if;
            q_mp <= r_mp(to_integer(mp_ra));
            -- the multiplier
            if mp_j(0) = '1' then
                mp_w  <= unsigned(q_mp);
                mp_dg <= mp_w(11) & mp_w(11 downto 6);
            else
                if mp_clr = '1' and mp_j(4) = '1' then mp_m <= mp_js; else mp_m <= unsigned(q_mp); end if;
                mp_dg <= '0' & mp_w(5 downto 0);
            end if;
            mp_p1 <= f_row(mp_m, '0', mp_dg(2 downto 0), '0', 15);
            mp_p2 <= f_row(mp_m, '0', mp_dg(6 downto 3), '1', 16);
            mp_p  <= (mp_p2 & "000") + f_zx(mp_p1, 19);
            if mp_j(2 downto 0) = 5 and mp_j(4 downto 3) /= 3 then mp_clr <= '1'; else mp_clr <= '0'; end if;
            if mp_clr = '1' then mp_a <= (others => '0'); else mp_a <= mp_a + mp_pa; end if;
            if mp_j = 13 then mp_vn <= mp_a(16 downto 2); end if;
            if mp_j = 21 then mp_dn <= mp_a(17 downto 6); end if;
            if mp_j = 22 then mp_z <= mp_jv & mp_z(1 to 4); else mp_z <= '0' & mp_z(1 to 4); end if;
            -- the walk
            mp_dd <= ('0' & mp_vn) - ('0' & mp_vc);
            if mp_go = '1' then
                mp_vc <= (others => '0');
                mp_d1 <= (others => '0');
                mp_ec <= (others => '0');
                mp_dc <= (others => '0');
                mp_dp <= (others => '0');
                mp_g  <= (others => '0');
            elsif mp_bd = '1' then
                mp_vc <= mp_vn;
                mp_d1 <= mp_dd;
                mp_ec <= f_sx(mp_dd, 17) - f_sx(mp_d1, 17);
                mp_dc <= mp_dn;
                mp_dp <= mp_dc;
                mp_g  <= f_sx(mp_dn, 13) - f_sx(mp_dp, 13);
            end if;
            if mp_go = '1' then
                mp_s <= (others => '0');
                mp_v <= (others => '0');
                mp_y <= (others => '0');
            elsif mp_st = '1' then
                mp_s <= mp_s + (f_sx(mp_ec, 21) & '0');
                mp_v <= mp_v + f_sx(mp_s, 25);
                mp_y <= mp_y + f_sx(mp_g, 18);
            end if;
            n_map_d1 <= n_map;
            n_map_d2 <= n_map_d1;
            n_map_d3 <= n_map_d2;
            n_map_d4 <= n_map_d3;
            n_map_d5 <= n_map_d4;
            n_x_my <= w55;
            n_x_mc <= w57;
            n_ux <= w67;
            n_ux_d1 <= n_ux;
            n_ux_d2 <= n_ux_d1;
            n_ux_d3 <= n_ux_d2;
            n_ux_d4 <= n_ux_d3;
            n_pw_0 <= w70;
            n_pw_1 <= w72;
            n_x_ty <= w76;
            n_x_tc <= w80;
            n_pw_2 <= w83;
            n_pw_s25 <= w85;
            n_ax <= w88;
            n_ay <= w92;
            n_x_wy <= w94;
            n_x_wc <= w96;
            n_pw <= w99;
            n_big <= w101;
            n_sml <= w102;
            n_pa <= w105;
            n_pa_d1 <= n_pa;
            n_pa_d2 <= n_pa_d1;
            n_pa_d3 <= n_pa_d2;
            n_len <= w107;
            n_sd <= w111;
            n_cd <= w114;
            n_k1 <= w119;
            n_k0 <= w124;
            n_len2 <= n_len;
            n_st <= w133;
            n_st_d1 <= n_st;
            n_st_d2 <= n_st_d1;
            n_st_d3 <= n_st_d2;
            n_st_d4 <= n_st_d3;
            n_st_d5 <= n_st_d4;
            n_st_d6 <= n_st_d5;
            n_st_d7 <= n_st_d6;
            n_st_d8 <= n_st_d7;
            n_st_d9 <= n_st_d8;
            if p_ax(8) = '1' then
                n_xoxxx <= n_xoxxx + 1;
            else
                n_xoxxx <= to_unsigned(2, 2);
            end if;
            n_sq1_0 <= w134;
            n_sq1_1 <= w135;
            n_sq2_0 <= w136;
            n_sq2_1 <= w137;
            n_ms <= w147;
            n_vx <= w155;
            n_vx_d1 <= n_vx;
            n_vy <= w164;
            n_vy_d1 <= n_vy;
            n_hv <= w170;
            n_fa <= w183;
            n_fa_d1 <= n_fa;
            n_fa_d2 <= n_fa_d1;
            n_fa_d3 <= n_fa_d2;
            n_fa_d4 <= n_fa_d3;
            n_fa_d5 <= n_fa_d4;
            n_fa_d6 <= n_fa_d5;
            n_fa_d7 <= n_fa_d6;
            n_fa_d8 <= n_fa_d7;
            n_fa_d9 <= n_fa_d8;
            n_fa_d10 <= n_fa_d9;
            n_fa_d11 <= n_fa_d10;
            n_fa_d12 <= n_fa_d11;
            n_fa_d13 <= n_fa_d12;
            n_fa_d14 <= n_fa_d13;
            n_fa_d15 <= n_fa_d14;
            n_fa_d16 <= n_fa_d15;
            n_fa_d17 <= n_fa_d16;
            n_fa_d18 <= n_fa_d17;
            n_fa_d19 <= n_fa_d18;
            n_fa_d20 <= n_fa_d19;
            n_fa_d21 <= n_fa_d20;
            n_fa_d22 <= n_fa_d21;
            n_fa_d23 <= n_fa_d22;
            n_fa_d24 <= n_fa_d23;
            n_sq1 <= w185;
            n_sq2 <= w187;
            n_un <= w188;
            n_hh <= w190;
            n_hh_d1 <= n_hh;
            n_hh_d2 <= n_hh_d1;
            n_hh_d3 <= n_hh_d2;
            n_hh_d4 <= n_hh_d3;
            n_hh_d5 <= n_hh_d4;
            n_hh_d6 <= n_hh_d5;
            n_hh_d7 <= n_hh_d6;
            n_sn <= w196;
            n_cs <= w204;
            n_cs_d1 <= n_cs;
            n_cs_d2 <= n_cs_d1;
            n_nx_0 <= w206;
            n_nx_1 <= w208;
            n_ny_0 <= w210;
            n_ny_1 <= w212;
            n_nx <= w215;
            n_nx_d1 <= n_nx;
            n_ny <= w218;
            n_ny_d1 <= n_ny;
            n_qa_0 <= w220;
            n_qa_1 <= w222;
            n_qa <= w225;
            n_nl <= w229;
            n_dx_0 <= w232;
            n_dx_1 <= w234;
            n_dyu_0 <= w237;
            n_dyu_1 <= w239;
            n_l1_0 <= w241;
            n_l1_1 <= w243;
            n_dx <= w246;
            n_dx_d1 <= n_dx;
            n_dx_d2 <= n_dx_d1;
            n_dyu <= w249;
            n_dyu_d1 <= n_dyu;
            n_dyu_d2 <= n_dyu_d1;
            n_l1 <= w252;
            n_em <= w255;
            n_l2_0 <= w256;
            n_ey <= w264;
            if s_sd = '1' then n_al_a <= "01000"; n_al_b <= "00000"; elsif s_md = '1' then n_al_a <= "00111"; n_al_b <= "11111"; else n_al_a <= "00110"; n_al_b <= "11110"; end if;
            if s_sd = '1' then n_al_0 <= to_unsigned(8192 - 12, 13); elsif s_md = '1' then n_al_0 <= to_unsigned(8192 - 10, 13); else n_al_0 <= to_unsigned(8192 - 9, 13); end if;
            if p_ax(17) = '1' then
                n_al <= n_al + f_sx(n_al_j, 13);
                n_al_o <= not n_al_o;
                if n_al_o = '0' then n_al_j <= n_al_b; else n_al_j <= n_al_a; end if;
            else
                n_al <= n_al_0;
                n_al_o <= '0';
                n_al_j <= n_al_a;
            end if;
            n_fl <= w268;
            if p_ax(17) = '1' then
                n_xoxx <= n_xoxx + 1;
            else
                n_xoxx <= to_unsigned(2, 2);
            end if;
            n_dy <= w273;
            n_c_u <= w275;
            n_ln <= w278;
            n_ln_d1 <= n_ln;
            n_ln_d2 <= n_ln_d1;
            n_ln_d3 <= n_ln_d2;
            n_ln_d4 <= n_ln_d3;
            n_ln_d5 <= n_ln_d4;
            n_ln_d6 <= n_ln_d5;
            n_ln_d7 <= n_ln_d6;
            n_ln_d8 <= n_ln_d7;
            n_ln_d9 <= n_ln_d8;
            if p_ax(19) = '1' then
                n_xo <= n_xo + 1;
            else
                n_xo <= to_unsigned(2, 2);
            end if;
            n_xo_d1 <= n_xo;
            n_xo_d2 <= n_xo_d1;
            n_xo_d3 <= n_xo_d2;
            n_xo_d4 <= n_xo_d3;
            n_c_d <= w286;
            n_c_v <= w287;
            n_c_dc <= w294;
            if p_ax(20) = '1' then
                n_xox <= n_xox + 1;
            else
                n_xox <= to_unsigned(2, 2);
            end if;
            n_c_r <= w304;
            n_c_r_d1 <= n_c_r;
            n_c_vv <= w315;
            n_c_cv <= w316;
            n_c_cu <= w323;
            n_c_ye <= w329;
            n_c_yo <= w330;
            n_c_yf <= w335;
            n_c_yf_d1 <= n_c_yf;
            n_c_yf_d2 <= n_c_yf_d1;
            n_c_yf_d3 <= n_c_yf_d2;
            n_c_yf_d4 <= n_c_yf_d3;
            n_c_yf_d5 <= n_c_yf_d4;
            n_c_yf_d6 <= n_c_yf_d5;
            n_c_yf_d7 <= n_c_yf_d6;
            n_c_cw <= w342;
            n_c_xe <= w347;
            n_c_xo <= w348;
            n_c_xf <= w353;
            n_c_xf_d1 <= n_c_xf;
            n_c_xf_d2 <= n_c_xf_d1;
            n_c_xf_d3 <= n_c_xf_d2;
            n_c_pe <= w358;
            n_c_po <= w359;
            n_c_pf <= w364;
            n_c_pf_d1 <= n_c_pf;
            n_c_pf_d2 <= n_c_pf_d1;
            n_c_pf_d3 <= n_c_pf_d2;
            n_c_ze <= w368;
            n_c_zo <= w372;
            n_c_qe <= w378;
            n_c_qo <= w379;
            n_c_qf <= w384;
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
            if h_c(0) = '0' and w385(0) = '1' then n_sc00 <= unsigned(q_c00(3 downto 0)); elsif h_c(0) = '0' and w385(0) = '0' then n_sc00 <= unsigned(q_c00(7 downto 4)); end if;
            n_sc00_d1 <= n_sc00;
            n_sc00_d2 <= n_sc00_d1;
            if h_c(1) = '0' and w385(0) = '1' then n_sc01 <= unsigned(q_c01(3 downto 0)); elsif h_c(1) = '0' and w385(0) = '0' then n_sc01 <= unsigned(q_c01(7 downto 4)); end if;
            if h_c(2) = '0' and w385(0) = '1' then n_sc10 <= unsigned(q_c10(3 downto 0)); elsif h_c(2) = '0' and w385(0) = '0' then n_sc10 <= unsigned(q_c10(7 downto 4)); end if;
            n_sc10_d1 <= n_sc10;
            n_sc10_d2 <= n_sc10_d1;
            if h_c(3) = '0' and w385(0) = '1' then n_sc11 <= unsigned(q_c11(3 downto 0)); elsif h_c(3) = '0' and w385(0) = '0' then n_sc11 <= unsigned(q_c11(7 downto 4)); end if;
            n_l_yd0 <= w386;
            n_l_yd1 <= w387;
            n_l_cd0 <= w388;
            n_l_cd1 <= w389;
            n_l_ym0 <= w391;
            n_l_ym1 <= w393;
            n_l_cm0 <= w395;
            n_l_cm1 <= w397;
            n_l_yh0 <= w400;
            n_l_yh0_d1 <= n_l_yh0;
            n_l_yh0_d2 <= n_l_yh0_d1;
            n_l_yh0_d3 <= n_l_yh0_d2;
            n_l_yh1 <= w403;
            n_l_ch0 <= w406;
            n_l_ch0_d1 <= n_l_ch0;
            n_l_ch0_d2 <= n_l_ch0_d1;
            n_l_ch0_d3 <= n_l_ch0_d2;
            n_l_ch1 <= w409;
            if p_ax(27) = '1' then
                n_xoxxxx <= n_xoxxxx + 1;
            else
                n_xoxxxx <= to_unsigned(2, 2);
            end if;
            if p_ax(27) = '1' then
                n_xoxxxxx <= n_xoxxxxx + 1;
            else
                n_xoxxxxx <= to_unsigned(2, 2);
            end if;
            n_l_ye <= w410;
            n_l_ce <= w411;
            n_fe <= w414;
            n_he <= w416;
            n_he_d1 <= n_he;
            n_he_d2 <= n_he_d1;
            n_he_d3 <= n_he_d2;
            n_l_yg_0 <= w418;
            n_l_yg_1 <= w420;
            n_l_cg_0 <= w422;
            n_l_cg_1 <= w424;
            n_kq_0 <= w428;
            n_kq_1 <= w430;
            n_gm <= w433;
            n_gm_d1 <= n_gm;
            n_gm_d2 <= n_gm_d1;
            n_l_yg <= w436;
            n_l_cg <= w439;
            n_kq <= w441;
            n_gt <= w442;
            n_l_y <= w444;
            n_l_c <= w446;
            n_lq_0 <= w449;
            n_lq_1 <= w451;
            if p_ax(31) = '1' then
                n_xoxxxxxx <= n_xoxxxxxx + 1;
            else
                n_xoxxxxxx <= to_unsigned(2, 2);
            end if;
            n_lq <= w453;
            n_wyy <= w457;
            n_wcc <= w463;
            n_sh_y_0 <= w465;
            n_sh_y_1 <= w467;
            n_sh_c_0 <= w471;
            n_sh_c_1 <= w473;
            n_sh_y <= w476;
            n_sh_c <= w479;
            n_yg_0 <= w482;
            n_yg_1 <= w484;
            n_kg_0 <= w495;
            n_kg_1 <= w497;
            n_y2 <= w507;
            n_k2 <= w508;
            n_yg <= w511;
            n_kg <= w514;
            n_ys <= w519;
            n_ys_d1 <= n_ys;
            n_ys_d2 <= n_ys_d1;
            n_ys_d3 <= n_ys_d2;
            n_ys_d4 <= n_ys_d3;
            n_ys_d5 <= n_ys_d4;
            n_ys_d6 <= n_ys_d5;
            n_ks <= w522;
            n_ks_d1 <= n_ks;
            n_ks_d2 <= n_ks_d1;
            n_ks_d3 <= n_ks_d2;
            n_ks_d4 <= n_ks_d3;
            n_z_ca <= w523;
            n_z_c <= w526;
            n_z_c_d1 <= n_z_c;
            n_z_c_d2 <= n_z_c_d1;
            n_z_c_d3 <= n_z_c_d2;
            n_z_c_d4 <= n_z_c_d3;
            n_z_c_d5 <= n_z_c_d4;
            n_z_a <= w527;
            n_z_s <= w529;
            n_z_3 <= w531;
            n_z_0 <= w532;
            if p_ax(43) = '1' then
                n_xoxxxxxxx <= n_xoxxxxxxx + 1;
            else
                n_xoxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_oy <= w540;
            n_ou <= w550;
            n_ov <= w559;
        end if;
    end process;

    data_out.y       <= std_logic_vector(n_oy);
    data_out.u       <= std_logic_vector(n_ou);
    data_out.v       <= std_logic_vector(n_ov);
    data_out.avid    <= p_av(C_T);
    data_out.field_n <= s_syo(2);
    data_out.vsync_n <= s_syo(1);
    data_out.hsync_n <= s_syo(0);

end architecture aura;
