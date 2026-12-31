-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Glazier
-- Author:              czartroniks
--
-- Patterned glass slides past in front of the picture. Eight kinds: ribbed, hammered, pyramids, bullseye, raindrops, basket weave, wavy and cracked.
--
-- Engine:
--   picture  the last 32 rows of a picture of 480 x 360 points (4 bits, sharpened, dithered; colour 60 x 30 for the whole picture), read up to 1024 units to the side and 37 up or down
--   glass    a map of 32 x 32 places names the two nearest of 16 scattered points; the pixel measures both and takes the nearer one: dimples, drops, shards (and the cracks between them).
--            The other patterns have their point in the middle of every cell
--   slope    how steep the glass is at a distance from its point: one table with a part for every pattern. Two pixels side by side can look at two panes
--   light    from the slope: shadow, a small bright spot, and the colour of the glass
--
-- Latency: 68 clocks in every mode. processing_delay_clks = 68.
--
-- Controls:
--   registers_in(0)     K1  Pattern       ribbed, hammered, pyramids, bullseye, raindrops, basket weave, wavy, cracked: an eighth of the knob each
--   registers_in(1)     K2  Size          how big the pattern is
--   registers_in(2)     K3  Slide         how fast the glass moves past
--   registers_in(3)     K4  Stain         the colour of the glass: clear at 0 %, then round the colour wheel
--   registers_in(4)     K5  Light         how deep the shadows are and how bright the glints
--   registers_in(5)     K6  Camera        strength of the camera over the printed test sheet
--   registers_in(6)(0)  S7  Second Pane   Off / On: another sheet of the same glass behind it, turned, sliding the other way
--   registers_in(6)(1)  S8  Glass Is      Everywhere / Sliding Door: all over the picture, or a door that slides to and fro in front of it
--   registers_in(6)(2)  S9  Fringes       Off / On: red is bent less, blue more
--   registers_in(6)(3)  S10 Turned        Straight / 45 Degrees: the pattern lies straight, or on its corner
--   registers_in(6)(4)  S11 Source        Video / Osc: the test sheet alone
--   registers_in(7)     P12 Thickness     how far the glass bends the picture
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

architecture glazier of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 68;
    constant C_T  : natural := 64;    -- the pipeline's last clock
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
    --| mot = [4160, 513, 3846, 9504, 2177, 4168, 7248, 3843]
    --| fxt = [11984, 11235, 8614, 3146, 7969, 7864, 8239, 5992]
    --| fyt = [11984, 11235, 8614, 3146, 6262, 7864, 3146, 5992]
    --| ct = [6448, 1865, 11457, 8952, 15385, 5120, 7669, 10486]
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
    --| g2 = g2 + ((k2 - g2) >> 2)
    --| g4 = g4 + ((k4 - g4) >> 2)
    --| g5 = g5 + ((k5 - g5) >> 2)
    --| g12 = g12 + ((p12 - g12) >> 2)
    --| if abs(k1 - h1) >= 160:
    --|     h1 = k1
    --| ud = 8192
    --| xl = -30720
    --| if i == 2:
    --|     ud = 12288
    --| if i >= 3:
    --|     ud = 16384
    --|     xl = -23040
    --|     x0 = 16200
    --| m = h1 >> 12
    --| # cells a unit (x 524288) of the first pane and of the second (or of the small drops, the second wave). v: 70 units / size, on two parabolas
    --| s = 32767 - g2
    --| s = s * s
    --| v = (s * 0.362 + 13959) * s + 6947
    --| u = fxt[m] * v
    --| v = fyt[m] * v
    --| c = 32767
    --| s = 0
    --| if s10 < 0:
    --|     c = 23170
    --|     s = c
    --| w = c
    --| ca = u * c
    --| ma = u * s * -1.0
    --| cb = v * s
    --| mb = v * c
    --| if m == 4:
    --|     u = u * 2.3
    --|     v = v * 2.3
    --| if m == 6:
    --|     c = 3277
    --|     s = 32600
    --|     u = u * 0.8
    --| if s7 < 0:
    --|     w = w * 0.8
    --|     c = 29920
    --|     s = -13362
    --| cc = u * c
    --| mc = u * s * -1.0
    --| cd = v * s
    --| md = v * c
    --| # how far it bends, and how the light sees the slopes
    --| s = ct[m] * w
    --| v = min(((g12 * (g2 * 0.5083 + 4480)) * (g12 * 0.38 + 20316)) * s, 7100)
    --| wax = v * 0.0719
    --| way = min((v * xl) * -0.1422, 255)
    --| u = (((g12 * 0.37 + 8192) * (g5 * 0.7143 + 9362)) * (g5 * 0.65 + 11469)) * s
    --| cy = min(u * 0.0135, 63)
    --| # the lamp and the door swing, the glass slides
    --| w = (k3 * 0.01425 + 195) * fs
    --| pl = raw(pl + w)
    --| pr = raw(w * 0.7143 + pr)
    --| s = sin(pl)
    --| cx = min((u * (s * 0.23 + 25199)) * 0.0135, 63)
    --| hx = s * 0.00039 + 13
    --| v = ((k3 * k3) * -0.4336 - 326) * fs
    --| if s8 < 0:
    --|     u = sin(pr) * (xl + 16384) - 16384
    --|     v = (lo - u) << 5
    --|     lo = u
    --|     dl = u
    --| p1 = raw(v * ca + p1)
    --| p2 = raw(v * cb + p2)
    --| if s7 < 0:
    --|     v = v * -0.6
    --| p3 = raw(v * cc + p3)
    --| p4 = raw(v * cd + p4)
    --| qa = ca * xl
    --| qb = cb * xl
    --| qc = cc * xl
    --| qd = cd * xl
    --| ca = ca * ud
    --| cb = cb * ud
    --| cc = cc * ud
    --| cd = cd * ud
    --| kl = g5 * 0.00037 + 3
    --| hb = g4 * 0.003672
    --| mo = mot[m]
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
    --|     t1 = raw(((y * ma + qa) << 5) + p1)
    --|     t2 = raw(((y * mb + qb) << 5) + p2)
    --|     t3 = raw(((y * mc + qc) << 5) + p3)
    --|     t4 = raw(((y * md + qd) << 5) + p4)
    --|     wait()
    --|     pa_0 = t1
    --|     pa_s = ca
    --|     pb_0 = t2
    --|     pb_s = cb
    --|     pc_0 = t3
    --|     pc_s = cc
    --|     pd_0 = t4
    --|     pd_s = cd
    --|     sy = y
    --|     sh = y + sht
    --|     sq = sqv
    --|     bl = b
    --|     vb = fo
    --|     vc = ga
    --|     lm = wq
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
        x"080D", x"82C7", x"8803", x"06D8", x"82CF", x"026C", x"82D7", x"026D",  -- 000
        x"880A", x"080C", x"D010", x"0805", x"426E", x"126F", x"4270", x"880A",  -- 008
        x"0807", x"4271", x"82DF", x"0232", x"32DF", x"8232", x"0807", x"4272",  -- 016
        x"82DF", x"0233", x"32DF", x"8233", x"02C7", x"8803", x"06D0", x"8234",  -- 024
        x"06C8", x"8235", x"06C0", x"8236", x"0234", x"426E", x"3273", x"8237",  -- 032
        x"026D", x"8238", x"0801", x"3239", x"4274", x"1239", x"8239", x"0803",  -- 040
        x"323A", x"4274", x"123A", x"823A", x"0804", x"323B", x"4274", x"123B",  -- 048
        x"823B", x"0806", x"323C", x"4274", x"123C", x"823C", x"0800", x"323D",  -- 056
        x"E042", x"4275", x"3276", x"D046", x"0800", x"823D", x"0274", x"823E",  -- 064
        x"0277", x"823F", x"02C7", x"3278", x"D051", x"3279", x"E051", x"027A",  -- 072
        x"823E", x"02C7", x"327B", x"D05A", x"026E", x"823E", x"027C", x"823F",  -- 080
        x"027D", x"82D7", x"023D", x"427E", x"8240", x"027F", x"3239", x"8241",  -- 088
        x"4241", x"8241", x"4280", x"1281", x"4241", x"1282", x"8242", x"0240",  -- 096
        x"8803", x"06F0", x"4242", x"8243", x"06E8", x"4242", x"8242", x"027F",  -- 104
        x"8244", x"026D", x"8241", x"080B", x"E078", x"0283", x"8244", x"8241",  -- 112
        x"0244", x"8245", x"0243", x"4244", x"8246", x"0243", x"4241", x"4275",  -- 120
        x"8247", x"0242", x"4241", x"8248", x"0242", x"4244", x"8249", x"0240",  -- 128
        x"3284", x"D096", x"3279", x"E096", x"0243", x"4285", x"1243", x"1810",  -- 136
        x"8243", x"0242", x"4285", x"1242", x"1810", x"8242", x"0240", x"3286",  -- 144
        x"D0A2", x"3279", x"E0A2", x"0287", x"8244", x"0288", x"8241", x"0243",  -- 152
        x"4289", x"8243", x"0808", x"E0AB", x"0245", x"4289", x"8245", x"028A",  -- 160
        x"8244", x"028B", x"8241", x"0243", x"4244", x"824A", x"0243", x"4241",  -- 168
        x"4275", x"824B", x"0242", x"4241", x"824C", x"0242", x"4244", x"824D",  -- 176
        x"0240", x"8803", x"06E0", x"4245", x"8241", x"023C", x"428C", x"128D",  -- 184
        x"82DF", x"0239", x"428E", x"128F", x"423C", x"42DF", x"4241", x"3290",  -- 192
        x"D0CA", x"026D", x"1290", x"8242", x"4291", x"8881", x"0242", x"423F",  -- 200
        x"4292", x"3293", x"D0D4", x"026D", x"1293", x"8828", x"023B", x"4294",  -- 208
        x"1295", x"82DF", x"023B", x"4296", x"1297", x"824E", x"023C", x"4298",  -- 216
        x"1274", x"424E", x"42DF", x"4241", x"8243", x"4299", x"329A", x"D0E9",  -- 224
        x"026D", x"129A", x"8884", x"0802", x"429B", x"129C", x"4807", x"8245",  -- 232
        x"024F", x"1245", x"82DF", x"02DF", x"824F", x"0245", x"4296", x"1250",  -- 240
        x"82DF", x"02DF", x"8250", x"024F", x"8251", x"029D", x"8231", x"C213",  -- 248
        x"8241", x"429E", x"129F", x"4243", x"4299", x"329A", x"D108", x"026D",  -- 256
        x"129A", x"8848", x"0241", x"42A0", x"12A0", x"8252", x"0802", x"4802",  -- 264
        x"42A1", x"32A2", x"4807", x"8242", x"0809", x"E12C", x"023F", x"126E",  -- 272
        x"82DF", x"0250", x"8251", x"02A3", x"8231", x"C213", x"42DF", x"326E",  -- 280
        x"8243", x"0253", x"3243", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 288
        x"8242", x"0243", x"8253", x"8842", x"0242", x"4246", x"1254", x"82DF",  -- 296
        x"02DF", x"8254", x"0242", x"4248", x"1255", x"82DF", x"02DF", x"8255",  -- 304
        x"0808", x"E13D", x"0242", x"42A4", x"8242", x"0242", x"424A", x"1256",  -- 312
        x"82DF", x"02DF", x"8256", x"0242", x"424C", x"1257", x"82DF", x"02DF",  -- 320
        x"8257", x"0246", x"423F", x"8258", x"0248", x"423F", x"8259", x"024A",  -- 328
        x"423F", x"825A", x"024C", x"423F", x"825B", x"0246", x"423E", x"8246",  -- 336
        x"0248", x"423E", x"8248", x"024A", x"423E", x"824A", x"024C", x"423E",  -- 344
        x"824C", x"023B", x"42A5", x"127B", x"8888", x"023A", x"42A6", x"8850",  -- 352
        x"0240", x"8803", x"06F8", x"8811", x"02CF", x"42A7", x"32A8", x"825C",  -- 360
        x"025C", x"425C", x"12D7", x"1233", x"825D", x"0237", x"32A9", x"82DF",  -- 368
        x"0237", x"32AA", x"426E", x"32DF", x"E17E", x"026D", x"12DF", x"825E",  -- 376
        x"0279", x"825F", x"0237", x"32AB", x"E18D", x"026D", x"825F", x"825E",  -- 384
        x"0237", x"3273", x"E18D", x"02AA", x"825E", x"025E", x"3238", x"32AC",  -- 392
        x"D194", x"0238", x"12AD", x"8238", x"0236", x"325E", x"82DF", x"025E",  -- 400
        x"32AE", x"32DF", x"D19C", x"026D", x"12DF", x"32AF", x"D1A0", x"026D",  -- 408
        x"12AF", x"E1A3", x"026D", x"8260", x"0237", x"1234", x"8237", x"0235",  -- 416
        x"42B0", x"12B1", x"82DF", x"0260", x"42B2", x"32DF", x"D1B0", x"026D",  -- 424
        x"12DF", x"8261", x"025E", x"3238", x"42B2", x"8262", x"025E", x"4235",  -- 432
        x"32B3", x"3284", x"E1BC", x"026D", x"1284", x"8263", x"025C", x"4247",  -- 440
        x"1258", x"1810", x"1810", x"1810", x"1810", x"1810", x"1254", x"82DF",  -- 448
        x"02DF", x"8264", x"025C", x"4249", x"1259", x"1810", x"1810", x"1810",  -- 456
        x"1810", x"1810", x"1255", x"82DF", x"02DF", x"8265", x"025C", x"424B",  -- 464
        x"125A", x"1810", x"1810", x"1810", x"1810", x"1810", x"1256", x"82DF",  -- 472
        x"02DF", x"8266", x"025C", x"424D", x"125B", x"1810", x"1810", x"1810",  -- 480
        x"1810", x"1810", x"1257", x"82DF", x"02DF", x"8267", x"A000", x"0264",  -- 488
        x"880C", x"0246", x"8812", x"0265", x"8821", x"0248", x"8814", x"0266",  -- 496
        x"8822", x"024A", x"8841", x"0267", x"8818", x"024C", x"8824", x"025C",  -- 504
        x"8806", x"1232", x"8805", x"025D", x"8809", x"025F", x"8901", x"0262",  -- 512
        x"8882", x"0263", x"8830", x"0261", x"8844", x"02CF", x"4274", x"125C",  -- 520
        x"825C", x"C170", x"C212", x"0251", x"326E", x"D21A", x"027F", x"3251",  -- 528
        x"8251", x"C220", x"0251", x"32B4", x"E220", x"0275", x"3251", x"8251",  -- 536
        x"0251", x"1251", x"8251", x"4251", x"8268", x"42B5", x"8269", x"02B6",  -- 544
        x"3269", x"4268", x"826A", x"02B7", x"326A", x"826B", x"0251", x"426B",  -- 552
        x"1810", x"C213", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 560
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 568
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 576
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 584
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 592
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 600
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 608
        x"0000", x"0000", x"0000", x"0000", x"7080", x"0000", x"4000", x"0190",  -- 616
        x"0020", x"0200", x"0040", x"0018", x"2000", x"8000", x"00A0", x"8800",  -- 624
        x"0002", x"0001", x"3000", x"0003", x"A600", x"3F48", x"0008", x"7FFF",  -- 632
        x"2E56", x"3687", x"1B23", x"5A82", x"0004", x"1333", x"0006", x"0CCD",  -- 640
        x"7F58", x"6666", x"74E0", x"CBCE", x"30A4", x"4F5C", x"4110", x"1180",  -- 648
        x"1BBC", x"0934", x"EDCC", x"00FF", x"5333", x"2CCD", x"5B6E", x"2492",  -- 656
        x"2F5C", x"01BA", x"003F", x"01D3", x"00C3", x"C100", x"1D71", x"626F",  -- 664
        x"000D", x"C880", x"0146", x"C11E", x"B333", x"000C", x"0078", x"1000",  -- 672
        x"4380", x"02D0", x"0030", x"0048", x"08A0", x"05A0", x"012A", x"0283",  -- 680
        x"ED2F", x"014E", x"2AAB", x"0005", x"C000", x"04A7", x"292B", x"647C",  -- 688
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 696
        x"4140", x"3060", x"4140", x"2AC0", x"2AC0", x"33C0", x"33C0", x"0000",  -- 704
        x"038E", x"04BE", x"038E", x"0555", x"0555", x"04BE", x"04BE", x"0000",  -- 712
        x"0010", x"0018", x"0018", x"0018", x"0030", x"0018", x"0030", x"0000",  -- 720
        x"0080", x"0100", x"00C0", x"0120", x"0240", x"00F0", x"01E0", x"0000",  -- 728
        x"1930", x"0749", x"2CC1", x"22F8", x"3C19", x"1400", x"1DF5", x"28F6",  -- 736
        x"2ED0", x"2BE3", x"21A6", x"0C4A", x"1876", x"1EB8", x"0C4A", x"1768",  -- 744
        x"2ED0", x"2BE3", x"21A6", x"0C4A", x"1F21", x"1EB8", x"202F", x"1768",  -- 752
        x"1040", x"0201", x"0F06", x"2520", x"0881", x"1048", x"1C50", x"0F03"   -- 760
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

    signal s_s7, s_s8, s_s9, s_s10 : unsigned(0 downto 0) := "0";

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
    signal o_mo : std_logic;
    signal o_pa_0 : std_logic;
    signal o_pa_s : std_logic;
    signal o_pb_0 : std_logic;
    signal o_pb_s : std_logic;
    signal o_pc_0 : std_logic;
    signal o_pc_s : std_logic;
    signal o_pd_0 : std_logic;
    signal o_pd_s : std_logic;
    signal o_dl : std_logic;
    signal o_wax : std_logic;
    signal o_way : std_logic;
    signal o_lm : std_logic;
    signal o_vb : std_logic;
    signal o_bl : std_logic;
    signal o_vc : std_logic;
    signal o_cx : std_logic;
    signal o_cy : std_logic;
    signal o_hxx : std_logic;
    signal o_hb : std_logic;
    signal o_kl : std_logic;

    -- the pixel pipeline
    signal p_sh : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_sy : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_cam : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_mo : unsigned(13 downto 0) := to_unsigned(0, 14);
    signal p_dl : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_wax : unsigned(8 downto 0) := to_unsigned(0, 9);
    signal p_way : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_lm : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_vb : unsigned(9 downto 0) := to_unsigned(0, 10);
    signal p_bl : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_vc : unsigned(8 downto 0) := to_unsigned(0, 9);
    signal p_cx : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_cy : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_hxx : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_hb : unsigned(6 downto 0) := to_unsigned(0, 7);
    signal p_kl : unsigned(3 downto 0) := to_unsigned(0, 4);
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
    signal n_pb : unsigned(19 downto 0) := (others => '0');
    signal r_pb : unsigned(19 downto 0) := (others => '0');
    signal r_pb_l : std_logic := '0';
    signal n_pd : unsigned(19 downto 0) := (others => '0');
    signal r_pd : unsigned(19 downto 0) := (others => '0');
    signal r_pd_l : std_logic := '0';
    signal n_xo : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d2 : unsigned(1 downto 0) := (others => '0');
    signal n_xo_d3 : unsigned(1 downto 0) := (others => '0');
    signal n_x_wy : unsigned(7 downto 0) := (others => '0');
    signal w66 : unsigned(9 downto 0);
    signal w67 : unsigned(7 downto 0);
    signal n_x_wc : unsigned(7 downto 0) := (others => '0');
    signal w68 : unsigned(8 downto 0);
    signal w69 : unsigned(7 downto 0);
    signal n_b1 : unsigned(9 downto 0) := (others => '0');
    signal w70 : unsigned(9 downto 0);
    signal w71 : unsigned(0 downto 0);
    signal w72 : unsigned(0 downto 0);
    signal w73 : unsigned(0 downto 0);
    signal w74 : unsigned(0 downto 0);
    signal w75 : unsigned(0 downto 0);
    signal w76 : unsigned(0 downto 0);
    signal w77 : unsigned(9 downto 0);
    signal w78 : unsigned(9 downto 0);
    signal n_b1_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_b1_d2 : unsigned(9 downto 0) := (others => '0');
    signal n_b1_d3 : unsigned(9 downto 0) := (others => '0');
    signal n_wm : unsigned(6 downto 0) := (others => '0');
    signal w79 : unsigned(6 downto 0);
    signal w80 : unsigned(0 downto 0);
    signal w81 : unsigned(0 downto 0);
    signal w82 : unsigned(6 downto 0);
    signal n_pa : unsigned(19 downto 0) := (others => '0');
    signal r_pa : unsigned(19 downto 0) := (others => '0');
    signal r_pa_l : std_logic := '0';
    signal n_pc : unsigned(19 downto 0) := (others => '0');
    signal r_pc : unsigned(19 downto 0) := (others => '0');
    signal r_pc_l : std_logic := '0';
    signal n_wq_0 : unsigned(11 downto 0) := (others => '0');
    signal w83 : unsigned(11 downto 0);
    signal n_wq_1 : unsigned(5 downto 0) := (others => '0');
    signal w84 : unsigned(5 downto 0);
    signal n_a1 : unsigned(9 downto 0) := (others => '0');
    signal w85 : unsigned(9 downto 0);
    signal w86 : unsigned(0 downto 0);
    signal w87 : unsigned(0 downto 0);
    signal w88 : unsigned(9 downto 0);
    signal w89 : unsigned(9 downto 0);
    signal n_wq : unsigned(13 downto 0) := (others => '0');
    signal w90 : unsigned(13 downto 0);
    signal w91 : unsigned(13 downto 0);
    signal n_a2 : unsigned(9 downto 0) := (others => '0');
    signal w92 : unsigned(1 downto 0);
    signal w93 : unsigned(7 downto 0);
    signal w94 : unsigned(0 downto 0);
    signal w95 : unsigned(0 downto 0);
    signal w96 : unsigned(0 downto 0);
    signal w97 : unsigned(0 downto 0);
    signal w98 : unsigned(0 downto 0);
    signal w99 : unsigned(0 downto 0);
    signal w100 : unsigned(7 downto 0);
    signal w101 : unsigned(7 downto 0);
    signal w102 : unsigned(9 downto 0);
    signal n_a2_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_b2 : unsigned(9 downto 0) := (others => '0');
    signal w103 : unsigned(1 downto 0);
    signal w104 : unsigned(7 downto 0);
    signal w105 : unsigned(7 downto 0);
    signal w106 : unsigned(7 downto 0);
    signal w107 : unsigned(9 downto 0);
    signal n_b2_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_b2_d2 : unsigned(9 downto 0) := (others => '0');
    signal n_b2_d3 : unsigned(9 downto 0) := (others => '0');
    signal n_b2_d4 : unsigned(9 downto 0) := (others => '0');
    signal n_b2_d5 : unsigned(9 downto 0) := (others => '0');
    signal n_wv : unsigned(9 downto 0) := (others => '0');
    signal w108 : unsigned(7 downto 0);
    signal w109 : unsigned(6 downto 0);
    signal w110 : unsigned(7 downto 0);
    signal w111 : unsigned(9 downto 0);
    signal w112 : unsigned(0 downto 0);
    signal w113 : unsigned(9 downto 0);
    signal n_ws : unsigned(0 downto 0) := (others => '0');
    signal w114 : unsigned(0 downto 0);
    signal w115 : unsigned(0 downto 0);
    signal n_ws_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_so : unsigned(0 downto 0) := (others => '0');
    signal n_so_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_so_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_so_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_so_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_so_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_so_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_so_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_so_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_so_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_so_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_so_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_so_d12 : unsigned(0 downto 0) := (others => '0');
    signal n_so_d13 : unsigned(0 downto 0) := (others => '0');
    signal n_so_d14 : unsigned(0 downto 0) := (others => '0');
    signal n_so_d15 : unsigned(0 downto 0) := (others => '0');
    signal n_so_d16 : unsigned(0 downto 0) := (others => '0');
    signal n_so_d17 : unsigned(0 downto 0) := (others => '0');
    signal n_so_d18 : unsigned(0 downto 0) := (others => '0');
    signal n_so_d19 : unsigned(0 downto 0) := (others => '0');
    signal n_so_d20 : unsigned(0 downto 0) := (others => '0');
    signal n_so_d21 : unsigned(0 downto 0) := (others => '0');
    signal n_wa : unsigned(9 downto 0) := (others => '0');
    signal w116 : unsigned(0 downto 0);
    signal w117 : unsigned(6 downto 0);
    signal w118 : unsigned(9 downto 0);
    signal w119 : unsigned(0 downto 0);
    signal w120 : unsigned(0 downto 0);
    signal w121 : unsigned(0 downto 0);
    signal w122 : unsigned(0 downto 0);
    signal w123 : unsigned(6 downto 0);
    signal w124 : unsigned(9 downto 0);
    signal w125 : unsigned(9 downto 0);
    signal w126 : unsigned(9 downto 0);
    signal n_a3 : unsigned(9 downto 0) := (others => '0');
    signal w127 : unsigned(11 downto 0);
    signal w128 : unsigned(10 downto 0);
    signal w129 : unsigned(9 downto 0);
    signal n_a3_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_a3_d2 : unsigned(9 downto 0) := (others => '0');
    signal n_a3_d3 : unsigned(9 downto 0) := (others => '0');
    signal n_mp : unsigned(7 downto 0) := (others => '0');
    type t_mp is array (0 to 1023) of std_logic_vector(7 downto 0);
    constant C_mp : t_mp := (
        "00110000", "00000011", "00000011", "00001100", "00001100", "00001100", "00000001", "00000001", "00000001", "00000001",
        "00011101", "11010001", "11010001", "11010001", "11010001", "11010001", "11010001", "11101101", "11100010", "11100010",
        "11100010", "11100010", "11101111", "11101111", "11101111", "11111110", "11111110", "11110011", "11110011", "11110011",
        "00111111", "00111111", "00110000", "00110000", "00000011", "00000011", "00001100", "00000001", "00000001", "00000001",
        "00000001", "00000001", "00010000", "00011101", "00011101", "00011101", "00011101", "00011101", "11010001", "11100010",
        "11100010", "11100010", "11100010", "11100010", "11100010", "11100010", "11101111", "11111110", "11110011", "11110011",
        "00111111", "00111111", "00111111", "00111111", "00110000", "00110000", "00000011", "00000011", "00000011", "00000001",
        "00000001", "00000001", "00000001", "00010000", "00010000", "00011101", "00011101", "00011101", "00011101", "00011101",
        "00010010", "00101110", "00101110", "00101110", "00101110", "00101110", "00101110", "00101110", "00101110", "00110010",
        "00111111", "00111111", "00111111", "00111111", "00111111", "00111111", "00110000", "00110000", "00000011", "00000011",
        "00000011", "00000001", "00000001", "00000001", "00000001", "00010000", "00010000", "00010000", "00011101", "00011101",
        "00011101", "00011101", "00010010", "00100001", "00101110", "00101110", "00101110", "00101110", "00101110", "00101110",
        "00101110", "00100011", "00110010", "00111111", "00111111", "00111111", "00111111", "00111111", "00110100", "00110000",
        "00110000", "00000011", "00000100", "00000001", "00000001", "00000001", "00010000", "00010000", "00010000", "00010000",
        "00011101", "00011101", "00011101", "00010010", "00010010", "00100001", "00101110", "00101110", "00101110", "00101110",
        "00101110", "00101110", "00100011", "00100011", "00110010", "00110010", "00110111", "00110111", "00110111", "00110100",
        "00110100", "00110100", "00110100", "01000000", "00000100", "00000100", "00000001", "00000001", "00010000", "00010000",
        "00010000", "00010000", "00010101", "00010101", "00010101", "00010010", "00100001", "00100001", "00100001", "00101110",
        "00101110", "00101110", "00101110", "00100011", "00100011", "00100011", "00110010", "00110111", "00110111", "00110111",
        "00110111", "00110100", "00110100", "00110100", "01000011", "01000011", "01000000", "01000000", "00000100", "00010000",
        "00010000", "00010000", "00010101", "00010101", "00010101", "00010101", "00010101", "00010101", "00100001", "00100001",
        "00100001", "00101110", "00101110", "00100111", "00100111", "00100111", "00100111", "00100011", "00110111", "00110111",
        "00110111", "00110111", "00110111", "00110100", "00110100", "01000011", "01000011", "01000011", "01000000", "01000000",
        "01000000", "01000001", "00010101", "00010101", "00010101", "00010101", "00010101", "01010001", "01010001", "01010001",
        "00100101", "00100101", "00100101", "00100110", "00100110", "00100111", "00100111", "00100111", "00100111", "01110010",
        "01110011", "00110111", "00110111", "00110111", "00110111", "00110100", "01000011", "01000011", "01000011", "01000011",
        "01000000", "01000000", "01000101", "01000101", "01010100", "01010001", "01010001", "01010001", "01010001", "01010001",
        "01010001", "01010001", "01010010", "00100101", "00100101", "00100110", "00100110", "00100110", "00100111", "00100111",
        "01110010", "01110010", "01110011", "01110011", "01110011", "01110011", "00110111", "00110100", "01000011", "01000011",
        "01000011", "01000011", "01001000", "01001000", "01000101", "01000101", "01010100", "01010001", "01010001", "01010001",
        "01010001", "01010001", "01010001", "01010001", "01010010", "01010010", "00100110", "00100110", "00100110", "00100110",
        "00100111", "01110010", "01110010", "01110010", "01110011", "01110011", "01110011", "01110011", "01110100", "01000111",
        "01000111", "01000111", "01001000", "01001000", "01001000", "01001000", "01001000", "01000101", "01010100", "01010100",
        "01011001", "01011001", "01011001", "01011001", "01011001", "01010110", "01010110", "01010110", "01100101", "01100010",
        "01100010", "01100010", "01100111", "01110110", "01110110", "01110110", "01110110", "01110011", "01110011", "01110100",
        "01110100", "01000111", "01000111", "01000111", "01001000", "01001000", "01001000", "01001000", "01001000", "01000101",
        "01010100", "01011001", "01011001", "01011001", "01011001", "01011001", "01011001", "01011001", "01010110", "01010110",
        "01100101", "01100010", "01100010", "01100111", "01100111", "01110110", "01110110", "01110110", "01110110", "01110110",
        "01110100", "01110100", "01110100", "01000111", "01000111", "01001000", "01001000", "01001000", "01001000", "01001000",
        "01001000", "10000100", "01011000", "01011001", "01011001", "01011001", "01011001", "01011001", "01011001", "01011001",
        "01010110", "01100101", "01100101", "01100101", "01100111", "01100111", "01100111", "01100111", "01110110", "01110110",
        "01110110", "01110110", "01110100", "01110100", "01110100", "01000111", "01000111", "01001000", "01001000", "01001000",
        "01001000", "10000100", "10000100", "10000100", "10000101", "01011001", "01011001", "01011001", "01011001", "01011001",
        "01011001", "01011001", "01010110", "01100101", "01100101", "01100101", "01100111", "01100111", "01100111", "01100111",
        "01100111", "01110110", "01110110", "01110110", "01110110", "01110100", "01110100", "01000111", "01001000", "01001000",
        "01001000", "10000100", "10000100", "10000100", "10000100", "10001001", "10001001", "10011000", "10010101", "10010101",
        "10010101", "10010101", "01011001", "01011001", "01010110", "01100101", "01100101", "01100101", "01100111", "01100111",
        "01100111", "01100111", "01100111", "01110110", "01110110", "01110110", "01111011", "01111011", "01110100", "01000111",
        "01001011", "10000100", "10000100", "10000100", "10000100", "10000100", "10001001", "10001001", "10001001", "10011000",
        "10010101", "10010101", "10010101", "10010101", "10010101", "10010101", "10010110", "01101001", "01101010", "01101010",
        "01101010", "01100111", "01100111", "01100111", "01100111", "01100111", "01110110", "01110110", "01111011", "01111011",
        "10110111", "10110100", "10111000", "10001011", "10000100", "10000100", "10000100", "10000100", "10001001", "10001001",
        "10001001", "10011000", "10011000", "10010101", "10010101", "10010101", "10010101", "10010101", "10010110", "01101001",
        "01101010", "01101010", "01101010", "01101010", "01101010", "01100111", "01100111", "01100111", "01110110", "01111011",
        "10110111", "10110111", "10110111", "10111000", "10111000", "10111000", "10001011", "10001011", "10001011", "10001001",
        "10001001", "10001001", "10001001", "10011000", "10011000", "10011000", "10010101", "10010101", "10010101", "10011010",
        "10011010", "10100110", "01101010", "01101010", "01101010", "01101010", "01101010", "01101010", "01100111", "01101011",
        "10110110", "10110111", "10110111", "10110111", "10110111", "10111000", "10111000", "10111000", "10001011", "10001011",
        "10001011", "10001001", "10001001", "10001001", "10001001", "10011000", "10011000", "10011000", "10011000", "10011010",
        "10011010", "10011010", "10101001", "10100110", "10100110", "10100110", "10100110", "01101010", "01101010", "01101010",
        "01101011", "10110110", "10110110", "10110110", "10110111", "10110111", "10111000", "10111000", "10111000", "10111000",
        "10111000", "10001011", "10001011", "10001100", "10001001", "10001001", "10001001", "10011000", "10011000", "10011000",
        "10011000", "10011010", "10011010", "10101001", "10101001", "10101001", "10100110", "10100110", "10100110", "10100110",
        "10100110", "10100110", "01101011", "10110110", "10110110", "10110110", "10110111", "10110111", "10111000", "10111000",
        "10111000", "10111000", "10111000", "10001011", "10001100", "10001100", "10001100", "10001001", "10001001", "10011000",
        "10011000", "10011000", "10011010", "10011010", "10011010", "10101001", "10101001", "10101001", "10100110", "10100110",
        "10100110", "10100110", "10100110", "10100110", "10101011", "10111010", "10111010", "10110110", "10110110", "10111100",
        "10111100", "10111100", "10111100", "10111100", "10111100", "11001011", "11001000", "11001000", "10001100", "10001100",
        "10001100", "10011000", "10011000", "10011000", "10011010", "10011010", "10101001", "10101001", "10101001", "10101001",
        "10100110", "10100110", "10100110", "10100110", "10100110", "10101011", "10101011", "10111010", "10111010", "10111111",
        "10111111", "10111100", "10111100", "10111100", "10111100", "10111100", "11001011", "11001011", "11001000", "11001000",
        "11001000", "11001000", "11001000", "11001001", "10011100", "10011010", "10011010", "10101001", "10101001", "10101001",
        "10101001", "10101001", "10100110", "10100110", "10100110", "10100110", "10100110", "10101011", "10101011", "10111010",
        "10111111", "10111111", "10111111", "10111111", "10111100", "10111100", "10111100", "10111100", "11001011", "11001011",
        "11001011", "11001000", "11001000", "11001000", "11001000", "11001001", "11001001", "11011001", "11011010", "10101101",
        "10101101", "10101101", "10101101", "10101101", "10101110", "10101110", "10101110", "10101110", "10101111", "10101111",
        "10101011", "10111111", "10111111", "10111111", "10111111", "10111111", "10111100", "10111100", "10111100", "11001011",
        "11001011", "11001011", "11001011", "11001000", "11001000", "11001101", "11001101", "11001101", "11001101", "11011100",
        "11011010", "11011010", "10101101", "10101101", "10101101", "10101101", "10101110", "10101110", "10101110", "10101110",
        "10101110", "10101111", "11111010", "11111011", "11111011", "10111111", "10111111", "10111111", "10111100", "10111100",
        "11001011", "11001011", "11001011", "11001011", "11001011", "11000000", "11001101", "11001101", "11001101", "11001101",
        "11011100", "11011100", "11011010", "11011010", "11011010", "10101101", "10101101", "10101101", "10101110", "10101110",
        "10101110", "10101110", "10101110", "11111010", "11111110", "11111110", "11111011", "11111011", "11111011", "10111111",
        "10111111", "10111100", "11001011", "11001011", "11001011", "11001011", "11000000", "11000000", "11000000", "11001101",
        "11001101", "11001101", "11011100", "11011100", "11011100", "11011010", "11011010", "11011010", "10101101", "10101101",
        "10101110", "10101110", "10101110", "11101010", "11101111", "11111110", "11111110", "11111110", "11111110", "11111011",
        "11111011", "11111011", "11111011", "11001011", "11001111", "11001011", "11000000", "11000000", "11000000", "11000000",
        "11000000", "11000000", "11001101", "11011100", "11011100", "11011100", "11011100", "11011010", "11011010", "11011010",
        "11011010", "11011010", "11101010", "11101010", "11101010", "11101111", "11101111", "11111110", "11111110", "11111110",
        "11111110", "11111110", "11111011", "11111011", "11111100", "11001111", "11001111", "11000000", "11000000", "11000000",
        "11000000", "11000000", "11000000", "11000000", "11001101", "11011100", "11010000", "11010000", "11010001", "11010001",
        "11010001", "11011110", "11011110", "11011110", "11101101", "11101010", "11101111", "11101111", "11101111", "11101111",
        "11111110", "11111110", "11111110", "11111110", "11111110", "11111011", "11111100", "11111100", "11001111", "11000000",
        "11000000", "11000000", "11000000", "11000000", "00001100", "00001100", "00001101", "11010000", "11010000", "11010001",
        "11010001", "11010001", "11010001", "11011110", "11011110", "11011110", "11101101", "11101101", "11101111", "11101111",
        "11101111", "11101111", "11111110", "11111110", "11111110", "11111110", "11111110", "11110011", "11111100", "11111100",
        "11111100", "11000000", "11000000", "00001100", "00001100", "00001100", "00001100", "00001101", "00001101", "11010000",
        "11010000", "11010001", "11010001", "11010001", "11010001", "11010001", "11011110", "11101101", "11101101", "11101101",
        "11101111", "11101111", "11101111", "11101111", "11111110", "11111110", "11111110", "11111110", "11110011", "11110011",
        "11110011", "11110011", "00111111", "00001100", "00001100", "00001100", "00001100", "00001100", "00001100", "00001101",
        "00001101", "00001101", "11010000", "11010001", "11010001", "11010001", "11010001", "11010001", "11011110", "11101101",
        "11101101", "11100010", "11100010", "11101111", "11101111", "11101111", "11101111", "11111110", "11111110", "11111110",
        "11110011", "11110011", "11110011", "11110011");
    signal q_mp : unsigned(7 downto 0) := (others => '0');
    signal w130 : unsigned(4 downto 0);
    signal w131 : unsigned(4 downto 0);
    signal w132 : unsigned(9 downto 0);
    signal n_k1 : unsigned(3 downto 0) := (others => '0');
    signal w133 : unsigned(3 downto 0);
    signal w134 : unsigned(0 downto 0);
    signal w135 : unsigned(1 downto 0);
    signal w136 : unsigned(1 downto 0);
    signal w137 : unsigned(3 downto 0);
    signal w138 : unsigned(3 downto 0);
    signal n_k1_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_k1_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_k1_d3 : unsigned(3 downto 0) := (others => '0');
    signal n_k1_d4 : unsigned(3 downto 0) := (others => '0');
    signal n_k1_d5 : unsigned(3 downto 0) := (others => '0');
    signal n_k1_d6 : unsigned(3 downto 0) := (others => '0');
    signal n_k2 : unsigned(3 downto 0) := (others => '0');
    signal w139 : unsigned(3 downto 0);
    signal n_k2_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_k2_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_k2_d3 : unsigned(3 downto 0) := (others => '0');
    signal n_k2_d4 : unsigned(3 downto 0) := (others => '0');
    signal n_k2_d5 : unsigned(3 downto 0) := (others => '0');
    signal n_k2_d6 : unsigned(3 downto 0) := (others => '0');
    signal n_j1x : unsigned(4 downto 0) := (others => '0');
    signal w140 : unsigned(4 downto 0);
    signal w141 : unsigned(4 downto 0);
    signal n_j1y : unsigned(4 downto 0) := (others => '0');
    signal w142 : unsigned(4 downto 0);
    signal w143 : unsigned(4 downto 0);
    signal n_j2x : unsigned(4 downto 0) := (others => '0');
    signal w144 : unsigned(4 downto 0);
    signal n_j2y : unsigned(4 downto 0) := (others => '0');
    signal w145 : unsigned(4 downto 0);
    signal n_x1 : unsigned(9 downto 0) := (others => '0');
    signal w146 : unsigned(1 downto 0);
    signal w147 : unsigned(9 downto 0);
    signal w148 : unsigned(10 downto 0);
    signal w149 : unsigned(9 downto 0);
    signal n_x1_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_x1_d2 : unsigned(9 downto 0) := (others => '0');
    signal n_x1_d3 : unsigned(9 downto 0) := (others => '0');
    signal n_x1_d4 : unsigned(9 downto 0) := (others => '0');
    signal n_x1_d5 : unsigned(9 downto 0) := (others => '0');
    signal n_y1 : unsigned(9 downto 0) := (others => '0');
    signal w150 : unsigned(1 downto 0);
    signal w151 : unsigned(9 downto 0);
    signal w152 : unsigned(10 downto 0);
    signal w153 : unsigned(9 downto 0);
    signal n_y1_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_y1_d2 : unsigned(9 downto 0) := (others => '0');
    signal n_y1_d3 : unsigned(9 downto 0) := (others => '0');
    signal n_y1_d4 : unsigned(9 downto 0) := (others => '0');
    signal n_y1_d5 : unsigned(9 downto 0) := (others => '0');
    signal n_x2 : unsigned(9 downto 0) := (others => '0');
    signal w154 : unsigned(1 downto 0);
    signal w155 : unsigned(9 downto 0);
    signal w156 : unsigned(10 downto 0);
    signal w157 : unsigned(9 downto 0);
    signal n_x2_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_x2_d2 : unsigned(9 downto 0) := (others => '0');
    signal n_x2_d3 : unsigned(9 downto 0) := (others => '0');
    signal n_x2_d4 : unsigned(9 downto 0) := (others => '0');
    signal n_x2_d5 : unsigned(9 downto 0) := (others => '0');
    signal n_y2 : unsigned(9 downto 0) := (others => '0');
    signal w158 : unsigned(1 downto 0);
    signal w159 : unsigned(9 downto 0);
    signal w160 : unsigned(10 downto 0);
    signal w161 : unsigned(9 downto 0);
    signal n_y2_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_y2_d2 : unsigned(9 downto 0) := (others => '0');
    signal n_y2_d3 : unsigned(9 downto 0) := (others => '0');
    signal n_y2_d4 : unsigned(9 downto 0) := (others => '0');
    signal n_y2_d5 : unsigned(9 downto 0) := (others => '0');
    signal n_x1m : unsigned(7 downto 0) := (others => '0');
    signal w162 : unsigned(7 downto 0);
    signal w163 : unsigned(0 downto 0);
    signal w164 : unsigned(7 downto 0);
    signal w165 : unsigned(0 downto 0);
    signal w166 : unsigned(0 downto 0);
    signal w167 : unsigned(0 downto 0);
    signal w168 : unsigned(7 downto 0);
    signal w169 : unsigned(7 downto 0);
    signal n_y1m : unsigned(7 downto 0) := (others => '0');
    signal w170 : unsigned(0 downto 0);
    signal w171 : unsigned(7 downto 0);
    signal w172 : unsigned(0 downto 0);
    signal w173 : unsigned(7 downto 0);
    signal w174 : unsigned(0 downto 0);
    signal w175 : unsigned(7 downto 0);
    signal w176 : unsigned(0 downto 0);
    signal w177 : unsigned(0 downto 0);
    signal w178 : unsigned(0 downto 0);
    signal w179 : unsigned(7 downto 0);
    signal w180 : unsigned(7 downto 0);
    signal w181 : unsigned(7 downto 0);
    signal n_x2m : unsigned(7 downto 0) := (others => '0');
    signal w182 : unsigned(7 downto 0);
    signal w183 : unsigned(0 downto 0);
    signal w184 : unsigned(7 downto 0);
    signal w185 : unsigned(0 downto 0);
    signal w186 : unsigned(0 downto 0);
    signal w187 : unsigned(0 downto 0);
    signal w188 : unsigned(7 downto 0);
    signal w189 : unsigned(7 downto 0);
    signal n_y2m : unsigned(7 downto 0) := (others => '0');
    signal w190 : unsigned(7 downto 0);
    signal w191 : unsigned(0 downto 0);
    signal w192 : unsigned(7 downto 0);
    signal w193 : unsigned(0 downto 0);
    signal w194 : unsigned(0 downto 0);
    signal w195 : unsigned(0 downto 0);
    signal w196 : unsigned(7 downto 0);
    signal w197 : unsigned(7 downto 0);
    signal n_x1q_0 : unsigned(12 downto 0) := (others => '0');
    signal w198 : unsigned(12 downto 0);
    signal n_x1q_1 : unsigned(7 downto 0) := (others => '0');
    signal w199 : unsigned(7 downto 0);
    signal n_y1q_0 : unsigned(12 downto 0) := (others => '0');
    signal w200 : unsigned(12 downto 0);
    signal n_y1q_1 : unsigned(7 downto 0) := (others => '0');
    signal w201 : unsigned(7 downto 0);
    signal n_x2q_0 : unsigned(12 downto 0) := (others => '0');
    signal w202 : unsigned(12 downto 0);
    signal n_x2q_1 : unsigned(7 downto 0) := (others => '0');
    signal w203 : unsigned(7 downto 0);
    signal n_y2q_0 : unsigned(12 downto 0) := (others => '0');
    signal w204 : unsigned(12 downto 0);
    signal n_y2q_1 : unsigned(7 downto 0) := (others => '0');
    signal w205 : unsigned(7 downto 0);
    signal n_fc : unsigned(1 downto 0) := (others => '0');
    signal w206 : unsigned(0 downto 0);
    signal w207 : unsigned(0 downto 0);
    signal w208 : unsigned(0 downto 0);
    signal w209 : unsigned(0 downto 0);
    signal w210 : unsigned(0 downto 0);
    signal w211 : unsigned(1 downto 0);
    signal n_fc_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_fc_d2 : unsigned(1 downto 0) := (others => '0');
    signal n_fc_d3 : unsigned(1 downto 0) := (others => '0');
    signal n_fc_d4 : unsigned(1 downto 0) := (others => '0');
    signal n_x1q : unsigned(11 downto 0) := (others => '0');
    signal w212 : unsigned(15 downto 0);
    signal w213 : unsigned(15 downto 0);
    signal w214 : unsigned(11 downto 0);
    signal n_y1q : unsigned(11 downto 0) := (others => '0');
    signal w215 : unsigned(15 downto 0);
    signal w216 : unsigned(15 downto 0);
    signal w217 : unsigned(11 downto 0);
    signal n_x2q : unsigned(11 downto 0) := (others => '0');
    signal w218 : unsigned(15 downto 0);
    signal w219 : unsigned(15 downto 0);
    signal w220 : unsigned(11 downto 0);
    signal n_y2q : unsigned(11 downto 0) := (others => '0');
    signal w221 : unsigned(15 downto 0);
    signal w222 : unsigned(15 downto 0);
    signal w223 : unsigned(11 downto 0);
    signal n_d1 : unsigned(12 downto 0) := (others => '0');
    signal w224 : unsigned(12 downto 0);
    signal n_d1_d1 : unsigned(12 downto 0) := (others => '0');
    signal n_d2 : unsigned(12 downto 0) := (others => '0');
    signal w225 : unsigned(12 downto 0);
    signal n_d2_d1 : unsigned(12 downto 0) := (others => '0');
    signal n_dd : unsigned(13 downto 0) := (others => '0');
    signal w226 : unsigned(13 downto 0);
    signal n_qx : unsigned(8 downto 0) := (others => '0');
    signal w227 : unsigned(0 downto 0);
    signal w228 : unsigned(0 downto 0);
    signal w229 : unsigned(0 downto 0);
    signal w230 : unsigned(9 downto 0);
    signal w231 : unsigned(8 downto 0);
    signal n_qx_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_qy : unsigned(8 downto 0) := (others => '0');
    signal w232 : unsigned(9 downto 0);
    signal w233 : unsigned(8 downto 0);
    signal n_qy_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_dn : unsigned(12 downto 0) := (others => '0');
    signal w234 : unsigned(12 downto 0);
    signal n_dn_d1 : unsigned(12 downto 0) := (others => '0');
    signal n_id : unsigned(3 downto 0) := (others => '0');
    signal w235 : unsigned(3 downto 0);
    signal n_cr : unsigned(1 downto 0) := (others => '0');
    signal w236 : unsigned(1 downto 0);
    signal w237 : unsigned(1 downto 0);
    signal w238 : unsigned(0 downto 0);
    signal w239 : unsigned(1 downto 0);
    signal w240 : unsigned(0 downto 0);
    signal w241 : unsigned(0 downto 0);
    signal w242 : unsigned(5 downto 0);
    signal w243 : unsigned(0 downto 0);
    signal w244 : unsigned(5 downto 0);
    signal w245 : unsigned(0 downto 0);
    signal w246 : unsigned(0 downto 0);
    signal w247 : unsigned(0 downto 0);
    signal w248 : unsigned(1 downto 0);
    signal w249 : unsigned(1 downto 0);
    signal n_cr_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_cr_d2 : unsigned(1 downto 0) := (others => '0');
    signal n_cr_d3 : unsigned(1 downto 0) := (others => '0');
    signal n_cr_d4 : unsigned(1 downto 0) := (others => '0');
    signal n_cr_d5 : unsigned(1 downto 0) := (others => '0');
    signal n_cr_d6 : unsigned(1 downto 0) := (others => '0');
    signal n_cr_d7 : unsigned(1 downto 0) := (others => '0');
    signal n_cr_d8 : unsigned(1 downto 0) := (others => '0');
    signal n_cr_d9 : unsigned(1 downto 0) := (others => '0');
    signal n_shx : unsigned(1 downto 0) := (others => '0');
    signal w250 : unsigned(1 downto 0);
    signal w251 : unsigned(1 downto 0);
    signal w252 : unsigned(1 downto 0);
    signal n_tx : unsigned(5 downto 0) := (others => '0');
    signal w253 : unsigned(3 downto 0);
    signal w254 : unsigned(0 downto 0);
    signal w255 : unsigned(3 downto 0);
    signal w256 : unsigned(5 downto 0);
    signal n_ty : unsigned(5 downto 0) := (others => '0');
    signal w257 : unsigned(5 downto 0);
    signal n_of : unsigned(2 downto 0) := (others => '0');
    signal w258 : unsigned(2 downto 0);
    signal w259 : unsigned(0 downto 0);
    signal w260 : unsigned(0 downto 0);
    signal w261 : unsigned(2 downto 0);
    signal n_of_d1 : unsigned(2 downto 0) := (others => '0');
    signal n_of_d2 : unsigned(2 downto 0) := (others => '0');
    signal n_of_d3 : unsigned(2 downto 0) := (others => '0');
    signal n_of_d4 : unsigned(2 downto 0) := (others => '0');
    signal n_of_d5 : unsigned(2 downto 0) := (others => '0');
    signal n_of_d6 : unsigned(2 downto 0) := (others => '0');
    signal n_of_d7 : unsigned(2 downto 0) := (others => '0');
    signal n_of_d8 : unsigned(2 downto 0) := (others => '0');
    signal n_ix : unsigned(8 downto 0) := (others => '0');
    signal w262 : unsigned(8 downto 0);
    signal w263 : unsigned(0 downto 0);
    signal w264 : unsigned(0 downto 0);
    signal w265 : unsigned(0 downto 0);
    signal w266 : unsigned(0 downto 0);
    signal w267 : unsigned(0 downto 0);
    signal w268 : unsigned(0 downto 0);
    signal w269 : unsigned(0 downto 0);
    signal w270 : unsigned(0 downto 0);
    signal w271 : unsigned(0 downto 0);
    signal w272 : unsigned(0 downto 0);
    signal w273 : unsigned(0 downto 0);
    signal w274 : unsigned(0 downto 0);
    signal w275 : unsigned(0 downto 0);
    signal w276 : unsigned(0 downto 0);
    signal w277 : unsigned(0 downto 0);
    signal w278 : unsigned(0 downto 0);
    signal w279 : unsigned(0 downto 0);
    signal w280 : unsigned(0 downto 0);
    signal w281 : unsigned(0 downto 0);
    signal w282 : unsigned(0 downto 0);
    signal w283 : unsigned(0 downto 0);
    signal w284 : unsigned(7 downto 0);
    signal w285 : unsigned(8 downto 0);
    signal w286 : unsigned(0 downto 0);
    signal w287 : unsigned(8 downto 0);
    signal w288 : unsigned(8 downto 0);
    signal w289 : unsigned(0 downto 0);
    signal w290 : unsigned(8 downto 0);
    signal w291 : unsigned(0 downto 0);
    signal w292 : unsigned(8 downto 0);
    signal w293 : unsigned(8 downto 0);
    signal w294 : unsigned(8 downto 0);
    signal w295 : unsigned(8 downto 0);
    signal n_ix_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_ix_d2 : unsigned(8 downto 0) := (others => '0');
    signal n_sl : unsigned(2 downto 0) := (others => '0');
    signal w296 : unsigned(2 downto 0);
    signal w297 : unsigned(0 downto 0);
    signal w298 : unsigned(0 downto 0);
    signal w299 : unsigned(0 downto 0);
    signal w300 : unsigned(0 downto 0);
    signal w301 : unsigned(0 downto 0);
    signal w302 : unsigned(0 downto 0);
    signal w303 : unsigned(0 downto 0);
    signal w304 : unsigned(0 downto 0);
    signal w305 : unsigned(2 downto 0);
    signal w306 : unsigned(2 downto 0);
    signal n_vx : unsigned(8 downto 0) := (others => '0');
    signal w307 : unsigned(7 downto 0);
    signal w308 : unsigned(8 downto 0);
    signal w309 : unsigned(0 downto 0);
    signal w310 : unsigned(0 downto 0);
    signal w311 : unsigned(0 downto 0);
    signal w312 : unsigned(8 downto 0);
    signal w313 : unsigned(8 downto 0);
    signal n_vx_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_vx_d2 : unsigned(8 downto 0) := (others => '0');
    signal n_vx_d3 : unsigned(8 downto 0) := (others => '0');
    signal n_vx_d4 : unsigned(8 downto 0) := (others => '0');
    signal n_vy : unsigned(8 downto 0) := (others => '0');
    signal w314 : unsigned(0 downto 0);
    signal w315 : unsigned(0 downto 0);
    signal w316 : unsigned(0 downto 0);
    signal w317 : unsigned(7 downto 0);
    signal w318 : unsigned(8 downto 0);
    signal w319 : unsigned(8 downto 0);
    signal w320 : unsigned(8 downto 0);
    signal w321 : unsigned(8 downto 0);
    signal n_vy_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_vy_d2 : unsigned(8 downto 0) := (others => '0');
    signal n_vy_d3 : unsigned(8 downto 0) := (others => '0');
    signal n_vy_d4 : unsigned(8 downto 0) := (others => '0');
    signal n_ft : unsigned(15 downto 0) := (others => '0');
    type t_ft is array (0 to 255) of std_logic_vector(15 downto 0);
    constant C_ft : t_ft := (
        "0100100011111101", "0100011100000000", "0100011100000000", "0100011100000001", "0100011110000001", "0100100000000001",
        "0100100010000001", "0100100100000001", "0100100110000001", "0100101000000010", "0100101100000010", "0100110000000010",
        "0100110100000010", "0100111000000010", "0100111100000010", "0101000000000011", "0101000110000010", "0101001010000011",
        "0101010000000011", "0101010110000100", "0101011110000011", "0101100100000101", "0101101110000100", "0101110110000101",
        "0110000000000110", "0110001100000110", "0110011000000111", "0110100110001001", "0110111000001001", "0111001010001100",
        "0111100010001110", "0111111110000000", "1011100000000001", "1011100011111111", "1011100001111110", "1011011101111110",
        "1011011001111110", "1011010101111110", "1011010001111101", "1011001011111101", "1011000101111110", "1011000001111100",
        "1010111001111101", "1010110011111100", "1010101011111100", "1010100011111100", "1010011011111011", "1010010001111010",
        "1010000101111010", "1001111001111001", "1001101011111001", "1001011101110111", "1001001011110110", "1000110111110100",
        "1000011111110010", "1000000010000000", "1000000010000000", "1000000010000000", "1000000010000000", "1000000010000000",
        "1000000010000000", "1000000010000001", "1000000100000001", "1000000110000001", "0000111010111100", "0010110010110100",
        "0100011010101010", "0101101110100000", "0110101110010111", "0111011100001101", "0111110110000100", "0111111111111101",
        "0111111001110110", "0111100101101110", "0111000001101001", "0110010011100011", "0101011001011110", "0100010101011000",
        "0011000101010011", "0001101011001110", "0000000111010000", "1110100111011001", "1101011001100000", "1100011001101001",
        "1011101011110000", "1011001011110111", "1010111001111110", "1010110100000100", "1010111100001010", "1011010000010000",
        "1011110000010111", "1100011110011101", "1101011000100011", "1110011110101011", "1111110100101101", "0001001110100110",
        "0010011010100001", "0011011100011010", "0100010000010011", "0100110110001111", "0101010100001001", "0101100110000100",
        "0101101110000000", "0101101111111011", "0101100101110111", "0101010011110011", "0100111001101111", "0100010111101010",
        "0011101011100110", "0010110111100010", "0001111011011101", "0000110101011011", "1111101011100001", "1110101101100111",
        "1101111011101110", "1101010111110101", "1101000001111010", "1100110100000000", "1100110100000101", "1100111110001011",
        "1101010100111111", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0010011101111111", "0010011010000000", "0010011010000000", "0010011010000001",
        "0010011100000001", "0010011110000001", "0010100000000001", "0010100010000001", "0010100100000010", "0010101000000010",
        "0010101100000010", "0010110000000010", "0010110100000010", "0010111000000011", "0010111110000011", "0011000100000100",
        "0011001100000100", "0011010100000101", "0011011110000110", "0011101010001000", "0011111010001011", "0100010000010000",
        "0100110000011011", "0101100110011011", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0011011111111101", "0011011000000000",
        "0011011000000001", "0011011010000001", "0011011100000001", "0011011110000010", "0011100010000010", "0011100110000010",
        "0011101010000010", "0011101110000010", "0011110010000011", "0011111000000011", "0011111110000100", "0100000110000011",
        "0100001100000101", "0100010110000101", "0100100000000110", "0100101100001000", "0100111100001000", "0101001100001100",
        "0101100100001111", "0110000010010111", "0110110000100111", "0111111110000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0111111111100100", "0111000111110000", "0110100111110010", "0110001011110011", "0101110001110101", "0101011011110101",
        "0101000101110111", "0100110011110110", "0100011111111000", "0100001111110111", "0011111101111000", "0011101101111001",
        "0011011111111000", "0011001111111001", "0011000001111001", "0010110011111010", "0010100111111001", "0010011001111010",
        "0010001101111010", "0010000001111010", "0001110101111011", "0001101011111010", "0001011111111011", "0001010101111011",
        "0001001011111010", "0000111111111100", "0000110111111011", "0000101101111011", "0000100011111100", "0000011011111011",
        "0000010001111100", "0000001001111100", "0111111110000000", "0111111110000000", "0111111110000000", "0111111110000000",
        "0111111110000000", "0111111110000000", "0111111110000000", "0111111110000000", "0111111110000000", "0111111110000000",
        "0111111110000000", "0111111110000000", "0111111110000000", "0111111110000000", "0111111110000000", "0111111110000000",
        "0111111110000000", "0111111110000000", "0111111110000000", "0111111110000000", "0111111110000000", "0111111110000000",
        "0111111110000000", "0111111110000000", "0111111110000000", "0111111110000000", "0111111110000000", "0111111110000000",
        "0111111110000000", "0111111110000000", "0111111110000000", "0111111110000000");
    signal q_ft : unsigned(15 downto 0) := (others => '0');
    signal w322 : unsigned(4 downto 0);
    signal w323 : unsigned(7 downto 0);
    signal n_ft_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_fm_0 : unsigned(10 downto 0) := (others => '0');
    signal w324 : unsigned(6 downto 0);
    signal w325 : unsigned(3 downto 0);
    signal w326 : unsigned(10 downto 0);
    signal n_fv : unsigned(8 downto 0) := (others => '0');
    signal w327 : unsigned(8 downto 0);
    signal w328 : unsigned(12 downto 0);
    signal w329 : unsigned(13 downto 0);
    signal w330 : unsigned(8 downto 0);
    signal n_more : unsigned(0 downto 0) := (others => '0');
    signal w331 : unsigned(0 downto 0);
    signal w332 : unsigned(0 downto 0);
    signal w333 : unsigned(8 downto 0);
    signal w334 : unsigned(0 downto 0);
    signal w335 : unsigned(0 downto 0);
    signal w336 : unsigned(0 downto 0);
    signal w337 : unsigned(0 downto 0);
    signal w338 : unsigned(0 downto 0);
    signal w339 : unsigned(0 downto 0);
    signal n_more_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_more_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_more_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_more_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_more_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_gx_0 : unsigned(12 downto 0) := (others => '0');
    signal w340 : unsigned(3 downto 0);
    signal w341 : unsigned(12 downto 0);
    signal n_gx_1 : unsigned(12 downto 0) := (others => '0');
    signal w342 : unsigned(3 downto 0);
    signal w343 : unsigned(12 downto 0);
    signal n_gx_2 : unsigned(9 downto 0) := (others => '0');
    signal w344 : unsigned(0 downto 0);
    signal w345 : unsigned(9 downto 0);
    signal n_gx_2_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_gy_0 : unsigned(12 downto 0) := (others => '0');
    signal w346 : unsigned(3 downto 0);
    signal w347 : unsigned(12 downto 0);
    signal n_gy_1 : unsigned(12 downto 0) := (others => '0');
    signal w348 : unsigned(3 downto 0);
    signal w349 : unsigned(12 downto 0);
    signal n_gy_2 : unsigned(9 downto 0) := (others => '0');
    signal w350 : unsigned(0 downto 0);
    signal w351 : unsigned(9 downto 0);
    signal n_gy_2_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_gx_s86 : unsigned(16 downto 0) := (others => '0');
    signal w352 : unsigned(16 downto 0);
    signal w353 : unsigned(16 downto 0);
    signal n_gy_s91 : unsigned(16 downto 0) := (others => '0');
    signal w354 : unsigned(16 downto 0);
    signal w355 : unsigned(16 downto 0);
    signal n_gx : unsigned(9 downto 0) := (others => '0');
    signal w356 : unsigned(17 downto 0);
    signal w357 : unsigned(17 downto 0);
    signal w358 : unsigned(9 downto 0);
    signal n_gy : unsigned(9 downto 0) := (others => '0');
    signal w359 : unsigned(17 downto 0);
    signal w360 : unsigned(17 downto 0);
    signal w361 : unsigned(9 downto 0);
    signal n_xox : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_xox_d2 : unsigned(1 downto 0) := (others => '0');
    signal n_hx : unsigned(8 downto 0) := (others => '0');
    signal w362 : unsigned(0 downto 0);
    signal w363 : unsigned(0 downto 0);
    signal w364 : unsigned(0 downto 0);
    signal w365 : unsigned(0 downto 0);
    signal w366 : unsigned(0 downto 0);
    signal w367 : unsigned(9 downto 0);
    signal w368 : unsigned(8 downto 0);
    signal n_hx_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_hy : unsigned(8 downto 0) := (others => '0');
    signal w369 : unsigned(9 downto 0);
    signal w370 : unsigned(8 downto 0);
    signal n_hy_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_xx : unsigned(11 downto 0) := (others => '0');
    signal n_xx_i : unsigned(2 downto 0) := "010";
    signal n_crh : unsigned(1 downto 0) := (others => '0');
    signal w371 : unsigned(1 downto 0);
    signal w372 : unsigned(1 downto 0);
    signal w373 : unsigned(1 downto 0);
    signal w374 : unsigned(0 downto 0);
    signal w375 : unsigned(0 downto 0);
    signal w376 : unsigned(0 downto 0);
    signal w377 : unsigned(0 downto 0);
    signal w378 : unsigned(0 downto 0);
    signal w379 : unsigned(0 downto 0);
    signal w380 : unsigned(1 downto 0);
    signal n_crh_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_crh_d2 : unsigned(1 downto 0) := (others => '0');
    signal n_crh_d3 : unsigned(1 downto 0) := (others => '0');
    signal n_crh_d4 : unsigned(1 downto 0) := (others => '0');
    signal n_crh_d5 : unsigned(1 downto 0) := (others => '0');
    signal n_crh_d6 : unsigned(1 downto 0) := (others => '0');
    signal n_crh_d7 : unsigned(1 downto 0) := (others => '0');
    signal n_crh_d8 : unsigned(1 downto 0) := (others => '0');
    signal n_ofh : unsigned(2 downto 0) := (others => '0');
    signal w381 : unsigned(0 downto 0);
    signal w382 : unsigned(0 downto 0);
    signal w383 : unsigned(0 downto 0);
    signal w384 : unsigned(2 downto 0);
    signal n_ofh_d1 : unsigned(2 downto 0) := (others => '0');
    signal n_ofh_d2 : unsigned(2 downto 0) := (others => '0');
    signal n_ofh_d3 : unsigned(2 downto 0) := (others => '0');
    signal n_ofh_d4 : unsigned(2 downto 0) := (others => '0');
    signal n_ofh_d5 : unsigned(2 downto 0) := (others => '0');
    signal n_ofh_d6 : unsigned(2 downto 0) := (others => '0');
    signal n_ofh_d7 : unsigned(2 downto 0) := (others => '0');
    signal n_ofh_d8 : unsigned(2 downto 0) := (others => '0');
    signal n_ofh_d9 : unsigned(2 downto 0) := (others => '0');
    signal n_ofh_d10 : unsigned(2 downto 0) := (others => '0');
    signal n_ofh_d11 : unsigned(2 downto 0) := (others => '0');
    signal n_ofh_d12 : unsigned(2 downto 0) := (others => '0');
    signal n_ofh_d13 : unsigned(2 downto 0) := (others => '0');
    signal n_ofh_d14 : unsigned(2 downto 0) := (others => '0');
    signal n_ofh_d15 : unsigned(2 downto 0) := (others => '0');
    signal n_ofh_d16 : unsigned(2 downto 0) := (others => '0');
    signal n_xd : unsigned(11 downto 0) := (others => '0');
    signal w385 : unsigned(10 downto 0);
    signal w386 : unsigned(11 downto 0);
    signal n_ix2 : unsigned(9 downto 0) := (others => '0');
    signal w387 : unsigned(0 downto 0);
    signal w388 : unsigned(8 downto 0);
    signal w389 : unsigned(9 downto 0);
    signal w390 : unsigned(0 downto 0);
    signal w391 : unsigned(0 downto 0);
    signal w392 : unsigned(0 downto 0);
    signal w393 : unsigned(0 downto 0);
    signal w394 : unsigned(0 downto 0);
    signal w395 : unsigned(0 downto 0);
    signal w396 : unsigned(9 downto 0);
    signal n_iy2 : unsigned(9 downto 0) := (others => '0');
    signal w397 : unsigned(0 downto 0);
    signal w398 : unsigned(8 downto 0);
    signal w399 : unsigned(9 downto 0);
    signal w400 : unsigned(0 downto 0);
    signal w401 : unsigned(0 downto 0);
    signal w402 : unsigned(0 downto 0);
    signal w403 : unsigned(9 downto 0);
    signal n_cov : unsigned(0 downto 0) := (others => '0');
    signal w404 : unsigned(0 downto 0);
    signal w405 : unsigned(1 downto 0);
    signal w406 : unsigned(0 downto 0);
    signal w407 : unsigned(0 downto 0);
    signal w408 : unsigned(0 downto 0);
    signal n_cov_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_cov_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_cov_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_cov_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_cov_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_cov_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_cov_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_cov_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_cov_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_cov_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_cov_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_cov_d12 : unsigned(0 downto 0) := (others => '0');
    signal n_cov_d13 : unsigned(0 downto 0) := (others => '0');
    signal n_cov_d14 : unsigned(0 downto 0) := (others => '0');
    signal n_cov_d15 : unsigned(0 downto 0) := (others => '0');
    signal n_cov_d16 : unsigned(0 downto 0) := (others => '0');
    signal n_fl : unsigned(0 downto 0) := (others => '0');
    signal w409 : unsigned(0 downto 0);
    signal w410 : unsigned(5 downto 0);
    signal w411 : unsigned(0 downto 0);
    signal w412 : unsigned(0 downto 0);
    signal w413 : unsigned(5 downto 0);
    signal w414 : unsigned(5 downto 0);
    signal w415 : unsigned(0 downto 0);
    signal w416 : unsigned(0 downto 0);
    signal w417 : unsigned(0 downto 0);
    signal n_fl_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_fl_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_fl_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_fl_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_fl_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_fl_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_fl_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_fl_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_fl_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_fl_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_fl_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_fl_d12 : unsigned(0 downto 0) := (others => '0');
    signal n_fl_d13 : unsigned(0 downto 0) := (others => '0');
    signal n_fl_d14 : unsigned(0 downto 0) := (others => '0');
    signal n_fl_d15 : unsigned(0 downto 0) := (others => '0');
    signal n_fl_d16 : unsigned(0 downto 0) := (others => '0');
    signal n_fl_d17 : unsigned(0 downto 0) := (others => '0');
    signal n_fl_d18 : unsigned(0 downto 0) := (others => '0');
    signal n_fl_d19 : unsigned(0 downto 0) := (others => '0');
    signal n_fl_d20 : unsigned(0 downto 0) := (others => '0');
    signal n_fl_d21 : unsigned(0 downto 0) := (others => '0');
    signal n_fl_d22 : unsigned(0 downto 0) := (others => '0');
    signal n_rx : unsigned(10 downto 0) := (others => '0');
    signal w418 : unsigned(0 downto 0);
    signal w419 : unsigned(9 downto 0);
    signal w420 : unsigned(10 downto 0);
    signal w421 : unsigned(0 downto 0);
    signal w422 : unsigned(10 downto 0);
    signal n_rx_d1 : unsigned(10 downto 0) := (others => '0');
    signal n_ry : unsigned(10 downto 0) := (others => '0');
    signal w423 : unsigned(0 downto 0);
    signal w424 : unsigned(9 downto 0);
    signal w425 : unsigned(10 downto 0);
    signal w426 : unsigned(0 downto 0);
    signal w427 : unsigned(10 downto 0);
    signal n_ry_d1 : unsigned(10 downto 0) := (others => '0');
    signal n_ry_d2 : unsigned(10 downto 0) := (others => '0');
    signal n_ry_d3 : unsigned(10 downto 0) := (others => '0');
    signal n_ry_d4 : unsigned(10 downto 0) := (others => '0');
    signal n_dxm_0 : unsigned(13 downto 0) := (others => '0');
    signal w428 : unsigned(3 downto 0);
    signal w429 : unsigned(13 downto 0);
    signal n_dxm_1 : unsigned(13 downto 0) := (others => '0');
    signal w430 : unsigned(3 downto 0);
    signal w431 : unsigned(13 downto 0);
    signal n_ym : unsigned(8 downto 0) := (others => '0');
    signal w432 : unsigned(0 downto 0);
    signal w433 : unsigned(10 downto 0);
    signal w434 : unsigned(9 downto 0);
    signal w435 : unsigned(8 downto 0);
    signal n_dxm_2 : unsigned(10 downto 0) := (others => '0');
    signal w436 : unsigned(0 downto 0);
    signal w437 : unsigned(10 downto 0);
    signal n_dxm_s108 : unsigned(17 downto 0) := (others => '0');
    signal w438 : unsigned(17 downto 0);
    signal w439 : unsigned(17 downto 0);
    signal n_eym_0 : unsigned(11 downto 0) := (others => '0');
    signal w440 : unsigned(3 downto 0);
    signal w441 : unsigned(11 downto 0);
    signal n_eym_1 : unsigned(11 downto 0) := (others => '0');
    signal w442 : unsigned(3 downto 0);
    signal w443 : unsigned(11 downto 0);
    signal n_lx_0 : unsigned(11 downto 0) := (others => '0');
    signal w444 : unsigned(8 downto 0);
    signal w445 : unsigned(3 downto 0);
    signal w446 : unsigned(11 downto 0);
    signal n_lx_1 : unsigned(9 downto 0) := (others => '0');
    signal w447 : unsigned(1 downto 0);
    signal w448 : unsigned(9 downto 0);
    signal n_ly_0 : unsigned(11 downto 0) := (others => '0');
    signal w449 : unsigned(8 downto 0);
    signal w450 : unsigned(3 downto 0);
    signal w451 : unsigned(11 downto 0);
    signal n_ly_1 : unsigned(9 downto 0) := (others => '0');
    signal w452 : unsigned(1 downto 0);
    signal w453 : unsigned(9 downto 0);
    signal n_egx : unsigned(10 downto 0) := (others => '0');
    signal w454 : unsigned(10 downto 0);
    signal n_egy : unsigned(10 downto 0) := (others => '0');
    signal w455 : unsigned(4 downto 0);
    signal w456 : unsigned(10 downto 0);
    signal n_dxm : unsigned(16 downto 0) := (others => '0');
    signal w457 : unsigned(18 downto 0);
    signal w458 : unsigned(18 downto 0);
    signal w459 : unsigned(16 downto 0);
    signal n_eym : unsigned(15 downto 0) := (others => '0');
    signal w460 : unsigned(15 downto 0);
    signal w461 : unsigned(15 downto 0);
    signal n_lx : unsigned(9 downto 0) := (others => '0');
    signal w462 : unsigned(13 downto 0);
    signal w463 : unsigned(13 downto 0);
    signal w464 : unsigned(9 downto 0);
    signal n_ly : unsigned(9 downto 0) := (others => '0');
    signal w465 : unsigned(13 downto 0);
    signal w466 : unsigned(13 downto 0);
    signal w467 : unsigned(9 downto 0);
    signal n_sgx : unsigned(3 downto 0) := (others => '0');
    signal w468 : unsigned(0 downto 0);
    signal w469 : unsigned(4 downto 0);
    signal w470 : unsigned(3 downto 0);
    signal n_sgy : unsigned(3 downto 0) := (others => '0');
    signal w471 : unsigned(0 downto 0);
    signal w472 : unsigned(4 downto 0);
    signal w473 : unsigned(3 downto 0);
    signal n_dx : unsigned(10 downto 0) := (others => '0');
    signal w474 : unsigned(13 downto 0);
    signal w475 : unsigned(0 downto 0);
    signal w476 : unsigned(10 downto 0);
    signal n_xoxx : unsigned(1 downto 0) := (others => '0');
    signal n_ey : unsigned(7 downto 0) := (others => '0');
    signal w477 : unsigned(0 downto 0);
    signal w478 : unsigned(12 downto 0);
    signal w479 : unsigned(4 downto 0);
    signal w480 : unsigned(0 downto 0);
    signal w481 : unsigned(7 downto 0);
    signal n_ls : unsigned(10 downto 0) := (others => '0');
    signal w482 : unsigned(10 downto 0);
    signal n_gq : unsigned(4 downto 0) := (others => '0');
    signal w483 : unsigned(4 downto 0);
    signal n_dxf : unsigned(11 downto 0) := (others => '0');
    signal w484 : unsigned(9 downto 0);
    signal w485 : unsigned(0 downto 0);
    signal w486 : unsigned(9 downto 0);
    signal w487 : unsigned(11 downto 0);
    signal w488 : unsigned(0 downto 0);
    signal w489 : unsigned(0 downto 0);
    signal w490 : unsigned(11 downto 0);
    signal w491 : unsigned(0 downto 0);
    signal w492 : unsigned(12 downto 0);
    signal w493 : unsigned(11 downto 0);
    signal n_al : unsigned(12 downto 0) := (others => '0');
    signal n_al_a, n_al_b, n_al_j : unsigned(4 downto 0) := (others => '0');
    signal n_al_o : std_logic := '0';
    signal n_al_0 : unsigned(12 downto 0) := (others => '0');
    signal n_dy : unsigned(8 downto 0) := (others => '0');
    signal w494 : unsigned(0 downto 0);
    signal w495 : unsigned(7 downto 0);
    signal w496 : unsigned(8 downto 0);
    signal w497 : unsigned(0 downto 0);
    signal w498 : unsigned(8 downto 0);
    signal n_dk : unsigned(5 downto 0) := (others => '0');
    signal w499 : unsigned(0 downto 0);
    signal w500 : unsigned(10 downto 0);
    signal w501 : unsigned(0 downto 0);
    signal w502 : unsigned(3 downto 0);
    signal w503 : unsigned(0 downto 0);
    signal w504 : unsigned(5 downto 0);
    signal n_dk_d1 : unsigned(5 downto 0) := (others => '0');
    signal n_dk_d2 : unsigned(5 downto 0) := (others => '0');
    signal n_dk_d3 : unsigned(5 downto 0) := (others => '0');
    signal n_dk_d4 : unsigned(5 downto 0) := (others => '0');
    signal n_dk_d5 : unsigned(5 downto 0) := (others => '0');
    signal n_dk_d6 : unsigned(5 downto 0) := (others => '0');
    signal n_dk_d7 : unsigned(5 downto 0) := (others => '0');
    signal n_dk_d8 : unsigned(5 downto 0) := (others => '0');
    signal n_dk_d9 : unsigned(5 downto 0) := (others => '0');
    signal n_dk_d10 : unsigned(5 downto 0) := (others => '0');
    signal n_gl : unsigned(3 downto 0) := (others => '0');
    signal w505 : unsigned(3 downto 0);
    signal w506 : unsigned(4 downto 0);
    signal w507 : unsigned(0 downto 0);
    signal w508 : unsigned(0 downto 0);
    signal w509 : unsigned(3 downto 0);
    signal n_c_u : unsigned(14 downto 0) := (others => '0');
    signal w510 : unsigned(13 downto 0);
    signal w511 : unsigned(13 downto 0);
    signal w512 : unsigned(14 downto 0);
    signal n_xoxxx : unsigned(1 downto 0) := (others => '0');
    signal n_xoxxx_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_xoxxx_d2 : unsigned(1 downto 0) := (others => '0');
    signal n_xoxxx_d3 : unsigned(1 downto 0) := (others => '0');
    signal n_xoxxx_d4 : unsigned(1 downto 0) := (others => '0');
    signal n_xoxxx_d5 : unsigned(1 downto 0) := (others => '0');
    signal n_c_v : unsigned(10 downto 0) := (others => '0');
    signal w513 : unsigned(10 downto 0);
    signal n_c_dc : unsigned(5 downto 0) := (others => '0');
    signal w514 : unsigned(5 downto 0);
    signal w515 : unsigned(3 downto 0);
    signal w516 : unsigned(5 downto 0);
    signal w517 : unsigned(5 downto 0);
    signal w518 : unsigned(5 downto 0);
    signal w519 : unsigned(6 downto 0);
    signal w520 : unsigned(5 downto 0);
    signal n_c_dc_d1 : unsigned(5 downto 0) := (others => '0');
    signal n_li : unsigned(3 downto 0) := (others => '0');
    signal w521 : unsigned(3 downto 0);
    signal w522 : unsigned(3 downto 0);
    signal w523 : unsigned(0 downto 0);
    signal w524 : unsigned(3 downto 0);
    signal n_li_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_li_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_li_d3 : unsigned(3 downto 0) := (others => '0');
    signal n_li_d4 : unsigned(3 downto 0) := (others => '0');
    signal n_li_d5 : unsigned(3 downto 0) := (others => '0');
    signal n_li_d6 : unsigned(3 downto 0) := (others => '0');
    signal n_li_d7 : unsigned(3 downto 0) := (others => '0');
    signal n_li_d8 : unsigned(3 downto 0) := (others => '0');
    signal n_li_d9 : unsigned(3 downto 0) := (others => '0');
    signal n_li_d10 : unsigned(3 downto 0) := (others => '0');
    signal n_li_d11 : unsigned(3 downto 0) := (others => '0');
    signal n_li_d12 : unsigned(3 downto 0) := (others => '0');
    signal n_c_d : unsigned(15 downto 0) := (others => '0');
    signal w525 : unsigned(12 downto 0);
    signal w526 : unsigned(0 downto 0);
    signal w527 : unsigned(0 downto 0);
    signal w528 : unsigned(14 downto 0);
    signal w529 : unsigned(0 downto 0);
    signal w530 : unsigned(0 downto 0);
    signal w531 : unsigned(16 downto 0);
    signal w532 : unsigned(15 downto 0);
    signal n_c_vv : unsigned(10 downto 0) := (others => '0');
    signal w533 : unsigned(9 downto 0);
    signal w534 : unsigned(1 downto 0);
    signal w535 : unsigned(0 downto 0);
    signal w536 : unsigned(0 downto 0);
    signal w537 : unsigned(3 downto 0);
    signal w538 : unsigned(2 downto 0);
    signal w539 : unsigned(0 downto 0);
    signal w540 : unsigned(2 downto 0);
    signal w541 : unsigned(0 downto 0);
    signal w542 : unsigned(11 downto 0);
    signal w543 : unsigned(10 downto 0);
    signal n_xoxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_c_r : unsigned(12 downto 0) := (others => '0');
    signal w544 : unsigned(12 downto 0);
    signal w545 : unsigned(13 downto 0);
    signal w546 : unsigned(0 downto 0);
    signal w547 : unsigned(0 downto 0);
    signal w548 : unsigned(13 downto 0);
    signal w549 : unsigned(0 downto 0);
    signal w550 : unsigned(0 downto 0);
    signal w551 : unsigned(15 downto 0);
    signal w552 : unsigned(14 downto 0);
    signal w553 : unsigned(12 downto 0);
    signal n_c_ye : unsigned(4 downto 0) := (others => '0');
    signal w554 : unsigned(9 downto 0);
    signal w555 : unsigned(5 downto 0);
    signal w556 : unsigned(4 downto 0);
    signal w557 : unsigned(0 downto 0);
    signal w558 : unsigned(5 downto 0);
    signal w559 : unsigned(4 downto 0);
    signal n_c_yo : unsigned(4 downto 0) := (others => '0');
    signal w560 : unsigned(4 downto 0);
    signal n_c_yf : unsigned(4 downto 0) := (others => '0');
    signal w561 : unsigned(3 downto 0);
    signal w562 : unsigned(0 downto 0);
    signal w563 : unsigned(3 downto 0);
    signal w564 : unsigned(0 downto 0);
    signal w565 : unsigned(4 downto 0);
    signal n_c_yf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_yf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_yf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_yf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_yf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_yf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_yf_d7 : unsigned(4 downto 0) := (others => '0');
    signal n_c_cv : unsigned(10 downto 0) := (others => '0');
    signal w566 : unsigned(10 downto 0);
    signal n_c_xe : unsigned(7 downto 0) := (others => '0');
    signal w567 : unsigned(8 downto 0);
    signal w568 : unsigned(7 downto 0);
    signal w569 : unsigned(0 downto 0);
    signal w570 : unsigned(8 downto 0);
    signal w571 : unsigned(7 downto 0);
    signal n_c_xo : unsigned(7 downto 0) := (others => '0');
    signal w572 : unsigned(7 downto 0);
    signal n_c_xf : unsigned(4 downto 0) := (others => '0');
    signal w573 : unsigned(3 downto 0);
    signal w574 : unsigned(0 downto 0);
    signal w575 : unsigned(3 downto 0);
    signal w576 : unsigned(0 downto 0);
    signal w577 : unsigned(4 downto 0);
    signal n_c_xf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_xf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_xf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_cu : unsigned(10 downto 0) := (others => '0');
    signal w578 : unsigned(9 downto 0);
    signal w579 : unsigned(0 downto 0);
    signal w580 : unsigned(0 downto 0);
    signal w581 : unsigned(0 downto 0);
    signal w582 : unsigned(0 downto 0);
    signal w583 : unsigned(3 downto 0);
    signal w584 : unsigned(10 downto 0);
    signal n_c_ze : unsigned(3 downto 0) := (others => '0');
    signal w585 : unsigned(3 downto 0);
    signal w586 : unsigned(0 downto 0);
    signal w587 : unsigned(4 downto 0);
    signal w588 : unsigned(3 downto 0);
    signal n_c_zo : unsigned(3 downto 0) := (others => '0');
    signal w589 : unsigned(3 downto 0);
    signal w590 : unsigned(0 downto 0);
    signal w591 : unsigned(4 downto 0);
    signal w592 : unsigned(3 downto 0);
    signal n_c_cw : unsigned(10 downto 0) := (others => '0');
    signal w593 : unsigned(9 downto 0);
    signal w594 : unsigned(1 downto 0);
    signal w595 : unsigned(0 downto 0);
    signal w596 : unsigned(3 downto 0);
    signal w597 : unsigned(2 downto 0);
    signal w598 : unsigned(11 downto 0);
    signal w599 : unsigned(10 downto 0);
    signal n_c_pe : unsigned(4 downto 0) := (others => '0');
    signal w600 : unsigned(5 downto 0);
    signal w601 : unsigned(4 downto 0);
    signal w602 : unsigned(0 downto 0);
    signal w603 : unsigned(5 downto 0);
    signal w604 : unsigned(4 downto 0);
    signal n_c_po : unsigned(4 downto 0) := (others => '0');
    signal w605 : unsigned(4 downto 0);
    signal n_c_pf : unsigned(4 downto 0) := (others => '0');
    signal w606 : unsigned(3 downto 0);
    signal w607 : unsigned(0 downto 0);
    signal w608 : unsigned(3 downto 0);
    signal w609 : unsigned(0 downto 0);
    signal w610 : unsigned(4 downto 0);
    signal n_c_pf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qe : unsigned(3 downto 0) := (others => '0');
    signal w611 : unsigned(8 downto 0);
    signal w612 : unsigned(4 downto 0);
    signal w613 : unsigned(3 downto 0);
    signal w614 : unsigned(0 downto 0);
    signal w615 : unsigned(4 downto 0);
    signal w616 : unsigned(3 downto 0);
    signal n_c_qo : unsigned(3 downto 0) := (others => '0');
    signal w617 : unsigned(3 downto 0);
    signal n_c_qf : unsigned(4 downto 0) := (others => '0');
    signal w618 : unsigned(3 downto 0);
    signal w619 : unsigned(0 downto 0);
    signal w620 : unsigned(3 downto 0);
    signal w621 : unsigned(0 downto 0);
    signal w622 : unsigned(4 downto 0);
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
    signal w623 : unsigned(4 downto 0);
    signal n_l_yd1 : unsigned(4 downto 0) := (others => '0');
    signal w624 : unsigned(4 downto 0);
    signal n_sc00 : unsigned(3 downto 0) := (others => '0');
    signal w625 : unsigned(0 downto 0);
    signal n_sc00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc01 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc11 : unsigned(3 downto 0) := (others => '0');
    signal n_l_ym0 : unsigned(8 downto 0) := (others => '0');
    signal w626 : unsigned(9 downto 0);
    signal w627 : unsigned(8 downto 0);
    signal n_l_ym1 : unsigned(8 downto 0) := (others => '0');
    signal w628 : unsigned(9 downto 0);
    signal w629 : unsigned(8 downto 0);
    signal n_l_cd0 : unsigned(4 downto 0) := (others => '0');
    signal w630 : unsigned(4 downto 0);
    signal n_l_cd1 : unsigned(4 downto 0) := (others => '0');
    signal w631 : unsigned(4 downto 0);
    signal n_l_yh0 : unsigned(7 downto 0) := (others => '0');
    signal w632 : unsigned(7 downto 0);
    signal w633 : unsigned(9 downto 0);
    signal w634 : unsigned(7 downto 0);
    signal n_l_yh0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh1 : unsigned(7 downto 0) := (others => '0');
    signal w635 : unsigned(7 downto 0);
    signal w636 : unsigned(9 downto 0);
    signal w637 : unsigned(7 downto 0);
    signal n_l_cm0 : unsigned(8 downto 0) := (others => '0');
    signal w638 : unsigned(9 downto 0);
    signal w639 : unsigned(8 downto 0);
    signal n_l_cm1 : unsigned(8 downto 0) := (others => '0');
    signal w640 : unsigned(9 downto 0);
    signal w641 : unsigned(8 downto 0);
    signal n_hh : unsigned(6 downto 0) := (others => '0');
    signal w642 : unsigned(3 downto 0);
    signal w643 : unsigned(4 downto 0);
    signal w644 : unsigned(3 downto 0);
    signal w645 : unsigned(2 downto 0);
    signal w646 : unsigned(6 downto 0);
    signal n_xoxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_l_ye : unsigned(8 downto 0) := (others => '0');
    signal w647 : unsigned(8 downto 0);
    signal n_l_ch0 : unsigned(7 downto 0) := (others => '0');
    signal w648 : unsigned(7 downto 0);
    signal w649 : unsigned(9 downto 0);
    signal w650 : unsigned(7 downto 0);
    signal n_l_ch0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch1 : unsigned(7 downto 0) := (others => '0');
    signal w651 : unsigned(7 downto 0);
    signal w652 : unsigned(9 downto 0);
    signal w653 : unsigned(7 downto 0);
    signal n_h4 : unsigned(6 downto 0) := (others => '0');
    signal w654 : unsigned(0 downto 0);
    signal w655 : unsigned(0 downto 0);
    signal w656 : unsigned(2 downto 0);
    signal w657 : unsigned(7 downto 0);
    signal w658 : unsigned(6 downto 0);
    signal n_yt : unsigned(4 downto 0) := (others => '0');
    signal w659 : unsigned(4 downto 0);
    signal w660 : unsigned(4 downto 0);
    signal w661 : unsigned(4 downto 0);
    signal w662 : unsigned(0 downto 0);
    signal w663 : unsigned(0 downto 0);
    signal w664 : unsigned(0 downto 0);
    signal w665 : unsigned(0 downto 0);
    signal w666 : unsigned(0 downto 0);
    signal w667 : unsigned(0 downto 0);
    signal w668 : unsigned(4 downto 0);
    signal w669 : unsigned(4 downto 0);
    signal n_xoxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_xoxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_l_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w670 : unsigned(2 downto 0);
    signal w671 : unsigned(11 downto 0);
    signal n_l_yg_1 : unsigned(10 downto 0) := (others => '0');
    signal w672 : unsigned(1 downto 0);
    signal w673 : unsigned(10 downto 0);
    signal n_l_ce : unsigned(8 downto 0) := (others => '0');
    signal w674 : unsigned(8 downto 0);
    signal n_ct : unsigned(4 downto 0) := (others => '0');
    signal w675 : unsigned(0 downto 0);
    signal w676 : unsigned(3 downto 0);
    signal w677 : unsigned(4 downto 0);
    signal w678 : unsigned(4 downto 0);
    signal w679 : unsigned(0 downto 0);
    signal w680 : unsigned(0 downto 0);
    signal w681 : unsigned(0 downto 0);
    signal w682 : unsigned(2 downto 0);
    signal w683 : unsigned(0 downto 0);
    signal w684 : unsigned(1 downto 0);
    signal w685 : unsigned(2 downto 0);
    signal w686 : unsigned(0 downto 0);
    signal w687 : unsigned(2 downto 0);
    signal w688 : unsigned(4 downto 0);
    signal n_ct_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_ct_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_ct_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_ct_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_gn_0 : unsigned(9 downto 0) := (others => '0');
    signal w689 : unsigned(1 downto 0);
    signal w690 : unsigned(0 downto 0);
    signal w691 : unsigned(0 downto 0);
    signal w692 : unsigned(0 downto 0);
    signal w693 : unsigned(0 downto 0);
    signal w694 : unsigned(5 downto 0);
    signal w695 : unsigned(5 downto 0);
    signal w696 : unsigned(5 downto 0);
    signal w697 : unsigned(3 downto 0);
    signal w698 : unsigned(9 downto 0);
    signal n_gn_1 : unsigned(5 downto 0) := (others => '0');
    signal w699 : unsigned(0 downto 0);
    signal w700 : unsigned(5 downto 0);
    signal n_l_yg : unsigned(8 downto 0) := (others => '0');
    signal w701 : unsigned(13 downto 0);
    signal w702 : unsigned(13 downto 0);
    signal w703 : unsigned(8 downto 0);
    signal n_l_cg_0 : unsigned(11 downto 0) := (others => '0');
    signal w704 : unsigned(2 downto 0);
    signal w705 : unsigned(11 downto 0);
    signal n_l_cg_1 : unsigned(10 downto 0) := (others => '0');
    signal w706 : unsigned(1 downto 0);
    signal w707 : unsigned(10 downto 0);
    signal n_gn : unsigned(5 downto 0) := (others => '0');
    signal w708 : unsigned(9 downto 0);
    signal w709 : unsigned(10 downto 0);
    signal w710 : unsigned(5 downto 0);
    signal n_l_y : unsigned(7 downto 0) := (others => '0');
    signal w711 : unsigned(9 downto 0);
    signal w712 : unsigned(7 downto 0);
    signal n_l_y_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_cg : unsigned(8 downto 0) := (others => '0');
    signal w713 : unsigned(13 downto 0);
    signal w714 : unsigned(13 downto 0);
    signal w715 : unsigned(8 downto 0);
    signal n_gm : unsigned(5 downto 0) := (others => '0');
    signal w716 : unsigned(0 downto 0);
    signal w717 : unsigned(5 downto 0);
    signal n_gm_d1 : unsigned(5 downto 0) := (others => '0');
    signal n_gm_d2 : unsigned(5 downto 0) := (others => '0');
    signal n_l_c : unsigned(7 downto 0) := (others => '0');
    signal w718 : unsigned(9 downto 0);
    signal w719 : unsigned(7 downto 0);
    signal n_sl2_0 : unsigned(7 downto 0) := (others => '0');
    signal w720 : unsigned(7 downto 0);
    signal n_fr : unsigned(8 downto 0) := (others => '0');
    signal w721 : unsigned(8 downto 0);
    signal w722 : unsigned(0 downto 0);
    signal w723 : unsigned(8 downto 0);
    signal n_sh_y_0 : unsigned(11 downto 0) := (others => '0');
    signal w724 : unsigned(3 downto 0);
    signal w725 : unsigned(11 downto 0);
    signal n_sh_y_1 : unsigned(9 downto 0) := (others => '0');
    signal w726 : unsigned(1 downto 0);
    signal w727 : unsigned(9 downto 0);
    signal n_sm : unsigned(7 downto 0) := (others => '0');
    signal w728 : unsigned(6 downto 0);
    signal w729 : unsigned(0 downto 0);
    signal w730 : unsigned(5 downto 0);
    signal w731 : unsigned(6 downto 0);
    signal w732 : unsigned(7 downto 0);
    signal n_k1f : unsigned(7 downto 0) := (others => '0');
    signal w733 : unsigned(7 downto 0);
    signal w734 : unsigned(8 downto 0);
    signal w735 : unsigned(0 downto 0);
    signal w736 : unsigned(7 downto 0);
    signal n_sh_y : unsigned(7 downto 0) := (others => '0');
    signal w737 : unsigned(13 downto 0);
    signal w738 : unsigned(13 downto 0);
    signal w739 : unsigned(7 downto 0);
    signal n_ys : unsigned(7 downto 0) := (others => '0');
    signal w740 : unsigned(0 downto 0);
    signal w741 : unsigned(8 downto 0);
    signal w742 : unsigned(0 downto 0);
    signal w743 : unsigned(0 downto 0);
    signal w744 : unsigned(7 downto 0);
    signal n_ys_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_ys_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_ys_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_ys_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_ys_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_tc_0 : unsigned(8 downto 0) := (others => '0');
    signal w745 : unsigned(0 downto 0);
    signal w746 : unsigned(0 downto 0);
    signal w747 : unsigned(3 downto 0);
    signal w748 : unsigned(4 downto 0);
    signal w749 : unsigned(3 downto 0);
    signal w750 : unsigned(8 downto 0);
    signal n_tc_1 : unsigned(5 downto 0) := (others => '0');
    signal w751 : unsigned(0 downto 0);
    signal w752 : unsigned(5 downto 0);
    signal n_sh_c_0 : unsigned(10 downto 0) := (others => '0');
    signal w753 : unsigned(6 downto 0);
    signal w754 : unsigned(3 downto 0);
    signal w755 : unsigned(10 downto 0);
    signal n_sh_c_0_d1 : unsigned(10 downto 0) := (others => '0');
    signal n_tc : unsigned(9 downto 0) := (others => '0');
    signal w756 : unsigned(9 downto 0);
    signal w757 : unsigned(9 downto 0);
    signal n_ks : unsigned(7 downto 0) := (others => '0');
    signal w758 : unsigned(6 downto 0);
    signal w759 : unsigned(8 downto 0);
    signal w760 : unsigned(9 downto 0);
    signal w761 : unsigned(0 downto 0);
    signal w762 : unsigned(7 downto 0);
    signal n_ks_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_ks_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_ks_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_ks_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_z_a : unsigned(8 downto 0) := (others => '0');
    signal w763 : unsigned(8 downto 0);
    signal n_z_ca : unsigned(8 downto 0) := (others => '0');
    signal w764 : unsigned(8 downto 0);
    signal n_z_s : unsigned(9 downto 0) := (others => '0');
    signal w765 : unsigned(8 downto 0);
    signal w766 : unsigned(9 downto 0);
    signal n_z_c : unsigned(7 downto 0) := (others => '0');
    signal w767 : unsigned(8 downto 0);
    signal w768 : unsigned(9 downto 0);
    signal w769 : unsigned(7 downto 0);
    signal n_z_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_3 : unsigned(11 downto 0) := (others => '0');
    signal w770 : unsigned(10 downto 0);
    signal w771 : unsigned(11 downto 0);
    signal n_z_0 : unsigned(8 downto 0) := (others => '0');
    signal w772 : unsigned(8 downto 0);
    signal n_xoxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_oy : unsigned(9 downto 0) := (others => '0');
    signal w773 : unsigned(12 downto 0);
    signal w774 : unsigned(12 downto 0);
    signal w775 : unsigned(9 downto 0);
    signal w776 : unsigned(12 downto 0);
    signal w777 : unsigned(9 downto 0);
    signal w778 : unsigned(0 downto 0);
    signal w779 : unsigned(6 downto 0);
    signal w780 : unsigned(9 downto 0);
    signal n_ou : unsigned(9 downto 0) := (others => '0');
    signal w781 : unsigned(0 downto 0);
    signal w782 : unsigned(7 downto 0);
    signal w783 : unsigned(0 downto 0);
    signal w784 : unsigned(0 downto 0);
    signal w785 : unsigned(6 downto 0);
    signal w786 : unsigned(0 downto 0);
    signal w787 : unsigned(0 downto 0);
    signal w788 : unsigned(9 downto 0);
    signal w789 : unsigned(9 downto 0);
    signal w790 : unsigned(9 downto 0);
    signal n_ov : unsigned(9 downto 0) := (others => '0');
    signal w791 : unsigned(7 downto 0);
    signal w792 : unsigned(0 downto 0);
    signal w793 : unsigned(0 downto 0);
    signal w794 : unsigned(6 downto 0);
    signal w795 : unsigned(0 downto 0);
    signal w796 : unsigned(0 downto 0);
    signal w797 : unsigned(9 downto 0);
    signal w798 : unsigned(9 downto 0);
    signal w799 : unsigned(9 downto 0);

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
    o_mo <= c_ow and c_ir(4) and c_ir(0);
    o_pa_0 <= c_ow and c_ir(3) and c_ir(2);
    o_pa_s <= c_ow and c_ir(4) and c_ir(1);
    o_pb_0 <= c_ow and c_ir(5) and c_ir(0);
    o_pb_s <= c_ow and c_ir(4) and c_ir(2);
    o_pc_0 <= c_ow and c_ir(5) and c_ir(1);
    o_pc_s <= c_ow and c_ir(6) and c_ir(0);
    o_pd_0 <= c_ow and c_ir(4) and c_ir(3);
    o_pd_s <= c_ow and c_ir(5) and c_ir(2);
    o_dl <= c_ow and c_ir(6) and c_ir(1);
    o_wax <= c_ow and c_ir(7) and c_ir(0);
    o_way <= c_ow and c_ir(5) and c_ir(3);
    o_lm <= c_ow and c_ir(6) and c_ir(2);
    o_vb <= c_ow and c_ir(7) and c_ir(1);
    o_bl <= c_ow and c_ir(8) and c_ir(0);
    o_vc <= c_ow and c_ir(5) and c_ir(4);
    o_cx <= c_ow and c_ir(6) and c_ir(3);
    o_cy <= c_ow and c_ir(7) and c_ir(2);
    o_hxx <= c_ow and c_ir(8) and c_ir(1);
    o_hb <= c_ow and c_ir(6) and c_ir(4);
    o_kl <= c_ow and c_ir(7) and c_ir(3);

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

    s_s7(0) <= registers_in(6)(0) when rising_edge(clk);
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
    w66 <= f_zx(n_s_y_d3, 10) + f_sx(n_x_ty, 10);
    w67 <= w66(7 downto 0);
    w68 <= f_sx(n_s_c_d3, 9) + n_x_tc;
    w69 <= w68(7 downto 0);
    w70 <= n_pd(19 downto 10);
    w71 <= p_mo(7 downto 7);
    w72 <= s_s7 or w71;
    w73 <= p_mo(4 downto 4);
    w74 <= w72 or w73;
    w75 <= n_xo(0 downto 0);
    w76 <= w74 and w75;
    w77 <= n_pb(19 downto 10);
    w78 <= w70 when w76(0) = '1' else w77;
    w79 <= n_b1(6 downto 0);
    w80 <= n_b1(7 downto 7);
    w81 <= not w80;
    w82 <= w79 xor (6 downto 0 => w81(0));
    w83 <= f_sqr(n_wm, 0, 3, 12);
    w84 <= f_sqr(n_wm, 4, 6, 6);
    w85 <= n_pc(19 downto 10);
    w86 <= n_xo_d3(0 downto 0);
    w87 <= w74 and w86;
    w88 <= n_pa(19 downto 10);
    w89 <= w85 when w87(0) = '1' else w88;
    w90 <= n_wq_1 & "00000000";
    w91 <= f_zx(n_wq_0, 14) + w90;
    w92 <= n_a1(9 downto 8);
    w93 <= n_b1_d3(7 downto 0);
    w94 <= p_mo(3 downto 3);
    w95 <= n_a1(8 downto 8);
    w96 <= n_b1_d3(8 downto 8);
    w97 <= w95 xor w96;
    w98 <= not w97;
    w99 <= w94 and w98;
    w100 <= n_a1(7 downto 0);
    w101 <= w93 when w99(0) = '1' else w100;
    w102 <= w92 & w101;
    w103 <= n_b1_d3(9 downto 8);
    w104 <= n_a1(7 downto 0);
    w105 <= n_b1_d3(7 downto 0);
    w106 <= w104 when w99(0) = '1' else w105;
    w107 <= w103 & w106;
    w108 <= "10000000";
    w109 <= n_wq(13 downto 7);
    w110 <= w108 - f_zx(w109, 8);
    w111 <= f_zx(w110, 10);
    w112 <= n_b1_d3(8 downto 8);
    w113 <= w111 xor (9 downto 0 => w112(0));
    w114 <= n_b1_d3(8 downto 8);
    w115 <= w73 and w114;
    w116 <= "0";
    w117 <= n_a2(6 downto 0);
    w118 <= w116 & w116 & w117 & w116;
    w119 <= n_b2(8 downto 8);
    w120 <= p_mo(5 downto 5);
    w121 <= w119 and w120;
    w122 <= "0";
    w123 <= f_zx(w122, 7);
    w124 <= w116 & w116 & w121 & w123;
    w125 <= n_wv when w73(0) = '1' else w124;
    w126 <= w118 when w94(0) = '1' else w125;
    w127 <= (f_zx(n_a2_d1, 11) & "1") + (f_zx(n_wa, 11) & n_ws_d1);
    w128 <= w127(11 downto 1);
    w129 <= w128(9 downto 0);
    w130 <= n_b2_d2(9 downto 5);
    w131 <= n_a3(9 downto 5);
    w132 <= w130 & w131;
    w133 <= n_mp(7 downto 4);
    w134 <= p_mo(0 downto 0);
    w135 <= n_b2_d4(9 downto 8);
    w136 <= n_a3_d2(9 downto 8);
    w137 <= w135 & w136;
    w138 <= w133 when w134(0) = '1' else w137;
    w139 <= n_mp(3 downto 0);
    w140 <= w134 & w138;
    with w140 select w141 <= "10000" when "00000", "10000" when "00001", "10000" when "00010", "10000" when "00011", "10000" when "00100", "10000" when "00101", "10000" when "00110", "10000" when "00111", "10000" when "01000", "10000" when "01001", "10000" when "01010", "10000" when "01011", "10000" when "01100", "10000" when "01101", "10000" when "01110", "10000" when "01111", "11011" when "10000", "01111" when "10001", "10110" when "10010", "10111" when "10011", "01100" when "10100", "10011" when "10101", "10110" when "10110", "01100" when "10111", "11001" when "11000", "01111" when "11001", "01100" when "11010", "11010" when "11011", "10011" when "11100", "10011" when "11101", "11000" when "11110", "01010" when "11111", (others => '0') when others;
    w142 <= w134 & w138;
    with w142 select w143 <= "10000" when "00000", "10000" when "00001", "10000" when "00010", "10000" when "00011", "10000" when "00100", "10000" when "00101", "10000" when "00110", "10000" when "00111", "10000" when "01000", "10000" when "01001", "10000" when "01010", "10000" when "01011", "10000" when "01100", "10000" when "01101", "10000" when "01110", "10000" when "01111", "00101" when "10000", "01110" when "10001", "10101" when "10010", "10011" when "10011", "01011" when "10100", "01111" when "10101", "11010" when "10110", "01101" when "10111", "00011" when "11000", "00011" when "11001", "11001" when "11010", "10100" when "11011", "01000" when "11100", "11000" when "11101", "11100" when "11110", "10111" when "11111", (others => '0') when others;
    with w139 select w144 <= "11011" when "0000", "01111" when "0001", "10110" when "0010", "10111" when "0011", "01100" when "0100", "10011" when "0101", "10110" when "0110", "01100" when "0111", "11001" when "1000", "01111" when "1001", "01100" when "1010", "11010" when "1011", "10011" when "1100", "10011" when "1101", "11000" when "1110", "01010" when "1111", (others => '0') when others;
    with w139 select w145 <= "00101" when "0000", "01110" when "0001", "10101" when "0010", "10011" when "0011", "01011" when "0100", "01111" when "0101", "11010" when "0110", "01101" when "0111", "00011" when "1000", "00011" when "1001", "11001" when "1010", "10100" when "1011", "01000" when "1100", "11000" when "1101", "11100" when "1110", "10111" when "1111", (others => '0') when others;
    w146 <= n_k1(1 downto 0);
    w147 <= w146 & n_j1x & w116 & w116 & w116;
    w148 <= f_zx(w147, 11) - f_zx(n_a3_d3, 11);
    w149 <= w148(9 downto 0);
    w150 <= n_k1(3 downto 2);
    w151 <= w150 & n_j1y & w116 & w116 & w116;
    w152 <= f_zx(w151, 11) - f_zx(n_b2_d5, 11);
    w153 <= w152(9 downto 0);
    w154 <= n_k2(1 downto 0);
    w155 <= w154 & n_j2x & w116 & w116 & w116;
    w156 <= f_zx(w155, 11) - f_zx(n_a3_d3, 11);
    w157 <= w156(9 downto 0);
    w158 <= n_k2(3 downto 2);
    w159 <= w158 & n_j2y & w116 & w116 & w116;
    w160 <= f_zx(w159, 11) - f_zx(n_b2_d5, 11);
    w161 <= w160(9 downto 0);
    w162 <= n_x1(7 downto 0);
    w163 <= n_x1(9 downto 9);
    w164 <= w162 xor (7 downto 0 => w163(0));
    w165 <= n_x1(8 downto 8);
    w166 <= n_x1(9 downto 9);
    w167 <= w165 xor w166;
    w168 <= w167 & w167 & w167 & w167 & w167 & w167 & w167 & w167;
    w169 <= w164 or w168;
    w170 <= "0";
    w171 <= f_zx(w170, 8);
    w172 <= p_mo(6 downto 6);
    w173 <= n_y1(7 downto 0);
    w174 <= n_y1(9 downto 9);
    w175 <= w173 xor (7 downto 0 => w174(0));
    w176 <= n_y1(8 downto 8);
    w177 <= n_y1(9 downto 9);
    w178 <= w176 xor w177;
    w179 <= w178 & w178 & w178 & w178 & w178 & w178 & w178 & w178;
    w180 <= w175 or w179;
    w181 <= w171 when w172(0) = '1' else w180;
    w182 <= n_x2(7 downto 0);
    w183 <= n_x2(9 downto 9);
    w184 <= w182 xor (7 downto 0 => w183(0));
    w185 <= n_x2(8 downto 8);
    w186 <= n_x2(9 downto 9);
    w187 <= w185 xor w186;
    w188 <= w187 & w187 & w187 & w187 & w187 & w187 & w187 & w187;
    w189 <= w184 or w188;
    w190 <= n_y2(7 downto 0);
    w191 <= n_y2(9 downto 9);
    w192 <= w190 xor (7 downto 0 => w191(0));
    w193 <= n_y2(8 downto 8);
    w194 <= n_y2(9 downto 9);
    w195 <= w193 xor w194;
    w196 <= w195 & w195 & w195 & w195 & w195 & w195 & w195 & w195;
    w197 <= w192 or w196;
    w198 <= f_sqr(n_x1m, 0, 3, 13);
    w199 <= f_sqr(n_x1m, 4, 7, 8);
    w200 <= f_sqr(n_y1m, 0, 3, 13);
    w201 <= f_sqr(n_y1m, 4, 7, 8);
    w202 <= f_sqr(n_x2m, 0, 3, 13);
    w203 <= f_sqr(n_x2m, 4, 7, 8);
    w204 <= f_sqr(n_y2m, 0, 3, 13);
    w205 <= f_sqr(n_y2m, 4, 7, 8);
    w206 <= "1" when n_y1m < n_x1m else "0";
    w207 <= not w206;
    w208 <= n_x1_d1(9 downto 9);
    w209 <= n_y1_d1(9 downto 9);
    w210 <= w208 when w206(0) = '1' else w209;
    w211 <= w207 & w210;
    w212 <= n_x1q_1 & "00000000";
    w213 <= f_zx(n_x1q_0, 16) + w212;
    w214 <= w213(15 downto 4);
    w215 <= n_y1q_1 & "00000000";
    w216 <= f_zx(n_y1q_0, 16) + w215;
    w217 <= w216(15 downto 4);
    w218 <= n_x2q_1 & "00000000";
    w219 <= f_zx(n_x2q_0, 16) + w218;
    w220 <= w219(15 downto 4);
    w221 <= n_y2q_1 & "00000000";
    w222 <= f_zx(n_y2q_0, 16) + w221;
    w223 <= w222(15 downto 4);
    w224 <= f_zx(n_x1q, 13) + f_zx(n_y1q, 13);
    w225 <= f_zx(n_x2q, 13) + f_zx(n_y2q, 13);
    w226 <= f_zx(n_d1, 14) - f_zx(n_d2, 14);
    w227 <= n_dd(13 downto 13);
    w228 <= not w227;
    w229 <= w134 and w228;
    w230 <= n_x2_d5 when w229(0) = '1' else n_x1_d5;
    w231 <= w230(8 downto 0);
    w232 <= n_y2_d5 when w229(0) = '1' else n_y1_d5;
    w233 <= w232(8 downto 0);
    w234 <= n_d2_d1 when w229(0) = '1' else n_d1_d1;
    w235 <= n_k2_d6 when w229(0) = '1' else n_k1_d6;
    w236 <= n_dd(6 downto 5);
    w237 <= not w236;
    w238 <= n_dd(13 downto 13);
    w239 <= w237 xor (1 downto 0 => w238(0));
    w240 <= p_mo(1 downto 1);
    w241 <= w134 and w240;
    w242 <= n_dd(12 downto 7);
    w243 <= n_dd(13 downto 13);
    w244 <= w242 xor (5 downto 0 => w243(0));
    w245 <= "0";
    w246 <= "1" when w244 = f_zx(w245, 6) else "0";
    w247 <= w241 and w246;
    w248 <= w247 & w247;
    w249 <= w239 and w248;
    with n_id select w250 <= "11" when "0000", "01" when "0001", "01" when "0010", "01" when "0011", "01" when "0100", "11" when "0101", "10" when "0110", "10" when "0111", "10" when "1000", "11" when "1001", "01" when "1010", "10" when "1011", "01" when "1100", "11" when "1101", "10" when "1110", "11" when "1111", (others => '0') when others;
    w251 <= p_mo(13 downto 12);
    w252 <= w250 when w71(0) = '1' else w251;
    w253 <= w116 & w116 & n_fc_d4;
    w254 <= p_mo(2 downto 2);
    w255 <= w253 when w254(0) = '1' else n_id;
    with w255 select w256 <= "011011" when "0000", "100101" when "0001", "000000" when "0010", "000000" when "0011", "101101" when "0100", "101010" when "0101", "011101" when "0110", "100100" when "0111", "010001" when "1000", "000101" when "1001", "010100" when "1010", "100111" when "1011", "110000" when "1100", "110110" when "1101", "010100" when "1110", "011101" when "1111", (others => '0') when others;
    with w255 select w257 <= "000000" when "0000", "000000" when "0001", "011011" when "0010", "100101" when "0011", "100001" when "0100", "011101" when "0101", "100100" when "0110", "110011" when "0111", "011010" when "1000", "101101" when "1001", "001000" when "1010", "010001" when "1011", "101010" when "1100", "010111" when "1101", "101101" when "1110", "011101" when "1111", (others => '0') when others;
    with n_id select w258 <= "011" when "0000", "000" when "0001", "100" when "0010", "001" when "0011", "101" when "0100", "010" when "0101", "001" when "0110", "011" when "0111", "000" when "1000", "100" when "1001", "101" when "1010", "010" when "1011", "010" when "1100", "001" when "1101", "011" when "1110", "101" when "1111", (others => '0') when others;
    w259 <= p_mo(8 downto 8);
    w260 <= "0";
    w261 <= w258 when w259(0) = '1' else f_zx(w260, 3);
    w262 <= "111111111";
    w263 <= n_dn_d1(12 downto 12);
    w264 <= n_shx(0 downto 0);
    w265 <= n_shx(1 downto 1);
    w266 <= w264 or w265;
    w267 <= n_dn_d1(11 downto 11);
    w268 <= n_dn_d1(10 downto 10);
    w269 <= w267 or w268;
    w270 <= w266 and w269;
    w271 <= w263 or w270;
    w272 <= n_shx(1 downto 1);
    w273 <= n_dn_d1(9 downto 9);
    w274 <= w272 and w273;
    w275 <= not w120;
    w276 <= w274 and w275;
    w277 <= w271 or w276;
    w278 <= n_shx(1 downto 1);
    w279 <= n_shx(0 downto 0);
    w280 <= w278 and w279;
    w281 <= n_dn_d1(8 downto 8);
    w282 <= w280 and w281;
    w283 <= w277 or w282;
    w284 <= n_dn_d1(7 downto 0);
    w285 <= w284 & w116;
    w286 <= n_shx(0 downto 0);
    w287 <= n_dn_d1(8 downto 0);
    w288 <= w285 when w286(0) = '1' else w287;
    w289 <= n_shx(1 downto 1);
    w290 <= n_dn_d1(9 downto 1);
    w291 <= n_shx(0 downto 0);
    w292 <= n_dn_d1(11 downto 3);
    w293 <= w290 when w291(0) = '1' else w292;
    w294 <= w288 when w289(0) = '1' else w293;
    w295 <= w262 when w283(0) = '1' else w294;
    w296 <= p_mo(11 downto 9);
    w297 <= n_dn_d1(9 downto 9);
    w298 <= w120 and w297;
    w299 <= n_shx(1 downto 1);
    w300 <= w71 and w299;
    w301 <= n_shx(0 downto 0);
    w302 <= not w301;
    w303 <= w300 and w302;
    w304 <= w298 or w303;
    w305 <= w116 & w116 & w304;
    w306 <= w296 or w305;
    w307 <= n_qx_d1(7 downto 0);
    w308 <= w307 & "0";
    w309 <= n_shx(1 downto 1);
    w310 <= n_shx(0 downto 0);
    w311 <= w309 and w310;
    w312 <= w308 when w311(0) = '1' else n_qx_d1;
    w313 <= f_sx(n_tx, 9) when w240(0) = '1' else w312;
    w314 <= "0";
    w315 <= not w94;
    w316 <= w172 and w315;
    w317 <= n_qy_d1(7 downto 0);
    w318 <= w317 & "0";
    w319 <= w318 when w311(0) = '1' else n_qy_d1;
    w320 <= f_zx(w314, 9) when w316(0) = '1' else w319;
    w321 <= f_sx(n_ty, 9) when w240(0) = '1' else w320;
    w322 <= n_ix(8 downto 4);
    w323 <= n_sl & w322;
    w324 <= n_ft(6 downto 0);
    w325 <= n_ix_d2(3 downto 0);
    w326 <= f_row(w324, '1', w325, '0', 11);
    w327 <= n_ft_d1(15 downto 7);
    w328 <= w327 & "0000";
    w329 <= f_sx(w328, 14) + f_sx(n_fm_0, 14);
    w330 <= w329(13 downto 5);
    w331 <= not s_s7;
    w332 <= w71 and w331;
    w333 <= n_ft_d1(15 downto 7);
    w334 <= "0";
    w335 <= "1" when w333 = f_zx(w334, 9) else "0";
    w336 <= not w335;
    w337 <= w332 and w336;
    w338 <= not w337;
    w339 <= w74 and w338;
    w340 <= n_fv(3 downto 0);
    w341 <= f_row(n_vx_d4, '1', w340, '0', 13);
    w342 <= n_fv(7 downto 4);
    w343 <= f_row(n_vx_d4, '1', w342, '0', 13);
    w344 <= n_fv(8 downto 8);
    w345 <= f_row(n_vx_d4, '1', w344, '1', 10);
    w346 <= n_fv(3 downto 0);
    w347 <= f_row(n_vy_d4, '1', w346, '0', 13);
    w348 <= n_fv(7 downto 4);
    w349 <= f_row(n_vy_d4, '1', w348, '0', 13);
    w350 <= n_fv(8 downto 8);
    w351 <= f_row(n_vy_d4, '1', w350, '1', 10);
    w352 <= n_gx_1 & "0000";
    w353 <= f_sx(n_gx_0, 17) + w352;
    w354 <= n_gy_1 & "0000";
    w355 <= f_sx(n_gy_0, 17) + w354;
    w356 <= n_gx_2_d1 & "00000000";
    w357 <= f_sx(n_gx_s86, 18) + w356;
    w358 <= f_sx(w357(17 downto 7), 10);
    w359 <= n_gy_2_d1 & "00000000";
    w360 <= f_sx(n_gy_s91, 18) + w359;
    w361 <= f_sx(w360(17 downto 7), 10);
    w362 <= not s_s7;
    w363 <= w73 and w362;
    w364 <= n_xox(0 downto 0);
    w365 <= w363 and w364;
    w366 <= n_so_d21 or w365;
    w367 <= n_gy when w366(0) = '1' else n_gx;
    w368 <= w367(8 downto 0);
    w369 <= n_gx when w366(0) = '1' else n_gy;
    w370 <= w369(8 downto 0);
    w371 <= n_more_d3 & n_more_d3;
    w372 <= w371 and n_cr_d8;
    w373 <= n_cr_d9 or w372;
    w374 <= not w74;
    w375 <= not w364;
    w376 <= w374 or w375;
    w377 <= (0 => p_av(31));
    w378 <= not w377;
    w379 <= w376 or w378;
    w380 <= w373 when w379(0) = '1' else n_crh;
    w381 <= (0 => p_av(31));
    w382 <= not w381;
    w383 <= w376 or w382;
    w384 <= n_of_d8 when w383(0) = '1' else n_ofh;
    w385 <= n_xx(11 downto 1);
    w386 <= f_sx(w385, 12) - f_sx(p_dl, 12);
    w387 <= "0";
    w388 <= n_hx when n_more_d5(0) = '1' else f_zx(w387, 9);
    w389 <= f_sx(n_hx_d1, 10) + f_sx(w388, 10);
    w390 <= n_xox_d2(0 downto 0);
    w391 <= not w390;
    w392 <= w374 or w391;
    w393 <= (0 => p_av(33));
    w394 <= not w393;
    w395 <= w392 or w394;
    w396 <= w389 when w395(0) = '1' else n_ix2;
    w397 <= "0";
    w398 <= n_hy when n_more_d5(0) = '1' else f_zx(w397, 9);
    w399 <= f_sx(n_hy_d1, 10) + f_sx(w398, 10);
    w400 <= (0 => p_av(33));
    w401 <= not w400;
    w402 <= w392 or w401;
    w403 <= w399 when w402(0) = '1' else n_iy2;
    w404 <= not s_s8;
    w405 <= n_xd(11 downto 10);
    w406 <= "0";
    w407 <= "1" when w405 = f_zx(w406, 2) else "0";
    w408 <= w404 or w407;
    w409 <= s_s8 and w407;
    w410 <= n_xd(9 downto 4);
    w411 <= "0";
    w412 <= "1" when w410 = f_zx(w411, 6) else "0";
    w413 <= n_xd(9 downto 4);
    w414 <= "111111";
    w415 <= "1" when w413 = w414 else "0";
    w416 <= w412 or w415;
    w417 <= w409 and w416;
    w418 <= "0";
    w419 <= n_iy2 when s_s10(0) = '1' else f_zx(w418, 10);
    w420 <= f_sx(n_ix2, 11) + f_sx(w419, 11);
    w421 <= "0";
    w422 <= w420 when n_cov(0) = '1' else f_zx(w421, 11);
    w423 <= "0";
    w424 <= n_ix2 when s_s10(0) = '1' else f_zx(w423, 10);
    w425 <= f_sx(n_iy2, 11) - f_sx(w424, 11);
    w426 <= "0";
    w427 <= w425 when n_cov(0) = '1' else f_zx(w426, 11);
    w428 <= p_wax(3 downto 0);
    w429 <= f_row(n_rx, '1', w428, '0', 14);
    w430 <= p_wax(7 downto 4);
    w431 <= f_row(n_rx, '1', w430, '0', 14);
    w432 <= n_ry(10 downto 10);
    w433 <= n_ry xor (10 downto 0 => w432(0));
    w434 <= w433(9 downto 0);
    w435 <= w434(9 downto 1);
    w436 <= p_wax(8 downto 8);
    w437 <= f_row(n_rx_d1, '1', w436, '0', 11);
    w438 <= n_dxm_1 & "0000";
    w439 <= f_sx(n_dxm_0, 18) + w438;
    w440 <= p_way(3 downto 0);
    w441 <= f_row(n_ym, '0', w440, '0', 12);
    w442 <= p_way(7 downto 4);
    w443 <= f_row(n_ym, '0', w442, '0', 12);
    w444 <= n_rx_d1(10 downto 2);
    w445 <= p_cx(3 downto 0);
    w446 <= f_row(w444, '1', w445, '0', 12);
    w447 <= p_cx(5 downto 4);
    w448 <= f_row(w444, '1', w447, '0', 10);
    w449 <= n_ry_d1(10 downto 2);
    w450 <= p_cy(3 downto 0);
    w451 <= f_row(w449, '1', w450, '0', 12);
    w452 <= p_cy(5 downto 4);
    w453 <= f_row(w449, '1', w452, '0', 10);
    w454 <= n_rx_d1 - f_sx(p_hxx, 11);
    w455 <= "10001";
    w456 <= n_ry_d1 - f_zx(w455, 11);
    w457 <= n_dxm_2 & "00000000";
    w458 <= f_sx(n_dxm_s108, 19) + w457;
    w459 <= w458(18 downto 2);
    w460 <= n_eym_1 & "0000";
    w461 <= f_zx(n_eym_0, 16) + w460;
    w462 <= n_lx_1 & "0000";
    w463 <= f_sx(n_lx_0, 14) + w462;
    w464 <= w463(13 downto 4);
    w465 <= n_ly_1 & "0000";
    w466 <= f_sx(n_ly_0, 14) + w465;
    w467 <= w466(13 downto 4);
    w468 <= "0" when n_egx(10 downto 4) = 0 or n_egx(10 downto 4) = 127 else "1";
    w469 <= f_sx(n_egx, 5) when w468 = "0" else n_egx(10) & (3 downto 0 => not n_egx(10));
    with w469 select w470 <= "0000" when "00000", "0000" when "00001", "0001" when "00010", "0010" when "00011", "0100" when "00100", "0110" when "00101", "1000" when "00110", "1011" when "00111", "1110" when "01000", "1111" when "01001", "1111" when "01010", "1111" when "01011", "1111" when "01100", "1111" when "01101", "1111" when "01110", "1111" when "01111", "1111" when "10000", "1111" when "10001", "1111" when "10010", "1111" when "10011", "1111" when "10100", "1111" when "10101", "1111" when "10110", "1110" when "10111", "1011" when "11000", "1000" when "11001", "0110" when "11010", "0100" when "11011", "0010" when "11100", "0001" when "11101", "0000" when "11110", "0000" when "11111", (others => '0') when others;
    w471 <= "0" when n_egy(10 downto 4) = 0 or n_egy(10 downto 4) = 127 else "1";
    w472 <= f_sx(n_egy, 5) when w471 = "0" else n_egy(10) & (3 downto 0 => not n_egy(10));
    with w472 select w473 <= "0000" when "00000", "0000" when "00001", "0001" when "00010", "0010" when "00011", "0100" when "00100", "0110" when "00101", "1000" when "00110", "1011" when "00111", "1110" when "01000", "1111" when "01001", "1111" when "01010", "1111" when "01011", "1111" when "01100", "1111" when "01101", "1111" when "01110", "1111" when "01111", "1111" when "10000", "1111" when "10001", "1111" when "10010", "1111" when "10011", "1111" when "10100", "1111" when "10101", "1111" when "10110", "1110" when "10111", "1011" when "11000", "1000" when "11001", "0110" when "11010", "0100" when "11011", "0010" when "11100", "0001" when "11101", "0000" when "11110", "0000" when "11111", (others => '0') when others;
    w474 <= n_dxm(16 downto 3);
    w475 <= "0" when w474(13 downto 10) = 0 or w474(13 downto 10) = 15 else "1";
    w476 <= f_sx(w474, 11) when w475 = "0" else w474(13) & (9 downto 0 => not w474(13));
    w477 <= "0";
    w478 <= n_eym(15 downto 3);
    w479 <= w478(12 downto 8);
    w480 <= "0" when w479 = 0 else "1";
    w481 <= (others => '0') when w477(0) = '1' else (others => '1') when w480(0) = '1' else f_zx(w478, 8);
    w482 <= f_sx(n_lx, 11) + f_sx(n_ly, 11);
    w483 <= f_zx(n_sgx, 5) + f_zx(n_sgy, 5);
    w484 <= n_dx(10 downto 1);
    w485 <= "0";
    w486 <= w484 when s_s9(0) = '1' else f_zx(w485, 10);
    w487 <= f_sx(w486, 12);
    w488 <= n_xoxx(0 downto 0);
    w489 <= not w488;
    w490 <= w487 xor (11 downto 0 => w489(0));
    w491 <= not w488;
    w492 <= (f_sx(n_dx, 12) & "1") + (w490 & w491);
    w493 <= w492(12 downto 1);
    w494 <= "1" when n_ey < p_lm else "0";
    w495 <= n_ey when w494(0) = '1' else p_lm;
    w496 <= f_zx(w495, 9);
    w497 <= n_ry_d4(10 downto 10);
    w498 <= w496 xor (8 downto 0 => w497(0));
    w499 <= "1";
    w500 <= n_ls xor (10 downto 0 => w499(0));
    w501 <= w500(10 downto 10);
    w502 <= w500(9 downto 6);
    w503 <= "0" when w502 = 0 else "1";
    w504 <= (others => '0') when w501(0) = '1' else (others => '1') when w503(0) = '1' else f_sx(w500, 6);
    w505 <= "1111";
    w506 <= f_zx(w505, 5) - n_gq;
    w507 <= w506(4 downto 4);
    w508 <= "0";
    w509 <= (others => '0') when w507(0) = '1' else (others => '1') when w508(0) = '1' else f_sx(w506, 4);
    w510 <= n_al & "0";
    w511 <= n_dxf & "00";
    w512 <= f_sx(w510, 15) + f_sx(w511, 15);
    w513 <= f_zx(p_vb, 11) + f_sx(n_dy, 11);
    w514 <= n_dy(8 downto 3);
    w515 <= n_dy(8 downto 5);
    w516 <= n_dy(8 downto 3);
    w517 <= f_sx(w515, 6) when s_k12(0) = '1' else w516;
    w518 <= ("0" & w514(4 downto 0)) + ("0" & w517(4 downto 0));
    w519 <= (0 downto 0 => w514(5)) & w518;
    w520 <= w519(6 downto 1);
    w521 <= n_crh_d8 & w116 & w116;
    w522 <= n_gl or w521;
    w523 <= "0";
    w524 <= w522 when n_cov_d6(0) = '1' else f_zx(w523, 4);
    w525 <= s_rw & "00";
    w526 <= n_c_u(14 downto 14);
    w527 <= not w526;
    w528 <= n_c_u xor (14 downto 0 => w527(0));
    w529 <= n_c_u(14 downto 14);
    w530 <= not w529;
    w531 <= (f_zx(w525, 16) & "1") + (f_sx(w528, 16) & w530);
    w532 <= w531(16 downto 1);
    w533 <= n_c_v(9 downto 0);
    w534 <= "11";
    w535 <= n_xoxxx(0 downto 0);
    w536 <= w535 xor s_lp;
    w537 <= "1100";
    w538 <= f_zx(w534, 3) when w536(0) = '1' else f_sx(w537, 3);
    w539 <= "0";
    w540 <= w538 when p_bl(0) = '1' else f_zx(w539, 3);
    w541 <= w536 and p_bl;
    w542 <= (f_zx(w533, 11) & "1") + (f_sx(w540, 11) & w541);
    w543 <= w542(11 downto 1);
    w544 <= s_rw4 & "00";
    w545 <= n_c_d(13 downto 0);
    w546 <= w545(13 downto 13);
    w547 <= not w546;
    w548 <= w545 xor (13 downto 0 => w547(0));
    w549 <= w545(13 downto 13);
    w550 <= not w549;
    w551 <= (f_zx(w544, 15) & "1") + (f_sx(w548, 15) & w550);
    w552 <= w551(15 downto 1);
    w553 <= w552(12 downto 0);
    w554 <= n_c_vv(9 downto 0);
    w555 <= w554(9 downto 4);
    w556 <= w555(5 downto 1);
    w557 <= w555(0 downto 0);
    w558 <= f_zx(w556, 6) + f_zx(w557, 6);
    w559 <= w558(4 downto 0);
    w560 <= w555(5 downto 1);
    w561 <= w554(3 downto 0);
    w562 <= w555(0 downto 0);
    w563 <= w561 xor (3 downto 0 => w562(0));
    w564 <= "1";
    w565 <= w563 & w564;
    w566 <= f_zx(p_vc, 11) + f_sx(n_c_dc_d1, 11);
    w567 <= n_c_r(12 downto 4);
    w568 <= w567(8 downto 1);
    w569 <= w567(0 downto 0);
    w570 <= f_zx(w568, 9) + f_zx(w569, 9);
    w571 <= w570(7 downto 0);
    w572 <= w567(8 downto 1);
    w573 <= n_c_r(3 downto 0);
    w574 <= w567(0 downto 0);
    w575 <= w573 xor (3 downto 0 => w574(0));
    w576 <= "1";
    w577 <= w575 & w576;
    w578 <= n_c_r(12 downto 3);
    w579 <= n_xoxxxx(1 downto 1);
    w580 <= not s_sdv;
    w581 <= not s_mdv;
    w582 <= "1";
    w583 <= w579 & w580 & w581 & w582;
    w584 <= f_zx(w578, 11) + f_zx(w583, 11);
    w585 <= n_c_ye(3 downto 0);
    w586 <= n_c_ye(4 downto 4);
    w587 <= f_zx(w585, 5) + f_zx(w586, 5);
    w588 <= w587(3 downto 0);
    w589 <= n_c_yo(3 downto 0);
    w590 <= n_c_yo(4 downto 4);
    w591 <= f_zx(w589, 5) + f_zx(w590, 5);
    w592 <= w591(3 downto 0);
    w593 <= n_c_cv(9 downto 0);
    w594 <= "11";
    w595 <= w579 xor s_lp;
    w596 <= "1100";
    w597 <= f_zx(w594, 3) when w595(0) = '1' else f_sx(w596, 3);
    w598 <= (f_zx(w593, 11) & "1") + (f_sx(w597, 11) & w595);
    w599 <= w598(11 downto 1);
    w600 <= n_c_cu(9 downto 4);
    w601 <= w600(5 downto 1);
    w602 <= w600(0 downto 0);
    w603 <= f_zx(w601, 6) + f_zx(w602, 6);
    w604 <= w603(4 downto 0);
    w605 <= w600(5 downto 1);
    w606 <= n_c_cu(3 downto 0);
    w607 <= w600(0 downto 0);
    w608 <= w606 xor (3 downto 0 => w607(0));
    w609 <= "1";
    w610 <= w608 & w609;
    w611 <= n_c_cw(8 downto 0);
    w612 <= w611(8 downto 4);
    w613 <= w612(4 downto 1);
    w614 <= w612(0 downto 0);
    w615 <= f_zx(w613, 5) + f_zx(w614, 5);
    w616 <= w615(3 downto 0);
    w617 <= w612(4 downto 1);
    w618 <= w611(3 downto 0);
    w619 <= w612(0 downto 0);
    w620 <= w618 xor (3 downto 0 => w619(0));
    w621 <= "1";
    w622 <= w620 & w621;
    a_sr0 <= n_c_ze;
    a_sc0 <= n_c_xe;
    a_sc1 <= n_c_xo;
    a_sr1 <= n_c_zo;
    w623 <= f_zx(n_st01, 5) - f_zx(n_st00, 5);
    w624 <= f_zx(n_st11, 5) - f_zx(n_st10, 5);
    a_cr0 <= n_c_qe;
    a_cc0 <= n_c_pe;
    w625 <= n_xoxxx_d5(0 downto 0);
    a_cc1 <= n_c_po;
    a_cr1 <= n_c_qo;
    w626 <= f_row(n_l_yd0, '1', n_c_xf_d3, '0', 10);
    w627 <= w626(9 downto 1);
    w628 <= f_row(n_l_yd1, '1', n_c_xf_d3, '0', 10);
    w629 <= w628(9 downto 1);
    w630 <= f_sx(n_sc01, 5) - f_sx(n_sc00, 5);
    w631 <= f_sx(n_sc11, 5) - f_sx(n_sc10, 5);
    w632 <= n_st00_d2 & "0000";
    w633 <= f_zx(w632, 10) + f_sx(n_l_ym0, 10);
    w634 <= w633(7 downto 0);
    w635 <= n_st10_d2 & "0000";
    w636 <= f_zx(w635, 10) + f_sx(n_l_ym1, 10);
    w637 <= w636(7 downto 0);
    w638 <= f_row(n_l_cd0, '1', n_c_pf_d3, '0', 10);
    w639 <= w638(9 downto 1);
    w640 <= f_row(n_l_cd1, '1', n_c_pf_d3, '0', 10);
    w641 <= w640(9 downto 1);
    w642 <= p_hb(6 downto 3);
    w643 <= f_zx(w642, 5) + f_zx(n_ofh_d16, 5);
    w644 <= w643(3 downto 0);
    w645 <= p_hb(2 downto 0);
    w646 <= w644 & w645;
    w647 <= f_zx(n_l_yh1, 9) - f_zx(n_l_yh0, 9);
    w648 <= n_sc00_d2 & "0000";
    w649 <= f_sx(w648, 10) + f_sx(n_l_cm0, 10);
    w650 <= w649(7 downto 0);
    w651 <= n_sc10_d2 & "0000";
    w652 <= f_sx(w651, 10) + f_sx(n_l_cm1, 10);
    w653 <= w652(7 downto 0);
    w654 <= n_xoxxxxx(1 downto 1);
    w655 <= w654 xor s_lp;
    w656 <= w655 & s_lp & w116;
    w657 <= f_zx(n_hh, 8) + f_zx(w656, 8);
    w658 <= w657(6 downto 0);
    w659 <= n_hh(6 downto 2);
    with w659 select w660 <= "10001" when "00000", "10011" when "00001", "10110" when "00010", "11001" when "00011", "11100" when "00100", "11110" when "00101", "11110" when "00110", "11101" when "00111", "11100" when "01000", "11010" when "01001", "11001" when "01010", "11000" when "01011", "11001" when "01100", "11001" when "01101", "11010" when "01110", "11010" when "01111", "11011" when "10000", "11000" when "10001", "10101" when "10010", "10010" when "10011", "10000" when "10100", "01101" when "10101", "01101" when "10110", "01110" when "10111", "10000" when "11000", "10001" when "11001", "10011" when "11010", "10011" when "11011", "10011" when "11100", "10010" when "11101", "10010" when "11110", "10001" when "11111", (others => '0') when others;
    w661 <= p_hb(6 downto 2);
    w662 <= "0";
    w663 <= "1" when w661 = f_zx(w662, 5) else "0";
    w664 <= not w663;
    w665 <= w664 and n_cov_d15;
    w666 <= not n_fl_d15;
    w667 <= w665 and w666;
    w668 <= "11111";
    w669 <= w660 when w667(0) = '1' else w668;
    w670 <= n_c_yf_d7(2 downto 0);
    w671 <= f_row(n_l_ye, '1', w670, '0', 12);
    w672 <= n_c_yf_d7(4 downto 3);
    w673 <= f_row(n_l_ye, '1', w672, '0', 11);
    w674 <= f_sx(n_l_ch1, 9) - f_sx(n_l_ch0, 9);
    w675 <= n_xoxxxxxx(0 downto 0);
    w676 <= n_h4(6 downto 3);
    w677 <= w675 & w676;
    with w677 select w678 <= "01100" when "00000", "00110" when "00001", "00011" when "00010", "00000" when "00011", "11110" when "00100", "11010" when "00101", "11001" when "00110", "11001" when "00111", "11001" when "01000", "11010" when "01001", "11011" when "01010", "11111" when "01011", "00100" when "01100", "01000" when "01101", "01001" when "01110", "01011" when "01111", "11100" when "10000", "11011" when "10001", "11010" when "10010", "11010" when "10011", "11010" when "10100", "11010" when "10101", "11101" when "10110", "00000" when "10111", "00011" when "11000", "00110" when "11001", "01011" when "11010", "01111" when "11011", "01011" when "11100", "01000" when "11101", "00100" when "11110", "00000" when "11111", (others => '0') when others;
    w679 <= w664 and n_cov_d16;
    w680 <= not n_fl_d16;
    w681 <= w679 and w680;
    w682 <= "101";
    w683 <= n_xoxxxxxxx(0 downto 0);
    w684 <= "10";
    w685 <= w682 when w683(0) = '1' else f_zx(w684, 3);
    w686 <= "0";
    w687 <= w685 when n_fl_d16(0) = '1' else f_zx(w686, 3);
    w688 <= w678 when w681(0) = '1' else f_sx(w687, 5);
    w689 <= "11";
    w690 <= n_dk_d10(5 downto 5);
    w691 <= n_dk_d10(4 downto 4);
    w692 <= w690 and w691;
    w693 <= not w692;
    w694 <= w689 & w693 & w693 & w693 & w693;
    w695 <= n_dk_d10 and w694;
    w696 <= not w695;
    w697 <= n_yt(3 downto 0);
    w698 <= f_row(w696, '0', w697, '0', 10);
    w699 <= n_yt(4 downto 4);
    w700 <= f_row(w696, '0', w699, '0', 6);
    w701 <= n_l_yg_1 & "000";
    w702 <= f_sx(n_l_yg_0, 14) + w701;
    w703 <= w702(13 downto 5);
    w704 <= n_c_qf_d6(2 downto 0);
    w705 <= f_row(n_l_ce, '1', w704, '0', 12);
    w706 <= n_c_qf_d6(4 downto 3);
    w707 <= f_row(n_l_ce, '1', w706, '0', 11);
    w708 <= n_gn_1 & "0000";
    w709 <= f_zx(n_gn_0, 11) + f_zx(w708, 11);
    w710 <= w709(10 downto 5);
    w711 <= f_zx(n_l_yh0_d3, 10) + f_sx(n_l_yg, 10);
    w712 <= w711(7 downto 0);
    w713 <= n_l_cg_1 & "000";
    w714 <= f_sx(n_l_cg_0, 14) + w713;
    w715 <= w714(13 downto 5);
    w716 <= "0";
    w717 <= f_zx(w716, 6) when n_fl_d18(0) = '1' else n_gn;
    w718 <= f_sx(n_l_ch0_d3, 10) + f_sx(n_l_cg, 10);
    w719 <= w718(7 downto 0);
    w720 <= f_row(n_li_d12, '0', p_kl, '0', 8);
    w721 <= f_zx(n_l_y, 9) - f_zx(n_l_y_d1, 9);
    w722 <= "0";
    w723 <= w721 when s_s9(0) = '1' else f_zx(w722, 9);
    w724 <= n_gm(3 downto 0);
    w725 <= f_row(n_l_y, '0', w724, '0', 12);
    w726 <= n_gm(5 downto 4);
    w727 <= f_row(n_l_y, '0', w726, '0', 10);
    w728 <= "1111000";
    w729 <= n_fl_d22 and n_fl_d18;
    w730 <= "101000";
    w731 <= w728 when w729(0) = '1' else f_zx(w730, 7);
    w732 <= f_zx(w731, 8) when n_fl_d20(0) = '1' else n_sl2_0;
    w733 <= n_fr(8 downto 1);
    w734 <= f_sx(n_l_c, 9) + f_sx(w733, 9);
    w735 <= "0" when w734(8 downto 7) = 0 or w734(8 downto 7) = 3 else "1";
    w736 <= f_sx(w734, 8) when w735 = "0" else w734(8) & (6 downto 0 => not w734(8));
    w737 <= n_sh_y_1 & "0000";
    w738 <= f_zx(n_sh_y_0, 14) + w737;
    w739 <= w738(13 downto 6);
    w740 <= "0";
    w741 <= f_zx(n_sh_y, 9) + f_zx(n_sm, 9);
    w742 <= w741(8 downto 8);
    w743 <= "0" when w742 = 0 else "1";
    w744 <= (others => '0') when w740(0) = '1' else (others => '1') when w743(0) = '1' else f_zx(w741, 8);
    w745 <= n_sh_y(7 downto 7);
    w746 <= w745 or n_fl_d21;
    w747 <= n_sh_y(6 downto 3);
    w748 <= w746 & w747;
    w749 <= n_ct_d4(3 downto 0);
    w750 <= f_row(w748, '0', w749, '0', 9);
    w751 <= n_ct_d4(4 downto 4);
    w752 <= f_row(w748, '0', w751, '1', 6);
    w753 <= n_k1f(7 downto 1);
    w754 <= n_gm_d2(5 downto 2);
    w755 <= f_row(w753, '1', w754, '0', 11);
    w756 <= n_tc_1 & "0000";
    w757 <= f_zx(n_tc_0, 10) + w756;
    w758 <= n_sh_c_0_d1(10 downto 4);
    w759 <= n_tc(9 downto 1);
    w760 <= f_sx(w758, 10) + f_sx(w759, 10);
    w761 <= "0" when w760(9 downto 7) = 0 or w760(9 downto 7) = 7 else "1";
    w762 <= f_sx(w760, 8) when w761 = "0" else w760(9) & (6 downto 0 => not w760(9));
    w763 <= f_zx(n_ys_d3, 9) + f_zx(n_ys_d5, 9);
    w764 <= f_sx(n_ks, 9) + f_sx(n_ks_d4, 9);
    w765 <= n_ys_d5 & "0";
    w766 <= f_zx(n_z_a, 10) + f_zx(w765, 10);
    w767 <= n_ks_d3 & "0";
    w768 <= f_sx(n_z_ca, 10) + f_sx(w767, 10);
    w769 <= w768(9 downto 2);
    w770 <= n_z_s & "0";
    w771 <= f_zx(w770, 12) + f_zx(n_z_s, 12);
    w772 <= n_z_s(9 downto 1);
    w773 <= n_z_3 & "0";
    w774 <= w773 + f_zx(n_z_0, 13);
    w775 <= "1000000000";
    w776 <= w774 + f_zx(w775, 13);
    w777 <= w776(12 downto 3);
    w778 <= (0 => p_av(63));
    w779 <= "1000000";
    w780 <= w777 when w778(0) = '1' else f_zx(w779, 10);
    w781 <= n_xoxxxxxxxx(0 downto 0);
    w782 <= n_z_c_d2 when w781(0) = '1' else n_z_c_d1;
    w783 <= w782(7 downto 7);
    w784 <= not w783;
    w785 <= w782(6 downto 0);
    w786 <= "0";
    w787 <= "0";
    w788 <= w784 & w785 & w786 & w787;
    w789 <= "1000000000";
    w790 <= w788 when w778(0) = '1' else w789;
    w791 <= n_z_c_d1 when w781(0) = '1' else n_z_c;
    w792 <= w791(7 downto 7);
    w793 <= not w792;
    w794 <= w791(6 downto 0);
    w795 <= "0";
    w796 <= "0";
    w797 <= w793 & w794 & w795 & w796;
    w798 <= "1000000000";
    w799 <= w797 when w778(0) = '1' else w798;

    p_pipe : process(clk)
    begin
        if rising_edge(clk) then
            if o_sh = '1' then p_sh <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_sy = '1' then p_sy <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_cam = '1' then p_cam <= f_put(c_a, 5, 0); end if;
            if o_mo = '1' then p_mo <= f_put(c_a, 14, 0); end if;
            if o_dl = '1' then p_dl <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_wax = '1' then p_wax <= f_put(c_a, 9, 0); end if;
            if o_way = '1' then p_way <= f_put(c_a, 8, 0); end if;
            if o_lm = '1' then p_lm <= f_put(c_a, 8, 0); end if;
            if o_vb = '1' then p_vb <= f_put(c_a, 10, 0); end if;
            if o_bl = '1' then p_bl <= f_put(c_a, 1, 0); end if;
            if o_vc = '1' then p_vc <= f_put(c_a, 9, 0); end if;
            if o_cx = '1' then p_cx <= f_put(c_a, 6, 0); end if;
            if o_cy = '1' then p_cy <= f_put(c_a, 6, 0); end if;
            if o_hxx = '1' then p_hxx <= f_put(c_a, 8, 0); end if;
            if o_hb = '1' then p_hb <= f_put(c_a, 7, 0); end if;
            if o_kl = '1' then p_kl <= f_put(c_a, 4, 0); end if;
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
            n_x_ty <= w61;
            n_x_tc <= w65;
            r_pb_l <= o_pb_0;
            if o_pb_0 = '1' then
                r_pb <= f_put(c_a, 20, 4);
            elsif o_pb_s = '1' then
                r_pb <= f_put(c_a, 20, 1);
            end if;
            if r_pb_l = '1' or p_ax(5) = '1' then
                if r_pb_l = '1' then
                    n_pb <= r_pb;
                else
                    n_pb <= n_pb + r_pb;
                end if;
            end if;
            r_pd_l <= o_pd_0;
            if o_pd_0 = '1' then
                r_pd <= f_put(c_a, 20, 4);
            elsif o_pd_s = '1' then
                r_pd <= f_put(c_a, 20, 1);
            end if;
            if r_pd_l = '1' or p_ax(5) = '1' then
                if r_pd_l = '1' then
                    n_pd <= r_pd;
                else
                    n_pd <= n_pd + r_pd;
                end if;
            end if;
            if p_ax(5) = '1' then
                n_xo <= n_xo + 1;
            else
                n_xo <= to_unsigned(2, 2);
            end if;
            n_xo_d1 <= n_xo;
            n_xo_d2 <= n_xo_d1;
            n_xo_d3 <= n_xo_d2;
            n_x_wy <= w67;
            n_x_wc <= w69;
            n_b1 <= w78;
            n_b1_d1 <= n_b1;
            n_b1_d2 <= n_b1_d1;
            n_b1_d3 <= n_b1_d2;
            n_wm <= w82;
            r_pa_l <= o_pa_0;
            if o_pa_0 = '1' then
                r_pa <= f_put(c_a, 20, 4);
            elsif o_pa_s = '1' then
                r_pa <= f_put(c_a, 20, 1);
            end if;
            if r_pa_l = '1' or p_ax(8) = '1' then
                if r_pa_l = '1' then
                    n_pa <= r_pa;
                else
                    n_pa <= n_pa + r_pa;
                end if;
            end if;
            r_pc_l <= o_pc_0;
            if o_pc_0 = '1' then
                r_pc <= f_put(c_a, 20, 4);
            elsif o_pc_s = '1' then
                r_pc <= f_put(c_a, 20, 1);
            end if;
            if r_pc_l = '1' or p_ax(8) = '1' then
                if r_pc_l = '1' then
                    n_pc <= r_pc;
                else
                    n_pc <= n_pc + r_pc;
                end if;
            end if;
            n_wq_0 <= w83;
            n_wq_1 <= w84;
            n_a1 <= w89;
            n_wq <= w91;
            n_a2 <= w102;
            n_a2_d1 <= n_a2;
            n_b2 <= w107;
            n_b2_d1 <= n_b2;
            n_b2_d2 <= n_b2_d1;
            n_b2_d3 <= n_b2_d2;
            n_b2_d4 <= n_b2_d3;
            n_b2_d5 <= n_b2_d4;
            n_wv <= w113;
            n_ws <= w115;
            n_ws_d1 <= n_ws;
            n_so <= w99;
            n_so_d1 <= n_so;
            n_so_d2 <= n_so_d1;
            n_so_d3 <= n_so_d2;
            n_so_d4 <= n_so_d3;
            n_so_d5 <= n_so_d4;
            n_so_d6 <= n_so_d5;
            n_so_d7 <= n_so_d6;
            n_so_d8 <= n_so_d7;
            n_so_d9 <= n_so_d8;
            n_so_d10 <= n_so_d9;
            n_so_d11 <= n_so_d10;
            n_so_d12 <= n_so_d11;
            n_so_d13 <= n_so_d12;
            n_so_d14 <= n_so_d13;
            n_so_d15 <= n_so_d14;
            n_so_d16 <= n_so_d15;
            n_so_d17 <= n_so_d16;
            n_so_d18 <= n_so_d17;
            n_so_d19 <= n_so_d18;
            n_so_d20 <= n_so_d19;
            n_so_d21 <= n_so_d20;
            n_wa <= w126;
            n_a3 <= w129;
            n_a3_d1 <= n_a3;
            n_a3_d2 <= n_a3_d1;
            n_a3_d3 <= n_a3_d2;
            q_mp <= unsigned(C_mp(to_integer(w132)));
            n_mp <= q_mp;
            n_k1 <= w138;
            n_k1_d1 <= n_k1;
            n_k1_d2 <= n_k1_d1;
            n_k1_d3 <= n_k1_d2;
            n_k1_d4 <= n_k1_d3;
            n_k1_d5 <= n_k1_d4;
            n_k1_d6 <= n_k1_d5;
            n_k2 <= w139;
            n_k2_d1 <= n_k2;
            n_k2_d2 <= n_k2_d1;
            n_k2_d3 <= n_k2_d2;
            n_k2_d4 <= n_k2_d3;
            n_k2_d5 <= n_k2_d4;
            n_k2_d6 <= n_k2_d5;
            n_j1x <= w141;
            n_j1y <= w143;
            n_j2x <= w144;
            n_j2y <= w145;
            n_x1 <= w149;
            n_x1_d1 <= n_x1;
            n_x1_d2 <= n_x1_d1;
            n_x1_d3 <= n_x1_d2;
            n_x1_d4 <= n_x1_d3;
            n_x1_d5 <= n_x1_d4;
            n_y1 <= w153;
            n_y1_d1 <= n_y1;
            n_y1_d2 <= n_y1_d1;
            n_y1_d3 <= n_y1_d2;
            n_y1_d4 <= n_y1_d3;
            n_y1_d5 <= n_y1_d4;
            n_x2 <= w157;
            n_x2_d1 <= n_x2;
            n_x2_d2 <= n_x2_d1;
            n_x2_d3 <= n_x2_d2;
            n_x2_d4 <= n_x2_d3;
            n_x2_d5 <= n_x2_d4;
            n_y2 <= w161;
            n_y2_d1 <= n_y2;
            n_y2_d2 <= n_y2_d1;
            n_y2_d3 <= n_y2_d2;
            n_y2_d4 <= n_y2_d3;
            n_y2_d5 <= n_y2_d4;
            n_x1m <= w169;
            n_y1m <= w181;
            n_x2m <= w189;
            n_y2m <= w197;
            n_x1q_0 <= w198;
            n_x1q_1 <= w199;
            n_y1q_0 <= w200;
            n_y1q_1 <= w201;
            n_x2q_0 <= w202;
            n_x2q_1 <= w203;
            n_y2q_0 <= w204;
            n_y2q_1 <= w205;
            n_fc <= w211;
            n_fc_d1 <= n_fc;
            n_fc_d2 <= n_fc_d1;
            n_fc_d3 <= n_fc_d2;
            n_fc_d4 <= n_fc_d3;
            n_x1q <= w214;
            n_y1q <= w217;
            n_x2q <= w220;
            n_y2q <= w223;
            n_d1 <= w224;
            n_d1_d1 <= n_d1;
            n_d2 <= w225;
            n_d2_d1 <= n_d2;
            n_dd <= w226;
            n_qx <= w231;
            n_qx_d1 <= n_qx;
            n_qy <= w233;
            n_qy_d1 <= n_qy;
            n_dn <= w234;
            n_dn_d1 <= n_dn;
            n_id <= w235;
            n_cr <= w249;
            n_cr_d1 <= n_cr;
            n_cr_d2 <= n_cr_d1;
            n_cr_d3 <= n_cr_d2;
            n_cr_d4 <= n_cr_d3;
            n_cr_d5 <= n_cr_d4;
            n_cr_d6 <= n_cr_d5;
            n_cr_d7 <= n_cr_d6;
            n_cr_d8 <= n_cr_d7;
            n_cr_d9 <= n_cr_d8;
            n_shx <= w252;
            n_tx <= w256;
            n_ty <= w257;
            n_of <= w261;
            n_of_d1 <= n_of;
            n_of_d2 <= n_of_d1;
            n_of_d3 <= n_of_d2;
            n_of_d4 <= n_of_d3;
            n_of_d5 <= n_of_d4;
            n_of_d6 <= n_of_d5;
            n_of_d7 <= n_of_d6;
            n_of_d8 <= n_of_d7;
            n_ix <= w295;
            n_ix_d1 <= n_ix;
            n_ix_d2 <= n_ix_d1;
            n_sl <= w306;
            n_vx <= w313;
            n_vx_d1 <= n_vx;
            n_vx_d2 <= n_vx_d1;
            n_vx_d3 <= n_vx_d2;
            n_vx_d4 <= n_vx_d3;
            n_vy <= w321;
            n_vy_d1 <= n_vy;
            n_vy_d2 <= n_vy_d1;
            n_vy_d3 <= n_vy_d2;
            n_vy_d4 <= n_vy_d3;
            q_ft <= unsigned(C_ft(to_integer(w323)));
            n_ft <= q_ft;
            n_ft_d1 <= n_ft;
            n_fm_0 <= w326;
            n_fv <= w330;
            n_more <= w339;
            n_more_d1 <= n_more;
            n_more_d2 <= n_more_d1;
            n_more_d3 <= n_more_d2;
            n_more_d4 <= n_more_d3;
            n_more_d5 <= n_more_d4;
            n_gx_0 <= w341;
            n_gx_1 <= w343;
            n_gx_2 <= w345;
            n_gx_2_d1 <= n_gx_2;
            n_gy_0 <= w347;
            n_gy_1 <= w349;
            n_gy_2 <= w351;
            n_gy_2_d1 <= n_gy_2;
            n_gx_s86 <= w353;
            n_gy_s91 <= w355;
            n_gx <= w358;
            n_gy <= w361;
            if p_ax(31) = '1' then
                n_xox <= n_xox + 1;
            else
                n_xox <= to_unsigned(2, 2);
            end if;
            n_xox_d1 <= n_xox;
            n_xox_d2 <= n_xox_d1;
            n_hx <= w368;
            n_hx_d1 <= n_hx;
            n_hy <= w370;
            n_hy_d1 <= n_hy;
            if s_sd = '1' then n_xx_i <= to_unsigned(4, 3); elsif s_md = '1' then n_xx_i <= to_unsigned(3, 3); else n_xx_i <= to_unsigned(2, 3); end if;
            if p_ax(32) = '1' then
                n_xx <= n_xx + n_xx_i;
            elsif s_sd = '1' then n_xx <= to_unsigned(4096 - 1448, 12); else n_xx <= to_unsigned(4096 - 1924, 12);
            end if;
            n_crh <= w380;
            n_crh_d1 <= n_crh;
            n_crh_d2 <= n_crh_d1;
            n_crh_d3 <= n_crh_d2;
            n_crh_d4 <= n_crh_d3;
            n_crh_d5 <= n_crh_d4;
            n_crh_d6 <= n_crh_d5;
            n_crh_d7 <= n_crh_d6;
            n_crh_d8 <= n_crh_d7;
            n_ofh <= w384;
            n_ofh_d1 <= n_ofh;
            n_ofh_d2 <= n_ofh_d1;
            n_ofh_d3 <= n_ofh_d2;
            n_ofh_d4 <= n_ofh_d3;
            n_ofh_d5 <= n_ofh_d4;
            n_ofh_d6 <= n_ofh_d5;
            n_ofh_d7 <= n_ofh_d6;
            n_ofh_d8 <= n_ofh_d7;
            n_ofh_d9 <= n_ofh_d8;
            n_ofh_d10 <= n_ofh_d9;
            n_ofh_d11 <= n_ofh_d10;
            n_ofh_d12 <= n_ofh_d11;
            n_ofh_d13 <= n_ofh_d12;
            n_ofh_d14 <= n_ofh_d13;
            n_ofh_d15 <= n_ofh_d14;
            n_ofh_d16 <= n_ofh_d15;
            n_xd <= w386;
            n_ix2 <= w396;
            n_iy2 <= w403;
            n_cov <= w408;
            n_cov_d1 <= n_cov;
            n_cov_d2 <= n_cov_d1;
            n_cov_d3 <= n_cov_d2;
            n_cov_d4 <= n_cov_d3;
            n_cov_d5 <= n_cov_d4;
            n_cov_d6 <= n_cov_d5;
            n_cov_d7 <= n_cov_d6;
            n_cov_d8 <= n_cov_d7;
            n_cov_d9 <= n_cov_d8;
            n_cov_d10 <= n_cov_d9;
            n_cov_d11 <= n_cov_d10;
            n_cov_d12 <= n_cov_d11;
            n_cov_d13 <= n_cov_d12;
            n_cov_d14 <= n_cov_d13;
            n_cov_d15 <= n_cov_d14;
            n_cov_d16 <= n_cov_d15;
            n_fl <= w417;
            n_fl_d1 <= n_fl;
            n_fl_d2 <= n_fl_d1;
            n_fl_d3 <= n_fl_d2;
            n_fl_d4 <= n_fl_d3;
            n_fl_d5 <= n_fl_d4;
            n_fl_d6 <= n_fl_d5;
            n_fl_d7 <= n_fl_d6;
            n_fl_d8 <= n_fl_d7;
            n_fl_d9 <= n_fl_d8;
            n_fl_d10 <= n_fl_d9;
            n_fl_d11 <= n_fl_d10;
            n_fl_d12 <= n_fl_d11;
            n_fl_d13 <= n_fl_d12;
            n_fl_d14 <= n_fl_d13;
            n_fl_d15 <= n_fl_d14;
            n_fl_d16 <= n_fl_d15;
            n_fl_d17 <= n_fl_d16;
            n_fl_d18 <= n_fl_d17;
            n_fl_d19 <= n_fl_d18;
            n_fl_d20 <= n_fl_d19;
            n_fl_d21 <= n_fl_d20;
            n_fl_d22 <= n_fl_d21;
            n_rx <= w422;
            n_rx_d1 <= n_rx;
            n_ry <= w427;
            n_ry_d1 <= n_ry;
            n_ry_d2 <= n_ry_d1;
            n_ry_d3 <= n_ry_d2;
            n_ry_d4 <= n_ry_d3;
            n_dxm_0 <= w429;
            n_dxm_1 <= w431;
            n_ym <= w435;
            n_dxm_2 <= w437;
            n_dxm_s108 <= w439;
            n_eym_0 <= w441;
            n_eym_1 <= w443;
            n_lx_0 <= w446;
            n_lx_1 <= w448;
            n_ly_0 <= w451;
            n_ly_1 <= w453;
            n_egx <= w454;
            n_egy <= w456;
            n_dxm <= w459;
            n_eym <= w461;
            n_lx <= w464;
            n_ly <= w467;
            n_sgx <= w470;
            n_sgy <= w473;
            n_dx <= w476;
            if p_ax(39) = '1' then
                n_xoxx <= n_xoxx + 1;
            else
                n_xoxx <= to_unsigned(2, 2);
            end if;
            n_ey <= w481;
            n_ls <= w482;
            n_gq <= w483;
            n_dxf <= w493;
            if s_sd = '1' then n_al_a <= "01000"; n_al_b <= "00000"; elsif s_md = '1' then n_al_a <= "00111"; n_al_b <= "11111"; else n_al_a <= "00110"; n_al_b <= "11110"; end if;
            if s_sd = '1' then n_al_0 <= to_unsigned(8192 - 12, 13); elsif s_md = '1' then n_al_0 <= to_unsigned(8192 - 10, 13); else n_al_0 <= to_unsigned(8192 - 9, 13); end if;
            if p_ax(40) = '1' then
                n_al <= n_al + f_sx(n_al_j, 13);
                n_al_o <= not n_al_o;
                if n_al_o = '0' then n_al_j <= n_al_b; else n_al_j <= n_al_a; end if;
            else
                n_al <= n_al_0;
                n_al_o <= '0';
                n_al_j <= n_al_a;
            end if;
            n_dy <= w498;
            n_dk <= w504;
            n_dk_d1 <= n_dk;
            n_dk_d2 <= n_dk_d1;
            n_dk_d3 <= n_dk_d2;
            n_dk_d4 <= n_dk_d3;
            n_dk_d5 <= n_dk_d4;
            n_dk_d6 <= n_dk_d5;
            n_dk_d7 <= n_dk_d6;
            n_dk_d8 <= n_dk_d7;
            n_dk_d9 <= n_dk_d8;
            n_dk_d10 <= n_dk_d9;
            n_gl <= w509;
            n_c_u <= w512;
            if p_ax(41) = '1' then
                n_xoxxx <= n_xoxxx + 1;
            else
                n_xoxxx <= to_unsigned(2, 2);
            end if;
            n_xoxxx_d1 <= n_xoxxx;
            n_xoxxx_d2 <= n_xoxxx_d1;
            n_xoxxx_d3 <= n_xoxxx_d2;
            n_xoxxx_d4 <= n_xoxxx_d3;
            n_xoxxx_d5 <= n_xoxxx_d4;
            n_c_v <= w513;
            n_c_dc <= w520;
            n_c_dc_d1 <= n_c_dc;
            n_li <= w524;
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
            n_li_d11 <= n_li_d10;
            n_li_d12 <= n_li_d11;
            n_c_d <= w532;
            n_c_vv <= w543;
            if p_ax(43) = '1' then
                n_xoxxxx <= n_xoxxxx + 1;
            else
                n_xoxxxx <= to_unsigned(2, 2);
            end if;
            n_c_r <= w553;
            n_c_ye <= w559;
            n_c_yo <= w560;
            n_c_yf <= w565;
            n_c_yf_d1 <= n_c_yf;
            n_c_yf_d2 <= n_c_yf_d1;
            n_c_yf_d3 <= n_c_yf_d2;
            n_c_yf_d4 <= n_c_yf_d3;
            n_c_yf_d5 <= n_c_yf_d4;
            n_c_yf_d6 <= n_c_yf_d5;
            n_c_yf_d7 <= n_c_yf_d6;
            n_c_cv <= w566;
            n_c_xe <= w571;
            n_c_xo <= w572;
            n_c_xf <= w577;
            n_c_xf_d1 <= n_c_xf;
            n_c_xf_d2 <= n_c_xf_d1;
            n_c_xf_d3 <= n_c_xf_d2;
            n_c_cu <= w584;
            n_c_ze <= w588;
            n_c_zo <= w592;
            n_c_cw <= w599;
            n_c_pe <= w604;
            n_c_po <= w605;
            n_c_pf <= w610;
            n_c_pf_d1 <= n_c_pf;
            n_c_pf_d2 <= n_c_pf_d1;
            n_c_pf_d3 <= n_c_pf_d2;
            n_c_qe <= w616;
            n_c_qo <= w617;
            n_c_qf <= w622;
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
            n_l_yd0 <= w623;
            n_l_yd1 <= w624;
            if h_c(0) = '0' and w625(0) = '1' then n_sc00 <= unsigned(q_c00(3 downto 0)); elsif h_c(0) = '0' and w625(0) = '0' then n_sc00 <= unsigned(q_c00(7 downto 4)); end if;
            n_sc00_d1 <= n_sc00;
            n_sc00_d2 <= n_sc00_d1;
            if h_c(1) = '0' and w625(0) = '1' then n_sc01 <= unsigned(q_c01(3 downto 0)); elsif h_c(1) = '0' and w625(0) = '0' then n_sc01 <= unsigned(q_c01(7 downto 4)); end if;
            if h_c(2) = '0' and w625(0) = '1' then n_sc10 <= unsigned(q_c10(3 downto 0)); elsif h_c(2) = '0' and w625(0) = '0' then n_sc10 <= unsigned(q_c10(7 downto 4)); end if;
            n_sc10_d1 <= n_sc10;
            n_sc10_d2 <= n_sc10_d1;
            if h_c(3) = '0' and w625(0) = '1' then n_sc11 <= unsigned(q_c11(3 downto 0)); elsif h_c(3) = '0' and w625(0) = '0' then n_sc11 <= unsigned(q_c11(7 downto 4)); end if;
            n_l_ym0 <= w627;
            n_l_ym1 <= w629;
            n_l_cd0 <= w630;
            n_l_cd1 <= w631;
            n_l_yh0 <= w634;
            n_l_yh0_d1 <= n_l_yh0;
            n_l_yh0_d2 <= n_l_yh0_d1;
            n_l_yh0_d3 <= n_l_yh0_d2;
            n_l_yh1 <= w637;
            n_l_cm0 <= w639;
            n_l_cm1 <= w641;
            n_hh <= w646;
            if p_ax(49) = '1' then
                n_xoxxxxx <= n_xoxxxxx + 1;
            else
                n_xoxxxxx <= to_unsigned(2, 2);
            end if;
            n_l_ye <= w647;
            n_l_ch0 <= w650;
            n_l_ch0_d1 <= n_l_ch0;
            n_l_ch0_d2 <= n_l_ch0_d1;
            n_l_ch0_d3 <= n_l_ch0_d2;
            n_l_ch1 <= w653;
            n_h4 <= w658;
            n_yt <= w669;
            if p_ax(50) = '1' then
                n_xoxxxxxx <= n_xoxxxxxx + 1;
            else
                n_xoxxxxxx <= to_unsigned(2, 2);
            end if;
            if p_ax(50) = '1' then
                n_xoxxxxxxx <= n_xoxxxxxxx + 1;
            else
                n_xoxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_l_yg_0 <= w671;
            n_l_yg_1 <= w673;
            n_l_ce <= w674;
            n_ct <= w688;
            n_ct_d1 <= n_ct;
            n_ct_d2 <= n_ct_d1;
            n_ct_d3 <= n_ct_d2;
            n_ct_d4 <= n_ct_d3;
            n_gn_0 <= w698;
            n_gn_1 <= w700;
            n_l_yg <= w703;
            n_l_cg_0 <= w705;
            n_l_cg_1 <= w707;
            n_gn <= w710;
            n_l_y <= w712;
            n_l_y_d1 <= n_l_y;
            n_l_cg <= w715;
            n_gm <= w717;
            n_gm_d1 <= n_gm;
            n_gm_d2 <= n_gm_d1;
            n_l_c <= w719;
            n_sl2_0 <= w720;
            n_fr <= w723;
            n_sh_y_0 <= w725;
            n_sh_y_1 <= w727;
            n_sm <= w732;
            n_k1f <= w736;
            n_sh_y <= w739;
            n_ys <= w744;
            n_ys_d1 <= n_ys;
            n_ys_d2 <= n_ys_d1;
            n_ys_d3 <= n_ys_d2;
            n_ys_d4 <= n_ys_d3;
            n_ys_d5 <= n_ys_d4;
            n_tc_0 <= w750;
            n_tc_1 <= w752;
            n_sh_c_0 <= w755;
            n_sh_c_0_d1 <= n_sh_c_0;
            n_tc <= w757;
            n_ks <= w762;
            n_ks_d1 <= n_ks;
            n_ks_d2 <= n_ks_d1;
            n_ks_d3 <= n_ks_d2;
            n_ks_d4 <= n_ks_d3;
            n_z_a <= w763;
            n_z_ca <= w764;
            n_z_s <= w766;
            n_z_c <= w769;
            n_z_c_d1 <= n_z_c;
            n_z_c_d2 <= n_z_c_d1;
            n_z_3 <= w771;
            n_z_0 <= w772;
            if p_ax(63) = '1' then
                n_xoxxxxxxxx <= n_xoxxxxxxxx + 1;
            else
                n_xoxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_oy <= w780;
            n_ou <= w790;
            n_ov <= w799;
        end if;
    end process;

    data_out.y       <= std_logic_vector(n_oy);
    data_out.u       <= std_logic_vector(n_ou);
    data_out.v       <= std_logic_vector(n_ov);
    data_out.avid    <= p_av(C_T);
    data_out.field_n <= s_syo(2);
    data_out.vsync_n <= s_syo(1);
    data_out.hsync_n <= s_syo(0);

end architecture glazier;
