-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Latex
-- Author:              czartroniks
--
-- The picture is printed on a sheet of rubber. Up to five fingers take hold of it, pull, and let go: the sheet snaps back and trembles. Stretched rubber
-- turns pale, squeezed rubber dark, and light from above on the left lies on the dents and bumps.
--
-- Engine:
--   picture  stored whole at 128 x 128 points (4 bits, sharpened, dithered; colour 64 x 32), read anywhere, straight lines in between; where nothing pulls
--            the live picture stands in its place, in full sharpness
--   fingers  a pull is a bell curve round the finger. In axes along and across the light a bell is the product of two curves, one for each axis, so ten
--            pixels in a row look at the ten curves of five fingers, one a pixel. One table holds the curve and its slope: the slope gives the light and
--            how far the rubber is stretched
--   sheet    grid and rings are drawn where the picture comes from, so they are pulled along with it
--
-- Latency: 76 clocks in every mode. processing_delay_clks = 76.
--
-- Controls:
--   registers_in(0)     K1  Fingers       one finger to five; the next one comes in little by little
--   registers_in(1)     K2  Speed         how fast they pull and let go
--   registers_in(2)     K3  Printed Grid  a grid printed on the sheet: none, fine, broad
--   registers_in(3)     K4  Rubber Colour 0 %: clear rubber. Then once round the colour wheel
--   registers_in(4)     K5  Reach         how much of the sheet a finger takes along
--   registers_in(5)     K6  Camera        strength of the camera over the printed test sheet
--   registers_in(6)(0)  S7  Touch         Pull / Poke: they pull the sheet along, or press into it from behind
--   registers_in(6)(1)  S8  Let Go        Snap / Slowly: the sheet snaps back and trembles, or goes back slowly
--   registers_in(6)(2)  S9  Grid Ink      White / Black: the ink of the grid and the rings
--   registers_in(6)(3)  S10 Stretch Rings Off / On: a line for every step the sheet has been moved, like on a map
--   registers_in(6)(4)  S11 Source        Video / Osc: the test sheet alone
--   registers_in(7)     P12 Pull          how far the fingers pull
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

architecture latex of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 76;
    constant C_T  : natural := 72;    -- the pipeline's last clock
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
    --| SN = [32767, 23444, 8315, -6156, -15212, -17028, -12651, -4991, 2600, 7565, 8823, 6799, 2936, -1035, -3742, -4558, -3640, -1699, 372, 1841, 2347, 1942, 971, -106, -899, -1205, -1032, -549, 10, 436, 617, 547, 307]
    --| DR = [16383, 15136, 11585, 6270, 0, -6270, -11585, -15136, -16383, -15136, -11585, -6270, 0, 6270, 11585, 15136, 16383, 15136, 11585, 6270]
    --| HY = [50, 71, 60, 65, 43, 54, 50]
    --| HR = [24, 3, -17, -19, -5, 19, 24]
    --| HB = [-8, -17, -13, 6, 28, 15, -8]
    --| FP = [0, 24707, -16122, 8585, -32244]
    --| FO = [0] * 5
    --| RX = [9000, -21000, 26000, -4000, 15000]
    --| RY = [-15000, 8000, 21000, -26000, 3000]
    --| RS = [12000, -20000, 3000, 25000, -9000]
    --| OC = [0] * 10
    --| OP = [0] * 10
    --| OA = [0] * 5
    --| g1 = g1 + ((k1 - g1) >> 2)
    --| g3 = g3 + ((k3 - g3) >> 2)
    --| g4 = g4 + ((k4 - g4) >> 2)
    --| g5 = g5 + ((k5 - g5) >> 2)
    --| g12 = g12 + ((p12 - g12) >> 2)
    --| # reach R (1/10 unit); 90.5 / R
    --| r0 = g5 * 0.137329 + 1700
    --| ir = div(905, r0)
    --| w = ir >> 2
    --| ax = 5600
    --| xs = 7692
    --| kd = 400
    --| kp = r0 * 0.03003
    --| m = ir * 0.00183
    --| if i == 2:
    --|     w = w + (w >> 1)
    --| if i >= 3:
    --|     w = w + w
    --|     ax = 4200
    --|     xs = 5784
    --|     kd = 534
    --|     kp = kp * 1.3333
    --|     m = m * 0.75
    --| if s7 >= 0:
    --|     m = 0 - m
    --| dx = w
    --| ks = m
    --| ia = ir * (g12 * 0.6 + 13107)
    --| v = ((k2 * k2) * 0.10663 + 349) * fs
    --| nq = g1 * 0.6244 + 4095
    --| r = 13107
    --| j = 0
    --| n = 0
    --| while j < 5:
    --|     q = raw(FP[j] + ((v * r) << 1))
    --|     FP[j] = q
    --|     f = (q >> 1) + 16384
    --|     if f < FO[j]:
    --|         # it takes hold somewhere else
    --|         RX[j] = rand()
    --|         RY[j] = rand()
    --|         RS[j] = rand()
    --|     FO[j] = f
    --|     # how hard it pulls just now
    --|     if f < 20316:
    --|         e = min(ease(f * 1.6129), 32767)
    --|     else:
    --|         a = (f - 20316) * 2.6316
    --|         if s8 < 0:
    --|             e = 32767 - ease(a)
    --|         else:
    --|             t = a >> 10
    --|             b = (a - (t << 10)) << 5
    --|             a = SN[t]
    --|             e = a + (SN[t + 1] - a) * b
    --|     h = abs(raw(RS[j] << 3))
    --|     e = ((e * (min(max(nq, 0), 4095) << 3)) * g12) * (h * 0.4544 + 17872)
    --|     OA[j] = (abs(e) * ia) * 0.0056976
    --|     cx = 0
    --|     cy = 0
    --|     if s7 < 0:
    --|         a = e * kp
    --|         b = a
    --|     else:
    --|         t = (RS[j] >> 12) + 8
    --|         cx = e * DR[t]
    --|         cy = (e * DR[t + 4]) * 0.8
    --|         a = (cx + cy) * kd
    --|         b = (cx - cy) * kd
    --|         cx = cx * 0.230957
    --|         cy = cy * 0.230957
    --|     OP[n] = a << 6
    --|     m = n + 1
    --|     OP[m] = b << 6
    --|     cx = cx + RX[j] * ax + xs
    --|     cy = cy + RY[j] * 0.0878906
    --|     OC[n] = (cx + cy) * ir
    --|     OC[m] = (cx - cy) * ir
    --|     nq = nq - 4096
    --|     r = r + 2130
    --|     n = n + 2
    --|     j = j + 1
    --| c0 = OC[0]
    --| a0 = (OP[0] << 1) + OA[0]
    --| c1 = OC[1]
    --| a1 = (OP[1] << 1) + OA[0]
    --| c2 = OC[2]
    --| a2 = (OP[2] << 1) + OA[1]
    --| c3 = OC[3]
    --| a3 = (OP[3] << 1) + OA[1]
    --| c4 = OC[4]
    --| a4 = (OP[4] << 1) + OA[2]
    --| c5 = OC[5]
    --| a5 = (OP[5] << 1) + OA[2]
    --| c6 = OC[6]
    --| a6 = (OP[6] << 1) + OA[3]
    --| c7 = OC[7]
    --| a7 = (OP[7] << 1) + OA[3]
    --| c8 = OC[8]
    --| a8 = (OP[8] << 1) + OA[4]
    --| c9 = OC[9]
    --| a9 = (OP[9] << 1) + OA[4]
    --|
    --| # ink
    --| op = min(min(g3, 2047) << 4, g3 * 0.7 + 8192) >> 11
    --| m = g3 * 0.000312 + 7
    --| if i >= 3:
    --|     m = m + 2
    --| if i == 4:
    --|     m = m + 4
    --| if i == 6:
    --|     m = m + 3
    --| hw = m
    --| # colour
    --| q = g4 * 0.18745
    --| j = q >> 10
    --| q = (q - (j << 10)) << 5
    --| t = min(g4, 655) * 50
    --| a = HY[j]
    --| ty = (a + (HY[j + 1] - a) * q - 64) * t + 84
    --| a = HR[j]
    --| hr = (a + (HR[j + 1] - a) * q) * t
    --| a = HB[j]
    --| hb = (a + (HB[j + 1] - a) * q) * t
    --| y = (lp >> 3) - 17280
    --| dy = lp >> 2
    --| i4 = ir >> 2
    --| while True:
    --|     sqv = y * y + x0 + srt
    --|     t = y * 0.237037 + 4064
    --|     a = y * i4
    --|     wait()
    --|     sy = y
    --|     sh = y + sht
    --|     sq = sqv
    --|     yy = a
    --|     vy = t
    --|     y = y + dy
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
    --| def ease(z):
    --|     return ((z * z) * (24576 - (z >> 1))) << 2
    --| def rand():
    --|     global rn
    --|     rn = raw((rn << 2) + rn + 77)
    --|     rn = raw((rn << 4) + rn + 12345)
    --|     return rn

    -- the processor (program below as a listing; one memory for program and numbers)
    type t_cm is array (0 to C_CM - 1) of std_logic_vector(15 downto 0);
    signal r_cm   : t_cm := (
        x"080D", x"832F", x"8803", x"0778", x"832E", x"0770", x"832D", x"03FD",  -- 000
        x"880A", x"080C", x"D010", x"0805", x"43FC", x"13FB", x"43FA", x"880A",  -- 008
        x"0807", x"43F9", x"8337", x"0336", x"3337", x"8336", x"0807", x"43F8",  -- 016
        x"8337", x"0335", x"3337", x"8335", x"0800", x"333F", x"43F7", x"133F",  -- 024
        x"833F", x"0802", x"333E", x"43F7", x"133E", x"833E", x"0803", x"333D",  -- 032
        x"43F7", x"133D", x"833D", x"0804", x"3347", x"43F7", x"1347", x"8347",  -- 040
        x"0806", x"3346", x"43F7", x"1346", x"8346", x"0347", x"43F6", x"13F5",  -- 048
        x"8345", x"03F4", x"834F", x"0345", x"834E", x"03F3", x"827A", x"C25E",  -- 056
        x"834D", x"43F7", x"8357", x"03F2", x"8356", x"03F1", x"8355", x"03FB",  -- 064
        x"835F", x"0345", x"43F0", x"8367", x"034D", x"43EF", x"836F", x"032F",  -- 072
        x"33EE", x"D056", x"0357", x"43FC", x"1357", x"8357", x"032F", x"33ED",  -- 080
        x"D069", x"0357", x"1357", x"8357", x"03EC", x"8356", x"03EB", x"8355",  -- 088
        x"03EA", x"835F", x"0367", x"43E9", x"1367", x"8367", x"036F", x"43E8",  -- 096
        x"836F", x"0808", x"D06E", x"03FD", x"336F", x"836F", x"0357", x"8812",  -- 104
        x"036F", x"8842", x"0346", x"43E7", x"13E6", x"434D", x"8377", x"0801",  -- 112
        x"4801", x"43E5", x"13E4", x"4807", x"837F", x"033F", x"43E3", x"13E2",  -- 120
        x"838F", x"03E6", x"838E", x"03FD", x"838D", x"838C", x"038D", x"33E1",  -- 128
        x"E182", x"037F", x"438E", x"1810", x"8337", x"038D", x"8803", x"0750",  -- 136
        x"1337", x"838B", x"038B", x"838A", x"8750", x"43FC", x"13FC", x"839F",  -- 144
        x"3748", x"E0B2", x"0299", x"828C", x"C27B", x"8337", x"038D", x"8803",  -- 152
        x"0337", x"8740", x"029A", x"828C", x"C27B", x"8337", x"038D", x"8803",  -- 160
        x"0337", x"8738", x"029B", x"828C", x"C27B", x"8337", x"038D", x"8803",  -- 168
        x"0337", x"8730", x"038D", x"8803", x"039F", x"8748", x"329C", x"E0C5",  -- 176
        x"039F", x"429D", x"139F", x"839E", x"029E", x"8298", x"C28D", x"329F",  -- 184
        x"D0C2", x"03FD", x"129F", x"839D", x"C0FA", x"039F", x"329C", x"8337",  -- 192
        x"42A0", x"1337", x"1810", x"839C", x"0809", x"E0D8", x"039C", x"839E",  -- 200
        x"02A1", x"8298", x"C28D", x"8337", x"029F", x"3337", x"839D", x"C0FA",  -- 208
        x"039C", x"43FA", x"839B", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 216
        x"1810", x"1810", x"1810", x"1810", x"1810", x"8337", x"039C", x"3337",  -- 224
        x"1810", x"1810", x"1810", x"1810", x"1810", x"839A", x"039B", x"8803",  -- 232
        x"07C0", x"839C", x"039B", x"12A2", x"8803", x"07C0", x"339C", x"439A",  -- 240
        x"139C", x"839D", x"038D", x"8803", x"0730", x"1810", x"1810", x"1810",  -- 248
        x"8337", x"0337", x"E104", x"42A3", x"83BF", x"42A4", x"12A5", x"8337",  -- 256
        x"038F", x"E10B", x"03FD", x"33E2", x"D10E", x"03FD", x"13E2", x"1810",  -- 264
        x"1810", x"1810", x"439D", x"4346", x"4337", x"839D", x"E118", x"42A3",  -- 272
        x"4377", x"42A6", x"838B", x"038D", x"8803", x"038B", x"8728", x"03FD",  -- 280
        x"83BE", x"83BD", x"0808", x"E129", x"039D", x"4367", x"839C", x"839A",  -- 288
        x"C148", x"038D", x"8803", x"0730", x"42A7", x"12A7", x"839B", x"8803",  -- 296
        x"039D", x"47A0", x"83BE", x"039B", x"12A8", x"8803", x"07A0", x"439D",  -- 304
        x"42A9", x"83BD", x"03BE", x"13BD", x"435F", x"839C", x"03BE", x"33BD",  -- 312
        x"435F", x"839A", x"03BE", x"42AA", x"83BE", x"03BD", x"42AA", x"83BD",  -- 320
        x"038C", x"8803", x"039C", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 328
        x"1810", x"8780", x"038C", x"12A2", x"836F", x"8803", x"039A", x"1810",  -- 336
        x"1810", x"1810", x"1810", x"1810", x"1810", x"8780", x"038D", x"8803",  -- 344
        x"0740", x"4356", x"13BE", x"1355", x"83BE", x"0738", x"42AB", x"13BD",  -- 352
        x"83BD", x"038C", x"8803", x"03BE", x"13BD", x"434D", x"8790", x"036F",  -- 360
        x"8803", x"03BE", x"33BD", x"434D", x"8790", x"038F", x"32AC", x"838F",  -- 368
        x"038E", x"12AD", x"838E", x"038C", x"13EE", x"838C", x"038D", x"12A2",  -- 376
        x"838D", x"C086", x"0390", x"8811", x"0380", x"1810", x"1328", x"880C",  -- 384
        x"0391", x"8811", x"0381", x"1810", x"1328", x"880C", x"0392", x"8811",  -- 392
        x"0382", x"1810", x"1329", x"880C", x"0393", x"8811", x"0383", x"1810",  -- 400
        x"1329", x"880C", x"0394", x"8811", x"0384", x"1810", x"132A", x"880C",  -- 408
        x"0395", x"8811", x"0385", x"1810", x"132A", x"880C", x"0396", x"8811",  -- 416
        x"0386", x"1810", x"132B", x"880C", x"0397", x"8811", x"0387", x"1810",  -- 424
        x"132B", x"880C", x"0398", x"8811", x"0388", x"1810", x"132C", x"880C",  -- 432
        x"0399", x"8811", x"0389", x"1810", x"132C", x"880C", x"033E", x"42AE",  -- 440
        x"13F7", x"8337", x"033E", x"32AF", x"D1C6", x"03FD", x"12AF", x"1810",  -- 448
        x"1810", x"1810", x"1810", x"3337", x"D1CE", x"03FD", x"1337", x"42B0",  -- 456
        x"8824", x"033E", x"42B1", x"12B2", x"836F", x"032F", x"33ED", x"D1DB",  -- 464
        x"036F", x"13EE", x"836F", x"032F", x"32A8", x"D1E1", x"036F", x"12A8",  -- 472
        x"836F", x"032F", x"32B3", x"D1E7", x"036F", x"13ED", x"836F", x"036F",  -- 480
        x"8818", x"033D", x"42B4", x"838A", x"43FA", x"838D", x"1810", x"1810",  -- 488
        x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 496
        x"8337", x"038A", x"3337", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 504
        x"838A", x"033D", x"32B5", x"D205", x"03FD", x"12B5", x"838B", x"42B6",  -- 512
        x"138B", x"1810", x"1810", x"1810", x"1810", x"1810", x"839B", x"038D",  -- 520
        x"8803", x"0768", x"839C", x"038D", x"12A2", x"8803", x"0768", x"339C",  -- 528
        x"438A", x"139C", x"33F8", x"439B", x"12B7", x"8881", x"038D", x"8803",  -- 536
        x"0760", x"839C", x"038D", x"12A2", x"8803", x"0760", x"339C", x"438A",  -- 544
        x"139C", x"439B", x"8841", x"038D", x"8803", x"0758", x"839C", x"038D",  -- 552
        x"12A2", x"8803", x"0758", x"339C", x"438A", x"139C", x"439B", x"8822",  -- 560
        x"032E", x"42AC", x"32B8", x"83BC", x"032E", x"43F7", x"83BB", x"034D",  -- 568
        x"43F7", x"83BA", x"03BC", x"43BC", x"132D", x"1335", x"83B9", x"03BC",  -- 576
        x"42B9", x"12BA", x"839B", x"03BC", x"43BA", x"839C", x"A000", x"03BC",  -- 584
        x"8806", x"1336", x"8805", x"03B9", x"8809", x"039C", x"8821", x"039B",  -- 592
        x"8814", x"03BC", x"13BB", x"83BC", x"C242", x"C25D", x"03FD", x"83B8",  -- 600
        x"02BB", x"83B7", x"03FD", x"33B7", x"E279", x"03B8", x"13B8", x"83B8",  -- 608
        x"034F", x"134F", x"334E", x"83B6", x"D272", x"834F", x"03B8", x"12A2",  -- 616
        x"83B8", x"C275", x"034F", x"134F", x"834F", x"03B7", x"32A2", x"83B7",  -- 624
        x"C262", x"03B8", x"C25E", x"03B5", x"1810", x"1810", x"13B5", x"12BC",  -- 632
        x"83B4", x"03B4", x"83B5", x"1810", x"1810", x"1810", x"1810", x"13B5",  -- 640
        x"12BD", x"83B4", x"03B4", x"83B5", x"C27B", x"039E", x"43FC", x"83FF",  -- 648
        x"03E8", x"33FF", x"83FE", x"039E", x"439E", x"43FE", x"1810", x"1810",  -- 656
        x"C28D", x"C09D", x"C0A5", x"C0AD", x"4F5C", x"4E74", x"C0BF", x"7FFF",  -- 664
        x"286C", x"C0D3", x"0001", x"8000", x"3A2A", x"45D0", x"00BB", x"0008",  -- 672
        x"0004", x"6666", x"1D90", x"0B40", x"1000", x"0852", x"599A", x"07FF",  -- 680
        x"0010", x"000A", x"0007", x"0006", x"17FE", x"028F", x"4800", x"0054",  -- 688
        x"4380", x"1E57", x"0FE0", x"000F", x"004D", x"3039", x"0000", x"0000",  -- 696
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 704
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 712
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 720
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 728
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
        x"2EE0", x"B1E0", x"0BB8", x"61A8", x"DCD8", x"0000", x"0000", x"0000",  -- 816
        x"C568", x"1F40", x"5208", x"9A70", x"0BB8", x"0000", x"0000", x"0000",  -- 824
        x"2328", x"ADF8", x"6590", x"F060", x"3A98", x"0000", x"0000", x"0000",  -- 832
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 840
        x"0000", x"6083", x"C106", x"2189", x"820C", x"0000", x"0000", x"0000",  -- 848
        x"FFF8", x"FFEF", x"FFF3", x"0006", x"001C", x"000F", x"FFF8", x"0000",  -- 856
        x"0018", x"0003", x"FFEF", x"FFED", x"FFFB", x"0013", x"0018", x"0000",  -- 864
        x"0032", x"0047", x"003C", x"0041", x"002B", x"0036", x"0032", x"0000",  -- 872
        x"7080", x"7080", x"7080", x"3F48", x"3F48", x"3F48", x"3F48", x"0000",  -- 880
        x"0080", x"0100", x"00C0", x"0120", x"0240", x"00F0", x"01E0", x"0000",  -- 888
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 896
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 904
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 912
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 920
        x"3FFF", x"3B20", x"2D41", x"187E", x"0000", x"E782", x"D2BF", x"C4E0",  -- 928
        x"C001", x"C4E0", x"D2BF", x"E782", x"0000", x"187E", x"2D41", x"3B20",  -- 936
        x"3FFF", x"3B20", x"2D41", x"187E", x"0000", x"0000", x"0000", x"0000",  -- 944
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 952
        x"7FFF", x"5B94", x"207B", x"E7F4", x"C494", x"BD7C", x"CE95", x"EC81",  -- 960
        x"0A28", x"1D8D", x"2277", x"1A8F", x"0B78", x"FBF5", x"F162", x"EE32",  -- 968
        x"F1C8", x"F95D", x"0174", x"0731", x"092B", x"0796", x"03CB", x"FF96",  -- 976
        x"FC7D", x"FB4B", x"FBF8", x"FDDB", x"000A", x"01B4", x"0269", x"0223",  -- 984
        x"0133", x"0005", x"0FFF", x"4FEC", x"015D", x"0DA6", x"3333", x"4CCD",  -- 992
        x"6000", x"2AAA", x"0216", x"1698", x"1068", x"0003", x"0002", x"003C",  -- 1000
        x"03D8", x"1E0C", x"15E0", x"C040", x"0389", x"06A4", x"1194", x"2000",  -- 1008
        x"0040", x"0200", x"0020", x"0190", x"4000", x"0000", x"0000", x"0000"   -- 1016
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

    signal s_s7, s_s9, s_s10, s_sdv : unsigned(0 downto 0) := "0";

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
    signal o_c_in : std_logic;
    signal o_a_in : std_logic;
    signal o_dx : std_logic;
    signal o_yy : std_logic;
    signal o_vy : std_logic;
    signal o_hb : std_logic;
    signal o_hr : std_logic;
    signal o_hw : std_logic;
    signal o_op : std_logic;
    signal o_ks : std_logic;
    signal o_ty : std_logic;

    -- the pixel pipeline
    signal p_sh : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_sy : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_cam : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_dx : unsigned(13 downto 0) := to_unsigned(0, 14);
    signal p_yy : unsigned(12 downto 0) := to_unsigned(0, 13);
    signal p_vy : unsigned(14 downto 0) := to_unsigned(0, 15);
    signal p_hb : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_hr : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_hw : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_op : unsigned(3 downto 0) := to_unsigned(0, 4);
    signal p_ks : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_ty : unsigned(6 downto 0) := to_unsigned(0, 7);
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
    signal n_x_wy : unsigned(7 downto 0) := (others => '0');
    signal w66 : unsigned(9 downto 0);
    signal w67 : unsigned(7 downto 0);
    signal n_x_wc : unsigned(7 downto 0) := (others => '0');
    signal w68 : unsigned(8 downto 0);
    signal w69 : unsigned(7 downto 0);
    signal n_xr : unsigned(23 downto 0) := (others => '0');
    signal n_cc : unsigned(14 downto 0) := (others => '0');
    signal r_c0_0 : unsigned(14 downto 0) := (others => '0');
    signal r_c0_1 : unsigned(14 downto 0) := (others => '0');
    signal r_c0_2 : unsigned(14 downto 0) := (others => '0');
    signal r_c0_3 : unsigned(14 downto 0) := (others => '0');
    signal r_c0_4 : unsigned(14 downto 0) := (others => '0');
    signal r_c0_5 : unsigned(14 downto 0) := (others => '0');
    signal r_c0_6 : unsigned(14 downto 0) := (others => '0');
    signal r_c0_7 : unsigned(14 downto 0) := (others => '0');
    signal r_c0_8 : unsigned(14 downto 0) := (others => '0');
    signal r_c0_9 : unsigned(14 downto 0) := (others => '0');
    signal n_d0 : unsigned(14 downto 0) := (others => '0');
    signal w70 : unsigned(13 downto 0);
    signal w71 : unsigned(15 downto 0);
    signal w72 : unsigned(14 downto 0);
    signal n_s0 : unsigned(0 downto 0) := (others => '0');
    signal n_d1 : unsigned(14 downto 0) := (others => '0');
    signal w73 : unsigned(12 downto 0);
    signal w74 : unsigned(16 downto 0);
    signal w75 : unsigned(15 downto 0);
    signal w76 : unsigned(14 downto 0);
    signal n_d1_d1 : unsigned(14 downto 0) := (others => '0');
    signal n_d1_d2 : unsigned(14 downto 0) := (others => '0');
    signal n_d1_d3 : unsigned(14 downto 0) := (others => '0');
    signal n_d1_d4 : unsigned(14 downto 0) := (others => '0');
    signal n_d1_d5 : unsigned(14 downto 0) := (others => '0');
    signal n_d1_d6 : unsigned(14 downto 0) := (others => '0');
    signal n_d1_d7 : unsigned(14 downto 0) := (others => '0');
    signal n_d1_d8 : unsigned(14 downto 0) := (others => '0');
    signal n_d1_d9 : unsigned(14 downto 0) := (others => '0');
    signal n_uu : unsigned(10 downto 0) := (others => '0');
    signal w77 : unsigned(0 downto 0);
    signal w78 : unsigned(0 downto 0);
    signal w79 : unsigned(14 downto 0);
    signal w80 : unsigned(13 downto 0);
    signal w81 : unsigned(2 downto 0);
    signal w82 : unsigned(0 downto 0);
    signal w83 : unsigned(10 downto 0);
    signal n_uu_d1 : unsigned(10 downto 0) := (others => '0');
    signal n_uu_d2 : unsigned(10 downto 0) := (others => '0');
    signal n_gv : unsigned(15 downto 0) := (others => '0');
    type t_gv is array (0 to 255) of std_logic_vector(15 downto 0);
    constant C_gv : t_gv := (
        "1111111110000001", "1111111110000011", "1111111110000101", "1111111110000111", "1111111110001001", "1111111100001100",
        "1111111100001110", "1111111010010000", "1111111000010010", "1111110110010100", "1111110010010110", "1111110000011000",
        "1111101110011010", "1111101010011100", "1111100110011110", "1111100010100000", "1111011110100001", "1111011010100011",
        "1111010110100101", "1111010010100111", "1111001100101001", "1111001000101011", "1111000010101100", "1110111100101110",
        "1110111000110000", "1110110010110001", "1110101100110011", "1110100100110100", "1110011110110110", "1110011000110111",
        "1110010000111001", "1110001010111010", "1110000010111100", "1101111010111101", "1101110010111110", "1101101100111111",
        "1101100101000001", "1101011101000010", "1101010011000011", "1101001011000100", "1101000011000101", "1100111011000110",
        "1100110001000111", "1100101001001000", "1100011111001000", "1100010111001001", "1100001101001010", "1100000101001011",
        "1011111011001011", "1011110001001100", "1011101001001100", "1011011111001101", "1011010101001101", "1011001011001110",
        "1011000001001110", "1010110111001111", "1010101111001111", "1010100101001111", "1010011011001111", "1010010001001111",
        "1010000111001111", "1001111101010000", "1001110011010000", "1001101001010000", "1001011111001111", "1001010101001111",
        "1001001011001111", "1001000001001111", "1000110111001111", "1000101101001111", "1000100011001110", "1000011001001110",
        "1000001111001110", "1000000111001101", "0111111101001101", "0111110011001100", "0111101001001100", "0111011111001011",
        "0111010111001011", "0111001101001010", "0111000011001010", "0110111011001001", "0110110001001000", "0110101001001000",
        "0110011111000111", "0110010111000110", "0110001101000110", "0110000101000101", "0101111101000100", "0101110101000011",
        "0101101011000011", "0101100011000010", "0101011011000001", "0101010011000000", "0101001010111111", "0101000010111110",
        "0100111010111101", "0100110010111101", "0100101100111100", "0100100100111011", "0100011100111010", "0100010100111001",
        "0100001110111000", "0100000110110111", "0100000000110110", "0011111010110101", "0011110010110100", "0011101100110011",
        "0011100110110010", "0011100000110001", "0011011010110001", "0011010100110000", "0011001110101111", "0011001000101110",
        "0011000010101101", "0010111100101100", "0010110110101011", "0010110010101010", "0010101100101001", "0010100110101000",
        "0010100010100111", "0010011100100110", "0010011000100110", "0010010100100101", "0010001110100100", "0010001010100011",
        "0010000110100010", "0010000010100001", "0001111110100001", "0001111010100000", "0001110110011111", "0001110010011110",
        "0001101110011101", "0001101010011101", "0001100110011100", "0001100100011011", "0001100000011010", "0001011100011010",
        "0001011010011001", "0001010110011000", "0001010100010111", "0001010000010111", "0001001110010110", "0001001010010110",
        "0001001000010101", "0001000110010100", "0001000010010100", "0001000000010011", "0000111110010010", "0000111100010010",
        "0000111010010001", "0000111000010001", "0000110100010000", "0000110010010000", "0000110000001111", "0000110000001111",
        "0000101110001110", "0000101100001110", "0000101010001101", "0000101000001101", "0000100110001100", "0000100100001100",
        "0000100100001100", "0000100010001011", "0000100000001011", "0000100000001010", "0000011110001010", "0000011100001010",
        "0000011100001001", "0000011010001001", "0000011010001001", "0000011000001000", "0000011000001000", "0000010110001000",
        "0000010110000111", "0000010100000111", "0000010100000111", "0000010010000111", "0000010010000110", "0000010000000110",
        "0000010000000110", "0000010000000110", "0000001110000101", "0000001110000101", "0000001110000101", "0000001100000101",
        "0000001100000101", "0000001100000100", "0000001100000100", "0000001010000100", "0000001010000100", "0000001010000100",
        "0000001010000011", "0000001000000011", "0000001000000011", "0000001000000011", "0000001000000011", "0000001000000011",
        "0000000110000011", "0000000110000011", "0000000110000010", "0000000110000010", "0000000110000010", "0000000110000010",
        "0000000100000010", "0000000100000010", "0000000100000010", "0000000100000010", "0000000100000010", "0000000100000010",
        "0000000100000010", "0000000100000001", "0000000100000001", "0000000100000001", "0000000010000001", "0000000010000001",
        "0000000010000001", "0000000010000001", "0000000010000001", "0000000010000001", "0000000010000001", "0000000010000001",
        "0000000010000001", "0000000010000001", "0000000010000001", "0000000010000001", "0000000010000001", "0000000010000001",
        "0000000010000001", "0000000010000001", "0000000010000001", "0000000010000001", "0000000010000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000",
        "0000000000000000", "0000000000000000", "0000000000000000", "0000000000000000");
    signal q_gv : unsigned(15 downto 0) := (others => '0');
    signal w84 : unsigned(7 downto 0);
    signal n_gv_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_gv_d2 : unsigned(15 downto 0) := (others => '0');
    signal n_gv_d3 : unsigned(15 downto 0) := (others => '0');
    signal n_gv_d4 : unsigned(15 downto 0) := (others => '0');
    signal n_gm_0 : unsigned(9 downto 0) := (others => '0');
    signal w85 : unsigned(6 downto 0);
    signal w86 : unsigned(2 downto 0);
    signal w87 : unsigned(9 downto 0);
    signal n_g0 : unsigned(10 downto 0) := (others => '0');
    signal w88 : unsigned(8 downto 0);
    signal w89 : unsigned(10 downto 0);
    signal w90 : unsigned(4 downto 0);
    signal w91 : unsigned(11 downto 0);
    signal w92 : unsigned(10 downto 0);
    signal n_g0_d1 : unsigned(10 downto 0) := (others => '0');
    signal n_g0_d2 : unsigned(10 downto 0) := (others => '0');
    signal n_s1 : unsigned(0 downto 0) := (others => '0');
    signal n_gp : unsigned(9 downto 0) := (others => '0');
    signal w93 : unsigned(9 downto 0);
    signal w94 : unsigned(9 downto 0);
    signal w95 : unsigned(9 downto 0);
    signal n_w_0 : unsigned(13 downto 0) := (others => '0');
    signal w96 : unsigned(9 downto 0);
    signal w97 : unsigned(3 downto 0);
    signal w98 : unsigned(13 downto 0);
    signal n_w_1 : unsigned(13 downto 0) := (others => '0');
    signal w99 : unsigned(3 downto 0);
    signal w100 : unsigned(13 downto 0);
    signal n_w_2 : unsigned(11 downto 0) := (others => '0');
    signal w101 : unsigned(1 downto 0);
    signal w102 : unsigned(11 downto 0);
    signal n_w_2_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_l_0 : unsigned(11 downto 0) := (others => '0');
    signal w103 : unsigned(7 downto 0);
    signal w104 : unsigned(6 downto 0);
    signal w105 : unsigned(3 downto 0);
    signal w106 : unsigned(11 downto 0);
    signal n_l_1 : unsigned(10 downto 0) := (others => '0');
    signal w107 : unsigned(2 downto 0);
    signal w108 : unsigned(10 downto 0);
    signal n_w_s34 : unsigned(17 downto 0) := (others => '0');
    signal w109 : unsigned(17 downto 0);
    signal w110 : unsigned(17 downto 0);
    signal n_l : unsigned(9 downto 0) := (others => '0');
    signal w111 : unsigned(14 downto 0);
    signal w112 : unsigned(14 downto 0);
    signal w113 : unsigned(9 downto 0);
    signal n_w : unsigned(9 downto 0) := (others => '0');
    signal w114 : unsigned(19 downto 0);
    signal w115 : unsigned(19 downto 0);
    signal w116 : unsigned(9 downto 0);
    signal n_ls : unsigned(10 downto 0) := (others => '0');
    signal w117 : unsigned(10 downto 0);
    signal w118 : unsigned(0 downto 0);
    signal w119 : unsigned(10 downto 0);
    signal n_aa : unsigned(6 downto 0) := (others => '0');
    signal n_pm : unsigned(10 downto 0) := (others => '0');
    signal w120 : unsigned(10 downto 0);
    signal n_pp : unsigned(9 downto 0) := (others => '0');
    signal r_a0_0 : unsigned(16 downto 0) := (others => '0');
    signal r_a0_1 : unsigned(16 downto 0) := (others => '0');
    signal r_a0_2 : unsigned(16 downto 0) := (others => '0');
    signal r_a0_3 : unsigned(16 downto 0) := (others => '0');
    signal r_a0_4 : unsigned(16 downto 0) := (others => '0');
    signal r_a0_5 : unsigned(16 downto 0) := (others => '0');
    signal r_a0_6 : unsigned(16 downto 0) := (others => '0');
    signal r_a0_7 : unsigned(16 downto 0) := (others => '0');
    signal r_a0_8 : unsigned(16 downto 0) := (others => '0');
    signal r_a0_9 : unsigned(16 downto 0) := (others => '0');
    signal n_tm : unsigned(7 downto 0) := (others => '0');
    signal w121 : unsigned(6 downto 0);
    signal w122 : unsigned(7 downto 0);
    signal w123 : unsigned(7 downto 0);
    signal n_p6 : unsigned(5 downto 0) := (others => '0');
    signal n_al_0 : unsigned(12 downto 0) := (others => '0');
    signal w124 : unsigned(8 downto 0);
    signal w125 : unsigned(3 downto 0);
    signal w126 : unsigned(12 downto 0);
    signal n_al_1 : unsigned(11 downto 0) := (others => '0');
    signal w127 : unsigned(2 downto 0);
    signal w128 : unsigned(11 downto 0);
    signal n_pr_0 : unsigned(14 downto 0) := (others => '0');
    signal w129 : unsigned(3 downto 0);
    signal w130 : unsigned(14 downto 0);
    signal n_pr_1 : unsigned(14 downto 0) := (others => '0');
    signal w131 : unsigned(3 downto 0);
    signal w132 : unsigned(14 downto 0);
    signal n_pr_2 : unsigned(11 downto 0) := (others => '0');
    signal w133 : unsigned(1 downto 0);
    signal w134 : unsigned(11 downto 0);
    signal n_pr_2_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_tp_0 : unsigned(11 downto 0) := (others => '0');
    signal w135 : unsigned(3 downto 0);
    signal w136 : unsigned(11 downto 0);
    signal n_tp_1 : unsigned(8 downto 0) := (others => '0');
    signal w137 : unsigned(1 downto 0);
    signal w138 : unsigned(8 downto 0);
    signal n_al : unsigned(9 downto 0) := (others => '0');
    signal w139 : unsigned(15 downto 0);
    signal w140 : unsigned(15 downto 0);
    signal w141 : unsigned(9 downto 0);
    signal n_al_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_al_d2 : unsigned(9 downto 0) := (others => '0');
    signal n_al_d3 : unsigned(9 downto 0) := (others => '0');
    signal n_al_d4 : unsigned(9 downto 0) := (others => '0');
    signal n_pr_s45 : unsigned(18 downto 0) := (others => '0');
    signal w142 : unsigned(18 downto 0);
    signal w143 : unsigned(18 downto 0);
    signal n_tp : unsigned(7 downto 0) := (others => '0');
    signal w144 : unsigned(12 downto 0);
    signal w145 : unsigned(13 downto 0);
    signal w146 : unsigned(7 downto 0);
    signal n_pr : unsigned(13 downto 0) := (others => '0');
    signal w147 : unsigned(19 downto 0);
    signal w148 : unsigned(20 downto 0);
    signal w149 : unsigned(13 downto 0);
    signal n_tt : unsigned(13 downto 0) := (others => '0');
    signal w150 : unsigned(6 downto 0);
    signal n_tt_a, n_tt_p : unsigned(9 downto 0) := (others => '0');      -- the sum so far, the block before
    signal n_tt_g : unsigned(10 downto 0) := (others => '0');            -- how much more the block had than the one before it
    signal n_tt_n : unsigned(3 downto 0) := (others => '0');
    signal n_da : unsigned(18 downto 0) := (others => '0');
    signal n_da_a, n_da_p : unsigned(14 downto 0) := (others => '0');      -- the sum so far, the block before
    signal n_da_g : unsigned(15 downto 0) := (others => '0');            -- how much more the block had than the one before it
    signal n_da_n : unsigned(3 downto 0) := (others => '0');
    signal n_db : unsigned(18 downto 0) := (others => '0');
    signal n_db_a, n_db_p : unsigned(14 downto 0) := (others => '0');      -- the sum so far, the block before
    signal n_db_g : unsigned(15 downto 0) := (others => '0');            -- how much more the block had than the one before it
    signal n_db_n : unsigned(3 downto 0) := (others => '0');
    signal n_sm_0 : unsigned(14 downto 0) := (others => '0');
    signal w151 : unsigned(10 downto 0);
    signal w152 : unsigned(3 downto 0);
    signal w153 : unsigned(14 downto 0);
    signal n_sm_1 : unsigned(11 downto 0) := (others => '0');
    signal w154 : unsigned(1 downto 0);
    signal w155 : unsigned(11 downto 0);
    signal n_su : unsigned(14 downto 0) := (others => '0');
    signal w156 : unsigned(19 downto 0);
    signal w157 : unsigned(14 downto 0);
    signal n_su_d1 : unsigned(14 downto 0) := (others => '0');
    signal n_sv0 : unsigned(13 downto 0) := (others => '0');
    signal w158 : unsigned(19 downto 0);
    signal w159 : unsigned(13 downto 0);
    signal n_ma : unsigned(12 downto 0) := (others => '0');
    signal w160 : unsigned(0 downto 0);
    signal w161 : unsigned(18 downto 0);
    signal w162 : unsigned(17 downto 0);
    signal w163 : unsigned(12 downto 0);
    signal n_ma_d1 : unsigned(12 downto 0) := (others => '0');
    signal n_mb : unsigned(12 downto 0) := (others => '0');
    signal w164 : unsigned(0 downto 0);
    signal w165 : unsigned(18 downto 0);
    signal w166 : unsigned(17 downto 0);
    signal w167 : unsigned(12 downto 0);
    signal n_mb_d1 : unsigned(12 downto 0) := (others => '0');
    signal n_sm : unsigned(11 downto 0) := (others => '0');
    signal w168 : unsigned(15 downto 0);
    signal w169 : unsigned(15 downto 0);
    signal w170 : unsigned(11 downto 0);
    signal n_la : unsigned(13 downto 0) := (others => '0');
    signal w171 : unsigned(8 downto 0);
    signal n_la_a, n_la_p : unsigned(9 downto 0) := (others => '0');      -- the sum so far, the block before
    signal n_la_g : unsigned(10 downto 0) := (others => '0');            -- how much more the block had than the one before it
    signal n_la_n : unsigned(3 downto 0) := (others => '0');
    signal n_lb : unsigned(13 downto 0) := (others => '0');
    signal n_lb_a, n_lb_p : unsigned(9 downto 0) := (others => '0');      -- the sum so far, the block before
    signal n_lb_g : unsigned(10 downto 0) := (others => '0');            -- how much more the block had than the one before it
    signal n_lb_n : unsigned(3 downto 0) := (others => '0');
    signal n_sv : unsigned(15 downto 0) := (others => '0');
    signal w172 : unsigned(14 downto 0);
    signal w173 : unsigned(14 downto 0);
    signal w174 : unsigned(15 downto 0);
    signal w175 : unsigned(12 downto 0);
    signal w176 : unsigned(0 downto 0);
    signal w177 : unsigned(12 downto 0);
    signal w178 : unsigned(0 downto 0);
    signal w179 : unsigned(16 downto 0);
    signal w180 : unsigned(15 downto 0);
    signal n_up : unsigned(24 downto 0) := (others => '0');
    signal n_up_i : unsigned(13 downto 0) := (others => '0');
    signal n_mlt : unsigned(0 downto 0) := (others => '0');
    signal w181 : unsigned(0 downto 0);
    signal n_xoxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_ss : unsigned(5 downto 0) := (others => '0');
    signal w182 : unsigned(0 downto 0);
    signal w183 : unsigned(5 downto 0);
    signal n_ss_d1 : unsigned(5 downto 0) := (others => '0');
    signal n_ss_d2 : unsigned(5 downto 0) := (others => '0');
    signal n_ss_d3 : unsigned(5 downto 0) := (others => '0');
    signal n_u : unsigned(15 downto 0) := (others => '0');
    signal w184 : unsigned(14 downto 0);
    signal w185 : unsigned(15 downto 0);
    signal n_v : unsigned(15 downto 0) := (others => '0');
    signal w186 : unsigned(15 downto 0);
    signal n_xo : unsigned(1 downto 0) := (others => '0');
    signal n_xox : unsigned(1 downto 0) := (others => '0');
    signal n_mx : unsigned(12 downto 0) := (others => '0');
    signal w187 : unsigned(12 downto 0);
    signal n_mn : unsigned(12 downto 0) := (others => '0');
    signal w188 : unsigned(12 downto 0);
    signal n_l6a : unsigned(5 downto 0) := (others => '0');
    signal w189 : unsigned(9 downto 0);
    signal w190 : unsigned(0 downto 0);
    signal w191 : unsigned(0 downto 0);
    signal w192 : unsigned(1 downto 0);
    signal w193 : unsigned(9 downto 0);
    signal w194 : unsigned(7 downto 0);
    signal w195 : unsigned(0 downto 0);
    signal w196 : unsigned(5 downto 0);
    signal n_l6b : unsigned(5 downto 0) := (others => '0');
    signal w197 : unsigned(9 downto 0);
    signal w198 : unsigned(9 downto 0);
    signal w199 : unsigned(7 downto 0);
    signal w200 : unsigned(0 downto 0);
    signal w201 : unsigned(5 downto 0);
    signal n_gl0 : unsigned(9 downto 0) := (others => '0');
    signal w202 : unsigned(9 downto 0);
    signal w203 : unsigned(5 downto 0);
    signal w204 : unsigned(9 downto 0);
    signal n_c_u : unsigned(13 downto 0) := (others => '0');
    signal w205 : unsigned(14 downto 0);
    signal w206 : unsigned(12 downto 0);
    signal w207 : unsigned(1 downto 0);
    signal w208 : unsigned(0 downto 0);
    signal w209 : unsigned(3 downto 0);
    signal w210 : unsigned(2 downto 0);
    signal w211 : unsigned(14 downto 0);
    signal w212 : unsigned(13 downto 0);
    signal n_c_v : unsigned(13 downto 0) := (others => '0');
    signal w213 : unsigned(14 downto 0);
    signal w214 : unsigned(12 downto 0);
    signal w215 : unsigned(1 downto 0);
    signal w216 : unsigned(0 downto 0);
    signal w217 : unsigned(3 downto 0);
    signal w218 : unsigned(2 downto 0);
    signal w219 : unsigned(14 downto 0);
    signal w220 : unsigned(13 downto 0);
    signal n_c_cu : unsigned(12 downto 0) := (others => '0');
    signal w221 : unsigned(11 downto 0);
    signal w222 : unsigned(1 downto 0);
    signal w223 : unsigned(0 downto 0);
    signal w224 : unsigned(4 downto 0);
    signal w225 : unsigned(3 downto 0);
    signal w226 : unsigned(13 downto 0);
    signal w227 : unsigned(12 downto 0);
    signal n_c_cv : unsigned(11 downto 0) := (others => '0');
    signal w228 : unsigned(10 downto 0);
    signal w229 : unsigned(2 downto 0);
    signal w230 : unsigned(0 downto 0);
    signal w231 : unsigned(4 downto 0);
    signal w232 : unsigned(4 downto 0);
    signal w233 : unsigned(12 downto 0);
    signal w234 : unsigned(11 downto 0);
    signal n_h : unsigned(12 downto 0) := (others => '0');
    signal w235 : unsigned(11 downto 0);
    signal w236 : unsigned(12 downto 0);
    signal n_gx : unsigned(15 downto 0) := (others => '0');
    signal w237 : unsigned(12 downto 0);
    signal w238 : unsigned(12 downto 0);
    signal w239 : unsigned(5 downto 0);
    signal w240 : unsigned(12 downto 0);
    signal w241 : unsigned(15 downto 0);
    signal n_gy : unsigned(14 downto 0) := (others => '0');
    signal w242 : unsigned(11 downto 0);
    signal w243 : unsigned(14 downto 0);
    signal w244 : unsigned(15 downto 0);
    signal w245 : unsigned(14 downto 0);
    signal n_sl : unsigned(5 downto 0) := (others => '0');
    signal w246 : unsigned(0 downto 0);
    signal w247 : unsigned(5 downto 0);
    signal w248 : unsigned(4 downto 0);
    signal w249 : unsigned(0 downto 0);
    signal w250 : unsigned(5 downto 0);
    signal w251 : unsigned(4 downto 0);
    signal w252 : unsigned(5 downto 0);
    signal n_gl : unsigned(6 downto 0) := (others => '0');
    signal w253 : unsigned(0 downto 0);
    signal w254 : unsigned(1 downto 0);
    signal w255 : unsigned(0 downto 0);
    signal w256 : unsigned(6 downto 0);
    signal n_xoxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_spa : unsigned(3 downto 0) := (others => '0');
    signal w257 : unsigned(3 downto 0);
    signal n_spb : unsigned(3 downto 0) := (others => '0');
    signal w258 : unsigned(3 downto 0);
    signal n_c_ve : unsigned(5 downto 0) := (others => '0');
    signal w259 : unsigned(11 downto 0);
    signal w260 : unsigned(5 downto 0);
    signal w261 : unsigned(5 downto 0);
    signal w262 : unsigned(0 downto 0);
    signal w263 : unsigned(0 downto 0);
    signal w264 : unsigned(6 downto 0);
    signal w265 : unsigned(5 downto 0);
    signal w266 : unsigned(5 downto 0);
    signal n_c_vo : unsigned(5 downto 0) := (others => '0');
    signal w267 : unsigned(5 downto 0);
    signal w268 : unsigned(5 downto 0);
    signal n_c_vf : unsigned(4 downto 0) := (others => '0');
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
    signal n_c_vf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_ue : unsigned(5 downto 0) := (others => '0');
    signal w279 : unsigned(11 downto 0);
    signal w280 : unsigned(5 downto 0);
    signal w281 : unsigned(5 downto 0);
    signal w282 : unsigned(0 downto 0);
    signal w283 : unsigned(0 downto 0);
    signal w284 : unsigned(6 downto 0);
    signal w285 : unsigned(5 downto 0);
    signal w286 : unsigned(5 downto 0);
    signal n_c_uo : unsigned(5 downto 0) := (others => '0');
    signal w287 : unsigned(5 downto 0);
    signal w288 : unsigned(5 downto 0);
    signal n_c_uf : unsigned(4 downto 0) := (others => '0');
    signal w289 : unsigned(0 downto 0);
    signal w290 : unsigned(6 downto 0);
    signal w291 : unsigned(6 downto 0);
    signal w292 : unsigned(0 downto 0);
    signal w293 : unsigned(3 downto 0);
    signal w294 : unsigned(3 downto 0);
    signal w295 : unsigned(0 downto 0);
    signal w296 : unsigned(3 downto 0);
    signal w297 : unsigned(0 downto 0);
    signal w298 : unsigned(4 downto 0);
    signal n_c_uf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qe : unsigned(3 downto 0) := (others => '0');
    signal w299 : unsigned(9 downto 0);
    signal w300 : unsigned(3 downto 0);
    signal w301 : unsigned(3 downto 0);
    signal w302 : unsigned(0 downto 0);
    signal w303 : unsigned(0 downto 0);
    signal w304 : unsigned(4 downto 0);
    signal w305 : unsigned(3 downto 0);
    signal w306 : unsigned(3 downto 0);
    signal n_c_qo : unsigned(3 downto 0) := (others => '0');
    signal w307 : unsigned(3 downto 0);
    signal w308 : unsigned(3 downto 0);
    signal n_c_qf : unsigned(4 downto 0) := (others => '0');
    signal w309 : unsigned(0 downto 0);
    signal w310 : unsigned(4 downto 0);
    signal w311 : unsigned(4 downto 0);
    signal w312 : unsigned(0 downto 0);
    signal w313 : unsigned(3 downto 0);
    signal w314 : unsigned(3 downto 0);
    signal w315 : unsigned(0 downto 0);
    signal w316 : unsigned(3 downto 0);
    signal w317 : unsigned(0 downto 0);
    signal w318 : unsigned(4 downto 0);
    signal n_c_qf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pe : unsigned(4 downto 0) := (others => '0');
    signal w319 : unsigned(10 downto 0);
    signal w320 : unsigned(4 downto 0);
    signal w321 : unsigned(4 downto 0);
    signal w322 : unsigned(0 downto 0);
    signal w323 : unsigned(0 downto 0);
    signal w324 : unsigned(5 downto 0);
    signal w325 : unsigned(4 downto 0);
    signal w326 : unsigned(4 downto 0);
    signal n_c_po : unsigned(4 downto 0) := (others => '0');
    signal w327 : unsigned(4 downto 0);
    signal w328 : unsigned(4 downto 0);
    signal n_c_pf : unsigned(4 downto 0) := (others => '0');
    signal w329 : unsigned(0 downto 0);
    signal w330 : unsigned(5 downto 0);
    signal w331 : unsigned(5 downto 0);
    signal w332 : unsigned(0 downto 0);
    signal w333 : unsigned(3 downto 0);
    signal w334 : unsigned(3 downto 0);
    signal w335 : unsigned(0 downto 0);
    signal w336 : unsigned(3 downto 0);
    signal w337 : unsigned(0 downto 0);
    signal w338 : unsigned(4 downto 0);
    signal n_c_pf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_m : unsigned(3 downto 0) := (others => '0');
    signal w339 : unsigned(0 downto 0);
    signal w340 : unsigned(10 downto 0);
    signal w341 : unsigned(6 downto 0);
    signal w342 : unsigned(0 downto 0);
    signal w343 : unsigned(3 downto 0);
    signal n_m_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_m_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_m_d3 : unsigned(3 downto 0) := (others => '0');
    signal n_m_d4 : unsigned(3 downto 0) := (others => '0');
    signal n_m_d5 : unsigned(3 downto 0) := (others => '0');
    signal n_m_d6 : unsigned(3 downto 0) := (others => '0');
    signal n_m_d7 : unsigned(3 downto 0) := (others => '0');
    signal n_m_d8 : unsigned(3 downto 0) := (others => '0');
    signal n_m_d9 : unsigned(3 downto 0) := (others => '0');
    signal n_m_d10 : unsigned(3 downto 0) := (others => '0');
    signal n_gxm : unsigned(4 downto 0) := (others => '0');
    signal w344 : unsigned(0 downto 0);
    signal w345 : unsigned(8 downto 0);
    signal w346 : unsigned(0 downto 0);
    signal w347 : unsigned(8 downto 0);
    signal w348 : unsigned(7 downto 0);
    signal w349 : unsigned(2 downto 0);
    signal w350 : unsigned(0 downto 0);
    signal w351 : unsigned(4 downto 0);
    signal n_gym : unsigned(4 downto 0) := (others => '0');
    signal w352 : unsigned(0 downto 0);
    signal w353 : unsigned(8 downto 0);
    signal w354 : unsigned(0 downto 0);
    signal w355 : unsigned(8 downto 0);
    signal w356 : unsigned(7 downto 0);
    signal w357 : unsigned(2 downto 0);
    signal w358 : unsigned(0 downto 0);
    signal w359 : unsigned(4 downto 0);
    signal n_di : unsigned(4 downto 0) := (others => '0');
    signal w360 : unsigned(5 downto 0);
    signal w361 : unsigned(4 downto 0);
    signal w362 : unsigned(0 downto 0);
    signal w363 : unsigned(0 downto 0);
    signal w364 : unsigned(4 downto 0);
    signal n_gw : unsigned(7 downto 0) := (others => '0');
    signal w365 : unsigned(6 downto 0);
    signal w366 : unsigned(6 downto 0);
    signal w367 : unsigned(3 downto 0);
    signal w368 : unsigned(7 downto 0);
    signal n_g1 : unsigned(9 downto 0) := (others => '0');
    signal w369 : unsigned(7 downto 0);
    signal w370 : unsigned(7 downto 0);
    signal w371 : unsigned(0 downto 0);
    signal w372 : unsigned(7 downto 0);
    signal w373 : unsigned(0 downto 0);
    signal w374 : unsigned(10 downto 0);
    signal w375 : unsigned(9 downto 0);
    signal n_sp_0 : unsigned(7 downto 0) := (others => '0');
    signal w376 : unsigned(7 downto 0);
    signal n_xoxx : unsigned(1 downto 0) := (others => '0');
    signal n_gg : unsigned(4 downto 0) := (others => '0');
    signal w377 : unsigned(0 downto 0);
    signal w378 : unsigned(4 downto 0);
    signal n_rg : unsigned(3 downto 0) := (others => '0');
    signal w379 : unsigned(6 downto 0);
    signal w380 : unsigned(8 downto 0);
    signal w381 : unsigned(0 downto 0);
    signal w382 : unsigned(3 downto 0);
    signal w383 : unsigned(0 downto 0);
    signal w384 : unsigned(3 downto 0);
    signal w385 : unsigned(0 downto 0);
    signal w386 : unsigned(3 downto 0);
    signal n_rg_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_rg_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_g2 : unsigned(7 downto 0) := (others => '0');
    signal w387 : unsigned(0 downto 0);
    signal w388 : unsigned(5 downto 0);
    signal w389 : unsigned(4 downto 0);
    signal w390 : unsigned(9 downto 0);
    signal w391 : unsigned(0 downto 0);
    signal w392 : unsigned(0 downto 0);
    signal w393 : unsigned(0 downto 0);
    signal w394 : unsigned(7 downto 0);
    signal n_g2_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_g2_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_g2_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_g2_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_g2_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_g2_d6 : unsigned(7 downto 0) := (others => '0');
    signal n_g2_d7 : unsigned(7 downto 0) := (others => '0');
    signal n_g2_d8 : unsigned(7 downto 0) := (others => '0');
    signal n_g2_d9 : unsigned(7 downto 0) := (others => '0');
    signal n_g2_d10 : unsigned(7 downto 0) := (others => '0');
    signal n_g2_d11 : unsigned(7 downto 0) := (others => '0');
    signal n_g2_d12 : unsigned(7 downto 0) := (others => '0');
    signal n_g2_d13 : unsigned(7 downto 0) := (others => '0');
    signal n_g2_d14 : unsigned(7 downto 0) := (others => '0');
    signal n_g2_d15 : unsigned(7 downto 0) := (others => '0');
    signal n_sadd : unsigned(7 downto 0) := (others => '0');
    signal w395 : unsigned(6 downto 0);
    signal w396 : unsigned(0 downto 0);
    signal w397 : unsigned(0 downto 0);
    signal w398 : unsigned(4 downto 0);
    signal w399 : unsigned(7 downto 0);
    signal n_sadd_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_sadd_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_sadd_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_sadd_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_sadd_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_sadd_d6 : unsigned(7 downto 0) := (others => '0');
    signal n_sadd_d7 : unsigned(7 downto 0) := (others => '0');
    signal n_sadd_d8 : unsigned(7 downto 0) := (others => '0');
    signal n_sadd_d9 : unsigned(7 downto 0) := (others => '0');
    signal n_sadd_d10 : unsigned(7 downto 0) := (others => '0');
    signal n_sadd_d11 : unsigned(7 downto 0) := (others => '0');
    signal n_sadd_d12 : unsigned(7 downto 0) := (others => '0');
    signal n_sadd_d13 : unsigned(7 downto 0) := (others => '0');
    signal n_sadd_d14 : unsigned(7 downto 0) := (others => '0');
    signal n_sadd_d15 : unsigned(7 downto 0) := (others => '0');
    signal n_st00 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st01 : unsigned(3 downto 0) := (others => '0');
    signal n_st10 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st11 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00 : unsigned(3 downto 0) := (others => '0');
    signal w400 : unsigned(0 downto 0);
    signal n_sc00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc01 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc11 : unsigned(3 downto 0) := (others => '0');
    signal n_ln : unsigned(1 downto 0) := (others => '0');
    signal w401 : unsigned(5 downto 0);
    signal w402 : unsigned(0 downto 0);
    signal w403 : unsigned(2 downto 0);
    signal w404 : unsigned(0 downto 0);
    signal w405 : unsigned(1 downto 0);
    signal n_l_yd0 : unsigned(4 downto 0) := (others => '0');
    signal w406 : unsigned(4 downto 0);
    signal n_l_yd1 : unsigned(4 downto 0) := (others => '0');
    signal w407 : unsigned(4 downto 0);
    signal n_l_cd0 : unsigned(4 downto 0) := (others => '0');
    signal w408 : unsigned(4 downto 0);
    signal n_l_cd1 : unsigned(4 downto 0) := (others => '0');
    signal w409 : unsigned(4 downto 0);
    signal n_og_0 : unsigned(7 downto 0) := (others => '0');
    signal w410 : unsigned(3 downto 0);
    signal w411 : unsigned(7 downto 0);
    signal n_l_ym0 : unsigned(8 downto 0) := (others => '0');
    signal w412 : unsigned(9 downto 0);
    signal w413 : unsigned(8 downto 0);
    signal n_l_ym1 : unsigned(8 downto 0) := (others => '0');
    signal w414 : unsigned(9 downto 0);
    signal w415 : unsigned(8 downto 0);
    signal n_l_cm0 : unsigned(8 downto 0) := (others => '0');
    signal w416 : unsigned(9 downto 0);
    signal w417 : unsigned(8 downto 0);
    signal n_l_cm1 : unsigned(8 downto 0) := (others => '0');
    signal w418 : unsigned(9 downto 0);
    signal w419 : unsigned(8 downto 0);
    signal n_oo : unsigned(3 downto 0) := (others => '0');
    signal w420 : unsigned(3 downto 0);
    signal w421 : unsigned(0 downto 0);
    signal w422 : unsigned(3 downto 0);
    signal n_oo_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_oo_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_oo_d3 : unsigned(3 downto 0) := (others => '0');
    signal n_oo_d4 : unsigned(3 downto 0) := (others => '0');
    signal n_oo_d5 : unsigned(3 downto 0) := (others => '0');
    signal n_oo_d6 : unsigned(3 downto 0) := (others => '0');
    signal n_oo_d7 : unsigned(3 downto 0) := (others => '0');
    signal n_oo_d8 : unsigned(3 downto 0) := (others => '0');
    signal n_oo_d9 : unsigned(3 downto 0) := (others => '0');
    signal n_oo_d10 : unsigned(3 downto 0) := (others => '0');
    signal n_oo_d11 : unsigned(3 downto 0) := (others => '0');
    signal n_l_yh0 : unsigned(7 downto 0) := (others => '0');
    signal w423 : unsigned(7 downto 0);
    signal w424 : unsigned(9 downto 0);
    signal w425 : unsigned(7 downto 0);
    signal n_l_yh0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh1 : unsigned(7 downto 0) := (others => '0');
    signal w426 : unsigned(7 downto 0);
    signal w427 : unsigned(9 downto 0);
    signal w428 : unsigned(7 downto 0);
    signal n_l_ch0 : unsigned(7 downto 0) := (others => '0');
    signal w429 : unsigned(7 downto 0);
    signal w430 : unsigned(9 downto 0);
    signal w431 : unsigned(7 downto 0);
    signal n_l_ch0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch1 : unsigned(7 downto 0) := (others => '0');
    signal w432 : unsigned(7 downto 0);
    signal w433 : unsigned(9 downto 0);
    signal w434 : unsigned(7 downto 0);
    signal n_l_ye : unsigned(8 downto 0) := (others => '0');
    signal w435 : unsigned(8 downto 0);
    signal n_l_ce : unsigned(8 downto 0) := (others => '0');
    signal w436 : unsigned(8 downto 0);
    signal n_l_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w437 : unsigned(2 downto 0);
    signal w438 : unsigned(11 downto 0);
    signal n_l_yg_1 : unsigned(10 downto 0) := (others => '0');
    signal w439 : unsigned(1 downto 0);
    signal w440 : unsigned(10 downto 0);
    signal n_l_cg_0 : unsigned(11 downto 0) := (others => '0');
    signal w441 : unsigned(2 downto 0);
    signal w442 : unsigned(11 downto 0);
    signal n_l_cg_1 : unsigned(10 downto 0) := (others => '0');
    signal w443 : unsigned(1 downto 0);
    signal w444 : unsigned(10 downto 0);
    signal n_l_yg : unsigned(8 downto 0) := (others => '0');
    signal w445 : unsigned(13 downto 0);
    signal w446 : unsigned(13 downto 0);
    signal w447 : unsigned(8 downto 0);
    signal n_l_cg : unsigned(8 downto 0) := (others => '0');
    signal w448 : unsigned(13 downto 0);
    signal w449 : unsigned(13 downto 0);
    signal w450 : unsigned(8 downto 0);
    signal n_l_y : unsigned(7 downto 0) := (others => '0');
    signal w451 : unsigned(9 downto 0);
    signal w452 : unsigned(7 downto 0);
    signal n_l_c : unsigned(7 downto 0) := (others => '0');
    signal w453 : unsigned(9 downto 0);
    signal w454 : unsigned(7 downto 0);
    signal n_lv : unsigned(15 downto 0) := (others => '0');
    type t_lr is array (0 to 255) of std_logic_vector(15 downto 0);
    signal r_lr : t_lr := (others => (others => '0'));
    signal q_lr : std_logic_vector(15 downto 0) := (others => '0');
    attribute no_rw_check of r_lr : signal is true;
    signal s_lw : unsigned(7 downto 0) := (others => '0');
    signal s_lr : unsigned(6 downto 0) := (others => '0');
    signal s_lo : unsigned(0 downto 0) := "0";
    signal n_lv_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_lv_d2 : unsigned(15 downto 0) := (others => '0');
    signal n_my : unsigned(8 downto 0) := (others => '0');
    signal w455 : unsigned(7 downto 0);
    signal w456 : unsigned(8 downto 0);
    signal n_mc : unsigned(8 downto 0) := (others => '0');
    signal w457 : unsigned(7 downto 0);
    signal w458 : unsigned(0 downto 0);
    signal w459 : unsigned(6 downto 0);
    signal w460 : unsigned(7 downto 0);
    signal w461 : unsigned(8 downto 0);
    signal n_mm_0 : unsigned(12 downto 0) := (others => '0');
    signal w462 : unsigned(12 downto 0);
    signal n_mc2_0 : unsigned(12 downto 0) := (others => '0');
    signal w463 : unsigned(12 downto 0);
    signal n_xoxxx : unsigned(1 downto 0) := (others => '0');
    signal n_y1 : unsigned(7 downto 0) := (others => '0');
    signal w464 : unsigned(7 downto 0);
    signal w465 : unsigned(8 downto 0);
    signal w466 : unsigned(9 downto 0);
    signal w467 : unsigned(7 downto 0);
    signal n_y1_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_k1 : unsigned(7 downto 0) := (others => '0');
    signal w468 : unsigned(7 downto 0);
    signal w469 : unsigned(0 downto 0);
    signal w470 : unsigned(6 downto 0);
    signal w471 : unsigned(7 downto 0);
    signal w472 : unsigned(8 downto 0);
    signal w473 : unsigned(9 downto 0);
    signal w474 : unsigned(7 downto 0);
    signal n_k1_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_k1_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_hu : unsigned(5 downto 0) := (others => '0');
    signal w475 : unsigned(0 downto 0);
    signal w476 : unsigned(5 downto 0);
    signal n_tc_0 : unsigned(9 downto 0) := (others => '0');
    signal w477 : unsigned(5 downto 0);
    signal w478 : unsigned(3 downto 0);
    signal w479 : unsigned(9 downto 0);
    signal n_tc_1 : unsigned(7 downto 0) := (others => '0');
    signal w480 : unsigned(1 downto 0);
    signal w481 : unsigned(7 downto 0);
    signal n_ym_0 : unsigned(12 downto 0) := (others => '0');
    signal w482 : unsigned(7 downto 0);
    signal w483 : unsigned(8 downto 0);
    signal w484 : unsigned(12 downto 0);
    signal n_ink : unsigned(0 downto 0) := (others => '0');
    signal w485 : unsigned(0 downto 0);
    signal w486 : unsigned(0 downto 0);
    signal w487 : unsigned(0 downto 0);
    signal w488 : unsigned(0 downto 0);
    signal n_tc : unsigned(8 downto 0) := (others => '0');
    signal w489 : unsigned(11 downto 0);
    signal w490 : unsigned(11 downto 0);
    signal w491 : unsigned(8 downto 0);
    signal n_y2 : unsigned(7 downto 0) := (others => '0');
    signal w492 : unsigned(8 downto 0);
    signal w493 : unsigned(10 downto 0);
    signal w494 : unsigned(9 downto 0);
    signal w495 : unsigned(7 downto 0);
    signal n_kt : unsigned(7 downto 0) := (others => '0');
    signal w496 : unsigned(9 downto 0);
    signal w497 : unsigned(0 downto 0);
    signal w498 : unsigned(7 downto 0);
    signal n_sh_y_0 : unsigned(11 downto 0) := (others => '0');
    signal w499 : unsigned(3 downto 0);
    signal w500 : unsigned(11 downto 0);
    signal n_sh_y_1 : unsigned(11 downto 0) := (others => '0');
    signal w501 : unsigned(3 downto 0);
    signal w502 : unsigned(11 downto 0);
    signal n_k2 : unsigned(7 downto 0) := (others => '0');
    signal w503 : unsigned(5 downto 0);
    signal w504 : unsigned(0 downto 0);
    signal w505 : unsigned(7 downto 0);
    signal n_sh_y : unsigned(8 downto 0) := (others => '0');
    signal w506 : unsigned(15 downto 0);
    signal w507 : unsigned(15 downto 0);
    signal w508 : unsigned(8 downto 0);
    signal n_sh_ys : unsigned(7 downto 0) := (others => '0');
    signal w509 : unsigned(0 downto 0);
    signal w510 : unsigned(9 downto 0);
    signal w511 : unsigned(1 downto 0);
    signal w512 : unsigned(0 downto 0);
    signal w513 : unsigned(7 downto 0);
    signal n_sh_ys_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_c_0 : unsigned(11 downto 0) := (others => '0');
    signal w514 : unsigned(5 downto 0);
    signal w515 : unsigned(3 downto 0);
    signal w516 : unsigned(11 downto 0);
    signal n_sh_c_1 : unsigned(9 downto 0) := (others => '0');
    signal w517 : unsigned(1 downto 0);
    signal w518 : unsigned(9 downto 0);
    signal n_sh_c : unsigned(8 downto 0) := (others => '0');
    signal w519 : unsigned(13 downto 0);
    signal w520 : unsigned(13 downto 0);
    signal w521 : unsigned(8 downto 0);
    signal n_sh_cs : unsigned(7 downto 0) := (others => '0');
    signal w522 : unsigned(0 downto 0);
    signal w523 : unsigned(7 downto 0);
    signal n_sh_cs_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_cs_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_cs_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_cs_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_z_a : unsigned(8 downto 0) := (others => '0');
    signal w524 : unsigned(8 downto 0);
    signal n_z_ca : unsigned(8 downto 0) := (others => '0');
    signal w525 : unsigned(8 downto 0);
    signal n_z_s : unsigned(9 downto 0) := (others => '0');
    signal w526 : unsigned(8 downto 0);
    signal w527 : unsigned(9 downto 0);
    signal n_z_c : unsigned(7 downto 0) := (others => '0');
    signal w528 : unsigned(8 downto 0);
    signal w529 : unsigned(9 downto 0);
    signal w530 : unsigned(6 downto 0);
    signal w531 : unsigned(7 downto 0);
    signal n_z_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_3 : unsigned(11 downto 0) := (others => '0');
    signal w532 : unsigned(10 downto 0);
    signal w533 : unsigned(11 downto 0);
    signal n_z_0 : unsigned(8 downto 0) := (others => '0');
    signal w534 : unsigned(8 downto 0);
    signal n_xoxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_oy : unsigned(9 downto 0) := (others => '0');
    signal w535 : unsigned(12 downto 0);
    signal w536 : unsigned(12 downto 0);
    signal w537 : unsigned(9 downto 0);
    signal w538 : unsigned(12 downto 0);
    signal w539 : unsigned(9 downto 0);
    signal w540 : unsigned(0 downto 0);
    signal w541 : unsigned(6 downto 0);
    signal w542 : unsigned(9 downto 0);
    signal n_ou : unsigned(9 downto 0) := (others => '0');
    signal w543 : unsigned(0 downto 0);
    signal w544 : unsigned(6 downto 0);
    signal w545 : unsigned(7 downto 0);
    signal w546 : unsigned(0 downto 0);
    signal w547 : unsigned(0 downto 0);
    signal w548 : unsigned(6 downto 0);
    signal w549 : unsigned(0 downto 0);
    signal w550 : unsigned(0 downto 0);
    signal w551 : unsigned(9 downto 0);
    signal w552 : unsigned(9 downto 0);
    signal w553 : unsigned(9 downto 0);
    signal n_ov : unsigned(9 downto 0) := (others => '0');
    signal w554 : unsigned(6 downto 0);
    signal w555 : unsigned(7 downto 0);
    signal w556 : unsigned(0 downto 0);
    signal w557 : unsigned(0 downto 0);
    signal w558 : unsigned(6 downto 0);
    signal w559 : unsigned(0 downto 0);
    signal w560 : unsigned(0 downto 0);
    signal w561 : unsigned(9 downto 0);
    signal w562 : unsigned(9 downto 0);
    signal w563 : unsigned(9 downto 0);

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
    o_c_in <= c_ow and c_ir(4) and c_ir(0);
    o_a_in <= c_ow and c_ir(3) and c_ir(2);
    o_dx <= c_ow and c_ir(4) and c_ir(1);
    o_yy <= c_ow and c_ir(5) and c_ir(0);
    o_vy <= c_ow and c_ir(4) and c_ir(2);
    o_hb <= c_ow and c_ir(5) and c_ir(1);
    o_hr <= c_ow and c_ir(6) and c_ir(0);
    o_hw <= c_ow and c_ir(4) and c_ir(3);
    o_op <= c_ow and c_ir(5) and c_ir(2);
    o_ks <= c_ow and c_ir(6) and c_ir(1);
    o_ty <= c_ow and c_ir(7) and c_ir(0);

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

    s_s7(0) <= registers_in(6)(0) when rising_edge(clk);
    s_s9(0) <= registers_in(6)(2) when rising_edge(clk);
    s_s10(0) <= registers_in(6)(3) when rising_edge(clk);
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
    n_cc <= r_c0_0(14 downto 0);
    w70 <= n_xr(23 downto 10);
    w71 <= f_zx(w70, 16) - f_sx(n_cc, 16);
    w72 <= w71(14 downto 0);
    w73 <= p_yy xor (12 downto 0 => n_s0(0));
    w74 <= (f_sx(n_d0, 16) & "1") + (f_sx(w73, 16) & n_s0);
    w75 <= w74(16 downto 1);
    w76 <= w75(14 downto 0);
    w77 <= "0";
    w78 <= n_d1(14 downto 14);
    w79 <= n_d1 xor (14 downto 0 => w78(0));
    w80 <= w79(13 downto 0);
    w81 <= w80(13 downto 11);
    w82 <= "0" when w81 = 0 else "1";
    w83 <= (others => '0') when w77(0) = '1' else (others => '1') when w82(0) = '1' else f_zx(w80, 11);
    w84 <= n_uu(10 downto 3);
    w85 <= n_gv(6 downto 0);
    w86 <= n_uu_d2(2 downto 0);
    w87 <= f_row(w85, '0', w86, '0', 10);
    w88 <= n_gv_d1(15 downto 7);
    w89 <= w88 & "00";
    w90 <= n_gm_0(9 downto 5);
    w91 <= f_zx(w89, 12) - f_zx(w90, 12);
    w92 <= w91(11 downto 1);
    w93 <= n_g0_d2(9 downto 0);
    w94 <= n_g0(9 downto 0);
    w95 <= w93 when n_s1(0) = '1' else w94;
    w96 <= n_g0_d2(9 downto 0);
    w97 <= n_gp(3 downto 0);
    w98 <= f_row(w96, '0', w97, '0', 14);
    w99 <= n_gp(7 downto 4);
    w100 <= f_row(w96, '0', w99, '0', 14);
    w101 <= n_gp(9 downto 8);
    w102 <= f_row(w96, '0', w101, '0', 12);
    w103 <= n_gp(9 downto 2);
    w104 <= n_gv_d4(6 downto 0);
    w105 <= w104(3 downto 0);
    w106 <= f_row(w103, '0', w105, '0', 12);
    w107 <= w104(6 downto 4);
    w108 <= f_row(w103, '0', w107, '0', 11);
    w109 <= n_w_1 & "0000";
    w110 <= f_zx(n_w_0, 18) + w109;
    w111 <= n_l_1 & "0000";
    w112 <= f_zx(n_l_0, 15) + w111;
    w113 <= w112(14 downto 5);
    w114 <= n_w_2_d1 & "00000000";
    w115 <= f_zx(n_w_s34, 20) + w114;
    w116 <= w115(19 downto 10);
    w117 <= f_zx(n_l, 11);
    w118 <= n_d1_d9(14 downto 14);
    w119 <= w117 xor (10 downto 0 => w118(0));
    n_aa <= r_a0_8(6 downto 0);
    w120 <= n_ls when s_s7(0) = '1' else f_zx(n_w, 11);
    n_pp <= r_a0_7(16 downto 7);
    w121 <= n_w(9 downto 3);
    w122 <= n_ls(10 downto 3);
    w123 <= f_zx(w121, 8) when s_s7(0) = '1' else w122;
    n_p6 <= r_a0_7(16 downto 11);
    w124 <= n_ls(10 downto 2);
    w125 <= n_aa(3 downto 0);
    w126 <= f_row(w124, '1', w125, '0', 13);
    w127 <= n_aa(6 downto 4);
    w128 <= f_row(w124, '1', w127, '0', 12);
    w129 <= n_pp(3 downto 0);
    w130 <= f_row(n_pm, '1', w129, '0', 15);
    w131 <= n_pp(7 downto 4);
    w132 <= f_row(n_pm, '1', w131, '0', 15);
    w133 <= n_pp(9 downto 8);
    w134 <= f_row(n_pm, '1', w133, '1', 12);
    w135 <= n_p6(3 downto 0);
    w136 <= f_row(n_tm, '1', w135, '0', 12);
    w137 <= n_p6(5 downto 4);
    w138 <= f_row(n_tm, '1', w137, '1', 9);
    w139 <= n_al_1 & "0000";
    w140 <= f_sx(n_al_0, 16) + w139;
    w141 <= w140(15 downto 6);
    w142 <= n_pr_1 & "0000";
    w143 <= f_sx(n_pr_0, 19) + w142;
    w144 <= n_tp_1 & "0000";
    w145 <= f_sx(n_tp_0, 14) + f_sx(w144, 14);
    w146 <= f_sx(w145(13 downto 5), 8);
    w147 <= n_pr_2_d1 & "00000000";
    w148 <= f_sx(n_pr_s45, 21) + f_sx(w147, 21);
    w149 <= f_sx(w148(20 downto 6), 14);
    w150 <= n_tp(6 downto 0);
    w151 <= n_tt(13 downto 3);
    w152 <= p_ks(3 downto 0);
    w153 <= f_row(w151, '1', w152, '0', 15);
    w154 <= p_ks(5 downto 4);
    w155 <= f_row(w151, '1', w154, '1', 12);
    w156 <= f_sx(n_da, 20) + f_sx(n_db, 20);
    w157 <= w156(19 downto 5);
    w158 <= f_sx(n_da, 20) - f_sx(n_db, 20);
    w159 <= w158(19 downto 6);
    w160 <= n_da(18 downto 18);
    w161 <= n_da xor (18 downto 0 => w160(0));
    w162 <= w161(17 downto 0);
    w163 <= w162(17 downto 5);
    w164 <= n_db(18 downto 18);
    w165 <= n_db xor (18 downto 0 => w164(0));
    w166 <= w165(17 downto 0);
    w167 <= w166(17 downto 5);
    w168 <= n_sm_1 & "0000";
    w169 <= f_sx(n_sm_0, 16) + w168;
    w170 <= w169(15 downto 4);
    w171 <= n_al_d4(8 downto 0);
    w172 <= n_sv0 & "0";
    w173 <= f_sx(n_sv0, 15) when s_sdv(0) = '1' else w172;
    w174 <= w173 & "0";
    w175 <= n_sv0(13 downto 1);
    w176 <= not s_sdv;
    w177 <= w175 xor (12 downto 0 => w176(0));
    w178 <= not s_sdv;
    w179 <= (w174 & "1") + (f_sx(w177, 16) & w178);
    w180 <= w179(16 downto 1);
    w181 <= "1" when n_ma < n_mb else "0";
    w182 <= "0" when n_sm(11 downto 5) = 0 or n_sm(11 downto 5) = 127 else "1";
    w183 <= f_sx(n_sm, 6) when w182 = "0" else n_sm(11) & (4 downto 0 => not n_sm(11));
    w184 <= n_up(24 downto 10);
    w185 <= f_sx(w184, 16) - f_sx(n_su_d1, 16);
    w186 <= f_sx(p_vy, 16) - n_sv;
    w187 <= n_mb_d1 when n_mlt(0) = '1' else n_ma_d1;
    w188 <= n_ma_d1 when n_mlt(0) = '1' else n_mb_d1;
    w189 <= n_la(13 downto 4);
    w190 <= n_xoxxxx(0 downto 0);
    w191 <= w190 xor s_lp;
    w192 <= w191 & s_lp;
    w193 <= w189 + f_zx(w192, 10);
    w194 <= w193(9 downto 2);
    w195 <= "0" when w194(7 downto 5) = 0 or w194(7 downto 5) = 7 else "1";
    w196 <= f_sx(w194, 6) when w195 = "0" else w194(7) & (4 downto 0 => not w194(7));
    w197 <= n_lb(13 downto 4);
    w198 <= w197 + f_zx(w192, 10);
    w199 <= w198(9 downto 2);
    w200 <= "0" when w199(7 downto 5) = 0 or w199(7 downto 5) = 7 else "1";
    w201 <= f_sx(w199, 6) when w200 = "0" else w199(7) & (4 downto 0 => not w199(7));
    w202 <= n_la(13 downto 4);
    w203 <= "101000";
    w204 <= w202 + f_zx(w203, 10);
    w205 <= n_u(14 downto 0);
    w206 <= w205(14 downto 2);
    w207 <= "11";
    w208 <= n_xo(0 downto 0);
    w209 <= "1100";
    w210 <= f_zx(w207, 3) when w208(0) = '1' else f_sx(w209, 3);
    w211 <= (f_sx(w206, 14) & "1") + (f_sx(w210, 14) & w208);
    w212 <= w211(14 downto 1);
    w213 <= n_v(14 downto 0);
    w214 <= w213(14 downto 2);
    w215 <= "11";
    w216 <= w208 xor s_lp;
    w217 <= "1100";
    w218 <= f_zx(w215, 3) when w216(0) = '1' else f_sx(w217, 3);
    w219 <= (f_sx(w214, 14) & "1") + (f_sx(w218, 14) & w216);
    w220 <= w219(14 downto 1);
    w221 <= w206(12 downto 1);
    w222 <= "11";
    w223 <= n_xox(1 downto 1);
    w224 <= "11000";
    w225 <= f_sx(w222, 4) when w223(0) = '1' else f_sx(w224, 4);
    w226 <= (f_sx(w221, 13) & "1") + (f_sx(w225, 13) & w223);
    w227 <= w226(13 downto 1);
    w228 <= w214(12 downto 2);
    w229 <= "101";
    w230 <= w223 xor s_lp;
    w231 <= "10110";
    w232 <= f_sx(w229, 5) when w230(0) = '1' else w231;
    w233 <= (f_sx(w228, 12) & "1") + (f_sx(w232, 12) & w230);
    w234 <= w233(12 downto 1);
    w235 <= n_mn(12 downto 1);
    w236 <= n_mx + f_zx(w235, 13);
    w237 <= w205(14 downto 2);
    w238 <= w237 xor (12 downto 0 => s_sdv(0));
    w239 <= "100000";
    w240 <= w238 when s_sdv(0) = '1' else f_zx(w239, 13);
    w241 <= f_sx(w205, 16) + f_sx(w240, 16);
    w242 <= w213(14 downto 3);
    w243 <= ("0" & w213(13 downto 0)) + ("0" & f_sx(w242, 14));
    w244 <= (0 downto 0 => w213(14)) & w243;
    w245 <= w244(15 downto 1);
    w246 <= n_l6a(5 downto 5);
    w247 <= n_l6a xor (5 downto 0 => w246(0));
    w248 <= w247(4 downto 0);
    w249 <= n_l6b(5 downto 5);
    w250 <= n_l6b xor (5 downto 0 => w249(0));
    w251 <= w250(4 downto 0);
    w252 <= f_zx(w248, 6) + f_zx(w251, 6);
    w253 <= n_gl0(9 downto 9);
    w254 <= n_gl0(8 downto 7);
    w255 <= "0" when w254 = 0 else "1";
    w256 <= (others => '0') when w253(0) = '1' else (others => '1') when w255(0) = '1' else f_sx(n_gl0, 7);
    with n_l6a select w257 <= "0001" when "000000", "0001" when "000001", "0000" when "000010", "0000" when "000011", "0000" when "000100", "0000" when "000101", "0000" when "000110", "0000" when "000111", "0000" when "001000", "0000" when "001001", "0000" when "001010", "0000" when "001011", "0000" when "001100", "0000" when "001101", "0000" when "001110", "0000" when "001111", "0000" when "010000", "0000" when "010001", "0000" when "010010", "0000" when "010011", "0000" when "010100", "0000" when "010101", "0000" when "010110", "0000" when "010111", "0000" when "011000", "0000" when "011001", "0000" when "011010", "0000" when "011011", "0000" when "011100", "0000" when "011101", "0000" when "011110", "0000" when "011111", "0000" when "100000", "0000" when "100001", "0000" when "100010", "0000" when "100011", "0000" when "100100", "0000" when "100101", "0000" when "100110", "0000" when "100111", "0000" when "101000", "0000" when "101001", "0000" when "101010", "0000" when "101011", "0000" when "101100", "0001" when "101101", "0001" when "101110", "0010" when "101111", "0100" when "110000", "0101" when "110001", "0111" when "110010", "1010" when "110011", "1100" when "110100", "1110" when "110101", "1111" when "110110", "1111" when "110111", "1110" when "111000", "1101" when "111001", "1011" when "111010", "1000" when "111011", "0110" when "111100", "0100" when "111101", "0011" when "111110", "0010" when "111111", (others => '0') when others;
    with n_l6b select w258 <= "1111" when "000000", "1110" when "000001", "1100" when "000010", "1001" when "000011", "0111" when "000100", "0101" when "000101", "0011" when "000110", "0010" when "000111", "0001" when "001000", "0001" when "001001", "0000" when "001010", "0000" when "001011", "0000" when "001100", "0000" when "001101", "0000" when "001110", "0000" when "001111", "0000" when "010000", "0000" when "010001", "0000" when "010010", "0000" when "010011", "0000" when "010100", "0000" when "010101", "0000" when "010110", "0000" when "010111", "0000" when "011000", "0000" when "011001", "0000" when "011010", "0000" when "011011", "0000" when "011100", "0000" when "011101", "0000" when "011110", "0000" when "011111", "0000" when "100000", "0000" when "100001", "0000" when "100010", "0000" when "100011", "0000" when "100100", "0000" when "100101", "0000" when "100110", "0000" when "100111", "0000" when "101000", "0000" when "101001", "0000" when "101010", "0000" when "101011", "0000" when "101100", "0000" when "101101", "0000" when "101110", "0000" when "101111", "0000" when "110000", "0000" when "110001", "0000" when "110010", "0000" when "110011", "0000" when "110100", "0000" when "110101", "0001" when "110110", "0001" when "110111", "0010" when "111000", "0011" when "111001", "0101" when "111010", "0111" when "111011", "1001" when "111100", "1100" when "111101", "1110" when "111110", "1111" when "111111", (others => '0') when others;
    w259 <= n_c_v(11 downto 0);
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
    w279 <= n_c_u(11 downto 0);
    w280 <= w279(10 downto 5);
    w281 <= not w280;
    w282 <= w279(11 downto 11);
    w283 <= w279(4 downto 4);
    w284 <= f_zx(w280, 7) + f_zx(w283, 7);
    w285 <= w284(5 downto 0);
    w286 <= w281 when w282(0) = '1' else w285;
    w287 <= not w285;
    w288 <= w287 when w282(0) = '1' else w280;
    w289 <= "0";
    w290 <= w279(10 downto 4);
    w291 <= "1111111";
    w292 <= "1" when w290 = w291 else "0";
    w293 <= w279(3 downto 0);
    w294 <= f_zx(w289, 4) when w292(0) = '1' else w293;
    w295 <= w283 xor w282;
    w296 <= w294 xor (3 downto 0 => w295(0));
    w297 <= "1";
    w298 <= w296 & w297;
    w299 <= n_c_cv(9 downto 0);
    w300 <= w299(8 downto 5);
    w301 <= not w300;
    w302 <= w299(9 downto 9);
    w303 <= w299(4 downto 4);
    w304 <= f_zx(w300, 5) + f_zx(w303, 5);
    w305 <= w304(3 downto 0);
    w306 <= w301 when w302(0) = '1' else w305;
    w307 <= not w305;
    w308 <= w307 when w302(0) = '1' else w300;
    w309 <= "0";
    w310 <= w299(8 downto 4);
    w311 <= "11111";
    w312 <= "1" when w310 = w311 else "0";
    w313 <= w299(3 downto 0);
    w314 <= f_zx(w309, 4) when w312(0) = '1' else w313;
    w315 <= w303 xor w302;
    w316 <= w314 xor (3 downto 0 => w315(0));
    w317 <= "1";
    w318 <= w316 & w317;
    w319 <= n_c_cu(10 downto 0);
    w320 <= w319(9 downto 5);
    w321 <= not w320;
    w322 <= w319(10 downto 10);
    w323 <= w319(4 downto 4);
    w324 <= f_zx(w320, 6) + f_zx(w323, 6);
    w325 <= w324(4 downto 0);
    w326 <= w321 when w322(0) = '1' else w325;
    w327 <= not w325;
    w328 <= w327 when w322(0) = '1' else w320;
    w329 <= "0";
    w330 <= w319(9 downto 4);
    w331 <= "111111";
    w332 <= "1" when w330 = w331 else "0";
    w333 <= w319(3 downto 0);
    w334 <= f_zx(w329, 4) when w332(0) = '1' else w333;
    w335 <= w323 xor w322;
    w336 <= w334 xor (3 downto 0 => w335(0));
    w337 <= "1";
    w338 <= w336 & w337;
    w339 <= "0";
    w340 <= n_h(12 downto 2);
    w341 <= w340(10 downto 4);
    w342 <= "0" when w341 = 0 else "1";
    w343 <= (others => '0') when w339(0) = '1' else (others => '1') when w342(0) = '1' else f_zx(w340, 4);
    w344 <= "0";
    w345 <= n_gx(8 downto 0);
    w346 <= w345(8 downto 8);
    w347 <= w345 xor (8 downto 0 => w346(0));
    w348 <= w347(7 downto 0);
    w349 <= w348(7 downto 5);
    w350 <= "0" when w349 = 0 else "1";
    w351 <= (others => '0') when w344(0) = '1' else (others => '1') when w350(0) = '1' else f_zx(w348, 5);
    w352 <= "0";
    w353 <= n_gy(8 downto 0);
    w354 <= w353(8 downto 8);
    w355 <= w353 xor (8 downto 0 => w354(0));
    w356 <= w355(7 downto 0);
    w357 <= w356(7 downto 5);
    w358 <= "0" when w357 = 0 else "1";
    w359 <= (others => '0') when w352(0) = '1' else (others => '1') when w358(0) = '1' else f_zx(w356, 5);
    w360 <= n_h(5 downto 0);
    w361 <= w360(4 downto 0);
    w362 <= w360(5 downto 5);
    w363 <= not w362;
    w364 <= w361 xor (4 downto 0 => w363(0));
    w365 <= n_sl & "0";
    w366 <= w365 when s_sdv(0) = '1' else f_zx(n_sl, 7);
    w367 <= "1000";
    w368 <= f_zx(w366, 8) + f_zx(w367, 8);
    w369 <= p_ty & "0";
    w370 <= f_zx(n_gl, 8);
    w371 <= "1";
    w372 <= w370 xor (7 downto 0 => w371(0));
    w373 <= n_xoxxxxx(0 downto 0);
    w374 <= (f_zx(w369, 10) & "1") + (f_sx(w372, 10) & w373);
    w375 <= w374(10 downto 1);
    w376 <= f_row(n_spa, '0', n_spb, '0', 8);
    w377 <= "1" when n_gxm < n_gym else "0";
    w378 <= n_gxm when w377(0) = '1' else n_gym;
    w379 <= n_di & "00";
    w380 <= f_zx(n_gw, 9) - f_zx(w379, 9);
    w381 <= w380(8 downto 8);
    w382 <= w380(7 downto 4);
    w383 <= "0" when w382 = 0 else "1";
    w384 <= (others => '0') when w381(0) = '1' else (others => '1') when w383(0) = '1' else f_sx(w380, 4);
    w385 <= "0";
    w386 <= w384 when s_s10(0) = '1' else f_zx(w385, 4);
    w387 <= n_ss_d3(5 downto 5);
    w388 <= n_ss_d3 xor (5 downto 0 => w387(0));
    w389 <= w388(4 downto 0);
    w390 <= n_g1 - f_zx(w389, 10);
    w391 <= w390(9 downto 9);
    w392 <= w390(8 downto 8);
    w393 <= "0" when w392 = 0 else "1";
    w394 <= (others => '0') when w391(0) = '1' else (others => '1') when w393(0) = '1' else f_sx(w390, 8);
    w395 <= n_sp_0(7 downto 1);
    w396 <= n_ss_d3(5 downto 5);
    w397 <= "0";
    w398 <= (others => '0') when w396(0) = '1' else (others => '1') when w397(0) = '1' else f_sx(n_ss_d3, 5);
    w399 <= f_zx(w395, 8) + f_zx(w398, 8);
    a_sr0 <= n_c_ve;
    a_sc0 <= n_c_ue;
    a_sc1 <= n_c_uo;
    a_sr1 <= n_c_vo;
    a_cr0 <= n_c_qe;
    a_cc0 <= n_c_pe;
    w400 <= n_xoxx(0 downto 0);
    a_cc1 <= n_c_po;
    a_cr1 <= n_c_qo;
    w401 <= f_zx(p_hw, 6) - f_zx(n_gg, 6);
    w402 <= w401(5 downto 5);
    w403 <= w401(4 downto 2);
    w404 <= "0" when w403 = 0 else "1";
    w405 <= (others => '0') when w402(0) = '1' else (others => '1') when w404(0) = '1' else f_sx(w401, 2);
    w406 <= f_zx(n_st01, 5) - f_zx(n_st00, 5);
    w407 <= f_zx(n_st11, 5) - f_zx(n_st10, 5);
    w408 <= f_sx(n_sc01, 5) - f_sx(n_sc00, 5);
    w409 <= f_sx(n_sc11, 5) - f_sx(n_sc10, 5);
    w410 <= n_ln & n_ln;
    w411 <= f_row(w410, '0', p_op, '0', 8);
    w412 <= f_row(n_l_yd0, '1', n_c_uf_d3, '0', 10);
    w413 <= w412(9 downto 1);
    w414 <= f_row(n_l_yd1, '1', n_c_uf_d3, '0', 10);
    w415 <= w414(9 downto 1);
    w416 <= f_row(n_l_cd0, '1', n_c_pf_d3, '0', 10);
    w417 <= w416(9 downto 1);
    w418 <= f_row(n_l_cd1, '1', n_c_pf_d3, '0', 10);
    w419 <= w418(9 downto 1);
    w420 <= n_og_0(7 downto 4);
    w421 <= "1" when w420 < n_rg_d2 else "0";
    w422 <= n_rg_d2 when w421(0) = '1' else w420;
    w423 <= n_st00_d2 & "0000";
    w424 <= f_zx(w423, 10) + f_sx(n_l_ym0, 10);
    w425 <= w424(7 downto 0);
    w426 <= n_st10_d2 & "0000";
    w427 <= f_zx(w426, 10) + f_sx(n_l_ym1, 10);
    w428 <= w427(7 downto 0);
    w429 <= n_sc00_d2 & "0000";
    w430 <= f_sx(w429, 10) + f_sx(n_l_cm0, 10);
    w431 <= w430(7 downto 0);
    w432 <= n_sc10_d2 & "0000";
    w433 <= f_sx(w432, 10) + f_sx(n_l_cm1, 10);
    w434 <= w433(7 downto 0);
    w435 <= f_zx(n_l_yh1, 9) - f_zx(n_l_yh0, 9);
    w436 <= f_sx(n_l_ch1, 9) - f_sx(n_l_ch0, 9);
    w437 <= n_c_vf_d6(2 downto 0);
    w438 <= f_row(n_l_ye, '1', w437, '0', 12);
    w439 <= n_c_vf_d6(4 downto 3);
    w440 <= f_row(n_l_ye, '1', w439, '0', 11);
    w441 <= n_c_qf_d6(2 downto 0);
    w442 <= f_row(n_l_ce, '1', w441, '0', 12);
    w443 <= n_c_qf_d6(4 downto 3);
    w444 <= f_row(n_l_ce, '1', w443, '0', 11);
    w445 <= n_l_yg_1 & "000";
    w446 <= f_sx(n_l_yg_0, 14) + w445;
    w447 <= w446(13 downto 5);
    w448 <= n_l_cg_1 & "000";
    w449 <= f_sx(n_l_cg_0, 14) + w448;
    w450 <= w449(13 downto 5);
    w451 <= f_zx(n_l_yh0_d3, 10) + f_sx(n_l_yg, 10);
    w452 <= w451(7 downto 0);
    w453 <= f_sx(n_l_ch0_d3, 10) + f_sx(n_l_cg, 10);
    w454 <= w453(7 downto 0);
    w455 <= n_lv(15 downto 8);
    w456 <= f_zx(n_l_y, 9) - f_zx(w455, 9);
    w457 <= n_lv(7 downto 0);
    w458 <= "0" when w457(7 downto 6) = 0 or w457(7 downto 6) = 3 else "1";
    w459 <= f_sx(w457, 7) when w458 = "0" else w457(7) & (5 downto 0 => not w457(7));
    w460 <= w459 & "0";
    w461 <= f_sx(n_l_c, 9) - f_sx(w460, 9);
    w462 <= f_row(n_my, '1', n_m_d10, '0', 13);
    w463 <= f_row(n_mc, '1', n_m_d10, '0', 13);
    w464 <= n_lv_d2(15 downto 8);
    w465 <= n_mm_0(12 downto 4);
    w466 <= f_zx(w464, 10) + f_sx(w465, 10);
    w467 <= w466(7 downto 0);
    w468 <= n_lv_d2(7 downto 0);
    w469 <= "0" when w468(7 downto 6) = 0 or w468(7 downto 6) = 3 else "1";
    w470 <= f_sx(w468, 7) when w469 = "0" else w468(7) & (5 downto 0 => not w468(7));
    w471 <= w470 & "0";
    w472 <= n_mc2_0(12 downto 4);
    w473 <= f_sx(w471, 10) + f_sx(w472, 10);
    w474 <= w473(7 downto 0);
    w475 <= n_xoxxx(0 downto 0);
    w476 <= p_hb when w475(0) = '1' else p_hr;
    w477 <= n_y1(7 downto 2);
    w478 <= n_hu(3 downto 0);
    w479 <= f_row(w477, '0', w478, '0', 10);
    w480 <= n_hu(5 downto 4);
    w481 <= f_row(w477, '0', w480, '1', 8);
    w482 <= not n_y1;
    w483 <= s_s9 & w482;
    w484 <= f_row(w483, '1', n_oo_d8, '0', 13);
    w485 <= "0";
    w486 <= "1" when n_oo_d8 = f_zx(w485, 4) else "0";
    w487 <= not w486;
    w488 <= s_s9 and w487;
    w489 <= n_tc_1 & "0000";
    w490 <= f_zx(n_tc_0, 12) + w489;
    w491 <= w490(11 downto 3);
    w492 <= n_ym_0(12 downto 4);
    w493 <= (f_zx(n_y1_d1, 10) & "1") + (f_sx(w492, 10) & n_ink);
    w494 <= w493(10 downto 1);
    w495 <= w494(7 downto 0);
    w496 <= f_sx(n_k1_d2, 10) + f_sx(n_tc, 10);
    w497 <= "0" when w496(9 downto 7) = 0 or w496(9 downto 7) = 7 else "1";
    w498 <= f_sx(w496, 8) when w497 = "0" else w496(9) & (6 downto 0 => not w496(9));
    w499 <= n_g2_d13(3 downto 0);
    w500 <= f_row(n_y2, '0', w499, '0', 12);
    w501 <= n_g2_d13(7 downto 4);
    w502 <= f_row(n_y2, '0', w501, '0', 12);
    w503 <= n_kt(7 downto 2);
    w504 <= n_oo_d11(3 downto 3);
    w505 <= f_sx(w503, 8) when w504(0) = '1' else n_kt;
    w506 <= n_sh_y_1 & "0000";
    w507 <= f_zx(n_sh_y_0, 16) + w506;
    w508 <= w507(15 downto 7);
    w509 <= "0";
    w510 <= f_zx(n_sh_y, 10) + f_zx(n_sadd_d15, 10);
    w511 <= w510(9 downto 8);
    w512 <= "0" when w511 = 0 else "1";
    w513 <= (others => '0') when w509(0) = '1' else (others => '1') when w512(0) = '1' else f_zx(w510, 8);
    w514 <= n_g2_d15(7 downto 2);
    w515 <= w514(3 downto 0);
    w516 <= f_row(n_k2, '1', w515, '0', 12);
    w517 <= w514(5 downto 4);
    w518 <= f_row(n_k2, '1', w517, '0', 10);
    w519 <= n_sh_c_1 & "0000";
    w520 <= f_sx(n_sh_c_0, 14) + w519;
    w521 <= w520(13 downto 5);
    w522 <= "0" when n_sh_c(8 downto 7) = 0 or n_sh_c(8 downto 7) = 3 else "1";
    w523 <= f_sx(n_sh_c, 8) when w522 = "0" else n_sh_c(8) & (6 downto 0 => not n_sh_c(8));
    w524 <= f_zx(n_sh_ys_d3, 9) + f_zx(n_sh_ys_d5, 9);
    w525 <= f_sx(n_sh_cs, 9) + f_sx(n_sh_cs_d4, 9);
    w526 <= n_sh_ys_d5 & "0";
    w527 <= f_zx(n_z_a, 10) + f_zx(w526, 10);
    w528 <= n_sh_cs_d3 & "0";
    w529 <= f_sx(n_z_ca, 10) + f_sx(w528, 10);
    w530 <= w529(9 downto 3);
    w531 <= f_sx(w530, 8);
    w532 <= n_z_s & "0";
    w533 <= f_zx(w532, 12) + f_zx(n_z_s, 12);
    w534 <= n_z_s(9 downto 1);
    w535 <= n_z_3 & "0";
    w536 <= w535 + f_zx(n_z_0, 13);
    w537 <= "1000000000";
    w538 <= w536 + f_zx(w537, 13);
    w539 <= w538(12 downto 3);
    w540 <= (0 => p_av(71));
    w541 <= "1000000";
    w542 <= w539 when w540(0) = '1' else f_zx(w541, 10);
    w543 <= n_xoxxxxxx(0 downto 0);
    w544 <= f_sx(n_z_c_d2, 7) when w543(0) = '1' else f_sx(n_z_c_d1, 7);
    w545 <= f_sx(w544, 8);
    w546 <= w545(7 downto 7);
    w547 <= not w546;
    w548 <= w545(6 downto 0);
    w549 <= "0";
    w550 <= "0";
    w551 <= w547 & w548 & w549 & w550;
    w552 <= "1000000000";
    w553 <= w551 when w540(0) = '1' else w552;
    w554 <= f_sx(n_z_c_d1, 7) when w543(0) = '1' else f_sx(n_z_c, 7);
    w555 <= f_sx(w554, 8);
    w556 <= w555(7 downto 7);
    w557 <= not w556;
    w558 <= w555(6 downto 0);
    w559 <= "0";
    w560 <= "0";
    w561 <= w557 & w558 & w559 & w560;
    w562 <= "1000000000";
    w563 <= w561 when w540(0) = '1' else w562;

    p_pipe : process(clk)
    begin
        if rising_edge(clk) then
            if o_sh = '1' then p_sh <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_sy = '1' then p_sy <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_cam = '1' then p_cam <= f_put(c_a, 5, 0); end if;
            if o_dx = '1' then p_dx <= f_put(c_a, 14, 0); end if;
            if o_yy = '1' then p_yy <= f_put(c_a, 13, 0); end if;
            if o_vy = '1' then p_vy <= f_put(c_a, 15, 0); end if;
            if o_hb = '1' then p_hb <= f_put(c_a, 6, 0); end if;
            if o_hr = '1' then p_hr <= f_put(c_a, 6, 0); end if;
            if o_hw = '1' then p_hw <= f_put(c_a, 5, 0); end if;
            if o_op = '1' then p_op <= f_put(c_a, 4, 0); end if;
            if o_ks = '1' then p_ks <= f_put(c_a, 6, 0); end if;
            if o_ty = '1' then p_ty <= f_put(c_a, 7, 0); end if;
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
            n_x_wy <= w67;
            n_x_wc <= w69;
            if p_ax(5) = '1' or p_ax(25) = '1' then n_xr <= n_xr + p_dx; else n_xr <= (others => '0'); end if;
            if o_c_in = '1' or p_ax(5) = '1' or p_ax(41) = '1' then
                r_c0_0 <= r_c0_1;
                r_c0_1 <= r_c0_2;
                r_c0_2 <= r_c0_3;
                r_c0_3 <= r_c0_4;
                r_c0_4 <= r_c0_5;
                r_c0_5 <= r_c0_6;
                r_c0_6 <= r_c0_7;
                r_c0_7 <= r_c0_8;
                r_c0_8 <= r_c0_9;
                if o_c_in = '1' then r_c0_9 <= f_put(c_a, 15, 0); else r_c0_9 <= r_c0_0; end if;
            end if;
            n_d0 <= w72;
            if p_ax(6) = '1' or p_ax(26) = '1' then n_s0 <= n_s0 + 1; else n_s0 <= (others => '0'); end if;
            n_d1 <= w76;
            n_d1_d1 <= n_d1;
            n_d1_d2 <= n_d1_d1;
            n_d1_d3 <= n_d1_d2;
            n_d1_d4 <= n_d1_d3;
            n_d1_d5 <= n_d1_d4;
            n_d1_d6 <= n_d1_d5;
            n_d1_d7 <= n_d1_d6;
            n_d1_d8 <= n_d1_d7;
            n_d1_d9 <= n_d1_d8;
            n_uu <= w83;
            n_uu_d1 <= n_uu;
            n_uu_d2 <= n_uu_d1;
            q_gv <= unsigned(C_gv(to_integer(w84)));
            n_gv <= q_gv;
            n_gv_d1 <= n_gv;
            n_gv_d2 <= n_gv_d1;
            n_gv_d3 <= n_gv_d2;
            n_gv_d4 <= n_gv_d3;
            n_gm_0 <= w87;
            n_g0 <= w92;
            n_g0_d1 <= n_g0;
            n_g0_d2 <= n_g0_d1;
            if p_ax(13) = '1' or p_ax(33) = '1' then n_s1 <= n_s1 + 1; else n_s1 <= (others => '0'); end if;
            n_gp <= w95;
            n_w_0 <= w98;
            n_w_1 <= w100;
            n_w_2 <= w102;
            n_w_2_d1 <= n_w_2;
            n_l_0 <= w106;
            n_l_1 <= w108;
            n_w_s34 <= w110;
            n_l <= w113;
            n_w <= w116;
            n_ls <= w119;
            n_pm <= w120;
            if o_a_in = '1' or p_ax(5) = '1' or p_ax(41) = '1' then
                r_a0_0 <= r_a0_1;
                r_a0_1 <= r_a0_2;
                r_a0_2 <= r_a0_3;
                r_a0_3 <= r_a0_4;
                r_a0_4 <= r_a0_5;
                r_a0_5 <= r_a0_6;
                r_a0_6 <= r_a0_7;
                r_a0_7 <= r_a0_8;
                r_a0_8 <= r_a0_9;
                if o_a_in = '1' then r_a0_9 <= f_put(c_a, 17, 0); else r_a0_9 <= r_a0_0; end if;
            end if;
            n_tm <= w123;
            n_al_0 <= w126;
            n_al_1 <= w128;
            n_pr_0 <= w130;
            n_pr_1 <= w132;
            n_pr_2 <= w134;
            n_pr_2_d1 <= n_pr_2;
            n_tp_0 <= w136;
            n_tp_1 <= w138;
            n_al <= w141;
            n_al_d1 <= n_al;
            n_al_d2 <= n_al_d1;
            n_al_d3 <= n_al_d2;
            n_al_d4 <= n_al_d3;
            n_pr_s45 <= w143;
            n_tp <= w146;
            n_pr <= w149;
            if p_ax(20) = '1' or p_ax(40) = '1' then
                if n_tt_n = 9 then n_tt_n <= (others => '0'); else n_tt_n <= n_tt_n + 1; end if;
                n_tt <= n_tt + f_sx(n_tt_g, 14);
                if n_tt_n = 0 then
                    n_tt_g <= f_sx(n_tt_a, 10 + 1) - f_sx(n_tt_p, 10 + 1);
                    n_tt_p <= n_tt_a;
                end if;
                if n_tt_n = 0 then
                    n_tt_a <= f_sx(w150, 10);
                else
                    n_tt_a <= n_tt_a + f_sx(w150, 10);
                end if;
            else
                n_tt_n <= (others => '0');
                n_tt <= (others => '0');
                n_tt_g <= (others => '0');
                n_tt_a <= (others => '0');
                n_tt_p <= (others => '0');
            end if;
            if p_ax(21) = '1' or p_ax(41) = '1' then
                if n_da_n = 9 then n_da_n <= (others => '0'); else n_da_n <= n_da_n + 1; end if;
                n_da <= n_da + f_sx(n_da_g, 19);
                if n_da_n = 0 then
                    n_da_g <= f_sx(n_da_a, 15 + 1) - f_sx(n_da_p, 15 + 1);
                    n_da_p <= n_da_a;
                end if;
                if n_da_n = 0 then
                    n_da_a <= f_sx(n_pr, 15);
                elsif n_da_n(0) = '0' then
                    n_da_a <= n_da_a + f_sx(n_pr, 15);
                end if;
            else
                n_da_n <= (others => '0');
                n_da <= (others => '0');
                n_da_g <= (others => '0');
                n_da_a <= (others => '0');
                n_da_p <= (others => '0');
            end if;
            if p_ax(21) = '1' or p_ax(41) = '1' then
                if n_db_n = 9 then n_db_n <= (others => '0'); else n_db_n <= n_db_n + 1; end if;
                n_db <= n_db + f_sx(n_db_g, 19);
                if n_db_n = 0 then
                    n_db_g <= f_sx(n_db_a, 15 + 1) - f_sx(n_db_p, 15 + 1);
                    n_db_p <= n_db_a;
                end if;
                if n_db_n = 1 then
                    n_db_a <= f_sx(n_pr, 15);
                elsif n_db_n(0) = '1' then
                    n_db_a <= n_db_a + f_sx(n_pr, 15);
                end if;
            else
                n_db_n <= (others => '0');
                n_db <= (others => '0');
                n_db_g <= (others => '0');
                n_db_a <= (others => '0');
                n_db_p <= (others => '0');
            end if;
            n_sm_0 <= w153;
            n_sm_1 <= w155;
            n_su <= w157;
            n_su_d1 <= n_su;
            n_sv0 <= w159;
            n_ma <= w163;
            n_ma_d1 <= n_ma;
            n_mb <= w167;
            n_mb_d1 <= n_mb;
            n_sm <= w170;
            if p_ax(23) = '1' or p_ax(43) = '1' then
                if n_la_n = 9 then n_la_n <= (others => '0'); else n_la_n <= n_la_n + 1; end if;
                n_la <= n_la + f_sx(n_la_g, 14);
                if n_la_n = 0 then
                    n_la_g <= f_sx(n_la_a, 10 + 1) - f_sx(n_la_p, 10 + 1);
                    n_la_p <= n_la_a;
                end if;
                if n_la_n = 0 then
                    n_la_a <= f_sx(w171, 10);
                elsif n_la_n(0) = '0' then
                    n_la_a <= n_la_a + f_sx(w171, 10);
                end if;
            else
                n_la_n <= (others => '0');
                n_la <= (others => '0');
                n_la_g <= (others => '0');
                n_la_a <= (others => '0');
                n_la_p <= (others => '0');
            end if;
            if p_ax(23) = '1' or p_ax(43) = '1' then
                if n_lb_n = 9 then n_lb_n <= (others => '0'); else n_lb_n <= n_lb_n + 1; end if;
                n_lb <= n_lb + f_sx(n_lb_g, 14);
                if n_lb_n = 0 then
                    n_lb_g <= f_sx(n_lb_a, 10 + 1) - f_sx(n_lb_p, 10 + 1);
                    n_lb_p <= n_lb_a;
                end if;
                if n_lb_n = 1 then
                    n_lb_a <= f_sx(w171, 10);
                elsif n_lb_n(0) = '1' then
                    n_lb_a <= n_lb_a + f_sx(w171, 10);
                end if;
            else
                n_lb_n <= (others => '0');
                n_lb <= (others => '0');
                n_lb_g <= (others => '0');
                n_lb_a <= (others => '0');
                n_lb_p <= (others => '0');
            end if;
            n_sv <= w180;
            if s_sd = '1' then n_up_i <= to_unsigned(11651, 14); elsif s_md = '1' then n_up_i <= to_unsigned(6554, 14); else n_up_i <= to_unsigned(4369, 14); end if;
            if p_ax(44) = '1' then n_up <= n_up + n_up_i; else n_up <= to_unsigned(33554432 - 45056, 25); end if;
            n_mlt <= w181;
            if p_ax(44) = '1' then
                n_xoxxxx <= n_xoxxxx + 1;
            else
                n_xoxxxx <= to_unsigned(2, 2);
            end if;
            n_ss <= w183;
            n_ss_d1 <= n_ss;
            n_ss_d2 <= n_ss_d1;
            n_ss_d3 <= n_ss_d2;
            n_u <= w185;
            n_v <= w186;
            if p_ax(45) = '1' then
                n_xo <= n_xo + 1;
            else
                n_xo <= to_unsigned(2, 2);
            end if;
            if p_ax(45) = '1' then
                n_xox <= n_xox + 1;
            else
                n_xox <= to_unsigned(2, 2);
            end if;
            n_mx <= w187;
            n_mn <= w188;
            n_l6a <= w196;
            n_l6b <= w201;
            n_gl0 <= w204;
            n_c_u <= w212;
            n_c_v <= w220;
            n_c_cu <= w227;
            n_c_cv <= w234;
            n_h <= w236;
            n_gx <= w241;
            n_gy <= w245;
            n_sl <= w252;
            n_gl <= w256;
            if p_ax(46) = '1' then
                n_xoxxxxx <= n_xoxxxxx + 1;
            else
                n_xoxxxxx <= to_unsigned(2, 2);
            end if;
            n_spa <= w257;
            n_spb <= w258;
            n_c_ve <= w266;
            n_c_vo <= w268;
            n_c_vf <= w278;
            n_c_vf_d1 <= n_c_vf;
            n_c_vf_d2 <= n_c_vf_d1;
            n_c_vf_d3 <= n_c_vf_d2;
            n_c_vf_d4 <= n_c_vf_d3;
            n_c_vf_d5 <= n_c_vf_d4;
            n_c_vf_d6 <= n_c_vf_d5;
            n_c_ue <= w286;
            n_c_uo <= w288;
            n_c_uf <= w298;
            n_c_uf_d1 <= n_c_uf;
            n_c_uf_d2 <= n_c_uf_d1;
            n_c_uf_d3 <= n_c_uf_d2;
            n_c_qe <= w306;
            n_c_qo <= w308;
            n_c_qf <= w318;
            n_c_qf_d1 <= n_c_qf;
            n_c_qf_d2 <= n_c_qf_d1;
            n_c_qf_d3 <= n_c_qf_d2;
            n_c_qf_d4 <= n_c_qf_d3;
            n_c_qf_d5 <= n_c_qf_d4;
            n_c_qf_d6 <= n_c_qf_d5;
            n_c_pe <= w326;
            n_c_po <= w328;
            n_c_pf <= w338;
            n_c_pf_d1 <= n_c_pf;
            n_c_pf_d2 <= n_c_pf_d1;
            n_c_pf_d3 <= n_c_pf_d2;
            n_m <= w343;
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
            n_gxm <= w351;
            n_gym <= w359;
            n_di <= w364;
            n_gw <= w368;
            n_g1 <= w375;
            n_sp_0 <= w376;
            if p_ax(48) = '1' then
                n_xoxx <= n_xoxx + 1;
            else
                n_xoxx <= to_unsigned(2, 2);
            end if;
            n_gg <= w378;
            n_rg <= w386;
            n_rg_d1 <= n_rg;
            n_rg_d2 <= n_rg_d1;
            n_g2 <= w394;
            n_g2_d1 <= n_g2;
            n_g2_d2 <= n_g2_d1;
            n_g2_d3 <= n_g2_d2;
            n_g2_d4 <= n_g2_d3;
            n_g2_d5 <= n_g2_d4;
            n_g2_d6 <= n_g2_d5;
            n_g2_d7 <= n_g2_d6;
            n_g2_d8 <= n_g2_d7;
            n_g2_d9 <= n_g2_d8;
            n_g2_d10 <= n_g2_d9;
            n_g2_d11 <= n_g2_d10;
            n_g2_d12 <= n_g2_d11;
            n_g2_d13 <= n_g2_d12;
            n_g2_d14 <= n_g2_d13;
            n_g2_d15 <= n_g2_d14;
            n_sadd <= w399;
            n_sadd_d1 <= n_sadd;
            n_sadd_d2 <= n_sadd_d1;
            n_sadd_d3 <= n_sadd_d2;
            n_sadd_d4 <= n_sadd_d3;
            n_sadd_d5 <= n_sadd_d4;
            n_sadd_d6 <= n_sadd_d5;
            n_sadd_d7 <= n_sadd_d6;
            n_sadd_d8 <= n_sadd_d7;
            n_sadd_d9 <= n_sadd_d8;
            n_sadd_d10 <= n_sadd_d9;
            n_sadd_d11 <= n_sadd_d10;
            n_sadd_d12 <= n_sadd_d11;
            n_sadd_d13 <= n_sadd_d12;
            n_sadd_d14 <= n_sadd_d13;
            n_sadd_d15 <= n_sadd_d14;
            if h_s(0) = '0' then n_st00 <= unsigned(q_s00); end if;
            n_st00_d1 <= n_st00;
            n_st00_d2 <= n_st00_d1;
            if h_s(1) = '0' then n_st01 <= unsigned(q_s01); end if;
            if h_s(2) = '0' then n_st10 <= unsigned(q_s10); end if;
            n_st10_d1 <= n_st10;
            n_st10_d2 <= n_st10_d1;
            if h_s(3) = '0' then n_st11 <= unsigned(q_s11); end if;
            if h_c(0) = '0' and w400(0) = '1' then n_sc00 <= unsigned(q_c00(3 downto 0)); elsif h_c(0) = '0' and w400(0) = '0' then n_sc00 <= unsigned(q_c00(7 downto 4)); end if;
            n_sc00_d1 <= n_sc00;
            n_sc00_d2 <= n_sc00_d1;
            if h_c(1) = '0' and w400(0) = '1' then n_sc01 <= unsigned(q_c01(3 downto 0)); elsif h_c(1) = '0' and w400(0) = '0' then n_sc01 <= unsigned(q_c01(7 downto 4)); end if;
            if h_c(2) = '0' and w400(0) = '1' then n_sc10 <= unsigned(q_c10(3 downto 0)); elsif h_c(2) = '0' and w400(0) = '0' then n_sc10 <= unsigned(q_c10(7 downto 4)); end if;
            n_sc10_d1 <= n_sc10;
            n_sc10_d2 <= n_sc10_d1;
            if h_c(3) = '0' and w400(0) = '1' then n_sc11 <= unsigned(q_c11(3 downto 0)); elsif h_c(3) = '0' and w400(0) = '0' then n_sc11 <= unsigned(q_c11(7 downto 4)); end if;
            n_ln <= w405;
            n_l_yd0 <= w406;
            n_l_yd1 <= w407;
            n_l_cd0 <= w408;
            n_l_cd1 <= w409;
            n_og_0 <= w411;
            n_l_ym0 <= w413;
            n_l_ym1 <= w415;
            n_l_cm0 <= w417;
            n_l_cm1 <= w419;
            n_oo <= w422;
            n_oo_d1 <= n_oo;
            n_oo_d2 <= n_oo_d1;
            n_oo_d3 <= n_oo_d2;
            n_oo_d4 <= n_oo_d3;
            n_oo_d5 <= n_oo_d4;
            n_oo_d6 <= n_oo_d5;
            n_oo_d7 <= n_oo_d6;
            n_oo_d8 <= n_oo_d7;
            n_oo_d9 <= n_oo_d8;
            n_oo_d10 <= n_oo_d9;
            n_oo_d11 <= n_oo_d10;
            n_l_yh0 <= w425;
            n_l_yh0_d1 <= n_l_yh0;
            n_l_yh0_d2 <= n_l_yh0_d1;
            n_l_yh0_d3 <= n_l_yh0_d2;
            n_l_yh1 <= w428;
            n_l_ch0 <= w431;
            n_l_ch0_d1 <= n_l_ch0;
            n_l_ch0_d2 <= n_l_ch0_d1;
            n_l_ch0_d3 <= n_l_ch0_d2;
            n_l_ch1 <= w434;
            n_l_ye <= w435;
            n_l_ce <= w436;
            n_l_yg_0 <= w438;
            n_l_yg_1 <= w440;
            n_l_cg_0 <= w442;
            n_l_cg_1 <= w444;
            n_l_yg <= w447;
            n_l_cg <= w450;
            n_l_y <= w452;
            n_l_c <= w454;
            if p_av(C_TW) = '1' then r_lr(to_integer(s_lw)) <= std_logic_vector(n_x_wy & n_x_wc); s_lw <= s_lw + 1; else s_lw <= (others => '0'); end if;
            q_lr <= r_lr(to_integer(s_lr & s_lo));                             -- (by pairs: the two pixels outside on either side repeat the outermost pair)
            if p_ax(54) = '1' then
                s_lo <= not s_lo;
                if s_lo = 1 and p_av(54) = '1' and p_av(53) = '1' then s_lr <= s_lr + 1; end if;
            else
                s_lo <= "0"; s_lr <= (others => '0');
            end if;
            n_lv <= unsigned(q_lr);
            n_lv_d1 <= n_lv;
            n_lv_d2 <= n_lv_d1;
            n_my <= w456;
            n_mc <= w461;
            n_mm_0 <= w462;
            n_mc2_0 <= w463;
            if p_ax(58) = '1' then
                n_xoxxx <= n_xoxxx + 1;
            else
                n_xoxxx <= to_unsigned(2, 2);
            end if;
            n_y1 <= w467;
            n_y1_d1 <= n_y1;
            n_k1 <= w474;
            n_k1_d1 <= n_k1;
            n_k1_d2 <= n_k1_d1;
            n_hu <= w476;
            n_tc_0 <= w479;
            n_tc_1 <= w481;
            n_ym_0 <= w484;
            n_ink <= w488;
            n_tc <= w491;
            n_y2 <= w495;
            n_kt <= w498;
            n_sh_y_0 <= w500;
            n_sh_y_1 <= w502;
            n_k2 <= w505;
            n_sh_y <= w508;
            n_sh_ys <= w513;
            n_sh_ys_d1 <= n_sh_ys;
            n_sh_ys_d2 <= n_sh_ys_d1;
            n_sh_ys_d3 <= n_sh_ys_d2;
            n_sh_ys_d4 <= n_sh_ys_d3;
            n_sh_ys_d5 <= n_sh_ys_d4;
            n_sh_c_0 <= w516;
            n_sh_c_1 <= w518;
            n_sh_c <= w521;
            n_sh_cs <= w523;
            n_sh_cs_d1 <= n_sh_cs;
            n_sh_cs_d2 <= n_sh_cs_d1;
            n_sh_cs_d3 <= n_sh_cs_d2;
            n_sh_cs_d4 <= n_sh_cs_d3;
            n_z_a <= w524;
            n_z_ca <= w525;
            n_z_s <= w527;
            n_z_c <= w531;
            n_z_c_d1 <= n_z_c;
            n_z_c_d2 <= n_z_c_d1;
            n_z_3 <= w533;
            n_z_0 <= w534;
            if p_ax(71) = '1' then
                n_xoxxxxxx <= n_xoxxxxxx + 1;
            else
                n_xoxxxxxx <= to_unsigned(2, 2);
            end if;
            n_oy <= w542;
            n_ou <= w553;
            n_ov <= w563;
        end if;
    end process;

    data_out.y       <= std_logic_vector(n_oy);
    data_out.u       <= std_logic_vector(n_ou);
    data_out.v       <= std_logic_vector(n_ov);
    data_out.avid    <= p_av(C_T);
    data_out.field_n <= s_syo(2);
    data_out.vsync_n <= s_syo(1);
    data_out.hsync_n <= s_syo(0);

end architecture latex;
