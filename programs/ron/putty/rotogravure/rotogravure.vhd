-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Rotogravure
-- Author:              czartroniks
--
-- The picture runs over one to eight printing cylinders that lie across the screen. Each one shows its strip of the picture wrapped round it: stretched
-- flat on the crown, crowded into the dark nip where two cylinders meet, narrower where the paper is further away, with a long shine on the steel.
--
-- Engine:
--   picture   stored whole at 128 x 128 points (4 bits, sharpened, dithered; colour 64 x 32), read anywhere, straight lines in between
--   cylinder  every line knows its cylinder, its angle on it (arc sine) and from these the picture line, the width, the light and the shine: all sums of the
--             little processor, once a line. The pixel pipeline only counts along the line and reads
--
-- Latency: 28 clocks in every mode. processing_delay_clks = 28.
--
-- Controls:
--   registers_in(0)     K1  Cylinders     one drum to eight thin rollers
--   registers_in(1)     K2  Speed         how fast the paper runs
--   registers_in(2)     K3  Perspective   how much further away the nips are than the crowns
--   registers_in(3)     K4  Uneven Sizes  all alike to thick and thin
--   registers_in(4)     K5  Chrome        the long shine and the dark in between
--   registers_in(5)     K6  Camera        strength of the camera over the printed test sheet
--   registers_in(6)(0)  S7  Side          Outside / Hollow: the paper runs over the cylinders, or inside hollow ones
--   registers_in(6)(1)  S8  Direction     All Alike / Alternate: every other cylinder turns the other way
--   registers_in(6)(2)  S9  Gears         One Speed / Own Speeds: each cylinder at its own speed
--   registers_in(6)(3)  S10 Shift         Straight / Sideways: neighbouring cylinders slide apart sideways
--   registers_in(6)(4)  S11 Source        Video / Osc: the test sheet alone
--   registers_in(7)     P12 Curl          from a nearly flat sheet rolling by to paper wrapped halfway round every cylinder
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

architecture rotogravure of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 28;
    constant C_T  : natural := 24;    -- the pipeline's last clock
    constant C_TW : natural := 9;    -- where the picture goes into the stores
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
        variable r : unsigned(n - 1 downto 0);
    begin
        for i in 0 to n - 1 loop
            if i < sh then r(i) := '0';
            elsif i - sh < a'length then r(i) := a(i - sh);
            else r(i) := a(a'length - 1); end if;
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
    signal p_av   : std_logic_vector(0 to C_T) := (others => '0');      -- p_av(t): the pixel at time t of the pipeline lies in the picture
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
    --| S = S_
    --| L = L_
    --|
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
    --| ust = [1092, 1092, 1638, 2913, 2913, 2913, 2913]
    --| us0 = ust[i]
    --| g3 = g3 + ((k3 - g3) >> 2)
    --| g4 = g4 + ((k4 - g4) >> 2)
    --| g5 = g5 + ((k5 - g5) >> 2)
    --| g12 = g12 + ((max(p12, 2600) - g12) >> 2)
    --| if abs(k1 - h1) >= 160:
    --|     h1 = k1
    --| HT = [17280, 8640, 5760, 4320, 3456, 2880, 2469, 2160]
    --| HR = [21000, 0 - 29000, 9000, 27000, 0 - 17000, 0 - 30000, 14000, 0]
    --| HS = [12500, 25500, 9000, 21500, 15500, 27000, 11000, 18500]
    --| E = [0] * 8
    --| YC = [0] * 8
    --| IN = [0] * 8
    --| SC = [0] * 8
    --| AA = [0] * 8
    --| PH = [0] * 8
    --| n1 = (h1 * 0.9999) >> 12
    --| h = HT[n1]
    --| # how far round the cylinder the paper goes: 14 to 87 degrees (16384 = 90)
    --| q = g12 * g12
    --| q = q * q
    --| q = q * q
    --| pm = g12 * 0.311 + q * 0.0915 + 2640
    --| c1 = sin(pm)
    --| ocp = 32767 - sin(pm + 16384)
    --| ip = div(2048, pm)
    --| kk = ((pm * pm) << 1) * 0.42
    --| wr = (g12 * g3) * 0.45 + 16384
    --| kp = g12 * (g3 * 0.52 + 3277)
    --| gp = min(g12 * 1.5 + 3277, 32767)
    --| g1 = gp * 0.58
    --| ga = 16384 - (gp >> 1) + (g1 * 0.1)
    --| gb = g1 * 0.98
    --| kn = min(g12 * 1.4, 32767) * 0.92
    --| kz = (g5 * 0.55) * min(g12 * 1.5, 32767)
    --| ks = g5 * min(g12 * 2 + 6554, 32767)
    --| # the paper: 1/256 points a field
    --| rt = ((k2 * k2) * 0.0148 + 8) * fs * 3.2
    --| hs = hs + (rt * 0.31)
    --| j = 0
    --| a = 0 - 17280
    --| e = a
    --| while j <= n1:
    --|     e = e + h + h
    --|     b = 17360
    --|     if j < n1:
    --|         b = e + (HR[j] * ((h * 0.95) * g4))
    --|     rh = max((b >> 1) - (a >> 1), 60)
    --|     E[j] = b
    --|     YC[j] = a + rh
    --|     z = rt
    --|     if s9 < 0:
    --|         z = rt * HS[j] << 1
    --|     w = (rh * 0.474074) * wr << 1
    --|     if s8 < 0:
    --|         if odd < 0:
    --|             z = 0 - z
    --|             w = 0 - w
    --|     PH[j] = PH[j] + z
    --|     AA[j] = w
    --|     ns = 0
    --|     while rh < 8200:
    --|         rh = rh + rh
    --|         ns = ns + 1
    --|     SC[j] = ns
    --|     IN[j] = div(8192, rh)
    --|     a = b
    --|     odd = 0 - 1 - odd
    --|     j = j + 1
    --| odd = 0
    --| bow = 0 - 17129
    --| if s7 < 0:
    --|     bow = 17129
    --| y = (lp >> 3) - 17280
    --| dy = lp >> 2
    --| j = 0
    --| sd = 0
    --| start()
    --| while True:
    --|     if y >= E[j]:
    --|         j = j + 1
    --|         sd = 0 - 1 - sd
    --|         start()
    --|     ds = ds + dd
    --|     m = ds * inv << 1
    --|     xs = m * c1
    --|     ax = abs(xs) << 1
    --|     k = 0
    --|     i = k + 16
    --|     if ax >= S[i]:
    --|         k = i
    --|     i = k + 8
    --|     if ax >= S[i]:
    --|         k = i
    --|     i = k + 4
    --|     if ax >= S[i]:
    --|         k = i
    --|     i = k + 2
    --|     if ax >= S[i]:
    --|         k = i
    --|     i = k + 1
    --|     if ax >= S[i]:
    --|         k = i
    --|     q = ((ax - S[k]) << 4) * L[k]
    --|     ps = (k << 9) + q
    --|     if xs < 0:
    --|         ps = 0 - ps
    --|     f = ((ps + ps) * ip) << 2
    --|     vv = bb + f * aa
    --|     f2 = (f * f) << 1
    --|     zz = f2 + ((f2 * (16384 - f2)) << 1) * kk
    --|     # width of the picture here: wider views in the nips
    --|     z = zz
    --|     if s7 < 0:
    --|         z = 16384 - zz
    --|     z = kp * z << 1
    --|     us = us0 + us0 * z
    --|     ux = uo - z * 0.1253
    --|     # light from above
    --|     gl = ga + (max((16384 - (zz * ocp)) * 0.8525 + xs * bow, 0) * gb << 1)
    --|     m = 16384 - abs(m)
    --|     if s7 >= 0:
    --|         if m < 1800:
    --|             q = (((1800 - m) << 3) * 0.57) << 1
    --|             gl = gl - ((gl * ((q * q) * kn << 1)) << 1)
    --|     gd = gl - ((gl * (zz * kz)) << 1)
    --|     if s7 < 0:
    --|         xs = 0 - xs
    --|     sp = 0
    --|     q = 2458 - abs(xs + 9175)
    --|     if q >= 0:
    --|         q = (q << 3) * 0.8333
    --|         sp = q * q << 1
    --|     q = 4014 - abs(xs - 10158)
    --|     if q >= 0:
    --|         q = q << 2
    --|         sp = (q * q) * 0.9
    --|     sh2 = sp * ks
    --|     gy = min(gd + sh2 * 0.56, 32400)
    --|     sv = sh2 * 0.0092
    --|     sqv = y * y + x0 + srt
    --|     wait()
    --|     v = vv
    --|     u_0 = ux
    --|     u_s = us
    --|     g = gy
    --|     gc = gd
    --|     s = sv
    --|     sy = y
    --|     sh = y + sht
    --|     sq = sqv
    --|     y = y + dy
    --| def start():
    --|     global ds, dd, inv, aa, bb, uo
    --|     ds = y - dy - YC[j]
    --|     dd = dy
    --|     q = SC[j]
    --|     while q > 0:
    --|         ds = ds + ds
    --|         dd = dd + dd
    --|         q = q - 1
    --|     inv = IN[j]
    --|     aa = AA[j]
    --|     bb = YC[j] * 0.237037 + 4064 + (PH[j] >> 2)
    --|     uo = 0 - 42
    --|     if s10 < 0:
    --|         uo = 470 + (hs >> 2)
    --|         if sd < 0:
    --|             uo = 0 - 554 - (hs >> 2)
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
    --|     r = 25733 - (10539 - q * 0.036355) * q
    --|     return (p * r) << 1

    -- the processor (program below as a listing; one memory for program and numbers)
    type t_cm is array (0 to C_CM - 1) of std_logic_vector(15 downto 0);
    signal r_cm   : t_cm := (
        x"080D", x"83AF", x"8803", x"07B8", x"83B7", x"07B0", x"83BF", x"0315",  -- 000
        x"880A", x"080C", x"D010", x"0805", x"4316", x"1317", x"4318", x"880A",  -- 008
        x"0807", x"4319", x"82C7", x"02C8", x"32C7", x"82C8", x"0807", x"431A",  -- 016
        x"82C7", x"02C9", x"32C7", x"82C9", x"03AF", x"8803", x"07A8", x"82CA",  -- 024
        x"0802", x"32CB", x"431B", x"12CB", x"82CB", x"0803", x"32CC", x"431B",  -- 032
        x"12CC", x"82CC", x"0804", x"32CD", x"431B", x"12CD", x"82CD", x"0806",  -- 040
        x"331C", x"E033", x"0315", x"131C", x"32CE", x"431B", x"12CE", x"82CE",  -- 048
        x"0800", x"32CF", x"E03C", x"431D", x"331E", x"D040", x"0800", x"82CF",  -- 056
        x"02CF", x"431F", x"4320", x"82D0", x"8803", x"07A0", x"82D1", x"02CE",  -- 064
        x"42CE", x"82D2", x"42D2", x"82D2", x"42D2", x"82D2", x"4321", x"82C7",  -- 072
        x"02CE", x"4322", x"12C7", x"1323", x"82D3", x"82D4", x"0324", x"8273",  -- 080
        x"C255", x"82D5", x"02D3", x"1316", x"82D4", x"0325", x"8273", x"C255",  -- 088
        x"82C7", x"0326", x"32C7", x"82D6", x"0327", x"82D7", x"02D3", x"82D8",  -- 096
        x"0328", x"8290", x"C274", x"82D9", x"02D3", x"42D3", x"1810", x"4329",  -- 104
        x"82DA", x"02CE", x"42CB", x"432A", x"1316", x"82DB", x"02CB", x"432B",  -- 112
        x"132C", x"42CE", x"82DC", x"02CE", x"4316", x"12CE", x"132C", x"3326",  -- 120
        x"D082", x"0315", x"1326", x"82DD", x"432D", x"82DE", x"432C", x"82C7",  -- 128
        x"02DD", x"4316", x"82DF", x"0316", x"32DF", x"12C7", x"82E0", x"02DE",  -- 136
        x"432E", x"82E1", x"02CE", x"432F", x"12CE", x"3326", x"D098", x"0315",  -- 144
        x"1326", x"4330", x"82E2", x"02CE", x"4316", x"12CE", x"3326", x"D0A1",  -- 152
        x"0315", x"1326", x"82DF", x"02CD", x"4331", x"42DF", x"82E3", x"02CE",  -- 160
        x"1810", x"1332", x"3326", x"D0AD", x"0315", x"1326", x"42CD", x"82E4",  -- 168
        x"0801", x"4801", x"4333", x"1320", x"4807", x"82C7", x"4334", x"12C7",  -- 176
        x"1810", x"82E5", x"4335", x"12E6", x"82E6", x"0315", x"82E7", x"0336",  -- 184
        x"82E8", x"82E9", x"02D0", x"32E7", x"D12D", x"02E9", x"12D1", x"12D1",  -- 192
        x"82E9", x"0337", x"82EA", x"02E7", x"32D0", x"E0D8", x"02D1", x"4338",  -- 200
        x"42CC", x"82C7", x"02E7", x"8803", x"0798", x"42C7", x"12E9", x"82EA",  -- 208
        x"02E8", x"4316", x"82C7", x"02EA", x"4316", x"32C7", x"3339", x"E0E1",  -- 216
        x"0315", x"1339", x"82EB", x"02E7", x"8803", x"02EA", x"8788", x"02E8",  -- 224
        x"12EB", x"8780", x"02E5", x"82EC", x"080A", x"E0F2", x"02E5", x"4790",  -- 232
        x"1810", x"82EC", x"02EB", x"433A", x"42DB", x"1810", x"82ED", x"0809",  -- 240
        x"E101", x"02EE", x"E101", x"0315", x"32EC", x"82EC", x"0315", x"32ED",  -- 248
        x"82ED", x"02E7", x"8803", x"0760", x"12EC", x"8760", x"02ED", x"8768",  -- 256
        x"0315", x"82EF", x"02EB", x"333B", x"E114", x"02EB", x"12EB", x"82EB",  -- 264
        x"02EF", x"133C", x"82EF", x"C10A", x"02E7", x"8803", x"02EF", x"8770",  -- 272
        x"031B", x"82D7", x"02EB", x"82D8", x"033D", x"8290", x"C274", x"82C7",  -- 280
        x"02E7", x"8803", x"02C7", x"8778", x"02EA", x"82E8", x"033E", x"32EE",  -- 288
        x"82EE", x"02E7", x"133C", x"82E7", x"C0C2", x"0315", x"82EE", x"033F",  -- 296
        x"82F0", x"0808", x"E135", x"0340", x"82F0", x"03B7", x"4341", x"3342",  -- 304
        x"82F1", x"03B7", x"431B", x"82F2", x"0315", x"82E7", x"82F3", x"0343",  -- 312
        x"82C6", x"C291", x"02E7", x"8803", x"02F1", x"3788", x"D150", x"02E7",  -- 320
        x"133C", x"82E7", x"033E", x"32F3", x"82F3", x"0344", x"82C6", x"C291",  -- 328
        x"02F5", x"12F4", x"82F5", x"42F6", x"1810", x"82F7", x"42D5", x"82F8",  -- 336
        x"E15A", x"431D", x"1810", x"82F9", x"0315", x"82FA", x"1345", x"83AF",  -- 344
        x"8803", x"02F9", x"37E0", x"D166", x"03AF", x"82FA", x"02FA", x"1320",  -- 352
        x"83AF", x"8803", x"02F9", x"37E0", x"D16F", x"03AF", x"82FA", x"02FA",  -- 360
        x"1346", x"83AF", x"8803", x"02F9", x"37E0", x"D178", x"03AF", x"82FA",  -- 368
        x"02FA", x"1347", x"83AF", x"8803", x"02F9", x"37E0", x"D181", x"03AF",  -- 376
        x"82FA", x"02FA", x"133C", x"83AF", x"8803", x"02F9", x"37E0", x"D18A",  -- 384
        x"03AF", x"82FA", x"02FA", x"8803", x"07C0", x"82C7", x"02F9", x"37E0",  -- 392
        x"1810", x"1810", x"1810", x"1810", x"42C7", x"82D2", x"02FA", x"1810",  -- 400
        x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 408
        x"12D2", x"82FB", x"02F8", x"E1A7", x"0315", x"32FB", x"82FB", x"02FB",  -- 416
        x"12FB", x"42D9", x"1810", x"1810", x"82FC", x"42FE", x"12FD", x"82FF",  -- 424
        x"02FC", x"42FC", x"1810", x"8300", x"0316", x"3300", x"4300", x"1810",  -- 432
        x"42DA", x"1300", x"8301", x"82EC", x"0808", x"E1C1", x"0316", x"3301",  -- 440
        x"82EC", x"02DC", x"42EC", x"1810", x"82EC", x"02CA", x"42EC", x"12CA",  -- 448
        x"8302", x"02EC", x"4348", x"82C7", x"0303", x"32C7", x"8304", x"02F8",  -- 456
        x"42F0", x"82C7", x"0301", x"42D6", x"82DF", x"0316", x"32DF", x"4349",  -- 464
        x"12C7", x"E1DB", x"0315", x"42E1", x"1810", x"12E0", x"8305", x"02F7",  -- 472
        x"E1E2", x"431D", x"82DF", x"0316", x"32DF", x"82F7", x"0808", x"D1FC",  -- 480
        x"02F7", x"334A", x"E1FC", x"034A", x"32F7", x"1810", x"1810", x"1810",  -- 488
        x"434B", x"1810", x"82D2", x"42D2", x"42E2", x"1810", x"4305", x"1810",  -- 496
        x"82C7", x"0305", x"32C7", x"8305", x"0301", x"42E3", x"4305", x"1810",  -- 504
        x"82C7", x"0305", x"32C7", x"8306", x"0808", x"E209", x"0315", x"32F8",  -- 512
        x"82F8", x"0315", x"8307", x"02F8", x"134C", x"E20F", x"431D", x"82DF",  -- 520
        x"034D", x"32DF", x"82D2", x"D21C", x"1810", x"1810", x"1810", x"434E",  -- 528
        x"82D2", x"42D2", x"1810", x"8307", x"02F8", x"3335", x"E220", x"431D",  -- 536
        x"82DF", x"034F", x"32DF", x"82D2", x"D22B", x"1810", x"1810", x"82D2",  -- 544
        x"42D2", x"4350", x"8307", x"0307", x"42E4", x"8308", x"4351", x"1306",  -- 552
        x"3352", x"D233", x"0315", x"1352", x"8309", x"0308", x"4353", x"830A",  -- 560
        x"02F1", x"42F1", x"13BF", x"12C9", x"830B", x"A000", x"02FF", x"8812",  -- 568
        x"0304", x"8811", x"0302", x"880C", x"0309", x"8821", x"0306", x"8814",  -- 576
        x"030A", x"8822", x"02F1", x"8806", x"12C8", x"8805", x"030B", x"8809",  -- 584
        x"02F1", x"12F2", x"82F1", x"C142", x"C254", x"02D4", x"3316", x"D25C",  -- 592
        x"0326", x"32D4", x"82D4", x"C262", x"02D4", x"3354", x"E262", x"031D",  -- 600
        x"32D4", x"82D4", x"02D4", x"12D4", x"82D4", x"42D4", x"830C", x"4355",  -- 608
        x"830D", x"0356", x"330D", x"430C", x"830E", x"0357", x"330E", x"830F",  -- 616
        x"02D4", x"430F", x"1810", x"C255", x"0315", x"8310", x"0358", x"8311",  -- 624
        x"0315", x"3311", x"E28F", x"0310", x"1310", x"8310", x"02D7", x"12D7",  -- 632
        x"32D8", x"8312", x"D288", x"82D7", x"0310", x"133C", x"8310", x"C28B",  -- 640
        x"02D7", x"12D7", x"82D7", x"0311", x"333C", x"8311", x"C278", x"0310",  -- 648
        x"C274", x"02E7", x"8803", x"02F1", x"32F2", x"3780", x"82F5", x"02F2",  -- 656
        x"82F4", x"0770", x"8313", x"0315", x"3313", x"E2A8", x"02F5", x"12F5",  -- 664
        x"82F5", x"02F4", x"12F4", x"82F4", x"0313", x"333C", x"8313", x"C29B",  -- 672
        x"02E7", x"8803", x"0778", x"82F6", x"0768", x"82FE", x"0760", x"431B",  -- 680
        x"8314", x"0780", x"4359", x"135A", x"1314", x"82FD", x"035B", x"8303",  -- 688
        x"080B", x"E2C6", x"02E6", x"431B", x"135C", x"8303", x"02F3", x"E2C6",  -- 696
        x"02E6", x"431B", x"8314", x"035D", x"3314", x"8303", x"C291", x"0000",  -- 704
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 712
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 720
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 728
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 736
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 744
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 752
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 760
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 768
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 776
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"4000", x"0190",  -- 784
        x"0020", x"0200", x"0040", x"2000", x"0A28", x"8000", x"00A0", x"7FFD",  -- 792
        x"0008", x"0BB6", x"27CF", x"0A50", x"C059", x"C060", x"7FFF", x"0800",  -- 800
        x"C06B", x"35C3", x"399A", x"428F", x"0CCD", x"4A3D", x"7D71", x"3333",  -- 808
        x"75C3", x"4666", x"199A", x"01E5", x"4CCD", x"27AE", x"BC80", x"43D0",  -- 816
        x"799A", x"003C", x"3CAE", x"2008", x"0001", x"C11F", x"FFFF", x"BD17",  -- 824
        x"42E9", x"1000", x"4380", x"C142", x"C150", x"0010", x"0004", x"0002",  -- 832
        x"100A", x"6D1F", x"0708", x"48F6", x"23D7", x"099A", x"6AAA", x"0FAE",  -- 840
        x"7333", x"47AE", x"7E90", x"012D", x"C000", x"04A7", x"292B", x"6485",  -- 848
        x"000F", x"1E57", x"0FE0", x"FFD6", x"01D6", x"FDD6", x"0000", x"0000",  -- 856
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 864
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 872
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 880
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 888
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 896
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 904
        x"30D4", x"639C", x"2328", x"53FC", x"3C8C", x"6978", x"2AF8", x"4844",  -- 912
        x"5208", x"8EB8", x"2328", x"6978", x"BD98", x"8AD0", x"36B0", x"0000",  -- 920
        x"4380", x"21C0", x"1680", x"10E0", x"0D80", x"0B40", x"09A5", x"0870",  -- 928
        x"0444", x"0444", x"0666", x"0B61", x"0B61", x"0B61", x"0B61", x"0000",  -- 936
        x"70F8", x"70F8", x"7134", x"3FFC", x"3FFC", x"3FFC", x"3FFC", x"0000",  -- 944
        x"0080", x"0100", x"00C0", x"0120", x"0240", x"00F0", x"01E0", x"0000",  -- 952
        x"028C", x"028E", x"0291", x"0296", x"029C", x"02A5", x"02AF", x"02BB",  -- 960
        x"02C9", x"02DA", x"02EE", x"0304", x"031D", x"033B", x"035D", x"0385",  -- 968
        x"03B2", x"03E6", x"0423", x"046C", x"04C3", x"052A", x"05AA", x"0648",  -- 976
        x"0713", x"0821", x"098C", x"0BA3", x"0EE5", x"14CB", x"226C", x"6907",  -- 984
        x"0000", x"0648", x"0C8C", x"12C8", x"18F9", x"1F1A", x"2528", x"2B1F",  -- 992
        x"30FC", x"36BA", x"3C57", x"41CE", x"471D", x"4C40", x"5134", x"55F6",  -- 1000
        x"5A82", x"5ED7", x"62F2", x"66D0", x"6A6E", x"6DCA", x"70E3", x"73B6",  -- 1008
        x"7642", x"7885", x"7A7D", x"7C2A", x"7D8A", x"7E9D", x"7F62", x"7FD9"   -- 1016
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

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_sy : signal is true;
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
    signal o_u_0 : std_logic;
    signal o_u_s : std_logic;
    signal o_v : std_logic;
    signal o_g : std_logic;
    signal o_gc : std_logic;
    signal o_s : std_logic;

    -- the pixel pipeline
    signal p_sh : unsigned(16 downto 0) := to_unsigned(0, 17);
    signal p_sy : unsigned(15 downto 0) := to_unsigned(0, 16);
    signal p_cam : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_v : unsigned(14 downto 0) := to_unsigned(0, 15);
    signal p_g : unsigned(14 downto 0) := to_unsigned(0, 15);
    signal p_gc : unsigned(14 downto 0) := to_unsigned(0, 15);
    signal p_s : unsigned(7 downto 0) := to_unsigned(0, 8);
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
    signal n_sx : unsigned(12 downto 0) := (others => '0');
    signal n_sq : unsigned(18 downto 0) := (others => '0');
    signal r_sq : unsigned(11 downto 0) := (others => '0');
    signal n_sq_d : unsigned(14 downto 0) := (others => '0');
    signal n_s_z : unsigned(6 downto 0) := (others => '0');
    signal w0 : unsigned(10 downto 0);
    signal w1 : unsigned(11 downto 0);
    signal w2 : unsigned(12 downto 0);
    signal w3 : unsigned(10 downto 0);
    signal w4 : unsigned(0 downto 0);
    signal w5 : unsigned(0 downto 0);
    signal w6 : unsigned(0 downto 0);
    signal w7 : unsigned(5 downto 0);
    signal w8 : unsigned(6 downto 0);
    signal w9 : unsigned(0 downto 0);
    signal w10 : unsigned(0 downto 0);
    signal w11 : unsigned(0 downto 0);
    signal w12 : unsigned(0 downto 0);
    signal w13 : unsigned(6 downto 0);
    signal n_s_zl : unsigned(6 downto 0) := (others => '0');
    signal w14 : unsigned(0 downto 0);
    signal w15 : unsigned(0 downto 0);
    signal w16 : unsigned(5 downto 0);
    signal w17 : unsigned(6 downto 0);
    signal w18 : unsigned(0 downto 0);
    signal w19 : unsigned(0 downto 0);
    signal w20 : unsigned(0 downto 0);
    signal w21 : unsigned(0 downto 0);
    signal w22 : unsigned(6 downto 0);
    signal n_s_bar : unsigned(0 downto 0) := (others => '0');
    signal w23 : unsigned(0 downto 0);
    signal n_s_g : unsigned(0 downto 0) := (others => '0');
    signal w24 : unsigned(2 downto 0);
    signal w25 : unsigned(0 downto 0);
    signal w26 : unsigned(0 downto 0);
    signal w27 : unsigned(10 downto 0);
    signal w28 : unsigned(6 downto 0);
    signal w29 : unsigned(6 downto 0);
    signal w30 : unsigned(6 downto 0);
    signal w31 : unsigned(2 downto 0);
    signal w32 : unsigned(0 downto 0);
    signal w33 : unsigned(0 downto 0);
    signal w34 : unsigned(0 downto 0);
    signal n_s_r : unsigned(0 downto 0) := (others => '0');
    signal w35 : unsigned(1 downto 0);
    signal w36 : unsigned(0 downto 0);
    signal w37 : unsigned(0 downto 0);
    signal n_u : unsigned(21 downto 0) := (others => '0');
    signal r_u : unsigned(21 downto 0) := (others => '0');
    signal r_u_l : std_logic := '0';
    signal n_s_y : unsigned(7 downto 0) := (others => '0');
    signal w38 : unsigned(3 downto 0);
    signal w39 : unsigned(7 downto 0);
    signal w40 : unsigned(6 downto 0);
    signal w41 : unsigned(7 downto 0);
    signal w42 : unsigned(8 downto 0);
    signal w43 : unsigned(8 downto 0);
    signal w44 : unsigned(7 downto 0);
    signal w45 : unsigned(7 downto 0);
    signal w46 : unsigned(7 downto 0);
    signal n_s_y_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_s_y_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_s_y_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_s_c : unsigned(6 downto 0) := (others => '0');
    signal w47 : unsigned(0 downto 0);
    signal w48 : unsigned(0 downto 0);
    signal w49 : unsigned(6 downto 0);
    signal w50 : unsigned(6 downto 0);
    signal w51 : unsigned(7 downto 0);
    signal w52 : unsigned(7 downto 0);
    signal w53 : unsigned(6 downto 0);
    signal w54 : unsigned(6 downto 0);
    signal n_s_c_d1 : unsigned(6 downto 0) := (others => '0');
    signal n_s_c_d2 : unsigned(6 downto 0) := (others => '0');
    signal n_s_c_d3 : unsigned(6 downto 0) := (others => '0');
    signal n_c_u : unsigned(13 downto 0) := (others => '0');
    signal w55 : unsigned(11 downto 0);
    signal w56 : unsigned(1 downto 0);
    signal w57 : unsigned(0 downto 0);
    signal w58 : unsigned(3 downto 0);
    signal w59 : unsigned(2 downto 0);
    signal w60 : unsigned(14 downto 0);
    signal w61 : unsigned(13 downto 0);
    signal n_c_v : unsigned(13 downto 0) := (others => '0');
    signal w62 : unsigned(12 downto 0);
    signal w63 : unsigned(1 downto 0);
    signal w64 : unsigned(0 downto 0);
    signal w65 : unsigned(3 downto 0);
    signal w66 : unsigned(2 downto 0);
    signal w67 : unsigned(14 downto 0);
    signal w68 : unsigned(13 downto 0);
    signal n_c_cu : unsigned(11 downto 0) := (others => '0');
    signal w69 : unsigned(10 downto 0);
    signal w70 : unsigned(1 downto 0);
    signal w71 : unsigned(0 downto 0);
    signal w72 : unsigned(4 downto 0);
    signal w73 : unsigned(3 downto 0);
    signal w74 : unsigned(12 downto 0);
    signal w75 : unsigned(11 downto 0);
    signal n_c_cv : unsigned(10 downto 0) := (others => '0');
    signal w76 : unsigned(10 downto 0);
    signal w77 : unsigned(2 downto 0);
    signal w78 : unsigned(0 downto 0);
    signal w79 : unsigned(4 downto 0);
    signal w80 : unsigned(4 downto 0);
    signal w81 : unsigned(11 downto 0);
    signal w82 : unsigned(10 downto 0);
    signal n_x_dy : unsigned(8 downto 0) := (others => '0');
    signal w83 : unsigned(8 downto 0);
    signal n_x_dy_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_x_dc : unsigned(8 downto 0) := (others => '0');
    signal w84 : unsigned(8 downto 0);
    signal n_x_dc_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_c_ve : unsigned(5 downto 0) := (others => '0');
    signal w85 : unsigned(11 downto 0);
    signal w86 : unsigned(5 downto 0);
    signal w87 : unsigned(5 downto 0);
    signal w88 : unsigned(0 downto 0);
    signal w89 : unsigned(0 downto 0);
    signal w90 : unsigned(6 downto 0);
    signal w91 : unsigned(5 downto 0);
    signal w92 : unsigned(5 downto 0);
    signal n_c_vo : unsigned(5 downto 0) := (others => '0');
    signal w93 : unsigned(5 downto 0);
    signal w94 : unsigned(5 downto 0);
    signal n_c_vf : unsigned(4 downto 0) := (others => '0');
    signal w95 : unsigned(0 downto 0);
    signal w96 : unsigned(6 downto 0);
    signal w97 : unsigned(6 downto 0);
    signal w98 : unsigned(0 downto 0);
    signal w99 : unsigned(3 downto 0);
    signal w100 : unsigned(3 downto 0);
    signal w101 : unsigned(0 downto 0);
    signal w102 : unsigned(3 downto 0);
    signal w103 : unsigned(0 downto 0);
    signal w104 : unsigned(4 downto 0);
    signal n_c_vf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_ue : unsigned(5 downto 0) := (others => '0');
    signal w105 : unsigned(11 downto 0);
    signal w106 : unsigned(5 downto 0);
    signal w107 : unsigned(5 downto 0);
    signal w108 : unsigned(0 downto 0);
    signal w109 : unsigned(0 downto 0);
    signal w110 : unsigned(6 downto 0);
    signal w111 : unsigned(5 downto 0);
    signal w112 : unsigned(5 downto 0);
    signal n_c_uo : unsigned(5 downto 0) := (others => '0');
    signal w113 : unsigned(5 downto 0);
    signal w114 : unsigned(5 downto 0);
    signal n_c_uf : unsigned(4 downto 0) := (others => '0');
    signal w115 : unsigned(0 downto 0);
    signal w116 : unsigned(6 downto 0);
    signal w117 : unsigned(6 downto 0);
    signal w118 : unsigned(0 downto 0);
    signal w119 : unsigned(3 downto 0);
    signal w120 : unsigned(3 downto 0);
    signal w121 : unsigned(0 downto 0);
    signal w122 : unsigned(3 downto 0);
    signal w123 : unsigned(0 downto 0);
    signal w124 : unsigned(4 downto 0);
    signal n_c_uf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qe : unsigned(3 downto 0) := (others => '0');
    signal w125 : unsigned(9 downto 0);
    signal w126 : unsigned(3 downto 0);
    signal w127 : unsigned(3 downto 0);
    signal w128 : unsigned(0 downto 0);
    signal w129 : unsigned(0 downto 0);
    signal w130 : unsigned(4 downto 0);
    signal w131 : unsigned(3 downto 0);
    signal w132 : unsigned(3 downto 0);
    signal n_c_qo : unsigned(3 downto 0) := (others => '0');
    signal w133 : unsigned(3 downto 0);
    signal w134 : unsigned(3 downto 0);
    signal n_c_qf : unsigned(4 downto 0) := (others => '0');
    signal w135 : unsigned(0 downto 0);
    signal w136 : unsigned(4 downto 0);
    signal w137 : unsigned(4 downto 0);
    signal w138 : unsigned(0 downto 0);
    signal w139 : unsigned(3 downto 0);
    signal w140 : unsigned(3 downto 0);
    signal w141 : unsigned(0 downto 0);
    signal w142 : unsigned(3 downto 0);
    signal w143 : unsigned(0 downto 0);
    signal w144 : unsigned(4 downto 0);
    signal n_c_qf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pe : unsigned(4 downto 0) := (others => '0');
    signal w145 : unsigned(10 downto 0);
    signal w146 : unsigned(4 downto 0);
    signal w147 : unsigned(4 downto 0);
    signal w148 : unsigned(0 downto 0);
    signal w149 : unsigned(0 downto 0);
    signal w150 : unsigned(5 downto 0);
    signal w151 : unsigned(4 downto 0);
    signal w152 : unsigned(4 downto 0);
    signal n_c_po : unsigned(4 downto 0) := (others => '0');
    signal w153 : unsigned(4 downto 0);
    signal w154 : unsigned(4 downto 0);
    signal n_c_pf : unsigned(4 downto 0) := (others => '0');
    signal w155 : unsigned(0 downto 0);
    signal w156 : unsigned(5 downto 0);
    signal w157 : unsigned(5 downto 0);
    signal w158 : unsigned(0 downto 0);
    signal w159 : unsigned(3 downto 0);
    signal w160 : unsigned(3 downto 0);
    signal w161 : unsigned(0 downto 0);
    signal w162 : unsigned(3 downto 0);
    signal w163 : unsigned(0 downto 0);
    signal w164 : unsigned(4 downto 0);
    signal n_c_pf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_x_my : unsigned(12 downto 0) := (others => '0');
    signal w165 : unsigned(3 downto 0);
    signal w166 : unsigned(12 downto 0);
    signal n_x_mc : unsigned(12 downto 0) := (others => '0');
    signal w167 : unsigned(3 downto 0);
    signal w168 : unsigned(12 downto 0);
    signal n_x_ty : unsigned(8 downto 0) := (others => '0');
    signal w169 : unsigned(12 downto 0);
    signal w170 : unsigned(0 downto 0);
    signal w171 : unsigned(12 downto 0);
    signal w172 : unsigned(8 downto 0);
    signal n_x_tc : unsigned(8 downto 0) := (others => '0');
    signal w173 : unsigned(12 downto 0);
    signal w174 : unsigned(0 downto 0);
    signal w175 : unsigned(12 downto 0);
    signal w176 : unsigned(8 downto 0);
    signal n_st00 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st01 : unsigned(3 downto 0) := (others => '0');
    signal n_st10 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st11 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00 : unsigned(3 downto 0) := (others => '0');
    signal w177 : unsigned(0 downto 0);
    signal n_sc00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc01 : unsigned(3 downto 0) := (others => '0');
    signal w178 : unsigned(0 downto 0);
    signal n_sc10 : unsigned(3 downto 0) := (others => '0');
    signal w179 : unsigned(0 downto 0);
    signal n_sc10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc11 : unsigned(3 downto 0) := (others => '0');
    signal w180 : unsigned(0 downto 0);
    signal n_x_wy : unsigned(7 downto 0) := (others => '0');
    signal w181 : unsigned(9 downto 0);
    signal w182 : unsigned(7 downto 0);
    signal n_x_wc : unsigned(7 downto 0) := (others => '0');
    signal w183 : unsigned(8 downto 0);
    signal w184 : unsigned(7 downto 0);
    signal n_l_yd0 : unsigned(4 downto 0) := (others => '0');
    signal w185 : unsigned(4 downto 0);
    signal n_l_yd1 : unsigned(4 downto 0) := (others => '0');
    signal w186 : unsigned(4 downto 0);
    signal n_l_cd0 : unsigned(4 downto 0) := (others => '0');
    signal w187 : unsigned(4 downto 0);
    signal n_l_cd1 : unsigned(4 downto 0) := (others => '0');
    signal w188 : unsigned(4 downto 0);
    signal n_l_ym0 : unsigned(8 downto 0) := (others => '0');
    signal w189 : unsigned(9 downto 0);
    signal w190 : unsigned(8 downto 0);
    signal n_l_ym1 : unsigned(8 downto 0) := (others => '0');
    signal w191 : unsigned(9 downto 0);
    signal w192 : unsigned(8 downto 0);
    signal n_l_cm0 : unsigned(8 downto 0) := (others => '0');
    signal w193 : unsigned(9 downto 0);
    signal w194 : unsigned(8 downto 0);
    signal n_l_cm1 : unsigned(8 downto 0) := (others => '0');
    signal w195 : unsigned(9 downto 0);
    signal w196 : unsigned(8 downto 0);
    signal n_l_yh0 : unsigned(7 downto 0) := (others => '0');
    signal w197 : unsigned(7 downto 0);
    signal w198 : unsigned(9 downto 0);
    signal w199 : unsigned(7 downto 0);
    signal n_l_yh0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh1 : unsigned(7 downto 0) := (others => '0');
    signal w200 : unsigned(7 downto 0);
    signal w201 : unsigned(9 downto 0);
    signal w202 : unsigned(7 downto 0);
    signal n_l_ch0 : unsigned(7 downto 0) := (others => '0');
    signal w203 : unsigned(7 downto 0);
    signal w204 : unsigned(9 downto 0);
    signal w205 : unsigned(7 downto 0);
    signal n_l_ch0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch1 : unsigned(7 downto 0) := (others => '0');
    signal w206 : unsigned(7 downto 0);
    signal w207 : unsigned(9 downto 0);
    signal w208 : unsigned(7 downto 0);
    signal n_l_ye : unsigned(8 downto 0) := (others => '0');
    signal w209 : unsigned(8 downto 0);
    signal n_l_ce : unsigned(8 downto 0) := (others => '0');
    signal w210 : unsigned(8 downto 0);
    signal n_l_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w211 : unsigned(2 downto 0);
    signal w212 : unsigned(11 downto 0);
    signal n_l_yg_1 : unsigned(10 downto 0) := (others => '0');
    signal w213 : unsigned(1 downto 0);
    signal w214 : unsigned(10 downto 0);
    signal n_l_cg_0 : unsigned(11 downto 0) := (others => '0');
    signal w215 : unsigned(2 downto 0);
    signal w216 : unsigned(11 downto 0);
    signal n_l_cg_1 : unsigned(10 downto 0) := (others => '0');
    signal w217 : unsigned(1 downto 0);
    signal w218 : unsigned(10 downto 0);
    signal n_l_yg : unsigned(8 downto 0) := (others => '0');
    signal w219 : unsigned(13 downto 0);
    signal w220 : unsigned(13 downto 0);
    signal w221 : unsigned(8 downto 0);
    signal n_l_cg : unsigned(8 downto 0) := (others => '0');
    signal w222 : unsigned(13 downto 0);
    signal w223 : unsigned(13 downto 0);
    signal w224 : unsigned(8 downto 0);
    signal n_l_y : unsigned(7 downto 0) := (others => '0');
    signal w225 : unsigned(9 downto 0);
    signal w226 : unsigned(7 downto 0);
    signal n_l_c : unsigned(7 downto 0) := (others => '0');
    signal w227 : unsigned(9 downto 0);
    signal w228 : unsigned(7 downto 0);
    signal n_sh_y_0 : unsigned(11 downto 0) := (others => '0');
    signal w229 : unsigned(6 downto 0);
    signal w230 : unsigned(3 downto 0);
    signal w231 : unsigned(11 downto 0);
    signal n_sh_y_1 : unsigned(10 downto 0) := (others => '0');
    signal w232 : unsigned(2 downto 0);
    signal w233 : unsigned(10 downto 0);
    signal n_sh_c_0 : unsigned(11 downto 0) := (others => '0');
    signal w234 : unsigned(5 downto 0);
    signal w235 : unsigned(3 downto 0);
    signal w236 : unsigned(11 downto 0);
    signal n_sh_c_1 : unsigned(9 downto 0) := (others => '0');
    signal w237 : unsigned(1 downto 0);
    signal w238 : unsigned(9 downto 0);
    signal n_sh_y : unsigned(8 downto 0) := (others => '0');
    signal w239 : unsigned(14 downto 0);
    signal w240 : unsigned(14 downto 0);
    signal w241 : unsigned(8 downto 0);
    signal n_sh_c : unsigned(8 downto 0) := (others => '0');
    signal w242 : unsigned(13 downto 0);
    signal w243 : unsigned(13 downto 0);
    signal w244 : unsigned(8 downto 0);
    signal n_sh_ys : unsigned(7 downto 0) := (others => '0');
    signal w245 : unsigned(0 downto 0);
    signal w246 : unsigned(9 downto 0);
    signal w247 : unsigned(1 downto 0);
    signal w248 : unsigned(0 downto 0);
    signal w249 : unsigned(7 downto 0);
    signal n_sh_ys_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_cs : unsigned(7 downto 0) := (others => '0');
    signal w250 : unsigned(0 downto 0);
    signal w251 : unsigned(7 downto 0);
    signal n_sh_cs_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_cs_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_cs_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_cs_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_z_a : unsigned(8 downto 0) := (others => '0');
    signal w252 : unsigned(8 downto 0);
    signal n_z_ca : unsigned(8 downto 0) := (others => '0');
    signal w253 : unsigned(8 downto 0);
    signal n_z_s : unsigned(9 downto 0) := (others => '0');
    signal w254 : unsigned(8 downto 0);
    signal w255 : unsigned(9 downto 0);
    signal n_z_c : unsigned(7 downto 0) := (others => '0');
    signal w256 : unsigned(8 downto 0);
    signal w257 : unsigned(9 downto 0);
    signal w258 : unsigned(6 downto 0);
    signal w259 : unsigned(7 downto 0);
    signal n_z_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_3 : unsigned(11 downto 0) := (others => '0');
    signal w260 : unsigned(10 downto 0);
    signal w261 : unsigned(11 downto 0);
    signal n_z_0 : unsigned(8 downto 0) := (others => '0');
    signal w262 : unsigned(8 downto 0);
    signal n_oy : unsigned(9 downto 0) := (others => '0');
    signal w263 : unsigned(12 downto 0);
    signal w264 : unsigned(12 downto 0);
    signal w265 : unsigned(9 downto 0);
    signal w266 : unsigned(12 downto 0);
    signal w267 : unsigned(9 downto 0);
    signal w268 : unsigned(0 downto 0);
    signal w269 : unsigned(6 downto 0);
    signal w270 : unsigned(9 downto 0);
    signal n_ou : unsigned(9 downto 0) := (others => '0');
    signal w271 : unsigned(0 downto 0);
    signal w272 : unsigned(6 downto 0);
    signal w273 : unsigned(7 downto 0);
    signal w274 : unsigned(0 downto 0);
    signal w275 : unsigned(0 downto 0);
    signal w276 : unsigned(6 downto 0);
    signal w277 : unsigned(0 downto 0);
    signal w278 : unsigned(0 downto 0);
    signal w279 : unsigned(9 downto 0);
    signal w280 : unsigned(0 downto 0);
    signal w281 : unsigned(9 downto 0);
    signal w282 : unsigned(9 downto 0);
    signal n_ov : unsigned(9 downto 0) := (others => '0');
    signal w283 : unsigned(6 downto 0);
    signal w284 : unsigned(7 downto 0);
    signal w285 : unsigned(0 downto 0);
    signal w286 : unsigned(0 downto 0);
    signal w287 : unsigned(6 downto 0);
    signal w288 : unsigned(0 downto 0);
    signal w289 : unsigned(0 downto 0);
    signal w290 : unsigned(9 downto 0);
    signal w291 : unsigned(0 downto 0);
    signal w292 : unsigned(9 downto 0);
    signal w293 : unsigned(9 downto 0);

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
    o_u_0 <= c_ow and c_ir(4) and c_ir(0);
    o_u_s <= c_ow and c_ir(3) and c_ir(2);
    o_v <= c_ow and c_ir(4) and c_ir(1);
    o_g <= c_ow and c_ir(5) and c_ir(0);
    o_gc <= c_ow and c_ir(4) and c_ir(2);
    o_s <= c_ow and c_ir(5) and c_ir(1);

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

    ---------------------------------------------------------------------------
    -- The pixel pipeline
    ---------------------------------------------------------------------------
    w0 <= f_sx(n_sx(12 downto 1), 11);
    w1 <= p_sh(16 downto 5);
    w2 <= f_sx(w0, 13) + f_zx(w1, 13);
    w3 <= w2(10 downto 0);
    w4 <= w3(9 downto 9);
    w5 <= n_xo(0 downto 0);
    w6 <= w4 xor w5;
    w7 <= w3(8 downto 3);
    w8 <= w6 & w7;
    w9 <= w3(10 downto 10);
    w10 <= w3(9 downto 9);
    w11 <= w10 and w5;
    w12 <= w9 xor w11;
    w13 <= w8 xor (6 downto 0 => w12(0));
    w14 <= w3(9 downto 9);
    w15 <= not w14;
    w16 <= w3(8 downto 3);
    w17 <= w15 & w16;
    w18 <= w3(10 downto 10);
    w19 <= w3(9 downto 9);
    w20 <= w18 xor w19;
    w21 <= not w20;
    w22 <= w17 xor (6 downto 0 => w21(0));
    w23 <= n_sx(9 downto 9);
    w24 <= n_sx(7 downto 5);
    w25 <= "0";
    w26 <= "1" when w24 = f_zx(w25, 3) else "0";
    w27 <= p_sy(15 downto 5);
    w28 <= w27(6 downto 0);
    w29 <= "1000000";
    w30 <= w28 xor w29;
    w31 <= w30(6 downto 4);
    w32 <= "0";
    w33 <= "1" when w31 = f_zx(w32, 3) else "0";
    w34 <= w26 or w33;
    w35 <= n_sq(18 downto 17);
    w36 <= "0";
    w37 <= "1" when w35 = f_zx(w36, 2) else "0";
    w38 <= "1100";
    w39 <= "11011000";
    w40 <= "1001000";
    w41 <= f_zx(n_s_zl, 8) + f_zx(w40, 8);
    w42 <= w41 & "0";
    w43 <= f_zx(w41, 9) when n_s_bar(0) = '1' else w42;
    w44 <= w43(8 downto 1);
    w45 <= w39 when n_s_r(0) = '1' else w44;
    w46 <= f_zx(w38, 8) when n_s_g(0) = '1' else w45;
    w47 <= "0";
    w48 <= n_s_g or n_s_r;
    w49 <= "1000000";
    w50 <= n_s_z - w49;
    w51 <= w50 & "0";
    w52 <= f_sx(w50, 8) when n_s_bar(0) = '1' else w51;
    w53 <= w52(7 downto 1);
    w54 <= f_zx(w47, 7) when w48(0) = '1' else w53;
    w55 <= n_u(21 downto 10);
    w56 <= "11";
    w57 <= n_xo_d1(0 downto 0);
    w58 <= "1100";
    w59 <= f_zx(w56, 3) when w57(0) = '1' else f_sx(w58, 3);
    w60 <= (f_zx(w55, 14) & "1") + (f_sx(w59, 14) & w57);
    w61 <= w60(14 downto 1);
    w62 <= p_v(14 downto 2);
    w63 <= "11";
    w64 <= w57 xor s_lp;
    w65 <= "1100";
    w66 <= f_zx(w63, 3) when w64(0) = '1' else f_sx(w65, 3);
    w67 <= (f_zx(w62, 14) & "1") + (f_sx(w66, 14) & w64);
    w68 <= w67(14 downto 1);
    w69 <= n_u(21 downto 11);
    w70 <= "11";
    w71 <= n_xo_d1(1 downto 1);
    w72 <= "11000";
    w73 <= f_sx(w70, 4) when w71(0) = '1' else f_sx(w72, 4);
    w74 <= (f_zx(w69, 12) & "1") + (f_sx(w73, 12) & w71);
    w75 <= w74(12 downto 1);
    w76 <= p_v(14 downto 4);
    w77 <= "101";
    w78 <= w71 xor s_lp;
    w79 <= "10110";
    w80 <= f_sx(w77, 5) when w78(0) = '1' else w79;
    w81 <= (w76 & "1") + (f_sx(w80, 11) & w78);
    w82 <= w81(11 downto 1);
    w83 <= f_zx(i3_y_d6, 9) - f_zx(n_s_y, 9);
    w84 <= f_sx(i3_c_d6, 9) - f_sx(n_s_c, 9);
    w85 <= n_c_v(11 downto 0);
    w86 <= w85(10 downto 5);
    w87 <= not w86;
    w88 <= w85(11 downto 11);
    w89 <= w85(4 downto 4);
    w90 <= f_zx(w86, 7) + f_zx(w89, 7);
    w91 <= w90(5 downto 0);
    w92 <= w87 when w88(0) = '1' else w91;
    w93 <= not w91;
    w94 <= w93 when w88(0) = '1' else w86;
    w95 <= "0";
    w96 <= w85(10 downto 4);
    w97 <= "1111111";
    w98 <= "1" when w96 = w97 else "0";
    w99 <= w85(3 downto 0);
    w100 <= f_zx(w95, 4) when w98(0) = '1' else w99;
    w101 <= w89 xor w88;
    w102 <= w100 xor (3 downto 0 => w101(0));
    w103 <= "1";
    w104 <= w102 & w103;
    w105 <= n_c_u(11 downto 0);
    w106 <= w105(10 downto 5);
    w107 <= not w106;
    w108 <= w105(11 downto 11);
    w109 <= w105(4 downto 4);
    w110 <= f_zx(w106, 7) + f_zx(w109, 7);
    w111 <= w110(5 downto 0);
    w112 <= w107 when w108(0) = '1' else w111;
    w113 <= not w111;
    w114 <= w113 when w108(0) = '1' else w106;
    w115 <= "0";
    w116 <= w105(10 downto 4);
    w117 <= "1111111";
    w118 <= "1" when w116 = w117 else "0";
    w119 <= w105(3 downto 0);
    w120 <= f_zx(w115, 4) when w118(0) = '1' else w119;
    w121 <= w109 xor w108;
    w122 <= w120 xor (3 downto 0 => w121(0));
    w123 <= "1";
    w124 <= w122 & w123;
    w125 <= n_c_cv(9 downto 0);
    w126 <= w125(8 downto 5);
    w127 <= not w126;
    w128 <= w125(9 downto 9);
    w129 <= w125(4 downto 4);
    w130 <= f_zx(w126, 5) + f_zx(w129, 5);
    w131 <= w130(3 downto 0);
    w132 <= w127 when w128(0) = '1' else w131;
    w133 <= not w131;
    w134 <= w133 when w128(0) = '1' else w126;
    w135 <= "0";
    w136 <= w125(8 downto 4);
    w137 <= "11111";
    w138 <= "1" when w136 = w137 else "0";
    w139 <= w125(3 downto 0);
    w140 <= f_zx(w135, 4) when w138(0) = '1' else w139;
    w141 <= w129 xor w128;
    w142 <= w140 xor (3 downto 0 => w141(0));
    w143 <= "1";
    w144 <= w142 & w143;
    w145 <= n_c_cu(10 downto 0);
    w146 <= w145(9 downto 5);
    w147 <= not w146;
    w148 <= w145(10 downto 10);
    w149 <= w145(4 downto 4);
    w150 <= f_zx(w146, 6) + f_zx(w149, 6);
    w151 <= w150(4 downto 0);
    w152 <= w147 when w148(0) = '1' else w151;
    w153 <= not w151;
    w154 <= w153 when w148(0) = '1' else w146;
    w155 <= "0";
    w156 <= w145(9 downto 4);
    w157 <= "111111";
    w158 <= "1" when w156 = w157 else "0";
    w159 <= w145(3 downto 0);
    w160 <= f_zx(w155, 4) when w158(0) = '1' else w159;
    w161 <= w149 xor w148;
    w162 <= w160 xor (3 downto 0 => w161(0));
    w163 <= "1";
    w164 <= w162 & w163;
    w165 <= p_cam(3 downto 0);
    w166 <= f_row(n_x_dy, '1', w165, '0', 13);
    w167 <= p_cam(3 downto 0);
    w168 <= f_row(n_x_dc, '1', w167, '0', 13);
    w169 <= n_x_dy_d1 & "0000";
    w170 <= p_cam(4 downto 4);
    w171 <= w169 when w170(0) = '1' else n_x_my;
    w172 <= w171(12 downto 4);
    w173 <= n_x_dc_d1 & "0000";
    w174 <= p_cam(4 downto 4);
    w175 <= w173 when w174(0) = '1' else n_x_mc;
    w176 <= w175(12 downto 4);
    a_sr0 <= n_c_ve;
    a_sc0 <= n_c_ue;
    a_sc1 <= n_c_uo;
    a_sr1 <= n_c_vo;
    a_cr0 <= n_c_qe;
    a_cc0 <= n_c_pe;
    w177 <= n_xo_d4(0 downto 0);
    a_cc1 <= n_c_po;
    w178 <= n_xo_d4(0 downto 0);
    a_cr1 <= n_c_qo;
    w179 <= n_xo_d4(0 downto 0);
    w180 <= n_xo_d4(0 downto 0);
    w181 <= f_zx(n_s_y_d3, 10) + f_sx(n_x_ty, 10);
    w182 <= w181(7 downto 0);
    w183 <= f_sx(n_s_c_d3, 9) + n_x_tc;
    w184 <= w183(7 downto 0);
    w185 <= f_zx(n_st01, 5) - f_zx(n_st00, 5);
    w186 <= f_zx(n_st11, 5) - f_zx(n_st10, 5);
    w187 <= f_sx(n_sc01, 5) - f_sx(n_sc00, 5);
    w188 <= f_sx(n_sc11, 5) - f_sx(n_sc10, 5);
    w189 <= f_row(n_l_yd0, '1', n_c_uf_d3, '0', 10);
    w190 <= w189(9 downto 1);
    w191 <= f_row(n_l_yd1, '1', n_c_uf_d3, '0', 10);
    w192 <= w191(9 downto 1);
    w193 <= f_row(n_l_cd0, '1', n_c_pf_d3, '0', 10);
    w194 <= w193(9 downto 1);
    w195 <= f_row(n_l_cd1, '1', n_c_pf_d3, '0', 10);
    w196 <= w195(9 downto 1);
    w197 <= n_st00_d2 & "0000";
    w198 <= f_zx(w197, 10) + f_sx(n_l_ym0, 10);
    w199 <= w198(7 downto 0);
    w200 <= n_st10_d2 & "0000";
    w201 <= f_zx(w200, 10) + f_sx(n_l_ym1, 10);
    w202 <= w201(7 downto 0);
    w203 <= n_sc00_d2 & "0000";
    w204 <= f_sx(w203, 10) + f_sx(n_l_cm0, 10);
    w205 <= w204(7 downto 0);
    w206 <= n_sc10_d2 & "0000";
    w207 <= f_sx(w206, 10) + f_sx(n_l_cm1, 10);
    w208 <= w207(7 downto 0);
    w209 <= f_zx(n_l_yh1, 9) - f_zx(n_l_yh0, 9);
    w210 <= f_sx(n_l_ch1, 9) - f_sx(n_l_ch0, 9);
    w211 <= n_c_vf_d6(2 downto 0);
    w212 <= f_row(n_l_ye, '1', w211, '0', 12);
    w213 <= n_c_vf_d6(4 downto 3);
    w214 <= f_row(n_l_ye, '1', w213, '0', 11);
    w215 <= n_c_qf_d6(2 downto 0);
    w216 <= f_row(n_l_ce, '1', w215, '0', 12);
    w217 <= n_c_qf_d6(4 downto 3);
    w218 <= f_row(n_l_ce, '1', w217, '0', 11);
    w219 <= n_l_yg_1 & "000";
    w220 <= f_sx(n_l_yg_0, 14) + w219;
    w221 <= w220(13 downto 5);
    w222 <= n_l_cg_1 & "000";
    w223 <= f_sx(n_l_cg_0, 14) + w222;
    w224 <= w223(13 downto 5);
    w225 <= f_zx(n_l_yh0_d3, 10) + f_sx(n_l_yg, 10);
    w226 <= w225(7 downto 0);
    w227 <= f_sx(n_l_ch0_d3, 10) + f_sx(n_l_cg, 10);
    w228 <= w227(7 downto 0);
    w229 <= p_g(14 downto 8);
    w230 <= w229(3 downto 0);
    w231 <= f_row(n_l_y, '0', w230, '0', 12);
    w232 <= w229(6 downto 4);
    w233 <= f_row(n_l_y, '0', w232, '0', 11);
    w234 <= p_gc(14 downto 9);
    w235 <= w234(3 downto 0);
    w236 <= f_row(n_l_c, '1', w235, '0', 12);
    w237 <= w234(5 downto 4);
    w238 <= f_row(n_l_c, '1', w237, '0', 10);
    w239 <= n_sh_y_1 & "0000";
    w240 <= f_zx(n_sh_y_0, 15) + w239;
    w241 <= w240(14 downto 6);
    w242 <= n_sh_c_1 & "0000";
    w243 <= f_sx(n_sh_c_0, 14) + w242;
    w244 <= w243(13 downto 5);
    w245 <= "0";
    w246 <= f_zx(n_sh_y, 10) + f_zx(p_s, 10);
    w247 <= w246(9 downto 8);
    w248 <= "0" when w247 = 0 else "1";
    w249 <= (others => '0') when w245(0) = '1' else (others => '1') when w248(0) = '1' else f_zx(w246, 8);
    w250 <= "0" when n_sh_c(8 downto 7) = 0 or n_sh_c(8 downto 7) = 3 else "1";
    w251 <= f_sx(n_sh_c, 8) when w250 = "0" else n_sh_c(8) & (6 downto 0 => not n_sh_c(8));
    w252 <= f_zx(n_sh_ys_d1, 9) + f_zx(n_sh_ys_d3, 9);
    w253 <= f_sx(n_sh_cs, 9) + f_sx(n_sh_cs_d4, 9);
    w254 <= n_sh_ys_d3 & "0";
    w255 <= f_zx(n_z_a, 10) + f_zx(w254, 10);
    w256 <= n_sh_cs_d3 & "0";
    w257 <= f_sx(n_z_ca, 10) + f_sx(w256, 10);
    w258 <= w257(9 downto 3);
    w259 <= f_sx(w258, 8);
    w260 <= n_z_s & "0";
    w261 <= f_zx(w260, 12) + f_zx(n_z_s, 12);
    w262 <= n_z_s(9 downto 1);
    w263 <= n_z_3 & "0";
    w264 <= w263 + f_zx(n_z_0, 13);
    w265 <= "1000000000";
    w266 <= w264 + f_zx(w265, 13);
    w267 <= w266(12 downto 3);
    w268 <= (0 => p_av(23));
    w269 <= "1000000";
    w270 <= w267 when w268(0) = '1' else f_zx(w269, 10);
    w271 <= n_xo_d20(0 downto 0);
    w272 <= f_sx(n_z_c_d2, 7) when w271(0) = '1' else f_sx(n_z_c_d1, 7);
    w273 <= f_sx(w272, 8);
    w274 <= w273(7 downto 7);
    w275 <= not w274;
    w276 <= w273(6 downto 0);
    w277 <= "0";
    w278 <= "0";
    w279 <= w275 & w276 & w277 & w278;
    w280 <= (0 => p_av(23));
    w281 <= "1000000000";
    w282 <= w279 when w280(0) = '1' else w281;
    w283 <= f_sx(n_z_c_d1, 7) when w271(0) = '1' else f_sx(n_z_c, 7);
    w284 <= f_sx(w283, 8);
    w285 <= w284(7 downto 7);
    w286 <= not w285;
    w287 <= w284(6 downto 0);
    w288 <= "0";
    w289 <= "0";
    w290 <= w286 & w287 & w288 & w289;
    w291 <= (0 => p_av(23));
    w292 <= "1000000000";
    w293 <= w290 when w291(0) = '1' else w292;

    p_pipe : process(clk)
    begin
        if rising_edge(clk) then
            if o_sh = '1' then p_sh <= f_put(c_a, 17, 0); end if;
            if o_sy = '1' then p_sy <= f_put(c_a, 16, 0); end if;
            if o_cam = '1' then p_cam <= f_put(c_a, 5, 0); end if;
            if o_v = '1' then p_v <= f_put(c_a, 15, 0); end if;
            if o_g = '1' then p_g <= f_put(c_a, 15, 0); end if;
            if o_gc = '1' then p_gc <= f_put(c_a, 15, 0); end if;
            if o_s = '1' then p_s <= f_put(c_a, 8, 0); end if;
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
            n_s_z <= w13;
            n_s_zl <= w22;
            n_s_bar <= w23;
            n_s_g <= w34;
            n_s_r <= w37;
            r_u_l <= o_u_0;
            if o_u_0 = '1' then
                r_u <= f_put(c_a, 22, 8);
            elsif o_u_s = '1' then
                r_u <= f_put(c_a, 22, 0);
            end if;
            if r_u_l = '1' or p_ax(4) = '1' then
                if r_u_l = '1' then
                    n_u <= r_u;
                else
                    n_u <= n_u + r_u;
                end if;
            end if;
            n_s_y <= w46;
            n_s_y_d1 <= n_s_y;
            n_s_y_d2 <= n_s_y_d1;
            n_s_y_d3 <= n_s_y_d2;
            n_s_c <= w54;
            n_s_c_d1 <= n_s_c;
            n_s_c_d2 <= n_s_c_d1;
            n_s_c_d3 <= n_s_c_d2;
            n_c_u <= w61;
            n_c_v <= w68;
            n_c_cu <= w75;
            n_c_cv <= w82;
            n_x_dy <= w83;
            n_x_dy_d1 <= n_x_dy;
            n_x_dc <= w84;
            n_x_dc_d1 <= n_x_dc;
            n_c_ve <= w92;
            n_c_vo <= w94;
            n_c_vf <= w104;
            n_c_vf_d1 <= n_c_vf;
            n_c_vf_d2 <= n_c_vf_d1;
            n_c_vf_d3 <= n_c_vf_d2;
            n_c_vf_d4 <= n_c_vf_d3;
            n_c_vf_d5 <= n_c_vf_d4;
            n_c_vf_d6 <= n_c_vf_d5;
            n_c_ue <= w112;
            n_c_uo <= w114;
            n_c_uf <= w124;
            n_c_uf_d1 <= n_c_uf;
            n_c_uf_d2 <= n_c_uf_d1;
            n_c_uf_d3 <= n_c_uf_d2;
            n_c_qe <= w132;
            n_c_qo <= w134;
            n_c_qf <= w144;
            n_c_qf_d1 <= n_c_qf;
            n_c_qf_d2 <= n_c_qf_d1;
            n_c_qf_d3 <= n_c_qf_d2;
            n_c_qf_d4 <= n_c_qf_d3;
            n_c_qf_d5 <= n_c_qf_d4;
            n_c_qf_d6 <= n_c_qf_d5;
            n_c_pe <= w152;
            n_c_po <= w154;
            n_c_pf <= w164;
            n_c_pf_d1 <= n_c_pf;
            n_c_pf_d2 <= n_c_pf_d1;
            n_c_pf_d3 <= n_c_pf_d2;
            n_x_my <= w166;
            n_x_mc <= w168;
            n_x_ty <= w172;
            n_x_tc <= w176;
            if h_s(0) = '0' then n_st00 <= unsigned(q_s00); end if;
            n_st00_d1 <= n_st00;
            n_st00_d2 <= n_st00_d1;
            if h_s(1) = '0' then n_st01 <= unsigned(q_s01); end if;
            if h_s(2) = '0' then n_st10 <= unsigned(q_s10); end if;
            n_st10_d1 <= n_st10;
            n_st10_d2 <= n_st10_d1;
            if h_s(3) = '0' then n_st11 <= unsigned(q_s11); end if;
            if h_c(0) = '0' and w177(0) = '1' then n_sc00 <= unsigned(q_c00(3 downto 0)); elsif h_c(0) = '0' and w177(0) = '0' then n_sc00 <= unsigned(q_c00(7 downto 4)); end if;
            n_sc00_d1 <= n_sc00;
            n_sc00_d2 <= n_sc00_d1;
            if h_c(1) = '0' and w178(0) = '1' then n_sc01 <= unsigned(q_c01(3 downto 0)); elsif h_c(1) = '0' and w178(0) = '0' then n_sc01 <= unsigned(q_c01(7 downto 4)); end if;
            if h_c(2) = '0' and w179(0) = '1' then n_sc10 <= unsigned(q_c10(3 downto 0)); elsif h_c(2) = '0' and w179(0) = '0' then n_sc10 <= unsigned(q_c10(7 downto 4)); end if;
            n_sc10_d1 <= n_sc10;
            n_sc10_d2 <= n_sc10_d1;
            if h_c(3) = '0' and w180(0) = '1' then n_sc11 <= unsigned(q_c11(3 downto 0)); elsif h_c(3) = '0' and w180(0) = '0' then n_sc11 <= unsigned(q_c11(7 downto 4)); end if;
            n_x_wy <= w182;
            n_x_wc <= w184;
            n_l_yd0 <= w185;
            n_l_yd1 <= w186;
            n_l_cd0 <= w187;
            n_l_cd1 <= w188;
            n_l_ym0 <= w190;
            n_l_ym1 <= w192;
            n_l_cm0 <= w194;
            n_l_cm1 <= w196;
            n_l_yh0 <= w199;
            n_l_yh0_d1 <= n_l_yh0;
            n_l_yh0_d2 <= n_l_yh0_d1;
            n_l_yh0_d3 <= n_l_yh0_d2;
            n_l_yh1 <= w202;
            n_l_ch0 <= w205;
            n_l_ch0_d1 <= n_l_ch0;
            n_l_ch0_d2 <= n_l_ch0_d1;
            n_l_ch0_d3 <= n_l_ch0_d2;
            n_l_ch1 <= w208;
            n_l_ye <= w209;
            n_l_ce <= w210;
            n_l_yg_0 <= w212;
            n_l_yg_1 <= w214;
            n_l_cg_0 <= w216;
            n_l_cg_1 <= w218;
            n_l_yg <= w221;
            n_l_cg <= w224;
            n_l_y <= w226;
            n_l_c <= w228;
            n_sh_y_0 <= w231;
            n_sh_y_1 <= w233;
            n_sh_c_0 <= w236;
            n_sh_c_1 <= w238;
            n_sh_y <= w241;
            n_sh_c <= w244;
            n_sh_ys <= w249;
            n_sh_ys_d1 <= n_sh_ys;
            n_sh_ys_d2 <= n_sh_ys_d1;
            n_sh_ys_d3 <= n_sh_ys_d2;
            n_sh_cs <= w251;
            n_sh_cs_d1 <= n_sh_cs;
            n_sh_cs_d2 <= n_sh_cs_d1;
            n_sh_cs_d3 <= n_sh_cs_d2;
            n_sh_cs_d4 <= n_sh_cs_d3;
            n_z_a <= w252;
            n_z_ca <= w253;
            n_z_s <= w255;
            n_z_c <= w259;
            n_z_c_d1 <= n_z_c;
            n_z_c_d2 <= n_z_c_d1;
            n_z_3 <= w261;
            n_z_0 <= w262;
            n_oy <= w270;
            n_ou <= w282;
            n_ov <= w293;
        end if;
    end process;

    data_out.y       <= std_logic_vector(n_oy);
    data_out.u       <= std_logic_vector(n_ou);
    data_out.v       <= std_logic_vector(n_ov);
    data_out.avid    <= p_av(C_T);
    data_out.field_n <= s_syo(2);
    data_out.vsync_n <= s_syo(1);
    data_out.hsync_n <= s_syo(0);

end architecture rotogravure;
