-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Safecracker
-- Author:              czartroniks
--
-- The picture is cut into rings like the dials of a safe. Every ring turns to a stop of its own, clicks into place, waits and goes on to the next. With Solves
-- Itself they all come home from time to time and the picture is whole for a moment. The edges of the rings are bevelled metal, and they can carry a scale.
--
-- Engine:
--   picture  stored whole at 128 x 128 points (4 bits, sharpened, dithered; colour 64 x 32), read anywhere, straight lines in between
--   rings    the distance from the middle is followed from pixel to pixel by counting: it grows or shrinks by one or stays. Two sums go up and down with it, one in
--            widths of a ring (whole part: which ring, rest: how far into it), one in points of the stored picture. No multiplication
--   turning  angle of the pixel (a logarithm, an arc tangent table) less the ring's angle, back to a place in the picture through one sine and one product,
--            sine and cosine by turns. The rings' angles, the width of their marks and their colours stand in a table; the processor writes it
--   spiral   the angle is added to the sum in widths of a ring, so the rings join into one band; a wave runs along it
--
-- Latency: 72 clocks in every mode. processing_delay_clks = 72.
--
-- Controls:
--   registers_in(0)     K1  Rings         how many rings, three to twenty-four
--   registers_in(1)     K2  Speed         how often a ring moves on
--   registers_in(2)     K3  Click         from rings that glide all the time to rings that snap to their stop and tremble
--   registers_in(3)     K4  Tint          every other ring in a colour
--   registers_in(4)     K5  Metal Edge    the bevel of the rings and its light, thin to broad
--   registers_in(5)     K6  Camera        strength of the camera over the printed test sheet
--   registers_in(6)(0)  S7  Lock          Scrambled / Solves Itself: the rings stay out of place, or all come home from time to time
--   registers_in(6)(1)  S8  Motion        Own Stops / Swing: every ring to stops of its own, or neighbours swing against each other
--   registers_in(6)(2)  S9  Dial Marks    Off / On: a scale on every ring
--   registers_in(6)(3)  S10 Shape         Rings / One Spiral: separate rings, or one long spiral like a clock spring
--   registers_in(6)(4)  S11 Source        Video / Osc: the test sheet alone
--   registers_in(7)     P12 Scramble      how far the rings turn: from a hair to all the way round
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

architecture safecracker of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 72;
    constant C_T  : natural := 68;    -- the pipeline's last clock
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
    --| RH = RH_
    --| EE = E_
    --| KD = D_
    --| KY = Y_
    --| SC = [68, 68, 102, 182, 182, 182, 182]
    --| PH = PH_
    --| A = A_
    --| B = B_
    --| sc = SC[i]
    --| kdi = KD[i]
    --| kyi = KY[i]
    --| rh = RH[i]
    --| ee = EE[i]
    --| g3 = g3 + ((k3 - g3) >> 2)
    --| g4 = g4 + ((k4 - g4) >> 2)
    --| g5 = g5 + ((k5 - g5) >> 2)
    --| g12 = g12 + ((p12 - g12) >> 2)
    --| if abs(k1 - h1) >= 160:
    --|     h1 = k1
    --| # the rings: 2^20 / their width in pixels at 1080 lines (three to twenty-four rings)
    --| h = (h1 * h1) * 0.609 + 2847
    --| # what one pixel is, in widths of a ring and in points; the same for a line's start (rz: the distance x 16 or 32)
    --| rk = 32
    --| sr = h >> 5
    --| if tc < 2:
    --|     rk = 16
    --|     sr = h >> 6
    --| if tc >= 2:
    --|     if tc < 3:
    --|         sr = (h * 0.75) >> 5
    --| ro_s = sr
    --| rs_s = sc
    --| st = sr << 5
    --| sf = sc << 7
    --| if rk < 32:
    --|     st = st + st
    --|     sf = sf + sf
    --| # the bevel, the dark line between two rings (2 pixels at 1080 lines), the marks: in 1/1024 of a ring
    --| q = h >> 8
    --| z = q >> 1
    --| cu = z
    --| z = (q + 128) * g5 + z
    --| bw = z
    --| m1 = z + 164
    --| m2 = min(z + 307, 511)
    --| ks = g5 * 0.00067 + 9
    --| kx = g5 * 0.0008
    --| g0 = 64 - g5 * 0.000122
    --| hi = 655
    --| if s10 < 0:
    --|     hi = 1966
    --| # how far they turn; home from time to time
    --| a = g12 * 0.97 + 983
    --| ph1 = raw(ph1 + fs * 0.00762)
    --| if s7 < 0:
    --|     q = sin(ph1) * 0.5 - 3932
    --|     if q >= 0:
    --|         q = min(q * 3.5714, 32767)
    --|         q = (q * q) * (24576 - (q >> 1))
    --|         a = a - (a * q) * 3.999
    --| am = a >> 8
    --| r = ((k2 * k2) * 0.0853 + 175) * fs
    --| ph8 = raw(ph8 + r * 0.2546)
    --| ph10 = raw(ph10 + r * 0.35)
    --| tp = raw(ph10) >> 2
    --| tt = raw(tt + r * 0.0219)
    --| t2 = tt
    --| # where every ring stands. w: half a mark's width in 1/16384 turn, 1.4 pixels at the ring's outer edge; wr = w x (j + 1) - 3.3 x the number of rings
    --| sw = sin(ph8) * a
    --| ln = 31130 - g3 * 0.85
    --| iv = div(2048, ln)
    --| kc = (g3 - 9830) * 0.45
    --| l8 = ln * 0.8
    --| hh = 5000
    --| w = 15
    --| wr = 960 - h * 0.22256
    --| j = 0
    --| while j < 25:
    --|     hh = raw(hh + 40503)
    --|     p = PH[j] - 32767 + r + r * (hh * 0.3)
    --|     if p >= 0:
    --|         A[j] = B[j]
    --|         rn = raw(rn + 25173)
    --|         q = rn * 0.76
    --|         B[j] = q
    --|     else:
    --|         p = p + 32767
    --|     PH[j] = p
    --|     e = 16384
    --|     if p < ln:
    --|         q = (p * iv) << 4
    --|         e = ((q * q) * (24576 - (q >> 1))) << 1
    --|     if kc > 0:
    --|         q = p - l8
    --|         if q > 0:
    --|             if q < 2941:
    --|                 z = q * 11.14
    --|                 q = 32767 - z
    --|                 e = e + (((q * q) * kc) * sin(raw(z + z)) >> 1)
    --|     q = A[j] * (16384 - e)
    --|     q = (q + B[j] * e) << 1
    --|     if s8 < 0:
    --|         sw = 0 - sw
    --|         q = sw
    --|     else:
    --|         q = q * a
    --|     j = j + 1
    --|     while wr >= 0:
    --|         w = w - 1
    --|         wr = wr - (j << 6)
    --|     wr = wr + (w << 6)
    --|     mt_a = j - 1
    --|     q = q >> 4
    --|     mt_d = (q << 4) + w
    --| rz = rh << 4
    --| if rk >= 32:
    --|     rz = rz + rz
    --| aa = (rh << 4) + 16
    --| y = (lp >> 3) - 17280
    --| dy = lp >> 2
    --| dh = dy >> 1
    --| c = 0
    --| hs = 0
    --| odd = 0
    --| while True:
    --|     # a colour: Cr, Cb, on
    --|     q = 0
    --|     if odd < 0:
    --|         if g4 >= 328:
    --|             h = raw(g4 + g4 + hs)
    --|             q = sin(raw(h + 36409)) * 0.000458
    --|             if q < 0:
    --|                 q = q + 32
    --|             z = (q << 6) + 1
    --|             q = sin(raw(h + 19479)) * 0.000458
    --|             q = (q << 11) + z
    --|     co = raw(q)
    --|     ys = 0
    --|     if y < 0:
    --|         ys = 1
    --|     ya2 = abs(y) * kyi
    --|     ro2 = rz * st
    --|     rs2 = rz * sf
    --|     sqv = y * y + x0 + srt
    --|     wait()
    --|     e0 = ee >> 3
    --|     r0 = rh
    --|     ro_0 = ro2
    --|     rs_0 = rs2
    --|     ya = ya2
    --|     yn = ys
    --|     sy = y
    --|     sh = y + sht
    --|     sq = sqv
    --|     mt_a = c + 32
    --|     mt_d = co
    --|     # the next colour
    --|     odd = 0 - 1 - odd
    --|     c = c + 1
    --|     if c < 9:
    --|         hs = hs + hi
    --|     else:
    --|         hs = hs - hi
    --|     if c >= 16:
    --|         c = 0
    --|         hs = 0
    --|         odd = 0
    --|     # the next line's start
    --|     ee = ee + (y + dh + 1) * kdi
    --|     while ee < 0:
    --|         aa = aa - 16
    --|         rh = rh - 1
    --|         rz = rz - rk
    --|         ee = ee + aa
    --|     while ee >= aa:
    --|         ee = ee - aa
    --|         aa = aa + 16
    --|         rh = rh + 1
    --|         rz = rz + rk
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
        x"080D", x"836F", x"8803", x"0798", x"8377", x"0790", x"837F", x"02F0",  -- 000
        x"880A", x"080C", x"D010", x"0805", x"42F1", x"12F2", x"42F3", x"880A",  -- 008
        x"0807", x"42F4", x"8387", x"038F", x"3387", x"838F", x"0807", x"42F5",  -- 016
        x"8387", x"0397", x"3387", x"8397", x"036F", x"8803", x"0768", x"839F",  -- 024
        x"0778", x"83BF", x"0770", x"83BE", x"0788", x"83BD", x"0780", x"83BC",  -- 032
        x"0802", x"33BB", x"42F6", x"13BB", x"83BB", x"0803", x"33BA", x"42F6",  -- 040
        x"13BA", x"83BA", x"0804", x"33B9", x"42F6", x"13B9", x"83B9", x"0806",  -- 048
        x"33DF", x"42F6", x"13DF", x"83DF", x"0800", x"33DE", x"E042", x"8387",  -- 056
        x"02F0", x"3387", x"32F7", x"D046", x"0800", x"83DE", x"03DE", x"43DE",  -- 064
        x"42F8", x"12F9", x"83DD", x"02F3", x"83DC", x"03DD", x"42FA", x"83DB",  -- 072
        x"080D", x"32FB", x"E058", x"02FC", x"83DC", x"03DD", x"42F4", x"83DB",  -- 080
        x"080D", x"32FB", x"D062", x"080D", x"32FD", x"E062", x"03DD", x"42FE",  -- 088
        x"42FA", x"83DB", x"03DB", x"8821", x"039F", x"8822", x"03DB", x"1810",  -- 096
        x"1810", x"1810", x"1810", x"1810", x"83DA", x"039F", x"1810", x"1810",  -- 104
        x"1810", x"1810", x"1810", x"1810", x"1810", x"83D9", x"03DC", x"32F3",  -- 112
        x"E07F", x"03DA", x"13DA", x"83DA", x"03D9", x"13D9", x"83D9", x"03DD",  -- 120
        x"42FF", x"83FF", x"42F1", x"83FE", x"8901", x"03FF", x"12FF", x"43B9",  -- 128
        x"13FE", x"83FE", x"8882", x"1300", x"8850", x"03FE", x"1301", x"3302",  -- 136
        x"D092", x"02F0", x"1302", x"8902", x"03B9", x"4303", x"1304", x"8830",  -- 144
        x"03B9", x"4305", x"8848", x"03B9", x"4306", x"8387", x"02F5", x"3387",  -- 152
        x"8884", x"0307", x"83FD", x"080B", x"E0A7", x"0308", x"83FD", x"03DF",  -- 160
        x"4309", x"130A", x"83FC", x"0807", x"430B", x"13FB", x"8387", x"0387",  -- 168
        x"83FB", x"0808", x"E0D7", x"03FB", x"83FA", x"030C", x"82AB", x"C28D",  -- 176
        x"42F1", x"330D", x"83FF", x"D0D7", x"430E", x"13FF", x"1810", x"330F",  -- 184
        x"D0C2", x"02F0", x"130F", x"83FF", x"42F1", x"8387", x"02FE", x"3387",  -- 192
        x"83F9", x"03FF", x"43FF", x"43F9", x"83FF", x"03FC", x"43FF", x"8387",  -- 200
        x"4310", x"1387", x"1810", x"83F9", x"03FC", x"33F9", x"83FC", x"03FC",  -- 208
        x"42FF", x"8844", x"0801", x"4801", x"4311", x"1312", x"4807", x"82C9",  -- 216
        x"4313", x"12CA", x"8387", x"0387", x"82CA", x"02C9", x"4314", x"12CB",  -- 224
        x"8387", x"0387", x"82CB", x"0387", x"42F6", x"8828", x"02C9", x"4315",  -- 232
        x"12CC", x"8387", x"0387", x"82CC", x"8824", x"02CA", x"83FA", x"0316",  -- 240
        x"82AB", x"C28D", x"43FC", x"82CD", x"03BB", x"4317", x"8387", x"0318",  -- 248
        x"3387", x"82CE", x"0319", x"82CF", x"02CE", x"82D0", x"031A", x"82C8",  -- 256
        x"C2AC", x"82D1", x"03BB", x"331B", x"431C", x"82D2", x"02CE", x"431D",  -- 264
        x"82D3", x"031E", x"82D4", x"031F", x"82D5", x"03DD", x"4320", x"8387",  -- 272
        x"0321", x"3387", x"82D6", x"02F0", x"82D7", x"02D7", x"3322", x"E1BF",  -- 280
        x"02D4", x"1323", x"8387", x"0387", x"82D4", x"431B", x"42C9", x"8387",  -- 288
        x"02D7", x"8803", x"07E0", x"330F", x"12C9", x"1387", x"82D8", x"D13B",  -- 296
        x"07A0", x"87C0", x"02D9", x"1324", x"8387", x"0387", x"82D9", x"4325",  -- 304
        x"83FF", x"87A0", x"C13E", x"02D8", x"130F", x"82D8", x"02D7", x"8803",  -- 312
        x"02D8", x"87E0", x"02F1", x"82DA", x"02D8", x"32CE", x"E158", x"02D8",  -- 320
        x"42D1", x"1810", x"1810", x"1810", x"1810", x"83FF", x"42F1", x"8387",  -- 328
        x"02FE", x"3387", x"83F9", x"03FF", x"43FF", x"43F9", x"1810", x"82DA",  -- 336
        x"02F0", x"32D2", x"E17E", x"02D8", x"32D3", x"83FF", x"02F0", x"33FF",  -- 344
        x"E17E", x"03FF", x"3326", x"E17E", x"03FF", x"4327", x"13FF", x"1810",  -- 352
        x"1810", x"1810", x"83FE", x"030F", x"33FE", x"83FF", x"03FE", x"13FE",  -- 360
        x"8387", x"0387", x"83FA", x"0328", x"82AB", x"C28D", x"83F9", x"03FF",  -- 368
        x"43FF", x"42D2", x"43F9", x"42F1", x"12DA", x"82DA", x"02F1", x"32DA",  -- 376
        x"8387", x"02D7", x"8803", x"07C0", x"4387", x"83FF", x"07A0", x"42DA",  -- 384
        x"13FF", x"1810", x"83FF", x"0809", x"E192", x"02F0", x"32CD", x"82CD",  -- 392
        x"83FF", x"C195", x"03FF", x"43FC", x"83FF", x"02D7", x"1329", x"82D7",  -- 400
        x"02D6", x"D1A9", x"02D5", x"3329", x"82D5", x"02D7", x"1810", x"1810",  -- 408
        x"1810", x"1810", x"1810", x"1810", x"8387", x"02D6", x"3387", x"82D6",  -- 416
        x"C198", x"02D5", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 424
        x"12D6", x"82D6", x"02D7", x"3329", x"8842", x"03FF", x"4319", x"83FF",  -- 432
        x"1810", x"1810", x"1810", x"1810", x"12D5", x"8881", x"C11D", x"03BD",  -- 440
        x"1810", x"1810", x"1810", x"1810", x"82DB", x"03DC", x"32F3", x"D1CB",  -- 448
        x"02DB", x"12DB", x"82DB", x"03BD", x"1810", x"1810", x"1810", x"1810",  -- 456
        x"12FC", x"82DC", x"0377", x"432A", x"332B", x"82DD", x"0377", x"42F6",  -- 464
        x"82DE", x"42F1", x"82DF", x"02F0", x"82E0", x"82E1", x"82E2", x"02F0",  -- 472
        x"83FF", x"02E2", x"E218", x"03BA", x"332C", x"D218", x"03BA", x"13BA",  -- 480
        x"12E1", x"8387", x"0387", x"83DD", x"132D", x"8387", x"0387", x"83FA",  -- 488
        x"032E", x"82AB", x"C28D", x"431F", x"83FF", x"E1F8", x"12F3", x"83FF",  -- 496
        x"03FF", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1329",  -- 504
        x"83FE", x"03DD", x"132F", x"8387", x"0387", x"83FA", x"0330", x"82AB",  -- 512
        x"C28D", x"431F", x"83FF", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 520
        x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"13FE", x"83FF",  -- 528
        x"03FF", x"8387", x"0387", x"82E3", x"02F0", x"82E4", x"02DD", x"E222",  -- 536
        x"0329", x"82E4", x"02DD", x"E227", x"8387", x"02F0", x"3387", x"43BE",  -- 544
        x"82E5", x"02DB", x"43DA", x"82E6", x"02DB", x"43D9", x"82E7", x"02DD",  -- 552
        x"42DD", x"137F", x"1397", x"82E8", x"A000", x"03BC", x"432A", x"8811",  -- 560
        x"03BD", x"880C", x"02E6", x"8812", x"02E7", x"8814", x"02E5", x"8841",  -- 568
        x"02E4", x"8818", x"02DD", x"8806", x"138F", x"8805", x"02E8", x"8809",  -- 576
        x"02E0", x"12F3", x"8842", x"02E3", x"8881", x"0331", x"32E2", x"82E2",  -- 584
        x"02E0", x"1329", x"82E0", x"3304", x"E259", x"02E1", x"13FD", x"82E1",  -- 592
        x"C25C", x"02E1", x"33FD", x"82E1", x"02E0", x"32FC", x"D263", x"02F0",  -- 600
        x"82E0", x"82E1", x"82E2", x"02DD", x"12DF", x"1329", x"43BF", x"13BC",  -- 608
        x"83BC", x"03BC", x"E278", x"02DC", x"32FC", x"82DC", x"03BD", x"3329",  -- 616
        x"83BD", x"02DB", x"33DC", x"82DB", x"03BC", x"12DC", x"83BC", x"C269",  -- 624
        x"03BC", x"32DC", x"D288", x"03BC", x"32DC", x"83BC", x"02DC", x"12FC",  -- 632
        x"82DC", x"03BD", x"1329", x"83BD", x"02DB", x"13DC", x"82DB", x"C278",  -- 640
        x"02DD", x"12DE", x"82DD", x"C1DF", x"C28C", x"03FA", x"32F1", x"D294",  -- 648
        x"030F", x"33FA", x"83FA", x"C29A", x"03FA", x"3332", x"E29A", x"0333",  -- 656
        x"33FA", x"83FA", x"03FA", x"13FA", x"83FA", x"43FA", x"82E9", x"4334",  -- 664
        x"82EA", x"0335", x"32EA", x"42E9", x"82EB", x"0336", x"32EB", x"82EC",  -- 672
        x"03FA", x"42EC", x"1810", x"C28D", x"02F0", x"82ED", x"031F", x"82EE",  -- 680
        x"02F0", x"32EE", x"E2C7", x"02ED", x"12ED", x"82ED", x"02CF", x"12CF",  -- 688
        x"32D0", x"82EF", x"D2C0", x"82CF", x"02ED", x"1329", x"82ED", x"C2C3",  -- 696
        x"02CF", x"12CF", x"82CF", x"02EE", x"3329", x"82EE", x"C2B0", x"02ED",  -- 704
        x"C2AC", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 712
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 720
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 728
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 736
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 744
        x"0000", x"4000", x"0190", x"0020", x"0200", x"0040", x"2000", x"00A0",  -- 752
        x"4DF4", x"0B1F", x"0400", x"0002", x"0010", x"0003", x"6000", x"0080",  -- 760
        x"00A4", x"0133", x"01FF", x"0016", x"0009", x"001A", x"0004", x"028F",  -- 768
        x"07AE", x"7C29", x"03D7", x"00FA", x"C0B8", x"0F5C", x"6492", x"7FFF",  -- 776
        x"7FF0", x"0AEB", x"00AF", x"2097", x"2CCD", x"02CE", x"C0FA", x"6CCD",  -- 784
        x"799A", x"0800", x"C109", x"2666", x"399A", x"6666", x"1388", x"000F",  -- 792
        x"1C7D", x"03C0", x"0019", x"9E37", x"6255", x"6148", x"0B7D", x"323D",  -- 800
        x"C176", x"0001", x"1000", x"4380", x"0148", x"8E39", x"C1F3", x"4C17",  -- 808
        x"C209", x"FFFF", x"C000", x"8000", x"04A7", x"292B", x"647C", x"0000",  -- 816
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 824
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 832
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 840
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 848
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 856
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 864
        x"0044", x"0044", x"0066", x"00B6", x"00B6", x"00B6", x"00B6", x"0000",  -- 872
        x"0800", x"0800", x"0555", x"0400", x"0400", x"0400", x"0400", x"0000",  -- 880
        x"4000", x"7FFF", x"2AAB", x"2400", x"4800", x"1E00", x"3C00", x"0000",  -- 888
        x"0124", x"352A", x"27C4", x"0A47", x"00D0", x"0BDB", x"03F7", x"0000",  -- 896
        x"044E", x"044D", x"02DE", x"01C2", x"01C2", x"01C2", x"01C2", x"0000",  -- 904
        x"7080", x"7080", x"7080", x"3F48", x"3F48", x"3F48", x"3F48", x"0000",  -- 912
        x"0080", x"0100", x"00C0", x"0120", x"0240", x"00F0", x"01E0", x"0000",  -- 920
        x"1F86", x"5871", x"CE0D", x"06F6", x"3FE1", x"B57D", x"EE68", x"2751",  -- 928
        x"603C", x"D5D8", x"0EC2", x"47AC", x"BD48", x"F633", x"2F1D", x"A4B8",  -- 936
        x"DDA3", x"168D", x"4F77", x"C513", x"FDFE", x"36E8", x"AC83", x"E56E",  -- 944
        x"1E58", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 952
        x"55E8", x"01E4", x"ADE1", x"1D2C", x"C929", x"3874", x"E471", x"53BC",  -- 960
        x"FFB9", x"ABB5", x"1B00", x"C6FD", x"3648", x"E245", x"5190", x"FD8D",  -- 968
        x"A989", x"18D4", x"C4D1", x"341C", x"E019", x"4F64", x"FB61", x"A75D",  -- 976
        x"16A8", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 984
        x"0FFB", x"709A", x"513B", x"31DB", x"127B", x"731A", x"53BA", x"345A",  -- 992
        x"14FA", x"7599", x"5639", x"36D9", x"1779", x"7818", x"58B8", x"3959",  -- 1000
        x"19F9", x"7A98", x"5B38", x"3BD8", x"1C78", x"7D17", x"5DB7", x"3E57",  -- 1008
        x"1EF7", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"   -- 1016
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

    signal s_sdv, s_sp, s_mk : unsigned(0 downto 0) := "0";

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
    signal o_e0 : std_logic;
    signal o_r0 : std_logic;
    signal o_ro_0 : std_logic;
    signal o_ro_s : std_logic;
    signal o_rs_0 : std_logic;
    signal o_rs_s : std_logic;
    signal o_ya : std_logic;
    signal o_yn : std_logic;
    signal o_t2 : std_logic;
    signal o_mt_a : std_logic;
    signal o_mt_d : std_logic;
    signal o_tp : std_logic;
    signal o_am : std_logic;
    signal o_bw : std_logic;
    signal o_cu : std_logic;
    signal o_ks : std_logic;
    signal o_kx : std_logic;
    signal o_g0 : std_logic;
    signal o_m2 : std_logic;
    signal o_m1 : std_logic;

    -- the pixel pipeline
    signal p_sh : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_sy : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_cam : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_e0 : unsigned(11 downto 0) := to_unsigned(0, 12);
    signal p_r0 : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_ya : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_yn : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_t2 : unsigned(12 downto 0) := to_unsigned(0, 13);
    signal p_tp : unsigned(14 downto 0) := to_unsigned(0, 15);
    signal p_am : unsigned(6 downto 0) := to_unsigned(0, 7);
    signal p_bw : unsigned(8 downto 0) := to_unsigned(0, 9);
    signal p_cu : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal p_ks : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_kx : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_g0 : unsigned(6 downto 0) := to_unsigned(0, 7);
    signal p_m2 : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_m1 : unsigned(4 downto 0) := to_unsigned(0, 5);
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
    signal n_dx : unsigned(11 downto 0) := (others => '0');
    signal n_dx_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_dx_d2 : unsigned(11 downto 0) := (others => '0');
    signal n_dx_d3 : unsigned(11 downto 0) := (others => '0');
    signal n_dx_d4 : unsigned(11 downto 0) := (others => '0');
    signal n_dx_d5 : unsigned(11 downto 0) := (others => '0');
    signal n_dx_d6 : unsigned(11 downto 0) := (others => '0');
    signal n_dx_d7 : unsigned(11 downto 0) := (others => '0');
    signal n_dx_d8 : unsigned(11 downto 0) := (others => '0');
    signal n_dx_d9 : unsigned(11 downto 0) := (others => '0');
    signal n_dx_d10 : unsigned(11 downto 0) := (others => '0');
    signal n_dx_d11 : unsigned(11 downto 0) := (others => '0');
    signal n_dx_d12 : unsigned(11 downto 0) := (others => '0');
    signal n_dx_d13 : unsigned(11 downto 0) := (others => '0');
    signal n_dx_d14 : unsigned(11 downto 0) := (others => '0');
    signal n_xl : unsigned(10 downto 0) := (others => '0');
    signal w70 : unsigned(0 downto 0);
    signal w71 : unsigned(11 downto 0);
    signal w72 : unsigned(10 downto 0);
    signal w73 : unsigned(0 downto 0);
    signal w74 : unsigned(10 downto 0);
    signal n_la_x1 : unsigned(10 downto 0) := (others => '0');
    signal w75 : unsigned(2 downto 0);
    signal w76 : unsigned(7 downto 0);
    signal w77 : unsigned(10 downto 0);
    signal w78 : unsigned(7 downto 0);
    signal w79 : unsigned(0 downto 0);
    signal w80 : unsigned(0 downto 0);
    signal w81 : unsigned(10 downto 0);
    signal w82 : unsigned(6 downto 0);
    signal w83 : unsigned(3 downto 0);
    signal w84 : unsigned(10 downto 0);
    signal w85 : unsigned(3 downto 0);
    signal w86 : unsigned(0 downto 0);
    signal w87 : unsigned(0 downto 0);
    signal w88 : unsigned(10 downto 0);
    signal n_la_s1 : unsigned(1 downto 0) := (others => '0');
    signal w89 : unsigned(1 downto 0);
    signal n_la_s1_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_la_x3 : unsigned(10 downto 0) := (others => '0');
    signal w90 : unsigned(8 downto 0);
    signal w91 : unsigned(1 downto 0);
    signal w92 : unsigned(10 downto 0);
    signal w93 : unsigned(1 downto 0);
    signal w94 : unsigned(0 downto 0);
    signal w95 : unsigned(0 downto 0);
    signal w96 : unsigned(10 downto 0);
    signal w97 : unsigned(9 downto 0);
    signal w98 : unsigned(0 downto 0);
    signal w99 : unsigned(10 downto 0);
    signal w100 : unsigned(0 downto 0);
    signal w101 : unsigned(0 downto 0);
    signal w102 : unsigned(0 downto 0);
    signal w103 : unsigned(10 downto 0);
    signal n_la_s3 : unsigned(1 downto 0) := (others => '0');
    signal w104 : unsigned(1 downto 0);
    signal n_la_k : unsigned(6 downto 0) := (others => '0');
    signal w105 : unsigned(9 downto 0);
    signal w106 : unsigned(5 downto 0);
    signal w107 : unsigned(6 downto 0);
    signal n_la_c : unsigned(2 downto 0) := (others => '0');
    signal w108 : unsigned(2 downto 0);
    signal w109 : unsigned(2 downto 0);
    signal w110 : unsigned(5 downto 0);
    signal w111 : unsigned(2 downto 0);
    signal n_la_v : unsigned(13 downto 0) := (others => '0');
    signal w112 : unsigned(3 downto 0);
    signal w113 : unsigned(3 downto 0);
    signal w114 : unsigned(13 downto 0);
    signal n_la_v_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_la_kc : unsigned(7 downto 0) := (others => '0');
    signal w115 : unsigned(7 downto 0);
    signal n_la : unsigned(13 downto 0) := (others => '0');
    signal w116 : unsigned(15 downto 0);
    signal w117 : unsigned(13 downto 0);
    signal n_la_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_ly : unsigned(13 downto 0) := (others => '0');
    signal w118 : unsigned(0 downto 0);
    signal w119 : unsigned(0 downto 0);
    signal w120 : unsigned(0 downto 0);
    signal w121 : unsigned(0 downto 0);
    signal w122 : unsigned(13 downto 0);
    signal n_lt : unsigned(14 downto 0) := (others => '0');
    signal w123 : unsigned(14 downto 0);
    signal n_lt_d1 : unsigned(14 downto 0) := (others => '0');
    signal n_lt_d2 : unsigned(14 downto 0) := (others => '0');
    signal n_lt_d3 : unsigned(14 downto 0) := (others => '0');
    signal n_lt_d4 : unsigned(14 downto 0) := (others => '0');
    signal n_lt_d5 : unsigned(14 downto 0) := (others => '0');
    signal n_an_m : unsigned(12 downto 0) := (others => '0');
    signal w124 : unsigned(0 downto 0);
    signal w125 : unsigned(0 downto 0);
    signal w126 : unsigned(14 downto 0);
    signal w127 : unsigned(13 downto 0);
    signal w128 : unsigned(0 downto 0);
    signal w129 : unsigned(0 downto 0);
    signal w130 : unsigned(12 downto 0);
    signal n_an_m_d1 : unsigned(12 downto 0) := (others => '0');
    signal n_an_m_d2 : unsigned(12 downto 0) := (others => '0');
    signal n_an_r : unsigned(15 downto 0) := (others => '0');
    type t_an_r is array (0 to 255) of std_logic_vector(15 downto 0);
    constant C_an_r : t_an_r := (
        "0000000000011100", "0000001110011100", "0000011100011100", "0000101010111100", "0000111000111100", "0001000110111100",
        "0001010100111100", "0001100010111100", "0001110000111100", "0001111110111100", "0010001100011100", "0010011010011011",
        "0010100111111011", "0010110101011011", "0011000010111011", "0011010000011011", "0011011101111011", "0011101011011010",
        "0011111000011010", "0100000101011010", "0100010010011010", "0100011111011001", "0100101011111001", "0100111000011001",
        "0101000100111001", "0101010001011000", "0101011101011000", "0101101001011000", "0101110101011000", "0110000001010111",
        "0110001100110111", "0110011000010111", "0110100011110110", "0110101110110110", "0110111010010110", "0111000100110110",
        "0111001111110101", "0111011010010101", "0111100100110101", "0111101111010100", "0111111001010100", "1000000011010100",
        "1000001101010011", "1000010110110011", "1000100000010011", "1000101001110011", "1000110011010010", "1000111100010010",
        "1001000101010010", "1001001101110001", "1001010110110001", "1001011111010001", "1001100111010000", "1001101111110000",
        "1001110111110000", "1001111111110000", "1010000111001111", "1010001111001111", "1010010110101111", "1010011101101110",
        "1010100101001110", "1010101100001110", "1010110011001110", "1010111010001101", "1011000000101101", "1011000111001101",
        "1011001101101101", "1011010100001100", "1011011010001100", "1011100000101100", "1011100110001100", "1011101100001011",
        "1011110010001011", "1011110111101011", "1011111101001011", "1100000010101011", "1100000111101010", "1100001101001010",
        "1100010010001010", "1100010111001010", "1100011100001010", "1100100000101001", "1100100101101001", "1100101010001001",
        "1100101110101001", "1100110011001001", "1100110111001000", "1100111011101000", "1100111111101000", "1101000011101000",
        "1101000111101000", "1101001011101000", "1101001111100111", "1101010011000111", "1101010111000111", "1101011010100111",
        "1101011110000111", "1101100001100111", "1101100100100111", "1101101000000110", "1101101011000110", "1101101110100110",
        "1101110001100110", "1101110100100110", "1101110111100110", "1101111010100110", "1101111101000110", "1110000000000101",
        "1110000010100101", "1110000101100101", "1110001000000101", "1110001010100101", "1110001101000101", "1110001111100101",
        "1110010010000101", "1110010100100101", "1110010110100100", "1110011001000100", "1110011011000100", "1110011101000100",
        "1110011111100100", "1110100001100100", "1110100011100100", "1110100101100100", "1110100111100100", "1110101001000100",
        "1110101011000100", "1110101101000100", "1110101110100011", "1110110000100011", "1110110010000011", "1110110011100011",
        "1110110101100011", "1110110111000011", "1110111000100011", "1110111010000011", "1110111011100011", "1110111101000011",
        "1110111110100011", "1111000000000011", "1111000001000011", "1111000010100011", "1111000100000011", "1111000101000011",
        "1111000110100010", "1111000111100010", "1111001001000010", "1111001010000010", "1111001011000010", "1111001100100010",
        "1111001101100010", "1111001110100010", "1111001111100010", "1111010000100010", "1111010001100010", "1111010010100010",
        "1111010011100010", "1111010100100010", "1111010101100010", "1111010110100010", "1111010111100010", "1111011000000010",
        "1111011001000010", "1111011010000010", "1111011010100010", "1111011011100010", "1111011100000010", "1111011101000001",
        "1111011101100001", "1111011110100001", "1111011111000001", "1111100000000001", "1111100000100001", "1111100001100001",
        "1111100010000001", "1111100010100001", "1111100011000001", "1111100100000001", "1111100100100001", "1111100101000001",
        "1111100101100001", "1111100110000001", "1111100110100001", "1111100111000001", "1111101000000001", "1111101000100001",
        "1111101001000001", "1111101001100001", "1111101010000001", "1111101010100001", "1111101010100001", "1111101011000001",
        "1111101011100001", "1111101100000001", "1111101100100001", "1111101101000001", "1111101101100001", "1111101101100001",
        "1111101110000001", "1111101110100001", "1111101111000001", "1111101111000001", "1111101111100001", "1111110000000001",
        "1111110000100001", "1111110000100001", "1111110001000001", "1111110001100001", "1111110001100001", "1111110010000001",
        "1111110010000001", "1111110010100001", "1111110011000001", "1111110011000001", "1111110011100001", "1111110011100001",
        "1111110100000001", "1111110100000001", "1111110100100000", "1111110100100000", "1111110101000000", "1111110101000000",
        "1111110101100000", "1111110101100000", "1111110110000000", "1111110110000000", "1111110110000000", "1111110110100000",
        "1111110110100000", "1111110111000000", "1111110111000000", "1111110111000000", "1111110111100000", "1111110111100000",
        "1111111000000000", "1111111000000000", "1111111000000000", "1111111000100000", "1111111000100000", "1111111000100000",
        "1111111001000000", "1111111001000000", "1111111001000000", "1111111001100000", "1111111001100000", "1111111001100000",
        "1111111001100000", "1111111010000000", "1111111010000000", "1111111010000000", "1111111010000000", "1111111010100000",
        "1111111010100000", "1111111010100000", "1111111010100000", "1111111011000000");
    signal q_an_r : unsigned(15 downto 0) := (others => '0');
    signal w131 : unsigned(7 downto 0);
    signal n_an_r_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_an_i : unsigned(9 downto 0) := (others => '0');
    signal w132 : unsigned(4 downto 0);
    signal w133 : unsigned(4 downto 0);
    signal w134 : unsigned(9 downto 0);
    signal n_an_q : unsigned(11 downto 0) := (others => '0');
    signal w135 : unsigned(10 downto 0);
    signal w136 : unsigned(4 downto 0);
    signal w137 : unsigned(11 downto 0);
    signal n_trk : unsigned(1 downto 0) := (others => '0');
    signal tk_e, tk_s, tk_v : signed(13 downto 0) := (others => '0');   -- distance squared - r squared - r; with the next pixel's step; with r moved by one as well
    signal tk_w : unsigned(10 downto 0);
    signal tk_d : signed(12 downto 0) := (others => '0');                   -- by how much the distance squared grows
    signal tk_r : unsigned(10 downto 0) := (others => '0');
    signal tk_dn : std_logic;
    signal n_trk_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_trk_d2 : unsigned(1 downto 0) := (others => '0');
    signal n_trk_d3 : unsigned(1 downto 0) := (others => '0');
    signal n_trk_d4 : unsigned(1 downto 0) := (others => '0');
    signal n_trk_d5 : unsigned(1 downto 0) := (others => '0');
    signal n_trk_d6 : unsigned(1 downto 0) := (others => '0');
    signal n_trk_d7 : unsigned(1 downto 0) := (others => '0');
    signal n_trk_d8 : unsigned(1 downto 0) := (others => '0');
    signal n_trk_d9 : unsigned(1 downto 0) := (others => '0');
    signal n_trk_d10 : unsigned(1 downto 0) := (others => '0');
    signal n_trk_d11 : unsigned(1 downto 0) := (others => '0');
    signal n_trk_d12 : unsigned(1 downto 0) := (others => '0');
    signal n_trk_d13 : unsigned(1 downto 0) := (others => '0');
    signal n_trk_d14 : unsigned(1 downto 0) := (others => '0');
    signal n_an_t : unsigned(12 downto 0) := (others => '0');
    signal w138 : unsigned(12 downto 0);
    signal w139 : unsigned(0 downto 0);
    signal w140 : unsigned(0 downto 0);
    signal w141 : unsigned(0 downto 0);
    signal w142 : unsigned(0 downto 0);
    signal w143 : unsigned(10 downto 0);
    signal w144 : unsigned(13 downto 0);
    signal w145 : unsigned(11 downto 0);
    signal w146 : unsigned(0 downto 0);
    signal w147 : unsigned(12 downto 0);
    signal n_an : unsigned(13 downto 0) := (others => '0');
    signal w148 : unsigned(13 downto 0);
    signal w149 : unsigned(0 downto 0);
    signal w150 : unsigned(13 downto 0);
    signal w151 : unsigned(0 downto 0);
    signal w152 : unsigned(0 downto 0);
    signal w153 : unsigned(12 downto 0);
    signal w154 : unsigned(13 downto 0);
    signal w155 : unsigned(13 downto 0);
    signal n_an_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_an_d2 : unsigned(13 downto 0) := (others => '0');
    signal n_an_d3 : unsigned(13 downto 0) := (others => '0');
    signal n_an_d4 : unsigned(13 downto 0) := (others => '0');
    signal n_an_d5 : unsigned(13 downto 0) := (others => '0');
    signal n_an_d6 : unsigned(13 downto 0) := (others => '0');
    signal n_an_d7 : unsigned(13 downto 0) := (others => '0');
    signal n_an_d8 : unsigned(13 downto 0) := (others => '0');
    signal n_an_d9 : unsigned(13 downto 0) := (others => '0');
    signal n_ro : unsigned(18 downto 0) := (others => '0');
    signal w156 : unsigned(0 downto 0);
    signal w157 : unsigned(0 downto 0);
    signal r_ro_s : unsigned(9 downto 0) := (others => '0');
    signal r_ro_i : unsigned(18 downto 0) := (others => '0');
    signal r_ro_v : unsigned(19 downto 0);
    signal r_ro_e, r_ro_c, r_ro_l : std_logic := '0';
    signal n_af : unsigned(9 downto 0) := (others => '0');
    signal w158 : unsigned(0 downto 0);
    signal w159 : unsigned(0 downto 0);
    signal w160 : unsigned(8 downto 0);
    signal w161 : unsigned(9 downto 0);
    signal w162 : unsigned(0 downto 0);
    signal w163 : unsigned(9 downto 0);
    signal n_es : unsigned(14 downto 0) := (others => '0');
    signal w164 : unsigned(14 downto 0);
    signal w165 : unsigned(15 downto 0);
    signal w166 : unsigned(14 downto 0);
    signal n_es_d1 : unsigned(14 downto 0) := (others => '0');
    signal n_es_d2 : unsigned(14 downto 0) := (others => '0');
    signal n_es_d3 : unsigned(14 downto 0) := (others => '0');
    signal n_p2 : unsigned(13 downto 0) := (others => '0');
    signal w167 : unsigned(4 downto 0);
    signal w168 : unsigned(4 downto 0);
    signal w169 : unsigned(0 downto 0);
    signal w170 : unsigned(0 downto 0);
    signal w171 : unsigned(12 downto 0);
    signal w172 : unsigned(18 downto 0);
    signal w173 : unsigned(16 downto 0);
    signal w174 : unsigned(13 downto 0);
    signal w175 : unsigned(14 downto 0);
    signal w176 : unsigned(13 downto 0);
    signal n_p2_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_p2_d2 : unsigned(13 downto 0) := (others => '0');
    signal n_p2_d3 : unsigned(13 downto 0) := (others => '0');
    signal n_p2_d4 : unsigned(13 downto 0) := (others => '0');
    signal n_p2_d5 : unsigned(13 downto 0) := (others => '0');
    signal n_b1 : unsigned(11 downto 0) := (others => '0');
    signal w177 : unsigned(4 downto 0);
    signal w178 : unsigned(4 downto 0);
    signal w179 : unsigned(0 downto 0);
    signal w180 : unsigned(0 downto 0);
    signal w181 : unsigned(12 downto 0);
    signal w182 : unsigned(18 downto 0);
    signal w183 : unsigned(12 downto 0);
    signal w184 : unsigned(11 downto 0);
    signal w185 : unsigned(13 downto 0);
    signal w186 : unsigned(11 downto 0);
    signal n_sqx_0 : unsigned(14 downto 0) := (others => '0');
    signal w187 : unsigned(9 downto 0);
    signal w188 : unsigned(0 downto 0);
    signal w189 : unsigned(0 downto 0);
    signal w190 : unsigned(9 downto 0);
    signal w191 : unsigned(14 downto 0);
    signal n_sqx_1 : unsigned(11 downto 0) := (others => '0');
    signal w192 : unsigned(11 downto 0);
    signal n_run : unsigned(0 downto 0) := (others => '0');
    signal n_b2 : unsigned(3 downto 0) := (others => '0');
    signal w193 : unsigned(12 downto 0);
    signal w194 : unsigned(11 downto 0);
    signal w195 : unsigned(3 downto 0);
    signal n_sqx : unsigned(19 downto 0) := (others => '0');
    signal w196 : unsigned(19 downto 0);
    signal w197 : unsigned(19 downto 0);
    signal n_fe : unsigned(8 downto 0) := (others => '0');
    signal w198 : unsigned(8 downto 0);
    signal w199 : unsigned(0 downto 0);
    signal w200 : unsigned(8 downto 0);
    signal n_fe_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_fe_d2 : unsigned(8 downto 0) := (others => '0');
    signal n_fe_d3 : unsigned(8 downto 0) := (others => '0');
    signal n_fe_d4 : unsigned(8 downto 0) := (others => '0');
    signal n_fe_d5 : unsigned(8 downto 0) := (others => '0');
    signal n_eo : unsigned(0 downto 0) := (others => '0');
    signal w201 : unsigned(0 downto 0);
    signal n_eo_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_eo_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_eo_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_eo_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_eo_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_bd : unsigned(3 downto 0) := (others => '0');
    signal w202 : unsigned(4 downto 0);
    signal w203 : unsigned(3 downto 0);
    signal w204 : unsigned(3 downto 0);
    signal n_bd_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_bd_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_bd_d3 : unsigned(3 downto 0) := (others => '0');
    signal n_bd_d4 : unsigned(3 downto 0) := (others => '0');
    signal n_bd_d5 : unsigned(3 downto 0) := (others => '0');
    signal n_bd_d6 : unsigned(3 downto 0) := (others => '0');
    signal n_bd_d7 : unsigned(3 downto 0) := (others => '0');
    signal n_bd_d8 : unsigned(3 downto 0) := (others => '0');
    signal n_bd_d9 : unsigned(3 downto 0) := (others => '0');
    signal n_bd_d10 : unsigned(3 downto 0) := (others => '0');
    signal n_bd_d11 : unsigned(3 downto 0) := (others => '0');
    signal n_bd_d12 : unsigned(3 downto 0) := (others => '0');
    signal n_bd_d13 : unsigned(3 downto 0) := (others => '0');
    signal n_bd_d14 : unsigned(3 downto 0) := (others => '0');
    signal n_bd_d15 : unsigned(3 downto 0) := (others => '0');
    signal n_bd_d16 : unsigned(3 downto 0) := (others => '0');
    signal n_bd_d17 : unsigned(3 downto 0) := (others => '0');
    signal n_bd_d18 : unsigned(3 downto 0) := (others => '0');
    signal n_bd_d19 : unsigned(3 downto 0) := (others => '0');
    signal n_bd_d20 : unsigned(3 downto 0) := (others => '0');
    signal n_bd_d21 : unsigned(3 downto 0) := (others => '0');
    signal n_bd_d22 : unsigned(3 downto 0) := (others => '0');
    signal n_bd_d23 : unsigned(3 downto 0) := (others => '0');
    signal n_sw : unsigned(9 downto 0) := (others => '0');
    signal w205 : unsigned(9 downto 0);
    signal w206 : unsigned(9 downto 0);
    signal w207 : unsigned(9 downto 0);
    signal n_mt : unsigned(15 downto 0) := (others => '0');
    type t_mt is array (0 to 63) of std_logic_vector(15 downto 0);
    signal r_mt : t_mt := (others => (others => '0'));
    attribute no_rw_check of r_mt : signal is true;
    signal q_mt : unsigned(15 downto 0) := (others => '0');
    signal a_mt : unsigned(5 downto 0) := (others => '0');
    signal w208 : unsigned(0 downto 0);
    signal w209 : unsigned(0 downto 0);
    signal w210 : unsigned(5 downto 0);
    signal w211 : unsigned(0 downto 0);
    signal w212 : unsigned(5 downto 0);
    signal w213 : unsigned(5 downto 0);
    signal n_mt_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_xo : unsigned(1 downto 0) := (others => '0');
    signal n_sm_0 : unsigned(13 downto 0) := (others => '0');
    signal w214 : unsigned(3 downto 0);
    signal w215 : unsigned(13 downto 0);
    signal n_sm_1 : unsigned(12 downto 0) := (others => '0');
    signal w216 : unsigned(2 downto 0);
    signal w217 : unsigned(12 downto 0);
    signal n_qh : unsigned(15 downto 0) := (others => '0');
    signal w218 : unsigned(0 downto 0);
    signal w219 : unsigned(0 downto 0);
    signal w220 : unsigned(0 downto 0);
    signal w221 : unsigned(0 downto 0);
    signal w222 : unsigned(0 downto 0);
    signal w223 : unsigned(15 downto 0);
    signal n_qh_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_qh_d2 : unsigned(15 downto 0) := (others => '0');
    signal n_qh_d3 : unsigned(15 downto 0) := (others => '0');
    signal n_sm : unsigned(12 downto 0) := (others => '0');
    signal w224 : unsigned(16 downto 0);
    signal w225 : unsigned(16 downto 0);
    signal w226 : unsigned(12 downto 0);
    signal n_th : unsigned(13 downto 0) := (others => '0');
    signal w227 : unsigned(13 downto 0);
    signal w228 : unsigned(0 downto 0);
    signal w229 : unsigned(13 downto 0);
    signal w230 : unsigned(11 downto 0);
    signal w231 : unsigned(0 downto 0);
    signal w232 : unsigned(0 downto 0);
    signal w233 : unsigned(13 downto 0);
    signal w234 : unsigned(13 downto 0);
    signal n_at : unsigned(13 downto 0) := (others => '0');
    signal w235 : unsigned(14 downto 0);
    signal w236 : unsigned(13 downto 0);
    signal n_at_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_xox : unsigned(1 downto 0) := (others => '0');
    signal n_zb : unsigned(0 downto 0) := (others => '0');
    signal w237 : unsigned(0 downto 0);
    signal n_zb_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_zb_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_zb_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_zb_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_zb_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_zb_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_zb_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_zb_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_zb_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_zb_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_zb_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_zb_d12 : unsigned(0 downto 0) := (others => '0');
    signal n_zb_d13 : unsigned(0 downto 0) := (others => '0');
    signal n_zb_d14 : unsigned(0 downto 0) := (others => '0');
    signal n_zb_d15 : unsigned(0 downto 0) := (others => '0');
    signal n_zb_d16 : unsigned(0 downto 0) := (others => '0');
    signal n_zb_d17 : unsigned(0 downto 0) := (others => '0');
    signal n_zb_d18 : unsigned(0 downto 0) := (others => '0');
    signal n_zb_d19 : unsigned(0 downto 0) := (others => '0');
    signal n_zb_d20 : unsigned(0 downto 0) := (others => '0');
    signal n_zb_d21 : unsigned(0 downto 0) := (others => '0');
    signal n_li : unsigned(6 downto 0) := (others => '0');
    signal w238 : unsigned(6 downto 0);
    signal w239 : unsigned(6 downto 0);
    signal w240 : unsigned(7 downto 0);
    signal w241 : unsigned(6 downto 0);
    signal n_lx : unsigned(5 downto 0) := (others => '0');
    signal w242 : unsigned(5 downto 0);
    signal w243 : unsigned(3 downto 0);
    signal w244 : unsigned(6 downto 0);
    signal w245 : unsigned(5 downto 0);
    signal n_aq : unsigned(13 downto 0) := (others => '0');
    signal w246 : unsigned(1 downto 0);
    signal w247 : unsigned(0 downto 0);
    signal w248 : unsigned(2 downto 0);
    signal w249 : unsigned(1 downto 0);
    signal w250 : unsigned(11 downto 0);
    signal w251 : unsigned(13 downto 0);
    signal n_lv : unsigned(4 downto 0) := (others => '0');
    signal w252 : unsigned(4 downto 0);
    signal w253 : unsigned(0 downto 0);
    signal w254 : unsigned(0 downto 0);
    signal w255 : unsigned(0 downto 0);
    signal w256 : unsigned(4 downto 0);
    signal w257 : unsigned(4 downto 0);
    signal w258 : unsigned(0 downto 0);
    signal w259 : unsigned(4 downto 0);
    signal w260 : unsigned(4 downto 0);
    signal n_lv_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_lv_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_lv_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_lv_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_lv_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_lv_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_lv_d7 : unsigned(4 downto 0) := (others => '0');
    signal n_lv_d8 : unsigned(4 downto 0) := (others => '0');
    signal n_lv_d9 : unsigned(4 downto 0) := (others => '0');
    signal n_lv_d10 : unsigned(4 downto 0) := (others => '0');
    signal n_lv_d11 : unsigned(4 downto 0) := (others => '0');
    signal n_lv_d12 : unsigned(4 downto 0) := (others => '0');
    signal n_lv_d13 : unsigned(4 downto 0) := (others => '0');
    signal n_lv_d14 : unsigned(4 downto 0) := (others => '0');
    signal n_lv_d15 : unsigned(4 downto 0) := (others => '0');
    signal n_lv_d16 : unsigned(4 downto 0) := (others => '0');
    signal n_lv_d17 : unsigned(4 downto 0) := (others => '0');
    signal n_lv_d18 : unsigned(4 downto 0) := (others => '0');
    signal n_lv_d19 : unsigned(4 downto 0) := (others => '0');
    signal n_lg : unsigned(0 downto 0) := (others => '0');
    signal w261 : unsigned(2 downto 0);
    signal w262 : unsigned(0 downto 0);
    signal w263 : unsigned(0 downto 0);
    signal n_fd : unsigned(5 downto 0) := (others => '0');
    signal w264 : unsigned(5 downto 0);
    signal w265 : unsigned(0 downto 0);
    signal w266 : unsigned(0 downto 0);
    signal w267 : unsigned(5 downto 0);
    signal n_sn_a : unsigned(9 downto 0) := (others => '0');
    signal w268 : unsigned(11 downto 0);
    signal w269 : unsigned(0 downto 0);
    signal w270 : unsigned(11 downto 0);
    signal w271 : unsigned(3 downto 0);
    signal w272 : unsigned(9 downto 0);
    signal n_sn_a_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_sn_a_d2 : unsigned(9 downto 0) := (others => '0');
    signal n_sn_s : unsigned(6 downto 0) := (others => '0');
    signal w273 : unsigned(3 downto 0);
    signal w274 : unsigned(6 downto 0);
    signal n_sn_f : unsigned(5 downto 0) := (others => '0');
    signal w275 : unsigned(5 downto 0);
    signal n_sn_n : unsigned(0 downto 0) := (others => '0');
    signal w276 : unsigned(0 downto 0);
    signal n_sn_n_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_sn_n_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_sn_n_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_sn_n_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_sn_n_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_sn_n_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_sn_n_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_sn_n_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_cut : unsigned(0 downto 0) := (others => '0');
    signal w277 : unsigned(0 downto 0);
    signal n_cut_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_cut_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_cut_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_cut_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_cut_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_cut_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_cut_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_cut_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_cut_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_cut_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_cut_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_cut_d12 : unsigned(0 downto 0) := (others => '0');
    signal n_cut_d13 : unsigned(0 downto 0) := (others => '0');
    signal n_cut_d14 : unsigned(0 downto 0) := (others => '0');
    signal n_cut_d15 : unsigned(0 downto 0) := (others => '0');
    signal n_cut_d16 : unsigned(0 downto 0) := (others => '0');
    signal n_cut_d17 : unsigned(0 downto 0) := (others => '0');
    signal n_cut_d18 : unsigned(0 downto 0) := (others => '0');
    signal n_cut_d19 : unsigned(0 downto 0) := (others => '0');
    signal n_cut_d20 : unsigned(0 downto 0) := (others => '0');
    signal n_mh : unsigned(0 downto 0) := (others => '0');
    signal w278 : unsigned(6 downto 0);
    signal w279 : unsigned(6 downto 0);
    signal w280 : unsigned(5 downto 0);
    signal w281 : unsigned(3 downto 0);
    signal w282 : unsigned(0 downto 0);
    signal n_zn : unsigned(0 downto 0) := (others => '0');
    signal w283 : unsigned(0 downto 0);
    signal w284 : unsigned(0 downto 0);
    signal w285 : unsigned(4 downto 0);
    signal w286 : unsigned(4 downto 0);
    signal w287 : unsigned(0 downto 0);
    signal w288 : unsigned(0 downto 0);
    signal w289 : unsigned(3 downto 0);
    signal w290 : unsigned(0 downto 0);
    signal w291 : unsigned(0 downto 0);
    signal w292 : unsigned(0 downto 0);
    signal w293 : unsigned(0 downto 0);
    signal w294 : unsigned(0 downto 0);
    signal w295 : unsigned(0 downto 0);
    signal w296 : unsigned(0 downto 0);
    signal w297 : unsigned(0 downto 0);
    signal n_sn_m_0 : unsigned(10 downto 0) := (others => '0');
    signal w298 : unsigned(3 downto 0);
    signal w299 : unsigned(10 downto 0);
    signal n_sn_m_1 : unsigned(8 downto 0) := (others => '0');
    signal w300 : unsigned(1 downto 0);
    signal w301 : unsigned(8 downto 0);
    signal n_ma : unsigned(0 downto 0) := (others => '0');
    signal w302 : unsigned(0 downto 0);
    signal w303 : unsigned(0 downto 0);
    signal n_ma_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d12 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d13 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d14 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d15 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d16 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d17 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d18 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d19 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d20 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d21 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d22 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d23 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d24 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d25 : unsigned(0 downto 0) := (others => '0');
    signal n_ma_d26 : unsigned(0 downto 0) := (others => '0');
    signal n_sn_m : unsigned(6 downto 0) := (others => '0');
    signal w304 : unsigned(12 downto 0);
    signal w305 : unsigned(12 downto 0);
    signal w306 : unsigned(6 downto 0);
    signal n_rs : unsigned(16 downto 0) := (others => '0');
    signal w307 : unsigned(0 downto 0);
    signal w308 : unsigned(0 downto 0);
    signal r_rs_s : unsigned(7 downto 0) := (others => '0');
    signal r_rs_i : unsigned(16 downto 0) := (others => '0');
    signal r_rs_v : unsigned(17 downto 0);
    signal r_rs_e, r_rs_c, r_rs_l : std_logic := '0';
    signal n_sn : unsigned(9 downto 0) := (others => '0');
    signal w309 : unsigned(10 downto 0);
    signal w310 : unsigned(9 downto 0);
    signal n_pr_0 : unsigned(15 downto 0) := (others => '0');
    signal w311 : unsigned(11 downto 0);
    signal w312 : unsigned(3 downto 0);
    signal w313 : unsigned(15 downto 0);
    signal n_pr_1 : unsigned(15 downto 0) := (others => '0');
    signal w314 : unsigned(3 downto 0);
    signal w315 : unsigned(15 downto 0);
    signal n_pr_2 : unsigned(12 downto 0) := (others => '0');
    signal w316 : unsigned(1 downto 0);
    signal w317 : unsigned(12 downto 0);
    signal n_pr_2_d1 : unsigned(12 downto 0) := (others => '0');
    signal n_pr_s76 : unsigned(19 downto 0) := (others => '0');
    signal w318 : unsigned(19 downto 0);
    signal w319 : unsigned(19 downto 0);
    signal n_pr : unsigned(11 downto 0) := (others => '0');
    signal w320 : unsigned(20 downto 0);
    signal w321 : unsigned(21 downto 0);
    signal w322 : unsigned(11 downto 0);
    signal n_pr_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_v0 : unsigned(11 downto 0) := (others => '0');
    signal w323 : unsigned(9 downto 0);
    signal w324 : unsigned(10 downto 0);
    signal w325 : unsigned(10 downto 0);
    signal w326 : unsigned(11 downto 0);
    signal n_u0 : unsigned(13 downto 0) := (others => '0');
    signal w327 : unsigned(12 downto 0);
    signal w328 : unsigned(12 downto 0);
    signal w329 : unsigned(10 downto 0);
    signal w330 : unsigned(13 downto 0);
    signal n_u0_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_v1 : unsigned(12 downto 0) := (others => '0');
    signal w331 : unsigned(7 downto 0);
    signal w332 : unsigned(9 downto 0);
    signal w333 : unsigned(9 downto 0);
    signal w334 : unsigned(12 downto 0);
    signal n_v2 : unsigned(13 downto 0) := (others => '0');
    signal w335 : unsigned(13 downto 0);
    signal w336 : unsigned(13 downto 0);
    signal w337 : unsigned(10 downto 0);
    signal w338 : unsigned(13 downto 0);
    signal n_v2_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_xoxx : unsigned(1 downto 0) := (others => '0');
    signal n_uu : unsigned(12 downto 0) := (others => '0');
    signal w339 : unsigned(0 downto 0);
    signal w340 : unsigned(13 downto 0);
    signal w341 : unsigned(12 downto 0);
    signal n_vv : unsigned(12 downto 0) := (others => '0');
    signal w342 : unsigned(13 downto 0);
    signal w343 : unsigned(12 downto 0);
    signal n_xoxxx : unsigned(1 downto 0) := (others => '0');
    signal n_xoxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_c_u : unsigned(12 downto 0) := (others => '0');
    signal w344 : unsigned(1 downto 0);
    signal w345 : unsigned(0 downto 0);
    signal w346 : unsigned(3 downto 0);
    signal w347 : unsigned(2 downto 0);
    signal w348 : unsigned(13 downto 0);
    signal w349 : unsigned(12 downto 0);
    signal n_c_v : unsigned(12 downto 0) := (others => '0');
    signal w350 : unsigned(1 downto 0);
    signal w351 : unsigned(0 downto 0);
    signal w352 : unsigned(3 downto 0);
    signal w353 : unsigned(2 downto 0);
    signal w354 : unsigned(13 downto 0);
    signal w355 : unsigned(12 downto 0);
    signal n_c_cu : unsigned(11 downto 0) := (others => '0');
    signal w356 : unsigned(11 downto 0);
    signal w357 : unsigned(1 downto 0);
    signal w358 : unsigned(0 downto 0);
    signal w359 : unsigned(4 downto 0);
    signal w360 : unsigned(3 downto 0);
    signal w361 : unsigned(12 downto 0);
    signal w362 : unsigned(11 downto 0);
    signal n_c_cv : unsigned(10 downto 0) := (others => '0');
    signal w363 : unsigned(10 downto 0);
    signal w364 : unsigned(2 downto 0);
    signal w365 : unsigned(0 downto 0);
    signal w366 : unsigned(4 downto 0);
    signal w367 : unsigned(4 downto 0);
    signal w368 : unsigned(11 downto 0);
    signal w369 : unsigned(10 downto 0);
    signal n_c_ve : unsigned(5 downto 0) := (others => '0');
    signal w370 : unsigned(11 downto 0);
    signal w371 : unsigned(5 downto 0);
    signal w372 : unsigned(5 downto 0);
    signal w373 : unsigned(0 downto 0);
    signal w374 : unsigned(0 downto 0);
    signal w375 : unsigned(6 downto 0);
    signal w376 : unsigned(5 downto 0);
    signal w377 : unsigned(5 downto 0);
    signal n_c_vo : unsigned(5 downto 0) := (others => '0');
    signal w378 : unsigned(5 downto 0);
    signal w379 : unsigned(5 downto 0);
    signal n_c_vf : unsigned(4 downto 0) := (others => '0');
    signal w380 : unsigned(0 downto 0);
    signal w381 : unsigned(6 downto 0);
    signal w382 : unsigned(6 downto 0);
    signal w383 : unsigned(0 downto 0);
    signal w384 : unsigned(3 downto 0);
    signal w385 : unsigned(3 downto 0);
    signal w386 : unsigned(0 downto 0);
    signal w387 : unsigned(3 downto 0);
    signal w388 : unsigned(0 downto 0);
    signal w389 : unsigned(4 downto 0);
    signal n_c_vf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_ue : unsigned(5 downto 0) := (others => '0');
    signal w390 : unsigned(11 downto 0);
    signal w391 : unsigned(5 downto 0);
    signal w392 : unsigned(5 downto 0);
    signal w393 : unsigned(0 downto 0);
    signal w394 : unsigned(0 downto 0);
    signal w395 : unsigned(6 downto 0);
    signal w396 : unsigned(5 downto 0);
    signal w397 : unsigned(5 downto 0);
    signal n_c_uo : unsigned(5 downto 0) := (others => '0');
    signal w398 : unsigned(5 downto 0);
    signal w399 : unsigned(5 downto 0);
    signal n_c_uf : unsigned(4 downto 0) := (others => '0');
    signal w400 : unsigned(0 downto 0);
    signal w401 : unsigned(6 downto 0);
    signal w402 : unsigned(6 downto 0);
    signal w403 : unsigned(0 downto 0);
    signal w404 : unsigned(3 downto 0);
    signal w405 : unsigned(3 downto 0);
    signal w406 : unsigned(0 downto 0);
    signal w407 : unsigned(3 downto 0);
    signal w408 : unsigned(0 downto 0);
    signal w409 : unsigned(4 downto 0);
    signal n_c_uf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qe : unsigned(3 downto 0) := (others => '0');
    signal w410 : unsigned(9 downto 0);
    signal w411 : unsigned(3 downto 0);
    signal w412 : unsigned(3 downto 0);
    signal w413 : unsigned(0 downto 0);
    signal w414 : unsigned(0 downto 0);
    signal w415 : unsigned(4 downto 0);
    signal w416 : unsigned(3 downto 0);
    signal w417 : unsigned(3 downto 0);
    signal n_c_qo : unsigned(3 downto 0) := (others => '0');
    signal w418 : unsigned(3 downto 0);
    signal w419 : unsigned(3 downto 0);
    signal n_c_qf : unsigned(4 downto 0) := (others => '0');
    signal w420 : unsigned(0 downto 0);
    signal w421 : unsigned(4 downto 0);
    signal w422 : unsigned(4 downto 0);
    signal w423 : unsigned(0 downto 0);
    signal w424 : unsigned(3 downto 0);
    signal w425 : unsigned(3 downto 0);
    signal w426 : unsigned(0 downto 0);
    signal w427 : unsigned(3 downto 0);
    signal w428 : unsigned(0 downto 0);
    signal w429 : unsigned(4 downto 0);
    signal n_c_qf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pe : unsigned(4 downto 0) := (others => '0');
    signal w430 : unsigned(10 downto 0);
    signal w431 : unsigned(4 downto 0);
    signal w432 : unsigned(4 downto 0);
    signal w433 : unsigned(0 downto 0);
    signal w434 : unsigned(0 downto 0);
    signal w435 : unsigned(5 downto 0);
    signal w436 : unsigned(4 downto 0);
    signal w437 : unsigned(4 downto 0);
    signal n_c_po : unsigned(4 downto 0) := (others => '0');
    signal w438 : unsigned(4 downto 0);
    signal w439 : unsigned(4 downto 0);
    signal n_c_pf : unsigned(4 downto 0) := (others => '0');
    signal w440 : unsigned(0 downto 0);
    signal w441 : unsigned(5 downto 0);
    signal w442 : unsigned(5 downto 0);
    signal w443 : unsigned(0 downto 0);
    signal w444 : unsigned(3 downto 0);
    signal w445 : unsigned(3 downto 0);
    signal w446 : unsigned(0 downto 0);
    signal w447 : unsigned(3 downto 0);
    signal w448 : unsigned(0 downto 0);
    signal w449 : unsigned(4 downto 0);
    signal n_c_pf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_xoxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_st00 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st01 : unsigned(3 downto 0) := (others => '0');
    signal n_st10 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st11 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00 : unsigned(3 downto 0) := (others => '0');
    signal w450 : unsigned(0 downto 0);
    signal n_sc00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc01 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc11 : unsigned(3 downto 0) := (others => '0');
    signal n_l_yd0 : unsigned(4 downto 0) := (others => '0');
    signal w451 : unsigned(4 downto 0);
    signal n_l_yd1 : unsigned(4 downto 0) := (others => '0');
    signal w452 : unsigned(4 downto 0);
    signal n_l_cd0 : unsigned(4 downto 0) := (others => '0');
    signal w453 : unsigned(4 downto 0);
    signal n_l_cd1 : unsigned(4 downto 0) := (others => '0');
    signal w454 : unsigned(4 downto 0);
    signal n_l_ym0 : unsigned(8 downto 0) := (others => '0');
    signal w455 : unsigned(9 downto 0);
    signal w456 : unsigned(8 downto 0);
    signal n_l_ym1 : unsigned(8 downto 0) := (others => '0');
    signal w457 : unsigned(9 downto 0);
    signal w458 : unsigned(8 downto 0);
    signal n_l_cm0 : unsigned(8 downto 0) := (others => '0');
    signal w459 : unsigned(9 downto 0);
    signal w460 : unsigned(8 downto 0);
    signal n_l_cm1 : unsigned(8 downto 0) := (others => '0');
    signal w461 : unsigned(9 downto 0);
    signal w462 : unsigned(8 downto 0);
    signal n_l_yh0 : unsigned(7 downto 0) := (others => '0');
    signal w463 : unsigned(7 downto 0);
    signal w464 : unsigned(9 downto 0);
    signal w465 : unsigned(7 downto 0);
    signal n_l_yh0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh1 : unsigned(7 downto 0) := (others => '0');
    signal w466 : unsigned(7 downto 0);
    signal w467 : unsigned(9 downto 0);
    signal w468 : unsigned(7 downto 0);
    signal n_l_ch0 : unsigned(7 downto 0) := (others => '0');
    signal w469 : unsigned(7 downto 0);
    signal w470 : unsigned(9 downto 0);
    signal w471 : unsigned(7 downto 0);
    signal n_l_ch0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch1 : unsigned(7 downto 0) := (others => '0');
    signal w472 : unsigned(7 downto 0);
    signal w473 : unsigned(9 downto 0);
    signal w474 : unsigned(7 downto 0);
    signal n_tb : unsigned(4 downto 0) := (others => '0');
    signal w475 : unsigned(5 downto 0);
    signal w476 : unsigned(4 downto 0);
    signal n_kk : unsigned(4 downto 0) := (others => '0');
    signal w477 : unsigned(4 downto 0);
    signal n_l_ye : unsigned(8 downto 0) := (others => '0');
    signal w478 : unsigned(8 downto 0);
    signal n_l_ce : unsigned(8 downto 0) := (others => '0');
    signal w479 : unsigned(8 downto 0);
    signal n_ml_0 : unsigned(8 downto 0) := (others => '0');
    signal w480 : unsigned(3 downto 0);
    signal w481 : unsigned(8 downto 0);
    signal n_ml_1 : unsigned(4 downto 0) := (others => '0');
    signal w482 : unsigned(0 downto 0);
    signal w483 : unsigned(4 downto 0);
    signal n_l_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w484 : unsigned(2 downto 0);
    signal w485 : unsigned(11 downto 0);
    signal n_l_yg_1 : unsigned(10 downto 0) := (others => '0');
    signal w486 : unsigned(1 downto 0);
    signal w487 : unsigned(10 downto 0);
    signal n_l_cg_0 : unsigned(11 downto 0) := (others => '0');
    signal w488 : unsigned(2 downto 0);
    signal w489 : unsigned(11 downto 0);
    signal n_l_cg_1 : unsigned(10 downto 0) := (others => '0');
    signal w490 : unsigned(1 downto 0);
    signal w491 : unsigned(10 downto 0);
    signal n_xoxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_ml : unsigned(9 downto 0) := (others => '0');
    signal w492 : unsigned(8 downto 0);
    signal w493 : unsigned(9 downto 0);
    signal n_gb : unsigned(5 downto 0) := (others => '0');
    signal w494 : unsigned(5 downto 0);
    signal n_l_yg : unsigned(8 downto 0) := (others => '0');
    signal w495 : unsigned(13 downto 0);
    signal w496 : unsigned(13 downto 0);
    signal w497 : unsigned(8 downto 0);
    signal n_l_cg : unsigned(8 downto 0) := (others => '0');
    signal w498 : unsigned(13 downto 0);
    signal w499 : unsigned(13 downto 0);
    signal w500 : unsigned(8 downto 0);
    signal n_cw : unsigned(15 downto 0) := (others => '0');
    signal w501 : unsigned(0 downto 0);
    signal w502 : unsigned(15 downto 0);
    signal n_cw_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_xoxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_gl : unsigned(6 downto 0) := (others => '0');
    signal w503 : unsigned(3 downto 0);
    signal w504 : unsigned(6 downto 0);
    signal w505 : unsigned(6 downto 0);
    signal n_sl : unsigned(7 downto 0) := (others => '0');
    signal w506 : unsigned(7 downto 0);
    signal w507 : unsigned(0 downto 0);
    signal w508 : unsigned(7 downto 0);
    signal n_sl_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_sl_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_sl_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_y : unsigned(7 downto 0) := (others => '0');
    signal w509 : unsigned(9 downto 0);
    signal w510 : unsigned(7 downto 0);
    signal n_l_c : unsigned(7 downto 0) := (others => '0');
    signal w511 : unsigned(9 downto 0);
    signal w512 : unsigned(7 downto 0);
    signal n_ta : unsigned(4 downto 0) := (others => '0');
    signal w513 : unsigned(4 downto 0);
    signal w514 : unsigned(0 downto 0);
    signal w515 : unsigned(4 downto 0);
    signal w516 : unsigned(4 downto 0);
    signal n_gm : unsigned(6 downto 0) := (others => '0');
    signal w517 : unsigned(7 downto 0);
    signal w518 : unsigned(7 downto 0);
    signal w519 : unsigned(6 downto 0);
    signal n_gm_d1 : unsigned(6 downto 0) := (others => '0');
    signal n_gm_d2 : unsigned(6 downto 0) := (others => '0');
    signal n_gm_d3 : unsigned(6 downto 0) := (others => '0');
    signal n_k0 : unsigned(7 downto 0) := (others => '0');
    signal w520 : unsigned(4 downto 0);
    signal w521 : unsigned(0 downto 0);
    signal w522 : unsigned(7 downto 0);
    signal n_k0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_yt_0 : unsigned(8 downto 0) := (others => '0');
    signal w523 : unsigned(4 downto 0);
    signal w524 : unsigned(3 downto 0);
    signal w525 : unsigned(8 downto 0);
    signal n_yt_1 : unsigned(5 downto 0) := (others => '0');
    signal w526 : unsigned(0 downto 0);
    signal w527 : unsigned(5 downto 0);
    signal n_sh_y_0 : unsigned(11 downto 0) := (others => '0');
    signal w528 : unsigned(3 downto 0);
    signal w529 : unsigned(11 downto 0);
    signal n_sh_y_1 : unsigned(10 downto 0) := (others => '0');
    signal w530 : unsigned(2 downto 0);
    signal w531 : unsigned(10 downto 0);
    signal n_yt : unsigned(8 downto 0) := (others => '0');
    signal w532 : unsigned(9 downto 0);
    signal w533 : unsigned(9 downto 0);
    signal w534 : unsigned(8 downto 0);
    signal n_sh_y : unsigned(8 downto 0) := (others => '0');
    signal w535 : unsigned(14 downto 0);
    signal w536 : unsigned(14 downto 0);
    signal w537 : unsigned(8 downto 0);
    signal n_k1 : unsigned(7 downto 0) := (others => '0');
    signal w538 : unsigned(9 downto 0);
    signal w539 : unsigned(0 downto 0);
    signal w540 : unsigned(7 downto 0);
    signal n_sh_ys : unsigned(7 downto 0) := (others => '0');
    signal w541 : unsigned(0 downto 0);
    signal w542 : unsigned(9 downto 0);
    signal w543 : unsigned(1 downto 0);
    signal w544 : unsigned(0 downto 0);
    signal w545 : unsigned(7 downto 0);
    signal n_sh_c_0 : unsigned(11 downto 0) := (others => '0');
    signal w546 : unsigned(5 downto 0);
    signal w547 : unsigned(3 downto 0);
    signal w548 : unsigned(11 downto 0);
    signal n_sh_c_1 : unsigned(9 downto 0) := (others => '0');
    signal w549 : unsigned(1 downto 0);
    signal w550 : unsigned(9 downto 0);
    signal n_ye : unsigned(7 downto 0) := (others => '0');
    signal w551 : unsigned(7 downto 0);
    signal w552 : unsigned(7 downto 0);
    signal w553 : unsigned(0 downto 0);
    signal w554 : unsigned(7 downto 0);
    signal n_ye_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_ye_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_ye_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_ye_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_ye_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_ye_d6 : unsigned(7 downto 0) := (others => '0');
    signal n_ye_d7 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_c : unsigned(8 downto 0) := (others => '0');
    signal w555 : unsigned(13 downto 0);
    signal w556 : unsigned(13 downto 0);
    signal w557 : unsigned(8 downto 0);
    signal n_sh_cs : unsigned(7 downto 0) := (others => '0');
    signal w558 : unsigned(0 downto 0);
    signal w559 : unsigned(7 downto 0);
    signal n_ke : unsigned(7 downto 0) := (others => '0');
    signal w560 : unsigned(0 downto 0);
    signal w561 : unsigned(7 downto 0);
    signal n_z_k : unsigned(7 downto 0) := (others => '0');
    signal w562 : unsigned(0 downto 0);
    signal w563 : unsigned(7 downto 0);
    signal n_z_k_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_k_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_k_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_z_l : unsigned(7 downto 0) := (others => '0');
    signal w564 : unsigned(0 downto 0);
    signal w565 : unsigned(7 downto 0);
    signal n_z_m : unsigned(7 downto 0) := (others => '0');
    signal w566 : unsigned(0 downto 0);
    signal w567 : unsigned(7 downto 0);
    signal n_z_a : unsigned(8 downto 0) := (others => '0');
    signal w568 : unsigned(8 downto 0);
    signal n_z_ca : unsigned(8 downto 0) := (others => '0');
    signal w569 : unsigned(8 downto 0);
    signal n_z_s : unsigned(9 downto 0) := (others => '0');
    signal w570 : unsigned(8 downto 0);
    signal w571 : unsigned(9 downto 0);
    signal n_z_c : unsigned(7 downto 0) := (others => '0');
    signal w572 : unsigned(8 downto 0);
    signal w573 : unsigned(9 downto 0);
    signal w574 : unsigned(6 downto 0);
    signal w575 : unsigned(7 downto 0);
    signal n_z_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_3 : unsigned(11 downto 0) := (others => '0');
    signal w576 : unsigned(10 downto 0);
    signal w577 : unsigned(11 downto 0);
    signal n_z_0 : unsigned(8 downto 0) := (others => '0');
    signal w578 : unsigned(8 downto 0);
    signal n_xoxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_oy : unsigned(9 downto 0) := (others => '0');
    signal w579 : unsigned(12 downto 0);
    signal w580 : unsigned(12 downto 0);
    signal w581 : unsigned(9 downto 0);
    signal w582 : unsigned(12 downto 0);
    signal w583 : unsigned(9 downto 0);
    signal w584 : unsigned(0 downto 0);
    signal w585 : unsigned(6 downto 0);
    signal w586 : unsigned(9 downto 0);
    signal n_ou : unsigned(9 downto 0) := (others => '0');
    signal w587 : unsigned(0 downto 0);
    signal w588 : unsigned(6 downto 0);
    signal w589 : unsigned(7 downto 0);
    signal w590 : unsigned(0 downto 0);
    signal w591 : unsigned(0 downto 0);
    signal w592 : unsigned(6 downto 0);
    signal w593 : unsigned(0 downto 0);
    signal w594 : unsigned(0 downto 0);
    signal w595 : unsigned(9 downto 0);
    signal w596 : unsigned(9 downto 0);
    signal w597 : unsigned(9 downto 0);
    signal n_ov : unsigned(9 downto 0) := (others => '0');
    signal w598 : unsigned(6 downto 0);
    signal w599 : unsigned(7 downto 0);
    signal w600 : unsigned(0 downto 0);
    signal w601 : unsigned(0 downto 0);
    signal w602 : unsigned(6 downto 0);
    signal w603 : unsigned(0 downto 0);
    signal w604 : unsigned(0 downto 0);
    signal w605 : unsigned(9 downto 0);
    signal w606 : unsigned(9 downto 0);
    signal w607 : unsigned(9 downto 0);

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
    o_e0 <= c_ow and c_ir(4) and c_ir(0);
    o_r0 <= c_ow and c_ir(3) and c_ir(2);
    o_ro_0 <= c_ow and c_ir(4) and c_ir(1);
    o_ro_s <= c_ow and c_ir(5) and c_ir(0);
    o_rs_0 <= c_ow and c_ir(4) and c_ir(2);
    o_rs_s <= c_ow and c_ir(5) and c_ir(1);
    o_ya <= c_ow and c_ir(6) and c_ir(0);
    o_yn <= c_ow and c_ir(4) and c_ir(3);
    o_t2 <= c_ow and c_ir(5) and c_ir(2);
    o_mt_a <= c_ow and c_ir(6) and c_ir(1);
    o_mt_d <= c_ow and c_ir(7) and c_ir(0);
    o_tp <= c_ow and c_ir(5) and c_ir(3);
    o_am <= c_ow and c_ir(6) and c_ir(2);
    o_bw <= c_ow and c_ir(7) and c_ir(1);
    o_cu <= c_ow and c_ir(8) and c_ir(0);
    o_ks <= c_ow and c_ir(5) and c_ir(4);
    o_kx <= c_ow and c_ir(6) and c_ir(3);
    o_g0 <= c_ow and c_ir(7) and c_ir(2);
    o_m2 <= c_ow and c_ir(8) and c_ir(1);
    o_m1 <= c_ow and c_ir(6) and c_ir(4);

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
    s_mk(0) <= registers_in(6)(2) when rising_edge(clk);
    s_sp(0) <= registers_in(6)(3) when rising_edge(clk);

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
    w70 <= n_dx(11 downto 11);
    w71 <= n_dx xor (11 downto 0 => w70(0));
    w72 <= w71(10 downto 0);
    w73 <= (0 => p_av(6));
    w74 <= w72 when w73(0) = '1' else p_ya;
    w75 <= n_xl(2 downto 0);
    w76 <= "00000000";
    w77 <= w75 & w76;
    w78 <= n_xl(10 downto 3);
    w79 <= "0";
    w80 <= "1" when w78 = f_zx(w79, 8) else "0";
    w81 <= w77 when w80(0) = '1' else n_xl;
    w82 <= w81(6 downto 0);
    w83 <= "0000";
    w84 <= w82 & w83;
    w85 <= w81(10 downto 7);
    w86 <= "0";
    w87 <= "1" when w85 = f_zx(w86, 4) else "0";
    w88 <= w84 when w87(0) = '1' else w81;
    w89 <= w80 & w87;
    w90 <= n_la_x1(8 downto 0);
    w91 <= "00";
    w92 <= w90 & w91;
    w93 <= n_la_x1(10 downto 9);
    w94 <= "0";
    w95 <= "1" when w93 = f_zx(w94, 2) else "0";
    w96 <= w92 when w95(0) = '1' else n_la_x1;
    w97 <= w96(9 downto 0);
    w98 <= "0";
    w99 <= w97 & w98;
    w100 <= w96(10 downto 10);
    w101 <= "0";
    w102 <= "1" when w100 = w101 else "0";
    w103 <= w99 when w102(0) = '1' else w96;
    w104 <= w95 & w102;
    w105 <= n_la_x3(9 downto 0);
    w106 <= w105(9 downto 4);
    with w106 select w107 <= "0000011" when "000000", "0001010" when "000001", "0010001" when "000010", "0010111" when "000011", "0011100" when "000100", "0100010" when "000101", "0100111" when "000110", "0101100" when "000111", "0110000" when "001000", "0110100" when "001001", "0111000" when "001010", "0111100" when "001011", "1000000" when "001100", "1000011" when "001101", "1000110" when "001110", "1001000" when "001111", "1001011" when "010000", "1001101" when "010001", "1001111" when "010010", "1010001" when "010011", "1010011" when "010100", "1010100" when "010101", "1010101" when "010110", "1010110" when "010111", "1010111" when "011000", "1010111" when "011001", "1011000" when "011010", "1011000" when "011011", "1011000" when "011100", "1011000" when "011101", "1011000" when "011110", "1010111" when "011111", "1010111" when "100000", "1010110" when "100001", "1010101" when "100010", "1010100" when "100011", "1010011" when "100100", "1010001" when "100101", "1010000" when "100110", "1001110" when "100111", "1001100" when "101000", "1001010" when "101001", "1001000" when "101010", "1000110" when "101011", "1000100" when "101100", "1000001" when "101101", "0111111" when "101110", "0111100" when "101111", "0111001" when "110000", "0110110" when "110001", "0110011" when "110010", "0110000" when "110011", "0101101" when "110100", "0101010" when "110101", "0100110" when "110110", "0100010" when "110111", "0011111" when "111000", "0011011" when "111001", "0010111" when "111010", "0010011" when "111011", "0001111" when "111100", "0001011" when "111101", "0000111" when "111110", "0000010" when "111111", (others => '0') when others;
    w108 <= w105(9 downto 7);
    w109 <= w105(3 downto 1);
    w110 <= w108 & w109;
    with w110 select w111 <= "101" when "000000", "110" when "000001", "111" when "000010", "000" when "000011", "000" when "000100", "001" when "000101", "010" when "000110", "011" when "000111", "110" when "001000", "111" when "001001", "111" when "001010", "000" when "001011", "000" when "001100", "001" when "001101", "001" when "001110", "010" when "001111", "111" when "010000", "000" when "010001", "000" when "010010", "000" when "010011", "000" when "010100", "000" when "010101", "000" when "010110", "001" when "010111", "000" when "011000", "000" when "011001", "000" when "011010", "000" when "011011", "000" when "011100", "000" when "011101", "000" when "011110", "000" when "011111", "001" when "100000", "000" when "100001", "000" when "100010", "000" when "100011", "000" when "100100", "000" when "100101", "000" when "100110", "111" when "100111", "001" when "101000", "001" when "101001", "000" when "101010", "000" when "101011", "000" when "101100", "000" when "101101", "111" when "101110", "111" when "101111", "001" when "110000", "001" when "110001", "001" when "110010", "000" when "110011", "000" when "110100", "111" when "110101", "111" when "110110", "111" when "110111", "010" when "111000", "001" when "111001", "001" when "111010", "000" when "111011", "000" when "111100", "111" when "111101", "111" when "111110", "110" when "111111", (others => '0') when others;
    w112 <= n_la_s1_d1 & n_la_s3;
    w113 <= not w112;
    w114 <= w113 & w105;
    w115 <= f_zx(n_la_k, 8) + f_sx(n_la_c, 8);
    w116 <= f_zx(n_la_v_d1, 16) + f_sx(n_la_kc, 16);
    w117 <= w116(13 downto 0);
    w118 <= "0";
    w119 <= (0 => p_av(12));
    w120 <= not w119;
    w121 <= w118 or w120;
    w122 <= n_la when w121(0) = '1' else n_ly;
    w123 <= f_zx(n_ly, 15) - f_zx(n_la_d1, 15);
    w124 <= "0";
    w125 <= n_lt(14 downto 14);
    w126 <= n_lt xor (14 downto 0 => w125(0));
    w127 <= w126(13 downto 0);
    w128 <= w127(13 downto 13);
    w129 <= "0" when w128 = 0 else "1";
    w130 <= (others => '0') when w124(0) = '1' else (others => '1') when w129(0) = '1' else f_zx(w127, 13);
    w131 <= n_an_m(12 downto 5);
    w132 <= n_an_r(4 downto 0);
    w133 <= n_an_m_d2(4 downto 0);
    w134 <= f_row(w132, '0', w133, '0', 10);
    w135 <= n_an_r_d1(15 downto 5);
    w136 <= n_an_i(9 downto 5);
    w137 <= f_zx(w135, 12) + f_zx(w136, 12);
    tk_s <= tk_e + tk_d;
    tk_dn <= '1' when tk_s(13) = '1' and tk_r /= 0 else '0';                  -- never below 0 (the start is a little rounded)
    tk_w <= tk_r when tk_s(13) = '1' else not tk_r;
    tk_v <= tk_s + signed((1 downto 0 => not tk_s(13)) & tk_w & "0");
    w138 <= "1000000000000";
    w139 <= "0";
    w140 <= n_an_q(11 downto 11);
    w141 <= n_an_q(11 downto 11);
    w142 <= not w141;
    w143 <= n_an_q(10 downto 0);
    w144 <= w139 & w140 & w142 & w143;
    w145 <= f_zx(w138, 12) - f_zx(w144, 12);
    w146 <= n_lt_d5(14 downto 14);
    w147 <= f_zx(w145, 13) when w146(0) = '1' else f_zx(w144, 13);
    w148 <= f_zx(n_an_t, 14);
    w149 <= n_dx_d14(11 downto 11);
    w150 <= w148 xor (13 downto 0 => w149(0));
    w151 <= w150(13 downto 13);
    w152 <= w151 xor w149;
    w153 <= w150(12 downto 0);
    w154 <= w152 & w153;
    w155 <= w154 xor (13 downto 0 => p_yn(0));
    w156 <= n_trk(1 downto 1);
    w157 <= n_trk(0 downto 0);
    r_ro_v <= (n_ro & "1") + (r_ro_i & r_ro_c);
    w158 <= n_an(13 downto 13);
    w159 <= not w158;
    w160 <= n_an(12 downto 4);
    w161 <= w159 & w160;
    w162 <= "0";
    w163 <= w161 when s_sp(0) = '1' else f_zx(w162, 10);
    w164 <= n_ro(18 downto 4);
    w165 <= f_zx(w164, 16) + f_zx(n_af, 16);
    w166 <= w165(14 downto 0);
    w167 <= n_es(14 downto 10);
    w168 <= not w167;
    w169 <= n_an_d2(13 downto 13);
    w170 <= not w169;
    w171 <= n_an_d2(12 downto 0);
    w172 <= w168 & w170 & w171;
    w173 <= w172(18 downto 2);
    w174 <= w173(13 downto 0);
    w175 <= f_zx(w174, 15) - p_tp;
    w176 <= w175(13 downto 0);
    w177 <= n_es_d1(14 downto 10);
    w178 <= not w177;
    w179 <= n_an_d3(13 downto 13);
    w180 <= not w179;
    w181 <= n_an_d3(12 downto 0);
    w182 <= w178 & w180 & w181;
    w183 <= w182(18 downto 6);
    w184 <= w182(18 downto 7);
    w185 <= f_zx(w183, 14) + f_zx(w184, 14);
    w186 <= w185(11 downto 0);
    w187 <= n_p2(11 downto 2);
    w188 <= n_p2(12 downto 12);
    w189 <= not w188;
    w190 <= w187 xor (9 downto 0 => w189(0));
    w191 <= f_sqr(w190, 0, 3, 15);
    w192 <= f_sqr(w190, 4, 9, 12);
    w193 <= f_zx(n_b1, 13) - p_t2;
    w194 <= w193(11 downto 0);
    w195 <= w194(11 downto 8);
    w196 <= n_sqx_1 & "00000000";
    w197 <= f_zx(n_sqx_0, 20) + w196;
    w198 <= n_es_d3(8 downto 0);
    w199 <= n_es_d3(9 downto 9);
    w200 <= w198 xor (8 downto 0 => w199(0));
    w201 <= n_es_d3(9 downto 9);
    w202 <= n_es_d3(14 downto 10);
    w203 <= w202(3 downto 0);
    w204 <= n_b2 when s_sp(0) = '1' else w203;
    w205 <= "1111111111";
    w206 <= n_sqx(19 downto 10);
    w207 <= w205 - w206;
    w208 <= "1";
    w209 <= "0";
    w210 <= w208 & w209 & n_bd_d23;
    w211 <= "0";
    w212 <= w211 & w202;
    w213 <= w210 when n_run(0) = '1' else w212;
    w214 <= p_am(3 downto 0);
    w215 <= f_row(n_sw, '0', w214, '0', 14);
    w216 <= p_am(6 downto 4);
    w217 <= f_row(n_sw, '0', w216, '0', 13);
    w218 <= n_xo(0 downto 0);
    w219 <= not w218;
    w220 <= (0 => p_av(28));
    w221 <= not w220;
    w222 <= w219 or w221;
    w223 <= n_mt when w222(0) = '1' else n_qh;
    w224 <= n_sm_1 & "0000";
    w225 <= f_zx(n_sm_0, 17) + w224;
    w226 <= w225(16 downto 4);
    w227 <= f_zx(n_sm, 14);
    w228 <= n_p2_d5(13 downto 13);
    w229 <= w227 xor (13 downto 0 => w228(0));
    w230 <= n_qh(15 downto 4);
    w231 <= "0";
    w232 <= "0";
    w233 <= w230 & w231 & w232;
    w234 <= w229 when s_sp(0) = '1' else w233;
    w235 <= f_zx(n_an_d9, 15) - f_zx(n_th, 15);
    w236 <= w235(13 downto 0);
    w237 <= "1" when n_fe_d3 < p_bw else "0";
    w238 <= n_an_d9(13 downto 7);
    w239 <= "1010011";
    w240 <= f_zx(w238, 8) - f_zx(w239, 8);
    w241 <= w240(6 downto 0);
    w242 <= n_an_d9(12 downto 7);
    w243 <= "1101";
    w244 <= f_zx(w242, 7) + f_zx(w243, 7);
    w245 <= w244(5 downto 0);
    w246 <= n_at(13 downto 12);
    w247 <= n_xox(0 downto 0);
    w248 <= f_zx(w246, 3) + f_zx(w247, 3);
    w249 <= w248(1 downto 0);
    w250 <= n_at(11 downto 0);
    w251 <= w249 & w250;
    w252 <= n_li(5 downto 1);
    w253 <= n_li(6 downto 6);
    w254 <= not n_eo_d4;
    w255 <= w253 xor w254;
    w256 <= w252 xor (4 downto 0 => w255(0));
    w257 <= n_lx(4 downto 0);
    w258 <= n_lx(5 downto 5);
    w259 <= w257 xor (4 downto 0 => w258(0));
    w260 <= w256 when n_zb(0) = '1' else w259;
    w261 <= n_at(9 downto 7);
    w262 <= "0";
    w263 <= "1" when w261 = f_zx(w262, 3) else "0";
    w264 <= n_at(5 downto 0);
    w265 <= n_at(6 downto 6);
    w266 <= not w265;
    w267 <= w264 xor (5 downto 0 => w266(0));
    w268 <= n_aq(11 downto 0);
    w269 <= n_aq(12 downto 12);
    w270 <= w268 xor (11 downto 0 => w269(0));
    w271 <= w270(11 downto 8);
    with w271 select w272 <= "0000000000" when "0000", "0001100100" when "0001", "0011001000" when "0010", "0100101001" when "0011", "0110000111" when "0100", "0111100010" when "0101", "1000111000" when "0110", "1010001001" when "0111", "1011010011" when "1000", "1100010111" when "1001", "1101010011" when "1010", "1110000110" when "1011", "1110110001" when "1100", "1111010011" when "1101", "1111101011" when "1110", "1111111010" when "1111", (others => '0') when others;
    w273 <= w270(11 downto 8);
    with w273 select w274 <= "1100100" when "0000", "1100011" when "0001", "1100001" when "0010", "1011111" when "0011", "1011011" when "0100", "1010110" when "0101", "1010001" when "0110", "1001010" when "0111", "1000011" when "1000", "0111100" when "1001", "0110100" when "1010", "0101011" when "1011", "0100010" when "1100", "0011000" when "1101", "0001111" when "1110", "0000101" when "1111", (others => '0') when others;
    w275 <= w270(7 downto 2);
    w276 <= n_aq(13 downto 13);
    w277 <= "1" when n_fe_d5 < f_zx(p_cu, 9) else "0";
    w278 <= n_fd & "0";
    w279 <= f_zx(n_fd, 7) when n_lg(0) = '1' else w278;
    w280 <= w279(6 downto 1);
    w281 <= n_qh_d3(3 downto 0);
    w282 <= "1" when w280 < f_zx(w281, 6) else "0";
    w283 <= not n_zb_d1;
    w284 <= n_eo_d5 and w283;
    w285 <= n_fe_d5(8 downto 4);
    w286 <= p_m2 when n_lg(0) = '1' else p_m1;
    w287 <= "1" when w285 < w286 else "0";
    w288 <= w284 and w287;
    w289 <= "1111";
    w290 <= "1" when w281 = w289 else "0";
    w291 <= w281(3 downto 3);
    w292 <= n_at_d1(7 downto 7);
    w293 <= w291 and w292;
    w294 <= w290 or w293;
    w295 <= not w294;
    w296 <= n_lg or w295;
    w297 <= w288 and w296;
    w298 <= n_sn_f(3 downto 0);
    w299 <= f_row(n_sn_s, '0', w298, '0', 11);
    w300 <= n_sn_f(5 downto 4);
    w301 <= f_row(n_sn_s, '0', w300, '0', 9);
    w302 <= n_mh and n_zn;
    w303 <= w302 and s_mk;
    w304 <= n_sn_m_1 & "0000";
    w305 <= f_zx(n_sn_m_0, 13) + w304;
    w306 <= w305(12 downto 6);
    w307 <= n_trk_d14(1 downto 1);
    w308 <= n_trk_d14(0 downto 0);
    r_rs_v <= (n_rs & "1") + (r_rs_i & r_rs_c);
    w309 <= f_zx(n_sn_a_d2, 11) + f_zx(n_sn_m, 11);
    w310 <= w309(9 downto 0);
    w311 <= n_rs(16 downto 5);
    w312 <= n_sn(3 downto 0);
    w313 <= f_row(w311, '0', w312, '0', 16);
    w314 <= n_sn(7 downto 4);
    w315 <= f_row(w311, '0', w314, '0', 16);
    w316 <= n_sn(9 downto 8);
    w317 <= f_row(w311, '0', w316, '0', 13);
    w318 <= n_pr_1 & "0000";
    w319 <= f_zx(n_pr_0, 20) + w318;
    w320 <= n_pr_2_d1 & "00000000";
    w321 <= f_zx(n_pr_s76, 22) + f_zx(w320, 22);
    w322 <= w321(21 downto 10);
    w323 <= n_pr(11 downto 2);
    w324 <= n_pr(11 downto 1);
    w325 <= f_zx(w323, 11) when s_sdv(0) = '1' else w324;
    w326 <= n_pr + f_zx(w325, 12);
    w327 <= f_zx(n_pr_d1, 13);
    w328 <= w327 xor (12 downto 0 => n_sn_n_d7(0));
    w329 <= "11111110000";
    w330 <= f_sx(w328, 14) + f_zx(w329, 14);
    w331 <= n_pr_d1(11 downto 4);
    w332 <= n_pr_d1(11 downto 2);
    w333 <= f_zx(w331, 10) when s_sdv(0) = '1' else w332;
    w334 <= f_zx(n_v0, 13) + f_zx(w333, 13);
    w335 <= f_zx(n_v1, 14);
    w336 <= w335 xor (13 downto 0 => n_sn_n_d8(0));
    w337 <= "11111110000";
    w338 <= w336 + f_zx(w337, 14);
    w339 <= n_xoxx(0 downto 0);
    w340 <= n_u0_d1 when w339(0) = '1' else n_u0;
    w341 <= w340(13 downto 1);
    w342 <= n_v2_d1 when w339(0) = '1' else n_v2;
    w343 <= w342(13 downto 1);
    w344 <= "11";
    w345 <= n_xoxxx(0 downto 0);
    w346 <= "1100";
    w347 <= f_zx(w344, 3) when w345(0) = '1' else f_sx(w346, 3);
    w348 <= (n_uu & "1") + (f_sx(w347, 13) & w345);
    w349 <= w348(13 downto 1);
    w350 <= "11";
    w351 <= w345 xor s_lp;
    w352 <= "1100";
    w353 <= f_zx(w350, 3) when w351(0) = '1' else f_sx(w352, 3);
    w354 <= (n_vv & "1") + (f_sx(w353, 13) & w351);
    w355 <= w354(13 downto 1);
    w356 <= n_uu(12 downto 1);
    w357 <= "11";
    w358 <= n_xoxxxx(1 downto 1);
    w359 <= "11000";
    w360 <= f_sx(w357, 4) when w358(0) = '1' else f_sx(w359, 4);
    w361 <= (w356 & "1") + (f_sx(w360, 12) & w358);
    w362 <= w361(12 downto 1);
    w363 <= n_vv(12 downto 2);
    w364 <= "101";
    w365 <= w358 xor s_lp;
    w366 <= "10110";
    w367 <= f_sx(w364, 5) when w365(0) = '1' else w366;
    w368 <= (w363 & "1") + (f_sx(w367, 11) & w365);
    w369 <= w368(11 downto 1);
    w370 <= n_c_v(11 downto 0);
    w371 <= w370(10 downto 5);
    w372 <= not w371;
    w373 <= w370(11 downto 11);
    w374 <= w370(4 downto 4);
    w375 <= f_zx(w371, 7) + f_zx(w374, 7);
    w376 <= w375(5 downto 0);
    w377 <= w372 when w373(0) = '1' else w376;
    w378 <= not w376;
    w379 <= w378 when w373(0) = '1' else w371;
    w380 <= "0";
    w381 <= w370(10 downto 4);
    w382 <= "1111111";
    w383 <= "1" when w381 = w382 else "0";
    w384 <= w370(3 downto 0);
    w385 <= f_zx(w380, 4) when w383(0) = '1' else w384;
    w386 <= w374 xor w373;
    w387 <= w385 xor (3 downto 0 => w386(0));
    w388 <= "1";
    w389 <= w387 & w388;
    w390 <= n_c_u(11 downto 0);
    w391 <= w390(10 downto 5);
    w392 <= not w391;
    w393 <= w390(11 downto 11);
    w394 <= w390(4 downto 4);
    w395 <= f_zx(w391, 7) + f_zx(w394, 7);
    w396 <= w395(5 downto 0);
    w397 <= w392 when w393(0) = '1' else w396;
    w398 <= not w396;
    w399 <= w398 when w393(0) = '1' else w391;
    w400 <= "0";
    w401 <= w390(10 downto 4);
    w402 <= "1111111";
    w403 <= "1" when w401 = w402 else "0";
    w404 <= w390(3 downto 0);
    w405 <= f_zx(w400, 4) when w403(0) = '1' else w404;
    w406 <= w394 xor w393;
    w407 <= w405 xor (3 downto 0 => w406(0));
    w408 <= "1";
    w409 <= w407 & w408;
    w410 <= n_c_cv(9 downto 0);
    w411 <= w410(8 downto 5);
    w412 <= not w411;
    w413 <= w410(9 downto 9);
    w414 <= w410(4 downto 4);
    w415 <= f_zx(w411, 5) + f_zx(w414, 5);
    w416 <= w415(3 downto 0);
    w417 <= w412 when w413(0) = '1' else w416;
    w418 <= not w416;
    w419 <= w418 when w413(0) = '1' else w411;
    w420 <= "0";
    w421 <= w410(8 downto 4);
    w422 <= "11111";
    w423 <= "1" when w421 = w422 else "0";
    w424 <= w410(3 downto 0);
    w425 <= f_zx(w420, 4) when w423(0) = '1' else w424;
    w426 <= w414 xor w413;
    w427 <= w425 xor (3 downto 0 => w426(0));
    w428 <= "1";
    w429 <= w427 & w428;
    w430 <= n_c_cu(10 downto 0);
    w431 <= w430(9 downto 5);
    w432 <= not w431;
    w433 <= w430(10 downto 10);
    w434 <= w430(4 downto 4);
    w435 <= f_zx(w431, 6) + f_zx(w434, 6);
    w436 <= w435(4 downto 0);
    w437 <= w432 when w433(0) = '1' else w436;
    w438 <= not w436;
    w439 <= w438 when w433(0) = '1' else w431;
    w440 <= "0";
    w441 <= w430(9 downto 4);
    w442 <= "111111";
    w443 <= "1" when w441 = w442 else "0";
    w444 <= w430(3 downto 0);
    w445 <= f_zx(w440, 4) when w443(0) = '1' else w444;
    w446 <= w434 xor w433;
    w447 <= w445 xor (3 downto 0 => w446(0));
    w448 <= "1";
    w449 <= w447 & w448;
    a_sr0 <= n_c_ve;
    a_sc0 <= n_c_ue;
    a_sc1 <= n_c_uo;
    a_sr1 <= n_c_vo;
    a_cr0 <= n_c_qe;
    a_cc0 <= n_c_pe;
    w450 <= n_xoxxxxx(0 downto 0);
    a_cc1 <= n_c_po;
    a_cr1 <= n_c_qo;
    w451 <= f_zx(n_st01, 5) - f_zx(n_st00, 5);
    w452 <= f_zx(n_st11, 5) - f_zx(n_st10, 5);
    w453 <= f_sx(n_sc01, 5) - f_sx(n_sc00, 5);
    w454 <= f_sx(n_sc11, 5) - f_sx(n_sc10, 5);
    w455 <= f_row(n_l_yd0, '1', n_c_uf_d3, '0', 10);
    w456 <= w455(9 downto 1);
    w457 <= f_row(n_l_yd1, '1', n_c_uf_d3, '0', 10);
    w458 <= w457(9 downto 1);
    w459 <= f_row(n_l_cd0, '1', n_c_pf_d3, '0', 10);
    w460 <= w459(9 downto 1);
    w461 <= f_row(n_l_cd1, '1', n_c_pf_d3, '0', 10);
    w462 <= w461(9 downto 1);
    w463 <= n_st00_d2 & "0000";
    w464 <= f_zx(w463, 10) + f_sx(n_l_ym0, 10);
    w465 <= w464(7 downto 0);
    w466 <= n_st10_d2 & "0000";
    w467 <= f_zx(w466, 10) + f_sx(n_l_ym1, 10);
    w468 <= w467(7 downto 0);
    w469 <= n_sc00_d2 & "0000";
    w470 <= f_sx(w469, 10) + f_sx(n_l_cm0, 10);
    w471 <= w470(7 downto 0);
    w472 <= n_sc10_d2 & "0000";
    w473 <= f_sx(w472, 10) + f_sx(n_l_cm1, 10);
    w474 <= w473(7 downto 0);
    w475 <= n_zb_d18 & n_lv_d17;
    with w475 select w476 <= "11111" when "000000", "11110" when "000001", "11100" when "000010", "11001" when "000011", "10110" when "000100", "10010" when "000101", "01111" when "000110", "01100" when "000111", "01001" when "001000", "00110" when "001001", "00100" when "001010", "00011" when "001011", "00010" when "001100", "00001" when "001101", "00001" when "001110", "00000" when "001111", "00000" when "010000", "00000" when "010001", "00000" when "010010", "00000" when "010011", "00000" when "010100", "00000" when "010101", "00000" when "010110", "00000" when "010111", "00000" when "011000", "00000" when "011001", "00000" when "011010", "00000" when "011011", "00000" when "011100", "00000" when "011101", "00000" when "011110", "00000" when "011111", "11111" when "100000", "11111" when "100001", "11110" when "100010", "11101" when "100011", "11100" when "100100", "11011" when "100101", "11001" when "100110", "10111" when "100111", "10101" when "101000", "10010" when "101001", "10000" when "101010", "01101" when "101011", "01010" when "101100", "01000" when "101101", "00101" when "101110", "00010" when "101111", "00000" when "110000", "00000" when "110001", "00000" when "110010", "00000" when "110011", "00000" when "110100", "00000" when "110101", "00000" when "110110", "00000" when "110111", "00000" when "111000", "00000" when "111001", "00000" when "111010", "00000" when "111011", "00000" when "111100", "00000" when "111101", "00000" when "111110", "00000" when "111111", (others => '0') when others;
    w477 <= p_ks when n_zb_d18(0) = '1' else p_kx;
    w478 <= f_zx(n_l_yh1, 9) - f_zx(n_l_yh0, 9);
    w479 <= f_sx(n_l_ch1, 9) - f_sx(n_l_ch0, 9);
    w480 <= n_kk(3 downto 0);
    w481 <= f_row(n_tb, '0', w480, '0', 9);
    w482 <= n_kk(4 downto 4);
    w483 <= f_row(n_tb, '0', w482, '0', 5);
    w484 <= n_c_vf_d6(2 downto 0);
    w485 <= f_row(n_l_ye, '1', w484, '0', 12);
    w486 <= n_c_vf_d6(4 downto 3);
    w487 <= f_row(n_l_ye, '1', w486, '0', 11);
    w488 <= n_c_qf_d6(2 downto 0);
    w489 <= f_row(n_l_ce, '1', w488, '0', 12);
    w490 <= n_c_qf_d6(4 downto 3);
    w491 <= f_row(n_l_ce, '1', w490, '0', 11);
    w492 <= n_ml_1 & "0000";
    w493 <= f_zx(n_ml_0, 10) + f_zx(w492, 10);
    with n_lv_d19 select w494 <= "101101" when "00000", "101101" when "00001", "101101" when "00010", "101101" when "00011", "101101" when "00100", "101101" when "00101", "101101" when "00110", "101101" when "00111", "101101" when "01000", "101101" when "01001", "101101" when "01010", "101101" when "01011", "101101" when "01100", "101101" when "01101", "101101" when "01110", "101101" when "01111", "101011" when "10000", "101001" when "10001", "100110" when "10010", "100011" when "10011", "100001" when "10100", "011111" when "10101", "011100" when "10110", "011010" when "10111", "011000" when "11000", "010110" when "11001", "010101" when "11010", "010100" when "11011", "010011" when "11100", "010010" when "11101", "010001" when "11110", "010001" when "11111", (others => '0') when others;
    w495 <= n_l_yg_1 & "000";
    w496 <= f_sx(n_l_yg_0, 14) + w495;
    w497 <= w496(13 downto 5);
    w498 <= n_l_cg_1 & "000";
    w499 <= f_sx(n_l_cg_0, 14) + w498;
    w500 <= w499(13 downto 5);
    w501 <= n_xoxxxxxx(0 downto 0);
    w502 <= n_mt when w501(0) = '1' else n_mt_d1;
    w503 <= n_ml(9 downto 6);
    w504 <= p_g0 + f_zx(w503, 7);
    w505 <= f_zx(n_gb, 7) when n_zb_d21(0) = '1' else w504;
    w506 <= n_ml(9 downto 2);
    w507 <= "0";
    w508 <= w506 when n_zb_d21(0) = '1' else f_zx(w507, 8);
    w509 <= f_zx(n_l_yh0_d3, 10) + f_sx(n_l_yg, 10);
    w510 <= w509(7 downto 0);
    w511 <= f_sx(n_l_ch0_d3, 10) + f_sx(n_l_cg, 10);
    w512 <= w511(7 downto 0);
    w513 <= n_cw(10 downto 6);
    w514 <= n_xoxxxxxxx(0 downto 0);
    w515 <= n_cw(15 downto 11);
    w516 <= w513 when w514(0) = '1' else w515;
    w517 <= n_gl & "0";
    w518 <= f_zx(n_gl, 8) when n_cut_d20(0) = '1' else w517;
    w519 <= w518(7 downto 1);
    w520 <= n_l_c(7 downto 3);
    w521 <= n_cw_d1(0 downto 0);
    w522 <= f_sx(w520, 8) when w521(0) = '1' else n_l_c;
    w523 <= n_l_y(7 downto 3);
    w524 <= n_ta(3 downto 0);
    w525 <= f_row(w523, '0', w524, '0', 9);
    w526 <= n_ta(4 downto 4);
    w527 <= f_row(w523, '0', w526, '1', 6);
    w528 <= n_gm(3 downto 0);
    w529 <= f_row(n_l_y, '0', w528, '0', 12);
    w530 <= n_gm(6 downto 4);
    w531 <= f_row(n_l_y, '0', w530, '0', 11);
    w532 <= n_yt_1 & "0000";
    w533 <= f_zx(n_yt_0, 10) + w532;
    w534 <= w533(9 downto 1);
    w535 <= n_sh_y_1 & "0000";
    w536 <= f_zx(n_sh_y_0, 15) + w535;
    w537 <= w536(14 downto 6);
    w538 <= f_sx(n_k0_d1, 10) + f_sx(n_yt, 10);
    w539 <= "0" when w538(9 downto 7) = 0 or w538(9 downto 7) = 7 else "1";
    w540 <= f_sx(w538, 8) when w539 = "0" else w538(9) & (6 downto 0 => not w538(9));
    w541 <= "0";
    w542 <= f_zx(n_sh_y, 10) + f_zx(n_sl_d3, 10);
    w543 <= w542(9 downto 8);
    w544 <= "0" when w543 = 0 else "1";
    w545 <= (others => '0') when w541(0) = '1' else (others => '1') when w544(0) = '1' else f_zx(w542, 8);
    w546 <= n_gm_d3(6 downto 1);
    w547 <= w546(3 downto 0);
    w548 <= f_row(n_k1, '1', w547, '0', 12);
    w549 <= w546(5 downto 4);
    w550 <= f_row(n_k1, '1', w549, '0', 10);
    w551 <= "11100110";
    w552 <= w551 when n_ma_d23(0) = '1' else n_sh_ys;
    w553 <= (0 => p_av(57));
    w554 <= w552 when w553(0) = '1' else n_ye;
    w555 <= n_sh_c_1 & "0000";
    w556 <= f_sx(n_sh_c_0, 14) + w555;
    w557 <= w556(13 downto 5);
    w558 <= "0" when n_sh_c(8 downto 7) = 0 or n_sh_c(8 downto 7) = 3 else "1";
    w559 <= f_sx(n_sh_c, 8) when w558 = "0" else n_sh_c(8) & (6 downto 0 => not n_sh_c(8));
    w560 <= "0";
    w561 <= f_zx(w560, 8) when n_ma_d26(0) = '1' else n_sh_cs;
    w562 <= (0 => p_av(61));
    w563 <= n_ke when w562(0) = '1' else n_z_k_d1;
    w564 <= (0 => p_av(64));
    w565 <= n_ye_d6 when w564(0) = '1' else n_ye_d5;
    w566 <= (0 => p_av(65));
    w567 <= n_z_k_d3 when w566(0) = '1' else n_z_k_d1;
    w568 <= f_zx(n_ye_d5, 9) + f_zx(n_z_l, 9);
    w569 <= f_sx(n_z_k, 9) + f_sx(n_z_m, 9);
    w570 <= n_ye_d7 & "0";
    w571 <= f_zx(n_z_a, 10) + f_zx(w570, 10);
    w572 <= n_z_k_d3 & "0";
    w573 <= f_sx(n_z_ca, 10) + f_sx(w572, 10);
    w574 <= w573(9 downto 3);
    w575 <= f_sx(w574, 8);
    w576 <= n_z_s & "0";
    w577 <= f_zx(w576, 12) + f_zx(n_z_s, 12);
    w578 <= n_z_s(9 downto 1);
    w579 <= n_z_3 & "0";
    w580 <= w579 + f_zx(n_z_0, 13);
    w581 <= "1000000000";
    w582 <= w580 + f_zx(w581, 13);
    w583 <= w582(12 downto 3);
    w584 <= (0 => p_av(67));
    w585 <= "1000000";
    w586 <= w583 when w584(0) = '1' else f_zx(w585, 10);
    w587 <= n_xoxxxxxxxx(0 downto 0);
    w588 <= f_sx(n_z_c_d2, 7) when w587(0) = '1' else f_sx(n_z_c_d1, 7);
    w589 <= f_sx(w588, 8);
    w590 <= w589(7 downto 7);
    w591 <= not w590;
    w592 <= w589(6 downto 0);
    w593 <= "0";
    w594 <= "0";
    w595 <= w591 & w592 & w593 & w594;
    w596 <= "1000000000";
    w597 <= w595 when w584(0) = '1' else w596;
    w598 <= f_sx(n_z_c_d1, 7) when w587(0) = '1' else f_sx(n_z_c, 7);
    w599 <= f_sx(w598, 8);
    w600 <= w599(7 downto 7);
    w601 <= not w600;
    w602 <= w599(6 downto 0);
    w603 <= "0";
    w604 <= "0";
    w605 <= w601 & w602 & w603 & w604;
    w606 <= "1000000000";
    w607 <= w605 when w584(0) = '1' else w606;

    p_pipe : process(clk)
    begin
        if rising_edge(clk) then
            if o_sh = '1' then p_sh <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_sy = '1' then p_sy <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_cam = '1' then p_cam <= f_put(c_a, 5, 0); end if;
            if o_e0 = '1' then p_e0 <= f_put(c_a, 12, 0); end if;
            if o_r0 = '1' then p_r0 <= f_put(c_a, 11, 0); end if;
            if o_ya = '1' then p_ya <= f_put(c_a, 11, 0); end if;
            if o_yn = '1' then p_yn <= f_put(c_a, 1, 0); end if;
            if o_t2 = '1' then p_t2 <= f_put(c_a(17 downto 4), 13, 0); end if;
            if o_tp = '1' then p_tp <= f_put(c_a, 15, 0); end if;
            if o_am = '1' then p_am <= f_put(c_a, 7, 0); end if;
            if o_bw = '1' then p_bw <= f_put(c_a, 9, 0); end if;
            if o_cu = '1' then p_cu <= f_put(c_a, 6, 0); end if;
            if o_ks = '1' then p_ks <= f_put(c_a, 5, 0); end if;
            if o_kx = '1' then p_kx <= f_put(c_a, 5, 0); end if;
            if o_g0 = '1' then p_g0 <= f_put(c_a, 7, 0); end if;
            if o_m2 = '1' then p_m2 <= f_put(c_a, 5, 0); end if;
            if o_m1 = '1' then p_m1 <= f_put(c_a, 5, 0); end if;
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
            if p_ax(6) = '1' then n_dx <= n_dx + 2; elsif s_sd = '1' then n_dx <= to_unsigned(4096 - 723, 12); elsif s_md = '1' then n_dx <= to_unsigned(4096 - 1283, 12); else n_dx <= to_unsigned(4096 - 1923, 12); end if;
            n_dx_d1 <= n_dx;
            n_dx_d2 <= n_dx_d1;
            n_dx_d3 <= n_dx_d2;
            n_dx_d4 <= n_dx_d3;
            n_dx_d5 <= n_dx_d4;
            n_dx_d6 <= n_dx_d5;
            n_dx_d7 <= n_dx_d6;
            n_dx_d8 <= n_dx_d7;
            n_dx_d9 <= n_dx_d8;
            n_dx_d10 <= n_dx_d9;
            n_dx_d11 <= n_dx_d10;
            n_dx_d12 <= n_dx_d11;
            n_dx_d13 <= n_dx_d12;
            n_dx_d14 <= n_dx_d13;
            n_xl <= w74;
            n_la_x1 <= w88;
            n_la_s1 <= w89;
            n_la_s1_d1 <= n_la_s1;
            n_la_x3 <= w103;
            n_la_s3 <= w104;
            n_la_k <= w107;
            n_la_c <= w111;
            n_la_v <= w114;
            n_la_v_d1 <= n_la_v;
            n_la_kc <= w115;
            n_la <= w117;
            n_la_d1 <= n_la;
            n_ly <= w122;
            n_lt <= w123;
            n_lt_d1 <= n_lt;
            n_lt_d2 <= n_lt_d1;
            n_lt_d3 <= n_lt_d2;
            n_lt_d4 <= n_lt_d3;
            n_lt_d5 <= n_lt_d4;
            n_an_m <= w130;
            n_an_m_d1 <= n_an_m;
            n_an_m_d2 <= n_an_m_d1;
            q_an_r <= unsigned(C_an_r(to_integer(w131)));
            n_an_r <= q_an_r;
            n_an_r_d1 <= n_an_r;
            n_an_i <= w134;
            n_an_q <= w137;
            n_trk <= "00";
            if p_ax(20) = '1' then
                tk_d <= tk_d + 2;
                if tk_s(13) = '1' or tk_v(13) = '0' then tk_e <= tk_v; else tk_e <= tk_s; end if;
                if tk_dn = '1' then tk_r <= tk_r - 1; elsif tk_v(13) = '0' then tk_r <= tk_r + 1; end if;
                n_trk <= (not tk_s(13) and not tk_v(13)) & tk_dn;
            else
                tk_e <= signed("00" & p_e0); tk_r <= p_r0;
                if s_sd = '1' then tk_d <= to_signed(-722, 13); elsif s_md = '1' then tk_d <= to_signed(-1282, 13); else tk_d <= to_signed(-1922, 13); end if;
            end if;
            n_trk_d1 <= n_trk;
            n_trk_d2 <= n_trk_d1;
            n_trk_d3 <= n_trk_d2;
            n_trk_d4 <= n_trk_d3;
            n_trk_d5 <= n_trk_d4;
            n_trk_d6 <= n_trk_d5;
            n_trk_d7 <= n_trk_d6;
            n_trk_d8 <= n_trk_d7;
            n_trk_d9 <= n_trk_d8;
            n_trk_d10 <= n_trk_d9;
            n_trk_d11 <= n_trk_d10;
            n_trk_d12 <= n_trk_d11;
            n_trk_d13 <= n_trk_d12;
            n_trk_d14 <= n_trk_d13;
            n_an_t <= w147;
            n_an <= w155;
            n_an_d1 <= n_an;
            n_an_d2 <= n_an_d1;
            n_an_d3 <= n_an_d2;
            n_an_d4 <= n_an_d3;
            n_an_d5 <= n_an_d4;
            n_an_d6 <= n_an_d5;
            n_an_d7 <= n_an_d6;
            n_an_d8 <= n_an_d7;
            n_an_d9 <= n_an_d8;
            if o_ro_s = '1' then r_ro_s <= f_put(c_a, 10, 0); end if;
            r_ro_l <= o_ro_0;
            r_ro_e <= w156(0) or w157(0);
            r_ro_c <= w157(0);
            if o_ro_0 = '1' then r_ro_i <= f_put(c_a, 19, 5); else r_ro_i <= f_zx(r_ro_s, 19) xor (18 downto 0 => w157(0)); end if;
            if o_ro_0 = '1' then n_ro <= (others => '0'); elsif r_ro_l = '1' or r_ro_e = '1' then n_ro <= r_ro_v(19 downto 1); end if;
            n_af <= w163;
            n_es <= w166;
            n_es_d1 <= n_es;
            n_es_d2 <= n_es_d1;
            n_es_d3 <= n_es_d2;
            n_p2 <= w176;
            n_p2_d1 <= n_p2;
            n_p2_d2 <= n_p2_d1;
            n_p2_d3 <= n_p2_d2;
            n_p2_d4 <= n_p2_d3;
            n_p2_d5 <= n_p2_d4;
            n_b1 <= w186;
            n_sqx_0 <= w191;
            n_sqx_1 <= w192;
            if p_ax(26) = '0' and p_ax(25) = '1' then n_run <= "0"; else n_run <= not n_run; end if;
            n_b2 <= w195;
            n_sqx <= w197;
            n_fe <= w200;
            n_fe_d1 <= n_fe;
            n_fe_d2 <= n_fe_d1;
            n_fe_d3 <= n_fe_d2;
            n_fe_d4 <= n_fe_d3;
            n_fe_d5 <= n_fe_d4;
            n_eo <= w201;
            n_eo_d1 <= n_eo;
            n_eo_d2 <= n_eo_d1;
            n_eo_d3 <= n_eo_d2;
            n_eo_d4 <= n_eo_d3;
            n_eo_d5 <= n_eo_d4;
            n_bd <= w204;
            n_bd_d1 <= n_bd;
            n_bd_d2 <= n_bd_d1;
            n_bd_d3 <= n_bd_d2;
            n_bd_d4 <= n_bd_d3;
            n_bd_d5 <= n_bd_d4;
            n_bd_d6 <= n_bd_d5;
            n_bd_d7 <= n_bd_d6;
            n_bd_d8 <= n_bd_d7;
            n_bd_d9 <= n_bd_d8;
            n_bd_d10 <= n_bd_d9;
            n_bd_d11 <= n_bd_d10;
            n_bd_d12 <= n_bd_d11;
            n_bd_d13 <= n_bd_d12;
            n_bd_d14 <= n_bd_d13;
            n_bd_d15 <= n_bd_d14;
            n_bd_d16 <= n_bd_d15;
            n_bd_d17 <= n_bd_d16;
            n_bd_d18 <= n_bd_d17;
            n_bd_d19 <= n_bd_d18;
            n_bd_d20 <= n_bd_d19;
            n_bd_d21 <= n_bd_d20;
            n_bd_d22 <= n_bd_d21;
            n_bd_d23 <= n_bd_d22;
            n_sw <= w207;
            if o_mt_a = '1' then a_mt <= f_put(c_a, 6, 0); end if;
            if o_mt_d = '1' then r_mt(to_integer(a_mt)) <= std_logic_vector(c_a(15 downto 0)); end if;
            q_mt <= unsigned(r_mt(to_integer(w213)));
            n_mt <= q_mt;
            n_mt_d1 <= n_mt;
            if p_ax(28) = '1' then
                n_xo <= n_xo + 1;
            else
                n_xo <= to_unsigned(2, 2);
            end if;
            n_sm_0 <= w215;
            n_sm_1 <= w217;
            n_qh <= w223;
            n_qh_d1 <= n_qh;
            n_qh_d2 <= n_qh_d1;
            n_qh_d3 <= n_qh_d2;
            n_sm <= w226;
            n_th <= w234;
            n_at <= w236;
            n_at_d1 <= n_at;
            if p_ax(31) = '1' then
                n_xox <= n_xox + 1;
            else
                n_xox <= to_unsigned(2, 2);
            end if;
            n_zb <= w237;
            n_zb_d1 <= n_zb;
            n_zb_d2 <= n_zb_d1;
            n_zb_d3 <= n_zb_d2;
            n_zb_d4 <= n_zb_d3;
            n_zb_d5 <= n_zb_d4;
            n_zb_d6 <= n_zb_d5;
            n_zb_d7 <= n_zb_d6;
            n_zb_d8 <= n_zb_d7;
            n_zb_d9 <= n_zb_d8;
            n_zb_d10 <= n_zb_d9;
            n_zb_d11 <= n_zb_d10;
            n_zb_d12 <= n_zb_d11;
            n_zb_d13 <= n_zb_d12;
            n_zb_d14 <= n_zb_d13;
            n_zb_d15 <= n_zb_d14;
            n_zb_d16 <= n_zb_d15;
            n_zb_d17 <= n_zb_d16;
            n_zb_d18 <= n_zb_d17;
            n_zb_d19 <= n_zb_d18;
            n_zb_d20 <= n_zb_d19;
            n_zb_d21 <= n_zb_d20;
            n_li <= w241;
            n_lx <= w245;
            n_aq <= w251;
            n_lv <= w260;
            n_lv_d1 <= n_lv;
            n_lv_d2 <= n_lv_d1;
            n_lv_d3 <= n_lv_d2;
            n_lv_d4 <= n_lv_d3;
            n_lv_d5 <= n_lv_d4;
            n_lv_d6 <= n_lv_d5;
            n_lv_d7 <= n_lv_d6;
            n_lv_d8 <= n_lv_d7;
            n_lv_d9 <= n_lv_d8;
            n_lv_d10 <= n_lv_d9;
            n_lv_d11 <= n_lv_d10;
            n_lv_d12 <= n_lv_d11;
            n_lv_d13 <= n_lv_d12;
            n_lv_d14 <= n_lv_d13;
            n_lv_d15 <= n_lv_d14;
            n_lv_d16 <= n_lv_d15;
            n_lv_d17 <= n_lv_d16;
            n_lv_d18 <= n_lv_d17;
            n_lv_d19 <= n_lv_d18;
            n_lg <= w263;
            n_fd <= w267;
            n_sn_a <= w272;
            n_sn_a_d1 <= n_sn_a;
            n_sn_a_d2 <= n_sn_a_d1;
            n_sn_s <= w274;
            n_sn_f <= w275;
            n_sn_n <= w276;
            n_sn_n_d1 <= n_sn_n;
            n_sn_n_d2 <= n_sn_n_d1;
            n_sn_n_d3 <= n_sn_n_d2;
            n_sn_n_d4 <= n_sn_n_d3;
            n_sn_n_d5 <= n_sn_n_d4;
            n_sn_n_d6 <= n_sn_n_d5;
            n_sn_n_d7 <= n_sn_n_d6;
            n_sn_n_d8 <= n_sn_n_d7;
            n_cut <= w277;
            n_cut_d1 <= n_cut;
            n_cut_d2 <= n_cut_d1;
            n_cut_d3 <= n_cut_d2;
            n_cut_d4 <= n_cut_d3;
            n_cut_d5 <= n_cut_d4;
            n_cut_d6 <= n_cut_d5;
            n_cut_d7 <= n_cut_d6;
            n_cut_d8 <= n_cut_d7;
            n_cut_d9 <= n_cut_d8;
            n_cut_d10 <= n_cut_d9;
            n_cut_d11 <= n_cut_d10;
            n_cut_d12 <= n_cut_d11;
            n_cut_d13 <= n_cut_d12;
            n_cut_d14 <= n_cut_d13;
            n_cut_d15 <= n_cut_d14;
            n_cut_d16 <= n_cut_d15;
            n_cut_d17 <= n_cut_d16;
            n_cut_d18 <= n_cut_d17;
            n_cut_d19 <= n_cut_d18;
            n_cut_d20 <= n_cut_d19;
            n_mh <= w282;
            n_zn <= w297;
            n_sn_m_0 <= w299;
            n_sn_m_1 <= w301;
            n_ma <= w303;
            n_ma_d1 <= n_ma;
            n_ma_d2 <= n_ma_d1;
            n_ma_d3 <= n_ma_d2;
            n_ma_d4 <= n_ma_d3;
            n_ma_d5 <= n_ma_d4;
            n_ma_d6 <= n_ma_d5;
            n_ma_d7 <= n_ma_d6;
            n_ma_d8 <= n_ma_d7;
            n_ma_d9 <= n_ma_d8;
            n_ma_d10 <= n_ma_d9;
            n_ma_d11 <= n_ma_d10;
            n_ma_d12 <= n_ma_d11;
            n_ma_d13 <= n_ma_d12;
            n_ma_d14 <= n_ma_d13;
            n_ma_d15 <= n_ma_d14;
            n_ma_d16 <= n_ma_d15;
            n_ma_d17 <= n_ma_d16;
            n_ma_d18 <= n_ma_d17;
            n_ma_d19 <= n_ma_d18;
            n_ma_d20 <= n_ma_d19;
            n_ma_d21 <= n_ma_d20;
            n_ma_d22 <= n_ma_d21;
            n_ma_d23 <= n_ma_d22;
            n_ma_d24 <= n_ma_d23;
            n_ma_d25 <= n_ma_d24;
            n_ma_d26 <= n_ma_d25;
            n_sn_m <= w306;
            if o_rs_s = '1' then r_rs_s <= f_put(c_a, 8, 0); end if;
            r_rs_l <= o_rs_0;
            r_rs_e <= w307(0) or w308(0);
            r_rs_c <= w308(0);
            if o_rs_0 = '1' then r_rs_i <= f_put(c_a, 17, 3); else r_rs_i <= f_zx(r_rs_s, 17) xor (16 downto 0 => w308(0)); end if;
            if o_rs_0 = '1' then n_rs <= (others => '0'); elsif r_rs_l = '1' or r_rs_e = '1' then n_rs <= r_rs_v(17 downto 1); end if;
            n_sn <= w310;
            n_pr_0 <= w313;
            n_pr_1 <= w315;
            n_pr_2 <= w317;
            n_pr_2_d1 <= n_pr_2;
            n_pr_s76 <= w319;
            n_pr <= w322;
            n_pr_d1 <= n_pr;
            n_v0 <= w326;
            n_u0 <= w330;
            n_u0_d1 <= n_u0;
            n_v1 <= w334;
            n_v2 <= w338;
            n_v2_d1 <= n_v2;
            if p_ax(42) = '1' then
                n_xoxx <= n_xoxx + 1;
            else
                n_xoxx <= to_unsigned(2, 2);
            end if;
            n_uu <= w341;
            n_vv <= w343;
            if p_ax(43) = '1' then
                n_xoxxx <= n_xoxxx + 1;
            else
                n_xoxxx <= to_unsigned(2, 2);
            end if;
            if p_ax(43) = '1' then
                n_xoxxxx <= n_xoxxxx + 1;
            else
                n_xoxxxx <= to_unsigned(2, 2);
            end if;
            n_c_u <= w349;
            n_c_v <= w355;
            n_c_cu <= w362;
            n_c_cv <= w369;
            n_c_ve <= w377;
            n_c_vo <= w379;
            n_c_vf <= w389;
            n_c_vf_d1 <= n_c_vf;
            n_c_vf_d2 <= n_c_vf_d1;
            n_c_vf_d3 <= n_c_vf_d2;
            n_c_vf_d4 <= n_c_vf_d3;
            n_c_vf_d5 <= n_c_vf_d4;
            n_c_vf_d6 <= n_c_vf_d5;
            n_c_ue <= w397;
            n_c_uo <= w399;
            n_c_uf <= w409;
            n_c_uf_d1 <= n_c_uf;
            n_c_uf_d2 <= n_c_uf_d1;
            n_c_uf_d3 <= n_c_uf_d2;
            n_c_qe <= w417;
            n_c_qo <= w419;
            n_c_qf <= w429;
            n_c_qf_d1 <= n_c_qf;
            n_c_qf_d2 <= n_c_qf_d1;
            n_c_qf_d3 <= n_c_qf_d2;
            n_c_qf_d4 <= n_c_qf_d3;
            n_c_qf_d5 <= n_c_qf_d4;
            n_c_qf_d6 <= n_c_qf_d5;
            n_c_pe <= w437;
            n_c_po <= w439;
            n_c_pf <= w449;
            n_c_pf_d1 <= n_c_pf;
            n_c_pf_d2 <= n_c_pf_d1;
            n_c_pf_d3 <= n_c_pf_d2;
            if p_ax(46) = '1' then
                n_xoxxxxx <= n_xoxxxxx + 1;
            else
                n_xoxxxxx <= to_unsigned(2, 2);
            end if;
            if h_s(0) = '0' then n_st00 <= unsigned(q_s00); end if;
            n_st00_d1 <= n_st00;
            n_st00_d2 <= n_st00_d1;
            if h_s(1) = '0' then n_st01 <= unsigned(q_s01); end if;
            if h_s(2) = '0' then n_st10 <= unsigned(q_s10); end if;
            n_st10_d1 <= n_st10;
            n_st10_d2 <= n_st10_d1;
            if h_s(3) = '0' then n_st11 <= unsigned(q_s11); end if;
            if h_c(0) = '0' and w450(0) = '1' then n_sc00 <= unsigned(q_c00(3 downto 0)); elsif h_c(0) = '0' and w450(0) = '0' then n_sc00 <= unsigned(q_c00(7 downto 4)); end if;
            n_sc00_d1 <= n_sc00;
            n_sc00_d2 <= n_sc00_d1;
            if h_c(1) = '0' and w450(0) = '1' then n_sc01 <= unsigned(q_c01(3 downto 0)); elsif h_c(1) = '0' and w450(0) = '0' then n_sc01 <= unsigned(q_c01(7 downto 4)); end if;
            if h_c(2) = '0' and w450(0) = '1' then n_sc10 <= unsigned(q_c10(3 downto 0)); elsif h_c(2) = '0' and w450(0) = '0' then n_sc10 <= unsigned(q_c10(7 downto 4)); end if;
            n_sc10_d1 <= n_sc10;
            n_sc10_d2 <= n_sc10_d1;
            if h_c(3) = '0' and w450(0) = '1' then n_sc11 <= unsigned(q_c11(3 downto 0)); elsif h_c(3) = '0' and w450(0) = '0' then n_sc11 <= unsigned(q_c11(7 downto 4)); end if;
            n_l_yd0 <= w451;
            n_l_yd1 <= w452;
            n_l_cd0 <= w453;
            n_l_cd1 <= w454;
            n_l_ym0 <= w456;
            n_l_ym1 <= w458;
            n_l_cm0 <= w460;
            n_l_cm1 <= w462;
            n_l_yh0 <= w465;
            n_l_yh0_d1 <= n_l_yh0;
            n_l_yh0_d2 <= n_l_yh0_d1;
            n_l_yh0_d3 <= n_l_yh0_d2;
            n_l_yh1 <= w468;
            n_l_ch0 <= w471;
            n_l_ch0_d1 <= n_l_ch0;
            n_l_ch0_d2 <= n_l_ch0_d1;
            n_l_ch0_d3 <= n_l_ch0_d2;
            n_l_ch1 <= w474;
            n_tb <= w476;
            n_kk <= w477;
            n_l_ye <= w478;
            n_l_ce <= w479;
            n_ml_0 <= w481;
            n_ml_1 <= w483;
            n_l_yg_0 <= w485;
            n_l_yg_1 <= w487;
            n_l_cg_0 <= w489;
            n_l_cg_1 <= w491;
            if p_ax(52) = '1' then
                n_xoxxxxxx <= n_xoxxxxxx + 1;
            else
                n_xoxxxxxx <= to_unsigned(2, 2);
            end if;
            n_ml <= w493;
            n_gb <= w494;
            n_l_yg <= w497;
            n_l_cg <= w500;
            n_cw <= w502;
            n_cw_d1 <= n_cw;
            if p_ax(53) = '1' then
                n_xoxxxxxxx <= n_xoxxxxxxx + 1;
            else
                n_xoxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_gl <= w505;
            n_sl <= w508;
            n_sl_d1 <= n_sl;
            n_sl_d2 <= n_sl_d1;
            n_sl_d3 <= n_sl_d2;
            n_l_y <= w510;
            n_l_c <= w512;
            n_ta <= w516;
            n_gm <= w519;
            n_gm_d1 <= n_gm;
            n_gm_d2 <= n_gm_d1;
            n_gm_d3 <= n_gm_d2;
            n_k0 <= w522;
            n_k0_d1 <= n_k0;
            n_yt_0 <= w525;
            n_yt_1 <= w527;
            n_sh_y_0 <= w529;
            n_sh_y_1 <= w531;
            n_yt <= w534;
            n_sh_y <= w537;
            n_k1 <= w540;
            n_sh_ys <= w545;
            n_sh_c_0 <= w548;
            n_sh_c_1 <= w550;
            n_ye <= w554;
            n_ye_d1 <= n_ye;
            n_ye_d2 <= n_ye_d1;
            n_ye_d3 <= n_ye_d2;
            n_ye_d4 <= n_ye_d3;
            n_ye_d5 <= n_ye_d4;
            n_ye_d6 <= n_ye_d5;
            n_ye_d7 <= n_ye_d6;
            n_sh_c <= w557;
            n_sh_cs <= w559;
            n_ke <= w561;
            n_z_k <= w563;
            n_z_k_d1 <= n_z_k;
            n_z_k_d2 <= n_z_k_d1;
            n_z_k_d3 <= n_z_k_d2;
            n_z_l <= w565;
            n_z_m <= w567;
            n_z_a <= w568;
            n_z_ca <= w569;
            n_z_s <= w571;
            n_z_c <= w575;
            n_z_c_d1 <= n_z_c;
            n_z_c_d2 <= n_z_c_d1;
            n_z_3 <= w577;
            n_z_0 <= w578;
            if p_ax(67) = '1' then
                n_xoxxxxxxxx <= n_xoxxxxxxxx + 1;
            else
                n_xoxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_oy <= w586;
            n_ou <= w597;
            n_ov <= w607;
        end if;
    end process;

    data_out.y       <= std_logic_vector(n_oy);
    data_out.u       <= std_logic_vector(n_ou);
    data_out.v       <= std_logic_vector(n_ov);
    data_out.avid    <= p_av(C_T);
    data_out.field_n <= s_syo(2);
    data_out.vsync_n <= s_syo(1);
    data_out.hsync_n <= s_syo(0);

end architecture safecracker;
