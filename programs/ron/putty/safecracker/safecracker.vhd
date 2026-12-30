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
-- Latency: 68 clocks in every mode. processing_delay_clks = 68.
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

    constant C_PROCESSING_DELAY_CLKS : natural := 68;
    constant C_T  : natural := 64;    -- the pipeline's last clock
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
        x"70F8", x"70F8", x"7134", x"3FFC", x"3FFC", x"3FFC", x"3FFC", x"0000",  -- 912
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
    signal n_xl : unsigned(10 downto 0) := (others => '0');
    signal w36 : unsigned(0 downto 0);
    signal w37 : unsigned(11 downto 0);
    signal w38 : unsigned(10 downto 0);
    signal w39 : unsigned(0 downto 0);
    signal w40 : unsigned(10 downto 0);
    signal n_s_y : unsigned(7 downto 0) := (others => '0');
    signal w41 : unsigned(3 downto 0);
    signal w42 : unsigned(7 downto 0);
    signal w43 : unsigned(6 downto 0);
    signal w44 : unsigned(7 downto 0);
    signal w45 : unsigned(8 downto 0);
    signal w46 : unsigned(8 downto 0);
    signal w47 : unsigned(7 downto 0);
    signal w48 : unsigned(7 downto 0);
    signal w49 : unsigned(7 downto 0);
    signal n_s_y_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_s_y_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_s_y_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_s_c : unsigned(6 downto 0) := (others => '0');
    signal w50 : unsigned(0 downto 0);
    signal w51 : unsigned(0 downto 0);
    signal w52 : unsigned(6 downto 0);
    signal w53 : unsigned(6 downto 0);
    signal w54 : unsigned(7 downto 0);
    signal w55 : unsigned(7 downto 0);
    signal w56 : unsigned(6 downto 0);
    signal w57 : unsigned(6 downto 0);
    signal n_s_c_d1 : unsigned(6 downto 0) := (others => '0');
    signal n_s_c_d2 : unsigned(6 downto 0) := (others => '0');
    signal n_s_c_d3 : unsigned(6 downto 0) := (others => '0');
    signal n_la_x1 : unsigned(10 downto 0) := (others => '0');
    signal w58 : unsigned(2 downto 0);
    signal w59 : unsigned(7 downto 0);
    signal w60 : unsigned(10 downto 0);
    signal w61 : unsigned(7 downto 0);
    signal w62 : unsigned(0 downto 0);
    signal w63 : unsigned(0 downto 0);
    signal w64 : unsigned(10 downto 0);
    signal w65 : unsigned(6 downto 0);
    signal w66 : unsigned(3 downto 0);
    signal w67 : unsigned(10 downto 0);
    signal w68 : unsigned(3 downto 0);
    signal w69 : unsigned(0 downto 0);
    signal w70 : unsigned(0 downto 0);
    signal w71 : unsigned(10 downto 0);
    signal n_la_s1 : unsigned(1 downto 0) := (others => '0');
    signal w72 : unsigned(1 downto 0);
    signal n_la_s1_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_x_dy : unsigned(8 downto 0) := (others => '0');
    signal w73 : unsigned(8 downto 0);
    signal n_x_dy_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_x_dc : unsigned(8 downto 0) := (others => '0');
    signal w74 : unsigned(8 downto 0);
    signal n_x_dc_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_la_x3 : unsigned(10 downto 0) := (others => '0');
    signal w75 : unsigned(8 downto 0);
    signal w76 : unsigned(1 downto 0);
    signal w77 : unsigned(10 downto 0);
    signal w78 : unsigned(1 downto 0);
    signal w79 : unsigned(0 downto 0);
    signal w80 : unsigned(0 downto 0);
    signal w81 : unsigned(10 downto 0);
    signal w82 : unsigned(9 downto 0);
    signal w83 : unsigned(0 downto 0);
    signal w84 : unsigned(10 downto 0);
    signal w85 : unsigned(0 downto 0);
    signal w86 : unsigned(0 downto 0);
    signal w87 : unsigned(0 downto 0);
    signal w88 : unsigned(10 downto 0);
    signal n_la_s3 : unsigned(1 downto 0) := (others => '0');
    signal w89 : unsigned(1 downto 0);
    signal n_x_my : unsigned(12 downto 0) := (others => '0');
    signal w90 : unsigned(3 downto 0);
    signal w91 : unsigned(12 downto 0);
    signal n_x_mc : unsigned(12 downto 0) := (others => '0');
    signal w92 : unsigned(3 downto 0);
    signal w93 : unsigned(12 downto 0);
    signal n_la_k : unsigned(6 downto 0) := (others => '0');
    signal w94 : unsigned(9 downto 0);
    signal w95 : unsigned(5 downto 0);
    signal w96 : unsigned(6 downto 0);
    signal n_la_c : unsigned(2 downto 0) := (others => '0');
    signal w97 : unsigned(2 downto 0);
    signal w98 : unsigned(2 downto 0);
    signal w99 : unsigned(5 downto 0);
    signal w100 : unsigned(2 downto 0);
    signal n_la_v : unsigned(13 downto 0) := (others => '0');
    signal w101 : unsigned(3 downto 0);
    signal w102 : unsigned(3 downto 0);
    signal w103 : unsigned(13 downto 0);
    signal n_la_v_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_x_ty : unsigned(8 downto 0) := (others => '0');
    signal w104 : unsigned(12 downto 0);
    signal w105 : unsigned(0 downto 0);
    signal w106 : unsigned(12 downto 0);
    signal w107 : unsigned(8 downto 0);
    signal n_x_tc : unsigned(8 downto 0) := (others => '0');
    signal w108 : unsigned(12 downto 0);
    signal w109 : unsigned(0 downto 0);
    signal w110 : unsigned(12 downto 0);
    signal w111 : unsigned(8 downto 0);
    signal n_la_kc : unsigned(7 downto 0) := (others => '0');
    signal w112 : unsigned(7 downto 0);
    signal n_x_wy : unsigned(7 downto 0) := (others => '0');
    signal w113 : unsigned(9 downto 0);
    signal w114 : unsigned(7 downto 0);
    signal n_x_wc : unsigned(7 downto 0) := (others => '0');
    signal w115 : unsigned(8 downto 0);
    signal w116 : unsigned(7 downto 0);
    signal n_la : unsigned(13 downto 0) := (others => '0');
    signal w117 : unsigned(15 downto 0);
    signal w118 : unsigned(13 downto 0);
    signal n_la_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_ly : unsigned(13 downto 0) := (others => '0');
    signal w119 : unsigned(0 downto 0);
    signal w120 : unsigned(0 downto 0);
    signal w121 : unsigned(0 downto 0);
    signal w122 : unsigned(0 downto 0);
    signal w123 : unsigned(13 downto 0);
    signal n_lt : unsigned(14 downto 0) := (others => '0');
    signal w124 : unsigned(14 downto 0);
    signal n_lt_d1 : unsigned(14 downto 0) := (others => '0');
    signal n_lt_d2 : unsigned(14 downto 0) := (others => '0');
    signal n_lt_d3 : unsigned(14 downto 0) := (others => '0');
    signal n_lt_d4 : unsigned(14 downto 0) := (others => '0');
    signal n_lt_d5 : unsigned(14 downto 0) := (others => '0');
    signal n_an_m : unsigned(12 downto 0) := (others => '0');
    signal w125 : unsigned(0 downto 0);
    signal w126 : unsigned(0 downto 0);
    signal w127 : unsigned(14 downto 0);
    signal w128 : unsigned(13 downto 0);
    signal w129 : unsigned(0 downto 0);
    signal w130 : unsigned(0 downto 0);
    signal w131 : unsigned(12 downto 0);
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
    signal w132 : unsigned(7 downto 0);
    signal n_an_r_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_an_i : unsigned(9 downto 0) := (others => '0');
    signal w133 : unsigned(4 downto 0);
    signal w134 : unsigned(4 downto 0);
    signal w135 : unsigned(9 downto 0);
    signal n_an_q : unsigned(11 downto 0) := (others => '0');
    signal w136 : unsigned(10 downto 0);
    signal w137 : unsigned(4 downto 0);
    signal w138 : unsigned(11 downto 0);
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
    signal w139 : unsigned(12 downto 0);
    signal w140 : unsigned(0 downto 0);
    signal w141 : unsigned(0 downto 0);
    signal w142 : unsigned(0 downto 0);
    signal w143 : unsigned(0 downto 0);
    signal w144 : unsigned(10 downto 0);
    signal w145 : unsigned(13 downto 0);
    signal w146 : unsigned(11 downto 0);
    signal w147 : unsigned(0 downto 0);
    signal w148 : unsigned(12 downto 0);
    signal n_an : unsigned(13 downto 0) := (others => '0');
    signal w149 : unsigned(13 downto 0);
    signal w150 : unsigned(0 downto 0);
    signal w151 : unsigned(13 downto 0);
    signal w152 : unsigned(0 downto 0);
    signal w153 : unsigned(0 downto 0);
    signal w154 : unsigned(12 downto 0);
    signal w155 : unsigned(13 downto 0);
    signal w156 : unsigned(13 downto 0);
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
    signal w157 : unsigned(0 downto 0);
    signal w158 : unsigned(0 downto 0);
    signal r_ro_s : unsigned(9 downto 0) := (others => '0');
    signal r_ro_i : unsigned(18 downto 0) := (others => '0');
    signal r_ro_v : unsigned(19 downto 0);
    signal r_ro_e, r_ro_c, r_ro_l : std_logic := '0';
    signal n_af : unsigned(9 downto 0) := (others => '0');
    signal w159 : unsigned(0 downto 0);
    signal w160 : unsigned(0 downto 0);
    signal w161 : unsigned(8 downto 0);
    signal w162 : unsigned(9 downto 0);
    signal w163 : unsigned(0 downto 0);
    signal w164 : unsigned(9 downto 0);
    signal n_es : unsigned(14 downto 0) := (others => '0');
    signal w165 : unsigned(14 downto 0);
    signal w166 : unsigned(15 downto 0);
    signal w167 : unsigned(14 downto 0);
    signal n_es_d1 : unsigned(14 downto 0) := (others => '0');
    signal n_es_d2 : unsigned(14 downto 0) := (others => '0');
    signal n_es_d3 : unsigned(14 downto 0) := (others => '0');
    signal n_p2 : unsigned(13 downto 0) := (others => '0');
    signal w168 : unsigned(4 downto 0);
    signal w169 : unsigned(4 downto 0);
    signal w170 : unsigned(0 downto 0);
    signal w171 : unsigned(0 downto 0);
    signal w172 : unsigned(12 downto 0);
    signal w173 : unsigned(18 downto 0);
    signal w174 : unsigned(16 downto 0);
    signal w175 : unsigned(13 downto 0);
    signal w176 : unsigned(14 downto 0);
    signal w177 : unsigned(13 downto 0);
    signal n_p2_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_p2_d2 : unsigned(13 downto 0) := (others => '0');
    signal n_p2_d3 : unsigned(13 downto 0) := (others => '0');
    signal n_p2_d4 : unsigned(13 downto 0) := (others => '0');
    signal n_p2_d5 : unsigned(13 downto 0) := (others => '0');
    signal n_b1 : unsigned(11 downto 0) := (others => '0');
    signal w178 : unsigned(4 downto 0);
    signal w179 : unsigned(4 downto 0);
    signal w180 : unsigned(0 downto 0);
    signal w181 : unsigned(0 downto 0);
    signal w182 : unsigned(12 downto 0);
    signal w183 : unsigned(18 downto 0);
    signal w184 : unsigned(12 downto 0);
    signal w185 : unsigned(11 downto 0);
    signal w186 : unsigned(13 downto 0);
    signal w187 : unsigned(11 downto 0);
    signal n_sqx_0 : unsigned(14 downto 0) := (others => '0');
    signal w188 : unsigned(9 downto 0);
    signal w189 : unsigned(0 downto 0);
    signal w190 : unsigned(0 downto 0);
    signal w191 : unsigned(9 downto 0);
    signal w192 : unsigned(14 downto 0);
    signal n_sqx_1 : unsigned(11 downto 0) := (others => '0');
    signal w193 : unsigned(11 downto 0);
    signal n_run : unsigned(0 downto 0) := (others => '0');
    signal n_b2 : unsigned(3 downto 0) := (others => '0');
    signal w194 : unsigned(12 downto 0);
    signal w195 : unsigned(11 downto 0);
    signal w196 : unsigned(3 downto 0);
    signal n_sqx : unsigned(19 downto 0) := (others => '0');
    signal w197 : unsigned(19 downto 0);
    signal w198 : unsigned(19 downto 0);
    signal n_fe : unsigned(8 downto 0) := (others => '0');
    signal w199 : unsigned(8 downto 0);
    signal w200 : unsigned(0 downto 0);
    signal w201 : unsigned(8 downto 0);
    signal n_fe_d1 : unsigned(8 downto 0) := (others => '0');
    signal n_fe_d2 : unsigned(8 downto 0) := (others => '0');
    signal n_fe_d3 : unsigned(8 downto 0) := (others => '0');
    signal n_fe_d4 : unsigned(8 downto 0) := (others => '0');
    signal n_fe_d5 : unsigned(8 downto 0) := (others => '0');
    signal n_eo : unsigned(0 downto 0) := (others => '0');
    signal w202 : unsigned(0 downto 0);
    signal n_eo_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_eo_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_eo_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_eo_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_eo_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_bd : unsigned(3 downto 0) := (others => '0');
    signal w203 : unsigned(4 downto 0);
    signal w204 : unsigned(3 downto 0);
    signal w205 : unsigned(3 downto 0);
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
    signal w206 : unsigned(9 downto 0);
    signal w207 : unsigned(9 downto 0);
    signal w208 : unsigned(9 downto 0);
    signal n_mt : unsigned(15 downto 0) := (others => '0');
    type t_mt is array (0 to 63) of std_logic_vector(15 downto 0);
    signal r_mt : t_mt := (others => (others => '0'));
    attribute no_rw_check of r_mt : signal is true;
    signal q_mt : unsigned(15 downto 0) := (others => '0');
    signal a_mt : unsigned(5 downto 0) := (others => '0');
    signal w209 : unsigned(0 downto 0);
    signal w210 : unsigned(0 downto 0);
    signal w211 : unsigned(5 downto 0);
    signal w212 : unsigned(0 downto 0);
    signal w213 : unsigned(5 downto 0);
    signal w214 : unsigned(5 downto 0);
    signal n_mt_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_xox : unsigned(1 downto 0) := (others => '0');
    signal n_sm_0 : unsigned(13 downto 0) := (others => '0');
    signal w215 : unsigned(3 downto 0);
    signal w216 : unsigned(13 downto 0);
    signal n_sm_1 : unsigned(12 downto 0) := (others => '0');
    signal w217 : unsigned(2 downto 0);
    signal w218 : unsigned(12 downto 0);
    signal n_qh : unsigned(15 downto 0) := (others => '0');
    signal w219 : unsigned(0 downto 0);
    signal w220 : unsigned(0 downto 0);
    signal w221 : unsigned(0 downto 0);
    signal w222 : unsigned(0 downto 0);
    signal w223 : unsigned(0 downto 0);
    signal w224 : unsigned(15 downto 0);
    signal n_qh_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_qh_d2 : unsigned(15 downto 0) := (others => '0');
    signal n_qh_d3 : unsigned(15 downto 0) := (others => '0');
    signal n_sm : unsigned(12 downto 0) := (others => '0');
    signal w225 : unsigned(16 downto 0);
    signal w226 : unsigned(16 downto 0);
    signal w227 : unsigned(12 downto 0);
    signal n_th : unsigned(13 downto 0) := (others => '0');
    signal w228 : unsigned(13 downto 0);
    signal w229 : unsigned(0 downto 0);
    signal w230 : unsigned(13 downto 0);
    signal w231 : unsigned(11 downto 0);
    signal w232 : unsigned(0 downto 0);
    signal w233 : unsigned(0 downto 0);
    signal w234 : unsigned(13 downto 0);
    signal w235 : unsigned(13 downto 0);
    signal n_at : unsigned(13 downto 0) := (others => '0');
    signal w236 : unsigned(14 downto 0);
    signal w237 : unsigned(13 downto 0);
    signal n_at_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_xoxx : unsigned(1 downto 0) := (others => '0');
    signal n_zb : unsigned(0 downto 0) := (others => '0');
    signal w238 : unsigned(0 downto 0);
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
    signal w239 : unsigned(6 downto 0);
    signal w240 : unsigned(6 downto 0);
    signal w241 : unsigned(7 downto 0);
    signal w242 : unsigned(6 downto 0);
    signal n_lx : unsigned(5 downto 0) := (others => '0');
    signal w243 : unsigned(5 downto 0);
    signal w244 : unsigned(3 downto 0);
    signal w245 : unsigned(6 downto 0);
    signal w246 : unsigned(5 downto 0);
    signal n_aq : unsigned(13 downto 0) := (others => '0');
    signal w247 : unsigned(1 downto 0);
    signal w248 : unsigned(0 downto 0);
    signal w249 : unsigned(2 downto 0);
    signal w250 : unsigned(1 downto 0);
    signal w251 : unsigned(11 downto 0);
    signal w252 : unsigned(13 downto 0);
    signal n_lv : unsigned(4 downto 0) := (others => '0');
    signal w253 : unsigned(4 downto 0);
    signal w254 : unsigned(0 downto 0);
    signal w255 : unsigned(0 downto 0);
    signal w256 : unsigned(0 downto 0);
    signal w257 : unsigned(4 downto 0);
    signal w258 : unsigned(4 downto 0);
    signal w259 : unsigned(0 downto 0);
    signal w260 : unsigned(4 downto 0);
    signal w261 : unsigned(4 downto 0);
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
    signal w262 : unsigned(2 downto 0);
    signal w263 : unsigned(0 downto 0);
    signal w264 : unsigned(0 downto 0);
    signal n_fd : unsigned(5 downto 0) := (others => '0');
    signal w265 : unsigned(5 downto 0);
    signal w266 : unsigned(0 downto 0);
    signal w267 : unsigned(0 downto 0);
    signal w268 : unsigned(5 downto 0);
    signal n_sn_a : unsigned(9 downto 0) := (others => '0');
    signal w269 : unsigned(11 downto 0);
    signal w270 : unsigned(0 downto 0);
    signal w271 : unsigned(11 downto 0);
    signal w272 : unsigned(3 downto 0);
    signal w273 : unsigned(9 downto 0);
    signal n_sn_a_d1 : unsigned(9 downto 0) := (others => '0');
    signal n_sn_a_d2 : unsigned(9 downto 0) := (others => '0');
    signal n_sn_s : unsigned(6 downto 0) := (others => '0');
    signal w274 : unsigned(3 downto 0);
    signal w275 : unsigned(6 downto 0);
    signal n_sn_f : unsigned(5 downto 0) := (others => '0');
    signal w276 : unsigned(5 downto 0);
    signal n_sn_n : unsigned(0 downto 0) := (others => '0');
    signal w277 : unsigned(0 downto 0);
    signal n_sn_n_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_sn_n_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_sn_n_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_sn_n_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_sn_n_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_sn_n_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_sn_n_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_sn_n_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_cut : unsigned(0 downto 0) := (others => '0');
    signal w278 : unsigned(0 downto 0);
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
    signal w279 : unsigned(6 downto 0);
    signal w280 : unsigned(6 downto 0);
    signal w281 : unsigned(5 downto 0);
    signal w282 : unsigned(3 downto 0);
    signal w283 : unsigned(0 downto 0);
    signal n_zn : unsigned(0 downto 0) := (others => '0');
    signal w284 : unsigned(0 downto 0);
    signal w285 : unsigned(0 downto 0);
    signal w286 : unsigned(4 downto 0);
    signal w287 : unsigned(4 downto 0);
    signal w288 : unsigned(0 downto 0);
    signal w289 : unsigned(0 downto 0);
    signal w290 : unsigned(3 downto 0);
    signal w291 : unsigned(0 downto 0);
    signal w292 : unsigned(0 downto 0);
    signal w293 : unsigned(0 downto 0);
    signal w294 : unsigned(0 downto 0);
    signal w295 : unsigned(0 downto 0);
    signal w296 : unsigned(0 downto 0);
    signal w297 : unsigned(0 downto 0);
    signal w298 : unsigned(0 downto 0);
    signal n_sn_m_0 : unsigned(10 downto 0) := (others => '0');
    signal w299 : unsigned(3 downto 0);
    signal w300 : unsigned(10 downto 0);
    signal n_sn_m_1 : unsigned(8 downto 0) := (others => '0');
    signal w301 : unsigned(1 downto 0);
    signal w302 : unsigned(8 downto 0);
    signal n_ma : unsigned(0 downto 0) := (others => '0');
    signal w303 : unsigned(0 downto 0);
    signal w304 : unsigned(0 downto 0);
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
    signal w305 : unsigned(12 downto 0);
    signal w306 : unsigned(12 downto 0);
    signal w307 : unsigned(6 downto 0);
    signal n_rs : unsigned(16 downto 0) := (others => '0');
    signal w308 : unsigned(0 downto 0);
    signal w309 : unsigned(0 downto 0);
    signal r_rs_s : unsigned(7 downto 0) := (others => '0');
    signal r_rs_i : unsigned(16 downto 0) := (others => '0');
    signal r_rs_v : unsigned(17 downto 0);
    signal r_rs_e, r_rs_c, r_rs_l : std_logic := '0';
    signal n_sn : unsigned(9 downto 0) := (others => '0');
    signal w310 : unsigned(10 downto 0);
    signal w311 : unsigned(9 downto 0);
    signal n_pr_0 : unsigned(15 downto 0) := (others => '0');
    signal w312 : unsigned(11 downto 0);
    signal w313 : unsigned(3 downto 0);
    signal w314 : unsigned(15 downto 0);
    signal n_pr_1 : unsigned(15 downto 0) := (others => '0');
    signal w315 : unsigned(3 downto 0);
    signal w316 : unsigned(15 downto 0);
    signal n_pr_2 : unsigned(12 downto 0) := (others => '0');
    signal w317 : unsigned(1 downto 0);
    signal w318 : unsigned(12 downto 0);
    signal n_pr_2_d1 : unsigned(12 downto 0) := (others => '0');
    signal n_pr_s76 : unsigned(19 downto 0) := (others => '0');
    signal w319 : unsigned(19 downto 0);
    signal w320 : unsigned(19 downto 0);
    signal n_pr : unsigned(11 downto 0) := (others => '0');
    signal w321 : unsigned(20 downto 0);
    signal w322 : unsigned(21 downto 0);
    signal w323 : unsigned(11 downto 0);
    signal n_pr_d1 : unsigned(11 downto 0) := (others => '0');
    signal n_v0 : unsigned(11 downto 0) := (others => '0');
    signal w324 : unsigned(9 downto 0);
    signal w325 : unsigned(10 downto 0);
    signal w326 : unsigned(10 downto 0);
    signal w327 : unsigned(11 downto 0);
    signal n_u0 : unsigned(13 downto 0) := (others => '0');
    signal w328 : unsigned(12 downto 0);
    signal w329 : unsigned(12 downto 0);
    signal w330 : unsigned(10 downto 0);
    signal w331 : unsigned(13 downto 0);
    signal n_u0_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_v1 : unsigned(12 downto 0) := (others => '0');
    signal w332 : unsigned(7 downto 0);
    signal w333 : unsigned(9 downto 0);
    signal w334 : unsigned(9 downto 0);
    signal w335 : unsigned(12 downto 0);
    signal n_v2 : unsigned(13 downto 0) := (others => '0');
    signal w336 : unsigned(13 downto 0);
    signal w337 : unsigned(13 downto 0);
    signal w338 : unsigned(10 downto 0);
    signal w339 : unsigned(13 downto 0);
    signal n_v2_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_xoxxx : unsigned(1 downto 0) := (others => '0');
    signal n_uu : unsigned(12 downto 0) := (others => '0');
    signal w340 : unsigned(0 downto 0);
    signal w341 : unsigned(13 downto 0);
    signal w342 : unsigned(12 downto 0);
    signal n_vv : unsigned(12 downto 0) := (others => '0');
    signal w343 : unsigned(13 downto 0);
    signal w344 : unsigned(12 downto 0);
    signal n_xoxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_xoxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_c_u : unsigned(12 downto 0) := (others => '0');
    signal w345 : unsigned(1 downto 0);
    signal w346 : unsigned(0 downto 0);
    signal w347 : unsigned(3 downto 0);
    signal w348 : unsigned(2 downto 0);
    signal w349 : unsigned(13 downto 0);
    signal w350 : unsigned(12 downto 0);
    signal n_c_v : unsigned(12 downto 0) := (others => '0');
    signal w351 : unsigned(1 downto 0);
    signal w352 : unsigned(0 downto 0);
    signal w353 : unsigned(3 downto 0);
    signal w354 : unsigned(2 downto 0);
    signal w355 : unsigned(13 downto 0);
    signal w356 : unsigned(12 downto 0);
    signal n_c_cu : unsigned(11 downto 0) := (others => '0');
    signal w357 : unsigned(11 downto 0);
    signal w358 : unsigned(1 downto 0);
    signal w359 : unsigned(0 downto 0);
    signal w360 : unsigned(4 downto 0);
    signal w361 : unsigned(3 downto 0);
    signal w362 : unsigned(12 downto 0);
    signal w363 : unsigned(11 downto 0);
    signal n_c_cv : unsigned(10 downto 0) := (others => '0');
    signal w364 : unsigned(10 downto 0);
    signal w365 : unsigned(2 downto 0);
    signal w366 : unsigned(0 downto 0);
    signal w367 : unsigned(4 downto 0);
    signal w368 : unsigned(4 downto 0);
    signal w369 : unsigned(11 downto 0);
    signal w370 : unsigned(10 downto 0);
    signal n_c_ve : unsigned(5 downto 0) := (others => '0');
    signal w371 : unsigned(11 downto 0);
    signal w372 : unsigned(5 downto 0);
    signal w373 : unsigned(5 downto 0);
    signal w374 : unsigned(0 downto 0);
    signal w375 : unsigned(0 downto 0);
    signal w376 : unsigned(6 downto 0);
    signal w377 : unsigned(5 downto 0);
    signal w378 : unsigned(5 downto 0);
    signal n_c_vo : unsigned(5 downto 0) := (others => '0');
    signal w379 : unsigned(5 downto 0);
    signal w380 : unsigned(5 downto 0);
    signal n_c_vf : unsigned(4 downto 0) := (others => '0');
    signal w381 : unsigned(0 downto 0);
    signal w382 : unsigned(6 downto 0);
    signal w383 : unsigned(6 downto 0);
    signal w384 : unsigned(0 downto 0);
    signal w385 : unsigned(3 downto 0);
    signal w386 : unsigned(3 downto 0);
    signal w387 : unsigned(0 downto 0);
    signal w388 : unsigned(3 downto 0);
    signal w389 : unsigned(0 downto 0);
    signal w390 : unsigned(4 downto 0);
    signal n_c_vf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_ue : unsigned(5 downto 0) := (others => '0');
    signal w391 : unsigned(11 downto 0);
    signal w392 : unsigned(5 downto 0);
    signal w393 : unsigned(5 downto 0);
    signal w394 : unsigned(0 downto 0);
    signal w395 : unsigned(0 downto 0);
    signal w396 : unsigned(6 downto 0);
    signal w397 : unsigned(5 downto 0);
    signal w398 : unsigned(5 downto 0);
    signal n_c_uo : unsigned(5 downto 0) := (others => '0');
    signal w399 : unsigned(5 downto 0);
    signal w400 : unsigned(5 downto 0);
    signal n_c_uf : unsigned(4 downto 0) := (others => '0');
    signal w401 : unsigned(0 downto 0);
    signal w402 : unsigned(6 downto 0);
    signal w403 : unsigned(6 downto 0);
    signal w404 : unsigned(0 downto 0);
    signal w405 : unsigned(3 downto 0);
    signal w406 : unsigned(3 downto 0);
    signal w407 : unsigned(0 downto 0);
    signal w408 : unsigned(3 downto 0);
    signal w409 : unsigned(0 downto 0);
    signal w410 : unsigned(4 downto 0);
    signal n_c_uf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qe : unsigned(3 downto 0) := (others => '0');
    signal w411 : unsigned(9 downto 0);
    signal w412 : unsigned(3 downto 0);
    signal w413 : unsigned(3 downto 0);
    signal w414 : unsigned(0 downto 0);
    signal w415 : unsigned(0 downto 0);
    signal w416 : unsigned(4 downto 0);
    signal w417 : unsigned(3 downto 0);
    signal w418 : unsigned(3 downto 0);
    signal n_c_qo : unsigned(3 downto 0) := (others => '0');
    signal w419 : unsigned(3 downto 0);
    signal w420 : unsigned(3 downto 0);
    signal n_c_qf : unsigned(4 downto 0) := (others => '0');
    signal w421 : unsigned(0 downto 0);
    signal w422 : unsigned(4 downto 0);
    signal w423 : unsigned(4 downto 0);
    signal w424 : unsigned(0 downto 0);
    signal w425 : unsigned(3 downto 0);
    signal w426 : unsigned(3 downto 0);
    signal w427 : unsigned(0 downto 0);
    signal w428 : unsigned(3 downto 0);
    signal w429 : unsigned(0 downto 0);
    signal w430 : unsigned(4 downto 0);
    signal n_c_qf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pe : unsigned(4 downto 0) := (others => '0');
    signal w431 : unsigned(10 downto 0);
    signal w432 : unsigned(4 downto 0);
    signal w433 : unsigned(4 downto 0);
    signal w434 : unsigned(0 downto 0);
    signal w435 : unsigned(0 downto 0);
    signal w436 : unsigned(5 downto 0);
    signal w437 : unsigned(4 downto 0);
    signal w438 : unsigned(4 downto 0);
    signal n_c_po : unsigned(4 downto 0) := (others => '0');
    signal w439 : unsigned(4 downto 0);
    signal w440 : unsigned(4 downto 0);
    signal n_c_pf : unsigned(4 downto 0) := (others => '0');
    signal w441 : unsigned(0 downto 0);
    signal w442 : unsigned(5 downto 0);
    signal w443 : unsigned(5 downto 0);
    signal w444 : unsigned(0 downto 0);
    signal w445 : unsigned(3 downto 0);
    signal w446 : unsigned(3 downto 0);
    signal w447 : unsigned(0 downto 0);
    signal w448 : unsigned(3 downto 0);
    signal w449 : unsigned(0 downto 0);
    signal w450 : unsigned(4 downto 0);
    signal n_c_pf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_xoxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_st00 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st01 : unsigned(3 downto 0) := (others => '0');
    signal n_st10 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st11 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00 : unsigned(3 downto 0) := (others => '0');
    signal w451 : unsigned(0 downto 0);
    signal n_sc00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc01 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc11 : unsigned(3 downto 0) := (others => '0');
    signal n_l_yd0 : unsigned(4 downto 0) := (others => '0');
    signal w452 : unsigned(4 downto 0);
    signal n_l_yd1 : unsigned(4 downto 0) := (others => '0');
    signal w453 : unsigned(4 downto 0);
    signal n_l_cd0 : unsigned(4 downto 0) := (others => '0');
    signal w454 : unsigned(4 downto 0);
    signal n_l_cd1 : unsigned(4 downto 0) := (others => '0');
    signal w455 : unsigned(4 downto 0);
    signal n_l_ym0 : unsigned(8 downto 0) := (others => '0');
    signal w456 : unsigned(9 downto 0);
    signal w457 : unsigned(8 downto 0);
    signal n_l_ym1 : unsigned(8 downto 0) := (others => '0');
    signal w458 : unsigned(9 downto 0);
    signal w459 : unsigned(8 downto 0);
    signal n_l_cm0 : unsigned(8 downto 0) := (others => '0');
    signal w460 : unsigned(9 downto 0);
    signal w461 : unsigned(8 downto 0);
    signal n_l_cm1 : unsigned(8 downto 0) := (others => '0');
    signal w462 : unsigned(9 downto 0);
    signal w463 : unsigned(8 downto 0);
    signal n_l_yh0 : unsigned(7 downto 0) := (others => '0');
    signal w464 : unsigned(7 downto 0);
    signal w465 : unsigned(9 downto 0);
    signal w466 : unsigned(7 downto 0);
    signal n_l_yh0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh1 : unsigned(7 downto 0) := (others => '0');
    signal w467 : unsigned(7 downto 0);
    signal w468 : unsigned(9 downto 0);
    signal w469 : unsigned(7 downto 0);
    signal n_l_ch0 : unsigned(7 downto 0) := (others => '0');
    signal w470 : unsigned(7 downto 0);
    signal w471 : unsigned(9 downto 0);
    signal w472 : unsigned(7 downto 0);
    signal n_l_ch0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch1 : unsigned(7 downto 0) := (others => '0');
    signal w473 : unsigned(7 downto 0);
    signal w474 : unsigned(9 downto 0);
    signal w475 : unsigned(7 downto 0);
    signal n_tb : unsigned(4 downto 0) := (others => '0');
    signal w476 : unsigned(5 downto 0);
    signal w477 : unsigned(4 downto 0);
    signal n_kk : unsigned(4 downto 0) := (others => '0');
    signal w478 : unsigned(4 downto 0);
    signal n_l_ye : unsigned(8 downto 0) := (others => '0');
    signal w479 : unsigned(8 downto 0);
    signal n_l_ce : unsigned(8 downto 0) := (others => '0');
    signal w480 : unsigned(8 downto 0);
    signal n_ml_0 : unsigned(8 downto 0) := (others => '0');
    signal w481 : unsigned(3 downto 0);
    signal w482 : unsigned(8 downto 0);
    signal n_ml_1 : unsigned(4 downto 0) := (others => '0');
    signal w483 : unsigned(0 downto 0);
    signal w484 : unsigned(4 downto 0);
    signal n_l_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w485 : unsigned(2 downto 0);
    signal w486 : unsigned(11 downto 0);
    signal n_l_yg_1 : unsigned(10 downto 0) := (others => '0');
    signal w487 : unsigned(1 downto 0);
    signal w488 : unsigned(10 downto 0);
    signal n_l_cg_0 : unsigned(11 downto 0) := (others => '0');
    signal w489 : unsigned(2 downto 0);
    signal w490 : unsigned(11 downto 0);
    signal n_l_cg_1 : unsigned(10 downto 0) := (others => '0');
    signal w491 : unsigned(1 downto 0);
    signal w492 : unsigned(10 downto 0);
    signal n_xoxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_ml : unsigned(9 downto 0) := (others => '0');
    signal w493 : unsigned(8 downto 0);
    signal w494 : unsigned(9 downto 0);
    signal n_gb : unsigned(5 downto 0) := (others => '0');
    signal w495 : unsigned(5 downto 0);
    signal n_l_yg : unsigned(8 downto 0) := (others => '0');
    signal w496 : unsigned(13 downto 0);
    signal w497 : unsigned(13 downto 0);
    signal w498 : unsigned(8 downto 0);
    signal n_l_cg : unsigned(8 downto 0) := (others => '0');
    signal w499 : unsigned(13 downto 0);
    signal w500 : unsigned(13 downto 0);
    signal w501 : unsigned(8 downto 0);
    signal n_cw : unsigned(15 downto 0) := (others => '0');
    signal w502 : unsigned(0 downto 0);
    signal w503 : unsigned(15 downto 0);
    signal n_cw_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_xoxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_gl : unsigned(6 downto 0) := (others => '0');
    signal w504 : unsigned(3 downto 0);
    signal w505 : unsigned(6 downto 0);
    signal w506 : unsigned(6 downto 0);
    signal n_sl : unsigned(7 downto 0) := (others => '0');
    signal w507 : unsigned(7 downto 0);
    signal w508 : unsigned(0 downto 0);
    signal w509 : unsigned(7 downto 0);
    signal n_sl_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_sl_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_sl_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_y : unsigned(7 downto 0) := (others => '0');
    signal w510 : unsigned(9 downto 0);
    signal w511 : unsigned(7 downto 0);
    signal n_l_c : unsigned(7 downto 0) := (others => '0');
    signal w512 : unsigned(9 downto 0);
    signal w513 : unsigned(7 downto 0);
    signal n_ta : unsigned(4 downto 0) := (others => '0');
    signal w514 : unsigned(4 downto 0);
    signal w515 : unsigned(0 downto 0);
    signal w516 : unsigned(4 downto 0);
    signal w517 : unsigned(4 downto 0);
    signal n_gm : unsigned(6 downto 0) := (others => '0');
    signal w518 : unsigned(7 downto 0);
    signal w519 : unsigned(7 downto 0);
    signal w520 : unsigned(6 downto 0);
    signal n_gm_d1 : unsigned(6 downto 0) := (others => '0');
    signal n_gm_d2 : unsigned(6 downto 0) := (others => '0');
    signal n_gm_d3 : unsigned(6 downto 0) := (others => '0');
    signal n_k0 : unsigned(7 downto 0) := (others => '0');
    signal w521 : unsigned(4 downto 0);
    signal w522 : unsigned(0 downto 0);
    signal w523 : unsigned(7 downto 0);
    signal n_k0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_yt_0 : unsigned(8 downto 0) := (others => '0');
    signal w524 : unsigned(4 downto 0);
    signal w525 : unsigned(3 downto 0);
    signal w526 : unsigned(8 downto 0);
    signal n_yt_1 : unsigned(5 downto 0) := (others => '0');
    signal w527 : unsigned(0 downto 0);
    signal w528 : unsigned(5 downto 0);
    signal n_sh_y_0 : unsigned(11 downto 0) := (others => '0');
    signal w529 : unsigned(3 downto 0);
    signal w530 : unsigned(11 downto 0);
    signal n_sh_y_1 : unsigned(10 downto 0) := (others => '0');
    signal w531 : unsigned(2 downto 0);
    signal w532 : unsigned(10 downto 0);
    signal n_yt : unsigned(8 downto 0) := (others => '0');
    signal w533 : unsigned(9 downto 0);
    signal w534 : unsigned(9 downto 0);
    signal w535 : unsigned(8 downto 0);
    signal n_sh_y : unsigned(8 downto 0) := (others => '0');
    signal w536 : unsigned(14 downto 0);
    signal w537 : unsigned(14 downto 0);
    signal w538 : unsigned(8 downto 0);
    signal n_k1 : unsigned(7 downto 0) := (others => '0');
    signal w539 : unsigned(9 downto 0);
    signal w540 : unsigned(0 downto 0);
    signal w541 : unsigned(7 downto 0);
    signal n_sh_ys : unsigned(7 downto 0) := (others => '0');
    signal w542 : unsigned(0 downto 0);
    signal w543 : unsigned(9 downto 0);
    signal w544 : unsigned(1 downto 0);
    signal w545 : unsigned(0 downto 0);
    signal w546 : unsigned(7 downto 0);
    signal n_sh_c_0 : unsigned(11 downto 0) := (others => '0');
    signal w547 : unsigned(5 downto 0);
    signal w548 : unsigned(3 downto 0);
    signal w549 : unsigned(11 downto 0);
    signal n_sh_c_1 : unsigned(9 downto 0) := (others => '0');
    signal w550 : unsigned(1 downto 0);
    signal w551 : unsigned(9 downto 0);
    signal n_ye : unsigned(7 downto 0) := (others => '0');
    signal w552 : unsigned(7 downto 0);
    signal w553 : unsigned(7 downto 0);
    signal n_ye_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_ye_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_ye_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_ye_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_ye_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_ye_d6 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_c : unsigned(8 downto 0) := (others => '0');
    signal w554 : unsigned(13 downto 0);
    signal w555 : unsigned(13 downto 0);
    signal w556 : unsigned(8 downto 0);
    signal n_sh_cs : unsigned(7 downto 0) := (others => '0');
    signal w557 : unsigned(0 downto 0);
    signal w558 : unsigned(7 downto 0);
    signal n_ke : unsigned(7 downto 0) := (others => '0');
    signal w559 : unsigned(0 downto 0);
    signal w560 : unsigned(7 downto 0);
    signal n_ke_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_ke_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_ke_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_ke_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_z_a : unsigned(8 downto 0) := (others => '0');
    signal w561 : unsigned(8 downto 0);
    signal n_z_ca : unsigned(8 downto 0) := (others => '0');
    signal w562 : unsigned(8 downto 0);
    signal n_z_s : unsigned(9 downto 0) := (others => '0');
    signal w563 : unsigned(8 downto 0);
    signal w564 : unsigned(9 downto 0);
    signal n_z_c : unsigned(7 downto 0) := (others => '0');
    signal w565 : unsigned(8 downto 0);
    signal w566 : unsigned(9 downto 0);
    signal w567 : unsigned(6 downto 0);
    signal w568 : unsigned(7 downto 0);
    signal n_z_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_3 : unsigned(11 downto 0) := (others => '0');
    signal w569 : unsigned(10 downto 0);
    signal w570 : unsigned(11 downto 0);
    signal n_z_0 : unsigned(8 downto 0) := (others => '0');
    signal w571 : unsigned(8 downto 0);
    signal n_xoxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_oy : unsigned(9 downto 0) := (others => '0');
    signal w572 : unsigned(12 downto 0);
    signal w573 : unsigned(12 downto 0);
    signal w574 : unsigned(9 downto 0);
    signal w575 : unsigned(12 downto 0);
    signal w576 : unsigned(9 downto 0);
    signal w577 : unsigned(0 downto 0);
    signal w578 : unsigned(6 downto 0);
    signal w579 : unsigned(9 downto 0);
    signal n_ou : unsigned(9 downto 0) := (others => '0');
    signal w580 : unsigned(0 downto 0);
    signal w581 : unsigned(6 downto 0);
    signal w582 : unsigned(7 downto 0);
    signal w583 : unsigned(0 downto 0);
    signal w584 : unsigned(0 downto 0);
    signal w585 : unsigned(6 downto 0);
    signal w586 : unsigned(0 downto 0);
    signal w587 : unsigned(0 downto 0);
    signal w588 : unsigned(9 downto 0);
    signal w589 : unsigned(0 downto 0);
    signal w590 : unsigned(9 downto 0);
    signal w591 : unsigned(9 downto 0);
    signal n_ov : unsigned(9 downto 0) := (others => '0');
    signal w592 : unsigned(6 downto 0);
    signal w593 : unsigned(7 downto 0);
    signal w594 : unsigned(0 downto 0);
    signal w595 : unsigned(0 downto 0);
    signal w596 : unsigned(6 downto 0);
    signal w597 : unsigned(0 downto 0);
    signal w598 : unsigned(0 downto 0);
    signal w599 : unsigned(9 downto 0);
    signal w600 : unsigned(0 downto 0);
    signal w601 : unsigned(9 downto 0);
    signal w602 : unsigned(9 downto 0);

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
    s_mk(0) <= registers_in(6)(2) when rising_edge(clk);
    s_sp(0) <= registers_in(6)(3) when rising_edge(clk);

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
    w36 <= n_dx(11 downto 11);
    w37 <= n_dx xor (11 downto 0 => w36(0));
    w38 <= w37(10 downto 0);
    w39 <= (0 => p_av(3));
    w40 <= w38 when w39(0) = '1' else p_ya;
    w41 <= "1100";
    w42 <= "11011000";
    w43 <= "1001000";
    w44 <= f_zx(n_s_zl, 8) + f_zx(w43, 8);
    w45 <= w44 & "0";
    w46 <= f_zx(w44, 9) when n_s_bar(0) = '1' else w45;
    w47 <= w46(8 downto 1);
    w48 <= w42 when n_s_r(0) = '1' else w47;
    w49 <= f_zx(w41, 8) when n_s_g(0) = '1' else w48;
    w50 <= "0";
    w51 <= n_s_g or n_s_r;
    w52 <= "1000000";
    w53 <= n_s_z - w52;
    w54 <= w53 & "0";
    w55 <= f_sx(w53, 8) when n_s_bar(0) = '1' else w54;
    w56 <= w55(7 downto 1);
    w57 <= f_zx(w50, 7) when w51(0) = '1' else w56;
    w58 <= n_xl(2 downto 0);
    w59 <= "00000000";
    w60 <= w58 & w59;
    w61 <= n_xl(10 downto 3);
    w62 <= "0";
    w63 <= "1" when w61 = f_zx(w62, 8) else "0";
    w64 <= w60 when w63(0) = '1' else n_xl;
    w65 <= w64(6 downto 0);
    w66 <= "0000";
    w67 <= w65 & w66;
    w68 <= w64(10 downto 7);
    w69 <= "0";
    w70 <= "1" when w68 = f_zx(w69, 4) else "0";
    w71 <= w67 when w70(0) = '1' else w64;
    w72 <= w63 & w70;
    w73 <= f_zx(i3_y_d6, 9) - f_zx(n_s_y, 9);
    w74 <= f_sx(i3_c_d6, 9) - f_sx(n_s_c, 9);
    w75 <= n_la_x1(8 downto 0);
    w76 <= "00";
    w77 <= w75 & w76;
    w78 <= n_la_x1(10 downto 9);
    w79 <= "0";
    w80 <= "1" when w78 = f_zx(w79, 2) else "0";
    w81 <= w77 when w80(0) = '1' else n_la_x1;
    w82 <= w81(9 downto 0);
    w83 <= "0";
    w84 <= w82 & w83;
    w85 <= w81(10 downto 10);
    w86 <= "0";
    w87 <= "1" when w85 = w86 else "0";
    w88 <= w84 when w87(0) = '1' else w81;
    w89 <= w80 & w87;
    w90 <= p_cam(3 downto 0);
    w91 <= f_row(n_x_dy, '1', w90, '0', 13);
    w92 <= p_cam(3 downto 0);
    w93 <= f_row(n_x_dc, '1', w92, '0', 13);
    w94 <= n_la_x3(9 downto 0);
    w95 <= w94(9 downto 4);
    with w95 select w96 <= "0000011" when "000000", "0001010" when "000001", "0010001" when "000010", "0010111" when "000011", "0011100" when "000100", "0100010" when "000101", "0100111" when "000110", "0101100" when "000111", "0110000" when "001000", "0110100" when "001001", "0111000" when "001010", "0111100" when "001011", "1000000" when "001100", "1000011" when "001101", "1000110" when "001110", "1001000" when "001111", "1001011" when "010000", "1001101" when "010001", "1001111" when "010010", "1010001" when "010011", "1010011" when "010100", "1010100" when "010101", "1010101" when "010110", "1010110" when "010111", "1010111" when "011000", "1010111" when "011001", "1011000" when "011010", "1011000" when "011011", "1011000" when "011100", "1011000" when "011101", "1011000" when "011110", "1010111" when "011111", "1010111" when "100000", "1010110" when "100001", "1010101" when "100010", "1010100" when "100011", "1010011" when "100100", "1010001" when "100101", "1010000" when "100110", "1001110" when "100111", "1001100" when "101000", "1001010" when "101001", "1001000" when "101010", "1000110" when "101011", "1000100" when "101100", "1000001" when "101101", "0111111" when "101110", "0111100" when "101111", "0111001" when "110000", "0110110" when "110001", "0110011" when "110010", "0110000" when "110011", "0101101" when "110100", "0101010" when "110101", "0100110" when "110110", "0100010" when "110111", "0011111" when "111000", "0011011" when "111001", "0010111" when "111010", "0010011" when "111011", "0001111" when "111100", "0001011" when "111101", "0000111" when "111110", "0000010" when "111111", (others => '0') when others;
    w97 <= w94(9 downto 7);
    w98 <= w94(3 downto 1);
    w99 <= w97 & w98;
    with w99 select w100 <= "101" when "000000", "110" when "000001", "111" when "000010", "000" when "000011", "000" when "000100", "001" when "000101", "010" when "000110", "011" when "000111", "110" when "001000", "111" when "001001", "111" when "001010", "000" when "001011", "000" when "001100", "001" when "001101", "001" when "001110", "010" when "001111", "111" when "010000", "000" when "010001", "000" when "010010", "000" when "010011", "000" when "010100", "000" when "010101", "000" when "010110", "001" when "010111", "000" when "011000", "000" when "011001", "000" when "011010", "000" when "011011", "000" when "011100", "000" when "011101", "000" when "011110", "000" when "011111", "001" when "100000", "000" when "100001", "000" when "100010", "000" when "100011", "000" when "100100", "000" when "100101", "000" when "100110", "111" when "100111", "001" when "101000", "001" when "101001", "000" when "101010", "000" when "101011", "000" when "101100", "000" when "101101", "111" when "101110", "111" when "101111", "001" when "110000", "001" when "110001", "001" when "110010", "000" when "110011", "000" when "110100", "111" when "110101", "111" when "110110", "111" when "110111", "010" when "111000", "001" when "111001", "001" when "111010", "000" when "111011", "000" when "111100", "111" when "111101", "111" when "111110", "110" when "111111", (others => '0') when others;
    w101 <= n_la_s1_d1 & n_la_s3;
    w102 <= not w101;
    w103 <= w102 & w94;
    w104 <= n_x_dy_d1 & "0000";
    w105 <= p_cam(4 downto 4);
    w106 <= w104 when w105(0) = '1' else n_x_my;
    w107 <= w106(12 downto 4);
    w108 <= n_x_dc_d1 & "0000";
    w109 <= p_cam(4 downto 4);
    w110 <= w108 when w109(0) = '1' else n_x_mc;
    w111 <= w110(12 downto 4);
    w112 <= f_zx(n_la_k, 8) + f_sx(n_la_c, 8);
    w113 <= f_zx(n_s_y_d3, 10) + f_sx(n_x_ty, 10);
    w114 <= w113(7 downto 0);
    w115 <= f_sx(n_s_c_d3, 9) + n_x_tc;
    w116 <= w115(7 downto 0);
    w117 <= f_zx(n_la_v_d1, 16) + f_sx(n_la_kc, 16);
    w118 <= w117(13 downto 0);
    w119 <= "0";
    w120 <= (0 => p_av(9));
    w121 <= not w120;
    w122 <= w119 or w121;
    w123 <= n_la when w122(0) = '1' else n_ly;
    w124 <= f_zx(n_ly, 15) - f_zx(n_la_d1, 15);
    w125 <= "0";
    w126 <= n_lt(14 downto 14);
    w127 <= n_lt xor (14 downto 0 => w126(0));
    w128 <= w127(13 downto 0);
    w129 <= w128(13 downto 13);
    w130 <= "0" when w129 = 0 else "1";
    w131 <= (others => '0') when w125(0) = '1' else (others => '1') when w130(0) = '1' else f_zx(w128, 13);
    w132 <= n_an_m(12 downto 5);
    w133 <= n_an_r(4 downto 0);
    w134 <= n_an_m_d2(4 downto 0);
    w135 <= f_row(w133, '0', w134, '0', 10);
    w136 <= n_an_r_d1(15 downto 5);
    w137 <= n_an_i(9 downto 5);
    w138 <= f_zx(w136, 12) + f_zx(w137, 12);
    tk_s <= tk_e + tk_d;
    tk_dn <= '1' when tk_s(13) = '1' and tk_r /= 0 else '0';                  -- never below 0 (the start is a little rounded)
    tk_w <= tk_r when tk_s(13) = '1' else not tk_r;
    tk_v <= tk_s + signed((1 downto 0 => not tk_s(13)) & tk_w & "0");
    w139 <= "1000000000000";
    w140 <= "0";
    w141 <= n_an_q(11 downto 11);
    w142 <= n_an_q(11 downto 11);
    w143 <= not w142;
    w144 <= n_an_q(10 downto 0);
    w145 <= w140 & w141 & w143 & w144;
    w146 <= f_zx(w139, 12) - f_zx(w145, 12);
    w147 <= n_lt_d5(14 downto 14);
    w148 <= f_zx(w146, 13) when w147(0) = '1' else f_zx(w145, 13);
    w149 <= f_zx(n_an_t, 14);
    w150 <= n_dx_d14(11 downto 11);
    w151 <= w149 xor (13 downto 0 => w150(0));
    w152 <= w151(13 downto 13);
    w153 <= w152 xor w150;
    w154 <= w151(12 downto 0);
    w155 <= w153 & w154;
    w156 <= w155 xor (13 downto 0 => p_yn(0));
    w157 <= n_trk(1 downto 1);
    w158 <= n_trk(0 downto 0);
    r_ro_v <= (n_ro & "1") + (r_ro_i & r_ro_c);
    w159 <= n_an(13 downto 13);
    w160 <= not w159;
    w161 <= n_an(12 downto 4);
    w162 <= w160 & w161;
    w163 <= "0";
    w164 <= w162 when s_sp(0) = '1' else f_zx(w163, 10);
    w165 <= n_ro(18 downto 4);
    w166 <= f_zx(w165, 16) + f_zx(n_af, 16);
    w167 <= w166(14 downto 0);
    w168 <= n_es(14 downto 10);
    w169 <= not w168;
    w170 <= n_an_d2(13 downto 13);
    w171 <= not w170;
    w172 <= n_an_d2(12 downto 0);
    w173 <= w169 & w171 & w172;
    w174 <= w173(18 downto 2);
    w175 <= w174(13 downto 0);
    w176 <= f_zx(w175, 15) - p_tp;
    w177 <= w176(13 downto 0);
    w178 <= n_es_d1(14 downto 10);
    w179 <= not w178;
    w180 <= n_an_d3(13 downto 13);
    w181 <= not w180;
    w182 <= n_an_d3(12 downto 0);
    w183 <= w179 & w181 & w182;
    w184 <= w183(18 downto 6);
    w185 <= w183(18 downto 7);
    w186 <= f_zx(w184, 14) + f_zx(w185, 14);
    w187 <= w186(11 downto 0);
    w188 <= n_p2(11 downto 2);
    w189 <= n_p2(12 downto 12);
    w190 <= not w189;
    w191 <= w188 xor (9 downto 0 => w190(0));
    w192 <= f_sqr(w191, 0, 3, 15);
    w193 <= f_sqr(w191, 4, 9, 12);
    w194 <= f_zx(n_b1, 13) - p_t2;
    w195 <= w194(11 downto 0);
    w196 <= w195(11 downto 8);
    w197 <= n_sqx_1 & "00000000";
    w198 <= f_zx(n_sqx_0, 20) + w197;
    w199 <= n_es_d3(8 downto 0);
    w200 <= n_es_d3(9 downto 9);
    w201 <= w199 xor (8 downto 0 => w200(0));
    w202 <= n_es_d3(9 downto 9);
    w203 <= n_es_d3(14 downto 10);
    w204 <= w203(3 downto 0);
    w205 <= n_b2 when s_sp(0) = '1' else w204;
    w206 <= "1111111111";
    w207 <= n_sqx(19 downto 10);
    w208 <= w206 - w207;
    w209 <= "1";
    w210 <= "0";
    w211 <= w209 & w210 & n_bd_d23;
    w212 <= "0";
    w213 <= w212 & w203;
    w214 <= w211 when n_run(0) = '1' else w213;
    w215 <= p_am(3 downto 0);
    w216 <= f_row(n_sw, '0', w215, '0', 14);
    w217 <= p_am(6 downto 4);
    w218 <= f_row(n_sw, '0', w217, '0', 13);
    w219 <= n_xox(0 downto 0);
    w220 <= not w219;
    w221 <= (0 => p_av(25));
    w222 <= not w221;
    w223 <= w220 or w222;
    w224 <= n_mt when w223(0) = '1' else n_qh;
    w225 <= n_sm_1 & "0000";
    w226 <= f_zx(n_sm_0, 17) + w225;
    w227 <= w226(16 downto 4);
    w228 <= f_zx(n_sm, 14);
    w229 <= n_p2_d5(13 downto 13);
    w230 <= w228 xor (13 downto 0 => w229(0));
    w231 <= n_qh(15 downto 4);
    w232 <= "0";
    w233 <= "0";
    w234 <= w231 & w232 & w233;
    w235 <= w230 when s_sp(0) = '1' else w234;
    w236 <= f_zx(n_an_d9, 15) - f_zx(n_th, 15);
    w237 <= w236(13 downto 0);
    w238 <= "1" when n_fe_d3 < p_bw else "0";
    w239 <= n_an_d9(13 downto 7);
    w240 <= "1010011";
    w241 <= f_zx(w239, 8) - f_zx(w240, 8);
    w242 <= w241(6 downto 0);
    w243 <= n_an_d9(12 downto 7);
    w244 <= "1101";
    w245 <= f_zx(w243, 7) + f_zx(w244, 7);
    w246 <= w245(5 downto 0);
    w247 <= n_at(13 downto 12);
    w248 <= n_xoxx(0 downto 0);
    w249 <= f_zx(w247, 3) + f_zx(w248, 3);
    w250 <= w249(1 downto 0);
    w251 <= n_at(11 downto 0);
    w252 <= w250 & w251;
    w253 <= n_li(5 downto 1);
    w254 <= n_li(6 downto 6);
    w255 <= not n_eo_d4;
    w256 <= w254 xor w255;
    w257 <= w253 xor (4 downto 0 => w256(0));
    w258 <= n_lx(4 downto 0);
    w259 <= n_lx(5 downto 5);
    w260 <= w258 xor (4 downto 0 => w259(0));
    w261 <= w257 when n_zb(0) = '1' else w260;
    w262 <= n_at(9 downto 7);
    w263 <= "0";
    w264 <= "1" when w262 = f_zx(w263, 3) else "0";
    w265 <= n_at(5 downto 0);
    w266 <= n_at(6 downto 6);
    w267 <= not w266;
    w268 <= w265 xor (5 downto 0 => w267(0));
    w269 <= n_aq(11 downto 0);
    w270 <= n_aq(12 downto 12);
    w271 <= w269 xor (11 downto 0 => w270(0));
    w272 <= w271(11 downto 8);
    with w272 select w273 <= "0000000000" when "0000", "0001100100" when "0001", "0011001000" when "0010", "0100101001" when "0011", "0110000111" when "0100", "0111100010" when "0101", "1000111000" when "0110", "1010001001" when "0111", "1011010011" when "1000", "1100010111" when "1001", "1101010011" when "1010", "1110000110" when "1011", "1110110001" when "1100", "1111010011" when "1101", "1111101011" when "1110", "1111111010" when "1111", (others => '0') when others;
    w274 <= w271(11 downto 8);
    with w274 select w275 <= "1100100" when "0000", "1100011" when "0001", "1100001" when "0010", "1011111" when "0011", "1011011" when "0100", "1010110" when "0101", "1010001" when "0110", "1001010" when "0111", "1000011" when "1000", "0111100" when "1001", "0110100" when "1010", "0101011" when "1011", "0100010" when "1100", "0011000" when "1101", "0001111" when "1110", "0000101" when "1111", (others => '0') when others;
    w276 <= w271(7 downto 2);
    w277 <= n_aq(13 downto 13);
    w278 <= "1" when n_fe_d5 < f_zx(p_cu, 9) else "0";
    w279 <= n_fd & "0";
    w280 <= f_zx(n_fd, 7) when n_lg(0) = '1' else w279;
    w281 <= w280(6 downto 1);
    w282 <= n_qh_d3(3 downto 0);
    w283 <= "1" when w281 < f_zx(w282, 6) else "0";
    w284 <= not n_zb_d1;
    w285 <= n_eo_d5 and w284;
    w286 <= n_fe_d5(8 downto 4);
    w287 <= p_m2 when n_lg(0) = '1' else p_m1;
    w288 <= "1" when w286 < w287 else "0";
    w289 <= w285 and w288;
    w290 <= "1111";
    w291 <= "1" when w282 = w290 else "0";
    w292 <= w282(3 downto 3);
    w293 <= n_at_d1(7 downto 7);
    w294 <= w292 and w293;
    w295 <= w291 or w294;
    w296 <= not w295;
    w297 <= n_lg or w296;
    w298 <= w289 and w297;
    w299 <= n_sn_f(3 downto 0);
    w300 <= f_row(n_sn_s, '0', w299, '0', 11);
    w301 <= n_sn_f(5 downto 4);
    w302 <= f_row(n_sn_s, '0', w301, '0', 9);
    w303 <= n_mh and n_zn;
    w304 <= w303 and s_mk;
    w305 <= n_sn_m_1 & "0000";
    w306 <= f_zx(n_sn_m_0, 13) + w305;
    w307 <= w306(12 downto 6);
    w308 <= n_trk_d14(1 downto 1);
    w309 <= n_trk_d14(0 downto 0);
    r_rs_v <= (n_rs & "1") + (r_rs_i & r_rs_c);
    w310 <= f_zx(n_sn_a_d2, 11) + f_zx(n_sn_m, 11);
    w311 <= w310(9 downto 0);
    w312 <= n_rs(16 downto 5);
    w313 <= n_sn(3 downto 0);
    w314 <= f_row(w312, '0', w313, '0', 16);
    w315 <= n_sn(7 downto 4);
    w316 <= f_row(w312, '0', w315, '0', 16);
    w317 <= n_sn(9 downto 8);
    w318 <= f_row(w312, '0', w317, '0', 13);
    w319 <= n_pr_1 & "0000";
    w320 <= f_zx(n_pr_0, 20) + w319;
    w321 <= n_pr_2_d1 & "00000000";
    w322 <= f_zx(n_pr_s76, 22) + f_zx(w321, 22);
    w323 <= w322(21 downto 10);
    w324 <= n_pr(11 downto 2);
    w325 <= n_pr(11 downto 1);
    w326 <= f_zx(w324, 11) when s_sdv(0) = '1' else w325;
    w327 <= n_pr + f_zx(w326, 12);
    w328 <= f_zx(n_pr_d1, 13);
    w329 <= w328 xor (12 downto 0 => n_sn_n_d7(0));
    w330 <= "11111110000";
    w331 <= f_sx(w329, 14) + f_zx(w330, 14);
    w332 <= n_pr_d1(11 downto 4);
    w333 <= n_pr_d1(11 downto 2);
    w334 <= f_zx(w332, 10) when s_sdv(0) = '1' else w333;
    w335 <= f_zx(n_v0, 13) + f_zx(w334, 13);
    w336 <= f_zx(n_v1, 14);
    w337 <= w336 xor (13 downto 0 => n_sn_n_d8(0));
    w338 <= "11111110000";
    w339 <= w337 + f_zx(w338, 14);
    w340 <= n_xoxxx(0 downto 0);
    w341 <= n_u0_d1 when w340(0) = '1' else n_u0;
    w342 <= w341(13 downto 1);
    w343 <= n_v2_d1 when w340(0) = '1' else n_v2;
    w344 <= w343(13 downto 1);
    w345 <= "11";
    w346 <= n_xoxxxx(0 downto 0);
    w347 <= "1100";
    w348 <= f_zx(w345, 3) when w346(0) = '1' else f_sx(w347, 3);
    w349 <= (n_uu & "1") + (f_sx(w348, 13) & w346);
    w350 <= w349(13 downto 1);
    w351 <= "11";
    w352 <= w346 xor s_lp;
    w353 <= "1100";
    w354 <= f_zx(w351, 3) when w352(0) = '1' else f_sx(w353, 3);
    w355 <= (n_vv & "1") + (f_sx(w354, 13) & w352);
    w356 <= w355(13 downto 1);
    w357 <= n_uu(12 downto 1);
    w358 <= "11";
    w359 <= n_xoxxxxx(1 downto 1);
    w360 <= "11000";
    w361 <= f_sx(w358, 4) when w359(0) = '1' else f_sx(w360, 4);
    w362 <= (w357 & "1") + (f_sx(w361, 12) & w359);
    w363 <= w362(12 downto 1);
    w364 <= n_vv(12 downto 2);
    w365 <= "101";
    w366 <= w359 xor s_lp;
    w367 <= "10110";
    w368 <= f_sx(w365, 5) when w366(0) = '1' else w367;
    w369 <= (w364 & "1") + (f_sx(w368, 11) & w366);
    w370 <= w369(11 downto 1);
    w371 <= n_c_v(11 downto 0);
    w372 <= w371(10 downto 5);
    w373 <= not w372;
    w374 <= w371(11 downto 11);
    w375 <= w371(4 downto 4);
    w376 <= f_zx(w372, 7) + f_zx(w375, 7);
    w377 <= w376(5 downto 0);
    w378 <= w373 when w374(0) = '1' else w377;
    w379 <= not w377;
    w380 <= w379 when w374(0) = '1' else w372;
    w381 <= "0";
    w382 <= w371(10 downto 4);
    w383 <= "1111111";
    w384 <= "1" when w382 = w383 else "0";
    w385 <= w371(3 downto 0);
    w386 <= f_zx(w381, 4) when w384(0) = '1' else w385;
    w387 <= w375 xor w374;
    w388 <= w386 xor (3 downto 0 => w387(0));
    w389 <= "1";
    w390 <= w388 & w389;
    w391 <= n_c_u(11 downto 0);
    w392 <= w391(10 downto 5);
    w393 <= not w392;
    w394 <= w391(11 downto 11);
    w395 <= w391(4 downto 4);
    w396 <= f_zx(w392, 7) + f_zx(w395, 7);
    w397 <= w396(5 downto 0);
    w398 <= w393 when w394(0) = '1' else w397;
    w399 <= not w397;
    w400 <= w399 when w394(0) = '1' else w392;
    w401 <= "0";
    w402 <= w391(10 downto 4);
    w403 <= "1111111";
    w404 <= "1" when w402 = w403 else "0";
    w405 <= w391(3 downto 0);
    w406 <= f_zx(w401, 4) when w404(0) = '1' else w405;
    w407 <= w395 xor w394;
    w408 <= w406 xor (3 downto 0 => w407(0));
    w409 <= "1";
    w410 <= w408 & w409;
    w411 <= n_c_cv(9 downto 0);
    w412 <= w411(8 downto 5);
    w413 <= not w412;
    w414 <= w411(9 downto 9);
    w415 <= w411(4 downto 4);
    w416 <= f_zx(w412, 5) + f_zx(w415, 5);
    w417 <= w416(3 downto 0);
    w418 <= w413 when w414(0) = '1' else w417;
    w419 <= not w417;
    w420 <= w419 when w414(0) = '1' else w412;
    w421 <= "0";
    w422 <= w411(8 downto 4);
    w423 <= "11111";
    w424 <= "1" when w422 = w423 else "0";
    w425 <= w411(3 downto 0);
    w426 <= f_zx(w421, 4) when w424(0) = '1' else w425;
    w427 <= w415 xor w414;
    w428 <= w426 xor (3 downto 0 => w427(0));
    w429 <= "1";
    w430 <= w428 & w429;
    w431 <= n_c_cu(10 downto 0);
    w432 <= w431(9 downto 5);
    w433 <= not w432;
    w434 <= w431(10 downto 10);
    w435 <= w431(4 downto 4);
    w436 <= f_zx(w432, 6) + f_zx(w435, 6);
    w437 <= w436(4 downto 0);
    w438 <= w433 when w434(0) = '1' else w437;
    w439 <= not w437;
    w440 <= w439 when w434(0) = '1' else w432;
    w441 <= "0";
    w442 <= w431(9 downto 4);
    w443 <= "111111";
    w444 <= "1" when w442 = w443 else "0";
    w445 <= w431(3 downto 0);
    w446 <= f_zx(w441, 4) when w444(0) = '1' else w445;
    w447 <= w435 xor w434;
    w448 <= w446 xor (3 downto 0 => w447(0));
    w449 <= "1";
    w450 <= w448 & w449;
    a_sr0 <= n_c_ve;
    a_sc0 <= n_c_ue;
    a_sc1 <= n_c_uo;
    a_sr1 <= n_c_vo;
    a_cr0 <= n_c_qe;
    a_cc0 <= n_c_pe;
    w451 <= n_xoxxxxxx(0 downto 0);
    a_cc1 <= n_c_po;
    a_cr1 <= n_c_qo;
    w452 <= f_zx(n_st01, 5) - f_zx(n_st00, 5);
    w453 <= f_zx(n_st11, 5) - f_zx(n_st10, 5);
    w454 <= f_sx(n_sc01, 5) - f_sx(n_sc00, 5);
    w455 <= f_sx(n_sc11, 5) - f_sx(n_sc10, 5);
    w456 <= f_row(n_l_yd0, '1', n_c_uf_d3, '0', 10);
    w457 <= w456(9 downto 1);
    w458 <= f_row(n_l_yd1, '1', n_c_uf_d3, '0', 10);
    w459 <= w458(9 downto 1);
    w460 <= f_row(n_l_cd0, '1', n_c_pf_d3, '0', 10);
    w461 <= w460(9 downto 1);
    w462 <= f_row(n_l_cd1, '1', n_c_pf_d3, '0', 10);
    w463 <= w462(9 downto 1);
    w464 <= n_st00_d2 & "0000";
    w465 <= f_zx(w464, 10) + f_sx(n_l_ym0, 10);
    w466 <= w465(7 downto 0);
    w467 <= n_st10_d2 & "0000";
    w468 <= f_zx(w467, 10) + f_sx(n_l_ym1, 10);
    w469 <= w468(7 downto 0);
    w470 <= n_sc00_d2 & "0000";
    w471 <= f_sx(w470, 10) + f_sx(n_l_cm0, 10);
    w472 <= w471(7 downto 0);
    w473 <= n_sc10_d2 & "0000";
    w474 <= f_sx(w473, 10) + f_sx(n_l_cm1, 10);
    w475 <= w474(7 downto 0);
    w476 <= n_zb_d18 & n_lv_d17;
    with w476 select w477 <= "11111" when "000000", "11110" when "000001", "11100" when "000010", "11001" when "000011", "10110" when "000100", "10010" when "000101", "01111" when "000110", "01100" when "000111", "01001" when "001000", "00110" when "001001", "00100" when "001010", "00011" when "001011", "00010" when "001100", "00001" when "001101", "00001" when "001110", "00000" when "001111", "00000" when "010000", "00000" when "010001", "00000" when "010010", "00000" when "010011", "00000" when "010100", "00000" when "010101", "00000" when "010110", "00000" when "010111", "00000" when "011000", "00000" when "011001", "00000" when "011010", "00000" when "011011", "00000" when "011100", "00000" when "011101", "00000" when "011110", "00000" when "011111", "11111" when "100000", "11111" when "100001", "11110" when "100010", "11101" when "100011", "11100" when "100100", "11011" when "100101", "11001" when "100110", "10111" when "100111", "10101" when "101000", "10010" when "101001", "10000" when "101010", "01101" when "101011", "01010" when "101100", "01000" when "101101", "00101" when "101110", "00010" when "101111", "00000" when "110000", "00000" when "110001", "00000" when "110010", "00000" when "110011", "00000" when "110100", "00000" when "110101", "00000" when "110110", "00000" when "110111", "00000" when "111000", "00000" when "111001", "00000" when "111010", "00000" when "111011", "00000" when "111100", "00000" when "111101", "00000" when "111110", "00000" when "111111", (others => '0') when others;
    w478 <= p_ks when n_zb_d18(0) = '1' else p_kx;
    w479 <= f_zx(n_l_yh1, 9) - f_zx(n_l_yh0, 9);
    w480 <= f_sx(n_l_ch1, 9) - f_sx(n_l_ch0, 9);
    w481 <= n_kk(3 downto 0);
    w482 <= f_row(n_tb, '0', w481, '0', 9);
    w483 <= n_kk(4 downto 4);
    w484 <= f_row(n_tb, '0', w483, '0', 5);
    w485 <= n_c_vf_d6(2 downto 0);
    w486 <= f_row(n_l_ye, '1', w485, '0', 12);
    w487 <= n_c_vf_d6(4 downto 3);
    w488 <= f_row(n_l_ye, '1', w487, '0', 11);
    w489 <= n_c_qf_d6(2 downto 0);
    w490 <= f_row(n_l_ce, '1', w489, '0', 12);
    w491 <= n_c_qf_d6(4 downto 3);
    w492 <= f_row(n_l_ce, '1', w491, '0', 11);
    w493 <= n_ml_1 & "0000";
    w494 <= f_zx(n_ml_0, 10) + f_zx(w493, 10);
    with n_lv_d19 select w495 <= "101101" when "00000", "101101" when "00001", "101101" when "00010", "101101" when "00011", "101101" when "00100", "101101" when "00101", "101101" when "00110", "101101" when "00111", "101101" when "01000", "101101" when "01001", "101101" when "01010", "101101" when "01011", "101101" when "01100", "101101" when "01101", "101101" when "01110", "101101" when "01111", "101011" when "10000", "101001" when "10001", "100110" when "10010", "100011" when "10011", "100001" when "10100", "011111" when "10101", "011100" when "10110", "011010" when "10111", "011000" when "11000", "010110" when "11001", "010101" when "11010", "010100" when "11011", "010011" when "11100", "010010" when "11101", "010001" when "11110", "010001" when "11111", (others => '0') when others;
    w496 <= n_l_yg_1 & "000";
    w497 <= f_sx(n_l_yg_0, 14) + w496;
    w498 <= w497(13 downto 5);
    w499 <= n_l_cg_1 & "000";
    w500 <= f_sx(n_l_cg_0, 14) + w499;
    w501 <= w500(13 downto 5);
    w502 <= n_xoxxxxxxx(0 downto 0);
    w503 <= n_mt when w502(0) = '1' else n_mt_d1;
    w504 <= n_ml(9 downto 6);
    w505 <= p_g0 + f_zx(w504, 7);
    w506 <= f_zx(n_gb, 7) when n_zb_d21(0) = '1' else w505;
    w507 <= n_ml(9 downto 2);
    w508 <= "0";
    w509 <= w507 when n_zb_d21(0) = '1' else f_zx(w508, 8);
    w510 <= f_zx(n_l_yh0_d3, 10) + f_sx(n_l_yg, 10);
    w511 <= w510(7 downto 0);
    w512 <= f_sx(n_l_ch0_d3, 10) + f_sx(n_l_cg, 10);
    w513 <= w512(7 downto 0);
    w514 <= n_cw(10 downto 6);
    w515 <= n_xoxxxxxxxx(0 downto 0);
    w516 <= n_cw(15 downto 11);
    w517 <= w514 when w515(0) = '1' else w516;
    w518 <= n_gl & "0";
    w519 <= f_zx(n_gl, 8) when n_cut_d20(0) = '1' else w518;
    w520 <= w519(7 downto 1);
    w521 <= n_l_c(7 downto 3);
    w522 <= n_cw_d1(0 downto 0);
    w523 <= f_sx(w521, 8) when w522(0) = '1' else n_l_c;
    w524 <= n_l_y(7 downto 3);
    w525 <= n_ta(3 downto 0);
    w526 <= f_row(w524, '0', w525, '0', 9);
    w527 <= n_ta(4 downto 4);
    w528 <= f_row(w524, '0', w527, '1', 6);
    w529 <= n_gm(3 downto 0);
    w530 <= f_row(n_l_y, '0', w529, '0', 12);
    w531 <= n_gm(6 downto 4);
    w532 <= f_row(n_l_y, '0', w531, '0', 11);
    w533 <= n_yt_1 & "0000";
    w534 <= f_zx(n_yt_0, 10) + w533;
    w535 <= w534(9 downto 1);
    w536 <= n_sh_y_1 & "0000";
    w537 <= f_zx(n_sh_y_0, 15) + w536;
    w538 <= w537(14 downto 6);
    w539 <= f_sx(n_k0_d1, 10) + f_sx(n_yt, 10);
    w540 <= "0" when w539(9 downto 7) = 0 or w539(9 downto 7) = 7 else "1";
    w541 <= f_sx(w539, 8) when w540 = "0" else w539(9) & (6 downto 0 => not w539(9));
    w542 <= "0";
    w543 <= f_zx(n_sh_y, 10) + f_zx(n_sl_d3, 10);
    w544 <= w543(9 downto 8);
    w545 <= "0" when w544 = 0 else "1";
    w546 <= (others => '0') when w542(0) = '1' else (others => '1') when w545(0) = '1' else f_zx(w543, 8);
    w547 <= n_gm_d3(6 downto 1);
    w548 <= w547(3 downto 0);
    w549 <= f_row(n_k1, '1', w548, '0', 12);
    w550 <= w547(5 downto 4);
    w551 <= f_row(n_k1, '1', w550, '0', 10);
    w552 <= "11100110";
    w553 <= w552 when n_ma_d23(0) = '1' else n_sh_ys;
    w554 <= n_sh_c_1 & "0000";
    w555 <= f_sx(n_sh_c_0, 14) + w554;
    w556 <= w555(13 downto 5);
    w557 <= "0" when n_sh_c(8 downto 7) = 0 or n_sh_c(8 downto 7) = 3 else "1";
    w558 <= f_sx(n_sh_c, 8) when w557 = "0" else n_sh_c(8) & (6 downto 0 => not n_sh_c(8));
    w559 <= "0";
    w560 <= f_zx(w559, 8) when n_ma_d26(0) = '1' else n_sh_cs;
    w561 <= f_zx(n_ye_d4, 9) + f_zx(n_ye_d6, 9);
    w562 <= f_sx(n_ke, 9) + f_sx(n_ke_d4, 9);
    w563 <= n_ye_d6 & "0";
    w564 <= f_zx(n_z_a, 10) + f_zx(w563, 10);
    w565 <= n_ke_d3 & "0";
    w566 <= f_sx(n_z_ca, 10) + f_sx(w565, 10);
    w567 <= w566(9 downto 3);
    w568 <= f_sx(w567, 8);
    w569 <= n_z_s & "0";
    w570 <= f_zx(w569, 12) + f_zx(n_z_s, 12);
    w571 <= n_z_s(9 downto 1);
    w572 <= n_z_3 & "0";
    w573 <= w572 + f_zx(n_z_0, 13);
    w574 <= "1000000000";
    w575 <= w573 + f_zx(w574, 13);
    w576 <= w575(12 downto 3);
    w577 <= (0 => p_av(63));
    w578 <= "1000000";
    w579 <= w576 when w577(0) = '1' else f_zx(w578, 10);
    w580 <= n_xoxxxxxxxxx(0 downto 0);
    w581 <= f_sx(n_z_c_d2, 7) when w580(0) = '1' else f_sx(n_z_c_d1, 7);
    w582 <= f_sx(w581, 8);
    w583 <= w582(7 downto 7);
    w584 <= not w583;
    w585 <= w582(6 downto 0);
    w586 <= "0";
    w587 <= "0";
    w588 <= w584 & w585 & w586 & w587;
    w589 <= (0 => p_av(63));
    w590 <= "1000000000";
    w591 <= w588 when w589(0) = '1' else w590;
    w592 <= f_sx(n_z_c_d1, 7) when w580(0) = '1' else f_sx(n_z_c, 7);
    w593 <= f_sx(w592, 8);
    w594 <= w593(7 downto 7);
    w595 <= not w594;
    w596 <= w593(6 downto 0);
    w597 <= "0";
    w598 <= "0";
    w599 <= w595 & w596 & w597 & w598;
    w600 <= (0 => p_av(63));
    w601 <= "1000000000";
    w602 <= w599 when w600(0) = '1' else w601;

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
            if p_ax(3) = '1' then n_dx <= n_dx + 2; elsif s_sd = '1' then n_dx <= to_unsigned(4096 - 723, 12); elsif s_md = '1' then n_dx <= to_unsigned(4096 - 1283, 12); else n_dx <= to_unsigned(4096 - 1923, 12); end if;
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
            n_s_z <= w12;
            n_s_zl <= w21;
            n_s_bar <= w22;
            n_s_g <= w32;
            n_s_r <= w35;
            n_xl <= w40;
            n_s_y <= w49;
            n_s_y_d1 <= n_s_y;
            n_s_y_d2 <= n_s_y_d1;
            n_s_y_d3 <= n_s_y_d2;
            n_s_c <= w57;
            n_s_c_d1 <= n_s_c;
            n_s_c_d2 <= n_s_c_d1;
            n_s_c_d3 <= n_s_c_d2;
            n_la_x1 <= w71;
            n_la_s1 <= w72;
            n_la_s1_d1 <= n_la_s1;
            n_x_dy <= w73;
            n_x_dy_d1 <= n_x_dy;
            n_x_dc <= w74;
            n_x_dc_d1 <= n_x_dc;
            n_la_x3 <= w88;
            n_la_s3 <= w89;
            n_x_my <= w91;
            n_x_mc <= w93;
            n_la_k <= w96;
            n_la_c <= w100;
            n_la_v <= w103;
            n_la_v_d1 <= n_la_v;
            n_x_ty <= w107;
            n_x_tc <= w111;
            n_la_kc <= w112;
            n_x_wy <= w114;
            n_x_wc <= w116;
            n_la <= w118;
            n_la_d1 <= n_la;
            n_ly <= w123;
            n_lt <= w124;
            n_lt_d1 <= n_lt;
            n_lt_d2 <= n_lt_d1;
            n_lt_d3 <= n_lt_d2;
            n_lt_d4 <= n_lt_d3;
            n_lt_d5 <= n_lt_d4;
            n_an_m <= w131;
            n_an_m_d1 <= n_an_m;
            n_an_m_d2 <= n_an_m_d1;
            q_an_r <= unsigned(C_an_r(to_integer(w132)));
            n_an_r <= q_an_r;
            n_an_r_d1 <= n_an_r;
            n_an_i <= w135;
            n_an_q <= w138;
            n_trk <= "00";
            if p_ax(17) = '1' then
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
            n_an_t <= w148;
            n_an <= w156;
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
            r_ro_e <= w157(0) or w158(0);
            r_ro_c <= w158(0);
            if o_ro_0 = '1' then r_ro_i <= f_put(c_a, 19, 5); else r_ro_i <= f_zx(r_ro_s, 19) xor (18 downto 0 => w158(0)); end if;
            if o_ro_0 = '1' then n_ro <= (others => '0'); elsif r_ro_l = '1' or r_ro_e = '1' then n_ro <= r_ro_v(19 downto 1); end if;
            n_af <= w164;
            n_es <= w167;
            n_es_d1 <= n_es;
            n_es_d2 <= n_es_d1;
            n_es_d3 <= n_es_d2;
            n_p2 <= w177;
            n_p2_d1 <= n_p2;
            n_p2_d2 <= n_p2_d1;
            n_p2_d3 <= n_p2_d2;
            n_p2_d4 <= n_p2_d3;
            n_p2_d5 <= n_p2_d4;
            n_b1 <= w187;
            n_sqx_0 <= w192;
            n_sqx_1 <= w193;
            if p_ax(23) = '0' and p_ax(22) = '1' then n_run <= "0"; else n_run <= not n_run; end if;
            n_b2 <= w196;
            n_sqx <= w198;
            n_fe <= w201;
            n_fe_d1 <= n_fe;
            n_fe_d2 <= n_fe_d1;
            n_fe_d3 <= n_fe_d2;
            n_fe_d4 <= n_fe_d3;
            n_fe_d5 <= n_fe_d4;
            n_eo <= w202;
            n_eo_d1 <= n_eo;
            n_eo_d2 <= n_eo_d1;
            n_eo_d3 <= n_eo_d2;
            n_eo_d4 <= n_eo_d3;
            n_eo_d5 <= n_eo_d4;
            n_bd <= w205;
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
            n_sw <= w208;
            if o_mt_a = '1' then a_mt <= f_put(c_a, 6, 0); end if;
            if o_mt_d = '1' then r_mt(to_integer(a_mt)) <= std_logic_vector(c_a(15 downto 0)); end if;
            q_mt <= unsigned(r_mt(to_integer(w214)));
            n_mt <= q_mt;
            n_mt_d1 <= n_mt;
            if p_ax(25) = '1' then
                n_xox <= n_xox + 1;
            else
                n_xox <= to_unsigned(2, 2);
            end if;
            n_sm_0 <= w216;
            n_sm_1 <= w218;
            n_qh <= w224;
            n_qh_d1 <= n_qh;
            n_qh_d2 <= n_qh_d1;
            n_qh_d3 <= n_qh_d2;
            n_sm <= w227;
            n_th <= w235;
            n_at <= w237;
            n_at_d1 <= n_at;
            if p_ax(28) = '1' then
                n_xoxx <= n_xoxx + 1;
            else
                n_xoxx <= to_unsigned(2, 2);
            end if;
            n_zb <= w238;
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
            n_li <= w242;
            n_lx <= w246;
            n_aq <= w252;
            n_lv <= w261;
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
            n_lg <= w264;
            n_fd <= w268;
            n_sn_a <= w273;
            n_sn_a_d1 <= n_sn_a;
            n_sn_a_d2 <= n_sn_a_d1;
            n_sn_s <= w275;
            n_sn_f <= w276;
            n_sn_n <= w277;
            n_sn_n_d1 <= n_sn_n;
            n_sn_n_d2 <= n_sn_n_d1;
            n_sn_n_d3 <= n_sn_n_d2;
            n_sn_n_d4 <= n_sn_n_d3;
            n_sn_n_d5 <= n_sn_n_d4;
            n_sn_n_d6 <= n_sn_n_d5;
            n_sn_n_d7 <= n_sn_n_d6;
            n_sn_n_d8 <= n_sn_n_d7;
            n_cut <= w278;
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
            n_mh <= w283;
            n_zn <= w298;
            n_sn_m_0 <= w300;
            n_sn_m_1 <= w302;
            n_ma <= w304;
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
            n_sn_m <= w307;
            if o_rs_s = '1' then r_rs_s <= f_put(c_a, 8, 0); end if;
            r_rs_l <= o_rs_0;
            r_rs_e <= w308(0) or w309(0);
            r_rs_c <= w309(0);
            if o_rs_0 = '1' then r_rs_i <= f_put(c_a, 17, 3); else r_rs_i <= f_zx(r_rs_s, 17) xor (16 downto 0 => w309(0)); end if;
            if o_rs_0 = '1' then n_rs <= (others => '0'); elsif r_rs_l = '1' or r_rs_e = '1' then n_rs <= r_rs_v(17 downto 1); end if;
            n_sn <= w311;
            n_pr_0 <= w314;
            n_pr_1 <= w316;
            n_pr_2 <= w318;
            n_pr_2_d1 <= n_pr_2;
            n_pr_s76 <= w320;
            n_pr <= w323;
            n_pr_d1 <= n_pr;
            n_v0 <= w327;
            n_u0 <= w331;
            n_u0_d1 <= n_u0;
            n_v1 <= w335;
            n_v2 <= w339;
            n_v2_d1 <= n_v2;
            if p_ax(39) = '1' then
                n_xoxxx <= n_xoxxx + 1;
            else
                n_xoxxx <= to_unsigned(2, 2);
            end if;
            n_uu <= w342;
            n_vv <= w344;
            if p_ax(40) = '1' then
                n_xoxxxx <= n_xoxxxx + 1;
            else
                n_xoxxxx <= to_unsigned(2, 2);
            end if;
            if p_ax(40) = '1' then
                n_xoxxxxx <= n_xoxxxxx + 1;
            else
                n_xoxxxxx <= to_unsigned(2, 2);
            end if;
            n_c_u <= w350;
            n_c_v <= w356;
            n_c_cu <= w363;
            n_c_cv <= w370;
            n_c_ve <= w378;
            n_c_vo <= w380;
            n_c_vf <= w390;
            n_c_vf_d1 <= n_c_vf;
            n_c_vf_d2 <= n_c_vf_d1;
            n_c_vf_d3 <= n_c_vf_d2;
            n_c_vf_d4 <= n_c_vf_d3;
            n_c_vf_d5 <= n_c_vf_d4;
            n_c_vf_d6 <= n_c_vf_d5;
            n_c_ue <= w398;
            n_c_uo <= w400;
            n_c_uf <= w410;
            n_c_uf_d1 <= n_c_uf;
            n_c_uf_d2 <= n_c_uf_d1;
            n_c_uf_d3 <= n_c_uf_d2;
            n_c_qe <= w418;
            n_c_qo <= w420;
            n_c_qf <= w430;
            n_c_qf_d1 <= n_c_qf;
            n_c_qf_d2 <= n_c_qf_d1;
            n_c_qf_d3 <= n_c_qf_d2;
            n_c_qf_d4 <= n_c_qf_d3;
            n_c_qf_d5 <= n_c_qf_d4;
            n_c_qf_d6 <= n_c_qf_d5;
            n_c_pe <= w438;
            n_c_po <= w440;
            n_c_pf <= w450;
            n_c_pf_d1 <= n_c_pf;
            n_c_pf_d2 <= n_c_pf_d1;
            n_c_pf_d3 <= n_c_pf_d2;
            if p_ax(43) = '1' then
                n_xoxxxxxx <= n_xoxxxxxx + 1;
            else
                n_xoxxxxxx <= to_unsigned(2, 2);
            end if;
            if h_s(0) = '0' then n_st00 <= unsigned(q_s00); end if;
            n_st00_d1 <= n_st00;
            n_st00_d2 <= n_st00_d1;
            if h_s(1) = '0' then n_st01 <= unsigned(q_s01); end if;
            if h_s(2) = '0' then n_st10 <= unsigned(q_s10); end if;
            n_st10_d1 <= n_st10;
            n_st10_d2 <= n_st10_d1;
            if h_s(3) = '0' then n_st11 <= unsigned(q_s11); end if;
            if h_c(0) = '0' and w451(0) = '1' then n_sc00 <= unsigned(q_c00(3 downto 0)); elsif h_c(0) = '0' and w451(0) = '0' then n_sc00 <= unsigned(q_c00(7 downto 4)); end if;
            n_sc00_d1 <= n_sc00;
            n_sc00_d2 <= n_sc00_d1;
            if h_c(1) = '0' and w451(0) = '1' then n_sc01 <= unsigned(q_c01(3 downto 0)); elsif h_c(1) = '0' and w451(0) = '0' then n_sc01 <= unsigned(q_c01(7 downto 4)); end if;
            if h_c(2) = '0' and w451(0) = '1' then n_sc10 <= unsigned(q_c10(3 downto 0)); elsif h_c(2) = '0' and w451(0) = '0' then n_sc10 <= unsigned(q_c10(7 downto 4)); end if;
            n_sc10_d1 <= n_sc10;
            n_sc10_d2 <= n_sc10_d1;
            if h_c(3) = '0' and w451(0) = '1' then n_sc11 <= unsigned(q_c11(3 downto 0)); elsif h_c(3) = '0' and w451(0) = '0' then n_sc11 <= unsigned(q_c11(7 downto 4)); end if;
            n_l_yd0 <= w452;
            n_l_yd1 <= w453;
            n_l_cd0 <= w454;
            n_l_cd1 <= w455;
            n_l_ym0 <= w457;
            n_l_ym1 <= w459;
            n_l_cm0 <= w461;
            n_l_cm1 <= w463;
            n_l_yh0 <= w466;
            n_l_yh0_d1 <= n_l_yh0;
            n_l_yh0_d2 <= n_l_yh0_d1;
            n_l_yh0_d3 <= n_l_yh0_d2;
            n_l_yh1 <= w469;
            n_l_ch0 <= w472;
            n_l_ch0_d1 <= n_l_ch0;
            n_l_ch0_d2 <= n_l_ch0_d1;
            n_l_ch0_d3 <= n_l_ch0_d2;
            n_l_ch1 <= w475;
            n_tb <= w477;
            n_kk <= w478;
            n_l_ye <= w479;
            n_l_ce <= w480;
            n_ml_0 <= w482;
            n_ml_1 <= w484;
            n_l_yg_0 <= w486;
            n_l_yg_1 <= w488;
            n_l_cg_0 <= w490;
            n_l_cg_1 <= w492;
            if p_ax(49) = '1' then
                n_xoxxxxxxx <= n_xoxxxxxxx + 1;
            else
                n_xoxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_ml <= w494;
            n_gb <= w495;
            n_l_yg <= w498;
            n_l_cg <= w501;
            n_cw <= w503;
            n_cw_d1 <= n_cw;
            if p_ax(50) = '1' then
                n_xoxxxxxxxx <= n_xoxxxxxxxx + 1;
            else
                n_xoxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_gl <= w506;
            n_sl <= w509;
            n_sl_d1 <= n_sl;
            n_sl_d2 <= n_sl_d1;
            n_sl_d3 <= n_sl_d2;
            n_l_y <= w511;
            n_l_c <= w513;
            n_ta <= w517;
            n_gm <= w520;
            n_gm_d1 <= n_gm;
            n_gm_d2 <= n_gm_d1;
            n_gm_d3 <= n_gm_d2;
            n_k0 <= w523;
            n_k0_d1 <= n_k0;
            n_yt_0 <= w526;
            n_yt_1 <= w528;
            n_sh_y_0 <= w530;
            n_sh_y_1 <= w532;
            n_yt <= w535;
            n_sh_y <= w538;
            n_k1 <= w541;
            n_sh_ys <= w546;
            n_sh_c_0 <= w549;
            n_sh_c_1 <= w551;
            n_ye <= w553;
            n_ye_d1 <= n_ye;
            n_ye_d2 <= n_ye_d1;
            n_ye_d3 <= n_ye_d2;
            n_ye_d4 <= n_ye_d3;
            n_ye_d5 <= n_ye_d4;
            n_ye_d6 <= n_ye_d5;
            n_sh_c <= w556;
            n_sh_cs <= w558;
            n_ke <= w560;
            n_ke_d1 <= n_ke;
            n_ke_d2 <= n_ke_d1;
            n_ke_d3 <= n_ke_d2;
            n_ke_d4 <= n_ke_d3;
            n_z_a <= w561;
            n_z_ca <= w562;
            n_z_s <= w564;
            n_z_c <= w568;
            n_z_c_d1 <= n_z_c;
            n_z_c_d2 <= n_z_c_d1;
            n_z_3 <= w570;
            n_z_0 <= w571;
            if p_ax(63) = '1' then
                n_xoxxxxxxxxx <= n_xoxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_oy <= w579;
            n_ou <= w591;
            n_ov <= w602;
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

end architecture safecracker;
