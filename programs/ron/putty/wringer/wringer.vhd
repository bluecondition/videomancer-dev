-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Wringer
-- Author:              czartroniks
--
-- The picture wrapped round upright columns with flat sides, and wrung like a wet towel. The columns turn, and the further up or down, the further they have turned: the
-- sides run round them like the stripes of a barber's pole. A warm lamp stands on one side, a cold one on the other. Every line keeps its full sharpness: it is only
-- squeezed, turned over and moved sideways.
--
-- Engine:
--   picture  the line before the one that is drawn, in block RAM, read at any place (every pixel's brightness; colour by groups of four)
--   sides    while a line is shown, a second small pipeline works out one side of a column after the other for the next line: its two corners (two parabolas in place of the
--            sine), one over its width, and the light of three lamps, all by turns through one square and one product. A painter writes the side's number over the pixels
--            between its corners, eight pixels a clock, into a line bank (255: nothing there). Neighbouring columns reach into each other: a column begins where it comes
--            out in front of the one to its left
--   pixels   the number of the side on top picks three words: its middle and which way round the picture is on it, how much it is squeezed, its light and its colour
--
-- Latency: 44 clocks in every mode. processing_delay_clks = 44.
--
-- Controls:
--   registers_in(0)     K1  Columns       one thick column to seven thin ones
--   registers_in(1)     K2  Turn Speed    how fast the columns turn
--   registers_in(2)     K3  Tight         wrung evenly from top to bottom, or all of it in the middle
--   registers_in(3)     K4  Sides         two (a flat strip) to six on every column
--   registers_in(4)     K5  Lamps         white light, or a warm lamp on one side and a cold one on the other
--   registers_in(5)     K6  Camera        strength of the camera over the printed test sheet
--   registers_in(6)(0)  S7  Picture       In Strips / On Each: a column shows its own strip of the picture, or the whole picture on each side
--   registers_in(6)(1)  S8  Neighbours    Alike / Opposed: every other column turns and is wrung the other way
--   registers_in(6)(2)  S9  Waist         Off / On: the columns grow thin where they are wrung
--   registers_in(6)(3)  S10 Surface       Solid / See-through: the back of the column shines through
--   registers_in(6)(4)  S11 Source        Video / Osc: the test sheet alone
--   registers_in(7)     P12 Wring         how far the columns are wrung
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

architecture wringer of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 44;
    constant C_T  : natural := 40;    -- the pipeline's last clock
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
    --| w2t = [3840, 3840, 2560, 1440, 1440, 1440, 1440]
    --| # for two to six sides: a full turn in units, one over (a quarter of that) squared, the widest side in widths of the column
    --| nst = [4, 6, 4, 5, 6]
    --| c4t = [32767, 14563, 32767, 20971, 14563]
    --| fwt = [32767, 29131, 24576, 20972, 18219]
    --| kxt = [32767, 7430, 6431, 3744, 2474]
    --| g2 = g2 + ((k2 - g2) >> 3)
    --| g3 = g3 + ((k3 - g3) >> 3)
    --| g5 = g5 + ((k5 - g5) >> 3)
    --| g12 = g12 + ((p12 - g12) >> 3)
    --| if abs(k1 - h1) >= 160:
    --|     h1 = k1
    --| if abs(k4 - h4) >= 160:
    --|     h4 = k4
    --| # how many columns with how many sides
    --| n = ((h1 * 0.2187) >> 10) + 1
    --| j = (h4 * 0.156) >> 10
    --| nu = nst[j]
    --| c4 = c4t[j]
    --| fw = fwt[j]
    --| kq = kxt[j]
    --| u2 = 0
    --| n3 = 0
    --| q = n + n
    --| if j < 2:
    --|     u2 = 1
    --| if j >= 3:
    --|     n3 = 1
    --|     q = q + n
    --| nit = q
    --| qn = nu
    --| o1 = nu * 11.2
    --| o2 = nu * 21.4
    --| # how wide a column is (1/16 pixels), and twice as far as its corners reach (1/8 pixels)
    --| w2 = w2t[i]
    --| wp = div(w2, n << 12)
    --| pw = wp >> 2
    --| pi = wp >> 2
    --| p0 = wp >> 3
    --| hw = wp >> 5
    --| if s7 < 0:
    --|     pi = 0
    --|     p0 = w2
    --|     hw = w2 >> 2
    --| q = 18514
    --| if n < 3:
    --|     q = 20890
    --| if n < 2:
    --|     q = 23265
    --| r8 = wp * q
    --| pit = min(max(((r8 * fw) >> 6) + 1, 5), 255)
    --| wa = 0
    --| if s9 < 0:
    --|     wa = g12 * 0.38 + 9830
    --| iw = g3 * 0.275 + 10650
    --| q = 0
    --| if s8 < 0:
    --|     q = 1
    --| ot = q
    --| q = 0
    --| if s10 < 0:
    --|     q = 1
    --| st = q
    --| # the lamps
    --| q = 32767 - g5
    --| c1 = (q * 0.95) >> 8
    --| a1 = ((q * 0.57) * c4) >> 7
    --| g0 = (q * 0.12 + 3277) >> 8
    --| c2 = (g5 * 0.58) >> 8
    --| a2 = ((g5 * 0.348) * c4) >> 7
    --| c3 = g5 >> 9
    --| a3 = ((g5 * 0.3) * c4) >> 7
    --| eg = (g5 >> 9) + 25
    --| # how far they are wrung, and how fast they turn
    --| b = nu << 12
    --| t8 = t8 + fs * 0.01358
    --| a = ((g12 * g12) * b) * 0.65
    --| a = (a * sin(t8)) * 0.12 + a
    --| a8 = min(a, 2047) << 3
    --| pv = pv - (((g2 * g2) * b) * 0.0865 + b * 0.0017) * fs
    --| pr = 0
    --| y = (lp >> 3) - 17280
    --| dy = lp >> 2
    --| yn = y
    --| calc()
    --| send()
    --| while True:
    --|     sqv = y * y + x0 + srt
    --|     calc()
    --|     wait()
    --|     sy = y
    --|     sh = y + sht
    --|     sq = sqv
    --|     send()
    --|     y = y + dy
    --| def calc():
    --|     # how far the columns have turned at the line yn, and how thick they are there
    --|     global yn, e1, e2, e3, e4
    --|     d = yn * 0.945
    --|     yn = yn + dy
    --|     z = min(max(d * 0.625, -4060), 4060) << 3
    --|     t = z * z
    --|     z = ((z - t * z) >> 1) + z
    --|     d = d + d
    --|     q = (z - d) * g3 + d
    --|     if a < 2048:
    --|         v = (q * a8) << 1
    --|     else:
    --|         v = (q * a) << 4
    --|     e1 = v + pv
    --|     r = r8
    --|     if s9 < 0:
    --|         t = min(abs(d) * iw, 8191) << 2
    --|         t = 32767 - t * t
    --|         r = r - (r * wa) * (t * t)
    --|     e2 = r >> 3
    --|     e3 = (r * c4) >> 3
    --|     e4 = min((r * kq) >> 2, 1023)
    --| def send():
    --|     global pr
    --|     va = e1
    --|     rr = e2
    --|     ra = e3
    --|     kx = e4
    --|     go = pr
    --|     pr = 1 - pr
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
        x"080D", x"82CF", x"8803", x"06F8", x"82CE", x"06F0", x"82CD", x"0234",  -- 000
        x"880A", x"080C", x"D010", x"0805", x"4235", x"1236", x"4237", x"880A",  -- 008
        x"0807", x"4238", x"82D7", x"02D6", x"32D7", x"82D6", x"0807", x"4239",  -- 016
        x"82D7", x"02D5", x"32D7", x"82D5", x"0801", x"32DF", x"423A", x"12DF",  -- 024
        x"82DF", x"0802", x"32DE", x"423A", x"12DE", x"82DE", x"0804", x"32DD",  -- 032
        x"423A", x"12DD", x"82DD", x"0806", x"32E7", x"423A", x"12E7", x"82E7",  -- 040
        x"0800", x"32E6", x"E034", x"423B", x"323C", x"D038", x"0800", x"82E6",  -- 048
        x"0803", x"32E5", x"E03C", x"423B", x"323C", x"D040", x"0803", x"82E5",  -- 056
        x"02E6", x"423D", x"4237", x"123E", x"82EF", x"02E5", x"423F", x"4237",  -- 064
        x"82F7", x"8803", x"06E0", x"82FF", x"06D8", x"820A", x"06D0", x"820B",  -- 072
        x"06C8", x"820C", x"0234", x"8818", x"8824", x"02EF", x"12EF", x"820D",  -- 080
        x"02F7", x"3240", x"E05D", x"023E", x"8818", x"02F7", x"3241", x"D065",  -- 088
        x"023E", x"8824", x"020D", x"12EF", x"820D", x"020D", x"8841", x"02FF",  -- 096
        x"8828", x"4242", x"12FF", x"1810", x"1810", x"1810", x"8882", x"02FF",  -- 104
        x"4243", x"12FF", x"1810", x"1810", x"1810", x"1810", x"8844", x"02CF",  -- 112
        x"8803", x"06E8", x"820E", x"82D7", x"02EF", x"1810", x"1810", x"1810",  -- 120
        x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 128
        x"1810", x"820F", x"02D7", x"8210", x"0244", x"8178", x"C15C", x"8211",  -- 136
        x"4245", x"8860", x"0211", x"4245", x"880C", x"0211", x"423A", x"8812",  -- 144
        x"0211", x"4246", x"8821", x"0808", x"E0A3", x"0234", x"880C", x"020E",  -- 152
        x"8812", x"4245", x"8821", x"0247", x"820D", x"02EF", x"3241", x"E0AA",  -- 160
        x"0248", x"820D", x"02EF", x"3240", x"E0AF", x"0249", x"820D", x"0211",  -- 168
        x"420D", x"8212", x"420B", x"4238", x"123E", x"324A", x"E0B8", x"0234",  -- 176
        x"124A", x"324B", x"D0BC", x"0234", x"124B", x"8822", x"0234", x"8214",  -- 184
        x"080A", x"E0C6", x"02E7", x"424C", x"124D", x"8214", x"02DE", x"424E",  -- 192
        x"124F", x"8215", x"0234", x"820D", x"0809", x"E0D0", x"023E", x"820D",  -- 200
        x"020D", x"8881", x"0234", x"820D", x"080B", x"E0D8", x"023E", x"820D",  -- 208
        x"020D", x"8811", x"0250", x"32DD", x"820D", x"4251", x"4252", x"8904",  -- 216
        x"020D", x"4253", x"420A", x"4254", x"8884", x"020D", x"4255", x"1256",  -- 224
        x"4252", x"8908", x"02DD", x"4257", x"4252", x"8888", x"02DD", x"4258",  -- 232
        x"420A", x"4254", x"8848", x"02DD", x"4239", x"8850", x"02DD", x"424D",  -- 240
        x"420A", x"4254", x"8830", x"02DD", x"4239", x"1259", x"8814", x"02FF",  -- 248
        x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 256
        x"1810", x"1810", x"1810", x"1810", x"8216", x"0807", x"425A", x"1217",  -- 264
        x"8217", x"02E7", x"42E7", x"4216", x"425B", x"8218", x"0217", x"8219",  -- 272
        x"025C", x"8197", x"C179", x"4218", x"4255", x"1218", x"8218", x"325D",  -- 280
        x"D122", x"0234", x"125D", x"1810", x"1810", x"1810", x"821A", x"0216",  -- 288
        x"425E", x"82D7", x"02DF", x"42DF", x"4216", x"425F", x"12D7", x"4807",  -- 296
        x"8213", x"021B", x"3213", x"821B", x"0234", x"821C", x"02CE", x"423A",  -- 304
        x"3260", x"821D", x"02CE", x"4245", x"821E", x"021D", x"821F", x"0261",  -- 312
        x"81FB", x"C198", x"0262", x"8209", x"C1FC", x"021D", x"421D", x"12CD",  -- 320
        x"12D5", x"8220", x"0263", x"81FB", x"C198", x"A000", x"021D", x"8806",  -- 328
        x"12D6", x"8805", x"0220", x"8809", x"0264", x"8209", x"C1FC", x"021D",  -- 336
        x"121E", x"821D", x"C145", x"C15B", x"0234", x"8221", x"0265", x"8222",  -- 344
        x"0234", x"3222", x"E177", x"0221", x"1221", x"8221", x"0210", x"1210",  -- 352
        x"320F", x"8223", x"D170", x"8210", x"0221", x"123E", x"8221", x"C173",  -- 360
        x"0210", x"1210", x"8210", x"0222", x"323E", x"8222", x"C160", x"0221",  -- 368
        x"C15C", x"0219", x"3235", x"D180", x"0250", x"3219", x"8219", x"C186",  -- 376
        x"0219", x"3266", x"E186", x"023B", x"3219", x"8219", x"0219", x"1219",  -- 384
        x"8219", x"4219", x"8224", x"4267", x"8225", x"0268", x"3225", x"4224",  -- 392
        x"8226", x"0269", x"3226", x"8227", x"0219", x"4227", x"1810", x"C179",  -- 400
        x"021F", x"426A", x"8228", x"021F", x"121E", x"821F", x"0228", x"426B",  -- 408
        x"326C", x"E1A3", x"0234", x"126C", x"326D", x"D1A7", x"0234", x"126D",  -- 416
        x"1810", x"1810", x"1810", x"822B", x"422B", x"822C", x"422B", x"8229",  -- 424
        x"022B", x"3229", x"4235", x"122B", x"822B", x"0228", x"1228", x"8228",  -- 432
        x"022B", x"3228", x"42DE", x"1228", x"822D", x"0218", x"326E", x"E1C5",  -- 440
        x"022D", x"421A", x"1810", x"822E", x"C1CC", x"022D", x"4218", x"1810",  -- 448
        x"1810", x"1810", x"1810", x"822E", x"022E", x"121B", x"822F", x"0212",  -- 456
        x"8230", x"080A", x"E1EC", x"0228", x"E1D6", x"423B", x"4215", x"326F",  -- 464
        x"D1DA", x"0234", x"126F", x"1810", x"1810", x"822C", x"422C", x"8229",  -- 472
        x"0250", x"3229", x"822C", x"422C", x"8229", x"0230", x"4214", x"4229",  -- 480
        x"822A", x"0230", x"322A", x"8230", x"0230", x"423A", x"8231", x"0230",  -- 488
        x"420A", x"423A", x"8232", x"0230", x"420C", x"4245", x"3270", x"D1F9",  -- 496
        x"0234", x"1270", x"8233", x"C198", x"022F", x"8842", x"0231", x"8902",  -- 504
        x"0232", x"8901", x"0233", x"8890", x"021C", x"88A0", x"023E", x"321C",  -- 512
        x"821C", x"C1FC", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 520
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 528
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 536
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 544
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 552
        x"0000", x"0000", x"0000", x"0000", x"0000", x"4000", x"0190", x"0020",  -- 560
        x"0200", x"0040", x"1000", x"8000", x"00A0", x"1BFE", x"0001", x"13F8",  -- 568
        x"0002", x"0003", x"3333", x"2B33", x"C08F", x"2000", x"0400", x"4852",  -- 576
        x"519A", x"5AE1", x"0005", x"00FF", x"30A4", x"2666", x"2333", x"299A",  -- 584
        x"7FFF", x"799A", x"0080", x"48F6", x"0100", x"0F5C", x"0CCD", x"4A3D",  -- 592
        x"2C8B", x"0019", x"01BD", x"5333", x"C11B", x"07FF", x"0038", x"0B12",  -- 600
        x"4380", x"C142", x"C145", x"C14D", x"C157", x"000F", x"C000", x"04A7",  -- 608
        x"292B", x"647C", x"78F6", x"5000", x"F024", x"0FDC", x"0800", x"1FFF",  -- 616
        x"03FF", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 624
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 632
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 640
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 648
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 656
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 664
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 672
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 680
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 688
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 696
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 704
        x"7FFF", x"1D06", x"191F", x"0EA0", x"09AA", x"0000", x"0000", x"0000",  -- 712
        x"7FFF", x"71CB", x"6000", x"51EC", x"472B", x"0000", x"0000", x"0000",  -- 720
        x"7FFF", x"38E3", x"7FFF", x"51EB", x"38E3", x"0000", x"0000", x"0000",  -- 728
        x"0004", x"0006", x"0004", x"0005", x"0006", x"0000", x"0000", x"0000",  -- 736
        x"0F00", x"0F00", x"0A00", x"05A0", x"05A0", x"05A0", x"05A0", x"0000",  -- 744
        x"7080", x"7080", x"7080", x"3F48", x"3F48", x"3F48", x"3F48", x"0000",  -- 752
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

    -- two lines of the picture: the one that arrives is written, the one before it is read. Brightness of every pixel (even and odd ones apart), and the
    -- means of four pixels (SD: two) of brightness, Cr and Cb (even and odd groups apart; the first group is number 1)
    type t_ly is array (0 to 2047) of std_logic_vector(7 downto 0);
    type t_lk is array (0 to 511) of std_logic_vector(15 downto 0);
    signal r_l0, r_l1 : t_ly := (others => (others => '0'));
    signal r_k0, r_k1 : t_lk := (others => (others => '0'));
    signal q_l0, q_l1 : std_logic_vector(7 downto 0) := (others => '0');
    signal q_k0, q_k1 : std_logic_vector(15 downto 0) := (others => '0');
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

    -- the painter: works out one strip after the other for the next line (a pipeline of its own, signals k_*; a strip has C_PITCH clocks or more) and writes its
    -- number over the pixels it covers, eight pixels a clock. Two lines: one is painted while the other is shown
    type t_sp is array (0 to 511) of std_logic_vector(7 downto 0);
    signal r_p0, r_p1, r_p2, r_p3, r_p4, r_p5, r_p6, r_p7 : t_sp := (others => (others => '1'));
    type t_sq is array (0 to 7) of unsigned(7 downto 0);
    signal q_p    : t_sq := (others => (others => '0'));
    signal p_pwe  : std_logic_vector(7 downto 0) := (others => '0');
    signal p_pwa  : unsigned(8 downto 0) := (others => '0');
    signal p_pwd  : std_logic_vector(7 downto 0) := (others => '1');
    signal p_pra  : unsigned(8 downto 0);
    signal p_pcn  : unsigned(10 downto 0) := (others => '0');
    signal p_psl  : unsigned(2 downto 0) := (others => '0');
    signal i_half : unsigned(0 downto 0) := "0";
    signal p_clr, p_cl0 : std_logic := '0';
    signal p_cw   : unsigned(7 downto 0) := (others => '0');
    signal i_slot : unsigned(7 downto 0) := (others => '0');
    signal i_item : unsigned(4 downto 0) := (others => '0');
    signal i_run  : unsigned(0 downto 0) := "0";
    signal p_a, p_b : unsigned(10 downto 0) := (others => '0');
    signal p_new, p_bsy, p_fst : std_logic := '0';
    signal p_id   : std_logic_vector(7 downto 0) := (others => '0');
    signal p_wd, p_wl : unsigned(7 downto 0) := (others => '0');
    signal p_ml, p_mh : std_logic_vector(7 downto 0) := (others => '0');
    signal p_eql  : std_logic;
    signal p_idb  : std_logic_vector(7 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_cm : signal is true;
    attribute no_rw_check of r_l0 : signal is true;
    attribute no_rw_check of r_l1 : signal is true;
    attribute no_rw_check of r_k0 : signal is true;
    attribute no_rw_check of r_k1 : signal is true;
    attribute no_rw_check of r_p0 : signal is true;
    attribute no_rw_check of r_p1 : signal is true;
    attribute no_rw_check of r_p2 : signal is true;
    attribute no_rw_check of r_p3 : signal is true;
    attribute no_rw_check of r_p4 : signal is true;
    attribute no_rw_check of r_p5 : signal is true;
    attribute no_rw_check of r_p6 : signal is true;
    attribute no_rw_check of r_p7 : signal is true;

    -- outputs of the processor
    signal o_x : std_logic;
    signal o_sh : std_logic;
    signal o_sy : std_logic;
    signal o_sq : std_logic;
    signal o_cam : std_logic;
    signal o_st : std_logic;
    signal o_pi : std_logic;
    signal o_p0 : std_logic;
    signal o_hw : std_logic;
    signal o_eg : std_logic;
    signal o_pit : std_logic;
    signal o_nit : std_logic;
    signal o_u2 : std_logic;
    signal o_n3 : std_logic;
    signal o_va : std_logic;
    signal o_ot : std_logic;
    signal o_qn : std_logic;
    signal o_o2 : std_logic;
    signal o_o1 : std_logic;
    signal o_ra : std_logic;
    signal o_a3 : std_logic;
    signal o_a2 : std_logic;
    signal o_a1 : std_logic;
    signal o_rr : std_logic;
    signal o_c3 : std_logic;
    signal o_c2 : std_logic;
    signal o_c1 : std_logic;
    signal o_pw : std_logic;
    signal o_kx : std_logic;
    signal o_g0 : std_logic;
    signal o_go : std_logic;

    -- the pixel pipeline
    signal p_sh : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_sy : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_cam : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_st : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_pi : unsigned(12 downto 0) := to_unsigned(0, 13);
    signal p_p0 : unsigned(11 downto 0) := to_unsigned(0, 12);
    signal p_hw : unsigned(9 downto 0) := to_unsigned(0, 10);
    signal p_eg : unsigned(6 downto 0) := to_unsigned(0, 7);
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
    signal n_id : unsigned(7 downto 0) := (others => '0');
    signal n_id_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d6 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d7 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d8 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d9 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d10 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d11 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d12 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d13 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d14 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d15 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d16 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d17 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d18 : unsigned(7 downto 0) := (others => '0');
    signal n_id_d19 : unsigned(7 downto 0) := (others => '0');
    signal n_xw : unsigned(15 downto 0) := (others => '0');
    type t_xw is array (0 to 63) of std_logic_vector(15 downto 0);
    signal r_xw : t_xw := (others => (others => '0'));
    attribute no_rw_check of r_xw : signal is true;
    signal q_xw : unsigned(15 downto 0) := (others => '0');
    signal w70 : unsigned(4 downto 0);
    signal w71 : unsigned(5 downto 0);
    signal n_xw_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_xw_d2 : unsigned(15 downto 0) := (others => '0');
    signal n_xw_d3 : unsigned(15 downto 0) := (others => '0');
    signal n_xw_d4 : unsigned(15 downto 0) := (others => '0');
    signal n_xw_d5 : unsigned(15 downto 0) := (others => '0');
    signal n_xw_d6 : unsigned(15 downto 0) := (others => '0');
    signal n_xp : unsigned(11 downto 0) := (others => '0');
    signal n_rw : unsigned(15 downto 0) := (others => '0');
    type t_rw is array (0 to 63) of std_logic_vector(15 downto 0);
    signal r_rw : t_rw := (others => (others => '0'));
    attribute no_rw_check of r_rw : signal is true;
    signal q_rw : unsigned(15 downto 0) := (others => '0');
    signal w72 : unsigned(4 downto 0);
    signal w73 : unsigned(5 downto 0);
    signal n_rw_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_rw_d2 : unsigned(15 downto 0) := (others => '0');
    signal n_d : unsigned(12 downto 0) := (others => '0');
    signal w74 : unsigned(12 downto 0);
    signal w75 : unsigned(12 downto 0);
    signal w76 : unsigned(13 downto 0);
    signal w77 : unsigned(12 downto 0);
    signal n_d1 : unsigned(13 downto 0) := (others => '0');
    signal w78 : unsigned(0 downto 0);
    signal w79 : unsigned(13 downto 0);
    signal w80 : unsigned(5 downto 0);
    signal w81 : unsigned(7 downto 0);
    signal w82 : unsigned(13 downto 0);
    signal w83 : unsigned(3 downto 0);
    signal w84 : unsigned(0 downto 0);
    signal w85 : unsigned(13 downto 0);
    signal w86 : unsigned(9 downto 0);
    signal w87 : unsigned(3 downto 0);
    signal w88 : unsigned(13 downto 0);
    signal w89 : unsigned(0 downto 0);
    signal w90 : unsigned(13 downto 0);
    signal n_d2 : unsigned(13 downto 0) := (others => '0');
    signal w91 : unsigned(11 downto 0);
    signal w92 : unsigned(1 downto 0);
    signal w93 : unsigned(13 downto 0);
    signal w94 : unsigned(3 downto 0);
    signal w95 : unsigned(0 downto 0);
    signal w96 : unsigned(13 downto 0);
    signal w97 : unsigned(12 downto 0);
    signal w98 : unsigned(0 downto 0);
    signal w99 : unsigned(13 downto 0);
    signal w100 : unsigned(0 downto 0);
    signal w101 : unsigned(13 downto 0);
    signal n_o_0 : unsigned(16 downto 0) := (others => '0');
    signal w102 : unsigned(12 downto 0);
    signal w103 : unsigned(13 downto 0);
    signal w104 : unsigned(0 downto 0);
    signal w105 : unsigned(9 downto 0);
    signal w106 : unsigned(10 downto 0);
    signal w107 : unsigned(3 downto 0);
    signal w108 : unsigned(16 downto 0);
    signal n_o_1 : unsigned(16 downto 0) := (others => '0');
    signal w109 : unsigned(3 downto 0);
    signal w110 : unsigned(16 downto 0);
    signal n_o_2 : unsigned(15 downto 0) := (others => '0');
    signal w111 : unsigned(2 downto 0);
    signal w112 : unsigned(15 downto 0);
    signal n_o_2_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_o_s35 : unsigned(20 downto 0) := (others => '0');
    signal w113 : unsigned(20 downto 0);
    signal w114 : unsigned(20 downto 0);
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
    signal n_o : unsigned(13 downto 0) := (others => '0');
    signal w115 : unsigned(23 downto 0);
    signal w116 : unsigned(23 downto 0);
    signal w117 : unsigned(13 downto 0);
    signal n_of : unsigned(12 downto 0) := (others => '0');
    signal w118 : unsigned(0 downto 0);
    signal w119 : unsigned(12 downto 0);
    signal w120 : unsigned(0 downto 0);
    signal w121 : unsigned(0 downto 0);
    signal w122 : unsigned(0 downto 0);
    signal w123 : unsigned(0 downto 0);
    signal w124 : unsigned(12 downto 0);
    signal n_of_d1 : unsigned(12 downto 0) := (others => '0');
    signal n_ed : unsigned(2 downto 0) := (others => '0');
    signal w125 : unsigned(0 downto 0);
    signal w126 : unsigned(13 downto 0);
    signal w127 : unsigned(12 downto 0);
    signal w128 : unsigned(2 downto 0);
    signal w129 : unsigned(2 downto 0);
    signal w130 : unsigned(0 downto 0);
    signal w131 : unsigned(1 downto 0);
    signal w132 : unsigned(0 downto 0);
    signal w133 : unsigned(0 downto 0);
    signal w134 : unsigned(4 downto 0);
    signal w135 : unsigned(5 downto 0);
    signal w136 : unsigned(2 downto 0);
    signal n_ed_d1 : unsigned(2 downto 0) := (others => '0');
    signal n_ed_d2 : unsigned(2 downto 0) := (others => '0');
    signal n_ed_d3 : unsigned(2 downto 0) := (others => '0');
    signal n_ed_d4 : unsigned(2 downto 0) := (others => '0');
    signal n_ed_d5 : unsigned(2 downto 0) := (others => '0');
    signal n_ed_d6 : unsigned(2 downto 0) := (others => '0');
    signal n_ed_d7 : unsigned(2 downto 0) := (others => '0');
    signal n_ed_d8 : unsigned(2 downto 0) := (others => '0');
    signal n_ed_d9 : unsigned(2 downto 0) := (others => '0');
    signal n_ed_d10 : unsigned(2 downto 0) := (others => '0');
    signal n_ed_d11 : unsigned(2 downto 0) := (others => '0');
    signal n_ed_d12 : unsigned(2 downto 0) := (others => '0');
    signal n_cn : unsigned(2 downto 0) := (others => '0');
    signal w137 : unsigned(2 downto 0);
    signal n_om_0 : unsigned(16 downto 0) := (others => '0');
    signal w138 : unsigned(3 downto 0);
    signal w139 : unsigned(16 downto 0);
    signal n_om_1 : unsigned(16 downto 0) := (others => '0');
    signal w140 : unsigned(3 downto 0);
    signal w141 : unsigned(16 downto 0);
    signal n_xc_0 : unsigned(15 downto 0) := (others => '0');
    signal w142 : unsigned(15 downto 0);
    signal n_om_2 : unsigned(14 downto 0) := (others => '0');
    signal w143 : unsigned(1 downto 0);
    signal w144 : unsigned(14 downto 0);
    signal n_om_s43 : unsigned(20 downto 0) := (others => '0');
    signal w145 : unsigned(20 downto 0);
    signal w146 : unsigned(20 downto 0);
    signal n_xi : unsigned(15 downto 0) := (others => '0');
    signal w147 : unsigned(15 downto 0);
    signal n_om : unsigned(14 downto 0) := (others => '0');
    signal w148 : unsigned(22 downto 0);
    signal w149 : unsigned(22 downto 0);
    signal w150 : unsigned(14 downto 0);
    signal n_pl : unsigned(15 downto 0) := (others => '0');
    signal w151 : unsigned(16 downto 0);
    signal w152 : unsigned(17 downto 0);
    signal w153 : unsigned(15 downto 0);
    signal n_fo_d : unsigned(16 downto 0) := (others => '0');
    signal w154 : unsigned(13 downto 0);
    signal w155 : unsigned(0 downto 0);
    signal w156 : unsigned(0 downto 0);
    signal w157 : unsigned(15 downto 0);
    signal w158 : unsigned(0 downto 0);
    signal w159 : unsigned(0 downto 0);
    signal w160 : unsigned(17 downto 0);
    signal w161 : unsigned(16 downto 0);
    signal n_fo_r : unsigned(13 downto 0) := (others => '0');
    signal w162 : unsigned(13 downto 0);
    signal w163 : unsigned(14 downto 0);
    signal w164 : unsigned(0 downto 0);
    signal w165 : unsigned(0 downto 0);
    signal w166 : unsigned(14 downto 0);
    signal w167 : unsigned(0 downto 0);
    signal w168 : unsigned(0 downto 0);
    signal w169 : unsigned(16 downto 0);
    signal w170 : unsigned(15 downto 0);
    signal w171 : unsigned(13 downto 0);
    signal n_fo_r_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_rc : unsigned(13 downto 0) := (others => '0');
    signal w172 : unsigned(0 downto 0);
    signal w173 : unsigned(0 downto 0);
    signal w174 : unsigned(13 downto 0);
    signal n_lye : unsigned(9 downto 0) := (others => '0');
    signal w175 : unsigned(10 downto 0);
    signal w176 : unsigned(9 downto 0);
    signal w177 : unsigned(0 downto 0);
    signal w178 : unsigned(10 downto 0);
    signal w179 : unsigned(9 downto 0);
    signal n_lyo : unsigned(9 downto 0) := (others => '0');
    signal w180 : unsigned(9 downto 0);
    signal n_lyf : unsigned(3 downto 0) := (others => '0');
    signal w181 : unsigned(2 downto 0);
    signal w182 : unsigned(0 downto 0);
    signal w183 : unsigned(2 downto 0);
    signal w184 : unsigned(0 downto 0);
    signal w185 : unsigned(3 downto 0);
    signal n_lyf_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_lyf_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_lyf_d3 : unsigned(3 downto 0) := (others => '0');
    signal n_lc_t : unsigned(12 downto 0) := (others => '0');
    signal w186 : unsigned(12 downto 0);
    signal w187 : unsigned(13 downto 0);
    signal w188 : unsigned(3 downto 0);
    signal w189 : unsigned(3 downto 0);
    signal w190 : unsigned(3 downto 0);
    signal w191 : unsigned(14 downto 0);
    signal w192 : unsigned(12 downto 0);
    signal n_lce : unsigned(7 downto 0) := (others => '0');
    signal w193 : unsigned(8 downto 0);
    signal w194 : unsigned(7 downto 0);
    signal w195 : unsigned(0 downto 0);
    signal w196 : unsigned(8 downto 0);
    signal w197 : unsigned(7 downto 0);
    signal n_lco : unsigned(7 downto 0) := (others => '0');
    signal w198 : unsigned(7 downto 0);
    signal n_lcf : unsigned(4 downto 0) := (others => '0');
    signal w199 : unsigned(3 downto 0);
    signal w200 : unsigned(0 downto 0);
    signal w201 : unsigned(3 downto 0);
    signal w202 : unsigned(0 downto 0);
    signal w203 : unsigned(4 downto 0);
    signal n_lcf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_lcf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_lcf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_ln : unsigned(0 downto 0) := (others => '0');
    signal w204 : unsigned(4 downto 0);
    signal w205 : unsigned(4 downto 0);
    signal w206 : unsigned(0 downto 0);
    signal w207 : unsigned(0 downto 0);
    signal w208 : unsigned(0 downto 0);
    signal w209 : unsigned(0 downto 0);
    signal w210 : unsigned(0 downto 0);
    signal n_ln_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_ln_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_ln_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_ln_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_ln_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_ln_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_ln_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_lyq0 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_lyq1 : unsigned(7 downto 0) := (others => '0');
    signal n_xox : unsigned(1 downto 0) := (others => '0');
    signal n_xoxx : unsigned(1 downto 0) := (others => '0');
    signal n_no : unsigned(0 downto 0) := (others => '0');
    signal w211 : unsigned(0 downto 0);
    signal n_no_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_no_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_no_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_ly_d : unsigned(8 downto 0) := (others => '0');
    signal w212 : unsigned(8 downto 0);
    signal n_lc0 : unsigned(7 downto 0) := (others => '0');
    signal w213 : unsigned(0 downto 0);
    signal n_lc0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_lc0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_lc0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_lc1 : unsigned(7 downto 0) := (others => '0');
    signal w214 : unsigned(0 downto 0);
    signal n_gw : unsigned(15 downto 0) := (others => '0');
    type t_gw is array (0 to 63) of std_logic_vector(15 downto 0);
    signal r_gw : t_gw := (others => (others => '0'));
    attribute no_rw_check of r_gw : signal is true;
    signal q_gw : unsigned(15 downto 0) := (others => '0');
    signal w215 : unsigned(4 downto 0);
    signal w216 : unsigned(5 downto 0);
    signal n_gw_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_ly_m_0 : unsigned(10 downto 0) := (others => '0');
    signal w217 : unsigned(1 downto 0);
    signal w218 : unsigned(10 downto 0);
    signal n_ly_m_1 : unsigned(10 downto 0) := (others => '0');
    signal w219 : unsigned(1 downto 0);
    signal w220 : unsigned(10 downto 0);
    signal n_lc_d : unsigned(8 downto 0) := (others => '0');
    signal w221 : unsigned(8 downto 0);
    signal n_ly_m : unsigned(8 downto 0) := (others => '0');
    signal w222 : unsigned(12 downto 0);
    signal w223 : unsigned(12 downto 0);
    signal w224 : unsigned(8 downto 0);
    signal n_lc_m_0 : unsigned(11 downto 0) := (others => '0');
    signal w225 : unsigned(2 downto 0);
    signal w226 : unsigned(11 downto 0);
    signal n_lc_m_1 : unsigned(10 downto 0) := (others => '0');
    signal w227 : unsigned(1 downto 0);
    signal w228 : unsigned(10 downto 0);
    signal n_ge_0 : unsigned(10 downto 0) := (others => '0');
    signal w229 : unsigned(7 downto 0);
    signal w230 : unsigned(10 downto 0);
    signal n_tb : unsigned(7 downto 0) := (others => '0');
    signal w231 : unsigned(5 downto 0);
    signal w232 : unsigned(7 downto 0);
    signal n_ly : unsigned(7 downto 0) := (others => '0');
    signal w233 : unsigned(9 downto 0);
    signal w234 : unsigned(7 downto 0);
    signal n_ly_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_ly_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_lc_m : unsigned(8 downto 0) := (others => '0');
    signal w235 : unsigned(13 downto 0);
    signal w236 : unsigned(13 downto 0);
    signal w237 : unsigned(8 downto 0);
    signal n_gd : unsigned(8 downto 0) := (others => '0');
    signal w238 : unsigned(7 downto 0);
    signal w239 : unsigned(6 downto 0);
    signal w240 : unsigned(8 downto 0);
    signal n_tn : unsigned(7 downto 0) := (others => '0');
    signal w241 : unsigned(0 downto 0);
    signal w242 : unsigned(7 downto 0);
    signal w243 : unsigned(0 downto 0);
    signal w244 : unsigned(5 downto 0);
    signal w245 : unsigned(6 downto 0);
    signal w246 : unsigned(7 downto 0);
    signal w247 : unsigned(7 downto 0);
    signal n_tn_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_lc : unsigned(7 downto 0) := (others => '0');
    signal w248 : unsigned(9 downto 0);
    signal w249 : unsigned(7 downto 0);
    signal n_gn : unsigned(8 downto 0) := (others => '0');
    signal w250 : unsigned(0 downto 0);
    signal w251 : unsigned(8 downto 0);
    signal n_gy : unsigned(9 downto 0) := (others => '0');
    signal w252 : unsigned(6 downto 0);
    signal w253 : unsigned(0 downto 0);
    signal w254 : unsigned(0 downto 0);
    signal w255 : unsigned(0 downto 0);
    signal w256 : unsigned(0 downto 0);
    signal w257 : unsigned(6 downto 0);
    signal w258 : unsigned(9 downto 0);
    signal n_tt_0 : unsigned(11 downto 0) := (others => '0');
    signal w259 : unsigned(3 downto 0);
    signal w260 : unsigned(11 downto 0);
    signal n_tt_1 : unsigned(11 downto 0) := (others => '0');
    signal w261 : unsigned(3 downto 0);
    signal w262 : unsigned(11 downto 0);
    signal n_cg_0 : unsigned(11 downto 0) := (others => '0');
    signal w263 : unsigned(7 downto 0);
    signal w264 : unsigned(3 downto 0);
    signal w265 : unsigned(11 downto 0);
    signal n_cg_1 : unsigned(11 downto 0) := (others => '0');
    signal w266 : unsigned(3 downto 0);
    signal w267 : unsigned(11 downto 0);
    signal n_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w268 : unsigned(7 downto 0);
    signal w269 : unsigned(3 downto 0);
    signal w270 : unsigned(11 downto 0);
    signal n_yg_1 : unsigned(11 downto 0) := (others => '0');
    signal w271 : unsigned(3 downto 0);
    signal w272 : unsigned(11 downto 0);
    signal n_tt : unsigned(9 downto 0) := (others => '0');
    signal w273 : unsigned(15 downto 0);
    signal w274 : unsigned(15 downto 0);
    signal w275 : unsigned(9 downto 0);
    signal n_cg : unsigned(8 downto 0) := (others => '0');
    signal w276 : unsigned(15 downto 0);
    signal w277 : unsigned(15 downto 0);
    signal w278 : unsigned(8 downto 0);
    signal n_yg : unsigned(8 downto 0) := (others => '0');
    signal w279 : unsigned(15 downto 0);
    signal w280 : unsigned(15 downto 0);
    signal w281 : unsigned(8 downto 0);
    signal n_lh : unsigned(6 downto 0) := (others => '0');
    signal w282 : unsigned(0 downto 0);
    signal w283 : unsigned(6 downto 0);
    signal n_co : unsigned(7 downto 0) := (others => '0');
    signal w284 : unsigned(10 downto 0);
    signal w285 : unsigned(0 downto 0);
    signal w286 : unsigned(7 downto 0);
    signal n_co_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_co_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_co_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_co_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_yo : unsigned(7 downto 0) := (others => '0');
    signal w287 : unsigned(0 downto 0);
    signal w288 : unsigned(9 downto 0);
    signal w289 : unsigned(1 downto 0);
    signal w290 : unsigned(0 downto 0);
    signal w291 : unsigned(7 downto 0);
    signal n_yo_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_yo_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_a : unsigned(8 downto 0) := (others => '0');
    signal w292 : unsigned(8 downto 0);
    signal n_z_ca : unsigned(8 downto 0) := (others => '0');
    signal w293 : unsigned(8 downto 0);
    signal n_z_s : unsigned(9 downto 0) := (others => '0');
    signal w294 : unsigned(8 downto 0);
    signal w295 : unsigned(9 downto 0);
    signal n_z_c : unsigned(7 downto 0) := (others => '0');
    signal w296 : unsigned(8 downto 0);
    signal w297 : unsigned(9 downto 0);
    signal w298 : unsigned(7 downto 0);
    signal n_z_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_3 : unsigned(11 downto 0) := (others => '0');
    signal w299 : unsigned(10 downto 0);
    signal w300 : unsigned(11 downto 0);
    signal n_z_0 : unsigned(8 downto 0) := (others => '0');
    signal w301 : unsigned(8 downto 0);
    signal n_xoxxx : unsigned(1 downto 0) := (others => '0');
    signal n_oy : unsigned(9 downto 0) := (others => '0');
    signal w302 : unsigned(12 downto 0);
    signal w303 : unsigned(12 downto 0);
    signal w304 : unsigned(9 downto 0);
    signal w305 : unsigned(12 downto 0);
    signal w306 : unsigned(9 downto 0);
    signal w307 : unsigned(0 downto 0);
    signal w308 : unsigned(0 downto 0);
    signal w309 : unsigned(0 downto 0);
    signal w310 : unsigned(6 downto 0);
    signal w311 : unsigned(9 downto 0);
    signal n_ou : unsigned(9 downto 0) := (others => '0');
    signal w312 : unsigned(0 downto 0);
    signal w313 : unsigned(7 downto 0);
    signal w314 : unsigned(0 downto 0);
    signal w315 : unsigned(0 downto 0);
    signal w316 : unsigned(6 downto 0);
    signal w317 : unsigned(0 downto 0);
    signal w318 : unsigned(0 downto 0);
    signal w319 : unsigned(9 downto 0);
    signal w320 : unsigned(9 downto 0);
    signal w321 : unsigned(9 downto 0);
    signal n_ov : unsigned(9 downto 0) := (others => '0');
    signal w322 : unsigned(7 downto 0);
    signal w323 : unsigned(0 downto 0);
    signal w324 : unsigned(0 downto 0);
    signal w325 : unsigned(6 downto 0);
    signal w326 : unsigned(0 downto 0);
    signal w327 : unsigned(0 downto 0);
    signal w328 : unsigned(9 downto 0);
    signal w329 : unsigned(9 downto 0);
    signal w330 : unsigned(9 downto 0);

    -- the strips' pipeline
    signal p_pit : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_nit : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_u2 : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_n3 : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_va : unsigned(13 downto 0) := to_unsigned(0, 14);
    signal p_ot : unsigned(0 downto 0) := to_unsigned(0, 1);
    signal p_qn : unsigned(2 downto 0) := to_unsigned(0, 3);
    signal p_o2 : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_o1 : unsigned(6 downto 0) := to_unsigned(0, 7);
    signal p_ra : unsigned(12 downto 0) := to_unsigned(0, 13);
    signal p_a3 : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_a2 : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_a1 : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_rr : unsigned(12 downto 0) := to_unsigned(0, 13);
    signal p_c3 : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_c2 : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_c1 : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_pw : unsigned(12 downto 0) := to_unsigned(0, 13);
    signal p_kx : unsigned(9 downto 0) := to_unsigned(0, 10);
    signal p_g0 : unsigned(5 downto 0) := to_unsigned(0, 6);
    signal i_slot_d1 : unsigned(7 downto 0) := (others => '0');
    signal i_slot_d2 : unsigned(7 downto 0) := (others => '0');
    signal i_slot_d3 : unsigned(7 downto 0) := (others => '0');
    signal i_slot_d4 : unsigned(7 downto 0) := (others => '0');
    signal i_slot_d5 : unsigned(7 downto 0) := (others => '0');
    signal i_slot_d6 : unsigned(7 downto 0) := (others => '0');
    signal i_slot_d7 : unsigned(7 downto 0) := (others => '0');
    signal i_slot_d8 : unsigned(7 downto 0) := (others => '0');
    signal i_slot_d9 : unsigned(7 downto 0) := (others => '0');
    signal i_slot_d10 : unsigned(7 downto 0) := (others => '0');
    signal i_slot_d11 : unsigned(7 downto 0) := (others => '0');
    signal i_slot_d12 : unsigned(7 downto 0) := (others => '0');
    signal i_run_d1 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d2 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d3 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d4 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d5 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d6 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d7 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d8 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d9 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d10 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d11 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d12 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d13 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d14 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d15 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d16 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d17 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d18 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d19 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d20 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d21 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d22 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d23 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d24 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d25 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d26 : unsigned(0 downto 0) := (others => '0');
    signal i_run_d27 : unsigned(0 downto 0) := (others => '0');
    signal k_s : unsigned(4 downto 0) := (others => '0');
    signal v0 : unsigned(4 downto 0);
    signal v1 : unsigned(2 downto 0);
    signal v2 : unsigned(0 downto 0);
    signal v3 : unsigned(0 downto 0);
    signal v4 : unsigned(4 downto 0);
    signal v5 : unsigned(4 downto 0);
    signal k_s_d1 : unsigned(4 downto 0) := (others => '0');
    signal k_v : unsigned(13 downto 0) := (others => '0');
    signal v6 : unsigned(0 downto 0);
    signal v7 : unsigned(0 downto 0);
    signal v8 : unsigned(13 downto 0);
    signal v9 : unsigned(2 downto 0);
    signal v10 : unsigned(9 downto 0);
    signal v11 : unsigned(12 downto 0);
    signal v12 : unsigned(14 downto 0);
    signal v13 : unsigned(13 downto 0);
    signal k_mi : unsigned(0 downto 0) := (others => '0');
    signal v14 : unsigned(0 downto 0);
    signal v15 : unsigned(0 downto 0);
    signal v16 : unsigned(0 downto 0);
    signal v17 : unsigned(1 downto 0);
    signal v18 : unsigned(0 downto 0);
    signal v19 : unsigned(0 downto 0);
    signal k_mi_d1 : unsigned(0 downto 0) := (others => '0');
    signal k_mi_d2 : unsigned(0 downto 0) := (others => '0');
    signal k_mi_d3 : unsigned(0 downto 0) := (others => '0');
    signal k_mi_d4 : unsigned(0 downto 0) := (others => '0');
    signal k_mi_d5 : unsigned(0 downto 0) := (others => '0');
    signal k_mi_d6 : unsigned(0 downto 0) := (others => '0');
    signal k_mi_d7 : unsigned(0 downto 0) := (others => '0');
    signal k_mi_d8 : unsigned(0 downto 0) := (others => '0');
    signal k_mi_d9 : unsigned(0 downto 0) := (others => '0');
    signal k_mi_d10 : unsigned(0 downto 0) := (others => '0');
    signal k_mi_d11 : unsigned(0 downto 0) := (others => '0');
    signal k_mi_d12 : unsigned(0 downto 0) := (others => '0');
    signal k_mi_d13 : unsigned(0 downto 0) := (others => '0');
    signal k_mi_d14 : unsigned(0 downto 0) := (others => '0');
    signal k_mi_d15 : unsigned(0 downto 0) := (others => '0');
    signal k_mi_d16 : unsigned(0 downto 0) := (others => '0');
    signal k_mi_d17 : unsigned(0 downto 0) := (others => '0');
    signal k_mi_d18 : unsigned(0 downto 0) := (others => '0');
    signal k_t1 : unsigned(14 downto 0) := (others => '0');
    signal v20 : unsigned(0 downto 0);
    signal v21 : unsigned(0 downto 0);
    signal v22 : unsigned(0 downto 0);
    signal v23 : unsigned(0 downto 0);
    signal v24 : unsigned(0 downto 0);
    signal v25 : unsigned(0 downto 0);
    signal v26 : unsigned(11 downto 0);
    signal v27 : unsigned(13 downto 0);
    signal v28 : unsigned(12 downto 0);
    signal v29 : unsigned(14 downto 0);
    signal k_of : unsigned(8 downto 0) := (others => '0');
    signal v30 : unsigned(0 downto 0);
    signal v31 : unsigned(2 downto 0);
    signal v32 : unsigned(0 downto 0);
    signal v33 : unsigned(0 downto 0);
    signal v34 : unsigned(7 downto 0);
    signal v35 : unsigned(0 downto 0);
    signal v36 : unsigned(0 downto 0);
    signal v37 : unsigned(0 downto 0);
    signal v38 : unsigned(7 downto 0);
    signal v39 : unsigned(7 downto 0);
    signal v40 : unsigned(7 downto 0);
    signal v41 : unsigned(8 downto 0);
    signal v42 : unsigned(0 downto 0);
    signal v43 : unsigned(0 downto 0);
    signal v44 : unsigned(0 downto 0);
    signal v45 : unsigned(0 downto 0);
    signal v46 : unsigned(0 downto 0);
    signal v47 : unsigned(8 downto 0);
    signal k_t : unsigned(15 downto 0) := (others => '0');
    signal v48 : unsigned(13 downto 0);
    signal v49 : unsigned(15 downto 0);
    signal k_f : unsigned(14 downto 0) := (others => '0');
    signal v50 : unsigned(0 downto 0);
    signal v51 : unsigned(15 downto 0);
    signal v52 : unsigned(14 downto 0);
    signal k_tn : unsigned(0 downto 0) := (others => '0');
    signal v53 : unsigned(0 downto 0);
    signal k_tn_d1 : unsigned(0 downto 0) := (others => '0');
    signal k_tn_d2 : unsigned(0 downto 0) := (others => '0');
    signal k_tn_d3 : unsigned(0 downto 0) := (others => '0');
    signal k_tn_d4 : unsigned(0 downto 0) := (others => '0');
    signal k_tn_d5 : unsigned(0 downto 0) := (others => '0');
    signal k_tn_d6 : unsigned(0 downto 0) := (others => '0');
    signal k_tn_d7 : unsigned(0 downto 0) := (others => '0');
    signal k_tn_d8 : unsigned(0 downto 0) := (others => '0');
    signal k_tn_d9 : unsigned(0 downto 0) := (others => '0');
    signal k_e : unsigned(16 downto 0) := (others => '0');
    signal v54 : unsigned(0 downto 0);
    signal v55 : unsigned(15 downto 0);
    signal v56 : unsigned(2 downto 0);
    signal v57 : unsigned(0 downto 0);
    signal v58 : unsigned(0 downto 0);
    signal v59 : unsigned(0 downto 0);
    signal v60 : unsigned(0 downto 0);
    signal v61 : unsigned(0 downto 0);
    signal v62 : unsigned(15 downto 0);
    signal v63 : unsigned(0 downto 0);
    signal v64 : unsigned(2 downto 0);
    signal v65 : unsigned(12 downto 0);
    signal v66 : unsigned(17 downto 0);
    signal v67 : unsigned(16 downto 0);
    signal k_ef : unsigned(7 downto 0) := (others => '0');
    signal v68 : unsigned(11 downto 0);
    signal v69 : unsigned(0 downto 0);
    signal v70 : unsigned(7 downto 0);
    signal k_ef_d1 : unsigned(7 downto 0) := (others => '0');
    signal k_ef_d2 : unsigned(7 downto 0) := (others => '0');
    signal k_ef_d3 : unsigned(7 downto 0) := (others => '0');
    signal k_ef_d4 : unsigned(7 downto 0) := (others => '0');
    signal k_ef_d5 : unsigned(7 downto 0) := (others => '0');
    signal k_ef_d6 : unsigned(7 downto 0) := (others => '0');
    signal k_ef_d7 : unsigned(7 downto 0) := (others => '0');
    signal k_ef_d8 : unsigned(7 downto 0) := (others => '0');
    signal k_ef_d9 : unsigned(7 downto 0) := (others => '0');
    signal k_ef_d10 : unsigned(7 downto 0) := (others => '0');
    signal k_ef_d11 : unsigned(7 downto 0) := (others => '0');
    signal k_em : unsigned(12 downto 0) := (others => '0');
    signal v71 : unsigned(0 downto 0);
    signal v72 : unsigned(0 downto 0);
    signal v73 : unsigned(16 downto 0);
    signal v74 : unsigned(15 downto 0);
    signal v75 : unsigned(2 downto 0);
    signal v76 : unsigned(0 downto 0);
    signal v77 : unsigned(12 downto 0);
    signal k_s2_0 : unsigned(14 downto 0) := (others => '0');
    signal v78 : unsigned(9 downto 0);
    signal v79 : unsigned(14 downto 0);
    signal k_s2_1 : unsigned(11 downto 0) := (others => '0');
    signal v80 : unsigned(11 downto 0);
    signal k_hl_0 : unsigned(11 downto 0) := (others => '0');
    signal v81 : unsigned(9 downto 0);
    signal v82 : unsigned(1 downto 0);
    signal v83 : unsigned(11 downto 0);
    signal k_hl_0_d1 : unsigned(11 downto 0) := (others => '0');
    signal k_s2 : unsigned(14 downto 0) := (others => '0');
    signal v84 : unsigned(19 downto 0);
    signal v85 : unsigned(19 downto 0);
    signal v86 : unsigned(14 downto 0);
    signal k_q2 : unsigned(12 downto 0) := (others => '0');
    signal v87 : unsigned(5 downto 0);
    signal v88 : unsigned(14 downto 0);
    signal v89 : unsigned(12 downto 0);
    signal k_am : unsigned(12 downto 0) := (others => '0');
    signal v90 : unsigned(2 downto 0);
    signal v91 : unsigned(0 downto 0);
    signal v92 : unsigned(0 downto 0);
    signal v93 : unsigned(0 downto 0);
    signal v94 : unsigned(0 downto 0);
    signal v95 : unsigned(0 downto 0);
    signal v96 : unsigned(0 downto 0);
    signal v97 : unsigned(0 downto 0);
    signal v98 : unsigned(7 downto 0);
    signal v99 : unsigned(7 downto 0);
    signal v100 : unsigned(0 downto 0);
    signal v101 : unsigned(11 downto 0);
    signal v102 : unsigned(12 downto 0);
    signal k_zz_0 : unsigned(16 downto 0) := (others => '0');
    signal v103 : unsigned(3 downto 0);
    signal v104 : unsigned(16 downto 0);
    signal k_zz_1 : unsigned(16 downto 0) := (others => '0');
    signal v105 : unsigned(3 downto 0);
    signal v106 : unsigned(16 downto 0);
    signal k_zz_2 : unsigned(16 downto 0) := (others => '0');
    signal v107 : unsigned(3 downto 0);
    signal v108 : unsigned(16 downto 0);
    signal k_zz_3 : unsigned(12 downto 0) := (others => '0');
    signal v109 : unsigned(0 downto 0);
    signal v110 : unsigned(12 downto 0);
    signal k_zz_s25 : unsigned(20 downto 0) := (others => '0');
    signal v111 : unsigned(20 downto 0);
    signal v112 : unsigned(20 downto 0);
    signal k_zz_s26 : unsigned(17 downto 0) := (others => '0');
    signal v113 : unsigned(16 downto 0);
    signal v114 : unsigned(17 downto 0);
    signal k_cc : unsigned(12 downto 0) := (others => '0');
    signal v115 : unsigned(2 downto 0);
    signal v116 : unsigned(0 downto 0);
    signal v117 : unsigned(0 downto 0);
    signal v118 : unsigned(0 downto 0);
    signal v119 : unsigned(0 downto 0);
    signal v120 : unsigned(0 downto 0);
    signal v121 : unsigned(0 downto 0);
    signal v122 : unsigned(0 downto 0);
    signal v123 : unsigned(7 downto 0);
    signal v124 : unsigned(7 downto 0);
    signal v125 : unsigned(0 downto 0);
    signal v126 : unsigned(11 downto 0);
    signal v127 : unsigned(12 downto 0);
    signal k_zz : unsigned(13 downto 0) := (others => '0');
    signal v128 : unsigned(25 downto 0);
    signal v129 : unsigned(25 downto 0);
    signal v130 : unsigned(13 downto 0);
    signal k_r : unsigned(14 downto 0) := (others => '0');
    signal v131 : unsigned(14 downto 0);
    signal k_xk : unsigned(14 downto 0) := (others => '0');
    signal v132 : unsigned(14 downto 0);
    signal k_xk_d1 : unsigned(14 downto 0) := (others => '0');
    signal k_xk_d2 : unsigned(14 downto 0) := (others => '0');
    signal k_xk_d3 : unsigned(14 downto 0) := (others => '0');
    signal k_xk_d4 : unsigned(14 downto 0) := (others => '0');
    signal k_xk_d5 : unsigned(14 downto 0) := (others => '0');
    signal k_xk_d6 : unsigned(14 downto 0) := (others => '0');
    signal k_l : unsigned(7 downto 0) := (others => '0');
    signal v133 : unsigned(10 downto 0);
    signal v134 : unsigned(0 downto 0);
    signal v135 : unsigned(1 downto 0);
    signal v136 : unsigned(0 downto 0);
    signal v137 : unsigned(7 downto 0);
    signal k_l_d1 : unsigned(7 downto 0) := (others => '0');
    signal k_l_d2 : unsigned(7 downto 0) := (others => '0');
    signal k_l_d3 : unsigned(7 downto 0) := (others => '0');
    signal k_late : unsigned(12 downto 0) := (others => '0');
    signal k_late_r : std_logic := '0';
    signal k_w : unsigned(15 downto 0) := (others => '0');
    signal v138 : unsigned(15 downto 0);
    signal k_sm : unsigned(8 downto 0) := (others => '0');
    signal v139 : unsigned(8 downto 0);
    signal k_sl : unsigned(4 downto 0) := (others => '0');
    signal v140 : unsigned(4 downto 0);
    signal v141 : unsigned(4 downto 0);
    signal v142 : unsigned(2 downto 0);
    signal v143 : unsigned(0 downto 0);
    signal v144 : unsigned(0 downto 0);
    signal v145 : unsigned(4 downto 0);
    signal v146 : unsigned(4 downto 0);
    signal k_sl_d1 : unsigned(4 downto 0) := (others => '0');
    signal k_sl_d2 : unsigned(4 downto 0) := (others => '0');
    signal k_sl_d3 : unsigned(4 downto 0) := (others => '0');
    signal k_sl_d4 : unsigned(4 downto 0) := (others => '0');
    signal k_sl_d5 : unsigned(4 downto 0) := (others => '0');
    signal k_sl_d6 : unsigned(4 downto 0) := (others => '0');
    signal k_sl_d7 : unsigned(4 downto 0) := (others => '0');
    signal k_sl_d8 : unsigned(4 downto 0) := (others => '0');
    signal k_sl_d9 : unsigned(4 downto 0) := (others => '0');
    signal k_sl_d10 : unsigned(4 downto 0) := (others => '0');
    signal k_one : unsigned(0 downto 0) := (others => '0');
    signal v147 : unsigned(7 downto 0);
    signal v148 : unsigned(0 downto 0);
    signal v149 : unsigned(0 downto 0);
    signal k_one_d1 : unsigned(0 downto 0) := (others => '0');
    signal k_one_d2 : unsigned(0 downto 0) := (others => '0');
    signal k_one_d3 : unsigned(0 downto 0) := (others => '0');
    signal k_one_d4 : unsigned(0 downto 0) := (others => '0');
    signal k_one_d5 : unsigned(0 downto 0) := (others => '0');
    signal k_one_d6 : unsigned(0 downto 0) := (others => '0');
    signal k_one_d7 : unsigned(0 downto 0) := (others => '0');
    signal k_one_d8 : unsigned(0 downto 0) := (others => '0');
    signal k_one_d9 : unsigned(0 downto 0) := (others => '0');
    signal k_one_d10 : unsigned(0 downto 0) := (others => '0');
    signal k_wn : unsigned(0 downto 0) := (others => '0');
    signal v150 : unsigned(0 downto 0);
    signal k_wn_d1 : unsigned(0 downto 0) := (others => '0');
    signal k_wn_d2 : unsigned(0 downto 0) := (others => '0');
    signal k_wn_d3 : unsigned(0 downto 0) := (others => '0');
    signal k_wn_d4 : unsigned(0 downto 0) := (others => '0');
    signal k_wn_d5 : unsigned(0 downto 0) := (others => '0');
    signal k_wn_d6 : unsigned(0 downto 0) := (others => '0');
    signal k_wn_d7 : unsigned(0 downto 0) := (others => '0');
    signal k_wn_d8 : unsigned(0 downto 0) := (others => '0');
    signal k_wn_d9 : unsigned(0 downto 0) := (others => '0');
    signal k_wn_d10 : unsigned(0 downto 0) := (others => '0');
    signal k_nx1 : unsigned(12 downto 0) := (others => '0');
    signal v151 : unsigned(13 downto 0);
    signal v152 : unsigned(12 downto 0);
    signal v153 : unsigned(4 downto 0);
    signal v154 : unsigned(7 downto 0);
    signal v155 : unsigned(12 downto 0);
    signal v156 : unsigned(7 downto 0);
    signal v157 : unsigned(0 downto 0);
    signal v158 : unsigned(0 downto 0);
    signal v159 : unsigned(12 downto 0);
    signal v160 : unsigned(8 downto 0);
    signal v161 : unsigned(3 downto 0);
    signal v162 : unsigned(12 downto 0);
    signal v163 : unsigned(3 downto 0);
    signal v164 : unsigned(0 downto 0);
    signal v165 : unsigned(0 downto 0);
    signal v166 : unsigned(12 downto 0);
    signal k_ns1 : unsigned(1 downto 0) := (others => '0');
    signal v167 : unsigned(1 downto 0);
    signal k_ns1_d1 : unsigned(1 downto 0) := (others => '0');
    signal k_ns1_d2 : unsigned(1 downto 0) := (others => '0');
    signal k_ns1_d3 : unsigned(1 downto 0) := (others => '0');
    signal k_ns1_d4 : unsigned(1 downto 0) := (others => '0');
    signal k_ns1_d5 : unsigned(1 downto 0) := (others => '0');
    signal k_g1 : unsigned(9 downto 0) := (others => '0');
    signal v168 : unsigned(7 downto 0);
    signal v169 : unsigned(9 downto 0);
    signal k_g2 : unsigned(8 downto 0) := (others => '0');
    signal v170 : unsigned(8 downto 0);
    signal k_el : unsigned(7 downto 0) := (others => '0');
    signal v171 : unsigned(0 downto 0);
    signal v172 : unsigned(0 downto 0);
    signal v173 : unsigned(7 downto 0);
    signal k_el_d1 : unsigned(7 downto 0) := (others => '0');
    signal k_el_d2 : unsigned(7 downto 0) := (others => '0');
    signal k_el_d3 : unsigned(7 downto 0) := (others => '0');
    signal k_el_d4 : unsigned(7 downto 0) := (others => '0');
    signal k_el_d5 : unsigned(7 downto 0) := (others => '0');
    signal k_ed : unsigned(8 downto 0) := (others => '0');
    signal v174 : unsigned(8 downto 0);
    signal k_en : unsigned(0 downto 0) := (others => '0');
    signal v175 : unsigned(0 downto 0);
    signal k_en_d1 : unsigned(0 downto 0) := (others => '0');
    signal k_en_d2 : unsigned(0 downto 0) := (others => '0');
    signal k_en_d3 : unsigned(0 downto 0) := (others => '0');
    signal k_en_d4 : unsigned(0 downto 0) := (others => '0');
    signal k_en_d5 : unsigned(0 downto 0) := (others => '0');
    signal k_en_d6 : unsigned(0 downto 0) := (others => '0');
    signal k_nx3 : unsigned(12 downto 0) := (others => '0');
    signal v176 : unsigned(10 downto 0);
    signal v177 : unsigned(1 downto 0);
    signal v178 : unsigned(12 downto 0);
    signal v179 : unsigned(1 downto 0);
    signal v180 : unsigned(0 downto 0);
    signal v181 : unsigned(0 downto 0);
    signal v182 : unsigned(12 downto 0);
    signal v183 : unsigned(11 downto 0);
    signal v184 : unsigned(0 downto 0);
    signal v185 : unsigned(12 downto 0);
    signal v186 : unsigned(0 downto 0);
    signal v187 : unsigned(0 downto 0);
    signal v188 : unsigned(0 downto 0);
    signal v189 : unsigned(12 downto 0);
    signal k_nx3_d1 : unsigned(12 downto 0) := (others => '0');
    signal k_nx3_d2 : unsigned(12 downto 0) := (others => '0');
    signal k_ns3 : unsigned(1 downto 0) := (others => '0');
    signal v190 : unsigned(1 downto 0);
    signal k_ns3_d1 : unsigned(1 downto 0) := (others => '0');
    signal k_ns3_d2 : unsigned(1 downto 0) := (others => '0');
    signal k_ns3_d3 : unsigned(1 downto 0) := (others => '0');
    signal k_ns3_d4 : unsigned(1 downto 0) := (others => '0');
    signal k_df : unsigned(8 downto 0) := (others => '0');
    signal v191 : unsigned(8 downto 0);
    signal k_g : unsigned(7 downto 0) := (others => '0');
    signal v192 : unsigned(0 downto 0);
    signal v193 : unsigned(10 downto 0);
    signal v194 : unsigned(2 downto 0);
    signal v195 : unsigned(0 downto 0);
    signal v196 : unsigned(7 downto 0);
    signal k_latex : unsigned(12 downto 0) := (others => '0');
    signal k_latex_r : std_logic := '0';
    signal k_ec : unsigned(7 downto 0) := (others => '0');
    signal v197 : unsigned(0 downto 0);
    signal v198 : unsigned(7 downto 0);
    signal k_gw_wd : unsigned(15 downto 0) := (others => '0');
    signal v199 : unsigned(6 downto 0);
    signal v200 : unsigned(0 downto 0);
    signal v201 : unsigned(5 downto 0);
    signal v202 : unsigned(0 downto 0);
    signal v203 : unsigned(0 downto 0);
    signal v204 : unsigned(15 downto 0);
    signal k_gw_wa : unsigned(5 downto 0) := (others => '0');
    signal v205 : unsigned(4 downto 0);
    signal v206 : unsigned(4 downto 0);
    signal v207 : unsigned(2 downto 0);
    signal v208 : unsigned(0 downto 0);
    signal v209 : unsigned(0 downto 0);
    signal v210 : unsigned(4 downto 0);
    signal v211 : unsigned(4 downto 0);
    signal v212 : unsigned(5 downto 0);
    signal k_gw_we : unsigned(0 downto 0) := (others => '0');
    signal v213 : unsigned(7 downto 0);
    signal v214 : unsigned(2 downto 0);
    signal v215 : unsigned(0 downto 0);
    signal v216 : unsigned(0 downto 0);
    signal k_cx_0 : unsigned(16 downto 0) := (others => '0');
    signal v217 : unsigned(2 downto 0);
    signal v218 : unsigned(0 downto 0);
    signal v219 : unsigned(3 downto 0);
    signal v220 : unsigned(16 downto 0);
    signal k_m2 : unsigned(15 downto 0) := (others => '0');
    signal v221 : unsigned(15 downto 0);
    signal k_sk_0 : unsigned(13 downto 0) := (others => '0');
    signal v222 : unsigned(3 downto 0);
    signal v223 : unsigned(13 downto 0);
    signal k_sk_1 : unsigned(13 downto 0) := (others => '0');
    signal v224 : unsigned(3 downto 0);
    signal v225 : unsigned(13 downto 0);
    signal k_rt : unsigned(15 downto 0) := (others => '0');
    type t_rt is array (0 to 255) of std_logic_vector(15 downto 0);
    constant C_rt : t_rt := (
        "1111111111110000", "1111111000010000", "1111110000001111", "1111101000110000", "1111100000101111", "1111011001010000",
        "1111010001001111", "1111001001101111", "1111000010001111", "1110111010101111", "1110110011001111", "1110101011101110",
        "1110100100101111", "1110011101001110", "1110010110001111", "1110001110101110", "1110000111101110", "1110000000101110",
        "1101111001101110", "1101110010101110", "1101101011101110", "1101100100101101", "1101011110001110", "1101010111001101",
        "1101010000101101", "1101001010001110", "1101000011001101", "1100111100101101", "1100110110001101", "1100101111101101",
        "1100101001001100", "1100100011001101", "1100011100101101", "1100010110001100", "1100010000001101", "1100001001101100",
        "1100000011101100", "1011111101101100", "1011110111101101", "1011110001001100", "1011101011001011", "1011100101101100",
        "1011011111101100", "1011011001101100", "1011010011101011", "1011001110001100", "1011001000001011", "1011000010101100",
        "1010111100101011", "1010110111001011", "1010110001101011", "1010101100001100", "1010100110001011", "1010100000101010",
        "1010011011101011", "1010010110001011", "1010010000101011", "1010001011001011", "1010000101101010", "1010000000101011",
        "1001111011001010", "1001110110001011", "1001110000101010", "1001101011101010", "1001100110101010", "1001100001101011",
        "1001011100001010", "1001010111001010", "1001010010001010", "1001001101001010", "1001001000001001", "1001000011101010",
        "1000111110101010", "1000111001101001", "1000110101001010", "1000110000001010", "1000101011001001", "1000100110101010",
        "1000100001101001", "1000011101001001", "1000011000101001", "1000010100001010", "1000001111001001", "1000001010101001",
        "1000000110001001", "1000000001101001", "0111111101001001", "0111111000101001", "0111110100001001", "0111101111101000",
        "0111101011101001", "0111100111001001", "0111100010101000", "0111011110101001", "0111011010001001", "0111010101101000",
        "0111010001101001", "0111001101001000", "0111001001001000", "0111000101001001", "0111000000101000", "0110111100101000",
        "0110111000101000", "0110110100101000", "0110110000101000", "0110101100101000", "0110101000101000", "0110100100101000",
        "0110100000101000", "0110011100101000", "0110011000101000", "0110010100101000", "0110010000100111", "0110001101001000",
        "0110001001001000", "0110000101000111", "0110000001101000", "0101111101100111", "0101111010001000", "0101110110000111",
        "0101110010101000", "0101101110100111", "0101101011000111", "0101100111101000", "0101100011100111", "0101100000000111",
        "0101011100100111", "0101011001000111", "0101010101100111", "0101010010000111", "0101001110101000", "0101001010100110",
        "0101000111100111", "0101000100000111", "0101000000100111", "0100111101000111", "0100111001100111", "0100110110000111",
        "0100110010100110", "0100101111100111", "0100101100000111", "0100101000100110", "0100100101100111", "0100100010000111",
        "0100011110100110", "0100011011100111", "0100011000000110", "0100010101000111", "0100010001100110", "0100001110100110",
        "0100001011100111", "0100001000000110", "0100000101000110", "0100000010000110", "0011111111000111", "0011111011100110",
        "0011111000100110", "0011110101100110", "0011110010100110", "0011101111100110", "0011101100100110", "0011101001100110",
        "0011100110100110", "0011100011100110", "0011100000100110", "0011011101100110", "0011011010100110", "0011010111100110",
        "0011010100100110", "0011010001100110", "0011001110100101", "0011001100000110", "0011001001000110", "0011000110000101",
        "0011000011100110", "0011000000100110", "0010111101100101", "0010111011000110", "0010111000000101", "0010110101100110",
        "0010110010100110", "0010101111100101", "0010101101000101", "0010101010100110", "0010100111100101", "0010100101000110",
        "0010100010000101", "0010011111100101", "0010011101000110", "0010011010000101", "0010010111100101", "0010010101000101",
        "0010010010100110", "0010001111100101", "0010001101000101", "0010001010100101", "0010001000000101", "0010000101100101",
        "0010000011000101", "0010000000100101", "0001111110000110", "0001111011000101", "0001111000100101", "0001110110000100",
        "0001110100000101", "0001110001100101", "0001101111000101", "0001101100100101", "0001101010000101", "0001100111100101",
        "0001100101000101", "0001100010100100", "0001100000100101", "0001011110000101", "0001011011100101", "0001011001000100",
        "0001010111000101", "0001010100100101", "0001010010000100", "0001010000000101", "0001001101100101", "0001001011000100",
        "0001001001000101", "0001000110100100", "0001000100100101", "0001000010000101", "0000111111100100", "0000111101100101",
        "0000111011000100", "0000111001000100", "0000110111000101", "0000110100100100", "0000110010100101", "0000110000000100",
        "0000101110000100", "0000101100000101", "0000101001100100", "0000100111100100", "0000100101100101", "0000100011000100",
        "0000100001000100", "0000011111000100", "0000011101000101", "0000011010100100", "0000011000100100", "0000010110100100",
        "0000010100100100", "0000010010100100", "0000010000100101", "0000001110000100", "0000001100000100", "0000001010000100",
        "0000001000000100", "0000000110000100", "0000000100000100", "0000000010000100");
    signal q_rt : unsigned(15 downto 0) := (others => '0');
    signal v226 : unsigned(7 downto 0);
    signal k_rt_d1 : unsigned(15 downto 0) := (others => '0');
    signal k_x0 : unsigned(12 downto 0) := (others => '0');
    signal v227 : unsigned(14 downto 0);
    signal v228 : unsigned(16 downto 0);
    signal v229 : unsigned(15 downto 0);
    signal v230 : unsigned(12 downto 0);
    signal k_x0_d1 : unsigned(12 downto 0) := (others => '0');
    signal k_x0_d2 : unsigned(12 downto 0) := (others => '0');
    signal k_x0_d3 : unsigned(12 downto 0) := (others => '0');
    signal k_x0_d4 : unsigned(12 downto 0) := (others => '0');
    signal k_x0_d5 : unsigned(12 downto 0) := (others => '0');
    signal k_x1 : unsigned(12 downto 0) := (others => '0');
    signal v231 : unsigned(16 downto 0);
    signal v232 : unsigned(15 downto 0);
    signal v233 : unsigned(12 downto 0);
    signal k_x1_d1 : unsigned(12 downto 0) := (others => '0');
    signal k_x1_d2 : unsigned(12 downto 0) := (others => '0');
    signal k_x1_d3 : unsigned(12 downto 0) := (others => '0');
    signal k_x1_d4 : unsigned(12 downto 0) := (others => '0');
    signal k_x1_d5 : unsigned(12 downto 0) := (others => '0');
    signal k_x1_d6 : unsigned(12 downto 0) := (others => '0');
    signal k_xq : unsigned(14 downto 0) := (others => '0');
    signal v234 : unsigned(10 downto 0);
    signal v235 : unsigned(15 downto 0);
    signal v236 : unsigned(14 downto 0);
    signal k_sk : unsigned(10 downto 0) := (others => '0');
    signal v237 : unsigned(17 downto 0);
    signal v238 : unsigned(17 downto 0);
    signal v239 : unsigned(10 downto 0);
    signal k_xm : unsigned(12 downto 0) := (others => '0');
    signal v240 : unsigned(15 downto 0);
    signal v241 : unsigned(17 downto 0);
    signal v242 : unsigned(16 downto 0);
    signal v243 : unsigned(12 downto 0);
    signal k_ri_0 : unsigned(7 downto 0) := (others => '0');
    signal v244 : unsigned(4 downto 0);
    signal v245 : unsigned(2 downto 0);
    signal v246 : unsigned(7 downto 0);
    signal k_xb : unsigned(14 downto 0) := (others => '0');
    signal v247 : unsigned(14 downto 0);
    signal k_xw_wd : unsigned(15 downto 0) := (others => '0');
    signal v248 : unsigned(0 downto 0);
    signal v249 : unsigned(0 downto 0);
    signal v250 : unsigned(15 downto 0);
    signal k_xw_wa : unsigned(5 downto 0) := (others => '0');
    signal v251 : unsigned(5 downto 0);
    signal k_xw_we : unsigned(0 downto 0) := (others => '0');
    signal v252 : unsigned(0 downto 0);
    signal k_m : unsigned(10 downto 0) := (others => '0');
    signal v253 : unsigned(10 downto 0);
    signal v254 : unsigned(4 downto 0);
    signal v255 : unsigned(11 downto 0);
    signal v256 : unsigned(10 downto 0);
    signal k_xa : unsigned(12 downto 0) := (others => '0');
    signal v257 : unsigned(0 downto 0);
    signal v258 : unsigned(0 downto 0);
    signal v259 : unsigned(12 downto 0);
    signal k_xv : unsigned(12 downto 0) := (others => '0');
    signal v260 : unsigned(0 downto 0);
    signal v261 : unsigned(12 downto 0);
    signal v262 : unsigned(0 downto 0);
    signal v263 : unsigned(0 downto 0);
    signal v264 : unsigned(12 downto 0);
    signal k_rw_wd : unsigned(15 downto 0) := (others => '0');
    signal v265 : unsigned(9 downto 0);
    signal v266 : unsigned(0 downto 0);
    signal v267 : unsigned(0 downto 0);
    signal v268 : unsigned(15 downto 0);
    signal k_rw_wa : unsigned(5 downto 0) := (others => '0');
    signal v269 : unsigned(5 downto 0);
    signal k_rw_we : unsigned(0 downto 0) := (others => '0');
    signal v270 : unsigned(0 downto 0);
    signal k_xl : unsigned(12 downto 0) := (others => '0');
    signal v271 : unsigned(0 downto 0);
    signal v272 : unsigned(0 downto 0);
    signal v273 : unsigned(12 downto 0);
    signal k_lm : unsigned(12 downto 0) := (others => '0');
    signal v274 : unsigned(0 downto 0);
    signal v275 : unsigned(12 downto 0);
    signal k_ln : unsigned(12 downto 0) := (others => '0');
    signal v276 : unsigned(0 downto 0);
    signal v277 : unsigned(0 downto 0);
    signal v278 : unsigned(12 downto 0);
    signal k_le : unsigned(12 downto 0) := (others => '0');
    signal v279 : unsigned(12 downto 0);
    signal v280 : unsigned(2 downto 0);
    signal v281 : unsigned(0 downto 0);
    signal v282 : unsigned(0 downto 0);
    signal v283 : unsigned(12 downto 0);
    signal v284 : unsigned(1 downto 0);
    signal v285 : unsigned(0 downto 0);
    signal v286 : unsigned(0 downto 0);
    signal v287 : unsigned(0 downto 0);
    signal v288 : unsigned(12 downto 0);
    signal k_xs : unsigned(12 downto 0) := (others => '0');
    signal v289 : unsigned(0 downto 0);
    signal v290 : unsigned(12 downto 0);
    signal k_sx0 : unsigned(12 downto 0) := (others => '0');
    signal k_sx1 : unsigned(12 downto 0) := (others => '0');
    signal v291 : unsigned(0 downto 0);
    signal v292 : unsigned(0 downto 0);
    signal v293 : unsigned(0 downto 0);
    signal v294 : unsigned(0 downto 0);
    signal v295 : unsigned(0 downto 0);
    signal v296 : unsigned(11 downto 0);
    signal v297 : unsigned(12 downto 0);
    signal k_sid : unsigned(7 downto 0) := (others => '0');
    signal v298 : unsigned(7 downto 0);
    signal k_go : unsigned(0 downto 0) := (others => '0');
    signal v299 : unsigned(0 downto 0);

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
    o_st <= c_ow and c_ir(4) and c_ir(0);
    o_pi <= c_ow and c_ir(3) and c_ir(2);
    o_p0 <= c_ow and c_ir(4) and c_ir(1);
    o_hw <= c_ow and c_ir(5) and c_ir(0);
    o_eg <= c_ow and c_ir(4) and c_ir(2);
    o_pit <= c_ow and c_ir(5) and c_ir(1);
    o_nit <= c_ow and c_ir(6) and c_ir(0);
    o_u2 <= c_ow and c_ir(4) and c_ir(3);
    o_n3 <= c_ow and c_ir(5) and c_ir(2);
    o_va <= c_ow and c_ir(6) and c_ir(1);
    o_ot <= c_ow and c_ir(7) and c_ir(0);
    o_qn <= c_ow and c_ir(5) and c_ir(3);
    o_o2 <= c_ow and c_ir(6) and c_ir(2);
    o_o1 <= c_ow and c_ir(7) and c_ir(1);
    o_ra <= c_ow and c_ir(8) and c_ir(0);
    o_a3 <= c_ow and c_ir(5) and c_ir(4);
    o_a2 <= c_ow and c_ir(6) and c_ir(3);
    o_a1 <= c_ow and c_ir(7) and c_ir(2);
    o_rr <= c_ow and c_ir(8) and c_ir(1);
    o_c3 <= c_ow and c_ir(6) and c_ir(4);
    o_c2 <= c_ow and c_ir(7) and c_ir(3);
    o_c1 <= c_ow and c_ir(8) and c_ir(2);
    o_pw <= c_ow and c_ir(6) and c_ir(5);
    o_kx <= c_ow and c_ir(7) and c_ir(4);
    o_g0 <= c_ow and c_ir(8) and c_ir(3);
    o_go <= c_ow and c_ir(7) and c_ir(5);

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
            if l_kw = '1' and (l_ka(0) = '0' or l_ka(8 downto 1) = 0) then r_k0(to_integer(s_lp & l_ka(8 downto 1))) <= l_kd(15 downto 0); end if;
            if l_kw = '1' then r_k1(to_integer(s_lp & l_ka(8 downto 1))) <= l_kd(15 downto 0); end if;
            q_l0 <= r_l0(to_integer(not s_lp & a_l0));
            q_l1 <= r_l1(to_integer(not s_lp & a_l1));
            q_k0 <= r_k0(to_integer(not s_lp & a_k0));
            q_k1 <= r_k1(to_integer(not s_lp & a_k1));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The painter: the line is emptied (255 = nothing), then strip after strip is painted over what is there. The processor starts it (port go: which half)
    ---------------------------------------------------------------------------
    p_paint : process(clk)
        variable v_n : unsigned(4 + 2 downto 0);
    begin
        if rising_edge(clk) then
            if o_go = '1' then
                i_half <= c_a(0 downto 0);
                p_clr  <= '1';
                p_cw   <= (others => '0');
                i_run  <= "0";
            elsif p_clr = '1' then
                p_cw <= p_cw + 1;
                if p_cw = s_wm1(10 downto 3) then
                    p_clr  <= '0';
                    i_run  <= "1";
                    i_slot <= (others => '0');
                    i_item <= (others => '0');
                end if;
            elsif i_run = 1 then
                if i_slot = p_pit then
                    i_slot <= (others => '0');
                    v_n := ("00" & i_item) + 1;
                    if v_n < ("00" & p_nit) then
                        i_item <= v_n(4 downto 0);
                    else
                        i_run <= "0";
                    end if;
                else
                    i_slot <= i_slot + 1;
                end if;
            end if;
            p_cl0 <= p_clr;

            -- the strip's ends, cut at the edges of the store
            p_new <= '0';
            if k_go(0) = '1' and k_sx1(12) = '0' and (k_sx0(12) = '1' or k_sx0(11) = '0') then
                p_new <= '1';
                if k_sx0(12) = '1' then p_a <= (others => '0'); else p_a <= k_sx0(10 downto 0); end if;
                if k_sx1(11) = '1' then p_b <= (others => '1'); else p_b <= k_sx1(10 downto 0); end if;
                p_id <= std_logic_vector(k_sid);
            end if;
            p_pwe <= (others => '0');
            if p_clr = '1' then
                p_pwe <= (others => '1');
                p_pwa <= i_half & p_cw;
                p_pwd <= (others => '1');
            elsif p_bsy = '1' then
                for i in 0 to 7 loop
                    p_pwe(i) <= (p_ml(i) or not p_fst) and (p_mh(i) or not p_eql);
                end loop;
                p_pwa <= i_half & p_wd;
                p_pwd <= p_idb;
            end if;
            p_fst <= '0';
            if p_new = '1' then
                p_bsy <= '1';
                p_fst <= '1';
                p_wd  <= p_a(10 downto 3);
                p_wl  <= p_b(10 downto 3);
                p_idb <= p_id;
                for i in 0 to 7 loop
                    if i >= to_integer(p_a(2 downto 0)) then p_ml(i) <= '1'; else p_ml(i) <= '0'; end if;
                    if i <= to_integer(p_b(2 downto 0)) then p_mh(i) <= '1'; else p_mh(i) <= '0'; end if;
                end loop;
            elsif p_eql = '1' then
                p_bsy <= '0';
            else
                p_wd <= p_wd + 1;
            end if;
        end if;
    end process;
    p_eql <= '1' when p_wd = p_wl else '0';

    p_pmem : process(clk)
    begin
        if rising_edge(clk) then
            if p_pwe(0) = '1' then r_p0(to_integer(p_pwa)) <= p_pwd; end if;
            q_p(0) <= unsigned(r_p0(to_integer(p_pra)));
            if p_pwe(1) = '1' then r_p1(to_integer(p_pwa)) <= p_pwd; end if;
            q_p(1) <= unsigned(r_p1(to_integer(p_pra)));
            if p_pwe(2) = '1' then r_p2(to_integer(p_pwa)) <= p_pwd; end if;
            q_p(2) <= unsigned(r_p2(to_integer(p_pra)));
            if p_pwe(3) = '1' then r_p3(to_integer(p_pwa)) <= p_pwd; end if;
            q_p(3) <= unsigned(r_p3(to_integer(p_pra)));
            if p_pwe(4) = '1' then r_p4(to_integer(p_pwa)) <= p_pwd; end if;
            q_p(4) <= unsigned(r_p4(to_integer(p_pra)));
            if p_pwe(5) = '1' then r_p5(to_integer(p_pwa)) <= p_pwd; end if;
            q_p(5) <= unsigned(r_p5(to_integer(p_pra)));
            if p_pwe(6) = '1' then r_p6(to_integer(p_pwa)) <= p_pwd; end if;
            q_p(6) <= unsigned(r_p6(to_integer(p_pra)));
            if p_pwe(7) = '1' then r_p7(to_integer(p_pwa)) <= p_pwd; end if;
            q_p(7) <= unsigned(r_p7(to_integer(p_pra)));
        end if;
    end process;

    with i_item select v0 <= "00000" when "00000", "00001" when "00001", "00010" when "00010", "00100" when "00011", "00101" when "00100", "00110" when "00101", "01000" when "00110", "01001" when "00111", "01010" when "01000", "01100" when "01001", "01101" when "01010", "01110" when "01011", "10000" when "01100", "10001" when "01101", "10010" when "01110", "10100" when "01111", "10101" when "10000", "10110" when "10001", "11000" when "10010", "11001" when "10011", "11010" when "10100", "11100" when "10101", "11101" when "10110", "11110" when "10111", "00000" when "11000", "00001" when "11001", "00010" when "11010", "00100" when "11011", "00101" when "11100", "00110" when "11101", "01000" when "11110", "01001" when "11111", (others => '0') when others;
    v1 <= i_item(3 downto 1);
    v2 <= "0";
    v3 <= i_item(0 downto 0);
    v4 <= v1 & v2 & v3;
    v5 <= v0 when p_n3(0) = '1' else v4;
    v6 <= k_s(2 downto 2);
    v7 <= p_ot and v6;
    v8 <= p_va xor (13 downto 0 => v7(0));
    v9 <= k_s(4 downto 2);
    v10 <= "0000000000";
    v11 <= v9 & v10;
    v12 <= f_zx(v8, 15) + f_zx(v11, 15);
    v13 <= v12(13 downto 0);
    v14 <= k_v(13 downto 13);
    v15 <= k_v(12 downto 12);
    v16 <= v14 when p_u2(0) = '1' else v15;
    v17 <= k_s_d1(1 downto 0);
    v18 <= v17(0 downto 0);
    v19 <= v16 xor v18;
    v20 <= v17(0 downto 0);
    v21 <= v17(1 downto 1);
    v22 <= v20 when p_u2(0) = '1' else v21;
    v23 <= k_v(12 downto 12);
    v24 <= v17(0 downto 0);
    v25 <= v23 when p_u2(0) = '1' else v24;
    v26 <= k_v(11 downto 0);
    v27 <= v22 & v25 & v26;
    v28 <= p_qn & "0000000000";
    v29 <= f_zx(v27, 15) - f_zx(v28, 15);
    v30 <= "0";
    v31 <= i_slot_d2(2 downto 0);
    v32 <= v31(2 downto 2);
    v33 <= v31(0 downto 0);
    v34 <= p_o2 when v33(0) = '1' else f_zx(p_o1, 8);
    v35 <= v31(1 downto 1);
    v36 <= not p_u2;
    v37 <= "0";
    v38 <= p_u2 & v36 & v37 & v37 & v37 & v37 & v37 & v37;
    v39 <= v34 when v35(0) = '1' else v38;
    v40 <= p_o2 when v32(0) = '1' else v39;
    v41 <= v30 & v40;
    v42 <= v31(1 downto 1);
    v43 <= not v42;
    v44 <= v31(0 downto 0);
    v45 <= not v44;
    v46 <= v43 and v45;
    v47 <= v41 xor (8 downto 0 => v46(0));
    v48 <= k_of & "00000";
    v49 <= f_sx(k_t1, 16) + f_sx(v48, 16);
    v50 <= k_t(15 downto 15);
    v51 <= k_t xor (15 downto 0 => v50(0));
    v52 <= v51(14 downto 0);
    v53 <= k_t(15 downto 15);
    v54 <= "0";
    v55 <= v54 & k_f;
    v56 <= i_slot_d5(2 downto 0);
    v57 <= v56(2 downto 2);
    v58 <= not v57;
    v59 <= v56(1 downto 1);
    v60 <= not v59;
    v61 <= v58 and v60;
    v62 <= v55 xor (15 downto 0 => v61(0));
    v63 <= "0";
    v64 <= p_qn when v61(0) = '1' else f_zx(v63, 3);
    v65 <= v64 & "0000000000";
    v66 <= (f_sx(v62, 17) & "1") + (f_zx(v65, 17) & v61);
    v67 <= v66(17 downto 1);
    v68 <= k_e(16 downto 5);
    v69 <= "0" when v68(11 downto 7) = 0 or v68(11 downto 7) = 31 else "1";
    v70 <= f_sx(v68, 8) when v69 = "0" else v68(11) & (6 downto 0 => not v68(11));
    v71 <= "0";
    v72 <= k_e(16 downto 16);
    v73 <= k_e xor (16 downto 0 => v72(0));
    v74 <= v73(15 downto 0);
    v75 <= v74(15 downto 13);
    v76 <= "0" when v75 = 0 else "1";
    v77 <= (others => '0') when v71(0) = '1' else (others => '1') when v76(0) = '1' else f_zx(v74, 13);
    v78 <= k_em(12 downto 3);
    v79 <= f_sqr(v78, 0, 3, 15);
    v80 <= f_sqr(v78, 4, 9, 12);
    v81 <= k_em(12 downto 3);
    v82 <= k_em(2 downto 1);
    v83 <= f_row(v81, '0', v82, '0', 12);
    v84 <= k_s2_1 & "00000000";
    v85 <= f_zx(k_s2_0, 20) + v84;
    v86 <= v85(19 downto 5);
    v87 <= k_hl_0_d1(11 downto 6);
    v88 <= k_s2 + f_zx(v87, 15);
    v89 <= v88(14 downto 2);
    v90 <= i_slot_d9(2 downto 0);
    v91 <= v90(2 downto 2);
    v92 <= not v91;
    v93 <= v90(1 downto 1);
    v94 <= not v93;
    v95 <= v92 and v94;
    v96 <= v90(2 downto 2);
    v97 <= v90(0 downto 0);
    v98 <= p_a2 when v97(0) = '1' else p_a1;
    v99 <= p_a3 when v96(0) = '1' else v98;
    v100 <= "0";
    v101 <= v99 & v100 & v100 & v100 & v100;
    v102 <= p_ra when v95(0) = '1' else f_zx(v101, 13);
    v103 <= k_am(3 downto 0);
    v104 <= f_row(k_q2, '0', v103, '0', 17);
    v105 <= k_am(7 downto 4);
    v106 <= f_row(k_q2, '0', v105, '0', 17);
    v107 <= k_am(11 downto 8);
    v108 <= f_row(k_q2, '0', v107, '0', 17);
    v109 <= k_am(12 downto 12);
    v110 <= f_row(k_q2, '0', v109, '0', 13);
    v111 <= k_zz_1 & "0000";
    v112 <= f_zx(k_zz_0, 21) + v111;
    v113 <= k_zz_3 & "0000";
    v114 <= f_zx(k_zz_2, 18) + f_zx(v113, 18);
    v115 <= i_slot_d12(2 downto 0);
    v116 <= v115(2 downto 2);
    v117 <= not v116;
    v118 <= v115(1 downto 1);
    v119 <= not v118;
    v120 <= v117 and v119;
    v121 <= v115(2 downto 2);
    v122 <= v115(0 downto 0);
    v123 <= p_c2 when v122(0) = '1' else p_c1;
    v124 <= p_c3 when v121(0) = '1' else v123;
    v125 <= "0";
    v126 <= v124 & v125 & v125 & v125 & v125;
    v127 <= p_rr when v120(0) = '1' else f_zx(v126, 13);
    v128 <= k_zz_s26 & "00000000";
    v129 <= f_zx(k_zz_s25, 26) + v128;
    v130 <= f_zx(v129(25 downto 11), 14);
    v131 <= f_zx(k_cc, 15) - f_zx(k_zz, 15);
    v132 <= k_r xor (14 downto 0 => k_tn_d9(0));
    v133 <= k_r(14 downto 4);
    v134 <= v133(10 downto 10);
    v135 <= v133(9 downto 8);
    v136 <= "0" when v135 = 0 else "1";
    v137 <= (others => '0') when v134(0) = '1' else (others => '1') when v136(0) = '1' else f_sx(v133, 8);
    v138 <= f_sx(k_xk, 16) - f_sx(k_xk_d1, 16);
    v139 <= f_zx(k_l, 9) + f_zx(k_l_d1, 9);
    v140 <= k_late(12 downto 8);
    with v140 select v141 <= "00000" when "00000", "00001" when "00001", "00010" when "00010", "00100" when "00011", "00101" when "00100", "00110" when "00101", "01000" when "00110", "01001" when "00111", "01010" when "01000", "01100" when "01001", "01101" when "01010", "01110" when "01011", "10000" when "01100", "10001" when "01101", "10010" when "01110", "10100" when "01111", "10101" when "10000", "10110" when "10001", "11000" when "10010", "11001" when "10011", "11010" when "10100", "11100" when "10101", "11101" when "10110", "11110" when "10111", "00000" when "11000", "00001" when "11001", "00010" when "11010", "00100" when "11011", "00101" when "11100", "00110" when "11101", "01000" when "11110", "01001" when "11111", (others => '0') when others;
    v142 <= v140(3 downto 1);
    v143 <= "0";
    v144 <= v140(0 downto 0);
    v145 <= v142 & v143 & v144;
    v146 <= v141 when p_n3(0) = '1' else v145;
    v147 <= k_late(7 downto 0);
    v148 <= "1";
    v149 <= "1" when v147 = f_zx(v148, 8) else "0";
    v150 <= k_w(15 downto 15);
    v151 <= k_w(13 downto 0);
    v152 <= v151(12 downto 0);
    v153 <= v152(4 downto 0);
    v154 <= "00000000";
    v155 <= v153 & v154;
    v156 <= v152(12 downto 5);
    v157 <= "0";
    v158 <= "1" when v156 = f_zx(v157, 8) else "0";
    v159 <= v155 when v158(0) = '1' else v152;
    v160 <= v159(8 downto 0);
    v161 <= "0000";
    v162 <= v160 & v161;
    v163 <= v159(12 downto 9);
    v164 <= "0";
    v165 <= "1" when v163 = f_zx(v164, 4) else "0";
    v166 <= v162 when v165(0) = '1' else v159;
    v167 <= v158 & v165;
    v168 <= k_sm(8 downto 1);
    v169 <= f_zx(k_sm, 10) + f_zx(v168, 10);
    v170 <= f_zx(k_l_d3, 9) + f_zx(p_g0, 9);
    v171 <= not k_wn;
    v172 <= k_one and v171;
    v173 <= k_ef_d10 when v172(0) = '1' else k_el;
    v174 <= f_sx(k_el, 9) - f_sx(k_ef_d11, 9);
    v175 <= k_ef_d11(7 downto 7);
    v176 <= k_nx1(10 downto 0);
    v177 <= "00";
    v178 <= v176 & v177;
    v179 <= k_nx1(12 downto 11);
    v180 <= "0";
    v181 <= "1" when v179 = f_zx(v180, 2) else "0";
    v182 <= v178 when v181(0) = '1' else k_nx1;
    v183 <= v182(11 downto 0);
    v184 <= "0";
    v185 <= v183 & v184;
    v186 <= v182(12 downto 12);
    v187 <= "0";
    v188 <= "1" when v186 = v187 else "0";
    v189 <= v185 when v188(0) = '1' else v182;
    v190 <= v181 & v188;
    v191 <= f_zx(k_l_d3, 9) - f_zx(k_l_d2, 9);
    v192 <= "0";
    v193 <= f_zx(k_g1, 11) + f_zx(k_g2, 11);
    v194 <= v193(10 downto 8);
    v195 <= "0" when v194 = 0 else "1";
    v196 <= (others => '0') when v192(0) = '1' else (others => '1') when v195(0) = '1' else f_zx(v193, 8);
    v197 <= "0" when k_ed(8 downto 7) = 0 or k_ed(8 downto 7) = 3 else "1";
    v198 <= f_sx(k_ed, 8) when v197 = "0" else k_ed(8) & (6 downto 0 => not k_ed(8));
    v199 <= k_df(8 downto 2);
    v200 <= "0" when v199(6 downto 5) = 0 or v199(6 downto 5) = 3 else "1";
    v201 <= f_sx(v199, 6) when v200 = "0" else v199(6) & (4 downto 0 => not v199(6));
    v202 <= "0";
    v203 <= "0";
    v204 <= k_g & v201 & v202 & v203;
    v205 <= k_latex(12 downto 8);
    with v205 select v206 <= "00000" when "00000", "00001" when "00001", "00010" when "00010", "00100" when "00011", "00101" when "00100", "00110" when "00101", "01000" when "00110", "01001" when "00111", "01010" when "01000", "01100" when "01001", "01101" when "01010", "01110" when "01011", "10000" when "01100", "10001" when "01101", "10010" when "01110", "10100" when "01111", "10101" when "10000", "10110" when "10001", "11000" when "10010", "11001" when "10011", "11010" when "10100", "11100" when "10101", "11101" when "10110", "11110" when "10111", "00000" when "11000", "00001" when "11001", "00010" when "11010", "00100" when "11011", "00101" when "11100", "00110" when "11101", "01000" when "11110", "01001" when "11111", (others => '0') when others;
    v207 <= v205(3 downto 1);
    v208 <= "0";
    v209 <= v205(0 downto 0);
    v210 <= v207 & v208 & v209;
    v211 <= v206 when p_n3(0) = '1' else v210;
    v212 <= i_half & v211;
    v213 <= k_latex(7 downto 0);
    v214 <= "100";
    v215 <= "1" when v213 = f_zx(v214, 8) else "0";
    v216 <= v215 and i_run_d18;
    v217 <= k_sl_d2(4 downto 2);
    v218 <= "1";
    v219 <= v217 & v218;
    v220 <= f_row(p_pw, '0', v219, '0', 17);
    v221 <= f_sx(k_xk_d4, 16) + f_sx(k_xk_d5, 16);
    v222 <= k_ec(3 downto 0);
    v223 <= f_row(p_kx, '0', v222, '0', 14);
    v224 <= k_ec(7 downto 4);
    v225 <= f_row(p_kx, '0', v224, '1', 14);
    v226 <= k_nx3(11 downto 4);
    v227 <= k_cx_0(16 downto 2);
    v228 <= f_zx(v227, 17) + f_sx(k_xk_d6, 17);
    v229 <= v228(16 downto 1);
    v230 <= v229(12 downto 0);
    v231 <= f_zx(v227, 17) + f_sx(k_xk_d5, 17);
    v232 <= v231(16 downto 1);
    v233 <= v232(12 downto 0);
    v234 <= p_pw(12 downto 2);
    v235 <= f_zx(v227, 16) - f_zx(v234, 16);
    v236 <= v235(15 downto 1);
    v237 <= k_sk_1 & "0000";
    v238 <= f_zx(k_sk_0, 18) + v237;
    v239 <= v238(17 downto 7);
    v240 <= v227 & "0";
    v241 <= f_zx(v240, 18) + f_sx(k_m2, 18);
    v242 <= v241(17 downto 1);
    v243 <= v242(12 downto 0);
    v244 <= k_rt(4 downto 0);
    v245 <= k_nx3_d2(3 downto 1);
    v246 <= f_row(v244, '0', v245, '0', 8);
    v247 <= k_xq + f_sx(k_sk, 15);
    v248 <= "0";
    v249 <= "0";
    v250 <= k_xm & k_mi_d18 & v248 & v249;
    v251 <= i_half & k_sl_d4;
    v252 <= k_one_d4 and i_run_d21;
    v253 <= k_rt_d1(15 downto 5);
    v254 <= k_ri_0(7 downto 3);
    v255 <= f_zx(v253, 12) - f_zx(v254, 12);
    v256 <= v255(10 downto 0);
    v257 <= not k_wn_d5;
    v258 <= k_one_d5 and v257;
    v259 <= k_x0_d1 when v258(0) = '1' else k_xa;
    v260 <= k_el_d5(7 downto 7);
    v261 <= k_xb(12 downto 0);
    v262 <= "1" when signed(v261) < signed(k_xa) else "0";
    v263 <= v260 and v262;
    v264 <= k_xa when v263(0) = '1' else v261;
    v265 <= k_m(10 downto 1);
    v266 <= "0";
    v267 <= "0";
    v268 <= k_ns1_d5 & k_ns3_d4 & v265 & v266 & v267;
    v269 <= i_half & k_sl_d5;
    v270 <= k_one_d5 and i_run_d22;
    v271 <= not k_wn_d6;
    v272 <= k_one_d6 and v271;
    v273 <= k_x1_d2 when v272(0) = '1' else k_xl;
    v274 <= "1" when signed(k_xl) < signed(k_xv) else "0";
    v275 <= k_xl when v274(0) = '1' else k_xv;
    v276 <= "1" when signed(k_x1_d3) < signed(k_lm) else "0";
    v277 <= k_en_d6 and v276;
    v278 <= k_x1_d3 when v277(0) = '1' else k_lm;
    v279 <= "1100000000000";
    v280 <= k_sl_d8(4 downto 2);
    v281 <= "0";
    v282 <= "1" when v280 = f_zx(v281, 3) else "0";
    v283 <= v279 when v282(0) = '1' else k_ln;
    v284 <= k_sl_d8(1 downto 0);
    v285 <= "0";
    v286 <= "1" when v284 = f_zx(v285, 2) else "0";
    v287 <= k_one_d8 and v286;
    v288 <= v283 when v287(0) = '1' else k_le;
    v289 <= "1" when signed(k_x0_d5) < signed(k_le) else "0";
    v290 <= k_le when v289(0) = '1' else k_x0_d5;
    v291 <= k_x1_d6(12 downto 12);
    v292 <= "1" when signed(k_xs) < signed(k_x1_d6) else "0";
    v293 <= not v292;
    v294 <= k_wn_d10 or v293;
    v295 <= v291 or v294;
    v296 <= k_x1_d6(11 downto 0);
    v297 <= v295 & v296;
    v298 <= f_zx(k_sl_d10, 8);
    v299 <= k_one_d10 and i_run_d27;

    p_item : process(clk)
    begin
        if rising_edge(clk) then
            if o_pit = '1' then p_pit <= f_put(c_a, 8, 0); end if;
            if o_nit = '1' then p_nit <= f_put(c_a, 5, 0); end if;
            if o_u2 = '1' then p_u2 <= f_put(c_a, 1, 0); end if;
            if o_n3 = '1' then p_n3 <= f_put(c_a, 1, 0); end if;
            if o_va = '1' then p_va <= f_put(c_a(17 downto 2), 14, 0); end if;
            if o_ot = '1' then p_ot <= f_put(c_a, 1, 0); end if;
            if o_qn = '1' then p_qn <= f_put(c_a, 3, 0); end if;
            if o_o2 = '1' then p_o2 <= f_put(c_a, 8, 0); end if;
            if o_o1 = '1' then p_o1 <= f_put(c_a, 7, 0); end if;
            if o_ra = '1' then p_ra <= f_put(c_a, 13, 0); end if;
            if o_a3 = '1' then p_a3 <= f_put(c_a, 8, 0); end if;
            if o_a2 = '1' then p_a2 <= f_put(c_a, 8, 0); end if;
            if o_a1 = '1' then p_a1 <= f_put(c_a, 8, 0); end if;
            if o_rr = '1' then p_rr <= f_put(c_a, 13, 0); end if;
            if o_c3 = '1' then p_c3 <= f_put(c_a, 8, 0); end if;
            if o_c2 = '1' then p_c2 <= f_put(c_a, 8, 0); end if;
            if o_c1 = '1' then p_c1 <= f_put(c_a, 8, 0); end if;
            if o_pw = '1' then p_pw <= f_put(c_a, 13, 0); end if;
            if o_kx = '1' then p_kx <= f_put(c_a, 10, 0); end if;
            if o_g0 = '1' then p_g0 <= f_put(c_a, 6, 0); end if;
            i_slot_d1 <= i_slot;
            i_slot_d2 <= i_slot_d1;
            i_slot_d3 <= i_slot_d2;
            i_slot_d4 <= i_slot_d3;
            i_slot_d5 <= i_slot_d4;
            i_slot_d6 <= i_slot_d5;
            i_slot_d7 <= i_slot_d6;
            i_slot_d8 <= i_slot_d7;
            i_slot_d9 <= i_slot_d8;
            i_slot_d10 <= i_slot_d9;
            i_slot_d11 <= i_slot_d10;
            i_slot_d12 <= i_slot_d11;
            i_run_d1 <= i_run;
            i_run_d2 <= i_run_d1;
            i_run_d3 <= i_run_d2;
            i_run_d4 <= i_run_d3;
            i_run_d5 <= i_run_d4;
            i_run_d6 <= i_run_d5;
            i_run_d7 <= i_run_d6;
            i_run_d8 <= i_run_d7;
            i_run_d9 <= i_run_d8;
            i_run_d10 <= i_run_d9;
            i_run_d11 <= i_run_d10;
            i_run_d12 <= i_run_d11;
            i_run_d13 <= i_run_d12;
            i_run_d14 <= i_run_d13;
            i_run_d15 <= i_run_d14;
            i_run_d16 <= i_run_d15;
            i_run_d17 <= i_run_d16;
            i_run_d18 <= i_run_d17;
            i_run_d19 <= i_run_d18;
            i_run_d20 <= i_run_d19;
            i_run_d21 <= i_run_d20;
            i_run_d22 <= i_run_d21;
            i_run_d23 <= i_run_d22;
            i_run_d24 <= i_run_d23;
            i_run_d25 <= i_run_d24;
            i_run_d26 <= i_run_d25;
            i_run_d27 <= i_run_d26;
            k_s <= v5;
            k_s_d1 <= k_s;
            k_v <= v13;
            k_mi <= v19;
            k_mi_d1 <= k_mi;
            k_mi_d2 <= k_mi_d1;
            k_mi_d3 <= k_mi_d2;
            k_mi_d4 <= k_mi_d3;
            k_mi_d5 <= k_mi_d4;
            k_mi_d6 <= k_mi_d5;
            k_mi_d7 <= k_mi_d6;
            k_mi_d8 <= k_mi_d7;
            k_mi_d9 <= k_mi_d8;
            k_mi_d10 <= k_mi_d9;
            k_mi_d11 <= k_mi_d10;
            k_mi_d12 <= k_mi_d11;
            k_mi_d13 <= k_mi_d12;
            k_mi_d14 <= k_mi_d13;
            k_mi_d15 <= k_mi_d14;
            k_mi_d16 <= k_mi_d15;
            k_mi_d17 <= k_mi_d16;
            k_mi_d18 <= k_mi_d17;
            k_t1 <= v29;
            k_of <= v47;
            k_t <= v49;
            k_f <= v52;
            k_tn <= v53;
            k_tn_d1 <= k_tn;
            k_tn_d2 <= k_tn_d1;
            k_tn_d3 <= k_tn_d2;
            k_tn_d4 <= k_tn_d3;
            k_tn_d5 <= k_tn_d4;
            k_tn_d6 <= k_tn_d5;
            k_tn_d7 <= k_tn_d6;
            k_tn_d8 <= k_tn_d7;
            k_tn_d9 <= k_tn_d8;
            k_e <= v67;
            k_ef <= v70;
            k_ef_d1 <= k_ef;
            k_ef_d2 <= k_ef_d1;
            k_ef_d3 <= k_ef_d2;
            k_ef_d4 <= k_ef_d3;
            k_ef_d5 <= k_ef_d4;
            k_ef_d6 <= k_ef_d5;
            k_ef_d7 <= k_ef_d6;
            k_ef_d8 <= k_ef_d7;
            k_ef_d9 <= k_ef_d8;
            k_ef_d10 <= k_ef_d9;
            k_ef_d11 <= k_ef_d10;
            k_em <= v77;
            k_s2_0 <= v79;
            k_s2_1 <= v80;
            k_hl_0 <= v83;
            k_hl_0_d1 <= k_hl_0;
            k_s2 <= v86;
            k_q2 <= v89;
            k_am <= v102;
            k_zz_0 <= v104;
            k_zz_1 <= v106;
            k_zz_2 <= v108;
            k_zz_3 <= v110;
            k_zz_s25 <= v112;
            k_zz_s26 <= v114;
            k_cc <= v127;
            k_zz <= v130;
            k_r <= v131;
            k_xk <= v132;
            k_xk_d1 <= k_xk;
            k_xk_d2 <= k_xk_d1;
            k_xk_d3 <= k_xk_d2;
            k_xk_d4 <= k_xk_d3;
            k_xk_d5 <= k_xk_d4;
            k_xk_d6 <= k_xk_d5;
            k_l <= v137;
            k_l_d1 <= k_l;
            k_l_d2 <= k_l_d1;
            k_l_d3 <= k_l_d2;
            k_late_r <= i_run_d15(0);
            if k_late_r = '0' then
                k_late <= (others => '0');
            elsif k_late(7 downto 0) = p_pit then
                k_late(7 downto 0) <= (others => '0');
                k_late(12 downto 8) <= k_late(12 downto 8) + 1;
            else
                k_late(7 downto 0) <= k_late(7 downto 0) + 1;
            end if;
            k_w <= v138;
            k_sm <= v139;
            k_sl <= v146;
            k_sl_d1 <= k_sl;
            k_sl_d2 <= k_sl_d1;
            k_sl_d3 <= k_sl_d2;
            k_sl_d4 <= k_sl_d3;
            k_sl_d5 <= k_sl_d4;
            k_sl_d6 <= k_sl_d5;
            k_sl_d7 <= k_sl_d6;
            k_sl_d8 <= k_sl_d7;
            k_sl_d9 <= k_sl_d8;
            k_sl_d10 <= k_sl_d9;
            k_one <= v149;
            k_one_d1 <= k_one;
            k_one_d2 <= k_one_d1;
            k_one_d3 <= k_one_d2;
            k_one_d4 <= k_one_d3;
            k_one_d5 <= k_one_d4;
            k_one_d6 <= k_one_d5;
            k_one_d7 <= k_one_d6;
            k_one_d8 <= k_one_d7;
            k_one_d9 <= k_one_d8;
            k_one_d10 <= k_one_d9;
            k_wn <= v150;
            k_wn_d1 <= k_wn;
            k_wn_d2 <= k_wn_d1;
            k_wn_d3 <= k_wn_d2;
            k_wn_d4 <= k_wn_d3;
            k_wn_d5 <= k_wn_d4;
            k_wn_d6 <= k_wn_d5;
            k_wn_d7 <= k_wn_d6;
            k_wn_d8 <= k_wn_d7;
            k_wn_d9 <= k_wn_d8;
            k_wn_d10 <= k_wn_d9;
            k_nx1 <= v166;
            k_ns1 <= v167;
            k_ns1_d1 <= k_ns1;
            k_ns1_d2 <= k_ns1_d1;
            k_ns1_d3 <= k_ns1_d2;
            k_ns1_d4 <= k_ns1_d3;
            k_ns1_d5 <= k_ns1_d4;
            k_g1 <= v169;
            k_g2 <= v170;
            k_el <= v173;
            k_el_d1 <= k_el;
            k_el_d2 <= k_el_d1;
            k_el_d3 <= k_el_d2;
            k_el_d4 <= k_el_d3;
            k_el_d5 <= k_el_d4;
            k_ed <= v174;
            k_en <= v175;
            k_en_d1 <= k_en;
            k_en_d2 <= k_en_d1;
            k_en_d3 <= k_en_d2;
            k_en_d4 <= k_en_d3;
            k_en_d5 <= k_en_d4;
            k_en_d6 <= k_en_d5;
            k_nx3 <= v189;
            k_nx3_d1 <= k_nx3;
            k_nx3_d2 <= k_nx3_d1;
            k_ns3 <= v190;
            k_ns3_d1 <= k_ns3;
            k_ns3_d2 <= k_ns3_d1;
            k_ns3_d3 <= k_ns3_d2;
            k_ns3_d4 <= k_ns3_d3;
            k_df <= v191;
            k_g <= v196;
            k_latex_r <= i_run_d17(0);
            if k_latex_r = '0' then
                k_latex <= (others => '0');
            elsif k_latex(7 downto 0) = p_pit then
                k_latex(7 downto 0) <= (others => '0');
                k_latex(12 downto 8) <= k_latex(12 downto 8) + 1;
            else
                k_latex(7 downto 0) <= k_latex(7 downto 0) + 1;
            end if;
            k_ec <= v198;
            k_gw_wd <= v204;
            k_gw_wa <= v212;
            k_gw_we <= v216;
            k_cx_0 <= v220;
            k_m2 <= v221;
            k_sk_0 <= v223;
            k_sk_1 <= v225;
            q_rt <= unsigned(C_rt(to_integer(v226)));
            k_rt <= q_rt;
            k_rt_d1 <= k_rt;
            k_x0 <= v230;
            k_x0_d1 <= k_x0;
            k_x0_d2 <= k_x0_d1;
            k_x0_d3 <= k_x0_d2;
            k_x0_d4 <= k_x0_d3;
            k_x0_d5 <= k_x0_d4;
            k_x1 <= v233;
            k_x1_d1 <= k_x1;
            k_x1_d2 <= k_x1_d1;
            k_x1_d3 <= k_x1_d2;
            k_x1_d4 <= k_x1_d3;
            k_x1_d5 <= k_x1_d4;
            k_x1_d6 <= k_x1_d5;
            k_xq <= v236;
            k_sk <= v239;
            k_xm <= v243;
            k_ri_0 <= v246;
            k_xb <= v247;
            k_xw_wd <= v250;
            k_xw_wa <= v251;
            k_xw_we <= v252;
            k_m <= v256;
            k_xa <= v259;
            k_xv <= v264;
            k_rw_wd <= v268;
            k_rw_wa <= v269;
            k_rw_we <= v270;
            k_xl <= v273;
            k_lm <= v275;
            k_ln <= v278;
            k_le <= v288;
            k_xs <= v290;
            k_sx0 <= k_xs;
            k_sx1 <= v297;
            k_sid <= v298;
            k_go <= v299;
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
    p_pra <= s_lp & p_pcn(10 downto 3);
    w70 <= n_id(4 downto 0);
    w71 <= s_lp & w70;
    w72 <= n_id_d1(4 downto 0);
    w73 <= s_lp & w72;
    w74 <= n_xp & "0";
    w75 <= n_xw(15 downto 3);
    w76 <= f_sx(w74, 14) - f_sx(w75, 14);
    w77 <= w76(12 downto 0);
    w78 <= n_d(12 downto 12);
    w79 <= w78 & n_d;
    w80 <= w79(5 downto 0);
    w81 <= "00000000";
    w82 <= w80 & w81;
    w83 <= n_rw(15 downto 12);
    w84 <= w83(3 downto 3);
    w85 <= w82 when w84(0) = '1' else w79;
    w86 <= w85(9 downto 0);
    w87 <= "0000";
    w88 <= w86 & w87;
    w89 <= w83(2 downto 2);
    w90 <= w88 when w89(0) = '1' else w85;
    w91 <= n_d1(11 downto 0);
    w92 <= "00";
    w93 <= w91 & w92;
    w94 <= n_rw_d1(15 downto 12);
    w95 <= w94(1 downto 1);
    w96 <= w93 when w95(0) = '1' else n_d1;
    w97 <= w96(12 downto 0);
    w98 <= "0";
    w99 <= w97 & w98;
    w100 <= w94(0 downto 0);
    w101 <= w99 when w100(0) = '1' else w96;
    w102 <= n_d2(13 downto 1);
    w103 <= f_sx(w102, 14);
    w104 <= "1";
    w105 <= n_rw_d2(11 downto 2);
    w106 <= w104 & w105;
    w107 <= w106(3 downto 0);
    w108 <= f_row(w103, '1', w107, '0', 17);
    w109 <= w106(7 downto 4);
    w110 <= f_row(w103, '1', w109, '0', 17);
    w111 <= w106(10 downto 8);
    w112 <= f_row(w103, '1', w111, '0', 16);
    w113 <= n_o_1 & "0000";
    w114 <= f_sx(n_o_0, 21) + w113;
    w115 <= n_o_2_d1 & "00000000";
    w116 <= f_sx(n_o_s35, 24) + w115;
    w117 <= w116(23 downto 10);
    w118 <= "0" when n_o(13 downto 12) = 0 or n_o(13 downto 12) = 3 else "1";
    w119 <= f_sx(n_o, 13) when w118 = "0" else n_o(13) & (11 downto 0 => not n_o(13));
    w120 <= n_xw_d6(2 downto 2);
    w121 <= n_xo(0 downto 0);
    w122 <= p_st and w121;
    w123 <= w120 xor w122;
    w124 <= w119 xor (12 downto 0 => w123(0));
    w125 <= n_o(13 downto 13);
    w126 <= n_o xor (13 downto 0 => w125(0));
    w127 <= w126(12 downto 0);
    w128 <= w127(10 downto 8);
    w129 <= "111";
    w130 <= "1" when w128 = w129 else "0";
    w131 <= w127(12 downto 11);
    w132 <= "0" when w131 = 0 else "1";
    w133 <= w130 or w132;
    w134 <= w127(7 downto 3);
    w135 <= w133 & w134;
    with w135 select w136 <= "000" when "000000", "000" when "000001", "000" when "000010", "000" when "000011", "000" when "000100", "000" when "000101", "000" when "000110", "000" when "000111", "000" when "001000", "000" when "001001", "000" when "001010", "000" when "001011", "000" when "001100", "000" when "001101", "000" when "001110", "000" when "001111", "000" when "010000", "000" when "010001", "000" when "010010", "000" when "010011", "000" when "010100", "000" when "010101", "000" when "010110", "000" when "010111", "000" when "011000", "000" when "011001", "000" when "011010", "000" when "011011", "000" when "011100", "000" when "011101", "000" when "011110", "000" when "011111", "000" when "100000", "000" when "100001", "000" when "100010", "000" when "100011", "000" when "100100", "000" when "100101", "000" when "100110", "000" when "100111", "000" when "101000", "000" when "101001", "000" when "101010", "000" when "101011", "001" when "101100", "001" when "101101", "001" when "101110", "010" when "101111", "010" when "110000", "010" when "110001", "011" when "110010", "011" when "110011", "011" when "110100", "100" when "110101", "100" when "110110", "100" when "110111", "101" when "111000", "101" when "111001", "101" when "111010", "110" when "111011", "110" when "111100", "110" when "111101", "111" when "111110", "111" when "111111", (others => '0') when others;
    w137 <= n_id_d9(4 downto 2);
    w138 <= p_hw(3 downto 0);
    w139 <= f_row(n_of, '1', w138, '0', 17);
    w140 <= p_hw(7 downto 4);
    w141 <= f_row(n_of, '1', w140, '0', 17);
    w142 <= f_row(p_pi, '0', n_cn, '0', 16);
    w143 <= p_hw(9 downto 8);
    w144 <= f_row(n_of_d1, '1', w143, '0', 15);
    w145 <= n_om_1 & "0000";
    w146 <= f_sx(n_om_0, 21) + w145;
    w147 <= n_xc_0 + f_zx(p_p0, 16);
    w148 <= n_om_2 & "00000000";
    w149 <= f_sx(n_om_s43, 23) + w148;
    w150 <= w149(22 downto 8);
    w151 <= n_xi & "0";
    w152 <= f_sx(n_om, 18) + f_zx(w151, 18);
    w153 <= w152(15 downto 0);
    w154 <= s_wm1 & "000";
    w155 <= n_pl(15 downto 15);
    w156 <= not w155;
    w157 <= n_pl xor (15 downto 0 => w156(0));
    w158 <= n_pl(15 downto 15);
    w159 <= not w158;
    w160 <= (f_zx(w154, 17) & "1") + (f_sx(w157, 17) & w159);
    w161 <= w160(17 downto 1);
    w162 <= s_wm1 & "000";
    w163 <= n_fo_d(14 downto 0);
    w164 <= w163(14 downto 14);
    w165 <= not w164;
    w166 <= w163 xor (14 downto 0 => w165(0));
    w167 <= w163(14 downto 14);
    w168 <= not w167;
    w169 <= (f_zx(w162, 16) & "1") + (f_sx(w166, 16) & w168);
    w170 <= w169(16 downto 1);
    w171 <= w170(13 downto 0);
    w172 <= n_xo_d7(0 downto 0);
    w173 <= p_st and w172;
    w174 <= n_fo_r_d1 when w173(0) = '1' else n_fo_r;
    w175 <= n_fo_r_d1(13 downto 3);
    w176 <= w175(10 downto 1);
    w177 <= w175(0 downto 0);
    w178 <= f_zx(w176, 11) + f_zx(w177, 11);
    w179 <= w178(9 downto 0);
    w180 <= w175(10 downto 1);
    w181 <= n_fo_r_d1(2 downto 0);
    w182 <= w175(0 downto 0);
    w183 <= w181 xor (2 downto 0 => w182(0));
    w184 <= "1";
    w185 <= w183 & w184;
    w186 <= n_rc(13 downto 1);
    w187 <= n_rc when s_sdv(0) = '1' else f_zx(w186, 14);
    w188 <= "1100";
    w189 <= "1010";
    w190 <= w188 when s_sdv(0) = '1' else w189;
    w191 <= f_zx(w187, 15) + f_zx(w190, 15);
    w192 <= w191(12 downto 0);
    w193 <= n_lc_t(12 downto 4);
    w194 <= w193(8 downto 1);
    w195 <= w193(0 downto 0);
    w196 <= f_zx(w194, 9) + f_zx(w195, 9);
    w197 <= w196(7 downto 0);
    w198 <= w193(8 downto 1);
    w199 <= n_lc_t(3 downto 0);
    w200 <= w193(0 downto 0);
    w201 <= w199 xor (3 downto 0 => w200(0));
    w202 <= "1";
    w203 <= w201 & w202;
    w204 <= n_id_d18(4 downto 0);
    w205 <= n_id_d19(4 downto 0);
    w206 <= "1" when w204 = w205 else "0";
    w207 <= not w206;
    w208 <= n_id_d18(7 downto 7);
    w209 <= not w208;
    w210 <= w207 and w209;
    a_l0 <= n_lye;
    a_l1 <= n_lyo;
    w211 <= n_id_d19(7 downto 7);
    w212 <= f_zx(n_lyq1, 9) - f_zx(n_lyq0, 9);
    a_k0 <= n_lce;
    w213 <= n_xox(0 downto 0);
    a_k1 <= n_lco;
    w214 <= n_xoxx(0 downto 0);
    w215 <= n_id_d19(4 downto 0);
    w216 <= s_lp & w215;
    w217 <= n_lyf_d3(1 downto 0);
    w218 <= f_row(n_ly_d, '1', w217, '0', 11);
    w219 <= n_lyf_d3(3 downto 2);
    w220 <= f_row(n_ly_d, '1', w219, '0', 11);
    w221 <= f_sx(n_lc1, 9) - f_sx(n_lc0, 9);
    w222 <= n_ly_m_1 & "00";
    w223 <= f_sx(n_ly_m_0, 13) + w222;
    w224 <= w223(12 downto 4);
    w225 <= n_lcf_d3(2 downto 0);
    w226 <= f_row(n_lc_d, '1', w225, '0', 12);
    w227 <= n_lcf_d3(4 downto 3);
    w228 <= f_row(n_lc_d, '1', w227, '0', 11);
    w229 <= n_gw(15 downto 8);
    w230 <= f_row(w229, '0', n_ed_d12, '0', 11);
    w231 <= n_gw(7 downto 2);
    with w231 select w232 <= "00000000" when "000000", "00000001" when "000001", "00000010" when "000010", "00000100" when "000011", "00000101" when "000100", "00000110" when "000101", "00000111" when "000110", "00001000" when "000111", "00001010" when "001000", "00001011" when "001001", "00001100" when "001010", "00001101" when "001011", "00001110" when "001100", "00010000" when "001101", "00010001" when "001110", "00010010" when "001111", "00010011" when "010000", "00010100" when "010001", "00010110" when "010010", "00010111" when "010011", "00011000" when "010100", "00011001" when "010101", "00011010" when "010110", "00011100" when "010111", "00011101" when "011000", "00011110" when "011001", "00011111" when "011010", "00100000" when "011011", "00100010" when "011100", "00100011" when "011101", "00100100" when "011110", "00100101" when "011111", "10100000" when "100000", "10100011" when "100001", "10100110" when "100010", "10101001" when "100011", "10101100" when "100100", "10101111" when "100101", "10110010" when "100110", "10110101" when "100111", "10111000" when "101000", "10111011" when "101001", "10111110" when "101010", "11000001" when "101011", "11000100" when "101100", "11000111" when "101101", "11001010" when "101110", "11001101" when "101111", "11010000" when "110000", "11010011" when "110001", "11010110" when "110010", "11011001" when "110011", "11011100" when "110100", "11011111" when "110101", "11100010" when "110110", "11100101" when "110111", "11101000" when "111000", "11101011" when "111001", "11101110" when "111010", "11110001" when "111011", "11110100" when "111100", "11110111" when "111101", "11111010" when "111110", "11111101" when "111111", (others => '0') when others;
    w233 <= f_zx(n_lyq0_d3, 10) + f_sx(n_ly_m, 10);
    w234 <= w233(7 downto 0);
    w235 <= n_lc_m_1 & "000";
    w236 <= f_sx(n_lc_m_0, 14) + w235;
    w237 <= w236(13 downto 5);
    w238 <= n_gw_d1(15 downto 8);
    w239 <= n_ge_0(10 downto 4);
    w240 <= f_zx(w238, 9) - f_zx(w239, 9);
    w241 <= "0";
    w242 <= not n_tb;
    w243 <= n_xo_d14(0 downto 0);
    w244 <= n_gw_d1(7 downto 2);
    w245 <= w244 & "0";
    w246 <= w242 when w243(0) = '1' else f_sx(w245, 8);
    w247 <= f_zx(w241, 8) when n_no_d2(0) = '1' else w246;
    w248 <= f_sx(n_lc0_d3, 10) + f_sx(n_lc_m, 10);
    w249 <= w248(7 downto 0);
    w250 <= "0";
    w251 <= f_zx(w250, 9) when n_no_d3(0) = '1' else n_gd;
    w252 <= n_gn(8 downto 2);
    w253 <= n_xo_d16(0 downto 0);
    w254 <= not w253;
    w255 <= p_st and w254;
    w256 <= "0";
    w257 <= w252 when w255(0) = '1' else f_zx(w256, 7);
    w258 <= f_sx(n_gn, 10) + f_sx(w257, 10);
    w259 <= n_tn_d1(3 downto 0);
    w260 <= f_row(n_ly_d1, '0', w259, '0', 12);
    w261 <= n_tn_d1(7 downto 4);
    w262 <= f_row(n_ly_d1, '0', w261, '1', 12);
    w263 <= n_gn(8 downto 1);
    w264 <= w263(3 downto 0);
    w265 <= f_row(n_lc, '1', w264, '0', 12);
    w266 <= w263(7 downto 4);
    w267 <= f_row(n_lc, '1', w266, '1', 12);
    w268 <= n_gy(7 downto 0);
    w269 <= w268(3 downto 0);
    w270 <= f_row(n_ly_d2, '0', w269, '0', 12);
    w271 <= w268(7 downto 4);
    w272 <= f_row(n_ly_d2, '0', w271, '0', 12);
    w273 <= n_tt_1 & "0000";
    w274 <= f_zx(n_tt_0, 16) + w273;
    w275 <= w274(15 downto 6);
    w276 <= n_cg_1 & "0000";
    w277 <= f_sx(n_cg_0, 16) + w276;
    w278 <= f_sx(w277(15 downto 6), 9);
    w279 <= n_yg_1 & "0000";
    w280 <= f_zx(n_yg_0, 16) + w279;
    w281 <= w280(15 downto 7);
    w282 <= "0";
    w283 <= p_eg when n_ln_d7(0) = '1' else f_zx(w282, 7);
    w284 <= f_sx(n_cg, 11) + f_sx(n_tt, 11);
    w285 <= "0" when w284(10 downto 7) = 0 or w284(10 downto 7) = 15 else "1";
    w286 <= f_sx(w284, 8) when w285 = "0" else w284(10) & (6 downto 0 => not w284(10));
    w287 <= "0";
    w288 <= f_zx(n_yg, 10) + f_zx(n_lh, 10);
    w289 <= w288(9 downto 8);
    w290 <= "0" when w289 = 0 else "1";
    w291 <= (others => '0') when w287(0) = '1' else (others => '1') when w290(0) = '1' else f_zx(w288, 8);
    w292 <= f_zx(n_yo, 9) + f_zx(n_yo_d2, 9);
    w293 <= f_sx(n_co, 9) + f_sx(n_co_d4, 9);
    w294 <= n_yo_d2 & "0";
    w295 <= f_zx(n_z_a, 10) + f_zx(w294, 10);
    w296 <= n_co_d3 & "0";
    w297 <= f_sx(n_z_ca, 10) + f_sx(w296, 10);
    w298 <= w297(9 downto 2);
    w299 <= n_z_s & "0";
    w300 <= f_zx(w299, 12) + f_zx(n_z_s, 12);
    w301 <= n_z_s(9 downto 1);
    w302 <= n_z_3 & "0";
    w303 <= w302 + f_zx(n_z_0, 13);
    w304 <= "1000000000";
    w305 <= w303 + f_zx(w304, 13);
    w306 <= w305(12 downto 3);
    w307 <= (0 => p_av(39));
    w308 <= not s_l0;
    w309 <= w307 and w308;
    w310 <= "1000000";
    w311 <= w306 when w309(0) = '1' else f_zx(w310, 10);
    w312 <= n_xoxxx(0 downto 0);
    w313 <= n_z_c_d2 when w312(0) = '1' else n_z_c_d1;
    w314 <= w313(7 downto 7);
    w315 <= not w314;
    w316 <= w313(6 downto 0);
    w317 <= "0";
    w318 <= "0";
    w319 <= w315 & w316 & w317 & w318;
    w320 <= "1000000000";
    w321 <= w319 when w309(0) = '1' else w320;
    w322 <= n_z_c_d1 when w312(0) = '1' else n_z_c;
    w323 <= w322(7 downto 7);
    w324 <= not w323;
    w325 <= w322(6 downto 0);
    w326 <= "0";
    w327 <= "0";
    w328 <= w324 & w325 & w326 & w327;
    w329 <= "1000000000";
    w330 <= w328 when w309(0) = '1' else w329;

    p_pipe : process(clk)
    begin
        if rising_edge(clk) then
            if o_sh = '1' then p_sh <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_sy = '1' then p_sy <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_cam = '1' then p_cam <= f_put(c_a, 5, 0); end if;
            if o_st = '1' then p_st <= f_put(c_a, 1, 0); end if;
            if o_pi = '1' then p_pi <= f_put(c_a, 13, 0); end if;
            if o_p0 = '1' then p_p0 <= f_put(c_a, 12, 0); end if;
            if o_hw = '1' then p_hw <= f_put(c_a, 10, 0); end if;
            if o_eg = '1' then p_eg <= f_put(c_a, 7, 0); end if;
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
            n_x_my <= w55;
            n_x_mc <= w57;
            n_x_ty <= w61;
            n_x_tc <= w65;
            n_x_wy <= w67;
            n_x_wc <= w69;
            if p_av(5) = '1' then p_pcn <= p_pcn + 1; else p_pcn <= (others => '0'); end if;
            p_psl <= p_pcn(2 downto 0);
            if p_av(6) = '1' or p_ax(6) = '0' then n_id <= q_p(to_integer(p_psl)); end if;
            n_id_d1 <= n_id;
            n_id_d2 <= n_id_d1;
            n_id_d3 <= n_id_d2;
            n_id_d4 <= n_id_d3;
            n_id_d5 <= n_id_d4;
            n_id_d6 <= n_id_d5;
            n_id_d7 <= n_id_d6;
            n_id_d8 <= n_id_d7;
            n_id_d9 <= n_id_d8;
            n_id_d10 <= n_id_d9;
            n_id_d11 <= n_id_d10;
            n_id_d12 <= n_id_d11;
            n_id_d13 <= n_id_d12;
            n_id_d14 <= n_id_d13;
            n_id_d15 <= n_id_d14;
            n_id_d16 <= n_id_d15;
            n_id_d17 <= n_id_d16;
            n_id_d18 <= n_id_d17;
            n_id_d19 <= n_id_d18;
            if k_xw_we(0) = '1' then r_xw(to_integer(k_xw_wa)) <= std_logic_vector(k_xw_wd); end if;
            q_xw <= unsigned(r_xw(to_integer(w71)));
            n_xw <= q_xw;
            n_xw_d1 <= n_xw;
            n_xw_d2 <= n_xw_d1;
            n_xw_d3 <= n_xw_d2;
            n_xw_d4 <= n_xw_d3;
            n_xw_d5 <= n_xw_d4;
            n_xw_d6 <= n_xw_d5;
            if p_ax(9) = '1' then n_xp <= n_xp + 1; else n_xp <= (0 => '0', others => '1'); end if;
            if k_rw_we(0) = '1' then r_rw(to_integer(k_rw_wa)) <= std_logic_vector(k_rw_wd); end if;
            q_rw <= unsigned(r_rw(to_integer(w73)));
            n_rw <= q_rw;
            n_rw_d1 <= n_rw;
            n_rw_d2 <= n_rw_d1;
            n_d <= w77;
            n_d1 <= w90;
            n_d2 <= w101;
            n_o_0 <= w108;
            n_o_1 <= w110;
            n_o_2 <= w112;
            n_o_2_d1 <= n_o_2;
            n_o_s35 <= w114;
            if p_ax(15) = '1' then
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
            n_o <= w117;
            n_of <= w124;
            n_of_d1 <= n_of;
            n_ed <= w136;
            n_ed_d1 <= n_ed;
            n_ed_d2 <= n_ed_d1;
            n_ed_d3 <= n_ed_d2;
            n_ed_d4 <= n_ed_d3;
            n_ed_d5 <= n_ed_d4;
            n_ed_d6 <= n_ed_d5;
            n_ed_d7 <= n_ed_d6;
            n_ed_d8 <= n_ed_d7;
            n_ed_d9 <= n_ed_d8;
            n_ed_d10 <= n_ed_d9;
            n_ed_d11 <= n_ed_d10;
            n_ed_d12 <= n_ed_d11;
            n_cn <= w137;
            n_om_0 <= w139;
            n_om_1 <= w141;
            n_xc_0 <= w142;
            n_om_2 <= w144;
            n_om_s43 <= w146;
            n_xi <= w147;
            n_om <= w150;
            n_pl <= w153;
            n_fo_d <= w161;
            n_fo_r <= w171;
            n_fo_r_d1 <= n_fo_r;
            n_rc <= w174;
            n_lye <= w179;
            n_lyo <= w180;
            n_lyf <= w185;
            n_lyf_d1 <= n_lyf;
            n_lyf_d2 <= n_lyf_d1;
            n_lyf_d3 <= n_lyf_d2;
            n_lc_t <= w192;
            n_lce <= w197;
            n_lco <= w198;
            n_lcf <= w203;
            n_lcf_d1 <= n_lcf;
            n_lcf_d2 <= n_lcf_d1;
            n_lcf_d3 <= n_lcf_d2;
            n_ln <= w210;
            n_ln_d1 <= n_ln;
            n_ln_d2 <= n_ln_d1;
            n_ln_d3 <= n_ln_d2;
            n_ln_d4 <= n_ln_d3;
            n_ln_d5 <= n_ln_d4;
            n_ln_d6 <= n_ln_d5;
            n_ln_d7 <= n_ln_d6;
            n_lyq0 <= unsigned(q_l0);
            n_lyq0_d1 <= n_lyq0;
            n_lyq0_d2 <= n_lyq0_d1;
            n_lyq0_d3 <= n_lyq0_d2;
            n_lyq1 <= unsigned(q_l1);
            if p_ax(26) = '1' then
                n_xox <= n_xox + 1;
            else
                n_xox <= to_unsigned(2, 2);
            end if;
            if p_ax(26) = '1' then
                n_xoxx <= n_xoxx + 1;
            else
                n_xoxx <= to_unsigned(2, 2);
            end if;
            n_no <= w211;
            n_no_d1 <= n_no;
            n_no_d2 <= n_no_d1;
            n_no_d3 <= n_no_d2;
            n_ly_d <= w212;
            if w213(0) = '1' then n_lc0 <= unsigned(q_k0(7 downto 0)); elsif w213(0) = '0' then n_lc0 <= unsigned(q_k0(15 downto 8)); end if;
            n_lc0_d1 <= n_lc0;
            n_lc0_d2 <= n_lc0_d1;
            n_lc0_d3 <= n_lc0_d2;
            if w214(0) = '1' then n_lc1 <= unsigned(q_k1(7 downto 0)); elsif w214(0) = '0' then n_lc1 <= unsigned(q_k1(15 downto 8)); end if;
            if k_gw_we(0) = '1' then r_gw(to_integer(k_gw_wa)) <= std_logic_vector(k_gw_wd); end if;
            q_gw <= unsigned(r_gw(to_integer(w216)));
            n_gw <= q_gw;
            n_gw_d1 <= n_gw;
            n_ly_m_0 <= w218;
            n_ly_m_1 <= w220;
            n_lc_d <= w221;
            n_ly_m <= w224;
            n_lc_m_0 <= w226;
            n_lc_m_1 <= w228;
            n_ge_0 <= w230;
            n_tb <= w232;
            n_ly <= w234;
            n_ly_d1 <= n_ly;
            n_ly_d2 <= n_ly_d1;
            n_lc_m <= w237;
            n_gd <= w240;
            n_tn <= w247;
            n_tn_d1 <= n_tn;
            n_lc <= w249;
            n_gn <= w251;
            n_gy <= w258;
            n_tt_0 <= w260;
            n_tt_1 <= w262;
            n_cg_0 <= w265;
            n_cg_1 <= w267;
            n_yg_0 <= w270;
            n_yg_1 <= w272;
            n_tt <= w275;
            n_cg <= w278;
            n_yg <= w281;
            n_lh <= w283;
            n_co <= w286;
            n_co_d1 <= n_co;
            n_co_d2 <= n_co_d1;
            n_co_d3 <= n_co_d2;
            n_co_d4 <= n_co_d3;
            n_yo <= w291;
            n_yo_d1 <= n_yo;
            n_yo_d2 <= n_yo_d1;
            n_z_a <= w292;
            n_z_ca <= w293;
            n_z_s <= w295;
            n_z_c <= w298;
            n_z_c_d1 <= n_z_c;
            n_z_c_d2 <= n_z_c_d1;
            n_z_3 <= w300;
            n_z_0 <= w301;
            if p_ax(39) = '1' then
                n_xoxxx <= n_xoxxx + 1;
            else
                n_xoxxx <= to_unsigned(2, 2);
            end if;
            n_oy <= w311;
            n_ou <= w321;
            n_ov <= w330;
        end if;
    end process;

    data_out.y       <= std_logic_vector(n_oy);
    data_out.u       <= std_logic_vector(n_ou);
    data_out.v       <= std_logic_vector(n_ov);
    data_out.avid    <= p_av(C_T);
    data_out.field_n <= s_syo(2);
    data_out.vsync_n <= s_syo(1);
    data_out.hsync_n <= s_syo(0);

end architecture wringer;
