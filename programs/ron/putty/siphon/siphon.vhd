-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Siphon
-- Author:              czartroniks
--
-- The picture pours out of one point of the screen and disappears into another. Between the two it is bent along the lines of force of a magnet: copy
-- follows copy, tiny at the source, large in the open, tiny again at the drain. The source shines, the drain is black.
--
-- Engine:
--   picture  stored whole at 128 x 128 points (4 bits, sharpened, dithered; colour 64 x 32), read anywhere, straight lines in between
--   bending  how far along: the logarithm of (distance to the one point) / (distance to the other). Which line of force: the angle under which the two are
--            seen. The squares are running sums along the line; two logarithm units, each shared by two numbers on even and odd pixels, one arc tangent table
--   copies   a frame round each, a colour for each, every other one negative
--
-- Latency: 56 clocks in every mode. processing_delay_clks = 56.
--
-- Controls:
--   registers_in(0)     K1  Copies        how many copies fit round a point: one to four
--   registers_in(1)     K2  Flow          how fast the picture pours
--   registers_in(2)     K3  Spiral        the lines of force wind up into spirals
--   registers_in(3)     K4  Colour Drift  every copy in its own colour; how strong, and which
--   registers_in(4)     K5  Frames        the frame round every copy, none to very thick
--   registers_in(5)     K6  Camera        strength of the camera over the printed test sheet
--   registers_in(6)(0)  S7  Direction     Onwards / Other Way: the light point gives and the dark one takes, or the other way round
--   registers_in(6)(1)  S8  Points        Stand Still / Circle: the two points go round each other
--   registers_in(6)(2)  S9  Frame Colour  White / Black: the colour of the frames
--   registers_in(6)(3)  S10 Copies        All Alike / Negative: every other copy is a negative
--   registers_in(6)(4)  S11 Source        Video / Osc: the test sheet alone
--   registers_in(7)     P12 Pull          from the straight picture to two whirlpools close together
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

architecture siphon of program_top is

    constant C_PROCESSING_DELAY_CLKS : natural := 56;
    constant C_T  : natural := 52;    -- the pipeline's last clock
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
    --| XS = [-30768, -30768, -30792, -23136, -23136, -23136, -23136]
    --| US = [16384, 16384, 24576, 32767, 32767, 32767, 32767]
    --| QC = [28890, 28890, 28935, 16335, 16335, 16335, 16335]
    --| xs = XS[i]
    --| uk = US[i]
    --| qc = QC[i]
    --| g3 = g3 + ((k3 - g3) >> 2)
    --| g4 = g4 + ((k4 - g4) >> 2)
    --| g5 = g5 + ((k5 - g5) >> 2)
    --| g12 = g12 + ((p12 - g12) >> 2)
    --| if abs(k1 - h1) >= 160:
    --|     h1 = k1
    --| # where the two points stand (a8 = 8 x their distance from the middle) and how many copies go round one (s = 8192 a copy)
    --| s = (((h1 * 0.998) >> 13) << 13) + 8191
    --| if g12 >= 13107:
    --|     z = (g12 - 7209) * 1.28205
    --|     a8 = 8480 - ((z * z) * (24576 - (z >> 1))) * 0.79102
    --| else:
    --|     w = g12 * 2.5
    --|     a8 = 21120 - w * 0.4126
    --|     z = a8 * 1.48927
    --|     s = z + (s - z) * (w * w)
    --| cv = (s >> 7) + 1
    --| # along the lines of force: points an octave; the spiral; the flow, 1/512 point a field
    --| q = s * 0.12410
    --| kt = g3 * 0.00434
    --| r = ((k2 * k2) * 0.03322 + 40) * fs
    --| wd = ((g5 * g5) * 0.00272 + 6) << 3
    --| wu = wd * 0.13333
    --| wv = wd * 0.23704
    --| if tc >= 3:
    --|     q = q * 1.33333
    --|     kt = g3 * 0.003255
    --|     r = r * 1.33333
    --|     wu = wd * 0.17778
    --| if g5 < 328:
    --|     wu = 0
    --|     wv = 0
    --| cu = q >> 5
    --| fr = fr + r
    --| q = fr >> 3
    --| fr = fr - (q << 3)
    --| if s7 < 0:
    --|     q = 0 - q
    --| fl2 = raw(fl2 + q)
    --| fl = fl2
    --| # a colour for every copy
    --| hb = g4 * 0.00703 + 5
    --| q = 0
    --| if g4 >= 328:
    --|     q = g4 * 0.000293 + 6
    --| a4 = q
    --| # the light round the source and the dark round the drain
    --| lc = a8 * 0.2752 + 4326 - (a8 * a8) * 0.4456
    --| # the points go round each other, or back to their places
    --| if s8 < 0:
    --|     ph = raw(ph + fs * 0.00407)
    --| else:
    --|     ph = ph - (ph >> 3)
    --| q = (a8 * a8) << 2
    --| if a8 < 16384:
    --|     q = (a8 << 1) * (a8 << 1)
    --| a2 = q
    --| z = a8
    --| co = 0 - 1
    --| if a8 < 8190:
    --|     z = a8 << 2
    --|     uk = uk >> 2
    --|     co = 0
    --| ac = z * sin(raw(ph + 16384))
    --| an = z * sin(ph)
    --| p_s = ac * uk
    --| r_s = 0 - an * uk
    --| ax = ac * xs
    --| bx = an * xs
    --| y = (lp >> 3) - 17280
    --| dy = lp >> 2
    --| while True:
    --|     t1 = an * y
    --|     t3 = ac * y
    --|     yy = y * y
    --|     sqv = y * y + x0 + srt
    --|     wait()
    --|     q_0 = yy + qc
    --|     if co < 0:
    --|         p_0 = t1 + t1 + t1 + t1 + ax + ax + ax + ax
    --|         r_0 = t3 + t3 + t3 + t3 - bx - bx - bx - bx
    --|     else:
    --|         p_0 = t1 + ax
    --|         r_0 = t3 - bx
    --|     sy = y
    --|     sh = y + sht
    --|     sq = sqv
    --|     y = y + dy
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
        x"080D", x"82DF", x"8803", x"06F8", x"82E7", x"06F0", x"82EF", x"01B6",  -- 000
        x"880A", x"080C", x"D010", x"0805", x"41B7", x"11B8", x"41B9", x"880A",  -- 008
        x"0807", x"41BA", x"82F7", x"02FF", x"32F7", x"82FF", x"0807", x"41BB",  -- 016
        x"82F7", x"0191", x"32F7", x"8191", x"02DF", x"8803", x"06E8", x"8192",  -- 024
        x"06E0", x"8193", x"06D8", x"8194", x"0802", x"3195", x"41BC", x"1195",  -- 032
        x"8195", x"0803", x"3196", x"41BC", x"1196", x"8196", x"0804", x"3197",  -- 040
        x"41BC", x"1197", x"8197", x"0806", x"3198", x"41BC", x"1198", x"8198",  -- 048
        x"0800", x"3199", x"E03E", x"82F7", x"01B6", x"32F7", x"31BD", x"D042",  -- 056
        x"0800", x"8199", x"0199", x"41BE", x"41BF", x"1810", x"1810", x"1810",  -- 064
        x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810", x"1810",  -- 072
        x"1810", x"1810", x"11C0", x"819A", x"0198", x"31C1", x"D06B", x"0198",  -- 080
        x"31C2", x"82F7", x"41C3", x"12F7", x"819B", x"41B7", x"82F7", x"01C4",  -- 088
        x"32F7", x"819C", x"019B", x"419B", x"419C", x"41C5", x"819D", x"01C6",  -- 096
        x"319D", x"819E", x"C080", x"0198", x"41BC", x"1198", x"1810", x"819F",  -- 104
        x"41C7", x"82F7", x"01C8", x"32F7", x"819E", x"41C9", x"119E", x"819B",  -- 112
        x"019F", x"419F", x"82F7", x"019A", x"319B", x"42F7", x"119B", x"819A",  -- 120
        x"019A", x"41CA", x"11CB", x"8818", x"019A", x"41CC", x"81A0", x"0195",  -- 128
        x"41CD", x"8824", x"0801", x"4801", x"41CE", x"11CF", x"4807", x"81A1",  -- 136
        x"0197", x"4197", x"41D0", x"11D1", x"1810", x"1810", x"1810", x"81A2",  -- 144
        x"41D2", x"8844", x"01A2", x"41D3", x"8882", x"080D", x"31D4", x"D0AE",  -- 152
        x"01A0", x"41D5", x"11A0", x"81A0", x"0195", x"41D6", x"8824", x"01A1",  -- 160
        x"41D5", x"11A1", x"81A1", x"01A2", x"41D7", x"8844", x"0197", x"31D8",  -- 168
        x"E0B4", x"01B6", x"8844", x"8882", x"01A0", x"41D9", x"8841", x"01A3",  -- 176
        x"11A1", x"81A3", x"41DA", x"81A0", x"1810", x"1810", x"1810", x"82F7",  -- 184
        x"01A3", x"32F7", x"81A3", x"0808", x"E0C8", x"01B6", x"31A0", x"81A0",  -- 192
        x"01A4", x"11A0", x"82F7", x"02F7", x"81A4", x"8842", x"0196", x"41DB",  -- 200
        x"11DC", x"8881", x"01B6", x"81A0", x"0196", x"31D8", x"D0DB", x"0196",  -- 208
        x"41DD", x"11D1", x"81A0", x"01A0", x"8828", x"019E", x"419E", x"41DE",  -- 216
        x"82F7", x"019E", x"41DF", x"11E0", x"32F7", x"8901", x"0809", x"E0EF",  -- 224
        x"0807", x"41E1", x"11A5", x"82F7", x"02F7", x"81A5", x"C0F5", x"01A5",  -- 232
        x"41DA", x"82F7", x"01A5", x"32F7", x"81A5", x"019E", x"419E", x"1810",  -- 240
        x"1810", x"81A0", x"019E", x"31B7", x"E101", x"019E", x"1810", x"4810",  -- 248
        x"81A0", x"01A0", x"8811", x"019E", x"819B", x"01E2", x"81A6", x"019E",  -- 256
        x"31E3", x"E113", x"019E", x"1810", x"1810", x"819B", x"0193", x"41BC",  -- 264
        x"8193", x"01B6", x"81A6", x"01A5", x"11B7", x"82F7", x"02F7", x"81A7",  -- 272
        x"01E4", x"8190", x"C172", x"419B", x"81A8", x"01A5", x"81A7", x"01E5",  -- 280
        x"8190", x"C172", x"419B", x"81A9", x"01A8", x"4193", x"8821", x"01A9",  -- 288
        x"4193", x"82F7", x"01B6", x"32F7", x"8822", x"01A8", x"4192", x"81AA",  -- 296
        x"01A9", x"4192", x"81AB", x"02E7", x"41DA", x"31E6", x"81AC", x"02E7",  -- 304
        x"41BC", x"81AD", x"01A9", x"41AC", x"81AE", x"01A8", x"41AC", x"81AF",  -- 312
        x"01AC", x"41AC", x"81B0", x"01AC", x"41AC", x"12EF", x"1191", x"81B1",  -- 320
        x"A000", x"01B0", x"1194", x"880C", x"01A6", x"E161", x"01AE", x"11AE",  -- 328
        x"11AE", x"11AE", x"11AA", x"11AA", x"11AA", x"11AA", x"8812", x"01AF",  -- 336
        x"11AF", x"11AF", x"11AF", x"31AB", x"31AB", x"31AB", x"31AB", x"8814",  -- 344
        x"C167", x"01AE", x"11AA", x"8812", x"01AF", x"31AB", x"8814", x"01AC",  -- 352
        x"8806", x"12FF", x"8805", x"01B1", x"8809", x"01AC", x"11AD", x"81AC",  -- 360
        x"C13A", x"C171", x"01A7", x"31B7", x"D179", x"01E7", x"31A7", x"81A7",  -- 368
        x"C17F", x"01A7", x"31E8", x"E17F", x"01E9", x"31A7", x"81A7", x"01A7",  -- 376
        x"11A7", x"81A7", x"41A7", x"81B2", x"41EA", x"81B3", x"01EB", x"31B3",  -- 384
        x"41B2", x"81B4", x"01EC", x"31B4", x"81B5", x"01A7", x"41B5", x"1810",  -- 392
        x"C172", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 400
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 408
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 416
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 424
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"4000",  -- 432
        x"0190", x"0020", x"0200", x"0040", x"2000", x"00A0", x"7FBE", x"0004",  -- 440
        x"1FFF", x"3333", x"1C29", x"241A", x"6000", x"6540", x"2120", x"34D0",  -- 448
        x"5280", x"3EA0", x"0100", x"0001", x"0FE3", x"008E", x"0441", x"0028",  -- 456
        x"0059", x"0006", x"1111", x"1E57", x"0003", x"2AAB", x"006B", x"16C1",  -- 464
        x"0148", x"0400", x"1000", x"00E6", x"0005", x"000A", x"3909", x"233A",  -- 472
        x"10E6", x"0085", x"FFFF", x"1FFE", x"C11B", x"C122", x"4380", x"7FFF",  -- 480
        x"C000", x"8000", x"04A7", x"292B", x"647C", x"0000", x"0000", x"0000",  -- 488
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 496
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 504
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 512
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 520
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 528
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 536
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 544
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 552
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 560
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 568
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 576
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 584
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 592
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 600
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 608
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 616
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 624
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
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 712
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",  -- 720
        x"70DA", x"70DA", x"7107", x"3FCF", x"3FCF", x"3FCF", x"3FCF", x"0000",  -- 728
        x"4000", x"4000", x"6000", x"7FFF", x"7FFF", x"7FFF", x"7FFF", x"0000",  -- 736
        x"87D0", x"87D0", x"87B8", x"A5A0", x"A5A0", x"A5A0", x"A5A0", x"0000",  -- 744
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

    signal s_sw, s_ng, s_bk : unsigned(0 downto 0) := "0";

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
    signal o_a2 : std_logic;
    signal o_q_0 : std_logic;
    signal o_p_0 : std_logic;
    signal o_p_s : std_logic;
    signal o_r_0 : std_logic;
    signal o_r_s : std_logic;
    signal o_cu : std_logic;
    signal o_cv : std_logic;
    signal o_kt : std_logic;
    signal o_fl : std_logic;
    signal o_hb : std_logic;
    signal o_a4 : std_logic;
    signal o_wu : std_logic;
    signal o_wv : std_logic;
    signal o_lc : std_logic;

    -- the pixel pipeline
    signal p_sh : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_sy : unsigned(10 downto 0) := to_unsigned(0, 11);
    signal p_cam : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_a2 : unsigned(15 downto 0) := to_unsigned(0, 16);
    signal p_cu : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_cv : unsigned(8 downto 0) := to_unsigned(0, 9);
    signal p_kt : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_fl : unsigned(13 downto 0) := to_unsigned(0, 14);
    signal p_hb : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_a4 : unsigned(4 downto 0) := to_unsigned(0, 5);
    signal p_wu : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_wv : unsigned(7 downto 0) := to_unsigned(0, 8);
    signal p_lc : unsigned(12 downto 0) := to_unsigned(0, 13);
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
    signal n_q : unsigned(21 downto 0) := (others => '0');
    signal r_q0 : unsigned(21 downto 0) := (others => '0');
    signal n_q_d : unsigned(13 downto 0) := (others => '0');
    signal n_r : unsigned(24 downto 0) := (others => '0');
    signal r_r, r_r0 : unsigned(24 downto 0) := (others => '0');
    signal n_x_my : unsigned(12 downto 0) := (others => '0');
    signal w55 : unsigned(3 downto 0);
    signal w56 : unsigned(12 downto 0);
    signal n_x_mc : unsigned(12 downto 0) := (others => '0');
    signal w57 : unsigned(3 downto 0);
    signal w58 : unsigned(12 downto 0);
    signal n_p : unsigned(24 downto 0) := (others => '0');
    signal r_p, r_p0 : unsigned(24 downto 0) := (others => '0');
    signal n_rr : unsigned(20 downto 0) := (others => '0');
    signal w59 : unsigned(20 downto 0);
    signal n_rr_d1 : unsigned(20 downto 0) := (others => '0');
    signal n_rr_d2 : unsigned(20 downto 0) := (others => '0');
    signal n_rr_d3 : unsigned(20 downto 0) := (others => '0');
    signal n_rr_d4 : unsigned(20 downto 0) := (others => '0');
    signal n_rr_d5 : unsigned(20 downto 0) := (others => '0');
    signal n_rr_d6 : unsigned(20 downto 0) := (others => '0');
    signal n_rr_d7 : unsigned(20 downto 0) := (others => '0');
    signal n_rr_d8 : unsigned(20 downto 0) := (others => '0');
    signal n_rr_d9 : unsigned(20 downto 0) := (others => '0');
    signal n_rr_d10 : unsigned(20 downto 0) := (others => '0');
    signal n_rr_d11 : unsigned(20 downto 0) := (others => '0');
    signal n_rr_d12 : unsigned(20 downto 0) := (others => '0');
    signal n_rr_d13 : unsigned(20 downto 0) := (others => '0');
    signal n_rr_d14 : unsigned(20 downto 0) := (others => '0');
    signal n_rr_d15 : unsigned(20 downto 0) := (others => '0');
    signal n_qa : unsigned(20 downto 0) := (others => '0');
    signal w60 : unsigned(17 downto 0);
    signal w61 : unsigned(19 downto 0);
    signal w62 : unsigned(20 downto 0);
    signal n_xox : unsigned(1 downto 0) := (others => '0');
    signal n_nt : unsigned(20 downto 0) := (others => '0');
    signal w63 : unsigned(19 downto 0);
    signal w64 : unsigned(20 downto 0);
    signal n_nt_d1 : unsigned(20 downto 0) := (others => '0');
    signal n_nt_d2 : unsigned(20 downto 0) := (others => '0');
    signal n_nt_d3 : unsigned(20 downto 0) := (others => '0');
    signal n_nt_d4 : unsigned(20 downto 0) := (others => '0');
    signal n_nt_d5 : unsigned(20 downto 0) := (others => '0');
    signal n_nt_d6 : unsigned(20 downto 0) := (others => '0');
    signal n_nt_d7 : unsigned(20 downto 0) := (others => '0');
    signal n_nt_d8 : unsigned(20 downto 0) := (others => '0');
    signal n_nt_d9 : unsigned(20 downto 0) := (others => '0');
    signal n_nt_d10 : unsigned(20 downto 0) := (others => '0');
    signal n_nt_d11 : unsigned(20 downto 0) := (others => '0');
    signal n_nt_d12 : unsigned(20 downto 0) := (others => '0');
    signal n_nt_d13 : unsigned(20 downto 0) := (others => '0');
    signal n_nt_d14 : unsigned(20 downto 0) := (others => '0');
    signal n_nt_d15 : unsigned(20 downto 0) := (others => '0');
    signal n_xoxx : unsigned(1 downto 0) := (others => '0');
    signal n_x_ty : unsigned(8 downto 0) := (others => '0');
    signal w65 : unsigned(12 downto 0);
    signal w66 : unsigned(0 downto 0);
    signal w67 : unsigned(12 downto 0);
    signal w68 : unsigned(8 downto 0);
    signal n_x_tc : unsigned(8 downto 0) := (others => '0');
    signal w69 : unsigned(12 downto 0);
    signal w70 : unsigned(0 downto 0);
    signal w71 : unsigned(12 downto 0);
    signal w72 : unsigned(8 downto 0);
    signal n_na : unsigned(22 downto 0) := (others => '0');
    signal w73 : unsigned(20 downto 0);
    signal w74 : unsigned(0 downto 0);
    signal w75 : unsigned(20 downto 0);
    signal w76 : unsigned(23 downto 0);
    signal w77 : unsigned(22 downto 0);
    signal n_nc : unsigned(19 downto 0) := (others => '0');
    signal w78 : unsigned(0 downto 0);
    signal w79 : unsigned(20 downto 0);
    signal w80 : unsigned(19 downto 0);
    signal w81 : unsigned(0 downto 0);
    signal w82 : unsigned(0 downto 0);
    signal w83 : unsigned(20 downto 0);
    signal w84 : unsigned(19 downto 0);
    signal w85 : unsigned(19 downto 0);
    signal n_x_wy : unsigned(7 downto 0) := (others => '0');
    signal w86 : unsigned(9 downto 0);
    signal w87 : unsigned(7 downto 0);
    signal n_x_wc : unsigned(7 downto 0) := (others => '0');
    signal w88 : unsigned(8 downto 0);
    signal w89 : unsigned(7 downto 0);
    signal n_nb : unsigned(20 downto 0) := (others => '0');
    signal w90 : unsigned(0 downto 0);
    signal w91 : unsigned(0 downto 0);
    signal w92 : unsigned(22 downto 0);
    signal w93 : unsigned(20 downto 0);
    signal n_lb_x1 : unsigned(17 downto 0) := (others => '0');
    signal w94 : unsigned(3 downto 0);
    signal w95 : unsigned(15 downto 0);
    signal w96 : unsigned(19 downto 0);
    signal w97 : unsigned(15 downto 0);
    signal w98 : unsigned(0 downto 0);
    signal w99 : unsigned(0 downto 0);
    signal w100 : unsigned(19 downto 0);
    signal w101 : unsigned(11 downto 0);
    signal w102 : unsigned(7 downto 0);
    signal w103 : unsigned(19 downto 0);
    signal w104 : unsigned(7 downto 0);
    signal w105 : unsigned(0 downto 0);
    signal w106 : unsigned(0 downto 0);
    signal w107 : unsigned(19 downto 0);
    signal w108 : unsigned(17 downto 0);
    signal n_lb_s1 : unsigned(1 downto 0) := (others => '0');
    signal w109 : unsigned(1 downto 0);
    signal n_lb_s1_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_lb_s1_d2 : unsigned(1 downto 0) := (others => '0');
    signal n_la_x1 : unsigned(17 downto 0) := (others => '0');
    signal w110 : unsigned(4 downto 0);
    signal w111 : unsigned(15 downto 0);
    signal w112 : unsigned(20 downto 0);
    signal w113 : unsigned(15 downto 0);
    signal w114 : unsigned(0 downto 0);
    signal w115 : unsigned(0 downto 0);
    signal w116 : unsigned(20 downto 0);
    signal w117 : unsigned(12 downto 0);
    signal w118 : unsigned(7 downto 0);
    signal w119 : unsigned(20 downto 0);
    signal w120 : unsigned(7 downto 0);
    signal w121 : unsigned(0 downto 0);
    signal w122 : unsigned(0 downto 0);
    signal w123 : unsigned(20 downto 0);
    signal w124 : unsigned(17 downto 0);
    signal n_la_s1 : unsigned(1 downto 0) := (others => '0');
    signal w125 : unsigned(1 downto 0);
    signal n_la_s1_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_la_s1_d2 : unsigned(1 downto 0) := (others => '0');
    signal n_lb_x3 : unsigned(11 downto 0) := (others => '0');
    signal w126 : unsigned(13 downto 0);
    signal w127 : unsigned(3 downto 0);
    signal w128 : unsigned(17 downto 0);
    signal w129 : unsigned(3 downto 0);
    signal w130 : unsigned(0 downto 0);
    signal w131 : unsigned(0 downto 0);
    signal w132 : unsigned(17 downto 0);
    signal w133 : unsigned(13 downto 0);
    signal w134 : unsigned(11 downto 0);
    signal w135 : unsigned(1 downto 0);
    signal w136 : unsigned(13 downto 0);
    signal w137 : unsigned(1 downto 0);
    signal w138 : unsigned(0 downto 0);
    signal w139 : unsigned(0 downto 0);
    signal w140 : unsigned(13 downto 0);
    signal w141 : unsigned(11 downto 0);
    signal n_lb_s3 : unsigned(1 downto 0) := (others => '0');
    signal w142 : unsigned(1 downto 0);
    signal n_lb_s3_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_la_x3 : unsigned(11 downto 0) := (others => '0');
    signal w143 : unsigned(13 downto 0);
    signal w144 : unsigned(3 downto 0);
    signal w145 : unsigned(17 downto 0);
    signal w146 : unsigned(3 downto 0);
    signal w147 : unsigned(0 downto 0);
    signal w148 : unsigned(0 downto 0);
    signal w149 : unsigned(17 downto 0);
    signal w150 : unsigned(13 downto 0);
    signal w151 : unsigned(11 downto 0);
    signal w152 : unsigned(1 downto 0);
    signal w153 : unsigned(13 downto 0);
    signal w154 : unsigned(1 downto 0);
    signal w155 : unsigned(0 downto 0);
    signal w156 : unsigned(0 downto 0);
    signal w157 : unsigned(13 downto 0);
    signal w158 : unsigned(11 downto 0);
    signal n_la_s3 : unsigned(1 downto 0) := (others => '0');
    signal w159 : unsigned(1 downto 0);
    signal n_la_s3_d1 : unsigned(1 downto 0) := (others => '0');
    signal n_lb_x4 : unsigned(10 downto 0) := (others => '0');
    signal w160 : unsigned(10 downto 0);
    signal w161 : unsigned(0 downto 0);
    signal w162 : unsigned(11 downto 0);
    signal w163 : unsigned(0 downto 0);
    signal w164 : unsigned(0 downto 0);
    signal w165 : unsigned(0 downto 0);
    signal w166 : unsigned(11 downto 0);
    signal w167 : unsigned(10 downto 0);
    signal n_lb_s4 : unsigned(0 downto 0) := (others => '0');
    signal w168 : unsigned(0 downto 0);
    signal n_la_x4 : unsigned(10 downto 0) := (others => '0');
    signal w169 : unsigned(10 downto 0);
    signal w170 : unsigned(0 downto 0);
    signal w171 : unsigned(11 downto 0);
    signal w172 : unsigned(0 downto 0);
    signal w173 : unsigned(0 downto 0);
    signal w174 : unsigned(0 downto 0);
    signal w175 : unsigned(11 downto 0);
    signal w176 : unsigned(10 downto 0);
    signal n_la_s4 : unsigned(0 downto 0) := (others => '0');
    signal w177 : unsigned(0 downto 0);
    signal n_lb_k : unsigned(6 downto 0) := (others => '0');
    signal w178 : unsigned(9 downto 0);
    signal w179 : unsigned(5 downto 0);
    signal w180 : unsigned(6 downto 0);
    signal n_lb_c : unsigned(2 downto 0) := (others => '0');
    signal w181 : unsigned(2 downto 0);
    signal w182 : unsigned(2 downto 0);
    signal w183 : unsigned(5 downto 0);
    signal w184 : unsigned(2 downto 0);
    signal n_lb_v : unsigned(14 downto 0) := (others => '0');
    signal w185 : unsigned(4 downto 0);
    signal w186 : unsigned(4 downto 0);
    signal w187 : unsigned(14 downto 0);
    signal n_lb_v_d1 : unsigned(14 downto 0) := (others => '0');
    signal n_la_k : unsigned(6 downto 0) := (others => '0');
    signal w188 : unsigned(9 downto 0);
    signal w189 : unsigned(5 downto 0);
    signal w190 : unsigned(6 downto 0);
    signal n_la_c : unsigned(2 downto 0) := (others => '0');
    signal w191 : unsigned(2 downto 0);
    signal w192 : unsigned(2 downto 0);
    signal w193 : unsigned(5 downto 0);
    signal w194 : unsigned(2 downto 0);
    signal n_la_v : unsigned(14 downto 0) := (others => '0');
    signal w195 : unsigned(4 downto 0);
    signal w196 : unsigned(4 downto 0);
    signal w197 : unsigned(14 downto 0);
    signal n_la_v_d1 : unsigned(14 downto 0) := (others => '0');
    signal n_lb_kc : unsigned(7 downto 0) := (others => '0');
    signal w198 : unsigned(7 downto 0);
    signal n_la_kc : unsigned(7 downto 0) := (others => '0');
    signal w199 : unsigned(7 downto 0);
    signal n_lb : unsigned(14 downto 0) := (others => '0');
    signal w200 : unsigned(16 downto 0);
    signal w201 : unsigned(14 downto 0);
    signal n_lb_d1 : unsigned(14 downto 0) := (others => '0');
    signal n_la : unsigned(14 downto 0) := (others => '0');
    signal w202 : unsigned(16 downto 0);
    signal w203 : unsigned(14 downto 0);
    signal n_la_d1 : unsigned(14 downto 0) := (others => '0');
    signal n_la_d2 : unsigned(14 downto 0) := (others => '0');
    signal n_la_d3 : unsigned(14 downto 0) := (others => '0');
    signal n_la_d4 : unsigned(14 downto 0) := (others => '0');
    signal n_la_d5 : unsigned(14 downto 0) := (others => '0');
    signal n_la_d6 : unsigned(14 downto 0) := (others => '0');
    signal n_xoxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_dt_d : unsigned(15 downto 0) := (others => '0');
    signal w204 : unsigned(15 downto 0);
    signal n_dt : unsigned(15 downto 0) := (others => '0');
    signal w205 : unsigned(0 downto 0);
    signal w206 : unsigned(15 downto 0);
    signal n_dt_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_dt_d2 : unsigned(15 downto 0) := (others => '0');
    signal n_dt_d3 : unsigned(15 downto 0) := (others => '0');
    signal n_dt_d4 : unsigned(15 downto 0) := (others => '0');
    signal n_dt_d5 : unsigned(15 downto 0) := (others => '0');
    signal n_an_m : unsigned(12 downto 0) := (others => '0');
    signal w207 : unsigned(0 downto 0);
    signal w208 : unsigned(0 downto 0);
    signal w209 : unsigned(15 downto 0);
    signal w210 : unsigned(14 downto 0);
    signal w211 : unsigned(1 downto 0);
    signal w212 : unsigned(0 downto 0);
    signal w213 : unsigned(12 downto 0);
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
    signal w214 : unsigned(7 downto 0);
    signal n_an_r_d1 : unsigned(15 downto 0) := (others => '0');
    signal n_an_i : unsigned(9 downto 0) := (others => '0');
    signal w215 : unsigned(4 downto 0);
    signal w216 : unsigned(4 downto 0);
    signal w217 : unsigned(9 downto 0);
    signal n_xoxxx : unsigned(1 downto 0) := (others => '0');
    signal n_du_d : unsigned(15 downto 0) := (others => '0');
    signal w218 : unsigned(15 downto 0);
    signal n_an_q : unsigned(11 downto 0) := (others => '0');
    signal w219 : unsigned(10 downto 0);
    signal w220 : unsigned(4 downto 0);
    signal w221 : unsigned(11 downto 0);
    signal n_du : unsigned(15 downto 0) := (others => '0');
    signal w222 : unsigned(0 downto 0);
    signal w223 : unsigned(15 downto 0);
    signal n_an_t : unsigned(12 downto 0) := (others => '0');
    signal w224 : unsigned(12 downto 0);
    signal w225 : unsigned(0 downto 0);
    signal w226 : unsigned(0 downto 0);
    signal w227 : unsigned(0 downto 0);
    signal w228 : unsigned(0 downto 0);
    signal w229 : unsigned(10 downto 0);
    signal w230 : unsigned(13 downto 0);
    signal w231 : unsigned(11 downto 0);
    signal w232 : unsigned(0 downto 0);
    signal w233 : unsigned(12 downto 0);
    signal n_gx : unsigned(13 downto 0) := (others => '0');
    signal w234 : unsigned(12 downto 0);
    signal w235 : unsigned(13 downto 0);
    signal n_an : unsigned(13 downto 0) := (others => '0');
    signal w236 : unsigned(13 downto 0);
    signal w237 : unsigned(0 downto 0);
    signal w238 : unsigned(13 downto 0);
    signal w239 : unsigned(0 downto 0);
    signal w240 : unsigned(0 downto 0);
    signal w241 : unsigned(12 downto 0);
    signal w242 : unsigned(13 downto 0);
    signal w243 : unsigned(0 downto 0);
    signal w244 : unsigned(13 downto 0);
    signal n_u0_0 : unsigned(19 downto 0) := (others => '0');
    signal w245 : unsigned(3 downto 0);
    signal w246 : unsigned(19 downto 0);
    signal n_u0_1 : unsigned(19 downto 0) := (others => '0');
    signal w247 : unsigned(3 downto 0);
    signal w248 : unsigned(19 downto 0);
    signal n_gi : unsigned(5 downto 0) := (others => '0');
    signal w249 : unsigned(8 downto 0);
    signal w250 : unsigned(0 downto 0);
    signal w251 : unsigned(5 downto 0);
    signal n_u0 : unsigned(15 downto 0) := (others => '0');
    signal w252 : unsigned(23 downto 0);
    signal w253 : unsigned(23 downto 0);
    signal w254 : unsigned(15 downto 0);
    signal n_v0_0 : unsigned(17 downto 0) := (others => '0');
    signal w255 : unsigned(3 downto 0);
    signal w256 : unsigned(17 downto 0);
    signal n_v0_1 : unsigned(17 downto 0) := (others => '0');
    signal w257 : unsigned(3 downto 0);
    signal w258 : unsigned(17 downto 0);
    signal n_v0_2 : unsigned(13 downto 0) := (others => '0');
    signal w259 : unsigned(0 downto 0);
    signal w260 : unsigned(13 downto 0);
    signal n_v0_2_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_ge : unsigned(4 downto 0) := (others => '0');
    signal w261 : unsigned(4 downto 0);
    signal n_ge_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_ge_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_ge_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_ge_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_ge_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_ge_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_ge_d7 : unsigned(4 downto 0) := (others => '0');
    signal n_ge_d8 : unsigned(4 downto 0) := (others => '0');
    signal n_ge_d9 : unsigned(4 downto 0) := (others => '0');
    signal n_ge_d10 : unsigned(4 downto 0) := (others => '0');
    signal n_ge_d11 : unsigned(4 downto 0) := (others => '0');
    signal n_ge_d12 : unsigned(4 downto 0) := (others => '0');
    signal n_ge_d13 : unsigned(4 downto 0) := (others => '0');
    signal n_ge_d14 : unsigned(4 downto 0) := (others => '0');
    signal n_ge_d15 : unsigned(4 downto 0) := (others => '0');
    signal n_ge_d16 : unsigned(4 downto 0) := (others => '0');
    signal n_ge_d17 : unsigned(4 downto 0) := (others => '0');
    signal n_ge_d18 : unsigned(4 downto 0) := (others => '0');
    signal n_v0_s71 : unsigned(21 downto 0) := (others => '0');
    signal w262 : unsigned(21 downto 0);
    signal w263 : unsigned(21 downto 0);
    signal n_tw_0 : unsigned(16 downto 0) := (others => '0');
    signal w264 : unsigned(14 downto 0);
    signal w265 : unsigned(12 downto 0);
    signal w266 : unsigned(3 downto 0);
    signal w267 : unsigned(16 downto 0);
    signal n_tw_1 : unsigned(16 downto 0) := (others => '0');
    signal w268 : unsigned(3 downto 0);
    signal w269 : unsigned(16 downto 0);
    signal n_u1 : unsigned(13 downto 0) := (others => '0');
    signal w270 : unsigned(15 downto 0);
    signal w271 : unsigned(9 downto 0);
    signal w272 : unsigned(15 downto 0);
    signal w273 : unsigned(13 downto 0);
    signal n_u1_d1 : unsigned(13 downto 0) := (others => '0');
    signal n_u1_d2 : unsigned(13 downto 0) := (others => '0');
    signal n_v0 : unsigned(13 downto 0) := (others => '0');
    signal w274 : unsigned(21 downto 0);
    signal w275 : unsigned(22 downto 0);
    signal w276 : unsigned(13 downto 0);
    signal n_tw : unsigned(15 downto 0) := (others => '0');
    signal w277 : unsigned(20 downto 0);
    signal w278 : unsigned(20 downto 0);
    signal w279 : unsigned(15 downto 0);
    signal n_v1 : unsigned(12 downto 0) := (others => '0');
    signal w280 : unsigned(16 downto 0);
    signal w281 : unsigned(9 downto 0);
    signal w282 : unsigned(16 downto 0);
    signal w283 : unsigned(12 downto 0);
    signal n_xoxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_xoxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_c_u : unsigned(13 downto 0) := (others => '0');
    signal w284 : unsigned(12 downto 0);
    signal w285 : unsigned(1 downto 0);
    signal w286 : unsigned(0 downto 0);
    signal w287 : unsigned(3 downto 0);
    signal w288 : unsigned(2 downto 0);
    signal w289 : unsigned(14 downto 0);
    signal w290 : unsigned(13 downto 0);
    signal n_c_v : unsigned(13 downto 0) := (others => '0');
    signal w291 : unsigned(1 downto 0);
    signal w292 : unsigned(0 downto 0);
    signal w293 : unsigned(3 downto 0);
    signal w294 : unsigned(2 downto 0);
    signal w295 : unsigned(14 downto 0);
    signal w296 : unsigned(13 downto 0);
    signal n_c_cu : unsigned(12 downto 0) := (others => '0');
    signal w297 : unsigned(11 downto 0);
    signal w298 : unsigned(1 downto 0);
    signal w299 : unsigned(0 downto 0);
    signal w300 : unsigned(4 downto 0);
    signal w301 : unsigned(3 downto 0);
    signal w302 : unsigned(13 downto 0);
    signal w303 : unsigned(12 downto 0);
    signal n_c_cv : unsigned(11 downto 0) := (others => '0');
    signal w304 : unsigned(10 downto 0);
    signal w305 : unsigned(2 downto 0);
    signal w306 : unsigned(0 downto 0);
    signal w307 : unsigned(4 downto 0);
    signal w308 : unsigned(4 downto 0);
    signal w309 : unsigned(12 downto 0);
    signal w310 : unsigned(11 downto 0);
    signal n_h : unsigned(7 downto 0) := (others => '0');
    signal w311 : unsigned(2 downto 0);
    signal w312 : unsigned(0 downto 0);
    signal w313 : unsigned(0 downto 0);
    signal w314 : unsigned(0 downto 0);
    signal w315 : unsigned(0 downto 0);
    signal w316 : unsigned(0 downto 0);
    signal w317 : unsigned(7 downto 0);
    signal w318 : unsigned(8 downto 0);
    signal w319 : unsigned(7 downto 0);
    signal n_h_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_h_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_h_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_h_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_h_d5 : unsigned(7 downto 0) := (others => '0');
    signal n_h_d6 : unsigned(7 downto 0) := (others => '0');
    signal n_nx : unsigned(0 downto 0) := (others => '0');
    signal w320 : unsigned(0 downto 0);
    signal w321 : unsigned(0 downto 0);
    signal w322 : unsigned(0 downto 0);
    signal w323 : unsigned(0 downto 0);
    signal n_nx_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_nx_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_nx_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_nx_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_nx_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_nx_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_nx_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_nx_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_nx_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_nx_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_nx_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_nx_d12 : unsigned(0 downto 0) := (others => '0');
    signal n_nx_d13 : unsigned(0 downto 0) := (others => '0');
    signal n_fr : unsigned(0 downto 0) := (others => '0');
    signal w324 : unsigned(9 downto 0);
    signal w325 : unsigned(0 downto 0);
    signal w326 : unsigned(9 downto 0);
    signal w327 : unsigned(0 downto 0);
    signal w328 : unsigned(9 downto 0);
    signal w329 : unsigned(0 downto 0);
    signal w330 : unsigned(9 downto 0);
    signal w331 : unsigned(0 downto 0);
    signal w332 : unsigned(0 downto 0);
    signal n_fr_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_fr_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_fr_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_fr_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_fr_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_fr_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_fr_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_fr_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_fr_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_fr_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_fr_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_fr_d12 : unsigned(0 downto 0) := (others => '0');
    signal n_fr_d13 : unsigned(0 downto 0) := (others => '0');
    signal n_fr_d14 : unsigned(0 downto 0) := (others => '0');
    signal n_sm : unsigned(0 downto 0) := (others => '0');
    signal w333 : unsigned(9 downto 0);
    signal w334 : unsigned(0 downto 0);
    signal w335 : unsigned(9 downto 0);
    signal w336 : unsigned(6 downto 0);
    signal w337 : unsigned(0 downto 0);
    signal w338 : unsigned(0 downto 0);
    signal w339 : unsigned(9 downto 0);
    signal w340 : unsigned(0 downto 0);
    signal w341 : unsigned(9 downto 0);
    signal w342 : unsigned(6 downto 0);
    signal w343 : unsigned(0 downto 0);
    signal w344 : unsigned(0 downto 0);
    signal w345 : unsigned(0 downto 0);
    signal n_sm_d1 : unsigned(0 downto 0) := (others => '0');
    signal n_sm_d2 : unsigned(0 downto 0) := (others => '0');
    signal n_sm_d3 : unsigned(0 downto 0) := (others => '0');
    signal n_sm_d4 : unsigned(0 downto 0) := (others => '0');
    signal n_sm_d5 : unsigned(0 downto 0) := (others => '0');
    signal n_sm_d6 : unsigned(0 downto 0) := (others => '0');
    signal n_sm_d7 : unsigned(0 downto 0) := (others => '0');
    signal n_sm_d8 : unsigned(0 downto 0) := (others => '0');
    signal n_sm_d9 : unsigned(0 downto 0) := (others => '0');
    signal n_sm_d10 : unsigned(0 downto 0) := (others => '0');
    signal n_sm_d11 : unsigned(0 downto 0) := (others => '0');
    signal n_sm_d12 : unsigned(0 downto 0) := (others => '0');
    signal n_sm_d13 : unsigned(0 downto 0) := (others => '0');
    signal n_c_ve : unsigned(5 downto 0) := (others => '0');
    signal w346 : unsigned(11 downto 0);
    signal w347 : unsigned(5 downto 0);
    signal w348 : unsigned(5 downto 0);
    signal w349 : unsigned(0 downto 0);
    signal w350 : unsigned(0 downto 0);
    signal w351 : unsigned(6 downto 0);
    signal w352 : unsigned(5 downto 0);
    signal w353 : unsigned(5 downto 0);
    signal n_c_vo : unsigned(5 downto 0) := (others => '0');
    signal w354 : unsigned(5 downto 0);
    signal w355 : unsigned(5 downto 0);
    signal n_c_vf : unsigned(4 downto 0) := (others => '0');
    signal w356 : unsigned(0 downto 0);
    signal w357 : unsigned(6 downto 0);
    signal w358 : unsigned(6 downto 0);
    signal w359 : unsigned(0 downto 0);
    signal w360 : unsigned(3 downto 0);
    signal w361 : unsigned(3 downto 0);
    signal w362 : unsigned(0 downto 0);
    signal w363 : unsigned(3 downto 0);
    signal w364 : unsigned(0 downto 0);
    signal w365 : unsigned(4 downto 0);
    signal n_c_vf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_vf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_ue : unsigned(5 downto 0) := (others => '0');
    signal w366 : unsigned(11 downto 0);
    signal w367 : unsigned(5 downto 0);
    signal w368 : unsigned(5 downto 0);
    signal w369 : unsigned(0 downto 0);
    signal w370 : unsigned(0 downto 0);
    signal w371 : unsigned(6 downto 0);
    signal w372 : unsigned(5 downto 0);
    signal w373 : unsigned(5 downto 0);
    signal n_c_uo : unsigned(5 downto 0) := (others => '0');
    signal w374 : unsigned(5 downto 0);
    signal w375 : unsigned(5 downto 0);
    signal n_c_uf : unsigned(4 downto 0) := (others => '0');
    signal w376 : unsigned(0 downto 0);
    signal w377 : unsigned(6 downto 0);
    signal w378 : unsigned(6 downto 0);
    signal w379 : unsigned(0 downto 0);
    signal w380 : unsigned(3 downto 0);
    signal w381 : unsigned(3 downto 0);
    signal w382 : unsigned(0 downto 0);
    signal w383 : unsigned(3 downto 0);
    signal w384 : unsigned(0 downto 0);
    signal w385 : unsigned(4 downto 0);
    signal n_c_uf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_uf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qe : unsigned(3 downto 0) := (others => '0');
    signal w386 : unsigned(9 downto 0);
    signal w387 : unsigned(3 downto 0);
    signal w388 : unsigned(3 downto 0);
    signal w389 : unsigned(0 downto 0);
    signal w390 : unsigned(0 downto 0);
    signal w391 : unsigned(4 downto 0);
    signal w392 : unsigned(3 downto 0);
    signal w393 : unsigned(3 downto 0);
    signal n_c_qo : unsigned(3 downto 0) := (others => '0');
    signal w394 : unsigned(3 downto 0);
    signal w395 : unsigned(3 downto 0);
    signal n_c_qf : unsigned(4 downto 0) := (others => '0');
    signal w396 : unsigned(0 downto 0);
    signal w397 : unsigned(4 downto 0);
    signal w398 : unsigned(4 downto 0);
    signal w399 : unsigned(0 downto 0);
    signal w400 : unsigned(3 downto 0);
    signal w401 : unsigned(3 downto 0);
    signal w402 : unsigned(0 downto 0);
    signal w403 : unsigned(3 downto 0);
    signal w404 : unsigned(0 downto 0);
    signal w405 : unsigned(4 downto 0);
    signal n_c_qf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d4 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d5 : unsigned(4 downto 0) := (others => '0');
    signal n_c_qf_d6 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pe : unsigned(4 downto 0) := (others => '0');
    signal w406 : unsigned(10 downto 0);
    signal w407 : unsigned(4 downto 0);
    signal w408 : unsigned(4 downto 0);
    signal w409 : unsigned(0 downto 0);
    signal w410 : unsigned(0 downto 0);
    signal w411 : unsigned(5 downto 0);
    signal w412 : unsigned(4 downto 0);
    signal w413 : unsigned(4 downto 0);
    signal n_c_po : unsigned(4 downto 0) := (others => '0');
    signal w414 : unsigned(4 downto 0);
    signal w415 : unsigned(4 downto 0);
    signal n_c_pf : unsigned(4 downto 0) := (others => '0');
    signal w416 : unsigned(0 downto 0);
    signal w417 : unsigned(5 downto 0);
    signal w418 : unsigned(5 downto 0);
    signal w419 : unsigned(0 downto 0);
    signal w420 : unsigned(3 downto 0);
    signal w421 : unsigned(3 downto 0);
    signal w422 : unsigned(0 downto 0);
    signal w423 : unsigned(3 downto 0);
    signal w424 : unsigned(0 downto 0);
    signal w425 : unsigned(4 downto 0);
    signal n_c_pf_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_c_pf_d3 : unsigned(4 downto 0) := (others => '0');
    signal n_xoxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_st00 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st01 : unsigned(3 downto 0) := (others => '0');
    signal n_st10 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_st10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_st11 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00 : unsigned(3 downto 0) := (others => '0');
    signal w426 : unsigned(0 downto 0);
    signal n_sc00_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc00_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc01 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d1 : unsigned(3 downto 0) := (others => '0');
    signal n_sc10_d2 : unsigned(3 downto 0) := (others => '0');
    signal n_sc11 : unsigned(3 downto 0) := (others => '0');
    signal n_l_yd0 : unsigned(4 downto 0) := (others => '0');
    signal w427 : unsigned(4 downto 0);
    signal n_l_yd1 : unsigned(4 downto 0) := (others => '0');
    signal w428 : unsigned(4 downto 0);
    signal n_l_cd0 : unsigned(4 downto 0) := (others => '0');
    signal w429 : unsigned(4 downto 0);
    signal n_l_cd1 : unsigned(4 downto 0) := (others => '0');
    signal w430 : unsigned(4 downto 0);
    signal n_l_ym0 : unsigned(8 downto 0) := (others => '0');
    signal w431 : unsigned(9 downto 0);
    signal w432 : unsigned(8 downto 0);
    signal n_l_ym1 : unsigned(8 downto 0) := (others => '0');
    signal w433 : unsigned(9 downto 0);
    signal w434 : unsigned(8 downto 0);
    signal n_l_cm0 : unsigned(8 downto 0) := (others => '0');
    signal w435 : unsigned(9 downto 0);
    signal w436 : unsigned(8 downto 0);
    signal n_l_cm1 : unsigned(8 downto 0) := (others => '0');
    signal w437 : unsigned(9 downto 0);
    signal w438 : unsigned(8 downto 0);
    signal n_l_yh0 : unsigned(7 downto 0) := (others => '0');
    signal w439 : unsigned(7 downto 0);
    signal w440 : unsigned(9 downto 0);
    signal w441 : unsigned(7 downto 0);
    signal n_l_yh0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_yh1 : unsigned(7 downto 0) := (others => '0');
    signal w442 : unsigned(7 downto 0);
    signal w443 : unsigned(9 downto 0);
    signal w444 : unsigned(7 downto 0);
    signal n_l_ch0 : unsigned(7 downto 0) := (others => '0');
    signal w445 : unsigned(7 downto 0);
    signal w446 : unsigned(9 downto 0);
    signal w447 : unsigned(7 downto 0);
    signal n_l_ch0_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch0_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_l_ch1 : unsigned(7 downto 0) := (others => '0');
    signal w448 : unsigned(7 downto 0);
    signal w449 : unsigned(9 downto 0);
    signal w450 : unsigned(7 downto 0);
    signal n_xoxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_l_ye : unsigned(8 downto 0) := (others => '0');
    signal w451 : unsigned(8 downto 0);
    signal n_l_ce : unsigned(8 downto 0) := (others => '0');
    signal w452 : unsigned(8 downto 0);
    signal n_zz : unsigned(6 downto 0) := (others => '0');
    signal w453 : unsigned(0 downto 0);
    signal w454 : unsigned(0 downto 0);
    signal w455 : unsigned(0 downto 0);
    signal w456 : unsigned(5 downto 0);
    signal w457 : unsigned(6 downto 0);
    signal w458 : unsigned(0 downto 0);
    signal w459 : unsigned(0 downto 0);
    signal w460 : unsigned(0 downto 0);
    signal w461 : unsigned(0 downto 0);
    signal w462 : unsigned(6 downto 0);
    signal n_zl : unsigned(6 downto 0) := (others => '0');
    signal w463 : unsigned(0 downto 0);
    signal w464 : unsigned(0 downto 0);
    signal w465 : unsigned(5 downto 0);
    signal w466 : unsigned(6 downto 0);
    signal w467 : unsigned(0 downto 0);
    signal w468 : unsigned(0 downto 0);
    signal w469 : unsigned(0 downto 0);
    signal w470 : unsigned(0 downto 0);
    signal w471 : unsigned(6 downto 0);
    signal w472 : unsigned(6 downto 0);
    signal n_l_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w473 : unsigned(2 downto 0);
    signal w474 : unsigned(11 downto 0);
    signal n_l_yg_1 : unsigned(10 downto 0) := (others => '0');
    signal w475 : unsigned(1 downto 0);
    signal w476 : unsigned(10 downto 0);
    signal n_l_cg_0 : unsigned(11 downto 0) := (others => '0');
    signal w477 : unsigned(2 downto 0);
    signal w478 : unsigned(11 downto 0);
    signal n_l_cg_1 : unsigned(10 downto 0) := (others => '0');
    signal w479 : unsigned(1 downto 0);
    signal w480 : unsigned(10 downto 0);
    signal n_ta_0 : unsigned(10 downto 0) := (others => '0');
    signal w481 : unsigned(6 downto 0);
    signal w482 : unsigned(6 downto 0);
    signal w483 : unsigned(3 downto 0);
    signal w484 : unsigned(10 downto 0);
    signal n_ta_1 : unsigned(6 downto 0) := (others => '0');
    signal w485 : unsigned(0 downto 0);
    signal w486 : unsigned(6 downto 0);
    signal n_tg_0 : unsigned(10 downto 0) := (others => '0');
    signal w487 : unsigned(9 downto 0);
    signal w488 : unsigned(10 downto 0);
    signal w489 : unsigned(6 downto 0);
    signal w490 : unsigned(3 downto 0);
    signal w491 : unsigned(10 downto 0);
    signal n_tg_1 : unsigned(6 downto 0) := (others => '0');
    signal w492 : unsigned(0 downto 0);
    signal w493 : unsigned(6 downto 0);
    signal n_l_yg : unsigned(8 downto 0) := (others => '0');
    signal w494 : unsigned(13 downto 0);
    signal w495 : unsigned(13 downto 0);
    signal w496 : unsigned(8 downto 0);
    signal n_l_cg : unsigned(8 downto 0) := (others => '0');
    signal w497 : unsigned(13 downto 0);
    signal w498 : unsigned(13 downto 0);
    signal w499 : unsigned(8 downto 0);
    signal n_ta : unsigned(5 downto 0) := (others => '0');
    signal w500 : unsigned(10 downto 0);
    signal w501 : unsigned(11 downto 0);
    signal w502 : unsigned(5 downto 0);
    signal n_ta_d1 : unsigned(5 downto 0) := (others => '0');
    signal n_tg : unsigned(6 downto 0) := (others => '0');
    signal w503 : unsigned(10 downto 0);
    signal w504 : unsigned(11 downto 0);
    signal w505 : unsigned(6 downto 0);
    signal n_l_y : unsigned(7 downto 0) := (others => '0');
    signal w506 : unsigned(9 downto 0);
    signal w507 : unsigned(7 downto 0);
    signal n_l_c : unsigned(7 downto 0) := (others => '0');
    signal w508 : unsigned(9 downto 0);
    signal w509 : unsigned(7 downto 0);
    signal n_gy : unsigned(6 downto 0) := (others => '0');
    signal w510 : unsigned(6 downto 0);
    signal w511 : unsigned(6 downto 0);
    signal n_a5 : unsigned(4 downto 0) := (others => '0');
    signal w512 : unsigned(4 downto 0);
    signal w513 : unsigned(4 downto 0);
    signal n_ka_0 : unsigned(11 downto 0) := (others => '0');
    signal w514 : unsigned(3 downto 0);
    signal w515 : unsigned(11 downto 0);
    signal n_ka_1 : unsigned(7 downto 0) := (others => '0');
    signal w516 : unsigned(0 downto 0);
    signal w517 : unsigned(7 downto 0);
    signal n_kb_0 : unsigned(11 downto 0) := (others => '0');
    signal w518 : unsigned(3 downto 0);
    signal w519 : unsigned(11 downto 0);
    signal n_kb_1 : unsigned(9 downto 0) := (others => '0');
    signal w520 : unsigned(1 downto 0);
    signal w521 : unsigned(9 downto 0);
    signal n_yg_0 : unsigned(11 downto 0) := (others => '0');
    signal w522 : unsigned(3 downto 0);
    signal w523 : unsigned(11 downto 0);
    signal n_yg_1 : unsigned(10 downto 0) := (others => '0');
    signal w524 : unsigned(2 downto 0);
    signal w525 : unsigned(10 downto 0);
    signal n_ka : unsigned(7 downto 0) := (others => '0');
    signal w526 : unsigned(11 downto 0);
    signal w527 : unsigned(12 downto 0);
    signal w528 : unsigned(7 downto 0);
    signal n_kb : unsigned(8 downto 0) := (others => '0');
    signal w529 : unsigned(13 downto 0);
    signal w530 : unsigned(13 downto 0);
    signal w531 : unsigned(8 downto 0);
    signal n_yg : unsigned(8 downto 0) := (others => '0');
    signal w532 : unsigned(14 downto 0);
    signal w533 : unsigned(14 downto 0);
    signal w534 : unsigned(8 downto 0);
    signal n_k1 : unsigned(7 downto 0) := (others => '0');
    signal w535 : unsigned(9 downto 0);
    signal w536 : unsigned(0 downto 0);
    signal w537 : unsigned(7 downto 0);
    signal n_y1 : unsigned(7 downto 0) := (others => '0');
    signal w538 : unsigned(7 downto 0);
    signal w539 : unsigned(8 downto 0);
    signal w540 : unsigned(0 downto 0);
    signal w541 : unsigned(0 downto 0);
    signal w542 : unsigned(7 downto 0);
    signal w543 : unsigned(7 downto 0);
    signal w544 : unsigned(7 downto 0);
    signal n_xoxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_k1n : unsigned(7 downto 0) := (others => '0');
    signal w545 : unsigned(7 downto 0);
    signal n_y2 : unsigned(7 downto 0) := (others => '0');
    signal w546 : unsigned(2 downto 0);
    signal w547 : unsigned(7 downto 0);
    signal w548 : unsigned(7 downto 0);
    signal w549 : unsigned(7 downto 0);
    signal w550 : unsigned(7 downto 0);
    signal w551 : unsigned(7 downto 0);
    signal n_y2_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_xoxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_gs : unsigned(4 downto 0) := (others => '0');
    signal w552 : unsigned(0 downto 0);
    signal w553 : unsigned(0 downto 0);
    signal w554 : unsigned(4 downto 0);
    signal n_gd : unsigned(4 downto 0) := (others => '0');
    signal w555 : unsigned(4 downto 0);
    signal n_k2 : unsigned(7 downto 0) := (others => '0');
    signal w556 : unsigned(4 downto 0);
    signal w557 : unsigned(0 downto 0);
    signal w558 : unsigned(2 downto 0);
    signal w559 : unsigned(4 downto 0);
    signal w560 : unsigned(7 downto 0);
    signal n_gg : unsigned(5 downto 0) := (others => '0');
    signal w561 : unsigned(5 downto 0);
    signal w562 : unsigned(5 downto 0);
    signal n_gl : unsigned(4 downto 0) := (others => '0');
    signal n_gl_d1 : unsigned(4 downto 0) := (others => '0');
    signal n_gl_d2 : unsigned(4 downto 0) := (others => '0');
    signal n_sh_y_0 : unsigned(11 downto 0) := (others => '0');
    signal w563 : unsigned(6 downto 0);
    signal w564 : unsigned(3 downto 0);
    signal w565 : unsigned(11 downto 0);
    signal n_sh_y_1 : unsigned(10 downto 0) := (others => '0');
    signal w566 : unsigned(2 downto 0);
    signal w567 : unsigned(10 downto 0);
    signal n_sh_c_0 : unsigned(11 downto 0) := (others => '0');
    signal w568 : unsigned(3 downto 0);
    signal w569 : unsigned(11 downto 0);
    signal n_sh_c_1 : unsigned(9 downto 0) := (others => '0');
    signal w570 : unsigned(1 downto 0);
    signal w571 : unsigned(9 downto 0);
    signal n_sh_y : unsigned(7 downto 0) := (others => '0');
    signal w572 : unsigned(14 downto 0);
    signal w573 : unsigned(14 downto 0);
    signal w574 : unsigned(7 downto 0);
    signal n_sh_c : unsigned(7 downto 0) := (others => '0');
    signal w575 : unsigned(13 downto 0);
    signal w576 : unsigned(13 downto 0);
    signal w577 : unsigned(7 downto 0);
    signal n_sh_ys : unsigned(7 downto 0) := (others => '0');
    signal w578 : unsigned(0 downto 0);
    signal w579 : unsigned(7 downto 0);
    signal w580 : unsigned(8 downto 0);
    signal w581 : unsigned(0 downto 0);
    signal w582 : unsigned(0 downto 0);
    signal w583 : unsigned(7 downto 0);
    signal n_sh_ys_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_ys_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_cs : unsigned(7 downto 0) := (others => '0');
    signal n_sh_cs_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_cs_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_cs_d3 : unsigned(7 downto 0) := (others => '0');
    signal n_sh_cs_d4 : unsigned(7 downto 0) := (others => '0');
    signal n_z_a : unsigned(8 downto 0) := (others => '0');
    signal w584 : unsigned(8 downto 0);
    signal n_z_ca : unsigned(8 downto 0) := (others => '0');
    signal w585 : unsigned(8 downto 0);
    signal n_z_s : unsigned(9 downto 0) := (others => '0');
    signal w586 : unsigned(8 downto 0);
    signal w587 : unsigned(9 downto 0);
    signal n_z_c : unsigned(7 downto 0) := (others => '0');
    signal w588 : unsigned(8 downto 0);
    signal w589 : unsigned(9 downto 0);
    signal w590 : unsigned(6 downto 0);
    signal w591 : unsigned(7 downto 0);
    signal n_z_c_d1 : unsigned(7 downto 0) := (others => '0');
    signal n_z_c_d2 : unsigned(7 downto 0) := (others => '0');
    signal n_z_3 : unsigned(11 downto 0) := (others => '0');
    signal w592 : unsigned(10 downto 0);
    signal w593 : unsigned(11 downto 0);
    signal n_z_0 : unsigned(8 downto 0) := (others => '0');
    signal w594 : unsigned(8 downto 0);
    signal n_xoxxxxxxxxxxx : unsigned(1 downto 0) := (others => '0');
    signal n_oy : unsigned(9 downto 0) := (others => '0');
    signal w595 : unsigned(12 downto 0);
    signal w596 : unsigned(12 downto 0);
    signal w597 : unsigned(9 downto 0);
    signal w598 : unsigned(12 downto 0);
    signal w599 : unsigned(9 downto 0);
    signal w600 : unsigned(0 downto 0);
    signal w601 : unsigned(6 downto 0);
    signal w602 : unsigned(9 downto 0);
    signal n_ou : unsigned(9 downto 0) := (others => '0');
    signal w603 : unsigned(0 downto 0);
    signal w604 : unsigned(6 downto 0);
    signal w605 : unsigned(7 downto 0);
    signal w606 : unsigned(0 downto 0);
    signal w607 : unsigned(0 downto 0);
    signal w608 : unsigned(6 downto 0);
    signal w609 : unsigned(0 downto 0);
    signal w610 : unsigned(0 downto 0);
    signal w611 : unsigned(9 downto 0);
    signal w612 : unsigned(0 downto 0);
    signal w613 : unsigned(9 downto 0);
    signal w614 : unsigned(9 downto 0);
    signal n_ov : unsigned(9 downto 0) := (others => '0');
    signal w615 : unsigned(6 downto 0);
    signal w616 : unsigned(7 downto 0);
    signal w617 : unsigned(0 downto 0);
    signal w618 : unsigned(0 downto 0);
    signal w619 : unsigned(6 downto 0);
    signal w620 : unsigned(0 downto 0);
    signal w621 : unsigned(0 downto 0);
    signal w622 : unsigned(9 downto 0);
    signal w623 : unsigned(0 downto 0);
    signal w624 : unsigned(9 downto 0);
    signal w625 : unsigned(9 downto 0);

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
    o_a2 <= c_ow and c_ir(4) and c_ir(0);
    o_q_0 <= c_ow and c_ir(3) and c_ir(2);
    o_p_0 <= c_ow and c_ir(4) and c_ir(1);
    o_p_s <= c_ow and c_ir(5) and c_ir(0);
    o_r_0 <= c_ow and c_ir(4) and c_ir(2);
    o_r_s <= c_ow and c_ir(5) and c_ir(1);
    o_cu <= c_ow and c_ir(6) and c_ir(0);
    o_cv <= c_ow and c_ir(4) and c_ir(3);
    o_kt <= c_ow and c_ir(5) and c_ir(2);
    o_fl <= c_ow and c_ir(6) and c_ir(1);
    o_hb <= c_ow and c_ir(7) and c_ir(0);
    o_a4 <= c_ow and c_ir(5) and c_ir(3);
    o_wu <= c_ow and c_ir(6) and c_ir(2);
    o_wv <= c_ow and c_ir(7) and c_ir(1);
    o_lc <= c_ow and c_ir(8) and c_ir(0);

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

    s_sw(0) <= registers_in(6)(0) when rising_edge(clk);
    s_bk(0) <= registers_in(6)(2) when rising_edge(clk);
    s_ng(0) <= registers_in(6)(3) when rising_edge(clk);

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
    w59 <= n_r(24 downto 4);
    w60 <= n_q(21 downto 4);
    w61 <= p_a2 & "0000";
    w62 <= f_zx(w60, 21) + f_zx(w61, 21);
    w63 <= p_a2 & "0000";
    w64 <= f_zx(w63, 21) - f_zx(w60, 21);
    w65 <= n_x_dy_d1 & "0000";
    w66 <= p_cam(4 downto 4);
    w67 <= w65 when w66(0) = '1' else n_x_my;
    w68 <= w67(12 downto 4);
    w69 <= n_x_dc_d1 & "0000";
    w70 <= p_cam(4 downto 4);
    w71 <= w69 when w70(0) = '1' else n_x_mc;
    w72 <= w71(12 downto 4);
    w73 <= n_p(24 downto 4);
    w74 <= n_xox(0 downto 0);
    w75 <= w73 xor (20 downto 0 => w74(0));
    w76 <= (f_zx(n_qa, 23) & "1") + (f_sx(w75, 23) & w74);
    w77 <= w76(23 downto 1);
    w78 <= n_nt(20 downto 20);
    w79 <= n_nt xor (20 downto 0 => w78(0));
    w80 <= w79(19 downto 0);
    w81 <= n_xoxx(0 downto 0);
    w82 <= n_rr(20 downto 20);
    w83 <= n_rr xor (20 downto 0 => w82(0));
    w84 <= w83(19 downto 0);
    w85 <= w80 when w81(0) = '1' else w84;
    w86 <= f_zx(n_s_y_d3, 10) + f_sx(n_x_ty, 10);
    w87 <= w86(7 downto 0);
    w88 <= f_sx(n_s_c_d3, 9) + n_x_tc;
    w89 <= w88(7 downto 0);
    w90 <= "1";
    w91 <= n_na(22 downto 22);
    w92 <= f_zx(w90, 23) when w91(0) = '1' else n_na;
    w93 <= w92(20 downto 0);
    w94 <= n_nc(3 downto 0);
    w95 <= "0000000000000000";
    w96 <= w94 & w95;
    w97 <= n_nc(19 downto 4);
    w98 <= "0";
    w99 <= "1" when w97 = f_zx(w98, 16) else "0";
    w100 <= w96 when w99(0) = '1' else n_nc;
    w101 <= w100(11 downto 0);
    w102 <= "00000000";
    w103 <= w101 & w102;
    w104 <= w100(19 downto 12);
    w105 <= "0";
    w106 <= "1" when w104 = f_zx(w105, 8) else "0";
    w107 <= w103 when w106(0) = '1' else w100;
    w108 <= w107(19 downto 2);
    w109 <= w99 & w106;
    w110 <= n_nb(4 downto 0);
    w111 <= "0000000000000000";
    w112 <= w110 & w111;
    w113 <= n_nb(20 downto 5);
    w114 <= "0";
    w115 <= "1" when w113 = f_zx(w114, 16) else "0";
    w116 <= w112 when w115(0) = '1' else n_nb;
    w117 <= w116(12 downto 0);
    w118 <= "00000000";
    w119 <= w117 & w118;
    w120 <= w116(20 downto 13);
    w121 <= "0";
    w122 <= "1" when w120 = f_zx(w121, 8) else "0";
    w123 <= w119 when w122(0) = '1' else w116;
    w124 <= w123(20 downto 3);
    w125 <= w115 & w122;
    w126 <= n_lb_x1(13 downto 0);
    w127 <= "0000";
    w128 <= w126 & w127;
    w129 <= n_lb_x1(17 downto 14);
    w130 <= "0";
    w131 <= "1" when w129 = f_zx(w130, 4) else "0";
    w132 <= w128 when w131(0) = '1' else n_lb_x1;
    w133 <= w132(17 downto 4);
    w134 <= w133(11 downto 0);
    w135 <= "00";
    w136 <= w134 & w135;
    w137 <= w133(13 downto 12);
    w138 <= "0";
    w139 <= "1" when w137 = f_zx(w138, 2) else "0";
    w140 <= w136 when w139(0) = '1' else w133;
    w141 <= w140(13 downto 2);
    w142 <= w131 & w139;
    w143 <= n_la_x1(13 downto 0);
    w144 <= "0000";
    w145 <= w143 & w144;
    w146 <= n_la_x1(17 downto 14);
    w147 <= "0";
    w148 <= "1" when w146 = f_zx(w147, 4) else "0";
    w149 <= w145 when w148(0) = '1' else n_la_x1;
    w150 <= w149(17 downto 4);
    w151 <= w150(11 downto 0);
    w152 <= "00";
    w153 <= w151 & w152;
    w154 <= w150(13 downto 12);
    w155 <= "0";
    w156 <= "1" when w154 = f_zx(w155, 2) else "0";
    w157 <= w153 when w156(0) = '1' else w150;
    w158 <= w157(13 downto 2);
    w159 <= w148 & w156;
    w160 <= n_lb_x3(10 downto 0);
    w161 <= "0";
    w162 <= w160 & w161;
    w163 <= n_lb_x3(11 downto 11);
    w164 <= "0";
    w165 <= "1" when w163 = w164 else "0";
    w166 <= w162 when w165(0) = '1' else n_lb_x3;
    w167 <= w166(11 downto 1);
    w168 <= w165;
    w169 <= n_la_x3(10 downto 0);
    w170 <= "0";
    w171 <= w169 & w170;
    w172 <= n_la_x3(11 downto 11);
    w173 <= "0";
    w174 <= "1" when w172 = w173 else "0";
    w175 <= w171 when w174(0) = '1' else n_la_x3;
    w176 <= w175(11 downto 1);
    w177 <= w174;
    w178 <= n_lb_x4(9 downto 0);
    w179 <= w178(9 downto 4);
    with w179 select w180 <= "0000011" when "000000", "0001010" when "000001", "0010001" when "000010", "0010111" when "000011", "0011100" when "000100", "0100010" when "000101", "0100111" when "000110", "0101100" when "000111", "0110000" when "001000", "0110100" when "001001", "0111000" when "001010", "0111100" when "001011", "1000000" when "001100", "1000011" when "001101", "1000110" when "001110", "1001000" when "001111", "1001011" when "010000", "1001101" when "010001", "1001111" when "010010", "1010001" when "010011", "1010011" when "010100", "1010100" when "010101", "1010101" when "010110", "1010110" when "010111", "1010111" when "011000", "1010111" when "011001", "1011000" when "011010", "1011000" when "011011", "1011000" when "011100", "1011000" when "011101", "1011000" when "011110", "1010111" when "011111", "1010111" when "100000", "1010110" when "100001", "1010101" when "100010", "1010100" when "100011", "1010011" when "100100", "1010001" when "100101", "1010000" when "100110", "1001110" when "100111", "1001100" when "101000", "1001010" when "101001", "1001000" when "101010", "1000110" when "101011", "1000100" when "101100", "1000001" when "101101", "0111111" when "101110", "0111100" when "101111", "0111001" when "110000", "0110110" when "110001", "0110011" when "110010", "0110000" when "110011", "0101101" when "110100", "0101010" when "110101", "0100110" when "110110", "0100010" when "110111", "0011111" when "111000", "0011011" when "111001", "0010111" when "111010", "0010011" when "111011", "0001111" when "111100", "0001011" when "111101", "0000111" when "111110", "0000010" when "111111", (others => '0') when others;
    w181 <= w178(9 downto 7);
    w182 <= w178(3 downto 1);
    w183 <= w181 & w182;
    with w183 select w184 <= "101" when "000000", "110" when "000001", "111" when "000010", "000" when "000011", "000" when "000100", "001" when "000101", "010" when "000110", "011" when "000111", "110" when "001000", "111" when "001001", "111" when "001010", "000" when "001011", "000" when "001100", "001" when "001101", "001" when "001110", "010" when "001111", "111" when "010000", "000" when "010001", "000" when "010010", "000" when "010011", "000" when "010100", "000" when "010101", "000" when "010110", "001" when "010111", "000" when "011000", "000" when "011001", "000" when "011010", "000" when "011011", "000" when "011100", "000" when "011101", "000" when "011110", "000" when "011111", "001" when "100000", "000" when "100001", "000" when "100010", "000" when "100011", "000" when "100100", "000" when "100101", "000" when "100110", "111" when "100111", "001" when "101000", "001" when "101001", "000" when "101010", "000" when "101011", "000" when "101100", "000" when "101101", "111" when "101110", "111" when "101111", "001" when "110000", "001" when "110001", "001" when "110010", "000" when "110011", "000" when "110100", "111" when "110101", "111" when "110110", "111" when "110111", "010" when "111000", "001" when "111001", "001" when "111010", "000" when "111011", "000" when "111100", "111" when "111101", "111" when "111110", "110" when "111111", (others => '0') when others;
    w185 <= n_lb_s1_d2 & n_lb_s3_d1 & n_lb_s4;
    w186 <= not w185;
    w187 <= w186 & w178;
    w188 <= n_la_x4(9 downto 0);
    w189 <= w188(9 downto 4);
    with w189 select w190 <= "0000011" when "000000", "0001010" when "000001", "0010001" when "000010", "0010111" when "000011", "0011100" when "000100", "0100010" when "000101", "0100111" when "000110", "0101100" when "000111", "0110000" when "001000", "0110100" when "001001", "0111000" when "001010", "0111100" when "001011", "1000000" when "001100", "1000011" when "001101", "1000110" when "001110", "1001000" when "001111", "1001011" when "010000", "1001101" when "010001", "1001111" when "010010", "1010001" when "010011", "1010011" when "010100", "1010100" when "010101", "1010101" when "010110", "1010110" when "010111", "1010111" when "011000", "1010111" when "011001", "1011000" when "011010", "1011000" when "011011", "1011000" when "011100", "1011000" when "011101", "1011000" when "011110", "1010111" when "011111", "1010111" when "100000", "1010110" when "100001", "1010101" when "100010", "1010100" when "100011", "1010011" when "100100", "1010001" when "100101", "1010000" when "100110", "1001110" when "100111", "1001100" when "101000", "1001010" when "101001", "1001000" when "101010", "1000110" when "101011", "1000100" when "101100", "1000001" when "101101", "0111111" when "101110", "0111100" when "101111", "0111001" when "110000", "0110110" when "110001", "0110011" when "110010", "0110000" when "110011", "0101101" when "110100", "0101010" when "110101", "0100110" when "110110", "0100010" when "110111", "0011111" when "111000", "0011011" when "111001", "0010111" when "111010", "0010011" when "111011", "0001111" when "111100", "0001011" when "111101", "0000111" when "111110", "0000010" when "111111", (others => '0') when others;
    w191 <= w188(9 downto 7);
    w192 <= w188(3 downto 1);
    w193 <= w191 & w192;
    with w193 select w194 <= "101" when "000000", "110" when "000001", "111" when "000010", "000" when "000011", "000" when "000100", "001" when "000101", "010" when "000110", "011" when "000111", "110" when "001000", "111" when "001001", "111" when "001010", "000" when "001011", "000" when "001100", "001" when "001101", "001" when "001110", "010" when "001111", "111" when "010000", "000" when "010001", "000" when "010010", "000" when "010011", "000" when "010100", "000" when "010101", "000" when "010110", "001" when "010111", "000" when "011000", "000" when "011001", "000" when "011010", "000" when "011011", "000" when "011100", "000" when "011101", "000" when "011110", "000" when "011111", "001" when "100000", "000" when "100001", "000" when "100010", "000" when "100011", "000" when "100100", "000" when "100101", "000" when "100110", "111" when "100111", "001" when "101000", "001" when "101001", "000" when "101010", "000" when "101011", "000" when "101100", "000" when "101101", "111" when "101110", "111" when "101111", "001" when "110000", "001" when "110001", "001" when "110010", "000" when "110011", "000" when "110100", "111" when "110101", "111" when "110110", "111" when "110111", "010" when "111000", "001" when "111001", "001" when "111010", "000" when "111011", "000" when "111100", "111" when "111101", "111" when "111110", "110" when "111111", (others => '0') when others;
    w195 <= n_la_s1_d2 & n_la_s3_d1 & n_la_s4;
    w196 <= not w195;
    w197 <= w196 & w188;
    w198 <= f_zx(n_lb_k, 8) + f_sx(n_lb_c, 8);
    w199 <= f_zx(n_la_k, 8) + f_sx(n_la_c, 8);
    w200 <= f_zx(n_lb_v_d1, 17) + f_sx(n_lb_kc, 17);
    w201 <= w200(14 downto 0);
    w202 <= f_zx(n_la_v_d1, 17) + f_sx(n_la_kc, 17);
    w203 <= w202(14 downto 0);
    w204 <= f_zx(n_lb, 16) - f_zx(n_lb_d1, 16);
    w205 <= n_xoxxxx(0 downto 0);
    w206 <= n_dt_d xor (15 downto 0 => w205(0));
    w207 <= "0";
    w208 <= n_dt(15 downto 15);
    w209 <= n_dt xor (15 downto 0 => w208(0));
    w210 <= w209(14 downto 0);
    w211 <= w210(14 downto 13);
    w212 <= "0" when w211 = 0 else "1";
    w213 <= (others => '0') when w207(0) = '1' else (others => '1') when w212(0) = '1' else f_zx(w210, 13);
    w214 <= n_an_m(12 downto 5);
    w215 <= n_an_r(4 downto 0);
    w216 <= n_an_m_d2(4 downto 0);
    w217 <= f_row(w215, '0', w216, '0', 10);
    w218 <= f_zx(n_la_d5, 16) - f_zx(n_la_d6, 16);
    w219 <= n_an_r_d1(15 downto 5);
    w220 <= n_an_i(9 downto 5);
    w221 <= f_zx(w219, 12) + f_zx(w220, 12);
    w222 <= n_xoxxx(0 downto 0);
    w223 <= n_du_d xor (15 downto 0 => w222(0));
    w224 <= "1000000000000";
    w225 <= "0";
    w226 <= n_an_q(11 downto 11);
    w227 <= n_an_q(11 downto 11);
    w228 <= not w227;
    w229 <= n_an_q(10 downto 0);
    w230 <= w225 & w226 & w228 & w229;
    w231 <= f_zx(w224, 12) - f_zx(w230, 12);
    w232 <= n_dt_d5(15 downto 15);
    w233 <= f_zx(w231, 13) when w232(0) = '1' else f_zx(w230, 13);
    w234 <= n_la_d6(14 downto 2);
    w235 <= f_zx(w234, 14) - f_zx(p_lc, 14);
    w236 <= f_zx(n_an_t, 14);
    w237 <= n_nt_d15(20 downto 20);
    w238 <= w236 xor (13 downto 0 => w237(0));
    w239 <= w238(13 downto 13);
    w240 <= w239 xor w237;
    w241 <= w238(12 downto 0);
    w242 <= w240 & w241;
    w243 <= n_rr_d15(20 downto 20);
    w244 <= w242 xor (13 downto 0 => w243(0));
    w245 <= p_cu(3 downto 0);
    w246 <= f_row(n_du, '1', w245, '0', 20);
    w247 <= p_cu(7 downto 4);
    w248 <= f_row(n_du, '1', w247, '0', 20);
    w249 <= n_gx(13 downto 5);
    w250 <= "0" when w249(8 downto 5) = 0 or w249(8 downto 5) = 15 else "1";
    w251 <= f_sx(w249, 6) when w250 = "0" else w249(8) & (4 downto 0 => not w249(8));
    w252 <= n_u0_1 & "0000";
    w253 <= f_sx(n_u0_0, 24) + w252;
    w254 <= w253(23 downto 8);
    w255 <= p_cv(3 downto 0);
    w256 <= f_row(n_an, '1', w255, '0', 18);
    w257 <= p_cv(7 downto 4);
    w258 <= f_row(n_an, '1', w257, '0', 18);
    w259 <= p_cv(8 downto 8);
    w260 <= f_row(n_an, '1', w259, '0', 14);
    with n_gi select w261 <= "01011" when "000000", "01010" when "000001", "01001" when "000010", "01000" when "000011", "00111" when "000100", "00110" when "000101", "00101" when "000110", "00101" when "000111", "00100" when "001000", "00011" when "001001", "00011" when "001010", "00010" when "001011", "00010" when "001100", "00001" when "001101", "00001" when "001110", "00001" when "001111", "00000" when "010000", "00000" when "010001", "00000" when "010010", "00000" when "010011", "00000" when "010100", "00000" when "010101", "00000" when "010110", "00000" when "010111", "00000" when "011000", "00000" when "011001", "00000" when "011010", "00000" when "011011", "00000" when "011100", "00000" when "011101", "00000" when "011110", "00000" when "011111", "11101" when "100000", "11101" when "100001", "11101" when "100010", "11100" when "100011", "11100" when "100100", "11100" when "100101", "11100" when "100110", "11100" when "100111", "11011" when "101000", "11011" when "101001", "11011" when "101010", "11010" when "101011", "11010" when "101100", "11001" when "101101", "11001" when "101110", "11000" when "101111", "11000" when "110000", "10111" when "110001", "10111" when "110010", "10110" when "110011", "10101" when "110100", "10101" when "110101", "10100" when "110110", "10011" when "110111", "10010" when "111000", "10010" when "111001", "10001" when "111010", "10000" when "111011", "01111" when "111100", "01110" when "111101", "01101" when "111110", "01100" when "111111", (others => '0') when others;
    w262 <= n_v0_1 & "0000";
    w263 <= f_sx(n_v0_0, 22) + w262;
    w264 <= n_u0(14 downto 0);
    w265 <= w264(14 downto 2);
    w266 <= p_kt(3 downto 0);
    w267 <= f_row(w265, '1', w266, '0', 17);
    w268 <= p_kt(7 downto 4);
    w269 <= f_row(w265, '1', w268, '0', 17);
    w270 <= f_sx(w264, 16) - f_zx(p_fl, 16);
    w271 <= "1111111000";
    w272 <= w270 + f_zx(w271, 16);
    w273 <= w272(13 downto 0);
    w274 <= n_v0_2_d1 & "00000000";
    w275 <= f_sx(n_v0_s71, 23) + f_sx(w274, 23);
    w276 <= f_sx(w275(22 downto 8), 14);
    w277 <= n_tw_1 & "0000";
    w278 <= f_sx(n_tw_0, 21) + w277;
    w279 <= f_sx(w278(20 downto 4), 16);
    w280 <= f_sx(n_v0, 17) + f_sx(n_tw, 17);
    w281 <= "1111111000";
    w282 <= w280 + f_zx(w281, 17);
    w283 <= w282(12 downto 0);
    w284 <= n_u1_d2(12 downto 0);
    w285 <= "11";
    w286 <= n_xoxxxxx(0 downto 0);
    w287 <= "1100";
    w288 <= f_zx(w285, 3) when w286(0) = '1' else f_sx(w287, 3);
    w289 <= (f_sx(w284, 14) & "1") + (f_sx(w288, 14) & w286);
    w290 <= w289(14 downto 1);
    w291 <= "11";
    w292 <= w286 xor s_lp;
    w293 <= "1100";
    w294 <= f_zx(w291, 3) when w292(0) = '1' else f_sx(w293, 3);
    w295 <= (f_sx(n_v1, 14) & "1") + (f_sx(w294, 14) & w292);
    w296 <= w295(14 downto 1);
    w297 <= w284(12 downto 1);
    w298 <= "11";
    w299 <= n_xoxxxxxx(1 downto 1);
    w300 <= "11000";
    w301 <= f_sx(w298, 4) when w299(0) = '1' else f_sx(w300, 4);
    w302 <= (f_sx(w297, 13) & "1") + (f_sx(w301, 13) & w299);
    w303 <= w302(13 downto 1);
    w304 <= n_v1(12 downto 2);
    w305 <= "101";
    w306 <= w299 xor s_lp;
    w307 <= "10110";
    w308 <= f_sx(w305, 5) when w306(0) = '1' else w307;
    w309 <= (f_sx(w304, 12) & "1") + (f_sx(w308, 12) & w306);
    w310 <= w309(12 downto 1);
    w311 <= n_u1_d2(13 downto 11);
    w312 <= "0";
    w313 <= "0";
    w314 <= "0";
    w315 <= "0";
    w316 <= "0";
    w317 <= w311 & w312 & w313 & w314 & w315 & w316;
    w318 <= f_zx(w317, 9) + f_zx(p_hb, 9);
    w319 <= w318(7 downto 0);
    w320 <= n_u1_d2(11 downto 11);
    w321 <= n_v1(11 downto 11);
    w322 <= w320 xor w321;
    w323 <= w322 and s_ng;
    w324 <= n_u1_d2(9 downto 0);
    w325 <= n_u1_d2(10 downto 10);
    w326 <= w324 xor (9 downto 0 => w325(0));
    w327 <= "1" when w326 < f_zx(p_wu, 10) else "0";
    w328 <= n_v1(9 downto 0);
    w329 <= n_v1(10 downto 10);
    w330 <= w328 xor (9 downto 0 => w329(0));
    w331 <= "1" when w330 < f_zx(p_wv, 10) else "0";
    w332 <= w327 or w331;
    w333 <= n_u1_d2(9 downto 0);
    w334 <= n_u1_d2(10 downto 10);
    w335 <= w333 xor (9 downto 0 => w334(0));
    w336 <= w335(9 downto 3);
    w337 <= "0";
    w338 <= "1" when w336 = f_zx(w337, 7) else "0";
    w339 <= n_v1(9 downto 0);
    w340 <= n_v1(10 downto 10);
    w341 <= w339 xor (9 downto 0 => w340(0));
    w342 <= w341(9 downto 3);
    w343 <= "0";
    w344 <= "1" when w342 = f_zx(w343, 7) else "0";
    w345 <= w338 or w344;
    w346 <= n_c_v(11 downto 0);
    w347 <= w346(10 downto 5);
    w348 <= not w347;
    w349 <= w346(11 downto 11);
    w350 <= w346(4 downto 4);
    w351 <= f_zx(w347, 7) + f_zx(w350, 7);
    w352 <= w351(5 downto 0);
    w353 <= w348 when w349(0) = '1' else w352;
    w354 <= not w352;
    w355 <= w354 when w349(0) = '1' else w347;
    w356 <= "0";
    w357 <= w346(10 downto 4);
    w358 <= "1111111";
    w359 <= "1" when w357 = w358 else "0";
    w360 <= w346(3 downto 0);
    w361 <= f_zx(w356, 4) when w359(0) = '1' else w360;
    w362 <= w350 xor w349;
    w363 <= w361 xor (3 downto 0 => w362(0));
    w364 <= "1";
    w365 <= w363 & w364;
    w366 <= n_c_u(11 downto 0);
    w367 <= w366(10 downto 5);
    w368 <= not w367;
    w369 <= w366(11 downto 11);
    w370 <= w366(4 downto 4);
    w371 <= f_zx(w367, 7) + f_zx(w370, 7);
    w372 <= w371(5 downto 0);
    w373 <= w368 when w369(0) = '1' else w372;
    w374 <= not w372;
    w375 <= w374 when w369(0) = '1' else w367;
    w376 <= "0";
    w377 <= w366(10 downto 4);
    w378 <= "1111111";
    w379 <= "1" when w377 = w378 else "0";
    w380 <= w366(3 downto 0);
    w381 <= f_zx(w376, 4) when w379(0) = '1' else w380;
    w382 <= w370 xor w369;
    w383 <= w381 xor (3 downto 0 => w382(0));
    w384 <= "1";
    w385 <= w383 & w384;
    w386 <= n_c_cv(9 downto 0);
    w387 <= w386(8 downto 5);
    w388 <= not w387;
    w389 <= w386(9 downto 9);
    w390 <= w386(4 downto 4);
    w391 <= f_zx(w387, 5) + f_zx(w390, 5);
    w392 <= w391(3 downto 0);
    w393 <= w388 when w389(0) = '1' else w392;
    w394 <= not w392;
    w395 <= w394 when w389(0) = '1' else w387;
    w396 <= "0";
    w397 <= w386(8 downto 4);
    w398 <= "11111";
    w399 <= "1" when w397 = w398 else "0";
    w400 <= w386(3 downto 0);
    w401 <= f_zx(w396, 4) when w399(0) = '1' else w400;
    w402 <= w390 xor w389;
    w403 <= w401 xor (3 downto 0 => w402(0));
    w404 <= "1";
    w405 <= w403 & w404;
    w406 <= n_c_cu(10 downto 0);
    w407 <= w406(9 downto 5);
    w408 <= not w407;
    w409 <= w406(10 downto 10);
    w410 <= w406(4 downto 4);
    w411 <= f_zx(w407, 6) + f_zx(w410, 6);
    w412 <= w411(4 downto 0);
    w413 <= w408 when w409(0) = '1' else w412;
    w414 <= not w412;
    w415 <= w414 when w409(0) = '1' else w407;
    w416 <= "0";
    w417 <= w406(9 downto 4);
    w418 <= "111111";
    w419 <= "1" when w417 = w418 else "0";
    w420 <= w406(3 downto 0);
    w421 <= f_zx(w416, 4) when w419(0) = '1' else w420;
    w422 <= w410 xor w409;
    w423 <= w421 xor (3 downto 0 => w422(0));
    w424 <= "1";
    w425 <= w423 & w424;
    a_sr0 <= n_c_ve;
    a_sc0 <= n_c_ue;
    a_sc1 <= n_c_uo;
    a_sr1 <= n_c_vo;
    a_cr0 <= n_c_qe;
    a_cc0 <= n_c_pe;
    w426 <= n_xoxxxxxxx(0 downto 0);
    a_cc1 <= n_c_po;
    a_cr1 <= n_c_qo;
    w427 <= f_zx(n_st01, 5) - f_zx(n_st00, 5);
    w428 <= f_zx(n_st11, 5) - f_zx(n_st10, 5);
    w429 <= f_sx(n_sc01, 5) - f_sx(n_sc00, 5);
    w430 <= f_sx(n_sc11, 5) - f_sx(n_sc10, 5);
    w431 <= f_row(n_l_yd0, '1', n_c_uf_d3, '0', 10);
    w432 <= w431(9 downto 1);
    w433 <= f_row(n_l_yd1, '1', n_c_uf_d3, '0', 10);
    w434 <= w433(9 downto 1);
    w435 <= f_row(n_l_cd0, '1', n_c_pf_d3, '0', 10);
    w436 <= w435(9 downto 1);
    w437 <= f_row(n_l_cd1, '1', n_c_pf_d3, '0', 10);
    w438 <= w437(9 downto 1);
    w439 <= n_st00_d2 & "0000";
    w440 <= f_zx(w439, 10) + f_sx(n_l_ym0, 10);
    w441 <= w440(7 downto 0);
    w442 <= n_st10_d2 & "0000";
    w443 <= f_zx(w442, 10) + f_sx(n_l_ym1, 10);
    w444 <= w443(7 downto 0);
    w445 <= n_sc00_d2 & "0000";
    w446 <= f_sx(w445, 10) + f_sx(n_l_cm0, 10);
    w447 <= w446(7 downto 0);
    w448 <= n_sc10_d2 & "0000";
    w449 <= f_sx(w448, 10) + f_sx(n_l_cm1, 10);
    w450 <= w449(7 downto 0);
    w451 <= f_zx(n_l_yh1, 9) - f_zx(n_l_yh0, 9);
    w452 <= f_sx(n_l_ch1, 9) - f_sx(n_l_ch0, 9);
    w453 <= n_h_d6(6 downto 6);
    w454 <= n_xoxxxxxxxx(0 downto 0);
    w455 <= w453 xor w454;
    w456 <= n_h_d6(5 downto 0);
    w457 <= w455 & w456;
    w458 <= n_h_d6(7 downto 7);
    w459 <= n_h_d6(6 downto 6);
    w460 <= w459 and w454;
    w461 <= w458 xor w460;
    w462 <= w457 xor (6 downto 0 => w461(0));
    w463 <= n_h_d6(6 downto 6);
    w464 <= not w463;
    w465 <= n_h_d6(5 downto 0);
    w466 <= w464 & w465;
    w467 <= n_h_d6(7 downto 7);
    w468 <= n_h_d6(6 downto 6);
    w469 <= w467 xor w468;
    w470 <= not w469;
    w471 <= w466 xor (6 downto 0 => w470(0));
    w472 <= not w471;
    w473 <= n_c_vf_d6(2 downto 0);
    w474 <= f_row(n_l_ye, '1', w473, '0', 12);
    w475 <= n_c_vf_d6(4 downto 3);
    w476 <= f_row(n_l_ye, '1', w475, '0', 11);
    w477 <= n_c_qf_d6(2 downto 0);
    w478 <= f_row(n_l_ce, '1', w477, '0', 12);
    w479 <= n_c_qf_d6(4 downto 3);
    w480 <= f_row(n_l_ce, '1', w479, '0', 11);
    w481 <= "1000000";
    w482 <= n_zz - w481;
    w483 <= p_a4(3 downto 0);
    w484 <= f_row(w482, '1', w483, '0', 11);
    w485 <= p_a4(4 downto 4);
    w486 <= f_row(w482, '1', w485, '0', 7);
    w487 <= n_zl & "000";
    w488 <= f_zx(w487, 11) - f_zx(n_zl, 11);
    w489 <= w488(10 downto 4);
    w490 <= p_a4(3 downto 0);
    w491 <= f_row(w489, '1', w490, '0', 11);
    w492 <= p_a4(4 downto 4);
    w493 <= f_row(w489, '1', w492, '0', 7);
    w494 <= n_l_yg_1 & "000";
    w495 <= f_sx(n_l_yg_0, 14) + w494;
    w496 <= w495(13 downto 5);
    w497 <= n_l_cg_1 & "000";
    w498 <= f_sx(n_l_cg_0, 14) + w497;
    w499 <= w498(13 downto 5);
    w500 <= n_ta_1 & "0000";
    w501 <= f_sx(n_ta_0, 12) + f_sx(w500, 12);
    w502 <= f_sx(w501(11 downto 5), 6);
    w503 <= n_tg_1 & "0000";
    w504 <= f_sx(n_tg_0, 12) + f_sx(w503, 12);
    w505 <= f_sx(w504(11 downto 4), 7);
    w506 <= f_zx(n_l_yh0_d3, 10) + f_sx(n_l_yg, 10);
    w507 <= w506(7 downto 0);
    w508 <= f_sx(n_l_ch0_d3, 10) + f_sx(n_l_cg, 10);
    w509 <= w508(7 downto 0);
    w510 <= "1000000";
    w511 <= w510 - n_tg;
    w512 <= "10000";
    w513 <= w512 - p_a4;
    w514 <= n_a5(3 downto 0);
    w515 <= f_row(n_l_c, '1', w514, '0', 12);
    w516 <= n_a5(4 downto 4);
    w517 <= f_row(n_l_c, '1', w516, '0', 8);
    w518 <= n_ta_d1(3 downto 0);
    w519 <= f_row(n_l_y, '0', w518, '0', 12);
    w520 <= n_ta_d1(5 downto 4);
    w521 <= f_row(n_l_y, '0', w520, '1', 10);
    w522 <= n_gy(3 downto 0);
    w523 <= f_row(n_l_y, '0', w522, '0', 12);
    w524 <= n_gy(6 downto 4);
    w525 <= f_row(n_l_y, '0', w524, '0', 11);
    w526 <= n_ka_1 & "0000";
    w527 <= f_sx(n_ka_0, 13) + f_sx(w526, 13);
    w528 <= f_sx(w527(12 downto 4), 8);
    w529 <= n_kb_1 & "0000";
    w530 <= f_zx(n_kb_0, 14) + w529;
    w531 <= w530(13 downto 5);
    w532 <= n_yg_1 & "0000";
    w533 <= f_zx(n_yg_0, 15) + w532;
    w534 <= w533(14 downto 6);
    w535 <= f_sx(n_ka, 10) + f_sx(n_kb, 10);
    w536 <= "0" when w535(9 downto 7) = 0 or w535(9 downto 7) = 7 else "1";
    w537 <= f_sx(w535, 8) when w536 = "0" else w535(9) & (6 downto 0 => not w535(9));
    w538 <= "11011011";
    w539 <= f_zx(w538, 9) - n_yg;
    w540 <= w539(8 downto 8);
    w541 <= "0";
    w542 <= (others => '0') when w540(0) = '1' else (others => '1') when w541(0) = '1' else f_sx(w539, 8);
    w543 <= n_yg(7 downto 0);
    w544 <= w542 when n_nx_d12(0) = '1' else w543;
    w545 <= n_k1 xor (7 downto 0 => n_nx_d13(0));
    w546 <= "100";
    w547 <= "10010110";
    w548 <= "11010000";
    w549 <= w547 when n_sm_d13(0) = '1' else w548;
    w550 <= f_zx(w546, 8) when s_bk(0) = '1' else w549;
    w551 <= w550 when n_fr_d13(0) = '1' else n_y1;
    w552 <= n_xoxxxxxxxxxx(0 downto 0);
    w553 <= w552 xor s_sw;
    w554 <= n_ge_d18 when w553(0) = '1' else n_ge_d17;
    w555 <= n_ge_d17 when w553(0) = '1' else n_ge_d18;
    w556 <= "10010";
    w557 <= n_xoxxxxxxxxx(0 downto 0);
    w558 <= "110";
    w559 <= w556 when w557(0) = '1' else f_zx(w558, 5);
    w560 <= f_sx(w559, 8) when n_fr_d14(0) = '1' else n_k1n;
    w561 <= "100000";
    w562 <= w561 - f_zx(n_gd, 6);
    w563 <= n_gg & "0";
    w564 <= w563(3 downto 0);
    w565 <= f_row(n_y2_d1, '0', w564, '0', 12);
    w566 <= w563(6 downto 4);
    w567 <= f_row(n_y2_d1, '0', w566, '0', 11);
    w568 <= n_gg(3 downto 0);
    w569 <= f_row(n_k2, '1', w568, '0', 12);
    w570 <= n_gg(5 downto 4);
    w571 <= f_row(n_k2, '1', w570, '0', 10);
    w572 <= n_sh_y_1 & "0000";
    w573 <= f_zx(n_sh_y_0, 15) + w572;
    w574 <= f_zx(w573(14 downto 6), 8);
    w575 <= n_sh_c_1 & "0000";
    w576 <= f_sx(n_sh_c_0, 14) + w575;
    w577 <= f_sx(w576(13 downto 5), 8);
    w578 <= "0";
    w579 <= n_gl_d2 & "000";
    w580 <= f_zx(n_sh_y, 9) + f_zx(w579, 9);
    w581 <= w580(8 downto 8);
    w582 <= "0" when w581 = 0 else "1";
    w583 <= (others => '0') when w578(0) = '1' else (others => '1') when w582(0) = '1' else f_zx(w580, 8);
    w584 <= f_zx(n_sh_ys_d1, 9) + f_zx(n_sh_ys_d3, 9);
    w585 <= f_sx(n_sh_cs, 9) + f_sx(n_sh_cs_d4, 9);
    w586 <= n_sh_ys_d3 & "0";
    w587 <= f_zx(n_z_a, 10) + f_zx(w586, 10);
    w588 <= n_sh_cs_d3 & "0";
    w589 <= f_sx(n_z_ca, 10) + f_sx(w588, 10);
    w590 <= w589(9 downto 3);
    w591 <= f_sx(w590, 8);
    w592 <= n_z_s & "0";
    w593 <= f_zx(w592, 12) + f_zx(n_z_s, 12);
    w594 <= n_z_s(9 downto 1);
    w595 <= n_z_3 & "0";
    w596 <= w595 + f_zx(n_z_0, 13);
    w597 <= "1000000000";
    w598 <= w596 + f_zx(w597, 13);
    w599 <= w598(12 downto 3);
    w600 <= (0 => p_av(51));
    w601 <= "1000000";
    w602 <= w599 when w600(0) = '1' else f_zx(w601, 10);
    w603 <= n_xoxxxxxxxxxxx(0 downto 0);
    w604 <= f_sx(n_z_c_d2, 7) when w603(0) = '1' else f_sx(n_z_c_d1, 7);
    w605 <= f_sx(w604, 8);
    w606 <= w605(7 downto 7);
    w607 <= not w606;
    w608 <= w605(6 downto 0);
    w609 <= "0";
    w610 <= "0";
    w611 <= w607 & w608 & w609 & w610;
    w612 <= (0 => p_av(51));
    w613 <= "1000000000";
    w614 <= w611 when w612(0) = '1' else w613;
    w615 <= f_sx(n_z_c_d1, 7) when w603(0) = '1' else f_sx(n_z_c, 7);
    w616 <= f_sx(w615, 8);
    w617 <= w616(7 downto 7);
    w618 <= not w617;
    w619 <= w616(6 downto 0);
    w620 <= "0";
    w621 <= "0";
    w622 <= w618 & w619 & w620 & w621;
    w623 <= (0 => p_av(51));
    w624 <= "1000000000";
    w625 <= w622 when w623(0) = '1' else w624;

    p_pipe : process(clk)
    begin
        if rising_edge(clk) then
            if o_sh = '1' then p_sh <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_sy = '1' then p_sy <= f_put(c_a(17 downto 5), 11, 0); end if;
            if o_cam = '1' then p_cam <= f_put(c_a, 5, 0); end if;
            if o_a2 = '1' then p_a2 <= f_put(c_a, 16, 0); end if;
            if o_cu = '1' then p_cu <= f_put(c_a, 8, 0); end if;
            if o_cv = '1' then p_cv <= f_put(c_a, 9, 0); end if;
            if o_kt = '1' then p_kt <= f_put(c_a, 8, 0); end if;
            if o_fl = '1' then p_fl <= f_put(c_a(17 downto 2), 14, 0); end if;
            if o_hb = '1' then p_hb <= f_put(c_a, 8, 0); end if;
            if o_a4 = '1' then p_a4 <= f_put(c_a, 5, 0); end if;
            if o_wu = '1' then p_wu <= f_put(c_a, 8, 0); end if;
            if o_wv = '1' then p_wv <= f_put(c_a, 8, 0); end if;
            if o_lc = '1' then p_lc <= f_put(c_a, 13, 0); end if;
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
            if o_q_0 = '1' then r_q0 <= f_put(c_a, 22, 6); end if;
            if p_ax(6) = '1' then
                n_q <= n_q + f_sx(n_q_d, 22);
                if s_sd = '1' then n_q_d <= n_q_d + 16; elsif s_md = '1' then n_q_d <= n_q_d + 9; else n_q_d <= n_q_d + 4; end if;
            else
                n_q <= r_q0;
                if s_sd = '1' then n_q_d <= to_unsigned(16384 - 5776, 14); elsif s_md = '1' then n_q_d <= to_unsigned(16384 - 5769, 14); else n_q_d <= to_unsigned(16384 - 3844, 14); end if;
            end if;
            if o_r_0 = '1' then r_r0 <= f_put(c_a, 25, 7); end if;
            if o_r_s = '1' then r_r <= f_put(c_a, 25, 0); end if;
            if p_ax(6) = '1' then n_r <= n_r + r_r; else n_r <= r_r0; end if;
            n_x_my <= w56;
            n_x_mc <= w58;
            if o_p_0 = '1' then r_p0 <= f_put(c_a, 25, 7); end if;
            if o_p_s = '1' then r_p <= f_put(c_a, 25, 0); end if;
            if p_ax(7) = '1' then n_p <= n_p + r_p; else n_p <= r_p0; end if;
            n_rr <= w59;
            n_rr_d1 <= n_rr;
            n_rr_d2 <= n_rr_d1;
            n_rr_d3 <= n_rr_d2;
            n_rr_d4 <= n_rr_d3;
            n_rr_d5 <= n_rr_d4;
            n_rr_d6 <= n_rr_d5;
            n_rr_d7 <= n_rr_d6;
            n_rr_d8 <= n_rr_d7;
            n_rr_d9 <= n_rr_d8;
            n_rr_d10 <= n_rr_d9;
            n_rr_d11 <= n_rr_d10;
            n_rr_d12 <= n_rr_d11;
            n_rr_d13 <= n_rr_d12;
            n_rr_d14 <= n_rr_d13;
            n_rr_d15 <= n_rr_d14;
            n_qa <= w62;
            if p_ax(7) = '1' then
                n_xox <= n_xox + 1;
            else
                n_xox <= to_unsigned(2, 2);
            end if;
            n_nt <= w64;
            n_nt_d1 <= n_nt;
            n_nt_d2 <= n_nt_d1;
            n_nt_d3 <= n_nt_d2;
            n_nt_d4 <= n_nt_d3;
            n_nt_d5 <= n_nt_d4;
            n_nt_d6 <= n_nt_d5;
            n_nt_d7 <= n_nt_d6;
            n_nt_d8 <= n_nt_d7;
            n_nt_d9 <= n_nt_d8;
            n_nt_d10 <= n_nt_d9;
            n_nt_d11 <= n_nt_d10;
            n_nt_d12 <= n_nt_d11;
            n_nt_d13 <= n_nt_d12;
            n_nt_d14 <= n_nt_d13;
            n_nt_d15 <= n_nt_d14;
            if p_ax(7) = '1' then
                n_xoxx <= n_xoxx + 1;
            else
                n_xoxx <= to_unsigned(2, 2);
            end if;
            n_x_ty <= w68;
            n_x_tc <= w72;
            n_na <= w77;
            n_nc <= w85;
            n_x_wy <= w87;
            n_x_wc <= w89;
            n_nb <= w93;
            n_lb_x1 <= w108;
            n_lb_s1 <= w109;
            n_lb_s1_d1 <= n_lb_s1;
            n_lb_s1_d2 <= n_lb_s1_d1;
            n_la_x1 <= w124;
            n_la_s1 <= w125;
            n_la_s1_d1 <= n_la_s1;
            n_la_s1_d2 <= n_la_s1_d1;
            n_lb_x3 <= w141;
            n_lb_s3 <= w142;
            n_lb_s3_d1 <= n_lb_s3;
            n_la_x3 <= w158;
            n_la_s3 <= w159;
            n_la_s3_d1 <= n_la_s3;
            n_lb_x4 <= w167;
            n_lb_s4 <= w168;
            n_la_x4 <= w176;
            n_la_s4 <= w177;
            n_lb_k <= w180;
            n_lb_c <= w184;
            n_lb_v <= w187;
            n_lb_v_d1 <= n_lb_v;
            n_la_k <= w190;
            n_la_c <= w194;
            n_la_v <= w197;
            n_la_v_d1 <= n_la_v;
            n_lb_kc <= w198;
            n_la_kc <= w199;
            n_lb <= w201;
            n_lb_d1 <= n_lb;
            n_la <= w203;
            n_la_d1 <= n_la;
            n_la_d2 <= n_la_d1;
            n_la_d3 <= n_la_d2;
            n_la_d4 <= n_la_d3;
            n_la_d5 <= n_la_d4;
            n_la_d6 <= n_la_d5;
            if p_ax(15) = '1' then
                n_xoxxxx <= n_xoxxxx + 1;
            else
                n_xoxxxx <= to_unsigned(2, 2);
            end if;
            n_dt_d <= w204;
            n_dt <= w206;
            n_dt_d1 <= n_dt;
            n_dt_d2 <= n_dt_d1;
            n_dt_d3 <= n_dt_d2;
            n_dt_d4 <= n_dt_d3;
            n_dt_d5 <= n_dt_d4;
            n_an_m <= w213;
            n_an_m_d1 <= n_an_m;
            n_an_m_d2 <= n_an_m_d1;
            q_an_r <= unsigned(C_an_r(to_integer(w214)));
            n_an_r <= q_an_r;
            n_an_r_d1 <= n_an_r;
            n_an_i <= w217;
            if p_ax(21) = '1' then
                n_xoxxx <= n_xoxxx + 1;
            else
                n_xoxxx <= to_unsigned(2, 2);
            end if;
            n_du_d <= w218;
            n_an_q <= w221;
            n_du <= w223;
            n_an_t <= w233;
            n_gx <= w235;
            n_an <= w244;
            n_u0_0 <= w246;
            n_u0_1 <= w248;
            n_gi <= w251;
            n_u0 <= w254;
            n_v0_0 <= w256;
            n_v0_1 <= w258;
            n_v0_2 <= w260;
            n_v0_2_d1 <= n_v0_2;
            n_ge <= w261;
            n_ge_d1 <= n_ge;
            n_ge_d2 <= n_ge_d1;
            n_ge_d3 <= n_ge_d2;
            n_ge_d4 <= n_ge_d3;
            n_ge_d5 <= n_ge_d4;
            n_ge_d6 <= n_ge_d5;
            n_ge_d7 <= n_ge_d6;
            n_ge_d8 <= n_ge_d7;
            n_ge_d9 <= n_ge_d8;
            n_ge_d10 <= n_ge_d9;
            n_ge_d11 <= n_ge_d10;
            n_ge_d12 <= n_ge_d11;
            n_ge_d13 <= n_ge_d12;
            n_ge_d14 <= n_ge_d13;
            n_ge_d15 <= n_ge_d14;
            n_ge_d16 <= n_ge_d15;
            n_ge_d17 <= n_ge_d16;
            n_ge_d18 <= n_ge_d17;
            n_v0_s71 <= w263;
            n_tw_0 <= w267;
            n_tw_1 <= w269;
            n_u1 <= w273;
            n_u1_d1 <= n_u1;
            n_u1_d2 <= n_u1_d1;
            n_v0 <= w276;
            n_tw <= w279;
            n_v1 <= w283;
            if p_ax(27) = '1' then
                n_xoxxxxx <= n_xoxxxxx + 1;
            else
                n_xoxxxxx <= to_unsigned(2, 2);
            end if;
            if p_ax(27) = '1' then
                n_xoxxxxxx <= n_xoxxxxxx + 1;
            else
                n_xoxxxxxx <= to_unsigned(2, 2);
            end if;
            n_c_u <= w290;
            n_c_v <= w296;
            n_c_cu <= w303;
            n_c_cv <= w310;
            n_h <= w319;
            n_h_d1 <= n_h;
            n_h_d2 <= n_h_d1;
            n_h_d3 <= n_h_d2;
            n_h_d4 <= n_h_d3;
            n_h_d5 <= n_h_d4;
            n_h_d6 <= n_h_d5;
            n_nx <= w323;
            n_nx_d1 <= n_nx;
            n_nx_d2 <= n_nx_d1;
            n_nx_d3 <= n_nx_d2;
            n_nx_d4 <= n_nx_d3;
            n_nx_d5 <= n_nx_d4;
            n_nx_d6 <= n_nx_d5;
            n_nx_d7 <= n_nx_d6;
            n_nx_d8 <= n_nx_d7;
            n_nx_d9 <= n_nx_d8;
            n_nx_d10 <= n_nx_d9;
            n_nx_d11 <= n_nx_d10;
            n_nx_d12 <= n_nx_d11;
            n_nx_d13 <= n_nx_d12;
            n_fr <= w332;
            n_fr_d1 <= n_fr;
            n_fr_d2 <= n_fr_d1;
            n_fr_d3 <= n_fr_d2;
            n_fr_d4 <= n_fr_d3;
            n_fr_d5 <= n_fr_d4;
            n_fr_d6 <= n_fr_d5;
            n_fr_d7 <= n_fr_d6;
            n_fr_d8 <= n_fr_d7;
            n_fr_d9 <= n_fr_d8;
            n_fr_d10 <= n_fr_d9;
            n_fr_d11 <= n_fr_d10;
            n_fr_d12 <= n_fr_d11;
            n_fr_d13 <= n_fr_d12;
            n_fr_d14 <= n_fr_d13;
            n_sm <= w345;
            n_sm_d1 <= n_sm;
            n_sm_d2 <= n_sm_d1;
            n_sm_d3 <= n_sm_d2;
            n_sm_d4 <= n_sm_d3;
            n_sm_d5 <= n_sm_d4;
            n_sm_d6 <= n_sm_d5;
            n_sm_d7 <= n_sm_d6;
            n_sm_d8 <= n_sm_d7;
            n_sm_d9 <= n_sm_d8;
            n_sm_d10 <= n_sm_d9;
            n_sm_d11 <= n_sm_d10;
            n_sm_d12 <= n_sm_d11;
            n_sm_d13 <= n_sm_d12;
            n_c_ve <= w353;
            n_c_vo <= w355;
            n_c_vf <= w365;
            n_c_vf_d1 <= n_c_vf;
            n_c_vf_d2 <= n_c_vf_d1;
            n_c_vf_d3 <= n_c_vf_d2;
            n_c_vf_d4 <= n_c_vf_d3;
            n_c_vf_d5 <= n_c_vf_d4;
            n_c_vf_d6 <= n_c_vf_d5;
            n_c_ue <= w373;
            n_c_uo <= w375;
            n_c_uf <= w385;
            n_c_uf_d1 <= n_c_uf;
            n_c_uf_d2 <= n_c_uf_d1;
            n_c_uf_d3 <= n_c_uf_d2;
            n_c_qe <= w393;
            n_c_qo <= w395;
            n_c_qf <= w405;
            n_c_qf_d1 <= n_c_qf;
            n_c_qf_d2 <= n_c_qf_d1;
            n_c_qf_d3 <= n_c_qf_d2;
            n_c_qf_d4 <= n_c_qf_d3;
            n_c_qf_d5 <= n_c_qf_d4;
            n_c_qf_d6 <= n_c_qf_d5;
            n_c_pe <= w413;
            n_c_po <= w415;
            n_c_pf <= w425;
            n_c_pf_d1 <= n_c_pf;
            n_c_pf_d2 <= n_c_pf_d1;
            n_c_pf_d3 <= n_c_pf_d2;
            if p_ax(30) = '1' then
                n_xoxxxxxxx <= n_xoxxxxxxx + 1;
            else
                n_xoxxxxxxx <= to_unsigned(2, 2);
            end if;
            if h_s(0) = '0' then n_st00 <= unsigned(q_s00); end if;
            n_st00_d1 <= n_st00;
            n_st00_d2 <= n_st00_d1;
            if h_s(1) = '0' then n_st01 <= unsigned(q_s01); end if;
            if h_s(2) = '0' then n_st10 <= unsigned(q_s10); end if;
            n_st10_d1 <= n_st10;
            n_st10_d2 <= n_st10_d1;
            if h_s(3) = '0' then n_st11 <= unsigned(q_s11); end if;
            if h_c(0) = '0' and w426(0) = '1' then n_sc00 <= unsigned(q_c00(3 downto 0)); elsif h_c(0) = '0' and w426(0) = '0' then n_sc00 <= unsigned(q_c00(7 downto 4)); end if;
            n_sc00_d1 <= n_sc00;
            n_sc00_d2 <= n_sc00_d1;
            if h_c(1) = '0' and w426(0) = '1' then n_sc01 <= unsigned(q_c01(3 downto 0)); elsif h_c(1) = '0' and w426(0) = '0' then n_sc01 <= unsigned(q_c01(7 downto 4)); end if;
            if h_c(2) = '0' and w426(0) = '1' then n_sc10 <= unsigned(q_c10(3 downto 0)); elsif h_c(2) = '0' and w426(0) = '0' then n_sc10 <= unsigned(q_c10(7 downto 4)); end if;
            n_sc10_d1 <= n_sc10;
            n_sc10_d2 <= n_sc10_d1;
            if h_c(3) = '0' and w426(0) = '1' then n_sc11 <= unsigned(q_c11(3 downto 0)); elsif h_c(3) = '0' and w426(0) = '0' then n_sc11 <= unsigned(q_c11(7 downto 4)); end if;
            n_l_yd0 <= w427;
            n_l_yd1 <= w428;
            n_l_cd0 <= w429;
            n_l_cd1 <= w430;
            n_l_ym0 <= w432;
            n_l_ym1 <= w434;
            n_l_cm0 <= w436;
            n_l_cm1 <= w438;
            n_l_yh0 <= w441;
            n_l_yh0_d1 <= n_l_yh0;
            n_l_yh0_d2 <= n_l_yh0_d1;
            n_l_yh0_d3 <= n_l_yh0_d2;
            n_l_yh1 <= w444;
            n_l_ch0 <= w447;
            n_l_ch0_d1 <= n_l_ch0;
            n_l_ch0_d2 <= n_l_ch0_d1;
            n_l_ch0_d3 <= n_l_ch0_d2;
            n_l_ch1 <= w450;
            if p_ax(34) = '1' then
                n_xoxxxxxxxx <= n_xoxxxxxxxx + 1;
            else
                n_xoxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_l_ye <= w451;
            n_l_ce <= w452;
            n_zz <= w462;
            n_zl <= w472;
            n_l_yg_0 <= w474;
            n_l_yg_1 <= w476;
            n_l_cg_0 <= w478;
            n_l_cg_1 <= w480;
            n_ta_0 <= w484;
            n_ta_1 <= w486;
            n_tg_0 <= w491;
            n_tg_1 <= w493;
            n_l_yg <= w496;
            n_l_cg <= w499;
            n_ta <= w502;
            n_ta_d1 <= n_ta;
            n_tg <= w505;
            n_l_y <= w507;
            n_l_c <= w509;
            n_gy <= w511;
            n_a5 <= w513;
            n_ka_0 <= w515;
            n_ka_1 <= w517;
            n_kb_0 <= w519;
            n_kb_1 <= w521;
            n_yg_0 <= w523;
            n_yg_1 <= w525;
            n_ka <= w528;
            n_kb <= w531;
            n_yg <= w534;
            n_k1 <= w537;
            n_y1 <= w544;
            if p_ax(41) = '1' then
                n_xoxxxxxxxxxx <= n_xoxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_k1n <= w545;
            n_y2 <= w551;
            n_y2_d1 <= n_y2;
            if p_ax(42) = '1' then
                n_xoxxxxxxxxx <= n_xoxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_gs <= w554;
            n_gd <= w555;
            n_k2 <= w560;
            n_gg <= w562;
            n_gl <= n_gs;
            n_gl_d1 <= n_gl;
            n_gl_d2 <= n_gl_d1;
            n_sh_y_0 <= w565;
            n_sh_y_1 <= w567;
            n_sh_c_0 <= w569;
            n_sh_c_1 <= w571;
            n_sh_y <= w574;
            n_sh_c <= w577;
            n_sh_ys <= w583;
            n_sh_ys_d1 <= n_sh_ys;
            n_sh_ys_d2 <= n_sh_ys_d1;
            n_sh_ys_d3 <= n_sh_ys_d2;
            n_sh_cs <= n_sh_c;
            n_sh_cs_d1 <= n_sh_cs;
            n_sh_cs_d2 <= n_sh_cs_d1;
            n_sh_cs_d3 <= n_sh_cs_d2;
            n_sh_cs_d4 <= n_sh_cs_d3;
            n_z_a <= w584;
            n_z_ca <= w585;
            n_z_s <= w587;
            n_z_c <= w591;
            n_z_c_d1 <= n_z_c;
            n_z_c_d2 <= n_z_c_d1;
            n_z_3 <= w593;
            n_z_0 <= w594;
            if p_ax(51) = '1' then
                n_xoxxxxxxxxxxx <= n_xoxxxxxxxxxxx + 1;
            else
                n_xoxxxxxxxxxxx <= to_unsigned(2, 2);
            end if;
            n_oy <= w602;
            n_ou <= w614;
            n_ov <= w625;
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

end architecture siphon;
