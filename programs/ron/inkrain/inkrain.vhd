-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Ink Rain
-- Author:              czartroniks
--
-- A manga page in the rain. The camera's picture is printed as a page of ink: solid black where it is dark, dots in a screen at 45 degrees for the
-- tones between (large on the dark places, small on the light ones, bare paper above), a black outline along every edge, a border round the sheet. Over
-- the page falls rain drawn with the pen: slanted strokes in dashes that fall along themselves, black on the light places and paper-white on the dark
-- ones. Every stroke falls until the scene stops it (where the picture along it becomes something else than what it came through) and splashes there:
-- a little crown of short lines and drops that opens, and opens again.
--
-- A unit = a pixel of the 1080-line picture. Of the picture the program keeps 60 x 34 cells (45 x 34 on 4 : 3) of 32 x 32 units for the tracer, and for
-- the page two running averages of the light down every column of 2 units. Up to 256 strokes stand side by side, 17 units apart at 50 % of K1, all
-- leaning the same way. A tracer walks down one stroke after the other through the cells, field after field, and notes where it stops; between two
-- pictures every stop glides toward its newest find. A pixel belongs to the strip of its nearest stroke: it takes that stroke's dash and the splashes of
-- that stroke and its two neighbours on either side, two of them at a time.
--
--   p_tid     timing class from the timing ID: how large a pixel and a line are in units, the page's averages down the picture (r_pc)
--   p_gavid   generated avid (parity-locked start, fixed-width end)
--   p_in      input latch (U / V swapped here: inside, U is Cb and V is Cr), source, field start s_fld, counters
--   p_osc     the built-in picture for S11 = Osc: three smooth travelling waves, clipped into soft lights
--   p_rlv     a ring in block RAM carries picture, avid and syncs to the stages where they are needed (p_syn: from there on flip-flops)
--   p_row, p_sum, p_cel    the line in the rows of cells; running sums of 8 x 8 samples a cell; the finished row into the cells (p_rca, p_rce: their RAM)
--   p_cpu     a tiny processor, once a field: time, the knobs' numbers (how many strokes and how far apart, the slant with its gust, the fall, the pen's
--             thicknesses, the page's thresholds from the picture's own darkest and lightest cells). Its program is in this file, in the lines that
--             start with "--|"; the table r_pm below them is made from those lines. p_reg takes its results (p_rpm: the program's RAM)
--   p_trc     the tracer: one stroke through the cells to the first thing that is different; p_nxt: which stroke is next and where it starts
--   p_gld     once a field every stop glides toward its find; a stroke that met nothing takes the program's own ground (p_mrc: the stops' RAM, the
--             strokes' constants: fast or slow, the dashes' length and place, the splash's turn)
--   p_pgc     the page's columns: the two averages, the tone, the edge, solid black and the outline (p_rst: their RAM)
--   p_dot     the dots: where the pixel is in its cell along both diagonals, how far from the middle (p_rdt: a table), the dot; the page's ink in all
--   p_aav, p_cml, p_cma    the strips: where the line's first stroke is, which stroke a pixel belongs to and how far across its strip it is
--   p_ent     the stroke that comes into the window of five: how far above its stop this line is, the dash's place and thickness, the splash's turn
--   p_pix     the pixel: its stroke's ink; a splash folded onto four spokes (0, 22.5, 45, 67.5 degrees, mirrored): lines from R0 to R1, drops beyond
--   p_frm     the border: paper, then a line of ink
--   p_mix     ink over paper: the rain as the other tone, Negative, the inks and papers (a table), the rain's own colour with inks 4 and 5
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- Stages: 0 = data_in; the picture's light comes out of its ring at C_P - 4, the strips start at C_CA, the page's ink and the rain's meet at C_MX,
-- ink over paper is done at C_E, data_out = C_LAT.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture inkrain of program_top is

    constant C_P   : natural := 42;            -- the picture's light comes out of its ring at C_P - 4 .. (stages: 0 = data_in)
    constant C_E   : natural := C_P + 6;       -- ink over paper is done
    constant C_NE  : natural := 2;             -- splashes looked at for a pixel (1 or 2)
    constant C_MX  : natural := C_E - 3;       -- the page's ink and the rain's meet
    constant C_CB  : natural := C_MX - 8;      -- the pixel in its strip
    constant C_CA  : natural := C_CB - 7;      -- the same seven clocks ahead: the strokes' records are fetched
    constant C_LAT : natural := C_E + 4;       -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)

    ---------------------------------------------------------------------------
    -- Helpers
    ---------------------------------------------------------------------------
    -- a (signed) x g (unsigned), the full product: one add row per bit of g
    function f_mul(a : signed; g : unsigned) return signed is
        constant n : natural := a'length;
        constant m : natural := g'length;
        variable aa  : signed(n downto 0);
        variable gg  : unsigned(m - 1 downto 0);
        variable acc : signed(n downto 0);
        variable sh  : signed(n downto 0);
        variable p   : signed(n + m - 1 downto 0);
    begin
        aa  := resize(a, n + 1);
        gg  := g;
        acc := (others => '0');
        if gg(0) = '1' then
            acc := aa;
        end if;
        for k in 1 to m - 1 loop
            p(k - 1) := acc(0);
            sh := shift_right(acc, 1);
            if gg(k) = '1' then
                acc := sh + aa;
            else
                acc := sh;
            end if;
        end loop;
        p(n + m - 1 downto m - 1) := acc;
        return p;
    end function;

    -- an unsigned number with a zero in front, as a signed one
    function f_s(u : unsigned) return signed is
        variable v : unsigned(u'length downto 0);
    begin
        v := '0' & u;
        return signed(v);
    end function;

    -- 0 .. 63 -> its square / 32 (0 .. 124)
    function f_sq6(t : unsigned(5 downto 0)) return unsigned is
        type t_sq is array (0 to 63) of unsigned(6 downto 0);
        variable r : t_sq;
    begin
        for i in 0 to 63 loop
            r(i) := to_unsigned((i * i) / 32, 7);
        end loop;
        return r(to_integer(t));
    end function;

    -- a cell's place: 34 rows x 64 columns in 11 bits; the last two rows go where columns 60 .. 63 of the others would be
    function f_la(r, c : unsigned(5 downto 0)) return unsigned is
    begin
        if r(5) = '1' then
            return c(5 downto 1) & "1111" & r(0) & c(0);
        end if;
        return r(4 downto 0) & c;
    end function;

    -- the larger of two lengths and 3/8 of the smaller: how long the slanted line is
    function f_len(a, b : unsigned) return unsigned is
        variable mx, mn : unsigned(a'length - 1 downto 0);
    begin
        if a > b then mx := a; mn := b; else mx := b; mn := a; end if;
        return resize(mx, a'length + 1) + shift_right(mn, 2) + shift_right(mn, 3);
    end function;

    -- inks and papers: paper (Y / 4, Cb / 8, Cr / 8), then ink - paper (Y x 32 / 31, colours x 8 / 7). Place: ink (K5) & Newsprint & the rain's own colour
    -- (01: in the ink's place, 10: in the paper's)
    type t_pal is array (0 to 63) of std_logic_vector(44 downto 0);
    function f_palt return t_pal is
        variable r : t_pal := (others => (others => '0'));
        type t_c is array (0 to 2) of real;
        variable pa, ik, ir : t_c;
        variable y0, u0, v0, y1, u1, v1 : real;
        variable ink, rr : natural;
        variable own : boolean;
        procedure yuv(c : t_c; y, u, v : out real) is
            variable l : real;
        begin
            l := 0.299 * c(0) + 0.587 * c(1) + 0.114 * c(2);
            y := l * 1023.0;
            u := (c(2) - l) * 0.564 * 865.0;
            v := (c(0) - l) * 0.713 * 865.0;
        end procedure;
        function q(x : real; w : natural) return std_logic_vector is
        begin
            return std_logic_vector(to_signed(integer(x), w));              -- (to the nearest)
        end function;
    begin
        for i in 0 to 63 loop
            ink := i / 8;
            if ink > 4 then ink := 4; end if;
            rr  := i mod 4;
            own := false;
            if ((i / 4) mod 2) = 0 then
                pa := (0.965, 0.955, 0.93);
                ik := (0.045, 0.04, 0.05);
                case ink is
                    when 1      => ik := (0.04, 0.09, 0.40);
                    when 2      => ik := (0.28, 0.14, 0.06);
                    when others => null;
                end case;
            else                                                           -- Newsprint
                pa := (0.80, 0.76, 0.66);
                ik := (0.13, 0.12, 0.12);
                case ink is
                    when 1      => ik := (0.10, 0.16, 0.42);
                    when 2      => ik := (0.33, 0.19, 0.10);
                    when others => null;
                end case;
            end if;
            case ink is
                when 3      => ir := (0.08, 0.28, 0.85);  own := true;
                when 4      => ir := (0.86, 0.10, 0.07);  own := true;
                when others => ir := ik;
            end case;
            if own and rr = 1 then ik := ir; end if;
            if own and rr = 2 then pa := ir; end if;
            yuv(pa, y0, u0, v0);
            yuv(ik, y1, u1, v1);
            y0 := real(integer(y0 / 4.0));
            u0 := real(integer(u0 / 8.0));
            v0 := real(integer(v0 / 8.0));
            r(i) := q(y0, 9)(7 downto 0) & q(u0, 7) & q(v0, 7) & q((y1 / 4.0 - y0) * 32.0 / 31.0, 9) & q((u1 / 8.0 - u0) * 8.0 / 7.0, 7) & q((v1 / 8.0 - v0) * 8.0 / 7.0, 7);
        end loop;
        return r;
    end function;
    constant C_PAL : t_pal := f_palt;
    function f_pal(ink : unsigned(2 downto 0); news : std_logic; rain : std_logic_vector(1 downto 0)) return std_logic_vector is
        variable a : unsigned(5 downto 0);
    begin
        a := ink & news & unsigned(rain);
        return C_PAL(to_integer(a));
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r2k is array (0 to 2047) of std_logic_vector(15 downto 0);
    type t_r9  is array (0 to 511)  of std_logic_vector(15 downto 0);
    type t_r8  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_r1k is array (0 to 1023) of std_logic_vector(23 downto 0);
    type t_d1k is array (0 to 1023) of std_logic_vector(7 downto 0);
    constant C_PMA : natural := 9;                                                       -- the processor's memory: 2 ** C_PMA words
    type t_pm  is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    -- at power-up no stroke has a stop: all go to the bottom (2192 half units)
    function f_us return t_r8 is
        variable r : t_r8 := (others => (others => '0'));
    begin
        for i in 0 to 255 loop
            r(i) := std_logic_vector(to_unsigned(2192, 16));
        end loop;
        return r;
    end function;

    -- every stroke's own numbers, drawn by lot: 15 fast or slow, 14 .. 13 how long its dashes are, 12 .. 7 where they are, 6 .. 3 its splash's turn
    function f_hc return t_r8 is
        variable r : t_r8 := (others => (others => '0'));
        variable x : natural := 4711;
        variable a : natural;
    begin
        for i in 0 to 255 loop
            x := (x * 25173 + 13849) mod 65536;
            a := x / 256;
            x := (x * 25173 + 13849) mod 65536;
            r(i) := std_logic_vector(to_unsigned(a * 256 + x / 256, 16));
        end loop;
        return r;
    end function;

    -- how far a place is from the middle of its cell: both distances in 1/64 cell (5 bits each) -> 1/128 cell
    function f_dt return t_d1k is
        variable r : t_d1k := (others => (others => '0'));
        variable s, d : natural;
    begin
        for a in 0 to 31 loop
            for b in 0 to 31 loop
                s := (2 * a + 1) * (2 * a + 1) + (2 * b + 1) * (2 * b + 1);
                d := 0;
                while (d + 1) * (d + 1) <= s loop
                    d := d + 1;
                end loop;
                r(a * 32 + b) := std_logic_vector(to_unsigned(d, 8));
            end loop;
        end loop;
        return r;
    end function;

    signal r_lv : t_r8  := (others => (others => '0'));                    -- the live picture: light, avid, syncs
    signal r_lc : t_r8  := (others => (others => '0'));                    -- its colour
    signal r_ca : t_r8  := (others => (others => '0'));                    -- a cell row's running sums
    signal r_ce : t_r2k := (others => (others => '0'));                    -- the cells: Y 6 bits, Cb 5, Cr 5
    signal r_us : t_r8  := f_us;                                           -- the strokes' stops in use, half units
    signal r_fd : t_r8  := f_us;                                           -- the tracer's finds
    signal r_st : t_r1k := (others => (others => '0'));                   -- the page's columns: quick average 11 bits, slow one 12, light place
    constant r_dt : t_d1k := f_dt;                                         -- the dots: distance from a cell's middle
    constant r_hc : t_r8 := f_hc;                                          -- the strokes' own numbers
    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, three clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536;  mulq m: a = a x m / 32768 (a >= 0);  shr n;  jmp, jn (a < 0), jp (a >= 0);
    --   <name an input, >name an output;  m[x]: the index register's five bits are or-ed into the address, [b] only bit 0, [c] only bit 1
    --
    --| .in  k 0                 ; K1 .. K6, how far light and dark are apart (64 a step), P12: 32 a count
    --| .in  ft 8                ; sixtieths of a second in a field: 1 or 2
    --| .in  ql 9                ; the low half of the last product
    --| .in  a 10                ; the accumulator itself
    --| .in  lo 11               ; the darkest cell's light, 64 a step
    --| .in  dy 12               ; from line to line, 1/2048 units
    --| .in  sd 13               ; sign: 4 : 3
    --| .out x 8 4
    --| .out fc 8 1
    --| .out par 8 0             ; a number for the place the index register names
    --|
    --| start:  ld   fc                  ; time in sixtieths of a second
    --|         add  <ft
    --|         st   fc
    --|         st   >fc
    --| ; knobs: what is used (e) glides after a knob that is 4 or more counts away
    --|         ld   c7
    --| hold:   st   xv
    --|         st   >x
    --|         ld   <k[x]
    --|         sub  e[x]
    --|         st   t
    --|         sub  c128
    --|         jp   ho1
    --|         add  c256
    --|         jp   ho2
    --| ho1:    ld   t
    --|         shr  3
    --|         add  e[x]
    --|         st   e[x]
    --| ho2:    ld   xv
    --|         sub  one
    --|         jp   hold
    --| ; the darkest light glides too
    --|         ld   <lo
    --|         sub  log
    --|         shr  3
    --|         add  log
    --|         st   log
    --| ; how many: nn = 128 N, N = 52 + 122 K1, made odd; iv = 2 ** 20 / N, a step of Newton's a field; sp = 30720 / N, the spacing in 1/16 units
    --|         ld   e
    --|         mulq c15616
    --|         add  c6656
    --|         shr  1
    --|         add  <a
    --|         add  one
    --|         st   nn
    --|         mulq iv
    --|         st   t
    --|         ld   c4096
    --|         sub  t
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         st   u
    --|         ld   iv
    --|         mulq u
    --|         add  iv
    --|         st   iv
    --|         mulq c960
    --|         st   pv+5
    --| ; the slant: K2 - 1/2 (32736 = 1) and a gust, a slow swing (17 s) of x (1 - |x|), .015 + .05 P12 wide; for the tracer 3.13; from line to line in 1/1024 units
    --|         ld   gc
    --|         add  <ft
    --|         sub  c1024
    --|         jp   g1
    --|         add  c1024
    --| g1:     st   gc
    --|         sub  c512
    --|         st   t                   ; x: -512 .. 511
    --|         jp   g2
    --|         ld   zero
    --|         sub  t
    --| g2:     st   u
    --|         ld   c512
    --|         sub  u                   ; 512 - |x|
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         mul  t                   ; the swing: -128 .. 128
    --|         st   u
    --|         ld   e+7
    --|         mulq c1637
    --|         add  c491
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         mul  u
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  e+1
    --|         sub  c16368
    --|         st   sl
    --|         shr  2
    --|         st   pv+15
    --|         ld   <dy
    --|         mul  sl
    --|         st   pv+4
    --| ; the first pixel of the top line: N / 2 strips left of the middle (4 : 3: 3/8 N). i0 = 127 - whole strips, and the rest of a strip x sp
    --|         ld   <sd
    --|         jn   sd1
    --|         ld   nn
    --|         mul  c256
    --|         jmp  sd2
    --| sd1:    ld   nn
    --|         mul  c192
    --| sd2:    st   t
    --|         ld   c127
    --|         sub  t
    --|         st   pv+2
    --|         st   i0
    --|         ld   pv+5
    --|         shr  1
    --|         st   hs                  ; half a strip
    --|         ld   pv+5
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         st   u                   ; 32 sp
    --|         ld   zero
    --|         sub  <ql
    --|         mul  u
    --|         add  <a
    --|         st   pv+3
    --|         shr  6
    --|         st   e0
    --| ; the tracer's round: beyond the first and the last strip as many strokes as the slant brings into the picture (3 + N |slant| x .5625) on its side, 2 on the other
    --|         ld   sl
    --|         jp   r1
    --|         ld   zero
    --|         sub  sl
    --| r1:     mul  nn
    --|         mulq c288
    --|         add  c3
    --|         st   u
    --|         ld   sl
    --|         jn   r2
    --|         ld   u
    --|         jmp  r3
    --| r2:     ld   c2
    --| r3:     st   t
    --|         ld   i0
    --|         sub  t
    --|         st   pv+16
    --|         ld   t
    --|         mul  pv+5
    --|         ld   hs
    --|         sub  e0
    --|         sub  <ql
    --|         st   pv+18
    --|         ld   <sd
    --|         jn   sd3
    --|         ld   nn
    --|         shr  7
    --|         jmp  sd4
    --| sd3:    ld   nn
    --|         mul  c384
    --| sd4:    add  u
    --|         add  c3
    --|         st   pv+17
    --| ; the fall: 1/32 units a sixtieth, x (.12 + 1.2 K4 + 1.18 K4 K4); the fast strokes 1.75 times that
    --|         ld   e+3
    --|         mulq e+3
    --|         mulq c251
    --|         st   t
    --|         ld   e+3
    --|         mulq c256
    --|         add  t
    --|         add  c26
    --|         st   t
    --|         ld   <ft
    --|         sub  c2
    --|         jn   f1
    --|         ld   t
    --|         add  <a
    --|         st   t
    --| f1:     ld   vt
    --|         add  t
    --|         st   vt
    --|         shr  2
    --|         st   pv+6
    --|         ld   t
    --|         shr  2
    --|         st   u
    --|         ld   t
    --|         add  <a
    --|         sub  u
    --|         add  vf
    --|         st   vf
    --|         shr  2
    --|         st   pv+7
    --| ; the slider: the inked part of a dash (13 .. 58 of 64), where a splash's lines begin and end (1/4 units)
    --|         ld   e+7
    --|         mulq c45
    --|         add  c13
    --|         st   pv+8
    --|         ld   e+7
    --|         mulq c24
    --|         add  c8
    --|         st   pv+13
    --|         ld   e+7
    --|         mulq c96
    --|         add  c84
    --|         st   pv+14
    --| ; the pen: pf = (.5 + .5 K3 + K3 K3) / 2
    --|         ld   e+2
    --|         mulq e+2
    --|         shr  1
    --|         st   t
    --|         ld   e+2
    --|         shr  2
    --|         add  t
    --|         add  c8184
    --|         st   pf
    --|         mulq c30
    --|         st   pv+9
    --|         ld   pf
    --|         mulq c6
    --|         add  c3
    --|         add  one
    --|         st   pv+10
    --|         ld   pf
    --|         mulq c18
    --|         st   pv+11
    --|         sub  c15
    --|         jn   p1
    --|         ld   zero
    --| p1:     add  c15
    --|         st   pv+31
    --|         ld   pf
    --|         mulq c26
    --|         st   pv+12
    --| ; the tracer's numbers (camera strength on its gains)
    --|         ld   e+5
    --|         mulq c9
    --|         st   pv+21
    --|         ld   c4032
    --|         sub  e+6
    --|         st   u
    --|         mulq u
    --|         add  <a
    --|         add  <a
    --|         add  c563
    --|         mulq e+5
    --|         st   pv+20
    --| ; the ink
    --|         ld   e+4
    --|         mulq c5
    --|         st   pv+23
    --| ; outlines where an edge is more than 31 - 18 K3 (the pen); with the camera down none (255)
    --|         ld   e+2
    --|         mulq c18
    --|         add  c225
    --|         mulq e+5
    --|         st   t
    --|         ld   c255
    --|         sub  t
    --|         st   pv+27
    --| ; the dots: 453 - 260 K3 of 4096 a unit (cells of 6.4 .. 15 units), and a line
    --|         ld   e+2
    --|         mulq c260
    --|         st   t
    --|         ld   c453
    --|         sub  t
    --|         st   pv+28
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         mul  <dy
    --|         shr  1
    --|         st   pv+29
    --| ; the program's own ground, half units: below the picture with the camera up
    --|         ld   e+5
    --|         mulq c700
    --|         add  c1700
    --|         st   pv+22
    --| ; the page (light x 8): black below lo + bk x range, bk = .12 + .25 P12; a light place .17 of the range above that; small dots up to .34 above.
    --| ; With the camera down black and the dark places go and the small dots are everywhere
    --|         ld   e+7
    --|         shr  2
    --|         add  c3932
    --|         st   t
    --|         ld   e+6
    --|         mulq t
    --|         add  log
    --|         st   u
    --|         mulq e+5
    --|         shr  3
    --|         add  c8
    --|         st   pv+24
    --|         ld   e+6
    --|         mulq c5570
    --|         st   t
    --|         add  u
    --|         st   u
    --|         mulq e+5
    --|         shr  3
    --|         st   pv+25
    --|         ld   c4088
    --|         sub  u
    --|         sub  t
    --|         mulq e+5
    --|         st   t
    --|         ld   c4088
    --|         sub  t
    --|         shr  3
    --|         st   pv+26
    --| ; all numbers out, the highest place first
    --|         ld   c31
    --| out:    st   xv
    --|         st   >x
    --|         ld   pv[x]
    --|         st   >par
    --|         ld   xv
    --|         sub  one
    --|         jp   out
    --| halt:   jmp  halt
    --| .data
    --| .org 384
    --| pv:     0, 0, 0, 0, 0, 240, 0, 0, 40, 15, 3, 9, 13, 24, 140, 0
    --|         0, 255, 0, 120, 0, 0, 2400, 0, 110, 170, 240, 20, 323, 323, 0, 9
    --| e:      16368, 24224, 16368, 16368, 0, 32736, 2880, 19642
    --| .pool
    --| c7:     7
    --| one:    1
    --| zero:   0
    --| c2:     2
    --| c5:     5
    --| c6:     6
    --| c9:     9
    --| c13:    13
    --| c18:    18
    --| c24:    24
    --| c26:    26
    --| c30:    30
    --| c31:    31
    --| c45:    45
    --| c84:    84
    --| c8:     8
    --| c96:    96
    --| c127:   127
    --| c128:   128
    --| c288:   288
    --| c192:   192
    --| c251:   251
    --| c256:   256
    --| c384:   384
    --| c563:   563
    --| c960:   960
    --| c4032:  4032
    --| c4096:  4096
    --| c6656:  6656
    --| c8184:  8184
    --| c15616: 15616
    --| c16368: 16368
    --| fc:     2400
    --| iv:     8192
    --| vt:     0
    --| vf:     0
    --| t:      0
    --| u:      0
    --| xv:     0
    --| nn:     0
    --| sl:     0
    --| pf:     0
    --| i0:     0
    --| e0:     0
    --| hs:     0
    --| gc:     0
    --| log:    0
    --| c3:     3
    --| c15:    15
    --| c225:   225
    --| c255:   255
    --| c260:   260
    --| c453:   453
    --| c491:   491
    --| c512:   512
    --| c700:   700
    --| c1024:  1024
    --| c1637:  1637
    --| c1700:  1700
    --| c3932:  3932
    --| c4088:  4088
    --| c5570:  5570
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"014E",  -- 000 start  ld   fc                  ; time in sixtieths of a second
        x"1208",  -- 001        add  <ft
        x"814E",  -- 002        st   fc
        x"8302",  -- 003        st   >fc
        x"012E",  -- 004        ld   c7
        x"8154",  -- 005 hold   st   xv
        x"8310",  -- 006        st   >x
        x"0E00",  -- 007        ld   <k[x]
        x"3DA0",  -- 008        sub  e[x]
        x"8152",  -- 009        st   t
        x"3140",  -- 010        sub  c128
        x"E00E",  -- 011        jp   ho1
        x"1144",  -- 012        add  c256
        x"E012",  -- 013        jp   ho2
        x"0152",  -- 014 ho1    ld   t
        x"5006",  -- 015        shr  3
        x"1DA0",  -- 016        add  e[x]
        x"8DA0",  -- 017        st   e[x]
        x"0154",  -- 018 ho2    ld   xv
        x"312F",  -- 019        sub  one
        x"E005",  -- 020        jp   hold
        x"020B",  -- 021        ld   <lo
        x"315C",  -- 022        sub  log
        x"5006",  -- 023        shr  3
        x"115C",  -- 024        add  log
        x"815C",  -- 025        st   log
        x"01A0",  -- 026        ld   e
        x"614C",  -- 027        mulq c15616
        x"114A",  -- 028        add  c6656
        x"5002",  -- 029        shr  1
        x"120A",  -- 030        add  <a
        x"112F",  -- 031        add  one
        x"8155",  -- 032        st   nn
        x"614F",  -- 033        mulq iv
        x"8152",  -- 034        st   t
        x"0149",  -- 035        ld   c4096
        x"3152",  -- 036        sub  t
        x"120A",  -- 037        add  <a
        x"120A",  -- 038        add  <a
        x"120A",  -- 039        add  <a
        x"8153",  -- 040        st   u
        x"014F",  -- 041        ld   iv
        x"6153",  -- 042        mulq u
        x"114F",  -- 043        add  iv
        x"814F",  -- 044        st   iv
        x"6147",  -- 045        mulq c960
        x"8185",  -- 046        st   pv+5
        x"015B",  -- 047        ld   gc
        x"1208",  -- 048        add  <ft
        x"3166",  -- 049        sub  c1024
        x"E034",  -- 050        jp   g1
        x"1166",  -- 051        add  c1024
        x"815B",  -- 052 g1     st   gc
        x"3164",  -- 053        sub  c512
        x"8152",  -- 054        st   t                   ; x: -512 .. 511
        x"E03A",  -- 055        jp   g2
        x"0130",  -- 056        ld   zero
        x"3152",  -- 057        sub  t
        x"8153",  -- 058 g2     st   u
        x"0164",  -- 059        ld   c512
        x"3153",  -- 060        sub  u                   ; 512 - |x|
        x"120A",  -- 061        add  <a
        x"120A",  -- 062        add  <a
        x"120A",  -- 063        add  <a
        x"120A",  -- 064        add  <a
        x"120A",  -- 065        add  <a
        x"120A",  -- 066        add  <a
        x"120A",  -- 067        add  <a
        x"4152",  -- 068        mul  t                   ; the swing: -128 .. 128
        x"8153",  -- 069        st   u
        x"01A7",  -- 070        ld   e+7
        x"6167",  -- 071        mulq c1637
        x"1163",  -- 072        add  c491
        x"120A",  -- 073        add  <a
        x"120A",  -- 074        add  <a
        x"120A",  -- 075        add  <a
        x"120A",  -- 076        add  <a
        x"4153",  -- 077        mul  u
        x"120A",  -- 078        add  <a
        x"120A",  -- 079        add  <a
        x"120A",  -- 080        add  <a
        x"120A",  -- 081        add  <a
        x"120A",  -- 082        add  <a
        x"11A1",  -- 083        add  e+1
        x"314D",  -- 084        sub  c16368
        x"8156",  -- 085        st   sl
        x"5004",  -- 086        shr  2
        x"818F",  -- 087        st   pv+15
        x"020C",  -- 088        ld   <dy
        x"4156",  -- 089        mul  sl
        x"8184",  -- 090        st   pv+4
        x"020D",  -- 091        ld   <sd
        x"D060",  -- 092        jn   sd1
        x"0155",  -- 093        ld   nn
        x"4144",  -- 094        mul  c256
        x"C062",  -- 095        jmp  sd2
        x"0155",  -- 096 sd1    ld   nn
        x"4142",  -- 097        mul  c192
        x"8152",  -- 098 sd2    st   t
        x"013F",  -- 099        ld   c127
        x"3152",  -- 100        sub  t
        x"8182",  -- 101        st   pv+2
        x"8158",  -- 102        st   i0
        x"0185",  -- 103        ld   pv+5
        x"5002",  -- 104        shr  1
        x"815A",  -- 105        st   hs                  ; half a strip
        x"0185",  -- 106        ld   pv+5
        x"120A",  -- 107        add  <a
        x"120A",  -- 108        add  <a
        x"120A",  -- 109        add  <a
        x"120A",  -- 110        add  <a
        x"120A",  -- 111        add  <a
        x"8153",  -- 112        st   u                   ; 32 sp
        x"0130",  -- 113        ld   zero
        x"3209",  -- 114        sub  <ql
        x"4153",  -- 115        mul  u
        x"120A",  -- 116        add  <a
        x"8183",  -- 117        st   pv+3
        x"500C",  -- 118        shr  6
        x"8159",  -- 119        st   e0
        x"0156",  -- 120        ld   sl
        x"E07C",  -- 121        jp   r1
        x"0130",  -- 122        ld   zero
        x"3156",  -- 123        sub  sl
        x"4155",  -- 124 r1     mul  nn
        x"6141",  -- 125        mulq c288
        x"115D",  -- 126        add  c3
        x"8153",  -- 127        st   u
        x"0156",  -- 128        ld   sl
        x"D084",  -- 129        jn   r2
        x"0153",  -- 130        ld   u
        x"C085",  -- 131        jmp  r3
        x"0131",  -- 132 r2     ld   c2
        x"8152",  -- 133 r3     st   t
        x"0158",  -- 134        ld   i0
        x"3152",  -- 135        sub  t
        x"8190",  -- 136        st   pv+16
        x"0152",  -- 137        ld   t
        x"4185",  -- 138        mul  pv+5
        x"015A",  -- 139        ld   hs
        x"3159",  -- 140        sub  e0
        x"3209",  -- 141        sub  <ql
        x"8192",  -- 142        st   pv+18
        x"020D",  -- 143        ld   <sd
        x"D094",  -- 144        jn   sd3
        x"0155",  -- 145        ld   nn
        x"500E",  -- 146        shr  7
        x"C096",  -- 147        jmp  sd4
        x"0155",  -- 148 sd3    ld   nn
        x"4145",  -- 149        mul  c384
        x"1153",  -- 150 sd4    add  u
        x"115D",  -- 151        add  c3
        x"8191",  -- 152        st   pv+17
        x"01A3",  -- 153        ld   e+3
        x"61A3",  -- 154        mulq e+3
        x"6143",  -- 155        mulq c251
        x"8152",  -- 156        st   t
        x"01A3",  -- 157        ld   e+3
        x"6144",  -- 158        mulq c256
        x"1152",  -- 159        add  t
        x"1138",  -- 160        add  c26
        x"8152",  -- 161        st   t
        x"0208",  -- 162        ld   <ft
        x"3131",  -- 163        sub  c2
        x"D0A8",  -- 164        jn   f1
        x"0152",  -- 165        ld   t
        x"120A",  -- 166        add  <a
        x"8152",  -- 167        st   t
        x"0150",  -- 168 f1     ld   vt
        x"1152",  -- 169        add  t
        x"8150",  -- 170        st   vt
        x"5004",  -- 171        shr  2
        x"8186",  -- 172        st   pv+6
        x"0152",  -- 173        ld   t
        x"5004",  -- 174        shr  2
        x"8153",  -- 175        st   u
        x"0152",  -- 176        ld   t
        x"120A",  -- 177        add  <a
        x"3153",  -- 178        sub  u
        x"1151",  -- 179        add  vf
        x"8151",  -- 180        st   vf
        x"5004",  -- 181        shr  2
        x"8187",  -- 182        st   pv+7
        x"01A7",  -- 183        ld   e+7
        x"613B",  -- 184        mulq c45
        x"1135",  -- 185        add  c13
        x"8188",  -- 186        st   pv+8
        x"01A7",  -- 187        ld   e+7
        x"6137",  -- 188        mulq c24
        x"113D",  -- 189        add  c8
        x"818D",  -- 190        st   pv+13
        x"01A7",  -- 191        ld   e+7
        x"613E",  -- 192        mulq c96
        x"113C",  -- 193        add  c84
        x"818E",  -- 194        st   pv+14
        x"01A2",  -- 195        ld   e+2
        x"61A2",  -- 196        mulq e+2
        x"5002",  -- 197        shr  1
        x"8152",  -- 198        st   t
        x"01A2",  -- 199        ld   e+2
        x"5004",  -- 200        shr  2
        x"1152",  -- 201        add  t
        x"114B",  -- 202        add  c8184
        x"8157",  -- 203        st   pf
        x"6139",  -- 204        mulq c30
        x"8189",  -- 205        st   pv+9
        x"0157",  -- 206        ld   pf
        x"6133",  -- 207        mulq c6
        x"115D",  -- 208        add  c3
        x"112F",  -- 209        add  one
        x"818A",  -- 210        st   pv+10
        x"0157",  -- 211        ld   pf
        x"6136",  -- 212        mulq c18
        x"818B",  -- 213        st   pv+11
        x"315E",  -- 214        sub  c15
        x"D0D9",  -- 215        jn   p1
        x"0130",  -- 216        ld   zero
        x"115E",  -- 217 p1     add  c15
        x"819F",  -- 218        st   pv+31
        x"0157",  -- 219        ld   pf
        x"6138",  -- 220        mulq c26
        x"818C",  -- 221        st   pv+12
        x"01A5",  -- 222        ld   e+5
        x"6134",  -- 223        mulq c9
        x"8195",  -- 224        st   pv+21
        x"0148",  -- 225        ld   c4032
        x"31A6",  -- 226        sub  e+6
        x"8153",  -- 227        st   u
        x"6153",  -- 228        mulq u
        x"120A",  -- 229        add  <a
        x"120A",  -- 230        add  <a
        x"1146",  -- 231        add  c563
        x"61A5",  -- 232        mulq e+5
        x"8194",  -- 233        st   pv+20
        x"01A4",  -- 234        ld   e+4
        x"6132",  -- 235        mulq c5
        x"8197",  -- 236        st   pv+23
        x"01A2",  -- 237        ld   e+2
        x"6136",  -- 238        mulq c18
        x"115F",  -- 239        add  c225
        x"61A5",  -- 240        mulq e+5
        x"8152",  -- 241        st   t
        x"0160",  -- 242        ld   c255
        x"3152",  -- 243        sub  t
        x"819B",  -- 244        st   pv+27
        x"01A2",  -- 245        ld   e+2
        x"6161",  -- 246        mulq c260
        x"8152",  -- 247        st   t
        x"0162",  -- 248        ld   c453
        x"3152",  -- 249        sub  t
        x"819C",  -- 250        st   pv+28
        x"120A",  -- 251        add  <a
        x"120A",  -- 252        add  <a
        x"120A",  -- 253        add  <a
        x"120A",  -- 254        add  <a
        x"120A",  -- 255        add  <a
        x"120A",  -- 256        add  <a
        x"420C",  -- 257        mul  <dy
        x"5002",  -- 258        shr  1
        x"819D",  -- 259        st   pv+29
        x"01A5",  -- 260        ld   e+5
        x"6165",  -- 261        mulq c700
        x"1168",  -- 262        add  c1700
        x"8196",  -- 263        st   pv+22
        x"01A7",  -- 264        ld   e+7
        x"5004",  -- 265        shr  2
        x"1169",  -- 266        add  c3932
        x"8152",  -- 267        st   t
        x"01A6",  -- 268        ld   e+6
        x"6152",  -- 269        mulq t
        x"115C",  -- 270        add  log
        x"8153",  -- 271        st   u
        x"61A5",  -- 272        mulq e+5
        x"5006",  -- 273        shr  3
        x"113D",  -- 274        add  c8
        x"8198",  -- 275        st   pv+24
        x"01A6",  -- 276        ld   e+6
        x"616B",  -- 277        mulq c5570
        x"8152",  -- 278        st   t
        x"1153",  -- 279        add  u
        x"8153",  -- 280        st   u
        x"61A5",  -- 281        mulq e+5
        x"5006",  -- 282        shr  3
        x"8199",  -- 283        st   pv+25
        x"016A",  -- 284        ld   c4088
        x"3153",  -- 285        sub  u
        x"3152",  -- 286        sub  t
        x"61A5",  -- 287        mulq e+5
        x"8152",  -- 288        st   t
        x"016A",  -- 289        ld   c4088
        x"3152",  -- 290        sub  t
        x"5006",  -- 291        shr  3
        x"819A",  -- 292        st   pv+26
        x"013A",  -- 293        ld   c31
        x"8154",  -- 294 out    st   xv
        x"8310",  -- 295        st   >x
        x"0D80",  -- 296        ld   pv[x]
        x"8301",  -- 297        st   >par
        x"0154",  -- 298        ld   xv
        x"312F",  -- 299        sub  one
        x"E126",  -- 300        jp   out
        x"C12D",  -- 301 halt   jmp  halt
        x"0007",  -- 302 c7     7
        x"0001",  -- 303 one    1
        x"0000",  -- 304 zero   0
        x"0002",  -- 305 c2     2
        x"0005",  -- 306 c5     5
        x"0006",  -- 307 c6     6
        x"0009",  -- 308 c9     9
        x"000D",  -- 309 c13    13
        x"0012",  -- 310 c18    18
        x"0018",  -- 311 c24    24
        x"001A",  -- 312 c26    26
        x"001E",  -- 313 c30    30
        x"001F",  -- 314 c31    31
        x"002D",  -- 315 c45    45
        x"0054",  -- 316 c84    84
        x"0008",  -- 317 c8     8
        x"0060",  -- 318 c96    96
        x"007F",  -- 319 c127   127
        x"0080",  -- 320 c128   128
        x"0120",  -- 321 c288   288
        x"00C0",  -- 322 c192   192
        x"00FB",  -- 323 c251   251
        x"0100",  -- 324 c256   256
        x"0180",  -- 325 c384   384
        x"0233",  -- 326 c563   563
        x"03C0",  -- 327 c960   960
        x"0FC0",  -- 328 c4032  4032
        x"1000",  -- 329 c4096  4096
        x"1A00",  -- 330 c6656  6656
        x"1FF8",  -- 331 c8184  8184
        x"3D00",  -- 332 c15616 15616
        x"3FF0",  -- 333 c16368 16368
        x"0960",  -- 334 fc     2400
        x"2000",  -- 335 iv     8192
        x"0000",  -- 336 vt     0
        x"0000",  -- 337 vf     0
        x"0000",  -- 338 t      0
        x"0000",  -- 339 u      0
        x"0000",  -- 340 xv     0
        x"0000",  -- 341 nn     0
        x"0000",  -- 342 sl     0
        x"0000",  -- 343 pf     0
        x"0000",  -- 344 i0     0
        x"0000",  -- 345 e0     0
        x"0000",  -- 346 hs     0
        x"0000",  -- 347 gc     0
        x"0000",  -- 348 log    0
        x"0003",  -- 349 c3     3
        x"000F",  -- 350 c15    15
        x"00E1",  -- 351 c225   225
        x"00FF",  -- 352 c255   255
        x"0104",  -- 353 c260   260
        x"01C5",  -- 354 c453   453
        x"01EB",  -- 355 c491   491
        x"0200",  -- 356 c512   512
        x"02BC",  -- 357 c700   700
        x"0400",  -- 358 c1024  1024
        x"0665",  -- 359 c1637  1637
        x"06A4",  -- 360 c1700  1700
        x"0F5C",  -- 361 c3932  3932
        x"0FF8",  -- 362 c4088  4088
        x"15C2",  -- 363 c5570  5570
        x"0000",  -- 364
        x"0000",  -- 365
        x"0000",  -- 366
        x"0000",  -- 367
        x"0000",  -- 368
        x"0000",  -- 369
        x"0000",  -- 370
        x"0000",  -- 371
        x"0000",  -- 372
        x"0000",  -- 373
        x"0000",  -- 374
        x"0000",  -- 375
        x"0000",  -- 376
        x"0000",  -- 377
        x"0000",  -- 378
        x"0000",  -- 379
        x"0000",  -- 380
        x"0000",  -- 381
        x"0000",  -- 382
        x"0000",  -- 383
        x"0000",  -- 384 pv     0, 0, 0, 0, 0, 240, 0, 0, 40, 15, 3, 9, 13, 24, 140, 0
        x"0000",  -- 385        0, 0, 0, 0, 0, 240, 0, 0, 40, 15, 3, 9, 13, 24, 140, 0
        x"0000",  -- 386        0, 0, 0, 0, 0, 240, 0, 0, 40, 15, 3, 9, 13, 24, 140, 0
        x"0000",  -- 387        0, 0, 0, 0, 0, 240, 0, 0, 40, 15, 3, 9, 13, 24, 140, 0
        x"0000",  -- 388        0, 0, 0, 0, 0, 240, 0, 0, 40, 15, 3, 9, 13, 24, 140, 0
        x"00F0",  -- 389        0, 0, 0, 0, 0, 240, 0, 0, 40, 15, 3, 9, 13, 24, 140, 0
        x"0000",  -- 390        0, 0, 0, 0, 0, 240, 0, 0, 40, 15, 3, 9, 13, 24, 140, 0
        x"0000",  -- 391        0, 0, 0, 0, 0, 240, 0, 0, 40, 15, 3, 9, 13, 24, 140, 0
        x"0028",  -- 392        0, 0, 0, 0, 0, 240, 0, 0, 40, 15, 3, 9, 13, 24, 140, 0
        x"000F",  -- 393        0, 0, 0, 0, 0, 240, 0, 0, 40, 15, 3, 9, 13, 24, 140, 0
        x"0003",  -- 394        0, 0, 0, 0, 0, 240, 0, 0, 40, 15, 3, 9, 13, 24, 140, 0
        x"0009",  -- 395        0, 0, 0, 0, 0, 240, 0, 0, 40, 15, 3, 9, 13, 24, 140, 0
        x"000D",  -- 396        0, 0, 0, 0, 0, 240, 0, 0, 40, 15, 3, 9, 13, 24, 140, 0
        x"0018",  -- 397        0, 0, 0, 0, 0, 240, 0, 0, 40, 15, 3, 9, 13, 24, 140, 0
        x"008C",  -- 398        0, 0, 0, 0, 0, 240, 0, 0, 40, 15, 3, 9, 13, 24, 140, 0
        x"0000",  -- 399        0, 0, 0, 0, 0, 240, 0, 0, 40, 15, 3, 9, 13, 24, 140, 0
        x"0000",  -- 400        0, 255, 0, 120, 0, 0, 2400, 0, 110, 170, 240, 20, 323, 323, 0, 9
        x"00FF",  -- 401        0, 255, 0, 120, 0, 0, 2400, 0, 110, 170, 240, 20, 323, 323, 0, 9
        x"0000",  -- 402        0, 255, 0, 120, 0, 0, 2400, 0, 110, 170, 240, 20, 323, 323, 0, 9
        x"0078",  -- 403        0, 255, 0, 120, 0, 0, 2400, 0, 110, 170, 240, 20, 323, 323, 0, 9
        x"0000",  -- 404        0, 255, 0, 120, 0, 0, 2400, 0, 110, 170, 240, 20, 323, 323, 0, 9
        x"0000",  -- 405        0, 255, 0, 120, 0, 0, 2400, 0, 110, 170, 240, 20, 323, 323, 0, 9
        x"0960",  -- 406        0, 255, 0, 120, 0, 0, 2400, 0, 110, 170, 240, 20, 323, 323, 0, 9
        x"0000",  -- 407        0, 255, 0, 120, 0, 0, 2400, 0, 110, 170, 240, 20, 323, 323, 0, 9
        x"006E",  -- 408        0, 255, 0, 120, 0, 0, 2400, 0, 110, 170, 240, 20, 323, 323, 0, 9
        x"00AA",  -- 409        0, 255, 0, 120, 0, 0, 2400, 0, 110, 170, 240, 20, 323, 323, 0, 9
        x"00F0",  -- 410        0, 255, 0, 120, 0, 0, 2400, 0, 110, 170, 240, 20, 323, 323, 0, 9
        x"0014",  -- 411        0, 255, 0, 120, 0, 0, 2400, 0, 110, 170, 240, 20, 323, 323, 0, 9
        x"0143",  -- 412        0, 255, 0, 120, 0, 0, 2400, 0, 110, 170, 240, 20, 323, 323, 0, 9
        x"0143",  -- 413        0, 255, 0, 120, 0, 0, 2400, 0, 110, 170, 240, 20, 323, 323, 0, 9
        x"0000",  -- 414        0, 255, 0, 120, 0, 0, 2400, 0, 110, 170, 240, 20, 323, 323, 0, 9
        x"0009",  -- 415        0, 255, 0, 120, 0, 0, 2400, 0, 110, 170, 240, 20, 323, 323, 0, 9
        x"3FF0",  -- 416 e      16368, 24224, 16368, 16368, 0, 32736, 2880, 19642
        x"5EA0",  -- 417        16368, 24224, 16368, 16368, 0, 32736, 2880, 19642
        x"3FF0",  -- 418        16368, 24224, 16368, 16368, 0, 32736, 2880, 19642
        x"3FF0",  -- 419        16368, 24224, 16368, 16368, 0, 32736, 2880, 19642
        x"0000",  -- 420        16368, 24224, 16368, 16368, 0, 32736, 2880, 19642
        x"7FE0",  -- 421        16368, 24224, 16368, 16368, 0, 32736, 2880, 19642
        x"0B40",  -- 422        16368, 24224, 16368, 16368, 0, 32736, 2880, 19642
        x"4CBA",  -- 423        16368, 24224, 16368, 16368, 0, 32736, 2880, 19642
        others => x"0000"
        -- >>>
    );
    ---------------------------------------------------------------------------
    attribute no_rw_check : boolean;
    attribute no_rw_check of r_lv : signal is true;
    attribute no_rw_check of r_lc : signal is true;
    attribute no_rw_check of r_ca : signal is true;
    attribute no_rw_check of r_ce : signal is true;
    attribute no_rw_check of r_us : signal is true;
    attribute no_rw_check of r_fd : signal is true;
    attribute no_rw_check of r_pm : signal is true;
    attribute no_rw_check of r_st : signal is true;
    signal s_lvq, s_lcq, s_caq, s_ceq, s_usq, s_fdq, s_hcq, s_pmq : std_logic_vector(15 downto 0) := (others => '0');

    -- timing class
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";            -- lines a frame: 1080 / 720 / 576 / 480
    signal s_sd, s_one : std_logic := '0';                           -- 4 : 3; one colour a field (480i, 576i)
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
    signal s_vstep : unsigned(2 downto 0) := "010";                  -- units a pixel, in halves
    signal s_hs   : unsigned(3 downto 0) := "0100";                  -- 1/128 cells a pixel
    signal k_dl   : unsigned(5 downto 0) := to_unsigned(8, 6);       -- 1/8 units a line
    signal s_lc   : unsigned(5 downto 0) := to_unsigned(59, 6);      -- the last column of cells

    -- generated avid
    signal g_hsq, g_hsr, g_avq : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_go, g_end : std_logic;
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(1 downto 0) := (others => '0');

    -- input
    signal s1_y, s3_y : unsigned(9 downto 0) := (others => '0');
    signal s1_c, s2_c : std_logic_vector(8 downto 0) := (others => '0');   -- colour, signed, Cb and Cr by turns
    signal s_par, s1_p, s3_av : std_logic := '0';
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '0');        -- the pixel at stage 3
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11
    signal s_pt : std_logic;                                         -- S7 Falls Through
    signal s_px   : unsigned(5 downto 0);                            -- a pixel's width, 1/16 units

    -- Osc
    signal o_ph   : unsigned(1 downto 0) := "00";
    signal o_vx   : unsigned(12 downto 0) := (others => '0');
    signal o_nx   : unsigned(12 downto 0);
    signal o_ra, o_rb, o_op : unsigned(11 downto 0) := (others => '0');
    signal o_t    : unsigned(5 downto 0) := (others => '0');
    signal o_n    : std_logic := '0';
    signal o_s    : signed(7 downto 0) := (others => '0');
    signal o_acc  : signed(10 downto 0) := (others => '0');
    signal o_r    : unsigned(7 downto 0) := (others => '0');
    signal o_a8   : signed(7 downto 0) := (others => '0');
    signal o_ma, o_mb : unsigned(7 downto 0) := (others => '0');
    signal o_ok   : std_logic := '0';
    signal s4_oy  : unsigned(7 downto 0) := to_unsigned(16, 8);
    signal s4_ou, s4_ov : signed(7 downto 0) := (others => '0');

    -- the rings' way out
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_P - 4) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto C_P + 4) := (others => '1');
    signal s_hq   : std_logic := '1';
    signal l0_y, l1_y : unsigned(9 downto 0) := (others => '0');

    -- rows of cells, lines
    signal k_cv, k_le, k_sm : std_logic := '0';
    signal k_d    : unsigned(13 downto 0) := (others => '0');
    signal k_th   : unsigned(7 downto 0) := to_unsigned(32, 8);
    signal k_n    : unsigned(3 downto 0) := (others => '0');
    signal k_cr   : unsigned(5 downto 0) := (others => '0');

    -- cells coming in
    signal h_x    : unsigned(12 downto 0) := (others => '0');
    signal h_o : std_logic := '0';
    signal h_tk   : std_logic_vector(9 downto 1) := (others => '0');
    signal h_fl   : std_logic_vector(8 downto 1) := (others => '0');
    signal h_g, h_gw : unsigned(5 downto 0) := (others => '0');
    signal h_a    : unsigned(10 downto 0) := (others => '0');
    signal h_sy   : unsigned(13 downto 0) := (others => '0');
    signal h_su, h_sv : signed(12 downto 0) := (others => '0');
    signal h_c    : signed(8 downto 0) := (others => '0');
    signal h_q    : signed(15 downto 0) := (others => '0');
    signal s_caa, s_cwa : unsigned(7 downto 0) := (others => '0');
    signal s_cwd  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_cwe  : std_logic := '0';

    -- a finished row
    signal u_cv   : std_logic := '0';
    signal s_cew  : std_logic;
    signal u_sa   : unsigned(7 downto 0);
    signal u_z    : unsigned(2 downto 0) := (others => '0');
    signal u_c, u_wr, u_lo, u_hi : unsigned(5 downto 0) := (others => '0');
    signal u_wa   : unsigned(10 downto 0) := (others => '0');
    signal u_wd   : std_logic_vector(15 downto 0) := (others => '0');

    -- avid of every stage
    signal a_av   : std_logic_vector(C_E downto 3) := (others => '0');

    -- the processor's numbers
    signal r_sp   : unsigned(9 downto 0) := to_unsigned(240, 10);     -- from stroke to stroke, 1/16 units
    signal r_dsl  : signed(12 downto 0) := (others => '0');           -- the strokes' step to the right from line to line, 1/1024 units
    signal r_vt0, r_vt1 : unsigned(13 downto 0) := (others => '0');   -- how far the rain has fallen, 1/8 units: the slow strokes, the fast ones
    signal r_dty  : unsigned(5 downto 0) := to_unsigned(40, 6);       -- the inked part of a dash's turn, of 64
    signal r_wg   : unsigned(4 downto 0) := to_unsigned(15, 5);       -- how fast a dash grows thicker
    signal r_w0   : unsigned(3 downto 0) := to_unsigned(7, 4);        -- its thickness at the top, 1/8 units (half of it)
    signal r_tl, r_td : unsigned(4 downto 0) := to_unsigned(9, 5);    -- a splash's lines and drops: half their thickness
    signal r_ra, r_rb : unsigned(7 downto 0) := to_unsigned(24, 8);   -- where a splash's lines begin and end at first, 1/4 units
    signal r_tsl  : signed(15 downto 0) := (others => '0');           -- the slope for the tracer, 3.13
    signal r_ni, r_nn : unsigned(7 downto 0) := (others => '0');      -- the first stroke to trace, how many more
    signal r_nx   : signed(16 downto 0) := (others => '0');           -- where the first one starts, 1/16 units
    signal r_g0   : unsigned(11 downto 0) := (others => '1');         -- the ground of its own, half units
    signal s_ink  : unsigned(2 downto 0) := "000";                    -- K5

    -- the strips
    signal l_ph   : std_logic_vector(2 downto 0) := "000";
    signal l_w, l_t : signed(17 downto 0) := (others => '0');
    signal l_i    : unsigned(7 downto 0) := (others => '0');          -- the strip of the line's first pixel
    signal l_e    : unsigned(15 downto 0);                            -- how far inside it that pixel is, 1/1024 units
    signal a_st   : std_logic := '0';
    signal a_i    : unsigned(7 downto 0) := (others => '0');
    signal a_e, b_e : unsigned(9 downto 0) := (others => '0');
    signal a_sd   : std_logic_vector(5 downto 0) := (others => '0');

    -- a stroke on its way into the window
    signal w1_h   : unsigned(11 downto 0) := (others => '0');
    signal w1_c   : std_logic_vector(15 downto 0) := (others => '0');
    signal w2_vy  : signed(14 downto 0) := (others => '0');
    signal w2_ns, w3_ab, w3_ac, w4_ab, w4_ac, w4_on, w5_ac, w5_on : std_logic := '0';
    signal w2_yt  : unsigned(13 downto 0) := (others => '0');
    signal w2_sp, w3_sp, w4_sp, w5_sp : unsigned(3 downto 0) := (others => '0');
    signal w2_c   : std_logic_vector(7 downto 0) := (others => '0');
    signal w3_vy, w4_vy, w5_vy : unsigned(7 downto 0) := (others => '0');
    signal w3_dp  : unsigned(5 downto 0) := (others => '0');
    signal w4_pl  : signed(9 downto 0) := (others => '0');
    signal w4_pq  : signed(8 downto 0) := (others => '0');
    signal w5_hw  : unsigned(5 downto 0) := (others => '0');

    -- the window: five strokes round the pixel (2 = its own)
    type t_n8 is array (0 to 4) of unsigned(7 downto 0);
    type t_n4 is array (0 to 4) of unsigned(3 downto 0);
    type t_n6 is array (0 to 2) of unsigned(5 downto 0);
    signal n_ac   : std_logic_vector(4 downto 0) := (others => '0');
    signal n_vy   : t_n8 := (others => (others => '0'));
    signal n_sp   : t_n4 := (others => (others => '0'));
    signal n_on   : std_logic_vector(2 downto 0) := (others => '0');
    signal n_hw   : t_n6 := (others => (others => '0'));

    -- the pixel: its stroke
    signal c1_on, c2_on : std_logic := '0';
    signal c1_hw  : unsigned(5 downto 0) := (others => '0');
    signal c2_t   : signed(9 downto 0) := (others => '0');
    type t_d4 is array (3 to 7) of unsigned(3 downto 0);
    signal c_sk   : t_d4 := (others => (others => '0'));

    -- the splashes
    type t_e3  is array (0 to C_NE - 1) of std_logic_vector(2 downto 0);
    type t_e4  is array (0 to C_NE - 1) of unsigned(3 downto 0);
    type t_e5  is array (0 to C_NE - 1) of unsigned(4 downto 0);
    type t_e8  is array (0 to C_NE - 1) of unsigned(7 downto 0);
    type t_e9  is array (0 to C_NE - 1) of unsigned(8 downto 0);
    type t_e10 is array (0 to C_NE - 1) of unsigned(9 downto 0);
    signal q1_en, q2_en, q3_en, q4_en, q5_en, q3_s, q4_s, q4_sp, q5_sp, q6_sp, q5_gl, q6_gl, q5_dr, q6_on : std_logic_vector(C_NE - 1 downto 0) := (others => '0');
    signal q1_k   : t_e3 := (others => "000");
    signal q1_vy, q2_vy, q2_ax, q3_mx, q3_mn, q4_mx, q4_mn, q4_x58, q4_r0, q4_r1 : t_e8 := (others => (others => '0'));
    signal q1_sp, q2_sp, q3_sp, q7_c : t_e4 := (others => (others => '0'));
    signal q4_m15, q4_r, q5_a, q5_b : t_e9 := (others => (others => '0'));
    signal q4_m5  : t_e10 := (others => (others => '0'));
    signal q6_ad  : t_e5 := (others => (others => '0'));
    signal k_tla, k_tlb, k_tda, k_tdb : unsigned(5 downto 0);
    signal c1_ab  : unsigned(9 downto 0) := (others => '0');
    signal r_dr   : unsigned(3 downto 0) := to_unsigned(9, 4);        -- the drops' half size along the radius, 1/4 units
    signal m_st   : unsigned(3 downto 0) := (others => '0');          -- rain's ink at C_MX, 0 .. 8

    -- the page (i_k: ink 0 .. 31, i_tn: a light place) at C_MX
    signal i_k    : unsigned(4 downto 0) := (others => '0');
    signal i_tn   : std_logic := '0';
    signal s_stq, s_stw : std_logic_vector(23 downto 0) := (others => '0');
    signal s_swe  : std_logic := '0';
    signal s_dtq  : std_logic_vector(7 downto 0) := (others => '0');
    signal pg_cx  : unsigned(11 downto 0) := (others => '0');
    signal pg_wa  : unsigned(9 downto 0) := (others => '0');
    signal pg_e   : std_logic_vector(4 downto 0) := (others => '0');
    signal pg_c0, pg_c1, pg_c2, pg_c3, pg_c4, pg_l0, pg_sn, pg_qt, pg_qt1, pg_qt2, pg_qt3, pg_tn, pg_sm : std_logic := '0';
    signal pg_h   : unsigned(11 downto 0) := (others => '0');
    signal pg_qa, pg_an, pg_ad : unsigned(10 downto 0) := (others => '0');
    signal pg_qb, pg_qb1, pg_bn, pg_t : unsigned(11 downto 0) := (others => '0');
    signal pg_h0, pg_h1, pg_h2, pg_h3 : unsigned(8 downto 0) := (others => '0');
    signal pg_gx, pg_gy, pg_g1, pg_g2, pg_ed : unsigned(6 downto 0) := (others => '0');
    signal pg_k1, pg_k2, dt_k : unsigned(3 downto 0) := (others => '0');
    signal dt_st, dt_u0, dt_v0, dt_u, dt_v : unsigned(11 downto 0) := (others => '0');
    signal dt_a   : unsigned(9 downto 0) := (others => '0');
    signal dt_d   : unsigned(6 downto 0) := (others => '0');
    -- the page's numbers from the processor
    signal r_tb   : unsigned(8 downto 0) := to_unsigned(110, 9);      -- solid black below this light (9 bits, + 8)
    signal r_t1   : unsigned(8 downto 0) := to_unsigned(170, 9);      -- a light place above this
    signal r_t2   : unsigned(8 downto 0) := to_unsigned(240, 9);      -- small dots below this
    signal r_te   : unsigned(7 downto 0) := to_unsigned(20, 8);       -- an outline where the edge is more than this (- 6)
    signal r_su   : unsigned(9 downto 0) := to_unsigned(323, 10);     -- the dots' cells: 1/4096 cell a unit
    signal r_sl   : unsigned(11 downto 0) := to_unsigned(323, 12);    -- and a line
    signal r_pc   : std_logic_vector(4 downto 0) := "11001";          -- the averages down the picture by timing: 1..0 the quick one's shift, 2 the slow one's (1 or 2), 4..3 the edge's scale

    -- the border
    signal f_x    : unsigned(11 downto 0) := (others => '0');         -- the pixel at C_MX - 1 from the left edge, half units
    signal f_xp, f_xi, f_yp, f_yi, f_pap, f_lin : std_logic := '0';

    -- ink over paper
    signal m1_k   : unsigned(4 downto 0) := (others => '0');
    signal m1_b   : std_logic_vector(1 downto 0) := "00";
    signal m2_y0  : unsigned(7 downto 0) := (others => '0');
    signal m2_u0, m2_v0 : signed(6 downto 0) := (others => '0');
    signal m2_yl  : signed(11 downto 0) := (others => '0');
    signal m2_yh  : signed(10 downto 0) := (others => '0');
    signal m2_u, m2_v : signed(9 downto 0) := (others => '0');
    signal s_ey   : unsigned(9 downto 0) := (others => '0');
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');

    -- the glide
    signal gl_on, gl_n, gl_we : std_logic := '0';
    signal gl_c   : unsigned(11 downto 0) := (others => '0');
    signal gl_fr, gl_ur, gl_t, gl_g : unsigned(11 downto 0) := (others => '0');
    signal gl_d   : signed(12 downto 0) := (others => '0');
    signal gl_q   : std_logic_vector(15 downto 0) := (others => '0');
    signal g_a    : unsigned(7 downto 0);
    signal s_ura, s_fra : unsigned(7 downto 0);

    -- the next stroke for the tracer
    signal n_i, n_c : unsigned(7 downto 0) := (others => '0');
    signal n_x    : signed(16 downto 0) := (others => '0');
    signal n_w    : unsigned(1 downto 0) := "00";
    signal t_go, n_ok : std_logic := '0';

    -- the tracer
    signal t_on, t_wr, t_we, t_in, t_fn, t_ht, t_up, t_is, t_nr : std_logic := '0';
    constant t_dn : std_logic := '0';
    constant t_vs : std_logic_vector(2 downto 0) := "111";
    signal t_c    : unsigned(4 downto 0) := (others => '0');
    signal t_c0, t_ct : unsigned(1 downto 0) := "00";
    signal t_c1   : std_logic_vector(1 downto 0) := "00";
    signal t_x    : unsigned(20 downto 0) := (others => '0');
    signal t_sl   : signed(15 downto 0) := (others => '0');
    signal t_y, t_p, t_v0, t_v1, t_v2, t_s, t_t2 : unsigned(9 downto 0) := (others => '0');
    signal t_h    : unsigned(7 downto 0) := (others => '0');
    signal t_ad   : unsigned(7 downto 0) := (others => '0');
    signal t_th   : unsigned(8 downto 0) := to_unsigned(120, 9);
    signal t_ca   : unsigned(10 downto 0) := (others => '0');
    signal t_w    : unsigned(4 downto 0) := (others => '0');
    signal t_d    : unsigned(5 downto 0) := (others => '0');
    signal t_r0, t_r1, t_r2 : unsigned(12 downto 0) := (others => '0');
    signal t_df   : signed(10 downto 0) := (others => '0');
    signal t_pr, t_m : unsigned(6 downto 0) := (others => '0');
    signal t_g    : unsigned(4 downto 0) := (others => '0');
    signal t_gy   : unsigned(4 downto 0) := (others => '0');         -- gains, in halves
    signal t_gc   : unsigned(3 downto 0) := (others => '0');
    signal t_fd   : unsigned(11 downto 0);

    -- the processor
    signal c_on   : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(C_PMA - 1 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ax, c_ra : unsigned(C_PMA - 1 downto 0);
    signal c_xr   : std_logic_vector(4 downto 0) := (others => '0');
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal c_ng   : std_logic;
    signal x_x, x_fc, x_par, x_p2, x_p3 : std_logic;
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s

    -- output
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_ou0, s_ou1, s_ou2, s_ouf, s_ov0, s_ov1, s_ov2, s_ovf : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;
begin
    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4      => s_vc <= "11"; s_vstep <= "100"; s_hs <= "1000";     -- 480
                when 8 | 12     => s_vc <= "10"; s_vstep <= "100"; s_hs <= "1000";     -- 576
                when 5 | 6 | 14 => s_vc <= "01"; s_vstep <= "011"; s_hs <= "0110";    -- 720p
                when others     => s_vc <= "00"; s_vstep <= "010"; s_hs <= "0100";    -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is
                when 11 | 3 | 9 | 7 | 13 | 15 => s_slow <= '1';                -- 24 .. 30 fields a second
                when others                   => s_slow <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is                                -- eighths of a unit from line to line
                when 0          => k_dl <= to_unsigned(36, 6);  r_pc <= "00000";
                when 4          => k_dl <= to_unsigned(18, 6);  r_pc <= "01000";
                when 8          => k_dl <= to_unsigned(30, 6);  r_pc <= "00000";
                when 12         => k_dl <= to_unsigned(15, 6);  r_pc <= "01000";
                when 5 | 6 | 14 => k_dl <= to_unsigned(12, 6);  r_pc <= "11001";
                when 1 | 2 | 10 => k_dl <= to_unsigned(16, 6);  r_pc <= "01000";
                when others     => k_dl <= to_unsigned(8, 6);   r_pc <= "11001";
            end case;
            s_one <= '0';
            if s_tid(2 downto 0) = "000" then                                  -- 480i, 576i: one colour a field
                s_one <= '1';
            end if;
            s_sd <= s_vc(1);
            if s_vc(1) = '1' then
                s_lc <= to_unsigned(44, 6);
            else
                s_lc <= to_unsigned(59, 6);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Generated avid. It starts 2 or 3 clocks after the source's first avid
    -- rise of the line, whichever keeps the hsync -> start parity at the
    -- source's usual value (saturating vote), and ends after 1920 units, 1440
    -- at 4 : 3 (or at hsync). The encoders pair Cb / Cr by counting from hsync.
    ---------------------------------------------------------------------------
    o_nx  <= o_vx + resize(s_vstep, 13);
    g_end <= '1' when o_nx(11 downto 8) = "1111" or (s_sd = '1' and o_nx(11 downto 6) = "110101") else '0';
    g_go <= '1' when (g_sel = '0' and g_rsr(0) = '1') or (g_sel = '1' and g_rsr(1) = '1') else '0';

    p_gavid : process(clk)
    begin
        if rising_edge(clk) then
            g_hsq <= data_in.hsync_n;
            g_hsr <= g_hsq and not data_in.hsync_n;    -- hsync_n falling
            g_avq <= data_in.avid;

            if g_hsr = '1' then
                g_ph  <= '0';
                g_arm <= '1';
            else
                g_ph <= not g_ph;
            end if;
            g_rsr <= g_rsr(0) & '0';
            if data_in.avid = '1' and g_avq = '0' and g_arm = '1' then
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

            if g_go = '1' then
                g_avid <= '1';
            elsif g_avid = '1' then
                if g_end = '1' or g_hsr = '1' then
                    g_avid <= '0';
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Input latch, source, field start, counters
    ---------------------------------------------------------------------------
    p_in : process(clk)
    begin
        if rising_edge(clk) then
            -- light: two stages, one less than it takes to make the avid, so the pixel in front of the line's first one is there too; after the last one it
            -- stays. Colour: two, one of the two kinds a pixel (s_par: Cr)
            if data_in.avid = '1' then
                s1_y <= unsigned(data_in.y);
            end if;
            if s_sw(4) = '1' then                      -- S11
                s3_y <= s4_oy & "00";
            else
                s3_y <= s1_y;
            end if;
            s_par <= not s_par or g_go;
            s1_p  <= s_par;
            if s_par = '0' then                        -- the hardware carries Cr on u and Cb on v
                s1_c <= (not data_in.v(9)) & data_in.v(8 downto 1);
            else
                s1_c <= (not data_in.u(9)) & data_in.u(8 downto 1);
            end if;
            if s_sw(4) = '0' then
                s2_c <= s1_c;
            elsif s1_p = '0' then
                s2_c <= std_logic_vector(resize(s4_ou, 9));
            else
                s2_c <= std_logic_vector(resize(s4_ov, 9));
            end if;
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
            s3_av <= g_avid;

            s_fld <= '0';
            if g_avid = '1' then
                s_nav <= (others => '0');
            elsif s_nav(10) = '0' then
                s_nav <= s_nav + 1;
                if s_nav = 1023 then
                    s_fld <= '1';
                end if;
            end if;
            if s_fld = '1' then
                s_sw <= registers_in(6)(4 downto 0);
            end if;

            if g_avid = '1' and s3_av = '0' then
                s_x <= (others => '0');
            else
                s_x <= s_x + 1;
            end if;
            s_wp <= s_wp + 1;
        end if;
    end process;
    s_pt <= s_sw(0);
    s_px <= s_vstep & "000";

    ---------------------------------------------------------------------------
    -- Osc: two travelling waves on a 4-pixel grid, one square table shared, summed and clipped into lights.
    -- The value of the group of four that began 8 pixels ago; before that the value at the line's start.
    ---------------------------------------------------------------------------
    p_osc : process(clk)
        variable v_y, v_x, v_r : unsigned(11 downto 0);
        variable v_q  : unsigned(7 downto 0);
        variable v_a  : unsigned(10 downto 0);
        variable v_v  : signed(9 downto 0);
        variable v_m, v_l : unsigned(6 downto 0);
        variable v_n  : std_logic;
    begin
        if rising_edge(clk) then
            -- the two phases at the line's start (1024 a period; the row count is the height)
            v_y  := shift_right(k_d, 2)(11 downto 0) + shift_right(k_d, 4)(11 downto 0);
            o_ra <= shift_right(v_y, 2) + s_fc(11 downto 0);
            o_rb <= not shift_right(v_y, 1) - s_fc(11 downto 0);

            if g_go = '1' then
                o_ph <= "00";
            else
                o_ph <= o_ph + 1;
            end if;
            if g_avid = '0' then
                o_vx <= (others => '0');
                if s_sd = '1' then                                            -- (SD shows the 4 : 3 middle, 240 units on: 256, for this light comes 8
                    o_vx(9) <= '1';                                           -- pixels late, 16 units there and 8 at 1080 lines)
                end if;
            else
                o_vx <= o_nx;
            end if;
            -- the group in the pipe when the line starts is dropped
            if g_go = '1' then
                o_ok <= '0';
            elsif o_ph = 1 and g_avid = '1' and s3_av = '1' and s_x(2) = '1' then
                o_ok <= '1';
            elsif g_avid = '0' then
                o_ok <= '1';
            end if;

            case o_ph is
                when "00"   => v_r := o_ra; v_x := o_vx(12 downto 1);
                when others => v_r := o_rb; v_x := shift_right(o_vx(12 downto 1), 1);
            end case;
            o_op <= v_r + v_x;

            -- up and down over half a period, then a parabola: 124 at the crest, 0 at the crossing
            if o_op(8) = '1' then v_q := not o_op(7 downto 0); else v_q := o_op(7 downto 0); end if;
            o_t <= not v_q(7 downto 2);
            o_n <= o_op(9);
            if o_n = '1' then
                o_s <= signed('1' & f_sq6(o_t)) + 4;                      -- -(124 - sq)
            else
                o_s <= to_signed(124, 8) - signed('0' & f_sq6(o_t));
            end if;
            -- colour: a slow up-and-down along the first two waves, as sign and size
            if o_ph = 1 then
                o_ma <= (o_op(9) xor o_op(10)) & (o_op(8 downto 2) xor (6 downto 0 => not o_op(9)));
            end if;
            if o_ph = 2 then
                o_mb <= (o_op(9) xor o_op(10)) & (o_op(8 downto 2) xor (6 downto 0 => not o_op(9)));
            end if;

            if o_ph = 2 then
                o_acc <= to_signed(13, 11);
            elsif o_ph /= 1 then
                o_acc <= o_acc + resize(o_s, 11);
            end if;
            -- the light's ramp, x 1.5, clipped at 0 and 160; the wave itself stays on it as a little shading
            v_a := resize(unsigned(o_acc(9 downto 0)), 11) + resize(unsigned(o_acc(9 downto 1)), 11);
            if o_ph = 2 then
                if o_acc(10) = '1' then
                    o_r <= (others => '0');
                elsif v_a(10 downto 8) /= "000" or (v_a(7) = '1' and v_a(6 downto 5) /= "00") then
                    o_r <= to_unsigned(160, 8);
                else
                    o_r <= v_a(7 downto 0);
                end if;
                o_a8 <= resize(shift_right(o_acc, 3), 8);
            end if;

            if o_ph = 3 then
                v_m := o_ma(6 downto 0); v_n := o_ma(7);
            else
                v_m := o_mb(6 downto 0); v_n := o_mb(7);
            end if;
            if o_r(7) = '1' or v_m < o_r(6 downto 0) then v_l := v_m; else v_l := o_r(6 downto 0); end if;
            if o_ok = '1' then
                if o_ph = 3 then
                    v_v := signed(resize(o_r, 10)) + resize(o_a8, 10) + 45;       -- (16 .. 237)
                    s4_oy <= unsigned(v_v(7 downto 0));
                    s4_ou <= signed((not v_n) & (std_logic_vector(v_l) xor (6 downto 0 => not v_n)));
                end if;
                if o_ph = 0 then
                    s4_ov <= signed((not v_n) & (std_logic_vector(v_l) xor (6 downto 0 => not v_n)));
                end if;
            end if;
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- The rings. r_lv: light and avid of stage 3, hsync of stage 2; read so that light and avid are at C_P - 4 in s_lvq. r_lc: colour of stage 2, Cr of the
    -- even pixels and Cb of the odd ones; at C_P + 4 in s_lcq; with it avid and the syncs for the way out.
    ---------------------------------------------------------------------------
    p_rlv : process(clk)
    begin
        if rising_edge(clk) then
            r_lv(to_integer(s_wp)) <= "0000" & std_logic_vector(s3_y) & s3_av & s2_hs;
            s_lvq <= r_lv(to_integer(s_wp - (C_P - 8)));
            r_lc(to_integer(s_wp)) <= "000" & s3_av & s2_vs & s2_hs & s2_c & '0';
            s_lcq <= r_lc(to_integer(s_wp - (C_P + 1)));
        end if;
    end process;

    -- syncs and avid go on through flip-flops
    p_syn : process(clk)
    begin
        if rising_edge(clk) then
            p_av(C_P - 3) <= p_av(C_P - 4);
            p_av(C_P - 2) <= p_av(C_P - 3);
            p_av(C_LAT - 1 downto C_P + 6) <= p_av(C_LAT - 2 downto C_P + 5);
            p_hs(C_LAT - 1 downto C_P + 5) <= p_hs(C_LAT - 2 downto C_P + 4);
            p_vs(C_LAT - 1 downto C_P + 5) <= p_vs(C_LAT - 2 downto C_P + 4);
        end if;
    end process;
    p_av(C_P - 4) <= s_lvq(1);
    p_av(C_P + 5) <= s_lcq(12);
    p_vs(C_P + 4) <= s_lcq(11);
    p_hs(C_P + 4) <= s_lcq(10);
    ---------------------------------------------------------------------------
    -- Rows of cells: k_d = the line's place in 1/8 units: row (6 bits) and 1/256 of one. (It is 4 units ahead of the picture, so that the last row fills.
    -- Everything counts in these.) A row is taken in from the lines that cross 32, 56, 80 .. (s_one: 32, 80 ..), so its last quarter is free: there the
    -- finished row is worked out (k_cv, k_cr). k_le = the end of a line, after its cells.
    ---------------------------------------------------------------------------
    p_row : process(clk)
        variable v_d : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            k_cv <= '0';
            k_le <= p_av(C_P + 9) and not p_av(C_P + 8);                  -- (cells still coming in: up to C_P + 8)
            v_d  := k_d + k_dl;
            if s_fld = '1' then
                k_d  <= resize(k_dl, 14) + 32;
                k_th <= to_unsigned(32, 8);
                k_n  <= (others => '0');
            elsif k_le = '1' then
                k_d <= v_d;
                if v_d(8) /= k_d(8) then
                    k_th <= to_unsigned(32, 8);
                    k_n  <= (others => '0');
                elsif k_sm = '1' then
                    k_n <= k_n + 1;
                    if s_one = '1' then
                        k_th <= k_th + 48;
                    else
                        k_th <= k_th + 24;
                    end if;
                end if;
                if k_sm = '1' and k_n(1 downto 0) = 3 and (k_n(2) or s_one) = '1' then
                    k_cv <= '1';
                    k_cr <= k_d(13 downto 8);
                end if;
            end if;
            k_sm <= '0';
            if k_d(7 downto 0) >= k_th and k_n(3) = '0' and (k_n(2) and s_one) = '0' then
                k_sm <= '1';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Cells coming in. h_x = the pixel's place in them, column (6 bits) and 1/128, at C_P - 3. Pairs of pixels, 8 of them a cell and line: light, and
    -- one Cb and one Cr, whose colour comes 8 clocks later (h_c at C_P + 5). r_ca holds the running sums: light, Cb, Cr by column; r_ca's word of the
    -- cell being summed waits in h_q.
    ---------------------------------------------------------------------------
    p_sum : process(clk)
        variable v_s, v_n : std_logic;
        variable v_o : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            -- light with black at 0: C_P - 3
            l0_y <= (unsigned(s_lvq(11 downto 8)) - 1) & unsigned(s_lvq(7 downto 2));
            if s_lvq(11 downto 8) = "0000" then
                l0_y <= (others => '0');
            end if;
            l1_y <= l0_y;
            h_c  <= signed(s_lcq(9 downto 1));
            if p_av(C_P - 3) = '0' or p_av(C_P - 4) = '0' then
                h_x <= resize(s_hs(3 downto 1), 13);
                h_o <= '0';
            else
                h_x <= h_x + s_hs;
                h_o <= not h_o;
            end if;
            -- a pair's first pixel decides whether it is taken, and whether the cell before is complete
            case s_vc is
                when "00"   => v_s := not h_x(3);
                when "01"   => v_s := not (h_x(3) and h_x(2));
                when others => v_s := '1';
            end case;
            h_tk <= h_tk(8 downto 1) & (v_s and k_sm and p_av(C_P - 3) and not h_o);
            v_n  := '0';
            if p_av(C_P - 2) = '1' and k_sm = '1' and h_o = '0' and (p_av(C_P - 3) = '0' or h_x(7) /= h_g(0)) then
                v_n := '1';
            end if;
            h_fl <= h_fl(7 downto 1) & v_n;
            if h_o = '0' and p_av(C_P - 3) = '1' then
                h_g <= h_x(12 downto 7);
            end if;
            if v_n = '1' then
                h_gw <= h_g;
            end if;

            -- light: two pixels, then the cell's pairs; the colours one after the other
            h_a <= resize(l0_y, 11) + resize(l1_y, 11);
            if h_fl(1) = '1' then
                h_sy <= (others => '0');
            elsif h_tk(2) = '1' then
                h_sy <= h_sy + h_a;
            end if;
            if h_fl(7) = '1' then
                h_su <= (others => '0');
            elsif h_tk(8) = '1' then
                h_su <= h_su + h_c;
            end if;
            if h_fl(8) = '1' then
                h_sv <= (others => '0');
            elsif h_tk(9) = '1' then
                h_sv <= h_sv + h_c;
            end if;

            -- into the running sums
            if u_cv = '1' then
                s_caa <= u_sa;
            elsif h_fl(4) = '1' then
                s_caa <= "01" & h_gw;
            elsif h_fl(5) = '1' then
                s_caa <= "10" & h_gw;
            else
                s_caa <= "00" & h_g;
            end if;
            if k_n = 0 and u_cv = '0' then
                h_q <= (others => '0');
            else
                h_q <= signed(s_caq);
            end if;
            if h_fl(7) = '1' then
                v_o := h_su;
            elsif h_fl(8) = '1' then
                v_o := h_sv;
            else
                v_o := signed('0' & h_sy(13 downto 2));
            end if;
            s_cwd <= std_logic_vector(h_q + v_o);
            s_cwe <= h_fl(1) or h_fl(7) or h_fl(8);
            s_cwa <= h_fl(8) & h_fl(7) & h_gw;
        end if;
    end process;

    p_rca : process(clk)
    begin
        if rising_edge(clk) then
            if s_cwe = '1' then
                r_ca(to_integer(s_cwa)) <= s_cwd;
            end if;
            s_caq <= r_ca(to_integer(s_caa));
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- A finished row of sums goes into the cells, eight clocks a cell: Y 6 bits, Cb and Cr 5 bits (from 0 up). The field's lowest and highest light.
    ---------------------------------------------------------------------------
    u_sa <= u_z(1 downto 0) & u_c;

    p_cel : process(clk)
        variable v_q : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            if u_cv = '0' then
                u_z <= (others => '0');
                u_c <= (others => '0');
                if k_cv = '1' then
                    u_cv <= '1';
                    u_wr <= k_cr;
                end if;
            elsif u_z /= 7 or s_cew = '1' then
                u_z <= u_z + 1;
                if u_z = 7 then
                    u_c <= u_c + 1;
                    if u_c = s_lc then
                        u_cv <= '0';
                    end if;
                end if;
            end if;
            u_wa <= f_la(u_wr, u_c);
            v_q := h_q;
            if s_one = '1' then                                            -- (half as many lines)
                v_q := shift_left(h_q, 1);
            end if;
            case to_integer(u_z) is
                when 3      => u_wd(15 downto 10) <= std_logic_vector(v_q(14 downto 9));
                when 4      => u_wd(9 downto 5)   <= (not v_q(14)) & std_logic_vector(v_q(13 downto 10));
                when 5      => u_wd(4 downto 0)   <= (not v_q(14)) & std_logic_vector(v_q(13 downto 10));
                when others => null;
            end case;
            if u_z = 1 and u_c = 0 and u_wr = 0 then
                u_lo <= (others => '1');
                u_hi <= (others => '0');
            elsif u_z = 6 then
                if unsigned(u_wd(15 downto 10)) < u_lo then u_lo <= unsigned(u_wd(15 downto 10)); end if;
                if unsigned(u_wd(15 downto 10)) > u_hi then u_hi <= unsigned(u_wd(15 downto 10)); end if;
            end if;
        end if;
    end process;
    s_cew <= '1' when u_z = 7 and (t_ca /= u_wa or t_on = '0') else '0';   -- (never in the clock in which the tracer reads there)

    p_rce : process(clk)
    begin
        if rising_edge(clk) then
            if s_cew = '1' then
                r_ce(to_integer(u_wa)) <= u_wd;
            end if;
            s_ceq <= r_ce(to_integer(t_ca));
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- Between two pictures every stop in use glides a quarter of the way to its find, if that is more than 4 units away (twice a field at 24 .. 30 fields).
    -- Eight clocks a stroke. A find below the program's own ground (r_g0 less a slow wave along the strokes) is taken up to it: with the camera down
    -- the rain lands there.
    ---------------------------------------------------------------------------
    p_gld : process(clk)
        variable v_a : unsigned(7 downto 0);
        variable v_h : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            if s_fld = '1' then
                gl_on <= '1';
                gl_c  <= (others => '0');
            elsif gl_on = '1' then
                gl_c <= gl_c + 1;
                if gl_c(10 downto 0) = 2047 and (gl_c(11) or not s_slow) = '1' then
                    gl_on <= '0';
                end if;
            end if;
            -- the ground's wave: a triangle along the strokes (32 of them a wave) that drifts, 0 .. 63 units
            v_a  := (g_a(4 downto 0) & "000") + s_fc(8 downto 1);
            gl_g <= r_g0 - ((v_a(6 downto 1) xor (5 downto 0 => v_a(7))) & '0');
            gl_fr <= unsigned(s_fdq(11 downto 0));
            gl_ur <= unsigned(s_usq(11 downto 0));
            if gl_fr(11 downto 5) > 66 then                               -- (it has met nothing: the ground)
                gl_t <= gl_g;
            else
                gl_t <= gl_fr;
            end if;
            gl_d <= f_s(gl_t) - f_s(gl_ur);
            gl_n <= '0';
            if gl_d(12 downto 3) = "0000000000" or gl_d(12 downto 3) = "1111111111" then gl_n <= '1'; end if;
            v_h := gl_ur;
            if gl_n = '0' then
                v_h := v_h + unsigned(resize(gl_d(12 downto 2), 12));
            end if;
            gl_q <= "0000" & std_logic_vector(v_h);
            gl_we <= '0';
            if gl_on = '1' and gl_c(2 downto 0) = 6 then
                gl_we <= '1';
            end if;
        end if;
    end process;
    g_a   <= gl_c(10 downto 3);
    s_ura <= g_a when gl_on = '1' else a_i;
    s_fra <= g_a when gl_on = '1' else n_i;

    p_mrc : process(clk)
    begin
        if rising_edge(clk) then
            if gl_we = '1' then
                r_us(to_integer(g_a)) <= gl_q;
            end if;
            s_usq <= r_us(to_integer(s_ura));
            if t_we = '1' then
                r_fd(to_integer(t_ad)) <= "0000" & std_logic_vector(t_fd);
            end if;
            s_fdq <= r_fd(to_integer(s_fra));
            s_hcq <= r_hc(to_integer(a_i));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The tracer's next stroke: n_i its number, n_x where it starts at the top of the picture (1/16 units from the left edge). A round goes over
    -- r_nn + 1 strokes from r_ni on, then starts again with the processor's newest numbers.
    ---------------------------------------------------------------------------
    p_nxt : process(clk)
    begin
        if rising_edge(clk) then
            t_go <= '0';
            if s_fld = '1' then
                n_ok <= '1';                                              -- (nothing runs before the first field)
            end if;
            if t_on = '1' or t_wr = '1' or t_go = '1' or t_we = '1' or gl_on = '1' or n_ok = '0' then
                n_w <= "00";
            elsif n_w /= 3 then
                n_w <= n_w + 1;
            else
                t_go <= '1';
                n_w  <= "00";
            end if;
            if t_we = '1' then                                            -- one is done: the next one's number and place
                if n_c = 0 then
                    n_i <= r_ni;
                    n_x <= r_nx;
                    n_c <= r_nn;
                else
                    n_i <= n_i + 1;
                    n_x <= n_x + signed(resize(r_sp, 17));
                    n_c <= n_c - 1;
                end if;
            end if;
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- The tracer goes along one beam, from its start to the first thing that differs from what it came through; 32 clocks a step (t_c), a step is 8 units
    -- down (or up). 0 .. 18: the picture there, straight between four cells: light, Cb, Cr in the ring t_v; 20 .. 28: how far it is from the reference in
    -- the ring t_r: the largest of the three differences and a quarter of the others; 29 .. 31: the reference follows by 1/64. When the difference is too
    -- large it goes back one step and on in steps of 2 units. y in 2 units, x (16 units less than the beam's, so that cells begin at multiples of 32) 14.7.
    ---------------------------------------------------------------------------
    p_trc : process(clk)
        variable v_r, v_c : unsigned(5 downto 0);
        variable v_f, v_p : unsigned(4 downto 0);
        variable v_d  : signed(10 downto 0);
        variable v_a  : unsigned(9 downto 0);
        variable v_q  : signed(12 downto 0);
        variable v_n  : signed(8 downto 0);
        variable v_o  : signed(12 downto 0);
        variable v_st : unsigned(9 downto 0);
        variable v_fi, v_ng, v_ot : std_logic;
    begin
        if rising_edge(clk) then
            -- the four cells: rows above and below, columns left and right
            v_r := t_y(9 downto 4);
            if t_y(3) = '0' and t_c(3) = '0' then
                v_r := v_r - 1;
            elsif t_y(3) = '1' and t_c(3) = '1' then
                v_r := v_r + 1;
            end if;
            if v_r = 63 then
                v_r := (others => '0');
            elsif v_r = 34 then
                v_r := to_unsigned(33, 6);
            end if;
            v_c := t_x(17 downto 12) + ("00000" & t_c(2));
            if v_c = 63 then
                v_c := (others => '0');
            elsif v_c = 60 or (v_c = 45 and s_sd = '1') then
                v_c := s_lc;
            end if;
            t_ca <= f_la(v_r, v_c);
            -- their weights, 16 in all
            v_f := '0' & (not t_y(3)) & t_y(2 downto 0);
            if t_c1(1) = '0' then
                v_f := to_unsigned(16, 5) - v_f;
            end if;
            v_p := unsigned(f_mul(f_s(v_f), t_x(11 downto 9))(7 downto 3));
            if t_c1(0) = '0' then
                v_p := v_f - v_p;
            end if;
            t_w  <= v_p;
            t_c1 <= std_logic_vector(t_c0);
            t_c0 <= t_c(3 downto 2);
            case to_integer(t_c(1 downto 0)) is
                when 2      => t_d <= unsigned(s_ceq(15 downto 10));
                when 3      => t_d <= unsigned(s_ceq(9 downto 5)) & '0';
                when others => t_d <= unsigned(s_ceq(4 downto 0)) & '0';
            end case;
            t_p <= unsigned(f_mul(f_s(t_d), t_w)(9 downto 0));

            -- the ring of the three sums
            if (t_c(1 downto 0) /= 3 and t_c(4 downto 3) /= 3) or (t_c(4 downto 2) = 7 and t_c(1 downto 0) /= 0) then
                if t_c(4) = '1' and t_c(2) = '1' then
                    t_v0 <= t_v2;
                elsif t_c(4 downto 2) = 0 then
                    t_v0 <= (others => '0');
                else
                    t_v0 <= t_v2 + t_p;
                end if;
                t_v1 <= t_v0;
                t_v2 <= t_v1;
            end if;
            -- the difference; the reference's ring
            v_d := f_s(t_v2) - f_s(t_r2(12 downto 3));
            t_df <= v_d;
            if t_c(4) = '1' and t_c(2) = '1' and ((t_c(3) = '0' and t_c(1 downto 0) /= 3) or (t_c(3) = '1' and t_c(1 downto 0) /= 0)) then
                if t_c(3) = '1' and t_in = '0' then
                    t_r0 <= t_v2 & "100";
                elsif t_c(3) = '1' and t_up = '1' then
                    t_r0 <= t_r2 + unsigned(resize(v_d(10 downto 3), 13));
                else
                    t_r0 <= t_r2;
                end if;
                t_r1 <= t_r0;
                t_r2 <= t_r1;
            end if;
            -- its size x gain; the largest and the sum, then the sum + three times the largest
            v_a := unsigned(t_df(9 downto 0)) xor (9 downto 0 => t_df(10));
            t_g <= '0' & t_gc;                                            -- (light's gain in the clocks 1, 5, 9 ..)
            if t_c(1 downto 0) = 0 then
                t_g <= t_gy;
            end if;
            v_o := f_mul(f_s(v_a(9 downto 3)), t_g);
            t_pr <= unsigned(v_o(8 downto 2));
            if v_o(12 downto 9) /= 0 then
                t_pr <= (others => '1');
            end if;
            case to_integer(t_c) is
                when 21           => t_m <= (others => '0'); t_s <= (others => '0');
                when 22 | 23 | 24 => t_s <= t_s + t_pr;
                                     if t_pr > t_m then t_m <= t_pr; end if;
                when 25 | 26 | 27 => t_s <= t_s + t_m;
                when others       => null;
            end case;
            v_n := f_s(t_y(9 downto 2)) - f_s(t_h);
            t_nr <= '0';
            if v_n(8 downto 2) = "0000000" or v_n(8 downto 2) = "1111111" then
                t_nr <= '1';
            end if;
            t_t2 <= ('0' & t_th) + ("0000" & (not t_nr) & '0' & (not t_nr) & "00");
            t_is <= '0';
            v_ot := t_x(17) and ((not s_sd and t_x(16) and t_x(15) and t_x(14)) or (s_sd and (t_x(16) or (t_x(15) and t_x(14) and (t_x(13) or t_x(12))))));      -- (beyond 59; 44)
            if t_x(20 downto 12) = "111111111" or (t_x(20 downto 18) = 0 and v_ot = '0') then
                t_is <= '1';
            end if;
            if t_c = 28 then
                t_ht <= '0';
                if t_s > t_t2 and t_is = '1' and t_in = '1' then
                    t_ht <= '1';
                end if;
                t_up <= '0';
                if t_s <= t_t2 and t_is = '1' and t_fn = '0' then
                    t_up <= '1';
                end if;
            end if;

            -- where to next: x and y move at 30 (a whole step on, or back) and 31 (a quarter on)
            v_fi := t_c(0);
            v_ng := t_dn xor (t_ht and not v_fi);
            if v_fi = '1' then
                v_o := resize(t_sl(15 downto 5), 13);
            else
                v_o := t_sl(15 downto 3);
            end if;
            v_o := v_o xor (12 downto 0 => v_ng);
            if t_on = '1' and t_c(4 downto 1) = 15 and ((v_fi = '0' and t_fn = '0') or (v_fi = '1' and (t_fn or t_ht) = '1')) then
                t_x <= t_x + unsigned(resize(v_o, 21));
                v_st := (others => v_ng);
                v_st(2) := v_ng or not v_fi;
                v_st(1) := v_ng and v_fi;
                v_st(0) := v_fi;
                t_y <= t_y + v_st;
            end if;
            t_we <= '0';
            if t_go = '1' then
                t_x  <= unsigned(resize(n_x - 256, 18)) & "000";             -- (16 units less, 1/128 units)
                t_sl <= r_tsl;
                t_h  <= unsigned(s_fdq(11 downto 4));
                t_ad <= n_i;
                t_y  <= to_unsigned(2, 10);
                t_on <= '1';
                t_c  <= (others => '0');
                t_in <= '0';
                t_fn <= '0';
                t_ct <= "00";
                t_ht <= '0';
            elsif t_on = '1' then
                t_c <= t_c + 1;
                if t_c = 1 and t_fn = '0' and (t_vs = "000" or (t_dn = '0' and t_y(9 downto 2) = 137) or (t_dn = '1' and t_y(9 downto 2) = 0)) then     -- it has met nothing
                    t_on <= '0';
                    t_wr <= '1';
                end if;
                if t_c = 29 and t_fn = '1' and (t_ht = '1' or t_ct = 3) then
                    t_on <= '0';
                    t_wr <= '1';
                end if;
                if t_c = 31 then
                    t_in <= t_in or t_is;
                    t_fn <= t_fn or t_ht;
                    if t_fn = '1' then
                        t_ct <= t_ct + 1;
                    end if;
                end if;
            elsif t_wr = '1' and gl_on = '0' then
                t_we <= '1';
                t_wr <= '0';
            end if;
        end if;
    end process;
    t_fd <= t_y & "00";
    ---------------------------------------------------------------------------
    -- The page: columns. The picture is taken in columns of 2 units (pg_cx: the pixel at C_P - 4 from the line's first, half units). r_st keeps for
    -- every column two running averages of the light down the picture, a quick one (pg_an, 9.2 bits) and a slow one that follows it (pg_bn, 9.3), and
    -- whether the place was light. At a column's last pixel:
    --   C_P - 1  the quick one   C_P  the slow one   C_P + 1  back into r_st; the tone: the slow one averaged on along the line (pg_t); how far the
    --   quick one is from the column 8 units to the left, and from the slow one   C_P + 2  both to one scale; light or dark place (it stays what it
    --   was the line above unless the tone is clearly on the other side); solid black   C_P + 3  the edge: the larger and 3/8 of the smaller
    --   C_P + 4  its ink. On a field's first line both averages start from the line itself.
    ---------------------------------------------------------------------------
    p_pgc : process(clk)
        variable v_nx : unsigned(11 downto 0);
        variable v_h  : unsigned(10 downto 0);
        variable v_d  : signed(11 downto 0);
        variable v_e  : signed(12 downto 0);
        variable v_f  : signed(12 downto 0);
        variable v_x  : signed(9 downto 0);
        variable v_y  : signed(10 downto 0);
        variable v_ax : unsigned(8 downto 0);
        variable v_ay : unsigned(9 downto 0);
        variable v_g  : unsigned(6 downto 0);
        variable v_p, v_q : unsigned(8 downto 0);
        variable v_mx, v_mn : unsigned(6 downto 0);
        variable v_s  : unsigned(8 downto 0);
        variable v_c  : signed(9 downto 0);
        variable v_hd : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            v_nx := pg_cx + s_vstep;
            if p_av(C_P - 4) = '1' then
                pg_cx <= v_nx;
            else
                pg_cx <= (others => '0');
            end if;
            pg_e <= pg_e(3 downto 0) & (p_av(C_P - 4) and (v_nx(2) xor pg_cx(2)));       -- (pg_e(0): the pixel at C_P - 3 is its column's last)
            pg_c0 <= '0';
            if pg_cx(11 downto 2) = 0 then
                pg_c0 <= '1';
            end if;
            pg_c1 <= pg_c0;  pg_c2 <= pg_c1;  pg_c3 <= pg_c2;  pg_c4 <= pg_c3;
            if s_fld = '1' then                                           -- the first line of a field
                pg_l0 <= '1';
            elsif k_le = '1' and pg_sn = '1' then
                pg_l0 <= '0';
            end if;
            if s_fld = '1' then
                pg_sn <= '0';
            elsif pg_e(4) = '1' then
                pg_sn <= '1';
            end if;

            -- C_P - 2: the column's word; the light, a quarter of the way to every new pixel along the line (half of it where a pixel is 2 units):
            -- camera noise would speckle the outline
            pg_qa <= unsigned(s_stq(23 downto 13));
            pg_qb <= unsigned(s_stq(12 downto 1));
            pg_qt <= s_stq(0);
            v_hd := signed(resize(l0_y & "00", 13)) - signed(resize(pg_h, 13));
            if s_sd = '1' then
                v_hd := shift_right(v_hd, 1);
            else
                v_hd := shift_right(v_hd, 2);
            end if;
            if p_av(C_P - 3) = '0' then
                pg_h <= l0_y & "00";
            else
                pg_h <= unsigned(signed(pg_h) + v_hd(11 downto 0));
            end if;

            -- C_P - 1
            v_h := pg_h(11 downto 1);
            v_d := signed(resize(v_h, 12)) - signed(resize(pg_qa, 12));
            case r_pc(1 downto 0) is
                when "00"   => null;
                when "01"   => v_d := shift_right(v_d, 1);
                when others => v_d := shift_right(v_d, 2);
            end case;
            if pg_l0 = '1' then
                pg_an <= v_h;
            else
                pg_an <= unsigned(signed(pg_qa) + v_d(10 downto 0));
            end if;
            pg_qb1 <= pg_qb;
            pg_qt1 <= pg_qt;

            -- C_P
            v_e := signed(resize(pg_an & '0', 13)) - signed(resize(pg_qb1, 13));
            if r_pc(2) = '1' then
                v_e := shift_right(v_e, 2);
            else
                v_e := shift_right(v_e, 1);
            end if;
            if pg_l0 = '1' then
                pg_bn <= pg_an & '0';
            else
                pg_bn <= unsigned(signed(pg_qb1) + v_e(11 downto 0));
            end if;
            pg_ad  <= pg_an;
            pg_qt2 <= pg_qt1;

            -- C_P + 1
            s_stw <= std_logic_vector(pg_ad) & std_logic_vector(pg_bn) & pg_tn;
            s_swe <= pg_e(3);
            if pg_e(3) = '1' then
                v_f := signed(resize(pg_bn, 13)) - signed(resize(pg_t, 13));
                if pg_c3 = '1' then
                    pg_t <= pg_bn;
                else
                    pg_t <= unsigned(signed(pg_t) + resize(shift_right(v_f, 2), 12));
                end if;
                pg_h0 <= pg_ad(10 downto 2);  pg_h1 <= pg_h0;  pg_h2 <= pg_h1;  pg_h3 <= pg_h2;
                v_x  := signed(resize(pg_ad(10 downto 2), 10)) - signed(resize(pg_h3, 10));
                v_ax := unsigned(v_x(8 downto 0) xor (8 downto 0 => v_x(9)));
                pg_gx <= v_ax(6 downto 0);
                if v_ax(8 downto 7) /= "00" then
                    pg_gx <= (others => '1');
                end if;
                v_y  := signed(resize(pg_ad(10 downto 1), 11)) - signed(resize(pg_bn(11 downto 2), 11));
                v_ay := unsigned(v_y(9 downto 0) xor (9 downto 0 => v_y(10)));
                pg_gy <= v_ay(6 downto 0);
                if v_ay(9 downto 7) /= "000" then
                    pg_gy <= (others => '1');
                end if;
                pg_qt3 <= pg_qt2;
            end if;
            if s_swe = '1' then
                pg_wa <= pg_wa + 1;
            elsif p_av(C_P + 5) = '0' then
                pg_wa <= (others => '0');
            end if;

            -- C_P + 2 (from here on at any clock: the numbers hold for the column)
            v_p := resize(pg_gx, 9) + pg_gx(6 downto 2);                  -- x 1.25
            case r_pc(4 downto 3) is                                      -- (half codes) x 1, 1.5, 2, 3
                when "00"   => v_q := resize(pg_gy, 9);
                when "01"   => v_q := resize(pg_gy, 9) + pg_gy(6 downto 1);
                when "10"   => v_q := resize(pg_gy & '0', 9);
                when others => v_q := resize(pg_gy & '0', 9) + pg_gy;
            end case;
            if v_p(8 downto 7) /= "00" then pg_g1 <= (others => '1'); else pg_g1 <= v_p(6 downto 0); end if;
            if v_q(8 downto 7) /= "00" then pg_g2 <= (others => '1'); else pg_g2 <= v_q(6 downto 0); end if;
            v_c := signed(resize(pg_t(11 downto 3), 10)) - signed(resize(r_t1, 10));
            if v_c > 4 or (pg_qt3 = '1' and v_c > -5) then
                pg_tn <= '1';
            else
                pg_tn <= '0';
            end if;
            v_c := signed(resize(r_t2, 10)) - signed(resize(pg_t(11 downto 3), 10));       -- small dots below r_t2; it holds by 3 either way
            if pg_sm = '1' then
                v_c := v_c + 3;
            else
                v_c := v_c - 3;
            end if;
            pg_sm <= not v_c(9);
            v_c := signed(resize(r_tb, 10)) - signed(resize(pg_t(11 downto 3), 10));       -- solid black: 0 .. 8 over 16 codes
            if v_c(9) = '1' then
                pg_k1 <= "0000";
            elsif v_c(8 downto 4) /= "00000" then
                pg_k1 <= "1000";
            else
                pg_k1 <= unsigned(v_c(4 downto 1));
            end if;

            -- C_P + 3
            if pg_g1 > pg_g2 then
                v_mx := pg_g1;  v_mn := pg_g2;
            else
                v_mx := pg_g2;  v_mn := pg_g1;
            end if;
            v_s := resize(v_mx, 9) + v_mn(6 downto 2) + v_mn(6 downto 3);
            if v_s(8 downto 7) /= "00" then
                pg_ed <= (others => '1');
            else
                pg_ed <= v_s(6 downto 0);
            end if;

            -- C_P + 4: the outline's ink. It holds along the line: where there is ink already, 6 less of an edge keep it; where there is none, it
            -- takes 6 more (camera noise would make the weak outlines blink)
            v_c := signed(resize(pg_ed, 10)) - signed(resize(r_te, 10));
            if pg_k2(3 downto 2) /= "00" then
                v_c := v_c + 6;
            else
                v_c := v_c - 6;
            end if;
            if v_c(9) = '1' then
                pg_k2 <= "0000";
            elsif v_c(8 downto 4) /= "00000" then
                pg_k2 <= "1000";
            else
                pg_k2 <= unsigned(v_c(4 downto 1));
            end if;
        end if;
    end process;

    p_rst : process(clk)
    begin
        if rising_edge(clk) then
            if s_swe = '1' then
                r_st(to_integer(pg_wa)) <= s_stw;
            end if;
            s_stq <= r_st(to_integer(pg_cx(11 downto 2)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The page: dots, at 45 degrees. dt_u and dt_v say where the pixel at C_P - 2 is in its cell along the two diagonals (a cell = 4096; r_su a unit,
    -- r_sl a line). C_P - 1: how far from the cell's middle, 1/64 cell, both ways; r_dt knows how far that is in all (1/128 cell). C_P + 2: the dot:
    -- large on a dark place, small on a light one below r_t2, none above; soft over 1/8 cell. C_P + 3 = C_MX: black, outline and dots together.
    ---------------------------------------------------------------------------
    p_dot : process(clk)
        variable v_st : unsigned(11 downto 0);
        variable v_a, v_b : unsigned(4 downto 0);
        variable v_r  : unsigned(6 downto 0);
        variable v_c  : signed(8 downto 0);
        variable v_k  : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            case s_vstep is
                when "010"  => v_st := resize(r_su, 12);
                when "011"  => v_st := resize(r_su, 12) + r_su(9 downto 1);
                when others => v_st := resize(r_su & '0', 12);
            end case;
            dt_st <= v_st;
            if s_fld = '1' then
                dt_u0 <= (others => '0');
                dt_v0 <= (others => '0');
            elsif k_le = '1' then
                dt_u0 <= dt_u0 + r_sl;
                dt_v0 <= dt_v0 - r_sl;
            end if;
            if p_av(C_P - 3) = '0' then
                dt_u <= dt_u0;
                dt_v <= dt_v0;
            else
                dt_u <= dt_u + dt_st;
                dt_v <= dt_v + dt_st;
            end if;
            -- C_P - 1
            if dt_u(11) = '1' then v_a := dt_u(10 downto 6); else v_a := not dt_u(10 downto 6); end if;
            if dt_v(11) = '1' then v_b := dt_v(10 downto 6); else v_b := not dt_v(10 downto 6); end if;
            dt_a <= v_a & v_b;
            -- C_P: r_dt; C_P + 1
            dt_d <= unsigned(s_dtq(6 downto 0));
            -- C_P + 2
            if pg_tn = '0' then
                v_r := to_unsigned(67, 7);
            else
                v_r := to_unsigned(45, 7);
            end if;
            v_c := signed(resize(v_r, 9)) - signed(resize(dt_d, 9));
            if v_c(8) = '1' or s_sw(1) = '1' or (pg_tn = '1' and pg_sm = '0') then
                dt_k <= "0000";
            elsif v_c(7 downto 4) /= "0000" then
                dt_k <= "1000";
            else
                dt_k <= unsigned(v_c(4 downto 1));
            end if;
            -- C_P + 3 = C_MX
            v_k := dt_k;
            if pg_k1 > v_k then v_k := pg_k1; end if;
            if pg_k2 > v_k then v_k := pg_k2; end if;
            if v_k = 0 then
                i_k <= (others => '0');
            else
                i_k <= (v_k & '0') + (v_k & '0') - 1;
            end if;
            i_tn <= pg_tn;
        end if;
    end process;

    p_rdt : process(clk)
    begin
        if rising_edge(clk) then
            s_dtq <= r_dt(to_integer(dt_a));
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- avid of every stage from 3 on
    ---------------------------------------------------------------------------
    p_aav : process(clk)
    begin
        if rising_edge(clk) then
            a_av(C_E downto 4) <= a_av(C_E - 1 downto 3);
        end if;
    end process;
    a_av(3) <= s3_av;

    ---------------------------------------------------------------------------
    -- The strips. All strokes are parallel and r_sp apart; stroke i stands in the middle of strip i. l_i = the strip of the line's first pixel,
    -- l_e = how far inside it that pixel is. From line to line the strokes stand r_dsl further to the right. The processor sets both for the
    -- top of the picture (l_e, then l_i), and the first line takes its step from there.
    ---------------------------------------------------------------------------
    p_cml : process(clk)
        variable v_b : signed(17 downto 0);
    begin
        if rising_edge(clk) then
            -- one adder, a clock for every step: less the line's step (1 -> l_t, 2 -> l_w); then a strip more if that went below 0, else a strip
            -- less (3 -> l_t); that one is taken if it was below 0, or if it stays above 0 (4)
            if l_ph = "001" then
                v_b := -resize(r_dsl, 18);
            elsif l_w(17) = '1' then
                v_b := signed(shift_left(resize(r_sp, 18), 6));
            else
                v_b := -signed(shift_left(resize(r_sp, 18), 6));
            end if;
            l_t <= l_w + v_b;
            if x_p2 = '1' then
                l_i  <= unsigned(c_a(7 downto 0));
                l_ph <= "001";
            elsif x_p3 = '1' then
                l_w <= signed(resize(unsigned(c_a(15 downto 0)), 18));
            elsif k_le = '1' then
                l_ph <= "001";
            elsif l_ph = "001" then
                l_ph <= "010";
            elsif l_ph = "010" then
                l_w  <= l_t;
                l_ph <= "011";
            elsif l_ph = "011" then
                l_ph <= "100";
            elsif l_ph = "100" then
                l_ph <= "000";
                if l_w(17) = '1' then
                    l_w <= l_t;
                    l_i <= l_i - 1;
                elsif l_t(17) = '0' then
                    l_w <= l_t;
                    l_i <= l_i + 1;
                end if;
            end if;
        end if;
    end process;
    l_e <= unsigned(l_w(15 downto 0));

    ---------------------------------------------------------------------------
    -- Along the line, twice: a_e at C_CA, seven clocks ahead of the pixel, says when a new strip begins (a_st) and fetches the record of the stroke
    -- two strips further on (a_i); b_e at C_CB is the pixel's own place in its strip, 1/16 units. Before the line: the first five records.
    ---------------------------------------------------------------------------
    p_cma : process(clk)
        variable v_n, v_w, v_bn : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            a_st <= '0';
            v_n  := ('0' & a_e) + s_px;
            v_w  := v_n - ('0' & r_sp);
            if a_av(C_CA) = '0' then
                a_e <= l_e(15 downto 6);
                if a_av(C_CA - 5) = '0' then
                    a_i <= l_i - 3;
                else
                    a_i  <= a_i + 1;
                    a_st <= '1';
                end if;
            elsif v_w(10) = '0' then
                a_e  <= v_w(9 downto 0);
                a_i  <= a_i + 1;
                a_st <= '1';
            else
                a_e <= v_n(9 downto 0);
            end if;
            a_sd <= a_sd(4 downto 0) & a_st;

            if a_sd(5) = '1' then
                v_bn := resize(s_px, 11) - ('0' & r_sp);
            else
                v_bn := resize(s_px, 11);
            end if;
            if a_av(C_CB) = '0' then
                b_e <= l_e(15 downto 6);
            else
                b_e <= b_e + v_bn(9 downto 0);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- A stroke's record on its way into the window, five clocks:
    --   w2  how far above its stop this line is (1/8 units); how far its dashes have fallen; its splash's turn (16 steps)
    --   w3  above the stop? splash on this line (within its reach now)? the dash's phase: (fall x (4 + m) / 4) over 512 units + its own place
    --   w4  inked? the product for the thickness      w5  half the thickness, 1/8 units; below the stop: none, or half of it (S7)
    ---------------------------------------------------------------------------
    p_ent : process(clk)
        variable v_vt : unsigned(13 downto 0);
        variable v_a, v_b, v_c, v_p : unsigned(11 downto 0);
        variable v_lim : unsigned(6 downto 0);
        variable v_u  : unsigned(5 downto 0);
        variable v_h  : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            w1_h <= unsigned(s_usq(11 downto 0));
            w1_c <= s_hcq;

            w2_vy <= signed(shift_left(resize(w1_h, 15), 2)) - signed(resize(k_d, 15));
            w2_ns <= '0';
            if w1_h(11 downto 5) > 66 then                                -- (2144 half units and more: it meets nothing)
                w2_ns <= '1';
            end if;
            if w1_c(15) = '1' then v_vt := r_vt1; else v_vt := r_vt0; end if;
            w2_yt <= k_d - v_vt;
            w2_sp <= v_vt(10 downto 7) + unsigned(w1_c(6 downto 3));
            w2_c  <= w1_c(14 downto 7);

            w3_ab <= '0';
            if w2_vy(14) = '0' and w2_vy(13 downto 0) /= 0 then
                w3_ab <= '1';
            end if;
            v_u   := unsigned(w2_vy(8 downto 3));
            v_lim := resize(r_rb(7 downto 2), 7) + w2_sp + 3;
            w3_ac <= '0';
            if w2_vy(14 downto 9) = "000000" and w2_ns = '0' and resize(v_u, 7) <= v_lim and v_u >= resize(w2_sp(3 downto 2), 6) then
                w3_ac <= '1';
            end if;
            w3_vy <= unsigned(w2_vy(8 downto 1));
            w3_sp <= w2_sp;
            v_a := w2_yt(11 downto 0);
            v_b := (others => '0');
            v_c := (others => '0');
            if w2_c(7) = '1' then v_b := w2_yt(12 downto 1); end if;
            if w2_c(6) = '1' then v_c := w2_yt(13 downto 2); end if;
            v_p := v_a + v_b + v_c;
            w3_dp <= v_p(11 downto 6) + unsigned(w2_c(5 downto 0));

            w4_on <= '0';
            if w3_dp < r_dty then
                w4_on <= '1';
            end if;
            w4_pl <= f_mul(f_s(w3_dp), r_wg(2 downto 0));
            w4_pq <= f_mul(f_s(w3_dp), r_wg(4 downto 3));
            w4_ab <= w3_ab;
            w4_ac <= w3_ac;
            w4_vy <= w3_vy;
            w4_sp <= w3_sp;

            v_h := resize(unsigned(w4_pl(9 downto 5)), 9) + resize(unsigned(w4_pq(8 downto 2)), 9) + r_w0;
            if v_h(8 downto 6) /= "000" then
                v_h := to_unsigned(63, 9);
            end if;
            w5_on <= w4_on;
            if w4_ab = '0' then
                v_h := '0' & v_h(8 downto 1);
                w5_on <= w4_on and s_pt;
            end if;
            w5_hw <= v_h(5 downto 0);
            w5_ac <= w4_ac;
            w5_vy <= w4_vy;
            w5_sp <= w4_sp;

            -- the window moves on by a strip
            if a_sd(5) = '1' then
                n_ac <= w5_ac & n_ac(4 downto 1);
                for n in 0 to 3 loop
                    n_vy(n) <= n_vy(n + 1);
                    n_sp(n) <= n_sp(n + 1);
                end loop;
                n_vy(4) <= w5_vy;
                n_sp(4) <= w5_sp;
                n_on    <= w5_on & n_on(2 downto 1);
                n_hw(0) <= n_hw(1);
                n_hw(1) <= n_hw(2);
                n_hw(2) <= w5_hw;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The pixel. C_CB + 1: how far it is from its stroke's middle (c1_ab, 1/16 units; c1_s: on the left), and which splashes it looks at. With
    -- two evaluators: the first its own stroke's, else that of the stroke two further on its side, else two further on the other side; the second
    -- the next stroke's on its side, else the one on the other side. With one: the nearest stroke that has one, out to two strips.
    -- Its stroke: ink where it is nearer than half the thickness, soft over one pixel (C_CB + 3), 0 .. 8.
    -- A splash, in the strokes' own leaning frame (across, and up from the stop, 1/4 units):
    --   +2 across: a strip or two, less or more the pixel's own distance   +3 the larger and the smaller of across and up (folded at 45 degrees)
    --   +4 sums   +5 which spoke is nearest (the axis, 22.5 degrees from it, the diagonal; the level one is left out): the two numbers whose
    --      difference is 1.5 x the distance from it; inside the lines' part (R0 .. R1)? inside the drop's (about 7 units beyond)?
    --   +6 that distance   +7 ink: half the thickness less the distance   +8 = C_MX: the splashes and the stroke together (m_st)
    ---------------------------------------------------------------------------
    k_tla <= resize(r_tl, 6) + 4;                                         -- half the thickness + 4 (1/8 pixel steps of ink), early and late in a turn
    k_tlb <= resize(r_tl - r_tl(4 downto 2), 6) + 4;
    k_tda <= resize(r_td, 6) + 4;
    k_tdb <= resize(r_td(4 downto 1), 6) + 4;

    p_pix : process(clk)
        variable v_dx : signed(10 downto 0);
        variable v_s, v_z1, v_z2, v_x : std_logic;
        variable v_bs, v_ax : unsigned(11 downto 0);
        variable v_t, v_k : signed(9 downto 0);
        variable v_d, v_g : signed(9 downto 0);
        variable v_ad : unsigned(8 downto 0);
        variable v_gx : unsigned(3 downto 0);
        variable v_lm : unsigned(3 downto 0);
        variable v_tt : unsigned(5 downto 0);
        variable v_c  : signed(6 downto 0);
        variable v_m  : unsigned(3 downto 0);
        variable v_sl : integer range 0 to 4;
        variable v_kk : std_logic_vector(2 downto 0);
    begin
        if rising_edge(clk) then
            -- C_CB + 1
            v_dx  := signed(resize(b_e, 11)) - signed(resize(r_sp(9 downto 1), 11));
            v_s   := v_dx(10);
            c1_ab <= unsigned(v_dx(9 downto 0) xor (9 downto 0 => v_s));              -- (its size, a sixteenth short on the left)
            c1_on <= n_on(0);
            c1_hw <= n_hw(0);
            for e in 0 to C_NE - 1 loop
                v_sl := 2;  v_kk := "000";
                if C_NE = 2 and e = 0 then
                    if n_ac(2) = '1' then
                        v_sl := 2;  v_kk := "000";
                    elsif n_ac(4) = '1' and (v_s = '0' or n_ac(0) = '0') then
                        v_sl := 4;  v_kk := "10" & v_s;                    -- (bit 0: on the other side of the pixel's stroke)
                    else
                        v_sl := 0;  v_kk := "10" & not v_s;
                    end if;
                    q1_en(e) <= n_ac(2) or n_ac(4) or n_ac(0);
                elsif C_NE = 2 then
                    if n_ac(3) = '1' and (v_s = '0' or n_ac(1) = '0') then
                        v_sl := 3;  v_kk := "01" & v_s;
                    else
                        v_sl := 1;  v_kk := "01" & not v_s;
                    end if;
                    q1_en(e) <= n_ac(3) or n_ac(1);
                else
                    if n_ac(2) = '1' then
                        v_sl := 2;  v_kk := "000";
                    elsif n_ac(3) = '1' and (v_s = '0' or n_ac(1) = '0') then
                        v_sl := 3;  v_kk := "01" & v_s;
                    elsif n_ac(1) = '1' then
                        v_sl := 1;  v_kk := "01" & not v_s;
                    elsif n_ac(4) = '1' and (v_s = '0' or n_ac(0) = '0') then
                        v_sl := 4;  v_kk := "10" & v_s;
                    else
                        v_sl := 0;  v_kk := "10" & not v_s;
                    end if;
                    q1_en(e) <= n_ac(0) or n_ac(1) or n_ac(2) or n_ac(3) or n_ac(4);
                end if;
                q1_vy(e) <= n_vy(v_sl);
                q1_sp(e) <= n_sp(v_sl);
                q1_k(e)  <= v_kk;
            end loop;

            -- the stroke: C_CB + 2, + 3, then it waits
            v_t  := signed(resize(c1_hw, 10)) - signed(resize(c1_ab(9 downto 1), 10));
            c2_t <= v_t;
            c2_on <= c1_on;
            if s_sd = '1' then v_k := shift_right(c2_t, 1) + 4; else v_k := c2_t + 4; end if;
            if c2_on = '0' or v_k(9) = '1' then
                c_sk(3) <= "0000";
            elsif v_k(8 downto 3) /= "000000" then
                c_sk(3) <= "1000";
            else
                c_sk(3) <= unsigned(v_k(3 downto 0));
            end if;
            c_sk(4) <= c_sk(3);  c_sk(5) <= c_sk(4);  c_sk(6) <= c_sk(5);  c_sk(7) <= c_sk(6);

            for e in 0 to C_NE - 1 loop
                -- C_CB + 2: across, 1/16 units -> 1/4; off beyond 63 units
                if q1_k(e)(2) = '1' then
                    v_bs := resize(r_sp & '0', 12);
                else
                    v_bs := resize(r_sp, 12);
                end if;
                if q1_k(e)(2 downto 1) = "00" then
                    v_ax := resize(c1_ab, 12);
                elsif q1_k(e)(0) = '1' then
                    v_ax := v_bs + c1_ab;
                else
                    v_ax := v_bs - c1_ab;
                end if;
                q2_ax(e) <= v_ax(9 downto 2);
                q2_en(e) <= q1_en(e);
                if v_ax(11 downto 10) /= "00" then
                    q2_en(e) <= '0';
                end if;
                q2_vy(e) <= q1_vy(e);
                q2_sp(e) <= q1_sp(e);

                -- C_CB + 3: folded
                if q2_ax(e) > q2_vy(e) then
                    q3_mx(e) <= q2_ax(e);  q3_mn(e) <= q2_vy(e);  q3_s(e) <= '1';
                else
                    q3_mx(e) <= q2_vy(e);  q3_mn(e) <= q2_ax(e);  q3_s(e) <= '0';
                end if;
                q3_en(e) <= q2_en(e);
                q3_sp(e) <= q2_sp(e);

                -- C_CB + 4
                q4_m15(e) <= resize(q3_mn(e), 9) + q3_mn(e)(7 downto 1);
                q4_m5(e)  <= resize(q3_mn(e) & "00", 10) + q3_mn(e);
                q4_x58(e) <= resize(q3_mx(e)(7 downto 1), 8) + q3_mx(e)(7 downto 3);
                q4_r(e)   <= resize(q3_mx(e), 9) + q3_mn(e)(7 downto 2) + q3_mn(e)(7 downto 3);
                q4_mx(e)  <= q3_mx(e);
                q4_mn(e)  <= q3_mn(e);
                q4_s(e)   <= q3_s(e);
                q4_en(e)  <= q3_en(e);
                q4_sp(e)  <= q3_sp(e)(3);
                q4_r0(e)  <= r_ra + ((q3_sp(e) & "000") - q3_sp(e));                          -- + 7 a step
                q4_r1(e)  <= r_rb + ((q3_sp(e) & "00") - ("000" & q3_sp(e)(3 downto 1)));     -- + 3.5 a step (r_rb: 7 units more than the lines' end)

                -- C_CB + 5
                v_z1 := '0';  v_z2 := '0';
                if q4_m5(e) < resize(q4_mx(e), 10) then v_z1 := '1'; end if;
                if q4_m15(e) < resize(q4_mx(e), 9) then v_z2 := '1'; end if;
                if v_z1 = '1' or v_z2 = '1' then
                    q5_a(e) <= q4_m15(e);
                else
                    q5_a(e) <= resize(q4_mx(e), 9);
                end if;
                if v_z1 = '1' then
                    q5_b(e) <= (others => '0');
                elsif v_z2 = '1' then
                    q5_b(e) <= resize(q4_x58(e), 9);
                else
                    q5_b(e) <= resize(q4_mn(e), 9);
                end if;
                q5_en(e) <= q4_en(e) and not (q4_s(e) and v_z1);
                v_g := signed(resize(q4_r(e), 10)) - signed(resize(q4_r1(e), 10));          -- from the drops' radius
                q5_gl(e) <= '0';
                if q4_r(e) >= resize(q4_r0(e), 9) and v_g < -27 then
                    q5_gl(e) <= '1';
                end if;
                v_gx := unsigned(v_g(3 downto 0) xor (3 downto 0 => v_g(9)));
                if q4_sp(e) = '1' then v_lm := '0' & r_dr(3 downto 1); else v_lm := r_dr; end if;
                v_x := '0';
                if v_g(9 downto 4) = "000000" or v_g(9 downto 4) = "111111" then v_x := '1'; end if;
                q5_dr(e) <= '0';
                if v_x = '1' and v_gx <= v_lm then
                    q5_dr(e) <= '1';
                end if;
                q5_sp(e) <= q4_sp(e);

                -- C_CB + 6
                v_d  := signed(resize(q5_a(e), 10)) - signed(resize(q5_b(e), 10));
                v_ad := unsigned(v_d(8 downto 0) xor (8 downto 0 => v_d(9)));
                q6_ad(e) <= v_ad(4 downto 0);
                if v_ad(8 downto 5) /= "0000" then
                    q6_ad(e) <= (others => '1');
                end if;
                q6_gl(e) <= q5_gl(e);
                q6_on(e) <= q5_en(e) and (q5_gl(e) or q5_dr(e));
                q6_sp(e) <= q5_sp(e);

                -- C_CB + 7
                if q6_gl(e) = '1' then
                    if q6_sp(e) = '1' then v_tt := k_tlb; else v_tt := k_tla; end if;
                else
                    if q6_sp(e) = '1' then v_tt := k_tdb; else v_tt := k_tda; end if;
                end if;
                v_c := signed(resize(v_tt, 7)) - signed(resize(q6_ad(e), 7));
                if q6_on(e) = '0' or v_c(6) = '1' then
                    q7_c(e) <= "0000";
                elsif v_c(5 downto 3) /= "000" then
                    q7_c(e) <= "1000";
                else
                    q7_c(e) <= unsigned(v_c(3 downto 0));
                end if;
            end loop;

            -- C_CB + 8 = C_MX
            v_m := c_sk(7);
            for e in 0 to C_NE - 1 loop
                if q7_c(e) > v_m then
                    v_m := q7_c(e);
                end if;
            end loop;
            m_st <= v_m;
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- The border: paper for 12 1/2 units from the picture's edge, then a line of ink to 17. f_x counts the pixel at C_MX - 1 from the left edge of what
    -- is shown, in half units (4 : 3 shows 1,440 units, the others 1,920); down the picture k_d says where the line is (1/8 units, 4 units ahead).
    ---------------------------------------------------------------------------
    p_frm : process(clk)
        variable v_y : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            if a_av(C_MX - 2) = '0' then
                f_x <= (others => '0');
            else
                f_x <= f_x + s_vstep;
            end if;
            f_xp <= '0';  f_xi <= '0';
            if f_x < 25 or (s_sd = '0' and f_x >= 3815) or (s_sd = '1' and f_x >= 2855) then f_xp <= '1'; end if;
            if f_x >= 34 and ((s_sd = '0' and f_x < 3806) or (s_sd = '1' and f_x < 2846)) then f_xi <= '1'; end if;
            v_y := k_d(13 downto 2) - 8;                                  -- the line from the top, half units
            f_yp <= '0';  f_yi <= '0';
            if v_y < 25 or v_y >= 2135 then f_yp <= '1'; end if;
            if v_y >= 34 and v_y < 2126 then f_yi <= '1'; end if;
        end if;
    end process;
    f_pap <= f_xp or f_yp;
    f_lin <= not (f_xi and f_yi);

    ---------------------------------------------------------------------------
    -- Ink over paper. C_MX + 1: rain is the other tone (ink on a light place, paper on a dark one); Negative; the border.
    -- C_MX + 2: paper and (ink - paper) of the chosen inks, the product in two halves; C_MX + 3 = C_E: the sum.
    -- With inks 4 and 5 the rain has a colour of its own, on light and dark places alike.
    ---------------------------------------------------------------------------
    p_mix : process(clk)
        variable v_a, v_k : unsigned(4 downto 0);
        variable v_r  : std_logic_vector(1 downto 0);
        variable v_w  : std_logic_vector(44 downto 0);
        variable v_dy : signed(8 downto 0);
        variable v_du, v_dv : signed(6 downto 0);
        variable v_y  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- C_MX + 1
            v_a := (others => '0');
            if m_st /= 0 then
                v_a := (m_st & '0') - 1 + (m_st & '0');
            end if;
            v_k := i_k;
            if i_tn = '1' then
                if v_a > v_k then v_k := v_a; end if;
            else
                if (not v_a) < v_k then v_k := not v_a; end if;
            end if;
            if s_sw(2) = '1' then
                v_k := not v_k;
            end if;
            v_r := "00";                                                    -- the rain with a colour of its own: as the ink where the print has ink, else as the paper
            if m_st(3 downto 1) /= "000" then
                if (i_tn xor s_sw(2)) = '1' then v_r := "01"; else v_r := "10"; end if;
            end if;
            if f_pap = '1' then
                v_k := (others => '0');  v_r := "00";
            elsif f_lin = '1' then
                v_k := (others => '1');  v_r := "00";
            end if;
            m1_k <= v_k;
            m1_b <= v_r;

            -- C_MX + 2
            v_w  := f_pal(s_ink, s_sw(3), m1_b);
            m2_y0 <= unsigned(v_w(44 downto 37));
            m2_u0 <= signed(v_w(36 downto 30));
            m2_v0 <= signed(v_w(29 downto 23));
            v_dy := signed(v_w(22 downto 14));
            v_du := signed(v_w(13 downto 7));
            v_dv := signed(v_w(6 downto 0));
            m2_yl <= f_mul(v_dy, m1_k(2 downto 0));
            m2_yh <= f_mul(v_dy, m1_k(4 downto 3));
            m2_u  <= f_mul(v_du, m1_k(4 downto 2));
            m2_v  <= f_mul(v_dv, m1_k(4 downto 2));

            -- C_MX + 3: paper + (ink - paper) x k / 32; the colours x k / 28
            v_y  := signed(shift_left(resize(m2_y0, 12), 2)) + resize(shift_right(m2_yl, 3), 12) + resize(m2_yh, 12);
            if v_y(11) = '1' then
                s_ey <= (others => '0');
            else
                s_ey <= unsigned(v_y(9 downto 0));
            end if;
            s_eu <= shift_left(resize(m2_u0, 10), 3) + m2_u;
            s_ev <= shift_left(resize(m2_v0, 10), 3) + m2_v;
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- The processor. Three clocks an instruction: address of the instruction, instruction = address of the number, number; it is used in the
    -- first clock of the next one, which waits while a multiplication (32 or 30) or a shift (2 a place) runs. Starts over at every field start.
    ---------------------------------------------------------------------------
    p_rpm : process(clk)
    begin
        if rising_edge(clk) then
            if c_we = '1' then
                r_pm(to_integer(c_ad)) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_pmq <= r_pm(to_integer(c_ra));
        end if;
    end process;

    c_ad(C_PMA - 1 downto 5) <= unsigned(c_ir(C_PMA - 1 downto 5));
    c_ad(4 downto 2) <= unsigned(c_ir(4 downto 2) or (c_xr(4 downto 2) and (4 downto 2 => c_ir(11) and c_ir(10))));
    c_ad(1) <= c_ir(1) or (c_ir(11) and c_xr(1));
    c_ad(0) <= c_ir(0) or (c_ir(10) and c_xr(0));
    c_ax(8 downto 5) <= unsigned(s_pmq(8 downto 5));                      -- (the same out of the instruction that is just coming in)
    c_ax(4 downto 2) <= unsigned(s_pmq(4 downto 2) or (c_xr(4 downto 2) and (4 downto 2 => s_pmq(11) and s_pmq(10))));
    c_ax(1) <= s_pmq(1) or (s_pmq(11) and c_xr(1));
    c_ax(0) <= s_pmq(0) or (s_pmq(10) and c_xr(0));
    c_ng    <= c_ir(13) and not c_ir(15) and not c_ir(14);                -- sub
    c_ra    <= c_ax when c_ph(0) = '1' else c_pc;

    p_cpu : process(clk)
        variable v_m : std_logic_vector(15 downto 0);
        variable v_s : signed(17 downto 0);
    begin
        if rising_edge(clk) then
            -- numbers from outside (.in)
            case to_integer(c_ax(4 downto 0)) is
                when 0      => c_in <= '0' & registers_in(0) & "00000";
                when 1      => c_in <= '0' & registers_in(1) & "00000";
                when 2      => c_in <= '0' & registers_in(2) & "00000";
                when 3      => c_in <= '0' & registers_in(3) & "00000";
                when 4      => c_in <= '0' & registers_in(4) & "00000";
                when 5      => c_in <= '0' & registers_in(5) & "00000";
                when 6      => c_in <= "0000" & std_logic_vector(u_hi - u_lo) & "000000";
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 9      => c_in <= std_logic_vector(c_qq);
                when 10     => c_in <= std_logic_vector(c_a(15 downto 0));
                when 11     => c_in <= "0000" & std_logic_vector(u_lo) & "000000";
                when 12     => c_in <= "00" & std_logic_vector(k_dl) & x"00";
                when 13     => c_in <= s_sd & "000" & x"000";
                when others => c_in <= (others => '-');
            end case;

            c_we <= '0';
            c_ow <= '0';
            c_ex <= '0';
            if s_fld = '1' then
                c_on <= '1';
                c_ph  <= "00";
                c_pc  <= (others => '0');
                c_cnt <= (others => '0');
                c_mu  <= '0';
            elsif c_on = '1' then
                case to_integer(c_ph) is
                    when 0 =>
                        if c_cnt = 0 then
                            c_ph <= "01";
                        else
                            c_cnt <= c_cnt - 1;
                        end if;
                    when 1 =>
                        c_ph <= "10";
                        c_ir <= s_pmq;
                        c_pc <= c_pc + 1;
                        c_we <= s_pmq(15) and not s_pmq(14) and not s_pmq(9);
                        c_ow <= s_pmq(15) and not s_pmq(14) and s_pmq(9);
                    when others =>
                        c_ph <= "00";
                        c_ex <= not c_ir(15) and not c_ir(14);
                        c_mu <= not c_ir(15) and c_ir(14) and not c_ir(12);
                        if c_ir(15 downto 14) = "01" then                         -- mul, shr
                            if c_ir(12) = '0' then
                                c_cnt <= (not c_ir(13)) & (4 downto 1 => c_ir(13)) & '0';   -- mul 32, mulq 30
                            else
                                c_cnt <= unsigned(c_ir(5 downto 0));
                            end if;
                        end if;
                        if c_ir(15 downto 14) = "11" and (c_ir(13 downto 12) = "00" or (c_ir(12) and c_a(16)) = '1' or (c_ir(13) and not c_a(16)) = '1') then
                            c_pc <= unsigned(c_ir(C_PMA - 1 downto 0));           -- jmp, jn, jp
                        end if;
                end case;
            end if;

            -- the number, upside down for sub
            if c_ir(9) = '1' then
                v_m := c_in;
            else
                v_m := s_pmq;
            end if;
            if c_ph(1) = '1' then
                c_m <= v_m xor (15 downto 0 => c_ng);
            end if;

            -- the accumulator (add / sub / ld, a multiplication's adds; its shifts and shr's)
            v_s := (c_a & '1') + (resize(signed(c_m), 17) & c_ng);
            if c_ph(1) = '1' and c_ir(15 downto 14) = "01" and c_ir(12) = '0' then
                c_a <= (others => '0');
            elsif c_cnt(0) = '1' then
                c_a <= shift_right(c_a, 1);
            elsif c_ex = '1' or (c_mu = '1' and c_qq(0) = '1' and c_cnt(5 downto 1) /= 0) then
                if c_ir(12) = '0' and c_mu = '0' then
                    c_a <= resize(signed(c_m), 17);
                else
                    c_a <= v_s(17 downto 1);
                end if;
            end if;
            if c_ph(1) = '1' and c_ir(15 downto 14) = "01" and c_ir(12) = '0' then     -- (it keeps the last product's low half)
                c_qq <= unsigned(c_a(15 downto 0));
            elsif c_cnt(0) = '1' and c_mu = '1' then
                c_qq <= c_a(0) & c_qq(15 downto 1);
            end if;
        end if;
    end process;

    -- what it hands out (.out): the index register, the time, and a number for the place the index register names
    x_x   <= c_ow and c_ir(8) and c_ir(4);
    x_fc  <= c_ow and c_ir(8) and c_ir(1);
    x_par <= c_ow and c_ir(8) and c_ir(0);
    x_p2  <= x_par when c_xr = "00010" else '0';
    x_p3  <= x_par when c_xr = "00011" else '0';

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if x_x  = '1' then c_xr <= std_logic_vector(c_a(4 downto 0)); end if;
            if x_fc = '1' then s_fc <= unsigned(c_a(12 downto 0)); end if;
            if x_par = '1' then
                case to_integer(unsigned(c_xr)) is
                    when 4      => r_dsl <= c_a(12 downto 0);
                    when 5      => r_sp  <= unsigned(c_a(9 downto 0));
                    when 6      => r_vt0 <= unsigned(c_a(13 downto 0));
                    when 7      => r_vt1 <= unsigned(c_a(13 downto 0));
                    when 8      => r_dty <= unsigned(c_a(5 downto 0));
                    when 9      => r_wg  <= unsigned(c_a(4 downto 0));
                    when 10     => r_w0  <= unsigned(c_a(3 downto 0));
                    when 11     => r_tl  <= unsigned(c_a(4 downto 0));
                    when 12     => r_td  <= unsigned(c_a(4 downto 0));
                    when 13     => r_ra  <= unsigned(c_a(7 downto 0));
                    when 14     => r_rb  <= unsigned(c_a(7 downto 0));
                    when 15     => r_tsl <= c_a(15 downto 0);
                    when 16     => r_ni  <= unsigned(c_a(7 downto 0));
                    when 17     => r_nn  <= unsigned(c_a(7 downto 0));
                    when 18     => r_nx  <= c_a;
                    when 19     => t_th  <= unsigned(c_a(8 downto 0));
                    when 20     => t_gy  <= unsigned(c_a(11 downto 7));
                    when 21     => t_gc  <= unsigned(c_a(3 downto 0));
                    when 22     => r_g0  <= unsigned(c_a(11 downto 0));
                    when 23     => s_ink <= unsigned(c_a(2 downto 0));
                    when 24     => r_tb  <= unsigned(c_a(8 downto 0));
                    when 25     => r_t1  <= unsigned(c_a(8 downto 0));
                    when 26     => r_t2  <= unsigned(c_a(8 downto 0));
                    when 27     => r_te  <= unsigned(c_a(7 downto 0));
                    when 28     => r_su  <= unsigned(c_a(9 downto 0));
                    when 29     => r_sl  <= unsigned(c_a(11 downto 0));
                    when 31     => r_dr  <= unsigned(c_a(3 downto 0));
                    when others => null;
                end case;
            end if;
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- Output: luma x 11/16 of the range (white 767), [1 2 1] / 4, black / neutral outside the line
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_y  : unsigned(13 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_c  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- C_E + 1
            if p_av(C_E) = '1' then                                       -- (outside the line the last pixel stays)
                v_y   := resize(s_ey, 14) + resize(s_ey & '0', 14) + resize(s_ey & "000", 14);
                s_oy0 <= v_y(13 downto 4);
                s_ou0 <= s_eu;
                s_ov0 <= s_ev;
            end if;
            -- C_E + 3
            s_oy1 <= s_oy0;
            v_s   := resize(s_oy0, 12) + resize(s_oy1 & '0', 12) + resize(s_oy2, 12) + 2;
            s_oyf <= v_s(11 downto 2);
            s_ou1 <= s_ou0;
            v_c   := resize(s_ou0, 12) + resize(s_ou1 & '0', 12) + resize(s_ou2, 12) + 2;
            s_ouf <= v_c(11 downto 2);
            s_ov1 <= s_ov0;
            v_c   := resize(s_ov0, 12) + resize(s_ov1 & '0', 12) + resize(s_ov2, 12) + 2;
            s_ovf <= v_c(11 downto 2);
            if p_av(C_E + 2) = '0' then                                   -- the first pixel is its own neighbour on the left, as the last is on the right
                s_oy2 <= s_oy0;
                s_ou2 <= s_ou0;
                s_ov2 <= s_ov0;
            else
                s_oy2 <= s_oy1;
                s_ou2 <= s_ou1;
                s_ov2 <= s_ov1;
            end if;

            -- C_E + 4 (inside the program U is Cb and V is Cr; the hardware has them the other way round)
            if p_av(C_LAT - 1) = '1' then
                s_out.y <= std_logic_vector(s_oyf + 64);
                s_out.u <= (not s_ovf(9)) & std_logic_vector(s_ovf(8 downto 0));
                s_out.v <= (not s_ouf(9)) & std_logic_vector(s_ouf(8 downto 0));
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= p_av(C_LAT - 1);
            s_out.field_n <= s2_fn;
            s_out.vsync_n <= p_vs(C_LAT - 1);
            s_out.hsync_n <= p_hs(C_LAT - 1);
        end if;
    end process;

    data_out <= s_out;

end architecture;
