-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Contrail
-- Author:              czartroniks
--
-- The outline of this moment is white. Behind it stand the outlines of the last moments, each in its own colour, so every movement draws the
-- path it took. Turned up, they blow away to the right, and even a still scene leaves a trail.
--
-- Eight small pictures ("prints", 60 x 32 cells of 4 bits) hold now and the last seven moments. A cell only changes when the scene is well past
-- the next step: that ignores camera noise. Eight readers take turns on one pipeline: all prints are worked out at every eighth pixel, one a
-- clock. What comes out is the distance to the print's outline in pixels, height / slope; between two of those pixels it runs straight. So a
-- pixel has eight distances: the newest line that covers it is drawn, the light around all eight lines is summed.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch (U / V swapped here: inside, U is Cb and V is Cr), source, field start s_fld
--   p_osc     the built-in picture for S11 = Osc: three smooth travelling waves
--   p_rlv     a ring in block RAM carries picture, avid and syncs to the engine's last stages
--   p_cam     K6 on the live picture, its colour (S8)
--   p_own     what K6 fades to: two soft discs of light, a large and a small one, that circle each other
--   p_cell    the cell clock on the finished live picture: 8 x 8 samples a cell; rows and their lines
--   p_sum     sums of a row of cells; a finished row is levelled (and folded, K3) while the row after the next one comes in
--   p_rows    then it goes into the print of now, in the blanking after a line that no longer needs the old one: no line mixes two fields.
--             After a field two lines of its own do the last two rows, then the processor starts
--   p_srv     counts the cells beyond a line, for the automatic levels
--   p_cpu     a tiny processor, once a field: time, knobs, levels, the clock that takes the prints, wind, widths, colours, glow, discs. Its
--             program is in this file, in the lines that start with "--|"; the table r_pm below them is made from those lines.
--             p_reg = what it hands out, p_tab = the tables it fills
--   p_turn .. p_dist    one evaluation a clock, stages c0 .. c25
--   p_lines   eight ramps of distance, their coverage, the greatest of them; the newest print a pixel lies inside of (S9)
--   p_glow    the light around all eight lines, one sum every 8 pixels; straight ramps between
--   p_pix     a pixel: line and glow over the dim scene (S7, S9), negative (S10)
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- No print is ever copied. The eight slots are a ring: cur is the one shown as now. When a moment is to be kept, the new cells go into the next
-- slot (the oldest, no longer shown) for one field while cur is shown both as now and as print 1; then cur moves on.
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it. "cN" = N clocks after a print's turn begins. Slot 0 .. 7 = print 7 .. 0
-- (0 = now): the oldest comes first. Turn u of slot j is at c0 in clock 7 + 8 u + j of the line. Turns 0 and 1 only fetch the columns to the
-- left; turns 2, 3, 4 stand at pixel 0 until everything has settled; turn m + 4 is at pixel 8 m.
--
--   c1 wind   c2 place   c3 c4 row, column   c5 addresses   c6 prints   c7 c8 three rows of a column   c9 .. c13 the spline down
--   c14 .. c18 the spline across   c19 the size of the slope   c20 c21 one over it, how sure the line is, the print's own edge
--   c22 .. c24 distance, quarters of a pixel   c25 on its way to the ramps, and the table of the glow
--   t72 + j ramp of slot j   t73 its size   t74 .. t76 coverage   t77 the greatest so far (.. t84)   t86 the glow's ramps
--   C_P (84)  l_y, l3_c = the live picture, line and sheet      t85 .. t91 the pixel      C_E (92)  s_ey, s_eu, s_ev      C_E + 4 = data_out
--
-- Lengths are in pixels of a picture of 1080 lines, whatever the input.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture contrail of program_top is

    constant C_P   : natural := 84;            -- the stage of l_y, l3_c
    constant C_E   : natural := 92;            -- the engine's last stage
    constant C_LAT : natural := C_E + 4;       -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)
    constant C_PMA : natural := 9;             -- the processor's memory: 2 ** C_PMA words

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

    -- a + x if a bit is set, else a (one LUT a bit, which a sum of gated numbers is not); widths as a
    function f_ad(a, x : signed; b : std_logic) return signed is
    begin
        if b = '1' then
            return a + resize(x, a'length);
        end if;
        return a;
    end function;
    -- a + x / 2 + x / 4 + x / 8 by three bits, one row of adders each
    function f_r3(a, x : signed; b : unsigned(2 downto 0)) return signed is
        variable v : signed(x'length - 1 downto 0);
    begin
        v := x;
        return f_ad(f_ad(f_ad(a, shift_right(v, 1), b(2)), shift_right(v, 2), b(1)), shift_right(v, 3), b(0));
    end function;

    -- one of four, in two LUTs a bit: the first gives a, b or passes the choice between c and d on
    function f_m4(s : unsigned(1 downto 0); a, b, c, d : std_logic_vector(3 downto 0)) return unsigned is
        variable x, r : unsigned(3 downto 0);
    begin
        for i in 0 to 3 loop
            if s(1) = '1' then x(i) := s(0); elsif s(0) = '1' then x(i) := b(i); else x(i) := a(i); end if;
            if s(1) = '0' then r(i) := x(i); elsif x(i) = '1' then r(i) := d(i); else r(i) := c(i); end if;
        end loop;
        return r;
    end function;

    -- e_k counts the eight slots. Which slot stands at stage cN, which pixel (mod 8) at stage tN
    function f_k(k : unsigned(2 downto 0); n : natural) return unsigned is
    begin
        return k - to_unsigned(n mod 8, 3);
    end function;
    function f_x(k : unsigned(2 downto 0); n : natural) return unsigned is
    begin
        return k - to_unsigned((n + 1) mod 8, 3);
    end function;

    -- one over a slope of (1 + (m + 1/2) / 16) x 2 ** n: (1 + r / 8) / 2 ** e, as e & r; h: two thirds of it (720 lines)
    function f_over(m : unsigned(3 downto 0); h : std_logic) return unsigned is
        type t_o is array (0 to 31) of unsigned(3 downto 0);
        variable r : t_o;
        variable a, b, q : natural;
    begin
        for i in 0 to 31 loop
            a := 512;
            b := 33 + 2 * (i mod 16);
            if i > 15 then a := 1024; b := 3 * b; end if;
            q := (2 * a + b) / (2 * b);
            if q > 15 then q := 15; end if;
            if q >= 8 then
                r(i) := to_unsigned(q - 8, 4);
            else
                q := (4 * a + b) / (2 * b);
                if q > 15 then q := 15; end if;
                r(i) := to_unsigned(q, 4);
            end if;
        end loop;
        return r(to_integer(unsigned(std_logic_vector'(h & std_logic_vector(m)))));
    end function;

    -- how much of the glow is left where its light is y: 43.5 / (1 + 0.8 y), y in steps of 32 / 752
    function f_tone(y : unsigned(5 downto 0)) return unsigned is
        type t_t is array (0 to 63) of unsigned(5 downto 0);
        variable r : t_t;
    begin
        for i in 0 to 63 loop
            r(i) := to_unsigned((327120 + 3824 + 128 * i) / (7648 + 256 * i), 6);
        end loop;
        return r(to_integer(y));
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16 is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_r32 is array (0 to 255)  of std_logic_vector(31 downto 0);
    type t_pr  is array (0 to 2047) of std_logic_vector(3 downto 0);
    type t_pm  is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    signal r_lv : t_r32 := (others => (others => '0'));     -- the live picture, avid and syncs
    signal r_ca : t_r16 := (others => (others => '1'));     -- four rows of cells coming in: sums, then finished cells (light, like the empty prints)
    signal r_p0, r_p1, r_p2, r_p3 : t_pr := (others => "1111");   -- the prints, slots 0 .. 3: slot, row / 4, column; row mod 4 = the RAM. Empty = light
    signal r_p4, r_p5, r_p6, r_p7 : t_pr := (others => "1111");   -- slots 4 .. 7
    signal r_st : t_r32 := (others => (others => '0'));     -- a slot's two finished columns: height and slope down of each
    signal r_ks, r_kg : t_r16 := (0 | 1 => x"8800", others => x"0000");   -- the prints' colours: for the sheet, for the glow. Print, Cb or Cr
    signal r_gl : t_r16 := (others => (others => '0'));     -- the glow by distance (128 .. 255)

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    -- ld m, add m, sub m, st m;  mul m: a = a x m / 65536;  shr n;  jmp, jn (a < 0), jp (a >= 0);  <name an input, >name an output
    -- First the work of a field, then, line by line for as long as the field lasts, the two discs of the program's own scene
    --
    --| .in  k1 0
    --| .in  k5 4                ; (6 = 0)
    --| .in  n 8                 ; cells counted beyond the line, 0 .. 512
    --| .in  cls 9               ; where the numbers of this class of lines begin in the colour RAM
    --| .in  ft 10               ; the length of a field, 1/1200 s
    --| .in  nxt 11              ; the colour RAM's word at >ra, which goes on by one: at the start the constants of the straight parts, noted as {value}
    --| .in  fl 12               ; a, rounded down to 2048s
    --| .in  x4 13               ; 4 a
    --| .in  fy 14               ; rows of cells above the next line, 512 = 1
    --| .out x 8 4
    --| .out thr 8 3
    --| .out low 8 2
    --| .out g 8 1
    --| .out cam 8 0
    --| .out cc 7 4
    --| .out fc 7 3
    --| .out sl 7 2
    --| .out ws 7 1
    --| .out w7 7 0
    --| .out wk 6 4
    --| .out ta 6 3
    --| .out td 6 2
    --| .out dim 6 1
    --| .out dmo 6 0
    --| .out dq 5 4              ; these wait for the end of the line, dl is the last of them
    --| .out dd 5 3
    --| .out dl 5 2
    --| .out ra 5 1
    --
    --| ; time for Osc, 75 a second
    --| start:  ld   fc
    --|         add  <ft
    --|         st   fc
    --|         shr  4
    --|         st   >fc
    --
    --| ; knobs, 32 a count: a held one follows once it is 4 or more counts away. h = K1 K2 K3 K4, h5 = K5 K6 - P12
    --|         ld   three
    --| hold:   st   xv
    --|         st   >x
    --|         ld   <k1[x]
    --|         sub  h[x]
    --|         sub  c128
    --|         jp   hold1
    --|         add  c256
    --|         jp   hold2
    --| hold1:  ld   <k1[x]
    --|         st   h[x]
    --| hold2:  ld   <k5[x]
    --|         sub  h5[x]
    --|         sub  c128
    --|         jp   hold3
    --|         add  c256
    --|         jp   hold4
    --| hold3:  ld   <k5[x]
    --|         st   h5[x]
    --| hold4:  ld   xv
    --|         sub  one
    --|         jp   hold
    --
    --| ; levels: tg = how far the dark bound is from 0 and the light one from the top (32 a code). Four fields take turns: is there too much beyond
    --| ; the dark one, beyond the light one (then out), too little beyond the dark one, the light one, a step further in (then in). A step that
    --| ; repeats doubles
    --|         ld   lp
    --|         shr  14
    --|         st   >x                  ; bit 0: which bound, bit 1: in
    --|         ld   <n
    --|         sub  lo+3                ; 26 of the 1,920 cells are too many, 13 enough
    --|         st   t
    --|         ld   lp
    --|         jn   lin
    --|         ld   t
    --|         jn   lno
    --|         ld   tg[b]
    --|         sub  st[x]
    --|         st   tg[b]
    --|         sub  c2048
    --|         jp   lyes
    --|         ld   c2048
    --|         st   tg[b]
    --|         jmp  lno
    --| lin:    ld   t
    --|         add  <n
    --|         jp   lno
    --|         ld   tg
    --|         add  tg+1
    --|         add  st[x]
    --|         sub  cmax                ; never closer together than 0.2
    --|         jp   lno
    --|         ld   tg[b]
    --|         add  st[x]
    --|         st   tg[b]
    --| lyes:   ld   st[x]
    --|         sub  num
    --|         jp   lnext
    --|         ld   st[x]
    --|         add  st[x]
    --|         jmp  lset
    --| lno:    ld   c512
    --| lset:   st   st[x]
    --| lnext:  ld   lp                  ; the line for the next count
    --|         add  c16k
    --|         st   lp
    --|         shr  14
    --|         st   >x
    --|         ld   lp
    --|         jn   lin2
    --|         ld   tg[b]
    --|         jmp  lthr
    --| lin2:   ld   tg[b]
    --|         add  st[x]
    --| lthr:   st   >thr
    --
    --| ; the range between the bounds in use becomes 0 .. 1; K3: one outline (x 1.9, the middle at 0.45), or folded, with two or three
    --|         ld   <nxt                ; {32767}
    --|         sub  us
    --|         sub  us+1
    --|         st   r
    --|         ld   h+2
    --|         mul  <nxt                ; {12287}
    --|         shr  11
    --|         st   >x
    --|         ld   r
    --|         mul  lo[x]
    --|         add  us
    --|         st   >low
    --|         ld   y
    --|         mul  z[x]
    --|         st   >g                  ; (x goes with it)
    --
    --| ; K1: the moments after now, N = 2 .. 7, glide: r+1 = 2048 N.  K2: how far the glow reaches: r+2 = 1024 (2.6 w + 3.75) units
    --|         ld   h
    --|         mul  <nxt                ; {24559}
    --|         ld   <fl
    --|         add  num
    --|         sub  r+1
    --|         shr  3
    --|         add  r+1
    --|         st   r+1
    --|         ld   <nxt                ; {41574}
    --|         mul  h+1
    --|         add  <nxt                ; {7035}
    --|         st   r+2
    --
    --| ; P12 eases. From one print to the next: 20 + (1920 / N - 20) P (0.7 + 0.3 P), 1/1200 s
    --|         ld   h5+3
    --|         sub  ep
    --|         shr  2
    --|         add  ep
    --|         st   ep
    --|         mul  <nxt                ; {19661}
    --|         add  <nxt                ; {22938}
    --|         st   t
    --|         ld   ep
    --|         mul  t
    --|         st   t
    --|         ld   y+1
    --|         mul  <nxt                ; {1920}
    --|         sub  z+3
    --|         ld   <x4
    --|         mul  t
    --|         add  z+3
    --|         st   r+3
    --
    --| ; is it time to take one? num+3 = the time since
    --|         ld   zero
    --|         st   tk
    --|         ld   num+3
    --|         add  <ft
    --|         sub  r+3
    --|         jn   tk1
    --|         st   num+3
    --|         ld   c16k
    --|         st   tk
    --|         ld   num+3               ; more than a whole one left (P12 was turned): start anew
    --|         sub  r+3
    --|         jn   tk2
    --|         ld   zero
    --|         jmp  tk3
    --| tk1:    add  r+3
    --| tk3:    st   num+3
    --| tk2:
    --| ; four quotients y = 32768 num / r, bit by bit: 2^27 / range, 65536 / N, the glow's, ph = how much of the time to the next print is over.
    --| ; The bounds ease on the way
    --|         ld   three
    --| qu:     st   xv
    --|         st   >x
    --|         ld   tg[b]
    --|         sub  us[b]
    --|         shr  3
    --|         add  us[b]
    --|         st   us[b]
    --|         ld   num[x]
    --|         st   t
    --|         ld   one                 ; its leading one says when it is full
    --| qu1:    st   y[x]
    --|         ld   t
    --|         add  t
    --|         sub  r[x]
    --|         jn   qu2
    --|         st   t
    --|         ld   one
    --|         jmp  qu3
    --| qu2:    add  r[x]
    --|         st   t
    --|         ld   zero
    --| qu3:    add  y[x]
    --|         add  y[x]
    --|         add  cm32k
    --|         jp   qu4
    --|         sub  cm32k
    --|         jmp  qu1
    --| qu4:    st   y[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   qu
    --
    --| ; the oldest print shown = N - ph, rounded up; it fades in the second half of its last interval
    --|         ld   y+3
    --|         shr  4
    --|         st   ph                  ; 2048 = 1
    --|         ld   r+1
    --|         sub  ph
    --|         st   e
    --|         add  <nxt                ; {2047}
    --|         st   t
    --|         ld   <fl
    --|         st   v
    --|         add  <nxt                ; {1023}
    --|         sub  t
    --|         jp   fd1
    --|         ld   zero
    --| fd1:    st   t                   ; how much of it has gone, 1024 = 1
    --|         add  v
    --|         add  tk
    --|         st   >sl
    --|         ld   t
    --|         ld   <x4
    --|         ld   <x4
    --|         st   t
    --
    --| ; K4: the scene's light; under the oldest sheet; its colour, K6 in it (S7 and S8 take them away in p_reg)
    --|         ld   <nxt                ; {32736}
    --|         sub  h+3
    --|         mul  <nxt                ; {28712}
    --|         st   di
    --|         st   >dim
    --|         mul  t
    --|         st   >dmo
    --|         ld   <nxt                ; {54200}
    --|         mul  di
    --|         mul  h5+1
    --|         st   >cc
    --|         ld   h5+1
    --|         add  c256
    --|         st   >cam
    --
    --| ; the wind: q = (P - 0.45) / 0.55, q (0.25 + 0.75 q) x 3680 / N a print, 1/256 column; print 7 stands at 6 + ph times that
    --|         ld   ep
    --|         sub  <nxt                ; {14731}
    --|         jp   wn1
    --|         ld   zero
    --| wn1:    st   q
    --|         mul  <nxt                ; {7598}
    --|         add  q
    --|         add  <nxt                ; {6697}
    --|         st   t
    --|         ld   q
    --|         add  q
    --|         mul  t
    --|         mul  y+1
    --|         st   t
    --|         st   >ws
    --|         ld   ph
    --|         ld   <x4
    --|         add  <nxt                ; {49152}
    --|         mul  t
    --|         st   >w7
    --
    --| ; K5: where its colours begin
    --|         ld   h5
    --|         mul  <nxt                ; {20470}
    --|         ld   <fl
    --|         mul  <nxt                ; {960}
    --|         add  h5+2                ; (16)
    --|         st   pb
    --
    --| ; the program's own scene: two discs opposite each other on an ellipse, once round in 11 seconds. Lengths: 181 = 8 units
    --|         ld   <ft
    --|         ld   <x4
    --|         ld   <x4
    --|         st   v
    --|         add  v
    --|         st   v
    --|         mul  sn
    --|         st   t
    --|         ld   cs
    --|         sub  t
    --|         st   cs
    --|         ld   v
    --|         mul  cs
    --|         add  sn
    --|         st   sn
    --|         ld   <nxt                ; {12218}
    --|         add  sn
    --|         st   cy
    --|         ld   <nxt                ; {12218}
    --|         sub  sn
    --|         st   cy+1
    --|         ld   cs
    --|         shr  1
    --|         add  cs
    --|         st   v
    --
    --| ; widths: wp = 1024 (half a line + 1 pixel); wm = 0.9 x 1024 half a line: its loss with age, and where the glow begins to fall
    --|         ld   <cls
    --|         st   >ra
    --|         ld   h+1
    --|         mul  <nxt                ; {15990}
    --|         add  <nxt                ; {1229}
    --|         st   t
    --|         ld   <nxt                ; {58982}
    --|         mul  t
    --|         st   wm
    --|         ld   t
    --|         add  c1024
    --|         st   wp
    --|         ld   <nxt                ; {32768}
    --|         mul  y+2
    --|         sub  c10k                ; (reach 6 pixels at least: it is worked out every 8)
    --|         jn   rt1
    --|         ld   zero
    --| rt1:    add  c10k
    --|         st   rt
    --
    --| ; the discs' first numbers: across
    --|         ld   <nxt                ; {5793}
    --|         st   hx
    --|         ld   <nxt                ; {21720}
    --|         st   xm
    --|         ld   one
    --| dc:     st   xv
    --|         st   >x
    --|         ld   zero
    --|         sub  v
    --|         st   v
    --|         add  xm
    --|         st   t
    --|         mul  t
    --|         st   q
    --|         ld   rr[b]
    --|         sub  q
    --|         st   qx[b]
    --|         ld   t
    --|         mul  hx
    --|         st   dx[b]
    --|         ld   xv
    --|         sub  one
    --|         jp   dc
    --
    --| ; the prints: width and colour of each. Now first; its colour stays white
    --|         ld   wp
    --|         st   >wk
    --|         ld   e
    --| pr:     st   e                   ; how long it has still to live, 2048 = a moment
    --|         sub  c1024
    --|         jn   pr1
    --|         ld   mone
    --|         jmp  pr2
    --| pr1:    ld   <x4
    --|         ld   <x4
    --|         ld   <x4
    --| pr2:    st   fa                  ; 65536 = 1, less in the second half of the last one
    --|         ld   r+1                 ; f, its place in the row, 8192 = 1
    --|         sub  e
    --|         ld   <x4
    --|         mul  y+1
    --|         st   f
    --|         ld   <x4
    --|         mul  wm
    --|         st   t
    --|         ld   wp
    --|         sub  t
    --|         st   t
    --|         ld   fa
    --|         mul  t
    --|         st   >wk
    --|         ld   f                   ; five pieces, 2048 each
    --|         shr  2
    --|         add  f
    --|         st   t
    --|         ld   <fl
    --|         st   v
    --|         mul  c192
    --|         add  pb
    --|         st   >ra
    --|         ld   t
    --|         sub  v
    --|         ld   <x4
    --|         ld   <x4
    --|         st   fr
    --|         ld   two
    --| co:     st   xv                  ; light, Cb, Cr
    --|         ld   fr
    --|         mul  <nxt
    --|         add  <nxt
    --|         st   t
    --|         ld   fa
    --|         mul  t
    --|         st   >td
    --|         ld   xv
    --|         sub  one
    --|         jp   co
    --|         ld   e
    --|         sub  c2048
    --|         jp   pr
    --
    --| ; the glow by distance in pixels, 128 .. 255: a piece of 16 a field
    --|         ld   gp
    --|         sub  c256
    --|         jn   gl0
    --|         ld   wm
    --|         st   gd
    --|         ld   c128
    --|         st   gp
    --| gl0:    ld   gp
    --|         st   >ta
    --|         ld   c15
    --| gl:     st   xv
    --|         ld   gd
    --|         jn   gl1
    --|         sub  c1024
    --|         st   gd
    --|         ld   c30720
    --|         jmp  gl2
    --| gl1:    ld   gv
    --|         mul  rt
    --|         st   t
    --|         ld   gv
    --|         sub  t
    --| gl2:    st   gv
    --|         st   >td
    --|         ld   xv
    --|         sub  one
    --|         jp   gl
    --|         ld   gp
    --|         add  h5+2
    --|         st   gp
    --
    --| ; LINE BY LINE: the two discs in the next line. q2 = (R^2 - distance^2) / 2 at its left end
    --| ln:     ld   <fy
    --|         ld   <x4
    --|         mul  c24435
    --|         st   yv
    --|         ld   one
    --| ln1:    st   xv
    --|         st   >x
    --|         ld   yv
    --|         sub  cy[b]
    --|         jp   ln2
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --| ln2:    st   t
    --|         mul  t
    --|         st   t
    --|         ld   qx[b]
    --|         sub  t
    --|         st   q2[b]
    --|         ld   xv
    --|         sub  one
    --|         jp   ln1
    --|         ld   q2
    --|         st   >dq
    --|         ld   dx
    --|         st   >dd
    --|         ld   q2+1
    --|         st   >dq
    --|         ld   dx+1
    --|         st   >dl
    --|         jmp  ln
    --
    --| .data
    --| .align 4
    --| h:      26189, 11458, 19642, 26189
    --| h5:     1637, 32736, 16, 23570
    --| st:     512, 512, 512, 512
    --| lo:     12245, 0, 0, 26
    --| z:      15565, 16384, 24576, 20
    --| num:    4096, 4096, 4096, 0
    --| r:      19199, 14336, 14303, 80
    --| y:      6991, 9362, 9383, 0
    --| tg:     3072, 9216
    --| us:     3072, 9216
    --| rr:     480, 144
    --| qx:     0, 0
    --| dx:     0, 0
    --| cy:     0, 0
    --| q2:     0, 0
    --| zero:   0
    --| one:    1
    --| two:    2
    --| three:  3
    --| mone:   -1
    --| c15:    15
    --| c128:   128
    --| c192:   192
    --| c256:   256
    --| c512:   512
    --| c1024:  1024
    --| c2048:  2048
    --| cmax:   27130
    --| c10k:   10923
    --| c16k:   16384
    --| c30720: 30720
    --| cm32k:  -32768
    --| c24435: 24435
    --| fc:     0
    --| lp:     0
    --| xv:     0
    --| t:      0
    --| v:      0
    --| q:      0
    --| ep:     23570
    --| tk:     0
    --| ph:     0
    --| e:      0
    --| di:     0
    --| pb:     16
    --| wp:     0
    --| wm:     0
    --| rt:     0
    --| hx:     0
    --| xm:     0
    --| fa:     0
    --| f:      0
    --| fr:     0
    --| gp:     128
    --| gd:     3000
    --| gv:     0
    --| yv:     0
    --| cs:     6516
    --| sn:     0
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"01E0",  -- 000 start  ld   fc
        x"120A",  -- 001        add  <ft
        x"81E0",  -- 002        st   fc
        x"5008",  -- 003        shr  4
        x"8288",  -- 004        st   >fc
        x"01D1",  -- 005        ld   three
        x"81E2",  -- 006 hold   st   xv
        x"8310",  -- 007        st   >x
        x"0E00",  -- 008        ld   <k1[x]
        x"3DA0",  -- 009        sub  h[x]
        x"31D4",  -- 010        sub  c128
        x"E00E",  -- 011        jp   hold1
        x"11D6",  -- 012        add  c256
        x"E010",  -- 013        jp   hold2
        x"0E00",  -- 014 hold1  ld   <k1[x]
        x"8DA0",  -- 015        st   h[x]
        x"0E04",  -- 016 hold2  ld   <k5[x]
        x"3DA4",  -- 017        sub  h5[x]
        x"31D4",  -- 018        sub  c128
        x"E016",  -- 019        jp   hold3
        x"11D6",  -- 020        add  c256
        x"E018",  -- 021        jp   hold4
        x"0E04",  -- 022 hold3  ld   <k5[x]
        x"8DA4",  -- 023        st   h5[x]
        x"01E2",  -- 024 hold4  ld   xv
        x"31CF",  -- 025        sub  one
        x"E006",  -- 026        jp   hold
        x"01E1",  -- 027        ld   lp
        x"501C",  -- 028        shr  14
        x"8310",  -- 029        st   >x                  ; bit 0: which bound, bit 1: in
        x"0208",  -- 030        ld   <n
        x"31AF",  -- 031        sub  lo+3                ; 26 of the 1,920 cells are too many, 13 enough
        x"81E3",  -- 032        st   t
        x"01E1",  -- 033        ld   lp
        x"D02D",  -- 034        jn   lin
        x"01E3",  -- 035        ld   t
        x"D03E",  -- 036        jn   lno
        x"05C0",  -- 037        ld   tg[b]
        x"3DA8",  -- 038        sub  st[x]
        x"85C0",  -- 039        st   tg[b]
        x"31D9",  -- 040        sub  c2048
        x"E038",  -- 041        jp   lyes
        x"01D9",  -- 042        ld   c2048
        x"85C0",  -- 043        st   tg[b]
        x"C03E",  -- 044        jmp  lno
        x"01E3",  -- 045 lin    ld   t
        x"1208",  -- 046        add  <n
        x"E03E",  -- 047        jp   lno
        x"01C0",  -- 048        ld   tg
        x"11C1",  -- 049        add  tg+1
        x"1DA8",  -- 050        add  st[x]
        x"31DA",  -- 051        sub  cmax                ; never closer together than 0.2
        x"E03E",  -- 052        jp   lno
        x"05C0",  -- 053        ld   tg[b]
        x"1DA8",  -- 054        add  st[x]
        x"85C0",  -- 055        st   tg[b]
        x"0DA8",  -- 056 lyes   ld   st[x]
        x"31B4",  -- 057        sub  num
        x"E040",  -- 058        jp   lnext
        x"0DA8",  -- 059        ld   st[x]
        x"1DA8",  -- 060        add  st[x]
        x"C03F",  -- 061        jmp  lset
        x"01D7",  -- 062 lno    ld   c512
        x"8DA8",  -- 063 lset   st   st[x]
        x"01E1",  -- 064 lnext  ld   lp                  ; the line for the next count
        x"11DC",  -- 065        add  c16k
        x"81E1",  -- 066        st   lp
        x"501C",  -- 067        shr  14
        x"8310",  -- 068        st   >x
        x"01E1",  -- 069        ld   lp
        x"D049",  -- 070        jn   lin2
        x"05C0",  -- 071        ld   tg[b]
        x"C04B",  -- 072        jmp  lthr
        x"05C0",  -- 073 lin2   ld   tg[b]
        x"1DA8",  -- 074        add  st[x]
        x"8308",  -- 075 lthr   st   >thr
        x"020B",  -- 076        ld   <nxt                ; {32767}
        x"31C2",  -- 077        sub  us
        x"31C3",  -- 078        sub  us+1
        x"81B8",  -- 079        st   r
        x"01A2",  -- 080        ld   h+2
        x"420B",  -- 081        mul  <nxt                ; {12287}
        x"5016",  -- 082        shr  11
        x"8310",  -- 083        st   >x
        x"01B8",  -- 084        ld   r
        x"4DAC",  -- 085        mul  lo[x]
        x"11C2",  -- 086        add  us
        x"8304",  -- 087        st   >low
        x"01BC",  -- 088        ld   y
        x"4DB0",  -- 089        mul  z[x]
        x"8302",  -- 090        st   >g                  ; (x goes with it)
        x"01A0",  -- 091        ld   h
        x"420B",  -- 092        mul  <nxt                ; {24559}
        x"020C",  -- 093        ld   <fl
        x"11B4",  -- 094        add  num
        x"31B9",  -- 095        sub  r+1
        x"5006",  -- 096        shr  3
        x"11B9",  -- 097        add  r+1
        x"81B9",  -- 098        st   r+1
        x"020B",  -- 099        ld   <nxt                ; {41574}
        x"41A1",  -- 100        mul  h+1
        x"120B",  -- 101        add  <nxt                ; {7035}
        x"81BA",  -- 102        st   r+2
        x"01A7",  -- 103        ld   h5+3
        x"31E6",  -- 104        sub  ep
        x"5004",  -- 105        shr  2
        x"11E6",  -- 106        add  ep
        x"81E6",  -- 107        st   ep
        x"420B",  -- 108        mul  <nxt                ; {19661}
        x"120B",  -- 109        add  <nxt                ; {22938}
        x"81E3",  -- 110        st   t
        x"01E6",  -- 111        ld   ep
        x"41E3",  -- 112        mul  t
        x"81E3",  -- 113        st   t
        x"01BD",  -- 114        ld   y+1
        x"420B",  -- 115        mul  <nxt                ; {1920}
        x"31B3",  -- 116        sub  z+3
        x"020D",  -- 117        ld   <x4
        x"41E3",  -- 118        mul  t
        x"11B3",  -- 119        add  z+3
        x"81BB",  -- 120        st   r+3
        x"01CE",  -- 121        ld   zero
        x"81E7",  -- 122        st   tk
        x"01B7",  -- 123        ld   num+3
        x"120A",  -- 124        add  <ft
        x"31BB",  -- 125        sub  r+3
        x"D087",  -- 126        jn   tk1
        x"81B7",  -- 127        st   num+3
        x"01DC",  -- 128        ld   c16k
        x"81E7",  -- 129        st   tk
        x"01B7",  -- 130        ld   num+3               ; more than a whole one left (P12 was turned): start anew
        x"31BB",  -- 131        sub  r+3
        x"D089",  -- 132        jn   tk2
        x"01CE",  -- 133        ld   zero
        x"C088",  -- 134        jmp  tk3
        x"11BB",  -- 135 tk1    add  r+3
        x"81B7",  -- 136 tk3    st   num+3
        x"01D1",  -- 137 tk2    ld   three
        x"81E2",  -- 138 qu     st   xv
        x"8310",  -- 139        st   >x
        x"05C0",  -- 140        ld   tg[b]
        x"35C2",  -- 141        sub  us[b]
        x"5006",  -- 142        shr  3
        x"15C2",  -- 143        add  us[b]
        x"85C2",  -- 144        st   us[b]
        x"0DB4",  -- 145        ld   num[x]
        x"81E3",  -- 146        st   t
        x"01CF",  -- 147        ld   one                 ; its leading one says when it is full
        x"8DBC",  -- 148 qu1    st   y[x]
        x"01E3",  -- 149        ld   t
        x"11E3",  -- 150        add  t
        x"3DB8",  -- 151        sub  r[x]
        x"D09C",  -- 152        jn   qu2
        x"81E3",  -- 153        st   t
        x"01CF",  -- 154        ld   one
        x"C09F",  -- 155        jmp  qu3
        x"1DB8",  -- 156 qu2    add  r[x]
        x"81E3",  -- 157        st   t
        x"01CE",  -- 158        ld   zero
        x"1DBC",  -- 159 qu3    add  y[x]
        x"1DBC",  -- 160        add  y[x]
        x"11DE",  -- 161        add  cm32k
        x"E0A5",  -- 162        jp   qu4
        x"31DE",  -- 163        sub  cm32k
        x"C094",  -- 164        jmp  qu1
        x"8DBC",  -- 165 qu4    st   y[x]
        x"01E2",  -- 166        ld   xv
        x"31CF",  -- 167        sub  one
        x"E08A",  -- 168        jp   qu
        x"01BF",  -- 169        ld   y+3
        x"5008",  -- 170        shr  4
        x"81E8",  -- 171        st   ph                  ; 2048 = 1
        x"01B9",  -- 172        ld   r+1
        x"31E8",  -- 173        sub  ph
        x"81E9",  -- 174        st   e
        x"120B",  -- 175        add  <nxt                ; {2047}
        x"81E3",  -- 176        st   t
        x"020C",  -- 177        ld   <fl
        x"81E4",  -- 178        st   v
        x"120B",  -- 179        add  <nxt                ; {1023}
        x"31E3",  -- 180        sub  t
        x"E0B7",  -- 181        jp   fd1
        x"01CE",  -- 182        ld   zero
        x"81E3",  -- 183 fd1    st   t                   ; how much of it has gone, 1024 = 1
        x"11E4",  -- 184        add  v
        x"11E7",  -- 185        add  tk
        x"8284",  -- 186        st   >sl
        x"01E3",  -- 187        ld   t
        x"020D",  -- 188        ld   <x4
        x"020D",  -- 189        ld   <x4
        x"81E3",  -- 190        st   t
        x"020B",  -- 191        ld   <nxt                ; {32736}
        x"31A3",  -- 192        sub  h+3
        x"420B",  -- 193        mul  <nxt                ; {28712}
        x"81EA",  -- 194        st   di
        x"8242",  -- 195        st   >dim
        x"41E3",  -- 196        mul  t
        x"8241",  -- 197        st   >dmo
        x"020B",  -- 198        ld   <nxt                ; {54200}
        x"41EA",  -- 199        mul  di
        x"41A5",  -- 200        mul  h5+1
        x"8290",  -- 201        st   >cc
        x"01A5",  -- 202        ld   h5+1
        x"11D6",  -- 203        add  c256
        x"8301",  -- 204        st   >cam
        x"01E6",  -- 205        ld   ep
        x"320B",  -- 206        sub  <nxt                ; {14731}
        x"E0D1",  -- 207        jp   wn1
        x"01CE",  -- 208        ld   zero
        x"81E5",  -- 209 wn1    st   q
        x"420B",  -- 210        mul  <nxt                ; {7598}
        x"11E5",  -- 211        add  q
        x"120B",  -- 212        add  <nxt                ; {6697}
        x"81E3",  -- 213        st   t
        x"01E5",  -- 214        ld   q
        x"11E5",  -- 215        add  q
        x"41E3",  -- 216        mul  t
        x"41BD",  -- 217        mul  y+1
        x"81E3",  -- 218        st   t
        x"8282",  -- 219        st   >ws
        x"01E8",  -- 220        ld   ph
        x"020D",  -- 221        ld   <x4
        x"120B",  -- 222        add  <nxt                ; {49152}
        x"41E3",  -- 223        mul  t
        x"8281",  -- 224        st   >w7
        x"01A4",  -- 225        ld   h5
        x"420B",  -- 226        mul  <nxt                ; {20470}
        x"020C",  -- 227        ld   <fl
        x"420B",  -- 228        mul  <nxt                ; {960}
        x"11A6",  -- 229        add  h5+2                ; (16)
        x"81EB",  -- 230        st   pb
        x"020A",  -- 231        ld   <ft
        x"020D",  -- 232        ld   <x4
        x"020D",  -- 233        ld   <x4
        x"81E4",  -- 234        st   v
        x"11E4",  -- 235        add  v
        x"81E4",  -- 236        st   v
        x"41F9",  -- 237        mul  sn
        x"81E3",  -- 238        st   t
        x"01F8",  -- 239        ld   cs
        x"31E3",  -- 240        sub  t
        x"81F8",  -- 241        st   cs
        x"01E4",  -- 242        ld   v
        x"41F8",  -- 243        mul  cs
        x"11F9",  -- 244        add  sn
        x"81F9",  -- 245        st   sn
        x"020B",  -- 246        ld   <nxt                ; {12218}
        x"11F9",  -- 247        add  sn
        x"81CA",  -- 248        st   cy
        x"020B",  -- 249        ld   <nxt                ; {12218}
        x"31F9",  -- 250        sub  sn
        x"81CB",  -- 251        st   cy+1
        x"01F8",  -- 252        ld   cs
        x"5002",  -- 253        shr  1
        x"11F8",  -- 254        add  cs
        x"81E4",  -- 255        st   v
        x"0209",  -- 256        ld   <cls
        x"8222",  -- 257        st   >ra
        x"01A1",  -- 258        ld   h+1
        x"420B",  -- 259        mul  <nxt                ; {15990}
        x"120B",  -- 260        add  <nxt                ; {1229}
        x"81E3",  -- 261        st   t
        x"020B",  -- 262        ld   <nxt                ; {58982}
        x"41E3",  -- 263        mul  t
        x"81ED",  -- 264        st   wm
        x"01E3",  -- 265        ld   t
        x"11D8",  -- 266        add  c1024
        x"81EC",  -- 267        st   wp
        x"020B",  -- 268        ld   <nxt                ; {32768}
        x"41BE",  -- 269        mul  y+2
        x"31DB",  -- 270        sub  c10k                ; (reach 6 pixels at least: it is worked out every 8)
        x"D111",  -- 271        jn   rt1
        x"01CE",  -- 272        ld   zero
        x"11DB",  -- 273 rt1    add  c10k
        x"81EE",  -- 274        st   rt
        x"020B",  -- 275        ld   <nxt                ; {5793}
        x"81EF",  -- 276        st   hx
        x"020B",  -- 277        ld   <nxt                ; {21720}
        x"81F0",  -- 278        st   xm
        x"01CF",  -- 279        ld   one
        x"81E2",  -- 280 dc     st   xv
        x"8310",  -- 281        st   >x
        x"01CE",  -- 282        ld   zero
        x"31E4",  -- 283        sub  v
        x"81E4",  -- 284        st   v
        x"11F0",  -- 285        add  xm
        x"81E3",  -- 286        st   t
        x"41E3",  -- 287        mul  t
        x"81E5",  -- 288        st   q
        x"05C4",  -- 289        ld   rr[b]
        x"31E5",  -- 290        sub  q
        x"85C6",  -- 291        st   qx[b]
        x"01E3",  -- 292        ld   t
        x"41EF",  -- 293        mul  hx
        x"85C8",  -- 294        st   dx[b]
        x"01E2",  -- 295        ld   xv
        x"31CF",  -- 296        sub  one
        x"E118",  -- 297        jp   dc
        x"01EC",  -- 298        ld   wp
        x"8250",  -- 299        st   >wk
        x"01E9",  -- 300        ld   e
        x"81E9",  -- 301 pr     st   e                   ; how long it has still to live, 2048 = a moment
        x"31D8",  -- 302        sub  c1024
        x"D132",  -- 303        jn   pr1
        x"01D2",  -- 304        ld   mone
        x"C135",  -- 305        jmp  pr2
        x"020D",  -- 306 pr1    ld   <x4
        x"020D",  -- 307        ld   <x4
        x"020D",  -- 308        ld   <x4
        x"81F1",  -- 309 pr2    st   fa                  ; 65536 = 1, less in the second half of the last one
        x"01B9",  -- 310        ld   r+1                 ; f, its place in the row, 8192 = 1
        x"31E9",  -- 311        sub  e
        x"020D",  -- 312        ld   <x4
        x"41BD",  -- 313        mul  y+1
        x"81F2",  -- 314        st   f
        x"020D",  -- 315        ld   <x4
        x"41ED",  -- 316        mul  wm
        x"81E3",  -- 317        st   t
        x"01EC",  -- 318        ld   wp
        x"31E3",  -- 319        sub  t
        x"81E3",  -- 320        st   t
        x"01F1",  -- 321        ld   fa
        x"41E3",  -- 322        mul  t
        x"8250",  -- 323        st   >wk
        x"01F2",  -- 324        ld   f                   ; five pieces, 2048 each
        x"5004",  -- 325        shr  2
        x"11F2",  -- 326        add  f
        x"81E3",  -- 327        st   t
        x"020C",  -- 328        ld   <fl
        x"81E4",  -- 329        st   v
        x"41D5",  -- 330        mul  c192
        x"11EB",  -- 331        add  pb
        x"8222",  -- 332        st   >ra
        x"01E3",  -- 333        ld   t
        x"31E4",  -- 334        sub  v
        x"020D",  -- 335        ld   <x4
        x"020D",  -- 336        ld   <x4
        x"81F3",  -- 337        st   fr
        x"01D0",  -- 338        ld   two
        x"81E2",  -- 339 co     st   xv                  ; light, Cb, Cr
        x"01F3",  -- 340        ld   fr
        x"420B",  -- 341        mul  <nxt
        x"120B",  -- 342        add  <nxt
        x"81E3",  -- 343        st   t
        x"01F1",  -- 344        ld   fa
        x"41E3",  -- 345        mul  t
        x"8244",  -- 346        st   >td
        x"01E2",  -- 347        ld   xv
        x"31CF",  -- 348        sub  one
        x"E153",  -- 349        jp   co
        x"01E9",  -- 350        ld   e
        x"31D9",  -- 351        sub  c2048
        x"E12D",  -- 352        jp   pr
        x"01F4",  -- 353        ld   gp
        x"31D6",  -- 354        sub  c256
        x"D168",  -- 355        jn   gl0
        x"01ED",  -- 356        ld   wm
        x"81F5",  -- 357        st   gd
        x"01D4",  -- 358        ld   c128
        x"81F4",  -- 359        st   gp
        x"01F4",  -- 360 gl0    ld   gp
        x"8248",  -- 361        st   >ta
        x"01D3",  -- 362        ld   c15
        x"81E2",  -- 363 gl     st   xv
        x"01F5",  -- 364        ld   gd
        x"D172",  -- 365        jn   gl1
        x"31D8",  -- 366        sub  c1024
        x"81F5",  -- 367        st   gd
        x"01DD",  -- 368        ld   c30720
        x"C177",  -- 369        jmp  gl2
        x"01F6",  -- 370 gl1    ld   gv
        x"41EE",  -- 371        mul  rt
        x"81E3",  -- 372        st   t
        x"01F6",  -- 373        ld   gv
        x"31E3",  -- 374        sub  t
        x"81F6",  -- 375 gl2    st   gv
        x"8244",  -- 376        st   >td
        x"01E2",  -- 377        ld   xv
        x"31CF",  -- 378        sub  one
        x"E16B",  -- 379        jp   gl
        x"01F4",  -- 380        ld   gp
        x"11A6",  -- 381        add  h5+2
        x"81F4",  -- 382        st   gp
        x"020E",  -- 383 ln     ld   <fy
        x"020D",  -- 384        ld   <x4
        x"41DF",  -- 385        mul  c24435
        x"81F7",  -- 386        st   yv
        x"01CF",  -- 387        ld   one
        x"81E2",  -- 388 ln1    st   xv
        x"8310",  -- 389        st   >x
        x"01F7",  -- 390        ld   yv
        x"35CA",  -- 391        sub  cy[b]
        x"E18C",  -- 392        jp   ln2
        x"81E3",  -- 393        st   t
        x"01CE",  -- 394        ld   zero
        x"31E3",  -- 395        sub  t
        x"81E3",  -- 396 ln2    st   t
        x"41E3",  -- 397        mul  t
        x"81E3",  -- 398        st   t
        x"05C6",  -- 399        ld   qx[b]
        x"31E3",  -- 400        sub  t
        x"85CC",  -- 401        st   q2[b]
        x"01E2",  -- 402        ld   xv
        x"31CF",  -- 403        sub  one
        x"E184",  -- 404        jp   ln1
        x"01CC",  -- 405        ld   q2
        x"8230",  -- 406        st   >dq
        x"01C8",  -- 407        ld   dx
        x"8228",  -- 408        st   >dd
        x"01CD",  -- 409        ld   q2+1
        x"8230",  -- 410        st   >dq
        x"01C9",  -- 411        ld   dx+1
        x"8224",  -- 412        st   >dl
        x"C17F",  -- 413        jmp  ln
        x"0000",  -- 414
        x"0000",  -- 415
        x"664D",  -- 416 h      26189, 11458, 19642, 26189
        x"2CC2",  -- 417        26189, 11458, 19642, 26189
        x"4CBA",  -- 418        26189, 11458, 19642, 26189
        x"664D",  -- 419        26189, 11458, 19642, 26189
        x"0665",  -- 420 h5     1637, 32736, 16, 23570
        x"7FE0",  -- 421        1637, 32736, 16, 23570
        x"0010",  -- 422        1637, 32736, 16, 23570
        x"5C12",  -- 423        1637, 32736, 16, 23570
        x"0200",  -- 424 st     512, 512, 512, 512
        x"0200",  -- 425        512, 512, 512, 512
        x"0200",  -- 426        512, 512, 512, 512
        x"0200",  -- 427        512, 512, 512, 512
        x"2FD5",  -- 428 lo     12245, 0, 0, 26
        x"0000",  -- 429        12245, 0, 0, 26
        x"0000",  -- 430        12245, 0, 0, 26
        x"001A",  -- 431        12245, 0, 0, 26
        x"3CCD",  -- 432 z      15565, 16384, 24576, 20
        x"4000",  -- 433        15565, 16384, 24576, 20
        x"6000",  -- 434        15565, 16384, 24576, 20
        x"0014",  -- 435        15565, 16384, 24576, 20
        x"1000",  -- 436 num    4096, 4096, 4096, 0
        x"1000",  -- 437        4096, 4096, 4096, 0
        x"1000",  -- 438        4096, 4096, 4096, 0
        x"0000",  -- 439        4096, 4096, 4096, 0
        x"4AFF",  -- 440 r      19199, 14336, 14303, 80
        x"3800",  -- 441        19199, 14336, 14303, 80
        x"37DF",  -- 442        19199, 14336, 14303, 80
        x"0050",  -- 443        19199, 14336, 14303, 80
        x"1B4F",  -- 444 y      6991, 9362, 9383, 0
        x"2492",  -- 445        6991, 9362, 9383, 0
        x"24A7",  -- 446        6991, 9362, 9383, 0
        x"0000",  -- 447        6991, 9362, 9383, 0
        x"0C00",  -- 448 tg     3072, 9216
        x"2400",  -- 449        3072, 9216
        x"0C00",  -- 450 us     3072, 9216
        x"2400",  -- 451        3072, 9216
        x"01E0",  -- 452 rr     480, 144
        x"0090",  -- 453        480, 144
        x"0000",  -- 454 qx     0, 0
        x"0000",  -- 455        0, 0
        x"0000",  -- 456 dx     0, 0
        x"0000",  -- 457        0, 0
        x"0000",  -- 458 cy     0, 0
        x"0000",  -- 459        0, 0
        x"0000",  -- 460 q2     0, 0
        x"0000",  -- 461        0, 0
        x"0000",  -- 462 zero   0
        x"0001",  -- 463 one    1
        x"0002",  -- 464 two    2
        x"0003",  -- 465 three  3
        x"FFFF",  -- 466 mone   -1
        x"000F",  -- 467 c15    15
        x"0080",  -- 468 c128   128
        x"00C0",  -- 469 c192   192
        x"0100",  -- 470 c256   256
        x"0200",  -- 471 c512   512
        x"0400",  -- 472 c1024  1024
        x"0800",  -- 473 c2048  2048
        x"69FA",  -- 474 cmax   27130
        x"2AAB",  -- 475 c10k   10923
        x"4000",  -- 476 c16k   16384
        x"7800",  -- 477 c30720 30720
        x"8000",  -- 478 cm32k  -32768
        x"5F73",  -- 479 c24435 24435
        x"0000",  -- 480 fc     0
        x"0000",  -- 481 lp     0
        x"0000",  -- 482 xv     0
        x"0000",  -- 483 t      0
        x"0000",  -- 484 v      0
        x"0000",  -- 485 q      0
        x"5C12",  -- 486 ep     23570
        x"0000",  -- 487 tk     0
        x"0000",  -- 488 ph     0
        x"0000",  -- 489 e      0
        x"0000",  -- 490 di     0
        x"0010",  -- 491 pb     16
        x"0000",  -- 492 wp     0
        x"0000",  -- 493 wm     0
        x"0000",  -- 494 rt     0
        x"0000",  -- 495 hx     0
        x"0000",  -- 496 xm     0
        x"0000",  -- 497 fa     0
        x"0000",  -- 498 f      0
        x"0000",  -- 499 fr     0
        x"0080",  -- 500 gp     128
        x"0BB8",  -- 501 gd     3000
        x"0000",  -- 502 gv     0
        x"0000",  -- 503 yv     0
        x"1974",  -- 504 cs     6516
        x"0000",  -- 505 sn     0
        others => x"0000"
        -- >>>
    );

    ---------------------------------------------------------------------------
    -- The colour RAM. Its first contents: the palettes (K5) and numbers for the processor
    ---------------------------------------------------------------------------
    signal r_kl : t_r16 := (
        -- 0 .. 15: the colours of the prints, two words each (light 9 bits; Cb, Cr 7 bits). Now is white
        x"8800", x"8800", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000",
        -- Spectrum: five pieces of the way from young to old, each: for light, Cb, Cr twice the way to the next piece, and the value
        x"3BA2", x"1B79", x"C6BE", x"E9AD", x"AE3E", x"31BF", x"D69C", x"394A", x"2714", x"CD0C", x"9E94", x"08DE",
        x"0724", x"2498", x"5E20", x"E096", x"F6E6", x"D828", x"C054", x"282A", x"34E6", x"0FA6", x"4C42", x"D39B",
        x"17A8", x"0854", x"E1A4", x"2A19", x"4794", x"F9BC",
        -- Fire: five pieces of the way from young to old, each: for light, Cb, Cr twice the way to the next piece, and the value
        x"ED0C", x"374A", x"0C72", x"DC29", x"0CFA", x"1037", x"EEA0", x"2DD0", x"0B6C", x"E262", x"0B14", x"16B4",
        x"F032", x"2520", x"0A62", x"E818", x"0930", x"1C3E", x"F1C6", x"1D39", x"095A", x"ED49", x"0748", x"20D6",
        x"F35A", x"161C", x"0852", x"F1F6", x"0564", x"247A",
        -- Ice: five pieces of the way from young to old, each: for light, Cb, Cr twice the way to the next piece, and the value
        x"EA18", x"3712", x"0D16", x"0D23", x"0FD6", x"DB0B", x"EC0E", x"2C1E", x"0B38", x"13AE", x"0E66", x"E2F6",
        x"EE00", x"2225", x"095A", x"194A", x"0CF0", x"EA29", x"EFF6", x"1925", x"077E", x"1DF7", x"0B80", x"F0A1",
        x"F1EA", x"1120", x"05A2", x"21B6", x"0A0C", x"F661",
        -- Pink and Green: five pieces of the way from young to old, each: for light, Cb, Cr twice the way to the next piece, and the value
        x"00A4", x"21F7", x"F642", x"0DC1", x"D98A", x"29EB", x"000C", x"2249", x"F74C", x"08E2", x"DDD2", x"16B0",
        x"FF70", x"224F", x"F856", x"0488", x"E216", x"0599", x"FED8", x"2207", x"F962", x"00B3", x"E65E", x"F6A4",
        x"FE3E", x"2173", x"FA6C", x"FD64", x"EAA4", x"E9D3",
        -- White: five pieces of the way from young to old, each: for light, Cb, Cr twice the way to the next piece, and the value
        x"F7D0", x"4453", x"0000", x"0080", x"0000", x"0080", x"F7D2", x"403B", x"0000", x"0080", x"0000", x"0080",
        x"F7D0", x"3C24", x"0000", x"0080", x"0000", x"0080", x"F7D2", x"380C", x"0000", x"0080", x"0000", x"0080",
        x"F7D0", x"33F5", x"0000", x"0080", x"0000", x"0080",
        -- the constants of the straight parts of the program, in its order
        x"7FFF", x"2FFF", x"5FEF", x"A266", x"1B7B", x"4CCD", x"599A", x"0780", x"07FF", x"03FF", x"7FE0", x"7028",
        x"D3B8", x"398B", x"1DAE", x"1A29", x"C000", x"4FF6", x"03C0", x"2FBA", x"2FBA", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        -- 1080 lines: K2 on the line's width, its least; 0.9; the glow's loss from pixel to pixel; the discs' step across, their middle
        x"3E76", x"04CD", x"E666", x"8000", x"16A1", x"54D8", x"0000", x"0000",
        -- 720 lines: K2 on the line's width, its least; 0.9; the glow's loss from pixel to pixel; the discs' step across, their middle
        x"29A4", x"0333", x"E666", x"C000", x"21F2", x"54D8", x"0000", x"0000",
        -- 576 lines: K2 on the line's width, its least; 0.9; the glow's loss from pixel to pixel; the discs' step across, their middle
        x"1F3B", x"0266", x"E666", x"FFFF", x"2D42", x"3FA2", x"0000", x"0000",
        -- 480 lines: K2 on the line's width, its least; 0.9; the glow's loss from pixel to pixel; the discs' step across, their middle
        x"1F3B", x"0266", x"E666", x"FFFF", x"2D42", x"3FA2", x"0000", x"0000"
    );
    ---------------------------------------------------------------------------

    signal s_lvq, s_stq : std_logic_vector(31 downto 0) := (others => '0');
    signal s_caq, s_pmq, s_klq, s_ksq, s_kgq, s_glq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_pq0, s_pq1, s_pq2, s_pq3, s_pq4, s_pq5, s_pq6, s_pq7 : std_logic_vector(3 downto 0) := (others => '1');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_lv : signal is true;
    attribute no_rw_check of r_ca : signal is true;
    attribute no_rw_check of r_p0 : signal is true;
    attribute no_rw_check of r_p1 : signal is true;
    attribute no_rw_check of r_p2 : signal is true;
    attribute no_rw_check of r_p3 : signal is true;
    attribute no_rw_check of r_p4 : signal is true;
    attribute no_rw_check of r_p5 : signal is true;
    attribute no_rw_check of r_p6 : signal is true;
    attribute no_rw_check of r_p7 : signal is true;
    attribute no_rw_check of r_st : signal is true;
    attribute no_rw_check of r_kl : signal is true;
    attribute no_rw_check of r_ks : signal is true;
    attribute no_rw_check of r_kg : signal is true;
    attribute no_rw_check of r_gl : signal is true;
    attribute no_rw_check of r_pm : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";            -- lines a frame: 1080 / 720 / 576 / 480
    signal s_il   : std_logic := '0';                                -- interlaced: half the lines a field
    signal s_ft   : unsigned(5 downto 0) := to_unsigned(20, 6);      -- the length of a field, 1/1200 s
    signal s_vstep : unsigned(2 downto 0) := "010";                  -- a pixel in halves of a unit = in 1/64 of a cell
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_lc   : unsigned(5 downto 0)  := to_unsigned(59, 6);     -- the last column of cells
    signal s_inc  : unsigned(15 downto 0) := to_unsigned(1942, 16);  -- rows of cells a line, 0.16

    ---------------------------------------------------------------------------
    -- Generated avid
    ---------------------------------------------------------------------------
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_go   : std_logic;
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    ---------------------------------------------------------------------------
    -- Input side
    ---------------------------------------------------------------------------
    signal s1_y, s2_y, s3_y, s4_y : unsigned(9 downto 0) := (others => '0');
    signal s1_u, s2_u, s1_v, s2_v : unsigned(9 downto 1) := (others => '0');
    signal s3_u, s3_v : std_logic_vector(8 downto 0) := (others => '0');   -- colour with its source chosen, signed
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s5_y   : unsigned(9 downto 0) := (others => '0');
    signal s_av   : std_logic_vector(6 downto 5) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(2 downto 0) := (others => '0');         -- the pixel at t5
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11

    -- Osc
    signal o_ph   : unsigned(1 downto 0) := "00";
    signal o_vx   : unsigned(12 downto 0) := (others => '0');
    signal o_vy   : unsigned(11 downto 0) := (others => '0');
    signal o_ra, o_rb, o_rc, o_op : unsigned(11 downto 0) := (others => '0');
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

    -- the live picture at the engine's end
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_P - 4) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto C_P - 7) := (others => '1');
    signal l0_y, l1_y, l2_y : unsigned(9 downto 0) := (others => '0');
    signal s_par  : std_logic := '0';                                -- odd pixel, as it goes into the ring
    signal l0_c, l2_c, l3_c : signed(8 downto 0) := (others => '0');
    signal l1_ca  : signed(11 downto 0) := (others => '0');
    signal l1_cb  : signed(12 downto 0) := (others => '0');
    signal l1_d   : signed(10 downto 0) := (others => '0');
    signal l2_pa  : signed(13 downto 0) := (others => '0');
    signal l2_pb  : signed(14 downto 0) := (others => '0');
    signal l_y    : unsigned(9 downto 0) := (others => '0');

    -- the program's own scene
    signal w1_q, w2_q : signed(21 downto 0) := (others => '0');      -- R^2 - distance^2 of two discs, 17.5 (8 units = 1); they change places every clock
    signal w1_d, w2_d : signed(13 downto 0) := (others => '0');      -- its step, 9.5
    signal w_on, w_t  : std_logic := '0';
    signal w_a, w_b   : unsigned(7 downto 0) := (others => '0');     -- the light of the one, of the other
    signal s_ow   : unsigned(9 downto 0) := (others => '0');         -- what the light fades to with K6, at stage C_P - 3

    -- cell clock
    signal h_x, h_nx : unsigned(11 downto 0) := (others => '0');     -- the pixel at C_P in columns, 6.6
    signal h_p    : unsigned(4 downto 0) := (others => '0');         -- clocks since the cell began
    signal h_go   : std_logic;
    signal h_s, h_0, h_run, h_vl, h_ok, h_end : std_logic := '0';    -- a sample; a cell's first; a line runs; a line after the field; a cell is done; past the last
    signal h_cp   : unsigned(5 downto 0) := (others => '0');         -- the column before
    signal c_go, c_end : std_logic := '0';
    signal k_fy   : unsigned(21 downto 0) := (others => '0');        -- rows of cells, 6.16, at the middle of this line; of the next one
    signal k_nx   : unsigned(21 downto 0);
    signal k_l0, k_l1, k_cnt : std_logic := '0';                     -- first / second line of a row; a line with samples
    signal k_r2   : std_logic;                                       -- the row before the last one is there
    signal q_lv   : std_logic := '0';                                -- this line levels a row

    -- sums, levels
    signal s_cs   : unsigned(12 downto 0) := (others => '0');
    signal s_sm, s_ct : unsigned(15 downto 0) := (others => '0');
    signal s_caa  : std_logic_vector(7 downto 0);
    signal s_cwa  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_ca1, s_cwd : std_logic_vector(15 downto 0) := (others => '0');
    signal s_cwe  : std_logic := '0';
    signal s_mean : unsigned(12 downto 0);
    signal y_t    : signed(13 downto 0) := (others => '0');          -- the cell less the dark bound, 8 a code
    signal y_a    : unsigned(12 downto 0) := (others => '0');
    signal y_v    : unsigned(7 downto 0) := (others => '0');

    -- rows into the prints; the steps after a field
    signal z_run, z_i, z_end : std_logic := '0';
    signal x_go, x_run, x_end : std_logic := '0';
    signal x_c, x_s : unsigned(5 downto 0) := (others => '0');       -- its column as the old cell is read; as the new one is
    signal x_r    : unsigned(4 downto 0) := (others => '0');         -- which row
    signal x_d    : std_logic_vector(7 downto 1) := (others => '0');
    signal s_ly   : unsigned(10 downto 0) := (others => '0');        -- the line's place in rows, 5.6 (or the row that is moved)
    signal s_mwa  : unsigned(10 downto 0) := (others => '0');
    signal s_mwd  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_mwe  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_wsl  : unsigned(2 downto 0) := (others => '0');         -- the slot that is written

    -- cells beyond a line
    signal s_thr  : unsigned(9 downto 0) := to_unsigned(96, 10);     -- the line, counted from the dark end or (s_inv) from the light end
    signal s_inv  : std_logic := '0';
    signal s_byd, s_smp : std_logic := '0';
    signal s_cnt  : unsigned(9 downto 0) := (others => '0');         -- stops at 512

    -- the processor
    signal c_on   : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(C_PMA - 1 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra : unsigned(C_PMA - 1 downto 0);
    signal c_xr   : std_logic_vector(1 downto 0) := "00";
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal c_go2  : std_logic := '0';                                -- the numbers of the next line may be written
    signal w_x, w_thr, w_low, w_g, w_cam, w_cc, w_fc, w_sl, w_ws, w_w7, w_wk, w_ta, w_td, w_dim, w_dmo, w_ra, w_dq, w_dd, w_dl, w_tw : std_logic;

    -- what it hands out
    signal s_low  : unsigned(12 downto 0) := to_unsigned(512, 13);   -- the dark bound, 8 a code
    signal s_g    : unsigned(10 downto 0) := to_unsigned(292, 11);   -- gain: 256 = 1 on 2048 of 8 a code
    signal s_cam  : unsigned(6 downto 0) := to_unsigned(64, 7);      -- camera strength, 0 .. 64
    signal s_nc   : unsigned(6 downto 0) := (others => '0');         -- 64 - that
    signal s_cc   : unsigned(6 downto 0) := (others => '0');         -- the scene's colour
    signal s_fc   : unsigned(11 downto 0) := (others => '0');        -- time for Osc
    signal s_cur, s_nv : unsigned(2 downto 0) := (others => '0');    -- the slot of now; the oldest print shown
    signal s_fo   : unsigned(1 downto 0) := "00";                    -- how much of the oldest has faded, quarters
    signal s_tk   : std_logic := '0';                                -- a moment is taken in this field
    signal s_zn   : unsigned(1 downto 0) := "00";                    -- K3: one, two, three outlines
    signal s_ws, s_w7 : unsigned(11 downto 0) := (others => '0');    -- wind: a print's step, print 7 (1/256 column)
    signal s_dim, s_dmo : unsigned(6 downto 0) := (others => '0');   -- the scene's light; the same under the oldest sheet
    type t_wk is array (0 to 7) of unsigned(5 downto 0);
    signal s_wk   : t_wk := (others => (others => '0'));             -- half a line's width + 1/2, quarters of a pixel, by slot
    signal t_wa   : unsigned(7 downto 0) := (others => '0');         -- tables: address
    signal t_f    : std_logic_vector(1 downto 0) := "00";            -- a colour's light comes first, and waits in t_y for Cb and Cr
    signal t_y    : signed(8 downto 0) := (others => '0');
    signal t_ra   : unsigned(7 downto 0) := (others => '0');         -- the processor reads the colour RAM: address, on
    signal t_rd   : std_logic := '0';

    -- the turns, c1 .. c5
    signal g_go1, g_go2, g_go3 : std_logic := '0';
    signal e_k, e_up : unsigned(2 downto 0) := (others => '0');
    signal e_ini  : std_logic;                                       -- (the first two turns, 24 clocks later)
    signal p_x    : unsigned(8 downto 0) := (others => '0');         -- the turn's pixel in columns, 6.3
    signal f1_m, f1_z, f1_f, f1_s, f2_m, f2_z, f2_f, f2_s : std_logic := '0';   -- turn 0; 1; 1 or 2; 5 and later
    signal w1     : unsigned(11 downto 0) := (others => '1');        -- c1: how far the wind has moved the print, 1/256 column, all bits turned round
    signal u2     : signed(12 downto 0) := (others => '0');          -- c2: the place in the print across, 7.6
    signal wy2    : unsigned(8 downto 0) := (others => '0');         -- the wind's way down, rows 3.6
    signal m2, m3 : unsigned(3 downto 0) := (others => '0');         -- how far the print's own edge is put outside, 8 units
    signal v3     : unsigned(11 downto 0) := (others => '0');        -- c3: the place down, 6.6
    signal x3     : signed(6 downto 0) := (others => '0');
    signal x4     : unsigned(5 downto 0) := (others => '0');         -- c4
    signal r4     : unsigned(4 downto 0) := (others => '0');
    signal t4, b4, o4 : std_logic := '0';                            -- first row, last row, below it
    signal a5_c   : unsigned(5 downto 0) := (others => '0');         -- c5
    signal a5_s   : unsigned(2 downto 0) := (others => '0');
    signal a5_0, a5_1, a5_3 : unsigned(2 downto 0) := (others => '0');
    signal m5_s, m6_s : unsigned(1 downto 0) := "00";
    signal t5, b5, t6, b6, h6 : std_logic := '0';
    signal q7_0, q7_1, q7_2, q7_3 : std_logic_vector(3 downto 0) := (others => '1');   -- c7
    signal m7_a, m7_b, m7_c : unsigned(1 downto 0) := "00";
    signal p8_a, p8_b, p8_c : unsigned(3 downto 0) := (others => '1');   -- c8: three rows of one column

    -- the spline down (c9 .. c13) and across (c14 .. c18)
    type t_u3 is array (natural range <>) of unsigned(2 downto 0);
    signal yu     : t_u3(4 to 9)  := (others => (others => '0'));    -- the place in the cell down: upper three bits, lower three bits
    signal yl     : t_u3(4 to 10) := (others => (others => '0'));
    signal d9_d, d10_d : signed(4 downto 0) := (others => '0');
    signal d9_e, d10_e : signed(5 downto 0) := (others => '0');
    signal d9_m, d10_m, d11_m : signed(4 downto 0) := (others => '0');
    signal d10_s  : signed(7 downto 0) := (others => '0');           -- slope, eighths of a step; 1/64
    signal d11_s  : signed(10 downto 0) := (others => '0');
    signal d11_t, d12_t : signed(11 downto 0) := (others => '0');
    signal d12_s, d13_s : signed(6 downto 0) := (others => '0');     -- slope, quarters
    signal d12_v  : signed(10 downto 0) := (others => '0');          -- height, 1/128 of a step
    signal d13_v  : signed(8 downto 0) := (others => '0');           -- 1/32
    signal l_v, m_v : signed(8 downto 0) := (others => '0');         -- c13: the two columns before
    signal l_s, m_s : signed(6 downto 0) := (others => '0');
    signal s_std  : std_logic_vector(31 downto 0) := (others => '0');
    type t_u6 is array (natural range <>) of unsigned(5 downto 0);
    signal u_r    : t_u6(11 to 17) := (others => (others => '0'));   -- the place in the cell across
    signal n11, n12, n13 : std_logic := '0';                         -- the next turn is in the next column
    signal a14_d, a15_d : signed(9 downto 0) := (others => '0');
    signal a14_e, a15_e : signed(10 downto 0) := (others => '0');
    signal a14_m, a15_m, a16_m : signed(9 downto 0) := (others => '0');
    signal a15_s, a16_s : signed(11 downto 0) := (others => '0');    -- slope across, quarters of 1/32 step
    signal a16_t  : signed(12 downto 0) := (others => '0');
    signal a17_t  : signed(9 downto 0) := (others => '0');
    signal g14_p, g14_n, g15_p : signed(6 downto 0) := (others => '0');
    signal g15_d  : signed(7 downto 0) := (others => '0');
    signal g16_y  : signed(8 downto 0) := (others => '0');
    signal g17_x, g17_y, g18_h, g18_l : unsigned(8 downto 0) := (others => '0');
    signal g19    : unsigned(9 downto 0) := (others => '0');         -- the size of the slope, 1/32 step a column
    signal h17, h18, h19, h20, h21 : signed(11 downto 0) := (others => '0');   -- height, 1/256 step

    -- distance (c19 .. c25)
    signal n20_e, e21 : unsigned(2 downto 0) := (others => '0');
    signal n20_m  : unsigned(3 downto 0) := (others => '0');
    signal r21, r22 : unsigned(2 downto 0) := (others => '0');
    signal x19    : signed(8 downto 0) := (others => '0');           -- how far inside its print this place is, 8 units
    signal y20    : signed(10 downto 0) := (others => '0');          -- how far below the print's last line, 2 units
    signal f20    : std_logic := '0';                                -- beyond the print's left edge
    signal l20, j20, i21, i22, i23, i24, i25 : unsigned(1 downto 0) := "00";   -- how sure: 0, 1/4, 1/2, 1
    signal t21, t22, t23, t24, t25 : unsigned(1 downto 0) := "00";   -- the same for the glow
    signal s21, s22, s23, s24, s25 : unsigned(1 downto 0) := "00";   -- the same for the sheet (S9)
    signal o21, o22, o23 : unsigned(4 downto 0) := (others => '0');  -- how much farther away the glow is taken to be, 4 pixels
    signal f21, f22, f23, f24 : std_logic := '0';                    -- far outside
    signal d22    : signed(13 downto 0) := (others => '0');          -- distance, 1/16 pixel
    signal d23    : signed(14 downto 0) := (others => '0');
    signal d24    : signed(6 downto 0) := (others => '0');           -- 1/4 pixel, held at 16 pixels
    signal d25    : signed(6 downto 0) := (others => '1');           -- the same, all bits turned round
    signal a24    : unsigned(6 downto 0) := (others => '0');         -- whole pixels, without its sign

    -- eight ramps, their coverage, the greatest
    type t_n11 is array (0 to 7) of signed(10 downto 0);
    type t_n9  is array (0 to 7) of signed(8 downto 0);
    type t_n7  is array (0 to 7) of unsigned(6 downto 0);
    type t_n8  is array (0 to 7) of unsigned(7 downto 0);
    type t_n5  is array (0 to 7) of unsigned(4 downto 0);
    type t_n4  is array (0 to 7) of unsigned(3 downto 0);
    type t_n3  is array (0 to 7) of unsigned(2 downto 0);
    type t_n2  is array (0 to 7) of unsigned(1 downto 0);
    signal n_a    : t_n11 := (others => (others => '0'));            -- t72 + j: distance, 1/32 pixel
    signal n_s    : t_n9  := (others => (others => '0'));
    signal n_i, n_r : t_n2 := (others => "00");                      -- how sure the line is, the sheet
    signal n_b    : t_n7  := (others => (others => '0'));            -- t73: 127 - its size, 1/8 pixel
    signal n_f, n_g : std_logic_vector(7 downto 0) := (others => '1');
    signal n_t    : t_n8  := (others => (others => '0'));            -- t74
    signal n_c, n_e, n_w : t_n4 := (others => (others => '0'));      -- t75, t76 coverage; t77 the greatest so far
    signal n_k    : t_n3  := (others => (others => '0'));            -- its print
    signal n_z    : t_n5  := (others => (others => '0'));            -- t73: the newest print this pixel lies in, how sure (0 = none)
    signal z81, z82, z83, z84 : unsigned(4 downto 0) := (others => '0');

    -- the glow
    signal g_par2 : std_logic := '0';
    signal g26    : unsigned(6 downto 0) := (others => '0');
    signal k26    : std_logic_vector(15 downto 0) := (others => '0');
    signal g27_yl, g27_yh, g27_cl : signed(10 downto 0) := (others => '0');
    signal g27_ch : signed(9 downto 0) := (others => '0');
    signal g28_y  : unsigned(10 downto 0) := (others => '0');
    signal g28_c, g29_c : signed(10 downto 0) := (others => '0');
    signal g29_m  : signed(11 downto 0) := (others => '0');
    signal g29_t  : unsigned(5 downto 0) := (others => '0');
    signal g30_l, g30_h : signed(14 downto 0) := (others => '0');
    signal g31    : signed(11 downto 0) := (others => '0');
    signal r_y    : unsigned(12 downto 0) := (others => '0');
    signal r_ys   : signed(10 downto 0) := (others => '0');
    signal r_u, r_v : signed(14 downto 0) := (others => '0');
    signal r_us, r_vs : signed(11 downto 0) := (others => '0');

    -- a pixel (t85 .. t91)
    signal b85    : unsigned(9 downto 0) := (others => '0');
    signal x85    : unsigned(6 downto 0) := (others => '0');
    signal c85, c86 : unsigned(3 downto 0) := (others => '0');
    signal l85, l86, l87 : signed(8 downto 0) := (others => '0');
    signal s85    : unsigned(1 downto 0) := "00";
    signal k86, h86, h87 : std_logic_vector(15 downto 0) := (others => '0');
    signal b86_l  : signed(13 downto 0) := (others => '0');
    signal b86_h  : signed(14 downto 0) := (others => '0');
    signal k87_y  : signed(13 downto 0) := (others => '0');
    signal k87_c  : signed(10 downto 0) := (others => '0');
    signal b87    : unsigned(10 downto 0) := (others => '0');
    signal g87_y  : unsigned(9 downto 0) := (others => '0');
    signal g87_c  : signed(10 downto 0) := (others => '0');
    signal s88_y, s89_y, b88, b89 : unsigned(9 downto 0) := (others => '0');
    signal s88_c, s89_c, c88, c89 : signed(10 downto 0) := (others => '0');
    signal m89_y, m89_c : signed(14 downto 0) := (others => '0');
    signal y90    : unsigned(10 downto 0) := (others => '0');
    signal c90    : signed(11 downto 0) := (others => '0');
    signal y91    : unsigned(9 downto 0) := (others => '0');
    signal c91    : signed(9 downto 0) := (others => '0');
    signal p_cb   : signed(9 downto 0) := (others => '0');

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- the engine's light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- its colour, Cb and Cr
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_ou0, s_ou1, s_ou2, s_ouf : signed(9 downto 0) := (others => '0');
    signal s_ov0, s_ov1, s_ov2, s_ovf : signed(9 downto 0) := (others => '0');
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
                when 0 | 4      => s_vc <= "11"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);  s_lc <= to_unsigned(44, 6);    -- 480
                when 8 | 12     => s_vc <= "10"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);  s_lc <= to_unsigned(44, 6);    -- 576
                when 5 | 6 | 14 => s_vc <= "01"; s_vstep <= "011"; s_wm1 <= to_unsigned(1279, 11); s_lc <= to_unsigned(59, 6);    -- 720p
                when others     => s_vc <= "00"; s_vstep <= "010"; s_wm1 <= to_unsigned(1919, 11); s_lc <= to_unsigned(59, 6);    -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 | 1 | 2 | 10 => s_il <= '1';
                when others             => s_il <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is                                -- a field in 1/1200 s
                when 7 | 13 | 15    => s_ft <= to_unsigned(40, 6);
                when 3 | 11         => s_ft <= to_unsigned(48, 6);
                when 9              => s_ft <= to_unsigned(50, 6);
                when 1 | 5 | 8 | 12 => s_ft <= to_unsigned(24, 6);
                when others         => s_ft <= to_unsigned(20, 6);
            end case;
            case to_integer(unsigned(s_tid)) is                                -- 32 x 65536 / lines a field
                when 0          => s_inc <= to_unsigned(8738, 16);
                when 4          => s_inc <= to_unsigned(4369, 16);
                when 8          => s_inc <= to_unsigned(7282, 16);
                when 12         => s_inc <= to_unsigned(3641, 16);
                when 5 | 6 | 14 => s_inc <= to_unsigned(2913, 16);
                when 1 | 2 | 10 => s_inc <= to_unsigned(3884, 16);
                when others     => s_inc <= to_unsigned(1942, 16);
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Generated avid. It starts 3 or 4 clocks after the source's first avid
    -- rise of the line, whichever keeps the hsync -> start parity at the
    -- source's usual value (saturating vote), and ends after the timing's
    -- width (or at hsync). The encoders pair Cb / Cr by counting from hsync.
    ---------------------------------------------------------------------------
    g_go <= '1' when (g_sel = '0' and g_rsr(1) = '1') or (g_sel = '1' and g_rsr(2) = '1') else '0';

    p_gavid : process(clk)
    begin
        if rising_edge(clk) then
            g_hsq <= data_in.hsync_n;
            g_hsr <= g_hsq and not data_in.hsync_n;    -- hsync_n falling
            g_avq <= data_in.avid;
            g_avr <= data_in.avid and not g_avq;       -- avid rising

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

            if g_go = '1' then
                g_avid <= '1';
                g_cnt  <= (others => '0');
            elsif g_avid = '1' then
                g_cnt <= g_cnt + 1;
                if g_cnt = s_wm1 or g_hsr = '1' then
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
            s1_y  <= unsigned(data_in.y);
            s1_u  <= unsigned(data_in.v(9 downto 1));  -- the hardware carries Cr on u and Cb on v
            s1_v  <= unsigned(data_in.u(9 downto 1));
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_y  <= s1_y;  s2_u <= s1_u;  s2_v <= s1_v;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
            s3_y  <= s2_y;
            s4_y  <= s3_y;
            if s_sw(4) = '1' then                      -- S11: colour is chosen two stages before light (see p_cam)
                s3_u <= std_logic_vector(resize(s4_ou, 9));
                s3_v <= std_logic_vector(resize(s4_ov, 9));
                s5_y <= s4_oy & "00";
            else
                s3_u <= (not s2_u(9)) & std_logic_vector(s2_u(8 downto 1));
                s3_v <= (not s2_v(9)) & std_logic_vector(s2_v(8 downto 1));
                s5_y <= s4_y;
            end if;
            s_av  <= s_av(5) & g_avid;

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

            if g_avid = '1' and s_av(5) = '0' then
                s_x <= (others => '0');
            else
                s_x <= s_x + 1;                        -- (runs on after the line: later stages use its low bits)
            end if;
            s_wp <= s_wp + 1;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Osc: three travelling waves on a 4-pixel grid, one square table shared, summed and clipped into lights.
    -- The value of the group of four that began 8 pixels ago; before that the value at the line's start.
    ---------------------------------------------------------------------------
    p_osc : process(clk)
        variable v_x, v_r : unsigned(11 downto 0);
        variable v_q  : unsigned(7 downto 0);
        variable v_a  : unsigned(10 downto 0);
        variable v_v  : signed(9 downto 0);
        variable v_m, v_l : unsigned(6 downto 0);
        variable v_n  : std_logic;
    begin
        if rising_edge(clk) then
            -- the three phases at the line's start (1024 a period; 96 a row of cells)
            o_vy <= ('0' & k_fy(20 downto 10)) + ("00" & k_fy(20 downto 11));
            o_ra <= shift_right(o_vy, 2) + s_fc;
            o_rb <= not shift_right(o_vy, 1) - s_fc;
            o_rc <= shift_right(o_vy, 1) + ('0' & s_fc(11 downto 1));

            if g_go = '1' then
                o_ph <= "00";
            else
                o_ph <= o_ph + 1;
            end if;
            if g_avid = '0' then
                o_vx <= (others => '0');
            else
                o_vx <= o_vx + resize(s_vstep, 13);
            end if;
            -- the group in the pipe when the line starts is dropped
            if g_go = '1' then
                o_ok <= '0';
            elsif o_ph = 1 and g_avid = '1' and s_av(5) = '1' and s_x(2) = '1' then
                o_ok <= '1';
            elsif g_avid = '0' then
                o_ok <= '1';
            end if;

            case o_ph is
                when "00"   => v_r := o_ra; v_x := o_vx(12 downto 1);
                when "01"   => v_r := o_rb; v_x := shift_right(o_vx(12 downto 1), 1);
                when others => v_r := o_rc; v_x := shift_right(o_vx(12 downto 1), 2);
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
            else
                o_acc <= o_acc + resize(o_s, 11);
            end if;
            -- the light's ramp, x 0.75 (soft, so that two or three outlines keep clear of each other), clipped at 0 and 160; the wave itself stays
            -- on it as a little shading
            v_a := resize(unsigned(o_acc(9 downto 1)), 11) + resize(unsigned(o_acc(9 downto 2)), 11);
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
                    v_v := signed(resize(o_r, 10)) + resize(o_a8, 10) + 44;
                    if v_v < 16 then
                        s4_oy <= to_unsigned(16, 8);
                    elsif v_v > 235 then
                        s4_oy <= to_unsigned(235, 8);
                    else
                        s4_oy <= unsigned(v_v(7 downto 0));
                    end if;
                    s4_ou <= signed((not v_n) & (std_logic_vector(v_l) xor (6 downto 0 => not v_n)));
                end if;
                if o_ph = 0 then
                    s4_ov <= signed((not v_n) & (std_logic_vector(v_l) xor (6 downto 0 => not v_n)));
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The ring. Written with light and avid at t5, colour at t3 (so it is two pixels ahead), syncs at t2; read so that light and avid are
    -- at C_P - 4 in s_lvq. s_lvq(2) = the pixel's number is odd; right from two pixels before the line on, where the first colours are.
    ---------------------------------------------------------------------------
    p_rlv : process(clk)
        variable v_x : std_logic;
    begin
        if rising_edge(clk) then
            v_x   := not s_par and not g_go;
            s_par <= v_x;
            r_lv(to_integer(s_wp)) <= std_logic_vector(s5_y) & s3_u & s3_v & s_av(5) & v_x & s2_vs & s2_hs;
            s_lvq <= r_lv(to_integer(s_wp - (C_P - 10)));
        end if;
    end process;

    -- syncs and avid go on through flip-flops
    p_syn : process(clk)
    begin
        if rising_edge(clk) then
            p_hs(C_LAT - 1 downto C_P - 6) <= p_hs(C_LAT - 2 downto C_P - 7);
            p_vs(C_LAT - 1 downto C_P - 6) <= p_vs(C_LAT - 2 downto C_P - 7);
            p_av(C_LAT - 1 downto C_P - 3) <= p_av(C_LAT - 2 downto C_P - 4);
        end if;
    end process;
    p_hs(C_P - 7) <= s_lvq(0);
    p_vs(C_P - 7) <= s_lvq(1);
    p_av(C_P - 4) <= s_lvq(3);

    ---------------------------------------------------------------------------
    -- Camera strength: light + (own - light) (64 - K6) / 64, colour x s_cc / 64 (K6, S8 and how dim the scene is). The program's own scene
    -- s_ow goes in beside the pixel at C_P - 3; it has no colour. One multiplier for the colours: Cb of the even pixel, Cr of the odd one.
    ---------------------------------------------------------------------------
    p_cam : process(clk)
        variable v_y : signed(17 downto 0);
        variable v_c : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            -- C_P - 3
            l0_y <= unsigned(s_lvq(31 downto 22));
            if s_lvq(2) = '0' then
                l0_c <= signed(s_lvq(21 downto 13));
            else
                l0_c <= signed(s_lvq(12 downto 4));
            end if;
            -- C_P - 2
            l1_y  <= l0_y;
            l1_d  <= f_s(s_ow) - f_s(l0_y);
            l1_ca <= f_mul(l0_c, s_cc(2 downto 0));
            l1_cb <= f_mul(l0_c, s_cc(6 downto 3));
            -- C_P - 1
            l2_y  <= l1_y;
            l2_pa <= f_mul(l1_d, s_nc(2 downto 0));
            l2_pb <= f_mul(l1_d, s_nc(6 downto 3));
            v_c   := resize(l1_ca, 16) + shift_left(resize(l1_cb, 16), 3);
            l2_c  <= v_c(14 downto 6);
            -- C_P
            v_y  := resize(l2_pa, 18) + shift_left(resize(l2_pb, 18), 3);
            l_y  <= unsigned(signed(l2_y) + v_y(15 downto 6));
            l3_c <= l2_c;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The program's own scene: two discs of light. q = R^2 - distance^2 of each (8 units = 1) runs along the line in second differences; the
    -- two take turns, one step of two pixels each. The processor sets both up in the blanking before the line. They are soft, the large one
    -- reaches full light 180 units inside its rim, so that two or three outlines (K3) are circles of their own.
    ---------------------------------------------------------------------------
    p_own : process(clk)
        variable v_n : std_logic;
        variable v_l : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            w_on <= p_av(C_P - 4);
            if w_on = '1' then
                w1_q <= w2_q + resize(w2_d, 22);
                w1_d <= w2_d - signed(std_logic_vector'("000000000" & s_vc(1) & (s_vc(0) and not s_vc(1)) & (not s_vc(1) and not s_vc(0)) & '0' & (s_vc(0) and not s_vc(1))));   -- 4, 9, 16
                w2_q <= w1_q;
                w2_d <= w1_d;
                w_t  <= not w_t;
            else
                w_t  <= '0';
                if w_dq = '1' then
                    w1_q <= c_a(15 downto 0) & "000000";
                    w2_q <= w1_q;
                end if;
                if w_dd = '1' or w_dl = '1' then
                    w1_d <= c_a(13 downto 0);
                    w2_d <= w1_d;
                end if;
            end if;
            -- light 16 .. 224; the small one's rises twice as fast, but gets no farther than 0.6 of the way
            v_n := '0';
            if w_t = '1' then
                v_l := unsigned(w1_q(14 downto 7));
                if w1_q(20 downto 15) /= "000000" then v_n := '1'; end if;
            else
                v_l := unsigned(w1_q(13 downto 6));
                if w1_q(20 downto 14) /= "0000000" then v_n := '1'; end if;
            end if;
            if w1_q(21) = '1' or (v_n = '0' and v_l(7 downto 4) = "0000") then
                w_a <= "00010000";
            elsif v_n = '1' or v_l(7 downto 5) = "111" then
                w_a <= "11100000";
            else
                w_a <= v_l;
            end if;
            w_b <= w_a;
            if w_a > w_b then s_ow <= w_a & "00"; else s_ow <= w_b & "00"; end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The cell clock: it runs on the finished live picture, l_y. 60 (SD: 45) columns, 32 rows; 8 samples of a line, 8 lines of a row (480i: 4).
    -- h_0 = the first pixel of a cell is in l_y, h_p = clocks since. A row's first line (k_l0) levels the row two above.
    ---------------------------------------------------------------------------
    h_go <= (p_av(C_P - 1) and not p_av(C_P)) or c_go;
    h_nx <= h_x + resize(s_vstep, 12);
    k_nx <= k_fy + resize(s_inc, 22);
    k_r2 <= '0' when k_fy(20 downto 17) = "0000" else '1';

    p_cell : process(clk)
        variable v_2 : std_logic;
    begin
        if rising_edge(clk) then
            c_end <= '0';
            h_s   <= '0';
            h_0   <= '0';
            if h_go = '1' then
                h_x   <= (others => '0');
                h_p   <= (others => '0');
                h_s   <= '1';
                h_0   <= '1';
                h_run <= '1';
                h_vl  <= c_go;
                h_ok  <= '0';
            else
                h_x <= h_nx;
                h_p <= h_p + 1;
                if h_run = '1' and h_nx(3) /= h_x(3) then
                    h_s <= '1';
                    if h_nx(6) /= h_x(6) then
                        h_0  <= '1';
                        h_p  <= (others => '0');
                        h_ok <= '1';
                    end if;
                end if;
                if h_run = '1' and h_end = '1' and h_p = 3 then
                    h_run <= '0';
                    c_end <= '1';
                end if;
            end if;
            if h_0 = '1' then
                h_cp <= h_x(11 downto 6);
            end if;
            h_end <= '0';
            if h_x(11 downto 6) = s_lc + 1 then h_end <= '1'; end if;

            -- the lines
            v_2 := s_vc(1) and s_vc(0) and s_il;
            if s_fld = '1' then
                k_fy  <= "0000000" & s_inc(15 downto 1);
                k_l0  <= '1';
                k_l1  <= '0';
                k_cnt <= '1';
            elsif c_end = '1' and h_vl = '0' then
                if k_nx(21) = '1' then                                          -- (more lines than there should be)
                    k_l0  <= '0';
                    k_l1  <= '0';
                    k_cnt <= '0';
                else
                    k_fy  <= k_nx;
                    k_l0  <= k_nx(16) xor k_fy(16);
                    k_l1  <= k_l0;
                    if v_2 = '1' then k_cnt <= k_nx(14) xor k_fy(14); else k_cnt <= k_nx(13) xor k_fy(13); end if;
                end if;
            end if;
            q_lv <= h_vl or (k_l0 and k_r2);
            if z_run = '1' then
                x_r <= "1111" & z_i;
            else
                x_r <= k_fy(20 downto 16) - 2;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Sums of the cells, four rows in a ring. In a cell's clocks: 0 read its sum, 1 read the cell above that is to be levelled, 2 write the sum
    -- of the cell before, 3 write what became of the one above it; 4 .. 14 the multiplication (less the dark bound, x gain).
    -- K3: one outline = the light itself, two and three = it is folded, so that its middle is crossed two or three times. 256 = 1
    ---------------------------------------------------------------------------
    s_caa <= std_logic_vector(x_r(1 downto 0)) & std_logic_vector(x_s) when x_d(4) = '1' else
             std_logic_vector(k_fy(17 downto 16)) & std_logic_vector(h_x(11 downto 6)) when h_0 = '1' else
             std_logic_vector(x_r(1 downto 0)) & std_logic_vector(h_x(11 downto 6));
    s_mean <= unsigned(s_ca1(14 downto 2)) when (s_vc(1) and s_vc(0) and s_il) = '1' else unsigned(s_ca1(15 downto 3));

    p_rca : process(clk)
    begin
        if rising_edge(clk) then
            if s_cwe = '1' then
                r_ca(to_integer(unsigned(s_cwa))) <= s_cwd;
            end if;
            s_caq <= r_ca(to_integer(unsigned(s_caa)));
        end if;
    end process;

    p_sum : process(clk)
        variable v_g, v_o, v_n : std_logic;
        variable v_s : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            s_ca1 <= s_caq;
            if h_p = 2 then
                s_sm <= unsigned(s_ca1);
            end if;
            if h_0 = '1' then
                s_cs <= resize(l_y, 13);
                s_ct <= (s_sm and (15 downto 0 => not k_l0)) + s_cs;
                s_cwa(5 downto 0) <= std_logic_vector(h_cp);
            elsif h_s = '1' then
                s_cs <= s_cs + l_y;
            end if;

            -- the cell above
            if h_p = 3 then
                y_t <= signed('0' & s_mean) - signed('0' & s_low);
                y_a <= (others => '0');
            elsif h_p(4) = '0' and h_p /= 15 then
                v_g := '0';
                for i in 0 to 10 loop
                    if h_p = i + 4 then v_g := s_g(i) and not y_t(13); end if;
                end loop;
                if v_g = '1' then v_s := ('0' & y_a) + ('0' & unsigned(y_t(12 downto 0))); else v_s := '0' & y_a; end if;
                if h_p(3 downto 2) /= "00" then y_a <= v_s(13 downto 1); end if;
            end if;
            v_o := '0';
            case s_zn is
                when "00"   => if y_a(12 downto 8) /= "00000" then v_o := '1'; end if;
                when "01"   => if y_a(12 downto 9) /= "0000" then v_o := '1'; end if;
                when others => if y_a(12 downto 10) /= "000" or y_a(9 downto 8) = "11" then v_o := '1'; end if;
            end case;
            v_n := (s_zn(1) or s_zn(0)) and not y_a(8);
            if h_0 = '1' then
                for i in 0 to 7 loop
                    if v_o = '1' then y_v(i) <= not s_zn(1); else y_v(i) <= y_a(i) xor v_n; end if;
                end loop;
            end if;

            s_cwe <= '0';
            if h_p = 1 then
                s_cwa(7 downto 6) <= std_logic_vector(k_fy(17 downto 16));
                s_cwd <= std_logic_vector(s_ct);
                s_cwe <= h_run and h_ok and k_cnt and not h_vl;
            elsif h_p = 2 then
                s_cwa(7 downto 6) <= std_logic_vector(x_r(1 downto 0));
                s_cwd <= x"00" & std_logic_vector(y_v);
                s_cwe <= h_run and h_ok and q_lv;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Levels: how many cells lie beyond a line. The processor reads the count after the field and sets the next line.
    ---------------------------------------------------------------------------
    p_srv : process(clk)
    begin
        if rising_edge(clk) then
            s_smp <= '0';
            if h_p = 3 then s_smp <= q_lv and h_run and not h_end; end if;
            s_byd <= '0';
            if (s_mean(12 downto 3) xor (9 downto 0 => s_inv)) < s_thr then
                s_byd <= '1';
            end if;
            if w_thr = '1' then
                s_cnt <= (others => '0');
                s_thr <= unsigned(c_a(14 downto 5));
                s_inv <= c_xr(0);
            elsif s_smp = '1' and s_byd = '1' and s_cnt(9) = '0' then
                s_cnt <= s_cnt + 1;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Rows into the prints. While line L of row r is drawn the print of now is read in the rows r - 1 .. r + 1, so the finished row r - 2 may go in
    -- after the row's second line. The old cell is read on the engine's own way (c3 .. c8), the new one meets it there: it takes the old one's
    -- place only when it is more than 0.7 of a step from its middle. After the field: line, move row 30, line, move row 31.
    ---------------------------------------------------------------------------
    p_rows : process(clk)
        variable v_d : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            c_go  <= '0';
            x_go  <= '0';
            z_end <= '0';
            if s_fld = '1' then
                z_run <= '1';
                z_i   <= '0';
                c_go  <= '1';
            elsif s_av(5) = '1' then
                z_run <= '0';
            end if;
            if z_run = '1' then
                x_go <= c_end;
                if x_end = '1' then
                    z_i <= '1';
                    if z_i = '1' then
                        z_run <= '0';
                        z_end <= '1';
                    else
                        c_go <= '1';
                    end if;
                end if;
            elsif c_end = '1' and k_l1 = '1' and k_r2 = '1' then
                x_go <= '1';
            end if;

            if x_go = '1' then
                x_run <= '1';
                x_c   <= (others => '0');
                x_s   <= to_unsigned(60, 6);                                    -- (it has to be 0 four clocks after x_c)
            else
                x_s <= x_s + 1;
                x_c <= x_c + 1;
                if x_c = s_lc then x_run <= '0'; end if;
            end if;
            x_d   <= x_d(6 downto 1) & x_run;
            x_end <= x_d(7) and not x_d(6);

            s_ly(5 downto 0) <= k_fy(15 downto 10);
            if x_go = '1' or x_run = '1' then
                s_ly(10 downto 6) <= x_r;
            else
                s_ly(10 downto 6) <= k_fy(20 downto 16);
            end if;

            -- the old cell is in p8_b, the new one in s_ca1
            v_d := (resize(f_s(unsigned(s_ca1(7 downto 0))), 10) + 2) - resize(f_s(p8_b & "0000"), 10);
            s_mwd <= s_ca1(7 downto 4);
            if v_d(9 downto 5) = "00000" and (v_d(4) = '0' or v_d(3 downto 2) = "00" or v_d(3 downto 0) = "0100") then
                s_mwd <= std_logic_vector(p8_b);
            end if;
            s_wsl <= s_cur + unsigned'("" & s_tk);
            s_mwa <= s_wsl(1 downto 0) & x_r(4 downto 2) & (x_s - 2);
            for i in 0 to 7 loop
                s_mwe(i) <= '0';
                if x_d(6) = '1' and (s_wsl(2) & x_r(1 downto 0)) = i then s_mwe(i) <= '1'; end if;
            end loop;
        end if;
    end process;

    p_prints : process(clk)
    begin
        if rising_edge(clk) then
            if s_mwe(0) = '1' then r_p0(to_integer(s_mwa)) <= s_mwd; end if;
            s_pq0 <= r_p0(to_integer(unsigned'(a5_s(1 downto 0) & a5_0 & a5_c)));
            if s_mwe(1) = '1' then r_p1(to_integer(s_mwa)) <= s_mwd; end if;
            s_pq1 <= r_p1(to_integer(unsigned'(a5_s(1 downto 0) & a5_1 & a5_c)));
            if s_mwe(2) = '1' then r_p2(to_integer(s_mwa)) <= s_mwd; end if;
            s_pq2 <= r_p2(to_integer(unsigned'(a5_s(1 downto 0) & a5_1 & a5_c)));
            if s_mwe(3) = '1' then r_p3(to_integer(s_mwa)) <= s_mwd; end if;
            s_pq3 <= r_p3(to_integer(unsigned'(a5_s(1 downto 0) & a5_3 & a5_c)));
            if s_mwe(4) = '1' then r_p4(to_integer(s_mwa)) <= s_mwd; end if;
            s_pq4 <= r_p4(to_integer(unsigned'(a5_s(1 downto 0) & a5_0 & a5_c)));
            if s_mwe(5) = '1' then r_p5(to_integer(s_mwa)) <= s_mwd; end if;
            s_pq5 <= r_p5(to_integer(unsigned'(a5_s(1 downto 0) & a5_1 & a5_c)));
            if s_mwe(6) = '1' then r_p6(to_integer(s_mwa)) <= s_mwd; end if;
            s_pq6 <= r_p6(to_integer(unsigned'(a5_s(1 downto 0) & a5_1 & a5_c)));
            if s_mwe(7) = '1' then r_p7(to_integer(s_mwa)) <= s_mwd; end if;
            s_pq7 <= r_p7(to_integer(unsigned'(a5_s(1 downto 0) & a5_3 & a5_c)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The processor. Four clocks an instruction: address of the instruction, instruction, address of the number, number; it is used in the
    -- first clock of the next one, which waits while a multiplication (32) or a shift (2 a place) runs. Starts over when the
    -- last rows of a field are done. The numbers of a line (the outputs with c_ir(5)) wait until the line before is over.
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

    c_ad(C_PMA - 1 downto 2) <= unsigned(c_ir(C_PMA - 1 downto 2));
    c_ad(1) <= c_ir(1) or (c_ir(11) and c_xr(1));
    c_ad(0) <= c_ir(0) or (c_ir(10) and c_xr(0));
    c_ra    <= c_ad when c_ph(1) = '1' else c_pc;

    p_cpu : process(clk)
        variable v_m : std_logic_vector(15 downto 0);
        variable v_s : signed(17 downto 0);
    begin
        if rising_edge(clk) then
            if z_end = '1' or (w_on = '1' and p_av(C_P - 4) = '0') then         -- the line is over, the discs have stopped
                c_go2 <= '1';
            elsif w_dl = '1' then
                c_go2 <= '0';
            end if;

            -- numbers from outside (.in)
            case to_integer(c_ad(3 downto 0)) is
                when 0      => c_in <= '0' & registers_in(0) & "00000";
                when 1      => c_in <= '0' & registers_in(1) & "00000";
                when 2      => c_in <= '0' & registers_in(2) & "00000";
                when 3      => c_in <= '0' & registers_in(3) & "00000";
                when 4      => c_in <= '0' & registers_in(4) & "00000";
                when 5      => c_in <= '0' & registers_in(5) & "00000";
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= "000000" & std_logic_vector(s_cnt);
                when 9      => c_in <= x"00" & "111" & s_vc & "000";
                when 10     => c_in <= x"00" & "00" & std_logic_vector(s_ft);
                when 11     => c_in <= s_klq;
                when 12     => c_in <= std_logic_vector(c_a(15 downto 11)) & "00000000000";
                when 13     => c_in <= std_logic_vector(c_a(13 downto 0)) & "00";
                when 14     => c_in <= '0' & std_logic_vector(k_nx(21 downto 7));
                when others => c_in <= (others => '0');
            end case;

            c_we <= '0';
            c_ow <= '0';
            c_ex <= '0';
            if z_end = '1' then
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
                    when 2 =>
                        if c_go2 = '1' or c_ir(15 downto 14) /= "10" or c_ir(9) = '0' or c_ir(5) = '0' then
                            c_ph <= "11";
                            c_we <= c_ir(15) and not c_ir(14) and not c_ir(9);
                            c_ow <= c_ir(15) and not c_ir(14) and c_ir(9);
                        end if;
                    when others =>
                        c_ph <= "00";
                        c_ex <= not c_ir(15) and not c_ir(14);
                        c_mu <= not c_ir(15) and c_ir(14) and not c_ir(12);
                        if c_ir(15 downto 14) = "01" then                         -- mul, shr
                            if c_ir(12) = '0' then
                                c_cnt <= "100000";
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
            if c_ph = 3 then
                c_m <= v_m xor (15 downto 0 => c_ir(13) and not c_ir(15));
            end if;

            -- the accumulator (add / sub / ld, a multiplication's adds; its shifts and shr's)
            v_s := (c_a & '1') + (resize(signed(c_m), 17) & (c_ir(13) and not c_ir(15)));
            if c_ph = 3 and c_ir(15 downto 14) = "01" and c_ir(12) = '0' then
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
            if c_ph = 3 then
                c_qq <= unsigned(c_a(15 downto 0));
            elsif c_cnt(0) = '1' then
                c_qq <= c_a(0) & c_qq(15 downto 1);
            end if;
        end if;
    end process;

    -- what it hands out (.out)
    w_x   <= c_ow and c_ir(8) and c_ir(4);
    w_thr <= c_ow and c_ir(8) and c_ir(3);
    w_low <= c_ow and c_ir(8) and c_ir(2);
    w_g   <= c_ow and c_ir(8) and c_ir(1);
    w_cam <= c_ow and c_ir(8) and c_ir(0);
    w_cc  <= c_ow and c_ir(7) and c_ir(4);
    w_fc  <= c_ow and c_ir(7) and c_ir(3);
    w_sl  <= c_ow and c_ir(7) and c_ir(2);
    w_ws  <= c_ow and c_ir(7) and c_ir(1);
    w_w7  <= c_ow and c_ir(7) and c_ir(0);
    w_wk  <= c_ow and c_ir(6) and c_ir(4);
    w_ta  <= c_ow and c_ir(6) and c_ir(3);
    w_td  <= c_ow and c_ir(6) and c_ir(2);
    w_dim <= c_ow and c_ir(6) and c_ir(1);
    w_dmo <= c_ow and c_ir(6) and c_ir(0);
    w_dq  <= c_ow and c_ir(5) and c_ir(4);
    w_dd  <= c_ow and c_ir(5) and c_ir(3);
    w_dl  <= c_ow and c_ir(5) and c_ir(2);
    w_ra  <= c_ow and c_ir(5) and c_ir(1);
    w_tw  <= w_td and (t_wa(7) or t_f(0) or t_f(1));

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x   = '1' then c_xr  <= std_logic_vector(c_a(1 downto 0)); end if;
            if w_low = '1' then s_low <= unsigned(c_a(14 downto 2)); end if;
            if w_g   = '1' then
                s_g  <= unsigned(c_a(13 downto 3));
                s_zn <= unsigned(c_xr);
            end if;
            if w_cam = '1' then s_cam <= unsigned(c_a(15 downto 9)); end if;
            s_nc <= 64 - s_cam;
            if w_cc  = '1' then s_cc  <= unsigned(c_a(13 downto 7)) and (6 downto 0 => s_sw(1) and not s_sw(0)); end if;   -- S8
            if w_fc  = '1' then s_fc  <= unsigned(c_a(11 downto 0)); end if;
            if w_sl  = '1' then
                s_cur <= s_cur + s_tk;                                          -- what was taken in the field before is now's
                s_tk  <= c_a(14);
                s_nv  <= unsigned(c_a(13 downto 11));
                s_fo  <= unsigned(c_a(9 downto 8));
            end if;
            if w_ws  = '1' then s_ws  <= unsigned(c_a(13 downto 2)); end if;
            if w_w7  = '1' then s_w7  <= unsigned(c_a(10 downto 0)) & '0'; end if;
            for j in 0 to 7 loop
                if w_wk = '1' and (not t_wa(3 downto 1)) = j then s_wk(j) <= unsigned(c_a(13 downto 8)); end if;
            end loop;
            if w_dim = '1' then s_dim <= unsigned(c_a(14 downto 8)) and (6 downto 0 => not s_sw(0)); end if;   -- S7
            if w_dmo = '1' then s_dmo <= unsigned(c_a(12 downto 6)) and (6 downto 0 => not s_sw(0)); end if;
            -- the tables' address: print 0 first, which has a width only; then for each print width, light, Cb, Cr
            if z_end = '1' then
                t_wa <= (others => '0');
                t_f  <= "00";
            elsif w_ta = '1' then
                t_wa <= unsigned(c_a(7 downto 0));
            elsif w_wk = '1' and t_wa(3 downto 1) = "000" then
                t_wa(1) <= '1';
            elsif w_tw = '1' then
                t_wa <= t_wa + 1;
            end if;
            if w_td = '1' and t_wa(7) = '0' then
                t_f <= t_f(0) & not (t_f(0) or t_f(1));
                if t_f = "00" then t_y <= c_a(14 downto 6); end if;
            end if;
            -- reading: the constants first
            if z_end = '1' then
                t_ra <= to_unsigned(166, 8);
                t_rd <= '1';
            else
                if w_ra = '1' then
                    t_ra <= unsigned(c_a(7 downto 0));
                elsif c_ph = 3 and c_ir(15) = '0' and c_ir(9) = '1' and c_ir(3 downto 0) = "1011" then
                    t_ra <= t_ra + 1;
                end if;
                if s_av(5) = '1' then t_rd <= '0'; end if;
            end if;
        end if;
    end process;

    -- its tables: 0 .. 15 the colours of the prints, three times (for the line, the sheet, the glow); 128 .. 255 the glow by distance. The rest of
    -- r_kl is there to be read by the processor, in vertical blanking
    p_tab : process(clk)
        variable v_a : unsigned(7 downto 0);
        variable v_d : std_logic_vector(15 downto 0);
    begin
        if rising_edge(clk) then
            v_d := std_logic_vector(t_y) & std_logic_vector(c_a(14 downto 8));
            if t_rd = '1' then v_a := t_ra; else v_a := "0000" & n_k(7) & f_x(e_k, 84)(0); end if;
            if w_tw = '1' and t_wa(7) = '0' then r_kl(to_integer(t_wa)) <= v_d; end if;
            s_klq <= r_kl(to_integer(v_a));
            if w_tw = '1' and t_wa(7) = '0' then r_ks(to_integer(t_wa)) <= v_d; end if;
            s_ksq <= r_ks(to_integer(unsigned'("0000" & z84(4 downto 2) & f_x(e_k, 84)(0))));
            if w_tw = '1' and t_wa(7) = '0' then r_kg(to_integer(t_wa)) <= v_d; end if;
            s_kgq <= r_kg(to_integer(unsigned'("0000" & (not f_k(e_k, 24)) & g_par2)));
            if w_tw = '1' and t_wa(7) = '1' then r_gl(to_integer(t_wa)) <= v_d; end if;
            s_glq <= r_gl(to_integer(unsigned'('1' & a24)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The engine. Eight prints take turns, one evaluation a clock, the oldest first. At c0 the counter e_k holds the slot.
    ---------------------------------------------------------------------------
    e_ini <= '1' when e_up = 3 or e_up = 4 else '0';

    p_turn : process(clk)
    begin
        if rising_edge(clk) then
            g_go1 <= g_go;
            g_go2 <= g_go1;
            g_go3 <= g_go2;
            if g_go3 = '1' then
                e_k  <= (others => '0');
                e_up <= (others => '0');
                p_x  <= (others => '0');
            else
                e_k <= e_k + 1;
                if e_k = 7 and e_up /= 7 then e_up <= e_up + 1; end if;
                if e_k = 0 and (e_up(2) = '1' and e_up(1 downto 0) /= "00") then p_x <= p_x + s_vstep; end if;
            end if;

            -- c1: the wind of the print (slot 0 = print 7; now does not move)
            if e_k = 7 then
                w1 <= (others => '1');
            elsif e_k = 0 then
                w1 <= not s_w7;
            else
                w1 <= w1 + s_ws;
            end if;
            f1_m <= '0'; f1_z <= '0'; f1_f <= '0'; f1_s <= '0';
            if e_up = 0 then f1_m <= '1'; end if;
            if e_up = 1 then f1_z <= '1'; end if;
            if e_up = 1 or e_up = 2 then f1_f <= '1'; end if;
            if e_up(2) = '1' and e_up(1 downto 0) /= "00" then f1_s <= '1'; end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- c2 .. c8: the place in the print, and three rows of it in the column to the right of the place
    ---------------------------------------------------------------------------
    p_place : process(clk)
        variable v_n, v_h, v_d : std_logic;
        variable v_s  : signed(9 downto 0);
        variable v_j  : unsigned(2 downto 0);
        variable v_t  : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            -- c2
            u2  <= f_s(p_x & "001") + resize(signed'('1' & signed(w1(11 downto 2))), 13);
            v_s := resize(signed'('1' & signed(w1(11 downto 4))), 10) + resize(signed'('1' & signed(w1(11 downto 6))), 10);
            wy2 <= not unsigned(v_s(8 downto 0));                               -- wind / 4 + wind / 16
            if x_go = '1' or x_run = '1' then wy2 <= (others => '0'); end if;
            m2  <= (others => '0');                                             -- 12 less a quarter of the wind in units
            if w1(11 downto 9) = "111" and w1(8 downto 7) /= "00" then
                m2 <= w1(8 downto 5) - 3;
            end if;
            f2_m <= f1_m; f2_z <= f1_z; f2_f <= f1_f; f2_s <= f1_s;

            -- c3
            v3 <= ('0' & s_ly) + wy2;
            if x_run = '1' then
                x3 <= f_s(x_c);
            elsif f2_m = '1' then
                x3 <= u2(12 downto 6) - 1;
            else
                x3 <= u2(12 downto 6) + signed'('0' & not f2_z);
            end if;
            m3 <= m2;

            -- c4
            v_n := x3(6);
            v_h := x3(5) and x3(4) and x3(3) and x3(2) and not x3(6);                                      -- 60 .. 63 -> 59
            v_d := s_vc(1) and x3(5) and not x3(4) and x3(3) and x3(2);                                    -- SD: 45 .. 47 -> 44
            x4(5 downto 3) <= unsigned(x3(5 downto 3)) and (2 downto 0 => not v_n);
            x4(2)          <= x3(2) and not v_n and not v_h;
            x4(1 downto 0) <= (unsigned(x3(1 downto 0)) or (1 downto 0 => v_h)) and (1 downto 0 => not v_n and not v_d);
            r4 <= v3(10 downto 6) or (4 downto 0 => v3(11));
            t4 <= '0'; b4 <= '0';
            if v3(11 downto 6) = 0 then t4 <= '1'; end if;
            if v3(11) = '1' or v3(10 downto 6) = 31 then b4 <= '1'; end if;
            o4 <= v3(11);

            -- c5: row mod 4 = the RAM; the rows above and below may lie in the next group of four
            a5_c <= x4;
            a5_1 <= r4(4 downto 2);
            if r4(1 downto 0) = 3 then a5_0 <= r4(4 downto 2) + 1; else a5_0 <= r4(4 downto 2); end if;
            if r4(1 downto 0) = 0 then a5_3 <= r4(4 downto 2) - 1; else a5_3 <= r4(4 downto 2); end if;
            m5_s <= r4(1 downto 0);
            t5   <= t4 or o4;
            b5   <= b4;
            v_j  := f_k(e_k, 3) and (2 downto 0 => not x_d(2));                 -- slot + 1 (now = slot 7: 0)
            v_t  := (s_cur & '1') + (v_j & (s_tk and (v_j(2) or v_j(1) or v_j(0))));
            a5_s <= v_t(3 downto 1);

            -- c6
            h6   <= a5_s(2);
            m6_s <= m5_s;
            t6   <= t5;
            b6   <= b5;

            -- c7
            if h6 = '1' then
                q7_0 <= s_pq4; q7_1 <= s_pq5; q7_2 <= s_pq6; q7_3 <= s_pq7;
            else
                q7_0 <= s_pq0; q7_1 <= s_pq1; q7_2 <= s_pq2; q7_3 <= s_pq3;
            end if;
            m7_b <= m6_s;
            if t6 = '1' then m7_a <= m6_s; else m7_a <= m6_s - 1; end if;
            if b6 = '1' then m7_c <= m6_s; else m7_c <= m6_s + 1; end if;

            -- c8
            p8_a <= f_m4(m7_a, q7_0, q7_1, q7_2, q7_3);
            p8_b <= f_m4(m7_b, q7_0, q7_1, q7_2, q7_3);
            p8_c <= f_m4(m7_c, q7_0, q7_1, q7_2, q7_3);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- c9 .. c13: the quadratic B-spline down one column, from three rows a, b, c at f = 0 .. 1 in the cell:
    --   slope S = (b - a) + f (a - 2 b + c),   height V = (a + b) / 2 + f ((b - a) + S) / 2, less the level of the outline: 7 5/8 steps. (On the
    --   middle, 7 1/2, many a ridge one cell wide would end: its top would be all line.)
    ---------------------------------------------------------------------------
    p_down : process(clk)
        variable v_m : unsigned(4 downto 0);
        variable v_s : signed(10 downto 0);
        variable v_v : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            yu(4) <= v3(5 downto 3);
            yl(4) <= v3(2 downto 0);
            for i in 5 to 9  loop yu(i) <= yu(i - 1); end loop;
            for i in 5 to 10 loop yl(i) <= yl(i - 1); end loop;
            -- c9
            d9_d <= f_s(p8_b) - f_s(p8_a);
            d9_e <= (resize(f_s(p8_a), 6) + resize(f_s(p8_c), 6)) - f_s(p8_b & '0');
            v_m  := resize(p8_a, 5) + resize(p8_b, 5);
            d9_m <= signed((not v_m(4)) & v_m(3 downto 0));                     -- (- 16)
            -- c10
            d10_s <= f_r3(d9_d & "000", d9_e & "000", yu(9));
            d10_d <= d9_d; d10_e <= d9_e; d10_m <= d9_m;
            -- c11
            v_s   := f_r3(d10_s & "000", d10_e & "000", yl(10));
            d11_s <= v_s;
            d11_t <= resize(v_s, 12) + resize(d10_d & "000000", 12);
            d11_m <= d10_m;
            -- c12 (the place in the cell is back at c3: a print's row is the same in every turn)
            d12_v <= f_r3(d11_m & "110010", d11_t, v3(5 downto 3));             -- (+ 50 - 64, and the half of a step for rounding)
            d12_t <= d11_t;
            d12_s <= d11_s(10 downto 4);
            -- c13
            v_v   := f_r3(d12_v, d12_t(11 downto 3), yl(4));
            d13_v <= v_v(10 downto 2);
            d13_s <= d12_s;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- A slot's two columns to the left, {height, slope down} each, wait in block RAM from turn to turn. When the next turn's place has passed
    -- a column, the new one is shifted in. The next turn's place is at c2 while this one's is at c10.
    ---------------------------------------------------------------------------
    p_rst : process(clk)
    begin
        if rising_edge(clk) then
            r_st(to_integer("00000" & f_k(e_k, 14))) <= s_std;
            s_stq <= r_st(to_integer("00000" & f_k(e_k, 11)));
        end if;
    end process;

    p_state : process(clk)
        variable v_p : unsigned(2 downto 0);
        variable v_u : unsigned(2 downto 0);
    begin
        if rising_edge(clk) then
            -- c11: the place in the cell = the next turn's less one step; has the next one passed a column?
            v_p := s_vstep and (2 downto 0 => f2_s);
            v_u := unsigned(u2(5 downto 3));
            u_r(11) <= (v_u - v_p) & unsigned(u2(2 downto 0));
            n11 <= f2_f;
            if v_u < v_p then n11 <= '1'; end if;
            n12 <= n11;
            n13 <= n12;
            for i in 12 to 17 loop u_r(i) <= u_r(i - 1); end loop;
            -- c13
            l_v <= signed(s_stq(31 downto 23));
            l_s <= signed(s_stq(22 downto 16));
            m_v <= signed(s_stq(15 downto 7));
            m_s <= signed(s_stq(6 downto 0));
            -- c14
            if n13 = '1' then
                s_std <= std_logic_vector(m_v) & std_logic_vector(m_s) & std_logic_vector(d13_v) & std_logic_vector(d13_s);
            else
                s_std <= std_logic_vector(l_v) & std_logic_vector(l_s) & std_logic_vector(m_v) & std_logic_vector(m_s);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- c14 .. c19: the same spline across, the slope down straight between two columns, and the size of the slope: the larger + 3/8 of the smaller
    ---------------------------------------------------------------------------
    p_across : process(clk)
        variable v_s : signed(11 downto 0);
        variable v_g : signed(8 downto 0);
        variable v_f : unsigned(2 downto 0);
    begin
        if rising_edge(clk) then
            -- c14
            a14_d <= resize(m_v, 10) - resize(l_v, 10);
            a14_e <= (resize(l_v, 11) + resize(d13_v, 11)) - resize(m_v & '0', 11);
            a14_m <= resize(l_v, 10) + resize(m_v, 10);
            if u_r(13)(5) = '1' then
                g14_p <= m_s; g14_n <= d13_s;
            else
                g14_p <= l_s; g14_n <= m_s;
            end if;
            -- c15
            a15_s <= f_r3(a14_d & "00", a14_e & "00", u_r(14)(5 downto 3));
            a15_d <= a14_d; a15_e <= a14_e; a15_m <= a14_m;
            g15_d <= resize(g14_n, 8) - resize(g14_p, 8);
            g15_p <= g14_p;
            -- c16
            v_s   := f_r3(a15_s, a15_e(10 downto 1), u_r(15)(2 downto 0));
            a16_s <= v_s;
            a16_t <= resize(v_s, 13) + resize(a15_d & "00", 13);
            a16_m <= a15_m;
            v_f   := (not u_r(15)(5)) & u_r(15)(4 downto 3);
            v_g   := f_r3(g15_p & "00", g15_d & "00", v_f);
            g16_y <= v_g;
            -- c17
            g17_x <= unsigned(a16_s(10 downto 2)) xor (8 downto 0 => a16_s(11));
            g17_y <= (unsigned(g16_y(7 downto 0)) xor (7 downto 0 => g16_y(8))) & '0';
            h17   <= f_r3(a16_m & "00", a16_t, u_r(16)(5 downto 3));
            a17_t <= a16_t(12 downto 3);
            -- c18
            h18   <= f_r3(h17, a17_t, u_r(17)(2 downto 0));
            if g17_y > g17_x then
                g18_h <= g17_y; g18_l <= g17_x;
            else
                g18_h <= g17_x; g18_l <= g17_y;
            end if;
            -- c19
            g19 <= resize(g18_h, 10) + g18_l(8 downto 2) + g18_l(8 downto 3);
            h19 <= h18;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- c19 .. c25: height over slope = the distance to the outline in quarters of a pixel (inside, where the print is dark: below 0). Where the
    -- slope is weak it is taken for even weaker: the line gets thinner and ends in a point. How sure the line is: toward the edge of a print that
    -- the wind has moved it fades, over some 40 units, and so does the sheet; old age fades it too. The place in the print is back at c18 (two
    -- turns further on, 16 pixels to the right), the row at c19.
    ---------------------------------------------------------------------------
    p_dist : process(clk)
        variable v_e : std_logic_vector(3 downto 0);
        variable v_i, v_j, v_r : unsigned(1 downto 0);
        variable v_d, v_f : signed(13 downto 0);
        variable v_t : unsigned(13 downto 0);
        variable v_a : unsigned(7 downto 0);
        variable v_o : std_logic;
    begin
        if rising_edge(clk) then
            -- c19
            x19   <= u2(12 downto 4) + f_s(m2);

            -- c20
            if    g19(9) = '1' then n20_e <= "110"; n20_m <= g19(8 downto 5);
            elsif g19(8) = '1' then n20_e <= "101"; n20_m <= g19(7 downto 4);
            elsif g19(7) = '1' then n20_e <= "100"; n20_m <= g19(6 downto 3);
            elsif g19(6) = '1' then n20_e <= "011"; n20_m <= g19(5 downto 2);
            else                                                                -- below 2 steps a cell: 2 (slope - 1), a quarter at least (SD: a half)
                n20_e <= '0' & (g19(5) and g19(4)) & (not (g19(5) and g19(4)) and ((g19(5) and g19(3)) or s_vc(1)));
                n20_m <= "0000";
                if g19(5) = '1' then
                    if    g19(4) = '1' then n20_m <= g19(3 downto 0);
                    elsif g19(3) = '1' then n20_m <= g19(2 downto 0) & '0';
                    elsif g19(2) = '1' and s_vc(1) = '0' then n20_m <= g19(1 downto 0) & "00";
                    end if;
                end if;
            end if;
            l20 <= "11";                                                        -- the oldest print fades
            if s_nv + f_k(e_k, 19) = 7 then l20 <= not s_fo; end if;
            h20 <= h19;
            j20 <= "00";
            if x19(8) = '0' then
                if    x19(7 downto 4) /= "0000" or unsigned(x19(3 downto 0)) >= 11 then j20 <= "11";
                elsif unsigned(x19(3 downto 0)) >= 9 then j20 <= "10";
                elsif unsigned(x19(3 downto 0)) >= 7 then j20 <= "01";
                end if;
            end if;
            f20 <= x19(8);
            y20 <= f_s(v3(11 downto 2)) - f_s("1000" & m3 & "00");

            -- c21
            v_e := std_logic_vector(f_over(n20_m, s_vc(0) and not s_vc(1)));
            r21 <= unsigned(v_e(2 downto 0));
            e21 <= n20_e + unsigned'("" & (v_e(3) or s_vc(1)));
            h21 <= h20;
            v_j := "00";
            v_o := '1';
            o21 <= (others => '0');
            if y20(10) = '1' then
                v_o := '0';
                if y20(9 downto 5) /= "11111" or y20(4 downto 3) = "00" then v_j := "11";
                else                                                            -- toward the last line the glow is taken from farther and farther away
                    v_j := unsigned(not y20(4 downto 3));
                    if y20(4 downto 2) = "111" then v_o := '1'; end if;
                    o21 <= (y20(4) and y20(3)) & (y20(4) and not y20(3)) & unsigned(y20(2 downto 0));
                end if;
            end if;
            if ('0' & f_k(e_k, 20)) + ('0' & s_nv) < 7 then v_o := '1'; end if;   -- a print that is not shown
            v_r := v_j;
            if j20 < v_r then v_r := j20; end if;
            if v_o = '1' then v_r := "00"; end if;
            s21 <= v_r;
            v_i := l20;
            if j20 < v_i then v_i := j20; end if;
            if v_o = '1' then v_i := "00"; end if;
            t21 <= v_i;
            if v_j < v_i then v_i := v_j; end if;
            i21 <= v_i;
            f21 <= v_o or f20;

            -- c22
            v_d := h21 & "00";
            if e21(2) = '1' then v_d := shift_right(v_d, 4); end if;
            if e21(1) = '1' then v_d := shift_right(v_d, 2); end if;
            if e21(0) = '1' then v_d := shift_right(v_d, 1); end if;
            d22 <= v_d;
            r22 <= r21;
            i22 <= i21; f22 <= f21; t22 <= t21; o22 <= o21; s22 <= s21;
            -- c23
            v_t := ('0' & unsigned(d22(12 downto 0))) + ('0' & unsigned(d22(13 downto 1)));      -- (the sign twice in one place would be a self-add)
            v_f := d22;
            if r22(2) = '1' then v_f := signed(v_t); end if;
            v_f := f_ad(f_ad(v_f, shift_right(d22, 2), r22(1)), shift_right(d22, 3), r22(0));
            d23 <= d22(13) & v_f;
            i23 <= i22; f23 <= f22; t23 <= t22; o23 <= o22; s23 <= s22;
            -- c24
            if d23(14 downto 8) /= "0000000" and d23(14 downto 8) /= "1111111" then
                d24 <= (6 => d23(14), others => not d23(14));
            else
                d24 <= d23(8 downto 2);
            end if;
            v_a := ('0' & (unsigned(d23(10 downto 4)) xor (6 downto 0 => d23(14)))) + ('0' & o23 & "00");
            if v_a(7) = '1' or (d23(14 downto 11) /= "0000" and d23(14 downto 11) /= "1111") then
                a24 <= (others => '1');
            else
                a24 <= v_a(6 downto 0);
            end if;
            i24 <= i23; f24 <= f23; t24 <= t23; s24 <= s23;
            -- c25
            for i in 0 to 5 loop
                d25(i) <= not ((d24(i) or f24) and not e_ini);
            end loop;
            d25(6) <= not (d24(6) and not f24 and not e_ini);
            i25 <= i24;
            t25 <= t24;
            s25 <= s24;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Eight ramps, one for a print. A ramp holds the distance at pixel x at t72 + j. Once in eight pixels the next distance comes; the new slope
    -- is that distance less where the ramp stands now, an eighth a pixel. Then a line's coverage: 0 .. 15 over two pixels, x how sure it is;
    -- the greatest of the eight is drawn, on a draw the newest. n_z: the newest print this pixel is inside of (S9), and how sure that is.
    ---------------------------------------------------------------------------
    p_lines : process(clk)
        variable v_c : unsigned(3 downto 0);
        variable v_w : unsigned(3 downto 0);
        variable v_k : unsigned(2 downto 0);
        variable v_z : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            for j in 0 to 7 loop
                if e_ini = '1' then
                    n_a(j) <= (others => '0');
                else
                    n_a(j) <= n_a(j) + resize(n_s(j), 11);
                end if;
                if f_k(e_k, 25) = j then
                    n_s(j) <= not (resize(n_a(j)(10 downto 3), 9) + resize(d25, 9));
                    n_i(j) <= i25;
                    n_r(j) <= s25;
                end if;
                -- t73 + j
                for i in 0 to 6 loop
                    n_b(j)(i) <= n_a(j)(i + 2) xor not n_a(j)(10);
                end loop;
                n_f(j) <= n_a(j)(9) xor n_a(j)(10);
                v_z := (others => '0');
                if j > 0 then v_z := n_z((j + 7) mod 8); end if;
                if n_a(j)(10) = '1' and n_r(j) /= "00" then
                    n_z(j) <= to_unsigned(7 - j, 3) & n_r(j);
                else
                    n_z(j) <= v_z;
                end if;
                -- t74 + j
                n_t(j) <= ('0' & s_wk(j) & '1') + ('0' & n_b(j));
                n_g(j) <= n_f(j);
                -- t75 + j
                if n_g(j) = '1' or n_t(j)(7) = '0' then
                    n_c(j) <= (others => '0');
                elsif n_t(j)(6 downto 4) /= "000" then
                    n_c(j) <= (others => '1');
                else
                    n_c(j) <= n_t(j)(3 downto 0);
                end if;
                -- t76 + j
                case n_i(j) is
                    when "11"   => n_e(j) <= n_c(j);
                    when "10"   => n_e(j) <= '0' & n_c(j)(3 downto 1);
                    when "01"   => n_e(j) <= "00" & n_c(j)(3 downto 2);
                    when others => n_e(j) <= (others => '0');
                end case;
                -- t77 + j
                v_w := (others => '0');
                v_k := (others => '0');
                if j > 0 then
                    v_w := n_w((j + 7) mod 8);
                    v_k := n_k((j + 7) mod 8);
                end if;
                if n_e(j) >= v_w then
                    n_w(j) <= n_e(j);
                    n_k(j) <= to_unsigned(7 - j, 3);
                else
                    n_w(j) <= v_w;
                    n_k(j) <= v_k;
                end if;
            end loop;
            z81 <= n_z(7) and (4 downto 0 => s_sw(2));
            z82 <= z81;
            z83 <= z82;
            z84 <= z83;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The light around the lines: for each print a table by distance, x how sure, x its colour (Cb in one turn, Cr in the next), summed over
    -- the eight; what comes together bends over: y / (1 + 0.8 y), the colour with it. Straight ramps between, 8 pixels for light, 16 for colour.
    ---------------------------------------------------------------------------
    p_glow : process(clk)
        variable v_y : unsigned(10 downto 0);
        variable v_c : signed(10 downto 0);
        variable v_p : signed(12 downto 0);
        variable v_q : signed(14 downto 0);
        variable v_r : signed(17 downto 0);
        variable v_n : unsigned(12 downto 0);
        variable v_u, v_v : signed(14 downto 0);
    begin
        if rising_edge(clk) then
            if g_go3 = '1' then
                g_par2 <= '0';
            elsif f_k(e_k, 24) = 7 then
                g_par2 <= not g_par2;
            end if;
            -- c26
            case t25 is
                when "11"   => g26 <= unsigned(s_glq(6 downto 0));
                when "10"   => g26 <= '0' & unsigned(s_glq(6 downto 1));
                when "01"   => g26 <= "00" & unsigned(s_glq(6 downto 2));
                when others => g26 <= (others => '0');
            end case;
            k26 <= s_kgq;
            -- c27
            g27_yl <= f_mul(f_s(g26), unsigned(k26(12 downto 10)));
            g27_yh <= f_mul(f_s(g26), unsigned(k26(15 downto 13)));
            g27_cl <= f_mul(signed(k26(6 downto 0)), g26(3 downto 0));
            g27_ch <= f_mul(signed(k26(6 downto 0)), g26(6 downto 4));
            -- c28: sums
            v_y := g28_y;
            v_c := g28_c;
            if f_k(e_k, 27) = 0 then
                v_y := (others => '0');
                v_c := (others => '0');
            end if;
            v_p := resize(g27_yl(10 downto 3), 13) + resize(g27_yh, 13);
            g28_y <= v_y + unsigned(v_p(11 downto 1));
            v_q := resize(g27_cl(10 downto 4), 15) + resize(g27_ch, 15);
            g28_c <= v_c + v_q(12 downto 2);
            -- c29, c30: light first, a clock later the colour
            if f_k(e_k, 28) = 7 then
                g29_m <= signed('0' & std_logic_vector(g28_y));
                g29_t <= f_tone(g28_y(10 downto 5));
                g29_c <= g28_c;
            else
                g29_m <= resize(g29_c, 12);
            end if;
            g30_l <= f_mul(g29_m, g29_t(2 downto 0));
            g30_h <= f_mul(g29_m, g29_t(5 downto 3));
            v_r   := resize(g30_l, 18) + (resize(g30_h, 15) & "000");
            g31   <= v_r(16 downto 5);
            -- c32: the slopes
            v_n := r_y + unsigned(resize(r_ys, 13));
            r_y <= v_n;
            v_u := r_u + resize(r_us, 15);
            r_u <= v_u;
            v_v := r_v + resize(r_vs, 15);
            r_v <= v_v;
            if f_k(e_k, 31) = 7 then
                r_ys <= g31(10 downto 0) - signed('0' & std_logic_vector(v_n(12 downto 3)));
            end if;
            if f_k(e_k, 32) = 7 then
                if g_par2 = '1' then                                            -- (it has turned over since: this was Cb)
                    r_us <= g31 - resize(v_u(14 downto 4), 12);
                else
                    r_vs <= g31 - resize(v_v(14 downto 4), 12);
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- t85 .. t92: a pixel. s = line and glow, b = the scene, dim, or a sheet; b + s (1 - b)
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_y : unsigned(11 downto 0);
        variable v_g : unsigned(9 downto 0);
        variable v_c : signed(10 downto 0);
        variable v_b : signed(17 downto 0);
        variable v_m : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            -- t85 (the colours come out of p_tab)
            if l_y(9 downto 6) = "0000" then
                b85 <= (others => '0');
            else
                b85 <= (l_y(9 downto 6) - 1) & l_y(5 downto 0);
            end if;
            c85 <= n_w(7);
            s85 <= z84(1 downto 0);
            l85 <= l3_c;
            x85 <= s_dim;
            if z84(1 downto 0) = "11" then                                      -- a sheet covers the scene
                l85 <= (others => '0');
                if z84(4 downto 2) = 0 then
                    s85 <= "00";
                    x85 <= to_unsigned(78, 7);
                elsif z84(4 downto 2) = s_nv then
                    x85 <= s_dmo;
                else
                    x85 <= (others => '0');
                end if;
            elsif z84(1) = '1' then                                             -- toward its print's edge a half, a quarter of it
                l85 <= shift_right(l3_c, 1);
                x85 <= shift_right(s_dim, 1);
            end if;
            -- t86
            k86   <= s_klq;
            case s85 is
                when "11"   => h86 <= s_ksq;
                when "10"   => h86 <= '0' & s_ksq(15 downto 8) & s_ksq(6) & s_ksq(6 downto 1);
                when "01"   => h86 <= "00" & s_ksq(15 downto 9) & s_ksq(6) & s_ksq(6) & s_ksq(6 downto 2);
                when others => h86 <= (others => '0');
            end case;
            c86   <= c85;
            l86   <= l85;
            b86_l <= f_mul(f_s(b85), x85(2 downto 0));
            b86_h <= f_mul(f_s(b85), x85(6 downto 3));
            -- t87
            k87_y <= f_mul(f_s(unsigned(k86(15 downto 7))), c86);
            k87_c <= f_mul(signed(k86(6 downto 0)), c86);
            v_b   := resize(b86_l, 18) + (resize(b86_h, 15) & "000");
            b87   <= unsigned(v_b(16 downto 6));
            h87   <= h86;
            l87   <= l86;
            v_g   := r_y(12 downto 3);
            if f_x(e_k, 86)(0) = '0' then v_c := r_u(14 downto 4); else v_c := r_v(14 downto 4); end if;
            case c86(3 downto 2) is
                when "00"   => g87_y <= v_g;             g87_c <= v_c;
                when "11"   => g87_y <= (others => '0'); g87_c <= (others => '0');
                when others => g87_y <= shift_right(v_g, 1); g87_c <= shift_right(v_c, 1);
            end case;
            -- t88
            v_y := unsigned(k87_y(13 downto 2)) + resize(g87_y, 12);
            s88_y <= v_y(9 downto 0) or (9 downto 0 => v_y(10) or v_y(11));
            s88_c <= resize(k87_c(10 downto 1), 11) + g87_c;
            v_y := resize(b87, 12) + (unsigned(h87(15 downto 7)) & "00");
            b88   <= v_y(9 downto 0) or (9 downto 0 => v_y(10) or v_y(11));
            c88   <= resize(l87 & '0', 11) + resize(signed(h87(6 downto 0)) & "000", 11);
            -- t89
            m89_y <= f_mul(f_s(s88_y), not b88(9 downto 6));
            m89_c <= f_mul(s88_c, not b88(9 downto 6));
            s89_y <= s88_y;
            s89_c <= s88_c;
            b89   <= b88;
            c89   <= c88;
            -- t90
            v_m := resize(m89_y, 16) + resize(f_s(s89_y), 16);
            y90 <= resize(b89, 11) + unsigned(v_m(14 downto 4));
            v_m := resize(m89_c, 16) + resize(s89_c, 16);
            c90 <= resize(c89, 12) + v_m(15 downto 4);
            -- t91
            y91 <= (y90(9 downto 0) or (9 downto 0 => y90(10))) xor (9 downto 0 => s_sw(3));
            if c90(11 downto 9) /= "000" and c90(11 downto 9) /= "111" then
                c91 <= (9 => c90(11) xor s_sw(3), others => not c90(11) xor s_sw(3));
            else
                c91 <= c90(9 downto 0) xor (9 downto 0 => s_sw(3));
            end if;
            -- t92
            s_ey <= y91;
            if f_x(e_k, 91)(0) = '0' then
                p_cb <= c91;
            else
                s_eu <= p_cb;
                s_ev <= c91;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: luma x 11/16 of the range (white 767), black / neutral outside the line, [1 2 1] / 4, gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_y  : unsigned(13 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_c  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- C_E + 1
            if p_av(C_E) = '1' then                                             -- (outside the line the last pixel stays)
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
            if p_av(C_E + 2) = '0' then                                         -- the first pixel is its own neighbour on the left, as the last is on the right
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
