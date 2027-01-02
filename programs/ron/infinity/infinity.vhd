-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Infinity
-- Author:              czartroniks
--
-- An infinity mirror: the outlines of the camera picture as neon tubes between two mirrors. The front tubes are drawn smooth and in
-- full; behind them sixteen reflections of the same drawing run away to a point, each one smaller, darker and in the next colour,
-- each in its frame of lamps.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch, source, field start s_fld, counters
--   p_osc     the built-in picture for S11 = Osc: three smooth travelling waves, clipped into soft lights
--   p_rlv     a ring in block RAM carries the picture's light, avid and syncs to the last stages
--   p_cell    the cell clock, and the two lines counted down the screen: one for the cells coming in, one for the map on its way out
--   p_cap     80 x 45 cells: 8 x 8 samples each
--   p_pas     two passes a row of cells: smoothing down and across, levels, camera strength
--   p_srv     counts the cells beyond a line, for the automatic levels
--   p_cpu     a tiny processor for everything that happens once a field. Its program is in this file, in the lines that start with "--|";
--             the table below them is made from those lines
--   p_red     the map for the next line, a column at a time (quadratic B-spline), with its slope down; p_walk: value and slope across at every
--             pixel; p_dt: the value
--   p_ctl     the copies: for every block of 4 x 4 pixels all sixteen are asked in turn, one a clock, how far their nearest line is
--   p_plc     where the middle of the block lies in the copy: every copy walks through the map with a step of its own
--   p_ev1..3  the map read straight between four cells (its four banks give them at once); distance to the line = height / slope, in logarithms
--   p_win     the nearest line wins the block: distance, direction, copy
--   p_hzr, p_hzs, p_hzd   the light of all copies together: what every copy's glow gives, in its colour, added up in every cell of the map;
--             eased down the screen and along the line
--   p_pix     the block's line at every pixel, and its light and colour out of a table the processor fills
--   p_fro     the front tubes: height lines of the smooth map at every pixel, their light, their colour and the shadow they throw
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped for the hardware
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it. t5 s_x; t13 d_v, d_s; t17 d_t; t18 .. t25 the block's line and the front line;
-- t28 (C_E) s_ey, s_eu, s_ev; t32 data_out.   "vN" = N clocks after a place in the map is in p_u, p_v.
--
-- The map: 80 x 45 cells, 24 pixels each at 1080 lines, 16 at 720, 9 at SD; 48 rows are kept (three below the picture, for the smoothing).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture infinity of program_top is
    -- K5 has names: at program load the firmware writes the start name as its number (0 .. 4); a turned knob or a preset
    -- writes a 0 .. 1023 position. s_lbl5 = the position, or the middle of the named one's zone until a position has come.
    signal s_lbl5  : std_logic_vector(9 downto 0) := (others => '0');
    signal s_live5_n : std_logic := '0';

    constant C_P   : natural := 27;            -- the live picture's light is out of the ring at C_P - 4
    constant C_E   : natural := 28;            -- the engine's last stage
    constant C_LAT : natural := C_E + 4;       -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)
    constant C_PB  : natural := 8;             -- bits of the map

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

    -- a third list of 80 beside the two at 0 .. 79 and 128 .. 207 of a 256-word RAM: the places 80 .. 127 and 208 .. 239
    function f_th(c : unsigned(6 downto 0)) return unsigned is
        variable g : unsigned(2 downto 0);
    begin
        case c(6 downto 4) is
            when "000"  => g := "001";
            when "001"  => g := "010";
            when "010"  => g := "011";
            when "011"  => g := "101";
            when others => g := "110";
        end case;
        return g(2) & '1' & g(1 downto 0) & c(3 downto 0);
    end function;

    -- the place of a cell in one of the map's four banks (24 half rows of 40 half columns): columns 32 .. 39 lie behind row 23
    function f_bk(n : unsigned(4 downto 0); m : unsigned(5 downto 0)) return unsigned is
    begin
        return (n(4) or m(5)) & (n(3) or m(5)) & n(2 downto 0) & (m(4) or (m(5) and n(4))) & (m(3) or (m(5) and n(3))) & m(2 downto 0);
    end function;

    -- a logarithm in two steps. 1: two bits of the exponent and the number shifted up accordingly
    function f_n1(x : unsigned(15 downto 0)) return unsigned is
        variable a : unsigned(11 downto 0);
        variable e, f : std_logic;
        variable b : unsigned(7 downto 0);
        variable r : unsigned(9 downto 0);
    begin
        if x(15 downto 8) /= 0 then
            e := '1'; a := x(15 downto 4);
        else
            e := '0'; a := x(7 downto 0) & "0000";
        end if;
        if a(11 downto 8) /= 0 then
            f := '1'; b := a(11 downto 4);
        else
            f := '0'; b := a(7 downto 0);
        end if;
        r := e & f & b;
        return r;
    end function;

    -- 2: the other two and four bits of the mantissa: 16 x log2(x), a straight line between the powers of two (0 for 0)
    function f_n2(y : unsigned(9 downto 0)) return unsigned is
        variable a : unsigned(5 downto 0);
        variable e, f : std_logic;
        variable m : unsigned(3 downto 0);
        variable r : unsigned(7 downto 0);
    begin
        if y(7 downto 6) /= 0 then
            e := '1'; a := y(7 downto 2);
        else
            e := '0'; a := y(5 downto 0);
        end if;
        f := a(5);
        if f = '1' then
            m := a(4 downto 1);
        else
            m := a(3 downto 0);
        end if;
        r := y(9 downto 8) & e & f & m;
        return r;
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_r512 is array (0 to 511)  of std_logic_vector(15 downto 0);
    type t_r1k  is array (0 to 1023) of std_logic_vector(15 downto 0);
    type t_bank is array (0 to 1023) of std_logic_vector(C_PB - 1 downto 0);
    constant C_PMA : natural := 10;                                                       -- the processor's memory: 2 ** C_PMA words
    type t_pm   is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    signal r_lv  : t_r16  := (others => (others => '0'));   -- the live picture's light, avid and syncs
    signal r_ca  : t_r16  := (others => (others => '0'));   -- a cell row's running sums; the two states of the steps down (f_th)
    signal r_cb  : t_r16  := (others => (others => '0'));   -- the map on this line and the next, two banks of 80; the row between the passes (f_th)
    signal r_m0, r_m1, r_m2, r_m3 : t_bank := (others => (others => '0'));   -- the map: even / odd rows x even / odd columns (f_bk)
    signal r_su, r_sv : t_r16 := (others => (others => '0'));   -- 0 .. 15: where the row of blocks starts in every copy; 16 .. 31: where the block is; from 32 on: 0
    signal r_tu, r_tv : t_r16 := (others => (others => '0'));   -- two sets of: for every copy the step a block, a row of blocks, the start; 0
    signal r_hz  : t_r16  := (others => (others => '0'));   -- the light of all copies, per column of the map: this row of blocks' sum; the one in use (two words; f_th)
    signal r_wd  : t_r1k  := (others => (others => '0'));   -- the blocks' lines, two rows of blocks
    signal r_dc  : t_r512 := (others => (others => '0'));   -- light and colour of a copy at 16 distances from its line (Cb / Cr in turn)
    signal r_ft  : t_r16  := (others => (others => '0'));   -- the same for the front tubes at 128 distances

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536;  shr n;  jmp, jn (a < 0), jp (a >= 0);  <name an input, >name an output
    --
    --| .in  k1 0
    --| .in  k2 1
    --| .in  k3 2
    --| .in  k4 3
    --| .in  k5 4
    --| .in  k6 5
    --| .in  p12 7
    --| .in  n 8                 ; cells counted beyond the line, 0 .. 512
    --| .in  s7 9                ; negative = On
    --| .in  cls 10              ; 0 = 1080 lines, 1 = 720, 2 = 576, 3 = 480
    --| .in  ft 11               ; sixtieths of a second in a field: 1 or 2
    --| .in  s10 12              ; negative = On
    --| .in  il 13               ; negative = interlaced
    --| .in  clp 14              ; what >sl was given, kept in 0 .. 511, x 64
    --| .in  s4 15               ; the same, its low 12 bits x 16
    --| .out x 8 4
    --| .out thr 8 3
    --| .out low 8 2
    --| .out g 8 1
    --| .out ta 8 0
    --| .out td 7 4
    --| .out cam 7 3
    --| .out nc 7 2
    --| .out fc 7 1
    --| .out ty 7 0
    --| .out nl 6 4
    --| .out wr 6 3
    --| .out ls 6 2
    --| .out sl 6 1
    --|
    --| start:  jmp  main
    --| .data
    --| .align 4
    --| h:      0, 0, 0, 0
    --| h5:     8192
    --| h6:     32736
    --|         0
    --| hp:     31000
    --| st:     512, 512, 512, 512
    --| ; by timing class: a step of 4 pixels, of 4 lines / 2 (cells / 1.5, x 65536); the size where the first quarter octave is reached;
    --| ; the front distance's scale; pixels in 1080-line units x 16384, one over that / 2, the thinnest line, half a pixel, copies x 1024
    --| bx4:    7282, 10923, 19418, 19418
    --| by4:    3641, 5461, 6827, 8192
    --| th4:    4467, 2978, 1675, 1675
    --| of4:    80, 70, 57, 57
    --| du4:    16384, 24576, 32767, 32767
    --| su4:    32767, 21845, 16384, 16384
    --| wm4:    922, 1382, 1843, 1843
    --| hs4:    512, 768, 1024, 1024
    --| kk4:    16384, 16384, 13312, 13312
    --| q14:    0, 16384, 16#8000#, 16#C000#
    --| c4k:    0, 4096, 8192, 12288
    --| ; numbers of the colours, and below them the same words as numbers of the copies
    --| col:
    --| s1:     0, 0, 0
    --| kb:     0
    --| f2:     0, 64
    --| tg:     4096, 4096
    --| us:     4096, 4096
    --| w1:     7, 16389
    --| ; the front lines' number x 128 - 16 log2 of it
    --| nt:     128, 240, 359, 480, 603
    --| ; distances the copies' table is made for, pixels x 4096
    --| di:     1024, 3072, 5120, 7168, 9216, 11264, 13312, 15360, 18432, 22528, 26624, 30720, 36864, 45056, 57344
    --| ; colours: knots (light, Cb, Cr). Four times two of them, then a ring of six (and the first one again)
    --| kn0:    17884, 2318, 17934, 7760, 16340, -2496
    --|         29356, 3251, -5760, 8816, 12960, -10622
    --|         17650, -7454, 18215, 3682, -661, 9027
    --|         28014, -11086, 5727, 12173, -10416, 8587
    --|         12094, -8405, 24909, 29405, -24904, 4051, 20588, -16500, -20858, 23949, 8405, -24909, 6639, 24904, -4051, 15456, 16500, 20858, 12094, -8405, 24909
    --| adi:    &di-1
    --| akn:    &kn0
    --| ant:    &nt
    --| r:      23000
    --| y:      5836
    --| ph:     0
    --| fc:     0
    --| phi:    6700
    --| pa:     0
    --| w10:    0
    --| sp:     438
    --| sw:     0
    --| e3:     16000
    --| nd:     15000
    --| rt:     18432
    --| cp:     0
    --| kk:     0
    --| xv:     0
    --| t:      0
    --| sq:
    --| bx:     0
    --| lim:
    --| by:     0
    --| q0:
    --| thr:    0
    --| q:
    --| mu:     0
    --| fq:
    --| mv:     0
    --| d:
    --| ou:     0
    --| f:
    --| ov:     0
    --| we:
    --| tc:     0
    --| w:
    --| ts:     0
    --| g:
    --| tq:     0
    --| yw:
    --| c:      0
    --| dd:
    --| s:      0
    --| dg:
    --| z:      0
    --| fr:
    --| k:      0
    --| ic:
    --| mk:     0
    --| i:
    --| lz:     0
    --| ta:
    --| lzl:    0
    --| du:
    --| lzh:    0
    --| su:
    --| wc:     0
    --| t2:
    --| ws:     0
    --| t1:     0
    --| t3:     0
    --| t2p:    0
    --| zero:   0
    --| one:    1
    --| three:  3
    --| c4:     4
    --| c6:     6
    --| c10:    10
    --| c12:    12
    --| c14:    14
    --| c16:    16
    --| c32:    32
    --| c11:    11
    --| c28:    28
    --| c37:    37
    --| c63:    63
    --| c64:    64
    --| c128:   128
    --| c205:   205
    --| c256:   256
    --| c512:   512
    --| c640:   640
    --| c1000:  1000
    --| c1023:  1023
    --| c1024:  1024
    --| cm1024: -1024
    --| mfr:    -1
    --| cm6:    -6
    --| c1365:  1365
    --| c1557:  1557
    --| c1748:  1748
    --| c2048:  2048
    --| c2184:  2184
    --| c2867:  2867
    --| c2903:  2903
    --| c3277:  3277
    --| c3936:  3936
    --| c4047:  4047
    --| c4095:  4095
    --| c4096:  4096
    --| c5056:  5056
    --| c5461:  5461
    --| c7652:  7652
    --| c10813: 10813
    --| c12288: 12288
    --| c12400: 12400
    --| cmax:   25952
    --| c24300: 24300
    --| c19440: 19440
    --| c29491: 29491
    --| c29904: 29904
    --| c49200: 49200
    --| k32727: 32727
    --| k1638:  1638
    --| k41:    41
    --| c4000:  16#4000#
    --| c24576: 24576
    --| c7fff:  16#7FFF#
    --| .code
    --| ; what changes its own instructions stands first.
    --| ; a colour out of two knots, x fade
    --| ck1:    st   i
    --|         st   >x
    --| kl1:    ld   kn0
    --|         st   t1
    --| kl2:    ld   kn0
    --|         sub  t1
    --|         st   t2
    --|         ld   fq
    --|         mul  t2
    --|         add  t1
    --|         st   t2
    --|         ld   f
    --|         add  f
    --|         mul  t2
    --|         st   col[x]
    --|         ld   kl1
    --|         add  one
    --|         st   kl1
    --|         ld   kl2
    --|         add  one
    --|         st   kl2
    --|         ld   i
    --|         add  one
    --|         sub  three
    --|         jp   ck2
    --|         add  three
    --|         jmp  ck1
    --| ; the next distance of a copy's table
    --| lv1:    ld   lp
    --|         add  one
    --|         st   lp
    --| lp:     ld   di
    --|         mul  du
    --|         st   dd
    --|         st   dg
    --|         jmp  lv3
    --| ; the front lines' number
    --| nln:    ld   h+1
    --|         mul  c10
    --|         add  ant
    --|         st   nl1
    --| nl1:    ld   nt
    --|         jmp  nlr
    --|
    --| ; time in sixtieths of a second
    --| main:   ld   fc
    --|         add  <ft
    --|         st   fc
    --|         st   >fc
    --|
    --| ; knobs, 32 a count: a held one follows once it is 4 or more counts away. h = K1 K2 K3 K4 K5 K6 - P12
    --|         ld   three
    --| hold:   st   xv
    --|         st   >x
    --|         ld   <k1[x]
    --|         sub  h[x]
    --|         st   t
    --|         jp   hold1
    --|         ld   zero
    --|         sub  t
    --| hold1:  sub  c128
    --|         jn   hold2
    --|         ld   <k1[x]
    --|         st   h[x]
    --| hold2:  ld   <k5[x]
    --|         sub  h5[x]
    --|         st   t
    --|         jp   hold3
    --|         ld   zero
    --|         sub  t
    --| hold3:  sub  c128
    --|         jn   hold4
    --|         ld   <k5[x]
    --|         st   h5[x]
    --| hold4:  ld   xv
    --|         sub  one
    --|         jp   hold
    --|
    --| ; levels: tg = how far the dark bound is from 0 and the light one from the top (32 a count of 1023). Four fields take turns: is there
    --| ; too much beyond the dark one, beyond the light one (then out), too little beyond the dark one, the light one, a step further in (then in).
    --| ; A step that repeats doubles
    --|         ld   ph
    --|         shr  14
    --|         st   >x                  ; bit 0: which bound, bit 1: in
    --|         ld   <n
    --|         sub  c64                 ; 64 of the 3,440 cells counted are enough
    --|         st   t
    --|         ld   ph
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
    --|         sub  cmax                ; never closer together than 0.21
    --|         jp   lno
    --|         ld   tg[b]
    --|         add  st[x]
    --|         st   tg[b]
    --| lyes:   ld   st[x]
    --|         sub  c4096
    --|         jp   lnext
    --|         ld   st[x]
    --|         add  st[x]
    --|         jmp  lset
    --| lno:    ld   c512
    --| lset:   st   st[x]
    --| lnext:  ld   ph                  ; the line for the next count
    --|         add  c4000
    --|         st   ph
    --|         shr  14
    --|         st   >x
    --|         ld   ph
    --|         jn   lin2
    --|         ld   tg[b]
    --|         jmp  lthr
    --| lin2:   ld   tg[b]
    --|         add  st[x]
    --| lthr:   st   >thr
    --| ; the bounds in use ease toward them
    --|         ld   tg
    --|         sub  us
    --|         shr  3
    --|         add  us
    --|         st   us
    --|         ld   tg+1
    --|         sub  us+1
    --|         shr  3
    --|         add  us+1
    --|         st   us+1
    --| ; range; 15/16 of it, in the middle, becomes 0 .. 1
    --|         ld   c7fff
    --|         sub  us
    --|         sub  us+1
    --|         st   t
    --|         shr  5
    --|         add  us
    --|         st   >low
    --|         ld   t
    --|         shr  4
    --|         st   r
    --|         ld   t
    --|         sub  r
    --|         st   r
    --| ; gain y = 2^27 / r: one step of Newton's a field, y (2 - r y)
    --|         ld   y
    --|         mul  r
    --|         st   t
    --|         ld   c4096
    --|         sub  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         ld   y
    --|         mul  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   y
    --|         sub  c4096
    --|         jp   nw1
    --|         ld   c4096
    --|         st   y
    --| nw1:    ld   y
    --|         st   >g
    --|         ld   h6                  ; camera strength, and what is left
    --|         add  c2048
    --|         st   >cam
    --|         ld   c7fff
    --|         sub  h6
    --|         add  c256
    --|         st   >nc
    --|
    --| ; light and colour: four copies a field, or half of the front's table, for the steps that are in use now (worked out in the last field).
    --| ; First the numbers of the timing class
    --|         ld   <cls
    --|         st   >x
    --|         ld   kk4[x]
    --|         st   kk
    --|         ld   du4[x]
    --|         st   du
    --|         ld   su4[x]
    --|         st   su
    --| ; K5: which knots; two of them for twelve copies, or the ring, slowly turning
    --|         ld   h5
    --|         mul  c10
    --|         st   t
    --|         add  t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         add  akn
    --|         st   kb
    --|         ld   t
    --|         sub  c12
    --|         jn   pl1
    --|         ld   c29491
    --|         st   sq
    --|         ld   c24576
    --|         st   lim
    --|         ld   rt
    --|         jmp  pl2
    --| pl1:    ld   c5461
    --|         st   sq
    --|         ld   c4095
    --|         st   lim
    --|         ld   zero
    --| pl2:    st   q0
    --| ; d = depth x 1024: of the four copies, or 0 for the front
    --|         ld   cp
    --|         st   >x
    --|         sub  c4
    --|         jp   cf
    --|         ld   c4k[x]
    --|         shr  5
    --|         st   ta
    --|         ld   phi
    --|         shr  5
    --|         add  c4k[x]
    --|         sub  w10
    --|         jp   cd1
    --|         add  kk
    --| cd1:    st   d
    --|         ld   zero
    --|         st   fr
    --|         ld   three
    --|         jmp  cf3
    --| cf:     sub  one
    --|         jp   cf1
    --|         ld   c512
    --|         st   ta
    --|         ld   c256
    --|         jmp  cf2
    --| cf1:    ld   c640
    --|         st   ta
    --|         ld   c4096
    --| cf2:    st   dd
    --|         ld   mfr
    --|         st   fr
    --|         ld   zero
    --|         st   d
    --|         st   dg
    --| cf3:    st   ic
    --| ci:     ld   ta
    --|         st   >ta
    --| ; fade 0.55 (1 - d / 40)^2, the last one coming in
    --|         ld   d
    --|         add  d
    --|         mul  c19440
    --|         st   t
    --|         ld   c24300
    --|         sub  t
    --|         st   t
    --|         add  t
    --|         mul  t
    --|         st   f
    --|         ld   nd
    --|         sub  d
    --|         shr  1
    --|         st   >sl
    --|         ld   <clp
    --|         st   t
    --|         add  t
    --|         mul  f
    --|         st   f
    --| ; a copy that comes close to the glass (d below 0.2) fades away, so nothing jumps when it changes to the far end
    --|         ld   fr
    --|         jn   cw1
    --|         ld   d
    --|         st   >sl
    --|         sub  c205
    --|         jp   cw1
    --|         ld   <clp
    --|         st   t
    --|         add  t
    --|         add  t
    --|         add  t
    --|         add  t
    --|         mul  f
    --|         st   f
    --| ; half the line's width and half a pixel, 1 = 1024; thinner with the depth, the more the deeper a step is (K1)
    --| cw1:    ld   h
    --|         mul  c29904
    --|         add  c3936
    --|         mul  d
    --|         st   t
    --|         ld   <cls
    --|         st   >x
    --|         ld   c2867
    --|         sub  fr                  ; (fr: -1 for the front)
    --|         sub  t
    --|         sub  wm4[x]
    --|         jp   cv1
    --|         ld   zero
    --| cv1:    add  wm4[x]
    --|         add  hs4[x]
    --|         mul  su
    --|         st   we
    --| ; its place among the knots, x 4096
    --|         ld   d
    --|         add  d
    --|         st   t
    --|         add  t
    --|         mul  sq
    --|         add  q0
    --| cq1:    sub  lim
    --|         jp   cq2
    --|         add  lim
    --|         jmp  cq4
    --| cq2:    st   t
    --|         ld   lim
    --|         sub  c4096
    --|         jn   cq3
    --|         ld   t
    --|         jmp  cq1
    --| cq3:    ld   lim
    --| cq4:    st   >sl
    --|         shr  12
    --|         st   t
    --|         add  t
    --|         add  t
    --|         add  kb
    --|         st   kl1
    --|         add  three
    --|         st   kl2
    --|         ld   <s4
    --|         st   fq
    --|         ld   zero
    --|         jmp  ck1
    --| ck2:    ld   col                 ; the white of the core: 0.55 - 0.18 x light
    --|         add  col
    --|         mul  c10813
    --|         st   t
    --|         ld   f
    --|         sub  t
    --|         st   yw
    --|         ld   c63
    --|         st   i
    --|         ld   fr
    --|         jn   lv2
    --|         ld   c14
    --|         st   i
    --|         ld   adi
    --|         st   lp
    --|         jmp  lv1
    --| ; the next distance of the front's table: x 1.0443
    --| lv2:    ld   dd
    --|         mul  c2903
    --|         add  dd
    --|         sub  c7fff
    --|         jn   lv9
    --|         ld   zero
    --| lv9:    add  c7fff
    --|         st   dd
    --| ; the core w: 1 inside, half a pixel soft on either side
    --| lv3:    ld   dd
    --|         mul  su
    --|         st   t
    --|         ld   we
    --|         sub  t
    --|         st   >sl
    --|         ld   <clp
    --|         st   w
    --| ; the glow g: (1 - distance / 32)^2, for a copy / 16
    --|         ld   c7fff
    --|         sub  dd
    --|         sub  dg
    --|         jp   lv7
    --|         ld   zero
    --| lv7:    st   t
    --|         add  t
    --|         mul  t
    --|         st   g
    --|         ld   w
    --|         add  w
    --|         mul  yw
    --|         st   t
    --|         ld   g
    --|         add  g
    --|         mul  col
    --|         add  t
    --|         st   >ty
    --|         ld   g
    --|         add  g
    --|         mul  col+1
    --|         st   >td
    --|         ld   g
    --|         add  g
    --|         mul  col+2
    --|         st   >td
    --|         ld   i
    --|         sub  one
    --|         st   i
    --|         jn   lv8
    --|         ld   fr
    --|         jn   lv2
    --|         jmp  lv1
    --| lv8:    ld   fr
    --|         jn   cend
    --|         ld   zero                ; the sixteenth: far away
    --|         st   >ty
    --|         st   >td
    --|         st   >td
    --|         ld   ta
    --|         add  c32
    --|         st   ta
    --|         ld   d
    --|         add  c1024
    --|         sub  kk
    --|         jp   ce1
    --|         add  kk
    --| ce1:    st   d
    --|         ld   ic
    --|         sub  one
    --|         st   ic
    --|         jp   ci
    --| cend:   ld   cp
    --|         add  one
    --|         sub  c6
    --|         jn   ce2
    --|         ld   cm6
    --| ce2:    add  c6
    --|         st   cp
    --|
    --| ; the copies of the next field.
    --| ; K4: phi = how far they are on the way to the next one's place, 0 .. 1. Where it wraps they change numbers (w10: the number of the
    --| ; first one x 1024) and the one that jumps from one end to the other gets its colours first (cp)
    --|         ld   h+3
    --|         sub  c4000
    --|         st   t
    --|         jp   tr1
    --|         ld   zero
    --|         sub  t
    --| tr1:    sub  c1000
    --|         jn   tr9
    --|         ld   c1748
    --|         mul  t
    --|         st   t
    --|         ld   <ft
    --|         shr  1
    --|         sub  one
    --|         jn   tr2
    --|         ld   t
    --|         add  t
    --|         st   t
    --| tr2:    ld   phi
    --|         add  t
    --|         jn   tr5
    --|         sub  c7fff
    --|         sub  one
    --|         jn   tr4
    --|         st   phi
    --|         ld   w10
    --|         sub  c1024
    --|         jp   tr3
    --|         add  kk
    --| tr3:    st   w10
    --|         shr  12
    --|         st   cp
    --|         jmp  tr6
    --| tr4:    add  c7fff
    --|         add  one
    --|         st   phi
    --|         jmp  tr9
    --| tr5:    add  c7fff
    --|         add  one
    --|         st   phi
    --|         ld   w10
    --|         shr  12
    --|         st   cp
    --|         ld   w10
    --|         add  c1024
    --|         sub  kk
    --|         jp   tr7
    --|         add  kk
    --| tr7:    st   w10
    --| tr6:    ld   c1024
    --|         sub  pa
    --|         st   pa
    --| tr9:    ld   w10
    --|         st   >wr
    --|
    --| ; numbers of the timing class
    --|         ld   <cls
    --|         st   >x
    --|         ld   bx4[x]
    --|         st   bx
    --|         ld   by4[x]
    --|         st   by
    --|         ld   th4[x]
    --|         st   thr
    --|         ld   of4[x]
    --|         add  pa
    --|         st   t1
    --|         ld   <il
    --|         jp   cls1
    --|         ld   by
    --|         add  by
    --|         st   by
    --| cls1:   ld   <s7
    --|         jp   nl2
    --|         ld   t1
    --|         add  c2048
    --|         st   t1
    --| ; K2: the front's lines
    --| nl2:    jmp  nln
    --| nlr:    add  t1
    --|         st   >nl
    --|
    --| ; K1: a step deeper, 1.0 = 4096
    --|         ld   h
    --|         mul  c1557
    --|         add  c205
    --|         sub  sp
    --|         shr  2
    --|         add  sp
    --|         st   sp
    --| ; P12: how many copies, x 1024
    --|         ld   kk
    --|         sub  c1024
    --|         st   t
    --|         add  t
    --|         add  c32
    --|         st   t
    --|         ld   hp
    --|         mul  t
    --|         add  c1023
    --|         sub  nd
    --|         shr  2
    --|         add  nd
    --|         st   nd
    --|         ld   phi
    --|         shr  5
    --|         st   t
    --|         ld   nd
    --|         sub  t
    --|         sub  one
    --|         st   >ls
    --|
    --| ; K3: the point they run to, with a slow sway
    --|         ld   <ft
    --|         st   >x
    --|         ld   c4k[x]
    --|         shr  6
    --|         st   t
    --|         add  w1
    --|         st   w1
    --|         ld   t
    --|         shr  2
    --|         st   t1
    --|         add  rt
    --|         sub  c24576
    --|         jp   vw0
    --|         add  c24576
    --| vw0:    st   rt
    --|         ld   w1+1
    --|         add  t
    --|         sub  t1
    --|         st   w1+1
    --|         ld   one
    --| vw1:    st   xv
    --|         st   >x
    --|         ld   w1[b]
    --|         jp   vw2
    --|         ld   zero
    --|         sub  w1[b]
    --| vw2:    st   t
    --|         ld   c7fff
    --|         sub  t
    --|         st   t
    --|         add  t
    --|         mul  w1[b]
    --|         st   s1[b]
    --|         ld   xv
    --|         sub  one
    --|         jp   vw1
    --|         ld   c49200
    --|         mul  h+2
    --|         add  c1365
    --|         sub  e3
    --|         shr  3
    --|         add  e3
    --|         st   e3
    --|         ld   c3277
    --|         mul  s1
    --|         add  e3
    --|         add  c28
    --|         st   mu
    --|         ld   c2184
    --|         mul  s1+1
    --|         add  c7652
    --|         st   mv
    --|         ld   c12288
    --|         mul  mu
    --|         sub  c37
    --|         st   ou
    --|         ld   c12288
    --|         mul  mv
    --|         sub  c11                 ; the smoothing leaves the map a quarter row low
    --|         st   ov
    --|
    --| ; S10: every copy turned by 0.05 more
    --|         ld   <s10
    --|         jn   sp1
    --|         ld   c7fff
    --|         st   tc
    --|         ld   zero
    --|         st   ts
    --|         st   tq
    --|         jmp  sp2
    --| sp1:    ld   k32727
    --|         st   tc
    --|         ld   k1638
    --|         st   ts
    --|         ld   k41
    --|         st   tq
    --| sp2:    ld   phi
    --|         add  phi
    --|         mul  ts
    --|         st   s
    --|         ld   phi
    --|         add  phi
    --|         mul  phi
    --|         st   t
    --|         add  t
    --|         mul  tq
    --|         st   t
    --|         ld   c7fff
    --|         sub  t
    --|         st   c
    --|         ld   phi
    --|         add  phi
    --|         mul  sp
    --|         add  c4047
    --|         st   z
    --|
    --| ; the copies: z = size, (c, s) = its turn. For each: steps across and down, start, for u and v
    --|         ld   zero
    --|         st   lz
    --|         st   lzl
    --|         st   lzh
    --|         st   k
    --|         sub  pa
    --|         st   mk
    --|         ld   c1024
    --|         st   >ta
    --| gl:     ld   z
    --|         sub  thr
    --|         jn   gl2
    --|         ld   thr
    --|         mul  c12400
    --|         add  thr
    --|         st   thr
    --|         ld   lz
    --|         add  one
    --|         st   lz
    --|         st   >x
    --|         ld   q14[x]
    --|         st   lzl
    --|         ld   lz
    --|         shr  2
    --|         st   >x
    --|         ld   q14[x]
    --|         st   lzh
    --|         jmp  gl
    --| gl2:    ld   z
    --|         add  z
    --|         add  z
    --|         mul  c
    --|         st   wc
    --|         ld   z
    --|         add  z
    --|         add  z
    --|         mul  s
    --|         st   ws
    --|         ld   wc
    --|         mul  bx
    --|         st   t1
    --|         ld   ws
    --|         mul  by
    --|         st   t2p
    --|         ld   wc
    --|         add  wc
    --|         mul  mu
    --|         st   t
    --|         ld   ws
    --|         add  ws
    --|         mul  mv
    --|         sub  t
    --|         add  ou
    --|         st   t3
    --|         ld   <s7
    --|         jp   gm
    --|         ld   mk
    --|         jp   gm
    --|         ld   zero
    --|         sub  t1
    --|         st   t1
    --|         ld   zero
    --|         sub  t2p
    --|         st   t2p
    --|         ld   c5056
    --|         sub  t3
    --|         st   t3
    --| gm:     ld   t1
    --|         add  lzh
    --|         st   >td
    --|         ld   zero
    --|         sub  t2p
    --|         st   >td
    --|         ld   t3
    --|         st   >x
    --|         shr  1
    --|         st   >td
    --|         ld   f2[b]
    --|         st   >td
    --|         ld   ws
    --|         mul  bx
    --|         add  lzl
    --|         st   >td
    --|         ld   wc
    --|         mul  by
    --|         st   >td
    --|         ld   ws
    --|         add  ws
    --|         mul  mu
    --|         st   t
    --|         ld   wc
    --|         add  wc
    --|         mul  mv
    --|         add  t
    --|         st   t
    --|         ld   ov
    --|         sub  t
    --|         st   >x
    --|         shr  1
    --|         st   >td
    --|         ld   f2[b]
    --|         st   >td
    --|         ld   z
    --|         add  sp
    --|         st   z
    --|         ld   cm1024
    --|         sub  mk
    --|         st   mk
    --|         ld   c
    --|         add  c
    --|         mul  tc
    --|         st   t1
    --|         ld   s
    --|         add  s
    --|         mul  ts
    --|         st   t2p
    --|         ld   s
    --|         add  s
    --|         mul  tc
    --|         st   t3
    --|         ld   c
    --|         add  c
    --|         mul  ts
    --|         add  t3
    --|         st   s
    --|         ld   t1
    --|         sub  t2p
    --|         st   c
    --|         ld   k
    --|         add  one
    --|         st   k
    --|         sub  c16
    --|         jn   gl
    --| halt:   jmp  halt
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"C114",  -- 000 start  jmp  main
        x"0000",  -- 001
        x"0000",  -- 002
        x"0000",  -- 003
        x"0000",  -- 004 h      0, 0, 0, 0
        x"0000",  -- 005        0, 0, 0, 0
        x"0000",  -- 006        0, 0, 0, 0
        x"0000",  -- 007        0, 0, 0, 0
        x"2000",  -- 008 h5     8192
        x"7FE0",  -- 009 h6     32736
        x"0000",  -- 010        0
        x"7918",  -- 011 hp     31000
        x"0200",  -- 012 st     512, 512, 512, 512
        x"0200",  -- 013        512, 512, 512, 512
        x"0200",  -- 014        512, 512, 512, 512
        x"0200",  -- 015        512, 512, 512, 512
        x"1C72",  -- 016 bx4    7282, 10923, 19418, 19418
        x"2AAB",  -- 017        7282, 10923, 19418, 19418
        x"4BDA",  -- 018        7282, 10923, 19418, 19418
        x"4BDA",  -- 019        7282, 10923, 19418, 19418
        x"0E39",  -- 020 by4    3641, 5461, 6827, 8192
        x"1555",  -- 021        3641, 5461, 6827, 8192
        x"1AAB",  -- 022        3641, 5461, 6827, 8192
        x"2000",  -- 023        3641, 5461, 6827, 8192
        x"1173",  -- 024 th4    4467, 2978, 1675, 1675
        x"0BA2",  -- 025        4467, 2978, 1675, 1675
        x"068B",  -- 026        4467, 2978, 1675, 1675
        x"068B",  -- 027        4467, 2978, 1675, 1675
        x"0050",  -- 028 of4    80, 70, 57, 57
        x"0046",  -- 029        80, 70, 57, 57
        x"0039",  -- 030        80, 70, 57, 57
        x"0039",  -- 031        80, 70, 57, 57
        x"4000",  -- 032 du4    16384, 24576, 32767, 32767
        x"6000",  -- 033        16384, 24576, 32767, 32767
        x"7FFF",  -- 034        16384, 24576, 32767, 32767
        x"7FFF",  -- 035        16384, 24576, 32767, 32767
        x"7FFF",  -- 036 su4    32767, 21845, 16384, 16384
        x"5555",  -- 037        32767, 21845, 16384, 16384
        x"4000",  -- 038        32767, 21845, 16384, 16384
        x"4000",  -- 039        32767, 21845, 16384, 16384
        x"039A",  -- 040 wm4    922, 1382, 1843, 1843
        x"0566",  -- 041        922, 1382, 1843, 1843
        x"0733",  -- 042        922, 1382, 1843, 1843
        x"0733",  -- 043        922, 1382, 1843, 1843
        x"0200",  -- 044 hs4    512, 768, 1024, 1024
        x"0300",  -- 045        512, 768, 1024, 1024
        x"0400",  -- 046        512, 768, 1024, 1024
        x"0400",  -- 047        512, 768, 1024, 1024
        x"4000",  -- 048 kk4    16384, 16384, 13312, 13312
        x"4000",  -- 049        16384, 16384, 13312, 13312
        x"3400",  -- 050        16384, 16384, 13312, 13312
        x"3400",  -- 051        16384, 16384, 13312, 13312
        x"0000",  -- 052 q14    0, 16384, 16#8000#, 16#C000#
        x"4000",  -- 053        0, 16384, 16#8000#, 16#C000#
        x"8000",  -- 054        0, 16384, 16#8000#, 16#C000#
        x"C000",  -- 055        0, 16384, 16#8000#, 16#C000#
        x"0000",  -- 056 c4k    0, 4096, 8192, 12288
        x"1000",  -- 057        0, 4096, 8192, 12288
        x"2000",  -- 058        0, 4096, 8192, 12288
        x"3000",  -- 059        0, 4096, 8192, 12288
        x"0000",  -- 060 col,s1 0, 0, 0
        x"0000",  -- 061        0, 0, 0
        x"0000",  -- 062        0, 0, 0
        x"0000",  -- 063 kb     0
        x"0000",  -- 064 f2     0, 64
        x"0040",  -- 065        0, 64
        x"1000",  -- 066 tg     4096, 4096
        x"1000",  -- 067        4096, 4096
        x"1000",  -- 068 us     4096, 4096
        x"1000",  -- 069        4096, 4096
        x"0007",  -- 070 w1     7, 16389
        x"4005",  -- 071        7, 16389
        x"0080",  -- 072 nt     128, 240, 359, 480, 603
        x"00F0",  -- 073        128, 240, 359, 480, 603
        x"0167",  -- 074        128, 240, 359, 480, 603
        x"01E0",  -- 075        128, 240, 359, 480, 603
        x"025B",  -- 076        128, 240, 359, 480, 603
        x"0400",  -- 077 di     1024, 3072, 5120, 7168, 9216, 11264, 13312, 15360, 18432, 22528, 26624, 30720, 36864, 45056, 57344
        x"0C00",  -- 078        1024, 3072, 5120, 7168, 9216, 11264, 13312, 15360, 18432, 22528, 26624, 30720, 36864, 45056, 57344
        x"1400",  -- 079        1024, 3072, 5120, 7168, 9216, 11264, 13312, 15360, 18432, 22528, 26624, 30720, 36864, 45056, 57344
        x"1C00",  -- 080        1024, 3072, 5120, 7168, 9216, 11264, 13312, 15360, 18432, 22528, 26624, 30720, 36864, 45056, 57344
        x"2400",  -- 081        1024, 3072, 5120, 7168, 9216, 11264, 13312, 15360, 18432, 22528, 26624, 30720, 36864, 45056, 57344
        x"2C00",  -- 082        1024, 3072, 5120, 7168, 9216, 11264, 13312, 15360, 18432, 22528, 26624, 30720, 36864, 45056, 57344
        x"3400",  -- 083        1024, 3072, 5120, 7168, 9216, 11264, 13312, 15360, 18432, 22528, 26624, 30720, 36864, 45056, 57344
        x"3C00",  -- 084        1024, 3072, 5120, 7168, 9216, 11264, 13312, 15360, 18432, 22528, 26624, 30720, 36864, 45056, 57344
        x"4800",  -- 085        1024, 3072, 5120, 7168, 9216, 11264, 13312, 15360, 18432, 22528, 26624, 30720, 36864, 45056, 57344
        x"5800",  -- 086        1024, 3072, 5120, 7168, 9216, 11264, 13312, 15360, 18432, 22528, 26624, 30720, 36864, 45056, 57344
        x"6800",  -- 087        1024, 3072, 5120, 7168, 9216, 11264, 13312, 15360, 18432, 22528, 26624, 30720, 36864, 45056, 57344
        x"7800",  -- 088        1024, 3072, 5120, 7168, 9216, 11264, 13312, 15360, 18432, 22528, 26624, 30720, 36864, 45056, 57344
        x"9000",  -- 089        1024, 3072, 5120, 7168, 9216, 11264, 13312, 15360, 18432, 22528, 26624, 30720, 36864, 45056, 57344
        x"B000",  -- 090        1024, 3072, 5120, 7168, 9216, 11264, 13312, 15360, 18432, 22528, 26624, 30720, 36864, 45056, 57344
        x"E000",  -- 091        1024, 3072, 5120, 7168, 9216, 11264, 13312, 15360, 18432, 22528, 26624, 30720, 36864, 45056, 57344
        x"45DC",  -- 092 kn0    17884, 2318, 17934, 7760, 16340, -2496
        x"090E",  -- 093        17884, 2318, 17934, 7760, 16340, -2496
        x"460E",  -- 094        17884, 2318, 17934, 7760, 16340, -2496
        x"1E50",  -- 095        17884, 2318, 17934, 7760, 16340, -2496
        x"3FD4",  -- 096        17884, 2318, 17934, 7760, 16340, -2496
        x"F640",  -- 097        17884, 2318, 17934, 7760, 16340, -2496
        x"72AC",  -- 098        29356, 3251, -5760, 8816, 12960, -10622
        x"0CB3",  -- 099        29356, 3251, -5760, 8816, 12960, -10622
        x"E980",  -- 100        29356, 3251, -5760, 8816, 12960, -10622
        x"2270",  -- 101        29356, 3251, -5760, 8816, 12960, -10622
        x"32A0",  -- 102        29356, 3251, -5760, 8816, 12960, -10622
        x"D682",  -- 103        29356, 3251, -5760, 8816, 12960, -10622
        x"44F2",  -- 104        17650, -7454, 18215, 3682, -661, 9027
        x"E2E2",  -- 105        17650, -7454, 18215, 3682, -661, 9027
        x"4727",  -- 106        17650, -7454, 18215, 3682, -661, 9027
        x"0E62",  -- 107        17650, -7454, 18215, 3682, -661, 9027
        x"FD6B",  -- 108        17650, -7454, 18215, 3682, -661, 9027
        x"2343",  -- 109        17650, -7454, 18215, 3682, -661, 9027
        x"6D6E",  -- 110        28014, -11086, 5727, 12173, -10416, 8587
        x"D4B2",  -- 111        28014, -11086, 5727, 12173, -10416, 8587
        x"165F",  -- 112        28014, -11086, 5727, 12173, -10416, 8587
        x"2F8D",  -- 113        28014, -11086, 5727, 12173, -10416, 8587
        x"D750",  -- 114        28014, -11086, 5727, 12173, -10416, 8587
        x"218B",  -- 115        28014, -11086, 5727, 12173, -10416, 8587
        x"2F3E",  -- 116        12094, -8405, 24909, 29405, -24904, 4051, 20588, -16500, -20858, 23949, 8405, -24909, 6639, 24904, -4051, 15456, 16500, 20858, 12094, -8405, 24909
        x"DF2B",  -- 117        12094, -8405, 24909, 29405, -24904, 4051, 20588, -16500, -20858, 23949, 8405, -24909, 6639, 24904, -4051, 15456, 16500, 20858, 12094, -8405, 24909
        x"614D",  -- 118        12094, -8405, 24909, 29405, -24904, 4051, 20588, -16500, -20858, 23949, 8405, -24909, 6639, 24904, -4051, 15456, 16500, 20858, 12094, -8405, 24909
        x"72DD",  -- 119        12094, -8405, 24909, 29405, -24904, 4051, 20588, -16500, -20858, 23949, 8405, -24909, 6639, 24904, -4051, 15456, 16500, 20858, 12094, -8405, 24909
        x"9EB8",  -- 120        12094, -8405, 24909, 29405, -24904, 4051, 20588, -16500, -20858, 23949, 8405, -24909, 6639, 24904, -4051, 15456, 16500, 20858, 12094, -8405, 24909
        x"0FD3",  -- 121        12094, -8405, 24909, 29405, -24904, 4051, 20588, -16500, -20858, 23949, 8405, -24909, 6639, 24904, -4051, 15456, 16500, 20858, 12094, -8405, 24909
        x"506C",  -- 122        12094, -8405, 24909, 29405, -24904, 4051, 20588, -16500, -20858, 23949, 8405, -24909, 6639, 24904, -4051, 15456, 16500, 20858, 12094, -8405, 24909
        x"BF8C",  -- 123        12094, -8405, 24909, 29405, -24904, 4051, 20588, -16500, -20858, 23949, 8405, -24909, 6639, 24904, -4051, 15456, 16500, 20858, 12094, -8405, 24909
        x"AE86",  -- 124        12094, -8405, 24909, 29405, -24904, 4051, 20588, -16500, -20858, 23949, 8405, -24909, 6639, 24904, -4051, 15456, 16500, 20858, 12094, -8405, 24909
        x"5D8D",  -- 125        12094, -8405, 24909, 29405, -24904, 4051, 20588, -16500, -20858, 23949, 8405, -24909, 6639, 24904, -4051, 15456, 16500, 20858, 12094, -8405, 24909
        x"20D5",  -- 126        12094, -8405, 24909, 29405, -24904, 4051, 20588, -16500, -20858, 23949, 8405, -24909, 6639, 24904, -4051, 15456, 16500, 20858, 12094, -8405, 24909
        x"9EB3",  -- 127        12094, -8405, 24909, 29405, -24904, 4051, 20588, -16500, -20858, 23949, 8405, -24909, 6639, 24904, -4051, 15456, 16500, 20858, 12094, -8405, 24909
        x"19EF",  -- 128        12094, -8405, 24909, 29405, -24904, 4051, 20588, -16500, -20858, 23949, 8405, -24909, 6639, 24904, -4051, 15456, 16500, 20858, 12094, -8405, 24909
        x"6148",  -- 129        12094, -8405, 24909, 29405, -24904, 4051, 20588, -16500, -20858, 23949, 8405, -24909, 6639, 24904, -4051, 15456, 16500, 20858, 12094, -8405, 24909
        x"F02D",  -- 130        12094, -8405, 24909, 29405, -24904, 4051, 20588, -16500, -20858, 23949, 8405, -24909, 6639, 24904, -4051, 15456, 16500, 20858, 12094, -8405, 24909
        x"3C60",  -- 131        12094, -8405, 24909, 29405, -24904, 4051, 20588, -16500, -20858, 23949, 8405, -24909, 6639, 24904, -4051, 15456, 16500, 20858, 12094, -8405, 24909
        x"4074",  -- 132        12094, -8405, 24909, 29405, -24904, 4051, 20588, -16500, -20858, 23949, 8405, -24909, 6639, 24904, -4051, 15456, 16500, 20858, 12094, -8405, 24909
        x"517A",  -- 133        12094, -8405, 24909, 29405, -24904, 4051, 20588, -16500, -20858, 23949, 8405, -24909, 6639, 24904, -4051, 15456, 16500, 20858, 12094, -8405, 24909
        x"2F3E",  -- 134        12094, -8405, 24909, 29405, -24904, 4051, 20588, -16500, -20858, 23949, 8405, -24909, 6639, 24904, -4051, 15456, 16500, 20858, 12094, -8405, 24909
        x"DF2B",  -- 135        12094, -8405, 24909, 29405, -24904, 4051, 20588, -16500, -20858, 23949, 8405, -24909, 6639, 24904, -4051, 15456, 16500, 20858, 12094, -8405, 24909
        x"614D",  -- 136        12094, -8405, 24909, 29405, -24904, 4051, 20588, -16500, -20858, 23949, 8405, -24909, 6639, 24904, -4051, 15456, 16500, 20858, 12094, -8405, 24909
        x"004C",  -- 137 adi    &di-1
        x"005C",  -- 138 akn    &kn0
        x"0048",  -- 139 ant    &nt
        x"59D8",  -- 140 r      23000
        x"16CC",  -- 141 y      5836
        x"0000",  -- 142 ph     0
        x"0000",  -- 143 fc     0
        x"1A2C",  -- 144 phi    6700
        x"0000",  -- 145 pa     0
        x"0000",  -- 146 w10    0
        x"01B6",  -- 147 sp     438
        x"0000",  -- 148 sw     0
        x"3E80",  -- 149 e3     16000
        x"3A98",  -- 150 nd     15000
        x"4800",  -- 151 rt     18432
        x"0000",  -- 152 cp     0
        x"0000",  -- 153 kk     0
        x"0000",  -- 154 xv     0
        x"0000",  -- 155 t      0
        x"0000",  -- 156 sq,bx  0
        x"0000",  -- 157 lim,by 0
        x"0000",  -- 158 q0,thr 0
        x"0000",  -- 159 q,mu   0
        x"0000",  -- 160 fq,mv  0
        x"0000",  -- 161 d,ou   0
        x"0000",  -- 162 f,ov   0
        x"0000",  -- 163 we,tc  0
        x"0000",  -- 164 w,ts   0
        x"0000",  -- 165 g,tq   0
        x"0000",  -- 166 yw,c   0
        x"0000",  -- 167 dd,s   0
        x"0000",  -- 168 dg,z   0
        x"0000",  -- 169 fr,k   0
        x"0000",  -- 170 ic,mk  0
        x"0000",  -- 171 i,lz   0
        x"0000",  -- 172 ta,lzl 0
        x"0000",  -- 173 du,lzh 0
        x"0000",  -- 174 su,wc  0
        x"0000",  -- 175 t2,ws  0
        x"0000",  -- 176 t1     0
        x"0000",  -- 177 t3     0
        x"0000",  -- 178 t2p    0
        x"0000",  -- 179 zero   0
        x"0001",  -- 180 one    1
        x"0003",  -- 181 three  3
        x"0004",  -- 182 c4     4
        x"0006",  -- 183 c6     6
        x"000A",  -- 184 c10    10
        x"000C",  -- 185 c12    12
        x"000E",  -- 186 c14    14
        x"0010",  -- 187 c16    16
        x"0020",  -- 188 c32    32
        x"000B",  -- 189 c11    11
        x"001C",  -- 190 c28    28
        x"0025",  -- 191 c37    37
        x"003F",  -- 192 c63    63
        x"0040",  -- 193 c64    64
        x"0080",  -- 194 c128   128
        x"00CD",  -- 195 c205   205
        x"0100",  -- 196 c256   256
        x"0200",  -- 197 c512   512
        x"0280",  -- 198 c640   640
        x"03E8",  -- 199 c1000  1000
        x"03FF",  -- 200 c1023  1023
        x"0400",  -- 201 c1024  1024
        x"FC00",  -- 202 cm1024 -1024
        x"FFFF",  -- 203 mfr    -1
        x"FFFA",  -- 204 cm6    -6
        x"0555",  -- 205 c1365  1365
        x"0615",  -- 206 c1557  1557
        x"06D4",  -- 207 c1748  1748
        x"0800",  -- 208 c2048  2048
        x"0888",  -- 209 c2184  2184
        x"0B33",  -- 210 c2867  2867
        x"0B57",  -- 211 c2903  2903
        x"0CCD",  -- 212 c3277  3277
        x"0F60",  -- 213 c3936  3936
        x"0FCF",  -- 214 c4047  4047
        x"0FFF",  -- 215 c4095  4095
        x"1000",  -- 216 c4096  4096
        x"13C0",  -- 217 c5056  5056
        x"1555",  -- 218 c5461  5461
        x"1DE4",  -- 219 c7652  7652
        x"2A3D",  -- 220 c10813 10813
        x"3000",  -- 221 c12288 12288
        x"3070",  -- 222 c12400 12400
        x"6560",  -- 223 cmax   25952
        x"5EEC",  -- 224 c24300 24300
        x"4BF0",  -- 225 c19440 19440
        x"7333",  -- 226 c29491 29491
        x"74D0",  -- 227 c29904 29904
        x"C030",  -- 228 c49200 49200
        x"7FD7",  -- 229 k32727 32727
        x"0666",  -- 230 k1638  1638
        x"0029",  -- 231 k41    41
        x"4000",  -- 232 c4000  16#4000#
        x"6000",  -- 233 c24576 24576
        x"7FFF",  -- 234 c7fff  16#7FFF#
        x"80AB",  -- 235 ck1    st   i
        x"8310",  -- 236        st   >x
        x"005C",  -- 237 kl1    ld   kn0
        x"80B0",  -- 238        st   t1
        x"005C",  -- 239 kl2    ld   kn0
        x"30B0",  -- 240        sub  t1
        x"80AF",  -- 241        st   t2
        x"00A0",  -- 242        ld   fq
        x"40AF",  -- 243        mul  t2
        x"10B0",  -- 244        add  t1
        x"80AF",  -- 245        st   t2
        x"00A2",  -- 246        ld   f
        x"10A2",  -- 247        add  f
        x"40AF",  -- 248        mul  t2
        x"8C3C",  -- 249        st   col[x]
        x"00ED",  -- 250        ld   kl1
        x"10B4",  -- 251        add  one
        x"80ED",  -- 252        st   kl1
        x"00EF",  -- 253        ld   kl2
        x"10B4",  -- 254        add  one
        x"80EF",  -- 255        st   kl2
        x"00AB",  -- 256        ld   i
        x"10B4",  -- 257        add  one
        x"30B5",  -- 258        sub  three
        x"E22E",  -- 259        jp   ck2
        x"10B5",  -- 260        add  three
        x"C0EB",  -- 261        jmp  ck1
        x"0109",  -- 262 lv1    ld   lp
        x"10B4",  -- 263        add  one
        x"8109",  -- 264        st   lp
        x"004D",  -- 265 lp     ld   di
        x"40AD",  -- 266        mul  du
        x"80A7",  -- 267        st   dd
        x"80A8",  -- 268        st   dg
        x"C246",  -- 269        jmp  lv3
        x"0005",  -- 270 nln    ld   h+1
        x"40B8",  -- 271        mul  c10
        x"108B",  -- 272        add  ant
        x"8112",  -- 273        st   nl1
        x"0048",  -- 274 nl1    ld   nt
        x"C2D5",  -- 275        jmp  nlr
        x"008F",  -- 276 main   ld   fc
        x"120B",  -- 277        add  <ft
        x"808F",  -- 278        st   fc
        x"8282",  -- 279        st   >fc
        x"00B5",  -- 280        ld   three
        x"809A",  -- 281 hold   st   xv
        x"8310",  -- 282        st   >x
        x"0E00",  -- 283        ld   <k1[x]
        x"3C04",  -- 284        sub  h[x]
        x"809B",  -- 285        st   t
        x"E121",  -- 286        jp   hold1
        x"00B3",  -- 287        ld   zero
        x"309B",  -- 288        sub  t
        x"30C2",  -- 289 hold1  sub  c128
        x"D125",  -- 290        jn   hold2
        x"0E00",  -- 291        ld   <k1[x]
        x"8C04",  -- 292        st   h[x]
        x"0E04",  -- 293 hold2  ld   <k5[x]
        x"3C08",  -- 294        sub  h5[x]
        x"809B",  -- 295        st   t
        x"E12B",  -- 296        jp   hold3
        x"00B3",  -- 297        ld   zero
        x"309B",  -- 298        sub  t
        x"30C2",  -- 299 hold3  sub  c128
        x"D12F",  -- 300        jn   hold4
        x"0E04",  -- 301        ld   <k5[x]
        x"8C08",  -- 302        st   h5[x]
        x"009A",  -- 303 hold4  ld   xv
        x"30B4",  -- 304        sub  one
        x"E119",  -- 305        jp   hold
        x"008E",  -- 306        ld   ph
        x"501C",  -- 307        shr  14
        x"8310",  -- 308        st   >x                  ; bit 0: which bound, bit 1: in
        x"0208",  -- 309        ld   <n
        x"30C1",  -- 310        sub  c64                 ; 64 of the 3,440 cells counted are enough
        x"809B",  -- 311        st   t
        x"008E",  -- 312        ld   ph
        x"D144",  -- 313        jn   lin
        x"009B",  -- 314        ld   t
        x"D155",  -- 315        jn   lno
        x"0442",  -- 316        ld   tg[b]
        x"3C0C",  -- 317        sub  st[x]
        x"8442",  -- 318        st   tg[b]
        x"30D0",  -- 319        sub  c2048
        x"E14F",  -- 320        jp   lyes
        x"00D0",  -- 321        ld   c2048
        x"8442",  -- 322        st   tg[b]
        x"C155",  -- 323        jmp  lno
        x"009B",  -- 324 lin    ld   t
        x"1208",  -- 325        add  <n
        x"E155",  -- 326        jp   lno
        x"0042",  -- 327        ld   tg
        x"1043",  -- 328        add  tg+1
        x"1C0C",  -- 329        add  st[x]
        x"30DF",  -- 330        sub  cmax                ; never closer together than 0.21
        x"E155",  -- 331        jp   lno
        x"0442",  -- 332        ld   tg[b]
        x"1C0C",  -- 333        add  st[x]
        x"8442",  -- 334        st   tg[b]
        x"0C0C",  -- 335 lyes   ld   st[x]
        x"30D8",  -- 336        sub  c4096
        x"E157",  -- 337        jp   lnext
        x"0C0C",  -- 338        ld   st[x]
        x"1C0C",  -- 339        add  st[x]
        x"C156",  -- 340        jmp  lset
        x"00C5",  -- 341 lno    ld   c512
        x"8C0C",  -- 342 lset   st   st[x]
        x"008E",  -- 343 lnext  ld   ph                  ; the line for the next count
        x"10E8",  -- 344        add  c4000
        x"808E",  -- 345        st   ph
        x"501C",  -- 346        shr  14
        x"8310",  -- 347        st   >x
        x"008E",  -- 348        ld   ph
        x"D160",  -- 349        jn   lin2
        x"0442",  -- 350        ld   tg[b]
        x"C162",  -- 351        jmp  lthr
        x"0442",  -- 352 lin2   ld   tg[b]
        x"1C0C",  -- 353        add  st[x]
        x"8308",  -- 354 lthr   st   >thr
        x"0042",  -- 355        ld   tg
        x"3044",  -- 356        sub  us
        x"5006",  -- 357        shr  3
        x"1044",  -- 358        add  us
        x"8044",  -- 359        st   us
        x"0043",  -- 360        ld   tg+1
        x"3045",  -- 361        sub  us+1
        x"5006",  -- 362        shr  3
        x"1045",  -- 363        add  us+1
        x"8045",  -- 364        st   us+1
        x"00EA",  -- 365        ld   c7fff
        x"3044",  -- 366        sub  us
        x"3045",  -- 367        sub  us+1
        x"809B",  -- 368        st   t
        x"500A",  -- 369        shr  5
        x"1044",  -- 370        add  us
        x"8304",  -- 371        st   >low
        x"009B",  -- 372        ld   t
        x"5008",  -- 373        shr  4
        x"808C",  -- 374        st   r
        x"009B",  -- 375        ld   t
        x"308C",  -- 376        sub  r
        x"808C",  -- 377        st   r
        x"008D",  -- 378        ld   y
        x"408C",  -- 379        mul  r
        x"809B",  -- 380        st   t
        x"00D8",  -- 381        ld   c4096
        x"309B",  -- 382        sub  t
        x"809B",  -- 383        st   t
        x"109B",  -- 384        add  t
        x"809B",  -- 385        st   t
        x"109B",  -- 386        add  t
        x"809B",  -- 387        st   t
        x"109B",  -- 388        add  t
        x"809B",  -- 389        st   t
        x"008D",  -- 390        ld   y
        x"409B",  -- 391        mul  t
        x"809B",  -- 392        st   t
        x"109B",  -- 393        add  t
        x"809B",  -- 394        st   t
        x"109B",  -- 395        add  t
        x"808D",  -- 396        st   y
        x"30D8",  -- 397        sub  c4096
        x"E191",  -- 398        jp   nw1
        x"00D8",  -- 399        ld   c4096
        x"808D",  -- 400        st   y
        x"008D",  -- 401 nw1    ld   y
        x"8302",  -- 402        st   >g
        x"0009",  -- 403        ld   h6                  ; camera strength, and what is left
        x"10D0",  -- 404        add  c2048
        x"8288",  -- 405        st   >cam
        x"00EA",  -- 406        ld   c7fff
        x"3009",  -- 407        sub  h6
        x"10C4",  -- 408        add  c256
        x"8284",  -- 409        st   >nc
        x"020A",  -- 410        ld   <cls
        x"8310",  -- 411        st   >x
        x"0C30",  -- 412        ld   kk4[x]
        x"8099",  -- 413        st   kk
        x"0C20",  -- 414        ld   du4[x]
        x"80AD",  -- 415        st   du
        x"0C24",  -- 416        ld   su4[x]
        x"80AE",  -- 417        st   su
        x"0008",  -- 418        ld   h5
        x"40B8",  -- 419        mul  c10
        x"809B",  -- 420        st   t
        x"109B",  -- 421        add  t
        x"109B",  -- 422        add  t
        x"809B",  -- 423        st   t
        x"109B",  -- 424        add  t
        x"108A",  -- 425        add  akn
        x"803F",  -- 426        st   kb
        x"009B",  -- 427        ld   t
        x"30B9",  -- 428        sub  c12
        x"D1B4",  -- 429        jn   pl1
        x"00E2",  -- 430        ld   c29491
        x"809C",  -- 431        st   sq
        x"00E9",  -- 432        ld   c24576
        x"809D",  -- 433        st   lim
        x"0097",  -- 434        ld   rt
        x"C1B9",  -- 435        jmp  pl2
        x"00DA",  -- 436 pl1    ld   c5461
        x"809C",  -- 437        st   sq
        x"00D7",  -- 438        ld   c4095
        x"809D",  -- 439        st   lim
        x"00B3",  -- 440        ld   zero
        x"809E",  -- 441 pl2    st   q0
        x"0098",  -- 442        ld   cp
        x"8310",  -- 443        st   >x
        x"30B6",  -- 444        sub  c4
        x"E1CC",  -- 445        jp   cf
        x"0C38",  -- 446        ld   c4k[x]
        x"500A",  -- 447        shr  5
        x"80AC",  -- 448        st   ta
        x"0090",  -- 449        ld   phi
        x"500A",  -- 450        shr  5
        x"1C38",  -- 451        add  c4k[x]
        x"3092",  -- 452        sub  w10
        x"E1C7",  -- 453        jp   cd1
        x"1099",  -- 454        add  kk
        x"80A1",  -- 455 cd1    st   d
        x"00B3",  -- 456        ld   zero
        x"80A9",  -- 457        st   fr
        x"00B5",  -- 458        ld   three
        x"C1DB",  -- 459        jmp  cf3
        x"30B4",  -- 460 cf     sub  one
        x"E1D2",  -- 461        jp   cf1
        x"00C5",  -- 462        ld   c512
        x"80AC",  -- 463        st   ta
        x"00C4",  -- 464        ld   c256
        x"C1D5",  -- 465        jmp  cf2
        x"00C6",  -- 466 cf1    ld   c640
        x"80AC",  -- 467        st   ta
        x"00D8",  -- 468        ld   c4096
        x"80A7",  -- 469 cf2    st   dd
        x"00CB",  -- 470        ld   mfr
        x"80A9",  -- 471        st   fr
        x"00B3",  -- 472        ld   zero
        x"80A1",  -- 473        st   d
        x"80A8",  -- 474        st   dg
        x"80AA",  -- 475 cf3    st   ic
        x"00AC",  -- 476 ci     ld   ta
        x"8301",  -- 477        st   >ta
        x"00A1",  -- 478        ld   d
        x"10A1",  -- 479        add  d
        x"40E1",  -- 480        mul  c19440
        x"809B",  -- 481        st   t
        x"00E0",  -- 482        ld   c24300
        x"309B",  -- 483        sub  t
        x"809B",  -- 484        st   t
        x"109B",  -- 485        add  t
        x"409B",  -- 486        mul  t
        x"80A2",  -- 487        st   f
        x"0096",  -- 488        ld   nd
        x"30A1",  -- 489        sub  d
        x"5002",  -- 490        shr  1
        x"8242",  -- 491        st   >sl
        x"020E",  -- 492        ld   <clp
        x"809B",  -- 493        st   t
        x"109B",  -- 494        add  t
        x"40A2",  -- 495        mul  f
        x"80A2",  -- 496        st   f
        x"00A9",  -- 497        ld   fr
        x"D1FF",  -- 498        jn   cw1
        x"00A1",  -- 499        ld   d
        x"8242",  -- 500        st   >sl
        x"30C3",  -- 501        sub  c205
        x"E1FF",  -- 502        jp   cw1
        x"020E",  -- 503        ld   <clp
        x"809B",  -- 504        st   t
        x"109B",  -- 505        add  t
        x"109B",  -- 506        add  t
        x"109B",  -- 507        add  t
        x"109B",  -- 508        add  t
        x"40A2",  -- 509        mul  f
        x"80A2",  -- 510        st   f
        x"0004",  -- 511 cw1    ld   h
        x"40E3",  -- 512        mul  c29904
        x"10D5",  -- 513        add  c3936
        x"40A1",  -- 514        mul  d
        x"809B",  -- 515        st   t
        x"020A",  -- 516        ld   <cls
        x"8310",  -- 517        st   >x
        x"00D2",  -- 518        ld   c2867
        x"30A9",  -- 519        sub  fr                  ; (fr: -1 for the front)
        x"309B",  -- 520        sub  t
        x"3C28",  -- 521        sub  wm4[x]
        x"E20C",  -- 522        jp   cv1
        x"00B3",  -- 523        ld   zero
        x"1C28",  -- 524 cv1    add  wm4[x]
        x"1C2C",  -- 525        add  hs4[x]
        x"40AE",  -- 526        mul  su
        x"80A3",  -- 527        st   we
        x"00A1",  -- 528        ld   d
        x"10A1",  -- 529        add  d
        x"809B",  -- 530        st   t
        x"109B",  -- 531        add  t
        x"409C",  -- 532        mul  sq
        x"109E",  -- 533        add  q0
        x"309D",  -- 534 cq1    sub  lim
        x"E21A",  -- 535        jp   cq2
        x"109D",  -- 536        add  lim
        x"C221",  -- 537        jmp  cq4
        x"809B",  -- 538 cq2    st   t
        x"009D",  -- 539        ld   lim
        x"30D8",  -- 540        sub  c4096
        x"D220",  -- 541        jn   cq3
        x"009B",  -- 542        ld   t
        x"C216",  -- 543        jmp  cq1
        x"009D",  -- 544 cq3    ld   lim
        x"8242",  -- 545 cq4    st   >sl
        x"5018",  -- 546        shr  12
        x"809B",  -- 547        st   t
        x"109B",  -- 548        add  t
        x"109B",  -- 549        add  t
        x"103F",  -- 550        add  kb
        x"80ED",  -- 551        st   kl1
        x"10B5",  -- 552        add  three
        x"80EF",  -- 553        st   kl2
        x"020F",  -- 554        ld   <s4
        x"80A0",  -- 555        st   fq
        x"00B3",  -- 556        ld   zero
        x"C0EB",  -- 557        jmp  ck1
        x"003C",  -- 558 ck2    ld   col                 ; the white of the core: 0.55 - 0.18 x light
        x"103C",  -- 559        add  col
        x"40DC",  -- 560        mul  c10813
        x"809B",  -- 561        st   t
        x"00A2",  -- 562        ld   f
        x"309B",  -- 563        sub  t
        x"80A6",  -- 564        st   yw
        x"00C0",  -- 565        ld   c63
        x"80AB",  -- 566        st   i
        x"00A9",  -- 567        ld   fr
        x"D23E",  -- 568        jn   lv2
        x"00BA",  -- 569        ld   c14
        x"80AB",  -- 570        st   i
        x"0089",  -- 571        ld   adi
        x"8109",  -- 572        st   lp
        x"C106",  -- 573        jmp  lv1
        x"00A7",  -- 574 lv2    ld   dd
        x"40D3",  -- 575        mul  c2903
        x"10A7",  -- 576        add  dd
        x"30EA",  -- 577        sub  c7fff
        x"D244",  -- 578        jn   lv9
        x"00B3",  -- 579        ld   zero
        x"10EA",  -- 580 lv9    add  c7fff
        x"80A7",  -- 581        st   dd
        x"00A7",  -- 582 lv3    ld   dd
        x"40AE",  -- 583        mul  su
        x"809B",  -- 584        st   t
        x"00A3",  -- 585        ld   we
        x"309B",  -- 586        sub  t
        x"8242",  -- 587        st   >sl
        x"020E",  -- 588        ld   <clp
        x"80A4",  -- 589        st   w
        x"00EA",  -- 590        ld   c7fff
        x"30A7",  -- 591        sub  dd
        x"30A8",  -- 592        sub  dg
        x"E253",  -- 593        jp   lv7
        x"00B3",  -- 594        ld   zero
        x"809B",  -- 595 lv7    st   t
        x"109B",  -- 596        add  t
        x"409B",  -- 597        mul  t
        x"80A5",  -- 598        st   g
        x"00A4",  -- 599        ld   w
        x"10A4",  -- 600        add  w
        x"40A6",  -- 601        mul  yw
        x"809B",  -- 602        st   t
        x"00A5",  -- 603        ld   g
        x"10A5",  -- 604        add  g
        x"403C",  -- 605        mul  col
        x"109B",  -- 606        add  t
        x"8281",  -- 607        st   >ty
        x"00A5",  -- 608        ld   g
        x"10A5",  -- 609        add  g
        x"403D",  -- 610        mul  col+1
        x"8290",  -- 611        st   >td
        x"00A5",  -- 612        ld   g
        x"10A5",  -- 613        add  g
        x"403E",  -- 614        mul  col+2
        x"8290",  -- 615        st   >td
        x"00AB",  -- 616        ld   i
        x"30B4",  -- 617        sub  one
        x"80AB",  -- 618        st   i
        x"D26F",  -- 619        jn   lv8
        x"00A9",  -- 620        ld   fr
        x"D23E",  -- 621        jn   lv2
        x"C106",  -- 622        jmp  lv1
        x"00A9",  -- 623 lv8    ld   fr
        x"D282",  -- 624        jn   cend
        x"00B3",  -- 625        ld   zero                ; the sixteenth: far away
        x"8281",  -- 626        st   >ty
        x"8290",  -- 627        st   >td
        x"8290",  -- 628        st   >td
        x"00AC",  -- 629        ld   ta
        x"10BC",  -- 630        add  c32
        x"80AC",  -- 631        st   ta
        x"00A1",  -- 632        ld   d
        x"10C9",  -- 633        add  c1024
        x"3099",  -- 634        sub  kk
        x"E27D",  -- 635        jp   ce1
        x"1099",  -- 636        add  kk
        x"80A1",  -- 637 ce1    st   d
        x"00AA",  -- 638        ld   ic
        x"30B4",  -- 639        sub  one
        x"80AA",  -- 640        st   ic
        x"E1DC",  -- 641        jp   ci
        x"0098",  -- 642 cend   ld   cp
        x"10B4",  -- 643        add  one
        x"30B7",  -- 644        sub  c6
        x"D287",  -- 645        jn   ce2
        x"00CC",  -- 646        ld   cm6
        x"10B7",  -- 647 ce2    add  c6
        x"8098",  -- 648        st   cp
        x"0007",  -- 649        ld   h+3
        x"30E8",  -- 650        sub  c4000
        x"809B",  -- 651        st   t
        x"E28F",  -- 652        jp   tr1
        x"00B3",  -- 653        ld   zero
        x"309B",  -- 654        sub  t
        x"30C7",  -- 655 tr1    sub  c1000
        x"D2BD",  -- 656        jn   tr9
        x"00CF",  -- 657        ld   c1748
        x"409B",  -- 658        mul  t
        x"809B",  -- 659        st   t
        x"020B",  -- 660        ld   <ft
        x"5002",  -- 661        shr  1
        x"30B4",  -- 662        sub  one
        x"D29B",  -- 663        jn   tr2
        x"009B",  -- 664        ld   t
        x"109B",  -- 665        add  t
        x"809B",  -- 666        st   t
        x"0090",  -- 667 tr2    ld   phi
        x"109B",  -- 668        add  t
        x"D2AE",  -- 669        jn   tr5
        x"30EA",  -- 670        sub  c7fff
        x"30B4",  -- 671        sub  one
        x"D2AA",  -- 672        jn   tr4
        x"8090",  -- 673        st   phi
        x"0092",  -- 674        ld   w10
        x"30C9",  -- 675        sub  c1024
        x"E2A6",  -- 676        jp   tr3
        x"1099",  -- 677        add  kk
        x"8092",  -- 678 tr3    st   w10
        x"5018",  -- 679        shr  12
        x"8098",  -- 680        st   cp
        x"C2BA",  -- 681        jmp  tr6
        x"10EA",  -- 682 tr4    add  c7fff
        x"10B4",  -- 683        add  one
        x"8090",  -- 684        st   phi
        x"C2BD",  -- 685        jmp  tr9
        x"10EA",  -- 686 tr5    add  c7fff
        x"10B4",  -- 687        add  one
        x"8090",  -- 688        st   phi
        x"0092",  -- 689        ld   w10
        x"5018",  -- 690        shr  12
        x"8098",  -- 691        st   cp
        x"0092",  -- 692        ld   w10
        x"10C9",  -- 693        add  c1024
        x"3099",  -- 694        sub  kk
        x"E2B9",  -- 695        jp   tr7
        x"1099",  -- 696        add  kk
        x"8092",  -- 697 tr7    st   w10
        x"00C9",  -- 698 tr6    ld   c1024
        x"3091",  -- 699        sub  pa
        x"8091",  -- 700        st   pa
        x"0092",  -- 701 tr9    ld   w10
        x"8248",  -- 702        st   >wr
        x"020A",  -- 703        ld   <cls
        x"8310",  -- 704        st   >x
        x"0C10",  -- 705        ld   bx4[x]
        x"809C",  -- 706        st   bx
        x"0C14",  -- 707        ld   by4[x]
        x"809D",  -- 708        st   by
        x"0C18",  -- 709        ld   th4[x]
        x"809E",  -- 710        st   thr
        x"0C1C",  -- 711        ld   of4[x]
        x"1091",  -- 712        add  pa
        x"80B0",  -- 713        st   t1
        x"020D",  -- 714        ld   <il
        x"E2CF",  -- 715        jp   cls1
        x"009D",  -- 716        ld   by
        x"109D",  -- 717        add  by
        x"809D",  -- 718        st   by
        x"0209",  -- 719 cls1   ld   <s7
        x"E2D4",  -- 720        jp   nl2
        x"00B0",  -- 721        ld   t1
        x"10D0",  -- 722        add  c2048
        x"80B0",  -- 723        st   t1
        x"C10E",  -- 724 nl2    jmp  nln
        x"10B0",  -- 725 nlr    add  t1
        x"8250",  -- 726        st   >nl
        x"0004",  -- 727        ld   h
        x"40CE",  -- 728        mul  c1557
        x"10C3",  -- 729        add  c205
        x"3093",  -- 730        sub  sp
        x"5004",  -- 731        shr  2
        x"1093",  -- 732        add  sp
        x"8093",  -- 733        st   sp
        x"0099",  -- 734        ld   kk
        x"30C9",  -- 735        sub  c1024
        x"809B",  -- 736        st   t
        x"109B",  -- 737        add  t
        x"10BC",  -- 738        add  c32
        x"809B",  -- 739        st   t
        x"000B",  -- 740        ld   hp
        x"409B",  -- 741        mul  t
        x"10C8",  -- 742        add  c1023
        x"3096",  -- 743        sub  nd
        x"5004",  -- 744        shr  2
        x"1096",  -- 745        add  nd
        x"8096",  -- 746        st   nd
        x"0090",  -- 747        ld   phi
        x"500A",  -- 748        shr  5
        x"809B",  -- 749        st   t
        x"0096",  -- 750        ld   nd
        x"309B",  -- 751        sub  t
        x"30B4",  -- 752        sub  one
        x"8244",  -- 753        st   >ls
        x"020B",  -- 754        ld   <ft
        x"8310",  -- 755        st   >x
        x"0C38",  -- 756        ld   c4k[x]
        x"500C",  -- 757        shr  6
        x"809B",  -- 758        st   t
        x"1046",  -- 759        add  w1
        x"8046",  -- 760        st   w1
        x"009B",  -- 761        ld   t
        x"5004",  -- 762        shr  2
        x"80B0",  -- 763        st   t1
        x"1097",  -- 764        add  rt
        x"30E9",  -- 765        sub  c24576
        x"E300",  -- 766        jp   vw0
        x"10E9",  -- 767        add  c24576
        x"8097",  -- 768 vw0    st   rt
        x"0047",  -- 769        ld   w1+1
        x"109B",  -- 770        add  t
        x"30B0",  -- 771        sub  t1
        x"8047",  -- 772        st   w1+1
        x"00B4",  -- 773        ld   one
        x"809A",  -- 774 vw1    st   xv
        x"8310",  -- 775        st   >x
        x"0446",  -- 776        ld   w1[b]
        x"E30C",  -- 777        jp   vw2
        x"00B3",  -- 778        ld   zero
        x"3446",  -- 779        sub  w1[b]
        x"809B",  -- 780 vw2    st   t
        x"00EA",  -- 781        ld   c7fff
        x"309B",  -- 782        sub  t
        x"809B",  -- 783        st   t
        x"109B",  -- 784        add  t
        x"4446",  -- 785        mul  w1[b]
        x"843C",  -- 786        st   s1[b]
        x"009A",  -- 787        ld   xv
        x"30B4",  -- 788        sub  one
        x"E306",  -- 789        jp   vw1
        x"00E4",  -- 790        ld   c49200
        x"4006",  -- 791        mul  h+2
        x"10CD",  -- 792        add  c1365
        x"3095",  -- 793        sub  e3
        x"5006",  -- 794        shr  3
        x"1095",  -- 795        add  e3
        x"8095",  -- 796        st   e3
        x"00D4",  -- 797        ld   c3277
        x"403C",  -- 798        mul  s1
        x"1095",  -- 799        add  e3
        x"10BE",  -- 800        add  c28
        x"809F",  -- 801        st   mu
        x"00D1",  -- 802        ld   c2184
        x"403D",  -- 803        mul  s1+1
        x"10DB",  -- 804        add  c7652
        x"80A0",  -- 805        st   mv
        x"00DD",  -- 806        ld   c12288
        x"409F",  -- 807        mul  mu
        x"30BF",  -- 808        sub  c37
        x"80A1",  -- 809        st   ou
        x"00DD",  -- 810        ld   c12288
        x"40A0",  -- 811        mul  mv
        x"30BD",  -- 812        sub  c11                 ; the smoothing leaves the map a quarter row low
        x"80A2",  -- 813        st   ov
        x"020C",  -- 814        ld   <s10
        x"D336",  -- 815        jn   sp1
        x"00EA",  -- 816        ld   c7fff
        x"80A3",  -- 817        st   tc
        x"00B3",  -- 818        ld   zero
        x"80A4",  -- 819        st   ts
        x"80A5",  -- 820        st   tq
        x"C33C",  -- 821        jmp  sp2
        x"00E5",  -- 822 sp1    ld   k32727
        x"80A3",  -- 823        st   tc
        x"00E6",  -- 824        ld   k1638
        x"80A4",  -- 825        st   ts
        x"00E7",  -- 826        ld   k41
        x"80A5",  -- 827        st   tq
        x"0090",  -- 828 sp2    ld   phi
        x"1090",  -- 829        add  phi
        x"40A4",  -- 830        mul  ts
        x"80A7",  -- 831        st   s
        x"0090",  -- 832        ld   phi
        x"1090",  -- 833        add  phi
        x"4090",  -- 834        mul  phi
        x"809B",  -- 835        st   t
        x"109B",  -- 836        add  t
        x"40A5",  -- 837        mul  tq
        x"809B",  -- 838        st   t
        x"00EA",  -- 839        ld   c7fff
        x"309B",  -- 840        sub  t
        x"80A6",  -- 841        st   c
        x"0090",  -- 842        ld   phi
        x"1090",  -- 843        add  phi
        x"4093",  -- 844        mul  sp
        x"10D6",  -- 845        add  c4047
        x"80A8",  -- 846        st   z
        x"00B3",  -- 847        ld   zero
        x"80AB",  -- 848        st   lz
        x"80AC",  -- 849        st   lzl
        x"80AD",  -- 850        st   lzh
        x"80A9",  -- 851        st   k
        x"3091",  -- 852        sub  pa
        x"80AA",  -- 853        st   mk
        x"00C9",  -- 854        ld   c1024
        x"8301",  -- 855        st   >ta
        x"00A8",  -- 856 gl     ld   z
        x"309E",  -- 857        sub  thr
        x"D36B",  -- 858        jn   gl2
        x"009E",  -- 859        ld   thr
        x"40DE",  -- 860        mul  c12400
        x"109E",  -- 861        add  thr
        x"809E",  -- 862        st   thr
        x"00AB",  -- 863        ld   lz
        x"10B4",  -- 864        add  one
        x"80AB",  -- 865        st   lz
        x"8310",  -- 866        st   >x
        x"0C34",  -- 867        ld   q14[x]
        x"80AC",  -- 868        st   lzl
        x"00AB",  -- 869        ld   lz
        x"5004",  -- 870        shr  2
        x"8310",  -- 871        st   >x
        x"0C34",  -- 872        ld   q14[x]
        x"80AD",  -- 873        st   lzh
        x"C358",  -- 874        jmp  gl
        x"00A8",  -- 875 gl2    ld   z
        x"10A8",  -- 876        add  z
        x"10A8",  -- 877        add  z
        x"40A6",  -- 878        mul  c
        x"80AE",  -- 879        st   wc
        x"00A8",  -- 880        ld   z
        x"10A8",  -- 881        add  z
        x"10A8",  -- 882        add  z
        x"40A7",  -- 883        mul  s
        x"80AF",  -- 884        st   ws
        x"00AE",  -- 885        ld   wc
        x"409C",  -- 886        mul  bx
        x"80B0",  -- 887        st   t1
        x"00AF",  -- 888        ld   ws
        x"409D",  -- 889        mul  by
        x"80B2",  -- 890        st   t2p
        x"00AE",  -- 891        ld   wc
        x"10AE",  -- 892        add  wc
        x"409F",  -- 893        mul  mu
        x"809B",  -- 894        st   t
        x"00AF",  -- 895        ld   ws
        x"10AF",  -- 896        add  ws
        x"40A0",  -- 897        mul  mv
        x"309B",  -- 898        sub  t
        x"10A1",  -- 899        add  ou
        x"80B1",  -- 900        st   t3
        x"0209",  -- 901        ld   <s7
        x"E392",  -- 902        jp   gm
        x"00AA",  -- 903        ld   mk
        x"E392",  -- 904        jp   gm
        x"00B3",  -- 905        ld   zero
        x"30B0",  -- 906        sub  t1
        x"80B0",  -- 907        st   t1
        x"00B3",  -- 908        ld   zero
        x"30B2",  -- 909        sub  t2p
        x"80B2",  -- 910        st   t2p
        x"00D9",  -- 911        ld   c5056
        x"30B1",  -- 912        sub  t3
        x"80B1",  -- 913        st   t3
        x"00B0",  -- 914 gm     ld   t1
        x"10AD",  -- 915        add  lzh
        x"8290",  -- 916        st   >td
        x"00B3",  -- 917        ld   zero
        x"30B2",  -- 918        sub  t2p
        x"8290",  -- 919        st   >td
        x"00B1",  -- 920        ld   t3
        x"8310",  -- 921        st   >x
        x"5002",  -- 922        shr  1
        x"8290",  -- 923        st   >td
        x"0440",  -- 924        ld   f2[b]
        x"8290",  -- 925        st   >td
        x"00AF",  -- 926        ld   ws
        x"409C",  -- 927        mul  bx
        x"10AC",  -- 928        add  lzl
        x"8290",  -- 929        st   >td
        x"00AE",  -- 930        ld   wc
        x"409D",  -- 931        mul  by
        x"8290",  -- 932        st   >td
        x"00AF",  -- 933        ld   ws
        x"10AF",  -- 934        add  ws
        x"409F",  -- 935        mul  mu
        x"809B",  -- 936        st   t
        x"00AE",  -- 937        ld   wc
        x"10AE",  -- 938        add  wc
        x"40A0",  -- 939        mul  mv
        x"109B",  -- 940        add  t
        x"809B",  -- 941        st   t
        x"00A2",  -- 942        ld   ov
        x"309B",  -- 943        sub  t
        x"8310",  -- 944        st   >x
        x"5002",  -- 945        shr  1
        x"8290",  -- 946        st   >td
        x"0440",  -- 947        ld   f2[b]
        x"8290",  -- 948        st   >td
        x"00A8",  -- 949        ld   z
        x"1093",  -- 950        add  sp
        x"80A8",  -- 951        st   z
        x"00CA",  -- 952        ld   cm1024
        x"30AA",  -- 953        sub  mk
        x"80AA",  -- 954        st   mk
        x"00A6",  -- 955        ld   c
        x"10A6",  -- 956        add  c
        x"40A3",  -- 957        mul  tc
        x"80B0",  -- 958        st   t1
        x"00A7",  -- 959        ld   s
        x"10A7",  -- 960        add  s
        x"40A4",  -- 961        mul  ts
        x"80B2",  -- 962        st   t2p
        x"00A7",  -- 963        ld   s
        x"10A7",  -- 964        add  s
        x"40A3",  -- 965        mul  tc
        x"80B1",  -- 966        st   t3
        x"00A6",  -- 967        ld   c
        x"10A6",  -- 968        add  c
        x"40A4",  -- 969        mul  ts
        x"10B1",  -- 970        add  t3
        x"80A7",  -- 971        st   s
        x"00B0",  -- 972        ld   t1
        x"30B2",  -- 973        sub  t2p
        x"80A6",  -- 974        st   c
        x"00A9",  -- 975        ld   k
        x"10B4",  -- 976        add  one
        x"80A9",  -- 977        st   k
        x"30BB",  -- 978        sub  c16
        x"D358",  -- 979        jn   gl
        x"C3D4",  -- 980 halt   jmp  halt
        others => x"0000"
        -- >>>
    );
    ---------------------------------------------------------------------------

    signal s_lvq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_caq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_cbq  : std_logic_vector(15 downto 0) := (others => '0');
    signal m_q0, m_q1, m_q2, m_q3 : std_logic_vector(C_PB - 1 downto 0) := (others => '0');
    signal s_pmq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_suq, s_svq, s_tuq, s_tvq : std_logic_vector(15 downto 0) := (others => '0');
    signal r_sb   : std_logic_vector(107 downto 0) := (others => '0');   -- twelve clocks: what else belongs to a place on its way
    signal s_sbq  : std_logic_vector(8 downto 0);
    signal s_hzq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_wdq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_dcq, s_ftq : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_lv : signal is true;
    attribute no_rw_check of r_ca : signal is true;
    attribute no_rw_check of r_cb : signal is true;
    attribute no_rw_check of r_m0 : signal is true;
    attribute no_rw_check of r_m1 : signal is true;
    attribute no_rw_check of r_m2 : signal is true;
    attribute no_rw_check of r_m3 : signal is true;
    attribute no_rw_check of r_pm : signal is true;
    attribute no_rw_check of r_su : signal is true;
    attribute no_rw_check of r_sv : signal is true;
    attribute no_rw_check of r_tu : signal is true;
    attribute no_rw_check of r_tv : signal is true;
    attribute no_rw_check of r_hz : signal is true;
    attribute no_rw_check of r_wd : signal is true;
    attribute no_rw_check of r_dc : signal is true;
    attribute no_rw_check of r_ft : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";            -- lines a frame: 1080 / 720 / 576 / 480
    signal s_il   : std_logic := '0';                                -- interlaced: half the lines a field
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
    signal s_vstep : unsigned(2 downto 0) := "010";                  -- 1080-line units a pixel, in halves
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_cm1  : unsigned(4 downto 0)  := to_unsigned(23, 5);     -- a cell's width - 1
    signal s_inc  : unsigned(15 downto 0) := to_unsigned(2731, 16);  -- rows of the map a line, 0.16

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
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s5_y   : unsigned(9 downto 0) := (others => '0');
    signal s1_u, s1_v, s2_c : unsigned(5 downto 0) := (others => '0');   -- the live picture's colour
    signal s3_c, s4_c, s5_c : signed(4 downto 0) := (others => '0');
    signal s_av   : std_logic_vector(14 downto 5) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '0');        -- the pixel at t5
    signal s_ln   : unsigned(10 downto 0) := (others => '0');        -- the active line, 0 at the top
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11

    -- Osc
    signal o_ph   : unsigned(1 downto 0) := "00";
    signal o_vx   : unsigned(12 downto 0) := (others => '0');
    signal o_ra, o_rb, o_rc, o_op : unsigned(11 downto 0) := (others => '0');
    signal o_t    : unsigned(5 downto 0) := (others => '0');
    signal o_n    : std_logic := '0';
    signal o_s    : signed(7 downto 0) := (others => '0');
    signal o_acc  : signed(10 downto 0) := (others => '0');
    signal o_r    : unsigned(7 downto 0) := (others => '0');
    signal o_a8   : signed(7 downto 0) := (others => '0');
    signal o_ok   : std_logic := '0';
    signal s4_oy  : unsigned(7 downto 0) := to_unsigned(16, 8);

    -- the live picture at the engine's end
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_P - 4) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto C_P - 7) := (others => '1');
    signal l0_y   : unsigned(7 downto 0) := (others => '0');
    signal l1_y   : signed(12 downto 0) := (others => '0');
    signal l_y    : unsigned(8 downto 0) := (others => '0');
    signal l0_c   : signed(4 downto 0) := (others => '0');
    signal l1_c   : signed(8 downto 0) := (others => '0');
    signal l_c    : signed(7 downto 0) := (others => '0');

    -- cell clock
    signal c_h    : unsigned(4 downto 0) := (others => '0');         -- the clock within a cell, 0 when its first pixel is at t6
    signal c_s    : unsigned(1 downto 0) := (others => '0');
    signal c_g, c_gp : unsigned(6 downto 0) := (others => '0');      -- its column; the one before
    signal c_run, c_pre, c_v1, c_end, c_q8, c_q9, c_qa : std_logic := '0';
    signal c_go   : std_logic := '0';                                -- a line of its own in vertical blanking
    signal s_st   : std_logic := '0';                                -- the map is read for the front (clocks 0, 1, 2 of a cell) and for pass B (clock 3): the copies wait
    signal s_old0, s_old1 : std_logic_vector(C_PB - 1 downto 0) := (others => '0');   -- what the map still has in pass B's two cells, even and odd column
    signal z_run  : std_logic := '0';                                -- nine of them after every field
    signal z_n    : unsigned(3 downto 0) := (others => '0');
    signal k_fy   : unsigned(21 downto 0) := (others => '0');        -- rows of cells, 6.16, at this line
    signal k_l0, k_l1, k_r1, k_r2 : std_logic := '0';                -- first / second line of a row; a row above it, two rows
    signal k_ls   : unsigned(1 downto 0) := (others => '0');
    signal k_ln   : unsigned(3 downto 0) := (others => '0');         -- lines of the row counted so far
    signal k_cnt, k_fst : std_logic := '0';
    signal s_fy   : unsigned(15 downto 0) := (others => '0');        -- the place in row s_vb of the line being prepared, 0.16
    signal s_va, s_vb, s_vd : unsigned(5 downto 0) := (others => '0');
    signal s_vi   : unsigned(1 downto 0) := (others => '0');
    signal c_bk   : std_logic := '0';

    -- cells coming in
    signal s6_y   : unsigned(9 downto 0) := (others => '0');
    signal s_cs   : unsigned(12 downto 0) := (others => '0');
    signal s_sm, s_ct : unsigned(15 downto 0) := (others => '0');
    signal s_caa  : unsigned(7 downto 0);
    signal s_ca1  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_cwa  : unsigned(7 downto 0) := (others => '0');
    signal s_cwd  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_cwe  : std_logic := '0';

    -- the passes: q(k) = k clocks after a cell's first one
    signal q_a, q_b : std_logic := '0';                              -- this line does pass A, pass B
    signal q      : std_logic_vector(15 downto 1) := (others => '0');
    signal q_c0, q_top : std_logic := '0';
    signal s_cb0  : unsigned(6 downto 0);
    signal s_cw   : unsigned(6 downto 0) := (others => '0');         -- the column being finished (from q(8) on)
    signal x_a    : signed(12 downto 0) := (others => '0');
    signal x_b    : unsigned(5 downto 0) := (others => '0');
    signal x_p    : signed(18 downto 0);                             -- the product: two halves, added where it is used
    signal x_pl, x_ph : signed(15 downto 0) := (others => '0');
    signal x_s0, x_s1, x_r : unsigned(11 downto 0) := (others => '0');
    signal s_h, s_bq : unsigned(11 downto 0) := (others => '0');
    signal s_pl   : signed(12 downto 0) := (others => '0');
    signal s_gs   : signed(19 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := (others => '0');
    signal s_hv   : unsigned(11 downto 0) := to_unsigned(1200, 12);  -- its own scene (see p_pas)
    signal s_mvr  : unsigned(5 downto 0) := (others => '0');         -- the row being written
    signal s_mwa  : unsigned(9 downto 0) := (others => '0');
    signal s_mwd  : std_logic_vector(C_PB - 1 downto 0) := (others => '0');
    signal s_mwe  : std_logic_vector(3 downto 0) := (others => '0');

    -- cells beyond a line
    signal s_thr  : unsigned(9 downto 0) := to_unsigned(128, 10);    -- the line, counted from the dark end or (s_inv) from the light end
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
    signal w_x, w_thr, w_low, w_g, w_cam, w_nc, w_fc, w_ta, w_ty, w_td, w_nl, w_wr, w_ls, w_sl : std_logic;
    signal c_sl   : signed(16 downto 0) := (others => '0');          -- a number to be scaled

    -- what it hands out
    signal s_low  : unsigned(11 downto 0) := to_unsigned(512, 12);   -- the dark bound
    signal s_g    : unsigned(11 downto 0) := to_unsigned(364, 12);   -- gain x 256
    constant C_BC : unsigned(5 downto 0) := to_unsigned(57, 6);      -- the step of the smoothing, x 64
    constant C_RO : unsigned(12 downto 0) := to_unsigned(506, 13);   -- how many rows further down the map is read, 2.11: 2 (64 / step - 1)
    signal s_cam  : unsigned(3 downto 0) := to_unsigned(8, 4);       -- camera strength, 0 .. 8 (for the live picture)
    signal s_nc   : unsigned(6 downto 0) := (others => '0');         -- 64 - camera strength (0 .. 64)
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s
    signal s_n    : unsigned(2 downto 0) := "011";                   -- front lines: 1 .. 5
    signal s_ofs  : unsigned(6 downto 0) := to_unsigned(42, 7);      -- the front distance's scale
    signal s_mir  : std_logic := '0';                                -- the odd copies are mirrored; with s_mio the even ones
    signal s_mio  : std_logic := '0';
    signal x_ta   : unsigned(10 downto 0) := (others => '0');        -- table and address the processor writes to
    signal x_ty   : std_logic_vector(7 downto 0) := (others => '0');
    signal x_mr   : std_logic_vector(1 downto 0) := "00";
    signal x_wr, x_ls : unsigned(3 downto 0) := (others => '0');
    signal s_wr   : unsigned(3 downto 0) := (others => '0');         -- the number of the first copy (its colours travel with it)
    signal s_ls   : unsigned(3 downto 0) := (others => '0');         -- the last copy that is drawn
    signal x_pn   : std_logic := '0';
    signal x_go   : std_logic;

    -- the map on its way out
    signal s_sqm  : unsigned(C_PB - 1 downto 0);
    signal s_sq1, s_sq2, s_rb : unsigned(C_PB - 1 downto 0) := (others => '0');
    signal s_ma   : signed(C_PB downto 0) := (others => '0');
    signal s_mb   : unsigned(6 downto 0) := (others => '0');
    signal s_mpl  : signed(C_PB + 3 downto 0) := (others => '0');
    signal s_mph  : signed(C_PB + 4 downto 0) := (others => '0');
    signal s_mp   : signed(C_PB + 7 downto 0);
    signal s_wa, s_wc : unsigned(6 downto 0) := (others => '0');
    signal s_sum  : signed(C_PB + 9 downto 0) := (others => '0');
    signal s_sl   : signed(10 downto 0) := (others => '0');          -- the slope down, map units a row of cells, x 2
    signal s_slc  : unsigned(5 downto 0);
    signal s_bwp  : std_logic := '0';
    signal s_bwa  : unsigned(7 downto 0) := (others => '0');
    signal s_bwd  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_bwe  : std_logic := '0';
    signal s_cba  : unsigned(7 downto 0);

    -- the walk along the line
    signal d_g    : std_logic_vector(4 downto 1) := (others => '0');
    signal d_rp   : unsigned(6 downto 0) := (others => '0');
    signal d_rq, d_rl, d_r0 : unsigned(C_PB + 1 downto 0) := (others => '0');
    signal d_dn, d_dl : signed(C_PB + 2 downto 0) := (others => '0');
    signal d_en, d_ec : signed(C_PB + 3 downto 0) := (others => '0');
    signal d_es   : signed(C_PB + 4 downto 0) := (others => '0');
    signal d_t1, d_t2 : std_logic := '0';
    signal d_s    : signed(C_PB + 9 downto 0) := (others => '0');
    signal d_v    : signed(C_PB + 13 downto 0) := (others => '0');
    signal d_k    : unsigned(8 downto 0) := to_unsigned(57, 9);
    signal d_pa   : signed(C_PB + 11 downto 0) := (others => '0');
    signal d_pb   : signed(C_PB + 10 downto 0) := (others => '0');
    signal d_ps, d_ss : signed(C_PB + 5 downto 0) := (others => '0');
    signal d_t    : unsigned(C_PB + 3 downto 0) := (others => '0');
    signal d_sc, d_sg : unsigned(5 downto 0) := (others => '0');     -- the slope down: as it comes, and the one to go to
    signal d_gy   : unsigned(12 downto 0) := (others => '0');        -- smoothed along the line, 8.5
    signal d_gl   : unsigned(4 downto 0) := to_unsigned(18, 5);

    -- the copies: which one, where in the map
    signal e_go, e_fst, e_run, e_tb : std_logic := '0';
    signal e_ph   : unsigned(1 downto 0) := "00";
    signal e_k, e_km : unsigned(3 downto 0) := (others => '0');
    signal e_i    : unsigned(8 downto 0) := (others => '0');
    signal e_il   : std_logic := '0';
    signal e_sa   : unsigned(7 downto 0);
    signal e_ta   : unsigned(7 downto 0);
    signal e1_run : std_logic := '0';
    signal e1_ph  : unsigned(1 downto 0) := "00";
    signal e1_k   : unsigned(3 downto 0) := (others => '0');
    signal e1_d   : unsigned(4 downto 0) := (others => '0');
    signal p_u, p_v : unsigned(15 downto 0) := (others => '0');      -- the place - half a cell, in cells, 9.7
    signal p_ev, p_we : std_logic := '0';
    signal p_wa   : unsigned(4 downto 0) := (others => '0');
    signal p_lz   : unsigned(3 downto 0) := (others => '0');
    signal a_ne   : unsigned(4 downto 0);
    signal a_me   : unsigned(5 downto 0);
    signal a_0, a_1, a_2, a_3 : unsigned(9 downto 0);

    -- the copies: how far to the line
    signal v1_b   : std_logic_vector(1 downto 0) := "00";
    signal v1_f, v1_h : std_logic := '0';                            -- on the copy's frame; on a level piece of it
    signal v1_wu, v1_wv, v2_wu, v2_wv, v3_wu, v3_wv, v4_wv, v5_wv, v6_wv : unsigned(4 downto 0) := (others => '0');
    signal v2_00, v2_01, v2_10, v2_11, v3_a, v3_b, v4_a, v4_b : unsigned(7 downto 0) := (others => '0');
    signal v3_d, v3_e, v4_gx : signed(8 downto 0) := (others => '0');
    signal v4_p, v4_q : signed(13 downto 0) := (others => '0');
    signal v5_t, v5_s, v6_t, v7_t : unsigned(12 downto 0) := (others => '0');
    signal v6_d   : signed(13 downto 0) := (others => '0');
    signal v7_p   : signed(14 downto 0) := (others => '0');
    signal v5_x   : unsigned(7 downto 0) := (others => '0');
    signal v7_y   : unsigned(9 downto 0) := (others => '0');
    signal v6_xn, v8_yn, v9_dn : unsigned(9 downto 0) := (others => '0');
    signal v8_m   : unsigned(10 downto 0) := (others => '0');
    signal v7_lx, v8_lx, v9_lx, v9_ly, va_lx, va_ly : unsigned(6 downto 0) := (others => '0');
    signal va_ld, vb_ld, vc_ld, vd_ld : unsigned(6 downto 0) := (others => '0');
    signal va_dl  : signed(7 downto 0) := (others => '0');
    signal vb_a   : unsigned(5 downto 0) := (others => '0');
    signal vb_n   : std_logic := '0';
    signal vb_m   : unsigned(6 downto 0) := (others => '0');
    signal vc_g   : signed(8 downto 0) := (others => '0');
    signal vc_q   : unsigned(4 downto 0) := (others => '0');
    signal vd_r   : signed(9 downto 0) := (others => '0');
    signal vd_a, ve_a, vf_a : unsigned(5 downto 0) := (others => '0');
    signal ve_c   : signed(9 downto 0) := (others => '0');
    signal vd_f, ve_f : unsigned(4 downto 0) := (others => '0');     -- how close to a line a nearly flat place may come at most
    signal vd_z, ve_z, vf_z : unsigned(6 downto 0) := (others => '0');   -- how far the copy's glow reaches
    signal vf_c   : unsigned(5 downto 0) := (others => '0');
    signal v_gx, v_gy, v_dv : std_logic_vector(15 downto 4) := (others => '0');   -- the signs on their way (vN: bit N)
    signal vd_k, ve_k, vf_k : unsigned(3 downto 0) := (others => '0');
    signal vd_sl, ve_sl, vf_sl, vd_in, ve_in, vd_dk, ve_dk : std_logic := '0';

    -- the nearest one
    signal n_c    : unsigned(5 downto 0) := (others => '1');
    signal n_a    : unsigned(5 downto 0) := (others => '0');
    signal n_k    : unsigned(3 downto 0) := (others => '0');
    signal n_we   : std_logic := '0';
    signal w_i    : unsigned(8 downto 0) := (others => '0');
    signal w_bk   : std_logic := '0';
    signal w_wd   : std_logic_vector(15 downto 0);

    -- the block's line at a pixel
    signal x_a18  : unsigned(10 downto 0) := (others => '0');
    signal x_ny   : unsigned(1 downto 0) := "00";
    signal x20_d  : unsigned(6 downto 0) := (others => '0');
    signal x20_c  : unsigned(3 downto 0) := (others => '0');          -- |cosine| and its sign
    signal x20_n  : std_logic := '0';
    signal x20_s  : unsigned(3 downto 0) := (others => '0');
    signal x20_k, x21_k, x22_k, x23_k, x24_k : unsigned(3 downto 0) := (others => '0');
    signal x21_d  : unsigned(6 downto 0) := (others => '0');
    signal x21_x  : signed(6 downto 0) := (others => '0');
    signal x21_y, x22_y : signed(7 downto 0) := (others => '0');
    signal x22_s, x23_s : signed(10 downto 0) := (others => '0');
    signal x24_l  : unsigned(3 downto 0) := (others => '0');
    signal x24_p  : std_logic := '0';

    -- the front tubes
    signal f18_a, f19_w : unsigned(11 downto 0) := (others => '0');
    signal f18_v  : unsigned(9 downto 0) := (others => '0');
    signal f20_m  : unsigned(10 downto 0) := (others => '0');
    signal f21_n  : unsigned(9 downto 0) := (others => '0');
    signal f22_l  : unsigned(7 downto 0) := (others => '0');
    signal f23_c  : signed(9 downto 0) := (others => '0');
    signal f24_c  : unsigned(6 downto 0) := (others => '0');
    signal h_m    : unsigned(12 downto 0) := (others => '0');
    signal h_n    : unsigned(9 downto 0) := (others => '0');
    signal h_l, h_a, h_b, h_c, h_x : unsigned(7 downto 0) := (others => '0');
    signal h_p    : std_logic_vector(2 downto 0) := (others => '0');
    signal h_d    : signed(8 downto 0) := (others => '0');
    signal h_e    : unsigned(5 downto 0) := (others => '0');
    signal h_g    : unsigned(8 downto 0) := (others => '0');
    signal h_o    : signed(9 downto 0) := (others => '0');
    signal h_t    : unsigned(6 downto 0) := (others => '0');          -- how close to a line a nearly flat place may come at most
    signal h_f    : unsigned(6 downto 0) := (others => '0');

    -- the light of all copies: the sum
    type t_hzr is array (0 to 15) of std_logic_vector(14 downto 0);
    signal r_hzr  : t_hzr := (others => (others => '0'));            -- the copies' colours (light, Cb, Cr), going round with the copies
    signal hz_rp  : unsigned(3 downto 0) := (others => '0');         -- the number of the one in front
    signal hz_bz  : unsigned(4 downto 0) := (others => '0');         -- not 0: copies on their way
    signal hz_pd, hz_pp : std_logic := '0';                          -- a new colour waits for its place; it is Cr
    signal hz_ps  : unsigned(3 downto 0) := (others => '0');
    signal hz_pc  : std_logic_vector(4 downto 0) := (others => '0');
    signal hz_ph  : unsigned(4 downto 0) := (others => '0');         -- where in its cell a block begins (pixels), and the cell
    signal hz_cl  : unsigned(6 downto 0) := (others => '0');
    signal ha_t   : signed(6 downto 0) := (others => '0');
    signal hb_g   : unsigned(3 downto 0) := (others => '0');
    signal ha_s, ha_v, ha_l, hb_s, hb_v, hb_l, hc_v, hc_l : std_logic := '0';
    signal hc_y   : signed(9 downto 0) := (others => '0');
    signal hc_u, hc_v2 : signed(8 downto 0) := (others => '0');
    signal hd_y   : unsigned(12 downto 0) := (others => '0');
    signal hd_u, hd_v : signed(13 downto 0) := (others => '0');
    signal hz_ta  : unsigned(6 downto 0) := (others => '0');
    signal hz_tw  : std_logic_vector(15 downto 0) := (others => '0');
    signal hz_tp  : std_logic := '0';
    -- eased down the screen (a column at a time) and along the line
    signal hz_q   : std_logic_vector(6 downto 0) := (others => '0');
    signal hz_c   : unsigned(6 downto 0) := (others => '0');
    signal hz_ok, hz_we : std_logic;
    signal hz_ra, hz_wa : unsigned(7 downto 0);
    signal hz_wd  : std_logic_vector(15 downto 0);
    signal hz_t, hz_h : std_logic_vector(15 downto 0) := (others => '0');
    signal hz_h2  : std_logic_vector(11 downto 0) := (others => '0');
    signal hz_y   : unsigned(9 downto 0) := (others => '0');
    signal hz_u, hz_v : signed(8 downto 0) := (others => '0');
    signal hz_py  : unsigned(11 downto 0) := (others => '0');
    signal hz_pa, hz_pb : signed(8 downto 0) := (others => '0');

    -- together
    signal t25_s  : unsigned(2 downto 0) := (others => '0');
    signal t26_y  : unsigned(7 downto 0) := (others => '0');
    signal t26_c  : signed(7 downto 0) := (others => '0');
    signal t26_py : signed(11 downto 0) := (others => '0');
    signal t26_pc : signed(10 downto 0) := (others => '0');
    signal t27_y  : unsigned(9 downto 0) := (others => '0');
    signal t27_c  : signed(9 downto 0) := (others => '0');

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- the engine's light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- its colour, Cb and Cr
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_ou0, s_ou1, s_ou2, s_ouf : signed(9 downto 0) := (others => '0');
    signal s_ov0, s_ov1, s_ov2, s_ovf : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;

begin

    p_lbl5 : process(clk)
    begin
        if rising_edge(clk) then
            s_lbl5 <= registers_in(4);
            if unsigned(registers_in(4)) >= 5 then
                s_live5_n <= '1';
            elsif s_live5_n = '0' then
                case registers_in(4)(2 downto 0) is
                    when "000"  => s_lbl5 <= std_logic_vector(to_unsigned(102, 10));
                    when "001"  => s_lbl5 <= std_logic_vector(to_unsigned(307, 10));
                    when "010"  => s_lbl5 <= std_logic_vector(to_unsigned(512, 10));
                    when "011"  => s_lbl5 <= std_logic_vector(to_unsigned(716, 10));
                    when others => s_lbl5 <= std_logic_vector(to_unsigned(921, 10));
                end case;
            end if;
        end if;
    end process p_lbl5;

    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4      => s_vc <= "11"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);  s_cm1 <= to_unsigned(8, 5);    -- 480
                when 8 | 12     => s_vc <= "10"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);  s_cm1 <= to_unsigned(8, 5);    -- 576
                when 5 | 6 | 14 => s_vc <= "01"; s_vstep <= "011"; s_wm1 <= to_unsigned(1279, 11); s_cm1 <= to_unsigned(15, 5);   -- 720p
                when others     => s_vc <= "00"; s_vstep <= "010"; s_wm1 <= to_unsigned(1919, 11); s_cm1 <= to_unsigned(23, 5);   -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 | 1 | 2 | 10 => s_il <= '1';
                when others             => s_il <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is
                when 11 | 3 | 9 | 7 | 13 | 15 => s_slow <= '1';                -- 24 .. 30 fields a second
                when others                   => s_slow <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is                                -- 45 x 65536 / lines a field
                when 0          => s_inc <= to_unsigned(12288, 16);
                when 4          => s_inc <= to_unsigned(6144, 16);
                when 8          => s_inc <= to_unsigned(10240, 16);
                when 12         => s_inc <= to_unsigned(5120, 16);
                when 5 | 6 | 14 => s_inc <= to_unsigned(4096, 16);
                when 1 | 2 | 10 => s_inc <= to_unsigned(5462, 16);
                when others     => s_inc <= to_unsigned(2731, 16);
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
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_y  <= s1_y;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
            s3_y  <= s2_y;
            s4_y  <= s3_y;
            -- its colour in 32 steps, Cb and Cr in turn like everywhere further down (U and V the other way round on the hardware)
            s1_u  <= unsigned(data_in.u(9 downto 4));
            s1_v  <= unsigned(data_in.v(9 downto 4));
            if s_x(0) = '0' then s2_c <= s1_v; else s2_c <= s1_u; end if;      -- (pixel s_x + 4 is in s1)
            if s_sw(4) = '1' then
                s3_c <= (others => '0');
            elsif s2_c = 63 then
                s3_c <= "01111";
            else
                s3_c <= signed(std_logic_vector'((not s2_c(5)) & std_logic_vector(s2_c(4 downto 1)))) + signed(std_logic_vector'("0000" & s2_c(0)));
            end if;
            s4_c  <= s3_c;
            s5_c  <= s4_c;
            if s_sw(4) = '1' then                      -- S11
                s5_y <= s4_oy & "00";
            else
                s5_y <= s4_y;
            end if;
            s_av  <= s_av(13 downto 5) & g_avid;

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
            if s_fld = '1' then
                s_ln <= (others => '0');
            elsif s_av(7) = '1' and s_av(6) = '0' then
                s_ln <= s_ln + 1;
            end if;

            s_wp <= s_wp + 1;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Osc: three travelling waves on a 4-pixel grid, one square table shared, summed and clipped into lights.
    -- The value of the group of four that began 8 pixels ago; before that the value at the line's start.
    ---------------------------------------------------------------------------
    p_osc : process(clk)
        variable v_y, v_x, v_r : unsigned(11 downto 0);
        variable v_q  : unsigned(7 downto 0);
        variable v_a  : unsigned(10 downto 0);
        variable v_v  : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            -- the three phases at the line's start (1024 a period; the map's row count is the height)
            v_y  := k_fy(21 downto 10);
            o_ra <= shift_right(v_y, 2) + s_fc(11 downto 0);
            o_rb <= not shift_right(v_y, 1) - s_fc(11 downto 0);
            o_rc <= shift_right(v_y, 1) + s_fc(12 downto 1);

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

            if o_ph = 2 then
                o_acc <= to_signed(13, 11);
            else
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

            if o_ok = '1' and o_ph = 3 then
                v_v := signed(resize(o_r, 10)) + resize(o_a8, 10) + 44;
                if v_v < 16 then
                    s4_oy <= to_unsigned(16, 8);
                elsif v_v > 235 then
                    s4_oy <= to_unsigned(235, 8);
                else
                    s4_oy <= unsigned(v_v(7 downto 0));
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The ring. Written with light and avid at t5, syncs at t2; read so that light and avid are at C_P - 4 in s_lvq.
    ---------------------------------------------------------------------------
    p_rlv : process(clk)
    begin
        if rising_edge(clk) then
            r_lv(to_integer(s_wp)) <= std_logic_vector(s5_y(9 downto 2)) & std_logic_vector(s5_c) & s_av(5) & s2_vs & s2_hs;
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
    p_av(C_P - 4) <= s_lvq(2);

    -- S9: the live picture behind it all, half as bright, x camera strength (l_y, l_c at t26)
    p_liv : process(clk)
        variable v_y : unsigned(7 downto 0);
        variable v_l : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            v_y := unsigned(s_lvq(15 downto 8));
            if v_y(7 downto 4) = 0 then
                l0_y <= (others => '0');
            else
                l0_y <= (v_y(7 downto 4) - 1) & v_y(3 downto 0);
            end if;
            l1_y <= f_mul(f_s(l0_y), s_cam);
            v_l := (others => '0');
            l_c <= (others => '0');
            if s_sw(2) = '1' then
                v_l := unsigned(l1_y(11 downto 4));
                l_c <= l1_c(8 downto 1);
            end if;
            l0_c <= signed(s_lvq(7 downto 3));
            l1_c <= f_mul(l0_c, s_cam);
            l_y <= resize(v_l, 9) + hz_py(11 downto 4);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The cell clock, and the lines of a row of cells.
    -- A row's first line (k_l0) does pass B of the row two above, its second (k_l1) pass A of the row above, whose cells are
    -- complete; its own cells are taken from the second line on. After the last line nine lines of their own in blanking finish
    -- the map: B43, A44, B44, then rows 45, 46 and 47 from row 44's cells once more. The last of them also prepares line 0.
    ---------------------------------------------------------------------------
    p_cell : process(clk)
        variable v_ky, v_fy : unsigned(16 downto 0);
        variable v_ls : unsigned(1 downto 0);
        variable v_st : std_logic;
    begin
        if rising_edge(clk) then
            c_end <= '0';
            c_q8  <= '0';
            c_q9  <= c_q8;
            c_qa  <= c_q9;
            c_go  <= '0';
            if (s_av(5) = '1' and s_av(6) = '0') or c_go = '1' then
                c_h   <= (others => '0');
                c_s   <= (others => '0');
                c_g   <= (others => '0');
                c_v1  <= '0';
                c_run <= '1';
                c_pre <= c_go;
                s_st  <= '1';
            else
                if c_h = s_cm1 then
                    c_h  <= (others => '0');
                    c_s  <= (others => '0');
                    c_gp <= c_g;
                    s_st <= c_run and not (c_g(6) and c_g(3) and c_g(2) and c_g(1) and c_g(0));     -- the cell after the last needs no look
                    if c_run = '1' then
                        c_g  <= c_g + 1;
                        c_v1 <= not c_pre;
                    end if;
                else
                    c_h <= c_h + 1;
                    if c_s = 2 then c_s <= (others => '0'); else c_s <= c_s + 1; end if;
                end if;
                if c_h = 2 then
                    s_st <= s_st and q_b and not c_g(0);                        -- pass B: the old values of two cells at once
                elsif c_h = 3 then
                    s_st <= '0';
                end if;
                if c_h = 8 then
                    c_q8 <= '1';
                    if c_run = '1' and c_g(6) = '1' and c_g(4) = '1' then       -- one cell after the last
                        c_run <= '0';
                        c_v1  <= '0';
                        c_end <= '1';
                    end if;
                end if;
            end if;

            if s_av(5) = '1' and s_av(6) = '0' then
                z_run <= '0';
            elsif s_fld = '1' then
                z_run <= '1';
                z_n   <= (others => '0');
                c_go  <= '1';
            elsif c_end = '1' and z_run = '1' then
                if z_n(3) = '1' then
                    z_run <= '0';
                else
                    z_n  <= z_n + 1;
                    c_go <= '1';
                end if;
            end if;

            -- the row coming in
            if s_vc = "00" and s_il = '0' then                                  -- every third line, every second, every one
                v_ls := "10";
            elsif s_vc = "01" then
                v_ls := "01";
            else
                v_ls := "00";
            end if;
            v_ky := resize(k_fy(15 downto 0), 17) + resize(s_inc, 17);
            if s_fld = '1' then
                k_fy <= (others => '0');
                k_l0 <= '1';
                k_l1 <= '0';
                k_r1 <= '0';
                k_r2 <= '0';
                k_ls <= (others => '0');
                k_ln <= (others => '0');
            elsif c_end = '1' and c_pre = '0' then
                k_fy <= (k_fy(21 downto 16) + v_ky(16 downto 16)) & v_ky(15 downto 0);
                k_l0 <= v_ky(16);
                k_l1 <= k_l0;
                if v_ky(16) = '1' then
                    k_r1 <= '1';
                    k_r2 <= k_r1;
                    k_ls <= (others => '0');
                    k_ln <= (others => '0');
                elsif k_l0 = '0' then
                    if k_ls = v_ls then k_ls <= (others => '0'); else k_ls <= k_ls + 1; end if;
                    if k_ls = 0 and k_ln(3) = '0' then
                        k_ln <= k_ln + 1;
                    end if;
                end if;
            end if;
            k_cnt <= '0';
            if k_l0 = '0' and k_ls = 0 and k_ln(3) = '0' and not (s_vc(1) = '1' and s_il = '1' and k_ln(2) = '1') then
                k_cnt <= '1';
            end if;
            k_fst <= '0';
            if k_ln = 0 then k_fst <= '1'; end if;

            -- which pass
            if z_run = '1' then
                q_a <= z_n(0);
                q_b <= not z_n(0);
            else
                q_a <= k_l1 and k_r1;
                q_b <= k_l0 and k_r2;
            end if;
            q_top <= not k_r2 and not z_run;                                    -- the first row loads the states
            if c_end = '1' then
                if z_run = '1' and z_n(3) = '1' then
                    s_mvr <= (others => '0');
                elsif q_b = '1' then
                    s_mvr <= s_mvr + 1;
                end if;
            end if;

            -- the row going out: s_va, s_vb, s_vd = the rows above, at and below the line being prepared
            v_fy := resize(s_fy, 17) + resize(s_inc, 17);
            v_st := '0';
            if s_vi /= 0 then
                s_vi <= s_vi - 1;
                v_st := '1';
            end if;
            if c_end = '1' and (c_pre = '0' or z_n(3) = '1') then
                c_bk <= not c_bk;
                s_fy <= v_fy(15 downto 0);
                v_st := v_fy(16);
            end if;
            if s_fld = '1' then
                s_fy <= C_RO(10 downto 0) & "00000";
                s_vi <= C_RO(12 downto 11);
                s_va <= (others => '0');
                s_vb <= (others => '0');
                s_vd <= to_unsigned(1, 6);
            elsif v_st = '1' then
                s_va <= s_vb;
                s_vb <= s_vd;
                if s_vd /= 47 then
                    s_vd <= s_vd + 1;
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Cells coming in, and the RAM they share with the two states of the steps down (read at clock 0: the sum, 1: a state, then the other)
    ---------------------------------------------------------------------------
    s_caa <= '0' & c_g when c_h = 0 else '1' & c_g when c_h = 1 else f_th(c_g);

    p_rca : process(clk)
    begin
        if rising_edge(clk) then
            if s_cwe = '1' then
                r_ca(to_integer(s_cwa)) <= s_cwd;
            end if;
            s_caq <= r_ca(to_integer(s_caa));
        end if;
    end process;

    p_cap : process(clk)
        variable v_smp : std_logic;
    begin
        if rising_edge(clk) then
            s_ca1 <= s_caq;
            if c_h = 2 then
                s_sm <= unsigned(s_ca1);
            end if;
            s6_y <= s5_y;
            case s_vc is
                when "00"   => v_smp := c_s(0);
                when "01"   => v_smp := c_h(0);
                when others => v_smp := '1';
            end case;
            if c_h = 0 then
                s_cs <= (others => '0');
                s_ct <= (s_sm and (15 downto 0 => not k_fst)) + s_cs;
            elsif v_smp = '1' then
                s_cs <= s_cs + s6_y;
            end if;

            s_cwe <= '0';
            if q(6) = '1' and q_a = '1' then
                s_cwa <= '1' & c_g;
                s_cwd <= "0000" & std_logic_vector(x_r);
                s_cwe <= '1';
            elsif q(9) = '1' and q_a = '1' then
                s_cwa <= f_th(s_cw);
                s_cwd <= "0000" & std_logic_vector(x_r);
                s_cwe <= '1';
            elsif c_h = 2 then
                s_cwa <= '0' & c_gp;
                s_cwd <= std_logic_vector(s_ct);
                s_cwe <= c_v1 and k_cnt;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The passes: one subtract, one multiply, one add, three clocks each. q(k) = k clocks into a cell (on into the next one at SD).
    --   A, left to right:  3 the cell -> state 1    6 -> state 2                9 -> the step across, into the buffer at 12
    --   B, right to left:  3 buffer -> step back    6, 7 less the dark bound, x gain    11 camera strength, toward s_hv    14 done
    -- A finished cell goes into the map at q(15), column s_cw of row s_mvr (s_cb0 has the column from q(0) to q(8), s_cw from q(9) to q(17)).
    ---------------------------------------------------------------------------
    s_cb0 <= c_g when q_a = '1' else (not c_g) + 80;
    x_p   <= shift_left(resize(x_ph, 19), 3) + x_pl;

    p_pas : process(clk)
        variable v_t, v_s, v_m : unsigned(11 downto 0);
        variable v_ld : std_logic;
        variable v_r  : signed(13 downto 0);
        variable v_w  : unsigned(11 downto 0);
        variable v_dx, v_dy : unsigned(5 downto 0);
        variable v_di : unsigned(6 downto 0);
        variable v_o  : unsigned(11 downto 0);
        variable v_m2 : unsigned(12 downto 0);
        variable v_e  : signed(12 downto 0);
        variable v_go : std_logic;
    begin
        if rising_edge(clk) then
            q <= q(14 downto 1) & '0';
            if c_h = 0 and c_run = '1' and not (c_g(6) = '1' and c_g(4) = '1') then
                q(1) <= q_a or q_b;
            end if;
            if c_h = 8 then
                s_cw <= s_cb0;
                q_c0 <= '0';
                if c_g = 0 then q_c0 <= '1'; end if;
            end if;
            if q(2) = '1' then s_bq <= unsigned(s_cbq(11 downto 0)); end if;

            if s_vc(1) = '1' and s_il = '1' then v_m := s_sm(14 downto 3); else v_m := s_sm(15 downto 4); end if;
            v_ld := '0';
            v_t  := x_r;
            if q_a = '1' then
                if q(3) = '1' then
                    v_t := v_m; v_s := unsigned(s_ca1(11 downto 0)); v_ld := q_top;
                elsif q(6) = '1' then
                    v_s := unsigned(s_ca1(11 downto 0)); v_ld := q_top;
                else
                    v_s := s_h; v_ld := q_c0;
                end if;
            else
                if q(3) = '1' then
                    v_t := s_bq; v_s := s_h;
                    if c_g = 0 then v_ld := '1'; end if;
                elsif q(6) = '1' then
                    v_s := s_low;
                else
                    v_t := s_hv; v_s := s_w;
                end if;
            end if;
            if q(7) = '0' then
                x_a <= f_s(v_t) - f_s(v_s);
            end if;
            if v_ld = '1' then                                                  -- the first of a row or a column (63/64 is near enough)
                x_b <= (others => '1');
            elsif q_a = '1' or q(3) = '1' then
                x_b <= C_BC;
            elsif q(6) = '1' then
                x_b <= s_g(5 downto 0);
            elsif q(7) = '1' then
                x_b <= s_g(11 downto 6);
            else
                x_b <= s_nc(5 downto 0) or (5 downto 0 => s_nc(6));
            end if;
            x_s0 <= v_s;
            x_s1 <= x_s0;
            x_pl <= f_mul(x_a, x_b(2 downto 0));
            x_ph <= f_mul(x_a, x_b(5 downto 3));
            v_r  := signed(unsigned'('0' & x_s1 & '1')) + x_p(18 downto 5);
            x_r  <= unsigned(v_r(12 downto 1));

            if (q_a = '1' and q(12) = '1') or (q_a = '0' and q(6) = '1') then
                s_h <= x_r;
            end if;

            -- levels, light or dark
            if q(8) = '1' then
                s_pl <= x_p(18 downto 6);
            end if;
            if q(9) = '1' then
                s_gs <= resize(s_pl, 20) + resize(x_p, 20);
            end if;
            if s_gs(19) = '1' then
                v_w := (others => '0');
            elsif s_gs(18 downto 14) /= "00000" then
                v_w := (others => '1');
            else
                v_w := unsigned(s_gs(13 downto 2));
            end if;
            if q(10) = '1' then
                s_w <= v_w;
            end if;

            -- its own scene, where the camera is turned down: diamonds inside each other, up and down in steps of 16 cells
            if s_cw < 40 then v_dx := 39 - s_cw(5 downto 0); else v_dx := s_cw(5 downto 0) - 40; end if;
            if s_mvr < 22 then v_dy := 22 - s_mvr; else v_dy := s_mvr - 22; end if;
            v_di := resize(v_dx, 7) + v_dy;
            s_hv <= (v_di(3 downto 0) xor (3 downto 0 => v_di(4))) & "10000000";

            -- done: into the map, if it is a step or more away from the middle of the old value. So the camera's noise moves no line
            if c_h = 5 and c_g(0) = '0' then
                if s_mvr(0) = '0' then s_old0 <= m_q0; s_old1 <= m_q1; else s_old0 <= m_q2; s_old1 <= m_q3; end if;
            end if;
            v_o := unsigned(s_old0) & "1000";
            if s_cw(0) = '1' then v_o := unsigned(s_old1) & "1000"; end if;
            v_e  := f_s(x_r) - f_s(v_o);
            v_m2 := resize(x_r, 13) + resize(v_o, 13);
            v_go := q_b;
            if v_e(12 downto 4) = "000000000" or v_e(12 downto 4) = "111111111" then
                v_go := '0';
            end if;
            s_mwe <= "0000";
            if q(14) = '1' then
                s_mwa <= f_bk(s_mvr(5 downto 1), s_cw(6 downto 1));
                s_mwd <= std_logic_vector(x_r(11 downto 12 - C_PB));
                if s_il = '1' then                                              -- the two fields see different lines: halfway to the new value
                    s_mwd <= std_logic_vector(v_m2(12 downto 13 - C_PB));
                end if;
                if s_mvr(0) = '0' and s_cw(0) = '0' then s_mwe(0) <= v_go; end if;
                if s_mvr(0) = '0' and s_cw(0) = '1' then s_mwe(1) <= v_go; end if;
                if s_mvr(0) = '1' and s_cw(0) = '0' then s_mwe(2) <= v_go; end if;
                if s_mvr(0) = '1' and s_cw(0) = '1' then s_mwe(3) <= v_go; end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Levels: how many cells of the smoothed picture lie beyond a line. The processor reads the count after the field and sets the next line.
    ---------------------------------------------------------------------------
    p_srv : process(clk)
    begin
        if rising_edge(clk) then
            s_smp <= q(6) and q_b and not c_pre;
            s_byd <= '0';
            if (x_r(11 downto 2) xor (9 downto 0 => s_inv)) < s_thr then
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
    -- The processor. Four clocks an instruction: address of the instruction, instruction, address of the number, number; it is used in the
    -- first clock of the next one, which waits while a multiplication (32) or a shift (2 a place) runs. Starts over at every field start.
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
            -- numbers from outside (.in)
            case to_integer(c_ad(3 downto 0)) is
                when 0      => c_in <= '0' & registers_in(0) & "00000";
                when 1      => c_in <= '0' & registers_in(1) & "00000";
                when 2      => c_in <= '0' & registers_in(2) & "00000";
                when 3      => c_in <= '0' & registers_in(3) & "00000";
                when 4      => c_in <= '0' & s_lbl5 & "00000";
                when 5      => c_in <= '0' & registers_in(5) & "00000";
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= "000000" & std_logic_vector(s_cnt);
                when 10     => c_in <= x"000" & "00" & s_vc;
                when 11     => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 9      => c_in <= s_sw(0) & "000" & x"000";
                when 12     => c_in <= s_sw(3) & "000" & x"000";
                when 13     => c_in <= s_il & "000" & x"000";
                when 14     =>                                              -- kept in 0 .. 511, x 64
                    if c_sl(16) = '1' then
                        c_in <= (others => '0');
                    elsif c_sl(15 downto 9) /= 0 then
                        c_in <= x"7FFF";
                    else
                        c_in <= '0' & std_logic_vector(c_sl(8 downto 0)) & "000000";
                    end if;
                when 15     => c_in <= std_logic_vector(c_sl(11 downto 0)) & x"0";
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
                    when 2 =>
                        c_ph <= "11";
                        c_we <= c_ir(15) and not c_ir(14) and not c_ir(9);
                        c_ow <= c_ir(15) and not c_ir(14) and c_ir(9);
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
    w_ta  <= c_ow and c_ir(8) and c_ir(0);
    w_td  <= c_ow and c_ir(7) and c_ir(4);
    w_cam <= c_ow and c_ir(7) and c_ir(3);
    w_nc  <= c_ow and c_ir(7) and c_ir(2);
    w_fc  <= c_ow and c_ir(7) and c_ir(1);
    w_ty  <= c_ow and c_ir(7) and c_ir(0);
    w_nl  <= c_ow and c_ir(6) and c_ir(4);
    w_wr  <= c_ow and c_ir(6) and c_ir(3);
    w_ls  <= c_ow and c_ir(6) and c_ir(2);
    w_sl  <= c_ow and c_ir(6) and c_ir(1);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x   = '1' then c_xr  <= std_logic_vector(c_a(1 downto 0)); end if;
            if w_low = '1' then s_low <= unsigned(c_a(14 downto 3)); end if;
            if w_g   = '1' then s_g   <= unsigned(c_a(15 downto 4)); end if;
            if w_cam = '1' then s_cam <= unsigned(c_a(15 downto 12)); end if;
            if w_nc  = '1' then s_nc  <= unsigned(c_a(15 downto 9)); end if;
            if w_fc  = '1' then s_fc  <= unsigned(c_a(12 downto 0)); end if;
            if w_nl  = '1' then
                s_ofs <= unsigned(c_a(6 downto 0));
                s_n   <= unsigned(c_a(9 downto 7));
                x_mr  <= std_logic_vector(c_a(11 downto 10));
            end if;
            if w_sl  = '1' then c_sl  <= c_a; end if;
            if w_wr  = '1' then x_wr  <= unsigned(c_a(13 downto 10)); end if;
            if w_ls  = '1' then x_ls  <= unsigned(c_a(13 downto 10)); end if;
            if s_fld = '1' then                                  -- with the new set of steps
                s_mio <= x_mr(0);
                s_mir <= x_mr(1);
                s_wr  <= x_wr;
                s_ls  <= x_ls;
            end if;
            -- tables: >ta the address, >ty a light, >td writes (the light and a colour, or a whole word) and goes on to the next address
            if w_ty = '1' then x_ty <= std_logic_vector(c_a(14 downto 7)); end if;
            if w_td = '1' then
                x_pn <= '1';
            elsif x_go = '1' then
                x_pn <= '0';
            end if;
            if w_ta = '1' then
                x_ta <= unsigned(c_a(10 downto 0));
            elsif x_go = '1' then
                x_ta <= x_ta + 1;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The map's four banks. The copies and the front share the address: p_u, p_v
    ---------------------------------------------------------------------------
    a_ne <= p_v(12 downto 8) + ("0000" & p_v(7));
    a_me <= p_u(13 downto 8) + ("00000" & p_u(7));
    a_0  <= f_bk(a_ne, a_me);
    a_1  <= f_bk(a_ne, p_u(13 downto 8));
    a_2  <= f_bk(p_v(12 downto 8), a_me);
    a_3  <= f_bk(p_v(12 downto 8), p_u(13 downto 8));

    p_rm0 : process(clk)
    begin
        if rising_edge(clk) then
            if s_mwe(0) = '1' then
                r_m0(to_integer(s_mwa)) <= s_mwd;
            end if;
            m_q0 <= r_m0(to_integer(a_0));
        end if;
    end process;
    p_rm1 : process(clk)
    begin
        if rising_edge(clk) then
            if s_mwe(1) = '1' then
                r_m1(to_integer(s_mwa)) <= s_mwd;
            end if;
            m_q1 <= r_m1(to_integer(a_1));
        end if;
    end process;
    p_rm2 : process(clk)
    begin
        if rising_edge(clk) then
            if s_mwe(2) = '1' then
                r_m2(to_integer(s_mwa)) <= s_mwd;
            end if;
            m_q2 <= r_m2(to_integer(a_2));
        end if;
    end process;
    p_rm3 : process(clk)
    begin
        if rising_edge(clk) then
            if s_mwe(3) = '1' then
                r_m3(to_integer(s_mwa)) <= s_mwd;
            end if;
            m_q3 <= r_m3(to_integer(a_3));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The map for the next line, one column a cell: b + (a - b) (1 - t)^2 / 2 + (c - b) t^2 / 2, a / b / c = the rows above / at / below,
    -- and its slope down, (b - a) (1 - t) + (c - b) t, which goes out one column later (in a word of 6 bits: 0 .. 31 as it is, then steps of 4).
    -- It is written into one bank of r_cb while the other is drawn. That RAM also keeps the row between the passes.
    ---------------------------------------------------------------------------
    s_cba <= f_th(s_cb0) when q(1) = '1' else c_bk & d_rp;

    p_rcb : process(clk)
    begin
        if rising_edge(clk) then
            if s_bwe = '1' then
                r_cb(to_integer(s_bwa)) <= s_bwd;
            end if;
            s_cbq <= r_cb(to_integer(s_cba));
        end if;
    end process;

    s_mp  <= resize(shift_left(resize(s_mph, C_PB + 9), 3) + s_mpl, C_PB + 8);
    s_sqm <= unsigned(m_q0) when v1_b = "00" else unsigned(m_q1) when v1_b = "01" else unsigned(m_q2) when v1_b = "10" else unsigned(m_q3);

    p_slc : process(s_sl)
        variable v_a : unsigned(7 downto 0);
    begin
        v_a := unsigned(s_sl(8 downto 1)) xor (7 downto 0 => s_sl(10));
        if v_a(7 downto 5) = 0 then
            s_slc <= '0' & v_a(4 downto 0);
        elsif v_a(7) = '1' and v_a(6 downto 5) /= 0 then
            s_slc <= (others => '1');
        else
            s_slc <= '1' & (v_a(6 downto 5) - 1) & v_a(4 downto 2);
        end if;
    end process;

    p_red : process(clk)
        variable v_t : unsigned(6 downto 0);
        variable v_d : signed(C_PB downto 0);
    begin
        if rising_edge(clk) then
            -- the three rows come in at clocks 2, 3, 4
            if c_h = 2 or c_h = 3 or c_h = 4 then
                s_sq1 <= s_sqm;
            end if;
            if c_h = 3 or c_h = 4 then
                s_sq2 <= s_sq1;
            end if;
            if c_h = 4 then
                s_rb <= s_sq1;
            end if;
            v_t := s_fy(15 downto 9);
            v_d := f_s(s_sq2) - f_s(s_sq1);
            case to_integer(c_h) is
                when 4      => s_ma <= v_d;                                s_mb <= s_wa;
                when 5      =>                                             s_mb <= not v_t;
                when 6      => s_ma <= not v_d;                            s_mb <= s_wc;
                when 7      =>                                             s_mb <= v_t;
                when 8      => s_ma <= signed(resize(v_t, C_PB + 1));      s_mb <= v_t;
                when others => s_ma <= signed(resize(not v_t, C_PB + 1));  s_mb <= not v_t;
            end case;
            s_mpl <= f_mul(s_ma, s_mb(2 downto 0));
            s_mph <= f_mul(s_ma, s_mb(6 downto 3));
            if c_h = 5 then
                s_sum <= signed(resize(s_rb & "10000000", C_PB + 10));
            elsif c_h = 6 or c_h = 8 then
                s_sum <= s_sum + resize(s_mp, C_PB + 10);
            end if;
            if c_h = 7 then
                s_sl <= resize(s_mp(C_PB + 7 downto 6), 11);
            elsif c_q8 = '1' then
                s_sl <= resize(s_mp(C_PB + 7 downto 6), 11) - s_sl;
            end if;
            if c_q9 = '1' then
                s_wc <= unsigned(s_mp(13 downto 7));
            end if;
            if c_qa = '1' then
                s_wa <= unsigned(s_mp(13 downto 7));
            end if;

            s_bwe <= '0';
            if c_h = 8 then
                s_bwa <= (not c_bk) & c_g;
                s_bwp <= c_run and not (c_g(6) and c_g(4));
            elsif c_q9 = '1' then
                s_bwd <= std_logic_vector(s_slc) & std_logic_vector(s_sum(C_PB + 7 downto 6));
                s_bwe <= s_bwp;
            elsif q(12) = '1' then
                s_bwa <= f_th(s_cw);
                s_bwd <= "0000" & std_logic_vector(x_r);
                s_bwe <= q_a;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The walk along the line. R = the map's columns on this line (8.2). Inside a cell the slope changes evenly:
    --   d_v += d_s;  d_s += 2 e(g), or e(g) + e(g + 1) where a cell ends;  e(g) = R(g+1) - 2 R(g) + R(g-1)
    -- d_v = 2 N^2 x (value - d_r0) at t13, exact.
    ---------------------------------------------------------------------------
    p_walk : process(clk)
        variable v_tk : std_logic;
    begin
        if rising_edge(clk) then
            d_g <= d_g(3 downto 1) & g_go;                -- d_g(1) = pixel 0 at t4
            v_tk := '0';
            if c_h = 8 and s_av(14) = '1' then
                v_tk := '1';
            end if;
            if g_go = '1' then
                d_rp <= (others => '0');
            elsif (d_g(1) = '1' or d_g(2) = '1' or v_tk = '1') and d_rp /= 79 then
                d_rp <= d_rp + 1;
            end if;
            if c_h = 1 or d_g(2) = '1' or d_g(3) = '1' or d_g(4) = '1' then     -- (at other times the RAM is read for pass B)
                d_rq <= unsigned(s_cbq(C_PB + 1 downto 0));
            end if;
            if d_g(3) = '1' then                          -- t6: column 0
                d_r0 <= d_rq;
            end if;
            if d_g(3) = '1' or d_g(4) = '1' or v_tk = '1' then
                d_rl <= d_rq;
                d_dn <= f_s(d_rq) - f_s(d_rl);
            end if;
            d_t1 <= d_g(4) or v_tk;
            d_t2 <= d_t1;
            if d_g(3) = '1' then
                d_dl <= (others => '0');
            elsif d_t1 = '1' then
                d_dl <= d_dn;
                d_en <= resize(d_dn, C_PB + 4) - resize(d_dl, C_PB + 4);
            end if;
            if d_t2 = '1' then
                d_es <= resize(d_ec, C_PB + 5) + resize(d_en, C_PB + 5);
            end if;
            if s_av(12) = '0' then
                d_ec <= (others => '0');
                d_s  <= (others => '0');
            elsif c_h = 6 then
                d_ec <= d_en;
                d_s  <= d_s + resize(d_es, C_PB + 10);
            else
                d_s  <= d_s + resize(d_ec & '0', C_PB + 10);
            end if;
            if s_av(13) = '0' then
                d_v <= (others => '0');
            else
                d_v <= d_v + resize(d_s, C_PB + 14);
            end if;
        end if;
    end process;

    -- the map's value at every pixel, 8.4 bits, as brightness (a program that multiplies it by something can fold the scale into that)
    p_dt : process(clk)
        variable v_p : signed(C_PB + 16 downto 0);
    begin
        if rising_edge(clk) then
            -- t14 .. t17: d_t = d_r0 + d_v / (2 N^2), two more bits below the point
            case s_vc is
                when "00"   => d_k <= to_unsigned(57, 9);                       -- 512 x 128 / (2 N^2)
                when "01"   => d_k <= to_unsigned(128, 9);
                when others => d_k <= to_unsigned(405, 9);
            end case;
            d_pa <= f_mul(d_v(C_PB + 13 downto 7), d_k(4 downto 0));
            d_pb <= f_mul(d_v(C_PB + 13 downto 7), d_k(8 downto 5));
            v_p  := resize(d_pa, C_PB + 17) + shift_left(resize(d_pb, C_PB + 17), 5);
            d_ps <= v_p(C_PB + 12 downto 7);
            d_ss <= d_ps + signed(resize(d_r0 & "00", C_PB + 6));
            if d_ss(C_PB + 5) = '1' then
                d_t <= (others => '0');
            elsif d_ss(C_PB + 4) = '1' then
                d_t <= (others => '1');
            else
                d_t <= unsigned(d_ss(C_PB + 3 downto 0));
            end if;
        end if;
    end process;

    -- the slope down, eased along the line from the middle of one column to the next
    p_dgy : process(clk)
        variable v_t : unsigned(12 downto 0);
        variable v_d : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            case s_vc is
                when "00"   => d_gl <= to_unsigned(18, 5);
                when "01"   => d_gl <= to_unsigned(10, 5);
                when others => d_gl <= to_unsigned(3, 5);
            end case;
            if c_h = 1 or d_g(2) = '1' or d_g(3) = '1' or d_g(4) = '1' then
                d_sc <= unsigned(s_cbq(15 downto 10));
            end if;
            if c_h = d_gl or d_g(4) = '1' then
                d_sg <= d_sc;
            end if;
            if d_sg(5) = '0' then
                v_t := "000" & d_sg(4 downto 0) & "00000";
            else
                v_t := (resize(d_sg(4 downto 3), 3) + 1) & d_sg(2 downto 0) & "0000000";
            end if;
            v_d := f_s(v_t) - f_s(d_gy);
            if s_av(9) = '0' then
                d_gy <= v_t;
            else
                d_gy <= unsigned(signed(d_gy) + resize(shift_right(v_d, 3), 13));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The copies. While four lines are drawn the row of blocks after them is worked out: sixteen copies a block (thirteen at SD), one a clock.
    -- e_ph 0 (first row only): R += start / 128, 128 times, from 0;  1: R += step a row / 2, twice;  2: place = R;  3: place += step a block, look.
    -- The steps have 12 bits below the point, the places 7: the other five decide how often a step is one more (e1_d, bits in reverse order).
    ---------------------------------------------------------------------------
    p_ctl : process(clk)
        variable v_l : unsigned(8 downto 0);
        variable v_r : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            if s_vc(1) = '1' then e_km <= to_unsigned(12, 4); else e_km <= to_unsigned(15, 4); end if;
            case e_ph is
                when "00"   => v_l := to_unsigned(127, 9);
                when "01"   => v_l := to_unsigned(1, 9);
                when "10"   => v_l := to_unsigned(0, 9);
                when others =>
                    case s_vc is
                        when "00"   => v_l := to_unsigned(479, 9);
                        when "01"   => v_l := to_unsigned(319, 9);
                        when others => v_l := to_unsigned(179, 9);
                    end case;
            end case;
            e_il <= '0';
            if e_i = v_l then e_il <= '1'; end if;

            if s_st = '0' then
                e1_run <= e_run;
                e1_ph  <= e_ph;
                e1_k   <= e_k;
                if e_ph = "01" then
                    v_r := s_ln(5 downto 2) & e_i(0);
                else
                    v_r := e_i(4 downto 0);
                end if;
                for i in 0 to 4 loop
                    e1_d(i) <= v_r(4 - i);
                end loop;
                if e_go = '1' then
                    e_go  <= '0';
                    e_run <= '1';
                    e_ph  <= '0' & not e_fst;
                    e_k   <= (others => '0');
                    e_i   <= (others => '0');
                elsif e_run = '1' then
                    if e_k = e_km then
                        e_k <= (others => '0');
                        if e_il = '1' then
                            e_i <= (others => '0');
                            if e_ph = "00" then e_ph <= "10"; else e_ph <= e_ph + 1; end if;
                            if e_ph = "11" then e_run <= '0'; end if;
                        else
                            e_i <= e_i + 1;
                        end if;
                    else
                        e_k <= e_k + 1;
                    end if;
                end if;
            end if;
            if s_fld = '1' then
                e_go  <= '1';
                e_fst <= '1';
                w_bk  <= '0';
                e_tb  <= not e_tb;
            elsif g_go = '1' and s_ln(1 downto 0) = 0 then
                e_go  <= '1';
                e_fst <= '0';
                w_bk  <= not w_bk;
            end if;
        end if;
    end process;

    e_sa <= "00" & (not e_ph(1) and not e_ph(0) and not (e_i(0) or e_i(1) or e_i(2) or e_i(3) or e_i(4) or e_i(5) or e_i(6))) & (e_ph(1) and e_ph(0)) & e_k;
    e_ta <= '0' & e_tb & e_k & not e_ph(0) & (e_ph(1) xor e_ph(0));

    p_rsu : process(clk)
    begin
        if rising_edge(clk) then
            if p_we = '1' then
                r_su(to_integer(p_wa)) <= std_logic_vector(p_u);
            end if;
            if s_st = '0' then
                s_suq <= r_su(to_integer(e_sa));
            end if;
        end if;
    end process;
    p_rsv : process(clk)
    begin
        if rising_edge(clk) then
            if p_we = '1' then
                r_sv(to_integer(p_wa)) <= std_logic_vector(p_v);
            end if;
            if s_st = '0' then
                s_svq <= r_sv(to_integer(e_sa));
            end if;
        end if;
    end process;
    p_rtu : process(clk)
    begin
        if rising_edge(clk) then
            if x_go = '1' and x_ta(10) = '1' and x_ta(2) = '0' then
                r_tu(to_integer('0' & not e_tb & x_ta(6 downto 3) & x_ta(1 downto 0))) <= std_logic_vector(c_a(15 downto 0));
            end if;
            if s_st = '0' then
                s_tuq <= r_tu(to_integer(e_ta));
            end if;
        end if;
    end process;
    p_rtv : process(clk)
    begin
        if rising_edge(clk) then
            if x_go = '1' and x_ta(10) = '1' and x_ta(2) = '1' then
                r_tv(to_integer('0' & not e_tb & x_ta(6 downto 3) & x_ta(1 downto 0))) <= std_logic_vector(c_a(15 downto 0));
            end if;
            if s_st = '0' then
                s_tvq <= r_tv(to_integer(e_ta));
            end if;
        end if;
    end process;

    p_plc : process(clk)
        variable v_a, v_b : unsigned(20 downto 0);
        variable v_r : unsigned(5 downto 0);
        variable v_c : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            v_a := (unsigned(s_suq) & e1_d) + ((20 downto 14 => s_tuq(13)) & unsigned(s_tuq(13 downto 0)));
            v_b := (unsigned(s_svq) & e1_d) + ((20 downto 14 => s_tvq(13)) & unsigned(s_tvq(13 downto 0)));
            v_c := c_g;
            case c_h(1 downto 0) is
                when "00"   => v_r := s_va;
                when "01"   => v_r := s_vb;
                when "10"   => v_r := s_vd;
                when others => v_r := s_mvr;    v_c := s_cb0(6 downto 1) & '0';
            end case;
            if s_st = '1' then
                p_u  <= "00" & v_c & "0000000";
                p_v  <= "000" & v_r & "0000000";
                p_we <= '0';
                p_ev <= '0';
            else
                p_u  <= v_a(20 downto 5);
                p_v  <= v_b(20 downto 5);
                p_we <= e1_run;
                p_ev <= e1_run and e1_ph(1) and e1_ph(0);
            end if;
            p_wa <= e1_ph(1) & e1_k;
            p_lz <= (unsigned(s_tuq(15 downto 14)) + ('0' & s_tuq(13))) & (unsigned(s_tvq(15 downto 14)) + ('0' & s_tvq(13)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- v0 .. v8: inside the copy, on its frame or beside it; the height between the four cells round the place, and the slopes.
    -- Even and odd banks keep their places: the weights and the signs turn round instead. On the frame the four cells are made up: a step
    -- from 0 to 255 across the cell, so its line comes out like any other.
    ---------------------------------------------------------------------------
    p_ev1 : process(clk)
        variable v_i, v_j : unsigned(8 downto 0);
        variable v_ue, v_uo, v_ve, v_vo, v_fr, v_mr, v_dk, v_in : std_logic;
        variable v_l : unsigned(1 downto 0);
        variable v_v : signed(15 downto 0);
        variable v_t : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            -- v1
            v_i  := p_u(15 downto 7);
            v_j  := p_v(15 downto 7);
            v_ue := '0'; v_uo := '0'; v_ve := '0'; v_vo := '0';
            if v_i = 511 or v_i = 79 then
                v_ue := '1';
            elsif v_i(8 downto 7) = 0 and not (v_i(6) = '1' and v_i(5 downto 4) /= 0) then
                v_uo := '1';
            end if;
            if v_j = 511 or v_j = 44 then
                v_ve := '1';
            elsif v_j(8 downto 6) = 0 and not (v_j(5) = '1' and (v_j(4) = '1' or v_j(3 downto 2) = 3)) then
                v_vo := '1';
            end if;
            v_fr := ((v_ue and (v_vo or v_ve)) or (v_ve and v_uo)) and not s_sw(1);
            v1_f <= v_fr;
            v1_h <= v_ve;
            v1_b <= p_v(7) & p_u(7);
            v1_wu <= p_u(6 downto 2) xor (4 downto 0 => p_u(7));
            v1_wv <= p_v(6 downto 2) xor (4 downto 0 => p_v(7));
            -- the ring for the rest: a place at all, inside, between two lamps, copy, size, how the signs turn
            if v_ve = '1' then v_l := p_u(6 downto 5); else v_l := p_v(6 downto 5); end if;
            v_dk := v_fr and not (v_l(1) xor v_l(0));
            v_mr := s_mir and (p_wa(0) xor s_mio);
            v_in := (v_uo and v_vo) or v_fr;
            if p_wa(3 downto 0) > s_ls then v_in := '0'; end if;
            r_sb  <= r_sb(98 downto 0) & p_ev & v_in & v_dk & std_logic_vector(p_lz) & (p_u(7) xor v_mr) & p_v(7);
            -- v2
            v2_wu <= v1_wu;
            v2_wv <= v1_wv;
            if v1_f = '1' then
                v2_00 <= (others => '0');
                v2_01 <= (others => not v1_h);
                v2_10 <= (others => v1_h);
                v2_11 <= (others => '1');
            else
                v2_00 <= unsigned(m_q0);
                v2_01 <= unsigned(m_q1);
                v2_10 <= unsigned(m_q2);
                v2_11 <= unsigned(m_q3);
            end if;
            -- v3
            v3_d  <= f_s(v2_01) - f_s(v2_00);
            v3_e  <= f_s(v2_11) - f_s(v2_10);
            v3_a  <= v2_00;
            v3_b  <= v2_10;
            v3_wu <= v2_wu;
            v3_wv <= v2_wv;
            -- v4
            v4_p  <= f_mul(v3_d, v3_wu);
            v4_q  <= f_mul(v3_e, v3_wu);
            v4_a  <= v3_a;
            v4_b  <= v3_b;
            v4_wv <= v3_wv;
            if v3_wv(4) = '1' then v4_gx <= v3_e; else v4_gx <= v3_d; end if;       -- the slope across, on the nearer row
            -- v5
            v_t   := f_s(v4_a & "00000") + v4_p;
            v5_t  <= unsigned(v_t(12 downto 0));
            v_t   := f_s(v4_b & "00000") + v4_q;
            v5_s  <= unsigned(v_t(12 downto 0));
            v5_wv <= v4_wv;
            v5_x  <= unsigned(v4_gx(7 downto 0)) xor (7 downto 0 => v4_gx(8));
            v_gx(5) <= v4_gx(8);
            -- v6
            v6_d  <= f_s(v5_s) - f_s(v5_t);
            v6_t  <= v5_t;
            v6_wv <= v5_wv;
            v6_xn <= f_n1(v5_x & x"00");
            -- v7
            v7_p  <= f_mul(v6_d(13 downto 4), v6_wv);
            v7_t  <= v6_t;
            v7_y  <= unsigned(v6_d(12 downto 3)) xor (9 downto 0 => v6_d(13));
            v_gy(7) <= v6_d(13);
            v7_lx <= f_n2(v6_xn)(7 downto 1);
            -- v8: the height, 8.6; 128 is the line
            v_v   := resize(f_s(v7_t & '0'), 16) + resize(v7_p, 16);
            v8_m  <= unsigned(v_v(12 downto 2)) xor (10 downto 0 => not v_v(13));
            v_dv(8) <= v_v(13);
            v8_yn <= f_n1(v7_y & "000000");
            v8_lx <= v7_lx;
            v_gx(12 downto 6) <= v_gx(11 downto 5);
            v_gy(12 downto 8) <= v_gy(11 downto 7);
            v_dv(14 downto 9) <= v_dv(13 downto 8);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- v9 .. vf: logarithms in eighths of an octave. |slope| and its direction out of the difference between the two slopes, then
    -- distance in quarter pixels = height / slope x cell / size of the copy. Directions: 32 to half a turn.
    ---------------------------------------------------------------------------
    p_ev2 : process(clk)
        variable v_q : unsigned(3 downto 0);
        variable v_o : signed(8 downto 0);
        variable v_x, v_y : std_logic;
        variable v_c : unsigned(5 downto 0);
        variable v_z : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            v9_dn <= f_n1(v8_m & "00000");
            v9_ly <= f_n2(v8_yn)(7 downto 1);
            v9_lx <= v8_lx;
            -- va
            va_ld <= f_n2(v9_dn)(7 downto 1);
            va_dl <= f_s(v9_ly) - f_s(v9_lx);
            va_lx <= v9_lx;
            va_ly <= v9_ly;
            -- vb
            vb_ld <= va_ld;
            vb_n  <= va_dl(7);
            if va_dl(7) = '1' then vb_m <= va_lx; else vb_m <= va_ly; end if;
            if va_dl(6) = va_dl(7) then
                vb_a <= unsigned(va_dl(5 downto 0)) xor (5 downto 0 => va_dl(7));
            else
                vb_a <= (others => '1');
            end if;
            -- vc
            vc_ld <= vb_ld;
            case to_integer(vb_a) is
                when 0 | 1   => v_o := to_signed(4 - 45, 9);
                when 2 | 3   => v_o := to_signed(3 - 45, 9);
                when 4 to 7  => v_o := to_signed(2 - 45, 9);
                when 8 to 13 => v_o := to_signed(1 - 45, 9);
                when others  => v_o := to_signed(0 - 45, 9);
            end case;
            vc_g <= resize(f_s(vb_m), 9) + v_o;
            case to_integer(vb_a) is
                when 0 | 1    => v_q := to_unsigned(0, 4);
                when 2 | 3    => v_q := to_unsigned(1, 4);
                when 4 | 5    => v_q := to_unsigned(2, 4);
                when 6 to 8   => v_q := to_unsigned(3, 4);
                when 9 to 11  => v_q := to_unsigned(4, 4);
                when 12 to 15 => v_q := to_unsigned(5, 4);
                when 16 to 22 => v_q := to_unsigned(6, 4);
                when 23 to 34 => v_q := to_unsigned(7, 4);
                when others   => v_q := to_unsigned(8, 4);
            end case;
            if vb_n = '1' then vc_q <= 8 - resize(v_q, 5); else vc_q <= 8 + resize(v_q, 5); end if;
            -- vd
            vd_ld <= vc_ld;
            vd_r  <= resize(vc_g, 10) + signed(resize(unsigned(s_sbq(5 downto 2)) & '0', 10));
            v_o   := to_signed(36, 9) - vc_g;
            if vc_g(8) = '0' and unsigned(vc_g(7 downto 0)) > 35 then
                vd_f <= (others => '0');
            elsif vc_g(8) = '1' or unsigned(vc_g(7 downto 0)) < 5 then
                vd_f <= (others => '1');
            else
                vd_f <= unsigned(v_o(4 downto 0));
            end if;
            case s_vc is
                when "00"   => v_z := to_unsigned(62, 7);
                when "01"   => v_z := to_unsigned(57, 7);
                when others => v_z := to_unsigned(51, 7);
            end case;
            vd_z  <= v_z - resize(unsigned(s_sbq(5 downto 2)) & '0', 7);
            v_x := v_gx(12) xor s_sbq(1);
            v_y := v_gy(12) xor s_sbq(0);
            if v_x = v_y then vd_a(4 downto 0) <= vc_q; else vd_a(4 downto 0) <= 0 - vc_q; end if;
            if vc_q = 0 then vd_a(5) <= v_x; else vd_a(5) <= v_y; end if;
            vd_sl <= s_sbq(8);
            vd_in <= s_sbq(7);
            vd_dk <= s_sbq(6);
            if s_fld = '1' or (g_go = '1' and s_ln(1 downto 0) = 0) then            -- the copies come in their order
                vd_k <= e_km;
            elsif s_sbq(8) = '1' then
                if vd_k = e_km then vd_k <= (others => '0'); else vd_k <= vd_k + 1; end if;
            end if;
            -- ve
            ve_c  <= resize(f_s(vd_ld), 10) - vd_r;
            if s_sw(3) = '1' then ve_a <= vd_a - vd_k(3 downto 1); else ve_a <= vd_a; end if;
            ve_f  <= vd_f;
            ve_z  <= vd_z;
            ve_k  <= vd_k;
            ve_sl <= vd_sl;
            ve_in <= vd_in;
            ve_dk <= vd_dk;
            -- vf
            if ve_in = '0' or (ve_c(9) = '0' and ve_c(8 downto 6) /= 0) then
                v_c := (others => '1');
            elsif ve_c < signed(resize(ve_f & '0', 10)) then
                v_c := ve_f & '0';
            else
                v_c := unsigned(ve_c(5 downto 0));
            end if;
            if ve_dk = '1' and v_c(5) = '0' then
                v_c := to_unsigned(34, 6);
            end if;
            vf_c  <= v_c;
            vf_z  <= ve_z;
            vf_a  <= (ve_a(5) xor v_dv(14) xor '1') & ve_a(4 downto 0);
            vf_k  <= ve_k;
            vf_sl <= ve_sl;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The nearest line of all copies wins the block. Its word: copy, side, distance in quarter pixels, direction
    ---------------------------------------------------------------------------
    p_win : process(clk)
        variable v_k : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            v_k := ('0' & vf_k) + ('0' & s_wr);
            if s_vc(1) = '1' and v_k > 12 then v_k := v_k + 3; end if;              -- 13 of them at SD
            if vf_sl = '1' and (vf_k = 0 or vf_c < n_c) then
                n_c <= vf_c;
                n_a <= vf_a;
                n_k <= v_k(3 downto 0);
            end if;
            n_we <= '0';
            if vf_sl = '1' and vf_k = e_km then n_we <= '1'; end if;
            if s_fld = '1' or (g_go = '1' and s_ln(1 downto 0) = 0) then
                w_i <= (others => '0');
            elsif n_we = '1' then
                w_i <= w_i + 1;
            end if;
        end if;
    end process;

    p_alog : process(n_c, n_a, n_k)
        type t_al is array (0 to 63) of std_logic_vector(5 downto 0);
        constant C_AL : t_al := (
            "000001", "000001", "000001", "000001", "000001", "000010", "000010", "000010", "000010", "000010", "000010", "000011", "000011", "000011", "000011", "000100",
            "000100", "000100", "000101", "000101", "000110", "000110", "000111", "000111", "001000", "001001", "001010", "001010", "001011", "001100", "001101", "001111",
            "010000", "010001", "010011", "010101", "010111", "011001", "011011", "011101", "100000", "100011", "100110", "101001", "101101", "110001", "110110", "111011",
            others => "111111");
    begin
        w_wd <= std_logic_vector(n_k) & n_a(5) & C_AL(to_integer(n_c)) & std_logic_vector(n_a(4 downto 0));
    end process;

    p_rwd : process(clk)
    begin
        if rising_edge(clk) then
            if n_we = '1' then
                r_wd(to_integer(w_bk & w_i)) <= w_wd;
            end if;
            s_wdq <= r_wd(to_integer((not w_bk) & x_a18(10 downto 2)));
        end if;
    end process;

    s_sbq <= r_sb(107 downto 99);

    ---------------------------------------------------------------------------
    -- The light of all copies together: in every cell of the map (24 pixels at 1080 lines) two blocks of each row of blocks add up what every
    -- copy gives them, its glow at that distance x its colour. The colours are taken from the copies' table as the processor writes it (the
    -- light 4 to 5 pixels beside a line) and go round in a ring of flip-flops, in step with the copies.
    ---------------------------------------------------------------------------
    p_hzr : process(clk)
        variable v_e  : std_logic_vector(14 downto 0);
        variable v_lv : unsigned(3 downto 0);
        variable v_sh : std_logic;
    begin
        if rising_edge(clk) then
            case s_vc is
                when "00"   => v_lv := to_unsigned(7, 4);
                when "01"   => v_lv := to_unsigned(5, 4);
                when others => v_lv := to_unsigned(4, 4);
            end case;
            if e_run = '1' and e_ph = "11" then
                hz_bz <= (others => '1');
            elsif hz_bz /= 0 then
                hz_bz <= hz_bz - 1;
            end if;
            v_sh := hb_s;
            if hz_bz = 0 and (hz_pd = '1' or hz_rp /= s_wr) then
                v_sh := '1';
            end if;
            if v_sh = '1' then
                v_e := r_hzr(0);
                if hz_pd = '1' and hz_rp = hz_ps then
                    hz_pd <= '0';
                    if hz_pp = '0' then
                        v_e(14 downto 5) := x_ty(6 downto 2) & hz_pc;
                    else
                        v_e(4 downto 0) := hz_pc;
                    end if;
                end if;
                for i in 0 to 14 loop
                    r_hzr(i) <= r_hzr(i + 1);
                end loop;
                r_hzr(15) <= v_e;
                if s_vc(1) = '1' then
                    r_hzr(12) <= v_e;
                end if;
                if hz_rp = e_km then hz_rp <= (others => '0'); else hz_rp <= hz_rp + 1; end if;
            end if;
            if x_go = '1' and x_ta(10 downto 9) = 0 and x_ta(4 downto 1) = v_lv then
                hz_pd <= '1';
                hz_pp <= x_ta(0);
                hz_ps <= x_ta(8 downto 5);
                hz_pc <= std_logic_vector(c_a(13 downto 9));
            end if;
        end if;
    end process;

    p_hzs : process(clk)
        variable v_1, v_2 : std_logic;
        variable v_g  : unsigned(4 downto 0);
        variable v_n  : unsigned(5 downto 0);
        variable v_y  : std_logic_vector(5 downto 0);
        variable v_u, v_v : std_logic_vector(4 downto 0);
    begin
        if rising_edge(clk) then
            -- which blocks: begin 4 and 16 pixels into the cell (720p: 4 and 8; SD: the first two)
            v_1 := '0'; v_2 := '0';
            case s_vc is
                when "00"   => v_n := to_unsigned(24, 6);
                    if hz_ph(4 downto 2) = 1 then v_1 := '1'; end if;
                    if hz_ph(4 downto 2) = 4 then v_2 := '1'; end if;
                when "01"   => v_n := to_unsigned(16, 6);
                    if hz_ph(4 downto 2) = 1 then v_1 := '1'; end if;
                    if hz_ph(4 downto 2) = 2 then v_2 := '1'; end if;
                when others => v_n := to_unsigned(9, 6);
                    if hz_ph(4 downto 2) = 0 then v_1 := '1'; end if;
                    if hz_ph(4 downto 2) = 1 then v_2 := '1'; end if;
            end case;
            ha_s <= vf_sl;
            ha_v <= vf_sl and (v_1 or v_2);
            ha_l <= '0';
            ha_t <= signed(vf_z - vf_c);
            if vf_sl = '1' and vf_k = e_km then
                if v_2 = '1' then                                 -- the last copy's place is used to take the sum away
                    ha_v  <= '0';
                    ha_l  <= '1';
                    hz_ta <= hz_cl;
                end if;
                if ('0' & hz_ph) + 4 >= v_n then
                    hz_ph <= resize(('0' & hz_ph) + 4 - v_n, 5);
                    hz_cl <= hz_cl + 1;
                else
                    hz_ph <= hz_ph + 4;
                end if;
            end if;
            if s_fld = '1' or (g_go = '1' and s_ln(1 downto 0) = 0) then
                hz_ph <= (others => '0');
                hz_cl <= (others => '0');
            end if;
            -- the glow: 15 at the line, 3/8 less for every eighth of an octave from 1.7 pixels on
            hb_s <= ha_s; hb_v <= ha_v; hb_l <= ha_l;
            v_g  := resize(unsigned(ha_t(5 downto 2)), 5) + unsigned(ha_t(5 downto 3));
            if ha_t(6) = '1' then
                hb_g <= (others => '0');
            elsif v_g(4) = '1' then
                hb_g <= (others => '1');
            else
                hb_g <= v_g(3 downto 0);
            end if;
            -- x colour
            hc_v  <= hb_v; hc_l <= hb_l;
            hc_y  <= f_mul(f_s(unsigned(r_hzr(0)(14 downto 10))), hb_g);
            hc_u  <= f_mul(signed(r_hzr(0)(9 downto 5)), hb_g);
            hc_v2 <= f_mul(signed(r_hzr(0)(4 downto 0)), hb_g);
            -- sum, with half a step to begin with
            if hc_l = '1' then
                if hd_y(12 downto 11) /= 0 then v_y := (others => '1'); else v_y := std_logic_vector(hd_y(10 downto 5)); end if;
                if hd_u(13 downto 10) = 0 or hd_u(13 downto 10) = 15 then
                    v_u := std_logic_vector(hd_u(10 downto 6));
                else
                    v_u := hd_u(13) & (3 downto 0 => not hd_u(13));
                end if;
                if hd_v(13 downto 10) = 0 or hd_v(13 downto 10) = 15 then
                    v_v := std_logic_vector(hd_v(10 downto 6));
                else
                    v_v := hd_v(13) & (3 downto 0 => not hd_v(13));
                end if;
                hz_tw <= v_y & v_u & v_v;
                hd_y  <= to_unsigned(16, 13);
                hd_u  <= to_signed(32, 14);
                hd_v  <= to_signed(32, 14);
            elsif hc_v = '1' then
                hd_y  <= hd_y + unsigned(resize(hc_y, 13));
                hd_u  <= hd_u + resize(hc_u, 14);
                hd_v  <= hd_v + resize(hc_v2, 14);
            end if;
            if hc_l = '1' then
                hz_tp <= '1';
            elsif hz_q(0) = '0' and hz_q(5) = '0' and hz_q(6) = '0' then
                hz_tp <= '0';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- On the screen: once a line every column of the map goes a quarter of the way to its new sum, every pixel an eighth of the way to its column.
    -- hz_q: 0 .. 2 read sum and state, 5 and 6 write the state back; a new sum is written when nothing else goes on.
    ---------------------------------------------------------------------------
    hz_ok <= not (hz_c(6) and (hz_c(5) or hz_c(4)));
    hz_ra <= '0' & hz_c when hz_q(0) = '1' else '1' & hz_c when hz_q(1) = '1' else f_th(hz_c);
    hz_wa <= '1' & hz_c when hz_q(5) = '1' else f_th(hz_c) when hz_q(6) = '1' else '0' & hz_ta;
    hz_wd <= std_logic_vector(hz_y) & std_logic_vector(hz_u(8 downto 3)) when hz_q(5) = '1' else
             std_logic_vector(hz_u(2 downto 0)) & std_logic_vector(hz_v) & "0000" when hz_q(6) = '1' else hz_tw;
    hz_we <= hz_ok when hz_q(5) = '1' or hz_q(6) = '1' else hz_tp and not hz_q(0);

    p_rhz : process(clk)
    begin
        if rising_edge(clk) then
            if hz_we = '1' then
                r_hz(to_integer(hz_wa)) <= hz_wd;
            end if;
            s_hzq <= r_hz(to_integer(hz_ra));
        end if;
    end process;

    p_hzd : process(clk)
        variable v_hs : unsigned(4 downto 0);
        variable v_tk : std_logic;
        variable v_y, v_n : signed(10 downto 0);
        variable v_u, v_v, v_m : signed(9 downto 0);
        variable v_d  : signed(12 downto 0);
        variable v_t  : signed(8 downto 0);
    begin
        if rising_edge(clk) then
            if s_vc(1) = '1' then v_hs := to_unsigned(1, 5); else v_hs := to_unsigned(10, 5); end if;
            v_tk := '0';
            if c_h = v_hs then v_tk := '1'; end if;
            hz_q <= hz_q(5 downto 0) & v_tk;
            if hz_q(6) = '1' then hz_c <= hz_c + 1; end if;
            if s_av(5) = '1' and s_av(6) = '0' then               -- a line begins
                hz_q <= (others => '0');
                hz_c <= (others => s_vc(1));                      -- (SD: the first one comes a cell too early)
            end if;
            if hz_q(1) = '1' then hz_t  <= s_hzq; end if;
            if hz_q(2) = '1' then hz_h  <= s_hzq; end if;
            if hz_q(3) = '1' then hz_h2 <= s_hzq(15 downto 4); end if;
            if hz_q(4) = '1' and hz_ok = '1' then
                v_y := f_s(unsigned(hz_h(15 downto 6)));
                v_n := f_s(unsigned(hz_t(15 downto 10)) & "0000") - v_y;
                hz_y <= unsigned(resize(v_y + shift_right(v_n, 2), 10));
                v_u := resize(signed(std_logic_vector'(hz_h(5 downto 0) & hz_h2(11 downto 9))), 10);
                v_m := resize(signed(std_logic_vector'(hz_t(9 downto 5) & "0000")), 10) - v_u;
                hz_u <= resize(v_u + shift_right(v_m, 2), 9);
                v_v := resize(signed(hz_h2(8 downto 0)), 10);
                v_m := resize(signed(std_logic_vector'(hz_t(4 downto 0) & "0000")), 10) - v_v;
                hz_v <= resize(v_v + shift_right(v_m, 2), 9);
            end if;
            -- along the line: light at t25; Cb and Cr in turn at t26
            v_d := f_s(hz_y & "00") - f_s(hz_py);
            if p_av(24) = '0' then
                hz_py <= hz_y & "00";
            elsif s_vc(1) = '1' then
                hz_py <= unsigned(resize(f_s(hz_py) + shift_right(v_d, 2), 12));
            else
                hz_py <= unsigned(resize(f_s(hz_py) + shift_right(v_d, 3), 12));
            end if;
            if x24_p = '0' then v_t := hz_v; else v_t := hz_u; end if;
            v_m := resize(v_t, 10) - resize(hz_pb, 10);
            if p_av(25) = '0' then
                hz_pa <= v_t;
            elsif s_vc(1) = '1' then
                hz_pa <= resize(resize(hz_pb, 10) + shift_right(v_m, 1), 9);
            else
                hz_pa <= resize(resize(hz_pb, 10) + shift_right(v_m, 2), 9);
            end if;
            hz_pb <= hz_pa;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- t18 .. t25: the block's line at the pixel: distance + (dx, dy) . direction, in 1/16 pixel, then one of 16 distances
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        type t_sn is array (0 to 31) of natural range 0 to 8;
        constant C_COS : t_sn := (8, 8, 8, 8, 7, 7, 7, 6, 6, 5, 4, 4, 3, 2, 2, 1, 0, 1, 2, 2, 3, 4, 4, 5, 6, 6, 7, 7, 7, 8, 8, 8);
        constant C_SIN : t_sn := (0, 1, 2, 2, 3, 4, 4, 5, 6, 6, 7, 7, 7, 8, 8, 8, 8, 8, 8, 8, 7, 7, 7, 6, 6, 5, 4, 4, 3, 2, 2, 1);
        variable v_n : unsigned(1 downto 0);
        variable v_x : signed(6 downto 0);
        variable v_y : signed(7 downto 0);
        variable v_a : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            if g_go = '1' then
                x_ny <= s_ln(1 downto 0);
            end if;
            x_a18 <= s_x - 12;
            -- t20
            x20_k <= unsigned(s_wdq(15 downto 12));
            x20_d <= unsigned(s_wdq(11 downto 5)) xor ('0' & (5 downto 0 => s_wdq(11)));
            x20_c <= to_unsigned(C_COS(to_integer(unsigned(s_wdq(4 downto 0)))), 4);
            x20_n <= '0';
            if unsigned(s_wdq(4 downto 0)) > 16 then x20_n <= '1'; end if;
            x20_s <= to_unsigned(C_SIN(to_integer(unsigned(s_wdq(4 downto 0)))), 4);
            -- t21
            v_n := s_x(1 downto 0) + 1;
            if v_n(1) = v_n(0) then
                v_x := signed(resize(x20_c, 7)) + shift_left(signed(resize(x20_c, 7)), 1);
            else
                v_x := signed(resize(x20_c, 7));
            end if;
            x21_x <= v_x xor (6 downto 0 => x20_n xor not v_n(1));
            if x_ny(1) = x_ny(0) then
                v_y := signed(resize(x20_s, 8)) + shift_left(signed(resize(x20_s, 8)), 1);
            else
                v_y := signed(resize(x20_s, 8));
            end if;
            if s_il = '1' then v_y := shift_left(v_y, 1); end if;
            x21_y <= v_y xor (7 downto 0 => not x_ny(1));
            x21_d <= x20_d;
            x21_k <= x20_k;
            -- t22
            x22_s <= resize(signed(x21_d) & "00", 11) + resize(x21_x, 11);
            x22_y <= x21_y;
            x22_k <= x21_k;
            -- t23
            x23_s <= x22_s + resize(x22_y, 11);
            x23_k <= x22_k;
            -- t24: half pixels up to 4, whole ones up to 8, then 8, 10, 12 .. 16, more
            v_a := unsigned(x23_s(9 downto 0)) xor (9 downto 0 => x23_s(10));
            if v_a(9 downto 8) /= 0 then
                x24_l <= "1111";
            elsif v_a(7) = '1' then
                if v_a(6) = '1' then x24_l <= "1110"; else x24_l <= "110" & v_a(5); end if;
            elsif v_a(6) = '1' then
                x24_l <= "10" & v_a(5 downto 4);
            else
                x24_l <= '0' & v_a(5 downto 3);
            end if;
            x24_k <= x23_k;
            x24_p <= s_x(0);                                                        -- odd pixel: Cr, even: Cb
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The front: height lines of the smooth map. t18 .. t20 how far the height is from the nearest of n lines, t22 its logarithm;
    -- h: |slope| from the two slopes, which come in turn; t24 the distance, 16 steps to an octave from a quarter pixel (of 1080 lines) on
    ---------------------------------------------------------------------------
    p_fro : process(clk)
        variable v_a, v_b : unsigned(11 downto 0);
        variable v_o : unsigned(3 downto 0);
        variable v_c : unsigned(7 downto 0);
        variable v_f : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            v_a := (others => '0'); v_b := (others => '0');
            if s_n(0) = '1' then v_a := d_t; end if;
            if s_n(1) = '1' then v_b := d_t(10 downto 0) & '0'; end if;
            f18_a <= v_a + v_b;
            f18_v <= d_t(9 downto 0);
            v_b := (others => '0');
            if s_n(2) = '1' then v_b := f18_v & "00"; end if;
            f19_w <= f18_a + v_b;
            f20_m <= f19_w(10 downto 0) xor (10 downto 0 => not f19_w(11));
            f21_n <= f_n1(f20_m & "00000");
            f22_l <= f_n2(f21_n);
            f23_c <= resize(f_s(f22_l), 10) + h_o;
            -- a nearly flat place (less than 6 of the map's 256 steps a cell): its line would wander with the camera's noise. The flatter
            -- it is, the farther away its line is taken to be: first the core goes, then the glow
            case to_integer(s_n) is
                when 0 | 1  => h_t <= to_unsigned(80, 7);
                when 2      => h_t <= to_unsigned(96, 7);
                when 3      => h_t <= to_unsigned(105, 7);
                when 4      => h_t <= to_unsigned(112, 7);
                when others => h_t <= to_unsigned(117, 7);
            end case;
            v_f := h_o + signed(resize(h_t, 10));
            if v_f(9) = '1' then
                h_f <= (others => '0');
            elsif v_f(8 downto 6) /= 0 then
                h_f <= (others => '1');
            else
                h_f <= unsigned(v_f(5 downto 0)) & '0';
            end if;
            if f23_c < signed(resize(h_f, 10)) then
                f24_c <= h_f;
            elsif f23_c(8 downto 7) /= 0 then
                f24_c <= (others => '1');
            else
                f24_c <= unsigned(f23_c(6 downto 0));
            end if;
            -- the shadow the front throws on what is behind it, in eighths
            if f24_c(6 downto 2) < 19 then
                t25_s <= "001";
            elsif f24_c(6 downto 2) > 23 then
                t25_s <= "111";
            else
                t25_s <= resize(f24_c(6 downto 2) - 17, 3);
            end if;

            -- |slope|
            if s_x(0) = '1' then
                h_m <= "00" & d_gy(12 downto 2);
            else
                h_m <= unsigned(d_s(16 downto 4)) xor (12 downto 0 => d_s(17));
            end if;
            h_p <= h_p(1 downto 0) & s_x(0);
            h_n <= f_n1(h_m & "000");
            h_l <= f_n2(h_n);
            v_c := to_unsigned(13, 8);
            if h_p(2) = '1' then
                case s_vc is
                    when "00"   => v_c := to_unsigned(22, 8);
                    when "01"   => v_c := to_unsigned(13, 8);
                    when others => v_c := to_unsigned(0, 8);
                end case;
            end if;
            h_a <= h_l + v_c;
            h_b <= h_a;
            h_c <= h_b;
            h_d <= f_s(h_a) - f_s(h_b);
            if h_d(8) = '1' then h_x <= h_c; else h_x <= h_b; end if;
            if h_d(7 downto 6) = (h_d(8) & h_d(8)) then
                h_e <= unsigned(h_d(5 downto 0)) xor (5 downto 0 => h_d(8));
            else
                h_e <= (others => '1');
            end if;
            case to_integer(h_e(5 downto 2)) is
                when 0      => v_o := to_unsigned(7, 4);
                when 1      => v_o := to_unsigned(5, 4);
                when 2      => v_o := to_unsigned(4, 4);
                when 3      => v_o := to_unsigned(3, 4);
                when 4 | 5  => v_o := to_unsigned(2, 4);
                when 6 to 8 => v_o := to_unsigned(1, 4);
                when others => v_o := to_unsigned(0, 4);
            end case;
            h_g <= resize(h_x, 9) + v_o;
            h_o <= signed(resize(s_ofs, 10)) - signed(resize(h_g, 10));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Light and colour of the two, out of tables (t25), and the live picture
    ---------------------------------------------------------------------------
    x_go <= x_pn and (x_ta(0) xor x24_p);                       -- the processor writes while the other half is read

    p_rdc : process(clk)
    begin
        if rising_edge(clk) then
            if x_go = '1' and x_ta(10 downto 9) = "00" then
                r_dc(to_integer(x_ta(8 downto 0))) <= x_ty & std_logic_vector(c_a(15 downto 8));
            end if;
            s_dcq <= r_dc(to_integer(x24_k & x24_l & x24_p));
        end if;
    end process;
    p_rft : process(clk)
    begin
        if rising_edge(clk) then
            if x_go = '1' and x_ta(10 downto 9) = "01" then
                r_ft(to_integer(x_ta(7 downto 0))) <= x_ty & std_logic_vector(c_a(15 downto 8));
            end if;
            s_ftq <= r_ft(to_integer(f24_c & x24_p));
        end if;
    end process;

    p_mix : process(clk)
        variable v_c : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            t26_y  <= unsigned(s_ftq(15 downto 8));
            t26_c  <= signed(s_ftq(7 downto 0));
            t26_py <= f_mul(f_s(unsigned(s_dcq(15 downto 8))), t25_s);
            t26_pc <= f_mul(signed(s_dcq(7 downto 0)), t25_s);
            t27_y  <= resize(t26_y, 10) + unsigned(t26_py(10 downto 3)) + l_y;
            t27_c  <= resize(t26_c, 10) + resize(t26_pc(10 downto 3), 10) + resize(hz_pa(8 downto 2), 10) + resize(l_c, 10);
            if t27_y(9 downto 8) /= 0 then
                s_ey <= (others => '1');
            else
                s_ey <= t27_y(7 downto 0) & "00";
            end if;
            if t27_c(9) = '0' and (t27_c(8 downto 7) /= 0 or t27_c(6 downto 4) = 7) then       -- within 448 of neutral
                v_c := to_signed(448, 10);
            elsif t27_c(9) = '1' and (t27_c(8 downto 7) /= 3 or t27_c(6 downto 4) = 0) then
                v_c := to_signed(-448, 10);
            else
                v_c := t27_c(7 downto 0) & "00";
            end if;
            if x24_p = '1' then s_eu <= v_c; else s_ev <= v_c; end if;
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
            if p_av(C_E) = '1' then                                           -- (outside the line the last pixel stays)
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
            if p_av(C_E + 2) = '0' then                                       -- the first pixel is its own neighbour on the left, as the last is on the right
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
