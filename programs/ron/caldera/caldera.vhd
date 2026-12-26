-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Caldera
-- Author:              czartroniks
--
-- The picture as heat under a crust of black rock. Where the picture is hot the plates part, melt shows between them and
-- its glow falls on their edges; where it is cold there are hairlines, or nothing. No picture pixel goes any further than
-- the cells it is boiled down to (8 pixels wide, 8 lines high).
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end)
--   p_in      input latch, field start s_fld, counters, the line's place in its cell row
--   p_osc     the built-in picture for S11 = Osc (lit globes), and the program's own scene for K6 = 0 (currents and vents)
--   p_src     cells -> two one-pole steps down, two across -> levels -> flip -> camera strength (one multiplier)
--   p_srv     counts the cells beyond a line, for the automatic levels
--   p_cpu     a tiny processor for everything that happens once a field: levels, smoothing, plate size, drift, moon, colours.
--             Its program is in this file, in the lines that start with "--|": they are the source of the table r_pm below them
--   p_crd     where the crust, the melt and the stone are read, across and down
--   p_tile    the melt tile, read smoothly eight times a cell: wander, warp, skin, and the noise of the own scene
--   p_plate   the plates: nearest and second nearest point, how far to the crack between them, on every eighth pixel, two sizes
--   p_heat    the picture's cells, the memory of their heat, and how far the cracks stand open there
--   p_stone   the light on the stone tile
--   p_pix     melt or rock, its temperature or its shade, the palette
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.
--
--   t4  s4_y            t5  s5_l; s_x = the pixel's number (runs on after the line, stops at 2047)
--   t78 (C_T)           a_ac  the way to the cracks, stepped from node to node
--   t79                 which plate, how far; h_ac.. = heat and openings, stepped from cell to cell
--   t80, t81            less the opening; the nearer of the two cracks. Under 0 = melt
--   t83 .. t85          glow, edge and depth at that distance (table)
--   t86 .. t89          the temperature of the melt, or the shade of the rock: edge, stone, plate
--   t90 .. t92 (C_E)    the palette: s_ey, s_eu, s_ev         t96 = data_out
--
-- Cells: 240 x 135 at 1080 lines, 160 x 90 at 720, 90 x 72 at 576, 90 x 60 at 480 (four lines a cell when interlaced).
-- Lengths are pixels of a 1080-line picture on every raster.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture caldera of program_top is

    constant C_T   : natural := 78;            -- the stage of the plates' ramps
    constant C_E   : natural := 92;            -- the palette's colours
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

    -- a (signed) x b (signed): the top bit of b takes away
    function f_muls(a : signed; b : signed) return signed is
        constant n : natural := a'length;
        constant m : natural := b'length;
        variable aa  : signed(n downto 0);
        variable gg  : signed(m - 1 downto 0);
        variable acc : signed(n downto 0);
        variable sh  : signed(n downto 0);
        variable p   : signed(n + m - 1 downto 0);
    begin
        aa  := resize(a, n + 1);
        gg  := b;
        acc := (others => '0');
        if gg(0) = '1' then
            acc := aa;
        end if;
        for k in 1 to m - 1 loop
            p(k - 1) := acc(0);
            sh := shift_right(acc, 1);
            if gg(k) = '1' then
                if k = m - 1 then
                    acc := sh - aa;
                else
                    acc := sh + aa;
                end if;
            else
                acc := sh;
            end if;
        end loop;
        p(n + m - 1 downto m - 1) := acc;
        return p;
    end function;

    -- 3 t^2 - 2 t^3 on six bits; p = '1': 1 - that
    function f_ss(x : unsigned(5 downto 0); p : std_logic) return unsigned is
        type t_g is array (0 to 31) of natural range 0 to 31;
        constant C_G : t_g := (0, 0, 0, 1, 1, 1, 2, 2, 3, 4, 5, 5, 6, 7, 8, 9, 10, 12, 13, 14, 15, 17, 18, 19, 21, 22, 23, 25, 26, 28, 29, 31);
        variable v : unsigned(4 downto 0);
        variable s : std_logic;
    begin
        v := x(4 downto 0) xor (4 downto 0 => x(5));
        s := x(5) xor p;
        return s & (to_unsigned(C_G(to_integer(v)), 5) xor (4 downto 0 => s));
    end function;

    -- a plate's point across or down: j / 64 off its middle, i = the cell after
    function f_pos(j : std_logic_vector(5 downto 0); i : std_logic) return signed is
        variable r : signed(7 downto 0);
    begin
        r := signed(std_logic_vector'((j(5) and not i) & (j(5) xor i) & j));
        return r;
    end function;

    function f_sqh(h : signed(4 downto 0)) return unsigned is                 -- h^2
        type t_g is array (0 to 31) of natural range 0 to 127;
        variable r : t_g;
    begin
        for k in 0 to 31 loop
            if k < 16 then r(k) := (k * k) mod 128; else r(k) := ((32 - k) * (32 - k)) mod 128; end if;
        end loop;
        return to_unsigned(r(to_integer(unsigned(h))), 7);
    end function;

    function f_sql(l : signed(3 downto 0)) return unsigned is                 -- l^2 / 32
        type t_g is array (0 to 15) of natural range 0 to 7;
        variable r : t_g;
    begin
        for k in 0 to 15 loop
            r(k) := (k * k) / 32;
        end loop;
        return to_unsigned(r(to_integer(unsigned(l))), 3);
    end function;

    -- .53 over a length (4 l / 64 of a plate)
    function f_rl(l : unsigned(5 downto 0)) return unsigned is
        type t_g is array (0 to 63) of natural range 0 to 127;
        variable r : t_g;
    begin
        for k in 0 to 63 loop
            if k < 4 then r(k) := 127; else r(k) := 1930 / (4 * k + 2); end if;
        end loop;
        return to_unsigned(r(to_integer(l)), 7);
    end function;

    -- the points' table folded: 32 x 16 plates from 256 entries, the small ones in another order
    function f_pt(x : unsigned(4 downto 0); y : unsigned(3 downto 0); s : std_logic) return unsigned is
    begin
        return (y xor (x(4) & '0' & x(4) & s)) & (x(3 downto 0) xor (s & '0' & s & '0'));
    end function;

    -- moonlight on a point of the stone (its two slopes) the way its plate lies
    function f_lit(n : std_logic_vector(7 downto 0); m : std_logic_vector(1 downto 0); x : signed(6 downto 0); y : signed(6 downto 0)) return signed is
        variable a, b : signed(6 downto 0);
        variable s    : signed(9 downto 0);
    begin
        a := x xor (6 downto 0 => not (n(7) xor m(1)));
        b := y xor (6 downto 0 => n(3) xor m(0));
        s := f_mul(a, unsigned(n(6 downto 4))) + f_mul(b, unsigned(n(2 downto 0)));
        return s(9 downto 1);
    end function;

    -- a plate's own shade, dithered
    function f_own(o : std_logic_vector(1 downto 0); d : unsigned(1 downto 0)) return unsigned is
        variable v : unsigned(6 downto 0);
    begin
        case o is
            when "00"   => v := to_unsigned(67, 7);
            when "01"   => v := to_unsigned(78, 7);
            when "10"   => v := to_unsigned(88, 7);
            when others => v := to_unsigned(99, 7);
        end case;
        return v + ("0000" & d & '0');
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_r32  is array (0 to 255)  of std_logic_vector(31 downto 0);
    type t_r8   is array (0 to 511)  of std_logic_vector(7 downto 0);
    type t_r8k  is array (0 to 1023) of std_logic_vector(7 downto 0);
    type t_r4l  is array (0 to 2047) of std_logic_vector(3 downto 0);
    type t_ring is array (0 to 1023) of std_logic_vector(11 downto 0);
    constant C_PMA : natural := 9;                                                       -- the processor's memory: 2 ** C_PMA words
    type t_pm   is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    signal r_rs  : t_r16  := (others => (others => '0'));   -- syncs alignment (13 spare bits)
    signal r_acc : t_r16  := (others => (others => '0'));   -- a cell row's running sums (2 spare bits)
    signal r_st  : t_r32  := (others => (others => '0'));   -- the two one-pole states down the screen (8 spare bits)
    signal r_rg  : t_ring := (others => (others => '0'));   -- four rows of finished cells
    signal r_cp  : t_r16  := (others => (others => '0'));   -- the top row once more, for the first lines of the next field (4 spare bits)
    signal r_ht  : t_r4l  := (others => (others => '0'));   -- the memory of heat: 62 x 33 points, every fourth cell
    signal r_py  : t_r8   := (others => (others => '0'));   -- palette: 0 .. 383 rock (12 glows x 32 shades), 384 .. 511 fire
    signal r_pu  : t_r8   := (others => (others => '0'));
    signal r_pv  : t_r8   := (others => (others => '0'));

    ---------------------------------------------------------------------------
    -- The processor's program and numbers. An instruction: ld, add, sub = the accumulator and a number; mul = accumulator (unsigned) x number / 65536;
    -- shr n; st; jmp, jn (if negative), jp (if not). <in = a number from outside, >out = one handed out, name[x] = with the index register
    --
    --| .in  k1 0
    --| .in  k2 1
    --| .in  k3 2
    --| .in  k4 3
    --| .in  k5 4
    --| .in  k6 5
    --| .in  rb 6                ; where a set's rock colours start (x 8): rough, glass, no moon; 0 while the fire's are due
    --| .in  p12 7
    --| .in  n 8                 ; cells counted beyond the line, 0 .. 512
    --| .in  en 9                ; how many are "enough": 512, 256, 128 (1080, 720, SD)
    --| .in  cls 10              ; 0 = 1080 lines, 1 = 720, 2 = 576, 3 = 480
    --| .in  ft 11               ; sixtieths of a second in a field: 1 or 2
    --| .in  c 12                ; a colour of the ROM: c[0] light, c[1] Cb, c[2] Cr
    --| .in  w 15                ; the ROM's word as it is
    --| .out x 8 4
    --| .out thr 8 3
    --| .out low 8 2
    --| .out g 8 1
    --| .out b 8 0
    --| .out sh 7 4
    --| .out cam 7 3
    --| .out lx 7 2
    --| .out ly 7 1
    --| .out u0 7 0
    --| .out fc 6 4
    --| .out iy 6 3
    --| .out pb 6 2
    --| .out tx 6 1
    --| .out sx 6 0
    --| .out lo 5 4
    --| .out pr 5 3
    --| .out ka 5 2
    --| .out pl 5 1
    --|
    --| ; time in sixtieths of a second
    --| start:  ld   fc
    --|         add  <ft
    --|         st   fc
    --|         st   >fc
    --|
    --| ; knobs, 32 a count: a held one follows once it is 4 or more counts away. h = K1 K2 K3 K4, h5 = K5 K6 - P12; e and f glide after them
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
    --| hold4:  ld   h[x]
    --|         sub  e[x]
    --|         shr  3
    --|         add  e[x]
    --|         st   e[x]
    --|         ld   h5[x]
    --|         sub  f[x]
    --|         shr  3
    --|         add  f[x]
    --|         st   f[x]
    --|         ld   xv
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
    --|         sub  <en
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
    --|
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
    --|
    --| ; smoothing: r+1 = 1/step, 4096 = 1, sm0 at K5 = 0 and sm1 / 2 more at 100 %
    --|         ld   <cls
    --|         st   >x
    --|         ld   f
    --|         mul  sm1[x]
    --|         add  sm0[x]
    --|         st   r+1
    --|         sub  c4096
    --|         st   >sh                 ; delay across: 16 (1/step - 1) pixels
    --|
    --| ; the plates' pitch, 80 + 82 k + 178 k^2 pixels: r+2 = 64 a pixel
    --|         ld   e
    --|         mul  e
    --|         st   t
    --|         add  t
    --|         mul  cp2
    --|         st   t
    --|         ld   e
    --|         mul  cp1
    --|         add  t
    --|         add  cp0
    --|         st   r+2
    --|         shr  3
    --|         add  r+2
    --|         st   >pb                 ; 72 a pixel
    --|
    --| ; y = 2^27 / r, three times: one step of Newton's a field, y (2 - r y)
    --|         ld   two
    --| nw:     st   xv
    --|         st   >x
    --|         ld   y[x]
    --|         mul  r[x]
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
    --|         ld   y[x]
    --|         mul  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   y[x]
    --|         sub  c4096
    --|         jp   nw1
    --|         ld   c4096
    --|         st   y[x]
    --| nw1:    ld   xv
    --|         sub  one
    --|         jp   nw
    --|         ld   y+2
    --|         st   >iy                 ; 2^21 / pitch
    --|         ld   y+1
    --|         add  c256
    --|         st   >b
    --|         ld   f+1                 ; camera strength; the gain is 0 with it
    --|         st   >cam
    --|         sub  c512
    --|         jn   gain
    --|         ld   y
    --|         jmp  gain1
    --| gain:   ld   zero
    --| gain1:  st   >g
    --|
    --| ; K2: how far the crust slides in a sixtieth of a second, 1/2048 pixels: b (.06 + .48 b), nothing within 2.5 % of the middle.
    --| ; Right of it the rock goes right, so the place it is read at goes left
    --|         ld   e+1
    --|         sub  cmid
    --|         st   t
    --|         jp   dr1
    --|         ld   zero
    --|         sub  t
    --| dr1:    sub  cdead
    --|         jp   dr2
    --|         ld   zero
    --| dr2:    st   dv
    --|         add  dv
    --|         st   dv
    --|         mul  cv1
    --|         add  cv0
    --|         st   q
    --|         ld   dv
    --|         mul  q
    --|         st   dv
    --|         ld   t
    --|         jn   dr3
    --|         ld   zero
    --|         sub  dv
    --|         st   dv
    --| ; once a sixtieth: the moon's swing, .22 radians a second; how far the crust has gone, in pixels / 8 (dh) and in plates / 2048 (dh+1), with
    --| ; five more places in dl
    --| dr3:    ld   <ft
    --|         sub  one
    --| tm:     st   pn
    --|         ld   p+2
    --|         add  cdv
    --|         st   p+2
    --|         ld   one
    --|         st   xv
    --|         st   >x
    --|         ld   y+2
    --|         mul  dv
    --| ac:     st   t
    --|         ld   dl[b]
    --|         shr  5
    --|         st   q
    --|         ld   dl[b]
    --|         add  t
    --|         st   dl[b]
    --|         shr  5
    --|         sub  q
    --|         add  dh[b]
    --|         st   dh[b]
    --|         ld   xv
    --|         sub  one
    --|         jn   ac1
    --|         st   xv
    --|         st   >x
    --|         ld   dv
    --|         shr  3
    --|         jmp  ac
    --| ac1:    ld   pn
    --|         sub  one
    --|         jp   tm
    --|         ld   dh+1
    --|         st   >u0
    --|         ld   dh                  ; the slow tile and the stone: 5/16 of a point a pixel
    --|         add  dh
    --|         st   t
    --|         add  t
    --|         add  dh
    --|         st   >tx
    --|         ld   fc                  ; the skin on the melt: 1/8 of a point a pixel, and it creeps
    --|         shr  2
    --|         add  dh
    --|         st   >sx
    --|
    --| ; P12: the heat where rock starts to open, .42 - .49 h - .30 h^2
    --|         ld   f+3
    --|         mul  clo2
    --|         add  clo1
    --|         st   t
    --|         ld   f+3
    --|         mul  t
    --|         st   t
    --|         ld   clo0
    --|         sub  t
    --|         sub  t
    --|         st   >lo
    --|
    --| ; K3: the chance that a point of the memory cools a step, (1 - .62 k)^4
    --|         ld   e+2
    --|         mul  cpr
    --|         st   t
    --|         ld   c7fff
    --|         sub  t
    --|         sub  t
    --|         st   t
    --|         mul  t
    --|         st   t
    --|         mul  t
    --|         st   >pr
    --|
    --| ; the moon: 62 degrees either way
    --|         ld   cswing
    --|         mul  s+2
    --|         st   p
    --|         add  c4000
    --|         st   p+1
    --|
    --| ; s = sin p, 32763 = 1, for the phases p (65536 = a turn): p+0 the moon's place, p+1 a quarter ahead, p+2 its swing
    --|         ld   two
    --| sine:   st   xv
    --|         st   >x
    --|         ld   p[x]
    --|         jp   sine1
    --|         add  c8000
    --| sine1:  st   t                   ; u = t / 32768 along half a turn
    --|         ld   c7fff
    --|         sub  t
    --|         st   q
    --|         ld   t
    --|         add  t
    --|         mul  q                   ; u (1 - u), 32768 = 1
    --|         st   q
    --|         add  q
    --|         st   q
    --|         add  q
    --|         st   q                   ; v = 4 u (1 - u): the sine is close to v (3/4 + v/4)
    --|         mul  q
    --|         st   t
    --|         ld   q
    --|         shr  1
    --|         add  q
    --|         add  t
    --|         shr  1
    --|         st   s[x]
    --|         ld   p[x]
    --|         jp   sine2
    --|         ld   zero
    --|         sub  s[x]
    --|         st   s[x]
    --| sine2:  ld   xv
    --|         sub  one
    --|         jp   sine
    --|         ld   cl3                 ; the moon, 36.6 = 1, across and down
    --|         mul  s
    --|         st   >lx
    --|         ld   cl3
    --|         mul  s+1
    --|         st   >ly
    --|
    --| ; the palette, a part a field, from its top down (the table's address counts down by itself). Ramps j = 12 the fire, 11 .. 0 the rock with less and
    --| ; less glow. A ramp runs through the stops at sa: value = stop + glow x (1 - the stop's light). The ROM word 38 further on is 32768 / entries, 0 = no more stops.
    --| ; Places in the ROM are x 8, with the set below them
    --|         ld   h+3
    --|         shr  12
    --|         st   set
    --|         ld   <en
    --|         shr  2
    --|         st   pn
    --| pal:    ld   sa
    --|         add  cw
    --|         st   >ka
    --|         ld   <w
    --|         st   w
    --|         sub  one
    --|         jn   ramp
    --|         ld   sa
    --|         add  set
    --|         st   >ka
    --|         ld   cm1                 ; k = 65535 - 2 x the stop's light
    --|         sub  <c
    --|         sub  <c
    --|         st   k
    --|         ld   two
    --| pa1:    st   xv
    --|         st   >x
    --|         ld   k
    --|         mul  gl[x]
    --|         add  <c[x]
    --|         sub  v[x]
    --|         st   t
    --|         ld   w
    --|         mul  t
    --|         st   d[x]
    --|         add  d[x]
    --|         st   d[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   pa1
    --|         ld   cq
    --|         st   q
    --| pa2:    ld   two
    --| pa3:    st   xv
    --|         st   >x
    --|         ld   v[x]
    --|         add  d[x]
    --|         st   v[x]
    --|         st   >pl
    --|         ld   xv
    --|         sub  one
    --|         jp   pa3
    --|         ld   pn
    --|         sub  one
    --|         st   pn
    --|         ld   q
    --|         add  w
    --|         st   q
    --|         jn   pa2
    --|         ld   sa
    --|         add  c8
    --|         st   sa
    --|         ld   pn
    --|         jp   pal
    --| halt:   jmp  halt
    --| ramp:   ld   j
    --|         sub  c8
    --|         jp   ra1
    --|         ld   c4000               ; from the top again
    --|         st   >ka
    --|         ld   c96
    --| ra1:    st   j
    --|         add  cg
    --|         add  set
    --|         st   >ka
    --|         ld   two
    --| ra2:    st   xv
    --|         st   >x
    --|         ld   <c[x]
    --|         st   gl[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   ra2
    --|         ld   <rb
    --|         st   sa
    --|         jmp  pal
    --|
    --| .data
    --| .align 4
    --| h:      0, 0, 0, 0
    --| h5:     8192
    --| h6:     32736
    --|         0, 0
    --| e:      15700, 18300, 13700, 0
    --| f:      6500, 32736, 0, 16384
    --| r:      23000, 8192, 10200
    --| zero:   0
    --| y:      5836, 16384, 13159
    --| one:    1
    --| v:      0, 0, 0
    --| two:    2
    --| d:      0, 0, 0
    --| three:  3
    --| gl:     0, 0, 0
    --| t:      0
    --| p:      0, 16384, -7763
    --| q:      0
    --| s:      0, 0, 0
    --| xv:     0
    --| st:     512, 512, 512, 512
    --| sm1:    32742, 21419, 14976, 14976      ; one over the step is sm0 + sm1 x K5 (x 128 x 32, x 2)
    --| sm0:    4992, 4224, 4224, 4224
    --| tg:     4096, 4096
    --| us:     4096, 4096
    --| dl:     0, 0
    --| dh:     0, 0
    --| ph:     0
    --| fc:     0
    --| dv:     0
    --| pn:     0
    --| set:    0
    --| sa:     72
    --| j:      0
    --| k:      0
    --| w:      0
    --| c8:     8
    --| cm1:    -1
    --| c96:    96
    --| c128:   128
    --| cg:     200                      ; 25 x 8: a set's glows
    --| c256:   256
    --| cw:     304                      ; 38 x 8
    --| c512:   512
    --| c2048:  2048
    --| c4096:  4096
    --| cmax:   25952
    --| c4000:  16#4000#
    --| c8000:  16#8000#
    --| c7fff:  16#7FFF#
    --| cq:     -32760
    --| cp0:    5120
    --| cp1:    10458
    --| cp2:    22822
    --| cmid:   16384
    --| cdead:  820
    --| cv0:    3745
    --| cv1:    31611
    --| cdv:    38
    --| clo0:   13763
    --| clo1:   16056
    --| clo2:   19660
    --| cpr:    20316
    --| cswing: 22577
    --| cl3:    37478
    --
    signal r_pm : t_pm := (
        -- <<<
        x"01CD",  -- 000 start  ld   fc
        x"120B",  -- 001        add  <ft
        x"81CD",  -- 002        st   fc
        x"8250",  -- 003        st   >fc
        x"01AB",  -- 004        ld   three
        x"81B7",  -- 005 hold   st   xv
        x"8310",  -- 006        st   >x
        x"0E00",  -- 007        ld   <k1[x]
        x"3D8C",  -- 008        sub  h[x]
        x"81AF",  -- 009        st   t
        x"E00D",  -- 010        jp   hold1
        x"019F",  -- 011        ld   zero
        x"31AF",  -- 012        sub  t
        x"31D8",  -- 013 hold1  sub  c128
        x"D011",  -- 014        jn   hold2
        x"0E00",  -- 015        ld   <k1[x]
        x"8D8C",  -- 016        st   h[x]
        x"0E04",  -- 017 hold2  ld   <k5[x]
        x"3D90",  -- 018        sub  h5[x]
        x"81AF",  -- 019        st   t
        x"E017",  -- 020        jp   hold3
        x"019F",  -- 021        ld   zero
        x"31AF",  -- 022        sub  t
        x"31D8",  -- 023 hold3  sub  c128
        x"D01B",  -- 024        jn   hold4
        x"0E04",  -- 025        ld   <k5[x]
        x"8D90",  -- 026        st   h5[x]
        x"0D8C",  -- 027 hold4  ld   h[x]
        x"3D94",  -- 028        sub  e[x]
        x"5006",  -- 029        shr  3
        x"1D94",  -- 030        add  e[x]
        x"8D94",  -- 031        st   e[x]
        x"0D90",  -- 032        ld   h5[x]
        x"3D98",  -- 033        sub  f[x]
        x"5006",  -- 034        shr  3
        x"1D98",  -- 035        add  f[x]
        x"8D98",  -- 036        st   f[x]
        x"01B7",  -- 037        ld   xv
        x"31A3",  -- 038        sub  one
        x"E005",  -- 039        jp   hold
        x"01CC",  -- 040        ld   ph
        x"501C",  -- 041        shr  14
        x"8310",  -- 042        st   >x                  ; bit 0: which bound, bit 1: in
        x"0208",  -- 043        ld   <n
        x"3209",  -- 044        sub  <en
        x"81AF",  -- 045        st   t
        x"01CC",  -- 046        ld   ph
        x"D03A",  -- 047        jn   lin
        x"01AF",  -- 048        ld   t
        x"D04B",  -- 049        jn   lno
        x"05C4",  -- 050        ld   tg[b]
        x"3DB8",  -- 051        sub  st[x]
        x"85C4",  -- 052        st   tg[b]
        x"31DD",  -- 053        sub  c2048
        x"E045",  -- 054        jp   lyes
        x"01DD",  -- 055        ld   c2048
        x"85C4",  -- 056        st   tg[b]
        x"C04B",  -- 057        jmp  lno
        x"01AF",  -- 058 lin    ld   t
        x"1208",  -- 059        add  <n
        x"E04B",  -- 060        jp   lno
        x"01C4",  -- 061        ld   tg
        x"11C5",  -- 062        add  tg+1
        x"1DB8",  -- 063        add  st[x]
        x"31DF",  -- 064        sub  cmax                ; never closer together than 0.21
        x"E04B",  -- 065        jp   lno
        x"05C4",  -- 066        ld   tg[b]
        x"1DB8",  -- 067        add  st[x]
        x"85C4",  -- 068        st   tg[b]
        x"0DB8",  -- 069 lyes   ld   st[x]
        x"31DE",  -- 070        sub  c4096
        x"E04D",  -- 071        jp   lnext
        x"0DB8",  -- 072        ld   st[x]
        x"1DB8",  -- 073        add  st[x]
        x"C04C",  -- 074        jmp  lset
        x"01DC",  -- 075 lno    ld   c512
        x"8DB8",  -- 076 lset   st   st[x]
        x"01CC",  -- 077 lnext  ld   ph                  ; the line for the next count
        x"11E0",  -- 078        add  c4000
        x"81CC",  -- 079        st   ph
        x"501C",  -- 080        shr  14
        x"8310",  -- 081        st   >x
        x"01CC",  -- 082        ld   ph
        x"D056",  -- 083        jn   lin2
        x"05C4",  -- 084        ld   tg[b]
        x"C058",  -- 085        jmp  lthr
        x"05C4",  -- 086 lin2   ld   tg[b]
        x"1DB8",  -- 087        add  st[x]
        x"8308",  -- 088 lthr   st   >thr
        x"01C4",  -- 089        ld   tg
        x"31C6",  -- 090        sub  us
        x"5006",  -- 091        shr  3
        x"11C6",  -- 092        add  us
        x"81C6",  -- 093        st   us
        x"01C5",  -- 094        ld   tg+1
        x"31C7",  -- 095        sub  us+1
        x"5006",  -- 096        shr  3
        x"11C7",  -- 097        add  us+1
        x"81C7",  -- 098        st   us+1
        x"01E2",  -- 099        ld   c7fff
        x"31C6",  -- 100        sub  us
        x"31C7",  -- 101        sub  us+1
        x"81AF",  -- 102        st   t
        x"500A",  -- 103        shr  5
        x"11C6",  -- 104        add  us
        x"8304",  -- 105        st   >low
        x"01AF",  -- 106        ld   t
        x"5008",  -- 107        shr  4
        x"819C",  -- 108        st   r
        x"01AF",  -- 109        ld   t
        x"319C",  -- 110        sub  r
        x"819C",  -- 111        st   r
        x"020A",  -- 112        ld   <cls
        x"8310",  -- 113        st   >x
        x"0198",  -- 114        ld   f
        x"4DBC",  -- 115        mul  sm1[x]
        x"1DC0",  -- 116        add  sm0[x]
        x"819D",  -- 117        st   r+1
        x"31DE",  -- 118        sub  c4096
        x"8290",  -- 119        st   >sh                 ; delay across: 16 (1/step - 1) pixels
        x"0194",  -- 120        ld   e
        x"4194",  -- 121        mul  e
        x"81AF",  -- 122        st   t
        x"11AF",  -- 123        add  t
        x"41E6",  -- 124        mul  cp2
        x"81AF",  -- 125        st   t
        x"0194",  -- 126        ld   e
        x"41E5",  -- 127        mul  cp1
        x"11AF",  -- 128        add  t
        x"11E4",  -- 129        add  cp0
        x"819E",  -- 130        st   r+2
        x"5006",  -- 131        shr  3
        x"119E",  -- 132        add  r+2
        x"8244",  -- 133        st   >pb                 ; 72 a pixel
        x"01A7",  -- 134        ld   two
        x"81B7",  -- 135 nw     st   xv
        x"8310",  -- 136        st   >x
        x"0DA0",  -- 137        ld   y[x]
        x"4D9C",  -- 138        mul  r[x]
        x"81AF",  -- 139        st   t
        x"01DE",  -- 140        ld   c4096
        x"31AF",  -- 141        sub  t
        x"81AF",  -- 142        st   t
        x"11AF",  -- 143        add  t
        x"81AF",  -- 144        st   t
        x"11AF",  -- 145        add  t
        x"81AF",  -- 146        st   t
        x"11AF",  -- 147        add  t
        x"81AF",  -- 148        st   t
        x"0DA0",  -- 149        ld   y[x]
        x"41AF",  -- 150        mul  t
        x"81AF",  -- 151        st   t
        x"11AF",  -- 152        add  t
        x"81AF",  -- 153        st   t
        x"11AF",  -- 154        add  t
        x"8DA0",  -- 155        st   y[x]
        x"31DE",  -- 156        sub  c4096
        x"E0A0",  -- 157        jp   nw1
        x"01DE",  -- 158        ld   c4096
        x"8DA0",  -- 159        st   y[x]
        x"01B7",  -- 160 nw1    ld   xv
        x"31A3",  -- 161        sub  one
        x"E087",  -- 162        jp   nw
        x"01A2",  -- 163        ld   y+2
        x"8248",  -- 164        st   >iy                 ; 2^21 / pitch
        x"01A1",  -- 165        ld   y+1
        x"11DA",  -- 166        add  c256
        x"8301",  -- 167        st   >b
        x"0199",  -- 168        ld   f+1                 ; camera strength; the gain is 0 with it
        x"8288",  -- 169        st   >cam
        x"31DC",  -- 170        sub  c512
        x"D0AE",  -- 171        jn   gain
        x"01A0",  -- 172        ld   y
        x"C0AF",  -- 173        jmp  gain1
        x"019F",  -- 174 gain   ld   zero
        x"8302",  -- 175 gain1  st   >g
        x"0195",  -- 176        ld   e+1
        x"31E7",  -- 177        sub  cmid
        x"81AF",  -- 178        st   t
        x"E0B6",  -- 179        jp   dr1
        x"019F",  -- 180        ld   zero
        x"31AF",  -- 181        sub  t
        x"31E8",  -- 182 dr1    sub  cdead
        x"E0B9",  -- 183        jp   dr2
        x"019F",  -- 184        ld   zero
        x"81CE",  -- 185 dr2    st   dv
        x"11CE",  -- 186        add  dv
        x"81CE",  -- 187        st   dv
        x"41EA",  -- 188        mul  cv1
        x"11E9",  -- 189        add  cv0
        x"81B3",  -- 190        st   q
        x"01CE",  -- 191        ld   dv
        x"41B3",  -- 192        mul  q
        x"81CE",  -- 193        st   dv
        x"01AF",  -- 194        ld   t
        x"D0C7",  -- 195        jn   dr3
        x"019F",  -- 196        ld   zero
        x"31CE",  -- 197        sub  dv
        x"81CE",  -- 198        st   dv
        x"020B",  -- 199 dr3    ld   <ft
        x"31A3",  -- 200        sub  one
        x"81CF",  -- 201 tm     st   pn
        x"01B2",  -- 202        ld   p+2
        x"11EB",  -- 203        add  cdv
        x"81B2",  -- 204        st   p+2
        x"01A3",  -- 205        ld   one
        x"81B7",  -- 206        st   xv
        x"8310",  -- 207        st   >x
        x"01A2",  -- 208        ld   y+2
        x"41CE",  -- 209        mul  dv
        x"81AF",  -- 210 ac     st   t
        x"05C8",  -- 211        ld   dl[b]
        x"500A",  -- 212        shr  5
        x"81B3",  -- 213        st   q
        x"05C8",  -- 214        ld   dl[b]
        x"11AF",  -- 215        add  t
        x"85C8",  -- 216        st   dl[b]
        x"500A",  -- 217        shr  5
        x"31B3",  -- 218        sub  q
        x"15CA",  -- 219        add  dh[b]
        x"85CA",  -- 220        st   dh[b]
        x"01B7",  -- 221        ld   xv
        x"31A3",  -- 222        sub  one
        x"D0E5",  -- 223        jn   ac1
        x"81B7",  -- 224        st   xv
        x"8310",  -- 225        st   >x
        x"01CE",  -- 226        ld   dv
        x"5006",  -- 227        shr  3
        x"C0D2",  -- 228        jmp  ac
        x"01CF",  -- 229 ac1    ld   pn
        x"31A3",  -- 230        sub  one
        x"E0C9",  -- 231        jp   tm
        x"01CB",  -- 232        ld   dh+1
        x"8281",  -- 233        st   >u0
        x"01CA",  -- 234        ld   dh                  ; the slow tile and the stone: 5/16 of a point a pixel
        x"11CA",  -- 235        add  dh
        x"81AF",  -- 236        st   t
        x"11AF",  -- 237        add  t
        x"11CA",  -- 238        add  dh
        x"8242",  -- 239        st   >tx
        x"01CD",  -- 240        ld   fc                  ; the skin on the melt: 1/8 of a point a pixel, and it creeps
        x"5004",  -- 241        shr  2
        x"11CA",  -- 242        add  dh
        x"8241",  -- 243        st   >sx
        x"019B",  -- 244        ld   f+3
        x"41EE",  -- 245        mul  clo2
        x"11ED",  -- 246        add  clo1
        x"81AF",  -- 247        st   t
        x"019B",  -- 248        ld   f+3
        x"41AF",  -- 249        mul  t
        x"81AF",  -- 250        st   t
        x"01EC",  -- 251        ld   clo0
        x"31AF",  -- 252        sub  t
        x"31AF",  -- 253        sub  t
        x"8230",  -- 254        st   >lo
        x"0196",  -- 255        ld   e+2
        x"41EF",  -- 256        mul  cpr
        x"81AF",  -- 257        st   t
        x"01E2",  -- 258        ld   c7fff
        x"31AF",  -- 259        sub  t
        x"31AF",  -- 260        sub  t
        x"81AF",  -- 261        st   t
        x"41AF",  -- 262        mul  t
        x"81AF",  -- 263        st   t
        x"41AF",  -- 264        mul  t
        x"8228",  -- 265        st   >pr
        x"01F0",  -- 266        ld   cswing
        x"41B6",  -- 267        mul  s+2
        x"81B0",  -- 268        st   p
        x"11E0",  -- 269        add  c4000
        x"81B1",  -- 270        st   p+1
        x"01A7",  -- 271        ld   two
        x"81B7",  -- 272 sine   st   xv
        x"8310",  -- 273        st   >x
        x"0DB0",  -- 274        ld   p[x]
        x"E115",  -- 275        jp   sine1
        x"11E1",  -- 276        add  c8000
        x"81AF",  -- 277 sine1  st   t                   ; u = t / 32768 along half a turn
        x"01E2",  -- 278        ld   c7fff
        x"31AF",  -- 279        sub  t
        x"81B3",  -- 280        st   q
        x"01AF",  -- 281        ld   t
        x"11AF",  -- 282        add  t
        x"41B3",  -- 283        mul  q                   ; u (1 - u), 32768 = 1
        x"81B3",  -- 284        st   q
        x"11B3",  -- 285        add  q
        x"81B3",  -- 286        st   q
        x"11B3",  -- 287        add  q
        x"81B3",  -- 288        st   q                   ; v = 4 u (1 - u): the sine is close to v (3/4 + v/4)
        x"41B3",  -- 289        mul  q
        x"81AF",  -- 290        st   t
        x"01B3",  -- 291        ld   q
        x"5002",  -- 292        shr  1
        x"11B3",  -- 293        add  q
        x"11AF",  -- 294        add  t
        x"5002",  -- 295        shr  1
        x"8DB4",  -- 296        st   s[x]
        x"0DB0",  -- 297        ld   p[x]
        x"E12E",  -- 298        jp   sine2
        x"019F",  -- 299        ld   zero
        x"3DB4",  -- 300        sub  s[x]
        x"8DB4",  -- 301        st   s[x]
        x"01B7",  -- 302 sine2  ld   xv
        x"31A3",  -- 303        sub  one
        x"E110",  -- 304        jp   sine
        x"01F1",  -- 305        ld   cl3                 ; the moon, 36.6 = 1, across and down
        x"41B4",  -- 306        mul  s
        x"8284",  -- 307        st   >lx
        x"01F1",  -- 308        ld   cl3
        x"41B5",  -- 309        mul  s+1
        x"8282",  -- 310        st   >ly
        x"018F",  -- 311        ld   h+3
        x"5018",  -- 312        shr  12
        x"81D0",  -- 313        st   set
        x"0209",  -- 314        ld   <en
        x"5004",  -- 315        shr  2
        x"81CF",  -- 316        st   pn
        x"01D1",  -- 317 pal    ld   sa
        x"11DB",  -- 318        add  cw
        x"8224",  -- 319        st   >ka
        x"020F",  -- 320        ld   <w
        x"81D4",  -- 321        st   w
        x"31A3",  -- 322        sub  one
        x"D174",  -- 323        jn   ramp
        x"01D1",  -- 324        ld   sa
        x"11D0",  -- 325        add  set
        x"8224",  -- 326        st   >ka
        x"01D6",  -- 327        ld   cm1                 ; k = 65535 - 2 x the stop's light
        x"320C",  -- 328        sub  <c
        x"320C",  -- 329        sub  <c
        x"81D3",  -- 330        st   k
        x"01A7",  -- 331        ld   two
        x"81B7",  -- 332 pa1    st   xv
        x"8310",  -- 333        st   >x
        x"01D3",  -- 334        ld   k
        x"4DAC",  -- 335        mul  gl[x]
        x"1E0C",  -- 336        add  <c[x]
        x"3DA4",  -- 337        sub  v[x]
        x"81AF",  -- 338        st   t
        x"01D4",  -- 339        ld   w
        x"41AF",  -- 340        mul  t
        x"8DA8",  -- 341        st   d[x]
        x"1DA8",  -- 342        add  d[x]
        x"8DA8",  -- 343        st   d[x]
        x"01B7",  -- 344        ld   xv
        x"31A3",  -- 345        sub  one
        x"E14C",  -- 346        jp   pa1
        x"01E3",  -- 347        ld   cq
        x"81B3",  -- 348        st   q
        x"01A7",  -- 349 pa2    ld   two
        x"81B7",  -- 350 pa3    st   xv
        x"8310",  -- 351        st   >x
        x"0DA4",  -- 352        ld   v[x]
        x"1DA8",  -- 353        add  d[x]
        x"8DA4",  -- 354        st   v[x]
        x"8222",  -- 355        st   >pl
        x"01B7",  -- 356        ld   xv
        x"31A3",  -- 357        sub  one
        x"E15E",  -- 358        jp   pa3
        x"01CF",  -- 359        ld   pn
        x"31A3",  -- 360        sub  one
        x"81CF",  -- 361        st   pn
        x"01B3",  -- 362        ld   q
        x"11D4",  -- 363        add  w
        x"81B3",  -- 364        st   q
        x"D15D",  -- 365        jn   pa2
        x"01D1",  -- 366        ld   sa
        x"11D5",  -- 367        add  c8
        x"81D1",  -- 368        st   sa
        x"01CF",  -- 369        ld   pn
        x"E13D",  -- 370        jp   pal
        x"C173",  -- 371 halt   jmp  halt
        x"01D2",  -- 372 ramp   ld   j
        x"31D5",  -- 373        sub  c8
        x"E17A",  -- 374        jp   ra1
        x"01E0",  -- 375        ld   c4000               ; from the top again
        x"8224",  -- 376        st   >ka
        x"01D7",  -- 377        ld   c96
        x"81D2",  -- 378 ra1    st   j
        x"11D9",  -- 379        add  cg
        x"11D0",  -- 380        add  set
        x"8224",  -- 381        st   >ka
        x"01A7",  -- 382        ld   two
        x"81B7",  -- 383 ra2    st   xv
        x"8310",  -- 384        st   >x
        x"0E0C",  -- 385        ld   <c[x]
        x"8DAC",  -- 386        st   gl[x]
        x"01B7",  -- 387        ld   xv
        x"31A3",  -- 388        sub  one
        x"E17F",  -- 389        jp   ra2
        x"0206",  -- 390        ld   <rb
        x"81D1",  -- 391        st   sa
        x"C13D",  -- 392        jmp  pal
        x"0000",  -- 393
        x"0000",  -- 394
        x"0000",  -- 395
        x"0000",  -- 396 h      0, 0, 0, 0
        x"0000",  -- 397        0, 0, 0, 0
        x"0000",  -- 398        0, 0, 0, 0
        x"0000",  -- 399        0, 0, 0, 0
        x"2000",  -- 400 h5     8192
        x"7FE0",  -- 401 h6     32736
        x"0000",  -- 402        0, 0
        x"0000",  -- 403        0, 0
        x"3D54",  -- 404 e      15700, 18300, 13700, 0
        x"477C",  -- 405        15700, 18300, 13700, 0
        x"3584",  -- 406        15700, 18300, 13700, 0
        x"0000",  -- 407        15700, 18300, 13700, 0
        x"1964",  -- 408 f      6500, 32736, 0, 16384
        x"7FE0",  -- 409        6500, 32736, 0, 16384
        x"0000",  -- 410        6500, 32736, 0, 16384
        x"4000",  -- 411        6500, 32736, 0, 16384
        x"59D8",  -- 412 r      23000, 8192, 10200
        x"2000",  -- 413        23000, 8192, 10200
        x"27D8",  -- 414        23000, 8192, 10200
        x"0000",  -- 415 zero   0
        x"16CC",  -- 416 y      5836, 16384, 13159
        x"4000",  -- 417        5836, 16384, 13159
        x"3367",  -- 418        5836, 16384, 13159
        x"0001",  -- 419 one    1
        x"0000",  -- 420 v      0, 0, 0
        x"0000",  -- 421        0, 0, 0
        x"0000",  -- 422        0, 0, 0
        x"0002",  -- 423 two    2
        x"0000",  -- 424 d      0, 0, 0
        x"0000",  -- 425        0, 0, 0
        x"0000",  -- 426        0, 0, 0
        x"0003",  -- 427 three  3
        x"0000",  -- 428 gl     0, 0, 0
        x"0000",  -- 429        0, 0, 0
        x"0000",  -- 430        0, 0, 0
        x"0000",  -- 431 t      0
        x"0000",  -- 432 p      0, 16384, -7763
        x"4000",  -- 433        0, 16384, -7763
        x"E1AD",  -- 434        0, 16384, -7763
        x"0000",  -- 435 q      0
        x"0000",  -- 436 s      0, 0, 0
        x"0000",  -- 437        0, 0, 0
        x"0000",  -- 438        0, 0, 0
        x"0000",  -- 439 xv     0
        x"0200",  -- 440 st     512, 512, 512, 512
        x"0200",  -- 441        512, 512, 512, 512
        x"0200",  -- 442        512, 512, 512, 512
        x"0200",  -- 443        512, 512, 512, 512
        x"7FE6",  -- 444 sm1    32742, 21419, 14976, 14976
        x"53AB",  -- 445        32742, 21419, 14976, 14976
        x"3A80",  -- 446        32742, 21419, 14976, 14976
        x"3A80",  -- 447        32742, 21419, 14976, 14976
        x"1380",  -- 448 sm0    4992, 4224, 4224, 4224
        x"1080",  -- 449        4992, 4224, 4224, 4224
        x"1080",  -- 450        4992, 4224, 4224, 4224
        x"1080",  -- 451        4992, 4224, 4224, 4224
        x"1000",  -- 452 tg     4096, 4096
        x"1000",  -- 453        4096, 4096
        x"1000",  -- 454 us     4096, 4096
        x"1000",  -- 455        4096, 4096
        x"0000",  -- 456 dl     0, 0
        x"0000",  -- 457        0, 0
        x"0000",  -- 458 dh     0, 0
        x"0000",  -- 459        0, 0
        x"0000",  -- 460 ph     0
        x"0000",  -- 461 fc     0
        x"0000",  -- 462 dv     0
        x"0000",  -- 463 pn     0
        x"0000",  -- 464 set    0
        x"0048",  -- 465 sa     72
        x"0000",  -- 466 j      0
        x"0000",  -- 467 k      0
        x"0000",  -- 468 w      0
        x"0008",  -- 469 c8     8
        x"FFFF",  -- 470 cm1    -1
        x"0060",  -- 471 c96    96
        x"0080",  -- 472 c128   128
        x"00C8",  -- 473 cg     200
        x"0100",  -- 474 c256   256
        x"0130",  -- 475 cw     304
        x"0200",  -- 476 c512   512
        x"0800",  -- 477 c2048  2048
        x"1000",  -- 478 c4096  4096
        x"6560",  -- 479 cmax   25952
        x"4000",  -- 480 c4000  16#4000#
        x"8000",  -- 481 c8000  16#8000#
        x"7FFF",  -- 482 c7fff  16#7FFF#
        x"8008",  -- 483 cq     -32760
        x"1400",  -- 484 cp0    5120
        x"28DA",  -- 485 cp1    10458
        x"5926",  -- 486 cp2    22822
        x"4000",  -- 487 cmid   16384
        x"0334",  -- 488 cdead  820
        x"0EA1",  -- 489 cv0    3745
        x"7B7B",  -- 490 cv1    31611
        x"0026",  -- 491 cdv    38
        x"35C3",  -- 492 clo0   13763
        x"3EB8",  -- 493 clo1   16056
        x"4CCC",  -- 494 clo2   19660
        x"4F5C",  -- 495 cpr    20316
        x"5831",  -- 496 cswing 22577
        x"9266",  -- 497 cl3    37478
        others => x"0000"
        -- >>>
    );

    ---------------------------------------------------------------------------
    -- Tables, first entry first
    ---------------------------------------------------------------------------
    -- The melt, 64 x 32 points of 4 bits, in four parts: even and odd columns (0, 1), the same of the odd rows (2, 3). The other 4 bits of each
    -- byte are a quarter of a 16-bit word (part 0 the top one) of the colours: 512 words of Y 6, Cb 5, Cr 5; a set is 64 of them:
    --   (Cb and Cr in steps of 32, the rock's in steps of 8)
    --   0 .. 8 fire, hottest first     10 .. 13 rough rock, brightest first     15 .. 18 glass     20 .. 23 no moon     25 .. 37 twelve glows and none
    --   38 + n = 32768 / the steps to stop n, 0 = that was the last
    -- [[ C_TM0
    constant C_TM0 : std_logic_vector(0 to 4095) :=
        x"FAC8A686574427180507B5774B0B04F5522509080B090806080C0D0C0C172728"
        & x"374959758706760B070C0C0706050602761616060A781413090D7A191A040504"
        & x"F6C79778483717080B0CCE8C5A0604F567320101090907080D0D080508161516"
        & x"293E4C697903750C0D070A0D09080C0B7A131001097416190C0974161A090809"
        & x"EDAC8A693622140B0D08FDDC87180BFB9C5B0502080501060C09060A0C1D191A"
        & x"2C3847546302730B0D0C0E0B05090A08791A1B0C0A7B1613090C7B1D1A0B0D0D"
        & x"F4C7A5845643231A0C0BBC79460B09F555280906070A0906050C0E090919292A"
        & x"38455765860575080B0E0A06070B07047616130406761A1A05097A1919090A0A"
        & x"F9E5C9AA6A5A29190809B9764A080AF553250C0706060607040B0908181C293A"
        & x"4A586C89A80A7A070C090505090A0304741814050475151406077B16190C0909"
        & x"F7EBC8A9776939250C06A565340601F55A2C0406060605050706070718283538"
        & x"466A789AA90A79040C0A060404030403751C190B0C7B1A130A0B75181A040505"
        & x"1518293D4C5B7A85A90AFAF6B81806F4C66A180C0A0803020204051915182425"
        & x"2728273C3B0A7A0309080A0C0B0D0906771C1D0D077511160C0A751814070306"
        & x"FBF7D9B8866636190808BA79490B0CFC6C2D0805090604020C0B0B0A1726373A"
        & x"48697A99B5077A08080406060B0A0A09761511060A781815080C7B1A1B0B070A";
    -- ]]
    -- [[ C_TM1
    constant C_TM1 : std_logic_vector(0 to 4095) :=
        x"387B3676B576387846078588CAC806C2C4C788090A0808030B0D4C8DFAB939B9"
        & x"787AB7363704FB878A8C898587848504F627068809F622068B0DF82A07840404"
        & x"46C7C858570748C94C0DBD3B38C304C7763180050908070B0E0A0546880487C6"
        & x"8D8DCA094603FA8D8A878E8B878A8C0BF721008308F2270C8C07F3290A880907"
        & x"3EB93B38F4F2B8FD4A08CEB9B54C0BCCFC39C2040A03030A0C06084B8C3B78FC"
        & x"7B3736333302F78D8D8D8D87868C8909F92B0C8B0AF924048B0BFC2C098E0B0D"
        & x"45F843064502454C4A0C9C4688CD06C4C787880609090A030B0E4D88CA4A0986"
        & x"064686C60505F58C8C8C88858A8A8405F724048406F82A068B0AF82A098B080A"
        & x"B4776A2AFA79FAB889093839798A08C3B3B68C0606060609070A48883AF9B87A"
        & x"377AFBB7290AFA89888785868A898205F524068405F52506840BF828098A0A0B"
        & x"BA79B9E5FA78B93989061354C78304C81848830607050704070746F9793436F7"
        & x"BA38B939BA0AF9868C88858482848403F9290A8C0BFB27048C07F72905840505"
        & x"03C88C4C4C4A08444B0AC7C7488706C408894B0D070602030205874886C60346"
        & x"C7C9C90C0B0AF68689888D8A8C8C8705FA2C0D8907F2220B8B09F82605850406"
        & x"CA084947060747C989088A498B8C0CCB0D8C8408080502060D0B4AC9470609CA"
        & x"C908CA890509F9888584878A898A8907F622028A08F728028D0BFA2A0B8B0C07";
    -- ]]
    -- [[ C_TM2
    constant C_TM2 : std_logic_vector(0 to 4095) :=
        x"C92907246784C8E9060A98462A080503530709070A090603090D0C0BEBE4C6C6"
        & x"A58867482707F608070D0D0A06068403F64402030AF847070A0DF94708050405"
        & x"197AD81718F4977C2D0A4D8DCC090909A9E200010907060A0D0B062459579698"
        & x"BBDFDDFBF803F40B0C070B0D07088C0CFC4701010AF444080C09F4480B0B0809"
        & x"AE494867A4C2E3EC0D0A0ECBE7080A0AEAEC0A08080804020B0B080C0BEDECED"
        & x"C7C9A6836403F30A0C0C0D0A050A8A07F8480A0B0AFA4A04060DFD4C08080B0C"
        & x"05E506256663634A0D0D5CC8860C0803A348040304090A07050B0C082A292A4A"
        & x"4A4548282908F808090A0705090A8909F843080806F54709040AF84A090B0A0A"
        & x"C905FBFA5A9BDCFA080A68A6CA090703A3E60A0605060704050A0A16F9FCD8D9"
        & x"B99B5938F609F8050D060405080A8205F84B020505F444040706FA46080A0809"
        & x"EA8A28E92849A9C50C08F674F3220304159D27080A0A0A04080805EAE9C4A4A6"
        & x"846A492D0B0AFA040B0B070404058604F44A080C0AF945020607F64807060503"
        & x"5676789D9C9B997458090B0ABB3C0704967A0B0C0806010506080538343A5456"
        & x"787A78799909F60609080A0B0B0C8C07FB4E0D0B09F541040D0AF84905030306"
        & x"0708082928280909080677573B0A0C0A5B290204080707030A0B0B0B0A09070C"
        & x"0A0829272605F709070604060B0A8707F34203070BF84807080CFB4B0B0A0709";
    -- ]]
    -- [[ C_TM3
    constant C_TM3 : std_logic_vector(0 to 4095) :=
        x"184B668586754A28170AF5070A050702F60908080B0706030A0E0B1B18253649"
        & x"565868777706F9070B0D0C0806039306F592020808F895080D0CF79807040404"
        & x"FAC9B7A8C7D4FBFD0C0A4E2C2B080809251100040904090B0D090407F9F7F8E6"
        & x"EEDECCBAA602F80C08080E09050C9C0BFA93000308F1960B0C05F59B0B090909"
        & x"2D6798A58362372D0C0B0E29150C0A0A1B1B09070A0502080B08091C1C2D3B4E"
        & x"576873849402F50C0B0D0C06070C9806F8990B0B0BF998020B0DFD99070B0B09"
        & x"154674968472352D0C0DFB06090C040206050303060A0B040B0D0A1A19293847"
        & x"566779898808F7080B0706050A099909F5930A0506F597080A09F799090A070B"
        & x"0508FBDABABCDBE90A090709090A03030407090506070607050B08F7FAEAE9DB"
        & x"D8DADAD5D908F909080504040A069307F796030505F49505060AF79909070809"
        & x"0C2839584A4829180A07A4C5D2010405D8E906090A0A09050906070819132628"
        & x"35383B4B4B0AF8050C0A060404069504F7990A0C09F892040806F99A06050303"
        & x"F4E8DCDDCCCAC7C4DA080A0ABCFA0604C8DA0D0B07030208060707F6F7E7E4E6"
        & x"DAD7D9DAD909F40908080C090C0D9908FE9E0C0B07F391090D0BF89704030507"
        & x"07090909070A0A080805E7F9FA0B0B0BFA060108070706030D0B0B0A09080B09"
        & x"090A06080407F8080405070908099603F392060A09F798030D0CFB9B0A0B0C08";
    -- ]]
    -- The stone, 64 x 32 points: slope across, slope down, each a sign and 0 .. 7. Even and odd columns
    -- [[ C_TS0
    constant C_TS0 : std_logic_vector(0 to 8191) :=
        x"AC1AC92D4AAD9DCDC99EA3A21772A9CBAAC9391090022C399B3E3B005223B695"
        & x"DB2DA9393ADF0F9FDA30A4151765CCBAA3B123091395134BBD2D6A9A6152A3D1"
        & x"D109093919FC0D1B913402272613B194A5B9111936941703A0097B0A7139BCEA"
        & x"A0A39A5B9AFA9A11210123260294A394EB091011550625C5B4022B497A2CBBDA"
        & x"ACA0DC6DAEDD9B012B293922019501C1FB2B2217749602C1C220A261601C9AD9"
        & x"C990D951AEBB29031A313961069493DAF02333356193A3C1BA0A403252BC1DBA"
        & x"B494D621BC992514A130316024A2C0DAE0471764529294F1BCB17D3B3AD92E1A"
        & x"94A3C4CB9A419543D65223325BCBB9FB19459453539294F093D97D6C1AC92C20"
        & x"17A5F9EA1C601644E640195220DB02F0495004424392BAF1B4FD6B7B1BCC9B54"
        & x"33C1F9F039613343F6193C70ABDB21F2117A192B5291CDC1EBE9417B4F09A575"
        & x"5BDAFAF123603B6BF6D67059BEAA0DD9AA5D2F2F6CADACCAFB9617235C519621"
        & x"5AECEDB5A3622B5BBAF1701FCC0EAFCB9E3F2C405FACACABD4172707364A29BF"
        & x"2EDDCA03B54A1A3A0CEB402EDB0F0FCB0C2950144E9CBB209796379627902C0F"
        & x"1FED130AD02D2D392DEA2A2BECBE1E9D11336399439AA045079447C13CB0AE4E"
        & x"1FBE3594FD094D2B2FEC1B1AB2D61290214364A134919051039631FC5EB0F95F"
        & x"1F3E59D2FA91590E1FAD1A3197E412A2335541A332B4014233B609F053A5F10B"
        & x"1E694CDAD292219E0F3A1242A1E211A423501B2245E1333354C0B2C446A4FAA9"
        & x"1D7930CC9A9B9A9B0A593236DC9404A40350324433E124302EAFAAA1219DF9BB"
        & x"307131D0039001B312406904ED2195920234642420B315120D1DACA1199EF9CA"
        & x"436143C407B413B4005A71CAED69A5129932562212A020A09C1D0BAB2BD9C0D4"
        & x"263373B6A7D634B3D17071F0B9629401A971372494A219CBAA9E2DAF39D111D6"
        & x"17367497A7E725B4F27461C2C17294C394723C3900B49192C2C03F0D1AAB9992"
        & x"17575797B2B4A494F37421AAB16103C2033A3F5A1CB0A109D2D25306BB1D9115"
        & x"235746A5E014C502E65429BD104A29A2C12A4B3A1B91B211D6D45704F2419223"
        & x"606335A3E317D492C71410CD5B1B6A05F4205D2E3A2CDA40C5E64499D144A299"
        & x"755041CA02A4B6B4A60314F04C2B790AF30B3A3D4C0DCD5C1BD412B0931600B2"
        & x"653249DA22CCA1D2910203F00A605999D2BB40303CAD09201DAD11A707A30900"
        & x"613231A000CC1CC4A326B3FA19733A02C0F16A1B2CAD62A210A05A04B3A01707"
        & x"4041090ACBBA2A99A237F2F1414A5A0AECCA491C1C0D6B0909A02C2FB914A504"
        & x"403ACF2FCC01119B111AFDF1193B71BDEB0B299B1D1E4F2DAD09934ABA54E22A"
        & x"301FDF2C9A1399991EAFDFFE097050FAAB991BBC2C0B4D1E0B4990290B43E01A"
        & x"0A1ABC1E2B10ACBB9FAFBFDD327920FB0BBB1E9910003C1A294C1E0B4023D014";
    -- ]]
    -- [[ C_TS1
    constant C_TS1 : std_logic_vector(0 to 8191) :=
        x"ACBA0C4B3AEE0CEAAD00B2271472BCE9AB99400001193C20AD0D313152A597A1"
        & x"0D9CA0501CDFAF9DCA53E467A73ABBC0A303210125A3211D9D3D49596293B3EA"
        & x"A11AB940AACCBC2BB552B657B5009295E02100422596A791904A4D6961ABABD9"
        & x"9301BC5AABD99930A2511524B30395B1FC1091720706A694B2225E695BAC9BC9"
        & x"1BA9CD6DBEDB10199B59290203B213EADC39247616A59091D1116341499C99C9"
        & x"39C0B03BADDB42A11930401515C499E0D243424531B3A3A9D92D6452100E9CD0"
        & x"35C4B69B9CA452D449325150A5C1B9DA954734244392C4DBA90C7C690BAC1CB1"
        & x"2494F19D091544D623334249BACBB0DC343424133213E1E192CB7E792AD92B01"
        & x"07B3FA9C294226B593495004BB9AD2D9493324312211FAB5D9DB7C7C1CDA7A25"
        & x"B4E0F1B941710306D33D7900CC29F1E44A4A095922BACAB0FBB3795F0CB57523"
        & x"BAEBE9A430690B41E79072BDAE29EDE93B3FAF7D1DEDAAEAB19757194A03760C"
        & x"BCFDBAA632391A7DE2B26BBD0E9EAEFD2D4F9A7C2EDC9DD1279737A7333B4B2C"
        & x"BFFE32B4121B2B6CEB991D0CCF9F2EFC2A6A231A5DDB9B0427072796A52B9F5C"
        & x"9EDA1111CA2E4B3BDA1A9B0CFB1F4EFA4254320130C92235053596BBB90A9F4D"
        & x"1F11A6A9BB1D6A0DBE2B9B19F50432F05254024392B031420523CADE1BA0BC3F"
        & x"0F6A92E900A15BAF9F291954F6A222D26453114394D0325126A3EBD353B3F02F"
        & x"1B6A2CE903931CBE1F311372F9B432C461204A4404D1445312B1C2B654E3EA9C"
        & x"4B501ACC9A9B9ABB39601541DAD553D441205454B1B4215A9F1CB0B11BFAEACC"
        & x"625091B1B20003B1316964B90BD432D344235532B194050AAE2C1AB0CABDF0C9"
        & x"5350A496D50213C40B5072EE4BA303E269354223A09001BBAC2E3ADCC9ADF5B3"
        & x"5472A517E79414D4997160F95222A4F979751534C3A10BCABC4F1EABAAA2D3C7"
        & x"36661517D7B703E313636AF37133A5F2747A0B39B3C290B4D12D9E4B9CB0B9A5"
        & x"27574605D1C602F4346369F97341B2F3504D3D2B0AC190A1D2921423BE009227"
        & x"365735B3B0B594F326492BFC615BC1F44B3A591C3AC3A014E51615A4C1222221"
        & x"626424D207C5B4C306119ADE5A6CA2F5211B5D3D2ABBAA31F72692AAB322222A"
        & x"437011CA26E3C694B514C2D95D7009F9910B4C4C0C9F9B4CC114B19197011234"
        & x"146009A109AAC291C113E1E06B721BC9E22C303A1C9D933CAE2A9697A5C02973"
        & x"11529902CB9D90A5A317F0EB734020C1E0393A1C0E3BA311B13941A4D0B41764"
        & x"2052AC99CC9929A126B6F1E0712C40EBCE112B1C9D6AAC01A9005F0BD0271223"
        & x"202D9F9EAB920A0951FDFAE17C4920DECA29191DAD6E1F0D0C122039A1240929"
        & x"9C0F2E0D11A1990C1FEFCFEC696209DDD02A0C0CAB6C2C0F1A20011C2200B049"
        & x"CB9C3D1D30DA0BDF9FCFBFA950720BFABA0D1B0199491C290A1E1B1A53A0B332";
    -- ]]
    -- The plates' points: 4 chance bits, how far off the middle across and down (signed 6 each, 64 = a plate)
    -- [[ C_TPT
    constant C_TPT : std_logic_vector(0 to 4095) :=
        x"53F2ADFC0DF14F90F3F72C6D5DB3D073CDBCFF00EEBB3BFE3B840C12F1B1F4CF"
        & x"7441920694085FAEA0B3C174BF2FEDC2B2008E3DB0BE2BD2DD7BEBFFE17A1312"
        & x"23F8D334C40DCB4ED2B10E46518F8C0E5D4F1FC85DEFA145F43100B4D470ACB0"
        & x"6F8C522F8CAFB1326F0A1FF5007AFE361231D4352C90EC3EEDC4EC863F044ECE"
        & x"8D87CDD0AE0FF1730353D212CC43620641BE12F84D74CCCAAB7E62B78F133D87"
        & x"71814078102D2D424C868330FEB71C50D43ACF705FFE914AAFC23237A3D21C35"
        & x"6EB7B4D293D1EE33BDC27F8B72CA0E02EB4C2BB85D379DB234FE6E51444160C3"
        & x"4B858BCF22F9F47E3DC6CD3850ADE048DFAD7E883D068EFC2033E43F4106B3FF"
        & x"C4C0211150737DF182731CC5CEFB7FFF5FB8ECCD407ED03560838BD18F6F0B4B"
        & x"CD80B04B81AE6F0E5EF544F492BB7EF6B3CDC0706481BF05128E52D230060EF4"
        & x"FBD17DF4F3F26F8004F4B3121C72A045FEBB31C9AE74B102CE457D8A2BC95FC4"
        & x"F151DF0BE3FD3338217DEDCF8EC5B30ADC06AEB8F0539E771D4CB40DD3C623BD"
        & x"3CF3D0803E10934F7475A3BD8F8E92C20D0560C88D7C027B7BB44BF803FA2E49"
        & x"81906047CBFD6C40B0C1AD47A0889D07E176DD83710A4ECC43033E0A1E019449"
        & x"1B907B4FF2FE90ED3F02914CAF0411F32FCC4E6FFEF194F1D433612D6E860230"
        & x"3239CBCEA26E7EC4B44D1D8B210153FD2476EEC67C0A4D8804FD937403089D2E";
    -- ]]
    -- How far the cracks stand open by heat: the big ones 8, the small ones 8
    -- [[ C_TSH
    constant C_TSH : std_logic_vector(0 to 4095) :=
        x"0000000000000000000000000000000000000000000000000000000000000000"
        & x"0000000000000000000000000000000000000000000000000000000000000000"
        & x"0000000000000000000000000000010001000100010001000100010001000100"
        & x"0100010001000100020002000200020002000200020002000300030003000300"
        & x"0300030004000400040004000400050005000500060006010601070107010702"
        & x"08020803090309040A040A050B060B060C070C080D090E0A0F0A0F0B100C110D"
        & x"120E130F1310141115121614171519161A171B181C1A1D1B1F1C201E211F2320"
        & x"24222623272529262B282C292E2A302C322D342F363138323A343C353E374038"
        & x"423A453C473D493F4C414E4251445345564758495B4A5E4C604E634F66516953"
        & x"6C546F5672587559785B7B5C7E5E8160846187638A648D6690679369976A9A6C"
        & x"9D6DA06FA370A672A973AD75B076B377B679B97ABC7BBF7DC27EC57FC880CB82"
        & x"CD83D084D385D686D887DB88DD89E08AE28BE48CE68DE98EEB8EED8FEF90F091"
        & x"F291F492F592F793F894F994FA94FB95FC95FD95FD96FE96FE96FF96FF96FF96"
        & x"FF96FF96FF96FF96FF96FF96FF96FF96FF96FF96FF96FF96FF96FF96FF96FF96"
        & x"FF96FF96FF96FF96FF96FF96FF96FF96FF96FF96FF96FF96FF96FF96FF96FF96"
        & x"FF96FF96FF96FF96FF96FF96FF96FF96FF96FF96FF96FF96FF96FF96FF96FF96";
    -- ]]
    -- By heat (3) and distance (5: 16 single pixels, then 4 a step): glow 6 (44 = 1), edge 4, depth of the melt 6
    -- [[ C_TFA
    constant C_TFA : std_logic_vector(0 to 4095) :=
        x"1F4416CD12950E1D09E109A105A105610521052100E100E100A100A100A100A1"
        & x"1F4409E1052100A1006100610021002100210021002100210021002100210021"
        & x"23451ACD16950E1C0DE209A209A205620522052204E200E200A200A200A200A2"
        & x"23450DE2052200A2006200620022002200220022002200220022002200220022"
        & x"37452ECA2A9022151DDB19A015A311630D230D2308E308E308A304A304A304A3"
        & x"37451DDB0D2308A3046304630423042304230423042304230423042304230423"
        & x"5F4556C94A8C46103DD43597319B2D5F2922252420E41CE418A418A414A414A4"
        & x"5F453DD4292218A4106410641024102410241024102410241024102410241024"
        & x"87457EC8768B6E0E65D05D9355965158491B451E40E038E334A530A530A52CA5"
        & x"874565D0491B34A5286520652025202520252025202520252025202520252025"
        & x"AF46A2C89A8B920D85CF7D91799371556918651A5CDC58DE54A04CA248A544A6"
        & x"AF4685CF691854A0406634663026302630263026302630263026302630263026"
        & x"B347B2C9AE8BA60D9DCF95918D9385557D17751970DB68DD649F60A158A354A5"
        & x"B3479DCF7D17649F506640673427342734273427342734273427342734273427"
        & x"B347B2C9AE8BA60D9DCF95918D9385557D17791970DB6CDD649F60A15CA358A5"
        & x"B3479DCF7D17649F506740683428342834283428342834283428342834283428";
    -- ]]

    function f_r8(v : std_logic_vector) return t_r8 is
        variable r : t_r8;
    begin
        for i in 0 to 511 loop
            r(i) := v(8 * i to 8 * i + 7);
        end loop;
        return r;
    end function;

    function f_r8k(v : std_logic_vector) return t_r8k is
        variable r : t_r8k;
    begin
        for i in 0 to 1023 loop
            r(i) := v(8 * i to 8 * i + 7);
        end loop;
        return r;
    end function;

    function f_r16(v : std_logic_vector) return t_r16 is
        variable r : t_r16;
    begin
        for i in 0 to 255 loop
            r(i) := v(16 * i to 16 * i + 15);
        end loop;
        return r;
    end function;

    constant R_TM0 : t_r8  := f_r8(C_TM0);
    constant R_TM1 : t_r8  := f_r8(C_TM1);
    constant R_TM2 : t_r8  := f_r8(C_TM2);
    constant R_TM3 : t_r8  := f_r8(C_TM3);
    constant R_TS0 : t_r8k := f_r8k(C_TS0);
    constant R_TS1 : t_r8k := f_r8k(C_TS1);
    constant R_TPT : t_r16 := f_r16(C_TPT);
    constant R_TSH : t_r16 := f_r16(C_TSH);
    constant R_TFA : t_r16 := f_r16(C_TFA);

    signal s_rs_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_pmq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_acq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_stq  : std_logic_vector(31 downto 0) := (others => '0');
    signal s_rgq  : std_logic_vector(11 downto 0) := (others => '0');
    signal s_cpq  : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_rs  : signal is true;
    attribute no_rw_check of r_acc : signal is true;
    attribute no_rw_check of r_st  : signal is true;
    attribute no_rw_check of r_rg  : signal is true;
    attribute no_rw_check of r_cp  : signal is true;
    attribute no_rw_check of r_pm  : signal is true;
    attribute no_rw_check of r_ht  : signal is true;
    attribute no_rw_check of r_py  : signal is true;
    attribute no_rw_check of r_pu  : signal is true;
    attribute no_rw_check of r_pv  : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";   -- lines a frame: 1080 / 720 / 576 / 480
    signal s_il   : std_logic := '0';                       -- interlaced: half the lines a field
    signal s_slow : std_logic := '0';                       -- 24 .. 30 fields a second (else 50 / 60)
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_xe   : unsigned(10 downto 0) := to_unsigned(1991, 11);  -- s_x where the drawn line ends
    signal s_cvx  : unsigned(4 downto 0)  := to_unsigned(8, 5);      -- a cell's width and height in 1080-line pixels
    signal s_cvy  : unsigned(4 downto 0)  := to_unsigned(8, 5);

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
    signal s1_y, s2_y, s3_y, s4_y : unsigned(7 downto 0) := (others => '0');
    signal s5_l   : unsigned(7 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s_av   : std_logic_vector(7 downto 5) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '1');        -- the pixel at t5; runs on after the line, stops at 2047
    signal s_ln   : unsigned(10 downto 0) := (others => '0');        -- the active line, 0 at the top
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal r_row  : unsigned(7 downto 0) := (others => '0');         -- cell row of this line, and the line's place in it (0 .. 7)
    signal r_fy   : unsigned(2 downto 0) := (others => '0');
    signal r_fst, r_lst, r_top, r_lt4 : std_logic := '0';            -- first / last line of the row; row 0; rows 0 .. 3
    signal p_on   : std_logic := '0';                                -- a drawn pixel is at t(C_T - 1)
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_T) := (others => '0');

    -- cells coming in. Every value of cell c is worked out in the clocks after its last pixel: "q" = s_x(2 downto 0)
    signal s_h8   : unsigned(10 downto 0) := (others => '0');
    signal s_ac1  : unsigned(13 downto 0) := (others => '0');
    signal s_ca   : unsigned(13 downto 0) := (others => '0');
    signal c_g, c_w : unsigned(7 downto 0) := (others => '0');
    signal c_rl, c_rl2, s_acw : std_logic := '0';
    signal s_stf  : std_logic_vector(23 downto 0) := (others => '0');
    signal s_std  : std_logic_vector(23 downto 0) := (others => '0');
    signal s_stw  : std_logic := '0';
    signal s_hld  : std_logic := '0';
    signal x_a    : signed(12 downto 0) := (others => '0');
    signal x_b    : unsigned(5 downto 0) := (others => '0');
    signal x_p    : signed(18 downto 0);                             -- the product: two halves, added where it is used
    signal x_pl, x_ph : signed(15 downto 0) := (others => '0');
    signal x_s0, x_s1, x_r : unsigned(11 downto 0) := (others => '0');
    signal s_h1, s_h2 : unsigned(11 downto 0) := (others => '0');
    signal s_pl   : signed(12 downto 0) := (others => '0');
    signal s_gs   : signed(19 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := (others => '0');
    signal s_hv   : unsigned(11 downto 0) := to_unsigned(1720, 12);  -- the own scene (p_osc)
    signal s_twd  : unsigned(11 downto 0) := (others => '0');
    signal s_twa  : unsigned(9 downto 0) := (others => '0');
    signal s_twe, s_cwe : std_logic := '0';

    -- Osc and the own scene
    signal o_y    : unsigned(12 downto 0) := (others => '0');
    signal o_x, o_off, o_vx : unsigned(10 downto 0) := (others => '0');
    signal o_vy   : unsigned(8 downto 0) := (others => '0');
    signal o_a    : unsigned(7 downto 0);
    signal o_c    : unsigned(2 downto 0);                            -- which globe: its size
    signal o_dy2, o_sum : unsigned(14 downto 0) := (others => '0');
    signal o_ss   : unsigned(16 downto 0);
    signal o_in   : std_logic := '0';
    signal o_e    : unsigned(12 downto 0) := (others => '0');
    signal o_k    : signed(13 downto 0) := (others => '0');
    signal o_l    : unsigned(11 downto 0) := (others => '0');
    signal o_w0, o_w1, o_vt : unsigned(9 downto 0) := (others => '0');
    signal o_w2   : unsigned(10 downto 0) := (others => '0');
    signal o_w3   : unsigned(11 downto 0) := (others => '0');

    -- cells beyond a line
    signal s_thr  : unsigned(9 downto 0) := to_unsigned(128, 10);    -- the line, counted from the dark end or (s_inv) from the light end
    signal s_inv  : std_logic := '0';
    signal s_byd, s_smp : std_logic := '0';
    signal s_cnt  : unsigned(9 downto 0) := (others => '0');         -- stops at 512

    -- the processor
    signal c_run  : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(C_PMA - 1 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra : unsigned(C_PMA - 1 downto 0);
    signal c_xr   : std_logic_vector(1 downto 0) := "00";
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_q    : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal w_x, w_thr, w_low, w_g, w_b, w_sh, w_cam, w_lx, w_ly : std_logic;
    signal w_u0, w_fc, w_iy, w_pb, w_tx, w_sx, w_lo, w_pr, w_ka, w_pl : std_logic;

    -- what it hands out
    signal s_low  : unsigned(11 downto 0) := to_unsigned(512, 12);   -- the dark bound
    signal s_g    : unsigned(11 downto 0) := to_unsigned(364, 12);   -- gain x 256
    signal s_bc   : unsigned(5 downto 0) := to_unsigned(32, 6);      -- the step of the smoothing, x 64
    signal s_si   : unsigned(3 downto 0) := (others => '0');         -- its delay across: cells and pixels
    signal s_sf   : unsigned(2 downto 0) := (others => '0');
    signal s_nc   : unsigned(5 downto 0) := (others => '0');         -- 63 - camera strength
    signal s_lx, s_ly : signed(6 downto 0) := (others => '0');       -- the way to the moon, 36.6 = 1
    signal r_fc   : unsigned(14 downto 1) := (others => '0');        -- time, sixtieths of a second
    signal r_u0   : unsigned(15 downto 0) := (others => '0');        -- how far the crust has gone, 5.11 plates
    signal r_iy   : unsigned(15 downto 3) := (others => '0');        -- 2^21 / the plates' pitch
    signal r_pb   : unsigned(6 downto 0) := to_unsigned(46, 7);      -- the pitch x 9 / 32
    signal r_tx0, r_sx0 : unsigned(11 downto 0) := (others => '0');  -- where the slow tile and the skin start, 1/64 point
    signal r_lo   : signed(12 downto 0) := (others => '0');          -- the heat where rock starts to open, x 4096
    signal r_pr   : unsigned(7 downto 0) := (others => '0');         -- chance that a point of the memory cools a step, x 256
    signal s_ka   : unsigned(8 downto 0) := (others => '0');         -- the word of the colours it wants; 10 .. 23 of a set are rock
    signal s_kr, s_kh : std_logic;
    signal r_pa   : unsigned(8 downto 0) := (others => '1');         -- the palette entry it writes
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11
    signal s_flip : std_logic;                                       -- light and dark change places

    -- places. "q" = s_x(2 downto 0)
    signal rl, rl2, s_le : std_logic := '0';                         -- a line starts; one has been drawn
    signal r_yc   : unsigned(5 downto 0) := (others => '0');
    signal u_run  : unsigned(20 downto 0) := (others => '0');        -- plates, 5.16
    signal v_run  : unsigned(24 downto 0) := (others => '0');        -- plates, 5.20
    signal tx, txc : unsigned(11 downto 0) := (others => '0');       -- slow tile, 6.6 points; with the melt's own clock
    signal ty     : unsigned(14 downto 0) := (others => '0');        -- 5.10; x 8 = the stone's
    signal sax    : unsigned(12 downto 0) := (others => '0');        -- skin, 6.7 and 5.7 points
    signal say    : unsigned(11 downto 0) := (others => '0');
    signal sy     : unsigned(10 downto 0) := (others => '0');
    signal inx, iny : signed(11 downto 0) := (others => '0');
    signal wwx, wwy : unsigned(9 downto 0) := (others => '0');
    signal gx     : unsigned(9 downto 0) := (others => '0');         -- stone, 6.4 points; two pixels of it
    signal r_gi   : unsigned(4 downto 0) := to_unsigned(10, 5);

    -- the melt tile
    signal tc_x   : unsigned(11 downto 0) := (others => '0');
    signal tc_y   : unsigned(10 downto 0) := (others => '0');
    signal ta_e, ta_o : unsigned(4 downto 0) := (others => '0');
    signal tb_e, tb_o : unsigned(3 downto 0) := (others => '0');
    signal t_q0, t_q1, t_q2, t_q3 : std_logic_vector(7 downto 0) := (others => '0');
    signal t_m0, t_m1, t_m2, t_m3, t_b0, t_b2 : unsigned(3 downto 0) := (others => '0');
    signal t_fx   : unsigned(17 downto 0) := (others => '0');        -- between the points: three clocks of them, six of them
    signal t_fy   : unsigned(35 downto 0) := (others => '0');
    signal t_l0, t_h0, t_l2, t_h2 : signed(7 downto 0) := (others => '0');
    signal t_re, t_ro, t_r1, t_r2 : unsigned(9 downto 0) := (others => '0');
    signal t_dv   : signed(10 downto 0) := (others => '0');
    signal t_vl, t_vh : signed(13 downto 0) := (others => '0');
    signal t_r    : unsigned(9 downto 0) := (others => '0');         -- what it reads: 0 .. 960, nine clocks after its turn
    signal s_cw   : std_logic_vector(15 downto 0);                   -- a word of the colours
    signal k_sl   : unsigned(7 downto 0) := (others => '0');         -- the skin, stepped over four pixels
    signal k_ss   : signed(8 downto 0) := (others => '0');
    signal k_sk   : unsigned(9 downto 0) := (others => '0');

    -- the plates
    signal k_x1, k_y1 : unsigned(15 downto 0) := (others => '0');    -- 5.11
    signal k_x2, k_y2 : unsigned(13 downto 0) := (others => '0');    -- 4.10
    signal n_x, n_xa, n_xb, n_xc : unsigned(14 downto 0) := (others => '0');  -- 5.10
    signal n_y, n_ya, n_yb, n_yc : unsigned(13 downto 0) := (others => '0');  -- 4.10
    signal n_sz   : std_logic;
    signal n_i    : std_logic_vector(1 downto 0);
    signal n_c1x, n_c2x : unsigned(4 downto 0);
    signal n_c1y, n_c2y : unsigned(3 downto 0);
    signal n_a1, n_a2 : unsigned(7 downto 0);
    signal n_q1, n_f1, n_q2, n_f2 : std_logic_vector(15 downto 0) := (others => '0');
    signal n_rx, n_ry : signed(8 downto 0) := (others => '0');
    signal n_hx, n_hy : unsigned(9 downto 0) := (others => '0');
    signal n_lx, n_ly : signed(8 downto 0) := (others => '0');
    signal n_sx, n_sy : unsigned(9 downto 0) := (others => '0');
    signal n_d, n_m1, n_m2 : unsigned(10 downto 0) := (others => '0');
    signal n_i1, n_i2, n_h1, n_h2 : std_logic_vector(1 downto 0) := "00";
    signal n_id, n_p1, n_p2 : unsigned(3 downto 0) := (others => '0');
    signal n_o1, n_o2, n_oa, n_ob : std_logic := '0';
    signal n_ex, n_ey, n_e1x, n_e1y : signed(7 downto 0) := (others => '0');
    signal n_zx, n_zy, n_z1x, n_z1y : signed(11 downto 0) := (others => '0');
    signal n_ax, n_ay, n_mx, n_mn : unsigned(6 downto 0) := (others => '0');
    signal n_xg, n_dg : std_logic := '0';
    signal n_ln   : unsigned(7 downto 0) := (others => '0');
    signal n_rc, n_r2 : unsigned(6 downto 0) := (others => '0');
    signal n_rp   : signed(10 downto 0) := (others => '0');
    signal n_dr, n_d1, n_d2, a_a1, a_b1, a_a2, a_b2 : std_logic_vector(3 downto 0) := (others => '0');   -- down, across: minus; down, across: at all
    signal n_ma   : signed(13 downto 0) := (others => '0');
    signal n_mb   : signed(7 downto 0) := (others => '0');
    signal n_ml, n_mh : signed(17 downto 0) := (others => '0');
    signal n_p    : signed(21 downto 0);
    signal n_v    : signed(17 downto 0) := (others => '0');
    signal n_qq   : signed(13 downto 0) := (others => '0');
    signal n_e    : unsigned(9 downto 0) := (others => '0');
    signal n_wa, n_wb, a_wa, a_wb : std_logic_vector(9 downto 0) := (others => '0');       -- a plate: its nine chance bits, side of the ramp
    signal a_c1, a_c2 : signed(10 downto 0) := (others => '0');
    signal a_s1, a_s2 : signed(11 downto 0) := (others => '0');
    signal a_ac1, a_ac2 : signed(13 downto 0) := (others => '0');
    signal a_oa2, a_ob2 : std_logic := '0';

    -- the picture's cells and their heat. "f" = d_u(2 downto 0)
    signal d_u    : unsigned(10 downto 0) := (others => '0');
    signal d_ra   : unsigned(9 downto 0) := (others => '0');
    signal d_q1, d_qb : unsigned(11 downto 0) := (others => '0');
    signal d_a    : signed(12 downto 0) := (others => '0');
    signal d_b    : unsigned(6 downto 0) := (others => '0');
    signal d_pl   : signed(16 downto 0) := (others => '0');
    signal d_ph   : signed(15 downto 0) := (others => '0');
    signal d_p    : signed(19 downto 0);
    signal d_tn   : unsigned(11 downto 0) := (others => '0');
    signal h_hb, h_ha, h_ra : unsigned(10 downto 0) := (others => '0');
    signal h_q, h_0, h_1, h_dn, h_wd : std_logic_vector(3 downto 0) := (others => '0');
    signal h_we, h_rc, h_bo, h_gt : std_logic := '0';
    signal h_mn, h_mc : unsigned(8 downto 0) := (others => '0');
    signal h_st   : signed(9 downto 0) := (others => '0');
    signal h_ac   : unsigned(10 downto 0) := (others => '0');
    signal h_rn   : std_logic_vector(15 downto 0) := x"ACE1";
    signal h_t    : unsigned(11 downto 0) := (others => '0');
    signal h_d    : signed(13 downto 0) := (others => '0');
    signal h_x    : unsigned(11 downto 0) := (others => '0');
    signal h_oq, h_of : std_logic_vector(15 downto 0) := (others => '0');
    signal h_c1, h_c2 : signed(10 downto 0) := (others => '0');
    signal h_xc   : unsigned(8 downto 0) := (others => '0');
    signal h_1c, h_2c : signed(10 downto 0) := (others => '0');
    signal h_xs   : signed(9 downto 0) := (others => '0');
    signal h_1s, h_2s : signed(11 downto 0) := (others => '0');
    signal h_xa   : unsigned(11 downto 0) := (others => '0');
    signal h_1a, h_2a : signed(13 downto 0) := (others => '0');

    -- pixels
    signal e_a1, e_a2 : unsigned(9 downto 0) := (others => '0');
    signal e_w    : std_logic_vector(8 downto 0) := (others => '0');
    signal e_r1, e_r2, e_r1b, e_r2b, e_r81, e_r82, e_r83, e_r84 : std_logic_vector(3 downto 0) := (others => '0');
    signal e_d1, e_d2, e_dm : signed(11 downto 0) := (others => '0');
    signal e_mg   : unsigned(10 downto 0) := (others => '0');
    signal e_ml   : std_logic_vector(89 downto 82) := (others => '0');
    signal e_fa   : unsigned(7 downto 0) := (others => '0');
    signal e_fq, e_ff, e_f86 : std_logic_vector(15 downto 0) := (others => '0');
    signal e_be   : signed(7 downto 0) := (others => '0');
    signal e_bd   : std_logic := '0';
    signal e_ma   : signed(8 downto 0) := (others => '0');
    signal e_mb   : unsigned(4 downto 0) := (others => '0');
    signal e_pl   : signed(11 downto 0) := (others => '0');
    signal e_ph   : signed(10 downto 0) := (others => '0');
    signal e_x1   : unsigned(9 downto 0) := (others => '0');
    signal e_t1, e_t2 : signed(11 downto 0) := (others => '0');
    signal e_ow   : std_logic_vector(13 downto 0) := (others => '0');          -- t80 .. t86
    signal e_g87, e_g88, e_g89 : unsigned(5 downto 0) := (others => '0');
    signal e_pa   : unsigned(8 downto 0) := (others => '0');
    signal e_py, e_pu, e_pv : std_logic_vector(7 downto 0) := (others => '0');

    -- stone
    signal g_u    : unsigned(8 downto 0) := (others => '0');         -- 6.3 and 5.3 points
    signal g_v    : unsigned(7 downto 0) := (others => '0');
    signal g_m0, g_m1 : std_logic_vector(1 downto 0) := "00";
    signal g_fx1, g_fx2, g_fy1, g_fy2, g_fy3 : unsigned(2 downto 0) := (others => '0');
    signal g_a0, g_a1 : unsigned(9 downto 0);
    signal g_q0, g_q1, g_f0, g_f1 : std_logic_vector(7 downto 0) := (others => '0');
    signal g_l0, g_l1, g_b : signed(8 downto 0) := (others => '0');
    signal g_d    : signed(9 downto 0) := (others => '0');
    signal g_r, g_r1, g_r2 : signed(8 downto 0) := (others => '0');
    signal g_dv   : signed(9 downto 0) := (others => '0');
    signal g_s    : signed(8 downto 0) := (others => '0');           -- the light on the stone at t88

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- colour, Cb and Cr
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
                when 0 | 4 =>                                                  -- 480
                    s_vc <= "11"; s_wm1 <= to_unsigned(719, 11);  s_xe <= to_unsigned(791, 11);  s_cvx <= to_unsigned(16, 5); s_cvy <= to_unsigned(18, 5);
                when 8 | 12 =>                                                 -- 576
                    s_vc <= "10"; s_wm1 <= to_unsigned(719, 11);  s_xe <= to_unsigned(791, 11);  s_cvx <= to_unsigned(16, 5); s_cvy <= to_unsigned(15, 5);
                when 5 | 6 | 14 =>                                             -- 720p
                    s_vc <= "01"; s_wm1 <= to_unsigned(1279, 11); s_xe <= to_unsigned(1351, 11); s_cvx <= to_unsigned(12, 5); s_cvy <= to_unsigned(12, 5);
                when others =>                                                 -- 1080
                    s_vc <= "00"; s_wm1 <= to_unsigned(1919, 11); s_xe <= to_unsigned(1991, 11); s_cvx <= to_unsigned(8, 5);  s_cvy <= to_unsigned(8, 5);
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 | 1 | 2 | 10 => s_il <= '1';
                when others             => s_il <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 | 1 | 5 | 8 | 12 => s_slow <= '0';
                when others                                   => s_slow <= '1';   -- 24 .. 30 fields a second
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
    -- Input latch, field start, counters
    ---------------------------------------------------------------------------
    p_in : process(clk)
    begin
        if rising_edge(clk) then
            s1_y  <= unsigned(data_in.y(9 downto 2));
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
            s2_y  <= s1_y;
            s3_y  <= s2_y;
            s4_y  <= s3_y;
            s5_l  <= s4_y;
            s_av  <= s_av(6 downto 5) & g_avid;

            s_fld <= '0';
            if g_avid = '1' then
                s_nav <= (others => '0');
            elsif s_nav(10) = '0' then
                s_nav <= s_nav + 1;
                if s_nav = 1023 then
                    s_fld <= '1';
                end if;
            end if;

            if g_avid = '1' and s_av(5) = '0' then
                s_x <= (others => '0');
            elsif s_x /= 2047 then
                s_x <= s_x + 1;
            end if;
            if s_fld = '1' then
                s_ln <= (others => '0');
            elsif s_av(7) = '1' and s_av(6) = '0' then
                s_ln <= s_ln + 1;
            end if;

            -- the line's place in its row of cells, held until the next line starts
            if g_go = '1' then
                r_fst <= '0';
                r_lst <= '0';
                r_top <= '0';
                r_lt4 <= '0';
                if s_il = '1' then
                    r_row <= s_ln(9 downto 2);
                    r_fy  <= s_ln(1 downto 0) & '1';
                    if s_ln(1 downto 0) = 0 then r_fst <= '1'; end if;
                    if s_ln(1 downto 0) = 3 then r_lst <= '1'; end if;
                    if s_ln(9 downto 2) = 0 then r_top <= '1'; end if;
                    if s_ln(9 downto 4) = 0 then r_lt4 <= '1'; end if;
                else
                    r_row <= s_ln(10 downto 3);
                    r_fy  <= s_ln(2 downto 0);
                    if s_ln(2 downto 0) = 0 then r_fst <= '1'; end if;
                    if s_ln(2 downto 0) = 7 then r_lst <= '1'; end if;
                    if s_ln(10 downto 3) = 0 then r_top <= '1'; end if;
                    if s_ln(10 downto 5) = 0 then r_lt4 <= '1'; end if;
                end if;
            end if;

            -- the drawn line: as long as the one that came in, 73 clocks later
            if s_x = 71 then
                p_on <= '1';
            elsif s_x = s_xe then
                p_on <= '0';
            end if;
            p_av <= p_av(C_LAT - 2 downto C_T) & p_on;

            s_wp <= s_wp + 1;
        end if;
    end process;

    -- syncs: written at t2, read so that s_rs_q is t(C_LAT - 1)
    p_rrs : process(clk)
    begin
        if rising_edge(clk) then
            r_rs(to_integer(s_wp)) <= "0000000000000" & s2_fn & s2_vs & s2_hs;
            s_rs_q <= r_rs(to_integer(s_wp - (C_LAT - 4)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Osc: lit globes in three sizes, 512 pixels apart (one place in eight is empty), every other row half way
    -- between and drifting the other way, each in a soft hollow.
    -- Worked out once a cell; the square is made in p_src's multiplier (q = 0), dy's in blanking.
    -- o_l = the value of cell s_x(10 downto 3) from q = 6 on.
    -- The own scene, for K6 = 0: currents = the crests of 2 x noise - x + y, their strength led by a second noise, and in one of four of the
    -- lattice's places a round vent. s_hv = its value for p_src at q = 3.
    ---------------------------------------------------------------------------
    o_a <= o_vx(7 downto 0) when o_vx(8) = '1' else not o_vx(7 downto 0);         -- how far from the globe's middle
    -- the size: r^2 x 1, x 2 or x 4 (208, 147 or 104 pixels to the edge); r^2 = 16384 is open ground
    o_c <= o_y(9) & o_vx(10 downto 9);
    with to_integer(o_c) select o_ss <=
        "00" & o_sum                    when 0 | 5 | 7,
        '0' & o_sum & '0'               when 2 | 4,
        o_sum & "00"                    when 1 | 6,
        '1' & x"0000"                   when others;

    p_osc : process(clk)
        variable v_q  : unsigned(2 downto 0);
        variable v_du : unsigned(9 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_l  : signed(13 downto 0);
        variable v_n  : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            v_q := s_x(2 downto 0);
            if s_fld = '1' then
                o_y <= r_fc(14 downto 2);
            elsif s_av(7) = '1' and s_av(6) = '0' and r_lst = '1' then
                o_y <= o_y + s_cvy;
            end if;
            -- across; between the lines the same registers hold the way down
            if g_go = '1' then
                if s_vc(1) = '1' then o_x <= to_unsigned(240, 11); else o_x <= (others => '0'); end if;   -- (SD shows the middle)
                if o_y(9) = '1' then
                    o_off <= (unsigned'("000") - r_fc(11 downto 9)) & not r_fc(8 downto 1);
                else
                    o_off <= r_fc(11 downto 1);
                end if;
            elsif g_avid = '0' then
                o_x   <= o_y(10 downto 0);
                o_off <= (others => '0');
            elsif s_av(5) = '1' and v_q = 5 then
                o_x <= o_x + s_cvx;
            end if;
            o_vx <= o_x + o_off;

            if v_q = 2 then
                if s_av(5) = '1' then
                    o_sum <= o_dy2 + unsigned(x_p(14 downto 0));
                else
                    o_dy2 <= unsigned(x_p(14 downto 0));
                    o_vy  <= o_vx(8 downto 0);
                end if;
            end if;
            o_in <= '0';
            if o_ss(16 downto 6) < 169 then
                o_in <= '1';
            end if;
            v_du := resize(o_vx(8 downto 0), 10) + resize(o_vy, 10);
            o_e  <= shift_left(resize(v_du, 13), 2) + resize(v_du, 13);
            v_s  := o_ss(14 downto 3);
            if o_ss(16 downto 14) /= 0 then
                v_s := x"800";
            end if;
            -- inside: 3300 - r^2 / 32 - 5 (dx + dy); outside: r^2 / 32 - 900, flat from 256 pixels on
            if o_in = '1' then
                o_k <= signed(resize(v_s, 14)) + f_s(o_e);
                v_l := to_signed(5860, 14) - o_k;
            else
                o_k <= signed(resize(v_s, 14));
                v_l := o_k - 900;
            end if;
            if v_q = 5 and s_av(5) = '1' then
                o_l <= unsigned(v_l(11 downto 0));
            end if;

            -- the own scene: noises arrive at q = 4 and q = 0
            if v_q = 4 then
                o_w0 <= shift_left(t_r, 1) - o_x(9 downto 0);
            end if;
            o_w1 <= o_w0 + o_y(9 downto 0);
            v_n  := to_signed(578, 11) - f_s(o_sum(14 downto 5));
            o_vt <= unsigned(v_n(9 downto 0));
            if v_n < 160 or o_vx(10 downto 9) /= (o_y(9) & not o_y(9)) then
                o_vt <= to_unsigned(160, 10);
            end if;
            o_w2 <= ("00" & (o_w1(8 downto 0) xor (8 downto 0 => o_w1(9)))) + o_vt;
            if v_q = 0 then
                o_w3 <= (o_w2 & '0') + t_r(9 downto 2);
            end if;
            if o_w3(11 downto 10) = 0 then
                s_hv <= (others => '0');
            elsif o_w3(11 downto 9) = 2 then
                s_hv <= o_w3(8 downto 0) & "000";
            else
                s_hv <= (others => '1');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Cells. A cell's last pixel is at t5 in the clock before q = 0. On the last line of its row:
    --   q = 1 (cell + 1)   V1 += b (mean - V1)        4  V2 += b (V1 - V2)        7  H1 += b (V2 - H1)
    --   q = 2 (cell + 2)   H2 += b (H1 - H2)          5  (H2 - low) x gain, two halves
    --   q = 3 (cell + 3)   own scene + camera strength (.. - own scene)            7  into the ring
    -- Results are in x_r three clocks after the step. The first row / column starts at its own value. The two steps
    -- across are late by s_si cells and s_sf pixels: the ring's column is that much smaller, and the way out reads
    -- s_sf pixels further on; the line's last value goes on in until the last columns have come out.
    -- The ring's address is column + 3 (so 0 .. 2 can stand for "left of the picture").
    ---------------------------------------------------------------------------
    p_racc : process(clk)
    begin
        if rising_edge(clk) then
            if s_acw = '1' then
                r_acc(to_integer(c_g)) <= "00" & std_logic_vector(s_ca);
            end if;
            s_acq <= r_acc(to_integer(c_g));
        end if;
    end process;

    p_rst : process(clk)
    begin
        if rising_edge(clk) then
            if s_stw = '1' then
                r_st(to_integer(c_w)) <= x"00" & s_std;
            end if;
            s_stq <= r_st(to_integer(c_g));
        end if;
    end process;

    p_rrg : process(clk)
    begin
        if rising_edge(clk) then
            if s_twe = '1' then
                r_rg(to_integer(s_twa)) <= std_logic_vector(s_twd);
            end if;
            s_rgq <= r_rg(to_integer(d_ra));
        end if;
    end process;

    p_rcp : process(clk)
    begin
        if rising_edge(clk) then
            if s_cwe = '1' then
                r_cp(to_integer(d_ra(7 downto 0))) <= "0000" & std_logic_vector(d_q1);
            end if;
            s_cpq <= r_cp(to_integer(d_ra(7 downto 0)));
        end if;
    end process;

    x_p <= shift_left(resize(x_ph, 19), 3) + x_pl;

    p_src : process(clk)
        variable v_q  : unsigned(2 downto 0);
        variable v_c, v_t, v_s : unsigned(11 downto 0);
        variable v_ld : std_logic;
        variable v_r  : signed(13 downto 0);
        variable v_w  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            v_q := s_x(2 downto 0);

            -- the cell's sum: eight pixels, then the lines above
            if v_q = 0 then
                s_h8 <= resize(s5_l, 11);
            else
                s_h8 <= s_h8 + s5_l;
            end if;
            if r_fst = '1' then
                s_ac1 <= (others => '0');
            else
                s_ac1 <= unsigned(s_acq(13 downto 0));
            end if;
            s_acw <= '0';
            if v_q = 0 then
                c_rl  <= s_av(6);
                c_rl2 <= c_rl;
                if s_av(6) = '1' then
                    s_ca  <= s_ac1 + s_h8;
                    s_acw <= '1';
                end if;
            end if;
            if v_q = 3 then
                c_w <= c_g;
                if s_av(5) = '1' then
                    c_g <= s_x(10 downto 3);
                end if;
            end if;
            s_stf <= s_stq(23 downto 0);
            if g_go = '1' then
                s_hld <= '1';
            elsif s_x = 18 then
                s_hld <= '0';
            end if;

            -- one subtract, one multiply, one add
            if s_sw(4) = '1' then
                v_c := o_l;
            elsif s_il = '1' then
                v_c := s_ca(12 downto 1);
            else
                v_c := s_ca(13 downto 2);
            end if;
            v_ld := '0';
            v_t  := x_r;
            case to_integer(v_q) is
                when 0      => v_t := resize(o_a, 12); v_s := (others => '0');
                when 1      => v_t := v_c;  v_s := unsigned(s_stf(11 downto 0)); v_ld := r_top;
                when 2      => v_s := s_h2; v_ld := s_hld;
                when 3      => v_t := s_hv; v_s := s_w;
                when 4      => v_s := unsigned(s_stf(23 downto 12)); v_ld := r_top;
                when 5      => v_s := s_low;
                when others => v_s := s_h1; v_ld := s_hld;
            end case;
            if v_ld = '1' then
                v_s := v_t;
            end if;
            if v_q /= 6 then
                x_a <= f_s(v_t) - f_s(v_s);
            end if;
            case to_integer(v_q) is
                when 0      => x_b <= o_a(7 downto 2);
                when 3      => x_b <= s_nc;
                when 5      => x_b <= s_g(5 downto 0);
                when 6      => x_b <= s_g(11 downto 6);
                when others => x_b <= s_bc;
            end case;
            x_s0 <= v_s;
            x_s1 <= x_s0;
            x_pl <= f_mul(x_a, x_b(2 downto 0));
            x_ph <= f_mul(x_a, x_b(5 downto 3));
            v_r  := signed(unsigned'('0' & x_s1 & '1')) + x_p(18 downto 5);
            x_r  <= unsigned(v_r(12 downto 1));

            -- where the results go
            s_stw <= '0';
            case to_integer(v_q) is
                when 2 => s_h1 <= x_r;
                when 4 => s_std(11 downto 0) <= std_logic_vector(x_r);
                when 5 => s_h2 <= x_r;
                when 7 => s_std(23 downto 12) <= std_logic_vector(x_r);
                          s_stw <= c_rl and r_lst;
                when others => null;
            end case;

            -- level, light or dark
            if v_q = 7 then
                s_pl <= x_p(18 downto 6);
            end if;
            if v_q = 0 then
                s_gs <= resize(s_pl, 20) + resize(x_p, 20);
            end if;
            if s_gs(19) = '1' then
                v_w := (others => '0');
            elsif s_gs(18 downto 14) /= "00000" then
                v_w := (others => '1');
            else
                v_w := unsigned(s_gs(13 downto 2));
            end if;
            if v_q = 1 then
                s_w <= v_w xor (11 downto 0 => s_flip);
            end if;

            -- into the ring
            s_twe <= '0';
            if v_q = 6 then
                s_twd <= x_r;
                s_twa <= r_row(1 downto 0) & (s_x(10 downto 3) - s_si);
                s_twe <= r_lst;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Levels: how many cells of the smoothed picture lie beyond a line. The processor reads the count after the field and sets the next line.
    ---------------------------------------------------------------------------
    p_srv : process(clk)
    begin
        if rising_edge(clk) then
            s_smp <= '0';
            if s_x(2 downto 0) = 5 then
                s_smp <= c_rl2 and r_lst;
            end if;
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
                when 4      => c_in <= '0' & registers_in(4) & "00000";
                when 5      => c_in <= '0' & registers_in(5) & "00000";
                when 6      => c_in <= (others => '0');                                              -- the rock's colours start here (x 8)
                               if r_pa(8 downto 7) /= "11" then
                                   if s_sw(3) = '0' then    c_in(7 downto 0) <= "10100000";
                                   elsif s_sw(2) = '1' then c_in(7 downto 0) <= "01111000";
                                   else                     c_in(7 downto 0) <= "01010000"; end if;
                               end if;
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= "000000" & std_logic_vector(s_cnt);
                when 9      => c_in <= "000000" & (not s_vc(1) and not s_vc(0)) & (not s_vc(1) and s_vc(0)) & s_vc(1) & "0000000";
                when 10     => c_in <= x"000" & "00" & s_vc;
                when 11     => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 12     => c_in <= '0' & s_cw(15 downto 10) & s_cw(15 downto 10) & "000";
                when 13     => c_in <= s_cw(9) & s_cw(9 downto 5) & "000" & s_kh & '0' & s_kh & "0000";  -- (x 1024; the rock's x 256; half a step up)
                               if s_kr = '1' then c_in(15 downto 8) <= (15 downto 12 => s_cw(9)) & s_cw(8 downto 5); end if;
                when 14     => c_in <= s_cw(4) & s_cw(4 downto 0) & "000" & s_kh & '0' & s_kh & "0000";
                               if s_kr = '1' then c_in(15 downto 8) <= (15 downto 12 => s_cw(4)) & s_cw(3 downto 0); end if;
                when others => c_in <= s_cw;
            end case;

            c_we <= '0';
            c_ow <= '0';
            c_ex <= '0';
            if s_fld = '1' then
                c_run <= '1';
                c_ph  <= "00";
                c_pc  <= (others => '0');
                c_cnt <= (others => '0');
                c_mu  <= '0';
            elsif c_run = '1' then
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
            elsif c_ex = '1' or (c_mu = '1' and c_q(0) = '1' and c_cnt(5 downto 1) /= 0) then
                if c_ir(12) = '0' and c_mu = '0' then
                    c_a <= resize(signed(c_m), 17);
                else
                    c_a <= v_s(17 downto 1);
                end if;
            end if;
            if c_ph = 3 then
                c_q <= unsigned(c_a(15 downto 0));
            elsif c_cnt(0) = '1' then
                c_q <= c_a(0) & c_q(15 downto 1);
            end if;
        end if;
    end process;

    -- what it hands out (.out)
    w_x   <= c_ow and c_ir(8) and c_ir(4);
    w_thr <= c_ow and c_ir(8) and c_ir(3);
    w_low <= c_ow and c_ir(8) and c_ir(2);
    w_g   <= c_ow and c_ir(8) and c_ir(1);
    w_b   <= c_ow and c_ir(8) and c_ir(0);
    w_sh  <= c_ow and c_ir(7) and c_ir(4);
    w_cam <= c_ow and c_ir(7) and c_ir(3);
    w_lx  <= c_ow and c_ir(7) and c_ir(2);
    w_ly  <= c_ow and c_ir(7) and c_ir(1);
    w_u0  <= c_ow and c_ir(7) and c_ir(0);
    w_fc  <= c_ow and c_ir(6) and c_ir(4);
    w_iy  <= c_ow and c_ir(6) and c_ir(3);
    w_pb  <= c_ow and c_ir(6) and c_ir(2);
    w_tx  <= c_ow and c_ir(6) and c_ir(1);
    w_sx  <= c_ow and c_ir(6) and c_ir(0);
    w_lo  <= c_ow and c_ir(5) and c_ir(4);
    w_pr  <= c_ow and c_ir(5) and c_ir(3);
    w_ka  <= c_ow and c_ir(5) and c_ir(2);
    w_pl  <= c_ow and c_ir(5) and c_ir(1);

    s_kh  <= not (s_ka(5) or (s_ka(4) and s_ka(3)));                            -- a stop's colour, not a glow's
    s_kr  <= not s_ka(5) and ((s_ka(4) and not s_ka(3)) or (not s_ka(4) and s_ka(3) and (s_ka(2) or s_ka(1))));

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x   = '1' then c_xr  <= std_logic_vector(c_a(1 downto 0)); end if;
            if w_low = '1' then s_low <= unsigned(c_a(14 downto 3)); end if;
            if w_g   = '1' then s_g   <= unsigned(c_a(15 downto 4)); end if;
            if w_b   = '1' then s_bc  <= unsigned(c_a(14 downto 9)); end if;
            if w_sh  = '1' then s_si  <= unsigned(c_a(14 downto 11)); s_sf <= unsigned(c_a(10 downto 8)); end if;
            if w_cam = '1' then s_nc  <= not unsigned(c_a(14 downto 9)); end if;
            if w_lx  = '1' then s_lx  <= c_a(15 downto 9); end if;
            if w_ly  = '1' then s_ly  <= c_a(15 downto 9); end if;
            if w_u0  = '1' then r_u0  <= unsigned(c_a(15 downto 0)); end if;
            if w_fc  = '1' then r_fc  <= unsigned(c_a(14 downto 1)); end if;
            if w_iy  = '1' then r_iy  <= unsigned(c_a(15 downto 3)); end if;
            if w_pb  = '1' then r_pb  <= unsigned(c_a(14 downto 8)); end if;
            if w_tx  = '1' then r_tx0 <= unsigned(c_a(15 downto 4)); end if;
            if w_sx  = '1' then r_sx0 <= unsigned(c_a(11 downto 0)); end if;
            if w_lo  = '1' then r_lo  <= c_a(15 downto 3); end if;
            if w_pr  = '1' then r_pr  <= unsigned(c_a(11 downto 4)); end if;
            if w_ka  = '1' then s_ka  <= unsigned(c_a(2 downto 0)) & unsigned(c_a(8 downto 3)); end if;
            if w_ka = '1' and c_a(14) = '1' then
                r_pa <= (others => '1');
            elsif w_pl = '1' and c_xr = "00" then
                r_pa <= r_pa - 1;
            end if;
            if s_fld = '1' then
                s_sw <= registers_in(6)(4 downto 0);
            end if;
        end if;
    end process;

    s_flip <= s_sw(0);

    ---------------------------------------------------------------------------
    -- Where things are read. Down: after every line, in eighths of a pixel of the 1080-line picture. Across: four pixels of it at a time.
    ---------------------------------------------------------------------------
    p_crd : process(clk)
        variable v_q : unsigned(2 downto 0);
    begin
        if rising_edge(clk) then
            v_q := s_x(2 downto 0);
            rl   <= g_go;
            rl2  <= rl;
            s_le <= p_av(C_LAT - 1) and not p_av(C_LAT - 2);
            if s_fld = '1' then
                v_run <= (others => '0');
                ty    <= (others => '0');
                sy    <= (others => '0');
                r_yc  <= (others => '0');
            elsif s_le = '1' then
                if s_il = '1' then r_yc <= s_cvy & '0'; else r_yc <= '0' & s_cvy; end if;
            elsif r_yc /= 0 then
                r_yc  <= r_yc - 1;
                v_run <= v_run + r_iy(15 downto 4);
                ty    <= ty + 5;
                sy    <= sy + 1;
            end if;

            if rl = '1' then
                u_run <= r_u0 & "00000";
                tx    <= r_tx0;
            elsif v_q(2) = '0' and (v_q(1) = '0' or (v_q(0) = '0' and s_vc /= "00") or s_vc(1) = '1') then
                u_run <= u_run + r_iy;
                tx    <= tx + 10;
            end if;
            txc <= tx + r_fc(13 downto 2);
            -- the skin: every four pixels, bent by the warp
            if rl = '1' then
                sax <= r_sx0 & '0';
                say <= sy & '0';
                inx <= (others => '0');
                iny <= (others => '0');
                wwx <= (others => '0');
                wwy <= (others => '0');
            else
                if v_q(1 downto 0) = 0 then
                    sax <= sax + unsigned(resize(inx, 13));
                    say <= say + unsigned(iny);
                end if;
                if v_q = 6 then
                    inx <= resize(f_s(t_r) - f_s(wwx), 12) + f_s(s_cvx & "000");
                    wwx <= t_r;
                end if;
                if v_q = 7 then
                    iny <= resize(f_s(t_r) - f_s(wwy), 12);
                    wwy <= t_r;
                end if;
            end if;
            -- the stone: every two pixels
            if rl = '1' then
                gx <= r_tx0(8 downto 0) & '0';
            elsif s_x(0) = '1' then
                gx <= gx + r_gi;
            end if;
            case s_vc is
                when "00"   => r_gi <= to_unsigned(10, 5);
                when "01"   => r_gi <= to_unsigned(15, 5);
                when others => r_gi <= to_unsigned(20, 5);
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The melt tile, one smooth reading a clock (between points by 3 t^2 - 2 t^3). In turn (q):
    --   0, 4  skin      1, 2  wander across, down      3, 7  the own scene's two noises      5, 6  warp across, down
    -- The place goes in at q, t_r has the result nine clocks on: 1, 5 skin   2, 3 wander   4, 0 noises   6, 7 warp.
    -- In vertical blanking the processor reads its colours here.
    ---------------------------------------------------------------------------
    p_tm0 : process(clk) begin if rising_edge(clk) then t_q0 <= R_TM0(to_integer(tb_e & ta_e)); end if; end process;
    p_tm1 : process(clk) begin if rising_edge(clk) then t_q1 <= R_TM1(to_integer(tb_e & ta_o)); end if; end process;
    p_tm2 : process(clk) begin if rising_edge(clk) then t_q2 <= R_TM2(to_integer(tb_o & ta_e)); end if; end process;
    p_tm3 : process(clk) begin if rising_edge(clk) then t_q3 <= R_TM3(to_integer(tb_o & ta_o)); end if; end process;
    s_cw <= t_q0(7 downto 4) & t_q1(7 downto 4) & t_q2(7 downto 4) & t_q3(7 downto 4);

    p_tile : process(clk)
        variable v_q : unsigned(2 downto 0);
        variable v_d : signed(4 downto 0);
        variable v_t : signed(17 downto 0);
    begin
        if rising_edge(clk) then
            v_q := s_x(2 downto 0);
            case to_integer(v_q) is
                when 0 | 4 =>
                    tc_x <= sax(12 downto 1);
                    tc_y <= say(11 downto 1);
                when 1 | 2 =>
                    tc_x <= (tx(11) xor v_q(1)) & tx(10 downto 0);
                    tc_y <= ty(14 downto 4);
                when 5 | 6 =>
                    tc_x <= (txc(11) xor v_q(1)) & txc(10 downto 0);
                    tc_y <= (not ty(14)) & ty(13 downto 4);
                when others =>
                    tc_x <= v_q(2) & "01" & o_x(10 downto 2);
                    tc_y <= (o_y(12) xor v_q(2)) & o_y(11 downto 2);
            end case;
            -- + 1: the four points round it
            if s_nav(10) = '1' then
                ta_e <= s_ka(4 downto 0);
                ta_o <= s_ka(4 downto 0);
                tb_e <= s_ka(8 downto 5);
                tb_o <= s_ka(8 downto 5);
            else
                ta_e <= tc_x(11 downto 7) + ("0000" & tc_x(6));
                ta_o <= tc_x(11 downto 7);
                tb_e <= tc_y(10 downto 7) + ("000" & tc_y(6));
                tb_o <= tc_y(10 downto 7);
            end if;
            t_fx <= t_fx(11 downto 0) & f_ss(tc_x(5 downto 0), tc_x(6));
            t_fy <= t_fy(29 downto 0) & f_ss(tc_y(5 downto 0), tc_y(6));
            -- + 3
            t_m0 <= unsigned(t_q0(3 downto 0));
            t_m1 <= unsigned(t_q1(3 downto 0));
            t_m2 <= unsigned(t_q2(3 downto 0));
            t_m3 <= unsigned(t_q3(3 downto 0));
            -- + 4, + 5: along both rows
            v_d  := f_s(t_m1) - f_s(t_m0);
            t_l0 <= f_mul(v_d, t_fx(14 downto 12));
            t_h0 <= f_mul(v_d, t_fx(17 downto 15));
            t_b0 <= t_m0;
            v_d  := f_s(t_m3) - f_s(t_m2);
            t_l2 <= f_mul(v_d, t_fx(14 downto 12));
            t_h2 <= f_mul(v_d, t_fx(17 downto 15));
            t_b2 <= t_m2;
            t_re <= unsigned(signed(t_b0 & "000000") + resize(t_l0, 10) + shift_left(resize(t_h0, 10), 3));
            t_ro <= unsigned(signed(t_b2 & "000000") + resize(t_l2, 10) + shift_left(resize(t_h2, 10), 3));
            -- + 6 .. + 8: from row to row
            t_dv <= f_s(t_ro) - f_s(t_re);
            t_r1 <= t_re;
            t_vl <= f_mul(t_dv, t_fy(32 downto 30));
            t_vh <= f_mul(t_dv, t_fy(35 downto 33));
            t_r2 <= t_r1;
            v_t  := resize(t_vl, 18) + shift_left(resize(t_vh, 18), 3);
            t_r  <= t_r2 + unsigned(v_t(15 downto 6));

            -- the skin, stepped over four pixels
            if rl = '1' then
                k_sl <= (others => '0');
                k_ss <= (others => '0');
                k_sk <= (others => '0');
            else
                k_sk <= unsigned(signed(k_sk) + resize(k_ss, 10));
                if v_q(1 downto 0) = 1 then
                    k_ss <= f_s(t_r(9 downto 2)) - f_s(k_sl);
                    k_sl <= t_r(9 downto 2);
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The plates. On every eighth pixel, for the big ones and, four clocks behind, the small ones (.4 of the size):
    --   the place, moved by the wander; four points (this cell's and its neighbours'), the nearest two kept
    --   e = second - first, z = first + second as seen from the place: e.z x .53 / |e| = how far to the crack between them (far from it, e.z x .49)
    -- and from node to node a ramp. Where the nearest plate has changed the next value counts the other way, so the ramp runs through nothing
    -- where the crack is. n_oa, n_ob = which way a plate counts.
    ---------------------------------------------------------------------------
    n_sz  <= s_x(2) xor (s_x(1) or s_x(0));
    n_c1x <= n_x(14 downto 10) + ("0000" & not s_x(0));
    n_c1y <= n_y(13 downto 10) + ("000" & not (s_x(1) xor s_x(0)));
    n_a1  <= f_pt(n_c1x, n_c1y, n_sz);
    n_i   <= n_i1 when s_x(1 downto 0) = 3 else n_h2;
    n_c2x <= n_xc(14 downto 10) + ("0000" & n_i(0));
    n_c2y <= n_yc(13 downto 10) + ("000" & n_i(1));
    n_a2  <= f_pt(n_c2x, n_c2y, n_sz);

    p_pt1 : process(clk) begin if rising_edge(clk) then n_q1 <= R_TPT(to_integer(n_a1)); end if; end process;
    p_pt2 : process(clk) begin if rising_edge(clk) then n_q2 <= R_TPT(to_integer(n_a2)); end if; end process;

    n_p <= shift_left(resize(n_mh, 22), 4) + n_ml;

    p_plate : process(clk)
        variable v_q  : unsigned(2 downto 0);
        variable v_c  : std_logic_vector(1 downto 0);
        variable v_px, v_py : signed(7 downto 0);
        variable v_e  : unsigned(13 downto 0);
        variable v_w  : unsigned(2 downto 0);
        variable v_r  : signed(7 downto 0);
        variable v_t  : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            v_q := s_x(2 downto 0);
            v_c := (v_q(1) xor v_q(0)) & not v_q(0);                           -- which of the four: down, across
            if v_q = 2 then
                k_x1 <= u_run(20 downto 5) + t_r;
            end if;
            if v_q = 3 then
                k_y1 <= v_run(24 downto 9) + t_r;
                k_x2 <= k_x1(13 downto 0) + k_x1(15 downto 2);
            end if;
            if v_q = 4 then
                k_y2 <= k_y1(13 downto 0) + k_y1(15 downto 2);
                n_x  <= k_x1(15 downto 1);
                n_y  <= k_y1(14 downto 1);
            elsif v_q = 0 then
                n_x  <= '0' & k_x2;
                n_y  <= k_y2;
            end if;
            if v_q(1 downto 0) = 2 then
                n_xa <= n_x;  n_ya <= n_y;
                n_xb <= n_xa; n_yb <= n_ya;
                n_xc <= n_xb; n_yc <= n_yb;
            end if;

            -- how far is each (squares / 32)
            n_f1 <= n_q1;
            n_rx <= (f_pos(n_f1(11 downto 6), v_c(0)) & '0') - f_s(n_xa(9 downto 3));
            n_ry <= (f_pos(n_f1(5 downto 0),  v_c(1)) & '0') - f_s(n_ya(9 downto 3));
            n_hx <= f_sqh(n_rx(8 downto 4)) & f_sql(n_rx(3 downto 0));
            n_hy <= f_sqh(n_ry(8 downto 4)) & f_sql(n_ry(3 downto 0));
            n_lx <= f_mul(n_rx(8 downto 4), unsigned(n_rx(3 downto 0)));
            n_ly <= f_mul(n_ry(8 downto 4), unsigned(n_ry(3 downto 0)));
            n_sx <= n_hx + unsigned(resize(n_lx, 10));
            n_sy <= n_hy + unsigned(resize(n_ly, 10));
            n_d  <= ('0' & n_sx) + n_sy;
            if v_q(1 downto 0) = 3 then
                n_m1 <= n_d;
                n_i1 <= "00";
                n_m2 <= (others => '1');
                n_h1 <= n_i1;                                                 -- the last one's result
                n_h2 <= n_i2;
                n_id <= n_c2y(1 downto 0) & n_c2x(1 downto 0);
            elsif n_d < n_m1 then
                n_m1 <= n_d;
                n_i1 <= v_c;
                n_m2 <= n_m1;
                n_i2 <= n_i1;
            elsif n_d < n_m2 then
                n_m2 <= n_d;
                n_i2 <= v_c;
            end if;

            -- the two once more: e and z
            n_f2 <= n_q2;
            if v_q(1 downto 0) = 1 then
                v_c := n_h1;
            else
                v_c := n_h2;
            end if;
            v_px := f_pos(n_f2(11 downto 6), v_c(0));
            v_py := f_pos(n_f2(5 downto 0),  v_c(1));
            if v_q(1 downto 0) = 1 then
                n_e1x <= v_px;
                n_e1y <= v_py;
                n_z1x <= resize(v_px & "000", 12) - f_s(n_xc(9 downto 0));
                n_z1y <= resize(v_py & "000", 12) - f_s(n_yc(9 downto 0));
            elsif v_q(1 downto 0) = 2 then
                n_ex  <= v_px - n_e1x;
                n_ey  <= v_py - n_e1y;
                n_zx  <= n_z1x + resize(v_px & "000", 12);
                n_zy  <= n_z1y + resize(v_py & "000", 12);
            end if;
            -- |e| and which way it points, one of eight
            n_ax <= unsigned(n_ex(6 downto 0) xor (6 downto 0 => n_ex(7)));
            n_ay <= unsigned(n_ey(6 downto 0) xor (6 downto 0 => n_ey(7)));
            if n_ax > n_ay then
                n_mx <= n_ax; n_mn <= n_ay; n_xg <= '1';
            else
                n_mx <= n_ay; n_mn <= n_ax; n_xg <= '0';
            end if;
            n_ln <= ('0' & n_mx) + n_mn(6 downto 1);
            n_dg <= '0';
            if (n_mn & '0') >= ('0' & n_mx) then
                n_dg <= '1';
            end if;
            if v_q(1 downto 0) = 2 then
                n_dr <= n_ey(7) & n_ex(7) & (n_dg or not n_xg) & (n_dg or n_xg);
            end if;
            n_rc <= f_rl(n_ln(7 downto 2));
            -- the further from the crack the less the length counts: nothing jumps where another plate becomes the second nearest
            v_w  := unsigned(n_v(13 downto 11));
            if n_v(17) = '1' then
                v_w := "000";
            elsif n_v(16 downto 14) /= 0 then
                v_w := "111";
            end if;
            n_rp <= f_mul(to_signed(28, 8) - f_s(n_rc), v_w);
            v_r  := f_s(n_rc) + n_rp(10 downto 3);
            n_r2 <= unsigned(v_r(6 downto 0));

            -- the multiplier: e.z in two parts, x .53 / |e|, x the pitch
            case to_integer(v_q(1 downto 0)) is
                when 3      => n_ma <= resize(n_zx, 14);    n_mb <= n_ex;
                when 0      => n_ma <= resize(n_zy, 14);    n_mb <= n_ey;
                when 1      => n_ma <= n_v(16 downto 3);    n_mb <= f_s(n_r2);
                when others => n_ma <= n_qq;                n_mb <= f_s(r_pb);
            end case;
            n_ml <= f_mul(n_ma, unsigned(n_mb(3 downto 0)));
            n_mh <= f_muls(n_ma, n_mb(7 downto 4));
            case to_integer(v_q(1 downto 0)) is
                when 1      => n_v  <= n_p(17 downto 0);
                when 2      => n_v  <= n_v + n_p(17 downto 0);
                when 3      => n_qq <= n_p(19 downto 6);
                when others =>                                                -- big: 1/8 pixel, small: 1/10
                    if v_q(2) = '0' then
                        v_e := unsigned(n_p(20 downto 7));
                    else
                        v_e := unsigned(n_p(21 downto 8));
                    end if;
                    if n_p(21) = '1' then
                        n_e <= (others => '0');
                    elsif v_e(12 downto 10) /= 0 or v_e(9 downto 7) = 7 then
                        n_e <= to_unsigned(895, 10);
                    else
                        n_e <= v_e(9 downto 0);
                    end if;
            end case;

            -- which way they count
            if v_q = 0 then
                n_p1 <= n_id;
                if n_id /= n_p1 then n_o1 <= not n_o1; end if;
            end if;
            if v_q = 4 then
                n_p2 <= n_id;
                if n_id /= n_p2 then n_o2 <= not n_o2; end if;
            end if;
            if s_x(10 downto 3) = 3 then                                        -- every line anew: a still crust is the same in every field
                n_o1 <= '0';
                n_o2 <= '0';
            end if;
            if v_q = 1 then
                n_wa <= n_f2(15 downto 12) & n_f2(8 downto 6) & n_f2(1 downto 0) & n_o1;
                n_wb <= n_wa;
                n_d1 <= n_dr;
            end if;
            if v_q = 5 then
                n_oa <= n_o2;
                n_ob <= n_oa;
                n_d2 <= n_dr;
            end if;

            -- the ramps, eight steps from node to node
            if rl = '1' then
                a_c1  <= (others => '0');
                a_s1  <= (others => '0');
                a_ac1 <= (others => '0');
                a_c2  <= (others => '0');
                a_s2  <= (others => '0');
                a_ac2 <= (others => '0');
            else
                a_ac1 <= a_ac1 + resize(a_s1, 14);
                a_ac2 <= a_ac2 + resize(a_s2, 14);
                if v_q = 1 then
                    v_t  := signed('0' & n_e) xor (10 downto 0 => n_wb(0));
                    a_s1 <= resize(v_t, 12) - resize(a_c1, 12);
                    a_c1 <= v_t;
                    a_wb <= n_wb;
                    a_wa <= a_wb;
                    a_b1 <= n_d1;
                    a_a1 <= a_b1;
                end if;
                if v_q = 5 then
                    v_t  := signed('0' & n_e) xor (10 downto 0 => n_ob);
                    a_s2 <= resize(v_t, 12) - resize(a_c2, 12);
                    a_c2 <= v_t;
                    a_ob2 <= n_ob;
                    a_oa2 <= a_ob2;
                    a_b2 <= n_d2;
                    a_a2 <= a_b2;
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Heat. d_u(10 downto 3) = the column being fetched + 3 (its place in the ring).
    --   f = 6 .. 1   the brightness d_tn of the cell between two rows of the ring
    --   the memory: every fourth cell across and down (4 u - 1, 4 v + 1), read back smoothly in both directions: h_ac = its heat at that cell.
    --   On the line that goes through a row of its points each becomes the larger of itself, a step cooler now and then, and the picture
    --   f = 2 .. 5   heat = the larger of the two, less the bound where rock starts to open
    --   f = 6 .. 4   how far the cracks stand open there (table x pitch)     5   eight steps from the last cell to this one
    -- Multiplier: loaded at f = 7 (between the rows), 4 (between the memory's rows), 1 and 2 (the openings).
    ---------------------------------------------------------------------------
    d_p <= shift_left(resize(d_ph, 20), 4) + d_pl;

    p_rht : process(clk)
    begin
        if rising_edge(clk) then
            if h_we = '1' then
                r_ht(to_integer(h_ha)) <= h_wd;
            end if;
            h_q <= r_ht(to_integer(h_ra));
        end if;
    end process;

    p_tsh : process(clk) begin if rising_edge(clk) then h_oq <= R_TSH(to_integer(h_x(11 downto 4))); end if; end process;

    p_heat : process(clk)
        variable f    : unsigned(2 downto 0);
        variable v_u  : unsigned(11 downto 0);
        variable v_sl : unsigned(2 downto 0);
        variable v_4, v_4x : std_logic;
        variable v_s  : unsigned(8 downto 0);
        variable v_t  : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            v_u := (s_x & '1') + ("11111101" & s_sf & '1');
            d_u <= v_u(11 downto 1);
            f   := d_u(2 downto 0);
            v_4 := d_u(4) and d_u(3);

            -- the picture between two rows (the top row stands for what is above it: in row 0 the last field's, kept in r_cp from row 2 on;
            -- row 1 goes over from it to this field's)
            v_sl := resize(r_row(1 downto 0), 3) + unsigned'('0' & not f(1) & f(0));
            if r_lt4 = '1' and v_sl(2) = '0' then
                v_sl := "000";
            end if;
            d_ra(9 downto 8) <= v_sl(1 downto 0);
            d_ra(7 downto 0) <= d_u(10 downto 3);
            if d_u(10 downto 5) = 0 then
                d_ra(1 downto 0) <= "11";
            end if;
            if r_top = '1' or (r_lt4 = '1' and r_row(1 downto 0) = "01" and f(0) = '1') then
                d_q1 <= unsigned(s_cpq(11 downto 0));
            else
                d_q1 <= unsigned(s_rgq);
            end if;
            s_cwe <= '0';
            if f = 5 then
                s_cwe <= r_lt4 and r_row(1) and not r_row(0);
            end if;
            if f = 6 then
                d_qb <= d_q1;
            end if;
            case to_integer(f) is
                when 7      => d_a <= f_s(d_q1) - f_s(d_qb);
                               d_b <= "0000" & r_fy;
                when 4      => d_a <= resize(f_s(unsigned(h_1)) - f_s(unsigned(h_0)), 13);
                               d_b <= "00" & r_row(1 downto 0) & r_fy(2 downto 1) & (r_fy(0) and not s_il);
                when 1      => d_a <= resize(f_s(unsigned(h_of(15 downto 8))), 13);
                               d_b <= r_pb;
                when others => d_a <= resize(f_s(unsigned(h_of(7 downto 0))), 13);
                               d_b <= r_pb;
            end case;
            d_pl <= f_mul(d_a, d_b(3 downto 0));
            d_ph <= f_mul(d_a, d_b(6 downto 4));
            if f = 1 then
                v_t  := f_s(d_qb) + d_p(15 downto 3);
                d_tn <= unsigned(v_t(11 downto 0));
            end if;

            -- the memory, read back
            h_bo <= '0';
            case s_vc is
                when "00"   => if r_row(7 downto 2) = 33 then h_bo <= '1'; end if;
                when "01"   => if r_row(7 downto 2) = 22 then h_bo <= '1'; end if;
                when "10"   => if r_row(7 downto 2) = 17 then h_bo <= '1'; end if;
                when others => if r_row(7 downto 2) = 14 then h_bo <= '1'; end if;
            end case;
            if s_fld = '1' then
                h_hb <= to_unsigned(1985, 11);                                -- one row and one point before the first
            elsif s_le = '1' and r_row(1 downto 0) = 3 and r_lst = '1' then
                h_hb <= h_hb + 62;
            end if;
            if rl2 = '1' then
                h_ha <= h_hb;
            elsif f = 7 and v_4 = '1' then
                h_ha <= h_ha + 1;
            end if;
            v_4x := '1';                                                       -- one point on, in the next row or in this
            if (f = 0 and r_lt4 = '0') or (f /= 0 and h_bo = '1') then
                v_4x := '0';
            end if;
            h_ra <= h_ha + unsigned'(v_4x & v_4x & v_4x & v_4x & v_4x & '1');
            if f = 2 then h_0 <= h_q; end if;
            if f = 3 then h_1 <= h_q; end if;
            if f = 6 then
                h_mn <= (unsigned(h_0) & "00000") + unsigned(d_p(8 downto 0));
            end if;
            if rl2 = '1' then
                h_ac <= (others => '0');
                h_st <= (others => '0');
                h_mc <= (others => '0');
            elsif f = 1 then
                h_ac <= h_ac + unsigned(resize(h_st, 11));
                if v_4 = '1' then
                    h_st <= f_s(h_mn) - f_s(h_mc);
                    h_mc <= h_mn;
                end if;
            end if;
            -- cooler by a sixteenth now and then, or as hot as the picture
            h_rn <= h_rn(14 downto 0) & (h_rn(15) xor h_rn(13) xor h_rn(12) xor h_rn(10));
            v_s  := ('0' & unsigned(h_rn(7 downto 0))) + r_pr;
            if f = 2 then
                h_rc <= v_s(8);
            end if;
            if h_rc = '1' and h_ac(10 downto 7) /= 0 then
                h_dn <= std_logic_vector(h_ac(10 downto 7) - 1);
            else
                h_dn <= std_logic_vector(h_ac(10 downto 7));
            end if;
            h_we <= '0';
            if f = 4 then
                if unsigned(h_dn) > d_tn(11 downto 8) then
                    h_wd <= h_dn;
                else
                    h_wd <= std_logic_vector(d_tn(11 downto 8));
                end if;
                if r_fst = '1' and r_lt4 = '0' and r_row(1 downto 0) = 0 and v_4 = '1' and d_u(10 downto 6) /= "11111" then
                    h_we <= '1';
                end if;
            end if;

            -- the larger; how far over the bound
            h_gt <= '0';
            if h_ac(10 downto 1) > d_tn(11 downto 2) then
                h_gt <= '1';
            end if;
            if f = 3 then
                if h_gt = '1' then
                    h_t <= h_ac & '0';
                else
                    h_t <= d_tn;
                end if;
            end if;
            if f = 4 then
                h_d <= resize(f_s(h_t), 14) - resize(r_lo, 14);
            end if;
            if f = 5 then
                if h_d(13) = '1' then
                    h_x <= (others => '0');
                elsif h_d(12) = '1' or h_d(11 downto 9) = "111" then
                    h_x <= to_unsigned(3583, 12);
                else
                    h_x <= unsigned(h_d(11 downto 0));
                end if;
            end if;
            -- openings: the big cracks in 1/8 pixel, the small ones in 1/10
            h_of <= h_oq;
            if f = 3 then
                h_c1 <= resize(d_p(15 downto 5), 11) + 7;
            end if;
            if f = 4 then
                if s_sw(1) = '1' then
                    h_c2 <= resize(d_p(15 downto 5), 11) - 18;
                else
                    h_c2 <= to_signed(-90, 11);
                end if;
            end if;
            -- eight steps from cell to cell
            if rl2 = '1' then
                h_xc <= (others => '0'); h_xs <= (others => '0'); h_xa <= (others => '0');
                h_1c <= (others => '0'); h_1s <= (others => '0'); h_1a <= (others => '0');
                h_2c <= (others => '0'); h_2s <= (others => '0'); h_2a <= (others => '0');
            else
                h_xa <= unsigned(signed(h_xa) + resize(h_xs, 12));
                h_1a <= h_1a + resize(h_1s, 14);
                h_2a <= h_2a + resize(h_2s, 14);
                if f = 5 then
                    h_xs <= f_s(h_x(11 downto 3)) - f_s(h_xc);
                    h_xc <= h_x(11 downto 3);
                    h_1s <= resize(h_c1, 12) - resize(h_1c, 12);
                    h_1c <= h_c1;
                    h_2s <= resize(h_c2, 12) - resize(h_2c, 12);
                    h_2c <= h_c2;
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The stone: a tile of slopes, each big or small and either way. Every plate has its own part of it and its own way round. Read on every second
    -- pixel, the row above and the row below in turn; g_s = the moon's light on it, in eighths of a shade, for the pixels at t88.
    ---------------------------------------------------------------------------
    g_a0 <= (g_v(7 downto 3) + ("0000" & not s_x(0))) & (g_u(8 downto 4) + ("0000" & g_u(3)));
    g_a1 <= (g_v(7 downto 3) + ("0000" & not s_x(0))) & g_u(8 downto 4);

    p_ts0 : process(clk) begin if rising_edge(clk) then g_q0 <= R_TS0(to_integer(g_a0)); end if; end process;
    p_ts1 : process(clk) begin if rising_edge(clk) then g_q1 <= R_TS1(to_integer(g_a1)); end if; end process;

    p_stone : process(clk)
        variable v_u : unsigned(8 downto 0);
        variable v_v : unsigned(7 downto 0);
        variable v_p : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            if s_x(0) = '0' then
                v_u  := gx(9 downto 1) xor (8 downto 0 => e_w(8));
                v_v  := ty(11 downto 4) xor (7 downto 0 => e_w(7));
                g_u  <= (v_u(8 downto 6) + unsigned(e_w(4 downto 2))) & v_u(5 downto 0);
                g_v  <= (v_v(7 downto 6) + unsigned(e_w(1 downto 0))) & v_v(5 downto 0);
                g_m0 <= e_w(8 downto 7);
                g_m1 <= g_m0;
                g_fx1 <= g_u(2 downto 0) xor (2 downto 0 => g_u(3));
                g_fx2 <= g_fx1;
                g_fy1 <= g_v(2 downto 0);
                g_fy2 <= g_fy1;
                g_fy3 <= g_fy2;
            end if;
            g_f0 <= g_q0;
            g_f1 <= g_q1;
            g_l0 <= f_lit(g_f0, g_m1, s_lx, s_ly);
            g_l1 <= f_lit(g_f1, g_m1, s_lx, s_ly);
            g_d  <= resize(g_l1, 10) - resize(g_l0, 10);
            g_b  <= g_l0;
            v_p  := f_mul(g_d, g_fx2);
            g_r  <= g_b + v_p(11 downto 3);
            g_r1 <= g_r;
            g_r2 <= g_r1;
            g_dv <= resize(g_r, 10) - resize(g_r1, 10);
            if s_x(0) = '0' then
                v_p := f_mul(g_dv, g_fy3);
                g_s <= g_r2 + v_p(11 downto 3);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Pixels
    ---------------------------------------------------------------------------
    p_tfa : process(clk) begin if rising_edge(clk) then e_fq <= R_TFA(to_integer(e_fa)); end if; end process;

    p_rpy : process(clk)
    begin
        if rising_edge(clk) then
            if w_pl = '1' and c_xr = "00" then
                r_py(to_integer(r_pa)) <= std_logic_vector(c_a(14 downto 7));
            end if;
            e_py <= r_py(to_integer(e_pa));
        end if;
    end process;

    p_rpu : process(clk)
    begin
        if rising_edge(clk) then
            if w_pl = '1' and c_xr(0) = '1' then
                r_pu(to_integer(r_pa)) <= std_logic_vector(c_a(14 downto 7));
            end if;
            e_pu <= r_pu(to_integer(e_pa));
        end if;
    end process;

    p_rpv : process(clk)
    begin
        if rising_edge(clk) then
            if w_pl = '1' and c_xr(1) = '1' then
                r_pv(to_integer(r_pa)) <= std_logic_vector(c_a(14 downto 7));
            end if;
            e_pv <= r_pv(to_integer(e_pa));
        end if;
    end process;

    p_pix : process(clk)
        variable v_y  : std_logic;                                              -- every other line
        variable v_dd : unsigned(1 downto 0);                                   -- dither, 4 x 2 pixels, every line with all four
        variable v_h  : unsigned(7 downto 0);
        variable v_f  : unsigned(8 downto 0);
        variable v_m  : unsigned(11 downto 0);
        variable v_bx, v_by : signed(6 downto 0);
        variable v_g  : unsigned(5 downto 0);
        variable v_t  : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            if s_il = '1' then v_y := r_fy(1); else v_y := r_fy(0); end if;
            v_dd := s_x(0) & (s_x(1) xor v_y);
            v_h  := h_xa(11 downto 4);                                          -- the heat changes slowly: the same for all stages

            -- t79: which plate, how far to its crack
            e_a1 <= unsigned(a_ac1(12 downto 3) xor (9 downto 0 => a_ac1(13)));
            e_a2 <= unsigned(a_ac2(12 downto 3) xor (9 downto 0 => a_ac2(13)));
            if a_ac1(13) = a_wa(0) then
                e_w  <= a_wa(9 downto 1);
                e_r1 <= a_a1;
            else
                e_w  <= a_wb(9 downto 1);
                e_r1 <= a_b1;
            end if;
            if a_ac2(13) = a_oa2 then
                e_r2 <= a_a2;
            else
                e_r2 <= a_b2;
            end if;
            -- t80, t81: less the opening; the nearer crack
            e_d1  <= resize(f_s(e_a1), 12) - resize(h_1a(13 downto 3), 12);
            e_d2  <= resize(f_s(e_a2), 12) - resize(h_2a(13 downto 3), 12);
            e_r1b <= e_r1;
            e_r2b <= e_r2;
            if e_d1 < e_d2 then
                e_dm  <= e_d1;
                e_r81 <= e_r1b;
            else
                e_dm  <= e_d2;
                e_r81 <= e_r2b;
            end if;
            -- t82
            e_mg  <= unsigned(e_dm(10 downto 0) xor (10 downto 0 => e_dm(11)));
            e_ml  <= e_ml(88 downto 82) & e_dm(11);
            e_r82 <= e_r81;
            -- t83 .. t85: glow, edge, depth
            v_f := ('0' & v_h) + (v_dd & "000");
            e_fa(7 downto 5) <= v_f(7 downto 5);
            v_m := ('0' & e_mg) + (v_dd & "000");
            if e_mg(10 downto 7) = 0 then
                e_fa(4 downto 0) <= e_mg(7 downto 3);
            elsif v_m(11 downto 9) /= 0 then
                e_fa(4 downto 0) <= "11111";
            else
                e_fa(4 downto 0) <= '1' & v_m(8 downto 5);
            end if;
            e_r83 <= e_r82;
            e_r84 <= e_r83;
            e_ff  <= e_fq;
            e_f86 <= e_ff;
            -- t85: the edge's lean to the moon
            v_bx := (others => '0');
            v_by := (others => '0');
            if e_r84(0) = '1' then
                v_bx := s_lx xor (6 downto 0 => e_r84(2));
            end if;
            if e_r84(1) = '1' then
                v_by := s_ly xor (6 downto 0 => not e_r84(3));
            end if;
            e_be <= resize(v_bx, 8) + resize(v_by, 8);
            e_bd <= e_r84(1) and e_r84(0);
            -- t86: skin x heat, or edge x its strength there
            if e_ml(85) = '1' then
                e_ma <= signed(unsigned'((not k_sk(9)) & (not k_sk(9)) & k_sk(8 downto 2)));
                e_mb <= resize(v_h(7 downto 4), 5) + 6;
            else
                e_ma <= resize(e_be, 9);
                e_mb <= unsigned(e_ff(9 downto 6)) & '0';
                if e_bd = '1' then                                              -- .75 on the slant
                    e_mb <= (unsigned(e_ff(9 downto 6)) - unsigned(e_ff(9 downto 8))) & '0';
                end if;
            end if;
            -- t87
            e_pl <= f_mul(e_ma, e_mb(2 downto 0));
            e_ph <= f_mul(e_ma, e_mb(4 downto 3));
            if e_ml(86) = '1' then
                e_x1 <= ('0' & v_h & '0') + (unsigned(e_f86(5 downto 0)) & v_dd & '0');
            else
                e_x1 <= ("0000" & v_h(7 downto 2)) + f_own(e_ow(13 downto 12), v_dd);
            end if;
            e_g87 <= unsigned(e_f86(15 downto 10));
            e_ow <= e_ow(11 downto 0) & e_w(6 downto 5);
            -- t88
            v_t  := resize(e_pl, 14) + shift_left(resize(e_ph, 14), 3);
            e_t1 <= f_s('0' & e_x1) + resize(v_t(13 downto 3), 12);
            e_g88 <= e_g87;
            -- t89
            if e_ml(88) = '1' then
                e_t2 <= e_t1 + 152;
            else
                e_t2 <= e_t1 + resize(g_s, 12);
            end if;
            e_g89 <= e_g88;
            if s_sw(2) = '1' and (g_s(8) = '1' or g_s(7 downto 5) = 0) then     -- glass takes the fire's light whole only in its glints
                e_g89 <= '0' & e_g88(5 downto 1);
            end if;
            -- t90
            v_g := e_g89 + v_dd;
            if e_ml(89) = '1' then
                e_pa(8 downto 5) <= "11" & unsigned(e_t2(9 downto 8));
            else
                e_pa(8 downto 5) <= v_g(5 downto 2);
            end if;
            e_pa(4 downto 0) <= unsigned(e_t2(7 downto 3));
            if e_t2(11) = '1' then
                e_pa(4 downto 0) <= "00000";
                if e_ml(89) = '1' then e_pa(6 downto 5) <= "00"; end if;
            elsif e_t2(10) = '1' or (e_ml(89) = '0' and e_t2(9 downto 8) /= 0) then
                e_pa(4 downto 0) <= "11111";
                if e_ml(89) = '1' then e_pa(6 downto 5) <= "11"; end if;
            end if;
            -- t92
            s_ey <= unsigned(e_py) & unsigned(e_py(7 downto 6));
            s_eu <= signed(e_pu) & "00";
            s_ev <= signed(e_pv) & "00";
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: light x 11/16 of the range (white 767), black / neutral outside the line, [1 2 1] / 4, gate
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
            s_out.field_n <= s_rs_q(2);
            s_out.vsync_n <= s_rs_q(1);
            s_out.hsync_n <= s_rs_q(0);
        end if;
    end process;

    data_out <= s_out;

end architecture;
