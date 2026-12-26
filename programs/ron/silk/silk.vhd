-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Silk
-- Author:              czartroniks
--
-- The picture as a cloth. The incoming picture is boiled down to cells (8 pixels wide, 8 lines high), smoothed and
-- levelled; its brightness is height, and a sheet of silk or velvet lies over it with folds of its own, under one lamp.
-- No picture pixel goes any further: what is drawn comes from two slopes at every pixel, the cloth's lean toward the
-- lamp and its lean across.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end)
--   p_in      input latch, field start s_fld, counters, the line's place in its cell row
--   p_osc     the built-in picture for S11 = Osc: lit globes in soft hollows
--   p_own     the billows that K6 = 0 % leaves
--   p_src     cells -> two one-pole steps down, two across -> levels -> flip -> camera strength (one multiplier)
--   p_srv     counts the cells beyond a line, for the automatic levels
--   p_cpu     a tiny processor for everything that happens once a field: levels, smoothing, lamp, how high the scene stands and
--             how deep the folds are, where the cloth lies. Its program is in this file, in the lines that start with "--|"; the
--             table below them is made from those lines
--   p_dis     four rows of cells read back, a line at a time: brightness and the scene's two slopes (one multiplier)
--   p_down    the folds: one tile of slopes, 64 x 16. Its row is the same all along a line, so a line of 64 is mixed once a line, for the
--             next line: big folds, then the same ones at half the size (two multipliers)
--   p_across  that line read twice a cell, at a place the picture pushes to the side (one multiplier)
--   p_pal     the palette of the chosen cloth, worked out from a few colours after every field
--   p_shade   two slopes -> two tables -> light -> colour, and a gleam on top
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.
--
--   t4  s4_y            t5  s5_l; s_x = the pixel's number (runs on after the line, stops at 2047)
--   t67 (C_T)           d_t   the scene's brightness, 12.3 bits (0 .. 32767)
--                       d_sl  how the scene leans to the lamp, d_st how it leans across: 2048 = a slope of 1, signed; e_sl, e_st the folds, 1024 = 1
--                       p_av(67) = the register holds a pixel
--   t68 both together   t69 to 1/32 (dithered)   t70, t71 tables   t72, t73 their product   t74 satin or velvet   t75 + the scene's own light
--   t76 palette address   t77, t78 palette and gleam   t79 sum   t80 (C_E) soft top: s_ey, s_eu, s_ev        C_E + 4 = data_out
--
-- Cells: 240 x 135 at 1080 lines, 160 x 90 at 720, 90 x 72 at 576, 90 x 60 at 480 (four lines a cell when interlaced).
-- A cell row is drawn 2.5 cells lower than it came in (20 lines at 1080), and later still by the smoothing.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture silk of program_top is

    constant C_T   : natural := 67;            -- the stage of d_t, d_sl, d_st
    constant C_E   : natural := 80;            -- p_shade's last stage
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

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_r32  is array (0 to 255)  of std_logic_vector(31 downto 0);
    type t_ring is array (0 to 1023) of std_logic_vector(11 downto 0);
    constant C_PMA : natural := 9;                                                       -- the processor's memory: 2 ** C_PMA words
    type t_pm   is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    signal r_rs  : t_r16  := (others => (others => '0'));   -- syncs alignment (13 spare bits)
    signal r_acc : t_r16  := (others => (others => '0'));   -- a cell row's running sums (2 spare bits)
    signal r_st  : t_r32  := (others => (others => '0'));   -- the two one-pole states down the screen (8 spare bits)
    signal r_rg  : t_ring := (others => (others => '0'));   -- four rows of finished cells
    signal r_cp  : t_r16  := (others => (others => '0'));   -- the top row once more, for the first lines of the next field (4 spare bits)
    signal r_fb  : t_r32  := (others => (others => '0'));   -- folds: this line and the next, big and small, 64 slopes to the lamp and across (8 spare bits)
    type t_r8 is array (0 to 511) of std_logic_vector(7 downto 0);
    signal r_py, r_pu, r_pv : t_r8 := (others => (others => '0'));   -- the palette: two threads of 256 colours, Y / 4, Cb / 4, Cr / 4

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (see cpu25.py for the instructions)
    --
    --| .in  k1 0
    --| .in  k2 1
    --| .in  k3 2
    --| .in  k4 3
    --| .in  k5 4
    --| .in  k6 5
    --| .in  p12 7
    --| .in  n 8                 ; cells counted beyond the line, 0 .. 512
    --| .in  en 9                ; how many are "enough": 512, 256, 128 (1080, 720, SD)
    --| .in  cls 10              ; 0 = 1080 lines, 1 = 720, 2 = 576, 3 = 480
    --| .in  ft 11               ; sixtieths of a second in a field: 1 or 2
    --| .in  wi 12               ; the draught (S9): how far the cloth moves in a field, 4 or 24 (twice that at 24 .. 30 fields)
    --| .in  wj 13               ; 8 of those
    --| .in  il 14               ; -1 = every line, 0 = every other line of the frame (interlaced)
    --| .in  wa 15               ; the draught: how much it pulls at Draw
    --| .out x 8 4
    --| .out thr 8 3
    --| .out low 8 2
    --| .out g 8 1
    --| .out b 8 0
    --| .out sh 7 4
    --| .out cam 7 3
    --| .out rd 7 1              ; p_reg's numbers, one after the other from 0 on
    --| .out cz 6 3              ; which cloth; starts the palette
    --| .out oy 7 0
    --| .out ox 6 4
    --|
    --| ; time in sixtieths of a second; the globes of the Osc picture drift with it
    --| start:  ld   fc
    --|         add  <ft
    --|         st   fc
    --|         st   >ox
    --|         shr  2
    --|         st   >oy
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
    --| ; range; it becomes 1/18 .. 17/18 of 0 .. 1 (what is beyond it is squeezed in at the ends, in p_src)
    --|         ld   c7fff
    --|         sub  us
    --|         sub  us+1
    --|         st   t
    --|         shr  4
    --|         st   r
    --|         ld   us
    --|         sub  r
    --|         st   >low
    --|         ld   t
    --|         shr  3
    --|         add  t
    --|         st   r
    --|
    --| ; smoothing: r+1 = 1/step, 4096 = 1, sm0 at K5 = 0 and sm1 / 2 more at 100 %: 0.9 .. 5.5 cells. K5 glides
    --|         ld   h5
    --|         sub  e5
    --|         shr  2
    --|         add  e5
    --|         st   e5
    --|         ld   <cls
    --|         st   >x
    --|         ld   e5
    --|         mul  sm1[x]
    --|         add  sm0[x]
    --|         st   r+1
    --|         sub  c4096
    --|         st   >sh                 ; delay across: 16 (1/step - 1) pixels
    --|
    --| ; y = 2^27 / r, twice: one step of Newton's a field, y (2 - r y)
    --|         ld   one
    --| nw:     st   xv
    --|         st   >x
    --|         ld   y[b]
    --|         mul  r[b]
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
    --|         ld   y[b]
    --|         mul  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   y[b]
    --|         sub  c4096
    --|         jp   nw1
    --|         ld   c4096
    --|         st   y[b]
    --| nw1:    ld   xv
    --|         sub  one
    --|         jp   nw
    --|         ld   y+1
    --|         add  c256
    --|         st   >b
    --|         ld   h6                  ; camera strength; the gain is 0 with it
    --|         st   >cam
    --|         sub  c512
    --|         jn   gain
    --|         ld   y
    --|         jmp  gain1
    --| gain:   ld   zero
    --| gain1:  st   >g
    --|
    --| ; the lamp: K2 near the middle still, left it swings, right it circles, faster further out
    --|         ld   h+1
    --|         sub  cmid
    --|         st   t
    --|         jp   lamp1
    --|         ld   zero
    --|         sub  t
    --| lamp1:  sub  cdead
    --|         jp   lamp2
    --|         ld   zero
    --| lamp2:  st   dv
    --|         mul  dv
    --|         shr  3
    --|         st   dv
    --|         ld   <ft
    --|         sub  two
    --|         jn   lamp3
    --|         ld   dv
    --|         add  dv
    --|         st   dv
    --| lamp3:  ld   t
    --|         jn   swing
    --|         ld   p
    --|         add  dv
    --|         jmp  lamp4
    --| swing:  ld   p+2
    --|         add  dv
    --|         st   p+2
    --|         ld   cswing              ; 67 degrees each way; the lamp eases to where the swing is
    --|         mul  s+2
    --|         sub  p
    --|         shr  4
    --|         add  p
    --| lamp4:  st   p
    --|         add  c4000
    --|         st   p+1
    --|
    --| ; s = sin p, 32763 = 1, for the four phases p (65536 = a turn): p+0 the lamp's place, p+1 a quarter ahead, p+2 its swing, p+3 the draught's pull
    --|         ld   three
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
    --|
    --| ; K1, K3 and Draw glide; the draught pulls at Draw
    --|         ld   p+3
    --|         add  <wj
    --|         st   p+3
    --|         ld   h
    --|         sub  ek
    --|         shr  2
    --|         add  ek
    --|         st   ek
    --|         ld   h+2
    --|         sub  ek+1
    --|         shr  2
    --|         add  ek+1
    --|         st   ek+1
    --|         ld   h5+3
    --|         sub  ek+2
    --|         shr  2
    --|         add  ek+2
    --|         st   ek+2
    --|         ld   <wa
    --|         mul  s+3
    --|         add  ek+2
    --|         jp   draw1
    --|         ld   zero
    --| draw1:  st   dr
    --|         sub  c7fff
    --|         jn   draw2
    --|         ld   c7fff
    --|         st   dr
    --| draw2:
    --| ; how high the scene stands: z = (60 + 280 K3) (0.12 + 0.88 Draw), x 32; for this raster's cells x 16
    --|         ld   c35840
    --|         mul  ek+1
    --|         add  c3840
    --|         st   t
    --|         ld   c57672
    --|         mul  dr
    --|         add  c3932
    --|         mul  t
    --|         st   dv
    --|         ld   <cls
    --|         st   >x
    --|         ld   dv
    --|         mul  fcx[x]
    --|         st   zx
    --|         ld   dv
    --|         mul  fcy[x]
    --|         st   zy
    --| ; rd 0 .. 3: the scene's slopes across and down, turned to the lamp's way: - zx s0, zy s1, zx s1, zy s0
    --|         ld   zx
    --|         mul  s
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --|         st   >rd
    --|         ld   zy
    --|         mul  s+1
    --|         st   >rd
    --|         ld   zx
    --|         mul  s+1
    --|         st   >rd
    --|         ld   zy
    --|         mul  s
    --|         st   >rd
    --| ; how deep the folds are: k = (0.55 + 0.9 K3) (1.16 - Draw), x 8192 (kf). They lean a third: a slope across (a) and one down the
    --| ; tile (b) make a across the screen and (a + b) / 3 down it. rd 4 .. 7: to the lamp k (s1/3 - s0) a + k s1/3 b, across k (s1 + s0/3) a + k s0/3 b
    --|         ld   c29491
    --|         mul  ek+1
    --|         add  c9011
    --|         st   t
    --|         ld   dr
    --|         shr  1
    --|         st   q
    --|         ld   c19005
    --|         sub  q
    --|         mul  t
    --|         st   kf
    --|         add  kf
    --|         st   kf
    --|         mul  s
    --|         st   t                   ; k s0
    --|         ld   kf
    --|         mul  c21845
    --|         st   q                   ; k / 3
    --|         mul  s+1
    --|         st   dv                  ; k s1/3
    --|         sub  t
    --|         st   >rd
    --|         ld   dv
    --|         st   >rd
    --|         ld   q
    --|         mul  s
    --|         st   t                   ; k s0/3
    --|         ld   kf
    --|         mul  s+1
    --|         add  t
    --|         st   >rd
    --|         ld   t
    --|         st   >rd
    --| ; how big: qq = 2^18 / the width of a texel, 15 .. 36 pixels of 1080 lines. rd 8: texels a cell, x 8192; rd 9: texels a line (a third of
    --| ; the width: the lean, and the tile's own stretch), x 65536
    --|         ld   c20388
    --|         mul  ek
    --|         st   t
    --|         ld   c17476
    --|         sub  t
    --|         st   qq
    --|         mul  cxx[x]
    --|         st   >rd
    --|         ld   qq
    --|         mul  cyy[x]
    --|         st   t
    --|         ld   <il
    --|         jn   every
    --|         ld   t
    --|         add  t
    --|         st   t
    --| every:  ld   t
    --|         st   >rd
    --| ; rd 10: the big folds' place at the left edge (6.10; the middle of the screen stays when K1 turns), drifting; rd 11: the row (4.10);
    --| ; rd 12, 13: where the small folds are against twice that (6.10, 4.10)
    --|         ld   cw[x]
    --|         mul  qq
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         ld   dx0
    --|         add  <wi
    --|         st   dx0
    --|         sub  t
    --|         st   >rd
    --|         ld   <wi
    --|         shr  1
    --|         add  dy0
    --|         st   dy0
    --|         st   >rd
    --|         ld   c21913
    --|         sub  dx0
    --|         sub  dx0
    --|         sub  dx0
    --|         st   >rd
    --|         ld   dy0
    --|         add  c3379
    --|         st   >rd
    --| ; rd 14 .. 16: the billows' three phases on the top row (65536 = 2, -2 and -1 turns)
    --|         ld   oc
    --|         add  <wj
    --|         st   oc
    --|         st   >rd
    --|         ld   zero
    --|         sub  oc
    --|         st   >rd
    --|         st   >rd
    --| ; rd 17: the first line, half a screen above the middle; it starts the first line's folds
    --|         ld   c46080
    --|         mul  qq
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --|         st   >rd
    --|         ld   h+3
    --|         st   >cz
    --| halt:   jmp  halt
    --|
    --| .data
    --| .align 4
    --| h:      0, 0, 0, 0
    --| h5:     8192
    --| h6:     32736
    --|         0, 0
    --| st:     512, 512, 512, 512
    --| sm1:    25984, 16640, 11776, 11776      ; one over the step is sm0 + sm1 x K5 (x 128 x 32, x 2): 42 + 101.5, 37 + 65, 35 + 46
    --| sm0:    5376, 4736, 4480, 4480
    --| p:      -7646, 8738, -10536, 0
    --| s:      0, 0, 0, 0
    --| tg:     4096, 4096
    --| us:     4096, 4096
    --| r:      23000, 8192
    --| y:      5836, 16384
    --| ph:     0
    --| fc:     0
    --| e5:     8192
    --| xv:     0
    --| t:      0
    --| q:      0
    --| dv:     0
    --| zero:   0
    --| one:    1
    --| two:    2
    --| three:  3
    --| c128:   128
    --| c256:   256
    --| c512:   512
    --| c2048:  2048
    --| c4096:  4096
    --| cmax:   25952
    --| c4000:  16#4000#
    --| c8000:  16#8000#
    --| c7fff:  16#7FFF#
    --| cmid:   16384
    --| cdead:  320
    --| cswing: 24400
    --| .align 4
    --| fcx:    32767, 21845, 16384, 16384      ; 8 pixels over a cell's width and height, 32768 = 1
    --| fcy:    32767, 21845, 17476, 14563
    --| cxx:    16384, 24576, 32767, 32767      ; a cell's width and a line's height
    --| cyy:    5461, 8192, 10240, 12288
    --| cw:     62976, 63744, 49152, 49152      ; half the screen's width, 960 (SD 720), and three cells: 1024 = 16 pixels
    --| ek:     13107, 16384, 19661             ; K1, K3, Draw, gliding
    --| dr:     19661
    --| zx:     0
    --| zy:     0
    --| kf:     0
    --| qq:     0
    --| dx0:    0
    --| dy0:    0
    --| oc:     0
    --| c35840: 35840
    --| c3840:  3840
    --| c57672: 57672
    --| c3932:  3932
    --| c29491: 29491
    --| c9011:  9011
    --| c19005: 19005
    --| c21845: 21845
    --| c20388: 20388
    --| c17476: 17476
    --| c21913: 21913
    --| c3379:  3379
    --| c46080: 46080
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"01A1",  -- 000 start  ld   fc
        x"120B",  -- 001        add  <ft
        x"81A1",  -- 002        st   fc
        x"8250",  -- 003        st   >ox
        x"5004",  -- 004        shr  2
        x"8281",  -- 005        st   >oy
        x"01AA",  -- 006        ld   three
        x"81A3",  -- 007 hold   st   xv
        x"8310",  -- 008        st   >x
        x"0E00",  -- 009        ld   <k1[x]
        x"3D7C",  -- 010        sub  h[x]
        x"81A4",  -- 011        st   t
        x"E00F",  -- 012        jp   hold1
        x"01A7",  -- 013        ld   zero
        x"31A4",  -- 014        sub  t
        x"31AB",  -- 015 hold1  sub  c128
        x"D013",  -- 016        jn   hold2
        x"0E00",  -- 017        ld   <k1[x]
        x"8D7C",  -- 018        st   h[x]
        x"0E04",  -- 019 hold2  ld   <k5[x]
        x"3D80",  -- 020        sub  h5[x]
        x"81A4",  -- 021        st   t
        x"E019",  -- 022        jp   hold3
        x"01A7",  -- 023        ld   zero
        x"31A4",  -- 024        sub  t
        x"31AB",  -- 025 hold3  sub  c128
        x"D01D",  -- 026        jn   hold4
        x"0E04",  -- 027        ld   <k5[x]
        x"8D80",  -- 028        st   h5[x]
        x"01A3",  -- 029 hold4  ld   xv
        x"31A8",  -- 030        sub  one
        x"E007",  -- 031        jp   hold
        x"01A0",  -- 032        ld   ph
        x"501C",  -- 033        shr  14
        x"8310",  -- 034        st   >x                  ; bit 0: which bound, bit 1: in
        x"0208",  -- 035        ld   <n
        x"3209",  -- 036        sub  <en
        x"81A4",  -- 037        st   t
        x"01A0",  -- 038        ld   ph
        x"D032",  -- 039        jn   lin
        x"01A4",  -- 040        ld   t
        x"D043",  -- 041        jn   lno
        x"0598",  -- 042        ld   tg[b]
        x"3D84",  -- 043        sub  st[x]
        x"8598",  -- 044        st   tg[b]
        x"31AE",  -- 045        sub  c2048
        x"E03D",  -- 046        jp   lyes
        x"01AE",  -- 047        ld   c2048
        x"8598",  -- 048        st   tg[b]
        x"C043",  -- 049        jmp  lno
        x"01A4",  -- 050 lin    ld   t
        x"1208",  -- 051        add  <n
        x"E043",  -- 052        jp   lno
        x"0198",  -- 053        ld   tg
        x"1199",  -- 054        add  tg+1
        x"1D84",  -- 055        add  st[x]
        x"31B0",  -- 056        sub  cmax                ; never closer together than 0.21
        x"E043",  -- 057        jp   lno
        x"0598",  -- 058        ld   tg[b]
        x"1D84",  -- 059        add  st[x]
        x"8598",  -- 060        st   tg[b]
        x"0D84",  -- 061 lyes   ld   st[x]
        x"31AF",  -- 062        sub  c4096
        x"E045",  -- 063        jp   lnext
        x"0D84",  -- 064        ld   st[x]
        x"1D84",  -- 065        add  st[x]
        x"C044",  -- 066        jmp  lset
        x"01AD",  -- 067 lno    ld   c512
        x"8D84",  -- 068 lset   st   st[x]
        x"01A0",  -- 069 lnext  ld   ph                  ; the line for the next count
        x"11B1",  -- 070        add  c4000
        x"81A0",  -- 071        st   ph
        x"501C",  -- 072        shr  14
        x"8310",  -- 073        st   >x
        x"01A0",  -- 074        ld   ph
        x"D04E",  -- 075        jn   lin2
        x"0598",  -- 076        ld   tg[b]
        x"C050",  -- 077        jmp  lthr
        x"0598",  -- 078 lin2   ld   tg[b]
        x"1D84",  -- 079        add  st[x]
        x"8308",  -- 080 lthr   st   >thr
        x"0198",  -- 081        ld   tg
        x"319A",  -- 082        sub  us
        x"5006",  -- 083        shr  3
        x"119A",  -- 084        add  us
        x"819A",  -- 085        st   us
        x"0199",  -- 086        ld   tg+1
        x"319B",  -- 087        sub  us+1
        x"5006",  -- 088        shr  3
        x"119B",  -- 089        add  us+1
        x"819B",  -- 090        st   us+1
        x"01B3",  -- 091        ld   c7fff
        x"319A",  -- 092        sub  us
        x"319B",  -- 093        sub  us+1
        x"81A4",  -- 094        st   t
        x"5008",  -- 095        shr  4
        x"819C",  -- 096        st   r
        x"019A",  -- 097        ld   us
        x"319C",  -- 098        sub  r
        x"8304",  -- 099        st   >low
        x"01A4",  -- 100        ld   t
        x"5006",  -- 101        shr  3
        x"11A4",  -- 102        add  t
        x"819C",  -- 103        st   r
        x"0180",  -- 104        ld   h5
        x"31A2",  -- 105        sub  e5
        x"5004",  -- 106        shr  2
        x"11A2",  -- 107        add  e5
        x"81A2",  -- 108        st   e5
        x"020A",  -- 109        ld   <cls
        x"8310",  -- 110        st   >x
        x"01A2",  -- 111        ld   e5
        x"4D88",  -- 112        mul  sm1[x]
        x"1D8C",  -- 113        add  sm0[x]
        x"819D",  -- 114        st   r+1
        x"31AF",  -- 115        sub  c4096
        x"8290",  -- 116        st   >sh                 ; delay across: 16 (1/step - 1) pixels
        x"01A8",  -- 117        ld   one
        x"81A3",  -- 118 nw     st   xv
        x"8310",  -- 119        st   >x
        x"059E",  -- 120        ld   y[b]
        x"459C",  -- 121        mul  r[b]
        x"81A4",  -- 122        st   t
        x"01AF",  -- 123        ld   c4096
        x"31A4",  -- 124        sub  t
        x"81A4",  -- 125        st   t
        x"11A4",  -- 126        add  t
        x"81A4",  -- 127        st   t
        x"11A4",  -- 128        add  t
        x"81A4",  -- 129        st   t
        x"11A4",  -- 130        add  t
        x"81A4",  -- 131        st   t
        x"059E",  -- 132        ld   y[b]
        x"41A4",  -- 133        mul  t
        x"81A4",  -- 134        st   t
        x"11A4",  -- 135        add  t
        x"81A4",  -- 136        st   t
        x"11A4",  -- 137        add  t
        x"859E",  -- 138        st   y[b]
        x"31AF",  -- 139        sub  c4096
        x"E08F",  -- 140        jp   nw1
        x"01AF",  -- 141        ld   c4096
        x"859E",  -- 142        st   y[b]
        x"01A3",  -- 143 nw1    ld   xv
        x"31A8",  -- 144        sub  one
        x"E076",  -- 145        jp   nw
        x"019F",  -- 146        ld   y+1
        x"11AC",  -- 147        add  c256
        x"8301",  -- 148        st   >b
        x"0181",  -- 149        ld   h6                  ; camera strength; the gain is 0 with it
        x"8288",  -- 150        st   >cam
        x"31AD",  -- 151        sub  c512
        x"D09B",  -- 152        jn   gain
        x"019E",  -- 153        ld   y
        x"C09C",  -- 154        jmp  gain1
        x"01A7",  -- 155 gain   ld   zero
        x"8302",  -- 156 gain1  st   >g
        x"017D",  -- 157        ld   h+1
        x"31B4",  -- 158        sub  cmid
        x"81A4",  -- 159        st   t
        x"E0A3",  -- 160        jp   lamp1
        x"01A7",  -- 161        ld   zero
        x"31A4",  -- 162        sub  t
        x"31B5",  -- 163 lamp1  sub  cdead
        x"E0A6",  -- 164        jp   lamp2
        x"01A7",  -- 165        ld   zero
        x"81A6",  -- 166 lamp2  st   dv
        x"41A6",  -- 167        mul  dv
        x"5006",  -- 168        shr  3
        x"81A6",  -- 169        st   dv
        x"020B",  -- 170        ld   <ft
        x"31A9",  -- 171        sub  two
        x"D0B0",  -- 172        jn   lamp3
        x"01A6",  -- 173        ld   dv
        x"11A6",  -- 174        add  dv
        x"81A6",  -- 175        st   dv
        x"01A4",  -- 176 lamp3  ld   t
        x"D0B5",  -- 177        jn   swing
        x"0190",  -- 178        ld   p
        x"11A6",  -- 179        add  dv
        x"C0BD",  -- 180        jmp  lamp4
        x"0192",  -- 181 swing  ld   p+2
        x"11A6",  -- 182        add  dv
        x"8192",  -- 183        st   p+2
        x"01B6",  -- 184        ld   cswing              ; 67 degrees each way; the lamp eases to where the swing is
        x"4196",  -- 185        mul  s+2
        x"3190",  -- 186        sub  p
        x"5008",  -- 187        shr  4
        x"1190",  -- 188        add  p
        x"8190",  -- 189 lamp4  st   p
        x"11B1",  -- 190        add  c4000
        x"8191",  -- 191        st   p+1
        x"01AA",  -- 192        ld   three
        x"81A3",  -- 193 sine   st   xv
        x"8310",  -- 194        st   >x
        x"0D90",  -- 195        ld   p[x]
        x"E0C6",  -- 196        jp   sine1
        x"11B2",  -- 197        add  c8000
        x"81A4",  -- 198 sine1  st   t                   ; u = t / 32768 along half a turn
        x"01B3",  -- 199        ld   c7fff
        x"31A4",  -- 200        sub  t
        x"81A5",  -- 201        st   q
        x"01A4",  -- 202        ld   t
        x"11A4",  -- 203        add  t
        x"41A5",  -- 204        mul  q                   ; u (1 - u), 32768 = 1
        x"81A5",  -- 205        st   q
        x"11A5",  -- 206        add  q
        x"81A5",  -- 207        st   q
        x"11A5",  -- 208        add  q
        x"81A5",  -- 209        st   q                   ; v = 4 u (1 - u): the sine is close to v (3/4 + v/4)
        x"41A5",  -- 210        mul  q
        x"81A4",  -- 211        st   t
        x"01A5",  -- 212        ld   q
        x"5002",  -- 213        shr  1
        x"11A5",  -- 214        add  q
        x"11A4",  -- 215        add  t
        x"5002",  -- 216        shr  1
        x"8D94",  -- 217        st   s[x]
        x"0D90",  -- 218        ld   p[x]
        x"E0DF",  -- 219        jp   sine2
        x"01A7",  -- 220        ld   zero
        x"3D94",  -- 221        sub  s[x]
        x"8D94",  -- 222        st   s[x]
        x"01A3",  -- 223 sine2  ld   xv
        x"31A8",  -- 224        sub  one
        x"E0C1",  -- 225        jp   sine
        x"0193",  -- 226        ld   p+3
        x"120D",  -- 227        add  <wj
        x"8193",  -- 228        st   p+3
        x"017C",  -- 229        ld   h
        x"31CC",  -- 230        sub  ek
        x"5004",  -- 231        shr  2
        x"11CC",  -- 232        add  ek
        x"81CC",  -- 233        st   ek
        x"017E",  -- 234        ld   h+2
        x"31CD",  -- 235        sub  ek+1
        x"5004",  -- 236        shr  2
        x"11CD",  -- 237        add  ek+1
        x"81CD",  -- 238        st   ek+1
        x"0183",  -- 239        ld   h5+3
        x"31CE",  -- 240        sub  ek+2
        x"5004",  -- 241        shr  2
        x"11CE",  -- 242        add  ek+2
        x"81CE",  -- 243        st   ek+2
        x"020F",  -- 244        ld   <wa
        x"4197",  -- 245        mul  s+3
        x"11CE",  -- 246        add  ek+2
        x"E0F9",  -- 247        jp   draw1
        x"01A7",  -- 248        ld   zero
        x"81CF",  -- 249 draw1  st   dr
        x"31B3",  -- 250        sub  c7fff
        x"D0FE",  -- 251        jn   draw2
        x"01B3",  -- 252        ld   c7fff
        x"81CF",  -- 253        st   dr
        x"01D7",  -- 254 draw2  ld   c35840
        x"41CD",  -- 255        mul  ek+1
        x"11D8",  -- 256        add  c3840
        x"81A4",  -- 257        st   t
        x"01D9",  -- 258        ld   c57672
        x"41CF",  -- 259        mul  dr
        x"11DA",  -- 260        add  c3932
        x"41A4",  -- 261        mul  t
        x"81A6",  -- 262        st   dv
        x"020A",  -- 263        ld   <cls
        x"8310",  -- 264        st   >x
        x"01A6",  -- 265        ld   dv
        x"4DB8",  -- 266        mul  fcx[x]
        x"81D0",  -- 267        st   zx
        x"01A6",  -- 268        ld   dv
        x"4DBC",  -- 269        mul  fcy[x]
        x"81D1",  -- 270        st   zy
        x"01D0",  -- 271        ld   zx
        x"4194",  -- 272        mul  s
        x"81A4",  -- 273        st   t
        x"01A7",  -- 274        ld   zero
        x"31A4",  -- 275        sub  t
        x"8282",  -- 276        st   >rd
        x"01D1",  -- 277        ld   zy
        x"4195",  -- 278        mul  s+1
        x"8282",  -- 279        st   >rd
        x"01D0",  -- 280        ld   zx
        x"4195",  -- 281        mul  s+1
        x"8282",  -- 282        st   >rd
        x"01D1",  -- 283        ld   zy
        x"4194",  -- 284        mul  s
        x"8282",  -- 285        st   >rd
        x"01DB",  -- 286        ld   c29491
        x"41CD",  -- 287        mul  ek+1
        x"11DC",  -- 288        add  c9011
        x"81A4",  -- 289        st   t
        x"01CF",  -- 290        ld   dr
        x"5002",  -- 291        shr  1
        x"81A5",  -- 292        st   q
        x"01DD",  -- 293        ld   c19005
        x"31A5",  -- 294        sub  q
        x"41A4",  -- 295        mul  t
        x"81D2",  -- 296        st   kf
        x"11D2",  -- 297        add  kf
        x"81D2",  -- 298        st   kf
        x"4194",  -- 299        mul  s
        x"81A4",  -- 300        st   t                   ; k s0
        x"01D2",  -- 301        ld   kf
        x"41DE",  -- 302        mul  c21845
        x"81A5",  -- 303        st   q                   ; k / 3
        x"4195",  -- 304        mul  s+1
        x"81A6",  -- 305        st   dv                  ; k s1/3
        x"31A4",  -- 306        sub  t
        x"8282",  -- 307        st   >rd
        x"01A6",  -- 308        ld   dv
        x"8282",  -- 309        st   >rd
        x"01A5",  -- 310        ld   q
        x"4194",  -- 311        mul  s
        x"81A4",  -- 312        st   t                   ; k s0/3
        x"01D2",  -- 313        ld   kf
        x"4195",  -- 314        mul  s+1
        x"11A4",  -- 315        add  t
        x"8282",  -- 316        st   >rd
        x"01A4",  -- 317        ld   t
        x"8282",  -- 318        st   >rd
        x"01DF",  -- 319        ld   c20388
        x"41CC",  -- 320        mul  ek
        x"81A4",  -- 321        st   t
        x"01E0",  -- 322        ld   c17476
        x"31A4",  -- 323        sub  t
        x"81D3",  -- 324        st   qq
        x"4DC0",  -- 325        mul  cxx[x]
        x"8282",  -- 326        st   >rd
        x"01D3",  -- 327        ld   qq
        x"4DC4",  -- 328        mul  cyy[x]
        x"81A4",  -- 329        st   t
        x"020E",  -- 330        ld   <il
        x"D14F",  -- 331        jn   every
        x"01A4",  -- 332        ld   t
        x"11A4",  -- 333        add  t
        x"81A4",  -- 334        st   t
        x"01A4",  -- 335 every  ld   t
        x"8282",  -- 336        st   >rd
        x"0DC8",  -- 337        ld   cw[x]
        x"41D3",  -- 338        mul  qq
        x"81A4",  -- 339        st   t
        x"11A4",  -- 340        add  t
        x"81A4",  -- 341        st   t
        x"11A4",  -- 342        add  t
        x"81A4",  -- 343        st   t
        x"01D4",  -- 344        ld   dx0
        x"120C",  -- 345        add  <wi
        x"81D4",  -- 346        st   dx0
        x"31A4",  -- 347        sub  t
        x"8282",  -- 348        st   >rd
        x"020C",  -- 349        ld   <wi
        x"5002",  -- 350        shr  1
        x"11D5",  -- 351        add  dy0
        x"81D5",  -- 352        st   dy0
        x"8282",  -- 353        st   >rd
        x"01E1",  -- 354        ld   c21913
        x"31D4",  -- 355        sub  dx0
        x"31D4",  -- 356        sub  dx0
        x"31D4",  -- 357        sub  dx0
        x"8282",  -- 358        st   >rd
        x"01D5",  -- 359        ld   dy0
        x"11E2",  -- 360        add  c3379
        x"8282",  -- 361        st   >rd
        x"01D6",  -- 362        ld   oc
        x"120D",  -- 363        add  <wj
        x"81D6",  -- 364        st   oc
        x"8282",  -- 365        st   >rd
        x"01A7",  -- 366        ld   zero
        x"31D6",  -- 367        sub  oc
        x"8282",  -- 368        st   >rd
        x"8282",  -- 369        st   >rd
        x"01E3",  -- 370        ld   c46080
        x"41D3",  -- 371        mul  qq
        x"81A4",  -- 372        st   t
        x"01A7",  -- 373        ld   zero
        x"31A4",  -- 374        sub  t
        x"8282",  -- 375        st   >rd
        x"017F",  -- 376        ld   h+3
        x"8248",  -- 377        st   >cz
        x"C17A",  -- 378 halt   jmp  halt
        x"0000",  -- 379
        x"0000",  -- 380 h      0, 0, 0, 0
        x"0000",  -- 381        0, 0, 0, 0
        x"0000",  -- 382        0, 0, 0, 0
        x"0000",  -- 383        0, 0, 0, 0
        x"2000",  -- 384 h5     8192
        x"7FE0",  -- 385 h6     32736
        x"0000",  -- 386        0, 0
        x"0000",  -- 387        0, 0
        x"0200",  -- 388 st     512, 512, 512, 512
        x"0200",  -- 389        512, 512, 512, 512
        x"0200",  -- 390        512, 512, 512, 512
        x"0200",  -- 391        512, 512, 512, 512
        x"6580",  -- 392 sm1    25984, 16640, 11776, 11776
        x"4100",  -- 393        25984, 16640, 11776, 11776
        x"2E00",  -- 394        25984, 16640, 11776, 11776
        x"2E00",  -- 395        25984, 16640, 11776, 11776
        x"1500",  -- 396 sm0    5376, 4736, 4480, 4480
        x"1280",  -- 397        5376, 4736, 4480, 4480
        x"1180",  -- 398        5376, 4736, 4480, 4480
        x"1180",  -- 399        5376, 4736, 4480, 4480
        x"E222",  -- 400 p      -7646, 8738, -10536, 0
        x"2222",  -- 401        -7646, 8738, -10536, 0
        x"D6D8",  -- 402        -7646, 8738, -10536, 0
        x"0000",  -- 403        -7646, 8738, -10536, 0
        x"0000",  -- 404 s      0, 0, 0, 0
        x"0000",  -- 405        0, 0, 0, 0
        x"0000",  -- 406        0, 0, 0, 0
        x"0000",  -- 407        0, 0, 0, 0
        x"1000",  -- 408 tg     4096, 4096
        x"1000",  -- 409        4096, 4096
        x"1000",  -- 410 us     4096, 4096
        x"1000",  -- 411        4096, 4096
        x"59D8",  -- 412 r      23000, 8192
        x"2000",  -- 413        23000, 8192
        x"16CC",  -- 414 y      5836, 16384
        x"4000",  -- 415        5836, 16384
        x"0000",  -- 416 ph     0
        x"0000",  -- 417 fc     0
        x"2000",  -- 418 e5     8192
        x"0000",  -- 419 xv     0
        x"0000",  -- 420 t      0
        x"0000",  -- 421 q      0
        x"0000",  -- 422 dv     0
        x"0000",  -- 423 zero   0
        x"0001",  -- 424 one    1
        x"0002",  -- 425 two    2
        x"0003",  -- 426 three  3
        x"0080",  -- 427 c128   128
        x"0100",  -- 428 c256   256
        x"0200",  -- 429 c512   512
        x"0800",  -- 430 c2048  2048
        x"1000",  -- 431 c4096  4096
        x"6560",  -- 432 cmax   25952
        x"4000",  -- 433 c4000  16#4000#
        x"8000",  -- 434 c8000  16#8000#
        x"7FFF",  -- 435 c7fff  16#7FFF#
        x"4000",  -- 436 cmid   16384
        x"0140",  -- 437 cdead  320
        x"5F50",  -- 438 cswing 24400
        x"0000",  -- 439
        x"7FFF",  -- 440 fcx    32767, 21845, 16384, 16384
        x"5555",  -- 441        32767, 21845, 16384, 16384
        x"4000",  -- 442        32767, 21845, 16384, 16384
        x"4000",  -- 443        32767, 21845, 16384, 16384
        x"7FFF",  -- 444 fcy    32767, 21845, 17476, 14563
        x"5555",  -- 445        32767, 21845, 17476, 14563
        x"4444",  -- 446        32767, 21845, 17476, 14563
        x"38E3",  -- 447        32767, 21845, 17476, 14563
        x"4000",  -- 448 cxx    16384, 24576, 32767, 32767
        x"6000",  -- 449        16384, 24576, 32767, 32767
        x"7FFF",  -- 450        16384, 24576, 32767, 32767
        x"7FFF",  -- 451        16384, 24576, 32767, 32767
        x"1555",  -- 452 cyy    5461, 8192, 10240, 12288
        x"2000",  -- 453        5461, 8192, 10240, 12288
        x"2800",  -- 454        5461, 8192, 10240, 12288
        x"3000",  -- 455        5461, 8192, 10240, 12288
        x"F600",  -- 456 cw     62976, 63744, 49152, 49152
        x"F900",  -- 457        62976, 63744, 49152, 49152
        x"C000",  -- 458        62976, 63744, 49152, 49152
        x"C000",  -- 459        62976, 63744, 49152, 49152
        x"3333",  -- 460 ek     13107, 16384, 19661
        x"4000",  -- 461        13107, 16384, 19661
        x"4CCD",  -- 462        13107, 16384, 19661
        x"4CCD",  -- 463 dr     19661
        x"0000",  -- 464 zx     0
        x"0000",  -- 465 zy     0
        x"0000",  -- 466 kf     0
        x"0000",  -- 467 qq     0
        x"0000",  -- 468 dx0    0
        x"0000",  -- 469 dy0    0
        x"0000",  -- 470 oc     0
        x"8C00",  -- 471 c35840 35840
        x"0F00",  -- 472 c3840  3840
        x"E148",  -- 473 c57672 57672
        x"0F5C",  -- 474 c3932  3932
        x"7333",  -- 475 c29491 29491
        x"2333",  -- 476 c9011  9011
        x"4A3D",  -- 477 c19005 19005
        x"5555",  -- 478 c21845 21845
        x"4FA4",  -- 479 c20388 20388
        x"4444",  -- 480 c17476 17476
        x"5599",  -- 481 c21913 21913
        x"0D33",  -- 482 c3379  3379
        x"B400",  -- 483 c46080 46080
        others => x"0000"
        -- >>>
    );

    ---------------------------------------------------------------------------
    -- Tables
    ---------------------------------------------------------------------------
    -- folds: 64 across, 16 down; slope across, slope down (127 = 1), from soft ridges along a wandering line
    type t_tile is array (0 to 1023) of std_logic_vector(15 downto 0);
    constant C_TILE : t_tile := (
        x"1CF2", x"C808", x"8617", x"8719", x"B015", x"DD0E", x"F30A", x"FC0B", x"0509", x"0C05", x"1800", x"2EF7", x"40E9", x"48D9", x"48CB", x"44C0",
        x"33BF", x"03D8", x"DC06", x"D625", x"DC30", x"E42E", x"EB24", x"F019", x"F10D", x"EE03", x"EAFD", x"E9FA", x"F3F9", x"03F9", x"13F9", x"26FA",
        x"3EFB", x"56FB", x"32FC", x"CBFF", x"BEF4", x"D9E0", x"DCD1", x"E4CE", x"07D1", x"31D4", x"56D6", x"44E2", x"D203", x"A311", x"BB06", x"D7FF",
        x"FDFD", x"2FF9", x"4EEA", x"48D9", x"2ECF", x"0FCF", x"EBDD", x"DAF4", x"E50B", x"FA18", x"041C", x"0319", x"0411", x"0D04", x"1CF6", x"2CEE",
        x"2BD6", x"EFFA", x"9A2E", x"8841", x"A83F", x"D333", x"EE26", x"FA1F", x"011A", x"0614", x"0E0A", x"1AF8", x"25DA", x"2DB6", x"3093", x"3281",
        x"3281", x"2B81", x"1A82", x"08C1", x"FA04", x"EE39", x"E356", x"DC54", x"DA3A", x"DC1B", x"DF04", x"E6F9", x"F2F6", x"03F5", x"14F6", x"27F7",
        x"3EF7", x"55F5", x"3AF7", x"C900", x"9FEA", x"B8BD", x"CFA2", x"E8A2", x"0CA9", x"33AB", x"59AA", x"64B5", x"0AEC", x"A213", x"A904", x"D2F8",
        x"F9F6", x"1BE5", x"2FC1", x"2F9B", x"2788", x"1D8E", x"0FB2", x"05EA", x"051E", x"083D", x"0445", x"F93E", x"F128", x"F60B", x"09ED", x"22D8",
        x"32C9", x"26DC", x"D21D", x"974F", x"A359", x"C551", x"E145", x"F23A", x"FB33", x"FF2C", x"0124", x"0416", x"0702", x"0AE8", x"0FCB", x"14AE",
        x"1A92", x"2181", x"2881", x"2E81", x"3181", x"2D8D", x"1CD1", x"F323", x"C84F", x"BC42", x"C924", x"DC12", x"EF0A", x"0207", x"1507", x"2808",
        x"3C08", x"5103", x"40FF", x"CA04", x"81F8", x"94D9", x"CACC", x"F2D4", x"0FD9", x"31DA", x"58DB", x"78DF", x"35E9", x"A0E3", x"9DDA", x"D4E0",
        x"F1E0", x"FECF", x"0AB5", x"16A0", x"2398", x"34A2", x"40C4", x"3FF3", x"2F1E", x"1936", x"033B", x"E933", x"D51F", x"D503", x"EDE7", x"12D2",
        x"2DDA", x"41D8", x"15F8", x"BB2F", x"A444", x"BC41", x"D739", x"EA30", x"F529", x"FA25", x"FA23", x"F920", x"F81B", x"F813", x"FA09", x"FFFD",
        x"05EF", x"0CE0", x"16D0", x"20C0", x"2DB0", x"3DA3", x"4CA1", x"43C0", x"FE0C", x"B542", x"B341", x"CF33", x"EA2B", x"0127", x"1526", x"2827",
        x"3A27", x"4821", x"3A15", x"CD0E", x"8112", x"8511", x"CA0B", x"F80A", x"1510", x"391E", x"602E", x"7531", x"0CFC", x"88BF", x"A8C1", x"DED1",
        x"EDD7", x"F2D7", x"FED6", x"0FD3", x"24D1", x"42D3", x"5CDB", x"5DE8", x"45F3", x"22FB", x"03FF", x"E201", x"C6FF", x"C2F9", x"DBEF", x"05E3",
        x"2502", x"41FD", x"36FD", x"DC09", x"A811", x"B60E", x"CF09", x"E303", x"F0FF", x"F7FC", x"FAFB", x"F9FD", x"F7FF", x"F602", x"F604", x"F804",
        x"FC02", x"03FF", x"0BFA", x"15F3", x"21EA", x"30DF", x"45D2", x"5AC9", x"42DE", x"E119", x"B038", x"C635", x"E52F", x"FF2D", x"1830", x"2D38",
        x"3B40", x"3C3B", x"211B", x"C9FD", x"8110", x"8D34", x"C742", x"F842", x"1E44", x"4848", x"694C", x"5037", x"B5EA", x"81BE", x"BAC9", x"E9D7",
        x"F3E0", x"F7E8", x"00ED", x"0BEC", x"1FE6", x"3EDA", x"5BCE", x"60C6", x"49C4", x"27C7", x"09CE", x"E9D8", x"CCE8", x"C5F8", x"D803", x"FE06",
        x"2540", x"3739", x"1D10", x"CBD9", x"A5C5", x"B4C6", x"CDC9", x"E1CB", x"EFCD", x"F7CF", x"FBD0", x"FCD3", x"FBD6", x"FBDC", x"FAE3", x"FBE9",
        x"FEEF", x"03F3", x"08F5", x"10F4", x"19F1", x"26EB", x"3BE4", x"56DF", x"5EE4", x"11FD", x"BA12", x"C213", x"E413", x"0217", x"2324", x"3D39",
        x"383B", x"140D", x"EECF", x"CDC1", x"BAF3", x"C142", x"DB7C", x"F77F", x"147F", x"3961", x"5A41", x"1A1C", x"81EB", x"81D8", x"C8DD", x"F1E1",
        x"F9E2", x"FBE4", x"02E7", x"0BEB", x"15EA", x"2DDC", x"4AC7", x"55B4", x"48AB", x"2CAB", x"11B0", x"FABB", x"E6D3", x"DFF6", x"EB19", x"0734",
        x"2549", x"0C23", x"D3D9", x"A7AA", x"A6A6", x"BCB1", x"D5BE", x"E8CB", x"F4D4", x"FADA", x"FDDD", x"FFE0", x"FFE2", x"00E5", x"00E8", x"01EC",
        x"04F1", x"07F5", x"0BF9", x"10FB", x"17FC", x"24FE", x"3B05", x"5A0F", x"6213", x"12FA", x"BBE5", x"C6EC", x"ECFA", x"120E", x"3B29", x"402F",
        x"04F8", x"D5B8", x"DAA9", x"EDBE", x"04F3", x"123C", x"0879", x"F97F", x"F57F", x"0A55", x"3425", x"000F", x"811B", x"8119", x"C000", x"E8EB",
        x"F6DF", x"FDDE", x"07E1", x"10E5", x"14EA", x"1DE7", x"34D7", x"47C6", x"44BF", x"2EBF", x"16C2", x"08C9", x"03DB", x"06FA", x"1120", x"2040",
        x"0A12", x"CEE2", x"A7C0", x"A0B9", x"B1C2", x"CCD1", x"E4E0", x"F3EC", x"FBF4", x"FEF8", x"FFF9", x"00FA", x"00FB", x"01FC", x"02FD", x"04FE",
        x"0701", x"0A04", x"0E07", x"130B", x"1D11", x"2F1F", x"4D34", x"6445", x"3F28", x"DEE2", x"BCCF", x"DCE7", x"0405", x"3127", x"4638", x"0A09",
        x"C7CD", x"CCCA", x"EBDF", x"0EF6", x"3411", x"4027", x"2232", x"FB36", x"E134", x"E326", x"0F07", x"11FC", x"9838", x"8162", x"9940", x"D117",
        x"ED02", x"FCF9", x"06F5", x"11F0", x"18EF", x"19F0", x"26EC", x"3EE3", x"44E3", x"31E8", x"1AEC", x"11F0", x"16FB", x"220C", x"2D1F", x"2C27",
        x"DFD1", x"B3B8", x"A3B9", x"AAC7", x"C1DA", x"DBEC", x"EFF8", x"FAFE", x"FE00", x"FF01", x"0001", x"0001", x"0101", x"0202", x"0403", x"0604",
        x"0905", x"0C06", x"1109", x"190E", x"2919", x"4329", x"623C", x"573B", x"F90A", x"BEE6", x"D2F5", x"F80E", x"2225", x"4835", x"2826", x"D304",
        x"C607", x"E11D", x"FD2B", x"1E31", x"392B", x"3916", x"1BFE", x"FBF5", x"E4F9", x"DB00", x"F7FA", x"1EEC", x"EC13", x"8163", x"816F", x"AF4A",
        x"DE32", x"F528", x"0021", x"0916", x"130A", x"1803", x"20FF", x"3AFB", x"47F8", x"35F6", x"1DF7", x"18FD", x"250E", x"3222", x"3023", x"1402",
        x"C58A", x"B992", x"B8AD", x"C4CF", x"D7EB", x"E9FD", x"F505", x"FC07", x"FE06", x"FF06", x"0005", x"0004", x"0103", x"0201", x"0300", x"06FF",
        x"09FE", x"0EFE", x"14FF", x"2004", x"340A", x"5011", x"6813", x"450F", x"DF10", x"C71C", x"E529", x"042E", x"2322", x"3702", x"19E9", x"E907",
        x"E63B", x"F15C", x"FD66", x"0D55", x"182B", x"14FA", x"04D6", x"F7C9", x"ECCB", x"E4D5", x"F3DF", x"1CE1", x"24EF", x"BD2C", x"8167", x"9673",
        x"CF67", x"ED5A", x"F54E", x"F93C", x"0529", x"111E", x"1F1E", x"331C", x"3B0A", x"2DF7", x"1FF0", x"2BFE", x"411D", x"3222", x"00E9", x"DAA5",
        x"CC97", x"D1AA", x"D9C5", x"E3E0", x"ECF5", x"F301", x"F805", x"FC06", x"FE06", x"FE05", x"FE03", x"FE01", x"FF00", x"00FE", x"02FD", x"04FB",
        x"09FA", x"0EFA", x"17FC", x"2400", x"3904", x"5106", x"6404", x"4902", x"F00C", x"D316", x"E818", x"F70F", x"00F3", x"07C6", x"0C9D", x"1097",
        x"16B2", x"19DF", x"1010", x"F323", x"E301", x"E7D2", x"EDB4", x"F2A9", x"F2A9", x"F0B1", x"FEBE", x"22C9", x"40D7", x"0303", x"AB4F", x"A97F",
        x"C97F", x"DE7F", x"DD7D", x"DC59", x"F43D", x"1238", x"223C", x"2432", x"2018", x"1C01", x"23FC", x"460D", x"4D1B", x"F6EA", x"BCA5", x"C391",
        x"D7D8", x"E2DF", x"ECE7", x"F3EF", x"F6F5", x"F8F8", x"FAFA", x"FCFB", x"FDFB", x"FDFC", x"FDFC", x"FEFC", x"FFFD", x"00FE", x"01FE", x"04FF",
        x"0900", x"1103", x"1B08", x"2A0E", x"3E15", x"541B", x"611D", x"3E0E", x"E9F0", x"D2E0", x"E4DC", x"EAD8", x"E6D0", x"E7C3", x"F7B7", x"10B0",
        x"2BB3", x"3FC4", x"39DF", x"F2F0", x"BDDF", x"C7C3", x"DEB1", x"EEA9", x"F5A8", x"F8AC", x"09B3", x"2CBC", x"51C6", x"40E0", x"F622", x"D05A",
        x"D06C", x"D269", x"C158", x"BF44", x"E93B", x"153D", x"1D3C", x"102E", x"0A1D", x"1112", x"2810", x"5616", x"350D", x"B8E7", x"A6D2", x"C6D3",
        x"D623", x"E019", x"EA0D", x"F201", x"F6F9", x"F9F6", x"FBF6", x"FDF7", x"FEF8", x"FEFA", x"FFFD", x"0000", x"0103", x"0208", x"040F", x"0818",
        x"0F23", x"182F", x"243C", x"3247", x"444E", x"554C", x"5236", x"1304", x"CCDA", x"CCD0", x"E0CD", x"E9CB", x"E7D0", x"E6D9", x"F4DF", x"0FDF",
        x"30DE", x"4DE3", x"4CED", x"F2F6", x"A9F1", x"B5E5", x"D2D9", x"EAD1", x"F6CF", x"FED4", x"12DF", x"37ED", x"5BFB", x"58FE", x"23FD", x"E601",
        x"D202", x"CD05", x"BB0E", x"C323", x"F33C", x"1847", x"1341", x"0031", x"FF24", x"0B1C", x"2615", x"5209", x"2A03", x"B21A", x"A52B", x"C62A",
        x"CA7F", x"CB70", x"D04D", x"DB26", x"E909", x"F5FC", x"FBF8", x"FEF7", x"00F9", x"02FC", x"0302", x"070D", x"0C1F", x"1137", x"1551", x"1B6B",
        x"217F", x"297F", x"307F", x"357F", x"377F", x"304E", x"1201", x"E0C7", x"C8C3", x"D0D3", x"DFDA", x"EADA", x"F0DC", x"F3E8", x"FCF6", x"11FF",
        x"3003", x"5205", x"5106", x"F1FE", x"A9FE", x"B40B", x"CC12", x"E50E", x"F90E", x"0A19", x"262F", x"4C4A", x"5B4D", x"3216", x"F8C5", x"D798",
        x"D997", x"E3B1", x"E3E4", x"F125", x"0D53", x"175F", x"0252", x"EE3D", x"F22C", x"0421", x"1816", x"39FD", x"39E8", x"EF17", x"C163", x"C47F",
        x"D377", x"B27F", x"A467", x"AF3A", x"CE15", x"EB01", x"F8FA", x"FDF6", x"04F7", x"08FC", x"0E06", x"1C19", x"2A35", x"3157", x"3478", x"357F",
        x"357F", x"2A7F", x"1671", x"042C", x"F8E9", x"EEB8", x"E5A2", x"E0AB", x"E0C5", x"E2DC", x"E4E9", x"E9EC", x"F4EB", x"FEEF", x"09FA", x"1B06",
        x"3610", x"5416", x"440F", x"E0F6", x"B8F3", x"CA0C", x"D321", x"E225", x"0027", x"1E34", x"424C", x"5458", x"1C23", x"D4C5", x"C594", x"D18E",
        x"EC9B", x"10BA", x"26F0", x"2B29", x"254A", x"124E", x"EF41", x"DB30", x"E522", x"FB19", x"0B12", x"1901", x"27E1", x"22D3", x"0AFA", x"F13F",
        x"040F", x"B72E", x"882D", x"8F1C", x"B80C", x"E202", x"F3FF", x"FCFD", x"06FD", x"0DFF", x"1803", x"2F0A", x"4215", x"4A22", x"492D", x"4436",
        x"3237", x"FF20", x"D9F8", x"D5DE", x"DDD5", x"E6D5", x"EDDB", x"F1E3", x"F2EC", x"EFF3", x"EAF8", x"EAFA", x"F3FA", x"02FA", x"11FD", x"2301",
        x"3D06", x"5609", x"3405", x"CFF9", x"C4F7", x"DEFF", x"DD07", x"E30A", x"050C", x"2D11", x"521A", x"4119", x"D4FA", x"A9DE", x"C0D9", x"D7DA",
        x"FBE0", x"2DEB", x"4FFB", x"4A0C", x"2F14", x"0D15", x"E412", x"D00E", x"DE0C", x"F70B", x"0509", x"0904", x"0EF9", x"19E9", x"23E0", x"25EB"
    );

    -- cloths, x 32: for each of the two threads, for Y, Cb and Cr: the darkest colour, then the steps of 1/256 up to 3/8, to 3/4 and to the top.
    -- The second thread's own colour is at 3/4
    type t_clr is array (0 to 255) of std_logic_vector(15 downto 0);
    constant C_CLR : t_clr := (
        x"021F", x"0025", x"0041", x"0073", x"FFB0", x"FFF7", x"FFEE", x"FFEE", x"02D4", x"002C", x"0041", x"FFE8", x"0000", x"0000", x"0000", x"0000",  -- Scarlet
        x"021F", x"0010", x"001A", x"00E3", x"FFB0", x"0024", x"002C", x"FFD1", x"02D4", x"FFFB", x"0003", x"FFFD", x"0000", x"0000", x"0000", x"0000",  --   its second thread
        x"0686", x"0054", x"007C", x"006B", x"FDF5", x"FFEE", x"FFF1", x"000E", x"0242", x"000F", x"0009", x"FFED", x"0000", x"0000", x"0000", x"0000",  -- Champagne
        x"0686", x"002E", x"004E", x"00AB", x"FDF5", x"0001", x"FFFB", x"0005", x"0242", x"001B", x"0029", x"FFD3", x"0000", x"0000", x"0000", x"0000",  --   its second thread
        x"018A", x"0022", x"0046", x"0097", x"02CA", x"0022", x"0027", x"FFE0", x"FF55", x"FFF2", x"FFEA", x"FFF9", x"0000", x"0000", x"0000", x"0000",  -- Midnight
        x"018A", x"002B", x"003A", x"00C0", x"02CA", x"0010", x"001C", x"FFE1", x"FF55", x"001F", x"0024", x"FFD9", x"0000", x"0000", x"0000", x"0000",  --   its second thread
        x"03FD", x"0033", x"004E", x"0093", x"0003", x"0000", x"FFFA", x"FFF6", x"FD6F", x"FFE2", x"FFD4", x"000E", x"0000", x"0000", x"0000", x"0000",  -- Emerald
        x"03FD", x"0051", x"0070", x"0086", x"0003", x"FFD6", x"FFCD", x"0038", x"FD6F", x"0019", x"0017", x"FFE7", x"0000", x"0000", x"0000", x"0000",  --   its second thread
        x"067A", x"0057", x"006D", x"0067", x"01CF", x"0006", x"FFFF", x"FFFB", x"FFB5", x"FFFF", x"0002", x"0001", x"0000", x"0000", x"0000", x"0000",  -- Pearl
        x"067A", x"0047", x"006C", x"0086", x"01CF", x"FFFC", x"0001", x"0001", x"FFB5", x"001F", x"0025", x"FFD2", x"0000", x"0000", x"0000", x"0000",  --   its second thread
        x"0364", x"0037", x"0062", x"008C", x"FEC9", x"FFEE", x"FFE0", x"0004", x"0256", x"001E", x"001F", x"FFE4", x"0000", x"0000", x"0000", x"0000",  -- Copper
        x"0364", x"0034", x"004B", x"00AE", x"FEC9", x"0013", x"0013", x"FFEB", x"0256", x"FFD6", x"FFD5", x"002F", x"0000", x"0000", x"0000", x"0000",  --   its second thread
        x"0200", x"0028", x"0042", x"00B3", x"028E", x"0021", x"0020", x"FFDE", x"014B", x"0011", x"0012", x"FFF4", x"0000", x"0000", x"0000", x"0000",  -- Violet
        x"0200", x"0042", x"0057", x"00A0", x"028E", x"000B", x"0015", x"FFE9", x"014B", x"FFD5", x"FFCF", x"0035", x"0000", x"0000", x"0000", x"0000",  --   its second thread
        x"001D", x"000F", x"002D", x"0090", x"0074", x"0003", x"0004", x"0008", x"FFED", x"0000", x"FFFF", x"FFFB", x"0000", x"0000", x"0000", x"0000",  -- Black
        x"001D", x"0021", x"0029", x"00D3", x"0074", x"FFFA", x"FFFA", x"0006", x"FFED", x"0020", x"0027", x"FFD5", x"0000", x"0000", x"0000", x"0000"   --   its second thread
    );

    -- a quarter of a sine
    type t_sin is array (0 to 255) of std_logic_vector(15 downto 0);
    function f_sin return t_sin is
        variable t : t_sin;
    begin
        for i in 0 to 255 loop
            t(i) := std_logic_vector(to_unsigned(integer(1023.0 * sin((real(i) + 0.5) * MATH_PI / 512.0)), 16));
        end loop;
        return t;
    end function;
    constant C_SIN : t_sin := f_sin;

    -- the lean to the lamp (1/32) -> satin: light (256 = 1) and how far it is from the gleam's middle, squared;
    -- velvet (from 256 on): the part of the light that goes where the cloth faces us, and the light
    type t_lit is array (0 to 511) of std_logic_vector(15 downto 0);
    function f_lit return t_lit is
        variable t    : t_lit;
        variable s, x, c, y : real;
        variable a, b : integer;
        function lim(v : real) return integer is
        begin
            if v <= 0.0 then
                return 0;
            elsif v >= 255.0 then
                return 255;
            end if;
            return integer(floor(v));
        end function;
    begin
        for i in 0 to 255 loop
            s := real(i) / 32.0;
            if i > 127 then
                s := s - 8.0;
            end if;
            a := lim(256.0 * ((0.50 + 0.72 * s) / sqrt(1.0 + s * s) + 0.02));
            b := lim(32.0 * ((s - 0.46) / 0.27) ** 2);
            t(i) := std_logic_vector(to_unsigned(a, 8)) & std_logic_vector(to_unsigned(b, 8));
            x := 1.25 * (1.0 - 0.68 / (exp(2.6 * s) + 1.0));                                  -- 0.66 + 0.34 tanh 1.3 s
            c := s * s / (1.0 + s * s);
            y := 0.0;
            if c > 0.0 then
                y := exp(0.8 * log(c));
            end if;
            a := lim(128.0 * x * (1.0 - y));
            b := lim(128.0 * (x + 0.05));
            t(i + 256) := std_logic_vector(to_unsigned(a, 8)) & std_logic_vector(to_unsigned(b, 8));
        end loop;
        return t;
    end function;
    constant C_LIT : t_lit := f_lit;

    -- the lean across -> satin: how much light is left and the gleam's distance; velvet: what is left, and no gleam
    function f_acr return t_lit is
        variable t    : t_lit;
        variable s    : real;
        variable a, b : integer;
    begin
        for i in 0 to 255 loop
            s := real(i) / 32.0;
            if i > 127 then
                s := s - 8.0;
            end if;
            a := integer(floor(255.9 / sqrt(1.0 + s * s)));
            b := 255;
            if abs(s) < 0.76 then
                b := integer(floor(32.0 * (s / 0.27) ** 2));
            end if;
            t(i)       := std_logic_vector(to_unsigned(a, 8)) & std_logic_vector(to_unsigned(b, 8));
            t(i + 256) := std_logic_vector(to_unsigned(integer(floor(255.9 / (1.0 + s * s))), 8)) & x"FF";
        end loop;
        return t;
    end function;
    constant C_ACR : t_lit := f_acr;

    -- the gleam, by its squared distance: 0.62 of white (bits 9 .. 0), and how much of the cloth's own colour is left in it, 15 = all (13 .. 10)
    function f_glm return t_sin is
        variable t : t_sin := (others => (others => '0'));
        variable g : real;
    begin
        for i in 0 to 255 loop
            g := exp(-real(i) / 32.0);
            if i = 255 then
                g := 0.0;
            end if;
            t(i) := "00" & std_logic_vector(to_unsigned(integer(15.0 - 9.0 * g ** 1.6), 4)) & std_logic_vector(to_unsigned(integer(634.0 * g), 10));
        end loop;
        return t;
    end function;
    constant C_GLM : t_sin := f_glm;
    ---------------------------------------------------------------------------

    signal s_rs_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_pmq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_acq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_stq  : std_logic_vector(31 downto 0) := (others => '0');
    signal s_rgq  : std_logic_vector(11 downto 0) := (others => '0');
    signal s_cpq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_fbq  : std_logic_vector(31 downto 0) := (others => '0');
    signal s_pyq, s_puq, s_pvq : std_logic_vector(7 downto 0) := (others => '0');
    signal s_tlq, s_clq, s_snq, s_ltq, s_acr, s_glq : std_logic_vector(15 downto 0) := (others => '0');   -- tables

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_rs  : signal is true;
    attribute no_rw_check of r_acc : signal is true;
    attribute no_rw_check of r_st  : signal is true;
    attribute no_rw_check of r_rg  : signal is true;
    attribute no_rw_check of r_cp  : signal is true;
    attribute no_rw_check of r_pm  : signal is true;
    attribute no_rw_check of r_fb  : signal is true;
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
    signal s_xe   : unsigned(10 downto 0) := to_unsigned(1980, 11);  -- s_x where the drawn line ends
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
    signal r_odd  : std_logic := '0';                                -- every other line (dither)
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
    signal s_kn   : signed(16 downto 0) := (others => '0');          -- the soft ends of the levels
    signal s_kin  : std_logic := '0';
    signal s_w    : unsigned(11 downto 0) := (others => '0');
    signal s_hv   : unsigned(11 downto 0);                           -- the billows (p_own): at q = 3 the value of cell s_x(10 downto 3) - 3
    signal s_twd  : unsigned(11 downto 0) := (others => '0');
    signal s_twa  : unsigned(9 downto 0) := (others => '0');
    signal s_twe, s_cwe : std_logic := '0';

    -- Osc
    signal o_y0   : unsigned(9 downto 0) := (others => '0');         -- how far they have drifted, down and across
    signal o_dr   : unsigned(10 downto 0) := (others => '0');
    signal o_y    : unsigned(9 downto 0) := (others => '0');
    signal o_x, o_off, o_vx : unsigned(10 downto 0) := (others => '0');
    signal o_vy   : unsigned(8 downto 0) := (others => '0');
    signal o_c    : unsigned(2 downto 0);                            -- which globe: its size
    signal o_ss   : unsigned(16 downto 0);
    signal o_a    : unsigned(7 downto 0);
    signal o_dy2, o_sum : unsigned(14 downto 0) := (others => '0');
    signal o_in   : std_logic := '0';
    signal o_e    : unsigned(12 downto 0) := (others => '0');
    signal o_k    : signed(13 downto 0) := (others => '0');
    signal o_l    : unsigned(11 downto 0) := (others => '0');

    -- billows: two waves that bend each other, 4096 = a turn. On this line (x 8), on this cell
    signal n_r1, n_r2, n_r3 : unsigned(14 downto 0) := (others => '0');
    signal n_w1, n_w2, n_w3 : unsigned(11 downto 0) := (others => '0');
    signal n_bl, n_sg : std_logic := '0';
    signal n_p, n_f : unsigned(11 downto 0) := (others => '0');
    signal n_v    : signed(10 downto 0) := (others => '0');
    signal n_t, n_s3 : signed(10 downto 0) := (others => '0');
    signal n_h    : signed(11 downto 0) := (others => '0');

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
    signal w_x, w_thr, w_low, w_g, w_b, w_sh, w_cam, w_rd, w_cz, w_oy, w_ox, w_l : std_logic;

    -- what it hands out
    signal s_low  : unsigned(11 downto 0) := to_unsigned(512, 12);   -- the dark bound
    signal s_g    : unsigned(11 downto 0) := to_unsigned(364, 12);   -- gain x 256
    signal s_bc   : unsigned(5 downto 0) := to_unsigned(32, 6);      -- the step of the smoothing, x 64
    signal s_si   : unsigned(3 downto 0) := (others => '0');         -- its delay across: cells and pixels
    signal s_sf   : unsigned(2 downto 0) := (others => '0');
    signal s_nc   : unsigned(5 downto 0) := (others => '0');         -- 63 - camera strength
    signal s_ri   : unsigned(4 downto 0) := (others => '0');         -- which number comes next
    signal s_c0, s_c1, s_c2, s_c3 : signed(7 downto 0) := (others => '0');   -- the scene's slopes, turned to the lamp's way
    signal s_f0, s_f1, s_f2, s_f3 : signed(7 downto 0) := (others => '0');   -- the folds' slopes, the same
    signal s_dx   : unsigned(13 downto 0) := (others => '0');        -- texels a cell, 1.13
    signal s_dl   : unsigned(12 downto 0) := (others => '0');        -- texels a line, 0.16
    signal s_fx   : unsigned(15 downto 0) := (others => '0');        -- the folds' place at the left edge, 6.10
    signal s_fy   : unsigned(13 downto 0) := (others => '0');        -- their row, 4.10
    signal s_gx   : unsigned(10 downto 0) := (others => '0');        -- the small folds against twice that: 6.5
    signal s_gy   : unsigned(8 downto 0) := (others => '0');         -- 4.5
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11
    signal s_flip : std_logic;                                       -- S7: dark places stand high

    -- the picture on the way out: "f" = d_u(2 downto 0)
    signal d_u    : unsigned(10 downto 0) := (others => '0');
    signal d_ra   : unsigned(9 downto 0) := (others => '0');
    signal d_q1, d_q2, d_q3, d_q4 : unsigned(11 downto 0) := (others => '0');
    signal d_e1, d_e2 : signed(12 downto 0) := (others => '0');
    signal d_a    : signed(13 downto 0) := (others => '0');
    signal d_b    : signed(7 downto 0) := (others => '0');
    signal d_p    : signed(21 downto 0);                             -- the product: two halves, added where it is used
    signal d_pl, d_ph : signed(17 downto 0) := (others => '0');
    signal d_tn, d_t1, d_t2, d_t3 : unsigned(11 downto 0) := (others => '0');
    signal d_gx, d_gy, d_gyh : signed(12 downto 0) := (others => '0');
    signal d_ac   : signed(15 downto 0) := (others => '0');          -- a slope: two products, 256 = 1
    signal d_sln, d_sl0, d_stn, d_st0 : signed(10 downto 0) := (others => '0');
    signal d_t    : unsigned(14 downto 0) := (others => '0');
    signal d_ts   : signed(12 downto 0) := (others => '0');
    signal d_sl, d_st : signed(13 downto 0) := (others => '0');
    signal d_sls, d_sts : signed(11 downto 0) := (others => '0');

    -- the folds, once a line
    signal t_l    : signed(21 downto 0) := (others => '0');          -- how far the next line is from the middle, in texels, 6.16
    signal t_bk   : std_logic := '0';                                -- the half of r_fb being written
    signal t_go   : std_logic_vector(2 downto 0) := (others => '0');
    signal t_run, t_we : std_logic := '0';
    signal t_n    : unsigned(9 downto 0) := (others => '0');         -- small, column, step
    signal t_y0   : unsigned(13 downto 0) := (others => '0');
    signal t_y1   : unsigned(8 downto 0) := (others => '0');
    signal t_ad   : unsigned(9 downto 0) := (others => '0');
    signal t_r1, t_r2, t_r3 : std_logic_vector(15 downto 0) := (others => '0');
    signal t_v    : unsigned(4 downto 0) := (others => '0');
    signal t_d    : signed(8 downto 0) := (others => '0');
    signal t_b, t_b1 : signed(7 downto 0) := (others => '0');
    signal t_pl   : signed(11 downto 0) := (others => '0');
    signal t_ph   : signed(10 downto 0) := (others => '0');
    signal t_sa, t_sb, t_ma : signed(8 downto 0) := (others => '0');
    signal t_mb   : signed(7 downto 0) := (others => '0');
    signal t_ml, t_mh : signed(12 downto 0) := (others => '0');
    signal t_ac, t_fh : signed(11 downto 0) := (others => '0');
    signal t_wa   : unsigned(6 downto 0) := (others => '0');

    -- the folds, once a cell
    signal k_fs   : std_logic := '0';                                -- the line's first column
    signal k_e, k_d : signed(12 downto 0) := (others => '0');
    signal k_g    : unsigned(11 downto 0) := (others => '0');        -- the brightness, softened along the line
    signal k_x0   : unsigned(18 downto 0) := (others => '0');        -- where the tile is read, 6.13; for the big folds and the small, 6.5
    signal k_xa, k_x1 : unsigned(10 downto 0) := (others => '0');
    signal k_ua, k_u1 : unsigned(4 downto 0) := (others => '0');
    signal k_ra   : unsigned(7 downto 0) := (others => '0');
    signal k_l1, k_l2, k_l3 : std_logic_vector(23 downto 0) := (others => '0');
    signal k_a    : signed(12 downto 0) := (others => '0');
    signal k_u    : unsigned(4 downto 0) := (others => '0');
    signal k_b0, k_b1 : signed(11 downto 0) := (others => '0');
    signal k_pl   : signed(15 downto 0) := (others => '0');
    signal k_ph   : signed(14 downto 0) := (others => '0');
    signal k_v, k_fl, k_ft : signed(11 downto 0) := (others => '0'); -- the folds' two slopes, 256 = 1
    signal e_sl0, e_st0 : signed(11 downto 0) := (others => '0');
    signal e_sls, e_sts : signed(12 downto 0) := (others => '0');
    signal e_sl, e_st : signed(13 downto 0) := (others => '0');

    -- the palette
    signal q_run  : std_logic := '0';
    signal q_z    : unsigned(2 downto 0) := (others => '0');
    signal q_n    : unsigned(12 downto 0) := (others => '0');        -- thread, part, colour, step
    signal q_ad   : unsigned(7 downto 0) := (others => '0');
    signal q_ac   : signed(15 downto 0) := (others => '0');

    -- light and colour
    signal a0_l, a0_c : signed(14 downto 0) := (others => '0');
    signal a1_l, a1_c : signed(7 downto 0) := (others => '0');
    signal a1_d   : unsigned(1 downto 0) := (others => '0');
    signal a_r    : std_logic_vector(75 downto 70) := (others => '0');   -- the second thread
    signal a3_l, a3_c : std_logic_vector(15 downto 0) := (others => '0');
    signal a4_l, a4_h : signed(12 downto 0) := (others => '0');
    signal a4_x, a5_x : unsigned(7 downto 0) := (others => '0');
    signal a4_g, a5_g, a6_g, a7_g, a8_g : unsigned(7 downto 0) := (others => '0');   -- how far from the gleam's middle, squared
    signal a5_p   : signed(16 downto 0) := (others => '0');
    signal a6_b   : signed(10 downto 0) := (others => '0');
    signal a7_b   : signed(11 downto 0) := (others => '0');
    signal a8_p   : unsigned(8 downto 0) := (others => '0');
    signal a10_y  : unsigned(7 downto 0) := (others => '0');
    signal a10_u, a10_v : signed(7 downto 0) := (others => '0');
    signal a10_k  : unsigned(3 downto 0) := (others => '0');
    signal a11_u, a11_v : signed(11 downto 0) := (others => '0');
    signal a10_g  : unsigned(9 downto 0) := (others => '0');
    signal a11_s  : unsigned(10 downto 0) := (others => '0');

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
                    s_vc <= "11"; s_wm1 <= to_unsigned(719, 11);  s_xe <= to_unsigned(780, 11);  s_cvx <= to_unsigned(16, 5); s_cvy <= to_unsigned(18, 5);
                when 8 | 12 =>                                                 -- 576
                    s_vc <= "10"; s_wm1 <= to_unsigned(719, 11);  s_xe <= to_unsigned(780, 11);  s_cvx <= to_unsigned(16, 5); s_cvy <= to_unsigned(15, 5);
                when 5 | 6 | 14 =>                                             -- 720p
                    s_vc <= "01"; s_wm1 <= to_unsigned(1279, 11); s_xe <= to_unsigned(1340, 11); s_cvx <= to_unsigned(12, 5); s_cvy <= to_unsigned(12, 5);
                when others =>                                                 -- 1080
                    s_vc <= "00"; s_wm1 <= to_unsigned(1919, 11); s_xe <= to_unsigned(1980, 11); s_cvx <= to_unsigned(8, 5);  s_cvy <= to_unsigned(8, 5);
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
                r_odd <= s_ln(0);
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

            -- the drawn line: as long as the one that came in, 62 clocks later
            if s_x = C_T - 7 then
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
    begin
        if rising_edge(clk) then
            v_q := s_x(2 downto 0);
            if s_fld = '1' then
                o_y <= o_y0;
            elsif s_av(7) = '1' and s_av(6) = '0' and r_lst = '1' then
                o_y <= o_y + s_cvy;
            end if;
            -- across; between the lines the same registers hold the way down
            if g_go = '1' then
                if s_vc(1) = '1' then o_x <= to_unsigned(240, 11); else o_x <= (others => '0'); end if;   -- (SD shows the middle)
                if o_y(9) = '1' then
                    o_off <= (unsigned'("000") - o_dr(10 downto 8)) & not o_dr(7 downto 0);
                else
                    o_off <= o_dr;
                end if;
            elsif g_avid = '0' then
                o_x   <= '0' & o_y;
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
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Billows (what K6 = 0 % leaves): 1/2 + 1/4 sin(p1) + 1/4 sin(p2); p1 is bent by a sine of the row, p2 by a sine of the column. One
    -- sine table, three reads a cell: q = 0 the column's, 5 p2, 6 p1; the row's between the lines (n_bl)
    ---------------------------------------------------------------------------
    p_own : process(clk)
        variable v_q  : unsigned(2 downto 0);
        variable v_a1, v_a2 : unsigned(6 downto 0);
        variable v_b1, v_b2, v_b3 : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            v_q := s_x(2 downto 0);
            case s_vc is                                                       -- a cell is 8, 12, 16, 16 wide
                when "00"   => v_a1 := to_unsigned(50, 7);  v_a2 := to_unsigned(28, 7);
                when "01"   => v_a1 := to_unsigned(75, 7);  v_a2 := to_unsigned(42, 7);
                when others => v_a1 := to_unsigned(100, 7); v_a2 := to_unsigned(56, 7);
            end case;
            case to_integer(unsigned(s_vc & s_il)) is                          -- a line is 1, 1.5, 1.875, 2.25 high, twice that when interlaced
                when 0      => v_b1 := to_unsigned(20, 8); v_b2 := to_unsigned(56, 8);  v_b3 := to_unsigned(32, 8);
                when 1      => v_b1 := to_unsigned(40, 8); v_b2 := to_unsigned(112, 8); v_b3 := to_unsigned(64, 8);
                when 2 | 3  => v_b1 := to_unsigned(30, 8); v_b2 := to_unsigned(84, 8);  v_b3 := to_unsigned(48, 8);
                when 4      => v_b1 := to_unsigned(38, 8); v_b2 := to_unsigned(105, 8); v_b3 := to_unsigned(60, 8);
                when 5      => v_b1 := to_unsigned(76, 8); v_b2 := to_unsigned(210, 8); v_b3 := to_unsigned(120, 8);
                when 6      => v_b1 := to_unsigned(45, 8); v_b2 := to_unsigned(126, 8); v_b3 := to_unsigned(72, 8);
                when others => v_b1 := to_unsigned(90, 8); v_b2 := to_unsigned(252, 8); v_b3 := to_unsigned(144, 8);
            end case;

            -- lines (three more bits). The first eight rows start slowly, so the cloth lies level at the top edge
            if w_rd = '1' and s_ri(4) = '0' and s_ri(3 downto 1) = "111" then
                if s_ri(0) = '0' then
                    n_r1 <= unsigned(c_a(14 downto 0));
                else
                    n_r2 <= unsigned(c_a(14 downto 0));
                end if;
            elsif w_rd = '1' and s_ri = 16 then
                n_r3 <= unsigned(c_a(15 downto 1));
            elsif s_av(7) = '1' and s_av(6) = '0' and (r_row(7 downto 3) /= 0 or r_fy < r_row(2 downto 0)) then
                n_r1 <= n_r1 + v_b1;
                n_r2 <= n_r2 + v_b2;
                n_r3 <= n_r3 + v_b3;
            end if;

            -- cells
            if g_avid = '1' and s_av(5) = '0' then
                n_w1 <= n_r1(14 downto 3);
                n_w2 <= n_r2(14 downto 3);
                n_w3 <= (others => '0');
                n_bl <= '0';
            else
                if s_x = s_xe then
                    n_bl <= '1';
                end if;
                if n_bl = '1' then
                    n_w3 <= n_r3(14 downto 3);
                elsif v_q = 7 then
                    n_w1 <= n_w1 + v_a1;
                    n_w2 <= n_w2 - v_a2;
                    n_w3 <= n_w3 + v_a2;
                end if;
            end if;

            -- the sine
            if n_bl = '0' and (v_q = 5 or v_q = 6) then
                n_p <= n_f;
            else
                n_p <= n_w3;
            end if;
            s_snq <= C_SIN(to_integer(n_p(9 downto 2) xor (7 downto 0 => n_p(10))));
            n_sg  <= n_p(11);
            if n_sg = '1' then
                n_v <= -signed(s_snq(10 downto 0));
            else
                n_v <= signed(s_snq(10 downto 0));
            end if;
            n_t <= n_v - shift_right(n_v, 2);
            if n_bl = '1' then
                n_s3 <= n_t;
            end if;
            if v_q = 4 then
                n_f <= unsigned(signed(n_w2) + resize(n_t, 12));
            else
                n_f <= unsigned(signed(n_w1) + resize(n_s3, 12));
            end if;
            if v_q = 0 then
                n_h <= resize(n_v, 12);
            elsif v_q = 1 then
                n_h <= n_h + resize(n_v, 12);
            end if;
        end if;
    end process;

    s_hv <= unsigned(not n_h(11 downto 11)) & unsigned(n_h(10 downto 0));

    ---------------------------------------------------------------------------
    -- Cells. A cell's last pixel is at t5 in the clock before q = 0. On the last line of its row:
    --   q = 1 (cell + 1)   V1 += b (mean - V1)        4  V2 += b (V1 - V2)        7  H1 += b (V2 - H1)
    --   q = 2 (cell + 2)   H2 += b (H1 - H2)          5  (H2 - low) x gain, two halves
    --   q = 3 (cell + 3)   billows + camera strength (.. - billows)                 6  into the ring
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
            -- (within an eighth of either end, and beyond it, only a quarter of a change is left)
            s_kin <= '0';
            if s_gs(19) = '1' or s_gs(18 downto 11) = 0 then
                s_kn <= resize(s_gs(19 downto 4), 17) + 384;
            else
                s_kn <= resize(s_gs(19 downto 4), 17) + 2688;
                if s_gs(18 downto 14) = 0 and s_gs(13 downto 11) /= "111" then
                    s_kin <= '1';
                end if;
            end if;
            if s_kin = '1' then
                v_w := unsigned(s_gs(13 downto 2));
            elsif s_kn(16) = '1' then
                v_w := (others => '0');
            elsif s_kn(15 downto 12) /= "0000" then
                v_w := (others => '1');
            else
                v_w := unsigned(s_kn(11 downto 0));
            end if;
            if v_q = 2 then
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
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= "000000" & std_logic_vector(s_cnt);
                when 9      => c_in <= "000000" & (not s_vc(1) and not s_vc(0)) & (not s_vc(1) and s_vc(0)) & s_vc(1) & "0000000";
                when 10     => c_in <= x"000" & "00" & s_vc;
                when 11     => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 12     => c_in <= x"00" & "00" & (s_sw(2) and s_slow) & s_sw(2) & (s_sw(2) xor s_slow) & (not s_sw(2) and not s_slow) & "00";
                when 13     => c_in <= x"0" & "000" & (s_sw(2) and s_slow) & s_sw(2) & (s_sw(2) xor s_slow) & (not s_sw(2) and not s_slow) & "00000";
                when 14     => c_in <= (others => not s_il);
                when 15     => c_in <= "00" & s_sw(2) & s_sw(2) & not s_sw(2) & "00000000000";
                when others => c_in <= (others => '-');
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
    w_rd  <= c_ow and c_ir(7) and c_ir(1);
    w_cz  <= c_ow and c_ir(6) and c_ir(3);
    w_oy  <= c_ow and c_ir(7) and c_ir(0);
    w_ox  <= c_ow and c_ir(6) and c_ir(4);
    w_l   <= w_rd and s_ri(4) and s_ri(0);                                    -- number 17

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x   = '1' then c_xr  <= std_logic_vector(c_a(1 downto 0)); end if;
            if w_low = '1' then s_low <= unsigned(c_a(14 downto 3)); end if;
            if w_g   = '1' then s_g   <= unsigned(c_a(15 downto 4)); end if;
            if w_b   = '1' then s_bc  <= unsigned(c_a(14 downto 9)); end if;
            if w_sh  = '1' then s_si  <= unsigned(c_a(14 downto 11)); s_sf <= unsigned(c_a(10 downto 8)); end if;
            if w_cam = '1' then s_nc  <= not unsigned(c_a(14 downto 9)); end if;
            if w_oy  = '1' then o_y0  <= unsigned(c_a(9 downto 0)); end if;
            if w_ox  = '1' then o_dr  <= unsigned(c_a(10 downto 0)); end if;
            if s_fld = '1' then
                s_sw <= registers_in(6)(4 downto 0);
                s_ri <= (others => '0');
            elsif w_rd = '1' then
                s_ri <= s_ri + 1;
                case to_integer(s_ri) is                                       -- 14 .. 16 go to p_own, 17 to p_down
                    when 0      => s_c0 <= c_a(12 downto 5);
                    when 1      => s_c1 <= c_a(12 downto 5);
                    when 2      => s_c2 <= c_a(12 downto 5);
                    when 3      => s_c3 <= c_a(12 downto 5);
                    when 4      => s_f0 <= c_a(13 downto 6);
                    when 5      => s_f1 <= c_a(13 downto 6);
                    when 6      => s_f2 <= c_a(13 downto 6);
                    when 7      => s_f3 <= c_a(13 downto 6);
                    when 8      => s_dx <= unsigned(c_a(13 downto 0));
                    when 9      => s_dl <= unsigned(c_a(12 downto 0));
                    when 10     => s_fx <= unsigned(c_a(15 downto 0));
                    when 11     => s_fy <= unsigned(c_a(13 downto 0));
                    when 12     => s_gx <= unsigned(c_a(15 downto 5));
                    when 13     => s_gy <= unsigned(c_a(13 downto 5));
                    when others => null;
                end case;
            end if;
        end if;
    end process;

    s_flip <= s_sw(0);

    ---------------------------------------------------------------------------
    -- The way out. d_u(10 downto 3) = the column being fetched + 3 (its place in the ring); f = d_u(2 downto 0).
    --   f = 2 .. 5   the four rows above this line, A B C D (row - 4 .. row - 1; the top row stands for what is above it)
    --              In row 0 that is the last field's top row (r_cp, kept in row 2); row 1 goes over from it to this field's
    --   7, 1         loads for brightness B + (C - B) y and slope down, (C - A) at B to (D - B) at C
    -- With c the column whose brightness d_tn holds from f = 2 on, d_gx and d_gyh (from f = 3 and 4 on) are the slopes of column c - 1, in
    -- 1/4096 of the range over two cells:
    --   3 .. 6       loads for the slope to the lamp (two products) and the slope across (two more)
    --   5, 6, 7      the slope to the lamp, then kept within 3.75        7, 0, 1  the slope across
    --   7            the pixels between columns c - 3 and c - 2 start; eight steps
    ---------------------------------------------------------------------------
    d_p <= shift_left(resize(d_ph, 22), 4) + d_pl;

    p_dis : process(clk)
        variable f    : unsigned(2 downto 0);
        variable v_u  : unsigned(11 downto 0);
        variable v_sl : unsigned(2 downto 0);
        variable v_t  : unsigned(12 downto 0);
        variable v_a  : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            v_u := (s_x & '1') + (s_sf & '1');
            d_u <= v_u(11 downto 1);
            f   := d_u(2 downto 0);

            -- addresses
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
            d_q2 <= d_q1;
            d_q3 <= d_q2;
            d_q4 <= d_q3;
            d_e1 <= f_s(d_q1) - f_s(d_q3);

            -- the multiplier
            case to_integer(f) is
                when 7      => d_a <= resize(f_s(d_q1) - f_s(d_q2), 14);
                when 1      => d_a <= resize(d_e1, 14) - resize(d_e2, 14);
                when 3 | 5  => d_a <= resize(d_gx, 14);
                when others => d_a <= resize(d_gyh, 14);
            end case;
            case to_integer(f) is
                when 7 | 1  => d_b <= resize(f_s(r_fy), 8);
                when 3      => d_b <= s_c0;
                when 4      => d_b <= s_c1;
                when 5      => d_b <= s_c2;
                when others => d_b <= s_c3;
            end case;
            d_pl <= f_mul(d_a, unsigned(d_b(3 downto 0)));
            d_ph <= f_muls(d_a, d_b(7 downto 4));

            -- brightness, slopes
            v_t := unsigned(f_s(d_q4) + d_p(15 downto 3));
            if f = 1 then
                d_tn <= v_t(11 downto 0);
                d_t1 <= d_tn;
                d_t2 <= d_t1;
                d_t3 <= d_t2;
            end if;
            d_gx <= f_s(d_tn) - f_s(d_t2);
            if f = 0 then
                d_e2 <= d_e1;
            end if;
            if f = 3 then
                d_gy  <= d_e2 + d_p(15 downto 3);
                d_gyh <= d_gy;
            end if;

            -- to the lamp and across
            if f = 5 or f = 7 then
                d_ac <= d_p(21 downto 6);
            else
                d_ac <= d_ac + d_p(21 downto 6);
            end if;
            v_a := d_ac(10 downto 0);
            if d_ac(15) = '0' and (d_ac(14 downto 10) /= "00000" or d_ac(9 downto 6) = "1111") then
                v_a := to_signed(959, 11);
            elsif d_ac(15) = '1' and (d_ac(14 downto 10) /= "11111" or d_ac(9 downto 6) = "0000") then
                v_a := to_signed(-960, 11);
            end if;
            if f = 7 then
                d_sln <= v_a;
            end if;
            if f = 1 then
                d_stn <= v_a;
            end if;

            -- eight steps from one column to the next
            if f = 7 then
                d_t   <= d_t3 & "000";
                d_ts  <= f_s(d_t2) - f_s(d_t3);
                d_sl  <= shift_left(resize(d_sl0, 14), 3);
                d_sls <= resize(d_sln, 12) - resize(d_sl0, 12);
                d_sl0 <= d_sln;
                d_st  <= shift_left(resize(d_st0, 14), 3);
                d_sts <= resize(d_stn, 12) - resize(d_st0, 12);
                d_st0 <= d_stn;
            else
                d_t   <= unsigned(signed(d_t) + resize(d_ts, 15));
                d_sl  <= d_sl + resize(d_sls, 14);
                d_st  <= d_st + resize(d_sts, 14);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Folds, down the screen: at the start of a line the 2 x 64 slopes of the next one. Four clocks a column: two rows of the tile, mixed (a =
    -- slope across, b = slope down); a P + b Q = the slope to the lamp, a R + b S = the slope across (256 = 1), written 13 clocks after the
    -- column's first. The small folds are the same tile at half the size.
    ---------------------------------------------------------------------------
    p_rtl : process(clk)
    begin
        if rising_edge(clk) then
            s_tlq <= C_TILE(to_integer(t_ad));
        end if;
    end process;

    p_rfb : process(clk)
    begin
        if rising_edge(clk) then
            if t_we = '1' then
                r_fb(to_integer(t_bk & t_wa)) <= x"00" & std_logic_vector(t_fh) & std_logic_vector(t_ac);
            end if;
            s_fbq <= r_fb(to_integer(k_ra));
        end if;
    end process;

    p_down : process(clk)
        variable v_ph : unsigned(1 downto 0);
        variable v_r  : unsigned(3 downto 0);
        variable v_m  : signed(13 downto 0);
        variable v_p  : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            v_ph := t_n(1 downto 0);

            -- the next line
            t_go <= t_go(1 downto 0) & (g_go or w_l);
            if g_go = '1' then
                t_l  <= t_l + f_s(s_dl);
                t_bk <= not t_bk;
            elsif w_l = '1' then
                t_l  <= shift_left(resize(c_a(15 downto 0), 22), 6);
            end if;
            t_y0 <= unsigned(t_l(19 downto 6)) + s_fy;
            t_y1 <= t_y0(12 downto 4) + s_gy;
            if t_go(2) = '1' then
                t_run <= '1';
                t_n   <= (others => '0');
            elsif t_run = '1' then
                t_n <= t_n + 1;
                if t_n = 522 then
                    t_run <= '0';
                end if;
            end if;

            -- two rows of the tile
            if t_n(8) = '1' then
                v_r := t_y1(8 downto 5);
            else
                v_r := t_y0(13 downto 10);
            end if;
            if t_n(0) = '1' then
                v_r := v_r + 1;
            end if;
            t_ad <= v_r & t_n(7 downto 2);
            t_r1 <= s_tlq;
            t_r2 <= t_r1;
            t_r3 <= t_r2;
            if v_ph = 3 then
                if t_n(8) = '1' then
                    t_v <= t_y1(4 downto 0);
                else
                    t_v <= t_y0(9 downto 5);
                end if;
            end if;

            -- mixed: a at step 2, b at step 3 (254 = 1)
            if t_n(0) = '0' then
                t_d <= resize(signed(t_r1(15 downto 8)), 9) - resize(signed(t_r2(15 downto 8)), 9);
                t_b <= signed(t_r2(15 downto 8));
            else
                t_d <= resize(signed(t_r2(7 downto 0)), 9) - resize(signed(t_r3(7 downto 0)), 9);
                t_b <= signed(t_r3(7 downto 0));
            end if;
            t_pl <= f_mul(t_d, t_v(2 downto 0));
            t_ph <= f_mul(t_d, t_v(4 downto 3));
            t_b1 <= t_b;
            v_m  := shift_left(resize(t_ph, 14), 3) + resize(t_pl, 14);
            if v_ph = 2 then
                t_sa <= shift_left(resize(t_b1, 9), 1) + v_m(12 downto 4);
            end if;
            if v_ph = 3 then
                t_sb <= shift_left(resize(t_b1, 9), 1) + v_m(12 downto 4);
            end if;

            -- turned to the lamp's way
            if t_n(0) = '1' then
                t_ma <= t_sa;
            else
                t_ma <= t_sb;
            end if;
            case to_integer(v_ph) is
                when 3      => t_mb <= s_f0;
                when 0      => t_mb <= s_f1;
                when 1      => t_mb <= s_f2;
                when others => t_mb <= s_f3;
            end case;
            t_ml <= f_mul(t_ma, unsigned(t_mb(3 downto 0)));
            t_mh <= f_muls(t_ma, t_mb(7 downto 4));
            v_p  := shift_left(resize(t_mh, 17), 4) + resize(t_ml, 17);
            if t_n(0) = '1' then
                t_ac <= resize(v_p(16 downto 6), 12);
            else
                t_ac <= t_ac + resize(v_p(16 downto 6), 12);
            end if;
            if v_ph = 3 then
                t_fh <= t_ac;
            end if;
            t_we <= '0';
            if v_ph = 0 and t_run = '1' and t_n(9 downto 2) >= 3 then
                t_we <= '1';
            end if;
            if t_go(2) = '1' then
                t_wa <= (others => '0');
            elsif t_we = '1' then
                t_wa <= t_wa + 1;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Folds, across: twice a cell the place in the line of slopes moves on by half a cell and by half of ten times the change of the brightness
    -- (all of it: five texels). The brightness was softened along the line, an eighth a cell, so the folds bend round what is bright.
    -- Straight lines between the texels, and between the places: e_sl, e_st, four steps. r = f(1 downto 0):
    --   the place moves at r = 1, 2, 3 and is taken over at 0; the slopes beside it are read at 1 .. 4, mixed at 5 .. 8, there at 11, 12
    ---------------------------------------------------------------------------
    p_across : process(clk)
        variable f    : unsigned(2 downto 0);
        variable r    : unsigned(1 downto 0);
        variable v_ld : std_logic;
        variable v_g  : unsigned(11 downto 0);
        variable v_i  : unsigned(5 downto 0);
        variable v_a, v_b : unsigned(18 downto 0);
        variable v_m  : signed(17 downto 0);
        variable v_h  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            f := d_u(2 downto 0);
            r := f(1 downto 0);
            k_fs <= '0';
            if d_u(10 downto 3) = 2 then
                k_fs <= '1';
            end if;
            v_g := k_g and (11 downto 0 => not k_fs);
            k_e <= f_s(d_tn) - f_s(v_g);                                       -- f = 2
            if f = 3 then
                if k_fs = '1' then
                    k_d <= k_e;
                else
                    k_d <= shift_right(k_e, 3);
                end if;
            end if;
            if f = 4 then
                k_g <= unsigned(resize(f_s(v_g) + k_d, 12));
            end if;

            -- the place: up to the first column's change (d_u = 20) at the left edge
            v_ld := '0';
            if d_u(10 downto 5) = 0 and (d_u(4) = '0' or d_u(3 downto 2) = "00") then
                v_ld := '1';
            end if;
            v_a := k_x0;
            if v_ld = '1' then
                v_a := unsigned(t_l(21 downto 3));
                v_b := s_fx & "000";
            elsif r = 1 then
                v_b := unsigned(shift_left(resize(k_d, 19), 2));
            elsif r = 2 then
                v_b := unsigned(resize(k_d, 19));
            else
                v_b := resize(s_dx(13 downto 1), 19);
            end if;
            if v_ld = '1' or r /= 0 then
                k_x0 <= v_a + v_b;
            end if;
            if r = 0 then
                k_xa <= k_x0(18 downto 8);
                k_x1 <= k_x0(17 downto 7) + s_gx;
                k_ua <= k_xa(4 downto 0);
                k_u1 <= k_x1(4 downto 0);
            end if;

            -- two neighbours of the big folds, two of the small
            if r = 1 or r = 2 then
                v_i := k_xa(10 downto 5);
            else
                v_i := k_x1(10 downto 5);
            end if;
            if r(0) = '0' then
                v_i := v_i + 1;
            end if;
            k_ra <= (not t_bk) & not (r(1) xor r(0)) & v_i;
            k_l1 <= s_fbq(23 downto 0);
            k_l2 <= k_l1;
            k_l3 <= k_l2;
            if r(0) = '1' then                                                 -- to the lamp; else across
                k_a  <= resize(signed(k_l1(23 downto 12)), 13) - resize(signed(k_l2(23 downto 12)), 13);
                k_b0 <= signed(k_l2(23 downto 12));
            else
                k_a  <= resize(signed(k_l2(11 downto 0)), 13) - resize(signed(k_l3(11 downto 0)), 13);
                k_b0 <= signed(k_l3(11 downto 0));
            end if;
            if r = 1 or r = 2 then
                k_u <= k_ua;
            else
                k_u <= k_u1;
            end if;
            k_pl <= f_mul(k_a, k_u(2 downto 0));
            k_ph <= f_mul(k_a, k_u(4 downto 3));
            k_b1 <= k_b0;
            v_m  := shift_left(resize(k_ph, 18), 3) + resize(k_pl, 18);
            k_v  <= k_b1 + resize(v_m(17 downto 5), 12);
            v_h  := shift_right(k_v, 1);                                       -- the small ones: half the size, half the height
            case to_integer(r) is
                when 0      => k_fl <= k_v;
                when 1      => k_ft <= k_v;
                when 2      => k_fl <= k_fl + v_h;
                when others => k_ft <= k_ft + v_h;
            end case;

            -- four steps from one place to the next
            if r = 0 then
                e_sl  <= shift_left(resize(e_sl0, 14), 2);
                e_sls <= resize(k_fl, 13) - resize(e_sl0, 13);
                e_sl0 <= k_fl;
                e_st  <= shift_left(resize(e_st0, 14), 2);
                e_sts <= resize(k_ft, 13) - resize(e_st0, 13);
                e_st0 <= k_ft;
            else
                e_sl <= e_sl + resize(e_sls, 14);
                e_st <= e_st + resize(e_sts, 14);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The palette: once a field, 2 threads x (Y, Cb, Cr, -) x 256 colours, four clocks each: a start, then steps of three sizes
    ---------------------------------------------------------------------------
    p_pal : process(clk)
        variable v_i : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            if w_cz = '1' then
                q_z   <= unsigned(c_a(14 downto 12));
                q_n   <= (others => '0');
                q_run <= '1';
            elsif q_run = '1' then
                q_n <= q_n + 1;
                if q_n = 8191 then
                    q_run <= '0';
                end if;
            end if;
            if q_n(9 downto 2) = 0 then
                v_i := "00";
            elsif q_n(9 downto 7) < 3 then
                v_i := "01";
            elsif q_n(9 downto 7) < 6 then
                v_i := "10";
            else
                v_i := "11";
            end if;
            q_ad  <= q_z & q_n(12 downto 10) & v_i;
            s_clq <= C_CLR(to_integer(q_ad));
            if q_n(1 downto 0) = 2 then
                if q_n(9 downto 2) = 0 then
                    q_ac <= signed(s_clq);
                else
                    q_ac <= q_ac + signed(s_clq);
                end if;
            end if;
        end if;
    end process;

    p_rpy : process(clk)
    begin
        if rising_edge(clk) then
            if q_run = '1' and q_n(1 downto 0) = 3 and q_n(11 downto 10) = 0 then
                r_py(to_integer(q_n(12) & q_n(9 downto 2))) <= std_logic_vector(q_ac(14 downto 7));
            end if;
            s_pyq <= r_py(to_integer(a8_p));
        end if;
    end process;

    p_rpu : process(clk)
    begin
        if rising_edge(clk) then
            if q_run = '1' and q_n(1 downto 0) = 3 and q_n(11 downto 10) = 1 then
                r_pu(to_integer(q_n(12) & q_n(9 downto 2))) <= std_logic_vector(q_ac(14 downto 7));
            end if;
            s_puq <= r_pu(to_integer(a8_p));
        end if;
    end process;

    p_rpv : process(clk)
    begin
        if rising_edge(clk) then
            if q_run = '1' and q_n(1 downto 0) = 3 and q_n(11 downto 10) = 2 then
                r_pv(to_integer(q_n(12) & q_n(9 downto 2))) <= std_logic_vector(q_ac(14 downto 7));
            end if;
            s_pvq <= r_pv(to_integer(a8_p));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Light. Satin: light by the lean to the lamp x what the lean across leaves of it, and a gleam where both are right. Velvet: bright where it
    -- turns away from us, dark where it faces us: X - X' x (what the lean across leaves). Shot silk: a second thread where it leans to the right
    -- of the lamp, mixed by dither. Palette (512 = 1), gleam, a soft top.
    ---------------------------------------------------------------------------
    p_rlt : process(clk)
    begin
        if rising_edge(clk) then
            s_ltq <= C_LIT(to_integer(s_sw(1) & unsigned(a1_l)));
            s_acr <= C_ACR(to_integer(s_sw(1) & unsigned(a1_c)));
            s_glq <= C_GLM(to_integer(a8_g));
        end if;
    end process;

    p_shade : process(clk)
        variable v_d : unsigned(1 downto 0);
        variable v_s : signed(14 downto 0);
        variable v_h : unsigned(8 downto 0);
        variable v_t : signed(5 downto 0);
        variable v_b : unsigned(8 downto 0);
        variable v_k : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- t68
            a0_l <= resize(d_sl, 15) + shift_left(resize(e_sl, 15), 1);
            a0_c <= resize(d_st, 15) + shift_left(resize(e_st, 15), 1);
            -- t69 (kept within 4)
            v_d  := (s_x(0) xor r_odd) & r_odd;
            v_s  := a0_l + signed(resize(v_d & "0000", 15));
            if v_s(14) = v_s(13) then
                a1_l <= v_s(13 downto 6);
            else
                a1_l <= v_s(14) & (6 downto 0 => not v_s(14));
            end if;
            v_s  := a0_c + signed(resize(v_d & "0000", 15));
            if v_s(14) = v_s(13) then
                a1_c <= v_s(13 downto 6);
            else
                a1_c <= v_s(14) & (6 downto 0 => not v_s(14));
            end if;
            a1_d <= v_d;
            -- t70 (tables in p_rlt)
            a_r <= a_r(74 downto 70) & '0';
            case to_integer(a1_d) is
                when 0      => if a1_c > -16 then a_r(70) <= s_sw(3); end if;
                when 1      => if a1_c > -5  then a_r(70) <= s_sw(3); end if;
                when 2      => if a1_c > 5   then a_r(70) <= s_sw(3); end if;
                when others => if a1_c > 16  then a_r(70) <= s_sw(3); end if;
            end case;
            -- t71
            a3_l <= s_ltq;
            a3_c <= s_acr;
            -- t72
            a4_l <= f_mul(f_s(unsigned(a3_l(15 downto 8))), unsigned(a3_c(11 downto 8)));
            a4_h <= f_mul(f_s(unsigned(a3_l(15 downto 8))), unsigned(a3_c(15 downto 12)));
            a4_x <= unsigned(a3_l(7 downto 0));
            v_h  := resize(unsigned(a3_l(7 downto 0)), 9) + unsigned(a3_c(7 downto 0));
            a4_g <= v_h(7 downto 0) or (7 downto 0 => v_h(8));
            a5_g <= a4_g;
            a6_g <= a5_g;
            a7_g <= a6_g;
            a8_g <= a7_g;
            -- t73
            a5_p <= shift_left(resize(a4_h, 17), 4) + resize(a4_l, 17);
            a5_x <= a4_x;
            -- t74
            if s_sw(1) = '1' then
                a6_b <= f_s(a5_x & "00") - resize(a5_p(16 downto 6), 11);
            else
                a6_b <= resize(a5_p(16 downto 7), 11);
            end if;
            -- t75: a sixteenth more or less, by the scene's brightness (a few pixels further on; it is soft)
            v_t  := signed(not d_t(14 downto 14) & d_t(13 downto 9));
            a7_b <= resize(a6_b, 12) + resize(v_t, 12);
            -- t76
            v_b := unsigned(a7_b(8 downto 0));
            if a7_b(11) = '1' then
                v_b := (others => '0');
            elsif a7_b(10 downto 9) /= "00" then
                v_b := (others => '1');
            end if;
            a8_p <= a_r(75) & v_b(8 downto 1);
            -- t78
            a10_y <= unsigned(s_pyq);
            a10_u <= signed(s_puq);
            a10_v <= signed(s_pvq);
            a10_g <= unsigned(s_glq(9 downto 0));
            a10_k <= unsigned(s_glq(13 downto 10));
            -- t79: the gleam on top; it takes the colour with it
            a11_s <= resize(a10_y & "00", 11) + a10_g;
            a11_u <= f_mul(a10_u, a10_k);
            a11_v <= f_mul(a10_v, a10_k);
            -- t80
            v_k := resize(a11_s(10 downto 1), 11) + 384;
            if a11_s(10) = '0' and a11_s(9 downto 8) /= "11" then
                s_ey <= a11_s(9 downto 0);
            else
                s_ey <= v_k(9 downto 0) or (9 downto 0 => v_k(10));
            end if;
            s_eu <= a11_u(11 downto 2);
            s_ev <= a11_v(11 downto 2);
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
