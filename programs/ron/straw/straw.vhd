-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Straw
-- Author:              czartroniks
--
-- Straw marquetry. The incoming picture is boiled down to cells (8 pixels wide, 8 lines high), smoothed, levelled and cut into
-- 3 to 8 pieces by its brightness; every piece is laid with split straw at an angle of its own. Straw shines along its fibre, so how
-- bright a piece is comes only from its angle to the lamp. No picture pixel goes any further.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end)
--   p_in      input latch, field start s_fld, counters, the line's place in its cell row
--   p_osc     the built-in picture for S11 = Osc: lit globes in soft hollows
--   p_own     the nested lozenges that K6 = 0 % leaves
--   p_src     cells -> two one-pole steps down, two across -> levels -> flip -> camera strength (one multiplier)
--   p_srv     counts the cells beyond a line, for the automatic levels
--   p_cpu     a tiny processor for everything that happens once a field: levels, smoothing, lamp, and for every piece the way its straw
--             lies. Its program is in this file, in the lines that start with "--|"; the table below them is made from those lines
--   p_dis     four rows of cells read back, a line at a time: brightness, one over its slope, light (one multiplier)
--   p_lay     where every piece's straw stands on the next line: 18 additions in blanking
--   p_piece   which piece a pixel is in, and how far away its edge is
--   p_place   the pixel's place across and along the straw of that piece (two multipliers)
--   p_straw   chances of that straw, its angle to the lamp, its light, joints, edges, colour, brass wire
--   p_dye     the palette, filled after every field from a few steps
--   p_win     the window that lies in the lacquer
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.
--
--   t4  s4_y            t5  s5_l; s_x = the pixel's number (runs on after the line, stops at 2047)
--   t73 (C_T)           d_t   brightness, 12.3 bits (0 .. 32767)
--                       d_gi  how wide a piece is here, in 0.134 pixels (12.3 bits)
--                       d_nl  how far the slope leans to the lamp, 64 = straight at it (8.3 bits, signed)
--                       p_av(73) = the register holds a pixel
--   t74 x pieces   t75, t76 which one, which edge is nearer   t77, t78 its distance; that piece's numbers   t79 .. t81 place
--   t82, t83 the straw's chances   t84 joint, where the straw is cut   t86, t87 that length's chances   t88, t89 angle
--   t90, t91 light   t92, t93 + chances   t94, t95 x joints and edges   t96 palette address   t97, t98 palette, brass
--   t99 wire over it   t100 .. t102 lacquer   t104 (C_E) s_ey, s_eu, s_ev        C_E + 4 = data_out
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

architecture straw of program_top is

    constant C_T   : natural := 73;            -- the stage of d_t, d_gi, d_nl
    constant C_E   : natural := 104;           -- the last stage before p_out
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

    -- 63 .. 32: one over 1 + i / 32
    function f_rec(i : unsigned(4 downto 0)) return unsigned is
        type t_rc is array (0 to 31) of unsigned(5 downto 0);
        variable r : t_rc;
    begin
        for k in 0 to 31 loop
            r(k) := to_unsigned(4096 / (65 + 2 * k), 6);
        end loop;
        return r(to_integer(i));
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
    signal r_ln  : t_r16  := (others => (others => '0'));   -- p_lay's numbers
    signal r_v0, r_u0 : t_r16 := (others => (others => '0'));   -- a piece's straw in the middle of this line: across (straws, 9.7), along (12.4)
    signal r_sv, r_su : t_r16 := (others => (others => '0'));   -- and half a pixel further on: across (1/16384), along (1/128)
    signal r_ph  : t_r16  := (others => (others => '0'));   -- its angle to the lamp, 512 = half a turn; from 8 on: in a mirrored strip
    signal r_rb  : t_r16  := (others => (others => '0'));   -- what t79 knows, for t93
    type t_r8 is array (0 to 511) of std_logic_vector(7 downto 0);
    signal r_py, r_pu, r_pv : t_r8 := (others => (others => '0'));   -- the palette: 8 pieces x 64 lights, Y / 4, Cb / 4, Cr / 4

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
    --| .in  dy 12               ; pixels of 1080 lines a line of the field is high, x 8192
    --| .in  wo 13               ; how far right of the left edge SD starts, for the window
    --| .in  sy 14               ; the sway: 1/341 turn a field (twice that at 24 .. 30 fields)
    --| .out x 8 4
    --| .out thr 8 3
    --| .out low 8 2
    --| .out g 8 1
    --| .out b 8 0
    --| .out sh 7 4
    --| .out cam 7 3
    --| .out lx 7 2
    --| .out ly 7 1
    --| .out oy 7 0
    --| .out ox 6 4
    --| .out nn 6 3              ; pieces - 1
    --| .out cz 6 2              ; which colours; starts the palette
    --| .out wj 6 1              ; how wide a straw is, 512 a pixel of this raster
    --| .out to 6 0              ; whose numbers come next: piece (across), 8 + piece (along), 16, 17 the window
    --| .out vl 5 #0             ; where it is on the line above the first one, low part
    --| .out dl 5 #1             ; a line further down, low part
    --| .out vh 5 #2             ; the same two, high parts
    --| .out dh 5 #3
    --| .out sx 5 #8             ; half a pixel further on
    --| .out fa 5 #16            ; angle to the lamp
    --| .out fb 5 #17            ; in a mirrored strip
    --| .out go 5 #24            ; all there: p_lay works out the first line
    --|
    --| ; time in sixtieths of a second; the globes of the Osc picture drift with it
    --| start:  ld   m1
    --|         st   kt
    --|         ld   fc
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
    --| ; smoothing: r+1 = 1/step, 4096 = 1, sm0 at K5 = 0 and sm1 / 2 more at 100 %: 0.8 .. 5 cells. K5 glides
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
    --| ; the straw: 1 / width = (1 + 4 (1 - K3)^2) / 30, 6 .. 30 pixels; at least 7.5 at 720 lines, 10 at SD, 14 and 17 at SD interlaced.
    --| ; r+2 = 2^17 / width. K3 glides. hk = by how much taller lines bring down the most r+2 can be, and widen the joints
    --|         ld   h+2
    --|         sub  ek
    --|         shr  2
    --|         add  ek
    --|         st   ek
    --|         ld   c7fff
    --|         sub  ek
    --|         st   t
    --|         mul  t
    --|         st   t
    --|         shr  4
    --|         add  t
    --|         add  c4369
    --|         st   r+2
    --|         ld   <dy
    --|         mul  c19189
    --|         st   hk
    --|         ld   rmx[x]
    --|         sub  hk
    --|         st   t
    --|         sub  r+2
    --|         jp   thin
    --|         ld   t
    --|         st   r+2
    --| thin:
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
    --|         ld   y+1
    --|         add  c256
    --|         st   >b
    --|         ld   <cls
    --|         st   >x
    --|         ld   wsc[x]
    --|         sub  hk
    --|         st   t
    --|         ld   y+2                 ; 1024 x the straw's width
    --|         mul  t
    --|         st   >wj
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
    --|         ld   lp
    --|         add  dv
    --|         jmp  lamp4
    --| swing:  ld   p+2
    --|         add  dv
    --|         st   p+2
    --|         ld   cswing              ; 25 degrees each way; the lamp eases to where the swing is
    --|         mul  s+2
    --|         add  la
    --|         sub  lp
    --|         shr  4
    --|         add  lp
    --| lamp4:  st   lp
    --|         st   p
    --|         add  c4000
    --|         st   p+1
    --|         ld   p+3
    --|         add  <sy
    --|         st   p+3
    --|
    --| ; s = sin p, 32763 = 1, for the four phases p (65536 = a turn): p+0 the lamp's place, p+1 a quarter ahead, p+2 its swing, p+3 its sway.
    --| ; Every piece comes through here once more for its own p+0 and p+1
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
    --|         ld   kt
    --|         jp   lay
    --|         ld   s
    --|         st   >lx
    --|         ld   zero
    --|         sub  s+1
    --|         st   >ly
    --|
    --| ; how many pieces, N = 3 .. 8; the angle between the straw of one and the next, da = 88 degrees / (N - 1); the colours. K1 powers up
    --| ; with the number of its label, 0 .. 5: until it has once stood at 8 counts or more it is read that way
    --|         ld   h
    --|         sub  c256
    --|         jn   cnt
    --|         ld   c12
    --|         st   cm
    --| cnt:    ld   h
    --|         mul  cm
    --|         st   t
    --|         st   >x
    --|         add  two
    --|         st   >nn
    --|         ld   h+3
    --|         st   >cz
    --|         ld   t
    --|         sub  c4
    --|         jn   few
    --|         ld   many[x]
    --|         jmp  few1
    --| few:    ld   less[x]
    --| few1:   st   da
    --|
    --| ; the light turned against the straw: 90 degrees over P12, the lamp's own way from la, and a sway of 3 degrees each way
    --|         ld   c1092
    --|         mul  s+3
    --|         st   t
    --|         ld   h5+3
    --|         shr  1
    --|         add  t
    --|         add  lp
    --|         sub  la
    --|         st   tu
    --|
    --| ; the window in the lacquer, 16 = 1/256 of half its width, of a third of its height: opposite the lamp, slanted
    --|         ld   c16
    --|         st   >to
    --|         ld   wa
    --|         mul  s
    --|         add  wb
    --|         add  <wo
    --|         st   >vh
    --|         st   >vl
    --|         ld   <dy
    --|         mul  wd
    --|         st   >dl
    --|         shr  7
    --|         st   >dh
    --|         ld   c17
    --|         st   >to
    --|         ld   wa+1
    --|         mul  s+1
    --|         st   t
    --|         ld   wb+1
    --|         sub  t
    --|         st   >vh
    --|         st   >vl
    --|         ld   <dy
    --|         mul  wd+1
    --|         st   >dl
    --|         shr  7
    --|         st   >dh
    --|
    --| ; every piece: its straw lies aa from la, 2 .. 90 degrees, every other one to the other side. It stays where it lies; only the lamp moves
    --|         ld   c364
    --|         st   aa
    --|         ld   zero
    --| piece:  st   kt
    --|         st   >to
    --|         ld   aa
    --|         sub  tu
    --|         st   >fa
    --|         ld   aa
    --|         add  tu
    --|         st   >fb
    --|         ld   la
    --|         add  aa
    --|         st   p
    --|         add  c4000
    --|         st   p+1
    --|         ld   one
    --|         jmp  sine
    --| ; and back: across the straw x cos + y sin, along it x sin - y cos; x from the middle, y from 540 pixels above it. gy = down, 1/1024 of
    --| ; what vh counts in
    --| lay:    ld   r+2
    --|         add  r+2
    --|         st   kk
    --|         ld   kt
    --| pass:   st   jj
    --|         st   >to
    --|         ld   kk
    --|         mul  s+1
    --|         shr  4
    --|         st   >sx
    --|         ld   kk
    --|         mul  s
    --|         st   gy
    --|         ld   <dy
    --|         mul  gy
    --|         st   >vl
    --|         st   >dl
    --|         shr  7
    --|         st   >dh
    --|         st   t
    --|         ld   c34560
    --|         mul  gy
    --|         add  t
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --|         st   >vh
    --|         ld   jj
    --|         sub  c8
    --|         jp   next
    --|         ld   s+1
    --|         st   t
    --|         ld   s
    --|         st   s+1
    --|         ld   zero
    --|         sub  t
    --|         st   s
    --|         ld   c39944
    --|         st   kk
    --|         ld   jj
    --|         add  c8
    --|         jmp  pass
    --| next:   ld   zero
    --|         sub  aa
    --|         sub  da
    --|         st   aa
    --|         ld   zero
    --|         sub  da
    --|         st   da
    --|         ld   kt
    --|         sub  c7
    --|         jp   done
    --|         add  c8
    --|         jmp  piece
    --| done:   st   >go
    --| halt:   jmp  halt
    --|
    --| .data
    --| .align 4
    --| h:      -4096, -4096, -4096, -4096      ; far from every knob: they are taken over in the first field
    --| h5:     8192
    --| h6:     32736
    --|         0, 0
    --| st:     512, 512, 512, 512
    --| sm1:    23552, 15445, 10496, 10496      ; one over the step is sm0 + sm1 x K5 (x 128 x 32, x 2): 40 + 92, 33 + 60.3, 33 + 41
    --| sm0:    5120, 4224, 4224, 4224
    --| p:      -7646, 8738, -10536, 0
    --| s:      0, 0, 0, 0
    --| tg:     4096, 4096
    --| us:     4096, 4096
    --| r:      23000, 8192, 11826, 0
    --| y:      5836, 16384, 11349, 0
    --| rmx:    32767, 21074, 18504, 18504
    --| wsc:    32767, 25443, 21001, 21001      ; pixels of 1080 lines to pixels of this raster
    --| less:   8010, 5340, 4005, 3204          ; 88 degrees over 2 .. 5, 6 and 7
    --| many:   2670, 2289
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
    --| cswing: 9102
    --| wa:     21110, 7552
    --| wb:     -20976, -1410
    --| wd:     6400, 19178
    --| ek:     12449
    --| lp:     -7646
    --| la:     -7646                           ; 42 degrees left of the top
    --| kt:     -1
    --| cm:     2048
    --| hk:     0
    --| c19189: 19189
    --| tu:     0
    --| aa:     0
    --| da:     0
    --| kk:     0
    --| gy:     0
    --| jj:     0
    --| m1:     -1
    --| c4:     4
    --| c7:     7
    --| c8:     8
    --| c12:    12
    --| c16:    16
    --| c17:    17
    --| c364:   364
    --| c1092:  1092
    --| c4369:  4369
    --| c34560: 34560
    --| c39944: 39944
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"01F4",  -- 000 start  ld   m1
        x"81EA",  -- 001        st   kt
        x"01CB",  -- 002        ld   fc
        x"120B",  -- 003        add  <ft
        x"81CB",  -- 004        st   fc
        x"8250",  -- 005        st   >ox
        x"5004",  -- 006        shr  2
        x"8281",  -- 007        st   >oy
        x"01D4",  -- 008        ld   three
        x"81CD",  -- 009 hold   st   xv
        x"8310",  -- 010        st   >x
        x"0E00",  -- 011        ld   <k1[x]
        x"3D94",  -- 012        sub  h[x]
        x"81CE",  -- 013        st   t
        x"E011",  -- 014        jp   hold1
        x"01D1",  -- 015        ld   zero
        x"31CE",  -- 016        sub  t
        x"31D5",  -- 017 hold1  sub  c128
        x"D015",  -- 018        jn   hold2
        x"0E00",  -- 019        ld   <k1[x]
        x"8D94",  -- 020        st   h[x]
        x"0E04",  -- 021 hold2  ld   <k5[x]
        x"3D98",  -- 022        sub  h5[x]
        x"81CE",  -- 023        st   t
        x"E01B",  -- 024        jp   hold3
        x"01D1",  -- 025        ld   zero
        x"31CE",  -- 026        sub  t
        x"31D5",  -- 027 hold3  sub  c128
        x"D01F",  -- 028        jn   hold4
        x"0E04",  -- 029        ld   <k5[x]
        x"8D98",  -- 030        st   h5[x]
        x"01CD",  -- 031 hold4  ld   xv
        x"31D2",  -- 032        sub  one
        x"E009",  -- 033        jp   hold
        x"01CA",  -- 034        ld   ph
        x"501C",  -- 035        shr  14
        x"8310",  -- 036        st   >x                  ; bit 0: which bound, bit 1: in
        x"0208",  -- 037        ld   <n
        x"3209",  -- 038        sub  <en
        x"81CE",  -- 039        st   t
        x"01CA",  -- 040        ld   ph
        x"D034",  -- 041        jn   lin
        x"01CE",  -- 042        ld   t
        x"D045",  -- 043        jn   lno
        x"05B0",  -- 044        ld   tg[b]
        x"3D9C",  -- 045        sub  st[x]
        x"85B0",  -- 046        st   tg[b]
        x"31D8",  -- 047        sub  c2048
        x"E03F",  -- 048        jp   lyes
        x"01D8",  -- 049        ld   c2048
        x"85B0",  -- 050        st   tg[b]
        x"C045",  -- 051        jmp  lno
        x"01CE",  -- 052 lin    ld   t
        x"1208",  -- 053        add  <n
        x"E045",  -- 054        jp   lno
        x"01B0",  -- 055        ld   tg
        x"11B1",  -- 056        add  tg+1
        x"1D9C",  -- 057        add  st[x]
        x"31DA",  -- 058        sub  cmax                ; never closer together than 0.21
        x"E045",  -- 059        jp   lno
        x"05B0",  -- 060        ld   tg[b]
        x"1D9C",  -- 061        add  st[x]
        x"85B0",  -- 062        st   tg[b]
        x"0D9C",  -- 063 lyes   ld   st[x]
        x"31D9",  -- 064        sub  c4096
        x"E047",  -- 065        jp   lnext
        x"0D9C",  -- 066        ld   st[x]
        x"1D9C",  -- 067        add  st[x]
        x"C046",  -- 068        jmp  lset
        x"01D7",  -- 069 lno    ld   c512
        x"8D9C",  -- 070 lset   st   st[x]
        x"01CA",  -- 071 lnext  ld   ph                  ; the line for the next count
        x"11DB",  -- 072        add  c4000
        x"81CA",  -- 073        st   ph
        x"501C",  -- 074        shr  14
        x"8310",  -- 075        st   >x
        x"01CA",  -- 076        ld   ph
        x"D050",  -- 077        jn   lin2
        x"05B0",  -- 078        ld   tg[b]
        x"C052",  -- 079        jmp  lthr
        x"05B0",  -- 080 lin2   ld   tg[b]
        x"1D9C",  -- 081        add  st[x]
        x"8308",  -- 082 lthr   st   >thr
        x"01B0",  -- 083        ld   tg
        x"31B2",  -- 084        sub  us
        x"5006",  -- 085        shr  3
        x"11B2",  -- 086        add  us
        x"81B2",  -- 087        st   us
        x"01B1",  -- 088        ld   tg+1
        x"31B3",  -- 089        sub  us+1
        x"5006",  -- 090        shr  3
        x"11B3",  -- 091        add  us+1
        x"81B3",  -- 092        st   us+1
        x"01DD",  -- 093        ld   c7fff
        x"31B2",  -- 094        sub  us
        x"31B3",  -- 095        sub  us+1
        x"81CE",  -- 096        st   t
        x"500A",  -- 097        shr  5
        x"11B2",  -- 098        add  us
        x"8304",  -- 099        st   >low
        x"01CE",  -- 100        ld   t
        x"5008",  -- 101        shr  4
        x"81B4",  -- 102        st   r
        x"01CE",  -- 103        ld   t
        x"31B4",  -- 104        sub  r
        x"81B4",  -- 105        st   r
        x"0198",  -- 106        ld   h5
        x"31CC",  -- 107        sub  e5
        x"5004",  -- 108        shr  2
        x"11CC",  -- 109        add  e5
        x"81CC",  -- 110        st   e5
        x"020A",  -- 111        ld   <cls
        x"8310",  -- 112        st   >x
        x"01CC",  -- 113        ld   e5
        x"4DA0",  -- 114        mul  sm1[x]
        x"1DA4",  -- 115        add  sm0[x]
        x"81B5",  -- 116        st   r+1
        x"31D9",  -- 117        sub  c4096
        x"8290",  -- 118        st   >sh                 ; delay across: 16 (1/step - 1) pixels
        x"0196",  -- 119        ld   h+2
        x"31E7",  -- 120        sub  ek
        x"5004",  -- 121        shr  2
        x"11E7",  -- 122        add  ek
        x"81E7",  -- 123        st   ek
        x"01DD",  -- 124        ld   c7fff
        x"31E7",  -- 125        sub  ek
        x"81CE",  -- 126        st   t
        x"41CE",  -- 127        mul  t
        x"81CE",  -- 128        st   t
        x"5008",  -- 129        shr  4
        x"11CE",  -- 130        add  t
        x"11FD",  -- 131        add  c4369
        x"81B6",  -- 132        st   r+2
        x"020C",  -- 133        ld   <dy
        x"41ED",  -- 134        mul  c19189
        x"81EC",  -- 135        st   hk
        x"0DBC",  -- 136        ld   rmx[x]
        x"31EC",  -- 137        sub  hk
        x"81CE",  -- 138        st   t
        x"31B6",  -- 139        sub  r+2
        x"E08F",  -- 140        jp   thin
        x"01CE",  -- 141        ld   t
        x"81B6",  -- 142        st   r+2
        x"01D3",  -- 143 thin   ld   two
        x"81CD",  -- 144 nw     st   xv
        x"8310",  -- 145        st   >x
        x"0DB8",  -- 146        ld   y[x]
        x"4DB4",  -- 147        mul  r[x]
        x"81CE",  -- 148        st   t
        x"01D9",  -- 149        ld   c4096
        x"31CE",  -- 150        sub  t
        x"81CE",  -- 151        st   t
        x"11CE",  -- 152        add  t
        x"81CE",  -- 153        st   t
        x"11CE",  -- 154        add  t
        x"81CE",  -- 155        st   t
        x"11CE",  -- 156        add  t
        x"81CE",  -- 157        st   t
        x"0DB8",  -- 158        ld   y[x]
        x"41CE",  -- 159        mul  t
        x"81CE",  -- 160        st   t
        x"11CE",  -- 161        add  t
        x"81CE",  -- 162        st   t
        x"11CE",  -- 163        add  t
        x"8DB8",  -- 164        st   y[x]
        x"31D9",  -- 165        sub  c4096
        x"E0A9",  -- 166        jp   nw1
        x"01D9",  -- 167        ld   c4096
        x"8DB8",  -- 168        st   y[x]
        x"01CD",  -- 169 nw1    ld   xv
        x"31D2",  -- 170        sub  one
        x"E090",  -- 171        jp   nw
        x"01B9",  -- 172        ld   y+1
        x"11D6",  -- 173        add  c256
        x"8301",  -- 174        st   >b
        x"020A",  -- 175        ld   <cls
        x"8310",  -- 176        st   >x
        x"0DC0",  -- 177        ld   wsc[x]
        x"31EC",  -- 178        sub  hk
        x"81CE",  -- 179        st   t
        x"01BA",  -- 180        ld   y+2                 ; 1024 x the straw's width
        x"41CE",  -- 181        mul  t
        x"8242",  -- 182        st   >wj
        x"0199",  -- 183        ld   h6                  ; camera strength; the gain is 0 with it
        x"8288",  -- 184        st   >cam
        x"31D7",  -- 185        sub  c512
        x"D0BD",  -- 186        jn   gain
        x"01B8",  -- 187        ld   y
        x"C0BE",  -- 188        jmp  gain1
        x"01D1",  -- 189 gain   ld   zero
        x"8302",  -- 190 gain1  st   >g
        x"0195",  -- 191        ld   h+1
        x"31DE",  -- 192        sub  cmid
        x"81CE",  -- 193        st   t
        x"E0C5",  -- 194        jp   lamp1
        x"01D1",  -- 195        ld   zero
        x"31CE",  -- 196        sub  t
        x"31DF",  -- 197 lamp1  sub  cdead
        x"E0C8",  -- 198        jp   lamp2
        x"01D1",  -- 199        ld   zero
        x"81D0",  -- 200 lamp2  st   dv
        x"41D0",  -- 201        mul  dv
        x"5006",  -- 202        shr  3
        x"81D0",  -- 203        st   dv
        x"020B",  -- 204        ld   <ft
        x"31D3",  -- 205        sub  two
        x"D0D2",  -- 206        jn   lamp3
        x"01D0",  -- 207        ld   dv
        x"11D0",  -- 208        add  dv
        x"81D0",  -- 209        st   dv
        x"01CE",  -- 210 lamp3  ld   t
        x"D0D7",  -- 211        jn   swing
        x"01E8",  -- 212        ld   lp
        x"11D0",  -- 213        add  dv
        x"C0E0",  -- 214        jmp  lamp4
        x"01AA",  -- 215 swing  ld   p+2
        x"11D0",  -- 216        add  dv
        x"81AA",  -- 217        st   p+2
        x"01E0",  -- 218        ld   cswing              ; 25 degrees each way; the lamp eases to where the swing is
        x"41AE",  -- 219        mul  s+2
        x"11E9",  -- 220        add  la
        x"31E8",  -- 221        sub  lp
        x"5008",  -- 222        shr  4
        x"11E8",  -- 223        add  lp
        x"81E8",  -- 224 lamp4  st   lp
        x"81A8",  -- 225        st   p
        x"11DB",  -- 226        add  c4000
        x"81A9",  -- 227        st   p+1
        x"01AB",  -- 228        ld   p+3
        x"120E",  -- 229        add  <sy
        x"81AB",  -- 230        st   p+3
        x"01D4",  -- 231        ld   three
        x"81CD",  -- 232 sine   st   xv
        x"8310",  -- 233        st   >x
        x"0DA8",  -- 234        ld   p[x]
        x"E0ED",  -- 235        jp   sine1
        x"11DC",  -- 236        add  c8000
        x"81CE",  -- 237 sine1  st   t                   ; u = t / 32768 along half a turn
        x"01DD",  -- 238        ld   c7fff
        x"31CE",  -- 239        sub  t
        x"81CF",  -- 240        st   q
        x"01CE",  -- 241        ld   t
        x"11CE",  -- 242        add  t
        x"41CF",  -- 243        mul  q                   ; u (1 - u), 32768 = 1
        x"81CF",  -- 244        st   q
        x"11CF",  -- 245        add  q
        x"81CF",  -- 246        st   q
        x"11CF",  -- 247        add  q
        x"81CF",  -- 248        st   q                   ; v = 4 u (1 - u): the sine is close to v (3/4 + v/4)
        x"41CF",  -- 249        mul  q
        x"81CE",  -- 250        st   t
        x"01CF",  -- 251        ld   q
        x"5002",  -- 252        shr  1
        x"11CF",  -- 253        add  q
        x"11CE",  -- 254        add  t
        x"5002",  -- 255        shr  1
        x"8DAC",  -- 256        st   s[x]
        x"0DA8",  -- 257        ld   p[x]
        x"E106",  -- 258        jp   sine2
        x"01D1",  -- 259        ld   zero
        x"3DAC",  -- 260        sub  s[x]
        x"8DAC",  -- 261        st   s[x]
        x"01CD",  -- 262 sine2  ld   xv
        x"31D2",  -- 263        sub  one
        x"E0E8",  -- 264        jp   sine
        x"01EA",  -- 265        ld   kt
        x"E15A",  -- 266        jp   lay
        x"01AC",  -- 267        ld   s
        x"8284",  -- 268        st   >lx
        x"01D1",  -- 269        ld   zero
        x"31AD",  -- 270        sub  s+1
        x"8282",  -- 271        st   >ly
        x"0194",  -- 272        ld   h
        x"31D6",  -- 273        sub  c256
        x"D115",  -- 274        jn   cnt
        x"01F8",  -- 275        ld   c12
        x"81EB",  -- 276        st   cm
        x"0194",  -- 277 cnt    ld   h
        x"41EB",  -- 278        mul  cm
        x"81CE",  -- 279        st   t
        x"8310",  -- 280        st   >x
        x"11D3",  -- 281        add  two
        x"8248",  -- 282        st   >nn
        x"0197",  -- 283        ld   h+3
        x"8244",  -- 284        st   >cz
        x"01CE",  -- 285        ld   t
        x"31F5",  -- 286        sub  c4
        x"D122",  -- 287        jn   few
        x"0DC8",  -- 288        ld   many[x]
        x"C123",  -- 289        jmp  few1
        x"0DC4",  -- 290 few    ld   less[x]
        x"81F0",  -- 291 few1   st   da
        x"01FC",  -- 292        ld   c1092
        x"41AF",  -- 293        mul  s+3
        x"81CE",  -- 294        st   t
        x"019B",  -- 295        ld   h5+3
        x"5002",  -- 296        shr  1
        x"11CE",  -- 297        add  t
        x"11E8",  -- 298        add  lp
        x"31E9",  -- 299        sub  la
        x"81EE",  -- 300        st   tu
        x"01F9",  -- 301        ld   c16
        x"8241",  -- 302        st   >to
        x"01E1",  -- 303        ld   wa
        x"41AC",  -- 304        mul  s
        x"11E3",  -- 305        add  wb
        x"120D",  -- 306        add  <wo
        x"8222",  -- 307        st   >vh
        x"8220",  -- 308        st   >vl
        x"020C",  -- 309        ld   <dy
        x"41E5",  -- 310        mul  wd
        x"8221",  -- 311        st   >dl
        x"500E",  -- 312        shr  7
        x"8223",  -- 313        st   >dh
        x"01FA",  -- 314        ld   c17
        x"8241",  -- 315        st   >to
        x"01E2",  -- 316        ld   wa+1
        x"41AD",  -- 317        mul  s+1
        x"81CE",  -- 318        st   t
        x"01E4",  -- 319        ld   wb+1
        x"31CE",  -- 320        sub  t
        x"8222",  -- 321        st   >vh
        x"8220",  -- 322        st   >vl
        x"020C",  -- 323        ld   <dy
        x"41E6",  -- 324        mul  wd+1
        x"8221",  -- 325        st   >dl
        x"500E",  -- 326        shr  7
        x"8223",  -- 327        st   >dh
        x"01FB",  -- 328        ld   c364
        x"81EF",  -- 329        st   aa
        x"01D1",  -- 330        ld   zero
        x"81EA",  -- 331 piece  st   kt
        x"8241",  -- 332        st   >to
        x"01EF",  -- 333        ld   aa
        x"31EE",  -- 334        sub  tu
        x"8230",  -- 335        st   >fa
        x"01EF",  -- 336        ld   aa
        x"11EE",  -- 337        add  tu
        x"8231",  -- 338        st   >fb
        x"01E9",  -- 339        ld   la
        x"11EF",  -- 340        add  aa
        x"81A8",  -- 341        st   p
        x"11DB",  -- 342        add  c4000
        x"81A9",  -- 343        st   p+1
        x"01D2",  -- 344        ld   one
        x"C0E8",  -- 345        jmp  sine
        x"01B6",  -- 346 lay    ld   r+2
        x"11B6",  -- 347        add  r+2
        x"81F1",  -- 348        st   kk
        x"01EA",  -- 349        ld   kt
        x"81F3",  -- 350 pass   st   jj
        x"8241",  -- 351        st   >to
        x"01F1",  -- 352        ld   kk
        x"41AD",  -- 353        mul  s+1
        x"5008",  -- 354        shr  4
        x"8228",  -- 355        st   >sx
        x"01F1",  -- 356        ld   kk
        x"41AC",  -- 357        mul  s
        x"81F2",  -- 358        st   gy
        x"020C",  -- 359        ld   <dy
        x"41F2",  -- 360        mul  gy
        x"8220",  -- 361        st   >vl
        x"8221",  -- 362        st   >dl
        x"500E",  -- 363        shr  7
        x"8223",  -- 364        st   >dh
        x"81CE",  -- 365        st   t
        x"01FE",  -- 366        ld   c34560
        x"41F2",  -- 367        mul  gy
        x"11CE",  -- 368        add  t
        x"81CE",  -- 369        st   t
        x"01D1",  -- 370        ld   zero
        x"31CE",  -- 371        sub  t
        x"8222",  -- 372        st   >vh
        x"01F3",  -- 373        ld   jj
        x"31F7",  -- 374        sub  c8
        x"E184",  -- 375        jp   next
        x"01AD",  -- 376        ld   s+1
        x"81CE",  -- 377        st   t
        x"01AC",  -- 378        ld   s
        x"81AD",  -- 379        st   s+1
        x"01D1",  -- 380        ld   zero
        x"31CE",  -- 381        sub  t
        x"81AC",  -- 382        st   s
        x"01FF",  -- 383        ld   c39944
        x"81F1",  -- 384        st   kk
        x"01F3",  -- 385        ld   jj
        x"11F7",  -- 386        add  c8
        x"C15E",  -- 387        jmp  pass
        x"01D1",  -- 388 next   ld   zero
        x"31EF",  -- 389        sub  aa
        x"31F0",  -- 390        sub  da
        x"81EF",  -- 391        st   aa
        x"01D1",  -- 392        ld   zero
        x"31F0",  -- 393        sub  da
        x"81F0",  -- 394        st   da
        x"01EA",  -- 395        ld   kt
        x"31F6",  -- 396        sub  c7
        x"E190",  -- 397        jp   done
        x"11F7",  -- 398        add  c8
        x"C14B",  -- 399        jmp  piece
        x"8238",  -- 400 done   st   >go
        x"C191",  -- 401 halt   jmp  halt
        x"0000",  -- 402
        x"0000",  -- 403
        x"F000",  -- 404 h      -4096, -4096, -4096, -4096
        x"F000",  -- 405        -4096, -4096, -4096, -4096
        x"F000",  -- 406        -4096, -4096, -4096, -4096
        x"F000",  -- 407        -4096, -4096, -4096, -4096
        x"2000",  -- 408 h5     8192
        x"7FE0",  -- 409 h6     32736
        x"0000",  -- 410        0, 0
        x"0000",  -- 411        0, 0
        x"0200",  -- 412 st     512, 512, 512, 512
        x"0200",  -- 413        512, 512, 512, 512
        x"0200",  -- 414        512, 512, 512, 512
        x"0200",  -- 415        512, 512, 512, 512
        x"5C00",  -- 416 sm1    23552, 15445, 10496, 10496
        x"3C55",  -- 417        23552, 15445, 10496, 10496
        x"2900",  -- 418        23552, 15445, 10496, 10496
        x"2900",  -- 419        23552, 15445, 10496, 10496
        x"1400",  -- 420 sm0    5120, 4224, 4224, 4224
        x"1080",  -- 421        5120, 4224, 4224, 4224
        x"1080",  -- 422        5120, 4224, 4224, 4224
        x"1080",  -- 423        5120, 4224, 4224, 4224
        x"E222",  -- 424 p      -7646, 8738, -10536, 0
        x"2222",  -- 425        -7646, 8738, -10536, 0
        x"D6D8",  -- 426        -7646, 8738, -10536, 0
        x"0000",  -- 427        -7646, 8738, -10536, 0
        x"0000",  -- 428 s      0, 0, 0, 0
        x"0000",  -- 429        0, 0, 0, 0
        x"0000",  -- 430        0, 0, 0, 0
        x"0000",  -- 431        0, 0, 0, 0
        x"1000",  -- 432 tg     4096, 4096
        x"1000",  -- 433        4096, 4096
        x"1000",  -- 434 us     4096, 4096
        x"1000",  -- 435        4096, 4096
        x"59D8",  -- 436 r      23000, 8192, 11826, 0
        x"2000",  -- 437        23000, 8192, 11826, 0
        x"2E32",  -- 438        23000, 8192, 11826, 0
        x"0000",  -- 439        23000, 8192, 11826, 0
        x"16CC",  -- 440 y      5836, 16384, 11349, 0
        x"4000",  -- 441        5836, 16384, 11349, 0
        x"2C55",  -- 442        5836, 16384, 11349, 0
        x"0000",  -- 443        5836, 16384, 11349, 0
        x"7FFF",  -- 444 rmx    32767, 21074, 18504, 18504
        x"5252",  -- 445        32767, 21074, 18504, 18504
        x"4848",  -- 446        32767, 21074, 18504, 18504
        x"4848",  -- 447        32767, 21074, 18504, 18504
        x"7FFF",  -- 448 wsc    32767, 25443, 21001, 21001
        x"6363",  -- 449        32767, 25443, 21001, 21001
        x"5209",  -- 450        32767, 25443, 21001, 21001
        x"5209",  -- 451        32767, 25443, 21001, 21001
        x"1F4A",  -- 452 less   8010, 5340, 4005, 3204
        x"14DC",  -- 453        8010, 5340, 4005, 3204
        x"0FA5",  -- 454        8010, 5340, 4005, 3204
        x"0C84",  -- 455        8010, 5340, 4005, 3204
        x"0A6E",  -- 456 many   2670, 2289
        x"08F1",  -- 457        2670, 2289
        x"0000",  -- 458 ph     0
        x"0000",  -- 459 fc     0
        x"2000",  -- 460 e5     8192
        x"0000",  -- 461 xv     0
        x"0000",  -- 462 t      0
        x"0000",  -- 463 q      0
        x"0000",  -- 464 dv     0
        x"0000",  -- 465 zero   0
        x"0001",  -- 466 one    1
        x"0002",  -- 467 two    2
        x"0003",  -- 468 three  3
        x"0080",  -- 469 c128   128
        x"0100",  -- 470 c256   256
        x"0200",  -- 471 c512   512
        x"0800",  -- 472 c2048  2048
        x"1000",  -- 473 c4096  4096
        x"6560",  -- 474 cmax   25952
        x"4000",  -- 475 c4000  16#4000#
        x"8000",  -- 476 c8000  16#8000#
        x"7FFF",  -- 477 c7fff  16#7FFF#
        x"4000",  -- 478 cmid   16384
        x"0140",  -- 479 cdead  320
        x"238E",  -- 480 cswing 9102
        x"5276",  -- 481 wa     21110, 7552
        x"1D80",  -- 482        21110, 7552
        x"AE10",  -- 483 wb     -20976, -1410
        x"FA7E",  -- 484        -20976, -1410
        x"1900",  -- 485 wd     6400, 19178
        x"4AEA",  -- 486        6400, 19178
        x"30A1",  -- 487 ek     12449
        x"E222",  -- 488 lp     -7646
        x"E222",  -- 489 la     -7646
        x"FFFF",  -- 490 kt     -1
        x"0800",  -- 491 cm     2048
        x"0000",  -- 492 hk     0
        x"4AF5",  -- 493 c19189 19189
        x"0000",  -- 494 tu     0
        x"0000",  -- 495 aa     0
        x"0000",  -- 496 da     0
        x"0000",  -- 497 kk     0
        x"0000",  -- 498 gy     0
        x"0000",  -- 499 jj     0
        x"FFFF",  -- 500 m1     -1
        x"0004",  -- 501 c4     4
        x"0007",  -- 502 c7     7
        x"0008",  -- 503 c8     8
        x"000C",  -- 504 c12    12
        x"0010",  -- 505 c16    16
        x"0011",  -- 506 c17    17
        x"016C",  -- 507 c364   364
        x"0444",  -- 508 c1092  1092
        x"1111",  -- 509 c4369  4369
        x"8700",  -- 510 c34560 34560
        x"9C08"   -- 511 c39944 39944
        -- >>>
    );

    ---------------------------------------------------------------------------
    -- Tables
    ---------------------------------------------------------------------------
    type t_c16 is array (0 to 255) of std_logic_vector(15 downto 0);
    -- a straw's chances: where it is cut (5 bits), spare (4), where its bend starts (5), spare (2)
    constant C_CH1 : t_c16 := (
        x"07A1", x"A6DC", x"FC2A", x"5AC2", x"1544", x"AF97", x"6BC9", x"C2CD", x"406F", x"1E34", x"0D0B", x"2811", x"2D1E", x"4457", x"952B", x"5CC3",
        x"2135", x"3421", x"8C0A", x"F2B2", x"2C73", x"5946", x"4FFA", x"4847", x"19B9", x"B996", x"53BC", x"7E07", x"D9E9", x"E886", x"DACA", x"FE9D",
        x"B97E", x"C183", x"6901", x"26B5", x"A8AD", x"78C8", x"6386", x"C60C", x"DA57", x"EFBE", x"9A54", x"1F47", x"5455", x"6150", x"DC17", x"103B",
        x"6772", x"FF03", x"A564", x"7B69", x"D50B", x"770F", x"2114", x"8658", x"4DD6", x"2C3D", x"4785", x"2A85", x"95FF", x"C788", x"F05E", x"EEA5",
        x"14CC", x"4EC0", x"CD5D", x"EF32", x"43B8", x"C0F5", x"D713", x"B687", x"52E5", x"D10D", x"CAAD", x"BA2F", x"B872", x"9AF9", x"D3A3", x"8A24",
        x"91C7", x"502D", x"8E6F", x"745A", x"6166", x"5163", x"0FBE", x"08A6", x"4808", x"033A", x"70D6", x"35A7", x"7FFE", x"ADDA", x"9E6A", x"B153",
        x"589B", x"833E", x"017F", x"ACE4", x"E7EB", x"09C1", x"94A6", x"24FB", x"53A8", x"1B4C", x"3A4A", x"4285", x"D009", x"2780", x"3BB8", x"2E20",
        x"B49E", x"B714", x"39D3", x"8FE6", x"365D", x"E809", x"F1F0", x"0473", x"7E8D", x"B14D", x"E2A7", x"4DE5", x"55F4", x"E538", x"6860", x"6338",
        x"34F7", x"2A8F", x"F03E", x"6CCC", x"CBD2", x"4A78", x"839E", x"FD73", x"281C", x"EA7B", x"72C8", x"B3C6", x"23AF", x"335F", x"1199", x"327E",
        x"9BE8", x"D56A", x"4EF5", x"7A1C", x"D1E0", x"6AAE", x"D64D", x"B399", x"9F5B", x"AC92", x"332B", x"A460", x"196C", x"09E8", x"62EC", x"3DAA",
        x"A733", x"00A4", x"917F", x"86F6", x"EDE3", x"E498", x"938B", x"DA21", x"DD83", x"F758", x"59CD", x"F517", x"6F90", x"B9CC", x"7A1A", x"9B52",
        x"E7C1", x"8F35", x"8482", x"1DBD", x"478C", x"045E", x"9EDA", x"70AE", x"AD70", x"0337", x"6CA1", x"AEA1", x"3054", x"A92E", x"5CC9", x"755A",
        x"8626", x"5239", x"59F7", x"8AD3", x"8B3F", x"3C22", x"2374", x"CF30", x"0898", x"8331", x"CD37", x"A1A9", x"46F5", x"FE41", x"FB8D", x"D832",
        x"641E", x"C6E3", x"A7CB", x"FD1F", x"B332", x"F0FF", x"75B1", x"1401", x"D95C", x"8A1B", x"18E7", x"1655", x"EA36", x"10C4", x"92E2", x"F612",
        x"050F", x"1CA8", x"7C48", x"E211", x"76B7", x"3D93", x"9F46", x"BB12", x"E0D0", x"3E7F", x"90E8", x"BBA9", x"FB6C", x"CE05", x"5F1A", x"C9C0",
        x"67DD", x"3EED", x"6E7A", x"2480", x"86E2", x"C5F9", x"0F66", x"44C0", x"10ED", x"0B15", x"CDF1", x"BA6F", x"A751", x"E014", x"C5F8", x"A5D8"
    );
    -- a length of straw's chances: its shade (4 bits), its four hairs (3 bits each)
    constant C_CH2 : t_c16 := (
        x"8050", x"0622", x"939B", x"D54C", x"D323", x"73A7", x"F191", x"AE89", x"903D", x"5D35", x"5F6B", x"0AD4", x"1FEA", x"3461", x"893C", x"F06F",
        x"0313", x"5647", x"BDD7", x"30FE", x"4219", x"AB9B", x"5CE2", x"211A", x"86AB", x"E6EA", x"FDFD", x"2B8A", x"A67E", x"D334", x"B7F3", x"50DB",
        x"9490", x"4640", x"C802", x"9C03", x"436A", x"1291", x"C04D", x"B212", x"5AC1", x"65F6", x"29DD", x"693D", x"886E", x"AB83", x"B6DC", x"E6B8",
        x"8A5F", x"8C6C", x"F0BF", x"7C7F", x"0160", x"01F4", x"916C", x"611D", x"28B1", x"3F01", x"5320", x"8945", x"6F72", x"4330", x"6745", x"9552",
        x"116F", x"F592", x"97A7", x"DB61", x"A7A9", x"1C91", x"C314", x"A0F9", x"2E6D", x"A80E", x"5F10", x"911E", x"EF08", x"399F", x"5C75", x"C599",
        x"32DE", x"C841", x"175C", x"30DA", x"7D7C", x"5BB4", x"6CB4", x"C00E", x"38F5", x"0994", x"E7CE", x"7C2B", x"6E6A", x"B680", x"5234", x"4055",
        x"42F0", x"ED7F", x"148D", x"1BE9", x"E49D", x"2792", x"6B0E", x"BCA6", x"B2EE", x"2980", x"BE43", x"3B2F", x"5349", x"10D2", x"DD59", x"13D4",
        x"7166", x"85D9", x"E224", x"DBC3", x"B5E0", x"83CC", x"99A6", x"A56C", x"6A3F", x"D9FE", x"7A00", x"DADD", x"C4E0", x"FF61", x"6B30", x"A3D3",
        x"2C39", x"D1D4", x"F90A", x"CF05", x"4B8A", x"C8D5", x"B4A6", x"4670", x"A07B", x"E3CF", x"F7C0", x"5E7A", x"7B3D", x"081B", x"BAF1", x"17AC",
        x"02F2", x"DD74", x"28C6", x"C8F0", x"D414", x"68C0", x"3483", x"76DD", x"DEAC", x"7B61", x"EE7A", x"1CB1", x"21DF", x"E500", x"7C84", x"4010",
        x"FA52", x"7EB8", x"B4AF", x"20B5", x"9FB8", x"ED7F", x"E93B", x"26EE", x"0CA9", x"002C", x"65BC", x"2EB7", x"84E3", x"DBA8", x"5414", x"0F89",
        x"669D", x"72BD", x"C60E", x"17E7", x"33ED", x"3800", x"9E06", x"054A", x"D022", x"DC4A", x"EB87", x"EDC3", x"2870", x"B7E4", x"0FE2", x"18E6",
        x"828F", x"AA23", x"644D", x"9028", x"61BF", x"8301", x"940B", x"CE23", x"A4C0", x"6D69", x"CC72", x"FEA7", x"86AE", x"A389", x"5B6A", x"7DE7",
        x"A57B", x"CD3C", x"3847", x"45CB", x"DBDF", x"F9D6", x"2F25", x"94D7", x"AA9C", x"85BD", x"0776", x"87B3", x"E811", x"B6F1", x"446A", x"C958",
        x"FA0C", x"7CFF", x"4EC9", x"5A8D", x"0B8E", x"C9BB", x"7E27", x"9F00", x"F615", x"92D2", x"FF92", x"B170", x"F563", x"4B8D", x"129E", x"3BDE",
        x"886F", x"3C83", x"3D37", x"EDDA", x"1539", x"471D", x"7256", x"494E", x"3733", x"1346", x"0E5E", x"FFCD", x"4C5E", x"2FB7", x"A123", x"BE0B"
    );

    -- colours: steps of the palette, x 32, for Y, Cb, Cr and for Y in the last quarter. Gold: one ramp, a step for every eighth of it;
    -- the dyed sets: six dyes (and two spare places)
    constant C_DYE : t_c16 := (
        x"00A0", x"FFCB", x"0044", x"00A0", x"012B", x"FF98", x"0064", x"012B", x"0190", x"FF73", x"007B", x"0190", x"0270", x"FF38", x"0077", x"0270",  -- Gold
        x"02C7", x"FF21", x"0075", x"02C7", x"0254", x"FFE9", x"FFC3", x"0254", x"022A", x"0032", x"FF83", x"022A", x"015A", x"001F", x"FFB2", x"015A",
        x"00BE", x"0071", x"FFD2", x"0195", x"0109", x"0035", x"FF94", x"01E0", x"013F", x"FFEA", x"FFA3", x"0216", x"0130", x"FFB8", x"0089", x"01DC",  -- Paris
        x"01A5", x"FF7E", x"0063", x"0206", x"0214", x"FFA8", x"0026", x"0204", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"008B", x"0005", x"0051", x"0162", x"00C2", x"FFEF", x"0080", x"0199", x"0111", x"FFBB", x"0092", x"01D2", x"0173", x"FF9A", x"0072", x"01F6",  -- Claret
        x"01CA", x"FF97", x"004D", x"022A", x"0212", x"FFB4", x"002D", x"0217", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"00AE", x"0057", x"FFC0", x"0185", x"00EE", x"0036", x"FF8E", x"01C5", x"0122", x"001D", x"FF74", x"01F9", x"0168", x"FFC6", x"FFAA", x"023F",  -- Peacock
        x"01BE", x"FF85", x"000C", x"0295", x"021D", x"FF95", x"0023", x"01D1", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"00D1", x"FFFA", x"0005", x"01A9", x"0111", x"FFEF", x"000F", x"01E8", x"014B", x"FFDF", x"001B", x"0222", x"0190", x"FFD1", x"0021", x"0267",  -- Ebony
        x"01D0", x"FFC8", x"0025", x"0283", x"0216", x"FFC8", x"001F", x"0221", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"00A2", x"005F", x"FFDD", x"0179", x"00DD", x"0056", x"FFCE", x"01B4", x"0126", x"0052", x"FFC3", x"01FD", x"0181", x"003A", x"FFCB", x"0255",  -- Indigo
        x"01D7", x"FFFD", x"FFF1", x"02AF", x"021E", x"FFC9", x"0017", x"0208", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"00A0", x"0038", x"003A", x"0178", x"00DB", x"0025", x"0065", x"01B2", x"0120", x"000B", x"0083", x"01EE", x"017C", x"FFE6", x"006F", x"01F9",  -- Rose
        x"01C4", x"FFC9", x"0056", x"0217", x"0212", x"FFC0", x"0030", x"0224", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"00B2", x"FFD5", x"FFF1", x"0189", x"00FD", x"FFBB", x"FFF3", x"01D4", x"0150", x"FF9D", x"0000", x"0227", x"018C", x"FF91", x"0018", x"0263",  -- Olive
        x"01C6", x"FF8A", x"002B", x"0279", x"021A", x"FFA9", x"0022", x"01F0", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000" 
    );
    -- which dye a piece takes, by the number of pieces
    type t_which is array (0 to 7) of natural range 0 to 7;
    constant C_WHICH_2 : t_which := (0, 2, 5, 5, 5, 5, 5, 5);
    constant C_WHICH_3 : t_which := (0, 2, 3, 5, 5, 5, 5, 5);
    constant C_WHICH_4 : t_which := (0, 1, 2, 4, 5, 5, 5, 5);
    constant C_WHICH_5 : t_which := (0, 1, 2, 3, 4, 5, 5, 5);
    constant C_WHICH_6 : t_which := (0, 1, 2, 2, 3, 4, 5, 5);
    constant C_WHICH_7 : t_which := (0, 1, 1, 2, 3, 4, 4, 5);

    -- the light of a straw, by its angle to the lamp in half a turn (12 steps early: the chances' middle): 0.13 + 0.92 |sin|^2.4 on the
    -- palette's scale (8 bits), and how much its chances show in it (4 bits)
    function f_light return t_c16 is
        variable t    : t_c16;
        variable a, g : real;
        variable l, n : integer;
    begin
        for i in 0 to 255 loop
            a := abs(sin((real(i) - 11.5) * MATH_PI / 256.0));
            g := 0.13;
            if a > 0.0 then
                g := 0.13 + 0.92 * a ** 2.4;
            end if;
            if g > 1.0 then
                g := 1.0;
            end if;
            l := integer((0.20 + 0.96 * g) / 1.16 * 255.0);
            n := integer(8.0 + 8.0 * a);
            if n > 15 then
                n := 15;
            end if;
            t(i) := "0000" & std_logic_vector(to_unsigned(n, 4)) & std_logic_vector(to_unsigned(l, 8));
        end loop;
        return t;
    end function;
    constant C_LIGHT : t_c16 := f_light;

    -- the brass wire, by its lean to the lamp (4 bits) and the place across it (side, 3 bits): Y / 8 (7 bits), Cb / 16 (5), Cr / 16 (4)
    constant C_BRASS : t_c16 := (
        x"C746", x"C346", x"B946", x"A547", x"7F58", x"6577", x"6577", x"6577", x"C546", x"BD46", x"B147", x"9957", x"7167", x"5786", x"5786", x"5786",
        x"C736", x"C736", x"C146", x"B147", x"8D57", x"7368", x"7368", x"7368", x"C346", x"B946", x"A947", x"8F57", x"6377", x"4995", x"4995", x"4995",
        x"C936", x"CB36", x"C936", x"BB46", x"9B47", x"8158", x"8158", x"8158", x"C146", x"B347", x"A147", x"8357", x"5786", x"39B4", x"39B4", x"39B4",
        x"CB36", x"CF46", x"CF46", x"C736", x"AB47", x"9157", x"9157", x"9157", x"BF46", x"AF47", x"9957", x"7958", x"4995", x"2BC3", x"2BC3", x"2BC3",
        x"CD36", x"D355", x"D555", x"D146", x"B946", x"A147", x"A147", x"A147", x"BF46", x"AB47", x"8F57", x"6D67", x"3DA4", x"1DD3", x"1DD3", x"1DD3",
        x"CD36", x"D755", x"DB64", x"D965", x"C736", x"AF47", x"AF47", x"AF47", x"BD46", x"A547", x"8757", x"6377", x"2FC4", x"1BD2", x"1BD2", x"1BD2",
        x"CF46", x"DB65", x"E184", x"E184", x"D355", x"BF46", x"BF46", x"BF46", x"BB46", x"A147", x"7F58", x"5986", x"21D3", x"1BD2", x"1BD2", x"1BD2",
        x"D146", x"DF74", x"E793", x"E9A3", x"DF74", x"CF46", x"CF46", x"CF46", x"B946", x"9B57", x"7758", x"4F95", x"1BD2", x"1BD2", x"1BD2", x"1BD2",
        x"B946", x"9B57", x"7758", x"4F95", x"1BD2", x"1BD2", x"1BD2", x"1BD2", x"D146", x"DF74", x"E793", x"E9A3", x"DF74", x"CF46", x"CF46", x"CF46",
        x"BB46", x"A147", x"7F58", x"5986", x"21D3", x"1BD2", x"1BD2", x"1BD2", x"CF46", x"DB65", x"E184", x"E184", x"D355", x"BF46", x"BF46", x"BF46",
        x"BD46", x"A547", x"8757", x"6377", x"2FC4", x"1BD2", x"1BD2", x"1BD2", x"CD36", x"D755", x"DB64", x"D965", x"C736", x"AF47", x"AF47", x"AF47",
        x"BF46", x"AB47", x"8F57", x"6D67", x"3DA4", x"1DD3", x"1DD3", x"1DD3", x"CD36", x"D355", x"D555", x"D146", x"B946", x"A147", x"A147", x"A147",
        x"BF46", x"AF47", x"9957", x"7958", x"4995", x"2BC3", x"2BC3", x"2BC3", x"CB36", x"CF46", x"CF46", x"C736", x"AB47", x"9157", x"9157", x"9157",
        x"C146", x"B347", x"A147", x"8357", x"5786", x"39B4", x"39B4", x"39B4", x"C936", x"CB36", x"C936", x"BB46", x"9B47", x"8158", x"8158", x"8158",
        x"C346", x"B946", x"A947", x"8F57", x"6377", x"4995", x"4995", x"4995", x"C736", x"C736", x"C146", x"B147", x"8D57", x"7368", x"7368", x"7368",
        x"C546", x"BD46", x"B147", x"9957", x"7167", x"5786", x"5786", x"5786", x"C746", x"C346", x"B946", x"A547", x"7F58", x"6577", x"6577", x"6577"
    );
    ---------------------------------------------------------------------------

    signal s_rs_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_pmq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_acq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_stq  : std_logic_vector(31 downto 0) := (others => '0');
    signal s_rgq  : std_logic_vector(11 downto 0) := (others => '0');
    signal s_cpq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_lnq, s_v0q, s_u0q, s_svq, s_suq, s_phq, s_rbq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_pyq, s_puq, s_pvq : std_logic_vector(7 downto 0) := (others => '0');
    signal s_h1q, s_h2q, s_dyq, s_ltq, s_brq : std_logic_vector(15 downto 0) := (others => '0');   -- tables

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_rs  : signal is true;
    attribute no_rw_check of r_acc : signal is true;
    attribute no_rw_check of r_st  : signal is true;
    attribute no_rw_check of r_rg  : signal is true;
    attribute no_rw_check of r_cp  : signal is true;
    attribute no_rw_check of r_pm  : signal is true;
    attribute no_rw_check of r_ln  : signal is true;
    attribute no_rw_check of r_v0  : signal is true;
    attribute no_rw_check of r_u0  : signal is true;
    attribute no_rw_check of r_sv  : signal is true;
    attribute no_rw_check of r_su  : signal is true;
    attribute no_rw_check of r_ph  : signal is true;
    attribute no_rw_check of r_rb  : signal is true;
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
    signal s_xe   : unsigned(10 downto 0) := to_unsigned(1986, 11);  -- s_x where the drawn line ends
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
    signal r_odd  : std_logic := '0';                                -- every other line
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
    signal s_hv   : unsigned(11 downto 0) := (others => '0');        -- the lozenges (p_own): at q = 3 the value of cell s_x(10 downto 3) - 3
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

    -- lozenges: how far from the middle, across and down, 8192 = from one to the next; how far they have opened
    signal n_dx, n_dy : unsigned(8 downto 0) := (others => '0');
    signal n_x0, n_y0 : unsigned(13 downto 0) := (others => '0');
    signal n_x, n_y : unsigned(13 downto 0) := (others => '0');
    signal n_bx, n_by : std_logic := '0';                            -- past the middle
    signal n_ph   : unsigned(12 downto 0) := (others => '0');
    signal n_s, n_q : unsigned(12 downto 0) := (others => '0');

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
    signal w_x, w_thr, w_low, w_g, w_b, w_sh, w_cam, w_lx, w_ly, w_oy, w_ox, w_nn, w_cz, w_wj, w_to, w_tb : std_logic;

    -- what it hands out
    signal s_low  : unsigned(11 downto 0) := to_unsigned(512, 12);   -- the dark bound
    signal s_g    : unsigned(11 downto 0) := to_unsigned(364, 12);   -- gain x 256
    signal s_bc   : unsigned(5 downto 0) := to_unsigned(32, 6);      -- the step of the smoothing, x 64
    signal s_si   : unsigned(3 downto 0) := (others => '0');         -- its delay across: cells and pixels
    signal s_sf   : unsigned(2 downto 0) := (others => '0');
    signal s_nc   : unsigned(5 downto 0) := (others => '0');         -- 63 - camera strength
    signal s_lx, s_ly : signed(6 downto 0) := (others => '0');       -- the way to the lamp, 63 = 1
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11
    signal s_flip : std_logic;                                       -- S7: light and dark change places
    signal s_n1   : unsigned(2 downto 0) := to_unsigned(5, 3);       -- pieces - 1
    signal s_nn   : unsigned(3 downto 0) := to_unsigned(6, 4);
    signal s_kn   : unsigned(4 downto 0) := to_unsigned(11, 5);      -- 64 / pieces, a little more at 720 lines and SD (thinner lines)
    signal s_wj   : unsigned(5 downto 0) := to_unsigned(22, 6);      -- how wide a straw is, in half pixels of this raster
    signal s_dyc  : std_logic_vector(5 downto 0) := (others => '0'); -- how high a line is
    signal k_to   : unsigned(4 downto 0) := (others => '0');         -- whose numbers the processor hands out

    -- the picture on the way out: "f" = d_u(2 downto 0)
    signal d_u    : unsigned(10 downto 0) := (others => '0');
    signal d_ra   : unsigned(9 downto 0) := (others => '0');
    signal d_q1, d_q2, d_q3, d_q4 : unsigned(11 downto 0) := (others => '0');
    signal d_e1, d_e2 : signed(12 downto 0) := (others => '0');
    signal d_a    : signed(13 downto 0) := (others => '0');
    signal d_b    : signed(6 downto 0) := (others => '0');
    signal d_p    : signed(20 downto 0);                             -- the product: two halves, added where it is used
    signal d_pl   : signed(16 downto 0) := (others => '0');
    signal d_ph   : signed(17 downto 0) := (others => '0');
    signal d_tn, d_t1, d_t2, d_t3, d_t4 : unsigned(11 downto 0) := (others => '0');
    signal d_gx, d_gy, d_gyh : signed(12 downto 0) := (others => '0');
    signal d_ax, d_ay, d_mx, d_mn : unsigned(11 downto 0) := (others => '0');
    signal d_g    : unsigned(12 downto 0) := (others => '0');
    signal d_s    : signed(19 downto 0) := (others => '0');
    signal d_ng   : unsigned(12 downto 0) := (others => '0');
    signal d_ns   : signed(19 downto 0) := (others => '0');
    signal d_ex, d_ey : unsigned(2 downto 0) := (others => '0');
    signal d_m    : unsigned(5 downto 0) := (others => '0');
    signal d_ng2  : unsigned(16 downto 0) := (others => '0');
    signal d_g0   : unsigned(11 downto 0) := (others => '0');
    signal d_n1, d_n0 : signed(7 downto 0) := (others => '0');
    signal d_t    : unsigned(14 downto 0) := (others => '0');
    signal d_ts   : signed(12 downto 0) := (others => '0');
    signal d_gi   : unsigned(14 downto 0) := (others => '0');
    signal d_gs   : signed(12 downto 0) := (others => '0');
    signal d_nl   : signed(10 downto 0) := (others => '0');
    signal d_nd   : signed(8 downto 0) := (others => '0');

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- its colour, Cb and Cr
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_ou0, s_ou1, s_ou2, s_ouf : signed(9 downto 0) := (others => '0');
    signal s_ov0, s_ov1, s_ov2, s_ovf : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;

    -- p_lay
    signal l_n, l_n1, l_n2 : unsigned(6 downto 0) := (others => '0');   -- whose (5 bits), high part, step
    signal l_run, l_r1, l_r2, l_c, l_we, l_pw : std_logic := '0';
    signal l_a, l_b, l_wd : signed(15 downto 0) := (others => '0');
    signal l_wa   : unsigned(6 downto 0) := (others => '0');

    -- p_piece
    signal a1_n   : signed(19 downto 0) := (others => '0');
    signal a1_g, a2_g : unsigned(11 downto 0) := (others => '0');
    signal a1_2, a1_4 : std_logic := '0';                            -- two (four) pieces are taken as one
    signal a2_d   : unsigned(12 downto 0) := (others => '0');
    signal a2_t   : unsigned(2 downto 0) := (others => '0');
    signal a2_h, a2_0, a3_h, a3_x, a4_h, a4_x, a5_h : std_logic := '0';
    signal a3_t, a4_t, a5_t, a6_t : unsigned(2 downto 0) := (others => '0');
    signal a3_a   : unsigned(9 downto 0) := (others => '0');
    signal a3_b   : unsigned(8 downto 0) := (others => '0');
    signal a4_l   : signed(15 downto 0) := (others => '0');
    signal a4_m   : signed(14 downto 0) := (others => '0');
    signal a5_d   : unsigned(5 downto 0) := (others => '0');         -- how far the edge is, 0.134 pixels
    signal a6_m   : unsigned(3 downto 0) := (others => '0');
    signal a6_w   : std_logic := '0';
    signal a6_b   : std_logic_vector(7 downto 0) := (others => '0');

    -- p_place
    signal b_c, b_x : signed(11 downto 0) := (others => '0');        -- half pixels from the middle; the same folded into strips
    signal b_m    : std_logic := '0';                                -- a mirrored strip
    signal b_s    : std_logic_vector(4 downto 0) := (others => '0'); -- the strip
    signal b_v0   : unsigned(14 downto 0) := (others => '0');
    signal b_sv   : signed(11 downto 0) := (others => '0');
    signal b_su   : signed(7 downto 0) := (others => '0');
    signal b_v1, b_v2, b_v : unsigned(14 downto 0) := (others => '0');
    signal b_p0, b_p1, b_p2 : signed(15 downto 0) := (others => '0');
    signal b_p3   : signed(19 downto 0) := (others => '0');
    signal b_q0   : signed(11 downto 0) := (others => '0');
    signal b_q1   : signed(13 downto 0) := (others => '0');
    signal b_q2   : signed(17 downto 0) := (others => '0');
    signal b_u0, b_u1, b_u2, b_u : unsigned(11 downto 0) := (others => '0');

    -- p_straw
    type t_mt is array (natural range <>) of unsigned(3 downto 0);
    signal c_mt   : t_mt(79 to 86) := (others => (others => '0'));   -- mirrored, piece
    signal c_mj   : t_mt(84 to 93) := (others => (others => '0'));   -- light left beside a joint, 15 = all
    signal c2_r, c3_r, c4_r, c5_r : unsigned(7 downto 0) := (others => '0');
    signal c2_u, c3_u : unsigned(11 downto 0) := (others => '0');
    signal c2_f   : unsigned(5 downto 0) := (others => '0');
    signal c2_q, c3_q, c4_q, c5_q, c6_q, c7_q : unsigned(1 downto 0) := (others => '0');
    signal c3_h, c7_h : std_logic_vector(15 downto 0) := (others => '0');
    signal c3_p   : signed(12 downto 0) := (others => '0');
    signal c4_s   : unsigned(7 downto 0) := (others => '0');
    signal c4_b   : unsigned(6 downto 0) := (others => '0');
    signal c5_b, c6_b, c7_b : unsigned(3 downto 0) := (others => '0');
    signal c8_d   : unsigned(5 downto 0) := (others => '0');
    signal c8_n, c9_n, c10_n, c11_n : signed(4 downto 0) := (others => '0');
    signal c8_f, c9_f : unsigned(8 downto 0) := (others => '0');
    signal c11_l, c12_l, c13_l, c14_l : unsigned(7 downto 0) := (others => '0');
    signal c11_n4 : unsigned(3 downto 0) := (others => '0');
    signal c12_p  : signed(8 downto 0) := (others => '0');
    signal c13_z  : std_logic_vector(15 downto 0) := (others => '0');
    signal c14_z, c15_z, c16_z : std_logic_vector(11 downto 0) := (others => '0');
    signal c14_m  : unsigned(3 downto 0) := (others => '0');
    signal c15_p  : signed(12 downto 0) := (others => '0');
    signal c16_i  : unsigned(5 downto 0) := (others => '0');
    signal c17_w, c18_w : std_logic := '0';
    signal c18_y  : unsigned(7 downto 0) := (others => '0');
    signal c18_u, c18_v : signed(7 downto 0) := (others => '0');
    signal c18_z  : std_logic_vector(15 downto 0) := (others => '0');
    signal c19_y  : unsigned(9 downto 0) := (others => '0');
    signal c19_u, c19_v, c21_u, c21_v, c22_u, c22_v, c23_u, c23_v : signed(9 downto 0) := (others => '0');
    signal c20_y, c20_u, c20_v : unsigned(10 downto 0) := (others => '0');   -- colour + 576
    signal c21_y  : signed(12 downto 0) := (others => '0');
    signal c22_y, c23_y : unsigned(9 downto 0) := (others => '0');

    -- p_dye
    signal q_run  : std_logic := '0';
    signal q_z    : unsigned(2 downto 0) := (others => '0');
    signal q_n    : unsigned(12 downto 0) := (others => '0');        -- Y Cb Cr, piece, light, step
    signal q_ad   : unsigned(7 downto 0) := (others => '0');
    signal q_ac   : signed(15 downto 0) := (others => '0');

    -- p_win
    signal g_x, g_y : signed(15 downto 0) := (others => '0');        -- t99: the place in the window, x 16
    signal g_dx   : signed(6 downto 0) := (others => '0');
    signal g_dy   : signed(3 downto 0) := (others => '0');
    signal g_a    : signed(8 downto 0) := (others => '0');           -- t100: what the lacquer adds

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
                    s_vc <= "11"; s_wm1 <= to_unsigned(719, 11);  s_xe <= to_unsigned(786, 11);  s_cvx <= to_unsigned(16, 5); s_cvy <= to_unsigned(18, 5);
                when 8 | 12 =>                                                 -- 576
                    s_vc <= "10"; s_wm1 <= to_unsigned(719, 11);  s_xe <= to_unsigned(786, 11);  s_cvx <= to_unsigned(16, 5); s_cvy <= to_unsigned(15, 5);
                when 5 | 6 | 14 =>                                             -- 720p
                    s_vc <= "01"; s_wm1 <= to_unsigned(1279, 11); s_xe <= to_unsigned(1346, 11); s_cvx <= to_unsigned(12, 5); s_cvy <= to_unsigned(12, 5);
                when others =>                                                 -- 1080
                    s_vc <= "00"; s_wm1 <= to_unsigned(1919, 11); s_xe <= to_unsigned(1986, 11); s_cvx <= to_unsigned(8, 5);  s_cvy <= to_unsigned(8, 5);
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 | 1 | 2 | 10 => s_il <= '1';
                when others             => s_il <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 | 1 | 5 | 8 | 12 => s_slow <= '0';
                when others                                   => s_slow <= '1';   -- 24 .. 30 fields a second
            end case;

            -- 1, 1.5, 1.875, 2.25 pixels of 1080 lines, twice that when interlaced
            case std_logic_vector'(s_vc & s_il) is
                when "000"  => s_dyc <= "001000";
                when "001"  => s_dyc <= "010000";
                when "010"  => s_dyc <= "001100";
                when "100"  => s_dyc <= "001111";
                when "101"  => s_dyc <= "011110";
                when "110"  => s_dyc <= "010010";
                when "111"  => s_dyc <= "100100";
                when others => s_dyc <= "011000";
            end case;
            case s_vc is
                when "00"   => g_dx <= to_signed(17, 7); g_dy <= to_signed(-2, 4);
                               n_dx <= to_unsigned(86, 9);  n_x0 <= to_unsigned(10535, 14); n_dy <= to_unsigned(126, 9); n_y0 <= to_unsigned(8127, 14);
                when "01"   => g_dx <= to_signed(26, 7); g_dy <= to_signed(-3, 4);
                               n_dx <= to_unsigned(129, 9); n_x0 <= to_unsigned(10643, 14); n_dy <= to_unsigned(189, 9); n_y0 <= to_unsigned(7938, 14);
                when "10"   => g_dx <= to_signed(35, 7); g_dy <= to_signed(-4, 4);
                               n_dx <= to_unsigned(172, 9); n_x0 <= to_unsigned(8170, 14);  n_dy <= to_unsigned(236, 9); n_y0 <= to_unsigned(7788, 14);
                when others => g_dx <= to_signed(35, 7); g_dy <= to_signed(-4, 4);
                               n_dx <= to_unsigned(172, 9); n_x0 <= to_unsigned(8170, 14);  n_dy <= to_unsigned(284, 9); n_y0 <= to_unsigned(7668, 14);
            end case;
            -- 64 / pieces, x 1.2 at 720 lines, x 1.4 at SD
            case std_logic_vector'(s_vc & std_logic_vector(s_n1)) is
                when "00010" => s_kn <= to_unsigned(21, 5);
                when "00011" => s_kn <= to_unsigned(16, 5);
                when "00100" => s_kn <= to_unsigned(13, 5);
                when "00101" => s_kn <= to_unsigned(11, 5);
                when "00110" => s_kn <= to_unsigned(9, 5);
                when "00111" => s_kn <= to_unsigned(8, 5);
                when "01010" => s_kn <= to_unsigned(26, 5);
                when "01011" => s_kn <= to_unsigned(19, 5);
                when "01100" => s_kn <= to_unsigned(15, 5);
                when "01101" => s_kn <= to_unsigned(13, 5);
                when "01110" => s_kn <= to_unsigned(11, 5);
                when "01111" => s_kn <= to_unsigned(10, 5);
                when "10010" => s_kn <= to_unsigned(30, 5);
                when "10011" => s_kn <= to_unsigned(22, 5);
                when "10100" => s_kn <= to_unsigned(18, 5);
                when "10101" => s_kn <= to_unsigned(15, 5);
                when "10110" => s_kn <= to_unsigned(13, 5);
                when "10111" => s_kn <= to_unsigned(11, 5);
                when "11010" => s_kn <= to_unsigned(30, 5);
                when "11011" => s_kn <= to_unsigned(22, 5);
                when "11100" => s_kn <= to_unsigned(18, 5);
                when "11101" => s_kn <= to_unsigned(15, 5);
                when "11110" => s_kn <= to_unsigned(13, 5);
                when "11111" => s_kn <= to_unsigned(11, 5);
                when others => s_kn <= (others => '-');
            end case;
            s_nn <= resize(s_n1, 4) + 1;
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

            -- the drawn line: as long as the one that came in, 68 clocks later
            if s_x = 66 then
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
    -- The program's own scene, for K6 = 0 %: nested lozenges that open from the middle. A step a cell across, a step a row of cells down
    ---------------------------------------------------------------------------
    p_own : process(clk)
    begin
        if rising_edge(clk) then
            if s_fld = '1' then
                n_y  <= n_y0;
                n_by <= '0';
            elsif s_av(7) = '1' and s_av(6) = '0' and r_lst = '1' then
                if n_by = '1' then
                    n_y <= n_y + n_dy;
                elsif n_y(13 downto 7) = 0 then
                    n_by <= '1';
                else
                    n_y <= n_y - n_dy;
                end if;
            end if;
            if g_go = '1' then
                n_x  <= n_x0;
                n_bx <= '0';
            elsif s_x(2 downto 0) = 5 then
                if n_bx = '1' then
                    n_x <= n_x + n_dx;
                elsif n_x(13 downto 7) = 0 then
                    n_bx <= '1';
                else
                    n_x <= n_x - n_dx;
                end if;
            end if;
            n_s <= n_x(12 downto 0) + n_y(12 downto 0);
            n_q <= n_s - n_ph;
            if s_x(2 downto 0) = 0 then
                s_hv <= n_q(11 downto 0) xor (11 downto 0 => n_q(12));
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
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= "000000" & std_logic_vector(s_cnt);
                when 9      => c_in <= "000000" & (not s_vc(1) and not s_vc(0)) & (not s_vc(1) and s_vc(0)) & s_vc(1) & "0000000";
                when 10     => c_in <= x"000" & "00" & s_vc;
                when 11     => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 12     => c_in <= s_dyc & "0000000000";
                when 13     => c_in <= "000" & s_vc(1) & "00000" & s_vc(1) & "000000";
                when 14     => c_in <= "0000000" & s_slow & '1' & not s_slow & "000000";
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
    w_lx  <= c_ow and c_ir(7) and c_ir(2);
    w_ly  <= c_ow and c_ir(7) and c_ir(1);
    w_oy  <= c_ow and c_ir(7) and c_ir(0);
    w_ox  <= c_ow and c_ir(6) and c_ir(4);
    w_nn  <= c_ow and c_ir(6) and c_ir(3);
    w_cz  <= c_ow and c_ir(6) and c_ir(2);
    w_wj  <= c_ow and c_ir(6) and c_ir(1);
    w_to  <= c_ow and c_ir(6) and c_ir(0);
    w_tb  <= c_ow and c_ir(5);                                       -- c_ir(4 downto 0): which number; k_to: whose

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
            if w_oy  = '1' then o_y0  <= unsigned(c_a(9 downto 0)); end if;
            if w_ox  = '1' then o_dr  <= unsigned(c_a(10 downto 0)); n_ph <= unsigned(c_a(10 downto 0)) & "00"; end if;
            if w_nn  = '1' then s_n1  <= unsigned(c_a(2 downto 0)); end if;
            if w_wj  = '1' then s_wj  <= unsigned(c_a(13 downto 8)); end if;
            if w_to  = '1' then k_to  <= unsigned(c_a(4 downto 0)); end if;
            if s_fld = '1' then
                s_sw <= registers_in(6)(4 downto 0);
            end if;
        end if;
    end process;

    s_flip <= s_sw(0);

    ---------------------------------------------------------------------------
    -- The way out. d_u(10 downto 3) = the column being fetched + 3 (its place in the ring); f = d_u(2 downto 0).
    -- With c the column, i = clocks from its first address (f = i + 3):
    --   i 0 .. 3   the four rows above this line, A B C D (row - 4 .. row - 1; the top row stands for what is above it)
    --              In row 0 that is the last field's top row (r_cp, kept in row 2); row 1 goes over from it to this field's
    --   4, 6       brightness B + (C - B) y          6, 8    slope down, (C - A) at B to (D - B) at C
    --   7 .. 11    slope of column c - 1, its size g = larger + half the smaller, how it leans to the lamp
    --   12 .. 18   both doubled until g is 4096 or more; one over it; that doubled back as often
    --   28         the pixels between columns c - 2 and c - 1 start; eight steps
    -- Multiplier: loaded at f = 7 (brightness), 1 (slope), 3 and 4 (slope to the lamp), 6 (light x one over g).
    -- d_gx and d_gyh (at f = 3, 4) are the slopes of column c - 1 in 1/4096 of the range over two cells.
    ---------------------------------------------------------------------------
    d_p <= shift_left(resize(d_ph, 21), 3) + d_pl;

    p_dis : process(clk)
        variable f    : unsigned(2 downto 0);
        variable v_u  : unsigned(11 downto 0);
        variable v_sl : unsigned(2 downto 0);
        variable v_mm : signed(11 downto 0);
        variable v_t  : unsigned(12 downto 0);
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
                               d_b <= resize(f_s(r_fy), 7);
                when 1      => d_a <= resize(d_e1, 14) - resize(d_e2, 14);
                               d_b <= resize(f_s(r_fy), 7);
                when 3      => d_a <= resize(d_gx, 14);
                               d_b <= s_lx;
                when 4      => d_a <= resize(d_gyh, 14);
                               d_b <= s_ly;
                when others => d_a <= resize(d_ns(19 downto 7), 14);
                               d_b <= f_s(f_rec(d_ng(11 downto 7) and (4 downto 0 => d_ng(12))));
            end case;
            d_pl <= f_mul(d_a, unsigned(d_b(2 downto 0)));
            d_ph <= f_muls(d_a, d_b(6 downto 3));

            -- brightness, slopes
            v_t := unsigned(f_s(d_q4) + d_p(15 downto 3));
            if f = 1 then
                d_tn <= v_t(11 downto 0);
                d_t1 <= d_tn;
                d_t2 <= d_t1;
                d_t3 <= d_t2;
                d_t4 <= d_t3;
            end if;
            d_gx <= f_s(d_tn) - f_s(d_t2);
            if f = 0 then
                d_e2 <= d_e1;
            end if;
            if f = 3 then
                d_gy  <= d_e2 + d_p(15 downto 3);
                d_gyh <= d_gy;
            end if;
            -- size and one over it
            d_ax <= unsigned(d_gx(11 downto 0)) xor (11 downto 0 => d_gx(12));
            if f = 3 then
                d_ay <= unsigned(d_gy(11 downto 0)) xor (11 downto 0 => d_gy(12));
            end if;
            if d_ax > d_ay then
                d_mx <= d_ax;
                d_mn <= d_ay;
            else
                d_mx <= d_ay;
                d_mn <= d_ax;
            end if;
            d_g <= resize(d_mx, 13) + d_mn(11 downto 1);
            -- the lean: two products
            if f = 5 then
                d_s <= d_p(19 downto 0);
            else
                d_s <= d_s + d_p(19 downto 0);
            end if;
            -- both doubled, up to six times, until the size fills its register
            if f = 7 then
                d_ng <= d_g;
                d_ns <= d_s;
                d_ex <= "000";
            elsif d_ng(12) = '0' and f /= 6 then
                d_ng <= shift_left(d_ng, 1);
                d_ns <= shift_left(d_ns, 1);
                d_ex <= d_ex + 1;
            end if;
            -- one over it, over the number of pieces, doubled as often: a piece's width in 1/32 of 0.134 pixels of this raster
            if f = 6 then
                d_m <= f_rec(d_ng(11 downto 7) and (4 downto 0 => d_ng(12)));
            end if;
            v_mm := f_mul(f_s(d_m), s_kn);
            if f = 0 then
                d_ng2 <= resize(unsigned(v_mm(10 downto 0)), 17);
            elsif d_ey /= 0 then
                d_ng2 <= shift_left(d_ng2, 1);
            end if;
            if f = 7 then
                d_ey <= d_ex;
            elsif d_ey /= 0 and f /= 0 then
                d_ey <= d_ey - 1;
            end if;
            if f = 0 then
                d_n1 <= d_p(18 downto 11);
            end if;

            -- eight steps from one column to the next
            if f = 7 then
                d_t  <= d_t4 & "000";
                d_ts <= f_s(d_t3) - f_s(d_t4);
                d_gi <= d_g0 & "000";
                v_u  := d_ng2(16 downto 5);
                d_gs <= f_s(v_u) - f_s(d_g0);
                d_g0 <= v_u;
                d_nl <= d_n0 & "000";
                d_nd <= resize(d_n1, 9) - resize(d_n0, 9);
                d_n0 <= d_n1;
            else
                d_t  <= unsigned(signed(d_t) + resize(d_ts, 15));
                d_gi <= unsigned(signed(d_gi) + resize(d_gs, 15));
                d_nl <= d_nl + resize(d_nd, 11);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Where every piece's straw stands on the next line: 18 numbers (8 pieces across, 8 along, the window's two), each in two parts, low 7 bits and
    -- high 16, a line's step added to it. In blanking; the processor sets them and starts the first line.
    --   s_lnq is number l_n1, l_a number l_n2, l_b the one before: at l_n2(0) = 1 the step and what it is added to
    ---------------------------------------------------------------------------
    p_rln : process(clk)
    begin
        if rising_edge(clk) then
            if l_we = '1' then
                r_ln(to_integer(l_wa)) <= std_logic_vector(l_wd);
            end if;
            s_lnq <= r_ln(to_integer(l_n));
        end if;
    end process;

    p_lay : process(clk)
        variable v_lo : unsigned(7 downto 0);
        variable v_hi : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            if (w_tb = '1' and c_ir(4 downto 3) = "11") or (p_av(C_T + 8) = '1' and p_av(C_T + 7) = '0') then
                l_n   <= (others => '0');
                l_run <= '1';
            elsif l_run = '1' then
                l_n <= l_n + 1;
                if l_n = 71 then
                    l_run <= '0';
                end if;
            end if;
            l_r1 <= l_run;
            l_n1 <= l_n;
            l_r2 <= l_r1;
            l_n2 <= l_n1;
            l_a  <= signed(s_lnq);
            l_b  <= l_a;
            v_lo := resize(unsigned(l_a(6 downto 0)), 8) + unsigned(l_b(6 downto 0));
            v_hi := (l_a & '1') + (l_b & l_c);
            l_we <= '0';
            l_pw <= '0';
            l_wa <= l_n2(6 downto 1) & '0';
            if l_n2(1) = '1' then
                l_wd <= v_hi(16 downto 1);
            else
                l_wd <= signed(resize(v_lo(6 downto 0), 16));
            end if;
            if l_r2 = '1' and l_n2(0) = '1' then
                l_we <= '1';
                l_pw <= l_n2(1);
                l_c  <= v_lo(7);
            end if;
            if w_tb = '1' and c_ir(4 downto 3) = "00" then
                l_we <= '1';
                l_wa <= k_to & unsigned(c_ir(1 downto 0));
                l_wd <= c_a(15 downto 0);
            end if;
        end if;
    end process;

    -- what p_place and p_straw look up: by the piece at t76 (r_ph by t86's)
    p_rv0 : process(clk)
    begin
        if rising_edge(clk) then
            if l_pw = '1' and l_wa(6 downto 5) = "00" then
                r_v0(to_integer(l_wa(4 downto 2))) <= std_logic_vector(l_wd);
            end if;
            s_v0q <= r_v0(to_integer(a3_t));
        end if;
    end process;

    p_ru0 : process(clk)
    begin
        if rising_edge(clk) then
            if l_pw = '1' and l_wa(6 downto 5) = "01" then
                r_u0(to_integer(l_wa(4 downto 2))) <= std_logic_vector(l_wd);
            end if;
            s_u0q <= r_u0(to_integer(a3_t));
        end if;
    end process;

    p_rsv : process(clk)
    begin
        if rising_edge(clk) then
            if w_tb = '1' and c_ir(4 downto 3) = "01" and k_to(3) = '0' then
                r_sv(to_integer(k_to(2 downto 0))) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_svq <= r_sv(to_integer(a3_t));
        end if;
    end process;

    p_rsu : process(clk)
    begin
        if rising_edge(clk) then
            if w_tb = '1' and c_ir(4 downto 3) = "01" and k_to(3) = '1' then
                r_su(to_integer(k_to(2 downto 0))) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_suq <= r_su(to_integer(a3_t));
        end if;
    end process;

    p_rph : process(clk)
    begin
        if rising_edge(clk) then
            if w_tb = '1' and c_ir(4 downto 3) = "10" then
                r_ph(to_integer(unsigned'(c_ir(0) & k_to(2 downto 0)))) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_phq <= r_ph(to_integer(c_mt(86)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Which piece, and how far away its edge is. Where a piece is narrower than 8 pixels two are taken as one, under 4 pixels four.
    -- The distance is the brightness from the edge x the width of a piece; both are cut to the bits that matter within 8 pixels
    ---------------------------------------------------------------------------
    p_piece : process(clk)
        variable v_t : unsigned(2 downto 0);
        variable v_f : unsigned(11 downto 0);
        variable v_h, v_i, v_b : std_logic;
        variable v_p : signed(19 downto 0);
        variable v_m : unsigned(3 downto 0);
        variable v_n : signed(3 downto 0);
    begin
        if rising_edge(clk) then
            -- t74: piece and place in it
            a1_n <= f_mul(f_s(d_t), s_nn);
            a1_g <= d_gi(14 downto 3);
            a1_2 <= '0';
            a1_4 <= '0';
            if d_gi(14 downto 3) < 60 then a1_2 <= '1'; end if;
            if d_gi(14 downto 3) < 30 then a1_4 <= '1'; end if;
            -- t75: which edge is nearer (a2_h: the light one), how far; the piece, the lightest of those taken as one
            v_t := unsigned(a1_n(17 downto 15));
            v_f := unsigned(a1_n(14 downto 3));
            if a1_4 = '1' then
                v_h := v_t(1);
            elsif a1_2 = '1' then
                v_h := v_t(0);
            else
                v_h := v_f(11);
            end if;
            a2_d <= ((v_t(0) xor v_h) and a1_4) & (v_f xor (11 downto 0 => v_h));
            a2_h <= v_h;
            a2_t <= v_t(2) & (v_t(1) or a1_4) & (v_t(0) or a1_2);
            a2_0 <= not v_t(2) and (not v_t(1) or a1_4) and (not v_t(0) or a1_2);
            a2_g <= a1_g;
            -- t76: the darkest group is piece 0; no edge below it, none above the lightest
            v_i := '0';
            if a2_t < s_n1 then
                v_i := '1';
            end if;
            if a2_0 = '1' then
                a3_t <= "000";
            elsif v_i = '1' then
                a3_t <= a2_t;
            else
                a3_t <= s_n1;
            end if;
            v_b := a2_g(11) or a2_g(10) or a2_g(9);
            if v_b = '1' then
                a3_a <= a2_d(9 downto 0);
                a3_b <= a2_g(11 downto 3);
            else
                a3_a <= a2_d(12 downto 3);
                a3_b <= a2_g(8 downto 0);
            end if;
            a3_x <= '0';
            if (a2_h = '1' and v_i = '0') or (a2_h = '0' and a2_0 = '1') or (v_b = '1' and a2_d(12 downto 10) /= "000") then
                a3_x <= '1';
            end if;
            a3_h <= a2_h;
            -- t77
            a4_l <= f_mul(f_s(a3_a), a3_b(4 downto 0));
            a4_m <= f_mul(f_s(a3_a), a3_b(8 downto 5));
            a4_x <= a3_x;
            a4_h <= a3_h;
            a4_t <= a3_t;
            -- t78
            v_p  := shift_left(resize(a4_m, 20), 5) + resize(a4_l, 20);
            a5_d <= unsigned(v_p(14 downto 9));
            if a4_x = '1' or v_p(18 downto 15) /= "0000" then
                a5_d <= (others => '1');
            end if;
            a5_h <= a4_h;
            a5_t <= a4_t;
            -- t79: the light left beside a saw line, or beside the wire; is this the wire, and which place of it
            if s_sw(2) = '1' then
                if a5_d < 24 then v_m := to_unsigned(6, 4);
                elsif a5_d < 27 then v_m := to_unsigned(7, 4);
                elsif a5_d < 29 then v_m := to_unsigned(8, 4);
                elsif a5_d < 31 then v_m := to_unsigned(9, 4);
                elsif a5_d < 34 then v_m := to_unsigned(10, 4);
                elsif a5_d < 36 then v_m := to_unsigned(11, 4);
                elsif a5_d < 38 then v_m := to_unsigned(12, 4);
                elsif a5_d < 42 then v_m := to_unsigned(13, 4);
                elsif a5_d < 48 then v_m := to_unsigned(14, 4);
                else v_m := to_unsigned(15, 4); end if;
            else
                if a5_d < 3 then v_m := to_unsigned(5, 4);
                elsif a5_d < 5 then v_m := to_unsigned(6, 4);
                elsif a5_d < 6 then v_m := to_unsigned(7, 4);
                elsif a5_d < 7 then v_m := to_unsigned(8, 4);
                elsif a5_d < 9 then v_m := to_unsigned(9, 4);
                elsif a5_d < 10 then v_m := to_unsigned(10, 4);
                elsif a5_d < 11 then v_m := to_unsigned(11, 4);
                elsif a5_d < 13 then v_m := to_unsigned(12, 4);
                elsif a5_d < 15 then v_m := to_unsigned(13, 4);
                elsif a5_d < 19 then v_m := to_unsigned(14, 4);
                else v_m := to_unsigned(15, 4); end if;
            end if;
            a6_m <= v_m;
            a6_w <= '0';
            if s_sw(2) = '1' and a5_d < 20 then
                a6_w <= '1';
            end if;
            v_n := d_nl(9 downto 6);
            if d_nl(10) /= d_nl(9) then
                v_n := d_nl(10) & (2 downto 0 => not d_nl(10));
            end if;
            a6_b <= std_logic_vector(v_n) & a5_h & std_logic_vector(a5_d(4 downto 2));
            a6_t <= a5_t;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The pixel's place across the straw (straws, 8.7) and along it: the piece's numbers for this line + x times its steps. Chevrons fold the line
    -- into strips 64 pixels wide, every other one mirrored. The chances are taken by the straw's number, so piece and strip are added to it.
    ---------------------------------------------------------------------------
    p_place : process(clk)
    begin
        if rising_edge(clk) then
            -- t77
            if s_x = 71 then
                if s_vc(1) = '1' then
                    b_c <= to_signed(-1440, 12);
                else
                    b_c <= to_signed(-1920, 12);
                end if;
            else
                case s_vc is
                    when "00"   => b_c <= b_c + 2;
                    when "01"   => b_c <= b_c + 3;
                    when others => b_c <= b_c + 4;
                end case;
            end if;
            -- t78
            if s_sw(1) = '1' then
                b_x <= "00000" & (b_c(6 downto 0) xor (6 downto 0 => b_c(7)));
                b_m <= b_c(7);
                b_s <= std_logic_vector(b_c(11 downto 7));
            else
                b_x <= b_c;
                b_m <= '0';
                b_s <= (others => '0');
            end if;
            b_v0 <= unsigned(s_v0q(14 downto 0));
            b_u0 <= unsigned(s_u0q(15 downto 4));
            b_sv <= signed(s_svq(11 downto 0));
            b_su <= signed(s_suq(11 downto 4));
            -- t79
            b_v1 <= (b_v0(14 downto 7) + unsigned'(b_s(0) & b_s(1) & b_s(2) & a5_t(0) & a5_t(1) & a5_t(2) & b_s(4) & b_s(3))) & b_v0(6 downto 0);
            b_p0 <= f_mul(b_sv, unsigned(b_x(3 downto 0)));
            b_p1 <= f_mul(b_sv, unsigned(b_x(7 downto 4)));
            b_p2 <= f_muls(b_sv, b_x(11 downto 8));
            b_q0 <= f_mul(b_su, unsigned(b_x(5 downto 2)));
            b_q1 <= f_muls(b_su, b_x(11 downto 6));
            b_u1 <= b_u0;
            -- t80
            b_p3 <= shift_left(resize(b_p1, 20), 4) + resize(b_p0, 20);
            b_v2 <= b_v1 + unsigned(b_p2(13 downto 0) & '0');
            b_q2 <= shift_left(resize(b_q1, 18), 4) + resize(b_q0, 18);
            b_u2 <= b_u1;
            -- t81
            b_v <= b_v2 + unsigned(resize(b_p3(19 downto 7), 15));
            b_u <= b_u2 + unsigned(b_q2(16 downto 5));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The straw. Light by its angle to the lamp; the angle a little different for every length of straw, and bending slowly along it; the light a
    -- little different for every length and every hair. Joints and edges take light away.
    ---------------------------------------------------------------------------
    p_rch : process(clk)
    begin
        if rising_edge(clk) then
            s_h1q <= C_CH1(to_integer(b_v(14 downto 7)));
            s_h2q <= C_CH2(to_integer(c5_r));
            s_ltq <= C_LIGHT(to_integer(c9_f(8 downto 1)));
            s_brq <= C_BRASS(to_integer(unsigned(c16_z(7 downto 0))));
        end if;
    end process;

    p_rrb : process(clk)
    begin
        if rising_edge(clk) then
            r_rb(to_integer(s_wp)) <= std_logic_vector(a6_m) & std_logic_vector(a6_t) & a6_w & a6_b;
            s_rbq <= r_rb(to_integer(s_wp - 12));
        end if;
    end process;

    p_straw : process(clk)
        variable v_j : unsigned(4 downto 0);
        variable v_m : unsigned(3 downto 0);
        variable v_h : unsigned(2 downto 0);
        variable v_n : unsigned(4 downto 0);
        variable v_l : signed(9 downto 0);
        variable v_i : unsigned(7 downto 0);
        variable v_d : unsigned(1 downto 0);
        variable v_u, v_v : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            c_mt(79) <= unsigned'(b_m & a5_t);
            for i in 80 to 86 loop
                c_mt(i) <= c_mt(i - 1);
            end loop;
            for i in 85 to 93 loop
                c_mj(i) <= c_mj(i - 1);
            end loop;
            -- t82 (its chances in p_rch); how far from the nearer joint, 128 = a straw; which hair
            c2_r <= b_v(14 downto 7);
            c2_f <= b_v(5 downto 0) xor (5 downto 0 => b_v(6));
            c2_q <= b_v(6 downto 5);
            c2_u <= b_u;
            -- t83
            c3_h <= s_h1q;
            c3_p <= f_mul(f_s(c2_f), s_wj);
            c3_r <= c2_r;
            c3_q <= c2_q;
            c3_u <= c2_u;
            -- t84: light left beside the joint; which length of straw (512 units of 0.82 pixels, shifted); the bend's place, 1024 units long
            v_j := unsigned(c3_p(9 downto 5)) or (4 downto 0 => c3_p(10) or c3_p(11));
            if v_j < 2 then v_m := to_unsigned(9, 4);
            elsif v_j < 4 then v_m := to_unsigned(10, 4);
            elsif v_j < 5 then v_m := to_unsigned(11, 4);
            elsif v_j < 7 then v_m := to_unsigned(12, 4);
            elsif v_j < 8 then v_m := to_unsigned(13, 4);
            elsif v_j < 11 then v_m := to_unsigned(14, 4);
            else v_m := to_unsigned(15, 4); end if;
            c_mj(84) <= v_m;
            c4_s <= c3_u(11 downto 4) + unsigned(c3_h(15 downto 11));
            c4_b <= c3_u(9 downto 3) + shift_left(resize(unsigned(c3_h(6 downto 2)), 7), 2);
            c4_r <= c3_r;
            c4_q <= c3_q;
            -- t85 (chances in p_rch)
            c5_r <= (c4_r(7 downto 5) + unsigned'(c4_s(5) & c4_s(6) & c4_s(7))) & c4_r(4 downto 0);
            c5_b <= c4_b(5 downto 2) xor (3 downto 0 => c4_b(6));
            c5_q <= c4_q;
            c6_b <= c5_b;
            c6_q <= c5_q;
            -- t87
            c7_h <= s_h2q;
            c7_b <= c6_b;
            c7_q <= c6_q;
            -- t88: how far off its angle, how far off its light
            c8_d <= ('0' & unsigned(c7_h(15 downto 12)) & '1') + c7_b;
            case c7_q is
                when "00"   => v_h := unsigned(c7_h(2 downto 0));
                when "01"   => v_h := unsigned(c7_h(5 downto 3));
                when "10"   => v_h := unsigned(c7_h(8 downto 6));
                when others => v_h := unsigned(c7_h(11 downto 9));
            end case;
            v_n  := ('0' & v_h & '1') + unsigned(c7_h(15 downto 12));
            c8_n <= signed(v_n xor "10000");
            c8_f <= unsigned(s_phq(14 downto 6));
            -- t89 (light in p_rch)
            c9_f  <= c8_f + c8_d;
            c9_n  <= c8_n;
            c10_n <= c9_n;
            c11_n <= c10_n;
            -- t91
            c11_l  <= unsigned(s_ltq(7 downto 0));
            c11_n4 <= unsigned(s_ltq(11 downto 8));
            -- t92
            c12_p <= f_mul(c11_n, c11_n4);
            c12_l <= c11_l;
            -- t93
            v_l := f_s('0' & c12_l) + resize(c12_p(8 downto 3), 10);
            if v_l(9) = '1' then
                c13_l <= (others => '0');
            else
                c13_l <= unsigned(v_l(7 downto 0)) or (7 downto 0 => v_l(8));
            end if;
            c13_z <= s_rbq;
            -- t94: the darker of the two
            if c_mj(93) < unsigned(c13_z(15 downto 12)) then
                c14_m <= c_mj(93);
            else
                c14_m <= unsigned(c13_z(15 downto 12));
            end if;
            c14_l <= c13_l;
            c14_z <= c13_z(11 downto 0);
            -- t95
            c15_p <= f_mul(f_s(c14_l), c14_m);
            c15_z <= c14_z;
            -- t96: to 64 lights, dithered (palette and brass at t97)
            v_d   := r_odd & (s_x(0) xor r_odd);
            v_i   := unsigned(c15_p(11 downto 4)) + v_d;
            c16_i <= v_i(7 downto 2);
            c16_z <= c15_z;
            -- t98
            c17_w <= c16_z(8);
            c18_w <= c17_w;
            c18_y <= unsigned(s_pyq);
            c18_u <= signed(s_puq);
            c18_v <= signed(s_pvq);
            c18_z <= s_brq;
            -- t99
            if c18_w = '1' then
                c19_y <= unsigned(c18_z(15 downto 9)) & "000";
                c19_u <= resize(signed(c18_z(8 downto 4)) & "0000", 10);
                c19_v <= signed(shift_left(resize(unsigned(c18_z(3 downto 0)), 10), 4));
            else
                c19_y <= c18_y & "00";
                c19_u <= c18_u & "00";
                c19_v <= c18_v & "00";
            end if;
            -- t100: lacquer makes light and colour deeper: x 1 1/8, - 51, and the window. Colour from 0 up here, so that no adder has its sign on
            -- both inputs
            v_u := unsigned(c19_u) xor "1000000000";
            v_v := unsigned(c19_v) xor "1000000000";
            if s_sw(3) = '1' then
                c20_y <= resize(c19_y, 11) + c19_y(9 downto 3);
                c20_u <= resize(v_u, 11) + v_u(9 downto 3);
                c20_v <= resize(v_v, 11) + v_v(9 downto 3);
            else
                c20_y <= resize(c19_y, 11);
                c20_u <= resize(v_u, 11) + 64;
                c20_v <= resize(v_v, 11) + 64;
            end if;
            -- t101
            c21_y <= signed(resize(c20_y, 13)) + resize(g_a, 13);
            c21_u <= signed(resize(c20_u - 576, 10));
            c21_v <= signed(resize(c20_v - 576, 10));
            -- t102
            if c21_y(12) = '1' then
                c22_y <= (others => '0');
            else
                c22_y <= unsigned(c21_y(9 downto 0)) or (9 downto 0 => c21_y(10) or c21_y(11));
            end if;
            c22_u <= c21_u;
            c22_v <= c21_v;
            c23_y <= c22_y;
            c23_u <= c22_u;
            c23_v <= c22_v;
            -- t104
            s_ey <= c23_y;
            s_eu <= c23_u;
            s_ev <= c23_v;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The palette: once a field, Y, Cb and Cr x 8 pieces x 64 lights, four clocks each. Every light adds a step to the one before
    ---------------------------------------------------------------------------
    p_dye : process(clk)
        variable v_c : natural range 0 to 7;
        variable v_k : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            if w_cz = '1' then
                q_z   <= unsigned(c_a(14 downto 12));
                q_n   <= (others => '0');
                q_run <= '1';
            elsif q_run = '1' then
                q_n <= q_n + 1;
                if q_n = 6143 then
                    q_run <= '0';
                end if;
            end if;
            case to_integer(s_n1) is
                when 2      => v_c := C_WHICH_2(to_integer(q_n(10 downto 8)));
                when 3      => v_c := C_WHICH_3(to_integer(q_n(10 downto 8)));
                when 4      => v_c := C_WHICH_4(to_integer(q_n(10 downto 8)));
                when 5      => v_c := C_WHICH_5(to_integer(q_n(10 downto 8)));
                when 6      => v_c := C_WHICH_6(to_integer(q_n(10 downto 8)));
                when others => v_c := C_WHICH_7(to_integer(q_n(10 downto 8)));
            end case;
            if q_z = 0 then
                v_c := to_integer(q_n(7 downto 5));
            end if;
            v_k := q_n(12 downto 11);
            if q_n(12 downto 11) = 0 and q_n(7 downto 6) = 3 then
                v_k := "11";
            end if;
            q_ad  <= q_z & to_unsigned(v_c, 3) & v_k;
            s_dyq <= C_DYE(to_integer(q_ad));
            if q_n(1 downto 0) = 2 then
                if q_n(7 downto 2) = 0 then
                    q_ac <= (others => '0');
                else
                    q_ac <= q_ac + signed(s_dyq);
                end if;
            end if;
        end if;
    end process;

    p_rpy : process(clk)
    begin
        if rising_edge(clk) then
            if q_run = '1' and q_n(1 downto 0) = 3 and q_n(12 downto 11) = 0 then
                r_py(to_integer(q_n(10 downto 2))) <= std_logic_vector(q_ac(14 downto 7));
            end if;
            s_pyq <= r_py(to_integer(unsigned(c16_z(11 downto 9)) & c16_i));
        end if;
    end process;

    p_rpu : process(clk)
    begin
        if rising_edge(clk) then
            if q_run = '1' and q_n(1 downto 0) = 3 and q_n(12 downto 11) = 1 then
                r_pu(to_integer(q_n(10 downto 2))) <= std_logic_vector(q_ac(14 downto 7));
            end if;
            s_puq <= r_pu(to_integer(unsigned(c16_z(11 downto 9)) & c16_i));
        end if;
    end process;

    p_rpv : process(clk)
    begin
        if rising_edge(clk) then
            if q_run = '1' and q_n(1 downto 0) = 3 and q_n(12 downto 11) = 2 then
                r_pv(to_integer(q_n(10 downto 2))) <= std_logic_vector(q_ac(14 downto 7));
            end if;
            s_pvq <= r_pv(to_integer(unsigned(c16_z(11 downto 9)) & c16_i));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The window in the lacquer: two panes across, three down, brighter at the top. p_lay sets the line's start; g_x, g_y / 16 = the place in it,
    -- -256 .. 255 across and 0 .. 767 down inside
    ---------------------------------------------------------------------------
    p_win : process(clk)
        variable v_in : std_logic;
        variable v_x, v_y : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            if l_pw = '1' and l_wa(6) = '1' and l_wa(2) = '0' then
                g_x <= l_wd;
            elsif p_av(99) = '1' then
                g_x <= g_x + g_dx;
            end if;
            if l_pw = '1' and l_wa(6) = '1' and l_wa(2) = '1' then
                g_y <= l_wd;
            elsif p_av(99) = '1' then
                g_y <= g_y + g_dy;
            end if;
            -- t100
            v_x  := g_x(15 downto 4);
            v_y  := g_y(15 downto 4);
            v_in := '0';
            if (v_x(11 downto 8) = "0000" or v_x(11 downto 8) = "1111") and v_x(8 downto 3) /= "000000" and v_x(8 downto 3) /= "111111" then
                v_in := '1';
            end if;
            if v_y(11 downto 10) /= "00" or v_y(9 downto 8) = "11" or (v_y(7 downto 3) = "00000" and v_y(9 downto 8) /= "00")
               or (v_y(7 downto 3) = "11111" and v_y(9 downto 8) /= "10") then
                v_in := '0';
            end if;
            if s_sw(3) = '0' then
                g_a <= (others => '0');
            elsif v_in = '1' then
                g_a <= to_signed(153, 9) - signed("00" & v_y(9 downto 3));
            else
                g_a <= to_signed(-51, 9);
            end if;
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
