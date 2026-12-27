-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Vidicon
-- Author:              czartroniks
--
-- The live picture through an old camera tube. What was bright stays on the tube as a charge and fades slowly: every light that moves draws a long
-- soft glowing tail, white at its head and coloured at its end. Round strong lights the picture goes black, the three tubes do not quite meet, so
-- edges are coloured, and toward the corners everything gets softer and darker.
--
-- A unit = a pixel of the 1080-line picture. The charge is kept for cells of 32 x 16 units (60 x 68 of them), as a logarithm in 6 bits: a step is 5 / 63
-- of an octave, 63 is nothing. So fading is an addition, a tail that gets weaker along the line is an addition too, and the picture reads the store as a
-- smooth surface: of the light, not of the steps, and with weights that hide a difference between even and odd cells, because fading takes a step from the
-- cells by turns (straight inside a cell along the line; from line to line C_WO and C_WM). A second, coarser map of 30 x 17 cells keeps how much light
-- is in a place (for the black rings) and how much it moves (for the colour wheel).
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end)
--   p_in      input latch (U / V swapped here: inside, U is Cb and V is Cr), source, field start s_fld, counters
--   p_osc     the built-in picture for S11 = Osc: three smooth travelling waves, clipped into soft coloured lights
--   p_way     the picture's way out of its ring: camera strength, ghost
--   p_own     the program's own scene, what K6 fades to: four round lights that travel
--   p_soft, p_col, p_hl   the soft light, the soft colour, and a softer light that says what is a light at all
--   p_mat     red, green, blue, into the two rings r_rb and r_gr
--   p_row, p_vig, p_max   lines and rows of cells; the corners' darkness; the light of every cell, taken in by area: a light has its full weight
--             once it covers four fifths of the cell
--   p_wlk, p_adr   the walk along the cells, six ahead of the picture: who has the memories when
--   p_tab, p_sur   three surfaces read from the store and the plan: charge, lights, movement
--   p_unit    writes the store (new light, tail along the line, fading) and the plan
--   p_reg3    where red and blue are read: out of register
--   p_pix     a pixel: tone curve, black ring, tail on top, corners; then light and colour
--   p_cpu     a tiny processor for everything that is worked out once a field, and between the lines for the tables of the tone curve and of the tail's
--             colours. Its program is in this file, in the lines that start with "--|"; the table r_pm below them is made from those lines
--   p_syn, p_out   syncs from their ring; [1 2 1] on Y, U and V, Negative, blanking gate, U / V swapped back; black for the first seven fields after
--             power-up, until every table is written
--
-- "cycle N" or "stage N" = a register that holds pixel 0 N clocks after data_in carried it. s_x is the number of the pixel that stands at stage 5.
--    24  l, the light after K6          33  L, the soft light        37  red / blue and green go into their rings
--   133  addresses into the rings, 96 pixels later        135  the tone curves' data        137  p_g1, p_r1, p_n
--   142  p_eg, p_er, green and red / blue with everything on them        145  s_ec, colour        146  s_ey, light        148  data_out

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture vidicon of program_top is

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

    -- 0 .. 7 -> its square
    function f_sq3(t : unsigned(2 downto 0)) return unsigned is
    begin
        case to_integer(t) is
            when 0      => return "000000";
            when 1      => return "000001";
            when 2      => return "000100";
            when 3      => return "001001";
            when 4      => return "010000";
            when 5      => return "011001";
            when 6      => return "100100";
            when others => return "110001";
        end case;
    end function;

    -- a sum of light and colour, held between 0 and 1023, its upper 8 bits
    function f_cl(a : signed(12 downto 0)) return unsigned is
        variable r : unsigned(7 downto 0);
    begin
        r := unsigned(a(9 downto 2));
        if a(12) = '1' then
            r := (others => '0');
        elsif a(11 downto 10) /= "00" then
            r := (others => '1');
        end if;
        return r;
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16 is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_r8  is array (0 to 511)  of std_logic_vector(7 downto 0);
    type t_r8k is array (0 to 1023) of std_logic_vector(7 downto 0);
    type t_r9  is array (0 to 511)  of std_logic_vector(15 downto 0);
    type t_r6  is array (0 to 4095) of std_logic_vector(5 downto 0);
    constant C_PMA : natural := 9;                                                       -- the processor's memory: 2 ** C_PMA words
    type t_pm  is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    -- 1015 x 2 ^ (- i / 25.2); the last is nothing
    function f_exp return t_r16 is
        variable r : t_r16 := (others => (others => '0'));
    begin
        for i in 0 to 254 loop
            r(i) := std_logic_vector(to_unsigned(integer(1015.0 * 2.0 ** (-real(i) / 25.2)), 16));
        end loop;
        return r;
    end function;

    -- the weights of three rows as such numbers i: f (1 + f) / 4 and 1/2 + f (1 - f) / 2, half way between a quadratic B-spline and weights that give the
    -- even and the odd rows the same total (in which the turns of the fading would vanish, but thin tails would lose light); rounded so that every three
    -- of them give the same sum
    type t_w is array (0 to 63) of natural;
    constant C_WO : t_w := (
        176, 179, 173, 147, 146, 131, 131, 118, 122, 112, 112, 108, 102, 101,  96,  94,  91,  90,  87,  84,  81,  81,  76,  77,
          75,  73,  70,  68,  67,  64,  63,  61,  61,  59,  58,  56,  55,  54,  52,  51,  50,  48,  46,  46,  45,  44,  43,  41,
          40,  38,  37,  37,  36,  34,  34,  33,  32,  31,  31,  29,  29,  27,  27,  26);
    constant C_WM : t_w := (
         25,  24,  24,  23,  23,  22,  22,  22,  21,  21,  21,  20,  20,  20,  20,  19,  19,  18,  18,  18,  18,  18,  18,  17,
          17,  17,  17,  17,  17,  17,  17,  17,  17,  17,  17,  17,  17,  17,  17,  17,  17,  18,  18,  18,  18,  18,  18,  19,
          19,  20,  20,  20,  20,  21,  21,  21,  22,  22,  22,  23,  23,  24,  24,  25);

    -- 0 .. 255: 30.24 log2 i (255 for i = 0), so a light's logarithm x 1.2; 256 .. 319, 320 .. 383: the weights;
    -- 384 .. 511: 30.24 log2 (16 i + 8), less 256 where it is more
    function f_rom return t_r8 is
        variable r : t_r8 := (others => (others => '1'));
        variable k : integer;
    begin
        for i in 1 to 255 loop
            r(i) := std_logic_vector(to_unsigned(integer(30.24 * log2(real(i))), 8));
        end loop;
        for i in 0 to 63 loop
            r(256 + i) := std_logic_vector(to_unsigned(C_WO(i), 8));
            r(320 + i) := std_logic_vector(to_unsigned(C_WM(i), 8));
        end loop;
        for i in 0 to 127 loop
            k := integer(30.24 * log2(real(16 * i + 8)));
            if k > 255 then k := k - 256; end if;
            r(384 + i) := std_logic_vector(to_unsigned(k, 8));
        end loop;
        return r;
    end function;

    signal r_in : t_r16 := (others => (others => '0'));                    -- the live picture: light, colour
    signal r_sy : t_r16 := (others => (others => '1'));                    -- syncs; how much a pixel is a light itself
    signal r_gh : t_r16 := (others => (others => '0'));                    -- the ghost: light, colour
    signal r_lm : t_r8k := (others => (others => '0'));                    -- the line above: light,
    signal r_lu, r_lw : t_r8 := (others => (others => '0'));               -- Cb, Cr
    signal r_lh : t_r8 := (others => (others => '0'));                     -- the softer light
    signal r_mx : t_r8  := (others => (others => '0'));                    -- the largest light of each cell, eight rows
    signal r_rb : t_r8  := (others => (others => '0'));                    -- red and blue by turns
    signal r_gr : t_r16 := (others => (others => '0'));                    -- green; the brightness of the place
    signal r_tg : t_r8  := (others => (others => '0'));                    -- tone curves: green,
    signal r_tr : t_r16 := (others => (others => '0'));                    -- blue, red
    signal r_ug : t_r16 := (others => (others => '1'));                    -- 255 less the tail's green (all ones: no tail)
    signal r_ur : t_r8  := (others => (others => '1'));                    -- the same for red, blue
    signal r_ex : t_r16 := f_exp;
    signal r_ro : t_r8  := f_rom;
    signal r_ch : t_r6  := (others => (others => '1'));                    -- the store: 68 rows of 60 cells, 63 = no charge
    signal r_pl : t_r9  := (others => "1111111111000000");                 -- the plan: lights, movement, mean light

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536;  mulq m: a = a x m / 32768 (a >= 0);  shr n;  jmp, jn (a < 0), jp (a >= 0);
    --   <name an input, >name an output;  m[x]: the index register's five bits are or-ed into the address, [b] only bit 0, [c] only bit 1
    --
    --| .in  k 0                 ; K1 .. K6, -, P12, 32 a count
    --| .in  bl 6                ; sign: a line's pixels are on their way out
    --| .in  vb 9                ; sign: the store's last rows are being written
    --| .in  sw 10               ; bit 0: S8; and 2560 with S7
    --| .in  vc 11               ; 0: 1080 lines, 1: 720, 2, 3: the 4 : 3 sizes
    --| .in  ft 12               ; sixtieths of a second in a field: 1 or 2
    --| .in  min 13              ; the picture's darkest cell x 128
    --| .in  cnt 14              ; four times how many cells are brighter than hi
    --| .in  pit 15              ; the units from line to line x 512
    --| .out x 8 4
    --| .out fc 8 3
    --| .out nc 8 2
    --| .out kcu 8 1
    --| .out kcv 8 0
    --| .out dr 7 4
    --| .out dd 7 3
    --| .out l 7 2
    --| .out y0 7 1
    --| .out lr 7 0
    --| .out lc 6 4
    --| .out dl 6 3
    --| .out dt 6 2
    --| .out hi 6 1
    --| .out ta 6 0
    --| .out gq 5 4
    --| .out sl 5 1
    --| .out t0 5 3
    --| .out t1 5 2
    --|
    --| start:  ld   fc                  ; time in sixtieths of a second
    --|         add  <ft
    --|         st   fc
    --|         st   >fc
    --|
    --| ; knobs: a held one (h) follows once it is 4 or more counts away; what is used (e) glides after it
    --|         ld   c7
    --| hold:   st   xv
    --|         st   >x
    --|         ld   <k[x]
    --|         sub  h[x]
    --|         sub  c128
    --|         jp   ho1
    --|         add  c256
    --|         jp   ho2
    --| ho1:    ld   <k[x]
    --|         st   h[x]
    --| ho2:    ld   h[x]
    --|         sub  e[x]
    --|         shr  3
    --|         add  e[x]
    --|         st   e[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   hold
    --|
    --| ; K1: tz = 0 three tubes, 1 black and white, 2 colour wheel; colour's factors with K6 in them
    --|         ld   h
    --|         mul  c6
    --|         st   tz
    --|         st   >x
    --|         ld   e+5
    --|         st   >nc
    --|         mulq ku[x]
    --|         add  kz[x]
    --|         st   >kcu
    --|         ld   e+5
    --|         mulq kv[x]
    --|         st   >kcv
    --| ; K5: where its three exponents stand
    --|         ld   h+4
    --|         shr  13
    --|         st   >x
    --|         ld   ws[x]
    --|         st   wx
    --|
    --| ; the slider P: gp = 8 P, at most 1 (the tails' brightness); u = 1.87 P, at most .90 (the tone curve's bend)
    --|         ld   c7fff
    --|         st   gp
    --|         ld   e+7
    --|         sub  c4095
    --|         jp   g1
    --|         ld   e+7
    --|         add  e+7
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   gp
    --| g1:     ld   e+7
    --|         mulq c77p
    --|         add  e+7
    --|         st   u
    --|         sub  c91p
    --|         jn   g2
    --|         ld   c91p
    --|         st   u
    --| ; what a tail loses in a cell at its head (1/64 steps) and the charge every 1/30 s (1/256 steps): straight lines over four quarters of P
    --| g2:     ld   e+7
    --|         shr  13
    --|         st   >x
    --|         ld   e+7
    --|         mulq lb[x]
    --|         add  la[x]
    --|         st   >dl
    --|         ld   e+7
    --|         mulq db[x]
    --|         add  da[x]
    --|         st   >dt
    --| ; how far the tubes are off: t = 512 (18 K3 + 4 P + 26 P^3); at the border, in 2 pixels; and how fast that shrinks toward the middle
    --|         ld   e+2
    --|         mulq c9216
    --|         st   t
    --|         ld   e+7
    --|         mulq c2048
    --|         add  t
    --|         st   t
    --|         ld   e+7
    --|         mulq e+7
    --|         mulq e+7
    --|         mulq c13312
    --|         add  t
    --|         st   t
    --|         ld   <vc
    --|         st   >x
    --|         ld   t
    --|         mulq kd[x]
    --|         st   >dr
    --|         ld   t
    --|         mulq ke[x]
    --|         st   >dd
    --|
    --| ; the own scene's four lights: 256 a cell, across (odd) 29.5 (4 : 3: 22) + 19.8 p (1 - |p|) 4, down (even) 15.49 + 8.78 of the same
    --|         ld   cxc[x]
    --|         st   ce+1
    --|         ld   c7
    --| li:     st   xv
    --|         st   >x
    --|         ld   pa[x]
    --|         add  ps[x]
    --|         st   pa[x]
    --|         ld   pa[x]
    --|         jn   l2
    --|         ld   c7fff
    --|         sub  pa[x]
    --|         jmp  l3
    --| l2:     sub  cmin
    --| l3:     mulq pa[x]
    --|         st   t
    --|         ld   ka[b]
    --|         mulq t
    --|         add  ce[b]
    --|         st   >l
    --|         ld   xv
    --|         sub  one
    --|         jp   li
    --|
    --| ; what counts as light. lo = the darkest cell, hi = a level that about 72 cells are above; both glide. rg = hi - lo, at least a fifth
    --| vw:     ld   <vb
    --|         jn   vw
    --|         ld   <min
    --|         sub  lo
    --|         shr  5
    --|         add  lo
    --|         st   lo
    --|         ld   <cnt
    --|         sub  c288
    --|         st   t
    --|         sub  c64
    --|         jp   v1
    --|         add  c128
    --|         jp   v2
    --| v1:     ld   hi
    --|         add  t
    --|         st   hi
    --| v2:     ld   hi
    --|         sub  lo
    --|         st   rg
    --|         sub  c5606
    --|         jp   v3
    --|         ld   c5606
    --|         st   rg
    --|         add  lo
    --|         st   hi
    --| v3:     ld   hi
    --|         shr  7
    --|         st   >hi
    --| ; full light is rh above the threshold yq: rh = rg (.1 + .61 K4), yq = lo + 1.05 rg - rh
    --|         ld   e+3
    --|         mulq c19988
    --|         add  c3277
    --|         st   t
    --|         ld   rg
    --|         mulq t
    --|         st   rh
    --|         ld   rg
    --|         mulq c1638
    --|         add  rg
    --|         sub  rh
    --|         add  lo
    --|         st   yq
    --|         shr  7
    --|         st   >y0
    --| ; how much a word of 4 pixels lifts a cell's light, sixteenths: all of rh in four fifths of the cell's words, for a row can be a line short
    --|         ld   <vc
    --|         st   >x
    --|         ld   <pit
    --|         mulq rh
    --|         mulq kw[x]
    --|         st   >sl
    --| ; lq = 30.24 log2 rh; kq = what a light by itself weighs against its black ring, (485 + 101 K2) / rh
    --|         ld   c13547
    --|         st   n
    --|         ld   e+1
    --|         mulq c101
    --|         add  c485
    --|         st   kq
    --|         ld   rh
    --| n1:     st   t
    --|         sub  c16384
    --|         jp   n2
    --|         ld   n
    --|         sub  c1935
    --|         st   n
    --|         ld   kq
    --|         add  kq
    --|         st   kq
    --|         ld   t
    --|         add  t
    --|         jmp  n1
    --| n2:     st   t                   ; (less a half)
    --|         ld   c7fff
    --|         sub  t
    --|         mulq kq
    --|         st   >gq
    --|         ld   t
    --|         mulq cm2683
    --|         add  c5213
    --|         st   v
    --|         ld   t
    --|         mulq v
    --|         add  n
    --|         shr  6
    --|         st   lq
    --|         add  c3
    --|         st   >lr
    --| ; the same for the black rings, with their strength in it: lq + 66 + 33 u + 22 u^2, u = 1 - K2, which spreads what one can see of them over the
    --| ; knob; below 13 % of K2 1500 (.13 - K2) more, so there are none at 0
    --|         ld   c7fff
    --|         sub  e+1
    --|         st   t
    --|         mulq c22
    --|         add  c33
    --|         mulq t
    --|         add  c66
    --|         add  lq
    --|         st   t
    --|         ld   c4260
    --|         sub  e+1
    --|         jp   n3
    --|         ld   zero
    --| n3:     mulq c1500
    --|         add  t
    --|         sub  c511
    --|         jn   n4
    --|         ld   zero
    --| n4:     add  c511
    --|         st   >lc
    --|         ld   <sw
    --|         st   >x
    --|         ld   lt[b]
    --|         st   lw
    --|
    --| ; the tables, one word a line, written when the line's pixels are through: bk = 0 the tone curve, 1 .. 3 the tubes' red, green, blue
    --| lp:     ld   bk
    --|         sub  one
    --|         jp   tu
    --| ; z = 1.04 x - .02 (x = the light, 0 .. 1), z^2 (3 - 2 z), then a (1 - u (1 - a)), S8;
    --| ; with S7 x is a fifteenth more, for the picture is only 3/4 there
    --|         ld   <sw
    --|         add  c7117
    --|         st   t
    --|         ld   ix
    --|         mulq t
    --|         add  ix
    --|         sub  c967
    --|         jp   t1
    --|         ld   zero
    --| t1:     st   z
    --|         sub  c7fff
    --|         jn   t2
    --|         ld   c7fff
    --|         st   z
    --| t2:     ld   c7fff
    --|         sub  z
    --|         st   t
    --|         ld   z
    --|         mulq z
    --|         st   v
    --|         mulq t
    --|         st   t
    --|         add  t
    --|         add  v
    --|         st   z
    --|         ld   c7fff
    --|         sub  z
    --|         mulq z
    --|         mulq u
    --|         st   t
    --|         ld   z
    --|         sub  t
    --|         mulq lw
    --|         shr  7
    --|         st   v
    --| ; wait for a line, wait for its end
    --| wr:     ld   <bl
    --|         jp   wr
    --| w2:     ld   <bl
    --|         jn   w2
    --|         ld   bk
    --|         st   >x
    --|         ld   ix
    --|         shr  7
    --|         add  bt[x]
    --|         st   >ta
    --|         ld   v
    --|         st   >t0
    --|         st   >t1
    --|         ld   ix
    --|         sub  c128
    --|         st   ix
    --|         jp   lp
    --|         ld   c7f80
    --|         st   ix
    --|         ld   bk
    --|         sub  one
    --|         st   bk
    --|         jp   lp
    --|         ld   c3
    --|         st   bk
    --|         jmp  lp
    --| ; z = (s - .035) / .965, z ^ w = z ^ p (1 - f + f z)
    --| tu:     ld   ix
    --|         mulq c1311
    --|         add  ix
    --|         sub  c1188
    --|         jp   u2
    --|         ld   zero
    --| u2:     st   z
    --|         ld   wx
    --|         add  bk
    --|         st   >x
    --|         ld   wp[x]
    --|         st   n
    --|         ld   c7fff
    --|         sub  wf[x]
    --|         st   t
    --|         ld   z
    --|         mulq wf[x]
    --|         add  t
    --| tl:     mulq z
    --|         st   t
    --|         ld   n
    --|         sub  one
    --|         st   n
    --|         jn   t6
    --|         ld   t
    --|         jmp  tl
    --| t6:     ld   t
    --|         mulq gp
    --|         st   t
    --| ; black and white: z ^ 1.5, a little blue, and 12 % of the tube's colour
    --|         ld   tz
    --|         sub  one
    --|         jn   t7
    --|         sub  one
    --|         jp   t7
    --|         ld   bk
    --|         st   >x
    --|         ld   z
    --|         mulq c55
    --|         add  c45b
    --|         mulq z
    --|         mulq gp
    --|         mulq kt[x]
    --|         st   v
    --|         ld   t
    --|         mulq c12
    --|         add  v
    --|         st   t
    --| t7:     ld   c7fff
    --|         sub  t
    --|         shr  7
    --|         st   v
    --|         jmp  wr
    --| .data
    --| .org 342
    --| one:    1
    --| c6:     6
    --| c7:     7
    --| c64:    64
    --| c66:    66
    --| c33:    33
    --| c22:    22
    --| c128:   128
    --| c256:   256
    --| c288:   288
    --| c511:   511
    --| c967:   742
    --| c101:   101
    --| c485:   485
    --| c1188:  1188
    --| c1311:  1311
    --| c1500:  1500
    --| c1935:  1935
    --| c1638:  1638
    --| c2048:  2048
    --| cm2683: -2683
    --| c3277:  3277
    --| c4260:  4260
    --| c4095:  4095
    --| c5213:  5213
    --| c7117:  7027
    --| c5606:  5606
    --| c9216:  9216
    --| c13547: 13547
    --| c13312: 13312
    --| c16384: 16384
    --| c19988: 19988
    --| c91p:   29359
    --| c77p:   28551
    --| c45b:   14745
    --| c55:    18022
    --| c12:    3932
    --| c7f80:  32640
    --| cmin:   -32768
    --| ix:     32640
    --| bk:     3
    --| lw:     0
    --| kq:     0
    --| lq:     0
    --| .align 2
    --| lt:
    --| c7fff:  32767, 9830
    --| ka:     8990, 20275
    --| ce:     3965, 7552
    --| .align 4
    --| ku:     120, 0, 120
    --| zero:   0
    --| kv:     95, 0, 95
    --| c3:     3
    --| kz:     0, 128, 256
    --| fc:     0
    --| ws:     0, 2, -1, 5
    --| kd:     48, 32, 20, 20
    --| ke:     31, 20, 15, 15
    --| cxc:    7552, 7552, 5632, 5632
    --| kw:     10240, 15360, 20480, 20480
    --| bt:     0, 1536, 1024, 1792
    --| kt:     0, 27394, 28836, 31143
    --| la:     800, 274, 126, 72
    --| lb:     -2520, -416, -120, -48
    --| da:     1280, 430, 180, 116
    --| db:     -4004, -690, -178, -87
    --| .align 8
    --| h:      0, 13094, 9821, 19642, 0, 32736, 0, 22915
    --| e:      0, 13094, 9821, 19642, 0, 32736, 0, 22915
    --| pa:     0, 9000, 21000, -14000, -25000, 5000, 12000, -30000
    --| ps:     71, 53, 47, 83, 61, 97, 89, 67
    --| .align 16
    --| wp:     4, 0, 1, 4, 0, 0, 0, 4, 0
    --| xv:     0
    --| tz:     0
    --| wx:     0
    --| gp:     0
    --| u:      0
    --| t:      0
    --| v:      0
    --| wf:     32767, 6554, 26214, 32767, 32767, 6554, 24576, 32767, 6554
    --| n:      0
    --| z:      0
    --| lo:     2560
    --| hi:     25000
    --| rg:     0
    --| rh:     0
    --| yq:     0
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"0193",  -- 000 start  ld   fc                  ; time in sixtieths of a second
        x"120C",  -- 001        add  <ft
        x"8193",  -- 002        st   fc
        x"8308",  -- 003        st   >fc
        x"0158",  -- 004        ld   c7
        x"81E9",  -- 005 hold   st   xv
        x"8310",  -- 006        st   >x
        x"0E00",  -- 007        ld   <k[x]
        x"3DC0",  -- 008        sub  h[x]
        x"315D",  -- 009        sub  c128
        x"E00D",  -- 010        jp   ho1
        x"115E",  -- 011        add  c256
        x"E00F",  -- 012        jp   ho2
        x"0E00",  -- 013 ho1    ld   <k[x]
        x"8DC0",  -- 014        st   h[x]
        x"0DC0",  -- 015 ho2    ld   h[x]
        x"3DC8",  -- 016        sub  e[x]
        x"5006",  -- 017        shr  3
        x"1DC8",  -- 018        add  e[x]
        x"8DC8",  -- 019        st   e[x]
        x"01E9",  -- 020        ld   xv
        x"3156",  -- 021        sub  one
        x"E005",  -- 022        jp   hold
        x"01C0",  -- 023        ld   h
        x"4157",  -- 024        mul  c6
        x"81EA",  -- 025        st   tz
        x"8310",  -- 026        st   >x
        x"01CD",  -- 027        ld   e+5
        x"8304",  -- 028        st   >nc
        x"6D88",  -- 029        mulq ku[x]
        x"1D90",  -- 030        add  kz[x]
        x"8302",  -- 031        st   >kcu
        x"01CD",  -- 032        ld   e+5
        x"6D8C",  -- 033        mulq kv[x]
        x"8301",  -- 034        st   >kcv
        x"01C4",  -- 035        ld   h+4
        x"501A",  -- 036        shr  13
        x"8310",  -- 037        st   >x
        x"0D94",  -- 038        ld   ws[x]
        x"81EB",  -- 039        st   wx
        x"0182",  -- 040        ld   c7fff
        x"81EC",  -- 041        st   gp
        x"01CF",  -- 042        ld   e+7
        x"316D",  -- 043        sub  c4095
        x"E034",  -- 044        jp   g1
        x"01CF",  -- 045        ld   e+7
        x"11CF",  -- 046        add  e+7
        x"81EE",  -- 047        st   t
        x"11EE",  -- 048        add  t
        x"81EE",  -- 049        st   t
        x"11EE",  -- 050        add  t
        x"81EC",  -- 051        st   gp
        x"01CF",  -- 052 g1     ld   e+7
        x"6177",  -- 053        mulq c77p
        x"11CF",  -- 054        add  e+7
        x"81ED",  -- 055        st   u
        x"3176",  -- 056        sub  c91p
        x"D03C",  -- 057        jn   g2
        x"0176",  -- 058        ld   c91p
        x"81ED",  -- 059        st   u
        x"01CF",  -- 060 g2     ld   e+7
        x"501A",  -- 061        shr  13
        x"8310",  -- 062        st   >x
        x"01CF",  -- 063        ld   e+7
        x"6DB4",  -- 064        mulq lb[x]
        x"1DB0",  -- 065        add  la[x]
        x"8248",  -- 066        st   >dl
        x"01CF",  -- 067        ld   e+7
        x"6DBC",  -- 068        mulq db[x]
        x"1DB8",  -- 069        add  da[x]
        x"8244",  -- 070        st   >dt
        x"01CA",  -- 071        ld   e+2
        x"6171",  -- 072        mulq c9216
        x"81EE",  -- 073        st   t
        x"01CF",  -- 074        ld   e+7
        x"6169",  -- 075        mulq c2048
        x"11EE",  -- 076        add  t
        x"81EE",  -- 077        st   t
        x"01CF",  -- 078        ld   e+7
        x"61CF",  -- 079        mulq e+7
        x"61CF",  -- 080        mulq e+7
        x"6173",  -- 081        mulq c13312
        x"11EE",  -- 082        add  t
        x"81EE",  -- 083        st   t
        x"020B",  -- 084        ld   <vc
        x"8310",  -- 085        st   >x
        x"01EE",  -- 086        ld   t
        x"6D98",  -- 087        mulq kd[x]
        x"8290",  -- 088        st   >dr
        x"01EE",  -- 089        ld   t
        x"6D9C",  -- 090        mulq ke[x]
        x"8288",  -- 091        st   >dd
        x"0DA0",  -- 092        ld   cxc[x]
        x"8187",  -- 093        st   ce+1
        x"0158",  -- 094        ld   c7
        x"81E9",  -- 095 li     st   xv
        x"8310",  -- 096        st   >x
        x"0DD0",  -- 097        ld   pa[x]
        x"1DD8",  -- 098        add  ps[x]
        x"8DD0",  -- 099        st   pa[x]
        x"0DD0",  -- 100        ld   pa[x]
        x"D069",  -- 101        jn   l2
        x"0182",  -- 102        ld   c7fff
        x"3DD0",  -- 103        sub  pa[x]
        x"C06A",  -- 104        jmp  l3
        x"317C",  -- 105 l2     sub  cmin
        x"6DD0",  -- 106 l3     mulq pa[x]
        x"81EE",  -- 107        st   t
        x"0584",  -- 108        ld   ka[b]
        x"61EE",  -- 109        mulq t
        x"1586",  -- 110        add  ce[b]
        x"8284",  -- 111        st   >l
        x"01E9",  -- 112        ld   xv
        x"3156",  -- 113        sub  one
        x"E05F",  -- 114        jp   li
        x"0209",  -- 115 vw     ld   <vb
        x"D073",  -- 116        jn   vw
        x"020D",  -- 117        ld   <min
        x"31FB",  -- 118        sub  lo
        x"500A",  -- 119        shr  5
        x"11FB",  -- 120        add  lo
        x"81FB",  -- 121        st   lo
        x"020E",  -- 122        ld   <cnt
        x"315F",  -- 123        sub  c288
        x"81EE",  -- 124        st   t
        x"3159",  -- 125        sub  c64
        x"E081",  -- 126        jp   v1
        x"115D",  -- 127        add  c128
        x"E084",  -- 128        jp   v2
        x"01FC",  -- 129 v1     ld   hi
        x"11EE",  -- 130        add  t
        x"81FC",  -- 131        st   hi
        x"01FC",  -- 132 v2     ld   hi
        x"31FB",  -- 133        sub  lo
        x"81FD",  -- 134        st   rg
        x"3170",  -- 135        sub  c5606
        x"E08D",  -- 136        jp   v3
        x"0170",  -- 137        ld   c5606
        x"81FD",  -- 138        st   rg
        x"11FB",  -- 139        add  lo
        x"81FC",  -- 140        st   hi
        x"01FC",  -- 141 v3     ld   hi
        x"500E",  -- 142        shr  7
        x"8242",  -- 143        st   >hi
        x"01CB",  -- 144        ld   e+3
        x"6175",  -- 145        mulq c19988
        x"116B",  -- 146        add  c3277
        x"81EE",  -- 147        st   t
        x"01FD",  -- 148        ld   rg
        x"61EE",  -- 149        mulq t
        x"81FE",  -- 150        st   rh
        x"01FD",  -- 151        ld   rg
        x"6168",  -- 152        mulq c1638
        x"11FD",  -- 153        add  rg
        x"31FE",  -- 154        sub  rh
        x"11FB",  -- 155        add  lo
        x"81FF",  -- 156        st   yq
        x"500E",  -- 157        shr  7
        x"8282",  -- 158        st   >y0
        x"020B",  -- 159        ld   <vc
        x"8310",  -- 160        st   >x
        x"020F",  -- 161        ld   <pit
        x"61FE",  -- 162        mulq rh
        x"6DA4",  -- 163        mulq kw[x]
        x"8222",  -- 164        st   >sl
        x"0172",  -- 165        ld   c13547
        x"81F9",  -- 166        st   n
        x"01C9",  -- 167        ld   e+1
        x"6162",  -- 168        mulq c101
        x"1163",  -- 169        add  c485
        x"8180",  -- 170        st   kq
        x"01FE",  -- 171        ld   rh
        x"81EE",  -- 172 n1     st   t
        x"3174",  -- 173        sub  c16384
        x"E0B8",  -- 174        jp   n2
        x"01F9",  -- 175        ld   n
        x"3167",  -- 176        sub  c1935
        x"81F9",  -- 177        st   n
        x"0180",  -- 178        ld   kq
        x"1180",  -- 179        add  kq
        x"8180",  -- 180        st   kq
        x"01EE",  -- 181        ld   t
        x"11EE",  -- 182        add  t
        x"C0AC",  -- 183        jmp  n1
        x"81EE",  -- 184 n2     st   t                   ; (less a half)
        x"0182",  -- 185        ld   c7fff
        x"31EE",  -- 186        sub  t
        x"6180",  -- 187        mulq kq
        x"8230",  -- 188        st   >gq
        x"01EE",  -- 189        ld   t
        x"616A",  -- 190        mulq cm2683
        x"116E",  -- 191        add  c5213
        x"81EF",  -- 192        st   v
        x"01EE",  -- 193        ld   t
        x"61EF",  -- 194        mulq v
        x"11F9",  -- 195        add  n
        x"500C",  -- 196        shr  6
        x"8181",  -- 197        st   lq
        x"118F",  -- 198        add  c3
        x"8281",  -- 199        st   >lr
        x"0182",  -- 200        ld   c7fff
        x"31C9",  -- 201        sub  e+1
        x"81EE",  -- 202        st   t
        x"615C",  -- 203        mulq c22
        x"115B",  -- 204        add  c33
        x"61EE",  -- 205        mulq t
        x"115A",  -- 206        add  c66
        x"1181",  -- 207        add  lq
        x"81EE",  -- 208        st   t
        x"016C",  -- 209        ld   c4260
        x"31C9",  -- 210        sub  e+1
        x"E0D5",  -- 211        jp   n3
        x"018B",  -- 212        ld   zero
        x"6166",  -- 213 n3     mulq c1500
        x"11EE",  -- 214        add  t
        x"3160",  -- 215        sub  c511
        x"D0DA",  -- 216        jn   n4
        x"018B",  -- 217        ld   zero
        x"1160",  -- 218 n4     add  c511
        x"8250",  -- 219        st   >lc
        x"020A",  -- 220        ld   <sw
        x"8310",  -- 221        st   >x
        x"0582",  -- 222        ld   lt[b]
        x"817F",  -- 223        st   lw
        x"017E",  -- 224 lp     ld   bk
        x"3156",  -- 225        sub  one
        x"E120",  -- 226        jp   tu
        x"020A",  -- 227        ld   <sw
        x"116F",  -- 228        add  c7117
        x"81EE",  -- 229        st   t
        x"017D",  -- 230        ld   ix
        x"61EE",  -- 231        mulq t
        x"117D",  -- 232        add  ix
        x"3161",  -- 233        sub  c967
        x"E0EC",  -- 234        jp   t1
        x"018B",  -- 235        ld   zero
        x"81FA",  -- 236 t1     st   z
        x"3182",  -- 237        sub  c7fff
        x"D0F1",  -- 238        jn   t2
        x"0182",  -- 239        ld   c7fff
        x"81FA",  -- 240        st   z
        x"0182",  -- 241 t2     ld   c7fff
        x"31FA",  -- 242        sub  z
        x"81EE",  -- 243        st   t
        x"01FA",  -- 244        ld   z
        x"61FA",  -- 245        mulq z
        x"81EF",  -- 246        st   v
        x"61EE",  -- 247        mulq t
        x"81EE",  -- 248        st   t
        x"11EE",  -- 249        add  t
        x"11EF",  -- 250        add  v
        x"81FA",  -- 251        st   z
        x"0182",  -- 252        ld   c7fff
        x"31FA",  -- 253        sub  z
        x"61FA",  -- 254        mulq z
        x"61ED",  -- 255        mulq u
        x"81EE",  -- 256        st   t
        x"01FA",  -- 257        ld   z
        x"31EE",  -- 258        sub  t
        x"617F",  -- 259        mulq lw
        x"500E",  -- 260        shr  7
        x"81EF",  -- 261        st   v
        x"0206",  -- 262 wr     ld   <bl
        x"E106",  -- 263        jp   wr
        x"0206",  -- 264 w2     ld   <bl
        x"D108",  -- 265        jn   w2
        x"017E",  -- 266        ld   bk
        x"8310",  -- 267        st   >x
        x"017D",  -- 268        ld   ix
        x"500E",  -- 269        shr  7
        x"1DA8",  -- 270        add  bt[x]
        x"8241",  -- 271        st   >ta
        x"01EF",  -- 272        ld   v
        x"8228",  -- 273        st   >t0
        x"8224",  -- 274        st   >t1
        x"017D",  -- 275        ld   ix
        x"315D",  -- 276        sub  c128
        x"817D",  -- 277        st   ix
        x"E0E0",  -- 278        jp   lp
        x"017B",  -- 279        ld   c7f80
        x"817D",  -- 280        st   ix
        x"017E",  -- 281        ld   bk
        x"3156",  -- 282        sub  one
        x"817E",  -- 283        st   bk
        x"E0E0",  -- 284        jp   lp
        x"018F",  -- 285        ld   c3
        x"817E",  -- 286        st   bk
        x"C0E0",  -- 287        jmp  lp
        x"017D",  -- 288 tu     ld   ix
        x"6165",  -- 289        mulq c1311
        x"117D",  -- 290        add  ix
        x"3164",  -- 291        sub  c1188
        x"E126",  -- 292        jp   u2
        x"018B",  -- 293        ld   zero
        x"81FA",  -- 294 u2     st   z
        x"01EB",  -- 295        ld   wx
        x"117E",  -- 296        add  bk
        x"8310",  -- 297        st   >x
        x"0DE0",  -- 298        ld   wp[x]
        x"81F9",  -- 299        st   n
        x"0182",  -- 300        ld   c7fff
        x"3DF0",  -- 301        sub  wf[x]
        x"81EE",  -- 302        st   t
        x"01FA",  -- 303        ld   z
        x"6DF0",  -- 304        mulq wf[x]
        x"11EE",  -- 305        add  t
        x"61FA",  -- 306 tl     mulq z
        x"81EE",  -- 307        st   t
        x"01F9",  -- 308        ld   n
        x"3156",  -- 309        sub  one
        x"81F9",  -- 310        st   n
        x"D13A",  -- 311        jn   t6
        x"01EE",  -- 312        ld   t
        x"C132",  -- 313        jmp  tl
        x"01EE",  -- 314 t6     ld   t
        x"61EC",  -- 315        mulq gp
        x"81EE",  -- 316        st   t
        x"01EA",  -- 317        ld   tz
        x"3156",  -- 318        sub  one
        x"D14F",  -- 319        jn   t7
        x"3156",  -- 320        sub  one
        x"E14F",  -- 321        jp   t7
        x"017E",  -- 322        ld   bk
        x"8310",  -- 323        st   >x
        x"01FA",  -- 324        ld   z
        x"6179",  -- 325        mulq c55
        x"1178",  -- 326        add  c45b
        x"61FA",  -- 327        mulq z
        x"61EC",  -- 328        mulq gp
        x"6DAC",  -- 329        mulq kt[x]
        x"81EF",  -- 330        st   v
        x"01EE",  -- 331        ld   t
        x"617A",  -- 332        mulq c12
        x"11EF",  -- 333        add  v
        x"81EE",  -- 334        st   t
        x"0182",  -- 335 t7     ld   c7fff
        x"31EE",  -- 336        sub  t
        x"500E",  -- 337        shr  7
        x"81EF",  -- 338        st   v
        x"C106",  -- 339        jmp  wr
        x"0000",  -- 340
        x"0000",  -- 341
        x"0001",  -- 342 one    1
        x"0006",  -- 343 c6     6
        x"0007",  -- 344 c7     7
        x"0040",  -- 345 c64    64
        x"0042",  -- 346 c66    66
        x"0021",  -- 347 c33    33
        x"0016",  -- 348 c22    22
        x"0080",  -- 349 c128   128
        x"0100",  -- 350 c256   256
        x"0120",  -- 351 c288   288
        x"01FF",  -- 352 c511   511
        x"02E6",  -- 353 c967   742
        x"0065",  -- 354 c101   101
        x"01E5",  -- 355 c485   485
        x"04A4",  -- 356 c1188  1188
        x"051F",  -- 357 c1311  1311
        x"05DC",  -- 358 c1500  1500
        x"078F",  -- 359 c1935  1935
        x"0666",  -- 360 c1638  1638
        x"0800",  -- 361 c2048  2048
        x"F585",  -- 362 cm2683 -2683
        x"0CCD",  -- 363 c3277  3277
        x"10A4",  -- 364 c4260  4260
        x"0FFF",  -- 365 c4095  4095
        x"145D",  -- 366 c5213  5213
        x"1B73",  -- 367 c7117  7027
        x"15E6",  -- 368 c5606  5606
        x"2400",  -- 369 c9216  9216
        x"34EB",  -- 370 c13547 13547
        x"3400",  -- 371 c13312 13312
        x"4000",  -- 372 c16384 16384
        x"4E14",  -- 373 c19988 19988
        x"72AF",  -- 374 c91p   29359
        x"6F87",  -- 375 c77p   28551
        x"3999",  -- 376 c45b   14745
        x"4666",  -- 377 c55    18022
        x"0F5C",  -- 378 c12    3932
        x"7F80",  -- 379 c7f80  32640
        x"8000",  -- 380 cmin   -32768
        x"7F80",  -- 381 ix     32640
        x"0003",  -- 382 bk     3
        x"0000",  -- 383 lw     0
        x"0000",  -- 384 kq     0
        x"0000",  -- 385 lq     0
        x"7FFF",  -- 386 lt,c7fff 32767, 9830
        x"2666",  -- 387        32767, 9830
        x"231E",  -- 388 ka     8990, 20275
        x"4F33",  -- 389        8990, 20275
        x"0F7D",  -- 390 ce     3965, 7552
        x"1D80",  -- 391        3965, 7552
        x"0078",  -- 392 ku     120, 0, 120
        x"0000",  -- 393        120, 0, 120
        x"0078",  -- 394        120, 0, 120
        x"0000",  -- 395 zero   0
        x"005F",  -- 396 kv     95, 0, 95
        x"0000",  -- 397        95, 0, 95
        x"005F",  -- 398        95, 0, 95
        x"0003",  -- 399 c3     3
        x"0000",  -- 400 kz     0, 128, 256
        x"0080",  -- 401        0, 128, 256
        x"0100",  -- 402        0, 128, 256
        x"0000",  -- 403 fc     0
        x"0000",  -- 404 ws     0, 2, -1, 5
        x"0002",  -- 405        0, 2, -1, 5
        x"FFFF",  -- 406        0, 2, -1, 5
        x"0005",  -- 407        0, 2, -1, 5
        x"0030",  -- 408 kd     48, 32, 20, 20
        x"0020",  -- 409        48, 32, 20, 20
        x"0014",  -- 410        48, 32, 20, 20
        x"0014",  -- 411        48, 32, 20, 20
        x"001F",  -- 412 ke     31, 20, 15, 15
        x"0014",  -- 413        31, 20, 15, 15
        x"000F",  -- 414        31, 20, 15, 15
        x"000F",  -- 415        31, 20, 15, 15
        x"1D80",  -- 416 cxc    7552, 7552, 5632, 5632
        x"1D80",  -- 417        7552, 7552, 5632, 5632
        x"1600",  -- 418        7552, 7552, 5632, 5632
        x"1600",  -- 419        7552, 7552, 5632, 5632
        x"2800",  -- 420 kw     10240, 15360, 20480, 20480
        x"3C00",  -- 421        10240, 15360, 20480, 20480
        x"5000",  -- 422        10240, 15360, 20480, 20480
        x"5000",  -- 423        10240, 15360, 20480, 20480
        x"0000",  -- 424 bt     0, 1536, 1024, 1792
        x"0600",  -- 425        0, 1536, 1024, 1792
        x"0400",  -- 426        0, 1536, 1024, 1792
        x"0700",  -- 427        0, 1536, 1024, 1792
        x"0000",  -- 428 kt     0, 27394, 28836, 31143
        x"6B02",  -- 429        0, 27394, 28836, 31143
        x"70A4",  -- 430        0, 27394, 28836, 31143
        x"79A7",  -- 431        0, 27394, 28836, 31143
        x"0320",  -- 432 la     800, 274, 126, 72
        x"0112",  -- 433        800, 274, 126, 72
        x"007E",  -- 434        800, 274, 126, 72
        x"0048",  -- 435        800, 274, 126, 72
        x"F628",  -- 436 lb     -2520, -416, -120, -48
        x"FE60",  -- 437        -2520, -416, -120, -48
        x"FF88",  -- 438        -2520, -416, -120, -48
        x"FFD0",  -- 439        -2520, -416, -120, -48
        x"0500",  -- 440 da     1280, 430, 180, 116
        x"01AE",  -- 441        1280, 430, 180, 116
        x"00B4",  -- 442        1280, 430, 180, 116
        x"0074",  -- 443        1280, 430, 180, 116
        x"F05C",  -- 444 db     -4004, -690, -178, -87
        x"FD4E",  -- 445        -4004, -690, -178, -87
        x"FF4E",  -- 446        -4004, -690, -178, -87
        x"FFA9",  -- 447        -4004, -690, -178, -87
        x"0000",  -- 448 h      0, 13094, 9821, 19642, 0, 32736, 0, 22915
        x"3326",  -- 449        0, 13094, 9821, 19642, 0, 32736, 0, 22915
        x"265D",  -- 450        0, 13094, 9821, 19642, 0, 32736, 0, 22915
        x"4CBA",  -- 451        0, 13094, 9821, 19642, 0, 32736, 0, 22915
        x"0000",  -- 452        0, 13094, 9821, 19642, 0, 32736, 0, 22915
        x"7FE0",  -- 453        0, 13094, 9821, 19642, 0, 32736, 0, 22915
        x"0000",  -- 454        0, 13094, 9821, 19642, 0, 32736, 0, 22915
        x"5983",  -- 455        0, 13094, 9821, 19642, 0, 32736, 0, 22915
        x"0000",  -- 456 e      0, 13094, 9821, 19642, 0, 32736, 0, 22915
        x"3326",  -- 457        0, 13094, 9821, 19642, 0, 32736, 0, 22915
        x"265D",  -- 458        0, 13094, 9821, 19642, 0, 32736, 0, 22915
        x"4CBA",  -- 459        0, 13094, 9821, 19642, 0, 32736, 0, 22915
        x"0000",  -- 460        0, 13094, 9821, 19642, 0, 32736, 0, 22915
        x"7FE0",  -- 461        0, 13094, 9821, 19642, 0, 32736, 0, 22915
        x"0000",  -- 462        0, 13094, 9821, 19642, 0, 32736, 0, 22915
        x"5983",  -- 463        0, 13094, 9821, 19642, 0, 32736, 0, 22915
        x"0000",  -- 464 pa     0, 9000, 21000, -14000, -25000, 5000, 12000, -30000
        x"2328",  -- 465        0, 9000, 21000, -14000, -25000, 5000, 12000, -30000
        x"5208",  -- 466        0, 9000, 21000, -14000, -25000, 5000, 12000, -30000
        x"C950",  -- 467        0, 9000, 21000, -14000, -25000, 5000, 12000, -30000
        x"9E58",  -- 468        0, 9000, 21000, -14000, -25000, 5000, 12000, -30000
        x"1388",  -- 469        0, 9000, 21000, -14000, -25000, 5000, 12000, -30000
        x"2EE0",  -- 470        0, 9000, 21000, -14000, -25000, 5000, 12000, -30000
        x"8AD0",  -- 471        0, 9000, 21000, -14000, -25000, 5000, 12000, -30000
        x"0047",  -- 472 ps     71, 53, 47, 83, 61, 97, 89, 67
        x"0035",  -- 473        71, 53, 47, 83, 61, 97, 89, 67
        x"002F",  -- 474        71, 53, 47, 83, 61, 97, 89, 67
        x"0053",  -- 475        71, 53, 47, 83, 61, 97, 89, 67
        x"003D",  -- 476        71, 53, 47, 83, 61, 97, 89, 67
        x"0061",  -- 477        71, 53, 47, 83, 61, 97, 89, 67
        x"0059",  -- 478        71, 53, 47, 83, 61, 97, 89, 67
        x"0043",  -- 479        71, 53, 47, 83, 61, 97, 89, 67
        x"0004",  -- 480 wp     4, 0, 1, 4, 0, 0, 0, 4, 0
        x"0000",  -- 481        4, 0, 1, 4, 0, 0, 0, 4, 0
        x"0001",  -- 482        4, 0, 1, 4, 0, 0, 0, 4, 0
        x"0004",  -- 483        4, 0, 1, 4, 0, 0, 0, 4, 0
        x"0000",  -- 484        4, 0, 1, 4, 0, 0, 0, 4, 0
        x"0000",  -- 485        4, 0, 1, 4, 0, 0, 0, 4, 0
        x"0000",  -- 486        4, 0, 1, 4, 0, 0, 0, 4, 0
        x"0004",  -- 487        4, 0, 1, 4, 0, 0, 0, 4, 0
        x"0000",  -- 488        4, 0, 1, 4, 0, 0, 0, 4, 0
        x"0000",  -- 489 xv     0
        x"0000",  -- 490 tz     0
        x"0000",  -- 491 wx     0
        x"0000",  -- 492 gp     0
        x"0000",  -- 493 u      0
        x"0000",  -- 494 t      0
        x"0000",  -- 495 v      0
        x"7FFF",  -- 496 wf     32767, 6554, 26214, 32767, 32767, 6554, 24576, 32767, 6554
        x"199A",  -- 497        32767, 6554, 26214, 32767, 32767, 6554, 24576, 32767, 6554
        x"6666",  -- 498        32767, 6554, 26214, 32767, 32767, 6554, 24576, 32767, 6554
        x"7FFF",  -- 499        32767, 6554, 26214, 32767, 32767, 6554, 24576, 32767, 6554
        x"7FFF",  -- 500        32767, 6554, 26214, 32767, 32767, 6554, 24576, 32767, 6554
        x"199A",  -- 501        32767, 6554, 26214, 32767, 32767, 6554, 24576, 32767, 6554
        x"6000",  -- 502        32767, 6554, 26214, 32767, 32767, 6554, 24576, 32767, 6554
        x"7FFF",  -- 503        32767, 6554, 26214, 32767, 32767, 6554, 24576, 32767, 6554
        x"199A",  -- 504        32767, 6554, 26214, 32767, 32767, 6554, 24576, 32767, 6554
        x"0000",  -- 505 n      0
        x"0000",  -- 506 z      0
        x"0A00",  -- 507 lo     2560
        x"61A8",  -- 508 hi     25000
        x"0000",  -- 509 rg     0
        x"0000",  -- 510 rh     0
        x"0000"   -- 511 yq     0
        -- >>>
    );
    ---------------------------------------------------------------------------

    signal s_inq, s_ghq, s_grq, s_trq, s_ugq, s_exq, s_plq, s_pmq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_lmq, s_luq, s_lwq, s_lhq, s_mxq, s_rbq, s_tgq, s_urq, s_roq : std_logic_vector(7 downto 0) := (others => '0');
    signal s_chq  : std_logic_vector(5 downto 0) := (others => '1');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_in : signal is true;
    attribute no_rw_check of r_sy : signal is true;
    attribute no_rw_check of r_gh : signal is true;
    attribute no_rw_check of r_lm : signal is true;
    attribute no_rw_check of r_lu : signal is true;
    attribute no_rw_check of r_lw : signal is true;
    attribute no_rw_check of r_lh : signal is true;
    attribute no_rw_check of r_mx : signal is true;
    attribute no_rw_check of r_rb : signal is true;
    attribute no_rw_check of r_gr : signal is true;
    attribute no_rw_check of r_tg : signal is true;
    attribute no_rw_check of r_tr : signal is true;
    attribute no_rw_check of r_ug : signal is true;
    attribute no_rw_check of r_ur : signal is true;
    attribute no_rw_check of r_ch : signal is true;
    attribute no_rw_check of r_pl : signal is true;
    attribute no_rw_check of r_pm : signal is true;

    -- timing class
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";            -- lines a frame: 1080 / 720 / 576 / 480
    signal s_sd, s_hd, s_big : std_logic := '0';                     -- 4 : 3; 720 lines; 1080 lines
    signal s_bp, s_si : std_logic := '0';                            -- 1080p; interlaced SD
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
    signal s_vstep : unsigned(2 downto 0) := "010";                  -- units a pixel, in halves
    signal k_dl   : unsigned(5 downto 0) := to_unsigned(8, 6);       -- units a line, in eighths
    signal k_sl   : unsigned(2 downto 0) := "010";                    -- scan lines: twelfths of one a line
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_lc   : unsigned(5 downto 0) := to_unsigned(59, 6);      -- the last column of cells

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_go   : std_logic;
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    -- input
    signal s1_y, s2_y, s3_y, s4_y, s5_y : unsigned(7 downto 0) := (others => '0');
    signal s1_u, s2_u, s1_v, s2_v, s3_u, s3_v, s4_c, s5_c : std_logic_vector(7 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s_par  : std_logic := '0';                                -- odd pixel at t4
    signal s_av   : std_logic_vector(40 downto 5) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(11 downto 0) := (others => '0');        -- the pixel at t5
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
    signal o_ma, o_mb : unsigned(7 downto 0) := (others => '0');
    signal o_ok   : std_logic := '0';
    signal s4_oy  : unsigned(7 downto 0) := to_unsigned(16, 8);
    signal s4_ou, s4_ov : signed(7 downto 0) := (others => '0');

    -- the picture's way out of its ring, camera strength, ghost
    signal i_g, i_g1 : unsigned(8 downto 0) := (others => '0');      -- the group of four pixels; the one before
    signal i_ph   : unsigned(1 downto 0);
    signal l0_y, l1_y, l2_y : unsigned(7 downto 0) := (others => '0');
    signal l0_c, l1_c : signed(7 downto 0) := (others => '0');
    signal l1_d   : signed(10 downto 0) := (others => '0');
    signal l2_pa  : signed(13 downto 0) := (others => '0');
    signal l2_pb  : signed(14 downto 0) := (others => '0');
    signal l_l    : unsigned(9 downto 0) := (others => '0');
    signal s_ow   : unsigned(9 downto 0) := (others => '0');         -- the program's own scene, black = 0
    signal gh_a, gh_s : unsigned(7 downto 0);
    signal gh_cl  : std_logic := '0';
    signal gh_y   : unsigned(7 downto 0) := (others => '0');
    signal gh_c   : signed(7 downto 0) := (others => '0');
    signal gh_m   : unsigned(11 downto 0) := (others => '0');
    signal gh_n   : signed(9 downto 0) := (others => '0');
    signal l3_l   : unsigned(9 downto 0) := (others => '0');
    signal l3_c, l4_c, l5_c : signed(7 downto 0) := (others => '0');

    -- the soft light
    type t_u8x7 is array (0 to 6) of unsigned(7 downto 0);
    signal a_c    : t_u8x7 := (others => (others => '0'));           -- the line above, a word every two pixels
    signal k_l0   : std_logic := '1';                                -- the first line
    signal b_l1   : unsigned(9 downto 0) := (others => '0');
    signal a_c7   : unsigned(7 downto 0) := (others => '0');
    signal a_s    : unsigned(8 downto 0) := (others => '0');
    signal a_m    : unsigned(9 downto 0) := (others => '0');         -- the line above at stage 27's pixel, four times: at 1080 lines 1 2 1
    signal b_p, b_p1 : unsigned(10 downto 0) := (others => '0');
    signal b_s    : unsigned(11 downto 0) := (others => '0');
    signal b_q    : unsigned(12 downto 0) := (others => '0');
    signal b_m    : unsigned(11 downto 0) := (others => '0');
    signal b_y, b_y1, b_y2 : unsigned(9 downto 0) := (others => '0');
    signal b_aa, b_ab : unsigned(8 downto 0) := (others => '0');
    signal b_d    : signed(10 downto 0) := (others => '0');
    signal b_t    : signed(10 downto 0) := (others => '0');
    signal b_be   : std_logic_vector(2 downto 0) := "000";           -- crispness for t30: sign, quarter, any
    signal b_l    : signed(11 downto 0) := (others => '0');
    signal b_v    : unsigned(9 downto 0) := (others => '0');         -- the soft light, stage 33
    signal s_wh   : unsigned(7 downto 0);

    -- a softer light, a word every four pixels, and what it says about a place being a light itself
    signal h_s    : unsigned(11 downto 0) := (others => '0');
    signal h_d    : signed(12 downto 0) := (others => '0');
    signal h_n, h_o, h_w, h_lq : unsigned(7 downto 0) := (others => '0');
    signal h_a, h_b9, h_u, h_w9 : unsigned(8 downto 0) := (others => '0');
    signal h_sl   : std_logic;
    signal h_p, h_p1, h_t : signed(13 downto 0) := (others => '0');
    signal h_q    : unsigned(7 downto 0) := (others => '0');
    signal s_gq   : unsigned(7 downto 0) := (others => '0');         -- how fast that grows, sixteenths
    signal h_wa   : unsigned(8 downto 0);

    -- the soft colour
    signal d_p    : signed(8 downto 0) := (others => '0');
    signal d_a, d_a1, d_s1, d_s2, d_n : signed(7 downto 0) := (others => '0');
    signal d_d    : signed(9 downto 0) := (others => '0');
    signal d_o    : signed(8 downto 0) := (others => '0');           -- stage 33, Cb in even clocks

    -- red, green, blue
    signal s_kcu, s_kcv, c_kc : unsigned(6 downto 0) := (others => '0');
    signal c_pa   : signed(11 downto 0) := (others => '0');
    signal c_pb   : signed(12 downto 0) := (others => '0');
    signal c_mt   : signed(10 downto 0) := (others => '0');
    signal c_l1, c_l2, c_l3 : unsigned(9 downto 0) := (others => '0');
    signal c_rb   : signed(12 downto 0) := (others => '0');
    signal c_gp, c_gs : signed(10 downto 0) := (others => '0');
    signal c_rq, c_gq : unsigned(7 downto 0) := (others => '0');     -- stage 37

    -- lines, cells of 32 units coming in
    signal k_d    : unsigned(13 downto 0) := (others => '0');        -- the line's middle, eighths of a unit from the top
    signal k_ln   : unsigned(2 downto 0) := "000";
    signal k_le, k_nr : std_logic := '0';                            -- a line has gone through the input side; the first line of a row of cells
    signal h_pn, h_e4, h_e5, h_ev, h_rd, h_ld, h_lt : std_logic := '0';
    signal h_t8   : unsigned(7 downto 0) := (others => '0');           -- the largest word of the cell in this line
    signal h_ac   : unsigned(10 downto 0) := (others => '0');          -- how much h_m may rise for this line, sixteenths
    signal s_hw   : unsigned(7 downto 0) := (others => '1');           -- and for one word
    signal h_cp   : unsigned(8 downto 0) := (others => '0');           -- this line's limit for h_m
    signal h_e    : std_logic_vector(3 downto 1) := "000";
    signal h_c    : unsigned(5 downto 0) := (others => '0');
    signal h_m    : unsigned(7 downto 0) := (others => '0');         -- the largest light in the cell so far

    -- the corners
    signal v_i    : signed(8 downto 0) := to_signed(-240, 9);        -- place across in steps of 4 units, 0 = the middle
    signal v_q    : unsigned(15 downto 0) := to_unsigned(57600, 16);
    signal v_r    : signed(9 downto 0) := (others => '0');
    signal v_t    : unsigned(7 downto 0) := (others => '0');
    signal v_l    : unsigned(6 downto 0) := (others => '0');
    signal v_v    : unsigned(7 downto 0) := (others => '0');         -- brightness here, 176 = 1
    signal s_ry   : signed(8 downto 0) := (others => '0');           -- the same of the place down, less .6
    signal s_vb   : unsigned(7 downto 0) := to_unsigned(176, 8);     -- the line's own brightness (scan lines)
    signal s_vs   : std_logic := '0';                                -- a dark one
    signal k_sp   : unsigned(3 downto 0) := "0000";
    signal v_jp   : unsigned(5 downto 0) := (others => '0');
    signal v_j    : signed(8 downto 0) := to_signed(-240, 9);        -- the place down in steps of 2.25 units, its square
    signal v_jq   : unsigned(15 downto 0) := to_unsigned(57600, 16);

    -- the walk along the cells (see p_wlk)
    signal w_go, w_on, w_fast, w_new, w_st, w_cs, w_end : std_logic := '0';
    signal w_l, w_cl : std_logic := '0';                             -- the cell's last step; the picture's last cell
    signal w_n    : unsigned(3 downto 0) := (others => '0');         -- step of 2 units in the cell
    signal w_c    : unsigned(6 downto 0) := (others => '0');         -- cell, six of them before the line
    signal w_b    : unsigned(4 downto 0) := (others => '0');         -- clocks since the cell began
    signal w_d    : unsigned(5 downto 0) := (others => '0');         -- the store's column to fetch for the surface
    signal w_k    : unsigned(13 downto 0) := (others => '0');        -- the line's place down, as k_d
    signal w_ja, w_jb, w_vb, w_lv : std_logic := '0';               -- jobs of this line: a row of the store, a row of the plan
    signal e_r    : unsigned(6 downto 0) := (others => '0');         -- row of the store read now
    signal e_p    : unsigned(4 downto 0) := (others => '0');         -- row of the plan read now
    signal e_c    : unsigned(5 downto 0);
    signal e_q    : unsigned(4 downto 0);
    signal s_cha  : unsigned(11 downto 0);
    signal s_pla  : unsigned(8 downto 0);
    signal s_mxa  : unsigned(8 downto 0);
    signal s_roa  : unsigned(8 downto 0);
    signal s_exa  : unsigned(7 downto 0) := (others => '0');
    signal e_cv   : std_logic := '0';                                -- column inside the picture (for the unit that writes)

    -- the surfaces: charge, lights, movement
    signal f_a    : unsigned(9 downto 0) := (others => '0');
    signal f_c0   : unsigned(9 downto 0) := (others => '0');
    signal f_dn, f_dq : signed(10 downto 0) := (others => '0');
    signal f_e    : signed(11 downto 0) := (others => '0');              -- the slope in this cell
    signal f_l    : unsigned(14 downto 0) := (others => '0');
    signal f_v    : unsigned(17 downto 0);
    signal l_c0   : unsigned(7 downto 0) := (others => '0');
    signal l_dn, l_dq : signed(8 downto 0) := (others => '0');
    signal l_e    : signed(9 downto 0) := (others => '0');
    signal l_s0   : signed(14 downto 0) := (others => '0');
    signal l_v    : unsigned(17 downto 0) := (others => '0');
    signal n_c0   : unsigned(5 downto 0) := (others => '0');
    signal n_dn, n_e : signed(6 downto 0) := (others => '0');
    signal n_v    : unsigned(10 downto 0) := (others => '0');

    -- the unit that writes the store and the plan
    signal u_m, u_u : unsigned(7 downto 0) := (others => '0');
    signal u_cl   : std_logic := '0';
    signal u_l    : signed(9 downto 0) := (others => '0');
    signal u_q    : unsigned(6 downto 0) := (others => '0');
    signal u_run  : unsigned(9 downto 0) := (others => '1');         -- the tail, 1/16 steps
    signal u_nx   : unsigned(11 downto 0) := (others => '0');
    signal u_dl   : unsigned(10 downto 0) := (others => '0');        -- what the tail loses in the next cell, 1/64 steps
    signal u_sd   : unsigned(6 downto 0) := (others => '0');
    signal u_wd   : unsigned(5 downto 0) := (others => '1');
    signal u_we, u_pw : std_logic := '0';
    signal u_su, u_sm : unsigned(10 downto 0) := (others => '0');
    signal u_hi, u_a, u_b, e_l : std_logic := '0';
    signal u_tk   : std_logic_vector(3 downto 1) := "000";
    signal u_dm   : signed(8 downto 0) := (others => '0');
    signal u_am   : unsigned(4 downto 0) := (others => '0');
    signal u_mc   : unsigned(3 downto 0) := (others => '1');
    signal u_pd   : std_logic_vector(15 downto 0) := (others => '1');
    signal u_min  : unsigned(7 downto 0) := (others => '1');
    signal u_cnt  : unsigned(8 downto 0) := (others => '0');
    signal s_y0, s_hi : unsigned(7 downto 0) := (others => '0');
    signal s_lr, s_lc2 : unsigned(8 downto 0) := (others => '0');
    signal s_dtl  : unsigned(9 downto 0) := (others => '0');
    signal s_dti  : unsigned(2 downto 0) := (others => '0');
    signal u_ph, u_tn : unsigned(1 downto 0) := (others => '0');     -- a cell's turn, quarters; the same, how far it has got
    signal u_tl   : std_logic := '0';                                -- u_run is a tail, not a light itself
    signal u_ct   : std_logic := '0';                                -- it is its turn: a step more
    signal u_rr   : unsigned(5 downto 0) := (others => '1');         -- u_run in whole steps
    signal s_dec  : std_logic := '0';                                -- movement fades by a step in this field

    -- the pixel
    signal w_in, w_up : std_logic := '0';                            -- stage 136's pixel is in the line; it is right of the middle
    signal q_x    : std_logic := '0';                                -- even / odd clock, set by w_go
    signal r_dr   : unsigned(5 downto 0) := (others => '0');         -- how far red and blue are off, in 2 pixels
    signal r_dp   : unsigned(7 downto 0) := (others => '0');
    signal s_dd   : unsigned(5 downto 0) := (others => '0');
    signal r_dm   : unsigned(5 downto 0) := (others => '0');         -- colour wheel: how far movement takes them apart, in pixels,
    signal r_dc   : unsigned(5 downto 0) := (others => '0');         -- and at most, in 2 pixels
    signal r_dd   : unsigned(6 downto 0) := (others => '0');         -- the distance in use, in pixels
    signal r_hf   : std_logic_vector(5 downto 0) := (others => '0');  -- and whether that is an odd number
    signal r_ds   : unsigned(5 downto 0) := (others => '0');
    signal r_dx   : unsigned(7 downto 0) := (others => '0');
    signal r_ad   : unsigned(8 downto 0) := (others => '0');
    signal s_gra  : unsigned(7 downto 0);
    signal s_whl, s_bw : std_logic := '0';                           -- colour wheel, black and white
    signal p_v, p_v2, p_v3, p_v4, p_v5 : unsigned(7 downto 0) := (others => '0');
    signal p_ls   : signed(8 downto 0) := (others => '0');
    signal p_hz, p_hn : unsigned(7 downto 0) := (others => '0');     -- a light itself: the word, the last one, the way between them
    signal p_hd   : signed(8 downto 0) := (others => '0');
    signal p_hv   : unsigned(9 downto 0) := (others => '0');
    signal p_d    : signed(9 downto 0) := (others => '0');
    signal p_n    : unsigned(6 downto 0) := (others => '0');
    signal p_g0, p_g1, p_r0, p_r1, p_rz, p_ry : unsigned(7 downto 0) := (others => '0');
    signal p_ga, p_ra : signed(11 downto 0) := (others => '0');
    signal p_gb, p_rb : signed(12 downto 0) := (others => '0');
    signal p_gu, p_ru : unsigned(7 downto 0) := (others => '1');
    signal p_ig, p_ir : unsigned(7 downto 0) := (others => '0');
    signal p_tga, p_tgb, p_tra, p_trb : signed(12 downto 0) := (others => '0');
    signal p_tg, p_tr : unsigned(7 downto 0) := (others => '0');
    signal p_ha, p_hb, p_sa, p_sb : signed(12 downto 0) := (others => '0');
    signal p_pg, p_pr : unsigned(9 downto 0) := (others => '0');
    signal p_eg, p_eg1, p_eg2, p_eg3, p_er : signed(10 downto 0) := (others => '0');
    signal p_c, p_c1 : signed(10 downto 0) := (others => '0');
    signal p_c5, p_c4, p_w, p_w1 : signed(12 downto 0) := (others => '0');
    signal p_c3   : unsigned(12 downto 0) := (others => '0');
    signal s_ec   : signed(9 downto 0) := (others => '0');
    signal s_ey   : unsigned(9 downto 0) := (others => '0');

    -- output
    signal p_av   : std_logic_vector(147 downto 137) := (others => '0');
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_syq  : std_logic_vector(15 downto 0) := (others => '1');
    signal s_syp, s_syo, s_syh : std_logic_vector(1 downto 0) := "11";
    signal s_sya  : unsigned(6 downto 0);
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_oc0, s_oc1, s_oc2, s_oc3, s_oc4, s_ocf, s_och : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;
    signal p_wt   : unsigned(2 downto 0) := "000";                   -- fields since power-up


    -- the processor
    signal c_on   : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(C_PMA - 1 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra : unsigned(C_PMA - 1 downto 0);
    signal c_xr   : std_logic_vector(4 downto 0) := (others => '0');
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal c_ng   : std_logic;
    signal w_x, w_fc, w_nc, w_kcu, w_kcv, w_dr, w_dd, w_lx, w_ly, w_y0, w_lr, w_lc, w_dl, w_dt, w_hi, w_ta, w_gq, w_sl : std_logic;
    signal w_t    : std_logic_vector(1 downto 0);
    signal z_dt   : unsigned(10 downto 0) := (others => '0');        -- what the store loses
    signal z_ac   : unsigned(7 downto 0) := (others => '0');
    signal z_go   : std_logic := '0';
    signal z_tg   : std_logic := '0';
    signal s_nc   : unsigned(6 downto 0) := (others => '0');         -- 64 - camera strength
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s
    signal t_s    : std_logic_vector(1 downto 0) := "00";
    signal t_a    : unsigned(8 downto 0) := (others => '0');         -- a word on its way into one of the tables
    signal t_d    : std_logic_vector(15 downto 0) := (others => '0');
    signal t_we   : std_logic_vector(3 downto 0) := (others => '0');

    -- the program's own scene
    type t_u10 is array (0 to 3) of unsigned(9 downto 0);
    type t_u12 is array (0 to 3) of unsigned(11 downto 0);
    signal m_x, m_y : t_u10 := (others => (others => '0'));
    signal m_q    : t_u12 := (others => (others => '0'));
    signal m_on   : std_logic;
    signal m_ph   : unsigned(1 downto 0) := "00";
    signal m_b    : unsigned(2 downto 0) := "000";
    signal m_f    : std_logic_vector(10 downto 1) := (others => '0');
    signal m_a, m_d : std_logic_vector(5 downto 1) := (others => '0');
    signal m_px   : unsigned(9 downto 0) := (others => '0');
    signal m1_d   : signed(10 downto 0) := (others => '0');
    signal m2_m   : unsigned(5 downto 0) := (others => '0');
    signal m2_o, m3_o, m4_o : std_logic := '0';
    signal m3_h, m4_s, m4_r, m5_t, m_w : unsigned(11 downto 0) := (others => '0');
    signal m3_p   : signed(6 downto 0) := (others => '0');
    signal m_s    : unsigned(13 downto 0) := (others => '0');
    signal m_v, m_vq : unsigned(9 downto 0) := (others => '0');
    signal m_dv   : signed(10 downto 0) := (others => '0');

begin
    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4      => s_vc <= "11"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);     -- 480
                when 8 | 12     => s_vc <= "10"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);     -- 576
                when 5 | 6 | 14 => s_vc <= "01"; s_vstep <= "011"; s_wm1 <= to_unsigned(1279, 11);    -- 720p
                when others     => s_vc <= "00"; s_vstep <= "010"; s_wm1 <= to_unsigned(1919, 11);    -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is
                when 11 | 3 | 9 | 7 | 13 | 15 => s_slow <= '1';                -- 24 .. 30 fields a second
                when others                   => s_slow <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is                                -- units a line, in eighths
                when 0          => k_dl <= to_unsigned(36, 6);
                when 4          => k_dl <= to_unsigned(18, 6);
                when 8          => k_dl <= to_unsigned(30, 6);
                when 12         => k_dl <= to_unsigned(15, 6);
                when 5 | 6 | 14 => k_dl <= to_unsigned(12, 6);
                when 1 | 2 | 10 => k_dl <= to_unsigned(16, 6);
                when others     => k_dl <= to_unsigned(8, 6);
            end case;
            case to_integer(unsigned(s_tid)) is                                -- lines a scan line of S10, 12 = one: 6, 4, 3, 2 of them
                when 0 | 8                  => k_sl <= to_unsigned(6, 3);
                when 1 | 2 | 10 | 4 | 12    => k_sl <= to_unsigned(4, 3);
                when 5 | 6 | 14             => k_sl <= to_unsigned(3, 3);
                when others                 => k_sl <= to_unsigned(2, 3);
            end case;
            s_sd  <= s_vc(1);
            s_hd  <= not s_vc(1) and s_vc(0);
            s_big <= not s_vc(1) and not s_vc(0);
            s_bp  <= s_big and k_dl(3);
            s_si  <= k_dl(5) or (k_dl(4) and k_dl(3));
            if s_vc(1) = '1' then
                s_lc <= to_unsigned(44, 6);
            else
                s_lc <= to_unsigned(59, 6);
            end if;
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
    -- Input latch, source, field start, counters. Light and colour go on in 8 bits each; from t4 on colour runs on one set of wires: Cb of the even
    -- pixels, Cr of the odd ones.
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_x : std_logic;
    begin
        if rising_edge(clk) then
            s1_y  <= unsigned(data_in.y(9 downto 2));
            s1_u  <= data_in.v(9 downto 2);            -- the hardware carries Cr on u and Cb on v
            s1_v  <= data_in.u(9 downto 2);
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_y  <= s1_y;  s2_u <= s1_u;  s2_v <= s1_v;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
            s3_y  <= s2_y;
            s3_u  <= not s2_u(7) & s2_u(6 downto 0);
            s3_v  <= not s2_v(7) & s2_v(6 downto 0);
            v_x   := not s_par and not g_go;
            s_par <= v_x;
            s4_y  <= s3_y;
            if v_x = '0' then
                s4_c <= s3_u;
            else
                s4_c <= s3_v;
            end if;
            if s_sw(4) = '0' then                      -- S11
                s5_y <= s4_y;
                s5_c <= s4_c;
            else
                s5_y <= s4_oy;
                if s_par = '0' then
                    s5_c <= std_logic_vector(s4_ou);
                else
                    s5_c <= std_logic_vector(s4_ov);
                end if;
            end if;
            s_av  <= s_av(39 downto 5) & g_avid;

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
                s_x <= s_x + 1;
            end if;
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
        variable v_m, v_l : unsigned(6 downto 0);
        variable v_n  : std_logic;
    begin
        if rising_edge(clk) then
            -- the three phases at the line's start (1024 a period; the row count is the height)
            v_y  := shift_right(k_d, 2)(11 downto 0) + shift_right(k_d, 4)(11 downto 0);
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
                if s_sd = '1' then                                        -- (4 : 3 shows the middle: 240 units on)
                    o_vx <= to_unsigned(480, 13);
                end if;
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
    -- The way in. The picture waits in a ring (r_in) and comes out in groups of four pixels, i_g; the first group comes before the line as well and the
    -- last one stays after it, so whatever looks beyond a border finds the border's own pixels. K6 fades the light to the program's own scene s_ow
    -- (which has no colour; the colour's share of K6 is in s_kcu, s_kcv). S7: 3/8 of what stood 70 units further left comes on top of 3/4.
    ---------------------------------------------------------------------------
    i_ph <= (not s_x(1)) & s_x(0);

    p_rin : process(clk)
    begin
        if rising_edge(clk) then
            if s_av(5) = '1' then
                r_in(to_integer(s_x(7 downto 0))) <= std_logic_vector(s5_y) & s5_c;
            end if;
            s_inq <= r_in(to_integer(i_g(5 downto 0) & i_ph));            -- (address at 19)
        end if;
    end process;

    p_rgh : process(clk)
    begin
        if rising_edge(clk) then
            r_gh(to_integer(s_x(7 downto 0))) <= std_logic_vector(l_l(9 downto 2)) & std_logic_vector(l1_c);
            s_ghq <= r_gh(to_integer(gh_a));                              -- (address at 22)
        end if;
    end process;

    -- 2 - 70, 2 - 46, 2 - 36 pixels
    gh_s <= s_x(7 downto 0) + unsigned'('1' & not s_big & s_big & '1' & not s_hd & '1' & s_sd & '0');
    gh_a <= gh_s when gh_cl = '0' else unsigned'("00001" & not s_x(0) & s_x(0) & s_x(0));

    p_way : process(clk)
        variable v_y : signed(17 downto 0);
        variable v_l : unsigned(9 downto 0);
        variable v_c, v_n : signed(7 downto 0);
    begin
        if rising_edge(clk) then
            if s_av(9) = '1' and s_av(18) = '0' then
                i_g   <= (others => '0');
                gh_cl <= '1';
            else
                if i_ph = 3 and s_av(18) = '1' and s_av(19) = '1' then
                    i_g <= i_g + 1;
                end if;
                if gh_s = 18 then
                    gh_cl <= '0';
                end if;
            end if;
            if i_ph = 3 then
                i_g1 <= i_g;
            end if;

            -- 21: black = 0, white 219, at most 224
            l0_y <= (unsigned(s_inq(15 downto 12)) - 1) & unsigned(s_inq(11 downto 8));
            if s_inq(15 downto 12) = "0000" then
                l0_y <= (others => '0');
            elsif s_inq(15 downto 12) = "1111" then
                l0_y(3 downto 0) <= "0000";
            end if;
            l0_c  <= signed(s_inq(7 downto 0));
            -- 22 .. 24
            l1_y  <= l0_y;
            l1_c  <= l0_c;
            l1_d  <= f_s(s_ow) - f_s(l0_y & "00");
            l2_y  <= l1_y;
            l2_pa <= f_mul(l1_d, s_nc(2 downto 0));
            l2_pb <= f_mul(l1_d, s_nc(6 downto 3));
            v_y   := resize(l2_pa, 18) + shift_left(resize(l2_pb, 18), 3);
            l_l   <= (l2_y & "00") + unsigned(v_y(15 downto 6));

            -- 24 .. 26, the colour two clocks earlier
            if s_sw(0) = '0' then
                gh_y <= (others => '0');
                gh_c <= (others => '0');
            else
                gh_y <= unsigned(s_ghq(15 downto 8));
                gh_c <= signed(s_ghq(7 downto 0));
            end if;
            gh_m <= resize(l_l & '0', 12) + resize(gh_y & "00", 12);
            gh_n <= shift_left(resize(l1_c, 10), 1) + resize(gh_c, 10);
            if s_sw(0) = '0' then
                v_l := gh_m(11 downto 2);
                v_c := gh_n(9 downto 2);
            else
                v_l := '0' & gh_m(11 downto 3);
                v_c := resize(gh_n(9 downto 4), 8);
            end if;
            l3_l <= gh_m(11 downto 2) + v_l;
            v_n  := (gh_n(8 downto 2) & '1') + (v_c(6 downto 0) & gh_n(1));
            l3_c <= gh_n(9) & v_n(7 downto 1);                            -- (the sign cannot change)
            l4_c <= l3_c;
            l5_c <= l4_c;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The program's own scene (what K6 fades to): four round lights on black. Everything in steps of two units. Light i = r_i^2 - dy^2 - dx^2, clipped; one
    -- light a clock, so one sample of the picture every four pixels, straight between them. Places, and r^2 - dy^2 for the line, stand in rings of four
    -- that turn with m_ph; they turn once more after every line, when dy^2 is worked out. (mN = N clocks after a light stands at the front of its ring.)
    ---------------------------------------------------------------------------
    m_on <= '1' when s_av(5) = '1' or m_b /= 0 else '0';

    p_own : process(clk)
        variable v_t : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            m_ph <= "00";
            if m_on = '1' then
                m_ph <= m_ph + 1;
            end if;
            if k_le = '1' then
                m_b <= "100";
            elsif m_b /= 0 then
                m_b <= m_b - 1;
            end if;
            m_f <= m_f(9 downto 1) & '0';
            if m_on = '1' and m_ph = 0 then
                m_f(1) <= '1';
            end if;
            m_a <= m_a(4 downto 1) & s_av(5);
            m_d <= m_d(4 downto 1) & (m_on and not s_av(5));
            if s_av(5) = '0' then
                m_px <= (others => '0');
            elsif m_ph = 3 then
                m_px <= m_px + s_vstep;
            end if;

            -- the places' rings; the processor pushes four new ones in once a field
            if m_on = '1' or w_lx = '1' then
                m_x(0 to 2) <= m_x(1 to 3);
                m_x(3)      <= m_x(0);
                if w_lx = '1' then
                    m_x(3) <= unsigned(c_a(13 downto 4));
                end if;
            end if;
            if m_on = '1' or w_ly = '1' then
                m_y(0 to 2) <= m_y(1 to 3);
                m_y(3)      <= m_y(0);
                if w_ly = '1' then
                    m_y(3) <= unsigned(c_a(13 downto 4));
                end if;
            end if;

            -- m1 .. m4: the distance across (after a line: down), its square
            if s_av(5) = '1' then
                m1_d <= f_s(m_px) - f_s(m_x(0));
            else
                m1_d <= f_s(k_d(13 downto 4)) - f_s(m_y(0));
            end if;
            m2_m <= unsigned(m1_d(5 downto 0)) xor (5 downto 0 => m1_d(10));
            m2_o <= '0';
            if m1_d(10 downto 6) /= (10 downto 6 => m1_d(10)) then
                m2_o <= '1';
            end if;
            m3_h <= f_sq3(m2_m(5 downto 3)) & f_sq3(m2_m(2 downto 0));
            m3_p <= f_mul(f_s(m2_m(5 downto 3)), m2_m(2 downto 0));
            m3_o <= m2_o;
            m4_s <= m3_h + (unsigned(m3_p(5 downto 0)) & "0000");
            m4_o <= m3_o;
            if m_a(3) = '1' then
                m4_r <= m_q(0);
            elsif m_f(3) = '1' then
                m4_r <= to_unsigned(46 * 46, 12);
            elsif m_f(4) = '1' then
                m4_r <= to_unsigned(26 * 26, 12);
            elsif m_f(5) = '1' then
                m4_r <= to_unsigned(38 * 38, 12);
            else
                m4_r <= to_unsigned(31 * 31, 12);
            end if;
            -- m5: what is left
            v_t  := ('0' & m4_r) - ('0' & m4_s);
            m5_t <= v_t(11 downto 0);
            if v_t(12) = '1' or m4_o = '1' then
                m5_t <= (others => '0');
            end if;
            if m_a(3) = '1' or m_d(5) = '1' then
                m_q(0 to 2) <= m_q(1 to 3);
                m_q(3)      <= m_q(0);
                if m_d(5) = '1' then
                    m_q(3) <= m5_t;
                end if;
            end if;

            -- all four together, held at 895, then the way from sample to sample in quarters
            if m_f(5) = '1' then
                m_s <= "00" & (m5_t and (11 downto 0 => m_a(5)));
            else
                m_s <= m_s + (m5_t and (11 downto 0 => m_a(5)));
            end if;
            if m_f(9) = '1' then
                m_v <= m_s(9 downto 0);
                if m_s(13 downto 10) /= 0 or m_s(9 downto 7) = "111" then
                    m_v <= to_unsigned(895, 10);
                end if;
            end if;
            if s_av(8) = '0' and s_av(20) = '0' then
                m_vq <= (others => '0');
                m_dv <= (others => '0');
                m_w  <= (others => '0');
            else
                if m_f(10) = '1' then
                    m_vq <= m_v;
                    m_dv <= f_s(m_v) - f_s(m_vq);
                end if;
                m_w <= m_w + unsigned(resize(m_dv, 12));
            end if;
            s_ow <= m_w(11 downto 2);                                         -- (stage 21)
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- The soft light. A mean of 4 pixels (4 : 3: 1 2 1), then with the line above, whose own result is kept in r_lm, a word every two pixels: half of it
    -- (4 : 3 a quarter, 1080p five eighths). At 1080 lines that is read 1 2 1 across the words, so the picture gets softer along the line as well, from
    -- line to line: as soft as at 720 lines, or thin things would come out three times, once for every tube. A little crisper again with what differs
    -- from the sides, 6 to 8 units left and right in the line above; toward the corners not at all, then the other way (b_be). On the first line there
    -- is nothing above: there a mean of the line itself stands for it.
    ---------------------------------------------------------------------------
    s_wh <= s_x(10 downto 3) - 3;                                         -- where stage 29's pixel lies in the line memories, in eights

    p_rlm : process(clk)
    begin
        if rising_edge(clk) then
            if s_av(29) = '1' then
                r_lm(to_integer(s_wh & s_x(2 downto 1))) <= std_logic_vector(b_y(9 downto 2));
            end if;
            s_lmq <= r_lm(to_integer(i_g & i_ph(1)));                     -- (address at 19)
        end if;
    end process;

    p_soft : process(clk)
        variable v_p : unsigned(10 downto 0);
        variable v_y : unsigned(13 downto 0);
        variable v_t : signed(10 downto 0);
        variable v_c : unsigned(8 downto 0);
        variable v_n : unsigned(11 downto 0);
        variable v_m : unsigned(11 downto 0);
        variable v_g : unsigned(9 downto 0);
        variable v_h : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- 27
            v_p  := resize(l3_l, 11) + resize(b_l1, 11);
            b_l1 <= l3_l;
            b_p  <= v_p;
            b_p1 <= b_p;
            if s_sd = '0' then
                b_s <= resize(v_p, 12) + resize(b_p1, 12);
            else
                b_s <= resize(v_p, 12) + resize(b_p, 12);
            end if;
            -- the line above, moved on every other clock; a_c(3) and a_m belong to stage 27's pixel
            a_s <= resize(a_c(1), 9) + resize(a_c(3), 9);
            v_c := a_c(2) & '0';
            if s_big = '1' then
                v_c := a_s;
            end if;
            if s_x(0) = '1' and (s_av(9) = '1' or s_av(24) = '1') then
                a_c(0) <= unsigned(s_lmq);
                a_c(1) <= a_c(0);
                a_c(2) <= a_c(1);
                a_c(3) <= a_c(2);
                a_c(4) <= a_c(3);
                a_c(5) <= a_c(4);
                a_c(6) <= a_c(5);
                a_c7   <= a_c(6);
                a_m    <= resize(v_c, 10) + resize(a_c(2) & '0', 10);
                if k_l0 = '1' then
                    a_m <= b_s(11 downto 2);
                end if;
            end if;
            -- 28
            v_n := b_s;                                                   -- new + above, in eighths: 4 + 4; 1080p 3 + 5; 4 : 3 6 + 2
            if s_bp = '1' then
                v_n := '0' & b_s(11 downto 1);
            end if;
            v_m := a_m & "00";
            if s_sd = '1' then
                v_m := '0' & b_s(11 downto 1);
            end if;
            b_q <= resize(v_n, 13) + resize(v_m, 13);
            v_g := (others => '0');
            v_h := (others => '0');
            if s_bp = '1' then
                v_g := b_s(11 downto 2);
                v_h := '0' & a_m;
            elsif s_sd = '1' then
                v_h := a_m & '0';
            end if;
            b_m <= resize(v_g, 12) + resize(v_h, 12);
            -- 29
            v_y  := resize(b_q, 14) + resize(b_m, 14);
            b_y  <= v_y(12 downto 3);
            -- 28, 29: the sides
            if s_big = '1' then
                b_aa <= resize(a_c(0), 9) + resize(a_c7, 9);
            else
                b_aa <= resize(a_c(1), 9) + resize(a_c(5), 9);
            end if;
            b_ab <= b_aa;
            -- 30 .. 33
            b_y1 <= b_y;
            b_y2 <= b_y1 + unsigned'((s_x(1) xor k_ln(0)) & k_ln(0));      -- (a small fixed pattern, for the cut to 8 bits later)
            b_d  <= f_s(b_y) - f_s(b_ab & '0');
            if b_be(1) = '1' then
                v_t := shift_right(b_d, 2);
            else
                v_t := shift_right(b_d, 1);
            end if;
            b_t <= v_t xor (10 downto 0 => b_be(2));
            if b_be(0) = '0' or k_l0 = '1' then
                b_t <= (others => '0');
            end if;
            b_l <= f_s('0' & b_y2) + resize(b_t, 12);
            b_v <= unsigned(b_l(9 downto 0));
            if b_l(11) = '1' then
                b_v <= (others => '0');
            elsif b_l(10) = '1' then
                b_v <= (others => '1');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The soft colour: a word every four pixels, a mean of two samples, then 1/4 of it (else a half) and the rest from the line above; read straight
    -- between the words. Two memories, one stream: Cb, Cr by turns.
    ---------------------------------------------------------------------------
    p_rlu : process(clk)
    begin
        if rising_edge(clk) then
            if s_av(29) = '1' and i_ph = 2 then
                r_lu(to_integer(s_wh & s_x(2))) <= std_logic_vector(d_n);
            end if;
            s_luq <= r_lu(to_integer(i_g1));                              -- (address at 25)
        end if;
    end process;

    p_rlw : process(clk)
    begin
        if rising_edge(clk) then
            if s_av(29) = '1' and i_ph = 3 then
                r_lw(to_integer(s_wh & s_x(2))) <= std_logic_vector(d_n);
            end if;
            s_lwq <= r_lw(to_integer(i_g1));                              -- (address at 26)
        end if;
    end process;

    p_col : process(clk)
        variable v_n : signed(10 downto 0);
        variable v_x : signed(7 downto 0);
        variable v_o : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            -- 27, 28 (Cr one clock later)
            d_p <= resize(l3_c, 9) + resize(l5_c, 9);
            if s_x(0) = '1' then
                d_a <= signed(s_luq);
            else
                d_a <= signed(s_lwq);
            end if;
            d_d <= resize(d_p, 10) - shift_left(resize(d_a, 10), 1);
            d_a1 <= d_a;
            if k_l0 = '1' then
                d_a1 <= d_p(8 downto 1);
                d_d  <= (others => '0');
            end if;
            -- 29
            if s_big = '1' then
                v_n := resize(d_d, 11);
            else
                v_n := shift_left(resize(d_d, 11), 1);
            end if;
            v_n := v_n + signed(std_logic_vector(d_a1) & (k_ln(0) xor s_x(2)) & (k_ln(1) xor s_x(3)) & k_ln(2));
            d_n <= v_n(10 downto 3);
            -- 30 .. 33
            if i_ph(1) = '1' and s_av(29) = '1' then
                v_x := d_n;
            else
                v_x := d_s2;
            end if;
            d_s1 <= v_x;
            d_s2 <= d_s1;
            v_o  := (resize(v_x, 9) & '1') + (resize(d_s2, 9) & '1');     -- (+ 1/2: the input lost that much)
            d_o  <= v_o(9 downto 1);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- A softer light: means of four pixels, a word each; an eighth of it (a quarter, on interlaced SD a half) and the rest from the line above, there
    -- from the words before and after this one: so it spreads sideways as it goes down, and a light is seen through a blur about 20 units wide, as on
    -- the approved pictures: narrow and small lights count little. The cells take their light from it, and h_q = how much a place is a light itself
    -- (nought at the threshold s_y0), so that the black rings spare it.
    -- h_wa: the word being written. The line above is read for the word that comes after it: at 30 the one behind that one, at 31 this one itself;
    -- at the line's ends the one there is, twice.
    ---------------------------------------------------------------------------
    h_sl <= '1' when (s_x(1 downto 0) = 1 and s_av(20) = '1') or (s_x(1 downto 0) = 2 and s_av(30) = '0') else '0';
    h_wa <= s_x(10 downto 2) + unsigned'("111111" & h_sl & (not h_sl) & '0');

    -- for the cells: the mean of two words, so that a mere spark is no light
    p_hw : process(h_n, h_o)
        variable v_h : unsigned(8 downto 0);
    begin
        v_h := ('0' & h_n) + ('0' & h_o);
        h_w <= v_h(8 downto 1);
        h_w9 <= v_h;
    end process;

    p_rlh : process(clk)
    begin
        if rising_edge(clk) then
            if s_av(32) = '1' and s_x(1 downto 0) = 3 then
                r_lh(to_integer(h_wa)) <= std_logic_vector(h_n);
            end if;
            s_lhq <= r_lh(to_integer(h_wa));                              -- (what is read while a word is written is not used)
        end if;
    end process;

    p_hl : process(clk)
        variable v_d : signed(13 downto 0);
        variable v_a : std_logic_vector(13 downto 0);
        variable v_u : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            h_s <= h_s + l_l;                                             -- (the light before the ghost comes on top; two pixels ahead of l3_l)
            h_p1 <= shift_right(h_p, 4);
            case s_x(1 downto 0) is
                when "01" =>                                              -- 30, and the next four's first pixel
                    h_s <= resize(l_l, 12);
                    h_a <= h_b9;
                    h_d <= f_s(h_s) - f_s(h_b9 & "000");
                    if k_l0 = '1' then
                        h_a <= h_s(11 downto 3);
                        h_d <= (others => '0');
                    end if;
                    h_p <= f_mul(f_s(h_u), s_gq(7 downto 4));             -- 34
                when "10" =>                                              -- 31
                    h_lq <= unsigned(s_lhq);
                    v_d := resize(h_d, 14);
                    if s_bp = '1' then
                        v_d := shift_right(resize(h_d, 14), 1);
                    elsif s_si = '1' then
                        v_d := shift_left(resize(h_d, 14), 1);
                    end if;
                    v_a := std_logic_vector(h_a) & "00000";
                    v_a(4 downto 3) := (k_ln(1) xor s_x(3)) & k_ln(2);    -- (whole steps by turns: the first half step is in h_b9)
                    v_d := v_d + signed(v_a);
                    h_n <= unsigned(v_d(13 downto 6));
                    h_o <= h_n;
                    if s_av(32) = '0' or s_sd = '1' then                  -- (the line's first word; 4 : 3: always)
                        h_o <= unsigned(v_d(13 downto 6));
                    end if;
                    h_t <= h_p1 + h_p;                                    -- 35
                when "11" =>                                              -- 32
                    h_b9 <= ('0' & h_lq) + ('0' & unsigned(s_lhq)) + unsigned'("" & (k_ln(0) xor s_x(2)));
                    v_u := ('0' & h_w9) - ('0' & s_y0 & '0');
                    h_u <= v_u(8 downto 0);
                    h_lt <= not v_u(9);                                   -- (this word is a light)
                    if v_u(9) = '1' then
                        h_u <= (others => '0');
                    end if;
                    h_q <= unsigned(h_t(8 downto 1));                     -- 36
                    if h_t(12 downto 9) /= 0 then
                        h_q <= (others => '1');
                    end if;
                when others =>                                            -- 33
                    h_p <= f_mul(f_s(h_u), s_gq(3 downto 0));
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Red, green, blue: B = Y + u (odd pixels), R = Y + v (even ones), G = Y - u / 4 - v / 2, with u, v = colour x its factor; 8 bits each
    ---------------------------------------------------------------------------
    p_mat : process(clk)
        variable v_c : signed(15 downto 0);
        variable v_g : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            if s_x(0) = '0' then
                c_kc <= s_kcu;
            else
                c_kc <= s_kcv;
            end if;
            -- 34, 35
            c_pa <= f_mul(d_o, c_kc(2 downto 0));
            c_pb <= f_mul(d_o, c_kc(6 downto 3));
            v_c  := resize(c_pa, 16) + shift_left(resize(c_pb, 16), 3);
            c_mt <= v_c(15 downto 5);
            c_l1 <= b_v;
            c_l2 <= c_l1;
            c_l3 <= c_l2;
            -- 36
            c_rb <= resize(f_s(c_l2), 13) + resize(c_mt, 13);
            if s_x(0) = '1' then
                v_g := shift_right(c_mt, 2);
            else
                v_g := shift_right(c_mt, 1);
            end if;
            c_gp <= v_g;
            c_gs <= v_g + c_gp;
            -- 37
            c_rq <= f_cl(c_rb);
            c_gq <= f_cl(resize(f_s(c_l3), 13) - resize(c_gs, 13));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Lines; the cells coming in: every cell of 32 x 16 units takes in the light that crosses it, by area, in r_mx (8 rows, 64 a row)
    ---------------------------------------------------------------------------
    p_row : process(clk)
        variable v_d : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            k_le <= '0';
            v_d  := k_d + k_dl;
            if s_fld = '1' then
                k_d  <= resize(k_dl(5 downto 1), 14);
                k_ln <= "000";
                k_l0 <= '1';
                k_nr <= '1';
                k_le <= '1';
            elsif s_av(40) = '1' and s_av(39) = '0' then
                k_d  <= v_d;
                k_ln <= k_ln + 1;
                k_l0 <= '0';
                k_nr <= v_d(7) xor k_d(7);
                k_le <= '1';
            end if;

            -- the place down for the corners: a step every 18 / 8 units
            if s_fld = '1' then
                v_j  <= to_signed(-240, 9);
                v_jq <= to_unsigned(57600, 16);
                v_jp <= (others => '0');
            elsif k_le = '1' then
                v_jp <= v_jp + k_dl;
            elsif v_jp >= 18 then
                v_jp <= v_jp - 18;
                v_j  <= v_j + 1;
                v_jq <= v_jq + unsigned(resize(signed(std_logic_vector(v_j) & '1'), 16));
            end if;
            s_ry <= f_s(v_jq(15 downto 8)) - 135;

            -- scan lines: a third of every twelve is dark
            if s_fld = '1' then
                k_sp <= "0000";
            elsif s_av(40) = '1' and s_av(39) = '0' then
                k_sp <= k_sp + k_sl;
                if k_sp + k_sl >= 12 then
                    k_sp <= k_sp + k_sl + 4;
                end if;
            end if;
            s_vs <= '0';
            s_vb <= "10110000";                                           -- 176
            if s_sw(3) = '1' and k_sp(3 downto 2) = 1 then
                s_vs <= '1';
                s_vb <= "01101000";                                       -- 104; two fields: 128
                if k_sl(1) = '1' and k_sl(2) = '1' then
                    s_vb <= "10000000";
                end if;
            end if;
        end if;
    end process;

    p_vig : process(clk)
        variable v_st, v_go : std_logic;
        variable v_x  : unsigned(4 downto 0);
        variable v_s  : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            -- 26: a step every 4 units; on 4 : 3 the first 60 are made before the line
            v_st := '0';
            case s_vc is
                when "00"   => if s_x(1 downto 0) = 0 then v_st := '1'; end if;
                when "01"   => if s_x(2 downto 0) = 2 or s_x(2 downto 0) = 4 or s_x(2 downto 0) = 7 then v_st := '1'; end if;
                when others => v_st := not s_x(0);
            end case;
            v_go := v_st;
            if s_av(26) = '0' then
                v_go := s_sd and v_i(8) and not (v_i(6) and v_i(3) and v_i(2));
            end if;
            h_e  <= h_e(2 downto 1) & '0';
            if s_av(40) = '1' and s_av(39) = '0' then
                v_i <= to_signed(-240, 9);
                v_q <= to_unsigned(57600, 16);
            elsif v_go = '1' then
                v_i <= v_i + 1;
                v_q <= v_q + unsigned(resize(signed(std_logic_vector(v_i) & '1'), 16));
                if s_av(26) = '1' and v_i(1 downto 0) = 3 and v_i(2) = not s_sd then
                    h_e(1) <= '1';                                        -- a cell ends
                end if;
            end if;
            -- 27: how far out (225 = the middle of a border); 28 .. 30: what that takes off, 3/8 of it, on darker lines less
            v_s := (resize(f_s(v_q(15 downto 8)), 10) & '1') + (resize(s_ry, 10) & (s_x(1) xor k_ln(0)));
            v_r <= v_s(10 downto 1);
            v_t <= unsigned(v_r(7 downto 0));
            if v_r(9) = '1' then
                v_t <= (others => '0');
            elsif v_r(8) = '1' or v_r(7 downto 6) = "11" then
                v_t <= "11000000";
            end if;
            v_x := v_t(7 downto 3);
            if s_vs = '1' then
                v_x := (others => '0');
            end if;
            v_l <= resize(v_t(7 downto 2), 7) + v_x;
            v_v <= s_vb - v_l;
            -- crispness: 1/4, 0, -1/4, -1/2
            b_be <= "000";
            if v_r(9 downto 6) /= -1 then
                b_be(0) <= '1';
            end if;
            if v_r(9) = '1' or v_r(8 downto 6) = 0 then
                b_be(1) <= '1';
            end if;
            b_be(2) <= not v_r(9);
        end if;
    end process;

    -- A cell's light, line by line: the largest word of it, h_t8, may lift what the cell has, h_m (at least the threshold s_y0), by at most h_ac = s_hw for
    -- every word above the threshold. So a light counts fully only where it covers four fifths of the cell, and a little of it counts a little:
    -- without that the edges of the tails show the cells as stairs.
    -- h_e4: the cell ends, after a word has been counted; then one clock each: h_cp, h_m, h_ev = into r_mx, h_rd = the next cell's address, h_ld = its data
    p_max : process(clk)
        variable v_b : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            h_e4 <= '0';
            if h_e(3) = '1' then
                h_pn <= '1';
            end if;
            if s_x(1 downto 0) = 0 and h_pn = '1' then
                h_pn <= h_e(3);
                h_e4 <= '1';
            end if;
            h_e5 <= h_e4;
            h_ev <= h_e5;
            h_rd <= h_ev or k_le;
            h_ld <= h_rd;
            if k_le = '1' then
                h_c <= (others => '0');
            elsif h_ev = '1' then
                h_c <= h_c + 1;
            end if;
            -- the words: h_w stands from "11" to the next "10"
            if h_ev = '1' or k_le = '1' then
                h_t8 <= (others => '0');
                h_ac <= (3 => k_ln(0), 2 => k_ln(1), 1 => k_ln(2), 0 => '1', others => '0');    -- (whole steps by turns)
            elsif s_x(1 downto 0) = 0 and s_av(33) = '1' then
                if h_w > h_t8 then
                    h_t8 <= h_w;
                end if;
                if h_lt = '1' then
                    h_ac <= h_ac + s_hw;
                end if;
            end if;
            v_b := h_m;
            if h_m < s_y0 then
                v_b := s_y0;
            end if;
            h_cp <= ('0' & v_b) + ("00" & h_ac(10 downto 4));
            if h_ld = '1' then
                h_m <= unsigned(s_mxq);
                if k_nr = '1' then
                    h_m <= (others => '0');
                end if;
            elsif h_e5 = '1' and h_t8 > h_m then
                h_m <= h_t8;
                if ('0' & h_t8) > h_cp then
                    h_m <= h_cp(7 downto 0);
                end if;
            end if;
        end if;
    end process;

    p_rmx : process(clk)
    begin
        if rising_edge(clk) then
            if h_ev = '1' then
                r_mx(to_integer(k_d(9 downto 7) & h_c)) <= std_logic_vector(h_m);
            end if;
            s_mxq <= r_mx(to_integer(s_mxa));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The walk. For every line the unit goes along the cells of the store (32 units, 16 steps each), six cells ahead of the picture: 96 quick steps before
    -- the line (cycles 40 .. 135), then with the pixels. w_b = clocks since the cell began. In each cell:
    --    1 ..  3  three rows of the store (r_ch), column w_d           5 ..  7  three rows of the plan (r_pl): lights in even cells, movement in odd ones
    --    then the unit that writes has the memories: row R - 2 of the store in the first line of row R (w_ja), one row of the plan in the second line of
    --    every fourth (w_jb). So a row is renewed only when no line of the picture uses it any more.
    -- After the last line it walks on eight times without a picture (w_vb), for the rows still to be written.
    ---------------------------------------------------------------------------
    w_go <= '1' when s_av(39) = '1' and s_av(40) = '0' else
            '1' when w_vb = '1' and (w_on = '0' or w_c(6) = '1') and w_end = '0' else '0';
    w_end <= w_k(13) and w_k(10);                                         -- row 72
    w_st <= '0' when w_on = '0' else
            '1' when w_fast = '1' or s_vc(1) = '1' else
            not s_x(0) when s_vc(0) = '0' else
            not (s_x(0) and s_x(1));
    w_cs <= w_st and w_l;

    p_wlk : process(clk)
        variable v_k  : unsigned(13 downto 0);
        variable v_ro : signed(6 downto 0);
        variable v_po : signed(4 downto 0);
    begin
        if rising_edge(clk) then
            if s_fld = '1' then
                w_vb <= '1';
            elsif w_end = '1' or s_av(39) = '1' then
                w_vb <= '0';
            end if;
            if w_go = '1' then
                w_on   <= '1';
                w_fast <= '1';
                w_n    <= (others => '0');
                w_l    <= '0';
                w_c    <= (others => '0');
                w_b    <= (others => '0');
                w_d    <= (others => '0');
                e_cv   <= '1';
                w_lv   <= '0';
                v_k    := w_k + 64;
                if s_av(39) = '1' then
                    w_lv <= '1';                                          -- (a line of the picture)
                    v_k  := k_d;
                end if;
                w_k  <= v_k;
                w_ja <= v_k(7) xor w_k(7);                                -- (first line of its row)
                w_jb <= w_ja and not (v_k(7) xor w_k(7));                 -- (second)
            else
                if w_c(6) = '1' and w_c(2) = '1' then
                    w_on <= '0';                                          -- (cell 65 is the picture's last)
                end if;
                if w_st = '1' then
                    w_n <= w_n + 1;
                    w_l <= '0';
                    if w_n = 14 then
                        w_l <= '1';
                    end if;
                end if;
                if w_cs = '1' then
                    w_b <= (others => '0');
                    w_c <= w_c + 1;
                    if w_c(2 downto 0) = 5 and w_lv = '1' then
                        w_fast <= '0';
                    end if;
                    if w_c(6 downto 2) /= 0 and w_d /= s_lc then
                        w_d <= w_d + 1;
                    end if;
                    if w_cl = '1' then
                        e_cv <= '0';
                    end if;
                elsif w_b /= 31 then
                    w_b <= w_b + 1;
                end if;
            end if;

            w_cl <= '0';
            if w_c(5 downto 1) = s_lc(5 downto 1) and w_c(0) = '1' then
                w_cl <= '1';
            end if;

            -- the rows
            v_ro := to_signed(-2, 7);
            if w_b = 0 then
                v_ro := to_signed(-1, 7);
                if w_k(13 downto 7) = 0 then
                    v_ro := to_signed(0, 7);
                end if;
            elsif w_b = 1 then
                v_ro := to_signed(0, 7);
            elsif w_b = 2 then
                v_ro := to_signed(1, 7);
                if w_k(13) = '1' and w_k(8 downto 7) = 3 then
                    v_ro := to_signed(0, 7);
                end if;
            end if;
            e_r  <= w_k(13 downto 7) + unsigned(v_ro);
            v_po := to_signed(-1, 5);
            if w_b = 5 or (w_b = 4 and w_k(13 downto 9) = 0) or (w_b = 6 and w_k(13) = '1') then
                v_po := to_signed(0, 5);
            elsif w_b = 6 then
                v_po := to_signed(1, 5);
            end if;
            e_p <= w_k(13 downto 9) + unsigned(v_po);
        end if;
    end process;

    -- the addresses
    e_c   <= w_d when w_b(4 downto 2) = 0 else w_c(5 downto 0);
    s_cha <= e_r(5 downto 0) & e_c when e_r(6) = '0' else e_c & "1111" & e_r(1 downto 0);

    p_adr : process(w_b, w_c, w_d, s_lc, e_p, e_r, k_d, h_c, h_rd, w_jb, w_k, s_sd)
        variable v_q : unsigned(4 downto 0);
        variable v_c : unsigned(0 downto 0);
    begin
        v_c := "0";
        if w_c(6 downto 2) /= 0 and w_d(5 downto 1) /= s_lc(5 downto 1) then
            v_c := "1";
        end if;
        v_q := w_d(5 downto 1) + v_c;
        if w_b(4 downto 3) /= 0 then
            v_q := w_c(5 downto 1);
        end if;
        s_pla <= e_p(3 downto 0) & v_q;
        if e_p(4) = '1' then
            s_pla <= v_q(3 downto 0) & "1111" & v_q(4);
        end if;
        e_l <= '0';
        if s_sd = '1' and w_c(5 downto 1) = s_lc(5 downto 1) then
            e_l <= '1';
        end if;
        if h_rd = '1' then
            s_mxa <= k_d(9 downto 7) & h_c;
        elsif w_jb = '1' then
            s_mxa <= (not w_k(9)) & w_b(2 downto 1) & w_c(5 downto 1) & (w_b(3) and not e_l);
        else
            s_mxa <= e_r(2 downto 0) & w_c(5 downto 0);
        end if;
    end process;

    p_rch : process(clk)
    begin
        if rising_edge(clk) then
            if u_we = '1' then
                r_ch(to_integer(s_cha)) <= std_logic_vector(u_wd);
            end if;
            s_chq <= r_ch(to_integer(s_cha));
        end if;
    end process;

    p_rpl : process(clk)
    begin
        if rising_edge(clk) then
            if u_pw = '1' then
                r_pl(to_integer(s_pla)) <= u_pd;
            end if;
            s_plq <= r_pl(to_integer(s_pla));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- A column of a surface: the sum of three rows, each times its weight. Everything is a logarithm, so that is a sum and a look into the table of
    -- 2 ^ -x (r_ex) for each: twice the stored steps + the weight's own number from r_ro.
    ---------------------------------------------------------------------------
    p_tab : process(clk)
        variable v_q : std_logic_vector(5 downto 0);
        variable v_i : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            -- r_ro: 0 .. 255 a logarithm, 256 .. 319 the outer rows' weights, 320 .. 383 the middle one's, 384 .. 511 the logarithm of 16 x
            case to_integer(w_b) is
                when 0      => s_roa <= "100" & not w_k(6 downto 1);
                when 1      => s_roa <= "101" & w_k(6 downto 1);
                when 2      => s_roa <= "100" & w_k(6 downto 1);
                when 4      => s_roa <= "100" & not w_k(8 downto 3);
                when 5      => s_roa <= "101" & w_k(8 downto 3);
                when 6      => s_roa <= "100" & w_k(8 downto 3);
                when others =>
                    if w_jb = '0' then
                        s_roa <= '0' & u_u;
                    elsif u_hi = '1' then
                        s_roa <= "11" & u_su(10 downto 4);
                    else
                        s_roa <= '0' & u_su(7 downto 0);
                    end if;
            end case;
            s_roq <= r_ro(to_integer(s_roa));

            if w_b(4 downto 0) < 5 then
                v_q := s_chq;
            elsif w_c(0) = '0' then
                v_q := s_plq(15 downto 10);
            else
                v_q := s_plq(9 downto 6) & "11";
            end if;
            v_i := ("00" & unsigned(v_q) & '0') + unsigned(s_roq);
            s_exa <= v_i(7 downto 0);
            if v_i(8) = '1' or v_q = "111111" then
                s_exa <= (others => '1');
            end if;
            s_exq <= r_ex(to_integer(s_exa));

            if w_b = 3 or w_b = 7 then
                f_a <= (others => '0');
            elsif w_b(4 downto 0) < 11 then
                f_a <= f_a + unsigned(s_exq(9 downto 0));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Across, without a multiplier; all start at nought six cells before the line, so nothing is ever rounded and nothing drifts.
    -- The charge runs straight inside a cell, by half of c(k + 1) - c(k - 1), so at every border it stands half way between the two cells: whatever
    -- goes up and down from column to column, as the turns of the fading do, cancels. The lights are quadratic B-splines: inside a cell the second
    -- difference e = c(k + 1) - 2 c(k) + c(k - 1) is a constant; every step the slope takes e and the value takes the slope. Movement goes straight
    -- from column to column.
    ---------------------------------------------------------------------------
    f_v <= f_l & "000";

    p_sur : process(clk)
    begin
        if rising_edge(clk) then
            if w_b = 7 then
                f_c0 <= f_a;
                f_dn <= f_s(f_a) - f_s(f_c0);
            end if;
            if w_b = 11 and w_c(0) = '0' then
                l_c0 <= f_a(9 downto 2);
                l_dn <= f_s(f_a(9 downto 2)) - f_s(l_c0);
            end if;
            if w_b = 11 and w_c(0) = '1' then
                n_c0 <= f_a(9 downto 4);
                n_dn <= f_s(f_a(9 downto 4)) - f_s(n_c0);
            end if;
            if w_cs = '1' then
                f_e  <= resize(f_dn, 12) + resize(f_dq, 12);
                f_dq <= f_dn;
                if w_c(0) = '1' then
                    l_e  <= resize(l_dn, 10) - resize(l_dq, 10);
                    l_dq <= l_dn;
                    n_e  <= n_dn;
                end if;
            end if;
            if w_st = '1' then
                f_l  <= f_l + unsigned(resize(f_e, 15));
                l_s0 <= l_s0 + l_e;
                l_v  <= l_v + unsigned(resize(l_s0, 18));
                n_v  <= n_v + unsigned(resize(n_e, 11));
            end if;
            if w_go = '1' then
                f_c0 <= (others => '0');
                f_dq <= (others => '0');
                f_e  <= (others => '0');
                f_l  <= (others => '0');
                l_c0 <= (others => '0');
                l_dq <= (others => '0');
                l_e  <= (others => '0');
                l_s0 <= (others => '0');
                l_v  <= (others => '0');
                n_c0 <= (others => '0');
                n_e  <= (others => '0');
                n_v  <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The unit that writes. A row of the store (u_a), cell by cell from the left: the light of a finished row, u_m, above the threshold u_u ->
    -- its logarithm u_q in half steps -> the tail: u_run is the brighter of this light and of the tail so far, which loses u_dl a cell -> the brighter
    -- of that and of what is left in the store, which loses s_dti a field, and a step more when it is the cell's turn: four turns in
    -- every 2 x 2 cells, first the two on one diagonal, half a step later the others, which the smooth reading hides best. A tail comes to whole steps by
    -- the same turns (u_rr): cut off alike in all rows it would show upright bands.
    -- A row of the plan (u_b): in even cells the eight lights of its place are added up, in odd ones the sums become a logarithm (lights) and the
    -- difference to the last mean light (movement, which then fades by a fifth every 1/30 s). Small changes, the camera's noise, count for nothing.
    ---------------------------------------------------------------------------
    u_a  <= '1' when w_ja = '1' and w_k(13 downto 8) /= 0 and not (w_k(13) = '1' and (w_k(10) = '1' or w_k(9 downto 8) = 3)) else '0';    -- rows 2 .. 69
    u_b  <= '1' when w_jb = '1' and w_k(8 downto 7) = 3 and w_k(13 downto 9) /= 0 else '0';                            -- rows 7, 11 .. 71
    s_dti <= z_dt(10 downto 8);
    s_dec <= z_tg;
    u_hi <= '1' when w_jb = '1' and u_su(10 downto 8) /= 0 else '0';

    p_unit : process(clk)
        variable v_u  : unsigned(8 downto 0);
        variable v_s  : unsigned(7 downto 0);
        variable v_d  : signed(7 downto 0);
        variable v_a  : unsigned(7 downto 0);
        variable v_o  : unsigned(4 downto 0);
        variable v_lr : unsigned(8 downto 0);
        variable v_ro : std_logic_vector(8 downto 0);
        variable v_ct : unsigned(0 downto 0);
        variable v_rr : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            u_cl <= not h_rd;                                             -- (the lines coming in read r_mx first)
            if u_cl = '1' then
                u_m <= unsigned(s_mxq);
            end if;
            v_a := u_m;                                                   -- (above the scene's upper level nothing counts more)
            if u_m > s_hi then
                v_a := s_hi;
            end if;
            v_u := ('0' & v_a) - ('0' & s_y0);
            u_u <= v_u(7 downto 0);
            if v_u(8) = '1' or p_wt(2 downto 1) /= 3 then                  -- (nothing burns in during the first six fields after power-up)
                u_u <= (others => '0');
            end if;
            if w_jb = '1' then v_lr := s_lc2; else v_lr := s_lr; end if;
            v_ro := '0' & s_roq;
            v_ro(8) := u_hi and not s_roq(7);
            u_l <= f_s(v_lr) - f_s(unsigned(v_ro));
            if u_hi = '0' and s_roq = "11111111" then                      -- (the logarithm of nothing)
                u_l <= to_signed(255, 10);
            end if;
            u_q <= unsigned(u_l(6 downto 0));
            if u_l(9) = '1' then
                u_q <= (others => '0');
            elsif u_l(8 downto 7) /= "00" then
                u_q <= (others => '1');
            end if;

            -- a cell of the store
            -- (a tail loses an eighth more in every cell than in the one before, s_dtl in the first: so it stays bright for long and then ends, softly,
            -- instead of falling quickly at first and then never quite ending)
            u_nx <= ("00" & u_run) + u_dl(10 downto 2);
            if w_go = '1' then
                u_run <= (others => '1');
                u_dl  <= '0' & s_dtl;
            elsif w_b = 12 then
                u_tl <= '0';
                if u_nx < ("00" & u_q & "000") then
                    u_tl  <= '1';
                    u_run <= u_nx(9 downto 0);
                    u_dl  <= u_dl + u_dl(10 downto 3);
                else
                    u_run <= u_q & "000";
                    u_dl  <= '0' & s_dtl;
                end if;
            end if;
            u_ph <= unsigned(std_logic_vector'((e_r(0) xor w_c(0)) & e_r(0)));
            u_tn <= z_ac(7 downto 6) + u_ph;
            u_ct <= '0';
            if u_tn & z_ac(5 downto 0) < z_dt(7 downto 0) then
                u_ct <= '1';
            end if;
            v_ct(0) := u_ct;
            v_s  := ("0" & unsigned(s_chq) & "1") + ("0000" & s_dti & v_ct);
            u_sd <= v_s(7 downto 1);
            v_rr := ('0' & u_run) + ((u_ph and (1 downto 0 => u_tl)) & "00");
            u_rr <= v_rr(9 downto 4);
            if v_rr(10) = '1' then
                u_rr <= (others => '1');
            end if;
            if u_sd < ('0' & u_rr) then
                u_wd <= u_sd(5 downto 0);
            else
                u_wd <= u_rr;
            end if;
            u_we <= '0';
            u_pw <= '0';
            if w_b = 13 and e_cv = '1' then
                u_pw <= u_b and w_c(0);
            end if;
            if w_b = 14 and e_cv = '1' then
                u_we <= u_a;
            end if;

            -- the picture's darkest cell, and how many are brighter than s_hi
            if w_hi = '1' then
                u_min <= (others => '1');
                u_cnt <= (others => '0');
            elsif w_b = 8 and u_a = '1' and e_cv = '1' and (e_l and w_c(0)) = '0' then
                if u_m < u_min then
                    u_min <= u_m;
                end if;
                if u_m > s_hi and u_cnt(8) = '0' then
                    u_cnt <= u_cnt + 1;
                end if;
            end if;

            -- a cell of the plan
            u_tk <= u_tk(2 downto 1) & (w_b(0) and not w_b(4) and not w_c(0) and w_jb);
            if w_b = 0 and w_c(0) = '0' then
                u_sm <= (others => '0');
                u_su <= (others => '0');
            else
                if u_tk(2) = '1' then
                    u_sm <= u_sm + u_m;
                end if;
                if u_tk(3) = '1' then
                    u_su <= u_su + u_u;
                end if;
            end if;
            v_d := f_s(u_q) - f_s(unsigned(s_plq(15 downto 10)) & "0");
            if v_d(7 downto 2) = 0 or v_d(7 downto 1) = -1 then
                u_pd(15 downto 10) <= s_plq(15 downto 10);
            else
                u_pd(15 downto 10) <= std_logic_vector(u_q(6 downto 1));
            end if;
            u_dm <= f_s(u_sm(10 downto 3)) - f_s(unsigned(s_plq(5 downto 0)) & "10");
            v_a  := unsigned(u_dm(7 downto 0)) xor (7 downto 0 => u_dm(8));
            u_am <= v_a(4 downto 0);
            if v_a(7 downto 5) /= 0 then
                u_am <= (others => '1');
            end if;
            case to_integer(u_am) is
                when 0 | 1 | 2    => u_mc <= x"F";
                when 3            => u_mc <= x"B";
                when 4            => u_mc <= x"9";
                when 5            => u_mc <= x"7";
                when 6            => u_mc <= x"6";
                when 7            => u_mc <= x"5";
                when 8 | 9        => u_mc <= x"4";
                when 10 | 11 | 12 => u_mc <= x"3";
                when 13 | 14 | 15 => u_mc <= x"2";
                when others       => u_mc <= x"1";
            end case;
            v_ct(0) := s_dec;
            v_o := ("0" & unsigned(s_plq(9 downto 6))) + v_ct;
            if v_o(4) = '1' then
                v_o := "01111";
            end if;
            if u_mc < v_o(3 downto 0) then
                u_pd(9 downto 6) <= std_logic_vector(u_mc);
            else
                u_pd(9 downto 6) <= std_logic_vector(v_o(3 downto 0));
            end if;
            if u_mc = 15 then
                u_pd(5 downto 0) <= s_plq(5 downto 0);
            else
                u_pd(5 downto 0) <= std_logic_vector(u_sm(10 downto 5));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Out of register. Red is read r_dr x 2 pixels to the right, blue as far to the left; green waits 96 pixels for them. The distance shrinks toward
    -- the middle and grows again, by the same steps, so it ends as it began. The colour wheel has one tube: what stands still is in register there, and
    -- what moves comes apart, by its movement x 64 units, but by no more than the distance the three tubes have at this place and 26 units.
    ---------------------------------------------------------------------------
    p_reg3 : process(clk)
        variable v_p : unsigned(8 downto 0);
        variable v_m : std_logic;
        variable v_a : unsigned(8 downto 0);
        variable v_d : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            q_x <= not q_x;
            if w_go = '1' then
                q_x <= '0';                                               -- (cycle 40)
            end if;
            if w_go = '1' then
                w_in <= '0';
            elsif w_cs = '1' and w_lv = '1' then
                if w_c(6 downto 3) = 0 and w_c(2 downto 0) = 5 then
                    w_in <= '1';
                elsif (s_vc(1) = '0' and w_c(6) = '1' and w_c(0) = '1') or (s_vc(1) = '1' and w_c(5 downto 0) = 50) then
                    w_in <= '0';
                end if;
            end if;

            v_m := (w_c(5) and w_c(2)) or (s_vc(1) and w_c(4) and w_c(3) and w_c(2) and w_n(3));
            v_p := ('0' & r_dp) + s_dd;
            if w_go = '1' then
                w_up <= '0';
                r_dp <= (others => '0');
            elsif v_m = '1' and w_up = '0' then
                w_up <= '1';
                r_dp <= (others => '0');
            elsif w_st = '1' and w_n(0) = '1' and w_in = '1' then
                r_dp <= v_p(7 downto 0);
            end if;
            if w_dr = '1' then
                r_dr <= unsigned(c_a(5 downto 0));
            elsif w_st = '1' and w_n(0) = '1' and w_in = '1' and v_p(8) = '1' then
                r_dr <= r_dr + unsigned'((5 downto 1 => not w_up) & '1');
            end if;

            r_dm <= n_v(10 downto 5);
            r_dc <= r_dr + 13;
            if s_hd = '1' then                                            -- (5/8)
                r_dm <= ('0' & n_v(10 downto 6)) + n_v(10 downto 8);
                r_dc <= r_dr + 9;
            elsif s_sd = '1' then
                r_dm <= '0' & n_v(10 downto 6);
                r_dc <= r_dr + 6;
            end if;
            r_dd <= r_dr & '0';
            if s_whl = '1' then
                r_dd <= '0' & r_dm;
                if r_dc < r_dm(5 downto 1) then
                    r_dd <= r_dc & '0';
                end if;
            end if;
            v_d  := (r_dd(6 downto 1) & '1') + (r_dd(0) and s_x(0));       -- (steps of two; an odd one: red's turn and blue's differ, and r_hf)
            r_ds <= v_d(6 downto 1);
            r_hf <= r_hf(4 downto 0) & r_dd(0);
            r_dx <= ("00" & r_ds) xor (7 downto 0 => s_x(0));             -- red's turn, blue's turn
            -- 133
            v_a  := ((s_x(8 downto 5) - 3) & s_x(4 downto 1) & '1') + (r_dx & '1');
            r_ad <= v_a(8 downto 1) & not s_x(0);
            if s_x(11 downto 8) = 0 and (v_a(8 downto 5) = 0 or v_a(8 downto 6) = 7) then
                r_ad(8 downto 1) <= "00010000";                           -- never before the line's first pixels
            end if;
        end if;
    end process;

    -- green: 96 pixels back; the output begins two pixels early, and there it finds the line's first two
    s_gra <= "0010000" & s_x(0) when s_x(11 downto 7) = 0 else (s_x(7 downto 5) - 3) & s_x(4 downto 0);

    p_rrb : process(clk)
    begin
        if rising_edge(clk) then
            r_rb(to_integer(s_x(8 downto 0))) <= std_logic_vector(c_rq);
            s_rbq <= r_rb(to_integer(r_ad));
        end if;
    end process;

    p_rgr : process(clk)
    begin
        if rising_edge(clk) then
            r_gr(to_integer(s_x(7 downto 0))) <= std_logic_vector(c_gq) & std_logic_vector(v_v);
            s_grq <= r_gr(to_integer(s_gra));
        end if;
    end process;

    -- the tone curves, the tubes' colours: written by the processor between the lines
    p_rtg : process(clk)
    begin
        if rising_edge(clk) then
            if t_we(0) = '1' then
                r_tg(to_integer('0' & t_a(7 downto 0))) <= t_d(7 downto 0);
            end if;
            s_tgq <= r_tg(to_integer('0' & unsigned(s_grq(15 downto 8))));
        end if;
    end process;

    p_rtr : process(clk)
    begin
        if rising_edge(clk) then
            if t_we(1) = '1' then
                r_tr(to_integer(t_a(7 downto 0))) <= t_d;
            end if;
            s_trq <= r_tr(to_integer(unsigned(s_rbq)));
        end if;
    end process;

    p_rug : process(clk)
    begin
        if rising_edge(clk) then
            if t_we(2) = '1' then
                r_ug(to_integer(t_a(7 downto 0))) <= t_d;
            end if;
            s_ugq <= r_ug(to_integer(f_v(17 downto 10)));
        end if;
    end process;

    p_rur : process(clk)
    begin
        if rising_edge(clk) then
            if t_we(3) = '1' then
                r_ur(to_integer(t_a(8 downto 0))) <= t_d(7 downto 0);
            end if;
            s_urq <= r_ur(to_integer((not q_x) & f_v(17 downto 10)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- A pixel. n = how much of the picture the black ring leaves (127 = all), a = the picture after its tone curve, t = 1 - the tail's light, both 0 .. 1,
    -- v = the brightness of this place:   picture = v - (t v) (1 - a n).   Green for every pixel, red for the even ones, blue for the odd ones.
    -- Then their light and colour from green and the two differences r = red - green, b = blue - green:
    --    Y = G + (5 r + 2 b) / 16      Cr = 5/8 r - 3/32 b      Cb = 5/8 b - 3/16 r       (white is 703 of 1023 here, colour stays at full strength)
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_p : signed(16 downto 0);
        variable v_5 : signed(11 downto 0);
        variable v_3u : unsigned(12 downto 0);
        variable v_3t : unsigned(2 downto 0);
        variable v_o : signed(8 downto 0);
        variable v_y, v_1, v_2, v_2s, v_3 : signed(15 downto 0);
        variable v_c : signed(10 downto 0);
        variable v_a, v_w : unsigned(8 downto 0);
        variable v_k : unsigned(6 downto 0);
        variable v_e : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            p_v  <= unsigned(s_grq(7 downto 0));
            p_v2 <= p_v - 2;                                              -- (moved on beside t v: both from one place, or black is not black at the left)
            p_v3 <= p_v2;
            p_v4 <= p_v3;
            p_v5 <= p_v4;
            p_ls <= f_s(l_v(17 downto 10)) - f_s("000" & f_v(17 downto 13));
            if s_x(1 downto 0) = 2 then
                p_hn <= p_hz;
                p_hd <= f_s(p_hz) - f_s(p_hn);
            end if;
            if w_in = '0' then
                p_hv <= p_hn & "00";
            else
                p_hv <= p_hv + unsigned(resize(p_hd, 10));
            end if;
            -- 136
            p_g0 <= unsigned(s_tgq);
            p_d  <= resize(p_ls, 10) - resize(f_s(p_hv(9 downto 2)), 10);
            if q_x = '1' then
                p_r0 <= unsigned(s_trq(7 downto 0));
            else
                p_r0 <= unsigned(s_trq(15 downto 8));
            end if;
            -- 137
            p_rz <= p_r0;
            p_ry <= p_rz;
            v_e  := p_r0;
            if r_hf(5) = '1' then
                v_e := p_ry;                                              -- (half a step of the distance: the mean with the one before)
            end if;
            if s_bw = '1' then
                v_e := p_g0;                                              -- (black and white: the picture and its double, one for all three)
            end if;
            v_a  := ('0' & v_e) + ('0' & p_r0);
            p_g1 <= p_g0;
            p_r1 <= v_a(8 downto 1);
            if s_bw = '1' then
                -- a cool tint where it is neither black nor white: red less 1/16, blue more by 1/8 of k = min(a, 1 - a)
                v_k := v_a(7 downto 1) xor (6 downto 0 => v_a(8));
                if q_x = '0' then
                    v_w := not ("00000" & v_k(6 downto 4)) & '1';
                else
                    v_w := "0000" & v_k(6 downto 3) & '0';
                end if;
                v_w  := (v_a(8 downto 1) & '1') + v_w;
                p_g1 <= v_a(8 downto 1);
                p_r1 <= v_w(8 downto 1);
            end if;
            p_n  <= not unsigned(p_d(6 downto 0));
            if p_d(9) = '1' then
                p_n <= (others => '1');
            elsif p_d(8 downto 7) /= "00" or p_d(6 downto 4) = "111" then
                p_n <= "0001111";
            end if;
            -- 138, 139: 1 - a n
            p_ga <= f_mul(f_s(p_g1), p_n(2 downto 0));
            p_gb <= f_mul(f_s(p_g1), p_n(6 downto 3));
            p_ra <= f_mul(f_s(p_r1), p_n(2 downto 0));
            p_rb <= f_mul(f_s(p_r1), p_n(6 downto 3));
            v_p  := resize(p_ga, 17) + shift_left(resize(p_gb, 17), 3);
            p_gu <= not unsigned(v_p(14 downto 7));
            v_p  := resize(p_ra, 17) + shift_left(resize(p_rb, 17), 3);
            p_ru <= not unsigned(v_p(14 downto 7));
            -- t v (from 137 to 140; it changes slowly)
            p_ig  <= unsigned(s_ugq(7 downto 0));
            p_ir  <= unsigned(s_urq);
            p_tga <= f_mul(f_s(p_ig), p_v(3 downto 0));
            p_tgb <= f_mul(f_s(p_ig), p_v(7 downto 4));
            p_tra <= f_mul(f_s(p_ir), p_v(3 downto 0));
            p_trb <= f_mul(f_s(p_ir), p_v(7 downto 4));
            v_p   := resize(p_tga, 17) + shift_left(resize(p_tgb, 17), 4);
            p_tg  <= unsigned(v_p(15 downto 8));
            v_p   := resize(p_tra, 17) + shift_left(resize(p_trb, 17), 4);
            p_tr  <= unsigned(v_p(15 downto 8));
            -- 140, 141
            p_ha <= f_mul(f_s(p_tg), p_gu(3 downto 0));
            p_hb <= f_mul(f_s(p_tg), p_gu(7 downto 4));
            p_sa <= f_mul(f_s(p_tr), p_ru(3 downto 0));
            p_sb <= f_mul(f_s(p_tr), p_ru(7 downto 4));
            v_p  := resize(p_ha, 17) + shift_left(resize(p_hb, 17), 4);
            p_pg <= unsigned(v_p(15 downto 6));
            v_p  := resize(p_sa, 17) + shift_left(resize(p_sb, 17), 4);
            p_pr <= unsigned(v_p(15 downto 6));
            -- 142
            p_eg <= f_s(p_v5 & "00") - f_s(p_pg);
            p_er <= f_s(p_v5 & "00") - f_s(p_pr);
            -- 143
            p_c   <= p_er - p_eg;
            p_eg1 <= p_eg;
            p_eg2 <= p_eg1;
            p_eg3 <= p_eg2;
            -- 144: 5 x
            v_5  := resize(p_c, 12) + shift_left(resize(p_c, 12), 2);
            p_c5 <= p_c(10) & v_5;
            p_c1 <= p_c;
            v_3u := "00" & (not p_c(10)) & unsigned(p_c(9 downto 0));       -- (3 x, with 1024 added before and 3 x 1024 taken off after)
            p_c3 <= v_3u + (v_3u(11 downto 0) & '0');
            v_3t := p_c3(12 downto 10) - 3;
            p_c4(12 downto 10) <= signed(v_3t);
            p_c4(9 downto 0)   <= signed(p_c3(9 downto 0));
            -- 145: colour (the other difference from the pixel before)
            if q_x = '0' then
                v_c := resize(shift_right(p_c4, 5), 11);
                p_w <= p_c5;
            else
                v_c := resize(shift_right(p_c4, 4), 11);
                p_w <= resize(p_c1 & '0', 13);
            end if;
            s_ec <= p_c5(12 downto 3) - v_c(9 downto 0);
            p_w1 <= p_w;
            -- 146: light, three numbers in one sum
            v_1  := resize(p_eg3, 12) & "0000";
            v_2  := resize(p_w, 16);
            v_3  := resize(p_w1, 16);
            v_2s := v_1 xor v_2 xor v_3;
            v_3  := (v_1 and v_2) or (v_1 and v_3) or (v_2 and v_3);
            v_y  := v_2s + (v_3(14 downto 0) & '1');
            s_ey <= unsigned(v_y(13 downto 4));
            if v_y(15) = '1' then
                s_ey <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The processor. Four clocks an instruction: address of the instruction, instruction, address of the number, number; it is used in the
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
    c_ng    <= c_ir(13) and not c_ir(15) and not c_ir(14);                -- sub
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
                when 6      => c_in <= w_in & "000" & x"000";                  -- the pixels of a line are on their way out
                when 8      => c_in <= s_av(40) & "000" & x"000";              -- a line is coming in
                when 9      => c_in <= w_vb & "000" & x"000";                  -- the store's last rows are being written
                when 10     => c_in <= x"0" & s_sw(0) & '0' & s_sw(0) & '0' & x"0" & "000" & s_sw(1);    -- S7, S8
                when 11     => c_in <= x"000" & "00" & s_vc;
                when 12     => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 13     => c_in <= '0' & std_logic_vector(u_min) & "0000000";
                when 14     => c_in <= x"0" & "0" & std_logic_vector(u_cnt) & "00";
                when others => c_in <= "0000" & std_logic_vector(k_dl) & "000000";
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
            if c_ph = 3 then
                c_m <= v_m xor (15 downto 0 => c_ng);
            end if;

            -- the accumulator (add / sub / ld, a multiplication's adds; its shifts and shr's)
            v_s := (c_a & '1') + (resize(signed(c_m), 17) & c_ng);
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
    w_x    <= c_ow and c_ir(8) and c_ir(4);
    w_fc   <= c_ow and c_ir(8) and c_ir(3);
    w_nc   <= c_ow and c_ir(8) and c_ir(2);
    w_kcu  <= c_ow and c_ir(8) and c_ir(1);
    w_kcv  <= c_ow and c_ir(8) and c_ir(0);
    w_dr   <= c_ow and c_ir(7) and c_ir(4);
    w_dd   <= c_ow and c_ir(7) and c_ir(3);
    w_lx   <= c_ow and c_ir(7) and c_ir(2) and c_xr(0);
    w_ly   <= c_ow and c_ir(7) and c_ir(2) and not c_xr(0);
    w_y0   <= c_ow and c_ir(7) and c_ir(1);
    w_lr   <= c_ow and c_ir(7) and c_ir(0);
    w_lc   <= c_ow and c_ir(6) and c_ir(4);
    w_dl   <= c_ow and c_ir(6) and c_ir(3);
    w_dt   <= c_ow and c_ir(6) and c_ir(2);
    w_hi   <= c_ow and c_ir(6) and c_ir(1);
    w_ta   <= c_ow and c_ir(6) and c_ir(0);
    w_gq   <= c_ow and c_ir(5) and c_ir(4);
    w_sl   <= c_ow and c_ir(5) and c_ir(1);
    w_t(0) <= c_ow and c_ir(5) and c_ir(3);
    w_t(1) <= c_ow and c_ir(5) and c_ir(2);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x   = '1' then c_xr  <= std_logic_vector(c_a(4 downto 0)); end if;
            if w_fc  = '1' then s_fc  <= unsigned(c_a(12 downto 0)); end if;
            if w_nc  = '1' then
                s_nc <= '0' & not unsigned(c_a(14 downto 9));
                if c_a(14 downto 9) = 0 then
                    s_nc <= "1000000";
                end if;
            end if;
            if w_kcu = '1' then s_kcu <= unsigned(c_a(6 downto 0)); s_bw <= c_a(7); s_whl <= c_a(8); end if;
            if w_kcv = '1' then s_kcv <= unsigned(c_a(6 downto 0)); end if;
            if w_dd  = '1' then s_dd  <= unsigned(c_a(5 downto 0)); end if;
            if w_y0  = '1' then s_y0  <= unsigned(c_a(7 downto 0)); end if;
            if w_lr  = '1' then s_lr  <= unsigned(c_a(8 downto 0)); end if;
            if w_lc  = '1' then s_lc2 <= unsigned(c_a(8 downto 0)); end if;
            if w_dl  = '1' then s_dtl <= unsigned(c_a(9 downto 0)); end if;
            if w_hi  = '1' then s_hi  <= unsigned(c_a(7 downto 0)); end if;
            if w_sl  = '1' then s_hw  <= unsigned(c_a(9 downto 2)); end if;
            if w_ta  = '1' then t_a   <= unsigned(c_a(8 downto 0)); t_s <= std_logic_vector(c_a(10 downto 9)); end if;
            if w_gq  = '1' then
                s_gq <= unsigned(c_a(11 downto 4)) or (7 downto 0 => c_a(12) or c_a(13) or c_a(14));
            end if;
            t_we <= "0000";
            if (w_t(0) or w_t(1)) = '1' then
                t_d <= std_logic_vector(c_a(7 downto 0)) & std_logic_vector(c_a(7 downto 0));
            end if;
            t_we(0) <= w_t(0) and not t_s(1);
            t_we(1) <= w_t(1) and not t_s(1);
            t_we(2) <= w_t(0) and t_s(1) and not t_s(0);
            t_we(3) <= w_t(0) and t_s(1) and t_s(0);

            -- What the store loses in a field, 1/256 steps (the processor's number is for 1/30 s): whole steps for everyone, the rest as one step now and
            -- then, for the four of every 2 x 2 cells by turns (p_unit): whenever the running sum z_ac, for each of them a quarter further, goes over a
            -- whole one.
            if w_dt = '1' then
                z_dt <= unsigned(c_a(10 downto 0));
                if s_slow = '0' then                                     -- (50 / 60 fields a second)
                    z_dt <= '0' & unsigned(c_a(10 downto 1));
                end if;
                z_tg <= s_slow or not z_tg;                              -- (movement: every other field)
            end if;
            z_go <= w_dt;
            if z_go = '1' then
                z_ac <= z_ac + z_dt(7 downto 0);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Syncs and h_q wait in a ring (r_sy), a word every two clocks, and are read by turns: syncs 144 clocks back, h_q 90; avid comes from the walk
    ---------------------------------------------------------------------------
    s_sya <= s_wp(7 downto 1) - 72 when s_wp(0) = '0' else s_wp(7 downto 1) - 45;

    p_syn : process(clk)
    begin
        if rising_edge(clk) then
            s_wp  <= s_wp + 1;
            s_syp <= s2_vs & s2_hs;
            if s_wp(0) = '1' then
                r_sy(to_integer('0' & s_wp(7 downto 1))) <= x"0" & std_logic_vector(h_q) & s_syp & s2_vs & s2_hs;
            end if;
            s_syq <= r_sy(to_integer('0' & s_sya));
            if s_wp(0) = '1' then
                s_syo <= s_syq(3 downto 2);
                s_syh <= s_syq(1 downto 0);
            else
                s_syo <= s_syh;
                p_hz  <= unsigned(s_syq(11 downto 4));
            end if;
            p_av <= p_av(146 downto 137) & w_in;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: [1 2 1] / 4 (colour among its own kind: Cr in even pixels, Cb in odd ones), the first and last pixels their own neighbours; S9 turns
    -- it round; black / neutral outside the line
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s  : unsigned(11 downto 0);
        variable v_c  : signed(11 downto 0);
        variable v_n  : std_logic_vector(9 downto 0);
        variable v_a, v_b : std_logic_vector(9 downto 0);
    begin
        if rising_edge(clk) then
            -- light, C_E = 144
            if p_av(144) = '1' then                                       -- (outside the line the last pixel stays)
                s_oy0 <= s_ey;
            end if;
            s_oy1 <= s_oy0;
            v_s   := resize(s_oy0, 12) + resize(s_oy1 & '1', 12) + resize(s_oy2, 12);
            s_oyf <= v_s(11 downto 2);
            if p_av(146) = '0' then
                s_oy2 <= s_oy0;
            else
                s_oy2 <= s_oy1;
            end if;
            -- colour
            if p_av(143) = '1' then s_oc0 <= s_ec; else s_oc0 <= s_oc1; end if;
            s_oc1 <= s_oc0;
            s_oc2 <= s_oc1;
            s_oc3 <= s_oc2;
            if p_av(147) = '0' then s_oc4 <= s_oc1; else s_oc4 <= s_oc3; end if;
            v_c   := resize(s_oc0, 12) + resize(s_oc2 & '1', 12) + resize(s_oc4, 12);
            s_ocf <= v_c(11 downto 2);
            s_och <= s_ocf;
            if p_av(147) = '0' then s_och <= s_oc1; end if;               -- (the first pixel takes its other part from the second)

            -- C_LAT (inside the program U is Cb and V is Cr; the hardware has them the other way round)
            v_n := std_logic_vector(s_oyf) xor (9 downto 0 => s_sw(2));
            if s_sw(2) = '1' then
                s_out.y <= std_logic_vector(unsigned(v_n(9 downto 8)) - 1) & v_n(7 downto 0);     -- 767 - y
            else
                s_out.y <= std_logic_vector(unsigned(v_n(9 downto 6)) + 1) & v_n(5 downto 0);
            end if;
            v_a := (not s_ocf(9)) & std_logic_vector(s_ocf(8 downto 0));
            v_b := (not s_och(9)) & std_logic_vector(s_och(8 downto 0));
            v_a := v_a xor (9 downto 0 => s_sw(2));
            v_b := v_b xor (9 downto 0 => s_sw(2));
            if q_x = '1' then
                s_out.u <= v_a;
                s_out.v <= v_b;
            else
                s_out.u <= v_b;
                s_out.v <= v_a;
            end if;
            if s_fld = '1' and p_wt /= 7 then                             -- black for the first seven fields, till all tables are there
                p_wt <= p_wt + 1;
            end if;
            if p_av(147) = '0' or p_wt /= 7 then
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= p_av(147);
            s_out.field_n <= s2_fn;
            s_out.vsync_n <= s_syo(1);
            s_out.hsync_n <= s_syo(0);
        end if;
    end process;

    data_out <= s_out;

end architecture;
