-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Interferogram
-- Author:              czartroniks
--
-- The picture now, compared with a moment that is remembered, as in a double-exposed hologram: what has changed fills with rings
-- of colour, one ring for each step of difference, and what has not stays a quiet photograph. The moment is a small, soft picture
-- of 80 x 45 cells that follows the camera slowly, or stands still when it is held. The difference of a cell, on a scale that
-- grows ever slower, is the height of a smooth map; the rings are lines of equal height on it.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch, source, field start s_fld, counters
--   p_osc     the built-in picture for S11 = Osc: three smooth travelling waves, clipped into soft lights
--   p_dly     the picture's light, avid and syncs wait for the rings
--   p_cam     K6: the light of the picture fades to one grey
--   p_cell    the cell clock, and the two lines counted down the screen: one for the cells coming in, one for the map on its way out
--   p_cap     80 x 45 cells: 8 x 8 samples each
--   p_own     the program's own scene, five soft lights that drift to and fro: what the cells fade to with K6
--   p_pas     two passes a row of cells. A: two one-pole steps down, one across. B: one step back across, camera strength, and the
--             moment's step toward the picture. Between them, in clocks of its own: a column of the map x the walk's gain
--   p_mom     the remembered moment (ten bits a cell) and the map: the difference on its scale
--   p_cpu     a tiny processor for everything that happens once a field: times, laws of the knobs, the two palettes. Its program is
--             in this file, in the lines that start with "--|"; the table below them (r_pm) is made from those lines
--   p_red     the map worked out for the next line, a column at a time (quadratic B-spline), and how fast it changes downward
--   p_walk    the same along the line, as phase: the number of rings, and rings a pixel, at every pixel; whole numbers, exact
--   p_ring    straight fringes and flow added, the place in the ring, its colour, how much of it shows; rings finer than the pixels
--             can carry melt into their average
--   p_rom     a ring's profile (four kinds), and the sets of colours
--   p_grd     the light of the picture in 128 steps; in the laser sets a fixed grain
--   p_pal, p_gpl   the palettes: 64 colours round the wheel (a second half for what got darker), 128 steps of ground
--   p_mix     ground x its share + ring x its share + white
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it; "eN_" in a name means the same.
--
--   t4  s4_y, s4_oy     t5  s5_y; s_x = the pixel's number
--   t13 d_v, d_s        phase = d_r0 + d_v / 2^10 in 1/256 ring (one ring = 2^18 of d_v on every raster), d_s = its slope across
--   t14 phase, slope    t15 its size, which way, how fine    t16 + fringes, flow    t17 place in the ring, colour    t18 profile
--   t19 (C_P) l_y       the live light, 10-bit code (black 64, white 940)
--   t20 .. t22 melt     t23 x how much shows    t23 the colour of ring and ground from their palettes    t24 white core, ground's share
--   t25 .. t27 products, sums     t28 (C_E) s_ey, s_eu, s_ev     C_E + 4 = 32 = data_out
--
-- Cells are 24 pixels at 1080 lines, 16 at 720, 9 at SD; 48 rows are kept (three below the picture, for the smoothing).
-- A row of cells is finished when the row below it has come in, and only then written: the lines being drawn never use a half-new
-- map. It is one field old when it is drawn (from an interlaced source: the mean of the last two), and lies exactly on the picture.
-- Brightness of a cell: 12 bits, four times the 10-bit code. A change of 1.0 is 3,504 of them; the first 42 count as nothing (86 at
-- 480i and 576i, where a cell has fewer samples and more noise).


library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture interferogram of program_top is

    constant C_P   : natural := 19;            -- the stage of l_y
    constant C_E   : natural := 28;            -- the engine's last stage
    constant C_LAT : natural := C_E + 4;       -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)
    constant C_PB  : natural := 10;            -- bits of the map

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

    -- a square from its two halves
    function f_sq9(a : unsigned(8 downto 0)) return unsigned is
        type t_h is array (0 to 15) of unsigned(7 downto 0);
        type t_l is array (0 to 31) of unsigned(9 downto 0);
        variable h : t_h;
        variable l : t_l;
        variable m : unsigned(9 downto 0);
    begin
        for i in 0 to 15 loop
            h(i) := to_unsigned(i * i, 8);
        end loop;
        for i in 0 to 31 loop
            l(i) := to_unsigned(i * i, 10);
        end loop;
        m := unsigned(f_mul(f_s(a(4 downto 0)), a(8 downto 5)));
        return (h(to_integer(a(8 downto 5))) & l(to_integer(a(4 downto 0)))) + (resize(m, 12) & "000000");
    end function;

    -- 128 (log2(1 + m) - m) for m = 0 .. 31 / 32: what a straight piece between two octaves is short of
    function f_log(m : unsigned(4 downto 0)) return unsigned is
        type t_lg is array (0 to 31) of unsigned(3 downto 0);
        variable r : t_lg;
        variable x : real;
    begin
        for i in 0 to 31 loop
            x := (real(i) + 0.5) / 32.0;
            r(i) := to_unsigned(integer(round(128.0 * (log2(1.0 + x) - x))), 4);
        end loop;
        return r(to_integer(m));
    end function;

    -- how much of the ring shows, 0 .. 31, for n = 0 .. 63 / 64 of a ring: none below 0.12, all from 0.55 on
    function f_amt(n : unsigned(5 downto 0)) return unsigned is
        type t_am is array (0 to 63) of unsigned(4 downto 0);
        variable r : t_am;
        variable x : real;
    begin
        for i in 0 to 63 loop
            x := ((real(i) + 0.5) / 64.0 - 0.12) / 0.43;
            if x < 0.0 then x := 0.0; end if;
            if x > 1.0 then x := 1.0; end if;
            r(i) := to_unsigned(integer(round(31.0 * x * x * (3.0 - 2.0 * x))), 5);
        end loop;
        return r(to_integer(n));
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

    -- the place of a cell in a map of 48 rows of 80: the last 16 columns lie behind row 47
    function f_ma(r : unsigned(5 downto 0); c : unsigned(6 downto 0)) return unsigned is
    begin
        if c(6) = '1' then
            return "11" & r & c(3 downto 0);
        end if;
        return r & c(5 downto 0);
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_map  is array (0 to 4095) of std_logic_vector(C_PB - 1 downto 0);
    type t_mom  is array (0 to 4095) of std_logic_vector(9 downto 0);
    constant C_PMA : natural := 9;                                                       -- the processor's memory: 2 ** C_PMA words
    type t_pm   is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    -- the eight sets of colours, a byte each: light of entry e at e, Cb at e + 83, Cr at e + 166 (128 = none).
    --   a set of rings, 11 entries: six colours and the first once more, the ground's dark and light end, what darker and lighter are drawn toward
    --   (light 176, colour 149 = 1; the ground 264 and 223). Laser and Argon, 0 .. 14: black, the light's three colours; + 9 darker, + 10 lighter.
    --   248 .. 255: where each set begins
    type t_i256 is array (0 to 255) of natural range 0 to 255;
    constant C_COL : t_i256 := (
          0,  31,  91, 208,   0,  38, 132, 240,   0,   0, 179,   0,   0,   0, 242,  68,
        115, 145,  98,  78,  66,  68,   6, 212,  58,  90,  92, 143, 105,  64,  90, 118,
         92,   9, 183,  56, 110, 173, 136,  81,  37, 108, 159, 173,   4, 157,  42, 163,
        158, 118,  77,  40,  88, 135, 158,   5, 155,  42, 143,  95, 133, 162, 140, 101,
        105,  95,   9, 215,  92, 118, 176, 166, 176, 160, 176, 168, 176,   0, 159, 176,
        176,   0,   0, 128, 114,  90, 100, 128, 123, 118, 120, 128, 128,  93, 128, 128,
        128, 114, 115,  73,  59, 113, 175, 180, 115, 130, 141, 184,  90,  94,  97, 133,
        161, 151, 116,  94, 127, 122, 159,  97, 130, 147, 174, 168, 155, 136, 130, 132,
        148, 174, 134, 100,  82,  94, 114,  86,  84, 100, 127, 117, 116,  86, 135, 130,
        103, 130, 164, 162, 135, 132, 136, 168, 129, 128, 128, 128, 128, 128, 128, 128,
        128, 128, 128, 128,   0,   0, 128, 166, 213, 162, 128, 107,  54, 103, 128, 128,
        190, 128, 128, 128,  88, 193, 165, 137,  69,  81, 155, 193, 127, 123, 104, 180,
        156, 142, 158, 129,  93, 103, 156, 129, 132, 118, 155, 126, 103,  97, 113,  93,
        116, 126, 127, 118, 110, 119, 139, 163, 188, 174, 175, 152, 139, 130, 140, 176,
        148, 177, 154, 136,  97, 100, 145, 177, 129, 133, 113, 163, 128, 128, 128, 128,
        128, 128, 128, 128, 128, 128, 128,   0,  15,   0,   4,  26,  37,  48,  59,  70);

    -- the low byte: one ring from its dark edge (0) to its middle (63). Bands, lines (192 = the colour as it is, more = toward white);
    -- laser light: how much is cut out of it, bands, lines
    function f_rom return t_r16 is
        variable r : t_r16;
        variable c, p : real;
    begin
        for i in 0 to 255 loop
            c := 0.5 - 0.5 * cos(MATH_2_PI * real(2 * (i mod 64) + 1) / 256.0);
            case i / 64 is
                when 0      => p := 192.0 * (0.06 + c ** 0.7);
                when 1      => p := 192.0 * 1.3 * c ** 6;
                when 2      => p := 243.2 * c;
                when others => p := 243.2 * c ** 5;
            end case;
            r(i) := std_logic_vector(to_unsigned(C_COL(i), 8) & to_unsigned(integer(round(p)), 8));
        end loop;
        return r;
    end function;

    constant C_ROM : t_r16 := f_rom;

    signal r_ca  : t_r16  := (others => (others => '0'));   -- a cell row's running sums; the two states of the steps down (f_th)
    signal r_cb  : t_r16  := (others => (others => '0'));   -- the map on this line and the next, two banks of 80; the row between the passes (f_th)
    signal r_mp  : t_map  := (others => "1000000000");      -- the map (f_ma): how much has changed, 512 = nothing
    signal r_mo  : t_mom  := (others => (others => '0'));   -- the remembered moment (f_ma); from 3840 on: how steep the map is down the screen, two banks
    signal r_pl  : t_r16  := (others => x"0080");           -- the rings' colours: light, Cb or Cr (128 = none)
    signal r_gd  : t_r16  := (others => x"0080");           -- the ground's
    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536;  shr n;  jmp, jn (a < 0), jp (a >= 0);  <name an input, >name an output
    --
    --| .in  k1 0
    --| .in  k5 4
    --| .in  w 8                 ; negative while the nine lines of their own run
    --| .in  s10 9               ; 1 = one set of colours, 0 = two
    --| .in  cls 10              ; 0 = 1080 lines, 1 = 720, 2 = 576, 3 = 480
    --| .in  ft 11               ; sixtieths of a second in a field: 1 or 2
    --| .in  il 12               ; 16384, interlaced 32767
    --| .in  cb 13               ; a byte of the colour table x 128, + 64
    --| .out x 8 4
    --| .out b 8 0
    --| .out ro 7 4
    --| .out nc 7 2
    --| .out fc 7 1
    --| .out gk 8 3
    --| .out g0 8 2
    --| .out gy 8 1
    --| .out m 7 0
    --| .out th 6 4
    --| .out dx 6 3
    --| .out dy 6 2
    --| .out fl 6 1
    --| .out ph 6 0
    --| .out adr 5 4             ; the upper byte: a place in the colour table or in a palette; bit 0: the ground's
    --| .out py 5 3
    --| .out pd 5 2
    --| .out las 5 0
    --|
    --| ; time in sixtieths of a second
    --| start:  ld   fc
    --|         add  <ft
    --|         st   fc
    --|         st   >fc
    --|
    --| ; knobs, 32 a count: a held one follows once it is 4 or more counts away. h = K1 K2 K3 K4 K5 K6 S7 (sign) P12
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
    --| ; smoothing: r = one over the step, 32768 = 1; it runs evenly with K5, 1.02 .. 1.91. K5 glides
    --|         ld   h5
    --|         sub  e5
    --|         shr  2
    --|         add  e5
    --|         st   e5
    --|         ld   sm1
    --|         mul  e5
    --|         st   >ro                 ; the steps down leave the map 2 (1/step - 1) rows low: it is read that much further down
    --|         add  sm0
    --| ; y = 2^30 / r: one step of Newton's a field, y (2 - r y)
    --|         mul  y
    --|         st   t
    --|         ld   c7fff
    --|         sub  t
    --|         mul  y
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   y
    --|         st   >b
    --|         ld   c7fff               ; 64 - camera strength
    --|         sub  h6
    --|         add  c256
    --|         st   >nc
    --|
    --| ; er = 2 ^ -z, 32768 = 1: how short the memory is (K1, 80 to 1), how many rings (P12, 60 .. 2.2; it glides)
    --|         ld   h
    --|         st   gl
    --|         ld   c7fe0
    --|         sub  h5+3
    --|         sub  gl+1
    --|         shr  3
    --|         add  gl+1
    --|         st   gl+1
    --|         ld   one
    --| ex:     st   xv
    --|         st   >x
    --|         ld   gl[b]               ; x = 1 - a gl + b gl^2, then its 8th power
    --|         mul  xa[b]
    --|         add  xb[b]
    --|         mul  gl[b]
    --|         st   t
    --|         ld   c7fff
    --|         sub  t
    --|         sub  t
    --|         st   t
    --|         mul  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         mul  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         mul  t
    --|         st   t
    --|         add  t
    --|         st   er[b]
    --|         ld   xv
    --|         sub  one
    --|         jp   ex
    --|
    --| ; the map's step -> phase: along the line, at its start, and the slope down
    --|         ld   <cls
    --|         st   >x
    --|         ld   er+1
    --|         add  er+1
    --|         st   u
    --|         mul  gkc[x]
    --|         st   >gk
    --|         ld   u
    --|         mul  cg0
    --|         st   >g0
    --|         ld   u
    --|         mul  gyc[x]
    --|         mul  <il
    --|         st   >gy
    --|
    --| ; flow (K2): nothing in the middle, then a (.32 + .68 a), up to 3.2 rings a second
    --|         ld   h+1
    --|         sub  c4000
    --|         st   s
    --|         jp   fl1
    --|         ld   zero
    --|         sub  s
    --| fl1:    sub  c983
    --|         jp   fl2
    --|         ld   zero
    --| fl2:    st   u
    --|         mul  cfa
    --|         add  cfb
    --|         mul  u
    --|         st   fs
    --|         ld   s
    --|         jp   fl3
    --|         ld   zero
    --|         sub  fs
    --|         st   fs
    --|
    --| ; fringes (K3, it glides): k^1.5 = k (.25 + k - .25 k^2); none below 1 %
    --| fl3:    ld   h+2
    --|         sub  e3
    --|         shr  3
    --|         add  e3
    --|         st   e3
    --|         mul  e3
    --|         shr  1
    --|         st   t
    --|         ld   c8192
    --|         add  e3
    --|         sub  t
    --|         mul  e3
    --|         shr  1
    --|         add  c190
    --|         st   t
    --|         ld   e3
    --|         sub  c328
    --|         jp   fr1
    --|         ld   zero
    --|         st   t
    --| fr1:    ld   t
    --|         mul  dxc[x]
    --|         st   >dx
    --|         ld   t
    --|         mul  dyc[x]
    --|         mul  <il
    --|         st   >dy
    --|
    --| ; the set of colours (K4): where it begins; lb = -1: laser light, 0: not
    --|         ld   h+3
    --|         shr  4
    --|         add  cf800
    --|         st   >adr
    --|         ld   <cb
    --|         st   t
    --|         add  t
    --|         sub  c128
    --|         st   bs
    --|         sub  c3840
    --|         st   >las
    --|         shr  15
    --|         st   lb
    --|
    --| ; what goes by time, once for every sixtieth of a second
    --|         ld   tm
    --|         shr  7
    --|         st   mo
    --|         ld   <ft
    --|         sub  one
    --| tick:   st   n
    --|         ld   er                  ; the memory's step x 64 x 1024
    --|         mul  c5556
    --|         add  tm
    --|         st   tm
    --|         ld   fl
    --|         add  fs
    --|         st   fl
    --|         ld   three
    --| wv:     st   xv
    --|         st   >x
    --|         ld   wp[x]               ; the eight phases of its own lights
    --|         add  ws[x]
    --|         st   wp[x]
    --|         ld   wq[x]
    --|         add  wr[x]
    --|         st   wq[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   wv
    --|
    --| ; the palettes, a few places at a time: first the rings' colours, then the ground's
    --|         ld   cit
    --| item:   st   i
    --|         ld   lb
    --|         st   >x
    --|         ld   i
    --|         sub  cgi
    --|         jn   gnd
    --|         ld   ha                  ; 128 places: 64 round the six colours for what got lighter, 64 for darker
    --|         add  c512
    --|         st   ha
    --|         st   wa
    --|         mul  kn[b]
    --|         st   t
    --|         sub  c1536
    --|         jp   hu1
    --|         ld   t
    --| hu1:    add  bs
    --|         st   ix+2
    --|         add  ka[b]
    --|         st   ix+1
    --|         ld   ha
    --|         shr  7
    --|         add  c2560
    --|         add  bs
    --|         st   ix
    --|         ld   <s10
    --|         st   le
    --|         ld   hf                  ; between two colours: one of them, a ramp in the middle half, the other
    --|         add  c6144
    --|         st   hf
    --|         ld   hf
    --|         add  c4000
    --|         jp   hu2
    --|         ld   zero
    --| hu2:    sub  c7fff
    --|         jn   hu3
    --|         ld   zero
    --| hu3:    add  c7fff
    --|         jmp  mix0
    --|
    --| gnd:    ld   ga                  ; 128 steps of light, eight codes each
    --|         add  c512
    --|         st   ga
    --|         st   wa
    --|         mul  c4ad0
    --|         sub  c1197
    --|         jp   gn1
    --|         ld   zero
    --| gn1:    st   v
    --|         add  v
    --|         st   v                   ; 0 .. 32767 = black .. white (nothing is read beyond white)
    --|         mul  gc2[b]
    --|         add  gc1[b]
    --|         mul  v
    --|         st   t
    --|         add  t
    --|         add  gc0[b]              ; the place on the ramp, 8192 from colour to colour
    --|         sub  c5fff
    --|         jn   gn3
    --|         ld   zero
    --| gn3:    add  c5fff
    --|         st   t
    --|         ld   bs
    --|         add  gb[b]
    --|         st   ix+2
    --|         ld   t
    --| gn4:    sub  c8192
    --|         jn   gn5
    --|         st   t
    --|         ld   ix+2
    --|         add  c256
    --|         st   ix+2
    --|         ld   t
    --|         jmp  gn4
    --| gn5:    add  c8192
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         ld   ix+2
    --|         add  c256
    --|         st   ix+1
    --|         ld   one
    --|         st   le
    --|         ld   t
    --|
    --| mix0:   st   t
    --|         add  t
    --|         st   tt+1
    --|         ld   two                 ; the first colour; the second over it; what darker or lighter is drawn toward
    --| mix:    st   xv
    --|         st   >x
    --|         ld   ix[x]
    --|         st   >adr
    --|         ld   <cb
    --|         sub  cy
    --|         st   d
    --|         ld   tt[x]
    --|         mul  d
    --|         add  cy
    --|         st   cy
    --|         ld   ix[x]
    --|         add  c5300
    --|         st   >adr
    --|         ld   <cb
    --|         sub  cu
    --|         st   d
    --|         ld   tt[x]
    --|         mul  d
    --|         add  cu
    --|         st   cu
    --|         ld   ix[x]
    --|         add  ca600
    --|         st   >adr
    --|         ld   <cb
    --|         sub  cv
    --|         st   d
    --|         ld   tt[x]
    --|         mul  d
    --|         add  cv
    --|         st   cv
    --|         ld   xv
    --|         sub  one
    --|         sub  le
    --|         jn   mix1
    --|         add  le
    --|         jmp  mix
    --| mix1:   ld   wa
    --|         st   >adr
    --|         ld   cy
    --|         st   >py
    --|         ld   cu
    --|         st   >pd
    --|         ld   wa
    --|         add  c256
    --|         st   >adr
    --|         ld   cv
    --|         st   >pd
    --|         ld   i
    --|         sub  one
    --|         jp   item
    --|         ld   n
    --|         sub  one
    --|         jp   tick
    --|
    --| ; the memory's whole steps of 1/512; its rounding moves on by the golden ratio
    --|         ld   tm
    --|         shr  7
    --|         sub  mo
    --|         st   m
    --|         jn   me1
    --|         sub  one
    --|         jn   me2
    --| me1:    ld   th
    --|         add  cgold
    --|         st   th
    --| ; held (S7): caught in the first three fields, then nothing
    --| me2:    ld   h5+2
    --|         sub  so
    --|         jp   he1
    --|         ld   three
    --|         st   gr
    --| he1:    ld   h5+2
    --|         st   so
    --|         ld   gr
    --|         sub  one
    --|         jn   he2
    --|         st   gr
    --|         ld   c511
    --|         jmp  he3
    --| he2:    ld   so
    --|         jp   wait
    --|         ld   zero
    --| he3:    st   m
    --|
    --| wait:   ld   <w                  ; the last rows of the field before are still on their way into the map
    --|         jn   wait
    --|         ld   m
    --|         st   >m
    --|         ld   th
    --|         st   >th
    --|         ld   fl
    --|         st   >fl
    --|         ld   three
    --| own:    st   xv
    --|         st   >x
    --|         ld   wp[x]
    --|         st   >ph
    --|         ld   wq[x]
    --|         st   >ph
    --|         ld   xv
    --|         sub  one
    --|         jp   own
    --| halt:   jmp  halt
    --|
    --| .data
    --| .align 4
    --| h:      13760, 16384, 0, 1024
    --| h5:     7200
    --| h6:     32736
    --|         0, 15712
    --| gkc:    4599, 10348, 32703, 32703
    --| gyc:    6886, 10342, 12928, 15514
    --| dxc:    5519, 8278, 11037, 11037
    --| dyc:    7984, 11976, 14972, 17964
    --| ix:     0, 0, 0
    --| two:    2
    --| tt:     40632, 0, 65535
    --| three:  3
    --| gl:     13760, 17024
    --| er:     0, 0
    --| xa:     -7585, -4597
    --| xb:     17607, 13391
    --| kn:     3072, 0
    --| ka:     256, 0
    --| gb:     1792, 0
    --| gc0:    0, 3195
    --| gc1:    7127, 33840
    --| gc2:    2130, -17546
    --| wp:     42600, 3300, 3300, 9800
    --| ws:     90, 61, 101, 73
    --| wq:     14700, 23000, 39300, 26200
    --| wr:     -99, 78, 80, -87
    --| sm1:    58384
    --| sm0:    33440
    --| e5:     7200
    --| y:      26942
    --| e3:     0
    --| fc:     0
    --| fl:     0
    --| fs:     0
    --| tm:     0
    --| mo:     0
    --| m:      0
    --| th:     0
    --| so:     0
    --| gr:     3
    --| ha:     -512
    --| hf:     26624
    --| ga:     -511
    --| wa:     0
    --| le:     1
    --| lb:     0
    --| bs:     0
    --| cy:     0
    --| cu:     16384
    --| cv:     16384
    --| xv:     0
    --| i:      0
    --| n:      0
    --| t:      0
    --| u:      0
    --| v:      0
    --| s:      0
    --| d:      0
    --| zero:   0
    --| one:    1
    --| cit:    13
    --| cgi:    6
    --| c511:   511
    --| c128:   128
    --| c190:   190
    --| c256:   256
    --| c328:   328
    --| c512:   512
    --| c983:   983
    --| c1197:  1197
    --| c1536:  1536
    --| c3840:  3840
    --| c2560:  2560
    --| c6144:  6144
    --| c8192:  8192
    --| c4000:  16#4000#
    --| c7fff:  16#7FFF#
    --| c7fe0:  16#7FE0#
    --| c5fff:  16#5FFF#
    --| c5300:  16#5300#
    --| ca600:  16#A600#
    --| cf800:  16#F800#
    --| c4ad0:  16#4AD0#
    --| c5556:  21846
    --| cg0:    5174
    --| cfa:    1345
    --| cfb:    149
    --| cgold:  40503
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"01C1",  -- 000 start  ld   fc
        x"120B",  -- 001        add  <ft
        x"81C1",  -- 002        st   fc
        x"8282",  -- 003        st   >fc
        x"0197",  -- 004        ld   three
        x"81D4",  -- 005 hold   st   xv
        x"8310",  -- 006        st   >x
        x"0E00",  -- 007        ld   <k1[x]
        x"3D78",  -- 008        sub  h[x]
        x"81D7",  -- 009        st   t
        x"E00D",  -- 010        jp   hold1
        x"01DC",  -- 011        ld   zero
        x"31D7",  -- 012        sub  t
        x"31E1",  -- 013 hold1  sub  c128
        x"D011",  -- 014        jn   hold2
        x"0E00",  -- 015        ld   <k1[x]
        x"8D78",  -- 016        st   h[x]
        x"0E04",  -- 017 hold2  ld   <k5[x]
        x"3D7C",  -- 018        sub  h5[x]
        x"81D7",  -- 019        st   t
        x"E017",  -- 020        jp   hold3
        x"01DC",  -- 021        ld   zero
        x"31D7",  -- 022        sub  t
        x"31E1",  -- 023 hold3  sub  c128
        x"D01B",  -- 024        jn   hold4
        x"0E04",  -- 025        ld   <k5[x]
        x"8D7C",  -- 026        st   h5[x]
        x"01D4",  -- 027 hold4  ld   xv
        x"31DD",  -- 028        sub  one
        x"E005",  -- 029        jp   hold
        x"017C",  -- 030        ld   h5
        x"31BE",  -- 031        sub  e5
        x"5004",  -- 032        shr  2
        x"11BE",  -- 033        add  e5
        x"81BE",  -- 034        st   e5
        x"01BC",  -- 035        ld   sm1
        x"41BE",  -- 036        mul  e5
        x"8290",  -- 037        st   >ro                 ; the steps down leave the map 2 (1/step - 1) rows low: it is read that much further down
        x"11BD",  -- 038        add  sm0
        x"41BF",  -- 039        mul  y
        x"81D7",  -- 040        st   t
        x"01EE",  -- 041        ld   c7fff
        x"31D7",  -- 042        sub  t
        x"41BF",  -- 043        mul  y
        x"81D7",  -- 044        st   t
        x"11D7",  -- 045        add  t
        x"81D7",  -- 046        st   t
        x"11D7",  -- 047        add  t
        x"81BF",  -- 048        st   y
        x"8301",  -- 049        st   >b
        x"01EE",  -- 050        ld   c7fff               ; 64 - camera strength
        x"317D",  -- 051        sub  h6
        x"11E3",  -- 052        add  c256
        x"8284",  -- 053        st   >nc
        x"0178",  -- 054        ld   h
        x"8198",  -- 055        st   gl
        x"01EF",  -- 056        ld   c7fe0
        x"317F",  -- 057        sub  h5+3
        x"3199",  -- 058        sub  gl+1
        x"5006",  -- 059        shr  3
        x"1199",  -- 060        add  gl+1
        x"8199",  -- 061        st   gl+1
        x"01DD",  -- 062        ld   one
        x"81D4",  -- 063 ex     st   xv
        x"8310",  -- 064        st   >x
        x"0598",  -- 065        ld   gl[b]               ; x = 1 - a gl + b gl^2, then its 8th power
        x"459C",  -- 066        mul  xa[b]
        x"159E",  -- 067        add  xb[b]
        x"4598",  -- 068        mul  gl[b]
        x"81D7",  -- 069        st   t
        x"01EE",  -- 070        ld   c7fff
        x"31D7",  -- 071        sub  t
        x"31D7",  -- 072        sub  t
        x"81D7",  -- 073        st   t
        x"41D7",  -- 074        mul  t
        x"81D7",  -- 075        st   t
        x"11D7",  -- 076        add  t
        x"81D7",  -- 077        st   t
        x"41D7",  -- 078        mul  t
        x"81D7",  -- 079        st   t
        x"11D7",  -- 080        add  t
        x"81D7",  -- 081        st   t
        x"41D7",  -- 082        mul  t
        x"81D7",  -- 083        st   t
        x"11D7",  -- 084        add  t
        x"859A",  -- 085        st   er[b]
        x"01D4",  -- 086        ld   xv
        x"31DD",  -- 087        sub  one
        x"E03F",  -- 088        jp   ex
        x"020A",  -- 089        ld   <cls
        x"8310",  -- 090        st   >x
        x"019B",  -- 091        ld   er+1
        x"119B",  -- 092        add  er+1
        x"81D8",  -- 093        st   u
        x"4D80",  -- 094        mul  gkc[x]
        x"8308",  -- 095        st   >gk
        x"01D8",  -- 096        ld   u
        x"41F6",  -- 097        mul  cg0
        x"8304",  -- 098        st   >g0
        x"01D8",  -- 099        ld   u
        x"4D84",  -- 100        mul  gyc[x]
        x"420C",  -- 101        mul  <il
        x"8302",  -- 102        st   >gy
        x"0179",  -- 103        ld   h+1
        x"31ED",  -- 104        sub  c4000
        x"81DA",  -- 105        st   s
        x"E06D",  -- 106        jp   fl1
        x"01DC",  -- 107        ld   zero
        x"31DA",  -- 108        sub  s
        x"31E6",  -- 109 fl1    sub  c983
        x"E070",  -- 110        jp   fl2
        x"01DC",  -- 111        ld   zero
        x"81D8",  -- 112 fl2    st   u
        x"41F7",  -- 113        mul  cfa
        x"11F8",  -- 114        add  cfb
        x"41D8",  -- 115        mul  u
        x"81C3",  -- 116        st   fs
        x"01DA",  -- 117        ld   s
        x"E07A",  -- 118        jp   fl3
        x"01DC",  -- 119        ld   zero
        x"31C3",  -- 120        sub  fs
        x"81C3",  -- 121        st   fs
        x"017A",  -- 122 fl3    ld   h+2
        x"31C0",  -- 123        sub  e3
        x"5006",  -- 124        shr  3
        x"11C0",  -- 125        add  e3
        x"81C0",  -- 126        st   e3
        x"41C0",  -- 127        mul  e3
        x"5002",  -- 128        shr  1
        x"81D7",  -- 129        st   t
        x"01EC",  -- 130        ld   c8192
        x"11C0",  -- 131        add  e3
        x"31D7",  -- 132        sub  t
        x"41C0",  -- 133        mul  e3
        x"5002",  -- 134        shr  1
        x"11E2",  -- 135        add  c190
        x"81D7",  -- 136        st   t
        x"01C0",  -- 137        ld   e3
        x"31E4",  -- 138        sub  c328
        x"E08E",  -- 139        jp   fr1
        x"01DC",  -- 140        ld   zero
        x"81D7",  -- 141        st   t
        x"01D7",  -- 142 fr1    ld   t
        x"4D88",  -- 143        mul  dxc[x]
        x"8248",  -- 144        st   >dx
        x"01D7",  -- 145        ld   t
        x"4D8C",  -- 146        mul  dyc[x]
        x"420C",  -- 147        mul  <il
        x"8244",  -- 148        st   >dy
        x"017B",  -- 149        ld   h+3
        x"5008",  -- 150        shr  4
        x"11F3",  -- 151        add  cf800
        x"8230",  -- 152        st   >adr
        x"020D",  -- 153        ld   <cb
        x"81D7",  -- 154        st   t
        x"11D7",  -- 155        add  t
        x"31E1",  -- 156        sub  c128
        x"81D0",  -- 157        st   bs
        x"31E9",  -- 158        sub  c3840
        x"8221",  -- 159        st   >las
        x"501E",  -- 160        shr  15
        x"81CF",  -- 161        st   lb
        x"01C4",  -- 162        ld   tm
        x"500E",  -- 163        shr  7
        x"81C5",  -- 164        st   mo
        x"020B",  -- 165        ld   <ft
        x"31DD",  -- 166        sub  one
        x"81D6",  -- 167 tick   st   n
        x"019A",  -- 168        ld   er                  ; the memory's step x 64 x 1024
        x"41F5",  -- 169        mul  c5556
        x"11C4",  -- 170        add  tm
        x"81C4",  -- 171        st   tm
        x"01C2",  -- 172        ld   fl
        x"11C3",  -- 173        add  fs
        x"81C2",  -- 174        st   fl
        x"0197",  -- 175        ld   three
        x"81D4",  -- 176 wv     st   xv
        x"8310",  -- 177        st   >x
        x"0DAC",  -- 178        ld   wp[x]               ; the eight phases of its own lights
        x"1DB0",  -- 179        add  ws[x]
        x"8DAC",  -- 180        st   wp[x]
        x"0DB4",  -- 181        ld   wq[x]
        x"1DB8",  -- 182        add  wr[x]
        x"8DB4",  -- 183        st   wq[x]
        x"01D4",  -- 184        ld   xv
        x"31DD",  -- 185        sub  one
        x"E0B0",  -- 186        jp   wv
        x"01DE",  -- 187        ld   cit
        x"81D5",  -- 188 item   st   i
        x"01CF",  -- 189        ld   lb
        x"8310",  -- 190        st   >x
        x"01D5",  -- 191        ld   i
        x"31DF",  -- 192        sub  cgi
        x"D0E2",  -- 193        jn   gnd
        x"01CA",  -- 194        ld   ha                  ; 128 places: 64 round the six colours for what got lighter, 64 for darker
        x"11E5",  -- 195        add  c512
        x"81CA",  -- 196        st   ha
        x"81CD",  -- 197        st   wa
        x"45A0",  -- 198        mul  kn[b]
        x"81D7",  -- 199        st   t
        x"31E8",  -- 200        sub  c1536
        x"E0CB",  -- 201        jp   hu1
        x"01D7",  -- 202        ld   t
        x"11D0",  -- 203 hu1    add  bs
        x"8192",  -- 204        st   ix+2
        x"15A2",  -- 205        add  ka[b]
        x"8191",  -- 206        st   ix+1
        x"01CA",  -- 207        ld   ha
        x"500E",  -- 208        shr  7
        x"11EA",  -- 209        add  c2560
        x"11D0",  -- 210        add  bs
        x"8190",  -- 211        st   ix
        x"0209",  -- 212        ld   <s10
        x"81CE",  -- 213        st   le
        x"01CB",  -- 214        ld   hf                  ; between two colours: one of them, a ramp in the middle half, the other
        x"11EB",  -- 215        add  c6144
        x"81CB",  -- 216        st   hf
        x"01CB",  -- 217        ld   hf
        x"11ED",  -- 218        add  c4000
        x"E0DD",  -- 219        jp   hu2
        x"01DC",  -- 220        ld   zero
        x"31EE",  -- 221 hu2    sub  c7fff
        x"D0E0",  -- 222        jn   hu3
        x"01DC",  -- 223        ld   zero
        x"11EE",  -- 224 hu3    add  c7fff
        x"C110",  -- 225        jmp  mix0
        x"01CC",  -- 226 gnd    ld   ga                  ; 128 steps of light, eight codes each
        x"11E5",  -- 227        add  c512
        x"81CC",  -- 228        st   ga
        x"81CD",  -- 229        st   wa
        x"41F4",  -- 230        mul  c4ad0
        x"31E7",  -- 231        sub  c1197
        x"E0EA",  -- 232        jp   gn1
        x"01DC",  -- 233        ld   zero
        x"81D9",  -- 234 gn1    st   v
        x"11D9",  -- 235        add  v
        x"81D9",  -- 236        st   v                   ; 0 .. 32767 = black .. white (nothing is read beyond white)
        x"45AA",  -- 237        mul  gc2[b]
        x"15A8",  -- 238        add  gc1[b]
        x"41D9",  -- 239        mul  v
        x"81D7",  -- 240        st   t
        x"11D7",  -- 241        add  t
        x"15A6",  -- 242        add  gc0[b]              ; the place on the ramp, 8192 from colour to colour
        x"31F0",  -- 243        sub  c5fff
        x"D0F6",  -- 244        jn   gn3
        x"01DC",  -- 245        ld   zero
        x"11F0",  -- 246 gn3    add  c5fff
        x"81D7",  -- 247        st   t
        x"01D0",  -- 248        ld   bs
        x"15A4",  -- 249        add  gb[b]
        x"8192",  -- 250        st   ix+2
        x"01D7",  -- 251        ld   t
        x"31EC",  -- 252 gn4    sub  c8192
        x"D104",  -- 253        jn   gn5
        x"81D7",  -- 254        st   t
        x"0192",  -- 255        ld   ix+2
        x"11E3",  -- 256        add  c256
        x"8192",  -- 257        st   ix+2
        x"01D7",  -- 258        ld   t
        x"C0FC",  -- 259        jmp  gn4
        x"11EC",  -- 260 gn5    add  c8192
        x"81D7",  -- 261        st   t
        x"11D7",  -- 262        add  t
        x"81D7",  -- 263        st   t
        x"11D7",  -- 264        add  t
        x"81D7",  -- 265        st   t
        x"0192",  -- 266        ld   ix+2
        x"11E3",  -- 267        add  c256
        x"8191",  -- 268        st   ix+1
        x"01DD",  -- 269        ld   one
        x"81CE",  -- 270        st   le
        x"01D7",  -- 271        ld   t
        x"81D7",  -- 272 mix0   st   t
        x"11D7",  -- 273        add  t
        x"8195",  -- 274        st   tt+1
        x"0193",  -- 275        ld   two                 ; the first colour; the second over it; what darker or lighter is drawn toward
        x"81D4",  -- 276 mix    st   xv
        x"8310",  -- 277        st   >x
        x"0D90",  -- 278        ld   ix[x]
        x"8230",  -- 279        st   >adr
        x"020D",  -- 280        ld   <cb
        x"31D1",  -- 281        sub  cy
        x"81DB",  -- 282        st   d
        x"0D94",  -- 283        ld   tt[x]
        x"41DB",  -- 284        mul  d
        x"11D1",  -- 285        add  cy
        x"81D1",  -- 286        st   cy
        x"0D90",  -- 287        ld   ix[x]
        x"11F1",  -- 288        add  c5300
        x"8230",  -- 289        st   >adr
        x"020D",  -- 290        ld   <cb
        x"31D2",  -- 291        sub  cu
        x"81DB",  -- 292        st   d
        x"0D94",  -- 293        ld   tt[x]
        x"41DB",  -- 294        mul  d
        x"11D2",  -- 295        add  cu
        x"81D2",  -- 296        st   cu
        x"0D90",  -- 297        ld   ix[x]
        x"11F2",  -- 298        add  ca600
        x"8230",  -- 299        st   >adr
        x"020D",  -- 300        ld   <cb
        x"31D3",  -- 301        sub  cv
        x"81DB",  -- 302        st   d
        x"0D94",  -- 303        ld   tt[x]
        x"41DB",  -- 304        mul  d
        x"11D3",  -- 305        add  cv
        x"81D3",  -- 306        st   cv
        x"01D4",  -- 307        ld   xv
        x"31DD",  -- 308        sub  one
        x"31CE",  -- 309        sub  le
        x"D139",  -- 310        jn   mix1
        x"11CE",  -- 311        add  le
        x"C114",  -- 312        jmp  mix
        x"01CD",  -- 313 mix1   ld   wa
        x"8230",  -- 314        st   >adr
        x"01D1",  -- 315        ld   cy
        x"8228",  -- 316        st   >py
        x"01D2",  -- 317        ld   cu
        x"8224",  -- 318        st   >pd
        x"01CD",  -- 319        ld   wa
        x"11E3",  -- 320        add  c256
        x"8230",  -- 321        st   >adr
        x"01D3",  -- 322        ld   cv
        x"8224",  -- 323        st   >pd
        x"01D5",  -- 324        ld   i
        x"31DD",  -- 325        sub  one
        x"E0BC",  -- 326        jp   item
        x"01D6",  -- 327        ld   n
        x"31DD",  -- 328        sub  one
        x"E0A7",  -- 329        jp   tick
        x"01C4",  -- 330        ld   tm
        x"500E",  -- 331        shr  7
        x"31C5",  -- 332        sub  mo
        x"81C6",  -- 333        st   m
        x"D151",  -- 334        jn   me1
        x"31DD",  -- 335        sub  one
        x"D154",  -- 336        jn   me2
        x"01C7",  -- 337 me1    ld   th
        x"11F9",  -- 338        add  cgold
        x"81C7",  -- 339        st   th
        x"017E",  -- 340 me2    ld   h5+2
        x"31C8",  -- 341        sub  so
        x"E159",  -- 342        jp   he1
        x"0197",  -- 343        ld   three
        x"81C9",  -- 344        st   gr
        x"017E",  -- 345 he1    ld   h5+2
        x"81C8",  -- 346        st   so
        x"01C9",  -- 347        ld   gr
        x"31DD",  -- 348        sub  one
        x"D161",  -- 349        jn   he2
        x"81C9",  -- 350        st   gr
        x"01E0",  -- 351        ld   c511
        x"C164",  -- 352        jmp  he3
        x"01C8",  -- 353 he2    ld   so
        x"E165",  -- 354        jp   wait
        x"01DC",  -- 355        ld   zero
        x"81C6",  -- 356 he3    st   m
        x"0208",  -- 357 wait   ld   <w                  ; the last rows of the field before are still on their way into the map
        x"D165",  -- 358        jn   wait
        x"01C6",  -- 359        ld   m
        x"8281",  -- 360        st   >m
        x"01C7",  -- 361        ld   th
        x"8250",  -- 362        st   >th
        x"01C2",  -- 363        ld   fl
        x"8242",  -- 364        st   >fl
        x"0197",  -- 365        ld   three
        x"81D4",  -- 366 own    st   xv
        x"8310",  -- 367        st   >x
        x"0DAC",  -- 368        ld   wp[x]
        x"8241",  -- 369        st   >ph
        x"0DB4",  -- 370        ld   wq[x]
        x"8241",  -- 371        st   >ph
        x"01D4",  -- 372        ld   xv
        x"31DD",  -- 373        sub  one
        x"E16E",  -- 374        jp   own
        x"C177",  -- 375 halt   jmp  halt
        x"35C0",  -- 376 h      13760, 16384, 0, 1024
        x"4000",  -- 377        13760, 16384, 0, 1024
        x"0000",  -- 378        13760, 16384, 0, 1024
        x"0400",  -- 379        13760, 16384, 0, 1024
        x"1C20",  -- 380 h5     7200
        x"7FE0",  -- 381 h6     32736
        x"0000",  -- 382        0, 15712
        x"3D60",  -- 383        0, 15712
        x"11F7",  -- 384 gkc    4599, 10348, 32703, 32703
        x"286C",  -- 385        4599, 10348, 32703, 32703
        x"7FBF",  -- 386        4599, 10348, 32703, 32703
        x"7FBF",  -- 387        4599, 10348, 32703, 32703
        x"1AE6",  -- 388 gyc    6886, 10342, 12928, 15514
        x"2866",  -- 389        6886, 10342, 12928, 15514
        x"3280",  -- 390        6886, 10342, 12928, 15514
        x"3C9A",  -- 391        6886, 10342, 12928, 15514
        x"158F",  -- 392 dxc    5519, 8278, 11037, 11037
        x"2056",  -- 393        5519, 8278, 11037, 11037
        x"2B1D",  -- 394        5519, 8278, 11037, 11037
        x"2B1D",  -- 395        5519, 8278, 11037, 11037
        x"1F30",  -- 396 dyc    7984, 11976, 14972, 17964
        x"2EC8",  -- 397        7984, 11976, 14972, 17964
        x"3A7C",  -- 398        7984, 11976, 14972, 17964
        x"462C",  -- 399        7984, 11976, 14972, 17964
        x"0000",  -- 400 ix     0, 0, 0
        x"0000",  -- 401        0, 0, 0
        x"0000",  -- 402        0, 0, 0
        x"0002",  -- 403 two    2
        x"9EB8",  -- 404 tt     40632, 0, 65535
        x"0000",  -- 405        40632, 0, 65535
        x"FFFF",  -- 406        40632, 0, 65535
        x"0003",  -- 407 three  3
        x"35C0",  -- 408 gl     13760, 17024
        x"4280",  -- 409        13760, 17024
        x"0000",  -- 410 er     0, 0
        x"0000",  -- 411        0, 0
        x"E25F",  -- 412 xa     -7585, -4597
        x"EE0B",  -- 413        -7585, -4597
        x"44C7",  -- 414 xb     17607, 13391
        x"344F",  -- 415        17607, 13391
        x"0C00",  -- 416 kn     3072, 0
        x"0000",  -- 417        3072, 0
        x"0100",  -- 418 ka     256, 0
        x"0000",  -- 419        256, 0
        x"0700",  -- 420 gb     1792, 0
        x"0000",  -- 421        1792, 0
        x"0000",  -- 422 gc0    0, 3195
        x"0C7B",  -- 423        0, 3195
        x"1BD7",  -- 424 gc1    7127, 33840
        x"8430",  -- 425        7127, 33840
        x"0852",  -- 426 gc2    2130, -17546
        x"BB76",  -- 427        2130, -17546
        x"A668",  -- 428 wp     42600, 3300, 3300, 9800
        x"0CE4",  -- 429        42600, 3300, 3300, 9800
        x"0CE4",  -- 430        42600, 3300, 3300, 9800
        x"2648",  -- 431        42600, 3300, 3300, 9800
        x"005A",  -- 432 ws     90, 61, 101, 73
        x"003D",  -- 433        90, 61, 101, 73
        x"0065",  -- 434        90, 61, 101, 73
        x"0049",  -- 435        90, 61, 101, 73
        x"396C",  -- 436 wq     14700, 23000, 39300, 26200
        x"59D8",  -- 437        14700, 23000, 39300, 26200
        x"9984",  -- 438        14700, 23000, 39300, 26200
        x"6658",  -- 439        14700, 23000, 39300, 26200
        x"FF9D",  -- 440 wr     -99, 78, 80, -87
        x"004E",  -- 441        -99, 78, 80, -87
        x"0050",  -- 442        -99, 78, 80, -87
        x"FFA9",  -- 443        -99, 78, 80, -87
        x"E410",  -- 444 sm1    58384
        x"82A0",  -- 445 sm0    33440
        x"1C20",  -- 446 e5     7200
        x"693E",  -- 447 y      26942
        x"0000",  -- 448 e3     0
        x"0000",  -- 449 fc     0
        x"0000",  -- 450 fl     0
        x"0000",  -- 451 fs     0
        x"0000",  -- 452 tm     0
        x"0000",  -- 453 mo     0
        x"0000",  -- 454 m      0
        x"0000",  -- 455 th     0
        x"0000",  -- 456 so     0
        x"0003",  -- 457 gr     3
        x"FE00",  -- 458 ha     -512
        x"6800",  -- 459 hf     26624
        x"FE01",  -- 460 ga     -511
        x"0000",  -- 461 wa     0
        x"0001",  -- 462 le     1
        x"0000",  -- 463 lb     0
        x"0000",  -- 464 bs     0
        x"0000",  -- 465 cy     0
        x"4000",  -- 466 cu     16384
        x"4000",  -- 467 cv     16384
        x"0000",  -- 468 xv     0
        x"0000",  -- 469 i      0
        x"0000",  -- 470 n      0
        x"0000",  -- 471 t      0
        x"0000",  -- 472 u      0
        x"0000",  -- 473 v      0
        x"0000",  -- 474 s      0
        x"0000",  -- 475 d      0
        x"0000",  -- 476 zero   0
        x"0001",  -- 477 one    1
        x"000D",  -- 478 cit    13
        x"0006",  -- 479 cgi    6
        x"01FF",  -- 480 c511   511
        x"0080",  -- 481 c128   128
        x"00BE",  -- 482 c190   190
        x"0100",  -- 483 c256   256
        x"0148",  -- 484 c328   328
        x"0200",  -- 485 c512   512
        x"03D7",  -- 486 c983   983
        x"04AD",  -- 487 c1197  1197
        x"0600",  -- 488 c1536  1536
        x"0F00",  -- 489 c3840  3840
        x"0A00",  -- 490 c2560  2560
        x"1800",  -- 491 c6144  6144
        x"2000",  -- 492 c8192  8192
        x"4000",  -- 493 c4000  16#4000#
        x"7FFF",  -- 494 c7fff  16#7FFF#
        x"7FE0",  -- 495 c7fe0  16#7FE0#
        x"5FFF",  -- 496 c5fff  16#5FFF#
        x"5300",  -- 497 c5300  16#5300#
        x"A600",  -- 498 ca600  16#A600#
        x"F800",  -- 499 cf800  16#F800#
        x"4AD0",  -- 500 c4ad0  16#4AD0#
        x"5556",  -- 501 c5556  21846
        x"1436",  -- 502 cg0    5174
        x"0541",  -- 503 cfa    1345
        x"0095",  -- 504 cfb    149
        x"9E37",  -- 505 cgold  40503
        others => x"0000"
        -- >>>
    );
    ---------------------------------------------------------------------------
    signal s_caq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_cbq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_mpq  : std_logic_vector(C_PB - 1 downto 0) := (others => '0');
    signal s_moq  : std_logic_vector(9 downto 0) := (others => '0');
    signal s_pmq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_roq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_plq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_gdq  : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_ca : signal is true;
    attribute no_rw_check of r_cb : signal is true;
    attribute no_rw_check of r_mp : signal is true;
    attribute no_rw_check of r_mo : signal is true;
    attribute no_rw_check of r_pm : signal is true;
    attribute no_rw_check of r_pl : signal is true;
    attribute no_rw_check of r_gd : signal is true;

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
    signal s_av   : std_logic_vector(15 downto 5) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '0');        -- the pixel at t5
    signal s_ln   : unsigned(10 downto 0) := (others => '0');        -- the active line, 0 at the top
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

    -- the live picture's light at the engine's end
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_P - 4) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto 2) := (others => '1');
    type t_dly is array (0 to C_P - 10) of std_logic_vector(9 downto 0);
    signal z_y    : t_dly := (others => (others => '0'));
    signal l0_y, l1_y, l2_y : unsigned(9 downto 0) := (others => '0');
    signal l1_d   : signed(10 downto 0) := (others => '0');
    signal l2_pa  : signed(13 downto 0) := (others => '0');
    signal l2_pb  : signed(14 downto 0) := (others => '0');
    signal l_y    : unsigned(9 downto 0) := (others => '0');

    -- cell clock
    signal c_h    : unsigned(4 downto 0) := (others => '0');         -- the clock within a cell, 0 when its first pixel is at t6
    signal c_s    : unsigned(1 downto 0) := (others => '0');
    signal c_g, c_gp : unsigned(6 downto 0) := (others => '0');      -- its column; the one before
    signal c_run, c_pre, c_v1, c_end, c_q8, c_q9 : std_logic := '0';
    signal c_go   : std_logic := '0';                                -- a line of its own in vertical blanking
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

    -- its own lights
    signal q0     : std_logic;
    signal w_x0, w_x1, w_x2, w_x3 : unsigned(11 downto 0) := (others => '0');
    signal w_y0, w_y1, w_y2, w_y3 : unsigned(11 downto 0) := (others => '0');
    signal w_cx   : signed(11 downto 0) := (others => '0');
    signal w_cy   : signed(6 downto 0) := (others => '0');
    signal w1_ax, w1_ay : unsigned(10 downto 0) := (others => '0');
    signal w1_f, w1_g, w2_f, w3_f : std_logic := '0';
    signal w2_x, w2_y : unsigned(17 downto 0) := (others => '0');
    signal w2_i, w2_j : unsigned(9 downto 0) := (others => '0');
    signal w3_d   : unsigned(18 downto 0) := (others => '0');
    signal w4_u   : unsigned(8 downto 0) := (others => '0');
    signal w5_b   : unsigned(10 downto 0) := (others => '0');
    signal w_s    : signed(13 downto 0) := (others => '0');
    signal w_o    : unsigned(11 downto 0) := (others => '0');

    -- the passes: q(k) = k clocks after a cell's first one
    signal q_a, q_b : std_logic := '0';                              -- this line does pass A, pass B
    signal q      : std_logic_vector(19 downto 1) := (others => '0');
    signal q_c0, q_top : std_logic := '0';
    signal s_cb0  : unsigned(6 downto 0);
    signal s_cw   : unsigned(6 downto 0) := (others => '0');         -- the column being finished (from q(9) on)
    signal x_k    : unsigned(1 downto 0) := "00";                    -- the multiplier's slot: 1, 2, 3 = a third of the walk's gain; 0 = the passes
    signal x_a    : signed(12 downto 0) := (others => '0');
    signal x_al   : signed(1 downto 0) := (others => '0');           -- two more bits below it, for the map's columns
    signal x_b    : unsigned(7 downto 0) := (others => '0');
    signal x_p    : signed(22 downto 0);                             -- the product: two halves, added where it is used
    signal x_pl, x_ph : signed(18 downto 0) := (others => '0');
    signal x_s0, x_s1, x_r : unsigned(11 downto 0) := (others => '0');
    signal s_h, s_bq : unsigned(11 downto 0) := (others => '0');
    signal s_mvr  : unsigned(5 downto 0) := (others => '0');         -- the row being written
    signal s_twa  : unsigned(11 downto 0) := (others => '0');        -- a finished cell's place, in the map and in the moment
    signal s_twb  : std_logic := '0';

    -- the moment and what has changed since
    signal m_o    : std_logic_vector(9 downto 0) := (others => '0');
    signal x_ov   : std_logic := '0';
    signal m_ra, m_wa : unsigned(11 downto 0) := (others => '0');
    signal m_v, m_l : unsigned(9 downto 0) := "1000000000";
    signal m_tq   : unsigned(1 downto 0) := (others => '0');
    signal m_wd   : std_logic_vector(9 downto 0) := (others => '0');
    signal m_we   : std_logic := '0';
    signal m_a    : unsigned(11 downto 0) := (others => '0');
    signal m_u    : unsigned(12 downto 0) := (others => '0');
    signal m_n1, m_n2, m_n3 : std_logic := '0';
    signal m_e    : unsigned(1 downto 0) := (others => '0');
    signal m_m    : unsigned(6 downto 0) := (others => '0');
    signal m_z    : std_logic := '0';
    signal s_mwd  : std_logic_vector(C_PB - 1 downto 0) := (others => '0');
    signal s_mwe  : std_logic := '0';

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
    signal w_x, w_b, w_ro, w_nc, w_fc, w_gk, w_g0, w_gy, w_m, w_th, w_dx, w_dy, w_fl, w_ph, w_adr, w_py, w_pd, w_las : std_logic;

    -- what it hands out
    signal s_bc   : unsigned(7 downto 0) := to_unsigned(229, 8);     -- the step of the smoothing, x 256
    signal s_ro   : unsigned(12 downto 0) := (others => '0');        -- how many rows further down the map is read, 2.11
    signal s_nc   : unsigned(6 downto 0) := (others => '0');         -- 64 - camera strength
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s
    signal s_m    : unsigned(5 downto 0) := (others => '0');         -- the moment's step toward the picture, x 64, or
    signal s_ms   : std_logic := '0';                                -- x 512; what is rounded off (field by field)
    signal s_th   : unsigned(6 downto 0) := (others => '0');
    signal s_gk, s_g0 : unsigned(15 downto 0) := (others => '0');    -- the map's steps -> phase: along the line, at its start
    signal s_gy   : unsigned(6 downto 0) := (others => '0');         -- the same for the slope down
    signal s_dx, s_dy : unsigned(10 downto 0) := (others => '0');    -- the straight fringes' step across and down, 2^-15 of a ring
    signal s_fr   : std_logic := '0';                                -- there are some
    signal s_fl   : unsigned(15 downto 0) := (others => '0');        -- flow, 5.11 rings
    signal s_las  : std_logic := '0';                                -- laser light
    signal s_adr  : unsigned(8 downto 0) := (others => '0');         -- a place in the colour table, in a palette (8: the ground's)
    signal s_py   : std_logic_vector(7 downto 0) := (others => '0');
    signal s_pwa  : unsigned(7 downto 0) := (others => '0');
    signal s_pwd  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_pwe, s_gwe : std_logic := '0';

    -- the map on its way out
    signal s_mra  : unsigned(11 downto 0) := (others => '0');
    signal s_sq1, s_sq2, s_ra, s_rb : unsigned(C_PB - 1 downto 0) := (others => '0');
    signal s_dn   : signed(C_PB downto 0) := (others => '0');        -- the row above less the row below
    signal s_ma   : signed(C_PB downto 0) := (others => '0');
    signal s_mb   : unsigned(7 downto 0) := (others => '0');
    signal s_mpl  : signed(C_PB + 4 downto 0) := (others => '0');
    signal s_mph  : signed(C_PB + 4 downto 0) := (others => '0');
    signal s_mp   : signed(C_PB + 8 downto 0);
    signal s_wa, s_wc : unsigned(7 downto 0) := (others => '0');
    signal s_sum  : signed(C_PB + 9 downto 0) := (others => '0');
    signal s_bwa  : unsigned(7 downto 0) := (others => '0');
    signal s_bwd  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_bws  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_bwe, s_bsl : std_logic := '0';
    signal s_hw   : std_logic := '0';                                -- the map's word goes half way
    signal s_cba  : unsigned(7 downto 0);

    -- the walk along the line
    signal d_go   : std_logic := '0';
    signal d_st, d_sd : unsigned(1 downto 0) := "00";                -- the three cells of its own after a line; the one whose P is on its way
    signal d_e    : std_logic := '0';
    signal d_z    : std_logic_vector(5 downto 3) := (others => '0');
    signal d_rp   : unsigned(6 downto 0) := (others => '0');
    signal d_rq   : unsigned(C_PB + 3 downto 0) := (others => '0');
    signal d_rw, d_wa, d_wb, d_wc : unsigned(3 downto 0) := (others => '0');   -- the slope down, 1/32 of a ring a line: as read, two cells on, one, here
    signal d_gs   : signed(21 downto 0) := (others => '0');          -- P of a column: 2 N^2 P = 2^18 x its rings
    signal d_r0   : unsigned(14 downto 0) := (others => '0');        -- the phase at the line's start, 7.8 rings
    signal d_rl   : signed(17 downto 0) := (others => '0');
    signal d_dn, d_dl : signed(18 downto 0) := (others => '0');
    signal d_en, d_ec : signed(19 downto 0) := (others => '0');
    signal d_es   : signed(20 downto 0) := (others => '0');
    signal d_s    : signed(22 downto 0) := (others => '0');
    signal d_v    : unsigned(24 downto 0) := (others => '0');

    -- the rings: eN_ = at stage N
    signal e14_ph : unsigned(14 downto 0) := (others => '0');
    signal e14_ax, e15_ma : unsigned(5 downto 0) := (others => '0');
    signal e14_ay : unsigned(6 downto 0) := (others => '0');         -- the slope down, eased from cell to cell, 5.2
    signal e15_mi : unsigned(4 downto 0) := (others => '0');
    signal e15_pa : unsigned(14 downto 0) := (others => '0');
    signal e15_sd, e16_sd, e17_sd : std_logic := '0';
    signal e15_ca, s_cl : unsigned(19 downto 0) := (others => '0');  -- the straight fringes and the flow, 5.15 rings, at this pixel and at the line's start
    signal e16_pf : unsigned(12 downto 0) := (others => '0');
    signal e16_am, e17_am, e18_am, e19_am, e20_am, e21_am, e22_am, e23_am : unsigned(4 downto 0) := (others => '0');
    signal e16_w  : unsigned(6 downto 0) := (others => '0');
    signal e17_f  : unsigned(5 downto 0) := (others => '0');
    signal e17_h  : unsigned(12 downto 0) := (others => '0');
    signal e17_m, e18_m, e19_m, e20_m : unsigned(4 downto 0) := (others => '0');
    signal e18_h, e19_h, e20_h, e21_h, e22_h : unsigned(6 downto 0) := (others => '0');
    signal e19_p, e20_p, e21_p, e22_p : unsigned(7 downto 0) := (others => '0');
    signal e20_d  : signed(8 downto 0) := (others => '0');
    signal e21_q  : signed(13 downto 0) := (others => '0');
    signal e23_b  : unsigned(12 downto 0) := (others => '0');
    signal e24_b  : unsigned(6 downto 0) := (others => '0');
    signal e24_g  : unsigned(5 downto 0) := (others => '0');
    signal e24_k, e25_k : unsigned(4 downto 0) := (others => '0');
    signal s_rad  : unsigned(7 downto 0);

    -- the ground: the live light, the laser's grain
    signal n_a    : unsigned(9 downto 0) := (others => '0');
    signal n_c    : std_logic := '0';
    signal n_s, n_l : unsigned(19 downto 0) := x"5A6C3";
    signal n_h    : unsigned(3 downto 0) := (others => '0');
    signal e20_ga : unsigned(13 downto 0) := (others => '0');
    signal e20_gb : unsigned(11 downto 0) := (others => '0');
    signal e21_g  : unsigned(15 downto 0) := (others => '0');
    signal e22_g  : unsigned(6 downto 0) := (others => '0');

    -- the sum
    signal e24_cy, e24_gy : unsigned(7 downto 0) := (others => '0');
    signal e24_cc, e24_gc : signed(7 downto 0) := (others => '0');
    signal e25_c0, e25_g0, e25_g1 : signed(11 downto 0) := (others => '0');
    signal e25_c1 : signed(12 downto 0) := (others => '0');
    signal e25_u0, e25_v0, e25_v1 : signed(10 downto 0) := (others => '0');
    signal e25_u1 : signed(11 downto 0) := (others => '0');
    signal e26_c, e26_g : signed(15 downto 0) := (others => '0');
    signal e26_k  : unsigned(9 downto 0) := (others => '0');
    signal e26_u, e27_u : signed(9 downto 0) := (others => '0');
    signal e27_y  : signed(12 downto 0) := (others => '0');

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
            s1_y  <= unsigned(data_in.y);              -- only the light of the picture is used
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_y  <= s1_y;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
            s3_y  <= s2_y;
            s4_y  <= s3_y;
            if s_sw(4) = '1' then                      -- S11
                s5_y <= s4_oy & "00";
            else
                s5_y <= s4_y;
            end if;
            s_av  <= s_av(14 downto 5) & g_avid;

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
    -- Light, avid and syncs of the live picture wait for the rings
    ---------------------------------------------------------------------------
    p_dly : process(clk)
    begin
        if rising_edge(clk) then
            z_y(0) <= std_logic_vector(s5_y);
            for i in 1 to C_P - 10 loop
                z_y(i) <= z_y(i - 1);
            end loop;
            p_hs(C_LAT - 1 downto 3) <= p_hs(C_LAT - 2 downto 2);
            p_vs(C_LAT - 1 downto 3) <= p_vs(C_LAT - 2 downto 2);
            p_av(C_LAT - 1 downto C_P - 3) <= p_av(C_LAT - 2 downto C_P - 4);
        end if;
    end process;
    p_hs(2) <= s2_hs;
    p_vs(2) <= s2_vs;
    p_av(C_P - 4) <= s_av(C_P - 4);

    ---------------------------------------------------------------------------
    -- Camera strength: light + (430 - light) (64 - K6) / 64
    ---------------------------------------------------------------------------
    p_cam : process(clk)
        variable v_y : signed(17 downto 0);
    begin
        if rising_edge(clk) then
            -- C_P - 3
            l0_y  <= unsigned(z_y(C_P - 10));
            -- C_P - 2
            l1_y  <= l0_y;
            l1_d  <= to_signed(430, 11) - f_s(l0_y);
            -- C_P - 1
            l2_y  <= l1_y;
            l2_pa <= f_mul(l1_d, s_nc(2 downto 0));
            l2_pb <= f_mul(l1_d, s_nc(6 downto 3));
            -- C_P
            v_y  := resize(l2_pa, 18) + shift_left(resize(l2_pb, 18), 3);
            l_y  <= unsigned(signed(l2_y) + v_y(15 downto 6));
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
            c_go  <= '0';
            if (s_av(5) = '1' and s_av(6) = '0') or c_go = '1' then
                c_h   <= (others => '0');
                c_s   <= (others => '0');
                c_g   <= (others => '0');
                c_v1  <= '0';
                c_run <= '1';
                c_pre <= c_go;
            else
                if c_h = s_cm1 then
                    c_h  <= (others => '0');
                    c_s  <= (others => '0');
                    c_gp <= c_g;
                    if c_run = '1' then
                        c_g  <= c_g + 1;
                        c_v1 <= not c_pre;
                    end if;
                else
                    c_h <= c_h + 1;
                    if c_s = 2 then c_s <= (others => '0'); else c_s <= c_s + 1; end if;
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
                s_fy <= s_ro(10 downto 0) & "00000";
                s_vi <= s_ro(12 downto 11);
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
    -- Its own five lights (K6 at 0 %), three bright and two dark, that go to and fro between the edges of the screen, each at a pace of its own.
    -- A light is a round hump, (1 - d2 / R2)^2, 11, 16 or 23 cells to its rim. Pass B takes one light a clock for every cell: q0 and q(1 .. 4).
    -- w_x0, w_y0 = the light's place in 1/64 and 1/128 cell, going round; the fifth borrows its two from others. w_cx, w_cy = the cell's.
    ---------------------------------------------------------------------------
    q0 <= '1' when c_h = 0 and c_run = '1' and not (c_g(6) = '1' and c_g(4) = '1') and (q_a = '1' or q_b = '1') else '0';

    p_own : process(clk)
        variable v_x, v_y : unsigned(11 downto 0);
        variable v_d : signed(13 downto 0);
        variable v_e : unsigned(10 downto 0);
        variable v_t : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            if w_ph = '1' or q0 = '1' or q(3 downto 1) /= "000" then
                w_x0 <= w_x1; w_x1 <= w_x2; w_x2 <= w_x3;
                w_y0 <= w_y1; w_y1 <= w_y2; w_y2 <= w_y3;
                if w_ph = '1' then                                              -- the processor hands over eight phases: to .. and fro
                    w_x3 <= unsigned(c_a(14 downto 3)) xor (11 downto 0 => c_a(15));
                    w_y3 <= w_x0;
                else
                    w_x3 <= w_x0;
                    w_y3 <= w_y0;
                end if;
            end if;
            -- the cell: 16 a cell across, 12 at SD (its cells are narrower: the 4:3 middle)
            if (s_av(5) = '1' and s_av(6) = '0') or c_go = '1' then
                if s_vc(1) = '1' then w_cx <= to_signed(986, 12); else w_cx <= to_signed(1144, 12); end if;
            elsif c_h = 8 then
                if s_vc(1) = '1' then w_cx <= w_cx - 12; else w_cx <= w_cx - 16; end if;
            end if;
            w_cy <= signed(resize(s_mvr, 7)) - 6;
            -- 1 (its clock + 1): how far, across and down
            v_x := w_x0;
            v_y := w_y0;
            if q(4) = '1' then
                v_x := w_y1;
                v_y := w_x2;
            end if;
            v_d   := (w_cx & "00") - signed("00" & v_x);
            w1_ax <= unsigned(v_d(10 downto 0)) xor (10 downto 0 => v_d(13));
            w1_f  <= '0';
            if v_d(13 downto 11) /= "000" and v_d(13 downto 11) /= "111" then w1_f <= '1'; end if;
            v_d   := (w_cy(6) & w_cy & "000000") - signed("000" & v_y(11 downto 1));
            w1_ay <= unsigned(v_d(10 downto 0)) xor (10 downto 0 => v_d(13));
            w1_g  <= '0';
            if v_d(13 downto 11) /= "000" and v_d(13 downto 11) /= "111" then w1_g <= '1'; end if;
            -- 2, 3: squared, added: (a + f / 4)^2 = a^2 + a f / 2
            w2_x <= f_sq9(w1_ax(10 downto 2));
            w2_i <= unsigned(f_mul(f_s(w1_ax(10 downto 2)), w1_ax(1 downto 0))(10 downto 1));
            w2_y <= f_sq9(w1_ay(10 downto 2));
            w2_j <= unsigned(f_mul(f_s(w1_ay(10 downto 2)), w1_ay(1 downto 0))(10 downto 1));
            w2_f <= w1_f or w1_g;
            w3_d <= (resize(w2_x, 19) + w2_y) + (resize(w2_i, 11) + w2_j);
            w3_f <= w2_f;
            -- 4: 1 - d2 / R2
            if q(3) = '1' or q(7) = '1' then
                v_e := w3_d(18 downto 8);
            elsif q(6) = '1' then
                v_e := (w3_d(18) or w3_d(17)) & w3_d(16) & w3_d(14 downto 6);
                v_e(9) := w3_d(16) or w3_d(15);
            else
                v_e := (w3_d(18) or w3_d(17)) & w3_d(16 downto 7);
            end if;
            if w3_f = '1' or v_e(10 downto 9) /= "00" then
                w4_u <= (others => '0');
            else
                w4_u <= not v_e(8 downto 0);
            end if;
            -- 5: squared
            w5_b <= f_sq9(w4_u)(17 downto 7);
            -- 6: added up, 0.58 of the way from black to white for a bright one, 0.44 for a dark one, over 0.42
            if q(5) = '1' then v_t := to_signed(1728, 14); else v_t := w_s; end if;
            if q(6) = '1' or q(8) = '1' then
                w_s <= v_t - signed("0000" & w5_b(10 downto 1)) - signed("00000" & w5_b(10 downto 2));
            else
                w_s <= v_t + signed("000" & w5_b);
            end if;
            if w_s(13) = '1' then
                w_o <= (others => '0');
            else
                w_o <= unsigned(w_s(11 downto 0)) or (11 downto 0 => w_s(12));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The passes: one subtract, one multiply, one add, three clocks each. q(k) = k clocks into a cell (on into the next one at SD).
    --   A, left to right:  3 the cell -> state 1    6 -> state 2          9 -> the step across, into the buffer at 12
    --   B, right to left:  3 buffer -> step back    11 camera strength, toward its own lights    14 the moment follows, by m / 64 or m / 512
    -- In between, clocks 4, 7 and 8 of every cell of every line: a column of the map x the walk's gain, six bits of it at a time (see p_walk).
    ---------------------------------------------------------------------------
    s_cb0 <= c_g when q_a = '1' else (not c_g) + 80;
    x_p   <= shift_left(resize(x_ph, 23), 4) + x_pl;

    p_pas : process(clk)
        variable v_t, v_s, v_m : unsigned(11 downto 0);
        variable v_g  : unsigned(15 downto 0);
        variable v_ld : std_logic;
        variable v_r  : signed(17 downto 0);
        variable v_h  : unsigned(4 downto 0);
        variable v_hm : std_logic;
        variable v_a  : signed(14 downto 0);
    begin
        if rising_edge(clk) then
            q <= q(18 downto 1) & '0';
            q(1) <= q0;
            if c_h = 8 then
                s_cw <= s_cb0;
                q_c0 <= '0';
                if c_g = 0 then q_c0 <= '1'; end if;
            end if;
            if q(2) = '1' then s_bq <= unsigned(s_cbq(11 downto 0)); end if;

            case to_integer(c_h) is
                when 3      => x_k <= "01";
                when 6      => x_k <= "10";
                when 7      => x_k <= "11";
                when others => x_k <= "00";
            end case;
            if d_st = 1 then v_g := s_g0; else v_g := s_gk; end if;

            if s_vc(1) = '1' and s_il = '1' then v_m := s_sm(14 downto 3); else v_m := s_sm(15 downto 4); end if;
            v_ld := '0';
            x_al <= "00";
            v_hm := '0';
            v_t  := x_r;
            v_s  := s_h;
            if x_k /= 0 then
                v_t  := d_rq(13 downto 2);
                x_al <= signed(d_rq(1 downto 0));
                v_s  := "100000000000";
            elsif q_a = '1' then
                if q(3) = '1' then
                    v_t := v_m; v_s := unsigned(s_ca1(11 downto 0)); v_ld := q_top;
                elsif q(6) = '1' then
                    v_s := unsigned(s_ca1(11 downto 0)); v_ld := q_top;
                else
                    v_ld := q_c0;
                end if;
            else
                if q(3) = '1' then
                    v_t := s_bq;
                    if c_g = 0 then v_ld := '1'; end if;
                elsif q(11) = '1' then
                    v_t := w_o;
                else
                    v_s  := unsigned(m_o) & "00";
                    v_hm := '1';
                end if;
            end if;
            x_a <= f_s(v_t) - f_s(v_s);
            if x_k = 1 then
                x_b <= v_g(3 downto 0) & "0000";
            elsif x_k = 2 then
                x_b <= v_g(9 downto 4) & "00";
            elsif x_k = 3 then
                x_b <= v_g(15 downto 10) & "00";
            elsif v_ld = '1' then                                               -- the first of a row or a column (255/256 is near enough)
                x_b <= (others => '1');
            elsif q_a = '1' or q(3) = '1' then
                x_b <= s_bc;
            elsif q(11) = '1' then
                x_b <= (s_nc(5 downto 0) & "00") or (7 downto 0 => s_nc(6));
            else
                x_b <= s_m & "00";
            end if;
            v_a  := x_a & x_al;
            if q(15) = '1' and s_ms = '1' then                                  -- the moment's small steps, by 1/512
                v_a := shift_right(v_a, 3);
            end if;
            x_s0 <= v_s;
            if v_hm = '1' then
                x_s0(1 downto 0) <= m_tq;
            end if;
            x_s1 <= x_s0;
            x_pl <= f_mul(v_a, x_b(3 downto 0));
            x_ph <= f_mul(v_a, x_b(7 downto 4));
            v_h  := "10000";                                                    -- to the nearest; the moment has a threshold of its own instead
            if q(16) = '1' then
                v_h := s_th(4 downto 0);
            end if;
            v_r  := signed(unsigned'('0' & x_s1 & v_h)) + x_p(22 downto 5);
            x_r  <= unsigned(v_r(16 downto 5));
            x_ov <= v_r(17);

            if (q_a = '1' and q(12) = '1') or (q_a = '0' and q(6) = '1') then
                s_h <= x_r;
            end if;
            if q(14) = '1' then
                s_twa <= f_ma(s_mvr, s_cw);
                s_twb <= q_b;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The remembered moment, 876 steps from black to white, and what has changed since: the difference D of a finished cell, on a scale that
    -- is steep at first and then flatter, 512 +- 128 log2(1 + (|D| - 42) / 512) (3504 = black to white; up to 42 it is noise, 86 at 480i and 576i).
    -- Its steps are rounded by a threshold (s_th, 1/128 of a step) that goes round from field to field, each of four neighbours a quarter of
    -- the way ahead of the last: so it gets to where the picture is, however slow it is. The memory's last 256 words hold the map's slopes.
    ---------------------------------------------------------------------------
    p_rmo : process(clk)
    begin
        if rising_edge(clk) then
            if m_we = '1' then
                r_mo(to_integer(m_wa)) <= m_wd;
            end if;
            s_moq <= r_mo(to_integer(m_ra));
        end if;
    end process;

    p_mom : process(clk)
        variable v_n : unsigned(12 downto 0);
        variable v_v : unsigned(8 downto 0);
        variable v_k : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            m_o  <= s_moq;                                                       -- the moment for q(14); the slope for clock 3
            if c_h = 0 then
                m_ra <= "1111" & c_bk & d_rp;
            else
                m_ra <= f_ma(s_mvr, s_cw);
            end if;
            m_tq <= s_th(6 downto 5) + unsigned'((s_cw(0) xor s_mvr(0)) & s_mvr(0));
            -- q(17): the moment a step nearer. After clock 8, at a time of its own: a slope
            m_we <= s_bsl;
            m_wa <= "1111" & s_bwa;
            m_wd <= "000000" & s_bws;
            if q(17) = '1' then
                m_we <= s_twb;
                m_wa <= s_twa;
                m_wd <= std_logic_vector(x_r(11 downto 2) or (9 downto 0 => x_ov));
            end if;
            -- q(15): the difference is in x_a
            m_n1 <= x_a(12);
            m_a  <= unsigned(x_a(11 downto 0)) xor (11 downto 0 => x_a(12));
            -- q(16)
            m_n2 <= m_n1;
            v_k := to_unsigned(470, 9);
            if s_vc(1) = '1' and s_il = '1' then                                -- (the two fields of an SD frame see a level edge half a line apart)
                v_k := to_unsigned(426, 9);
            end if;
            m_u  <= resize(m_a, 13) + v_k;
            -- q(17): the octave and seven bits below it
            m_n3 <= m_n2;
            m_z  <= '0';
            if m_u(12) = '1' then
                m_e <= "11"; m_m <= m_u(11 downto 5);
            elsif m_u(11) = '1' then
                m_e <= "10"; m_m <= m_u(10 downto 4);
            elsif m_u(10) = '1' then
                m_e <= "01"; m_m <= m_u(9 downto 3);
            else
                m_e <= "00"; m_m <= m_u(8 downto 2);
                m_z <= not m_u(9);
            end if;
            -- q(18)
            v_v := (m_e & m_m) + f_log(m_m(6 downto 2));
            if m_z = '1' then
                m_v <= "1000000000";
            else
                m_v <= not m_n3 & (v_v xor (8 downto 0 => m_n3));
            end if;
            m_l  <= s_sq1;
            -- q(19): with interlace, half way from the last field's word (its lines lay half a line higher or lower); so also where its own
            -- lights are all or most of what there is, whose rings are wide enough to show how they are rounded
            s_hw <= s_il or s_nc(6) or (s_nc(5) and s_nc(4));
            v_n  := resize(m_v, 13) + m_l;
            if s_hw = '1' then
                s_mwd <= std_logic_vector(v_n(10 downto 1));
            else
                s_mwd <= std_logic_vector(m_v);
            end if;
            s_mwe <= q(19) and s_twb;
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
                when 6      => c_in <= s_sw(0) & (14 downto 0 => '0');
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= z_run & (14 downto 0 => '0');
                when 9      => c_in <= (15 downto 1 => '0') & not s_sw(3);
                when 10     => c_in <= x"000" & "00" & s_vc;
                when 11     => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 12     => c_in <= "01" & (13 downto 0 => s_il);
                when 13     => c_in <= '0' & s_roq(15 downto 8) & "1000000";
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
    w_b   <= c_ow and c_ir(8) and c_ir(0);
    w_ro  <= c_ow and c_ir(7) and c_ir(4);
    w_nc  <= c_ow and c_ir(7) and c_ir(2);
    w_fc  <= c_ow and c_ir(7) and c_ir(1);
    w_gk  <= c_ow and c_ir(8) and c_ir(3);
    w_g0  <= c_ow and c_ir(8) and c_ir(2);
    w_gy  <= c_ow and c_ir(8) and c_ir(1);
    w_m   <= c_ow and c_ir(7) and c_ir(0);
    w_th  <= c_ow and c_ir(6) and c_ir(4);
    w_dx  <= c_ow and c_ir(6) and c_ir(3);
    w_dy  <= c_ow and c_ir(6) and c_ir(2);
    w_fl  <= c_ow and c_ir(6) and c_ir(1);
    w_ph  <= c_ow and c_ir(6) and c_ir(0);
    w_adr <= c_ow and c_ir(5) and c_ir(4);
    w_py  <= c_ow and c_ir(5) and c_ir(3);
    w_pd  <= c_ow and c_ir(5) and c_ir(2);
    w_las <= c_ow and c_ir(5) and c_ir(0);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x   = '1' then c_xr  <= std_logic_vector(c_a(1 downto 0)); end if;
            if w_b   = '1' then s_bc  <= unsigned(c_a(14 downto 7)); end if;
            if w_ro  = '1' then s_ro  <= unsigned(c_a(15 downto 3)); end if;
            if w_nc  = '1' then s_nc  <= unsigned(c_a(15 downto 9)); end if;
            if w_fc  = '1' then s_fc  <= unsigned(c_a(12 downto 0)); end if;
            if w_gk  = '1' then s_gk  <= unsigned(c_a(14 downto 0)) & '0'; end if;
            if w_g0  = '1' then s_g0  <= unsigned(c_a(14 downto 0)) & '0'; end if;
            if w_gy  = '1' then s_gy  <= unsigned(c_a(12 downto 6)); end if;
            if w_m   = '1' then
                s_m  <= unsigned(c_a(8 downto 3));
                s_ms <= '0';
                if c_a(8 downto 6) = "000" then
                    s_m  <= unsigned(c_a(5 downto 0));
                    s_ms <= '1';
                end if;
            end if;
            if w_th  = '1' then s_th  <= unsigned(c_a(15 downto 9)); end if;
            if w_dx  = '1' then s_dx  <= unsigned(c_a(10 downto 0)); end if;
            if w_dy  = '1' then s_dy  <= unsigned(c_a(10 downto 0)); end if;
            if w_fl  = '1' then s_fl  <= unsigned(c_a(15 downto 0)); end if;
            if w_las = '1' then s_las <= c_a(16); end if;
            if w_adr = '1' then s_adr <= c_a(0) & unsigned(c_a(15 downto 8)); end if;
            if w_py  = '1' then s_py  <= std_logic_vector(c_a(14 downto 7)); end if;
            s_fr <= '0';
            if s_dx /= 0 then
                s_fr <= '1';
            end if;
            -- a palette's word: the light, handed out before, and a colour
            s_pwa <= s_adr(7 downto 0);
            s_pwd <= s_py & std_logic_vector(c_a(14 downto 7));
            s_pwe <= w_pd and not s_adr(8);
            s_gwe <= w_pd and s_adr(8);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The map for the next line, one column a cell: b + (a - b) (1 - t)^2 / 2 + (c - b) t^2 / 2, a / b / c = the rows above / at / below,
    -- and beside it how steep it is down the screen, (a - c) / 2, in 1/32 of a ring a line.
    -- Value (r_cb) and slope (the end of r_mo) are written into one bank while the other is drawn. r_cb also keeps the row between the passes.
    ---------------------------------------------------------------------------
    p_rmp : process(clk)
    begin
        if rising_edge(clk) then
            if s_mwe = '1' then
                r_mp(to_integer(s_twa)) <= s_mwd;
            end if;
            s_mpq <= r_mp(to_integer(s_mra));
        end if;
    end process;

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

    s_mp <= resize(shift_left(resize(s_mph, C_PB + 10), 4) + s_mpl, C_PB + 9);

    p_red : process(clk)
        variable v_b : unsigned(5 downto 0);
        variable v_t : unsigned(7 downto 0);
        variable v_d : signed(C_PB downto 0);
        variable v_w : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            case to_integer(c_h) is
                when 0      => v_b := s_va;
                when 1      => v_b := s_vb;
                when others => v_b := s_vd;
            end case;
            if q(15) = '1' then                                                 -- (the word that is about to be replaced, see p_mom)
                s_mra <= s_twa;
            else
                s_mra <= f_ma(v_b, c_g);
            end if;
            s_sq1 <= unsigned(s_mpq);
            s_sq2 <= s_sq1;
            if c_h = 3 then
                s_ra <= s_sq1;
            end if;
            if c_h = 4 then
                s_rb <= s_sq1;
            end if;
            s_dn <= f_s(s_ra) - f_s(s_sq1);
            v_t := s_fy(15 downto 8);
            v_d := f_s(s_sq2) - f_s(s_sq1);
            case to_integer(c_h) is
                when 4      => s_ma <= v_d;                                           s_mb <= s_wa;
                when 5      => s_ma <= not v_d;                                       s_mb <= s_wc;
                when 6      => s_ma <= s_dn xor (C_PB downto 0 => s_dn(C_PB));        s_mb <= '0' & s_gy;
                when 7      => s_ma <= signed(resize(v_t, C_PB + 1));                 s_mb <= v_t;
                when others => s_ma <= signed(resize(not v_t, C_PB + 1));             s_mb <= not v_t;
            end case;
            s_mpl <= f_mul(s_ma, s_mb(3 downto 0));
            s_mph <= f_mul(s_ma, s_mb(7 downto 4));
            if c_h = 5 then
                s_sum <= signed(resize(s_rb & "100000000", C_PB + 10));
            else
                s_sum <= s_sum + resize(s_mp, C_PB + 10);
            end if;
            if c_q8 = '1' then
                s_wc <= unsigned(s_mp(15 downto 8));
            end if;
            if c_q9 = '1' then
                s_wa <= unsigned(s_mp(15 downto 8));
            end if;

            s_bwe <= '0';
            s_bsl <= '0';
            if c_h = 8 then
                v_w := unsigned(s_mp(11 downto 8));
                if s_mp(C_PB + 8 downto 12) /= 0 then
                    v_w := "1111";
                end if;
                s_bwa <= (not c_bk) & c_g;
                s_bwd <= "00" & std_logic_vector(s_sum(C_PB + 8 downto 5));
                s_bws <= std_logic_vector(v_w);
                s_bwe <= c_run and not (c_g(6) and c_g(4));
                s_bsl <= c_run and not (c_g(6) and c_g(4));
            elsif q(12) = '1' then
                s_bwa <= f_th(s_cw);
                s_bwd <= "0000" & std_logic_vector(x_r);
                s_bwe <= q_a;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The walk along the line. P = the map's columns on this line, less its middle, x a gain that makes 2 N^2 P = 2^18 x rings (N = a cell's
    -- width in pixels), so that the walk's own factor 2 N^2 cancels and the phase is a slice of d_v. Inside a cell the slope changes evenly:
    --   d_v += d_s;  d_s += 2 e(g), or e(g) + e(g + 1) where a cell ends;  e(g) = P(g+1) - 2 P(g) + P(g-1)
    -- d_v = 2^18 x (rings here - rings at the line's start) at t13, all modulo 128 rings.
    -- Three cells of its own after every line prepare the next one: column 0 x another gain = the phase it starts with, then columns 0 and 1;
    -- cell g of the line itself then works on column g + 2.
    ---------------------------------------------------------------------------
    p_walk : process(clk)
    begin
        if rising_edge(clk) then
            if c_end = '1' and (c_pre = '0' or z_n(3) = '1') then
                d_go <= '1';
                d_rp <= (others => '0');
            elsif c_h = s_cm1 then
                d_go <= '0';
                if d_go = '1' then
                    d_st <= "01";
                elsif d_st = 1 then
                    d_st <= "10";
                elsif d_st = 2 then
                    d_st <= "11";
                    d_rp <= to_unsigned(1, 7);
                elsif d_st = 3 then
                    d_st <= "00";
                    d_rp <= to_unsigned(2, 7);
                elsif c_run = '1' and d_rp /= 79 then
                    d_rp <= d_rp + 1;
                end if;
            end if;
            if c_h = 1 then                               -- (at other times the RAM is read for pass B)
                d_rq <= unsigned(s_cbq(C_PB + 3 downto 0));
            end if;
            if c_h = 3 then                               -- (and the slope comes out of the moment's memory, see p_mom)
                d_rw <= unsigned(m_o(3 downto 0));
            end if;
            -- the product's three parts
            if c_h = 6 then
                d_gs <= resize(x_p(22 downto 2), 22);
            elsif c_q8 = '1' or c_q9 = '1' then
                d_gs <= shift_right(d_gs, 6) + x_p(22 downto 2);
            end if;
            if c_h = 8 then
                d_sd <= d_st;
                d_e  <= '0';
                if d_st /= 0 or c_run = '1' then
                    d_e  <= '1';
                    d_wa <= d_rw;
                    d_wb <= d_wa;
                    d_wc <= d_wb;
                end if;
            end if;
            d_z <= d_z(4 downto 3) & (c_q9 and d_e);
            if d_z(3) = '1' then
                if d_sd = 1 then
                    d_r0 <= unsigned(d_gs(16 downto 2));
                else
                    d_rl <= d_gs(19 downto 2);
                    d_dn <= resize(d_gs(19 downto 2), 19) - resize(d_rl, 19);
                end if;
            end if;
            if d_z(4) = '1' then
                if d_sd = 2 then
                    d_dl <= (others => '0');
                else
                    d_dl <= d_dn;
                end if;
                d_en <= resize(d_dn, 20) - resize(d_dl, 20);
            end if;
            if d_z(5) = '1' then
                d_es <= resize(d_ec, 21) + resize(d_en, 21);
            end if;
            if s_av(12) = '0' then
                d_ec <= (others => '0');
                d_s  <= (others => '0');
            elsif c_h = 6 then
                d_ec <= d_en;
                d_s  <= d_s + resize(d_es, 23);
            else
                d_s  <= d_s + resize(d_ec & '0', 23);
            end if;
            if s_av(13) = '0' then
                d_v <= (others => '0');
            else
                d_v <= d_v + unsigned(resize(d_s, 25));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The rings. A register at tN holds pixel s_x - (N - 5): its number is odd when s_x is (N odd), or when s_x is not (N even).
    -- Phase, how fine the rings are here, straight fringes and flow; the place in the ring and the colour; how much of it shows.
    ---------------------------------------------------------------------------
    p_ring : process(clk)
        variable v_a  : unsigned(9 downto 0);
        variable v_d  : signed(7 downto 0);
        variable v_n  : std_logic;
        variable v_ay : unsigned(5 downto 0);
        variable v_f  : unsigned(6 downto 0);
        variable v_h  : unsigned(7 downto 0);
        variable v_e  : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            -- t14: the phase, 7.8 rings; rings a pixel, 1/64
            e14_ph <= d_r0 + d_v(24 downto 10);
            v_a := unsigned(d_s(21 downto 12)) xor (9 downto 0 => d_s(22));
            if v_a(9 downto 6) /= 0 then
                e14_ax <= (others => '1');
            else
                e14_ax <= v_a(5 downto 0);
            end if;
            v_d := f_s(d_wc & "000") - f_s(e14_ay);
            e14_ay <= unsigned(signed(e14_ay) + v_d(7 downto 2));

            -- t15
            v_n    := e14_ph(14) and not s_fr;
            e15_pa <= e14_ph xor (14 downto 0 => v_n);
            e15_sd <= '0';
            if e14_ph(14) = '1' and e14_ph(13 downto 3) /= "11111111111" then      -- got darker (by more than nothing)
                e15_sd <= s_sw(3);
            end if;
            v_ay := '0' & e14_ay(6 downto 2);
            if e14_ax > v_ay then
                e15_ma <= e14_ax;
                e15_mi <= v_ay(5 downto 1);
            else
                e15_ma <= v_ay;
                e15_mi <= e14_ax(5 downto 1);
            end if;
            if s_av(15) = '1' then
                e15_ca <= e15_ca + s_dx;
            else
                e15_ca <= s_cl;
            end if;
            if s_fld = '1' or s_nav(10) = '1' then
                s_cl <= s_fl & "0000";
            elsif s_av(7) = '1' and s_av(6) = '0' then
                s_cl <= s_cl + s_dy;
            end if;

            -- t16
            e16_pf <= e15_pa(12 downto 0) + e15_ca(19 downto 7);
            if s_fr = '1' or e15_pa(14 downto 8) /= 0 then
                e16_am <= (others => '1');
            else
                e16_am <= f_amt(e15_pa(7 downto 2));
            end if;
            e16_w  <= resize(e15_ma, 7) + e15_mi;
            e16_sd <= e15_sd;

            -- t17: the place in the ring, folded at its middle, with a fixed 2 x 2 dither; colour, 7/32 of a turn a ring; from 1/5 of a ring
            -- a pixel on rings melt, at 7/16 they are gone (16)
            v_f := '0' & (e16_pf(6 downto 1) xor (5 downto 0 => e16_pf(7)));
            if (e16_pf(0) xor e16_pf(7)) = '1' and (s_x(0) xor s_ln(0)) = '1' then
                v_f := v_f + 1;
            end if;
            e17_f <= v_f(5 downto 0) or (5 downto 0 => v_f(6));
            e17_h <= shift_left(e16_pf, 3) - e16_pf;
            if e16_w < 13 then
                e17_m <= "00000";
            elsif e16_w > 27 then
                e17_m <= "10000";
            else
                e17_m <= resize(e16_w - 12, 5);
            end if;
            e17_am <= e16_am;
            e17_sd <= e16_sd;

            -- t18: the profile comes from the ROM; which of 64 colours, and of which half of the palette
            v_h := e17_h(12 downto 5) + ((s_x(0) xor s_ln(0)) & (s_x(1) xor s_ln(0)));
            e18_h  <= e17_sd & (v_h(7) xor e17_sd) & v_h(6 downto 2);
            e18_m  <= e17_m;
            e18_am <= e17_am;
            -- t19
            e19_p  <= unsigned(s_roq(7 downto 0));
            e19_m  <= e18_m;
            e19_h  <= e18_h;
            e19_am <= e18_am;
            -- t20: how far from its average (what fine rings melt into)
            if s_las = '1' then
                e20_d <= to_signed(109, 9) - f_s(e19_p);
            elsif s_sw(2) = '1' then
                e20_d <= to_signed(55, 9) - f_s(e19_p);
            else
                e20_d <= to_signed(121, 9) - f_s(e19_p);
            end if;
            e20_p  <= e19_p;
            e20_m  <= e19_m;
            e20_h  <= e19_h;
            e20_am <= e19_am;
            -- t21
            e21_q  <= f_mul(e20_d, e20_m);
            e21_p  <= e20_p;
            e21_h  <= e20_h;
            e21_am <= e20_am;
            -- t22
            e22_p  <= e21_p + unsigned(e21_q(11 downto 4));
            e22_h  <= e21_h;
            e22_am <= e21_am;
            -- t23
            e23_b  <= resize(unsigned(f_mul(f_s(e22_p), e22_am)), 13);
            e23_am <= e22_am;
            -- t24: how much colour (93 = as it is); what is more than 98 of it in a line goes to white; how much ground (62 = all)
            e24_k <= (others => '0');
            e24_b <= e23_b(12 downto 6);
            if e23_b(12 downto 6) > 98 and s_las = '0' then
                v_e   := resize(e23_b(12 downto 6) - 98, 5);
                e24_k <= v_e;
                e24_b <= 98 - resize(v_e & '0', 7);
            end if;
            if s_las = '1' then
                if s_sw(1) = '1' then
                    e24_g <= (e23_am & '0') - e23_b(12 downto 7);
                else
                    e24_g <= 62 - e23_b(12 downto 7);
                end if;
            elsif s_sw(1) = '1' then
                e24_g <= (others => '0');
            else
                e24_g <= not e23_am & '0';
            end if;
        end if;
    end process;

    -- the constant ROM: a ring's profile while the picture is drawn, the sets of colours for the processor in vertical blanking
    s_rad <= s_adr(7 downto 0) when s_nav(10) = '1' else s_las & s_sw(2) & e17_f;

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            s_roq <= C_ROM(to_integer(s_rad));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The ground: the live light, in 128 steps with the 2 x 2 dither; laser light is grainy where it lands (x 0.75 .. 1.22, the same place, the same grain)
    ---------------------------------------------------------------------------
    p_grd : process(clk)
        variable v_i : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- the grain: a shift register, four steps a place (2 x 2 pixels at 1080 lines, 1 x 2 at 720); every line (or pair of lines) starts
            -- where the one above it was at place 704, so the same place has the same grain in every field
            if s_vc = "00" then
                n_a <= s_x(10 downto 1);
            else
                n_a <= s_x(9 downto 0);
            end if;
            n_c <= '0';
            if n_a = 704 and s_av(6) = '1' and (s_ln(0) = '1' or s_vc(1) = '1' or s_il = '1') then
                n_c <= '1';
            end if;
            if s_nav(10) = '1' then
                n_l <= x"5A6C3";
            elsif n_c = '1' then
                n_l <= n_s;
            end if;
            if s_av(5) = '1' and s_av(6) = '0' then
                n_s <= n_l;
            elsif s_vc /= "00" or s_x(0) = '0' then
                n_s <= n_s(15 downto 0) & (n_s(19 downto 16) xor n_s(16 downto 13));
            end if;
            n_h <= "1000";
            if s_las = '1' then
                n_h <= n_s(3 downto 0);
            end if;
            -- t20, t21
            e20_ga <= resize(unsigned(f_mul(f_s(l_y), n_h)), 14);
            e20_gb <= resize(l_y, 12) + (l_y & '0');
            e21_g  <= resize(e20_ga, 16) + (e20_gb & "000");
            -- t22: nothing below black (8), nothing beyond white (117)
            v_i := e21_g(15 downto 6) + ((s_x(0) xor s_ln(0)) & (s_x(1) xor s_ln(0)));
            if v_i(9 downto 2) > 117 then
                e22_g <= to_unsigned(117, 7);
            else
                e22_g <= v_i(8 downto 2);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The two palettes; Cb for even pixels, Cr for odd ones
    ---------------------------------------------------------------------------
    p_pal : process(clk)
    begin
        if rising_edge(clk) then
            if s_pwe = '1' then
                r_pl(to_integer(s_pwa)) <= s_pwd;
            end if;
            s_plq <= r_pl(to_integer(e22_h & not s_x(0)));
        end if;
    end process;

    p_gpl : process(clk)
    begin
        if rising_edge(clk) then
            if s_gwe = '1' then
                r_gd(to_integer(s_pwa)) <= s_pwd;
            end if;
            s_gdq <= r_gd(to_integer(e22_g & not s_x(0)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- ground x its share + ring x its share + white
    ---------------------------------------------------------------------------
    p_mix : process(clk)
        variable v_u : signed(14 downto 0);
        variable v_y : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            -- t24
            e24_cy <= unsigned(s_plq(15 downto 8));
            e24_cc <= signed(not s_plq(7) & s_plq(6 downto 0));
            e24_gy <= unsigned(s_gdq(15 downto 8));
            e24_gc <= signed(not s_gdq(7) & s_gdq(6 downto 0));
            -- t25
            e25_c0 <= f_mul(f_s(e24_cy), e24_b(2 downto 0));
            e25_c1 <= f_mul(f_s(e24_cy), e24_b(6 downto 3));
            e25_g0 <= f_mul(f_s(e24_gy), e24_g(2 downto 0));
            e25_g1 <= f_mul(f_s(e24_gy), e24_g(5 downto 3));
            e25_u0 <= f_mul(e24_cc, e24_b(2 downto 0));
            e25_u1 <= f_mul(e24_cc, e24_b(6 downto 3));
            e25_v0 <= f_mul(e24_gc, e24_g(2 downto 0));
            e25_v1 <= f_mul(e24_gc, e24_g(5 downto 3));
            e25_k  <= e24_k;
            -- t26
            e26_c <= resize(e25_c0, 16) + shift_left(resize(e25_c1, 16), 3);
            e26_g <= resize(e25_g0, 16) + shift_left(resize(e25_g1, 16), 3);
            e26_k <= resize(e25_k & "0000", 10) + (e25_k & "000");
            v_u   := (resize(e25_u0, 15) + shift_left(resize(e25_u1, 15), 3)) + (resize(e25_v0, 15) + shift_left(resize(e25_v1, 15), 3));
            e26_u <= v_u(13 downto 4);
            -- t27
            v_y   := resize(e26_c, 17) + resize(e26_g, 17);
            e27_y <= v_y(16 downto 4) + f_s(e26_k);
            e27_u <= e26_u;
            -- t28 (C_E): both colours of a pair of pixels are held for the pair
            if e27_y(12 downto 10) /= "000" then
                s_ey <= (others => '1');
            else
                s_ey <= unsigned(e27_y(9 downto 0));
            end if;
            if s_x(0) = '0' then
                s_eu <= e27_u;
                s_ev <= e26_u;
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
