-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Krackle
-- Author:              czartroniks
--
-- The camera as a cosmic comic page. The scene's light and a slow wild noise together are an energy, and that is printed in five flat colours.
-- Round black dots in three sizes pile up along the borders between the colours, the figure is inked over it, stars show where it is dark.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch, source, field start s_fld, counters
--   p_osc     the built-in picture for S11 = Osc
--   p_cell    the cell clock (24 / 16 / 9 pixels a cell), the rows of cells coming in and going out, which line does which pass
--   p_rca, p_cap    cells coming in, 80 x 45 of them: their sums, line after line, in r_ca. Its other half: the ink's level, column by column
--   p_pas     the passes: less the dark bound, x gain, camera strength; and into the map r_mp, slowly, and never for less than a whole step
--   p_srv     counts the cells beyond a line for the automatic levels
--   p_rpm, p_cpu    a tiny processor. Once a field: knobs, levels, the grids of the dots. All the time: the table of noise r_nt, 42 x 24 points, three
--             sizes added up. In between, by interrupt: the numbers of every line and the next row of dots. Its program is in this file, in the
--             lines that start with "--|"; the table r_pm below them is made from those lines. p_reg = what it hands out
--   p_rmp, p_rnt, p_rcb, p_red    the energy of the next line, a number a column: map and noise, each as a quadratic B-spline
--   p_walk    along the line: the same curve pixel by pixel, and which of the five colours it is
--   p_ink     the ink: the live light against the map
--   p_rnd     the random numbers r_rn, shared by the dots, the stars and the noise
--   p_row     the row engine: how big every dot of a row is (r_rh), long before the beam gets there
--   p_tab, p_dot    the painter: where each dot that reaches the next line starts and ends on it
--   p_lin, p_mrg, p_rdr     the line's dots r_ln: two banks, four pixels a word; cleared as they are read
--   p_str     stars, newsprint
--   p_ray     the rays: angle and distance from the middle of the picture (CORDIC)
--   p_mix     one over the other; the colours
--   p_out     [1 2 1] on Y, U and V, blanking gate, U / V swapped for the hardware
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it:  t5 the light    t13 the energy    t15 its colour, stars and dots
-- t16 ink    t21 rays    t24 the colour's light and tint    t28 data_out.   "cN" = the same for the painter's dots, from their random number's address on.
-- Lengths are in units: 1080-line pixels. A pixel is 2, 3 or 4 half units (1080 / 720 / SD); SD shows the middle 1440 units.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture krackle of program_top is

    constant C_E   : natural := 24;            -- the engine's last stage
    constant C_LAT : natural := C_E + 4;       -- data_in -> data_out, a multiple of 4 (TOML: processing_delay_clks)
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

    -- the place of a cell in a map of 48 rows of 80: the last 16 columns lie behind row 47
    function f_ma(r : unsigned(5 downto 0); c : unsigned(6 downto 0)) return unsigned is
    begin
        if c(6) = '1' then
            return "11" & r & c(3 downto 0);
        end if;
        return r & c(5 downto 0);
    end function;

    -- the place of a point in the noise's table of 24 rows of 42: 32 of a row together, then rows of 8, then rows of 2
    function f_na(r : unsigned(4 downto 0); c : unsigned(5 downto 0)) return unsigned is
    begin
        if c(5) = '0' then
            return r & c(4 downto 0);
        elsif c(3) = '0' then
            return "11" & r & c(2 downto 0);
        end if;
        return "1111" & r & c(0);
    end function;

    -- the place of a dot's size: four rows of 128 for the finest grid, of 64 for the others
    function f_ra(g, s : unsigned(1 downto 0); c : unsigned(6 downto 0)) return unsigned is
    begin
        if g(1) = '1' then
            return '0' & s & c;
        end if;
        return '1' & g(0) & s & c(5 downto 0);
    end function;

    -- a + b / 2 ** i, or a - b / 2 ** i where s = '1'; the shifted number is rounded
    function f_rot(a, b : signed; i : natural; s : std_logic) return signed is
        variable t : signed(b'length - 1 downto 0);
        variable u, v : signed(a'length downto 0);
        variable c : std_logic;
    begin
        t := b;
        c := s;
        if i > 0 then
            c := s xor t(i - 1);
        end if;
        u := a & '1';
        v := resize(shift_right(t, i), a'length) & '0';
        v := v xor (a'length downto 0 => s);
        v(0) := c;
        u := u + v;
        return u(a'length downto 1);
    end function;

    -- v >= c for a fixed c
    function f_ge(v : unsigned(11 downto 0); c : natural) return std_logic is
        constant k : unsigned(11 downto 0) := to_unsigned(c, 12);
        variable g : std_logic;
    begin
        g := '1';
        for i in 0 to 11 loop
            if k(i) = '1' then
                g := v(i) and g;
            else
                g := v(i) or g;
            end if;
        end loop;
        return g;
    end function;

    -- two votes of three
    function f_ma3(a, b, c : std_logic) return std_logic is
    begin
        return (a and b) or (a and c) or (b and c);
    end function;

    -- three votes of five
    function f_m5(v : std_logic_vector(4 downto 0)) return std_logic is
        variable t : std_logic_vector(31 downto 0);
        variable n : natural;
    begin
        for i in 0 to 31 loop
            n := (i mod 2) + (i / 2) mod 2 + (i / 4) mod 2 + (i / 8) mod 2 + i / 16;
            t(i) := '0';
            if n > 2 then
                t(i) := '1';
            end if;
        end loop;
        return t(to_integer(unsigned(v)));
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_ink  is array (0 to 2047) of std_logic_vector(1 downto 0);
    type t_r8   is array (0 to 511)  of std_logic_vector(7 downto 0);
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_n10  is array (0 to 1023) of std_logic_vector(9 downto 0);
    type t_rho  is array (0 to 1023) of std_logic_vector(7 downto 0);
    type t_map  is array (0 to 4095) of std_logic_vector(C_PB - 1 downto 0);
    constant C_PMA : natural := 10;                                                      -- the processor's memory: addresses, words
    constant C_PMN : natural := 1024;
    constant C_GT  : natural := 1;                                                       -- the painter's table in it, / 16
    type t_pm   is array (0 to C_PMN - 1) of std_logic_vector(15 downto 0);

    -- 0 .. 511 = a distance in 1/512 of a grid's pitch -> its square, 255 = that of the largest dot there is (.8625 of the pitch)
    function f_tsq return t_r8 is
        variable r : t_r8;
        variable v : integer;
    begin
        for i in 0 to 511 loop
            v := (i * i * 4 + 1523) / 3047;
            if v > 255 then v := 255; end if;
            if i < 128 then v := (i * i * 16 + 1523) / 3047; end if;
            r(i) := std_logic_vector(to_unsigned(v, 8));
        end loop;
        return r;
    end function;

    -- 0 .. 255: the square root of the same scale, x .8625 x 256.  256 .. 511: how much a dot wants to be there, by the energy under its
    -- middle: 1 on the border between two colours, less beside it (the distance's power of 1.5: a dot begins small)
    function f_trt return t_r8 is
        variable r : t_r8;
        variable k, b, m : integer;
        type t_c is array (0 to 2) of integer;
        constant c : t_c := (2764, 9985, 23113);                    -- the three borders x 100, 38 less (the energy's scale: see p_red)
        constant w : t_c := (2756, 3348, 1812);                     -- half as wide as this
    begin
        for i in 0 to 255 loop
            k := 0;                                                 -- (k + .5)^2 > i * 190.44
            for j in 0 to 255 loop
                if (2 * j + 1) * (2 * j + 1) * 25 <= i * 19044 then k := j + 1; end if;
            end loop;
            r(i) := std_logic_vector(to_unsigned(k, 8));
            m := 0;
            for j in 0 to 2 loop
                b := 255 - (abs (i * 100 - c(j)) * 255) / w(j);
                if b > m then m := b; end if;
            end loop;
            k := 0;
            for j in 1 to 255 loop
                if (2 * j - 1) * (2 * j - 1) * 255 <= 4 * m * m * m then k := j; end if;
            end loop;
            r(256 + i) := std_logic_vector(to_unsigned(k, 8));
        end loop;
        return r;
    end function;

    -- the colours, light (0 .. 703) / 12, Cb / 32, Cr / 32, by set, newsprint's darker dots, code: 0 .. 4 the five of the set from the
    -- darkest on, 5 black, 6 the lightest a little darker, 7 white
    function f_tco return t_r16 is
        type t_c is array (0 to 74) of integer;
        constant c : t_c := (  4,   2,  16,   50,   5,  66,  100,  18,  44,  100,  72,   8,  100, 100,  92,     -- Cosmic
                               3,   0,  10,   20,   5,  55,    5,  45,  95,   25,  95, 100,  100, 100, 100,     -- Cold
                               5,   0,   0,   60,   2,   8,  100,  36,   2,  100,  85,  10,  100, 100,  85,     -- Fire
                               0,   5,   5,    2,  35,  30,   15,  80,  25,   85, 100,  15,  100, 100,  90,     -- Radiation
                               2,   2,   2,   25,  25,  25,   55,  55,  55,   85,  85,  85,  100, 100, 100);    -- Black and white
        variable t : t_r16;
        variable s, k, r, g, b, y, u, v, w : integer;
    begin
        for i in 0 to 255 loop
            s := (i / 16) mod 8;
            if s > 4 then s := 4; end if;
            k := i mod 8;
            w := 100;
            if (i / 8) mod 2 = 1 then w := 72; end if;
            if k = 6 then w := (w * 9) / 10; k := 4; end if;
            if k = 5 then
                r := 2; g := 1; b := 3;
            elsif k = 7 then
                r := 100; g := 100; b := 100;
            else
                r := c(15 * s + 3 * k); g := c(15 * s + 3 * k + 1); b := c(15 * s + 3 * k + 2);
            end if;
            y := 299 * r + 587 * g + 114 * b;                                                -- 0 .. 100,000
            u := (((1000 * b - y) / 100) * 564 * w) / 100000;                                -- x 1/1000 of the range
            v := (((1000 * r - y) / 100) * 713 * w) / 100000;
            u := ((u * 865) / 1000 + 512 + 16) / 32;                                         -- + 16
            v := ((v * 865) / 1000 + 512 + 16) / 32;
            y := (((y / 100) * w) / 100 * 703 + 6000) / 12000;
            t(i) := std_logic_vector(to_unsigned(y, 6)) & std_logic_vector(to_unsigned((u + 16) mod 32, 5)) & std_logic_vector(to_unsigned((v + 16) mod 32, 5));
        end loop;
        return t;
    end function;

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536;  shr n;  jmp, jn (a < 0), jp (a >= 0);  <name an input, >name an output
    --   m[x], m[b]: x or its lowest bit further.  @, ^, =: the address of a number, a jump to a place, an instruction, as a number
    --
    --| .in  k1 0
    --| .in  k2 1
    --| .in  k3 2
    --| .in  k4 3
    --| .in  k5 4
    --| .in  k6 5
    --| .in  fld 6               ; < 0: a new field has begun
    --| .in  p12 7
    --| .in  n 8                 ; cells counted beyond the line, 0 .. 512
    --| .in  tick 9              ; < 0: a line has begun
    --| .in  cls 10              ; 0 = 1080 lines, 1 = 720, 2 = 576, 3 = 480; + 4 interlaced
    --| .in  ft 11               ; sixtieths of a second in a field: 1 or 2
    --| .in  rn 12               ; the random number asked for with >ra, +-13,700 (waits until it is there)
    --| .in  busy 13             ; < 0: the row engine works
    --| .in  sd 14               ; < 0: 480 or 576 lines
    --| .out x 8 4
    --| .out thr 8 3
    --| .out low 8 2
    --| .out g 8 1
    --| .out nc 8 0
    --| .out fc 7 4
    --| .out fd 7 3              ; the new field has been seen
    --| .out go 7 2              ; the painter starts on the next line
    --| .out kick 7 1            ; an interrupt
    --| .out rti 7 0             ; back from it
    --| .out ra 6 4
    --| .out na 6 3
    --| .out nd 6 2
    --| .out rr 6 1              ; a row of dots: random base, slot (grid: x)
    --| .out rpx 6 0             ; its pitch across, 3.8 cells of the map
    --| .out rx0 5 4             ; where it starts
    --| .out rpy 5 3             ; pitch down
    --| .out ryc 5 2             ; its top; and off it goes
    --| .out kf 5 1
    --| .out rng 5 0
    --| .out ia 8 4 h
    --| .out ib 8 3 h
    --| .out set 8 2 h
    --| .out ry 8 1 h
    --| .const C_GT px 16
    --|
    --| start:  jmp  init
    --|         jmp  line
    --| .data
    --| zero:   0
    --| one:    1
    --| two:    2
    --| three:  3
    --| four:   4
    --| five:   5
    --| eight:  8
    --| m1:     -32768
    --| c128:   128
    --| c256:   256
    --| nxr:    16#5901#             ; the next row of dots: 89 words further, the next slot
    --| k89:    16#5900#
    --| cell:   20640                ; a cell of the noise's lattice: five points of the table are one large cell, 2 1/2 a middle one, 1 1/4 a small one
    --| .align 16
    --| px:     0, 0, 0              ; read by the painter: pitch 7.5 pixels
    --| lim:    4
    --| x0:     0, 0, 0              ;   where the first column starts, 1/32 pixel
    --| lu:     0
    --| yf:     0, 0, 0              ;   the line's place in its row of dots, 0.15 - 1
    --| kp:     0
    --| rs:     0, 0, 0              ;   the upper of its three rows: random base, slot
    --| kc:     0
    --| iy:     0, 0, 0              ; a line, 0.15 of the pitch
    --| sx:     0
    --| led:    8, 8, 8              ; rows of dots ready
    --| ph:     0
    --| mk:     0, 0, 0              ; the next to be made: random base, slot
    --| fc:     0
    --| pc:     0, 0, 0              ;   pitch across, 3.8 cells of the map
    --| low:    0
    --| py:     0, 0, 0              ;   pitch down
    --| nc:     0
    --| xc:     0, 0, 0              ;   start across, cells
    --| amp:    0
    --| yc:     0, 0, 0              ;   top, cells
    --| lev:    0
    --| h:      14731, 11130, 21606, 13094
    --| h5:     0, 32736, 0, 16368
    --| e:      14731, 11130, 21606, 13094
    --| e5:     0, 32736, 0, 16368
    --| st:     512, 512, 512, 512
    --| tg:     4096, 4096
    --| us:     4096, 4096
    --| r:      23000, 8192
    --| y:      5836, 16384
    --| rr:     0, 0, 0              ; the noise at the two lattice columns beside the point, for each size
    --| afx:    0
    --| ll:     0, 0, 0
    --| afy:    0
    --| ra:     0, 0, 0              ;   the right column's random address
    --| fa:     0
    --| tx:     0, 0, 0              ;   the point's place between them, - 1
    --| fb:     0
    --| tx0:    -9000, -15000, -4000
    --| rk:     0
    --| ix0:    0, 16#4700#, 16#9100#
    --| ryn:    0
    --| rb0:    16#1300#, 16#6500#, 16#C200#
    --| sum:    0
    --| ty0:    -12000, -6000, -17000
    --| na:     0
    --| ty:     0, 0, 0
    --| nend:   0
    --| rb:     0, 0, 0
    --| sg:     0
    --| vy:     0, 0, 0
    --| nr:     0
    --| tq:     0, 0, 0
    --| opx:    0
    --| dx:     4128, 8256, 16512
    --| opy:    0
    --| ixs:    256, 512, 1024       ; five points further on (standard definition starts there)
    --| ov:     0
    --| nb:     0, 0, 0              ; the row's three parts in the table: 2, 8 and 32 points
    --| ox:     0
    --| nbs:    960, 768, 0
    --| jc:     0
    --| nst:    2, 8, 32
    --| xv:     0
    --| set:    0, 0, 0, 0           ; the smoothed places of five points
    --|         0, 0, 0, 0
    --|         0, 0, 0, 0
    --|         0, 0, 0, 0
    --|         0, 0, 0, 0
    --| oc:     0, 0, 0, 0           ; the own lights: x, x, y, y, 768 a point
    --| oph:    8000, 28000, 20000, -14000
    --| osp:    37, -53, 29, 43
    --| org:    32000, 32700, 10500, 15000
    --| ob:     7600, 7300, 6375, 4875
    --| od:     0, 0
    --| olm:    1100, 900
    --| s768:   16#FF00#, 38400, 22272 ; 85, 50, 29 units x 768
    --| xi:     0
    --| iyk:    6939, 11796, 20339
    --| sva:    0
    --| rbg:    16#2800#, 16#8D00#, 16#EE00#
    --| t:      0
    --| kpx:    21845, 14564, 10923, 10923   ; by class: 1/3, 2/9, 1/6
    --| kcl:    21845, 16#8000#, 58254, 58254
    --| klu:    14563, 21845, 27306, 32767   ; a line, units / 4.5 x 65536
    --| ksx:    0, 0, -3840, -3840
    --| u:      0
    --| d:      0
    --| q:      0
    --| c64:    64
    --| c512:   512
    --| c768:   768
    --| c2048:  2048
    --| c4096:  4096
    --| c10240: 10240
    --| c8192:  8192
    --| c16352: 16352
    --| c8176:  8176
    --| c12288: 12288
    --| cmax:   25952
    --| c4000:  16#4000#
    --| c7fff:  16#7FFF#
    --| c61920: 61920
    --| kz:     13120
    --| k7282:  7282
    --| kt1:    2950                 ; 0.045 of the range
    --| kt2:    6550                 ; 0.100
    --| ktm:    704                  ; + 22 counts (8 less for each of three pixels of the line above that have ink)
    --| k39322: 39322
    --| c13107: 13107
    --| c10:    10
    --| k49022: 49022
    --| c7202:  7202
    --| k17661: 17661
    --| c11343: 11343
    --| k227:   227
    --| k378:   378
    --| c37:    37
    --| sel0:   =ld set[x]
    --| sel5:   =ld set+20[x]
    --| sst0:   =st set[x]
    --| c23:    23
    --| c3840:  3840
    --| xl:     0
    --| jpnt:   ^pnt2
    --| jref:   ^ref
    --| jxs:    ^xs2b
    --| jr1:    ^rw1b
    --| jr2:    ^rw2
    --| jr3:    ^rw3
    --| jo2:    ^o2
    --|
    --| .code
    --| ; a = 3 p^2 - 2 p^3 (x 65536) of the place p (a = cell x (p - 1))
    --| smo:    add  cell
    --|         st   t
    --|         add  t
    --|         mul  t
    --|         st   q
    --|         ld   c61920
    --|         sub  t
    --|         sub  t
    --|         mul  q
    --|         st   q
    --|         add  q
    --|         st   q
    --|         add  q
    --|         st   q
    --|         add  q
    --|         st   q
    --|         add  q
    --| sret:   jmp  xs2b
    --| mret:   jmp  ref                 ; where the steps of a new field go back to
    --| ; ---- the table of noise, 42 x 24 points: goes on for ever, between the lines' interrupts. A new pass:
    --| ref:    ld   jpnt
    --|         st   mret
    --|         ld   afx                 ; how far the noise has moved since the last one
    --|         st   fa
    --|         ld   afy
    --|         st   fb
    --|         ld   zero
    --|         st   afx
    --|         st   afy
    --|         st   opy
    --| rf1:    st   xi                  ; the three sizes: the same way on the screen, twice as many of its own cells each
    --|         st   >x
    --|         ld   tx0[x]
    --|         add  fa
    --|         jn   rf2
    --|         sub  cell
    --|         st   tx0[x]
    --|         ld   ix0[x]
    --|         add  c256
    --|         st   ix0[x]
    --|         jmp  rf3
    --| rf2:    st   tx0[x]
    --| rf3:    ld   ty0[x]
    --|         sub  fb
    --|         add  cell
    --|         jp   rf4
    --|         add  cell
    --|         st   ty0[x]
    --|         ld   rb0[x]
    --|         sub  k89
    --|         st   rb0[x]
    --|         ld   ty0[x]
    --| rf4:    sub  cell
    --|         st   ty0[x]
    --|         st   ty[x]
    --|         ld   rb0[x]
    --|         st   rb[x]
    --|         ld   nbs[x]
    --|         st   nb[x]
    --|         ld   tx0[x]
    --|         st   tq[x]
    --|         ld   fa
    --|         add  fa
    --|         st   fa
    --|         ld   fb
    --|         add  fb
    --|         st   fb
    --|         ld   xi
    --|         add  one
    --|         st   t
    --|         sub  three
    --|         jp   xs0
    --|         ld   t
    --|         jmp  rf1
    --| ; the smoothed places across: they repeat after five points
    --| xs0:    ld   sst0
    --|         st   sst
    --|         ld   jxs
    --|         st   sret
    --|         ld   four
    --| xs1:    st   jc
    --|         ld   two
    --| xs2:    st   xi
    --|         st   >x
    --|         ld   tq[x]
    --|         jmp  smo
    --| xs2b:
    --| sst:    st   set[x]              ; (four words further on every time)
    --|         ld   tq[x]
    --|         add  dx[x]
    --|         jn   xs3
    --|         sub  cell
    --| xs3:    st   tq[x]
    --|         ld   xi
    --|         sub  one
    --|         jp   xs2
    --|         ld   sst
    --|         add  four
    --|         st   sst
    --|         ld   jc
    --|         sub  one
    --|         jp   xs1
    --|         ld   c23
    --| ; a row
    --| rw0:    st   nr
    --|         ld   sel0
    --|         st   sel
    --|         ld   two
    --| rw1:    st   ox
    --|         st   >x
    --|         ld   jr1
    --|         st   sret
    --|         ld   tx0[x]
    --|         st   tx[x]
    --|         ld   rb[x]
    --|         add  ix0[x]
    --|         sub  c256
    --|         st   ra[x]
    --|         ld   <sd
    --|         jp   rw1a
    --|         ld   ra[x]
    --|         add  ixs[x]
    --|         st   ra[x]
    --| rw1a:   ld   ty[x]
    --|         jmp  smo
    --| rw1b:   st   vy[x]
    --|         ld   jr2
    --|         st   fret
    --|         jmp  fet
    --| rw2:    ld   jr3
    --|         st   fret
    --|         jmp  fet
    --| rw3:    ld   ox
    --|         sub  one
    --|         jp   rw1
    --|         ld   one                 ; the own lights: how far up or down
    --| rw4:    st   ox
    --|         st   >x
    --|         ld   opy
    --|         sub  oc+2[b]
    --|         jp   rw5
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --| rw5:    st   t
    --|         mul  t
    --|         st   od[b]
    --|         ld   ox
    --|         sub  one
    --|         jp   rw4
    --|         ld   zero
    --|         st   sum
    --|         st   opx
    --|         ld   <sd
    --|         jp   rw6
    --|         ld   c3840
    --|         st   opx
    --| rw6:    ld   two
    --| seg:    st   sg
    --|         st   >x
    --|         ld   nb[x]
    --|         st   na
    --|         st   >na
    --|         add  nst[x]
    --|         st   nend
    --| ; a point: the three sizes, the smallest first
    --| pnt:    ld   two
    --| o0:     st   ox
    --|         st   >x
    --|         ld   rr[x]
    --|         sub  ll[x]
    --|         st   d
    --| sel:    ld   set[x]              ; (the next of the five places for the next point)
    --|         mul  d
    --|         add  ll[x]
    --|         st   t
    --|         ld   sum
    --|         shr  1
    --|         add  t
    --|         st   sum
    --|         ld   tx[x]
    --|         add  dx[x]
    --|         jn   o1
    --|         sub  cell
    --|         st   tx[x]
    --|         ld   jo2
    --|         st   fret
    --| ; the next lattice column: ll = rr, rr = between its two random numbers above and below the row
    --| fet:    ld   ra[x]
    --|         add  c256
    --|         st   ra[x]
    --|         st   >ra
    --|         add  k89
    --|         st   t
    --|         ld   rr[x]
    --|         st   ll[x]
    --|         ld   <rn
    --|         st   q
    --|         ld   t
    --|         st   >ra
    --|         ld   <rn
    --|         sub  q
    --|         st   d
    --|         ld   vy[x]
    --|         mul  d
    --|         add  q
    --|         st   rr[x]
    --| fret:   jmp  o2
    --| o1:     st   tx[x]
    --| o2:     ld   ox
    --|         sub  one
    --|         jp   o0
    --|         ld   nc
    --|         sub  c256
    --|         jp   own
    --|         ld   amp
    --|         mul  sum
    --|         add  lev
    --| pw:     st   >nd
    --|         ld   zero
    --|         st   sum
    --|         ld   opx
    --|         add  c768
    --|         st   opx
    --|         ld   sel
    --|         add  four
    --|         st   sel
    --|         sub  sel5
    --|         jn   p1
    --|         ld   sel0
    --|         st   sel
    --| p1:     ld   <fld
    --|         jn   main
    --| pnt2:   ld   na
    --|         add  one
    --|         st   na
    --|         st   >na
    --|         sub  nend
    --|         jn   pnt
    --|         ld   <sd                 ; 32 points are enough there
    --|         jn   rw7
    --|         ld   sg
    --|         sub  one
    --|         jp   seg
    --| rw7:    ld   two
    --| rw8:    st   ox
    --|         st   >x
    --|         ld   nb[x]
    --|         add  nst[x]
    --|         st   nb[x]
    --|         ld   ty[x]
    --|         add  dx[x]
    --|         jn   rw9
    --|         sub  cell
    --|         st   ty[x]
    --|         ld   rb[x]
    --|         add  k89
    --|         st   rb[x]
    --|         jmp  rw10
    --| rw9:    st   ty[x]
    --| rw10:   ld   ox
    --|         sub  one
    --|         jp   rw8
    --|         ld   opy
    --|         add  c768
    --|         st   opy
    --|         ld   nr
    --|         sub  one
    --|         jp   rw0
    --|         jmp  ref
    --|
    --| ; ---- the own scene, where K6 takes the camera away: two lights, together the square of the sum of 1 - distance^2
    --| own:    ld   zero
    --|         st   ov
    --|         ld   one
    --| ow1:    st   xi
    --|         st   >x
    --|         ld   opx
    --|         sub  oc[b]
    --|         jp   ow2
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --| ow2:    st   t
    --|         mul  t
    --|         add  od[b]
    --|         sub  olm[b]
    --|         jp   ow3
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         ld   ov
    --|         sub  t
    --|         st   ov
    --| ow3:    ld   xi
    --|         sub  one
    --|         jp   ow1
    --|         ld   ov
    --|         mul  ov
    --|         st   t
    --|         add  t
    --|         sub  c10240              ; not above 1.25; less a half
    --|         jn   ow4
    --|         ld   zero
    --| ow4:    add  c10240
    --|         st   t
    --|         add  t
    --|         sub  c8192
    --|         st   ov
    --|         ld   nc
    --|         mul  ov
    --|         st   t
    --|         add  t
    --|         st   t
    --|         ld   amp
    --|         mul  sum
    --|         add  lev
    --|         sub  c4000
    --|         add  t
    --|         shr  1
    --|         add  c8176
    --|         jp   ow5
    --|         ld   zero
    --| ow5:    sub  c16352
    --|         jn   ow6
    --|         ld   zero
    --| ow6:    add  c16352
    --|         st   t
    --|         add  t
    --|         jmp  pw
    --|
    --| ; ---- interrupt: a line has begun (the grids go one line down, the painter starts on the next line), or the row engine is free
    --| line:   st   sva
    --|         ld   <tick
    --|         jp   try
    --|         ld   yf
    --|         add  iy
    --|         jn   l0
    --|         add  m1                  ; a row of dots further
    --|         st   yf
    --|         ld   rs
    --|         add  nxr
    --|         st   rs
    --|         st   >go
    --|         ld   led
    --|         sub  one
    --|         st   led
    --|         st   >kick               ; (one row less ahead: see below)
    --|         jmp  l1
    --| l0:     st   yf
    --|         st   >go
    --| l1:     ld   yf+1
    --|         add  iy+1
    --|         jn   l2
    --|         add  m1
    --|         st   yf+1
    --|         ld   rs+1
    --|         add  nxr
    --|         st   rs+1
    --|         ld   led+1
    --|         sub  one
    --|         st   led+1
    --|         st   >kick
    --|         jmp  l3
    --| l2:     st   yf+1
    --| l3:     ld   yf+2
    --|         add  iy+2
    --|         jn   l4
    --|         add  m1
    --|         st   yf+2
    --|         ld   rs+2
    --|         add  nxr
    --|         st   rs+2
    --|         ld   led+2
    --|         sub  one
    --|         st   led+2
    --|         st   >kick
    --|         jmp  back
    --| l4:     st   yf+2
    --|         jmp  back
    --| ; the finest grid that has less than four rows ready gets the next one
    --| try:    ld   <busy
    --|         jn   back
    --|         ld   two
    --| t1:     st   xl
    --|         st   >x
    --|         ld   led[x]
    --|         sub  lim
    --|         jn   make
    --|         ld   xl
    --|         sub  one
    --|         jp   t1
    --|         ld   lim                 ; above the picture: three rows of each are ready, so line 0 can be painted
    --|         sub  four
    --|         jp   back
    --|         ld   four
    --|         st   lim
    --|         st   >go
    --|         jmp  try
    --| make:   ld   led[x]
    --|         add  one
    --|         st   led[x]
    --|         ld   mk[x]
    --|         st   >rr
    --|         add  nxr
    --|         st   mk[x]
    --|         ld   pc[x]
    --|         st   >rpx
    --|         ld   xc[x]
    --|         st   >rx0
    --|         ld   py[x]
    --|         st   >rpy
    --|         ld   yc[x]
    --|         st   >ryc
    --|         add  py[x]
    --|         st   yc[x]
    --| back:   ld   sva
    --|         st   >rti
    --|
    --| ; ---- a new field
    --| init:   ld   jref
    --|         st   mret
    --| main:   st   >fd
    --|         ld   eight               ; no rows of dots until the grids are set
    --|         st   led
    --|         st   led+1
    --|         st   led+2
    --|         ld   fc                  ; time in sixtieths of a second
    --|         add  <ft
    --|         st   fc
    --|         st   >fc
    --| ; knobs, 32 a count: a held one (h) follows once it is 4 or more counts away; the ones in use (e) glide after them. K1 K2 K3 K4, K5 K6 - P12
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
    --| hold2:  ld   h[x]
    --|         sub  e[x]
    --|         shr  3
    --|         add  e[x]
    --|         st   e[x]
    --|         ld   <k5[x]
    --|         sub  h5[x]
    --|         st   t
    --|         jp   hold3
    --|         ld   zero
    --|         sub  t
    --| hold3:  sub  c128
    --|         jn   hold4
    --|         ld   <k5[x]
    --|         st   h5[x]
    --| hold4:  ld   h5[x]
    --|         sub  e5[x]
    --|         shr  3
    --|         add  e5[x]
    --|         st   e5[x]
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
    --|         st   low
    --|         st   >low
    --|         ld   t
    --|         shr  4
    --|         st   r
    --|         ld   t
    --|         sub  r
    --|         st   r
    --|
    --| ; K1: the grids' scale, 1.5 .. 0.7, x 8192
    --|         ld   e
    --|         mul  kz
    --|         st   t
    --|         ld   c12288
    --|         sub  t
    --|         st   r+1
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
    --|         ld   y
    --|         st   >g
    --|
    --| ; the three grids of dots
    --|         ld   <cls
    --|         st   >x
    --|         ld   kpx[x]
    --|         st   kp
    --|         ld   kcl[x]
    --|         st   kc
    --|         ld   ksx[x]
    --|         st   sx
    --|         ld   klu[x]
    --|         st   lu
    --|         ld   <cls
    --|         sub  four
    --|         jn   g1
    --|         ld   lu
    --|         add  lu
    --|         st   lu
    --| g1:     ld   lu
    --|         mul  y+1
    --|         st   lu
    --|         ld   two
    --| g2:     st   xv
    --|         st   >x
    --|         ld   s768[x]
    --|         mul  r+1
    --|         st   t                   ; the pitch x 96
    --|         ld   kp
    --|         mul  t
    --|         st   px[x]
    --|         ld   k7282
    --|         mul  t
    --|         st   py[x]
    --|         ld   zero
    --|         sub  py[x]
    --|         st   yc[x]               ; the first row lies above the picture
    --|         ld   kc
    --|         mul  px[x]
    --|         st   pc[x]
    --|         ld   lu
    --|         mul  iyk[x]
    --|         st   iy[x]
    --|         ld   m1
    --|         st   yf[x]
    --|         ld   rbg[x]
    --|         st   rs[x]
    --|         ld   sx
    --|         st   x0[x]
    --| g3:     ld   x0[x]               ; standard definition: columns to the left of the picture
    --|         add  px[x]
    --|         jp   g4
    --|         st   x0[x]
    --|         ld   rs[x]
    --|         add  c256
    --|         st   rs[x]
    --|         jmp  g3
    --| g4:     ld   x0[x]
    --|         sub  px[x]
    --|         st   x0[x]
    --|         ld   kc
    --|         mul  x0[x]
    --|         st   xc[x]
    --|         ld   rs[x]
    --|         st   mk[x]
    --|         ld   zero
    --|         st   led[x]
    --|         st   >kick
    --|         ld   xv
    --|         sub  one
    --|         jp   g2
    --|         ld   three
    --|         st   lim
    --|         st   >kick
    --| ; K3: the dots' size, (.5 .. 1.25 of it, as part of 1.25) squared
    --|         ld   k39322
    --|         mul  e+2
    --|         add  c13107
    --|         st   t
    --|         mul  t
    --|         st   >kf
    --|
    --| ; K6, and the two lines of the ink, .5 a unit of 32 a count
    --|         ld   c7fff
    --|         sub  e5+1
    --|         st   nc
    --|         add  c256
    --|         st   >nc
    --|         ld   r
    --|         st   >rng
    --|         ld   nc                  ; as much more as the camera's strength pulls the map toward the middle grey
    --|         mul  r
    --|         add  ktm
    --|         st   u
    --|         ld   kt1
    --|         mul  r
    --|         add  u
    --|         st   t
    --|         ld   low
    --|         sub  t
    --|         shr  1
    --|         st   >ia
    --|         ld   kt2
    --|         mul  r
    --|         add  u
    --|         shr  1
    --|         st   t
    --|         ld   low
    --|         shr  1
    --|         add  t
    --|         st   >ib
    --| ; K5: one of five
    --|         ld   h5
    --|         mul  c10
    --|         st   >set
    --| ; the rays are drawn anew 12 times a second
    --|         ld   rk
    --|         add  <ft
    --|         st   rk
    --|         sub  five
    --|         jn   ry1
    --|         st   rk
    --|         ld   ryn
    --|         add  c37
    --|         st   ryn
    --|         st   >ry
    --| ; K2, P12: how wild, how much
    --| ry1:    ld   k49022
    --|         mul  e+1
    --|         add  c7202
    --|         st   amp
    --|         ld   k17661
    --|         mul  e5+3
    --|         add  c11343
    --|         st   lev
    --| ; K4: how far the noise goes
    --|         ld   k227
    --|         mul  e+3
    --|         st   t
    --|         add  afx
    --|         st   afx
    --|         ld   k378
    --|         mul  e+3
    --|         st   u
    --|         add  afy
    --|         st   afy
    --|         ld   <ft
    --|         sub  two
    --|         jn   fl1
    --|         ld   afx
    --|         add  t
    --|         st   afx
    --|         ld   afy
    --|         add  u
    --|         st   afy
    --| ; the own lights go to and fro
    --| fl1:    ld   three
    --| ob1:    st   xv
    --|         st   >x
    --|         ld   oph[x]
    --|         add  osp[x]
    --|         st   oph[x]
    --|         jp   ob2
    --|         ld   zero
    --|         sub  oph[x]
    --| ob2:    mul  org[x]
    --|         add  ob[x]
    --|         st   oc[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   ob1
    --|         jmp  mret
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"C2AE",  -- 000 start  jmp  init
        x"C259",  -- 001        jmp  line
        x"0000",  -- 002 zero   0
        x"0001",  -- 003 one    1
        x"0002",  -- 004 two    2
        x"0003",  -- 005 three  3
        x"0004",  -- 006 four   4
        x"0005",  -- 007 five   5
        x"0008",  -- 008 eight  8
        x"8000",  -- 009 m1     -32768
        x"0080",  -- 010 c128   128
        x"0100",  -- 011 c256   256
        x"5901",  -- 012 nxr    16#5901#
        x"5900",  -- 013 k89    16#5900#
        x"50A0",  -- 014 cell   20640
        x"0000",  -- 015        
        x"0000",  -- 016 px     0, 0, 0
        x"0000",  -- 017        0, 0, 0
        x"0000",  -- 018        0, 0, 0
        x"0004",  -- 019 lim    4
        x"0000",  -- 020 x0     0, 0, 0
        x"0000",  -- 021        0, 0, 0
        x"0000",  -- 022        0, 0, 0
        x"0000",  -- 023 lu     0
        x"0000",  -- 024 yf     0, 0, 0
        x"0000",  -- 025        0, 0, 0
        x"0000",  -- 026        0, 0, 0
        x"0000",  -- 027 kp     0
        x"0000",  -- 028 rs     0, 0, 0
        x"0000",  -- 029        0, 0, 0
        x"0000",  -- 030        0, 0, 0
        x"0000",  -- 031 kc     0
        x"0000",  -- 032 iy     0, 0, 0
        x"0000",  -- 033        0, 0, 0
        x"0000",  -- 034        0, 0, 0
        x"0000",  -- 035 sx     0
        x"0008",  -- 036 led    8, 8, 8
        x"0008",  -- 037        8, 8, 8
        x"0008",  -- 038        8, 8, 8
        x"0000",  -- 039 ph     0
        x"0000",  -- 040 mk     0, 0, 0
        x"0000",  -- 041        0, 0, 0
        x"0000",  -- 042        0, 0, 0
        x"0000",  -- 043 fc     0
        x"0000",  -- 044 pc     0, 0, 0
        x"0000",  -- 045        0, 0, 0
        x"0000",  -- 046        0, 0, 0
        x"0000",  -- 047 low    0
        x"0000",  -- 048 py     0, 0, 0
        x"0000",  -- 049        0, 0, 0
        x"0000",  -- 050        0, 0, 0
        x"0000",  -- 051 nc     0
        x"0000",  -- 052 xc     0, 0, 0
        x"0000",  -- 053        0, 0, 0
        x"0000",  -- 054        0, 0, 0
        x"0000",  -- 055 amp    0
        x"0000",  -- 056 yc     0, 0, 0
        x"0000",  -- 057        0, 0, 0
        x"0000",  -- 058        0, 0, 0
        x"0000",  -- 059 lev    0
        x"398B",  -- 060 h      14731, 11130, 21606, 13094
        x"2B7A",  -- 061        14731, 11130, 21606, 13094
        x"5466",  -- 062        14731, 11130, 21606, 13094
        x"3326",  -- 063        14731, 11130, 21606, 13094
        x"0000",  -- 064 h5     0, 32736, 0, 16368
        x"7FE0",  -- 065        0, 32736, 0, 16368
        x"0000",  -- 066        0, 32736, 0, 16368
        x"3FF0",  -- 067        0, 32736, 0, 16368
        x"398B",  -- 068 e      14731, 11130, 21606, 13094
        x"2B7A",  -- 069        14731, 11130, 21606, 13094
        x"5466",  -- 070        14731, 11130, 21606, 13094
        x"3326",  -- 071        14731, 11130, 21606, 13094
        x"0000",  -- 072 e5     0, 32736, 0, 16368
        x"7FE0",  -- 073        0, 32736, 0, 16368
        x"0000",  -- 074        0, 32736, 0, 16368
        x"3FF0",  -- 075        0, 32736, 0, 16368
        x"0200",  -- 076 st     512, 512, 512, 512
        x"0200",  -- 077        512, 512, 512, 512
        x"0200",  -- 078        512, 512, 512, 512
        x"0200",  -- 079        512, 512, 512, 512
        x"1000",  -- 080 tg     4096, 4096
        x"1000",  -- 081        4096, 4096
        x"1000",  -- 082 us     4096, 4096
        x"1000",  -- 083        4096, 4096
        x"59D8",  -- 084 r      23000, 8192
        x"2000",  -- 085        23000, 8192
        x"16CC",  -- 086 y      5836, 16384
        x"4000",  -- 087        5836, 16384
        x"0000",  -- 088 rr     0, 0, 0
        x"0000",  -- 089        0, 0, 0
        x"0000",  -- 090        0, 0, 0
        x"0000",  -- 091 afx    0
        x"0000",  -- 092 ll     0, 0, 0
        x"0000",  -- 093        0, 0, 0
        x"0000",  -- 094        0, 0, 0
        x"0000",  -- 095 afy    0
        x"0000",  -- 096 ra     0, 0, 0
        x"0000",  -- 097        0, 0, 0
        x"0000",  -- 098        0, 0, 0
        x"0000",  -- 099 fa     0
        x"0000",  -- 100 tx     0, 0, 0
        x"0000",  -- 101        0, 0, 0
        x"0000",  -- 102        0, 0, 0
        x"0000",  -- 103 fb     0
        x"DCD8",  -- 104 tx0    -9000, -15000, -4000
        x"C568",  -- 105        -9000, -15000, -4000
        x"F060",  -- 106        -9000, -15000, -4000
        x"0000",  -- 107 rk     0
        x"0000",  -- 108 ix0    0, 16#4700#, 16#9100#
        x"4700",  -- 109        0, 16#4700#, 16#9100#
        x"9100",  -- 110        0, 16#4700#, 16#9100#
        x"0000",  -- 111 ryn    0
        x"1300",  -- 112 rb0    16#1300#, 16#6500#, 16#C200#
        x"6500",  -- 113        16#1300#, 16#6500#, 16#C200#
        x"C200",  -- 114        16#1300#, 16#6500#, 16#C200#
        x"0000",  -- 115 sum    0
        x"D120",  -- 116 ty0    -12000, -6000, -17000
        x"E890",  -- 117        -12000, -6000, -17000
        x"BD98",  -- 118        -12000, -6000, -17000
        x"0000",  -- 119 na     0
        x"0000",  -- 120 ty     0, 0, 0
        x"0000",  -- 121        0, 0, 0
        x"0000",  -- 122        0, 0, 0
        x"0000",  -- 123 nend   0
        x"0000",  -- 124 rb     0, 0, 0
        x"0000",  -- 125        0, 0, 0
        x"0000",  -- 126        0, 0, 0
        x"0000",  -- 127 sg     0
        x"0000",  -- 128 vy     0, 0, 0
        x"0000",  -- 129        0, 0, 0
        x"0000",  -- 130        0, 0, 0
        x"0000",  -- 131 nr     0
        x"0000",  -- 132 tq     0, 0, 0
        x"0000",  -- 133        0, 0, 0
        x"0000",  -- 134        0, 0, 0
        x"0000",  -- 135 opx    0
        x"1020",  -- 136 dx     4128, 8256, 16512
        x"2040",  -- 137        4128, 8256, 16512
        x"4080",  -- 138        4128, 8256, 16512
        x"0000",  -- 139 opy    0
        x"0100",  -- 140 ixs    256, 512, 1024
        x"0200",  -- 141        256, 512, 1024
        x"0400",  -- 142        256, 512, 1024
        x"0000",  -- 143 ov     0
        x"0000",  -- 144 nb     0, 0, 0
        x"0000",  -- 145        0, 0, 0
        x"0000",  -- 146        0, 0, 0
        x"0000",  -- 147 ox     0
        x"03C0",  -- 148 nbs    960, 768, 0
        x"0300",  -- 149        960, 768, 0
        x"0000",  -- 150        960, 768, 0
        x"0000",  -- 151 jc     0
        x"0002",  -- 152 nst    2, 8, 32
        x"0008",  -- 153        2, 8, 32
        x"0020",  -- 154        2, 8, 32
        x"0000",  -- 155 xv     0
        x"0000",  -- 156 set    0, 0, 0, 0
        x"0000",  -- 157        0, 0, 0, 0
        x"0000",  -- 158        0, 0, 0, 0
        x"0000",  -- 159        0, 0, 0, 0
        x"0000",  -- 160        0, 0, 0, 0
        x"0000",  -- 161        0, 0, 0, 0
        x"0000",  -- 162        0, 0, 0, 0
        x"0000",  -- 163        0, 0, 0, 0
        x"0000",  -- 164        0, 0, 0, 0
        x"0000",  -- 165        0, 0, 0, 0
        x"0000",  -- 166        0, 0, 0, 0
        x"0000",  -- 167        0, 0, 0, 0
        x"0000",  -- 168        0, 0, 0, 0
        x"0000",  -- 169        0, 0, 0, 0
        x"0000",  -- 170        0, 0, 0, 0
        x"0000",  -- 171        0, 0, 0, 0
        x"0000",  -- 172        0, 0, 0, 0
        x"0000",  -- 173        0, 0, 0, 0
        x"0000",  -- 174        0, 0, 0, 0
        x"0000",  -- 175        0, 0, 0, 0
        x"0000",  -- 176 oc     0, 0, 0, 0
        x"0000",  -- 177        0, 0, 0, 0
        x"0000",  -- 178        0, 0, 0, 0
        x"0000",  -- 179        0, 0, 0, 0
        x"1F40",  -- 180 oph    8000, 28000, 20000, -14000
        x"6D60",  -- 181        8000, 28000, 20000, -14000
        x"4E20",  -- 182        8000, 28000, 20000, -14000
        x"C950",  -- 183        8000, 28000, 20000, -14000
        x"0025",  -- 184 osp    37, -53, 29, 43
        x"FFCB",  -- 185        37, -53, 29, 43
        x"001D",  -- 186        37, -53, 29, 43
        x"002B",  -- 187        37, -53, 29, 43
        x"7D00",  -- 188 org    32000, 32700, 10500, 15000
        x"7FBC",  -- 189        32000, 32700, 10500, 15000
        x"2904",  -- 190        32000, 32700, 10500, 15000
        x"3A98",  -- 191        32000, 32700, 10500, 15000
        x"1DB0",  -- 192 ob     7600, 7300, 6375, 4875
        x"1C84",  -- 193        7600, 7300, 6375, 4875
        x"18E7",  -- 194        7600, 7300, 6375, 4875
        x"130B",  -- 195        7600, 7300, 6375, 4875
        x"0000",  -- 196 od     0, 0
        x"0000",  -- 197        0, 0
        x"044C",  -- 198 olm    1100, 900
        x"0384",  -- 199        1100, 900
        x"FF00",  -- 200 s768   16#FF00#, 38400, 22272
        x"9600",  -- 201        16#FF00#, 38400, 22272
        x"5700",  -- 202        16#FF00#, 38400, 22272
        x"0000",  -- 203 xi     0
        x"1B1B",  -- 204 iyk    6939, 11796, 20339
        x"2E14",  -- 205        6939, 11796, 20339
        x"4F73",  -- 206        6939, 11796, 20339
        x"0000",  -- 207 sva    0
        x"2800",  -- 208 rbg    16#2800#, 16#8D00#, 16#EE00#
        x"8D00",  -- 209        16#2800#, 16#8D00#, 16#EE00#
        x"EE00",  -- 210        16#2800#, 16#8D00#, 16#EE00#
        x"0000",  -- 211 t      0
        x"5555",  -- 212 kpx    21845, 14564, 10923, 10923
        x"38E4",  -- 213        21845, 14564, 10923, 10923
        x"2AAB",  -- 214        21845, 14564, 10923, 10923
        x"2AAB",  -- 215        21845, 14564, 10923, 10923
        x"5555",  -- 216 kcl    21845, 16#8000#, 58254, 58254
        x"8000",  -- 217        21845, 16#8000#, 58254, 58254
        x"E38E",  -- 218        21845, 16#8000#, 58254, 58254
        x"E38E",  -- 219        21845, 16#8000#, 58254, 58254
        x"38E3",  -- 220 klu    14563, 21845, 27306, 32767
        x"5555",  -- 221        14563, 21845, 27306, 32767
        x"6AAA",  -- 222        14563, 21845, 27306, 32767
        x"7FFF",  -- 223        14563, 21845, 27306, 32767
        x"0000",  -- 224 ksx    0, 0, -3840, -3840
        x"0000",  -- 225        0, 0, -3840, -3840
        x"F100",  -- 226        0, 0, -3840, -3840
        x"F100",  -- 227        0, 0, -3840, -3840
        x"0000",  -- 228 u      0
        x"0000",  -- 229 d      0
        x"0000",  -- 230 q      0
        x"0040",  -- 231 c64    64
        x"0200",  -- 232 c512   512
        x"0300",  -- 233 c768   768
        x"0800",  -- 234 c2048  2048
        x"1000",  -- 235 c4096  4096
        x"2800",  -- 236 c10240 10240
        x"2000",  -- 237 c8192  8192
        x"3FE0",  -- 238 c16352 16352
        x"1FF0",  -- 239 c8176  8176
        x"3000",  -- 240 c12288 12288
        x"6560",  -- 241 cmax   25952
        x"4000",  -- 242 c4000  16#4000#
        x"7FFF",  -- 243 c7fff  16#7FFF#
        x"F1E0",  -- 244 c61920 61920
        x"3340",  -- 245 kz     13120
        x"1C72",  -- 246 k7282  7282
        x"0B86",  -- 247 kt1    2950
        x"1996",  -- 248 kt2    6550
        x"02C0",  -- 249 ktm    704
        x"999A",  -- 250 k39322 39322
        x"3333",  -- 251 c13107 13107
        x"000A",  -- 252 c10    10
        x"BF7E",  -- 253 k49022 49022
        x"1C22",  -- 254 c7202  7202
        x"44FD",  -- 255 k17661 17661
        x"2C4F",  -- 256 c11343 11343
        x"00E3",  -- 257 k227   227
        x"017A",  -- 258 k378   378
        x"0025",  -- 259 c37    37
        x"0C9C",  -- 260 sel0   =ld set[x]
        x"0CB0",  -- 261 sel5   =ld set+20[x]
        x"8C9C",  -- 262 sst0   =st set[x]
        x"0017",  -- 263 c23    23
        x"0F00",  -- 264 c3840  3840
        x"0000",  -- 265 xl     0
        x"C1F4",  -- 266 jpnt   ^pnt2
        x"C124",  -- 267 jref   ^ref
        x"C165",  -- 268 jxs    ^xs2b
        x"C18A",  -- 269 jr1    ^rw1b
        x"C18E",  -- 270 jr2    ^rw2
        x"C191",  -- 271 jr3    ^rw3
        x"C1DC",  -- 272 jo2    ^o2
        x"100E",  -- 273 smo    add  cell
        x"80D3",  -- 274        st   t
        x"10D3",  -- 275        add  t
        x"40D3",  -- 276        mul  t
        x"80E6",  -- 277        st   q
        x"00F4",  -- 278        ld   c61920
        x"30D3",  -- 279        sub  t
        x"30D3",  -- 280        sub  t
        x"40E6",  -- 281        mul  q
        x"80E6",  -- 282        st   q
        x"10E6",  -- 283        add  q
        x"80E6",  -- 284        st   q
        x"10E6",  -- 285        add  q
        x"80E6",  -- 286        st   q
        x"10E6",  -- 287        add  q
        x"80E6",  -- 288        st   q
        x"10E6",  -- 289        add  q
        x"C165",  -- 290 sret   jmp  xs2b
        x"C124",  -- 291 mret   jmp  ref                 ; where the steps of a new field go back to
        x"010A",  -- 292 ref    ld   jpnt
        x"8123",  -- 293        st   mret
        x"005B",  -- 294        ld   afx                 ; how far the noise has moved since the last one
        x"8063",  -- 295        st   fa
        x"005F",  -- 296        ld   afy
        x"8067",  -- 297        st   fb
        x"0002",  -- 298        ld   zero
        x"805B",  -- 299        st   afx
        x"805F",  -- 300        st   afy
        x"808B",  -- 301        st   opy
        x"80CB",  -- 302 rf1    st   xi                  ; the three sizes: the same way on the screen, twice as many of its own cells each
        x"8310",  -- 303        st   >x
        x"0C68",  -- 304        ld   tx0[x]
        x"1063",  -- 305        add  fa
        x"D139",  -- 306        jn   rf2
        x"300E",  -- 307        sub  cell
        x"8C68",  -- 308        st   tx0[x]
        x"0C6C",  -- 309        ld   ix0[x]
        x"100B",  -- 310        add  c256
        x"8C6C",  -- 311        st   ix0[x]
        x"C13A",  -- 312        jmp  rf3
        x"8C68",  -- 313 rf2    st   tx0[x]
        x"0C74",  -- 314 rf3    ld   ty0[x]
        x"3067",  -- 315        sub  fb
        x"100E",  -- 316        add  cell
        x"E144",  -- 317        jp   rf4
        x"100E",  -- 318        add  cell
        x"8C74",  -- 319        st   ty0[x]
        x"0C70",  -- 320        ld   rb0[x]
        x"300D",  -- 321        sub  k89
        x"8C70",  -- 322        st   rb0[x]
        x"0C74",  -- 323        ld   ty0[x]
        x"300E",  -- 324 rf4    sub  cell
        x"8C74",  -- 325        st   ty0[x]
        x"8C78",  -- 326        st   ty[x]
        x"0C70",  -- 327        ld   rb0[x]
        x"8C7C",  -- 328        st   rb[x]
        x"0C94",  -- 329        ld   nbs[x]
        x"8C90",  -- 330        st   nb[x]
        x"0C68",  -- 331        ld   tx0[x]
        x"8C84",  -- 332        st   tq[x]
        x"0063",  -- 333        ld   fa
        x"1063",  -- 334        add  fa
        x"8063",  -- 335        st   fa
        x"0067",  -- 336        ld   fb
        x"1067",  -- 337        add  fb
        x"8067",  -- 338        st   fb
        x"00CB",  -- 339        ld   xi
        x"1003",  -- 340        add  one
        x"80D3",  -- 341        st   t
        x"3005",  -- 342        sub  three
        x"E15A",  -- 343        jp   xs0
        x"00D3",  -- 344        ld   t
        x"C12E",  -- 345        jmp  rf1
        x"0106",  -- 346 xs0    ld   sst0
        x"8165",  -- 347        st   sst
        x"010C",  -- 348        ld   jxs
        x"8122",  -- 349        st   sret
        x"0006",  -- 350        ld   four
        x"8097",  -- 351 xs1    st   jc
        x"0004",  -- 352        ld   two
        x"80CB",  -- 353 xs2    st   xi
        x"8310",  -- 354        st   >x
        x"0C84",  -- 355        ld   tq[x]
        x"C111",  -- 356        jmp  smo
        x"8C9C",  -- 357 xs2b,sst st   set[x]              ; (four words further on every time)
        x"0C84",  -- 358        ld   tq[x]
        x"1C88",  -- 359        add  dx[x]
        x"D16A",  -- 360        jn   xs3
        x"300E",  -- 361        sub  cell
        x"8C84",  -- 362 xs3    st   tq[x]
        x"00CB",  -- 363        ld   xi
        x"3003",  -- 364        sub  one
        x"E161",  -- 365        jp   xs2
        x"0165",  -- 366        ld   sst
        x"1006",  -- 367        add  four
        x"8165",  -- 368        st   sst
        x"0097",  -- 369        ld   jc
        x"3003",  -- 370        sub  one
        x"E15F",  -- 371        jp   xs1
        x"0107",  -- 372        ld   c23
        x"8083",  -- 373 rw0    st   nr
        x"0104",  -- 374        ld   sel0
        x"81B8",  -- 375        st   sel
        x"0004",  -- 376        ld   two
        x"8093",  -- 377 rw1    st   ox
        x"8310",  -- 378        st   >x
        x"010D",  -- 379        ld   jr1
        x"8122",  -- 380        st   sret
        x"0C68",  -- 381        ld   tx0[x]
        x"8C64",  -- 382        st   tx[x]
        x"0C7C",  -- 383        ld   rb[x]
        x"1C6C",  -- 384        add  ix0[x]
        x"300B",  -- 385        sub  c256
        x"8C60",  -- 386        st   ra[x]
        x"020E",  -- 387        ld   <sd
        x"E188",  -- 388        jp   rw1a
        x"0C60",  -- 389        ld   ra[x]
        x"1C8C",  -- 390        add  ixs[x]
        x"8C60",  -- 391        st   ra[x]
        x"0C78",  -- 392 rw1a   ld   ty[x]
        x"C111",  -- 393        jmp  smo
        x"8C80",  -- 394 rw1b   st   vy[x]
        x"010E",  -- 395        ld   jr2
        x"81DA",  -- 396        st   fret
        x"C1C7",  -- 397        jmp  fet
        x"010F",  -- 398 rw2    ld   jr3
        x"81DA",  -- 399        st   fret
        x"C1C7",  -- 400        jmp  fet
        x"0093",  -- 401 rw3    ld   ox
        x"3003",  -- 402        sub  one
        x"E179",  -- 403        jp   rw1
        x"0003",  -- 404        ld   one                 ; the own lights: how far up or down
        x"8093",  -- 405 rw4    st   ox
        x"8310",  -- 406        st   >x
        x"008B",  -- 407        ld   opy
        x"34B2",  -- 408        sub  oc+2[b]
        x"E19D",  -- 409        jp   rw5
        x"80D3",  -- 410        st   t
        x"0002",  -- 411        ld   zero
        x"30D3",  -- 412        sub  t
        x"80D3",  -- 413 rw5    st   t
        x"40D3",  -- 414        mul  t
        x"84C4",  -- 415        st   od[b]
        x"0093",  -- 416        ld   ox
        x"3003",  -- 417        sub  one
        x"E195",  -- 418        jp   rw4
        x"0002",  -- 419        ld   zero
        x"8073",  -- 420        st   sum
        x"8087",  -- 421        st   opx
        x"020E",  -- 422        ld   <sd
        x"E1AA",  -- 423        jp   rw6
        x"0108",  -- 424        ld   c3840
        x"8087",  -- 425        st   opx
        x"0004",  -- 426 rw6    ld   two
        x"807F",  -- 427 seg    st   sg
        x"8310",  -- 428        st   >x
        x"0C90",  -- 429        ld   nb[x]
        x"8077",  -- 430        st   na
        x"8248",  -- 431        st   >na
        x"1C98",  -- 432        add  nst[x]
        x"807B",  -- 433        st   nend
        x"0004",  -- 434 pnt    ld   two
        x"8093",  -- 435 o0     st   ox
        x"8310",  -- 436        st   >x
        x"0C58",  -- 437        ld   rr[x]
        x"3C5C",  -- 438        sub  ll[x]
        x"80E5",  -- 439        st   d
        x"0C9C",  -- 440 sel    ld   set[x]              ; (the next of the five places for the next point)
        x"40E5",  -- 441        mul  d
        x"1C5C",  -- 442        add  ll[x]
        x"80D3",  -- 443        st   t
        x"0073",  -- 444        ld   sum
        x"5002",  -- 445        shr  1
        x"10D3",  -- 446        add  t
        x"8073",  -- 447        st   sum
        x"0C64",  -- 448        ld   tx[x]
        x"1C88",  -- 449        add  dx[x]
        x"D1DB",  -- 450        jn   o1
        x"300E",  -- 451        sub  cell
        x"8C64",  -- 452        st   tx[x]
        x"0110",  -- 453        ld   jo2
        x"81DA",  -- 454        st   fret
        x"0C60",  -- 455 fet    ld   ra[x]
        x"100B",  -- 456        add  c256
        x"8C60",  -- 457        st   ra[x]
        x"8250",  -- 458        st   >ra
        x"100D",  -- 459        add  k89
        x"80D3",  -- 460        st   t
        x"0C58",  -- 461        ld   rr[x]
        x"8C5C",  -- 462        st   ll[x]
        x"020C",  -- 463        ld   <rn
        x"80E6",  -- 464        st   q
        x"00D3",  -- 465        ld   t
        x"8250",  -- 466        st   >ra
        x"020C",  -- 467        ld   <rn
        x"30E6",  -- 468        sub  q
        x"80E5",  -- 469        st   d
        x"0C80",  -- 470        ld   vy[x]
        x"40E5",  -- 471        mul  d
        x"10E6",  -- 472        add  q
        x"8C58",  -- 473        st   rr[x]
        x"C1DC",  -- 474 fret   jmp  o2
        x"8C64",  -- 475 o1     st   tx[x]
        x"0093",  -- 476 o2     ld   ox
        x"3003",  -- 477        sub  one
        x"E1B3",  -- 478        jp   o0
        x"0033",  -- 479        ld   nc
        x"300B",  -- 480        sub  c256
        x"E219",  -- 481        jp   own
        x"0037",  -- 482        ld   amp
        x"4073",  -- 483        mul  sum
        x"103B",  -- 484        add  lev
        x"8244",  -- 485 pw     st   >nd
        x"0002",  -- 486        ld   zero
        x"8073",  -- 487        st   sum
        x"0087",  -- 488        ld   opx
        x"10E9",  -- 489        add  c768
        x"8087",  -- 490        st   opx
        x"01B8",  -- 491        ld   sel
        x"1006",  -- 492        add  four
        x"81B8",  -- 493        st   sel
        x"3105",  -- 494        sub  sel5
        x"D1F2",  -- 495        jn   p1
        x"0104",  -- 496        ld   sel0
        x"81B8",  -- 497        st   sel
        x"0206",  -- 498 p1     ld   <fld
        x"D2B0",  -- 499        jn   main
        x"0077",  -- 500 pnt2   ld   na
        x"1003",  -- 501        add  one
        x"8077",  -- 502        st   na
        x"8248",  -- 503        st   >na
        x"307B",  -- 504        sub  nend
        x"D1B2",  -- 505        jn   pnt
        x"020E",  -- 506        ld   <sd                 ; 32 points are enough there
        x"D1FF",  -- 507        jn   rw7
        x"007F",  -- 508        ld   sg
        x"3003",  -- 509        sub  one
        x"E1AB",  -- 510        jp   seg
        x"0004",  -- 511 rw7    ld   two
        x"8093",  -- 512 rw8    st   ox
        x"8310",  -- 513        st   >x
        x"0C90",  -- 514        ld   nb[x]
        x"1C98",  -- 515        add  nst[x]
        x"8C90",  -- 516        st   nb[x]
        x"0C78",  -- 517        ld   ty[x]
        x"1C88",  -- 518        add  dx[x]
        x"D20E",  -- 519        jn   rw9
        x"300E",  -- 520        sub  cell
        x"8C78",  -- 521        st   ty[x]
        x"0C7C",  -- 522        ld   rb[x]
        x"100D",  -- 523        add  k89
        x"8C7C",  -- 524        st   rb[x]
        x"C20F",  -- 525        jmp  rw10
        x"8C78",  -- 526 rw9    st   ty[x]
        x"0093",  -- 527 rw10   ld   ox
        x"3003",  -- 528        sub  one
        x"E200",  -- 529        jp   rw8
        x"008B",  -- 530        ld   opy
        x"10E9",  -- 531        add  c768
        x"808B",  -- 532        st   opy
        x"0083",  -- 533        ld   nr
        x"3003",  -- 534        sub  one
        x"E175",  -- 535        jp   rw0
        x"C124",  -- 536        jmp  ref
        x"0002",  -- 537 own    ld   zero
        x"808F",  -- 538        st   ov
        x"0003",  -- 539        ld   one
        x"80CB",  -- 540 ow1    st   xi
        x"8310",  -- 541        st   >x
        x"0087",  -- 542        ld   opx
        x"34B0",  -- 543        sub  oc[b]
        x"E224",  -- 544        jp   ow2
        x"80D3",  -- 545        st   t
        x"0002",  -- 546        ld   zero
        x"30D3",  -- 547        sub  t
        x"80D3",  -- 548 ow2    st   t
        x"40D3",  -- 549        mul  t
        x"14C4",  -- 550        add  od[b]
        x"34C6",  -- 551        sub  olm[b]
        x"E235",  -- 552        jp   ow3
        x"80D3",  -- 553        st   t
        x"10D3",  -- 554        add  t
        x"80D3",  -- 555        st   t
        x"10D3",  -- 556        add  t
        x"80D3",  -- 557        st   t
        x"10D3",  -- 558        add  t
        x"80D3",  -- 559        st   t
        x"10D3",  -- 560        add  t
        x"80D3",  -- 561        st   t
        x"008F",  -- 562        ld   ov
        x"30D3",  -- 563        sub  t
        x"808F",  -- 564        st   ov
        x"00CB",  -- 565 ow3    ld   xi
        x"3003",  -- 566        sub  one
        x"E21C",  -- 567        jp   ow1
        x"008F",  -- 568        ld   ov
        x"408F",  -- 569        mul  ov
        x"80D3",  -- 570        st   t
        x"10D3",  -- 571        add  t
        x"30EC",  -- 572        sub  c10240              ; not above 1.25; less a half
        x"D23F",  -- 573        jn   ow4
        x"0002",  -- 574        ld   zero
        x"10EC",  -- 575 ow4    add  c10240
        x"80D3",  -- 576        st   t
        x"10D3",  -- 577        add  t
        x"30ED",  -- 578        sub  c8192
        x"808F",  -- 579        st   ov
        x"0033",  -- 580        ld   nc
        x"408F",  -- 581        mul  ov
        x"80D3",  -- 582        st   t
        x"10D3",  -- 583        add  t
        x"80D3",  -- 584        st   t
        x"0037",  -- 585        ld   amp
        x"4073",  -- 586        mul  sum
        x"103B",  -- 587        add  lev
        x"30F2",  -- 588        sub  c4000
        x"10D3",  -- 589        add  t
        x"5002",  -- 590        shr  1
        x"10EF",  -- 591        add  c8176
        x"E252",  -- 592        jp   ow5
        x"0002",  -- 593        ld   zero
        x"30EE",  -- 594 ow5    sub  c16352
        x"D255",  -- 595        jn   ow6
        x"0002",  -- 596        ld   zero
        x"10EE",  -- 597 ow6    add  c16352
        x"80D3",  -- 598        st   t
        x"10D3",  -- 599        add  t
        x"C1E5",  -- 600        jmp  pw
        x"80CF",  -- 601 line   st   sva
        x"0209",  -- 602        ld   <tick
        x"E289",  -- 603        jp   try
        x"0018",  -- 604        ld   yf
        x"1020",  -- 605        add  iy
        x"D26A",  -- 606        jn   l0
        x"1009",  -- 607        add  m1                  ; a row of dots further
        x"8018",  -- 608        st   yf
        x"001C",  -- 609        ld   rs
        x"100C",  -- 610        add  nxr
        x"801C",  -- 611        st   rs
        x"8284",  -- 612        st   >go
        x"0024",  -- 613        ld   led
        x"3003",  -- 614        sub  one
        x"8024",  -- 615        st   led
        x"8282",  -- 616        st   >kick               ; (one row less ahead: see below)
        x"C26C",  -- 617        jmp  l1
        x"8018",  -- 618 l0     st   yf
        x"8284",  -- 619        st   >go
        x"0019",  -- 620 l1     ld   yf+1
        x"1021",  -- 621        add  iy+1
        x"D279",  -- 622        jn   l2
        x"1009",  -- 623        add  m1
        x"8019",  -- 624        st   yf+1
        x"001D",  -- 625        ld   rs+1
        x"100C",  -- 626        add  nxr
        x"801D",  -- 627        st   rs+1
        x"0025",  -- 628        ld   led+1
        x"3003",  -- 629        sub  one
        x"8025",  -- 630        st   led+1
        x"8282",  -- 631        st   >kick
        x"C27A",  -- 632        jmp  l3
        x"8019",  -- 633 l2     st   yf+1
        x"001A",  -- 634 l3     ld   yf+2
        x"1022",  -- 635        add  iy+2
        x"D287",  -- 636        jn   l4
        x"1009",  -- 637        add  m1
        x"801A",  -- 638        st   yf+2
        x"001E",  -- 639        ld   rs+2
        x"100C",  -- 640        add  nxr
        x"801E",  -- 641        st   rs+2
        x"0026",  -- 642        ld   led+2
        x"3003",  -- 643        sub  one
        x"8026",  -- 644        st   led+2
        x"8282",  -- 645        st   >kick
        x"C2AC",  -- 646        jmp  back
        x"801A",  -- 647 l4     st   yf+2
        x"C2AC",  -- 648        jmp  back
        x"020D",  -- 649 try    ld   <busy
        x"D2AC",  -- 650        jn   back
        x"0004",  -- 651        ld   two
        x"8109",  -- 652 t1     st   xl
        x"8310",  -- 653        st   >x
        x"0C24",  -- 654        ld   led[x]
        x"3013",  -- 655        sub  lim
        x"D29B",  -- 656        jn   make
        x"0109",  -- 657        ld   xl
        x"3003",  -- 658        sub  one
        x"E28C",  -- 659        jp   t1
        x"0013",  -- 660        ld   lim                 ; above the picture: three rows of each are ready, so line 0 can be painted
        x"3006",  -- 661        sub  four
        x"E2AC",  -- 662        jp   back
        x"0006",  -- 663        ld   four
        x"8013",  -- 664        st   lim
        x"8284",  -- 665        st   >go
        x"C289",  -- 666        jmp  try
        x"0C24",  -- 667 make   ld   led[x]
        x"1003",  -- 668        add  one
        x"8C24",  -- 669        st   led[x]
        x"0C28",  -- 670        ld   mk[x]
        x"8242",  -- 671        st   >rr
        x"100C",  -- 672        add  nxr
        x"8C28",  -- 673        st   mk[x]
        x"0C2C",  -- 674        ld   pc[x]
        x"8241",  -- 675        st   >rpx
        x"0C34",  -- 676        ld   xc[x]
        x"8230",  -- 677        st   >rx0
        x"0C30",  -- 678        ld   py[x]
        x"8228",  -- 679        st   >rpy
        x"0C38",  -- 680        ld   yc[x]
        x"8224",  -- 681        st   >ryc
        x"1C30",  -- 682        add  py[x]
        x"8C38",  -- 683        st   yc[x]
        x"00CF",  -- 684 back   ld   sva
        x"8281",  -- 685        st   >rti
        x"010B",  -- 686 init   ld   jref
        x"8123",  -- 687        st   mret
        x"8288",  -- 688 main   st   >fd
        x"0008",  -- 689        ld   eight               ; no rows of dots until the grids are set
        x"8024",  -- 690        st   led
        x"8025",  -- 691        st   led+1
        x"8026",  -- 692        st   led+2
        x"002B",  -- 693        ld   fc                  ; time in sixtieths of a second
        x"120B",  -- 694        add  <ft
        x"802B",  -- 695        st   fc
        x"8290",  -- 696        st   >fc
        x"0005",  -- 697        ld   three
        x"809B",  -- 698 hold   st   xv
        x"8310",  -- 699        st   >x
        x"0E00",  -- 700        ld   <k1[x]
        x"3C3C",  -- 701        sub  h[x]
        x"80D3",  -- 702        st   t
        x"E2C2",  -- 703        jp   hold1
        x"0002",  -- 704        ld   zero
        x"30D3",  -- 705        sub  t
        x"300A",  -- 706 hold1  sub  c128
        x"D2C6",  -- 707        jn   hold2
        x"0E00",  -- 708        ld   <k1[x]
        x"8C3C",  -- 709        st   h[x]
        x"0C3C",  -- 710 hold2  ld   h[x]
        x"3C44",  -- 711        sub  e[x]
        x"5006",  -- 712        shr  3
        x"1C44",  -- 713        add  e[x]
        x"8C44",  -- 714        st   e[x]
        x"0E04",  -- 715        ld   <k5[x]
        x"3C40",  -- 716        sub  h5[x]
        x"80D3",  -- 717        st   t
        x"E2D1",  -- 718        jp   hold3
        x"0002",  -- 719        ld   zero
        x"30D3",  -- 720        sub  t
        x"300A",  -- 721 hold3  sub  c128
        x"D2D5",  -- 722        jn   hold4
        x"0E04",  -- 723        ld   <k5[x]
        x"8C40",  -- 724        st   h5[x]
        x"0C40",  -- 725 hold4  ld   h5[x]
        x"3C48",  -- 726        sub  e5[x]
        x"5006",  -- 727        shr  3
        x"1C48",  -- 728        add  e5[x]
        x"8C48",  -- 729        st   e5[x]
        x"009B",  -- 730        ld   xv
        x"3003",  -- 731        sub  one
        x"E2BA",  -- 732        jp   hold
        x"0027",  -- 733        ld   ph
        x"501C",  -- 734        shr  14
        x"8310",  -- 735        st   >x                  ; bit 0: which bound, bit 1: in
        x"0208",  -- 736        ld   <n
        x"30E7",  -- 737        sub  c64                 ; 64 of the 3,440 cells counted are enough
        x"80D3",  -- 738        st   t
        x"0027",  -- 739        ld   ph
        x"D2EF",  -- 740        jn   lin
        x"00D3",  -- 741        ld   t
        x"D300",  -- 742        jn   lno
        x"0450",  -- 743        ld   tg[b]
        x"3C4C",  -- 744        sub  st[x]
        x"8450",  -- 745        st   tg[b]
        x"30EA",  -- 746        sub  c2048
        x"E2FA",  -- 747        jp   lyes
        x"00EA",  -- 748        ld   c2048
        x"8450",  -- 749        st   tg[b]
        x"C300",  -- 750        jmp  lno
        x"00D3",  -- 751 lin    ld   t
        x"1208",  -- 752        add  <n
        x"E300",  -- 753        jp   lno
        x"0050",  -- 754        ld   tg
        x"1051",  -- 755        add  tg+1
        x"1C4C",  -- 756        add  st[x]
        x"30F1",  -- 757        sub  cmax                ; never closer together than 0.21
        x"E300",  -- 758        jp   lno
        x"0450",  -- 759        ld   tg[b]
        x"1C4C",  -- 760        add  st[x]
        x"8450",  -- 761        st   tg[b]
        x"0C4C",  -- 762 lyes   ld   st[x]
        x"30EB",  -- 763        sub  c4096
        x"E302",  -- 764        jp   lnext
        x"0C4C",  -- 765        ld   st[x]
        x"1C4C",  -- 766        add  st[x]
        x"C301",  -- 767        jmp  lset
        x"00E8",  -- 768 lno    ld   c512
        x"8C4C",  -- 769 lset   st   st[x]
        x"0027",  -- 770 lnext  ld   ph                  ; the line for the next count
        x"10F2",  -- 771        add  c4000
        x"8027",  -- 772        st   ph
        x"501C",  -- 773        shr  14
        x"8310",  -- 774        st   >x
        x"0027",  -- 775        ld   ph
        x"D30B",  -- 776        jn   lin2
        x"0450",  -- 777        ld   tg[b]
        x"C30D",  -- 778        jmp  lthr
        x"0450",  -- 779 lin2   ld   tg[b]
        x"1C4C",  -- 780        add  st[x]
        x"8308",  -- 781 lthr   st   >thr
        x"0050",  -- 782        ld   tg
        x"3052",  -- 783        sub  us
        x"5006",  -- 784        shr  3
        x"1052",  -- 785        add  us
        x"8052",  -- 786        st   us
        x"0051",  -- 787        ld   tg+1
        x"3053",  -- 788        sub  us+1
        x"5006",  -- 789        shr  3
        x"1053",  -- 790        add  us+1
        x"8053",  -- 791        st   us+1
        x"00F3",  -- 792        ld   c7fff
        x"3052",  -- 793        sub  us
        x"3053",  -- 794        sub  us+1
        x"80D3",  -- 795        st   t
        x"500A",  -- 796        shr  5
        x"1052",  -- 797        add  us
        x"802F",  -- 798        st   low
        x"8304",  -- 799        st   >low
        x"00D3",  -- 800        ld   t
        x"5008",  -- 801        shr  4
        x"8054",  -- 802        st   r
        x"00D3",  -- 803        ld   t
        x"3054",  -- 804        sub  r
        x"8054",  -- 805        st   r
        x"0044",  -- 806        ld   e
        x"40F5",  -- 807        mul  kz
        x"80D3",  -- 808        st   t
        x"00F0",  -- 809        ld   c12288
        x"30D3",  -- 810        sub  t
        x"8055",  -- 811        st   r+1
        x"0003",  -- 812        ld   one
        x"809B",  -- 813 nw     st   xv
        x"8310",  -- 814        st   >x
        x"0456",  -- 815        ld   y[b]
        x"4454",  -- 816        mul  r[b]
        x"80D3",  -- 817        st   t
        x"00EB",  -- 818        ld   c4096
        x"30D3",  -- 819        sub  t
        x"80D3",  -- 820        st   t
        x"10D3",  -- 821        add  t
        x"80D3",  -- 822        st   t
        x"10D3",  -- 823        add  t
        x"80D3",  -- 824        st   t
        x"10D3",  -- 825        add  t
        x"80D3",  -- 826        st   t
        x"0456",  -- 827        ld   y[b]
        x"40D3",  -- 828        mul  t
        x"80D3",  -- 829        st   t
        x"10D3",  -- 830        add  t
        x"80D3",  -- 831        st   t
        x"10D3",  -- 832        add  t
        x"8456",  -- 833        st   y[b]
        x"30EB",  -- 834        sub  c4096
        x"E346",  -- 835        jp   nw1
        x"00EB",  -- 836        ld   c4096
        x"8456",  -- 837        st   y[b]
        x"009B",  -- 838 nw1    ld   xv
        x"3003",  -- 839        sub  one
        x"E32D",  -- 840        jp   nw
        x"0056",  -- 841        ld   y
        x"8302",  -- 842        st   >g
        x"020A",  -- 843        ld   <cls
        x"8310",  -- 844        st   >x
        x"0CD4",  -- 845        ld   kpx[x]
        x"801B",  -- 846        st   kp
        x"0CD8",  -- 847        ld   kcl[x]
        x"801F",  -- 848        st   kc
        x"0CE0",  -- 849        ld   ksx[x]
        x"8023",  -- 850        st   sx
        x"0CDC",  -- 851        ld   klu[x]
        x"8017",  -- 852        st   lu
        x"020A",  -- 853        ld   <cls
        x"3006",  -- 854        sub  four
        x"D35B",  -- 855        jn   g1
        x"0017",  -- 856        ld   lu
        x"1017",  -- 857        add  lu
        x"8017",  -- 858        st   lu
        x"0017",  -- 859 g1     ld   lu
        x"4057",  -- 860        mul  y+1
        x"8017",  -- 861        st   lu
        x"0004",  -- 862        ld   two
        x"809B",  -- 863 g2     st   xv
        x"8310",  -- 864        st   >x
        x"0CC8",  -- 865        ld   s768[x]
        x"4055",  -- 866        mul  r+1
        x"80D3",  -- 867        st   t                   ; the pitch x 96
        x"001B",  -- 868        ld   kp
        x"40D3",  -- 869        mul  t
        x"8C10",  -- 870        st   px[x]
        x"00F6",  -- 871        ld   k7282
        x"40D3",  -- 872        mul  t
        x"8C30",  -- 873        st   py[x]
        x"0002",  -- 874        ld   zero
        x"3C30",  -- 875        sub  py[x]
        x"8C38",  -- 876        st   yc[x]               ; the first row lies above the picture
        x"001F",  -- 877        ld   kc
        x"4C10",  -- 878        mul  px[x]
        x"8C2C",  -- 879        st   pc[x]
        x"0017",  -- 880        ld   lu
        x"4CCC",  -- 881        mul  iyk[x]
        x"8C20",  -- 882        st   iy[x]
        x"0009",  -- 883        ld   m1
        x"8C18",  -- 884        st   yf[x]
        x"0CD0",  -- 885        ld   rbg[x]
        x"8C1C",  -- 886        st   rs[x]
        x"0023",  -- 887        ld   sx
        x"8C14",  -- 888        st   x0[x]
        x"0C14",  -- 889 g3     ld   x0[x]               ; standard definition: columns to the left of the picture
        x"1C10",  -- 890        add  px[x]
        x"E381",  -- 891        jp   g4
        x"8C14",  -- 892        st   x0[x]
        x"0C1C",  -- 893        ld   rs[x]
        x"100B",  -- 894        add  c256
        x"8C1C",  -- 895        st   rs[x]
        x"C379",  -- 896        jmp  g3
        x"0C14",  -- 897 g4     ld   x0[x]
        x"3C10",  -- 898        sub  px[x]
        x"8C14",  -- 899        st   x0[x]
        x"001F",  -- 900        ld   kc
        x"4C14",  -- 901        mul  x0[x]
        x"8C34",  -- 902        st   xc[x]
        x"0C1C",  -- 903        ld   rs[x]
        x"8C28",  -- 904        st   mk[x]
        x"0002",  -- 905        ld   zero
        x"8C24",  -- 906        st   led[x]
        x"8282",  -- 907        st   >kick
        x"009B",  -- 908        ld   xv
        x"3003",  -- 909        sub  one
        x"E35F",  -- 910        jp   g2
        x"0005",  -- 911        ld   three
        x"8013",  -- 912        st   lim
        x"8282",  -- 913        st   >kick
        x"00FA",  -- 914        ld   k39322
        x"4046",  -- 915        mul  e+2
        x"10FB",  -- 916        add  c13107
        x"80D3",  -- 917        st   t
        x"40D3",  -- 918        mul  t
        x"8222",  -- 919        st   >kf
        x"00F3",  -- 920        ld   c7fff
        x"3049",  -- 921        sub  e5+1
        x"8033",  -- 922        st   nc
        x"100B",  -- 923        add  c256
        x"8301",  -- 924        st   >nc
        x"0054",  -- 925        ld   r
        x"8221",  -- 926        st   >rng
        x"0033",  -- 927        ld   nc                  ; as much more as the camera's strength pulls the map toward the middle grey
        x"4054",  -- 928        mul  r
        x"10F9",  -- 929        add  ktm
        x"80E4",  -- 930        st   u
        x"00F7",  -- 931        ld   kt1
        x"4054",  -- 932        mul  r
        x"10E4",  -- 933        add  u
        x"80D3",  -- 934        st   t
        x"002F",  -- 935        ld   low
        x"30D3",  -- 936        sub  t
        x"5002",  -- 937        shr  1
        x"8710",  -- 938        st   >ia
        x"00F8",  -- 939        ld   kt2
        x"4054",  -- 940        mul  r
        x"10E4",  -- 941        add  u
        x"5002",  -- 942        shr  1
        x"80D3",  -- 943        st   t
        x"002F",  -- 944        ld   low
        x"5002",  -- 945        shr  1
        x"10D3",  -- 946        add  t
        x"8708",  -- 947        st   >ib
        x"0040",  -- 948        ld   h5
        x"40FC",  -- 949        mul  c10
        x"8704",  -- 950        st   >set
        x"006B",  -- 951        ld   rk
        x"120B",  -- 952        add  <ft
        x"806B",  -- 953        st   rk
        x"3007",  -- 954        sub  five
        x"D3C1",  -- 955        jn   ry1
        x"806B",  -- 956        st   rk
        x"006F",  -- 957        ld   ryn
        x"1103",  -- 958        add  c37
        x"806F",  -- 959        st   ryn
        x"8702",  -- 960        st   >ry
        x"00FD",  -- 961 ry1    ld   k49022
        x"4045",  -- 962        mul  e+1
        x"10FE",  -- 963        add  c7202
        x"8037",  -- 964        st   amp
        x"00FF",  -- 965        ld   k17661
        x"404B",  -- 966        mul  e5+3
        x"1100",  -- 967        add  c11343
        x"803B",  -- 968        st   lev
        x"0101",  -- 969        ld   k227
        x"4047",  -- 970        mul  e+3
        x"80D3",  -- 971        st   t
        x"105B",  -- 972        add  afx
        x"805B",  -- 973        st   afx
        x"0102",  -- 974        ld   k378
        x"4047",  -- 975        mul  e+3
        x"80E4",  -- 976        st   u
        x"105F",  -- 977        add  afy
        x"805F",  -- 978        st   afy
        x"020B",  -- 979        ld   <ft
        x"3004",  -- 980        sub  two
        x"D3DC",  -- 981        jn   fl1
        x"005B",  -- 982        ld   afx
        x"10D3",  -- 983        add  t
        x"805B",  -- 984        st   afx
        x"005F",  -- 985        ld   afy
        x"10E4",  -- 986        add  u
        x"805F",  -- 987        st   afy
        x"0005",  -- 988 fl1    ld   three
        x"809B",  -- 989 ob1    st   xv
        x"8310",  -- 990        st   >x
        x"0CB4",  -- 991        ld   oph[x]
        x"1CB8",  -- 992        add  osp[x]
        x"8CB4",  -- 993        st   oph[x]
        x"E3E5",  -- 994        jp   ob2
        x"0002",  -- 995        ld   zero
        x"3CB4",  -- 996        sub  oph[x]
        x"4CBC",  -- 997 ob2    mul  org[x]
        x"1CC0",  -- 998        add  ob[x]
        x"8CB0",  -- 999        st   oc[x]
        x"009B",  -- 1000        ld   xv
        x"3003",  -- 1001        sub  one
        x"E3DD",  -- 1002        jp   ob1
        x"C123",  -- 1003        jmp  mret
        others => x"0000"
        -- >>>
    );
    ---------------------------------------------------------------------------

    signal r_ik  : t_ink  := (others => "00");              -- the ink on the line above: black, light
    signal r_ca  : t_r16  := (others => (others => '0'));   -- a cell row's running sums; the ink's level on this line and the next (two lists of 80, f_th)
    signal r_cb  : t_r16  := (others => (others => '0'));   -- the energy's columns on this line and the next; the row between the passes (f_th)
    signal r_mp  : t_map  := (others => (others => '0'));   -- the map (f_ma)
    signal r_nt  : t_n10  := (others => "1000000000");      -- the noise (f_na)
    signal r_rh  : t_rho  := (others => (others => '0'));   -- the dots' sizes (f_ra)
    signal r_ln  : t_n10  := (others => "1100000000");      -- the dots of a line, two banks of 480 groups of four pixels: where in the group one starts, where the last ends
    signal r_sq  : t_r8   := f_tsq;
    signal r_rt  : t_r8   := f_trt;
    signal r_rn  : t_r16  := (                              -- 6 bits ((.55 + .6 random) / 1.15)^2, 6 bits .1 .. .9, 4 bits .125 .. .875
        x"546E", x"E469", x"8777", x"896A", x"CEDB", x"B86C", x"69CE", x"4784", x"D779", x"3FA8", x"5349", x"5A37",
        x"C1DD", x"F1DC", x"E22D", x"EDF3", x"9677", x"991B", x"EB0A", x"FA62", x"97AC", x"7EF8", x"712D", x"58B6",
        x"6A2B", x"6B3A", x"E642", x"447A", x"7636", x"9B94", x"EF6A", x"6DB9", x"6734", x"4164", x"98E6", x"4332",
        x"D6CD", x"5DE5", x"C49E", x"C346", x"4719", x"D514", x"5A07", x"7D0C", x"830E", x"9784", x"AF78", x"D0BD",
        x"50BB", x"8729", x"7943", x"DAF3", x"5DE2", x"D216", x"4C88", x"54D5", x"C178", x"A2F2", x"9167", x"3D0B",
        x"BB1D", x"6BA6", x"ECA8", x"81B7", x"60F9", x"C94A", x"D8FA", x"85C8", x"7327", x"4DF3", x"74A3", x"49A7",
        x"DDE7", x"5549", x"DCDC", x"7FAC", x"49CA", x"AED8", x"7766", x"EEB7", x"A554", x"A2C7", x"3D3D", x"C28C",
        x"45C5", x"48DC", x"6E9B", x"C214", x"5078", x"4782", x"4D3B", x"CA56", x"AB52", x"66E3", x"5245", x"DF0C",
        x"44EB", x"636B", x"9A65", x"E58C", x"DE83", x"9E58", x"F593", x"4898", x"D2A6", x"61CE", x"E1A9", x"5165",
        x"71FD", x"5D25", x"9D06", x"E883", x"4CA5", x"3E28", x"E36D", x"5DF5", x"48AB", x"D2AC", x"8D2C", x"B595",
        x"B2E5", x"C6DB", x"9486", x"A33E", x"8374", x"91B3", x"3F1C", x"CD63", x"F3AB", x"8A32", x"C58C", x"CA9E",
        x"7B9D", x"9D36", x"7152", x"90CD", x"692C", x"3E64", x"3B4D", x"5A59", x"3D53", x"9A94", x"851E", x"6ABA",
        x"E577", x"414B", x"DAF2", x"8EA5", x"CF64", x"A1E8", x"B47A", x"FD73", x"3E9B", x"8114", x"F669", x"FABD",
        x"CB0A", x"90CA", x"7E59", x"A47E", x"5F12", x"424B", x"FAEE", x"830E", x"4F47", x"A86D", x"8DB5", x"AE89",
        x"D4F2", x"DA3B", x"4DFE", x"E95A", x"7B92", x"4794", x"B69D", x"84B4", x"58A4", x"6586", x"5D52", x"5326",
        x"5327", x"7AB9", x"9617", x"6893", x"7B32", x"71A6", x"8EC8", x"7CFD", x"6245", x"9F5C", x"8A1C", x"BE0E",
        x"82D3", x"5786", x"A4CE", x"A4E8", x"6313", x"F1DB", x"B27E", x"6235", x"EA25", x"6C88", x"58F6", x"4115",
        x"6619", x"78C4", x"560D", x"76A5", x"AE25", x"ADAB", x"4133", x"8B72", x"939B", x"6EA9", x"BAED", x"B1DE",
        x"76F2", x"CCB8", x"A998", x"BC78", x"A0DC", x"8A7B", x"48D9", x"B4E2", x"458E", x"8D9C", x"F498", x"CA79",
        x"B10E", x"BA46", x"BD24", x"8DD3", x"FA5C", x"5A0E", x"5534", x"BB53", x"F49A", x"A752", x"6EB2", x"AADA",
        x"E0CA", x"5587", x"65E7", x"BC6A", x"9D0A", x"4DB4", x"6ECE", x"F289", x"4997", x"6747", x"DB57", x"C689",
        x"B17D", x"42EA", x"FE75", x"7576"
    );
    signal r_co  : t_r16  := f_tco;                         -- the colours

    signal s_ikq  : std_logic_vector(1 downto 0) := "00";
    signal s_caq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_cbq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_mpq  : std_logic_vector(C_PB - 1 downto 0) := (others => '0');
    signal s_nq   : std_logic_vector(9 downto 0) := (others => '0');
    signal s_rhq  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_lnq  : std_logic_vector(9 downto 0) := (others => '0');
    signal s_sqq, s_rtq : std_logic_vector(7 downto 0) := (others => '0');
    signal s_rnq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_coq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_pmq  : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_ik : signal is true;
    attribute no_rw_check of r_ca : signal is true;
    attribute no_rw_check of r_cb : signal is true;
    attribute no_rw_check of r_mp : signal is true;
    attribute no_rw_check of r_nt : signal is true;
    attribute no_rw_check of r_rh : signal is true;
    attribute no_rw_check of r_ln : signal is true;
    attribute no_rw_check of r_pm : signal is true;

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
    signal s1_y, s2_y, s3_y, s4_y, s5_y : unsigned(9 downto 0) := (others => '0');
    signal s_hs, s_vs : std_logic_vector(C_LAT - 1 downto 1) := (others => '0');
    signal s_fn   : std_logic := '0';
    signal s_av   : std_logic_vector(C_LAT - 1 downto 5) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '0');        -- the pixel at t5
    signal fr     : unsigned(1 downto 0);                            -- the four clocks shared by the painter, the reader and the row engine
    signal s_ls   : std_logic;                                       -- a line begins: s_x is 0 on the next clock
    signal s_bk   : std_logic := '0';                                -- the bank of r_ln that is shown
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11

    -- Osc
    signal o_ph   : unsigned(1 downto 0) := "00";
    signal o_vx   : unsigned(12 downto 0) := (others => '0');        -- the pixel at t4, in half units
    signal o_ra, o_rb, o_rc, o_op : unsigned(11 downto 0) := (others => '0');
    signal o_t    : unsigned(5 downto 0) := (others => '0');
    signal o_n    : std_logic := '0';
    signal o_s    : signed(7 downto 0) := (others => '0');
    signal o_acc  : signed(10 downto 0) := (others => '0');
    signal o_r    : unsigned(7 downto 0) := (others => '0');
    signal o_a8   : signed(7 downto 0) := (others => '0');
    signal o_ok   : std_logic := '0';
    signal s4_oy  : unsigned(7 downto 0) := to_unsigned(16, 8);

    -- cell clock
    signal c_h    : unsigned(4 downto 0) := (others => '0');         -- the clock within a cell, 0 when its first pixel is at t6
    signal c_s    : unsigned(1 downto 0) := (others => '0');
    signal c_g, c_gp : unsigned(6 downto 0) := (others => '0');      -- its column; the one before
    signal c_run, c_pre, c_v1, c_end : std_logic := '0';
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
    signal c_bk   : std_logic := '0';

    -- cells coming in
    signal s_smp1 : std_logic;                                       -- eight pixels a cell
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
    signal q      : std_logic_vector(11 downto 1) := (others => '0');
    signal s_cw   : unsigned(6 downto 0) := (others => '0');         -- the column being finished (from q(9) on)
    signal s_bq   : unsigned(11 downto 0) := (others => '0');
    signal x_a    : signed(12 downto 0) := (others => '0');
    signal x_b    : unsigned(5 downto 0) := (others => '0');
    signal x_p    : signed(18 downto 0);                             -- the product: two halves, added where it is used
    signal x_pl, x_ph : signed(15 downto 0) := (others => '0');
    signal s_pl   : signed(12 downto 0) := (others => '0');
    signal s_gs   : signed(19 downto 0) := (others => '0');
    signal s_w, x_r : unsigned(11 downto 0) := (others => '0');
    signal s_old  : unsigned(C_PB - 1 downto 0) := (others => '0');  -- the cell's value so far
    signal s_mvr  : unsigned(5 downto 0) := (others => '0');         -- the row being written
    signal s_mwa  : unsigned(11 downto 0) := (others => '0');
    signal s_mwd  : std_logic_vector(C_PB - 1 downto 0) := (others => '0');
    signal s_mwe  : std_logic := '0';

    -- cells beyond a line
    signal s_thr  : unsigned(9 downto 0) := to_unsigned(128, 10);    -- the line, counted from the dark end or (s_inv) from the light end
    signal s_inv  : std_logic := '0';
    signal s_byd, s_smp : std_logic := '0';
    signal s_cnt  : unsigned(9 downto 0) := (others => '0');         -- stops at 512

    -- the processor
    signal c_on   : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc, c_sp : unsigned(C_PMA - 1 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra : unsigned(C_PMA - 1 downto 0);
    signal c_xr, c_sx : std_logic_vector(1 downto 0) := "00";
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal c_is   : std_logic := '0';                                -- in an interrupt
    signal s_ff   : std_logic := '0';                                -- a new field, not seen yet
    signal s_tk   : std_logic := '0';                                -- a new line, not seen yet
    signal s_rd   : std_logic := '0';                                -- the row engine has become free
    signal c_rna  : unsigned(7 downto 0) := (others => '0');         -- the random number it wants
    signal c_rnv  : unsigned(7 downto 0) := (others => '0');
    signal s_rp, c_r0, c_r1 : std_logic := '0';                      -- it waits for it; on its way
    signal w_x, w_thr, w_low, w_g, w_nc, w_fc, w_fd, w_go, w_kick, w_rti, w_ra, w_na, w_nd, w_rr, w_rpx, w_rx0, w_rpy, w_ryc, w_kf, w_rng, w_ia, w_ib, w_set, w_ry : std_logic;

    -- what it hands out
    signal s_low  : unsigned(11 downto 0) := to_unsigned(512, 12);   -- the dark bound
    signal s_g    : unsigned(11 downto 0) := to_unsigned(364, 12);   -- gain x 256
    signal s_nc   : unsigned(6 downto 0) := (others => '0');         -- 64 - camera strength
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s
    signal s_nwa  : unsigned(9 downto 0) := (others => '0');         -- a point of the noise
    signal s_nwd  : std_logic_vector(9 downto 0) := (others => '0');
    signal s_nwp  : std_logic := '0';
    signal s_kf   : std_logic_vector(7 downto 0) := (others => '0'); -- the dots' size, squared
    signal s_rng  : std_logic_vector(7 downto 0) := (others => '0'); -- the levels' range
    signal s_ia, s_ib : signed(11 downto 0) := (others => '0');      -- the ink's two lines
    signal s_set  : unsigned(2 downto 0) := (others => '0');         -- the colours
    signal s_ry   : unsigned(5 downto 0) := (others => '0');         -- the rays' number

    -- the energy's columns for the next line
    signal n      : std_logic_vector(19 downto 1) := (others => '0');        -- n(k) = k clocks after the ninth of a cell
    signal s_adr  : unsigned(11 downto 0) := (others => '0');
    signal s_nra  : unsigned(9 downto 0) := (others => '0');
    signal s_nru  : std_logic := '0';                                        -- that one is really read
    signal s_nwe  : std_logic;
    signal s_sq1, s_sq2, s_rb : unsigned(9 downto 0) := (others => '0');
    signal s_ma   : signed(10 downto 0) := (others => '0');
    signal s_mb   : unsigned(6 downto 0) := (others => '0');
    signal s_mpl  : signed(13 downto 0) := (others => '0');
    signal s_mph  : signed(14 downto 0) := (others => '0');
    signal s_mp   : signed(17 downto 0);
    signal s_wa, s_wc, s_wan, s_wcn : unsigned(6 downto 0) := (others => '0');
    signal s_sum  : signed(19 downto 0) := (others => '0');
    signal n_c    : unsigned(5 downto 0) := (others => '0');                 -- the noise's column, and where between two of them
    signal n_f, n_f1 : unsigned(3 downto 0) := (others => '0');
    signal n_w, n_w1 : std_logic := '0';
    signal n_v0, n_v1 : signed(13 downto 0) := (others => '0');              -- the noise at two columns, 1/8 step, less 2560
    signal n_d    : signed(14 downto 0) := (others => '0');
    signal n_lp   : signed(14 downto 0) := (others => '0');
    signal n_fs   : unsigned(3 downto 0) := (others => '0');
    signal h_m    : unsigned(11 downto 0) := (others => '0');                -- the map, 8.4
    signal h_m1   : unsigned(9 downto 0) := (others => '0');
    signal n_x0   : signed(14 downto 0) := (others => '0');
    signal h_e    : unsigned(12 downto 0) := (others => '0');                -- the energy, 9.4
    signal h_ka   : unsigned(15 downto 0) := (others => '0');                --   x the walk's scale
    signal h_kb, h_rb : std_logic_vector(8 downto 0) := (others => '0');
    signal h_ra   : unsigned(9 downto 0) := (others => '0');                 -- the map x the levels' range
    signal h_f1, h_f2, h_we : std_logic := '0';
    signal w_c    : unsigned(6 downto 0) := (others => '0');
    signal w_bk   : std_logic := '0';
    signal s_vwd  : std_logic_vector(9 downto 0) := (others => '0');
    signal d_st   : unsigned(12 downto 0) := (others => '0');                -- column 0's energy
    signal s_bwa  : unsigned(7 downto 0) := (others => '0');
    signal s_bwd  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_bwe  : std_logic := '0';
    signal s_cba  : unsigned(7 downto 0);

    -- the walk along the line
    signal d_g    : std_logic_vector(4 downto 1) := (others => '0');
    signal d_rp   : unsigned(6 downto 0) := (others => '0');
    signal d_rq, d_rl : unsigned(15 downto 0) := (others => '0');
    signal d_dn, d_dl : signed(16 downto 0) := (others => '0');
    signal d_en, d_ec : signed(17 downto 0) := (others => '0');
    signal d_es   : signed(18 downto 0) := (others => '0');
    signal d_t1, d_t2 : std_logic := '0';
    signal d_s    : signed(20 downto 0) := (others => '0');
    signal d_v    : signed(23 downto 0) := (others => '0');
    signal d_c1, d_c2, d_c3, d_c4 : std_logic := '0';                        -- t14: above the four borders

    -- the ink
    signal i_y6, i_y7, i_y8 : unsigned(10 downto 0) := (others => '0');
    signal i_a, i_a1 : unsigned(11 downto 0) := (others => '0');
    signal i_l    : unsigned(12 downto 0) := (others => '0');
    signal i_rp   : unsigned(6 downto 0) := (others => '0');
    signal i_wq, i_wa : unsigned(9 downto 0) := (others => '0');
    signal i_wd   : signed(10 downto 0) := (others => '0');
    signal i_ac   : unsigned(12 downto 0) := (others => '0');
    signal i_f, i_g : signed(12 downto 0) := (others => '0');                -- the difference, 1/4 count
    signal i_1st  : std_logic := '0';                                        -- the field's first line
    signal i_ub, i_uh : std_logic_vector(4 downto 0) := (others => '0');     -- the line above, beside this pixel
    signal i_us   : signed(2 downto 0) := (others => '0');                   -- light less black there
    signal i_b, i_h : std_logic_vector(17 downto 13) := (others => '0');     -- black, light
    signal i_kb, i_kh, i_wb, i_wh : std_logic := '0';                        -- t16: three votes of five; t17
    signal i_c    : signed(12 downto 0) := (others => '0');                  -- the third border's line: how far from it, the slope
    signal i_s    : signed(13 downto 0) := (others => '0');
    signal i_e    : signed(14 downto 0) := (others => '0');
    signal i_on, i_nr, i_dk, i_ob, i_oh : std_logic := '0';

    -- the random numbers' side slot (every fourth clock)
    signal s_rna  : unsigned(7 downto 0) := (others => '0');

    -- the painter
    signal p_fe, p_fv, p_rdy, p_on, p_end : std_logic := '0';
    signal p_gr   : std_logic;
    signal p_k, p_fk, p_l, p_sl : unsigned(1 downto 0) := (others => '0');
    signal p_w    : std_logic_vector(3 downto 1) := (others => '0');
    signal p_px   : unsigned(11 downto 0) := (others => '0');                -- the pitch, 7.5 pixels
    signal p_run  : signed(17 downto 0) := (others => '0');                  -- the column's left edge, 12.5
    signal p_yf   : unsigned(8 downto 0) := (others => '0');
    signal p_ra   : unsigned(7 downto 0) := (others => '0');
    signal p_col  : unsigned(6 downto 0) := (others => '0');
    signal i3_ay  : unsigned(5 downto 0) := (others => '0');
    signal i3_ax, i4_ax, i5_ax, i6_ax, i7_ax, i8_ax, i9_ax : unsigned(3 downto 0) := (others => '0');
    signal i4_a   : unsigned(8 downto 0) := (others => '0');
    signal s_rha  : unsigned(9 downto 0) := (others => '0');
    signal i5_q   : std_logic := '0';
    signal i6_sq  : unsigned(9 downto 0) := (others => '0');
    signal i6_rh, i9_rt : unsigned(7 downto 0) := (others => '0');
    signal i7_hf, i8_hf, i9_hf, i10_hf : std_logic := '0';
    signal s_rta  : unsigned(8 downto 0) := (others => '0');
    signal i10_pl, i10_ph : signed(12 downto 0) := (others => '0');
    signal i10_of : signed(13 downto 0) := (others => '0');
    signal i10_nz, i11_v, i12_v : std_logic := '0';
    signal i11_h  : unsigned(9 downto 0) := (others => '0');
    signal i11_m  : signed(15 downto 0) := (others => '0');
    signal i12_s, i12_e : signed(12 downto 0) := (others => '0');

    -- the line's dots
    signal l0_a, l1_a, l2_a : unsigned(9 downto 0) := (others => '0');
    signal l0_s, l1_s, l2_s : unsigned(1 downto 0) := (others => '0');
    signal l0_e, l1_e, l2_e : unsigned(7 downto 0) := (others => '0');
    signal l0_v, l1_v, l2_v, l0_d, l1_d, l2_d : std_logic := '0';
    signal l1_q1, l1_q2, l2_q1 : std_logic := '0';
    signal l2_q, m_rg : unsigned(9 downto 0) := (others => '0');
    signal m_wd   : unsigned(9 downto 0);
    signal b_s    : unsigned(1 downto 0) := (others => '0');
    signal b_e, b_r : unsigned(7 downto 0) := (others => '0');
    signal k_d13, k_d14 : std_logic := '0';

    -- the row engine
    signal e_bz, e_on, e_end, e_lst, e_dn : std_logic := '0';
    signal e_rd, e_nr : std_logic;                                           -- it reads the map, the noise
    signal e_t, e_p : unsigned(3 downto 0) := (others => '0');
    signal e_g, e_sl : unsigned(1 downto 0) := (others => '0');
    signal e_ra   : unsigned(7 downto 0) := (others => '0');
    signal e_wq, e_w0, e_w1, e_wk : std_logic := '0';
    signal e_wd   : std_logic_vector(15 downto 0) := (others => '0');
    signal e_pc   : unsigned(10 downto 0) := (others => '0');
    signal e_py   : unsigned(5 downto 0) := (others => '0');
    signal e_x    : signed(15 downto 0) := (others => '0');
    signal e_yc   : signed(8 downto 0) := (others => '0');
    signal e_xo, e_yo : signed(9 downto 0) := (others => '0');
    signal e_xc, e_yd : signed(9 downto 0) := (others => '0');
    signal e_xs, e_xn : unsigned(8 downto 0) := (others => '0');             -- where the dot's middle is, 1/4 cell; across in large cells
    signal e_y    : unsigned(7 downto 0) := (others => '0');
    signal e_ym   : unsigned(5 downto 0);
    signal e_xm   : unsigned(6 downto 0);
    signal e_up   : std_logic_vector(1 downto 0) := "00";
    signal e_nx   : unsigned(5 downto 0);
    signal e_ny   : unsigned(4 downto 0);
    signal e_xh   : unsigned(6 downto 0) := (others => '0');
    signal e_yh   : unsigned(5 downto 0) := (others => '0');
    signal e_r    : std_logic_vector(3 downto 1) := (others => '0');
    signal e_n    : std_logic_vector(3 downto 1) := (others => '0');
    signal e_q    : unsigned(7 downto 0) := (others => '0');
    signal e_s    : signed(10 downto 0) := (others => '0');
    signal e_ix   : unsigned(7 downto 0) := (others => '0');
    signal e_h1, e_h : std_logic_vector(5 downto 0) := (others => '0');
    signal e_tp, e_t0, e_t1, e_pb : std_logic := '0';
    signal e_mu, e_ac : unsigned(7 downto 0) := (others => '0');
    signal e_wc   : unsigned(6 downto 0) := (others => '0');
    signal s_rwa  : unsigned(9 downto 0) := (others => '0');
    signal s_rwd  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_rwe  : std_logic := '0';

    -- stars
    signal t_x, t_y : unsigned(6 downto 0) := (others => '0');               -- the pixel at t11 in its square of 48 units, half units
    signal t_c    : unsigned(5 downto 0) := (others => '0');
    signal t_a    : unsigned(7 downto 0) := (others => '0');
    signal t_f0, t_f1 : std_logic := '0';
    signal t_wn, t_w : std_logic_vector(12 downto 0) := (others => '0');
    signal t_dx, t_dy : signed(7 downto 0) := (others => '0');
    signal t_ax, t_ay : unsigned(3 downto 0) := (others => '0');
    signal t_far  : std_logic := '0';
    signal t_s    : unsigned(4 downto 0) := (others => '0');
    signal t_f    : std_logic := '0';

    -- newsprint
    signal u_a, u_b, u_u, u_v : unsigned(7 downto 0) := (others => '0');
    signal u_du, u_dv : unsigned(3 downto 0) := (others => '0');
    signal k_nw   : std_logic := '0';

    -- rays
    signal z_yh   : unsigned(11 downto 0) := (others => '0');
    signal z_xd, z_dy : signed(13 downto 0) := (others => '0');
    signal z_x0, z_x1, z_x2, z_x3, z_x4, z_x5, z_x6, z_y0, z_y1 : signed(14 downto 0) := (others => '0');
    signal z_y2   : signed(13 downto 0) := (others => '0');
    signal z_y3   : signed(12 downto 0) := (others => '0');
    signal z_y4, z_y5 : signed(11 downto 0) := (others => '0');
    signal z_y6, z_x7 : signed(10 downto 0) := (others => '0');
    signal z_y8   : signed(8 downto 0) := (others => '0');
    signal z_ya   : signed(6 downto 0) := (others => '0');
    signal z_xa   : signed(5 downto 0) := (others => '0');
    signal z_ng   : std_logic_vector(9 downto 0) := (others => '0');
    signal z_d0   : std_logic_vector(8 downto 0) := (others => '0');
    signal z_d1   : std_logic_vector(7 downto 0) := (others => '0');
    signal z_d2   : std_logic_vector(6 downto 0) := (others => '0');
    signal z_d3   : std_logic_vector(5 downto 0) := (others => '0');
    signal z_d4   : std_logic_vector(4 downto 0) := (others => '0');
    signal z_d5   : std_logic_vector(3 downto 0) := (others => '0');
    signal z_d6, z_d7 : std_logic_vector(2 downto 0) := (others => '0');
    signal z_d8, z_d9 : std_logic_vector(1 downto 0) := (others => '0');
    signal z_da, z_db : std_logic := '0';
    signal z_a5   : unsigned(12 downto 0) := (others => '0');
    signal z_an   : unsigned(13 downto 0) := (others => '0');
    signal z_lo   : signed(7 downto 0) := (others => '0');
    type t_zr is array (14 to 18) of unsigned(5 downto 0);
    signal z_r    : t_zr := (others => (others => '0'));
    signal y_fd   : unsigned(6 downto 0) := (others => '0');
    signal y_h    : std_logic_vector(4 downto 0) := (others => '0');
    signal y_ok   : std_logic := '0';
    signal k_ry   : std_logic_vector(20 downto 19) := (others => '0');

    -- the picture's code, colours, output
    type t_kc is array (15 to 20) of std_logic_vector(2 downto 0);
    signal k_c    : t_kc := (others => (others => '0'));
    signal k_n    : std_logic_vector(20 downto 15) := (others => '0');
    signal s_cor  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_coa  : unsigned(7 downto 0) := (others => '0');
    signal s_ey   : unsigned(9 downto 0) := (others => '0');                 -- light, 0 .. 703
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');               -- colour, Cb and Cr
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
    fr   <= s_x(1 downto 0);
    s_ls <= g_avid and not s_av(5);

    p_in : process(clk)
    begin
        if rising_edge(clk) then
            s1_y  <= unsigned(data_in.y);
            s_hs  <= s_hs(C_LAT - 2 downto 1) & data_in.hsync_n;
            s_vs  <= s_vs(C_LAT - 2 downto 1) & data_in.vsync_n;
            s_fn  <= data_in.field_n;
            s2_y  <= s1_y;
            s3_y  <= s2_y;
            s4_y  <= s3_y;
            if s_sw(4) = '1' then                      -- S11
                s5_y <= s4_oy & "00";
            else
                s5_y <= s4_y;
            end if;
            s_av  <= s_av(C_LAT - 2 downto 5) & g_avid;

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

            if s_ls = '1' then
                s_x <= (others => '0');
            else
                s_x <= s_x + 1;                        -- (runs on after the line)
            end if;
            if s_ls = '1' or s_fld = '1' then
                s_bk <= not s_bk;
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
    -- The cell clock, and the lines of a row of cells.
    -- A row's first line (k_l0) does pass B of the row two above, its second (k_l1) pass A of the row above, whose cells are
    -- complete; its own cells are taken from the second line on. After the last line nine lines of their own in blanking finish
    -- the map: B43, A44, B44, then rows 45, 46 and 47 from row 44's cells once more. The last of them also prepares line 0.
    ---------------------------------------------------------------------------
    p_cell : process(clk)
        variable v_ky, v_fy : unsigned(16 downto 0);
        variable v_ls : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            c_end <= '0';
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
                if c_h = 8 and c_run = '1' and c_g(6) = '1' and c_g(4) = '1' then  -- one cell after the last
                    c_run <= '0';
                    c_v1  <= '0';
                    c_end <= '1';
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
            if c_end = '1' then
                if z_run = '1' and z_n(3) = '1' then
                    s_mvr <= (others => '0');
                elsif q_b = '1' then
                    s_mvr <= s_mvr + 1;
                end if;
            end if;

            -- the row going out: s_va, s_vb, s_vd = the rows above, at and below the line being prepared
            v_fy := resize(s_fy, 17) + resize(s_inc, 17);
            if s_fld = '1' then
                s_fy <= (others => '0');
                s_va <= (others => '0');
                s_vb <= (others => '0');
                s_vd <= to_unsigned(1, 6);
            elsif c_end = '1' and (c_pre = '0' or z_n(3) = '1') then
                c_bk <= not c_bk;
                s_fy <= v_fy(15 downto 0);
                if v_fy(16) = '1' then
                    s_va <= s_vb;
                    s_vb <= s_vd;
                    if s_vd /= 47 then
                        s_vd <= s_vd + 1;
                    end if;
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Cells coming in. Their RAM is read for them at clock 0 of a cell, for the ink's level at all the others
    ---------------------------------------------------------------------------
    s_smp1 <= '0'    when c_h = 0      else
              c_s(0) when s_vc = "00"  else
              c_h(0) when s_vc = "01"  else '1';
    s_caa  <= '0' & c_g when c_h = 0 else '1' & i_rp when c_bk = '0' else f_th(i_rp);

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
    begin
        if rising_edge(clk) then
            s_ca1 <= s_caq;
            if c_h = 2 then
                s_sm <= unsigned(s_ca1);
            end if;
            s6_y <= s5_y;
            if c_h = 0 then
                s_cs <= (others => '0');
                s_ct <= (s_sm and (15 downto 0 => not k_fst)) + s_cs;
            elsif s_smp1 = '1' then
                s_cs <= s_cs + s6_y;
            end if;

            s_cwe <= '0';
            if h_we = '1' then
                if w_bk = '0' then s_cwa <= '1' & w_c; else s_cwa <= f_th(w_c); end if;
                s_cwd <= "000000" & s_vwd;
                s_cwe <= '1';
            elsif c_h = 2 then
                s_cwa <= '0' & c_gp;
                s_cwd <= std_logic_vector(s_ct);
                s_cwe <= c_v1 and k_cnt;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The passes. A keeps the row's cells for a row. B: less the dark bound, x gain, camera strength (toward a middle grey); then the map's
    -- cell goes there, if it is two steps or more away: a quarter of the way, from eight steps on half of it (with 24 to 30 fields a second
    -- half and all of it). So the camera's noise moves nothing, the dots grow and shrink, and the ink stays thin on what moves.
    --   q(k) = k clocks into a cell
    ---------------------------------------------------------------------------
    x_p <= shift_left(resize(x_ph, 19), 3) + x_pl;

    p_pas : process(clk)
        variable v_r : signed(13 downto 0);
        variable v_o : unsigned(11 downto 0);
        variable v_e : signed(12 downto 0);
        variable v_m : unsigned(12 downto 0);
        variable v_b, v_f : std_logic;
    begin
        if rising_edge(clk) then
            q <= q(10 downto 1) & '0';
            if c_h = 0 and c_run = '1' and not (c_g(6) = '1' and c_g(4) = '1') then
                q(1) <= q_b;
            end if;
            if c_h = 8 then
                s_cw <= c_g;
            end if;
            if q(2) = '1' then
                s_bq <= unsigned(s_cbq(11 downto 0));
            end if;

            if q(3) = '1' then
                x_a <= f_s(s_bq) - f_s(s_low);
            elsif q(8) = '1' then
                x_a <= to_signed(2048, 13) - f_s(s_w);
            end if;
            if q(3) = '1' then
                x_b <= s_g(5 downto 0);
            elsif q(4) = '1' then
                x_b <= s_g(11 downto 6);
            else
                x_b <= s_nc(5 downto 0) or (5 downto 0 => s_nc(6));
            end if;
            x_pl <= f_mul(x_a, x_b(2 downto 0));
            x_ph <= f_mul(x_a, x_b(5 downto 3));

            if q(5) = '1' then
                s_pl <= x_p(18 downto 6);
            end if;
            if q(6) = '1' then
                s_gs <= resize(s_pl, 20) + resize(x_p, 20);
            end if;
            if q(7) = '1' then
                if s_gs(19) = '1' then
                    s_w <= (others => '0');
                elsif s_gs(18 downto 14) /= "00000" then
                    s_w <= (others => '1');
                else
                    s_w <= unsigned(s_gs(13 downto 2));
                end if;
            end if;
            v_r := signed(unsigned'('0' & s_w & '1')) + x_p(18 downto 5);
            if q(10) = '1' then
                x_r <= unsigned(v_r(12 downto 1));
            end if;

            if c_h = 5 then
                s_old <= unsigned(s_mpq);
            end if;
            v_o   := s_old & "1000";
            v_e   := f_s(x_r) - f_s(v_o);
            v_b   := '0';
            v_f   := '0';
            if v_e(12 downto 5) /= "00000000" and v_e(12 downto 5) /= "11111111" then
                v_b := '1';
            end if;
            if v_e(12 downto 7) /= "000000" and v_e(12 downto 7) /= "111111" then
                v_f := '1';
            end if;
            if s_slow = '0' and v_f = '0' then
                v_e := shift_right(v_e, 2);
            elsif s_slow = '0' or v_f = '0' then
                v_e := shift_right(v_e, 1);
            end if;
            v_m   := unsigned(f_s(v_o) + v_e);
            s_mwe <= '0';
            if q(11) = '1' then
                s_mwa <= f_ma(s_mvr, s_cw);
                s_mwd <= std_logic_vector(v_m(11 downto 4));
                s_mwe <= v_b;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Levels: how many cells lie beyond a line. The processor reads the count after the field and sets the next line.
    ---------------------------------------------------------------------------
    p_srv : process(clk)
    begin
        if rising_edge(clk) then
            s_smp <= q(3) and not c_pre;
            s_byd <= '0';
            if (s_bq(11 downto 2) xor (9 downto 0 => s_inv)) < s_thr then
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
    -- first clock of the next one, which waits while a multiplication (32) or a shift (2 a place) runs. The clocks in which it does not need
    -- its RAM belong to the painter. It never stops; a new field sets a flag, and starts it over only if the last one's was never seen.
    -- Interrupt: a line has begun, or the row engine is free. It goes to address 1; "st >rti" goes back.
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
    p_gr    <= p_fe and (c_ph(0) or c_cnt(5) or c_cnt(4) or c_cnt(3) or c_cnt(2) or c_cnt(1));
    c_ra    <= to_unsigned(C_GT, C_PMA - 4) & p_fk & p_l when p_gr = '1' else c_ad when c_ph(1) = '1' else c_pc;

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
                when 6      => c_in <= s_ff & "000" & x"000";
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= "000000" & std_logic_vector(s_cnt);
                when 9      => c_in <= s_tk & "000" & x"000";
                when 10     => c_in <= x"000" & '0' & s_il & s_vc;
                when 11     => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 12     => c_in <= std_logic_vector(resize(signed((not c_rnv(7)) & c_rnv(6 downto 0)), 9)) & "0000000";
                when 13     => c_in <= e_bz & "000" & x"000";
                when others => c_in <= s_vc(1) & "000" & x"000";
            end case;

            c_we <= '0';
            c_ow <= '0';
            c_ex <= '0';
            if s_fld = '1' and (s_ff = '1' or c_on = '0') then
                c_on  <= '1';
                c_ph  <= "00";
                c_pc  <= (others => '0');
                c_cnt <= (others => '0');
                c_mu  <= '0';
                c_is  <= '0';
            elsif c_on = '1' then
                case to_integer(c_ph) is
                    when 0 =>
                        if c_cnt /= 0 then
                            c_cnt <= c_cnt - 1;
                        elsif c_is = '0' and (s_tk = '1' or s_rd = '1') then      -- an interrupt; one more clock here for its address
                            c_is <= '1';
                            c_sp <= c_pc;
                            c_sx <= c_xr;
                            c_pc <= to_unsigned(1, C_PMA);
                        else
                            c_ph <= "01";
                        end if;
                    when 1 =>
                        c_ph <= "10";
                        c_ir <= s_pmq;
                        c_pc <= c_pc + 1;
                    when 2 =>
                        if not (s_rp = '1' and c_ir(15) = '0' and c_ir(9) = '1') then    -- (waits for a random number)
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
                        if w_rti = '1' then
                            c_pc <= c_sp;
                            c_is <= '0';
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

            -- x, and what an interrupt left of it
            if w_x = '1' then
                c_xr <= std_logic_vector(c_a(1 downto 0));
            elsif w_rti = '1' then
                c_xr <= c_sx;
            end if;

            -- the flags
            if s_fld = '1' then
                s_ff <= '1';
            elsif w_fd = '1' then
                s_ff <= '0';
            end if;
            if s_fld = '1' or w_go = '1' then
                s_tk <= '0';
            elsif s_ls = '1' then
                s_tk <= '1';
            end if;
            if s_fld = '1' then
                s_rd <= '0';
            elsif w_kick = '1' or e_dn = '1' then
                s_rd <= '1';
            elsif c_ph = 0 and c_cnt = 0 and c_is = '0' and s_tk = '0' then
                s_rd <= '0';
            end if;
        end if;
    end process;

    -- what it hands out (.out)
    w_x    <= c_ow and c_ir(8) and c_ir(4) and not c_ir(10);
    w_thr  <= c_ow and c_ir(8) and c_ir(3) and not c_ir(10);
    w_low  <= c_ow and c_ir(8) and c_ir(2) and not c_ir(10);
    w_g    <= c_ow and c_ir(8) and c_ir(1) and not c_ir(10);
    w_nc   <= c_ow and c_ir(8) and c_ir(0);
    w_fc   <= c_ow and c_ir(7) and c_ir(4);
    w_fd   <= c_ow and c_ir(7) and c_ir(3);
    w_go   <= c_ow and c_ir(7) and c_ir(2);
    w_kick <= c_ow and c_ir(7) and c_ir(1);
    w_rti  <= c_ow and c_ir(7) and c_ir(0);
    w_ra   <= c_ow and c_ir(6) and c_ir(4);
    w_na   <= c_ow and c_ir(6) and c_ir(3);
    w_nd   <= c_ow and c_ir(6) and c_ir(2);
    w_rr   <= c_ow and c_ir(6) and c_ir(1);
    w_rpx  <= c_ow and c_ir(6) and c_ir(0);
    w_rx0  <= c_ow and c_ir(5) and c_ir(4);
    w_rpy  <= c_ow and c_ir(5) and c_ir(3);
    w_ryc  <= c_ow and c_ir(5) and c_ir(2);
    w_kf   <= c_ow and c_ir(5) and c_ir(1);
    w_rng  <= c_ow and c_ir(5) and c_ir(0);
    w_ia   <= c_ow and c_ir(10) and c_ir(4);
    w_ib   <= c_ow and c_ir(10) and c_ir(3);
    w_set  <= c_ow and c_ir(10) and c_ir(2);
    w_ry   <= c_ow and c_ir(10) and c_ir(1);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_low = '1' then s_low <= unsigned(c_a(14 downto 3)); end if;
            if w_g   = '1' then s_g   <= unsigned(c_a(15 downto 4)); end if;
            if w_nc  = '1' then s_nc  <= unsigned(c_a(15 downto 9)); end if;
            if w_fc  = '1' then s_fc  <= unsigned(c_a(12 downto 0)); end if;
            if w_na  = '1' then s_nwa <= unsigned(c_a(9 downto 0)); end if;
            if w_kf  = '1' then s_kf  <= std_logic_vector(c_a(13 downto 6)); end if;
            if w_rng = '1' then s_rng <= std_logic_vector(c_a(14 downto 7)); end if;
            if w_ia  = '1' then s_ia  <= c_a(15 downto 4); end if;
            if w_ib  = '1' then s_ib  <= c_a(15 downto 4); end if;
            if w_set = '1' then s_set <= unsigned(c_a(2 downto 0)); end if;
            if w_ry  = '1' then s_ry  <= unsigned(c_a(5 downto 0)); end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The map and the noise. A new point of the noise is written in a clock whose reading nobody needs.
    ---------------------------------------------------------------------------
    p_rmp : process(clk)
    begin
        if rising_edge(clk) then
            if s_mwe = '1' then
                r_mp(to_integer(s_mwa)) <= s_mwd;
            end if;
            s_mpq <= r_mp(to_integer(s_adr));
        end if;
    end process;

    s_nwe <= s_nwp and not s_nru;

    p_rnt : process(clk)
    begin
        if rising_edge(clk) then
            if s_nwe = '1' then
                r_nt(to_integer(s_nwa)) <= s_nwd;
            end if;
            s_nq <= r_nt(to_integer(s_nra));
            if w_nd = '1' then
                s_nwd <= std_logic_vector(c_a(14 downto 5));
                s_nwp <= '1';
            elsif s_nwe = '1' then
                s_nwp <= '0';
            end if;
        end if;
    end process;

    s_cba <= f_th(c_g) when q(1) = '1' else c_bk & d_rp;

    p_rcb : process(clk)
    begin
        if rising_edge(clk) then
            if s_bwe = '1' then
                r_cb(to_integer(s_bwa)) <= s_bwd;
            end if;
            s_cbq <= r_cb(to_integer(s_cba));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The energy for the next line, one column a cell (column c_gp in cell c_g). In 1/4096 of the map's range, and .375 of it more:
    -- the map's column (three rows of cells: quadratic B-spline), and the noise's: two columns of its table the same way, and straight between them.
    --   c_h 0 .. 2 the map is read, 3 .. 5 the noise (3: a cell for the pass)       4 .. 8, 0 .. 2 the two factors of a product, two clocks later the sum
    --   n(3) the noise's column    n(5 .. 8) between two of them    n(9) the energy    n(10 .. 18) x the walk's scale; the map x the levels' range
    ---------------------------------------------------------------------------
    s_mp <= resize(shift_left(resize(s_mph, 18), 3) + s_mpl, 18);

    p_red : process(clk)
        variable v_b : unsigned(5 downto 0);
        variable v_n : unsigned(4 downto 0);
        variable v_t, v_u : unsigned(6 downto 0);
        variable v_d : signed(10 downto 0);
        variable v_f : unsigned(4 downto 0);
        variable v_x : signed(14 downto 0);
        variable v_ls : signed(15 downto 0);
        variable v_ks : unsigned(16 downto 0);
        variable v_rs : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- the map's address: three rows; the cell the pass is about to write; the row engine
            case to_integer(c_h) is
                when 0      => v_b := s_va;
                when 1      => v_b := s_vb;
                when 2      => v_b := s_vd;
                when 3      => v_b := s_mvr;
                when others => v_b := e_ym;
            end case;
            if c_h(4 downto 2) /= "000" then
                s_adr <= f_ma(v_b, e_xm);
            elsif c_h(1 downto 0) = "11" then
                s_adr <= f_ma(v_b, c_g);
            else
                s_adr <= f_ma(v_b, c_gp);
            end if;
            -- the noise's
            v_n   := resize(s_vb(5 downto 1), 5);
            s_nru <= '1';
            case to_integer(c_h) is
                when 3      => null;
                when 4      => v_n := v_n + 1;
                when 5      => v_n := v_n + 2;
                when others => s_nru <= e_nr;
            end case;
            if v_n(4) = '1' and v_n(3) = '1' then
                v_n := "10111";
            end if;
            if c_h = 3 or c_h = 4 or c_h = 5 then
                s_nra <= f_na(v_n, n_c);
            else
                s_nra <= f_na(e_ny, e_nx);
            end if;

            -- a + (b - a) t^2 / 2 ..
            if c_h = 5 or c_h = 6 or c_h = 7 then
                s_sq1 <= unsigned(s_nq);
            else
                s_sq1 <= unsigned(s_mpq) & "00";
            end if;
            s_sq2 <= s_sq1;
            if c_h = 4 or c_h = 7 then
                s_rb <= s_sq1;
            end if;
            v_t := s_fy(15 downto 9);
            v_u := s_vb(0) & s_fy(15 downto 10);
            v_d := f_s(s_sq2) - f_s(s_sq1);
            case to_integer(c_h) is
                when 4      => s_ma <= v_d;                         s_mb <= s_wa;
                when 5      => s_ma <= not v_d;                     s_mb <= s_wc;
                when 6      => s_ma <= signed(resize(v_t, 11));     s_mb <= v_t;
                when 7      => s_ma <= v_d;                         s_mb <= s_wan;
                when 8      => s_ma <= not v_d;                     s_mb <= s_wcn;
                when 0      => s_ma <= signed(resize(not v_t, 11)); s_mb <= not v_t;
                when 1      => s_ma <= signed(resize(v_u, 11));     s_mb <= v_u;
                when others => s_ma <= signed(resize(not v_u, 11)); s_mb <= not v_u;
            end case;
            s_mpl <= f_mul(s_ma, s_mb(2 downto 0));
            s_mph <= f_mul(s_ma, s_mb(6 downto 3));
            if c_h = 5 or c_h = 8 then
                s_sum <= signed(resize(s_rb & "10000000", 20));
            else
                s_sum <= s_sum + resize(s_mp, 20);
            end if;
            if c_h = 8 then s_wc  <= unsigned(s_mp(13 downto 7)); end if;
            if c_h = 2 then s_wa  <= unsigned(s_mp(13 downto 7)); end if;
            if c_h = 3 then s_wcn <= unsigned(s_mp(13 downto 7)); end if;
            if c_h = 4 then s_wan <= unsigned(s_mp(13 downto 7)); end if;

            n <= n(18 downto 1) & '0';
            if c_h = 8 then
                n(1) <= c_run;
                h_m  <= unsigned(s_sum(17 downto 6));
                h_f1 <= '0';
                if c_g = 0 then h_f1 <= '1'; end if;
            end if;

            -- which column of the noise: half a step of its table a cell, 3 / 8 at SD
            if s_av(6) = '0' and s_av(5) = '1' then
                n_c <= (others => '0');
                n_f <= "010" & s_vc(1);
            elsif c_go = '1' then
                n_c <= (others => '0');
                n_f <= "010" & s_vc(1);
            elsif c_h = 8 then
                v_f := resize(n_f, 5) + unsigned'('0' & not s_vc(1) & s_vc(1) & s_vc(1) & '0');
                n_f <= v_f(3 downto 0);
                n_w <= '0';
                if v_f(4) = '1' or c_g = 0 then
                    n_c <= n_c + 1;
                    n_w <= '1';
                end if;
                n_w1 <= n_w;
                n_f1 <= n_f;
            end if;
            if n(3) = '1' then
                if n_w1 = '1' then
                    n_v0 <= n_v1;
                end if;
                n_v1 <= signed(std_logic_vector'('0' & std_logic_vector(s_sum(17 downto 5)))) - 2560;
            end if;
            if n(4) = '1' then
                n_d  <= resize(n_v1, 15) - resize(n_v0, 15);
                n_fs <= n_f1;
                n_lp <= (others => '0');
            else
                v_ls := resize(n_lp, 16);
                if n_fs(0) = '1' then
                    v_ls := v_ls + resize(n_d, 16);
                end if;
                if n(5) = '1' or n(6) = '1' or n(7) = '1' or n(8) = '1' then
                    n_lp <= v_ls(15 downto 1);
                    n_fs <= '0' & n_fs(3 downto 1);
                end if;
            end if;
            if n(5) = '1' then
                n_x0 <= resize(f_s(h_m), 15) + resize(n_v0, 15);
            end if;

            -- the energy, 0 .. 7936; then two products, a bit a clock from the lowest on
            v_x  := n_x0 + n_lp;
            v_ks := '0' & h_ka;
            if h_kb(0) = '1' then
                v_ks := v_ks + (h_e & "000");
            end if;
            v_rs := '0' & h_ra;
            if h_rb(0) = '1' then
                v_rs := v_rs + h_m1;
            end if;
            h_ka <= v_ks(16 downto 1);
            h_ra <= v_rs(10 downto 1);
            h_kb <= '0' & h_kb(8 downto 1);
            h_rb <= '0' & h_rb(8 downto 1);
            if n(9) = '1' then
                if v_x(14) = '1' then
                    h_e <= (others => '0');
                elsif v_x(13) = '1' or v_x(12 downto 8) = "11111" then
                    h_e <= "1111100000000";
                else
                    h_e <= unsigned(v_x(12 downto 0));
                end if;
                h_m1 <= h_m(11 downto 2);
                h_f2 <= h_f1;
                case s_vc is
                    when "00"   => h_kb <= std_logic_vector(to_unsigned(57, 9));        -- 32 x 1024 / N^2 (N: a cell's width in pixels)
                    when "01"   => h_kb <= std_logic_vector(to_unsigned(128, 9));
                    when others => h_kb <= std_logic_vector(to_unsigned(405, 9));
                end case;
                h_rb <= s_rng & '0';
            end if;
            if n(18) = '1' or n(9) = '1' then
                h_ka <= to_unsigned(256, 16);                                           -- (rounded)
                h_ra <= (others => '0');
            end if;

            -- into the lists for the next line; the first cell only starts them
            s_bwe <= '0';
            h_we  <= '0';
            if n(18) = '1' then
                s_bwa <= w_bk & w_c;
                s_bwd <= std_logic_vector(v_ks(16 downto 1));
                s_vwd <= std_logic_vector(v_rs(10 downto 1));
                if h_f2 = '1' then
                    w_c  <= (others => '0');
                    w_bk <= not c_bk;
                else
                    s_bwe <= '1';
                    h_we  <= '1';
                    if w_c = 0 then
                        d_st <= h_e;
                    end if;
                end if;
            elsif c_h = 3 then                                                          -- (pass A)
                s_bwa <= f_th(c_g);
                if s_vc(1) = '1' and s_il = '1' then
                    s_bwd <= "0000" & std_logic_vector(s_sm(14 downto 3));
                else
                    s_bwd <= "0000" & std_logic_vector(s_sm(15 downto 4));
                end if;
                s_bwe <= q_a and c_run and not (c_g(6) and c_g(4));
            end if;
            if h_we = '1' then
                w_c <= w_c + 1;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The walk along the line. R = the energy's columns on this line. Inside a cell the slope changes evenly:
    --   d_v += d_s;  d_s += 2 e(g), or e(g) + e(g + 1) where a cell ends;  e(g) = R(g+1) - 2 R(g) + R(g-1)
    -- d_v = 2 N^2 R along the curve, at t13; R was multiplied so that this is the energy x 16384 (in 1/256 of the map's range) at every size.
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
                d_rq <= unsigned(s_cbq);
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
                d_en <= resize(d_dn, 18) - resize(d_dl, 18);
            end if;
            if d_t2 = '1' then
                d_es <= resize(d_ec, 19) + resize(d_en, 19);
            end if;
            if s_av(12) = '0' then
                d_ec <= (others => '0');
                d_s  <= (others => '0');
            elsif c_h = 6 then
                d_ec <= d_en;
                d_s  <= d_s + resize(d_es, 21);
            else
                d_s  <= d_s + resize(d_ec & '0', 21);
            end if;
            if s_av(13) = '0' then
                d_v <= signed(std_logic_vector'('0' & std_logic_vector(d_st) & "0000000000"));
            else
                d_v <= d_v + resize(d_s, 24);
            end if;

            -- t14: which of the five colours
            d_c1 <= f_ge(unsigned(d_v(22 downto 11)), 1293) and not d_v(23);
            d_c2 <= f_ge(unsigned(d_v(22 downto 11)), 1871) and not d_v(23);
            d_c3 <= f_ge(unsigned(d_v(22 downto 11)), 2396) and not d_v(23);
            d_c4 <= f_ge(unsigned(d_v(22 downto 11)), 2921) and not d_v(23);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The ink: the picture's light, averaged over four or five pixels, against the map at the same place (straight lines between the middles
    -- of its cells, eight steps a cell). Darker by more than one amount: black, lighter by more than another: light. The dark bound and both
    -- amounts are in s_ia, s_ib. Ink likes to go on: each of three pixels of the line above that has it brings its bound 8 counts nearer. Then
    -- three votes of five pixels. So the noise of the camera makes no specks and no fringes.
    --   t10 the light    t11 the difference    t13 the pixel's own vote    t16 the ink
    -- The own scene and Osc have nothing to ink: there the border between the third colour and the fourth is drawn, black around it, thicker on
    -- the side where the light falls off, and a light rim inside on the other. Both as wide as the slope is steep: strokes that taper.  t16
    ---------------------------------------------------------------------------
    p_ink : process(clk)
        variable v_b, v_h : std_logic;
        variable v_p, v_q : unsigned(2 downto 0);
    begin
        if rising_edge(clk) then
            if c_h /= 1 then                                                    -- (then a sum of p_cap is here)
                i_wq <= unsigned(s_caq(9 downto 0));
            end if;
            if g_go = '1' then
                i_ac <= i_wq & "000";
                i_wa <= i_wq;
                i_wd <= (others => '0');
                i_rp <= to_unsigned(1, 7);
            else
                if c_end = '1' then
                    i_rp <= (others => '0');
                elsif c_h = resize(s_cm1(4 downto 1), 5) and s_av(6) = '1' then
                    i_wd <= f_s(i_wq) - f_s(i_wa);
                    i_wa <= i_wq;
                    if i_rp /= 79 then
                        i_rp <= i_rp + 1;
                    end if;
                end if;
                if s_smp1 = '1' and s_av(6) = '1' then
                    i_ac <= unsigned(signed(i_ac) + resize(i_wd, 13));
                end if;
            end if;
            -- [1 2 2 2 1] with 1080 lines, else [1 3 3 1]
            i_y6 <= resize(s5_y, 11) + resize(s6_y, 11);
            i_y7 <= i_y6;
            if s_vc = "00" then
                i_y8 <= i_y7;
            else
                i_y8 <= i_y6;
            end if;
            i_a  <= resize(i_y6, 12) + resize(i_y8, 12);
            i_a1 <= i_a;
            i_l  <= resize(i_a, 13) + resize(i_a1, 13);
            i_f  <= f_s(i_l(12 downto 1)) - f_s(i_ac(12 downto 1));
            -- the line above: the pixel over this one and the ones two to its left and right. What they are, this one is likely to be too
            if s_av(17) = '1' then
                r_ik(to_integer(s_x - 11)) <= i_wb & i_wh;
            end if;
            s_ikq <= r_ik(to_integer(s_x));
            if s_fld = '1' then
                i_1st <= '1';
            elsif s_av(18) = '1' and s_av(17) = '0' then
                i_1st <= '0';
            end if;
            v_b := s_ikq(1) and not i_1st;
            v_h := s_ikq(0) and not i_1st;
            if s_av(8) = '0' then                                               -- (the line begins: all as its first)
                i_ub <= (others => v_b);
                i_uh <= (others => v_h);
            else
                i_ub <= i_ub(3 downto 0) & v_b;
                i_uh <= i_uh(3 downto 0) & v_h;
            end if;
            v_p  := '0' & f_ma3(i_ub(0), i_ub(2), i_ub(4)) & (i_ub(0) xor i_ub(2) xor i_ub(4));
            v_q  := '0' & f_ma3(i_uh(0), i_uh(2), i_uh(4)) & (i_uh(0) xor i_uh(2) xor i_uh(4));
            i_us <= signed(v_q - v_p);                                          -- t11
            i_g  <= (i_f(12 downto 5) + resize(i_us, 8)) & i_f(4 downto 0);
            v_b := '0';
            v_h := '0';
            if resize(i_g, 14) < (s_ia & "00") then
                v_b := not s_sw(0) and not i_on;
            end if;
            if resize(i_g, 14) > (s_ib & "00") then
                v_h := not s_sw(0) and not i_on;
            end if;
            i_b <= i_b(16 downto 13) & v_b;
            i_h <= i_h(16 downto 13) & v_h;
            if s_av(10) = '0' then                                              -- the line's last two pixels: as the one before them
                i_b(13) <= i_b(13);
                i_h(13) <= i_h(13);
            end if;
            if s_av(15) = '0' then                                              -- its first two: as the third
                i_b <= (others => v_b);
                i_h <= (others => v_h);
            end if;
            i_kb <= f_m5(i_b);
            i_kh <= f_m5(i_h);
            i_wb <= i_kb;
            i_wh <= i_kh;

            i_on <= s_sw(4) or s_nc(6) or (s_nc(5) and s_nc(4));                -- (from 25 % of the camera down)
            i_c  <= d_v(23 downto 11) - to_signed(2396, 13);                    -- t14
            if s_vc = "00" then
                i_s <= d_s(20 downto 7);
            else
                i_s <= resize(d_s(20 downto 8), 14);
            end if;
            i_e  <= resize(i_c, 15) - resize(i_s, 15);                          -- t15
            i_dk <= i_c(12);
            i_nr <= '0';
            if i_c(11 downto 4) = "11111111" then
                i_nr <= '1';
            end if;
            i_ob <= '0';                                                        -- t16
            if i_dk = '1' and (i_nr = '1' or i_e(14) = '0' or i_e(13 downto 5) = "111111111") then
                i_ob <= i_on and not s_sw(0);
            end if;
            i_oh <= i_on and not s_sw(0) and not i_dk and i_e(14);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The random numbers. Three of four clocks belong to the painter; the fourth goes round: the row engine, the stars, the row engine, the processor.
    ---------------------------------------------------------------------------
    p_rnd : process(clk)
    begin
        if rising_edge(clk) then
            s_rnq <= r_rn(to_integer(s_rna));

            e_w0 <= '0';
            e_w1 <= e_w0;
            t_f0 <= '0';
            t_f1 <= t_f0;
            c_r0 <= '0';
            c_r1 <= c_r0;
            if fr /= 3 then
                s_rna <= p_ra;
            elsif s_x(2) = '0' then
                s_rna <= e_ra;
                e_w0  <= e_wq;
            elsif s_x(3) = '0' then
                s_rna <= t_a;
                t_f0  <= '1';
            else
                s_rna <= c_rna;
                c_r0  <= s_rp;
            end if;

            if t_f1 = '1' then
                t_wn <= s_rnq(15 downto 13) & s_rnq(9 downto 0);
            end if;
            if w_ra = '1' then
                c_rna <= unsigned(c_a(15 downto 8));
                s_rp  <= '1';
            elsif c_r1 = '1' then
                c_rnv <= unsigned(std_logic_vector'(s_rnq(9 downto 4) & s_rnq(1 downto 0)));
                s_rp  <= '0';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The painter: the dots of the next line, column after column of the three grids. A column takes four clocks (fr): the dots of the row above,
    -- of this one and of the one below (c0 at fr = 0, 1, 2), so its sums and the RAMs are shared.
    --   c1 .. c3 the dot's random number    c4 how far the line is from its middle, 1/512 of the pitch    c5, c6 the square of that; the dot's size
    --   c7 .. c9 the root of the difference    c10, c11 x pitch: half the chord; the middle    c12 the ends    c13 (l0) the place in the line's RAM
    ---------------------------------------------------------------------------
    p_tab : process(clk)
    begin
        if rising_edge(clk) then
            s_sqq <= r_sq(to_integer(i4_a));
            s_rtq <= r_rt(to_integer(s_rta));
            if s_rwe = '1' then
                r_rh(to_integer(s_rwa)) <= s_rwd;
            end if;
            s_rhq <= r_rh(to_integer(s_rha));
        end if;
    end process;

    p_dot : process(clk)
        variable v_o  : signed(1 downto 0);
        variable v_d  : signed(7 downto 0);
        variable v_q  : signed(10 downto 0);
        variable v_h  : signed(16 downto 0);
        variable v_e, v_s : signed(15 downto 0);
        variable v_a  : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- the grid's four words
            p_fv <= p_gr;
            p_k  <= p_fk;
            if p_gr = '1' then
                p_fk <= p_fk + 1;
                if p_fk = 3 then
                    p_fe <= '0';
                end if;
            end if;
            if p_fv = '1' then
                case p_k is
                    when "00"   => p_px  <= unsigned(s_pmq(11 downto 0));
                    when "01"   => p_run <= resize(signed(s_pmq), 18);
                    when "10"   => p_yf  <= unsigned(s_pmq(14 downto 6));
                    when others => p_ra  <= unsigned(s_pmq(15 downto 8));
                                   p_sl  <= unsigned(s_pmq(1 downto 0));
                                   p_rdy <= '1';
                end case;
            end if;

            -- the columns
            p_end <= '0';                                                               -- the column at c10 .. c12 begins beyond the line's end
            if p_run(17) = '0' then
                case s_vc is
                    when "00"   => if p_run(16) = '1' or p_run(15 downto 12) = "1111" then p_end <= '1'; end if;
                    when "01"   => if p_run(16) = '1' or (p_run(15) = '1' and (p_run(14) = '1' or p_run(13) = '1')) then p_end <= '1'; end if;
                    when others => if p_run(16) = '1' or p_run(15) = '1' or (p_run(14) = '1' and p_run(13) = '1') then p_end <= '1'; end if;
                end case;
            end if;
            if p_on = '1' then                                                          -- 89 words further for the next row, 1 for the next column
                if fr = 2 then
                    p_ra <= p_ra + 79;
                elsif fr /= 3 then
                    p_ra <= p_ra + 89;
                end if;
            end if;
            case fr is
                when "00"   => null;
                when "01"   =>
                    p_w <= p_w(2 downto 1) & p_on;
                    if p_w(3) = '1' then
                        p_run <= p_run + signed(resize(p_px, 18));
                        if p_end = '1' then
                            p_on <= '0';
                            p_w  <= "000";
                            if p_l /= 2 then
                                p_l  <= p_l + 1;
                                p_fe <= '1';
                            end if;
                        end if;
                    end if;
                when "10"   =>
                    if p_w(2) = '1' then
                        p_col <= p_col + 1;
                    end if;
                when others =>
                    if p_rdy = '1' then
                        p_rdy <= '0';
                        p_on  <= '1';
                        p_col <= (others => '0');
                    end if;
            end case;

            -- c3
            i3_ay <= unsigned(s_rnq(9 downto 4));
            i3_ax <= unsigned(s_rnq(3 downto 0));
            -- c4
            case fr is
                when "11"   => v_o := "01"; s_rha <= f_ra(p_l, p_sl, p_col);            -- the row above
                when "00"   => v_o := "00"; s_rha <= f_ra(p_l, p_sl + 1, p_col);
                when others => v_o := "11"; s_rha <= f_ra(p_l, p_sl + 2, p_col);
            end case;
            v_d := signed(std_logic_vector'(std_logic_vector(v_o) & std_logic_vector(p_yf(8 downto 3)))) - signed(resize(i3_ay, 8));
            if v_d(7) /= v_d(6) then
                i4_a <= (others => '1');
            else
                i4_a <= unsigned(std_logic_vector'(std_logic_vector(v_d(5 downto 0)) & std_logic_vector(p_yf(2 downto 0)))) xor (8 downto 0 => v_d(7));
            end if;
            -- c5: the RAMs. c6: quarters of the square's steps (close to the middle its table has them)
            i5_q  <= not (i4_a(8) or i4_a(7));
            if i5_q = '1' then
                i6_sq <= "00" & unsigned(s_sqq);
            else
                i6_sq <= unsigned(s_sqq) & "00";
            end if;
            i6_rh <= unsigned(s_rhq);
            -- c7: a small difference by its quarters, the root is halved then (i10_hf). The row engine has the clock between
            v_q := f_s(i6_rh & "00") - f_s(i6_sq);
            i7_hf <= '0';
            if fr = 1 then
                s_rta <= '1' & e_ix;
            elsif v_q(10) = '1' then
                s_rta <= (others => '0');
            elsif v_q(9 downto 8) = "00" then
                s_rta <= '0' & unsigned(v_q(7 downto 0));
                i7_hf <= '1';
            else
                s_rta <= '0' & unsigned(v_q(9 downto 2));
            end if;
            i8_hf  <= i7_hf;
            i9_hf  <= i8_hf;
            i10_hf <= i9_hf;
            -- c9 (c8: the RAM)
            i9_rt <= unsigned(s_rtq);
            i4_ax <= i3_ax; i5_ax <= i4_ax; i6_ax <= i5_ax; i7_ax <= i6_ax; i8_ax <= i7_ax; i9_ax <= i8_ax;
            -- c10
            i10_pl <= f_mul(f_s(p_px(11 downto 4)), i9_rt(3 downto 0));
            i10_ph <= f_mul(f_s(p_px(11 downto 4)), i9_rt(7 downto 4));
            i10_of <= f_mul(f_s(p_px(11 downto 3)), i9_ax);
            i10_nz <= '0';
            if i9_rt /= 0 then
                i10_nz <= '1';
            end if;
            -- c11: half the chord and the middle, 1/8 pixel
            v_h   := shift_left(resize(i10_ph, 17), 4) + i10_pl;
            i11_h <= unsigned(v_h(15 downto 6));
            if i10_hf = '1' then
                i11_h <= '0' & unsigned(v_h(15 downto 7));
            end if;
            i11_m <= p_run(17 downto 2) + resize(i10_of(13 downto 3), 16);
            i11_v <= i10_nz and p_w(3);
            -- c12
            v_s   := i11_m - resize(f_s(i11_h), 16);
            v_e   := i11_m + resize(f_s(i11_h), 16);
            i12_s <= v_s(15 downto 3);
            i12_e <= v_e(15 downto 3);
            i12_v <= i11_v;
            -- c13; every fourth clock clears a group of the line that is shown, on its way to the reader
            v_a := unsigned(i12_s(10 downto 0)) and (10 downto 0 => not i12_s(12));     -- (cut at the line's start)
            if fr = 3 then
                l0_a <= s_bk & s_x(10 downto 2);
                l0_d <= '1';
                l0_v <= '0';
            else
                l0_a <= (not s_bk) & v_a(10 downto 2);
                l0_d <= '0';
                l0_v <= i12_v and not i12_e(12) and (i12_s(12) or not i12_s(11));
                if v_a(7 downto 0) = unsigned(i12_e(7 downto 0)) then
                    l0_v <= '0';
                end if;
            end if;
            l0_s <= v_a(1 downto 0);
            l0_e <= (unsigned(i12_e(7 downto 2)) - v_a(7 downto 2)) & unsigned(i12_e(1 downto 0));

            -- a new line: from the first grid on
            if w_go = '1' then
                p_fe  <= '1';
                p_fk  <= "00";
                p_l   <= "00";
            end if;
            if w_go = '1' or s_ls = '1' or s_fld = '1' then
                p_on  <= '0';
                p_rdy <= '0';
                p_fv  <= '0';
                p_w   <= "000";
                i11_v <= '0';
                i12_v <= '0';
            end if;
            if s_ls = '1' or s_fld = '1' then
                p_fe  <= '0';
                l0_v  <= '0';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The line's dots. A word is four pixels: where in them a dot starts (the first one), and where the farthest of those ends. Read, join, write
    -- back; the last two results go straight to a dot that needs the same word.
    ---------------------------------------------------------------------------
    p_lin : process(clk)
    begin
        if rising_edge(clk) then
            if l2_v = '1' or l2_d = '1' then
                r_ln(to_integer(l2_a)) <= std_logic_vector(m_wd);
            end if;
            s_lnq <= r_ln(to_integer(l0_a));
        end if;
    end process;

    p_mrg : process(all)
        variable v_q : unsigned(9 downto 0);
    begin
        v_q := l2_q;
        if l2_q1 = '1' then
            v_q := m_rg;
        end if;
        m_wd <= v_q;
        if l2_d = '1' then
            m_wd <= "1100000000";
        else
            if l2_s < v_q(9 downto 8) then m_wd(9 downto 8) <= l2_s; end if;
            if l2_e > v_q(7 downto 0) then m_wd(7 downto 0) <= l2_e; end if;
        end if;
    end process;

    p_rdr : process(clk)
        variable v_m : unsigned(7 downto 0);
        variable v_p : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            l1_a  <= l0_a; l1_s <= l0_s; l1_e <= l0_e; l1_v <= l0_v; l1_d <= l0_d;
            l2_a  <= l1_a; l2_s <= l1_s; l2_e <= l1_e; l2_v <= l1_v; l2_d <= l1_d;
            l1_q1 <= '0';
            l1_q2 <= '0';
            if l0_a = l1_a and l1_v = '1' then l1_q1 <= '1'; end if;
            if l0_a = l2_a and l2_v = '1' then l1_q2 <= '1'; end if;
            l2_q1 <= l1_q1;
            if l1_q2 = '1' then
                l2_q <= m_rg;
            else
                l2_q <= unsigned(s_lnq);
            end if;
            m_rg <= m_wd;

            -- four pixels: up to where the dots reach that started before them; then the new ones
            if fr = 2 then
                v_m := b_r;
                if b_e > b_r then
                    v_m := b_e;
                end if;
                if v_m(7 downto 2) = 0 or s_av(12) = '0' then
                    b_r <= (others => '0');
                else
                    b_r <= (v_m(7 downto 2) - 1) & v_m(1 downto 0);
                end if;
                b_s <= l2_q(9 downto 8);
                b_e <= l2_q(7 downto 0);
            end if;
            v_p   := fr + 1;
            k_d13 <= '0';
            if s_av(12) = '1' then
                if b_r(7 downto 2) /= 0 or v_p < b_r(1 downto 0) then
                    k_d13 <= '1';
                end if;
                if v_p >= b_s and (b_e(7 downto 2) /= 0 or v_p < b_e(1 downto 0)) then
                    k_d13 <= '1';
                end if;
            end if;
            k_d14 <= k_d13;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The row engine: the sizes of a row of dots, long before the painter needs them. For each: where its middle lies in the map (steps 0 .. 4),
    -- the noise there, from the four nearest points of its table (6 .. 9), the map's four cells nearest to it (10 .. 13), and from the energy how
    -- much it wants to be there (a table); that x its own size x K3, a bit a clock (e_p), while the next dot is on its way. The square of the
    -- radius, 255 = .8625 of the pitch.
    ---------------------------------------------------------------------------
    e_rd <= '1' when e_on = '1' and (e_t = 10 or e_t = 11 or e_t = 12 or e_t = 13) and c_h(4 downto 2) /= "000" and q(11) = '0' else '0';
    e_nr <= '1' when e_on = '1' and (e_t = 6 or e_t = 7 or e_t = 8 or e_t = 9) and not (c_h = 3 or c_h = 4 or c_h = 5) else '0';
    e_nx <= e_xh(6 downto 1) + unsigned'("" & (e_xh(0) and e_t(0)));
    e_ny <= e_yh(5 downto 1) + unsigned'("" & (e_yh(0) and e_t(3)));
    e_ym <= e_y(7 downto 2) + unsigned(std_logic_vector'((5 downto 1 => e_t(2) and not e_up(1)) & e_t(2)));
    e_xm <= e_xs(8 downto 2) + unsigned(std_logic_vector'((6 downto 1 => e_t(0) and not e_up(0)) & e_t(0)));

    p_row : process(clk)
        variable v_s : unsigned(8 downto 0);
        variable v_k : unsigned(2 downto 0);
        variable v_b : std_logic;
        variable v_y : unsigned(7 downto 0);
        variable v_x : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            e_dn <= '0';

            -- its random number, one ahead
            if e_w0 = '1' then
                e_wq <= '0';
                e_ra <= e_ra + 1;
            end if;
            if e_w1 = '1' then
                e_wd <= s_rnq;
                e_wk <= '1';
            end if;

            -- what comes back from the map and the noise
            e_r  <= e_r(2 downto 1) & e_rd;
            e_n  <= e_n(2 downto 1) & e_nr;
            if e_r(2) = '1' then
                e_q <= unsigned('0' & s_mpq(C_PB - 1 downto 1));
            else
                e_q <= unsigned(s_nq(9 downto 2));
            end if;
            if e_t = 4 then
                e_s <= to_signed(-587, 11);
            elsif e_n(3) = '1' or e_r(3) = '1' then
                e_s <= e_s + f_s(e_q);
            end if;

            if e_on = '1' then
                e_t <= e_t + 1;
                case to_integer(e_t) is
                    when 0 =>
                        e_xo <= f_mul(f_s(e_pc(10 downto 5)), unsigned(e_wd(3 downto 1)));
                        e_yo <= f_mul(f_s(e_py), unsigned(e_wd(9 downto 7)));
                        e_h1 <= e_wd(15 downto 10);
                        if e_wk = '1' then
                            e_wk <= '0';
                            e_wq <= '1';
                        else
                            e_t <= e_t;
                        end if;
                    when 1 =>
                        e_xc  <= e_x(15 downto 6) + resize(e_xo(9 downto 4), 10);
                        e_yd  <= resize(e_yc, 10) + resize(e_yo(9 downto 4), 10);
                        e_end <= not e_x(15) and e_x(14) and (e_x(13) or e_x(12));          -- (this one begins beyond the picture: the last)
                        e_x   <= e_x + signed(resize(e_pc, 16));
                    when 2 =>
                        if e_xc(9) = '1' then
                            e_xs <= (others => '0');
                        elsif e_xc(8) = '1' and (e_xc(7) = '1' or e_xc(6) = '1') then
                            e_xs <= to_unsigned(319, 9);
                        else
                            e_xs <= unsigned(e_xc(8 downto 0));
                        end if;
                        if e_yd(9) = '1' then
                            e_y <= (others => '0');
                        elsif e_yd(8 downto 2) >= 45 then
                            e_y <= to_unsigned(179, 8);
                        else
                            e_y <= unsigned(e_yd(7 downto 0));
                        end if;
                    when 3 =>
                        e_xn <= e_xs;
                        if s_vc(1) = '1' then                                               -- (a cell is 18 units wide there)
                            e_xn <= e_xs - e_xs(8 downto 2);
                        end if;
                        v_y  := e_y + 6;
                        e_yh <= v_y(7 downto 2);
                        -- on which side the nearest cells beside its own are (inside the picture)
                        e_up(0) <= e_xs(1);
                        if e_xs(8 downto 2) = 0 then
                            e_up(0) <= '1';
                        elsif e_xs(8) = '1' and e_xs(5 downto 2) = "1111" then
                            e_up(0) <= '0';
                        end if;
                        e_up(1) <= e_y(1);
                        if e_y(7 downto 2) = 0 then
                            e_up(1) <= '1';
                        elsif e_y(7) = '1' and e_y(5 downto 4) = "11" then
                            e_up(1) <= '0';
                        end if;
                    when 4 =>
                        v_x  := e_xn + 6;
                        e_xh <= v_x(8 downto 2);
                        e_t  <= to_unsigned(6, 4);
                    when 5 | 6 | 7 | 8 | 9 =>
                        if e_nr = '0' then e_t <= e_t; end if;
                    when 10 | 11 | 12 | 13 =>
                        if e_rd = '0' then e_t <= e_t; end if;
                    when others =>
                        if e_tp = '0' and e_pb = '0' and e_r = "000" then
                            if e_s(10 downto 9) = "00" then
                                e_ix <= unsigned(e_s(8 downto 1));
                            else
                                e_ix <= (others => '0');
                            end if;
                            e_h   <= e_h1;
                            e_lst <= e_end;
                            e_tp  <= '1';
                            e_on  <= not e_end;
                            e_t   <= (others => '0');
                        else
                            e_t <= e_t;
                        end if;
                end case;
            end if;

            -- the table (its RAM is free every fourth clock), then the products
            e_t0 <= '0';
            e_t1 <= e_t0;
            if e_tp = '1' and fr = 1 then
                e_tp <= '0';
                e_t0 <= '1';
            end if;
            v_k := e_p(2 downto 0) + 2;
            v_b := e_h(0);
            if e_p(3) = '1' or e_p(2 downto 1) = "11" then
                v_b := s_kf(to_integer(v_k));
            end if;
            v_s := '0' & e_ac;
            if v_b = '1' then
                v_s := v_s + e_mu;
            end if;
            s_rwe <= '0';
            if e_t1 = '1' then
                e_mu <= unsigned(s_rtq);
                e_ac <= (others => '0');
                e_p  <= (others => '0');
                e_pb <= '1';
            elsif e_pb = '1' then
                e_p  <= e_p + 1;
                e_h  <= '0' & e_h(5 downto 1);
                e_ac <= v_s(8 downto 1);
                if e_p = 5 then
                    e_mu <= v_s(8 downto 1);
                    e_ac <= (others => '0');
                end if;
                if e_p = 13 then
                    e_pb  <= '0';
                    s_rwe <= '1';
                    e_wc  <= e_wc + 1;
                    if e_lst = '1' then
                        e_bz <= '0';
                        e_dn <= '1';
                    end if;
                end if;
            end if;
            s_rwa <= f_ra(e_g, e_sl, e_wc);
            s_rwd <= std_logic_vector(v_s(8 downto 1));
            if e_g(1) = '1' and v_s(8 downto 2) = 0 then                                    -- (specks of the finest grid)
                s_rwd <= (others => '0');
            end if;

            -- a row to do
            if w_rr  = '1' then e_ra <= unsigned(c_a(15 downto 8)); e_sl <= unsigned(c_a(1 downto 0)); e_g <= unsigned(c_xr); end if;
            if w_rpx = '1' then e_pc <= unsigned(c_a(10 downto 0)); end if;
            if w_rx0 = '1' then e_x  <= c_a(15 downto 0); end if;
            if w_rpy = '1' then e_py <= unsigned(c_a(10 downto 5)); end if;
            if w_ryc = '1' then
                e_yc <= c_a(14 downto 6);
                e_bz <= '1';
                e_on <= '1';
                e_t  <= (others => '0');
                e_wc <= (others => '0');
                e_wk <= '0';
                e_wq <= '1';
            end if;
            if s_fld = '1' then
                e_bz <= '0';
                e_on <= '0';
                e_wq <= '0';
                e_tp <= '0';
                e_t0 <= '0';
                e_t1 <= '0';
                e_pb <= '0';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Stars: one for each square of 48 units, if its random number says so.  t11 t_x    t12 the way to it    t14 t_f
    -- Newsprint: rows of dots at 45 degrees, 9 units apart: the sum and the difference of x and y, each repeating.  t11 u_a    t14 k_nw
    ---------------------------------------------------------------------------
    p_str : process(clk)
        variable v_n : unsigned(6 downto 0);
        variable v_s : unsigned(4 downto 0);
        variable v_y : unsigned(6 downto 0);
        type t_rnd is array (0 to 255) of std_logic;
        variable v_c : t_rnd;
    begin
        if rising_edge(clk) then
            t_a  <= resize(t_c, 8) + (k_fy(17) & k_fy(18) & k_fy(19) & k_fy(20) & k_fy(21) & "000");
            v_y  := k_fy(16 downto 10);
            t_y  <= v_y - v_y(6 downto 2);
            v_n  := t_x + resize(s_vstep, 7);
            t_x  <= v_n;
            if s_av(10) = '0' then
                t_x <= (others => '0');
                t_w <= t_wn;
                t_c <= "000" & s_vc(1) & '0' & s_vc(1);                                 -- (standard definition starts at the sixth)
            elsif s_av(11) = '0' then
                t_x <= (others => '0');
                t_w <= t_wn;
                t_c <= t_c + 1;
            elsif v_n = 96 then
                t_x <= (others => '0');
                t_w <= t_wn;
                t_c <= t_c + 1;
            end if;
            t_dx <= f_s(t_x) - signed(resize(shift_left(resize(unsigned(t_w(3 downto 0)), 6), 2), 8));
            t_dy <= f_s(t_y) - signed(resize(unsigned(t_w(9 downto 4)), 8));
            t_ax <= unsigned(t_dx(3 downto 0) xor (3 downto 0 => t_dx(7)));
            t_ay <= unsigned(t_dy(3 downto 0) xor (3 downto 0 => t_dy(7)));
            t_far <= '0';
            if t_dx(6 downto 4) /= (2 downto 0 => t_dx(7)) or t_dy(6 downto 4) /= (2 downto 0 => t_dy(7)) then
                t_far <= '1';
            end if;
            t_s  <= (to_unsigned(2, 3) + unsigned(t_w(11 downto 10))) & "00";
            v_s  := resize(t_ax, 5) + t_ay;
            t_f  <= '0';
            if v_s < t_s(4 downto 1) and t_far = '0' and t_w(12) = '1' then
                t_f <= '1';
            end if;

            u_b <= k_fy(14 downto 7) - k_fy(18 downto 11);
            if s_av(10) = '0' then
                u_a <= (others => '0');
            else
                case s_vc is                                                            -- 20 a unit
                    when "00"   => u_a <= u_a + 20;
                    when "01"   => u_a <= u_a + 30;
                    when others => u_a <= u_a + 40;
                end case;
            end if;
            u_u <= u_a + u_b;
            u_v <= u_a - u_b;
            u_du <= u_u(6 downto 3) xor (3 downto 0 => not u_u(7));
            u_dv <= u_v(6 downto 3) xor (3 downto 0 => not u_v(7));
            for i in 0 to 255 loop
                v_c(i) := '0';
                if (2 * (i / 16) + 1) * (2 * (i / 16) + 1) + (2 * (i mod 16) + 1) * (2 * (i mod 16) + 1) < 4 * 92 then
                    v_c(i) := '1';
                end if;
            end loop;
            k_nw <= v_c(to_integer(u_du & u_dv));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Rays: the direction from the middle of the picture by CORDIC, 16,384 steps a turn; a wedge is 256 of them. The first five decisions are
    -- added up in a table; the later angles are halves of each other, so those decisions are the number itself (x 4 / pi, for the round number of wedges).
    -- z_x, z_y t6 .. t14    z_an (the angle) t17    z_r = how wide the wedge's ray is at this distance, t14 .. t18    k_ry t19
    ---------------------------------------------------------------------------
    p_ray : process(clk)
        type t_at is array (0 to 63) of unsigned(12 downto 0);
        type t_a5 is array (0 to 4) of integer;
        type t_lw is array (0 to 31) of signed(7 downto 0);
        type t_w6 is array (0 to 63) of unsigned(4 downto 0);
        type t_p6 is array (0 to 63) of integer;
        constant at : t_a5 := (2048, 1209, 639, 324, 163);
        -- the numbers 0 .. 63 in disorder
        constant pm : t_p6 := (37, 12, 58, 3, 45, 22, 61, 17, 30, 51, 8, 41, 26, 0, 55, 34, 14, 47, 20, 63, 5, 39, 28, 53, 10, 32, 60, 18, 43, 1, 49, 24,
                               57, 7, 35, 15, 50, 29, 62, 11, 40, 21, 4, 54, 33, 13, 46, 27, 59, 2, 38, 19, 52, 9, 31, 44, 16, 56, 25, 6, 48, 36, 23, 42);
        variable v_t : t_at;
        variable v_l : t_lw;
        variable v_a : t_w6;
        variable v_g : std_logic_vector(63 downto 0);
        variable v_s, v_i : integer;
        variable v_y : signed(9 downto 0);
        variable v_z : signed(7 downto 0);
        variable v_w : signed(5 downto 0);
        variable v_x : signed(12 downto 0);
        variable v_o : signed(6 downto 0);
        variable v_q : unsigned(6 downto 0);
        variable v_r : unsigned(5 downto 0);
        variable v_n : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            -- the line, in 1/8 units from the middle
            z_yh <= resize(k_fy(21 downto 11), 12) + k_fy(21 downto 12);
            v_x  := signed(resize(z_yh, 13)) - 1080;
            z_dy <= v_x(11 downto 0) & "10";
            -- t5, t6
            if s_vc(1) = '1' then
                v_x := signed(std_logic_vector'('0' & std_logic_vector(o_vx(11 downto 0)))) - 1440;
            else
                v_x := signed(std_logic_vector'('0' & std_logic_vector(o_vx(11 downto 0)))) - 1920;
            end if;
            z_xd <= v_x(11 downto 0) & "10";
            z_x0 <= signed(std_logic_vector'('0' & (std_logic_vector(z_xd) xor (13 downto 0 => z_xd(13)))));
            z_y0 <= resize(z_dy, 15);
            z_ng <= z_ng(8 downto 0) & z_xd(13);
            -- t7 .. t11: one a clock
            z_x1 <= f_rot(z_x0, z_y0, 0, z_y0(14));   z_y1 <= f_rot(z_y0, z_x0, 0, not z_y0(14));
            z_x2 <= f_rot(z_x1, z_y1, 1, z_y1(14));   z_y2 <= resize(f_rot(z_y1, z_x1, 1, not z_y1(14)), 14);
            z_x3 <= f_rot(z_x2, z_y2, 2, z_y2(13));   z_y3 <= resize(f_rot(z_y2, z_x2, 2, not z_y2(13)), 13);
            z_x4 <= f_rot(z_x3, z_y3, 3, z_y3(12));   z_y4 <= resize(f_rot(z_y3, z_x3, 3, not z_y3(12)), 12);
            z_x5 <= f_rot(z_x4, z_y4, 4, z_y4(11));   z_y5 <= f_rot(z_y4, z_x4, 4, not z_y4(11));
            -- t12, then two a clock
            z_y6 <= resize(f_rot(z_y5, z_x5, 5, not z_y5(11)), 11);
            z_x6 <= z_x5;
            v_y  := resize(f_rot(z_y6, z_x6, 6, not z_y6(10)), 10);
            z_y8 <= resize(f_rot(v_y, z_x6, 7, not v_y(9)), 9);
            z_x7 <= z_x6(14 downto 4);
            v_z  := resize(f_rot(z_y8, z_x7(10 downto 3), 1, not z_y8(8)), 8);
            z_ya <= resize(f_rot(v_z, z_x7(10 downto 3), 2, not v_z(7)), 7);
            z_xa <= z_x7(10 downto 5);
            v_w  := resize(f_rot(z_ya, z_xa, 1, not z_ya(6)), 6);
            -- the decisions, together at t15
            z_d0 <= z_d0(7 downto 0) & not z_y0(14);
            z_d1 <= z_d1(6 downto 0) & not z_y1(14);
            z_d2 <= z_d2(5 downto 0) & not z_y2(13);
            z_d3 <= z_d3(4 downto 0) & not z_y3(12);
            z_d4 <= z_d4(3 downto 0) & not z_y4(11);
            z_d5 <= z_d5(2 downto 0) & not z_y5(11);
            z_d6 <= z_d6(1 downto 0) & not z_y6(10);
            z_d7 <= z_d7(1 downto 0) & not v_y(9);
            z_d8 <= z_d8(0) & not z_y8(8);
            z_d9 <= z_d9(0) & not v_z(7);
            z_da <= not z_ya(6);
            z_db <= not v_w(5);
            -- t16, t17; to the left of the middle: half a turn less that
            for i in 0 to 63 loop
                v_s := 0;
                for k in 0 to 4 loop
                    if (i / (2 ** k)) mod 2 = 1 then v_s := v_s + at(k); else v_s := v_s - at(k); end if;
                end loop;
                if i > 31 then v_s := -v_s + 8192; end if;
                v_t(i) := to_unsigned(((v_s + 16384 + 1) / 2) mod 8192, 13);
            end loop;
            for i in 0 to 31 loop                                                       -- x .2732
                v_i := i;
                if i > 15 then v_i := i - 32; end if;
                v_l(i) := to_signed(((v_i * 4 + 2) * 2732 + 505000) / 10000 - 50, 8);
            end loop;
            z_a5 <= v_t(to_integer(unsigned(std_logic_vector'(z_ng(9) & z_d4(4) & z_d3(5) & z_d2(6) & z_d1(7) & z_d0(8)))));
            v_o  := signed(std_logic_vector'((not z_d5(3) & z_d6(2) & z_d7(2) & z_d8(1) & z_d9(1) & z_da & z_db) xor (6 downto 0 => z_ng(9))));
            v_q  := resize(unsigned(v_o(5 downto 0)), 7) + unsigned(v_l(to_integer(unsigned(v_o(6 downto 2))))(5 downto 0));
            z_lo <= v_o(6) & signed(v_q);                                              -- (both have the same sign)
            z_an <= (z_a5 + unsigned(resize(z_lo, 13))) & '0';

            -- half the ray's width, in halves of 1/128 of the wedge: nothing within 300 units, .33 at the corners
            v_r := unsigned(z_x7(9 downto 4)) - 15;
            if z_x7(9 downto 8) = "00" and z_x7(7 downto 4) /= "1111" then
                v_r := (others => '0');
            end if;
            z_r(14) <= v_r;
            z_r(15 to 18) <= z_r(14 to 17);
            -- t18: is there one in this wedge, and from where on: all drawn anew, 12 times a second
            for i in 0 to 63 loop
                v_g(i) := '0';
                if pm(i) < 26 then v_g(i) := '1'; end if;
                v_a(i) := to_unsigned(1 + (pm((i * 5 + 11) mod 64) * 26) / 64, 5);
            end loop;
            v_n  := z_an(13 downto 8) + s_ry;
            y_ok <= v_g(to_integer(v_n));
            y_h  <= std_logic_vector(v_a(to_integer(v_n)));
            y_fd <= z_an(6 downto 0) xor (6 downto 0 => not z_an(7));
            -- t19
            k_ry <= k_ry(19) & '0';
            if y_ok = '1' and s_sw(1) = '1' and y_fd(6 downto 1) < z_r(18) and z_r(18) >= unsigned(y_h) then
                k_ry(19) <= '1';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- One over the other: the colour, the stars in the darkest, the dots (t15), black ink, light ink (t17), the rays (t21).
    ---------------------------------------------------------------------------
    p_mix : process(clk)
        variable v_c : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            if d_c4 = '1' then
                k_c(15) <= "100";
            elsif d_c3 = '1' then
                k_c(15) <= "011";
            elsif d_c2 = '1' then
                k_c(15) <= "010";
            elsif d_c1 = '1' then
                k_c(15) <= "001";
            elsif t_f = '1' then
                k_c(15) <= "111";
            else
                k_c(15) <= "000";
            end if;
            if k_d14 = '1' then
                k_c(15) <= "10" & not s_sw(3);                                          -- S10: black or the lightest
            end if;
            k_c(16 to 20) <= k_c(15 to 19);
            if i_kb = '1' or i_ob = '1' then
                k_c(17) <= "101";
            elsif i_kh = '1' or i_oh = '1' then
                k_c(17) <= "110";
            end if;
            k_n <= k_n(19 downto 15) & (k_nw and d_c1 and s_sw(2));

            -- t21 .. t24
            s_coa <= unsigned(std_logic_vector'('0' & std_logic_vector(s_set) & k_n(20) & k_c(20)));
            if k_ry(20) = '1' then
                s_coa(2 downto 0) <= "100";
            end if;
            s_coq <= r_co(to_integer(s_coa));
            s_cor <= s_coq;
            v_c   := resize(unsigned(s_cor(15 downto 10)), 10);
            s_ey  <= shift_left(v_c, 3) + shift_left(v_c, 2);
            s_eu  <= signed(std_logic_vector'(s_cor(9 downto 5) & "00000"));
            s_ev  <= signed(std_logic_vector'(s_cor(4 downto 0) & "00000"));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: [1 2 1] / 4 (beyond the line's ends its last pixel again), blanking gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_s : unsigned(11 downto 0);
        variable v_c : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- C_E + 1
            if s_av(C_E) = '1' then
                s_oy0 <= s_ey;
                s_ou0 <= s_eu;
                s_ov0 <= s_ev;
            end if;
            -- C_E + 3
            s_oy1 <= s_oy0;
            s_oy2 <= s_oy1;
            v_s   := resize(s_oy0, 12) + resize(s_oy1 & '0', 12) + resize(s_oy2, 12) + 2;
            s_oyf <= v_s(11 downto 2);
            s_ou1 <= s_ou0;
            s_ou2 <= s_ou1;
            v_c   := resize(s_ou0, 12) + resize(s_ou1 & '0', 12) + resize(s_ou2, 12) + 2;
            s_ouf <= v_c(11 downto 2);
            s_ov1 <= s_ov0;
            s_ov2 <= s_ov1;
            v_c   := resize(s_ov0, 12) + resize(s_ov1 & '0', 12) + resize(s_ov2, 12) + 2;
            s_ovf <= v_c(11 downto 2);
            if s_av(C_E + 2) = '0' then
                s_oy2 <= s_oy0;
                s_ou2 <= s_ou0;
                s_ov2 <= s_ov0;
            end if;

            -- C_E + 4 (inside the program U is Cb and V is Cr; the hardware has them the other way round)
            if s_av(C_E + 3) = '1' then
                s_out.y <= std_logic_vector(s_oyf + 64);
                s_out.u <= (not s_ovf(9)) & std_logic_vector(s_ovf(8 downto 0));
                s_out.v <= (not s_ouf(9)) & std_logic_vector(s_ouf(8 downto 0));
            else
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            end if;
            s_out.avid    <= s_av(C_E + 3);
            s_out.field_n <= s_fn;
            s_out.vsync_n <= s_vs(C_E + 3);
            s_out.hsync_n <= s_hs(C_E + 3);
        end if;
    end process;

    data_out <= s_out;

end architecture;
