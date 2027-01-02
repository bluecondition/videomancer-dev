-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Wet Show
-- Author:              czartroniks
-- Overview:            A sixties oil-and-dye light show: two coloured oils between glass dishes on an overhead projector. One takes the light
--                      parts of the picture, the other the dark ones; slow currents carry both about. Where they lie over each other a third
--                      colour shows, every edge has a dark rim and a light line inside it, and the live picture lies faintly underneath.
--
-- How it works:
--   Each dye is a smooth field worked out once for every 16 x 16 pixels (12 x 12 at 720p, 8 x 8 at SD): start at the cell, let the currents
--   push the place about twice, look there at a small smooth map of the live picture, add a little noise. The dye lies where the field is
--   above 0. A field is read back with a smooth curve through the cells, together with its slope in both directions; value / slope is the
--   distance to the dye's edge in pixels, so rims and lines have the same width everywhere.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch (U / V swapped here: inside, U is Cb and V is Cr), source, field start s_fld, counters
--   p_osc     the built-in picture for S11 = Osc, and the scene the camera fades to (K6)
--   p_rlv     two rings in block RAM: avid and syncs; the picture, read again a little to the side
--   p_cell    the cell clock of the map
--   p_cap     the map's cells: 80 x 45, 8 x 8 samples each
--   p_pas     two passes a row of cells: smooth down and across, automatic levels
--   p_srv     counts the cells beyond a line, for the levels
--   p_cpu     a tiny processor: everything that happens once a field, and the table of colours, over and over. Its program is in this file,
--             in the lines that start with "--|"; the table below them is made from those lines
--   p_row     which row of the fields is worked out next, and which three are read
--   p_fe      the field engine: a list of 72 steps a cell (two dyes) around one multiplier, one look a clock into the tile of currents
--             and the map
--   p_rd      three rows of the fields blended for this line, a column at a time
--   p_wk      along the line: value, slope across and slope down of both dyes by running sums (dye 1 on odd, dye 2 on even pixels)
--   p_dst     value / slope = the distance to the edge, in quarters of a pixel of a 1080-line picture
--   p_dv      the oil's push at 16 x 16 places, taken from the field engine, for the bubbles
--   p_bub     bubbles: one a cell in two sizes, d x d - r x r by running sums; the oil's push moves them, walls and time shrink them
--   p_col     rim, lamp and picture as one factor (added as logarithms), the colour from the table, one soft shoulder
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture wetshow of program_top is
    -- K5 has names: at program load the firmware writes the start name as its number (0 .. 3); a turned knob or a preset
    -- writes a 0 .. 1023 position. s_lbl5 = the position, or the middle of the named one's zone until a position has come.
    signal s_lbl5  : std_logic_vector(9 downto 0) := (others => '0');
    signal s_live5_n : std_logic := '0';

    constant C_V   : natural := 57;            -- the stage of the fields' values (p_wk)
    constant C_E   : natural := 76;            -- the last stage of p_col
    constant C_LAT : natural := C_E + 4;       -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)
    constant C_P   : natural := C_E + 3;       -- (the ring's output, p_syn)
    constant C_PB  : natural := 8;             -- bits of the map
    constant C_SM  : natural := 41;            -- the step of the map's smoothing, x 64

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

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_map  is array (0 to 4095) of std_logic_vector(C_PB - 1 downto 0);
    type t_tile is array (0 to 2047) of std_logic_vector(5 downto 0);
    type t_fld  is array (0 to 1023) of std_logic_vector(11 downto 0);
    type t_rim  is array (0 to 511)  of std_logic_vector(7 downto 0);
    constant C_PMN : natural := 1024;                                                    -- the processor's memory
    type t_pm   is array (0 to C_PMN - 1) of std_logic_vector(15 downto 0);

    -- the currents: 32 x 32 points of two numbers (first all of "across", then all of "down"), four octaves of smooth noise that wrap
    function f_tile return t_tile is
        type t_pts is array (0 to 1023) of real;
        variable l, s : t_pts;
        variable r    : t_tile;
        variable g    : natural := 4711;
        variable c, p, i0, i1, j0, j1 : natural;
        variable fx, fy, w, v : real;
    begin
        for k in 0 to 1 loop
            for i in 0 to 1023 loop
                s(i) := 0.5;
            end loop;
            w := 1.4 * 8.0 / 15.0;                                                       -- (x 1.4: the six bits' whole range is used)
            c := 8;                                                                      -- points a hill
            for o in 0 to 3 loop
                p := 32 / c;
                for i in 0 to p * p - 1 loop
                    g    := (g * 1221 + 10007) mod 65536;
                    l(i) := real(g / 64) / 1023.0 - 0.5;
                end loop;
                for y in 0 to 31 loop
                    for x in 0 to 31 loop
                        i0 := x / c;  i1 := (i0 + 1) mod p;  fx := real(x mod c) / real(c);  fx := fx * fx * (3.0 - 2.0 * fx);
                        j0 := y / c;  j1 := (j0 + 1) mod p;  fy := real(y mod c) / real(c);  fy := fy * fy * (3.0 - 2.0 * fy);
                        s(y * 32 + x) := s(y * 32 + x) + w * ((l(j0 * p + i0) * (1.0 - fx) + l(j0 * p + i1) * fx) * (1.0 - fy)
                                                            + (l(j1 * p + i0) * (1.0 - fx) + l(j1 * p + i1) * fx) * fy);
                    end loop;
                end loop;
                w := w / 2.0;
                c := c / 2;
            end loop;
            for i in 0 to 1023 loop
                v := realmax(0.0, realmin(63.0, 63.0 * s(i)));
                r(k * 1024 + i) := std_logic_vector(to_unsigned(integer(round(v)), 6));
            end loop;
        end loop;
        return r;
    end function;

    -- the edges: S8, a bubble's ring (else a dye's edge), inside, distance in quarters of a pixel -> six bits of factor (20 - 16 log2) and two of white
    function f_rim return t_rim is
        variable r : t_rim;
        variable d, f, w : real;
        variable n : integer;
    begin
        for i in 0 to 511 loop
            d := real(i mod 64) / 4.0;
            w := 0.0;
            if (i / 128) mod 2 = 1 then
                f := 1.0 - 0.85 * exp(-(d / 2.6) ** 2);
            elsif i < 256 then
                f := 1.0 - 0.80 * exp(-(d / 3.2) ** 2);
                if (i / 64) mod 2 = 1 then
                    w := exp(-((d - 9.0) / 3.5) ** 2);
                    f := f * (1.0 + 0.28 * w);
                    w := 3.0 * w;
                end if;
            else                                                                         -- bright: a light line, dark on both sides of it
                f := (1.0 - 0.72 * exp(-((d - 6.0) / 3.0) ** 2)) * (1.0 + 1.35 * exp(-(d / 2.2) ** 2));
                w := 3.0 * exp(-(d / 1.6) ** 2);
            end if;
            n := integer(round(20.0 - 16.0 * log2(f)));
            if n > 63 then n := 63; elsif n < 0 then n := 0; end if;
            r(i) := std_logic_vector(to_unsigned(n, 6)) & std_logic_vector(to_unsigned(integer(round(w)), 2));
        end loop;
        return r;
    end function;

    -- the shoulder: 32 a factor of two, 191 = 1 -> the light and the colour of what the table of colours holds, 130 and 115 = as they are
    function f_tone return t_r16 is
        variable r : t_r16;
        variable x, y, c : real;
    begin
        for i in 0 to 255 loop
            x := 2.0 ** (real(i - 191) / 32.0);
            y := (1.0 - exp(-1.3 * x)) / (1.0 - exp(-1.3));
            c := y;
            if x > 1.0 then
                c := 1.0 + 0.25 * log2(x) - 0.30 * log2(x) * log2(x);
            end if;
            r(i) := std_logic_vector(to_unsigned(integer(round(130.0 * y)), 8)) & std_logic_vector(to_unsigned(integer(round(115.0 * realmax(c, 0.0))), 8));
        end loop;
        return r;
    end function;

    -- the field engine's numbers that only the timing decides, eight words a timing from 128 on: 0; the map's place at the walk's start, across and down
    -- (cells, 7.6; it lies a little low after the smoothing); the two thresholds; the steps of the walk over the map, across and down (7.10)
    function f_par return t_r16 is
        type t_n is array (0 to 7) of integer;
        constant c_h : t_n := (16, 18, 15, 18, 16, 18, 30, 36);                          -- lines of a cell in 1080-line pixels
        variable r : t_r16 := (others => (others => '0'));
        variable x, y : real;
    begin
        for i in 0 to 7 loop
            if i mod 4 >= 2 then x := 1024.0 * 16.0 / 18.0; elsif i mod 4 = 1 then x := 768.0; else x := 1024.0 * 16.0 / 24.0; end if;
            y := 1024.0 * real(c_h(i)) / 24.0;
            r(128 + 16 * i + 1) := std_logic_vector(to_signed(integer(round(-1.5 * x / 16.0 - 32.0)), 16));
            r(128 + 16 * i + 2) := std_logic_vector(to_signed(integer(round(-1.5 * y / 16.0 - 32.0 + 69.0)), 16));
            r(128 + 16 * i + 3) := std_logic_vector(to_signed(-942, 16));
            r(128 + 16 * i + 4) := std_logic_vector(to_signed(1025, 16));
            r(128 + 16 * i + 5) := std_logic_vector(to_signed(integer(round(x)), 16));
            r(128 + 16 * i + 6) := std_logic_vector(to_signed(integer(round(y)), 16));
        end loop;
        return r;
    end function;

    signal r_lv  : t_r16  := (others => (others => '0'));   -- avid and syncs
    signal r_pi  : t_r16  := (others => (others => '0'));   -- the picture: light 8 bits, colour 7 bits (Cb and Cr by turns), odd pixel
    signal r_ca  : t_r16  := (others => (others => '0'));   -- a cell row's running sums; the two states of the steps down (f_th)
    signal r_cb  : t_r16  := (others => (others => '0'));   -- the row of cells between the passes
    signal r_mp  : t_map  := (others => (others => '0'));   -- the map (f_ma)
    signal r_tl  : t_tile := f_tile;                        -- the currents
    signal r_fd  : t_fld  := (others => (others => '0'));   -- four rows of both fields: row, dye, column
    signal r_pr  : t_r16  := f_par;                         -- the field engine's numbers: two sets of 16 (one in use, one being written), the timings' own
    signal r_pl  : t_r16  := (others => (others => '0'));   -- the colours: light 6, Cb 5, Cr 5 bits
    signal r_rm  : t_rim  := f_rim;
    signal r_tn  : t_r16  := f_tone;
    signal r_dv  : t_r16  := (others => (others => '0'));   -- the oil's push at 16 x 16 places: down, across (half pixels of a 1080-line picture)

    ---------------------------------------------------------------------------
    -- The field engine's steps, one a clock, 72 for the two values of a cell; 120 .. 127 come once before every row. (.wetshow_work/tools/ucode.py)
    -- What the multiplier does (4 bits), what is done with a finished number (4), which number of r_pr is on hand (5), a look starts (1), at the
    -- currents across 0, down 1, or at the map 2
    ---------------------------------------------------------------------------
    signal r_uc : t_r16 := (
        -- [[[ steps
          0 => x"0218",
          1 => x"0000",
          2 => x"0000",
          3 => x"1940",  -- step across
          4 => x"0004",  -- B: look 2, across
          5 => x"0000",
          6 => x"0500",
          7 => x"1000",
          8 => x"0000",
          9 => x"D068",  -- A: map + noise
         10 => x"0005",  -- B: look 2, down
         11 => x"2000",  -- A: place across
         12 => x"4898",  -- A: place down; A: done
         13 => x"1000",
         14 => x"0100",
         15 => x"0208",
         16 => x"0500",
         17 => x"0004",  -- A: look 1, across
         18 => x"B058",  -- B: both pushes, map place
         19 => x"1000",
         20 => x"9050",  -- B: both pushes, noise place
         21 => x"038D",  -- A: look 1, down
         22 => x"0500",
         23 => x"0130",
         24 => x"A050",
         25 => x"0B00",  -- copy for B
         26 => x"1000",
         27 => x"0238",
         28 => x"C060",
         29 => x"5650",  -- A: push across
         30 => x"1004",  -- B: look 3, noise
         31 => x"0490",
         32 => x"0100",
         33 => x"7750",  -- A: push down
         34 => x"0006",  -- B: look at the map
         35 => x"0000",
         36 => x"0208",
         37 => x"0AA8",  -- step across, map
         38 => x"0004",  -- A: look 2, across
         39 => x"1000",
         40 => x"0000",
         41 => x"0000",
         42 => x"0500",
         43 => x"1000",
         44 => x"0000",
         45 => x"E070",  -- B: map + noise
         46 => x"3005",  -- A: look 2, down; B: place across
         47 => x"1000",
         48 => x"48A0",  -- B: place down; B: done
         49 => x"0110",
         50 => x"0500",
         51 => x"0218",
         52 => x"0000",
         53 => x"0004",  -- B: look 1, across
         54 => x"B058",  -- A: both pushes, map place
         55 => x"1000",
         56 => x"0000",
         57 => x"038D",  -- B: look 1, down
         58 => x"8550",  -- A: both pushes, noise place
         59 => x"0000",
         60 => x"A050",
         61 => x"0120",
         62 => x"1000",
         63 => x"0228",
         64 => x"C060",
         65 => x"6650",  -- B: push across
         66 => x"1004",  -- A: look 3, noise
         67 => x"0490",
         68 => x"0110",
         69 => x"7750",  -- B: push down
         70 => x"0006",  -- A: look at the map
         71 => x"0000",
        120 => x"0000",
        121 => x"0000",
        122 => x"0C48",  -- next row
        123 => x"0000",
        124 => x"0000",
        125 => x"0DB0",  -- next row, map
        126 => x"0000",
        127 => x"0000",
        others => x"0000"
        -- ]]] steps
    );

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
    --| .in  s7 6                 ; the switches: below 0 = on
    --| .in  n 8                  ; cells counted beyond the line, 0 .. 512
    --| .in  bl 9                 ; below 0 = blanking
    --| .in  cls 10               ; 0 = 1080 lines, 1 = 720, 2 = 576, 3 = 480
    --| .in  ft 11                ; 16384 = 50 / 60 fields a second, 32768 = 24 .. 30
    --| .in  s10 12
    --| .in  hc 13                ; 256 x the height of a cell of the fields in 1080-line pixels, and its width
    --| .in  wc 14
    --| .out x 8 4
    --| .out thr 8 3
    --| .out low 8 2
    --| .out g 8 1
    --| .out ta 8 0
    --| .out td 7 4
    --| .out pf 7 3
    --| .out by 7 2
    --| .out g1 7 1
    --| .out go 7 0
    --| .out gc 6 4
    --| .out nb 6 3
    --| .out sh 6 2
    --| .out cam 6 1
    --| .out py 6 0
    --| .out pu 5 4
    --|
    --| ; the knobs glide. e = K1 K2 K3 K4, e5 = K5 K6 - P12, 32 a count
    --| start:  ld   three
    --| gl:     st   xv
    --|         st   >x
    --|         ld   <k1[x]
    --|         sub  e[x]
    --|         shr  3
    --|         add  e[x]
    --|         st   e[x]
    --|         ld   <k5[x]
    --|         sub  e5[x]
    --|         shr  3
    --|         add  e5[x]
    --|         st   e5[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   gl
    --|
    --| ; time: the currents drift, the bubbles' lives pass
    --|         ld   e+3
    --|         mul  c88
    --|         add  c4
    --|         st   t
    --|         ld   <ft
    --|         mul  t
    --|         st   sp
    --|         add  by
    --|         st   by
    --|         st   >by
    --|         ld   dr
    --|         add  sp
    --|         st   dr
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
    --|         st   >low
    --|         ld   t
    --|         shr  4
    --|         st   r
    --|         ld   t
    --|         sub  r
    --|         st   r
    --| ; y = 2^27 / r: one step of Newton's a field, y (2 - r y)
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
    --|         ld   e5+1                ; camera strength in 64 steps
    --|         add  c256
    --|         st   >cam
    --|
    --| ; heat: pe = P (1 - 0.2 P P): even at first, held back at the top, where it is four fifths
    --|         ld   e5+3
    --|         mul  e5+3
    --|         mul  e5+3
    --|         mul  c26214
    --|         st   t
    --|         ld   e5+3
    --|         sub  t
    --|         sub  t
    --|         st   pe
    --|         st   >sh
    --| ; how many bubbles: K1 has to move 4 counts
    --|         ld   e
    --|         sub  hb
    --|         jp   hb1
    --|         add  c128
    --|         jp   hb2
    --|         jmp  hb3
    --| hb1:    sub  c128
    --|         jn   hb2
    --| hb3:    ld   e
    --|         st   hb
    --| hb2:    ld   hb
    --|         mul  c32                 ; 0 .. 15 of 16 (a bubble is small or away for part of its time)
    --|         st   >nb
    --| ; which dyes: K5 has to be 8 counts inside a new quarter (kz = the middle of the one in use)
    --|         ld   <k5
    --|         sub  kz
    --|         jp   kz1
    --|         add  c4352
    --|         jp   kz2
    --|         jmp  kz3
    --| kz1:    sub  c4352
    --|         jn   kz2
    --| kz3:    ld   <k5
    --|         shr  13
    --|         st   >x
    --|         ld   kq[x]
    --|         st   kz
    --| kz2:                                ; (nothing: the next one)
    --| ; the size of the currents: kk = points a pixel x 2^20 = 26214 - 27484 K2 + 9336 K2 K2
    --|         ld   e+1
    --|         mul  c18672
    --|         sub  c27484
    --|         st   t
    --|         ld   e+1
    --|         mul  t
    --|         st   t
    --|         add  t
    --|         add  c26214
    --|         st   kk
    --| ; the engine's numbers: steps of the walk, then the places at its start (the middle of the screen stays where it is)
    --|         ld   <cls
    --|         st   >x
    --|         ld   c264
    --|         st   >ta
    --|         ld   <wc
    --|         mul  kk
    --|         st   >td
    --|         mul  c6144
    --|         st   t
    --|         ld   kk
    --|         mul  xm[x]
    --|         add  t
    --|         st   tt
    --|         ld   <hc
    --|         mul  kk
    --|         st   >td
    --|         mul  c6144
    --|         st   t
    --|         ld   kk
    --|         mul  c8640
    --|         add  t
    --|         st   tt+1
    --|         ld   dr
    --|         shr  3
    --|         st   dq
    --|         ld   three
    --| pl:     st   xv
    --|         st   >x
    --|         add  c256
    --|         st   >ta
    --|         ld   sd[x]
    --|         sub  tt[b]
    --|         st   t
    --|         add  dq
    --|         st   >td
    --|         ld   xv
    --|         add  c260
    --|         st   >ta
    --|         ld   t
    --|         add  c1234
    --|         st   >td
    --|         ld   xv
    --|         sub  one
    --|         jp   pl
    --| ; pushes and the amount of noise
    --|         ld   <cls
    --|         st   >x
    --|         ld   c266
    --|         st   >ta
    --|         ld   pe
    --|         mul  c29568
    --|         add  c1056
    --|         st   q
    --|         mul  kk
    --|         mul  c2926
    --|         st   >td
    --|         ld   q
    --|         mul  pm[x]
    --|         st   >td
    --|         ld   q
    --|         mul  pm
    --|         st   >td
    --|         ld   pe
    --|         mul  c325
    --|         add  c29
    --|         st   >td
    --|         ld   pe
    --|         mul  c361
    --|         add  c32
    --|         st   >td
    --|         st   >pf
    --| ; the picture underneath
    --|         ld   zero
    --|         st   g
    --|         ld   <s7
    --|         jn   clr
    --|         ld   e+2                 ; 150 + 1213 K3
    --|         mul  c2426
    --|         add  c150
    --|         st   g
    --| clr:    ld   g
    --|         st   >g1
    --|         mul  c9503
    --|         st   t
    --|         ld   c1003
    --|         sub  t
    --|         st   >go
    --|         ld   g                   ; its colour: no more from 70 % on
    --|         sub  c1020
    --|         jn   gc1
    --|         ld   zero
    --| gc1:    add  c1020
    --|         mul  e5+1
    --|         st   >gc
    --|
    --|         jmp  dyes
    --|
    --| .data
    --| .align 4
    --| e:      0, 16384, 16384, 0
    --| e5:     0, 32736, 0, 0
    --| st:     512, 512, 512, 512
    --| xm:     15360, 15360, 11520, 11520
    --| pm:     487, 487, 650, 650
    --| sd:     1300, 5200, 3700, 700
    --| da:     16#F0D8#, 16#15E0#, 16#FA42#, 16#1C78#
    --| db:     16#FC82#, 16#EF06#, 16#FE48#, 16#D1B2#
    --| dd:     16#12B4#, 16#7068#, 16#8806#, 16#1116#
    --| ti:     @mul cd[x], @mul ca[x], @mul cb[x], @mul cd[x]
    --| wt:     0, 2600, 6500, 11500
    --| tfa:    1, 1, -3700, -3700
    --| tfb:    1, -3700, 1, -3700
    --| kq:     4096, 12288, 20480, 28672
    --| ca:     0, 0, 0, 0
    --| cb:     0, 0, 0, 0
    --| cd:     0, 0, 0
    --| wa:     0
    --| o:      0, 0, 0
    --| wb:     0
    --| tg:     4096, 4096
    --| us:     4096, 4096
    --| tt:     0, 0
    --| y:      5836
    --| r:      23000
    --| ph:     0
    --| xv:     0
    --| t:      0
    --| sp:     0
    --| by:     0
    --| dr:     0
    --| dq:     0
    --| pe:     0
    --| kk:     16000
    --| q:      0
    --| g:      0
    --| tw:     0
    --| es:     0
    --| wd:     0
    --| pw:     0
    --| fa:     0
    --| fb:     0
    --| bb:     0
    --| wh:     0
    --| vr:     0
    --| vq:     0
    --| vp:     0
    --| hb:     0
    --| kz:     12288
    --| c:      0
    --| yy:     0
    --| zero:   0
    --| one:    1
    --| two:    2
    --| three:  3
    --| c4:     4
    --| c8:     8
    --| c25:    25
    --| c29:    29
    --| c32:    32
    --| c34:    34
    --| c64:    64
    --| c88:    88
    --| c256:   256
    --| c260:   260
    --| c266:   266
    --| c264:   264
    --| c325:   325
    --| c361:   361
    --| c512:   512
    --| c1003:   1003
    --| c1056:  1056
    --| c1020:  1020
    --| c2426:  2426
    --| c150:   150
    --| c1234:  1234
    --| c2048:  2048
    --| c2926:  2926
    --| c3000:  3000
    --| c3236:  3236
    --| c3736:  3736
    --| c4088:  4088
    --| c4096:  4096
    --| c8192:  8192
    --| c18672: 18672
    --| c6144:  6144
    --| c8640:  8640
    --| c9798:  9798
    --| c9503:  9503
    --| c27484: 27484
    --| c3fff:  16#3FFF#
    --| c4000:  16#4000#
    --| c19235: 19235
    --| c24072: 24072
    --| cmax:   25952
    --| c26214: 26214
    --| c29568: 29568
    --| c7fff:  16#7FFF#
    --| cr:     21964
    --| cq:     -32328
    --| cp:     19983
    --| cma:    -29960
    --| br:     16343
    --| bq:     -32768
    --| bp:     22532
    --| cm1:    -1
    --| c64880: 64880
    --| c18350: 18350
    --| c22020: 22020
    --| c128:   128
    --| c4352:  4352
    --| ; a bubble's tint (the first word is changed)
    --| bub:    @mul ca[x], @add t, @add wh, @st c, @jmp sho
    --|
    --| .code
    --| ; the dyes: five bits each of red, green and blue a word (15 .. 1); the wheel (S10) goes on through the sets
    --| dyes:   ld   c8192
    --|         st   es
    --|         ld   zero
    --|         st   t
    --|         ld   <s10
    --|         jp   wh1
    --|         ld   tw
    --|         add  c34
    --|         st   tw
    --|         st   t
    --|         sub  c2048               ; (for a second after the start they come quickly here too)
    --|         jn   wh1
    --|         ld   c512
    --|         st   es
    --| wh1:    ld   t
    --|         add  kz
    --|         shr  13
    --|         st   >x
    --|         ld   da[x]
    --|         st   wa
    --|         ld   db[x]
    --|         st   wb
    --|         ld   dd[x]
    --|         st   wd
    --|         ld   zero                ; red, green, blue
    --| dy1:    st   xv
    --|         st   >x
    --|         ld   wa
    --|         mul  c7fff
    --|         sub  ca[x]
    --|         st   t
    --|         ld   es
    --|         mul  t
    --|         add  ca[x]
    --|         st   ca[x]
    --|         ld   wb
    --|         mul  c7fff
    --|         sub  cb[x]
    --|         st   t
    --|         ld   es
    --|         mul  t
    --|         add  cb[x]
    --|         st   cb[x]
    --|         ld   wd
    --|         mul  c7fff
    --|         sub  cd[x]
    --|         st   t
    --|         ld   es
    --|         mul  t
    --|         add  cd[x]
    --|         st   cd[x]
    --|         ld   c4
    --| dy2:    st   t
    --|         ld   wa
    --|         add  wa
    --|         st   wa
    --|         ld   wb
    --|         add  wb
    --|         st   wb
    --|         ld   wd
    --|         add  wd
    --|         st   wd
    --|         ld   t
    --|         sub  one
    --|         jp   dy2
    --|         ld   xv
    --|         add  one
    --|         st   t
    --|         sub  three
    --|         jn   dy3
    --|         jmp  tb
    --| dy3:    ld   t
    --|         jmp  dy1
    --|
    --| ; the table of colours, over and over. A place: 1 a a a 1 b b b = in dye 1, how deep, in dye 2, how deep; 0 0 0 0 = not in it;
    --| ; 0 t t a b w w 0 = in a bubble of tint t (1 .. 3), over dye 1, over dye 2, how much of the spot of light
    --| tb:     ld   pw
    --|         add  c256
    --|         st   pw
    --|         mul  c256
    --|         add  c512
    --|         st   >ta
    --|         ld   cr                  ; the shoulder's three numbers
    --|         st   vr
    --|         ld   cq
    --|         st   vq
    --|         ld   cp
    --|         st   vp
    --|         ld   cm1
    --|         st   bb
    --|         ld   pw                  ; - how deep x 0.114, or 1 = not in it
    --|         add  pw
    --|         mul  cma
    --|         sub  one
    --|         st   fa
    --|         ld   pw
    --|         add  pw
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         mul  cma
    --|         sub  one
    --|         st   fb
    --|         ld   t
    --|         jn   tb1
    --|         ld   one
    --|         st   fb
    --| tb1:    ld   pw
    --|         jn   tb2
    --|         ld   one
    --|         st   fa
    --|         ld   pw                  ; a bubble?
    --|         shr  13
    --|         st   >x
    --|         sub  one
    --|         jn   tb2
    --|         st   bb
    --|         ld   ti[x]
    --|         st   bub
    --|         ld   pw
    --|         shr  9
    --|         st   >x
    --|         ld   wt[x]
    --|         st   wh
    --|         ld   br
    --|         st   vr
    --|         ld   bq
    --|         st   vq
    --|         ld   bp
    --|         st   vp
    --|         ld   pw
    --|         shr  11
    --|         st   >x
    --|         ld   tfa[x]
    --|         st   fa
    --|         ld   tfb[x]
    --|         st   fb
    --| tb2:    ld   two
    --| pch:    st   xv                  ; blue, green, red
    --|         st   >x
    --|         ld   c7fff
    --|         st   c
    --|         ld   fa
    --|         jp   pc1
    --|         ld   c7fff               ; A (1 - (1 - A) x deep)
    --|         sub  ca[x]
    --|         mul  fa
    --|         add  c3fff
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         mul  ca[x]
    --|         st   c
    --| pc1:    ld   fb
    --|         jp   pc2
    --|         ld   c7fff
    --|         sub  cb[x]
    --|         mul  fb
    --|         add  c3fff
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         mul  cb[x]
    --|         st   t
    --|         add  t
    --|         mul  c
    --|         st   c
    --|         jmp  pc3
    --| pc2:    ld   fa
    --|         jn   pc3
    --|         ld   c64880              ; in neither: 0.99 of the third dye + 0.09
    --|         mul  cd[x]
    --|         add  c3000
    --|         st   c
    --| pc3:    ld   bb
    --|         jn   sho
    --|         ld   c                   ; in a bubble: (1.6 c c + 0.42 of its tint + the spot) / 1.25
    --|         mul  c18350
    --|         add  c
    --|         mul  c
    --|         st   t
    --|         add  t
    --|         st   t
    --|         ld   c22020
    --|         jmp  bub
    --| sho:    ld   c                   ; 1 - exp (-1.85 c)
    --|         mul  vr
    --|         add  vq
    --|         st   t
    --|         ld   c
    --|         mul  t
    --|         add  vp
    --|         st   t
    --|         ld   c
    --|         mul  t
    --|         st   o[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   pch
    --|         ld   o                   ; light
    --|         mul  c9798
    --|         st   yy
    --|         ld   o+1
    --|         mul  c19235
    --|         add  yy
    --|         st   yy
    --|         ld   o+2
    --|         mul  c3736
    --|         add  yy
    --|         st   yy
    --|         mul  c24072
    --|         st   >py
    --|         ld   o+2                 ; blue - light, red - light
    --|         sub  yy
    --|         sub  yy
    --|         st   t
    --|         ld   c3236
    --|         mul  t
    --|         add  c8
    --|         st   >pu
    --|         ld   o
    --|         sub  yy
    --|         sub  yy
    --|         st   t
    --|         ld   c4088
    --|         mul  t
    --|         add  c8
    --|         st   t
    --| tw1:    ld   <bl                 ; into the table only while nothing is drawn
    --|         jp   tw1
    --|         ld   t
    --|         st   >td
    --|         jmp  tb
    --
    constant c_prog : t_pm := (
        -- <<< made from the lines above
        x"0179",  -- 000 start  ld   three
        x"815D",  -- 001 gl     st   xv
        x"8310",  -- 002        st   >x
        x"0E00",  -- 003        ld   <k1[x]
        x"3D0C",  -- 004        sub  e[x]
        x"5006",  -- 005        shr  3
        x"1D0C",  -- 006        add  e[x]
        x"8D0C",  -- 007        st   e[x]
        x"0E04",  -- 008        ld   <k5[x]
        x"3D10",  -- 009        sub  e5[x]
        x"5006",  -- 010        shr  3
        x"1D10",  -- 011        add  e5[x]
        x"8D10",  -- 012        st   e5[x]
        x"015D",  -- 013        ld   xv
        x"3177",  -- 014        sub  one
        x"E001",  -- 015        jp   gl
        x"010F",  -- 016        ld   e+3
        x"4181",  -- 017        mul  c88
        x"117A",  -- 018        add  c4
        x"815E",  -- 019        st   t
        x"020B",  -- 020        ld   <ft
        x"415E",  -- 021        mul  t
        x"815F",  -- 022        st   sp
        x"1160",  -- 023        add  by
        x"8160",  -- 024        st   by
        x"8284",  -- 025        st   >by
        x"0161",  -- 026        ld   dr
        x"115F",  -- 027        add  sp
        x"8161",  -- 028        st   dr
        x"015C",  -- 029        ld   ph
        x"501C",  -- 030        shr  14
        x"8310",  -- 031        st   >x                  ; bit 0: which bound, bit 1: in
        x"0208",  -- 032        ld   <n
        x"3180",  -- 033        sub  c64                 ; 64 of the 3,440 cells counted are enough
        x"815E",  -- 034        st   t
        x"015C",  -- 035        ld   ph
        x"D02F",  -- 036        jn   lin
        x"015E",  -- 037        ld   t
        x"D040",  -- 038        jn   lno
        x"0554",  -- 039        ld   tg[b]
        x"3D14",  -- 040        sub  st[x]
        x"8554",  -- 041        st   tg[b]
        x"318F",  -- 042        sub  c2048
        x"E03A",  -- 043        jp   lyes
        x"018F",  -- 044        ld   c2048
        x"8554",  -- 045        st   tg[b]
        x"C040",  -- 046        jmp  lno
        x"015E",  -- 047 lin    ld   t
        x"1208",  -- 048        add  <n
        x"E040",  -- 049        jp   lno
        x"0154",  -- 050        ld   tg
        x"1155",  -- 051        add  tg+1
        x"1D14",  -- 052        add  st[x]
        x"31A1",  -- 053        sub  cmax                ; never closer together than 0.21
        x"E040",  -- 054        jp   lno
        x"0554",  -- 055        ld   tg[b]
        x"1D14",  -- 056        add  st[x]
        x"8554",  -- 057        st   tg[b]
        x"0D14",  -- 058 lyes   ld   st[x]
        x"3195",  -- 059        sub  c4096
        x"E042",  -- 060        jp   lnext
        x"0D14",  -- 061        ld   st[x]
        x"1D14",  -- 062        add  st[x]
        x"C041",  -- 063        jmp  lset
        x"0188",  -- 064 lno    ld   c512
        x"8D14",  -- 065 lset   st   st[x]
        x"015C",  -- 066 lnext  ld   ph                  ; the line for the next count
        x"119E",  -- 067        add  c4000
        x"815C",  -- 068        st   ph
        x"501C",  -- 069        shr  14
        x"8310",  -- 070        st   >x
        x"015C",  -- 071        ld   ph
        x"D04B",  -- 072        jn   lin2
        x"0554",  -- 073        ld   tg[b]
        x"C04D",  -- 074        jmp  lthr
        x"0554",  -- 075 lin2   ld   tg[b]
        x"1D14",  -- 076        add  st[x]
        x"8308",  -- 077 lthr   st   >thr
        x"0154",  -- 078        ld   tg
        x"3156",  -- 079        sub  us
        x"5006",  -- 080        shr  3
        x"1156",  -- 081        add  us
        x"8156",  -- 082        st   us
        x"0155",  -- 083        ld   tg+1
        x"3157",  -- 084        sub  us+1
        x"5006",  -- 085        shr  3
        x"1157",  -- 086        add  us+1
        x"8157",  -- 087        st   us+1
        x"01A4",  -- 088        ld   c7fff
        x"3156",  -- 089        sub  us
        x"3157",  -- 090        sub  us+1
        x"815E",  -- 091        st   t
        x"500A",  -- 092        shr  5
        x"1156",  -- 093        add  us
        x"8304",  -- 094        st   >low
        x"015E",  -- 095        ld   t
        x"5008",  -- 096        shr  4
        x"815B",  -- 097        st   r
        x"015E",  -- 098        ld   t
        x"315B",  -- 099        sub  r
        x"815B",  -- 100        st   r
        x"015A",  -- 101        ld   y
        x"415B",  -- 102        mul  r
        x"815E",  -- 103        st   t
        x"0195",  -- 104        ld   c4096
        x"315E",  -- 105        sub  t
        x"815E",  -- 106        st   t
        x"115E",  -- 107        add  t
        x"815E",  -- 108        st   t
        x"115E",  -- 109        add  t
        x"815E",  -- 110        st   t
        x"115E",  -- 111        add  t
        x"815E",  -- 112        st   t
        x"015A",  -- 113        ld   y
        x"415E",  -- 114        mul  t
        x"815E",  -- 115        st   t
        x"115E",  -- 116        add  t
        x"815E",  -- 117        st   t
        x"115E",  -- 118        add  t
        x"815A",  -- 119        st   y
        x"3195",  -- 120        sub  c4096
        x"E07C",  -- 121        jp   nw1
        x"0195",  -- 122        ld   c4096
        x"815A",  -- 123        st   y
        x"015A",  -- 124 nw1    ld   y
        x"8302",  -- 125        st   >g
        x"0111",  -- 126        ld   e5+1                ; camera strength in 64 steps
        x"1182",  -- 127        add  c256
        x"8242",  -- 128        st   >cam
        x"0113",  -- 129        ld   e5+3
        x"4113",  -- 130        mul  e5+3
        x"4113",  -- 131        mul  e5+3
        x"41A2",  -- 132        mul  c26214
        x"815E",  -- 133        st   t
        x"0113",  -- 134        ld   e5+3
        x"315E",  -- 135        sub  t
        x"315E",  -- 136        sub  t
        x"8163",  -- 137        st   pe
        x"8244",  -- 138        st   >sh
        x"010C",  -- 139        ld   e
        x"3172",  -- 140        sub  hb
        x"E091",  -- 141        jp   hb1
        x"11B0",  -- 142        add  c128
        x"E095",  -- 143        jp   hb2
        x"C093",  -- 144        jmp  hb3
        x"31B0",  -- 145 hb1    sub  c128
        x"D095",  -- 146        jn   hb2
        x"010C",  -- 147 hb3    ld   e
        x"8172",  -- 148        st   hb
        x"0172",  -- 149 hb2    ld   hb
        x"417E",  -- 150        mul  c32                 ; 0 .. 15 of 16 (a bubble is small or away for part of its time)
        x"8248",  -- 151        st   >nb
        x"0204",  -- 152        ld   <k5
        x"3173",  -- 153        sub  kz
        x"E09E",  -- 154        jp   kz1
        x"11B1",  -- 155        add  c4352
        x"E0A5",  -- 156        jp   kz2
        x"C0A0",  -- 157        jmp  kz3
        x"31B1",  -- 158 kz1    sub  c4352
        x"D0A5",  -- 159        jn   kz2
        x"0204",  -- 160 kz3    ld   <k5
        x"501A",  -- 161        shr  13
        x"8310",  -- 162        st   >x
        x"0D40",  -- 163        ld   kq[x]
        x"8173",  -- 164        st   kz
        x"010D",  -- 165 kz2    ld   e+1
        x"4197",  -- 166        mul  c18672
        x"319C",  -- 167        sub  c27484
        x"815E",  -- 168        st   t
        x"010D",  -- 169        ld   e+1
        x"415E",  -- 170        mul  t
        x"815E",  -- 171        st   t
        x"115E",  -- 172        add  t
        x"11A2",  -- 173        add  c26214
        x"8164",  -- 174        st   kk
        x"020A",  -- 175        ld   <cls
        x"8310",  -- 176        st   >x
        x"0185",  -- 177        ld   c264
        x"8301",  -- 178        st   >ta
        x"020E",  -- 179        ld   <wc
        x"4164",  -- 180        mul  kk
        x"8290",  -- 181        st   >td
        x"4198",  -- 182        mul  c6144
        x"815E",  -- 183        st   t
        x"0164",  -- 184        ld   kk
        x"4D18",  -- 185        mul  xm[x]
        x"115E",  -- 186        add  t
        x"8158",  -- 187        st   tt
        x"020D",  -- 188        ld   <hc
        x"4164",  -- 189        mul  kk
        x"8290",  -- 190        st   >td
        x"4198",  -- 191        mul  c6144
        x"815E",  -- 192        st   t
        x"0164",  -- 193        ld   kk
        x"4199",  -- 194        mul  c8640
        x"115E",  -- 195        add  t
        x"8159",  -- 196        st   tt+1
        x"0161",  -- 197        ld   dr
        x"5006",  -- 198        shr  3
        x"8162",  -- 199        st   dq
        x"0179",  -- 200        ld   three
        x"815D",  -- 201 pl     st   xv
        x"8310",  -- 202        st   >x
        x"1182",  -- 203        add  c256
        x"8301",  -- 204        st   >ta
        x"0D20",  -- 205        ld   sd[x]
        x"3558",  -- 206        sub  tt[b]
        x"815E",  -- 207        st   t
        x"1162",  -- 208        add  dq
        x"8290",  -- 209        st   >td
        x"015D",  -- 210        ld   xv
        x"1183",  -- 211        add  c260
        x"8301",  -- 212        st   >ta
        x"015E",  -- 213        ld   t
        x"118E",  -- 214        add  c1234
        x"8290",  -- 215        st   >td
        x"015D",  -- 216        ld   xv
        x"3177",  -- 217        sub  one
        x"E0C9",  -- 218        jp   pl
        x"020A",  -- 219        ld   <cls
        x"8310",  -- 220        st   >x
        x"0184",  -- 221        ld   c266
        x"8301",  -- 222        st   >ta
        x"0163",  -- 223        ld   pe
        x"41A3",  -- 224        mul  c29568
        x"118A",  -- 225        add  c1056
        x"8165",  -- 226        st   q
        x"4164",  -- 227        mul  kk
        x"4190",  -- 228        mul  c2926
        x"8290",  -- 229        st   >td
        x"0165",  -- 230        ld   q
        x"4D1C",  -- 231        mul  pm[x]
        x"8290",  -- 232        st   >td
        x"0165",  -- 233        ld   q
        x"411C",  -- 234        mul  pm
        x"8290",  -- 235        st   >td
        x"0163",  -- 236        ld   pe
        x"4186",  -- 237        mul  c325
        x"117D",  -- 238        add  c29
        x"8290",  -- 239        st   >td
        x"0163",  -- 240        ld   pe
        x"4187",  -- 241        mul  c361
        x"117E",  -- 242        add  c32
        x"8290",  -- 243        st   >td
        x"8288",  -- 244        st   >pf
        x"0176",  -- 245        ld   zero
        x"8166",  -- 246        st   g
        x"0206",  -- 247        ld   <s7
        x"D0FD",  -- 248        jn   clr
        x"010E",  -- 249        ld   e+2                 ; 150 + 1213 K3
        x"418C",  -- 250        mul  c2426
        x"118D",  -- 251        add  c150
        x"8166",  -- 252        st   g
        x"0166",  -- 253 clr    ld   g
        x"8282",  -- 254        st   >g1
        x"419B",  -- 255        mul  c9503
        x"815E",  -- 256        st   t
        x"0189",  -- 257        ld   c1003
        x"315E",  -- 258        sub  t
        x"8281",  -- 259        st   >go
        x"0166",  -- 260        ld   g                   ; its colour: no more from 70 % on
        x"318B",  -- 261        sub  c1020
        x"D108",  -- 262        jn   gc1
        x"0176",  -- 263        ld   zero
        x"118B",  -- 264 gc1    add  c1020
        x"4111",  -- 265        mul  e5+1
        x"8250",  -- 266        st   >gc
        x"C1B7",  -- 267        jmp  dyes
        x"0000",  -- 268 e      0, 16384, 16384, 0
        x"4000",  -- 269        0, 16384, 16384, 0
        x"4000",  -- 270        0, 16384, 16384, 0
        x"0000",  -- 271        0, 16384, 16384, 0
        x"0000",  -- 272 e5     0, 32736, 0, 0
        x"7FE0",  -- 273        0, 32736, 0, 0
        x"0000",  -- 274        0, 32736, 0, 0
        x"0000",  -- 275        0, 32736, 0, 0
        x"0200",  -- 276 st     512, 512, 512, 512
        x"0200",  -- 277        512, 512, 512, 512
        x"0200",  -- 278        512, 512, 512, 512
        x"0200",  -- 279        512, 512, 512, 512
        x"3C00",  -- 280 xm     15360, 15360, 11520, 11520
        x"3C00",  -- 281        15360, 15360, 11520, 11520
        x"2D00",  -- 282        15360, 15360, 11520, 11520
        x"2D00",  -- 283        15360, 15360, 11520, 11520
        x"01E7",  -- 284 pm     487, 487, 650, 650
        x"01E7",  -- 285        487, 487, 650, 650
        x"028A",  -- 286        487, 487, 650, 650
        x"028A",  -- 287        487, 487, 650, 650
        x"0514",  -- 288 sd     1300, 5200, 3700, 700
        x"1450",  -- 289        1300, 5200, 3700, 700
        x"0E74",  -- 290        1300, 5200, 3700, 700
        x"02BC",  -- 291        1300, 5200, 3700, 700
        x"F0D8",  -- 292 da     16#F0D8#, 16#15E0#, 16#FA42#, 16#1C78#
        x"15E0",  -- 293        16#F0D8#, 16#15E0#, 16#FA42#, 16#1C78#
        x"FA42",  -- 294        16#F0D8#, 16#15E0#, 16#FA42#, 16#1C78#
        x"1C78",  -- 295        16#F0D8#, 16#15E0#, 16#FA42#, 16#1C78#
        x"FC82",  -- 296 db     16#FC82#, 16#EF06#, 16#FE48#, 16#D1B2#
        x"EF06",  -- 297        16#FC82#, 16#EF06#, 16#FE48#, 16#D1B2#
        x"FE48",  -- 298        16#FC82#, 16#EF06#, 16#FE48#, 16#D1B2#
        x"D1B2",  -- 299        16#FC82#, 16#EF06#, 16#FE48#, 16#D1B2#
        x"12B4",  -- 300 dd     16#12B4#, 16#7068#, 16#8806#, 16#1116#
        x"7068",  -- 301        16#12B4#, 16#7068#, 16#8806#, 16#1116#
        x"8806",  -- 302        16#12B4#, 16#7068#, 16#8806#, 16#1116#
        x"1116",  -- 303        16#12B4#, 16#7068#, 16#8806#, 16#1116#
        x"4D4C",  -- 304 ti     @mul cd[x]
        x"4D44",  -- 305        @mul ca[x]
        x"4D48",  -- 306        @mul cb[x]
        x"4D4C",  -- 307        @mul cd[x]
        x"0000",  -- 308 wt     0, 2600, 6500, 11500
        x"0A28",  -- 309        0, 2600, 6500, 11500
        x"1964",  -- 310        0, 2600, 6500, 11500
        x"2CEC",  -- 311        0, 2600, 6500, 11500
        x"0001",  -- 312 tfa    1, 1, -3700, -3700
        x"0001",  -- 313        1, 1, -3700, -3700
        x"F18C",  -- 314        1, 1, -3700, -3700
        x"F18C",  -- 315        1, 1, -3700, -3700
        x"0001",  -- 316 tfb    1, -3700, 1, -3700
        x"F18C",  -- 317        1, -3700, 1, -3700
        x"0001",  -- 318        1, -3700, 1, -3700
        x"F18C",  -- 319        1, -3700, 1, -3700
        x"1000",  -- 320 kq     4096, 12288, 20480, 28672
        x"3000",  -- 321        4096, 12288, 20480, 28672
        x"5000",  -- 322        4096, 12288, 20480, 28672
        x"7000",  -- 323        4096, 12288, 20480, 28672
        x"0000",  -- 324 ca     0, 0, 0, 0
        x"0000",  -- 325        0, 0, 0, 0
        x"0000",  -- 326        0, 0, 0, 0
        x"0000",  -- 327        0, 0, 0, 0
        x"0000",  -- 328 cb     0, 0, 0, 0
        x"0000",  -- 329        0, 0, 0, 0
        x"0000",  -- 330        0, 0, 0, 0
        x"0000",  -- 331        0, 0, 0, 0
        x"0000",  -- 332 cd     0, 0, 0
        x"0000",  -- 333        0, 0, 0
        x"0000",  -- 334        0, 0, 0
        x"0000",  -- 335 wa     0
        x"0000",  -- 336 o      0, 0, 0
        x"0000",  -- 337        0, 0, 0
        x"0000",  -- 338        0, 0, 0
        x"0000",  -- 339 wb     0
        x"1000",  -- 340 tg     4096, 4096
        x"1000",  -- 341        4096, 4096
        x"1000",  -- 342 us     4096, 4096
        x"1000",  -- 343        4096, 4096
        x"0000",  -- 344 tt     0, 0
        x"0000",  -- 345        0, 0
        x"16CC",  -- 346 y      5836
        x"59D8",  -- 347 r      23000
        x"0000",  -- 348 ph     0
        x"0000",  -- 349 xv     0
        x"0000",  -- 350 t      0
        x"0000",  -- 351 sp     0
        x"0000",  -- 352 by     0
        x"0000",  -- 353 dr     0
        x"0000",  -- 354 dq     0
        x"0000",  -- 355 pe     0
        x"3E80",  -- 356 kk     16000
        x"0000",  -- 357 q      0
        x"0000",  -- 358 g      0
        x"0000",  -- 359 tw     0
        x"0000",  -- 360 es     0
        x"0000",  -- 361 wd     0
        x"0000",  -- 362 pw     0
        x"0000",  -- 363 fa     0
        x"0000",  -- 364 fb     0
        x"0000",  -- 365 bb     0
        x"0000",  -- 366 wh     0
        x"0000",  -- 367 vr     0
        x"0000",  -- 368 vq     0
        x"0000",  -- 369 vp     0
        x"0000",  -- 370 hb     0
        x"3000",  -- 371 kz     12288
        x"0000",  -- 372 c      0
        x"0000",  -- 373 yy     0
        x"0000",  -- 374 zero   0
        x"0001",  -- 375 one    1
        x"0002",  -- 376 two    2
        x"0003",  -- 377 three  3
        x"0004",  -- 378 c4     4
        x"0008",  -- 379 c8     8
        x"0019",  -- 380 c25    25
        x"001D",  -- 381 c29    29
        x"0020",  -- 382 c32    32
        x"0022",  -- 383 c34    34
        x"0040",  -- 384 c64    64
        x"0058",  -- 385 c88    88
        x"0100",  -- 386 c256   256
        x"0104",  -- 387 c260   260
        x"010A",  -- 388 c266   266
        x"0108",  -- 389 c264   264
        x"0145",  -- 390 c325   325
        x"0169",  -- 391 c361   361
        x"0200",  -- 392 c512   512
        x"03EB",  -- 393 c1003  1003
        x"0420",  -- 394 c1056  1056
        x"03FC",  -- 395 c1020  1020
        x"097A",  -- 396 c2426  2426
        x"0096",  -- 397 c150   150
        x"04D2",  -- 398 c1234  1234
        x"0800",  -- 399 c2048  2048
        x"0B6E",  -- 400 c2926  2926
        x"0BB8",  -- 401 c3000  3000
        x"0CA4",  -- 402 c3236  3236
        x"0E98",  -- 403 c3736  3736
        x"0FF8",  -- 404 c4088  4088
        x"1000",  -- 405 c4096  4096
        x"2000",  -- 406 c8192  8192
        x"48F0",  -- 407 c18672 18672
        x"1800",  -- 408 c6144  6144
        x"21C0",  -- 409 c8640  8640
        x"2646",  -- 410 c9798  9798
        x"251F",  -- 411 c9503  9503
        x"6B5C",  -- 412 c27484 27484
        x"3FFF",  -- 413 c3fff  16#3FFF#
        x"4000",  -- 414 c4000  16#4000#
        x"4B23",  -- 415 c19235 19235
        x"5E08",  -- 416 c24072 24072
        x"6560",  -- 417 cmax   25952
        x"6666",  -- 418 c26214 26214
        x"7380",  -- 419 c29568 29568
        x"7FFF",  -- 420 c7fff  16#7FFF#
        x"55CC",  -- 421 cr     21964
        x"81B8",  -- 422 cq     -32328
        x"4E0F",  -- 423 cp     19983
        x"8AF8",  -- 424 cma    -29960
        x"3FD7",  -- 425 br     16343
        x"8000",  -- 426 bq     -32768
        x"5804",  -- 427 bp     22532
        x"FFFF",  -- 428 cm1    -1
        x"FD70",  -- 429 c64880 64880
        x"47AE",  -- 430 c18350 18350
        x"5604",  -- 431 c22020 22020
        x"0080",  -- 432 c128   128
        x"1100",  -- 433 c4352  4352
        x"4D44",  -- 434 bub    @mul ca[x]
        x"115E",  -- 435        @add t
        x"116E",  -- 436        @add wh
        x"8174",  -- 437        @st c
        x"C274",  -- 438        @jmp sho
        x"0196",  -- 439 dyes   ld   c8192
        x"8168",  -- 440        st   es
        x"0176",  -- 441        ld   zero
        x"815E",  -- 442        st   t
        x"020C",  -- 443        ld   <s10
        x"E1C5",  -- 444        jp   wh1
        x"0167",  -- 445        ld   tw
        x"117F",  -- 446        add  c34
        x"8167",  -- 447        st   tw
        x"815E",  -- 448        st   t
        x"318F",  -- 449        sub  c2048               ; (for a second after the start they come quickly here too)
        x"D1C5",  -- 450        jn   wh1
        x"0188",  -- 451        ld   c512
        x"8168",  -- 452        st   es
        x"015E",  -- 453 wh1    ld   t
        x"1173",  -- 454        add  kz
        x"501A",  -- 455        shr  13
        x"8310",  -- 456        st   >x
        x"0D24",  -- 457        ld   da[x]
        x"814F",  -- 458        st   wa
        x"0D28",  -- 459        ld   db[x]
        x"8153",  -- 460        st   wb
        x"0D2C",  -- 461        ld   dd[x]
        x"8169",  -- 462        st   wd
        x"0176",  -- 463        ld   zero                ; red, green, blue
        x"815D",  -- 464 dy1    st   xv
        x"8310",  -- 465        st   >x
        x"014F",  -- 466        ld   wa
        x"41A4",  -- 467        mul  c7fff
        x"3D44",  -- 468        sub  ca[x]
        x"815E",  -- 469        st   t
        x"0168",  -- 470        ld   es
        x"415E",  -- 471        mul  t
        x"1D44",  -- 472        add  ca[x]
        x"8D44",  -- 473        st   ca[x]
        x"0153",  -- 474        ld   wb
        x"41A4",  -- 475        mul  c7fff
        x"3D48",  -- 476        sub  cb[x]
        x"815E",  -- 477        st   t
        x"0168",  -- 478        ld   es
        x"415E",  -- 479        mul  t
        x"1D48",  -- 480        add  cb[x]
        x"8D48",  -- 481        st   cb[x]
        x"0169",  -- 482        ld   wd
        x"41A4",  -- 483        mul  c7fff
        x"3D4C",  -- 484        sub  cd[x]
        x"815E",  -- 485        st   t
        x"0168",  -- 486        ld   es
        x"415E",  -- 487        mul  t
        x"1D4C",  -- 488        add  cd[x]
        x"8D4C",  -- 489        st   cd[x]
        x"017A",  -- 490        ld   c4
        x"815E",  -- 491 dy2    st   t
        x"014F",  -- 492        ld   wa
        x"114F",  -- 493        add  wa
        x"814F",  -- 494        st   wa
        x"0153",  -- 495        ld   wb
        x"1153",  -- 496        add  wb
        x"8153",  -- 497        st   wb
        x"0169",  -- 498        ld   wd
        x"1169",  -- 499        add  wd
        x"8169",  -- 500        st   wd
        x"015E",  -- 501        ld   t
        x"3177",  -- 502        sub  one
        x"E1EB",  -- 503        jp   dy2
        x"015D",  -- 504        ld   xv
        x"1177",  -- 505        add  one
        x"815E",  -- 506        st   t
        x"3179",  -- 507        sub  three
        x"D1FE",  -- 508        jn   dy3
        x"C200",  -- 509        jmp  tb
        x"015E",  -- 510 dy3    ld   t
        x"C1D0",  -- 511        jmp  dy1
        x"016A",  -- 512 tb     ld   pw
        x"1182",  -- 513        add  c256
        x"816A",  -- 514        st   pw
        x"4182",  -- 515        mul  c256
        x"1188",  -- 516        add  c512
        x"8301",  -- 517        st   >ta
        x"01A5",  -- 518        ld   cr                  ; the shoulder's three numbers
        x"816F",  -- 519        st   vr
        x"01A6",  -- 520        ld   cq
        x"8170",  -- 521        st   vq
        x"01A7",  -- 522        ld   cp
        x"8171",  -- 523        st   vp
        x"01AC",  -- 524        ld   cm1
        x"816D",  -- 525        st   bb
        x"016A",  -- 526        ld   pw                  ; - how deep x 0.114, or 1 = not in it
        x"116A",  -- 527        add  pw
        x"41A8",  -- 528        mul  cma
        x"3177",  -- 529        sub  one
        x"816B",  -- 530        st   fa
        x"016A",  -- 531        ld   pw
        x"116A",  -- 532        add  pw
        x"815E",  -- 533        st   t
        x"115E",  -- 534        add  t
        x"815E",  -- 535        st   t
        x"115E",  -- 536        add  t
        x"815E",  -- 537        st   t
        x"115E",  -- 538        add  t
        x"815E",  -- 539        st   t
        x"115E",  -- 540        add  t
        x"41A8",  -- 541        mul  cma
        x"3177",  -- 542        sub  one
        x"816C",  -- 543        st   fb
        x"015E",  -- 544        ld   t
        x"D224",  -- 545        jn   tb1
        x"0177",  -- 546        ld   one
        x"816C",  -- 547        st   fb
        x"016A",  -- 548 tb1    ld   pw
        x"D242",  -- 549        jn   tb2
        x"0177",  -- 550        ld   one
        x"816B",  -- 551        st   fa
        x"016A",  -- 552        ld   pw                  ; a bubble?
        x"501A",  -- 553        shr  13
        x"8310",  -- 554        st   >x
        x"3177",  -- 555        sub  one
        x"D242",  -- 556        jn   tb2
        x"816D",  -- 557        st   bb
        x"0D30",  -- 558        ld   ti[x]
        x"81B2",  -- 559        st   bub
        x"016A",  -- 560        ld   pw
        x"5012",  -- 561        shr  9
        x"8310",  -- 562        st   >x
        x"0D34",  -- 563        ld   wt[x]
        x"816E",  -- 564        st   wh
        x"01A9",  -- 565        ld   br
        x"816F",  -- 566        st   vr
        x"01AA",  -- 567        ld   bq
        x"8170",  -- 568        st   vq
        x"01AB",  -- 569        ld   bp
        x"8171",  -- 570        st   vp
        x"016A",  -- 571        ld   pw
        x"5016",  -- 572        shr  11
        x"8310",  -- 573        st   >x
        x"0D38",  -- 574        ld   tfa[x]
        x"816B",  -- 575        st   fa
        x"0D3C",  -- 576        ld   tfb[x]
        x"816C",  -- 577        st   fb
        x"0178",  -- 578 tb2    ld   two
        x"815D",  -- 579 pch    st   xv                  ; blue, green, red
        x"8310",  -- 580        st   >x
        x"01A4",  -- 581        ld   c7fff
        x"8174",  -- 582        st   c
        x"016B",  -- 583        ld   fa
        x"E253",  -- 584        jp   pc1
        x"01A4",  -- 585        ld   c7fff               ; A (1 - (1 - A) x deep)
        x"3D44",  -- 586        sub  ca[x]
        x"416B",  -- 587        mul  fa
        x"119D",  -- 588        add  c3fff
        x"815E",  -- 589        st   t
        x"115E",  -- 590        add  t
        x"815E",  -- 591        st   t
        x"115E",  -- 592        add  t
        x"4D44",  -- 593        mul  ca[x]
        x"8174",  -- 594        st   c
        x"016C",  -- 595 pc1    ld   fb
        x"E263",  -- 596        jp   pc2
        x"01A4",  -- 597        ld   c7fff
        x"3D48",  -- 598        sub  cb[x]
        x"416C",  -- 599        mul  fb
        x"119D",  -- 600        add  c3fff
        x"815E",  -- 601        st   t
        x"115E",  -- 602        add  t
        x"815E",  -- 603        st   t
        x"115E",  -- 604        add  t
        x"4D48",  -- 605        mul  cb[x]
        x"815E",  -- 606        st   t
        x"115E",  -- 607        add  t
        x"4174",  -- 608        mul  c
        x"8174",  -- 609        st   c
        x"C269",  -- 610        jmp  pc3
        x"016B",  -- 611 pc2    ld   fa
        x"D269",  -- 612        jn   pc3
        x"01AD",  -- 613        ld   c64880              ; in neither: 0.99 of the third dye + 0.09
        x"4D4C",  -- 614        mul  cd[x]
        x"1191",  -- 615        add  c3000
        x"8174",  -- 616        st   c
        x"016D",  -- 617 pc3    ld   bb
        x"D274",  -- 618        jn   sho
        x"0174",  -- 619        ld   c                   ; in a bubble: (1.6 c c + 0.42 of its tint + the spot) / 1.25
        x"41AE",  -- 620        mul  c18350
        x"1174",  -- 621        add  c
        x"4174",  -- 622        mul  c
        x"815E",  -- 623        st   t
        x"115E",  -- 624        add  t
        x"815E",  -- 625        st   t
        x"01AF",  -- 626        ld   c22020
        x"C1B2",  -- 627        jmp  bub
        x"0174",  -- 628 sho    ld   c                   ; 1 - exp (-1.85 c)
        x"416F",  -- 629        mul  vr
        x"1170",  -- 630        add  vq
        x"815E",  -- 631        st   t
        x"0174",  -- 632        ld   c
        x"415E",  -- 633        mul  t
        x"1171",  -- 634        add  vp
        x"815E",  -- 635        st   t
        x"0174",  -- 636        ld   c
        x"415E",  -- 637        mul  t
        x"8D50",  -- 638        st   o[x]
        x"015D",  -- 639        ld   xv
        x"3177",  -- 640        sub  one
        x"E243",  -- 641        jp   pch
        x"0150",  -- 642        ld   o                   ; light
        x"419A",  -- 643        mul  c9798
        x"8175",  -- 644        st   yy
        x"0151",  -- 645        ld   o+1
        x"419F",  -- 646        mul  c19235
        x"1175",  -- 647        add  yy
        x"8175",  -- 648        st   yy
        x"0152",  -- 649        ld   o+2
        x"4193",  -- 650        mul  c3736
        x"1175",  -- 651        add  yy
        x"8175",  -- 652        st   yy
        x"41A0",  -- 653        mul  c24072
        x"8241",  -- 654        st   >py
        x"0152",  -- 655        ld   o+2                 ; blue - light, red - light
        x"3175",  -- 656        sub  yy
        x"3175",  -- 657        sub  yy
        x"815E",  -- 658        st   t
        x"0192",  -- 659        ld   c3236
        x"415E",  -- 660        mul  t
        x"117B",  -- 661        add  c8
        x"8230",  -- 662        st   >pu
        x"0150",  -- 663        ld   o
        x"3175",  -- 664        sub  yy
        x"3175",  -- 665        sub  yy
        x"815E",  -- 666        st   t
        x"0194",  -- 667        ld   c4088
        x"415E",  -- 668        mul  t
        x"117B",  -- 669        add  c8
        x"815E",  -- 670        st   t
        x"0209",  -- 671 tw1    ld   <bl                 ; into the table only while nothing is drawn
        x"E29F",  -- 672        jp   tw1
        x"015E",  -- 673        ld   t
        x"8290",  -- 674        st   >td
        x"C200",  -- 675        jmp  tb
        others => x"0000"
        -- >>>
    );

    -- the bubbles: 128 of them, two words each from 768 on in the processor's memory (which has read slots to spare), in 1/256 of their cell:
    -- (middle across - 4) / 8, (middle down - 4) / 8, the radius' class k: 16, 32, 64 (2 bits), rank 0 .. 15;   the radius (7 bits: the class
    -- x 1 or 1.5, and up to an eighth beside that), five spare, tint 1 .. 3, two spare. At its own place each has the room to be whole
    function f_bub(p : t_pm) return t_pm is
        variable r : t_pm := p;
        variable g : natural := 977;
        variable a, b, z, zu, k, m, h, t, n, lo, hi : natural;
        procedure rnd(x : natural; y : out natural) is                                   -- 0 .. x - 1
        begin
            g := (g * 1221 + 10007) mod 65536;
            y := (g / 32) * x / 2048;
        end procedure;
    begin
        for i in 0 to 127 loop
            rnd(100, h);
            if    h < 24 then k := 0; m := 0;
            elsif h < 43 then k := 0; m := 1;
            elsif h < 60 then k := 1; m := 0;
            elsif h < 76 then k := 1; m := 1;
            elsif h < 92 then k := 2; m := 0;
            else              k := 2; m := 1;
            end if;
            z  := (16 + 8 * m) * 2 ** k;
            rnd(z / 4, h);
            z  := z - z / 8 + h;
            zu := (18 + 9 * m) * 2 ** k + 10;                                  -- (the largest radius of its kind and 10: room to be whole)
            lo := (zu + 3) / 8;                                                -- 8 lo + 4 >= zu
            hi := (251 - zu) / 8;                                              -- 8 hi + 4 <= 255 - zu
            rnd(hi - lo + 1, a); a := a + lo;
            rnd(hi - lo + 1, b); b := b + lo;
            rnd(3, t);  t := t + 1;
            rnd(16, n);
            r(768 + 2 * i) := std_logic_vector(to_unsigned(a, 5)) & std_logic_vector(to_unsigned(b, 5)) & std_logic_vector(to_unsigned(k, 2)) & std_logic_vector(to_unsigned(n, 4));
            r(769 + 2 * i) := std_logic_vector(to_unsigned(z, 7)) & "00000" & std_logic_vector(to_unsigned(t, 2)) & "00";
        end loop;
        return r;
    end function;

    signal r_pm  : t_pm := f_bub(c_prog);
    ---------------------------------------------------------------------------

    signal s_lvq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_piq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_caq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_cbq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_mpq  : std_logic_vector(C_PB - 1 downto 0) := (others => '0');
    signal s_pmq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_ucq, s_prq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_tlq  : std_logic_vector(5 downto 0) := (others => '0');
    signal s_fdq  : std_logic_vector(11 downto 0) := (others => '0');
    signal s_plq, s_tnq, s_btq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_rmq  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_dvq  : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_lv : signal is true;
    attribute no_rw_check of r_pi : signal is true;
    attribute no_rw_check of r_ca : signal is true;
    attribute no_rw_check of r_cb : signal is true;
    attribute no_rw_check of r_mp : signal is true;
    attribute no_rw_check of r_pm : signal is true;
    attribute no_rw_check of r_fd : signal is true;
    attribute no_rw_check of r_pr : signal is true;
    attribute no_rw_check of r_pl : signal is true;
    attribute no_rw_check of r_dv : signal is true;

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
    signal s1_u, s2_u, s1_v, s2_v : unsigned(9 downto 1) := (others => '0');
    signal s3_u, s3_v : std_logic_vector(8 downto 0) := (others => '0');   -- colour with its source chosen, signed
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s5_y   : unsigned(9 downto 0) := (others => '0');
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
    signal o_ma, o_mb : unsigned(7 downto 0) := (others => '0');
    signal o_ok   : std_logic := '0';
    signal s4_oy  : unsigned(7 downto 0) := to_unsigned(16, 8);
    signal s4_ou, s4_ov : signed(7 downto 0) := (others => '0');

    signal x5_d   : signed(8 downto 0) := (others => '0');
    signal x5_o, x6_o, y7_y : unsigned(7 downto 0) := (others => '0');
    signal x6_l   : signed(11 downto 0) := (others => '0');
    signal x6_h   : signed(12 downto 0) := (others => '0');
    signal s_par  : std_logic := '0';                                -- odd pixel, as it goes into the ring
    signal s_ccw  : std_logic_vector(6 downto 0);

    -- syncs and avid at the end
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_P - 4) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto C_P - 7) := (others => '1');

    -- cell clock
    signal c_h    : unsigned(4 downto 0) := (others => '0');         -- the clock within a cell, 0 when its first pixel is at t6
    signal c_s    : unsigned(1 downto 0) := (others => '0');
    signal c_g, c_gp : unsigned(6 downto 0) := (others => '0');      -- its column; the one before
    signal c_run, c_pre, c_v1, c_end, c_q8 : std_logic := '0';
    signal c_go   : std_logic := '0';                                -- a line of its own in vertical blanking
    signal z_run  : std_logic := '0';                                -- nine of them after every field
    signal z_n    : unsigned(3 downto 0) := (others => '0');
    signal k_fy   : unsigned(21 downto 0) := (others => '0');        -- rows of cells, 6.16, at this line
    signal k_l0, k_l1, k_r1, k_r2 : std_logic := '0';                -- first / second line of a row; a row above it, two rows
    signal k_ls   : unsigned(1 downto 0) := (others => '0');
    signal k_ln   : unsigned(3 downto 0) := (others => '0');         -- lines of the row counted so far
    signal k_cnt, k_fst : std_logic := '0';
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
    signal s_mvr  : unsigned(5 downto 0) := (others => '0');         -- the row being written
    signal s_twa  : unsigned(11 downto 0) := (others => '0');        -- a finished cell: its place in the map, its brightness, a strobe
    signal s_twd  : unsigned(11 downto 0) := (others => '0');
    signal s_twv  : std_logic := '0';
    signal s_mra  : unsigned(11 downto 0);
    signal s_mwe, s_mis : std_logic;
    signal s_mrp, s_mrv : std_logic := '0';

    -- cells beyond a line
    signal s_thr  : unsigned(9 downto 0) := to_unsigned(128, 10);    -- the line, counted from the dark end or (s_inv) from the light end
    signal s_inv  : std_logic := '0';
    signal s_byd, s_smp : std_logic := '0';
    signal s_cnt  : unsigned(9 downto 0) := (others => '0');         -- stops at 512

    -- the processor
    signal c_on   : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(9 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra : unsigned(9 downto 0);
    signal c_bz   : std_logic;                                       -- the memory is needed in this clock
    signal c_bz1  : std_logic := '0';
    signal c_xr   : std_logic_vector(1 downto 0) := "00";
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal w_x, w_thr, w_low, w_g, w_ta, w_td, w_pf, w_by, w_g1, w_go, w_gc, w_nb, w_sh, w_cam, w_py, w_pu : std_logic;

    -- what it hands out
    signal s_low  : unsigned(11 downto 0) := to_unsigned(512, 12);   -- the dark bound
    signal s_g    : unsigned(11 downto 0) := to_unsigned(364, 12);   -- gain x 256
    signal s_cam  : unsigned(6 downto 0) := to_unsigned(64, 7);      -- camera strength, 0 .. 64
    signal s_ck   : unsigned(6 downto 0) := to_unsigned(64, 7);      -- the same, 0 with S11 on
    signal s_g1   : unsigned(6 downto 0) := (others => '0');         -- how strongly the picture shows: its light, its colour, the middle
    signal s_gc   : unsigned(2 downto 0) := (others => '0');
    signal s_go   : unsigned(9 downto 0) := to_unsigned(965, 10);
    signal s_sh   : unsigned(3 downto 0) := (others => '0');         -- how far the slope moves it
    signal s_py   : std_logic_vector(5 downto 0) := (others => '0'); -- light and Cb of the word for the table of colours
    signal s_pu   : std_logic_vector(4 downto 0) := (others => '0');

    signal s_bwa  : unsigned(7 downto 0) := (others => '0');
    signal s_bwd  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_bwe  : std_logic := '0';

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- its colour, Cb and Cr
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_ou0, s_ou1, s_ou2, s_ouf : signed(9 downto 0) := (others => '0');
    signal s_ov0, s_ov1, s_ov2, s_ovf : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;


    -- which rows
    signal s_tin  : unsigned(6 downto 0) := to_unsigned(32, 7);      -- a line's share of a row of cells, 0.9, and the first line's middle
    signal s_tst  : unsigned(5 downto 0) := to_unsigned(16, 6);
    signal s_jl   : unsigned(6 downto 0) := to_unsigned(66, 7);      -- the last row of cells but one
    signal s_cl   : unsigned(6 downto 0) := to_unsigned(122, 7);     -- the last column worked out
    signal s_nm1  : unsigned(3 downto 0) := to_unsigned(15, 4);      -- a cell's width - 1
    signal s_bdl  : unsigned(1 downto 0) := "00";                    -- the reader starts 0, 8, 16 clocks later
    signal b_t    : unsigned(8 downto 0) := (others => '0');         -- how far down in its row of cells this line is
    signal b_sl   : unsigned(1 downto 0) := "00";                    -- the first of the three rows being read
    signal e_j    : unsigned(6 downto 0) := (others => '0');
    signal e_rq   : unsigned(1 downto 0) := "00";                    -- rows asked for
    signal e_sl   : unsigned(1 downto 0) := "00";                    -- the row being written
    signal e_fst, e_d0, e_run, e_bk, e_rdy : std_logic := '0';
    signal e_clr  : std_logic := '0';
    signal e_lc   : unsigned(6 downto 0) := (others => '0');
    signal e_col  : unsigned(6 downto 0) := (others => '0');

    -- the field engine
    signal e_ru1  : std_logic := '0';
    signal u1_cap, u2_cap : std_logic_vector(3 downto 0) := "0000";
    signal u1_st  : std_logic := '0';
    signal u1_src : std_logic_vector(1 downto 0) := "00";
    signal k_t, k_b : std_logic_vector(1 downto 0) := "00";
    signal k_s, k_c, k_c1 : std_logic_vector(2 downto 0) := "000";
    signal e_px, e_py, e_mx, e_my : unsigned(16 downto 0) := (others => '0');   -- the walk over the cells: 5.12 points, 7.10 cells of the map
    signal e_pb   : unsigned(12 downto 0) := (others => '0');
    signal e_xa   : signed(11 downto 0) := (others => '0');
    signal e_xs   : unsigned(10 downto 0) := (others => '0');
    signal e_xb   : unsigned(7 downto 0) := (others => '0');
    signal e_pl, e_ph : signed(15 downto 0) := (others => '0');
    signal e_xc, e_xr, e_vc : signed(13 downto 0) := (others => '0');
    signal e_x1, e_x2, e_h, e_nx, e_ny : unsigned(10 downto 0) := (others => '0');
    signal e_cx, e_cy, e_cmx : unsigned(12 downto 0) := (others => '0');
    signal e_cmy  : unsigned(11 downto 0) := (others => '0');
    signal e_st   : std_logic_vector(6 downto 1) := (others => '0');
    signal e_src  : std_logic_vector(1 downto 0) := "00";
    signal e_sr1, e_sr2, e_sr3 : std_logic := '0';
    signal e_ta   : unsigned(10 downto 0) := (others => '0');
    signal e_ma   : unsigned(11 downto 0) := (others => '0');
    signal e_r1, e_r2, e_fx, e_fy : unsigned(7 downto 0) := (others => '0');
    signal e_we   : std_logic := '0';
    signal s_mwp, s_mwx : std_logic := '0';

    -- the fields read back
    signal b_arm, b_clr : std_logic := '0';
    signal b_h    : unsigned(3 downto 0) := (others => '0');
    signal b_c    : unsigned(6 downto 0) := (others => '0');
    signal bq     : std_logic_vector(17 downto 1) := (others => '0');
    signal f_ra   : unsigned(9 downto 0) := (others => '0');
    signal f_y, f_y1 : signed(11 downto 0) := (others => '0');
    signal f_d, f_d0, f_sm, f_s1, f_s2 : signed(12 downto 0) := (others => '0');
    signal f_ma1  : signed(14 downto 0) := (others => '0');
    signal f_ml   : signed(17 downto 0) := (others => '0');
    signal f_mh   : signed(18 downto 0) := (others => '0');
    signal f_zb, f_z : signed(13 downto 0) := (others => '0');
    signal f_g1, f_g2, f_g3, f_g4 : signed(10 downto 0) := (others => '0');
    signal f_dg, f_dga, f_dgb : signed(11 downto 0) := (others => '0');
    signal f_p1, f_p2 : signed(13 downto 0) := (others => '0');
    signal f_dv, f_dv1, f_dv2, f_ea, f_eb : signed(14 downto 0) := (others => '0');
    signal b_s, b_s1 : signed(16 downto 0) := (others => '0');
    signal b_v, b_v1 : signed(20 downto 0) := (others => '0');
    signal b_g, b_g1 : signed(14 downto 0) := (others => '0');

    -- distance
    signal d_as, d_ag, d_mx, d_mn : unsigned(12 downto 0) := (others => '0');
    signal d_sl, d_sl1 : unsigned(13 downto 0) := (others => '0');
    signal d_sh, d_sh1 : unsigned(3 downto 0) := (others => '0');
    signal d_m    : unsigned(3 downto 0) := (others => '0');
    signal d_r    : unsigned(5 downto 0) := (others => '0');
    signal d_v1, d_v2 : signed(14 downto 0) := (others => '0');
    signal d_v3   : signed(10 downto 0) := (others => '0');
    signal d_pl, d_ph : signed(13 downto 0) := (others => '0');
    signal d_i0, d_i1, d_i2 : signed(9 downto 0) := (others => '0');
    signal d_a, d_b : signed(9 downto 0) := (others => '0');          -- distance to the edge of dye 1, dye 2; inside > 0
    signal d_aa, d_ab : unsigned(8 downto 0) := (others => '0');
    signal d_sa, d_sb : std_logic := '0';
    signal d_ca, d_cb, d_ca1, d_cb1 : unsigned(3 downto 0) := (others => '0');
    signal d_mg   : unsigned(5 downto 0) := (others => '0');
    signal d_sg   : std_logic := '0';

    -- colour
    signal e_pa   : unsigned(7 downto 0);
    signal m_ra   : unsigned(8 downto 0) := (others => '0');
    signal m_pa, m_pa1, m_pa2, m_pa3, m_pa4 : unsigned(7 downto 0) := (others => '0');
    signal m_rm   : unsigned(7 downto 0) := (others => '0');
    signal m_lp, m_sm : unsigned(10 downto 0) := (others => '0');
    signal m_ix   : unsigned(7 downto 0) := (others => '0');
    signal m_wh   : unsigned(1 downto 0) := (others => '0');
    signal m_pc : std_logic_vector(15 downto 0) := (others => '0');
    signal m_hy, m_hc : unsigned(7 downto 0) := (others => '0');
    signal m_yl, m_yh : signed(10 downto 0) := (others => '0');
    signal m_c5, m_cv : signed(4 downto 0) := (others => '0');
    signal m_cl, m_ch : signed(8 downto 0) := (others => '0');
    signal m_ca   : signed(9 downto 0) := (others => '0');
    signal m_cc   : signed(10 downto 0) := (others => '0');
    signal m_y    : unsigned(9 downto 0) := (others => '0');
    signal m_w4   : unsigned(1 downto 0);
    signal m_wd   : std_logic_vector(11 downto 0) := (others => '0');

    -- the picture underneath
    signal i_ra, i_wr : unsigned(7 downto 0) := (others => '0');
    signal i_q    : std_logic_vector(15 downto 0) := (others => '0');
    signal i_pl, i_ph : signed(12 downto 0) := (others => '0');
    signal i_f    : unsigned(10 downto 0) := (others => '0');
    signal i_u, i_v : signed(6 downto 0) := (others => '0');
    signal i_c    : signed(9 downto 0) := (others => '0');
    signal i_sd   : signed(6 downto 0) := (others => '0');
    signal i_sl   : signed(10 downto 0) := (others => '0');
    signal i_sf   : signed(5 downto 0) := (others => '0');

    -- the lamp
    signal h_a    : signed(17 downto 0) := (others => '0');
    signal h_b    : signed(13 downto 0) := (others => '0');
    signal h_y    : unsigned(5 downto 0) := (others => '0');
    signal h_ly   : unsigned(6 downto 0) := (others => '0');
    signal h_l    : unsigned(7 downto 0) := (others => '0');
    signal s_lc   : unsigned(6 downto 0) := to_unsigned(10, 7);
    signal s_lb   : signed(13 downto 0) := to_signed(-1195, 14);

    -- the processor's tables
    signal s_ta   : unsigned(9 downto 0) := (others => '0');
    signal t_pr, t_pl : std_logic;

    signal s2_av  : std_logic := '0';
    signal m_ye   : unsigned(9 downto 0) := (others => '0');
    -- bubbles
    signal s_hc   : unsigned(5 downto 0) := to_unsigned(16, 6);      -- a cell of the fields, lines of a 1080-line picture
    signal s_vst  : unsigned(5 downto 0) := to_unsigned(8, 6);       -- a line, in eighths of a pixel
    signal s_by   : unsigned(12 downto 0) := (others => '0');        -- time: the built-in picture's waves, the bubbles' lives
    signal s_nb   : unsigned(3 downto 0) := (others => '0');         -- how many of 16
    signal u_vx, u_vy : std_logic_vector(7 downto 0) := (others => '0');             -- the oil's push in the cell the engine is at
    signal u_cy, u_we, u_sr : std_logic := '0';
    signal u_a    : unsigned(10 downto 0) := (others => '0');        -- lines of the picture above the row the engine makes (less one row and 1)
    signal u_wa, u_ra : unsigned(7 downto 0) := (others => '0');
    signal q_x    : unsigned(12 downto 0) := (others => '0');
    signal q_y    : unsigned(13 downto 0) := (others => '0');
    signal z      : std_logic_vector(14 downto 1) := (others => '0');
    signal z_ds   : signed(8 downto 0) := (others => '0');
    signal z_c1, z_c, q_s, q_s1, q_pl, q_w : signed(9 downto 0) := (others => '0');
    signal q_p    : signed(10 downto 0) := (others => '0');
    signal z_l, z_ld, z_s, z_of : std_logic := '0';
    signal z_ix   : unsigned(6 downto 0) := (others => '0');
    signal z_w0, z_w1, z_d : std_logic_vector(15 downto 0) := (others => '0');
    signal z_dy   : signed(9 downto 0) := (others => '0');
    signal z_rh   : unsigned(2 downto 0) := (others => '0');
    signal z_mm   : std_logic := '0';
    signal z_x    : unsigned(3 downto 0) := (others => '0');
    signal z_wx   : unsigned(8 downto 0) := (others => '0');
    signal z_cx, z_cy, z_vr : unsigned(7 downto 0) := (others => '0');               -- its middle now; the spot's own number
    signal z_nb   : unsigned(3 downto 0) := (others => '0');
    signal z_p    : signed(13 downto 0) := (others => '0');
    signal z_acc  : unsigned(15 downto 0) := (others => '0');
    signal z_rm, z_tl : unsigned(6 downto 0) := (others => '0');     -- room; the time of a life's ends
    signal z_r2   : unsigned(11 downto 0) := (others => '0');        -- r r / 4 as it is now
    signal z_mr   : unsigned(6 downto 0) := (others => '0');         -- r as it is now
    signal z_sh   : unsigned(2 downto 0) := (others => '0');
    signal z_mu, z_ws : std_logic_vector(1 downto 0) := "00";
    signal z_m    : unsigned(10 downto 0) := (others => '0');
    signal q_e, q_e1 : signed(15 downto 0) := (others => '0');
    signal z_i0, q_i, q_i1 : signed(11 downto 0) := (others => '0');
    signal q_ph   : std_logic := '0';
    signal q_on   : std_logic_vector(1 downto 0) := "00";
    signal q_a0, q_a1, q_at, q_a2 : std_logic_vector(8 downto 0) := (others => '0');   -- shift 3 bits, factor 2, the spot's shift 2, tint 2
    signal q_ab   : unsigned(13 downto 0) := (others => '0');
    signal q_ws   : unsigned(1 downto 0) := "00";
    signal q_in, q_i2, q_i3, q_o, q_o2, q_o3 : std_logic := '0';
    signal q_g, q_g3 : unsigned(6 downto 0) := (others => '0');
    signal n_g, k_mg : unsigned(5 downto 0) := (others => '0');
    signal q_t3, n_t, k_tn, n_w, k_w : std_logic_vector(1 downto 0) := "00";
    signal n_i, n_o, k_in, k_on : std_logic := '0';                  -- k: the bubble at this pixel

begin

    p_lbl5 : process(clk)
    begin
        if rising_edge(clk) then
            s_lbl5 <= registers_in(4);
            if unsigned(registers_in(4)) >= 4 then
                s_live5_n <= '1';
            elsif s_live5_n = '0' then
                s_lbl5 <= registers_in(4)(1 downto 0) & "10000000";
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
            -- the fields' cells: 16 x 16 pixels, 12 x 12, 8 x 8; interlaced 8 lines of a field
            case s_vc is
                when "00"   => s_nm1 <= "1111"; s_bdl <= "00"; s_cl <= to_unsigned(122, 7); s_lc <= to_unsigned(10, 7); s_lb <= to_signed(-1195, 14);
                when "01"   => s_nm1 <= "1011"; s_bdl <= "01"; s_cl <= to_unsigned(108, 7); s_lc <= to_unsigned(23, 7); s_lb <= to_signed(-1829, 14);
                when others => s_nm1 <= "0111"; s_bdl <= "10"; s_cl <= to_unsigned(92, 7);  s_lc <= to_unsigned(72, 7); s_lb <= to_signed(-3204, 14);
            end case;
            case to_integer(unsigned(s_tid)) is                                -- cell rows a field - 2, a cell's lines and a line's height in 1080-line pixels (x 8)
                when 0          => s_jl <= to_unsigned(28, 7); s_hc <= to_unsigned(36, 6); s_vst <= to_unsigned(36, 6);
                when 4          => s_jl <= to_unsigned(58, 7); s_hc <= to_unsigned(18, 6); s_vst <= to_unsigned(18, 6);
                when 8          => s_jl <= to_unsigned(34, 7); s_hc <= to_unsigned(30, 6); s_vst <= to_unsigned(30, 6);
                when 12         => s_jl <= to_unsigned(70, 7); s_hc <= to_unsigned(15, 6); s_vst <= to_unsigned(15, 6);
                when 5 | 6 | 14 => s_jl <= to_unsigned(58, 7); s_hc <= to_unsigned(18, 6); s_vst <= to_unsigned(12, 6);
                when 1 | 2 | 10 => s_jl <= to_unsigned(66, 7); s_hc <= to_unsigned(16, 6); s_vst <= to_unsigned(16, 6);
                when others     => s_jl <= to_unsigned(66, 7); s_hc <= to_unsigned(16, 6); s_vst <= to_unsigned(8, 6);
            end case;
            if s_vc = "00" and s_il = '0' then
                s_tin <= to_unsigned(32, 7); s_tst <= to_unsigned(16, 6);
            elsif s_vc = "01" then
                s_tin <= to_unsigned(43, 7); s_tst <= to_unsigned(21, 6);
            else
                s_tin <= to_unsigned(64, 7); s_tst <= to_unsigned(32, 6);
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
    -- Input latch, source, field start, counters
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_m : signed(15 downto 0);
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
            s2_av <= g_avq;
            if s2_av = '0' then                        -- (no colour from outside the line; the light holds its last value there)
                s3_u <= (others => '0');
                s3_v <= (others => '0');
            elsif s_sw(4) = '1' then                   -- S11
                s3_u <= std_logic_vector(resize(s4_ou, 9));
                s3_v <= std_logic_vector(resize(s4_ov, 9));
            else
                s3_u <= (not s2_u(9)) & std_logic_vector(s2_u(8 downto 1));
                s3_v <= (not s2_v(9)) & std_logic_vector(s2_v(8 downto 1));
            end if;
            s_av  <= s_av(13 downto 5) & g_avid;

            -- the camera's light fades to the built-in picture's: o + (y - o) x K6 / 64, y7_y at t7
            x5_d <= f_s(s4_y(9 downto 2)) - f_s(s4_oy);
            x5_o <= s4_oy;
            if s_sw(4) = '1' then
                s_ck <= (others => '0');
            else
                s_ck <= s_cam;
            end if;
            x6_l <= f_mul(x5_d, s_ck(2 downto 0));
            x6_h <= f_mul(x5_d, s_ck(6 downto 3));
            x6_o <= x5_o;
            v_m  := shift_left(resize(x6_h, 16), 3) + resize(x6_l, 16);
            if s_av(6) = '1' then
                y7_y <= x6_o + unsigned(v_m(13 downto 6));
            end if;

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
        variable v_m, v_l : unsigned(6 downto 0);
        variable v_n  : std_logic;
    begin
        if rising_edge(clk) then
            -- the three phases at the line's start (1024 a period; the map's row count is the height)
            v_y  := k_fy(21 downto 10);
            o_ra <= shift_right(v_y, 2) + s_by(11 downto 0);
            o_rb <= not shift_right(v_y, 1) - s_by(11 downto 0);
            o_rc <= shift_right(v_y, 1) + s_by(12 downto 1);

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
    -- A ring for avid and syncs. Written with avid at t5, syncs at t2; read so that avid is at C_P - 4 in s_lvq.
    ---------------------------------------------------------------------------
    p_rlv : process(clk)
        variable v_x : std_logic;
    begin
        if rising_edge(clk) then
            v_x   := not s_par and not g_go;
            s_par <= v_x;
            r_lv(to_integer(s_wp)) <= x"000" & s_av(5) & '0' & s2_vs & s2_hs;
            s_lvq <= r_lv(to_integer(s_wp - (C_P - 10)));
        end if;
    end process;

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
    -- The cell clock, and the lines of a row of cells.
    -- A row's first line (k_l0) does pass B of the row two above, its second (k_l1) pass A of the row above, whose cells are
    -- complete; its own cells are taken from the second line on. After the last line nine lines of their own in blanking finish
    -- the map: B43, A44, B44, then rows 45, 46 and 47 from row 44's cells once more.
    ---------------------------------------------------------------------------
    p_cell : process(clk)
        variable v_ky : unsigned(16 downto 0);
        variable v_ls : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            c_end <= '0';
            c_q8  <= '0';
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
            s6_y <= y7_y & "00";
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
    --   B, right to left:  3 buffer -> step back    6, 7 less the dark bound, x gain    11 done
    -- (s_cb0 has the column from q(0) to q(8), s_cw from q(9) to q(17).) A finished cell is in s_twd with its place in s_twa and a strobe s_twv.
    ---------------------------------------------------------------------------
    s_cb0 <= c_g when q_a = '1' else (not c_g) + 80;
    x_p   <= shift_left(resize(x_ph, 19), 3) + x_pl;

    p_pas : process(clk)
        variable v_t, v_s, v_m : unsigned(11 downto 0);
        variable v_ld : std_logic;
        variable v_r  : signed(13 downto 0);
        variable v_w  : unsigned(11 downto 0);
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
                else
                    v_s := s_low;
                end if;
            end if;
            if q(7) = '0' then
                x_a <= f_s(v_t) - f_s(v_s);
            end if;
            if v_ld = '1' then                                               -- the first of a row or a column (63/64 is near enough)
                x_b <= (others => '1');
            elsif q_a = '1' or q(3) = '1' then
                x_b <= to_unsigned(C_SM, 6);
            elsif q(6) = '1' then
                x_b <= s_g(5 downto 0);
            else
                x_b <= s_g(11 downto 6);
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

            -- done
            s_twv <= '0';
            if q(11) = '1' then
                s_twa <= f_ma(s_mvr, s_cw);
                s_twd <= s_w;
                s_twv <= q_b;
            end if;
            -- the row between the passes
            s_bwe <= '0';
            s_bwd <= "0000" & std_logic_vector(x_r);
            if q(12) = '1' then
                s_bwa <= f_th(s_cw);
                s_bwe <= q_a;
            end if;
        end if;
    end process;

    p_rcb : process(clk)
    begin
        if rising_edge(clk) then
            if s_bwe = '1' then
                r_cb(to_integer(s_bwa)) <= s_bwd;
            end if;
            s_cbq <= r_cb(to_integer(f_th(s_cb0)));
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

    c_ad(9 downto 2) <= '0' & unsigned(c_ir(8 downto 2));                       -- numbers lie in the first 512 words, instructions anywhere
    c_ad(1) <= c_ir(1) or (c_ir(11) and c_xr(1));
    c_ad(0) <= c_ir(0) or (c_ir(10) and c_xr(0));
    c_bz    <= '1' when c_ph = "10" or (c_ph = "00" and c_cnt = 0) else '0';
    c_ra    <= "11" & z_ix & (z(4) or z(5)) when c_bz = '0' else c_ad when c_ph(1) = '1' else c_pc;    -- (free clocks: the bubbles)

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
                when 6      => c_in <= s_sw(0) & "000" & x"000";
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= "000000" & std_logic_vector(s_cnt);
                when 9      => c_in <= (not p_av(C_E) and not g_avid) & "000" & x"000";
                when 10     => c_in <= x"000" & "00" & s_vc;
                when 11     => c_in <= s_slow & not s_slow & "00" & x"000";
                when 12     => c_in <= s_sw(3) & "000" & x"000";
                when 13     => c_in <= "00" & std_logic_vector(s_hc) & x"00";
                when 14     => c_in <= "000100" & (s_vc(0) and not s_vc(1)) & "0" & x"00";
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
                            c_pc <= unsigned(c_ir(9 downto 0));           -- jmp, jn, jp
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
    w_x    <= c_ow and c_ir(8) and c_ir(4);
    w_thr  <= c_ow and c_ir(8) and c_ir(3);
    w_low  <= c_ow and c_ir(8) and c_ir(2);
    w_g    <= c_ow and c_ir(8) and c_ir(1);
    w_ta   <= c_ow and c_ir(8) and c_ir(0);
    w_td   <= c_ow and c_ir(7) and c_ir(4);
    w_pf   <= c_ow and c_ir(7) and c_ir(3);
    w_by   <= c_ow and c_ir(7) and c_ir(2);
    w_g1   <= c_ow and c_ir(7) and c_ir(1);
    w_go   <= c_ow and c_ir(7) and c_ir(0);
    w_gc   <= c_ow and c_ir(6) and c_ir(4);
    w_nb   <= c_ow and c_ir(6) and c_ir(3);
    w_sh   <= c_ow and c_ir(6) and c_ir(2);
    w_cam  <= c_ow and c_ir(6) and c_ir(1);
    w_py   <= c_ow and c_ir(6) and c_ir(0);
    w_pu   <= c_ow and c_ir(5) and c_ir(4);
    t_pr  <= w_td and s_ta(8);
    t_pl  <= w_td and s_ta(9);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x   = '1' then c_xr  <= std_logic_vector(c_a(1 downto 0)); end if;
            if w_low = '1' then s_low <= unsigned(c_a(14 downto 3)); end if;
            if w_g   = '1' then s_g   <= unsigned(c_a(15 downto 4)); end if;
            if w_cam = '1' then s_cam <= unsigned(c_a(15 downto 9)); end if;
            if w_by  = '1' then s_by  <= unsigned(c_a(15 downto 3)); end if;
            if w_nb  = '1' then s_nb  <= unsigned(c_a(3 downto 0)); end if;
            if w_g1  = '1' then s_g1  <= unsigned(c_a(10 downto 4)); end if;
            if w_go  = '1' then s_go  <= unsigned(c_a(9 downto 0)); end if;
            if w_gc  = '1' then s_gc  <= unsigned(c_a(8 downto 6)); end if;
            if w_sh  = '1' then s_sh  <= unsigned(c_a(14 downto 11)); end if;
            if w_py  = '1' then s_py  <= std_logic_vector(c_a(9 downto 4)); end if;
            if w_pu  = '1' then s_pu  <= std_logic_vector(c_a(8 downto 4)); end if;
            if w_ta  = '1' then
                s_ta <= unsigned(c_a(9 downto 0));
            elsif w_td = '1' then
                s_ta <= s_ta + 1;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Which row of the fields is worked out, which three are read. Four are kept. While row of cells j is drawn from rows j, j + 1, j + 2 (0 lies
    -- above the picture) the engine makes j + 3; during the last one it begins the next field, and rows 1 and 2 follow in vertical blanking.
    ---------------------------------------------------------------------------
    p_row : process(clk)
        variable v_t  : unsigned(9 downto 0);
        variable v_rq : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            v_t   := resize(b_t, 10) + resize(s_tin, 10);
            v_rq  := e_rq;
            e_clr <= '0';
            if w_pf = '1' then
                e_rdy <= '1';
            end if;
            if s_fld = '1' then
                b_t  <= (others => '1');                                       -- (so that the first line begins a row)
                b_sl <= b_sl + 2;
                e_sl <= b_sl + 3;
                e_j  <= (others => '1');
                e_d0 <= '0';
                v_rq := "10";
                if e_d0 = '0' then                                             -- (a field shorter than expected)
                    e_fst <= '1';
                    e_sl  <= b_sl + 2;
                    v_rq  := "11";
                end if;
            else
                if s_av(5) = '1' and s_av(6) = '0' then
                    if v_t(9) = '1' then
                        b_t  <= resize(s_tst, 9);
                        b_sl <= b_sl + 1;
                        e_j  <= e_j + 1;
                        v_rq := e_rq + 1;
                        if e_j = s_jl then
                            e_fst <= '1';
                        end if;
                    else
                        b_t <= v_t(8 downto 0);
                    end if;
                elsif e_run = '0' and e_rq /= 0 then
                    e_run <= '1';
                    e_lc  <= to_unsigned(120, 7);
                    e_col <= (others => '1');
                    e_sl  <= e_sl + 1;
                    v_rq  := e_rq - 1;
                    e_fst <= '0';
                    if e_fst = '1' then
                        e_clr <= '1';
                        e_d0  <= '1';
                        if e_rdy = '1' then
                            e_bk <= not e_bk;
                        end if;
                        e_rdy <= '0';
                    end if;
                end if;
            end if;
            e_rq <= v_rq;
            if e_run = '1' then
                if e_lc = 71 then
                    e_lc  <= (others => '0');
                    e_col <= e_col + 1;
                    if e_col = s_cl then
                        e_run <= '0';
                    end if;
                else
                    e_lc <= e_lc + 1;
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The field engine. One multiplier: x_r = base + (t - s) x b / 256, three clocks. A look = four points, a clock each, then across, across, down.
    -- A dye's value:  n1 = currents(P)   n2 = currents(P + push (n1 - 1/2))   map(M + push (n1 + n2 - 1)) + (currents(P' + push (n1 + n2 - 1)) - 1/2) x amount
    -- P, M = the cell's place in the currents (points, 5.8) and in the map (cells, 7.6). Word n of the list is in u1 at clock n, its number in s_prq.
    ---------------------------------------------------------------------------
    p_ucr : process(clk)
    begin
        if rising_edge(clk) then
            s_ucq <= r_uc(to_integer('0' & e_lc));
        end if;
    end process;

    p_prr : process(clk)
    begin
        if rising_edge(clk) then
            if t_pr = '1' then
                r_pr(to_integer("000" & not e_bk & s_ta(3 downto 0))) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_prq <= r_pr(to_integer(e_pa));
        end if;
    end process;

    e_pa <= '1' & s_il & unsigned(s_vc) & unsigned(s_ucq(6 downto 3)) when s_ucq(7) = '1' else "000" & e_bk & unsigned(s_ucq(6 downto 3));

    p_tlr : process(clk)
    begin
        if rising_edge(clk) then
            s_tlq <= r_tl(to_integer(e_ta));
        end if;
    end process;

    p_rfd : process(clk)
    begin
        if rising_edge(clk) then
            if e_we = '1' then
                r_fd(to_integer(e_sl & e_lc(5) & e_col)) <= std_logic_vector(e_vc(11 downto 0));
            end if;
            s_fdq <= r_fd(to_integer(f_ra));
        end if;
    end process;
    e_we <= '1' when u2_cap = "1000" else '0';

    p_fe : process(clk)
        variable v_t, v_s : unsigned(10 downto 0);
        variable v_p   : signed(16 downto 0);
        variable v_src : std_logic_vector(1 downto 0);
        variable v_bx, v_by : unsigned(0 downto 0);
    begin
        if rising_edge(clk) then
            -- the word: what it says is taken apart on the way into u1
            e_ru1  <= e_run;
            u1_cap <= s_ucq(11 downto 8) and (3 downto 0 => e_ru1);
            u1_st  <= s_ucq(2) and e_ru1;
            u1_src <= s_ucq(1 downto 0);
            u2_cap <= u1_cap;
            case to_integer(unsigned(s_ucq(15 downto 12))) is
                --          across, across     down, places      two pushes, noise
                when 0      => k_t <= "00"; k_s <= "000"; k_b <= "00"; k_c <= "000";
                when 1      => k_t <= "01"; k_s <= "001"; k_b <= "01"; k_c <= "000";
                when 2      => k_t <= "01"; k_s <= "100"; k_b <= "11"; k_c <= "001";
                when 3      => k_t <= "01"; k_s <= "100"; k_b <= "11"; k_c <= "010";
                when 4      => k_t <= "01"; k_s <= "100"; k_b <= "11"; k_c <= "011";
                when 5      => k_t <= "01"; k_s <= "100"; k_b <= "10"; k_c <= "001";
                when 6      => k_t <= "01"; k_s <= "100"; k_b <= "10"; k_c <= "010";
                when 7      => k_t <= "01"; k_s <= "100"; k_b <= "10"; k_c <= "011";
                when 8      => k_t <= "10"; k_s <= "010"; k_b <= "10"; k_c <= "001";
                when 9      => k_t <= "10"; k_s <= "010"; k_b <= "10"; k_c <= "010";
                when 10     => k_t <= "10"; k_s <= "011"; k_b <= "10"; k_c <= "011";
                when 11     => k_t <= "10"; k_s <= "010"; k_b <= "10"; k_c <= "100";
                when 12     => k_t <= "10"; k_s <= "011"; k_b <= "10"; k_c <= "101";
                when 13     => k_t <= "10"; k_s <= "100"; k_b <= "10"; k_c <= "110";
                when others => k_t <= "10"; k_s <= "100"; k_b <= "10"; k_c <= "111";
            end case;
            k_c1 <= k_c;

            -- clock k: t - s and b
            case k_t is
                when "00"   => v_t := e_r1 & "000";
                when "01"   => v_t := unsigned(e_xr(10 downto 0));
                when others => v_t := e_h;
            end case;
            case k_s is
                when "000"  => v_s := e_r2 & "000";
                when "001"  => v_s := e_x2;
                when "010"  => v_s := e_nx;
                when "011"  => v_s := e_ny;
                when others => v_s := to_unsigned(1024, 11);
            end case;
            e_xa <= f_s(v_t) - f_s(v_s);
            e_xs <= v_s;
            case k_b is
                when "00"   => e_xb <= e_fx;
                when "01"   => e_xb <= e_fy;
                when "10"   => e_xb <= unsigned(s_prq(7 downto 0));
                when others => e_xb <= (others => '0');
            end case;
            -- k + 1: two halves, and what they are added to
            e_pl <= f_mul(e_xa, e_xb(3 downto 0));
            e_ph <= f_mul(e_xa, e_xb(7 downto 4));
            case k_c1 is
                when "000"  => e_xc <= signed("000" & e_xs);
                when "001"  => e_xc <= signed('0' & e_px(16 downto 4));
                when "010"  => e_xc <= signed('0' & e_pb);
                when "011"  => e_xc <= signed('0' & e_py(16 downto 4));
                when "100"  => e_xc <= signed('0' & e_mx(16 downto 4));
                when "101"  => e_xc <= signed('0' & e_my(16 downto 4));
                when "110"  => e_xc <= e_xr;
                when others => e_xc <= not e_xr;
            end case;
            -- k + 2
            v_p  := resize(e_ph, 17) + resize(e_pl(15 downto 4), 17);
            e_xr <= e_xc + resize(v_p(16 downto 4), 14);
            u_cy <= '0';                                                       -- for the bubbles: dye 1's two pushes as they are added to its map place,
            if e_ru1 = '1' and s_ucq(11 downto 8) = "0011" and e_lc(5) = '1' then   -- in eighths of a pixel, round 32 pixels. Across (the list's
                u_vx <= std_logic_vector(v_p(9 downto 2));                          -- word 57 is on its way into u1)
            end if;
            if e_ru1 = '1' and s_ucq(11 downto 8) = "0100" and e_lc(6) = '1' then   -- and down (word 67)
                u_vy <= std_logic_vector(v_p(9 downto 2));
                u_cy <= '1';
            end if;
            e_x1 <= unsigned(e_xr(10 downto 0));
            e_x2 <= e_x1;

            -- finished numbers
            e_vc <= e_xr + signed(s_prq(13 downto 0));
            if u1_cap = "0101" then e_h  <= unsigned(e_xr(10 downto 0)); end if;
            if u1_cap = "0110" then e_nx <= unsigned(not e_xr(10 downto 0)); end if;
            if u1_cap = "0111" then e_ny <= unsigned(not e_xr(10 downto 0)); end if;
            if u2_cap = "0001" then e_cx <= unsigned(e_vc(12 downto 0)); end if;
            if u2_cap = "0010" then e_cy <= unsigned(e_vc(12 downto 0)); end if;
            if u2_cap = "0011" then                                            -- inside the map
                if e_vc(13) = '1' then
                    e_cmx <= (others => '0');
                elsif unsigned(e_vc(12 downto 6)) >= 79 then
                    e_cmx <= to_unsigned(79 * 64, 13);
                else
                    e_cmx <= unsigned(e_vc(12 downto 0));
                end if;
            end if;
            if u2_cap = "0100" then
                if e_vc(13) = '1' then
                    e_cmy <= (others => '0');
                elsif unsigned(e_vc(12 downto 6)) >= 47 then
                    e_cmy <= to_unsigned(47 * 64, 12);
                else
                    e_cmy <= unsigned(e_vc(11 downto 0));
                end if;
            end if;

            -- the walk over the cells
            if u1_cap = "1001" then
                e_px <= e_px + resize(unsigned(s_prq), 17);
            elsif u1_cap = "1100" then
                e_px <= (others => '0');
            end if;
            if u1_cap = "1010" then
                e_mx <= e_mx + resize(unsigned(s_prq), 17);
            elsif u1_cap = "1101" then
                e_mx <= (others => '0');
            end if;
            if u1_cap = "1011" then
                e_pb <= e_px(16 downto 4);
            end if;
            if e_clr = '1' then
                e_py <= (others => '0');
                e_my <= (others => '0');
            else
                if u1_cap = "1100" then e_py <= e_py + resize(unsigned(s_prq), 17); end if;
                if u1_cap = "1101" then e_my <= e_my + resize(unsigned(s_prq), 17); end if;
            end if;

            -- looks
            e_st  <= e_st(5 downto 1) & u1_st;
            v_src := e_src;
            if u1_st = '1' then
                v_src := u1_src;
            end if;
            e_src <= v_src;
            e_sr1 <= v_src(1);
            e_sr2 <= e_sr1;
            e_sr3 <= e_sr2;
            v_bx(0) := e_st(1) or e_st(3);
            v_by(0) := e_st(2) or e_st(3);
            e_ta <= v_src(0) & (e_cy(12 downto 8) + v_by) & (e_cx(12 downto 8) + v_bx);
            e_ma <= f_ma(e_cmy(11 downto 6) + v_by, e_cmx(12 downto 6) + v_bx);
            if e_sr2 = '1' then
                e_r1 <= unsigned(s_mpq);
            else
                e_r1 <= unsigned(s_tlq) & "10";
            end if;
            e_r2 <= e_r1;
            if e_st(3) = '1' then
                if e_src(1) = '1' then e_fx <= e_cmx(5 downto 0) & "00"; else e_fx <= e_cx(7 downto 0); end if;
            end if;
            if e_st(6) = '1' then
                if e_sr3 = '1' then e_fy <= e_cmy(5 downto 0) & "00"; else e_fy <= e_cy(7 downto 0); end if;
            end if;
        end if;
    end process;

    -- A finished cell of the map: in a clock in which the engine isn't reading there, the stored value is read; the new one takes its place only
    -- if it is more than a step (1/256) away, in the next such clock. So the camera's noise doesn't move an edge that lies in a flat place.
    s_mwx <= e_sr1 and (e_st(1) or e_st(2) or e_st(3) or e_st(4));
    s_mis <= (s_twv or s_mrp) and not s_mwx;
    s_mra <= s_twa when s_mwx = '0' else e_ma;
    s_mwe <= s_mwp and not s_mwx;

    p_rmp : process(clk)
    begin
        if rising_edge(clk) then
            if s_mwe = '1' then
                r_mp(to_integer(s_twa)) <= std_logic_vector(s_twd(11 downto 12 - C_PB));
            end if;
            s_mpq <= r_mp(to_integer(s_mra));
        end if;
    end process;

    p_mwr : process(clk)
        variable v_d : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            s_mrv <= s_mis;
            if s_twv = '1' or s_mrp = '1' then
                s_mrp <= s_mwx;
            end if;
            v_d := f_s(s_twd) - f_s(unsigned(s_mpq) & "1000");
            if s_mrv = '1' and v_d(12 downto 4) /= "000000000" and v_d(12 downto 4) /= "111111111" then
                s_mwp <= '1';
            elsif s_mwx = '0' then
                s_mwp <= '0';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Reading the fields back: a quadratic B-spline. Down: with the three rows r0, r1, r2 and t = 0 .. 1 in the row of cells,
    --   slope G = d0 + t (d1 - d0),   twice the value P = r0 + r1 + t (d0 + G)     d0 = r1 - r0, d1 = r2 - r1
    -- one multiplier, for dye 1 at clocks 7 and 10 of a column, for dye 2 four later. bq(k) = k clocks after a column's first.
    ---------------------------------------------------------------------------
    p_rd : process(clk)
        variable v_p : signed(18 downto 0);
    begin
        if rising_edge(clk) then
            bq <= bq(16 downto 1) & '0';
            if s_av(5) = '1' and s_av(6) = '0' then                            -- (two cells of 16 pixels take all the time there is)
                b_arm <= s_bdl(1) or s_bdl(0);
                b_clr <= '1';
                b_h   <= (others => '0');
                b_c   <= (others => '0');
            elsif b_arm = '1' and s_x(2 downto 0) = 0 and s_x(4 downto 3) = s_bdl then
                b_arm <= '0';
                b_h   <= (others => '0');
                b_c   <= (others => '0');
                bq(1) <= '0';
            else
                if b_h = s_nm1 then
                    b_h <= (others => '0');
                    b_c <= b_c + 1;
                else
                    b_h <= b_h + 1;
                end if;
                if bq(7) = '1' and b_arm = '0' then
                    b_clr <= '0';
                end if;
            end if;
            if b_h = 0 then
                bq(1) <= not b_arm;
            end if;
            if s_av(5) = '1' and s_av(6) = '0' then                            -- (none left over from before the line)
                bq <= (others => '0');
            end if;

            f_ra <= (b_sl + b_h(1 downto 0)) & b_h(2) & b_c;
            f_y  <= signed(s_fdq);
            f_y1 <= f_y;
            f_d  <= resize(f_y, 13) - resize(f_y1, 13);
            f_sm <= resize(f_y, 13) + resize(f_y1, 13);
            if bq(5) = '1' or bq(9) = '1' then
                f_d0 <= f_d;
                f_s1 <= f_sm;
            end if;
            if bq(9) = '1' or bq(13) = '1' then
                f_s2 <= f_s1;
            end if;
            if bq(6) = '1' or bq(10) = '1' then
                f_ma1 <= resize(f_d, 15) - resize(f_d0, 15);
            else
                f_ma1 <= resize(f_d0, 15) + resize(f_z, 15);
            end if;
            f_ml <= f_mul(f_ma1, b_t(4 downto 2));
            f_mh <= f_mul(f_ma1, b_t(8 downto 5));
            if bq(7) = '1' or bq(11) = '1' then
                f_zb <= resize(f_d0, 14);
            else
                f_zb <= resize(f_s2, 14);
            end if;
            v_p := resize(f_mh, 19) + resize(f_ml(17 downto 3), 19);
            f_z <= f_zb + resize(v_p(18 downto 4), 14);

            -- slope down: from the column before to the one after
            if bq(9) = '1' or bq(13) = '1' then
                f_dg <= resize(f_z(12 downto 2), 12) - resize(f_g4, 12);
                f_g1 <= f_z(12 downto 2);
                f_g2 <= f_g1;
                f_g3 <= f_g2;
                f_g4 <= f_g3;
            end if;
            -- value: the second difference of three columns
            if bq(12) = '1' or bq(16) = '1' then
                f_dv <= resize(f_z, 15) - resize(f_p2, 15);
                f_p1 <= f_z;
                f_p2 <= f_p1;
            end if;
            if bq(13) = '1' then
                f_ea  <= f_dv - f_dv2;
                f_dga <= f_dg;
            end if;
            if bq(17) = '1' then
                f_eb  <= f_dv - f_dv2;
                f_dgb <= f_dg;
            end if;
            if bq(13) = '1' or bq(17) = '1' then
                f_dv1 <= f_dv;
                f_dv2 <= f_dv1;
            end if;
            if b_clr = '1' then
                f_g1 <= (others => '0'); f_g2 <= (others => '0'); f_g3 <= (others => '0'); f_g4 <= (others => '0');
                f_p1 <= (others => '0'); f_p2 <= (others => '0');
                f_dv1 <= (others => '0'); f_dv2 <= (others => '0');
                f_ea <= (others => '0'); f_eb <= (others => '0'); f_dga <= (others => '0'); f_dgb <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Along the line, dye 1 and dye 2 by turns, a step every two pixels: the slope grows by the second difference, the value by the slope.
    -- It begins with nothing, two cells before the line, and works in whole numbers: nothing can drift.
    ---------------------------------------------------------------------------
    p_wk : process(clk)
        variable v_e : signed(14 downto 0);
        variable v_g : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            if b_h(0) = '0' then
                v_e := f_ea;
                v_g := f_dga;
            else
                v_e := f_eb;
                v_g := f_dgb;
            end if;
            b_s  <= b_s1 + shift_left(resize(v_e, 17), 1);
            b_s1 <= b_s;
            b_g <= b_g1 + resize(v_g, 15);
            b_g1 <= b_g;
            b_v  <= b_v1 + resize(b_s, 21);
            b_v1 <= b_v;
            if b_clr = '1' then
                b_s  <= (others => '0'); b_s1 <= (others => '0');
                b_g <= (others => '0'); b_g1 <= (others => '0');
                b_v  <= (others => '0'); b_v1 <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Distance = value / slope; slope = the larger part + 3/8 of the smaller. The slope is that of two pixels before.
    ---------------------------------------------------------------------------
    p_dst : process(clk)
        type t_rc is array (0 to 63) of unsigned(5 downto 0);
        function f_rc return t_rc is                                           -- (one over the slope's first five bits) x (the width of two pixels)
            variable r : t_rc;
            variable c : real;
        begin
            for i in 0 to 63 loop
                if i < 16 then c := 1.0; elsif i < 32 then c := 1.5; else c := 2.0; end if;
                r(i) := to_unsigned(integer(realmin(63.0, round(32.0 * c * 16.0 / (16.5 + real(i mod 16))))), 6);
            end loop;
            return r;
        end function;
        constant c_rc : t_rc := f_rc;
        variable v_as, v_ag : unsigned(16 downto 0);
        variable v_t  : unsigned(13 downto 0);
        variable v_v  : signed(14 downto 0);
        variable v_p  : signed(17 downto 0);
        variable v_m  : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            v_as := unsigned(b_s) xor (16 downto 0 => b_s(16));
            d_as <= v_as(16 downto 4);
            v_ag := unsigned(resize(b_g, 17)) xor (16 downto 0 => b_g(14));
            if s_vc(1) = '1' and s_il = '1' then
                d_ag <= v_ag(14 downto 2);
            else
                d_ag <= v_ag(13 downto 1);
            end if;
            if d_as > d_ag then
                d_mx <= d_as;
                d_mn <= d_ag;
            else
                d_mx <= d_ag;
                d_mn <= d_as;
            end if;
            d_sl <= resize(d_mx, 14) + resize(d_mn(12 downto 2), 14) + resize(d_mn(12 downto 3), 14);

            -- where its first one is, but never below bit 5
            if    d_sl(13) = '1' then d_sh <= "1000";
            elsif d_sl(12) = '1' then d_sh <= "0111";
            elsif d_sl(11) = '1' then d_sh <= "0110";
            elsif d_sl(10) = '1' then d_sh <= "0101";
            elsif d_sl(9)  = '1' then d_sh <= "0100";
            elsif d_sl(8)  = '1' then d_sh <= "0011";
            elsif d_sl(7)  = '1' then d_sh <= "0010";
            elsif d_sl(6)  = '1' then d_sh <= "0001";
            else                      d_sh <= "0000";
            end if;
            d_sl1 <= d_sl;
            case to_integer(d_sh) is
                when 0      => d_m <= d_sl1(4 downto 1) and (3 downto 0 => d_sl1(5));
                when 1      => d_m <= d_sl1(5 downto 2);
                when 2      => d_m <= d_sl1(6 downto 3);
                when 3      => d_m <= d_sl1(7 downto 4);
                when 4      => d_m <= d_sl1(8 downto 5);
                when 5      => d_m <= d_sl1(9 downto 6);
                when 6      => d_m <= d_sl1(10 downto 7);
                when 7      => d_m <= d_sl1(11 downto 8);
                when others => d_m <= d_sl1(12 downto 9);
            end case;
            case s_vc is
                when "00"   => d_r <= c_rc(to_integer("00" & d_m));
                when "01"   => d_r <= c_rc(to_integer("01" & d_m));
                when others => d_r <= c_rc(to_integer("10" & d_m));
            end case;

            -- the value, shifted down as far
            v_v := b_v1(20 downto 6);
            case d_sh(3 downto 2) is
                when "00"   => d_v1 <= v_v;
                when "01"   => d_v1 <= resize(v_v(14 downto 4), 15);
                when others => d_v1 <= resize(v_v(14 downto 8), 15);
            end case;
            d_sh1 <= d_sh;
            case d_sh1(1 downto 0) is
                when "00"   => d_v2 <= d_v1;
                when "01"   => d_v2 <= resize(d_v1(14 downto 1), 15);
                when "10"   => d_v2 <= resize(d_v1(14 downto 2), 15);
                when others => d_v2 <= resize(d_v1(14 downto 3), 15);
            end case;
            if d_v2(14 downto 10) = "00000" or d_v2(14 downto 10) = "11111" then
                v_m := d_v2(10 downto 0);
            else
                v_m := d_v2(14) & (9 downto 0 => not d_v2(14));
            end if;
            d_pl <= f_mul(v_m, d_r(2 downto 0));
            d_ph <= f_mul(v_m, d_r(5 downto 3));
            v_p  := resize(d_pl, 18) + shift_left(resize(d_ph, 18), 3);
            if v_p(17 downto 14) = "0000" or v_p(17 downto 14) = "1111" then
                d_i0 <= v_p(14 downto 5);
            else
                d_i0 <= v_p(17) & (8 downto 0 => not v_p(17));
            end if;
            d_i1 <= d_i0;
            d_i2 <= d_i1;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The oil's push, for the bubbles. Dye 1's two pushes together (the product that is added to its place in the map: 1/64 of a cell of the
    -- map, which is 3/8 of a pixel of a 1080-line picture; the bubbles take it as half a pixel, and kept are eight bits from a quarter of
    -- that up, so the push round 32 of the bubbles' pixels) at 16 x 16 places, 128 pixels apart across and 64 down. The row of the
    -- fields that stands for a row of places is the last one made before the picture reaches that row of bubbles, so no bubble's push changes
    -- while it is drawn: with A = hc (r - 1) - 1 for row r (hc = a row's lines) it is the row at which A passes a multiple of 64. Of that row's
    -- cells the last one in a place stays. Place 0 across is never written (it lies left of the picture).
    ---------------------------------------------------------------------------
    p_rdv : process(clk)
    begin
        if rising_edge(clk) then
            if u_we = '1' then
                r_dv(to_integer(u_wa)) <= u_vy & u_vx;
            end if;
            s_dvq <= r_dv(to_integer(u_ra));
        end if;
    end process;

    p_dv : process(clk)
        variable v_a : unsigned(10 downto 0);
        variable v_e : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            v_a := u_a + resize(s_hc, 11);
            if e_run = '1' and e_ru1 = '0' then                                -- a row begins
                if e_clr = '1' then                                            -- (the first one, above the picture)
                    u_a  <= "11111" & not s_hc;
                    u_sr <= '0';
                else
                    u_a  <= v_a;
                    u_sr <= (v_a(6) xor u_a(6)) and not v_a(10);               -- (bit 10: before the first place, or beyond the sixteenth)
                end if;
            end if;
            v_e := e_col;
            if s_vc = "01" then                                                -- (720p: the cells are 18 wide, not 16)
                v_e := e_col + resize(e_col(6 downto 3), 7);
            end if;
            u_wa <= u_a(9 downto 6) & (v_e(6 downto 3) + 1);
            u_we <= '0';
            if u_cy = '1' and u_sr = '1' and v_e(6 downto 3) /= "1111" then
                u_we <= '1';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Bubbles. Two layers of square cells, 64 and 128 pixels of a 1080-line picture, one bubble a cell or none (f_bub, by the cell's number and
    -- by how many lives the cell has had). All lengths in u = 1/256 of a cell. Both layers share everything and take turns, a pixel each:
    -- E = (x x + y y - r r) / 4 runs along the line by two sums from what it is at the cell's left edge; that is worked out in fifteen
    -- clocks after the edge (z(n) = n clocks after it). The big layer's edges lie 32 pixels off the small one's (16 clocks at SD).
    --   where    its place in the cell (the table) less the oil's push at the place (p_dv), several times over: round the cell for the small
    --            ones, to and fro for the large ones
    --   how big  the table's radius, but never more than there is room to the nearer wall of the cell, and at the two ends of its life never
    --            more than the time leaves. So it is nothing when it meets a wall and grows again from the other side, and nothing when its
    --            life ends and the cell takes the next bubble of the table
    --   E / r, the distance to its ring, is a shift and one of four factors, by what r r is now; the same for the spot of light, a circle of
    --   half the radius, 0.375 r up and to the left
    ---------------------------------------------------------------------------
    p_bub : process(clk)
        variable v_n  : unsigned(12 downto 0);
        variable v_l, v_ed : std_logic;
        variable v_cx, v_cy, v_s7, v_rv : unsigned(6 downto 0);
        variable v_lc, v_lr : unsigned(3 downto 0);
        variable v_ph : unsigned(9 downto 0);
        variable v_tr : unsigned(8 downto 0);
        variable v_hx, v_hy, v_px, v_py, v_fy, v_ay, v_ax, v_r : unsigned(7 downto 0);
        variable v_dy : signed(8 downto 0);
        variable v_bx, v_by : unsigned(6 downto 0);
        variable v_x  : unsigned(3 downto 0);
        variable v_t  : signed(7 downto 0);
        variable v_lt : unsigned(6 downto 0);
        variable v_op : unsigned(15 downto 0);
        variable v_c4 : std_logic_vector(3 downto 0);
        variable v_km : std_logic_vector(2 downto 0);
        variable v_ws : unsigned(1 downto 0);
        variable v_sc : std_logic_vector(1 downto 0);
        variable v_fd : std_logic;
        variable v_tx, v_ty : signed(6 downto 0);
        variable v_m  : unsigned(10 downto 0);
        variable v_ks, v_kb : signed(11 downto 0);
        variable v_b  : unsigned(13 downto 0);
        variable v_i, v_k : signed(11 downto 0);
        variable v_s  : signed(9 downto 0);
        variable v_g  : unsigned(6 downto 0);
        variable v_w  : std_logic_vector(1 downto 0);
        variable v_wv : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            -- where: quarters of a pixel across, eighths down. The cells stand still
            v_n  := q_x + resize(s_vstep & '0', 13);
            z    <= z(13 downto 1) & '0';
            v_l  := z_l;
            v_ed := '0';
            if s_fld = '1' then
                q_y <= (others => '0');
            elsif s_av(5) = '1' and s_av(6) = '0' then
                q_y <= q_y + resize(s_vst, 14);
            end if;
            if s_av(6) = '1' and s_av(7) = '0' then
                q_x <= to_unsigned(252, 13);                                   -- (the small layer's first cell begins left of the picture, the big
                                                                               -- layer's some 25 pixels in)
            else
                q_x <= v_n;
                if v_n(8) /= q_x(8) then
                    v_ed := '1';
                    v_l  := '1';
                elsif v_n(8 downto 7) = "11" and q_x(8 downto 7) = "10" then
                    v_ed := '1';
                    v_l  := '0';
                end if;
            end if;
            z_l <= v_l;
            -- the cell's number; its place among the oil's pushes: the 128 pixels it lies in (a big cell: mostly in), the 64 lines (a big cell:
            -- its upper ones), the last row twice
            if v_l = '1' then
                v_cx := "10" & v_n(12 downto 8);
                v_cy := "00" & q_y(13 downto 9);
                v_lc := v_n(12 downto 9);
                v_lr := q_y(12 downto 9);
                if v_n(12 downto 9) = "0000" then
                    v_lc := "0001";
                end if;
            else
                v_cx := "000" & v_n(12 downto 9);
                v_cy := "000" & q_y(13 downto 10);
                v_lc := v_n(12 downto 9) + 1;
                v_lr := q_y(12 downto 10) & '0';
            end if;
            if q_y(13) = '1' then
                v_lr := "1111";
            end if;

            -- z(1): the cell's life, 512 counts of the bubbles' clock (about 11 s at Init). Time and the cell's number turned round: the upper
            -- bits count its lives and three of them go into the number that picks the bubble, the lower nine are how far this life is; its
            -- first and last eighth are its ends (z_tl: 127 at the very end)
            if z(1) = '1' then
                for i in 0 to 6 loop
                    v_rv(i) := z_ix(6 - i);
                end loop;
                v_s7 := s_by(12 downto 6) + v_rv;
                z_ix(6 downto 4) <= z_ix(6 downto 4) + v_s7(5 downto 3);
                v_ph := v_s7(2 downto 0) & s_by(5 downto 0) & '0';
                if v_ph(9) = '1' then
                    v_tr := v_ph(8 downto 0);
                else
                    v_tr := not v_ph(8 downto 0);
                end if;
                if v_tr(8 downto 7) = "11" then
                    z_tl <= v_tr(6 downto 0);
                else
                    z_tl <= (others => '0');
                end if;
            end if;
            if v_ed = '1' then
                z(1) <= '1';
                z_rh <= v_n(2 downto 0);                                       -- how far beyond the edge this pixel lies, and whether the layer's turn
                z_mm <= not (q_ph xor v_l);                                    -- comes only a pixel later (fifteen clocks from here)
                z_ix <= v_cx + v_cy + shift_left(v_cy, 3);
                u_ra <= v_lr & v_lc;
            end if;

            -- the bubble's two words (from the processor's memory, each in the first free clock of two) and the oil's push
            c_bz1 <= c_bz;
            if (z(3) = '1' or z(4) = '1') and c_bz1 = '0' then z_w0 <= s_pmq; end if;
            if (z(5) = '1' or z(6) = '1') and c_bz1 = '0' then z_w1 <= s_pmq; end if;
            if z(2) = '1' then z_d <= s_dvq; end if;

            -- its middle: the table's less the push, round the cell. The push comes in eighths of a pixel and only as what is left of it
            -- round 32 pixels (the oil creeps, and at full Heat by hundreds of pixels: a bubble takes it several times over). The small ones
            -- go four pixels for each of the push, or two (5.3 or 2.7 times as far as the oil itself, see p_dv), and on round their cell:
            -- the walls make them nothing on the way out and they grow again on the other side. The large ones have no room for that: for them the push is folded, so they go to and fro (up to 8, 16
            -- or 32 pixels from their place) and never jump. From z(6)
            v_hx := unsigned(z_w0(15 downto 11)) & "100";
            v_hy := unsigned(z_w0(10 downto 6)) & "100";
            v_km := z_l & z_w0(5 downto 4);
            case v_km is                                                       -- small cells (u = a quarter pixel), then big ones (a half)
                when "100"  => v_sc := "00";                                   --   radius  4 ..  6: x 4, round the cell
                when "101"  => v_sc := "01";                                   --           8 .. 12: x 2, round the cell
                when "000"  => v_sc := "01";                                   --           8 .. 12: x 4, round the cell
                when "001"  => v_sc := "10";                                   --          16 .. 24: x 4, to and fro 32
                when others => v_sc := "11";                                   --          16 .. 24 (small cells): to and fro 8; 32 .. 48: 16
            end case;
            v_fd := z_d(7) xor z_d(6);
            v_tx := signed(z_d(7) & (z_d(5 downto 0) xor (5 downto 0 => v_fd)));
            v_fd := z_d(15) xor z_d(14);
            v_ty := signed(z_d(15) & (z_d(13 downto 8) xor (5 downto 0 => v_fd)));
            case v_sc is
                when "00"   => v_px := unsigned(z_d(6 downto 0)) & '0';        v_py := unsigned(z_d(14 downto 8)) & '0';
                when "01"   => v_px := unsigned(z_d(7 downto 0));              v_py := unsigned(z_d(15 downto 8));
                when "10"   => v_px := unsigned(resize(v_tx, 8));              v_py := unsigned(resize(v_ty, 8));
                when others => v_px := unsigned(resize(v_tx(6 downto 1), 8));  v_py := unsigned(resize(v_ty(6 downto 1), 8));
            end case;
            z_cx <= v_hx - v_px;
            z_cy <= v_hy - v_py;

            -- its room: the way to the nearer wall. From z(7)
            v_bx := z_cx(6 downto 0) xor (6 downto 0 => z_cx(7));
            v_by := z_cy(6 downto 0) xor (6 downto 0 => z_cy(7));
            if v_bx < v_by then
                z_rm <= v_bx;
            else
                z_rm <= v_by;
            end if;
            -- how big: its own radius, or less: the room less 6 u, and at the ends of its life what the time leaves (all of it .. nothing over
            -- an eighth of the life). From z(8)
            v_t := f_s(z_rm) - 6;
            if v_t(7) = '1' then
                v_t := (others => '0');
            end if;
            v_lt := not z_tl;
            case z_w0(5 downto 4) is
                when "00"   => v_lt := "00" & v_lt(6 downto 2);
                when "01"   => v_lt := '0' & v_lt(6 downto 1);
                when others => null;
            end case;
            if unsigned(v_t(6 downto 0)) < v_lt then
                v_lt := unsigned(v_t(6 downto 0));
            end if;
            if unsigned(z_w1(15 downto 9)) < v_lt then
                v_lt := unsigned(z_w1(15 downto 9));
            end if;
            z_mr <= v_lt;
            -- what r r / 4 is now (z_r2, from z(12)) says how to divide by r and where the spot lies: r = 16 u x 2^k x 1 .. 2, the 1 .. 2 in
            -- four steps. Under 8 u it is no bubble. From z(13)
            z_of <= '0';
            if z_r2(11 downto 4) = "00000000" then
                z_of <= '1';
            end if;
            if    z_r2(11) = '1' then v_c4 := "111" & z_r2(10);
            elsif z_r2(10) = '1' then v_c4 := "110" & z_r2(9);
            elsif z_r2(9)  = '1' then v_c4 := "101" & z_r2(8);
            elsif z_r2(8)  = '1' then v_c4 := "100" & z_r2(7);
            elsif z_r2(7)  = '1' then v_c4 := "011" & z_r2(6);
            elsif z_r2(6)  = '1' then v_c4 := "010" & z_r2(5);
            elsif z_r2(5)  = '1' then v_c4 := "001" & z_r2(4);
            else                      v_c4 := "000" & z_r2(3);
            end if;
            z_mu <= v_c4(1 downto 0);
            if z_l = '1' then                                                  -- (a small cell's u is a quarter pixel, a big one's a half)
                z_sh <= resize(unsigned(v_c4(3 downto 2)), 3) + 1;
            else
                z_sh <= resize(unsigned(v_c4(3 downto 2)), 3);
            end if;
            case v_c4(3 downto 2) is
                when "11"   => v_ws := "10";
                when "10"   => v_ws := "01";
                when others => v_ws := "00";
            end case;
            if z_l = '0' then
                v_ws := v_ws + 1;
            end if;
            z_ws <= std_logic_vector(v_ws);
            case v_c4 is                                                       -- the spot: 1.375 r + 15; none in the smallest
                when "0100" => v_r := to_unsigned(39, 8);
                when "0101" => v_r := to_unsigned(44, 8);
                when "0110" => v_r := to_unsigned(50, 8);
                when "0111" => v_r := to_unsigned(56, 8);
                when "1000" => v_r := to_unsigned(64, 8);
                when "1001" => v_r := to_unsigned(73, 8);
                when "1010" => v_r := to_unsigned(84, 8);
                when "1011" => v_r := to_unsigned(97, 8);
                when "1100" => v_r := to_unsigned(113, 8);
                when "1101" => v_r := to_unsigned(131, 8);
                when "1110" => v_r := to_unsigned(153, 8);
                when "1111" => v_r := to_unsigned(179, 8);
                when others => v_r := to_unsigned(255, 8);
            end case;
            z_vr <= v_r;

            -- down: this line in the cell, from its middle
            if z_l = '1' then v_fy := q_y(8 downto 1); else v_fy := q_y(9 downto 2); end if;
            v_dy := f_s(v_fy) - f_s(z_cy);
            v_ay := unsigned(v_dy(7 downto 0)) xor (7 downto 0 => v_dy(8));
            z_ds <= v_dy;
            -- across: X = where the first pixel lies in the cell, so that a bubble glides instead of stepping from pixel to pixel
            v_x  := resize(z_rh, 4);
            if z_mm = '1' then v_x := v_x + resize(s_vstep & '0', 4); end if;
            if z_l = '1' then z_x <= v_x; else z_x <= '0' & v_x(3 downto 1); end if;
            z_wx <= resize(z_cx, 9) + resize(not z_x, 9);                      -- middle - X + 15
            v_ax := z_cx - resize(z_x, 8);                                     -- middle - X
            -- y x y, r x r, then (middle - X) squared, each in two halves round one multiplier: (y y + x x - r r) / 4 is there at z(14), and
            -- r r / 4 by itself at z(12)
            if z(6) = '1' then
                z_dy <= signed("00" & v_ay);
                z_nb <= v_ay(3 downto 0);
            elsif z(7) = '1' then
                z_nb <= v_ay(7 downto 4);
            elsif z(8) = '1' then
                z_dy <= signed("000" & z_mr);
                z_nb <= z_mr(3 downto 0);
            elsif z(9) = '1' then
                z_nb <= '0' & z_mr(6 downto 4);
            elsif z(10) = '1' then
                z_dy <= signed("00" & v_ax);
                z_nb <= v_ax(3 downto 0);
            elsif z(11) = '1' then
                z_nb <= v_ax(7 downto 4);
            end if;
            z_p  <= f_mul(z_dy, z_nb);
            if z(8) = '1' or z(10) = '1' or z(12) = '1' then
                v_op := resize(unsigned(z_p(11 downto 2)), 16);
            else
                v_op := "00" & unsigned(z_p(11 downto 0)) & "00";
            end if;
            if z(7) = '1' then
                z_acc <= (others => '0');
            elsif z(10) = '1' or z(11) = '1' then
                z_acc <= z_acc - v_op;
            elsif z(8) = '1' or z(9) = '1' or z(12) = '1' or z(13) = '1' then
                z_acc <= z_acc + v_op;
            end if;
            if z(10) = '1' then
                z_r2 <= v_op(11 downto 0);
            elsif z(11) = '1' then
                z_r2 <= z_r2 + v_op(11 downto 0);
            end if;
            if s_vc(1) = '1' then v_m := z_wx & "00"; else v_m := '0' & z_wx & '0'; end if;
            if s_vc = "01" then v_m := v_m + z_wx; end if;
            z_m  <= v_m;
            case s_vc is                                                       -- the steps' own part, and the 15 taken back
                when "00"   => v_k := to_signed(16, 12); v_ks := to_signed(76, 12);  v_kb := to_signed(34, 12);
                when "01"   => v_k := to_signed(36, 12); v_ks := to_signed(126, 12); v_kb := to_signed(54, 12);
                when others => v_k := to_signed(64, 12); v_ks := to_signed(184, 12); v_kb := to_signed(76, 12);
            end case;
            if z_l = '1' then
                z_i0 <= v_ks - signed(z_m & '0');
            else
                z_i0 <= v_kb - signed('0' & z_m);
            end if;
            z_s <= '0';
            if unsigned(z_w0(3 downto 0)) < s_nb then
                z_s <= '1';
            end if;
            z_c1 <= resize(z_ds, 10) - f_s(z_wx);                              -- the spot: y - middle across + 1.375 r
            z_c  <= z_c1 + resize(f_s(z_vr), 10);

            -- along the line: the small layer in odd clocks, the big one in even ones
            q_ph <= not q_ph;
            if s_av(6) = '1' and s_av(7) = '0' then
                q_ph <= '0';
            end if;
            if z(14) = '1' then
                z_ld <= '1';
            elsif z_ld = '1' and q_ph = z_l then
                z_ld <= '0';
            end if;
            if q_ph = '1' then
                v_i := shift_left(v_k, 1);
                v_s := signed(resize(s_vstep & "00", 10));
            else
                v_i := shift_right(v_k, 1);
                v_s := signed(resize(s_vstep & '0', 10));
            end if;
            if z_ld = '1' and q_ph = z_l then
                q_e <= signed(z_acc);
                q_i <= z_i0;
                q_s <= z_c;
                if z_l = '1' then
                    q_a1    <= std_logic_vector(z_sh) & z_mu & z_ws & z_w1(3 downto 2);
                    q_on(1) <= z_s and not z_of;
                else
                    q_a0    <= std_logic_vector(z_sh) & z_mu & z_ws & z_w1(3 downto 2);
                    q_on(0) <= z_s and not z_of;
                end if;
            else
                q_e <= q_e1 + resize(q_i1, 16);
                q_i <= q_i1 + v_i;
                q_s <= q_s1 + v_s;
            end if;
            q_e1 <= q_e;
            q_i1 <= q_i;
            q_s1 <= q_s;
            if s_av(5) = '1' and s_av(6) = '0' then                            -- a new line begins with nothing
                z    <= (others => '0');
                z_ld <= '0';
                q_on <= "00";
            end if;

            -- the distance to the ring in quarters of a pixel: E / r as a shift, then a factor (7/8, 3/4, 5/8, 9/16)
            q_ab <= unsigned(q_e(14 downto 1)) xor (13 downto 0 => q_e(15));
            q_in <= q_e(15);
            q_p  <= signed(resize(unsigned(q_s), 11) + resize(unsigned(q_s(8 downto 0)) & '0', 11));  -- the spot: 0.375 of (x + y + 1.375 r)
            if q_ph = '0' then                                                 -- q_e is the small layer's
                q_at <= q_a1;
                q_o  <= q_on(1);
            else
                q_at <= q_a0;
                q_o  <= q_on(0);
            end if;
            case q_at(8 downto 6) is
                when "000"  => v_b := q_ab;
                when "001"  => v_b := shift_right(q_ab, 1);
                when "010"  => v_b := shift_right(q_ab, 2);
                when "011"  => v_b := shift_right(q_ab, 3);
                when others => v_b := shift_right(q_ab, 4);
            end case;
            if v_b(13 downto 7) /= 0 then v_g := (others => '1'); else v_g := v_b(6 downto 0); end if;
            q_g  <= v_g;
            q_a2 <= q_at;
            q_i2 <= q_in;
            q_o2 <= q_o;
            if q_ph = '1' then                                                 -- q_p is the small layer's
                q_pl <= resize(q_p(10 downto 3), 10);
            else
                q_pl <= resize(q_p(10 downto 2), 10);
            end if;
            case q_a2(5 downto 4) is
                when "00"   => v_g := q_g - ("000" & q_g(6 downto 3));
                when "01"   => v_g := q_g - ("00" & q_g(6 downto 2));
                when "10"   => v_g := ('0' & q_g(6 downto 1)) + ("000" & q_g(6 downto 3));
                when others => v_g := ('0' & q_g(6 downto 1)) + ("0000" & q_g(6 downto 4));
            end case;
            q_g3 <= v_g;
            q_i3 <= q_i2;
            q_o3 <= q_o2;
            q_t3 <= q_a2(1 downto 0);
            q_w  <= resize(f_s(v_g), 10) - q_pl;
            q_ws <= unsigned(q_a2(3 downto 2));
            v_wv := shift_right(unsigned(q_w(8 downto 0)), to_integer(q_ws));
            if q_w(9) = '1' then
                v_w := "00";
            elsif v_wv(8 downto 2) /= 0 then
                v_w := "11";
            else
                v_w := std_logic_vector(v_wv(1 downto 0));
            end if;
            if q_ph = '1' then                                                 -- the small one is kept for a clock
                n_g <= q_g3(5 downto 0) or (5 downto 0 => q_g3(6)); n_i <= q_i3; n_o <= q_o3; n_t <= q_t3; n_w <= v_w;
            else                                                               -- the small one lies in front; elsewhere the nearer ring
                if n_o = '1' and (n_i = '1' or q_o3 = '0' or n_g < q_g3) then
                    k_mg <= n_g;
                    k_on <= '1';
                else
                    k_mg <= q_g3(5 downto 0) or (5 downto 0 => q_g3(6));
                    k_on <= q_o3;
                end if;
                if n_o = '1' and n_i = '1' then
                    k_in <= '1';
                    k_tn <= n_t;
                    k_w  <= n_w;
                else
                    k_in <= q_i3 and q_o3;
                    k_tn <= q_t3;
                    k_w  <= v_w;
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The lamp: 1.25 in the middle, 0.58 in the corners, as a logarithm a parabola (32 a factor of two; here in quarters of that). Across: two sums,
    -- a step every eight pixels. Down: from the row count of the map, which is the height in any timing.
    ---------------------------------------------------------------------------
    p_lmp : process(clk)
        type t_sq is array (0 to 63) of unsigned(6 downto 0);
        function f_sq return t_sq is
            variable r : t_sq;
        begin
            for i in 0 to 63 loop
                r(i) := to_unsigned(integer(realmin(127.0, round(281.6 * real(i * i) / 8100.0))), 7);
            end loop;
            return r;
        end function;
        constant c_sq : t_sq := f_sq;
        variable v_d  : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            if s_x = 59 then                                                   -- (pixel 0's colour is that of a pair: two clocks early)
                h_a <= to_signed(74400, 18);
                h_b <= s_lb;
            elsif s_x(2 downto 0) = 3 then
                h_a <= h_a + resize(h_b, 18);
                h_b <= h_b + f_s(s_lc);
            end if;
            v_d  := f_s(k_fy(21 downto 13)) + to_signed(-180, 10);
            h_y  <= unsigned(v_d(7 downto 2)) xor (5 downto 0 => v_d(9));
            h_ly <= c_sq(to_integer(h_y));
            h_l  <= resize(unsigned(h_a(16 downto 10)), 8) + resize(h_ly, 8);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The picture underneath: read up to 24 pixels to the side, by the slope of dye 1 and the heat. i_ra at C_E - 12
    ---------------------------------------------------------------------------
    p_rpi : process(clk)
    begin
        if rising_edge(clk) then
            r_pi(to_integer(s_wp)) <= std_logic_vector(y7_y) & s_ccw & s_par;
            s_piq <= r_pi(to_integer(i_ra));
        end if;
    end process;
    s_ccw <= s3_u(8 downto 2) when s_par = '0' else s3_v(8 downto 2);

    p_pic : process(clk)
        variable v_p : signed(15 downto 0);
        variable v_ra : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            if b_h(0) = '1' then                                               -- (b_s is dye 1's)
                if b_s(16 downto 13) = "0000" or b_s(16 downto 13) = "1111" then
                    i_sd <= b_s(13 downto 7);
                else
                    i_sd <= b_s(16) & (5 downto 0 => not b_s(16));
                end if;
            end if;
            i_sl <= f_mul(i_sd, s_sh);
            i_sf <= i_sl(10 downto 5);
            if s_x(10 downto 7) = 0 and s_x(6 downto 5) /= "11" and i_sl(10) = '1' then    -- not beyond the line's start
                i_sf <= (others => '0');
            end if;
            i_wr <= s_wp + ("1100" & not s_x(0) & "010");                      -- light is read in even clocks; colour, which has less way
            v_ra := i_wr + unsigned(resize(i_sf, 8));                          -- before it here and behind, in odd ones, 8 pixels back,
            i_ra <= v_ra(7 downto 1) & (v_ra(0) xor (not s_x(0) and s_x(1)));  -- Cb and Cr by turns
            i_q  <= s_piq;                                                     -- C_E - 10
            if s_x(0) = '0' then
                i_pl <= resize(f_mul(f_s(unsigned(i_q(15 downto 8))), s_g1(2 downto 0)), 13);
                i_ph <= resize(f_mul(f_s(unsigned(i_q(15 downto 8))), s_g1(6 downto 3)), 13);
            elsif i_q(0) = '0' then
                i_u <= signed(i_q(7 downto 1));
            else
                i_v <= signed(i_q(7 downto 1));
            end if;
            v_p  := shift_left(resize(i_ph, 16), 3) + resize(i_pl, 16);
            i_f  <= unsigned(v_p(14 downto 6)) + resize(s_go, 11);             -- C_E - 8
            m_lp <= i_f - h_l;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Colour. d_a, d_b at C_E - 12: each dye's distance is there every other pixel, between them their mean. Then: in which dyes and how deep
    -- (m_pa), the nearest edge (m_ra); its factor, the lamp's and the picture's added up (m_ix); the shoulder; light and colour times that.
    ---------------------------------------------------------------------------
    p_rrm : process(clk)
    begin
        if rising_edge(clk) then
            s_rmq <= r_rm(to_integer(m_ra));
        end if;
    end process;

    p_rtn : process(clk)
    begin
        if rising_edge(clk) then
            s_tnq <= r_tn(to_integer(m_ix));
        end if;
    end process;

    p_rpl : process(clk)
    begin
        if rising_edge(clk) then
            if t_pl = '1' then
                r_pl(to_integer(s_ta(7 downto 0))) <= s_py & s_pu & std_logic_vector(c_a(8 downto 4));
            end if;
            s_plq <= r_pl(to_integer(m_pa4));
        end if;
    end process;

    m_w4 <= unsigned(m_wd(11 downto 10));

    p_col : process(clk)
        variable v_mn : signed(10 downto 0);
        variable v_d  : unsigned(1 downto 0);
        variable v_a, v_b : unsigned(5 downto 0);
        variable v_mg : unsigned(8 downto 0);
        variable v_s  : std_logic;
        variable v_sm : unsigned(10 downto 0);
        variable v_y  : unsigned(14 downto 0);
        variable v_c  : signed(12 downto 0);
        variable v_c5 : signed(4 downto 0);
        variable v_cc : signed(9 downto 0);
        variable v_o  : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            -- C_E - 12
            v_mn := resize(d_i0, 11) + resize(d_i2, 11);
            if b_h(0) = s_sw(2) then                                           -- (S9: the dyes change places)
                d_a <= d_i1;
                d_b <= v_mn(10 downto 1);
            else
                d_a <= v_mn(10 downto 1);
                d_b <= d_i1;
            end if;
            -- C_E - 11: in steps of 16 pixels, the last one scattered over 2 x 2
            v_d  := (s_x(0) xor s_ln(0)) & s_ln(0);
            d_aa <= unsigned(d_a(8 downto 0)) xor (8 downto 0 => d_a(9));
            d_ab <= unsigned(d_b(8 downto 0)) xor (8 downto 0 => d_b(9));
            d_sa <= not d_a(9);
            d_sb <= not d_b(9);
            v_a  := resize(unsigned(d_a(8 downto 4)), 6) + v_d;
            v_b  := resize(unsigned(d_b(8 downto 4)), 6) + v_d;
            d_ca <= '1' & (v_a(4 downto 2) or (2 downto 0 => v_a(5)));
            d_cb <= '1' & (v_b(4 downto 2) or (2 downto 0 => v_b(5)));
            if d_a(9) = '1' then d_ca <= "0000"; end if;
            if d_b(9) = '1' then d_cb <= "0000"; end if;
            -- C_E - 10
            if d_aa < d_ab then
                v_mg := d_aa;
                d_sg <= d_sa;
            else
                v_mg := d_ab;
                d_sg <= d_sb;
            end if;
            if v_mg(8 downto 6) /= 0 then d_mg <= (others => '1'); else d_mg <= v_mg(5 downto 0); end if;
            d_ca1 <= d_ca;
            d_cb1 <= d_cb;
            -- C_E - 9: a bubble's ring if that is nearer; inside a bubble its own colours
            if k_on = '1' and k_mg < d_mg then
                m_ra <= s_sw(1) & '1' & k_in & k_mg;
            else
                m_ra <= s_sw(1) & '0' & d_sg & d_mg;
            end if;
            if k_on = '1' and k_in = '1' then
                m_pa <= '0' & unsigned(k_tn) & d_ca1(3) & d_cb1(3) & unsigned(k_w) & '0';
            else
                m_pa <= d_ca1 & d_cb1;
            end if;
            m_pa1 <= m_pa;
            m_pa2 <= m_pa1;
            m_pa3 <= m_pa2;
            m_pa4 <= m_pa3;                                                    -- C_E - 5
            -- C_E - 7
            m_rm <= unsigned(s_rmq);
            -- C_E - 6, C_E - 5
            m_sm <= m_lp - (m_rm(7 downto 2) & '0' & v_d);
            if m_sm(10) = '1' then
                m_ix <= (others => '1');
            else
                m_ix <= m_sm(9 downto 2);
            end if;
            m_wd <= m_wd(9 downto 0) & std_logic_vector(m_rm(1 downto 0));
            -- C_E - 4, C_E - 3
            m_pc <= s_plq;
            m_hy <= unsigned(s_tnq(15 downto 8));
            m_hc <= unsigned(s_tnq(7 downto 0));
            -- C_E - 2
            m_yl <= resize(f_mul(f_s(unsigned(m_pc(15 downto 10))), m_hy(3 downto 0)), 11);
            m_yh <= resize(f_mul(f_s(unsigned(m_pc(15 downto 10))), m_hy(7 downto 4)), 11);
            if s_x(0) = '0' then
                v_c5 := signed(m_pc(9 downto 5));
                m_cv <= signed(m_pc(4 downto 0));
                i_c  <= f_mul(i_u, s_gc);
            else
                v_c5 := m_cv;
                i_c  <= f_mul(i_v, s_gc);
            end if;
            m_cl <= f_mul(v_c5, m_hc(3 downto 0));
            m_ch <= f_mul(v_c5, m_hc(7 downto 4));
            -- C_E - 1
            v_y  := unsigned(shift_left(resize(m_yh, 15), 4) + resize(m_yl, 15));
            if v_y(14 downto 13) /= "00" then
                m_y <= (others => '1');
            else
                m_y <= v_y(12 downto 3);
            end if;
            v_c  := shift_left(resize(m_ch, 13), 4) + resize(m_cl, 13);
            m_cc <= v_c(12 downto 2) + resize(i_c(9 downto 1), 11);
            -- C_E: Cb and Cr of two pixels together
            if (m_cc(10 downto 9) = "00" and m_cc(8 downto 6) /= "111") or (m_cc(10 downto 9) = "11" and m_cc(8 downto 6) /= "000") then
                v_cc := m_cc(9 downto 0);
            else
                v_cc := m_cc(10) & (3 downto 1 => not m_cc(10)) & (5 downto 0 => m_cc(10));    -- +-448
            end if;
            if s_x(0) = '0' then
                m_ca <= v_cc;
            else
                s_eu <= m_ca;
                s_ev <= v_cc;
            end if;
            v_o := resize(m_y, 11) + (m_w4 & m_w4 & "00");
            if v_o(10) = '1' then
                m_ye <= (others => '1');
            else
                m_ye <= v_o(9 downto 0);
            end if;
            s_ey <= m_ye;                                                      -- (beside the colour of its pair)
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
