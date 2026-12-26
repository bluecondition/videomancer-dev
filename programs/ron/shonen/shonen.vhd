-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Shonen
-- Author:              czartroniks
--
-- The camera as a page of manga: inked outlines, solid blacks, dots for shade, slanted panels, and lines of force that rush at the middle.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch (U / V swapped here: inside, U is Cb and V is Cr), source, field start s_fld, counters
--   p_osc     the built-in picture for S11 = Osc
--   p_cpu     a tiny processor: once a field the knobs and levels, once a line the numbers of the next line. Its program is in this file, in
--             the lines that start with "--|"; the table r_pm below them is made from those lines. p_reg = what it hands out
--   p_tba     the line table r_tb: numbers of the line and of the panels, fetched step by step (t_st)
--   p_ring, p_rsh   two rings in block RAM carry avid, syncs and what the last stages need
--   p_col     the live picture in columns of 4 units: camera strength, two running averages down the screen (r_st)
--   p_scn     the program's own scene: a sphere over a horizon
--   p_get     the columns read back: slope across, slope down, levelled light
--   p_plc, p_wlk    the place on the page, the distance to the nearest border; from panel to panel along the line
--   p_pos     the place in the scene that a panel shows here
--   p_cel, p_cch    cells of 16 x 12 units (light) and 64 x 36 units (colour); p_rrb: they wait in r_rb
--   p_cpy     carries a finished row into the store: r_s0 .. r_s2 light, 128 x 90 cells of 4 bits; r_cu, r_cv colour, 30 x 30 of 4 + 4
--   p_fet, p_ver    the store read at any place and size as a quadratic B-spline: down the screen
--   p_lin     along the line: brightness and its two slopes, for the kept picture and for the live one
--   p_ink     solid black, outlines, dots
--   p_cfe     Colour Page: the kept colours, cut into flat steps
--   p_cor, p_frc    lines of force: angle and distance from the panel's middle (CORDIC), a random word a wedge; speed lines
--   p_mix     ink and paper; p_nws: the fibres of the cheap paper
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.
-- Lengths are in units: 1080-line pixels. A pixel is 2, 3 or 4 half units (1080 / 720 / SD); SD shows the middle 1440 units.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture shonen of program_top is

    constant C_N   : natural := 20;            -- the ring's length in clocks
    constant C_E   : natural := 40;            -- the last stage of the picture
    constant C_LAT : natural := C_E + 4;       -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)

    ---------------------------------------------------------------------------
    -- Helpers
    ---------------------------------------------------------------------------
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

    function f_s(u : unsigned) return signed is
        variable v : unsigned(u'length downto 0);
    begin
        v := '0' & u;
        return signed(v);
    end function;

    function f_sq6(t : unsigned(5 downto 0)) return unsigned is
        type t_sq is array (0 to 63) of unsigned(6 downto 0);
        variable r : t_sq;
    begin
        for i in 0 to 63 loop
            r(i) := to_unsigned((i * i) / 32, 7);
        end loop;
        return r(to_integer(t));
    end function;

    -- |a| cut off at 2 ** n - 1 (one too little below 0)
    function f_sat(a : signed; n : natural) return unsigned is
        variable v : signed(a'length - 1 downto 0);
        variable r : unsigned(n - 1 downto 0);
    begin
        v := a;
        r := unsigned(v(n - 1 downto 0)) xor (n - 1 downto 0 => v(v'high));
        for i in n to v'high - 1 loop
            if v(i) /= v(v'high) then
                r := (others => '1');
            end if;
        end loop;
        return r;
    end function;

    -- a cut off at n bits
    function f_lim(a : signed; n : natural) return signed is
        variable v : signed(a'length - 1 downto 0);
        variable r : signed(n - 1 downto 0);
    begin
        v := a;
        r := v(n - 1 downto 0);
        for i in n - 1 to v'high - 1 loop
            if v(i) /= v(v'high) then
                r := (others => not v(v'high));
                r(n - 1) := v(v'high);
            end if;
        end loop;
        return r;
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

    -- four flat steps: cuts at .133, .467 and .8 of 255
    function f_cut(v : signed(9 downto 0)) return std_logic_vector is
        variable r : std_logic_vector(1 downto 0);
    begin
        r := "00";
        if v(9) = '0' then
            if v(8) = '1' or unsigned(v(7 downto 0)) >= 204 then
                r := "11";
            elsif unsigned(v(7 downto 0)) >= 119 then
                r := "10";
            elsif unsigned(v(7 downto 0)) >= 34 then
                r := "01";
            end if;
        end if;
        return r;
    end function;

    -- the inks, luma / 4 and Cb / 4 or Cr / 4: black, blue, red; on cheap paper a little browner
    function f_iy(ink : unsigned(2 downto 0); plain, cheap : std_logic) return signed is
        variable r : integer;
    begin
        r := 11;
        if cheap = '1' then r := 25; end if;
        if plain = '0' and ink = 1 then
            r := 31;
            if cheap = '1' then r := 42; end if;
        elsif plain = '0' and ink = 2 then
            r := 57;
            if cheap = '1' then r := 63; end if;
        end if;
        return to_signed(r, 9);
    end function;

    function f_ic(ink : unsigned(2 downto 0); plain, cheap, cr : std_logic) return signed is
        variable b, r : integer;
    begin
        b := 1;  r := 0;
        if cheap = '1' then b := -2;  r := 3; end if;
        if plain = '0' and ink = 1 then
            b := 36;  r := -11;
            if cheap = '1' then b := 31;  r := -6; end if;
        elsif plain = '0' and ink = 2 then
            b := -17;  r := 61;
            if cheap = '1' then b := -18;  r := 57; end if;
        end if;
        if cr = '1' then
            b := r;
        end if;
        return to_signed(b, 8);
    end function;

    -- a + 3/8 of the smaller one: the length of (a, b), a >= b
    function f_len(a, b : unsigned) return unsigned is
        variable t : unsigned(a'length downto 0);
    begin
        t := resize(b, a'length + 1) + shift_right(b, 1);
        return resize(a, a'length + 1) + t(a'length downto 2);
    end function;

    ---------------------------------------------------------------------------
    -- The panels: middle (cx, cy), scale of the scene in it (s: 0 = 1, 1 = 1.125, 2 = 1.625, 3 = 1.75), the place of the scene that lies there
    -- (fx, fy), focus or speed lines, the live picture or the kept one, spot colour, fx at SD (4:3 cuts the outer panels: what is left of them
    -- shows the middle of the same part, and nothing beyond the camera's picture)
    ---------------------------------------------------------------------------
    type t_pan is record
        cx, cy, s, fx, fy, focus, own, spot, sd : integer;
    end record;
    type t_pans is array (0 to 31) of t_pan;
    constant C_NO  : t_pan := (960, 540, 0, 960, 540, 1, 1, 0, 960);
    constant C_PAN : t_pans := (                                                        -- 8 a page: above the gutter 0, 1, 2 from the left; below 4, 5, 6
        0      => (960, 540, 0, 960, 540, 1, 1, 0, 960),
        8      => (560, 270, 0, 560, 270, 1, 1, 0, 560),
        9      => (1530, 270, 2, 735, 463, 0, 0, 1, 978),
        12     => (340, 820, 3, 628, 499, 0, 0, 2, 423),
        13     => (1290, 800, 1, 887, 600, 1, 0, 3, 1026),
        16     => (310, 250, 3, 696, 499, 1, 0, 0, 486),
        17     => (1270, 270, 0, 1270, 270, 0, 1, 1, 1270),
        20     => (630, 810, 1, 816, 459, 0, 0, 2, 687),
        21     => (1590, 810, 2, 882, 495, 1, 0, 3, 1077),
        24     => (310, 250, 3, 1244, 523, 1, 0, 0, 1010),
        25     => (960, 260, 0, 960, 260, 0, 1, 1, 960),
        26     => (1600, 270, 1, 1350, 569, 0, 0, 1, 1485),
        28     => (280, 810, 1, 1271, 593, 0, 0, 2, 1136),
        29     => (900, 810, 2, 601, 497, 1, 0, 2, 857),
        30     => (1590, 810, 3, 1096, 544, 1, 0, 3, 1306),
        others => C_NO);

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_r24  is array (0 to 511)  of std_logic_vector(23 downto 0);
    type t_r4k  is array (0 to 4095) of std_logic_vector(3 downto 0);
    type t_r1k  is array (0 to 1023) of std_logic_vector(3 downto 0);
    type t_r32  is array (0 to 255)  of std_logic_vector(31 downto 0);
    constant C_PMA : natural := 9;                                                       -- the processor's memory: 2 ** C_PMA words
    type t_pm   is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    -- the line table: 0 .. 127 a panel's numbers, four words each (page, below the gutter, number from the left, word):
    --   cx x 5/8, s, live, focus      fy' (rows of 36 units, 5.8), spot      fx' (cells of 16 units, 7.6)      -cy in half units
    -- 128 .. 191 two banks of 32 words for a line; 192 .. 207 steps; 224 .. 255 fx' at SD
    function f_tb return t_r16 is
        type t_iz is array (0 to 3) of real;
        constant iz : t_iz := (1.0, 1.125, 1.625, 1.75);
        variable r  : t_r16;
        variable p  : t_pan;
        variable u, v : integer;
    begin
        r := (others => (others => '0'));
        for i in 0 to 31 loop
            p := C_PAN(i);
            u := integer((real(p.fx) - real(p.cx) * iz(p.s)) * 4.0);
            v := integer((real(p.fy) - real(p.cy) * iz(p.s)) * 256.0 / 36.0);
            r(4 * i)     := std_logic_vector(to_unsigned(p.cx * 5 / 8, 11) & to_unsigned(p.s, 2) & to_unsigned(p.own, 1) & to_unsigned(p.focus, 1) & '0');
            r(4 * i + 1) := std_logic_vector(to_unsigned((v + 8192) mod 8192, 13) & to_unsigned(p.spot, 2) & '0');
            r(4 * i + 2) := std_logic_vector(to_unsigned((u + 8192) mod 8192, 13) & "000");
            r(4 * i + 3) := std_logic_vector(to_unsigned(8192 - 2 * p.cy, 13) & "000");
            u := integer((real(p.sd) - real(p.cx) * iz(p.s)) * 4.0);
            r(224 + i)   := std_logic_vector(to_unsigned((u + 8192) mod 8192, 13) & "000");
        end loop;
        return r;
    end function;

    -- papers, two words each: luma / 4 and Cb / 4, luma / 4 and Cr / 4.   0 .. 63: red, green, blue in four steps (Colour Page: strong colours,
    -- .85 of them on the paper), 64 plain, 68 .. 71 the flat colours of Spot Colours
    function f_pl return t_r16 is
        type t_c is array (0 to 2) of real;
        type t_4 is array (0 to 3) of t_c;
        constant pa : t_c := (0.965, 0.955, 0.93);
        constant sp : t_4 := ((1.0, 0.83, 0.12), (0.98, 0.42, 0.55), (0.35, 0.78, 0.92), (0.62, 0.85, 0.35));
        variable r  : t_r16;
        variable c  : t_c;
        variable l  : real;
        variable a, b, d : integer;
    begin
        r := (others => (others => '0'));
        for i in 0 to 127 loop
            c := pa;
            if i < 64 then
                c(0) := real(i / 16) / 3.0;
                c(1) := real((i / 4) mod 4) / 3.0;
                c(2) := real(i mod 4) / 3.0;
                l := 0.299 * c(0) + 0.587 * c(1) + 0.114 * c(2);
                for k in 0 to 2 loop
                    c(k) := l + (c(k) - l) * 1.7;
                    if c(k) < 0.0 then c(k) := 0.0; end if;
                    c(k) := c(k) * 1.25 + 0.12;
                    if c(k) > 1.0 then c(k) := 1.0; end if;
                    c(k) := pa(k) + (c(k) - pa(k)) * 0.85;
                end loop;
            elsif i >= 68 and i < 72 then
                c := sp(i - 68);
            end if;
            l := 0.299 * c(0) + 0.587 * c(1) + 0.114 * c(2);
            a := integer(l * 1023.0 / 4.0);
            if a > 250 then a := 250; end if;                                -- (paper less ink has to fit in 9 bits)
            b := integer((c(2) - l) * 0.564 * 865.0 / 4.0);
            d := integer((c(0) - l) * 0.713 * 865.0 / 4.0);
            r(2 * i)     := std_logic_vector(to_unsigned(a, 8)) & std_logic_vector(to_unsigned((b + 256) mod 256, 8));
            r(2 * i + 1) := std_logic_vector(to_unsigned(a, 8)) & std_logic_vector(to_unsigned((d + 256) mod 256, 8));
        end loop;
        return r;
    end function;

    -- cheap paper: four strips of 16 x 64 pixels with loose fibres and specks (1 = a little darker), none of which leaves its strip
    function f_nw return t_r16 is
        type t_i8 is array (0 to 7) of integer;
        constant cx : t_i8 := (128, 118, 91, 49, 0, -49, -91, -118);          -- eight directions, half a pixel long
        constant cy : t_i8 := (0, 49, 91, 118, 128, 118, 91, 49);
        variable r  : t_r16;
        variable s  : unsigned(30 downto 0) := to_unsigned(7041776, 31);
        variable x, y, dx, dy, n, a : integer;
    begin
        r := (others => (others => '0'));
        for c in 0 to 3 loop
            for j in 0 to 7 loop
                for k in 1 to 47 loop
                    s := s(29 downto 0) & (s(30) xor s(27));
                end loop;
                n := 10 + 2 * to_integer(s(5 downto 3));
                if j mod 4 = 3 then
                    n := 2;
                end if;
                dx := cx(to_integer(s(2 downto 0)));
                dy := cy(to_integer(s(2 downto 0)));
                a  := (1792 - abs dx * n / 2) / 16;                          -- the room to the sides
                x  := 2048 + (to_integer(s(11 downto 6)) - 32) * a / 2 - dx * n / 2;
                y  := 2048 * j + 256 * to_integer(s(14 downto 12));
                for k in 0 to n loop
                    if x >= 0 and x < 4096 then
                        r(((y / 256) mod 64) * 4 + c)(x / 256) := '1';
                    end if;
                    x  := x + dx;
                    y  := y + dy;
                    dy := dy + to_integer(s(17 downto 15)) - 4;              -- bending a little
                end loop;
            end loop;
        end loop;
        return r;
    end function;

    -- 256 random words
    function f_rn return t_r16 is
        variable r : t_r16;
        variable s : unsigned(30 downto 0) := to_unsigned(20261223, 31);
    begin
        for i in 0 to 255 loop
            for k in 1 to 41 loop
                s := s(29 downto 0) & (s(30) xor s(27));
            end loop;
            r(i) := std_logic_vector(s(20 downto 5));
        end loop;
        return r;
    end function;

    signal r_sy  : t_r16  := (others => (others => '0'));   -- the ring
    signal r_st  : t_r24  := (others => (others => '0'));   -- two running averages a column
    signal r_s0, r_s1x, r_s2 : t_r4k := (others => (others => '0'));   -- the kept picture: rows 0, 3, 6 .. / 1, 4 .. / 2, 5 ..; 128 columns
    signal r_rb  : t_r16  := (others => (others => '0'));   -- the row of cells that has just come in
    signal r_tb  : t_r16  := f_tb;                          -- the line table
    signal r_rn  : t_r16  := f_rn;                          -- random numbers
    signal r_cu, r_cv : t_r1k := (others => (others => '0'));   -- the kept colours, Cb and Cr: 32 x 32 cells of 64 x 48 units
    signal r_sh  : t_r32  := (others => (others => '0'));   -- the short ring
    signal r_pl  : t_r16  := f_pl;                          -- papers
    signal r_nw  : t_r16  := f_nw;                          -- fibres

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
    --| .in  il 6                ; 1 = interlaced
    --| .in  p12 7
    --| .in  n 8                 ; cells counted beyond the line, 0 .. 512
    --| .in  ln 9                ; where the next line's words go: 128 or 160
    --| .in  cls 10              ; 0 = 1080 lines, 1 = 720, 2 = 576, 3 = 480
    --| .in  ft 11               ; sixtieths of a second in a field: 1 or 2
    --| .out x 8 4
    --| .out thr 8 3
    --| .out low 8 2
    --| .out g 8 1
    --| .out ptr 8 0             ; the place of the next word for the line table
    --| .out tab 7 4             ; a word into it
    --| .out cam 7 3
    --| .out nc 7 2
    --| .out fc 7 1
    --| .out bk 7 0              ; black below this
    --| .out lo 6 4              ; outlines above this slope: the live panel, the others
    --| .out lk 6 3
    --| .out pag 6 2
    --| .out fb 6 1              ; lines of force: where they start
    --| .out fp 6 0              ; how many
    --| .out tm 5 4              ; the time of their drawing
    --| .out ink 5 3
    --|
    --|         jmp  field
    --|
    --| ; ---- once a line, while the line before it is drawn: its numbers. y = its middle, 16 a unit
    --| line:   ld   <ln
    --| lin0:   st   >ptr
    --|         ld   pg
    --|         st   >x
    --|         ld   y
    --|         add  dy
    --|         st   y
    --| ; borders, 4 a unit: left edge, two between panels, right edge; above the gutter, then below it
    --|         ld   eg[x]
    --|         st   >tab
    --|         ld   y
    --|         mul  bs0[x]
    --|         add  bo0[x]
    --|         st   >tab
    --|         ld   y
    --|         mul  bs1[x]
    --|         add  bo1[x]
    --|         st   >tab
    --|         ld   c7680
    --|         sub  eg[x]
    --|         st   >tab
    --|         ld   eg[x]
    --|         st   >tab
    --|         ld   y
    --|         mul  bs2[x]
    --|         add  bo2[x]
    --|         st   >tab
    --|         ld   y
    --|         mul  bs3[x]
    --|         add  bo3[x]
    --|         st   >tab
    --|         ld   c7680
    --|         sub  eg[x]
    --|         st   >tab
    --| ; 8: how far below the gutter the line's left end is, 16 a unit
    --|         ld   y
    --|         sub  go[x]
    --|         st   >tab
    --| ; 9, 10: the dots
    --|         ld   du
    --|         add  dl
    --|         st   du
    --|         st   >tab
    --|         ld   zero
    --|         sub  du
    --|         st   >tab
    --| ; 11: own scene: ((left end to the middle)^2 + (line to the middle)^2 - radius^2) / 64
    --|         ld   y
    --|         sub  oy
    --|         st   t
    --|         jp   own1
    --|         ld   zero
    --|         sub  t
    --| own1:   st   u
    --|         add  u
    --|         st   u
    --|         mul  u
    --|         add  oq
    --|         st   >tab
    --| ; 12: what is behind it
    --|         ld   y
    --|         sub  ohz
    --|         jp   own3
    --|         shr  7
    --|         st   u
    --|         ld   c138
    --|         sub  u
    --|         jmp  own4
    --| own3:   shr  6
    --|         add  c60
    --| own4:   st   >tab
    --| ; 13: the row of speed lines, 8.8
    --|         ld   sp
    --|         add  sl
    --|         st   sp
    --|         st   >tab
    --| ; 14: to the upper or lower edge, 4 a unit, up to 63; + 16384: the last line of a row of cells
    --|         ld   zero
    --|         st   u
    --|         ld   rp
    --|         add  dy
    --|         st   rp
    --|         sub  c192
    --|         jn   rows
    --|         st   rp
    --|         ld   c16384
    --|         st   u
    --| rows:   ld   y
    --|         sub  c8640
    --|         jn   ey1
    --|         ld   c17280
    --|         sub  y
    --|         jmp  ey2
    --| ey1:    ld   y
    --| ey2:    shr  2
    --|         sub  eg[x]
    --|         jp   ey4
    --|         ld   zero
    --| ey4:    sub  c63
    --|         jn   ey3
    --|         ld   zero
    --| ey3:    add  c63
    --|         add  u
    --|         st   >tab
    --| ; 15: own scene: the light on this line of the sphere
    --|         ld   c17280              ; 135 - t / 8 a unit, 128 = 1
    --|         sub  t
    --|         st   >tab
    --| ; 16: rows of 36 units, 5.10    17: for Osc    18: 8 a unit
    --|         ld   y
    --|         mul  c4444
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   >tab
    --|         ld   y
    --|         mul  c10923
    --|         st   >tab
    --|         ld   y
    --|         shr  1
    --|         st   >tab
    --| halt:   jmp  halt
    --|
    --| ; ---- once a field
    --| field:  ld   fc                  ; time in sixtieths of a second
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
    --|         sub  c200                ; 200 of the 10,800 cells counted are enough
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
    --|         add  c16384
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
    --| ; g = 2^27 / r: one step of Newton's a field, g (2 - r g)
    --|         ld   g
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
    --|         ld   g
    --|         mul  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   g
    --|         sub  c4096
    --|         jp   nw1
    --|         ld   c4096
    --|         st   g
    --| nw1:    ld   g
    --|         st   >g
    --|         ld   h6                  ; camera strength in 64 steps, and what is left
    --|         add  c256
    --|         st   >cam
    --|         ld   c7fff
    --|         sub  h6
    --|         add  c256
    --|         st   >nc
    --|
    --| ; page and ink
    --|         ld   h
    --|         shr  13
    --|         st   pg
    --|         st   >pag
    --|         ld   h5
    --|         shr  2
    --|         add  h5
    --|         shr  13
    --|         st   >ink
    --| ; black: 31 .. 108 of 256
    --|         ld   h3
    --|         mul  c154
    --|         add  c31
    --|         st   >bk
    --| ; the pen: outlines begin at a slope of 17 .. 8 (512 = the full light in 12 units) + 0 .. 15 of pressure and are full 25 above that; the
    --| ; others' at 48 .. 21
    --|         ld   h2
    --|         mul  c20
    --|         st   t
    --|         ld   c17
    --|         sub  t
    --|         st   >lo
    --|         st   u
    --|         add  u
    --|         add  u
    --|         sub  three
    --|         st   >lk
    --| ; the dots: 65536 / cu units apart along both axes
    --|         ld   h2
    --|         mul  c6346
    --|         st   t
    --|         ld   c6360
    --|         sub  t
    --|         st   cu
    --|         ld   <cls
    --|         st   >x
    --|         ld   dht[x]              ; the step of a line, 4096 a unit
    --|         st   dh
    --|         ld   <il
    --|         sub  one
    --|         jn   prog
    --|         ld   dh
    --|         add  dh
    --|         st   dh
    --| prog:   ld   dh
    --|         shr  8
    --|         st   dy
    --|         ld   c192
    --|         st   >ptr
    --|         ld   cu
    --|         add  cu
    --|         mul  px[x]
    --|         add  cu
    --|         st   >tab                ; F0: a pixel along
    --|         ld   cu                  ; a line down
    --|         mul  dh
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   dl
    --| ; own scene: a slow drift to and fro; u = its middle, 32 a unit
    --|         ld   h4
    --|         shr  9
    --|         add  od
    --|         st   od
    --|         jp   dri1
    --|         ld   zero
    --|         sub  od
    --| dri1:   shr  3
    --|         st   t
    --|         ld   oxt[x]
    --|         sub  t
    --|         st   u
    --|         mul  olt[x]
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --|         st   >tab                ; F1: its slope at the left end, 64 = 1
    --|         ld   u
    --|         mul  u
    --|         sub  c1600
    --|         st   oq
    --| ; force: k = P12. Start 1614 - 1245 k
    --|         ld   h7
    --|         mul  c2490
    --|         st   t
    --|         ld   c1614
    --|         sub  t
    --|         st   >fb
    --|         ld   h7
    --|         mul  c80
    --|         sub  c32
    --|         st   >fp
    --| ; rows of speed lines: .055 + .07 k a unit
    --|         ld   h7
    --|         mul  c574
    --|         add  c225
    --|         mul  dh
    --|         st   sl
    --| ; K4: how often they are drawn (10 a second at 100 %), how far they run (900 units a second)
    --|         ld   <ft
    --|         st   >x
    --|         ld   h4
    --|         mul  rtm[x]
    --|         add  tm
    --|         st   tm
    --|         st   >tm
    --|         ld   h4
    --|         mul  rsh[x]
    --|         add  sh
    --|         st   sh
    --|         st   >tab                ; F2
    --| ; line 0
    --|         ld   dy
    --|         shr  1
    --|         st   rp
    --|         sub  dy
    --|         st   y
    --|         ld   zero
    --|         st   du
    --|         st   sp
    --|         ld   c128
    --|         jmp  lin0
    --|
    --| .data
    --| .align 4
    --| h:      0
    --| h2:     0
    --| h3:     0
    --| h4:     0
    --| h5:     0
    --| h6:     32736
    --|         0
    --| h7:     0
    --| st:     512, 512, 512, 512
    --| tg:     4096, 4096
    --| us:     4096, 4096
    --| px:     0, 16384, 32767, 32767
    --| dht:    4096, 6144, 7680, 9216
    --| eg:     20, 0, 0, 0
    --| go:     0, 9760, 7568, 7568
    --| bs0:    0, 4096, -4096, -4096
    --| bs1:    0, 0, 0, -3072
    --| bs2:    0, -5120, 4096, -2048
    --| bs3:    0, 0, 0, 4096
    --| bo0:    7660, 4320, 2760, 2760
    --| bo1:    7660, 7680, 7680, 5320
    --| bo2:    7660, 3740, 4220, 2640
    --| bo3:    7660, 7680, 7680, 4220
    --| oxt:    25600, 25600, 17920, 17920
    --| olt:    16384, 18432, 16384, 16384
    --| rtm:    0, 342, 684, 0
    --| rsh:    0, 960, 1920, 0
    --| y:      0
    --| dy:     0
    --| du:     0
    --| dl:     0
    --| dh:     0
    --| od:     0
    --| cu:     0
    --| sp:     0
    --| sl:     0
    --| rp:     0
    --| oy:     7520
    --| oq:     0
    --| ohz:    11200
    --| pg:     0
    --| r:      23000
    --| g:      5836
    --| ph:     0
    --| fc:     0
    --| tm:     0
    --| sh:     0
    --| xv:     0
    --| t:      0
    --| u:      0
    --| zero:   0
    --| one:    1
    --| three:  3
    --| c17:    17
    --| c20:    20
    --| c31:    31
    --| c32:    32
    --| c60:    60
    --| c63:    63
    --| c80:    80
    --| c128:   128
    --| c138:   138
    --| c154:   154
    --| c192:   192
    --| c200:   200
    --| c256:   256
    --| c512:   512
    --| c1600:  1600
    --| c1614:  1614
    --| c225:   225
    --| c2048:  2048
    --| c2490:  2490
    --| c4096:  4096
    --| c4444:  29127
    --| c574:   574
    --| c6346:  6346
    --| c6360:  6360
    --| c7680:  7680
    --| c8640:  8640
    --| c10923: 10923
    --| c16384: 16384
    --| c17280: 17280
    --| cmax:   25952
    --| c7fff:  16#7FFF#
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"C073",  -- 000        jmp  field
        x"0209",  -- 001 line   ld   <ln
        x"8301",  -- 002 lin0   st   >ptr
        x"01CD",  -- 003        ld   pg
        x"8310",  -- 004        st   >x
        x"01C0",  -- 005        ld   y
        x"11C1",  -- 006        add  dy
        x"81C0",  -- 007        st   y
        x"0D88",  -- 008        ld   eg[x]
        x"8290",  -- 009        st   >tab
        x"01C0",  -- 010        ld   y
        x"4D90",  -- 011        mul  bs0[x]
        x"1DA0",  -- 012        add  bo0[x]
        x"8290",  -- 013        st   >tab
        x"01C0",  -- 014        ld   y
        x"4D94",  -- 015        mul  bs1[x]
        x"1DA4",  -- 016        add  bo1[x]
        x"8290",  -- 017        st   >tab
        x"01F2",  -- 018        ld   c7680
        x"3D88",  -- 019        sub  eg[x]
        x"8290",  -- 020        st   >tab
        x"0D88",  -- 021        ld   eg[x]
        x"8290",  -- 022        st   >tab
        x"01C0",  -- 023        ld   y
        x"4D98",  -- 024        mul  bs2[x]
        x"1DA8",  -- 025        add  bo2[x]
        x"8290",  -- 026        st   >tab
        x"01C0",  -- 027        ld   y
        x"4D9C",  -- 028        mul  bs3[x]
        x"1DAC",  -- 029        add  bo3[x]
        x"8290",  -- 030        st   >tab
        x"01F2",  -- 031        ld   c7680
        x"3D88",  -- 032        sub  eg[x]
        x"8290",  -- 033        st   >tab
        x"01C0",  -- 034        ld   y
        x"3D8C",  -- 035        sub  go[x]
        x"8290",  -- 036        st   >tab
        x"01C2",  -- 037        ld   du
        x"11C3",  -- 038        add  dl
        x"81C2",  -- 039        st   du
        x"8290",  -- 040        st   >tab
        x"01D7",  -- 041        ld   zero
        x"31C2",  -- 042        sub  du
        x"8290",  -- 043        st   >tab
        x"01C0",  -- 044        ld   y
        x"31CA",  -- 045        sub  oy
        x"81D5",  -- 046        st   t
        x"E032",  -- 047        jp   own1
        x"01D7",  -- 048        ld   zero
        x"31D5",  -- 049        sub  t
        x"81D6",  -- 050 own1   st   u
        x"11D6",  -- 051        add  u
        x"81D6",  -- 052        st   u
        x"41D6",  -- 053        mul  u
        x"11CB",  -- 054        add  oq
        x"8290",  -- 055        st   >tab
        x"01C0",  -- 056        ld   y
        x"31CC",  -- 057        sub  ohz
        x"E040",  -- 058        jp   own3
        x"500E",  -- 059        shr  7
        x"81D6",  -- 060        st   u
        x"01E2",  -- 061        ld   c138
        x"31D6",  -- 062        sub  u
        x"C042",  -- 063        jmp  own4
        x"500C",  -- 064 own3   shr  6
        x"11DE",  -- 065        add  c60
        x"8290",  -- 066 own4   st   >tab
        x"01C7",  -- 067        ld   sp
        x"11C8",  -- 068        add  sl
        x"81C7",  -- 069        st   sp
        x"8290",  -- 070        st   >tab
        x"01D7",  -- 071        ld   zero
        x"81D6",  -- 072        st   u
        x"01C9",  -- 073        ld   rp
        x"11C1",  -- 074        add  dy
        x"81C9",  -- 075        st   rp
        x"31E4",  -- 076        sub  c192
        x"D051",  -- 077        jn   rows
        x"81C9",  -- 078        st   rp
        x"01F5",  -- 079        ld   c16384
        x"81D6",  -- 080        st   u
        x"01C0",  -- 081 rows   ld   y
        x"31F3",  -- 082        sub  c8640
        x"D057",  -- 083        jn   ey1
        x"01F6",  -- 084        ld   c17280
        x"31C0",  -- 085        sub  y
        x"C058",  -- 086        jmp  ey2
        x"01C0",  -- 087 ey1    ld   y
        x"5004",  -- 088 ey2    shr  2
        x"3D88",  -- 089        sub  eg[x]
        x"E05C",  -- 090        jp   ey4
        x"01D7",  -- 091        ld   zero
        x"31DF",  -- 092 ey4    sub  c63
        x"D05F",  -- 093        jn   ey3
        x"01D7",  -- 094        ld   zero
        x"11DF",  -- 095 ey3    add  c63
        x"11D6",  -- 096        add  u
        x"8290",  -- 097        st   >tab
        x"01F6",  -- 098        ld   c17280              ; 135 - t / 8 a unit, 128 = 1
        x"31D5",  -- 099        sub  t
        x"8290",  -- 100        st   >tab
        x"01C0",  -- 101        ld   y
        x"41EE",  -- 102        mul  c4444
        x"81D5",  -- 103        st   t
        x"11D5",  -- 104        add  t
        x"81D5",  -- 105        st   t
        x"11D5",  -- 106        add  t
        x"8290",  -- 107        st   >tab
        x"01C0",  -- 108        ld   y
        x"41F4",  -- 109        mul  c10923
        x"8290",  -- 110        st   >tab
        x"01C0",  -- 111        ld   y
        x"5002",  -- 112        shr  1
        x"8290",  -- 113        st   >tab
        x"C072",  -- 114 halt   jmp  halt
        x"01D1",  -- 115 field  ld   fc                  ; time in sixtieths of a second
        x"120B",  -- 116        add  <ft
        x"81D1",  -- 117        st   fc
        x"8282",  -- 118        st   >fc
        x"01D9",  -- 119        ld   three
        x"81D4",  -- 120 hold   st   xv
        x"8310",  -- 121        st   >x
        x"0E00",  -- 122        ld   <k1[x]
        x"3D70",  -- 123        sub  h[x]
        x"81D5",  -- 124        st   t
        x"E080",  -- 125        jp   hold1
        x"01D7",  -- 126        ld   zero
        x"31D5",  -- 127        sub  t
        x"31E1",  -- 128 hold1  sub  c128
        x"D084",  -- 129        jn   hold2
        x"0E00",  -- 130        ld   <k1[x]
        x"8D70",  -- 131        st   h[x]
        x"0E04",  -- 132 hold2  ld   <k5[x]
        x"3D74",  -- 133        sub  h5[x]
        x"81D5",  -- 134        st   t
        x"E08A",  -- 135        jp   hold3
        x"01D7",  -- 136        ld   zero
        x"31D5",  -- 137        sub  t
        x"31E1",  -- 138 hold3  sub  c128
        x"D08E",  -- 139        jn   hold4
        x"0E04",  -- 140        ld   <k5[x]
        x"8D74",  -- 141        st   h5[x]
        x"01D4",  -- 142 hold4  ld   xv
        x"31D8",  -- 143        sub  one
        x"E078",  -- 144        jp   hold
        x"01D0",  -- 145        ld   ph
        x"501C",  -- 146        shr  14
        x"8310",  -- 147        st   >x                  ; bit 0: which bound, bit 1: in
        x"0208",  -- 148        ld   <n
        x"31E5",  -- 149        sub  c200                ; 200 of the 10,800 cells counted are enough
        x"81D5",  -- 150        st   t
        x"01D0",  -- 151        ld   ph
        x"D0A3",  -- 152        jn   lin
        x"01D5",  -- 153        ld   t
        x"D0B4",  -- 154        jn   lno
        x"057C",  -- 155        ld   tg[b]
        x"3D78",  -- 156        sub  st[x]
        x"857C",  -- 157        st   tg[b]
        x"31EB",  -- 158        sub  c2048
        x"E0AE",  -- 159        jp   lyes
        x"01EB",  -- 160        ld   c2048
        x"857C",  -- 161        st   tg[b]
        x"C0B4",  -- 162        jmp  lno
        x"01D5",  -- 163 lin    ld   t
        x"1208",  -- 164        add  <n
        x"E0B4",  -- 165        jp   lno
        x"017C",  -- 166        ld   tg
        x"117D",  -- 167        add  tg+1
        x"1D78",  -- 168        add  st[x]
        x"31F7",  -- 169        sub  cmax                ; never closer together than 0.21
        x"E0B4",  -- 170        jp   lno
        x"057C",  -- 171        ld   tg[b]
        x"1D78",  -- 172        add  st[x]
        x"857C",  -- 173        st   tg[b]
        x"0D78",  -- 174 lyes   ld   st[x]
        x"31ED",  -- 175        sub  c4096
        x"E0B6",  -- 176        jp   lnext
        x"0D78",  -- 177        ld   st[x]
        x"1D78",  -- 178        add  st[x]
        x"C0B5",  -- 179        jmp  lset
        x"01E7",  -- 180 lno    ld   c512
        x"8D78",  -- 181 lset   st   st[x]
        x"01D0",  -- 182 lnext  ld   ph                  ; the line for the next count
        x"11F5",  -- 183        add  c16384
        x"81D0",  -- 184        st   ph
        x"501C",  -- 185        shr  14
        x"8310",  -- 186        st   >x
        x"01D0",  -- 187        ld   ph
        x"D0BF",  -- 188        jn   lin2
        x"057C",  -- 189        ld   tg[b]
        x"C0C1",  -- 190        jmp  lthr
        x"057C",  -- 191 lin2   ld   tg[b]
        x"1D78",  -- 192        add  st[x]
        x"8308",  -- 193 lthr   st   >thr
        x"017C",  -- 194        ld   tg
        x"317E",  -- 195        sub  us
        x"5006",  -- 196        shr  3
        x"117E",  -- 197        add  us
        x"817E",  -- 198        st   us
        x"017D",  -- 199        ld   tg+1
        x"317F",  -- 200        sub  us+1
        x"5006",  -- 201        shr  3
        x"117F",  -- 202        add  us+1
        x"817F",  -- 203        st   us+1
        x"01F8",  -- 204        ld   c7fff
        x"317E",  -- 205        sub  us
        x"317F",  -- 206        sub  us+1
        x"81D5",  -- 207        st   t
        x"500A",  -- 208        shr  5
        x"117E",  -- 209        add  us
        x"8304",  -- 210        st   >low
        x"01D5",  -- 211        ld   t
        x"5008",  -- 212        shr  4
        x"81CE",  -- 213        st   r
        x"01D5",  -- 214        ld   t
        x"31CE",  -- 215        sub  r
        x"81CE",  -- 216        st   r
        x"01CF",  -- 217        ld   g
        x"41CE",  -- 218        mul  r
        x"81D5",  -- 219        st   t
        x"01ED",  -- 220        ld   c4096
        x"31D5",  -- 221        sub  t
        x"81D5",  -- 222        st   t
        x"11D5",  -- 223        add  t
        x"81D5",  -- 224        st   t
        x"11D5",  -- 225        add  t
        x"81D5",  -- 226        st   t
        x"11D5",  -- 227        add  t
        x"81D5",  -- 228        st   t
        x"01CF",  -- 229        ld   g
        x"41D5",  -- 230        mul  t
        x"81D5",  -- 231        st   t
        x"11D5",  -- 232        add  t
        x"81D5",  -- 233        st   t
        x"11D5",  -- 234        add  t
        x"81CF",  -- 235        st   g
        x"31ED",  -- 236        sub  c4096
        x"E0F0",  -- 237        jp   nw1
        x"01ED",  -- 238        ld   c4096
        x"81CF",  -- 239        st   g
        x"01CF",  -- 240 nw1    ld   g
        x"8302",  -- 241        st   >g
        x"0175",  -- 242        ld   h6                  ; camera strength in 64 steps, and what is left
        x"11E6",  -- 243        add  c256
        x"8288",  -- 244        st   >cam
        x"01F8",  -- 245        ld   c7fff
        x"3175",  -- 246        sub  h6
        x"11E6",  -- 247        add  c256
        x"8284",  -- 248        st   >nc
        x"0170",  -- 249        ld   h
        x"501A",  -- 250        shr  13
        x"81CD",  -- 251        st   pg
        x"8244",  -- 252        st   >pag
        x"0174",  -- 253        ld   h5
        x"5004",  -- 254        shr  2
        x"1174",  -- 255        add  h5
        x"501A",  -- 256        shr  13
        x"8228",  -- 257        st   >ink
        x"0172",  -- 258        ld   h3
        x"41E3",  -- 259        mul  c154
        x"11DC",  -- 260        add  c31
        x"8281",  -- 261        st   >bk
        x"0171",  -- 262        ld   h2
        x"41DB",  -- 263        mul  c20
        x"81D5",  -- 264        st   t
        x"01DA",  -- 265        ld   c17
        x"31D5",  -- 266        sub  t
        x"8250",  -- 267        st   >lo
        x"81D6",  -- 268        st   u
        x"11D6",  -- 269        add  u
        x"11D6",  -- 270        add  u
        x"31D9",  -- 271        sub  three
        x"8248",  -- 272        st   >lk
        x"0171",  -- 273        ld   h2
        x"41F0",  -- 274        mul  c6346
        x"81D5",  -- 275        st   t
        x"01F1",  -- 276        ld   c6360
        x"31D5",  -- 277        sub  t
        x"81C6",  -- 278        st   cu
        x"020A",  -- 279        ld   <cls
        x"8310",  -- 280        st   >x
        x"0D84",  -- 281        ld   dht[x]              ; the step of a line, 4096 a unit
        x"81C4",  -- 282        st   dh
        x"0206",  -- 283        ld   <il
        x"31D8",  -- 284        sub  one
        x"D121",  -- 285        jn   prog
        x"01C4",  -- 286        ld   dh
        x"11C4",  -- 287        add  dh
        x"81C4",  -- 288        st   dh
        x"01C4",  -- 289 prog   ld   dh
        x"5010",  -- 290        shr  8
        x"81C1",  -- 291        st   dy
        x"01E4",  -- 292        ld   c192
        x"8301",  -- 293        st   >ptr
        x"01C6",  -- 294        ld   cu
        x"11C6",  -- 295        add  cu
        x"4D80",  -- 296        mul  px[x]
        x"11C6",  -- 297        add  cu
        x"8290",  -- 298        st   >tab                ; F0: a pixel along
        x"01C6",  -- 299        ld   cu                  ; a line down
        x"41C4",  -- 300        mul  dh
        x"81D5",  -- 301        st   t
        x"11D5",  -- 302        add  t
        x"81D5",  -- 303        st   t
        x"11D5",  -- 304        add  t
        x"81D5",  -- 305        st   t
        x"11D5",  -- 306        add  t
        x"81D5",  -- 307        st   t
        x"11D5",  -- 308        add  t
        x"81C3",  -- 309        st   dl
        x"0173",  -- 310        ld   h4
        x"5012",  -- 311        shr  9
        x"11C5",  -- 312        add  od
        x"81C5",  -- 313        st   od
        x"E13D",  -- 314        jp   dri1
        x"01D7",  -- 315        ld   zero
        x"31C5",  -- 316        sub  od
        x"5006",  -- 317 dri1   shr  3
        x"81D5",  -- 318        st   t
        x"0DB0",  -- 319        ld   oxt[x]
        x"31D5",  -- 320        sub  t
        x"81D6",  -- 321        st   u
        x"4DB4",  -- 322        mul  olt[x]
        x"81D5",  -- 323        st   t
        x"01D7",  -- 324        ld   zero
        x"31D5",  -- 325        sub  t
        x"8290",  -- 326        st   >tab                ; F1: its slope at the left end, 64 = 1
        x"01D6",  -- 327        ld   u
        x"41D6",  -- 328        mul  u
        x"31E8",  -- 329        sub  c1600
        x"81CB",  -- 330        st   oq
        x"0177",  -- 331        ld   h7
        x"41EC",  -- 332        mul  c2490
        x"81D5",  -- 333        st   t
        x"01E9",  -- 334        ld   c1614
        x"31D5",  -- 335        sub  t
        x"8242",  -- 336        st   >fb
        x"0177",  -- 337        ld   h7
        x"41E0",  -- 338        mul  c80
        x"31DD",  -- 339        sub  c32
        x"8241",  -- 340        st   >fp
        x"0177",  -- 341        ld   h7
        x"41EF",  -- 342        mul  c574
        x"11EA",  -- 343        add  c225
        x"41C4",  -- 344        mul  dh
        x"81C8",  -- 345        st   sl
        x"020B",  -- 346        ld   <ft
        x"8310",  -- 347        st   >x
        x"0173",  -- 348        ld   h4
        x"4DB8",  -- 349        mul  rtm[x]
        x"11D2",  -- 350        add  tm
        x"81D2",  -- 351        st   tm
        x"8230",  -- 352        st   >tm
        x"0173",  -- 353        ld   h4
        x"4DBC",  -- 354        mul  rsh[x]
        x"11D3",  -- 355        add  sh
        x"81D3",  -- 356        st   sh
        x"8290",  -- 357        st   >tab                ; F2
        x"01C1",  -- 358        ld   dy
        x"5002",  -- 359        shr  1
        x"81C9",  -- 360        st   rp
        x"31C1",  -- 361        sub  dy
        x"81C0",  -- 362        st   y
        x"01D7",  -- 363        ld   zero
        x"81C2",  -- 364        st   du
        x"81C7",  -- 365        st   sp
        x"01E1",  -- 366        ld   c128
        x"C002",  -- 367        jmp  lin0
        x"0000",  -- 368 h      0
        x"0000",  -- 369 h2     0
        x"0000",  -- 370 h3     0
        x"0000",  -- 371 h4     0
        x"0000",  -- 372 h5     0
        x"7FE0",  -- 373 h6     32736
        x"0000",  -- 374        0
        x"0000",  -- 375 h7     0
        x"0200",  -- 376 st     512, 512, 512, 512
        x"0200",  -- 377        512, 512, 512, 512
        x"0200",  -- 378        512, 512, 512, 512
        x"0200",  -- 379        512, 512, 512, 512
        x"1000",  -- 380 tg     4096, 4096
        x"1000",  -- 381        4096, 4096
        x"1000",  -- 382 us     4096, 4096
        x"1000",  -- 383        4096, 4096
        x"0000",  -- 384 px     0, 16384, 32767, 32767
        x"4000",  -- 385        0, 16384, 32767, 32767
        x"7FFF",  -- 386        0, 16384, 32767, 32767
        x"7FFF",  -- 387        0, 16384, 32767, 32767
        x"1000",  -- 388 dht    4096, 6144, 7680, 9216
        x"1800",  -- 389        4096, 6144, 7680, 9216
        x"1E00",  -- 390        4096, 6144, 7680, 9216
        x"2400",  -- 391        4096, 6144, 7680, 9216
        x"0014",  -- 392 eg     20, 0, 0, 0
        x"0000",  -- 393        20, 0, 0, 0
        x"0000",  -- 394        20, 0, 0, 0
        x"0000",  -- 395        20, 0, 0, 0
        x"0000",  -- 396 go     0, 9760, 7568, 7568
        x"2620",  -- 397        0, 9760, 7568, 7568
        x"1D90",  -- 398        0, 9760, 7568, 7568
        x"1D90",  -- 399        0, 9760, 7568, 7568
        x"0000",  -- 400 bs0    0, 4096, -4096, -4096
        x"1000",  -- 401        0, 4096, -4096, -4096
        x"F000",  -- 402        0, 4096, -4096, -4096
        x"F000",  -- 403        0, 4096, -4096, -4096
        x"0000",  -- 404 bs1    0, 0, 0, -3072
        x"0000",  -- 405        0, 0, 0, -3072
        x"0000",  -- 406        0, 0, 0, -3072
        x"F400",  -- 407        0, 0, 0, -3072
        x"0000",  -- 408 bs2    0, -5120, 4096, -2048
        x"EC00",  -- 409        0, -5120, 4096, -2048
        x"1000",  -- 410        0, -5120, 4096, -2048
        x"F800",  -- 411        0, -5120, 4096, -2048
        x"0000",  -- 412 bs3    0, 0, 0, 4096
        x"0000",  -- 413        0, 0, 0, 4096
        x"0000",  -- 414        0, 0, 0, 4096
        x"1000",  -- 415        0, 0, 0, 4096
        x"1DEC",  -- 416 bo0    7660, 4320, 2760, 2760
        x"10E0",  -- 417        7660, 4320, 2760, 2760
        x"0AC8",  -- 418        7660, 4320, 2760, 2760
        x"0AC8",  -- 419        7660, 4320, 2760, 2760
        x"1DEC",  -- 420 bo1    7660, 7680, 7680, 5320
        x"1E00",  -- 421        7660, 7680, 7680, 5320
        x"1E00",  -- 422        7660, 7680, 7680, 5320
        x"14C8",  -- 423        7660, 7680, 7680, 5320
        x"1DEC",  -- 424 bo2    7660, 3740, 4220, 2640
        x"0E9C",  -- 425        7660, 3740, 4220, 2640
        x"107C",  -- 426        7660, 3740, 4220, 2640
        x"0A50",  -- 427        7660, 3740, 4220, 2640
        x"1DEC",  -- 428 bo3    7660, 7680, 7680, 4220
        x"1E00",  -- 429        7660, 7680, 7680, 4220
        x"1E00",  -- 430        7660, 7680, 7680, 4220
        x"107C",  -- 431        7660, 7680, 7680, 4220
        x"6400",  -- 432 oxt    25600, 25600, 17920, 17920
        x"6400",  -- 433        25600, 25600, 17920, 17920
        x"4600",  -- 434        25600, 25600, 17920, 17920
        x"4600",  -- 435        25600, 25600, 17920, 17920
        x"4000",  -- 436 olt    16384, 18432, 16384, 16384
        x"4800",  -- 437        16384, 18432, 16384, 16384
        x"4000",  -- 438        16384, 18432, 16384, 16384
        x"4000",  -- 439        16384, 18432, 16384, 16384
        x"0000",  -- 440 rtm    0, 342, 684, 0
        x"0156",  -- 441        0, 342, 684, 0
        x"02AC",  -- 442        0, 342, 684, 0
        x"0000",  -- 443        0, 342, 684, 0
        x"0000",  -- 444 rsh    0, 960, 1920, 0
        x"03C0",  -- 445        0, 960, 1920, 0
        x"0780",  -- 446        0, 960, 1920, 0
        x"0000",  -- 447        0, 960, 1920, 0
        x"0000",  -- 448 y      0
        x"0000",  -- 449 dy     0
        x"0000",  -- 450 du     0
        x"0000",  -- 451 dl     0
        x"0000",  -- 452 dh     0
        x"0000",  -- 453 od     0
        x"0000",  -- 454 cu     0
        x"0000",  -- 455 sp     0
        x"0000",  -- 456 sl     0
        x"0000",  -- 457 rp     0
        x"1D60",  -- 458 oy     7520
        x"0000",  -- 459 oq     0
        x"2BC0",  -- 460 ohz    11200
        x"0000",  -- 461 pg     0
        x"59D8",  -- 462 r      23000
        x"16CC",  -- 463 g      5836
        x"0000",  -- 464 ph     0
        x"0000",  -- 465 fc     0
        x"0000",  -- 466 tm     0
        x"0000",  -- 467 sh     0
        x"0000",  -- 468 xv     0
        x"0000",  -- 469 t      0
        x"0000",  -- 470 u      0
        x"0000",  -- 471 zero   0
        x"0001",  -- 472 one    1
        x"0003",  -- 473 three  3
        x"0011",  -- 474 c17    17
        x"0014",  -- 475 c20    20
        x"001F",  -- 476 c31    31
        x"0020",  -- 477 c32    32
        x"003C",  -- 478 c60    60
        x"003F",  -- 479 c63    63
        x"0050",  -- 480 c80    80
        x"0080",  -- 481 c128   128
        x"008A",  -- 482 c138   138
        x"009A",  -- 483 c154   154
        x"00C0",  -- 484 c192   192
        x"00C8",  -- 485 c200   200
        x"0100",  -- 486 c256   256
        x"0200",  -- 487 c512   512
        x"0640",  -- 488 c1600  1600
        x"064E",  -- 489 c1614  1614
        x"00E1",  -- 490 c225   225
        x"0800",  -- 491 c2048  2048
        x"09BA",  -- 492 c2490  2490
        x"1000",  -- 493 c4096  4096
        x"71C7",  -- 494 c4444  29127
        x"023E",  -- 495 c574   574
        x"18CA",  -- 496 c6346  6346
        x"18D8",  -- 497 c6360  6360
        x"1E00",  -- 498 c7680  7680
        x"21C0",  -- 499 c8640  8640
        x"2AAB",  -- 500 c10923 10923
        x"4000",  -- 501 c16384 16384
        x"4380",  -- 502 c17280 17280
        x"6560",  -- 503 cmax   25952
        x"7FFF",  -- 504 c7fff  16#7FFF#
        others => x"0000"
        -- >>>
    );
    ---------------------------------------------------------------------------
    signal s_syq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_shq  : std_logic_vector(31 downto 0) := (others => '0');
    signal s_stq, s_sr : std_logic_vector(23 downto 0) := (others => '0');
    signal s_q0, s_q1, s_q2, s_cuq, s_cvq : std_logic_vector(3 downto 0) := (others => '0');
    signal s_rbq, s_tbq, s_rnq, s_plq, s_nwq, s_pmq : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;                       -- no RAM is read where it is being written (or it does not matter what comes out)
    attribute no_rw_check of r_sy, r_sh, r_st, r_s0, r_s1x, r_s2, r_rb, r_tb, r_rn, r_cu, r_cv, r_pl, r_nw, r_pm : signal is true;

    -- timing class
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";            -- lines a frame: 1080 / 720 / 576 / 480
    signal s_il   : std_logic := '0';                                -- interlaced: half the lines a field
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
    signal s_vstep : unsigned(2 downto 0) := "010";                  -- units a pixel, in halves
    signal s_cwm  : unsigned(1 downto 0) := "11";                    -- a column's width in pixels - 1
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_ac   : std_logic_vector(2 downto 0) := "010";           -- the averages' step a line, eighths

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_go   : std_logic;
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    -- input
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
    signal o_y    : unsigned(11 downto 0) := (others => '0');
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

    -- the processor and what it hands out
    signal c_on, c_ok : std_logic := '0';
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
    signal x_x, x_thr, x_low, x_g, x_ptr, x_tab, x_cam, x_nc, x_fc, x_bk, x_lo, x_lk, x_pag, x_fb, x_fp, x_tm, x_ink : std_logic;
    signal s_low  : unsigned(10 downto 0) := to_unsigned(128, 11);   -- the dark bound
    signal s_g    : unsigned(9 downto 0) := to_unsigned(182, 10);    -- gain x 128
    signal s_cam  : unsigned(3 downto 0) := "1000";                  -- camera strength, 0 .. 8 (colours)
    signal s_nc   : unsigned(5 downto 0) := (others => '0');         -- what is left of it, 0 .. 63
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s
    signal s_bk   : unsigned(6 downto 0) := to_unsigned(70, 7);      -- solid black below this
    signal s_lo   : unsigned(5 downto 0) := to_unsigned(20, 6);      -- outlines above this slope: the live panel
    signal s_lk   : unsigned(6 downto 0) := to_unsigned(38, 7);      -- the others
    signal s_pag  : unsigned(1 downto 0) := "00";
    signal s_ink  : unsigned(2 downto 0) := "000";
    signal s_fb   : unsigned(6 downto 0) := to_unsigned(127, 7);     -- lines of force: where they start, 8 units a step
    signal s_fp   : signed(6 downto 0) := (others => '0');           -- how many of them
    signal s_tm   : unsigned(13 downto 0) := (others => '0');        -- the time of their drawing
    signal s_thr  : unsigned(9 downto 0) := to_unsigned(128, 10);
    signal s_inv  : std_logic := '0';
    signal s_byd  : std_logic := '0';
    signal s_cnt  : unsigned(9 downto 0) := (others => '0');         -- stops at 512
    signal t_st, t_s1 : unsigned(5 downto 0) := (others => '1');     -- the step of the loader
    signal t_ra, t_wp : unsigned(7 downto 0) := (others => '0');

    -- the ring's ends
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto C_N + 18) := (others => '1');
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_N + 20) := (others => '0');
    signal s_fd   : unsigned(5 downto 0);

    -- columns
    signal u_p    : unsigned(1 downto 0) := "00";
    signal u_s, m_c, m_c1, m_s, m_v : unsigned(11 downto 0) := (others => '0');
    signal u_k    : std_logic_vector(9 downto 0) := (others => '0');
    signal u_cr, u_cw : unsigned(8 downto 0) := (others => '0');
    signal m_d    : signed(12 downto 0) := (others => '0');
    signal m_p    : signed(15 downto 0) := (others => '0');
    signal e_p, e_s, e_h, e_s1, e_s2, e_r, e_r1 : unsigned(11 downto 0) := (others => '0');
    signal e_d    : signed(12 downto 0) := (others => '0');
    signal e_q    : signed(15 downto 0) := (others => '0');
    signal s_sta  : unsigned(8 downto 0);

    -- the own scene
    signal o_q    : signed(21 downto 0) := (others => '0');
    signal o_l    : signed(13 downto 0) := (others => '0');
    signal o_lt   : signed(8 downto 0) := (others => '0');
    signal o_a    : signed(9 downto 0) := (others => '0');
    signal o_b, o_v : unsigned(7 downto 0) := (others => '0');

    -- columns read back
    signal g_p    : unsigned(1 downto 0) := "00";
    signal g_c    : unsigned(8 downto 0) := (others => '0');
    signal g_k    : std_logic_vector(7 downto 0) := (others => '0');
    signal g_a, g_h1, g_h2, g_h3 : unsigned(9 downto 0) := (others => '0');
    signal g_b, g_b1, g_b2 : signed(9 downto 0) := (others => '0');
    signal g_nx, g_ny : signed(9 downto 0);
    signal g_dx   : signed(10 downto 0);
    signal g_e    : signed(10 downto 0) := (others => '0');
    signal g_mr, g_m, g_w : unsigned(10 downto 0) := (others => '0');
    signal g_u    : unsigned(15 downto 0) := (others => '0');
    signal g_l0, g_l1 : unsigned(7 downto 0) := (others => '0');

    -- the place on the page
    signal w_x    : unsigned(12 downto 0) := (others => '0');        -- half units, t7
    signal w_g, w_ga : signed(17 downto 0) := (others => '0');       -- below the gutter, 128 a unit
    signal w_h, w_hq, w_p, w_ls, w_re : std_logic := '0';
    signal w_df   : signed(14 downto 0) := (others => '0');          -- past the border w_b, 4 a unit, t8
    signal w_b    : unsigned(13 downto 0) := (others => '0');
    signal w_d1, w_d2, w_d3, w_dx, w_ey, w_fd : unsigned(5 downto 0) := (others => '0');
    signal w_m, w_n : unsigned(1 downto 0) := "00";
    signal p_cx   : unsigned(10 downto 0) := (others => '0');
    signal p_z, p_z2, p_spt, p_spt2 : unsigned(1 downto 0) := "00";
    signal p_z1, p_ny, p_nz, p_own, p_own2, p_foc, p_foc2 : std_logic := '0';
    signal p_a, p_a1, p_b, p_c, p_o, p_u : unsigned(12 downto 0) := (others => '0');
    signal p_dy   : signed(14 downto 0) := (others => '0');          -- the line's height above the panel's middle, 8 a unit
    signal p_yl   : std_logic_vector(1 downto 0) := "00";

    -- cells of light and colour on their way
    signal l_h    : std_logic_vector(5 downto 0) := (others => '0');
    signal l_hf, l_wd : unsigned(7 downto 0) := (others => '0');
    signal l_we, l_re : std_logic := '0';
    signal l_i    : unsigned(6 downto 0) := (others => '0');
    signal h_ev   : std_logic;
    signal h_1, h_2, h_re : std_logic := '0';
    signal h_xq   : std_logic_vector(2 downto 0) := (others => '0');
    signal h_ix   : unsigned(4 downto 0) := (others => '0');
    signal h_x    : signed(7 downto 0) := (others => '0');
    signal h_a, h_b : signed(10 downto 0) := (others => '0');
    signal k_ra   : unsigned(7 downto 0);
    signal k_on, k_v1, k_v2, k_we : std_logic := '0';
    signal k_c, k_wa, k_n : unsigned(7 downto 0) := (others => '0');
    signal k_h1   : std_logic_vector(1 downto 0) := "00";
    signal k_o, k_wd : std_logic_vector(3 downto 0) := (others => '0');
    signal k_t    : unsigned(4 downto 0) := to_unsigned(29, 5);
    signal k_m    : unsigned(1 downto 0) := "10";

    -- the kept picture read back
    signal q_t, q_t0, q_t2 : unsigned(4 downto 0) := (others => '0');
    signal q_a0, q_a1, q_a2 : unsigned(4 downto 0);
    signal q_m, q_n : unsigned(1 downto 0) := "00";
    signal q_f    : unsigned(3 downto 0) := (others => '0');
    signal q_l, q_e : std_logic := '0';
    signal q_c    : unsigned(6 downto 0) := (others => '0');
    signal q_a    : unsigned(6 downto 0);
    signal q_w0   : unsigned(4 downto 0) := (others => '0');
    signal q_w2   : unsigned(3 downto 0) := (others => '0');
    signal j_v    : std_logic_vector(9 downto 1) := (others => '0');
    signal j_0, j_1, j_2, j_r1, j_r2, j_r3 : unsigned(3 downto 0) := (others => '0');
    signal j_d0, j_d1, j_d2, j_d3 : signed(4 downto 0) := (others => '0');
    signal j_e    : signed(5 downto 0) := (others => '0');
    signal j_p0   : signed(9 downto 0) := (others => '0');
    signal j_p1   : signed(8 downto 0) := (others => '0');
    signal j_p2   : signed(9 downto 0) := (others => '0');
    signal j_s    : signed(10 downto 0) := (others => '0');
    signal j_a    : unsigned(7 downto 0) := (others => '0');
    signal j_g    : signed(8 downto 0) := (others => '0');

    -- the colours read back
    signal y_t, y_t0, y_c0 : unsigned(4 downto 0) := (others => '0');
    signal y_ra   : unsigned(9 downto 0);
    signal y_ft, y_f, y_f1, y_f2 : unsigned(3 downto 0) := (others => '0');
    signal y_l, y_e, y_t1 : std_logic := '0';
    signal y_n    : unsigned(2 downto 0) := (others => '0');
    signal y_v    : std_logic_vector(7 downto 1) := (others => '0');
    signal y_u1, y_u2, y_u3, y_v1, y_v2, y_a0, y_a1 : unsigned(3 downto 0) := (others => '0');
    signal y_dr   : signed(4 downto 0) := (others => '0');
    signal y_pr   : signed(8 downto 0) := (others => '0');
    signal y_s, y_s1, y_lu, y_lv, y_ru, y_rv, y_b0, y_b1, y_c : unsigned(7 downto 0) := (others => '0');
    signal y_d    : signed(8 downto 0) := (others => '0');
    signal y_p    : signed(12 downto 0) := (others => '0');
    signal y_r, y_b : signed(7 downto 0) := (others => '0');
    signal y_cr, y_cg, y_cb : signed(9 downto 0) := (others => '0');
    signal y_q0, y_q1, y_q2, y_q3, y_q4, y_q5 : std_logic_vector(5 downto 0) := (others => '0');

    -- brightness and slopes at the pixel, ink
    signal n_p    : unsigned(1 downto 0) := "00";
    signal n_x0, n_x1, n_y0, n_y1, n_xa, n_xb, n_xc, n_ya, n_yb, n_gx, n_gy : signed(9 downto 0) := (others => '0');
    signal n_ex, n_ey, n_sx : signed(10 downto 0) := (others => '0');
    signal n_px, n_py, n_pl : signed(14 downto 0) := (others => '0');
    signal n_f1, n_f2, n_f3, n_f4 : unsigned(3 downto 0) := (others => '0');
    signal n_a1, n_a2, n_m0, n_m, n_b1, n_b2, n_l : unsigned(7 downto 0) := (others => '0');
    signal n_g1   : signed(8 downto 0) := (others => '0');
    signal i_ax, i_ay, i_mx, i_mn : unsigned(6 downto 0) := (others => '0');
    signal i_mg   : unsigned(7 downto 0) := (others => '0');
    signal i_e, i_t : signed(8 downto 0) := (others => '0');
    signal i_w1, i_w2, i_wa, i_wb : unsigned(5 downto 0) := (others => '0');
    signal i_wc, i_wd : unsigned(3 downto 0) := (others => '0');
    signal i_we   : unsigned(4 downto 0) := (others => '0');
    signal i_th   : unsigned(6 downto 0) := (others => '0');
    signal i_ie, i_is, i_id, i_o, i_i, i_i2, i_i3, i_r, i_du, i_dv, i_dx, i_dn : unsigned(4 downto 0) := (others => '0');
    signal i_dl   : unsigned(5 downto 0) := (others => '0');
    signal i_a, i_u, i_v : unsigned(11 downto 0) := (others => '0');
    signal i_dt, i_d1, i_d2, i_d3, i_d4, i_d5, i_go : std_logic := '0';

    -- lines of force
    signal z_xs   : unsigned(13 downto 0) := (others => '0');          -- 8 a unit
    signal z_xd, z_x0, z_x1, z_x2, z_x3, z_x4, z_x5, z_x6, z_y0, z_y1 : signed(14 downto 0) := (others => '0');
    signal z_y2   : signed(13 downto 0) := (others => '0');
    signal z_y3   : signed(12 downto 0) := (others => '0');
    signal z_y4, z_y5 : signed(11 downto 0) := (others => '0');
    signal z_y6, z_x7 : signed(10 downto 0) := (others => '0');
    signal z_y8   : signed(8 downto 0) := (others => '0');
    signal z_ya   : signed(6 downto 0) := (others => '0');
    signal z_xa   : signed(5 downto 0) := (others => '0');
    signal z_neg  : std_logic_vector(1 downto 0) := "00";
    signal z_d0   : std_logic_vector(8 downto 0) := (others => '0');
    signal z_d1   : std_logic_vector(7 downto 0) := (others => '0');
    signal z_d2   : std_logic_vector(6 downto 0) := (others => '0');
    signal z_d3   : std_logic_vector(5 downto 0) := (others => '0');
    signal z_d4   : std_logic_vector(4 downto 0) := (others => '0');
    signal z_d5   : std_logic_vector(3 downto 0) := (others => '0');
    signal z_d6, z_d7 : std_logic_vector(2 downto 0) := (others => '0');
    signal z_d8, z_d9 : std_logic_vector(1 downto 0) := (others => '0');
    signal z_da, z_db : std_logic := '0';
    signal z_s17  : std_logic;
    signal z_a5   : unsigned(12 downto 0) := (others => '0');
    signal z_n    : unsigned(13 downto 0) := (others => '0');
    signal z_lo   : signed(6 downto 0) := (others => '0');
    signal z_r    : unsigned(7 downto 0);
    signal z_f, f_e : unsigned(5 downto 0);
    signal f_rf, f_rp : unsigned(5 downto 0) := (others => '0');
    signal f_ri, f_ix : unsigned(7 downto 0) := (others => '0');
    signal f_ra   : unsigned(7 downto 0);
    signal f_px   : unsigned(11 downto 0) := (others => '0');
    signal f_w    : std_logic_vector(15 downto 0) := (others => '0');
    signal f_cy, f_no, f_z : std_logic := '0';
    signal f_hs   : signed(6 downto 0) := (others => '0');
    signal f_o2   : signed(8 downto 0) := (others => '0');
    signal f_rb   : signed(9 downto 0) := (others => '0');
    signal f_wa, f_wb, f_wc, f_cv : unsigned(4 downto 0) := (others => '0');
    signal f_m    : signed(10 downto 0) := (others => '0');
    signal f_m1   : unsigned(6 downto 0) := (others => '0');
    signal f_c    : signed(7 downto 0) := (others => '0');
    signal f_b    : std_logic_vector(6 downto 0) := (others => '0');

    -- ink and paper
    signal d_i    : unsigned(4 downto 0) := (others => '0');
    signal d_fv   : std_logic_vector(3 downto 0) := (others => '0');
    signal d_fz, d_fr, d_f1, d_f2, d_f3, d_f4, d_f5, d_kf, d_nw : std_logic := '0';
    signal d_k0, d_k1, d_k2, d_k3, d_k4 : unsigned(3 downto 0) := (others => '0');
    signal d_a    : unsigned(6 downto 0) := (others => '0');
    signal d_pq, d_nq : std_logic_vector(15 downto 0) := (others => '0');
    signal d_nh   : unsigned(5 downto 0) := (others => '0');
    signal d_nc   : unsigned(1 downto 0) := (others => '0');
    signal d_na   : unsigned(7 downto 0) := (others => '0');
    signal d_py, d_y1, d_y2, d_y3 : unsigned(7 downto 0) := (others => '0');
    signal d_pc, d_c1, d_c2, d_c3 : signed(7 downto 0) := (others => '0');
    signal d_dy, d_dc : signed(8 downto 0) := (others => '0');
    signal d_ey, d_ec : signed(12 downto 0) := (others => '0');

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
                when 0 | 4      => s_vc <= "11"; s_vstep <= "100"; s_cwm <= "01"; s_wm1 <= to_unsigned(719, 11);     -- 480
                when 8 | 12     => s_vc <= "10"; s_vstep <= "100"; s_cwm <= "01"; s_wm1 <= to_unsigned(719, 11);     -- 576
                when 5 | 6 | 14 => s_vc <= "01"; s_vstep <= "011"; s_cwm <= "10"; s_wm1 <= to_unsigned(1279, 11);    -- 720p
                when others     => s_vc <= "00"; s_vstep <= "010"; s_cwm <= "11"; s_wm1 <= to_unsigned(1919, 11);    -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 | 1 | 2 | 10 => s_il <= '1';
                when others             => s_il <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is
                when 11 | 3 | 9 | 7 | 13 | 15 => s_slow <= '1';                -- 24 .. 30 fields a second
                when others                   => s_slow <= '0';
            end case;
            -- the averages' step down the screen, in eighths; quick in the first lines, so that nothing of the last field's bottom is left
            if s_ln(9 downto 3) = 0 or (s_vc(1) = '1' and s_il = '1') then
                s_ac <= "101";
            elsif s_vc(1) = '0' and s_il = '0' then
                s_ac <= "010";
            else
                s_ac <= "011";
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
        variable v_m, v_l : unsigned(6 downto 0);
        variable v_n  : std_logic;
    begin
        if rising_edge(clk) then
            -- the three phases at the line's start (1024 a period; the map's row count is the height)
            if t_s1 = 2 then o_y <= unsigned(s_tbq(11 downto 0)); end if;
            v_y  := o_y;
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
    -- The processor. Four clocks an instruction: address of the instruction, instruction, address of the number, number; it is used in the
    -- first clock of the next one, which waits while a multiplication (32) or a shift (2 a place) runs. Starts over at every field start,
    -- and at word 1 at the start of every line.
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
                when 6      => c_in <= x"000" & "000" & s_il;
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= "000000" & std_logic_vector(s_cnt);
                when 9      => c_in <= x"00" & "10" & not s_ln(0) & "00000";
                when 10     => c_in <= x"000" & "00" & s_vc;
                when 11     => c_in <= x"000" & "00" & s_slow & not s_slow;
                when others => c_in <= (others => '-');
            end case;

            c_we <= '0';
            c_ow <= '0';
            c_ex <= '0';
            if s_fld = '1' then
                c_ok <= '1';                                               -- (no line before the first field)
                c_on <= '1';
                c_ph  <= "00";
                c_pc  <= (others => '0');
                c_cnt <= (others => '0');
                c_mu  <= '0';
            elsif c_ok = '1' and s_av(5) = '1' and s_av(6) = '0' then
                c_on  <= '1';
                c_ph  <= "00";
                c_pc  <= to_unsigned(1, C_PMA);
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
    x_x   <= c_ow and c_ir(8) and c_ir(4);
    x_thr <= c_ow and c_ir(8) and c_ir(3);
    x_low <= c_ow and c_ir(8) and c_ir(2);
    x_g   <= c_ow and c_ir(8) and c_ir(1);
    x_ptr <= c_ow and c_ir(8) and c_ir(0);
    x_tab <= c_ow and c_ir(7) and c_ir(4);
    x_cam <= c_ow and c_ir(7) and c_ir(3);
    x_nc  <= c_ow and c_ir(7) and c_ir(2);
    x_fc  <= c_ow and c_ir(7) and c_ir(1);
    x_bk  <= c_ow and c_ir(7) and c_ir(0);
    x_lo  <= c_ow and c_ir(6) and c_ir(4);
    x_lk  <= c_ow and c_ir(6) and c_ir(3);
    x_pag <= c_ow and c_ir(6) and c_ir(2);
    x_fb  <= c_ow and c_ir(6) and c_ir(1);
    x_fp  <= c_ow and c_ir(6) and c_ir(0);
    x_tm  <= c_ow and c_ir(5) and c_ir(4);
    x_ink <= c_ow and c_ir(5) and c_ir(3);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if x_x   = '1' then c_xr  <= std_logic_vector(c_a(1 downto 0)); end if;
            if x_low = '1' then s_low <= unsigned(c_a(14 downto 4)); end if;
            if x_g   = '1' then s_g   <= unsigned(c_a(14 downto 5)); end if;
            if x_cam = '1' then s_cam <= unsigned(c_a(15 downto 12)); end if;
            if x_nc  = '1' then s_nc  <= unsigned(c_a(14 downto 9)) or (5 downto 0 => c_a(15)); end if;
            if x_fc  = '1' then s_fc  <= unsigned(c_a(12 downto 0)); end if;
            if x_bk  = '1' then s_bk  <= unsigned(c_a(6 downto 0)); end if;
            if x_lo  = '1' then s_lo  <= unsigned(c_a(5 downto 0)); end if;
            if x_lk  = '1' then s_lk  <= unsigned(c_a(6 downto 0)); end if;
            if x_pag = '1' then s_pag <= unsigned(c_a(1 downto 0)); end if;
            if x_ink = '1' then s_ink <= unsigned(c_a(2 downto 0)); end if;
            if x_fb  = '1' then s_fb  <= unsigned(c_a(10 downto 4)); end if;
            if x_fp  = '1' then s_fp  <= signed(c_a(6 downto 0)); end if;
            if x_tm  = '1' then s_tm  <= unsigned(c_a(15 downto 2)); end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The line table. After hsync (either edge: whichever comes last counts) the numbers of the line that comes next are fetched, then those of
    -- its first panel and the first border; along the line the walker asks for the next panel's when it is 12 units from a border, and for the
    -- next border 32 units behind it. What the later stages need of a panel is handed on when its first pixels have come that far.
    --   step  0 gutter    1, 3 dots, 4 their step    2 Osc    5, 6 own scene, 7 behind it, 8 its light    9, 10 speed lines    11 upper / lower edge
    --        16 panel: cx, scale, kind    17 rows of the scene here    18 height here    19 fy', spot    20 cy    21 fx'    23 border
    --        30, 36, 46 handed on    48 rest
    ---------------------------------------------------------------------------
    p_tba : process(t_st, s_ln, s_pag, s_vc, w_hq, w_m, w_n)
        variable b : std_logic;
        variable v : std_logic_vector(4 downto 0);
    begin
        b := s_ln(0);
        case to_integer(t_st(4 downto 0)) is
            when 0      => v := "01000";
            when 1      => v := "01001";
            when 2      => v := "10001";
            when 3      => v := "01010";
            when 4      => v := "00000";
            when 5      => v := "01011";
            when 6      => v := "00001";
            when 7      => v := "01100";
            when 8      => v := "01111";
            when 9      => v := "01101";
            when 10     => v := "00010";
            when 11     => v := "01110";
            when 17     => v := "10000";
            when 18     => v := "10010";
            when others => v := "00" & w_hq & std_logic_vector(w_n);
        end case;
        t_ra <= unsigned(std_logic_vector'("10" & b & v));
        case to_integer(t_st(4 downto 0)) is
            when 4 | 6 | 10 => t_ra <= unsigned(std_logic_vector'("110" & v));
            when 16         => t_ra <= unsigned(std_logic_vector'('0' & std_logic_vector(s_pag) & w_hq & std_logic_vector(w_m) & "00"));
            when 19         => t_ra <= unsigned(std_logic_vector'('0' & std_logic_vector(s_pag) & w_hq & std_logic_vector(w_m) & "01"));
            when 20         => t_ra <= unsigned(std_logic_vector'('0' & std_logic_vector(s_pag) & w_hq & std_logic_vector(w_m) & "11"));
            when 21         =>
                t_ra <= unsigned(std_logic_vector'('0' & std_logic_vector(s_pag) & w_hq & std_logic_vector(w_m) & "10"));
                if s_vc(1) = '1' then
                    t_ra <= unsigned(std_logic_vector'("111" & std_logic_vector(s_pag) & w_hq & std_logic_vector(w_m)));
                end if;
            when others     => null;
        end case;
    end process;

    p_rtb : process(clk)
    begin
        if rising_edge(clk) then
            if x_tab = '1' then
                r_tb(to_integer(t_wp)) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_tbq <= r_tb(to_integer(t_ra));
            if x_ptr = '1' then
                t_wp <= unsigned(c_a(7 downto 0));
            elsif x_tab = '1' then
                t_wp <= t_wp + 1;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Two rings. The long one carries avid (t4), syncs (t2) and the distance to the nearest border (t11); each comes out C_N later. The short one
    -- (8 clocks): the place in a cell, a wedge's distance and the place across it, half a cell's flag, a sign, the place in a colour cell; avid and
    -- syncs go through it twice.
    ---------------------------------------------------------------------------
    p_ring : process(clk)
    begin
        if rising_edge(clk) then
            r_sy(to_integer(s_wp)) <= "0000000" & std_logic_vector(w_fd) & g_avid & s2_vs & s2_hs;
            s_syq <= r_sy(to_integer(s_wp - (C_N - 1)));
            p_hs(C_LAT - 1 downto C_N + 19) <= p_hs(C_LAT - 2 downto C_N + 18);
            p_vs(C_LAT - 1 downto C_N + 19) <= p_vs(C_LAT - 2 downto C_N + 18);
            p_av(C_LAT - 1 downto C_N + 21) <= p_av(C_LAT - 2 downto C_N + 20);
        end if;
    end process;
    p_hs(C_N + 18) <= s_shq(21);
    p_vs(C_N + 18) <= s_shq(22);
    p_av(C_N + 20) <= s_shq(23);
    s_fd <= unsigned(s_syq(8 downto 3));

    p_rsh : process(clk)
    begin
        if rising_edge(clk) then
            r_sh(to_integer(s_wp)) <= '0' & std_logic_vector(y_f) & z_neg(1) & w_x(4) & '0' & s_shq(20 downto 18) & s_syq(2 downto 0) &
                                      std_logic_vector(z_f) & std_logic_vector(z_r) & std_logic_vector(p_u(5 downto 2));
            s_shq <= r_sh(to_integer(s_wp - 7));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Columns of 4 units (4.5 at 720 lines): 4, 3 or 2 pixels. K0 = the clock a column's sum is complete.
    --   K1 own scene less the picture   K2, K3 x (64 - K6)   K4 the column's light   K5 .. K9 two running averages, written back
    -- One subtract, multiply and add for both averages: the first at K5, the second (toward the first one as it was) at K6.
    ---------------------------------------------------------------------------
    p_col : process(clk)
        variable v_y : unsigned(10 downto 0);
        variable v_b : unsigned(11 downto 0);
        variable v_q, v_r : signed(15 downto 0);
        variable v_t : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            if s_av(5) = '0' or u_p = s_cwm then
                u_p <= "00";
            else
                u_p <= u_p + 1;
            end if;
            if s_vc(1) = '1' or (s_vc(0) = '1' and u_p(0) = '1') then       -- SD: twice two pixels; 720: 1 2 1
                v_y := s5_y & '0';
            else
                v_y := '0' & s5_y;
            end if;
            v_b := u_s;
            if u_p = 0 then
                v_b := (others => '0');
            end if;
            u_s <= v_b + v_y;
            u_k <= u_k(8 downto 0) & '0';
            if s_av(5) = '1' and u_p = s_cwm then
                u_k(0) <= '1';
            end if;
            -- camera strength
            if u_k(0) = '1' then
                m_c <= u_s;
                m_d <= signed(resize(o_v & "0000", 13)) - signed('0' & u_s);
            end if;
            m_c1 <= m_c;
            if u_k(1) = '1' then
                m_p <= f_mul(m_d, s_nc(2 downto 0));
            else
                m_p <= f_mul(m_d, s_nc(5 downto 3));
            end if;
            if u_k(2) = '1' then
                v_t := resize(m_p(15 downto 6), 12);
                m_s <= m_c1 + unsigned(v_t);
            end if;
            if u_k(3) = '1' then
                m_v <= m_s + unsigned(m_p(14 downto 3));
            end if;
            -- the averages
            s_sr <= s_stq;
            if u_k(4) = '1' then
                e_p <= m_v;
                e_s <= unsigned(s_sr(23 downto 12));
                e_h <= unsigned(s_sr(11 downto 0));
            else
                e_p <= e_s;
                e_s <= e_h;
            end if;
            e_s1 <= e_s;
            e_s2 <= e_s1;
            e_d  <= f_s(e_p) - f_s(e_s);
            if s_ac(2) = '1' then
                v_q := resize(e_d & "00", 16);
            else
                v_q := resize(e_d & '0', 16);
            end if;
            v_r := (others => '0');
            if s_ac(0) = '1' then
                v_r := resize(e_d, 16);
            end if;
            e_q  <= v_q + v_r;
            e_r  <= e_s2 + unsigned(e_q(14 downto 3));
            e_r1 <= e_r;
            if g_go = '1' then
                u_cr <= (others => '0');
                u_cw <= (others => '0');
            else
                if u_k(2) = '1' then u_cr <= u_cr + 1; end if;
                if u_k(9) = '1' then u_cw <= u_cw + 1; end if;
            end if;
        end if;
    end process;

    s_sta <= u_cr when u_k(2) = '1' else g_c;

    p_rst : process(clk)
    begin
        if rising_edge(clk) then
            if u_k(9) = '1' then
                r_st(to_integer(u_cw)) <= std_logic_vector(e_r1 & e_r);
            end if;
            s_stq <= r_st(to_integer(s_sta));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The program's own scene: a sphere lit from the upper left over a horizon. o_q = ((x - its middle)^2 + (y - its middle)^2 - radius^2) / 64
    -- by adding up along the line; below 0 inside the sphere, and there -o_q is the square of its height. The light changes slowly, or it is inked.
    ---------------------------------------------------------------------------
    p_scn : process(clk)
        variable v_a : signed(9 downto 0);
        variable v_s : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            if t_s1 = 5 then
                o_q <= signed(s_tbq) & "000000";
            elsif u_k(0) = '1' then
                o_q <= o_q + o_l;
            end if;
            if t_s1 = 6 then
                o_l <= signed(s_tbq(13 downto 0));
            elsif u_k(0) = '1' then
                if s_vc = "01" then
                    o_l <= o_l + 40;
                else
                    o_l <= o_l + 32;
                end if;
            end if;
            if t_s1 = 7 then o_b <= unsigned(s_tbq(7 downto 0)); end if;
            if t_s1 = 8 then o_lt <= signed(s_tbq(15 downto 7)); end if;
            o_a <= resize(o_lt, 10) - resize(o_l(13 downto 5), 10);
            v_a := signed(std_logic_vector'("0000" & not std_logic_vector(o_q(16 downto 11))));
            v_s := resize(o_a, 11) + resize(v_a, 11);
            if o_q(20 downto 12) = (8 downto 0 => o_q(21)) then              -- the edge: black, soft over two columns to both sides
                o_v <= unsigned(o_q(11 downto 4)) xor (7 downto 0 => o_q(21));
            elsif o_q(21) = '0' then
                o_v <= o_b;
            elsif v_s(10) = '1' then
                o_v <= (others => '0');
            elsif v_s(9 downto 8) /= "00" then
                o_v <= (others => '1');
            else
                o_v <= unsigned(v_s(7 downto 0));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The columns read back (two ahead of the pixel at t14). Slope across: from 1.5 columns to the left to 1.5 to the right; slope down: the
    -- first average runs ahead of the second. Both, and the levelled light, for the border between two columns; p_lin goes straight between them.
    ---------------------------------------------------------------------------
    p_get : process(clk)
        variable v_b : signed(12 downto 0);
        variable v_m : signed(12 downto 0);
        variable v_g : unsigned(4 downto 0);
        variable v_l : unsigned(16 downto 0);
    begin
        if rising_edge(clk) then
            if s_av(14) = '0' or g_p = s_cwm then
                g_p <= "00";
            else
                g_p <= g_p + 1;
            end if;
            -- column 0 until the line starts, 1 at t12, 2 at t14; nothing beyond the last one
            if s_av(14 downto 11) = "0000" then
                g_c <= (others => '0');
            elsif (s_av(14) = '1' and g_p = s_cwm and s_av(5) = '1') or (s_av(14) = '0' and (s_av(13) = '1' or s_av(12) = '0')) then
                g_c <= g_c + 1;
            end if;
            g_k <= g_k(6 downto 0) & '0';
            if (s_av(14) = '1' and g_p = 0) or (s_av(14) = '0' and ((s_av(12) = '1' and s_av(13) = '0') or (s_av(8) = '0' and s_x(1 downto 0) = 1))) then
                g_k(1) <= '1';
            end if;
            -- t17
            g_a <= resize(shift_right(resize(unsigned(s_sr(23 downto 12)), 13) + resize(unsigned(s_sr(11 downto 0)), 13), 3), 10);
            v_b := f_s(unsigned(s_sr(23 downto 12))) - f_s(unsigned(s_sr(11 downto 0)));
            g_b <= f_lim(v_b(12 downto 1), 10);
            if g_k(3) = '1' then
                g_h1 <= g_a;  g_h2 <= g_h1;  g_h3 <= g_h2;
                g_b1 <= g_b;  g_b2 <= g_b1;
            end if;
            g_e <= resize(g_b1, 11) + resize(g_b2, 11);
            g_mr <= resize(g_h1, 11) + resize(g_h2, 11);
            -- t18: less the dark bound, then x gain in two halves
            v_m := resize(f_s(g_mr), 13) - resize(f_s(s_low), 13);
            if g_k(3) = '1' then
                g_m <= unsigned(v_m(10 downto 0));
                if v_m(12) = '1' then
                    g_m <= (others => '0');
                end if;
            end if;
            if g_k(4) = '1' then v_g := s_g(4 downto 0); else v_g := s_g(9 downto 5); end if;
            g_u <= unsigned(f_mul(signed('0' & g_m), v_g)(15 downto 0));
            if g_k(5) = '1' then
                g_w <= g_u(15 downto 5);
            end if;
            -- t21
            v_l := resize(g_w, 17) + g_u;
            if g_k(6) = '1' then
                g_l1 <= v_l(12 downto 5);
                if v_l(16 downto 13) /= 0 then
                    g_l1 <= (others => '1');
                end if;
                g_l0 <= g_l1;
            end if;
        end if;
    end process;

    -- slopes at the border c | c + 1, 512 = the full light in 12 units
    g_dx <= f_s(g_a) - f_s(g_h3);
    g_nx <= g_dx(10 downto 1);
    g_ny <= resize(g_e(10 downto 2), 10) + resize(g_e(10 downto 3) and (7 downto 0 => not s_vc(1) and not s_vc(0) and not s_il), 10);

    ---------------------------------------------------------------------------
    -- The place on the page (w_x, half units, at t7) and how far it is from the nearest border: w_fd, quarters of a unit up to 63, at t11.
    -- w_g: the distance below the gutter, 128 a unit.  w_df: past the border w_b, 4 a unit, at t8
    ---------------------------------------------------------------------------
    p_plc : process(clk)
        variable v_e : std_logic;
        variable v_s : signed(4 downto 0);
        variable v_g : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            v_e := s_av(6) and s_av(7);
            if v_e = '1' then
                w_x <= w_x + s_vstep;
            else
                w_x <= "0000000000000";
                w_x(8 downto 5) <= (others => s_vc(1));
            end if;
            -- the gutter: 3/64 up or down
            case s_vc is
                when "00"   => v_s := to_signed(6, 5);
                when "01"   => v_s := to_signed(9, 5);
                when others => v_s := to_signed(12, 5);
            end case;
            if t_s1 = 0 then
                w_ga <= signed(s_tbq(14 downto 0)) & "000";
                w_g  <= (others => '0');
            else
                if s_pag(1) = '1' then
                    w_ga <= resize(-v_s, 18);
                else
                    w_ga <= resize(v_s, 18);
                end if;
                if t_s1 = 1 or v_e = '1' then
                    w_g <= w_g + w_ga;
                end if;
            end if;
            w_h  <= '0';
            if s_pag /= 0 and w_g(17) = '0' then
                w_h <= '1';
            end if;
            w_d1 <= f_sat(w_g(17 downto 5), 6);
            if s_pag = 0 then
                w_d1 <= (others => '1');
            end if;
            -- t8
            w_df <= signed('0' & w_x & '0') - signed('0' & w_b);
            -- t9, t10, t11
            w_dx <= f_sat(w_df, 6);
            w_d2 <= w_d1;
            if t_s1 = 11 then
                w_ey <= unsigned(s_tbq(5 downto 0));
                w_re <= s_tbq(14);
            end if;
            if w_dx < w_d2 then w_d3 <= w_dx; else w_d3 <= w_d2; end if;
            if w_d3 < w_ey then w_fd <= w_d3; else w_fd <= w_ey; end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The walk from panel to panel. w_m = the panel's number from the left, w_n = the border's, w_p = that border is behind
    ---------------------------------------------------------------------------
    p_wlk : process(clk)
        variable v_sw, v_nx : std_logic;
    begin
        if rising_edge(clk) then
            v_sw := '0';                                                   -- 12 units before it
            if w_df(14) = '0' or (w_df(13 downto 6) = "11111111" and w_df(5 downto 4) /= "00") then
                v_sw := '1';
            end if;
            v_nx := '0';                                                   -- 32 units behind it
            if w_df(14) = '0' and w_df(13 downto 7) /= 0 then
                v_nx := '1';
            end if;
            w_ls <= g_hsq xor data_in.hsync_n;
            t_s1 <= t_st;
            if w_ls = '1' then
                t_st <= (others => '0');
                w_m  <= "00";
                w_n  <= "00";
                w_p  <= '1';
            elsif t_st(5 downto 4) /= "11" then
                t_st <= t_st + 1;
                if t_st = 15 then
                    w_hq <= w_h;
                end if;
            elsif s_av(7) = '1' then
                if w_hq /= w_h then
                    w_hq <= w_h;
                    t_st <= to_unsigned(16, 6);
                elsif w_p = '1' and v_nx = '1' and w_n /= 3 then
                    w_n  <= w_n + 1;
                    w_p  <= '0';
                    t_st <= to_unsigned(23, 6);
                elsif w_p = '0' and v_sw = '1' then
                    w_m  <= w_m + 1;
                    w_p  <= '1';
                    t_st <= to_unsigned(16, 6);
                end if;
            end if;
            if t_s1 = 23 then
                w_b <= unsigned(s_tbq(13 downto 0));
                if s_vc(1) = '1' then                                      -- SD: the page's edges are 240 units further in
                    if w_n = 0 then
                        w_b(9 downto 6) <= (others => '1');
                    elsif s_tbq(12 downto 11) = "11" then
                        w_b(10 downto 6) <= "0100" & s_tbq(9);
                    end if;
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The place in the scene that a panel shows: (x, y) x scale + (fx', fy'). x goes through at every pixel, in cells of 16 units, 7.6;
    -- in between once the line (rows of 36 units, 5.8) and once, unscaled, its height above the panel's middle.
    -- p_a t8, p_b t9, p_c t10, p_u t11
    ---------------------------------------------------------------------------
    p_pos : process(clk)
        variable v_a : unsigned(12 downto 0);
        variable v_3 : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            if t_s1 = 16 then
                p_cx  <= unsigned(s_tbq(15 downto 5));
                p_z   <= unsigned(s_tbq(4 downto 3));
                p_own <= s_tbq(2);
                p_foc <= s_tbq(1) xor s_sw(0);
            end if;
            if t_s1 = 19 then
                p_spt <= unsigned(s_tbq(2 downto 1));
            end if;
            if t_s1 = 17 or t_s1 = 18 then
                p_a  <= unsigned(s_tbq(14 downto 2));
                p_yl <= s_tbq(1 downto 0);
            else
                p_a <= w_x(11 downto 0) & '0';
            end if;
            -- 1, 1 + 1/8, 1 + 1/2 + 1/8, 1 + 1/2 + 1/4
            p_z1 <= p_z(1) and not p_ny;
            p_ny <= '0';
            if t_s1 = 17 then p_ny <= '1'; end if;                         -- the height comes next: not scaled
            p_z2 <= "00";
            if p_nz = '0' then
                p_z2 <= p_z;
            end if;
            p_nz <= p_ny;
            p_b  <= p_a + (shift_right(p_a, 1) and (12 downto 0 => p_z1));
            p_a1 <= p_a;
            case p_z2 is
                when "00"   => v_a := (others => '0');
                when "11"   => v_a := shift_right(p_a1, 2);
                when others => v_a := shift_right(p_a1, 3);
            end case;
            p_c <= p_b + v_a;
            if t_s1 = 19 or t_s1 = 20 or t_s1 = 21 then
                p_o <= unsigned(s_tbq(15 downto 3));
            end if;
            p_u <= p_c + p_o;
            if t_s1 = 21 then                                              -- rows of 12 units: three to a word
                v_3   := resize(p_u(7 downto 0), 10) + resize(p_u(7 downto 0) & '0', 10);
                q_t   <= p_u(12 downto 8);
                q_m   <= v_3(9 downto 8);
                q_f   <= v_3(7 downto 4);
            end if;
            if t_s1 = 22 then
                p_dy  <= signed(p_u & unsigned(p_yl));
            end if;
            -- handed on (p_own2 before the panel's first columns come to p_lin)
            if t_st = 30 then
                p_own2 <= p_own;
            end if;
            if t_st = 36 then
                p_foc2 <= p_foc;
            end if;
            if t_st = 46 then
                p_spt2 <= p_spt;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Cells: the levelled light at 1/2 and at the end of each 16 units, on the last line of a row (the averages have looked after the rest).
    -- They wait in r_rb. The levels count on the same cells.
    ---------------------------------------------------------------------------
    p_cel : process(clk)
        variable v_s : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            l_h  <= l_h(4 downto 0) & s_shq(25);                              -- t16 .. t21
            l_we <= '0';
            v_s  := resize(l_hf, 9) + resize(g_l1, 9);
            if l_h(5 downto 4) = "01" then
                l_hf <= g_l1;
            end if;
            if l_h(5 downto 4) = "10" then
                l_wd <= v_s(8 downto 1);
                l_we <= l_re;
            end if;
            if g_go = '1' then
                l_re <= w_re;
                l_i  <= "000" & (3 downto 0 => s_vc(1));                    -- (SD begins with cell 15)
            elsif l_we = '1' then
                l_i  <= l_i + 1;
            end if;
            s_byd <= '0';
            if (g_mr(10 downto 1) xor (9 downto 0 => s_inv)) < s_thr then
                s_byd <= '1';
            end if;
            if x_thr = '1' then
                s_cnt <= (others => '0');
                s_thr <= unsigned(c_a(14 downto 5));
                s_inv <= c_xr(0);
            elsif l_we = '1' and s_byd = '1' and s_cnt(9) = '0' then
                s_cnt <= s_cnt + 1;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Colour cells of 64 x 36 units: 8 samples of Cr and of Cb along the last line of a row, of which only the first ones count when the camera
    -- strength is lower. One adder and two sums that change places. h_ev: the line enters a new cell, both sums are complete.
    ---------------------------------------------------------------------------
    h_ev <= (h_xq(2) and not w_x(6)) or (s_av(8) and not s_av(7));

    p_cch : process(clk)
        variable v_c : signed(8 downto 0);
    begin
        if rising_edge(clk) then
            h_xq <= std_logic_vector(w_x(6 downto 4));
            h_ix <= w_x(11 downto 7);
            h_1  <= w_x(4) xor h_xq(0);
            h_2  <= h_1;
            v_c := signed(s3_u);
            if h_1 = '0' then
                v_c := signed(s3_v);
            end if;
            h_x <= f_lim(v_c, 8);
            if w_x(6 downto 4) >= s_cam then
                h_x <= (others => '0');
            end if;
            if h_ev = '1' then
                h_a <= (others => '0');
                h_b <= (others => '0');
            elsif h_1 = '1' or h_2 = '1' then
                h_a <= h_b + resize(h_x, 11);
                h_b <= h_a;
            end if;
            if g_go = '1' then
                h_re <= w_re and k_m(0);
            end if;
        end if;
    end process;

    -- both kinds of cells wait here: 0 .. 127 light, 128 .. 159 colour
    p_rrb : process(clk)
        variable v_a : unsigned(7 downto 0);
        variable v_d : std_logic_vector(15 downto 0);
    begin
        if rising_edge(clk) then
            v_a := '0' & l_i;
            v_d := std_logic_vector(h_b(10 downto 3)) & std_logic_vector(l_wd);
            if h_ev = '1' then
                v_a := "100" & h_ix;
                v_d(7 downto 0) := std_logic_vector(h_a(10 downto 3));
            end if;
            if l_we = '1' or (h_ev = '1' and h_re = '1') then
                r_rb(to_integer(v_a)) <= v_d;
            end if;
            s_rbq <= r_rb(to_integer(k_ra));
        end if;
    end process;
    k_ra <= '0' & k_c(6 downto 0) when k_c(7) = '0' else "100" & k_c(5 downto 1);

    ---------------------------------------------------------------------------
    -- During the last line of a row the row above it is carried into the store, whenever no panel is reading: there a panel that shows the
    -- picture in its own place has no more use for it. A cell keeps its old value until the new one is 3/4 of a step away.
    -- After every third row the colours follow, Cr and Cb in turn, into the row k_t (so the row before the first one is the last field's last).
    ---------------------------------------------------------------------------
    p_cpy : process(clk)
        variable v_d : signed(8 downto 0);
    begin
        if rising_edge(clk) then
            k_v1 <= '0';
            if s_av(5) = '1' and s_av(6) = '0' then
                k_on <= w_re;
                k_c  <= "0000" & (3 downto 0 => s_vc(1));
                k_wa <= "0000" & (3 downto 0 => s_vc(1));
            elsif k_on = '1' and q_e = '0' and y_e = '0' then
                k_v1 <= '1';
                k_c  <= k_c + 1;
                if k_c(6 downto 0) = 127 and (k_c(7) = '1' or k_m /= 0) then
                    k_on <= '0';
                end if;
            end if;
            k_h1 <= k_c(7) & k_c(0);
            k_v2 <= k_v1;
            if k_h1(1) = '1' then
                if k_h1(0) = '0' then k_o <= s_cvq; else k_o <= s_cuq; end if;
            else
                case k_m is
                    when "00"   => k_o <= s_q0;
                    when "01"   => k_o <= s_q1;
                    when others => k_o <= s_q2;
                end case;
            end if;
            k_n <= unsigned(s_rbq(7 downto 0));
            if k_h1(1) = '1' then
                k_n(7) <= not s_rbq(7);
                if k_h1(0) = '0' then
                    k_n <= unsigned((not s_rbq(15)) & s_rbq(14 downto 8));
                end if;
            end if;
            v_d  := f_s(k_n) - signed(std_logic_vector'('0' & k_o & "1000"));                  -- from the middle of the old step: 12 either way
            k_we <= k_v2;
            k_wd <= std_logic_vector(k_n(7 downto 4));
            if v_d < 12 and v_d >= -12 then
                k_wd <= k_o;
            end if;
            if s_fld = '1' then
                k_t <= to_unsigned(29, 5);
                k_m <= "10";
            elsif k_we = '1' then
                k_wa <= k_wa + 1;
                if k_wa = 127 then
                    if k_m = 2 then
                        k_m <= "00";
                        if k_t = 29 then k_t <= (others => '0'); else k_t <= k_t + 1; end if;
                    else
                        k_m <= k_m + 1;
                    end if;
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Reading the store: the columns i - 1, i, i + 1 around the place p_u. A new one when i moves on, all three when a panel begins.
    -- Three rows at once: each is in a memory of its own.   q_c t12, s_q t13
    ---------------------------------------------------------------------------
    p_fet : process(clk)
        variable v_n : unsigned(1 downto 0);
        variable v_o : std_logic;
    begin
        if rising_edge(clk) then
            q_l <= p_u(6);
            v_n := q_n;
            if (p_u(6) xor q_l) = '1' and q_n /= 3 then
                v_n := q_n + 1;
            end if;
            q_e <= '0';
            if v_n /= 0 then
                q_e <= '1';
                q_n <= v_n - 1;
            end if;
            v_o := v_n(1) and v_n(0);
            q_c <= p_u(12 downto 6) + unsigned(std_logic_vector'((5 downto 0 => v_o) & v_n(0)));
            if t_s1 = 22 then
                q_n <= "11";
            end if;
            q_t0 <= q_t;
            q_t2 <= q_t;
            if q_m = 2 then q_t0 <= q_t + 1; end if;
            if q_m = 0 then q_t2 <= q_t - 1; end if;
        end if;
    end process;

    q_a  <= q_c when q_e = '1' else k_c(6 downto 0);
    q_a0 <= q_t0 when q_e = '1' else k_t;
    q_a1 <= q_t  when q_e = '1' else k_t;
    q_a2 <= q_t2 when q_e = '1' else k_t;

    p_rs0 : process(clk)
    begin
        if rising_edge(clk) then
            if k_we = '1' and k_wa(7) = '0' and k_m = "00" then
                r_s0(to_integer(k_t & k_wa(6 downto 0))) <= k_wd;
            end if;
            s_q0 <= r_s0(to_integer(q_a0 & q_a));
        end if;
    end process;

    p_rs1 : process(clk)
    begin
        if rising_edge(clk) then
            if k_we = '1' and k_wa(7) = '0' and k_m = "01" then
                r_s1x(to_integer(k_t & k_wa(6 downto 0))) <= k_wd;
            end if;
            s_q1 <= r_s1x(to_integer(q_a1 & q_a));
        end if;
    end process;

    p_rs2 : process(clk)
    begin
        if rising_edge(clk) then
            if k_we = '1' and k_wa(7) = '0' and k_m = "10" then
                r_s2(to_integer(k_t & k_wa(6 downto 0))) <= k_wd;
            end if;
            s_q2 <= r_s2(to_integer(q_a2 & q_a));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Down the screen: for each new column its brightness (steps of 16 from 8 to 248) and its slope (16 = a step a row), a quadratic B-spline
    -- through three rows:  j1 - (1 - f)^2 / 2 (j1 - j0) + f^2 / 2 (j2 - j1)   and   (j1 - j0) + f ((j2 - j1) - (j1 - j0))
    -- j t14, jd t15, jp t16, js t17, j_a, j_g t18
    ---------------------------------------------------------------------------
    p_ver : process(clk)
        type t_w is array (0 to 15) of unsigned(4 downto 0);
        variable v_w0, v_w2 : t_w;
        variable v_s : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            for i in 0 to 15 loop
                v_w0(i) := to_unsigned(((16 - i) * (16 - i) + 8) / 16, 5);
                v_w2(i) := to_unsigned((i * i + 8) / 16, 5);
            end loop;
            q_w0 <= v_w0(to_integer(q_f));
            q_w2 <= v_w2(to_integer(q_f))(3 downto 0);
            j_v  <= j_v(8 downto 1) & q_e;
            case q_m is
                when "00"   => j_0 <= unsigned(s_q2); j_1 <= unsigned(s_q0); j_2 <= unsigned(s_q1);
                when "01"   => j_0 <= unsigned(s_q0); j_1 <= unsigned(s_q1); j_2 <= unsigned(s_q2);
                when others => j_0 <= unsigned(s_q1); j_1 <= unsigned(s_q2); j_2 <= unsigned(s_q0);
            end case;
            j_d0 <= f_s(j_1) - f_s(j_0);
            j_d1 <= f_s(j_2) - f_s(j_1);
            j_r1 <= j_1;
            j_p0 <= f_mul(j_d0, q_w0);
            j_p1 <= f_mul(j_d1, q_w2);
            j_e  <= resize(j_d1, 6) - resize(j_d0, 6);
            j_r2 <= j_r1;
            j_d2 <= j_d0;
            j_s  <= resize(j_p1, 11) - resize(j_p0, 11);
            j_p2 <= f_mul(j_e, q_f);
            j_r3 <= j_r2;
            j_d3 <= j_d2;
            j_a  <= unsigned'(j_r3 & "1000") + unsigned(j_s(8 downto 1));
            v_s  := resize(j_d3 & "0000", 10) + resize(j_p2, 10);
            j_g  <= v_s(8 downto 0);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Colour Page: the kept colours at the place p_u, straight between two rows (once a column) and between two columns (Cr and Cb in turn,
    -- pixel by pixel), added to the light; red, green and blue cut into four flat steps each = the number of a paper in r_pl.
    -- A column is fetched when the place passes the middle of a cell, two of them when a panel begins: two rows each.
    -- y_ra, y_e t13    the columns stand at t21    y_c t24    y_r, y_b t25    red .. blue t26, cut t27
    ---------------------------------------------------------------------------
    p_cfe : process(clk)
        variable v_a, v_b : unsigned(3 downto 0);
        variable v_x : unsigned(4 downto 0);
        variable v_l, v_r : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            if t_s1 = 21 then
                y_t  <= p_u(12 downto 8) + ("0000" & p_u(7));
                y_ft <= (not p_u(7)) & p_u(6 downto 4);
            end if;
            y_l <= p_u(7);
            if t_s1 = 22 or (p_u(7) = '1' and y_l = '0' and y_n /= 0) then
                y_n <= to_unsigned(4, 3);
            elsif p_u(7) = '1' and y_l = '0' then
                y_n <= to_unsigned(2, 3);
            elsif y_n /= 0 then
                y_n <= y_n - 1;
            end if;
            y_e <= '0';
            if y_n /= 0 then
                y_e <= '1';
            end if;
            if y_n = 1 or y_n = 2 then                                      -- (4, 3 the left one, 2, 1 the right one)
                v_x := p_u(12 downto 8) + ("0000" & p_u(7));
                if v_x(4 downto 1) = "1111" then
                    v_x := "11101";                                         -- nothing beyond 0 .. 29, at SD 4 .. 25
                elsif s_vc(1) = '1' and v_x(4 downto 1) = "1101" then
                    v_x := "11001";
                end if;
                y_c0 <= v_x;
            elsif y_n(0) = '0' then
                v_x := p_u(12 downto 8) - ("0000" & not p_u(7));
                if v_x(4 downto 1) = "1111" then
                    v_x := "00000";
                elsif s_vc(1) = '1' and v_x(4 downto 1) = "0001" then
                    v_x := "00100";
                end if;
                y_c0 <= v_x;
            end if;
            v_x := y_t + ("0000" & y_n(0));
            if v_x(4 downto 1) = "1111" then
                v_x := "00000";
            end if;
            y_t0 <= v_x;
            y_t1 <= not y_n(0);                                             -- the first of two rows
            y_v  <= y_v(6 downto 1) & (y_e and y_t1);
            -- two rows
            y_u1 <= unsigned(s_cuq);  y_u2 <= y_u1;  y_u3 <= y_u2;
            y_v1 <= unsigned(s_cvq);  y_v2 <= y_v1;
            if y_v(3) = '1' then
                v_a := y_v2;  v_b := y_v1;
            else
                v_a := y_u3;  v_b := y_u2;
            end if;
            y_dr <= f_s(v_b) - f_s(v_a);
            y_a0 <= v_a;
            y_pr <= f_mul(y_dr, y_ft);
            y_a1 <= y_a0;
            y_s  <= unsigned'(y_a1 & "1000") + unsigned(y_pr(7 downto 0));
            y_s1 <= y_s;
            if y_v(7) = '1' then
                y_lv <= y_rv;  y_rv <= y_s1;
                y_lu <= y_ru;  y_ru <= y_s;
            end if;
            -- two columns
            y_f  <= (not p_u(7)) & p_u(6 downto 4);
            y_f1 <= unsigned(s_shq(30 downto 27));
            if s_x(0) = '1' then
                v_l := y_lv;  v_r := y_rv;
            else
                v_l := y_lu;  v_r := y_ru;
            end if;
            y_d  <= f_s(v_r) - f_s(v_l);
            y_b0 <= v_l;
            y_f2 <= y_f1;
            y_p  <= f_mul(y_d, y_f2);
            y_b1 <= y_b0;
            y_c  <= y_b1 + unsigned(y_p(11 downto 4));
            if s_x(0) = '0' then
                y_r <= signed((not y_c(7)) & std_logic_vector(y_c(6 downto 0)));
            else
                y_b <= signed((not y_c(7)) & std_logic_vector(y_c(6 downto 0)));
            end if;
            -- the light joins
            y_cr <= f_s(resize(n_l, 9)) + resize(y_r, 10);
            y_cb <= f_s(resize(n_l, 9)) + (resize(y_b, 10) + resize(y_b(7 downto 2), 10));
            y_cg <= f_s(resize(n_l, 9)) - (resize(y_r(7 downto 1), 10) + resize(y_b(7 downto 2), 10));
            y_q0 <= f_cut(y_cr) & f_cut(y_cg) & f_cut(y_cb);
            y_q1 <= y_q0;  y_q2 <= y_q1;  y_q3 <= y_q2;  y_q4 <= y_q3;  y_q5 <= y_q4;
        end if;
    end process;

    y_ra <= y_t0 & y_c0 when y_e = '1' else k_t & k_c(5 downto 1);

    p_rcu : process(clk)
    begin
        if rising_edge(clk) then
            if k_we = '1' and k_wa(7) = '1' and k_wa(0) = '1' then
                r_cu(to_integer(k_t & k_wa(5 downto 1))) <= k_wd;
            end if;
            s_cuq <= r_cu(to_integer(y_ra));
        end if;
    end process;

    p_rcv : process(clk)
    begin
        if rising_edge(clk) then
            if k_we = '1' and k_wa(7) = '1' and k_wa(0) = '0' then
                r_cv(to_integer(k_t & k_wa(5 downto 1))) <= k_wd;
            end if;
            s_cvq <= r_cv(to_integer(y_ra));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Along the line: brightness and slopes from one border to the next. Live panel: the borders are the columns', all three run straight.
    -- The others: those of the cells; the slopes run straight and the brightness is their sum: (a + b) / 2 + f (d + d(f)) / 2.
    -- borders t19, n_g t22, n_l t25 (the live panel's pixels are one ahead)
    ---------------------------------------------------------------------------
    p_lin : process(clk)
        variable v_x, v_y : signed(9 downto 0);
        variable v_st : std_logic;
    begin
        if rising_edge(clk) then
            if p_own2 = '1' then
                v_st := g_k(3);
                v_x  := g_nx;
                v_y  := g_ny;
            else
                v_st := j_v(6);
                v_x  := signed(resize(j_a, 9) - resize(n_a1, 9)) & '0';
                v_y  := resize(j_g, 10) + resize(n_g1, 10);
            end if;
            if j_v(6) = '1' then
                n_a1 <= j_a;
                n_a2 <= n_a1;
                n_g1 <= j_g;
                n_m0 <= unsigned(shift_right(resize(n_a1, 9) + resize(n_a2, 9), 1)(7 downto 0));
            end if;
            if j_v(9) = '1' then
                n_m <= n_m0;
            end if;
            if v_st = '1' then
                n_x0 <= n_x1;  n_x1 <= v_x;
                n_y0 <= n_y1;  n_y1 <= v_y;
            end if;
            if g_k(3) = '1' then
                n_p <= "00";
            else
                n_p <= n_p + 1;
            end if;
            -- the place between the borders, sixteenths
            if p_own2 = '0' then
                n_f1 <= unsigned(s_shq(3 downto 0));
            elsif s_vc = "00" then
                n_f1 <= n_p & "00";
            elsif s_vc = "01" then
                case n_p is
                    when "00"   => n_f1 <= to_unsigned(0, 4);
                    when "01"   => n_f1 <= to_unsigned(5, 4);
                    when others => n_f1 <= to_unsigned(11, 4);
                end case;
            else
                n_f1 <= n_p(0) & "000";
            end if;
            n_f2 <= n_f1;  n_f3 <= n_f2;  n_f4 <= n_f3;
            n_ex <= resize(n_x1, 11) - resize(n_x0, 11);
            n_ey <= resize(n_y1, 11) - resize(n_y0, 11);
            n_xa <= n_x0;  n_xb <= n_xa;  n_xc <= n_xb;
            n_ya <= n_y0;  n_yb <= n_ya;
            n_px <= f_mul(n_ex, n_f1);
            n_py <= f_mul(n_ey, n_f1);
            n_gx <= n_xb + n_px(13 downto 4);
            n_gy <= n_yb + n_py(13 downto 4);
            if p_own2 = '1' then
                n_sx <= signed(resize(g_l1, 9) - resize(g_l0, 9)) & "00";
                n_b1 <= g_l0;
            else
                n_sx <= resize(n_xc, 11) + resize(n_gx, 11);
                n_b1 <= n_m;
            end if;
            n_pl <= f_mul(n_sx, n_f4);
            n_b2 <= n_b1;
            n_l  <= unsigned(signed(n_b2) + n_pl(13 downto 6));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Ink: solid below s_bk, outlines where it is steep, dots below s_bk + 43 and smaller ones below s_bk + 88. 31 = all ink.
    ---------------------------------------------------------------------------
    p_ink : process(clk)
        variable v_e : signed(8 downto 0);
        variable v_d : signed(7 downto 0);
        variable v_r : unsigned(4 downto 0);
        variable v_u, v_v, v_w : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            -- the pen's pressure: two waves of about 100 units across each other that drift, a turn in 8 drawings (it may come some pixels late).
            -- It goes onto the limit that a slope has to pass
            i_w1 <= unsigned(p_dy(10 downto 5)) + s_tm(10 downto 5);
            i_w2 <= unsigned(p_dy(9 downto 4)) + s_tm(10 downto 5);
            i_wa <= w_x(7 downto 2) + i_w1;
            i_wb <= w_x(8 downto 3) - i_w2;
            i_wc <= i_wa(4 downto 1) xor (3 downto 0 => i_wa(5));
            i_wd <= i_wb(4 downto 1) xor (3 downto 0 => i_wb(5));
            i_we <= resize(i_wc, 5) + i_wd;
            if p_own2 = '1' then
                i_th <= resize(s_lo, 7) + i_we(4 downto 1);
            else
                i_th <= s_lk + i_we(4 downto 1);
            end if;
            -- the slope's length: t23, t24, t25; above the line t26, ink t27
            i_ax <= f_sat(n_gx, 7);
            i_ay <= f_sat(n_gy, 7);
            if i_ax > i_ay then
                i_mx <= i_ax;  i_mn <= i_ay;
            else
                i_mx <= i_ay;  i_mn <= i_ax;
            end if;
            i_mg <= f_len(i_mx, i_mn);
            i_e  <= signed('0' & i_mg) - signed(resize(i_th, 9));
            v_w  := resize(unsigned(i_e(4 downto 0)), 6) + unsigned(i_e(4 downto 2));
            if i_e(8) = '1' then
                i_ie <= (others => '0');
            elsif i_e(7 downto 5) /= "000" or v_w(5) = '1' then
                i_ie <= (others => '1');
            else
                i_ie <= v_w(4 downto 0);
            end if;
            -- the light above black: t26; solid and the dots' size t27
            i_t <= f_s(n_l) - signed(resize(s_bk, 9));
            if i_t(8) = '1' then
                i_is <= (others => '1');
            elsif i_t(7 downto 3) /= "00000" then
                i_is <= (others => '0');
            else
                i_is <= not unsigned(i_t(2 downto 0)) & "11";
            end if;
            v_r := "00000";
            if i_t(8) = '1' or unsigned(i_t(7 downto 0)) < 43 then
                v_r := to_unsigned(29, 5);
            elsif unsigned(i_t(7 downto 0)) < 80 then
                v_r := to_unsigned(19, 5);
            elsif unsigned(i_t(7 downto 0)) < 88 then                       -- (the last ones shrink, or noise makes them blink)
                v_r := '0' & not unsigned(i_t(2 downto 0)) & '1';
            end if;
            i_r  <= v_r;
            i_dt <= '0';
            if i_t(8) = '1' or unsigned(i_t(7 downto 0)) < 88 then
                i_dt <= '1';
            end if;
            -- the dots' own place (not tied to the pixel: a few to the side do no harm)
            if t_s1 = 1 or t_s1 = 3 or t_s1 = 4 then
                i_a <= unsigned(s_tbq(15 downto 4));
            end if;
            if t_s1 = 0 then i_go <= '0'; elsif g_go = '1' then i_go <= '1'; end if;
            if t_s1 = 1 then i_u <= (others => '0'); elsif t_s1 = 2 or i_go = '1' then i_u <= i_u + i_a; end if;
            if t_s1 = 3 then i_v <= (others => '0'); elsif t_s1 = 4 or i_go = '1' then i_v <= i_v + i_a; end if;
            v_u := i_u(11 downto 6);
            v_v := i_v(11 downto 6);
            i_du <= v_u(4 downto 0) xor (4 downto 0 => not v_u(5));
            i_dv <= v_v(4 downto 0) xor (4 downto 0 => not v_v(5));
            if i_du > i_dv then
                i_dx <= i_du;  i_dn <= i_dv;
            else
                i_dx <= i_dv;  i_dn <= i_du;
            end if;
            i_dl <= f_len(i_dx, i_dn);
            v_d  := signed(resize(i_r, 8)) - signed(resize(i_dl, 8)) + 4;
            i_id <= (others => '0');                                           -- t28
            if i_r /= 0 and v_d(7) = '0' and s_sw(1) = '0' then
                i_id <= unsigned(v_d(2 downto 0)) & "11";
                if v_d(6 downto 3) /= "0000" then
                    i_id <= (others => '1');
                end if;
            end if;
            if i_ie > i_is then i_o <= i_ie; else i_o <= i_is; end if;         -- t28
            if i_o > i_id then i_i <= i_o; else i_i <= i_id; end if;           -- t29
            i_d1 <= i_dt;  i_d2 <= i_d1;                                       -- (dotted: i_dt t27)
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Lines of force: the direction from the panel's middle (across x 5/8) by CORDIC, 2048 steps a radian; a wedge is 64 of them. The first
    -- five decisions are added up in a table; the later angles are halves of each other, so those decisions are the number itself.
    -- z_x, z_y t10 .. t18    z_n (the angle) t21    z_r = the distance x 1.65, 8 units a step, t17
    ---------------------------------------------------------------------------
    p_cor : process(clk)
        type t_at is array (0 to 63) of unsigned(12 downto 0);
        type t_a5 is array (0 to 4) of integer;
        constant at : t_a5 := (1608, 950, 502, 255, 128);
        variable v_t : t_at;
        variable v_s : integer;
        variable v_y : signed(9 downto 0);
        variable v_z : signed(7 downto 0);
        variable v_w : signed(5 downto 0);
    begin
        if rising_edge(clk) then
            -- t8, t9, t10
            z_xs <= resize(w_x(11 downto 0) & '0', 14) + w_x(11 downto 1);
            z_xd <= f_s(z_xs) - signed(std_logic_vector'('0' & std_logic_vector(p_cx) & "000"));
            z_x0 <= signed('0' & unsigned(z_xd(13 downto 0) xor (13 downto 0 => z_xd(14))));
            z_y0 <= p_dy;
            z_neg <= z_neg(0) & z_xd(14);
            -- t11 .. t15: one a clock
            z_x1 <= f_rot(z_x0, z_y0, 0, z_y0(14));   z_y1 <= f_rot(z_y0, z_x0, 0, not z_y0(14));
            z_x2 <= f_rot(z_x1, z_y1, 1, z_y1(14));   z_y2 <= resize(f_rot(z_y1, z_x1, 1, not z_y1(14)), 14);
            z_x3 <= f_rot(z_x2, z_y2, 2, z_y2(13));   z_y3 <= resize(f_rot(z_y2, z_x2, 2, not z_y2(13)), 13);
            z_x4 <= f_rot(z_x3, z_y3, 3, z_y3(12));   z_y4 <= resize(f_rot(z_y3, z_x3, 3, not z_y3(12)), 12);
            z_x5 <= f_rot(z_x4, z_y4, 4, z_y4(11));   z_y5 <= f_rot(z_y4, z_x4, 4, not z_y4(11));
            -- t16, then two a clock
            z_y6 <= resize(f_rot(z_y5, z_x5, 5, not z_y5(11)), 11);
            z_x6 <= z_x5;
            v_y  := resize(f_rot(z_y6, z_x6, 6, not z_y6(10)), 10);
            z_y8 <= resize(f_rot(v_y, z_x6, 7, not v_y(9)), 9);
            z_x7 <= z_x6(14 downto 4);
            v_z  := resize(f_rot(z_y8, z_x7(10 downto 3), 1, not z_y8(8)), 8);
            z_ya <= resize(f_rot(v_z, z_x7(10 downto 3), 2, not v_z(7)), 7);
            z_xa <= z_x7(10 downto 5);
            v_w  := resize(f_rot(z_ya, z_xa, 1, not z_ya(6)), 6);
            -- the decisions, together at t19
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
            -- t20, t21; to the left of the middle: half a turn less that
            for i in 0 to 63 loop
                v_s := 0;
                for k in 0 to 4 loop
                    if (i / (2 ** k)) mod 2 = 1 then v_s := v_s + at(k); else v_s := v_s - at(k); end if;
                end loop;
                if i > 31 then v_s := -v_s + 6434; end if;
                v_t(i) := to_unsigned(((v_s + 1 + 16384) / 2) mod 8192, 13);     -- (v_s is odd, and so is what is added to it)
            end loop;
            z_a5 <= v_t(to_integer(unsigned(std_logic_vector'(z_s17 & z_d4(4) & z_d3(5) & z_d2(6) & z_d1(7) & z_d0(8)))));
            z_lo <= signed(std_logic_vector'((not z_d5(3) & z_d6(2) & z_d7(2) & z_d8(1) & z_d9(1) & z_da & z_db) xor (6 downto 0 => z_s17)));
            z_n  <= (z_a5 + unsigned(resize(z_lo, 13))) & '0';
        end if;
    end process;
    z_r   <= unsigned(z_x7(9 downto 2));
    z_s17 <= s_shq(26);

    ---------------------------------------------------------------------------
    -- A random word for each wedge (or row of speed lines): how thick, where it starts, black or white. It is drawn anew at its own moment:
    -- the word's address changes with the time, a wedge later than the other.
    -- Speed lines: z_px, the place along the row less the line's own start, takes the distance's part.
    ---------------------------------------------------------------------------
    p_frc : process(clk)
        variable v_i : unsigned(7 downto 0);
        variable v_c : unsigned(8 downto 0);
        variable v_o : signed(9 downto 0);
        variable v_f : unsigned(5 downto 0);
        variable v_k : signed(8 downto 0);
        variable v_h : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            if t_s1 = 9 then
                f_ri <= unsigned(s_tbq(15 downto 8));
                f_rf <= unsigned(s_tbq(7 downto 2));
            end if;
            if t_s1 = 10 then
                f_px <= unsigned(s_tbq(15 downto 4));
            elsif i_go = '1' then
                f_px <= f_px + s_vstep;
            end if;
            -- t22, t23, t24
            if p_foc2 = '1' then v_i := z_n(13 downto 6); else v_i := f_ri; end if;
            f_ix <= v_i;
            v_c  := resize(s_tm(7 downto 0), 9) + unsigned(std_logic_vector'('0' & v_i(0) & v_i(1) & v_i(2) & v_i(3) & v_i(4) & v_i(5) & v_i(6) & v_i(7)));
            f_cy <= v_c(8);
            s_rnq <= r_rn(to_integer(f_ra));
            f_w  <= s_rnq;
            -- t25
            f_hs <= signed(resize(unsigned(f_w(4 downto 0)), 7)) + s_fp;
            if p_foc2 = '1' then
                f_o2 <= signed(resize(s_fb, 9)) + signed(resize(unsigned(f_w(9 downto 5)) & '0', 9));
            else
                f_o2 <= signed('0' & (f_px(11 downto 4) - unsigned(f_w(12 downto 5))));
            end if;
            v_h  := resize(unsigned(f_w(4 downto 0)), 6) + 6;
            f_wa <= v_h(5 downto 1);
            f_b  <= f_b(5 downto 0) & (f_w(15) or (f_w(14) and f_w(13)));                  -- 5 of 8 are black
            -- t26: how far beyond the start
            if p_foc2 = '1' then
                v_o := signed(std_logic_vector'("00" & s_shq(11 downto 4)));
            else
                v_o := resize(f_hs & "00", 10);
            end if;
            f_rb <= v_o - resize(f_o2, 10);
            f_no <= f_hs(6);
            if p_foc2 = '0' and f_hs(5 downto 2) = "0000" then             -- (no stubs)
                f_no <= '1';
            end if;
            f_wb <= f_wa;
            -- t27: full after 64 steps
            if f_rb(9) = '1' or f_no = '1' then
                f_rp <= (others => '0');
            elsif f_rb(8 downto 6) /= "000" then
                f_rp <= (others => '1');
            else
                f_rp <= unsigned(f_rb(5 downto 0));
            end if;
            f_wc <= f_wb;
            -- t28, t29: half the line's thickness; t30 less the distance from its middle; t31 the line
            f_m  <= f_mul(signed('0' & f_rp), f_wc)(10 downto 0);
            f_m1 <= unsigned(f_m(10 downto 4));
            v_f  := unsigned(s_shq(17 downto 12));
            f_c  <= signed('0' & f_m1) - signed("00" & (std_logic_vector(v_f(4 downto 0)) xor (4 downto 0 => not v_f(5))) & '0');
            f_z  <= '0';
            if f_m1(6 downto 2) = 0 then f_z <= '1'; end if;
            v_k  := resize(f_c, 9) + 4;
            if v_k(8) = '1' then
                f_cv <= (others => '0');
            elsif v_k(7 downto 3) /= "00000" then
                f_cv <= (others => '1');
            else
                f_cv <= unsigned(v_k(2 downto 0)) & "11";
            end if;
            if f_z = '1' then f_cv <= (others => '0'); end if;
        end if;
    end process;
    f_e  <= s_tm(13 downto 8) + ("00000" & f_cy);
    f_ra <= f_ix xor unsigned'(f_e(0) & f_e(1) & f_e(2) & f_e(3) & f_e(4) & f_e(5) & (f_e(0) xor f_e(1)) & (f_e(0) xor f_e(2)));
    z_f  <= z_n(5 downto 0) when p_foc2 = '1' else f_rf;

    ---------------------------------------------------------------------------
    -- Ink and paper. t32 the lines of force go over the ink (black) or take it away (white), S9 turns it round    t33 the panel's border:
    -- black from 8 1/2 to 12 1/4 units, plain paper outside it    t34 the paper's colour out of r_pl    t36 cheap paper: darker, pinker, fibres
    -- t37 .. t39 paper + (ink - paper) x k / 16    t40 out; Cb on even pixels, Cr on odd ones
    ---------------------------------------------------------------------------
    p_mix : process(clk)
        variable v_c : unsigned(4 downto 0);
        variable v_t : std_logic;
        variable v_f : unsigned(2 downto 0);
        variable v_n : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            i_i2 <= i_i;  i_i3 <= i_i2;
            i_d3 <= i_d2;  i_d4 <= i_d3;  i_d5 <= i_d4;
            -- t32
            v_c := f_cv xor (4 downto 0 => not f_b(6));
            v_t := '0';
            if v_c > i_i3 then
                v_t := '1';
            end if;
            if (v_t xor not f_b(6)) = '1' then
                d_i <= v_c xor (4 downto 0 => s_sw(2));
            else
                d_i <= i_i3 xor (4 downto 0 => s_sw(2));
            end if;
            -- the border: 15 steps of black   (t32)
            v_f  := s_fd(2 downto 0);
            d_fz <= '1';
            d_fv <= "0000";
            if s_fd >= 49 then
                d_fz <= '0';
                if s_fd < 53 then
                    d_fv <= std_logic_vector(not (v_f(1 downto 0) - 1)) & "11";     -- 49 .. 52
                end if;
            elsif s_fd >= 35 then
                d_fv <= "1111";
            elsif s_fd >= 31 then
                d_fv <= std_logic_vector(v_f(1 downto 0) + 1) & "01";               -- 31 .. 34
            end if;
            -- t33
            d_fr <= d_fz;
            d_k0 <= d_i(4 downto 1);
            if d_fz = '1' or unsigned(d_fv) > d_i(4 downto 1) then
                d_k0 <= unsigned(d_fv);
            end if;
            d_a  <= "1000000";
            if d_fz = '0' then
                if s_ink = 3 then
                    d_a <= '0' & unsigned(y_q5);
                elsif s_ink = 4 and i_d5 = '1' then
                    d_a <= "10001" & p_spt2;
                end if;
            end if;
            -- t34, t35
            d_k1 <= d_k0;  d_k2 <= d_k1;  d_k3 <= d_k2;  d_k4 <= d_k3;
            d_f1 <= d_fr;  d_f2 <= d_f1;  d_f3 <= d_f2;  d_f4 <= d_f3;  d_f5 <= d_f4;
            s_plq <= r_pl(to_integer(d_a & s_x(0)));
            d_pq  <= s_plq;
            -- t36
            v_n := (others => '0');
            if s_sw(3) = '1' then
                v_n := to_unsigned(34, 8);
                if d_nw = '1' then
                    v_n := to_unsigned(54, 8);
                end if;
            end if;
            d_py <= unsigned(d_pq(15 downto 8)) - v_n;
            v_n := (others => '0');
            if s_sw(3) = '1' then
                if s_x(0) = '1' then v_n := to_unsigned(252, 8); else v_n := to_unsigned(3, 8); end if;
            end if;
            d_pc <= signed(unsigned(d_pq(7 downto 0)) - v_n);
            -- t37
            d_dy <= f_iy(s_ink, d_f3, s_sw(3)) - f_s(d_py);
            d_dc <= resize(f_ic(s_ink, d_f3, s_sw(3), not s_x(0)), 9) - resize(d_pc, 9);
            d_y1 <= d_py;
            d_c1 <= d_pc;
            -- t38
            d_ey <= f_mul(d_dy, d_k4);
            d_ec <= f_mul(d_dc, d_k4);
            d_kf <= '0';
            if d_k4 = 15 then
                d_kf <= '1';
            end if;
            d_y2 <= d_y1;
            d_c2 <= d_c1;
            -- t39
            d_y3 <= d_y2 + unsigned(d_ey(11 downto 4));
            d_c3 <= d_c2 + d_ec(11 downto 4);
            if d_kf = '1' then                                              -- all ink
                d_y3 <= unsigned(f_iy(s_ink, d_f5, s_sw(3))(7 downto 0));
                d_c3 <= f_ic(s_ink, d_f5, s_sw(3), not s_x(0));
            end if;
            -- t40
            s_ey <= d_y3 & "00";
            if s_x(0) = '0' then
                s_eu <= d_c3 & "00";
            else
                s_ev <= d_c3 & "00";
            end if;
        end if;
    end process;

    -- Cheap paper's fibres, fixed to the screen: each strip of 16 x 64 pixels is one of four, begun at another place
    p_nws : process(clk)
    begin
        if rising_edge(clk) then
            d_nh <= (s_x(4) xor s_ln(6) xor s_x(7)) & (s_x(6) xor s_ln(7) xor s_x(4)) & (s_x(7) xor s_ln(8) xor s_x(5)) &
                    (s_x(8) xor s_ln(6) xor s_x(6)) & (s_x(9) xor s_ln(9) xor s_x(4)) & (s_x(10) xor s_ln(7) xor s_x(5));
            d_nc <= (s_x(5) xor s_x(7) xor s_ln(6)) & (s_x(4) xor s_x(6) xor s_ln(7));
            d_na <= (s_ln(5 downto 0) + d_nh) & d_nc;
            s_nwq <= r_nw(to_integer(d_na));
            d_nq  <= s_nwq;
            d_nw  <= d_nq(to_integer((s_x(3 downto 2) - 1) & s_x(1 downto 0)));
        end if;
    end process;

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
