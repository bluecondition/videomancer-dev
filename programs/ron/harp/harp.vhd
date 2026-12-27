-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Harp
-- Author:              czartroniks
--
-- A curtain of thin glowing strings hangs in front of the scene. Every string runs until it meets something else than what it came through, and ends
-- there in a bead of light. The beads trace the outlines of what the camera sees, the light of the strings falls on it in their colours, and between the
-- strings it is dark. When something moves, the strings glide after it; a string that has to jump swings for a moment.
--
-- Nothing of the picture is stored but 60 x 34 cells (45 x 34 on 4 : 3) of 32 x 32 units, a unit = a pixel of the 1080-line picture. A tracer walks
-- along one string after the other through these cells, field after field. For every line and for every row of light a walker goes along the strings once
-- more, from left to right, and hands on what they do there. Strings come in up to four families: 0 from above (or from the lamp above), 1 and 2 the fans
-- from the upper corners, 3 from below (or from the lamp below). A comb is a family on a line: A = 0 and 3 in one (or the lamp above), B = the left fan
-- (or the lamp below), C = the right fan. Brightness is counted in octaves, so that a product is a sum.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_avid = t4 of the base's count, s3_av here
--   p_in      input latch (U / V swapped here: inside, U is Cb and V is Cr), source, field start s_fld, counters
--   p_osc     the built-in picture for S11 = Osc: three smooth travelling waves, clipped into soft coloured lights
--   p_rlv     two rings in block RAM carry picture, avid and syncs to the stages where they are needed (p_syn: from there on flip-flops)
--   p_row, p_sum, p_cel    the line in the rows of cells; running sums of 8 x 8 samples a cell; the finished row into the cells
--   p_cpu     a tiny processor. After its work for the field it is the scheduler: it works out a job's numbers and hands it to the walker, the words of
--             the next line first, then the light that is due, then the tracer. Its program is in this file, in the lines that start with "--|"; the
--             table r_pm below them is made from those lines
--   p_wlk     the walker: beam after beam, x and slope; p_rcd reads the beams' records beside it: how bright, how far it swings, where its bead is
--   p_trc     the tracer: one string through the cells to the first thing that is different; p_gld: once a field every stop glides toward its find
--   p_dep, p_lfn    the light of a place into the columns it stands between; a finished row of light: amounts x colours, smoothed across
--   p_map     a pixel's light in the air and on the scene, in straight lines between the borders of the cells
--   p_ldr, p_cmb    the three combs at the pixel: which beam is nearest and how far away; p_lin: line, bead, the brightest of three
--   p_exp, p_mix    exposure in octaves, green and one of red and blue; back to light and one of Cr and Cb; the camera's own colour; Negative
--   p_out     light to luma (white 767), [1 2 1] on Y and [1 0 1] on the colours that come every second pixel, blanking gate, U / V swapped back
--
-- Stages: 0 = data_in; the picture's light comes out of its ring at C_P - 4, the combs start at C_C, light is done at C_E, data_out = C_LAT.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture harp of program_top is

    constant C_P   : natural := 42;            -- the picture's light comes out of its ring at C_P - 4 .. (stages: 0 = data_in)
    constant C_C   : natural := C_P - 14;      -- the combs' first stage
    constant C_E   : natural := C_P + 6;       -- the picture's light is done; its colour two stages later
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

    -- a cell's place: 34 rows x 64 columns in 11 bits; the last two rows go where columns 60 .. 63 of the others would be
    function f_la(r, c : unsigned(5 downto 0)) return unsigned is
    begin
        if r(5) = '1' then
            return c(5 downto 1) & "1111" & r(0) & c(0);
        end if;
        return r(4 downto 0) & c;
    end function;

    -- the soft end of a beam, 14 steps wide, place -8 .. 7: 8 x -log2 of (1/2 - place / 14)
    function f_lit(i : unsigned(3 downto 0)) return unsigned is
        type t_l is array (0 to 15) of natural range 0 to 63;
        constant c : t_l := (8, 10, 12, 14, 18, 22, 30, 63, 0, 0, 1, 2, 3, 4, 5, 6);
    begin
        return to_unsigned(c(to_integer(i)), 6);
    end function;

    -- who is there, sevenths: 8 x -log2
    function f_vis(i : unsigned(2 downto 0)) return unsigned is
        type t_l is array (0 to 7) of natural range 0 to 63;
        constant c : t_l := (63, 63, 12, 10, 6, 4, 2, 0);                 -- (1/7 is not drawn; from 2/7 on a string is there along its whole length)
    begin
        return to_unsigned(c(to_integer(i)), 6);
    end function;

    -- a square: .0962 n n, held at 63 (n half units)
    function f_sq5(n : unsigned(4 downto 0)) return unsigned is
        type t_l is array (0 to 31) of unsigned(5 downto 0);
        variable r : t_l;
        variable v : integer;
    begin
        for i in 0 to 31 loop
            v := integer(0.0962 * real(i * i));
            if v > 63 then v := 63; end if;
            r(i) := to_unsigned(v, 6);
        end loop;
        return r(to_integer(n));
    end function;

    -- the same + 8, for the beads at the pixel
    function f_sqb(n : unsigned(4 downto 0)) return unsigned is
        type t_l is array (0 to 31) of unsigned(5 downto 0);
        variable r : t_l;
        variable v : integer;
    begin
        for i in 0 to 31 loop
            v := integer(0.0962 * real(i * i)) + 8;
            if v > 63 then v := 63; end if;
            r(i) := to_unsigned(v, 6);
        end loop;
        return r(to_integer(n));
    end function;

    -- a plucked string's shape: x (2 - x) x 15, x = n / 27.5
    function f_arc(n : unsigned(4 downto 0)) return unsigned is
        type t_l is array (0 to 31) of unsigned(3 downto 0);
        variable r : t_l;
        variable x : real;
    begin
        for i in 0 to 31 loop
            x := real(i) / 27.5;
            if x > 1.0 then x := 1.0; end if;
            r(i) := to_unsigned(integer(15.0 * x * (2.0 - x)), 4);
        end loop;
        return r(to_integer(n));
    end function;

    -- a string that swings n half units to either side is seen that much weaker, 1/8 octaves
    function f_dim(n : unsigned(3 downto 0)) return unsigned is
    begin
        if n(3) = '1' then return "10" & n(2 downto 1); end if;
        return n;
    end function;

    -- how much a lean narrows a line across: 1, .71, .5, .35 (slope in eighths, signed)
    function f_nar(s : unsigned(5 downto 0)) return unsigned is
        variable a : unsigned(4 downto 0);
    begin
        a := s(4 downto 0) xor (4 downto 0 => s(5));
        if a >= 18 then return "11";
        elsif a >= 10 then return "10";
        elsif a >= 4 then return "01"; end if;
        return "00";
    end function;

    -- another one: .0704 n n, held at 63 (lines: n eighths of a unit)
    function f_sqe(n : unsigned(4 downto 0)) return unsigned is
        type t_l is array (0 to 31) of unsigned(5 downto 0);
        variable r : t_l;
        variable v : integer;
    begin
        for i in 0 to 31 loop
            v := integer(0.0704 * real(i * i));
            if v > 63 then v := 63; end if;
            r(i) := to_unsigned(v, 6);
        end loop;
        return r(to_integer(n));
    end function;

    -- a x 2 ** (- n / 8)
    function f_man(n : unsigned(2 downto 0); a : natural) return unsigned is
        type t_l is array (0 to 7) of unsigned(7 downto 0);
        variable r : t_l;
    begin
        for i in 0 to 7 loop
            r(i) := to_unsigned(integer(real(a) * 0.917004043 ** i), 8);
        end loop;
        return r(to_integer(n));
    end function;

    -- which of three
    function f_i(s : std_logic_vector(1 downto 0)) return natural is
    begin
        if s(1) = '1' then return 2; elsif s(0) = '1' then return 1; end if;
        return 0;
    end function;

    -- how far 2 ** (- f) hangs below the straight line from 1 to 1/2, 511 = 1; f in sixteenths
    function f_bow(n : unsigned(3 downto 0)) return unsigned is
        type t_l is array (0 to 15) of unsigned(4 downto 0);
        variable r : t_l;
        variable f : real;
    begin
        for i in 0 to 15 loop
            f := (real(i) + 0.5) / 16.0;
            r(i) := to_unsigned(integer(511.0 * (1.0 - f / 2.0 - 0.978572062 * 0.957603281 ** i)), 5);
        end loop;
        return r(to_integer(n));
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r2k is array (0 to 2047) of std_logic_vector(15 downto 0);
    type t_r9  is array (0 to 511)  of std_logic_vector(15 downto 0);
    type t_r8  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_r32 is array (0 to 255)  of std_logic_vector(31 downto 0);
    constant C_PMA : natural := 9;                                                       -- the processor's memory: 2 ** C_PMA words
    type t_pm  is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    -- the strings' colours: five sets of 48 (red 5 bits, green 6, blue 5). Sets 0 .. 3: place set & u; set 4: in the gaps u = 48 .. 63 of the others
    function f_col return t_r8 is
        variable r : t_r8 := (others => (others => '0'));
        variable u, h, x : real;
        type t_c is array (0 to 2) of real;
        variable c : t_c;
        variable a : natural;
        procedure hsv(hh, ss : real) is
            variable k : real;
        begin
            for i in 0 to 2 loop
                k := hh + real((3 - i) mod 3) / 3.0 + 1.0;                               -- 0, 2/3, 1/3
                k := k - real(natural(k - 0.5));
                if k < 0.0 then k := k + 1.0; end if;
                if k >= 1.0 then k := k - 1.0; end if;
                k := abs(k * 6.0 - 3.0) - 1.0;
                if k < 0.0 then k := 0.0; end if;
                if k > 1.0 then k := 1.0; end if;
                c(i) := 1.0 - ss + ss * k;
            end loop;
        end procedure;
        procedure mix(r0, g0, b0, r1, g1, b1 : real) is
        begin
            c(0) := r0 + (r1 - r0) * u;
            c(1) := g0 + (g1 - g0) * u;
            c(2) := b0 + (b1 - b0) * u;
        end procedure;
    begin
        for s in 0 to 4 loop
            for i in 0 to 47 loop
                u := (real(i) + 0.5) / 48.0;
                case s is
                    when 0      => hsv(-0.02 + 0.82 * u, 0.92);                          -- the spectrum
                    when 1      => mix(1.0, 0.07, 0.03, 1.0, 0.34, 0.04);                -- red
                    when 2      => mix(0.06, 1.0, 0.25, 0.60, 1.0, 0.08);                -- green
                    when 3      => hsv(0.50 + 0.25 * u, 0.80);                           -- ice
                    when others => mix(1.0, 0.80, 0.52, 0.80, 0.90, 1.0);                -- white
                end case;
                if s < 4 then
                    a := s * 64 + i;
                else
                    a := (i / 16) * 64 + 48 + (i mod 16);
                end if;
                r(a) := std_logic_vector(to_unsigned(natural(c(0) * 31.0), 5)) & std_logic_vector(to_unsigned(natural(c(1) * 63.0), 6))
                        & std_logic_vector(to_unsigned(natural(c(2) * 31.0), 5));
            end loop;
        end loop;
        return r;
    end function;

    -- at power-up no beam has a stop: from above they go to the bottom (2192 half units), from below to the top
    function f_us return t_r9 is
        variable r : t_r9 := (others => (others => '0'));
    begin
        for i in 0 to 383 loop
            r(i) := std_logic_vector(to_unsigned(2192, 16));
        end loop;
        return r;
    end function;

    signal r_lv : t_r8  := (others => (others => '0'));                    -- the live picture: light, avid, syncs
    signal r_lc : t_r8  := (others => (others => '0'));                    -- its colour
    signal r_ca : t_r8  := (others => (others => '0'));                    -- a cell row's running sums
    signal r_ce : t_r2k := (others => (others => '0'));                    -- the cells: Y 6 bits, Cb 5, Cr 5
    signal r_us : t_r9  := f_us;                                           -- the beams' stops in use (12 bits), pluck (4)
    signal r_fd : t_r9  := f_us;                                           -- the tracer's finds (12), who is there (3)
    signal r_wa : t_r32 := (others => (others => '0'));                    -- the words of a line, two lines: comb A
    signal r_wb : t_r32 := (others => (others => '0'));                    -- combs B and C
    signal r_s0, r_s1 : t_r8 := (others => (others => '0'));               -- how much light by column, even and odd columns
    signal r_m0, r_m1, r_m2 : t_r8 := (others => (others => '0'));         -- four rows of the two maps of light: red, green, blue
    signal r_co : t_r8  := f_col;                                          -- the colours

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, three clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536;  mulq m: a = a x m / 32768 (a >= 0);  shr n;  jmp, jn (a < 0), jp (a >= 0);
    --   <name an input, >name an output;  m[x]: the index register's five bits are or-ed into the address, [b] only bit 0, [c] only bit 1
    --
    --| .in  k 0                 ; K1 .. K6, how far light and dark are apart (64 a step), P12: 32 a count
    --| .in  ft 8                ; sixtieths of a second in a field: 1 or 2
    --| .in  ql 9                ; the low half of the last product
    --| .in  a 10                ; the accumulator itself
    --| .in  ky 11               ; the line's place, 16 a unit
    --| .in  ln 12               ; sign: a new line has begun; the rest: from line to line, 16 a unit
    --| .in  lt 13               ; sign: a job for the light may be posted
    --| .in  tr 14               ; sign: a job for the tracer may be posted
    --| .in  sw 15               ; sign and 0: Two Lamps, 1: 4 : 3
    --| .in  s7 16               ; Pass Through: 6
    --| .in  s8 17               ; Above Only: -32768; + 1 with Two Lamps
    --| .out x 8 4
    --| .out fc 8 1
    --| .out job 8 0             ; the index register's nine bits: 1, 0: comb; 6, 5: family; 8, 7: 0 the words of a line, 1 light, 2 tracer
    --| .out fin 7 4             ; a row of light is complete; 256: with one place only
    --| .out lc 7 3              ; line taken
    --| .out vs 7 2              ; who is there
    --| .out dm 7 0              ; the light everything has
    --| .out th 6 4              ; the tracer's threshold
    --| .out gy 6 3              ; its gains: light, colour
    --| .out gc 6 2
    --| .out set 6 1             ; the set of colours
    --| .out wa 6 0              ; how much light a beam gives a place, 1/8 octaves below 4: the haze, the glow at its end, the scene
    --| .out gl 5 4
    --| .out sc 5 3
    --|
    --| start:  ld   fc                  ; time in sixtieths of a second
    --|         add  <ft
    --|         st   fc
    --|         st   >fc
    --| ; knobs: what is used (e) glides after a knob that is 4 or more counts away
    --|         ld   c7
    --| hold:   st   xv
    --|         st   >x
    --|         ld   <k[x]
    --|         sub  e[x]
    --|         st   t
    --|         sub  c128
    --|         jp   ho1
    --|         add  c256
    --|         jp   ho2
    --| ho1:    ld   t
    --|         shr  3
    --|         add  e[x]
    --|         st   e[x]
    --| ho2:    ld   xv
    --|         sub  one
    --|         jp   hold
    --| ; two slow sines x K2: the phase's step a sixtieth is a whole number, so time may run over
    --|         ld   one
    --| sl:     st   xv
    --|         st   >x
    --|         ld   fc
    --|         mul  inc[b]
    --|         ld   <ql
    --|         add  ph0[b]
    --|         st   t
    --|         ld   t
    --|         jn   s2
    --|         ld   c7fff
    --|         sub  t
    --|         jmp  s3
    --| s2:     sub  cmin
    --| s3:     mulq t
    --|         add  <a
    --|         add  <a
    --|         st   t
    --|         jp   s4
    --|         ld   mone
    --|         sub  t
    --| s4:     mulq c7680
    --|         add  c774
    --|         mulq e+1
    --|         mulq t
    --|         st   sn[b]
    --|         ld   xv
    --|         sub  one
    --|         jp   sl
    --| ; pp: the slider's upper half, 0 .. 1; nn = 256 N, N = 36 + 84 K1; the lamps get more over that half: 62 .. 124
    --|         ld   <sw
    --|         st   >x
    --|         ld   e+7
    --|         sub  c16384
    --|         jp   pb
    --|         ld   zero
    --| pb:     add  <a
    --|         st   pp
    --|         ld   e
    --|         mulq c84
    --|         add  c36
    --|         st   nn
    --|         ld   <sw
    --|         jp   nw
    --|         ld   nn
    --|         mulq c266
    --|         st   t
    --|         ld   c36
    --|         sub  t
    --|         mulq pp
    --|         add  nn
    --|         st   nn
    --| ; iv = 2 ** 20 / N, a step of Newton's a field
    --| nw:     ld   nn
    --|         mulq iv
    --|         st   t
    --|         ld   c16384
    --|         sub  t
    --|         add  <a
    --|         st   t
    --|         ld   iv
    --|         mulq t
    --|         add  <a
    --|         st   iv
    --|         mulq c192
    --|         st   du
    --|         st   du+1
    --|         ld   nn
    --|         add  c128
    --|         shr  8
    --|         sub  one
    --|         st   ne
    --|         st   ne+1
    --| ; slots of jobs: 0 the beams from below, 1 from above, 2, 3 the corners'; ns = how many
    --|         ld   c224
    --|         add  <s8
    --|         st   js
    --|         ld   c2
    --|         st   ns
    --|         ld   dj[c]
    --|         st   dd
    --|         ld   <sw
    --|         jn   lamps
    --| ; the curtain: s = 1920 / N, both ends lean
    --|         ld   c03
    --|         mulq sn+1
    --|         st   u
    --|         ld   iv
    --|         mulq u
    --|         shr  1
    --|         st   sd
    --|         ld   c04
    --|         mulq sn
    --|         sub  u
    --|         shr  2
    --|         st   bd
    --|         ld   iv
    --|         mulq c7680
    --|         st   sa
    --|         ld   xo[c]
    --|         st   ba
    --|         ld   c127
    --|         st   k1
    --|         st   k1+1
    --|         st   k2
    --|         st   k2+2
    --| ; two fans from the corners, once the slider is past the middle
    --|         ld   c960
    --|         sub  pp
    --|         jp   kk
    --|         ld   c4
    --|         st   ns
    --|         ld   fj[c]
    --|         st   dd
    --|         ld   zero
    --|         sub  du
    --|         sub  du
    --|         st   du+1
    --|         st   du+2
    --|         ld   nn
    --|         mulq c266
    --|         shr  8
    --|         st   k2+1
    --|         ld   nn
    --|         mulq c480
    --|         shr  8
    --|         st   ne+1
    --|         st   ne+2
    --|         sub  k2+1
    --|         st   k1+2
    --|         ld   iv
    --|         mulq c08
    --|         st   sd+1
    --|         st   sd+2
    --|         mulq c1120
    --|         st   sa+1
    --|         st   sa+2
    --|         ld   c819                ; the left borders' cotangents (8192 = 1)
    --|         mulq sn+1
    --|         st   t
    --|         ld   c1120
    --|         sub  t
    --|         st   bd+1
    --|         mulq c1120
    --|         add  cm360
    --|         add  xo[c]
    --|         st   ba+1
    --|         ld   t
    --|         sub  c31000
    --|         st   bd+2
    --|         ld   c1120
    --|         mulq bd+2
    --|         add  c8040
    --|         add  xo[c]
    --|         st   ba+2
    --|         jmp  kk
    --| ; the lamps: a fifth of the beams on either side are the wide ones
    --| lamps:  ld   ne
    --|         mulq c18
    --|         st   k1
    --|         st   k1+1
    --|         ld   ne
    --|         sub  one
    --|         sub  k1
    --|         st   k2
    --|         st   k2+1
    --|         ld   iv
    --|         mulq c825
    --|         st   sd
    --|         mulq c3200
    --|         st   sa
    --|         ld   sd
    --|         mulq c20480
    --|         st   sa+1
    --|         ld   zero
    --|         sub  sd
    --|         st   sd+1
    --|         ld   cu
    --|         st   bd+1
    --|         ld   cmu
    --|         st   bd
    --|         ld   c2080
    --|         mulq sn
    --|         add  xo[c]
    --|         add  c960
    --|         st   ba
    --|         sub  c15552
    --|         st   ba+1
    --| ; light: haze and glow with K3, the scene's part with K1 and K6
    --| kk:     ld   pp                  ; the slider's upper half: a little more light, the lamps' x 1.35
    --|         mulq br[b]
    --|         add  sz[c]
    --|         st   nn
    --|         ld   c7fff
    --|         sub  e+2
    --|         st   u
    --|         mulq u
    --|         mulq c42
    --|         st   t
    --|         add  nn
    --|         add  c20
    --|         st   >wa
    --|         ld   t
    --|         shr  1
    --|         add  nn
    --|         add  c2
    --|         st   >gl
    --|         ld   e
    --|         shr  1
    --|         add  c7fff
    --|         sub  e+5
    --|         mul  c56
    --|         add  c3
    --|         add  sz[c]
    --|         add  <s7
    --|         st   >sc
    --| ; the light everything has: .62 -> .16 over the slider's lower half; who is there
    --|         ld   c16384
    --|         sub  e+7
    --|         jp   pa
    --|         ld   zero
    --| pa:     st   t
    --|         mulq c132
    --|         add  c23
    --|         mulq e+5
    --|         st   >dm
    --|         ld   cqa
    --|         sub  t
    --|         sub  t
    --|         st   qt
    --|         ld   pp
    --|         sub  c04
    --|         st   qt+2
    --| ; the tracer's numbers; colours
    --|         ld   e+3
    --|         mulq c191
    --|         add  c44
    --|         st   >th
    --|         ld   e+5
    --|         mulq c9
    --|         st   >gc
    --|         ld   c4032
    --|         sub  e+6
    --|         st   u
    --|         mulq u
    --|         add  <a
    --|         add  <a
    --|         add  c563
    --|         mulq e+5
    --|         st   >gy
    --|         ld   e+4
    --|         mulq c5
    --|         st   >set
    --| ; the field's first line, the first place of light
    --|         ld   dd
    --|         shr  1
    --|         st   yp
    --|         ld   c512
    --|         st   yr
    --|         ld   ns
    --|         st   ls
    --|         ld   <ky
    --|         jmp  l1
    --| ; the rest of the field: whatever is due. The words of the next line come first
    --| line:   add  <ky
    --|         sub  cmin
    --| l1:     st   yw
    --|         st   >lc
    --|         ld   <sw
    --|         st   >x
    --|         ld   lst[b]
    --|         st   lx
    --| main:   ld   lx
    --|         sub  ns
    --|         jn   ls1
    --|         ld   <ln
    --|         jn   line
    --|         ld   <lt
    --|         jn   light
    --| mt:     ld   <tr
    --|         jn   trace
    --|         jmp  main
    --| ls1:    ld   lx
    --|         st   >x
    --|         add  one
    --|         st   lx
    --|         ld   js[x]
    --|         sub  c128
    --| nj:     jp   num
    --|         jmp  main
    --| ; one job more for the place of light at yp, 84 units ahead at most
    --| light:  ld   yp
    --|         st   yw
    --|         sub  <ky
    --|         sub  lead
    --|         jp   mt
    --|         ld   ls
    --|         sub  one
    --|         jn   lp1
    --|         st   ls
    --|         st   >x
    --|         ld   js[x]
    --|         jmp  nj
    --| lp1:    ld   ns
    --|         st   ls
    --|         ld   yp
    --|         add  dd
    --|         st   yp
    --|         sub  yr
    --|         jn   main
    --|         st   >fin
    --|         ld   yr
    --|         add  c512
    --|         st   yr
    --|         jmp  main
    --| ; the tracer's next beam; its first slot again after the last one
    --| trace:  ld   kb
    --|         add  one
    --|         st   kb
    --|         sub  kn
    --|         jn   tk
    --|         ld   ts
    --|         sub  one
    --|         jp   t1
    --|         ld   ns
    --|         sub  one
    --| t1:     st   ts
    --|         st   >x
    --|         ld   qt[c]
    --|         st   qq
    --|         ld   yst[x]
    --|         st   ty
    --|         ld   js[x]
    --|         jn   main
    --|         add  c128
    --|         st   tj
    --|         st   >x
    --|         ld   ne[x]
    --|         add  one
    --|         st   kn
    --|         ld   mone
    --|         st   kb
    --|         st   rk
    --|         jmp  main
    --| tk:     ld   rk
    --|         add  cphi
    --|         st   rk
    --|         ld   rk
    --|         shr  1
    --|         sub  qq
    --|         shr  8
    --|         st   >vs
    --|         ld   kb
    --|         st   jk
    --|         ld   ty
    --|         st   yw
    --|         ld   tj
    --| ; a job's numbers: S = sa + y sd (2 ** -23), b = ba + y bd (2 ** -18); then the job
    --| num:    st   >x
    --|         ld   yw
    --|         mulq sd[x]
    --|         add  sa[x]
    --|         st   shi
    --|         ld   <ql
    --|         st   slo
    --|         ld   yw
    --|         mulq bd[x]
    --|         add  ba[x]
    --|         st   bhi
    --|         ld   <ql
    --|         st   blo
    --|         st   >job
    --|         jmp  main
    --| .data
    --| .org 384
    --| slo:    0
    --| shi:    0
    --| mone:   -1
    --|         *, *, *, *, *, *, *
    --| bhi:    0
    --| blo:    0
    --| yw:     0
    --| jk:     0
    --| .org 416
    --| bd:     0, 0, 0, *
    --| sd:     0, 0, 0, *
    --| k1:     127, 127, 127, *
    --| k2:     127, 127, 127, *
    --| du:     0, 0, 0, *
    --| sa:     0, 0, 0, *
    --| ba:     0, 0, 0, *
    --| ne:     0, 0, 0, *
    --| js:     224, 128, 161, 194
    --| yst:    17216, 64, 64, 64
    --| xo:     -64, *, -1024, *
    --| sz:     0, *, -8, *
    --| dj:     128, *, 256, *
    --| fj:     128, *, 512, *
    --| qt:     0, *, 0, *
    --| .align 8
    --| e:      19660, 9830, 14746, 13107, 1638, 32736, 2880, 16384
    --| inc:    37, 23
    --| ph0:    26251, 6434
    --| sn:     0, 0
    --| lst:    1, 0
    --| br:     2, 5
    --| .pool
    --| c7:     7
    --| one:    =lst
    --| zero:   =lst+1
    --| c2:     2
    --| c4:     4
    --| c5:     5
    --| c9:     9
    --| c3:     3
    --| c20:    20
    --| c23:    23
    --| c42:    42
    --| c56:    56
    --| c44:    44
    --| c127:   127
    --| c128:   =dj
    --| c224:   224
    --| c256:   =dj+2
    --| c512:   =fj+2
    --| c16384: 16384
    --| c7fff:  32767
    --| cmin:   -32768
    --| c774:   25087
    --| c84:    21504
    --| c36:    9216
    --| c08:    26214
    --| c192:   192
    --| c04:    13107
    --| c03:    9830
    --| c7680:  7680
    --| c266:   8703
    --| c480:   15729
    --| c1120:  1120
    --| c819:   819
    --| cm360:  -360
    --| c31000: 31000
    --| c8040:  8040
    --| c18:    6341
    --| c825:   27034
    --| c3200:  3200
    --| c20480: 20480
    --| cu:     29491
    --| cmu:    -29491
    --| c2080:  2080
    --| c960:   960
    --| c15552: 15552
    --| c132:   132
    --| c563:   563
    --| c4032:  4032
    --| cqa:    18749
    --| c191:   191
    --| lead:   1344
    --| cphi:   -25033
    --| fc:     0
    --| iv:     9709
    --| t:      0
    --| lx:     4
    --| ns:     2
    --| yp:     0
    --| yr:     0
    --| ls:     -1
    --| dd:     128
    --| kb:     0
    --| kn:     0
    --| ts:     0
    --| rk:     0
    --| qq:     0
    --| ty:     64
    --| tj:     0
    --| xv:     =lx
    --| u:      0
    --| pp:     =yp
    --| nn:     =yr
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"01DC",  -- 000 start  ld   fc                  ; time in sixtieths of a second
        x"1208",  -- 001        add  <ft
        x"81DC",  -- 002        st   fc
        x"8302",  -- 003        st   >fc
        x"017C",  -- 004        ld   c7
        x"81DF",  -- 005 hold   st   xv
        x"8310",  -- 006        st   >x
        x"0E00",  -- 007        ld   <k[x]
        x"3DE0",  -- 008        sub  e[x]
        x"81DE",  -- 009        st   t
        x"31D0",  -- 010        sub  c128
        x"E00E",  -- 011        jp   ho1
        x"11D2",  -- 012        add  c256
        x"E012",  -- 013        jp   ho2
        x"01DE",  -- 014 ho1    ld   t
        x"5006",  -- 015        shr  3
        x"1DE0",  -- 016        add  e[x]
        x"8DE0",  -- 017        st   e[x]
        x"01DF",  -- 018 ho2    ld   xv
        x"31EE",  -- 019        sub  one
        x"E005",  -- 020        jp   hold
        x"01EE",  -- 021        ld   one
        x"81DF",  -- 022 sl     st   xv
        x"8310",  -- 023        st   >x
        x"01DC",  -- 024        ld   fc
        x"45E8",  -- 025        mul  inc[b]
        x"0209",  -- 026        ld   <ql
        x"15EA",  -- 027        add  ph0[b]
        x"81DE",  -- 028        st   t
        x"01DE",  -- 029        ld   t
        x"D022",  -- 030        jn   s2
        x"0191",  -- 031        ld   c7fff
        x"31DE",  -- 032        sub  t
        x"C023",  -- 033        jmp  s3
        x"3192",  -- 034 s2     sub  cmin
        x"61DE",  -- 035 s3     mulq t
        x"120A",  -- 036        add  <a
        x"120A",  -- 037        add  <a
        x"81DE",  -- 038        st   t
        x"E02A",  -- 039        jp   s4
        x"0182",  -- 040        ld   mone
        x"31DE",  -- 041        sub  t
        x"619A",  -- 042 s4     mulq c7680
        x"1193",  -- 043        add  c774
        x"61E1",  -- 044        mulq e+1
        x"61DE",  -- 045        mulq t
        x"85EC",  -- 046        st   sn[b]
        x"01DF",  -- 047        ld   xv
        x"31EE",  -- 048        sub  one
        x"E016",  -- 049        jp   sl
        x"020F",  -- 050        ld   <sw
        x"8310",  -- 051        st   >x
        x"01E7",  -- 052        ld   e+7
        x"3190",  -- 053        sub  c16384
        x"E038",  -- 054        jp   pb
        x"01EF",  -- 055        ld   zero
        x"120A",  -- 056 pb     add  <a
        x"81F3",  -- 057        st   pp
        x"01E0",  -- 058        ld   e
        x"6194",  -- 059        mulq c84
        x"1195",  -- 060        add  c36
        x"81F4",  -- 061        st   nn
        x"020F",  -- 062        ld   <sw
        x"E048",  -- 063        jp   nw
        x"01F4",  -- 064        ld   nn
        x"619B",  -- 065        mulq c266
        x"81DE",  -- 066        st   t
        x"0195",  -- 067        ld   c36
        x"31DE",  -- 068        sub  t
        x"61F3",  -- 069        mulq pp
        x"11F4",  -- 070        add  nn
        x"81F4",  -- 071        st   nn
        x"01F4",  -- 072 nw     ld   nn
        x"61DD",  -- 073        mulq iv
        x"81DE",  -- 074        st   t
        x"0190",  -- 075        ld   c16384
        x"31DE",  -- 076        sub  t
        x"120A",  -- 077        add  <a
        x"81DE",  -- 078        st   t
        x"01DD",  -- 079        ld   iv
        x"61DE",  -- 080        mulq t
        x"120A",  -- 081        add  <a
        x"81DD",  -- 082        st   iv
        x"6197",  -- 083        mulq c192
        x"81B0",  -- 084        st   du
        x"81B1",  -- 085        st   du+1
        x"01F4",  -- 086        ld   nn
        x"11D0",  -- 087        add  c128
        x"5010",  -- 088        shr  8
        x"31EE",  -- 089        sub  one
        x"81BC",  -- 090        st   ne
        x"81BD",  -- 091        st   ne+1
        x"018F",  -- 092        ld   c224
        x"1211",  -- 093        add  <s8
        x"81C0",  -- 094        st   js
        x"017D",  -- 095        ld   c2
        x"81F2",  -- 096        st   ns
        x"09D0",  -- 097        ld   dj[c]
        x"81F6",  -- 098        st   dd
        x"020F",  -- 099        ld   <sw
        x"D0AC",  -- 100        jn   lamps
        x"0199",  -- 101        ld   c03
        x"61ED",  -- 102        mulq sn+1
        x"81FE",  -- 103        st   u
        x"01DD",  -- 104        ld   iv
        x"61FE",  -- 105        mulq u
        x"5002",  -- 106        shr  1
        x"81A4",  -- 107        st   sd
        x"0198",  -- 108        ld   c04
        x"61EC",  -- 109        mulq sn
        x"31FE",  -- 110        sub  u
        x"5004",  -- 111        shr  2
        x"81A0",  -- 112        st   bd
        x"01DD",  -- 113        ld   iv
        x"619A",  -- 114        mulq c7680
        x"81B4",  -- 115        st   sa
        x"09C8",  -- 116        ld   xo[c]
        x"81B8",  -- 117        st   ba
        x"018E",  -- 118        ld   c127
        x"81A8",  -- 119        st   k1
        x"81A9",  -- 120        st   k1+1
        x"81AC",  -- 121        st   k2
        x"81AE",  -- 122        st   k2+2
        x"01CB",  -- 123        ld   c960
        x"31F3",  -- 124        sub  pp
        x"E0CB",  -- 125        jp   kk
        x"017E",  -- 126        ld   c4
        x"81F2",  -- 127        st   ns
        x"09D4",  -- 128        ld   fj[c]
        x"81F6",  -- 129        st   dd
        x"01EF",  -- 130        ld   zero
        x"31B0",  -- 131        sub  du
        x"31B0",  -- 132        sub  du
        x"81B1",  -- 133        st   du+1
        x"81B2",  -- 134        st   du+2
        x"01F4",  -- 135        ld   nn
        x"619B",  -- 136        mulq c266
        x"5010",  -- 137        shr  8
        x"81AD",  -- 138        st   k2+1
        x"01F4",  -- 139        ld   nn
        x"619C",  -- 140        mulq c480
        x"5010",  -- 141        shr  8
        x"81BD",  -- 142        st   ne+1
        x"81BE",  -- 143        st   ne+2
        x"31AD",  -- 144        sub  k2+1
        x"81AA",  -- 145        st   k1+2
        x"01DD",  -- 146        ld   iv
        x"6196",  -- 147        mulq c08
        x"81A5",  -- 148        st   sd+1
        x"81A6",  -- 149        st   sd+2
        x"619D",  -- 150        mulq c1120
        x"81B5",  -- 151        st   sa+1
        x"81B6",  -- 152        st   sa+2
        x"019E",  -- 153        ld   c819                ; the left borders' cotangents (8192 = 1)
        x"61ED",  -- 154        mulq sn+1
        x"81DE",  -- 155        st   t
        x"019D",  -- 156        ld   c1120
        x"31DE",  -- 157        sub  t
        x"81A1",  -- 158        st   bd+1
        x"619D",  -- 159        mulq c1120
        x"119F",  -- 160        add  cm360
        x"19C8",  -- 161        add  xo[c]
        x"81B9",  -- 162        st   ba+1
        x"01DE",  -- 163        ld   t
        x"31A3",  -- 164        sub  c31000
        x"81A2",  -- 165        st   bd+2
        x"019D",  -- 166        ld   c1120
        x"61A2",  -- 167        mulq bd+2
        x"11A7",  -- 168        add  c8040
        x"19C8",  -- 169        add  xo[c]
        x"81BA",  -- 170        st   ba+2
        x"C0CB",  -- 171        jmp  kk
        x"01BC",  -- 172 lamps  ld   ne
        x"61AB",  -- 173        mulq c18
        x"81A8",  -- 174        st   k1
        x"81A9",  -- 175        st   k1+1
        x"01BC",  -- 176        ld   ne
        x"31EE",  -- 177        sub  one
        x"31A8",  -- 178        sub  k1
        x"81AC",  -- 179        st   k2
        x"81AD",  -- 180        st   k2+1
        x"01DD",  -- 181        ld   iv
        x"61AF",  -- 182        mulq c825
        x"81A4",  -- 183        st   sd
        x"61B3",  -- 184        mulq c3200
        x"81B4",  -- 185        st   sa
        x"01A4",  -- 186        ld   sd
        x"61B7",  -- 187        mulq c20480
        x"81B5",  -- 188        st   sa+1
        x"01EF",  -- 189        ld   zero
        x"31A4",  -- 190        sub  sd
        x"81A5",  -- 191        st   sd+1
        x"01BB",  -- 192        ld   cu
        x"81A1",  -- 193        st   bd+1
        x"01BF",  -- 194        ld   cmu
        x"81A0",  -- 195        st   bd
        x"01C9",  -- 196        ld   c2080
        x"61EC",  -- 197        mulq sn
        x"19C8",  -- 198        add  xo[c]
        x"11CB",  -- 199        add  c960
        x"81B8",  -- 200        st   ba
        x"31CD",  -- 201        sub  c15552
        x"81B9",  -- 202        st   ba+1
        x"01F3",  -- 203 kk     ld   pp                  ; the slider's upper half: a little more light, the lamps' x 1.35
        x"65F0",  -- 204        mulq br[b]
        x"19CC",  -- 205        add  sz[c]
        x"81F4",  -- 206        st   nn
        x"0191",  -- 207        ld   c7fff
        x"31E2",  -- 208        sub  e+2
        x"81FE",  -- 209        st   u
        x"61FE",  -- 210        mulq u
        x"6187",  -- 211        mulq c42
        x"81DE",  -- 212        st   t
        x"11F4",  -- 213        add  nn
        x"1185",  -- 214        add  c20
        x"8241",  -- 215        st   >wa
        x"01DE",  -- 216        ld   t
        x"5002",  -- 217        shr  1
        x"11F4",  -- 218        add  nn
        x"117D",  -- 219        add  c2
        x"8230",  -- 220        st   >gl
        x"01E0",  -- 221        ld   e
        x"5002",  -- 222        shr  1
        x"1191",  -- 223        add  c7fff
        x"31E5",  -- 224        sub  e+5
        x"4188",  -- 225        mul  c56
        x"1184",  -- 226        add  c3
        x"19CC",  -- 227        add  sz[c]
        x"1210",  -- 228        add  <s7
        x"8228",  -- 229        st   >sc
        x"0190",  -- 230        ld   c16384
        x"31E7",  -- 231        sub  e+7
        x"E0EA",  -- 232        jp   pa
        x"01EF",  -- 233        ld   zero
        x"81DE",  -- 234 pa     st   t
        x"61CF",  -- 235        mulq c132
        x"1186",  -- 236        add  c23
        x"61E5",  -- 237        mulq e+5
        x"8281",  -- 238        st   >dm
        x"01D5",  -- 239        ld   cqa
        x"31DE",  -- 240        sub  t
        x"31DE",  -- 241        sub  t
        x"81D8",  -- 242        st   qt
        x"01F3",  -- 243        ld   pp
        x"3198",  -- 244        sub  c04
        x"81DA",  -- 245        st   qt+2
        x"01E3",  -- 246        ld   e+3
        x"61D7",  -- 247        mulq c191
        x"1189",  -- 248        add  c44
        x"8250",  -- 249        st   >th
        x"01E5",  -- 250        ld   e+5
        x"6183",  -- 251        mulq c9
        x"8244",  -- 252        st   >gc
        x"01D3",  -- 253        ld   c4032
        x"31E6",  -- 254        sub  e+6
        x"81FE",  -- 255        st   u
        x"61FE",  -- 256        mulq u
        x"120A",  -- 257        add  <a
        x"120A",  -- 258        add  <a
        x"11D1",  -- 259        add  c563
        x"61E5",  -- 260        mulq e+5
        x"8248",  -- 261        st   >gy
        x"01E4",  -- 262        ld   e+4
        x"617F",  -- 263        mulq c5
        x"8242",  -- 264        st   >set
        x"01F6",  -- 265        ld   dd
        x"5002",  -- 266        shr  1
        x"81F3",  -- 267        st   yp
        x"01D6",  -- 268        ld   c512
        x"81F4",  -- 269        st   yr
        x"01F2",  -- 270        ld   ns
        x"81F5",  -- 271        st   ls
        x"020B",  -- 272        ld   <ky
        x"C114",  -- 273        jmp  l1
        x"120B",  -- 274 line   add  <ky
        x"3192",  -- 275        sub  cmin
        x"818C",  -- 276 l1     st   yw
        x"8288",  -- 277        st   >lc
        x"020F",  -- 278        ld   <sw
        x"8310",  -- 279        st   >x
        x"05EE",  -- 280        ld   lst[b]
        x"81DF",  -- 281        st   lx
        x"01DF",  -- 282 main   ld   lx
        x"31F2",  -- 283        sub  ns
        x"D124",  -- 284        jn   ls1
        x"020C",  -- 285        ld   <ln
        x"D112",  -- 286        jn   line
        x"020D",  -- 287        ld   <lt
        x"D12C",  -- 288        jn   light
        x"020E",  -- 289 mt     ld   <tr
        x"D144",  -- 290        jn   trace
        x"C11A",  -- 291        jmp  main
        x"01DF",  -- 292 ls1    ld   lx
        x"8310",  -- 293        st   >x
        x"11EE",  -- 294        add  one
        x"81DF",  -- 295        st   lx
        x"0DC0",  -- 296        ld   js[x]
        x"31D0",  -- 297        sub  c128
        x"E16D",  -- 298 nj     jp   num
        x"C11A",  -- 299        jmp  main
        x"01F3",  -- 300 light  ld   yp
        x"818C",  -- 301        st   yw
        x"320B",  -- 302        sub  <ky
        x"31D9",  -- 303        sub  lead
        x"E121",  -- 304        jp   mt
        x"01F5",  -- 305        ld   ls
        x"31EE",  -- 306        sub  one
        x"D138",  -- 307        jn   lp1
        x"81F5",  -- 308        st   ls
        x"8310",  -- 309        st   >x
        x"0DC0",  -- 310        ld   js[x]
        x"C12A",  -- 311        jmp  nj
        x"01F2",  -- 312 lp1    ld   ns
        x"81F5",  -- 313        st   ls
        x"01F3",  -- 314        ld   yp
        x"11F6",  -- 315        add  dd
        x"81F3",  -- 316        st   yp
        x"31F4",  -- 317        sub  yr
        x"D11A",  -- 318        jn   main
        x"8290",  -- 319        st   >fin
        x"01F4",  -- 320        ld   yr
        x"11D6",  -- 321        add  c512
        x"81F4",  -- 322        st   yr
        x"C11A",  -- 323        jmp  main
        x"01F7",  -- 324 trace  ld   kb
        x"11EE",  -- 325        add  one
        x"81F7",  -- 326        st   kb
        x"31F8",  -- 327        sub  kn
        x"D160",  -- 328        jn   tk
        x"01F9",  -- 329        ld   ts
        x"31EE",  -- 330        sub  one
        x"E14E",  -- 331        jp   t1
        x"01F2",  -- 332        ld   ns
        x"31EE",  -- 333        sub  one
        x"81F9",  -- 334 t1     st   ts
        x"8310",  -- 335        st   >x
        x"09D8",  -- 336        ld   qt[c]
        x"81FB",  -- 337        st   qq
        x"0DC4",  -- 338        ld   yst[x]
        x"81FC",  -- 339        st   ty
        x"0DC0",  -- 340        ld   js[x]
        x"D11A",  -- 341        jn   main
        x"11D0",  -- 342        add  c128
        x"81FD",  -- 343        st   tj
        x"8310",  -- 344        st   >x
        x"0DBC",  -- 345        ld   ne[x]
        x"11EE",  -- 346        add  one
        x"81F8",  -- 347        st   kn
        x"0182",  -- 348        ld   mone
        x"81F7",  -- 349        st   kb
        x"81FA",  -- 350        st   rk
        x"C11A",  -- 351        jmp  main
        x"01FA",  -- 352 tk     ld   rk
        x"11DB",  -- 353        add  cphi
        x"81FA",  -- 354        st   rk
        x"01FA",  -- 355        ld   rk
        x"5002",  -- 356        shr  1
        x"31FB",  -- 357        sub  qq
        x"5010",  -- 358        shr  8
        x"8284",  -- 359        st   >vs
        x"01F7",  -- 360        ld   kb
        x"818D",  -- 361        st   jk
        x"01FC",  -- 362        ld   ty
        x"818C",  -- 363        st   yw
        x"01FD",  -- 364        ld   tj
        x"8310",  -- 365 num    st   >x
        x"018C",  -- 366        ld   yw
        x"6DA4",  -- 367        mulq sd[x]
        x"1DB4",  -- 368        add  sa[x]
        x"8181",  -- 369        st   shi
        x"0209",  -- 370        ld   <ql
        x"8180",  -- 371        st   slo
        x"018C",  -- 372        ld   yw
        x"6DA0",  -- 373        mulq bd[x]
        x"1DB8",  -- 374        add  ba[x]
        x"818A",  -- 375        st   bhi
        x"0209",  -- 376        ld   <ql
        x"818B",  -- 377        st   blo
        x"8301",  -- 378        st   >job
        x"C11A",  -- 379        jmp  main
        x"0007",  -- 380 c7     7
        x"0002",  -- 381 c2     2
        x"0004",  -- 382 c4     4
        x"0005",  -- 383 c5     5
        x"0000",  -- 384 slo    0
        x"0000",  -- 385 shi    0
        x"FFFF",  -- 386 mone   -1
        x"0009",  -- 387 c9     9
        x"0003",  -- 388 c3     3
        x"0014",  -- 389 c20    20
        x"0017",  -- 390 c23    23
        x"002A",  -- 391 c42    42
        x"0038",  -- 392 c56    56
        x"002C",  -- 393 c44    44
        x"0000",  -- 394 bhi    0
        x"0000",  -- 395 blo    0
        x"0000",  -- 396 yw     0
        x"0000",  -- 397 jk     0
        x"007F",  -- 398 c127   127
        x"00E0",  -- 399 c224   224
        x"4000",  -- 400 c16384 16384
        x"7FFF",  -- 401 c7fff  32767
        x"8000",  -- 402 cmin   -32768
        x"61FF",  -- 403 c774   25087
        x"5400",  -- 404 c84    21504
        x"2400",  -- 405 c36    9216
        x"6666",  -- 406 c08    26214
        x"00C0",  -- 407 c192   192
        x"3333",  -- 408 c04    13107
        x"2666",  -- 409 c03    9830
        x"1E00",  -- 410 c7680  7680
        x"21FF",  -- 411 c266   8703
        x"3D71",  -- 412 c480   15729
        x"0460",  -- 413 c1120  1120
        x"0333",  -- 414 c819   819
        x"FE98",  -- 415 cm360  -360
        x"0000",  -- 416 bd     0, 0, 0, *
        x"0000",  -- 417        0, 0, 0, *
        x"0000",  -- 418        0, 0, 0, *
        x"7918",  -- 419 c31000 31000
        x"0000",  -- 420 sd     0, 0, 0, *
        x"0000",  -- 421        0, 0, 0, *
        x"0000",  -- 422        0, 0, 0, *
        x"1F68",  -- 423 c8040  8040
        x"007F",  -- 424 k1     127, 127, 127, *
        x"007F",  -- 425        127, 127, 127, *
        x"007F",  -- 426        127, 127, 127, *
        x"18C5",  -- 427 c18    6341
        x"007F",  -- 428 k2     127, 127, 127, *
        x"007F",  -- 429        127, 127, 127, *
        x"007F",  -- 430        127, 127, 127, *
        x"699A",  -- 431 c825   27034
        x"0000",  -- 432 du     0, 0, 0, *
        x"0000",  -- 433        0, 0, 0, *
        x"0000",  -- 434        0, 0, 0, *
        x"0C80",  -- 435 c3200  3200
        x"0000",  -- 436 sa     0, 0, 0, *
        x"0000",  -- 437        0, 0, 0, *
        x"0000",  -- 438        0, 0, 0, *
        x"5000",  -- 439 c20480 20480
        x"0000",  -- 440 ba     0, 0, 0, *
        x"0000",  -- 441        0, 0, 0, *
        x"0000",  -- 442        0, 0, 0, *
        x"7333",  -- 443 cu     29491
        x"0000",  -- 444 ne     0, 0, 0, *
        x"0000",  -- 445        0, 0, 0, *
        x"0000",  -- 446        0, 0, 0, *
        x"8CCD",  -- 447 cmu    -29491
        x"00E0",  -- 448 js     224, 128, 161, 194
        x"0080",  -- 449        224, 128, 161, 194
        x"00A1",  -- 450        224, 128, 161, 194
        x"00C2",  -- 451        224, 128, 161, 194
        x"4340",  -- 452 yst    17216, 64, 64, 64
        x"0040",  -- 453        17216, 64, 64, 64
        x"0040",  -- 454        17216, 64, 64, 64
        x"0040",  -- 455        17216, 64, 64, 64
        x"FFC0",  -- 456 xo     -64, *, -1024, *
        x"0820",  -- 457 c2080  2080
        x"FC00",  -- 458        -64, *, -1024, *
        x"03C0",  -- 459 c960   960
        x"0000",  -- 460 sz     0, *, -8, *
        x"3CC0",  -- 461 c15552 15552
        x"FFF8",  -- 462        0, *, -8, *
        x"0084",  -- 463 c132   132
        x"0080",  -- 464 dj,c128 128, *, 256, *
        x"0233",  -- 465 c563   563
        x"0100",  -- 466 c256   128, *, 256, *
        x"0FC0",  -- 467 c4032  4032
        x"0080",  -- 468 fj     128, *, 512, *
        x"493D",  -- 469 cqa    18749
        x"0200",  -- 470 c512   128, *, 512, *
        x"00BF",  -- 471 c191   191
        x"0000",  -- 472 qt     0, *, 0, *
        x"0540",  -- 473 lead   1344
        x"0000",  -- 474        0, *, 0, *
        x"9E37",  -- 475 cphi   -25033
        x"0000",  -- 476 fc     0
        x"25ED",  -- 477 iv     9709
        x"0000",  -- 478 t      0
        x"0004",  -- 479 lx,xv  4
        x"4CCC",  -- 480 e      19660, 9830, 14746, 13107, 1638, 32736, 2880, 16384
        x"2666",  -- 481        19660, 9830, 14746, 13107, 1638, 32736, 2880, 16384
        x"399A",  -- 482        19660, 9830, 14746, 13107, 1638, 32736, 2880, 16384
        x"3333",  -- 483        19660, 9830, 14746, 13107, 1638, 32736, 2880, 16384
        x"0666",  -- 484        19660, 9830, 14746, 13107, 1638, 32736, 2880, 16384
        x"7FE0",  -- 485        19660, 9830, 14746, 13107, 1638, 32736, 2880, 16384
        x"0B40",  -- 486        19660, 9830, 14746, 13107, 1638, 32736, 2880, 16384
        x"4000",  -- 487        19660, 9830, 14746, 13107, 1638, 32736, 2880, 16384
        x"0025",  -- 488 inc    37, 23
        x"0017",  -- 489        37, 23
        x"668B",  -- 490 ph0    26251, 6434
        x"1922",  -- 491        26251, 6434
        x"0000",  -- 492 sn     0, 0
        x"0000",  -- 493        0, 0
        x"0001",  -- 494 lst,one 1, 0
        x"0000",  -- 495 zero   1, 0
        x"0002",  -- 496 br     2, 5
        x"0005",  -- 497        2, 5
        x"0002",  -- 498 ns     2
        x"0000",  -- 499 yp,pp  0
        x"0000",  -- 500 yr,nn  0
        x"FFFF",  -- 501 ls     -1
        x"0080",  -- 502 dd     128
        x"0000",  -- 503 kb     0
        x"0000",  -- 504 kn     0
        x"0000",  -- 505 ts     0
        x"0000",  -- 506 rk     0
        x"0000",  -- 507 qq     0
        x"0040",  -- 508 ty     64
        x"0000",  -- 509 tj     0
        x"0000",  -- 510 u      0
        others => x"0000"
        -- >>>
    );
    ---------------------------------------------------------------------------
    attribute no_rw_check : boolean;
    attribute no_rw_check of r_lv : signal is true;
    attribute no_rw_check of r_lc : signal is true;
    attribute no_rw_check of r_ca : signal is true;
    attribute no_rw_check of r_ce : signal is true;
    attribute no_rw_check of r_us : signal is true;
    attribute no_rw_check of r_fd : signal is true;
    attribute no_rw_check of r_wa : signal is true;
    attribute no_rw_check of r_wb : signal is true;
    attribute no_rw_check of r_s0 : signal is true;
    attribute no_rw_check of r_s1 : signal is true;
    attribute no_rw_check of r_m0 : signal is true;
    attribute no_rw_check of r_m1 : signal is true;
    attribute no_rw_check of r_m2 : signal is true;
    attribute no_rw_check of r_pm : signal is true;
    signal s_lvq, s_lcq, s_caq, s_ceq, s_usq, s_fdq, s_l0q, s_l1q, s_mq0, s_mq1, s_mq2, s_coq, s_pmq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_waq, s_wbq : std_logic_vector(31 downto 0) := (others => '0');

    -- timing class
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";            -- lines a frame: 1080 / 720 / 576 / 480
    signal s_sd, s_one : std_logic := '0';                           -- 4 : 3; one colour a field (480i, 576i)
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
    signal s_vstep : unsigned(2 downto 0) := "010";                  -- units a pixel, in halves
    signal s_hs   : unsigned(3 downto 0) := "0100";                  -- 1/128 cells a pixel
    signal k_dl   : unsigned(5 downto 0) := to_unsigned(8, 6);       -- 1/8 units a line
    signal s_lc   : unsigned(5 downto 0) := to_unsigned(59, 6);      -- the last column of cells

    -- generated avid
    signal g_hsq, g_hsr, g_avq : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_go, g_end : std_logic;
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(1 downto 0) := (others => '0');

    -- input
    signal s1_y, s3_y : unsigned(9 downto 0) := (others => '0');
    signal s1_c, s2_c : std_logic_vector(8 downto 0) := (others => '0');   -- colour, signed, Cb and Cr by turns
    signal s_par, s1_p, s3_av : std_logic := '0';
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '0');        -- the pixel at stage 3
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11
    signal s_late : std_logic;                                       -- the last third of a line and its blanking
    signal s_pt, s_lm : std_logic;                                   -- S7 Pass Through, S9 Two Lamps

    -- Osc
    signal o_ph   : unsigned(1 downto 0) := "00";
    signal o_vx   : unsigned(12 downto 0) := (others => '0');
    signal o_nx   : unsigned(12 downto 0);
    signal o_ra, o_rb, o_op : unsigned(11 downto 0) := (others => '0');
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

    -- the rings' way out
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_P - 4) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto C_P + 4) := (others => '1');
    signal s_hq   : std_logic := '1';
    signal l0_y, l1_y : unsigned(9 downto 0) := (others => '0');

    -- rows of cells, lines
    signal k_cv, k_le, k_sm : std_logic := '0';
    signal k_d    : unsigned(13 downto 0) := (others => '0');
    signal k_th   : unsigned(7 downto 0) := to_unsigned(32, 8);
    signal k_n    : unsigned(3 downto 0) := (others => '0');
    signal k_cr   : unsigned(5 downto 0) := (others => '0');

    -- cells coming in
    signal h_x    : unsigned(12 downto 0) := (others => '0');
    signal h_o : std_logic := '0';
    signal h_tk   : std_logic_vector(9 downto 1) := (others => '0');
    signal h_fl   : std_logic_vector(8 downto 1) := (others => '0');
    signal h_g, h_gw : unsigned(5 downto 0) := (others => '0');
    signal h_a    : unsigned(10 downto 0) := (others => '0');
    signal h_sy   : unsigned(13 downto 0) := (others => '0');
    signal h_su, h_sv : signed(12 downto 0) := (others => '0');
    signal h_c    : signed(8 downto 0) := (others => '0');
    signal h_q    : signed(15 downto 0) := (others => '0');
    signal s_caa, s_cwa : unsigned(7 downto 0) := (others => '0');
    signal s_cwd  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_cwe  : std_logic := '0';

    -- a finished row
    signal u_cv   : std_logic := '0';
    signal s_cew  : std_logic;
    signal u_sa   : unsigned(7 downto 0);
    signal u_z    : unsigned(2 downto 0) := (others => '0');
    signal u_c, u_wr, u_lo, u_hi : unsigned(5 downto 0) := (others => '0');
    signal u_wa   : unsigned(10 downto 0) := (others => '0');
    signal u_wd   : std_logic_vector(15 downto 0) := (others => '0');

    -- jobs and lines
    signal j_rq, j_tk, j_k, j_b, s_bk, l_f, l_same, l_rq : std_logic := '0';
    signal j_ty, j_cb, j_fm, j_t, j_c, j_f : std_logic_vector(1 downto 0) := "00";
    signal l_cb   : std_logic_vector(2 downto 0) := "000";

    -- the walker
    signal w_ld, w_ru, w_ph, w_wd, w_e1, w_e2, w_fd, w_wp, w_xp, w_eq, w_we, t_go : std_logic := '0';
    signal w_ms, w_op0, w_opw, w_wb : std_logic;
    signal w_pa   : unsigned(8 downto 0);
    signal w_lc   : unsigned(4 downto 0) := (others => '0');
    signal w_ss   : unsigned(17 downto 0) := (others => '0');        -- S, 8.10
    signal w_sm   : unsigned(4 downto 0) := (others => '0');         -- a string's largest swing
    signal w_fz : std_logic := '0';                                       -- a little further down
    signal w_dn : std_logic := '0';                                       -- a fan too dense to be drawn next to its corner
    signal w_y    : unsigned(11 downto 0) := (others => '0');        -- the line, half units
    signal w_ne, w_k1, w_k2, w_wa : unsigned(6 downto 0) := (others => '0');
    signal w_sd   : std_logic_vector(15 downto 0) := (others => '0');
    signal w_du   : signed(9 downto 0) := (others => '0');
    signal w_x    : unsigned(24 downto 0) := (others => '0');        -- 14.11, signed
    signal w_sl   : unsigned(19 downto 0) := (others => '0');        -- slope, 3.17, signed
    signal w_i    : unsigned(7 downto 0) := (others => '0');
    signal w_u    : unsigned(12 downto 0) := (others => '0');
    signal w_wq   : std_logic_vector(31 downto 0) := (others => '0');

    -- the records
    signal s_wa, g_a : unsigned(8 downto 0);
    signal w_ld3  : unsigned(2 downto 0);
    signal v0_d, v1_d, v2_d, v3_d, v2_s, v3_s, v4_in, v4_ps, v4_sg, v4_z, q_sg, q_z, v5_sg, v5_z, v6_sg, v6_z : std_logic := '0';
    signal v1_h   : unsigned(11 downto 0) := (others => '0');
    signal v1_p, v2_p, v3_p, v4_p, v5_p, v5_t, v4_li, v4_w, v6_s, q_sp, m_sp : unsigned(3 downto 0) := (others => '0');
    signal v1_v, v2_v, v3_v, v4_v, v5_v, v6_v : unsigned(2 downto 0) := (others => '0');
    signal v2_a, v3_a, v_of : signed(12 downto 0) := (others => '0');
    signal v2_w, v3_w : unsigned(7 downto 0) := (others => '0');
    signal v4_t, v4_n, q_n, s_en, q_br, m_br, m_d : unsigned(4 downto 0) := (others => '0');
    signal v5_a, v5_b : unsigned(5 downto 0) := (others => '0');
    signal v6_a, v6_b : unsigned(6 downto 0) := (others => '0');
    signal v_sl   : signed(7 downto 0) := (others => '0');
    signal v_nr, m_nr : unsigned(1 downto 0) := "00";
    signal v_pa   : signed(10 downto 0) := (others => '0');
    signal v_pb   : signed(9 downto 0) := (others => '0');
    signal m_of   : signed(6 downto 0) := (others => '0');
    signal p_n    : unsigned(4 downto 0) := (others => '1');         -- the bead of the beam before
    signal p_sg, v4_nb, v4_nx, q_ch, v5_no : std_logic := '0';
    signal v5_x   : signed(7 downto 0) := (others => '0');           -- how far the beam whose bead it is stands beside this one
    signal k_wa, k_sc : unsigned(5 downto 0) := (others => '1');
    signal k_gl   : unsigned(4 downto 0) := (others => '1');

    -- the glide
    signal gl_on, gl_f, gl_n, gl_we : std_logic := '0';
    signal gl_c   : unsigned(12 downto 0) := (others => '0');
    signal gl_d   : signed(12 downto 0) := (others => '0');
    signal gl_q   : std_logic_vector(15 downto 0) := (others => '0');

    -- the tracer
    signal t_on, t_wr, t_we, t_in, t_fn, t_ht, t_up, t_is, t_nr, t_dn : std_logic := '0';
    signal t_c    : unsigned(4 downto 0) := (others => '0');
    signal t_c0, t_ct : unsigned(1 downto 0) := "00";
    signal t_c1   : std_logic_vector(1 downto 0) := "00";
    signal t_x    : unsigned(20 downto 0) := (others => '0');
    signal t_sl   : signed(15 downto 0) := (others => '0');
    signal t_y, t_p, t_v0, t_v1, t_v2, t_s, t_t2 : unsigned(9 downto 0) := (others => '0');
    signal t_h    : unsigned(7 downto 0) := (others => '0');
    signal t_ad, t_th : unsigned(8 downto 0) := (others => '0');
    signal t_ca   : unsigned(10 downto 0) := (others => '0');
    signal t_w    : unsigned(4 downto 0) := (others => '0');
    signal t_d    : unsigned(5 downto 0) := (others => '0');
    signal t_r0, t_r1, t_r2 : unsigned(12 downto 0) := (others => '0');
    signal t_df   : signed(10 downto 0) := (others => '0');
    signal t_pr, t_m : unsigned(6 downto 0) := (others => '0');
    signal t_gy   : unsigned(4 downto 0) := (others => '0');         -- gains, in halves
    signal t_gc   : unsigned(3 downto 0) := (others => '0');
    signal t_vs   : std_logic_vector(2 downto 0) := "000";
    signal t_fd   : unsigned(11 downto 0);

    -- the light
    signal d7_l   : unsigned(6 downto 0) := (others => '0');
    signal d7_v, d_f : unsigned(2 downto 0) := (others => '0');
    signal d8_l, d_c, d_c1 : unsigned(5 downto 0) := (others => '0');
    signal d8_z   : std_logic := '1';
    signal d9_m, d10_r, d10_m, da_e, da_o : unsigned(7 downto 0) := (others => '0');
    signal d_k    : std_logic_vector(2 downto 0) := "000";
    signal s_lwe, s_lwo : unsigned(7 downto 0) := (others => '0');
    signal s_lre, s_lro : unsigned(7 downto 0);
    signal v_ce   : unsigned(4 downto 0);
    signal l_dv, l_ce, l_co : std_logic;
    signal l_on, l_go, l_k3, l_pt : std_logic := '0';
    signal l_q    : std_logic_vector(15 downto 0);
    signal l_z    : unsigned(3 downto 0) := (others => '0');
    signal l_we   : std_logic_vector(2 downto 0) := "000";
    signal l_c    : unsigned(5 downto 0) := (others => '0');
    signal l_ch, l_rw : unsigned(1 downto 0) := "00";
    signal l_am, l_ah, s_dm : unsigned(7 downto 0) := (others => '0');
    signal x_dw : unsigned(1 downto 0) := "00";
    signal l_cl   : unsigned(4 downto 0) := (others => '0');
    signal l_pa   : unsigned(9 downto 0) := (others => '0');
    signal l_pb   : unsigned(10 downto 0) := (others => '0');
    signal l_ac   : unsigned(14 downto 0) := (others => '0');
    signal l_cu   : unsigned(8 downto 0) := (others => '0');
    type t_ri is array (0 to 5) of unsigned(8 downto 0);
    signal l_ri   : t_ri := (others => (others => '0'));

    -- the maps at the pixel
    signal s_ma   : unsigned(7 downto 0);
    signal m_r0   : unsigned(1 downto 0) := "00";
    signal m_fy, m_q, m_w : unsigned(4 downto 0) := (others => '0');
    signal m_n, m_p : unsigned(5 downto 0) := (others => '0');
    signal m_j    : unsigned(2 downto 0) := (others => '0');
    signal m_sr   : std_logic_vector(16 downto 0) := (others => '0');
    signal m_m    : unsigned(7 downto 0) := (others => '0');
    signal m_pr, m_p1 : unsigned(12 downto 0) := (others => '0');
    signal m_t    : unsigned(8 downto 0) := (others => '0');
    signal m_df   : signed(9 downto 0) := (others => '0');
    signal l_x2 : std_logic := '0';
    signal t_g  : unsigned(4 downto 0) := (others => '0');
    signal m_rb, m_en, m_wt, m_11, m_nc, m_nd : std_logic := '0';
    signal w_f1 : std_logic_vector(2 downto 0) := "000";                -- width and rounding of the beam before
    signal m_go   : std_logic;
    type t_mv is array (0 to 5) of unsigned(12 downto 0);
    type t_ms is array (0 to 5) of signed(9 downto 0);
    signal m_v    : t_mv := (others => (others => '0'));
    signal m_s    : t_ms := (others => (others => '0'));

    -- the combs at the pixel
    type t_a7 is array (0 to 2) of unsigned(6 downto 0);
    type t_a3 is array (0 to 2) of std_logic_vector(2 downto 0);
    type t_x7 is array (0 to 2) of std_logic_vector(6 downto 0);
    type t_s13 is array (0 to 2) of signed(12 downto 0);
    type t_s15 is array (0 to 2) of signed(14 downto 0);
    type t_u13 is array (0 to 1) of unsigned(12 downto 0);
    type t_u14 is array (0 to 1) of unsigned(13 downto 0);
    type t_l13 is array (0 to 2) of std_logic_vector(12 downto 0);
    type t_w29 is array (0 to 2) of std_logic_vector(28 downto 0);
    type t_s9 is array (0 to 2) of signed(8 downto 0);
    type t_s8 is array (0 to 2) of signed(7 downto 0);
    type t_a5 is array (0 to 2) of unsigned(4 downto 0);
    signal s_pre, c_run, q_bc : std_logic := '0';
    signal l_x : std_logic := '0';                                        -- c_x(3) of comb B, where it is read in turns with C
    signal p4_k : std_logic_vector(2 downto 0) := "111";                  -- nobody there
    signal q_sb   : std_logic;
    signal q_l    : unsigned(2 downto 0) := (others => '1');
    signal q_v, q_p, c_wi, c_of : std_logic_vector(2 downto 0) := "000";
    signal c_ld, c_go : std_logic_vector(2 downto 0);
    signal c_st   : unsigned(4 downto 0);
    signal s_raa, s_rab : unsigned(7 downto 0);
    signal c_w1, c_w2 : std_logic_vector(28 downto 0) := (others => '0');
    signal c_wd   : t_w29;
    signal c_nf   : t_a3;
    signal c_f0, c_f1 : t_a3 := (others => (others => '0'));
    constant l_bc : std_logic_vector(2 downto 0) := "110";               -- the combs that are read ahead
    signal c_r    : t_s15 := (others => (others => '0'));
    signal c_dx   : t_s13 := (others => (others => '0'));
    signal c_fr   : std_logic_vector(2 downto 0) := "000";
    signal b_a    : t_a7 := (others => (others => '0'));
    signal c_x    : t_x7 := (others => (others => '0'));
    type t_u5 is array (0 to 2) of unsigned(4 downto 0);
    signal c_bd   : t_u5 := (others => (others => '0'));             -- the part of a bead's darkness that lies in the word (1/4 octave)
    signal c_d4   : t_u14 := (others => (others => '0'));
    signal c_d1   : t_u13 := (others => (others => '0'));
    signal c_lt   : t_l13 := (others => (others => '0'));

    -- the lines' light
    signal p2_a, p4_e, p4_l : t_a7 := (others => (others => '1'));
    signal p2_b   : t_s9 := (others => (others => '0'));
    signal p2_f   : std_logic_vector(2 downto 0) := "000";
    signal p3_e   : t_s8 := (others => (others => '0'));
    signal p3_n   : t_a5 := (others => (others => '0'));
    signal p5_e, p5_l, p5_ec, p5_lc, p6_e, p6_l, p7_l, p9_g, p9_l, p10_c, p10_w, p10_l, p11_c, p11_w : unsigned(6 downto 0) := (others => '1');
    signal p5_es, p5_ls : std_logic := '0';
    signal p5_nr : std_logic := '0';
    signal p6_es, p6_ls, p7_es, p7_ls, p9_es, p9_ls, p10_s, p12_z : std_logic_vector(1 downto 0) := "00";
    signal p7_g, p11_u, v_cu : unsigned(5 downto 0) := (others => '0');
    signal p12_c, p12_w, p13_c, p13_w, x1_w : unsigned(7 downto 0) := (others => '0');
    signal p12_x, p12_y : unsigned(2 downto 0) := (others => '0');
    signal p13_u  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_coa  : unsigned(7 downto 0);

    -- the mixing
    type t_b8 is array (0 to 1) of unsigned(7 downto 0);
    type t_b9 is array (0 to 1) of unsigned(8 downto 0);
    type t_b10 is array (0 to 1) of unsigned(9 downto 0);
    type t_b11 is array (0 to 1) of unsigned(10 downto 0);
    type t_b13 is array (0 to 1) of unsigned(12 downto 0);
    type t_b5 is array (0 to 1) of unsigned(4 downto 0);
    signal x1_p   : t_b8 := (others => (others => '0'));
    signal x2_l, x5_m, x6_c : t_b9 := (others => (others => '0'));
    signal x1_a, x3_q : t_b11 := (others => (others => '0'));
    signal x1_b, x4_e : t_b13 := (others => (others => '0'));
    signal x2_q   : t_b10 := (others => (others => '0'));
    signal x5_n   : t_b5 := (others => (others => '0'));
    signal x7_a, x7_b : unsigned(9 downto 0) := (others => '0');
    signal x7_c, x8_c, x8_y, s_ey : unsigned(8 downto 0) := (others => '0');
    signal e_o    : std_logic := '0';                                -- the pixel at C_P - 3 is an even one (red)
    signal x9_m   : unsigned(2 downto 0) := "000";
    signal x9_d   : signed(9 downto 0) := (others => '0');
    signal x10_d, y9_c, y10_c : signed(10 downto 0) := (others => '0');

    -- the processor
    signal c_on   : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(C_PMA - 1 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ax, c_ra : unsigned(C_PMA - 1 downto 0);
    signal c_xr   : std_logic_vector(8 downto 0) := (others => '0');
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal c_ng, c_hold, c_gr : std_logic;
    signal x_x, x_fc, x_jb, x_fin, x_lc, x_vs, x_dm, x_th, x_gy, x_gc, x_set, x_wa, x_gl, x_sc : std_logic;
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s
    signal s_set  : std_logic_vector(2 downto 0) := "000";

    -- output
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_oc0, s_oc1, s_oc2 : signed(9 downto 0) := (others => '0');    -- colour, Cr and Cb by turns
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
                when 0 | 4      => s_vc <= "11"; s_vstep <= "100"; s_hs <= "1000";     -- 480
                when 8 | 12     => s_vc <= "10"; s_vstep <= "100"; s_hs <= "1000";     -- 576
                when 5 | 6 | 14 => s_vc <= "01"; s_vstep <= "011"; s_hs <= "0110";    -- 720p
                when others     => s_vc <= "00"; s_vstep <= "010"; s_hs <= "0100";    -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is
                when 11 | 3 | 9 | 7 | 13 | 15 => s_slow <= '1';                -- 24 .. 30 fields a second
                when others                   => s_slow <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is                                -- eighths of a unit from line to line
                when 0          => k_dl <= to_unsigned(36, 6);
                when 4          => k_dl <= to_unsigned(18, 6);
                when 8          => k_dl <= to_unsigned(30, 6);
                when 12         => k_dl <= to_unsigned(15, 6);
                when 5 | 6 | 14 => k_dl <= to_unsigned(12, 6);
                when 1 | 2 | 10 => k_dl <= to_unsigned(16, 6);
                when others     => k_dl <= to_unsigned(8, 6);
            end case;
            s_one <= '0';
            if s_tid(2 downto 0) = "000" then                                  -- 480i, 576i: one colour a field
                s_one <= '1';
            end if;
            s_sd <= s_vc(1);
            if s_vc(1) = '1' then
                s_lc <= to_unsigned(44, 6);
            else
                s_lc <= to_unsigned(59, 6);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Generated avid. It starts 2 or 3 clocks after the source's first avid
    -- rise of the line, whichever keeps the hsync -> start parity at the
    -- source's usual value (saturating vote), and ends after 1920 units, 1440
    -- at 4 : 3 (or at hsync). The encoders pair Cb / Cr by counting from hsync.
    ---------------------------------------------------------------------------
    o_nx  <= o_vx + resize(s_vstep, 13);
    g_end <= '1' when o_nx(11 downto 8) = "1111" or (s_sd = '1' and o_nx(11 downto 6) = "110101") else '0';
    g_go <= '1' when (g_sel = '0' and g_rsr(0) = '1') or (g_sel = '1' and g_rsr(1) = '1') else '0';

    p_gavid : process(clk)
    begin
        if rising_edge(clk) then
            g_hsq <= data_in.hsync_n;
            g_hsr <= g_hsq and not data_in.hsync_n;    -- hsync_n falling
            g_avq <= data_in.avid;

            if g_hsr = '1' then
                g_ph  <= '0';
                g_arm <= '1';
            else
                g_ph <= not g_ph;
            end if;
            g_rsr <= g_rsr(0) & '0';
            if data_in.avid = '1' and g_avq = '0' and g_arm = '1' then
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
            elsif g_avid = '1' then
                if g_end = '1' or g_hsr = '1' then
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
            -- light: two stages, one less than it takes to make the avid, so the pixel in front of the line's first one is there too; after the last one it
            -- stays. Colour: two, one of the two kinds a pixel (s_par: Cr)
            if data_in.avid = '1' then
                s1_y <= unsigned(data_in.y);
            end if;
            if s_sw(4) = '1' then                      -- S11
                s3_y <= s4_oy & "00";
            else
                s3_y <= s1_y;
            end if;
            s_par <= not s_par or g_go;
            s1_p  <= s_par;
            if s_par = '0' then                        -- the hardware carries Cr on u and Cb on v
                s1_c <= (not data_in.v(9)) & data_in.v(8 downto 1);
            else
                s1_c <= (not data_in.u(9)) & data_in.u(8 downto 1);
            end if;
            if s_sw(4) = '0' then
                s2_c <= s1_c;
            elsif s1_p = '0' then
                s2_c <= std_logic_vector(resize(s4_ou, 9));
            else
                s2_c <= std_logic_vector(resize(s4_ov, 9));
            end if;
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
            s3_av <= g_avid;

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

            if g_avid = '1' and s3_av = '0' then
                s_x <= (others => '0');
            else
                s_x <= s_x + 1;
            end if;
            s_wp <= s_wp + 1;
        end if;
    end process;
    s_pt <= s_sw(0);
    s_lm <= s_sw(2);

    ---------------------------------------------------------------------------
    -- Osc: two travelling waves on a 4-pixel grid, one square table shared, summed and clipped into lights.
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
            -- the two phases at the line's start (1024 a period; the row count is the height)
            v_y  := shift_right(k_d, 2)(11 downto 0) + shift_right(k_d, 4)(11 downto 0);
            o_ra <= shift_right(v_y, 2) + s_fc(11 downto 0);
            o_rb <= not shift_right(v_y, 1) - s_fc(11 downto 0);

            if g_go = '1' then
                o_ph <= "00";
            else
                o_ph <= o_ph + 1;
            end if;
            if g_avid = '0' then
                o_vx <= (others => '0');
                if s_sd = '1' then                                            -- (SD shows the 4 : 3 middle, 240 units on: 256, for this light comes 8
                    o_vx(9) <= '1';                                           -- pixels late, 16 units there and 8 at 1080 lines)
                end if;
            else
                o_vx <= o_nx;
            end if;
            -- the group in the pipe when the line starts is dropped
            if g_go = '1' then
                o_ok <= '0';
            elsif o_ph = 1 and g_avid = '1' and s3_av = '1' and s_x(2) = '1' then
                o_ok <= '1';
            elsif g_avid = '0' then
                o_ok <= '1';
            end if;

            case o_ph is
                when "00"   => v_r := o_ra; v_x := o_vx(12 downto 1);
                when others => v_r := o_rb; v_x := shift_right(o_vx(12 downto 1), 1);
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
            elsif o_ph /= 1 then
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
                    v_v := signed(resize(o_r, 10)) + resize(o_a8, 10) + 45;       -- (16 .. 237)
                    s4_oy <= unsigned(v_v(7 downto 0));
                    s4_ou <= signed((not v_n) & (std_logic_vector(v_l) xor (6 downto 0 => not v_n)));
                end if;
                if o_ph = 0 then
                    s4_ov <= signed((not v_n) & (std_logic_vector(v_l) xor (6 downto 0 => not v_n)));
                end if;
            end if;
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- The rings. r_lv: light and avid of stage 3, hsync of stage 2; read so that light and avid are at C_P - 4 in s_lvq. r_lc: colour of stage 2, Cr of the
    -- even pixels and Cb of the odd ones; at C_P + 4 in s_lcq; with it avid and the syncs for the way out.
    ---------------------------------------------------------------------------
    p_rlv : process(clk)
    begin
        if rising_edge(clk) then
            r_lv(to_integer(s_wp)) <= "0000" & std_logic_vector(s3_y) & s3_av & s2_hs;
            s_lvq <= r_lv(to_integer(s_wp - (C_P - 8)));
            r_lc(to_integer(s_wp)) <= "000" & s3_av & s2_vs & s2_hs & s2_c & '0';
            s_lcq <= r_lc(to_integer(s_wp - (C_P + 1)));
        end if;
    end process;

    -- syncs and avid go on through flip-flops
    p_syn : process(clk)
    begin
        if rising_edge(clk) then
            p_av(C_P - 3) <= p_av(C_P - 4);
            p_av(C_P - 2) <= p_av(C_P - 3);
            p_av(C_LAT - 1 downto C_P + 6) <= p_av(C_LAT - 2 downto C_P + 5);
            p_hs(C_LAT - 1 downto C_P + 5) <= p_hs(C_LAT - 2 downto C_P + 4);
            p_vs(C_LAT - 1 downto C_P + 5) <= p_vs(C_LAT - 2 downto C_P + 4);
            s_hq  <= s_lvq(0);
            s_pre <= s_lvq(0) and not s_hq;                               -- (the end of hsync)
        end if;
    end process;
    p_av(C_P - 4) <= s_lvq(1);
    p_av(C_P + 5) <= s_lcq(12);
    p_vs(C_P + 4) <= s_lcq(11);
    p_hs(C_P + 4) <= s_lcq(10);
    ---------------------------------------------------------------------------
    -- Rows of cells: k_d = the line's place in 1/8 units: row (6 bits) and 1/256 of one. (It is 4 units ahead of the picture, so that the last row fills.
    -- Everything counts in these.) A row is taken in from the lines that cross 32, 56, 80 .. (s_one: 32, 80 ..), so its last quarter is free: there the
    -- finished row is worked out (k_cv, k_cr). k_le = the end of a line, after its cells.
    ---------------------------------------------------------------------------
    p_row : process(clk)
        variable v_d : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            k_cv <= '0';
            k_le <= p_av(C_P + 9) and not p_av(C_P + 8);                  -- (cells still coming in: up to C_P + 8)
            v_d  := k_d + k_dl;
            if s_fld = '1' then
                k_d  <= resize(k_dl, 14) + 32;
                k_th <= to_unsigned(32, 8);
                k_n  <= (others => '0');
            elsif k_le = '1' then
                k_d <= v_d;
                if v_d(8) /= k_d(8) then
                    k_th <= to_unsigned(32, 8);
                    k_n  <= (others => '0');
                elsif k_sm = '1' then
                    k_n <= k_n + 1;
                    if s_one = '1' then
                        k_th <= k_th + 48;
                    else
                        k_th <= k_th + 24;
                    end if;
                end if;
                if k_sm = '1' and k_n(1 downto 0) = 3 and (k_n(2) or s_one) = '1' then
                    k_cv <= '1';
                    k_cr <= k_d(13 downto 8);
                end if;
            end if;
            k_sm <= '0';
            if k_d(7 downto 0) >= k_th and k_n(3) = '0' and (k_n(2) and s_one) = '0' then
                k_sm <= '1';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Cells coming in. h_x = the pixel's place in them, column (6 bits) and 1/128, at C_P - 3. Pairs of pixels, 8 of them a cell and line: light, and
    -- one Cb and one Cr, whose colour comes 8 clocks later (h_c at C_P + 5). r_ca holds the running sums: light, Cb, Cr by column; r_ca's word of the
    -- cell being summed waits in h_q.
    ---------------------------------------------------------------------------
    p_sum : process(clk)
        variable v_s, v_n : std_logic;
        variable v_o : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            -- light with black at 0: C_P - 3
            l0_y <= (unsigned(s_lvq(11 downto 8)) - 1) & unsigned(s_lvq(7 downto 2));
            if s_lvq(11 downto 8) = "0000" then
                l0_y <= (others => '0');
            end if;
            l1_y <= l0_y;
            h_c  <= signed(s_lcq(9 downto 1));
            if p_av(C_P - 3) = '0' or p_av(C_P - 4) = '0' then
                h_x <= resize(s_hs(3 downto 1), 13);
                h_o <= '0';
            else
                h_x <= h_x + s_hs;
                h_o <= not h_o;
            end if;
            -- a pair's first pixel decides whether it is taken, and whether the cell before is complete
            case s_vc is
                when "00"   => v_s := not h_x(3);
                when "01"   => v_s := not (h_x(3) and h_x(2));
                when others => v_s := '1';
            end case;
            h_tk <= h_tk(8 downto 1) & (v_s and k_sm and p_av(C_P - 3) and not h_o);
            v_n  := '0';
            if p_av(C_P - 2) = '1' and k_sm = '1' and h_o = '0' and (p_av(C_P - 3) = '0' or h_x(7) /= h_g(0)) then
                v_n := '1';
            end if;
            h_fl <= h_fl(7 downto 1) & v_n;
            if h_o = '0' and p_av(C_P - 3) = '1' then
                h_g <= h_x(12 downto 7);
            end if;
            if v_n = '1' then
                h_gw <= h_g;
            end if;

            -- light: two pixels, then the cell's pairs; the colours one after the other
            h_a <= resize(l0_y, 11) + resize(l1_y, 11);
            if h_fl(1) = '1' then
                h_sy <= (others => '0');
            elsif h_tk(2) = '1' then
                h_sy <= h_sy + h_a;
            end if;
            if h_fl(7) = '1' then
                h_su <= (others => '0');
            elsif h_tk(8) = '1' then
                h_su <= h_su + h_c;
            end if;
            if h_fl(8) = '1' then
                h_sv <= (others => '0');
            elsif h_tk(9) = '1' then
                h_sv <= h_sv + h_c;
            end if;

            -- into the running sums
            if u_cv = '1' then
                s_caa <= u_sa;
            elsif h_fl(4) = '1' then
                s_caa <= "01" & h_gw;
            elsif h_fl(5) = '1' then
                s_caa <= "10" & h_gw;
            else
                s_caa <= "00" & h_g;
            end if;
            if k_n = 0 and u_cv = '0' then
                h_q <= (others => '0');
            else
                h_q <= signed(s_caq);
            end if;
            if h_fl(7) = '1' then
                v_o := h_su;
            elsif h_fl(8) = '1' then
                v_o := h_sv;
            else
                v_o := signed('0' & h_sy(13 downto 2));
            end if;
            s_cwd <= std_logic_vector(h_q + v_o);
            s_cwe <= h_fl(1) or h_fl(7) or h_fl(8);
            s_cwa <= h_fl(8) & h_fl(7) & h_gw;
        end if;
    end process;

    p_rca : process(clk)
    begin
        if rising_edge(clk) then
            if s_cwe = '1' then
                r_ca(to_integer(s_cwa)) <= s_cwd;
            end if;
            s_caq <= r_ca(to_integer(s_caa));
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- A finished row of sums goes into the cells, eight clocks a cell: Y 6 bits, Cb and Cr 5 bits (from 0 up). The field's lowest and highest light.
    ---------------------------------------------------------------------------
    u_sa <= u_z(1 downto 0) & u_c;

    p_cel : process(clk)
        variable v_q : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            if u_cv = '0' then
                u_z <= (others => '0');
                u_c <= (others => '0');
                if k_cv = '1' then
                    u_cv <= '1';
                    u_wr <= k_cr;
                end if;
            elsif u_z /= 7 or s_cew = '1' then
                u_z <= u_z + 1;
                if u_z = 7 then
                    u_c <= u_c + 1;
                    if u_c = s_lc then
                        u_cv <= '0';
                    end if;
                end if;
            end if;
            u_wa <= f_la(u_wr, u_c);
            v_q := h_q;
            if s_one = '1' then                                            -- (half as many lines)
                v_q := shift_left(h_q, 1);
            end if;
            case to_integer(u_z) is
                when 3      => u_wd(15 downto 10) <= std_logic_vector(v_q(14 downto 9));
                when 4      => u_wd(9 downto 5)   <= (not v_q(14)) & std_logic_vector(v_q(13 downto 10));
                when 5      => u_wd(4 downto 0)   <= (not v_q(14)) & std_logic_vector(v_q(13 downto 10));
                when others => null;
            end case;
            if u_z = 1 and u_c = 0 and u_wr = 0 then
                u_lo <= (others => '1');
                u_hi <= (others => '0');
            elsif u_z = 6 then
                if unsigned(u_wd(15 downto 10)) < u_lo then u_lo <= unsigned(u_wd(15 downto 10)); end if;
                if unsigned(u_wd(15 downto 10)) > u_hi then u_hi <= unsigned(u_wd(15 downto 10)); end if;
            end if;
        end if;
    end process;
    s_cew <= '1' when u_z = 7 and (t_ca /= u_wa or t_on = '0') else '0';   -- (never in the clock in which the tracer reads there)

    p_rce : process(clk)
    begin
        if rising_edge(clk) then
            if s_cew = '1' then
                r_ce(to_integer(u_wa)) <= u_wd;
            end if;
            s_ceq <= r_ce(to_integer(t_ca));
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- The walker: goes along a comb from left to right, two clocks a beam: x (from the picture's left edge) from border to middle to border, the beam's
    -- slope beside it. It starts six beams early, in front of the first one, where intervals have no width. Jobs (j_ty): 0 the words of a line, 1 the
    -- light of one place, 2 go to beam w_ne for the tracer. A job's numbers come out of the processor's memory while the processor stands still (w_ld);
    -- for the words two headers are worked out on the way: 4 S and S, less a pixel.
    ---------------------------------------------------------------------------
    w_ms <= '1' when w_lc(4 downto 3) = "00" and w_lc(1) = '1' else '0';                      -- (less a pixel)
    w_pa <= "110000010" when w_ms = '1' else                                                  -- mone
            "110001101" when w_lc = 13 and j_ty(1) = '1' else                                 -- jk
            "1101111" & unsigned(j_cb) when w_lc = 13 else                                    -- ne
            "11000" & w_lc(3 downto 0) when w_lc(4) = '0' else                                -- slo, shi, bhi, blo, yw
            "1101" & w_lc(2 downto 0) & unsigned(j_cb);                                       -- bd, sd, k1, k2, du

    w_op0 <= w_i(7) when w_ru = '1' else not (not w_lc(4) and not w_lc(1) and (w_lc(3) xor w_lc(2)));
    w_opw <= w_wd when w_ru = '1' else not w_lc(3);

    p_wlk : process(clk)
        variable v_o  : unsigned(24 downto 0);
        variable v_s  : unsigned(19 downto 0);
        variable v_b  : unsigned(5 downto 0);
        variable v_l  : unsigned(8 downto 0);
        variable v_w  : unsigned(3 downto 0);
        variable v_f  : std_logic_vector(2 downto 0);
        variable v_h  : std_logic;
    begin
        if rising_edge(clk) then
            -- Late in a line (from column 40 to the next line's first cell, but not between the fields) the tracer gets no new job, and light only one
            -- behind comb C's, which are the shortest: the words of the next line must never wait for more than two jobs. The last comb's have to begin
            -- before that line ends, when the banks change places.
            s_late <= h_g(5) and h_g(3) and not s_nav(10);
            t_go <= '0';
            -- a job begins
            if w_ld = '0' and w_ru = '0' then
                w_lc <= (others => '0');
                w_ld <= j_rq and c_gr and not j_tk and not gl_on;
            elsif w_ld = '1' then
                w_lc <= w_lc + 1;
            end if;
            j_tk <= '0';
            if w_ld = '1' and w_lc = 20 then
                j_tk <= '1';
            end if;
            if w_ld = '1' and w_lc = 21 then
                w_ld <= '0';
                w_ru <= '1';
            end if;
            if j_tk = '1' then
                j_rq <= '0';
            elsif x_jb = '1' then
                j_rq <= '1';
                j_cb <= c_xr(1 downto 0);
                j_fm <= c_xr(6 downto 5);
                j_ty <= c_xr(8 downto 7);
            end if;

            -- numbers from the memory, a clock after their address
            if w_ld = '1' then
                case to_integer(w_lc) is
                    when 1      => w_ss(2 downto 0)  <= unsigned(s_pmq(15 downto 13));
                    when 2      => w_ss(17 downto 3) <= unsigned(s_pmq(14 downto 0));
                    when 13     => w_y  <= unsigned(s_pmq(14 downto 3));
                    when 14     => w_ne <= unsigned(s_pmq(6 downto 0));
                    when 18     => w_sd <= s_pmq;
                    when 19     => w_k1 <= unsigned(s_pmq(6 downto 0));
                    when 20     => w_k2 <= unsigned(s_pmq(6 downto 0));
                    when 21     => w_du <= signed(s_pmq(9 downto 0));
                    when others => null;
                end case;
            end if;

            -- how far a string may swing (half units): to 3 units from its interval's border
            v_l  := ('0' & w_ss(17 downto 10)) - 6;
            w_dn <= '0';                                                  -- (right at its corner a fan's beams stand closer than the combs can step: closer than
            w_fz <= '0';                                                  -- 4, 6, 6 units, 3 to 4 pixels, they are left out, and its comb begins with the first
            v_h  := s_vstep(1) and not s_vstep(0);                        -- one of the wider part; over one unit more they come out of the dark)
            if w_ss(16 downto 13) = 0 and s_lm = '0' then
                w_dn <= not (w_ss(12) and (w_ss(11) or v_h));
                w_fz <= w_ss(12) and (w_ss(11) xor v_h) and not w_ss(10);
            end if;
            w_sm <= v_l(4 downto 0) or (4 downto 0 => v_l(7) or v_l(6) or v_l(5));
            if v_l(8) = '1' then w_sm <= (others => '0'); end if;

            -- x: half an interval a clock
            if w_op0 = '1' then
                v_o := (others => '0');
            elsif w_opw = '1' then
                v_o := "00000" & w_ss & "00";
            else
                v_o := "0000000" & w_ss;
            end if;
            if w_ld = '1' and w_lc = 16 and j_ty = "00" then              -- (the picture's combs count from 16 units in front of it, not behind)
                v_o(16) := '1';
            end if;
            v_o := w_x + v_o;
            if w_ld = '1' and w_lc(1 downto 0) = 3 and w_lc(4) = '0' and (w_lc(3) and w_lc(2)) = '0' then      -- (3, 7, 11)
                w_x <= (others => '0');
                if w_lc(3) = '1' then
                    w_x(24 downto 9) <= unsigned(s_pmq);
                else
                    w_x(24 downto 9) <= unsigned(s_pmq(15 downto 3)) & (s_vstep(1) and not s_vstep(0)) & (s_vstep(1) and s_vstep(0)) & '0';     -- less a pixel
                end if;
            elsif w_ld = '1' and w_lc = 12 then
                w_x(8 downto 0)  <= unsigned(s_pmq(15 downto 7));
            else
                w_x <= v_o;
            end if;
            -- the slope
            if w_ru = '0' or w_i(7) = '1' then
                v_s := (others => '0');
            elsif w_wd = '1' then
                v_s := unsigned(resize(signed(w_sd), 20));
            else
                v_s := unsigned(resize(signed(w_sd(15 downto 2)), 20));
            end if;
            if w_ld = '1' and w_lc = 17 then
                w_sl <= unsigned(s_pmq) & "0000";
            else
                w_sl <= w_sl + v_s;
            end if;

            -- the walk
            w_ph <= w_ru and not w_ph;
            if w_ru = '0' then
                w_i  <= to_unsigned(250, 8);
                w_wd <= '1';
                w_e1 <= '0';
                w_e2 <= '0';
                w_fd <= '0';
                w_u  <= (others => '0');
                if j_f(1) /= j_f(0) then                                  -- (the corners' colours run the other way)
                    w_u <= "1011111111111";
                end if;
            else
                if w_ph = '0' then
                    w_wp <= w_wd;
                    w_xp <= w_x(8);
                    w_eq <= '0';                                          -- the last beam (or, but for the tracer, one beyond the right edge)
                    if j_t(1) = '0' and w_i(7) = '0' and w_x(24) = '0' and (w_x(23 downto 22) /= 0 or (s_sd = '1' and w_x(21 downto 20) = 3)) then
                        w_eq <= '1';
                    end if;
                    if w_i = '0' & w_ne then
                        w_eq <= '1';
                        if j_t = "10" then
                            t_go <= '1';
                        end if;
                    end if;
                    if w_i(7) = '0' and ((w_x(24) = '0' and (w_dn = '0' or w_wd = '1')) or w_e1 = '1') then
                        w_fd <= '1';
                    end if;
                else
                    w_i <= w_i + 1;
                    if w_i(6 downto 0) = w_k1 then
                        w_wd <= '0';
                    elsif w_i(6 downto 0) = w_k2 then
                        w_wd <= '1';
                    end if;
                    if w_eq = '1' then
                        w_e1 <= '1';
                        if j_t = "10" then
                            w_ru <= '0';
                        end if;
                    end if;
                    w_e2 <= w_e1;
                    if w_e2 = '1' then
                        w_ru <= '0';
                    end if;
                    if w_i(7) = '0' and w_i(6 downto 1) /= 0 then
                        w_u <= w_u + unsigned(resize(w_du, 13));
                    end if;
                end if;
            end if;
            if w_ld = '1' then
                j_t <= j_ty;
                j_c <= j_cb;
                j_f <= j_fm;
                j_b <= '0';
                if j_ty = "00" and s_lm = '0' and s_sw(1) = '0' and j_cb = "00" then      -- (the curtain: from above and from below in one)
                    j_b <= '1';
                end if;
                j_k <= s_bk xor not l_same;
                if j_ty = "00" then
                    l_cb(to_integer(unsigned(j_cb))) <= '1';
                end if;
            end if;
            if s_fld = '1' then
                w_ld <= '0';
                w_ru <= '0';
                j_rq <= '0';
                l_cb <= "000";
            end if;

            -- lines: each has its words made during the one before; the first one's during the vertical blanking
            if s_fld = '1' then
                l_f    <= '1';
                l_same <= '1';
                l_rq   <= '1';
                s_bk   <= '0';
            else
                if x_lc = '1' then
                    l_same <= l_f;
                    l_f    <= '0';
                end if;
                if k_le = '1' then
                    s_bk <= not s_bk;
                    l_rq <= '1';
                elsif x_lc = '1' and l_f = '0' then
                    l_rq <= '0';
                end if;
            end if;

            -- what goes into the words' memories: in LOAD and in the first clock of a beam the headers, in the second one the word of the beam two back
            w_we <= '0';
            w_wa <= w_i(6 downto 0);
            if w_ld = '1' or w_ph = '0' then
                w_wq <= "000000000" & w_x(21) & w_x(24) & w_wp & std_logic_vector(w_i(6 downto 0)) & std_logic_vector(w_x(20 downto 8));
                if w_ld = '1' then
                    w_wa <= "111111" & w_lc(3);
                    if j_ty = "00" and (w_lc = 6 or w_lc = 10) then
                        w_we <= '1';
                    end if;
                else
                    w_wa <= "1111101";
                    if j_t = "00" and w_ru = '1' and w_fd = '0' and w_i(7) = '0' and ((w_x(24) = '0' and (w_dn = '0' or w_wd = '1')) or w_e1 = '1') then
                        w_we <= '1';
                    end if;
                end if;
            else
                v_f := w_e1 & w_wd & (v_o(8) xor w_xp xor ((w_wd and w_ss(5)) or (not w_wd and w_ss(7))));
                v_b := ('0' & m_br) + f_dim(m_sp);                        -- (a swinging string is seen weaker)
                if w_fz = '1' and w_wd = '0' then v_b(4 downto 1) := v_b(4 downto 1) or not w_ss(9 downto 6); end if;
                if v_b(5) = '1' or (w_dn = '1' and w_wd = '0') then v_b := (others => '1'); end if;
                v_w := w_sm(3 downto 0) or (3 downto 0 => w_sm(4));
                if m_nr(1) = '1' then v_w := w_sm(4 downto 1); end if;
                if m_sp < v_w then v_w := m_sp; end if;
                w_wq <= std_logic_vector(w_u(12 downto 7)) & std_logic_vector(m_of) & std_logic_vector(m_d) & std_logic_vector(m_nr)
                        & std_logic_vector(v_w) & std_logic_vector(v_b(4 downto 0)) & v_f;
                if j_c /= "00" then                                       -- (combs B and C read a beam ahead)
                    w_wq(2 downto 0) <= w_f1;
                end if;
                w_f1 <= v_f;
                w_we <= not w_i(7);
                if j_t /= "00" then
                    w_we <= '0';
                end if;
            end if;
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- The records of the beams a job goes along: stop H (half units) and pluck out of r_us, who is there out of r_fd, one record a clock (a string's two
    -- halves one after the other). Out of them, in 1/8 octaves: how bright the beam is here, what it gives to the air and to the scene; how far it swings;
    -- where a bead is. A beam's first record is in v1 two clocks after its address, and so on.
    ---------------------------------------------------------------------------
    s_wa(8 downto 7) <= g_a(8 downto 7) when gl_on = '1' else "11" when w_ph = '1' and j_b = '1' else unsigned(j_f);
    s_wa(6 downto 0) <= g_a(6 downto 0) when gl_on = '1' else w_i(6 downto 0) + ("0000" & w_ld3);
    -- how many beams the records are read ahead: 4 light, 2 words (in a fan the second clock reads the one after: 3), 0 tracer
    w_ld3 <= j_t(0) & not (j_t(1) or j_t(0)) & (w_ph and not (j_b or j_t(1) or j_t(0)));

    p_rcd : process(clk)
        variable v_a  : signed(12 downto 0);
        variable v_m  : unsigned(11 downto 0);
        variable v_w  : unsigned(7 downto 0);
        variable v_5, v_6, v_n : unsigned(4 downto 0);
        variable v_t  : unsigned(5 downto 0);
        variable v_s  : unsigned(6 downto 0);
        variable v_in, v_sg, v_ov : std_logic;
        variable v_p  : signed(8 downto 0);
        variable v_h  : unsigned(6 downto 0);
        variable v_x, v_y : std_logic;
    begin
        if rising_edge(clk) then
            -- v1
            v0_d <= '0';
            if (w_ph = '1' and j_b = '1') or j_f = "11" then              -- (this beam comes from below)
                v0_d <= '1';
            end if;
            v1_h <= unsigned(s_usq(11 downto 0));
            v1_p <= unsigned(s_usq(15 downto 12));
            v1_v <= unsigned(s_fdq(14 downto 12));
            v1_d <= v0_d;

            -- v2: how far the line is below the stop; the way the light has come, in 8 units
            v2_a <= f_s(w_y) - f_s(v1_h);
            v2_p <= v1_p;
            v2_v <= v1_v;
            v2_d <= v1_d;
            v2_s <= '1';
            if v1_v = 0 or (v1_d = '0' and (v1_h(11) and (v1_h(7) or (v1_h(6) and v1_h(5)))) = '1')
               or (v1_d = '1' and v1_h(11 downto 5) = 0 and (v1_h(4) and v1_h(3)) = '0') then
                v2_s <= '0';                                              -- (nobody there, or it goes through to the edge)
            end if;
            if v1_d = '1' then
                v2_w <= to_unsigned(135, 8) - w_y(11 downto 4);
            else
                v2_w <= w_y(11 downto 4);
            end if;

            -- v3: the same along the light (positive: beyond the stop)
            v3_a <= v2_a xor (12 downto 0 => v2_d);
            v3_p <= v2_p;
            v3_v <= v2_v;
            v3_d <= v2_d;
            v3_s <= v2_s;
            v3_w <= v2_w;

            -- v4: places in the tables
            v_a := v3_a;
            v_m := unsigned(v_a(11 downto 0)) xor (11 downto 0 => v_a(12));
            v_in := '1';
            if v_m(11 downto 5) /= 0 or (j_t(0) = '0' and v_m(4 downto 3) /= 0) then
                v_in := '0';
            end if;
            v4_in <= v_in;
            v4_ps <= not v_a(12);
            if j_t(0) = '1' then
                v4_li <= unsigned(v_a(5 downto 2));
            else
                v4_li <= unsigned(v_a(3 downto 0));
            end if;
            v4_v  <= v3_v;
            v4_p  <= v3_p;
            case to_integer(v3_p(3 downto 1)) is                          -- way run (0 .. 4) and pluck (6 .. 0)
                when 0      => v4_w <= ('0' & v3_w(7 downto 5)) + 6;
                when 1      => v4_w <= ('0' & v3_w(7 downto 5)) + 5;
                when 2 | 3  => v4_w <= ('0' & v3_w(7 downto 5)) + 4;
                when 4      => v4_w <= ('0' & v3_w(7 downto 5)) + 3;
                when 5      => v4_w <= ('0' & v3_w(7 downto 5)) + 2;
                when 6      => v4_w <= ('0' & v3_w(7 downto 5)) + 1;
                when others => v4_w <= ('0' & v3_w(7 downto 5));
            end case;
            v_5 := v3_w(4 downto 0);                                      -- the nearer end, in 8 units
            if v3_w(7 downto 5) /= 0 then
                v_5 := (others => '1');
            end if;
            v_6 := v_m(8 downto 4);
            if v_m(11 downto 9) /= 0 then
                v_6 := (others => '1');
            end if;
            if v_a(12) = '0' then
                v_6 := (others => '0');
            end if;
            if v_5 < v_6 then v4_t <= v_5; else v4_t <= v_6; end if;

            -- the place in the table of squares. Light: of the distance to the stop, 2 units a step (behind it for the scene: 21). Words: the nearest of
            -- the two stops and the spot at a string's end
            v_n := v_m(4 downto 0);
            if v_m(11 downto 5) /= 0 or v3_s = '0' or v3_v(2) = '0' then
                v_n := (others => '1');
            end if;
            v_sg := v_a(12) xor v3_d;
            if j_t(0) = '1' then
                if v_a(12) = '0' and w_ph = '1' then                      -- (along a leaning beam it is further: x 1, 4/3, 2, 8/3)
                    v_t := '0' & v_m(11 downto 7);
                    if v_nr(0) = '1' then
                        v_t := v_m(11 downto 6);
                    end if;
                    v_s  := ('0' & v_m(11 downto 6)) + ('0' & v_t);
                    v4_n <= v_s(4 downto 0);
                    v_ov := v_s(6) or v_s(5) or not v3_s;
                    if v_nr(1) = '1' then
                        v4_n <= v_s(3 downto 0) & '0';
                        v_ov := v_ov or v_s(4);
                    end if;
                    if v_ov = '1' then
                        v4_n <= (others => '1');
                    end if;
                else
                    v4_n <= v_m(6 downto 2);
                    if v_m(11 downto 7) /= 0 or v3_s = '0' then
                        v4_n <= (others => '1');
                    end if;
                end if;
            elsif w_ph = '1' then
                -- (a bead is wider than the strips of a fan, and would be cut there. So a strip whose own bead is not within 12 units of this line shows the
                -- one of the beam after it or before it, if that is; one whose own is 8 to 12 units away, only if the other is within 4)
                v_x   := not j_b and q_n(4) and ((p_n(4) nor p_n(3)) or (q_n(3) and (p_n(4) nand p_n(3))));
                v_y   := not j_b and q_n(4) and ((v_n(4) nor v_n(3)) or (q_n(3) and (v_n(4) nand v_n(3)))) and not w_eq;
                v4_n  <= q_n;  v4_sg <= q_sg;  v4_z <= q_z and not v_x;
                if v_x = '1' then
                    v4_n  <= p_n;  v4_sg <= p_sg;
                end if;
                if v_y = '1' or (j_b = '1' and v_n < q_n) then
                    v4_n  <= v_n;  v4_sg <= v_sg;  v4_z <= '0';
                end if;
                v4_nx <= v_y;
                v4_nb <= v_x or v_y;
            end if;
            -- (a string's end: a flare over 40 units; the picture begins at 10 half units and ends at 2168)
            v_t  := ('0' & (w_y(6 downto 2) xor (6 downto 2 => w_y(11)))) + 10;
            s_en <= v_t(4 downto 0);
            if v_t(5) = '1' or w_y(10 downto 7) /= 0 or (w_y(11) = '1' and j_b = '0') or j_c /= "00" or s_lm = '1' then
                s_en <= (others => '1');
            end if;
            if w_ph = '1' then
                q_n  <= s_en;
                q_z  <= '1';
                p_n  <= q_n;                                              -- (the beam before)
                p_sg <= q_sg;
            elsif v_n < q_n then
                q_n  <= v_n;
                q_sg <= v_sg;
                q_z  <= '0';
            end if;

            -- v5: soft end of the light (over 7 units; for the air over 28), the swing's shape, squares
            v_t := f_lit(v4_li);
            if v4_in = '0' then
                v_t := (others => v4_ps);
            end if;
            if s_pt = '1' and v_t > 12 then                               -- (S7: a third goes on)
                v_t := to_unsigned(12, 6);
            end if;
            v_s := ('0' & v_t) + v4_w;
            if v_s(6) = '1' then v_s := (others => '1'); end if;
            v5_a <= v_s(5 downto 0);
            v5_v <= v4_v;
            v5_t <= f_arc(v4_t);
            v5_p <= v4_p;
            v5_b <= f_sq5(v4_n);

            -- v6: with who is there (words) / with the job's numbers (light)
            if j_t(0) = '1' then
                v_s := ('0' & v5_a) + k_wa;
                if w_ph = '1' and s_pt = '0' then                         -- (the scene gets nothing along the way, but with S7)
                    v_s := (others => '1');
                end if;
            else
                v_s := ('0' & v5_a) + f_vis(v5_v);
            end if;
            v6_a <= v_s;
            if w_ph = '0' then
                v6_b <= ('0' & v5_b) + k_gl;
            else
                v6_b <= ('0' & v5_b) + k_sc;
                if s_dm = 0 then
                    v6_b <= (others => '1');
                end if;
            end if;
            v6_v <= v5_v;
            v6_s <= unsigned(f_mul(f_s(v5_p), v5_t)(7 downto 4));

            -- words: the brighter of the two halves
            if w_ph = '1' then
                q_br <= v6_a(4 downto 0);
                if v6_a(6 downto 5) /= 0 then q_br <= (others => '1'); end if;
                q_sp <= v6_s;
            elsif v6_a < q_br and j_b = '1' then
                m_br <= v6_a(4 downto 0);
                m_sp <= v6_s;
            else
                m_br <= q_br;
                m_sp <= q_sp;
            end if;
            -- words: the bead's middle beside the beam = slope x distance; a neighbour's one spacing further (half units; none where they stand far apart)
            if w_ph = '1' then
                v_sl <= signed(w_sl(19 downto 12));
                v_nr <= f_nar(w_sl(19 downto 14));
                m_nr <= v_nr;
                if s_sd = '1' then                                        -- (a pixel is 2 units: one step wider)
                    m_nr <= (v_nr(1) or v_nr(0)) & (v_nr(1) or not v_nr(0));
                end if;
            end if;
            v_pa <= f_mul(v_sl, v4_n(2 downto 0));
            v_pb <= f_mul(v_sl, v4_n(4 downto 3));
            v5_sg <= v4_sg;  v5_z <= v4_z;
            v6_sg <= v5_sg;  v6_z <= v5_z;
            v_of <= resize(v_pa, 13) + shift_left(resize(v_pb, 13), 3);
            if w_ph = '0' then                                            -- (w_wp, w_wd: this strip and the next one are wide)
                q_ch <= w_wd xor w_wp;                                    -- (in the next beam's turn: between the one before and this one)
                v_x  := q_ch;
                if v4_nx = '1' then
                    v_x := w_wd xor w_wp;
                end if;
                v_h  := w_ss(15 downto 9);                                -- S, 4 S; 2 1/2 S from the narrow part to the wide one
                if w_wp = '1' then
                    v_h := w_ss(13 downto 7);
                end if;
                if v_x = '1' then
                    v_h := w_ss(14 downto 8) + w_ss(16 downto 10);
                end if;
                v_y  := v4_nx xor v4_sg;                                  -- (to the left, or the whole is turned round)
                v5_x <= signed((v_y & v_h) xor ('0' & (6 downto 0 => v_y)));
                v5_no <= w_ss(17) or w_ss(16) or w_ss(15) or (w_ss(14) and (w_wp or v_x));
                if v4_nb = '0' then
                    v5_x  <= (others => '0');
                    v5_no <= not v5_v(2);                                 -- (its own: is the string lit?)
                end if;
            end if;
            v_p  := (resize(v_of(12 downto 5), 9) + resize(v5_x, 9)) xor (8 downto 0 => not v6_sg);
            m_of <= v_p(6 downto 0);
            if v6_z = '1' then
                m_of <= (others => '0');
            end if;
            m_d  <= v5_b(5 downto 1);
            if v5_no = '1' or v_p(8) /= v_p(6) or v_p(7) /= v_p(6) then
                m_d <= (others => '1');
            end if;
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- Between two pictures every stop in use glides a quarter of the way to its find, if that is more than 4 units away (twice a field at 24 .. 30 fields).
    -- A find more than 64 units away also plucks the string; the pluck dies away in half a second, fast at first. Eight clocks a record. With the camera nearly down the harp
    -- plays by itself: twice a second a string is plucked, a different one all over the picture (the count's bits in reverse).
    ---------------------------------------------------------------------------
    p_gld : process(clk)
        variable v_h : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            if s_fld = '1' then
                gl_on <= '1';
                gl_c  <= (others => '0');
            elsif gl_on = '1' then
                gl_c <= gl_c + 1;
                if gl_c(11 downto 0) = 4095 and (gl_c(12) or not s_slow) = '1' then
                    gl_on <= '0';
                end if;
            end if;
            gl_d <= f_s(unsigned(s_fdq(11 downto 0))) - f_s(unsigned(s_usq(11 downto 0)));
            gl_f <= '0';                                                  -- far, near
            gl_n <= '0';
            if gl_d(12 downto 7) /= "000000" and gl_d(12 downto 7) /= "111111" then gl_f <= '1'; end if;
            if t_gc(3 downto 1) = "000" and s_fc(4 downto 2) = "000" and g_a(8) = g_a(7)
               and g_a(6 downto 0) = (s_fc(5) & s_fc(6) & s_fc(7) & s_fc(8) & s_fc(9) & s_fc(10) & s_fc(11)) then
                gl_f <= '1';
            end if;
            if gl_d(12 downto 3) = "0000000000" or gl_d(12 downto 3) = "1111111111" then gl_n <= '1'; end if;
            v_h := v1_h;
            if gl_n = '0' then
                v_h := v_h + unsigned(resize(gl_d(12 downto 2), 12));
            end if;
            gl_q(11 downto 0) <= std_logic_vector(v_h);
            if gl_f = '1' then
                gl_q(15 downto 12) <= std_logic_vector(v1_p + 5);
                if v1_p > 10 then
                    gl_q(15 downto 12) <= "1111";
                end if;
            elsif ((s_fc(0) or s_fc(1)) = '0' or (s_fc(0) = '0' and v1_p(3 downto 2) /= 0) or v1_p(3 downto 2) = 3) and gl_c(12) = '0' and v1_p /= 0 then
                gl_q(15 downto 12) <= std_logic_vector(v1_p - 1);
            else
                gl_q(15 downto 12) <= std_logic_vector(v1_p);
            end if;
            gl_we <= '0';
            if gl_on = '1' and gl_c(2 downto 0) = 6 then
                gl_we <= '1';
            end if;
        end if;
    end process;
    g_a <= gl_c(11 downto 3);

    p_mrc : process(clk)
    begin
        if rising_edge(clk) then
            if gl_we = '1' then
                r_us(to_integer(g_a)) <= gl_q;
            end if;
            s_usq <= r_us(to_integer(s_wa));
            if t_we = '1' then
                r_fd(to_integer(t_ad)) <= '0' & t_vs & std_logic_vector(t_fd);
            end if;
            s_fdq <= r_fd(to_integer(s_wa));
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- The tracer goes along one beam, from its start to the first thing that differs from what it came through; 32 clocks a step (t_c), a step is 8 units
    -- down (or up). 0 .. 18: the picture there, straight between four cells: light, Cb, Cr in the ring t_v; 20 .. 28: how far it is from the reference in
    -- the ring t_r: the largest of the three differences and a quarter of the others; 29 .. 31: the reference follows by 1/64. When the difference is too
    -- large it goes back one step and on in steps of 2 units. y in 2 units, x (16 units less than the beam's, so that cells begin at multiples of 32) 14.7.
    ---------------------------------------------------------------------------
    p_trc : process(clk)
        variable v_r, v_c : unsigned(5 downto 0);
        variable v_f, v_p : unsigned(4 downto 0);
        variable v_d  : signed(10 downto 0);
        variable v_a  : unsigned(9 downto 0);
        variable v_q  : signed(12 downto 0);
        variable v_n  : signed(8 downto 0);
        variable v_o  : signed(12 downto 0);
        variable v_st : unsigned(9 downto 0);
        variable v_fi, v_ng, v_ot : std_logic;
    begin
        if rising_edge(clk) then
            -- the four cells: rows above and below, columns left and right
            v_r := t_y(9 downto 4);
            if t_y(3) = '0' and t_c(3) = '0' then
                v_r := v_r - 1;
            elsif t_y(3) = '1' and t_c(3) = '1' then
                v_r := v_r + 1;
            end if;
            if v_r = 63 then
                v_r := (others => '0');
            elsif v_r = 34 then
                v_r := to_unsigned(33, 6);
            end if;
            v_c := t_x(17 downto 12) + ("00000" & t_c(2));
            if v_c = 63 then
                v_c := (others => '0');
            elsif v_c = 60 or (v_c = 45 and s_sd = '1') then
                v_c := s_lc;
            end if;
            t_ca <= f_la(v_r, v_c);
            -- their weights, 16 in all
            v_f := '0' & (not t_y(3)) & t_y(2 downto 0);
            if t_c1(1) = '0' then
                v_f := to_unsigned(16, 5) - v_f;
            end if;
            v_p := unsigned(f_mul(f_s(v_f), t_x(11 downto 9))(7 downto 3));
            if t_c1(0) = '0' then
                v_p := v_f - v_p;
            end if;
            t_w  <= v_p;
            t_c1 <= std_logic_vector(t_c0);
            t_c0 <= t_c(3 downto 2);
            case to_integer(t_c(1 downto 0)) is
                when 2      => t_d <= unsigned(s_ceq(15 downto 10));
                when 3      => t_d <= unsigned(s_ceq(9 downto 5)) & '0';
                when others => t_d <= unsigned(s_ceq(4 downto 0)) & '0';
            end case;
            t_p <= unsigned(f_mul(f_s(t_d), t_w)(9 downto 0));

            -- the ring of the three sums
            if (t_c(1 downto 0) /= 3 and t_c(4 downto 3) /= 3) or (t_c(4 downto 2) = 7 and t_c(1 downto 0) /= 0) then
                if t_c(4) = '1' and t_c(2) = '1' then
                    t_v0 <= t_v2;
                elsif t_c(4 downto 2) = 0 then
                    t_v0 <= (others => '0');
                else
                    t_v0 <= t_v2 + t_p;
                end if;
                t_v1 <= t_v0;
                t_v2 <= t_v1;
            end if;
            -- the difference; the reference's ring
            v_d := f_s(t_v2) - f_s(t_r2(12 downto 3));
            t_df <= v_d;
            if t_c(4) = '1' and t_c(2) = '1' and ((t_c(3) = '0' and t_c(1 downto 0) /= 3) or (t_c(3) = '1' and t_c(1 downto 0) /= 0)) then
                if t_c(3) = '1' and t_in = '0' then
                    t_r0 <= t_v2 & "100";
                elsif t_c(3) = '1' and t_up = '1' then
                    t_r0 <= t_r2 + unsigned(resize(v_d(10 downto 3), 13));
                else
                    t_r0 <= t_r2;
                end if;
                t_r1 <= t_r0;
                t_r2 <= t_r1;
            end if;
            -- its size x gain; the largest and the sum, then the sum + three times the largest
            v_a := unsigned(t_df(9 downto 0)) xor (9 downto 0 => t_df(10));
            t_g <= '0' & t_gc;                                            -- (light's gain in the clocks 1, 5, 9 ..)
            if t_c(1 downto 0) = 0 then
                t_g <= t_gy;
            end if;
            v_o := f_mul(f_s(v_a(9 downto 3)), t_g);
            t_pr <= unsigned(v_o(8 downto 2));
            if v_o(12 downto 9) /= 0 then
                t_pr <= (others => '1');
            end if;
            case to_integer(t_c) is
                when 21           => t_m <= (others => '0'); t_s <= (others => '0');
                when 22 | 23 | 24 => t_s <= t_s + t_pr;
                                     if t_pr > t_m then t_m <= t_pr; end if;
                when 25 | 26 | 27 => t_s <= t_s + t_m;
                when others       => null;
            end case;
            v_n := f_s(t_y(9 downto 2)) - f_s(t_h);
            t_nr <= '0';
            if v_n(8 downto 2) = "0000000" or v_n(8 downto 2) = "1111111" then
                t_nr <= '1';
            end if;
            t_t2 <= ('0' & t_th) + ("0000" & (not t_nr) & '0' & (not t_nr) & "00");
            t_is <= '0';
            v_ot := t_x(17) and ((not s_sd and t_x(16) and t_x(15) and t_x(14)) or (s_sd and (t_x(16) or (t_x(15) and t_x(14) and (t_x(13) or t_x(12))))));      -- (beyond 59; 44)
            if t_x(20 downto 12) = "111111111" or (t_x(20 downto 18) = 0 and v_ot = '0') then
                t_is <= '1';
            end if;
            if t_c = 28 then
                t_ht <= '0';
                if t_s > t_t2 and t_is = '1' and t_in = '1' then
                    t_ht <= '1';
                end if;
                t_up <= '0';
                if t_s <= t_t2 and t_is = '1' and t_fn = '0' then
                    t_up <= '1';
                end if;
            end if;

            -- where to next: x and y move at 30 (a whole step on, or back) and 31 (a quarter on)
            v_fi := t_c(0);
            v_ng := t_dn xor (t_ht and not v_fi);
            if v_fi = '1' then
                v_o := resize(t_sl(15 downto 5), 13);
            else
                v_o := t_sl(15 downto 3);
            end if;
            v_o := v_o xor (12 downto 0 => v_ng);
            if t_on = '1' and t_c(4 downto 1) = 15 and ((v_fi = '0' and t_fn = '0') or (v_fi = '1' and (t_fn or t_ht) = '1')) then
                t_x <= t_x + unsigned(resize(v_o, 21));
                v_st := (others => v_ng);
                v_st(2) := v_ng or not v_fi;
                v_st(1) := v_ng and v_fi;
                v_st(0) := v_fi;
                t_y <= t_y + v_st;
            end if;
            t_we <= '0';
            if t_go = '1' then
                t_x  <= w_x(24 downto 4);
                t_sl <= signed(w_sl(19 downto 4));
                t_h  <= unsigned(s_fdq(11 downto 4));
                t_ad <= unsigned(j_f) & w_ne;
                t_dn <= j_f(1) and j_f(0);
                t_y  <= to_unsigned(2, 10);
                if j_f = "11" then
                    t_y <= to_unsigned(538, 10);
                end if;
                t_on <= '1';
                t_c  <= (others => '0');
                t_in <= '0';
                t_fn <= '0';
                t_ct <= "00";
                t_ht <= '0';
            elsif t_on = '1' then
                t_c <= t_c + 1;
                if t_c = 1 and t_fn = '0' and (t_vs = "000" or (t_dn = '0' and t_y(9 downto 2) = 137) or (t_dn = '1' and t_y(9 downto 2) = 0)) then     -- it has met nothing
                    t_on <= '0';
                    t_wr <= '1';
                end if;
                if t_c = 29 and t_fn = '1' and (t_ht = '1' or t_ct = 3) then
                    t_on <= '0';
                    t_wr <= '1';
                end if;
                if t_c = 31 then
                    t_in <= t_in or t_is;
                    t_fn <= t_fn or t_ht;
                    if t_fn = '1' then
                        t_ct <= t_ct + 1;
                    end if;
                end if;
            elsif t_wr = '1' and w_ru = '0' and gl_on = '0' then
                t_we <= '1';
                t_wr <= '0';
            end if;
        end if;
    end process;
    t_fd <= t_y & "00";
    ---------------------------------------------------------------------------
    -- Light of one place: what every beam gives (air in its first clock, scene in its second) goes to the two columns it stands between, one in each bank
    -- (even / odd columns); 128 = 1. With a column's amount goes the colour place of the last beam that fell into it. Place: comb & scene & column.
    ---------------------------------------------------------------------------
    p_dep : process(clk)
        variable v_l, v_m : unsigned(7 downto 0);
        variable v_p : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            if v6_a < v6_b then d7_l <= v6_a; else d7_l <= v6_b; end if;
            d7_v <= v6_v;
            v_l  := ('0' & d7_l) + f_vis(d7_v);
            d8_l <= v_l(5 downto 0);
            d8_z <= v_l(7) or v_l(6);
            v_m  := '1' & (not d8_l(2 downto 0)) & "1000";                -- 2 ** (- l / 8)
            v_m  := shift_right(v_m, to_integer(d8_l(5 downto 3)));
            if d8_z = '1' then
                v_m := (others => '0');
            end if;
            d9_m  <= v_m;
            v_p   := f_mul(f_s(d9_m), d_f);
            d10_r <= unsigned(v_p(10 downto 3));
            d10_m <= d9_m;
            if d_c1(0) = '0' then                                         -- (an even column on the left)
                da_o <= d10_r;
                da_e <= d10_m - d10_r;
            else
                da_e <= d10_r;
                da_o <= d10_m - d10_r;
            end if;

            -- the columns: x is 16 units less than the beam's
            if w_ph = '1' then
                d_c <= w_x(21 downto 16);
                d_f <= w_x(15 downto 13);
                d_k(0) <= '0';
                if (w_x(24 downto 22) = "000" and w_x(21 downto 17) /= "11111") or w_x(24 downto 17) = "11111111" then
                    d_k(0) <= '1';
                end if;
            end if;
            d_c1 <= d_c;
            d_k(2 downto 1) <= d_k(1 downto 0);
            s_lwe <= s_lre;
            s_lwo <= s_lro;
        end if;
    end process;

    -- the two banks: read, and a clock later written with more in it (or cleared, when the row is worked out)
    v_ce <= d_c1(5 downto 1) + ("0000" & d_c1(0));
    s_lre <= l_z(2 downto 1) & l_z(3) & l_c(5 downto 1) when l_on = '1' else unsigned(j_c) & (not w_ph) & v_ce;
    s_lro <= l_z(2 downto 1) & l_z(3) & l_c(5 downto 1) when l_on = '1' else unsigned(j_c) & (not w_ph) & d_c1(5 downto 1);
    l_dv  <= '1' when w_ru = '1' and j_t = "01" and w_i(7) = '0' and w_i(6 downto 1) /= 0 and d_k(2) = '1' else '0';
    l_ce  <= l_on and l_ch(1) and l_z(0) and not l_c(0);
    l_co  <= l_on and l_ch(1) and l_z(0) and l_c(0);

    p_sm0 : process(clk)
        variable v_s : unsigned(9 downto 0);
        variable v_t : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            v_t := ('0' & unsigned(s_l0q(9 downto 0))) + da_e;
            v_s := v_t(9 downto 0) or (9 downto 0 => v_t(10));
            if l_on = '1' then v_s := (others => '0'); end if;
            if l_dv = '1' or l_ce = '1' then
                r_s0(to_integer(s_lwe)) <= std_logic_vector(w_u(12 downto 7)) & std_logic_vector(v_s);
            end if;
            s_l0q <= r_s0(to_integer(s_lre));
        end if;
    end process;
    p_sm1 : process(clk)
        variable v_s : unsigned(9 downto 0);
        variable v_t : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            v_t := ('0' & unsigned(s_l1q(9 downto 0))) + da_o;
            v_s := v_t(9 downto 0) or (9 downto 0 => v_t(10));
            if l_on = '1' then v_s := (others => '0'); end if;
            if l_dv = '1' or l_co = '1' then
                r_s1(to_integer(s_lwo)) <= std_logic_vector(w_u(12 downto 7)) & std_logic_vector(v_s);
            end if;
            s_l1q <= r_s1(to_integer(s_lro));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- A row of light is worked out once its places are done: red, green, blue one after the other; for each every column in 16 clocks: the air's amounts of
    -- the three combs x their colours, then the scene's and the light everything has. Then 1 3 3 1 across, so what comes out stands on the cells' borders:
    -- border n at place n + 2 of the ring of four rows.
    ---------------------------------------------------------------------------
    l_q <= s_l1q when l_c(0) = '1' else s_l0q;

    p_lfn : process(clk)
        variable v_a : unsigned(9 downto 0);
        variable v_s : unsigned(9 downto 0);
        variable v_p : std_logic_vector(1 downto 0);
        variable v_pp : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            l_z(0) <= not l_z(0);
            l_we   <= "000";
            if l_on = '0' then
                l_z(3 downto 1) <= "000";
                l_c  <= to_unsigned(62, 6);                               -- (column -2; 1080 lines end at place 62 too)
                l_ch <= "00";
                l_pt <= '0';
                if l_go = '1' and l_z(0) = '1' and (j_t(0) = '0' or w_ru = '0') and (w_ld or j_rq) = '0' then      -- (its last job is done)
                    l_go <= '0';
                    l_on <= '1';
                    l_rw <= l_rw + 1;
                end if;
            else
                l_z <= l_z + 1;
                if l_z = 15 then
                    l_c <= l_c + 1;
                    l_pt <= l_pt or not l_c(5);
                    if (l_pt and l_c(5) and l_c(3) and l_c(2) and l_c(1) and ((l_c(4) and not s_sd) or (l_c(0) and s_sd))) = '1' then      -- (62; 47 at 4 : 3)
                        l_pt <= '0';
                        l_c  <= to_unsigned(62, 6);
                        l_ch <= l_ch + 1;
                        if l_ch(1) = '1' then
                            l_on <= '0';
                        end if;
                    end if;
                end if;
                if l_z = 6 then
                    l_we(to_integer(l_ch)) <= '1';
                end if;
            end if;

            if x_fin = '1' then
                l_go <= '1';
                l_x2 <= c_a(8);                                           -- (fans on 4 : 3 have one place a row, not two: twice the amounts)
            end if;
            if s_fld = '1' then
                l_go <= '0';
                l_on <= '0';
                l_rw <= "11";
            end if;

            -- a product every two clocks: amount (128 = 1, large ones pressed together), colour
            if l_z(0) = '1' then
                v_a := unsigned(l_q(9 downto 0));
                v_p := (v_a(9) or v_a(8)) & (v_a(9) or (not v_a(8) and (v_a(7) or not l_x2)));
                case v_p is                                               -- (twice as much: one place further down)
                    when "11"   => l_am(5 downto 0) <= v_a(8 downto 3);
                    when "10"   => l_am(5 downto 0) <= v_a(7 downto 2);
                    when "01"   => l_am(5 downto 0) <= v_a(6 downto 1);
                    when others => l_am(5 downto 0) <= v_a(5 downto 0);
                end case;
                l_am(7) <= v_a(9) or v_a(8) or (l_x2 and v_a(7));
                l_am(6) <= v_a(9) or (l_x2 and v_a(8)) or (not v_a(8) and ((v_a(7) and not l_x2) or (l_x2 and v_a(6) and not v_a(7))));
                l_k3 <= '0';
                if l_z(2 downto 1) = 3 then
                    l_k3 <= '1';
                    l_am <= (others => '0');
                    if l_z(3) = '1' then
                        l_am <= s_dm;
                    end if;
                end if;
            else
                case to_integer(l_ch) is
                    when 0      => l_cl <= unsigned(s_coq(15 downto 11));
                    when 1      => l_cl <= unsigned(s_coq(10 downto 6));
                    when others => l_cl <= unsigned(s_coq(4 downto 0));
                end case;
                if l_k3 = '1' then                                        -- (the dark's own colour: .84 .92 1.07)
                    l_cl <= "11" & l_ch(1) & (l_ch(1) or l_ch(0)) & (l_ch(1) or l_ch(0));
                end if;
            end if;
            l_pa <= unsigned(f_mul(f_s(l_am), l_cl(1 downto 0))(9 downto 0));
            l_pb <= unsigned(f_mul(f_s(l_am), l_cl(4 downto 2))(10 downto 0));
            v_pp := ("000" & l_pa) + (l_pb & "00");
            if l_z(1 downto 0) = 3 and l_z(2) = '0' then
                l_ac <= (others => '0');
            elsif l_z(0) = '0' then
                l_ac <= l_ac + v_pp;
            end if;
            -- the smoothing: three times the mean of a number and the one before
            v_s := ('0' & l_cu) + l_ri(5);
            if l_z(2 downto 0) = 3 then
                l_cu <= l_ac(12 downto 4);
                if l_ac(14 downto 13) /= "00" then
                    l_cu <= (others => '1');
                end if;
            elsif l_z(2) = '1' and l_z(1 downto 0) /= 3 then
                l_cu <= v_s(9 downto 1);
                l_ri <= l_cu & l_ri(0 to 4);
            end if;
            if l_z = 15 then
                l_ah <= l_cu(8 downto 1);
            end if;
        end if;
    end process;

    p_rma : process(clk)
    begin
        if rising_edge(clk) then
            if l_we(0) = '1' then
                r_m0(to_integer(l_rw & l_c)) <= std_logic_vector(l_ah) & std_logic_vector(l_cu(8 downto 1));
            end if;
            if l_we(1) = '1' then
                r_m1(to_integer(l_rw & l_c)) <= std_logic_vector(l_ah) & std_logic_vector(l_cu(8 downto 1));
            end if;
            if l_we(2) = '1' then
                r_m2(to_integer(l_rw & l_c)) <= std_logic_vector(l_ah) & std_logic_vector(l_cu(8 downto 1));
            end if;
            s_mq0 <= r_m0(to_integer(s_ma));
            s_mq1 <= r_m1(to_integer(s_ma));
            s_mq2 <= r_m2(to_integer(s_ma));
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- Reading the two maps: six numbers (the air's red, green, blue, the scene's red, green, blue) that run in a straight line from border to border of the
    -- cells, down in a straight line between the middles of two rows. One border's six numbers are worked out one after the other, two clocks each, and
    -- each sum gets its new slope as soon as that is known: (next number - where the sum stands) / the pixels of a cell, a little less, so that it never
    -- goes past the number. Between two lines the unit runs one cell in front of the picture and waits there.
    ---------------------------------------------------------------------------
    m_go <= p_av(C_P - 4) and not p_av(C_P - 3);
    m_11 <= m_en and not m_wt and m_n(1) when m_q = 11 else '0';          -- (m_n is 1 .. 3 while it runs ahead)
    m_nc <= m_11 and not m_n(0);                                          -- (the combs' step ahead, a cell earlier)
    m_nd <= m_11 and m_n(0);
    s_ma <= (m_r0 + ("0" & (m_q(0) and m_rb))) & m_n(5 downto 1) & (m_n(0) or not m_wt);       -- (the outermost cells stay at their inner border's number:
                                                                                             -- there are no beams outside the picture)

    p_map : process(clk)
        variable v_p  : unsigned(6 downto 0);
        variable v_y  : unsigned(13 downto 0);
        variable v_v  : unsigned(8 downto 0);
        variable v_d, v_o : signed(9 downto 0);
        variable v_c  : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            -- the row above the line and the way to the next one; row -1 and row 34 are not there
            v_y  := k_d - 128;
            m_r0 <= v_y(9 downto 8);
            m_fy <= v_y(7 downto 3);
            m_rb <= '1';
            if v_y(13 downto 8) = 63 then
                m_r0 <= "00"; m_rb <= '0';
            elsif v_y(13 downto 8) = 33 then
                m_rb <= '0';
            end if;

            if s_pre = '1' then
                m_en <= '1';
                m_wt <= '0';
            elsif m_go = '1' then
                m_en <= '1';
                m_wt <= '1';
            elsif m_nd = '1' then
                m_en <= '0';
            end if;

            if m_en = '1' then
                v_p := ('0' & m_p) + s_vstep;
                m_p <= v_p(5 downto 0);
                m_q <= m_q + 1;
                m_sr <= m_sr(15 downto 0) & v_p(6);
                if v_p(6) = '1' then
                    if (m_n(5) and m_n(3) and m_n(2) and ((not s_sd and m_n(4) and m_n(0)) or (s_sd and m_n(1)))) = '0' then      -- (61; 46 at 4 : 3)
                        m_n <= m_n + 1;
                    end if;
                    m_q <= (others => '0');
                    m_j <= "000";
                elsif m_q(0) = '0' and m_j /= 7 then
                    m_j <= m_j + 1;
                end if;
                -- a number of the upper row, a number of the lower one
                case to_integer(m_j) is
                    when 1      => m_m <= unsigned(s_mq0(15 downto 8));
                    when 2      => m_m <= unsigned(s_mq1(15 downto 8));
                    when 3      => m_m <= unsigned(s_mq2(15 downto 8));
                    when 4      => m_m <= unsigned(s_mq0(7 downto 0));
                    when 5      => m_m <= unsigned(s_mq1(7 downto 0));
                    when others => m_m <= unsigned(s_mq2(7 downto 0));
                end case;
                m_w <= m_fy xor (4 downto 0 => v_p(6) or m_q(0));           -- (the next clock's m_q(0) = 0: the upper row)
                m_pr <= unsigned(f_mul(f_s(m_m), m_w)(12 downto 0));
                m_p1 <= m_pr(12 downto 5) & "10000";                        -- (so that no number is 0)
                m_t  <= shift_right(m_pr + m_p1, 4)(8 downto 0);
                -- less where the sum stands
                case to_integer(m_q(3 downto 1)) is
                    when 0 | 2  => v_v := m_v(0)(12 downto 4);
                    when 1 | 3  => v_v := m_v(1)(12 downto 4);
                    when 4      => v_v := m_v(2)(12 downto 4);
                    when 5      => v_v := m_v(3)(12 downto 4);
                    when 6      => v_v := m_v(4)(12 downto 4);
                    when others => v_v := m_v(5)(12 downto 4);
                end case;
                m_df <= f_s(m_t) - f_s(v_v);
                v_d := shift_right(m_df, 1);
                v_o := shift_right(m_df, 2);
                if s_vc(1) = '1' then
                    v_o := shift_right(m_df, 1);
                elsif s_vc(0) = '0' then
                    v_o := (others => '0');
                end if;
                v_c := (v_d & '1') + (v_o & m_df(9));                       -- (towards zero: no sum runs below 0)
                v_d := v_c(10 downto 1);
                for i in 0 to 5 loop
                    if m_sr(2 * i + 6) = '1' then
                        m_s(i) <= v_d;
                    end if;
                    if (m_sr(2 * i + 5) or m_sr(2 * i + 6)) = '0' then     -- (it stands still while its slope is worked out)
                        m_v(i) <= m_v(i) + unsigned(resize(m_s(i), 13));
                    end if;
                end loop;
            end if;
            if s_pre = '1' then                                           -- (it may still be running: every sum stands until it has its new slope)
                m_n  <= to_unsigned(1, 6);
                m_p  <= "111110";
                m_sr <= (others => '1');
            end if;
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- The three combs at the pixel. c_r = how far the right border of the interval the pixel is in lies ahead (1/8 unit, less half a pixel); below 0 the next
    -- interval's width is added. A word tells width and rounding of the interval two further on (c_f0, c_f1: by even and odd places). Before a line three
    -- headers are read (q_l): where the comb starts, 4 S and S less a pixel; the first is taken in like an interval. The combs start 16 units in front of
    -- the picture. A is read with every clock; B and C in turns, an interval ahead (m_nc, before the line: on to the second one), so that the new word is
    -- there when the interval changes; their words speak of the interval after their own.
    ---------------------------------------------------------------------------
    with s_vstep(1 downto 0) select c_st <=                                -- (16, 11, 8 pixels)
        to_unsigned(C_C - 20, 5) when "10", to_unsigned(C_C - 15, 5) when "11", to_unsigned(C_C - 12, 5) when others;

    p_ldr : process(clk)
    begin
        if rising_edge(clk) then
            if s_pre = '1' then
                q_l   <= (others => '0');
                c_run <= '0';
            else
                if q_l /= 7 then
                    q_l <= q_l + 1;
                end if;
                if s3_av = '1' and s_x(4 downto 0) = c_st then
                    c_run <= '1';
                end if;
            end if;
            q_bc <= not (q_bc or s_lm);                                   -- (two lamps: there is no comb C, B is read with every clock too)
            l_x <= c_x(1)(2) and not s_lm;                                -- (then its words are in time)
            q_v  <= "000";                                                -- whose word arrives
            if s_pre = '0' then
                if q_l = 2 or q_l >= 5 then q_v(0) <= '1'; end if;
                if q_l >= 6 and q_bc = '0' then q_v(1) <= '1'; end if;
                if q_l >= 6 and q_bc = '1' then q_v(2) <= '1'; end if;
            end if;
            if q_l = 1 or q_l = 4 then c_d4(0) <= unsigned(s_waq(22) & s_waq(12 downto 0)); end if;
            if q_l = 5 then c_d1(0) <= unsigned(s_waq(12 downto 0)); end if;
            if q_l = 1 or q_l = 2 or q_l = 5 then c_d4(1) <= unsigned(s_wbq(22) & s_wbq(12 downto 0)); end if;
            if q_l = 6 then c_d1(1) <= unsigned(s_wbq(12 downto 0)); end if;
            -- (the words change two pixels before the beads need the new ones)
            for j in 0 to 2 loop
                if c_x(j)(2) = '1' or c_run = '0' then
                    c_bd(j) <= unsigned(c_wd(j)(15 downto 11));
                end if;
            end loop;
        end if;
    end process;
    c_ld <= "011" when q_l = 1 else "100" when q_l = 2 else "000";
    c_go <= "011" when q_l = 2 else "100" when q_l = 3 else (others => c_run);

    s_raa(7) <= s_bk;
    s_raa(6 downto 0) <= "1111101" when q_l = 0 else "1111110" when q_l = 3 else "1111111" when q_l = 4 else b_a(0);
    q_sb <= '1' when q_l = 2 or (q_l >= 6 and q_bc = '0') else '0';
    s_rab(7) <= s_bk;
    s_rab(6) <= '1' when q_l = 1 else s_lm when q_l = 0 or q_l = 4 or q_l = 5 else b_a(1)(6) and s_lm when q_sb = '1' else '1';
    s_rab(5 downto 0) <= "111101" when q_l(2 downto 1) = "00" else "111110" when q_l = 4 else "111111" when q_l = 5 else b_a(1)(5 downto 0) when q_sb = '1' else b_a(2)(5 downto 0);

    p_rwd : process(clk)
    begin
        if rising_edge(clk) then
            if w_we = '1' and j_c = "00" then
                r_wa(to_integer(j_k & w_wa)) <= w_wq;
            end if;
            s_waq <= r_wa(to_integer(s_raa));
            if w_we = '1' and j_c /= "00" then
                r_wb(to_integer(j_k & w_wb & w_wa(5 downto 0))) <= w_wq;
            end if;
            s_wbq <= r_wb(to_integer(s_rab));
            if q_v(1) = '1' and c_x(1)(1 downto 0) /= "00" then c_w1 <= s_wbq(31 downto 3); end if;
            if q_v(2) = '1' and c_x(2)(1 downto 0) /= "00" then c_w2 <= s_wbq(31 downto 3); end if;
        end if;
    end process;
    w_wb    <= w_wa(6) when s_lm = '1' else j_c(1);
    c_wd(0) <= s_waq(31 downto 3);
    c_wd(1) <= c_w1;
    c_wd(2) <= c_w2;

    g_cmb : for j in 0 to 2 generate
        c_nf(j) <= c_f1(j) when b_a(j)(0) = '0' else c_f0(j);

        p_cmb : process(clk)
            variable v_o : signed(14 downto 0);
            variable v_c : signed(15 downto 0);
            variable v_d : unsigned(12 downto 0);
            variable v_q : std_logic_vector(31 downto 0);
        begin
            if rising_edge(clk) then
                if j = 0 then v_q := s_waq; else v_q := s_wbq; end if;
                q_p(j) <= b_a(j)(0);
                -- a pixel on, or a pixel and an interval
                if c_r(j)(14) = '1' then
                    if c_nf(j)(1) = '1' then v_o := f_s(c_d4((j + 1) / 2)); else v_o := resize(f_s(c_d1((j + 1) / 2)), 15); end if;
                else
                    v_o := "11111111111" & (s_vstep(1) and not s_vstep(0)) & s_vstep(0) & "00";
                end if;
                v_c := (c_r(j) & '1') + (v_o & (c_nf(j)(0) and c_r(j)(14)));
                if s_pre = '1' then
                    c_r(j) <= (others => '1');
                elsif c_go(j) = '1' then
                    c_r(j) <= v_c(15 downto 1);
                end if;
                if s_pre = '1' then
                    c_f0(j) <= "011";
                    c_f1(j) <= "011";
                elsif q_v(j) = '1' then
                    if q_p(j) = '0' then c_f0(j) <= v_q(2 downto 0); else c_f1(j) <= v_q(2 downto 0); end if;
                end if;
                c_x(j) <= c_x(j)(5 downto 0) & ((c_go(j) and c_r(j)(14)) or (m_nc and l_bc(j)));
                if c_ld(j) = '1' then
                    b_a(j) <= unsigned(v_q(19 downto 13));
                    c_wi(j) <= v_q(20);
                    c_of(j) <= v_q(21) or not l_cb(j);
                else
                    if (l_bc(j) = '0' and c_go(j) = '1' and c_r(j)(14) = '1') or (l_bc(j) = '1' and c_x(j)(0) = '1') then
                        b_a(j) <= b_a(j) + 1;
                    end if;
                    if c_run = '1' and c_r(j)(14) = '1' then
                        c_wi(j) <= c_nf(j)(1);
                        c_of(j) <= c_of(j) or c_nf(j)(2);
                    end if;
                end if;
                -- (C_C + 1) from the beam to the pixel, 1/8 unit
                if c_wi(j) = '1' then v_d := c_d4((j + 1) / 2)(12 downto 0); else v_d := c_d1((j + 1) / 2); end if;
                c_dx(j) <= c_r(j)(12 downto 0) - f_s(v_d(12 downto 1));
                c_fr(j) <= not c_r(j)(14) and (c_r(j)(13) or c_r(j)(12));
                -- brightness, narrowing and colour are used later than the rest: they wait here (from the third clock after their use on; where beams may stand
                -- four pixels apart, from the first one on, or the next word would be there already)
                if ((j = 0 and s_lm = '0') and c_x(j)(6) = '1') or ((j > 0 or s_lm = '1') and c_x(j)(4) = '1') or c_run = '0' then
                    c_lt(j) <= c_wd(j)(28 downto 23) & c_wd(j)(10 downto 9) & c_wd(j)(4 downto 0);
                end if;
            end if;
        end process;
    end generate;
    ---------------------------------------------------------------------------
    -- The light of the lines and beads, as 1/8 octaves below 4 (a sum of logs is a product): a line falls with the square of the distance, a bead with the
    -- square across + the square down (that half is in the word). Of the three combs the nearest line and the brightest bead count. p = coloured light,
    -- w = white light, 1/32 octaves of exposure.
    ---------------------------------------------------------------------------
    p_lin : process(clk)
        variable v_s, v_f, v_b : std_logic;
        variable v_x  : std_logic;
        variable v_o  : signed(8 downto 0);
        variable v_6  : unsigned(5 downto 0);
        variable v_7  : unsigned(6 downto 0);
        variable v_n  : std_logic;
        variable v_t  : unsigned(3 downto 0);
        variable v_e  : std_logic_vector(1 downto 0);
    begin
        if rising_edge(clk) then
            for j in 0 to 2 loop
                -- C_C + 2: distance to the line's middle (1/8 unit; half of it for a leaning line), to the bead's (1/2 unit)
                v_s := c_dx(j)(12);
                v_f := c_fr(j) or ((c_dx(j)(7) xor v_s) and not c_wd(j)(10));
                if c_dx(j)(11 downto 8) /= (11 downto 8 => v_s) then
                    v_f := '1';
                end if;
                p2_a(j) <= unsigned(c_dx(j)(6 downto 0)) xor (6 downto 0 => v_s);
                if c_wd(j)(10) = '1' then
                    p2_a(j) <= unsigned(c_dx(j)(7 downto 1)) xor (6 downto 0 => v_s);
                end if;
                if v_f = '1' then
                    p2_a(j) <= (others => '1');
                end if;
                p2_b(j) <= signed(c_dx(j)(10 downto 2)) + resize(signed(c_wd(j)(22 downto 16)), 9);
                p2_f(j) <= c_fr(j);
                if c_dx(j)(11 downto 10) /= (11 downto 10 => v_s) then
                    p2_f(j) <= '1';
                end if;
                -- + 3: a plucked string is two lines
                p3_e(j) <= f_s(p2_a(j)) - signed(std_logic_vector'("00" & c_wd(j)(8 downto 5) & "00"));
                v_o := p2_b(j);
                p3_n(j) <= unsigned(v_o(4 downto 0)) xor (4 downto 0 => v_o(8));
                if v_o(7 downto 5) /= (7 downto 5 => v_o(8)) or p2_f(j) = '1' then
                    p3_n(j) <= (others => '1');
                end if;
                -- + 4: between them there is light too
                v_s := p3_e(j)(7);
                v_b := v_s and not (p3_e(j)(6) and p3_e(j)(5) and p3_e(j)(4));
                p4_e(j) <= unsigned(p3_e(j)(6 downto 0)) xor (6 downto 0 => v_s);
                if v_b = '1' then
                    p4_e(j) <= to_unsigned(14, 7);
                    if c_wd(j)(9) = '1' then p4_e(j) <= to_unsigned(20, 7); end if;
                end if;
                p4_l(j) <= ('0' & f_sqb(p3_n(j))) + ('0' & c_bd(j) & '0');
                -- (an interval's last pixel already has the next word; a string darker than 1/11 does not stand in front of others)
                p4_k(j) <= c_of(j);
                if (c_x(j)(1) = '1' and (j = 2 or (j = 1 and s_lm = '0'))) or c_wd(j)(4 downto 2) = "111" then
                    p4_k(j) <= '1';
                end if;
                if p4_k(j) = '1' then
                    p4_e(j) <= (others => '1');
                end if;
                v_x := c_x(j)(3);
                if j = 1 then v_x := l_x; end if;
                -- (combs B and C may get their word a pixel late: an interval's first pixel keeps the bead's light of the one before)
                if (l_bc(j) and v_x) = '1' then
                    p4_l(j) <= p4_l(j);
                end if;
                if c_of(j) = '1' then
                    p4_l(j) <= (others => '1');
                end if;
            end loop;

            -- + 5, + 6: the least of three
            p5_es <= '0';
            p5_e  <= p4_e(0);
            p5_nr <= '0';
            if p4_e(0)(6 downto 3) = "0000" then                          -- (the middle of a line of comb A is in front of the others)
                p5_nr <= '1';
            elsif p4_e(1) < p4_e(0) then
                p5_es <= '1';
                p5_e  <= p4_e(1);
            end if;
            p5_ls <= '0';
            p5_l  <= p4_l(0);
            if p4_l(1) < p4_l(0) then
                p5_ls <= '1';
                p5_l  <= p4_l(1);
            end if;
            p5_ec <= p4_e(2);
            p5_lc <= p4_l(2);
            p6_es <= '0' & p5_es;
            p6_e  <= p5_e;
            if p5_ec < p5_e and p5_nr = '0' then
                p6_es <= "10";
                p6_e  <= p5_ec;
            end if;
            p6_ls <= '0' & p5_ls;
            p6_l  <= p5_l;
            if p5_lc < p5_l then
                p6_ls <= "10";
                p6_l  <= p5_lc;
            end if;

            -- + 7: the square, for some lines half of it
            v_n := c_lt(f_i(p6_es))(5);
            v_7 := p6_e;
            v_6 := f_sqe(v_7(4 downto 0));
            if v_n = '1' then
                v_6 := '0' & v_6(5 downto 1);
                if v_7(5) = '1' then                                      -- (half a square, straight on from 32 to 62)
                    v_6 := ('1' & v_7(3 downto 0) & '0') or (5 downto 0 => v_7(4));
                end if;
            elsif v_7(5) = '1' then
                v_6 := (others => '1');
            end if;
            p7_g  <= v_6 or (5 downto 0 => v_7(6));
            p7_es <= p6_es;  p7_ls <= p6_ls;  p7_l <= p6_l;
            -- + 8: x the line's brightness
            p9_g  <= ('0' & p7_g) + unsigned(c_lt(f_i(p7_es))(4 downto 0));
            p9_es <= p7_es;  p9_ls <= p7_ls;  p9_l <= p7_l;
            -- + 9, + 10: line or bead, coloured and white; the colour's place
            p10_c <= p9_l;
            v_e   := p9_ls;
            if p9_g < p9_l then
                p10_c <= p9_g;
                v_e   := p9_es;
            end if;
            p10_s <= v_e;
            p10_w <= p9_g + 20;
            p10_l <= p9_l;
            p11_c <= p10_c;
            p11_w <= p10_l;
            if p10_w < p10_l then
                p11_w <= p10_w;
            end if;
            -- (the colour is read once for two pixels: where the first one is dark, 1/4 or less, it is the second one's)
            if p10_c(6 downto 5) = "00" then
                v_e := p10_s;
            end if;
            p11_u <= unsigned(c_lt(f_i(v_e))(12 downto 7));
            -- + 11, + 12: 2 ** (- n / 8)
            p12_c <= f_man(p11_c(2 downto 0), 231) and "11111110";
            p12_x <= p11_c(5 downto 3);
            p12_w <= f_man(p11_w(2 downto 0), 194);
            v_t   := p11_w(6 downto 3) - 1;
            p12_y <= v_t(2 downto 0);
            p13_c <= shift_right(p12_c, to_integer(p12_x));
            p13_w <= shift_right(p12_w, to_integer(p12_y));
            p12_z <= p11_c(6) & v_t(3);
            if p12_z(1) = '1' then p13_c <= (others => '0'); end if;
            if p12_z(0) = '1' then p13_w <= (others => '0'); end if;
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- The colours' table: the pixel's string on even clocks, the light unit's column on odd ones.
    ---------------------------------------------------------------------------
    v_cu  <= unsigned(l_q(15 downto 10)) when l_z(0) = '1' else p11_u;
    s_coa <= v_cu(5 downto 4) & "11" & v_cu(3 downto 0) when s_set(2) = '1' else unsigned(s_set(1 downto 0)) & v_cu;

    p_col : process(clk)
    begin
        if rising_edge(clk) then
            s_coq <= r_co(to_integer(s_coa));
            if l_z(0) = '1' then
                p13_u <= s_coq;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- A pixel: exposure in octaves (8 bits behind the point) = the scene's light (ring) x what falls on it (map) + the air (map) + the string's coloured
    -- light x its colour + its white light; then 1 - 2 ** (- exposure). Two channels: green, and red on even pixels, blue on odd ones.
    ---------------------------------------------------------------------------
    g_exp : for c in 0 to 1 generate
        p_exp : process(clk)
            variable v_4  : unsigned(3 downto 0);
            variable v_l  : unsigned(8 downto 0);
            variable v_i  : unsigned(9 downto 0);
            variable v_a  : unsigned(12 downto 0);
            variable v_f  : unsigned(7 downto 0);
        begin
            if rising_edge(clk) then
                -- the string: C_C + 14 (C_P - 1), + 15
                v_4 := unsigned(p13_u(10 downto 7));
                if c = 1 then
                    v_4 := unsigned(p13_u(4 downto 1));
                    if e_o = '0' then
                        v_4 := unsigned(p13_u(15 downto 12));
                    end if;
                end if;
                x1_p(c) <= unsigned(f_mul(f_s(p13_c), v_4)(11 downto 4));
                x2_l(c) <= ('0' & x1_p(c)) + ('0' & x1_w);
                -- the scene: C_P - 2, - 1; the air: C_P
                v_l := m_v(4)(12 downto 4);
                v_i := m_v(1)(12 downto 3);
                if c = 1 then
                    v_l := m_v(5)(12 downto 4);
                    v_i := m_v(2)(12 downto 3);
                    if e_o = '1' then
                        v_l := m_v(3)(12 downto 4);
                        v_i := m_v(0)(12 downto 3);
                    end if;
                end if;
                x1_a(c) <= '0' & unsigned(f_mul(f_s(v_l), l0_y(5 downto 3))(11 downto 2));
                x1_b(c) <= unsigned(f_mul(f_s(v_l), l0_y(9 downto 6))(12 downto 0));
                v_a     := ("0000" & x1_a(c)(9 downto 1)) + x1_b(c);
                x2_q(c) <= v_a(12 downto 3);
                x3_q(c) <= ('0' & x2_q(c)) + ('0' & v_i);
                -- C_P + 1
                x4_e(c) <= ("00" & x3_q(c)) + ('0' & x2_l(c) & "000");
                -- 2 ** (- the part behind the point), 511 = 1: C_P + 2
                v_f     := x4_e(c)(7 downto 0);
                x5_m(c) <= ('1' & not v_f) - ("0000" & f_bow(v_f(7 downto 4)));
                x5_n(c) <= x4_e(c)(12 downto 8);
                -- 1 - that / 2 ** the part before it: C_P + 3
                x6_c(c) <= not shift_right(x5_m(c), to_integer(x5_n(c)(1 downto 0)));
                if x5_n(c)(4 downto 2) /= "000" then
                    x6_c(c) <= "111110000";
                end if;
            end if;
        end process;
    end generate;

    ---------------------------------------------------------------------------
    -- Light and colour out of green, red, blue (the one that is not there: the pixel before's); Cr on even pixels, Cb on odd ones. A little of the camera's
    -- own colour, less where it is bright. Negative at the end. Light is done at C_E, colour at C_E + 2.
    ---------------------------------------------------------------------------
    p_mix : process(clk)
        variable v_r, v_b : unsigned(8 downto 0);
        variable v_y  : unsigned(12 downto 0);
        variable v_o  : signed(9 downto 0);
        variable v_w  : unsigned(3 downto 0);
        variable v_c  : signed(11 downto 0);
        variable v_ng : std_logic;
    begin
        if rising_edge(clk) then
            v_ng := s_sw(3);                                              -- S10
            e_o  <= not e_o or m_go;
            x1_w <= p13_w;
            x_dw <= (s_dm(6) or (s_dm(5) and s_dm(4))) & (not s_dm(6) and (s_dm(5) xor s_dm(4)));      -- (stands still for a whole field)
            -- light = (5 green + 2 red + blue) / 8 on blue pixels, (4 green + 3 red + blue) / 8 on red ones (the smoothing at the output makes one of the
            -- two, and either is the better one for its colour difference): C_P + 4, + 5
            v_r  := x7_c;
            v_b  := x6_c(0);
            if e_o = '1' then
                v_r := x6_c(1);
                v_b := x7_c;
            end if;
            x7_a <= ('0' & x6_c(0)) + ("00" & v_r(8 downto 1));
            x7_b <= ('0' & x6_c(1)) + ('0' & v_b);
            x7_c <= x6_c(1);
            v_y  := ('0' & x7_a & "00") + ("000" & x7_b);
            x8_y <= v_y(11 downto 3);
            x8_c <= x7_c;
            -- C_P + 6: the colour's distance from the light; + 7: Cb x 1, Cr x 1.25
            s_ey <= x8_y xor (8 downto 0 => v_ng);
            x9_m <= not x8_y(8 downto 6);
            x9_d <= f_s(x8_c) - f_s(x8_y);
            v_o  := shift_right(x9_d, 2) and (9 downto 0 => not e_o);
            x10_d <= resize(x9_d, 11) + resize(v_o, 11);
            -- the camera's colour x how much light there is x (1 - light): C_P + 6, + 7
            if s_set(2) = '1' then
                v_w := m_v(4)(12 downto 9);
            else
                v_w := "00" & x_dw;
            end if;
            y9_c  <= f_mul(h_c(8 downto 1), v_w)(11 downto 1);
            y10_c <= f_mul(y9_c, x9_m)(13 downto 3);
            -- C_P + 8
            v_c := resize(x10_d, 12) + resize(y10_c, 12);
            if v_c(11 downto 9) /= "000" and v_c(11 downto 9) /= "111" then
                v_c(9 downto 0) := v_c(11) & (8 downto 0 => not v_c(11));
            end if;
            s_oc0 <= v_c(9 downto 0) xor (9 downto 0 => v_ng);
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- The processor. Three clocks an instruction: address of the instruction, instruction = address of the number, number; it is used in the
    -- first clock of the next one, which waits while a multiplication (32 or 30) or a shift (2 a place) runs. Starts over at every field start.
    -- It stands still in its first clock while the walker reads a job's numbers in its memory (c_hold, then c_gr).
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
    c_ax(8 downto 5) <= unsigned(s_pmq(8 downto 5));                      -- (the same out of the instruction that is just coming in)
    c_ax(4 downto 2) <= unsigned(s_pmq(4 downto 2) or (c_xr(4 downto 2) and (4 downto 2 => s_pmq(11) and s_pmq(10))));
    c_ax(1) <= s_pmq(1) or (s_pmq(11) and c_xr(1));
    c_ax(0) <= s_pmq(0) or (s_pmq(10) and c_xr(0));
    c_ng    <= c_ir(13) and not c_ir(15) and not c_ir(14);                -- sub
    c_hold  <= j_rq;
    c_gr    <= c_hold when c_ph = 0 else '0';
    c_ra    <= w_pa when c_gr = '1' else c_ax when c_ph(0) = '1' else c_pc;

    p_cpu : process(clk)
        variable v_m : std_logic_vector(15 downto 0);
        variable v_s : signed(17 downto 0);
    begin
        if rising_edge(clk) then
            -- numbers from outside (.in)
            case to_integer(c_ax(4 downto 0)) is
                when 0      => c_in <= '0' & registers_in(0) & "00000";
                when 1      => c_in <= '0' & registers_in(1) & "00000";
                when 2      => c_in <= '0' & registers_in(2) & "00000";
                when 3      => c_in <= '0' & registers_in(3) & "00000";
                when 4      => c_in <= '0' & registers_in(4) & "00000";
                when 5      => c_in <= '0' & registers_in(5) & "00000";
                when 6      => c_in <= "0000" & std_logic_vector(u_hi - u_lo) & "000000";
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 9      => c_in <= std_logic_vector(c_qq);
                when 10     => c_in <= std_logic_vector(c_a(15 downto 0));
                when 11     => c_in <= '0' & std_logic_vector(k_d) & '0';
                when 12     => c_in <= l_rq & x"00" & std_logic_vector(k_dl) & '0';
                when 13     => c_in <= not (l_go or l_on or (s_late and not j_c(1))) & "---------------";                 -- (s_late: the walker)
                when 14     => c_in <= not (t_on or t_wr or t_go or (w_ru and j_t(1)) or s_late) & "---------------";
                when 15     => c_in <= s_lm & "----------000" & s_sd & s_lm;
                when 16     => c_in <= x"000" & '0' & s_pt & s_pt & '0';
                when 17     => c_in <= s_sw(1) & "000" & x"00" & "000" & s_lm;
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
                            c_ph <= '0' & not c_hold;
                        else
                            c_cnt <= c_cnt - 1;
                        end if;
                    when 1 =>
                        c_ph <= "10";
                        c_ir <= s_pmq;
                        c_pc <= c_pc + 1;
                        c_we <= s_pmq(15) and not s_pmq(14) and not s_pmq(9);
                        c_ow <= s_pmq(15) and not s_pmq(14) and s_pmq(9);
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
            if c_ph(1) = '1' then
                c_m <= v_m xor (15 downto 0 => c_ng);
            end if;

            -- the accumulator (add / sub / ld, a multiplication's adds; its shifts and shr's)
            v_s := (c_a & '1') + (resize(signed(c_m), 17) & c_ng);
            if c_ph(1) = '1' and c_ir(15 downto 14) = "01" and c_ir(12) = '0' then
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
            if c_ph(1) = '1' and c_ir(15 downto 14) = "01" and c_ir(12) = '0' then     -- (it keeps the last product's low half)
                c_qq <= unsigned(c_a(15 downto 0));
            elsif c_cnt(0) = '1' and c_mu = '1' then
                c_qq <= c_a(0) & c_qq(15 downto 1);
            end if;
        end if;
    end process;

    -- what it hands out (.out)
    x_x   <= c_ow and c_ir(8) and c_ir(4);
    x_fc  <= c_ow and c_ir(8) and c_ir(1);
    x_jb  <= c_ow and c_ir(8) and c_ir(0);
    x_fin <= c_ow and c_ir(7) and c_ir(4);
    x_lc  <= c_ow and c_ir(7) and c_ir(3);
    x_vs  <= c_ow and c_ir(7) and c_ir(2);
    x_dm  <= c_ow and c_ir(7) and c_ir(0);
    x_th  <= c_ow and c_ir(6) and c_ir(4);
    x_gy  <= c_ow and c_ir(6) and c_ir(3);
    x_gc  <= c_ow and c_ir(6) and c_ir(2);
    x_set <= c_ow and c_ir(6) and c_ir(1);
    x_wa  <= c_ow and c_ir(6) and c_ir(0);
    x_gl  <= c_ow and c_ir(5) and c_ir(4);
    x_sc  <= c_ow and c_ir(5) and c_ir(3);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if x_x   = '1' then c_xr  <= std_logic_vector(c_a(8 downto 0)); end if;
            if x_fc  = '1' then s_fc  <= unsigned(c_a(12 downto 0)); end if;
            if x_dm  = '1' then s_dm  <= unsigned(c_a(7 downto 0)); end if;
            if x_th  = '1' then t_th  <= unsigned(c_a(8 downto 0)); end if;
            if x_gy  = '1' then t_gy  <= unsigned(c_a(11 downto 7)); end if;
            if x_gc  = '1' then t_gc  <= unsigned(c_a(3 downto 0)); end if;
            if x_set = '1' then s_set <= std_logic_vector(c_a(2 downto 0)); end if;
            if x_wa  = '1' then k_wa  <= unsigned(c_a(5 downto 0)); end if;
            if x_gl  = '1' then k_gl  <= unsigned(c_a(4 downto 0)) and (4 downto 0 => not c_a(16)); end if;
            if x_sc  = '1' then k_sc  <= unsigned(c_a(5 downto 0)) and (5 downto 0 => not c_a(16)); end if;
            if x_vs  = '1' then
                t_vs <= not (std_logic_vector(c_a(2 downto 0)) and (2 downto 0 => c_a(7) and c_a(6) and c_a(5) and c_a(4) and c_a(3)));     -- (below 0: there)
                if c_a(16) = '0' then t_vs <= "000"; end if;
            end if;
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- Output: luma x 11/16 of the range (white 767), [1 2 1] / 4; colour [1 0 1] / 2; black / neutral outside the line
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_y  : unsigned(12 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_c  : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            -- C_E + 1
            if p_av(C_E) = '1' then                                       -- (outside the line the last pixel stays)
                v_y   := resize(s_ey, 13) + resize(s_ey & '0', 13) + resize(s_ey & "000", 13);
                s_oy0 <= v_y(12 downto 3);
            end if;
            -- C_E + 3; the first pixel is its own neighbour on the left, as the last is on the right
            s_oy1 <= s_oy0;
            v_s   := resize(s_oy0, 12) + resize(s_oy1 & '0', 12) + resize(s_oy2, 12) + 2;
            s_oyf <= v_s(11 downto 2);
            if p_av(C_E + 2) = '0' then
                s_oy2 <= s_oy0;
            else
                s_oy2 <= s_oy1;
            end if;
            -- the colour, from C_E + 2 to C_E + 4: an even pixel's Cb is the mean of its two neighbours', and so is an odd pixel's Cr; the encoder takes Cb from the
            -- even ones and Cr from the odd ones. The hardware has Cr on u and Cb on v
            s_oc1 <= s_oc0;
            s_oc2 <= s_oc1;
            v_c   := resize(s_oc0, 11) + resize(s_oc2, 11);
            if p_av(C_LAT - 1) = '1' then
                s_out.y <= std_logic_vector(s_oyf + 64);
                if e_o = '1' then
                    s_out.v <= (not v_c(10)) & std_logic_vector(v_c(9 downto 1));
                else
                    s_out.u <= (not v_c(10)) & std_logic_vector(v_c(9 downto 1));
                end if;
                if s_out.avid = '0' then                                  -- (the first pixel: its own Cr, and the second one's Cb; there is nothing before the line)
                    s_out.u <= (not s_oc1(9)) & std_logic_vector(s_oc1(8 downto 0));
                    s_out.v <= (not s_oc0(9)) & std_logic_vector(s_oc0(8 downto 0));
                end if;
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
