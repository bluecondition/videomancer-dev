-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Graphite
-- Author:              czartroniks
--
-- The live picture as a pencil drawing on squared paper: strokes in three directions that land on every edge, bend and run on past it, over coloured
-- pencil shading laid down in the same slanting lines. After the look of Florian Berger's (flockaroo) shader of 2016, which gathers 96 samples a pixel
-- out of the stored picture; this program has no picture store and draws the other way round, with a new method of its own (no code of the shader).
--
-- How it draws: ink runs. Every slanting line of a direction has one running darkness in block RAM. The columns lean (the lean goes up and down in a
-- triangle wave down the picture: bent strokes); when the beam crosses a column on the next line it reads the column's ink, darkens it at once where
-- there is an edge of its direction, else lets it fade a little (the length of the strokes), and writes it back. The nearly level strokes do the same
-- along the line and step down a line wherever their own lean has gathered one. The shading is the scene's light thrown against a fixed grain, black or
-- white, and averaged down the same columns: each column is one line of the pencil. A column that comes in at the picture's side starts empty.
--
-- A unit = a pixel of the 1080-line picture. A column = 2 pixels at HD, one at SD. A step (cs) = a column.
--
--   p_tid     timing class from the timing ID: how large a pixel and a line are, the averages' speeds
--   p_gavid   generated avid (parity-locked start, fixed-width end)
--   p_in      input latch (U / V swapped here: inside, U is Cb and V is Cr), field start s_fld, switches
--   p_osc     the built-in picture for S11 = Osc, and what stands behind the camera when K6 goes down
--   p_blend   camera over Osc (K6)
--   p_rng     rings in block RAM: the light for the columns, light for the shading, colour for its columns, avid and syncs for the way out
--   p_nse     the paper's grain: a shift register, started from the line's own number, so it stands still
--   p_lin     from line to line: how far the columns lean, the squares of the paper
--   p_col     the light in columns, the two lines above (block RAM), the slopes across and down, the three directions' edges (e_1 level, e_2, e_3 steep)
--   p_dir     the two steep directions: ink (landing), ink (rounded), shade; one column a step
--   p_lev     the nearly level direction
--   p_clr     the colours, averaged down the columns of direction 3; p_key: green (S10), the shading's light; p_new: columns from outside
--   p_pix     the page: ink x shade x squares, Paper / Board, the pencils' colours
--   p_cpu     a tiny processor, once a field: time, knobs that glide, all the numbers above. Its program is in this file, in the lines that start with
--             "--|"; the table r_pm below them is made from those lines
--   p_out     light to luma (white 767), [1 2 1] on Y, a wider one on U and V at HD, blanking gate, U / V swapped back

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture graphite of program_top is

    constant C_E   : natural := 68;            -- the page is done (stages: 0 = data_in)
    constant C_LAT : natural := C_E + 8;       -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)
    constant C_K3  : natural := C_E - 5;       -- the syncs' ring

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

    -- the same for two unsigned numbers
    function f_mulu(a : unsigned; g : unsigned) return unsigned is
        constant n : natural := a'length;
        constant m : natural := g'length;
        variable aa  : unsigned(n downto 0);
        variable gg  : unsigned(m - 1 downto 0);
        variable acc : unsigned(n downto 0);
        variable sh  : unsigned(n downto 0);
        variable p   : unsigned(n + m - 1 downto 0);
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

    -- an edge's strength (over the threshold) as ink: 8 a step, full from 32 on
    function f_ink(v : signed; off : std_logic) return unsigned is
        constant n : natural := v'length;
        variable x : signed(n - 1 downto 0);
        variable r : unsigned(7 downto 0);
    begin
        x := v;
        if x(n - 1) = '1' or off = '1' then
            r := (others => '0');
        elsif x(n - 2 downto 5) /= 0 then
            r := (others => '1');
        else
            r := unsigned(x(4 downto 0)) & "000";
        end if;
        return r;
    end function;

    -- a number x two bits
    function f_x2(a : unsigned; g : std_logic_vector(1 downto 0)) return unsigned is
        constant n : natural := a'length;
        variable x, y : unsigned(n + 1 downto 0);
    begin
        x := (others => '0');
        y := (others => '0');
        if g(0) = '1' then x := resize(a, n + 2); end if;
        if g(1) = '1' then y := resize(a, n + 1) & '0'; end if;
        return x + y;
    end function;

    type t_n2 is array (3 to 14) of unsigned(1 downto 0);

    -- ink -> what light is left: (1 - ink) to the third
    type t_cu is array (0 to 255) of std_logic_vector(7 downto 0);
    function f_cu return t_cu is
        variable r : t_cu := (others => (others => '0'));
        variable x : real;
    begin
        for i in 0 to 255 loop
            x := 1.0 - real(i) / 255.0;
            r(i) := std_logic_vector(to_unsigned(integer(255.0 * x * x * x), 8));
        end loop;
        return r;
    end function;
    signal r_cu : t_cu := f_cu;

    -- the pencils: colour (Cb, Cr, of 128) by set & (0 the shading, 1 the level strokes, 2 and 3 the steep ones)
    type t_tn is array (0 to 31) of integer range -128 to 127;
    constant C_TB : t_tn := (0, 0, 0, 0,   0, 0, 0, 0,    -22, -22, -22, -22,   70, 70, 70, 70,       -- 1 the scene's, 2 graphite, 3 sepia, 4 blue
                             -26, -26, -26, -26,   0, -20, 74, -60,   40, -30, 90, -70,   0, 0, 0, 0); -- 5 sanguine, 6 three pencils, 7 neon, 8 the scene's, strong
    constant C_TR : t_tn := (0, 0, 0, 0,   0, 0, 0, 0,    20, 20, 20, 20,   -14, -14, -14, -14,
                             62, 62, 62, 62,   0, 70, -16, 14,   40, 86, 20, -40,   0, 0, 0, 0);
    type t_pp is array (0 to 7) of integer range -64 to 63;
    constant C_PB : t_pp := (0, -12, -40, 0, -24, 0, 0, 0);                                           -- the paper's own colour, of 512
    constant C_PR : t_pp := (0, 8, 24, -8, 16, 0, 0, 0);

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r8  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_r9  is array (0 to 511)  of std_logic_vector(15 downto 0);
    type t_r10 is array (0 to 1023) of std_logic_vector(15 downto 0);
    type t_c10 is array (0 to 1023) of std_logic_vector(23 downto 0);
    constant C_PMA : natural := 9;                                         -- the processor's memory: 2 ** C_PMA words
    type t_pm  is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    signal r_r1 : t_r8  := (others => (others => '0'));                    -- ring: the light for the columns
    signal r_r2 : t_r8  := (others => (others => '0'));                    -- ring: light for the shading, colour to look for green
    signal r_r3 : t_r8  := (others => (others => '0'));                    -- ring: avid, syncs
    signal r_r4 : t_r8  := (others => (others => '0'));                    -- ring: colour for its columns
    signal r_ln : t_r10 := (others => (others => '0'));                    -- the two lines above
    signal r_c2 : t_c10 := (others => (others => '0'));                    -- direction 2's columns: ink, rounded ink, shade
    signal r_c3 : t_c10 := (others => (others => '0'));                    -- direction 3's
    signal r_uv : t_r9  := (others => (others => '0'));                    -- the colours' columns
    signal r_lv : t_r9  := (others => (others => '0'));                    -- the level strokes on their way to the next line

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, three clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536 (m may be negative);  mulq m: a = a x m / 32768 (a >= 0);  shr n;  jmp, jn (a < 0), jp (a >= 0);
    --   <name an input, >name an output;  m[x]: the index register's five bits are or-ed into the address
    --
    --| .in  k 0                 ; K1 .. K6, P12: 32 a count
    --| .in  ft 8                ; sixtieths of a second in a field: 1 or 2
    --| .in  a 10                ; the accumulator itself
    --| .in  kv 11               ; columns a line for a lean of 1, 1/32 (1024 a step)
    --| .in  dy 12               ; from line to line, 1/8 units (256 a step)
    --| .in  rw 13               ; lines a level step for a slope of 1, 1/8 (1024 a step)
    --| .in  px 14               ; a level step (two pixels), 1/8 units (256 a step)
    --| .in  kk 15               ; how fast a line's worth of ink fades with the shortest strokes
    --| .in  s7 16               ; sign: Hand = Still
    --| .out x 8 4
    --| .out fc 8 1
    --| .out par 8 0             ; a number for the place the index register names
    --|
    --| start:  ld   fc                  ; time in sixtieths of a second
    --|         add  <ft
    --|         st   fc
    --|         st   >fc
    --| ; the hand draws the page anew ten times a second: three waves of the lean wander, a turn in 5.0, 4.0 and 6.7 seconds
    --|         ld   <s7
    --|         jn   still
    --|         ld   cn
    --|         add  <ft
    --|         st   cn
    --|         sub  c6
    --|         jn   still
    --|         st   cn
    --|         ld   t2
    --|         add  c1308
    --|         st   t2
    --|         ld   t3
    --|         add  c1638
    --|         st   t3
    --|         ld   t1
    --|         add  c978
    --|         st   t1
    --| ; knobs: what is used (e) glides after a knob that is 4 or more counts away
    --| still:  ld   c7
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
    --| ; slopes: 4096 = 1. K2: +-1.25 on the two steep directions' leans (.7265, -.4452); in columns a line: 2048 = 1
    --|         ld   e+1
    --|         sub  c16368
    --|         st   t
    --|         ld   c20480
    --|         mul  t
    --|         st   sl
    --|         add  c2976
    --|         st   t
    --|         ld   <kv
    --|         mul  t
    --|         add  <a
    --|         st   v2
    --|         ld   sl
    --|         sub  c1823
    --|         st   t
    --|         ld   <kv
    --|         mul  t
    --|         add  <a
    --|         st   v3
    --| ; the bend, K3: the lean's wave is 128 units long, up to 2 high; what it changes a line
    --|         ld   e+2
    --|         shr  2
    --|         st   t
    --|         ld   <kv
    --|         mul  t
    --|         add  <a
    --|         st   av
    --|         mul  <dy
    --|         st   pv+2
    --|         shr  2
    --|         add  pv+2
    --|         st   pv+15
    --| ; where the waves stand at the top line
    --|         ld   t2
    --|         shr  6
    --|         st   pv+3
    --|         ld   t2
    --|         jn   w2
    --|         add  t2
    --|         add  cmin
    --|         jmp  w2b
    --| w2:     ld   cmin
    --|         sub  t2
    --|         sub  t2
    --|         sub  one
    --| w2b:    st   t
    --|         ld   av
    --|         mul  t
    --|         add  <a
    --|         add  v2
    --|         st   pv
    --|         ld   t3
    --|         shr  6
    --|         st   pv+4
    --|         ld   t3
    --|         jn   w3
    --|         add  t3
    --|         add  cmin
    --|         jmp  w3b
    --| w3:     ld   cmin
    --|         sub  t3
    --|         sub  t3
    --|         sub  one
    --| w3b:    st   t
    --|         ld   av
    --|         mul  t
    --|         add  <a
    --|         add  v3
    --|         st   pv+1
    --| ; the level strokes: slope .12 - .12 slant, wave .15 K3 x 2, in lines a step: 2048 = 1
    --|         ld   c7864
    --|         mul  sl
    --|         st   t
    --|         ld   c492
    --|         sub  t
    --|         st   u
    --|         ld   <rw
    --|         mul  u
    --|         add  <a
    --|         add  <a
    --|         st   v1
    --|         ld   e+2
    --|         mulq c1229
    --|         st   u
    --|         ld   <rw
    --|         mul  u
    --|         add  <a
    --|         add  <a
    --|         st   av
    --|         mul  <px
    --|         st   pv+6
    --|         ld   t1
    --|         shr  6
    --|         st   pv+7
    --|         ld   t1
    --|         jn   w1
    --|         add  t1
    --|         add  cmin
    --|         jmp  w1b
    --| w1:     ld   cmin
    --|         sub  t1
    --|         sub  t1
    --|         sub  one
    --| w1b:    st   t
    --|         ld   av
    --|         mul  t
    --|         add  <a
    --|         add  v1
    --|         st   pv+5
    --| ; the length of the strokes, P12: 8 x 2 ** (4.4 P12) units; g = 2 ** -(4.4 P12)
    --|         ld   c32767
    --|         st   g
    --|         ld   e+7
    --|         mulq c18022
    --| ex:     st   z
    --|         sub  c4096
    --|         jn   ex2
    --|         st   z
    --|         ld   g
    --|         shr  1
    --|         st   g
    --|         ld   z
    --|         jmp  ex
    --| ex2:    ld   z
    --|         add  <a
    --|         add  <a
    --|         mulq g
    --|         st   t
    --|         ld   g
    --|         sub  t
    --|         st   g
    --|         mulq <kk
    --|         sub  c239
    --|         jn   k1
    --|         ld   zero
    --| k1:     add  c239
    --|         add  one
    --|         st   pv+8
    --|         ld   g
    --|         mulq <px
    --|         shr  4
    --|         sub  c239
    --|         jn   k2
    --|         ld   zero
    --| k2:     add  c239
    --|         add  one
    --|         st   pv+9
    --| ; pressure, K1: (6 + 22 K1) x (1 - .65 P12) of 16; the edges count from 8 - 6 K1 + 5 P12 on
    --|         ld   e
    --|         mulq c22528
    --|         add  c6144
    --|         st   t
    --|         ld   e+7
    --|         mulq c21299
    --|         st   u
    --|         ld   c32767
    --|         sub  u
    --|         mulq t
    --|         add  c512
    --|         shr  10
    --|         st   pv+10
    --|         ld   e
    --|         mulq c6
    --|         st   t
    --|         ld   e+7
    --|         mulq c5
    --|         add  c8
    --|         sub  t
    --|         st   pv+11
    --| ; shading, K4: 0 .. 31, and its colour
    --|         ld   e+3
    --|         shr  10
    --|         st   pv+12
    --|         sub  c25
    --|         jn   s1
    --|         ld   zero
    --| s1:     add  c31
    --|         st   t
    --|         shr  2
    --|         add  t
    --|         st   pv+13
    --| ; the camera, K6: 0 .. 32
    --|         ld   e+5
    --|         add  c512
    --|         shr  10
    --|         st   pv+14
    --| ; all numbers out, the highest place first
    --|         ld   c15
    --| out:    st   xv
    --|         st   >x
    --|         ld   pv[x]
    --|         st   >par
    --|         ld   xv
    --|         sub  one
    --|         jp   out
    --| halt:   jmp  halt
    --| .data
    --| .align 16
    --| pv:     0, 0, 0, 0, 0, 0, 0, 0, 60, 90, 12, 7, 14, 20, 32, 0
    --| e:      16368, 16368, 13120, 15360, 0, 32736, 0, 13760
    --| .pool
    --| c7:     7
    --| one:    1
    --| zero:   0
    --| c6:     6
    --| c5:     5
    --| c8:     8
    --| c15:    15
    --| c25:    25
    --| c31:    31
    --| c128:   128
    --| c239:   239
    --| c256:   256
    --| c492:   492
    --| c512:   512
    --| c1229:  1229
    --| c1823:  1823
    --| c2976:  2976
    --| c4096:  4096
    --| c6144:  6144
    --| c7864:  7864
    --| c16368: 16368
    --| c18022: 18022
    --| c20480: 20480
    --| c21299: 21299
    --| c22528: 22528
    --| c32767: 32767
    --| cmin:   -32768
    --| fc:     2400
    --| c978:   978
    --| c1308:  1308
    --| c1638:  1638
    --| cn:     0
    --| t1:     44800
    --| t2:     0
    --| t3:     22400
    --| t:      0
    --| u:      0
    --| z:      0
    --| g:      0
    --| xv:     0
    --| sl:     0
    --| av:     0
    --| v1:     0
    --| v2:     0
    --| v3:     0
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"0115",  -- 000 start  ld   fc                  ; time in sixtieths of a second
        x"1208",  -- 001        add  <ft
        x"8115",  -- 002        st   fc
        x"8302",  -- 003        st   >fc
        x"0210",  -- 004        ld   <s7
        x"D015",  -- 005        jn   still
        x"0119",  -- 006        ld   cn
        x"1208",  -- 007        add  <ft
        x"8119",  -- 008        st   cn
        x"30E5",  -- 009        sub  c6
        x"D015",  -- 010        jn   still
        x"8119",  -- 011        st   cn
        x"011B",  -- 012        ld   t2
        x"1117",  -- 013        add  c1308
        x"811B",  -- 014        st   t2
        x"011C",  -- 015        ld   t3
        x"1118",  -- 016        add  c1638
        x"811C",  -- 017        st   t3
        x"011A",  -- 018        ld   t1
        x"1116",  -- 019        add  c978
        x"811A",  -- 020        st   t1
        x"00E2",  -- 021 still  ld   c7
        x"8121",  -- 022 hold   st   xv
        x"8310",  -- 023        st   >x
        x"0E00",  -- 024        ld   <k[x]
        x"3D00",  -- 025        sub  e[x]
        x"811D",  -- 026        st   t
        x"30EB",  -- 027        sub  c128
        x"E01F",  -- 028        jp   ho1
        x"10ED",  -- 029        add  c256
        x"E023",  -- 030        jp   ho2
        x"011D",  -- 031 ho1    ld   t
        x"5006",  -- 032        shr  3
        x"1D00",  -- 033        add  e[x]
        x"8D00",  -- 034        st   e[x]
        x"0121",  -- 035 ho2    ld   xv
        x"30E3",  -- 036        sub  one
        x"E016",  -- 037        jp   hold
        x"0101",  -- 038        ld   e+1
        x"310E",  -- 039        sub  c16368
        x"811D",  -- 040        st   t
        x"0110",  -- 041        ld   c20480
        x"411D",  -- 042        mul  t
        x"8122",  -- 043        st   sl
        x"110A",  -- 044        add  c2976
        x"811D",  -- 045        st   t
        x"020B",  -- 046        ld   <kv
        x"411D",  -- 047        mul  t
        x"120A",  -- 048        add  <a
        x"8125",  -- 049        st   v2
        x"0122",  -- 050        ld   sl
        x"3109",  -- 051        sub  c1823
        x"811D",  -- 052        st   t
        x"020B",  -- 053        ld   <kv
        x"411D",  -- 054        mul  t
        x"120A",  -- 055        add  <a
        x"8126",  -- 056        st   v3
        x"0102",  -- 057        ld   e+2
        x"5004",  -- 058        shr  2
        x"811D",  -- 059        st   t
        x"020B",  -- 060        ld   <kv
        x"411D",  -- 061        mul  t
        x"120A",  -- 062        add  <a
        x"8123",  -- 063        st   av
        x"420C",  -- 064        mul  <dy
        x"80F2",  -- 065        st   pv+2
        x"5004",  -- 066        shr  2
        x"10F2",  -- 067        add  pv+2
        x"80FF",  -- 068        st   pv+15
        x"011B",  -- 069        ld   t2
        x"500C",  -- 070        shr  6
        x"80F3",  -- 071        st   pv+3
        x"011B",  -- 072        ld   t2
        x"D04D",  -- 073        jn   w2
        x"111B",  -- 074        add  t2
        x"1114",  -- 075        add  cmin
        x"C051",  -- 076        jmp  w2b
        x"0114",  -- 077 w2     ld   cmin
        x"311B",  -- 078        sub  t2
        x"311B",  -- 079        sub  t2
        x"30E3",  -- 080        sub  one
        x"811D",  -- 081 w2b    st   t
        x"0123",  -- 082        ld   av
        x"411D",  -- 083        mul  t
        x"120A",  -- 084        add  <a
        x"1125",  -- 085        add  v2
        x"80F0",  -- 086        st   pv
        x"011C",  -- 087        ld   t3
        x"500C",  -- 088        shr  6
        x"80F4",  -- 089        st   pv+4
        x"011C",  -- 090        ld   t3
        x"D05F",  -- 091        jn   w3
        x"111C",  -- 092        add  t3
        x"1114",  -- 093        add  cmin
        x"C063",  -- 094        jmp  w3b
        x"0114",  -- 095 w3     ld   cmin
        x"311C",  -- 096        sub  t3
        x"311C",  -- 097        sub  t3
        x"30E3",  -- 098        sub  one
        x"811D",  -- 099 w3b    st   t
        x"0123",  -- 100        ld   av
        x"411D",  -- 101        mul  t
        x"120A",  -- 102        add  <a
        x"1126",  -- 103        add  v3
        x"80F1",  -- 104        st   pv+1
        x"010D",  -- 105        ld   c7864
        x"4122",  -- 106        mul  sl
        x"811D",  -- 107        st   t
        x"00EE",  -- 108        ld   c492
        x"311D",  -- 109        sub  t
        x"811E",  -- 110        st   u
        x"020D",  -- 111        ld   <rw
        x"411E",  -- 112        mul  u
        x"120A",  -- 113        add  <a
        x"120A",  -- 114        add  <a
        x"8124",  -- 115        st   v1
        x"0102",  -- 116        ld   e+2
        x"6108",  -- 117        mulq c1229
        x"811E",  -- 118        st   u
        x"020D",  -- 119        ld   <rw
        x"411E",  -- 120        mul  u
        x"120A",  -- 121        add  <a
        x"120A",  -- 122        add  <a
        x"8123",  -- 123        st   av
        x"420E",  -- 124        mul  <px
        x"80F6",  -- 125        st   pv+6
        x"011A",  -- 126        ld   t1
        x"500C",  -- 127        shr  6
        x"80F7",  -- 128        st   pv+7
        x"011A",  -- 129        ld   t1
        x"D086",  -- 130        jn   w1
        x"111A",  -- 131        add  t1
        x"1114",  -- 132        add  cmin
        x"C08A",  -- 133        jmp  w1b
        x"0114",  -- 134 w1     ld   cmin
        x"311A",  -- 135        sub  t1
        x"311A",  -- 136        sub  t1
        x"30E3",  -- 137        sub  one
        x"811D",  -- 138 w1b    st   t
        x"0123",  -- 139        ld   av
        x"411D",  -- 140        mul  t
        x"120A",  -- 141        add  <a
        x"1124",  -- 142        add  v1
        x"80F5",  -- 143        st   pv+5
        x"0113",  -- 144        ld   c32767
        x"8120",  -- 145        st   g
        x"0107",  -- 146        ld   e+7
        x"610F",  -- 147        mulq c18022
        x"811F",  -- 148 ex     st   z
        x"310B",  -- 149        sub  c4096
        x"D09D",  -- 150        jn   ex2
        x"811F",  -- 151        st   z
        x"0120",  -- 152        ld   g
        x"5002",  -- 153        shr  1
        x"8120",  -- 154        st   g
        x"011F",  -- 155        ld   z
        x"C094",  -- 156        jmp  ex
        x"011F",  -- 157 ex2    ld   z
        x"120A",  -- 158        add  <a
        x"120A",  -- 159        add  <a
        x"6120",  -- 160        mulq g
        x"811D",  -- 161        st   t
        x"0120",  -- 162        ld   g
        x"311D",  -- 163        sub  t
        x"8120",  -- 164        st   g
        x"620F",  -- 165        mulq <kk
        x"30EC",  -- 166        sub  c239
        x"D0A9",  -- 167        jn   k1
        x"00E4",  -- 168        ld   zero
        x"10EC",  -- 169 k1     add  c239
        x"10E3",  -- 170        add  one
        x"80F8",  -- 171        st   pv+8
        x"0120",  -- 172        ld   g
        x"620E",  -- 173        mulq <px
        x"5008",  -- 174        shr  4
        x"30EC",  -- 175        sub  c239
        x"D0B2",  -- 176        jn   k2
        x"00E4",  -- 177        ld   zero
        x"10EC",  -- 178 k2     add  c239
        x"10E3",  -- 179        add  one
        x"80F9",  -- 180        st   pv+9
        x"0100",  -- 181        ld   e
        x"6112",  -- 182        mulq c22528
        x"110C",  -- 183        add  c6144
        x"811D",  -- 184        st   t
        x"0107",  -- 185        ld   e+7
        x"6111",  -- 186        mulq c21299
        x"811E",  -- 187        st   u
        x"0113",  -- 188        ld   c32767
        x"311E",  -- 189        sub  u
        x"611D",  -- 190        mulq t
        x"10EF",  -- 191        add  c512
        x"5014",  -- 192        shr  10
        x"80FA",  -- 193        st   pv+10
        x"0100",  -- 194        ld   e
        x"60E5",  -- 195        mulq c6
        x"811D",  -- 196        st   t
        x"0107",  -- 197        ld   e+7
        x"60E6",  -- 198        mulq c5
        x"10E7",  -- 199        add  c8
        x"311D",  -- 200        sub  t
        x"80FB",  -- 201        st   pv+11
        x"0103",  -- 202        ld   e+3
        x"5014",  -- 203        shr  10
        x"80FC",  -- 204        st   pv+12
        x"30E9",  -- 205        sub  c25
        x"D0D0",  -- 206        jn   s1
        x"00E4",  -- 207        ld   zero
        x"10EA",  -- 208 s1     add  c31
        x"811D",  -- 209        st   t
        x"5004",  -- 210        shr  2
        x"111D",  -- 211        add  t
        x"80FD",  -- 212        st   pv+13
        x"0105",  -- 213        ld   e+5
        x"10EF",  -- 214        add  c512
        x"5014",  -- 215        shr  10
        x"80FE",  -- 216        st   pv+14
        x"00E8",  -- 217        ld   c15
        x"8121",  -- 218 out    st   xv
        x"8310",  -- 219        st   >x
        x"0CF0",  -- 220        ld   pv[x]
        x"8301",  -- 221        st   >par
        x"0121",  -- 222        ld   xv
        x"30E3",  -- 223        sub  one
        x"E0DA",  -- 224        jp   out
        x"C0E1",  -- 225 halt   jmp  halt
        x"0007",  -- 226 c7     7
        x"0001",  -- 227 one    1
        x"0000",  -- 228 zero   0
        x"0006",  -- 229 c6     6
        x"0005",  -- 230 c5     5
        x"0008",  -- 231 c8     8
        x"000F",  -- 232 c15    15
        x"0019",  -- 233 c25    25
        x"001F",  -- 234 c31    31
        x"0080",  -- 235 c128   128
        x"00EF",  -- 236 c239   239
        x"0100",  -- 237 c256   256
        x"01EC",  -- 238 c492   492
        x"0200",  -- 239 c512   512
        x"0000",  -- 240 pv     0, 0, 0, 0, 0, 0, 0, 0, 60, 90, 12, 7, 14, 20, 32, 0
        x"0000",  -- 241        0, 0, 0, 0, 0, 0, 0, 0, 60, 90, 12, 7, 14, 20, 32, 0
        x"0000",  -- 242        0, 0, 0, 0, 0, 0, 0, 0, 60, 90, 12, 7, 14, 20, 32, 0
        x"0000",  -- 243        0, 0, 0, 0, 0, 0, 0, 0, 60, 90, 12, 7, 14, 20, 32, 0
        x"0000",  -- 244        0, 0, 0, 0, 0, 0, 0, 0, 60, 90, 12, 7, 14, 20, 32, 0
        x"0000",  -- 245        0, 0, 0, 0, 0, 0, 0, 0, 60, 90, 12, 7, 14, 20, 32, 0
        x"0000",  -- 246        0, 0, 0, 0, 0, 0, 0, 0, 60, 90, 12, 7, 14, 20, 32, 0
        x"0000",  -- 247        0, 0, 0, 0, 0, 0, 0, 0, 60, 90, 12, 7, 14, 20, 32, 0
        x"003C",  -- 248        0, 0, 0, 0, 0, 0, 0, 0, 60, 90, 12, 7, 14, 20, 32, 0
        x"005A",  -- 249        0, 0, 0, 0, 0, 0, 0, 0, 60, 90, 12, 7, 14, 20, 32, 0
        x"000C",  -- 250        0, 0, 0, 0, 0, 0, 0, 0, 60, 90, 12, 7, 14, 20, 32, 0
        x"0007",  -- 251        0, 0, 0, 0, 0, 0, 0, 0, 60, 90, 12, 7, 14, 20, 32, 0
        x"000E",  -- 252        0, 0, 0, 0, 0, 0, 0, 0, 60, 90, 12, 7, 14, 20, 32, 0
        x"0014",  -- 253        0, 0, 0, 0, 0, 0, 0, 0, 60, 90, 12, 7, 14, 20, 32, 0
        x"0020",  -- 254        0, 0, 0, 0, 0, 0, 0, 0, 60, 90, 12, 7, 14, 20, 32, 0
        x"0000",  -- 255        0, 0, 0, 0, 0, 0, 0, 0, 60, 90, 12, 7, 14, 20, 32, 0
        x"3FF0",  -- 256 e      16368, 16368, 13120, 15360, 0, 32736, 0, 13760
        x"3FF0",  -- 257        16368, 16368, 13120, 15360, 0, 32736, 0, 13760
        x"3340",  -- 258        16368, 16368, 13120, 15360, 0, 32736, 0, 13760
        x"3C00",  -- 259        16368, 16368, 13120, 15360, 0, 32736, 0, 13760
        x"0000",  -- 260        16368, 16368, 13120, 15360, 0, 32736, 0, 13760
        x"7FE0",  -- 261        16368, 16368, 13120, 15360, 0, 32736, 0, 13760
        x"0000",  -- 262        16368, 16368, 13120, 15360, 0, 32736, 0, 13760
        x"35C0",  -- 263        16368, 16368, 13120, 15360, 0, 32736, 0, 13760
        x"04CD",  -- 264 c1229  1229
        x"071F",  -- 265 c1823  1823
        x"0BA0",  -- 266 c2976  2976
        x"1000",  -- 267 c4096  4096
        x"1800",  -- 268 c6144  6144
        x"1EB8",  -- 269 c7864  7864
        x"3FF0",  -- 270 c16368 16368
        x"4666",  -- 271 c18022 18022
        x"5000",  -- 272 c20480 20480
        x"5333",  -- 273 c21299 21299
        x"5800",  -- 274 c22528 22528
        x"7FFF",  -- 275 c32767 32767
        x"8000",  -- 276 cmin   -32768
        x"0960",  -- 277 fc     2400
        x"03D2",  -- 278 c978   978
        x"051C",  -- 279 c1308  1308
        x"0666",  -- 280 c1638  1638
        x"0000",  -- 281 cn     0
        x"AF00",  -- 282 t1     -20736
        x"0000",  -- 283 t2     0
        x"5780",  -- 284 t3     22400
        x"0000",  -- 285 t      0
        x"0000",  -- 286 u      0
        x"0000",  -- 287 z      0
        x"0000",  -- 288 g      0
        x"0000",  -- 289 xv     0
        x"0000",  -- 290 sl     0
        x"0000",  -- 291 av     0
        x"0000",  -- 292 v1     0
        x"0000",  -- 293 v2     0
        x"0000",  -- 294 v3     0
        others => x"0000"
        -- >>>
    );
    ---------------------------------------------------------------------------
    attribute no_rw_check : boolean;
    attribute no_rw_check of r_r1 : signal is true;
    attribute no_rw_check of r_r2 : signal is true;
    attribute no_rw_check of r_r3 : signal is true;
    attribute no_rw_check of r_r4 : signal is true;
    attribute no_rw_check of r_ln : signal is true;
    attribute no_rw_check of r_c2 : signal is true;
    attribute no_rw_check of r_c3 : signal is true;
    attribute no_rw_check of r_uv : signal is true;
    attribute no_rw_check of r_lv : signal is true;
    attribute no_rw_check of r_pm : signal is true;
    signal s_r1q, s_r2q, s_r3q, s_r4q, s_lnq, s_uvq, s_lvq, s_pmq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_cuq  : std_logic_vector(7 downto 0) := (others => '0');

    -- timing class
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";            -- lines a frame: 1080 / 720 / 576 / 480
    signal s_sd   : std_logic := '0';                                -- 4 : 3, a pixel is a column
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
    signal s_vstep : unsigned(2 downto 0) := "010";                  -- units a pixel, in halves
    signal k_dl   : unsigned(5 downto 0) := to_unsigned(8, 6);       -- 1/8 units a line
    signal s_rr   : unsigned(4 downto 0) := to_unsigned(16, 5);      -- two pixels in lines, 1/8
    signal s_av2, s_av4 : std_logic := '0';                          -- the averages down the picture: 1080p slow, else twice as fast, 480i / 576i four times
    signal s_g2, s_g3, s_hl : std_logic := '0';                      -- slope down x 2 (1080p), x 1.5 (720p); lines as high as two pixels are wide

    -- generated avid
    signal g_hsq, g_hsr, g_avq : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_go, g_end : std_logic;
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(1 downto 0) := (others => '0');

    -- input
    signal s1_y   : unsigned(9 downto 0) := (others => '0');
    signal s1_c, s1_cd : signed(7 downto 0) := (others => '0');           -- colour, Cb and Cr by turns
    signal s_par, s1_p, s3_av : std_logic := '0';
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '0');        -- the pixel at stage 3
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11
    signal s_set  : unsigned(2 downto 0) := "000";                   -- K5
    signal s_brd  : std_logic;                                       -- S9 Board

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

    -- camera over Osc (light; colour by turns)
    signal b3_m, b3_b, b4_b, b5_b, b6_b, b8_y : unsigned(7 downto 0) := (others => '0');
    signal b3_mc, b3_bc, b4_bc, b5_bc, b6_bc, b8_c : signed(7 downto 0) := (others => '0');
    signal b4_d, b4_dc : signed(8 downto 0) := (others => '0');
    signal b5_h, b5_l, b5_hc, b5_lc : signed(12 downto 0) := (others => '0');
    signal b6_s, b6_sc, b7_y, b7_c : signed(9 downto 0) := (others => '0');
    signal b_av   : std_logic_vector(8 downto 4) := (others => '0');

    -- the rings' ways out
    signal s_a1, s_a2, s_a3, s_a4 : unsigned(7 downto 0) := x"80";            -- (not where the first word is written)
    signal l_q, l_d, t_y, t_yd : unsigned(7 downto 0) := (others => '0');
    signal t_c, t_cd, x_c, x_cd : signed(7 downto 0) := (others => '0');
    signal l_av   : std_logic := '0';
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_E - 1) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto C_E - 2) := (others => '1');

    -- the grain
    signal n_r, n_l : std_logic_vector(30 downto 0) := (others => '1');

    -- from line to line
    signal l_go   : std_logic := '0';                                -- a line starts
    signal l_f1, l_top : std_logic := '1';                           -- the next line is the picture's first; this line is
    signal k_d    : unsigned(13 downto 0) := (others => '0');        -- how far down, 1/8 units
    signal l_v2, l_v3 : signed(15 downto 0) := (others => '0');      -- the columns' step to the right this line, 1/2048 columns
    signal l_p2, l_p3 : unsigned(20 downto 0) := (others => '0');    -- how far they have come
    signal l_o2, l_o3, l_s2, l_s3 : signed(4 downto 0) := (others => '0');  -- (the line before), whole columns from there to here
    signal l_h2, l_h3 : unsigned(9 downto 0) := (others => '0');     -- the waves
    signal l_gy   : unsigned(8 downto 0) := (others => '0');         -- the paper's squares: 432 = 54 units
    signal l_gw, l_gl : std_logic := '0';

    -- columns: the light, the slopes
    signal s_cs   : std_logic := '0';                                -- a column's step
    signal a_on   : std_logic_vector(34 downto 0) := (others => '0');
    signal c_la, c_wa : unsigned(9 downto 0) := (others => '0');
    signal c0_y, c1_y, c2_y, c2_1, c2_2, c3_1 : unsigned(7 downto 0) := (others => '0');
    signal c_wd   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_lw   : std_logic := '0';
    signal c3_d, c4_d, c5_d, c6_d, c6_m : signed(8 downto 0) := (others => '0');
    signal c3_u   : unsigned(8 downto 0) := (others => '0');
    signal c4_t, c5_t, c6_t : unsigned(9 downto 0) := (others => '0');
    signal c6_o   : signed(9 downto 0) := (others => '0');
    signal c7_x, c8_x, c9_x, c9_u : signed(8 downto 0) := (others => '0');
    signal c6_x   : signed(10 downto 0) := (others => '0');
    signal c7_y   : signed(8 downto 0) := (others => '0');
    signal c8_g, c9_g, c9_s, c9_b : signed(9 downto 0) := (others => '0');
    signal c9_h   : signed(8 downto 0) := (others => '0');
    signal fa_1, fa_2, fb_2, fa_3, fb_3, fm_1, fm_2, fm_3, ft_1, ft_2, ft_3 : signed(9 downto 0) := (others => '0');
    signal e_1, e_2, e_3 : unsigned(7 downto 0) := (others => '0');  -- the edges, stage 13

    -- shading, colours
    signal d_c, d_s, d_k : std_logic := '0';
    signal t_11, t_12 : unsigned(7 downto 0) := (others => '0');
    signal k_11, k_12, on_13 : std_logic := '0';
    signal c_12   : signed(7 downto 0) := (others => '0');
    signal m_13   : unsigned(3 downto 0) := (others => '0');
    signal f_zl, f_zr : std_logic := '0';                            -- the line's first and last eight columns, f_t: 0 .. 7, -8 .. -1
    signal f_t    : signed(4 downto 0) := (others => '0');
    signal f_13   : std_logic_vector(1 downto 0);                    -- a column that was outside the picture a line ago: nothing comes from above
    signal u_fc, u_on : std_logic := '0';
    signal u_ad   : unsigned(9 downto 0);
    signal u_ra, u_wa : unsigned(8 downto 0) := (others => '0');
    signal u_f    : std_logic_vector(15 downto 0) := (others => '0');
    signal u15_p, u16_n, u_cb, u_pu, u_pv : signed(7 downto 0) := (others => '0');
    signal u15_d  : signed(8 downto 0) := (others => '0');
    signal u15_r, u15_o, u16_o, u_we : std_logic := '0';
    signal u_wd   : std_logic_vector(15 downto 0) := (others => '0');

    -- the steep directions (0: 2, 1: 3)
    type t_a10 is array (0 to 1) of unsigned(9 downto 0);
    type t_a8  is array (0 to 1) of unsigned(7 downto 0);
    type t_a12 is array (0 to 1) of unsigned(11 downto 0);
    type t_s9  is array (0 to 1) of signed(8 downto 0);
    type t_q24 is array (0 to 1) of std_logic_vector(23 downto 0);
    signal w_ad, w_wa : t_a10 := (others => (others => '0'));
    signal w_q, w_wd : t_q24 := (others => (others => '0'));
    signal w_e, w13_a, w13_b, w13_s, w14_a, w14_b, w14_s, w14_h, w15_a, w15_b, w15_s, w16_a, w16_b, w16_s, w17_a, w17_b, w17_s : t_a8 := (others => (others => '0'));
    signal w14_p  : t_a12 := (others => (others => '0'));
    signal w16_d  : t_s9 := (others => (others => '0'));
    signal w14_g  : std_logic_vector(1 downto 0) := "00";
    signal w_c2q, w_c3q : std_logic_vector(23 downto 0) := (others => '0');

    -- the level direction
    signal z_pb   : std_logic;                                       -- the second clock of a step
    signal z_bd, z_bl, z_gt : std_logic := '0';
    signal z_a, z_b, z_ar, z_bh, z_hf : unsigned(7 downto 0) := (others => '0');
    signal z_pl, z_ph : unsigned(9 downto 0) := (others => '0');
    signal z_m    : unsigned(3 downto 0) := (others => '0');
    signal z_n    : unsigned(8 downto 0) := (others => '0');
    signal z_w    : signed(12 downto 0) := (others => '0');
    signal z_f    : unsigned(10 downto 0) := (others => '0');
    signal z_h    : unsigned(9 downto 0) := (others => '0');

    -- the processor's numbers
    signal r_v2, r_v3 : signed(15 downto 0) := (others => '0');      -- the columns' step at the top line
    signal r_dv, r_du : unsigned(11 downto 0) := (others => '0');    -- its change a line (direction 2, 3)
    signal r_h1, r_h2, r_h3 : unsigned(9 downto 0) := (others => '0');
    signal r_v1   : signed(12 downto 0) := (others => '0');          -- the level strokes: lines a step at the left border, 1/2048
    signal r_dw   : unsigned(8 downto 0) := (others => '0');
    signal r_kc   : unsigned(7 downto 0) := to_unsigned(60, 8);      -- fading a line
    signal r_kr   : unsigned(7 downto 0) := to_unsigned(90, 8);      -- and a level step
    signal r_pr   : unsigned(4 downto 0) := to_unsigned(12, 5);      -- pressure
    signal r_th   : unsigned(3 downto 0) := to_unsigned(7, 4);       -- edges count from here on
    signal r_sh   : unsigned(4 downto 0) := to_unsigned(14, 5);      -- shading
    signal r_sk   : unsigned(5 downto 0) := to_unsigned(20, 6);      -- its colour
    signal r_k6   : unsigned(5 downto 0) := to_unsigned(32, 6);      -- the camera's share

    -- the page
    signal i_g : unsigned(3 downto 0) := (others => '0');
    signal i_x    : unsigned(4 downto 0) := (others => '0');
    signal i1_s, i1_m : unsigned(8 downto 0) := (others => '0');
    signal i1_x, i1_1, i2_s, i5_s, i6_q, i7_q, i8_q, i9_q, i10_q : unsigned(7 downto 0) := (others => '0');
    signal i1_d   : std_logic := '0';
    signal i2_i   : unsigned(9 downto 0) := (others => '0');
    signal i2_d : unsigned(1 downto 0) := "00";
    signal i3_i   : unsigned(8 downto 0) := (others => '0');
    signal i3_l   : unsigned(9 downto 0) := (others => '0');
    signal i3_h, i4_l : unsigned(10 downto 0) := (others => '0');
    signal i4_h   : unsigned(11 downto 0) := (others => '0');
    signal i4_s   : unsigned(12 downto 0) := (others => '0');
    signal i5_i   : unsigned(9 downto 0) := (others => '0');
    signal i6_l   : unsigned(11 downto 0) := (others => '0');
    signal i6_h   : unsigned(13 downto 0) := (others => '0');
    signal i7_i   : unsigned(10 downto 0) := (others => '0');
    signal i8_a, i10_x : unsigned(7 downto 0) := (others => '0');
    type t_h4 is array (0 to 3) of unsigned(9 downto 0);
    signal i11_h  : t_h4 := (others => (others => '0'));
    signal i11_cl, i11_ch : unsigned(10 downto 0) := (others => '0');
    signal i12_l, i12_h : unsigned(11 downto 0) := (others => '0');
    signal i12_c, i13_c, i13_l, i14_l, i15_l, i15_b, i16_y, i17_y, i18_y : unsigned(7 downto 0) := (others => '0');
    signal i15_f  : unsigned(6 downto 0) := (others => '0');
    signal i_td   : t_n2 := (others => "00");
    signal i15_a : signed(7 downto 0) := (others => '0');
    type t_g4 is array (0 to 3) of signed(9 downto 0);
    signal i16_h  : t_g4 := (others => (others => '0'));
    signal i17_l, i17_h : signed(12 downto 0) := (others => '0');
    signal i18_c  : signed(9 downto 0) := (others => '0');
    signal s_ey   : unsigned(9 downto 0) := (others => '0');
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');

    -- the processor
    signal c_on   : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(C_PMA - 1 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ax, c_ra : unsigned(C_PMA - 1 downto 0);
    signal c_xr   : std_logic_vector(4 downto 0) := (others => '0');
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal c_ng   : std_logic;
    signal x_x, x_fc, x_par : std_logic;
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s
    signal s_kv   : unsigned(5 downto 0);

    -- output
    signal s_oy0, s_oy1, s_oy2 : unsigned(9 downto 0) := (others => '0');
    type t_o10 is array (71 to 75) of unsigned(9 downto 0);
    signal s_oyf  : t_o10 := (others => (others => '0'));
    type t_oc is array (0 to 1) of signed(9 downto 0);
    type t_oa is array (0 to 1) of signed(11 downto 0);
    type t_ob is array (0 to 1) of signed(12 downto 0);
    type t_od is array (0 to 1) of signed(13 downto 0);
    type t_o4 is array (1 to 4) of t_ob;
    signal s_oc   : t_oc;
    signal s_o1, s_o2 : t_oc := (others => (others => '0'));
    signal s_oa, s_oa1, s_oa2 : t_oa := (others => (others => '0'));
    signal s_ob   : t_ob := (others => (others => '0'));
    signal s_obd  : t_o4 := (others => (others => (others => '0')));
    signal s_od   : t_od := (others => (others => '0'));
    type t_of is array (68 to 70) of std_logic_vector(0 to 1);
    signal s_of   : t_of := (others => "00");                        -- the line's first pixel (for Cr also the second, the first one with a Cr of its own) is there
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
                when 0 | 4      => s_vc <= "11"; s_vstep <= "100";     -- 480
                when 8 | 12     => s_vc <= "10"; s_vstep <= "100";     -- 576
                when 5 | 6 | 14 => s_vc <= "01"; s_vstep <= "011";     -- 720p
                when others     => s_vc <= "00"; s_vstep <= "010";     -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is
                when 11 | 3 | 9 | 7 | 13 | 15 => s_slow <= '1';                -- 24 .. 30 fields a second
                when others                   => s_slow <= '0';
            end case;
            s_g2 <= '0'; s_g3 <= '0'; s_hl <= '0'; s_av2 <= '1'; s_av4 <= '0';
            case to_integer(unsigned(s_tid)) is                                -- eighths of a unit from line to line; two pixels in eighths of a line
                when 0          => k_dl <= to_unsigned(36, 6); s_rr <= to_unsigned(7, 5);  s_hl <= '1'; s_av4 <= '1'; s_av2 <= '0';
                when 4          => k_dl <= to_unsigned(18, 6); s_rr <= to_unsigned(14, 5);
                when 8          => k_dl <= to_unsigned(30, 6); s_rr <= to_unsigned(9, 5);  s_hl <= '1'; s_av4 <= '1'; s_av2 <= '0';
                when 12         => k_dl <= to_unsigned(15, 6); s_rr <= to_unsigned(17, 5);
                when 5 | 6 | 14 => k_dl <= to_unsigned(12, 6); s_rr <= to_unsigned(16, 5); s_g3 <= '1';
                when 1 | 2 | 10 => k_dl <= to_unsigned(16, 6); s_rr <= to_unsigned(8, 5);  s_hl <= '1';
                when others     => k_dl <= to_unsigned(8, 6);  s_rr <= to_unsigned(16, 5); s_g2 <= '1'; s_av2 <= '0';
            end case;
            s_sd <= s_vc(1);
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
    -- Input latch, field start, switches, counters
    ---------------------------------------------------------------------------
    p_in : process(clk)
        variable v_k : std_logic_vector(9 downto 0);
    begin
        if rising_edge(clk) then
            -- light: one stage less than it takes to make the avid; after the line's last pixel it stays. Colour: one of the two kinds a pixel (s_par: Cr)
            if data_in.avid = '1' then
                s1_y <= unsigned(data_in.y);
            end if;
            s_par <= not s_par or g_go;
            s1_cd <= s1_c;
            if data_in.avid = '0' then                 -- (after the last pixel the last two go on by turns)
                s1_c <= s1_cd;
            elsif s_par = '0' then                     -- the hardware carries Cr on u and Cb on v
                s1_c <= signed((not data_in.v(9)) & data_in.v(8 downto 2));
            else
                s1_c <= signed((not data_in.u(9)) & data_in.u(8 downto 2));
            end if;
            s1_p  <= s_par;
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
            s3_av <= g_avid;
            l_go  <= g_avid and not s3_av;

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
                v_k  := registers_in(4);                                      -- K5: a new pencil from 8 counts inside its zone on (the ends of the travel count)
                if (v_k(6 downto 3) /= "0000" and v_k(6 downto 3) /= "1111") or v_k(9 downto 3) = "0000000" or v_k(9 downto 3) = "1111111" then
                    s_set <= unsigned(v_k(9 downto 7));
                end if;
            end if;

            if g_avid = '1' and s3_av = '0' then
                s_x <= (others => '0');
            else
                s_x <= s_x + 1;
            end if;
            s_cs <= s_sd or not s_x(0);                                       -- a column's step: every pixel at SD, every second one at HD
            s_wp <= s_wp + 1;
        end if;
    end process;
    s_brd <= s_sw(2);

    ---------------------------------------------------------------------------
    -- The picture that is drawn: the camera over Osc's lights, or Osc's lights over an empty page (S11); K6 is the share. Light 0 .. 153, colour by turns.
    ---------------------------------------------------------------------------
    p_blend : process(clk)
        variable v_y : signed(8 downto 0);
    begin
        if rising_edge(clk) then
            -- 3
            v_y := signed('0' & s1_y(9 downto 2)) - 16;
            if v_y(8) = '1' then
                v_y := (others => '0');
            end if;
            if s_sw(4) = '1' then
                b3_m  <= s4_oy and "11100000";                                 -- (in steps: something to draw a line along)
                b3_b  <= to_unsigned(150, 8);
                b3_bc <= (others => '0');
                if s1_p = '0' then b3_mc <= s4_ou; else b3_mc <= s4_ov; end if;
            else
                b3_m  <= unsigned(v_y(7 downto 0));
                b3_b  <= s4_oy and "11100000";
                b3_mc <= s1_c;
                if s1_p = '0' then b3_bc <= s4_ou; else b3_bc <= s4_ov; end if;
            end if;
            -- 4
            b4_d  <= signed('0' & b3_m) - signed('0' & b3_b);
            b4_dc <= resize(b3_mc, 9) - resize(b3_bc, 9);
            b4_b  <= b3_b;  b4_bc <= b3_bc;
            -- 5
            b5_h  <= resize(f_mul(b4_d, r_k6(5 downto 3)), 13);  b5_l  <= resize(f_mul(b4_d, r_k6(2 downto 0)), 13);
            b5_hc <= resize(f_mul(b4_dc, r_k6(5 downto 3)), 13); b5_lc <= resize(f_mul(b4_dc, r_k6(2 downto 0)), 13);
            b5_b  <= b4_b;  b5_bc <= b4_bc;
            -- 6: the difference x share / 32
            b6_s  <= resize(shift_right(b5_h + resize(shift_right(b5_l, 3), 13), 2), 10);
            b6_sc <= resize(shift_right(b5_hc + resize(shift_right(b5_lc, 3), 13), 2), 10);
            b6_b  <= b5_b;  b6_bc <= b5_bc;
            -- 7
            b7_y  <= b6_s + resize(signed('0' & b6_b), 10);
            b7_c  <= b6_sc + resize(b6_bc, 10);
            -- 8
            if b7_y(9) = '1' then
                b8_y <= (others => '0');
            elsif b7_y(8 downto 0) > 153 then
                b8_y <= to_unsigned(153, 8);
            else
                b8_y <= unsigned(b7_y(7 downto 0));
            end if;
            b8_c <= b7_c(7 downto 0);
            b_av <= b_av(7 downto 4) & s3_av;
        end if;
    end process;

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
                    v_v := signed(resize(o_r, 10)) + resize(o_a8, 10) + 31;       -- (1 .. 223)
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
    -- The rings. r_r1: light and avid of stage 8 for the columns (SD 18 pixels later: its columns take half the time); r_r2: light and colour again, for the
    -- shading; r_r4: the colour once more, for its columns, later; r_r3: avid and syncs, out at C_E - 1 (syncs C_E - 2).
    ---------------------------------------------------------------------------
    p_rng : process(clk)
    begin
        if rising_edge(clk) then
            r_r1(to_integer(s_wp)) <= "0000000" & b_av(8) & std_logic_vector(b8_y);
            r_r2(to_integer(s_wp)) <= std_logic_vector(b8_c) & std_logic_vector(b8_y);
            r_r4(to_integer(s_wp)) <= x"00" & std_logic_vector(b8_c);
            r_r3(to_integer(s_wp)) <= x"000" & '0' & s3_av & s2_vs & s2_hs;
            if s_sd = '1' then
                s_a1 <= s_wp - 20;
                s_a2 <= s_wp - 31;
                s_a4 <= s_wp - 46;
            else
                s_a1 <= s_wp - 2;
                s_a2 <= s_wp - 24;
                s_a4 <= s_wp - 42;
            end if;
            s_a3  <= s_wp - (C_K3 - 1);
            s_r1q <= r_r1(to_integer(s_a1));
            s_r2q <= r_r2(to_integer(s_a2));
            s_r3q <= r_r3(to_integer(s_a3));
            s_r4q <= r_r4(to_integer(s_a4));
            l_q   <= unsigned(s_r1q(7 downto 0));
            l_av  <= s_r1q(8);
            l_d   <= l_q;
            t_y   <= unsigned(s_r2q(7 downto 0));
            t_yd  <= t_y;
            t_c   <= signed(s_r2q(15 downto 8));
            t_cd  <= t_c;
            x_c   <= signed(s_r4q(7 downto 0));
            x_cd  <= x_c;
            p_av(C_LAT - 1 downto C_E) <= p_av(C_LAT - 2 downto C_E - 1);
            p_hs(C_LAT - 1 downto C_E - 1) <= p_hs(C_LAT - 2 downto C_E - 2);
            p_vs(C_LAT - 1 downto C_E - 1) <= p_vs(C_LAT - 2 downto C_E - 2);
        end if;
    end process;
    p_av(C_E - 1) <= s_r3q(2);
    p_vs(C_E - 2) <= s_r3q(1);
    p_hs(C_E - 2) <= s_r3q(0);

    ---------------------------------------------------------------------------
    -- The paper's grain: 16 new bits a clock (x^31 + x^3 + 1), started from the line's own word, so it stands still. The words come from another recurrence.
    ---------------------------------------------------------------------------
    p_nse : process(clk)
    begin
        if rising_edge(clk) then
            if s_fld = '1' then
                n_l <= "1011001110001011010010111010001";
            elsif l_go = '1' then
                n_l <= (n_l(10 downto 0) xor n_l(23 downto 13)) & n_l(30 downto 11);
            end if;
            if l_go = '1' then
                n_r <= n_l;
            else
                n_r <= (n_r(15 downto 0) xor n_r(18 downto 3)) & n_r(30 downto 16);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- From line to line: how far the columns have come (their step goes up and down in a triangle wave: bent strokes), the squares
    ---------------------------------------------------------------------------
    p_lin : process(clk)
        variable v_g : unsigned(9 downto 0);
        variable v_w : std_logic;
    begin
        if rising_edge(clk) then
            l_s2 <= signed(l_p2(15 downto 11)) - l_o2;
            l_s3 <= signed(l_p3(15 downto 11)) - l_o3;
            if s_fld = '1' then
                l_f1 <= '1';
            elsif l_go = '1' then
                l_f1  <= '0';
                l_top <= l_f1;
                if l_f1 = '1' then
                    k_d  <= (others => '0');
                    l_v2 <= r_v2;  l_v3 <= r_v3;
                    l_h2 <= r_h2;  l_h3 <= r_h3;
                    l_p2 <= (others => '0');
                    l_p3 <= (others => '0');
                    l_gy <= (others => '0');
                    l_gw <= '0';
                    l_gl <= '0';
                else
                    k_d  <= k_d + k_dl;
                    l_o2 <= signed(l_p2(15 downto 11));
                    l_o3 <= signed(l_p3(15 downto 11));
                    l_p2 <= l_p2 + unsigned(resize(l_v2, 21));
                    l_p3 <= l_p3 + unsigned(resize(l_v3, 21));
                    l_h2 <= l_h2 + k_dl;
                    l_h3 <= l_h3 + k_dl + k_dl(5 downto 2);                    -- (a shorter wave than the other's: 102 units, not 128)
                    if l_h2(9) = '0' then
                        l_v2 <= l_v2 + signed(resize(r_dv, 16));
                    else
                        l_v2 <= l_v2 - signed(resize(r_dv, 16));
                    end if;
                    if l_h3(9) = '0' then
                        l_v3 <= l_v3 + signed(resize(r_du, 16));
                    else
                        l_v3 <= l_v3 - signed(resize(r_du, 16));
                    end if;
                    v_g := resize(l_gy, 10) + k_dl;
                    v_w := '0';
                    if v_g >= 432 then
                        v_g := v_g - 432;
                        v_w := '1';
                    end if;
                    l_gy <= v_g(8 downto 0);
                    l_gw <= v_w;
                    l_gl <= v_w or (l_gw and not s_sd and not k_dl(4));       -- two lines at 1080p and 720p
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Columns. c0 .. c3: the light with the two lines above; c4 .. c8: the slopes; c9 .. e_: how strong an edge of each direction there is. One column a step;
    -- the number is the step. a_on(k): there is a column in step k.
    ---------------------------------------------------------------------------
    p_ln : process(clk)
    begin
        if rising_edge(clk) then
            if s_cs = '1' then
                s_lnq <= r_ln(to_integer(c_la));
            end if;
        end if;
    end process;
    p_lw : process(clk)
    begin
        if rising_edge(clk) then
            if s_cs = '1' and c_lw = '1' then
                r_ln(to_integer(c_wa)) <= c_wd;
            end if;
        end if;
    end process;

    p_col : process(clk)
        variable v_a : unsigned(8 downto 0);
        variable v_h1, v_h2 : unsigned(7 downto 0);
        variable v_s : signed(10 downto 0);
        variable v_z : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            if s_cs = '1' then
                a_on <= a_on(33 downto 0) & l_av;
                -- 0
                if s_sd = '1' then v_h1 := l_q; else v_h1 := l_d; end if;
                v_a  := resize(l_q, 9) + resize(v_h1, 9);
                c0_y <= v_a(8 downto 1);
                if l_av = '1' and a_on(0) = '0' then                          -- (it runs on after the line: the last columns are still on their way)
                    c_la <= (others => '0');
                else
                    c_la <= c_la + 1;
                end if;
                -- 1, 2
                c1_y <= c0_y;
                c2_y <= c1_y;
                if l_top = '1' then
                    c2_1 <= c1_y;
                    c2_2 <= c1_y;
                else
                    c2_1 <= unsigned(s_lnq(15 downto 8));
                    c2_2 <= unsigned(s_lnq(7 downto 0));
                end if;
                -- 3
                c3_d <= signed('0' & c2_y) - signed('0' & c2_2);
                c3_u <= resize(c2_y, 9) + resize(c2_2, 9);
                c3_1 <= c2_1;
                c_wd <= std_logic_vector(c2_y) & std_logic_vector(c2_1);
                c_wa <= c_la - 2;
                c_lw <= a_on(2);
                -- 4, 5, 6
                c4_t <= resize(c3_u, 10) + resize(c3_1 & '0', 10);
                c4_d <= c3_d;
                c5_t <= c4_t;  c6_t <= c5_t;
                c5_d <= c4_d;  c6_d <= c5_d;
                c6_o <= resize(c4_d, 10) + resize(c6_d, 10);
                c6_m <= c5_d;
                c6_x <= signed('0' & c4_t) - signed('0' & c6_t);
                -- 7
                v_s  := resize(c6_o, 11) + resize(c6_m & '0', 11);
                c7_y <= v_s(10 downto 2);
                c7_x <= c6_x(10 downto 2);
                -- 8: a unit up and down like a unit across
                v_z  := (others => '0');
                if s_g2 = '1' then
                    v_z := resize(c7_y, 10);
                elsif s_g3 = '1' then
                    v_z := resize(shift_right(c7_y, 1), 10);
                end if;
                if s_av4 = '1' then                                           -- (480i, 576i: two lines are nine units)
                    c8_g <= resize(shift_right(c7_y, 1), 10);
                else
                    c8_g <= resize(c7_y, 10) + v_z;
                end if;
                c8_x <= c7_x;
                -- 9
                -- (x + x/8: the top bit is the carry alone, the sign taken twice cancels; written so because one net on two
                --  inputs of one cell can stall the router)
                c9_u <= (c8_x and to_signed(255, 9)) + (shift_right(c8_x, 3) and to_signed(255, 9));
                c9_s <= c8_g + resize(c8_x, 10);
                c9_b <= c8_g - resize(shift_right(c8_x, 1), 10);
                c9_g <= c8_g;
                c9_x <= c8_x;
                c9_h <= '0' & (c8_x(8 downto 1) xor (7 downto 0 => c8_x(8)));
                -- 10
                fa_1 <= (not c9_g) - resize(c9_h, 10);
                fa_2 <= shift_right(c9_g, 2) - resize(c9_u, 10);
                fb_2 <= c9_b;
                fa_3 <= c9_s - resize(shift_right(c9_x, 2), 10);
                fb_3 <= resize(c9_u, 10);
                -- 11
                fm_1 <= fa_1;
                if fa_2 < fb_2 then fm_2 <= fa_2; else fm_2 <= fb_2; end if;
                if fa_3 < fb_3 then fm_3 <= fa_3; else fm_3 <= fb_3; end if;
                -- 12
                ft_1 <= fm_1 - resize(signed('0' & r_th), 10);
                ft_2 <= fm_2 - resize(signed('0' & r_th), 10);
                ft_3 <= fm_3 - resize(signed('0' & r_th), 10);
                -- 13 (nothing in the first and last column, nothing on green)
                e_1  <= f_ink(ft_1, k_12 or not a_on(11) or not a_on(13));
                e_2  <= f_ink(ft_2, k_12 or not a_on(11) or not a_on(13));
                e_3  <= f_ink(ft_3, k_12 or not a_on(11) or not a_on(13));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Green (S10), the shading's light against the grain, the fading of the strokes in whole numbers
    ---------------------------------------------------------------------------
    p_key : process(clk)
        variable v_a : unsigned(8 downto 0);
        variable v_h : unsigned(7 downto 0);
        variable v_c : signed(8 downto 0);
        variable v_t : unsigned(8 downto 0);
        variable v_m : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            if s_cs = '1' then
                -- 11
                if s_sd = '1' then v_h := t_y; else v_h := t_yd; end if;
                v_a  := resize(t_y, 9) + resize(v_h, 9);
                t_11 <= v_a(8 downto 1);
                v_c  := resize(t_c, 9) + resize(t_cd, 9);
                k_11 <= '0';
                if v_c < -18 then
                    k_11 <= s_sw(3);
                end if;
                -- 12
                k_12 <= k_11;
                v_t  := resize(t_11, 9) + resize(t_11(7 downto 1), 9) + 26;
                if k_11 = '1' then
                    t_12 <= (others => '1');
                else
                    t_12 <= v_t(7 downto 0);
                end if;
                -- 13
                on_13 <= '0';
                if t_12 > unsigned(n_r(30 downto 23)) then
                    on_13 <= '1';
                end if;
                v_m  := r_kc + unsigned(n_r(18 downto 15));
                m_13 <= v_m(7 downto 4);
            end if;
        end if;
    end process;
    -- the first line, and the columns that come in at the sides, have nothing above them (stage 12)
    p_new : process(clk)
    begin
        if rising_edge(clk) then
            if s_cs = '1' then
                f_t <= f_t + 1;
                if a_on(11) = '1' and a_on(12) = '0' then
                    f_t  <= (others => '0');
                    f_zl <= '1';
                elsif f_t = 7 then
                    f_zl <= '0';
                end if;
                if a_on(11) = '1' and a_on(3) = '0' and a_on(4) = '1' then
                    f_t  <= to_signed(-8, 5);
                    f_zr <= '1';
                elsif a_on(11) = '0' then
                    f_zr <= '0';
                end if;
            end if;
        end if;
    end process;
    f_13(0) <= '1' when l_top = '1' or (f_zl = '1' and f_t < l_s2) or (f_zr = '1' and l_s2(4) = '1' and f_t >= l_s2) else '0';
    f_13(1) <= '1' when l_top = '1' or (f_zl = '1' and f_t < l_s3) or (f_zr = '1' and l_s3(4) = '1' and f_t >= l_s3) else '0';

    ---------------------------------------------------------------------------
    -- The two steep directions. The column of a line at i has the address i - (how far the columns have come): a (ink, landing), b (ink, rounded), s (shade).
    -- a: half way up to an edge's strength at once, else a little down (a x m / 64, m thrown between two whole numbers); b and s are averages down the column.
    ---------------------------------------------------------------------------
    p_c2r : process(clk)
    begin
        if rising_edge(clk) then
            if s_cs = '1' then
                w_c2q <= r_c2(to_integer(w_ad(0)));
            end if;
        end if;
    end process;
    p_c2w : process(clk)
    begin
        if rising_edge(clk) then
            if s_cs = '1' and a_on(17) = '1' then
                r_c2(to_integer(w_wa(0))) <= w_wd(0);
            end if;
        end if;
    end process;
    p_c3r : process(clk)
    begin
        if rising_edge(clk) then
            if s_cs = '1' then
                w_c3q <= r_c3(to_integer(w_ad(1)));
            end if;
        end if;
    end process;
    p_c3w : process(clk)
    begin
        if rising_edge(clk) then
            if s_cs = '1' and a_on(17) = '1' then
                r_c3(to_integer(w_wa(1))) <= w_wd(1);
            end if;
        end if;
    end process;
    w_q(0) <= w_c2q;  w_q(1) <= w_c3q;
    w_e(0) <= e_2;    w_e(1) <= e_3;

    p_dir : process(clk)
        type t_r6 is array (0 to 1) of unsigned(5 downto 0);
        type t_r4 is array (0 to 1) of unsigned(3 downto 0);
        type t_r2 is array (0 to 1) of unsigned(1 downto 0);
        variable v_r6 : t_r6;
        variable v_r4 : t_r4;
        variable v_r2 : t_r2;
        variable v_h  : unsigned(8 downto 0);
        variable v_x  : unsigned(13 downto 0);
        variable v_p  : unsigned(12 downto 0);
        variable v_dv : std_logic_vector(10 downto 0);
        variable v_db : signed(10 downto 0);
        variable v_o  : std_logic;
        variable v_sv : std_logic_vector(13 downto 0);
        variable v_dw : std_logic_vector(11 downto 0);
        variable v_s  : signed(13 downto 0);
        variable v_bv : unsigned(10 downto 0);
        variable v_b  : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            v_r6 := (unsigned(n_r(20 downto 15)), unsigned(n_r(26 downto 21)));
            v_r4 := (unsigned(n_r(18 downto 15)), unsigned(n_r(22 downto 19)));
            v_r2 := (unsigned(n_r(28 downto 27)), unsigned(n_r(30 downto 29)));
            if s_cs = '1' then
                -- 11
                if a_on(10) = '1' and a_on(11) = '0' then
                    w_ad(0) <= not l_p2(20 downto 11);
                    w_ad(1) <= not l_p3(20 downto 11);
                else
                    w_ad(0) <= w_ad(0) + 1;
                    w_ad(1) <= w_ad(1) + 1;
                end if;
                for d in 0 to 1 loop
                    -- 13
                    if f_13(d) = '1' then
                        w13_a(d) <= (others => '0');
                        w13_b(d) <= (others => '0');
                        w13_s(d) <= t_12;
                    else
                        w13_a(d) <= unsigned(w_q(d)(23 downto 16));
                        w13_b(d) <= unsigned(w_q(d)(15 downto 8));
                        w13_s(d) <= unsigned(w_q(d)(7 downto 0));
                    end if;
                    -- 14
                    v_h := resize(w13_a(d), 9) + resize(w_e(d), 9) + 1;
                    w14_h(d) <= v_h(8 downto 1);
                    w14_g(d) <= '0';
                    if w_e(d) > w13_a(d) then
                        w14_g(d) <= '1';
                    end if;
                    w14_p(d) <= resize(f_x2(w13_a(d), std_logic_vector(m_13(1 downto 0))), 12) + (f_x2(w13_a(d), std_logic_vector(m_13(3 downto 2))) & "00");
                    w14_a(d) <= w13_a(d);
                    w14_b(d) <= w13_b(d);
                    v_o := not on_13;                                         -- 255 - s, or -s
                    if s_av4 = '1' then
                        v_dv := v_o & std_logic_vector(not w13_s(d)) & v_o & v_o;
                    elsif s_av2 = '1' then
                        v_dv := v_o & v_o & std_logic_vector(not w13_s(d)) & v_o;
                    else
                        v_dv := v_o & v_o & v_o & std_logic_vector(not w13_s(d));
                    end if;
                    v_sv := '0' & std_logic_vector(w13_s(d)) & std_logic_vector(v_r4(d)) & '1';
                    v_dw := v_dv & v_o;
                    v_s  := signed(v_sv) + signed(v_dw);
                    w14_s(d) <= unsigned(v_s(12 downto 5));
                    -- 15
                    if s_sd = '1' then v_p := w14_p(d) & '0'; else v_p := '0' & w14_p(d); end if;
                    v_x := (w14_a(d) & v_r6(d)) - v_p;
                    if w14_g(d) = '1' then
                        w15_a(d) <= w14_h(d);
                    else
                        w15_a(d) <= v_x(13 downto 6);
                    end if;
                    w15_b(d) <= w14_b(d);
                    w15_s(d) <= w14_s(d);
                    -- 16
                    w16_d(d) <= signed('0' & w15_a(d)) - signed('0' & w15_b(d));
                    w16_a(d) <= w15_a(d);
                    w16_b(d) <= w15_b(d);
                    w16_s(d) <= w15_s(d);
                    -- 17
                    v_db := resize(w16_d(d), 11);
                    if s_av4 = '1' then
                        v_db := shift_left(v_db, 2);
                    elsif s_av2 = '1' then
                        v_db := shift_left(v_db, 1);
                    end if;
                    v_bv := '0' & w16_b(d) & v_r2(d);
                    v_b  := signed(v_bv) + v_db;
                    w17_b(d) <= unsigned(v_b(9 downto 2));
                    w17_a(d) <= w16_a(d);
                    w17_s(d) <= w16_s(d);
                    w_wa(d)  <= w_ad(d) - 5;
                end loop;
            end if;
        end if;
    end process;
    w_wd(0) <= std_logic_vector(w17_a(0)) & std_logic_vector(w17_b(0)) & std_logic_vector(w17_s(0));
    w_wd(1) <= std_logic_vector(w17_a(1)) & std_logic_vector(w17_b(1)) & std_logic_vector(w17_s(1));

    ---------------------------------------------------------------------------
    -- The nearly level direction: along the line, two pixels a step, two clocks a step. Where its lean has gathered a line, the ink goes on in the line below:
    -- it is left in r_lv for that line, and what the line above has left there is taken up. That happens at most every second step.
    ---------------------------------------------------------------------------
    p_lvr : process(clk)
    begin
        if rising_edge(clk) then
            s_lvq <= r_lv(to_integer(z_n));
        end if;
    end process;
    p_lvw : process(clk)
    begin
        if rising_edge(clk) then
            if z_pb = '1' and z_bd = '1' then
                r_lv(to_integer(z_n)) <= std_logic_vector(z_a) & std_logic_vector(z_b);
            end if;
        end if;
    end process;
    z_pb <= s_cs when s_sd = '0' else not c_la(0);

    p_lev : process(clk)
        variable v_i, v_j : unsigned(7 downto 0);
        variable v_s : unsigned(8 downto 0);
        variable v_x : unsigned(13 downto 0);
        variable v_t : unsigned(7 downto 0);
        variable v_c : unsigned(9 downto 0);
        variable v_g : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            if z_pb = '0' then
                -- first clock: how far to the edge's strength, how much fades; the rounded ink of the step before
                if z_bd = '0' then
                    v_i := z_a;
                elsif l_top = '1' then
                    v_i := (others => '0');
                else
                    v_i := unsigned(s_lvq(15 downto 8));
                end if;
                z_ar <= v_i;
                z_gt <= '0';
                if e_1 > v_i then
                    z_gt <= '1';
                end if;
                v_s  := resize(v_i, 9) + resize(e_1, 9) + 1;
                z_hf <= v_s(8 downto 1);
                z_pl <= f_x2(v_i, std_logic_vector(z_m(1 downto 0)));
                z_ph <= f_x2(v_i, std_logic_vector(z_m(3 downto 2)));
                if z_bl = '1' then v_j := z_bh; else v_j := z_b; end if;
                v_s  := resize(z_a, 9) + resize(v_j, 9) + 1;
                z_b  <= v_s(8 downto 1);
                if l_top = '1' then
                    z_bh <= (others => '0');
                else
                    z_bh <= unsigned(s_lvq(7 downto 0));
                end if;
            else
                -- second clock
                v_x := (z_ar & unsigned(n_r(28 downto 23))) - (resize(z_pl, 12) + (z_ph & "00"));
                if z_gt = '1' then
                    z_a <= z_hf;
                else
                    z_a <= v_x(13 downto 6);
                end if;
                v_t  := r_kr + unsigned(n_r(22 downto 19));
                z_m  <= v_t(7 downto 4);
                z_bl <= z_bd;
                if z_bd = '1' then
                    z_n <= z_n + 1;
                end if;
                -- the lean, never backwards, at most half a line a step
                v_c := unsigned(z_w(9 downto 0));
                if z_w(12) = '1' then
                    v_c := (others => '0');
                elsif z_w(11 downto 10) /= "00" or (s_hl = '1' and z_w(9) = '1') then
                    v_c := (9 => not s_hl, others => '1');
                end if;
                v_g  := resize(z_f, 12) + v_c;
                z_f  <= v_g(10 downto 0);
                z_bd <= v_g(11);
                if z_h(9) = '0' then
                    z_w <= z_w + signed(resize(r_dw, 13));
                else
                    z_w <= z_w - signed(resize(r_dw, 13));
                end if;
                z_h <= z_h + (s_vstep & "000");
            end if;
            if a_on(13) = '0' and a_on(17) = '0' then                          -- before the line
                z_a  <= (others => '0');
                z_b  <= (others => '0');
                z_n  <= (others => '0');
                z_f  <= (others => '0');
                z_bd <= '0';
                z_bl <= '0';
                z_w  <= r_v1;
                z_h  <= r_h1;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The colours, averaged down direction 3's columns, two columns together, Cb and Cr by turns. This runs 6 columns
    -- (12 at SD) behind the ink, so that the page gets it on time.
    ---------------------------------------------------------------------------
    p_uvr : process(clk)
    begin
        if rising_edge(clk) then
            if s_cs = '1' then
                s_uvq <= r_uv(to_integer(u_ra));
            end if;
        end if;
    end process;
    p_uvw : process(clk)
    begin
        if rising_edge(clk) then
            if s_cs = '1' and u_we = '1' then
                r_uv(to_integer(u_wa)) <= u_wd;
            end if;
        end if;
    end process;

    u_ad <= w_ad(1) - 12 when s_sd = '1' else w_ad(1) - 6;

    p_clr : process(clk)
        variable v_c : signed(8 downto 0);
        variable v_p : signed(7 downto 0);
        variable v_d : signed(10 downto 0);
        variable v_v : std_logic_vector(11 downto 0);
        variable v_s : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            if s_cs = '1' then
                -- the pair's address (its first column goes by), its colours two steps later
                if c_la(0) = '1' then
                    u_ra <= u_ad(9 downto 1);
                    u_f  <= s_uvq;
                end if;
                -- what comes in: Cb with the first column, Cr with the second; none where green is left out
                if (s_sd or not c_la(0)) = '1' then c_12 <= x_c; else c_12 <= x_cd; end if;
                v_c := resize(x_c, 9) + resize(x_cd, 9);
                if v_c < -18 and s_sw(3) = '1' then
                    c_12 <= (others => '0');
                end if;
                -- the difference (nothing from above in the first line and near the sides)
                if s_sd = '1' then
                    u_fc <= l_top or not a_on(17) or not a_on(33);
                    u_on <= a_on(27);
                else
                    u_fc <= l_top or not a_on(15) or not a_on(23);
                    u_on <= a_on(21);
                end if;
                u15_o <= c_la(0);                                             -- Cr
                if c_la(0) = '0' then v_p := signed(u_f(15 downto 8)); else v_p := signed(u_f(7 downto 0)); end if;
                if u_fc = '1' then
                    u15_p <= c_12;
                    u15_d <= (others => '0');
                else
                    u15_p <= v_p;
                    u15_d <= resize(c_12, 9) - resize(v_p, 9);
                end if;
                -- the new average
                v_d := resize(u15_d, 11);
                if s_av4 = '1' then
                    v_d := shift_left(v_d, 2);
                elsif s_av2 = '1' then
                    v_d := shift_left(v_d, 1);
                end if;
                v_v   := std_logic_vector(u15_p) & n_r(26 downto 23);
                v_s   := resize(signed(v_v), 13) + resize(v_d, 13);
                u16_n <= v_s(11 downto 4);
                u16_o <= u15_o;
                -- both together
                u_we <= '0';
                if u16_o = '0' then
                    u_cb <= u16_n;
                else
                    u_wd <= std_logic_vector(u_cb) & std_logic_vector(u16_n);
                    u_wa <= u_ra - 2;
                    u_we <= u_on;
                    u_pu <= u_cb;
                    u_pv <= u16_n;
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The page, a pixel a clock (i1 = the clock after step 17). Ink of the three directions together, x pressure, x the paper's grain, -> light by the table;
    -- x the shading; the squares; Paper or Board; the pencils' colours: a colour x how dark the place is.
    ---------------------------------------------------------------------------
    p_cu : process(clk)
    begin
        if rising_edge(clk) then
            s_cuq <= r_cu(to_integer(i8_a));
        end if;
    end process;

    p_pix : process(clk)
        variable v_s : unsigned(7 downto 0);
        variable v_m : unsigned(9 downto 0);
        variable v_p : unsigned(13 downto 0);
        variable v_g : unsigned(4 downto 0);
        variable v_u : unsigned(13 downto 0);
        variable v_l : unsigned(11 downto 0);
        variable v_n : unsigned(7 downto 0);
        variable v_x, v_y : unsigned(7 downto 0);
        variable v_t : unsigned(9 downto 0);
        variable v_o : unsigned(7 downto 0);
        variable v_c : signed(7 downto 0);
        variable v_i : natural range 0 to 31;
        variable v_q : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            if s_cs = '1' then
                i_g <= unsigned(n_r(20 downto 17));
                if a_on(17) = '0' then                                       -- (outside the line: so that the first upright is 24 units in)
                    i_x <= to_unsigned(8, 5);
                    if s_sd = '1' then i_x <= to_unsigned(1, 5); end if;
                    if s_g3 = '1' then i_x <= to_unsigned(3, 5); end if;
                elsif (s_g3 = '1' and i_x = 17) or i_x = 26 then             -- 54 units
                    i_x <= (others => '0');
                else
                    i_x <= i_x + 1;
                end if;
            end if;

            -- 1
            i1_s <= resize(w17_b(0), 9) + resize(w17_b(1), 9);
            i1_1 <= z_b;
            if w17_b(0) >= w17_b(1) then
                i1_x <= w17_b(0);  i1_d <= '0';
            else
                i1_x <= w17_b(1);  i1_d <= '1';
            end if;
            i1_m <= resize(w17_s(0), 9) + resize(w17_s(1), 9);
            -- 2: which direction's pencil
            i2_i <= resize(i1_s, 10) + resize(i1_1, 10);
            if i1_x >= i1_1 then
                i2_d <= '1' & i1_d;
            else
                i2_d <= "01";
            end if;
            if s_brd = '1' then i2_s <= i1_m(8 downto 1); else i2_s <= not i1_m(8 downto 1); end if;
            -- 3
            if i2_i(9) = '1' then i3_i <= (others => '1'); else i3_i <= i2_i(8 downto 0); end if;
            i3_l <= f_x2(i2_s, std_logic_vector(r_sh(1 downto 0)));
            i3_h <= f_mulu(i2_s, r_sh(4 downto 2));
            -- 4
            i4_l <= f_x2(i3_i, std_logic_vector(r_pr(1 downto 0)));
            i4_h <= f_mulu(i3_i, r_pr(4 downto 2));
            i4_s <= resize(i3_l, 13) + (i3_h & "00");
            -- 5: the shading's part, 255 at most
            v_u  := resize(i4_l, 14) + (i4_h & "00");
            i5_i <= v_u(13 downto 4);
            if s_brd = '1' then
                i5_s <= "0" & i4_s(12 downto 6);
            elsif i4_s(12) = '1' then
                i5_s <= (others => '1');
            else
                i5_s <= i4_s(11 downto 4);
            end if;
            -- 6: x (9 .. 24) / 16; the light the shading leaves
            v_g  := resize(i_g, 5) + 9;
            i6_l <= f_x2(i5_i, '0' & v_g(0));
            i6_h <= f_mulu(i5_i, v_g(4 downto 1));
            i6_q <= (not i5_s) + i5_s(7 downto 3);
            i7_q <= i6_q;  i8_q <= i7_q;  i9_q <= i8_q;  i10_q <= i9_q;
            -- 7
            v_p  := resize(i6_l(11 downto 1), 14) + i6_h;
            i7_i <= v_p(13 downto 3);
            -- 8, 9, 10
            if i7_i(10 downto 8) /= "000" then
                i8_a <= (others => '1');
            else
                i8_a <= i7_i(7 downto 0);
            end if;
            i10_x <= unsigned(s_cuq);
            -- 11, 12, 13: the light
            for k in 0 to 3 loop
                i11_h(k) <= f_x2(i10_x, std_logic_vector(i10_q(2 * k + 1 downto 2 * k)));
            end loop;
            i12_l <= resize(i11_h(0), 12) + (i11_h(1) & "00");
            i12_h <= resize(i11_h(2), 12) + (i11_h(3) & "00");
            v_l   := i12_h + resize(i12_l(11 downto 4), 12);
            i13_l <= v_l(11 downto 4);
            -- and what is left of the scene's own colour
            i11_cl <= f_mulu(i10_x, r_sk(2 downto 0));
            i11_ch <= f_mulu(i10_x, r_sk(5 downto 3));
            v_l    := resize(i11_cl(10 downto 3), 12) + i11_ch;
            if v_l(11 downto 10) /= "00" then i12_c <= (others => '1'); else i12_c <= v_l(9 downto 2); end if;
            -- 14: the squares
            v_n := (others => '0');
            if (l_gl = '1' or i_x = 0) and s_sw(1) = '0' then
                if s_brd = '1' then v_n := "000" & i13_l(7 downto 3); else v_n := "00" & i13_l(7 downto 2); end if;
            end if;
            i14_l <= i13_l - v_n;
            -- 15: how dark; pencils that never get quite black
            i15_b <= not i14_l;
            if s_set = 0 and s_brd = '0' then
                i15_b <= i13_c;
            end if;
            i13_c <= i12_c;
            i15_l <= i14_l;
            v_x := (others => '0');
            v_y := (others => '0');
            if s_brd = '0' then
                if s_set = 1 or s_set(2 downto 1) = "11" then v_x := "000" & not i14_l(7 downto 3); end if;       -- eighths: 0 1 2 2 2 2 3 3
                if s_set(2 downto 1) /= "00" then v_y := "00" & not i14_l(7 downto 2); end if;
            else
                i15_l <= not i14_l;
            end if;
            i15_f <= resize(v_x + v_y, 7);
            -- 16, 17, 18
            i16_y <= i15_l + i15_f;
            i17_y <= i16_y;
            i18_y <= i17_y;

            -- the colour
            i_td(3)  <= i2_d;
            if i2_i <= 70 then i_td(3) <= "00"; end if;
            i_td(4 to 14) <= i_td(3 to 13);                                  -- Cb and Cr by turns, one each a column at HD
            v_i := to_integer(s_set & i_td(14));
            if s_x(0) = '0' then v_c := u_pu; else v_c := u_pv; end if;
            if s_set = 0 then
                i15_a <= v_c;
            elsif s_set = 7 then                                              -- three times as strong, 110 at most
                v_o := unsigned((not v_c(7)) & std_logic_vector(v_c(6 downto 0)));       -- (counted from -128 on: 3 x 128 = 384 is nothing)
                v_t := resize(v_o, 10) + resize(v_o & '0', 10);
                if v_t > 494 then
                    i15_a <= to_signed(110, 8);
                elsif v_t < 274 then
                    i15_a <= to_signed(-110, 8);
                else
                    i15_a <= signed((not (v_t(8) and v_t(7))) & std_logic_vector(v_t(6 downto 0)));
                end if;
            elsif s_x(0) = '0' then
                i15_a <= to_signed(C_TB(v_i), 8);
            else
                i15_a <= to_signed(C_TR(v_i), 8);
            end if;
            for k in 0 to 3 loop
                i16_h(k) <= f_mul(i15_a, i15_b(2 * k + 1 downto 2 * k));
            end loop;
            i17_l <= resize(i16_h(0), 13) + resize(i16_h(1) & "00", 13);
            i17_h <= resize(i16_h(2), 13) + resize(i16_h(3) & "00", 13);
            v_q   := i17_h + resize(shift_right(i17_l, 4), 13);
            i18_c <= resize(shift_right(v_q, 2), 10);
            -- 19
            s_ey <= i18_y & i18_y(7 downto 6);
            if s_x(0) = '0' then
                s_eu <= i18_c + to_signed(C_PB(to_integer(s_set)), 10);
            else
                s_ev <= i18_c + to_signed(C_PR(to_integer(s_set)), 10);
            end if;
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- The processor. Three clocks an instruction: address of the instruction, instruction = address of the number, number; it is used in the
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
    c_ax(8 downto 5) <= unsigned(s_pmq(8 downto 5));                      -- (the same out of the instruction that is just coming in)
    c_ax(4 downto 2) <= unsigned(s_pmq(4 downto 2) or (c_xr(4 downto 2) and (4 downto 2 => s_pmq(11) and s_pmq(10))));
    c_ax(1) <= s_pmq(1) or (s_pmq(11) and c_xr(1));
    c_ax(0) <= s_pmq(0) or (s_pmq(10) and c_xr(0));
    c_ng    <= c_ir(13) and not c_ir(15) and not c_ir(14);                -- sub
    c_ra    <= c_ax when c_ph(0) = '1' else c_pc;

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
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 10     => c_in <= std_logic_vector(c_a(15 downto 0));
                when 11     => c_in <= std_logic_vector(s_kv) & "00" & x"00";
                when 12     => c_in <= "00" & std_logic_vector(k_dl) & x"00";
                when 13     => c_in <= '0' & std_logic_vector(s_rr) & "00" & x"00";
                when 14     => c_in <= "00" & s_sd & (not s_sd) & (not s_sd and s_vc(0)) & "000" & x"00";
                when 15     => if s_sd = '1' then c_in <= x"0" & "000" & std_logic_vector(k_dl) & "000"; else c_in <= x"0" & "00" & std_logic_vector(k_dl) & "0000"; end if;
                when 16     => c_in <= s_sw(0) & "000" & x"000";
                when others => c_in <= (others => '0');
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

    -- what it hands out (.out): the index register, the time, and a number for the place the index register names
    x_x   <= c_ow and c_ir(8) and c_ir(4);
    x_fc  <= c_ow and c_ir(8) and c_ir(1);
    x_par <= c_ow and c_ir(8) and c_ir(0);

    s_kv  <= to_unsigned(8, 6) when s_g3 = '1' else k_dl;                 -- (720p: a column is three units)

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if x_x  = '1' then c_xr <= std_logic_vector(c_a(4 downto 0)); end if;
            if x_fc = '1' then s_fc <= unsigned(c_a(12 downto 0)); end if;
            if x_par = '1' then
                case to_integer(unsigned(c_xr)) is
                    when 0      => r_v2 <= c_a(15 downto 0);
                    when 1      => r_v3 <= c_a(15 downto 0);
                    when 2      => r_dv <= unsigned(c_a(11 downto 0));
                    when 3      => r_h2 <= unsigned(c_a(9 downto 0));
                    when 4      => r_h3 <= unsigned(c_a(9 downto 0));
                    when 5      => r_v1 <= c_a(12 downto 0);
                    when 6      => r_dw <= unsigned(c_a(8 downto 0));
                    when 7      => r_h1 <= unsigned(c_a(9 downto 0));
                    when 8      => r_kc <= unsigned(c_a(7 downto 0));
                    when 9      => r_kr <= unsigned(c_a(7 downto 0));
                    when 10     => r_pr <= unsigned(c_a(4 downto 0));
                    when 11     => r_th <= unsigned(c_a(3 downto 0));
                    when 12     => r_sh <= unsigned(c_a(4 downto 0));
                    when 13     => r_sk <= unsigned(c_a(5 downto 0));
                    when 14     => r_k6 <= unsigned(c_a(5 downto 0));
                    when 15     => r_du <= unsigned(c_a(11 downto 0));
                    when others => null;
                end case;
            end if;
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- Output: luma x 11/16 of the range (white 767), [1 2 1] / 4; colour [1 2 2 2 2 2 2 2 1] / 16 at HD (HD HDMI shows thick bars where strong colours change from
    -- pixel to pixel), [1 2 1] / 4 at SD, where a pixel is two units; black / neutral outside the line. Beyond the line's ends its last pixels go on.
    ---------------------------------------------------------------------------
    s_of(68) <= (p_av(C_E) and not p_av(C_E + 1)) & (p_av(C_E) and not p_av(C_E + 2));
    s_oc(0)  <= s_od(0)(13 downto 4);
    s_oc(1)  <= s_od(1)(13 downto 4);

    p_out : process(clk)
        variable v_y  : unsigned(13 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_x, v_1, v_2 : signed(9 downto 0);
        variable v_m, v_n, v_a : signed(11 downto 0);
        variable v_g, v_h, v_b : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            -- light: C_E + 1
            if p_av(C_E) = '1' then                                       -- (outside the line the last pixel stays)
                v_y   := resize(s_ey, 14) + resize(s_ey & '0', 14) + resize(s_ey & "000", 14);
                s_oy0 <= v_y(13 downto 4);
            end if;
            -- C_E + 3
            s_oy1 <= s_oy0;
            v_s   := resize(s_oy0, 12) + resize(s_oy1 & '0', 12) + resize(s_oy2, 12) + 2;
            s_oyf(71) <= v_s(11 downto 2);
            if p_av(C_E + 2) = '0' then                                   -- the first pixel is its own neighbour on the left, as the last is on the right
                s_oy2 <= s_oy0;
            else
                s_oy2 <= s_oy1;
            end if;
            s_oyf(72 to 75) <= s_oyf(71 to 74);

            -- colour: [1 2 1], then a pixel and the second one before it, then a pixel and the fourth one before it
            s_of(69) <= s_of(68);
            s_of(70) <= s_of(69);
            for c in 0 to 1 loop
                if p_av(C_E) = '0' then                                   -- (outside the line the last colour stays)
                    v_x := s_o1(c);
                elsif c = 0 then
                    v_x := s_eu;
                else
                    v_x := s_ev;
                end if;
                v_1 := s_o1(c);
                v_2 := s_o2(c);
                if s_of(68)(c) = '1' then
                    v_1 := v_x;
                    v_2 := v_x;
                end if;
                s_o1(c) <= v_x;
                s_o2(c) <= v_1;
                s_oa(c) <= resize(v_x, 12) + resize(v_1 & '0', 12) + resize(v_2, 12) + 2;
                -- C_E + 2
                v_m := s_oa1(c);
                v_n := s_oa2(c);
                if s_of(69)(c) = '1' then
                    v_m := s_oa(c);
                    v_n := s_oa(c);
                end if;
                s_oa1(c) <= s_oa(c);
                s_oa2(c) <= v_m;
                v_a := s_oa(c);
                if s_sd = '1' then
                    v_a := v_m;
                    v_n := v_m;
                end if;
                s_ob(c) <= resize(v_a, 13) + resize(v_n, 13);
                -- C_E + 3
                v_g := s_obd(2)(c);
                v_h := s_obd(4)(c);
                s_obd(1)(c) <= s_ob(c);
                s_obd(2)(c) <= s_obd(1)(c);
                s_obd(3)(c) <= s_obd(2)(c);
                s_obd(4)(c) <= s_obd(3)(c);
                if s_of(70)(c) = '1' then
                    v_g := s_ob(c);
                    v_h := s_ob(c);
                    s_obd(2)(c) <= s_ob(c);
                    s_obd(3)(c) <= s_ob(c);
                    s_obd(4)(c) <= s_ob(c);
                end if;
                v_b := s_ob(c);
                if s_sd = '1' then
                    v_b := v_g;
                    v_h := v_g;
                end if;
                s_od(c) <= resize(v_b, 14) + resize(v_h, 14);
            end loop;

            -- C_LAT (inside the program U is Cb and V is Cr; the hardware has them the other way round)
            if p_av(C_LAT - 1) = '1' then
                s_out.y <= std_logic_vector(s_oyf(75) + 64);
                s_out.u <= (not s_oc(1)(9)) & std_logic_vector(s_oc(1)(8 downto 0));
                s_out.v <= (not s_oc(0)(9)) & std_logic_vector(s_oc(0)(8 downto 0));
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
