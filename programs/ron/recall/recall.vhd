-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Recall
-- Author:              czartroniks
--
-- The dark parts of the scene are holes, and in them stands the scene of a moment ago: smaller, as a flat shape in one colour, with its own dark
-- parts open onto the moment before that, and so on into the depth. Every moment goes slowly back, from hole to hole, and changes its colour.
--
-- How it works: the scene's light goes into a map of 80 x 45 cells, one field old and smooth. The mean of every two by two cells of it is
-- kept in a ring of eight small pictures (40 x 23 cells, four bits each, in eight block RAM): two are "now" in turn, one written while the
-- other, whole, is read (so no reader ever meets the writing); the other six are moments. Nothing is ever copied: when a moment is to be
-- kept the two move on by one small picture (the oldest moment's), and the one just filled stays behind as the newest moment.
-- A layer is one small picture read at a place of its own (shifted, turned, shrunk, folded back at its borders), solid where it is above a line:
-- layer n reads the n-th moment back, behind the sixth the oldest again. Between two keepings every layer goes one step back; at the keeping
-- the moments move on by one layer, so nothing jumps. The newest moment grows from its lights behind the live picture.
-- While four lines are drawn the blocks of 4 x 4 pixels in the row below them are worked out: layer after layer, from front to back, walks along
-- the row, one look a clock. A block keeps the first layer that covers it or has its edge in it (distance and direction of the edge, or height,
-- and the slope) and the next one that covers it behind that; of several edges in one block the one nearest to its middle.
-- At a pixel the block's edge is a straight line, sharp to an eighth of a pixel, and the height goes on along its slope: so outlines are clean
-- and the shading is smooth. In front of it all stands the live picture, cut out by its own light and the map's together.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch (U / V swapped here: inside, U is Cb and V is Cr), source, field start s_fld, counters
--   p_osc     the built-in picture for S11 = Osc: three smooth travelling waves, clipped into soft coloured lights
--   p_rlv     a ring in block RAM carries picture, avid and syncs to the last stages
--   p_cam     K6: the picture fades to the program's own
--   p_cell    the cell clock, and the two lines counted down the screen: one for the cells coming in, one for the map under the live picture
--   p_cap     80 x 45 cells: 8 x 8 samples each
--   p_pas     two passes a row of cells. A: two one-pole steps down (they lag one row), one across. B: one step back across, levels,
--             camera strength, hold; the mean of two rows (in A) and of two cells (in B) goes into the ring
--   p_srv     counts the cells beyond a line, for the automatic levels
--   p_cpu     a tiny processor for everything that happens once a field: knobs, travel, keeping, where every layer lies, which small picture
--             it reads, its colour. Its program is in
--             this file, in the lines that start with "--|"; the table r_pm below them is made from those lines
--   p_ctl     the layers' steps: start of the row, step a block, then the walk
--   p_plc     the place of a look: folded, in cells
--   p_ev1     height and slopes between four cells; looks lie a quarter of a cell to either side in turn, and a running mean 1 2 1 along
--             the row takes the creases off the cells
--   p_ev2     distance and direction of the edge, in logarithms
--   p_win     which layer a block keeps
--   p_red     the map for the next line comes through the same looks, a column at a time
--   p_walk    the map along the line, straight between two columns
--   p_pix     the block at the pixel: cover of the edge, height, shading
--   p_col     colours of the front layer and the one behind it
--   p_key     where the live picture covers the layers
--   p_mix     layer over layer, the live picture over both
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it; "eN" = a look N clocks after the walk stood at its place.
--
-- Every fifth or ninth clock or so a look belongs to somebody else (p_cell): the map's old value for the hold, the column for the next line.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture recall of program_top is

    constant C_P   : natural := 25;            -- the stage of l_y
    constant C_E   : natural := 28;            -- the last stage of the picture
    constant C_LAT : natural := C_E + 4;       -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)
    constant C_PB  : natural := 8;             -- bits of the map as it is read
    constant C_MB  : natural := 4;             -- bits of a cell as the ring keeps it
    constant C_SB  : natural := 3;             -- bits of a slot's number: 2 ** C_SB small pictures in the ring
    constant C_WB  : natural := 6;             -- bits of the weights between two cells
    constant C_BC  : unsigned(5 downto 0) := to_unsigned(48, 6);           -- the step of the smoothing, x 64
    constant C_BV  : unsigned(5 downto 0) := to_unsigned(42, 6);           -- the step of the two states down: they lag 2 (64 / step - 1) rows, one row
    constant C_RO  : unsigned(21 downto 0) := to_unsigned(512, 22);             -- how many rows further down the map is read for the live picture, 6.16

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

    -- b + a x g, as wide as b
    function f_mac(b, a : signed; g : unsigned) return signed is
        constant n : natural := b'length;
        constant m : natural := g'length;
        variable bb : signed(n - 1 downto 0);
        variable gg : unsigned(m - 1 downto 0);
    begin
        bb := b;
        gg := g;
        for k in 0 to m - 1 loop
            if gg(k) = '1' then
                bb(n - 1 downto k) := bb(n - 1 downto k) + resize(a, n - k);
            end if;
        end loop;
        return bb;
    end function;

    -- an unsigned number with a zero in front, as a signed one
    function f_s(u : unsigned) return signed is
        variable v : unsigned(u'length downto 0);
    begin
        v := '0' & u;
        return signed(v);
    end function;

    -- a cell of the ring as eight bits: the middle of its step
    function f_pd(m : std_logic_vector(C_MB - 1 downto 0)) return std_logic_vector is
        variable r : std_logic_vector(7 downto 0) := "00001000";
    begin
        if C_MB = 8 then
            r := m(C_MB - 1 downto C_MB - 8);
        else
            r := (others => '0');
            r(7 downto 8 - C_MB) := m;
            r(7 - C_MB) := '1';
        end if;
        return r;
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

    -- the place of a cell in one of the map's four banks (24 half rows of 40 half columns): columns 32 .. 39 lie behind row 23
    function f_bk(n : unsigned(3 downto 0); m : unsigned(4 downto 0)) return unsigned is
        variable r : unsigned(7 downto 0);
    begin
        if m(4) = '1' then
            r := "11" & n & m(1 downto 0);
        else
            r := n & m(3 downto 0);
        end if;
        return r;
    end function;

    -- a logarithm in two steps. 1: two bits of the exponent and the number shifted up accordingly
    function f_n1(x : unsigned(15 downto 0)) return unsigned is
        variable a : unsigned(11 downto 0);
        variable e, f : std_logic;
        variable b : unsigned(7 downto 0);
        variable r : unsigned(9 downto 0);
    begin
        if x(15 downto 8) /= 0 then
            e := '1'; a := x(15 downto 4);
        else
            e := '0'; a := x(7 downto 0) & "0000";
        end if;
        if a(11 downto 8) /= 0 then
            f := '1'; b := a(11 downto 4);
        else
            f := '0'; b := a(7 downto 0);
        end if;
        r := e & f & b;
        return r;
    end function;

    -- 2: the other two and four bits of the mantissa: 16 x log2(x), a straight line between the powers of two (0 for 0)
    function f_n2(y : unsigned(9 downto 0)) return unsigned is
        variable a : unsigned(5 downto 0);
        variable e, f : std_logic;
        variable m : unsigned(3 downto 0);
        variable r : unsigned(7 downto 0);
    begin
        if y(7 downto 6) /= 0 then
            e := '1'; a := y(7 downto 2);
        else
            e := '0'; a := y(5 downto 0);
        end if;
        f := a(5);
        if f = '1' then
            m := a(4 downto 1);
        else
            m := a(3 downto 0);
        end if;
        r := y(9 downto 8) & e & f & m;
        return r;
    end function;

    -- a slope's direction and length from its two parts' logarithms (x less y, 4 an octave): the angle from the x axis, 64 all round,
    -- and how much longer it is than its longer part, 16 an octave
    function f_an(i : unsigned(4 downto 0)) return unsigned is
        type t_a is array (0 to 31) of natural range 0 to 16;
        constant a : t_a := (8, 7, 6, 5, 4, 4, 3, 3, 2, 2, 2, 1, 1, 1, 1, 0, 16, 15, 15, 15, 15, 14, 14, 14, 13, 13, 12, 12, 11, 10, 9, 9);
    begin
        return to_unsigned(a(to_integer(i)), 5);
    end function;
    function f_hy(i : unsigned(4 downto 0)) return unsigned is
        type t_a is array (0 to 31) of natural range 0 to 7;
        constant a : t_a := (7, 6, 4, 3, 2, 2, 1, 1, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 2, 2, 3, 4, 5, 7);
    begin
        return to_unsigned(a(to_integer(i)), 3);
    end function;

    -- 8 x the size of a cosine, 64 all round (a sine: 16 further on)
    function f_c8(d : unsigned(4 downto 0)) return unsigned is
        type t_c is array (0 to 31) of natural range 0 to 8;
        constant c : t_c := (8, 8, 8, 8, 7, 7, 7, 6, 6, 5, 4, 4, 3, 2, 2, 1, 0, 1, 2, 2, 3, 4, 4, 5, 6, 6, 7, 7, 7, 8, 8, 8);
    begin
        return to_unsigned(c(to_integer(d)), 4);
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_r32  is array (0 to 255)  of std_logic_vector(31 downto 0);
    type t_bank is array (0 to 2 ** (C_SB + 8) - 1) of std_logic_vector(C_MB - 1 downto 0);
    type t_w8   is array (0 to 511)  of std_logic_vector(7 downto 0);
    type t_w16  is array (0 to 511)  of std_logic_vector(15 downto 0);
    constant C_PMA : natural := 10;                                                      -- the processor's memory: 2 ** C_PMA words
    type t_pm   is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    signal r_lv  : t_r32  := (others => (others => '0'));   -- the live picture, avid and syncs
    signal r_ca  : t_r16  := (others => (others => '0'));   -- a cell row's running sums; the two states of the steps down (f_th)
    signal r_cb  : t_r16  := (others => (others => '0'));   -- the map on this line and the next, two banks of 80; the row between the passes (f_th)
    signal r_m0, r_m1, r_m2, r_m3 : t_bank := (others => (others => '0'));               -- the ring: slot & even / odd row, even / odd column (f_bk)
    signal r_lt  : t_r16  := (others => x"E000");           -- the layers: ten words each, two banks
    signal r_cl  : t_r16  := (others => (others => '0'));   -- their colours, two banks
    signal r_dl  : t_r16  := (others => (others => '0'));   -- a delay of six clocks for three things
    signal r_fa0, r_fa1 : t_w8  := (others => x"F0");       -- two rows of blocks. In front: layer 4, edge 1, slope's octave 3
    signal r_fb0, r_fb1 : t_w16 := (others => (others => '0'));                          -- its direction 6, slope's rest 2, height or distance 8
    signal r_bk0, r_bk1 : t_w8  := (others => x"F0");       -- behind it: layer 4, height 4 (none: how far off the edge is)

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536;  shr n;  jmp, jn (a < 0), jp (a >= 0);  <name an input, >name an output;
    --   &name an address, @name a jump to it as a number
    --
    --| .in  k1 0
    --| .in  k2 1
    --| .in  k3 2
    --| .in  p12 3
    --| .in  k4 4
    --| .in  k5 5
    --| .in  k6 6
    --| .in  n 8                 ; cells counted beyond the line, 0 .. 512
    --| .in  cls 9               ; 0 = 1080 lines, 1 = 720, 2 = 576, 3 = 480
    --| .in  ft 10               ; sixtieths of a second in a field: 1 or 2
    --| .in  s10 12              ; negative = on
    --| .in  il 13
    --| .in  s8 14
    --| .in  s9 15
    --| .out x 8 4
    --| .out thr 8 3
    --| .out low 8 2
    --| .out g 8 1
    --| .out ta 8 0              ; tables: back to their first words
    --| .out tw 7 4              ; a word for the layers' table
    --| .out tp 7 3              ; a word of two bytes: ty's and this one's low byte
    --| .out ty 7 2
    --| .out tc 7 1              ; a word for the colours' table: ty's byte and this one's high byte
    --| .out fc 7 0
    --| .out cam 6 4
    --| .out nc 6 3
    --| .out sa 6 2              ; shade at the edge (128 = 1), bit 0: in steps
    --| .out sc 6 1              ; how fast it rises, bit 15: heights are counted twice as fine
    --| .out kt 6 0              ; where the live picture ends
    --| .out cx 5 4
    --| .out cy 5 3
    --| .out ws 5 2               ; the small picture that is written
    --| .out wr 5 1               ; the one that is read as now
    --|
    --|         jmp  start
    --|
    --| .data
    --| .align 4
    --| h:      3936, 14720, 14720, 17024          ; K1 K2 K3 P12, held
    --| h5:     13094, 0, 32736, 0                 ; K4 K5 K6
    --| e:      3936, 14720, 14720, 17024          ; K1 K2 K3 P12, gliding
    --| st:     512, 512, 512, 512
    --| kxu:    34953, 52429, 46603, 46603         ; steps of the grid of blocks: 1080, 720, 576, 480 lines
    --| kxv:    31068, 46603, 31068, 31068
    --| kyu:    17476, 26214, 21845, 26214
    --| kyv:    15534, 23302, 14564, 17476
    --| gxu:    68, 102, 182, 182                  ; the first block's middle, from the corner
    --| gxv:    61, 91, 121, 121
    --| gyu:    68, 102, 171, 205
    --| gyv:    61, 91, 114, 137
    --| hxv:    16#E38E#, 16#E38E#, 16#AAAB#, 16#AAAB#
    --| hyu:    16#9000#, 16#9000#, 16#C000#, 16#C000#
    --| tg:     4096, 4096
    --| us:     4096, 4096
    --| r:      23000, 23000
    --| y:      5836, 5836
    --| kn:     12554, -8215, 24349                ; the colours' corners, light, Cb, Cr: red, yellow, green, cyan, blue, magenta
    --|         29480, -24344, 3960
    --|         20858, -16129, -20389
    --|         24145, 8215, -24349
    --|         7219, 24344, -3960
    --|         15841, 16129, 20389
    --|         12554, -8215, 24349
    --| kbo:    30674, -4250, 2522                 ; bone, and where it goes
    --|         10438, -8385, 20977
    --| kic:    31111, 17, -3925                   ; ice
    --|         6863, 10633, -8267
    --| kre:    12270, -3886, 24691                ; two inks
    --| kwh:    32767, 0, 0
    --| ph:     0
    --| fc:     0
    --| xv:     0
    --| t:      0
    --| u:      0
    --| v:      0
    --| th:     0
    --| tth:    0
    --| kk:     0
    --| fl:     0                                  ; the travel, 32768 = one layer; it goes down
    --| bn:     6                                  ; after power-up: moments still to be kept at once, so that the ring is full
    --| bc:     20                                 ; fields until the next of them
    --| w:      0                                  ; the first of the two small pictures that are now in turn (its low bits); the moments are w - 1 .. w - 6
    --| pp:     0                                  ; which of the two is being written
    --| wp:     0                                  ; its number
    --| tk:     0                                  ; 1 in the run that keeps a moment
    --| sl:     0                                  ; the one a layer reads
    --| par:    1
    --| pl:     0
    --| p1:     13735                              ; the place all shrinks to, on its way: where it is 40 s after the stills' clock began
    --| p2:     -18730
    --| s1:     0
    --| c1:     0
    --| csu:    0
    --| csv:    0
    --| gu:     0
    --| gv:     0
    --| hu:     0
    --| hv:     0
    --| ku:     0
    --| kv:     0
    --| ls:     0
    --| tw:     0
    --| ll:     0
    --| an:     0
    --| i:      0
    --| cu:     0
    --| cv:     0
    --| f:      0
    --| mm:     0
    --| sn:     0
    --| cs:     0
    --| wc:     0
    --| ws:     0
    --| bb:     0
    --| fd:     0
    --| fn:     0
    --| hue:    0
    --| be:     0
    --| sp:     0
    --| sx:     0
    --| ka:     0
    --| ff:     0
    --| akn:    &kn
    --| abo:    &kbo
    --| aic:    &kic
    --| are:    &kre
    --| awh:    &kwh
    --| r1:     @b1
    --| r2:     @b2
    --| r3:     @b3
    --| r4:     @b4
    --| zero:   0
    --| mone:   -1
    --| one:    1
    --| two:    2
    --| three:  3
    --| c7:     7
    --| twelve: 12
    --| c34:    34
    --| c41:    41
    --| c64:    64
    --| c128:   128
    --| c256:   256
    --| c512:   512
    --| c585:   585
    --| c600:   600
    --| c1202:  1202
    --| c655:   655
    --| c1024:  1024
    --| c1339:  1339
    --| c2048:  2048
    --| c2731:  2731
    --| c2826:  2826
    --| c3264:  3264
    --| c4096:  4096
    --| c4588:  4588
    --| c4672:  4672
    --| c5632:  5632
    --| c5916:  5916
    --| c6553:  6553
    --| c7373:  7373
    --| c7864:  7864
    --| c7878:  7878
    --| c8184:  8184
    --| c8191:  8191
    --| c8192:  8192
    --| c8193:  8193
    --| c9175:  9175
    --| c9830:  9830
    --| c10240: 10240
    --| c11246: 11246
    --| c12985: 12985
    --| c16384: 16384
    --| c21176: 21176
    --| c21500: 21500
    --| c21522: 21522
    --| c23593: 23593
    --| c24576: 24576
    --| c24581: 24581
    --| c25395: 25395
    --| c25579: 25579
    --| c26214: 26214
    --| cmax:   25952
    --| c28087: 28087
    --| c28836: 28836
    --| c29233: 29233
    --| c32745: 32745
    --| c7fff:  16#7FFF#
    --| c60948: 60948
    --| cE000:  16#E000#
    --| .code
    --|
    --| ; sine of a (65536 a turn), 32768 = 1; it goes back through sret
    --| sin:    st   sp
    --|         ld   sp
    --|         jp   sin1
    --|         ld   mone
    --|         sub  sp
    --| sin1:   st   sx
    --|         sub  c16384
    --|         jn   sin2
    --|         ld   c7fff
    --|         sub  sx
    --|         st   sx
    --| sin2:   ld   c7fff
    --|         sub  sx
    --|         st   t
    --|         ld   sx
    --|         add  sx
    --|         st   u
    --|         add  u
    --|         mul  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   u
    --|         mul  c7373
    --|         add  c25395
    --|         st   t
    --|         ld   u
    --|         mul  t
    --|         st   t
    --|         ld   sp
    --|         jp   sin3
    --|         ld   zero
    --|         sub  t
    --|         jmp  sret
    --| sin3:   ld   t
    --| sret:   jmp  sret
    --|
    --| ; a layer's colour: between the corners at ka and ka + 3, ff of the way; x fd
    --| col:    ld   zero
    --|         st   xv
    --| col1:   ld   ka
    --|         add  xv
    --|         st   ia
    --|         add  three
    --|         st   ib
    --| ib:     ld   kn
    --|         st   u
    --| ia:     ld   kn
    --|         st   v
    --|         ld   u
    --|         sub  v
    --|         st   u
    --|         ld   ff
    --|         mul  u
    --|         add  v
    --|         st   v
    --|         ld   fd
    --|         add  fd
    --|         mul  v
    --|         st   t
    --|         ld   xv
    --|         sub  one
    --|         jp   col2
    --|         ld   t                   ; light, x 11/16
    --|         shr  1
    --|         add  t
    --|         shr  2
    --|         add  t
    --|         st   >ty
    --|         jmp  col3
    --| col2:   ld   t                   ; Cb, Cr
    --|         st   >tc
    --| col3:   ld   xv
    --|         add  one
    --|         st   xv
    --|         sub  three
    --|         jn   col1
    --|         jmp  next
    --|
    --| ; time in sixtieths of a second
    --| start:  ld   fc
    --|         add  <ft
    --|         st   fc
    --|         st   >fc
    --|
    --| ; knobs, 32 a count: a held one follows once it is 4 or more counts away. K1 K2 K3 P12 glide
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
    --| hold2:  ld   <k4[x]
    --|         sub  h5[x]
    --|         st   t
    --|         jp   hold3
    --|         ld   zero
    --|         sub  t
    --| hold3:  sub  c128
    --|         jn   hold4
    --|         ld   <k4[x]
    --|         st   h5[x]
    --| hold4:  ld   h[x]
    --|         sub  e[x]
    --|         shr  2
    --|         add  e[x]
    --|         st   e[x]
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
    --|
    --| ; how far the holes are open: th = 0.02 + 0.78 P12, 32768 = 1;  r+1 = 1 - th + 0.02
    --|         ld   e+3
    --|         mul  c25579
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  c655
    --|         st   th
    --|         shr  7
    --|         st   tth
    --|         ld   c32745
    --|         sub  t
    --|         st   r+1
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
    --|         ld   y
    --|         st   >g
    --|         ld   h5+2                ; camera strength in 64 steps, and what is left
    --|         add  c256
    --|         st   >cam
    --|         ld   c7fff
    --|         sub  h5+2
    --|         add  c256
    --|         st   >nc
    --|
    --| ; shading. K3 up to the middle: smooth, from none to full (0.12 at the edge, 1.05 more over the height). Above: in three flat steps
    --| ; (0.25 at the edge), from 60 % on ever closer to the edge
    --|         ld   e+2
    --|         add  e+2
    --|         sub  c7fff
    --|         sub  c600
    --|         jn   shs
    --|         sub  c5916
    --|         jp   sh1
    --|         ld   zero
    --| sh1:    mul  y+1
    --|         st   u
    --|         add  u
    --|         add  y+1
    --|         sub  c21500
    --|         jn   sh2
    --|         ld   zero
    --| sh2:    add  c21500
    --|         st   u
    --|         ld   c8193
    --|         st   >sa
    --|         jmp  sh3
    --| shs:    ld   e+2
    --|         add  e+2
    --|         st   v
    --|         mul  y+1
    --|         st   u
    --|         add  u
    --|         st   u
    --|         ld   v
    --|         mul  c28836
    --|         st   t
    --|         add  t
    --|         st   t
    --|         ld   c7fff
    --|         sub  t
    --|         add  one
    --|         st   >sa
    --|         ld   u                   ; 1.05 over the height, where the steps have 0.75
    --|         mul  c26214
    --|         add  u
    --|         st   u
    --|         sub  c21500
    --|         jn   sh3
    --|         ld   c21500
    --|         st   u
    --| sh3:    ld   u                   ; 4096 x how much light over the whole height / (1 - th + 0.02)
    --|         sub  c8192
    --|         jp   sh4
    --|         ld   u
    --|         add  u
    --|         add  u
    --|         jmp  sh5
    --| sh4:    ld   u
    --|         shr  1
    --|         add  u
    --|         add  c7fff
    --|         add  one
    --| sh5:    st   >sc
    --|
    --| ; where the live picture ends: at th, seen through its own scale (black is 0 or 64, half and half, white 876 more)
    --|         ld   <s8
    --|         jp   kt1
    --|         ld   c7fff
    --|         sub  th
    --|         jmp  kt2
    --| kt1:    ld   th
    --| kt2:    st   kk
    --|         mul  c4672
    --|         sub  c512
    --|         st   t
    --|         ld   h5+2
    --|         add  h5+2
    --|         mul  t
    --|         st   t
    --|         ld   kk
    --|         sub  t
    --|         st   >kt
    --|
    --| ; travel, and the drift of the place all shrinks to (0.19 and 0.23 a second; slower with K4 below a quarter), a sixtieth of a second at a time.
    --| ; The travel goes back: fl falls from one layer to none, K4 x 1.1 times a second. There a moment is kept: the two pictures of now move on by
    --| ; one, and every layer is the one behind it from now on. That can be done only when the first of the two is the whole one (pp = 0);
    --| ; if not, the travel waits this field
    --|         ld   zero
    --|         st   tk
    --|         ld   <ft
    --|         sub  one
    --| trv:    st   xv
    --|         ld   <s9
    --|         jn   trv1
    --|         ld   h5
    --|         mul  c1202
    --|         st   t
    --|         ld   fl
    --|         sub  t
    --|         jn   trv0
    --|         st   fl
    --|         jmp  trv1
    --| trv0:   st   u
    --|         ld   pp
    --|         sub  one
    --|         jp   trv1
    --|         ld   u
    --|         add  c7fff
    --|         add  one
    --|         st   fl
    --|         ld   one                 ; an ink stays with its layer
    --|         sub  par
    --|         st   par
    --|         ld   w
    --|         add  one
    --|         st   w
    --|         ld   one
    --|         st   tk
    --| trv1:   ld   h5
    --|         sub  c8184
    --|         jn   trv2
    --|         ld   zero
    --| trv2:   add  c8184
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   u
    --|         mul  c34
    --|         add  p1
    --|         st   p1
    --|         ld   u
    --|         mul  c41
    --|         add  p2
    --|         st   p2
    --|         ld   xv
    --|         sub  one
    --|         jp   trv
    --|         ld   bn                  ; after power-up the ring is empty: six moments are kept three fields apart, whatever K4 and S9 say
    --|         sub  one
    --|         jn   bt1
    --|         ld   tk
    --|         sub  one
    --|         jp   bt1
    --|         ld   bc
    --|         sub  one
    --|         st   bc
    --|         jp   bt1
    --|         ld   pp
    --|         sub  one
    --|         jp   bt1
    --|         ld   two
    --|         st   bc
    --|         ld   bn
    --|         sub  one
    --|         st   bn
    --|         ld   w
    --|         add  one
    --|         st   w
    --|         ld   one
    --|         st   tk
    --| bt1:    ld   wp                  ; the small pictures for the next field. Read as now: the one written in this field, whole by then
    --|         st   >wr
    --|         st   sl
    --|         ld   tk                  ; written: the other of the two; after a keeping the first of the new two
    --|         sub  one
    --|         jp   bt2
    --|         ld   one
    --|         sub  pp
    --| bt2:    st   pp
    --|         add  w
    --|         st   >ws
    --|         st   wp
    --|
    --|         ld   r1
    --|         st   sret
    --|         ld   p1
    --|         jmp  sin
    --| b1:     st   s1
    --|         ld   r2
    --|         st   sret
    --|         ld   p2
    --|         jmp  sin
    --| b2:     st   c1
    --|         ld   c4096               ; its own scene drifts too
    --|         mul  s1
    --|         add  c10240
    --|         st   >cx
    --|         ld   c2048
    --|         mul  c1
    --|         add  c5632
    --|         st   >cy
    --|
    --| ; from the first block's middle to that place, 512 a unit; units: 128 across the picture, 64 down
    --|         ld   <cls
    --|         st   >x
    --|         ld   c9175
    --|         mul  s1
    --|         add  c16384
    --|         st   csu                 ; 0.5 + 0.14 sin
    --|         add  csu
    --|         add  gxu[x]
    --|         st   gu
    --|         ld   hxv[x]
    --|         mul  csu
    --|         st   t
    --|         add  t
    --|         add  gxv[x]
    --|         st   gv
    --|         ld   c7864
    --|         mul  c1
    --|         add  c16384
    --|         st   u                   ; 0.5 + 0.12 cos
    --|         shr  1
    --|         st   csv
    --|         ld   hyu[x]
    --|         mul  u
    --|         st   t
    --|         add  t
    --|         sub  gyu[x]
    --|         st   hu
    --|         ld   u
    --|         sub  gyv[x]
    --|         st   hv
    --|         ld   kyu[x]
    --|         st   ku
    --|         ld   kyv[x]
    --|         st   kv
    --|         ld   <il
    --|         jp   prog
    --|         ld   hu
    --|         sub  gyu[x]
    --|         st   hu
    --|         ld   hv
    --|         sub  gyv[x]
    --|         st   hv
    --|         ld   ku
    --|         add  ku
    --|         st   ku
    --|         ld   kv
    --|         add  kv
    --|         st   kv
    --| prog:
    --| ; from layer to layer: ls = log2 of the scale (8192 an octave), tw = the turn (65536 all round)
    --|         ld   e
    --|         mul  c3264
    --|         st   t
    --|         ld   c7878
    --|         sub  t
    --|         st   t
    --|         ld   e
    --|         add  e
    --|         mul  t
    --|         add  c1339
    --|         st   ls
    --|         ld   e+1
    --|         sub  c16384
    --|         st   t
    --|         ld   c29233
    --|         mul  t
    --|         st   tw
    --|
    --| ; layer 0, fl of a layer in front of its place
    --|         ld   par
    --|         st   pl
    --|         ld   zero
    --|         st   >ta
    --|         st   i
    --|         ld   fl
    --|         add  fl
    --|         st   ff
    --|         mul  ls
    --|         st   t
    --|         ld   zero                ; ll = log2 of its scale - 2 octaves (8192 = 1 octave)
    --|         sub  t
    --|         sub  c16384
    --|         st   ll
    --|         ld   ff
    --|         mul  tw
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --|         st   an
    --|         ld   ff
    --|         mul  c585
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --|         st   be
    --|         ld   ff
    --|         mul  c2826
    --|         add  c23593
    --|         st   hue
    --|         ld   ff
    --|         mul  c2731
    --|         add  c24581
    --|         st   fn
    --|         ld   mone
    --|         st   bb
    --| ; the nearest one has grown from its lights: its line was up and comes down. Behind the live picture over the first half of the way
    --|         ld   <s10
    --|         jp   nr1
    --|         ld   fl
    --|         add  fl
    --|         sub  c7fff
    --|         jmp  nr2
    --| nr1:    ld   fl
    --|         sub  c9830
    --|         st   t
    --|         jn   nr3
    --|         mul  c28087
    --|         add  t
    --| nr2:    jn   nr3
    --|         st   u
    --|         ld   c7fff
    --|         sub  th
    --|         st   t
    --|         ld   u
    --|         add  u
    --|         mul  t
    --|         add  th
    --|         shr  7
    --|         st   tth
    --| nr3:    ld   <s10
    --|         jp   layer
    --|         jmp  step                ; the live picture stands for layer 0
    --|
    --| layer:  ld   csu                 ; e = whole octaves, f the rest
    --|         st   cu
    --|         ld   csv
    --|         st   cv
    --|         ld   ll
    --| nm:     add  c16384
    --|         jn   nm1
    --|         sub  c24576
    --|         st   t
    --|         ld   cu
    --|         shr  1
    --|         st   cu
    --|         ld   cv
    --|         shr  1
    --|         st   cv
    --|         ld   t
    --|         jmp  nm
    --| nm1:    add  c8192
    --|         st   f
    --|         add  f
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   u
    --|         mul  c11246
    --|         add  c21522
    --|         st   t
    --|         ld   u
    --|         mul  t
    --|         add  c7fff
    --|         add  one
    --|         st   mm                  ; 2 ^ f, 32768 = 1
    --|         ld   r3
    --|         st   sret
    --|         ld   an
    --|         jmp  sin
    --| b3:     st   sn
    --|         ld   r4
    --|         st   sret
    --|         ld   an
    --|         add  c16384
    --|         jmp  sin
    --| b4:     st   cs
    --|         ld   mm
    --|         mul  cs
    --|         st   wc
    --|         ld   mm
    --|         mul  sn
    --|         st   ws
    --|
    --| ; its ten words: scale and line, the first block, a row down, a block on, one not used, scale and line again, the turn and the small picture
    --|         ld   ll
    --|         add  c24576
    --|         st   >ty
    --|         ld   tth
    --|         st   >tp
    --|         ld   gu
    --|         mul  wc
    --|         st   t
    --|         ld   hu
    --|         mul  ws
    --|         add  t
    --|         st   t
    --|         ld   cu
    --|         sub  t
    --|         shr  1
    --|         st   >tw
    --|         ld   hv
    --|         mul  wc
    --|         st   t
    --|         ld   gv
    --|         mul  ws
    --|         add  cv
    --|         sub  t
    --|         shr  1
    --|         st   >tw
    --|         ld   ku
    --|         mul  ws
    --|         st   >tw
    --|         ld   kv
    --|         mul  wc
    --|         st   >tw
    --|         ld   kxu[x]
    --|         mul  wc
    --|         st   >tw
    --|         ld   kxv[x]
    --|         mul  ws
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --|         st   >tw
    --|         ld   zero
    --|         st   >tw
    --|         ld   ll
    --|         add  c24576
    --|         st   >ty
    --|         ld   tth
    --|         st   >tp
    --|         ld   an
    --|         add  c512
    --|         st   >ty
    --|         ld   sl
    --|         st   >tp
    --|
    --| ; its light: 0.93 a layer, down to nothing where its scale passes 24 and at the twelfth
    --|         ld   c12985
    --|         sub  ll
    --|         jn   fa1
    --|         ld   zero
    --| fa1:    st   t
    --|         sub  fn
    --|         jn   fa2
    --|         ld   fn
    --|         jmp  fa3
    --| fa2:    ld   t
    --| fa3:    add  c8191
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         ld   bb
    --|         mul  t
    --|         st   fd
    --|
    --| ; its colour, by K5
    --|         ld   zero
    --|         st   ff
    --|         ld   h5+1
    --|         sub  c6553
    --|         jn   spec
    --|         sub  c6553
    --|         jn   bone
    --|         sub  c6553
    --|         jn   ice
    --|         sub  c6553
    --|         jn   inks
    --| white:  ld   awh
    --|         st   ka
    --|         jmp  col
    --| inks:   ld   pl
    --|         sub  one
    --|         jn   white
    --|         ld   are
    --|         st   ka
    --|         jmp  col
    --| bone:   ld   abo
    --|         jmp  lin1
    --| ice:    ld   aic
    --| lin1:   st   ka
    --|         ld   be
    --|         jp   lin3
    --|         ld   zero
    --| lin3:   sub  c4096
    --|         jn   lin4
    --|         ld   mone
    --| lin4:   add  c4096
    --|         jmp  frac
    --| spec:   ld   akn
    --|         st   ka
    --|         ld   hue
    --|         jp   spec1
    --|         add  c24576
    --| spec1:  sub  c24576
    --|         jp   spec2
    --|         add  c24576
    --| spec2:  sub  c4096
    --|         jn   spec3
    --|         st   t
    --|         ld   ka
    --|         add  three
    --|         st   ka
    --|         ld   t
    --|         jmp  spec2
    --| spec3:  add  c4096
    --| frac:   st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   ff
    --|         jmp  col
    --|
    --| next:   ld   th
    --|         shr  7
    --|         st   tth
    --| step:   ld   i
    --|         sub  one
    --|         jp   step1
    --|         ld   fl                  ; from layer 0 to 1: 0.93 + 0.07 fl
    --|         add  fl
    --|         mul  c4588
    --|         add  c60948
    --|         jmp  step2
    --| step1:  ld   bb
    --|         mul  c4588
    --|         st   t
    --|         ld   bb
    --|         sub  t
    --| step2:  st   bb
    --|         ld   i
    --|         add  one
    --|         st   i
    --|         sub  c7                  ; layer i reads the i-th moment back; behind the sixth the oldest again
    --|         jp   step3
    --|         ld   w
    --|         sub  i
    --|         st   sl
    --| step3:  ld   one
    --|         sub  pl
    --|         st   pl
    --|         ld   an
    --|         add  tw
    --|         st   an
    --|         ld   be
    --|         add  c585
    --|         st   be
    --|         ld   hue
    --|         sub  c2826
    --|         st   hue
    --|         ld   fn
    --|         sub  c2731
    --|         st   fn
    --|         ld   ll
    --|         add  ls
    --|         st   ll
    --|         sub  c21176
    --|         jp   last
    --|         ld   i
    --|         sub  twelve
    --|         jn   layer
    --| last:   ld   cE000
    --|         st   >tw
    --| halt:   jmp  halt
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"C131",  -- 000        jmp  start
        x"0000",  -- 001
        x"0000",  -- 002
        x"0000",  -- 003
        x"0F60",  -- 004 h      3936, 14720, 14720, 17024
        x"3980",  -- 005        3936, 14720, 14720, 17024
        x"3980",  -- 006        3936, 14720, 14720, 17024
        x"4280",  -- 007        3936, 14720, 14720, 17024
        x"3326",  -- 008 h5     13094, 0, 32736, 0
        x"0000",  -- 009        13094, 0, 32736, 0
        x"7FE0",  -- 010        13094, 0, 32736, 0
        x"0000",  -- 011        13094, 0, 32736, 0
        x"0F60",  -- 012 e      3936, 14720, 14720, 17024
        x"3980",  -- 013        3936, 14720, 14720, 17024
        x"3980",  -- 014        3936, 14720, 14720, 17024
        x"4280",  -- 015        3936, 14720, 14720, 17024
        x"0200",  -- 016 st     512, 512, 512, 512
        x"0200",  -- 017        512, 512, 512, 512
        x"0200",  -- 018        512, 512, 512, 512
        x"0200",  -- 019        512, 512, 512, 512
        x"8889",  -- 020 kxu    34953, 52429, 46603, 46603
        x"CCCD",  -- 021        34953, 52429, 46603, 46603
        x"B60B",  -- 022        34953, 52429, 46603, 46603
        x"B60B",  -- 023        34953, 52429, 46603, 46603
        x"795C",  -- 024 kxv    31068, 46603, 31068, 31068
        x"B60B",  -- 025        31068, 46603, 31068, 31068
        x"795C",  -- 026        31068, 46603, 31068, 31068
        x"795C",  -- 027        31068, 46603, 31068, 31068
        x"4444",  -- 028 kyu    17476, 26214, 21845, 26214
        x"6666",  -- 029        17476, 26214, 21845, 26214
        x"5555",  -- 030        17476, 26214, 21845, 26214
        x"6666",  -- 031        17476, 26214, 21845, 26214
        x"3CAE",  -- 032 kyv    15534, 23302, 14564, 17476
        x"5B06",  -- 033        15534, 23302, 14564, 17476
        x"38E4",  -- 034        15534, 23302, 14564, 17476
        x"4444",  -- 035        15534, 23302, 14564, 17476
        x"0044",  -- 036 gxu    68, 102, 182, 182
        x"0066",  -- 037        68, 102, 182, 182
        x"00B6",  -- 038        68, 102, 182, 182
        x"00B6",  -- 039        68, 102, 182, 182
        x"003D",  -- 040 gxv    61, 91, 121, 121
        x"005B",  -- 041        61, 91, 121, 121
        x"0079",  -- 042        61, 91, 121, 121
        x"0079",  -- 043        61, 91, 121, 121
        x"0044",  -- 044 gyu    68, 102, 171, 205
        x"0066",  -- 045        68, 102, 171, 205
        x"00AB",  -- 046        68, 102, 171, 205
        x"00CD",  -- 047        68, 102, 171, 205
        x"003D",  -- 048 gyv    61, 91, 114, 137
        x"005B",  -- 049        61, 91, 114, 137
        x"0072",  -- 050        61, 91, 114, 137
        x"0089",  -- 051        61, 91, 114, 137
        x"E38E",  -- 052 hxv    16#E38E#, 16#E38E#, 16#AAAB#, 16#AAAB#
        x"E38E",  -- 053        16#E38E#, 16#E38E#, 16#AAAB#, 16#AAAB#
        x"AAAB",  -- 054        16#E38E#, 16#E38E#, 16#AAAB#, 16#AAAB#
        x"AAAB",  -- 055        16#E38E#, 16#E38E#, 16#AAAB#, 16#AAAB#
        x"9000",  -- 056 hyu    16#9000#, 16#9000#, 16#C000#, 16#C000#
        x"9000",  -- 057        16#9000#, 16#9000#, 16#C000#, 16#C000#
        x"C000",  -- 058        16#9000#, 16#9000#, 16#C000#, 16#C000#
        x"C000",  -- 059        16#9000#, 16#9000#, 16#C000#, 16#C000#
        x"1000",  -- 060 tg     4096, 4096
        x"1000",  -- 061        4096, 4096
        x"1000",  -- 062 us     4096, 4096
        x"1000",  -- 063        4096, 4096
        x"59D8",  -- 064 r      23000, 23000
        x"59D8",  -- 065        23000, 23000
        x"16CC",  -- 066 y      5836, 5836
        x"16CC",  -- 067        5836, 5836
        x"310A",  -- 068 kn     12554, -8215, 24349
        x"DFE9",  -- 069        12554, -8215, 24349
        x"5F1D",  -- 070        12554, -8215, 24349
        x"7328",  -- 071        29480, -24344, 3960
        x"A0E8",  -- 072        29480, -24344, 3960
        x"0F78",  -- 073        29480, -24344, 3960
        x"517A",  -- 074        20858, -16129, -20389
        x"C0FF",  -- 075        20858, -16129, -20389
        x"B05B",  -- 076        20858, -16129, -20389
        x"5E51",  -- 077        24145, 8215, -24349
        x"2017",  -- 078        24145, 8215, -24349
        x"A0E3",  -- 079        24145, 8215, -24349
        x"1C33",  -- 080        7219, 24344, -3960
        x"5F18",  -- 081        7219, 24344, -3960
        x"F088",  -- 082        7219, 24344, -3960
        x"3DE1",  -- 083        15841, 16129, 20389
        x"3F01",  -- 084        15841, 16129, 20389
        x"4FA5",  -- 085        15841, 16129, 20389
        x"310A",  -- 086        12554, -8215, 24349
        x"DFE9",  -- 087        12554, -8215, 24349
        x"5F1D",  -- 088        12554, -8215, 24349
        x"77D2",  -- 089 kbo    30674, -4250, 2522
        x"EF66",  -- 090        30674, -4250, 2522
        x"09DA",  -- 091        30674, -4250, 2522
        x"28C6",  -- 092        10438, -8385, 20977
        x"DF3F",  -- 093        10438, -8385, 20977
        x"51F1",  -- 094        10438, -8385, 20977
        x"7987",  -- 095 kic    31111, 17, -3925
        x"0011",  -- 096        31111, 17, -3925
        x"F0AB",  -- 097        31111, 17, -3925
        x"1ACF",  -- 098        6863, 10633, -8267
        x"2989",  -- 099        6863, 10633, -8267
        x"DFB5",  -- 100        6863, 10633, -8267
        x"2FEE",  -- 101 kre    12270, -3886, 24691
        x"F0D2",  -- 102        12270, -3886, 24691
        x"6073",  -- 103        12270, -3886, 24691
        x"7FFF",  -- 104 kwh    32767, 0, 0
        x"0000",  -- 105        32767, 0, 0
        x"0000",  -- 106        32767, 0, 0
        x"0000",  -- 107 ph     0
        x"0000",  -- 108 fc     0
        x"0000",  -- 109 xv     0
        x"0000",  -- 110 t      0
        x"0000",  -- 111 u      0
        x"0000",  -- 112 v      0
        x"0000",  -- 113 th     0
        x"0000",  -- 114 tth    0
        x"0000",  -- 115 kk     0
        x"0000",  -- 116 fl     0
        x"0006",  -- 117 bn     6
        x"0014",  -- 118 bc     20
        x"0000",  -- 119 w      0
        x"0000",  -- 120 pp     0
        x"0000",  -- 121 wp     0
        x"0000",  -- 122 tk     0
        x"0000",  -- 123 sl     0
        x"0001",  -- 124 par    1
        x"0000",  -- 125 pl     0
        x"35A7",  -- 126 p1     13735
        x"B6D6",  -- 127 p2     -18730
        x"0000",  -- 128 s1     0
        x"0000",  -- 129 c1     0
        x"0000",  -- 130 csu    0
        x"0000",  -- 131 csv    0
        x"0000",  -- 132 gu     0
        x"0000",  -- 133 gv     0
        x"0000",  -- 134 hu     0
        x"0000",  -- 135 hv     0
        x"0000",  -- 136 ku     0
        x"0000",  -- 137 kv     0
        x"0000",  -- 138 ls     0
        x"0000",  -- 139 tw     0
        x"0000",  -- 140 ll     0
        x"0000",  -- 141 an     0
        x"0000",  -- 142 i      0
        x"0000",  -- 143 cu     0
        x"0000",  -- 144 cv     0
        x"0000",  -- 145 f      0
        x"0000",  -- 146 mm     0
        x"0000",  -- 147 sn     0
        x"0000",  -- 148 cs     0
        x"0000",  -- 149 wc     0
        x"0000",  -- 150 ws     0
        x"0000",  -- 151 bb     0
        x"0000",  -- 152 fd     0
        x"0000",  -- 153 fn     0
        x"0000",  -- 154 hue    0
        x"0000",  -- 155 be     0
        x"0000",  -- 156 sp     0
        x"0000",  -- 157 sx     0
        x"0000",  -- 158 ka     0
        x"0000",  -- 159 ff     0
        x"0044",  -- 160 akn    &kn
        x"0059",  -- 161 abo    &kbo
        x"005F",  -- 162 aic    &kic
        x"0065",  -- 163 are    &kre
        x"0068",  -- 164 awh    &kwh
        x"C274",  -- 165 r1     @b1
        x"C279",  -- 166 r2     @b2
        x"C326",  -- 167 r3     @b3
        x"C32C",  -- 168 r4     @b4
        x"0000",  -- 169 zero   0
        x"FFFF",  -- 170 mone   -1
        x"0001",  -- 171 one    1
        x"0002",  -- 172 two    2
        x"0003",  -- 173 three  3
        x"0007",  -- 174 c7     7
        x"000C",  -- 175 twelve 12
        x"0022",  -- 176 c34    34
        x"0029",  -- 177 c41    41
        x"0040",  -- 178 c64    64
        x"0080",  -- 179 c128   128
        x"0100",  -- 180 c256   256
        x"0200",  -- 181 c512   512
        x"0249",  -- 182 c585   585
        x"0258",  -- 183 c600   600
        x"04B2",  -- 184 c1202  1202
        x"028F",  -- 185 c655   655
        x"0400",  -- 186 c1024  1024
        x"053B",  -- 187 c1339  1339
        x"0800",  -- 188 c2048  2048
        x"0AAB",  -- 189 c2731  2731
        x"0B0A",  -- 190 c2826  2826
        x"0CC0",  -- 191 c3264  3264
        x"1000",  -- 192 c4096  4096
        x"11EC",  -- 193 c4588  4588
        x"1240",  -- 194 c4672  4672
        x"1600",  -- 195 c5632  5632
        x"171C",  -- 196 c5916  5916
        x"1999",  -- 197 c6553  6553
        x"1CCD",  -- 198 c7373  7373
        x"1EB8",  -- 199 c7864  7864
        x"1EC6",  -- 200 c7878  7878
        x"1FF8",  -- 201 c8184  8184
        x"1FFF",  -- 202 c8191  8191
        x"2000",  -- 203 c8192  8192
        x"2001",  -- 204 c8193  8193
        x"23D7",  -- 205 c9175  9175
        x"2666",  -- 206 c9830  9830
        x"2800",  -- 207 c10240 10240
        x"2BEE",  -- 208 c11246 11246
        x"32B9",  -- 209 c12985 12985
        x"4000",  -- 210 c16384 16384
        x"52B8",  -- 211 c21176 21176
        x"53FC",  -- 212 c21500 21500
        x"5412",  -- 213 c21522 21522
        x"5C29",  -- 214 c23593 23593
        x"6000",  -- 215 c24576 24576
        x"6005",  -- 216 c24581 24581
        x"6333",  -- 217 c25395 25395
        x"63EB",  -- 218 c25579 25579
        x"6666",  -- 219 c26214 26214
        x"6560",  -- 220 cmax   25952
        x"6DB7",  -- 221 c28087 28087
        x"70A4",  -- 222 c28836 28836
        x"7231",  -- 223 c29233 29233
        x"7FE9",  -- 224 c32745 32745
        x"7FFF",  -- 225 c7fff  16#7FFF#
        x"EE14",  -- 226 c60948 60948
        x"E000",  -- 227 cE000  16#E000#
        x"809C",  -- 228 sin    st   sp
        x"009C",  -- 229        ld   sp
        x"E0E9",  -- 230        jp   sin1
        x"00AA",  -- 231        ld   mone
        x"309C",  -- 232        sub  sp
        x"809D",  -- 233 sin1   st   sx
        x"30D2",  -- 234        sub  c16384
        x"D0EF",  -- 235        jn   sin2
        x"00E1",  -- 236        ld   c7fff
        x"309D",  -- 237        sub  sx
        x"809D",  -- 238        st   sx
        x"00E1",  -- 239 sin2   ld   c7fff
        x"309D",  -- 240        sub  sx
        x"806E",  -- 241        st   t
        x"009D",  -- 242        ld   sx
        x"109D",  -- 243        add  sx
        x"806F",  -- 244        st   u
        x"106F",  -- 245        add  u
        x"406E",  -- 246        mul  t
        x"806E",  -- 247        st   t
        x"106E",  -- 248        add  t
        x"806E",  -- 249        st   t
        x"106E",  -- 250        add  t
        x"806F",  -- 251        st   u
        x"40C6",  -- 252        mul  c7373
        x"10D9",  -- 253        add  c25395
        x"806E",  -- 254        st   t
        x"006F",  -- 255        ld   u
        x"406E",  -- 256        mul  t
        x"806E",  -- 257        st   t
        x"009C",  -- 258        ld   sp
        x"E107",  -- 259        jp   sin3
        x"00A9",  -- 260        ld   zero
        x"306E",  -- 261        sub  t
        x"C108",  -- 262        jmp  sret
        x"006E",  -- 263 sin3   ld   t
        x"C108",  -- 264 sret   jmp  sret
        x"00A9",  -- 265 col    ld   zero
        x"806D",  -- 266        st   xv
        x"009E",  -- 267 col1   ld   ka
        x"106D",  -- 268        add  xv
        x"8112",  -- 269        st   ia
        x"10AD",  -- 270        add  three
        x"8110",  -- 271        st   ib
        x"0044",  -- 272 ib     ld   kn
        x"806F",  -- 273        st   u
        x"0044",  -- 274 ia     ld   kn
        x"8070",  -- 275        st   v
        x"006F",  -- 276        ld   u
        x"3070",  -- 277        sub  v
        x"806F",  -- 278        st   u
        x"009F",  -- 279        ld   ff
        x"406F",  -- 280        mul  u
        x"1070",  -- 281        add  v
        x"8070",  -- 282        st   v
        x"0098",  -- 283        ld   fd
        x"1098",  -- 284        add  fd
        x"4070",  -- 285        mul  v
        x"806E",  -- 286        st   t
        x"006D",  -- 287        ld   xv
        x"30AB",  -- 288        sub  one
        x"E129",  -- 289        jp   col2
        x"006E",  -- 290        ld   t                   ; light, x 11/16
        x"5002",  -- 291        shr  1
        x"106E",  -- 292        add  t
        x"5004",  -- 293        shr  2
        x"106E",  -- 294        add  t
        x"8284",  -- 295        st   >ty
        x"C12B",  -- 296        jmp  col3
        x"006E",  -- 297 col2   ld   t                   ; Cb, Cr
        x"8282",  -- 298        st   >tc
        x"006D",  -- 299 col3   ld   xv
        x"10AB",  -- 300        add  one
        x"806D",  -- 301        st   xv
        x"30AD",  -- 302        sub  three
        x"D10B",  -- 303        jn   col1
        x"C3B5",  -- 304        jmp  next
        x"006C",  -- 305 start  ld   fc
        x"120A",  -- 306        add  <ft
        x"806C",  -- 307        st   fc
        x"8281",  -- 308        st   >fc
        x"00AD",  -- 309        ld   three
        x"806D",  -- 310 hold   st   xv
        x"8310",  -- 311        st   >x
        x"0E00",  -- 312        ld   <k1[x]
        x"3C04",  -- 313        sub  h[x]
        x"806E",  -- 314        st   t
        x"E13E",  -- 315        jp   hold1
        x"00A9",  -- 316        ld   zero
        x"306E",  -- 317        sub  t
        x"30B3",  -- 318 hold1  sub  c128
        x"D142",  -- 319        jn   hold2
        x"0E00",  -- 320        ld   <k1[x]
        x"8C04",  -- 321        st   h[x]
        x"0E04",  -- 322 hold2  ld   <k4[x]
        x"3C08",  -- 323        sub  h5[x]
        x"806E",  -- 324        st   t
        x"E148",  -- 325        jp   hold3
        x"00A9",  -- 326        ld   zero
        x"306E",  -- 327        sub  t
        x"30B3",  -- 328 hold3  sub  c128
        x"D14C",  -- 329        jn   hold4
        x"0E04",  -- 330        ld   <k4[x]
        x"8C08",  -- 331        st   h5[x]
        x"0C04",  -- 332 hold4  ld   h[x]
        x"3C0C",  -- 333        sub  e[x]
        x"5004",  -- 334        shr  2
        x"1C0C",  -- 335        add  e[x]
        x"8C0C",  -- 336        st   e[x]
        x"006D",  -- 337        ld   xv
        x"30AB",  -- 338        sub  one
        x"E136",  -- 339        jp   hold
        x"006B",  -- 340        ld   ph
        x"501C",  -- 341        shr  14
        x"8310",  -- 342        st   >x                  ; bit 0: which bound, bit 1: in
        x"0208",  -- 343        ld   <n
        x"30B2",  -- 344        sub  c64                 ; 64 of the 3,440 cells counted are enough
        x"806E",  -- 345        st   t
        x"006B",  -- 346        ld   ph
        x"D166",  -- 347        jn   lin
        x"006E",  -- 348        ld   t
        x"D177",  -- 349        jn   lno
        x"043C",  -- 350        ld   tg[b]
        x"3C10",  -- 351        sub  st[x]
        x"843C",  -- 352        st   tg[b]
        x"30BC",  -- 353        sub  c2048
        x"E171",  -- 354        jp   lyes
        x"00BC",  -- 355        ld   c2048
        x"843C",  -- 356        st   tg[b]
        x"C177",  -- 357        jmp  lno
        x"006E",  -- 358 lin    ld   t
        x"1208",  -- 359        add  <n
        x"E177",  -- 360        jp   lno
        x"003C",  -- 361        ld   tg
        x"103D",  -- 362        add  tg+1
        x"1C10",  -- 363        add  st[x]
        x"30DC",  -- 364        sub  cmax                ; never closer together than 0.21
        x"E177",  -- 365        jp   lno
        x"043C",  -- 366        ld   tg[b]
        x"1C10",  -- 367        add  st[x]
        x"843C",  -- 368        st   tg[b]
        x"0C10",  -- 369 lyes   ld   st[x]
        x"30C0",  -- 370        sub  c4096
        x"E179",  -- 371        jp   lnext
        x"0C10",  -- 372        ld   st[x]
        x"1C10",  -- 373        add  st[x]
        x"C178",  -- 374        jmp  lset
        x"00B5",  -- 375 lno    ld   c512
        x"8C10",  -- 376 lset   st   st[x]
        x"006B",  -- 377 lnext  ld   ph                  ; the line for the next count
        x"10D2",  -- 378        add  c16384
        x"806B",  -- 379        st   ph
        x"501C",  -- 380        shr  14
        x"8310",  -- 381        st   >x
        x"006B",  -- 382        ld   ph
        x"D182",  -- 383        jn   lin2
        x"043C",  -- 384        ld   tg[b]
        x"C184",  -- 385        jmp  lthr
        x"043C",  -- 386 lin2   ld   tg[b]
        x"1C10",  -- 387        add  st[x]
        x"8308",  -- 388 lthr   st   >thr
        x"003C",  -- 389        ld   tg
        x"303E",  -- 390        sub  us
        x"5006",  -- 391        shr  3
        x"103E",  -- 392        add  us
        x"803E",  -- 393        st   us
        x"003D",  -- 394        ld   tg+1
        x"303F",  -- 395        sub  us+1
        x"5006",  -- 396        shr  3
        x"103F",  -- 397        add  us+1
        x"803F",  -- 398        st   us+1
        x"00E1",  -- 399        ld   c7fff
        x"303E",  -- 400        sub  us
        x"303F",  -- 401        sub  us+1
        x"806E",  -- 402        st   t
        x"500A",  -- 403        shr  5
        x"103E",  -- 404        add  us
        x"8304",  -- 405        st   >low
        x"006E",  -- 406        ld   t
        x"5008",  -- 407        shr  4
        x"8040",  -- 408        st   r
        x"006E",  -- 409        ld   t
        x"3040",  -- 410        sub  r
        x"8040",  -- 411        st   r
        x"000F",  -- 412        ld   e+3
        x"40DA",  -- 413        mul  c25579
        x"806E",  -- 414        st   t
        x"106E",  -- 415        add  t
        x"806E",  -- 416        st   t
        x"10B9",  -- 417        add  c655
        x"8071",  -- 418        st   th
        x"500E",  -- 419        shr  7
        x"8072",  -- 420        st   tth
        x"00E0",  -- 421        ld   c32745
        x"306E",  -- 422        sub  t
        x"8041",  -- 423        st   r+1
        x"00AB",  -- 424        ld   one
        x"806D",  -- 425 nw     st   xv
        x"8310",  -- 426        st   >x
        x"0442",  -- 427        ld   y[b]
        x"4440",  -- 428        mul  r[b]
        x"806E",  -- 429        st   t
        x"00C0",  -- 430        ld   c4096
        x"306E",  -- 431        sub  t
        x"806E",  -- 432        st   t
        x"106E",  -- 433        add  t
        x"806E",  -- 434        st   t
        x"106E",  -- 435        add  t
        x"806E",  -- 436        st   t
        x"106E",  -- 437        add  t
        x"806E",  -- 438        st   t
        x"0442",  -- 439        ld   y[b]
        x"406E",  -- 440        mul  t
        x"806E",  -- 441        st   t
        x"106E",  -- 442        add  t
        x"806E",  -- 443        st   t
        x"106E",  -- 444        add  t
        x"8442",  -- 445        st   y[b]
        x"30C0",  -- 446        sub  c4096
        x"E1C2",  -- 447        jp   nw1
        x"00C0",  -- 448        ld   c4096
        x"8442",  -- 449        st   y[b]
        x"006D",  -- 450 nw1    ld   xv
        x"30AB",  -- 451        sub  one
        x"E1A9",  -- 452        jp   nw
        x"0042",  -- 453        ld   y
        x"8302",  -- 454        st   >g
        x"000A",  -- 455        ld   h5+2                ; camera strength in 64 steps, and what is left
        x"10B4",  -- 456        add  c256
        x"8250",  -- 457        st   >cam
        x"00E1",  -- 458        ld   c7fff
        x"300A",  -- 459        sub  h5+2
        x"10B4",  -- 460        add  c256
        x"8248",  -- 461        st   >nc
        x"000E",  -- 462        ld   e+2
        x"100E",  -- 463        add  e+2
        x"30E1",  -- 464        sub  c7fff
        x"30B7",  -- 465        sub  c600
        x"D1E2",  -- 466        jn   shs
        x"30C4",  -- 467        sub  c5916
        x"E1D6",  -- 468        jp   sh1
        x"00A9",  -- 469        ld   zero
        x"4043",  -- 470 sh1    mul  y+1
        x"806F",  -- 471        st   u
        x"106F",  -- 472        add  u
        x"1043",  -- 473        add  y+1
        x"30D4",  -- 474        sub  c21500
        x"D1DD",  -- 475        jn   sh2
        x"00A9",  -- 476        ld   zero
        x"10D4",  -- 477 sh2    add  c21500
        x"806F",  -- 478        st   u
        x"00CC",  -- 479        ld   c8193
        x"8244",  -- 480        st   >sa
        x"C1FA",  -- 481        jmp  sh3
        x"000E",  -- 482 shs    ld   e+2
        x"100E",  -- 483        add  e+2
        x"8070",  -- 484        st   v
        x"4043",  -- 485        mul  y+1
        x"806F",  -- 486        st   u
        x"106F",  -- 487        add  u
        x"806F",  -- 488        st   u
        x"0070",  -- 489        ld   v
        x"40DE",  -- 490        mul  c28836
        x"806E",  -- 491        st   t
        x"106E",  -- 492        add  t
        x"806E",  -- 493        st   t
        x"00E1",  -- 494        ld   c7fff
        x"306E",  -- 495        sub  t
        x"10AB",  -- 496        add  one
        x"8244",  -- 497        st   >sa
        x"006F",  -- 498        ld   u                   ; 1.05 over the height, where the steps have 0.75
        x"40DB",  -- 499        mul  c26214
        x"106F",  -- 500        add  u
        x"806F",  -- 501        st   u
        x"30D4",  -- 502        sub  c21500
        x"D1FA",  -- 503        jn   sh3
        x"00D4",  -- 504        ld   c21500
        x"806F",  -- 505        st   u
        x"006F",  -- 506 sh3    ld   u                   ; 4096 x how much light over the whole height / (1 - th + 0.02)
        x"30CB",  -- 507        sub  c8192
        x"E201",  -- 508        jp   sh4
        x"006F",  -- 509        ld   u
        x"106F",  -- 510        add  u
        x"106F",  -- 511        add  u
        x"C206",  -- 512        jmp  sh5
        x"006F",  -- 513 sh4    ld   u
        x"5002",  -- 514        shr  1
        x"106F",  -- 515        add  u
        x"10E1",  -- 516        add  c7fff
        x"10AB",  -- 517        add  one
        x"8242",  -- 518 sh5    st   >sc
        x"020E",  -- 519        ld   <s8
        x"E20C",  -- 520        jp   kt1
        x"00E1",  -- 521        ld   c7fff
        x"3071",  -- 522        sub  th
        x"C20D",  -- 523        jmp  kt2
        x"0071",  -- 524 kt1    ld   th
        x"8073",  -- 525 kt2    st   kk
        x"40C2",  -- 526        mul  c4672
        x"30B5",  -- 527        sub  c512
        x"806E",  -- 528        st   t
        x"000A",  -- 529        ld   h5+2
        x"100A",  -- 530        add  h5+2
        x"406E",  -- 531        mul  t
        x"806E",  -- 532        st   t
        x"0073",  -- 533        ld   kk
        x"306E",  -- 534        sub  t
        x"8241",  -- 535        st   >kt
        x"00A9",  -- 536        ld   zero
        x"807A",  -- 537        st   tk
        x"020A",  -- 538        ld   <ft
        x"30AB",  -- 539        sub  one
        x"806D",  -- 540 trv    st   xv
        x"020F",  -- 541        ld   <s9
        x"D237",  -- 542        jn   trv1
        x"0008",  -- 543        ld   h5
        x"40B8",  -- 544        mul  c1202
        x"806E",  -- 545        st   t
        x"0074",  -- 546        ld   fl
        x"306E",  -- 547        sub  t
        x"D227",  -- 548        jn   trv0
        x"8074",  -- 549        st   fl
        x"C237",  -- 550        jmp  trv1
        x"806F",  -- 551 trv0   st   u
        x"0078",  -- 552        ld   pp
        x"30AB",  -- 553        sub  one
        x"E237",  -- 554        jp   trv1
        x"006F",  -- 555        ld   u
        x"10E1",  -- 556        add  c7fff
        x"10AB",  -- 557        add  one
        x"8074",  -- 558        st   fl
        x"00AB",  -- 559        ld   one                 ; an ink stays with its layer
        x"307C",  -- 560        sub  par
        x"807C",  -- 561        st   par
        x"0077",  -- 562        ld   w
        x"10AB",  -- 563        add  one
        x"8077",  -- 564        st   w
        x"00AB",  -- 565        ld   one
        x"807A",  -- 566        st   tk
        x"0008",  -- 567 trv1   ld   h5
        x"30C9",  -- 568        sub  c8184
        x"D23B",  -- 569        jn   trv2
        x"00A9",  -- 570        ld   zero
        x"10C9",  -- 571 trv2   add  c8184
        x"806E",  -- 572        st   t
        x"106E",  -- 573        add  t
        x"806E",  -- 574        st   t
        x"106E",  -- 575        add  t
        x"806E",  -- 576        st   t
        x"106E",  -- 577        add  t
        x"806F",  -- 578        st   u
        x"40B0",  -- 579        mul  c34
        x"107E",  -- 580        add  p1
        x"807E",  -- 581        st   p1
        x"006F",  -- 582        ld   u
        x"40B1",  -- 583        mul  c41
        x"107F",  -- 584        add  p2
        x"807F",  -- 585        st   p2
        x"006D",  -- 586        ld   xv
        x"30AB",  -- 587        sub  one
        x"E21C",  -- 588        jp   trv
        x"0075",  -- 589        ld   bn                  ; after power-up the ring is empty: six moments are kept three fields apart, whatever K4 and S9 say
        x"30AB",  -- 590        sub  one
        x"D264",  -- 591        jn   bt1
        x"007A",  -- 592        ld   tk
        x"30AB",  -- 593        sub  one
        x"E264",  -- 594        jp   bt1
        x"0076",  -- 595        ld   bc
        x"30AB",  -- 596        sub  one
        x"8076",  -- 597        st   bc
        x"E264",  -- 598        jp   bt1
        x"0078",  -- 599        ld   pp
        x"30AB",  -- 600        sub  one
        x"E264",  -- 601        jp   bt1
        x"00AC",  -- 602        ld   two
        x"8076",  -- 603        st   bc
        x"0075",  -- 604        ld   bn
        x"30AB",  -- 605        sub  one
        x"8075",  -- 606        st   bn
        x"0077",  -- 607        ld   w
        x"10AB",  -- 608        add  one
        x"8077",  -- 609        st   w
        x"00AB",  -- 610        ld   one
        x"807A",  -- 611        st   tk
        x"0079",  -- 612 bt1    ld   wp                  ; the small pictures for the next field. Read as now: the one written in this field, whole by then
        x"8222",  -- 613        st   >wr
        x"807B",  -- 614        st   sl
        x"007A",  -- 615        ld   tk                  ; written: the other of the two; after a keeping the first of the new two
        x"30AB",  -- 616        sub  one
        x"E26C",  -- 617        jp   bt2
        x"00AB",  -- 618        ld   one
        x"3078",  -- 619        sub  pp
        x"8078",  -- 620 bt2    st   pp
        x"1077",  -- 621        add  w
        x"8224",  -- 622        st   >ws
        x"8079",  -- 623        st   wp
        x"00A5",  -- 624        ld   r1
        x"8108",  -- 625        st   sret
        x"007E",  -- 626        ld   p1
        x"C0E4",  -- 627        jmp  sin
        x"8080",  -- 628 b1     st   s1
        x"00A6",  -- 629        ld   r2
        x"8108",  -- 630        st   sret
        x"007F",  -- 631        ld   p2
        x"C0E4",  -- 632        jmp  sin
        x"8081",  -- 633 b2     st   c1
        x"00C0",  -- 634        ld   c4096               ; its own scene drifts too
        x"4080",  -- 635        mul  s1
        x"10CF",  -- 636        add  c10240
        x"8230",  -- 637        st   >cx
        x"00BC",  -- 638        ld   c2048
        x"4081",  -- 639        mul  c1
        x"10C3",  -- 640        add  c5632
        x"8228",  -- 641        st   >cy
        x"0209",  -- 642        ld   <cls
        x"8310",  -- 643        st   >x
        x"00CD",  -- 644        ld   c9175
        x"4080",  -- 645        mul  s1
        x"10D2",  -- 646        add  c16384
        x"8082",  -- 647        st   csu                 ; 0.5 + 0.14 sin
        x"1082",  -- 648        add  csu
        x"1C24",  -- 649        add  gxu[x]
        x"8084",  -- 650        st   gu
        x"0C34",  -- 651        ld   hxv[x]
        x"4082",  -- 652        mul  csu
        x"806E",  -- 653        st   t
        x"106E",  -- 654        add  t
        x"1C28",  -- 655        add  gxv[x]
        x"8085",  -- 656        st   gv
        x"00C7",  -- 657        ld   c7864
        x"4081",  -- 658        mul  c1
        x"10D2",  -- 659        add  c16384
        x"806F",  -- 660        st   u                   ; 0.5 + 0.12 cos
        x"5002",  -- 661        shr  1
        x"8083",  -- 662        st   csv
        x"0C38",  -- 663        ld   hyu[x]
        x"406F",  -- 664        mul  u
        x"806E",  -- 665        st   t
        x"106E",  -- 666        add  t
        x"3C2C",  -- 667        sub  gyu[x]
        x"8086",  -- 668        st   hu
        x"006F",  -- 669        ld   u
        x"3C30",  -- 670        sub  gyv[x]
        x"8087",  -- 671        st   hv
        x"0C1C",  -- 672        ld   kyu[x]
        x"8088",  -- 673        st   ku
        x"0C20",  -- 674        ld   kyv[x]
        x"8089",  -- 675        st   kv
        x"020D",  -- 676        ld   <il
        x"E2B2",  -- 677        jp   prog
        x"0086",  -- 678        ld   hu
        x"3C2C",  -- 679        sub  gyu[x]
        x"8086",  -- 680        st   hu
        x"0087",  -- 681        ld   hv
        x"3C30",  -- 682        sub  gyv[x]
        x"8087",  -- 683        st   hv
        x"0088",  -- 684        ld   ku
        x"1088",  -- 685        add  ku
        x"8088",  -- 686        st   ku
        x"0089",  -- 687        ld   kv
        x"1089",  -- 688        add  kv
        x"8089",  -- 689        st   kv
        x"000C",  -- 690 prog   ld   e
        x"40BF",  -- 691        mul  c3264
        x"806E",  -- 692        st   t
        x"00C8",  -- 693        ld   c7878
        x"306E",  -- 694        sub  t
        x"806E",  -- 695        st   t
        x"000C",  -- 696        ld   e
        x"100C",  -- 697        add  e
        x"406E",  -- 698        mul  t
        x"10BB",  -- 699        add  c1339
        x"808A",  -- 700        st   ls
        x"000D",  -- 701        ld   e+1
        x"30D2",  -- 702        sub  c16384
        x"806E",  -- 703        st   t
        x"00DF",  -- 704        ld   c29233
        x"406E",  -- 705        mul  t
        x"808B",  -- 706        st   tw
        x"007C",  -- 707        ld   par
        x"807D",  -- 708        st   pl
        x"00A9",  -- 709        ld   zero
        x"8301",  -- 710        st   >ta
        x"808E",  -- 711        st   i
        x"0074",  -- 712        ld   fl
        x"1074",  -- 713        add  fl
        x"809F",  -- 714        st   ff
        x"408A",  -- 715        mul  ls
        x"806E",  -- 716        st   t
        x"00A9",  -- 717        ld   zero                ; ll = log2 of its scale - 2 octaves (8192 = 1 octave)
        x"306E",  -- 718        sub  t
        x"30D2",  -- 719        sub  c16384
        x"808C",  -- 720        st   ll
        x"009F",  -- 721        ld   ff
        x"408B",  -- 722        mul  tw
        x"806E",  -- 723        st   t
        x"00A9",  -- 724        ld   zero
        x"306E",  -- 725        sub  t
        x"808D",  -- 726        st   an
        x"009F",  -- 727        ld   ff
        x"40B6",  -- 728        mul  c585
        x"806E",  -- 729        st   t
        x"00A9",  -- 730        ld   zero
        x"306E",  -- 731        sub  t
        x"809B",  -- 732        st   be
        x"009F",  -- 733        ld   ff
        x"40BE",  -- 734        mul  c2826
        x"10D6",  -- 735        add  c23593
        x"809A",  -- 736        st   hue
        x"009F",  -- 737        ld   ff
        x"40BD",  -- 738        mul  c2731
        x"10D8",  -- 739        add  c24581
        x"8099",  -- 740        st   fn
        x"00AA",  -- 741        ld   mone
        x"8097",  -- 742        st   bb
        x"020C",  -- 743        ld   <s10
        x"E2ED",  -- 744        jp   nr1
        x"0074",  -- 745        ld   fl
        x"1074",  -- 746        add  fl
        x"30E1",  -- 747        sub  c7fff
        x"C2F3",  -- 748        jmp  nr2
        x"0074",  -- 749 nr1    ld   fl
        x"30CE",  -- 750        sub  c9830
        x"806E",  -- 751        st   t
        x"D2FE",  -- 752        jn   nr3
        x"40DD",  -- 753        mul  c28087
        x"106E",  -- 754        add  t
        x"D2FE",  -- 755 nr2    jn   nr3
        x"806F",  -- 756        st   u
        x"00E1",  -- 757        ld   c7fff
        x"3071",  -- 758        sub  th
        x"806E",  -- 759        st   t
        x"006F",  -- 760        ld   u
        x"106F",  -- 761        add  u
        x"406E",  -- 762        mul  t
        x"1071",  -- 763        add  th
        x"500E",  -- 764        shr  7
        x"8072",  -- 765        st   tth
        x"020C",  -- 766 nr3    ld   <s10
        x"E301",  -- 767        jp   layer
        x"C3B8",  -- 768        jmp  step                ; the live picture stands for layer 0
        x"0082",  -- 769 layer  ld   csu                 ; e = whole octaves, f the rest
        x"808F",  -- 770        st   cu
        x"0083",  -- 771        ld   csv
        x"8090",  -- 772        st   cv
        x"008C",  -- 773        ld   ll
        x"10D2",  -- 774 nm     add  c16384
        x"D312",  -- 775        jn   nm1
        x"30D7",  -- 776        sub  c24576
        x"806E",  -- 777        st   t
        x"008F",  -- 778        ld   cu
        x"5002",  -- 779        shr  1
        x"808F",  -- 780        st   cu
        x"0090",  -- 781        ld   cv
        x"5002",  -- 782        shr  1
        x"8090",  -- 783        st   cv
        x"006E",  -- 784        ld   t
        x"C306",  -- 785        jmp  nm
        x"10CB",  -- 786 nm1    add  c8192
        x"8091",  -- 787        st   f
        x"1091",  -- 788        add  f
        x"806E",  -- 789        st   t
        x"106E",  -- 790        add  t
        x"806E",  -- 791        st   t
        x"106E",  -- 792        add  t
        x"806F",  -- 793        st   u
        x"40D0",  -- 794        mul  c11246
        x"10D5",  -- 795        add  c21522
        x"806E",  -- 796        st   t
        x"006F",  -- 797        ld   u
        x"406E",  -- 798        mul  t
        x"10E1",  -- 799        add  c7fff
        x"10AB",  -- 800        add  one
        x"8092",  -- 801        st   mm                  ; 2 ^ f, 32768 = 1
        x"00A7",  -- 802        ld   r3
        x"8108",  -- 803        st   sret
        x"008D",  -- 804        ld   an
        x"C0E4",  -- 805        jmp  sin
        x"8093",  -- 806 b3     st   sn
        x"00A8",  -- 807        ld   r4
        x"8108",  -- 808        st   sret
        x"008D",  -- 809        ld   an
        x"10D2",  -- 810        add  c16384
        x"C0E4",  -- 811        jmp  sin
        x"8094",  -- 812 b4     st   cs
        x"0092",  -- 813        ld   mm
        x"4094",  -- 814        mul  cs
        x"8095",  -- 815        st   wc
        x"0092",  -- 816        ld   mm
        x"4093",  -- 817        mul  sn
        x"8096",  -- 818        st   ws
        x"008C",  -- 819        ld   ll
        x"10D7",  -- 820        add  c24576
        x"8284",  -- 821        st   >ty
        x"0072",  -- 822        ld   tth
        x"8288",  -- 823        st   >tp
        x"0084",  -- 824        ld   gu
        x"4095",  -- 825        mul  wc
        x"806E",  -- 826        st   t
        x"0086",  -- 827        ld   hu
        x"4096",  -- 828        mul  ws
        x"106E",  -- 829        add  t
        x"806E",  -- 830        st   t
        x"008F",  -- 831        ld   cu
        x"306E",  -- 832        sub  t
        x"5002",  -- 833        shr  1
        x"8290",  -- 834        st   >tw
        x"0087",  -- 835        ld   hv
        x"4095",  -- 836        mul  wc
        x"806E",  -- 837        st   t
        x"0085",  -- 838        ld   gv
        x"4096",  -- 839        mul  ws
        x"1090",  -- 840        add  cv
        x"306E",  -- 841        sub  t
        x"5002",  -- 842        shr  1
        x"8290",  -- 843        st   >tw
        x"0088",  -- 844        ld   ku
        x"4096",  -- 845        mul  ws
        x"8290",  -- 846        st   >tw
        x"0089",  -- 847        ld   kv
        x"4095",  -- 848        mul  wc
        x"8290",  -- 849        st   >tw
        x"0C14",  -- 850        ld   kxu[x]
        x"4095",  -- 851        mul  wc
        x"8290",  -- 852        st   >tw
        x"0C18",  -- 853        ld   kxv[x]
        x"4096",  -- 854        mul  ws
        x"806E",  -- 855        st   t
        x"00A9",  -- 856        ld   zero
        x"306E",  -- 857        sub  t
        x"8290",  -- 858        st   >tw
        x"00A9",  -- 859        ld   zero
        x"8290",  -- 860        st   >tw
        x"008C",  -- 861        ld   ll
        x"10D7",  -- 862        add  c24576
        x"8284",  -- 863        st   >ty
        x"0072",  -- 864        ld   tth
        x"8288",  -- 865        st   >tp
        x"008D",  -- 866        ld   an
        x"10B5",  -- 867        add  c512
        x"8284",  -- 868        st   >ty
        x"007B",  -- 869        ld   sl
        x"8288",  -- 870        st   >tp
        x"00D1",  -- 871        ld   c12985
        x"308C",  -- 872        sub  ll
        x"D36B",  -- 873        jn   fa1
        x"00A9",  -- 874        ld   zero
        x"806E",  -- 875 fa1    st   t
        x"3099",  -- 876        sub  fn
        x"D370",  -- 877        jn   fa2
        x"0099",  -- 878        ld   fn
        x"C371",  -- 879        jmp  fa3
        x"006E",  -- 880 fa2    ld   t
        x"10CA",  -- 881 fa3    add  c8191
        x"806E",  -- 882        st   t
        x"106E",  -- 883        add  t
        x"806E",  -- 884        st   t
        x"106E",  -- 885        add  t
        x"806E",  -- 886        st   t
        x"0097",  -- 887        ld   bb
        x"406E",  -- 888        mul  t
        x"8098",  -- 889        st   fd
        x"00A9",  -- 890        ld   zero
        x"809F",  -- 891        st   ff
        x"0009",  -- 892        ld   h5+1
        x"30C5",  -- 893        sub  c6553
        x"D39A",  -- 894        jn   spec
        x"30C5",  -- 895        sub  c6553
        x"D38E",  -- 896        jn   bone
        x"30C5",  -- 897        sub  c6553
        x"D390",  -- 898        jn   ice
        x"30C5",  -- 899        sub  c6553
        x"D388",  -- 900        jn   inks
        x"00A4",  -- 901 white  ld   awh
        x"809E",  -- 902        st   ka
        x"C109",  -- 903        jmp  col
        x"007D",  -- 904 inks   ld   pl
        x"30AB",  -- 905        sub  one
        x"D385",  -- 906        jn   white
        x"00A3",  -- 907        ld   are
        x"809E",  -- 908        st   ka
        x"C109",  -- 909        jmp  col
        x"00A1",  -- 910 bone   ld   abo
        x"C391",  -- 911        jmp  lin1
        x"00A2",  -- 912 ice    ld   aic
        x"809E",  -- 913 lin1   st   ka
        x"009B",  -- 914        ld   be
        x"E395",  -- 915        jp   lin3
        x"00A9",  -- 916        ld   zero
        x"30C0",  -- 917 lin3   sub  c4096
        x"D398",  -- 918        jn   lin4
        x"00AA",  -- 919        ld   mone
        x"10C0",  -- 920 lin4   add  c4096
        x"C3AB",  -- 921        jmp  frac
        x"00A0",  -- 922 spec   ld   akn
        x"809E",  -- 923        st   ka
        x"009A",  -- 924        ld   hue
        x"E39F",  -- 925        jp   spec1
        x"10D7",  -- 926        add  c24576
        x"30D7",  -- 927 spec1  sub  c24576
        x"E3A2",  -- 928        jp   spec2
        x"10D7",  -- 929        add  c24576
        x"30C0",  -- 930 spec2  sub  c4096
        x"D3AA",  -- 931        jn   spec3
        x"806E",  -- 932        st   t
        x"009E",  -- 933        ld   ka
        x"10AD",  -- 934        add  three
        x"809E",  -- 935        st   ka
        x"006E",  -- 936        ld   t
        x"C3A2",  -- 937        jmp  spec2
        x"10C0",  -- 938 spec3  add  c4096
        x"806E",  -- 939 frac   st   t
        x"106E",  -- 940        add  t
        x"806E",  -- 941        st   t
        x"106E",  -- 942        add  t
        x"806E",  -- 943        st   t
        x"106E",  -- 944        add  t
        x"806E",  -- 945        st   t
        x"106E",  -- 946        add  t
        x"809F",  -- 947        st   ff
        x"C109",  -- 948        jmp  col
        x"0071",  -- 949 next   ld   th
        x"500E",  -- 950        shr  7
        x"8072",  -- 951        st   tth
        x"008E",  -- 952 step   ld   i
        x"30AB",  -- 953        sub  one
        x"E3C0",  -- 954        jp   step1
        x"0074",  -- 955        ld   fl                  ; from layer 0 to 1: 0.93 + 0.07 fl
        x"1074",  -- 956        add  fl
        x"40C1",  -- 957        mul  c4588
        x"10E2",  -- 958        add  c60948
        x"C3C5",  -- 959        jmp  step2
        x"0097",  -- 960 step1  ld   bb
        x"40C1",  -- 961        mul  c4588
        x"806E",  -- 962        st   t
        x"0097",  -- 963        ld   bb
        x"306E",  -- 964        sub  t
        x"8097",  -- 965 step2  st   bb
        x"008E",  -- 966        ld   i
        x"10AB",  -- 967        add  one
        x"808E",  -- 968        st   i
        x"30AE",  -- 969        sub  c7                  ; layer i reads the i-th moment back; behind the sixth the oldest again
        x"E3CE",  -- 970        jp   step3
        x"0077",  -- 971        ld   w
        x"308E",  -- 972        sub  i
        x"807B",  -- 973        st   sl
        x"00AB",  -- 974 step3  ld   one
        x"307D",  -- 975        sub  pl
        x"807D",  -- 976        st   pl
        x"008D",  -- 977        ld   an
        x"108B",  -- 978        add  tw
        x"808D",  -- 979        st   an
        x"009B",  -- 980        ld   be
        x"10B6",  -- 981        add  c585
        x"809B",  -- 982        st   be
        x"009A",  -- 983        ld   hue
        x"30BE",  -- 984        sub  c2826
        x"809A",  -- 985        st   hue
        x"0099",  -- 986        ld   fn
        x"30BD",  -- 987        sub  c2731
        x"8099",  -- 988        st   fn
        x"008C",  -- 989        ld   ll
        x"108A",  -- 990        add  ls
        x"808C",  -- 991        st   ll
        x"30D3",  -- 992        sub  c21176
        x"E3E5",  -- 993        jp   last
        x"008E",  -- 994        ld   i
        x"30AF",  -- 995        sub  twelve
        x"D301",  -- 996        jn   layer
        x"00E3",  -- 997 last   ld   cE000
        x"8290",  -- 998        st   >tw
        x"C3E7",  -- 999 halt   jmp  halt
        others => x"0000"
        -- >>>
    );
    ---------------------------------------------------------------------------

    signal s_lvq  : std_logic_vector(31 downto 0) := (others => '0');
    signal s_caq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_cbq  : std_logic_vector(15 downto 0) := (others => '0');
    signal m_q0, m_q1, m_q2, m_q3 : std_logic_vector(C_MB - 1 downto 0) := (others => '0');
    signal s_ltq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_clq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_dlq  : std_logic_vector(15 downto 0) := (others => '0');
    signal b_qa0, b_qa1 : std_logic_vector(7 downto 0) := (others => '0');
    signal b_qb0, b_qb1 : std_logic_vector(15 downto 0) := (others => '0');
    signal b_qk0, b_qk1 : std_logic_vector(7 downto 0) := (others => '0');
    signal s_pmq  : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_lv  : signal is true;
    attribute no_rw_check of r_ca  : signal is true;
    attribute no_rw_check of r_cb  : signal is true;
    attribute no_rw_check of r_m0  : signal is true;
    attribute no_rw_check of r_m1  : signal is true;
    attribute no_rw_check of r_m2  : signal is true;
    attribute no_rw_check of r_m3  : signal is true;
    attribute no_rw_check of r_lt  : signal is true;
    attribute no_rw_check of r_cl  : signal is true;
    attribute no_rw_check of r_dl  : signal is true;
    attribute no_rw_check of r_fa0 : signal is true;
    attribute no_rw_check of r_fa1 : signal is true;
    attribute no_rw_check of r_fb0 : signal is true;
    attribute no_rw_check of r_fb1 : signal is true;
    attribute no_rw_check of r_bk0 : signal is true;
    attribute no_rw_check of r_bk1 : signal is true;
    attribute no_rw_check of r_pm  : signal is true;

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
    signal s1_c, s2_c : unsigned(9 downto 1) := (others => '0');       -- colour: Cb of an even pixel, Cr of an odd one
    signal s3_c, s4_c : std_logic_vector(8 downto 0) := (others => '0');   -- colour with its source chosen, signed
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s5_y   : unsigned(9 downto 0) := (others => '0');
    signal s_av   : std_logic_vector(6 downto 5) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '0');        -- the pixel at t7
    signal s_x0   : std_logic := '0';
    signal s_ln   : unsigned(1 downto 0) := (others => '0');         -- the active line, 0 at the top: its place in a row of blocks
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

    -- the live picture at the engine's end
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_P - 4) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto C_P) := (others => '1');
    signal l0_y, l1_y : unsigned(9 downto 0) := (others => '0');       -- the live light, black = 0
    signal l0_c, l2_c : signed(8 downto 0) := (others => '0');       -- its colour, a pixel ahead of it
    signal l1_ca  : signed(11 downto 0) := (others => '0');
    signal l1_cb  : signed(12 downto 0) := (others => '0');
    signal l1_d   : signed(10 downto 0) := (others => '0');
    signal l2_pa  : signed(13 downto 0) := (others => '0');
    signal l2_pb  : signed(14 downto 0) := (others => '0');
    signal l_y    : unsigned(9 downto 0) := (others => '0');

    -- cell clock
    signal c_h    : unsigned(4 downto 0) := (others => '0');         -- the clock within a cell, 0 when its first pixel is at t6
    signal c_s    : unsigned(1 downto 0) := (others => '0');
    signal c_g, c_gp : unsigned(6 downto 0) := (others => '0');      -- its column; the one before
    signal c_run, c_pre, c_v1, c_end : std_logic := '0';
    signal c_go1, c_go : std_logic := '0';                           -- a line of its own in vertical blanking
    signal c_st   : std_logic := '0';                                -- this clock's look belongs to the hold (clock 0) or to p_red (clock 1)
    signal z_run  : std_logic := '0';                                -- nine lines of its own after every field
    signal z_n    : unsigned(3 downto 0) := (others => '0');
    signal k_fy   : unsigned(21 downto 0) := (others => '0');        -- rows of cells, 6.16, at this line
    signal k_l0, k_l1, k_r1, k_r2 : std_logic := '0';                -- first / second line of a row; a row above it, two rows
    signal k_ls   : unsigned(1 downto 0) := (others => '0');
    signal k_ln   : unsigned(3 downto 0) := (others => '0');         -- lines of the row counted so far
    signal k_cnt, k_fst : std_logic := '0';
    signal m_fy   : unsigned(21 downto 0) := (others => '0');        -- the row of the map under the line being prepared, 6.16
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

    -- the passes: q(k) = k clocks after a cell's first one
    signal q_a, q_b : std_logic := '0';                              -- this line does pass A, pass B
    signal q_f    : std_logic := '0';                                -- pass B for the last time in this row: all the way to the new value
    signal k_lc   : unsigned(1 downto 0) := (others => '0');         -- the line within a row of cells, by fours
    signal s_bw   : unsigned(5 downto 0) := (others => '1');         -- how much of the way a cell goes, 64ths
    signal s_go   : std_logic := '0';                                -- it goes
    signal q      : std_logic_vector(17 downto 1) := (others => '0');
    signal q_c0, q_top : std_logic := '0';
    signal s_cb0  : unsigned(6 downto 0);
    signal s_cw   : unsigned(6 downto 0) := (others => '0');         -- the column being finished (from q(8) on)
    signal x_a    : signed(12 downto 0) := (others => '0');
    signal x_b    : unsigned(5 downto 0) := (others => '0');
    signal x_p    : signed(18 downto 0);                             -- the product: two halves, added where it is used
    signal x_pl, x_ph : signed(15 downto 0) := (others => '0');
    signal x_s0, x_r : unsigned(11 downto 0) := (others => '0');
    signal x_rn   : std_logic := '0';
    signal s_h, s_bq : unsigned(11 downto 0) := (others => '0');
    signal s_pl   : signed(12 downto 0) := (others => '0');
    signal s_gs   : signed(19 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := (others => '0');
    signal s_mrm  : unsigned(5 downto 0);                            -- the row being written, less two: twice its row of the ring
    signal s_pw   : unsigned(11 downto 0) := (others => '0');        -- the level of the cell before (to the right)
    signal s_p2   : unsigned(11 downto 0) := (others => '0');        -- the second state down, of the row above
    signal s_ym   : unsigned(11 downto 0) := (others => '0');        -- what goes across: on odd rows the mean of this row and the one above
    signal n_dx, n_dy : unsigned(6 downto 0) := (others => '0');     -- its own scene
    signal n_mx, n_mn : unsigned(5 downto 0) := (others => '0');
    signal n_r, n_r2 : unsigned(8 downto 0) := (others => '0');
    signal n_t3, n_t : signed(8 downto 0) := (others => '0');
    signal s_hv   : unsigned(11 downto 0) := to_unsigned(1720, 12);
    signal s_mvr  : unsigned(5 downto 0) := (others => '0');         -- the row being written
    signal s_old  : unsigned(C_PB - 1 downto 0) := (others => '0');  -- the map's old value
    signal s_olw  : std_logic_vector(C_MB - 1 downto 0) := (others => '0');   -- the same, kept for the write (at SD s_old is the next cell's by then)
    signal s_mwa  : unsigned(C_SB + 7 downto 0) := (others => '0');
    signal s_mwd  : std_logic_vector(C_MB - 1 downto 0) := (others => '0');
    signal s_mwe  : std_logic_vector(3 downto 0) := (others => '0');

    -- cells beyond a line
    signal s_thr  : unsigned(9 downto 0) := to_unsigned(128, 10);    -- the line, counted from the dark end or (s_inv) from the light end
    signal s_inv  : std_logic := '0';
    signal s_byd, s_smp : std_logic := '0';
    signal s_cnt  : unsigned(9 downto 0) := (others => '0');         -- stops at 512

    -- the processor
    signal c_on   : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(C_PMA - 1 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad   : unsigned(8 downto 0);
    signal c_ra   : unsigned(C_PMA - 1 downto 0);
    signal c_xr   : std_logic_vector(1 downto 0) := "00";
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal w_x, w_thr, w_low, w_g, w_ta, w_tw, w_tp, w_ty, w_tc, w_fc, w_cam, w_nc, w_sa, w_sc, w_kt, w_cx, w_cy : std_logic;

    -- what it hands out
    signal s_low  : unsigned(11 downto 0) := to_unsigned(512, 12);   -- the dark bound
    signal s_g    : unsigned(11 downto 0) := to_unsigned(364, 12);   -- gain x 256
    signal s_cam  : unsigned(6 downto 0) := to_unsigned(64, 7);      -- camera strength, 0 .. 64
    signal s_nc   : unsigned(6 downto 0) := (others => '0');         -- 64 - that
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s
    signal s_sa   : unsigned(7 downto 0) := to_unsigned(80, 8);      -- shade at a hole's edge, 128 = 1
    signal s_sp   : std_logic := '0';                                -- in steps
    signal s_sc   : unsigned(5 downto 0) := to_unsigned(32, 6);      -- how fast it rises with the height
    signal s_vs   : std_logic := '0';                                -- heights are counted twice as fine
    signal s_kt   : unsigned(8 downto 0) := to_unsigned(256, 9);     -- where the live picture ends
    signal s_ncx, s_ncy : unsigned(6 downto 0) := to_unsigned(40, 7);   -- the middle of its own scene
    signal x_ty   : std_logic_vector(7 downto 0) := (others => '0');
    signal x_tc   : unsigned(6 downto 0) := (others => '0');         -- the layers' table and the colours': where and what to write
    signal x_cc   : unsigned(4 downto 0) := (others => '0');
    signal x_lwd  : std_logic_vector(15 downto 0) := (others => '0');
    signal x_lwe, x_cwe : std_logic := '0';

    -- the map on its way out
    signal s_bwa  : unsigned(7 downto 0) := (others => '0');
    signal s_bwd  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_bwe  : std_logic := '0';
    signal s_cba  : unsigned(7 downto 0);

    -- the walk along the line
    signal w_h    : unsigned(4 downto 0) := (others => '0');          -- its own clock within a cell, 0 when the first pixel is at C_P - 5
    signal w_run  : std_logic := '0';
    signal s_ws   : unsigned(3 downto 0) := to_unsigned(10, 4);       -- the clock of a cell when the slope of the next stretch is worked out; the
    signal s_wn   : unsigned(5 downto 0) := to_unsigned(21, 6);       -- stretch starts three later, in the middle of the cell. 512 / a cell's width
    signal s_wsl  : std_logic := '0';                                 -- now
    signal d_bd   : std_logic_vector(3 downto 1) := (others => '0');
    signal d_rp   : unsigned(6 downto 0) := (others => '0');
    signal d_rq, d_rl, d_l : unsigned(11 downto 0) := (others => '0');   -- the map's column to the right, this one, the one the stretch started from (8.4)
    signal d_sl   : signed(15 downto 0) := (others => '0');           -- step a pixel, 6 more bits below the point
    signal d_a    : signed(18 downto 0) := (others => '0');
    signal d_t    : unsigned(11 downto 0) := (others => '0');         -- the map at this pixel, 8.4 bits, at C_P - 3

    -- the layers' steps
    signal e_tb   : std_logic := '0';                                 -- the tables' bank in use
    signal e_bk   : std_logic := '0';                                 -- the blocks' bank that is shown
    signal e_row  : unsigned(8 downto 0) := (others => '0');          -- the row of blocks in work
    signal e_go   : std_logic := '0';
    signal e_pnd  : std_logic := '0';                                 -- the first one waits for the map
    signal f_rd, f_hd, f_pr, f_lu, f_lv, f_sh, f_ad, f_wk : std_logic := '0';   -- one of them at a time
    signal f_p, f_x : std_logic := '0';                               -- the first block / a block on (else a row down)
    signal f_j    : std_logic_vector(3 downto 1) := (others => '0');
    signal e_ta   : unsigned(6 downto 0) := (others => '0');
    signal e_e    : unsigned(2 downto 0) := (others => '0');          -- whole octaves of the scale, + 1
    signal e_cn   : unsigned(3 downto 0) := (others => '0');
    signal e_rw   : unsigned(8 downto 0) := (others => '0');
    signal e_nb   : unsigned(8 downto 0) := to_unsigned(481, 9);      -- blocks a line + 1
    signal e_wn   : unsigned(8 downto 0) := (others => '0');
    signal e_su, e_sv : signed(27 downto 0) := (others => '0');       -- the step, 12.16
    signal e_au, e_av : signed(27 downto 0) := (others => '0');       -- the place: 128 across the map, 64 down
    signal e_ae   : std_logic;
    signal e_ly   : unsigned(3 downto 0) := (others => '0');          -- the layer
    signal e_ju   : signed(6 downto 0) := (others => '0');            -- a quarter of a cell of the ring across its corner, to either side in turn
    signal e_jv   : signed(7 downto 0) := (others => '0');
    signal e_cz   : unsigned(6 downto 0) := (others => '0');          -- 16 x log2 of the scale, + 16
    signal e_th   : unsigned(7 downto 0) := (others => '0');
    signal e_an   : unsigned(5 downto 0) := (others => '0');          -- its turn
    signal e_v    : std_logic_vector(20 downto 1) := (others => '0'); -- a layer's look is at stage k
    signal e_z    : std_logic_vector(12 downto 1) := (others => '0'); -- one of p_red's
    signal e_zs   : std_logic_vector(5 downto 1) := (others => '0');  -- one of the hold's or p_red's

    -- the place of a look
    signal e1_u   : signed(17 downto 0) := (others => '0');
    signal e1_v   : signed(18 downto 0) := (others => '0');
    signal e1_r, e2_u, e2_v : unsigned(12 downto 0) := (others => '0');
    signal e2_mu, e2_mv, e3_mu, e3_mv, e4_mu, e4_mv : std_logic := '0';
    signal e2_ou, e2_ov, e3_ou, e3_ov, e4_ou, e4_ov, e2_far, e3_far, e4_far : std_logic := '0';
    signal e3_u, e4_u : unsigned(12 downto 0) := (others => '0');     -- 7.6
    signal e3_v, e4_v : unsigned(12 downto 0) := (others => '0');     -- 6.7
    signal a_re, a_ro : unsigned(4 downto 0);
    signal a_ce, a_co : unsigned(5 downto 0);
    signal a_sl   : unsigned(C_SB - 1 downto 0);                      -- the slot a look reads
    signal e_sl   : unsigned(C_SB - 1 downto 0) := (others => '0');   -- the layer's
    signal s_ww, s_wr, x_wwn, x_wrn, x_wwc, x_wrc : unsigned(C_SB - 1 downto 0) := (others => '0');   -- the slot written, the slot read as now; next field's
    signal s_tk   : std_logic := '0';                                 -- written and read as now differ (they always do): every cell is written
    signal z_rq   : std_logic := '0';
    signal w_ws, w_wr : std_logic;

    -- height and slope
    signal e5_sl, e5_sr, e5_fl, e5_zel, e5_zer, e5_zol, e5_zor : std_logic := '0';
    signal e5_wu, e6_wu, e7_wu : unsigned(C_WB - 1 downto 0) := (others => '0');
    signal e5_wv, e6_wv, e7_wv, e8_wv, e9_wv, e10_wv : unsigned(C_WB - 1 downto 0) := (others => '0');
    signal e5_n, e6_n, e7_n, e8_n, e9_n, e10_n : std_logic := '0';    -- the odd row is the upper one
    signal e5_i, e6_i, e7_i, e8_i, e9_i : std_logic := '0';           -- there is only the even row
    signal e6_el, e6_er, e6_ol, e6_or, e7_el, e7_ol : unsigned(C_PB - 1 downto 0) := (others => '0');
    signal e7_d0, e7_d1, e8_d0 : signed(C_PB downto 0) := (others => '0');
    signal e8_p0l, e8_p0h, e8_p1l, e8_p1h : signed(C_PB + 3 downto 0) := (others => '0');
    signal e8_cr  : signed(C_PB + 1 downto 0) := (others => '0');
    signal e9_t, e9_b, e10_t : unsigned(C_PB + 2 downto 0) := (others => '0');
    signal e9_pl, e9_ph : signed(C_PB + 4 downto 0) := (others => '0');
    signal e10_gx, e10_gy, e11_gy : signed(C_PB + 3 downto 0) := (others => '0');
    signal e11_pl : signed(C_PB + 6 downto 0) := (others => '0');
    signal e11_ph : signed(C_PB + 7 downto 0) := (others => '0');
    signal e12_h  : unsigned(C_PB + 2 downto 0) := (others => '0');
    -- their running means along the row
    signal a_gx0, a_gy0 : signed(C_PB + 3 downto 0) := (others => '0');
    signal a_gx1, a_gy1 : signed(C_PB + 5 downto 0) := (others => '0');
    signal a_h0   : unsigned(C_PB + 2 downto 0) := (others => '0');
    signal a_h1   : unsigned(C_PB + 4 downto 0) := (others => '0');
    signal e11_gx, e12_gy : signed(C_PB + 5 downto 0) := (others => '0');
    signal e13_h  : unsigned(C_PB + 4 downto 0) := (others => '0');

    -- distance and direction
    signal e12_n, e13_n, e15_n : unsigned(9 downto 0) := (others => '0');
    signal e13_lx, e14_lx, e14_ly, e15_lx, e15_ly, e16_ld, e16_mx : unsigned(7 downto 0) := (others => '0');
    signal e15_dl : signed(8 downto 0) := (others => '0');
    signal e16_i  : unsigned(4 downto 0) := (others => '0');
    signal e14_hd : signed(13 downto 0) := (others => '0');
    signal e12_sx, e13_sx, e14_sx, e15_sx, e16_sx, e17_sx, e13_sy, e14_sy, e15_sy, e16_sy, e17_sy : std_logic := '0';
    signal e17_lg : unsigned(8 downto 0) := (others => '0');
    signal e17_a  : unsigned(4 downto 0) := (others => '0');
    signal e17_lk, e18_lk : unsigned(8 downto 0) := (others => '0');
    signal e18_r  : unsigned(8 downto 0) := (others => '0');
    signal e18_d, e19_d, e20_d : unsigned(5 downto 0) := (others => '0');
    signal e19_l  : signed(9 downto 0) := (others => '0');
    signal e19_c, e20_c : unsigned(4 downto 0) := (others => '0');
    signal e20_q  : unsigned(4 downto 0) := (others => '0');
    signal e20_nr : std_logic := '0';
    signal s_kd   : unsigned(7 downto 0) := to_unsigned(153, 8);      -- for this raster: a distance's logarithm, a slope's
    signal s_ks   : unsigned(7 downto 0) := to_unsigned(135, 8);

    -- the blocks
    signal b_i    : unsigned(9 downto 0) := (others => '0');          -- the block at e19 (-3 .. 479)
    signal b_i1, b_wa : unsigned(8 downto 0) := (others => '0');
    signal b_v    : std_logic := '0';
    signal b_ra0, b_ra1 : unsigned(8 downto 0);
    signal b_wfd  : std_logic_vector(23 downto 0) := (others => '0');
    signal b_wbd  : std_logic_vector(7 downto 0) := (others => '0');
    signal b_wf, b_wb : std_logic := '0';

    -- a pixel. t7_.. its block's words; t11_.. and t15_.. the same, one and two blocks' time later, each part loaded when its stage needs it
    signal t7_a, t7_k : std_logic_vector(7 downto 0) := (others => '0');
    signal t7_b   : std_logic_vector(15 downto 0) := (others => '0');
    signal t11_a, t11_k : std_logic_vector(7 downto 0) := (others => '0');
    signal t11_b  : std_logic_vector(9 downto 0) := (others => '0');
    signal t8_c, t8_s : unsigned(3 downto 0) := (others => '0');
    signal t8_nc, t8_ns : std_logic := '0';
    signal t9_x   : signed(5 downto 0) := (others => '0');
    signal t9_y   : signed(6 downto 0) := (others => '0');
    signal t10_p, t11_p : signed(7 downto 0) := (others => '0');      -- how much nearer than the middle, 1/16 pixel
    signal t12_e  : signed(8 downto 0) := (others => '0');
    signal t12_ed : std_logic := '0';
    signal t13_q  : signed(8 downto 0) := (others => '0');
    signal t13_n  : std_logic := '1';                                -- its sign once more, turned round (two terms with one sign stall the router)
    signal t13_c  : unsigned(3 downto 0) := (others => '0');          -- cover, 0 .. 8
    signal t13_m  : unsigned(1 downto 0) := (others => '0');
    signal t14_e  : unsigned(2 downto 0) := (others => '0');
    signal t14_p  : signed(11 downto 0) := (others => '0');
    signal t15_s  : signed(9 downto 0) := (others => '0');
    signal t15_v  : unsigned(7 downto 0) := (others => '0');
    signal t15_f, t15_k, t15_bh : unsigned(3 downto 0) := (others => '0');
    signal t16_h  : signed(10 downto 0) := (others => '0');
    signal t17_h  : unsigned(7 downto 0) := (others => '0');          -- height
    signal t18_l, t18_h : unsigned(10 downto 0) := (others => '0');
    signal t19_p  : unsigned(6 downto 0) := (others => '0');
    signal t20_s  : unsigned(7 downto 0) := (others => '0');          -- shade, 128 = 1
    signal t21_yl, t21_yh : unsigned(11 downto 0) := (others => '0');
    signal t21_cl, t21_ch : signed(12 downto 0) := (others => '0');
    signal t22_y  : unsigned(9 downto 0) := (others => '0');          -- the front layer's light, and colour: Cb of an even pixel, Cr of an odd one
    signal t22_c, t23_c : signed(8 downto 0) := (others => '0');
    signal t20_c, t21_c, t22_cv, t23_cv : unsigned(3 downto 0) := (others => '0');
    signal t22_f  : std_logic := '0';                                -- the front layer has more than half of the pixel
    signal t23_y  : signed(10 downto 0) := (others => '0');
    signal t23_b  : unsigned(8 downto 0) := (others => '0');
    signal t24_y, t25_h : unsigned(9 downto 0) := (others => '0');   -- the layers
    signal t25_y, t25_c : signed(10 downto 0) := (others => '0');    -- from them to the live picture
    signal t25_hc : signed(8 downto 0) := (others => '0');
    -- colours
    signal s_cla  : unsigned(4 downto 0) := (others => '0');
    signal f_y8, b_y8 : unsigned(7 downto 0) := (others => '0');
    signal f_u8, f_v8, b_u8, b_v8 : signed(7 downto 0) := (others => '0');
    signal b_pb   : unsigned(10 downto 0) := (others => '0');
    signal b_sh   : unsigned(7 downto 0) := (others => '0');
    signal b_ml, b_mh : signed(12 downto 0) := (others => '0');
    signal b_y    : unsigned(8 downto 0) := (others => '0');          -- the layer behind: light, Cb, Cr
    signal b_u, b_w : signed(8 downto 0) := (others => '0');
    -- the live picture and where it ends
    signal l25_y  : unsigned(9 downto 0) := (others => '0');
    signal l24_c  : signed(11 downto 0) := (others => '0');
    signal l2_n   : std_logic := '1';
    signal l24_n  : std_logic := '1';                                -- its sign once more, turned round
    signal l25_c  : signed(9 downto 0) := (others => '0');
    signal k23_a, k24_a, k25_a : unsigned(10 downto 0) := (others => '0');
    signal k24_b  : unsigned(11 downto 0) := (others => '0');
    signal k25_f, k25_m : signed(9 downto 0) := (others => '0');
    signal k26_p  : signed(14 downto 0) := (others => '0');
    signal k27_c  : unsigned(4 downto 0) := (others => '0');
    signal k_e    : std_logic_vector(2 downto 0) := "000";

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- the picture's light, 0 .. 703
    signal s_ec   : signed(9 downto 0) := (others => '0');           -- its colour, a pixel ahead: Cb of an even one, Cr of an odd one
    signal s_oy0, s_oy1, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_oym  : unsigned(11 downto 0) := (others => '0');
    signal s_oc1, s_oc2, s_ocf, s_ocb : signed(9 downto 0) := (others => '0');
    signal s_ocm, s_ocn : signed(11 downto 0) := (others => '0');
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
            s1_y  <= unsigned(data_in.y);
            if (g_ph xor g_par) = '1' then             -- an even pixel (the hardware carries Cr on u and Cb on v)
                s1_c <= unsigned(data_in.v(9 downto 1));
            else
                s1_c <= unsigned(data_in.u(9 downto 1));
            end if;
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_y  <= s1_y;  s2_c <= s1_c;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
            s3_y  <= s2_y;
            s4_y  <= s3_y;
            if s_sw(4) = '1' then                      -- S11
                if (g_ph xor g_par) = '1' then
                    s3_c <= std_logic_vector(resize(s4_ou, 9));
                else
                    s3_c <= std_logic_vector(resize(s4_ov, 9));
                end if;
                s5_y <= s4_oy & "00";
            else
                s3_c <= (not s2_c(9)) & std_logic_vector(s2_c(8 downto 1));
                s5_y <= s4_y;
            end if;
            s4_c  <= s3_c;
            s_av  <= s_av(5) & g_avid;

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

            if s_av(6) = '1' and s_x0 = '0' then
                s_x <= (others => '0');
            else
                s_x <= s_x + 1;                        -- (runs on after the line: later stages use its low bits)
            end if;
            s_x0 <= s_av(6);
            if s_fld = '1' then
                s_ln <= (others => '0');
            elsif p_av(C_P - 1) = '0' and p_av(C_P) = '1' then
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
                if s_vc(1) = '1' then                                     -- (4 : 3 shows the middle: 240 units on)
                    o_vx <= to_unsigned(480, 13);
                end if;
            else
                o_vx <= o_vx + resize(s_vstep, 13);
            end if;
            -- the group in the pipe when the line starts is dropped
            if g_go = '1' then
                o_ok <= '0';
            elsif o_ph = 1 and g_avid = '1' and s_av(6) = '1' then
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
    -- The ring. Written with light and avid at t5, colour at t4 (so it is a pixel ahead), syncs at t2; read so that light and avid are
    -- at C_P - 4 in s_lvq. s_lvq(2): the first pixel.
    ---------------------------------------------------------------------------
    p_rlv : process(clk)
    begin
        if rising_edge(clk) then
            r_lv(to_integer(s_wp)) <= std_logic_vector(s5_y) & s4_c & "000000000" & s_av(5) & (s_av(5) and not s_av(6)) & s2_vs & s2_hs;
            s_lvq <= r_lv(to_integer(s_wp - (C_P - 10)));
        end if;
    end process;

    -- the syncs go on through r_dl (p_rdl) and flip-flops, avid through flip-flops
    p_syn : process(clk)
    begin
        if rising_edge(clk) then
            p_hs <= p_hs(C_LAT - 2 downto C_P) & s_dlq(14);
            p_vs <= p_vs(C_LAT - 2 downto C_P) & s_dlq(15);
            p_av(C_LAT - 1 downto C_P - 3) <= p_av(C_LAT - 2 downto C_P - 4);
        end if;
    end process;
    p_av(C_P - 4) <= s_lvq(3);

    ---------------------------------------------------------------------------
    -- Camera strength: light + (own - light) (64 - K6) / 64, colour x K6 / 64, then x 1.33. The program's own picture is the map (d_t); it has
    -- no colour. The live light's black is taken off first.
    ---------------------------------------------------------------------------
    p_cam : process(clk)
        variable v_y : signed(17 downto 0);
        variable v_c : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            -- C_P - 3
            l0_y <= unsigned(s_lvq(31 downto 28)) - 1 & unsigned(s_lvq(27 downto 22));
            if s_lvq(31 downto 28) = "0000" then
                l0_y <= (others => '0');
            end if;
            l0_c <= signed(s_lvq(21 downto 13));
            -- C_P - 2
            l1_y  <= l0_y;
            l1_d  <= f_s(d_t(11 downto 2)) - f_s(l0_y);
            l1_ca <= f_mul(l0_c, s_cam(2 downto 0));
            l1_cb <= f_mul(l0_c, s_cam(6 downto 3));
            -- C_P - 1
            l2_pa <= f_mul(l1_d, s_nc(2 downto 0));
            l2_pb <= f_mac(f_s('0' & l1_y & "000"), l1_d, s_nc(6 downto 3));
            v_c   := resize(l1_ca, 16) + shift_left(resize(l1_cb, 16), 3);
            l2_c  <= v_c(14 downto 6);
            l2_n  <= not v_c(14);
            -- C_P
            v_y   := shift_left(resize(l2_pb, 18), 3) + resize(l2_pa, 18);
            l_y   <= unsigned(v_y(15 downto 6));
            l24_c <= resize(l2_c & "00", 12) + signed(std_logic_vector'((3 downto 0 => not l2_n) & std_logic_vector(l2_c(7 downto 0))));       -- x 5
            l24_n <= not l2_c(8);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The cell clock, and the lines of a row of cells.
    -- A row's first line (k_l0) does pass B of the row two above, its second (k_l1) pass A of the row above, whose cells are
    -- complete; its own cells are taken from the second line on. Every fourth line from line 3 on does pass B of the row above as well, and
    -- writes the cell only a part of the way to it: the base's way of sliding the border between two fields down a map that is read while it
    -- is written. Here the small picture written is read only when it is whole, so only the first-line pass counts, and it writes the whole
    -- value at every timing. After the last line nine lines of their own in blanking
    -- finish the map: B43, A44, B44, then rows 45, 46 and 47 from row 44's cells once more. The last of them also prepares line 0.
    ---------------------------------------------------------------------------
    p_cell : process(clk)
        variable v_ky : unsigned(16 downto 0);
        variable v_ls : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            c_end <= '0';
            c_go1 <= '0';
            c_go  <= c_go1;
            if (s_av(5) = '1' and s_av(6) = '0') or c_go = '1' then
                c_h   <= (others => '0');
                c_s   <= (others => '0');
                c_g   <= (others => '0');
                c_v1  <= '0';
                c_run <= '1';
                c_pre <= c_go;
                c_st  <= q_b;                                                   -- pass B: a look at the cell's old value
            else
                if c_h = s_cm1 then
                    c_h  <= (others => '0');
                    c_s  <= (others => '0');
                    c_gp <= c_g;
                    c_st <= c_run and q_b and not (c_g(6) and c_g(3) and c_g(2) and c_g(1) and c_g(0));     -- (not after the last)
                    if c_run = '1' then
                        c_g  <= c_g + 1;
                        c_v1 <= not c_pre;
                    end if;
                else
                    c_h <= c_h + 1;
                    if c_s = 2 then c_s <= (others => '0'); else c_s <= c_s + 1; end if;
                    c_st <= '0';
                    if c_h = 0 then
                        c_st <= c_run and not (c_g(6) and c_g(4));              -- a look at the row for the next line
                    end if;
                end if;
                if c_h = 8 and c_run = '1' and c_g(6) = '1' and c_g(4) = '1' then       -- one cell after the last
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
                c_go1 <= '1';
            elsif c_end = '1' and z_run = '1' then
                if z_n(3) = '1' then
                    z_run <= '0';
                else
                    z_n   <= z_n + 1;
                    c_go1 <= '1';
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
                k_lc <= (others => '0');
                k_r1 <= '0';
                k_r2 <= '0';
                k_ls <= (others => '0');
                k_ln <= (others => '0');
            elsif c_end = '1' and c_pre = '0' then
                k_fy <= (k_fy(21 downto 16) + v_ky(16 downto 16)) & v_ky(15 downto 0);
                k_l0 <= v_ky(16);
                k_l1 <= k_l0;
                k_lc <= k_lc + 1;
                if v_ky(16) = '1' then
                    k_lc <= (others => '0');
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

            -- which pass, and how far it goes
            if z_run = '1' then
                q_a <= z_n(0);
                q_b <= not z_n(0);
                q_f <= '1';
            else
                q_a <= k_l1 and k_r1;
                q_b <= (k_l0 and k_r2) or (k_lc(1) and k_lc(0) and k_r1);
                q_f <= k_l0;
            end if;
            s_bw <= "010000";
            if q_f = '1' then                                                   -- the pass that counts goes all the way at every timing: a cell
                s_bw <= "111111";                                               -- has four bits, and part of the way would leave it two steps off
            elsif s_il = '0' then
                if k_fy(15 downto 13) = "111" or (s_vc(1) = '1' and k_fy(15) = '1') then
                    s_bw <= "100000";
                elsif s_vc = "00" and (k_fy(15 downto 14) = "00" or k_fy(15 downto 13) = "010") then
                    s_bw <= "001000";
                end if;
            elsif s_vc = "00" and k_fy(15 downto 14) /= "11" then
                s_bw <= "001000";
            end if;
            q_top <= not k_r2 and not z_run;                                    -- the first row loads the states
            if c_end = '1' then
                if z_run = '1' and z_n(3) = '1' then
                    s_mvr <= (others => '0');
                elsif q_b = '1' and q_f = '1' then
                    s_mvr <= s_mvr + 1;
                end if;
            end if;

            -- the row going out, for the line after this one
            if c_end = '1' and (c_pre = '0' or z_n(3) = '1') then
                c_bk <= not c_bk;
            end if;
            if s_fld = '1' then
                m_fy <= C_RO;
            elsif c_end = '1' and (c_pre = '0' or z_n(3) = '1') then
                m_fy <= m_fy + resize(s_inc, 22);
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
    -- The passes: one subtract, one multiply, one add, three clocks each. q(k) = k clocks into a cell (on into the next one at SD).
    --   A, left to right:  3 the cell -> state 1    6 -> state 2                10 -> the step across, into the buffer at 14
    --   B, right to left:  3 buffer -> step back    6, 7 less the dark bound, x gain    11 camera strength, toward s_hv
    --                      14 from the map's old value a part of the way there, s_bw
    -- The same circuit serves the way out: at s_wsl the slope along the line (p_walk).
    -- A finished cell goes into the map at q(17), column s_cw of row s_mvr (s_cb0 has the column from q(0) to q(8), s_cw from q(9) to q(17)).
    -- A cell of the ring is the mean of two by two of these: on even rows A sends the mean of the row and the one above across (s_ym, at 9),
    -- and on even cells B takes the mean of the cell and the one to its right (s_w, at 10). Even rows' even cells are kept: row 2 m + 2 as
    -- row m of the ring. The steps down lag one row, so that mean is the scene at the middle of the ring's row.
    ---------------------------------------------------------------------------
    s_cb0 <= c_g when q_a = '1' else (not c_g) + 80;
    s_mrm <= s_mvr - 2;
    x_p   <= shift_left(resize(x_ph, 19), 3) + x_pl;
    s_wsl <= '1' when w_h = resize(s_ws, 5) and w_run = '1' else '0';

    p_pas : process(clk)
        variable v_t, v_s, v_m : unsigned(11 downto 0);
        variable v_ld : std_logic;
        variable v_w  : unsigned(11 downto 0);
        variable v_dx, v_dy : unsigned(5 downto 0);
        variable v_tr : unsigned(4 downto 0);
        variable v_pm : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            q <= q(16 downto 1) & '0';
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
            if s_wsl = '1' then
                v_t := d_rq; v_s := d_rl;
            elsif q_a = '1' then
                if q(3) = '1' then
                    v_t := v_m; v_s := unsigned(s_ca1(11 downto 0)); v_ld := q_top;
                elsif q(6) = '1' then
                    v_s := unsigned(s_ca1(11 downto 0)); v_ld := q_top;
                else
                    v_t := s_ym; v_s := s_h; v_ld := q_c0;
                end if;
            else
                if q(3) = '1' then
                    v_t := s_bq; v_s := s_h;
                    if c_g = 0 then v_ld := '1'; end if;
                elsif q(6) = '1' then
                    v_s := s_low;
                elsif q(14) = '1' then
                    v_s := (others => '0');
                    v_s(11 downto 12 - C_MB) := s_old(C_PB - 1 downto C_PB - C_MB);
                    v_s(11 - C_MB) := '1';
                else
                    v_t := s_hv; v_s := s_w;
                end if;
            end if;
            if q(7) = '0' then
                x_a <= f_s(v_t) - f_s(v_s);
            end if;
            if s_wsl = '1' then
                x_b <= s_wn;
            elsif v_ld = '1' then                                               -- the first of a row or a column (63/64 is near enough)
                x_b <= (others => '1');
            elsif q_a = '1' and (q(3) = '1' or q(6) = '1') then
                x_b <= C_BV;
            elsif q_a = '1' or q(3) = '1' then
                x_b <= C_BC;
            elsif q(6) = '1' then
                x_b <= s_g(5 downto 0);
            elsif q(7) = '1' then
                x_b <= s_g(11 downto 6);
            elsif q(14) = '1' then
                x_b <= s_bw;
            else
                x_b <= s_nc(5 downto 0) or (5 downto 0 => s_nc(6));
            end if;
            x_s0 <= v_s;
            x_rn <= '1';
            if s_wsl = '1' or (q_b = '1' and (q(6) = '1' or q(7) = '1')) then   -- (the product alone)
                x_s0 <= (others => '0');
                x_rn <= '0';
            end if;
            x_pl <= f_mul(x_a, x_b(2 downto 0));
            x_ph <= f_mac(signed('0' & x_s0 & x_rn & "00"), x_a, x_b(5 downto 3));
            x_r  <= unsigned(x_p(17 downto 6));

            if (q_a = '1' and q(13) = '1') or (q_a = '0' and q(6) = '1') then
                s_h <= x_r;
            end if;
            if q(6) = '1' then
                s_p2 <= unsigned(s_ca1(11 downto 0));
            end if;
            if q(9) = '1' then
                v_pm := ('0' & x_r) + ('0' & s_p2);
                if s_mvr(0) = '0' and q_top = '0' then s_ym <= v_pm(12 downto 1); else s_ym <= x_r; end if;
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
            if q(10) = '1' then                                                 -- (B comes from the right: the odd cell first)
                v_pm := ('0' & v_w) + ('0' & s_pw);
                if s_cw(0) = '0' then s_w <= v_pm(12 downto 1); else s_w <= v_w; end if;
                s_pw <= v_w;
            end if;

            -- its own scene, where the camera is turned down: a soft ball with a ring round it, 16 cells from middle to middle; r = max + 1/8 min + a half of (3 min - max) where that is above 0
            n_dx <= s_cb0 - s_ncx;
            n_dy <= resize(s_mvr, 7) - s_ncy;
            v_dx := n_dx(5 downto 0) xor (5 downto 0 => n_dx(6));
            v_dy := n_dy(5 downto 0) xor (5 downto 0 => n_dy(6));
            if v_dx > v_dy then
                n_mx <= v_dx; n_mn <= v_dy;
            else
                n_mx <= v_dy; n_mn <= v_dx;
            end if;
            n_r  <= resize(n_mx & "00", 9) + resize(n_mn(5 downto 1), 9);
            n_t3 <= signed(resize(n_mn & '0', 9) + resize(n_mn, 9));
            n_t  <= n_t3 - signed(resize(n_mx, 9));
            n_r2 <= n_r;
            if n_t(8) = '0' then
                n_r2 <= n_r + unsigned(n_t(7 downto 1));
            end if;
            v_tr := n_r2(4 downto 0) xor (4 downto 0 => not n_r2(5));
            if v_tr(4 downto 3) = "11" and v_tr(2 downto 1) /= "00" then v_tr := "11010"; end if;                -- (no brighter than the camera's white)
            if n_r2(8 downto 7) /= "00" or n_r2(6 downto 5) = "11" then v_tr := "00000"; end if;
            s_hv <= v_tr & "1000000";

            -- done: into the map, if it is a step or more away from the middle of the old value. So the camera's noise moves no edge
            if c_h = 6 then
                if s_mvr(1) = '0' then s_old <= e6_ol; else s_old <= e6_el; end if;
            end if;
            if q(15) = '1' then
                s_olw <= std_logic_vector(s_old(C_PB - 1 downto C_PB - C_MB));
                s_go <= '1';
                if C_MB = 8 then
                    if x_a(12 downto 4) = "000000000" or x_a(12 downto 4) = "111111111" then
                        s_go <= '0';
                    end if;
                else                                                            -- less than 5/8 of a step from the middle of the old value
                    if (x_a(12 downto 8) = "00000" and not (x_a(7) = '1' and x_a(6 downto 5) /= "00")) or
                       (x_a(12 downto 8) = "11111" and not (x_a(7) = '0' and x_a(6 downto 5) /= "11")) then
                        s_go <= '0';
                    end if;
                end if;
            end if;
            s_mwe <= "0000";
            if q(17) = '1' and q_b = '1' and (s_go = '1' or s_tk = '1') and s_mvr(0) = '0' and s_mvr(5 downto 1) /= 0 and s_cw(0) = '0' then      -- the rows and cells that carry the means
                s_mwe(0) <= s_mvr(1) and not s_cw(1);                           -- (row s_mvr / 2 - 1 of the ring: even where s_mvr(1) is set)
                s_mwe(1) <= s_mvr(1) and s_cw(1);
                s_mwe(2) <= not s_mvr(1) and not s_cw(1);
                s_mwe(3) <= not s_mvr(1) and s_cw(1);
            end if;
            s_mwa <= s_ww & f_bk(s_mrm(5 downto 2), s_cw(6 downto 2));
            if s_go = '1' then
                s_mwd <= std_logic_vector(x_r(11 downto 12 - C_MB));
            else
                s_mwd <= s_olw;                                                 -- (the other of the two takes the old value)
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Levels: how many cells of the smoothed picture lie beyond a line. The processor reads the count after the field and sets the next line.
    ---------------------------------------------------------------------------
    p_srv : process(clk)
    begin
        if rising_edge(clk) then
            s_smp <= q(6) and q_b and q_f and not c_pre;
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

    c_ad(8 downto 2) <= unsigned(c_ir(8 downto 2));
    c_ad(1) <= c_ir(1) or (c_ir(11) and c_xr(1));
    c_ad(0) <= c_ir(0) or (c_ir(10) and c_xr(0));
    c_ra    <= '0' & c_ad when c_ph(1) = '1' else c_pc;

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
                when 3      => c_in <= '0' & registers_in(7) & "00000";
                when 4      => c_in <= '0' & registers_in(3) & "00000";
                when 5      => c_in <= '0' & registers_in(4) & "00000";
                when 6      => c_in <= '0' & registers_in(5) & "00000";
                when 8      => c_in <= "000000" & std_logic_vector(s_cnt);
                when 9      => c_in <= x"000" & "00" & s_vc;
                when 10     => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 12     => c_in <= s_sw(3) & "000" & x"000";
                when 13     => c_in <= s_il & "000" & x"000";
                when 14     => c_in <= s_sw(1) & "000" & x"000";
                when 15     => c_in <= s_sw(2) & "000" & x"000";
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
    w_thr <= c_ow and c_ir(8) and c_ir(3);
    w_low <= c_ow and c_ir(8) and c_ir(2);
    w_g   <= c_ow and c_ir(8) and c_ir(1);
    w_ta  <= c_ow and c_ir(8) and c_ir(0);
    w_tw  <= c_ow and c_ir(7) and c_ir(4);
    w_tp  <= c_ow and c_ir(7) and c_ir(3);
    w_ty  <= c_ow and c_ir(7) and c_ir(2);
    w_tc  <= c_ow and c_ir(7) and c_ir(1);
    w_fc  <= c_ow and c_ir(7) and c_ir(0);
    w_cam <= c_ow and c_ir(6) and c_ir(4);
    w_nc  <= c_ow and c_ir(6) and c_ir(3);
    w_sa  <= c_ow and c_ir(6) and c_ir(2);
    w_sc  <= c_ow and c_ir(6) and c_ir(1);
    w_kt  <= c_ow and c_ir(6) and c_ir(0);
    w_cx  <= c_ow and c_ir(5) and c_ir(4);
    w_cy  <= c_ow and c_ir(5) and c_ir(3);
    w_ws  <= c_ow and c_ir(5) and c_ir(2);
    w_wr  <= c_ow and c_ir(5) and c_ir(1);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x   = '1' then c_xr  <= std_logic_vector(c_a(1 downto 0)); end if;
            if w_low = '1' then s_low <= unsigned(c_a(14 downto 3)); end if;
            if w_g   = '1' then s_g   <= unsigned(c_a(15 downto 4)); end if;
            if w_cam = '1' then s_cam <= unsigned(c_a(15 downto 9)); end if;
            if w_nc  = '1' then s_nc  <= unsigned(c_a(15 downto 9)); end if;
            if w_fc  = '1' then s_fc  <= unsigned(c_a(12 downto 0)); end if;
            if w_sa  = '1' then s_sa  <= unsigned(c_a(15 downto 8)); s_sp <= c_a(0); end if;
            if w_sc  = '1' then s_sc  <= unsigned(c_a(14 downto 9)); s_vs <= c_a(15); end if;
            if w_kt  = '1' then s_kt  <= unsigned(c_a(14 downto 6)); end if;
            if w_cx  = '1' then s_ncx <= unsigned(c_a(14 downto 8)); end if;
            if w_cy  = '1' then s_ncy <= unsigned(c_a(14 downto 8)); end if;
            if w_ty  = '1' then x_ty  <= std_logic_vector(c_a(15 downto 8)); end if;
            -- the ring's slots: worked out in one field for the next; they change when that field's map is finished
            if w_ws  = '1' then x_wwn <= unsigned(c_a(C_SB - 1 downto 0)); end if;
            if w_wr  = '1' then x_wrn <= unsigned(c_a(C_SB - 1 downto 0)); end if;
            if s_fld = '1' then
                x_wwc <= x_wwn;
                x_wrc <= x_wrn;
            end if;
            z_rq <= z_run;
            if z_rq = '1' and z_run = '0' then
                s_ww <= x_wwc;
                s_wr <= x_wrc;
                s_tk <= '0';
                if x_wwc /= x_wrc then s_tk <= '1'; end if;
            end if;

            -- the two tables. Their banks change at the field start: these are the numbers for the next field
            x_lwe <= w_tw or w_tp;
            if w_tc = '1' then
                x_lwd <= x_ty & std_logic_vector(c_a(15 downto 8));
            elsif w_tp = '1' then
                x_lwd <= x_ty & std_logic_vector(c_a(7 downto 0));
            else
                x_lwd <= std_logic_vector(c_a(15 downto 0));
            end if;
            x_cwe <= w_tc;
            if w_ta = '1' then
                x_tc <= (others => '0');
                x_cc <= (others => '0');
            else
                if x_lwe = '1' then x_tc <= x_tc + 1; end if;
                if x_cwe = '1' then x_cc <= x_cc + 1; end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The map's four banks, all read at the place of a look (p_plc)
    ---------------------------------------------------------------------------
    p_rm0 : process(clk)
    begin
        if rising_edge(clk) then
            if s_mwe(0) = '1' then
                r_m0(to_integer(s_mwa)) <= s_mwd;
            end if;
            m_q0 <= r_m0(to_integer(a_sl & f_bk(a_re(3 downto 0), a_ce(4 downto 0))));
        end if;
    end process;
    p_rm1 : process(clk)
    begin
        if rising_edge(clk) then
            if s_mwe(1) = '1' then
                r_m1(to_integer(s_mwa)) <= s_mwd;
            end if;
            m_q1 <= r_m1(to_integer(a_sl & f_bk(a_re(3 downto 0), a_co(4 downto 0))));
        end if;
    end process;
    p_rm2 : process(clk)
    begin
        if rising_edge(clk) then
            if s_mwe(2) = '1' then
                r_m2(to_integer(s_mwa)) <= s_mwd;
            end if;
            m_q2 <= r_m2(to_integer(a_sl & f_bk(a_ro(3 downto 0), a_ce(4 downto 0))));
        end if;
    end process;
    p_rm3 : process(clk)
    begin
        if rising_edge(clk) then
            if s_mwe(3) = '1' then
                r_m3(to_integer(s_mwa)) <= s_mwd;
            end if;
            m_q3 <= r_m3(to_integer(a_sl & f_bk(a_ro(3 downto 0), a_co(4 downto 0))));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The map for the next line, one column a cell: a look like the others, at a column's middle and the line's own row; it comes out at e12.
    -- Written into one bank of r_cb while the other is drawn; that RAM also keeps the row between the passes.
    ---------------------------------------------------------------------------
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

    p_red : process(clk)
    begin
        if rising_edge(clk) then
            s_bwe <= '0';
            if e_z(12) = '1' then
                s_bwa <= (not c_bk) & s_cw;
                s_bwd <= "0000" & std_logic_vector(e12_h) & '0';
                s_bwe <= '1';
            elsif q(14) = '1' then
                s_bwa <= f_th(s_cw);
                s_bwd <= "0000" & std_logic_vector(s_h);
                s_bwe <= q_a;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The walk along the line: from the middle of one cell straight to the middle of the next, d_l + d_a. d_a starts from 0 in every stretch,
    -- so nothing adds up along the line. It has a cell clock of its own, sixteen later than the other: d_t belongs beside the light at C_P - 1.
    ---------------------------------------------------------------------------
    p_walk : process(clk)
        variable v_e : std_logic;
    begin
        if rising_edge(clk) then
            case s_vc is
                when "00"   => s_ws <= to_unsigned(10, 4); s_wn <= to_unsigned(21, 6);
                when "01"   => s_ws <= to_unsigned(5, 4);  s_wn <= to_unsigned(32, 6);
                when others => s_ws <= to_unsigned(1, 4);  s_wn <= to_unsigned(57, 6);
            end case;
            if s_lvq(2) = '1' then
                w_h   <= (others => '0');
                w_run <= '1';
            else
                if w_h = s_cm1 then w_h <= (others => '0'); else w_h <= w_h + 1; end if;
                if p_av(C_P - 1) = '0' and p_av(C_P) = '1' then
                    w_run <= '0';
                end if;
            end if;
            -- in cell g: d_rl = column g, d_rq = g + 1. After a line the first two are fetched for the next one
            v_e := '0';
            if w_h = s_cm1 - 2 and (w_run = '1' or d_rp(6 downto 1) = 0) then
                v_e := '1';
            end if;
            if (p_av(C_P - 1) = '0' and p_av(C_P) = '1') or (c_end = '1' and c_pre = '1') then
                d_rp <= (others => '0');
            elsif v_e = '1' and d_rp /= 79 then
                d_rp <= d_rp + 1;
            end if;
            if v_e = '1' then
                d_rq <= unsigned(s_cbq(11 downto 0));
                d_rl <= d_rq;
            end if;

            d_bd <= d_bd(2 downto 1) & s_wsl;             -- (x_p two clocks later, the middle of the cell three)
            if w_run = '0' then
                d_sl <= (others => '0');
            elsif d_bd(2) = '1' then
                d_sl <= x_p(18 downto 3);
            end if;
            if w_run = '0' or d_bd(3) = '1' then
                d_l <= d_rl;
                d_a <= to_signed(63, 19);                 -- (rounds up: a stretch down to 0 must not end below it)
            else
                d_a <= d_a + resize(d_sl, 19);
            end if;
            d_t <= unsigned(signed(d_l) + d_a(17 downto 6));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The layers. While four lines are drawn, the row of blocks after them is worked out: layer after layer, from front to back, walks along it,
    -- one look a clock, from a block before the first to a block after the last. A layer's ten words:
    --   L, th | the first block's place | a row down | a block on | the jitter | L, th | its turn;    L = log2 of its scale + 1 (3.13)
    -- The steps come without their scale's whole octaves: they are shifted up by them. Place = first + row x down (nine bits, one a clock).
    ---------------------------------------------------------------------------
    p_rlt : process(clk)
    begin
        if rising_edge(clk) then
            if x_lwe = '1' then
                r_lt(to_integer(not e_tb & x_tc)) <= x_lwd;
            end if;
            s_ltq <= r_lt(to_integer(e_tb & e_ta));
        end if;
    end process;

    e_ae <= (f_ad and (f_p or e_rw(0))) or (f_wk and not c_st);

    p_ctl : process(clk)
        variable v_k  : unsigned(1 downto 0);
        variable v_n  : unsigned(2 downto 0);
        variable v_go : std_logic;
        variable v_sd, v_sh : std_logic;
    begin
        if rising_edge(clk) then
            v_sd := s_vc(1);
            case s_vc is
                when "00"   => e_nb <= to_unsigned(481, 9);
                when "01"   => e_nb <= to_unsigned(321, 9);
                when others => e_nb <= to_unsigned(181, 9);
            end case;

            f_rd <= '0';
            f_hd <= f_rd;
            f_pr <= '0';
            f_lu <= f_pr;
            f_lv <= f_lu;
            f_j  <= f_j(2 downto 1) & (f_lv and f_x);

            -- a layer's first word
            if f_hd = '1' then
                e_e  <= unsigned(s_ltq(15 downto 13));
                e_rw <= e_row;
                f_p  <= '1';
                f_x  <= '0';
                if s_ltq(15 downto 13) /= "111" then
                    f_pr <= '1';
                    e_ta <= e_ta + 1;
                end if;
            end if;
            if f_pr = '1' or f_lu = '1' or (f_lv = '1' and f_x = '1') or f_j(1) = '1' or f_j(2) = '1' then
                e_ta <= e_ta + 1;
            end if;
            if f_x = '0' then v_k := '0' & '1'; else v_k := "00"; end if;
            if f_p = '0' then v_k := v_k + ('0' & v_sd); end if;
            v_n := e_e + ('0' & v_k);
            if f_lv = '1' then
                e_cn <= f_p & v_n;
                f_sh <= '1';
            end if;
            if f_sh = '1' then
                e_cn <= e_cn - 1;
                if e_cn = 0 then
                    f_sh <= '0';
                    e_cn <= "1000";
                    if f_x = '1' then
                        f_wk <= '1';
                    else
                        f_ad <= '1';
                    end if;
                end if;
            end if;
            if f_ad = '1' then
                e_cn <= e_cn - 1;
                if f_p = '0' then
                    e_rw <= '0' & e_rw(8 downto 1);
                end if;
                if f_p = '1' or e_cn = 0 then
                    f_ad <= '0';
                    f_pr <= '1';
                    f_p  <= '0';
                    f_x  <= not f_p;
                end if;
            end if;
            if f_wk = '0' then
                e_wn <= e_nb;
            elsif c_st = '0' then
                e_wn <= e_wn - 1;
                if e_wn = 0 then
                    f_wk <= '0';
                    f_hd <= '1';
                end if;
            end if;

            -- step and place
            v_sh := f_ad;
            if f_sh = '1' and e_cn /= 0 then v_sh := '1'; end if;
            if f_lu = '1' then
                e_su <= resize(signed(s_ltq), 28);
            elsif v_sh = '1' then
                e_su <= e_su(26 downto 0) & '0';
            end if;
            if f_lv = '1' then
                e_sv <= resize(signed(s_ltq), 28);
            elsif v_sh = '1' then
                e_sv <= e_sv(26 downto 0) & '0';
            end if;
            if f_hd = '1' then
                e_au <= (others => '0');
                e_av <= (others => '0');
            elsif e_ae = '1' then
                e_au <= e_au + e_su;
                e_av <= e_av + e_sv;
            end if;

            -- what the later stages need of the layer: by now the last look of the one before it is done
            if f_lv = '1' and f_x = '1' then
                e_ly <= e_ly + 1;
            end if;
            if f_j(1) = '1' then
                e_ju <= to_signed(51, 7);
                e_jv <= to_signed(91, 8);
            elsif f_wk = '1' and c_st = '0' then
                e_ju <= not e_ju;
                e_jv <= not e_jv;
            end if;
            if f_j(2) = '1' then
                e_cz <= unsigned(s_ltq(15 downto 9));
                e_th <= unsigned(s_ltq(7 downto 0));
            end if;
            if f_j(3) = '1' then
                e_an <= unsigned(s_ltq(15 downto 10));
                e_sl <= unsigned(s_ltq(C_SB - 1 downto 0));
            end if;

            -- a new row
            v_go := '0';
            if s_fld = '1' then
                e_tb  <= not e_tb;
                e_row <= (others => '0');
                e_pnd <= '1';
            elsif e_pnd = '1' and z_run = '0' then
                e_pnd <= '0';
                v_go  := '1';
            end if;
            if g_go = '1' and s_ln = 0 then
                e_bk  <= not e_bk;
                e_row <= e_row + 1;
                e_pnd <= '0';
                v_go  := '1';
            end if;
            e_go <= v_go;
            if v_go = '1' then
                f_rd <= '1';
                e_ta <= (others => '0');
                e_ly <= (others => '1');
            end if;
            if v_go = '1' or s_fld = '1' then
                f_hd <= '0'; f_pr <= '0'; f_lu <= '0'; f_lv <= '0'; f_sh <= '0'; f_ad <= '0'; f_wk <= '0';
                f_j  <= "000";
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The place of a look. e1 its offset, e2 folded back at the borders (S7 on) or where it is beyond them, e3 and e4 in cells of the ring:
    -- 40 / 128 and 45 / 128 (a cell of the ring is two by two cells of the map).
    -- The hold's and p_red's looks come in on the way: their row at e2, their column at e4.
    ---------------------------------------------------------------------------
    p_plc : process(clk)
        variable v_u : unsigned(15 downto 0);
        variable v_v : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            e_v  <= e_v(19 downto 1) & (f_wk and not c_st);
            if e_go = '1' then
                e_v <= (others => '0');
            end if;
            e_zs <= e_zs(4 downto 1) & c_st;
            e_z  <= e_z(11 downto 1) & '0';
            if c_h = 1 then
                e_z(1) <= c_st;
            end if;

            e1_u <= e_au(27 downto 10) + resize(e_ju, 18);
            e1_v <= e_av(27 downto 9) + resize(e_jv, 19);
            if c_h = 0 then
                e1_r <= resize((s_mvr - 1) & "0000000", 13);                    -- (the middle of row s_mvr / 2 - 1 of the ring)
            else
                e1_r <= m_fy(21 downto 9);
            end if;

            e2_u  <= unsigned(e1_u(12 downto 0)) xor (12 downto 0 => e1_u(13));
            e2_mu <= e1_u(13) and not e_zs(1);
            if e_zs(1) = '1' then
                e2_v <= e1_r;
            else
                e2_v <= unsigned(e1_v(12 downto 0)) xor (12 downto 0 => e1_v(13));
            end if;
            e2_mv  <= e1_v(13) and not e_zs(1);
            e2_ou  <= '0';
            e2_ov  <= '0';
            e2_far <= '0';
            if s_sw(0) = '0' and e_zs(1) = '0' then
                if e1_u(17 downto 13) /= "00000" then e2_ou <= '1'; end if;
                if e1_v(18 downto 13) /= "000000" then e2_ov <= '1'; end if;
                -- (half a picture away and more: nothing. So the look never comes back in over the far border)
                if e1_u(17 downto 13) /= "00000" and e1_u(17 downto 12) /= "000010" and e1_u(17 downto 12) /= "111111" then
                    e2_far <= '1';
                end if;
                if e1_v(18 downto 13) /= "000000" and e1_v(18 downto 12) /= "0000010" and e1_v(18 downto 12) /= "1111111" then
                    e2_far <= '1';
                end if;
            end if;

            v_u  := resize(e2_u & "00", 16) + resize(e2_u, 16);
            e3_u <= '0' & v_u(15 downto 4);
            e3_v <= e2_v - (("00" & e2_v(12 downto 2)) and (12 downto 0 => not e_zs(2)));
            e3_mu <= e2_mu; e3_mv <= e2_mv; e3_ou <= e2_ou; e3_ov <= e2_ov; e3_far <= e2_far;

            if e_zs(3) = '1' and c_h = 3 then                                   -- the hold: the middle of the ring's cell
                e4_u <= resize((('0' & s_cb0) + 1) & "00000", 13);
            elsif e_zs(3) = '1' then                                            -- the column for the next line: the middle of the map's cell
                e4_u <= resize(s_cb0 & "10000", 13);
            else
                e4_u <= e3_u;
            end if;
            v_v  := e3_v - (("0000" & e3_v(12 downto 4)) and (12 downto 0 => not e_zs(3)));
            e4_v <= '0' & v_v(12 downto 1);
            e4_mu <= e3_mu; e4_mv <= e3_mv; e4_ou <= e3_ou; e4_ov <= e3_ov; e4_far <= e3_far;
        end if;
    end process;

    a_sl <= s_wr when e_zs(4) = '1' else e_sl;

    -- the four cells around it: two rows and two columns, one even and one odd of each; middles lie at .5
    a_ce <= e4_u(12 downto 7) + ("00000" & (e4_u(6) and e4_u(5)));
    a_co <= e4_u(12 downto 7) - ("00000" & not (e4_u(6) or e4_u(5)));
    a_re <= e4_v(12 downto 8) + ("0000" & (e4_v(7) and e4_v(6)));
    a_ro <= e4_v(12 downto 8) - ("0000" & not (e4_v(7) or e4_v(6)));

    ---------------------------------------------------------------------------
    -- Height and slopes between the four, straight. e6: the left and right cell of both rows (S8: light and dark change places), e9: both rows at
    -- the place, e10: the slopes, e12: the height. Then a running mean 1 2 1 over the looks along the row, which lay a quarter of a cell to either
    -- side across the corner in turn: it takes the creases off the cells. With S7 off all beyond the map's border is a hole: the height
    -- falls to 0 over one cell beyond it.
    ---------------------------------------------------------------------------
    p_ev1 : process(clk)
        variable v_lo, v_hi, v_top, v_bot, v_oc, v_or, v_zl, v_zh, v_ze, v_zo, v_al, v_x : std_logic;
        variable v_l1, v_h1, v_t1, v_xu, v_xv : std_logic;
        variable v_l, v_r : std_logic_vector(C_PB - 1 downto 0);
        variable v_p : signed(C_PB + 4 downto 0);
        variable v_g : signed(C_PB + 4 downto 0);
        variable v_h : unsigned(C_PB + 3 downto 0);
        variable v_s : signed(C_PB + 7 downto 0);
        variable v_t : unsigned(C_PB + 4 downto 0);
    begin
        if rising_edge(clk) then
            -- e5: which is which
            v_oc := e4_u(6) xor e4_u(5);                                        -- the right one of the two columns is odd; the lower of the two rows
            v_or := e4_v(7) xor e4_v(6);
            v_lo := '0'; v_hi := '0'; v_top := '0'; v_bot := '0'; v_l1 := '0'; v_h1 := '0'; v_t1 := '0';
            if e4_u(12 downto 5) = 0 then v_lo := '1'; end if;
            if e4_u(12 downto 6) = 0 then v_l1 := '1'; end if;                                               -- the first cell, the last
            if e4_u(11) = '1' and e4_u(8 downto 6) = "111" then v_h1 := '1'; end if;
            if e4_u(11) = '1' and e4_u(8 downto 5) = "1111" then v_hi := '1'; end if;                        -- 39.5 and more
            if e4_v(12 downto 6) = 0 then v_top := '1'; end if;
            if e4_v(12 downto 7) = 0 then v_t1 := '1'; end if;
            if e4_v(11) = '1' and e4_v(9) = '1' and (e4_v(8) = '1' or e4_v(7 downto 6) = "11") then v_bot := '1'; end if;   -- 21.5 and more: the last row and the one above it
            e5_sr <= ((v_oc xor e4_mu) and not v_lo) or v_hi;
            e5_sl <= (not (v_oc xor e4_mu) and not v_lo) or v_hi;
            e5_fl <= s_sw(1) and not e_zs(4);
            -- S7 off: up to the border the picture keeps its last cell, beyond it it falls to 0 over one cell (there the weight counts from
            -- the border, not from a cell's middle), further out it is 0
            v_xu := e4_ou and (v_l1 or v_h1);
            v_xv := e4_ov and v_t1;
            e5_wu <= ((e4_u(5) xnor v_xu) & e4_u(4 downto 0)) xor (5 downto 0 => e4_mu);
            e5_wv <= ((e4_v(6) xnor v_xv) & e4_v(5 downto 1)) xor (5 downto 0 => (not v_or) xor (e4_ov and v_top));
            e5_n  <= not (v_or xor e4_mv) xor (e4_ov and v_top);
            e5_i  <= v_top and not e4_ov;
            v_al := '0'; v_zl := '0'; v_zh := '0'; v_ze := '0'; v_zo := '0';
            if s_sw(0) = '0' and e_zs(4) = '0' then
                if e4_far = '1' or (e4_ou = '1' and v_l1 = '0' and v_h1 = '0') or (e4_ov = '1' and v_t1 = '0' and v_bot = '0') then
                    v_al := '1';
                end if;
                v_zl := v_h1 and e4_ou;                                         -- the lower of the two columns
                v_zh := v_l1 and e4_ou;
                v_zo := (v_t1 or v_bot) and e4_ov;                              -- the odd row: -1 or 1 at the top, the one above the last at the bottom
            end if;
            if e4_mu = '1' then                                                 -- (left and right on the screen)
                v_x := v_zl; v_zl := v_zh; v_zh := v_x;
            end if;
            e5_zel <= v_al or v_ze or v_zl;
            e5_zer <= v_al or v_ze or v_zh;
            e5_zol <= v_al or v_zo or v_zl;
            e5_zor <= v_al or v_zo or v_zh;

            -- e6
            if e5_sl = '1' then v_l := f_pd(m_q1); else v_l := f_pd(m_q0); end if;
            if e5_sr = '1' then v_r := f_pd(m_q1); else v_r := f_pd(m_q0); end if;
            e6_el <= unsigned(v_l xor (C_PB - 1 downto 0 => e5_fl));
            e6_er <= unsigned(v_r xor (C_PB - 1 downto 0 => e5_fl));
            if e5_sl = '1' then v_l := f_pd(m_q3); else v_l := f_pd(m_q2); end if;
            if e5_sr = '1' then v_r := f_pd(m_q3); else v_r := f_pd(m_q2); end if;
            e6_ol <= unsigned(v_l xor (C_PB - 1 downto 0 => e5_fl));
            e6_or <= unsigned(v_r xor (C_PB - 1 downto 0 => e5_fl));
            if e5_zel = '1' then e6_el <= (others => '0'); end if;
            if e5_zer = '1' then e6_er <= (others => '0'); end if;
            if e5_zol = '1' then e6_ol <= (others => '0'); end if;
            if e5_zor = '1' then e6_or <= (others => '0'); end if;
            e6_wu <= e5_wu; e6_wv <= e5_wv; e6_n <= e5_n; e6_i <= e5_i;

            -- e7: the differences along the rows
            e7_d0 <= f_s(e6_er) - f_s(e6_el);
            e7_d1 <= f_s(e6_or) - f_s(e6_ol);
            e7_el <= e6_el; e7_ol <= e6_ol;
            e7_wu <= e6_wu; e7_wv <= e6_wv; e7_n <= e6_n; e7_i <= e6_i;

            -- e8
            e8_p0l <= f_mul(e7_d0, e7_wu(2 downto 0));
            e8_p0h <= f_mac(f_s(e7_el & "000"), e7_d0, e7_wu(5 downto 3));
            e8_p1l <= f_mul(e7_d1, e7_wu(2 downto 0));
            e8_p1h <= f_mac(f_s(e7_ol & "000"), e7_d1, e7_wu(5 downto 3));
            e8_cr  <= resize(e7_d1, C_PB + 2) - resize(e7_d0, C_PB + 2);
            if e7_i = '1' then
                e8_cr <= (others => '0');
            end if;
            e8_d0 <= e7_d0;
            e8_wv <= e7_wv; e8_n <= e7_n; e8_i <= e7_i;

            -- e9: both rows' heights, 8.3
            v_p  := resize(e8_p0h, C_PB + 5) + resize(e8_p0l(C_PB + 3 downto 3), C_PB + 5);
            e9_t <= unsigned(v_p(C_PB + 2 downto 0));
            v_p  := resize(e8_p1h, C_PB + 5) + resize(e8_p1l(C_PB + 3 downto 3), C_PB + 5);
            e9_b <= unsigned(v_p(C_PB + 2 downto 0));
            e9_pl <= f_mul(e8_cr, e8_wv(2 downto 0));
            e9_ph <= f_mac(resize(e8_d0 & "000", C_PB + 5), e8_cr, e8_wv(5 downto 3));
            e9_wv <= e8_wv; e9_n <= e8_n; e9_i <= e8_i;

            -- e10: the slopes, 8.3 a cell
            v_g := e9_ph + resize(e9_pl(C_PB + 4 downto 3), C_PB + 5);
            e10_gx <= v_g(C_PB + 3 downto 0);
            e10_gy <= f_s(e9_b) - f_s(e9_t);
            if e9_i = '1' then
                e10_gy <= (others => '0');
            end if;
            e10_t <= e9_t; e10_wv <= e9_wv; e10_n <= e9_n;

            -- e11
            e11_pl <= f_mul(e10_gy, e10_wv(2 downto 0));
            e11_ph <= f_mac(f_s('0' & e10_t & "000"), e10_gy, e10_wv(5 downto 3));
            e11_gy <= e10_gy xor (C_PB + 3 downto 0 => e10_n);

            -- e12: the height
            v_s := e11_ph + resize(e11_pl(C_PB + 6 downto 3), C_PB + 8);
            e12_h <= unsigned(v_s(C_PB + 5 downto 3));

            -- the running means (from the look before this one: the middle of the three), 8.5
            if e_v(10) = '1' then
                a_gx0  <= e10_gx;
                a_gx1  <= resize(a_gx0, C_PB + 6) + resize(e10_gx & '0', C_PB + 6);
                e11_gx <= a_gx1 + resize(e10_gx, C_PB + 6);
            end if;
            if e_v(11) = '1' then
                a_gy0  <= e11_gy;
                a_gy1  <= resize(a_gy0, C_PB + 6) + resize(e11_gy & '0', C_PB + 6);
                e12_gy <= a_gy1 + resize(e11_gy, C_PB + 6);
            end if;
            if e_v(12) = '1' then
                a_h0   <= e12_h;
                a_h1   <= resize(a_h0, C_PB + 5) + resize(e12_h & '0', C_PB + 5);
                e13_h  <= a_h1 + resize(e12_h, C_PB + 5);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Distance and direction of a layer's edge from the middle of a block. Slopes and height as logarithms, 16 an octave:
    --   e12 .. e14 the slopes', e16 the direction's index and the longer one, e17 the whole slope, e18 x the layer's scale; its direction on the screen
    --   e14 the height above the layer's line, e16 its logarithm;  e19 their difference = the distance's, e20 the distance, 1/8 pixel
    ---------------------------------------------------------------------------
    p_ev2 : process(clk)
        variable v_a : unsigned(15 downto 0);
        variable v_d : unsigned(5 downto 0);
        variable v_t : signed(9 downto 0);
        variable v_x : std_logic;
    begin
        if rising_edge(clk) then
            case s_vc is
                when "00"   => s_kd <= to_unsigned(153, 8); if s_vs = '1' then s_ks <= to_unsigned(119, 8); else s_ks <= to_unsigned(135, 8); end if;
                when "01"   => s_kd <= to_unsigned(144, 8); if s_vs = '1' then s_ks <= to_unsigned(110, 8); else s_ks <= to_unsigned(126, 8); end if;
                when others => s_kd <= to_unsigned(137, 8); if s_vs = '1' then s_ks <= to_unsigned(103, 8); else s_ks <= to_unsigned(119, 8); end if;
            end case;

            -- e12, e13: across
            v_a := (others => '0');
            v_a(12 downto 0) := unsigned(e11_gx(12 downto 0)) xor (12 downto 0 => e11_gx(13));
            e12_n  <= f_n1(v_a);
            e12_sx <= e11_gx(13);
            if s_vc(1) = '1' then                                               -- SD: a cell is 18 units wide and 24 high
                e13_lx <= f_n2(e12_n) + 7;
            else
                e13_lx <= f_n2(e12_n);
            end if;
            e14_lx <= e13_lx;
            -- e13, e14: down
            v_a := (others => '0');
            v_a(12 downto 0) := unsigned(e12_gy(12 downto 0)) xor (12 downto 0 => e12_gy(13));
            e13_n  <= f_n1(v_a);
            e13_sy <= e12_gy(13);
            e14_ly <= f_n2(e13_n);
            -- e15, e16
            e15_dl <= f_s(e14_lx) - f_s(e14_ly);
            e15_lx <= e14_lx;
            e15_ly <= e14_ly;
            if e15_dl(8) = '1' then e16_mx <= e15_ly; else e16_mx <= e15_lx; end if;
            if e15_dl(8) = '0' and e15_dl(7 downto 6) /= "00" then
                e16_i <= "01111";
            elsif e15_dl(8) = '1' and e15_dl(7 downto 6) /= "11" then
                e16_i <= "10000";
            else
                e16_i <= unsigned(e15_dl(6 downto 2));
            end if;
            -- e17, e18
            e17_lg <= resize(e16_mx, 9) + resize(f_hy(e16_i), 9);
            e17_a  <= f_an(e16_i);
            e18_r  <= e17_lg + resize(e_cz, 9);
            e13_sx <= e12_sx; e14_sx <= e13_sx; e15_sx <= e14_sx; e16_sx <= e15_sx; e17_sx <= e16_sx;
            e14_sy <= e13_sy; e15_sy <= e14_sy; e16_sy <= e15_sy; e17_sy <= e16_sy;
            v_x := e17_sx xor e17_sy;
            v_d := ('0' & e17_a) xor (5 downto 0 => v_x);
            v_d := (v_d(5) xor e17_sx) & v_d(4 downto 0);
            e18_d <= e_an + v_d + ("00000" & v_x);
            e19_d <= e18_d;
            e20_d <= e19_d;

            -- the height
            e14_hd <= f_s(e13_h) - f_s(e_th & "00000");
            v_a := (others => '0');
            v_a(12 downto 0) := unsigned(e14_hd(12 downto 0)) xor (12 downto 0 => e14_hd(13));
            e15_n  <= f_n1(v_a);
            e16_ld <= f_n2(e15_n);
            e17_lk <= resize(e16_ld, 9) + resize(s_kd, 9);
            e18_lk <= e17_lk;

            -- e19, e20: the distance; the slope in steps of a quarter octave, 1/8 .. 28 steps of height a pixel
            e19_l <= f_s(e18_lk) - f_s(e18_r);
            v_t   := f_s(e18_r) - signed(resize(s_ks, 10));
            if v_t(9) = '1' then
                e19_c <= (others => '0');
            elsif v_t(8 downto 7) /= "00" then
                e19_c <= (others => '1');
            else
                e19_c <= unsigned(v_t(6 downto 2));
            end if;
            e20_c <= e19_c;
            e20_q <= (others => '0');
            if e19_l(9) = '0' then
                case to_integer(e19_l(6 downto 4)) is
                    when 0      => e20_q <= "00001";
                    when 1      => e20_q <= "0001" & unsigned(e19_l(3 downto 3));
                    when 2      => e20_q <= "001" & unsigned(e19_l(3 downto 2));
                    when 3      => e20_q <= "01" & unsigned(e19_l(3 downto 1));
                    when others => e20_q <= '1' & unsigned(e19_l(3 downto 0));
                end case;
            end if;
            -- does the edge go through the block? It reaches 2.2 pixels from the middle along an axis, 2.6 across (interlaced: 3.7)
            v_t := to_signed(70, 10);
            if s_il = '1' then
                v_t := to_signed(79, 10);
                if e19_d(4 downto 1) = "0000" or e19_d(4 downto 1) = "1111" then v_t := to_signed(67, 10); end if;
            elsif e19_d(3 downto 1) = "000" or e19_d(3 downto 1) = "111" then
                v_t := to_signed(67, 10);
            end if;
            e20_nr <= '0';
            if e19_l < v_t then e20_nr <= '1'; end if;
        end if;
    end process;

    -- six clocks for three things: height above the line (e14 -> e20), a pixel's cover (t13 -> t19), the syncs
    p_rdl : process(clk)
        variable v_v : std_logic_vector(7 downto 0);
    begin
        if rising_edge(clk) then
            if s_vs = '0' then
                v_v := std_logic_vector(e14_hd(12 downto 5));
            else
                v_v := std_logic_vector(e14_hd(11 downto 4)) or (7 downto 0 => e14_hd(12));
            end if;
            r_dl(to_integer(s_wp)) <= s_lvq(1 downto 0) & e14_hd(13) & v_v & '0' & std_logic_vector(t13_c);
            s_dlq <= r_dl(to_integer(s_wp - 5));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- What a block keeps. In front: the layer whose edge goes through it, or the first that covers its middle. Behind: the next that covers its middle.
    -- The first layer writes every block, so nothing is left from the row before.
    ---------------------------------------------------------------------------
    p_win : process(clk)
        variable v_f, v_b : std_logic_vector(3 downto 0);
        variable v_w : std_logic_vector(3 downto 0);
        variable v_first, v_fe, v_so, v_ca, v_rp, v_wf, v_none : std_logic;
    begin
        if rising_edge(clk) then
            if f_lv = '1' and f_x = '1' then
                b_i <= to_unsigned(1021, 10);                                   -- the mean of three looks lags one behind, the first look is block -1
            elsif e_v(18) = '1' then
                b_i <= b_i + 1;
            end if;
            b_i1 <= b_i(8 downto 0);
            b_v  <= e_v(19) and not b_i(9);

            if e_bk = '0' then
                v_f := b_qa1(7 downto 4); v_w := b_qk1(3 downto 0); v_b := b_qk1(7 downto 4);
            else
                v_f := b_qa0(7 downto 4); v_w := b_qk0(3 downto 0); v_b := b_qk0(7 downto 4);
            end if;
            v_first := '0';
            if e_ly = 0 then v_first := '1'; end if;
            v_fe := '0';
            if v_f = "1111" then v_fe := '1'; end if;
            v_none := '0';
            if v_b = "1111" then v_none := '1'; end if;
            v_so := not s_dlq(13);
            v_ca := v_so or e20_nr;
            -- two edges in one block: the one nearer to its middle is drawn, so stacks of thin rims stay smooth. While there is no layer behind,
            -- its word says how far outside the middle the front one's edge is (0 = the front one covers the middle)
            v_rp := '0';
            if v_none = '1' and e20_nr = '1' and e20_q(4 downto 1) < unsigned(v_w) then v_rp := '1'; end if;
            b_wa <= b_i1;
            v_wf := v_first or (v_fe and v_ca) or v_rp;
            b_wf <= b_v and v_wf;
            b_wb <= b_v and (v_wf or (v_so and v_none));
            b_wfd(23 downto 20) <= std_logic_vector(e_ly) or (3 downto 0 => not v_ca);
            b_wfd(19) <= e20_nr;
            b_wfd(18 downto 16) <= std_logic_vector(e20_c(4 downto 2));
            b_wfd(15 downto 10) <= std_logic_vector(e20_d);
            b_wfd(9 downto 8)   <= std_logic_vector(e20_c(1 downto 0));
            if e20_nr = '1' then
                b_wfd(7 downto 0) <= s_dlq(13) & "00" & std_logic_vector(e20_q);
            else
                b_wfd(7 downto 0) <= s_dlq(12 downto 5);
            end if;
            b_wbd <= (std_logic_vector(e_ly) or (3 downto 0 => v_wf)) & s_dlq(12 downto 9);
            if v_wf = '1' then b_wbd(3 downto 0) <= std_logic_vector(e20_q(4 downto 1)) and (3 downto 0 => s_dlq(13) and e20_nr); end if;
        end if;
    end process;

    b_ra0 <= s_x(10 downto 2) when e_bk = '0' else b_i(8 downto 0);
    b_ra1 <= s_x(10 downto 2) when e_bk = '1' else b_i(8 downto 0);

    p_rfa0 : process(clk)
    begin
        if rising_edge(clk) then
            if b_wf = '1' and e_bk = '1' then
                r_fa0(to_integer(b_wa)) <= b_wfd(23 downto 16);
            end if;
            b_qa0 <= r_fa0(to_integer(b_ra0));
        end if;
    end process;
    p_rfa1 : process(clk)
    begin
        if rising_edge(clk) then
            if b_wf = '1' and e_bk = '0' then
                r_fa1(to_integer(b_wa)) <= b_wfd(23 downto 16);
            end if;
            b_qa1 <= r_fa1(to_integer(b_ra1));
        end if;
    end process;
    p_rfb0 : process(clk)
    begin
        if rising_edge(clk) then
            if b_wf = '1' and e_bk = '1' then
                r_fb0(to_integer(b_wa)) <= b_wfd(15 downto 0);
            end if;
            b_qb0 <= r_fb0(to_integer(s_x(10 downto 2)));
        end if;
    end process;
    p_rfb1 : process(clk)
    begin
        if rising_edge(clk) then
            if b_wf = '1' and e_bk = '0' then
                r_fb1(to_integer(b_wa)) <= b_wfd(15 downto 0);
            end if;
            b_qb1 <= r_fb1(to_integer(s_x(10 downto 2)));
        end if;
    end process;
    p_rbk0 : process(clk)
    begin
        if rising_edge(clk) then
            if b_wb = '1' and e_bk = '1' then
                r_bk0(to_integer(b_wa)) <= b_wbd;
            end if;
            b_qk0 <= r_bk0(to_integer(b_ra0));
        end if;
    end process;
    p_rbk1 : process(clk)
    begin
        if rising_edge(clk) then
            if b_wb = '1' and e_bk = '0' then
                r_bk1(to_integer(b_wa)) <= b_wbd;
            end if;
            b_qk1 <= r_bk1(to_integer(b_ra1));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- A pixel: how much nearer it is than the block's middle (t10), so its own distance (t12) and cover (t13); its height = the block's + that x the
    -- slope (t16), from an edge on 0 + distance x slope; shade = s_sa + height x s_sc (t20), smooth or in steps of a quarter.
    -- A block's words stay four clocks in t7_.., then go on part by part; s_x(1 .. 0) = 2 when its first pixel is at t7.
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_m : unsigned(5 downto 0);
        variable v_s : std_logic;
        variable v_b, v_e : signed(8 downto 0);
        variable v_q : signed(11 downto 0);
        variable v_z : signed(18 downto 0);
        variable v_p : unsigned(11 downto 0);
        variable v_w : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            if e_bk = '0' then
                t7_a <= b_qa0; t7_b <= b_qb0; t7_k <= b_qk0;
            else
                t7_a <= b_qa1; t7_b <= b_qb1; t7_k <= b_qk1;
            end if;
            t8_c  <= f_c8(unsigned(t7_b(14 downto 10)));
            t8_s  <= f_c8(unsigned(t7_b(14 downto 10)) xor "10000");
            t8_nc <= t7_b(15) xor t7_b(14);
            t8_ns <= t7_b(15);
            if s_x(1 downto 0) = 1 then
                t11_a <= t7_a; t11_b <= t7_b(9 downto 0); t11_k <= t7_k;
            end if;

            -- t9: 1/2 or 3/2 pixels x the cosine; the same down (a field's lines are two apart), 1/16 pixel
            v_m := "00" & t8_c;
            if s_x(1) = '1' then v_m := v_m + ('0' & t8_c & '0'); end if;
            v_s := (not (s_x(1) xor s_x(0))) xor t8_nc;
            t9_x <= signed(v_m xor (5 downto 0 => v_s));
            v_m := "00" & t8_s;
            if (s_ln(1) xor s_ln(0)) = '0' then v_m := v_m + ('0' & t8_s & '0'); end if;
            v_s := (not s_ln(1)) xor t8_ns;
            if s_il = '1' then
                t9_y <= signed((v_m & '0') xor (6 downto 0 => v_s));
            else
                t9_y <= signed(('0' & v_m) xor (6 downto 0 => v_s));
            end if;
            t10_p <= resize(t9_x, 8) + resize(t9_y, 8) + 1;
            t11_p <= t10_p;

            -- t12
            v_b := signed("000" & t11_b(4 downto 0) & '0') and (8 downto 0 => t11_a(3));
            v_s := t11_b(7) and t11_a(3);
            t12_e <= resize(t11_p, 9) + (v_b xor (8 downto 0 => v_s)) + signed'("00000000" & v_s);
            if s_x(1 downto 0) = 2 then t12_ed <= t11_a(3); end if;

            -- t13: cover, from half a pixel outside to half a pixel inside; the way in from the edge
            t13_q <= t12_e;
            t13_n <= not t12_e(8);
            t13_c <= "1000";
            if t12_ed = '1' then
                if t12_e(8) = '1' then t13_q <= (others => '0'); t13_n <= '1'; end if;
                if t12_e(8) = '1' and t12_e(7 downto 3) /= "11111" then
                    t13_c <= "0000";
                elsif t12_e(8) = '1' or t12_e(7 downto 3) = "00000" then
                    t13_c <= '0' & (not t12_e(3)) & unsigned(t12_e(2 downto 1));
                end if;
            end if;
            if s_x(1 downto 0) = 3 then t13_m <= unsigned(t11_b(9 downto 8)); end if;

            -- t14, t15: x the slope, (4 + m) 2^e / 512
            v_q := resize(t13_q & "00", 12);
            if t13_m(1) = '1' then v_q := v_q + signed(std_logic_vector'((2 downto 0 => not t13_n) & std_logic_vector(t13_q(7 downto 0)) & '0')); end if;
            if t13_m(0) = '1' then v_q := v_q + resize(t13_q, 12); end if;
            t14_p <= v_q;
            if s_x(1 downto 0) = 0 then t14_e <= unsigned(t11_a(2 downto 0)); end if;
            v_z := resize(t14_p, 19);
            if t14_e(2) = '1' then v_z := shift_left(v_z, 4); end if;
            if t14_e(1) = '1' then v_z := shift_left(v_z, 2); end if;
            if t14_e(0) = '1' then v_z := shift_left(v_z, 1); end if;
            t15_s <= v_z(18 downto 9);
            if s_x(1 downto 0) = 1 then
                t15_v  <= unsigned(t11_b(7 downto 0)) and (7 downto 0 => not t11_a(3));
                t15_f  <= unsigned(t11_a(7 downto 4));
                t15_k  <= unsigned(t11_k(7 downto 4));
                t15_bh <= unsigned(t11_k(3 downto 0));
            end if;

            -- t16, t17
            t16_h <= resize(f_s(t15_v), 11) + resize(t15_s, 11);
            if t16_h(10) = '1' then
                t17_h <= (others => '0');
            elsif t16_h(9 downto 8) /= "00" then
                t17_h <= (others => '1');
            else
                t17_h <= unsigned(t16_h(7 downto 0));
            end if;

            -- t18 .. t20
            t18_l <= resize(unsigned(f_mul(f_s(t17_h), s_sc(2 downto 0))), 11);
            t18_h <= resize(unsigned(f_mul(f_s(t17_h), s_sc(5 downto 3))), 11);
            v_p   := resize(t18_h, 12) + resize(t18_l(10 downto 3), 12);
            t19_p <= v_p(9 downto 3) or (6 downto 0 => v_p(10));
            v_w := resize(t19_p, 8);
            if s_sp = '1' then
                v_w := v_w + 16;
                v_w := '0' & (v_w(6) or v_w(7)) & (v_w(5) or v_w(7)) & "00000";
            end if;
            t20_s <= s_sa + v_w;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Colours: four reads a block, light and Cb, then Cr, of the layer behind and of the front one. The front one's x shade at every pixel (Cb and Cr
    -- in turn), the other's once a block, one after the other through one multiplier.
    ---------------------------------------------------------------------------
    p_rcl : process(clk)
    begin
        if rising_edge(clk) then
            if x_cwe = '1' then
                r_cl(to_integer(not e_tb & "00" & x_cc)) <= x_lwd;
            end if;
            s_clq <= r_cl(to_integer(e_tb & "00" & s_cla));
        end if;
    end process;

    p_col : process(clk)
        variable v_y : signed(16 downto 0);
        variable v_c : signed(16 downto 0);
        variable v_o : signed(8 downto 0);
        variable v_w : unsigned(7 downto 0);
        variable v_u : signed(7 downto 0);
    begin
        if rising_edge(clk) then
            if s_x(1) = '0' then
                s_cla <= t15_f & s_x(0);
            else
                s_cla <= t15_k & s_x(0);
            end if;
            case to_integer(s_x(1 downto 0)) is
                when 0      => b_y8 <= unsigned(s_clq(15 downto 8)); b_u8 <= signed(s_clq(7 downto 0));
                when 1      => b_v8 <= signed(s_clq(7 downto 0));
                when 2      => f_y8 <= unsigned(s_clq(15 downto 8)); f_u8 <= signed(s_clq(7 downto 0));
                when others => f_v8 <= signed(s_clq(7 downto 0));
            end case;

            -- the layer behind: shade, then Cb, light, Cr
            b_pb <= resize(unsigned(f_mul(f_s(s_sc), t15_bh & '1')), 11);
            v_w  := '0' & (b_pb(9 downto 3) or (6 downto 0 => b_pb(10)));
            if s_sp = '1' then
                v_w := v_w + 16;
                v_w := '0' & (v_w(6) or v_w(7)) & (v_w(5) or v_w(7)) & "00000";
            end if;
            if s_x(1 downto 0) = 1 then
                b_sh <= s_sa + v_w;
            end if;
            case to_integer(s_x(1 downto 0)) is
                when 2      => v_o := resize(b_u8, 9);
                when 3      => v_o := f_s(b_y8);
                when others => v_o := resize(b_v8, 9);
            end case;
            b_ml <= f_mul(v_o, b_sh(3 downto 0));
            b_mh <= f_mul(v_o, b_sh(7 downto 4));
            v_c  := resize(b_ml, 17) + shift_left(resize(b_mh, 17), 4);
            case to_integer(s_x(1 downto 0)) is
                when 3      => b_u <= v_c(14 downto 6);
                when 0      => b_y <= unsigned(v_c(14 downto 6));
                when 1      => b_w <= v_c(14 downto 6);
                when others => null;
            end case;

            -- the front one, t21, t22
            t21_yl <= unsigned(resize(f_mul(f_s(f_y8), t20_s(3 downto 0)), 12));
            t21_yh <= unsigned(resize(f_mul(f_s(f_y8), t20_s(7 downto 4)), 12));
            if s_x(0) = '1' then v_u := f_u8; else v_u := f_v8; end if;
            t21_cl <= resize(f_mul(v_u, t20_s(3 downto 0)), 13);
            t21_ch <= resize(f_mul(v_u, t20_s(7 downto 4)), 13);
            v_y := f_s(resize(t21_yl, 16) + shift_left(resize(t21_yh, 16), 4));
            t22_y <= unsigned(v_y(14 downto 5));
            v_c := resize(t21_cl, 17) + shift_left(resize(t21_ch, 17), 4);
            t22_c <= v_c(14 downto 6);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Where the live picture stands (S10): half its light (four pixels' mean), half the map, against the line of the layers.
    ---------------------------------------------------------------------------
    p_key : process(clk)
        variable v_k : signed(10 downto 0);
        variable v_c : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            k23_a <= resize(l0_y, 11) + resize(unsigned(s_lvq(31 downto 22)), 11);       -- (the second one with its black: 16 of 512 in the mean)
            k24_a <= k23_a;
            k25_a <= k24_a;
            -- no pixel from before the line goes into the mean (black there would cut the picture's first columns): the first pixel
            -- counts four times (l0_y is that pixel then; 128 = the black the pairs carry), the second and third take their own pair twice
            k_e   <= k_e(1 downto 0) & s_lvq(2);
            if k_e(0) = '1' then
                k24_b <= (l0_y(9 downto 5) + 1) & l0_y(4 downto 0) & "00";
            elsif k_e(2 downto 1) /= "00" then
                k24_b <= k23_a & '0';
            else
                k24_b <= resize(k23_a, 12) + resize(k25_a, 12);
            end if;
            k25_f <= f_s(k24_b(11 downto 3)) - f_s(d_t(11 downto 3));
            k25_m <= f_s(d_t(11 downto 3)) - f_s(s_kt);
            k26_p <= f_mac(resize(k25_m & "0000", 15), k25_f, s_cam(6 downto 3));
            v_k   := k26_p(14 downto 4);
            if v_k < -16 then
                v_c := "00000";
            elsif v_k > 15 then
                v_c := "10000";
            else
                v_c := '0' & (not v_k(4)) & unsigned(v_k(3 downto 1));
            end if;
            if s_sw(1) = '1' then v_c := to_unsigned(16, 5) - v_c; end if;
            if s_sw(3) = '0' then v_c := "00000"; end if;
            k27_c <= v_c;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The front layer over the one behind it (t23, t24), the live picture over both (t25, C_E). Colour runs a pixel ahead of light, and takes the
    -- layer that has more of the pixel. Light is made 11/16 of the range here (the live one's x 13/16, the layers' in their table).
    ---------------------------------------------------------------------------
    p_mix : process(clk)
        variable v_y : unsigned(11 downto 0);
        variable v_c : signed(11 downto 0);
        variable v_p : signed(13 downto 0);
        variable v_q : signed(14 downto 0);
    begin
        if rising_edge(clk) then
            t20_c  <= unsigned(s_dlq(3 downto 0));
            t21_c  <= t20_c;
            t22_cv <= t21_c;
            t22_f  <= t21_c(3) or t21_c(2);
            t23_cv <= t22_cv;
            t23_y  <= f_s(t22_y) - f_s(b_y & '0');
            t23_b  <= b_y;
            v_p    := f_mac(f_s(t23_b & "0000"), t23_y, t23_cv);
            t24_y  <= unsigned(v_p(12 downto 3));
            if t22_f = '1' then
                t23_c <= t22_c;
            elsif s_x(0) = '1' then
                t23_c <= b_u;
            else
                t23_c <= b_w;
            end if;

            -- the live picture
            v_y := resize(l_y & '0', 12) + resize(l_y, 12) + resize(l_y(9 downto 2), 12);
            l25_y <= v_y(11 downto 2);
            v_c := resize(l24_c(11 downto 1), 12) + signed(std_logic_vector'((5 downto 0 => not l24_n) & std_logic_vector(l24_c(10 downto 5))));
            if v_c(11) = '0' and unsigned(v_c(10 downto 6)) >= 7 then
                l25_c <= to_signed(447, 10);
            elsif v_c(11) = '1' and unsigned(v_c(10 downto 6)) < 25 then
                l25_c <= to_signed(-448, 10);
            else
                l25_c <= v_c(9 downto 0);
            end if;

            t25_y  <= f_s(l25_y) - f_s(t24_y);
            t25_h  <= t24_y;
            t25_c  <= resize(l25_c, 11) - resize(t23_c & '0', 11);
            t25_hc <= t23_c;
            v_q    := f_mac(f_s(t25_h & "0000"), t25_y, k27_c);
            s_ey   <= unsigned(v_q(13 downto 4));
            v_q    := f_mac(resize(t25_hc & "00000", 15), t25_c, k27_c);
            s_ec   <= v_q(13 downto 4);
            if p_av(C_E - 2) = '0' then
                s_ec <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: light and colour [1 2 1] / 4 (colour over its own kind, every second pixel), black / neutral outside the line. Cb and Cr of a pair of
    -- pixels go out together. (Inside the program Cb comes first; the hardware has it on v and Cr on u.)
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_l  : unsigned(9 downto 0);
        variable v_y  : unsigned(11 downto 0);
        variable v_c  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- C_E + 1 .. C_E + 3
            if p_av(C_E) = '1' then                                             -- (outside the line the last pixel stays: it is its own neighbour)
                s_oy0 <= s_ey;
                if s_ey(9) = '1' and (s_ey(8) = '1' or s_ey(7 downto 6) = "11") then
                    s_oy0 <= to_unsigned(704, 10);                              -- (no lighter than 768: a layer's highlights may go above white)
                end if;
            end if;
            s_oy1 <= s_oy0;
            v_l   := s_oy1;
            if p_av(C_E + 2) = '0' then                                         -- the first one is, too
                v_l := s_oy0;
            end if;
            s_oym <= resize(v_l, 12) + resize(s_oy0 & '1', 12);
            v_y   := s_oym + resize(s_oy0, 12);
            s_oyf <= v_y(11 downto 2);
            s_oc1 <= s_ec;
            s_oc2 <= s_oc1;
            s_ocm <= resize(s_oc2, 12) + resize(s_ec & '1', 12);
            s_ocn <= s_ocm;
            v_c   := s_ocn + resize(s_ec, 12);
            s_ocf <= v_c(11 downto 2);
            s_ocb <= s_ocf;

            -- C_E + 4
            if p_av(C_LAT - 1) = '0' then
                s_out.y <= std_logic_vector(to_unsigned(64, 10));
                s_out.u <= std_logic_vector(to_unsigned(512, 10));
                s_out.v <= std_logic_vector(to_unsigned(512, 10));
            else
                s_out.y <= std_logic_vector(s_oyf + 64);
                if s_x(0) = '0' then
                    s_out.u <= (not s_ocf(9)) & std_logic_vector(s_ocf(8 downto 0));
                    s_out.v <= (not s_ocb(9)) & std_logic_vector(s_ocb(8 downto 0));
                end if;
            end if;
            s_out.avid    <= p_av(C_LAT - 1);
            s_out.field_n <= s2_fn;
            s_out.vsync_n <= p_vs(C_LAT - 1);
            s_out.hsync_n <= p_hs(C_LAT - 1);
        end if;
    end process;

    data_out <= s_out;

end architecture;
