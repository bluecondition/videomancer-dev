-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- CHORALE: stained glass sung by waves. Twelve plane waves in two families with four, six, eight, ten or twelve-fold symmetry add up to a place (w0, w1)
-- in a painted plane; rings round its middle and the direction uphill cut the picture into panes, every pane a rod of glass, every line of leading as wide
-- as the next, whatever the waves do. The rings in the hearts are cut in halves without end.
--
--   p_tid, p_gavid, p_in, p_osc, p_smo, p_syn, p_cpu, p_out   the shell: timing class, avid, input, the built-in picture, the smooth camera, syncs, a tiny
--             processor for everything that happens once a field (its program is in this file, in the lines that start with "--|"; the table r_pm below
--             them is made from those lines), output
--   p_lst     the numbers of a field, copied from the processor's memory when it starts: 64 words
--   p_gen     nodes: a row for every four lines, a node for every 8 pixels. p_wav sums the waves, p_mac multiplies: w0, w1 and Q = |w| ** 2 / 2
--   p_row     lines, and where the reader is.  p_wlk  quadratic splines through the nodes, walked with two adders a number: w0, w1, both slopes of Q
--   p_jac     how fast (w0, w1) moves          p_dir  the direction uphill and the steepness, from the logarithms of the slopes
--   p_trn     how fast the direction turns     p_rng  the ring, the place in it, the nest in the hearts, the camera's push
--   p_wid     what makes pixels of distances   p_pan  the painting: panes, beads, hoops; every edge a distance, the least one is the leading
--   p_cam     the camera in the light          p_lit  light and colour as sums of logarithms
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it; "zN" = t(32 + N).
--    z0 slopes   z6 w0, w1   z13 direction, steepness, J   z17 place in ring and pane   z24 distance   z29 leading   z36 = C_E  s_ey, s_ec   C_E + 4 = data_out

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture chorale of program_top is

    constant C_E   : natural := 68;            -- the picture's last stage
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

    -- a + b + c, one row of adders. (A subtraction wants its second number upside down, which costs a cell a bit; so many registers here hold theirs upside
    -- down from the start: names that end in n)
    function f_adc(a, b : unsigned; c : std_logic) return unsigned is
        variable v : unsigned(a'length downto 0);
    begin
        v := (a & '1') + (b & c);
        return v(a'length downto 1);
    end function;

    -- a >= b, with b given upside down
    function f_ge(a, bn : unsigned) return std_logic is
        variable v : unsigned(a'length + 1 downto 0);
    begin
        v := ('0' & a & '1') + ('0' & bn & '1');
        return v(a'length + 1);
    end function;

    function f_ge(a, bn : signed) return std_logic is
        variable u, v : unsigned(a'length - 1 downto 0);
    begin
        u := unsigned(a);
        v := unsigned(bn);
        u(u'high) := not u(u'high);
        v(v'high) := not v(v'high);
        return f_ge(u, v);
    end function;

    -- the size of a signed number the cheap way (ones' complement: a negative one comes out 1 too small)
    function f_ab(x : signed) return unsigned is
        variable a : signed(x'length - 1 downto 0);
        variable b : unsigned(x'length - 2 downto 0);
    begin
        a := x;
        for i in b'range loop
            b(i) := a(i) xor a(a'high);
        end loop;
        return b;
    end function;

    -- x (g = 0) or 3 x (g = 1), two bits longer. The sign is taken off before and put back after, so that it never stands on both inputs of an adder
    function f_x13(x : signed; g : std_logic) return signed is
        constant n : natural := x'length;
        variable u : unsigned(n - 1 downto 0);
        variable w : unsigned(n downto 0);
        variable v : unsigned(n + 1 downto 0);
    begin
        u := unsigned(x);
        u(n - 1) := not u(n - 1);
        w := (others => '0');
        if g = '1' then
            w := u & '0';
        end if;
        v := resize(u, n + 2) + w;
        if g = '1' then
            v(n + 1 downto n - 1) := v(n + 1 downto n - 1) - 3;
        else
            v(n + 1 downto n - 1) := v(n + 1 downto n - 1) - 1;
        end if;
        return signed(v);
    end function;

    -- a logarithm's first half: which four bits hold the first one (9 .. 8), and eight bits from there on
    function f_lga(x : unsigned) return unsigned is
        variable v : unsigned(15 downto 0);
    begin
        v := resize(x, 16);
        if v(15 downto 12) /= "0000" then
            return "11" & v(15 downto 8);
        elsif v(11 downto 8) /= "0000" then
            return "10" & v(11 downto 4);
        elsif v(7 downto 4) /= "0000" then
            return "01" & v(7 downto 0);
        else
            return "00" & v(3 downto 0) & "0000";
        end if;
    end function;

    -- its second half: log2 in 1/16
    function f_lgb(x : unsigned) return unsigned is
        variable w : unsigned(9 downto 0);
    begin
        w := x;
        if w(7) = '1' then
            return w(9 downto 8) & "11" & w(6 downto 3);
        elsif w(6) = '1' then
            return w(9 downto 8) & "10" & w(5 downto 2);
        elsif w(5) = '1' then
            return w(9 downto 8) & "01" & w(4 downto 1);
        else
            return w(9 downto 8) & "00" & w(3 downto 0);
        end if;
    end function;

    -- held between -32 and 31
    function f_c6(x : signed) return signed is
        variable v : signed(x'length - 1 downto 0);
        variable r : signed(5 downto 0);
        variable o : std_logic;
    begin
        v := x;
        o := '0';
        for i in 5 to v'high - 1 loop
            o := o or (v(i) xor v(v'high));
        end loop;
        r := v(5 downto 0);
        if o = '1' then
            r := (others => not v(v'high));
            r(5) := v(v'high);
        end if;
        return r;
    end function;

    -- held between 0 and 511
    function f_c9(x : signed) return unsigned is
        variable v : signed(x'length - 1 downto 0);
    begin
        v := x;
        if v(v'high) = '1' then
            return to_unsigned(0, 9);
        elsif v(v'high - 1 downto 9) /= 0 then
            return to_unsigned(511, 9);
        else
            return unsigned(v(8 downto 0));
        end if;
    end function;

    -- the lesser one; b upside down
    function f_min6(a, bn : signed(5 downto 0)) return signed is
    begin
        if f_ge(a, bn) = '1' then return not bn; else return a; end if;
    end function;

    -- what is left when the threes are gone; the sum of two of those
    function f_mod3(x : unsigned(3 downto 0)) return unsigned is
        type t_m is array (0 to 15) of natural range 0 to 2;
        constant c : t_m := (0, 1, 2, 0, 1, 2, 0, 1, 2, 0, 1, 2, 0, 1, 2, 0);
    begin
        return to_unsigned(c(to_integer(x)), 2);
    end function;

    function f_add3(a, b : unsigned) return unsigned is
        variable v : unsigned(3 downto 0);
    begin
        v := a & b;
        return f_mod3(v);
    end function;

    -- two squares added as logarithms: what the greater one gains, 1/64 octave, by how far they are apart (1/8 octave)
    function f_cor(x : unsigned(4 downto 0)) return unsigned is
        type t_cor is array (0 to 31) of natural range 0 to 31;
        constant c : t_cor := (30, 26, 23, 20, 17, 15, 13, 11, 10, 8, 7, 6, 5, 4, 4, 3, 3, 2, 2, 2, 1, 1, 1, 1, 1, 1, 0, 0, 0, 0, 0, 0);
    begin
        return to_unsigned(c(to_integer(x)), 5);
    end function;

    -- how wide a bead's cell is for its height, 0 3/4, 1 1, 2 3/2: by Symmetry and ring (16 = the heart)
    function f_asp(s : unsigned(2 downto 0); i : unsigned(4 downto 0)) return unsigned is
        type t_asp is array (0 to 255) of natural range 0 to 2;
        constant c : t_asp := (0, 1, 1, 2, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 2, 2, 2, 1, 2, 2, 2,
                               2, 2, 2, 2, 2, 2, 2, 2, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 2, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2,
                               1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 1, 0, 0, 1, 1, 2, 2, 2, 2, 2, 2, 2, 2, 1, 0, 0, 0, 0, 0, 0, 0,
                               0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 1, 1, 2, 2, 2, 2, 2, 2, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                               0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                               0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
                               0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
    begin
        return to_unsigned(c(to_integer(s & i)), 2);
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16 is array (0 to 255) of std_logic_vector(15 downto 0);
    signal r_lv  : t_r16 := (others => (others => '0'));                   -- the live picture: light, avid, syncs
    signal r_sm  : t_r16 := (others => (others => '0'));                   -- the smooth camera, one line, every 8th pixel

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536 (the low 16 bits of the product: <ql);  mulq m: a = a x m / 32768 (a >= 0);
    --   shr n;  jmp, jn (a < 0), jp (a >= 0);  <name an input, >name an output;  m[x]: the index register's five bits are or-ed into the
    --   address, [b] only bit 0, [y] the same as [x] for an index of 0 or 8.  The program is in the lower half of the memory, the numbers
    --   in the upper half.
    --
    constant C_PMA : natural := 10;
    type t_pm is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);
    --| .in  k 0                 ; K1 .. K6, -, P12, 32 a count
    --| .in  ql 6                ; the low half of the last mul's product
    --| .in  cls 8               ; the timing: 0 1080p, 1 1080i, 2 720p, 3 480p, 4 480i, 5 576p, 6 576i
    --| .in  ft 9                ; sixtieths of a second in a field: 1 or 2
    --| .in  sw 10               ; S11 S10 S9 S8 S7 in bits 15 .. 11 (S11 = below 0)
    --| .out x 8 4
    --| .out fc 8 1
    --|
    --| start:  ld   fc                  ; time in sixtieths of a second
    --|         add  <ft
    --|         st   fc
    --|         st   >fc
    --|         ld   bt                  ; the first 16 fields are counted
    --|         sub  c16
    --|         jp   b1
    --|         add  c17
    --|         st   bt
    --| b1:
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
    --| ; stepped knobs: nz = how many steps (0: not a stepped one), zn = the step, 0 .. nz - 1. At power-up the register of a knob with value labels holds
    --| ; the label's number and not a position: a register that is below nz counts and has not changed since the first 16 fields is taken as that number
    --|         ld   nz[x]
    --|         sub  one
    --|         jn   z5
    --|         ld   bt
    --|         sub  c16
    --|         jp   z1
    --|         ld   <k[x]
    --|         st   g0[x]
    --| z1:     ld   g0[x]
    --|         jn   z3
    --|         sub  <k[x]
    --|         jn   z2
    --|         sub  one
    --|         jp   z2
    --|         ld   <k[x]
    --|         shr  5
    --|         sub  nz[x]
    --|         jp   z3
    --|         add  nz[x]
    --|         jmp  z4
    --| z2:     ld   mone
    --|         st   g0[x]
    --| z3:     ld   h[x]
    --|         mulq nz[x]
    --| z4:     st   zn[x]
    --| z5:     ld   xv
    --|         sub  one
    --|         jp   hold
    --|
    --| ; the switches: below 0 = on
    --|         ld   <sw
    --|         st   f11
    --|         add  f11                 ; (S10)
    --|         st   t
    --|         add  t
    --|         st   f9
    --|         ld   f9
    --|         add  f9
    --|         st   f8
    --|
    --| ; slow clocks: phases (65536 = once round) are the time x a whole number, so nothing jumps when the time wraps
    --| ; 0 the breath of the blend, 1 the sway of its angle, 2 the breath of the gain, 3 the turn of the panes
    --|         ld   c3
    --| sl0:    st   yv
    --|         st   >x
    --|         ld   fc
    --|         mul  inc[x]
    --|         ld   <ql
    --|         add  off[x]
    --|         st   ph[x]
    --|         ld   yv
    --|         sub  one
    --|         jp   sl0
    --|         ld   ph+3
    --|         st   lst+3
    --|
    --| ; sines (32767 = 1): p = 4 x (1 - |x|), then p (.774 + .225 |p|). First 0 .. 2, then 4 and 5: the angle's sine and cosine
    --|         ld   zero
    --|         st   ye
    --|         ld   c2
    --| si1:    st   yv
    --|         st   >x
    --|         ld   ph[x]
    --|         jn   si2
    --|         ld   c7fff
    --|         sub  ph[x]
    --|         jmp  si3
    --| si2:    sub  cmin
    --| si3:    mulq ph[x]
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         jp   si4
    --|         ld   mone
    --|         sub  t
    --| si4:    mulq c225
    --|         add  c774
    --|         mulq t
    --|         st   sn[x]
    --|         ld   yv
    --|         sub  one
    --|         sub  ye
    --|         jn   si5
    --|         add  ye
    --|         jmp  si1
    --| si5:    ld   ye
    --|         sub  one
    --|         jp   bl2
    --|
    --| ; Blend: gb = (.10 + 1.05 K3) (1 + .22 sine), 16384 = 1. Its angle: a quarter turn + .55 sine + 1.1 (K3 - .5)
    --|         ld   e+2
    --|         mulq cg1
    --|         add  cg0
    --|         st   t
    --|         mulq cg2
    --|         mulq sn+0
    --|         add  t
    --|         st   gb
    --|         ld   e+2
    --|         mulq cb1
    --|         sub  cb0
    --|         st   t
    --|         ld   cb0
    --|         mulq sn+1
    --|         add  t
    --|         st   ph+4
    --|         add  c16384
    --|         st   ph+5
    --| ; Gain: g = (.42 + 2.28 (.80 P + .20 P P)) (1 + .05 sine), 8192 = 1
    --|         ld   e+7
    --|         mulq cp2
    --|         add  cp1
    --|         mulq e+7
    --|         mulq cp3
    --|         add  cp0
    --|         st   t
    --|         mulq cp4
    --|         mulq sn+2
    --|         add  t
    --|         st   gg
    --|         ld   c4
    --|         st   ye
    --|         ld   c5
    --|         jmp  si1
    --|
    --| ; the three factors of the waves, as big as fits: doubled 0 .. 3 times (the rings are shifted back by as much)
    --| bl2:    ld   gg
    --|         mulq gb
    --|         st   t
    --|         ld   gg
    --|         shr  1
    --|         add  t
    --|         st   ww
    --|         ld   zero
    --|         st   lst+9
    --|         ld   gg
    --|         mulq ca0
    --|         st   t
    --|         ld   ww
    --|         sub  w8
    --|         jp   sf9
    --| sf1:    ld   t
    --|         add  t
    --|         st   t
    --|         ld   lst+9
    --|         add  one
    --|         st   lst+9
    --|         sub  c3
    --|         jp   sf9
    --|         ld   ww
    --|         add  ww
    --|         st   ww
    --|         sub  w8
    --|         jn   sf1
    --| sf9:    ld   zn+0
    --|         st   >x
    --|         st   lst+6
    --|         ld   q4n[x]
    --|         mul  t
    --|         st   lst+0
    --|         mulq gb
    --|         st   t
    --|         add  t
    --|         st   g1
    --|         mulq sn+4
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --|         st   lst+1
    --|         ld   g1
    --|         mulq sn+5
    --|         st   lst+2
    --|
    --| ; how many units a step across and a step down is, for this symmetry's wave length and this raster
    --|         ld   sd[x]
    --|         st   sdv
    --|         ld   i5[x]
    --|         st   i5v
    --|         st   ix
    --|         ld   lamf[x]
    --|         st   lam
    --|         ld   <cls
    --|         st   >x
    --|         ld   vx[x]
    --|         mul  lam
    --|         st   kx
    --|         ld   vy[x]
    --|         mul  lam
    --|         st   ky
    --|         ld   colm[x]
    --|         st   cm1
    --|         ld   rowm[x]
    --|         st   rm1
    --| ; Harmony: how much shorter B's waves are, and how they are turned
    --|         ld   zn+0
    --|         add  zn+0
    --|         add  zn+0
    --|         add  zn+0
    --|         add  zn+0
    --|         add  zn+1
    --|         st   >x
    --|         ld   hc[x]
    --|         st   hcb
    --|         ld   hs[x]
    --|         st   hsb
    --|         ld   c4096
    --|         st   hcv
    --|         ld   zero
    --|         st   hsv
    --| ; the time's last four bits: they round the slow travel fairly
    --|         ld   fc
    --|         mul  c4096
    --|         ld   <ql
    --|         shr  12
    --|         add  c8
    --|         st   dth
    --|
    --| ; the waves: 11 .. 6 family A, 5 .. 0 family B. (cx, cy) = the direction (4096 = one wave of A in its length)
    --|         ld   c11
    --| wv:     st   mv
    --|         ld   ix
    --|         st   >x
    --|         ld   cs[x]
    --|         st   c0
    --|         ld   ds[x]
    --|         st   s0
    --|         ld   ix
    --|         sub  sdv
    --|         st   ix
    --|         ld   hsv
    --|         mulq s0
    --|         st   t
    --|         ld   hcv
    --|         mulq c0
    --|         sub  t
    --|         st   cx
    --|         ld   hsv
    --|         mulq c0
    --|         st   t
    --|         ld   hcv
    --|         mulq s0
    --|         add  t
    --|         st   cy
    --| ; its steps, and what they add up to from the first node to the middle of the picture
    --|         ld   mv
    --|         st   >x
    --|         ld   kx
    --|         mulq cx
    --|         st   lst+32[x]
    --|         shr  1
    --|         st   t
    --|         ld   cm1
    --|         mul  lst+32[x]
    --|         ld   <ql
    --|         sub  t
    --|         st   q
    --|         ld   ky
    --|         mulq cy
    --|         st   lst+48[x]
    --|         shr  1
    --|         st   t
    --|         ld   rm1
    --|         mul  lst+48[x]
    --|         ld   <ql
    --|         sub  t
    --|         add  q
    --|         st   q
    --|         ld   f8
    --|         jn   mi1
    --|         ld   zero
    --|         sub  q
    --|         st   q
    --| mi1:
    --| ; Drifting: A travels by (5, 2), B by (-1.6, 3.5) units in 1 / 2.57 s; switched off, every wave goes back the short way
    --|         ld   f9
    --|         jn   dr1
    --|         ld   dr[x]
    --|         shr  5
    --|         st   t
    --|         ld   dr[x]
    --|         sub  t
    --|         jmp  dr4
    --| dr1:    ld   mv
    --|         sub  c6
    --|         jn   dr2
    --|         ld   dax
    --|         mul  cx
    --|         st   t
    --|         ld   day
    --|         jmp  dr3
    --| dr2:    ld   dbx
    --|         mul  cx
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --|         st   t
    --|         ld   dby
    --| dr3:    mul  cy
    --|         add  t
    --|         st   t
    --|         ld   <ft
    --|         sub  c2
    --|         jn   dr5
    --|         ld   t
    --|         add  t
    --|         st   t
    --| dr5:    ld   t
    --|         add  dth
    --|         shr  4
    --|         add  dr[x]
    --| dr4:    st   dr[x]
    --| ; the phase at the middle of the picture: .23 and .14 of a wave length off a node, and the travel
    --|         ld   c68
    --|         mul  cx
    --|         add  cx
    --|         add  cx
    --|         add  cx
    --|         add  dr[x]
    --|         add  q
    --|         st   q
    --|         ld   c24
    --|         mul  cy
    --|         add  cy
    --|         add  cy
    --|         add  q
    --|         st   lst+16[x]
    --| ; the next wave; before 5 the other family
    --|         ld   mv
    --|         sub  c6
    --|         jn   wv1
    --|         sub  one
    --|         jp   wv1
    --|         ld   i5v
    --|         st   ix
    --|         ld   hcb
    --|         st   hcv
    --|         ld   hsb
    --|         st   hsv
    --| wv1:    ld   mv
    --|         sub  one
    --|         jp   wv
    --|
    --| ; Camera: how far it pushes the rings, how much it weighs in the light; then what the picture path needs as it is
    --|         ld   e+5
    --|         mulq cfv
    --|         st   t
    --|         ld   f11
    --|         jp   ca1
    --|         ld   e+5
    --|         mulq cfo
    --|         st   t
    --| ca1:    ld   t
    --|         st   lst+4
    --|         ld   e+5
    --|         add  c512
    --|         shr  10
    --|         st   lst+5
    --|         ld   zn+3
    --|         st   lst+7
    --|         ld   zn+4
    --|         st   lst+8
    --| halt:   jmp  halt
    --|
    --| .data
    --| one:    1
    --| mone:   -1
    --| zero:   0
    --| cmin:   -32768
    --| c7fff:  32767
    --| c2:     2
    --| c3:     3
    --| c4:     4
    --| c5:     5
    --| c6:     6
    --| c7:     7
    --| c8:     8
    --| c11:    11
    --| c16:    16
    --| c17:    17
    --| c128:   128
    --| c256:   256
    --| c512:   512
    --| c4096:  4096
    --| c16384: 16384
    --| c225:   7373
    --| c774:   25362
    --| cg0:    1638
    --| cg1:    17203
    --| cg2:    7209
    --| cb0:    5737
    --| cb1:    11473
    --| cp0:    3441
    --| cp1:    26293
    --| cp2:    6475
    --| cp3:    18678
    --| cp4:    1638
    --| ca0:    20480
    --| w8:     12365
    --| c68:    44564
    --| c24:    15729
    --| dax:    10568
    --| day:    4227
    --| dbx:    3382
    --| dby:    7398
    --| cfv:    244
    --| cfo:    52
    --| fc:     0
    --| bt:     0
    --| xv:     0
    --| yv:     0
    --| ye:     0
    --| t:      0
    --| q:      0
    --| f11:    0
    --| f9:     0
    --| f8:     0
    --| gb:     0
    --| gg:     0
    --| ww:     0
    --| g1:     0
    --| sdv:    0
    --| i5v:    0
    --| ix:     0
    --| lam:    0
    --| kx:     0
    --| ky:     0
    --| cm1:    0
    --| rm1:    0
    --| hcb:    0
    --| hsb:    0
    --| hcv:    0
    --| hsv:    0
    --| dth:    0
    --| mv:     0
    --| c0:     0
    --| s0:     0
    --| cx:     0
    --| cy:     0
    --| .align 8
    --| h:      0, 0, 15072, 0, 0, 32736, 0, 14720
    --| e:      0, 0, 15072, 0, 0, 32736, 0, 14720
    --| nz:     5, 5, 0, 4, 6, 0, 0, 0
    --| zn:     0, 0, 0, 0, 0, 0, 0, 0
    --| g0:     0, 0, 0, 0, 0, 0, 0, 0
    --| ph:     0, 0, 0, 0, 0, 0, 0, 0
    --| sn:     0, 0, 0, 0, 0, 0, 0, 0
    --| inc:    49, 31, 40, 34
    --| off:    35637, 33914, 62329, 41584
    --| q4n:    65535, 43691, 32768, 26214, 21845, 0, 0, 0
    --| lamf:   32767, 32767, 27852, 29318, 26526, 0, 0, 0
    --| sd:     3, 2, 1, 1, 1, 0, 0, 0
    --| i5:     15, 10, 11, 15, 5, 0, 0, 0
    --| vx:     24672, 24672, 37009, 49345, 49345, 49345, 49345, 0
    --| vy:     12336, 24672, 18504, 27756, 55513, 23130, 46261, 0
    --| colm:   123, 123, 83, 48, 48, 48, 48, 0
    --| rowm:   136, 69, 91, 61, 31, 73, 37, 0
    --| .align 32
    --| cs:     32767, 28377, 16384, 0, -16383, -28377, 32767, 23170, 0, -23170, 32767, 26509, 10126, -10126, -26509, 32767
    --| ds:     0, 16383, 28377, 32767, 28377, 16383, 0, 23170, 32767, 23170, 0, 19260, 31163, 31163, 19260, 0
    --| hc:     8192, 4096, 8192, 12288, 12288, 8192, 6144, 10240
    --|         12288, 14336, 8192, 6992, 11088, 9889, 13985, 8192
    --|         7410, 11506, 10723, 17351, 8192, 7643, 11739, 11190
    --|         15286, 0, 0, 0, 0, 0, 0, 0
    --| hs:     0, 4096, 4096, 0, 4096, 0, 3547, 3547
    --|         0, 3546, 0, 2896, 2896, 0, 0, 0
    --|         2408, 2408, 0, 0, 0, 2048, 2048, 0
    --|         0, 0, 0, 0, 0, 0, 0, 0
    --| dr:     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    --| .align 64
    --| ; the list the engine takes at the start of the next field: factors A, B across, B down; the panes' turn; the camera's push and weight; Symmetry, Painting, Palette; the doublings
    --| lst:    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    --| ; 12 starting phases, 12 steps across (8 pixels), 12 steps down (4 lines)
    --| lst1:   0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    --| lst2:   0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    --| lst3:   0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    --
    signal r_pm : t_pm := (
        -- <<<
        x"002A",  -- 000 start  ld   fc                  ; time in sixtieths of a second
        x"1209",  -- 001        add  <ft
        x"802A",  -- 002        st   fc
        x"8302",  -- 003        st   >fc
        x"002B",  -- 004        ld   bt                  ; the first 16 fields are counted
        x"300D",  -- 005        sub  c16
        x"E009",  -- 006        jp   b1
        x"100E",  -- 007        add  c17
        x"802B",  -- 008        st   bt
        x"000A",  -- 009 b1     ld   c7
        x"802C",  -- 010 hold   st   xv
        x"8310",  -- 011        st   >x
        x"0E00",  -- 012        ld   <k[x]
        x"3C50",  -- 013        sub  h[x]
        x"300F",  -- 014        sub  c128
        x"E012",  -- 015        jp   ho1
        x"1010",  -- 016        add  c256
        x"E014",  -- 017        jp   ho2
        x"0E00",  -- 018 ho1    ld   <k[x]
        x"8C50",  -- 019        st   h[x]
        x"0C50",  -- 020 ho2    ld   h[x]
        x"3C58",  -- 021        sub  e[x]
        x"5006",  -- 022        shr  3
        x"1C58",  -- 023        add  e[x]
        x"8C58",  -- 024        st   e[x]
        x"0C60",  -- 025        ld   nz[x]
        x"3000",  -- 026        sub  one
        x"D032",  -- 027        jn   z5
        x"002B",  -- 028        ld   bt
        x"300D",  -- 029        sub  c16
        x"E021",  -- 030        jp   z1
        x"0E00",  -- 031        ld   <k[x]
        x"8C70",  -- 032        st   g0[x]
        x"0C70",  -- 033 z1     ld   g0[x]
        x"D02F",  -- 034        jn   z3
        x"3E00",  -- 035        sub  <k[x]
        x"D02D",  -- 036        jn   z2
        x"3000",  -- 037        sub  one
        x"E02D",  -- 038        jp   z2
        x"0E00",  -- 039        ld   <k[x]
        x"500A",  -- 040        shr  5
        x"3C60",  -- 041        sub  nz[x]
        x"E02F",  -- 042        jp   z3
        x"1C60",  -- 043        add  nz[x]
        x"C031",  -- 044        jmp  z4
        x"0001",  -- 045 z2     ld   mone
        x"8C70",  -- 046        st   g0[x]
        x"0C50",  -- 047 z3     ld   h[x]
        x"6C60",  -- 048        mulq nz[x]
        x"8C68",  -- 049 z4     st   zn[x]
        x"002C",  -- 050 z5     ld   xv
        x"3000",  -- 051        sub  one
        x"E00A",  -- 052        jp   hold
        x"020A",  -- 053        ld   <sw
        x"8031",  -- 054        st   f11
        x"1031",  -- 055        add  f11                 ; (S10)
        x"802F",  -- 056        st   t
        x"102F",  -- 057        add  t
        x"8032",  -- 058        st   f9
        x"0032",  -- 059        ld   f9
        x"1032",  -- 060        add  f9
        x"8033",  -- 061        st   f8
        x"0006",  -- 062        ld   c3
        x"802D",  -- 063 sl0    st   yv
        x"8310",  -- 064        st   >x
        x"002A",  -- 065        ld   fc
        x"4C88",  -- 066        mul  inc[x]
        x"0206",  -- 067        ld   <ql
        x"1C8C",  -- 068        add  off[x]
        x"8C78",  -- 069        st   ph[x]
        x"002D",  -- 070        ld   yv
        x"3000",  -- 071        sub  one
        x"E03F",  -- 072        jp   sl0
        x"007B",  -- 073        ld   ph+3
        x"8183",  -- 074        st   lst+3
        x"0002",  -- 075        ld   zero
        x"802E",  -- 076        st   ye
        x"0005",  -- 077        ld   c2
        x"802D",  -- 078 si1    st   yv
        x"8310",  -- 079        st   >x
        x"0C78",  -- 080        ld   ph[x]
        x"D055",  -- 081        jn   si2
        x"0004",  -- 082        ld   c7fff
        x"3C78",  -- 083        sub  ph[x]
        x"C056",  -- 084        jmp  si3
        x"3003",  -- 085 si2    sub  cmin
        x"6C78",  -- 086 si3    mulq ph[x]
        x"802F",  -- 087        st   t
        x"102F",  -- 088        add  t
        x"802F",  -- 089        st   t
        x"102F",  -- 090        add  t
        x"802F",  -- 091        st   t
        x"E05F",  -- 092        jp   si4
        x"0001",  -- 093        ld   mone
        x"302F",  -- 094        sub  t
        x"6014",  -- 095 si4    mulq c225
        x"1015",  -- 096        add  c774
        x"602F",  -- 097        mulq t
        x"8C80",  -- 098        st   sn[x]
        x"002D",  -- 099        ld   yv
        x"3000",  -- 100        sub  one
        x"302E",  -- 101        sub  ye
        x"D069",  -- 102        jn   si5
        x"102E",  -- 103        add  ye
        x"C04E",  -- 104        jmp  si1
        x"002E",  -- 105 si5    ld   ye
        x"3000",  -- 106        sub  one
        x"E08D",  -- 107        jp   bl2
        x"005A",  -- 108        ld   e+2
        x"6017",  -- 109        mulq cg1
        x"1016",  -- 110        add  cg0
        x"802F",  -- 111        st   t
        x"6018",  -- 112        mulq cg2
        x"6080",  -- 113        mulq sn+0
        x"102F",  -- 114        add  t
        x"8034",  -- 115        st   gb
        x"005A",  -- 116        ld   e+2
        x"601A",  -- 117        mulq cb1
        x"3019",  -- 118        sub  cb0
        x"802F",  -- 119        st   t
        x"0019",  -- 120        ld   cb0
        x"6081",  -- 121        mulq sn+1
        x"102F",  -- 122        add  t
        x"807C",  -- 123        st   ph+4
        x"1013",  -- 124        add  c16384
        x"807D",  -- 125        st   ph+5
        x"005F",  -- 126        ld   e+7
        x"601D",  -- 127        mulq cp2
        x"101C",  -- 128        add  cp1
        x"605F",  -- 129        mulq e+7
        x"601E",  -- 130        mulq cp3
        x"101B",  -- 131        add  cp0
        x"802F",  -- 132        st   t
        x"601F",  -- 133        mulq cp4
        x"6082",  -- 134        mulq sn+2
        x"102F",  -- 135        add  t
        x"8035",  -- 136        st   gg
        x"0007",  -- 137        ld   c4
        x"802E",  -- 138        st   ye
        x"0008",  -- 139        ld   c5
        x"C04E",  -- 140        jmp  si1
        x"0035",  -- 141 bl2    ld   gg
        x"6034",  -- 142        mulq gb
        x"802F",  -- 143        st   t
        x"0035",  -- 144        ld   gg
        x"5002",  -- 145        shr  1
        x"102F",  -- 146        add  t
        x"8036",  -- 147        st   ww
        x"0002",  -- 148        ld   zero
        x"8189",  -- 149        st   lst+9
        x"0035",  -- 150        ld   gg
        x"6020",  -- 151        mulq ca0
        x"802F",  -- 152        st   t
        x"0036",  -- 153        ld   ww
        x"3021",  -- 154        sub  w8
        x"E0A9",  -- 155        jp   sf9
        x"002F",  -- 156 sf1    ld   t
        x"102F",  -- 157        add  t
        x"802F",  -- 158        st   t
        x"0189",  -- 159        ld   lst+9
        x"1000",  -- 160        add  one
        x"8189",  -- 161        st   lst+9
        x"3006",  -- 162        sub  c3
        x"E0A9",  -- 163        jp   sf9
        x"0036",  -- 164        ld   ww
        x"1036",  -- 165        add  ww
        x"8036",  -- 166        st   ww
        x"3021",  -- 167        sub  w8
        x"D09C",  -- 168        jn   sf1
        x"0068",  -- 169 sf9    ld   zn+0
        x"8310",  -- 170        st   >x
        x"8186",  -- 171        st   lst+6
        x"0C90",  -- 172        ld   q4n[x]
        x"402F",  -- 173        mul  t
        x"8180",  -- 174        st   lst+0
        x"6034",  -- 175        mulq gb
        x"802F",  -- 176        st   t
        x"102F",  -- 177        add  t
        x"8037",  -- 178        st   g1
        x"6084",  -- 179        mulq sn+4
        x"802F",  -- 180        st   t
        x"0002",  -- 181        ld   zero
        x"302F",  -- 182        sub  t
        x"8181",  -- 183        st   lst+1
        x"0037",  -- 184        ld   g1
        x"6085",  -- 185        mulq sn+5
        x"8182",  -- 186        st   lst+2
        x"0CA0",  -- 187        ld   sd[x]
        x"8038",  -- 188        st   sdv
        x"0CA8",  -- 189        ld   i5[x]
        x"8039",  -- 190        st   i5v
        x"803A",  -- 191        st   ix
        x"0C98",  -- 192        ld   lamf[x]
        x"803B",  -- 193        st   lam
        x"0208",  -- 194        ld   <cls
        x"8310",  -- 195        st   >x
        x"0CB0",  -- 196        ld   vx[x]
        x"403B",  -- 197        mul  lam
        x"803C",  -- 198        st   kx
        x"0CB8",  -- 199        ld   vy[x]
        x"403B",  -- 200        mul  lam
        x"803D",  -- 201        st   ky
        x"0CC0",  -- 202        ld   colm[x]
        x"803E",  -- 203        st   cm1
        x"0CC8",  -- 204        ld   rowm[x]
        x"803F",  -- 205        st   rm1
        x"0068",  -- 206        ld   zn+0
        x"1068",  -- 207        add  zn+0
        x"1068",  -- 208        add  zn+0
        x"1068",  -- 209        add  zn+0
        x"1068",  -- 210        add  zn+0
        x"1069",  -- 211        add  zn+1
        x"8310",  -- 212        st   >x
        x"0D00",  -- 213        ld   hc[x]
        x"8040",  -- 214        st   hcb
        x"0D20",  -- 215        ld   hs[x]
        x"8041",  -- 216        st   hsb
        x"0012",  -- 217        ld   c4096
        x"8042",  -- 218        st   hcv
        x"0002",  -- 219        ld   zero
        x"8043",  -- 220        st   hsv
        x"002A",  -- 221        ld   fc
        x"4012",  -- 222        mul  c4096
        x"0206",  -- 223        ld   <ql
        x"5018",  -- 224        shr  12
        x"100B",  -- 225        add  c8
        x"8044",  -- 226        st   dth
        x"000C",  -- 227        ld   c11
        x"8045",  -- 228 wv     st   mv
        x"003A",  -- 229        ld   ix
        x"8310",  -- 230        st   >x
        x"0CE0",  -- 231        ld   cs[x]
        x"8046",  -- 232        st   c0
        x"0CF0",  -- 233        ld   ds[x]
        x"8047",  -- 234        st   s0
        x"003A",  -- 235        ld   ix
        x"3038",  -- 236        sub  sdv
        x"803A",  -- 237        st   ix
        x"0043",  -- 238        ld   hsv
        x"6047",  -- 239        mulq s0
        x"802F",  -- 240        st   t
        x"0042",  -- 241        ld   hcv
        x"6046",  -- 242        mulq c0
        x"302F",  -- 243        sub  t
        x"8048",  -- 244        st   cx
        x"0043",  -- 245        ld   hsv
        x"6046",  -- 246        mulq c0
        x"802F",  -- 247        st   t
        x"0042",  -- 248        ld   hcv
        x"6047",  -- 249        mulq s0
        x"102F",  -- 250        add  t
        x"8049",  -- 251        st   cy
        x"0045",  -- 252        ld   mv
        x"8310",  -- 253        st   >x
        x"003C",  -- 254        ld   kx
        x"6048",  -- 255        mulq cx
        x"8DA0",  -- 256        st   lst+32[x]
        x"5002",  -- 257        shr  1
        x"802F",  -- 258        st   t
        x"003E",  -- 259        ld   cm1
        x"4DA0",  -- 260        mul  lst+32[x]
        x"0206",  -- 261        ld   <ql
        x"302F",  -- 262        sub  t
        x"8030",  -- 263        st   q
        x"003D",  -- 264        ld   ky
        x"6049",  -- 265        mulq cy
        x"8DB0",  -- 266        st   lst+48[x]
        x"5002",  -- 267        shr  1
        x"802F",  -- 268        st   t
        x"003F",  -- 269        ld   rm1
        x"4DB0",  -- 270        mul  lst+48[x]
        x"0206",  -- 271        ld   <ql
        x"302F",  -- 272        sub  t
        x"1030",  -- 273        add  q
        x"8030",  -- 274        st   q
        x"0033",  -- 275        ld   f8
        x"D118",  -- 276        jn   mi1
        x"0002",  -- 277        ld   zero
        x"3030",  -- 278        sub  q
        x"8030",  -- 279        st   q
        x"0032",  -- 280 mi1    ld   f9
        x"D120",  -- 281        jn   dr1
        x"0D40",  -- 282        ld   dr[x]
        x"500A",  -- 283        shr  5
        x"802F",  -- 284        st   t
        x"0D40",  -- 285        ld   dr[x]
        x"302F",  -- 286        sub  t
        x"C13C",  -- 287        jmp  dr4
        x"0045",  -- 288 dr1    ld   mv
        x"3009",  -- 289        sub  c6
        x"D128",  -- 290        jn   dr2
        x"0024",  -- 291        ld   dax
        x"4048",  -- 292        mul  cx
        x"802F",  -- 293        st   t
        x"0025",  -- 294        ld   day
        x"C12F",  -- 295        jmp  dr3
        x"0026",  -- 296 dr2    ld   dbx
        x"4048",  -- 297        mul  cx
        x"802F",  -- 298        st   t
        x"0002",  -- 299        ld   zero
        x"302F",  -- 300        sub  t
        x"802F",  -- 301        st   t
        x"0027",  -- 302        ld   dby
        x"4049",  -- 303 dr3    mul  cy
        x"102F",  -- 304        add  t
        x"802F",  -- 305        st   t
        x"0209",  -- 306        ld   <ft
        x"3005",  -- 307        sub  c2
        x"D138",  -- 308        jn   dr5
        x"002F",  -- 309        ld   t
        x"102F",  -- 310        add  t
        x"802F",  -- 311        st   t
        x"002F",  -- 312 dr5    ld   t
        x"1044",  -- 313        add  dth
        x"5008",  -- 314        shr  4
        x"1D40",  -- 315        add  dr[x]
        x"8D40",  -- 316 dr4    st   dr[x]
        x"0022",  -- 317        ld   c68
        x"4048",  -- 318        mul  cx
        x"1048",  -- 319        add  cx
        x"1048",  -- 320        add  cx
        x"1048",  -- 321        add  cx
        x"1D40",  -- 322        add  dr[x]
        x"1030",  -- 323        add  q
        x"8030",  -- 324        st   q
        x"0023",  -- 325        ld   c24
        x"4049",  -- 326        mul  cy
        x"1049",  -- 327        add  cy
        x"1049",  -- 328        add  cy
        x"1030",  -- 329        add  q
        x"8D90",  -- 330        st   lst+16[x]
        x"0045",  -- 331        ld   mv
        x"3009",  -- 332        sub  c6
        x"D156",  -- 333        jn   wv1
        x"3000",  -- 334        sub  one
        x"E156",  -- 335        jp   wv1
        x"0039",  -- 336        ld   i5v
        x"803A",  -- 337        st   ix
        x"0040",  -- 338        ld   hcb
        x"8042",  -- 339        st   hcv
        x"0041",  -- 340        ld   hsb
        x"8043",  -- 341        st   hsv
        x"0045",  -- 342 wv1    ld   mv
        x"3000",  -- 343        sub  one
        x"E0E4",  -- 344        jp   wv
        x"005D",  -- 345        ld   e+5
        x"6028",  -- 346        mulq cfv
        x"802F",  -- 347        st   t
        x"0031",  -- 348        ld   f11
        x"E161",  -- 349        jp   ca1
        x"005D",  -- 350        ld   e+5
        x"6029",  -- 351        mulq cfo
        x"802F",  -- 352        st   t
        x"002F",  -- 353 ca1    ld   t
        x"8184",  -- 354        st   lst+4
        x"005D",  -- 355        ld   e+5
        x"1011",  -- 356        add  c512
        x"5014",  -- 357        shr  10
        x"8185",  -- 358        st   lst+5
        x"006B",  -- 359        ld   zn+3
        x"8187",  -- 360        st   lst+7
        x"006C",  -- 361        ld   zn+4
        x"8188",  -- 362        st   lst+8
        x"C16B",  -- 363 halt   jmp  halt
        x"0000",  -- 364
        x"0000",  -- 365
        x"0000",  -- 366
        x"0000",  -- 367
        x"0000",  -- 368
        x"0000",  -- 369
        x"0000",  -- 370
        x"0000",  -- 371
        x"0000",  -- 372
        x"0000",  -- 373
        x"0000",  -- 374
        x"0000",  -- 375
        x"0000",  -- 376
        x"0000",  -- 377
        x"0000",  -- 378
        x"0000",  -- 379
        x"0000",  -- 380
        x"0000",  -- 381
        x"0000",  -- 382
        x"0000",  -- 383
        x"0000",  -- 384
        x"0000",  -- 385
        x"0000",  -- 386
        x"0000",  -- 387
        x"0000",  -- 388
        x"0000",  -- 389
        x"0000",  -- 390
        x"0000",  -- 391
        x"0000",  -- 392
        x"0000",  -- 393
        x"0000",  -- 394
        x"0000",  -- 395
        x"0000",  -- 396
        x"0000",  -- 397
        x"0000",  -- 398
        x"0000",  -- 399
        x"0000",  -- 400
        x"0000",  -- 401
        x"0000",  -- 402
        x"0000",  -- 403
        x"0000",  -- 404
        x"0000",  -- 405
        x"0000",  -- 406
        x"0000",  -- 407
        x"0000",  -- 408
        x"0000",  -- 409
        x"0000",  -- 410
        x"0000",  -- 411
        x"0000",  -- 412
        x"0000",  -- 413
        x"0000",  -- 414
        x"0000",  -- 415
        x"0000",  -- 416
        x"0000",  -- 417
        x"0000",  -- 418
        x"0000",  -- 419
        x"0000",  -- 420
        x"0000",  -- 421
        x"0000",  -- 422
        x"0000",  -- 423
        x"0000",  -- 424
        x"0000",  -- 425
        x"0000",  -- 426
        x"0000",  -- 427
        x"0000",  -- 428
        x"0000",  -- 429
        x"0000",  -- 430
        x"0000",  -- 431
        x"0000",  -- 432
        x"0000",  -- 433
        x"0000",  -- 434
        x"0000",  -- 435
        x"0000",  -- 436
        x"0000",  -- 437
        x"0000",  -- 438
        x"0000",  -- 439
        x"0000",  -- 440
        x"0000",  -- 441
        x"0000",  -- 442
        x"0000",  -- 443
        x"0000",  -- 444
        x"0000",  -- 445
        x"0000",  -- 446
        x"0000",  -- 447
        x"0000",  -- 448
        x"0000",  -- 449
        x"0000",  -- 450
        x"0000",  -- 451
        x"0000",  -- 452
        x"0000",  -- 453
        x"0000",  -- 454
        x"0000",  -- 455
        x"0000",  -- 456
        x"0000",  -- 457
        x"0000",  -- 458
        x"0000",  -- 459
        x"0000",  -- 460
        x"0000",  -- 461
        x"0000",  -- 462
        x"0000",  -- 463
        x"0000",  -- 464
        x"0000",  -- 465
        x"0000",  -- 466
        x"0000",  -- 467
        x"0000",  -- 468
        x"0000",  -- 469
        x"0000",  -- 470
        x"0000",  -- 471
        x"0000",  -- 472
        x"0000",  -- 473
        x"0000",  -- 474
        x"0000",  -- 475
        x"0000",  -- 476
        x"0000",  -- 477
        x"0000",  -- 478
        x"0000",  -- 479
        x"0000",  -- 480
        x"0000",  -- 481
        x"0000",  -- 482
        x"0000",  -- 483
        x"0000",  -- 484
        x"0000",  -- 485
        x"0000",  -- 486
        x"0000",  -- 487
        x"0000",  -- 488
        x"0000",  -- 489
        x"0000",  -- 490
        x"0000",  -- 491
        x"0000",  -- 492
        x"0000",  -- 493
        x"0000",  -- 494
        x"0000",  -- 495
        x"0000",  -- 496
        x"0000",  -- 497
        x"0000",  -- 498
        x"0000",  -- 499
        x"0000",  -- 500
        x"0000",  -- 501
        x"0000",  -- 502
        x"0000",  -- 503
        x"0000",  -- 504
        x"0000",  -- 505
        x"0000",  -- 506
        x"0000",  -- 507
        x"0000",  -- 508
        x"0000",  -- 509
        x"0000",  -- 510
        x"0000",  -- 511
        x"0001",  -- 512 one    1
        x"FFFF",  -- 513 mone   -1
        x"0000",  -- 514 zero   0
        x"8000",  -- 515 cmin   -32768
        x"7FFF",  -- 516 c7fff  32767
        x"0002",  -- 517 c2     2
        x"0003",  -- 518 c3     3
        x"0004",  -- 519 c4     4
        x"0005",  -- 520 c5     5
        x"0006",  -- 521 c6     6
        x"0007",  -- 522 c7     7
        x"0008",  -- 523 c8     8
        x"000B",  -- 524 c11    11
        x"0010",  -- 525 c16    16
        x"0011",  -- 526 c17    17
        x"0080",  -- 527 c128   128
        x"0100",  -- 528 c256   256
        x"0200",  -- 529 c512   512
        x"1000",  -- 530 c4096  4096
        x"4000",  -- 531 c16384 16384
        x"1CCD",  -- 532 c225   7373
        x"6312",  -- 533 c774   25362
        x"0666",  -- 534 cg0    1638
        x"4333",  -- 535 cg1    17203
        x"1C29",  -- 536 cg2    7209
        x"1669",  -- 537 cb0    5737
        x"2CD1",  -- 538 cb1    11473
        x"0D71",  -- 539 cp0    3441
        x"66B5",  -- 540 cp1    26293
        x"194B",  -- 541 cp2    6475
        x"48F6",  -- 542 cp3    18678
        x"0666",  -- 543 cp4    1638
        x"5000",  -- 544 ca0    20480
        x"304D",  -- 545 w8     12365
        x"AE14",  -- 546 c68    44564
        x"3D71",  -- 547 c24    15729
        x"2948",  -- 548 dax    10568
        x"1083",  -- 549 day    4227
        x"0D36",  -- 550 dbx    3382
        x"1CE6",  -- 551 dby    7398
        x"00F4",  -- 552 cfv    244
        x"0034",  -- 553 cfo    52
        x"0000",  -- 554 fc     0
        x"0000",  -- 555 bt     0
        x"0000",  -- 556 xv     0
        x"0000",  -- 557 yv     0
        x"0000",  -- 558 ye     0
        x"0000",  -- 559 t      0
        x"0000",  -- 560 q      0
        x"0000",  -- 561 f11    0
        x"0000",  -- 562 f9     0
        x"0000",  -- 563 f8     0
        x"0000",  -- 564 gb     0
        x"0000",  -- 565 gg     0
        x"0000",  -- 566 ww     0
        x"0000",  -- 567 g1     0
        x"0000",  -- 568 sdv    0
        x"0000",  -- 569 i5v    0
        x"0000",  -- 570 ix     0
        x"0000",  -- 571 lam    0
        x"0000",  -- 572 kx     0
        x"0000",  -- 573 ky     0
        x"0000",  -- 574 cm1    0
        x"0000",  -- 575 rm1    0
        x"0000",  -- 576 hcb    0
        x"0000",  -- 577 hsb    0
        x"0000",  -- 578 hcv    0
        x"0000",  -- 579 hsv    0
        x"0000",  -- 580 dth    0
        x"0000",  -- 581 mv     0
        x"0000",  -- 582 c0     0
        x"0000",  -- 583 s0     0
        x"0000",  -- 584 cx     0
        x"0000",  -- 585 cy     0
        x"0000",  -- 586
        x"0000",  -- 587
        x"0000",  -- 588
        x"0000",  -- 589
        x"0000",  -- 590
        x"0000",  -- 591
        x"0000",  -- 592 h      0, 0, 15072, 0, 0, 32736, 0, 14720
        x"0000",  -- 593        0, 0, 15072, 0, 0, 32736, 0, 14720
        x"3AE0",  -- 594        0, 0, 15072, 0, 0, 32736, 0, 14720
        x"0000",  -- 595        0, 0, 15072, 0, 0, 32736, 0, 14720
        x"0000",  -- 596        0, 0, 15072, 0, 0, 32736, 0, 14720
        x"7FE0",  -- 597        0, 0, 15072, 0, 0, 32736, 0, 14720
        x"0000",  -- 598        0, 0, 15072, 0, 0, 32736, 0, 14720
        x"3980",  -- 599        0, 0, 15072, 0, 0, 32736, 0, 14720
        x"0000",  -- 600 e      0, 0, 15072, 0, 0, 32736, 0, 14720
        x"0000",  -- 601        0, 0, 15072, 0, 0, 32736, 0, 14720
        x"3AE0",  -- 602        0, 0, 15072, 0, 0, 32736, 0, 14720
        x"0000",  -- 603        0, 0, 15072, 0, 0, 32736, 0, 14720
        x"0000",  -- 604        0, 0, 15072, 0, 0, 32736, 0, 14720
        x"7FE0",  -- 605        0, 0, 15072, 0, 0, 32736, 0, 14720
        x"0000",  -- 606        0, 0, 15072, 0, 0, 32736, 0, 14720
        x"3980",  -- 607        0, 0, 15072, 0, 0, 32736, 0, 14720
        x"0005",  -- 608 nz     5, 5, 0, 4, 6, 0, 0, 0
        x"0005",  -- 609        5, 5, 0, 4, 6, 0, 0, 0
        x"0000",  -- 610        5, 5, 0, 4, 6, 0, 0, 0
        x"0004",  -- 611        5, 5, 0, 4, 6, 0, 0, 0
        x"0006",  -- 612        5, 5, 0, 4, 6, 0, 0, 0
        x"0000",  -- 613        5, 5, 0, 4, 6, 0, 0, 0
        x"0000",  -- 614        5, 5, 0, 4, 6, 0, 0, 0
        x"0000",  -- 615        5, 5, 0, 4, 6, 0, 0, 0
        x"0000",  -- 616 zn     0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 617        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 618        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 619        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 620        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 621        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 622        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 623        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 624 g0     0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 625        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 626        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 627        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 628        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 629        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 630        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 631        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 632 ph     0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 633        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 634        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 635        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 636        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 637        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 638        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 639        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 640 sn     0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 641        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 642        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 643        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 644        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 645        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 646        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 647        0, 0, 0, 0, 0, 0, 0, 0
        x"0031",  -- 648 inc    49, 31, 40, 34
        x"001F",  -- 649        49, 31, 40, 34
        x"0028",  -- 650        49, 31, 40, 34
        x"0022",  -- 651        49, 31, 40, 34
        x"8B35",  -- 652 off    35637, 33914, 62329, 41584
        x"847A",  -- 653        35637, 33914, 62329, 41584
        x"F379",  -- 654        35637, 33914, 62329, 41584
        x"A270",  -- 655        35637, 33914, 62329, 41584
        x"FFFF",  -- 656 q4n    65535, 43691, 32768, 26214, 21845, 0, 0, 0
        x"AAAB",  -- 657        65535, 43691, 32768, 26214, 21845, 0, 0, 0
        x"8000",  -- 658        65535, 43691, 32768, 26214, 21845, 0, 0, 0
        x"6666",  -- 659        65535, 43691, 32768, 26214, 21845, 0, 0, 0
        x"5555",  -- 660        65535, 43691, 32768, 26214, 21845, 0, 0, 0
        x"0000",  -- 661        65535, 43691, 32768, 26214, 21845, 0, 0, 0
        x"0000",  -- 662        65535, 43691, 32768, 26214, 21845, 0, 0, 0
        x"0000",  -- 663        65535, 43691, 32768, 26214, 21845, 0, 0, 0
        x"7FFF",  -- 664 lamf   32767, 32767, 27852, 29318, 26526, 0, 0, 0
        x"7FFF",  -- 665        32767, 32767, 27852, 29318, 26526, 0, 0, 0
        x"6CCC",  -- 666        32767, 32767, 27852, 29318, 26526, 0, 0, 0
        x"7286",  -- 667        32767, 32767, 27852, 29318, 26526, 0, 0, 0
        x"679E",  -- 668        32767, 32767, 27852, 29318, 26526, 0, 0, 0
        x"0000",  -- 669        32767, 32767, 27852, 29318, 26526, 0, 0, 0
        x"0000",  -- 670        32767, 32767, 27852, 29318, 26526, 0, 0, 0
        x"0000",  -- 671        32767, 32767, 27852, 29318, 26526, 0, 0, 0
        x"0003",  -- 672 sd     3, 2, 1, 1, 1, 0, 0, 0
        x"0002",  -- 673        3, 2, 1, 1, 1, 0, 0, 0
        x"0001",  -- 674        3, 2, 1, 1, 1, 0, 0, 0
        x"0001",  -- 675        3, 2, 1, 1, 1, 0, 0, 0
        x"0001",  -- 676        3, 2, 1, 1, 1, 0, 0, 0
        x"0000",  -- 677        3, 2, 1, 1, 1, 0, 0, 0
        x"0000",  -- 678        3, 2, 1, 1, 1, 0, 0, 0
        x"0000",  -- 679        3, 2, 1, 1, 1, 0, 0, 0
        x"000F",  -- 680 i5     15, 10, 11, 15, 5, 0, 0, 0
        x"000A",  -- 681        15, 10, 11, 15, 5, 0, 0, 0
        x"000B",  -- 682        15, 10, 11, 15, 5, 0, 0, 0
        x"000F",  -- 683        15, 10, 11, 15, 5, 0, 0, 0
        x"0005",  -- 684        15, 10, 11, 15, 5, 0, 0, 0
        x"0000",  -- 685        15, 10, 11, 15, 5, 0, 0, 0
        x"0000",  -- 686        15, 10, 11, 15, 5, 0, 0, 0
        x"0000",  -- 687        15, 10, 11, 15, 5, 0, 0, 0
        x"6060",  -- 688 vx     24672, 24672, 37009, 49345, 49345, 49345, 49345, 0
        x"6060",  -- 689        24672, 24672, 37009, 49345, 49345, 49345, 49345, 0
        x"9091",  -- 690        24672, 24672, 37009, 49345, 49345, 49345, 49345, 0
        x"C0C1",  -- 691        24672, 24672, 37009, 49345, 49345, 49345, 49345, 0
        x"C0C1",  -- 692        24672, 24672, 37009, 49345, 49345, 49345, 49345, 0
        x"C0C1",  -- 693        24672, 24672, 37009, 49345, 49345, 49345, 49345, 0
        x"C0C1",  -- 694        24672, 24672, 37009, 49345, 49345, 49345, 49345, 0
        x"0000",  -- 695        24672, 24672, 37009, 49345, 49345, 49345, 49345, 0
        x"3030",  -- 696 vy     12336, 24672, 18504, 27756, 55513, 23130, 46261, 0
        x"6060",  -- 697        12336, 24672, 18504, 27756, 55513, 23130, 46261, 0
        x"4848",  -- 698        12336, 24672, 18504, 27756, 55513, 23130, 46261, 0
        x"6C6C",  -- 699        12336, 24672, 18504, 27756, 55513, 23130, 46261, 0
        x"D8D9",  -- 700        12336, 24672, 18504, 27756, 55513, 23130, 46261, 0
        x"5A5A",  -- 701        12336, 24672, 18504, 27756, 55513, 23130, 46261, 0
        x"B4B5",  -- 702        12336, 24672, 18504, 27756, 55513, 23130, 46261, 0
        x"0000",  -- 703        12336, 24672, 18504, 27756, 55513, 23130, 46261, 0
        x"007B",  -- 704 colm   123, 123, 83, 48, 48, 48, 48, 0
        x"007B",  -- 705        123, 123, 83, 48, 48, 48, 48, 0
        x"0053",  -- 706        123, 123, 83, 48, 48, 48, 48, 0
        x"0030",  -- 707        123, 123, 83, 48, 48, 48, 48, 0
        x"0030",  -- 708        123, 123, 83, 48, 48, 48, 48, 0
        x"0030",  -- 709        123, 123, 83, 48, 48, 48, 48, 0
        x"0030",  -- 710        123, 123, 83, 48, 48, 48, 48, 0
        x"0000",  -- 711        123, 123, 83, 48, 48, 48, 48, 0
        x"0088",  -- 712 rowm   136, 69, 91, 61, 31, 73, 37, 0
        x"0045",  -- 713        136, 69, 91, 61, 31, 73, 37, 0
        x"005B",  -- 714        136, 69, 91, 61, 31, 73, 37, 0
        x"003D",  -- 715        136, 69, 91, 61, 31, 73, 37, 0
        x"001F",  -- 716        136, 69, 91, 61, 31, 73, 37, 0
        x"0049",  -- 717        136, 69, 91, 61, 31, 73, 37, 0
        x"0025",  -- 718        136, 69, 91, 61, 31, 73, 37, 0
        x"0000",  -- 719        136, 69, 91, 61, 31, 73, 37, 0
        x"0000",  -- 720
        x"0000",  -- 721
        x"0000",  -- 722
        x"0000",  -- 723
        x"0000",  -- 724
        x"0000",  -- 725
        x"0000",  -- 726
        x"0000",  -- 727
        x"0000",  -- 728
        x"0000",  -- 729
        x"0000",  -- 730
        x"0000",  -- 731
        x"0000",  -- 732
        x"0000",  -- 733
        x"0000",  -- 734
        x"0000",  -- 735
        x"7FFF",  -- 736 cs     32767, 28377, 16384, 0, -16383, -28377, 32767, 23170, 0, -23170, 32767, 26509, 10126, -10126, -26509, 32767
        x"6ED9",  -- 737        32767, 28377, 16384, 0, -16383, -28377, 32767, 23170, 0, -23170, 32767, 26509, 10126, -10126, -26509, 32767
        x"4000",  -- 738        32767, 28377, 16384, 0, -16383, -28377, 32767, 23170, 0, -23170, 32767, 26509, 10126, -10126, -26509, 32767
        x"0000",  -- 739        32767, 28377, 16384, 0, -16383, -28377, 32767, 23170, 0, -23170, 32767, 26509, 10126, -10126, -26509, 32767
        x"C001",  -- 740        32767, 28377, 16384, 0, -16383, -28377, 32767, 23170, 0, -23170, 32767, 26509, 10126, -10126, -26509, 32767
        x"9127",  -- 741        32767, 28377, 16384, 0, -16383, -28377, 32767, 23170, 0, -23170, 32767, 26509, 10126, -10126, -26509, 32767
        x"7FFF",  -- 742        32767, 28377, 16384, 0, -16383, -28377, 32767, 23170, 0, -23170, 32767, 26509, 10126, -10126, -26509, 32767
        x"5A82",  -- 743        32767, 28377, 16384, 0, -16383, -28377, 32767, 23170, 0, -23170, 32767, 26509, 10126, -10126, -26509, 32767
        x"0000",  -- 744        32767, 28377, 16384, 0, -16383, -28377, 32767, 23170, 0, -23170, 32767, 26509, 10126, -10126, -26509, 32767
        x"A57E",  -- 745        32767, 28377, 16384, 0, -16383, -28377, 32767, 23170, 0, -23170, 32767, 26509, 10126, -10126, -26509, 32767
        x"7FFF",  -- 746        32767, 28377, 16384, 0, -16383, -28377, 32767, 23170, 0, -23170, 32767, 26509, 10126, -10126, -26509, 32767
        x"678D",  -- 747        32767, 28377, 16384, 0, -16383, -28377, 32767, 23170, 0, -23170, 32767, 26509, 10126, -10126, -26509, 32767
        x"278E",  -- 748        32767, 28377, 16384, 0, -16383, -28377, 32767, 23170, 0, -23170, 32767, 26509, 10126, -10126, -26509, 32767
        x"D872",  -- 749        32767, 28377, 16384, 0, -16383, -28377, 32767, 23170, 0, -23170, 32767, 26509, 10126, -10126, -26509, 32767
        x"9873",  -- 750        32767, 28377, 16384, 0, -16383, -28377, 32767, 23170, 0, -23170, 32767, 26509, 10126, -10126, -26509, 32767
        x"7FFF",  -- 751        32767, 28377, 16384, 0, -16383, -28377, 32767, 23170, 0, -23170, 32767, 26509, 10126, -10126, -26509, 32767
        x"0000",  -- 752 ds     0, 16383, 28377, 32767, 28377, 16383, 0, 23170, 32767, 23170, 0, 19260, 31163, 31163, 19260, 0
        x"3FFF",  -- 753        0, 16383, 28377, 32767, 28377, 16383, 0, 23170, 32767, 23170, 0, 19260, 31163, 31163, 19260, 0
        x"6ED9",  -- 754        0, 16383, 28377, 32767, 28377, 16383, 0, 23170, 32767, 23170, 0, 19260, 31163, 31163, 19260, 0
        x"7FFF",  -- 755        0, 16383, 28377, 32767, 28377, 16383, 0, 23170, 32767, 23170, 0, 19260, 31163, 31163, 19260, 0
        x"6ED9",  -- 756        0, 16383, 28377, 32767, 28377, 16383, 0, 23170, 32767, 23170, 0, 19260, 31163, 31163, 19260, 0
        x"3FFF",  -- 757        0, 16383, 28377, 32767, 28377, 16383, 0, 23170, 32767, 23170, 0, 19260, 31163, 31163, 19260, 0
        x"0000",  -- 758        0, 16383, 28377, 32767, 28377, 16383, 0, 23170, 32767, 23170, 0, 19260, 31163, 31163, 19260, 0
        x"5A82",  -- 759        0, 16383, 28377, 32767, 28377, 16383, 0, 23170, 32767, 23170, 0, 19260, 31163, 31163, 19260, 0
        x"7FFF",  -- 760        0, 16383, 28377, 32767, 28377, 16383, 0, 23170, 32767, 23170, 0, 19260, 31163, 31163, 19260, 0
        x"5A82",  -- 761        0, 16383, 28377, 32767, 28377, 16383, 0, 23170, 32767, 23170, 0, 19260, 31163, 31163, 19260, 0
        x"0000",  -- 762        0, 16383, 28377, 32767, 28377, 16383, 0, 23170, 32767, 23170, 0, 19260, 31163, 31163, 19260, 0
        x"4B3C",  -- 763        0, 16383, 28377, 32767, 28377, 16383, 0, 23170, 32767, 23170, 0, 19260, 31163, 31163, 19260, 0
        x"79BB",  -- 764        0, 16383, 28377, 32767, 28377, 16383, 0, 23170, 32767, 23170, 0, 19260, 31163, 31163, 19260, 0
        x"79BB",  -- 765        0, 16383, 28377, 32767, 28377, 16383, 0, 23170, 32767, 23170, 0, 19260, 31163, 31163, 19260, 0
        x"4B3C",  -- 766        0, 16383, 28377, 32767, 28377, 16383, 0, 23170, 32767, 23170, 0, 19260, 31163, 31163, 19260, 0
        x"0000",  -- 767        0, 16383, 28377, 32767, 28377, 16383, 0, 23170, 32767, 23170, 0, 19260, 31163, 31163, 19260, 0
        x"2000",  -- 768 hc     8192, 4096, 8192, 12288, 12288, 8192, 6144, 10240
        x"1000",  -- 769        8192, 4096, 8192, 12288, 12288, 8192, 6144, 10240
        x"2000",  -- 770        8192, 4096, 8192, 12288, 12288, 8192, 6144, 10240
        x"3000",  -- 771        8192, 4096, 8192, 12288, 12288, 8192, 6144, 10240
        x"3000",  -- 772        8192, 4096, 8192, 12288, 12288, 8192, 6144, 10240
        x"2000",  -- 773        8192, 4096, 8192, 12288, 12288, 8192, 6144, 10240
        x"1800",  -- 774        8192, 4096, 8192, 12288, 12288, 8192, 6144, 10240
        x"2800",  -- 775        8192, 4096, 8192, 12288, 12288, 8192, 6144, 10240
        x"3000",  -- 776        12288, 14336, 8192, 6992, 11088, 9889, 13985, 8192
        x"3800",  -- 777        12288, 14336, 8192, 6992, 11088, 9889, 13985, 8192
        x"2000",  -- 778        12288, 14336, 8192, 6992, 11088, 9889, 13985, 8192
        x"1B50",  -- 779        12288, 14336, 8192, 6992, 11088, 9889, 13985, 8192
        x"2B50",  -- 780        12288, 14336, 8192, 6992, 11088, 9889, 13985, 8192
        x"26A1",  -- 781        12288, 14336, 8192, 6992, 11088, 9889, 13985, 8192
        x"36A1",  -- 782        12288, 14336, 8192, 6992, 11088, 9889, 13985, 8192
        x"2000",  -- 783        12288, 14336, 8192, 6992, 11088, 9889, 13985, 8192
        x"1CF2",  -- 784        7410, 11506, 10723, 17351, 8192, 7643, 11739, 11190
        x"2CF2",  -- 785        7410, 11506, 10723, 17351, 8192, 7643, 11739, 11190
        x"29E3",  -- 786        7410, 11506, 10723, 17351, 8192, 7643, 11739, 11190
        x"43C7",  -- 787        7410, 11506, 10723, 17351, 8192, 7643, 11739, 11190
        x"2000",  -- 788        7410, 11506, 10723, 17351, 8192, 7643, 11739, 11190
        x"1DDB",  -- 789        7410, 11506, 10723, 17351, 8192, 7643, 11739, 11190
        x"2DDB",  -- 790        7410, 11506, 10723, 17351, 8192, 7643, 11739, 11190
        x"2BB6",  -- 791        7410, 11506, 10723, 17351, 8192, 7643, 11739, 11190
        x"3BB6",  -- 792        15286, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 793        15286, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 794        15286, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 795        15286, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 796        15286, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 797        15286, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 798        15286, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 799        15286, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 800 hs     0, 4096, 4096, 0, 4096, 0, 3547, 3547
        x"1000",  -- 801        0, 4096, 4096, 0, 4096, 0, 3547, 3547
        x"1000",  -- 802        0, 4096, 4096, 0, 4096, 0, 3547, 3547
        x"0000",  -- 803        0, 4096, 4096, 0, 4096, 0, 3547, 3547
        x"1000",  -- 804        0, 4096, 4096, 0, 4096, 0, 3547, 3547
        x"0000",  -- 805        0, 4096, 4096, 0, 4096, 0, 3547, 3547
        x"0DDB",  -- 806        0, 4096, 4096, 0, 4096, 0, 3547, 3547
        x"0DDB",  -- 807        0, 4096, 4096, 0, 4096, 0, 3547, 3547
        x"0000",  -- 808        0, 3546, 0, 2896, 2896, 0, 0, 0
        x"0DDA",  -- 809        0, 3546, 0, 2896, 2896, 0, 0, 0
        x"0000",  -- 810        0, 3546, 0, 2896, 2896, 0, 0, 0
        x"0B50",  -- 811        0, 3546, 0, 2896, 2896, 0, 0, 0
        x"0B50",  -- 812        0, 3546, 0, 2896, 2896, 0, 0, 0
        x"0000",  -- 813        0, 3546, 0, 2896, 2896, 0, 0, 0
        x"0000",  -- 814        0, 3546, 0, 2896, 2896, 0, 0, 0
        x"0000",  -- 815        0, 3546, 0, 2896, 2896, 0, 0, 0
        x"0968",  -- 816        2408, 2408, 0, 0, 0, 2048, 2048, 0
        x"0968",  -- 817        2408, 2408, 0, 0, 0, 2048, 2048, 0
        x"0000",  -- 818        2408, 2408, 0, 0, 0, 2048, 2048, 0
        x"0000",  -- 819        2408, 2408, 0, 0, 0, 2048, 2048, 0
        x"0000",  -- 820        2408, 2408, 0, 0, 0, 2048, 2048, 0
        x"0800",  -- 821        2408, 2408, 0, 0, 0, 2048, 2048, 0
        x"0800",  -- 822        2408, 2408, 0, 0, 0, 2048, 2048, 0
        x"0000",  -- 823        2408, 2408, 0, 0, 0, 2048, 2048, 0
        x"0000",  -- 824        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 825        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 826        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 827        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 828        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 829        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 830        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 831        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 832 dr     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 833        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 834        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 835        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 836        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 837        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 838        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 839        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 840        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 841        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 842        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 843        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 844        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 845        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 846        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 847        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 848
        x"0000",  -- 849
        x"0000",  -- 850
        x"0000",  -- 851
        x"0000",  -- 852
        x"0000",  -- 853
        x"0000",  -- 854
        x"0000",  -- 855
        x"0000",  -- 856
        x"0000",  -- 857
        x"0000",  -- 858
        x"0000",  -- 859
        x"0000",  -- 860
        x"0000",  -- 861
        x"0000",  -- 862
        x"0000",  -- 863
        x"0000",  -- 864
        x"0000",  -- 865
        x"0000",  -- 866
        x"0000",  -- 867
        x"0000",  -- 868
        x"0000",  -- 869
        x"0000",  -- 870
        x"0000",  -- 871
        x"0000",  -- 872
        x"0000",  -- 873
        x"0000",  -- 874
        x"0000",  -- 875
        x"0000",  -- 876
        x"0000",  -- 877
        x"0000",  -- 878
        x"0000",  -- 879
        x"0000",  -- 880
        x"0000",  -- 881
        x"0000",  -- 882
        x"0000",  -- 883
        x"0000",  -- 884
        x"0000",  -- 885
        x"0000",  -- 886
        x"0000",  -- 887
        x"0000",  -- 888
        x"0000",  -- 889
        x"0000",  -- 890
        x"0000",  -- 891
        x"0000",  -- 892
        x"0000",  -- 893
        x"0000",  -- 894
        x"0000",  -- 895
        x"0000",  -- 896 lst    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 897        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 898        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 899        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 900        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 901        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 902        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 903        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 904        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 905        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 906        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 907        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 908        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 909        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 910        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 911        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 912 lst1   0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 913        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 914        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 915        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 916        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 917        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 918        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 919        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 920        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 921        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 922        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 923        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 924        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 925        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 926        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 927        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 928 lst2   0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 929        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 930        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 931        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 932        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 933        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 934        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 935        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 936        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 937        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 938        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 939        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 940        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 941        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 942        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 943        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 944 lst3   0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 945        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 946        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 947        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 948        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 949        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 950        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 951        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 952        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 953        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 954        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 955        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 956        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 957        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 958        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 959        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        others => x"0000"
        -- >>>
    );

    -- a quarter of a cosine: value 13, the low 3 bits of the slope
    signal r_cos : t_r16 := (
        x"FFF8", x"FFF8", x"FFF8", x"FFF9", x"FFF1", x"FFE1", x"FFD1", x"FFC1", x"FFB1", x"FF99", x"FF8A", x"FF6A", x"FF52", x"FF32", x"FF0A", x"FEEA",
        x"FECB", x"FEA3", x"FE73", x"FE43", x"FE13", x"FDE3", x"FDAB", x"FD7C", x"FD3C", x"FD04", x"FCC4", x"FC7C", x"FC3C", x"FBFD", x"FBB5", x"FB65",
        x"FB15", x"FAC5", x"FA75", x"FA1D", x"F9CE", x"F976", x"F916", x"F8B6", x"F856", x"F7EE", x"F78E", x"F727", x"F6BF", x"F64F", x"F5DF", x"F56F",
        x"F4F7", x"F488", x"F408", x"F390", x"F310", x"F290", x"F210", x"F188", x"F109", x"F081", x"EFF1", x"EF69", x"EED1", x"EE41", x"EDA9", x"ED1A",
        x"EC82", x"EBEA", x"EB4A", x"EAAA", x"EA02", x"E962", x"E8C3", x"E813", x"E76B", x"E6BB", x"E60B", x"E55B", x"E4A3", x"E3F4", x"E33C", x"E284",
        x"E1C4", x"E104", x"E044", x"DF7C", x"DEBC", x"DDF5", x"DD2D", x"DC65", x"DB95", x"DAC5", x"D9ED", x"D91D", x"D84E", x"D776", x"D696", x"D5B6",
        x"D4DE", x"D3F6", x"D316", x"D22E", x"D14F", x"D067", x"CF7F", x"CE8F", x"CD9F", x"CCAF", x"CBB7", x"CAC7", x"C9D0", x"C8D0", x"C7D8", x"C6D8",
        x"C5E0", x"C4D8", x"C3D8", x"C2D0", x"C1D0", x"C0C9", x"BFC1", x"BEB9", x"BDA9", x"BC99", x"BB89", x"BA71", x"B961", x"B849", x"B73A", x"B61A",
        x"B502", x"B3E2", x"B2C2", x"B1A2", x"B07A", x"AF5A", x"AE32", x"AD13", x"ABEB", x"AABB", x"A98B", x"A863", x"A733", x"A5FB", x"A4CB", x"A393",
        x"A25B", x"A12C", x"9FF4", x"9EBC", x"9D7C", x"9C3C", x"9AFC", x"99BC", x"987C", x"9734", x"95EC", x"94AD", x"9365", x"921D", x"90CD", x"8F85",
        x"8E35", x"8CE5", x"8B95", x"8A45", x"88ED", x"8795", x"8645", x"84F6", x"839E", x"823E", x"80E6", x"7F86", x"7E2E", x"7CCE", x"7B6E", x"7A06",
        x"78A6", x"7746", x"75DE", x"7476", x"730E", x"71AF", x"7047", x"6EDF", x"6D6F", x"6C07", x"6A97", x"6927", x"67B7", x"6647", x"64D7", x"6367",
        x"61EF", x"607F", x"5F07", x"5D8F", x"5C17", x"5AA0", x"5928", x"57B0", x"5638", x"54B8", x"5340", x"51C0", x"5040", x"4EC0", x"4D48", x"4BC8",
        x"4A40", x"48C0", x"4740", x"45C0", x"4438", x"42B8", x"4130", x"3FA8", x"3E28", x"3CA0", x"3B18", x"3999", x"3811", x"3689", x"34F9", x"3371",
        x"31E9", x"3061", x"2ED1", x"2D49", x"2BB9", x"2A31", x"28A1", x"2711", x"2589", x"23F9", x"2269", x"20D9", x"1F49", x"1DB9", x"1C29", x"1A99",
        x"1909", x"1779", x"15E9", x"1459", x"12C9", x"1139", x"0FA9", x"0E11", x"0C81", x"0AF1", x"0961", x"07D1", x"0639", x"04A9", x"0319", x"0189");
    -- log2: value 11 (1/2048), slope 5
    signal r_log : t_r16 := (
        x"002B", x"018C", x"030B", x"046C", x"05EB", x"074B", x"08AC", x"0A0C", x"0B8B", x"0CEB", x"0E4B", x"0FAB", x"110B", x"126B", x"13CB", x"152B",
        x"168B", x"17EB", x"192C", x"1A8B", x"1BEB", x"1D4A", x"1E8B", x"1FEB", x"212B", x"228B", x"23CB", x"252B", x"266B", x"27CA", x"290B", x"2A4B",
        x"2BAA", x"2CEA", x"2E2B", x"2F6B", x"30AB", x"31EB", x"334A", x"348A", x"35CA", x"370A", x"382B", x"396B", x"3AAA", x"3BEA", x"3D2A", x"3E6A",
        x"3F8B", x"40CA", x"420A", x"432A", x"446A", x"45A9", x"46CA", x"4809", x"492A", x"4A69", x"4B8A", x"4CAA", x"4DE9", x"4F0A", x"502A", x"5169",
        x"5289", x"53AA", x"54CA", x"5608", x"5729", x"5849", x"5969", x"5A89", x"5BA9", x"5CC9", x"5DE9", x"5F09", x"6029", x"6148", x"624A", x"6369",
        x"6489", x"65A9", x"66C8", x"67C9", x"68E9", x"6A08", x"6B09", x"6C29", x"6D48", x"6E49", x"6F68", x"7069", x"7188", x"7289", x"73A8", x"74A9",
        x"75C8", x"76C8", x"77C9", x"78E8", x"79E8", x"7AE9", x"7BE9", x"7D08", x"7E08", x"7F08", x"8009", x"8109", x"8209", x"8328", x"8428", x"8528",
        x"8628", x"8728", x"8828", x"8928", x"8A28", x"8B28", x"8C27", x"8D08", x"8E08", x"8F08", x"9008", x"9108", x"9207", x"92E8", x"93E8", x"94E8",
        x"95C8", x"96C8", x"97C8", x"98A8", x"99A8", x"9AA7", x"9B88", x"9C88", x"9D68", x"9E68", x"9F48", x"A048", x"A128", x"A227", x"A308", x"A407",
        x"A4E8", x"A5C8", x"A6C7", x"A7A8", x"A888", x"A987", x"AA68", x"AB48", x"AC47", x"AD27", x"AE07", x"AEE8", x"AFC8", x"B0C7", x"B1A7", x"B287",
        x"B367", x"B447", x"B527", x"B608", x"B6E8", x"B7C8", x"B8A8", x"B988", x"BA68", x"BB47", x"BC27", x"BD07", x"BDE7", x"BEC7", x"BFA7", x"C087",
        x"C166", x"C227", x"C307", x"C3E7", x"C4C7", x"C5A6", x"C667", x"C747", x"C827", x"C906", x"C9C7", x"CAA7", x"CB86", x"CC47", x"CD27", x"CDE7",
        x"CEC7", x"CFA6", x"D067", x"D146", x"D207", x"D2E6", x"D3A7", x"D486", x"D547", x"D626", x"D6E7", x"D7C6", x"D887", x"D966", x"DA26", x"DAE7",
        x"DBC6", x"DC87", x"DD47", x"DE26", x"DEE7", x"DFA7", x"E086", x"E146", x"E207", x"E2C7", x"E3A6", x"E466", x"E527", x"E5E7", x"E6C6", x"E786",
        x"E846", x"E906", x"E9C6", x"EA87", x"EB47", x"EC25", x"ECE6", x"EDA6", x"EE66", x"EF26", x"EFE6", x"F0A6", x"F166", x"F226", x"F2E6", x"F3A6",
        x"F466", x"F526", x"F5E6", x"F6A5", x"F747", x"F807", x"F8C6", x"F986", x"FA46", x"FB06", x"FBC6", x"FC85", x"FD26", x"FDE6", x"FEA6", x"FF66");
    -- the angle for a difference of logarithms (1/16 octave): value 11 (1/8192 turn), slope 5
    signal r_atn : t_r16 := (
        x"7FFD", x"7C7D", x"78DC", x"755C", x"71DB", x"6E7C", x"6AFB", x"679B", x"643A", x"60FA", x"5DBA", x"5A79", x"5758", x"5458", x"5158", x"4E57",
        x"4B76", x"48B6", x"4616", x"4354", x"40D4", x"3E53", x"3BF3", x"3992", x"3752", x"3532", x"3310", x"3110", x"2F0F", x"2D2F", x"2B4E", x"298E",
        x"27EE", x"264D", x"24AC", x"232C", x"21AB", x"204B", x"1F0B", x"1DAA", x"1C69", x"1B49", x"1A29", x"1908", x"1808", x"1708", x"1607", x"1528",
        x"1426", x"1367", x"1286", x"11C6", x"1106", x"1045", x"0FA6", x"0F06", x"0E44", x"0DC6", x"0D25", x"0C84", x"0C04", x"0B84", x"0B04", x"0AA4",
        x"0A24", x"09C4", x"0943", x"08E3", x"0883", x"0823", x"07C2", x"0783", x"0722", x"06E3", x"0682", x"0642", x"0602", x"05C2", x"0582", x"0542",
        x"0502", x"04E2", x"04A2", x"0460", x"0442", x"0400", x"03E2", x"03C2", x"0380", x"0360", x"0340", x"0322", x"0302", x"02E2", x"02C0", x"02A0",
        x"0280", x"0260", x"0240", x"0242", x"0220", x"0200", x"0202", x"01E0", x"01C0", x"01C2", x"01A0", x"01A2", x"0180", x"0160", x"0160", x"0162",
        x"0140", x"0142", x"0120", x"0120", x"0100", x"0100", x"0100", x"00E0", x"00E0", x"00E0", x"00E2", x"00C0", x"00C0", x"00C0", x"00A0", x"00A0",
        x"00A0", x"00A0", x"00A0", x"0080", x"0080", x"0080", x"0080", x"0080", x"0082", x"0060", x"0060", x"0060", x"0060", x"0060", x"0060", x"0060",
        x"0062", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0040", x"0020", x"0020", x"0020", x"0020",
        x"0020", x"0020", x"0020", x"0020", x"0020", x"0020", x"0020", x"0020", x"0020", x"0020", x"0020", x"0020", x"0020", x"0020", x"0020", x"0020",
        x"0020", x"0020", x"0020", x"0020", x"0020", x"0022", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000");
    -- glass {palette 3, glow, tone, family 2, Cb or Cr}: light 8 (1/32 octave down), sign, colour 7 (1/16 octave down)
    signal r_pal : t_r16 := (
        x"6B12", x"6BB3", x"48AC", x"480E", x"158D", x"1523", x"158D", x"1523", x"2817", x"289B", x"3BA6", x"3B0B", x"0CB3", x"0C4A", x"0CB3", x"0C4A",
        x"7E16", x"7EBC", x"51AC", x"5111", x"1C90", x"1C23", x"1C90", x"1C23", x"3417", x"349D", x"45A7", x"450D", x"12B1", x"1248", x"12B1", x"1248",
        x"871E", x"87C1", x"2B23", x"2B92", x"168F", x"1623", x"168F", x"1623", x"4612", x"46A1", x"123B", x"12A0", x"0CB0", x"0C46", x"0CB0", x"0C46",
        x"A227", x"A2CD", x"3625", x"3697", x"1D91", x"1D23", x"1D91", x"1D23", x"5713", x"57A8", x"1939", x"199E", x"12AE", x"1243", x"12AE", x"1243",
        x"4332", x"4311", x"3623", x"3697", x"671C", x"673E", x"671C", x"673E", x"1936", x"191D", x"1436", x"1499", x"1093", x"102F", x"1093", x"102F",
        x"4D43", x"4D14", x"4426", x"449E", x"7F22", x"7F54", x"7F22", x"7F54", x"2235", x"221C", x"1B35", x"1B98", x"1793", x"172D", x"1793", x"172D",
        x"163A", x"169C", x"1456", x"1426", x"0CB4", x"0C49", x"0CB4", x"0C49", x"2927", x"299A", x"1727", x"173C", x"10A2", x"1030", x"10A2", x"1030",
        x"1E39", x"1E9B", x"1C55", x"1C24", x"11B2", x"1147", x"11B2", x"1147", x"3627", x"369C", x"2025", x"203B", x"17A1", x"172E", x"17A1", x"172E",
        x"49A7", x"490D", x"2393", x"2315", x"5E37", x"5E20", x"5E37", x"5E20", x"32B4", x"320D", x"1290", x"122A", x"97FF", x"973B", x"97FF", x"973B",
        x"52AA", x"5211", x"2E98", x"2E14", x"7247", x"7229", x"7247", x"7229", x"3DB0", x"3D0E", x"1991", x"1929", x"C0FF", x"C04C", x"C0FF", x"C04C",
        x"0B5A", x"0BD1", x"3215", x"329D", x"2A18", x"2A48", x"2A18", x"2A48", x"132E", x"13A3", x"761D", x"76BB", x"0C50", x"0CBC", x"0C50", x"0CBC",
        x"1058", x"10CF", x"4115", x"41A1", x"3817", x"384C", x"3817", x"384C", x"1A2C", x"1AA1", x"9223", x"92C6", x"124D", x"12BA", x"124D", x"12BA",
        x"0B5A", x"0BD1", x"3215", x"329D", x"2A18", x"2A48", x"2A18", x"2A48", x"132E", x"13A3", x"761D", x"76BB", x"0C50", x"0CBC", x"0C50", x"0CBC",
        x"1058", x"10CF", x"4115", x"41A1", x"3817", x"384C", x"3817", x"384C", x"1A2C", x"1AA1", x"9223", x"92C6", x"124D", x"12BA", x"124D", x"12BA",
        x"0B5A", x"0BD1", x"3215", x"329D", x"2A18", x"2A48", x"2A18", x"2A48", x"132E", x"13A3", x"761D", x"76BB", x"0C50", x"0CBC", x"0C50", x"0CBC",
        x"1058", x"10CF", x"4115", x"41A1", x"3817", x"384C", x"3817", x"384C", x"1A2C", x"1AA1", x"9223", x"92C6", x"124D", x"12BA", x"124D", x"12BA");
    -- {glow, place on the rod 7}: light 10 (1/64 octave), highlight 6
    signal r_shd : t_r16 := (
        x"F940", x"F980", x"F9C0", x"FA00", x"FA00", x"FA40", x"FA80", x"FAC0", x"FAC0", x"FB00", x"FB40", x"FB80", x"FB80", x"FBC0", x"FC00", x"FC00",
        x"FC40", x"FC80", x"FC80", x"FCC0", x"FD00", x"FD00", x"FD40", x"FD40", x"FD80", x"FDC0", x"FDC0", x"FE00", x"FE00", x"FE40", x"FE40", x"FE80",
        x"FE80", x"FEC0", x"FEC0", x"FF00", x"FF00", x"FF40", x"FF40", x"FF80", x"FF80", x"FFC0", x"FFC0", x"0000", x"0000", x"0040", x"0040", x"0040",
        x"0080", x"0080", x"00C0", x"00C0", x"00C0", x"0100", x"0100", x"0100", x"0140", x"0140", x"0140", x"0180", x"0180", x"0180", x"01C0", x"01C0",
        x"01C0", x"01C0", x"0201", x"0201", x"0201", x"0201", x"0201", x"0241", x"0241", x"0241", x"0241", x"0241", x"0241", x"0242", x"0242", x"0242",
        x"0242", x"0242", x"0242", x"0242", x"0243", x"0243", x"0243", x"0243", x"0243", x"0204", x"0204", x"0204", x"0204", x"0205", x"01C5", x"01C5",
        x"01C5", x"01C6", x"0186", x"0186", x"0186", x"0187", x"0147", x"0147", x"0147", x"0108", x"0108", x"0108", x"00C8", x"00C9", x"00C9", x"0089",
        x"0089", x"008A", x"008A", x"004A", x"004A", x"004A", x"004A", x"004B", x"000B", x"000B", x"000B", x"000B", x"000B", x"000B", x"000B", x"000B",
        x"D740", x"D780", x"D780", x"D7C0", x"D800", x"D880", x"D900", x"D980", x"DA00", x"DAC0", x"DB80", x"DC40", x"DD00", x"DDC0", x"DEC0", x"DF80",
        x"E080", x"E140", x"E240", x"E340", x"E400", x"E500", x"E5C0", x"E6C0", x"E780", x"E880", x"E940", x"EA00", x"EB00", x"EBC0", x"EC80", x"ED40",
        x"EE00", x"EEC0", x"EF80", x"F040", x"F100", x"F180", x"F240", x"F300", x"F380", x"F440", x"F4C0", x"F580", x"F600", x"F680", x"F740", x"F7C0",
        x"F840", x"F8C0", x"F940", x"F9C0", x"FA40", x"FAC0", x"FB40", x"FBC0", x"FC00", x"FC80", x"FD00", x"FD40", x"FDC0", x"FE40", x"FE80", x"FF00",
        x"FF40", x"FF80", x"0001", x"0041", x"0081", x"00C1", x"0141", x"0181", x"01C1", x"0201", x"0202", x"0242", x"0282", x"02C2", x"02C3", x"0303",
        x"0343", x"0344", x"0344", x"0385", x"0385", x"0386", x"0386", x"0387", x"0387", x"0348", x"0349", x"0349", x"030A", x"030B", x"02CB", x"028C",
        x"028D", x"024E", x"020F", x"01D0", x"0190", x"0151", x"00D2", x"0093", x"0054", x"0015", x"FF95", x"FF56", x"FF17", x"FE98", x"FE58", x"FE19",
        x"FD9A", x"FD5A", x"FD1B", x"FCDC", x"FC9C", x"FC5D", x"FC1D", x"FBDD", x"FB9E", x"FB5E", x"FB1E", x"FB1F", x"FB1F", x"FADF", x"FADF", x"FADF");
    -- 2 ** -x, x in 1/32 octave: twice the light 11, what half a step takes off 5
    signal r_exy : t_r16 := (
        x"FFF6", x"FA76", x"F515", x"EFD5", x"EAB4", x"E5B4", x"E0B3", x"DBF3", x"D732", x"D292", x"CE12", x"C9B2", x"C551", x"C110", x"BCF0", x"B8F0",
        x"B4EF", x"B10F", x"AD4F", x"A98E", x"A5EE", x"A26E", x"9EEE", x"9B8E", x"982D", x"94ED", x"91AC", x"8E8C", x"8B8C", x"888C", x"85AC", x"82CB",
        x"7FEB", x"7D2A", x"7A8B", x"77EA", x"754A", x"72CA", x"706A", x"6DE9", x"6BAA", x"6949", x"6709", x"64C8", x"62A8", x"6088", x"5E88", x"5C67",
        x"5A88", x"5887", x"56A7", x"54C7", x"5308", x"5127", x"4F66", x"4DC7", x"4C27", x"4A66", x"48E7", x"4746", x"45C6", x"4446", x"42C5", x"4166",
        x"4006", x"3EA6", x"3D45", x"3C06", x"3AA5", x"3965", x"3825", x"3705", x"35C4", x"34A4", x"3384", x"3264", x"3165", x"3044", x"2F44", x"2E44",
        x"2D44", x"2C44", x"2B43", x"2A64", x"2984", x"28A4", x"27C4", x"26E3", x"2603", x"2543", x"2463", x"23A3", x"22E3", x"2223", x"2163", x"20A2",
        x"2003", x"1F42", x"1EA3", x"1E03", x"1D63", x"1CC3", x"1C23", x"1B83", x"1AE2", x"1A63", x"19C2", x"1943", x"18A2", x"1822", x"17A2", x"1722",
        x"16A2", x"1622", x"15A2", x"1542", x"14C2", x"1441", x"13E2", x"1361", x"1302", x"12A2", x"1242", x"11E2", x"1182", x"1122", x"10C2", x"1062",
        x"1001", x"0FA1", x"0F62", x"0F01", x"0EA1", x"0E61", x"0E01", x"0DC1", x"0D82", x"0D21", x"0CE1", x"0CA1", x"0C61", x"0C22", x"0BC1", x"0B81",
        x"0B41", x"0B21", x"0AE1", x"0AA1", x"0A61", x"0A21", x"09E0", x"09C1", x"0981", x"0940", x"0921", x"08E0", x"08C1", x"0880", x"0861", x"0820",
        x"0801", x"07E1", x"07A0", x"0781", x"0761", x"0720", x"0700", x"06E1", x"06C1", x"06A1", x"0681", x"0640", x"0620", x"0600", x"05E0", x"05C0",
        x"05A0", x"0580", x"0560", x"0540", x"0520", x"0521", x"0501", x"04E1", x"04C0", x"04A0", x"0480", x"0481", x"0460", x"0440", x"0420", x"0421",
        x"0400", x"03E0", x"03E1", x"03C0", x"03A0", x"03A1", x"0380", x"0360", x"0360", x"0340", x"0341", x"0320", x"0321", x"0300", x"0301", x"02E0",
        x"02E1", x"02C0", x"02C1", x"02A0", x"02A0", x"0280", x"0280", x"0260", x"0260", x"0261", x"0240", x"0240", x"0220", x"0220", x"0220", x"0200",
        x"0200", x"0201", x"01E0", x"01E0", x"01E0", x"01C0", x"01C0", x"01C0", x"01A0", x"01A0", x"01A0", x"01A1", x"0180", x"0180", x"0180", x"0181",
        x"0160", x"0160", x"0160", x"0161", x"0140", x"0140", x"0140", x"0140", x"0141", x"0120", x"0120", x"0120", x"0120", x"0121", x"0100", x"0000");
    -- the same for colour
    signal r_exc : t_r16 := (
        x"01B8", x"01B8", x"01B8", x"01B8", x"01B8", x"01B8", x"01B8", x"01B8", x"01AF", x"01A5", x"019C", x"0193", x"018B", x"0182", x"017A", x"0172",
        x"016A", x"0162", x"015B", x"0153", x"014C", x"0145", x"013E", x"0137", x"0130", x"012A", x"0124", x"011D", x"0117", x"0111", x"010B", x"0106",
        x"0100", x"00FB", x"00F5", x"00F0", x"00EB", x"00E6", x"00E1", x"00DC", x"00D7", x"00D3", x"00CE", x"00CA", x"00C5", x"00C1", x"00BD", x"00B9",
        x"00B5", x"00B1", x"00AD", x"00AA", x"00A6", x"00A2", x"009F", x"009C", x"0098", x"0095", x"0092", x"008F", x"008C", x"0089", x"0086", x"0083",
        x"0080", x"007D", x"007B", x"0078", x"0075", x"0073", x"0070", x"006E", x"006C", x"0069", x"0067", x"0065", x"0063", x"0061", x"005F", x"005C",
        x"005B", x"0059", x"0057", x"0055", x"0053", x"0051", x"004F", x"004E", x"004C", x"004A", x"0049", x"0047", x"0046", x"0044", x"0043", x"0041",
        x"0040", x"003F", x"003D", x"003C", x"003B", x"0039", x"0038", x"0037", x"0036", x"0035", x"0034", x"0032", x"0031", x"0030", x"002F", x"002E",
        x"002D", x"002C", x"002B", x"002A", x"0029", x"0029", x"0028", x"0027", x"0026", x"0025", x"0024", x"0024", x"0023", x"0022", x"0021", x"0021",
        x"0020", x"001F", x"001F", x"001E", x"001D", x"001D", x"001C", x"001B", x"001B", x"001A", x"001A", x"0019", x"0019", x"0018", x"0018", x"0017",
        x"0017", x"0016", x"0016", x"0015", x"0015", x"0014", x"0014", x"0013", x"0013", x"0013", x"0012", x"0012", x"0011", x"0011", x"0011", x"0010",
        x"0010", x"0010", x"000F", x"000F", x"000F", x"000E", x"000E", x"000E", x"000D", x"000D", x"000D", x"000D", x"000C", x"000C", x"000C", x"000C",
        x"000B", x"000B", x"000B", x"000B", x"000A", x"000A", x"000A", x"000A", x"000A", x"0009", x"0009", x"0009", x"0009", x"0009", x"0008", x"0008",
        x"0008", x"0008", x"0008", x"0007", x"0007", x"0007", x"0007", x"0007", x"0007", x"0007", x"0006", x"0006", x"0006", x"0006", x"0006", x"0006",
        x"0006", x"0006", x"0005", x"0005", x"0005", x"0005", x"0005", x"0005", x"0005", x"0005", x"0005", x"0004", x"0004", x"0004", x"0004", x"0004",
        x"0004", x"0004", x"0004", x"0004", x"0004", x"0004", x"0004", x"0003", x"0003", x"0003", x"0003", x"0003", x"0003", x"0003", x"0003", x"0003",
        x"0003", x"0003", x"0003", x"0003", x"0003", x"0003", x"0002", x"0002", x"0002", x"0002", x"0002", x"0002", x"0002", x"0002", x"0002", x"0000");
    -- the camera {Osc, light 7}: where on the rod it begins 7 (added to half the place), light 7 (1/16 octave), white 2
    signal r_cur : t_r16 := (
        x"9300", x"9700", x"9B00", x"9D00", x"A100", x"A300", x"A500", x"A704", x"A90C", x"AB10", x"AD18", x"AD20", x"AF28", x"B130", x"B338", x"B33C",
        x"B544", x"B74C", x"B954", x"B958", x"BB60", x"BB64", x"BD6C", x"BF70", x"BF78", x"C17C", x"C184", x"C388", x"C58C", x"C590", x"C798", x"C79C",
        x"C9A0", x"C9A4", x"CBA8", x"CBAC", x"CDB0", x"CDB4", x"CFB8", x"CFBC", x"D1C0", x"D1C4", x"D3C4", x"D3C8", x"D5CC", x"D5D0", x"D7D0", x"D7D4",
        x"D9D8", x"D9DC", x"DBDC", x"DBE0", x"DDE0", x"DDE4", x"DDE8", x"DFE8", x"DFEC", x"E1EC", x"E1F0", x"E3F0", x"E3F4", x"E5F4", x"E5F8", x"E5F8",
        x"E7F8", x"E7FC", x"E9FC", x"E800", x"EA00", x"EA00", x"EA00", x"EC00", x"EC00", x"EE04", x"EE04", x"F005", x"F005", x"F001", x"F201", x"F201",
        x"F401", x"F401", x"F601", x"F601", x"F7FE", x"F9FE", x"F9FE", x"FBFE", x"FBFA", x"FDFA", x"FDFA", x"FDFA", x"FFF6", x"FFF7", x"01F7", x"01F7",
        x"03F7", x"03F7", x"03F3", x"05F3", x"07F3", x"07F3", x"09F3", x"09F3", x"0BF3", x"0BF7", x"0DF7", x"11F7", x"11F7", x"11F7", x"11F7", x"11F7",
        x"11F7", x"11F7", x"11F7", x"11F7", x"11F7", x"11F7", x"11F7", x"11F7", x"11F7", x"11F7", x"11F7", x"11F7", x"11F7", x"11F7", x"11F7", x"11F7",
        x"1000", x"1000", x"1000", x"1000", x"1000", x"1000", x"1000", x"1000", x"1000", x"1000", x"1000", x"1000", x"1000", x"1000", x"1000", x"1000",
        x"1000", x"1000", x"1000", x"1000", x"1000", x"1000", x"1000", x"1000", x"1000", x"1000", x"1000", x"1000", x"1000", x"1000", x"1000", x"1004",
        x"1004", x"1004", x"1004", x"1004", x"1004", x"1004", x"1004", x"1004", x"1004", x"1004", x"1004", x"1004", x"1004", x"1004", x"1004", x"1008",
        x"1008", x"1008", x"1008", x"1008", x"1008", x"1008", x"1008", x"1008", x"1008", x"1008", x"1008", x"1008", x"1008", x"1008", x"1008", x"100C",
        x"100C", x"100C", x"100C", x"100C", x"100C", x"100C", x"100C", x"100C", x"100C", x"100C", x"100C", x"100C", x"100C", x"100C", x"100C", x"100C",
        x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010",
        x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010",
        x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010", x"1010");
    -- what the leading takes {0 leading, 1 glow, 2 wide rings only, 3 nothing; 0 = its middle .. 15; how thin the ring is 2}
    signal r_led : t_r16 := (
        x"0015", x"0033", x"0066", x"01FF", x"0038", x"0071", x"00AA", x"00E3", x"002B", x"0057", x"0082", x"00AE", x"0023", x"0047", x"006B", x"008F",
        x"001E", x"003C", x"005A", x"0078", x"0019", x"0033", x"004C", x"0066", x"0015", x"002B", x"0040", x"0056", x"0012", x"0024", x"0036", x"0049",
        x"000F", x"001F", x"002E", x"003E", x"000C", x"0019", x"0026", x"0033", x"000A", x"0015", x"001F", x"002A", x"0008", x"0010", x"0018", x"0021",
        x"0006", x"000C", x"0012", x"0019", x"0004", x"0008", x"000C", x"0011", x"0002", x"0005", x"0007", x"000A", x"0000", x"0000", x"0000", x"0000",
        x"0005", x"000A", x"000F", x"0014", x"0004", x"0009", x"000E", x"0013", x"0004", x"0009", x"000D", x"0012", x"0004", x"0008", x"000C", x"0010",
        x"0003", x"0007", x"000B", x"000F", x"0003", x"0007", x"000A", x"000E", x"0003", x"0006", x"0009", x"000D", x"0003", x"0006", x"0009", x"000C",
        x"0002", x"0005", x"0007", x"000A", x"0002", x"0004", x"0006", x"0009", x"0002", x"0004", x"0006", x"0008", x"0001", x"0003", x"0004", x"0006",
        x"0001", x"0002", x"0003", x"0005", x"0001", x"0002", x"0003", x"0004", x"0000", x"0001", x"0001", x"0002", x"0000", x"0000", x"0000", x"0001",
        x"0005", x"000A", x"000F", x"0014", x"0004", x"0008", x"000C", x"0010", x"0003", x"0006", x"0009", x"000C", x"0002", x"0004", x"0006", x"0009",
        x"0001", x"0003", x"0005", x"0007", x"0001", x"0002", x"0003", x"0005", x"0001", x"0002", x"0003", x"0004", x"0000", x"0001", x"0002", x"0003",
        x"0000", x"0001", x"0001", x"0002", x"0000", x"0001", x"0001", x"0002", x"0000", x"0000", x"0000", x"0001", x"0000", x"0000", x"0000", x"0001",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000");
    signal s_lvq, s_smq, s_pmq : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_lv  : signal is true;
    attribute no_rw_check of r_sm  : signal is true;
    attribute no_rw_check of r_pm  : signal is true;

    -- timing class
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_cls  : std_logic_vector(2 downto 0) := "000";
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
    signal s_vstep : unsigned(2 downto 0) := "010";                  -- units a pixel, in halves
    signal k_dl   : unsigned(5 downto 0) := to_unsigned(8, 6);       -- 8 x lines of the 1080 in a line
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);  -- width - 1

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_go   : std_logic;
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    -- input
    signal s1_y, s2_y, s3_y, s4_y, s5_y : unsigned(9 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s_av5  : std_logic := '0';
    signal s_le   : std_logic := '0';
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '0');        -- the pixel at t5
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11

    -- Osc
    signal o_ph   : unsigned(1 downto 0) := "00";
    signal o_ky   : unsigned(13 downto 0) := (others => '0');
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

    -- the smooth camera
    signal m_yn   : unsigned(9 downto 0) := (others => '0');         -- light, 0 = black, upside down
    signal m_d    : signed(16 downto 0) := (others => '0');
    signal m_h    : unsigned(15 downto 0) := (others => '0');        -- the mean along the line, 64 a step of light
    signal m_v    : std_logic_vector(10 downto 6) := (others => '0');
    signal m_c, m_c1, m_c2 : unsigned(2 downto 0) := "000";
    signal m_x    : unsigned(7 downto 0) := (others => '0');
    signal m_ra   : unsigned(7 downto 0) := (others => '0');
    signal m_q, m_an, m_a1 : unsigned(15 downto 0) := (others => '0');
    signal m_sn   : signed(16 downto 0) := (others => '0');
    signal m_in   : unsigned(18 downto 0) := (others => '0');        -- the line above here, 8 x, upside down
    signal m_e    : signed(16 downto 0) := (others => '0');
    signal m_b    : unsigned(15 downto 0) := (others => '0');
    signal m_o    : unsigned(15 downto 0) := (others => '0');
    signal m_s    : unsigned(11 downto 0);
    signal m_top  : std_logic := '1';                                -- the first line has nothing above it
    signal m_we   : std_logic := '0';
    signal m_wa   : unsigned(7 downto 0) := (others => '0');

    -- syncs and avid on their way out
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_E) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto C_E - 10) := (others => '1');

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
    signal c_ng, c_gr : std_logic;
    signal c_hold : std_logic := '0';                                -- the engine wants the processor's memory: '1' until l_rd is seen ..
    signal l_rd   : std_logic;                                       -- .. '1' in every clock whose address l_adr is taken; the word is in s_pmq a clock later
    signal l_adr  : unsigned(C_PMA - 1 downto 0) := (others => '1');
    signal w_x, w_fc : std_logic;
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- light, 0 .. 1023
    signal s_ec   : signed(9 downto 0) := (others => '0');           -- colour: Cb of even pixels, Cr of odd ones
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_oc0, s_oc1, s_oc2, s_oc3, s_oc4, s_ocf : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;

    -- the list of numbers from the processor
    constant C_LST : unsigned(9 downto 0) := to_unsigned(896, 10);       -- where it lies in the processor's memory (a multiple of 64)
    signal l_n, l_i : unsigned(5 downto 0) := (others => '0');
    signal l_we   : std_logic := '0';
    signal n_turn : unsigned(12 downto 0) := (others => '0');        -- the panes' turn
    signal n_push : unsigned(7 downto 0) := (others => '0');         -- how far the camera pushes the rings
    signal n_wgt  : unsigned(5 downto 0) := (others => '0');         -- how much it weighs in the light, 32 = all
    signal n_sym  : unsigned(2 downto 0) := "001";                   -- Symmetry 0 .. 4: 4, 6, 8, 10, 12
    signal n_pnt  : unsigned(1 downto 0) := "00";                    -- Painting: rose window, rings, harlequin, beads
    signal n_set  : unsigned(2 downto 0) := "000";                   -- Palette
    signal n_sft  : unsigned(1 downto 0) := "00";                    -- how often the sums are doubled
    signal n_mir  : std_logic := '0';                                -- Mirror, as the list was made with
    signal n_il   : std_logic := '0';                                -- an interlaced raster
    signal n_dbl  : std_logic := '0';                                -- Q is kept doubled (its steps still fit)
    signal n_cm, n_rm : unsigned(7 downto 0) := (others => '0');     -- the node before the middle, across and down
    signal n_cl   : signed(9 downto 0) := (others => '0');           -- what makes a width in pixels of the steepness
    signal n_cn   : signed(9 downto 0) := (others => '0');           -- the same for the panes
    signal n_ly   : unsigned(7 downto 0) := (others => '0');         -- a cell's width for four lines' height, 1/64 octave
    signal n_xm   : unsigned(10 downto 0) := (others => '0');        -- the middle of the line, as s_x counts when it is asked

    -- the nodes
    signal g_t    : unsigned(4 downto 0) := (others => '0');
    signal g_k    : unsigned(7 downto 0) := (others => '0');         -- node (0: before the row)
    signal g_r    : unsigned(8 downto 0) := (others => '0');         -- row; up to 273
    signal g_ini  : unsigned(2 downto 0) := (others => '0');
    signal g_act, g_req, g_rdy, g_ng, g_zr : std_logic := '0';
    signal g_row  : std_logic;
    signal r_nw   : t_r16 := (others => (others => '0'));            -- the waves: where they are, where the row starts, steps across, steps down
    signal s_nwq  : std_logic_vector(15 downto 0) := (others => '0');
    signal w_ra, w_wa : unsigned(5 downto 0);
    signal w_wd   : std_logic_vector(15 downto 0);
    signal w_we   : std_logic;
    signal w_j    : unsigned(3 downto 0) := (others => '0');
    signal w_p, w_s : unsigned(15 downto 0) := (others => '0');
    signal w_o    : unsigned(15 downto 0);
    signal w_c    : std_logic := '0';
    signal s_cosq : std_logic_vector(15 downto 0) := (others => '0');
    signal c1_v   : unsigned(12 downto 0) := (others => '0');
    signal c1_s   : unsigned(4 downto 0) := (others => '0');
    signal c1_f   : unsigned(4 downto 0) := (others => '0');
    signal c1_n, c1_u, c3_n : std_logic := '0';
    signal c2_pn  : unsigned(9 downto 0) := (others => '0');
    signal c3_v   : unsigned(14 downto 0) := (others => '0');
    signal c4_a   : unsigned(18 downto 0) := (others => '0');
    signal w_h    : std_logic_vector(16 downto 0) := (others => '0'); -- a family's sum

    -- the multiplier
    signal r_nm   : t_r16 := (others => (others => '0'));            -- 0 .. 2 factors, 16 .. 19 the last w0, 20 .. 23 the last w1, 24 .. 26 the last results
    signal s_nmq  : std_logic_vector(15 downto 0) := (others => '0');
    signal u_ra, u_wa : unsigned(4 downto 0);
    signal u_wd   : std_logic_vector(15 downto 0);
    signal u_we, u_fl : std_logic;
    signal u_k    : unsigned(7 downto 0) := (others => '0');
    signal u_s    : unsigned(1 downto 0) := "00";
    signal u_a    : signed(16 downto 0) := (others => '0');
    signal u_l1, u_l0 : std_logic := '0';                            -- one more bit of w1 and w0, for their squares
    signal u_b    : unsigned(15 downto 0) := (others => '0');
    signal u_p    : signed(20 downto 0) := (others => '0');
    signal u_ac, u_r : signed(20 downto 0) := (others => '0');
    signal u_wn, u_d : std_logic_vector(15 downto 0) := (others => '0');

    -- the rows
    type t_r2k is array (0 to 2047) of std_logic_vector(15 downto 0);
    signal r_rw   : t_r2k := (others => (others => '0'));            -- {Q or w, row 2, column}
    signal s_rwq  : std_logic_vector(15 downto 0) := (others => '0');
    signal b_wa, b_ra : unsigned(10 downto 0);
    signal b_we   : std_logic;

    -- along the line
    signal y_tr, y_rq, y_lo, y_top : std_logic := '0';
    signal y_ou   : std_logic;
    signal y_m    : unsigned(1 downto 0) := "00";
    signal y_r    : unsigned(7 downto 0) := (others => '0');
    signal q_v    : unsigned(10 downto 0) := to_unsigned(47, 11);
    signal q_rn, q_rs : std_logic := '0';
    signal f_0n   : unsigned(15 downto 0) := (others => '0');
    signal f_x, f_y : signed(15 downto 0) := (others => '0');
    signal f_vn, f_vq, f_va, f_vb : signed(15 downto 0) := (others => '0');
    signal f_tn   : signed(17 downto 0) := (others => '0');
    signal f_rq, f_r1, f_r0 : unsigned(2 downto 0) := "100";
    signal f_sm   : signed(16 downto 0) := (others => '0');
    signal f_un, f_dn, f_dh, f_wa, f_wb, f_wm : signed(18 downto 0) := (others => '0'); -- (f_wa, f_wb and f_wm are upside down, too)
    signal f_eq, f_e0, f_e1, f_ep : signed(16 downto 0) := (others => '0');
    signal a_s    : signed(19 downto 0) := (others => '0');          -- how steep Q is across ..
    signal a_g    : signed(21 downto 0) := (others => '0');          -- .. and down
    signal a_s0, a_s1 : signed(20 downto 0) := (others => '0');
    signal a_u0, a_u1 : signed(25 downto 0) := (others => '0');      -- (w0, w1), the place in the painted plane

    -- how fast that place moves
    signal j_a    : unsigned(17 downto 0) := (others => '0');
    signal j_w    : unsigned(9 downto 0) := (others => '0');
    signal j_e    : unsigned(2 downto 0) := (others => '0');
    signal j_q, j_pn, j_l, j_ln, j_m : unsigned(10 downto 0) := (others => '0');
    signal j_c    : unsigned(4 downto 0) := (others => '0');
    signal j_dn, j_dl : signed(11 downto 0) := (others => '0');
    signal a_j    : unsigned(14 downto 0) := (others => '0');

    -- uphill
    signal d1_a   : unsigned(18 downto 0) := (others => '0');
    signal d1_n, d2_n, d3_n, d4_n, d5_n, d6_n, d7_n, d8_nx, d8_ny : std_logic := '0';
    signal d2_w   : unsigned(15 downto 0) := (others => '0');
    signal d2_e   : unsigned(2 downto 0) := (others => '0');
    signal d2_m   : unsigned(11 downto 0);
    signal d2_p   : unsigned(1 downto 0);
    signal d3_f, d4_f, d4_s : unsigned(3 downto 0) := (others => '0');
    signal d3_e, d4_e, d5_e : unsigned(4 downto 0) := (others => '0');
    signal s_lgq, s_atq : std_logic_vector(15 downto 0) := (others => '0');
    signal d4_v, d5_v : unsigned(10 downto 0) := (others => '0');
    signal d5_p   : unsigned(7 downto 0) := (others => '0');
    signal d6_l, d7_ln : unsigned(15 downto 0) := (others => '0');
    signal d8_dn  : signed(16 downto 0) := (others => '0');
    signal d8_x, d8_y, d9_m : unsigned(8 downto 0) := (others => '0');
    signal d8_ad  : unsigned(15 downto 0);
    signal d8_ai  : unsigned(7 downto 0);
    signal d8_fx, d8_fy : std_logic;
    signal d9_f, d9_k, d10_f : unsigned(3 downto 0) := (others => '0');
    signal d9_b, d10_b, d12_b : unsigned(1 downto 0) := "00";
    signal d9_g, d10_g, d12_g : std_logic := '0';
    signal d10_v, d11_v, d12_t : unsigned(10 downto 0) := (others => '0');
    signal d10_s  : unsigned(4 downto 0) := (others => '0');
    signal d11_pn : unsigned(8 downto 0) := (others => '0');
    signal d10_l, d11_l, d13_ln : unsigned(8 downto 0) := (others => '0'); -- log2 of the steepness, 1/16
    signal d13_h, d15_hn, d16_h : unsigned(12 downto 0) := (others => '0');       -- the direction, 8192 once round
    signal d16_d  : signed(12 downto 0) := (others => '0');
    signal y_lf   : std_logic := '0';                                -- left of the middle

    -- how fast uphill turns
    signal r_tl   : t_r16 := (others => (others => '0'));            -- the line above: direction 10, turn 6
    signal s_tlq  : std_logic_vector(15 downto 0) := (others => '0');
    signal t_ra   : unsigned(7 downto 0) := (others => '1');
    signal t_wa   : unsigned(7 downto 0);
    signal t_we   : std_logic;
    signal t_h8, t_d : unsigned(11 downto 0) := (others => '0');
    signal t_ab, t_lo : unsigned(9 downto 0) := (others => '0');
    signal t_dy   : unsigned(8 downto 0) := (others => '0');
    signal t_g    : unsigned(6 downto 0) := (others => '0');
    signal t_s    : unsigned(12 downto 0) := (others => '0');
    signal t_e, t_n, t_nn, t_nb : unsigned(5 downto 0) := (others => '0');
    signal t_dn   : signed(6 downto 0) := (others => '0');
    signal t_u    : unsigned(8 downto 0) := (others => '0');

    -- rings
    signal e8_a, e8_bn, e9_xn, e9_n, e10_x, e11_r, e12_r : unsigned(15 downto 0) := (others => '0');
    signal e10_t  : signed(15 downto 0) := (others => '0');
    signal e12_w  : unsigned(9 downto 0) := (others => '0');
    signal e13_l : unsigned(7 downto 0) := (others => '0');
    signal e13_r  : unsigned(16 downto 0) := (others => '0');
    signal e14_i, e15_i, e16_i, e15_h : unsigned(3 downto 0) := (others => '0');
    signal e14_f, e15_f, e16_f, e17_f, e18_f : unsigned(9 downto 0) := (others => '0');
    signal e16_h, e16_3, e17_3, e18_3 : unsigned(1 downto 0) := "00";
    signal e15_z, e15_n, e16_n, e16_1, e17_1, e18_1 : std_logic := '0';
    signal k_sn, k0_w : unsigned(9 downto 0) := (others => '0');
    signal k1_a, k1_b : unsigned(13 downto 0) := (others => '0');
    signal k2_p   : unsigned(12 downto 0) := (others => '0');

    -- widths
    type t_a6  is array (natural range <>) of signed(5 downto 0);
    type t_a3  is array (natural range <>) of std_logic_vector(2 downto 0);
    type t_a2  is array (natural range <>) of std_logic_vector(1 downto 0);
    signal x13_j  : unsigned(8 downto 0);
    signal x14_qn, x15_dn, x15_j, x16_s : signed(10 downto 0) := (others => '0');
    signal x16_p  : unsigned(8 downto 0) := (others => '0');
    signal x16_r, x17_r, x18_r, x19_r, x20_r, x21_rn : signed(5 downto 0) := (others => '0');
    signal x14_n, x15_n, x17_n, x19_n, x20_n, x17_l : signed(9 downto 0) := (others => '0');
    signal x26_ln : signed(9 downto 0);
    signal x17_sk, x26_k : std_logic;
    signal x18_sk : std_logic := '0';
    signal r_dl   : t_r16 := (others => (others => '0'));            -- a delay of 9
    signal s_dlq  : std_logic_vector(15 downto 0) := (others => '0');
    signal x17_t  : std_logic_vector(2 downto 0) := "000";
    signal x_t    : t_a3(27 to 29) := (others => "000");
    signal x17_w, x17_p : std_logic := '0';
    signal x17_e  : unsigned(3 downto 0) := "0000";                  -- how big the eye in a bead is

    -- the painting
    signal s17_0, s17_1, s17_2, s17_3, s17_5, s17_h : std_logic := '0';
    signal s17_k, s17_a, s18_a, s18_k, s19_k : unsigned(1 downto 0) := "00";
    signal s18_0, s18_1, s18_2, s18_3, s18_5, s18_o : std_logic := '0';
    signal s19_1, s19_3, s19_o, s19_p, s20_1, s20_3, s20_p, s21_1, s21_p, s22_1, s23_1 : std_logic := '0';
    signal p17_t  : unsigned(15 downto 0) := (others => '0');
    signal p18_s  : unsigned(9 downto 0) := (others => '0');
    signal p18_n  : unsigned(4 downto 0) := (others => '0');
    signal p18_5  : unsigned(10 downto 0) := (others => '0');
    signal p19_x, p20_xn, p20_m, p21_b, p22_b, p22_u, p23_xn, p19_l, p25_l : unsigned(9 downto 0) := (others => '0');
    signal p19_e, p20_e, p21_e, p22_e, p23_e, p24_d, p19_3, p20_3n, p19_q : unsigned(8 downto 0) := (others => '0');
    signal p19_hn, p20_f, p21_f, p22_f, p23_f, p24_a : unsigned(6 downto 0) := (others => '0');
    signal p19_k, p20_k, p21_k, p22_k, p19_i, p19_t, p19_t9, p22_i, p22_t : std_logic := '0';
    signal p22_cn : unsigned(8 downto 0) := (others => '0');         -- the edge in a bead that is nearest
    signal p20_l, p26_l : unsigned(7 downto 0) := (others => '0');
    signal p21_l, p22_l, p27_l, p28_l : signed(5 downto 0) := (others => '0');
    signal p_ld   : t_a6(23 to 26) := (others => (others => '0'));
    signal p27_mn : signed(5 downto 0) := (others => '0');
    signal p25_a  : unsigned(5 downto 0) := (others => '0');
    signal c19_i, c20_i, c21_i, c22_i, c23_f : unsigned(1 downto 0) := "00";
    signal c19_t, c20_t, c21_t, c22_t, c23_t : std_logic := '0';
    signal c_ft   : t_a3(24 to 29) := (others => "000");
    signal p_kk   : t_a2(23 to 27) := (others => "00");
    signal p29_l  : unsigned(3 downto 0) := (others => '0');
    signal p29_t, p29_m : unsigned(1 downto 0) := "00";

    -- the camera in the light
    signal m21_d  : signed(10 downto 0) := (others => '0');
    signal m21_l  : unsigned(9 downto 0) := (others => '0');
    signal m22_c  : unsigned(6 downto 0) := (others => '0');
    signal m24_t, m24_l, m25_l : signed(6 downto 0) := (others => '0');
    signal m24_w, m25_w : unsigned(1 downto 0) := "00";
    signal m25_m  : unsigned(2 downto 0) := "000";
    signal m26_l, m28_l, m29_l : signed(9 downto 0) := (others => '0');
    signal m27_a, m27_b : signed(12 downto 0) := (others => '0');
    signal m_wh   : t_a2(26 to 30) := (others => "00");

    -- light and colour
    signal s_shq, s_ldq, s_plq, s_yq, s_cq, s_cuq : std_logic_vector(15 downto 0) := (others => '0');
    signal h26_s, h27_d, h28_b, h29_s : signed(9 downto 0) := (others => '0');
    signal h28_k  : signed(8 downto 0) := (others => '0');
    signal h30_sn : signed(10 downto 0) := (others => '0');
    signal h31_sn : signed(11 downto 0) := (others => '0');
    signal h26_h, h27_h, h28_h, h29_h, h30_h, h34_dn : unsigned(4 downto 0) := (others => '0');
    signal h31_h, h32_h, h33_h, h34_h, h35_h : unsigned(5 downto 0) := (others => '0');
    signal h31_y  : unsigned(7 downto 0) := (others => '0');
    signal h31_c  : unsigned(6 downto 0) := (others => '0');
    signal h31_n, h32_n, h33_n, h34_n, h33_0 : std_logic := '0';
    signal h32_y, h32_c, h34_c : unsigned(8 downto 0) := (others => '0');
    signal h34_v, h35_y : unsigned(10 downto 0) := (others => '0');
    signal h35_c  : signed(9 downto 0) := (others => '0');

    attribute no_rw_check of r_nw : signal is true;
    attribute no_rw_check of r_nm : signal is true;
    attribute no_rw_check of r_rw : signal is true;
    attribute no_rw_check of r_tl : signal is true;
    attribute no_rw_check of r_dl : signal is true;
begin
    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0 =>                                                          -- 480i
                    s_cls <= "100"; s_wm1 <= to_unsigned(719, 11);
                    k_dl  <= to_unsigned(36, 6); s_vstep <= "100";
                when 4 =>                                                          -- 480p
                    s_cls <= "011"; s_wm1 <= to_unsigned(719, 11);
                    k_dl  <= to_unsigned(18, 6); s_vstep <= "100";
                when 8 =>                                                          -- 576i
                    s_cls <= "110"; s_wm1 <= to_unsigned(719, 11);
                    k_dl  <= to_unsigned(30, 6); s_vstep <= "100";
                when 12 =>                                                         -- 576p
                    s_cls <= "101"; s_wm1 <= to_unsigned(719, 11);
                    k_dl  <= to_unsigned(15, 6); s_vstep <= "100";
                when 5 | 6 | 14 =>                                                 -- 720p
                    s_cls <= "010"; s_wm1 <= to_unsigned(1279, 11);
                    k_dl  <= to_unsigned(12, 6); s_vstep <= "011";
                when 1 | 2 | 10 =>                                                 -- 1080i
                    s_cls <= "001"; s_wm1 <= to_unsigned(1919, 11);
                    k_dl  <= to_unsigned(16, 6); s_vstep <= "010";
                when others =>                                                     -- 1080p
                    s_cls <= "000"; s_wm1 <= to_unsigned(1919, 11);
                    k_dl  <= to_unsigned(8, 6);  s_vstep <= "010";
            end case;
            case to_integer(unsigned(s_tid)) is
                when 11 | 3 | 9 | 7 | 13 | 15 => s_slow <= '1';                -- 24 .. 30 fields a second
                when others                   => s_slow <= '0';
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
            s_av5 <= g_avid;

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

            if g_avid = '1' and s_av5 = '0' then
                s_x <= (others => '0');
            else
                s_x <= s_x + 1;
            end if;
            s_wp <= s_wp + 1;
            s_le <= s_av5 and not g_avid;              -- one clock after the line's last pixel is at t5
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Osc: three travelling waves on a 4-pixel grid, one square table shared, summed and clipped into lights.
    -- The value of the group of four that began 8 pixels ago; before that the value at the line's start.
    ---------------------------------------------------------------------------
    p_osc : process(clk)
        variable v_y, v_x, v_r : unsigned(11 downto 0);
        variable v_q  : unsigned(7 downto 0);
        variable v_v  : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            -- the line's place down the picture, and from it the three phases at the line's start (1024 a period)
            if s_fld = '1' then
                o_ky <= (others => '0');
            elsif s_le = '1' then
                o_ky <= o_ky + k_dl;
            end if;
            v_y  := shift_right(o_ky, 2)(11 downto 0) + shift_right(o_ky, 4)(11 downto 0);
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
                if s_cls(2) = '1' or s_cls(1 downto 0) = "11" then           -- SD shows the 4:3 middle: 240 units on
                    o_vx <= to_unsigned(480, 13);
                end if;
            else
                o_vx <= o_vx + resize(s_vstep, 13);
            end if;
            -- the group in the pipe when the line starts is dropped
            if g_go = '1' then
                o_ok <= '0';
            elsif o_ph = 1 and g_avid = '1' and s_av5 = '1' and s_x(2) = '1' then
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
                o_acc <= to_signed(-70, 11);
            else
                o_acc <= o_acc + resize(o_s, 11);
            end if;
            -- the light's ramp, clipped at 0 and 160; the wave itself stays on it as a little shading
            if o_ph = 2 then
                if o_acc(10) = '1' then
                    o_r <= (others => '0');
                elsif o_acc(9 downto 8) /= "00" or (o_acc(7) = '1' and o_acc(6 downto 5) /= "00") then
                    o_r <= to_unsigned(160, 8);
                else
                    o_r <= unsigned(o_acc(7 downto 0));
                end if;
                o_a8 <= resize(shift_right(o_acc, 3), 8);
            end if;

            if o_ok = '1' and o_ph = 3 then
                v_v := signed(resize(o_r, 10)) + resize(o_a8, 10) + 56;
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
    -- The camera made smooth. m_h follows the line with 1/32 (1080) or 1/16 of the difference; the line above, kept at every 8th pixel and read straight
    -- between those points (m_i), follows m_h with 1/16, 1/8 or 1/4: as smooth at every size. The first line of a field takes m_h as it is.
    --   t5 s5_y   t6 m_y   t7 m_d   t8 m_h, m_i   t9 m_e, m_b   t10 m_o
    ---------------------------------------------------------------------------
    p_rsm : process(clk)
    begin
        if rising_edge(clk) then
            if m_we = '1' then
                r_sm(to_integer(m_wa)) <= std_logic_vector(m_o);
            end if;
            s_smq <= r_sm(to_integer(m_ra));
        end if;
    end process;

    p_smo : process(clk)
        variable v_y : unsigned(9 downto 0);
        variable v_s : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            -- t6: light from black
            v_y := s5_y - 64;
            if s5_y(9 downto 6) = "0000" then
                v_y := (others => '0');
            end if;
            m_yn <= not v_y;
            m_c  <= s_x(2 downto 0);
            m_x  <= s_x(10 downto 3);
            m_c1 <= m_c;
            m_c2 <= m_c1;
            m_v  <= m_v(9 downto 6) & s_av5;                                 -- m_v(k) = the pixel at tk is one
            -- t7, t8: along the line; the first pixel is its own past
            m_d <= not (signed('1' & m_yn & "100000") + signed('0' & m_h));   -- (light + 31/64: the step comes a clock late, and nothing may fall below black)
            if m_v(6) = '1' and m_v(7) = '0' then
                m_h <= (not m_yn) & "000000";
                m_d <= (others => '0');
            elsif m_v(7) = '1' then                                          -- (nothing of the blanking)
                if s_cls(2 downto 1) = "00" then
                    v_s := shift_right(m_d, 5);
                else
                    v_s := shift_right(m_d, 4);
                end if;
                m_h <= m_h + unsigned(v_s(15 downto 0));
            end if;
            -- the line above: this cell's word and the next one's, straight between them. After a line the first two are fetched for the next one
            m_q <= unsigned(s_smq);
            if s_nav = 16 then
                m_ra  <= (others => '0');
                m_top <= '0';
            elsif s_nav = 24 then
                m_ra <= to_unsigned(1, 8);
                m_a1 <= m_q;
            elsif m_v(6) = '1' then
                if m_c = 0 then
                    m_an <= not m_a1;
                    m_a1 <= m_q;
                elsif m_c = 1 then
                    m_ra <= m_x + 2;
                end if;
            end if;
            if s_fld = '1' then
                m_top <= '1';
            end if;
            m_sn <= not signed(f_adc('0' & m_a1, '1' & m_an, '1'));
            if m_c1 = 0 then
                m_in <= m_an & "111";
            else
                m_in <= f_adc(m_in, unsigned(resize(m_sn, 19)), '1');
            end if;
            -- t9, t10
            m_e <= signed(f_adc('0' & m_h, '1' & m_in(18 downto 3), '1'));
            m_b <= not m_in(18 downto 3);
            if m_top = '1' then
                m_e <= (others => '0');
                m_b <= m_h;
            end if;
            case s_cls is
                when "000"         => v_s := shift_right(m_e, 4);
                when "100" | "110" => v_s := shift_right(m_e, 2);
                when others        => v_s := shift_right(m_e, 3);
            end case;
            m_o <= m_b + unsigned(v_s(15 downto 0));
            -- a word at every 8th pixel, and one after the last
            m_we <= '0';
            if m_v(6) = '1' and m_v(7) = '0' then
                m_wa <= (others => '1');
            elsif m_c2 = 1 and (m_v(9) = '1' or m_v(10) = '1') then
                m_we <= '1';
                m_wa <= m_wa + 1;
            end if;
        end if;
    end process;
    m_s <= m_o(15 downto 4);

    ---------------------------------------------------------------------------
    -- The ring: written with light at t5 and syncs at t2; light comes out at t(C_E - 16) = z20, syncs at t(C_E - 19); those go on through r_dl
    ---------------------------------------------------------------------------
    p_rlv : process(clk)
    begin
        if rising_edge(clk) then
            r_lv(to_integer(s_wp)) <= "000" & std_logic_vector(s5_y) & s_av5 & s2_vs & s2_hs;
            s_lvq <= r_lv(to_integer(s_wp - (C_E - 22)));
        end if;
    end process;

    p_syn : process(clk)
    begin
        if rising_edge(clk) then
            p_hs(C_LAT - 1 downto C_E - 9) <= p_hs(C_LAT - 2 downto C_E - 10);
            p_vs(C_LAT - 1 downto C_E - 9) <= p_vs(C_LAT - 2 downto C_E - 10);
            p_av(C_LAT - 1 downto C_E + 1) <= p_av(C_LAT - 2 downto C_E);
            if s_nav = C_E - 5 then
                p_av(C_E) <= '0';
            elsif s_av5 = '1' and s_x = C_E - 6 then
                p_av(C_E) <= '1';
            end if;
        end if;
    end process;
    p_hs(C_E - 10) <= s_dlq(0);
    p_vs(C_E - 10) <= s_dlq(1);

    ---------------------------------------------------------------------------
    -- The list of this field's numbers, copied from the processor's memory as the field starts, and what depends on the raster
    ---------------------------------------------------------------------------
    l_adr <= C_LST(9 downto 6) & l_n;

    p_lst : process(clk)
        variable v_lv, v_lm : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            l_we <= l_rd;
            l_i  <= l_n;
            if s_fld = '1' then
                c_hold <= '1';
                l_n    <= (others => '0');
                n_mir  <= s_sw(1);                                            -- (as it was when the list was made)
            elsif l_rd = '1' then
                l_n <= l_n + 1;
                if l_n = 63 then
                    c_hold <= '0';
                end if;
            end if;
            if l_we = '1' and l_i(5 downto 4) = "00" then
                case to_integer(l_i(3 downto 0)) is
                    when 3      => n_turn <= unsigned(s_pmq(15 downto 3));
                    when 4      => n_push <= unsigned(s_pmq(7 downto 0));
                    when 5      => n_wgt  <= unsigned(s_pmq(5 downto 0));
                    when 6      => n_sym  <= unsigned(s_pmq(2 downto 0));
                    when 7      => n_pnt  <= unsigned(s_pmq(1 downto 0));
                    when 8      => n_set  <= unsigned(s_pmq(2 downto 0));
                    when 9      => n_sft  <= unsigned(s_pmq(1 downto 0));
                    when others => null;
                end case;
            end if;

            n_il <= '0';
            case s_cls is
                when "000"  => n_rm <= to_unsigned(135, 8); n_ly <= to_unsigned(128, 8);              -- 1080p
                when "001"  => n_rm <= to_unsigned(68, 8);  n_ly <= to_unsigned(64, 8);  n_il <= '1'; -- 1080i
                when "010"  => n_rm <= to_unsigned(90, 8);  n_ly <= to_unsigned(128, 8);              -- 720p
                when "011"  => n_rm <= to_unsigned(60, 8);  n_ly <= to_unsigned(117, 8);              -- 480p
                when "100"  => n_rm <= to_unsigned(30, 8);  n_ly <= to_unsigned(53, 8);  n_il <= '1'; -- 480i
                when "101"  => n_rm <= to_unsigned(72, 8);  n_ly <= to_unsigned(134, 8);              -- 576p
                when others => n_rm <= to_unsigned(36, 8);  n_ly <= to_unsigned(70, 8);  n_il <= '1'; -- 576i
            end case;
            if s_cls(2 downto 1) = "00" then
                n_cm <= to_unsigned(123, 8); n_xm <= to_unsigned(994, 11); v_lv := to_signed(0, 10);
            elsif s_cls = "010" then
                n_cm <= to_unsigned(83, 8);  n_xm <= to_unsigned(674, 11); v_lv := to_signed(9, 10);
            else
                n_cm <= to_unsigned(48, 8);  n_xm <= to_unsigned(394, 11); v_lv := to_signed(16, 10);
            end if;
            case n_sym is
                when "000" | "010" => v_lm := to_signed(144, 10);
                when "001"         => v_lm := to_signed(137, 10);
                when "011"         => v_lm := to_signed(149, 10);
                when others        => v_lm := to_signed(153, 10);
            end case;
            n_dbl <= '0';                                                     -- (4-fold at its fiercest takes all 16 bits)
            if s_cls(2 downto 1) = "00" and n_sym /= 0 then
                n_dbl <= '1';
            end if;
            n_cl <= to_signed(-101, 10) - v_lv - signed("0000" & n_sft & "0000");
            n_cn <= v_lv - v_lm;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The nodes, a row of them for every four lines. Twelve waves run along the row, each a phase and a step; a frame of 32 clocks takes all of them
    -- one node on. The frame before a row (g_k = 0) puts them at its start and takes the starts one row down.
    -- Mirror: they run backwards to the middle, stand still for one node and come back.
    ---------------------------------------------------------------------------
    p_gen : process(clk)
        variable v_a, v_b : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            g_t   <= g_t + 1;
            g_rdy <= '0';
            if y_rq = '1' then
                g_req <= '1';
            end if;
            if g_t = 31 then
                if g_act = '1' and g_k /= (n_cm(6 downto 0) & '0') then
                    g_k <= g_k + 1;
                else
                    g_k <= (others => '0');
                    if g_act = '1' then
                        g_r <= g_r + 1;
                        if g_r = 3 then
                            g_rdy <= '1';                                     -- the first four rows are there
                        end if;
                    end if;
                    g_act <= '0';
                    if g_ini /= 0 then
                        g_ini <= g_ini - 1;
                        g_act <= '1';
                    elsif g_req = '1' then
                        g_req <= '0';
                        g_act <= '1';
                    end if;
                end if;
            end if;
            if s_fld = '1' then
                g_act <= '0';
            end if;
            if l_we = '1' and l_i = 63 then                                   -- the list is in: four rows, then one for every four lines
                g_t   <= (others => '0');
                g_act <= '0';
                g_k   <= (others => '0');
                g_r   <= (others => '0');
                g_ini <= "100";
                g_req <= '0';
            end if;

            if g_row = '1' then
                v_a := g_r(7 downto 0); v_b := n_rm;
            else
                v_a := g_k; v_b := n_cm;
            end if;
            g_ng <= '0';
            g_zr <= '0';
            if n_mir = '1' and (g_row = '0' or g_r(8) = '0') then
                if v_a < v_b then g_ng <= '1'; end if;
                if v_a = v_b then g_zr <= '1'; end if;
            end if;
        end if;
    end process;
    g_row <= '1' when g_k = 0 else '0';

    p_rnw : process(clk)
    begin
        if rising_edge(clk) then
            if w_we = '1' then
                r_nw(to_integer(w_wa)) <= w_wd;
            end if;
            s_nwq <= r_nw(to_integer(w_ra));
        end if;
    end process;
    w_ra <= g_t(0) & g_row & g_t(4 downto 1);
    w_we <= l_we or g_act;
    w_wa <= l_i   when l_we = '1' else '0' & (g_t(0) and g_row) & w_j;
    w_wd <= s_pmq when l_we = '1' else std_logic_vector(w_o);
    w_o  <= f_adc(w_p, w_s, w_c);

    p_rco : process(clk)
        variable v_a : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            v_a    := w_p(13 downto 6) xor (7 downto 0 => w_p(14));
            s_cosq <= r_cos(to_integer(v_a));
        end if;
    end process;

    p_wav : process(clk)
        variable v_u : std_logic;
        variable v_x : unsigned(18 downto 0);
        variable v_z : unsigned(3 downto 0);
        variable v_t : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            -- two clocks a wave: its phase, then its step
            if g_t(0) = '1' then
                w_p <= unsigned(s_nwq);
                w_s <= (others => '0');
                w_c <= '0';
                w_j <= g_t(4 downto 1);
            elsif g_zr = '0' then
                w_s <= unsigned(s_nwq) xor (15 downto 0 => g_ng);
                w_c <= g_ng;
            end if;
            -- cosine: value and slope for 1/1024 of a turn; waves that this symmetry has not got count nothing. The table has the slope's low three
            -- bits, the other two follow from the place on the wave
            c2_pn <= not f_mulu(c1_s, c1_f);
            if g_t(0) = '1' then
                case to_integer(w_j) is
                    when 0 | 1 | 6 | 7 => v_u := '1';
                    when 2 | 8         => v_u := n_sym(2) or n_sym(1) or n_sym(0);
                    when 3 | 9         => v_u := n_sym(2) or n_sym(1);
                    when 4 | 10        => v_u := n_sym(2) or (n_sym(1) and n_sym(0));
                    when 5 | 11        => v_u := n_sym(2);
                    when others        => v_u := '0';
                end case;
                c1_u <= v_u;
                v_z := w_p(13 downto 10) xor (3 downto 0 => w_p(14));
                case to_integer(v_z) is
                    when 0 | 1 | 2 => v_t := "00";
                    when 3         => v_t := '0' & not s_cosq(2);
                    when 4 | 5     => v_t := "01";
                    when 6         => v_t := (not s_cosq(2)) & s_cosq(2);
                    when 7 to 11   => v_t := "10";
                    when 12        => v_t := '1' & not s_cosq(2);
                    when others    => v_t := "11";
                end case;
                c1_v <= unsigned(s_cosq(15 downto 3));
                c1_s <= v_t & unsigned(s_cosq(2 downto 0));
                c1_f <= w_p(5 downto 1) xor (4 downto 0 => w_p(14));
                c1_n <= w_p(15) xor w_p(14);
                c3_v <= f_adc(c1_v & "00", "1111111" & c2_pn(9 downto 2), '1');
                if c1_u = '0' then
                    c3_v <= (others => '0');
                end if;
                c3_n <= c1_n and c1_u;
            end if;
            -- six of one family, then six of the other
            if g_t(0) = '0' then
                v_x  := "0000" & c3_v;
                c4_a <= f_adc(c4_a, v_x xor (18 downto 0 => c3_n), c3_n);
            elsif g_t = 17 or g_t = 29 then
                w_h  <= std_logic_vector(c4_a(18 downto 2));
                c4_a <= to_unsigned(2, 19);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- One multiplier for the nodes, four bits a clock, four clocks a product (g_t 4 .. 2):
    --   6 B x down = w1   7 B x across   0 + A x its factor = w0   1 the last four w1 filtered   2 w1 x w1   3 + w0 x w0 = Q   4 w0 filtered
    -- Every second node gives a filtered w0 and w1, every node a Q. What goes to the rows is the difference to the one before.
    ---------------------------------------------------------------------------
    p_rnm : process(clk)
    begin
        if rising_edge(clk) then
            if u_we = '1' then
                r_nm(to_integer(u_wa)) <= u_wd;
            end if;
            s_nmq <= r_nm(to_integer(u_ra));
        end if;
    end process;

    p_vad : process(all)
        variable v_o : unsigned(1 downto 0);
    begin
        v_o := u_k(1 downto 0) - g_t(1 downto 0);
        case to_integer(g_t) is
            when 24       => u_ra <= to_unsigned(2, 5);
            when 25       => u_ra <= to_unsigned(24, 5);
            when 28       => u_ra <= to_unsigned(1, 5);
            when 0        => u_ra <= to_unsigned(0, 5);
            when 4 to 8   => u_ra <= "101" & v_o;
            when 12       => u_ra <= "100" & v_o;
            when 13       => u_ra <= to_unsigned(25, 5);
            when 16 to 19 => u_ra <= "100" & v_o;
            when 21       => u_ra <= to_unsigned(26, 5);
            when others   => u_ra <= (others => '-');
        end case;
        if l_we = '1' then
            u_wa <= '0' & l_i(3 downto 0);
            u_wd <= s_pmq;
        else
            u_wd <= not u_wn;
            case to_integer(g_t(4 downto 2)) is
                when 0      => u_wa <= "101" & u_k(1 downto 0);
                when 2      => u_wa <= "100" & u_k(1 downto 0);
                when 3      => u_wa <= to_unsigned(25, 5);
                when 5      => u_wa <= to_unsigned(26, 5);
                when others => u_wa <= to_unsigned(24, 5);
            end case;
        end if;
        u_we <= '0';
        b_we <= '0';
        if l_we = '1' then
            u_we <= not l_i(5) and not l_i(4);
        elsif g_t(1 downto 0) = 3 then
            case to_integer(g_t(4 downto 2)) is
                when 0 | 2  => u_we <= '1';
                when 5      => u_we <= '1'; b_we <= '1';
                when 3 | 6  => u_we <= not u_k(0); b_we <= not u_k(0);
                when others => null;
            end case;
        end if;
        if g_t(4) = '1' and g_t(3) = '0' then
            b_wa <= '0' & u_s & u_k(0) & u_k(7 downto 1);
        else
            b_wa <= '1' & u_s & g_t(4) & (u_k(7 downto 1) - 2);
        end if;
    end process;

    p_mac : process(clk)
        variable v_i, v_l : std_logic;
        variable v_s : signed(20 downto 0);
    begin
        if rising_edge(clk) then
            if g_t = 27 then
                u_k <= g_k;
                u_s <= g_r(1 downto 0);
            end if;
            -- the two numbers; a filter takes four numbers x 3 7 7 3, the outer ones upside down. w has one more bit when it is squared
            u_b <= "0000" & u_b(15 downto 4);
            v_i := s_nmq(15);
            if u_fl = '1' then
                v_i := not g_t(1);
            end if;
            v_l := '0';
            if g_t(4 downto 2) = 2 and g_t(0) = '1' then
                v_l := u_l1;
            elsif g_t(4 downto 2) = 3 then
                v_l := u_l0;
            end if;
            if g_t(1 downto 0) = 1 or u_fl = '1' then
                if g_t(4 downto 2) = "000" or g_t(4 downto 3) = "11" then
                    u_a <= signed(w_h xor (16 downto 0 => v_i));
                else
                    u_a <= signed((s_nmq & v_l) xor (16 downto 0 => v_i));
                end if;
            end if;
            if g_t(1 downto 0) = 1 then
                if u_fl = '1' then
                    u_b <= x"3773";
                else
                    u_b <= unsigned(s_nmq(14 downto 0) xor (14 downto 0 => v_i)) & '0';
                    if g_t(4 downto 3) = 1 then
                        u_b(0) <= v_l xor v_i;
                    end if;
                end if;
            end if;
            u_p <= f_mul(u_a, u_b(3 downto 0));
            -- the sum of a product, then the sum of products
            if g_t(1 downto 0) = 3 then
                v_s := (others => '0');
            elsif g_t(4 downto 2) = 2 or g_t(4 downto 2) = 5 then
                v_s := u_ac;
            else
                v_s := shift_right(u_ac, 4);
            end if;
            u_ac <= v_s + u_p;
            if g_t(1 downto 0) = 3 then
                case to_integer(g_t(4 downto 2)) is
                    when 1 | 4  => v_s := u_r;
                    when 2 | 5  => v_s := to_signed(14, 21);
                    when others => v_s := to_signed(4, 21);
                end case;
                u_r <= v_s + u_ac;
            end if;
            -- what comes out: w at 0 and 2, filtered at 3 and 6, Q at 5; nothing before the first ones, so that a line can start from zero
            if g_t(1 downto 0) = 0 then
                if g_t(4 downto 2) = 3 or g_t(4 downto 2) = 6 or (g_t(4 downto 2) = 5 and n_dbl = '0') then
                    u_wn <= not std_logic_vector(u_r(19 downto 4));
                else
                    u_wn <= not std_logic_vector(u_r(18 downto 3));
                end if;
                if g_t(4 downto 2) = 0 then
                    u_l1 <= u_r(2);
                end if;
                if g_t(4 downto 2) = 2 then
                    u_l0 <= u_r(2);
                end if;
                if u_k(7 downto 2) = 0 and (g_t(4 downto 2) = 3 or g_t(4 downto 2) = 6 or (g_t(4 downto 2) = 5 and u_k(1 downto 0) /= 3)) then
                    u_wn <= (others => '1');
                end if;
            end if;
            if g_t(1 downto 0) = 2 then
                u_d <= std_logic_vector(not (unsigned(u_wn) + unsigned(s_nmq)));
            end if;
        end if;
    end process;
    u_fl <= '1' when ((g_t(4 downto 2) = 1 or g_t(4 downto 2) = 4) and g_t(1 downto 0) /= 0) or ((g_t(4 downto 2) = 2 or g_t(4 downto 2) = 5) and g_t(1 downto 0) = 0) else '0';

    p_rrw : process(clk)
    begin
        if rising_edge(clk) then
            if b_we = '1' then
                r_rw(to_integer(b_wa)) <= u_d;
            end if;
            if q_rn = '1' then
                s_rwq <= r_rw(to_integer(b_ra));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Lines. y_r rows of nodes down and y_m lines from there; q_v runs along the line, 47 ahead of the pixel (it starts at 4 in the blanking and
    -- waits at 47 for the picture). Three rows are read, the own one, the nearer and the farther neighbour:
    -- Q for every 8th pixel, w1 and w0 for every 16th, all as differences from node to node.
    ---------------------------------------------------------------------------
    p_row : process(clk)
    begin
        if rising_edge(clk) then
            y_tr <= '0';
            y_rq <= '0';
            if s_fld = '1' then
                y_m   <= (n_il and not s_cls(2)) & '0';                       -- (1080i starts in the middle of four)
                y_r   <= (others => '0');
                y_lo  <= '0';
                y_top <= '1';
            else
                if s_nav = 52 then
                    y_top <= '0';
                    y_tr  <= '1';
                    y_m   <= y_m + 1;
                    if y_m = 3 then
                        y_r  <= y_r + 1;
                        y_rq <= '1';
                    end if;
                end if;
                if y_r = n_rm then
                    y_lo <= '1';
                end if;
            end if;

            q_rs <= y_tr or g_rdy;
            if q_rs = '1' then
                q_v  <= to_unsigned(4, 11);
                q_rn <= '1';
            elsif q_rn = '1' then
                q_v <= q_v + 1;
                if q_v = 46 then
                    q_rn <= '0';
                end if;
            elsif s_av5 = '1' and s_x = 26 then
                q_rn <= '1';
            end if;
        end if;
    end process;

    p_bra : process(all)
        variable v_s0, v_s1 : std_logic;
    begin
        v_s0 := y_r(0);
        v_s1 := y_r(1) xor y_m(1) xor q_v(1);                                 -- the nearer one (row y_r or y_r + 2), the farther one
        if q_v(1 downto 0) = 0 then
            v_s0 := not y_r(0);                                               -- the own one: y_r + 1
            v_s1 := y_r(1) xor y_r(0);
        end if;
        b_ra <= q_v(2) & v_s1 & v_s0 & q_v(3) & q_v(10 downto 4);
    end process;
    y_ou <= y_m(1) xnor y_m(0);                                               -- 3/8 and 5/8 of the way to the next row, or 1/8 and 7/8

    p_wlk : process(clk)
        variable v_t : signed(18 downto 0);
        variable v_e : signed(16 downto 0);
        variable v_r : unsigned(2 downto 0);
    begin
        if rising_edge(clk) then
            if q_rs = '1' then
                f_0n <= (others => '1'); f_x  <= (others => '0'); f_y  <= (others => '0'); f_tn <= (others => '1');
                f_vn <= (others => '1'); f_vq <= (others => '0'); f_va <= (others => '0'); f_vb <= (others => '0');
                f_rq <= "011"; f_r1 <= "011"; f_r0 <= "011";                  -- (4, upside down)
                f_sm <= (others => '0'); f_un <= (others => '1'); f_dn <= (others => '1'); f_dh <= (others => '0');
                f_wa <= (others => '1'); f_wb <= (others => '1'); f_wm <= (others => '1');
                f_eq <= (others => '0'); f_e0 <= (others => '0'); f_e1 <= (others => '0'); f_ep <= (others => '0');
                a_s  <= (others => '0'); a_g  <= (others => '0');
                a_s0 <= (others => '0'); a_s1 <= (others => '0'); a_u0 <= (others => '0'); a_u1 <= (others => '0');
            elsif q_rn = '1' then
                -- from the rows to this line: the value (what is left over is kept, so that the sum stays exact) and the slope down, x 8
                f_x <= signed(f_adc(unsigned(s_rwq), f_0n, '1'));
                case to_integer(q_v(1 downto 0)) is
                    when 1 =>
                        f_0n <= not unsigned(s_rwq);
                        f_un <= not f_x13(f_sm, not y_ou);
                    when 2 =>
                        f_dn <= f_un + (f_y & "000");
                    when 3 =>
                        f_y <= f_x;
                        f_tn <= not f_x13(f_x, y_ou);
                    when others =>
                        if q_v(2) = '1' then
                            v_r := f_rq;
                        elsif q_v(3) = '1' then
                            v_r := f_r1;
                        else
                            v_r := f_r0;
                        end if;
                        v_t := signed(f_adc(f_0n & v_r, unsigned(resize(f_tn, 19)), '1'));
                        f_vn <= v_t(18 downto 3);
                        if q_v(2) = '1' then
                            f_rq <= unsigned(v_t(2 downto 0));
                        elsif q_v(3) = '1' then
                            f_r1 <= unsigned(v_t(2 downto 0));
                        else
                            f_r0 <= unsigned(v_t(2 downto 0));
                        end if;
                        f_sm <= resize(f_x, 17) + f_y;
                end case;
                -- the bends: a parabola a cell, walked with two adders
                if q_v(2 downto 0) = 6 then
                    f_eq <= not (resize(f_vn, 17) + f_vq);
                    f_vq <= not f_vn;
                end if;
                if q_v(2 downto 0) = 2 then
                    f_dh <= not f_dn;
                end if;
                if q_v(2 downto 0) = 3 then
                    f_wa <= signed(f_adc(unsigned(f_dn), unsigned(f_wb), '1'));
                    f_wb <= f_wa;
                    f_wm <= f_wb + shift_right(f_dn, 1);                      -- the mean of this node's and the last one's: it lies where the step across does
                end if;
                if q_v(2 downto 0) = 4 then
                    v_e := not (resize(f_vn, 17) + f_vb);
                    if q_v(3) = '1' then
                        f_ep <= v_e;
                    else
                        f_e0 <= v_e;
                        f_e1 <= f_ep;
                    end if;
                    f_vb <= f_va;
                    f_va <= not f_vn;
                end if;
                a_s  <= a_s  + (f_eq & '0');                                  -- z1
                a_g  <= a_g  + f_dh;                                          -- z0
                a_s0 <= a_s0 + (f_e0 & '0');
                a_s1 <= a_s1 + (f_e1 & '0');
                a_u0 <= a_u0 + a_s0;                                          -- z7
                a_u1 <= a_u1 + a_s1;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- How fast (w0, w1) moves, whatever way: the root of four squares, added as logarithms (1/64 octave), one every four clocks; every 16 pixels, straight
    -- between. It says how wide a ring can be here.
    ---------------------------------------------------------------------------
    p_jac : process(clk)
        variable v_a : unsigned(18 downto 0);
        variable v_d : unsigned(10 downto 0);
        variable v_o : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            if q_rs = '1' then
                j_a <= (others => '0'); j_w <= (others => '0'); j_e <= (others => '0'); j_q <= (others => '0'); j_pn <= (others => '1');
                j_l <= (others => '0'); j_ln <= (others => '1'); j_m <= (others => '0'); j_c <= (others => '0'); j_dn <= (others => '1');
                j_dl <= (others => '0'); a_j <= (others => '0');
            elsif q_rn = '1' then
                case to_integer(q_v(1 downto 0)) is
                    when 1 =>
                        if q_v(2) = '0' then
                            j_a <= "000" & f_ab(f_vn);                        -- along the line
                        else
                            j_a <= f_ab(f_wm);                                -- down
                        end if;
                        j_dn <= signed('1' & j_pn) + signed('0' & j_l);
                    when 2 =>
                        v_a := j_a & '1';
                        if v_a(18 downto 16) /= "000" then
                            j_e <= "100"; j_w <= '0' & v_a(18 downto 10);
                        elsif v_a(15 downto 12) /= "0000" then
                            j_e <= "011"; j_w <= v_a(15 downto 6);
                        elsif v_a(11 downto 8) /= "0000" then
                            j_e <= "010"; j_w <= v_a(11 downto 2);
                        elsif v_a(7 downto 4) /= "0000" then
                            j_e <= "001"; j_w <= v_a(7 downto 0) & "00";
                        else
                            j_e <= "000"; j_w <= v_a(3 downto 0) & "000000";
                        end if;
                        if j_dn(11) = '0' then
                            j_m <= j_l;
                        else
                            j_m <= not j_pn;
                        end if;
                        v_d := f_ab(j_dn);
                        if v_d(10 downto 8) /= "000" then
                            j_c <= f_cor("11111");
                        else
                            j_c <= f_cor(v_d(7 downto 3));
                        end if;
                    when 3 =>
                        if j_w(9) = '1' then
                            j_q <= j_e & "11" & j_w(8 downto 3);
                        elsif j_w(8) = '1' then
                            j_q <= j_e & "10" & j_w(7 downto 2);
                        elsif j_w(7) = '1' then
                            j_q <= j_e & "01" & j_w(6 downto 1);
                        else
                            j_q <= j_e & "00" & j_w(5 downto 0);
                        end if;
                        j_l <= j_m + j_c;
                    when others =>
                        j_pn <= not j_q;
                        if q_v(2) = '0' then                                  -- a step down is not a step of 16 pixels
                            if n_il = '1' then
                                v_o := f_s(j_q) - 128;
                            else
                                v_o := f_s(j_q) - 64;
                            end if;
                            j_pn <= not unsigned(v_o(10 downto 0));
                            if v_o < 0 then
                                j_pn <= (others => '1');
                            end if;
                        end if;
                        if q_v(3 downto 2) = 3 then
                            j_dl <= signed(f_adc('0' & j_l, '1' & j_ln, '1'));
                            j_ln <= not j_l;
                            j_l  <= (others => '0');
                        end if;
                end case;
                a_j <= a_j + unsigned(resize(j_dl, 15));                      -- z13
            end if;
        end if;
    end process;
    x13_j <= a_j(14 downto 6);

    ---------------------------------------------------------------------------
    -- Uphill: the direction in which the size of the wave sum grows. Two slopes, taken in turns for every second pixel (down at z0, across at z1), as
    -- logarithms; their difference gives the angle, the greater one (a little more when they are alike) the steepness.
    -- "zN" = a register that holds a pixel 27 + N clocks after s_x counted it.
    ---------------------------------------------------------------------------
    p_dwi : process(all)
        variable v_a : unsigned(19 downto 0);
    begin
        -- the twelve bits after the first one
        if d2_w(15) = '1' then
            d2_m <= d2_w(14 downto 3); d2_p <= "11";
        elsif d2_w(14) = '1' then
            d2_m <= d2_w(13 downto 2); d2_p <= "10";
        elsif d2_w(13) = '1' then
            d2_m <= d2_w(12 downto 1); d2_p <= "01";
        else
            d2_m <= d2_w(11 downto 0); d2_p <= "00";
        end if;
        -- the angle's place in its table
        d8_ad <= f_ab(d8_dn);
        d8_ai <= d8_ad(14 downto 7) or (7 downto 0 => d8_ad(15));
        d8_fx <= d8_nx xor (n_mir and y_lf);                                  -- turned over in the mirrored half
        d8_fy <= d8_ny xor y_m(1) xor (n_mir and not y_lo);                   -- (the slope down was taken towards the nearer row)
    end process;

    p_rlt : process(clk)
    begin
        if rising_edge(clk) then
            s_lgq <= r_log(to_integer(d2_m(11 downto 4)));
            s_atq <= r_atn(to_integer(d8_ai));
        end if;
    end process;

    p_dir : process(clk)
        variable v_g : signed(19 downto 0);
        variable v_a : unsigned(19 downto 0);
        variable v_c : unsigned(7 downto 0);
        variable v_n : std_logic;
        variable v_b : unsigned(1 downto 0);
        variable v_t : signed(12 downto 0);
        type t_sml is array (0 to 15) of natural range 0 to 8;
        constant c_sml : t_sml := (8, 7, 6, 5, 4, 3, 3, 2, 2, 1, 1, 1, 1, 0, 0, 0);
    begin
        if rising_edge(clk) then
            -- log2 (2 |x| + 1)
            if q_v(0) = '1' then
                v_g := a_g(21 downto 2);
            else
                v_g := a_s;
            end if;
            d1_a <= f_ab(v_g);
            d1_n <= v_g(19);
            v_a  := d1_a & '1';
            if v_a(19 downto 16) /= "0000" then
                d2_e <= "100"; d2_w <= v_a(19 downto 4);
            elsif v_a(15 downto 12) /= "0000" then
                d2_e <= "011"; d2_w <= v_a(15 downto 0);
            elsif v_a(11 downto 8) /= "0000" then
                d2_e <= "010"; d2_w <= v_a(11 downto 0) & x"0";
            elsif v_a(7 downto 4) /= "0000" then
                d2_e <= "001"; d2_w <= v_a(7 downto 0) & x"00";
            else
                d2_e <= "000"; d2_w <= v_a(3 downto 0) & x"000";
            end if;
            d3_e <= d2_e & d2_p;
            d3_f <= d2_m(3 downto 0);
            d4_v <= unsigned(s_lgq(15 downto 5));
            d4_s <= unsigned(s_lgq(3 downto 0));
            d4_f <= d3_f;
            d4_e <= d3_e;
            d5_p <= f_mulu(d4_s, d4_f);
            d5_v <= d4_v;
            d5_e <= d4_e;
            if q_v(0) = '0' then
                v_c := n_ly;                                                  -- down
            else
                v_c := to_unsigned(64, 8);
            end if;
            d6_l <= (d5_e & d5_v) + (v_c & '0' & d5_p(7 downto 4));
            d2_n <= d1_n; d3_n <= d2_n; d4_n <= d3_n; d5_n <= d4_n; d6_n <= d5_n;
            d7_ln <= not d6_l;
            d7_n <= d6_n;
            -- z8, for two clocks: down - across
            if q_v(0) = '0' then
                d8_dn <= signed('1' & d7_ln) + signed('0' & d6_l);
                d8_ny <= d7_n;
                d8_nx <= d6_n;
                d8_y  <= not d7_ln(15 downto 7);
                d8_x  <= d6_l(15 downto 7);
            end if;
            if q_rn = '0' then
                y_lf <= '1';
            elsif s_x = n_xm then
                y_lf <= '0';
            end if;
            -- z9
            d9_f <= d8_ad(6 downto 3);
            d9_k <= d8_ad(12 downto 9) or (3 downto 0 => (d8_ad(15) or d8_ad(14) or d8_ad(13)));
            if d8_dn(16) = '0' then
                d9_m <= d8_x;
                v_b  := d8_fx & '0';                                          -- near the line's direction
            else
                d9_m <= d8_y;
                v_b  := d8_fy & '1';                                          -- near the way down
            end if;
            v_n  := d8_dn(16) xor d8_fx xor d8_fy;
            d9_b <= v_b;
            d9_g <= v_n;
            -- z10
            d10_v <= unsigned(s_atq(15 downto 5));
            d10_s <= unsigned(s_atq(4 downto 0));
            d10_f <= d9_f;
            d10_l <= d9_m + ((4 downto 0 => n_dbl) & to_unsigned(c_sml(to_integer(d9_k)), 4));      -- (Q doubled: an octave less)
            -- z11, z12
            d11_pn <= not f_mulu(d10_s, d10_f);
            d11_v <= d10_v;
            d12_t <= f_adc(d11_v, "111111" & d11_pn(8 downto 4), '1');
            if q_v(0) = '0' then                                              -- (all this stands for two clocks, so two registers wait for three)
                d10_b <= d9_b;  d10_g <= d9_g;
                d12_b <= d10_b; d12_g <= d10_g;
            else
                d11_l  <= d10_l;
                d13_ln <= not d11_l;
            end if;
            -- z13: the direction, 8192 = once round, with the panes' turn
            v_t   := signed("00" & (d12_t xor (10 downto 0 => d12_g)));
            if d12_g = '1' then
                v_t(12 downto 11) := "11";
            end if;
            d13_h <= f_adc((n_turn(12 downto 11) + d12_b) & n_turn(10 downto 0), unsigned(v_t), d12_g);
            -- z16: the pixels between, half way, where it does not jump
            if q_v(0) = '1' then
                d15_hn <= not d13_h;
            end if;
            d16_d <= signed(f_adc(d13_h, d15_hn, '1'));
            v_t   := (others => '1');
            if q_v(0) = '1' and d16_d(12) = d16_d(11) and d16_d(12) = d16_d(10) then
                v_t := not resize(d16_d(12 downto 1), 13);
            end if;
            d16_h <= not f_adc(d15_hn, unsigned(v_t), '1');
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- How fast uphill turns, which says how wide a pane is: across from every 8th pixel to the next, down against the line above. It is worked out at the
    -- end of a cell, kept, and used on the next line, straight between the cells' middles; so nothing lags sideways.
    ---------------------------------------------------------------------------
    p_rtl : process(clk)
    begin
        if rising_edge(clk) then
            if t_we = '1' then
                r_tl(to_integer(t_wa)) <= std_logic_vector(t_lo & t_n);
            end if;
            s_tlq <= r_tl(to_integer(t_ra));
        end if;
    end process;
    t_wa <= t_ra - 2;
    t_we <= '1' when s_x(2 downto 0) = 5 and s_nav(10 downto 6) = 0 else '0';

    p_trn : process(clk)
        variable v_d : unsigned(10 downto 0);
        variable v_g : unsigned(7 downto 0);
        variable v_y : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            v_d := f_ab(signed(t_d));
            v_y := not t_h8;                                                  -- used at 1
            if s_x(2) = '1' then
                v_y := "11" & not t_ab;                                       -- used at 5
            end if;
            t_d <= f_adc(d13_h(11 downto 0), v_y, '1');
            t_u <= t_u + unsigned(resize(t_dn, 9));
            case to_integer(s_x(2 downto 0)) is
                when 0 =>                                                     -- z13 is a cell's first pixel
                    t_h8 <= d13_h(11 downto 0);
                    t_ab <= unsigned(s_tlq(15 downto 6));
                    t_ra <= t_ra + 1;
                when 1 =>
                    if n_il = '1' then
                        v_y := '0' & t_dy & "00";
                    else
                        v_y := t_dy & "000";
                    end if;
                    t_s <= resize(v_d, 13) + v_y;
                when 2 =>
                    v_g  := f_lgb(f_lga(t_s(12 downto 1) & '1'));
                    t_e  <= v_g(7 downto 2);
                    t_nb <= unsigned(s_tlq(5 downto 0));
                    if t_ra = 0 then
                        t_nn <= not unsigned(s_tlq(5 downto 0));              -- before the first middle: the same
                    end if;
                when 3 =>
                    t_u  <= (not t_nn) & "000";
                    t_dn <= signed(f_adc('0' & t_nb, '1' & t_nn, '1'));
                    t_nn <= not t_nb;
                    v_g  := ('0' & t_g) + t_e;                                -- less 48, between 0 and 63
                    t_n  <= (v_g(6) and (v_g(5) xor v_g(4))) & (not v_g(4)) & v_g(3 downto 0);
                    if v_g < 48 then
                        t_n <= (others => '0');
                    elsif v_g(7) = '1' or v_g(6 downto 4) = 7 then
                        t_n <= (others => '1');
                    end if;
                when 5 =>                                                     -- the cell's middle was one clock ago
                    t_lo <= d13_h(9 downto 0);
                    t_g  <= not d13_ln(8 downto 2);
                    t_dy <= f_ab(signed(t_d(9 downto 0)));
                    if y_top = '1' then
                        t_dy <= (others => '0');
                    end if;
                when others => null;
            end case;
            if s_x(10 downto 5) = 0 then
                t_ra <= (others => '1');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Rings: how far (w0, w1) is from the middle, in 5.11 with the camera's push; the first ring is a nest of ever thinner ones
    ---------------------------------------------------------------------------
    p_rng : process(clk)
        variable v_n : unsigned(3 downto 0);
        variable v_t : signed(15 downto 0);
        variable v_c : signed(11 downto 0);
        variable v_k : unsigned(14 downto 0);
    begin
        if rising_edge(clk) then
            e8_a  <= f_ab(a_u0(25 downto 9));
            e8_bn <= not f_ab(a_u1(25 downto 9));
            if f_ge(e8_a, e8_bn) = '1' then
                e9_xn <= not e8_a; e9_n <= not e8_bn;
            else
                e9_xn <= e8_bn;    e9_n <= e8_a;
            end if;
            e10_x <= not e9_xn;                                               -- greater + (less / 2 - greater / 8, if that is more than nothing)
            e10_t <= signed(f_adc('0' & e9_n(15 downto 1), "111" & e9_xn(15 downto 3), '1'));
            v_t   := e10_t;
            if v_t(15) = '1' then
                v_t := (others => '0');
            end if;
            e11_r <= e10_x + unsigned(v_t);
            case n_sft is
                when "00"   => e12_r <= e11_r;
                when "01"   => e12_r <= "0" & e11_r(15 downto 1);
                when "10"   => e12_r <= "00" & e11_r(15 downto 2);
                when others => e12_r <= "000" & e11_r(15 downto 3);
            end case;
            e12_w <= f_lga(e11_r);
            e13_l <= f_lgb(e12_w);
            e13_r <= ('0' & e12_r) + k2_p;
            -- z14: ring and place in it, held at the last
            e14_i <= e13_r(14 downto 11);
            e14_f <= e13_r(10 downto 1);
            if e13_r(16 downto 15) /= "00" then
                e14_i <= (others => '1');
                e14_f <= (others => '1');
            end if;
            -- z15 .. z17: the nest, every ring half as wide as the one outside it
            v_n := "1000";
            for k in 3 to 9 loop
                if e14_f(k) = '1' then
                    v_n := to_unsigned(10 - k, 4);
                end if;
            end loop;
            e15_h <= v_n;
            e15_n <= '1';
            if e14_i /= 0 then
                e15_h <= (others => '0');
                e15_n <= '0';
            end if;
            e15_z <= '0';
            if e14_i = 0 and e14_f(9 downto 2) = 0 then
                e15_z <= '1';
            end if;
            e15_i <= e14_i;
            e15_f <= e14_f;
            if e15_z = '1' then
                e16_f <= (others => '0');
            elsif e15_h(3) = '1' then
                e16_f <= e15_f(1 downto 0) & x"00";
            elsif e15_h(2) = '1' then
                e16_f <= e15_f(5 downto 0) & x"0";
            else
                e16_f <= e15_f;
            end if;
            e16_h <= e15_h(1 downto 0);
            e16_i <= e15_i;
            e16_n <= e15_n;
            v_n   := e15_i;
            if e15_n = '1' then
                v_n := e15_h;
            end if;
            e16_1 <= v_n(0);
            e16_3 <= f_mod3(v_n);
            if e15_n = '1' then                                               -- the nest counts the other way
                e16_3 <= f_mod3(v_n)(0) & f_mod3(v_n)(1);
            end if;

            -- the camera's push. It is as smooth as it lags (32 units), so what comes now fits the pixel 32 further back
            if m_v(10) = '1' then                                             -- (past the end of the line the last one stays)
                k_sn <= not m_s(11 downto 2);
            end if;
            v_c := signed("00" & k_sn);                                       -- (upside down: 1023 less it)
            if s_sw(4) = '1' then
                v_c := v_c + 176;
            end if;
            k0_w <= not unsigned(v_c(9 downto 0));
            if v_c(10) = '1' then
                k0_w <= (others => '0');
            end if;
            k1_a <= f_mulu(k0_w, n_push(3 downto 0));
            k1_b <= f_mulu(k0_w, n_push(7 downto 4));
            v_k  := ('0' & k1_b) + k1_a(13 downto 4);
            k2_p <= v_k(13 downto 1);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Widths, as logarithms (1/16 octave): how wide the ring is here (x16_s), what turns a distance across the ring into one in pixels (x17_l) and one along
    -- it (x20_n), and a ridge, where nothing goes uphill although the waves move (x16_r)
    ---------------------------------------------------------------------------
    p_wid : process(clk)
        variable v_p : signed(10 downto 0);
        variable v_w : unsigned(5 downto 0);
        variable v_ck : std_logic;
    begin
        if rising_edge(clk) then
            x14_qn <= signed("11" & d13_ln) + f_s(e13_l);
            if q_v(0) = '0' then                                              -- (a number for two pixels)
                x14_n <= not (signed('1' & d13_ln) + f_s(t_u(8 downto 1)));
            else
                x17_n <= x15_n;
                x19_n <= x17_n;
            end if;
            x15_dn <= x14_qn + signed("00" & x13_j);                         -- (x13_j is of the next pixel now, which is where it belongs)
            x15_j <= resize(f_s(x13_j), 11) + n_cl;
            x15_n <= x14_n + n_cn;
            v_p   := not (x15_dn - 149);
            x16_p <= unsigned(v_p(8 downto 0));
            if v_p < 0 then
                x16_p <= (others => '0');
            end if;
            v_p   := not (x15_dn - 213);
            x16_r <= f_c6(v_p);
            x16_s <= x15_j + f_s(e15_h & "0000");
            x17_l <= x16_s(9 downto 0) + f_s(x16_p);
            -- 64 .. 127: the widths at which something happens
            v_w := unsigned(x16_s(5 downto 0));
            if x16_s(10) = '1' or x16_s(9 downto 6) = "0000" then
                v_w := (others => '0');
            elsif x16_s(9 downto 7) /= "000" then
                v_w := (others => '1');
            end if;
            x17_w <= '0'; x17_p <= '0';
            x17_e <= resize(21 - v_w, 4);                                     -- 18 .. 27 units: the eye in a bead grows
            if v_w > 19 then
                x17_e <= "0000";
            elsif v_w < 12 then
                x17_e <= "1001";
            end if;
            v_ck := not (s_x(0) xor y_m(0));                                  -- (at the limit every other pixel, like a chessboard)
            if v_w < 8 or (v_w(5 downto 1) = 4 and v_ck = '1') then           -- 32 and wider: hoops
                x17_w <= '1';
            end if;
            if v_w > 33 then x17_p <= '1'; end if;                            -- 11 and narrower: a plain rod
            if v_w < 49 then x17_t <= "100";                                  -- 5.3 .. 3.2 units: the leading fades away
            elsif v_w < 54 then x17_t <= "011";
            elsif v_w < 58 then x17_t <= "010";
            elsif v_w < 61 then x17_t <= "001";
            else x17_t <= "000"; end if;
            x17_r <= x16_r;
            -- without leading and glow only the widest rings have an edge (x17_sk: this one has none)
            x18_r  <= x17_r;
            x18_sk <= x17_sk;
            if x17_sk = '1' then
                x18_r <= to_signed(31, 6);
            end if;
            x19_r  <= x18_r;
            x20_r  <= x19_r;
            x21_rn <= not x20_r;
            x_t(27)       <= s_dlq(14 downto 12);
            x_t(28 to 29) <= x_t(27 to 28);
        end if;
    end process;
    x17_sk <= not s_sw(0) and not s_sw(3) and not x17_w;

    -- Nine clocks' delay for what the distance across the ring has to wait for, and for the syncs
    p_rdl : process(clk)
    begin
        if rising_edge(clk) then
            r_dl(to_integer(s_wp(3 downto 0))) <= x17_sk & x17_t & std_logic_vector(not x17_l) & s_lvq(1 downto 0);
            s_dlq <= r_dl(to_integer(s_wp(3 downto 0) xor "1000"));
        end if;
    end process;
    x26_k  <= s_dlq(15);
    x26_ln <= signed(s_dlq(11 downto 2));

    ---------------------------------------------------------------------------
    -- The painting. A place in the ring (e_f) and a place in the pane (p18_s) make four pictures out of the same rings: 0 petals and beads and hoops from
    -- ring to ring, 1 rings, 2 harlequin, 3 beads. Every edge is a distance; the least of them, in pixels, is the leading.
    ---------------------------------------------------------------------------
    p_pan : process(clk)
        variable v_t : unsigned(17 downto 0);
        variable v_2 : std_logic_vector(1 downto 0);
        variable v_o : signed(15 downto 0);
        variable v_s : unsigned(8 downto 0);
        variable v_a, v_b : unsigned(11 downto 0);
        variable v_h, v_w : unsigned(8 downto 0);
        variable v_k : unsigned(8 downto 0);
        variable v_d : signed(10 downto 0);
        variable v_m : unsigned(1 downto 0);
        variable v_e : unsigned(9 downto 0);
        variable v_l : signed(9 downto 0);
        variable v_z : signed(5 downto 0);
        variable v_eye : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            -- z17: the kind of ring, how many panes (x 1, 2, 4), half a pane's shift from ring to ring
            e17_f <= shift_left(e16_f, to_integer(e16_h));
            e17_1 <= e16_1;
            e17_3 <= e16_3;
            s17_0 <= '0'; s17_1 <= '0'; s17_2 <= '0'; s17_3 <= '0'; s17_5 <= '0';
            s17_k <= "00"; s17_h <= '0';
            case n_pnt is
                when "01" =>                                                  -- Rings
                    s17_3 <= '1';
                when "11" =>                                                  -- Beads
                    s17_1 <= '1';
                when others =>                                                -- Rose Window, Harlequin; both with a heart of petals
                    if e16_n = '1' then
                        s17_5 <= '1';
                    elsif n_pnt(1) = '1' or e16_i(1 downto 0) = 2 then
                        s17_2 <= '1';
                    elsif e16_i(1 downto 0) = 0 then
                        s17_0 <= '1';
                    elsif e16_i(1 downto 0) = 1 then
                        s17_1 <= '1';
                    else
                        s17_3 <= '1';
                    end if;
            end case;
            if n_pnt = 3 or (n_pnt = 0 and e16_n = '0' and e16_i(1 downto 0) = 1) then
                s17_h <= e16_1;
                if e16_i(3 downto 2) /= 0 then
                    s17_k <= "10";
                elsif e16_i(1) = '1' then
                    s17_k <= "01";
                end if;
            elsif n_pnt /= 1 and e16_n = '1' then
                s17_h <= e16_1;
            elsif n_pnt = 2 or (n_pnt = 0 and e16_i(1 downto 0) = 2) then
                s17_h <= e16_i(1);
                s17_k <= "01";
            end if;
            s17_a <= f_asp(n_sym, e16_n & e16_i);
            -- the angle x 8, 6, 8, 10, 12, halved
            case n_sym is
                when "001"  => v_o := signed("111" & not d16_h);
                when "011"  => v_o := signed("000" & d16_h);
                when "100"  => v_o := signed("00" & d16_h & '0');
                when others => v_o := (others => '0');
            end case;
            p17_t <= f_adc('0' & d16_h & "00", unsigned(v_o), not n_sym(2) and not n_sym(1) and n_sym(0));

            -- z18: place in the pane, the pane's number
            case s17_k is
                when "00"   => v_t := '0' & p17_t & '0';
                when "01"   => v_t := p17_t & "00";
                when others => v_t := p17_t(14 downto 0) & "000";
            end case;
            p18_s <= (v_t(12) xor s17_h) & v_t(11 downto 3);
            p18_n <= f_adc(v_t(17 downto 13), "00000", v_t(12) and s17_h);
            p18_5 <= resize(e17_f, 11) + (e17_f(8 downto 0) & "00");
            e18_f <= e17_f;
            e18_1 <= e17_1;
            e18_3 <= e17_3;
            s18_0 <= s17_0 and not x17_p;
            s18_1 <= s17_1 and not x17_p;
            s18_2 <= s17_2 and not x17_p;
            s18_3 <= s17_3 and not x17_p;
            s18_5 <= s17_5 and not x17_p;
            s18_o <= x17_w and not s17_1 and not s17_5;                       -- hoops
            s18_a <= s17_a;
            s18_k <= s17_k;

            -- z19: distances to the pane's border, the ring's edge, the middles
            v_h := p18_s(8 downto 0) xor (8 downto 0 => p18_s(9));            -- from the pane's border
            p19_l <= f_lga(v_h);
            v_w := not v_h;                                                   -- from its middle
            case s18_a is
                when "00"   => v_a := "00" & v_w & '0'; v_b := "000" & v_w;
                when "01"   => v_a := '0' & v_w & "00"; v_b := (others => '0');
                when others => v_a := '0' & v_w & "00"; v_b := "00" & v_w & '0';
            end case;
            v_a   := v_a + v_b;
            p19_x <= v_a(11 downto 2);
            v_s   := e18_f(8 downto 0) xor (8 downto 0 => e18_f(9));          -- from the ring's edge
            p19_e <= v_s;
            p19_t9 <= e18_f(9);
            v_s   := not v_s;                                                 -- from its middle
            p19_q <= ('0' & v_s(8 downto 1)) + v_s(8 downto 2);               -- (three quarters of it)
            v_d   := resize(f_s(v_s), 11) - 123;
            p19_3 <= f_ab(v_d)(8 downto 0);
            p19_i <= v_d(10);
            v_2(1) := not (s_x(0) xor y_m(0));
            v_2(0) := s_x(0) xnor s_x(1);
            case v_2 is                                                       -- a soft change of colour half way round a ring's pane
                when "00"   => v_k := to_unsigned(293, 9);
                when "01"   => v_k := to_unsigned(269, 9);
                when "10"   => v_k := to_unsigned(243, 9);
                when others => v_k := to_unsigned(219, 9);
            end case;
            p19_t <= '0';
            if v_w > v_k then
                p19_t <= '1';
            end if;
            v_s   := p18_5(8 downto 0) xor (8 downto 0 => p18_5(9));          -- hoops, five to a ring
            v_e   := resize(v_s, 10) + v_s(8 downto 1);
            p19_hn <= not v_e(9 downto 3);
            p19_k <= p18_5(10) and s18_o;
            -- (the colour: 0, 1, 2 from ring to ring, and from pane to pane)
            v_m := "00";
            if s18_2 = '1' then
                v_m := f_mod3(p18_n(4 downto 1));
                if p18_n(4) = '1' and n_sym(2) = '0' and (n_sym(0) = '0' or (n_sym(1) = '1' and p18_n(2) = '1')) then
                    v_m := "00";                                              -- once round: pane 16 of 16, 20 of 20 is pane 0
                end if;
            elsif s18_5 = '1' then
                v_m := '0' & p18_n(0);
            end if;
            c19_i <= f_add3(e18_3, v_m);
            c19_t <= ((s18_0 or s18_2) and p18_n(0)) or (s18_5 and e18_1);
            s19_1 <= s18_1; s19_3 <= s18_3; s19_o <= s18_o;
            s19_p <= (s18_0 or s18_2 or s18_5) and not y_top and not x18_sk;
            s19_k <= s18_k;

            -- z20
            p20_xn <= not (('0' & p19_x(9 downto 1)) + p19_x(9 downto 2) + p19_q);  -- a bead is an octagon
            p20_m <= '0' & not p19_e;
            if f_ge(p19_x, '1' & p19_e) = '1' then
                p20_m <= p19_x;
            end if;
            p20_e <= p19_e;
            if s19_o = '1' and f_ge(p19_e, "11" & p19_hn) = '1' then
                p20_e <= "00" & not p19_hn;
            end if;
            p20_3n <= not p19_3;
            p20_l <= f_lgb(p19_l);
            x20_n <= x19_n - f_s(s19_k & "0000");
            v_e   := resize(p19_e, 10) + p19_e(8 downto 2) + p19_e(8 downto 4);
            p20_f <= p19_e(8 downto 2);
            if s_sw(0) = '0' and s_sw(3) = '0' then
                p20_f <= p19_t9 & (p19_e(8 downto 3) xor (5 downto 0 => p19_t9));
            elsif s19_3 = '1' then
                p20_f <= v_e(8 downto 2) or (6 downto 0 => (v_e(9) or p19_i));
            end if;
            p20_k <= p19_k;
            c20_i <= c19_i;
            c20_t <= c19_t;
            if s19_3 = '1' then
                c20_i <= f_add3(c19_i, '0' & p19_i);
                c20_t <= p19_i or p19_t;
            end if;
            s20_1 <= s19_1; s20_3 <= s19_3; s20_p <= s19_p;

            -- z21
            p21_b <= not p20_xn;
            if f_ge(p20_m, p20_xn) = '1' then
                p21_b <= p20_m;
            end if;
            v_l   := resize(f_s(p20_l), 10) + x20_n;
            p21_l <= f_c6(v_l);
            p21_e <= p20_e;
            if s20_3 = '1' and f_ge(p20_e, p20_3n) = '1' then
                p21_e <= not p20_3n;
            end if;
            p21_f <= p20_f; p21_k <= p20_k;
            c21_i <= c20_i; c21_t <= c20_t;
            s21_1 <= s20_1; s21_p <= s20_p;

            -- z22: the least of the distances that are pixels already; how far out in the bead
            v_z := p21_l;
            if s21_p = '0' then
                v_z := to_signed(31, 6);
            end if;
            p22_l <= f_min6(v_z, x21_rn);
            p22_i <= '0'; p22_t <= '0';
            if p21_b < 410 then p22_i <= '1'; end if;
            v_eye := x17_e & (x17_e(3) or x17_e(2) or x17_e(1)) & "000";      -- (the width changes slowly: the one of four pixels further will do)
            if p21_b < v_eye then p22_t <= '1'; end if;
            p22_cn <= not to_unsigned(410, 9);
            if x17_e /= 0 and p21_b < 281 then
                p22_cn <= '1' & not v_eye;
            end if;
            v_d   := f_s(p21_b) - 243;
            p22_u <= f_ab(v_d)(9 downto 0);
            p22_b <= p21_b;
            p22_e <= p21_e; p22_f <= p21_f; p22_k <= p21_k;
            c22_i <= c21_i; c22_t <= c21_t;
            s22_1 <= s21_1;

            -- z23
            v_d := signed(f_adc('0' & p22_b, "11" & p22_cn, '1'));
            p23_xn <= not f_ab(v_d)(9 downto 0);
            p23_e <= p22_e;
            p23_f <= p22_f;
            if s22_1 = '1' and (s_sw(0) = '1' or s_sw(3) = '1') then
                p23_f <= not p22_u(7 downto 1);
                if p22_u(9 downto 1) > 102 then
                    p23_f <= to_unsigned(25, 7);
                end if;
                if p22_i = '0' then
                    p23_f <= (others => '1');
                end if;
            end if;
            c23_f <= f_add3(c22_i, "10");
            c23_t <= c22_t;
            p_kk(23) <= p22_k & (s22_1 and not p22_i);
            if s22_1 = '1' then
                c23_t <= p22_i and not p22_t;
                if p22_t = '1' then
                    c23_f <= c22_i;
                end if;
            end if;
            s23_1 <= s22_1;

            -- z24
            p24_d <= p23_e;
            if s23_1 = '1' and f_ge('0' & p23_e, p23_xn) = '1' then
                p24_d <= not p23_xn(8 downto 0);
            end if;
            p24_a <= p23_f;
            c_ft(24)       <= c23_t & std_logic_vector(c23_f);
            c_ft(25 to 29) <= c_ft(24 to 28);
            p_kk(24 to 27) <= p_kk(23 to 26);
            p_ld(23)       <= p22_l;
            p_ld(24 to 26) <= p_ld(23 to 25);
            p27_mn         <= not p_ld(26);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The camera in the light: where on a rod the light begins, how much there is, what turns white
    ---------------------------------------------------------------------------
    p_cam : process(clk)
        variable v_d : signed(10 downto 0);
        variable v_c : signed(11 downto 0);
        variable v_m : signed(7 downto 0);
        type t_lm is array (0 to 7) of integer range -256 to 0;
        constant c_lm : t_lm := (-243, -143, -97, -67, -45, -27, -13, 0);
    begin
        if rising_edge(clk) then
            -- z21: this pixel's light and how far it is from the smooth one
            v_d := f_s(unsigned(s_lvq(12 downto 3))) - 64;
            m21_l <= unsigned(v_d(9 downto 0));
            if v_d < 0 then
                m21_l <= (others => '0');
            end if;
            m21_d <= signed(f_adc(unsigned(v_d), '1' & k_sn, '1'));
            v_c := f_s('0' & m21_l) + m21_d(10 downto 3);
            m22_c <= unsigned(v_c(9 downto 3));
            if v_c < 0 then
                m22_c <= (others => '0');
            elsif v_c(10) = '1' then
                m22_c <= (others => '1');
            end if;
            m24_t <= signed(s_cuq(15 downto 9));
            m24_l <= signed(s_cuq(8 downto 2));
            m24_w <= unsigned(s_cuq(1 downto 0));
            -- z25: a soft edge on the rod
            v_m := resize(f_s(p24_a(6 downto 1)), 8) + m24_t;
            m25_m <= unsigned(v_m(2 downto 0));
            if v_m(7) = '1' then
                m25_m <= "000";
            elsif v_m(6 downto 3) /= 0 then
                m25_m <= "111";
            end if;
            m25_l <= m24_l;
            m26_l <= to_signed(c_lm(to_integer(m25_m)), 10) + (m25_l & "00");
            -- x Camera
            m27_a <= f_mul(m26_l, n_wgt(2 downto 0));
            m27_b <= f_mul(m26_l, n_wgt(5 downto 3));
            m28_l <= resize(shift_right(resize(m27_a, 16) + (m27_b & "000"), 5), 10);
            m29_l <= m28_l;
            m25_w <= m24_w;
            m_wh(26) <= "00";
            if n_wgt(5) = '1' then
                m_wh(26) <= std_logic_vector(m25_w);
            elsif n_wgt(4) = '1' then
                m_wh(26) <= '0' & m25_w(1);
            end if;
            m_wh(27 to 30) <= m_wh(26 to 29);
            if s_sw(0) = '1' and p29_l(3) = '0' then                          -- (the leading stays black)
                m_wh(30) <= "00";
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Light and colour. Light is a sum of logarithms (1/64 octave): the pane's glass, where on its rod, the leading, the camera; then two tables take it back
    ---------------------------------------------------------------------------
    p_rli : process(clk)
        variable v_l : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            s_shq <= r_shd(to_integer(s_sw(3) & p24_a));                      -- z25
            s_cuq <= r_cur(to_integer(s_sw(4) & m22_c));                      -- z23
            v_l := p29_m & p29_l & p29_t;
            s_ldq <= r_led(to_integer(v_l));                                  -- z30
            s_plq <= r_pal(to_integer(n_set & s_sw(3) & unsigned(c_ft(29)) & s_x(0)));  -- z30
            s_yq  <= r_exy(to_integer(h32_y(8 downto 1)));                    -- z33
            s_cq  <= r_exc(to_integer(h32_c(8 downto 1)));
        end if;
    end process;

    p_lit : process(clk)
        variable v_d : signed(9 downto 0);
        variable v_a, v_b : signed(9 downto 0);
        variable v_l : signed(9 downto 0);
        variable v_s : signed(12 downto 0);
        variable v_y : unsigned(10 downto 0);
        variable v_g : unsigned(4 downto 0);
        variable v_q : unsigned(2 downto 0);
        variable v_t : std_logic_vector(1 downto 0);
        variable v_e, v_f : signed(11 downto 0);
        variable v_3 : std_logic_vector(2 downto 0);
    begin
        if rising_edge(clk) then
            -- the leading: z25, z26 the distance's logarithm, z27 in pixels, z28 the least of all, z29 a slope over about a pixel, 16 steps
            p25_l <= f_lga(p24_d);
            p26_l <= f_lgb(p25_l);
            p27_l <= f_c6(signed(f_adc("000" & p26_l, unsigned(resize(x26_ln, 11)), '1')));
            if x26_k = '1' then
                p27_l <= to_signed(31, 6);                                    -- nothing to lead here
            end if;
            p28_l <= f_min6(p27_l, p27_mn);
            v_b := resize(p28_l, 10);
            case s_cls is
                when "000"                 => v_a := resize(p28_l & "000", 10); v_b := to_signed(0, 10); v_l := to_signed(0, 10);
                when "010"                 => v_a := resize(p28_l & "00", 10);  v_l := to_signed(35, 10);
                when "011"                 => v_a := resize(p28_l & '0', 10);   v_l := to_signed(66, 10);
                when "101"                 => v_a := resize(p28_l & '0', 10);   v_l := to_signed(57, 10);
                when "001"                 => v_a := resize(p28_l & '0', 10);   v_l := to_signed(48, 10);
                when others                => v_a := resize(p28_l & '0', 10);   v_b := to_signed(0, 10); v_l := to_signed(64, 10);
            end case;
            v_d   := v_a + v_b + v_l;
            p29_l <= unsigned(v_d(6 downto 3));
            if v_d < 0 or (n_il = '1' and v_d < 24) then
                p29_l <= "00" & n_il & n_il;
            elsif v_d(8 downto 7) /= "00" then
                p29_l <= (others => '1');
            end if;
            p29_t <= unsigned(x_t(28)(1 downto 0)) - 1;
            if x_t(28) = "000" then
                p29_m <= "11";                                                -- too thin for leading
            elsif s_sw(0) = '1' then
                p29_m <= "00";
            else
                p29_m <= (not s_sw(3)) & s_sw(3);
            end if;

            -- where on the rod
            p25_a <= p24_a(6 downto 1);
            h26_s <= signed(s_shq(15 downto 6));
            h26_h <= unsigned(s_shq(4 downto 0));
            if s_sw(0) = '0' and s_sw(3) = '0' then                           -- without leading: every ring a shade from light to dark
                h26_h <= (others => '0');
                h26_s <= to_signed(22, 10) - f_s(p25_a);
                if p25_a(5 downto 3) = 7 then
                    h26_s <= to_signed(-34, 10);
                end if;
            end if;
            if s_sw(3) = '1' then                                             -- (the light where nothing is rod any more)
                h27_d <= h26_s + 42;
            else
                h27_d <= h26_s + 3;
            end if;
            v_e := (others => '0');                                           -- x 0, 1/4, 1/2, 3/4, 1
            v_f := (others => '0');
            if x_t(27)(2) = '1' then
                v_e := h27_d & "00";
            elsif x_t(27)(1) = '1' then
                v_e := resize(h27_d & '0', 12);
            end if;
            if x_t(27)(0) = '1' then
                v_f := resize(h27_d, 12);
            end if;
            v_e   := v_e + v_f;
            h28_b <= v_e(11 downto 2);
            v_3 := s_sw(3) & p_kk(27);
            case v_3 is
                when "000"         => h28_k <= to_signed(-3, 9);
                when "010"         => h28_k <= to_signed(-41, 9);             -- a dark hoop
                when "001" | "011" => h28_k <= to_signed(-72, 9);             -- the ground behind beads
                when "100"         => h28_k <= to_signed(-42, 9);
                when "110"         => h28_k <= to_signed(-96, 9);
                when others        => h28_k <= to_signed(-138, 9);
            end case;
            h29_s <= h28_b + h28_k;
            h30_sn <= not (resize(h29_s, 11) + m29_l);
            h31_sn <= resize(h30_sn, 12) + f_s(unsigned(s_ldq(8 downto 0)));
            -- the highlight, only on the glass of thick rods; white from the camera
            h27_h <= h26_h; h28_h <= h27_h;
            v_t := "11";                                                      -- z29: whole, a half, a quarter, none: thin rods and the camera dim it
            if x_t(28)(2) = '1' then
                v_t := "00";
            elsif x_t(28)(1) = '1' then
                v_t := "01";
            end if;
            if m28_l(9) = '1' and m28_l(8 downto 7) /= "11" then
                v_t := "11";
            elsif m28_l(9) = '1' and m28_l(6 downto 5) /= "11" then
                v_t := (v_t(1) or v_t(0)) & (v_t(1) or not v_t(0));
            end if;
            case v_t is
                when "00"   => h29_h <= h28_h;
                when "01"   => h29_h <= '0' & h28_h(4 downto 1);
                when "10"   => h29_h <= "00" & h28_h(4 downto 2);
                when others => h29_h <= (others => '0');
            end case;
            v_g := (others => '0');                                           -- z30: the leading takes it in quarters
            v_q := (others => '0');
            if s_sw(0) = '0' or p29_l(3 downto 1) = 7 then
                v_g := h29_h;
            elsif p29_l > 6 then
                v_g := '0' & h29_h(4 downto 1);
            end if;
            if s_sw(0) = '1' and ((p29_l > 10 and p29_l(3 downto 1) /= 7) or (p29_l > 2 and p29_l < 7)) then
                v_q := h29_h(4 downto 2);
            end if;
            h30_h <= v_g + v_q;
            h31_h <= resize(h30_h, 6) + (unsigned(m_wh(30)) & "000");
            h32_h <= h31_h; h33_h <= h32_h; h34_h <= h33_h; h35_h <= h34_h;
            -- z31: the glass; z32: its light and colour less what was summed; z33 .. z35: no more logarithms
            h31_y <= unsigned(s_plq(15 downto 8));
            h31_n <= s_plq(7);
            h31_c <= unsigned(s_plq(6 downto 0));
            v_s   := signed(f_adc("0000" & h31_y & '0', unsigned(resize(h31_sn, 13)), '1'));
            h32_y <= f_c9(v_s);
            v_s   := signed(f_adc("0000" & h31_c & "00", unsigned(resize(h31_sn, 13)), '1'));
            h32_c <= f_c9(v_s);
            h32_n <= h31_n; h33_n <= h32_n; h34_n <= h33_n;
            h33_0 <= h32_y(0);
            h34_v <= unsigned(s_yq(15 downto 5));
            h34_dn <= not (unsigned(s_yq(4 downto 0)) and (4 downto 0 => h33_0));
            h34_c <= unsigned(s_cq(8 downto 0));
            h35_y <= f_adc(h34_v, "111111" & h34_dn, '1');
            h35_c <= signed(h34_n & (h34_c xor (8 downto 0 => h34_n)));
            v_y   := resize(h35_y(10 downto 1), 11) + (h35_h & "0000");
            s_ey  <= v_y(9 downto 0) or (9 downto 0 => v_y(10));
            s_ec  <= h35_c;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The processor. Four clocks an instruction: address of the instruction, instruction, address of the number, number; it is used in the
    -- first clock of the next one, which waits while a multiplication (32 or 30) or a shift (2 a place) runs. Starts over at every field start.
    -- It stands still in its first clock while the engine reads words from its memory (c_hold = '1'; l_rd says that l_adr is taken in this clock).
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

    c_ad(9) <= '1';
    c_ad(8 downto 5) <= unsigned(c_ir(8 downto 5));
    c_ad(4 downto 2) <= unsigned(c_ir(4 downto 2) or (c_xr(4 downto 2) and (4 downto 2 => c_ir(11) and c_ir(10))));
    c_ad(1) <= c_ir(1) or (c_ir(11) and c_xr(1));
    c_ad(0) <= c_ir(0) or (c_ir(10) and c_xr(0));
    c_ng    <= c_ir(13) and not c_ir(15) and not c_ir(14);                -- sub
    c_gr    <= c_hold when c_ph = 0 else '0';
    l_rd    <= c_gr;
    c_ra    <= l_adr when c_gr = '1' else c_ad when c_ph(1) = '1' else c_pc;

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
                when 6      => c_in <= std_logic_vector(c_qq);
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= x"000" & '0' & s_cls;
                when 9      => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 10     => c_in <= s_sw & "000" & x"00";                     -- S11 S10 S9 S8 S7
                when others => c_in <= (others => '-');
            end case;

            c_we <= '0';
            c_ow <= '0';
            c_ex <= '0';
            if s_fld = '1' then
                c_on  <= '1';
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
            -- a multiplication's other number; after "mul" the product's low half is left in it
            if c_ph = 3 and c_ir(15 downto 14) = "01" and c_ir(12) = '0' then
                c_qq <= unsigned(c_a(15 downto 0));
            elsif c_cnt(0) = '1' and c_mu = '1' then
                c_qq <= c_a(0) & c_qq(15 downto 1);
            end if;
        end if;
    end process;

    -- what it hands out (.out name i j: c_ow and c_ir(i) and c_ir(j), i in 8 .. 5, j in 4 .. 0)
    w_x   <= c_ow and c_ir(8) and c_ir(4);
    w_fc  <= c_ow and c_ir(8) and c_ir(1);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x   = '1' then c_xr  <= std_logic_vector(c_a(4 downto 0)); end if;
            if w_fc  = '1' then s_fc  <= unsigned(c_a(12 downto 0)); end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: luma x 11/16 of the range (white 767), [1 2 1] / 4, black / neutral outside the line. Colour comes as Cb and Cr in turns; each is filtered among
    -- its own kind (a pixel, the one two before and the one two after)
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_y  : unsigned(13 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_c  : signed(11 downto 0);
        variable v_t  : signed(9 downto 0);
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
            s_oyf <= v_s(11 downto 2);
            if p_av(C_E + 2) = '0' then                                   -- the first pixel is its own neighbour on the left, as the last is on the right
                s_oy2 <= s_oy0;
            else
                s_oy2 <= s_oy1;
            end if;

            -- colour: C_E, C_E + 2, C_E + 4 -> s_ocf at C_E + 3, s_oc4 the one before it, which is the other kind
            s_oc0 <= s_ec;
            s_oc1 <= s_oc0;
            s_oc2 <= s_oc1;
            s_oc3 <= s_oc2;
            v_t   := s_oc3;
            if s_out.avid = '0' then                                      -- (nothing before the first two)
                v_t := s_oc1;
            end if;
            v_c   := resize(s_ec, 12) + resize(s_oc1 & '0', 12) + resize(v_t, 12);
            s_ocf <= v_c(11 downto 2);
            s_oc4 <= s_ocf;
            if p_av(C_LAT - 1) = '0' then
                s_oc4 <= s_oc0;                                           -- the first pixel's Cr is the second one's
            end if;

            -- C_E + 4 (inside the program U is Cb and V is Cr; the hardware has them the other way round)
            if p_av(C_LAT - 1) = '1' then
                s_out.y <= std_logic_vector(s_oyf + 64);
                if s_x(0) = '0' then                                      -- an even pixel: s_ocf is its Cb
                    s_out.v <= (not s_ocf(9)) & std_logic_vector(s_ocf(8 downto 0));
                    s_out.u <= (not s_oc4(9)) & std_logic_vector(s_oc4(8 downto 0));
                else
                    s_out.u <= (not s_ocf(9)) & std_logic_vector(s_ocf(8 downto 0));
                    s_out.v <= (not s_oc4(9)) & std_logic_vector(s_oc4(8 downto 0));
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
