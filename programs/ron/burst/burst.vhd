-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Burst
-- Author:              czartroniks
--
-- A zoom blur of the live picture in which each colour flies at its own speed: red goes a short way, blue the farthest, so every bright edge opens
-- into a rainbow. The sharp detail of the picture lies on top of the beams.
--
-- The picture is kept in cells of 32 x 32 units (a unit = a pixel of the 1080-line picture): 60 x 34 of them, 45 x 34 on 4 : 3, 8 bits each, in planes:
-- red, green, blue, the plain light, and a spare one. Between two pictures 17 passes move and blur the three colours; a pixel then reads them as smooth
-- surfaces and adds its own detail. At 480i and 576i there is time for one colour a field: they take turns.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch (U / V swapped here: inside, U is Cb and V is Cr), source, field start s_fld, counters
--   p_osc     the built-in picture for S11 = Osc: three smooth travelling waves, clipped into soft coloured lights
--   p_rlv     two rings in block RAM carry picture, avid and syncs to the last stages (p_syn: from there on flip-flops)
--   p_cam     K6: the light fades to the program's own scene (p_own)
--   p_row     where the line is in the rows of cells; the weights down for the line to come
--   p_sum     cells coming in: running sums of 8 x 8 samples
--   p_ctl, p_mac   the cell unit, one small multiplier: sums -> lifted red, green, blue and light, into their planes; blurred planes -> the numbers
--             the surfaces are made of, into r_sa / r_sb, always two rows ahead of the beam
--   p_job, p_pos, p_adr, p_lrp   the blur
--   p_vgo, p_ver, p_hor    the three surfaces: quadratic B-splines down and across
--   p_pix     a pixel: detail + surfaces = red, green, blue, held between 0 and 1; back to light and colour; Keep Scene, Negative
--   p_cpu     a tiny processor for everything that happens once a field. Its program is in this file, in the lines that start
--             with "--|"; the table r_pm below them is made from those lines
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.
--   t4  s4_y, s4_oy        t5  s5_y; s_x = the pixel's number        t6  f_g0: a cell starts
--   C_P        l_y         the picture's light (black 64, white 940), after K6
--   C_P + 3    z_v         the surfaces        C_P + 5  p5_*  red, green, blue        C_P + 7  p7_y  light        C_P + 9  p9_*
--   C_E        s_ey, s_eu, s_ev        C_E + 4 = data_out

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture burst of program_top is

    constant C_P   : natural := 30;            -- the stage of l_y
    constant C_E   : natural := C_P + 10;      -- the picture's last stage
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

    -- a sum of light and surface, held between 0 and 1023
    function f_cl(a : signed(12 downto 0)) return unsigned is
        variable r : unsigned(9 downto 0);
    begin
        r := unsigned(a(9 downto 0));
        if a(12) = '1' then
            r := (others => '0');
        elsif a(11 downto 10) /= "00" then
            r := (others => '1');
        end if;
        return r;
    end function;

    -- a cell's place in a bank: 17 rows x 32 columns in 9 bits; the last row goes where columns 30, 31 of the others would be
    function f_ba(r, c : unsigned(4 downto 0)) return unsigned is
    begin
        if r(4) = '1' then
            return c(3 downto 0) & "1111" & c(4);
        end if;
        return r(3 downto 0) & c;
    end function;

    -- the same for the light's plane: 34 rows x 64 columns in 11 bits
    function f_la(r, c : unsigned(5 downto 0)) return unsigned is
    begin
        if r(5) = '1' then
            return c(5 downto 1) & "1111" & r(0) & c(0);
        end if;
        return r(4 downto 0) & c;
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r8  is array (0 to 2047) of std_logic_vector(7 downto 0);
    type t_r16 is array (0 to 255)  of std_logic_vector(15 downto 0);
    constant C_PMA : natural := 9;                                                       -- the processor's memory: 2 ** C_PMA words
    type t_pm  is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    -- places 192 .. 223 of r_ca: the lift of the lights by the largest of a cell's three colours m (219 = 1): 149 (3.3 m^3 + .03 - 1),
    -- value (10 bits) and slope (6 bits, halves a step of m) of 32 stretches
    function f_lift return t_r16 is
        variable r : t_r16 := (others => (others => '0'));
        variable a, b, m : real;
        variable v, s : integer;
    begin
        for i in 0 to 31 loop
            m := real(8 * i) / 219.0;
            if m > 1.0 then m := 1.0; end if;
            a := 149.0 * (3.3 * m * m * m - 0.97);
            m := real(8 * i + 8) / 219.0;
            if m > 1.0 then m := 1.0; end if;
            b := 149.0 * (3.3 * m * m * m - 0.97);
            v := integer(a);
            s := integer((b - a) / 4.0);
            r(192 + i) := std_logic_vector(to_signed(v, 10)) & std_logic_vector(to_unsigned(s, 6));
        end loop;
        return r;
    end function;

    signal r_b0, r_b1, r_b2, r_b3 : t_r8 := (others => (others => '0'));   -- four planes, a bank for even / odd row and even / odd column each
    signal r_li : t_r8  := (others => (others => '0'));                    -- the plain light
    signal r_lv : t_r16 := (others => (others => '0'));                    -- the live picture: light, avid, syncs
    signal r_lc : t_r16 := (others => (others => '0'));                    -- its colour
    signal r_ca : t_r16 := f_lift;                                         -- a cell row's running sums; the lift
    signal r_sa, r_sb : t_r16 := (others => (others => '0'));              -- the surfaces: four rows of cells

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536;  mulq m: a = a x m / 32768 (a >= 0);  shr n;  jmp, jn (a < 0), jp (a >= 0);
    --   <name an input, >name an output;  m[x]: the index register's five bits are or-ed into the address, [b] only bit 0, [c] only bit 1
    --
    --| .in  k 0                 ; K1 .. K6, -, P12, 32 a count
    --| .in  wb 8                ; 1 while the blur runs
    --| .in  sw 9                ; bit 0: S7, bit 1: S9
    --| .in  cls 10              ; bit 1: the 4 : 3 sizes, sign: S9
    --| .in  ft 11               ; sixtieths of a second in a field: 1 or 2
    --| .in  ra 12               ; how far the centre's two clocks go in it (65536 a turn)
    --| .in  rb 13
    --| .out x 8 4
    --| .out nc 8 2
    --| .out fc 8 1
    --| .out gw 8 0
    --| .out cf 7 4
    --| .out ck 7 3
    --| .out rdy 7 2
    --| .out ts 7 1
    --| .out lx 7 0
    --| .out ly 6 4
    --|
    --| start:  ld   fc                  ; time in sixtieths of a second
    --|         add  <ft
    --|         st   fc
    --|         st   >fc
    --|
    --| ; knobs: a held one (h) follows once it is 4 or more counts away; what is used (e) glides after it. In the same turns the unit's factors, with last
    --| ; field's numbers: the four of the colour matrix with K6, three of what is taken off as grey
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
    --|         ld   e+5
    --|         mulq cc[x]
    --|         st   cv[x]
    --|         ld   xf
    --|         mulq kc[x]
    --|         st   ko[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   hold
    --|         ld   c64
    --|         st   cv
    --|
    --| ; (32768 = 1) p2 = P12 squared, aa = .9 p2 + .05 P12, kl = K3, and .75 P12^8 of what that leaves (which only counts from 70 % of P12 on)
    --|         ld   e+7
    --|         mulq e+7
    --|         st   p2
    --|         mulq c09
    --|         st   aa
    --|         ld   e+7
    --|         mulq c005
    --|         add  aa
    --|         st   aa
    --|         ld   p2
    --|         mulq p2
    --|         st   kl
    --|         mulq kl
    --|         mulq c075
    --|         st   kl
    --|         ld   c7fff
    --|         sub  kl
    --|         mulq e+2
    --|         add  kl
    --|         st   kl
    --|         shr  7
    --|         st   kl8
    --|
    --| ; nw = (1 - 8 P12) squared, down to 0 at an eighth: how much of the live picture is left; w = 1 - nw
    --|         ld   c4095
    --|         sub  e+7
    --|         jp   w1
    --|         ld   zero
    --| w1:     st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         mulq t
    --|         st   nw
    --|         ld   c7fff
    --|         sub  nw
    --|         st   w
    --|
    --| ; the live light's share: ko = 94 w (1 - K2), gw = that and 75 nw
    --|         ld   c7fff
    --|         sub  e+1
    --|         mulq w
    --|         mulq c95
    --|         st   ko
    --|         ld   nw
    --|         mulq c76
    --|         add  ko
    --|         st   >gw
    --| ; colour: a1 = 64 w (1 + 1.1 K5) (1 + .45 p2) 1.06; xf = 32 times what of it is taken off as grey
    --|         ld   e+4
    --|         mulq c275
    --|         add  c8192
    --|         st   t
    --|         ld   p2
    --|         mulq c119
    --|         add  c265
    --|         mulq t
    --|         mulq w
    --|         st   t
    --|         shr  5
    --|         st   ko+4
    --|         ld   w
    --|         shr  4
    --|         st   u
    --|         ld   t
    --|         sub  u
    --|         st   xf
    --| ; the live colour's share: 124 K6 nw; 105 K6 where S8 keeps the scene; the light's 1 - K6
    --|         ld   e+5
    --|         mulq nw
    --|         mulq c124
    --|         st   >cf
    --|         ld   e+5
    --|         mulq c105
    --|         st   >ck
    --|         ld   c7fff
    --|         sub  h+5
    --|         add  c256
    --|         st   >nc
    --|
    --| ; the own scene's four lights (s = 11 .. 8) and the centre: all ride on two clocks, of which every light takes one across and one down, forwards
    --| ; or backwards; after four such changes they are the plain clocks again, and those are the centre's
    --|         ld   ph
    --|         add  <ra
    --|         st   ph
    --|         st   an
    --|         ld   ph+1
    --|         add  <rb
    --|         st   ph+1
    --|         st   an+1
    --|         ld   c11
    --|         st   s
    --| nl:     ld   an+1
    --|         add  k1
    --|         st   t
    --|         ld   k0
    --|         sub  an
    --|         st   an+1
    --|         ld   t
    --|         st   an
    --| ; sines of an, an + 1 (65536 = a turn): p = 4 x (1 - |x|), then p (.774 + .225 |p|)
    --| si:     ld   one
    --| si1:    st   xv
    --|         st   >x
    --|         ld   an[b]
    --|         jn   si2
    --|         ld   c7fff
    --|         sub  an[b]
    --|         jmp  si3
    --| si2:    sub  cmin
    --| si3:    mulq an[b]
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
    --|         st   sn[b]
    --|         ld   xv
    --|         sub  one
    --|         jp   si1
    --|         ld   s
    --|         st   >x
    --|         sub  c8
    --|         jn   se
    --| ; a light, 1024 a cell: across 29.5 (SD: 22) + 19.8 sine, down 15.49 + 8.78 sine
    --|         ld   <cls
    --|         st   >x
    --|         ld   cax
    --|         mulq sn
    --|         add  cxo[c]
    --|         st   >lx
    --|         ld   cay
    --|         mulq sn+1
    --|         add  cyo
    --|         st   >ly
    --|         ld   s
    --|         sub  one
    --|         st   s
    --|         sub  c8
    --|         jp   nl
    --| ; the centre: the same with the sines x K4
    --|         ld   e+3
    --|         mulq cax
    --|         mulq sn
    --|         add  cxo[c]
    --|         st   cx
    --|         ld   e+3
    --|         mulq cay
    --|         mulq sn+1
    --|         add  cyo
    --|         st   cy
    --| ; the bend's table: 32 i y, y = 1 / d (8192 = 1), d = 1 - k + k i / 16, k = .63 kl; i = 32 .. 0; one step of Newton's a place. dn = - d (16384 = 1)
    --|         ld   kl
    --|         mulq cm63
    --|         st   u
    --|         shr  5
    --|         st   dk
    --|         ld   u
    --|         shr  1
    --|         sub  c16384
    --|         st   dn
    --|         ld   kl
    --|         mulq cy1
    --|         add  c8192
    --|         st   y
    --|         ld   c7fff
    --|         st   n
    --|         ld   c32
    --| tb:     st   xv
    --|         st   >x
    --|         ld   y                   ; y (2 - y d)
    --|         mulq dn
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         add  c7fff
    --|         st   t
    --|         ld   y
    --|         mulq t
    --|         st   y
    --|         add  y
    --|         st   y
    --|         mulq n
    --|         add  one
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   vn
    --|         ld   vo
    --|         sub  vn
    --|         shr  7
    --|         st   >ts
    --|         ld   vn
    --|         st   vo
    --|         add  vn
    --|         st   bt[x]
    --|         ld   n
    --|         sub  c1024
    --|         st   n
    --|         ld   dn
    --|         sub  dk
    --|         st   dn
    --|         ld   xv
    --|         sub  one
    --|         jp   tb
    --|         st   >rdy
    --|
    --| ; the walk's numbers for the next field, once it is over: eight ways l: 1 .. 5 = q / 32 .. q / 2 (q = 1 - sp, sp = .62 K1), 6 = sp, 0 = sp / 2,
    --| ; 7 = - q / 4 (for red's fourth with S7); .12 less for 6 and 0 with S7; all backwards with S9
    --| wa:     ld   <wb
    --|         sub  one
    --|         jp   wa
    --|         ld   <sw
    --|         st   >x
    --|         ld   e
    --|         mulq sps[c]
    --|         st   sp
    --|         sub  b0[x]
    --|         st   l+6
    --|         ld   sp
    --|         shr  1
    --|         sub  b0[x]
    --|         st   l
    --|         ld   on[c]
    --|         sub  sp
    --|         shr  1
    --|         st   l+5
    --|         shr  1
    --|         st   l+4
    --|         shr  1
    --|         st   l+3
    --|         shr  1
    --|         st   l+2
    --|         shr  1
    --|         st   l+1
    --|         ld   zero
    --|         sub  l+4
    --|         st   l+7
    --| ; lam = aa (la + lb aa): half of what l is multiplied by in the exponent; om = the turn
    --|         ld   aa
    --|         mulq lb[x]
    --|         add  la[x]
    --|         st   t
    --|         ld   aa
    --|         mulq t
    --|         st   lam
    --|         ld   aa
    --|         mulq oc[b]
    --|         st   om
    --| ; the sets, s = 7 .. 0: ee = e^(- 2 lam l), the turn, their sines
    --|         ld   c7
    --| ne:     st   s
    --|         st   >x
    --|         ld   lam
    --|         mulq l[x]
    --|         shr  3
    --|         st   t
    --|         ld   ce1
    --|         sub  t
    --|         st   u
    --|         mulq u
    --|         st   u
    --|         mulq u
    --|         st   u
    --|         mulq u
    --|         st   u
    --|         mulq u
    --|         mulq ce2
    --|         st   ee
    --|         ld   om
    --|         mulq l[x]
    --|         st   an
    --|         add  c16384
    --|         st   an+1
    --|         jmp  si
    --| ; set s: a = ee cos, b = ee sin (16384 = 1), start = c - (a, b) c (256 a cell)
    --| se:     ld   ee
    --|         mulq sn+1
    --|         st   sa[x]
    --|         ld   ee
    --|         mulq sn
    --|         st   sb[x]
    --|         ld   c16384
    --|         sub  sa[x]
    --|         st   u
    --|         ld   cx
    --|         mul  u
    --|         st   t
    --|         ld   cy
    --|         mul  sb[x]
    --|         st   v
    --|         ld   t
    --|         sub  v
    --|         st   sx[x]
    --|         ld   cy
    --|         mul  u
    --|         st   t
    --|         ld   cx
    --|         mul  sb[x]
    --|         add  t
    --|         st   sy[x]
    --|         ld   s
    --|         sub  one
    --|         jp   ne
    --| halt:   jmp  halt
    --| .data
    --| ; single numbers
    --| one:    1
    --| mone:   -1
    --| cmin:   -32768
    --| c7:     7
    --| c8:     8
    --| c11:    11
    --| c32:    32
    --| c1024:  1024
    --| c4095:  4095
    --| c8192:  8192
    --| c16384: 16384
    --| c005:   1638
    --| c09:    29491
    --| c075:   24576
    --| c275:   9011
    --| c119:   4092
    --| c265:   9093
    --| cm63:   -20644
    --| cy1:    -3174
    --| c225:   7373
    --| c774:   25362
    --| cax:    20275
    --| cay:    8986
    --| cyo:    15859
    --| ce1:    31642
    --| ce2:    28712
    --| fc:     0
    --| xf:     0
    --| aa:     0
    --| kl:     0
    --| xv:     0
    --| ; one place, two uses, one after the other
    --| n:
    --| lam:    0
    --| vn:
    --| sp:
    --| om:     0
    --| vo:
    --| v:      0
    --| cx:     0
    --| cy:     0
    --| .align 8
    --| h:      32767, 6553, 13107, 9830, 0, 32767, 0, 22937
    --| e:      32767, 6553, 13107, 9830, 0, 32767, 0, 22937
    --| ; the matrix's factors and the greys' x 32; in the places no factor needs: other numbers
    --| cc:     0, 88, 111, 21, 45
    --| c64:    64
    --| c76:    76
    --| c95:    95
    --| kc:     0, 306, 601, 117
    --| c105:   105
    --| c124:   124
    --| c128:   128
    --| c256:   256
    --| la:     14720, 5460, 19800, 5460
    --| lb:     11080, 1346, -6015, 1346
    --| zero:
    --| b0:     0, 3932, 0, -3932
    --| ; (.62, 1 and both less than 0)
    --| sps:    20316
    --| c7fff:
    --| on:     32767, -20316, -32767
    --| cxo:    30208
    --| k0:     25000
    --| cxs:    22528
    --| k1:     30500
    --| oc:     0, 20861
    --| an:     0, 0
    --| sn:     0, 0
    --| ph:     27119, 9362
    --| .org 432
    --| ; from here on others read too: the factors of the unit's products (t, u and kl8 stand where no product is),
    --| cv:     64, 88, 111, 21, 45
    --| t:      0
    --| u:      0
    --| kl8:    100
    --| ; (the last three: numbers of the processor's own once the knobs are done, one place for several, one after the other)
    --| ko:     70, 0, 0, 0, 64
    --| p2:
    --| dk:
    --| s:      64
    --| nw:
    --| dn:     64
    --| w:
    --| y:
    --| ee:     0
    --| ; the walk's eight sets (the ways l stand in the last column until they are used),
    --| sa:     16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384
    --| sb:     0, 0, 0, 0, 0, 0, 0, 0
    --| sx:     0, 0, 0, 0, 0, 0, 0, 0
    --| l:
    --| sy:     0, 0, 0, 0, 0, 0, 0, 0
    --| ; the bend's table
    --| bt:     0
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"0162",  -- 000 start  ld   fc                  ; time in sixtieths of a second
        x"120B",  -- 001        add  <ft
        x"8162",  -- 002        st   fc
        x"8302",  -- 003        st   >fc
        x"014B",  -- 004        ld   c7
        x"8166",  -- 005 hold   st   xv
        x"8310",  -- 006        st   >x
        x"0E00",  -- 007        ld   <k[x]
        x"3D70",  -- 008        sub  h[x]
        x"318E",  -- 009        sub  c128
        x"E00D",  -- 010        jp   ho1
        x"118F",  -- 011        add  c256
        x"E00F",  -- 012        jp   ho2
        x"0E00",  -- 013 ho1    ld   <k[x]
        x"8D70",  -- 014        st   h[x]
        x"0D70",  -- 015 ho2    ld   h[x]
        x"3D78",  -- 016        sub  e[x]
        x"5006",  -- 017        shr  3
        x"1D78",  -- 018        add  e[x]
        x"8D78",  -- 019        st   e[x]
        x"017D",  -- 020        ld   e+5
        x"6D80",  -- 021        mulq cc[x]
        x"8DB0",  -- 022        st   cv[x]
        x"0163",  -- 023        ld   xf
        x"6D88",  -- 024        mulq kc[x]
        x"8DB8",  -- 025        st   ko[x]
        x"0166",  -- 026        ld   xv
        x"3148",  -- 027        sub  one
        x"E005",  -- 028        jp   hold
        x"0185",  -- 029        ld   c64
        x"81B0",  -- 030        st   cv
        x"017F",  -- 031        ld   e+7
        x"617F",  -- 032        mulq e+7
        x"81BD",  -- 033        st   p2
        x"6154",  -- 034        mulq c09
        x"8164",  -- 035        st   aa
        x"017F",  -- 036        ld   e+7
        x"6153",  -- 037        mulq c005
        x"1164",  -- 038        add  aa
        x"8164",  -- 039        st   aa
        x"01BD",  -- 040        ld   p2
        x"61BD",  -- 041        mulq p2
        x"8165",  -- 042        st   kl
        x"6165",  -- 043        mulq kl
        x"6155",  -- 044        mulq c075
        x"8165",  -- 045        st   kl
        x"019D",  -- 046        ld   c7fff
        x"3165",  -- 047        sub  kl
        x"617A",  -- 048        mulq e+2
        x"1165",  -- 049        add  kl
        x"8165",  -- 050        st   kl
        x"500E",  -- 051        shr  7
        x"81B7",  -- 052        st   kl8
        x"0150",  -- 053        ld   c4095
        x"317F",  -- 054        sub  e+7
        x"E039",  -- 055        jp   w1
        x"0198",  -- 056        ld   zero
        x"81B5",  -- 057 w1     st   t
        x"11B5",  -- 058        add  t
        x"81B5",  -- 059        st   t
        x"11B5",  -- 060        add  t
        x"81B5",  -- 061        st   t
        x"11B5",  -- 062        add  t
        x"81B5",  -- 063        st   t
        x"61B5",  -- 064        mulq t
        x"81BE",  -- 065        st   nw
        x"019D",  -- 066        ld   c7fff
        x"31BE",  -- 067        sub  nw
        x"81BF",  -- 068        st   w
        x"019D",  -- 069        ld   c7fff
        x"3179",  -- 070        sub  e+1
        x"61BF",  -- 071        mulq w
        x"6187",  -- 072        mulq c95
        x"81B8",  -- 073        st   ko
        x"01BE",  -- 074        ld   nw
        x"6186",  -- 075        mulq c76
        x"11B8",  -- 076        add  ko
        x"8301",  -- 077        st   >gw
        x"017C",  -- 078        ld   e+4
        x"6156",  -- 079        mulq c275
        x"1151",  -- 080        add  c8192
        x"81B5",  -- 081        st   t
        x"01BD",  -- 082        ld   p2
        x"6157",  -- 083        mulq c119
        x"1158",  -- 084        add  c265
        x"61B5",  -- 085        mulq t
        x"61BF",  -- 086        mulq w
        x"81B5",  -- 087        st   t
        x"500A",  -- 088        shr  5
        x"81BC",  -- 089        st   ko+4
        x"01BF",  -- 090        ld   w
        x"5008",  -- 091        shr  4
        x"81B6",  -- 092        st   u
        x"01B5",  -- 093        ld   t
        x"31B6",  -- 094        sub  u
        x"8163",  -- 095        st   xf
        x"017D",  -- 096        ld   e+5
        x"61BE",  -- 097        mulq nw
        x"618D",  -- 098        mulq c124
        x"8290",  -- 099        st   >cf
        x"017D",  -- 100        ld   e+5
        x"618C",  -- 101        mulq c105
        x"8288",  -- 102        st   >ck
        x"019D",  -- 103        ld   c7fff
        x"3175",  -- 104        sub  h+5
        x"118F",  -- 105        add  c256
        x"8304",  -- 106        st   >nc
        x"01AA",  -- 107        ld   ph
        x"120C",  -- 108        add  <ra
        x"81AA",  -- 109        st   ph
        x"81A6",  -- 110        st   an
        x"01AB",  -- 111        ld   ph+1
        x"120D",  -- 112        add  <rb
        x"81AB",  -- 113        st   ph+1
        x"81A7",  -- 114        st   an+1
        x"014D",  -- 115        ld   c11
        x"81BD",  -- 116        st   s
        x"01A7",  -- 117 nl     ld   an+1
        x"11A3",  -- 118        add  k1
        x"81B5",  -- 119        st   t
        x"01A1",  -- 120        ld   k0
        x"31A6",  -- 121        sub  an
        x"81A7",  -- 122        st   an+1
        x"01B5",  -- 123        ld   t
        x"81A6",  -- 124        st   an
        x"0148",  -- 125 si     ld   one
        x"8166",  -- 126 si1    st   xv
        x"8310",  -- 127        st   >x
        x"05A6",  -- 128        ld   an[b]
        x"D085",  -- 129        jn   si2
        x"019D",  -- 130        ld   c7fff
        x"35A6",  -- 131        sub  an[b]
        x"C086",  -- 132        jmp  si3
        x"314A",  -- 133 si2    sub  cmin
        x"65A6",  -- 134 si3    mulq an[b]
        x"81B5",  -- 135        st   t
        x"11B5",  -- 136        add  t
        x"81B5",  -- 137        st   t
        x"11B5",  -- 138        add  t
        x"81B5",  -- 139        st   t
        x"E08F",  -- 140        jp   si4
        x"0149",  -- 141        ld   mone
        x"31B5",  -- 142        sub  t
        x"615B",  -- 143 si4    mulq c225
        x"115C",  -- 144        add  c774
        x"61B5",  -- 145        mulq t
        x"85A8",  -- 146        st   sn[b]
        x"0166",  -- 147        ld   xv
        x"3148",  -- 148        sub  one
        x"E07E",  -- 149        jp   si1
        x"01BD",  -- 150        ld   s
        x"8310",  -- 151        st   >x
        x"314C",  -- 152        sub  c8
        x"D12B",  -- 153        jn   se
        x"020A",  -- 154        ld   <cls
        x"8310",  -- 155        st   >x
        x"015D",  -- 156        ld   cax
        x"61A8",  -- 157        mulq sn
        x"19A0",  -- 158        add  cxo[c]
        x"8281",  -- 159        st   >lx
        x"015E",  -- 160        ld   cay
        x"61A9",  -- 161        mulq sn+1
        x"115F",  -- 162        add  cyo
        x"8250",  -- 163        st   >ly
        x"01BD",  -- 164        ld   s
        x"3148",  -- 165        sub  one
        x"81BD",  -- 166        st   s
        x"314C",  -- 167        sub  c8
        x"E075",  -- 168        jp   nl
        x"017B",  -- 169        ld   e+3
        x"615D",  -- 170        mulq cax
        x"61A8",  -- 171        mulq sn
        x"19A0",  -- 172        add  cxo[c]
        x"816A",  -- 173        st   cx
        x"017B",  -- 174        ld   e+3
        x"615E",  -- 175        mulq cay
        x"61A9",  -- 176        mulq sn+1
        x"115F",  -- 177        add  cyo
        x"816B",  -- 178        st   cy
        x"0165",  -- 179        ld   kl
        x"6159",  -- 180        mulq cm63
        x"81B6",  -- 181        st   u
        x"500A",  -- 182        shr  5
        x"81BD",  -- 183        st   dk
        x"01B6",  -- 184        ld   u
        x"5002",  -- 185        shr  1
        x"3152",  -- 186        sub  c16384
        x"81BE",  -- 187        st   dn
        x"0165",  -- 188        ld   kl
        x"615A",  -- 189        mulq cy1
        x"1151",  -- 190        add  c8192
        x"81BF",  -- 191        st   y
        x"019D",  -- 192        ld   c7fff
        x"8167",  -- 193        st   n
        x"014E",  -- 194        ld   c32
        x"8166",  -- 195 tb     st   xv
        x"8310",  -- 196        st   >x
        x"01BF",  -- 197        ld   y                   ; y (2 - y d)
        x"61BE",  -- 198        mulq dn
        x"81B5",  -- 199        st   t
        x"11B5",  -- 200        add  t
        x"81B5",  -- 201        st   t
        x"11B5",  -- 202        add  t
        x"119D",  -- 203        add  c7fff
        x"81B5",  -- 204        st   t
        x"01BF",  -- 205        ld   y
        x"61B5",  -- 206        mulq t
        x"81BF",  -- 207        st   y
        x"11BF",  -- 208        add  y
        x"81BF",  -- 209        st   y
        x"6167",  -- 210        mulq n
        x"1148",  -- 211        add  one
        x"81B5",  -- 212        st   t
        x"11B5",  -- 213        add  t
        x"81B5",  -- 214        st   t
        x"11B5",  -- 215        add  t
        x"8168",  -- 216        st   vn
        x"0169",  -- 217        ld   vo
        x"3168",  -- 218        sub  vn
        x"500E",  -- 219        shr  7
        x"8282",  -- 220        st   >ts
        x"0168",  -- 221        ld   vn
        x"8169",  -- 222        st   vo
        x"1168",  -- 223        add  vn
        x"8DE0",  -- 224        st   bt[x]
        x"0167",  -- 225        ld   n
        x"314F",  -- 226        sub  c1024
        x"8167",  -- 227        st   n
        x"01BE",  -- 228        ld   dn
        x"31BD",  -- 229        sub  dk
        x"81BE",  -- 230        st   dn
        x"0166",  -- 231        ld   xv
        x"3148",  -- 232        sub  one
        x"E0C3",  -- 233        jp   tb
        x"8284",  -- 234        st   >rdy
        x"0208",  -- 235 wa     ld   <wb
        x"3148",  -- 236        sub  one
        x"E0EB",  -- 237        jp   wa
        x"0209",  -- 238        ld   <sw
        x"8310",  -- 239        st   >x
        x"0178",  -- 240        ld   e
        x"699C",  -- 241        mulq sps[c]
        x"8168",  -- 242        st   sp
        x"3D98",  -- 243        sub  b0[x]
        x"81DE",  -- 244        st   l+6
        x"0168",  -- 245        ld   sp
        x"5002",  -- 246        shr  1
        x"3D98",  -- 247        sub  b0[x]
        x"81D8",  -- 248        st   l
        x"099D",  -- 249        ld   on[c]
        x"3168",  -- 250        sub  sp
        x"5002",  -- 251        shr  1
        x"81DD",  -- 252        st   l+5
        x"5002",  -- 253        shr  1
        x"81DC",  -- 254        st   l+4
        x"5002",  -- 255        shr  1
        x"81DB",  -- 256        st   l+3
        x"5002",  -- 257        shr  1
        x"81DA",  -- 258        st   l+2
        x"5002",  -- 259        shr  1
        x"81D9",  -- 260        st   l+1
        x"0198",  -- 261        ld   zero
        x"31DC",  -- 262        sub  l+4
        x"81DF",  -- 263        st   l+7
        x"0164",  -- 264        ld   aa
        x"6D94",  -- 265        mulq lb[x]
        x"1D90",  -- 266        add  la[x]
        x"81B5",  -- 267        st   t
        x"0164",  -- 268        ld   aa
        x"61B5",  -- 269        mulq t
        x"8167",  -- 270        st   lam
        x"0164",  -- 271        ld   aa
        x"65A4",  -- 272        mulq oc[b]
        x"8168",  -- 273        st   om
        x"014B",  -- 274        ld   c7
        x"81BD",  -- 275 ne     st   s
        x"8310",  -- 276        st   >x
        x"0167",  -- 277        ld   lam
        x"6DD8",  -- 278        mulq l[x]
        x"5006",  -- 279        shr  3
        x"81B5",  -- 280        st   t
        x"0160",  -- 281        ld   ce1
        x"31B5",  -- 282        sub  t
        x"81B6",  -- 283        st   u
        x"61B6",  -- 284        mulq u
        x"81B6",  -- 285        st   u
        x"61B6",  -- 286        mulq u
        x"81B6",  -- 287        st   u
        x"61B6",  -- 288        mulq u
        x"81B6",  -- 289        st   u
        x"61B6",  -- 290        mulq u
        x"6161",  -- 291        mulq ce2
        x"81BF",  -- 292        st   ee
        x"0168",  -- 293        ld   om
        x"6DD8",  -- 294        mulq l[x]
        x"81A6",  -- 295        st   an
        x"1152",  -- 296        add  c16384
        x"81A7",  -- 297        st   an+1
        x"C07D",  -- 298        jmp  si
        x"01BF",  -- 299 se     ld   ee
        x"61A9",  -- 300        mulq sn+1
        x"8DC0",  -- 301        st   sa[x]
        x"01BF",  -- 302        ld   ee
        x"61A8",  -- 303        mulq sn
        x"8DC8",  -- 304        st   sb[x]
        x"0152",  -- 305        ld   c16384
        x"3DC0",  -- 306        sub  sa[x]
        x"81B6",  -- 307        st   u
        x"016A",  -- 308        ld   cx
        x"41B6",  -- 309        mul  u
        x"81B5",  -- 310        st   t
        x"016B",  -- 311        ld   cy
        x"4DC8",  -- 312        mul  sb[x]
        x"8169",  -- 313        st   v
        x"01B5",  -- 314        ld   t
        x"3169",  -- 315        sub  v
        x"8DD0",  -- 316        st   sx[x]
        x"016B",  -- 317        ld   cy
        x"41B6",  -- 318        mul  u
        x"81B5",  -- 319        st   t
        x"016A",  -- 320        ld   cx
        x"4DC8",  -- 321        mul  sb[x]
        x"11B5",  -- 322        add  t
        x"8DD8",  -- 323        st   sy[x]
        x"01BD",  -- 324        ld   s
        x"3148",  -- 325        sub  one
        x"E113",  -- 326        jp   ne
        x"C147",  -- 327 halt   jmp  halt
        x"0001",  -- 328 one    1
        x"FFFF",  -- 329 mone   -1
        x"8000",  -- 330 cmin   -32768
        x"0007",  -- 331 c7     7
        x"0008",  -- 332 c8     8
        x"000B",  -- 333 c11    11
        x"0020",  -- 334 c32    32
        x"0400",  -- 335 c1024  1024
        x"0FFF",  -- 336 c4095  4095
        x"2000",  -- 337 c8192  8192
        x"4000",  -- 338 c16384 16384
        x"0666",  -- 339 c005   1638
        x"7333",  -- 340 c09    29491
        x"6000",  -- 341 c075   24576
        x"2333",  -- 342 c275   9011
        x"0FFC",  -- 343 c119   4092
        x"2385",  -- 344 c265   9093
        x"AF5C",  -- 345 cm63   -20644
        x"F39A",  -- 346 cy1    -3174
        x"1CCD",  -- 347 c225   7373
        x"6312",  -- 348 c774   25362
        x"4F33",  -- 349 cax    20275
        x"231A",  -- 350 cay    8986
        x"3DF3",  -- 351 cyo    15859
        x"7B9A",  -- 352 ce1    31642
        x"7028",  -- 353 ce2    28712
        x"0000",  -- 354 fc     0
        x"0000",  -- 355 xf     0
        x"0000",  -- 356 aa     0
        x"0000",  -- 357 kl     0
        x"0000",  -- 358 xv     0
        x"0000",  -- 359 n,lam  0
        x"0000",  -- 360 vn,sp,om 0
        x"0000",  -- 361 vo,v   0
        x"0000",  -- 362 cx     0
        x"0000",  -- 363 cy     0
        x"0000",  -- 364
        x"0000",  -- 365
        x"0000",  -- 366
        x"0000",  -- 367
        x"7FFF",  -- 368 h      32767, 6553, 13107, 9830, 0, 32767, 0, 22937
        x"1999",  -- 369        32767, 6553, 13107, 9830, 0, 32767, 0, 22937
        x"3333",  -- 370        32767, 6553, 13107, 9830, 0, 32767, 0, 22937
        x"2666",  -- 371        32767, 6553, 13107, 9830, 0, 32767, 0, 22937
        x"0000",  -- 372        32767, 6553, 13107, 9830, 0, 32767, 0, 22937
        x"7FFF",  -- 373        32767, 6553, 13107, 9830, 0, 32767, 0, 22937
        x"0000",  -- 374        32767, 6553, 13107, 9830, 0, 32767, 0, 22937
        x"5999",  -- 375        32767, 6553, 13107, 9830, 0, 32767, 0, 22937
        x"7FFF",  -- 376 e      32767, 6553, 13107, 9830, 0, 32767, 0, 22937
        x"1999",  -- 377        32767, 6553, 13107, 9830, 0, 32767, 0, 22937
        x"3333",  -- 378        32767, 6553, 13107, 9830, 0, 32767, 0, 22937
        x"2666",  -- 379        32767, 6553, 13107, 9830, 0, 32767, 0, 22937
        x"0000",  -- 380        32767, 6553, 13107, 9830, 0, 32767, 0, 22937
        x"7FFF",  -- 381        32767, 6553, 13107, 9830, 0, 32767, 0, 22937
        x"0000",  -- 382        32767, 6553, 13107, 9830, 0, 32767, 0, 22937
        x"5999",  -- 383        32767, 6553, 13107, 9830, 0, 32767, 0, 22937
        x"0000",  -- 384 cc     0, 88, 111, 21, 45
        x"0058",  -- 385        0, 88, 111, 21, 45
        x"006F",  -- 386        0, 88, 111, 21, 45
        x"0015",  -- 387        0, 88, 111, 21, 45
        x"002D",  -- 388        0, 88, 111, 21, 45
        x"0040",  -- 389 c64    64
        x"004C",  -- 390 c76    76
        x"005F",  -- 391 c95    95
        x"0000",  -- 392 kc     0, 306, 601, 117
        x"0132",  -- 393        0, 306, 601, 117
        x"0259",  -- 394        0, 306, 601, 117
        x"0075",  -- 395        0, 306, 601, 117
        x"0069",  -- 396 c105   105
        x"007C",  -- 397 c124   124
        x"0080",  -- 398 c128   128
        x"0100",  -- 399 c256   256
        x"3980",  -- 400 la     14720, 5460, 19800, 5460
        x"1554",  -- 401        14720, 5460, 19800, 5460
        x"4D58",  -- 402        14720, 5460, 19800, 5460
        x"1554",  -- 403        14720, 5460, 19800, 5460
        x"2B48",  -- 404 lb     11080, 1346, -6015, 1346
        x"0542",  -- 405        11080, 1346, -6015, 1346
        x"E881",  -- 406        11080, 1346, -6015, 1346
        x"0542",  -- 407        11080, 1346, -6015, 1346
        x"0000",  -- 408 zero,b0 0, 3932, 0, -3932
        x"0F5C",  -- 409        0, 3932, 0, -3932
        x"0000",  -- 410        0, 3932, 0, -3932
        x"F0A4",  -- 411        0, 3932, 0, -3932
        x"4F5C",  -- 412 sps    20316
        x"7FFF",  -- 413 c7fff,on 32767, -20316, -32767
        x"B0A4",  -- 414        32767, -20316, -32767
        x"8001",  -- 415        32767, -20316, -32767
        x"7600",  -- 416 cxo    30208
        x"61A8",  -- 417 k0     25000
        x"5800",  -- 418 cxs    22528
        x"7724",  -- 419 k1     30500
        x"0000",  -- 420 oc     0, 20861
        x"517D",  -- 421        0, 20861
        x"0000",  -- 422 an     0, 0
        x"0000",  -- 423        0, 0
        x"0000",  -- 424 sn     0, 0
        x"0000",  -- 425        0, 0
        x"69EF",  -- 426 ph     27119, 9362
        x"2492",  -- 427        27119, 9362
        x"0000",  -- 428
        x"0000",  -- 429
        x"0000",  -- 430
        x"0000",  -- 431
        x"0040",  -- 432 cv     64, 88, 111, 21, 45
        x"0058",  -- 433        64, 88, 111, 21, 45
        x"006F",  -- 434        64, 88, 111, 21, 45
        x"0015",  -- 435        64, 88, 111, 21, 45
        x"002D",  -- 436        64, 88, 111, 21, 45
        x"0000",  -- 437 t      0
        x"0000",  -- 438 u      0
        x"0064",  -- 439 kl8    100
        x"0046",  -- 440 ko     70, 0, 0, 0, 64
        x"0000",  -- 441        70, 0, 0, 0, 64
        x"0000",  -- 442        70, 0, 0, 0, 64
        x"0000",  -- 443        70, 0, 0, 0, 64
        x"0040",  -- 444        70, 0, 0, 0, 64
        x"0040",  -- 445 p2,dk,s 64
        x"0040",  -- 446 nw,dn  64
        x"0000",  -- 447 w,y,ee 0
        x"4000",  -- 448 sa     16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384
        x"4000",  -- 449        16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384
        x"4000",  -- 450        16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384
        x"4000",  -- 451        16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384
        x"4000",  -- 452        16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384
        x"4000",  -- 453        16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384
        x"4000",  -- 454        16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384
        x"4000",  -- 455        16384, 16384, 16384, 16384, 16384, 16384, 16384, 16384
        x"0000",  -- 456 sb     0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 457        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 458        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 459        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 460        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 461        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 462        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 463        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 464 sx     0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 465        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 466        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 467        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 468        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 469        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 470        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 471        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 472 l,sy   0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 473        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 474        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 475        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 476        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 477        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 478        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 479        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 480 bt     0
        others => x"0000"
        -- >>>
    );
    ---------------------------------------------------------------------------

    signal s_q00, s_q01, s_q10, s_q11, s_liq : std_logic_vector(7 downto 0) := (others => '0');
    signal s_lvq, s_lcq, s_caq, s_saq, s_sbq, s_pmq : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_b0 : signal is true;
    attribute no_rw_check of r_b1 : signal is true;
    attribute no_rw_check of r_b2 : signal is true;
    attribute no_rw_check of r_b3 : signal is true;
    attribute no_rw_check of r_li : signal is true;
    attribute no_rw_check of r_lv : signal is true;
    attribute no_rw_check of r_lc : signal is true;
    attribute no_rw_check of r_ca : signal is true;
    attribute no_rw_check of r_sa : signal is true;
    attribute no_rw_check of r_sb : signal is true;
    attribute no_rw_check of r_pm : signal is true;

    -- timing class
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";            -- lines a frame: 1080 / 720 / 576 / 480
    signal s_sd, s_one : std_logic := '0';                           -- 4 : 3; one colour a field (480i, 576i)
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
    signal s_vstep : unsigned(2 downto 0) := "010";                  -- units a pixel, in halves
    signal s_hs   : unsigned(3 downto 0) := "0100";                  -- 1/128 cells a pixel
    signal k_dl   : unsigned(5 downto 0) := to_unsigned(8, 6);       -- 1/256 rows of cells a line
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_lc   : unsigned(5 downto 0) := to_unsigned(59, 6);      -- the last column
    signal s_lb   : unsigned(4 downto 0) := to_unsigned(29, 5);      -- the last pair of columns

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

    -- the rings' way out, camera strength
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_P - 4) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto C_P - 7) := (others => '1');
    signal s_par  : std_logic := '0';                                -- odd pixel, as it goes into the ring
    signal l0_y, l1_y, l2_y, l_y : unsigned(9 downto 0) := (others => '0');
    signal l1_d   : signed(10 downto 0) := (others => '0');
    signal l2_pa  : signed(13 downto 0) := (others => '0');
    signal l2_pb  : signed(14 downto 0) := (others => '0');
    signal s_ow   : unsigned(9 downto 0) := to_unsigned(64, 10);     -- the program's own scene at C_P - 3

    -- rows of cells
    signal k_cv, k_le, k_go, k_top, k_sm, k_pre : std_logic := '0';
    signal k_d    : unsigned(13 downto 0) := (others => '0');
    signal k_th   : unsigned(7 downto 0) := to_unsigned(32, 8);
    signal k_n    : unsigned(3 downto 0) := (others => '0');
    signal k_cr   : unsigned(5 downto 0) := (others => '0');
    signal k_q    : std_logic_vector(9 downto 0) := (others => '0');
    signal k_a    : unsigned(7 downto 0) := (others => '0');
    signal k_f, k_w0, k_w2 : unsigned(6 downto 0) := (others => '0');
    signal k_ra, k_rb, k_rc : unsigned(1 downto 0) := "00";

    -- cells coming in
    signal h_x    : unsigned(12 downto 0) := (others => '0');
    signal h_o    : std_logic := '0';
    signal h_tk   : std_logic_vector(5 downto 1) := (others => '0');
    signal h_fl   : std_logic_vector(4 downto 1) := (others => '0');
    signal h_g, h_gw : unsigned(5 downto 0) := (others => '0');
    signal h_a    : unsigned(10 downto 0) := (others => '0');
    signal h_sy   : unsigned(13 downto 0) := (others => '0');
    signal h_su, h_sv : signed(12 downto 0) := (others => '0');
    signal h_c, h_c6 : signed(8 downto 0) := (others => '0');
    signal h_cx   : std_logic_vector(3 downto 0) := (others => '0');
    signal h_q    : signed(15 downto 0) := (others => '0');
    signal s_caa, s_cwa : unsigned(7 downto 0) := (others => '0');
    signal s_cwd  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_cwe  : std_logic := '0';

    -- the cell unit
    signal u_rq, u_hq, u_rdy, u_new, u_don, u_on, u_cv, u_end, u_w, u_c2, u_fst : std_logic := '0';
    signal u_h    : unsigned(5 downto 0) := to_unsigned(34, 6);
    signal u_c, u_cw, u_r, u_zl : unsigned(5 downto 0) := (others => '0');
    signal u_z    : unsigned(5 downto 0) := to_unsigned(59, 6);
    signal u_pa   : unsigned(8 downto 0);
    signal u_sa   : unsigned(7 downto 0);
    signal u_tw   : std_logic_vector(15 downto 0) := (others => '0');
    signal u_e, u_hs : unsigned(11 downto 0) := (others => '0');
    signal u_lq   : std_logic_vector(7 downto 0) := (others => '0');
    signal u_a    : signed(11 downto 0) := (others => '0');
    signal u_m, u_p : unsigned(7 downto 0) := (others => '0');
    signal u_pp, u_t, u_s : signed(14 downto 0) := (others => '0');
    signal t1_t, t1_c, t1_k, t1_h, t1_m, t2_t, t2_c, t2_k, t2_h, t2_m, t3_g, t3_b : std_logic := '0';
    signal t1_x, t2_x : unsigned(1 downto 0) := "00";
    signal c_0, c_1, c_2 : unsigned(9 downto 0) := (others => '0');
    signal o_00, o_01, o_10, o_11 : unsigned(7 downto 0) := (others => '0');
    signal s_own  : unsigned(7 downto 0);
    signal x_0, x_1 : std_logic_vector(10 downto 0) := (others => '0');
    signal c_hold, c_gr, c_rdy : std_logic := '0';

    -- the blur
    type t_u2 is array (0 to 3) of unsigned(1 downto 0);
    signal w_pl   : t_u2 := ("00", "01", "10", "11");                -- the plane of red, green, blue
    signal w_sp   : unsigned(1 downto 0) := "11";                    -- the spare one
    signal w_st   : unsigned(1 downto 0) := "00";
    signal w_on, w_end, w_rst, w_lb, w_ned, w_fld, w_hd, w_dir, w_nx, w_ny, w_fin : std_logic := '0';
    signal w_bx, w_by, q_bx, q_by : unsigned(4 downto 0) := (others => '0');
    signal w_ph, w_j, w_l, w_set : unsigned(2 downto 0) := (others => '0');
    signal w_c    : unsigned(1 downto 0) := "00";
    signal w_a, w_b, w_ox, w_oy : signed(12 downto 0) := (others => '0');
    signal w_x0, w_x1, w_y0, w_y1 : signed(18 downto 0) := (others => '0');
    signal w_pa   : unsigned(8 downto 0);
    signal w_v    : std_logic_vector(11 downto 1) := (others => '0');
    signal w_w    : std_logic_vector(5 downto 1) := (others => '0');
    signal w_rn   : std_logic_vector(6 downto 0) := "0000001";
    signal w_o, s_ox : std_logic_vector(1 downto 0);
    signal q_k    : unsigned(1 downto 0) := "00";
    signal r1_lx, r1_ly, r1_hx, r1_hy : std_logic := '0';
    signal r1_x, r1_y, r2_x, r2_y : unsigned(8 downto 0) := (others => '0');
    signal r3_xe, r3_xo, r3_ye, r3_yo : unsigned(4 downto 0) := (others => '0');
    signal r3_fx, r4_fx, r5_fx, r6_fx, r7_fx, r3_fy, r4_fy, r5_fy, r6_fy, r7_fy, r8_fy, r9_fy : unsigned(2 downto 0) := (others => '0');
    signal r4_00, r4_01, r4_10, r4_11, s_bwa : unsigned(10 downto 0) := (others => '0');
    signal u_rp, u_wp : unsigned(1 downto 0);
    signal r6_00, r6_01, r6_10, r6_11, r11_r : unsigned(7 downto 0) := (others => '0');
    signal r7_d0, r7_d1 : signed(8 downto 0) := (others => '0');
    signal r7_c0, r7_c1 : signed(12 downto 0) := (others => '0');
    signal r8_0, r8_1 : unsigned(8 downto 0) := (others => '0');
    signal r9_c, r10_c : signed(13 downto 0) := (others => '0');
    signal r9_d   : signed(9 downto 0) := (others => '0');
    signal r10_p  : signed(12 downto 0) := (others => '0');
    signal s_bwd  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_bwe  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_lwa, s_lra : unsigned(10 downto 0) := (others => '0');
    signal s_lwd  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_lwe  : std_logic := '0';

    -- the surfaces
    signal f_x    : unsigned(12 downto 0) := (others => '0');
    signal f_col  : unsigned(5 downto 0) := (others => '0');
    signal f_g0, f_go, f_pr, f_fst : std_logic := '0';
    signal f_oa, f_ob : unsigned(1 downto 0) := "00";
    signal f_t    : unsigned(4 downto 0) := (others => '1');
    signal s_sfa  : unsigned(7 downto 0) := (others => '0');
    signal y_x, y_1, y_2, y_b, y_c : signed(10 downto 0) := (others => '0');
    signal y_d0, y_d2 : signed(11 downto 0) := (others => '0');
    signal y_w    : unsigned(3 downto 0) := (others => '0');
    signal y_p    : signed(14 downto 0) := (others => '0');
    type t_s14 is array (0 to 2) of signed(13 downto 0);
    type t_s16 is array (0 to 2) of signed(15 downto 0);
    type t_s17 is array (0 to 2) of signed(16 downto 0);
    signal z_q1, z_q2, z_c0, z_c1, z_c2, z_ca, z_dq : signed(10 downto 0) := (others => '0');
    signal z_dn, z_d1, z_d2, z_do, z_db, z_d8, z_g, z_g1 : signed(11 downto 0) := (others => '0');
    signal z_e, z_dm : signed(12 downto 0) := (others => '0');
    signal z_em, z_ds : signed(13 downto 0) := (others => '0');
    signal z_e8   : signed(9 downto 0) := (others => '0');
    signal z_sd, z_s0 : signed(16 downto 0) := (others => '0');
    signal z_v0   : signed(15 downto 0) := (others => '0');
    signal z_ld   : std_logic_vector(7 downto 1) := (others => '0');
    signal z_v    : t_s16 := (others => (others => '0'));
    signal z_s    : t_s17 := (others => (others => '0'));
    signal z_dd   : t_s14 := (others => (others => '0'));

    -- the pixel
    signal s_l, l2_l, l3_l, l4_l, l5_l : unsigned(9 downto 0) := (others => '0');
    signal s_gw, s_cf, s_ck, h_f : unsigned(6 downto 0) := (others => '0');   -- the live light, the live colour, the same where S8 keeps the scene (64 = 1)
    signal p2_a   : signed(13 downto 0) := (others => '0');
    signal p2_b   : signed(14 downto 0) := (others => '0');
    signal p3_p   : signed(11 downto 0) := (others => '0');
    signal p4_r, p4_g, p4_b : signed(12 downto 0) := (others => '0');
    signal p5_r, p5_g, p5_b, p6_r, p6_b, p7_r, p7_b, p7_y, p8_y, p9_y : unsigned(9 downto 0) := (others => '0');
    signal p6_a   : unsigned(11 downto 0) := (others => '0');
    signal p6_c   : unsigned(10 downto 0) := (others => '0');
    signal p5_k   : std_logic_vector(2 downto 0) := "000";
    signal p8_r, p8_b : signed(10 downto 0) := (others => '0');
    signal p9_u, p9_v, q7_c, q8_u, q8_v : signed(9 downto 0) := (others => '0');
    signal q6_a   : signed(11 downto 0) := (others => '0');
    signal q6_b   : signed(12 downto 0) := (others => '0');

    -- the processor
    signal c_on   : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(C_PMA - 1 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra : unsigned(C_PMA - 1 downto 0);
    signal c_xr   : std_logic_vector(4 downto 0) := (others => '0');
    signal c_ts   : std_logic_vector(5 downto 0) := (others => '0');
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal c_ng   : std_logic;
    signal w_x, w_nc, w_fc, w_gw, w_cf, w_ck, w_rdy, w_ts, w_lx, w_ly : std_logic;
    signal s_nc   : unsigned(6 downto 0) := (others => '0');         -- 64 - camera strength
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s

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
                when 0 | 4      => s_vc <= "11"; s_vstep <= "100"; s_hs <= "1000"; s_wm1 <= to_unsigned(719, 11);     -- 480
                when 8 | 12     => s_vc <= "10"; s_vstep <= "100"; s_hs <= "1000"; s_wm1 <= to_unsigned(719, 11);     -- 576
                when 5 | 6 | 14 => s_vc <= "01"; s_vstep <= "011"; s_hs <= "0110"; s_wm1 <= to_unsigned(1279, 11);    -- 720p
                when others     => s_vc <= "00"; s_vstep <= "010"; s_hs <= "0100"; s_wm1 <= to_unsigned(1919, 11);    -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is
                when 11 | 3 | 9 | 7 | 13 | 15 => s_slow <= '1';                -- 24 .. 30 fields a second
                when others                   => s_slow <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is                                -- 256 / the lines of a row of cells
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
                s_lb <= to_unsigned(22, 5);
            else
                s_lc <= to_unsigned(59, 6);
                s_lb <= to_unsigned(29, 5);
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
                s_x <= s_x + 1;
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
    -- The rings. r_lv: written with light and avid at t5, syncs at t2; read so that light and avid are at C_P - 4 in s_lvq. r_lc: colour at t3, Cb of the
    -- even pixels and Cr of the odd ones, bit 0 = odd; at C_P + 4 in s_lcq.
    ---------------------------------------------------------------------------
    p_rlv : process(clk)
        variable v_x : std_logic;
        variable v_c : std_logic_vector(8 downto 0);
    begin
        if rising_edge(clk) then
            v_x   := not s_par and not g_go;
            s_par <= v_x;
            if v_x = '0' then v_c := s3_u; else v_c := s3_v; end if;
            r_lv(to_integer(s_wp)) <= "000" & std_logic_vector(s5_y) & s_av(5) & s2_vs & s2_hs;
            s_lvq <= r_lv(to_integer(s_wp - (C_P - 10)));
            r_lc(to_integer(s_wp)) <= "000000" & v_c & v_x;
            s_lcq <= r_lc(to_integer(s_wp - C_P));
        end if;
    end process;

    -- syncs and avid go on through flip-flops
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
    p_av(C_P - 4) <= s_lvq(2);

    ---------------------------------------------------------------------------
    -- Camera strength: light + (own - light) (64 - K6) / 64. The program's own picture s_ow goes in beside the pixel at C_P - 3; it has no colour. (The
    -- colours' share of K6 is in the factors they are multiplied by later.)
    ---------------------------------------------------------------------------
    p_cam : process(clk)
        variable v_y : signed(17 downto 0);
    begin
        if rising_edge(clk) then
            l0_y  <= unsigned(s_lvq(12 downto 3));                        -- C_P - 3
            l1_y  <= l0_y;                                                -- C_P - 2
            l1_d  <= f_s(s_ow) - f_s(l0_y);
            l2_y  <= l1_y;                                                -- C_P - 1
            l2_pa <= f_mul(l1_d, s_nc(2 downto 0));
            l2_pb <= f_mul(l1_d, s_nc(6 downto 3));
            v_y   := resize(l2_pa, 18) + shift_left(resize(l2_pb, 18), 3);
            l_y   <= unsigned(signed(l2_y) + v_y(15 downto 6));           -- C_P
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- Rows of cells: k_d = the line's place in them, row (6 bits) and 1/256. A row is taken in from the lines that cross 32, 56, 80 .. (s_one: 32,
    -- 80 ..), so its last quarter is free: there the finished row is worked out (k_cv, k_cr). k_le = the end of a line, after its cells.
    -- Then the line to come: its weights (w0, w2: the rows above and below, of 128), and the first column of the surfaces (k_pre).
    ---------------------------------------------------------------------------
    p_row : process(clk)
        variable v_d : unsigned(13 downto 0);
        variable v_a : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            k_cv <= '0';
            k_le <= p_av(C_P + 9) and not p_av(C_P + 8);
            k_go <= k_le or (u_c2 and k_top);                             -- (line 0: once the first cells are there)
            if s_fld = '1' then
                k_top <= '1';
            elsif s_av(5) = '1' then
                k_top <= '0';
            end if;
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

            -- f (f + 1) / 128, rounded, a bit a clock; the other one is 127 - 2 f more
            k_pre <= '0';
            k_q   <= k_q(8 downto 0) & k_go;
            v_a   := '0' & k_a;
            if k_f(0) = '1' then
                v_a := v_a + k_d(7 downto 1);
            end if;
            if k_q(0) = '1' then
                k_a <= k_d(7) & (not k_d(7)) & k_d(6 downto 1);           -- f + 64
                k_f <= k_d(7 downto 1);
            else
                k_a <= v_a(8 downto 1);
                k_f <= '0' & k_f(6 downto 1);
            end if;
            if k_q(8) = '1' then
                k_w2 <= k_a(6 downto 0);
            end if;
            if k_q(9) = '1' then
                k_w0  <= k_w2 + ((not k_d(6 downto 1)) & '1');
                k_pre <= '1';
            end if;
            -- the three rows' places in r_sf
            k_rb <= k_d(9 downto 8);
            k_ra <= k_d(9 downto 8) - 1;
            k_rc <= k_d(9 downto 8) + 1;
            if k_d(13 downto 8) = 0 then
                k_ra <= "00";
            end if;
            if k_d(13) = '1' and k_d(8) = '1' then
                k_rc <= "01";                                             -- (row 33 is the last)
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Cells coming in. h_x = the pixel's place in them, column (6 bits) and 1/128, at C_P + 1. Pairs of pixels, 8 of them a cell and line: light, and
    -- one Cb and one Cr (h_c at C_P + 5). r_ca holds the running sums: light, Cb, Cr by column; r_ca's word of the cell being summed waits in h_q.
    ---------------------------------------------------------------------------
    p_sum : process(clk)
        variable v_s, v_n : std_logic;
        variable v_o : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            -- C_P + 1
            if p_av(C_P + 1) = '0' or p_av(C_P) = '0' then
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
            h_tk <= h_tk(4 downto 1) & (v_s and k_sm and p_av(C_P + 1) and not h_o);
            v_n  := '0';
            if p_av(C_P + 2) = '1' and k_sm = '1' and h_o = '0' and (p_av(C_P + 1) = '0' or h_x(7) /= h_g(0)) then
                v_n := '1';
            end if;
            h_fl <= h_fl(3 downto 1) & v_n;
            if h_o = '0' and p_av(C_P + 1) = '1' then
                h_g <= h_x(12 downto 7);
            end if;
            if v_n = '1' then
                h_gw <= h_g;
            end if;

            -- light: two pixels, then the cell's pairs; the colours one after the other
            h_a <= resize(s_l, 11) + resize(l2_l, 11);
            if h_fl(1) = '1' then
                h_sy <= (others => '0');
            elsif h_tk(2) = '1' then
                h_sy <= h_sy + h_a;
            end if;
            if h_fl(3) = '1' then
                h_su <= (others => '0');
            elsif h_tk(4) = '1' then
                h_su <= h_su + h_c;
            end if;
            if h_fl(4) = '1' then
                h_sv <= (others => '0');
            elsif h_tk(5) = '1' then
                h_sv <= h_sv + h_c;
            end if;

            -- into the running sums
            if u_cv = '1' then
                s_caa <= u_sa;
            elsif v_n = '1' then
                s_caa <= "01" & h_g;
            elsif h_fl(1) = '1' then
                s_caa <= "10" & h_gw;
            else
                s_caa <= "00" & h_g;
            end if;
            if k_n = 0 and u_cv = '0' then
                h_q <= (others => '0');
            else
                h_q <= signed(s_caq);
            end if;
            if h_fl(3) = '1' then
                v_o := h_su;
            elsif h_fl(4) = '1' then
                v_o := h_sv;
            else
                v_o := signed('0' & h_sy(13 downto 2));
            end if;
            s_cwd <= std_logic_vector(h_q + v_o);
            s_cwe <= h_fl(1) or h_fl(3) or h_fl(4);
            s_cwa <= h_fl(4) & h_fl(3) & h_gw;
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
    -- One small unit works on the cells, a row at a time, one multiplication (4 clocks) after the other; u_z counts the clocks of a cell, from 63 (-1):
    --   a finished row comes in (u_cv): Y U V -> R G B and light (K6 is in the factors); the largest of the three -> its lift (table in r_ca, times K3);
    --                                   three colours, lifted, into their planes, the light into its own. 48 clocks a cell; with one colour a field 40
    --   a blurred row goes out:         light and the three colours, bent (table in r_pm) -> what a pixel adds to its light, for red, green, blue. 32 clocks
    -- Factors are in the processor's memory; it stands still meanwhile. u_z = 4 n + 3 loads the numbers of a multiplication, its tag says what becomes
    -- of the product: t = added up, c = R, B, G, m = the lift, k = into a plane, h = into r_sa / r_sb.
    ---------------------------------------------------------------------------
    p_ctl : process(clk)
    begin
        if rising_edge(clk) then
            -- the next row, if there is one
            if k_cv = '1' and w_on = '0' then
                u_rq <= '1';
            elsif u_on = '1' and u_cv = '1' then
                u_rq <= '0';
            end if;
            u_hq <= '0';
            if u_h <= k_d(13 downto 8) + 2 and u_h /= 34 and u_rdy = '1' and c_rdy = '1' then
                u_hq <= '1';
            end if;
            if w_end = '1' then
                u_rdy <= '1';
                u_h   <= (others => '0');
            elsif w_on = '1' then
                u_rdy <= '0';
            elsif u_on = '1' and u_cv = '0' and u_new = '1' then
                u_h <= u_h + 1;
            end if;

            u_new <= '0';
            u_don <= '0';
            if u_on = '0' then
                u_z   <= to_unsigned(59, 6);
                u_c   <= (others => '0');
                u_end <= '0';
                u_fst <= '1';
                if u_w = '0' then
                    u_cv <= u_rq;
                    if u_rq = '1' then u_r <= k_cr; else u_r <= u_h; end if;
                    u_w  <= (u_rq or u_hq) and not w_on and not u_new;
                elsif c_gr = '1' then
                    u_on  <= '1';
                    u_new <= '1';
                end if;
            else
                if u_z = u_zl then
                    u_z <= to_unsigned(63, 6);
                else
                    u_z <= u_z + 1;
                end if;
                if u_z = 24 then
                    u_c <= u_c + 1;
                    if u_c = s_lc then
                        u_end <= '1';
                    end if;
                end if;
                if u_z = 7 then
                    u_cw  <= u_c;
                    u_fst <= '0';
                end if;
                if u_end = '1' and u_z = 3 then
                    u_on  <= '0';
                    u_w   <= '0';
                    u_don <= u_cv;
                end if;
            end if;
            if u_cv = '0' then u_zl <= to_unsigned(30, 6);
            elsif s_one = '1' then u_zl <= to_unsigned(38, 6);
            else u_zl <= to_unsigned(46, 6); end if;
            c_hold <= u_w or w_hd;
        end if;
    end process;

    u_pa <= "11011" & "0" & u_z(4 downto 2) when u_z(1) = '1' and u_cv = '1' else
            "11011" & "1" & u_z(4) & (u_z(3 downto 2) and (3 downto 2 => not u_z(4))) when u_z(1) = '1' else      -- (4, 5, 6: the same)
            "1111" & u_p(7 downto 3);
    with u_z(4 downto 2) select u_sa <=
        "10" & u_c when "000" | "011",                                    -- Cr: for red, for green
        "01" & u_c when "001" | "010",                                    -- Cb: for blue, for green
        "110" & u_p(7 downto 3) when "110",                               -- the lift
        "00" & u_c when others;                                           -- Y

    p_mac : process(clk)
        variable v_q : unsigned(3 downto 0);
        variable v_p : signed(14 downto 0);
        variable v_e : unsigned(9 downto 0);
        variable v_x : unsigned(8 downto 0);
        variable v_n : std_logic;
        variable v_s : signed(14 downto 0);
        variable v_c : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            v_q := u_z(5 downto 2);
            -- a table's stretch: value + slope x place / 2 (out: with a minus for what is taken off)
            if u_z(1 downto 0) = 1 then
                if u_cv = '1' then u_tw <= s_caq; else u_tw <= s_pmq; end if;
            end if;
            v_x := (others => '0');
            if u_p(0) = '1' then v_x := resize(unsigned(u_tw(5 downto 0)), 9); end if;
            if u_p(1) = '1' then v_x := v_x + unsigned(std_logic_vector'(u_tw(5 downto 0) & '0')); end if;
            if u_p(2) = '1' then v_x := v_x + unsigned(std_logic_vector'(u_tw(5 downto 0) & "00")); end if;
            v_e := unsigned(u_tw(15 downto 6)) + v_x(8 downto 1);
            v_n := '0';
            if u_cv = '0' and v_q(3 downto 2) = 0 and v_q(1 downto 0) /= 0 then
                v_n := '1';
            end if;
            if u_z(1 downto 0) = 2 then
                u_e <= v_n & (v_e xor (9 downto 0 => v_n)) & v_n;
                if u_cv = '1' then
                    u_e(11) <= v_e(9);
                end if;
            end if;
            -- the sums (green: minus Cb, minus Cr); the light
            v_n := '0';
            if v_q = 3 or v_q = 4 then
                v_n := '1';
            end if;
            if s_one = '1' then
                u_hs <= unsigned(h_q(14 downto 4) xor (10 downto 0 => v_n)) & v_n;
            else
                u_hs <= unsigned(h_q(15 downto 5) xor (10 downto 0 => v_n)) & v_n;
            end if;
            u_lq <= not s_liq;

            -- a multiplication's numbers and tag
            if u_z(1 downto 0) = 3 then
                if u_cv = '1' and v_q(3) = '1' then
                    u_a <= signed(std_logic_vector'('0' & std_logic_vector(c_2) & '0'));
                elsif u_cv = '1' and v_q(2 downto 1) /= "11" then
                    u_a <= signed(u_hs);
                elsif u_cv = '0' and v_q = 0 then
                    u_a <= signed(std_logic_vector'("11" & u_lq & "11"));
                else
                    u_a <= signed(u_e);
                end if;
                if u_cv = '1' and v_q(3) = '1' then
                    u_m <= unsigned(u_s(12 downto 5));
                else
                    u_m <= unsigned(s_pmq(7 downto 0));
                end if;
                t1_t <= '0'; t1_c <= '0'; t1_m <= '0'; t1_k <= '0'; t1_h <= '0';
                if u_on = '1' then
                    if u_cv = '1' then
                        case to_integer(v_q) is
                            when 0 | 3     => t1_t <= '1';
                            when 1 | 2 | 4 => t1_c <= '1';
                            when 7         => t1_m <= '1';
                            when 9 | 10    => t1_k <= '1';
                            when 15        => t1_k <= not u_fst;          -- (the cell before's last)
                            when others    => null;
                        end case;
                    else
                        case to_integer(v_q) is
                            when 0 | 1 | 2 | 3 => t1_t <= '1';
                            when 4 | 5 | 6     => t1_h <= '1';
                            when others        => null;
                        end case;
                    end if;
                end if;
                t1_x <= v_q(1 downto 0);
                t2_t <= t1_t; t2_c <= t1_c; t2_m <= t1_m; t2_k <= t1_k; t2_h <= t1_h; t2_x <= t1_x;
            else
                u_m <= "00" & u_m(7 downto 2);
            end if;

            -- two bits a clock
            if u_z(1 downto 0) = 0 then v_p := (others => '0'); else v_p := shift_right(u_pp, 2); end if;
            if u_m(0) = '1' then v_p := v_p + shift_left(resize(u_a, 15), 1); end if;
            if u_m(1) = '1' then v_p := v_p + shift_left(resize(u_a, 15), 2); end if;
            u_pp <= v_p;

            v_s := u_t + u_pp;
            if u_z(1 downto 0) = 0 and (t2_c or t2_m or t2_h) = '1' then
                u_s <= v_s;
            end if;
            if u_z(1 downto 0) = 3 and v_q = 1 then
                u_t <= to_signed(8, 15);
            elsif u_z(1 downto 0) = 3 and v_q = 7 then
                u_t <= to_signed(75 * 32, 15);
            elsif u_z(1 downto 0) = 0 and t2_t = '1' then
                u_t <= v_s;
            end if;

            -- red, blue, green in a row: c_2 first
            if u_s(14) = '1' then
                v_c := (others => '0');
            elsif u_s(13 downto 12) /= "00" then
                v_c := (others => '1');
            else
                v_c := unsigned(u_s(11 downto 2));
            end if;
            if u_cv = '1' and ((u_z(1 downto 0) = 1 and t2_c = '1') or (u_z(1 downto 0) = 3 and (v_q = 9 or v_q = 10))
                               or (s_one = '1' and ((u_z = 32 and w_c /= 0) or (u_z = 33 and w_c = 1)))) then
                c_0 <= v_c;
                c_1 <= c_0;
                c_2 <= c_1;
            end if;
            -- the largest of them; or a cell's own value, out of the four of its block
            if u_cv = '0' then
                if u_z(1 downto 0) = 3 then
                    u_p <= s_own;
                end if;
            elsif u_z(1 downto 0) = 2 and t2_c = '1' and (t2_x = 1 or c_0(9 downto 2) > u_p) then
                u_p <= c_0(9 downto 2);
            end if;

            -- a row on its way out: three numbers of 11 bits, 512 = 1
            t3_g <= '0';
            t3_b <= '0';
            if u_z(1 downto 0) = 1 and t2_h = '1' then
                x_1 <= x_0;
                x_0 <= std_logic_vector(u_s(12 downto 2));
                if (u_s(13 downto 12) xor (1 downto 0 => u_s(14))) /= 0 or (u_s(11 downto 7) xor (4 downto 0 => not u_s(14))) = 0 then
                    x_0     <= (others => not u_s(14));                   -- held at 991, -992: room for the surface's rounding
                    x_0(10) <= u_s(14);
                    x_0(5)  <= u_s(14);
                end if;
                t3_g <= t2_x(0);
                t3_b <= t2_x(1);
            end if;
            u_c2 <= '0';
            if t3_b = '1' and u_cw = 2 then
                u_c2 <= '1';
            end if;
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- The blur: 17 passes over the cells, colour by colour (0 red, 1 green, 2 blue): w_j = 0 moves the whole plane, 1 .. 5 average each cell with the
    -- place w_set says. Sizes with little blanking do one colour a field. A pass reads plane w_pl(w_c), writes the spare one, and the two change places.
    -- Blocks of 2 x 2 cells take five clocks (w_ph): four places, then the block's own four values; rows of blocks go to and fro. The upper cell's
    -- place is in w_x0, w_y0, the lower one's in w_x1, w_y1 (1 / 2048 cell); each goes one column on when it has been used.
    ---------------------------------------------------------------------------
    p_job : process(clk)
        variable v_op : std_logic_vector(1 downto 0);
    begin
        if rising_edge(clk) then
            w_end <= '0';
            w_rst <= '0';
            w_lb  <= '0';                                                 -- the last block of its row
            if (w_dir = '0' and w_bx = s_lb) or (w_dir = '1' and w_bx = 0) then
                w_lb <= '1';
            end if;
            if s_av(5) = '1' and k_top = '1' then                         -- (a field's first line)
                w_ned <= '1';
                w_fld <= '0';
            elsif s_fld = '1' then
                w_fld <= '1';
            end if;

            v_op := "00";                                                 -- the next step: 0 across, 1 down, 2 none
            case to_integer(w_st) is
                when 0 =>                                                 -- waits for the last row of cells. (The cell unit reads by w_bx, w_by)
                    w_on <= '0';
                    w_ph <= "100";
                    w_bx <= u_c(5 downto 1);
                    w_by <= u_r(5 downto 1);
                    if (u_don = '1' and u_r = 33) or (w_ned = '1' and w_fld = '1' and u_on = '0' and u_w = '0' and u_rq = '0' and k_cv = '0') then
                        w_on  <= '1';
                        w_ned <= '0';
                        w_st  <= "01";
                        w_j   <= "000";
                        if s_one = '0' or w_c = 0 then
                            w_c <= "00";
                            w_j <= "001";
                        end if;
                    end if;
                when 1 =>                                                 -- its numbers: a, b, the start
                    w_hd  <= '1';
                    w_rst <= '1';
                    w_ph  <= "101";
                    w_bx  <= (others => '0');
                    w_by  <= (others => '0');
                    w_dir <= '0';
                    v_op  := "01";
                    if w_hd = '1' and c_gr = '1' then
                        w_l <= w_l + 1;
                        if w_l = 5 then
                            w_l  <= "000";
                            w_hd <= '0';
                            w_st <= "10";
                        end if;
                    end if;
                when 2 =>                                                 -- all blocks
                    case to_integer(w_ph) is
                        when 0      => w_ph <= "001";
                        when 1 | 2  => w_ph <= w_ph + 1;
                                       if w_lb = '1' then v_op := "10"; end if;
                        when 3      => w_ph <= "100";
                                       if w_lb = '1' then v_op := "01"; end if;
                        when 4 =>
                            w_ph <= "000";
                            if w_lb = '1' then
                                v_op  := "01";
                                w_ph  <= "110";
                                w_dir <= not w_dir;
                                w_by  <= w_by + 1;
                                if w_by = 16 then
                                    w_st <= "11";
                                end if;
                            elsif w_dir = '0' then
                                w_bx <= w_bx + 1;
                            else
                                w_bx <= w_bx - 1;
                            end if;
                        when others => w_ph <= "000";                     -- (5: the start, 6: the second step to the next row of blocks)
                    end case;
                when others =>                                            -- until the last cell is written
                    if w_fin = '1' then
                        w_pl(to_integer(w_c)) <= w_sp;
                        w_sp <= w_pl(to_integer(w_c));
                        w_st <= "01";
                        if w_j /= 5 then
                            w_j <= w_j + 1;
                        else
                            w_j <= "000";
                            if w_c = 2 then w_c <= "00"; else w_c <= w_c + 1; end if;
                            if s_one = '1' or w_c = 2 then
                                w_st  <= "00";
                                w_end <= '1';
                            end if;
                        end if;
                    end if;
            end case;
            if w_j = 0 then
                w_set <= w_c(1) & w_c(1) & '0';                           -- green 0, blue 6
            elsif w_j = 4 and w_c = 0 and s_sw(0) = '1' then              -- (Turn: red goes a quarter backwards instead of forwards)
                w_set <= "111";
            else
                w_set <= w_j;
            end if;

            -- a step across is + (a, -b), a step down + (b, a)
            if v_op = "10" then
                w_ox <= (others => '0'); w_nx <= '0';
                w_oy <= (others => '0'); w_ny <= '0';
            elsif v_op = "01" then
                w_ox <= w_b; w_nx <= '0';
                w_oy <= w_a; w_ny <= '0';
            else
                w_ox <= w_a xor (12 downto 0 => w_dir);     w_nx <= w_dir;
                w_oy <= w_b xor (12 downto 0 => not w_dir); w_ny <= not w_dir;
            end if;
        end if;
    end process;
    w_pa <= "1110" & w_l(1 downto 0) & w_set;

    p_pos : process(clk)
        variable v_x, v_y : signed(18 downto 0);
        variable v_s : signed(19 downto 0);
        variable v_0, v_1 : std_logic;
    begin
        if rising_edge(clk) then
            if w_l = 1 then w_a <= signed(s_pmq(15 downto 3)); end if;
            if w_l = 2 then w_b <= signed(s_pmq(15 downto 3)); end if;
            v_0 := '0';
            v_1 := '0';
            if w_st = 2 then
                case to_integer(w_ph) is
                    when 0 | 1 | 2 | 3 | 6 => v_0 := '1';  v_1 := '1';
                    when 4                 => v_0 := w_lb; v_1 := w_lb;
                    when others            => v_1 := '1';
                end case;
            end if;
            v_x := w_x0;
            v_y := w_y0;
            if w_ph(2) = '1' and w_ph(0) = '0' then                       -- (4, 6)
                v_x := w_x1;
                v_y := w_y1;
            end if;
            if w_l = 3 then
                w_x0 <= signed(std_logic_vector'(s_pmq & "000"));
            elsif v_0 = '1' then
                w_x0 <= w_x1;
            end if;
            if w_l = 4 then
                w_y0 <= signed(std_logic_vector'(s_pmq & "000"));
            elsif v_0 = '1' then
                w_y0 <= w_y1;
            end if;
            if v_1 = '1' then
                v_s  := (v_x & '1') + (resize(w_ox, 19) & w_nx);
                w_x1 <= v_s(19 downto 1);
                v_s  := (v_y & '1') + (resize(w_oy, 19) & w_ny);
                w_y1 <= v_s(19 downto 1);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- From a place to its four cells. Each bank holds one kind of cell (even or odd row, even or odd column), so the two columns are found as the even
    -- one and the odd one; where the first is the odd one the weight is turned round. rN = N clocks after the place.
    ---------------------------------------------------------------------------
    p_adr : process(clk)
        variable v_ow : std_logic;
    begin
        if rising_edge(clk) then
            v_ow := '0';
            if w_ph = 4 then
                v_ow := '1';
            end if;
            w_v <= w_v(10 downto 1) & '0';
            if w_st = 2 and w_ph(2) = '0' then
                w_v(1) <= '1';
            end if;
            w_w <= w_w(4 downto 1) & v_ow;
            -- r1: inside the picture?
            r1_lx <= w_x0(18) and not v_ow;
            r1_ly <= w_y0(18) and not v_ow;
            r1_hx <= '0';
            if unsigned(w_x0(17 downto 11)) >= s_lc and w_x0(18) = '0' and v_ow = '0' then
                r1_hx <= '1';
            end if;
            r1_hy <= '0';
            if unsigned(w_y0(17 downto 11)) >= 33 and w_y0(18) = '0' and v_ow = '0' then
                r1_hy <= '1';
            end if;
            if v_ow = '1' then
                r1_x <= w_bx & "0000";
                r1_y <= w_by & "0000";
            else
                r1_x <= unsigned(w_x0(16 downto 8));
                r1_y <= unsigned(w_y0(16 downto 8));
            end if;
            -- r2
            if r1_lx = '1' then
                r2_x <= (others => '0');
            elsif r1_hx = '1' then
                r2_x <= (s_lc - 1) & "111";
            else
                r2_x <= r1_x;
            end if;
            if r1_ly = '1' then
                r2_y <= (others => '0');
            elsif r1_hy = '1' then
                r2_y <= to_unsigned(32, 6) & "111";
            else
                r2_y <= r1_y;
            end if;
            -- r3: even and odd column, even and odd row
            r3_xe <= r2_x(8 downto 4) + ("0" & r2_x(3));
            r3_xo <= r2_x(8 downto 4);
            r3_ye <= r2_y(8 downto 4) + ("0" & r2_y(3));
            r3_yo <= r2_y(8 downto 4);
            r3_fx <= r2_x(2 downto 0) xor (2 downto 0 => r2_x(3));
            r3_fy <= r2_y(2 downto 0) xor (2 downto 0 => r2_y(3));
            -- r4
            r4_00 <= u_rp & f_ba(r3_ye, r3_xe);
            r4_01 <= u_rp & f_ba(r3_ye, r3_xo);
            r4_10 <= u_rp & f_ba(r3_yo, r3_xe);
            r4_11 <= u_rp & f_ba(r3_yo, r3_xo);
            r4_fx <= r3_fx; r5_fx <= r4_fx; r6_fx <= r5_fx; r7_fx <= r6_fx;
            r4_fy <= r3_fy; r5_fy <= r4_fy; r6_fy <= r5_fy; r7_fy <= r6_fy; r8_fy <= r7_fy; r9_fy <= r8_fy;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Straight between the four, then half and half with the cell's own value; the halves' rounding is a fixed pattern of 0 and 1
    ---------------------------------------------------------------------------
    p_lrp : process(clk)
        variable v_b : unsigned(7 downto 0);
        variable v_s : unsigned(9 downto 0);
        variable v_r : signed(12 downto 0);
        variable v_q : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            if w_w(5) = '1' then
                o_00 <= unsigned(s_q00); o_01 <= unsigned(s_q01); o_10 <= unsigned(s_q10); o_11 <= unsigned(s_q11);
            end if;
            r6_00 <= unsigned(s_q00); r6_01 <= unsigned(s_q01); r6_10 <= unsigned(s_q10); r6_11 <= unsigned(s_q11);
            -- r7, r8: across (9 bits)
            r7_d0 <= f_s(r6_01) - f_s(r6_00);
            r7_d1 <= f_s(r6_11) - f_s(r6_10);
            r7_c0 <= signed(unsigned'('0' & r6_00 & "0000")) + (f_s(r6_01) - f_s(r6_00));
            r7_c1 <= signed(unsigned'('0' & r6_10 & "0000")) + (f_s(r6_11) - f_s(r6_10));
            v_r   := r7_c0 + (f_mul(r7_d0, r7_fx) & '0');
            r8_0  <= unsigned(v_r(11 downto 3));
            v_r   := r7_c1 + (f_mul(r7_d1, r7_fx) & '0');
            r8_1  <= unsigned(v_r(11 downto 3));
            -- r9, r10, r11: down
            r9_d  <= f_s(r8_1) - f_s(r8_0);
            r9_c  <= signed(unsigned'('0' & r8_0 & "1111")) + (f_s(r8_1) - f_s(r8_0));
            r10_p <= f_mul(r9_d, r9_fy);
            r10_c <= r9_c;
            v_q   := r10_c + (r10_p & '1');
            r11_r <= unsigned(v_q(12 downto 5));
            -- r12: into the spare plane
            if w_j = 0 then v_b := r11_r; else v_b := s_own; end if;
            v_s := ('0' & r11_r & '1') + ('0' & v_b & w_rn(0));
            s_bwe <= "0000";
            if w_on = '1' then
                s_bwd <= std_logic_vector(v_s(9 downto 2));
                s_bwa <= w_sp & f_ba(q_by, q_bx);
                if w_v(11) = '1' then
                    s_bwe(to_integer(unsigned(w_o))) <= '1';
                end if;
            else
                if u_pp(13) = '1' then
                    s_bwd <= x"FF";
                else
                    s_bwd <= std_logic_vector(u_pp(12 downto 5));
                end if;
                s_bwa <= u_wp & f_ba(u_r(5 downto 1), u_cw(5 downto 1));
                if u_z(1 downto 0) = 0 and t2_k = '1' then
                    s_bwe(to_integer(unsigned'(u_r(0) & u_cw(0)))) <= '1';
                end if;
            end if;

            -- the cell being written: the same way to and fro
            w_fin <= '0';
            if w_rst = '1' then
                q_by <= (others => '0');
                q_bx <= (others => '0');
                q_k  <= "00";
                w_rn <= "0000001";
            elsif w_v(11) = '1' then
                q_k  <= q_k + 1;
                if w_rn(0) = '1' then
                    w_rn <= '1' & w_rn(6 downto 5) & (not w_rn(4)) & w_rn(3 downto 1);
                else
                    w_rn <= '0' & w_rn(6 downto 1);
                end if;
                if q_k = 3 then
                    if (q_by(0) = '0' and q_bx = s_lb) or (q_by(0) = '1' and q_bx = 0) then
                        q_by  <= q_by + 1;
                        w_fin <= q_by(4);                                 -- (row 16 is the last)
                    elsif q_by(0) = '0' then
                        q_bx <= q_bx + 1;
                    else
                        q_bx <= q_bx - 1;
                    end if;
                end if;
            end if;
        end if;
    end process;
    w_o <= q_k(0) & (q_k(1) xor q_by(0));
    ---------------------------------------------------------------------------
    -- The planes' memories, and which plane is meant: the blur reads its colour; the unit reads red, green, blue in turns (u_z(4 .. 2) = 0, 1, 2, then
    -- again) and writes the colours of a new row to where they stand
    ---------------------------------------------------------------------------
    p_rb0 : process(clk)
    begin
        if rising_edge(clk) then
            if s_bwe(0) = '1' then
                r_b0(to_integer(s_bwa)) <= s_bwd;
            end if;
            s_q00 <= r_b0(to_integer(r4_00));
        end if;
    end process;
    p_rb1 : process(clk)
    begin
        if rising_edge(clk) then
            if s_bwe(1) = '1' then
                r_b1(to_integer(s_bwa)) <= s_bwd;
            end if;
            s_q01 <= r_b1(to_integer(r4_01));
        end if;
    end process;
    p_rb2 : process(clk)
    begin
        if rising_edge(clk) then
            if s_bwe(2) = '1' then
                r_b2(to_integer(s_bwa)) <= s_bwd;
            end if;
            s_q10 <= r_b2(to_integer(r4_10));
        end if;
    end process;
    p_rb3 : process(clk)
    begin
        if rising_edge(clk) then
            if s_bwe(3) = '1' then
                r_b3(to_integer(s_bwa)) <= s_bwd;
            end if;
            s_q11 <= r_b3(to_integer(r4_11));
        end if;
    end process;
    p_rli : process(clk)
    begin
        if rising_edge(clk) then
            if s_lwe = '1' then
                r_li(to_integer(s_lwa)) <= s_lwd;
            end if;
            s_liq <= r_li(to_integer(s_lra));
        end if;
    end process;

    p_lwr : process(clk)
    begin
        if rising_edge(clk) then
            s_lwe <= '0';
            if u_z = 3 and u_on = '1' and u_cv = '1' and u_end = '0' then
                s_lwe <= '1';
            end if;
            s_lwd <= std_logic_vector(u_hs(10 downto 3));
            s_lwa <= f_la(u_r, u_c);
            s_lra <= f_la(u_r, u_c);
        end if;
    end process;

    p_pln : process(w_on, w_c, w_pl, u_z, s_one, t2_x)
        variable v_r, v_w : unsigned(1 downto 0);
    begin
        case u_z(4 downto 2) is
            when "000" | "011" => v_r := "00";
            when "001" | "100" => v_r := "01";
            when others        => v_r := "10";
        end case;
        if w_on = '1' then
            v_r := w_c;
        end if;
        u_rp <= w_pl(to_integer(v_r));
        v_w := (t2_x(1) and not t2_x(0)) & (t2_x(1) and t2_x(0));         -- (1 red, 2 blue, 3 green)
        if s_one = '1' then
            v_w := w_c;
        end if;
        u_wp <= w_pl(to_integer(v_w));
    end process;

    s_ox <= w_o when w_on = '1' else std_logic_vector'(u_r(0) & u_c(0));
    with s_ox select s_own <= o_00 when "00", o_01 when "01", o_10 when "10", o_11 when others;
    ---------------------------------------------------------------------------
    -- The surfaces a pixel adds to its light: r_sa, r_sb = four rows of cells (three in use, one coming in), three numbers of 11 bits a cell (512 = 1;
    -- the last one's lowest bit is lost). Smooth both ways: each number is weighed with its neighbours along a quadratic B-spline.
    -- p_vgo: in cell g the next column, g + 1, is worked out for this line: f_t clocks after f_go. (A cell is only 16 clocks long at SD: there the end
    -- of one column runs beside the start of the next, f_tl.) Before a line column 0.
    ---------------------------------------------------------------------------
    p_rsf : process(clk)
    begin
        if rising_edge(clk) then
            if t3_g = '1' then
                r_sa(to_integer(u_r(1 downto 0) & u_cw)) <= x_0(4 downto 0) & x_1;
            end if;
            s_saq <= r_sa(to_integer(s_sfa));
        end if;
    end process;

    p_rsg : process(clk)
    begin
        if rising_edge(clk) then
            if t3_b = '1' then
                r_sb(to_integer(u_r(1 downto 0) & u_cw)) <= x_0(10 downto 1) & x_1(10 downto 5);
            end if;
            s_sbq <= r_sb(to_integer(s_sfa));
        end if;
    end process;

    p_vgo : process(clk)
        variable v_x : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            v_x  := f_x + s_hs;
            f_g0 <= '0';
            if s_av(5) = '1' and s_av(6) = '0' then
                f_x   <= resize(s_hs(3 downto 1), 13);
                f_col <= to_unsigned(1, 6);
                f_g0  <= '1';
                f_pr  <= '0';
                f_fst <= '1';
            elsif s_av(5) = '1' then
                f_x <= v_x;
                if v_x(7) /= f_x(7) then
                    f_g0  <= '1';
                    f_fst <= '0';
                    if f_col /= s_lc then
                        f_col <= f_col + 1;
                    end if;
                end if;
            elsif k_pre = '1' then
                f_g0  <= '1';
                f_pr  <= '1';
                f_fst <= '1';
                f_col <= (others => '0');
            end if;
            f_go <= f_g0;
            if f_g0 = '1' then
                f_oa <= f_x(2 downto 1);                                  -- 720p: a cell starts between two pixels, by thirds
            end if;
            if f_go = '1' then
                f_t <= to_unsigned(1, 5);
            elsif f_t /= 31 then
                f_t <= f_t + 1;
            end if;
            if f_t = 12 then
                f_ob <= f_oa;
            end if;

            case f_t(1 downto 0) is
                when "01"   => s_sfa <= k_ra & f_col;
                when "10"   => s_sfa <= k_rb & f_col;
                when others => s_sfa <= k_rc & f_col;
            end case;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Down: b + ((a - b) w0 + (c - b) w2) / 256 of the rows a, b, c; one number after the other, 4 clocks each, two bits of the weights a clock
    ---------------------------------------------------------------------------
    p_ver : process(clk)
        variable v_t : unsigned(3 downto 0);
        variable v_p : signed(14 downto 0);
    begin
        if rising_edge(clk) then
            v_t := f_t(3 downto 0) + 1;
            case v_t(3 downto 2) is
                when "01"   => y_x <= signed(s_saq(10 downto 0));
                when "10"   => y_x <= signed(std_logic_vector'(s_sbq(5 downto 0) & s_saq(15 downto 11)));
                when others => y_x <= signed(std_logic_vector'(s_sbq(15 downto 6) & '0'));
            end case;
            y_1 <= y_x;
            y_2 <= y_1;
            if f_t(1 downto 0) = 2 then
                y_d0 <= resize(y_2, 12) - resize(y_1, 12);
                y_d2 <= resize(y_x, 12) - resize(y_1, 12);
            end if;
            if f_t(1 downto 0) = 3 then
                y_b <= y_2;
            end if;
            case f_t(1 downto 0) is                                       -- (the digits of the clock after this one)
                when "10"   => y_w <= k_w2(1 downto 0) & k_w0(1 downto 0);
                when "11"   => y_w <= k_w2(3 downto 2) & k_w0(3 downto 2);
                when "00"   => y_w <= k_w2(5 downto 4) & k_w0(5 downto 4);
                when others => y_w <= '0' & k_w2(6) & '0' & k_w0(6);
            end case;
            if f_t(1 downto 0) = 3 then v_p := (others => '0'); else v_p := shift_right(y_p, 2); end if;
            if y_w(0) = '1' then v_p := v_p + y_d0; end if;
            if y_w(1) = '1' then v_p := v_p + shift_left(resize(y_d0, 15), 1); end if;
            if y_w(2) = '1' then v_p := v_p + y_d2; end if;
            if y_w(3) = '1' then v_p := v_p + shift_left(resize(y_d2, 15), 1); end if;
            y_p <= v_p;
            if f_t(1 downto 0) = 3 then
                y_c <= y_b + signed(y_p(12 downto 2));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Across: in a cell the value goes up by the slope, the slope by a constant; all three are set anew at its start, so nothing adds up along a line.
    -- N pixels a cell, d = this column less the one before, e = the next d less this one:  value C - d / 2 (z_v, 11.5 bits), slope d / N + e / N^2
    -- (z_s, 1 / 512), step e / N^2. The three numbers take turns, a clock apart.
    ---------------------------------------------------------------------------
    p_hor : process(clk)
        variable v_a : std_logic;
        variable v_s : signed(16 downto 0);
        variable v_v : signed(16 downto 0);
    begin
        if rising_edge(clk) then
            v_a := '0';
            if (f_t(4) = '1' or (s_sd = '1' and f_fst = '0')) and f_t(3 downto 0) >= 3 and f_t(3 downto 0) <= 5 then
                v_a := '1';                                               -- f_t = 19, 20, 21 (a cell has at least 21 clocks at 720p, 16 at SD)
            end if;
            -- the new columns wait: red in z_q2, green in z_q1; blue comes from y_c just in time
            if f_t(1 downto 0) = 0 then
                z_q1 <= y_c;
            end if;
            if f_t(1 downto 0) = 3 then
                z_q2 <= z_q1;
            elsif v_a = '1' and f_t(1 downto 0) = 0 then
                z_q2 <= y_c;
            end if;
            if v_a = '1' then
                z_c0 <= z_q2;
                z_c1 <= z_c0;
                z_c2 <= z_c1;
                z_d1 <= z_dn;
                z_d2 <= z_d1;
                if f_pr = '1' then
                    z_dn <= (others => '0');
                else
                    z_dn <= resize(z_q2, 12) - resize(z_c2, 12);
                end if;
            end if;
            z_ld <= z_ld(6 downto 1) & (v_a and f_t(1) and f_t(0));
            z_ca <= z_c2;
            z_do <= z_d2;
            -- 22
            z_e  <= resize(z_dn, 13) - resize(z_do, 13);
            z_g  <= signed(z_ca & '0') - z_do;
            z_db <= z_do;
            -- 23
            case s_vc is
                when "00"   => z_em <= resize(shift_right(z_e, 1), 14); z_dm <= resize(z_db, 13);
                when "01"   => z_em <= resize(z_e, 14);                 z_dm <= resize(z_db, 13);
                when others => z_em <= z_e & '0';                       z_dm <= z_db & '0';
            end case;
            z_e8 <= z_e(12 downto 3);
            z_d8 <= z_db;
            z_dq <= z_db(11 downto 1) xor (10 downto 0 => not f_ob(1));
            if s_vc /= "01" then
                z_e8 <= (others => '0');
                z_d8 <= (others => '0');
            end if;
            if s_vc /= "01" or f_ob = "01" then
                z_dq <= (others => '0');
            end if;
            z_g1 <= z_g;
            -- 24
            z_ds <= z_em + z_e8;
            z_sd <= signed'(z_dm & "0000") + shift_left(resize(z_d8, 17), 3);
            z_v0 <= signed'(z_g1 & "0000") + z_dq;
            -- 25
            z_s0 <= z_sd + z_ds;

            for c in 0 to 2 loop
                v_s := z_s(c);
                v_v := (z_v(c) & '1') + resize(v_s(16 downto 3), 17);     -- (rounded)
                if z_ld(4 + c) = '1' then
                    z_v(c)  <= z_v0;
                    z_dd(c) <= z_ds;
                else
                    z_v(c) <= v_v(16 downto 1);
                end if;
                if z_ld(5 + c) = '1' then
                    z_s(c) <= z_s0;
                else
                    z_s(c) <= v_s + z_dd(c);
                end if;
            end loop;
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- A pixel: its light x s_gw / 64 plus the three surfaces = red, green, blue, each held between 0 and 1. S8: each of them at least the live light. Then
    -- their light and colour. The live colour is added below 12 % of Distance (s_cf), and where the live light has won: over all three as it is (s_ck),
    -- over two of them half of it.
    ---------------------------------------------------------------------------
    p_pix : process(clk)
        variable v_p : signed(17 downto 0);
        variable v_y : unsigned(13 downto 0);
        variable v_c : signed(15 downto 0);
        variable v_m : std_logic_vector(9 downto 0);
        variable v_r, v_g, v_b : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            -- C_P + 1: black = 0
            s_l <= (l_y(9 downto 6) - 1) & l_y(5 downto 0);
            if l_y(9 downto 6) = 0 then
                s_l <= (others => '0');
            end if;
            -- + 2, + 3
            l2_l <= s_l;
            p2_a <= f_mul(f_s(s_l), s_gw(2 downto 0));
            p2_b <= f_mul(f_s(s_l), s_gw(6 downto 3));
            l3_l <= l2_l;
            v_p  := resize(p2_a, 18) + shift_left(resize(p2_b, 18), 3);
            p3_p <= v_p(17 downto 6);
            -- + 4
            l4_l <= l3_l;
            p4_r <= resize(z_v(0)(15 downto 4), 13) + p3_p;
            p4_g <= resize(z_v(1)(15 downto 4), 13) + p3_p;
            p4_b <= resize(z_v(2)(15 downto 4), 13) + p3_p;
            -- + 5
            l5_l <= l4_l;
            p5_r <= f_cl(p4_r);
            p5_g <= f_cl(p4_g);
            p5_b <= f_cl(p4_b);
            p5_k <= "000";
            if s_sw(1) = '1' then
                if p4_r < f_s(l4_l) then p5_k(0) <= '1'; end if;
                if p4_g < f_s(l4_l) then p5_k(1) <= '1'; end if;
                if p4_b < f_s(l4_l) then p5_k(2) <= '1'; end if;
            end if;
            -- + 6, + 7: light = (5 R + 9 G + 2 B) / 16
            v_r := p5_r; v_g := p5_g; v_b := p5_b;
            if p5_k(0) = '1' then v_r := l5_l; end if;
            if p5_k(1) = '1' then v_g := l5_l; end if;
            if p5_k(2) = '1' then v_b := l5_l; end if;
            p6_a <= resize(v_r, 12) + resize(v_g & '0', 12);
            p6_c <= resize(v_r, 11) + resize(v_g, 11);
            p6_r <= v_r;
            p6_b <= v_b;
            v_y  := (p6_a & "00") + resize(p6_c, 14) + resize(p6_b & '0', 14);
            p7_y <= v_y(13 downto 4);
            p7_r <= p6_r;
            p7_b <= p6_b;
            -- + 8
            p8_y <= p7_y;
            p8_r <= f_s(p7_r) - f_s(p7_y);
            p8_b <= f_s(p7_b) - f_s(p7_y);
            -- + 9
            v_m := std_logic_vector(p8_r(9 downto 0));
            p9_y <= p8_y xor (9 downto 0 => s_sw(3));
            p9_u <= p8_b(10 downto 1);
            p9_v <= signed(std_logic_vector'('0' & v_m(9 downto 1))) + signed(std_logic_vector'('0' & p8_r(10) & p8_r(10) & v_m(9 downto 3)));   -- 5 / 8 (r = m - 1024 s)
            -- the live colour: Cb with the even pixel, Cr with the odd one, in from C_P + 5
            h_c  <= signed(s_lcq(9 downto 1));
            h_cx <= h_cx(2 downto 0) & s_lcq(0);
            h_c6 <= h_c;
            case p5_k is
                when "111"                 => h_f <= s_ck;
                when "011" | "101" | "110" => h_f <= '0' & s_ck(6 downto 1);
                when others                => h_f <= s_cf;
            end case;
            q6_a <= f_mul(h_c6, h_f(2 downto 0));
            q6_b <= f_mul(h_c6, h_f(6 downto 3));
            v_c  := resize(q6_a, 16) + shift_left(resize(q6_b, 16), 3);
            q7_c <= v_c(15 downto 6);
            if p_av(C_P + 8) = '0' then
                q8_u <= (others => '0');
                q8_v <= (others => '0');
            elsif h_cx(3) = '0' then
                q8_u <= q7_c;
            else
                q8_v <= q7_c;
            end if;
            -- + 10 = C_E
            s_ey <= p9_y;
            s_eu <= (p9_u + q8_u) xor (9 downto 0 => s_sw(3));
            s_ev <= (p9_v + q8_v) xor (9 downto 0 => s_sw(3));
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- The program's own scene (what K6 fades to): four round lights on black. Everything in steps of two units. Light i = r_i^2 - dy^2 - dx^2, clipped; one
    -- light a clock, so one sample of the picture every four pixels, straight between them. Places, and r^2 - dy^2 for the line, stand in rings of four
    -- that turn with m_ph; they turn once more after every line, when dy^2 is worked out. (mN = N clocks after a light stands at the front of its ring.)
    ---------------------------------------------------------------------------
    m_on <= '1' when s_av(11) = '1' or m_b /= 0 else '0';

    p_own : process(clk)
        variable v_t : unsigned(12 downto 0);
        variable v_y : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            m_ph <= "00";
            if m_on = '1' then
                m_ph <= m_ph + 1;
            end if;
            if s_av(11) = '1' then
                m_b <= "100";
            elsif m_b /= 0 then
                m_b <= m_b - 1;
            end if;
            m_f <= m_f(9 downto 1) & '0';
            if m_on = '1' and m_ph = 0 then
                m_f(1) <= '1';
            end if;
            m_a <= m_a(4 downto 1) & s_av(11);
            m_d <= m_d(4 downto 1) & (m_on and not s_av(11));
            if s_av(11) = '0' then
                m_px <= (others => '0');
            elsif m_ph = 3 then
                m_px <= m_px + s_vstep;
            end if;

            -- the places' rings; the processor pushes four new ones in once a field
            if m_on = '1' or w_lx = '1' then
                m_x(0 to 2) <= m_x(1 to 3);
                m_x(3)      <= m_x(0);
                if w_lx = '1' then
                    m_x(3) <= unsigned(c_a(15 downto 6));
                end if;
            end if;
            if m_on = '1' or w_ly = '1' then
                m_y(0 to 2) <= m_y(1 to 3);
                m_y(3)      <= m_y(0);
                if w_ly = '1' then
                    m_y(3) <= unsigned(c_a(15 downto 6));
                end if;
            end if;

            -- m1 .. m4: the distance across (after a line: down), its square
            if s_av(11) = '1' then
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
            if s_av(14) = '0' and p_av(C_P - 4) = '0' then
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
            v_y  := m_w(11 downto 2);
            s_ow <= (v_y(9 downto 6) + 1) & v_y(5 downto 0);                  -- black = 64
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The processor. Four clocks an instruction: address of the instruction, instruction, address of the number, number; it is used in the
    -- first clock of the next one, which waits while a multiplication (32 or 30) or a shift (2 a place) runs. Starts over at every field start.
    -- It stands still in its first clock while others read its memory (c_hold, then c_gr).
    ---------------------------------------------------------------------------
    p_rpm : process(clk, c_a, c_ad, c_ts)
        variable v_d : std_logic_vector(15 downto 0);
    begin
        v_d := std_logic_vector(c_a(15 downto 0));
        if c_ad(8 downto 5) = "1111" then                                 -- (the bend's table: the slope was put aside)
            v_d(5 downto 0) := c_ts;
        end if;
        if rising_edge(clk) then
            if c_we = '1' then
                r_pm(to_integer(c_ad)) <= v_d;
            end if;
            s_pmq <= r_pm(to_integer(c_ra));
        end if;
    end process;

    c_ad(C_PMA - 1 downto 5) <= unsigned(c_ir(C_PMA - 1 downto 5));
    c_ad(4 downto 2) <= unsigned(c_ir(4 downto 2) or (c_xr(4 downto 2) and (4 downto 2 => c_ir(11) and c_ir(10))));
    c_ad(1) <= c_ir(1) or (c_ir(11) and c_xr(1));
    c_ad(0) <= c_ir(0) or (c_ir(10) and c_xr(0));
    c_ng    <= c_ir(13) and not c_ir(15) and not c_ir(14);                -- sub
    c_gr    <= c_hold when c_ph = 0 else '0';
    c_ra    <= w_pa when c_gr = '1' and w_hd = '1' else u_pa when c_gr = '1' else c_ad when c_ph(1) = '1' else c_pc;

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
                when 8      => c_in <= x"000" & "000" & w_on;
                when 9      => c_in <= "00000000000000" & s_sw(2) & s_sw(0);
                when 10     => c_in <= s_sw(2) & "0000000000000" & s_vc;
                when 11     => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 12     => c_in <= x"00" & s_slow & (not s_slow) & "000000";
                when 13     => c_in <= x"00" & '0' & s_slow & '1' & (not s_slow) & "0000";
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
    w_x   <= c_ow and c_ir(8) and c_ir(4);
    w_nc  <= c_ow and c_ir(8) and c_ir(2);
    w_fc  <= c_ow and c_ir(8) and c_ir(1);
    w_gw  <= c_ow and c_ir(8) and c_ir(0);
    w_cf  <= c_ow and c_ir(7) and c_ir(4);
    w_ck  <= c_ow and c_ir(7) and c_ir(3);
    w_rdy <= c_ow and c_ir(7) and c_ir(2);
    w_ts  <= c_ow and c_ir(7) and c_ir(1);
    w_lx  <= c_ow and c_ir(7) and c_ir(0);
    w_ly  <= c_ow and c_ir(6) and c_ir(4);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x   = '1' then c_xr <= std_logic_vector(c_a(4 downto 0)); end if;
            if w_ts  = '1' then c_ts <= std_logic_vector(c_a(5 downto 0)); end if;
            if w_nc  = '1' then s_nc <= unsigned(c_a(15 downto 9)); end if;
            if w_fc  = '1' then s_fc <= unsigned(c_a(12 downto 0)); end if;
            if w_gw  = '1' then s_gw <= unsigned(c_a(6 downto 0)); end if;
            if w_cf  = '1' then s_cf <= unsigned(c_a(6 downto 0)); end if;
            if w_ck  = '1' then s_ck <= unsigned(c_a(6 downto 0)); end if;
            if s_fld = '1' then
                c_rdy <= '0';
            elsif w_rdy = '1' then
                c_rdy <= '1';                                             -- factors and table for the rows on their way out are there
            end if;
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- Output: luma x 11/16 of the range (white 767), [1 2 1] / 4, black / neutral outside the line
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_y  : unsigned(13 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_c  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- C_E + 1
            if p_av(C_E) = '1' then                                       -- (outside the line the last pixel stays)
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
            if p_av(C_E + 2) = '0' then                                   -- the first pixel is its own neighbour on the left, as the last is on the right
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
