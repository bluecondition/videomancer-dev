-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Slipway
-- Author:              czartroniks
--
-- A slit-scan corridor: two walls of streaked, coloured light rush past on both sides of a glowing seam. A slit takes one upright line of the live
-- picture after another and draws it out along the walls; the live scene stands in front in false colours, its dark parts open to the corridor.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch (U / V swapped here: inside, U is Cb and V is Cr), source, camera strength, field start s_fld, counters
--   p_osc     the built-in picture for S11 = Osc
--   p_scn     the program's own scene (K6 at 0 %): a sphere over a horizon; the same running sum makes the corridor darker toward the rim
--   p_cpu     a tiny processor. Once a field: knobs, levels, clock, tilt, steps of the running sums. Then it is the writer: it reads the light at the
--             slit, 64 heights down the screen, and writes the next line of the walls. Its program is in this file, in the lines that start with
--             "--|"; the table r_pm below them is made from those lines. p_reg = what it hands out
--   p_col     the live picture in columns of 4 units: two running averages down the screen (r_st); the slit takes its light and colour here
--   p_get     the columns read back, levelled and drawn straight between: the smooth light n_l
--   p_plc     the place in the corridor: turned and scaled, by running sums; which wall, how far from the seam, how far along it
--   p_cor     the angle by CORDIC;  p_dep: the depth from tables;  p_adr: which moment, ray and height that is
--   r_b.., r_h..  the walls: 16 moments of 256 rays (brightness) and of 64 heights (light and colour), four banks each: all four neighbours at once
--   p_btw     straight between the neighbours
--   p_hea     brightness and the seam's light become heat; one table turns it into light, colour and white
--   p_sce     the scene in front: where it is lighter than K4's level; the dark line around it; the light of the rays on it
--   p_clr     the colours: a table of 64 steps of light for wall and scene, or the picture's own
--   p_mix     the products, white, a soft shoulder
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--   Three rings in block RAM carry what has to wait: A (depth's index, which wall) 6, B (the live light and colour, syncs) 31, C (seam, contrast,
--   syncs) 8 clocks.
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it. Clock by clock:
--   t5 light after source and camera strength;  t11 the place;  t13 which wall;  t15 the distance from the seam as octave and rest, t22 the depth
--   tables, t25 the depth;  t23 the angle;  t27 moment and ray, t28 addresses, t29 the walls' memories;  t32 between two rays, t34 between two moments;
--   t36 brightness after the gain, and the smooth light n_l;  t38 its square, the seam;  t40 index, t41 table of heat;  t42 index, t43 table of the
--   colours;  t45 .. t47 the products;  t50 the shoulder;  t52 out.
-- Lengths are in units: 1080-line pixels. A pixel is 2, 3 or 4 half units (1080 / 720 / SD); SD shows the middle 1440 units.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture slipway of program_top is
    -- K5 has names: at program load the firmware writes the start name as its number (0 .. 4); a turned knob or a preset
    -- writes a 0 .. 1023 position. s_lbl5 = the position, or the middle of the named one's zone until a position has come.
    signal s_lbl5  : std_logic_vector(9 downto 0) := (others => '0');
    signal s_live5_n : std_logic := '0';

    constant C_RGA : natural := 6;             -- the rings' lengths in clocks
    constant C_RGB : natural := 31;
    constant C_RGC : natural := 8;
    constant C_E   : natural := 50;            -- the last stage of the picture
    constant C_LAT : natural := C_E + 2;       -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)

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

    function f_par(t : unsigned(5 downto 0)) return unsigned is      -- 124 at 0, falling as a square to 0 at 63
        type t_sq is array (0 to 63) of unsigned(6 downto 0);
        variable r : t_sq;
    begin
        for i in 0 to 63 loop
            r(i) := to_unsigned(124 - (i * i) / 32, 7);
        end loop;
        return r(to_integer(t));
    end function;

    function f_sq5(t : unsigned(4 downto 0)) return unsigned is
        type t_sq is array (0 to 31) of unsigned(9 downto 0);
        variable r : t_sq;
    begin
        for i in 0 to 31 loop
            r(i) := to_unsigned(i * i, 10);
        end loop;
        return r(to_integer(t));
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

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_r24  is array (0 to 511)  of std_logic_vector(23 downto 0);
    type t_r8   is array (0 to 1023) of std_logic_vector(7 downto 0);
    type t_c8   is array (0 to 511)  of std_logic_vector(7 downto 0);
    constant C_PMA : natural := 10;                                                      -- the processor's memory: 2 ** C_PMA words
    type t_pm   is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    type t_v3   is array (0 to 2) of real;

    function f_smooth(a, b, x : real) return real is
        variable t : real;
    begin
        t := (x - a) / (b - a);
        if t < 0.0 then t := 0.0; end if;
        if t > 1.0 then t := 1.0; end if;
        return t * t * (3.0 - 2.0 * t);
    end function;

    -- the distance from the seam that entry i of the depth tables stands for: 3 bits of octave, 5 bits of place in it
    function f_da(i : natural) return real is
        variable e, m : natural;
    begin
        e := i / 32;
        m := i mod 32;
        if e < 2 then
            return real(i) / 2.0;
        end if;
        return real(32 + m) * (2.0 ** (e - 2));
    end function;

    -- depth: 13 moments at 43 units and nearer, falling as 1 / distance; 128 a moment, 11 bits; how much less the next entry has, in twos, 5 bits
    function f_d1 return t_r16 is
        type t_m is array (0 to 256) of real;
        variable m : t_m;
        variable r : t_r16;
        variable a, d : integer;
    begin
        for i in 0 to 256 loop
            if i < 87 and f_da(i) < 43.0 then
                m(i) := 13.0;
            else
                m(i) := 559.0 / f_da(i);
            end if;
        end loop;
        for i in 0 to 255 loop
            a := integer(m(i) * 128.0);
            d := integer((m(i) - m(i + 1)) * 64.0);
            if d > 31 then d := 31; end if;
            r(i) := std_logic_vector(to_unsigned(a, 11)) & std_logic_vector(to_unsigned(d, 5));
        end loop;
        return r;
    end function;

    -- the seam's light, 1020 = 3.35; the contrast of the rays, which fades near the seam, 31 = 1
    function f_d2 return t_r16 is
        variable r : t_r16;
        variable a : real;
        variable g, f : integer;
    begin
        for i in 0 to 255 loop
            a := (f_da(i) + f_da(i + 1)) / 2.0;
            g := integer((2.6 * exp(-a / 8.0) + 0.75 * exp(-a / 48.0)) / 3.35 * 1020.0);
            if g > 1020 then g := 1020; end if;
            f := integer(31.0 * f_smooth(6.0, 110.0, a));
            r(i) := std_logic_vector(to_unsigned(g, 10)) & std_logic_vector(to_unsigned(f, 5)) & '0';
        end loop;
        return r;
    end function;

    -- heat (index: 1/256 up to .5, 1/64 up to 1.5, 1/16 beyond): how much light, 173 = 1; how much white, 176 = 1
    function f_ht return t_r16 is
        variable r : t_r16;
        variable h, w, a : real;
    begin
        for i in 0 to 255 loop
            if i < 128 then
                h := real(i) / 256.0;
            elsif i < 192 then
                h := (128.0 + (real(i - 128) + 0.5) * 4.0) / 256.0;
            else
                h := (384.0 + (real(i - 192) + 0.5) * 16.0) / 256.0;
            end if;
            h := h + 0.03;
            w := 0.96 * f_smooth(1.5, 5.0, h);
            a := 1.48 * (1.0 - exp(-1.18 * h)) * (1.0 - w);
            r(i) := std_logic_vector(to_unsigned(integer(a * 173.2), 8)) & std_logic_vector(to_unsigned(integer(w * 176.0), 8));
        end loop;
        return r;
    end function;

    -- the colours: red, green, blue of light l (0 .. 1) for Rainbow, Ice, Fire, Black and White; on the wall or in the scene
    function f_3(a, b, c : t_v3; l : real) return t_v3 is
        variable r : t_v3;
        variable t : real;
    begin
        for k in 0 to 2 loop
            if l < 0.5 then
                t := l * 2.0;
                r(k) := a(k) + (b(k) - a(k)) * t;
            else
                t := l * 2.0 - 1.0;
                if t > 1.0 then t := 1.0; end if;
                r(k) := b(k) + (c(k) - b(k)) * t;
            end if;
        end loop;
        return r;
    end function;

    function f_col(th : natural; fig : boolean; l : real) return t_v3 is
        variable r : t_v3;
        variable h, v : real;
    begin
        if fig then
            case th is
                when 0 =>
                    if l < 0.30 then
                        r := f_3((0.08, 0.02, 0.20), (0.42, 0.20, 0.26), (0.42, 0.20, 0.26), l / 0.60);
                    elsif l < 0.55 then
                        r := f_3((0.42, 0.20, 0.26), (0.68, 0.66, 0.26), (0.68, 0.66, 0.26), (l - 0.30) / 0.50);
                    elsif l < 0.82 then
                        r := f_3((0.68, 0.66, 0.26), (0.28, 0.78, 0.50), (0.28, 0.78, 0.50), (l - 0.55) / 0.54);
                    else
                        r := f_3((0.28, 0.78, 0.50), (0.80, 1.00, 0.80), (0.80, 1.00, 0.80), (l - 0.82) / 0.36);
                    end if;
                when 1      => r := f_3((0.20, 0.03, 0.10), (1.00, 0.36, 0.22), (1.00, 0.95, 0.80), l);
                when 2      => r := f_3((0.03, 0.05, 0.14), (0.22, 0.45, 0.62), (0.92, 1.00, 1.00), l);
                when others => r := (l, l, l);
            end case;
        else
            case th is
                when 0 =>
                    for k in 0 to 2 loop
                        h := 0.74 + 0.42 * l + real((3 - k) mod 3) / 3.0;
                        h := abs((h - floor(h)) * 6.0 - 3.0) - 1.0;
                        if h < 0.0 then h := 0.0; end if;
                        if h > 1.0 then h := 1.0; end if;
                        r(k) := (1.0 + (h - 1.0) * 0.96) * (0.55 + 0.6 * l);
                    end loop;
                when 1 =>
                    r := f_3((0.05, 0.02, 0.42), (0.00, 0.55, 1.00), (0.75, 1.00, 1.00), l);
                    for k in 0 to 2 loop r(k) := r(k) * (0.35 + 0.95 * l); end loop;
                when 2 =>
                    r := f_3((0.45, 0.00, 0.05), (1.00, 0.28, 0.00), (1.00, 0.92, 0.45), l);
                    for k in 0 to 2 loop r(k) := r(k) * (0.35 + 0.95 * l); end loop;
                when others =>
                    v := 0.15 + 1.1 * l;
                    r := (v, v, v);
            end case;
        end if;
        return r;
    end function;

    -- light, 132 = 1; address: colours 2, scene 1, light 6
    function f_c1 return t_c8 is
        variable r : t_c8;
        variable c : t_v3;
        variable y : integer;
    begin
        for i in 0 to 511 loop
            c := f_col(i / 128, (i / 64) mod 2 = 1, real(i mod 64) * 4.0 / 255.0);
            y := integer((0.299 * c(0) + 0.587 * c(1) + 0.114 * c(2)) * 132.0);
            if y > 255 then y := 255; end if;
            r(i) := std_logic_vector(to_unsigned(y, 8));
        end loop;
        return r;
    end function;

    -- colour, 149.2 = 1 on the wall, 162.3 in the scene; address: colours 2, scene 1, light 5, Cr
    function f_c2 return t_c8 is
        variable r : t_c8;
        variable c : t_v3;
        variable y, k : real;
        variable v : integer;
    begin
        for i in 0 to 511 loop
            c := f_col(i / 128, (i / 64) mod 2 = 1, real((i / 2) mod 32) * 8.0 / 255.0);
            y := 0.299 * c(0) + 0.587 * c(1) + 0.114 * c(2);
            k := 149.2;
            if (i / 64) mod 2 = 1 then k := 162.3; end if;
            if i mod 2 = 1 then
                v := integer((c(0) - y) * 0.713 * k);
            else
                v := integer((c(2) - y) * 0.564 * k);
            end if;
            if v > 127 then v := 127; end if;
            if v < -127 then v := -127; end if;
            r(i) := std_logic_vector(to_signed(v, 8));
        end loop;
        return r;
    end function;

    signal r_ra, r_rb, r_rc : t_r16 := (others => (others => '0'));   -- the rings
    signal r_st  : t_r24  := (others => (others => '0'));   -- two running averages a column
    signal r_b00, r_b01, r_b10, r_b11 : t_r8 := (others => (others => '0'));    -- rays: even / odd ray, even / odd moment
    signal r_h00, r_h01, r_h10, r_h11 : t_r16 := (others => x"0210");           -- heights: the same; light 6, Cb 5, Cr 5 (16 = none)
    signal r_d1  : t_r16  := f_d1;                          -- depth
    signal r_d2  : t_r16  := f_d2;                          -- the seam's light, the rays' contrast
    signal r_ht  : t_r16  := f_ht;                          -- heat
    signal r_c1  : t_c8   := f_c1;                          -- colours: light
    signal r_c2  : t_c8   := f_c2;                          -- colours: Cb, Cr

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536;  shr n;  jmp, jn (a < 0), jp (a >= 0);  <name an input, >name an output
    --   [x] [b] [c]: the index register is OR-ed into the address (all of it, its lowest bit, the others)
    --
    --| .in  k1 0
    --| .in  k2 1
    --| .in  k3 2
    --| .in  k4 3
    --| .in  k5 4
    --| .in  k6 5
    --| .in  rnd 6               ; 15 random bits
    --| .in  p12 7
    --| .in  n 8                 ; places counted beyond a bound, 0 .. 512
    --| .in  ln 9                ; the line, x 16
    --| .in  cls 10              ; 0 = 1080 lines, 1 = 720, 2 = 576, 3 = 480; + 4: interlaced
    --| .in  ft 11               ; sixtieths of a second in a field: 1 or 2
    --| .in  sl 12               ; the light at the slit, x 8
    --| .in  au 13               ; sums of its colour, x 8
    --| .in  av 14
    --| .in  sw 15               ; bit 0 S9, bit 1 S10, below 0: S11
    --| .in  sta 256             ; the ray's old brightness
    --| .out b 8 4               ; the ray's new one, to the wall and to the state; on to the next ray
    --| .out x 8 3
    --| .out thr 8 2
    --| .out low 8 1
    --| .out g 8 0
    --| .out nc 7 4
    --| .out fc 7 3
    --| .out wd 7 2              ; words, one behind the other: slit, level, rays, own scene, two steps a pixel, two a line
    --| .out by 7 1              ; bytes: colours, rim, fade, two for the light on the scene, gain, seam
    --| .out go 7 0              ; the running sums a line: to 0, then 256 steps
    --| .out f 6 4               ; how far the clock is inside its moment
    --| .out hb 6 3              ; the moment shown at the far end, the one being written
    --| .out hw 6 2
    --| .out lq 6 1
    --| .out hl 6 0              ; a height's light, Cb; then Cr with the order to write
    --| .out hu 5 4
    --| .out h 5 3
    --| .out ca 5 2              ; clear the sums
    --|
    --|         jmp  field
    --|
    --| .data
    --| .align 8                 ; (the index has three bits; a table of four that starts 4 behind a multiple of 8 does not see the third)
    --| h:      13107, 8191, 16384, 18022, 8192, 32736, 0, 18022      ; the knobs, held: K1 .. K6, -, P12
    --| s:      13107, 8191, 16384, 18022, 8192, 32736, 0, 18022      ; gliding
    --| st:     512, 512, 0, 0, 0, 0, 512, 512
    --| m1:     5284, 7926, 9907, 11889, 10568, 15852, 19815, 23777    ; a line's step
    --| bh:     268, 179, 143, 119, 134, 89, 71, 59                    ; a height's lines, x 16 (a little less: the last one is early)
    --| cg:     3533, 5307, 6657, 7995, 7067, 10614, 13312, 15990      ; its colour's gain
    --| cnt:    0, 0, 0, 0                                             ; the noises: steps left, where, how fast, 65536 / length, length, height
    --| m0:     10568, 15852, 21135, 21135                             ; a pixel's step, the picture's left and upper half
    --| vl:     6000, 5000, 600, 400
    --| m2:     19804, 19799, 14840, 14840
    --| slo:    0, 0, 0, 0
    --| m3:     11135, 11130, 11126, 11123
    --| rcp:    2979, 9362, 13107, 32767
    --| ox:     14944, 14736, 10688, 10688                             ; own scene: the middle from the left, 16 a unit; steps
    --| per:    21, 6, 4, 1
    --| ou:     16384, 24576, 32767, 32767
    --| am:     26214, 22938, 2334, 1556
    --| sw1:    806, 717, 605, 605                                     ; the slit's way
    --| nq:     0, 0, 0, 0
    --| rf:     30, 39, 46, 46                                         ; the fade near the middle, by the pixel's size
    --| na:     0, 0, 0, 0
    --| nc:     0, 0, 27100, 23900
    --| nm:     0, 0, 4200, 5600
    --| nb:     0, 0, 0, 20000
    --| c61:    0, 61, 122, 0
    --| ea:     0, 0, 0, 0
    --| em:     7754, 8640, 7754, 0
    --| tg:     4096, 4096
    --| us:     4096, 4096
    --| w:      0, 0, 0, 0
    --| an:     0, 0
    --| sn:     0, 32767
    --| ho:     2, 0, 0, 0 
    --| s9t:    0, -1
    --| r:      23000
    --| g:      5836
    --| lw:     4096
    --| ph:     0
    --| fc:     0
    --| p:      -32768
    --| rdy:    0
    --| fil:    -16
    --| src:    0
    --| head:   0
    --| sp:     -13000
    --| sc:     8336
    --| ss:     0
    --| rl:     0
    --| xv:     0
    --| cn:     0
    --| t:      0
    --| u:      0
    --| v:      0
    --| kq:     0
    --| pm:     0
    --| lm:     0
    --| xm:     0
    --| ym:     0
    --| grv:    0
    --| sxx:    0
    --| syx:    0
    --| lsx:    0
    --| lsy:    0
    --| lqa:    0
    --| bn:     0
    --| rc:     0
    --| k:      0
    --| tl:     0
    --| zero:   0
    --| one:    1
    --| two:    2
    --| three:  3
    --| seven:  7
    --| mone:   -1
    --| cn16:   -16
    --| cmin:   -32768
    --| c4:     4
    --| c15:    15
    --| c63:    63
    --| c93:    93
    --| c104:   104
    --| c110:   110
    --| c128:   128
    --| c129:   129
    --| c172:   172
    --| c200:   200
    --| c256:   256
    --| c512:   512
    --| c584:   584
    --| c800:   800
    --| c819:   819
    --| c992:   992
    --| c1489:  1489
    --| c1656:  1656
    --| c3121:  3121
    --| c1984:  1984
    --| c2047:  2047
    --| c2048:  2048
    --| c4096:  4096
    --| c11059: 11059
    --| c5915:  5915
    --| c6258:  6258
    --| c28016: 28016
    --| c14746: 14746
    --| c16384: 16384
    --| c18022: 18022
    --| c18317: 18317
    --| c9601:  9601
    --| c20316: 20316
    --| cm10620: -10620
    --| c25166: 25166
    --| c25362: 25362
    --| c29112: 29112
    --| c8640:  8640
    --| cmax:   25952
    --| c7fff:  16#7FFF#
    --| .code
    --|
    --| ; ---- once a field
    --| field:  ld   fc                  ; time in sixtieths of a second
    --|         add  <ft
    --|         st   fc
    --|         st   >fc
    --|
    --| ; the knobs, 32 a count: a held one follows once it is 4 or more counts away; the gliding ones run after them
    --|         ld   seven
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
    --|         sub  s[x]
    --|         shr  3
    --|         add  s[x]
    --|         st   s[x]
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
    --|         sub  c200                ; 200 of the places counted are enough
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
    --| lnext:  ld   ph                  ; the bound for the next count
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
    --|         st   lw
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
    --|         ld   c7fff               ; what is left of the camera's strength, in 64 steps
    --|         sub  s+5
    --|         add  c256
    --|         st   >nc
    --|
    --| ; three powers: 7.5^-K1, 9.6^(K2-1), 7.5^(K1-1), each (1 - c x)^16
    --|         ld   s
    --|         st   ea
    --|         ld   c7fff
    --|         sub  s
    --|         st   ea+2
    --|         ld   c7fff
    --|         sub  s+1
    --|         st   ea+1
    --|         ld   two
    --| ex1:    st   xv
    --|         st   >x
    --|         ld   ea[x]
    --|         mul  em[x]
    --|         st   t
    --|         ld   c7fff
    --|         sub  t
    --|         st   t
    --|         ld   three
    --| ex2:    st   cn
    --|         ld   t
    --|         add  t
    --|         mul  t
    --|         st   t
    --|         ld   cn
    --|         sub  one
    --|         jp   ex2
    --|         ld   t
    --|         st   ea[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   ex1
    --|
    --| ; the clock's step in 1/60 s, 32768 = a moment: (.7 + 12.3 P12^2) (K0 / 516)^.6 lengths a second, 13 moments in 12 lengths
    --|         ld   s+7
    --|         add  s+7
    --|         mul  s+7
    --|         st   t
    --|         add  t
    --|         mul  c29112
    --|         add  c1656
    --|         st   u
    --|         ld   ea+2
    --|         add  ea+2
    --|         mul  c25166
    --|         add  c5915
    --|         st   t
    --|         ld   u
    --|         mul  t
    --|         st   w+1
    --|         add  w+1
    --|         st   w+2
    --|
    --| ; another source: the corridor fills anew, one moment a field
    --|         ld   <sw
    --|         shr  15
    --|         st   t
    --|         sub  src
    --|         jn   src1
    --|         sub  one
    --|         jn   src2
    --| src1:   ld   t
    --|         st   src
    --|         ld   cn16
    --|         st   fil
    --| src2:
    --| ; the clock p runs from -32768 to 0; then the line that was prepared moves in, and the next one is due. If it is not ready the clock waits
    --|         ld   <ft
    --|         st   >x
    --|         ld   p
    --|         add  w[x]
    --|         jn   pha
    --|         st   t
    --|         ld   rdy
    --|         jn   phb
    --|         ld   mone
    --|         jmp  pha
    --| phb:    ld   t
    --|         add  cmin
    --|         st   p
    --|         jmp  step
    --| pha:    st   p
    --|         ld   fil
    --|         jp   keep
    --|         ld   rdy
    --|         jp   keep
    --| step:   ld   head
    --|         add  one
    --|         st   head
    --|         ld   sp                  ; the slit wanders: there and back in 80 moments
    --|         add  c819
    --|         st   sp
    --|         ld   zero
    --|         st   rdy
    --|         ld   fil
    --|         jp   keep
    --|         add  one
    --|         st   fil
    --| keep:   ld   p
    --|         st   >f
    --|         ld   <sw
    --|         st   >x
    --|         ld   head
    --|         add  ho[c]
    --|         st   >hb
    --|         ld   head
    --|         add  one
    --|         st   >hw
    --|
    --| ; the tilt: K3, a slow sway, S9's turning (back to 0 when it is off). 65536 = a turn
    --|         ld   sc
    --|         shr  7
    --|         add  ss
    --|         st   ss
    --|         shr  7
    --|         st   t
    --|         ld   sc
    --|         sub  t
    --|         st   sc
    --|         ld   s9t[b]
    --|         jp   rol1
    --|         ld   <ft
    --|         st   >x
    --|         ld   rl
    --|         add  c61[x]
    --|         jmp  rol4
    --| rol1:   ld   rl
    --|         sub  one
    --|         jn   rol2
    --|         ld   rl
    --|         shr  4
    --|         add  one
    --|         jmp  rol3
    --| rol2:   ld   rl
    --|         shr  4
    --| rol3:   st   t
    --|         ld   rl
    --|         sub  t
    --| rol4:   st   rl
    --|         ld   ss
    --|         shr  4
    --|         add  rl
    --|         add  s+2
    --|         sub  c16384
    --|         st   an
    --|         add  c16384
    --|         st   an+1
    --| ; sine and cosine: p = 4 x (1 - |x|), then p (.774 + .225 |p|)
    --|         ld   one
    --| si1:    st   xv
    --|         st   >x
    --|         ld   an[b]
    --|         jn   si2
    --|         ld   c7fff
    --|         sub  an[b]
    --|         jmp  si3
    --| si2:    sub  cmin
    --| si3:    st   u
    --|         add  u
    --|         mul  an[b]
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         jp   si4
    --|         ld   zero
    --|         sub  t
    --| si4:    mul  c14746
    --|         add  c25362
    --|         st   u
    --|         add  u
    --|         mul  t
    --|         st   sn[b]
    --|         ld   xv
    --|         sub  one
    --|         jp   si1
    --|
    --| ; the place: twice the steps a pixel and a line and twice the way to the upper left corner, all x 7.5^-K1
    --|         ld   <cls
    --|         st   >x
    --|         ld   ea
    --|         add  ea
    --|         st   kq
    --|         mul  m0[x]
    --|         st   t
    --|         add  t
    --|         st   pm
    --|         ld   kq
    --|         mul  m1[x]
    --|         st   t
    --|         add  t
    --|         st   lm
    --|         ld   kq
    --|         mul  m2[x]
    --|         st   t
    --|         add  t
    --|         st   xm
    --|         ld   kq
    --|         mul  m3[x]
    --|         st   t
    --|         add  t
    --|         st   ym
    --| ; own scene: a sphere that goes round slowly; its square of the distance less the radius's, / 64, at the upper left. Less of it with the camera on: then it is
    --| ; the rim's darkness, in the middle
    --|         ld   c7fff
    --|         sub  s+5
    --|         st   u
    --|         mul  ss
    --|         add  ox[x]
    --|         st   v
    --|         mul  v
    --|         st   t
    --|         ld   u
    --|         mul  sc
    --|         shr  1
    --|         add  c8640
    --|         st   u
    --|         mul  u
    --|         add  t
    --|         st   t
    --|         add  t
    --|         sub  c800
    --|         st   >lq                 ; first a 256th of the sum
    --|         ld   v
    --|         mul  ou[x]
    --|         st   v
    --|         ld   u
    --|         shr  3
    --|         add  u
    --|         add  u
    --|         add  u
    --|         mul  m1[x]
    --|         st   lqa                 ; then the first line's step
    --| ; where the first line starts
    --|         ld   ym
    --|         mul  sn+1
    --|         st   t
    --|         ld   xm
    --|         mul  sn
    --|         sub  t
    --|         st   >wd
    --|         ld   xm
    --|         mul  sn+1
    --|         st   t
    --|         ld   ym
    --|         mul  sn
    --|         add  t
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --|         st   >wd
    --|         st   >go
    --| ; (256 clocks from here to the next words)
    --|         ld   pm
    --|         mul  sn+1
    --|         st   sxx
    --|         ld   pm
    --|         mul  sn
    --|         st   syx
    --|         ld   lm
    --|         mul  sn
    --|         st   lsx
    --|         ld   lm
    --|         mul  sn+1
    --|         st   lsy
    --|         ld   s+7
    --|         mul  c172
    --|         add  c129
    --|         st   grv
    --| ; bytes: colours, rim, fade near the middle (less), the light of the rays on the scene (less; most), gain (less), seam
    --|         ld   h+4
    --|         shr  2
    --|         add  h+4
    --|         shr  13
    --|         st   >by
    --|         ld   grv
    --|         mul  c9601
    --|         st   >by
    --|         ld   s+1
    --|         mul  c104
    --|         st   t
    --|         ld   s
    --|         mul  c93
    --|         sub  t
    --|         sub  rf[x]
    --|         st   >by
    --|         ld   grv
    --|         mul  cm10620
    --|         st   >by
    --|         ld   grv
    --|         mul  c18317
    --|         st   >by
    --|         ld   zero
    --|         sub  grv
    --|         shr  1
    --|         st   >by
    --|         ld   s+7
    --|         mul  c110
    --|         add  c15
    --|         st   >by
    --| ; words
    --|         ld   sp
    --|         jp   sli1
    --|         ld   zero
    --|         sub  sp
    --| sli1:   add  c3121
    --|         mul  sw1[x]
    --|         st   >wd
    --|         ld   s+3
    --|         mul  c1984
    --|         sub  c992
    --|         st   >wd
    --|         ld   ea+1
    --|         mul  c6258
    --|         st   >wd
    --|         ld   zero
    --|         sub  v
    --|         st   >wd
    --|         ld   sxx
    --|         st   >wd
    --|         ld   zero
    --|         sub  syx
    --|         st   >wd
    --|         ld   lsy
    --|         st   >wd
    --|         ld   lsx
    --|         st   >wd
    --|         ld   zero
    --|         sub  lqa
    --|         st   >lq
    --|
    --| ; ---- the writer: the next line of light, if it is not there yet. 64 heights down the screen, 256 rays
    --|         ld   rdy
    --|         jn   halt
    --|         ld   two                 ; the heights' noise goes on from moment to moment
    --|         st   >x
    --|         ld   nm+2
    --|         add  nb+2
    --|         st   nb+2
    --|         st   nq+2
    --|         ld   nm+3
    --|         add  nb+3
    --|         st   nb+3
    --|         st   nq+3
    --|         ld   zero
    --|         st   cnt+2
    --|         st   cnt+3
    --|         st   na+2
    --|         st   na+3
    --|         ld   <cls
    --|         st   >x
    --|         ld   bh[x]
    --|         shr  1
    --|         st   tl
    --|         st   >ca
    --|         ld   c63
    --| band:   st   bn
    --| wait:   ld   <ln                 ; the middle of the band has passed the slit
    --|         sub  tl
    --|         jn   wait
    --| ; the height's light: .62 of the slit's, .95 of noise (2048 = 1)
    --|         ld   <sl
    --|         sub  lw
    --|         jp   wr1
    --|         ld   zero
    --| wr1:    mul  g
    --|         st   t
    --|         sub  c2047
    --|         jn   wr2
    --|         ld   c2047
    --|         st   t
    --| wr2:    ld   t
    --|         add  t
    --|         mul  c20316
    --|         add  vl+2
    --|         add  vl+3
    --|         sub  c584
    --|         jp   wr3
    --|         ld   zero
    --| wr3:    st   t
    --|         sub  c2047
    --|         jn   wr4
    --|         ld   c2047
    --|         st   t
    --| wr4:    ld   t
    --|         st   >hl
    --| ; its colour, 8 a step; made smaller until it is inside the ring
    --|         ld   cg[x]
    --|         mul  <au
    --|         st   u
    --|         st   k
    --|         jp   ri1
    --|         ld   zero
    --|         sub  u
    --|         st   k
    --| ri1:    ld   cg[x]
    --|         mul  <av
    --|         st   v
    --|         st   >ca
    --|         jp   ri2
    --|         ld   zero
    --|         sub  v
    --| ri2:    add  k
    --|         jmp  ri5
    --| ri3:    sub  c110
    --|         jn   ri4
    --|         ld   u                   ; half
    --|         shr  1
    --|         st   u
    --|         ld   v
    --|         shr  1
    --|         st   v
    --|         ld   k
    --|         shr  1
    --|         jmp  ri5
    --| ri4:    ld   u                   ; three quarters
    --|         shr  2
    --|         st   t
    --|         ld   u
    --|         sub  t
    --|         st   u
    --|         ld   v
    --|         shr  2
    --|         st   t
    --|         ld   v
    --|         sub  t
    --|         st   v
    --|         ld   k
    --|         shr  2
    --|         st   t
    --|         ld   k
    --|         sub  t
    --| ri5:    st   k
    --|         sub  c110
    --|         jp   ri3
    --|         ld   u
    --|         add  c4
    --|         shr  3
    --|         st   >hu
    --|         ld   v
    --|         add  c4
    --|         shr  3
    --|         st   >h
    --| ; four rays
    --|         ld   three
    --|         st   rc
    --| ; the noises go one on, the heights' two with the first ray: random heights every 22 and 7 rays, straight between; a wave each for the heights, every 5 and 2
    --| nz:     st   xv
    --|         st   >x
    --|         ld   cnt[x]
    --|         sub  one
    --|         jp   nz1
    --|         ld   xv
    --|         sub  two
    --|         jp   nz3
    --|         ld   <rnd
    --|         jmp  nz4
    --| nz3:    ld   na[x]
    --|         add  nc[x]
    --|         st   na[x]
    --|         add  nq[x]
    --|         st   nq[x]
    --|         ld   nq[x]
    --|         jp   nz4
    --|         ld   zero
    --|         sub  nq[x]
    --| nz4:    mul  am[x]
    --|         sub  vl[x]
    --|         st   t
    --|         ld   rcp[x]
    --|         mul  t
    --|         st   slo[x]
    --|         ld   per[x]
    --| nz1:    st   cnt[x]
    --|         ld   vl[x]
    --|         add  slo[x]
    --|         st   vl[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   nz
    --| ; the ray: .55 of the moment before, .45 of (.40 broad + .35 middle + .25 fine)^2 x 1.9; one in 22 is a needle: + 1.5
    --|         ld   <rnd
    --|         shr  2
    --|         add  vl
    --|         add  vl+1
    --|         st   t
    --|         add  t
    --|         mul  t
    --|         mul  c28016
    --|         st   u
    --|         ld   <rnd
    --|         sub  c1489
    --|         jp   nd1
    --|         ld   u
    --|         add  c11059
    --|         st   u
    --| nd1:    ld   <sta
    --|         add  <sta
    --|         mul  c18022
    --|         add  u
    --|         st   u
    --|         sub  c7fff
    --|         jn   nd2
    --|         ld   c7fff
    --|         st   u
    --| nd2:    ld   u
    --|         st   >b
    --|         ld   rc
    --|         sub  one
    --|         st   rc
    --|         jn   rays
    --|         ld   one
    --|         jmp  nz
    --| rays:   ld   <cls
    --|         st   >x
    --|         ld   tl
    --|         add  bh[x]
    --|         st   tl
    --|         ld   bn
    --|         sub  one
    --|         jp   band
    --|         ld   mone
    --|         st   rdy
    --| halt:   jmp  halt
    ---------------------------------------------------------------------------
    signal r_pm  : t_pm := (
        -- <<< made from the lines above
        x"C0F0",  -- 000        jmp  field
        x"0000",  -- 001
        x"0000",  -- 002
        x"0000",  -- 003
        x"0000",  -- 004
        x"0000",  -- 005
        x"0000",  -- 006
        x"0000",  -- 007
        x"3333",  -- 008 h      13107, 8191, 16384, 18022, 8192, 32736, 0, 18022
        x"1FFF",  -- 009        13107, 8191, 16384, 18022, 8192, 32736, 0, 18022
        x"4000",  -- 010        13107, 8191, 16384, 18022, 8192, 32736, 0, 18022
        x"4666",  -- 011        13107, 8191, 16384, 18022, 8192, 32736, 0, 18022
        x"2000",  -- 012        13107, 8191, 16384, 18022, 8192, 32736, 0, 18022
        x"7FE0",  -- 013        13107, 8191, 16384, 18022, 8192, 32736, 0, 18022
        x"0000",  -- 014        13107, 8191, 16384, 18022, 8192, 32736, 0, 18022
        x"4666",  -- 015        13107, 8191, 16384, 18022, 8192, 32736, 0, 18022
        x"3333",  -- 016 s      13107, 8191, 16384, 18022, 8192, 32736, 0, 18022
        x"1FFF",  -- 017        13107, 8191, 16384, 18022, 8192, 32736, 0, 18022
        x"4000",  -- 018        13107, 8191, 16384, 18022, 8192, 32736, 0, 18022
        x"4666",  -- 019        13107, 8191, 16384, 18022, 8192, 32736, 0, 18022
        x"2000",  -- 020        13107, 8191, 16384, 18022, 8192, 32736, 0, 18022
        x"7FE0",  -- 021        13107, 8191, 16384, 18022, 8192, 32736, 0, 18022
        x"0000",  -- 022        13107, 8191, 16384, 18022, 8192, 32736, 0, 18022
        x"4666",  -- 023        13107, 8191, 16384, 18022, 8192, 32736, 0, 18022
        x"0200",  -- 024 st     512, 512, 0, 0, 0, 0, 512, 512
        x"0200",  -- 025        512, 512, 0, 0, 0, 0, 512, 512
        x"0000",  -- 026        512, 512, 0, 0, 0, 0, 512, 512
        x"0000",  -- 027        512, 512, 0, 0, 0, 0, 512, 512
        x"0000",  -- 028        512, 512, 0, 0, 0, 0, 512, 512
        x"0000",  -- 029        512, 512, 0, 0, 0, 0, 512, 512
        x"0200",  -- 030        512, 512, 0, 0, 0, 0, 512, 512
        x"0200",  -- 031        512, 512, 0, 0, 0, 0, 512, 512
        x"14A4",  -- 032 m1     5284, 7926, 9907, 11889, 10568, 15852, 19815, 23777
        x"1EF6",  -- 033        5284, 7926, 9907, 11889, 10568, 15852, 19815, 23777
        x"26B3",  -- 034        5284, 7926, 9907, 11889, 10568, 15852, 19815, 23777
        x"2E71",  -- 035        5284, 7926, 9907, 11889, 10568, 15852, 19815, 23777
        x"2948",  -- 036        5284, 7926, 9907, 11889, 10568, 15852, 19815, 23777
        x"3DEC",  -- 037        5284, 7926, 9907, 11889, 10568, 15852, 19815, 23777
        x"4D67",  -- 038        5284, 7926, 9907, 11889, 10568, 15852, 19815, 23777
        x"5CE1",  -- 039        5284, 7926, 9907, 11889, 10568, 15852, 19815, 23777
        x"010C",  -- 040 bh     268, 179, 143, 119, 134, 89, 71, 59
        x"00B3",  -- 041        268, 179, 143, 119, 134, 89, 71, 59
        x"008F",  -- 042        268, 179, 143, 119, 134, 89, 71, 59
        x"0077",  -- 043        268, 179, 143, 119, 134, 89, 71, 59
        x"0086",  -- 044        268, 179, 143, 119, 134, 89, 71, 59
        x"0059",  -- 045        268, 179, 143, 119, 134, 89, 71, 59
        x"0047",  -- 046        268, 179, 143, 119, 134, 89, 71, 59
        x"003B",  -- 047        268, 179, 143, 119, 134, 89, 71, 59
        x"0DCD",  -- 048 cg     3533, 5307, 6657, 7995, 7067, 10614, 13312, 15990
        x"14BB",  -- 049        3533, 5307, 6657, 7995, 7067, 10614, 13312, 15990
        x"1A01",  -- 050        3533, 5307, 6657, 7995, 7067, 10614, 13312, 15990
        x"1F3B",  -- 051        3533, 5307, 6657, 7995, 7067, 10614, 13312, 15990
        x"1B9B",  -- 052        3533, 5307, 6657, 7995, 7067, 10614, 13312, 15990
        x"2976",  -- 053        3533, 5307, 6657, 7995, 7067, 10614, 13312, 15990
        x"3400",  -- 054        3533, 5307, 6657, 7995, 7067, 10614, 13312, 15990
        x"3E76",  -- 055        3533, 5307, 6657, 7995, 7067, 10614, 13312, 15990
        x"0000",  -- 056 cnt    0, 0, 0, 0
        x"0000",  -- 057        0, 0, 0, 0
        x"0000",  -- 058        0, 0, 0, 0
        x"0000",  -- 059        0, 0, 0, 0
        x"2948",  -- 060 m0     10568, 15852, 21135, 21135
        x"3DEC",  -- 061        10568, 15852, 21135, 21135
        x"528F",  -- 062        10568, 15852, 21135, 21135
        x"528F",  -- 063        10568, 15852, 21135, 21135
        x"1770",  -- 064 vl     6000, 5000, 600, 400
        x"1388",  -- 065        6000, 5000, 600, 400
        x"0258",  -- 066        6000, 5000, 600, 400
        x"0190",  -- 067        6000, 5000, 600, 400
        x"4D5C",  -- 068 m2     19804, 19799, 14840, 14840
        x"4D57",  -- 069        19804, 19799, 14840, 14840
        x"39F8",  -- 070        19804, 19799, 14840, 14840
        x"39F8",  -- 071        19804, 19799, 14840, 14840
        x"0000",  -- 072 slo    0, 0, 0, 0
        x"0000",  -- 073        0, 0, 0, 0
        x"0000",  -- 074        0, 0, 0, 0
        x"0000",  -- 075        0, 0, 0, 0
        x"2B7F",  -- 076 m3     11135, 11130, 11126, 11123
        x"2B7A",  -- 077        11135, 11130, 11126, 11123
        x"2B76",  -- 078        11135, 11130, 11126, 11123
        x"2B73",  -- 079        11135, 11130, 11126, 11123
        x"0BA3",  -- 080 rcp    2979, 9362, 13107, 32767
        x"2492",  -- 081        2979, 9362, 13107, 32767
        x"3333",  -- 082        2979, 9362, 13107, 32767
        x"7FFF",  -- 083        2979, 9362, 13107, 32767
        x"3A60",  -- 084 ox     14944, 14736, 10688, 10688
        x"3990",  -- 085        14944, 14736, 10688, 10688
        x"29C0",  -- 086        14944, 14736, 10688, 10688
        x"29C0",  -- 087        14944, 14736, 10688, 10688
        x"0015",  -- 088 per    21, 6, 4, 1
        x"0006",  -- 089        21, 6, 4, 1
        x"0004",  -- 090        21, 6, 4, 1
        x"0001",  -- 091        21, 6, 4, 1
        x"4000",  -- 092 ou     16384, 24576, 32767, 32767
        x"6000",  -- 093        16384, 24576, 32767, 32767
        x"7FFF",  -- 094        16384, 24576, 32767, 32767
        x"7FFF",  -- 095        16384, 24576, 32767, 32767
        x"6666",  -- 096 am     26214, 22938, 2334, 1556
        x"599A",  -- 097        26214, 22938, 2334, 1556
        x"091E",  -- 098        26214, 22938, 2334, 1556
        x"0614",  -- 099        26214, 22938, 2334, 1556
        x"0326",  -- 100 sw1    806, 717, 605, 605
        x"02CD",  -- 101        806, 717, 605, 605
        x"025D",  -- 102        806, 717, 605, 605
        x"025D",  -- 103        806, 717, 605, 605
        x"0000",  -- 104 nq     0, 0, 0, 0
        x"0000",  -- 105        0, 0, 0, 0
        x"0000",  -- 106        0, 0, 0, 0
        x"0000",  -- 107        0, 0, 0, 0
        x"001E",  -- 108 rf     30, 39, 46, 46
        x"0027",  -- 109        30, 39, 46, 46
        x"002E",  -- 110        30, 39, 46, 46
        x"002E",  -- 111        30, 39, 46, 46
        x"0000",  -- 112 na     0, 0, 0, 0
        x"0000",  -- 113        0, 0, 0, 0
        x"0000",  -- 114        0, 0, 0, 0
        x"0000",  -- 115        0, 0, 0, 0
        x"0000",  -- 116 nc     0, 0, 27100, 23900
        x"0000",  -- 117        0, 0, 27100, 23900
        x"69DC",  -- 118        0, 0, 27100, 23900
        x"5D5C",  -- 119        0, 0, 27100, 23900
        x"0000",  -- 120 nm     0, 0, 4200, 5600
        x"0000",  -- 121        0, 0, 4200, 5600
        x"1068",  -- 122        0, 0, 4200, 5600
        x"15E0",  -- 123        0, 0, 4200, 5600
        x"0000",  -- 124 nb     0, 0, 0, 20000
        x"0000",  -- 125        0, 0, 0, 20000
        x"0000",  -- 126        0, 0, 0, 20000
        x"4E20",  -- 127        0, 0, 0, 20000
        x"0000",  -- 128 c61    0, 61, 122, 0
        x"003D",  -- 129        0, 61, 122, 0
        x"007A",  -- 130        0, 61, 122, 0
        x"0000",  -- 131        0, 61, 122, 0
        x"0000",  -- 132 ea     0, 0, 0, 0
        x"0000",  -- 133        0, 0, 0, 0
        x"0000",  -- 134        0, 0, 0, 0
        x"0000",  -- 135        0, 0, 0, 0
        x"1E4A",  -- 136 em     7754, 8640, 7754, 0
        x"21C0",  -- 137        7754, 8640, 7754, 0
        x"1E4A",  -- 138        7754, 8640, 7754, 0
        x"0000",  -- 139        7754, 8640, 7754, 0
        x"1000",  -- 140 tg     4096, 4096
        x"1000",  -- 141        4096, 4096
        x"1000",  -- 142 us     4096, 4096
        x"1000",  -- 143        4096, 4096
        x"0000",  -- 144 w      0, 0, 0, 0
        x"0000",  -- 145        0, 0, 0, 0
        x"0000",  -- 146        0, 0, 0, 0
        x"0000",  -- 147        0, 0, 0, 0
        x"0000",  -- 148 an     0, 0
        x"0000",  -- 149        0, 0
        x"0000",  -- 150 sn     0, 32767
        x"7FFF",  -- 151        0, 32767
        x"0002",  -- 152 ho     2, 0, 0, 0
        x"0000",  -- 153        2, 0, 0, 0
        x"0000",  -- 154        2, 0, 0, 0
        x"0000",  -- 155        2, 0, 0, 0
        x"0000",  -- 156 s9t    0, -1
        x"FFFF",  -- 157        0, -1
        x"59D8",  -- 158 r      23000
        x"16CC",  -- 159 g      5836
        x"1000",  -- 160 lw     4096
        x"0000",  -- 161 ph     0
        x"0000",  -- 162 fc     0
        x"8000",  -- 163 p      -32768
        x"0000",  -- 164 rdy    0
        x"FFF0",  -- 165 fil    -16
        x"0000",  -- 166 src    0
        x"0000",  -- 167 head   0
        x"CD38",  -- 168 sp     -13000
        x"2090",  -- 169 sc     8336
        x"0000",  -- 170 ss     0
        x"0000",  -- 171 rl     0
        x"0000",  -- 172 xv     0
        x"0000",  -- 173 cn     0
        x"0000",  -- 174 t      0
        x"0000",  -- 175 u      0
        x"0000",  -- 176 v      0
        x"0000",  -- 177 kq     0
        x"0000",  -- 178 pm     0
        x"0000",  -- 179 lm     0
        x"0000",  -- 180 xm     0
        x"0000",  -- 181 ym     0
        x"0000",  -- 182 grv    0
        x"0000",  -- 183 sxx    0
        x"0000",  -- 184 syx    0
        x"0000",  -- 185 lsx    0
        x"0000",  -- 186 lsy    0
        x"0000",  -- 187 lqa    0
        x"0000",  -- 188 bn     0
        x"0000",  -- 189 rc     0
        x"0000",  -- 190 k      0
        x"0000",  -- 191 tl     0
        x"0000",  -- 192 zero   0
        x"0001",  -- 193 one    1
        x"0002",  -- 194 two    2
        x"0003",  -- 195 three  3
        x"0007",  -- 196 seven  7
        x"FFFF",  -- 197 mone   -1
        x"FFF0",  -- 198 cn16   -16
        x"8000",  -- 199 cmin   -32768
        x"0004",  -- 200 c4     4
        x"000F",  -- 201 c15    15
        x"003F",  -- 202 c63    63
        x"005D",  -- 203 c93    93
        x"0068",  -- 204 c104   104
        x"006E",  -- 205 c110   110
        x"0080",  -- 206 c128   128
        x"0081",  -- 207 c129   129
        x"00AC",  -- 208 c172   172
        x"00C8",  -- 209 c200   200
        x"0100",  -- 210 c256   256
        x"0200",  -- 211 c512   512
        x"0248",  -- 212 c584   584
        x"0320",  -- 213 c800   800
        x"0333",  -- 214 c819   819
        x"03E0",  -- 215 c992   992
        x"05D1",  -- 216 c1489  1489
        x"0678",  -- 217 c1656  1656
        x"0C31",  -- 218 c3121  3121
        x"07C0",  -- 219 c1984  1984
        x"07FF",  -- 220 c2047  2047
        x"0800",  -- 221 c2048  2048
        x"1000",  -- 222 c4096  4096
        x"2B33",  -- 223 c11059 11059
        x"171B",  -- 224 c5915  5915
        x"1872",  -- 225 c6258  6258
        x"6D70",  -- 226 c28016 28016
        x"399A",  -- 227 c14746 14746
        x"4000",  -- 228 c16384 16384
        x"4666",  -- 229 c18022 18022
        x"478D",  -- 230 c18317 18317
        x"2581",  -- 231 c9601  9601
        x"4F5C",  -- 232 c20316 20316
        x"D684",  -- 233 cm10620 -10620
        x"624E",  -- 234 c25166 25166
        x"6312",  -- 235 c25362 25362
        x"71B8",  -- 236 c29112 29112
        x"21C0",  -- 237 c8640  8640
        x"6560",  -- 238 cmax   25952
        x"7FFF",  -- 239 c7fff  16#7FFF#
        x"00A2",  -- 240 field  ld   fc                  ; time in sixtieths of a second
        x"120B",  -- 241        add  <ft
        x"80A2",  -- 242        st   fc
        x"8288",  -- 243        st   >fc
        x"00C4",  -- 244        ld   seven
        x"80AC",  -- 245 hold   st   xv
        x"8308",  -- 246        st   >x
        x"0E00",  -- 247        ld   <k1[x]
        x"3C08",  -- 248        sub  h[x]
        x"80AE",  -- 249        st   t
        x"E0FD",  -- 250        jp   hold1
        x"00C0",  -- 251        ld   zero
        x"30AE",  -- 252        sub  t
        x"30CE",  -- 253 hold1  sub  c128
        x"D101",  -- 254        jn   hold2
        x"0E00",  -- 255        ld   <k1[x]
        x"8C08",  -- 256        st   h[x]
        x"0C08",  -- 257 hold2  ld   h[x]
        x"3C10",  -- 258        sub  s[x]
        x"5006",  -- 259        shr  3
        x"1C10",  -- 260        add  s[x]
        x"8C10",  -- 261        st   s[x]
        x"00AC",  -- 262        ld   xv
        x"30C1",  -- 263        sub  one
        x"E0F5",  -- 264        jp   hold
        x"00A1",  -- 265        ld   ph
        x"501C",  -- 266        shr  14
        x"8308",  -- 267        st   >x                  ; bit 0: which bound, bit 1: in
        x"0208",  -- 268        ld   <n
        x"30D1",  -- 269        sub  c200                ; 200 of the places counted are enough
        x"80AE",  -- 270        st   t
        x"00A1",  -- 271        ld   ph
        x"D11B",  -- 272        jn   lin
        x"00AE",  -- 273        ld   t
        x"D12C",  -- 274        jn   lno
        x"048C",  -- 275        ld   tg[b]
        x"3C18",  -- 276        sub  st[x]
        x"848C",  -- 277        st   tg[b]
        x"30DD",  -- 278        sub  c2048
        x"E126",  -- 279        jp   lyes
        x"00DD",  -- 280        ld   c2048
        x"848C",  -- 281        st   tg[b]
        x"C12C",  -- 282        jmp  lno
        x"00AE",  -- 283 lin    ld   t
        x"1208",  -- 284        add  <n
        x"E12C",  -- 285        jp   lno
        x"008C",  -- 286        ld   tg
        x"108D",  -- 287        add  tg+1
        x"1C18",  -- 288        add  st[x]
        x"30EE",  -- 289        sub  cmax                ; never closer together than 0.21
        x"E12C",  -- 290        jp   lno
        x"048C",  -- 291        ld   tg[b]
        x"1C18",  -- 292        add  st[x]
        x"848C",  -- 293        st   tg[b]
        x"0C18",  -- 294 lyes   ld   st[x]
        x"30DE",  -- 295        sub  c4096
        x"E12E",  -- 296        jp   lnext
        x"0C18",  -- 297        ld   st[x]
        x"1C18",  -- 298        add  st[x]
        x"C12D",  -- 299        jmp  lset
        x"00D3",  -- 300 lno    ld   c512
        x"8C18",  -- 301 lset   st   st[x]
        x"00A1",  -- 302 lnext  ld   ph                  ; the bound for the next count
        x"10E4",  -- 303        add  c16384
        x"80A1",  -- 304        st   ph
        x"501C",  -- 305        shr  14
        x"8308",  -- 306        st   >x
        x"00A1",  -- 307        ld   ph
        x"D137",  -- 308        jn   lin2
        x"048C",  -- 309        ld   tg[b]
        x"C139",  -- 310        jmp  lthr
        x"048C",  -- 311 lin2   ld   tg[b]
        x"1C18",  -- 312        add  st[x]
        x"8304",  -- 313 lthr   st   >thr
        x"008C",  -- 314        ld   tg
        x"308E",  -- 315        sub  us
        x"5006",  -- 316        shr  3
        x"108E",  -- 317        add  us
        x"808E",  -- 318        st   us
        x"008D",  -- 319        ld   tg+1
        x"308F",  -- 320        sub  us+1
        x"5006",  -- 321        shr  3
        x"108F",  -- 322        add  us+1
        x"808F",  -- 323        st   us+1
        x"00EF",  -- 324        ld   c7fff
        x"308E",  -- 325        sub  us
        x"308F",  -- 326        sub  us+1
        x"80AE",  -- 327        st   t
        x"500A",  -- 328        shr  5
        x"108E",  -- 329        add  us
        x"80A0",  -- 330        st   lw
        x"8302",  -- 331        st   >low
        x"00AE",  -- 332        ld   t
        x"5008",  -- 333        shr  4
        x"809E",  -- 334        st   r
        x"00AE",  -- 335        ld   t
        x"309E",  -- 336        sub  r
        x"809E",  -- 337        st   r
        x"009F",  -- 338        ld   g
        x"409E",  -- 339        mul  r
        x"80AE",  -- 340        st   t
        x"00DE",  -- 341        ld   c4096
        x"30AE",  -- 342        sub  t
        x"80AE",  -- 343        st   t
        x"10AE",  -- 344        add  t
        x"80AE",  -- 345        st   t
        x"10AE",  -- 346        add  t
        x"80AE",  -- 347        st   t
        x"10AE",  -- 348        add  t
        x"80AE",  -- 349        st   t
        x"009F",  -- 350        ld   g
        x"40AE",  -- 351        mul  t
        x"80AE",  -- 352        st   t
        x"10AE",  -- 353        add  t
        x"80AE",  -- 354        st   t
        x"10AE",  -- 355        add  t
        x"809F",  -- 356        st   g
        x"30DE",  -- 357        sub  c4096
        x"E169",  -- 358        jp   nw1
        x"00DE",  -- 359        ld   c4096
        x"809F",  -- 360        st   g
        x"009F",  -- 361 nw1    ld   g
        x"8301",  -- 362        st   >g
        x"00EF",  -- 363        ld   c7fff               ; what is left of the camera's strength, in 64 steps
        x"3015",  -- 364        sub  s+5
        x"10D2",  -- 365        add  c256
        x"8290",  -- 366        st   >nc
        x"0010",  -- 367        ld   s
        x"8084",  -- 368        st   ea
        x"00EF",  -- 369        ld   c7fff
        x"3010",  -- 370        sub  s
        x"8086",  -- 371        st   ea+2
        x"00EF",  -- 372        ld   c7fff
        x"3011",  -- 373        sub  s+1
        x"8085",  -- 374        st   ea+1
        x"00C2",  -- 375        ld   two
        x"80AC",  -- 376 ex1    st   xv
        x"8308",  -- 377        st   >x
        x"0C84",  -- 378        ld   ea[x]
        x"4C88",  -- 379        mul  em[x]
        x"80AE",  -- 380        st   t
        x"00EF",  -- 381        ld   c7fff
        x"30AE",  -- 382        sub  t
        x"80AE",  -- 383        st   t
        x"00C3",  -- 384        ld   three
        x"80AD",  -- 385 ex2    st   cn
        x"00AE",  -- 386        ld   t
        x"10AE",  -- 387        add  t
        x"40AE",  -- 388        mul  t
        x"80AE",  -- 389        st   t
        x"00AD",  -- 390        ld   cn
        x"30C1",  -- 391        sub  one
        x"E181",  -- 392        jp   ex2
        x"00AE",  -- 393        ld   t
        x"8C84",  -- 394        st   ea[x]
        x"00AC",  -- 395        ld   xv
        x"30C1",  -- 396        sub  one
        x"E178",  -- 397        jp   ex1
        x"0017",  -- 398        ld   s+7
        x"1017",  -- 399        add  s+7
        x"4017",  -- 400        mul  s+7
        x"80AE",  -- 401        st   t
        x"10AE",  -- 402        add  t
        x"40EC",  -- 403        mul  c29112
        x"10D9",  -- 404        add  c1656
        x"80AF",  -- 405        st   u
        x"0086",  -- 406        ld   ea+2
        x"1086",  -- 407        add  ea+2
        x"40EA",  -- 408        mul  c25166
        x"10E0",  -- 409        add  c5915
        x"80AE",  -- 410        st   t
        x"00AF",  -- 411        ld   u
        x"40AE",  -- 412        mul  t
        x"8091",  -- 413        st   w+1
        x"1091",  -- 414        add  w+1
        x"8092",  -- 415        st   w+2
        x"020F",  -- 416        ld   <sw
        x"501E",  -- 417        shr  15
        x"80AE",  -- 418        st   t
        x"30A6",  -- 419        sub  src
        x"D1A7",  -- 420        jn   src1
        x"30C1",  -- 421        sub  one
        x"D1AB",  -- 422        jn   src2
        x"00AE",  -- 423 src1   ld   t
        x"80A6",  -- 424        st   src
        x"00C6",  -- 425        ld   cn16
        x"80A5",  -- 426        st   fil
        x"020B",  -- 427 src2   ld   <ft
        x"8308",  -- 428        st   >x
        x"00A3",  -- 429        ld   p
        x"1C90",  -- 430        add  w[x]
        x"D1B9",  -- 431        jn   pha
        x"80AE",  -- 432        st   t
        x"00A4",  -- 433        ld   rdy
        x"D1B5",  -- 434        jn   phb
        x"00C5",  -- 435        ld   mone
        x"C1B9",  -- 436        jmp  pha
        x"00AE",  -- 437 phb    ld   t
        x"10C7",  -- 438        add  cmin
        x"80A3",  -- 439        st   p
        x"C1BE",  -- 440        jmp  step
        x"80A3",  -- 441 pha    st   p
        x"00A5",  -- 442        ld   fil
        x"E1CA",  -- 443        jp   keep
        x"00A4",  -- 444        ld   rdy
        x"E1CA",  -- 445        jp   keep
        x"00A7",  -- 446 step   ld   head
        x"10C1",  -- 447        add  one
        x"80A7",  -- 448        st   head
        x"00A8",  -- 449        ld   sp                  ; the slit wanders: there and back in 80 moments
        x"10D6",  -- 450        add  c819
        x"80A8",  -- 451        st   sp
        x"00C0",  -- 452        ld   zero
        x"80A4",  -- 453        st   rdy
        x"00A5",  -- 454        ld   fil
        x"E1CA",  -- 455        jp   keep
        x"10C1",  -- 456        add  one
        x"80A5",  -- 457        st   fil
        x"00A3",  -- 458 keep   ld   p
        x"8250",  -- 459        st   >f
        x"020F",  -- 460        ld   <sw
        x"8308",  -- 461        st   >x
        x"00A7",  -- 462        ld   head
        x"1898",  -- 463        add  ho[c]
        x"8248",  -- 464        st   >hb
        x"00A7",  -- 465        ld   head
        x"10C1",  -- 466        add  one
        x"8244",  -- 467        st   >hw
        x"00A9",  -- 468        ld   sc
        x"500E",  -- 469        shr  7
        x"10AA",  -- 470        add  ss
        x"80AA",  -- 471        st   ss
        x"500E",  -- 472        shr  7
        x"80AE",  -- 473        st   t
        x"00A9",  -- 474        ld   sc
        x"30AE",  -- 475        sub  t
        x"80A9",  -- 476        st   sc
        x"049C",  -- 477        ld   s9t[b]
        x"E1E4",  -- 478        jp   rol1
        x"020B",  -- 479        ld   <ft
        x"8308",  -- 480        st   >x
        x"00AB",  -- 481        ld   rl
        x"1C80",  -- 482        add  c61[x]
        x"C1F0",  -- 483        jmp  rol4
        x"00AB",  -- 484 rol1   ld   rl
        x"30C1",  -- 485        sub  one
        x"D1EB",  -- 486        jn   rol2
        x"00AB",  -- 487        ld   rl
        x"5008",  -- 488        shr  4
        x"10C1",  -- 489        add  one
        x"C1ED",  -- 490        jmp  rol3
        x"00AB",  -- 491 rol2   ld   rl
        x"5008",  -- 492        shr  4
        x"80AE",  -- 493 rol3   st   t
        x"00AB",  -- 494        ld   rl
        x"30AE",  -- 495        sub  t
        x"80AB",  -- 496 rol4   st   rl
        x"00AA",  -- 497        ld   ss
        x"5008",  -- 498        shr  4
        x"10AB",  -- 499        add  rl
        x"1012",  -- 500        add  s+2
        x"30E4",  -- 501        sub  c16384
        x"8094",  -- 502        st   an
        x"10E4",  -- 503        add  c16384
        x"8095",  -- 504        st   an+1
        x"00C1",  -- 505        ld   one
        x"80AC",  -- 506 si1    st   xv
        x"8308",  -- 507        st   >x
        x"0494",  -- 508        ld   an[b]
        x"D201",  -- 509        jn   si2
        x"00EF",  -- 510        ld   c7fff
        x"3494",  -- 511        sub  an[b]
        x"C202",  -- 512        jmp  si3
        x"30C7",  -- 513 si2    sub  cmin
        x"80AF",  -- 514 si3    st   u
        x"10AF",  -- 515        add  u
        x"4494",  -- 516        mul  an[b]
        x"80AE",  -- 517        st   t
        x"10AE",  -- 518        add  t
        x"80AE",  -- 519        st   t
        x"10AE",  -- 520        add  t
        x"80AE",  -- 521        st   t
        x"E20D",  -- 522        jp   si4
        x"00C0",  -- 523        ld   zero
        x"30AE",  -- 524        sub  t
        x"40E3",  -- 525 si4    mul  c14746
        x"10EB",  -- 526        add  c25362
        x"80AF",  -- 527        st   u
        x"10AF",  -- 528        add  u
        x"40AE",  -- 529        mul  t
        x"8496",  -- 530        st   sn[b]
        x"00AC",  -- 531        ld   xv
        x"30C1",  -- 532        sub  one
        x"E1FA",  -- 533        jp   si1
        x"020A",  -- 534        ld   <cls
        x"8308",  -- 535        st   >x
        x"0084",  -- 536        ld   ea
        x"1084",  -- 537        add  ea
        x"80B1",  -- 538        st   kq
        x"4C3C",  -- 539        mul  m0[x]
        x"80AE",  -- 540        st   t
        x"10AE",  -- 541        add  t
        x"80B2",  -- 542        st   pm
        x"00B1",  -- 543        ld   kq
        x"4C20",  -- 544        mul  m1[x]
        x"80AE",  -- 545        st   t
        x"10AE",  -- 546        add  t
        x"80B3",  -- 547        st   lm
        x"00B1",  -- 548        ld   kq
        x"4C44",  -- 549        mul  m2[x]
        x"80AE",  -- 550        st   t
        x"10AE",  -- 551        add  t
        x"80B4",  -- 552        st   xm
        x"00B1",  -- 553        ld   kq
        x"4C4C",  -- 554        mul  m3[x]
        x"80AE",  -- 555        st   t
        x"10AE",  -- 556        add  t
        x"80B5",  -- 557        st   ym
        x"00EF",  -- 558        ld   c7fff
        x"3015",  -- 559        sub  s+5
        x"80AF",  -- 560        st   u
        x"40AA",  -- 561        mul  ss
        x"1C54",  -- 562        add  ox[x]
        x"80B0",  -- 563        st   v
        x"40B0",  -- 564        mul  v
        x"80AE",  -- 565        st   t
        x"00AF",  -- 566        ld   u
        x"40A9",  -- 567        mul  sc
        x"5002",  -- 568        shr  1
        x"10ED",  -- 569        add  c8640
        x"80AF",  -- 570        st   u
        x"40AF",  -- 571        mul  u
        x"10AE",  -- 572        add  t
        x"80AE",  -- 573        st   t
        x"10AE",  -- 574        add  t
        x"30D5",  -- 575        sub  c800
        x"8242",  -- 576        st   >lq                 ; first a 256th of the sum
        x"00B0",  -- 577        ld   v
        x"4C5C",  -- 578        mul  ou[x]
        x"80B0",  -- 579        st   v
        x"00AF",  -- 580        ld   u
        x"5006",  -- 581        shr  3
        x"10AF",  -- 582        add  u
        x"10AF",  -- 583        add  u
        x"10AF",  -- 584        add  u
        x"4C20",  -- 585        mul  m1[x]
        x"80BB",  -- 586        st   lqa                 ; then the first line's step
        x"00B5",  -- 587        ld   ym
        x"4097",  -- 588        mul  sn+1
        x"80AE",  -- 589        st   t
        x"00B4",  -- 590        ld   xm
        x"4096",  -- 591        mul  sn
        x"30AE",  -- 592        sub  t
        x"8284",  -- 593        st   >wd
        x"00B4",  -- 594        ld   xm
        x"4097",  -- 595        mul  sn+1
        x"80AE",  -- 596        st   t
        x"00B5",  -- 597        ld   ym
        x"4096",  -- 598        mul  sn
        x"10AE",  -- 599        add  t
        x"80AE",  -- 600        st   t
        x"00C0",  -- 601        ld   zero
        x"30AE",  -- 602        sub  t
        x"8284",  -- 603        st   >wd
        x"8281",  -- 604        st   >go
        x"00B2",  -- 605        ld   pm
        x"4097",  -- 606        mul  sn+1
        x"80B7",  -- 607        st   sxx
        x"00B2",  -- 608        ld   pm
        x"4096",  -- 609        mul  sn
        x"80B8",  -- 610        st   syx
        x"00B3",  -- 611        ld   lm
        x"4096",  -- 612        mul  sn
        x"80B9",  -- 613        st   lsx
        x"00B3",  -- 614        ld   lm
        x"4097",  -- 615        mul  sn+1
        x"80BA",  -- 616        st   lsy
        x"0017",  -- 617        ld   s+7
        x"40D0",  -- 618        mul  c172
        x"10CF",  -- 619        add  c129
        x"80B6",  -- 620        st   grv
        x"000C",  -- 621        ld   h+4
        x"5004",  -- 622        shr  2
        x"100C",  -- 623        add  h+4
        x"501A",  -- 624        shr  13
        x"8282",  -- 625        st   >by
        x"00B6",  -- 626        ld   grv
        x"40E7",  -- 627        mul  c9601
        x"8282",  -- 628        st   >by
        x"0011",  -- 629        ld   s+1
        x"40CC",  -- 630        mul  c104
        x"80AE",  -- 631        st   t
        x"0010",  -- 632        ld   s
        x"40CB",  -- 633        mul  c93
        x"30AE",  -- 634        sub  t
        x"3C6C",  -- 635        sub  rf[x]
        x"8282",  -- 636        st   >by
        x"00B6",  -- 637        ld   grv
        x"40E9",  -- 638        mul  cm10620
        x"8282",  -- 639        st   >by
        x"00B6",  -- 640        ld   grv
        x"40E6",  -- 641        mul  c18317
        x"8282",  -- 642        st   >by
        x"00C0",  -- 643        ld   zero
        x"30B6",  -- 644        sub  grv
        x"5002",  -- 645        shr  1
        x"8282",  -- 646        st   >by
        x"0017",  -- 647        ld   s+7
        x"40CD",  -- 648        mul  c110
        x"10C9",  -- 649        add  c15
        x"8282",  -- 650        st   >by
        x"00A8",  -- 651        ld   sp
        x"E28F",  -- 652        jp   sli1
        x"00C0",  -- 653        ld   zero
        x"30A8",  -- 654        sub  sp
        x"10DA",  -- 655 sli1   add  c3121
        x"4C64",  -- 656        mul  sw1[x]
        x"8284",  -- 657        st   >wd
        x"0013",  -- 658        ld   s+3
        x"40DB",  -- 659        mul  c1984
        x"30D7",  -- 660        sub  c992
        x"8284",  -- 661        st   >wd
        x"0085",  -- 662        ld   ea+1
        x"40E1",  -- 663        mul  c6258
        x"8284",  -- 664        st   >wd
        x"00C0",  -- 665        ld   zero
        x"30B0",  -- 666        sub  v
        x"8284",  -- 667        st   >wd
        x"00B7",  -- 668        ld   sxx
        x"8284",  -- 669        st   >wd
        x"00C0",  -- 670        ld   zero
        x"30B8",  -- 671        sub  syx
        x"8284",  -- 672        st   >wd
        x"00BA",  -- 673        ld   lsy
        x"8284",  -- 674        st   >wd
        x"00B9",  -- 675        ld   lsx
        x"8284",  -- 676        st   >wd
        x"00C0",  -- 677        ld   zero
        x"30BB",  -- 678        sub  lqa
        x"8242",  -- 679        st   >lq
        x"00A4",  -- 680        ld   rdy
        x"D362",  -- 681        jn   halt
        x"00C2",  -- 682        ld   two                 ; the heights' noise goes on from moment to moment
        x"8308",  -- 683        st   >x
        x"007A",  -- 684        ld   nm+2
        x"107E",  -- 685        add  nb+2
        x"807E",  -- 686        st   nb+2
        x"806A",  -- 687        st   nq+2
        x"007B",  -- 688        ld   nm+3
        x"107F",  -- 689        add  nb+3
        x"807F",  -- 690        st   nb+3
        x"806B",  -- 691        st   nq+3
        x"00C0",  -- 692        ld   zero
        x"803A",  -- 693        st   cnt+2
        x"803B",  -- 694        st   cnt+3
        x"8072",  -- 695        st   na+2
        x"8073",  -- 696        st   na+3
        x"020A",  -- 697        ld   <cls
        x"8308",  -- 698        st   >x
        x"0C28",  -- 699        ld   bh[x]
        x"5002",  -- 700        shr  1
        x"80BF",  -- 701        st   tl
        x"8224",  -- 702        st   >ca
        x"00CA",  -- 703        ld   c63
        x"80BC",  -- 704 band   st   bn
        x"0209",  -- 705 wait   ld   <ln                 ; the middle of the band has passed the slit
        x"30BF",  -- 706        sub  tl
        x"D2C1",  -- 707        jn   wait
        x"020C",  -- 708        ld   <sl
        x"30A0",  -- 709        sub  lw
        x"E2C8",  -- 710        jp   wr1
        x"00C0",  -- 711        ld   zero
        x"409F",  -- 712 wr1    mul  g
        x"80AE",  -- 713        st   t
        x"30DC",  -- 714        sub  c2047
        x"D2CE",  -- 715        jn   wr2
        x"00DC",  -- 716        ld   c2047
        x"80AE",  -- 717        st   t
        x"00AE",  -- 718 wr2    ld   t
        x"10AE",  -- 719        add  t
        x"40E8",  -- 720        mul  c20316
        x"1042",  -- 721        add  vl+2
        x"1043",  -- 722        add  vl+3
        x"30D4",  -- 723        sub  c584
        x"E2D6",  -- 724        jp   wr3
        x"00C0",  -- 725        ld   zero
        x"80AE",  -- 726 wr3    st   t
        x"30DC",  -- 727        sub  c2047
        x"D2DB",  -- 728        jn   wr4
        x"00DC",  -- 729        ld   c2047
        x"80AE",  -- 730        st   t
        x"00AE",  -- 731 wr4    ld   t
        x"8241",  -- 732        st   >hl
        x"0C30",  -- 733        ld   cg[x]
        x"420D",  -- 734        mul  <au
        x"80AF",  -- 735        st   u
        x"80BE",  -- 736        st   k
        x"E2E5",  -- 737        jp   ri1
        x"00C0",  -- 738        ld   zero
        x"30AF",  -- 739        sub  u
        x"80BE",  -- 740        st   k
        x"0C30",  -- 741 ri1    ld   cg[x]
        x"420E",  -- 742        mul  <av
        x"80B0",  -- 743        st   v
        x"8224",  -- 744        st   >ca
        x"E2EC",  -- 745        jp   ri2
        x"00C0",  -- 746        ld   zero
        x"30B0",  -- 747        sub  v
        x"10BE",  -- 748 ri2    add  k
        x"C30A",  -- 749        jmp  ri5
        x"30CD",  -- 750 ri3    sub  c110
        x"D2F9",  -- 751        jn   ri4
        x"00AF",  -- 752        ld   u                   ; half
        x"5002",  -- 753        shr  1
        x"80AF",  -- 754        st   u
        x"00B0",  -- 755        ld   v
        x"5002",  -- 756        shr  1
        x"80B0",  -- 757        st   v
        x"00BE",  -- 758        ld   k
        x"5002",  -- 759        shr  1
        x"C30A",  -- 760        jmp  ri5
        x"00AF",  -- 761 ri4    ld   u                   ; three quarters
        x"5004",  -- 762        shr  2
        x"80AE",  -- 763        st   t
        x"00AF",  -- 764        ld   u
        x"30AE",  -- 765        sub  t
        x"80AF",  -- 766        st   u
        x"00B0",  -- 767        ld   v
        x"5004",  -- 768        shr  2
        x"80AE",  -- 769        st   t
        x"00B0",  -- 770        ld   v
        x"30AE",  -- 771        sub  t
        x"80B0",  -- 772        st   v
        x"00BE",  -- 773        ld   k
        x"5004",  -- 774        shr  2
        x"80AE",  -- 775        st   t
        x"00BE",  -- 776        ld   k
        x"30AE",  -- 777        sub  t
        x"80BE",  -- 778 ri5    st   k
        x"30CD",  -- 779        sub  c110
        x"E2EE",  -- 780        jp   ri3
        x"00AF",  -- 781        ld   u
        x"10C8",  -- 782        add  c4
        x"5006",  -- 783        shr  3
        x"8230",  -- 784        st   >hu
        x"00B0",  -- 785        ld   v
        x"10C8",  -- 786        add  c4
        x"5006",  -- 787        shr  3
        x"8228",  -- 788        st   >h
        x"00C3",  -- 789        ld   three
        x"80BD",  -- 790        st   rc
        x"80AC",  -- 791 nz     st   xv
        x"8308",  -- 792        st   >x
        x"0C38",  -- 793        ld   cnt[x]
        x"30C1",  -- 794        sub  one
        x"E331",  -- 795        jp   nz1
        x"00AC",  -- 796        ld   xv
        x"30C2",  -- 797        sub  two
        x"E321",  -- 798        jp   nz3
        x"0206",  -- 799        ld   <rnd
        x"C32A",  -- 800        jmp  nz4
        x"0C70",  -- 801 nz3    ld   na[x]
        x"1C74",  -- 802        add  nc[x]
        x"8C70",  -- 803        st   na[x]
        x"1C68",  -- 804        add  nq[x]
        x"8C68",  -- 805        st   nq[x]
        x"0C68",  -- 806        ld   nq[x]
        x"E32A",  -- 807        jp   nz4
        x"00C0",  -- 808        ld   zero
        x"3C68",  -- 809        sub  nq[x]
        x"4C60",  -- 810 nz4    mul  am[x]
        x"3C40",  -- 811        sub  vl[x]
        x"80AE",  -- 812        st   t
        x"0C50",  -- 813        ld   rcp[x]
        x"40AE",  -- 814        mul  t
        x"8C48",  -- 815        st   slo[x]
        x"0C58",  -- 816        ld   per[x]
        x"8C38",  -- 817 nz1    st   cnt[x]
        x"0C40",  -- 818        ld   vl[x]
        x"1C48",  -- 819        add  slo[x]
        x"8C40",  -- 820        st   vl[x]
        x"00AC",  -- 821        ld   xv
        x"30C1",  -- 822        sub  one
        x"E317",  -- 823        jp   nz
        x"0206",  -- 824        ld   <rnd
        x"5004",  -- 825        shr  2
        x"1040",  -- 826        add  vl
        x"1041",  -- 827        add  vl+1
        x"80AE",  -- 828        st   t
        x"10AE",  -- 829        add  t
        x"40AE",  -- 830        mul  t
        x"40E2",  -- 831        mul  c28016
        x"80AF",  -- 832        st   u
        x"0206",  -- 833        ld   <rnd
        x"30D8",  -- 834        sub  c1489
        x"E347",  -- 835        jp   nd1
        x"00AF",  -- 836        ld   u
        x"10DF",  -- 837        add  c11059
        x"80AF",  -- 838        st   u
        x"0300",  -- 839 nd1    ld   <sta
        x"1300",  -- 840        add  <sta
        x"40E5",  -- 841        mul  c18022
        x"10AF",  -- 842        add  u
        x"80AF",  -- 843        st   u
        x"30EF",  -- 844        sub  c7fff
        x"D350",  -- 845        jn   nd2
        x"00EF",  -- 846        ld   c7fff
        x"80AF",  -- 847        st   u
        x"00AF",  -- 848 nd2    ld   u
        x"8310",  -- 849        st   >b
        x"00BD",  -- 850        ld   rc
        x"30C1",  -- 851        sub  one
        x"80BD",  -- 852        st   rc
        x"D358",  -- 853        jn   rays
        x"00C1",  -- 854        ld   one
        x"C317",  -- 855        jmp  nz
        x"020A",  -- 856 rays   ld   <cls
        x"8308",  -- 857        st   >x
        x"00BF",  -- 858        ld   tl
        x"1C28",  -- 859        add  bh[x]
        x"80BF",  -- 860        st   tl
        x"00BC",  -- 861        ld   bn
        x"30C1",  -- 862        sub  one
        x"E2C0",  -- 863        jp   band
        x"00C5",  -- 864        ld   mone
        x"80A4",  -- 865        st   rdy
        x"C362",  -- 866 halt   jmp  halt
        others => x"0000"
        -- >>>
    );

    ---------------------------------------------------------------------------
    signal s_raq, s_rbq, s_rcq, s_d1q, s_d2q, s_htq, s_pmq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_h00, s_h01, s_h10, s_h11 : std_logic_vector(15 downto 0) := (others => '0');
    signal s_b00, s_b01, s_b10, s_b11, s_c1q, s_c2q : std_logic_vector(7 downto 0) := (others => '0');
    signal s_stq, s_sr : std_logic_vector(23 downto 0) := (others => '0');

    attribute no_rw_check : boolean;                       -- no RAM is read where it is being written (or it does not matter what comes out)
    attribute no_rw_check of r_ra, r_rb, r_rc, r_st, r_b00, r_b01, r_b10, r_b11, r_h00, r_h01, r_h10, r_h11, r_d1, r_d2, r_ht, r_c1, r_c2, r_pm : signal is true;

    -- timing class
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";            -- lines a frame: 1080 / 720 / 576 / 480
    signal s_il   : std_logic := '0';                                -- interlaced: half the lines a field
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
    signal s_vstep : unsigned(2 downto 0) := "010";                  -- units a pixel, in halves
    signal s_cwm  : unsigned(1 downto 0) := "11";                    -- a column's width in pixels - 1
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_ac, s_a1 : std_logic := '0';                            -- the averages' step a line: half (else a quarter); all
    signal s_ln0  : std_logic := '0';                                -- the levels are counted on this line

    -- generated avid
    signal g_hsq, g_hsr, g_avq, g_avr : std_logic := '0';
    signal g_ph, g_arm, g_par, g_sel, g_avid : std_logic := '0';
    signal g_go   : std_logic;
    signal g_pc   : unsigned(3 downto 0) := to_unsigned(8, 4);
    signal g_rsr  : std_logic_vector(2 downto 0) := (others => '0');
    signal g_cnt  : unsigned(10 downto 0) := (others => '0');

    -- input
    signal s1_y, s2_y : unsigned(9 downto 0) := (others => '0');
    signal s1_u, s2_u, s1_v, s2_v : unsigned(9 downto 1) := (others => '0');
    signal s3_u, s3_v : signed(8 downto 0) := (others => '0');       -- colour with its source chosen
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal m_b, m_b1, s5_y : unsigned(9 downto 0) := (others => '0');
    signal m_d    : signed(10 downto 0) := (others => '0');
    signal m_p    : signed(15 downto 0) := (others => '0');
    signal m_c    : signed(8 downto 0) := (others => '0');
    signal m_cp   : signed(12 downto 0) := (others => '0');
    signal m_c8   : signed(7 downto 0) := (others => '0');           -- colour, Cb and Cr in turn, two clocks each
    signal s_cam  : unsigned(3 downto 0);
    signal s_nb   : std_logic := '0';
    signal s_av   : std_logic_vector(26 downto 5) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '0');        -- the pixel at t5
    signal s_ln   : unsigned(10 downto 0) := (others => '0');        -- the active line, 0 at the top
    signal s_le   : std_logic := '0';                                -- a line has ended
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11
    signal s_rnd  : std_logic_vector(16 downto 0) := (0 => '1', others => '0');

    -- Osc
    signal o_ya   : unsigned(15 downto 0) := (others => '0');        -- the place down the screen, 1080 lines = 2902 x 16
    signal o_y    : unsigned(11 downto 0);
    signal o_ph   : unsigned(1 downto 0) := "00";
    signal o_vx   : unsigned(12 downto 0) := (others => '0');
    signal o_ra, o_rb, o_rc, o_op : unsigned(11 downto 0) := (others => '0');
    signal o_t    : unsigned(5 downto 0) := (others => '0');
    signal o_n    : std_logic := '0';
    signal o_s    : signed(7 downto 0) := (others => '0');
    signal o_acc  : signed(10 downto 0) := (others => '0');
    signal o_r    : unsigned(7 downto 0) := (others => '0');
    signal o_a8   : unsigned(7 downto 0) := (others => '0');
    signal o_dy   : unsigned(7 downto 0);
    signal o_ma, o_mb : unsigned(7 downto 0) := (others => '0');
    signal o_ok   : std_logic := '0';
    signal s4_oy  : unsigned(7 downto 0) := to_unsigned(16, 8);
    signal s4_ou, s4_ov : signed(7 downto 0) := (others => '0');

    -- the processor and what it hands out
    signal c_on   : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(C_PMA - 1 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra : unsigned(C_PMA - 1 downto 0);
    signal c_ix   : unsigned(3 downto 0);
    signal c_xr   : std_logic_vector(2 downto 0) := "000";
    signal c_in, c_m, c_wd : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal s_ry   : unsigned(7 downto 0) := (others => '0');         -- the ray that is being written
    signal s_hold : std_logic_vector(7 downto 0) := (others => '0'); -- the even one, until its neighbour comes
    signal x_b, x_x, x_thr, x_low, x_g, x_nc, x_fc, x_wd, x_by, x_go, x_f, x_hb, x_hw, x_lq, x_hl, x_hu, x_h, x_ca : std_logic;
    signal s_nlow : unsigned(10 downto 0) := to_unsigned(1919, 11);  -- the dark bound, upside down (so are other subtrahends: s_n.., g_n.., ..)
    signal s_g    : unsigned(9 downto 0) := to_unsigned(182, 10);    -- gain x 128
    signal s_nc   : unsigned(5 downto 0) := (others => '0');         -- what the camera leaves, 0 .. 63
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s
    signal s_nthr : unsigned(9 downto 0) := to_unsigned(895, 10);
    signal s_inv  : std_logic := '0';
    signal s_byd  : std_logic := '0';
    signal s_cnt  : unsigned(9 downto 0) := (others => '0');         -- stops at 512
    signal k_lx, k_ly, k_xx, k_yx : signed(15 downto 0) := (others => '0');   -- steps a line (2048 a unit), a pixel (4096)
    signal k_l0   : signed(15 downto 0) := (others => '0');          -- own scene: the first step of a line
    signal k_gk, k_lv, k_sl : std_logic_vector(15 downto 0) := (others => '0');   -- rays an angle, K4's level, the slit's column
    signal k_gg, k_ngr, k_c1, k_c2, k_rf, k_rm, k_th : unsigned(7 downto 0) := (others => '0');
    signal s_f    : unsigned(8 downto 0) := (others => '0');         -- the clock inside its moment
    signal s_hb, s_hw : unsigned(3 downto 0) := (others => '0');
    signal s_hl   : std_logic_vector(5 downto 0) := (others => '0');
    signal s_hu   : std_logic_vector(4 downto 0) := (others => '0');
    signal s_bu   : unsigned(8 downto 0) := (others => '0');         -- 256 steps after x_go

    -- the rings' ends
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto C_LAT - 11) := (others => '1');
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_LAT - 9) := (others => '0');

    -- columns
    signal u_p    : unsigned(1 downto 0) := "00";
    signal u_s, m_v0, m_v : unsigned(11 downto 0) := (others => '0');
    signal u_k    : std_logic_vector(8 downto 0) := (others => '0');
    signal u_cr, u_cw : unsigned(8 downto 0) := (others => '0');
    signal e_p, e_ns, e_nh, e_s1, e_r, e_r1 : unsigned(11 downto 0) := (others => '0');
    signal e_d    : signed(12 downto 0) := (others => '0');
    signal s_sta  : unsigned(8 downto 0);
    signal s_sl   : unsigned(11 downto 0) := (others => '0');        -- the slit's light
    signal u_w    : std_logic_vector(3 downto 0) := (others => '0');
    signal u_au, u_av : signed(12 downto 0) := (others => '0');      -- sums of its colour

    -- the own scene
    signal o_q, o_ql : signed(22 downto 0) := (others => '0');       -- 128 = 64 square units
    signal o_l    : signed(14 downto 0) := (others => '0');
    signal o_lq   : signed(15 downto 0) := (others => '0');
    signal o_li   : unsigned(6 downto 0) := (others => '0');
    signal o_sh, o_nv : unsigned(7 downto 0) := (others => '0');
    signal o_vs   : unsigned(8 downto 0) := (others => '0');
    signal o_hz   : std_logic := '0';
    signal o_in, o_in1 : std_logic := '0';

    -- columns read back
    signal g_p    : unsigned(1 downto 0) := "00";
    signal g_c    : unsigned(8 downto 0) := (others => '0');
    signal g_k    : std_logic_vector(7 downto 0) := (others => '0');
    signal g_a, g_h1, g_h2 : unsigned(9 downto 0) := (others => '0');
    signal g_mr, g_m, g_w : unsigned(10 downto 0) := (others => '0');
    signal g_u    : unsigned(15 downto 0) := (others => '0');
    signal g_gn   : unsigned(4 downto 0) := (others => '0');
    signal g_nl0, g_l1 : unsigned(9 downto 0) := (others => '0');
    signal n_p    : unsigned(1 downto 0) := "00";
    signal n_f    : unsigned(3 downto 0) := (others => '0');
    signal n_sx   : signed(10 downto 0) := (others => '0');
    signal n_pl   : signed(14 downto 0) := (others => '0');
    signal n_b1, n_b2, n_l : unsigned(9 downto 0) := (others => '0');   -- n_l: the smooth light, t36

    -- the place
    signal l_x, l_y, d_x, d_y : signed(24 downto 0) := (others => '0');   -- 4096 a unit; the line's start, the pixel (t11)
    signal d_ax, d_nay : unsigned(14 downto 0) := (others => '0');   -- |x|, 8 a unit; |y| upside down
    signal d_nx, d_ny : std_logic := '0';
    signal p_x, p_y : unsigned(14 downto 0) := (others => '0');      -- the longer one, the shorter one (t13)
    signal p_sw, p_sw1, p_sw2 : std_logic := '0';                    -- the longer one is along the wall
    signal p_sb, p_sb1, p_sb2 : std_logic := '0';                    -- the sign along the wall
    signal p_sd, p_sd1, p_sd2 : std_logic_vector(1 downto 0) := "00";   -- 0 left, 1 right, 2 top, 3 bottom

    -- the angle
    signal z_x2, z_x3 : signed(15 downto 0) := (others => '0');
    signal z_y2   : signed(14 downto 0) := (others => '0');
    signal z_y3   : signed(13 downto 0) := (others => '0');
    signal z_y4   : signed(12 downto 0) := (others => '0');
    signal z_y5   : signed(11 downto 0) := (others => '0');
    signal z_y6   : signed(10 downto 0) := (others => '0');
    signal z_y8   : signed(8 downto 0) := (others => '0');
    signal z_ya   : signed(6 downto 0) := (others => '0');
    signal z_x4, z_x5, z_x6, z_x7 : signed(12 downto 0) := (others => '0');
    signal z_xa   : signed(6 downto 0) := (others => '0');
    signal z_d2   : std_logic_vector(6 downto 0) := (others => '0');
    signal z_d3   : std_logic_vector(5 downto 0) := (others => '0');
    signal z_d4   : std_logic_vector(4 downto 0) := (others => '0');
    signal z_d5   : std_logic_vector(3 downto 0) := (others => '0');
    signal z_d6, z_d7 : std_logic_vector(2 downto 0) := (others => '0');
    signal z_d8, z_d9 : std_logic_vector(1 downto 0) := (others => '0');
    signal z_da, z_db : std_logic := '0';
    signal z_a5   : signed(11 downto 0) := (others => '0');
    signal z_lo   : signed(6 downto 0) := (others => '0');
    signal z_n    : signed(11 downto 0) := (others => '0');          -- t23, 1024 a radian

    type t_atn  is array (0 to 31) of signed(11 downto 0);
    function f_atn return t_atn is
        type t_d is array (0 to 2) of integer;
        constant d : t_d := (502, 255, 128);               -- atan(1/4), (1/8), (1/16), 2048 a radian; atan(1/2) = 950, 90 degrees = 3216
        variable r : t_atn;
        variable v : integer;
    begin
        for i in 0 to 31 loop
            v := 950;
            for k in 0 to 2 loop
                if (i / 2 ** (2 - k)) mod 2 = 1 then v := v + d(k); else v := v - d(k); end if;
            end loop;
            if (i / 8) mod 2 = 1 then v := -v + 3216; end if;
            if i >= 16 then v := -v; end if;
            r(i) := to_signed((v + 1) / 2, 12);
        end loop;
        return r;
    end function;
    constant C_ATN : t_atn := f_atn;

    -- depth
    signal i_a    : unsigned(14 downto 0) := (others => '0');
    signal i_x    : std_logic_vector(7 downto 0) := (others => '0');
    signal i_f, i_f1, i_f2 : unsigned(2 downto 0) := (others => '0');
    signal i_m, i_nm1, i_mo : unsigned(10 downto 0) := (others => '0');   -- 128 a moment
    signal i_sl   : unsigned(4 downto 0) := (others => '0');
    signal i_pr   : signed(8 downto 0) := (others => '0');
    signal i_gl   : unsigned(9 downto 0) := (others => '0');
    signal i_gl1  : std_logic_vector(7 downto 0) := (others => '0');
    signal i_fa, i_fr, i_fr1, i_fd : unsigned(4 downto 0) := (others => '0');
    signal i_rc   : unsigned(6 downto 0) := (others => '0');
    signal i_rd   : signed(8 downto 0) := (others => '0');

    -- moment, ray, height
    signal q_sd1, q_sd2, q_sd3, q_sd4, q_sd5 : std_logic_vector(1 downto 0) := "00";
    signal q_sdl  : std_logic_vector(14 downto 0) := (others => '0');            -- its low bit, on to t41
    signal q_s    : unsigned(10 downto 0) := (others => '0');
    signal q_m    : unsigned(3 downto 0) := (others => '0');
    signal q_w, q_w1, q_w2, q_w3, q_w4, q_w5 : unsigned(6 downto 0) := (others => '0');
    signal q_p0, q_p1, q_p2, q_p3 : signed(15 downto 0) := (others => '0');
    signal q_s1   : signed(16 downto 0) := (others => '0');
    signal q_s2   : signed(16 downto 0) := (others => '0');
    signal q_r    : unsigned(12 downto 0) := (others => '0');
    signal q_h1   : unsigned(12 downto 0) := (others => '0');
    signal q_h    : unsigned(10 downto 0) := (others => '0');
    signal q_re, q_ro : unsigned(6 downto 0) := (others => '0');
    signal q_he, q_ho : unsigned(4 downto 0) := (others => '0');
    signal q_me, q_mo : unsigned(2 downto 0) := (others => '0');
    signal q_rf, q_rf1, q_rf2 : unsigned(4 downto 0) := (others => '0');
    signal q_hf, q_hf1, q_hf2 : unsigned(4 downto 0) := (others => '0');

    -- the walls' memories: where and what the processor writes
    signal w_ab   : unsigned(9 downto 0);
    signal w_ah   : unsigned(7 downto 0);
    signal w_db   : std_logic_vector(7 downto 0);
    signal w_dh   : std_logic_vector(15 downto 0);

    -- between the neighbours
    signal b_n00, b_n01, b_10, b_11, b_e0, b_o0 : unsigned(5 downto 0) := (others => '0');
    signal b_e1, b_o1 : signed(11 downto 0) := (others => '0');
    signal b_ne, b_o, b_e3 : unsigned(8 downto 0) := (others => '0');
    signal b_m1   : signed(12 downto 0) := (others => '0');
    signal b_m2   : signed(13 downto 0) := (others => '0');
    signal b_r    : unsigned(8 downto 0) := (others => '0');         -- t34, 256 = 1
    signal h_n00, h_n01, h_10, h_11, h_e0, h_o0 : unsigned(5 downto 0) := (others => '0');
    signal h_e1, h_o1 : signed(11 downto 0) := (others => '0');
    signal h_ne, h_o, h_e3 : unsigned(7 downto 0) := (others => '0');
    signal h_m1   : signed(11 downto 0) := (others => '0');
    signal h_m2   : signed(12 downto 0) := (others => '0');
    signal h_1    : unsigned(7 downto 0) := (others => '0');         -- t34: light, Cb, light, Cr in turn
    signal h_dl   : unsigned(55 downto 0) := (others => '0');        -- seven clocks
    signal h_7    : unsigned(7 downto 0);
    signal h_l    : unsigned(7 downto 0) := (others => '0');

    -- heat
    signal t_rm   : unsigned(4 downto 0) := (others => '0');
    signal t_rt   : signed(9 downto 0) := (others => '0');
    signal t_rp   : signed(10 downto 0) := (others => '0');
    signal t_g, t_ng1, t_f, t_o : unsigned(6 downto 0) := (others => '0');   -- gain x rim; x fade (t34); the rest (t35)
    signal t_fd   : unsigned(4 downto 0) := (others => '0');
    signal t_x1   : signed(13 downto 0) := (others => '0');
    signal t_x0   : signed(12 downto 0) := (others => '0');
    signal t_x    : unsigned(8 downto 0) := (others => '0');         -- t36, 171.7 = 1
    signal t_h2   : unsigned(9 downto 0) := (others => '0');
    signal t_hl   : signed(9 downto 0) := (others => '0');
    signal t_lc   : std_logic := '0';
    signal t_e    : unsigned(10 downto 0) := (others => '0');        -- t38, 256 = 1
    signal t_s1, t_s2, t_s3, t_s4 : unsigned(7 downto 0) := (others => '0');
    signal t_p1   : signed(11 downto 0) := (others => '0');
    signal t_p0   : signed(12 downto 0) := (others => '0');
    signal t_gl   : unsigned(10 downto 0) := (others => '0');        -- the seam's heat, t38
    signal t_h    : unsigned(11 downto 0) := (others => '0');
    signal t_ix   : unsigned(7 downto 0) := (others => '0');
    signal t_a, t_w : unsigned(7 downto 0) := (others => '0');       -- t42

    -- the scene
    signal f_ll   : signed(11 downto 0) := (others => '0');
    signal f_s0, f_sm : unsigned(3 downto 0) := (others => '0');
    signal f_v    : unsigned(6 downto 0) := (others => '0');
    signal f_l1, f_l2, f_l3, f_l : unsigned(5 downto 0) := (others => '0');   -- t39 .. t42, 63 = 1
    signal f_sc   : std_logic_vector(44 downto 37) := (others => '0');         -- in the scene, tN
    signal f_lc   : signed(11 downto 0);
    signal f_z1   : unsigned(5 downto 0) := (others => '0');
    signal f_z2   : signed(6 downto 0) := (others => '0');
    signal f_pz   : signed(10 downto 0) := (others => '0');
    signal f_r1, f_r2, f_r : unsigned(7 downto 0) := (others => '0');

    -- the live light, levelled
    signal y_r    : unsigned(8 downto 0) := (others => '0');
    signal y_m    : unsigned(8 downto 0) := (others => '0');
    signal y_p1, y_p0 : signed(14 downto 0) := (others => '0');
    signal y_l    : unsigned(7 downto 0) := (others => '0');         -- t40
    signal y_d1, y_n1, y_n : std_logic_vector(3 downto 0) := (others => '0');

    -- colours
    signal v_ix   : unsigned(7 downto 0) := (others => '0');
    signal v_i6   : unsigned(5 downto 0) := (others => '0');
    signal v_i5   : unsigned(4 downto 0) := (others => '0');
    signal v_a1, v_a2 : unsigned(8 downto 0);
    signal v_th   : unsigned(1 downto 0);
    signal v_u, v_v : std_logic_vector(7 downto 0) := (others => '0');
    signal v_y0   : unsigned(7 downto 0) := (others => '0');         -- t44
    signal v_c0   : signed(7 downto 0) := (others => '0');

    -- the products
    signal w_a1, w_a0 : signed(11 downto 0) := (others => '0');
    signal w_a, w_a2 : unsigned(7 downto 0) := (others => '0');      -- t44
    signal w_w1, w_w2, w_w3, w_w4 : unsigned(7 downto 0) := (others => '0');
    signal w_pl   : unsigned(2 downto 0) := "000";
    signal w_y1, w_y0 : signed(12 downto 0) := (others => '0');
    signal w_y    : unsigned(10 downto 0) := (others => '0');
    signal w_c    : signed(7 downto 0) := (others => '0');
    signal w_c1, w_c0 : signed(11 downto 0) := (others => '0');
    signal w_cs, w_cu : signed(9 downto 0) := (others => '0');
    signal w_t    : unsigned(11 downto 0) := (others => '0');
    signal w_d    : signed(12 downto 0) := (others => '0');
    signal w_t1   : unsigned(9 downto 0) := (others => '0');
    signal w_x, w_z : signed(10 downto 0) := (others => '0');

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');
    signal s_oy1, s_oy2 : unsigned(9 downto 0) := (others => '0');
    signal s_ou1, s_ou2, s_ov1, s_ov2 : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;

begin

    p_lbl5 : process(clk)
    begin
        if rising_edge(clk) then
            s_lbl5 <= registers_in(4);
            if unsigned(registers_in(4)) >= 5 then
                s_live5_n <= '1';
            elsif s_live5_n = '0' then
                case registers_in(4)(2 downto 0) is
                    when "000"  => s_lbl5 <= std_logic_vector(to_unsigned(102, 10));
                    when "001"  => s_lbl5 <= std_logic_vector(to_unsigned(307, 10));
                    when "010"  => s_lbl5 <= std_logic_vector(to_unsigned(512, 10));
                    when "011"  => s_lbl5 <= std_logic_vector(to_unsigned(716, 10));
                    when others => s_lbl5 <= std_logic_vector(to_unsigned(921, 10));
                end case;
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
            -- the averages' step down the screen: a quarter where lines are fine; the whole way on the first line, so that nothing of the last field's
            -- bottom is left, and half of it on the next ones
            s_ac <= s_vc(1) or s_il;
            s_a1 <= '0';
            if s_ln(10 downto 3) = 0 then
                s_ac <= '1';
                if s_ln(2 downto 0) = 0 then s_a1 <= '1'; end if;
            end if;
            -- the levels count on every 8th, 4th or 2nd line
            s_ln0 <= not s_ln(0) and (not s_ln(1) or (s_vc(1) and s_il)) and (not s_ln(2) or s_vc(1) or s_il);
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
    -- Input latch, source, camera strength, field start, counters. Light: s5_y at t5. Colour: a sample of Cb and one of Cr for every four pixels,
    -- mixed in turn; m_c8 holds each for two clocks.
    ---------------------------------------------------------------------------
    s_cam <= to_unsigned(8, 4) - resize(s_nc(5 downto 3), 4);

    p_in : process(clk)
        variable v_y : unsigned(9 downto 0);
        variable v_o : signed(7 downto 0);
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
            if s_sw(4) = '1' then                      -- S11 (the wave's groups of four come two clocks early, colour and light alike)
                s3_u <= resize(s4_ou, 9);
                s3_v <= resize(s4_ov, 9);
                v_y  := s4_oy & "00";
            else
                s3_u <= signed((not s2_u(9)) & s2_u(8 downto 1));
                s3_v <= signed((not s2_v(9)) & s2_v(8 downto 1));
                v_y  := s2_y;
            end if;
            s_nb <= '0';
            if s_nc = 63 then                          -- K6 at 0 %: nothing of it
                s_nb <= '1';
            end if;
            if s_nb = '1' then
                s3_u <= (others => '0');
                s3_v <= (others => '0');
                v_y  := (others => '0');
            end if;
            -- t3, t4, t5: the light, with the own scene mixed in
            m_b  <= v_y;
            m_d  <= not (signed('1' & o_nv & "11") + f_s(v_y));               -- a - b = not (not a + b)
            m_b1 <= m_b;
            m_p  <= f_mul(m_d, s_nc(5 downto 1));
            s5_y <= m_b1 + unsigned(m_p(14 downto 5));
            -- the colour
            if s_x(0) = '0' then
                if s_x(1) = '0' then m_c <= s3_u; else m_c <= s3_v; end if;
            end if;
            m_cp <= f_mul(m_c, s_cam);
            v_o  := signed("00" & s_nc) xor (7 downto 0 => o_in1 xor not s_x(1));     -- the sphere orange, all else blue
            m_c8 <= m_cp(11 downto 4) + v_o;

            s_av  <= s_av(25 downto 5) & g_avid;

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
            s_le <= s_av(7) and not s_av(6);
            if s_fld = '1' then
                s_ln <= (others => '0');
            elsif s_le = '1' then
                s_ln <= s_ln + 1;
            end if;

            s_wp  <= s_wp + 1;
            s_rnd <= s_rnd(15 downto 0) & (s_rnd(16) xor s_rnd(13));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Osc: three travelling waves on a 4-pixel grid, one square table shared, summed and clipped into lights.
    -- The value of the group of four that began 8 pixels ago; before that the value at the line's start.
    ---------------------------------------------------------------------------
    o_y <= o_ya(15 downto 4);

    p_ody : process(s_vc, s_il)                        -- 16 x 2.67 a unit down the screen
    begin
        case std_logic_vector'(s_il & s_vc) is
            when "000"  => o_dy <= to_unsigned(43, 8);
            when "001"  => o_dy <= to_unsigned(64, 8);
            when "010"  => o_dy <= to_unsigned(80, 8);
            when "011"  => o_dy <= to_unsigned(96, 8);
            when "100"  => o_dy <= to_unsigned(86, 8);
            when "110"  => o_dy <= to_unsigned(160, 8);
            when others => o_dy <= to_unsigned(192, 8);
        end case;
    end process;

    p_osc : process(clk)
        variable v_x, v_r : unsigned(11 downto 0);
        variable v_q  : unsigned(7 downto 0);
        variable v_a  : unsigned(10 downto 0);
        variable v_m, v_l : unsigned(6 downto 0);
        variable v_n  : std_logic;
    begin
        if rising_edge(clk) then
            if s_fld = '1' then
                o_ya <= (others => '0');
            elsif s_le = '1' then
                o_ya <= o_ya + o_dy;
            end if;
            -- the three phases at the line's start (1024 a period)
            o_ra <= shift_right(o_y, 2) + s_fc(11 downto 0);
            o_rb <= not (shift_right(o_y, 1) + s_fc(11 downto 0));
            o_rc <= shift_right(o_y, 1) + s_fc(12 downto 1);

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
            o_s <= signed(('0' & f_par(o_t)) xor (7 downto 0 => o_n));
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
                o_a8 <= unsigned(o_acc(10 downto 3)) + 46;
            end if;

            if o_ph = 3 then
                v_m := o_ma(6 downto 0); v_n := o_ma(7);
            else
                v_m := o_mb(6 downto 0); v_n := o_mb(7);
            end if;
            if o_r(7) = '1' or v_m < o_r(6 downto 0) then v_l := v_m; else v_l := o_r(6 downto 0); end if;
            if o_ok = '1' then
                if o_ph = 3 then
                    s4_oy <= o_r + o_a8;                                  -- 0 .. 254
                    s4_ou <= signed((not v_n) & (std_logic_vector(v_l) xor (6 downto 0 => not v_n)));
                end if;
                if o_ph = 0 then
                    s4_ov <= signed((not v_n) & (std_logic_vector(v_l) xor (6 downto 0 => not v_n)));
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The program's own scene: a sphere lit from the upper left over a horizon, going round slowly. o_q = ((x - its middle)^2 + (y - its middle)^2
    -- - radius^2) / 64, 128 = 1, by adding up along the line and from line to line; below 0 inside the sphere, and there -o_q is the square of its
    -- height. (It comes a few pixels late: it does not matter where it is.)
    ---------------------------------------------------------------------------
    p_scn : process(clk)
        variable v_s : signed(10 downto 0);
        variable v_i : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            -- second differences: 4 x (a line in units)^2, 4 x (a pixel)^2
            case std_logic_vector'(s_il & s_vc) is
                when "000"  => o_li <= to_unsigned(4, 7);
                when "001"  => o_li <= to_unsigned(9, 7);
                when "010"  => o_li <= to_unsigned(14, 7);
                when "011"  => o_li <= to_unsigned(20, 7);
                when "100"  => o_li <= to_unsigned(16, 7);
                when "110"  => o_li <= to_unsigned(56, 7);
                when others => o_li <= to_unsigned(81, 7);
            end case;
            if x_go = '1' then
                o_ql <= (others => '0');
            elsif s_le = '1' or s_bu(8) = '0' then
                o_ql <= o_ql + o_lq;
            end if;
            if x_lq = '1' then
                o_lq <= c_a(15 downto 0);
            elsif s_le = '1' then
                o_lq <= o_lq + signed(resize(o_li, 16));
            end if;
            case s_vc is
                when "00"   => v_i := to_unsigned(4, 5);
                when "01"   => v_i := to_unsigned(9, 5);
                when others => v_i := to_unsigned(16, 5);
            end case;
            if g_avid = '0' and p_av(C_LAT - 9) = '0' then              -- (on after the line, for the rim)
                o_q <= o_ql;
                o_l <= k_l0(14 downto 0);
            else
                o_q <= o_q + o_l;
                o_l <= o_l + signed(resize(v_i, 15));
            end if;
            -- the light
            o_sh  <= resize(o_vx(12 downto 5), 8) + o_ya(15 downto 9);
            o_vs  <= resize(unsigned(o_q(17 downto 10)), 9) + o_sh;
            v_s   := f_s(resize(o_vs, 10)) - 406;                 -- the sphere's light is 405 - o_vs, 0 .. 255; kept upside down
            o_in  <= o_q(22);
            o_in1 <= o_in;
            o_hz  <= '0';
            if o_ya(15 downto 11) >= 14 then
                o_hz <= '1';
            end if;
            if o_in = '1' then
                if v_s(10) = '0' then
                    o_nv <= (others => '1');
                elsif v_s(9 downto 8) /= "11" then
                    o_nv <= (others => '0');
                else
                    o_nv <= unsigned(v_s(7 downto 0));
                end if;
            elsif o_hz = '1' then
                o_nv <= to_unsigned(225, 8);
            else
                o_nv <= '1' & not o_ya(15 downto 9);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The processor. Four clocks an instruction: address of the instruction, instruction, address of the number, number; it is used in the
    -- first clock of the next one, which waits while a multiplication (32) or a shift (2 a place) runs. Starts over at every field start.
    -- Words 896 .. 1023 hold a byte for each of the 256 rays (<sta, >b): s_ry counts them.
    ---------------------------------------------------------------------------
    c_wd <= s_hold & std_logic_vector(c_a(14 downto 7)) when c_ir(9) = '1' else std_logic_vector(c_a(15 downto 0));

    p_rpm : process(clk)
    begin
        if rising_edge(clk) then
            if c_we = '1' then
                r_pm(to_integer(c_ad)) <= c_wd;
            end if;
            s_pmq <= r_pm(to_integer(c_ra));
        end if;
    end process;

    c_ix(3) <= c_ir(3);
    c_ix(2) <= c_ir(2) or (c_ir(11) and c_xr(2));
    c_ix(1) <= c_ir(1) or (c_ir(11) and c_xr(1));
    c_ix(0) <= c_ir(0) or (c_ir(10) and c_xr(0));
    c_ad    <= "111" & s_ry(7 downto 1) when c_ir(9) = '1' else '0' & unsigned(c_ir(8 downto 4)) & c_ix;
    c_ra    <= c_ad when c_ph(1) = '1' else c_pc;

    p_cpu : process(clk)
        variable v_m : std_logic_vector(15 downto 0);
        variable v_s : signed(17 downto 0);
    begin
        if rising_edge(clk) then
            -- numbers from outside (.in)
            case to_integer(c_ix) is
                when 0      => c_in <= '0' & registers_in(0) & "00000";
                when 1      => c_in <= '0' & registers_in(1) & "00000";
                when 2      => c_in <= '0' & registers_in(2) & "00000";
                when 3      => c_in <= '0' & registers_in(3) & "00000";
                when 4      => c_in <= '0' & s_lbl5 & "00000";
                when 5      => c_in <= '0' & registers_in(5) & "00000";
                when 6      => c_in <= '0' & s_rnd(14 downto 0);
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= "000000" & std_logic_vector(s_cnt);
                when 9      => c_in <= '0' & std_logic_vector(s_ln) & "0000";
                when 10     => c_in <= x"000" & '0' & s_il & s_vc;
                when 11     => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 12     => c_in <= '0' & std_logic_vector(s_sl) & "000";
                when 13     => c_in <= std_logic_vector(u_au) & "000";
                when 14     => c_in <= std_logic_vector(u_av) & "000";
                when others => c_in <= s_sw(4) & "0000000000000" & s_sw(3 downto 2);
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
                        c_we <= c_ir(15) and not c_ir(14) and (not c_ir(9) or (c_ir(8) and c_ir(4) and s_ry(0)));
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
            if c_ir(9) = '0' then
                v_m := s_pmq;
            elsif c_ir(8) = '0' then
                v_m := c_in;
            elsif s_ry(0) = '0' then
                v_m := '0' & s_pmq(15 downto 8) & "0000000";
            else
                v_m := '0' & s_pmq(7 downto 0) & "0000000";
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
    x_b   <= c_ow and c_ir(8) and c_ir(4);
    x_x   <= c_ow and c_ir(8) and c_ir(3);
    x_thr <= c_ow and c_ir(8) and c_ir(2);
    x_low <= c_ow and c_ir(8) and c_ir(1);
    x_g   <= c_ow and c_ir(8) and c_ir(0);
    x_nc  <= c_ow and c_ir(7) and c_ir(4);
    x_fc  <= c_ow and c_ir(7) and c_ir(3);
    x_wd  <= c_ow and c_ir(7) and c_ir(2);
    x_by  <= c_ow and c_ir(7) and c_ir(1);
    x_go  <= c_ow and c_ir(7) and c_ir(0);
    x_f   <= c_ow and c_ir(6) and c_ir(4);
    x_hb  <= c_ow and c_ir(6) and c_ir(3);
    x_hw  <= c_ow and c_ir(6) and c_ir(2);
    x_lq  <= c_ow and c_ir(6) and c_ir(1);
    x_hl  <= c_ow and c_ir(6) and c_ir(0);
    x_hu  <= c_ow and c_ir(5) and c_ir(4);
    x_h   <= c_ow and c_ir(5) and c_ir(3);
    x_ca  <= c_ow and c_ir(5) and c_ir(2);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if x_x   = '1' then c_xr  <= std_logic_vector(c_a(2 downto 0)); end if;
            if x_low = '1' then s_nlow <= unsigned(not c_a(14 downto 4)); end if;
            if x_g   = '1' then s_g   <= unsigned(c_a(14 downto 5)); end if;
            if x_nc  = '1' then s_nc  <= unsigned(c_a(14 downto 9)) or (5 downto 0 => c_a(15)); end if;
            if x_fc  = '1' then s_fc  <= unsigned(c_a(12 downto 0)); end if;
            if x_f   = '1' then s_f   <= unsigned(c_a(14 downto 6)); end if;
            if x_hb  = '1' then s_hb  <= unsigned(c_a(3 downto 0)); end if;
            if x_hw  = '1' then s_hw  <= unsigned(c_a(3 downto 0)); end if;
            if x_hl  = '1' then s_hl  <= std_logic_vector(c_a(10 downto 5)); end if;
            if x_hu  = '1' then s_hu  <= (not c_a(4)) & std_logic_vector(c_a(3 downto 0)); end if;
            if x_wd  = '1' then
                k_lx <= c_a(15 downto 0);
                k_ly <= k_lx;
                k_yx <= k_ly;
                k_xx <= k_yx;
                k_l0 <= k_xx;
                k_gk <= std_logic_vector(k_l0);
                k_lv <= k_gk;
                k_sl <= k_lv;
            end if;
            if x_by  = '1' then
                k_gg <= unsigned(c_a(7 downto 0));
                k_ngr <= k_gg;
                k_c1 <= k_ngr;
                k_c2 <= k_c1;
                k_rf <= k_c2;
                k_rm <= k_rf;
                k_th <= k_rm;
            end if;
            -- 256 steps after x_go
            if x_go = '1' then
                s_bu <= (others => '0');
            elsif s_bu(8) = '0' then
                s_bu <= s_bu + 1;
            end if;
            -- the ray that is being written
            if s_fld = '1' then
                s_ry <= (others => '0');
            elsif x_b = '1' then
                s_ry   <= s_ry + 1;
                s_hold <= std_logic_vector(c_a(14 downto 7));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The rings and the syncs
    ---------------------------------------------------------------------------
    p_ring : process(clk)
    begin
        if rising_edge(clk) then
            if s_x(0) = '1' then
                y_d1 <= std_logic_vector(m_c8(7 downto 4));
            else
                y_d1 <= std_logic_vector(m_c8(3 downto 0));
            end if;
            r_rb(to_integer(s_wp)) <= std_logic_vector(s5_y(9 downto 1)) & y_d1 & g_avid & s2_vs & s2_hs;
            s_rbq <= r_rb(to_integer(s_wp - (C_RGB - 1)));
        end if;
    end process;

    p_rra : process(clk)
    begin
        if rising_edge(clk) then
            r_ra(to_integer(s_wp)) <= '0' & i_x & std_logic_vector(i_f) & p_sd2 & p_sw2 & p_sb2;
            s_raq <= r_ra(to_integer(s_wp - (C_RGA - 1)));
        end if;
    end process;

    p_rrc : process(clk)
    begin
        if rising_edge(clk) then
            r_rc(to_integer(s_wp)) <= i_gl1 & std_logic_vector(i_fd) & s_rbq(2 downto 0);
            s_rcq <= r_rc(to_integer(s_wp - (C_RGC - 1)));
        end if;
    end process;

    p_hs(C_LAT - 11) <= s_rcq(0);
    p_vs(C_LAT - 11) <= s_rcq(1);
    p_av(C_LAT - 9)  <= s_rcq(2);

    p_syn : process(clk)
    begin
        if rising_edge(clk) then
            p_hs(C_LAT - 1 downto C_LAT - 10) <= p_hs(C_LAT - 2 downto C_LAT - 11);
            p_vs(C_LAT - 1 downto C_LAT - 10) <= p_vs(C_LAT - 2 downto C_LAT - 11);
            p_av(C_LAT - 1 downto C_LAT - 8)  <= p_av(C_LAT - 2 downto C_LAT - 9);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Columns of 4 units (4.5 at 720 lines): 4, 3 or 2 pixels. K0 = the clock a column's sum is complete. K5 .. K8: two running averages, written
    -- back. One subtract and add for both: the first at K5, the second (toward the first one as it was) at K6.
    -- The slit takes the second one's light at its column, and the colour of the next four pixels.
    ---------------------------------------------------------------------------
    p_col : process(clk)
        variable v_y : unsigned(10 downto 0);
        variable v_b : unsigned(11 downto 0);
        variable v_q : signed(12 downto 0);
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
            u_k <= u_k(7 downto 0) & '0';
            if s_av(5) = '1' and u_p = s_cwm then
                u_k(0) <= '1';
            end if;
            if u_k(0) = '1' then m_v0 <= u_s; end if;
            if u_k(2) = '1' then m_v <= m_v0; end if;
            -- the averages
            s_sr <= s_stq;
            if u_k(4) = '1' then
                e_p  <= m_v;
                e_ns <= unsigned(not s_sr(23 downto 12));
                e_nh <= unsigned(not s_sr(11 downto 0));
            else
                if s_a1 = '0' then
                    e_p <= not e_ns;
                end if;
                e_ns <= e_nh;
            end if;
            e_s1 <= not e_ns;
            e_d  <= f_s(e_p) - f_s(not e_ns);
            if s_a1 = '1' then
                v_q := e_d;
            elsif s_ac = '1' then
                v_q := shift_right(e_d, 1);
            else
                v_q := shift_right(e_d, 2);
            end if;
            e_r  <= e_s1 + unsigned(v_q(11 downto 0));
            e_r1 <= e_r;
            if g_go = '1' then
                u_cr <= (others => '0');
                u_cw <= (others => '0');
            else
                if u_k(2) = '1' then u_cr <= u_cr + 1; end if;
                if u_k(8) = '1' then u_cw <= u_cw + 1; end if;
            end if;
            -- the slit
            u_w <= '0' & u_w(3 downto 1);
            if u_k(8) = '1' and u_cw = unsigned(k_sl(8 downto 0)) then
                s_sl <= e_r;
                u_w  <= "1111";
            end if;
            if x_ca = '1' then
                u_au <= (others => '0');
                u_av <= (others => '0');
            elsif u_w(0) = '1' and s_x(0) = '1' then
                if s_x(1) = '1' then
                    u_au <= u_au + m_c8;
                else
                    u_av <= u_av + m_c8;
                end if;
            end if;
        end if;
    end process;

    s_sta <= u_cr when u_k(2) = '1' else g_c;

    p_rst : process(clk)
    begin
        if rising_edge(clk) then
            if u_k(8) = '1' then
                r_st(to_integer(u_cw)) <= std_logic_vector(e_r1 & e_r);
            end if;
            s_stq <= r_st(to_integer(s_sta));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The columns read back (two ahead of the pixel at t26): the light at the border between two columns, less the dark bound, x gain; then
    -- straight between the borders: n_l, 1023 = the light bound, at t36.  The levels count the borders beyond a bound here.
    ---------------------------------------------------------------------------
    p_get : process(clk)
        variable v_m : signed(12 downto 0);
        variable v_l : unsigned(16 downto 0);
    begin
        if rising_edge(clk) then
            if s_av(26) = '0' or g_p = s_cwm then
                g_p <= "00";
            else
                g_p <= g_p + 1;
            end if;
            -- column 0 until the line starts, 1 at t24, 2 at t26; nothing beyond the last one
            if s_av(26 downto 23) = "0000" then
                g_c <= (others => '0');
            elsif (s_av(26) = '1' and g_p = s_cwm and s_av(17) = '1') or (s_av(26) = '0' and (s_av(25) = '1' or s_av(24) = '0')) then
                g_c <= g_c + 1;
            end if;
            g_k <= g_k(6 downto 0) & '0';
            if (s_av(26) = '1' and g_p = 0) or (s_av(26) = '0' and ((s_av(24) = '1' and s_av(25) = '0') or (s_av(8) = '0' and s_x(1 downto 0) = 1))) then
                g_k(1) <= '1';
            end if;
            -- t29
            g_a <= resize(shift_right(resize(unsigned(s_sr(23 downto 12)), 13) + resize(unsigned(s_sr(11 downto 0)), 13), 3), 10);
            if g_k(3) = '1' then
                g_h1 <= g_a;  g_h2 <= g_h1;
            end if;
            g_mr <= resize(g_h1, 11) + resize(g_h2, 11);
            -- t30: less the dark bound, then x gain in two halves
            v_m := resize(f_s(g_mr), 13) - resize(f_s(not s_nlow), 13);
            if g_k(3) = '1' then
                g_m <= unsigned(v_m(10 downto 0));
                if v_m(12) = '1' then
                    g_m <= (others => '0');
                end if;
            end if;
            if g_k(3) = '1' then g_gn <= s_g(4 downto 0); else g_gn <= s_g(9 downto 5); end if;
            g_u <= unsigned(f_mul(signed('0' & g_m), g_gn)(15 downto 0));
            if g_k(5) = '1' then
                g_w <= g_u(15 downto 5);
            end if;
            -- t33
            v_l := resize(g_w, 17) + g_u;
            if g_k(6) = '1' then
                g_l1 <= v_l(12 downto 3);
                if v_l(16 downto 13) /= 0 then
                    g_l1 <= (others => '1');
                end if;
                g_nl0 <= not g_l1;
                n_p   <= "00";
            else
                n_p   <= n_p + 1;
            end if;
            -- t34, t35, t36
            if s_vc(1) = '1' then
                n_f <= n_p(0) & "000";
            elsif s_vc(0) = '0' then
                n_f <= n_p & "00";
            elsif n_p(1) = '1' then
                n_f <= "1011";
            else
                n_f <= '0' & n_p(0) & '0' & n_p(0);
            end if;
            n_sx <= f_s(g_l1) - f_s(not g_nl0);
            n_b1 <= not g_nl0;
            n_pl <= f_mul(n_sx, n_f);
            n_b2 <= n_b1;
            n_l  <= n_b2 + unsigned(n_pl(13 downto 4));

            -- the levels
            s_byd <= '0';
            if (g_mr(10 downto 1) xor (9 downto 0 => s_inv)) < (not s_nthr) then
                s_byd <= '1';
            end if;
            if x_thr = '1' then
                s_cnt  <= (others => '0');
                s_nthr <= unsigned(not c_a(14 downto 5));
                s_inv  <= c_xr(0);
            elsif g_k(6) = '1' and g_c(1 downto 0) = 0 and s_ln0 = '1' and s_av(26) = '1' and s_byd = '1' and s_cnt(9) = '0' then
                s_cnt <= s_cnt + 1;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The place: d = the pixel from the middle, turned by the tilt, 4096 a unit at K1's scale (516 / K0). Two sums a line, two a pixel.
    -- Then the longer and the shorter one of |x|, |y|, 8 a unit: what is above 45 degrees is turned over (p_sw) and only one eighth of the turn is left.
    -- Two Walls: x is the way out from the seam; Four: the longer one is.
    ---------------------------------------------------------------------------
    p_plc : process(clk)
        variable v_h : std_logic;
    begin
        if rising_edge(clk) then
            if x_go = '1' then
                l_x <= (others => '0');
                l_y <= (others => '0');
            elsif s_le = '1' or s_bu(8) = '0' then
                l_x <= l_x + (k_lx & '0');
                l_y <= l_y + (k_ly & '0');
            end if;
            -- t11
            if s_av(10) = '1' and s_av(11) = '0' then
                d_x <= l_x;
                d_y <= l_y;
            else
                d_x <= d_x + k_xx;
                d_y <= d_y + k_yx;
            end if;
            -- t12
            d_ax  <= unsigned(d_x(23 downto 9)) xor (14 downto 0 => d_x(24));
            d_nay <= unsigned(d_y(23 downto 9)) xor (14 downto 0 => not d_y(24));
            d_nx  <= d_x(24);
            d_ny  <= d_y(24);
            -- t13
            v_h := '0';
            if d_ax(14 downto 2) > (not d_nay(14 downto 2)) then
                v_h := '1';
            end if;
            if v_h = '1' then
                p_x <= d_ax;
                p_y <= not d_nay;
            else
                p_x <= not d_nay;
                p_y <= d_ax;
            end if;
            p_sw <= not v_h and not s_sw(1);
            if v_h = '1' or s_sw(1) = '0' then
                p_sb <= d_ny;
                p_sd <= '0' & not d_nx;
            else
                p_sb <= d_nx;
                p_sd <= '1' & not d_ny;
            end if;
            p_sb1 <= p_sb;  p_sb2 <= p_sb1;            -- t15
            p_sd1 <= p_sd;  p_sd2 <= p_sd1;
            p_sw1 <= p_sw;  p_sw2 <= p_sw1;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The angle, atan(p_y / p_x), by CORDIC: first 26.6 degrees down, then up or down by half as much every time. y becomes smaller, so its registers
    -- become shorter; the length (x) grows by less than 1 % after the second step and stays as it is.
    -- The first three decisions, p_sw and the sign pick an entry of a small table, the other seven are digits as they are.
    ---------------------------------------------------------------------------
    p_cor : process(clk)
        variable v_y4 : signed(13 downto 0);
        variable v_y5 : signed(12 downto 0);
        variable v_y6 : signed(11 downto 0);
        variable v_y7, v_y8 : signed(10 downto 0);
        variable v_y9, v_ya : signed(8 downto 0);
        variable v_yb : signed(6 downto 0);
        variable v_y3 : signed(14 downto 0);
        variable v_n  : std_logic;
    begin
        if rising_edge(clk) then
            -- t14, t15
            z_x2 <= signed(resize(p_x, 16) + p_y(14 downto 1));
            z_y2 <= signed(p_y) - signed('0' & p_x(14 downto 1));
            z_x3 <= f_rot(z_x2, z_y2, 2, z_y2(14));
            v_y3 := f_rot(z_y2, z_x2, 2, not z_y2(14));
            z_y3 <= v_y3(13 downto 0);
            -- t16, t17, t18
            v_y4 := f_rot(z_y3, z_x3, 3, not z_y3(13));
            z_y4 <= v_y4(12 downto 0);
            z_x4 <= z_x3(15 downto 3);
            v_y5 := f_rot(z_y4, z_x4, 1, not z_y4(12));
            z_y5 <= v_y5(11 downto 0);
            z_x5 <= z_x4;
            v_y6 := f_rot(z_y5, z_x5, 2, not z_y5(11));
            z_y6 <= v_y6(10 downto 0);
            z_x6 <= z_x5;
            -- t19
            v_y7 := f_rot(z_y6, z_x6, 3, not z_y6(10));
            v_y8 := f_rot(v_y7, z_x6, 4, not v_y7(10));
            z_y8 <= v_y8(8 downto 0);
            z_x7 <= z_x6;
            -- t20
            v_y9 := f_rot(z_y8, z_x7, 5, not z_y8(8));
            v_ya := f_rot(v_y9, z_x7, 6, not v_y9(8));
            z_ya <= v_ya(6 downto 0);
            z_xa <= z_x7(12 downto 6);
            -- the decisions, together at t21
            v_yb := f_rot(z_ya, z_xa, 1, not z_ya(6));
            z_d2 <= z_d2(5 downto 0) & not z_y2(14);
            z_d3 <= z_d3(4 downto 0) & not z_y3(13);
            z_d4 <= z_d4(3 downto 0) & not z_y4(12);
            z_d5 <= z_d5(2 downto 0) & not z_y5(11);
            z_d6 <= z_d6(1 downto 0) & not z_y6(10);
            z_d7 <= z_d7(1 downto 0) & not v_y7(10);
            z_d8 <= z_d8(0) & not z_y8(8);
            z_d9 <= z_d9(0) & not v_y9(8);
            z_da <= not z_ya(6);
            z_db <= not v_yb(6);
            -- t22, t23: 1024 a radian
            z_a5 <= C_ATN(to_integer(unsigned(std_logic_vector'(s_raq(0) & s_raq(1) & z_d2(6) & z_d3(5) & z_d4(4)))));
            v_n  := s_raq(0) xor s_raq(1);
            z_lo <= signed(std_logic_vector'(not z_d5(3) & z_d6(2) & z_d7(2) & z_d8(1) & z_d9(1) & z_da & z_db)) xor (6 downto 0 => v_n);
            z_n  <= z_a5 + z_lo;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The depth: the way out from the seam as a number of 3 bits of octave and 5 bits, 3 more for the way to the next entry. The tables r_d1, r_d2 have
    -- the depth as moments (i_mo, 128 each, t25), the seam's light and the rays' contrast. Near the middle the rays become finer than the pixels: the
    -- contrast goes there too, by the logarithm of the distance (from the CORDIC) and k_rf.
    ---------------------------------------------------------------------------
    p_dep : process(clk)
        variable v_e  : std_logic_vector(2 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_t  : unsigned(9 downto 0);
        variable v_n  : unsigned(7 downto 0);
        variable v_u  : unsigned(7 downto 0);
        variable v_w  : unsigned(5 downto 0);
        variable v_m  : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            -- t14
            if p_sw = '1' then i_a <= p_y; else i_a <= p_x; end if;
            -- t15: shifted up until its first 1 is in front, by 4, 2, 1
            v_e := "000";
            v_s := i_a(9 downto 0) & "00";
            if i_a(13 downto 10) /= "0000" then
                v_e(2) := '1';
                v_s := i_a(13 downto 2);
            end if;
            v_t := v_s(9 downto 0);
            if v_s(11 downto 10) /= "00" then
                v_e(1) := '1';
                v_t := v_s(11 downto 2);
            end if;
            v_e(0) := v_t(9);
            if v_t(9) = '1' or v_e(2 downto 1) = "00" then
                v_n := v_t(8 downto 1);
            else
                v_n := v_t(7 downto 0);
            end if;
            i_x <= v_e & std_logic_vector(v_n(7 downto 3));
            i_f <= v_n(2 downto 0);
            if i_a(14) = '1' then
                i_x <= (others => '1');
            end if;
            -- the tables: t22
            s_d1q <= r_d1(to_integer(unsigned(s_raq(14 downto 7))));
            s_d2q <= r_d2(to_integer(unsigned(s_raq(14 downto 7))));
            i_f1  <= unsigned(s_raq(6 downto 4));
            -- t23
            i_m  <= unsigned(s_d1q(15 downto 5));
            i_sl <= unsigned(s_d1q(4 downto 0));
            i_f2 <= i_f1;
            i_gl <= unsigned(s_d2q(15 downto 6));
            i_fa <= unsigned(s_d2q(5 downto 1));
            -- t24, t25
            i_pr  <= f_mul(f_s(i_sl), i_f2);
            i_nm1 <= not i_m;
            i_mo  <= not (i_nm1 + unsigned(i_pr(7 downto 2)));

            -- t20: the logarithm, 16 an octave
            v_e := "000";
            v_u := unsigned(z_x7(6 downto 0)) & '0';
            if z_x7(10 downto 7) /= "0000" then
                v_e(2) := '1';
                v_u := unsigned(z_x7(10 downto 3));
            end if;
            v_w := v_u(5 downto 0);
            if v_u(7 downto 6) /= "00" then
                v_e(1) := '1';
                v_w := v_u(7 downto 2);
            end if;
            v_e(0) := v_w(5);
            if v_w(5) = '1' then
                v_m := v_w(4 downto 1);
            else
                v_m := v_w(3 downto 0);
            end if;
            i_rc <= unsigned(v_e) & v_m;
            if z_x7(11) = '1' then
                i_rc <= (others => '1');
            end if;
            i_rd <= resize(f_s(i_rc), 9) + resize(signed(k_rf), 9);
            if i_rd(8) = '1' then
                i_fr1 <= (others => '0');
            elsif i_rd(7 downto 5) /= "000" then
                i_fr1 <= (others => '1');
            else
                i_fr1 <= unsigned(i_rd(4 downto 0));
            end if;
            i_fr <= i_fr1;
            -- t24
            if i_fa < i_fr then i_fd <= i_fa; else i_fd <= i_fr; end if;
            i_gl1 <= std_logic_vector(resize(shift_right(i_gl + unsigned(std_logic_vector'((s_x(0) xor s_ln(0)) & s_x(0))), 2), 8));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Which moment, which ray, which height; the even one's and the odd one's address, and how far from the even one to the odd one
    ---------------------------------------------------------------------------
    p_adr : process(clk)
        variable v_o : unsigned(6 downto 0);
        variable v_z : unsigned(1 downto 0);
        variable v_c : std_logic;
        variable v_q : unsigned(11 downto 0);
        variable v_b : unsigned(7 downto 0);
        variable v_h, v_u : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            q_sd1 <= s_raq(3 downto 2);                -- t22
            q_sd2 <= q_sd1;
            q_sd3 <= q_sd2;
            q_sd4 <= q_sd3;
            q_sd5 <= q_sd4;                            -- t26
            q_sdl <= q_sdl(13 downto 0) & q_sd5(0);
            -- the moment
            v_o  := s_f(8 downto 2) xor (6 downto 0 => s_sw(3));
            v_z  := s_f(1 downto 0) xor (1 downto 0 => s_sw(3));                      -- (quarters: on so many of every four pixels)
            v_c  := '0';
            if v_z > unsigned(std_logic_vector'((s_x(0) xor s_ln(0)) & s_x(0))) then
                v_c := '1';
            end if;
            v_q  := (i_mo & '1') + (v_o & v_c);        -- t26
            q_s  <= v_q(11 downto 1);
            q_m  <= s_hb + (q_s(10 downto 7) xor (3 downto 0 => s_sw(3)));    -- t27
            q_w  <= q_s(6 downto 0) xor (6 downto 0 => s_sw(3));
            q_mo <= q_m(3 downto 1);                   -- t28
            q_me <= q_m(3 downto 1) + ("00" & q_m(0));
            q_w1 <= q_w xor (6 downto 0 => q_m(0));
            q_w2 <= q_w1;
            q_w3 <= q_w2;
            q_w4 <= q_w3;
            q_w5 <= q_w4;                              -- t32
            -- the ray: 256 a wall, 93 from wall to wall, K2 rays a radian around the middle
            q_p0 <= f_mul(z_n, unsigned(k_gk(3 downto 0)));                   -- t24
            q_p1 <= f_mul(z_n, unsigned(k_gk(7 downto 4)));
            q_p2 <= f_mul(z_n, unsigned(k_gk(11 downto 8)));
            q_s1 <= resize(q_p1, 17) + shift_right(q_p0, 4);
            q_p3 <= q_p2;
            q_s2 <= resize(q_p3, 17) + shift_right(q_s1, 4);
            case q_sd5 is
                when "00"   => v_b := to_unsigned(128, 8);
                when "01"   => v_b := to_unsigned(221, 8);
                when "10"   => v_b := to_unsigned(58, 8);
                when others => v_b := to_unsigned(151, 8);
            end case;
            q_r  <= (v_b & "00000") + unsigned(q_s2(13 downto 1));            -- t27
            q_ro <= q_r(12 downto 6);                                         -- t28
            q_re <= q_r(12 downto 6) + ("000000" & q_r(5));
            q_rf <= q_r(4 downto 0) xor (4 downto 0 => q_r(5));
            q_rf1 <= q_rf;
            q_rf2 <= q_rf1;                            -- t30
            -- the height: 64 over the half turn (two pixels ahead of the rest)
            v_u  := (not z_n(11)) & unsigned(z_n(10 downto 0));               -- (+ 2048: no sign in the sum)
            q_h1 <= resize(v_u, 13) + shift_right(v_u, 2);                    -- t24
            v_h  := q_h1(12 downto 1) - 272;
            q_h  <= v_h(10 downto 0);
            q_ho <= q_h(10 downto 6);
            q_he <= q_h(10 downto 6) + ("0000" & q_h(5));
            q_hf <= q_h(4 downto 0) xor (4 downto 0 => q_h(5));
            q_hf1 <= q_hf;
            q_hf2 <= q_hf1;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The walls' memories, t29. The processor writes a moment that is not shown
    ---------------------------------------------------------------------------
    w_ab <= s_ry(7 downto 1) & s_hw(3 downto 1);
    w_ah <= s_ry(7 downto 3) & s_hw(3 downto 1);
    w_db <= std_logic_vector(c_a(14 downto 7));
    w_dh <= s_hl & s_hu & (not c_a(4)) & std_logic_vector(c_a(3 downto 0));

    p_b00 : process(clk)
    begin
        if rising_edge(clk) then
            if x_b = '1' and s_ry(0) = '0' and s_hw(0) = '0' then r_b00(to_integer(w_ab)) <= w_db; end if;
            s_b00 <= r_b00(to_integer(q_re & q_me));
        end if;
    end process;
    p_b01 : process(clk)
    begin
        if rising_edge(clk) then
            if x_b = '1' and s_ry(0) = '0' and s_hw(0) = '1' then r_b01(to_integer(w_ab)) <= w_db; end if;
            s_b01 <= r_b01(to_integer(q_re & q_mo));
        end if;
    end process;
    p_b10 : process(clk)
    begin
        if rising_edge(clk) then
            if x_b = '1' and s_ry(0) = '1' and s_hw(0) = '0' then r_b10(to_integer(w_ab)) <= w_db; end if;
            s_b10 <= r_b10(to_integer(q_ro & q_me));
        end if;
    end process;
    p_b11 : process(clk)
    begin
        if rising_edge(clk) then
            if x_b = '1' and s_ry(0) = '1' and s_hw(0) = '1' then r_b11(to_integer(w_ab)) <= w_db; end if;
            s_b11 <= r_b11(to_integer(q_ro & q_mo));
        end if;
    end process;

    p_h00 : process(clk)
    begin
        if rising_edge(clk) then
            if x_h = '1' and s_ry(2) = '0' and s_hw(0) = '0' then r_h00(to_integer(w_ah)) <= w_dh; end if;
            s_h00 <= r_h00(to_integer(q_he & q_me));
        end if;
    end process;
    p_h01 : process(clk)
    begin
        if rising_edge(clk) then
            if x_h = '1' and s_ry(2) = '0' and s_hw(0) = '1' then r_h01(to_integer(w_ah)) <= w_dh; end if;
            s_h01 <= r_h01(to_integer(q_he & q_mo));
        end if;
    end process;
    p_h10 : process(clk)
    begin
        if rising_edge(clk) then
            if x_h = '1' and s_ry(2) = '1' and s_hw(0) = '0' then r_h10(to_integer(w_ah)) <= w_dh; end if;
            s_h10 <= r_h10(to_integer(q_ho & q_me));
        end if;
    end process;
    p_h11 : process(clk)
    begin
        if rising_edge(clk) then
            if x_h = '1' and s_ry(2) = '1' and s_hw(0) = '1' then r_h11(to_integer(w_ah)) <= w_dh; end if;
            s_h11 <= r_h11(to_integer(q_ho & q_mo));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Straight between: first the two rays (heights) of each of the two moments, then the moments. Of the heights' numbers one a pixel: for Own
    -- Colours in turn light, Cb, light, Cr; else the light.
    ---------------------------------------------------------------------------
    h_7 <= h_dl(55 downto 48);

    p_btw : process(clk)
        variable v_e  : signed(9 downto 0);
        variable v_t  : signed(13 downto 0);
        variable v_f  : signed(8 downto 0);
        variable v_g  : signed(12 downto 0);
        variable v_own : std_logic;
    begin
        if rising_edge(clk) then
            v_own := '0';
            if k_th(2 downto 0) = 0 then v_own := '1'; end if;
            -- t30
            b_n00 <= unsigned(not s_b00(7 downto 2));
            b_n01 <= unsigned(not s_b01(7 downto 2));
            b_10  <= unsigned(s_b10(7 downto 2));
            b_11  <= unsigned(s_b11(7 downto 2));
            if s_x(0) = '0' or v_own = '0' then
                h_n00 <= unsigned(not s_h00(15 downto 10));
                h_n01 <= unsigned(not s_h01(15 downto 10));
                h_10  <= unsigned(s_h10(15 downto 10));
                h_11  <= unsigned(s_h11(15 downto 10));
            elsif s_x(1) = '0' then
                h_n00 <= unsigned(not s_h00(9 downto 5)) & '1';
                h_n01 <= unsigned(not s_h01(9 downto 5)) & '1';
                h_10  <= unsigned(s_h10(9 downto 5)) & '0';
                h_11  <= unsigned(s_h11(9 downto 5)) & '0';
            else
                h_n00 <= unsigned(not s_h00(4 downto 0)) & '1';
                h_n01 <= unsigned(not s_h01(4 downto 0)) & '1';
                h_10  <= unsigned(s_h10(4 downto 0)) & '0';
                h_11  <= unsigned(s_h11(4 downto 0)) & '0';
            end if;
            -- t31, t32: the even moment, the odd one
            b_e0 <= not b_n00;
            b_e1 <= f_mul(f_s(b_10) - f_s(not b_n00), q_rf2);
            b_ne <= not ((b_e0 & "000") + unsigned(b_e1(10 downto 2)));
            b_o0 <= not b_n01;
            b_o1 <= f_mul(f_s(b_11) - f_s(not b_n01), q_rf2);
            b_o  <= (b_o0 & "000") + unsigned(b_o1(10 downto 2));
            -- t33, t34
            b_e3 <= not b_ne;
            v_e  := f_s(b_o) - f_s(not b_ne);
            b_m1 <= f_mul(v_e, q_w5(6 downto 4));
            b_m2 <= f_mul(v_e, q_w5(3 downto 0));
            v_t  := resize(b_m1, 14) + shift_right(b_m2, 4);
            b_r  <= b_e3 + unsigned(v_t(11 downto 3));

            h_e0 <= not h_n00;
            h_e1 <= f_mul(f_s(h_10) - f_s(not h_n00), q_hf2);
            h_ne <= not ((h_e0 & "00") + unsigned(h_e1(10 downto 3)));
            h_o0 <= not h_n01;
            h_o1 <= f_mul(f_s(h_11) - f_s(not h_n01), q_hf2);
            h_o  <= (h_o0 & "00") + unsigned(h_o1(10 downto 3));
            h_e3 <= not h_ne;
            v_f  := f_s(h_o) - f_s(not h_ne);
            h_m1 <= f_mul(v_f, q_w5(6 downto 4));
            h_m2 <= f_mul(v_f, q_w5(3 downto 0));
            v_g  := resize(h_m1, 13) + shift_right(h_m2, 4);
            h_1  <= h_e3 + unsigned(v_g(10 downto 3));
            -- on until the brightness is there: t41 (which is t39 for the height, two pixels ahead)
            h_dl <= h_dl(47 downto 0) & h_1;
            -- the light; Own Colours: half of it and an eighth (then it goes through the table of Black and White)
            if s_x(0) = '0' or v_own = '0' then
                h_l <= h_7;
                if v_own = '1' then
                    h_l <= (h_7(7) and h_7(6)) & (h_7(7) xor h_7(6)) & (not h_7(6)) & h_7(5 downto 1);
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Heat = (brightness x gain) ^ 2 + the seam's light; one table over it. Gain less darkness toward the rim; the part of the contrast that has faded
    -- becomes an even half. Where the scene stands in front only the seam's light is left.
    ---------------------------------------------------------------------------
    p_hea : process(clk)
        variable v_p  : signed(12 downto 0);
        variable v_s  : signed(13 downto 0);
        variable v_x  : unsigned(10 downto 0);
        variable v_g  : signed(13 downto 0);
        variable v_k  : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            t_rt <= resize(o_q(22 downto 14), 10) - 5;
            if t_rt(9) = '1' then
                t_rm <= (others => '0');
            elsif t_rt(8 downto 7) /= "00" then
                t_rm <= (others => '1');
            else
                t_rm <= unsigned(t_rt(6 downto 2));
            end if;
            t_rp <= f_mul(f_s(k_rm(4 downto 0)), t_rm);
            t_g  <= not (k_ngr(6 downto 0) + unsigned(t_rp(9 downto 5)));
            -- t33
            t_fd <= unsigned(s_rcq(7 downto 3));
            t_s1 <= unsigned(s_rcq(15 downto 8));
            -- t34
            v_p   := f_mul(f_s(t_g), t_fd);
            t_f   <= unsigned(v_p(11 downto 5));
            t_ng1 <= not t_g;
            -- t35
            t_o  <= not (t_ng1 + t_f);
            t_x1 <= f_mul(f_s(b_r), t_f(6 downto 3));
            t_x0 <= f_mul(f_s(b_r), t_f(2 downto 0));
            -- t36
            v_s  := t_x1 + resize(shift_right(t_x0, 3), 14);
            v_x  := unsigned(v_s(13 downto 3)) + (t_o & '0');
            if v_x(10 downto 9) /= "00" then
                t_x <= (others => '1');
            else
                t_x <= v_x(8 downto 0);
            end if;
            -- t37, t38: the square / 128
            t_h2 <= f_sq5(t_x(8 downto 4));
            t_hl <= f_mul(f_s(t_x(8 downto 4)), t_x(3 downto 0));
            t_lc <= t_x(3) and t_x(2);
            t_e  <= (t_h2 & t_lc) + unsigned(t_hl(9 downto 2));
            if f_sc(37) = '1' then
                t_e <= (others => '0');
            end if;
            -- the seam
            t_s2 <= t_s1;  t_s3 <= t_s2;  t_s4 <= t_s3;           -- t36
            t_p1 <= f_mul(f_s(t_s4), k_gg(6 downto 4));
            t_p0 <= f_mul(f_s(t_s4), k_gg(3 downto 0));
            v_g  := resize(t_p1 & '0', 14) + shift_right(t_p0, 3);
            if v_g(12 downto 11) /= "00" then
                t_gl <= (others => '1');
            else
                t_gl <= unsigned(v_g(10 downto 0));
            end if;
            -- t39, t40
            t_h <= resize(t_e, 12) + t_gl;
            v_k := t_h(11 downto 4) - 24;
            if t_h(11 downto 7) = 0 then
                t_ix <= '0' & t_h(6 downto 0);
            elsif t_h(11 downto 7) < 3 then
                t_ix <= "10" & t_h(8) & t_h(6 downto 2);
            elsif v_k(7 downto 6) /= "00" then
                t_ix <= (others => '1');
            else
                t_ix <= "11" & v_k(5 downto 0);
            end if;
            -- t41, t42
            s_htq <= r_ht(to_integer(t_ix));
            t_a <= unsigned(s_htq(15 downto 8));
            t_w <= unsigned(s_htq(7 downto 0));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The scene in front: f_ll = the smooth light less K4's level. Above 0 the scene, below the wall; both come up from dark at that edge (f_l, 63 = 1).
    -- On the scene falls some of the light of the ray behind it (f_r), less where it is bright itself.
    ---------------------------------------------------------------------------
    f_lc <= resize(f_s(n_l), 12) + signed(k_lv(11 downto 0));

    p_sce : process(clk)
        variable v_n : unsigned(10 downto 0);
        variable v_v : unsigned(6 downto 0);
        variable v_i : std_logic_vector(10 downto 0);
        variable v_l : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            -- t37
            f_ll <= f_lc;
            f_sc <= f_sc(43 downto 37) & (not f_lc(11) and not s_sw(0));
            v_n  := resize(n_l, 11) + 63;                                 -- (960 - n_l) / 32, 0 .. 15
            f_s0 <= not v_n(8 downto 5);
            if v_n(10) = '1' then
                f_s0 <= (others => '0');
            elsif v_n(9) = '0' then
                f_s0 <= (others => '1');
            end if;
            f_sm <= f_s0;                              -- t38
            -- t38
            v_i := std_logic_vector(f_ll(10 downto 0));
            if f_ll(11) = '1' then
                v_i := '0' & not v_i(10 downto 1);
            end if;
            if s_sw(0) = '1' or v_i(10 downto 7) /= "0000" then
                f_v <= (others => '1');
            else
                f_v <= unsigned(v_i(6 downto 0));
            end if;
            -- t39 .. t42
            v_v := (others => '0');
            if f_sc(38) = '1' then v_v := to_unsigned(6, 7); end if;
            v_l := shift_right(f_v, 1) + shift_right(f_v, 2) + v_v;
            if v_l(6) = '1' then
                f_l1 <= (others => '1');
            else
                f_l1 <= v_l(5 downto 0);
            end if;
            f_l2 <= f_l1;
            f_l3 <= f_l2;
            f_l  <= f_l3;
            -- the rays' light: t37 .. t42
            if t_x(8 downto 3) < k_c1(5 downto 0) then
                f_z1 <= t_x(8 downto 3);
            else
                f_z1 <= k_c1(5 downto 0);
            end if;
            f_z2 <= f_s(f_z1) + signed(k_c2(6 downto 0));
            f_pz <= f_mul(f_z2, f_sm);
            f_r1 <= to_unsigned(173, 8) + unsigned(f_pz(10 downto 3));
            f_r2 <= f_r1;
            f_r  <= f_r2;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The colours. The live light, sharp, levelled as n_l is (y_l, t40), or the wall's. Table r_c1 has the light of the colour, in 64 steps, r_c2 its Cb
    -- on even pixels and its Cr on odd ones, in 32: a dither of 4 and of 8 levels hides them (even over two pixels: [1 2 1] makes it flat).
    -- Own Colours: as the camera has them.
    ---------------------------------------------------------------------------
    p_clr : process(clk)
        variable v_m : signed(9 downto 0);
        variable v_s : signed(15 downto 0);
        variable v_d : unsigned(8 downto 0);
        variable v_r : std_logic;
        variable v_o : std_logic_vector(7 downto 0);
    begin
        if rising_edge(clk) then
            -- t37, t38
            y_r <= unsigned(s_rbq(15 downto 7));
            v_m := f_s(y_r) - f_s(not s_nlow(10 downto 2));
            y_m <= unsigned(v_m(8 downto 0));
            if v_m(9) = '1' then
                y_m <= (others => '0');
            end if;
            -- t39, t40
            y_p1 <= f_mul(f_s(y_m), s_g(9 downto 5));
            y_p0 <= f_mul(f_s(y_m), s_g(4 downto 0));
            v_s  := resize(y_p1, 16) + shift_right(y_p0, 5);
            y_l  <= unsigned(v_s(10 downto 3));
            if v_s(15 downto 11) /= "00000" then
                y_l <= (others => '1');
            end if;
            -- t41
            if f_sc(40) = '1' then v_ix <= y_l; else v_ix <= h_l; end if;
            -- t42; Rainbow goes on from one wall to the next
            v_r := '0';
            if k_th(2 downto 0) = 1 and f_sc(41) = '0' then
                v_r := q_sdl(14);
            end if;
            v_d  := resize(v_ix, 9) + unsigned(std_logic_vector'("000" & v_r & "000" & (s_x(0) xor s_ln(0)) & s_x(0)));
            v_i6 <= v_d(7 downto 2);
            if v_d(8) = '1' then
                v_i6 <= (others => '1');
            end if;
            v_d  := resize(v_ix, 9) + unsigned(std_logic_vector'("000" & v_r & "00" & (s_x(1) xor s_ln(0)) & s_x(1) & (s_x(2) xor s_ln(1))));
            v_i5 <= v_d(7 downto 3);
            if v_d(8) = '1' then
                v_i5 <= (others => '1');
            end if;
            -- t43
            s_c1q <= r_c1(to_integer(v_a1));
            s_c2q <= r_c2(to_integer(v_a2));
            -- the picture's own colour comes in halves; the wall's from its memory; each every four pixels
            y_n1 <= s_rbq(6 downto 3);
            y_n  <= y_n1;
            if f_sc(41) = '1' then
                v_o := y_n & y_n1;
            else
                v_o := std_logic_vector((not h_7(7)) & (not h_7(7)) & h_7(6 downto 1));
            end if;
            if s_x(1 downto 0) = 1 then v_u <= v_o; end if;
            if s_x(1 downto 0) = 3 then v_v <= v_o; end if;
            -- t44
            v_y0 <= unsigned(s_c1q);
            if k_th(2 downto 0) /= 0 then
                v_c0 <= signed(s_c2q);
            elsif s_x(0) = '0' then
                v_c0 <= signed(v_u);
            else
                v_c0 <= signed(v_v);
            end if;
        end if;
    end process;

    v_th <= k_th(1 downto 0) - 1;
    v_a1 <= v_th & f_sc(42) & v_i6;
    v_a2 <= v_th & f_sc(42) & v_i5 & not s_x(0);

    ---------------------------------------------------------------------------
    -- The products: light = Y0 x A x L + white, colour = C0 x A x L; a soft shoulder above 0.6.  703 = 1 from here on
    ---------------------------------------------------------------------------
    p_mix : process(clk)
        variable v_a : unsigned(7 downto 0);
        variable v_w : unsigned(7 downto 0);
        variable v_s : signed(12 downto 0);
        variable v_p : signed(13 downto 0);
        variable v_b : signed(7 downto 0);
        variable v_c : signed(12 downto 0);
        variable v_t : signed(11 downto 0);
        variable v_e : signed(10 downto 0);
        variable v_k : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            -- t43: the wall: A and its white; the scene: the rays' light, and some of the seam's
            v_w := f_l & "00";
            if t_w < v_w then v_w := t_w; end if;
            v_a := t_a;
            if f_sc(42) = '1' then
                v_a := f_r;
                v_w := shift_right(t_a, 2) + shift_right(t_w, 1);
            end if;
            w_a1 <= f_mul(f_s(v_a), f_l(5 downto 3));
            w_a0 <= f_mul(f_s(v_a), f_l(2 downto 0));
            w_w1 <= v_w;
            -- t44
            v_s  := resize(w_a1, 13) + shift_right(w_a0, 3);
            w_a  <= unsigned(v_s(10 downto 3));
            w_w2 <= w_w1;
            v_k  := ('0' & w_w1(6 downto 3)) + unsigned(std_logic_vector'("000" & (s_x(1) xor s_ln(0)) & s_x(1)));
            w_pl <= v_k(4 downto 2);
            -- t45: in the seam's light the scene's colour becomes paler, down to a half (w_pl, dithered)
            w_y1 <= f_mul(f_s(v_y0), w_a(7 downto 4));
            w_y0 <= f_mul(f_s(v_y0), w_a(3 downto 0));
            v_b  := (others => '0');
            if f_sc(44) = '1' then
                if w_pl(2 downto 1) /= "00" then
                    v_b := shift_right(v_c0, 1);
                elsif w_pl(0) = '1' then
                    v_b := shift_right(v_c0, 2);
                end if;
            end if;
            w_c  <= v_c0 - v_b;
            w_a2 <= w_a;
            w_w3 <= w_w2;
            -- t46
            v_p  := resize(w_y1, 14) + shift_right(w_y0, 4);
            w_y  <= unsigned(v_p(11 downto 1));
            w_c1 <= f_mul(w_c, w_a2(7 downto 4));
            w_c0 <= f_mul(w_c, w_a2(3 downto 0));
            w_w4 <= w_w3;
            -- t47
            w_t  <= resize(w_y, 12) + (w_w4 & "00");
            v_c  := resize(w_c1, 13) + shift_right(w_c0, 4);
            v_t  := v_c(12 downto 1);
            if v_t(11) = '0' and (v_t(10 downto 9) /= "00" or v_t(8 downto 6) = "111") then
                w_cs <= to_signed(447, 10);
            elsif v_t(11) = '1' and (v_t(10 downto 9) /= "11" or v_t(8 downto 6) = "000") then
                w_cs <= to_signed(-448, 10);
            else
                w_cs <= v_t(9 downto 0);
            end if;
            -- t48
            w_d  <= f_s(w_t) - 422;
            w_t1 <= w_t(9 downto 0);
            w_cu <= w_cs;
            -- t49, t50: the slope: 1, 7/8, 1/2, 1/4, 1/16
            w_x <= signed('0' & w_t1);
            w_z <= (others => '0');
            if w_d(12) = '0' then
                if w_d(11 downto 9) /= "000" then
                    w_x <= to_signed(422 + 208, 11);
                    w_z <= "00" & w_d(12 downto 4);
                elsif w_d(8) = '1' then
                    w_x <= to_signed(422 + 112, 11);
                    w_z <= w_d(12 downto 2);
                elsif w_d(7) = '1' then
                    w_x <= to_signed(422 + 48, 11);
                    w_z <= w_d(11 downto 1);
                else
                    w_z <= "1111111" & not w_d(6 downto 3);
                end if;
            end if;
            v_e := w_x + w_z;
            s_ey <= unsigned(v_e(9 downto 0));
            if v_e(9) = '1' and (v_e(8) = '1' or v_e(7 downto 6) = "11") then
                s_ey <= to_unsigned(703, 10);
            end if;
            if p_av(C_E - 1) = '0' then
                s_ey <= (others => '0');
            end if;
            if p_av(C_E - 2) = '1' then
                if s_x(0) = '1' then s_eu <= w_cu; else s_ev <= w_cu; end if;
            elsif p_av(C_E - 1) = '0' then
                s_eu <= (others => '0');
                s_ev <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Out: light 0 .. 703 to luma 64 .. 767, [1 2 1] on Y, U and V, gate
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_y : unsigned(11 downto 0);
        variable v_u, v_v : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- (s_oy1 holds the light + 128: twice that over 4 is luma's 64)
            s_oy1 <= s_ey + 128;
            s_oy2 <= s_oy1 - 128;
            v_y   := resize(s_ey, 12) + resize(s_oy2, 12) + resize(s_oy1 & '1', 12);
            s_ou1 <= s_eu;  s_ou2 <= s_ou1;
            v_u   := resize(s_eu, 12) + resize(s_ou2, 12) + resize(s_ou1 & '1', 12);
            s_ov1 <= s_ev;  s_ov2 <= s_ov1;
            v_v   := resize(s_ev, 12) + resize(s_ov2, 12) + resize(s_ov1 & '1', 12);

            -- C_E + 2 (inside the program U is Cb and V is Cr; the hardware has them the other way round)
            if p_av(C_LAT - 1) = '1' then
                s_out.y <= std_logic_vector(v_y(11 downto 2));
                s_out.u <= (not v_v(11)) & std_logic_vector(v_v(10 downto 2));
                s_out.v <= (not v_u(11)) & std_logic_vector(v_u(10 downto 2));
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
