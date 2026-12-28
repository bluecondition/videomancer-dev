-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Nave
-- Author:              czartroniks
--
-- The live picture as the stained glass of a row of tall pointed windows in a dark stone hall. Every pane takes the colour of the picture behind it,
-- the picture's own detail is the painting on the glass; the windows' light lies on the floor in their colours, and shafts of the glass's light
-- come down through dusty air at the sun's angle. The stone is plain: blocks, joints, one round shade a pillar, a lit rim round the glass.
--
-- The picture is kept in cells of 32 x 32 units (a unit = a pixel of the 1080-line picture): 60 x 34 of them, 45 x 34 on 4 : 3, light 6 bits, Cb and
-- Cr 5 bits. Light and colour (Cb and Cr by turns: Cb with the even pixels, Cr with the odd ones) all the way; everything that multiplies a pixel is
-- added up as logarithms and goes through one table.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch (U / V swapped here: inside, U is Cb and V is Cr), source, field start s_fld, counters
--   p_osc     the built-in picture for S11 = Osc: two slow slanted waves as soft coloured lights, and one hard slanted edge
--   p_rlv     two rings in block RAM carry picture, avid and syncs to the last stages (p_syn: from there on flip-flops)
--   p_cam     K6: the light fades to a plain grey
--   p_row     where the line is in the rows of cells
--   p_sum     cells coming in: running sums of 8 x 8 samples
--   p_lin     a line's numbers from the processor, and what follows from the line's place
--   p_cel     the unit that turns a row's sums into cells (a cell holds its number against noise); the wide light's row, eased down
--   p_rdr     which cell a pixel reads: its pane's, the glass's beside the stone, the window's on the floor
--   p_liv     the live pixel: light as [1 2 1], colour x K6
--   p_wid     the wide light at the pixel, eased across
--   p_pan     the panes: the nearest of four points, the lead between them
--   p_geo     the building: distance to the glass's edge (what follows from it: the table r_geo), blocks, rim
--   p_src, p_gan, p_mix    a pixel: source x gain + light of its own + shafts; grey, negative; the end curve; Cb and Cr side by side again
--   p_shr, p_shm    the shafts: reading the row of beams (x the cloud), renewing it line by line
--   p_cpu     a tiny processor for everything that happens once a field and once a line. Its program is in this file, in the lines that start
--             with "--|"; the table r_pm below them is made from those lines
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.
--   t4  s4_y, s4_oy        t5  s5_y; s_x = the pixel's number        t26  the shafts' fetches begin
--   C_P = 33   l_y  the picture's light (black 64, white 940), after K6        C_P + 2  e_w the wide light
--   C_P - 2    a_g  the place in the panes        C_P + 2  d_d  distance to the glass's edge; the nearest point
--   C_P + 3    e_y3 the live light        C_P + 5  r_cw  the cell a pixel reads        C_P + 9  e_ys, e_cs, e_g8  source and gain
--   C_P + 12   e_yt, e_ct  everything added        C_P + 14  the end curve's tables
--   C_E = C_P + 19   s_ey, s_eu, s_ev        C_E + 4 = data_out

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use ieee.math_real.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture nave of program_top is

    constant C_P   : natural := 33;            -- the stage of l_y
    constant C_E   : natural := C_P + 19;      -- the picture's last stage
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
    type t_r16 is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_c16 is array (0 to 2047) of std_logic_vector(15 downto 0);
    constant C_PMA : natural := 10;                                                      -- the processor's memory: 2 ** C_PMA words
    type t_pm  is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    -- the panes' points: place in the square across and down (6 bits each, 1/64 square, +-27), the pane's own brightness (4 bits)
    function f_pts return t_r16 is
        variable r : t_r16;
        variable s : unsigned(31 downto 0) := x"2F6E2B1D";
        variable a, b : integer;
    begin
        for i in 0 to 255 loop
            s := resize(s * to_unsigned(1664525, 32) + to_unsigned(1013904223, 32), 32);
            a := (to_integer(s(31 downto 20)) * 55) / 4096 - 27;
            s := resize(s * to_unsigned(1664525, 32) + to_unsigned(1013904223, 32), 32);
            b := (to_integer(s(31 downto 20)) * 55) / 4096 - 27;
            s := resize(s * to_unsigned(1664525, 32) + to_unsigned(1013904223, 32), 32);
            r(i) := std_logic_vector(to_signed(a, 6)) & std_logic_vector(to_signed(b, 6)) & std_logic_vector(s(31 downto 28));
        end loop;
        return r;
    end function;

    -- gain from its logarithm: 64 x 2^((a - 204) / 32), 0 below 1/64
    function f_exp return t_r16 is
        variable r : t_r16 := (others => (others => '0'));
        variable v : integer;
    begin
        for i in 12 to 255 loop
            v := integer(64.0 * 2.0 ** (real(i - 204) / 32.0));
            if v > 255 then v := 255; end if;
            r(i) := std_logic_vector(to_unsigned(v, 16));
        end loop;
        return r;
    end function;

    -- the enamel: place a = (light - wide light + 256) / 2 (876 = white) -> 32 log2 of clamp(1.02 + 3.4 d, .10, 1.45)
    function f_enam return t_r16 is
        variable r : t_r16;
        variable v : real;
    begin
        for i in 0 to 255 loop
            v := 1.02 + 3.4 * real(2 * i - 256) / 876.0;
            if v < 0.10 then v := 0.10; end if;
            if v > 1.45 then v := 1.45; end if;
            r(i) := std_logic_vector(to_signed(integer(round(32.0 * log2(v))), 16));
        end loop;
        return r;
    end function;

    -- the end curve by light (place = light / 8, 438 = 1): 703 (1 - exp(-1.5 y)), and its step to the next place. (703 = 11 / 16 of 1023: the
    -- output's scale to white 767 is in the table, not in an adder at the end.)
    function f_t1 return t_r16 is
        variable r : t_r16;
        variable a, b : real;
    begin
        for i in 0 to 255 loop
            a := 703.3125 * (1.0 - exp(-1.5 * real(i) * 8.0 / 438.0));
            b := 703.3125 * (1.0 - exp(-1.5 * real(i + 1) * 8.0 / 438.0));
            r(i) := std_logic_vector(to_unsigned(integer(a), 10)) & std_logic_vector(to_unsigned(integer(b - a), 6));
        end loop;
        return r;
    end function;

    -- what colour is multiplied by: (.8 slope + .2 chord) of that curve x 865 / 224 (224 = 1 before the curve, 865 after) x 8
    function f_t2 return t_r16 is
        variable r : t_r16;
        variable y, e : real;
    begin
        for i in 0 to 255 loop
            y := (real(i) + 0.5) * 8.0 / 438.0;
            e := exp(-1.5 * y);
            r(i) := std_logic_vector(to_unsigned(integer(round((1.2 * e + 0.2 * (1.0 - e) / y) * 3.862 * 8.0)), 16));
        end loop;
        return r;
    end function;

    -- K5's two ramps by the pane's light (7 bits, 109.5 = 1), levelled a little: light 6 bits (54.75 = 1), Cb and Cr 5 bits (28 = 1)
    function f_pal return t_r16 is
        type t_k is array (0 to 3, 0 to 2) of real;
        constant ka : t_k := ((0.03, 0.04, 0.30), (0.06, 0.25, 0.85), (0.75, 0.10, 0.20), (1.0, 0.90, 0.55));
        constant kb : t_k := ((0.02, 0.12, 0.10), (0.05, 0.50, 0.35), (0.85, 0.65, 0.12), (1.0, 0.97, 0.75));
        variable r : t_r16;
        variable t, f, y : real;
        variable c : t_k;
        variable q : integer;
        variable rgb : real_vector(0 to 2);
        variable iy, iu, iv : integer;
    begin
        for m in 0 to 1 loop
            if m = 0 then c := ka; else c := kb; end if;
            for i in 0 to 127 loop
                t := (real(i) / 109.5 - 0.08) * 1.45;
                if t < 0.0 then t := 0.0; end if;
                if t > 0.999 then t := 0.999; end if;
                t := t * 3.0;
                q := integer(floor(t));
                f := t - real(q);
                for k in 0 to 2 loop
                    rgb(k) := c(q, k) + (c(q + 1, k) - c(q, k)) * f;
                end loop;
                y  := 0.299 * rgb(0) + 0.587 * rgb(1) + 0.114 * rgb(2);
                iy := integer(round(y * 54.75));
                iu := integer(round((rgb(2) - y) * 0.564 * 28.0));
                iv := integer(round((rgb(0) - y) * 0.713 * 28.0));
                if iu > 15 then iu := 15; end if;
                if iu < -16 then iu := -16; end if;
                if iv > 15 then iv := 15; end if;
                if iv < -16 then iv := -16; end if;
                r(m * 128 + i) := std_logic_vector(to_unsigned(iy, 6)) & std_logic_vector(to_signed(iu, 5)) & std_logic_vector(to_signed(iv, 5));
            end loop;
        end loop;
        return r;
    end function;

    -- the lead: how clearly the nearest point won (0 .. 15) -> 32 log2 of how much light is left (smooth step; 0 = none);
    -- the glass's edge (0 .. 8 eighths) and the window's light on the floor (0 .. 13 thirteenths) as logarithms
    type t_l16 is array (0 to 15) of signed(8 downto 0);
    function f_lt(k : natural) return t_l16 is
        variable r : t_l16;
        variable t : real;
    begin
        for i in 0 to 15 loop
            case k is
                when 0      => t := real(i) / 15.0; t := t * t * (3.0 - 2.0 * t);
                when 1      => t := real(i) / 8.0;
                when others => t := real(i) / 13.0;
            end case;
            if t > 1.0 then
                t := 1.0;
            end if;
            if i = 0 then
                r(i) := to_signed(-255, 9);
            else
                r(i) := to_signed(integer(round(32.0 * log2(t))), 9);
            end if;
        end loop;
        return r;
    end function;
    constant C_LL : t_l16 := f_lt(0);
    constant C_AL : t_l16 := f_lt(1);
    constant C_ML : t_l16 := f_lt(2);
    function f_ll(l : unsigned(3 downto 0)) return signed is
    begin
        return C_LL(to_integer(l));
    end function;
    function f_al(a : unsigned(3 downto 0)) return signed is
    begin
        return C_AL(to_integer(a));
    end function;
    function f_ml(a : unsigned(3 downto 0)) return signed is
    begin
        return C_ML(to_integer(a));
    end function;

    -- a stone block's own shade (-4 .. 3) by its place, a beam's streak (0 dim, 1 or 2 plain, 3 bright) by its pair of cells
    type t_b64 is array (0 to 63) of signed(2 downto 0);
    type t_r64 is array (0 to 63) of unsigned(1 downto 0);
    function f_bt return t_b64 is
        constant c : std_logic_vector(0 to 191) := x"A3C5E1947B2D6F08D15C3A9E64B7F02831E9C4A75D2B8F60";
        variable r : t_b64;
    begin
        for i in 0 to 63 loop
            r(i) := signed(c(3 * i to 3 * i + 2));
        end loop;
        return r;
    end function;
    function f_rt return t_r64 is
        constant c : std_logic_vector(0 to 127) := x"6D2B94E7A1C35F0896B4D27E1A5C3F80";
        variable r : t_r64;
    begin
        for i in 0 to 63 loop
            r(i) := unsigned(c(2 * i to 2 * i + 1));
        end loop;
        return r;
    end function;
    constant C_BT : t_b64 := f_bt;
    constant C_RT : t_r64 := f_rt;
    function f_bsh(a : unsigned(5 downto 0)) return signed is
    begin
        return C_BT(to_integer(a));
    end function;
    function f_ray(a : unsigned(5 downto 0)) return unsigned is
    begin
        return C_RT(to_integer(a));
    end function;

    -- what follows from the distance to the glass's edge (-64 .. 191 half units, as 8 bits; beyond those nothing changes): bits 3 .. 0 the lit rim
    -- (0 .. 9), 7 .. 4 the windows' light on the floor (0 .. 13), 14 .. 8 on stone the pillar's shade (38 .. 70, 128 = 1: darker over the last 64 units towards the glass), inside the glass
    -- the soft edge (0 .. 8) in its place
    function f_geo return t_r16 is
        variable r : t_r16;
        variable d, n, t, rv, m, al, cq : integer;
    begin
        for i in 0 to 255 loop
            d := i;
            if i >= 192 then
                d := i - 256;
            end if;
            n := -d;
            if n <= 0 then al := 0; elsif n >= 4 then al := 8; else al := 2 * n; end if;
            t := n + 52;
            if t <= 0 then m := 0; elsif t >= 104 then m := 13; else m := t / 8; end if;
            t := abs(d - 18);
            rv := 0;
            if t < 6 then rv := 9; elsif t < 24 then rv := (24 - t) / 2; end if;
            if d < 0 then cq := al; elsif d >= 128 then cq := 70; else cq := 38 + d / 4; end if;
            r(i) := '0' & std_logic_vector(to_unsigned(cq, 7)) & std_logic_vector(to_unsigned(m, 4)) & std_logic_vector(to_unsigned(rv, 4));
        end loop;
        return r;
    end function;

    -- one wave of the cloud by its phase (1 / 256 of a turn): two parabolas, -31 .. 31
    function f_wav return t_r16 is
        variable r : t_r16;
        variable s, w : integer;
    begin
        for i in 0 to 255 loop
            s := i mod 64;
            if (i / 64) mod 2 = 1 then
                s := 63 - s;
            end if;
            w := (124 - (s * s) / 32) / 4;
            if (i / 128) mod 2 = (i / 64) mod 2 then
                w := -w;
            end if;
            r(i) := std_logic_vector(to_signed(w, 16));
        end loop;
        return r;
    end function;

    -- a block's light before its own shade and its grain, by the field's number f_mb: f_mb - 1; on a joint less 3 / 8 of f_mb
    type t_k16 is array (0 to 15) of signed(5 downto 0);
    function f_mk(j : natural) return t_k16 is
        variable r : t_k16;
        variable v : integer;
    begin
        for i in 0 to 15 loop
            v := i - 1;
            if j = 1 then
                v := v - i / 4 - i / 8;
            end if;
            r(i) := to_signed(v, 6);
        end loop;
        return r;
    end function;
    constant C_MK0 : t_k16 := f_mk(0);
    constant C_MK1 : t_k16 := f_mk(1);

    signal r_cl : t_c16 := (others => x"6000");                            -- the cells: light 6 bits, Cb 5, Cr 5
    signal r_lv : t_r16 := (others => (others => '0'));                    -- the live picture: light, avid, syncs
    signal r_lc : t_r16 := (others => (others => '0'));                    -- its colour
    signal r_ca : t_r16 := (others => (others => '0'));                    -- a cell row's running sums
    signal r_sa : t_r16 := (others => (others => '0'));                    -- the wide light: one row, a number a column of cells
    signal r_sy, r_su, r_sv : t_r16 := (others => (others => '0'));        -- the shafts: one row of 128 beams, light, Cb, Cr
    signal r_pt  : t_r16 := f_pts;
    signal r_exp : t_r16 := f_exp;
    signal r_en  : t_r16 := f_enam;
    signal r_t1  : t_r16 := f_t1;
    signal r_t2  : t_r16 := f_t2;
    signal r_pal : t_r16 := f_pal;
    signal r_geo : t_r16 := f_geo;
    signal r_wv  : t_r16 := f_wav;

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction; 1024 words: the program in the lower half, every
    -- number an instruction names in the upper half; assembled by .nave_work/cpun.py into the table below, these "--|" lines are its source):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536 (m signed);  mulq m: a = a x m / 32768 (both >= 0);  shr n;  jmp, jn (a < 0), jp (a >= 0);
    --   <name an input, >name an output;  m[x]: the index register's five bits are or-ed into the address
    -- It runs the field's numbers at the field's start, then one turn of "lw" for every line: the numbers of the line that comes next.
    --
    --| .in  k 0                 ; K1 .. K6, -, P12, 32 a count
    --| .in  ld 8                ; sign: a line has begun (its numbers are taken; work out the next line's)
    --| .in  sw 9                ; bit 0: S7, bit 1: S9
    --| .in  cls 10              ; 0 1080, 1 720p, 2 576, 3 480; sign: S9
    --| .in  ft 11               ; sixtieths of a second in a field: 1 or 2
    --| .in  hl 12               ; units a line x 4096
    --| .in  vst 13              ; units a pixel x 4096
    --| .out x 8 4
    --| .out fc 8 3
    --| .out sh 8 2              ; a byte into the chain of small numbers
    --| .out gs 8 1              ; panes: squares a pixel / 65536
    --| .out w 8 0               ; a window's width
    --| .out oa 7 3              ; a line's numbers: half the glass's width
    --| .out ob 7 2              ; how far below the sill; on the floor where the windows' pattern starts
    --| .out oc 7 1              ; floor: the row of cells it shows
    --| .out oo 7 0              ; floor: how far those cells are moved across
    --| .out od 6 4              ; panes: place in the row of squares
    --| .out oe 6 3              ; panes: the lower squares' row of cells
    --| .out os 6 2              ; shafts: how far the beams have leaned
    --| .out og 6 1              ; the dust's three waves
    --| .out oh 6 0
    --| .out oi 5 4
    --| .out of 5 3              ; flags (1 floor, 2 bar / far floor, 32 new row of panes); the last one of a line
    --|
    --| start:  ld   fc                  ; time in sixtieths of a second
    --|         add  <ft
    --|         st   fc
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
    --|         ld   xv
    --|         sub  one
    --|         jp   hold
    --| ; the raster: a line in eighths of a unit (hl), in 1/16 units (hl2)
    --|         ld   <cls
    --|         jp   t1
    --|         sub  kmin
    --| t1:     st   vc
    --|         ld   fc                  ; where the Osc's waves start across: time x 3 (half units), SD 240 units on
    --|         add  fc
    --|         add  fc
    --|         st   t
    --|         ld   vc
    --|         sub  two
    --|         jn   o1
    --|         ld   t
    --|         add  c480
    --|         st   t
    --| o1:     ld   t
    --|         st   >fc
    --|         ld   <hl
    --|         st   hls
    --|         shr  9
    --|         st   hl
    --|         add  hl
    --|         st   hl2
    --| ; K1: 2 .. 6 windows; w = a window's width in units x 32, ns = 16416 x 256 / that width
    --|         ld   h
    --|         mulq c5
    --|         st   ni
    --|         ld   vc
    --|         sub  two
    --|         jn   t2
    --|         ld   ni
    --|         add  c8
    --|         st   ni
    --| t2:     ld   ni
    --|         st   >x
    --|         ld   wt[x]
    --|         st   w
    --|         add  w
    --|         st   >w
    --|         ld   nst[x]
    --|         st   ns
    --| ; the arch: hw = half the glass's width (half units x 32), yt = where it starts to narrow (y x 16), 32 knots above it, kl apart
    --|         ld   w
    --|         mulq c08
    --|         st   hw
    --|         mulq c03375
    --|         add  c2080
    --|         st   yt
    --|         add  yt
    --|         st   yt2
    --|         ld   hw
    --|         mulq c042
    --|         st   t
    --|         ld   yt
    --|         sub  t
    --|         add  hl2
    --|         st   tk
    --|         ld   hw
    --|         mulq ckl
    --|         st   kl
    --|         ld   hw
    --|         mulq c0068
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --|         st   hat                 ; the half width at the tip (a little below nothing)
    --|         ld   tk                  ; above the tip the arch goes on with the tip's slope (1.67: 6.69 x tk) so that rim and shade end in a point;
    --|         mulq c069                ; the first knot then sets the half width to hat exactly
    --|         st   t
    --|         ld   tk
    --|         add  tk
    --|         add  tk
    --|         add  tk
    --|         add  tk
    --|         add  tk
    --|         add  t
    --|         st   t
    --|         ld   hat
    --|         sub  t
    --|         st   ha
    --|         ld   hls
    --|         mul  sl+31
    --|         st   dh
    --|         ld   c32
    --|         st   seg
    --| ; K2: a pane's size pz = 17 + 67 K2^2 units (x 256), at least 5 lines; ip = 2^19 / pz by Newton
    --|         ld   e+1
    --|         mulq e+1
    --|         mulq c67
    --|         add  c17
    --|         st   pz
    --|         ld   hls
    --|         mulq c5l
    --|         sub  pz
    --|         jn   p0
    --|         add  pz
    --|         st   pz
    --| p0:     ld   cx0
    --|         st   ip
    --|         ld   c4
    --|         st   cnt
    --| nw:     ld   pz
    --|         mulq ip
    --|         st   t
    --|         ld   c8192
    --|         sub  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         ld   ip
    --|         mulq t
    --|         st   ip
    --|         add  ip
    --|         st   ip
    --|         ld   cnt
    --|         sub  one
    --|         st   cnt
    --|         jp   nw
    --|         ld   ip
    --|         mulq <vst
    --|         st   >gs
    --|         st   t                   ; the lead: e1 = max(11.5, 290 units a pixel / pz) (x 256); lr = 120 / (e1 - 2.5)
    --|         mulq c0133
    --|         add  t
    --|         sub  c2944
    --|         jp   l1
    --|         ld   zero
    --| l1:     add  c2304
    --|         st   u
    --|         ld   zero
    --|         st   lr
    --|         ld   c30720
    --| l2:     sub  u
    --|         jn   l3
    --|         st   t
    --|         ld   lr
    --|         add  one
    --|         st   lr
    --|         ld   t
    --|         jmp  l2
    --| l3:     ld   hls
    --|         mulq ip
    --|         shr  1
    --|         st   pdy                 ; rows of squares a line (32768 = 1)
    --|         ld   pz
    --|         shr  4
    --|         st   pzr                 ; rows of cells a row of squares (512 = 1)
    --|         shr  1
    --|         st   cr
    --|         ld   c16384
    --|         sub  pdy
    --|         st   pgy
    --| ; K4: the sun's angle, up to .75 rad either way (sg < 0: from the other side); tn = its tangent (32768 = 1), tna without its sign
    --|         ld   e+3
    --|         sub  c16384
    --|         st   sg
    --|         jp   n1
    --|         ld   c16384
    --|         sub  e+3
    --| n1:     st   av
    --|         shr  1
    --|         add  av
    --|         st   xa
    --|         mulq xa
    --|         st   x2
    --|         mulq c007
    --|         add  c01333
    --|         mulq x2
    --|         add  c03333
    --|         mulq x2
    --|         mulq xa
    --|         add  xa
    --|         st   tna
    --|         st   tn
    --|         ld   hls
    --|         mulq tna
    --|         shr  7
    --|         st   ts                  ; what the beams lean in a line, 1/32 units
    --|         ld   hls                 ; floor: the pattern's move across a line (1/32 half units), the cells' row down a line (y x 32)
    --|         mulq av
    --|         mulq c819
    --|         st   du
    --|         shr  1
    --|         st   dco
    --|         ld   sg
    --|         jp   n3
    --|         ld   zero
    --|         sub  tna
    --|         st   tn
    --|         ld   zero
    --|         sub  ts
    --|         st   ts
    --|         ld   zero
    --|         sub  du
    --|         st   du
    --|         ld   zero
    --|         sub  dco
    --|         st   dco
    --| n3:     ld   hls
    --|         mulq c819
    --|         st   dq
    --|         ld   hls                 ; floor: the arch's second difference
    --|         mulq hls
    --|         mulq ns
    --|         mulq c0894
    --|         st   d2s
    --|         shr  1
    --|         st   d1s
    --|         ld   zero
    --|         st   ua
    --|         st   co
    --|         ld   c28160
    --|         st   qy
    --|         ld   hw
    --|         st   hq
    --| ; the dust's waves: what their phases change by in a line (256 x 256 a period), and with time
    --|         ld   ts
    --|         add  ts
    --|         st   t
    --|         add  t
    --|         st   u
    --|         ld   hls
    --|         mulq c91
    --|         sub  u
    --|         st   db1
    --|         ld   hls
    --|         mulq c303
    --|         add  u
    --|         add  t
    --|         st   db2
    --|         ld   hls
    --|         mulq c264
    --|         st   t
    --|         ld   zero
    --|         sub  u
    --|         sub  u
    --|         sub  ts
    --|         sub  t
    --|         st   db3
    --|         ld   <ft
    --|         st   cnt
    --| tm:     ld   tb1
    --|         add  c22
    --|         st   tb1
    --|         ld   tb2
    --|         sub  c14
    --|         st   tb2
    --|         ld   tb3
    --|         add  c19
    --|         st   tb3
    --|         ld   cnt
    --|         sub  one
    --|         st   cnt
    --|         sub  one
    --|         jp   tm
    --|         ld   tb1
    --|         sub  db1
    --|         st   b1
    --|         ld   tb2
    --|         add  c19661
    --|         sub  db2
    --|         st   b2
    --|         ld   tb3
    --|         add  c39322
    --|         sub  db3
    --|         st   b3
    --| ; P12 and S7: bq = what the room keeps of its own light (1 - .2 P, Shafts Only .4); then four gains (4096 = 1): glass, stone, floor, shafts
    --|         ld   e+7
    --|         mulq c02
    --|         st   t
    --|         ld   c7fff
    --|         sub  t
    --|         st   bq
    --|         ld   e+7
    --|         mulq e+7
    --|         mulq c10650
    --|         add  c1024
    --|         mulq e+2
    --|         st   lin+3
    --|         ld   <sw
    --|         sub  two
    --|         jp   s1
    --|         add  two
    --| s1:     sub  one
    --|         jn   s2
    --|         ld   c04
    --|         st   bq
    --|         ld   c6554
    --|         st   lin+3
    --| s2:     ld   e+7
    --|         mulq c4915
    --|         add  c2253
    --|         mulq bq
    --|         st   lin
    --|         ld   e+7
    --|         mulq c905
    --|         add  c139
    --|         mulq bq
    --|         st   lin+1
    --|         ld   e+7
    --|         mulq c4792
    --|         add  c737
    --|         mulq bq
    --|         st   lin+2
    --| ; their logarithms, 32 an octave: double until 1 .. 2 (16384 = 1), then x (1.344 - .344 x) for log2(1 + x)
    --| ; the shafts: on how many lines of 256 a beam takes the glass on = gain / 2.85 x eighths of a unit a line x 8, x 1.15 (a cell's light is
    --| ; 54.75 = 1, the beams were planned with 63 = 1). A line of more than 4 units (480i) still fades only once, so it takes on as one of 4 units.
    --|         ld   hls
    --|         st   hlc
    --|         sub  c16384
    --|         jn   gq0
    --|         ld   c16384
    --|         st   hlc
    --| gq0:    ld   lin+3
    --|         mul  hlc
    --|         mulq c3350
    --|         st   gq
    --|         sub  c255
    --|         jn   gq1
    --|         ld   c255
    --|         st   gq
    --| gq1:    ld   c3
    --| lg0:    st   xv
    --|         st   >x
    --|         ld   zero
    --|         st   u
    --|         ld   lin[x]
    --|         sub  c16
    --|         jp   lg1
    --|         ld   cm255
    --|         jmp  lg5
    --| lg1:    add  c16
    --| lg2:    st   t
    --|         sub  c16384
    --|         jp   lg3
    --|         ld   u
    --|         sub  c32
    --|         st   u
    --|         ld   t
    --|         add  t
    --|         jmp  lg2
    --| lg3:    st   t
    --|         add  t
    --|         st   v
    --|         mulq c0344
    --|         st   t
    --|         ld   c1344
    --|         sub  t
    --|         st   t
    --|         ld   v
    --|         mulq t
    --|         shr  9
    --|         add  u
    --|         add  c64
    --| lg5:    st   lg[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   lg0
    --| ; the chain of small numbers, the narrow ones first: K5, lead, jewels, pane size in cells, stone, the floor's two greys, rim, K6, then the
    --| ; gains of glass and floor as logarithms (204 = 1) and the shafts' share of the lines
    --|         ld   h+4
    --|         mulq c4
    --|         st   k5
    --|         st   >sh
    --|         ld   lr
    --|         st   >sh
    --|         ld   c7fff
    --|         sub  e+5
    --|         mulq c11
    --|         st   >sh
    --|         ld   pz
    --|         shr  10
    --|         st   >sh
    --|         ld   bq
    --|         shr  11
    --|         st   >sh
    --|         ld   bq
    --|         mulq c21
    --|         st   >sh
    --|         ld   bq
    --|         mulq c34
    --|         st   >sh
    --|         ld   e+7
    --|         shr  1
    --|         add  c8192
    --|         mulq bq
    --|         mulq c74
    --|         st   >sh
    --|         ld   c7fff
    --|         sub  h+5
    --|         add  c256
    --|         shr  9
    --|         st   >sh
    --|         ld   k5                  ; (Clear: the live picture x 1.2)
    --|         sub  c3
    --|         jn   g0
    --|         ld   lg
    --|         add  c8
    --|         st   lg
    --| g0:     ld   lg
    --|         add  c204
    --|         jp   g1
    --|         ld   zero
    --| g1:     st   >sh
    --|         ld   lg+2
    --|         add  c204
    --|         jp   g3
    --|         ld   zero
    --| g3:     st   >sh
    --|         ld   gq
    --|         st   >sh
    --| ; one line before the first
    --|         ld   zero
    --|         sub  hl2
    --|         st   yc
    --|         st   yb
    --|         jmp  st0
    --|
    --| ; ---- a line: wait until the one before has begun, then step everything to the next
    --| lw:     ld   <ld
    --|         jp   lw
    --| st0:    ld   yc
    --|         add  hl2
    --|         st   yc
    --|         ld   ha                  ; the arch, a straight piece from knot to knot
    --|         add  dh
    --|         st   ha
    --|         ld   tk
    --|         sub  hl2
    --|         st   tk
    --|         jp   a9
    --|         add  kl
    --|         st   tk
    --|         ld   seg
    --|         sub  one
    --|         st   seg
    --|         jp   a5
    --|         ld   zero
    --|         st   dh
    --|         ld   hw
    --|         st   ha
    --|         jmp  a9
    --| a5:     st   >x
    --|         sub  c31
    --|         jn   a6
    --|         ld   hat                 ; (the first knot: the tip)
    --|         st   ha
    --| a6:     ld   hls
    --|         mul  sl[x]
    --|         st   dh
    --| a9:     ld   yb                  ; the cross bars, 210 units apart
    --|         add  hl2
    --|         st   yb
    --|         sub  c3360
    --|         jn   b1x
    --|         st   yb
    --| b1x:    ld   zero
    --|         st   nr
    --|         ld   pgy                 ; rows of panes
    --|         add  pdy
    --|         st   pgy
    --|         add  kmin
    --|         jn   p1
    --|         st   pgy
    --|         ld   cr
    --|         add  pzr
    --|         st   cr
    --|         ld   c32
    --|         st   nr
    --| p1:     ld   b1
    --|         add  db1
    --|         st   b1
    --|         st   >og
    --|         ld   b2
    --|         add  db2
    --|         st   b2
    --|         st   >oh
    --|         ld   b3
    --|         add  db3
    --|         st   b3
    --|         st   >oi
    --|         ld   yc                  ; the beams: 32 tan y, less half a cell
    --|         add  yc
    --|         mul  tn
    --|         st   t
    --|         add  t
    --|         sub  c256
    --|         st   >os
    --|         ld   pgy
    --|         st   >od
    --|         ld   cr
    --|         st   >oe
    --|         ld   yc
    --|         sub  c14400
    --|         jn   wn
    --|         ld   <cls
    --|         jn   wn
    --|         ld   ua                  ; the windows on it: moved across with the sun, their rows 3.2 times as fast upwards
    --|         add  du
    --|         jp   u1
    --|         add  w
    --|         jmp  u2
    --| u1:     sub  w
    --|         jp   u2
    --|         add  w
    --| u2:     st   ua
    --|         add  ua
    --|         st   >ob
    --|         ld   co
    --|         add  dco
    --|         st   co
    --|         st   >oo
    --|         ld   qy
    --|         sub  dq
    --|         st   qy
    --|         st   >oc
    --|         sub  yt2
    --|         jp   q1
    --|         ld   d1s
    --|         shr  6
    --|         st   t
    --|         ld   hq
    --|         sub  t
    --|         st   hq
    --|         ld   d1s
    --|         add  d2s
    --|         st   d1s
    --| q1:     ld   hq
    --|         st   >oa
    --|         ld   yc
    --|         sub  c14528
    --|         jn   q2
    --|         ld   c3
    --|         st   >of
    --|         jmp  lw
    --| q2:     ld   one                 ; (the first 8 units of the floor: the darker grey, a line at the wall's foot)
    --|         st   >of
    --|         jmp  lw
    --| ; the wall with its windows
    --| wn:     ld   ha
    --|         st   >oa
    --|         ld   yc
    --|         sub  c14080
    --|         st   t
    --|         add  c8192
    --|         jp   d1
    --|         ld   cm8192
    --|         st   t
    --| d1:     ld   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   >ob
    --|         ld   yb
    --|         sub  c2248
    --|         jn   nb
    --|         sub  c144
    --|         jp   nb
    --|         ld   nr
    --|         add  two
    --|         st   >of
    --|         jmp  lw
    --| nb:     ld   nr
    --|         st   >of
    --|         jmp  lw
    --|
    --| .data
    --| zero: 0
    --| one: 1
    --| two: 2
    --| c3: 3
    --| c3350: 3350
    --| hlc: 0
    --| c255: 255
    --| c480: 480
    --| gq: 0
    --| c4: 4
    --| c5: 5
    --| c7: 7
    --| c8: 8
    --| c11: 11
    --| c14: 14
    --| c16: 16
    --| c19: 19
    --| c21: 21
    --| c22: 22
    --| c32: 32
    --| c34: 34
    --| c41: 41
    --| c64: 64
    --| c74: 74
    --| c128: 128
    --| c139: 139
    --| c144: 144
    --| c160: 160
    --| c204: 204
    --| c256: 256
    --| c737: 737
    --| c819: 819
    --| c905: 905
    --| c1024: 1024
    --| c2048: 2048
    --| c2080: 2080
    --| c2248: 2248
    --| c2253: 2253
    --| c2304: 2304
    --| c2944: 2944
    --| c3360: 3360
    --| c3659: 3659
    --| c4792: 4792
    --| c4915: 4915
    --| c6554: 6554
    --| c8192: 8192
    --| c10650: 10650
    --| c14080: 14080
    --| c14400: 14400
    --| c14528: 14528
    --| c16384: 16384
    --| c19661: 19661
    --| c28160: 28160
    --| c30720: 30720
    --| c39322: 39322
    --| c7fff: 32767
    --| kmin: -32768
    --| cm255: -255
    --| cm8192: -8192
    --| c08: 26214
    --| c03375: 11059
    --| c042: 13763
    --| ckl: 430
    --| c0068: 223
    --| c67: 17152
    --| c17: 4352
    --| c5l: 10240
    --| cx0: 11651
    --| c0133: 4358
    --| c007: 2294
    --| c01333: 4369
    --| c03333: 10923
    --| c0894: 29306
    --| c91: 582
    --| c303: 1939
    --| c264: 1690
    --| c02: 6554
    --| c04: 13107
    --| c0344: 5636
    --| c1344: 22020
    --| fc: 2400
    --| xv: 0
    --| t: 0
    --| u: 0
    --| v: 0
    --| vc: 0
    --| hl: 8
    --| hl2: 16
    --| hls: 4096
    --| ni: 0
    --| w: 30720
    --| ns: 4378
    --| hw: 0
    --| yt: 0
    --| yt2: 0
    --| tk: 0
    --| kl: 0
    --| dh: 0
    --| ha: 0
    --| hat: 0
    --| c069: 22610
    --| c31: 31
    --| seg: 0
    --| pz: 0
    --| ip: 0
    --| cnt: 0
    --| lr: 0
    --| pdy: 0
    --| pzr: 0
    --| cr: 0
    --| pgy: 0
    --| sg: 0
    --| av: 0
    --| xa: 0
    --| x2: 0
    --| tna: 0
    --| tn: 0
    --| ts: 0
    --| du: 0
    --| dco: 0
    --| dq: 0
    --| d2s: 0
    --| d1s: 0
    --| ua: 0
    --| co: 0
    --| qy: 0
    --| hq: 0
    --| db1: 0
    --| db2: 0
    --| db3: 0
    --| tb1: 52429
    --| tb2: 31457
    --| tb3: 44564
    --| b1: 0
    --| b2: 0
    --| b3: 0
    --| bq: 0
    --| k5: 0
    --| yc: 0
    --| yb: 0
    --| nr: 0
    --| fw: 0
    --| s: 0
    --| po: 0
    --| .align 4
    --| lin: 0, 0, 0, 0
    --| lg: 0, 0, 0, 0
    --| .align 8
    --| h: 9824, 13088, 19648, 8512, 1632, 32736, 0, 30112
    --| e: 9824, 13088, 19648, 8512, 1632, 32736, 0, 30112
    --| .align 16
    --| wt: 30720, 20480, 15360, 12288, 10240, 0, 0, 0, 23040, 15360, 11520, 9216, 7680, 0, 0, 0
    --| nst: 4378, 6566, 8755, 10944, 13133, 0, 0, 0, 5837, 8755, 11674, 14592, 17510, 0, 0, 0
    --| .align 32
    --| ; the arch's slope between its knots, from the foot up (x 1024)
    --| sl: 15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"008D",  -- 000 start  ld   fc                  ; time in sixtieths of a second
        x"120B",  -- 001        add  <ft
        x"808D",  -- 002        st   fc
        x"0048",  -- 003        ld   c7
        x"808E",  -- 004 hold   st   xv
        x"8310",  -- 005        st   >x
        x"0E00",  -- 006        ld   <k[x]
        x"3CD8",  -- 007        sub  h[x]
        x"3055",  -- 008        sub  c128
        x"E00C",  -- 009        jp   ho1
        x"105A",  -- 010        add  c256
        x"E00E",  -- 011        jp   ho2
        x"0E00",  -- 012 ho1    ld   <k[x]
        x"8CD8",  -- 013        st   h[x]
        x"0CD8",  -- 014 ho2    ld   h[x]
        x"3CE0",  -- 015        sub  e[x]
        x"5006",  -- 016        shr  3
        x"1CE0",  -- 017        add  e[x]
        x"8CE0",  -- 018        st   e[x]
        x"008E",  -- 019        ld   xv
        x"303E",  -- 020        sub  one
        x"E004",  -- 021        jp   hold
        x"020A",  -- 022        ld   <cls
        x"E019",  -- 023        jp   t1
        x"3075",  -- 024        sub  kmin
        x"8092",  -- 025 t1     st   vc
        x"008D",  -- 026        ld   fc                  ; where the Osc's waves start across: time x 3 (half units), SD 240 units on
        x"108D",  -- 027        add  fc
        x"108D",  -- 028        add  fc
        x"808F",  -- 029        st   t
        x"0092",  -- 030        ld   vc
        x"303F",  -- 031        sub  two
        x"D024",  -- 032        jn   o1
        x"008F",  -- 033        ld   t
        x"1044",  -- 034        add  c480
        x"808F",  -- 035        st   t
        x"008F",  -- 036 o1     ld   t
        x"8308",  -- 037        st   >fc
        x"020C",  -- 038        ld   <hl
        x"8095",  -- 039        st   hls
        x"5012",  -- 040        shr  9
        x"8093",  -- 041        st   hl
        x"1093",  -- 042        add  hl
        x"8094",  -- 043        st   hl2
        x"00D8",  -- 044        ld   h
        x"6047",  -- 045        mulq c5
        x"8096",  -- 046        st   ni
        x"0092",  -- 047        ld   vc
        x"303F",  -- 048        sub  two
        x"D035",  -- 049        jn   t2
        x"0096",  -- 050        ld   ni
        x"1049",  -- 051        add  c8
        x"8096",  -- 052        st   ni
        x"0096",  -- 053 t2     ld   ni
        x"8310",  -- 054        st   >x
        x"0CF0",  -- 055        ld   wt[x]
        x"8097",  -- 056        st   w
        x"1097",  -- 057        add  w
        x"8301",  -- 058        st   >w
        x"0D00",  -- 059        ld   nst[x]
        x"8098",  -- 060        st   ns
        x"0097",  -- 061        ld   w
        x"6078",  -- 062        mulq c08
        x"8099",  -- 063        st   hw
        x"6079",  -- 064        mulq c03375
        x"1060",  -- 065        add  c2080
        x"809A",  -- 066        st   yt
        x"109A",  -- 067        add  yt
        x"809B",  -- 068        st   yt2
        x"0099",  -- 069        ld   hw
        x"607A",  -- 070        mulq c042
        x"808F",  -- 071        st   t
        x"009A",  -- 072        ld   yt
        x"308F",  -- 073        sub  t
        x"1094",  -- 074        add  hl2
        x"809C",  -- 075        st   tk
        x"0099",  -- 076        ld   hw
        x"607B",  -- 077        mulq ckl
        x"809D",  -- 078        st   kl
        x"0099",  -- 079        ld   hw
        x"607C",  -- 080        mulq c0068
        x"808F",  -- 081        st   t
        x"003D",  -- 082        ld   zero
        x"308F",  -- 083        sub  t
        x"80A0",  -- 084        st   hat                 ; the half width at the tip (a little below nothing)
        x"009C",  -- 085        ld   tk                  ; above the tip the arch goes on with the tip's slope (1.67: 6.69 x tk) so that rim and shade end in a point;
        x"60A1",  -- 086        mulq c069                ; the first knot then sets the half width to hat exactly
        x"808F",  -- 087        st   t
        x"009C",  -- 088        ld   tk
        x"109C",  -- 089        add  tk
        x"109C",  -- 090        add  tk
        x"109C",  -- 091        add  tk
        x"109C",  -- 092        add  tk
        x"109C",  -- 093        add  tk
        x"108F",  -- 094        add  t
        x"808F",  -- 095        st   t
        x"00A0",  -- 096        ld   hat
        x"308F",  -- 097        sub  t
        x"809F",  -- 098        st   ha
        x"0095",  -- 099        ld   hls
        x"413F",  -- 100        mul  sl+31
        x"809E",  -- 101        st   dh
        x"0050",  -- 102        ld   c32
        x"80A3",  -- 103        st   seg
        x"00E1",  -- 104        ld   e+1
        x"60E1",  -- 105        mulq e+1
        x"607D",  -- 106        mulq c67
        x"107E",  -- 107        add  c17
        x"80A4",  -- 108        st   pz
        x"0095",  -- 109        ld   hls
        x"607F",  -- 110        mulq c5l
        x"30A4",  -- 111        sub  pz
        x"D073",  -- 112        jn   p0
        x"10A4",  -- 113        add  pz
        x"80A4",  -- 114        st   pz
        x"0080",  -- 115 p0     ld   cx0
        x"80A5",  -- 116        st   ip
        x"0046",  -- 117        ld   c4
        x"80A6",  -- 118        st   cnt
        x"00A4",  -- 119 nw     ld   pz
        x"60A5",  -- 120        mulq ip
        x"808F",  -- 121        st   t
        x"006A",  -- 122        ld   c8192
        x"308F",  -- 123        sub  t
        x"808F",  -- 124        st   t
        x"108F",  -- 125        add  t
        x"808F",  -- 126        st   t
        x"108F",  -- 127        add  t
        x"808F",  -- 128        st   t
        x"00A5",  -- 129        ld   ip
        x"608F",  -- 130        mulq t
        x"80A5",  -- 131        st   ip
        x"10A5",  -- 132        add  ip
        x"80A5",  -- 133        st   ip
        x"00A6",  -- 134        ld   cnt
        x"303E",  -- 135        sub  one
        x"80A6",  -- 136        st   cnt
        x"E077",  -- 137        jp   nw
        x"00A5",  -- 138        ld   ip
        x"620D",  -- 139        mulq <vst
        x"8302",  -- 140        st   >gs
        x"808F",  -- 141        st   t                   ; the lead: e1 = max(11.5, 290 units a pixel / pz) (x 256); lr = 120 / (e1 - 2.5)
        x"6081",  -- 142        mulq c0133
        x"108F",  -- 143        add  t
        x"3064",  -- 144        sub  c2944
        x"E093",  -- 145        jp   l1
        x"003D",  -- 146        ld   zero
        x"1063",  -- 147 l1     add  c2304
        x"8090",  -- 148        st   u
        x"003D",  -- 149        ld   zero
        x"80A7",  -- 150        st   lr
        x"0072",  -- 151        ld   c30720
        x"3090",  -- 152 l2     sub  u
        x"D0A0",  -- 153        jn   l3
        x"808F",  -- 154        st   t
        x"00A7",  -- 155        ld   lr
        x"103E",  -- 156        add  one
        x"80A7",  -- 157        st   lr
        x"008F",  -- 158        ld   t
        x"C098",  -- 159        jmp  l2
        x"0095",  -- 160 l3     ld   hls
        x"60A5",  -- 161        mulq ip
        x"5002",  -- 162        shr  1
        x"80A8",  -- 163        st   pdy                 ; rows of squares a line (32768 = 1)
        x"00A4",  -- 164        ld   pz
        x"5008",  -- 165        shr  4
        x"80A9",  -- 166        st   pzr                 ; rows of cells a row of squares (512 = 1)
        x"5002",  -- 167        shr  1
        x"80AA",  -- 168        st   cr
        x"006F",  -- 169        ld   c16384
        x"30A8",  -- 170        sub  pdy
        x"80AB",  -- 171        st   pgy
        x"00E3",  -- 172        ld   e+3
        x"306F",  -- 173        sub  c16384
        x"80AC",  -- 174        st   sg
        x"E0B2",  -- 175        jp   n1
        x"006F",  -- 176        ld   c16384
        x"30E3",  -- 177        sub  e+3
        x"80AD",  -- 178 n1     st   av
        x"5002",  -- 179        shr  1
        x"10AD",  -- 180        add  av
        x"80AE",  -- 181        st   xa
        x"60AE",  -- 182        mulq xa
        x"80AF",  -- 183        st   x2
        x"6082",  -- 184        mulq c007
        x"1083",  -- 185        add  c01333
        x"60AF",  -- 186        mulq x2
        x"1084",  -- 187        add  c03333
        x"60AF",  -- 188        mulq x2
        x"60AE",  -- 189        mulq xa
        x"10AE",  -- 190        add  xa
        x"80B0",  -- 191        st   tna
        x"80B1",  -- 192        st   tn
        x"0095",  -- 193        ld   hls
        x"60B0",  -- 194        mulq tna
        x"500E",  -- 195        shr  7
        x"80B2",  -- 196        st   ts                  ; what the beams lean in a line, 1/32 units
        x"0095",  -- 197        ld   hls                 ; floor: the pattern's move across a line (1/32 half units), the cells' row down a line (y x 32)
        x"60AD",  -- 198        mulq av
        x"605C",  -- 199        mulq c819
        x"80B3",  -- 200        st   du
        x"5002",  -- 201        shr  1
        x"80B4",  -- 202        st   dco
        x"00AC",  -- 203        ld   sg
        x"E0D9",  -- 204        jp   n3
        x"003D",  -- 205        ld   zero
        x"30B0",  -- 206        sub  tna
        x"80B1",  -- 207        st   tn
        x"003D",  -- 208        ld   zero
        x"30B2",  -- 209        sub  ts
        x"80B2",  -- 210        st   ts
        x"003D",  -- 211        ld   zero
        x"30B3",  -- 212        sub  du
        x"80B3",  -- 213        st   du
        x"003D",  -- 214        ld   zero
        x"30B4",  -- 215        sub  dco
        x"80B4",  -- 216        st   dco
        x"0095",  -- 217 n3     ld   hls
        x"605C",  -- 218        mulq c819
        x"80B5",  -- 219        st   dq
        x"0095",  -- 220        ld   hls                 ; floor: the arch's second difference
        x"6095",  -- 221        mulq hls
        x"6098",  -- 222        mulq ns
        x"6085",  -- 223        mulq c0894
        x"80B6",  -- 224        st   d2s
        x"5002",  -- 225        shr  1
        x"80B7",  -- 226        st   d1s
        x"003D",  -- 227        ld   zero
        x"80B8",  -- 228        st   ua
        x"80B9",  -- 229        st   co
        x"0071",  -- 230        ld   c28160
        x"80BA",  -- 231        st   qy
        x"0099",  -- 232        ld   hw
        x"80BB",  -- 233        st   hq
        x"00B2",  -- 234        ld   ts
        x"10B2",  -- 235        add  ts
        x"808F",  -- 236        st   t
        x"108F",  -- 237        add  t
        x"8090",  -- 238        st   u
        x"0095",  -- 239        ld   hls
        x"6086",  -- 240        mulq c91
        x"3090",  -- 241        sub  u
        x"80BC",  -- 242        st   db1
        x"0095",  -- 243        ld   hls
        x"6087",  -- 244        mulq c303
        x"1090",  -- 245        add  u
        x"108F",  -- 246        add  t
        x"80BD",  -- 247        st   db2
        x"0095",  -- 248        ld   hls
        x"6088",  -- 249        mulq c264
        x"808F",  -- 250        st   t
        x"003D",  -- 251        ld   zero
        x"3090",  -- 252        sub  u
        x"3090",  -- 253        sub  u
        x"30B2",  -- 254        sub  ts
        x"308F",  -- 255        sub  t
        x"80BE",  -- 256        st   db3
        x"020B",  -- 257        ld   <ft
        x"80A6",  -- 258        st   cnt
        x"00BF",  -- 259 tm     ld   tb1
        x"104F",  -- 260        add  c22
        x"80BF",  -- 261        st   tb1
        x"00C0",  -- 262        ld   tb2
        x"304B",  -- 263        sub  c14
        x"80C0",  -- 264        st   tb2
        x"00C1",  -- 265        ld   tb3
        x"104D",  -- 266        add  c19
        x"80C1",  -- 267        st   tb3
        x"00A6",  -- 268        ld   cnt
        x"303E",  -- 269        sub  one
        x"80A6",  -- 270        st   cnt
        x"303E",  -- 271        sub  one
        x"E103",  -- 272        jp   tm
        x"00BF",  -- 273        ld   tb1
        x"30BC",  -- 274        sub  db1
        x"80C2",  -- 275        st   b1
        x"00C0",  -- 276        ld   tb2
        x"1070",  -- 277        add  c19661
        x"30BD",  -- 278        sub  db2
        x"80C3",  -- 279        st   b2
        x"00C1",  -- 280        ld   tb3
        x"1073",  -- 281        add  c39322
        x"30BE",  -- 282        sub  db3
        x"80C4",  -- 283        st   b3
        x"00E7",  -- 284        ld   e+7
        x"6089",  -- 285        mulq c02
        x"808F",  -- 286        st   t
        x"0074",  -- 287        ld   c7fff
        x"308F",  -- 288        sub  t
        x"80C5",  -- 289        st   bq
        x"00E7",  -- 290        ld   e+7
        x"60E7",  -- 291        mulq e+7
        x"606B",  -- 292        mulq c10650
        x"105E",  -- 293        add  c1024
        x"60E2",  -- 294        mulq e+2
        x"80D3",  -- 295        st   lin+3
        x"0209",  -- 296        ld   <sw
        x"303F",  -- 297        sub  two
        x"E12C",  -- 298        jp   s1
        x"103F",  -- 299        add  two
        x"303E",  -- 300 s1     sub  one
        x"D132",  -- 301        jn   s2
        x"008A",  -- 302        ld   c04
        x"80C5",  -- 303        st   bq
        x"0069",  -- 304        ld   c6554
        x"80D3",  -- 305        st   lin+3
        x"00E7",  -- 306 s2     ld   e+7
        x"6068",  -- 307        mulq c4915
        x"1062",  -- 308        add  c2253
        x"60C5",  -- 309        mulq bq
        x"80D0",  -- 310        st   lin
        x"00E7",  -- 311        ld   e+7
        x"605D",  -- 312        mulq c905
        x"1056",  -- 313        add  c139
        x"60C5",  -- 314        mulq bq
        x"80D1",  -- 315        st   lin+1
        x"00E7",  -- 316        ld   e+7
        x"6067",  -- 317        mulq c4792
        x"105B",  -- 318        add  c737
        x"60C5",  -- 319        mulq bq
        x"80D2",  -- 320        st   lin+2
        x"0095",  -- 321        ld   hls
        x"8042",  -- 322        st   hlc
        x"306F",  -- 323        sub  c16384
        x"D147",  -- 324        jn   gq0
        x"006F",  -- 325        ld   c16384
        x"8042",  -- 326        st   hlc
        x"00D3",  -- 327 gq0    ld   lin+3
        x"4042",  -- 328        mul  hlc
        x"6041",  -- 329        mulq c3350
        x"8045",  -- 330        st   gq
        x"3043",  -- 331        sub  c255
        x"D14F",  -- 332        jn   gq1
        x"0043",  -- 333        ld   c255
        x"8045",  -- 334        st   gq
        x"0040",  -- 335 gq1    ld   c3
        x"808E",  -- 336 lg0    st   xv
        x"8310",  -- 337        st   >x
        x"003D",  -- 338        ld   zero
        x"8090",  -- 339        st   u
        x"0CD0",  -- 340        ld   lin[x]
        x"304C",  -- 341        sub  c16
        x"E159",  -- 342        jp   lg1
        x"0076",  -- 343        ld   cm255
        x"C170",  -- 344        jmp  lg5
        x"104C",  -- 345 lg1    add  c16
        x"808F",  -- 346 lg2    st   t
        x"306F",  -- 347        sub  c16384
        x"E163",  -- 348        jp   lg3
        x"0090",  -- 349        ld   u
        x"3050",  -- 350        sub  c32
        x"8090",  -- 351        st   u
        x"008F",  -- 352        ld   t
        x"108F",  -- 353        add  t
        x"C15A",  -- 354        jmp  lg2
        x"808F",  -- 355 lg3    st   t
        x"108F",  -- 356        add  t
        x"8091",  -- 357        st   v
        x"608B",  -- 358        mulq c0344
        x"808F",  -- 359        st   t
        x"008C",  -- 360        ld   c1344
        x"308F",  -- 361        sub  t
        x"808F",  -- 362        st   t
        x"0091",  -- 363        ld   v
        x"608F",  -- 364        mulq t
        x"5012",  -- 365        shr  9
        x"1090",  -- 366        add  u
        x"1053",  -- 367        add  c64
        x"8CD4",  -- 368 lg5    st   lg[x]
        x"008E",  -- 369        ld   xv
        x"303E",  -- 370        sub  one
        x"E150",  -- 371        jp   lg0
        x"00DC",  -- 372        ld   h+4
        x"6046",  -- 373        mulq c4
        x"80C6",  -- 374        st   k5
        x"8304",  -- 375        st   >sh
        x"00A7",  -- 376        ld   lr
        x"8304",  -- 377        st   >sh
        x"0074",  -- 378        ld   c7fff
        x"30E5",  -- 379        sub  e+5
        x"604A",  -- 380        mulq c11
        x"8304",  -- 381        st   >sh
        x"00A4",  -- 382        ld   pz
        x"5014",  -- 383        shr  10
        x"8304",  -- 384        st   >sh
        x"00C5",  -- 385        ld   bq
        x"5016",  -- 386        shr  11
        x"8304",  -- 387        st   >sh
        x"00C5",  -- 388        ld   bq
        x"604E",  -- 389        mulq c21
        x"8304",  -- 390        st   >sh
        x"00C5",  -- 391        ld   bq
        x"6051",  -- 392        mulq c34
        x"8304",  -- 393        st   >sh
        x"00E7",  -- 394        ld   e+7
        x"5002",  -- 395        shr  1
        x"106A",  -- 396        add  c8192
        x"60C5",  -- 397        mulq bq
        x"6054",  -- 398        mulq c74
        x"8304",  -- 399        st   >sh
        x"0074",  -- 400        ld   c7fff
        x"30DD",  -- 401        sub  h+5
        x"105A",  -- 402        add  c256
        x"5012",  -- 403        shr  9
        x"8304",  -- 404        st   >sh
        x"00C6",  -- 405        ld   k5                  ; (Clear: the live picture x 1.2)
        x"3040",  -- 406        sub  c3
        x"D19B",  -- 407        jn   g0
        x"00D4",  -- 408        ld   lg
        x"1049",  -- 409        add  c8
        x"80D4",  -- 410        st   lg
        x"00D4",  -- 411 g0     ld   lg
        x"1059",  -- 412        add  c204
        x"E19F",  -- 413        jp   g1
        x"003D",  -- 414        ld   zero
        x"8304",  -- 415 g1     st   >sh
        x"00D6",  -- 416        ld   lg+2
        x"1059",  -- 417        add  c204
        x"E1A4",  -- 418        jp   g3
        x"003D",  -- 419        ld   zero
        x"8304",  -- 420 g3     st   >sh
        x"0045",  -- 421        ld   gq
        x"8304",  -- 422        st   >sh
        x"003D",  -- 423        ld   zero
        x"3094",  -- 424        sub  hl2
        x"80C7",  -- 425        st   yc
        x"80C8",  -- 426        st   yb
        x"C1AE",  -- 427        jmp  st0
        x"0208",  -- 428 lw     ld   <ld
        x"E1AC",  -- 429        jp   lw
        x"00C7",  -- 430 st0    ld   yc
        x"1094",  -- 431        add  hl2
        x"80C7",  -- 432        st   yc
        x"009F",  -- 433        ld   ha                  ; the arch, a straight piece from knot to knot
        x"109E",  -- 434        add  dh
        x"809F",  -- 435        st   ha
        x"009C",  -- 436        ld   tk
        x"3094",  -- 437        sub  hl2
        x"809C",  -- 438        st   tk
        x"E1CB",  -- 439        jp   a9
        x"109D",  -- 440        add  kl
        x"809C",  -- 441        st   tk
        x"00A3",  -- 442        ld   seg
        x"303E",  -- 443        sub  one
        x"80A3",  -- 444        st   seg
        x"E1C3",  -- 445        jp   a5
        x"003D",  -- 446        ld   zero
        x"809E",  -- 447        st   dh
        x"0099",  -- 448        ld   hw
        x"809F",  -- 449        st   ha
        x"C1CB",  -- 450        jmp  a9
        x"8310",  -- 451 a5     st   >x
        x"30A2",  -- 452        sub  c31
        x"D1C8",  -- 453        jn   a6
        x"00A0",  -- 454        ld   hat                 ; (the first knot: the tip)
        x"809F",  -- 455        st   ha
        x"0095",  -- 456 a6     ld   hls
        x"4D20",  -- 457        mul  sl[x]
        x"809E",  -- 458        st   dh
        x"00C8",  -- 459 a9     ld   yb                  ; the cross bars, 210 units apart
        x"1094",  -- 460        add  hl2
        x"80C8",  -- 461        st   yb
        x"3065",  -- 462        sub  c3360
        x"D1D1",  -- 463        jn   b1x
        x"80C8",  -- 464        st   yb
        x"003D",  -- 465 b1x    ld   zero
        x"80C9",  -- 466        st   nr
        x"00AB",  -- 467        ld   pgy                 ; rows of panes
        x"10A8",  -- 468        add  pdy
        x"80AB",  -- 469        st   pgy
        x"1075",  -- 470        add  kmin
        x"D1DE",  -- 471        jn   p1
        x"80AB",  -- 472        st   pgy
        x"00AA",  -- 473        ld   cr
        x"10A9",  -- 474        add  pzr
        x"80AA",  -- 475        st   cr
        x"0050",  -- 476        ld   c32
        x"80C9",  -- 477        st   nr
        x"00C2",  -- 478 p1     ld   b1
        x"10BC",  -- 479        add  db1
        x"80C2",  -- 480        st   b1
        x"8242",  -- 481        st   >og
        x"00C3",  -- 482        ld   b2
        x"10BD",  -- 483        add  db2
        x"80C3",  -- 484        st   b2
        x"8241",  -- 485        st   >oh
        x"00C4",  -- 486        ld   b3
        x"10BE",  -- 487        add  db3
        x"80C4",  -- 488        st   b3
        x"8230",  -- 489        st   >oi
        x"00C7",  -- 490        ld   yc                  ; the beams: 32 tan y, less half a cell
        x"10C7",  -- 491        add  yc
        x"40B1",  -- 492        mul  tn
        x"808F",  -- 493        st   t
        x"108F",  -- 494        add  t
        x"305A",  -- 495        sub  c256
        x"8244",  -- 496        st   >os
        x"00AB",  -- 497        ld   pgy
        x"8250",  -- 498        st   >od
        x"00AA",  -- 499        ld   cr
        x"8248",  -- 500        st   >oe
        x"00C7",  -- 501        ld   yc
        x"306D",  -- 502        sub  c14400
        x"D223",  -- 503        jn   wn
        x"020A",  -- 504        ld   <cls
        x"D223",  -- 505        jn   wn
        x"00B8",  -- 506        ld   ua                  ; the windows on it: moved across with the sun, their rows 3.2 times as fast upwards
        x"10B3",  -- 507        add  du
        x"E1FF",  -- 508        jp   u1
        x"1097",  -- 509        add  w
        x"C202",  -- 510        jmp  u2
        x"3097",  -- 511 u1     sub  w
        x"E202",  -- 512        jp   u2
        x"1097",  -- 513        add  w
        x"80B8",  -- 514 u2     st   ua
        x"10B8",  -- 515        add  ua
        x"8284",  -- 516        st   >ob
        x"00B9",  -- 517        ld   co
        x"10B4",  -- 518        add  dco
        x"80B9",  -- 519        st   co
        x"8281",  -- 520        st   >oo
        x"00BA",  -- 521        ld   qy
        x"30B5",  -- 522        sub  dq
        x"80BA",  -- 523        st   qy
        x"8282",  -- 524        st   >oc
        x"309B",  -- 525        sub  yt2
        x"E218",  -- 526        jp   q1
        x"00B7",  -- 527        ld   d1s
        x"500C",  -- 528        shr  6
        x"808F",  -- 529        st   t
        x"00BB",  -- 530        ld   hq
        x"308F",  -- 531        sub  t
        x"80BB",  -- 532        st   hq
        x"00B7",  -- 533        ld   d1s
        x"10B6",  -- 534        add  d2s
        x"80B7",  -- 535        st   d1s
        x"00BB",  -- 536 q1     ld   hq
        x"8288",  -- 537        st   >oa
        x"00C7",  -- 538        ld   yc
        x"306E",  -- 539        sub  c14528
        x"D220",  -- 540        jn   q2
        x"0040",  -- 541        ld   c3
        x"8228",  -- 542        st   >of
        x"C1AC",  -- 543        jmp  lw
        x"003E",  -- 544 q2     ld   one                 ; (the first 8 units of the floor: the darker grey, a line at the wall's foot)
        x"8228",  -- 545        st   >of
        x"C1AC",  -- 546        jmp  lw
        x"009F",  -- 547 wn     ld   ha
        x"8288",  -- 548        st   >oa
        x"00C7",  -- 549        ld   yc
        x"306C",  -- 550        sub  c14080
        x"808F",  -- 551        st   t
        x"106A",  -- 552        add  c8192
        x"E22C",  -- 553        jp   d1
        x"0077",  -- 554        ld   cm8192
        x"808F",  -- 555        st   t
        x"008F",  -- 556 d1     ld   t
        x"108F",  -- 557        add  t
        x"808F",  -- 558        st   t
        x"108F",  -- 559        add  t
        x"8284",  -- 560        st   >ob
        x"00C8",  -- 561        ld   yb
        x"3061",  -- 562        sub  c2248
        x"D23A",  -- 563        jn   nb
        x"3057",  -- 564        sub  c144
        x"E23A",  -- 565        jp   nb
        x"00C9",  -- 566        ld   nr
        x"103F",  -- 567        add  two
        x"8228",  -- 568        st   >of
        x"C1AC",  -- 569        jmp  lw
        x"00C9",  -- 570 nb     ld   nr
        x"8228",  -- 571        st   >of
        x"C1AC",  -- 572        jmp  lw
        x"0000",  -- 573 zero   0
        x"0001",  -- 574 one    1
        x"0002",  -- 575 two    2
        x"0003",  -- 576 c3     3
        x"0D16",  -- 577 c3350  3350
        x"0000",  -- 578 hlc    0
        x"00FF",  -- 579 c255   255
        x"01E0",  -- 580 c480   480
        x"0000",  -- 581 gq     0
        x"0004",  -- 582 c4     4
        x"0005",  -- 583 c5     5
        x"0007",  -- 584 c7     7
        x"0008",  -- 585 c8     8
        x"000B",  -- 586 c11    11
        x"000E",  -- 587 c14    14
        x"0010",  -- 588 c16    16
        x"0013",  -- 589 c19    19
        x"0015",  -- 590 c21    21
        x"0016",  -- 591 c22    22
        x"0020",  -- 592 c32    32
        x"0022",  -- 593 c34    34
        x"0029",  -- 594 c41    41
        x"0040",  -- 595 c64    64
        x"004A",  -- 596 c74    74
        x"0080",  -- 597 c128   128
        x"008B",  -- 598 c139   139
        x"0090",  -- 599 c144   144
        x"00A0",  -- 600 c160   160
        x"00CC",  -- 601 c204   204
        x"0100",  -- 602 c256   256
        x"02E1",  -- 603 c737   737
        x"0333",  -- 604 c819   819
        x"0389",  -- 605 c905   905
        x"0400",  -- 606 c1024  1024
        x"0800",  -- 607 c2048  2048
        x"0820",  -- 608 c2080  2080
        x"08C8",  -- 609 c2248  2248
        x"08CD",  -- 610 c2253  2253
        x"0900",  -- 611 c2304  2304
        x"0B80",  -- 612 c2944  2944
        x"0D20",  -- 613 c3360  3360
        x"0E4B",  -- 614 c3659  3659
        x"12B8",  -- 615 c4792  4792
        x"1333",  -- 616 c4915  4915
        x"199A",  -- 617 c6554  6554
        x"2000",  -- 618 c8192  8192
        x"299A",  -- 619 c10650 10650
        x"3700",  -- 620 c14080 14080
        x"3840",  -- 621 c14400 14400
        x"38C0",  -- 622 c14528 14528
        x"4000",  -- 623 c16384 16384
        x"4CCD",  -- 624 c19661 19661
        x"6E00",  -- 625 c28160 28160
        x"7800",  -- 626 c30720 30720
        x"999A",  -- 627 c39322 39322
        x"7FFF",  -- 628 c7fff  32767
        x"8000",  -- 629 kmin   -32768
        x"FF01",  -- 630 cm255  -255
        x"E000",  -- 631 cm8192 -8192
        x"6666",  -- 632 c08    26214
        x"2B33",  -- 633 c03375 11059
        x"35C3",  -- 634 c042   13763
        x"01AE",  -- 635 ckl    430
        x"00DF",  -- 636 c0068  223
        x"4300",  -- 637 c67    17152
        x"1100",  -- 638 c17    4352
        x"2800",  -- 639 c5l    10240
        x"2D83",  -- 640 cx0    11651
        x"1106",  -- 641 c0133  4358
        x"08F6",  -- 642 c007   2294
        x"1111",  -- 643 c01333 4369
        x"2AAB",  -- 644 c03333 10923
        x"727A",  -- 645 c0894  29306
        x"0246",  -- 646 c91    582
        x"0793",  -- 647 c303   1939
        x"069A",  -- 648 c264   1690
        x"199A",  -- 649 c02    6554
        x"3333",  -- 650 c04    13107
        x"1604",  -- 651 c0344  5636
        x"5604",  -- 652 c1344  22020
        x"0960",  -- 653 fc     2400
        x"0000",  -- 654 xv     0
        x"0000",  -- 655 t      0
        x"0000",  -- 656 u      0
        x"0000",  -- 657 v      0
        x"0000",  -- 658 vc     0
        x"0008",  -- 659 hl     8
        x"0010",  -- 660 hl2    16
        x"1000",  -- 661 hls    4096
        x"0000",  -- 662 ni     0
        x"7800",  -- 663 w      30720
        x"111A",  -- 664 ns     4378
        x"0000",  -- 665 hw     0
        x"0000",  -- 666 yt     0
        x"0000",  -- 667 yt2    0
        x"0000",  -- 668 tk     0
        x"0000",  -- 669 kl     0
        x"0000",  -- 670 dh     0
        x"0000",  -- 671 ha     0
        x"0000",  -- 672 hat    0
        x"5852",  -- 673 c069   22610
        x"001F",  -- 674 c31    31
        x"0000",  -- 675 seg    0
        x"0000",  -- 676 pz     0
        x"0000",  -- 677 ip     0
        x"0000",  -- 678 cnt    0
        x"0000",  -- 679 lr     0
        x"0000",  -- 680 pdy    0
        x"0000",  -- 681 pzr    0
        x"0000",  -- 682 cr     0
        x"0000",  -- 683 pgy    0
        x"0000",  -- 684 sg     0
        x"0000",  -- 685 av     0
        x"0000",  -- 686 xa     0
        x"0000",  -- 687 x2     0
        x"0000",  -- 688 tna    0
        x"0000",  -- 689 tn     0
        x"0000",  -- 690 ts     0
        x"0000",  -- 691 du     0
        x"0000",  -- 692 dco    0
        x"0000",  -- 693 dq     0
        x"0000",  -- 694 d2s    0
        x"0000",  -- 695 d1s    0
        x"0000",  -- 696 ua     0
        x"0000",  -- 697 co     0
        x"0000",  -- 698 qy     0
        x"0000",  -- 699 hq     0
        x"0000",  -- 700 db1    0
        x"0000",  -- 701 db2    0
        x"0000",  -- 702 db3    0
        x"CCCD",  -- 703 tb1    52429
        x"7AE1",  -- 704 tb2    31457
        x"AE14",  -- 705 tb3    44564
        x"0000",  -- 706 b1     0
        x"0000",  -- 707 b2     0
        x"0000",  -- 708 b3     0
        x"0000",  -- 709 bq     0
        x"0000",  -- 710 k5     0
        x"0000",  -- 711 yc     0
        x"0000",  -- 712 yb     0
        x"0000",  -- 713 nr     0
        x"0000",  -- 714 fw     0
        x"0000",  -- 715 s      0
        x"0000",  -- 716 po     0
        x"0000",  -- 717
        x"0000",  -- 718
        x"0000",  -- 719
        x"0000",  -- 720 lin    0, 0, 0, 0
        x"0000",  -- 721        0, 0, 0, 0
        x"0000",  -- 722        0, 0, 0, 0
        x"0000",  -- 723        0, 0, 0, 0
        x"0000",  -- 724 lg     0, 0, 0, 0
        x"0000",  -- 725        0, 0, 0, 0
        x"0000",  -- 726        0, 0, 0, 0
        x"0000",  -- 727        0, 0, 0, 0
        x"2660",  -- 728 h      9824, 13088, 19648, 8512, 1632, 32736, 0, 30112
        x"3320",  -- 729        9824, 13088, 19648, 8512, 1632, 32736, 0, 30112
        x"4CC0",  -- 730        9824, 13088, 19648, 8512, 1632, 32736, 0, 30112
        x"2140",  -- 731        9824, 13088, 19648, 8512, 1632, 32736, 0, 30112
        x"0660",  -- 732        9824, 13088, 19648, 8512, 1632, 32736, 0, 30112
        x"7FE0",  -- 733        9824, 13088, 19648, 8512, 1632, 32736, 0, 30112
        x"0000",  -- 734        9824, 13088, 19648, 8512, 1632, 32736, 0, 30112
        x"75A0",  -- 735        9824, 13088, 19648, 8512, 1632, 32736, 0, 30112
        x"2660",  -- 736 e      9824, 13088, 19648, 8512, 1632, 32736, 0, 30112
        x"3320",  -- 737        9824, 13088, 19648, 8512, 1632, 32736, 0, 30112
        x"4CC0",  -- 738        9824, 13088, 19648, 8512, 1632, 32736, 0, 30112
        x"2140",  -- 739        9824, 13088, 19648, 8512, 1632, 32736, 0, 30112
        x"0660",  -- 740        9824, 13088, 19648, 8512, 1632, 32736, 0, 30112
        x"7FE0",  -- 741        9824, 13088, 19648, 8512, 1632, 32736, 0, 30112
        x"0000",  -- 742        9824, 13088, 19648, 8512, 1632, 32736, 0, 30112
        x"75A0",  -- 743        9824, 13088, 19648, 8512, 1632, 32736, 0, 30112
        x"0000",  -- 744
        x"0000",  -- 745
        x"0000",  -- 746
        x"0000",  -- 747
        x"0000",  -- 748
        x"0000",  -- 749
        x"0000",  -- 750
        x"0000",  -- 751
        x"7800",  -- 752 wt     30720, 20480, 15360, 12288, 10240, 0, 0, 0, 23040, 15360, 11520, 9216, 7680, 0, 0, 0
        x"5000",  -- 753        30720, 20480, 15360, 12288, 10240, 0, 0, 0, 23040, 15360, 11520, 9216, 7680, 0, 0, 0
        x"3C00",  -- 754        30720, 20480, 15360, 12288, 10240, 0, 0, 0, 23040, 15360, 11520, 9216, 7680, 0, 0, 0
        x"3000",  -- 755        30720, 20480, 15360, 12288, 10240, 0, 0, 0, 23040, 15360, 11520, 9216, 7680, 0, 0, 0
        x"2800",  -- 756        30720, 20480, 15360, 12288, 10240, 0, 0, 0, 23040, 15360, 11520, 9216, 7680, 0, 0, 0
        x"0000",  -- 757        30720, 20480, 15360, 12288, 10240, 0, 0, 0, 23040, 15360, 11520, 9216, 7680, 0, 0, 0
        x"0000",  -- 758        30720, 20480, 15360, 12288, 10240, 0, 0, 0, 23040, 15360, 11520, 9216, 7680, 0, 0, 0
        x"0000",  -- 759        30720, 20480, 15360, 12288, 10240, 0, 0, 0, 23040, 15360, 11520, 9216, 7680, 0, 0, 0
        x"5A00",  -- 760        30720, 20480, 15360, 12288, 10240, 0, 0, 0, 23040, 15360, 11520, 9216, 7680, 0, 0, 0
        x"3C00",  -- 761        30720, 20480, 15360, 12288, 10240, 0, 0, 0, 23040, 15360, 11520, 9216, 7680, 0, 0, 0
        x"2D00",  -- 762        30720, 20480, 15360, 12288, 10240, 0, 0, 0, 23040, 15360, 11520, 9216, 7680, 0, 0, 0
        x"2400",  -- 763        30720, 20480, 15360, 12288, 10240, 0, 0, 0, 23040, 15360, 11520, 9216, 7680, 0, 0, 0
        x"1E00",  -- 764        30720, 20480, 15360, 12288, 10240, 0, 0, 0, 23040, 15360, 11520, 9216, 7680, 0, 0, 0
        x"0000",  -- 765        30720, 20480, 15360, 12288, 10240, 0, 0, 0, 23040, 15360, 11520, 9216, 7680, 0, 0, 0
        x"0000",  -- 766        30720, 20480, 15360, 12288, 10240, 0, 0, 0, 23040, 15360, 11520, 9216, 7680, 0, 0, 0
        x"0000",  -- 767        30720, 20480, 15360, 12288, 10240, 0, 0, 0, 23040, 15360, 11520, 9216, 7680, 0, 0, 0
        x"111A",  -- 768 nst    4378, 6566, 8755, 10944, 13133, 0, 0, 0, 5837, 8755, 11674, 14592, 17510, 0, 0, 0
        x"19A6",  -- 769        4378, 6566, 8755, 10944, 13133, 0, 0, 0, 5837, 8755, 11674, 14592, 17510, 0, 0, 0
        x"2233",  -- 770        4378, 6566, 8755, 10944, 13133, 0, 0, 0, 5837, 8755, 11674, 14592, 17510, 0, 0, 0
        x"2AC0",  -- 771        4378, 6566, 8755, 10944, 13133, 0, 0, 0, 5837, 8755, 11674, 14592, 17510, 0, 0, 0
        x"334D",  -- 772        4378, 6566, 8755, 10944, 13133, 0, 0, 0, 5837, 8755, 11674, 14592, 17510, 0, 0, 0
        x"0000",  -- 773        4378, 6566, 8755, 10944, 13133, 0, 0, 0, 5837, 8755, 11674, 14592, 17510, 0, 0, 0
        x"0000",  -- 774        4378, 6566, 8755, 10944, 13133, 0, 0, 0, 5837, 8755, 11674, 14592, 17510, 0, 0, 0
        x"0000",  -- 775        4378, 6566, 8755, 10944, 13133, 0, 0, 0, 5837, 8755, 11674, 14592, 17510, 0, 0, 0
        x"16CD",  -- 776        4378, 6566, 8755, 10944, 13133, 0, 0, 0, 5837, 8755, 11674, 14592, 17510, 0, 0, 0
        x"2233",  -- 777        4378, 6566, 8755, 10944, 13133, 0, 0, 0, 5837, 8755, 11674, 14592, 17510, 0, 0, 0
        x"2D9A",  -- 778        4378, 6566, 8755, 10944, 13133, 0, 0, 0, 5837, 8755, 11674, 14592, 17510, 0, 0, 0
        x"3900",  -- 779        4378, 6566, 8755, 10944, 13133, 0, 0, 0, 5837, 8755, 11674, 14592, 17510, 0, 0, 0
        x"4466",  -- 780        4378, 6566, 8755, 10944, 13133, 0, 0, 0, 5837, 8755, 11674, 14592, 17510, 0, 0, 0
        x"0000",  -- 781        4378, 6566, 8755, 10944, 13133, 0, 0, 0, 5837, 8755, 11674, 14592, 17510, 0, 0, 0
        x"0000",  -- 782        4378, 6566, 8755, 10944, 13133, 0, 0, 0, 5837, 8755, 11674, 14592, 17510, 0, 0, 0
        x"0000",  -- 783        4378, 6566, 8755, 10944, 13133, 0, 0, 0, 5837, 8755, 11674, 14592, 17510, 0, 0, 0
        x"0000",  -- 784
        x"0000",  -- 785
        x"0000",  -- 786
        x"0000",  -- 787
        x"0000",  -- 788
        x"0000",  -- 789
        x"0000",  -- 790
        x"0000",  -- 791
        x"0000",  -- 792
        x"0000",  -- 793
        x"0000",  -- 794
        x"0000",  -- 795
        x"0000",  -- 796
        x"0000",  -- 797
        x"0000",  -- 798
        x"0000",  -- 799
        x"000F",  -- 800 sl     15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"002C",  -- 801        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"0049",  -- 802        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"0066",  -- 803        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"0084",  -- 804        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"00A1",  -- 805        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"00BF",  -- 806        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"00DC",  -- 807        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"00FA",  -- 808        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"0119",  -- 809        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"0138",  -- 810        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"0157",  -- 811        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"0177",  -- 812        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"0199",  -- 813        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"01BB",  -- 814        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"01E0",  -- 815        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"0206",  -- 816        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"022E",  -- 817        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"025A",  -- 818        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"0288",  -- 819        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"02BA",  -- 820        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"02F1",  -- 821        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"032C",  -- 822        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"036D",  -- 823        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"03B5",  -- 824        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"0404",  -- 825        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"045B",  -- 826        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"04BC",  -- 827        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"0526",  -- 828        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"059D",  -- 829        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"0620",  -- 830        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        x"06B0",  -- 831        15, 44, 73, 102, 132, 161, 191, 220, 250, 281, 312, 343, 375, 409, 443, 480, 518, 558, 602, 648, 698, 753, 812, 877, 949, 1028, 1115, 1212, 1318, 1437, 1568, 1712
        others => x"0000"
        -- >>>
    );
    ---------------------------------------------------------------------------

    signal s_lvq, s_lcq, s_caq, s_saq, s_pmq, s_clq, s_ptq, s_expq, s_enq, s_t1q, s_t2q, s_palq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_syq, s_suq, s_svq : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_cl : signal is true;
    attribute no_rw_check of r_lv : signal is true;
    attribute no_rw_check of r_lc : signal is true;
    attribute no_rw_check of r_ca : signal is true;
    attribute no_rw_check of r_sa : signal is true;
    attribute no_rw_check of r_sy : signal is true;
    attribute no_rw_check of r_su : signal is true;
    attribute no_rw_check of r_sv : signal is true;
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
    signal s_av   : std_logic_vector(26 downto 5) := (others => '0');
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
    signal s_ow   : unsigned(9 downto 0) := to_unsigned(432, 10);    -- what the light fades to: a plain grey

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

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- colour, Cb and Cr
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_ou0, s_ou1, s_ou2, s_ouf : signed(9 downto 0) := (others => '0');
    signal s_ov0, s_ov1, s_ov2, s_ovf : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;

    signal s_l, l2_l, l3_l : unsigned(9 downto 0) := (others => '0');

    -- the processor
    signal c_on   : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc, c_ra : unsigned(9 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad   : unsigned(8 downto 0);
    signal c_xr   : std_logic_vector(4 downto 0) := (others => '0');
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu, c_ld : std_logic := '0';
    signal c_ng   : std_logic;
    signal w_x, w_fc, w_sh, w_gs, w_w, w_oa, w_ob, w_oc, w_oo, w_od, w_oe, w_os, w_og, w_oh, w_oi, w_of : std_logic;
    signal s_fc   : unsigned(12 downto 0) := to_unsigned(2400, 13);  -- time, 1/60 s
    signal s_nc, s_kc : unsigned(6 downto 0);                        -- 64 - camera strength, camera strength

    -- a field's numbers (f_sh: the chain of small ones)
    signal f_sh   : std_logic_vector(95 downto 0) := (others => '0');
    signal f_gs   : unsigned(15 downto 0) := to_unsigned(1500, 16);  -- squares of panes a pixel / 65536
    signal f_w    : unsigned(10 downto 0) := to_unsigned(1920, 11);  -- a window's width, half units
    signal f_gd, f_gf, f_gg : unsigned(7 downto 0);                  -- the shafts' share of the lines (of 256); gains as logarithms: floor, glass
    signal f_rim, f_fdl : unsigned(5 downto 0);                      -- rim; the floor's grey: what it has more than its line at the wall's foot (x 2)
    signal f_fd, f_pzc : unsigned(4 downto 0);                       -- the floor's grey in the line at the wall's foot; a pane's size in quarters of a cell's eighth
    signal f_mb, f_ja, f_lr : unsigned(3 downto 0);                  -- stone; jewels; lead
    signal f_k5   : unsigned(1 downto 0);                            -- K5: 0 Scene, 1 Deep Blue, 2 Green & Gold, 3 Clear

    -- a line's numbers: nx_ as the processor writes them, n_ as the line uses them
    signal nx_ha, nx_dy, n_ha, n_dy : signed(10 downto 0) := (others => '0');
    signal nx_rr, n_rr, n_row, n_cr0, n_cr1 : unsigned(5 downto 0) := (others => '0');
    signal nx_co, n_co : signed(9 downto 0) := (others => '0');
    signal nx_d, nx_e, n_d, n_e : unsigned(15 downto 0) := (others => '0');
    signal nx_s, n_s : unsigned(11 downto 0) := (others => '0');
    signal nx_b1, nx_b2, nx_b3, n_b1, n_b2, n_b3 : unsigned(7 downto 0) := (others => '0');
    signal nx_fl  : std_logic_vector(2 downto 0) := "000";
    signal n_ls, n_flr, n_bar, n_bond, n_jnt : std_logic := '0';
    signal n_bh   : unsigned(3 downto 0) := (others => '0');

    -- the unit that makes the cells; the wide light's row
    signal u_cv, u_rq, u_end, u_win, u_cwe, u_st : std_logic := '0';
    signal u_ph   : unsigned(1 downto 0) := "00";
    signal u_t    : std_logic_vector(7 downto 0) := (others => '0');
    signal u_vn   : unsigned(9 downto 0) := (others => '0');
    signal u_vo   : unsigned(5 downto 0) := (others => '0');
    signal u_r, u_rr, u_c, u_wc, u_wy : unsigned(5 downto 0) := (others => '0');
    signal u_wu, u_wv : unsigned(4 downto 0) := (others => '0');
    signal u_sa   : unsigned(7 downto 0);
    signal u_cwa, s_cla : unsigned(10 downto 0) := (others => '0');
    signal u_cwd, r_cw : std_logic_vector(15 downto 0) := x"6000";
    signal u_wq, u_wl, u_wp, u_wwe : std_logic := '0';
    signal u_wt   : std_logic_vector(2 downto 0) := "000";
    signal u_wr, u_wx, u_w2, u_wwa : unsigned(5 downto 0) := (others => '0');
    signal u_wwd, e_wq, e_w : unsigned(10 downto 0) := (others => '0');
    signal s_sfa  : unsigned(7 downto 0) := (others => '0');

    -- panes
    type t_j4 is array (0 to 3) of signed(5 downto 0);
    type t_j2 is array (0 to 1) of signed(5 downto 0);
    type t_y4 is array (0 to 3) of unsigned(7 downto 0);
    type t_y2 is array (0 to 1) of unsigned(7 downto 0);
    type t_a4 is array (0 to 3) of std_logic_vector(6 downto 0);
    type t_a2 is array (0 to 1) of std_logic_vector(6 downto 0);
    type t_d4 is array (0 to 3) of signed(8 downto 0);
    type t_e4 is array (0 to 3) of unsigned(8 downto 0);
    signal a_g    : unsigned(23 downto 0) := (others => '0');
    signal a_xc   : unsigned(11 downto 0) := (others => '0');
    signal a_nw, a_s4 : std_logic := '0';
    signal a_nh   : std_logic_vector(2 downto 0) := "000";
    signal a_jx   : t_j4 := (others => (others => '0'));
    signal a_pjx  : t_j2 := (others => (others => '0'));
    signal a_ay, a_ay1 : t_y4 := (others => (others => '0'));
    signal a_pay  : t_y2 := (others => (others => '0'));
    signal a_at   : t_a4 := (others => (others => '0'));
    signal a_pat, a_bat : t_a2 := (others => (others => '0'));
    signal a_dx   : t_d4 := (others => (others => '0'));
    signal a_e    : t_e4 := (others => (others => '0'));
    signal a_c0, a_c1, a_cb, a_wc, a_wr : unsigned(5 downto 0) := (others => '0');
    signal a_jb, a_fq, s_pta : unsigned(7 downto 0) := (others => '0');
    signal a_fs   : unsigned(2 downto 0) := "000";
    signal a_pl   : unsigned(1 downto 0) := "00";
    signal a_pw   : std_logic_vector(15 downto 0) := (others => '0');
    signal a_m01, a_m23, a_n01, a_n23, a_d1, a_d2 : unsigned(8 downto 0) := (others => '0');
    signal a_i01, a_i23 : std_logic := '0';
    signal a_wi   : unsigned(1 downto 0) := "00";
    signal a_wat, a_wa4 : std_logic_vector(6 downto 0) := (others => '0');
    signal a_jw5  : std_logic_vector(2 downto 0) := "000";
    signal a_q    : unsigned(5 downto 0) := (others => '0');
    signal a_l4   : unsigned(3 downto 0) := (others => '0');
    signal a_ll   : signed(8 downto 0) := (others => '0');
    signal a_wad  : unsigned(10 downto 0);

    -- the building
    signal d_c, d_au : unsigned(10 downto 0) := (others => '0');
    signal d_wrp, d_wr1, d_sg, d_m1, d_mul : std_logic := '0';
    signal d_di   : unsigned(7 downto 0) := (others => '0');          -- the distance to the glass's edge, held to -64 .. 191; d_ng: inside the glass
    signal d_ng   : std_logic := '0';
    signal s_geq, s_wvq : std_logic_vector(15 downto 0) := (others => '0');
    signal d_al, d_rv, d_rv4, d_m13 : unsigned(3 downto 0) := (others => '0');
    type t_rg is array (3 to 9) of std_logic_vector(1 downto 0);
    signal d_rg   : t_rg := (others => "00");                        -- 00 glass, 01 stone, 10 floor; at C_P + 3 .. + 9
    signal d_cq, d_cyl : unsigned(6 downto 0) := (others => '0');
    signal d_bx   : unsigned(15 downto 0) := (others => '0');
    signal d_m5   : unsigned(4 downto 0) := (others => '0');
    signal d_st, d_rm, d_fg : unsigned(6 downto 0) := (others => '0');
    type t_u7 is array (6 to 11) of unsigned(6 downto 0);
    signal d_add  : t_u7 := (others => (others => '0'));
    signal r_lf   : std_logic_vector(15 downto 0) := x"ACE1";
    signal r_cs   : signed(10 downto 0) := (others => '0');
    signal r_ey   : unsigned(8 downto 0) := (others => '0');
    signal r_eu, r_ev : signed(7 downto 0) := (others => '0');

    -- the live picture, sources, gains, the end
    signal h_pa   : signed(11 downto 0) := (others => '0');
    signal h_pb   : signed(12 downto 0) := (others => '0');
    signal h_pr   : std_logic_vector(C_P + 17 downto C_P + 4) := (others => '0');   -- odd pixel (Cr's turn)
    signal e_y3   : unsigned(9 downto 0) := (others => '0');
    signal e_yl4, e_yl5, e_yl6, e_p8, e_ysn, e_ys, e_g8, e_ena, e_g4, s_pala : unsigned(7 downto 0) := (others => '0');
    signal e_mx   : unsigned(11 downto 0);
    signal e_cj   : signed(6 downto 0) := (others => '0');
    signal e_cl, e_csn, e_cs, e_d, e_ren : signed(8 downto 0) := (others => '0');
    signal e_s    : unsigned(8 downto 0) := (others => '0');
    signal e_c1   : signed(10 downto 0) := (others => '0');
    signal e_ga, e_fa, e_gb, e_gs : signed(10 downto 0) := (others => '0');
    signal e_ya, e_yb : unsigned(11 downto 0) := (others => '0');
    signal e_ca, e_cb, e_pa, e_pb : signed(12 downto 0) := (others => '0');
    signal e_yo, e_yq : unsigned(10 downto 0) := (others => '0');
    signal e_co, e_cq, e_c14, e_c15, e_cp, e_hu : signed(9 downto 0) := (others => '0');
    signal e_yt   : unsigned(12 downto 0) := (others => '0');
    signal e_ct   : signed(11 downto 0) := (others => '0');
    signal e_fr14, e_fr15 : unsigned(2 downto 0) := "000";
    signal e_tf, e_yp, e_y17, e_y18 : unsigned(9 downto 0) := (others => '0');
    signal e_td, e_tg : unsigned(5 downto 0) := (others => '0');

    signal d_bs   : unsigned(5 downto 0) := (others => '0');
    -- shafts
    signal b_tk   : std_logic_vector(15 downto 0) := (others => '0');
    signal b_c, b_fi : unsigned(6 downto 0) := (others => '0');
    signal b_ph, b_fx : unsigned(4 downto 0) := (others => '0');
    signal s_sha  : unsigned(7 downto 0);
    signal s_swa  : unsigned(7 downto 0) := (others => '0');
    signal s_swd  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_swe  : std_logic_vector(2 downto 0) := "000";
    signal b_ay, b_ny, b_qay, b_qby, b_qy1, b_sy : unsigned(9 downto 0) := (others => '0');
    signal b_au, b_av, b_p, b_sum : unsigned(7 downto 0) := (others => '0');
    signal b_gu, b_gv, b_hu, b_hv : std_logic := '0';
    signal b_dg   : unsigned(6 downto 0) := (others => '0');
    signal b_m1   : unsigned(13 downto 0) := (others => '0');
    signal b_m2   : unsigned(12 downto 0) := (others => '0');
    signal b_mr   : unsigned(16 downto 0) := (others => '0');
    signal b_nu, b_nv, b_qau, b_qav, b_qbu, b_qbv, b_qc1, b_sc : signed(9 downto 0) := (others => '0');
    signal b_ddy, b_ddu, b_ddv : signed(10 downto 0) := (others => '0');
    signal b_la, b_lc : signed(13 downto 0) := (others => '0');
    -- the row of beams being renewed
    signal j_c, j_k, j_sk : unsigned(6 downto 0) := (others => '0');
    signal j_ph   : unsigned(4 downto 0) := (others => '0');
    signal j_ev, j_ew, j_rq, j_sw, j_all, j_wt, j_gp, j_sa, j_sb, j_cp, j_e0, j_e1 : std_logic := '0';
    signal j_st   : std_logic_vector(1 downto 0) := "00";
    signal j_x0   : std_logic_vector(15 downto 0) := (others => '0');
    signal j_g    : std_logic_vector(4 downto 0) := (others => '0');
    signal j_x, j_au, j_av : std_logic_vector(15 downto 0) := (others => '0');
    signal j_ay   : std_logic_vector(13 downto 0) := (others => '0');
    signal j_t    : unsigned(13 downto 0) := (others => '0');
    signal j_sd   : unsigned(3 downto 0) := (others => '0');
    signal j_ln, j_kr : unsigned(7 downto 0) := (others => '0');
    -- the plain Osc
    signal o_pa, o_pb, o_kb : unsigned(9 downto 0) := (others => '0');
    signal o_r6   : unsigned(5 downto 0) := (others => '0');
    signal o_vm   : unsigned(6 downto 0) := (others => '0');
    signal o_e, o_e1, o_vs : std_logic := '0';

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
                s_x <= s_x + 1;
            end if;
            s_wp <= s_wp + 1;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Osc (Source = Osc): a plain moving picture for the panes and the shafts to show. Two slow waves of straight ramps cross (o_pa: 1024 units across
    -- and 512 down, o_pb: 2048 across and 512 up); where both are above their half there is a soft light, about six on the screen. One hard edge, a
    -- diagonal 1024 units from the next, goes through it all: on its one side the picture is a step lighter and warm, on the other darker and cool.
    -- Everything starts across at s_fc (from the processor: time x 3 half units, and 240 units on at SD, where 4 : 3 shows the middle), so the whole
    -- picture travels to the left at 90 units a second; the second wave also takes the cloud's first phase n_b1 (a slow one, the line's own), so it
    -- travels half as fast again, leans a little with the sun's place, and the lights wander along the first wave. Not Burst's Osc: about 200 cells
    -- instead of 445.
    ---------------------------------------------------------------------------
    p_osc : process(clk)
        variable v_a, v_b, v_m : unsigned(6 downto 0);
        variable v_d : unsigned(7 downto 0);
        variable v_e : unsigned(10 downto 0);
        variable v_x : unsigned(6 downto 0);
        variable v_l : unsigned(5 downto 0);
        variable v_t : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            if g_avid = '0' then
                o_vx <= s_fc;
            else
                o_vx <= o_vx + resize(s_vstep, 13);
            end if;
            -- the two waves' places (1024 = a period); the edge
            o_pa <= o_vx(10 downto 1) + k_d(11 downto 2);
            o_kb <= k_d(11 downto 2) - (n_b1 & "00");                    -- (the line's place for the second wave, with the cloud's slow first phase)
            o_pb <= o_vx(11 downto 2) - o_kb;
            v_e  := o_vx(11 downto 1) + k_d(13 downto 3);
            o_e  <= v_e(10);
            -- ramps up and down, 0 .. 127; the light = how far the lower one is above its half; the colour's second part = their difference
            if o_pa(9) = '1' then v_a := not o_pa(8 downto 2); else v_a := o_pa(8 downto 2); end if;
            if o_pb(9) = '1' then v_b := not o_pb(8 downto 2); else v_b := o_pb(8 downto 2); end if;
            v_d := ('0' & v_a) - ('0' & v_b);
            if v_d(7) = '1' then v_m := v_a; else v_m := v_b; end if;
            o_r6 <= v_m(5 downto 0) and (5 downto 0 => v_m(6));
            o_vs <= v_d(7);
            o_vm <= v_d(6 downto 0) xor (6 downto 0 => v_d(7));           -- (its size, one too small where negative)
            o_e1 <= o_e;
            -- light 52 (84 beyond the edge) + twice the light; Cb = 24 + the light, with the edge's sign: the lighter side is warm (yellow), the darker
            -- one cool (blue), also where there is no light; Cr = the difference, never more than the light
            v_t := ('0' & o_r6) + 24;
            if o_e1 = '1' then
                s4_oy <= to_unsigned(84, 8) + (o_r6 & '0');
                s4_ou <= signed(std_logic_vector'('1' & std_logic_vector(not v_t)));
            else
                s4_oy <= to_unsigned(52, 8) + (o_r6 & '0');
                s4_ou <= signed(std_logic_vector'('0' & std_logic_vector(v_t)));
            end if;
            if o_vm(6) = '1' or o_vm(5 downto 0) > o_r6 then v_l := o_r6; else v_l := o_vm(5 downto 0); end if;
            s4_ov <= signed(std_logic_vector'(o_vs & o_vs & (std_logic_vector(v_l) xor (5 downto 0 => o_vs))));
        end if;
    end process;
    ---------------------------------------------------------------------------
    -- The rings. r_lv: written with light and avid at t5, syncs at t2; read so that light and avid are at C_P - 4 in s_lvq. r_lc: colour at t3, Cb of the
    -- even pixels and Cr of the odd ones, bit 0 = odd; at C_P + 3 in s_lcq.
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
            s_lcq <= r_lc(to_integer(s_wp - (C_P - 1)));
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
    -- Camera strength: light + (grey - light) (64 - K6) / 64. (Colour x K6: p_liv. The cells are made of what comes out here, so K6 is in them.)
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
    -- Rows of cells: k_d = the line's place in them, row (6 bits) and 1/256 (eighths of a unit), half a cell ahead. A row is taken in from the lines
    -- that cross 32, 56, 80 .. (s_one: 32, 80 ..), so its last quarter is free: there the finished row is worked out (k_cv, k_cr). k_le = the end of
    -- a line, after its cells.
    ---------------------------------------------------------------------------
    p_row : process(clk)
        variable v_d : unsigned(13 downto 0);
    begin
        if rising_edge(clk) then
            k_cv <= '0';
            k_le <= p_av(C_P + 9) and not p_av(C_P + 8);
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
    -- A line's numbers. The processor writes the next line's (nx_) while this one is drawn; they are taken when a line's first pixel is at t5. With them
    -- what follows from the line's place in the cells (k_d: eighths of a unit, 4 to 8 units ahead): the stone's rows of blocks and joints.
    ---------------------------------------------------------------------------
    p_lin : process(clk)
    begin
        if rising_edge(clk) then
            n_ls <= '0';
            if g_avid = '1' and s_av(5) = '0' then
                n_ls  <= '1';
                n_ha  <= nx_ha;
                n_dy  <= nx_dy;
                n_rr  <= nx_rr;
                n_co  <= nx_co;
                n_d   <= nx_d;
                n_e   <= nx_e;
                n_s   <= nx_s;
                n_b1  <= nx_b1;
                n_b2  <= nx_b2;
                n_b3  <= nx_b3;
                n_flr <= nx_fl(0) and not s_sw(2);
                n_bar <= nx_fl(1);
                if nx_fl(2) = '1' then                                    -- a new row of panes: the lower squares become the upper ones
                    a_jb  <= a_jb + 73;
                    n_cr0 <= n_cr1;
                end if;
                if nx_e(14 downto 9) > 33 then
                    n_cr1 <= to_unsigned(33, 6);
                else
                    n_cr1 <= nx_e(14 downto 9);
                end if;
                n_row  <= k_d(13 downto 8);
                n_bh   <= k_d(12 downto 9);
                n_bond <= k_d(9);
                n_jnt  <= '0';
                if k_d(8 downto 3) < 3 then
                    n_jnt <= '1';
                end if;
            end if;
            if s_fld = '1' then
                a_jb    <= to_unsigned(183, 8);
                n_cr0   <= (others => '0');
                n_cr1   <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Cells: 34 rows x 60 of 32 units, light 6 bits, Cb and Cr 5 bits (r_cl). One small unit works on them, only while no pixel reads them (between
    -- the lines): a finished row's sums (k_cv) become cells, 4 clocks a cell, and a cell keeps last field's number while the new one lies within a step
    -- of it (so noise does not make panes flicker). u_t: clocks since a cell was begun.
    -- The wide light (for the enamel) is one row of numbers, a column a cell (r_sa): after every line each column goes a part of the way to the cell
    -- 12 units further down (u_wp: the pass, a column a clock; at a field's start the row is set to the top cells). The pixel eases it across (p_wid).
    ---------------------------------------------------------------------------
    u_win <= '1' when p_av(C_P + 2) = '0' and s_av(C_P - 12) = '0' else '0';
    u_sa  <= "01" & u_c when u_t(1) = '1' else
             "10" & u_c when u_t(2) = '1' else
             "00" & u_c;

    p_cel : process(clk)
        variable v_m : unsigned(10 downto 0);
        variable v_s : signed(10 downto 0);
        variable v_n : unsigned(9 downto 0);
        variable v_o, v_q : unsigned(5 downto 0);
        variable v_d : signed(11 downto 0);
        variable v_k : std_logic;
        variable v_w : unsigned(13 downto 0);
        variable v_e, v_f : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            u_cwe <= '0';
            u_t   <= u_t(6 downto 0) & '0';
            if k_cv = '1' then
                u_rq <= '1';
                u_rr <= k_cr;
            end if;

            if u_st = '0' then
                u_c   <= (others => '0');
                u_wc  <= (others => '0');
                u_ph  <= "00";
                u_end <= '0';
                u_cv  <= '0';
                if u_rq = '1' then
                    u_st <= '1';
                    u_r  <= u_rr;
                    u_rq <= '0';
                    u_cv <= '1';
                end if;
            elsif u_end = '0' then
                if u_ph = 0 then
                    if u_win = '1' and u_wq = '0' and u_wp = '0' and u_wt = "000" then
                        u_t(0) <= '1';
                        u_ph   <= "01";
                    end if;
                else
                    u_ph <= u_ph + 1;
                    if u_ph = 3 then
                        u_c <= u_c + 1;
                        if u_c = s_lc then
                            u_end <= '1';
                        end if;
                    end if;
                end if;
            elsif u_t = "00000000" and u_cwe = '0' then
                u_st <= '0';
                u_cv <= '0';
            end if;

            -- a sum (h_q) held to its range (u_vn) beside last field's number (u_vo, from r_cw): light at u_t(3), Cb at (4), Cr at (5); a clock
            -- later the two are compared, 16 to a step (in one clock this was the slowest path of the circuit)
            if u_t(3) = '1' then
                if s_one = '1' then v_m := unsigned(h_q(14 downto 4)); else v_m := unsigned(h_q(15 downto 5)); end if;
                if v_m(10) = '1' then v_n := (others => '1'); else v_n := v_m(9 downto 0); end if;
                v_o := unsigned(r_cw(15 downto 10));
            else
                if s_one = '1' then v_s := h_q(14 downto 4); else v_s := h_q(15 downto 5); end if;
                if v_s < -256 then
                    v_n := (others => '0');
                elsif v_s > 247 then
                    v_n := to_unsigned(511, 10);
                else
                    v_n := unsigned(resize(v_s, 10)) + 264;               -- (256 + half a step: to the nearest step, grey stays grey)
                end if;
                if u_t(4) = '1' then
                    v_o := '0' & unsigned(std_logic_vector'((not r_cw(9)) & r_cw(8 downto 5)));
                else
                    v_o := '0' & unsigned(std_logic_vector'((not r_cw(4)) & r_cw(3 downto 0)));
                end if;
            end if;
            u_vn <= v_n;
            u_vo <= v_o;
            v_d := resize(f_s(u_vn), 12) - resize(f_s(u_vo & "1000"), 12);
            v_k := '0';
            if v_d(11 downto 4) = "00000000" or v_d(11 downto 4) = "11111111" then
                v_k := '1';
            end if;
            if v_k = '1' then v_q := u_vo; else v_q := u_vn(9 downto 4); end if;
            if u_t(4) = '1' then u_wy <= v_q; end if;
            if u_t(5) = '1' then u_wu <= (not v_q(4)) & v_q(3 downto 0); end if;
            if u_t(6) = '1' then u_wv <= (not v_q(4)) & v_q(3 downto 0); end if;
            if u_t(7) = '1' then
                u_cwe <= '1';
                u_cwa <= f_la(u_r, u_wc);
                u_cwd <= std_logic_vector(u_wy) & std_logic_vector(u_wu) & std_logic_vector(u_wv);
                u_wc  <= u_wc + 1;
            end if;

            -- the wide light's row
            if k_le = '1' or s_fld = '1' then
                u_wq <= '1';
                u_wl <= s_fld;
            end if;
            v_w := k_d + 96;
            if v_w(13) = '1' and v_w(12 downto 9) /= "0000" then
                u_wr <= to_unsigned(33, 6);
            else
                u_wr <= v_w(13 downto 8);
            end if;
            u_wt <= u_wt(1 downto 0) & '0';
            if u_wp = '0' then
                if u_wq = '1' and u_win = '1' and u_t = "00000000" and u_cwe = '0' and (u_st = '0' or u_ph = 0) then
                    u_wp <= '1';
                    u_wq <= '0';
                    u_wx <= (others => '0');
                    u_w2 <= (others => '0');
                end if;
            else
                u_wt(0) <= '1';
                u_wx    <= u_wx + 1;
                if u_wx = s_lc then
                    u_wp <= '0';
                end if;
            end if;
            e_wq  <= unsigned(s_saq(10 downto 0));
            u_wwe <= '0';
            v_e := signed(std_logic_vector'('0' & r_cw(15 downto 10) & "00000")) - f_s(e_wq);
            case k_dl is
                when "001000" => v_f := shift_right(v_e, 4);
                when "011110" | "100100" => v_f := shift_right(v_e, 2);
                when others   => v_f := shift_right(v_e, 3);
            end case;
            if u_wl = '1' then
                v_f := v_e;
            end if;
            v_f := f_s(e_wq) + v_f;
            if u_wt(2) = '1' then
                u_wwe <= '1';
                u_wwa <= u_w2;
                u_wwd <= unsigned(v_f(10 downto 0));
                u_w2  <= u_w2 + 1;
            end if;
        end if;
    end process;

    p_rcl : process(clk)
    begin
        if rising_edge(clk) then
            if u_cwe = '1' then
                r_cl(to_integer(u_cwa)) <= u_cwd;
            end if;
            s_clq <= r_cl(to_integer(s_cla));
        end if;
    end process;

    p_rsf : process(clk)
    begin
        if rising_edge(clk) then
            if u_wwe = '1' then
                r_sa(to_integer("00" & u_wwa)) <= "00000" & std_logic_vector(u_wwd);
            end if;
            s_saq <= r_sa(to_integer(s_sfa));
        end if;
    end process;

    -- the wide light at the pixel: its column's number (half a cell ahead, for what the easing lags), eased across; e_w at C_P + 2
    p_wid : process(clk)
        variable v_c : unsigned(11 downto 0);
        variable v_d : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            v_c := a_xc + 32;
            if u_wp = '1' then
                s_sfa <= "00" & u_wx;
            elsif v_c(11 downto 6) > s_lc then
                s_sfa <= "00" & s_lc;
            else
                s_sfa <= "00" & v_c(11 downto 6);
            end if;
            v_d := f_s(e_wq) - f_s(e_w);
            if s_vstep = "010" then
                v_d := shift_right(v_d, 4);
            else
                v_d := shift_right(v_d, 3);
            end if;
            v_d := f_s(e_w) + v_d;
            if p_av(C_P + 2) = '0' then
                e_w <= e_wq;
            else
                e_w <= unsigned(v_d(10 downto 0));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Which cell a pixel reads (address at C_P + 3, the cell in r_cw at C_P + 5): in the glass its pane's; on stone the cell of this row a sixth of a
    -- window nearer to the glass; on the floor the cell the processor's numbers point at. Outside the glass what was read is eased across (r_ey ..).
    ---------------------------------------------------------------------------
    p_rdr : process(clk)
        variable v_o  : signed(9 downto 0);
        variable v_c, v_r, v_rr, v_cc : unsigned(5 downto 0);
        variable v_en : std_logic;
        variable v_dy : signed(9 downto 0);
        variable v_dc : signed(8 downto 0);
    begin
        if rising_edge(clk) then
            -- C_P + 2: the pixel's place in the cells (a_xc, 6.6, four pixels ahead), moved
            v_o := n_co;
            r_cs <= resize(f_s(a_xc(11 downto 3)), 11) + resize(v_o, 11);
            -- C_P + 3
            if r_cs(10) = '1' then
                v_c := (others => '0');
            elsif r_cs(9) = '1' or unsigned(r_cs(8 downto 3)) > s_lc then
                v_c := s_lc;
            else
                v_c := unsigned(r_cs(8 downto 3));
            end if;
            v_r := n_row;
            if n_flr = '1' then
                v_r := n_rr;
            end if;
            v_en := '1';
            v_rr := u_wr;
            v_cc := u_wx;
            if p_av(C_P + 2) = '1' then
                if d_ng = '1' and n_flr = '0' then
                    v_rr := a_wr;
                    v_cc := a_wc;
                else
                    v_rr := v_r;
                    v_cc := v_c;
                end if;
            elsif u_t(0) = '1' then
                v_rr := u_r;
                v_cc := u_c;
            elsif u_wp = '0' then
                v_en := '0';
            end if;
            if v_en = '1' then
                s_cla <= f_la(v_rr, v_cc);
            end if;
            -- C_P + 5
            r_cw <= s_clq;
            -- C_P + 6: eased by an eighth a pixel
            if p_av(C_P + 6) = '0' then
                r_ey <= unsigned(r_cw(15 downto 10)) & "000";
                r_eu <= signed(r_cw(9 downto 5)) & "000";
                r_ev <= signed(r_cw(4 downto 0)) & "000";
            else
                v_dy := signed(std_logic_vector'('0' & r_cw(15 downto 10) & "000")) - f_s(r_ey);
                v_dy := f_s(r_ey) + shift_right(v_dy, 3);
                r_ey <= unsigned(v_dy(8 downto 0));
                v_dc := signed(std_logic_vector'(r_cw(9) & r_cw(9 downto 5) & "000")) - resize(r_eu, 9);
                r_eu <= resize(resize(r_eu, 9) + shift_right(v_dc, 3), 8);
                v_dc := signed(std_logic_vector'(r_cw(4) & r_cw(4 downto 0) & "000")) - resize(r_ev, 9);
                r_ev <= resize(resize(r_ev, 9) + shift_right(v_dc, 3), 8);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The live picture: light black = 0 at C_P + 1, [1 2 1] of three pixels at C_P + 3 (an end pixel is its own neighbour); colour x K6 at C_P + 5
    -- (Cb with the even pixels, Cr with the odd ones; h_pr = odd).
    ---------------------------------------------------------------------------
    s_kc <= to_unsigned(64, 7) - s_nc;

    p_liv : process(clk)
        variable v_a, v_b : unsigned(9 downto 0);
        variable v_s : unsigned(11 downto 0);
        variable v_c : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            s_l <= (l_y(9 downto 6) - 1) & l_y(5 downto 0);
            if l_y(9 downto 6) = 0 then
                s_l <= (others => '0');
            end if;
            l2_l <= s_l;
            l3_l <= l2_l;
            v_a := s_l;
            v_b := l3_l;
            if p_av(C_P + 1) = '0' then v_a := l2_l; end if;
            if p_av(C_P + 3) = '0' then v_b := l2_l; end if;
            v_s  := resize(v_a, 12) + resize(l2_l & '0', 12) + resize(v_b, 12) + 2;
            e_y3 <= v_s(11 downto 2);
            e_yl4 <= e_y3(9 downto 2);
            e_yl5 <= e_yl4;
            e_yl6 <= e_yl5;

            h_pa <= f_mul(signed(s_lcq(9 downto 1)), s_kc(2 downto 0));
            h_pb <= f_mul(signed(s_lcq(9 downto 1)), s_kc(6 downto 3));
            v_c  := resize(h_pa, 16) + shift_left(resize(h_pb, 16), 3);
            h_c  <= v_c(14 downto 6);
            h_pr <= h_pr(C_P + 16 downto C_P + 4) & s_lcq(0);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Panes. The picture is laid out in squares of the pane size (a_g: square and 1/65536 across, starting half a square in; down the processor counts:
    -- n_d = the line's place in its row of squares). Every square holds one point, somewhere inside it (r_pt: across, down, the pane's own brightness);
    -- a pixel belongs to the nearest of the four points around it, by larger + half the smaller of the two distances (1/128 square). Where the nearest
    -- wins by little, there is lead.
    --   a_jx, a_ay, a_at (0 .. 3): the four points at C_P - 2: (left, upper), (right, upper), (left, lower), (right, lower); a_ay = how far down, taken
    --   once when the point is fetched. A fetch (a_fs) reads the column after the right one ahead of time; entering a square moves everything left.
    --   C_P - 1 distances across, C_P the four distances, C_P + 1 the nearer of each pair, C_P + 2 nearest and second, C_P + 3 what the pane brings.
    ---------------------------------------------------------------------------
    p_rpt : process(clk)
    begin
        if rising_edge(clk) then
            s_ptq <= r_pt(to_integer(s_pta));
        end if;
    end process;

    a_s4  <= a_nw or a_nh(0) or a_nh(1) or a_nh(2);                       -- the points have moved left since this pixel was at C_P - 2
    a_wc  <= a_cb when a_s4 = '1' and a_wi(0) = '0' else
             a_c0 when (a_s4 xor a_wi(0)) = '1' else
             a_c1;
    a_wr  <= n_cr1 when a_wi(1) = '1' else n_cr0;
    a_wad <= f_la(a_wr, a_wc);

    p_pan : process(clk)
        variable v_g  : unsigned(23 downto 0);
        variable v_sh, v_pre : std_logic;
        variable v_c  : unsigned(9 downto 0);
        variable v_cc : unsigned(5 downto 0);
        variable v_f, v_d : signed(8 downto 0);
        variable v_ay : unsigned(7 downto 0);
        variable v_at : std_logic_vector(6 downto 0);
        variable v_fx : signed(8 downto 0);
        variable v_ax : unsigned(7 downto 0);
        variable v_e  : unsigned(8 downto 0);
        variable v_q  : signed(10 downto 0);
        variable v_p  : unsigned(9 downto 0);
        variable v_j  : natural range 0 to 1;
    begin
        if rising_edge(clk) then
            -- C_P - 2: the place in the squares and in the cells (a_xc: 6.6; it waits at the line's end until the last pixels have used it)
            v_g  := a_g + f_gs;
            v_sh := '0';
            v_pre := '0';
            if p_av(C_P - 2) = '0' then
                a_g <= x"FF8000";
                if p_av(C_P + 2) = '0' then
                    a_xc <= (others => '0');
                end if;
            else
                a_g  <= v_g;
                a_xc <= a_xc + s_vstep;
                if v_g(16) /= a_g(16) then
                    v_sh := '1';
                end if;
            end if;
            a_nw <= v_sh;
            a_nh <= a_nh(1 downto 0) & a_nw;

            -- a fetched point: how far down it is from this line (row 0: the upper squares, row 1: the lower ones), what the pane brings
            v_j := 0;
            if a_fs = 5 then
                v_j := 1;
            end if;
            if v_j = 1 then
                v_f := signed(std_logic_vector'("11" & std_logic_vector(n_d(14 downto 8))));
            else
                v_f := signed(std_logic_vector'("00" & std_logic_vector(n_d(14 downto 8))));
            end if;
            v_d := v_f - resize(signed(a_pw(9 downto 4)) & '0', 9);
            if v_d(8) = '1' then
                v_ay := unsigned(not std_logic_vector(v_d(7 downto 0)));
            else
                v_ay := unsigned(v_d(7 downto 0));
            end if;
            v_at := a_pw(3 downto 0) & a_pw(5 downto 4) & a_pw(10);

            case to_integer(a_fs) is
                when 0 =>
                    null;
                when 1 =>
                    s_pta <= a_fq + a_jb;
                    a_fs  <= "010";
                when 2 =>
                    s_pta <= s_pta + 73;
                    a_fs  <= "011";
                when 3 =>
                    a_pw  <= s_ptq;
                    a_fs  <= "100";
                when 4 =>
                    a_pw  <= s_ptq;
                    a_pjx(0) <= signed(a_pw(15 downto 10));
                    a_pay(0) <= v_ay;
                    a_pat(0) <= v_at;
                    a_fs  <= "101";
                when others =>
                    a_pjx(1) <= signed(a_pw(15 downto 10));
                    a_pay(1) <= v_ay;
                    a_pat(1) <= v_at;
                    a_fq  <= a_fq + 1;
                    a_fs  <= "000";
                    if a_pl /= 0 then                                     -- the line's first three columns
                        a_pl  <= a_pl - 1;
                        a_fs  <= "001";
                        v_pre := '1';
                    end if;
            end case;
            if v_sh = '1' then
                a_fs <= "001";
            end if;
            if n_ls = '1' then
                a_fs <= "001";
                a_pl <= "10";
                a_fq <= x"FF";
            end if;

            -- everything one square to the left; the right one's cell: a pane size further on
            v_c := resize(a_xc(11 downto 3), 10) + f_pzc;
            if v_c(9) = '1' or v_c(8 downto 3) > s_lc then
                v_cc := s_lc;
            else
                v_cc := v_c(8 downto 3);
            end if;
            if v_sh = '1' or v_pre = '1' then
                for j in 0 to 1 loop
                    a_bat(j)    <= a_at(2 * j);
                    a_jx(2 * j) <= a_jx(2 * j + 1);
                    a_ay(2 * j) <= a_ay(2 * j + 1);
                    a_at(2 * j) <= a_at(2 * j + 1);
                end loop;
                a_jx(1) <= a_pjx(0);
                a_ay(1) <= a_pay(0);
                a_at(1) <= a_pat(0);
                if v_sh = '1' then
                    a_jx(3) <= a_pjx(1);
                    a_ay(3) <= a_pay(1);
                    a_at(3) <= a_pat(1);
                else                                                      -- (at the line's start the lower one is being taken in this very clock)
                    a_jx(3) <= signed(a_pw(15 downto 10));
                    a_ay(3) <= v_ay;
                    a_at(3) <= v_at;
                end if;
                a_cb <= a_c0;
                a_c0 <= a_c1;
                if v_sh = '1' then
                    a_c1 <= v_cc;
                elsif a_pl = 2 then
                    a_c1 <= (others => '0');
                else
                    a_c1 <= "00000" & f_pzc(4);
                end if;
            end if;

            -- C_P - 1: across, from each point (1/128 square)
            for k in 0 to 3 loop
                if k mod 2 = 1 then
                    v_fx := signed(std_logic_vector'("11" & std_logic_vector(a_g(15 downto 9))));
                else
                    v_fx := signed(std_logic_vector'("00" & std_logic_vector(a_g(15 downto 9))));
                end if;
                a_dx(k)  <= v_fx - resize(a_jx(k) & '0', 9);
                a_ay1(k) <= a_ay(k);
            end loop;
            -- C_P: larger + half the smaller
            for k in 0 to 3 loop
                v_ax := unsigned(std_logic_vector(a_dx(k)(7 downto 0)) xor (7 downto 0 => a_dx(k)(8)));
                if v_ax >= a_ay1(k) then
                    v_e := resize(v_ax, 9) + a_ay1(k)(7 downto 1);
                else
                    v_e := resize(a_ay1(k), 9) + v_ax(7 downto 1);
                end if;
                a_e(k) <= v_e;
            end loop;
            -- C_P + 1: the nearer of each pair
            if a_e(1) < a_e(0) then
                a_m01 <= a_e(1); a_n01 <= a_e(0); a_i01 <= '1';
            else
                a_m01 <= a_e(0); a_n01 <= a_e(1); a_i01 <= '0';
            end if;
            if a_e(3) < a_e(2) then
                a_m23 <= a_e(3); a_n23 <= a_e(2); a_i23 <= '1';
            else
                a_m23 <= a_e(2); a_n23 <= a_e(3); a_i23 <= '0';
            end if;
            -- C_P + 2: the nearest of the four (a_wi) and the second
            if a_m23 < a_m01 then
                a_d1 <= a_m23;
                a_wi <= '1' & a_i23;
                if a_n23 < a_m01 then a_d2 <= a_n23; else a_d2 <= a_m01; end if;
            else
                a_d1 <= a_m01;
                a_wi <= '0' & a_i01;
                if a_n01 < a_m23 then a_d2 <= a_n01; else a_d2 <= a_m23; end if;
            end if;
            -- C_P + 3: the pane's brightness and jewel; by how much it won
            if a_s4 = '1' and a_wi(0) = '0' then
                if a_wi(1) = '1' then a_wat <= a_bat(1); else a_wat <= a_bat(0); end if;
            elsif a_s4 = '1' then
                if a_wi(1) = '1' then a_wat <= a_at(2); else a_wat <= a_at(0); end if;
            else
                a_wat <= a_at(to_integer(a_wi));
            end if;
            v_q := resize(f_s(a_d2), 11) - resize(f_s(a_d1), 11) - 2;
            if v_q(10) = '1' then
                a_q <= (others => '0');
            elsif v_q(9 downto 6) /= "0000" then
                a_q <= (others => '1');
            else
                a_q <= unsigned(v_q(5 downto 0));
            end if;
            -- C_P + 4: the lead, 0 (all lead) .. 15 (none)
            v_p := a_q * f_lr;
            if v_p(9 downto 7) /= "000" then
                a_l4 <= (others => '1');
            else
                a_l4 <= v_p(6 downto 3);
            end if;
            a_wa4 <= a_wat;
            -- C_P + 5: as a logarithm (Clear has no lead)
            a_ll <= f_ll(a_l4);
            if f_k5 = "11" then
                a_ll <= (others => '0');
            end if;
            a_jw5 <= a_wa4(2 downto 0);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The building. d_c = a pixel's place in its window (half units, 0 at the window's left end); from it the distance to the glass's edge, measured
    -- across (the processor gives the arch's half width n_ha and the distance below the sill n_dy for the line): d_d < 0 is glass. From the distance,
    -- out of one table (r_geo): the glass's soft edge d_al, the lit rim d_rv, the windows' light on the floor (d_m13), a pillar's one round shade
    -- (d_cq). Stone: blocks with a shade of their own, joints, a little grain. Floor: one grey, darker in a line at the wall's foot.
    -- What is light of its own (stone, rim, the floor's grey) goes on as d_add; everything else is a source x a gain (p_src, p_gan).
    ---------------------------------------------------------------------------
    p_rge : process(clk)
    begin
        if rising_edge(clk) then
            s_geq <= r_geo(to_integer(d_di));                             -- C_P + 3
        end if;
    end process;
    d_rv  <= unsigned(s_geq(3 downto 0));
    d_m13 <= unsigned(s_geq(7 downto 4));
    d_cq  <= unsigned(s_geq(14 downto 8));
    d_al  <= unsigned(s_geq(11 downto 8));

    p_geo : process(clk)
        variable v_c  : unsigned(11 downto 0);
        variable v_u, v_un : signed(11 downto 0);
        variable v_d  : signed(12 downto 0);
        variable v_n, v_t : signed(10 downto 0);
        variable v_s  : unsigned(5 downto 0);
        variable v_q  : unsigned(4 downto 0);
        variable v_i  : unsigned(5 downto 0);
        variable v_m, v_k : signed(5 downto 0);
        variable v_p  : unsigned(11 downto 0);
        variable v_r  : unsigned(9 downto 0);
        variable v_a  : unsigned(7 downto 0);
        variable v_b  : std_logic;
    begin
        if rising_edge(clk) then
            -- C_P: the place in a window
            v_c := resize(d_c, 12) + s_vstep;
            if p_av(C_P) = '0' then
                d_c <= (others => '0');
                if n_flr = '1' then
                    d_c <= unsigned(n_dy);
                end if;
                d_wrp <= '1';
            elsif v_c >= resize(f_w, 12) then
                d_c   <= resize(v_c - resize(f_w, 12), 11);
                d_wrp <= '1';
            else
                d_c   <= v_c(10 downto 0);
                d_wrp <= '0';
            end if;

            -- C_P + 1: from the window's middle (d_sg: left of it)
            v_u  := f_s(d_c) - resize(f_s(f_w(10 downto 1)), 12);
            v_un := -v_u;
            if v_u(11) = '1' then
                d_au <= unsigned(v_un(10 downto 0));
            else
                d_au <= unsigned(v_u(10 downto 0));
            end if;
            d_sg  <= v_u(11);
            d_wr1 <= d_wrp;

            -- C_P + 2: the distance; the mullion
            v_d := resize(f_s(d_au), 13) - resize(n_ha, 13);
            if n_flr = '0' and v_d < resize(n_dy, 13) then
                v_d := resize(n_dy, 13);
            end if;
            if s_sw(2) = '1' then
                v_d := to_signed(-100, 13);
            end if;
            if v_d(12) = '0' and (v_d(11 downto 8) /= "0000" or v_d(7 downto 6) = "11") then
                d_di <= to_unsigned(191, 8);                              -- 192 and more
            elsif v_d(12) = '1' and v_d(11 downto 6) /= "111111" then
                d_di <= to_unsigned(192, 8);                              -- below -64
            else
                d_di <= unsigned(v_d(7 downto 0));
            end if;
            d_ng <= v_d(12);
            d_m1 <= '0';
            if d_au < 16 then
                d_m1 <= '1';
            end if;

            -- C_P + 3: what follows from the distance comes out of the table (p_rge): soft edge d_al, floor light d_m13, rim d_rv, pillar shade d_cq
            if n_flr = '1' then
                d_rg(3) <= "10";
            elsif d_ng = '1' then
                d_rg(3) <= "00";
            else
                d_rg(3) <= "01";
            end if;
            d_mul <= d_m1 or n_bar;
            -- the blocks across (4.12), the grain
            if p_av(C_P + 3) = '0' then
                d_bx <= (others => '0');
                d_bx(11) <= n_bond;
            else
                d_bx <= d_bx + d_bs;
            end if;
            case s_vstep is
                when "010"  => d_bs <= to_unsigned(27, 6);
                when "011"  => d_bs <= to_unsigned(41, 6);
                when others => d_bs <= to_unsigned(55, 6);
            end case;
            if s_fld = '1' then
                r_lf <= x"ACE1";
            elsif p_av(C_P + 3) = '1' then
                r_lf <= r_lf(14 downto 0) & (r_lf(15) xor r_lf(13) xor r_lf(12) xor r_lf(10));
            end if;

            -- C_P + 4: a block's light
            v_b := n_jnt;
            if d_bx(11 downto 7) = "00000" then
                v_b := '1';
            end if;
            v_i := unsigned(std_logic_vector'(std_logic_vector(d_bx(15 downto 12)) & std_logic_vector(n_bh(1 downto 0)))) + (n_bh(3 downto 2) & n_bh(3 downto 2) & "01");
            if v_b = '1' then
                v_k := C_MK1(to_integer(f_mb));
            else
                v_k := C_MK0(to_integer(f_mb));
            end if;
            v_m := resize(f_bsh(v_i), 6) + signed(std_logic_vector'("0000" & r_lf(7) & r_lf(2)));
            v_m := v_m + v_k;
            if v_m(5) = '1' then
                d_m5 <= (others => '0');
            else
                d_m5 <= unsigned(v_m(4 downto 0));
            end if;
            d_cyl <= d_cq;
            d_rv4 <= d_rv;

            -- C_P + 5: stone, rim, the floor's grey
            v_p   := d_cyl * d_m5;
            d_st  <= v_p(11 downto 5);
            v_r   := d_rv4 * f_rim;
            d_rm  <= v_r(9 downto 3);
            v_a   := resize(f_fd, 8);
            if n_bar = '1' then
                v_a := v_a + f_fdl(5 downto 1);
            end if;
            d_fg  <= v_a(6 downto 0);

            -- C_P + 6: light of its own; then on to where everything is added
            v_a := resize(d_rm, 8);
            if d_rg(5) = "01" then
                v_a := v_a + d_st;
            end if;
            if d_rg(5)(1) = '1' then
                d_add(6) <= d_fg;
            elsif v_a(7) = '1' then
                d_add(6) <= (others => '1');
            else
                d_add(6) <= v_a(6 downto 0);
            end if;
            d_add(7 to 11) <= d_add(6 to 10);
            d_rg(4 to 9)   <= d_rg(3 to 8);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Tables read by the pixel
    ---------------------------------------------------------------------------
    s_pala <= f_k5(1) & e_mx(11 downto 5);

    p_rom : process(clk)
    begin
        if rising_edge(clk) then
            s_enq  <= r_en(to_integer(e_ena));
            s_expq <= r_exp(to_integer(e_g4));
            s_palq <= r_pal(to_integer(s_pala));
            s_t1q  <= r_t1(to_integer(e_yq(10 downto 3)));
            s_t2q  <= r_t2(to_integer(e_yq(10 downto 3)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- What a pixel shows before its gain (light e_ys: 219 = 1; colour e_cs: Cb on even pixels, Cr on odd ones, in twos of the input's counts), C_P + 9.
    -- Glass: the live pixel's light mixed 7 : 9 with its pane's cell (the cell's light and colour moved by the pane's jewel as K6 goes down), colour =
    -- the live one + 1.25 x the cell's; or K5's ramps by that light; or (Clear) the live pixel alone. Floor: the cell read for it, eased across, its
    -- colour doubled. (Stone has no source: its gain is 0, its light is its own.)
    ---------------------------------------------------------------------------
    e_mx <= resize(e_s & "000", 12) + unsigned(resize(e_d, 12));

    p_src : process(clk)
        variable v_ja, v_jb : unsigned(4 downto 0);
        variable v_jx, v_jy, v_j : signed(5 downto 0);
        variable v_y  : signed(9 downto 0);
        variable v_c  : signed(4 downto 0);
        variable v_c5 : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            -- C_P + 6: the pane's light and colour with its jewel
            if a_jw5(2) = '0' then                                        -- (one of the two colours gets half)
                v_ja := '0' & f_ja;
                v_jb := f_ja & '0';
            else
                v_ja := f_ja & '0';
                v_jb := '0' & f_ja;
            end if;
            if a_jw5(0) = '1' then v_jx := -f_s(v_ja); else v_jx := f_s(v_ja); end if;
            if a_jw5(1) = '1' then v_jy := -f_s(v_jb); else v_jy := f_s(v_jb); end if;
            v_y := signed(std_logic_vector'("00" & r_cw(15 downto 10) & "00")) - resize(v_jx, 10);
            if v_y(9) = '1' then
                e_p8 <= (others => '0');
            elsif v_y(8) = '1' then
                e_p8 <= (others => '1');
            else
                e_p8 <= unsigned(v_y(7 downto 0));
            end if;
            if h_pr(C_P + 5) = '1' then
                v_c := signed(r_cw(4 downto 0));
                v_j := v_jy;
            else
                v_c := signed(r_cw(9 downto 5));
                v_j := v_jx;
            end if;
            e_cj  <= resize(v_c & '0', 7) + resize(v_j, 7);
            if f_k5 = "11" then
                e_p8 <= e_yl5;
                e_cj <= (others => '0');
            end if;
            e_cl  <= h_c;
            -- C_P + 7
            e_s   <= resize(e_yl6, 9) + resize(e_p8, 9);
            e_d   <= f_s(e_p8) - f_s(e_yl6);
            v_c5  := shift_left(resize(e_cj, 10), 2) + resize(e_cj, 10);
            e_c1  <= resize(v_c5, 11) + resize(e_cl, 11);
            -- C_P + 8
            e_ysn <= e_mx(11 downto 4);
            if e_c1 > 255 then
                e_csn <= to_signed(255, 9);
            elsif e_c1 < -255 then
                e_csn <= to_signed(-255, 9);
            else
                e_csn <= e_c1(8 downto 0);
            end if;
            -- C_P + 9
            if d_rg(8) /= "00" then
                e_ys <= r_ey(8 downto 1);
                if h_pr(C_P + 8) = '1' then
                    e_cs <= r_ev & '0';
                else
                    e_cs <= r_eu & '0';
                end if;
            elsif f_k5(1) /= f_k5(0) then
                e_ys <= unsigned(s_palq(15 downto 10)) & "00";
                if h_pr(C_P + 8) = '1' then
                    e_cs <= signed(s_palq(4 downto 0)) & "0000";
                else
                    e_cs <= signed(s_palq(9 downto 5)) & "0000";
                end if;
            else
                e_ys <= e_ysn;
                e_cs <= e_csn;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The gain: everything that multiplies a pixel, added up as logarithms (32 = twice), through one table (r_exp: 204 = 1), there at C_P + 9 (64 = 1).
    -- Glass: enamel (the pixel's light against the wide light, r_en), the pane's own brightness, grain, the bars, the soft edge, the lead, the field's
    -- gain. Stone: none. Floor: the windows lying on it.
    ---------------------------------------------------------------------------
    p_gan : process(clk)
        variable v_d : signed(12 downto 0);
        variable v_a : signed(10 downto 0);
        variable v_b, v_c : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            -- C_P + 4: where the enamel's table is read; the parts that are there
            v_d := resize(f_s(e_y3), 13) - resize(f_s(e_w(10 downto 1)), 13) + 256;
            if v_d(12) = '1' then
                e_ena <= (others => '0');
            elsif v_d(11 downto 9) /= "000" then
                e_ena <= (others => '1');
            else
                e_ena <= unsigned(v_d(8 downto 1));
            end if;
            v_a := resize(f_s(unsigned(a_wat(6 downto 3))), 11) + signed(std_logic_vector'("00000000" & r_lf(9) & r_lf(4) & r_lf(0))) - 15;
            if d_mul = '1' then
                v_a := v_a - 106;
            end if;
            e_ga <= v_a;
            if d_rg(3) = "00" then
                v_b := resize(f_al(d_al), 11);
                v_c := resize(f_s(f_gg), 11);
            else
                v_b := resize(f_ml(d_m13), 11);
                v_c := resize(f_s(f_gf), 11);
            end if;
            e_fa <= v_b + v_c;
            -- C_P + 5
            v_b := (others => '0');
            if d_rg(4) = "00" then
                v_b := e_ga;
            elsif n_bar = '1' then
                v_b := to_signed(-12, 11);
            end if;
            e_gb <= e_fa + v_b;
            -- C_P + 6: the lead; the enamel out of its table
            e_gs <= e_gb;
            if d_rg(5) = "00" then
                e_gs <= e_gb + resize(a_ll, 11);
            end if;
            e_ren <= signed(s_enq(8 downto 0));
            -- C_P + 7
            v_a := e_gs;
            if d_rg(6) = "00" then
                v_a := e_gs + resize(e_ren, 11);
            end if;
            if v_a(10) = '1' or d_rg(6) = "01" then
                e_g4 <= (others => '0');
            elsif v_a(9 downto 8) /= "00" then
                e_g4 <= (others => '1');
            else
                e_g4 <= unsigned(v_a(7 downto 0));
            end if;
            -- C_P + 9
            e_g8 <= unsigned(s_expq(7 downto 0));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Source x gain (two stages), + light of its own + the shafts; grey, negative; the end curve: light through 1 - exp(-1.5 y) (r_t1: the curve and
    -- its step), colour times a mean of that curve's slope and chord (r_t2). Light (438 = 1) and colour (in fours of the input's counts) before the
    -- curve: e_yq, e_cq at C_P + 13. Then Cb and Cr are put back side by side: a pair of pixels shares them.
    ---------------------------------------------------------------------------
    p_mix : process(clk)
        variable v_y  : unsigned(15 downto 0);
        variable v_c  : signed(17 downto 0);
        variable v_t  : signed(13 downto 0);
        variable v_n  : signed(12 downto 0);
        variable v_s  : unsigned(8 downto 0);
        variable v_o  : unsigned(10 downto 0);
        variable v_p  : signed(17 downto 0);
    begin
        if rising_edge(clk) then
            -- C_P + 10
            e_ya <= e_ys * e_g8(3 downto 0);
            e_yb <= e_ys * e_g8(7 downto 4);
            e_ca <= f_mul(e_cs, e_g8(3 downto 0));
            e_cb <= f_mul(e_cs, e_g8(7 downto 4));
            -- C_P + 11
            v_y  := resize(e_ya, 16) + (e_yb & "0000");
            e_yo <= v_y(15 downto 5);
            v_c  := resize(e_ca, 18) + shift_left(resize(e_cb, 18), 4);
            e_co <= v_c(16 downto 7);
            -- C_P + 12
            e_yt <= resize(e_yo, 13) + resize(d_add(11), 13) + resize(b_sy, 13);
            e_ct <= resize(e_co, 12) + resize(b_sc, 12);
            -- C_P + 13: S10 negative, S8 grey; held in range
            v_t := f_s(e_yt);
            if s_sw(3) = '1' then
                v_t := to_signed(438, 14) - v_t;
            end if;
            if v_t(13) = '1' then
                e_yq <= (others => '0');
            elsif v_t(12 downto 11) /= "00" then
                e_yq <= (others => '1');
            else
                e_yq <= unsigned(v_t(10 downto 0));
            end if;
            v_n := resize(e_ct, 13);
            if s_sw(3) = '1' then
                v_n := -v_n;
            end if;
            if s_sw(1) = '1' then
                e_cq <= (others => '0');
            elsif v_n > 511 then
                e_cq <= to_signed(511, 10);
            elsif v_n < -511 then
                e_cq <= to_signed(-511, 10);
            else
                e_cq <= v_n(9 downto 0);
            end if;
            -- C_P + 14: the tables are read (p_rom)
            e_fr14 <= e_yq(2 downto 0);
            e_c14  <= e_cq;
            -- C_P + 15
            e_tf   <= unsigned(s_t1q(15 downto 6));
            e_td   <= unsigned(s_t1q(5 downto 0));
            e_tg   <= unsigned(s_t2q(5 downto 0));
            e_fr15 <= e_fr14;
            e_c15  <= e_c14;
            -- C_P + 16
            v_s    := e_td * e_fr15;
            v_o    := resize(e_tf, 11) + v_s(8 downto 3);
            if v_o(10) = '1' then
                e_yp <= (others => '1');
            else
                e_yp <= v_o(9 downto 0);
            end if;
            e_pa   <= f_mul(e_c15, e_tg(2 downto 0));
            e_pb   <= f_mul(e_c15, e_tg(5 downto 3));
            -- C_P + 17
            v_p    := resize(e_pa, 18) + shift_left(resize(e_pb, 18), 3);
            v_p    := shift_right(v_p, 3);
            if v_p > 440 then
                e_cp <= to_signed(440, 10);
            elsif v_p < -440 then
                e_cp <= to_signed(-440, 10);
            else
                e_cp <= v_p(9 downto 0);
            end if;
            e_y17  <= e_yp;
            -- C_P + 18: Cb waits for its Cr
            if h_pr(C_P + 17) = '0' then
                e_hu <= e_cp;
            else
                s_eu <= e_hu;
                s_ev <= e_cp;
            end if;
            e_y18  <= e_y17;
            -- C_P + 19 = C_E
            s_ey   <= e_y18;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Shafts of light in the dusty air. One row of beams: 128 cells of 16 units across, sheared with the sun's angle (the processor gives the lean for
    -- every line, n_s), so that a cell stays one beam all the way down. A beam is a whole number of 14 bits for light (r_sy) and sign + 14 bits for Cb
    -- and Cr (r_su, r_sv). Every line each beam the line crosses is renewed in place (p_shm):
    --   on a share of the lines (units a line / 4; one line in four at 1080p) it loses 3/512 of itself, the part below one rounded at random;
    --   on a smaller share (f_gd of 256: the dust's strength from K3, P12 and Shafts Only, worked out by the processor) it takes on the cell of the
    --   pane under its left end, where that is glass. No multiplier and no table of powers: the strength is how often the glass is taken.
    -- Which lines: a count of lines + the beam's number, read backwards (so they are spread evenly, and differently from beam to beam).
    -- The beams beyond the picture are emptied but for the nearest on either side (see below), and at a field's start all of them. A pixel reads the cells it enters (p_shr): the top 10 bits, times
    -- the cloud there (7 bits, 40 = 1: 1 + .25 x three slow waves + the beam's streak of -.25, 0 or +.25), and goes in 8 steps from cell to cell across.
    --   b_tk: the clocks of a fetch, 0 .. 15, begun when a pixel enters a cell at stage 26 (two more before the line's first pixel).
    --   A pixel is between its two beams at C_P + 9 .. 11.
    ---------------------------------------------------------------------------
    s_sha <= '0' & b_fi when b_tk(0) = '1' else '0' & j_k;

    p_rsh : process(clk)
    begin
        if rising_edge(clk) then
            if s_swe(0) = '1' then
                r_sy(to_integer(s_swa)) <= s_swd;
            end if;
            if s_swe(1) = '1' then
                r_su(to_integer(s_swa)) <= s_swd;
            end if;
            if s_swe(2) = '1' then
                r_sv(to_integer(s_swa)) <= s_swd;
            end if;
            s_syq <= r_sy(to_integer(s_sha));
            s_suq <= r_su(to_integer(s_sha));
            s_svq <= r_sv(to_integer(s_sha));
            s_wvq <= r_wv(to_integer(b_p));
        end if;
    end process;

    p_shr : process(clk)
        variable v_ph : unsigned(5 downto 0);
        variable v_go : std_logic;
        variable v_s  : unsigned(5 downto 0);
        variable v_w  : unsigned(7 downto 0);
        variable v_n8 : std_logic;
        variable v_a9 : unsigned(8 downto 0);
        variable v_m  : unsigned(10 downto 0);
        variable v_o  : unsigned(12 downto 0);
        variable v_c  : unsigned(8 downto 0);
        variable v_n  : signed(9 downto 0);
        variable v_dc : signed(10 downto 0);
        variable v_y  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- stage 26: the pixel's place in the beams (b_c: cell, b_ph: half units in it)
            v_go := '0';
            v_ph := ('0' & b_ph) + s_vstep;
            if s_av(26) = '0' then
                b_c  <= n_s(11 downto 5);
                b_ph <= n_s(4 downto 0);
            else
                b_ph <= v_ph(4 downto 0);
                if v_ph(5) = '1' then
                    b_c  <= b_c + 1;
                    b_fi <= b_c + 2;
                    v_go := s_av(25);
                end if;
            end if;
            if s_av(10) = '1' and s_av(11) = '0' then                     -- before the line: its first cell, then the one after
                b_fi <= n_s(11 downto 5);
                v_go := '1';
            end if;
            if s_av(18) = '1' and s_av(19) = '0' then
                b_fi <= n_s(11 downto 5) + 1;
                v_go := '1';
            end if;
            b_tk <= b_tk(14 downto 0) & v_go;

            -- the fetched cell (clock 1: it is there): the top 10 bits of light, 8 of colour
            if b_tk(1) = '1' then
                b_ay <= unsigned(s_syq(13 downto 4));
                b_au <= unsigned(s_suq(11 downto 4));
                b_av <= unsigned(s_svq(11 downto 4));
                b_gu <= s_suq(15);
                b_gv <= s_svq(15);
            elsif b_tk(6) = '1' or b_tk(7) = '1' then                     -- (after the light Cb, then Cr go to the multiplier)
                b_ay <= "00" & b_au;
                b_au <= b_av;
            end if;

            -- the cloud there: 128 (96 or 160 by the beam's streak) + three waves of +-31 made of parabolas (the table r_wv by the phase b_p, there two
            -- clocks after the phase was set); x 5 / 16 = the factor, 40 = 1
            if b_tk(0) = '1' then
                b_p <= n_b1 + (b_fi(4 downto 0) & "000");
            end if;
            if b_tk(1) = '1' then
                b_p <= n_b2 - (b_fi(4 downto 0) & "000") - (b_fi(5 downto 0) & "00");
            end if;
            if b_tk(2) = '1' then
                b_p <= n_b3 + (b_fi(3 downto 0) & "0000") + (b_fi & '0');
            end if;
            if b_tk(0) = '1' then
                case f_ray(b_fi(6 downto 1)) is
                    when "00"   => b_sum <= to_unsigned(96, 8);
                    when "11"   => b_sum <= to_unsigned(160, 8);
                    when others => b_sum <= to_unsigned(128, 8);
                end case;
            elsif b_tk(2) = '1' or b_tk(3) = '1' or b_tk(4) = '1' then
                b_sum <= b_sum + unsigned(s_wvq(7 downto 0));
            end if;
            v_m := resize(b_sum, 11) + resize(b_sum & "00", 11);
            if b_tk(5) = '1' then
                b_dg <= v_m(10 downto 4);
            end if;

            -- x the cloud: light (in b_ay during clock 6), Cb (7), Cr (8) through one multiplier (two clocks); light 438 = 1, colour 224 = 1
            if b_tk(7) = '1' then
                b_hu <= b_gu;
                b_hv <= b_gv;
            end if;
            b_m1 <= b_ay * b_dg(3 downto 0);
            b_m2 <= b_ay * b_dg(6 downto 4);
            b_mr <= resize(b_m1, 17) + (b_m2 & "0000");
            v_o := b_mr(16 downto 4);
            if v_o(12 downto 9) /= "0000" then
                v_c := (others => '1');
            else
                v_c := v_o(8 downto 0);
            end if;
            v_n := f_s(v_c);
            if (b_tk(9) = '1' and b_hu = '1') or (b_tk(10) = '1' and b_hv = '1') then
                v_n := -v_n;
            end if;
            if b_tk(8) = '1' then
                if v_o(12 downto 10) /= "000" then
                    b_ny <= (others => '1');
                else
                    b_ny <= v_o(9 downto 0);
                end if;
            end if;
            if b_tk(9) = '1' then
                b_nu <= v_n;
            end if;
            if b_tk(10) = '1' then
                b_nv <= v_n;
            end if;
            -- the pixel that began the fetch is now at C_P + 9: its cell's two beams, and their difference
            if b_tk(15) = '1' then
                b_qay <= b_qby;
                b_qby <= b_ny;
                b_ddy <= f_s(b_ny) - f_s(b_qby);
                b_qau <= b_qbu;
                b_qbu <= b_nu;
                b_ddu <= resize(b_nu, 11) - resize(b_qbu, 11);
                b_qav <= b_qbv;
                b_qbv <= b_nv;
                b_ddv <= resize(b_nv, 11) - resize(b_qbv, 11);
            end if;

            -- C_P + 9: the pixel's place between its two beams; C_P + 10, 11: across in eighths (colour: Cb on even pixels, Cr on odd ones)
            if p_av(C_P + 9) = '0' then
                b_fx <= n_s(4 downto 0);
            else
                b_fx <= b_fx + s_vstep;
            end if;
            b_la  <= f_mul(b_ddy, b_fx(4 downto 2));
            b_qy1 <= b_qay;
            if h_pr(C_P + 9) = '1' then
                v_dc  := b_ddv;
                b_qc1 <= b_qav;
            else
                v_dc  := b_ddu;
                b_qc1 <= b_qau;
            end if;
            b_lc  <= f_mul(v_dc, b_fx(4 downto 2));
            v_y   := resize(f_s(b_qy1), 12) + resize(b_la(13 downto 3), 12);
            b_sy  <= unsigned(v_y(9 downto 0));
            v_y   := resize(b_qc1, 12) + resize(b_lc(13 downto 3), 12);
            b_sc  <= v_y(9 downto 0);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The row of beams is renewed. The pixel whose cell word is in r_cw (C_P + 5) enters a beam's cell (j_ev). The beam's numbers are read as soon as
    -- the reader does not use the port, then light, Cb, Cr go through one after the other (j_g: 0 the numbers are there and the line's two shares are
    -- known, 1 .. 3 the fading, 2 .. 4 the glass added and the number written).
    ---------------------------------------------------------------------------
    p_shm : process(clk)
        variable v_ph : unsigned(5 downto 0);
        variable v_ev : std_logic;
        variable v_k  : unsigned(7 downto 0);
        variable v_a  : unsigned(13 downto 0);
        variable v_3  : unsigned(15 downto 0);
        variable v_r  : unsigned(9 downto 0);
        variable v_dd : unsigned(13 downto 0);
        variable v_cc : std_logic;
        variable v_e  : unsigned(14 downto 0);
        variable v_x  : unsigned(14 downto 0);
        variable v_f  : unsigned(15 downto 0);
        variable v_t  : unsigned(14 downto 0);
        variable v_g, v_sg, v_sb, v_z, v_inc : std_logic;
    begin
        if rising_edge(clk) then
            if s_fld = '1' then
                j_ln <= (others => '0');
            elsif n_ls = '1' then
                j_ln <= j_ln + 1;
            end if;

            -- C_P + 5: the place in the beams
            v_ev := '0';
            v_ph := ('0' & j_ph) + s_vstep;
            if p_av(C_P + 5) = '0' then
                j_c  <= n_s(11 downto 5);
                j_ph <= n_s(4 downto 0);
                v_ev := '1';
            else
                j_ph <= v_ph(4 downto 0);
                if v_ph(5) = '1' then
                    j_c  <= j_c + 1;
                    v_ev := '1';
                end if;
            end if;
            -- The line's first pixel begins no renewal: its beam may be a pixel wide, and a second renewal begun a clock or two after the first
            -- wrote the first beam's numbers into the second (on stone, where no glass feeds it, every beam went dark as it came to the left
            -- edge, one after the other). What the first pixel shows is kept (j_x0) and its beam is renewed after the line (j_e1, below).
            j_ev <= v_ev and p_av(C_P + 4) and p_av(C_P + 5);
            j_e0 <= p_av(C_P + 4) and not p_av(C_P + 5);
            j_ew <= v_ev;
            if j_e0 = '1' then
                j_x0 <= (others => '0');
                if d_rg(5) = "00" then
                    j_x0 <= r_cw;
                end if;
            end if;

            -- what the beam may take on (j_x: the pane's cell, nothing off the glass), its own count of lines
            if j_ev = '1' or j_e1 = '1' then
                j_k  <= j_c;
                j_kr <= j_ln + j_c;
                j_rq <= '1';
                j_x  <= (others => '0');
                if j_e1 = '1' then
                    j_x <= j_x0;
                elsif d_rg(5) = "00" then
                    j_x <= r_cw;
                end if;
            end if;
            j_g <= j_g(3 downto 0) & '0';
            if j_rq = '1' and b_tk(0) = '0' then
                j_rq   <= '0';
                j_g(0) <= '1';
            end if;
            for i in 0 to 7 loop
                v_k(i) := j_kr(7 - i);
            end loop;
            j_sb <= j_sa;
            if j_g(1) = '1' or j_g(2) = '1' then                          -- light first, then Cb, then Cr stand in j_ay (j_sa: its sign)
                j_ay <= j_au(13 downto 0);
                j_sa <= j_au(15);
                j_au <= j_av;
            end if;
            if j_g(0) = '1' then
                j_ay <= s_syq(13 downto 0);
                j_sa <= '0';
                j_au <= s_suq;
                j_av <= s_svq;
                j_gp <= '0';
                if ('0' & v_k) < (k_dl & "000") then
                    j_gp <= '1';
                end if;
                if v_k >= f_gd then
                    j_x <= (others => '0');
                end if;
                if j_cp = '1' then                                        -- (a copy: as it is, to the beam j_sk)
                    j_gp <= '0';
                    j_x  <= (others => '0');
                    j_k  <= j_sk;
                    j_cp <= '0';
                end if;
            end if;

            -- the fading: a - (3 a + a random number below 512) / 512, on the lines of its share
            v_a  := unsigned(j_ay);
            v_3  := resize(v_a, 16) + resize(v_a & '0', 16);
            v_r  := ('0' & v_3(8 downto 0)) + ('0' & unsigned(r_lf(8 downto 0)));
            v_dd := (others => '0');
            v_cc := '0';
            if j_gp = '1' then
                v_dd := resize(v_3(15 downto 9), 14);
                v_cc := v_r(9);
            end if;
            v_e  := (v_a & '1') + ((not v_dd) & (not v_cc));
            j_t  <= v_e(14 downto 1);

            -- + the glass (colour: the sizes add where the signs agree or nothing is left; a size that would go below nothing is nothing, of the new sign)
            v_x := (others => '0');
            v_g := j_sb;                                                  -- (the sign of the number that was in j_ay a clock ago)
            if j_g(2) = '1' then
                v_x(5 downto 0) := unsigned(j_x(15 downto 10));
                v_sg := '0';
            elsif j_g(3) = '1' then
                v_sg := j_x(9);
                if j_x(9) = '1' then v_x(4 downto 0) := resize(unsigned(not j_x(8 downto 5)), 5) + 1; else v_x(3 downto 0) := unsigned(j_x(8 downto 5)); end if;
            else
                v_sg := j_x(4);
                if j_x(4) = '1' then v_x(4 downto 0) := resize(unsigned(not j_x(3 downto 0)), 5) + 1; else v_x(3 downto 0) := unsigned(j_x(3 downto 0)); end if;
            end if;
            v_z := '0';
            if j_t = 0 then
                v_z := '1';
            end if;
            v_sb := (v_sg xor v_g) and not v_z;
            v_f  := ('0' & j_t & '1') + ((v_x xor (14 downto 0 => v_sb)) & v_sb);
            v_t  := v_f(15 downto 1);
            if v_sb = '1' and v_t(14) = '1' then
                v_t := (others => '0');
                v_g := v_sg;
            end if;
            if v_z = '1' then
                v_g := v_sg;
            end if;

            s_swe <= "000";
            if j_g(2) = '1' or j_g(3) = '1' or j_g(4) = '1' then
                s_swa <= '0' & j_k;
                s_swd <= "00" & std_logic_vector(v_t(13 downto 0));
                if j_g(2) = '0' then
                    s_swd(15) <= v_g;
                end if;
                s_swe <= j_g(4) & j_g(3) & j_g(2);
            end if;

            -- After a line's last pixel, each step once the renewal before it is through (j_st, 8 clocks apart):
            --   0 the first beam beyond the right end becomes a copy of the last one inside (a renewal that reads one beam and writes the next:
            --     j_cp, no fading, no glass);
            --   1 the beams further out are emptied, up to the last but one before the left end;
            --   2 the line's first beam is renewed (j_e1), then the one before it becomes a copy of it.
            -- So the pixels of the picture's last cell stand between two beams alike, and a beam that leans into the picture arrives with the
            -- light of the edge, not empty: the glass goes on beyond the picture as its outermost column. (Emptied to the edge, the picture's last
            -- 16 units went dark in a wedge, and with the sun nearly straight a dark strip stood at the side the light comes from.)
            if p_av(C_P + 5) = '0' and p_av(C_P + 6) = '1' then
                j_wt <= '1';
                j_st <= "00";
                j_sd <= to_unsigned(7, 4);
                j_sk <= j_c;
                if j_ew = '0' then
                    j_sk <= j_c + 1;
                end if;
            end if;
            v_inc := '0';
            j_e1  <= '0';
            if s_fld = '1' then
                j_sw  <= '1';
                j_all <= '1';
                j_wt  <= '0';
                j_sk  <= (others => '0');
            elsif j_sw = '1' then
                s_swa <= '0' & j_sk;
                s_swd <= (others => '0');
                s_swe <= "111";
                v_inc := '1';
                if j_all = '1' then
                    if j_sk = 127 then
                        j_sw <= '0';
                    end if;
                elsif j_sk = n_s(11 downto 5) - 2 then
                    j_sw <= '0';
                    j_e1 <= '1';
                    j_wt <= '1';
                    j_sd <= to_unsigned(7, 4);
                end if;
            elsif j_wt = '1' then
                j_sd <= j_sd - 1;
                if j_sd = 0 then
                    if j_st = "00" then                                   -- (j_k is still the last beam inside, j_sk the next)
                        j_st <= "01";
                        j_sd <= to_unsigned(7, 4);
                        j_rq <= '1';
                        j_cp <= '1';
                    elsif j_st = "01" then
                        j_st  <= "10";
                        j_wt  <= '0';
                        j_all <= '0';
                        if j_sk /= n_s(11 downto 5) - 2 then
                            v_inc := '1';
                            j_sw  <= '1';
                        end if;
                    else                                                  -- (j_k is the line's first beam, j_sk the one before it)
                        j_wt <= '0';
                        j_rq <= '1';
                        j_cp <= '1';
                    end if;
                end if;
            end if;
            if v_inc = '1' then
                j_sk <= j_sk + 1;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The processor. Four clocks an instruction: address of the instruction, instruction, address of the number, number; it is used in the first
    -- clock of the next one, which waits while a multiplication (32 or 30) or a shift (2 a place) runs. It starts over at every field start, works out
    -- the field's numbers, and then goes round "lw" once a line: c_ld says that a line has begun and the numbers of the next one are wanted.
    -- Memory: 1024 words, the program below 512, the numbers above (an instruction names one with 9 bits).
    ---------------------------------------------------------------------------
    p_rpm : process(clk)
    begin
        if rising_edge(clk) then
            if c_we = '1' then
                r_pm(to_integer('1' & c_ad)) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_pmq <= r_pm(to_integer(c_ra));
        end if;
    end process;

    c_ad(8 downto 5) <= unsigned(c_ir(8 downto 5));
    c_ad(4 downto 2) <= unsigned(c_ir(4 downto 2) or (c_xr(4 downto 2) and (4 downto 2 => c_ir(11) and c_ir(10))));
    c_ad(1) <= c_ir(1) or (c_ir(11) and c_xr(1));
    c_ad(0) <= c_ir(0) or (c_ir(10) and c_xr(0));
    c_ng    <= c_ir(13) and not c_ir(15) and not c_ir(14);                -- sub
    c_ra    <= ('1' & c_ad) when c_ph(1) = '1' else c_pc;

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
                when 8      => c_in <= c_ld & "000000000000000";
                when 9      => c_in <= "00000000000000" & s_sw(2) & s_sw(0);
                when 10     => c_in <= s_sw(2) & "0000000000000" & s_vc;
                when 11     => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 12     => c_in <= '0' & std_logic_vector(k_dl) & "000000000";
                when 13     => c_in <= "00" & std_logic_vector(s_vstep) & "00000000000";
                when others => c_in <= (others => '0');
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
                            c_pc <= unsigned(c_ir(9 downto 0));                   -- jmp, jn, jp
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
    w_x  <= c_ow and c_ir(8) and c_ir(4);
    w_fc <= c_ow and c_ir(8) and c_ir(3);
    w_sh <= c_ow and c_ir(8) and c_ir(2);
    w_gs <= c_ow and c_ir(8) and c_ir(1);
    w_w  <= c_ow and c_ir(8) and c_ir(0);
    w_oa <= c_ow and c_ir(7) and c_ir(3);
    w_ob <= c_ow and c_ir(7) and c_ir(2);
    w_oc <= c_ow and c_ir(7) and c_ir(1);
    w_oo <= c_ow and c_ir(7) and c_ir(0);
    w_od <= c_ow and c_ir(6) and c_ir(4);
    w_oe <= c_ow and c_ir(6) and c_ir(3);
    w_os <= c_ow and c_ir(6) and c_ir(2);
    w_og <= c_ow and c_ir(6) and c_ir(1);
    w_oh <= c_ow and c_ir(6) and c_ir(0);
    w_oi <= c_ow and c_ir(5) and c_ir(4);
    w_of <= c_ow and c_ir(5) and c_ir(3);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x  = '1' then c_xr  <= std_logic_vector(c_a(4 downto 0)); end if;
            if w_fc = '1' then s_fc  <= unsigned(c_a(12 downto 0)); end if;
            if w_sh = '1' then f_sh  <= f_sh(87 downto 0) & std_logic_vector(c_a(7 downto 0)); end if;
            if w_gs = '1' then f_gs  <= unsigned(c_a(15 downto 0)); end if;
            if w_w  = '1' then f_w   <= unsigned(c_a(15 downto 5)); end if;
            if w_oa = '1' then nx_ha <= c_a(15 downto 5); end if;
            if w_ob = '1' then nx_dy <= c_a(15 downto 5); end if;
            if w_oc = '1' then nx_rr <= unsigned(c_a(15 downto 10)); end if;
            if w_oo = '1' then nx_co <= c_a(15 downto 6); end if;
            if w_od = '1' then nx_d  <= unsigned(c_a(15 downto 0)); end if;
            if w_oe = '1' then nx_e  <= unsigned(c_a(15 downto 0)); end if;
            if w_os = '1' then nx_s  <= unsigned(c_a(15 downto 4)); end if;
            if w_og = '1' then nx_b1 <= unsigned(c_a(15 downto 8)); end if;
            if w_oh = '1' then nx_b2 <= unsigned(c_a(15 downto 8)); end if;
            if w_oi = '1' then nx_b3 <= unsigned(c_a(15 downto 8)); end if;
            if w_of = '1' then nx_fl <= c_a(5) & c_a(1) & c_a(0); end if;
            if s_fld = '1' or w_of = '1' then
                c_ld <= '0';
            elsif g_avid = '1' and s_av(5) = '0' then
                c_ld <= '1';
            end if;
        end if;
    end process;

    -- the chain of small numbers
    f_gd  <= unsigned(f_sh(7 downto 0));
    f_gf  <= unsigned(f_sh(15 downto 8));
    f_gg  <= unsigned(f_sh(23 downto 16));
    s_nc  <= unsigned(f_sh(30 downto 24));
    f_rim <= unsigned(f_sh(37 downto 32));
    f_fdl <= unsigned(f_sh(45 downto 40));
    f_fd  <= unsigned(f_sh(52 downto 48));
    f_mb  <= unsigned(f_sh(59 downto 56));
    f_pzc <= unsigned(f_sh(68 downto 64));
    f_ja  <= unsigned(f_sh(75 downto 72));
    f_lr  <= unsigned(f_sh(83 downto 80));
    f_k5  <= unsigned(f_sh(89 downto 88));

    ---------------------------------------------------------------------------
    -- Output: light as luma (the end curve's table ends at 703: white 767), [1 2 1] / 4, black / neutral outside the line
    ---------------------------------------------------------------------------
    p_out : process(clk)
        variable v_y  : unsigned(13 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_c  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- C_E + 1
            if p_av(C_E) = '1' then                                       -- (outside the line the last pixel stays)
                s_oy0 <= s_ey;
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
