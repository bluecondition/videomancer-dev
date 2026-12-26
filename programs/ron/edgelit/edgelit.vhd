-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Edgelit
-- Author:              czartroniks
--
-- The picture cut into four to eight clear acrylic sheets, one for each tone, lit so that only the cut edges glow. The sheets can be pulled
-- apart; then they slide over each other in depth.
--
-- A smooth map of the scene (80 x 45 cells of 12 bits) is one field old. Each sheet reads it at a place of its own and has its line where the
-- map crosses the sheet's level. Eight readers take turns on one pipeline: sheet k is worked out at the pixels k, k + 8, k + 16 .. of the line.
-- What comes out is the distance to the line in pixels, (map - level) / slope; between two of those pixels it runs straight. So a pixel needs
-- only the least of eight distances and a table that turns it into line and glow, the same width on steep and on soft edges.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch (U / V swapped here: inside, U is Cb and V is Cr), source, field start s_fld
--   p_osc     the built-in picture for S11 = Osc: three smooth travelling waves; and the hills for K6 (s_hv)
--   p_rlv     a ring in block RAM carries picture, avid and syncs to the engine's last stages
--   p_cam     K6 on the live picture
--   p_cell    the cell clock, and the lines of a row of cells
--   p_rows    finished rows wait in a queue of five, then go into the map, a ring of 48 rows, so that no line mixes two fields.
--             A new cell moves half way from the old one, or an eighth if the change is small (camera noise)
--   p_cap     cells coming in: 8 x 8 samples each
--   p_pas     two passes a row of cells: smoothing down and across (S7), levels, camera strength
--   p_srv     counts the cells beyond a line, for the automatic levels
--   p_cpu     a tiny processor: at the start of a field knobs, levels, places and turning; then line by line the place of the sheets and a
--             piece of the tables. Its program is in this file, in the lines that start with "--|"; the table r_pm below them is made from
--             those lines. p_reg = what it hands out, p_tab = the tables of line, glow and tint it fills
--   p_turn, p_place, p_down, p_state, p_across, p_dist      one evaluation a clock, stages c0 .. c22
--   p_near    eight distances for every pixel, the least of them, its place in the tables
--   p_fill    wide glow and tint of all sheets, laid over each other from the back to the front, every 8 pixels; straight ramps between
--   p_etch    the slanted hatching inside the sheets
--   p_own     the scene's own colour (light 3)
--   p_pix     a pixel: line, glow, tint, hatching, live picture (S9)
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it. "cN" = N clocks after a sheet's turn begins; pixel x of sheet x mod 8
-- is at c0 in clock x + 39 of the line, so c22 is t61, and a turn later (t69) the straight pieces between two of its pixels begin.
--
--   c1 place   c2 c3 mirrored back in at the edges   c4 addresses   c5 map   c6 three rows of a column   c7 .. c11 the spline down
--   c12 .. c16 the spline across   c17 value less level, slope   c18 one over it   c19 .. c22 distance, quarters of a pixel
--   c23 tables of glow and tint   c24 their sums   t69 distance here   t70 its size   t71 t72 least of eight   t73 address   t74 tables of the line
--   t75 .. t80 the pixel            C_P (78)  l_y, l3_c = the live picture            C_E (80)  s_ey, s_eu, s_ev            C_E + 4 = data_out
--
-- Lengths are in pixels of a picture of 1080 lines, whatever the input.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture edgelit of program_top is

    constant C_P   : natural := 78;            -- the stage of l_y, l3_c
    constant C_E   : natural := 80;            -- the engine's last stage
    constant C_LAT : natural := C_E + 4;       -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)
    constant C_PMA : natural := 9;             -- the processor's memory: 2 ** C_PMA words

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

    -- places in a ring of 48: a + b, and a - 3
    function f_a3(a, b : unsigned(5 downto 0)) return unsigned is
        variable l : unsigned(4 downto 0);
        variable h : unsigned(2 downto 0);
    begin
        l := ('0' & a(3 downto 0)) + ('0' & b(3 downto 0));
        h := ('0' & a(5 downto 4)) + ('0' & b(5 downto 4)) + l(4 downto 4);
        if h >= 3 then h := h - 3; end if;
        return h(1 downto 0) & l(3 downto 0);
    end function;
    function f_m3(a : unsigned(5 downto 0)) return unsigned is
        variable l : unsigned(3 downto 0);
        variable h : unsigned(1 downto 0);
    begin
        l := a(3 downto 0) - 3;
        h := a(5 downto 4);
        if a(3 downto 0) < 3 then
            if h = 0 then h := "10"; else h := h - 1; end if;
        end if;
        return h & l;
    end function;

    -- the place of a cell in its bank of the map: 12 rows of 80; the last 16 columns lie behind row 11
    function f_ba(p : unsigned(3 downto 0); c : unsigned(6 downto 0)) return unsigned is
    begin
        if c(6) = '1' then
            return "11" & p & c(3 downto 0);
        end if;
        return p & c(5 downto 0);
    end function;

    -- a + x if a bit is set, else a (one LUT a bit, which a sum of gated numbers is not); widths as a
    function f_ad(a, x : signed; b : std_logic) return signed is
    begin
        if b = '1' then
            return a + resize(x, a'length);
        end if;
        return a;
    end function;
    -- a + x / 2 + x / 4 + x / 8 by three bits, one row of adders each
    function f_r3(a, x : signed; b : unsigned(2 downto 0)) return signed is
        variable v : signed(x'length - 1 downto 0);
    begin
        v := x;
        return f_ad(f_ad(f_ad(a, shift_right(v, 1), b(2)), shift_right(v, 2), b(1)), shift_right(v, 3), b(0));
    end function;

    -- one of four, in two LUTs a bit: the first gives a, b or passes the choice between c and d on
    function f_m4(s : unsigned(1 downto 0); a, b, c, d : std_logic_vector(11 downto 0)) return unsigned is
        variable x, r : unsigned(11 downto 0);
    begin
        for i in 0 to 11 loop
            if s(1) = '1' then x(i) := s(0); elsif s(0) = '1' then x(i) := b(i); else x(i) := a(i); end if;
            if s(1) = '0' then r(i) := x(i); elsif x(i) = '1' then r(i) := d(i); else r(i) := c(i); end if;
        end loop;
        return r;
    end function;

    -- e_k counts the eight sheets. Which sheet stands at stage cN, which pixel (mod 8) at stage tN
    function f_k(k : unsigned(2 downto 0); n : natural) return unsigned is
    begin
        return k - to_unsigned(n mod 8, 3);
    end function;
    function f_x(k : unsigned(2 downto 0); n : natural) return unsigned is
    begin
        return k - to_unsigned((n + 1) mod 8, 3);
    end function;

    -- light on an edge by the way it faces: 16 directions (signs of the two slopes, down steeper than across, near the diagonal)
    function f_lean(d : std_logic_vector(3 downto 0)) return unsigned is
        type t_l is array (0 to 15) of natural range 0 to 7;
        constant c_l : t_l := (0, 0, 0, 0, 0, 2, 5, 3, 3, 1, 0, 0, 5, 6, 7, 7);
    begin
        return to_unsigned(c_l(to_integer(unsigned(d))), 3);
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_r32  is array (0 to 255)  of std_logic_vector(31 downto 0);
    type t_r48  is array (0 to 255)  of std_logic_vector(47 downto 0);
    type t_bank is array (0 to 1023) of std_logic_vector(11 downto 0);
    type t_tab  is array (0 to 511)  of std_logic_vector(7 downto 0);
    type t_pm   is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    -- 6 / G for a slope G (0 .. 255 in steps of 1, then 256 .. 2047 in steps of 8; never less than 8) = (1 + m / 8) / 2 / 2 ** e, as e & m
    function f_over return t_tab is
        variable r : t_tab;
        variable g, e, q : natural;
    begin
        for i in 0 to 511 loop
            if i < 256 then g := i; else g := (i - 256) * 8 + 4; end if;
            if g < 8 then g := 8; end if;
            e := 0;
            q := (3 * 32 * 16 + g / 2) / g;                                      -- 3 / g x 32 with 4 more bits
            while q < 124 and e < 7 loop
                e := e + 1;
                q := (3 * 32 * 16 * 2 ** e + g / 2) / g;
            end loop;
            q := (q + 8) / 16;
            if q < 8 then q := 8; elsif q > 15 then q := 15; end if;
            r(i) := "00" & std_logic_vector(to_unsigned(e, 3)) & std_logic_vector(to_unsigned(q - 8, 3));
        end loop;
        return r;
    end function;

    signal r_lv  : t_r32  := (others => (others => '0'));   -- the live picture, avid and syncs
    signal r_ca  : t_r16  := (others => (others => '0'));   -- a cell row's running sums; the two states of the steps down (f_th)
    signal r_cb  : t_r16  := (others => (others => '0'));   -- finished rows 4 and 5 of the queue; the row between the passes (f_th)
    signal r_qu  : t_r16  := (others => (others => '0'));   -- finished rows 1, 2 and 3 (f_th) of the queue
    signal r_m0, r_m1, r_m2, r_m3 : t_bank := (others => (others => '0'));   -- the map: a ring of 48 rows, row mod 4 = the bank
    -- 0 .. 7: a sheet's two finished columns and its place in the cell. The rest is a table for the processor, four numbers of 12 bits a word:
    -- 32 + 32 light + place among the tones: Cb, Cr, light, 16 = the scene's colour.  192 + distance: glow, what K2 adds to it, wide glow, tint
    signal r_st  : t_r48  := (
        x"000000000000", x"000000000000", x"000000000000", x"000000000000",
        x"000000000000", x"000000000000", x"000000000000", x"000000000000",
        x"000000000000", x"000000000000", x"000000000000", x"000000000000",
        x"000000000000", x"000000000000", x"000000000000", x"000000000000",
        x"000000000000", x"000000000000", x"000000000000", x"000000000000",
        x"000000000000", x"000000000000", x"000000000000", x"000000000000",
        x"000000000000", x"000000000000", x"000000000000", x"000000000000",
        x"000000000000", x"000000000000", x"000000000000", x"000000000000",
        x"E03576D94113", x"E03532DBD133", x"E034EADE7155", x"E444A2E12177",
        x"E44456E3E19A", x"E84408E6C1BE", x"E853BAE9B1E3", x"EC5368ECC20A",
        x"F06314EFD231", x"F472BEF3125A", x"F88264F65283", x"FC8222F9D2A3",
        x"008250FDD28D", x"04727C01B278", x"0872A8058264", x"0C72D2093250",
        x"1072FC0CC23C", x"14632410322A", x"14634A139217", x"18637016E206",
        x"1863961A11F4", x"1863BA1D31E4", x"1C63DC2031D3", x"1C63FE2321C3",
        x"1C53F623F199", x"1C53EA247169", x"1C53DC24F137", x"1C43CE257104",
        x"1C43C025F0D0", x"1C33B226809B", x"1C33A2271063", x"20239227A02B",
        x"E0634CE52216", x"E46370E5D206", x"E45394E671F5", x"E453B8E711E5",
        x"E853DAE7B1D4", x"E843FCE851C4", x"E8441EE8F1B4", x"EC4440E981A4",
        x"EC4462EA2194", x"EC3484EAB185", x"F034A6EB5175", x"F034C6EBE166",
        x"F034E6EC7156", x"F03508ED0147", x"F42528ED9138", x"F42548EE2129",
        x"F42568EEA11A", x"F42586EF310B", x"F425A6EFC0FD", x"F825C4F040EE",
        x"F825E4F0C0E0", x"F81602F140D2", x"F81620F1C0C3", x"F8163EF240B5",
        x"F8165CF2C0A7", x"F8167AF3409A", x"FC1698F3C08C", x"FC16B4F4307E",
        x"FC16D2F4B071", x"FC16EEF52063", x"FC070AF5A056", x"FC0726F61049",
        x"1454671EB1EB", x"1454671EB1EB", x"1454671EB1EB", x"1454671EB1EB",
        x"1454671EB1EB", x"1454671EB1EB", x"1454671EB1EB", x"1454671EB1EB",
        x"1454671EB1EB", x"1454671EB1EB", x"1454671EB1EB", x"1454671EB1EB",
        x"1454671EB1EB", x"1454671EB1EB", x"1454671EB1EB", x"1454671EB1EB",
        x"1454671EB1EB", x"1454671EB1EB", x"1454671EB1EB", x"1454671EB1EB",
        x"1454671EB1EB", x"1454671EB1EB", x"1454671EB1EB", x"1454671EB1EB",
        x"1454671EB1EB", x"1454671EB1EB", x"1454671EB1EB", x"1454671EB1EB",
        x"1454671EB1EB", x"1454671EB1EB", x"1454671EB1EB", x"1454671EB1EB",
        x"27B2E22E3EBD", x"23B3042CFEB5", x"23A3242BBEAE", x"23A3462A8EA7",
        x"1FA366295EA0", x"1FA386281E99", x"1BA3A626FE92", x"1BA3C625CE8B",
        x"1BA3E6249E85", x"17A404237E7E", x"17A424224E78", x"17A442212E72",
        x"13A460200E6C", x"13A47E1EEE66", x"13A49C1DDE60", x"0FA4BA1CBE5A",
        x"0FA4D81BAE54", x"0FA4F41A9E4E", x"0FA510198E49", x"0FA52E187E43",
        x"0BA54A176E3E", x"0BA566166E39", x"0BA582155E33", x"0BA59C145E2E",
        x"0BA5B8135E29", x"07A5D4125E24", x"07A5EE115E20", x"07A608105E1B",
        x"07A6220F6E16", x"07A63C0E6E12", x"07A6560D7E0D", x"07A6700C8E09",
        x"D7F50AD4AF14", x"DBF51CD60F0E", x"DBE52CD76F08", x"DFE53CD8BF02",
        x"DFE54CDA0EFC", x"E3E55CDB5EF7", x"E3E56ADCAEF1", x"E7E57ADDFEEB",
        x"E7E58ADF3EE6", x"E7E598E08EE0", x"EBD5A8E1CEDB", x"EBD5B6E30ED5",
        x"EFD5C6E43ED0", x"EFD5D4E57ECB", x"EFD5E2E6AEC5", x"EFD5F0E7EEC0",
        x"F3D600E91EBB", x"F3D60EEA4EB6", x"F3D61CEB6EB1", x"F7D62AEC9EAC",
        x"F7D636EDBEA7", x"F7D644EEDEA3", x"F7D652EFFE9E", x"F7C660F11E99",
        x"FBC66CF23E94", x"FBC67AF34E90", x"FBC686F46E8B", x"FBC694F57E87",
        x"FBC6A0F68E82", x"FBC6AEF79E7E", x"FFC6BAF89E7A", x"FFC6C6F9AE75",
        x"08D251F800C8", x"0C5241F880C2", x"0E1232F900BD", x"0E1223F970B7",
        x"0E1215F9E0B2", x"0E1208FA50AD", x"0E11FBFAB0A8", x"0E11EFFB20A3",
        x"0E11CAFB809F", x"0E1195FBD09A", x"0E1168FC3096", x"0E1144FC8092",
        x"0E1125FCD08D", x"0E110BFD2089", x"0E10F5FD7086", x"0E10E2FDC082",
        x"0E10D2FE007E", x"0E10C4FE407A", x"0E10B7FE8077", x"0E10ACFEC073",
        x"0E10A2FF0070", x"0E1099FF306D", x"0E1083FF706A", x"0E106FFFA067",
        x"0E105DFFD064", x"0E104C000061", x"0E103C00305E", x"0E102E00605B",
        x"0E1021008059", x"0E101600B056", x"0E100B00D053", x"0E100100F051",
        x"000001F8C0BF", x"00000BFA80AB", x"000016FC0098", x"000021FD5087",
        x"00002EFE6079", x"00003CFF506B", x"00004C00205F", x"00005D00C055",
        x"00006F01404B", x"00008301B043", x"00009902003B", x"0000A2024034",
        x"0000AC02702E", x"0000B7029029", x"0000C402A024", x"0000D202B01F",
        x"0000E202A01B", x"0000F5029018", x"00010B028015", x"000125026012",
        x"00014402400F", x"00016802200D", x"00019501F00B", x"0001CA01C009",
        x"0001EF019008", x"0001FB016006", x"000208013005", x"000215010004",
        x"00022300C003", x"000232009002", x"01C241005001", x"054251002000"
    );
    signal r_ov  : t_tab  := f_over;                        -- one over the slope
    signal r_ny, r_nc : t_tab := (others => (others => '0'));   -- line and near glow, by sheet and distance: light; colour (Cb and Cr in turn)
    signal r_fy, r_fc : t_tab := (others => (others => '0'));   -- wide glow and tint, by sheet and distance: light; colour
    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    -- ld m, add m, sub m, st m;  mul m: a = a x m / 65536;  shr n;  jmp, jn (a < 0), jp (a >= 0);  <name an input, >name an output
    -- First the work of a field, then, line by line for as long as the field lasts, the place of the sheets and a piece of the tables
    --
    --| .in  k1 0
    --| .in  k5 4
    --| .in  sw 6                ; the switches, S7 = bit 0
    --| .in  n 8                 ; cells counted beyond the line, 0 .. 512
    --| .in  fy 9                ; rows of cells above the next line, 512 = 1
    --| .in  cls 10              ; 0 = 1080 lines, 1 = 720, 2 = 576, 3 = 480
    --| .in  ft 11               ; sixtieths of a second in a field: 1 or 2
    --| .in  r0 12               ; the four numbers of a word of the constant table, x 16
    --| .in  r1 13
    --| .in  r2 14
    --| .in  r3 15
    --| .in  r4 16               ; the lower half of the last one, x 1024
    --| .out x 8 4
    --| .out thr 8 3
    --| .out low 8 2
    --| .out g 8 1
    --| .out b 8 0
    --| .out da 7 4
    --| .out cam 7 3
    --| .out nc 7 2
    --| .out fc 7 1
    --| .out db 7 0
    --| .out t0 6 4
    --| .out dt 6 3
    --| .out md 6 2
    --| .out ta 6 1
    --| .out td 6 0
    --| .out ay 5 4              ; these five wait for the end of the line, bx is the last of them
    --| .out by 5 3
    --| .out ax 5 2
    --| .out bx 5 1
    --| .out ra 5 0
    --
    --| ; time in sixtieths of a second
    --| start:  ld   fc
    --|         add  <ft
    --|         st   fc
    --|         st   >fc
    --
    --| ; knobs, 32 a count: a held one follows once it is 4 or more counts away. h = K1 K2 K3 K4 K5 K6 - P12
    --|         ld   three
    --| hold:   st   xv
    --|         st   >x
    --|         ld   <k1[x]
    --|         sub  h[x]
    --|         sub  c128
    --|         jp   hold1
    --|         add  c256
    --|         jp   hold2
    --| hold1:  ld   <k1[x]
    --|         st   h[x]
    --| hold2:  ld   <k5[x]
    --|         sub  h5[x]
    --|         sub  c128
    --|         jp   hold3
    --|         add  c256
    --|         jp   hold4
    --| hold3:  ld   <k5[x]
    --|         st   h5[x]
    --| hold4:  ld   xv
    --|         sub  one
    --|         jp   hold
    --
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
    --|         add  c16k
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
    --
    --| ; range between the bounds in use; 15/16 of it, in the middle, becomes 0 .. 1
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
    --
    --| ; the number of sheets glides: r+1 = 2048 (n - 1). So do the way they lie (K3) and how far apart (P12)
    --|         ld   h
    --|         mul  c5k
    --|         st   t                   ; 2048 a zone of K1
    --|         ld   c6144
    --| num:    st   v
    --|         ld   t
    --|         sub  c2048
    --|         jn   num1
    --|         st   t
    --|         ld   v
    --|         add  c2048
    --|         jmp  num
    --| num1:   ld   v
    --|         sub  r+1
    --|         shr  3
    --|         add  r+1
    --|         st   r+1
    --|         ld   h+2
    --|         sub  e3
    --|         shr  2
    --|         add  e3
    --|         st   e3
    --|         ld   h5+3
    --|         sub  ep
    --|         shr  2
    --|         add  ep
    --|         st   ep
    --
    --| ; twice: the bounds ease; y = 2^27 / r, one step of Newton's a field: y (2 - r y). y+1 = 65536 / (n - 1)
    --|         ld   one
    --| nw:     st   xv
    --|         st   >x
    --|         ld   tg[b]
    --|         sub  us[b]
    --|         shr  2
    --|         add  us[b]
    --|         st   us[b]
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
    --|         ld   h6                  ; camera strength in 64 steps, and what is left
    --|         add  c256
    --|         st   >cam
    --|         ld   c7fff
    --|         sub  h6
    --|         add  c256
    --|         st   >nc
    --
    --| ; the way the sheets are pulled: K3 + the turning of K4, 65536 = a full turn; its sine and cosine, 8192 = 1
    --|         ld   <ft
    --|         st   >x
    --|         ld   h+3
    --|         mul  trn[b]
    --|         add  th
    --|         st   th
    --|         add  e3
    --|         add  e3
    --|         st   v
    --|         ld   one
    --| sine:   st   xv
    --|         st   >x
    --|         ld   v
    --|         add  qt[b]
    --|         st   t
    --|         ld   t
    --|         jn   sin1
    --|         ld   zero
    --|         sub  t
    --| sin1:   st   w                   ; - |angle|, twice: x the angle it is a bow like the sine's
    --|         add  w
    --|         mul  t
    --|         st   sn[b]
    --|         ld   xv
    --|         sub  one
    --|         jp   sine
    --
    --| ; the pull: 1.4 .. 73 units a sheet. dx = columns x 2048, dy = rows x 1024 (0.55 of it)
    --|         ld   <cls
    --|         st   >x
    --|         ld   ep
    --|         shr  1
    --|         add  ep
    --|         add  c966
    --|         st   sp
    --|         mul  sn+1
    --|         st   dx
    --|         ld   zero[c]             ; SD: a column is 18 units wide, not 24
    --|         mul  dx
    --|         add  dx
    --|         st   dx
    --|         ld   c18022
    --|         mul  sn
    --|         st   t
    --|         ld   sp
    --|         mul  t
    --|         st   dy
    --
    --| ; the front ones larger, the back ones smaller: s = 0.16 P12. s2 = s / 2 and sm = 2 s / (n - 1), x 65536
    --|         ld   ep
    --|         mul  c5k
    --|         st   t
    --|         shr  1
    --|         st   s2
    --|         ld   t
    --|         add  t
    --|         mul  y+1
    --|         st   sm
    --| ; across: steps a turn (8 pixels), da and db; at the left edge, ax and bx
    --|         ld   p32[x]
    --|         mul  sm
    --|         st   >db
    --|         ld   p32[x]
    --|         mul  s2
    --|         add  p32[x]
    --|         st   v
    --|         shr  2
    --|         st   >da
    --|         ld   s2
    --|         mul  c10240
    --|         st   t
    --|         ld   v
    --|         shr  7
    --|         add  t
    --|         st   v
    --|         ld   r+1
    --|         add  r+1
    --|         st   t
    --|         add  t
    --|         st   r4                  ; 8192 (n - 1)
    --|         mul  dx
    --|         shr  1
    --|         sub  v
    --|         st   ax
    --|         ld   p32[x]
    --|         shr  6
    --|         sub  dx
    --|         sub  dx
    --|         add  sm
    --|         st   v
    --|         ld   sm
    --|         shr  2
    --|         add  v
    --|         st   bx
    --| ; down: the same
    --|         ld   <sw
    --|         st   >x
    --|         ld   stp[b]              ; the step of the smoothing (S7), and how far it carries the map down
    --|         st   >b
    --|         ld   r4
    --|         mul  dy
    --|         st   t
    --|         ld   c11520
    --|         mul  s2
    --|         sub  t
    --|         sub  t
    --|         sub  low[b]
    --|         st   cay
    --|         ld   sm
    --|         mul  c11520
    --|         sub  dy
    --|         st   cby
    --| ; levels of the sheets: 0.10 .. 0.92, or the other way round (S10)
    --|         ld   <sw
    --|         shr  3
    --|         st   >x
    --|         ld   lv0[b]
    --|         st   >t0
    --|         ld   y+1
    --|         mul  lvd[b]
    --|         st   >dt
    --| ; where the tones of this light (K5) begin in the constant table
    --|         ld   h5
    --|         mul  c5k
    --|         st   t
    --|         ld   c32
    --| light:  st   lt
    --|         ld   t
    --|         sub  c2048
    --|         jn   place
    --|         st   t
    --|         ld   lt
    --|         add  c32
    --|         jmp  light
    --
    --| ; LINE BY LINE. The place of the sheets in the next line
    --| next0:  ld   mone
    --| next:   st   sf
    --| place:  ld   <fy
    --|         mul  s2
    --|         add  <fy
    --|         sub  cay
    --|         st   ay
    --|         ld   <fy
    --|         mul  sm
    --|         st   t
    --|         ld   cby
    --|         sub  t
    --|         st   by
    --| ; in the blanking: its numbers, and either four numbers into the tables or a word out of the constant table
    --|         ld   ay
    --|         st   >ay
    --|         ld   by
    --|         st   >by
    --|         ld   ax
    --|         st   >ax
    --|         ld   ra
    --|         st   >ra
    --|         st   >x
    --|         ld   bx
    --|         st   >bx
    --|         ld   sf
    --|         jn   work
    --|         sub  one
    --|         jn   put
    --| ; the colour of the next sheet
    --|         ld   <r0
    --|         st   tc
    --|         ld   <r1
    --|         st   tc+1
    --|         ld   <r2
    --|         st   ty
    --|         st   >md
    --|         ld   <r3
    --|         st   cl+1
    --|         ld   <r4
    --|         st   cl
    --|         ld   c512
    --|         st   ra
    --|         ld   h+1                 ; half the line's width
    --|         mul  c18022
    --|         add  c11520
    --|         st   lm
    --|         jmp  next0
    --
    --| ; a place in the tables, second half
    --| put:    ld   kk
    --|         shr  7
    --|         add  ra
    --|         st   >ta
    --|         ld   q0
    --|         st   >td
    --|         ld   q0+1
    --|         st   >td
    --|         ld   q0+2
    --|         st   >td
    --|         ld   q0+3
    --|         st   >td
    --|         ld   ra
    --|         add  one
    --|         st   ra
    --|         sub  c576
    --|         jn   next0
    --|         ld   kk                  ; a sheet is done: where the next one's colour stands
    --|         add  c8192
    --|         st   kk
    --|         mul  y+1
    --|         shr  8
    --|         sub  c31
    --|         jn   put1
    --|         ld   zero
    --| put1:   add  c31
    --|         add  lt
    --|         st   ra
    --|         ld   one
    --|         jmp  next
    --
    --| ; first half: line and glow at this distance, x the sheet's colour
    --| work:   ld   <r0                 ; the glow, narrow (r1: what K2 adds to it)
    --|         st   sy
    --|         ld   <r2                 ; the wide glow; the tint
    --|         st   far
    --|         ld   <r3
    --|         st   tnt
    --|         ld   h+1
    --|         mul  <r1
    --|         add  sy
    --|         st   sy
    --|         ld   lm                  ; the line, 7726 = 1
    --|         sub  c7726
    --|         jn   work1
    --|         ld   zero
    --| work1:  add  c7726
    --|         st   v
    --|         ld   lm
    --|         sub  c966
    --|         jp   work2
    --|         ld   zero
    --| work2:  st   lm
    --|         ld   v                   ; its colour, nearly white
    --|         mul  cl[b]
    --|         st   w
    --|         ld   sy
    --|         mul  tc[b]
    --|         add  w
    --|         add  c16
    --|         st   q0+3
    --|         ld   v                   ; the white in it
    --|         mul  c5k
    --|         st   w
    --|         ld   v
    --|         add  sy
    --|         mul  ty
    --|         add  w
    --|         st   q0+2
    --|         ld   h+1
    --|         add  c7fff
    --|         mul  far
    --|         add  tnt
    --|         st   sy
    --|         mul  ty
    --|         st   q0
    --|         ld   sy
    --|         mul  tc[b]
    --|         add  c16
    --|         st   q0+1
    --|         ld   zero
    --|         jmp  next
    --
    --| .data
    --| .align 4
    --| h:      20944, 13088, 19616, 13088
    --| h5:     0
    --| h6:     32736
    --|         0, 7872
    --| st:     512, 512, 512, 512
    --| p32:    10923, 16384, 29127, 29127
    --| zero:   0
    --| one:    1
    --| c5k:    20480
    --| three:  3
    --| tg:     3072, 9216
    --| us:     3072, 9216
    --| r:      19199, 12288
    --| y:      6991, 10923
    --| trn:    244, 122
    --| qt:     0, 16384
    --| sn:     0, 0
    --| stp:    17408, 20480
    --| low:    -60, -205
    --| lv0:    410, 3768
    --| lvd:    3359, -3359
    --| tc:     0, 0
    --| cl:     0, 0
    --| ph:     0
    --| fc:     0
    --| e3:     19616
    --| ep:     7872
    --| th:     0
    --| xv:     0
    --| t:      0
    --| v:      0
    --| s2:     0
    --| sm:     0
    --| ax:     0
    --| bx:     0
    --| cay:    0
    --| cby:    0
    --| ay:     0
    --| by:     0
    --| lt:     32
    --| sf:     1
    --| ra:     32
    --| kk:     0
    --| lm:     0
    --| ty:     0
    --| q0:     0, 0, 0, 0
    --| sp:
    --| sy:     0
    --| dx:
    --| far:    0
    --| dy:
    --| tnt:    0
    --| r4:
    --| w:      0
    --| mone:   -1
    --| c16:    16
    --| c31:    31
    --| c32:    32
    --| c64:    64
    --| c128:   128
    --| c256:   256
    --| c512:   512
    --| c576:   576
    --| c966:   966
    --| c2048:  2048
    --| c4096:  4096
    --| c6144:  6144
    --| c7726:  7726
    --| c8192:  8192
    --| c10240: 10240
    --| c11520: 11520
    --| c16k:   16#4000#
    --| c18022: 18022
    --| cmax:   25952
    --| c7fff:  16#7FFF#
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"01CB",  -- 000 start  ld   fc
        x"120B",  -- 001        add  <ft
        x"81CB",  -- 002        st   fc
        x"8282",  -- 003        st   >fc
        x"01AF",  -- 004        ld   three
        x"81CF",  -- 005 hold   st   xv
        x"8310",  -- 006        st   >x
        x"0E00",  -- 007        ld   <k1[x]
        x"3D9C",  -- 008        sub  h[x]
        x"31ED",  -- 009        sub  c128
        x"E00D",  -- 010        jp   hold1
        x"11EE",  -- 011        add  c256
        x"E00F",  -- 012        jp   hold2
        x"0E00",  -- 013 hold1  ld   <k1[x]
        x"8D9C",  -- 014        st   h[x]
        x"0E04",  -- 015 hold2  ld   <k5[x]
        x"3DA0",  -- 016        sub  h5[x]
        x"31ED",  -- 017        sub  c128
        x"E015",  -- 018        jp   hold3
        x"11EE",  -- 019        add  c256
        x"E017",  -- 020        jp   hold4
        x"0E04",  -- 021 hold3  ld   <k5[x]
        x"8DA0",  -- 022        st   h5[x]
        x"01CF",  -- 023 hold4  ld   xv
        x"31AD",  -- 024        sub  one
        x"E005",  -- 025        jp   hold
        x"01CA",  -- 026        ld   ph
        x"501C",  -- 027        shr  14
        x"8310",  -- 028        st   >x                  ; bit 0: which bound, bit 1: in
        x"0208",  -- 029        ld   <n
        x"31EC",  -- 030        sub  c64                 ; 64 of the 3,440 cells counted are enough
        x"81D0",  -- 031        st   t
        x"01CA",  -- 032        ld   ph
        x"D02C",  -- 033        jn   lin
        x"01D0",  -- 034        ld   t
        x"D03D",  -- 035        jn   lno
        x"05B0",  -- 036        ld   tg[b]
        x"3DA4",  -- 037        sub  st[x]
        x"85B0",  -- 038        st   tg[b]
        x"31F2",  -- 039        sub  c2048
        x"E037",  -- 040        jp   lyes
        x"01F2",  -- 041        ld   c2048
        x"85B0",  -- 042        st   tg[b]
        x"C03D",  -- 043        jmp  lno
        x"01D0",  -- 044 lin    ld   t
        x"1208",  -- 045        add  <n
        x"E03D",  -- 046        jp   lno
        x"01B0",  -- 047        ld   tg
        x"11B1",  -- 048        add  tg+1
        x"1DA4",  -- 049        add  st[x]
        x"31FB",  -- 050        sub  cmax                ; never closer together than 0.21
        x"E03D",  -- 051        jp   lno
        x"05B0",  -- 052        ld   tg[b]
        x"1DA4",  -- 053        add  st[x]
        x"85B0",  -- 054        st   tg[b]
        x"0DA4",  -- 055 lyes   ld   st[x]
        x"31F3",  -- 056        sub  c4096
        x"E03F",  -- 057        jp   lnext
        x"0DA4",  -- 058        ld   st[x]
        x"1DA4",  -- 059        add  st[x]
        x"C03E",  -- 060        jmp  lset
        x"01EF",  -- 061 lno    ld   c512
        x"8DA4",  -- 062 lset   st   st[x]
        x"01CA",  -- 063 lnext  ld   ph                  ; the line for the next count
        x"11F9",  -- 064        add  c16k
        x"81CA",  -- 065        st   ph
        x"501C",  -- 066        shr  14
        x"8310",  -- 067        st   >x
        x"01CA",  -- 068        ld   ph
        x"D048",  -- 069        jn   lin2
        x"05B0",  -- 070        ld   tg[b]
        x"C04A",  -- 071        jmp  lthr
        x"05B0",  -- 072 lin2   ld   tg[b]
        x"1DA4",  -- 073        add  st[x]
        x"8308",  -- 074 lthr   st   >thr
        x"01FC",  -- 075        ld   c7fff
        x"31B2",  -- 076        sub  us
        x"31B3",  -- 077        sub  us+1
        x"81D0",  -- 078        st   t
        x"500A",  -- 079        shr  5
        x"11B2",  -- 080        add  us
        x"8304",  -- 081        st   >low
        x"01D0",  -- 082        ld   t
        x"5008",  -- 083        shr  4
        x"81B4",  -- 084        st   r
        x"01D0",  -- 085        ld   t
        x"31B4",  -- 086        sub  r
        x"81B4",  -- 087        st   r
        x"019C",  -- 088        ld   h
        x"41AE",  -- 089        mul  c5k
        x"81D0",  -- 090        st   t                   ; 2048 a zone of K1
        x"01F4",  -- 091        ld   c6144
        x"81D1",  -- 092 num    st   v
        x"01D0",  -- 093        ld   t
        x"31F2",  -- 094        sub  c2048
        x"D064",  -- 095        jn   num1
        x"81D0",  -- 096        st   t
        x"01D1",  -- 097        ld   v
        x"11F2",  -- 098        add  c2048
        x"C05C",  -- 099        jmp  num
        x"01D1",  -- 100 num1   ld   v
        x"31B5",  -- 101        sub  r+1
        x"5006",  -- 102        shr  3
        x"11B5",  -- 103        add  r+1
        x"81B5",  -- 104        st   r+1
        x"019E",  -- 105        ld   h+2
        x"31CC",  -- 106        sub  e3
        x"5004",  -- 107        shr  2
        x"11CC",  -- 108        add  e3
        x"81CC",  -- 109        st   e3
        x"01A3",  -- 110        ld   h5+3
        x"31CD",  -- 111        sub  ep
        x"5004",  -- 112        shr  2
        x"11CD",  -- 113        add  ep
        x"81CD",  -- 114        st   ep
        x"01AD",  -- 115        ld   one
        x"81CF",  -- 116 nw     st   xv
        x"8310",  -- 117        st   >x
        x"05B0",  -- 118        ld   tg[b]
        x"35B2",  -- 119        sub  us[b]
        x"5004",  -- 120        shr  2
        x"15B2",  -- 121        add  us[b]
        x"85B2",  -- 122        st   us[b]
        x"05B6",  -- 123        ld   y[b]
        x"45B4",  -- 124        mul  r[b]
        x"81D0",  -- 125        st   t
        x"01F3",  -- 126        ld   c4096
        x"31D0",  -- 127        sub  t
        x"81D0",  -- 128        st   t
        x"11D0",  -- 129        add  t
        x"81D0",  -- 130        st   t
        x"11D0",  -- 131        add  t
        x"81D0",  -- 132        st   t
        x"11D0",  -- 133        add  t
        x"81D0",  -- 134        st   t
        x"05B6",  -- 135        ld   y[b]
        x"41D0",  -- 136        mul  t
        x"81D0",  -- 137        st   t
        x"11D0",  -- 138        add  t
        x"81D0",  -- 139        st   t
        x"11D0",  -- 140        add  t
        x"85B6",  -- 141        st   y[b]
        x"31F3",  -- 142        sub  c4096
        x"E092",  -- 143        jp   nw1
        x"01F3",  -- 144        ld   c4096
        x"85B6",  -- 145        st   y[b]
        x"01CF",  -- 146 nw1    ld   xv
        x"31AD",  -- 147        sub  one
        x"E074",  -- 148        jp   nw
        x"01B6",  -- 149        ld   y
        x"8302",  -- 150        st   >g
        x"01A1",  -- 151        ld   h6                  ; camera strength in 64 steps, and what is left
        x"11EE",  -- 152        add  c256
        x"8288",  -- 153        st   >cam
        x"01FC",  -- 154        ld   c7fff
        x"31A1",  -- 155        sub  h6
        x"11EE",  -- 156        add  c256
        x"8284",  -- 157        st   >nc
        x"020B",  -- 158        ld   <ft
        x"8310",  -- 159        st   >x
        x"019F",  -- 160        ld   h+3
        x"45B8",  -- 161        mul  trn[b]
        x"11CE",  -- 162        add  th
        x"81CE",  -- 163        st   th
        x"11CC",  -- 164        add  e3
        x"11CC",  -- 165        add  e3
        x"81D1",  -- 166        st   v
        x"01AD",  -- 167        ld   one
        x"81CF",  -- 168 sine   st   xv
        x"8310",  -- 169        st   >x
        x"01D1",  -- 170        ld   v
        x"15BA",  -- 171        add  qt[b]
        x"81D0",  -- 172        st   t
        x"01D0",  -- 173        ld   t
        x"D0B1",  -- 174        jn   sin1
        x"01AC",  -- 175        ld   zero
        x"31D0",  -- 176        sub  t
        x"81E7",  -- 177 sin1   st   w                   ; - |angle|, twice: x the angle it is a bow like the sine's
        x"11E7",  -- 178        add  w
        x"41D0",  -- 179        mul  t
        x"85BC",  -- 180        st   sn[b]
        x"01CF",  -- 181        ld   xv
        x"31AD",  -- 182        sub  one
        x"E0A8",  -- 183        jp   sine
        x"020A",  -- 184        ld   <cls
        x"8310",  -- 185        st   >x
        x"01CD",  -- 186        ld   ep
        x"5002",  -- 187        shr  1
        x"11CD",  -- 188        add  ep
        x"11F1",  -- 189        add  c966
        x"81E4",  -- 190        st   sp
        x"41BD",  -- 191        mul  sn+1
        x"81E5",  -- 192        st   dx
        x"09AC",  -- 193        ld   zero[c]             ; SD: a column is 18 units wide, not 24
        x"41E5",  -- 194        mul  dx
        x"11E5",  -- 195        add  dx
        x"81E5",  -- 196        st   dx
        x"01FA",  -- 197        ld   c18022
        x"41BC",  -- 198        mul  sn
        x"81D0",  -- 199        st   t
        x"01E4",  -- 200        ld   sp
        x"41D0",  -- 201        mul  t
        x"81E6",  -- 202        st   dy
        x"01CD",  -- 203        ld   ep
        x"41AE",  -- 204        mul  c5k
        x"81D0",  -- 205        st   t
        x"5002",  -- 206        shr  1
        x"81D2",  -- 207        st   s2
        x"01D0",  -- 208        ld   t
        x"11D0",  -- 209        add  t
        x"41B7",  -- 210        mul  y+1
        x"81D3",  -- 211        st   sm
        x"0DA8",  -- 212        ld   p32[x]
        x"41D3",  -- 213        mul  sm
        x"8281",  -- 214        st   >db
        x"0DA8",  -- 215        ld   p32[x]
        x"41D2",  -- 216        mul  s2
        x"1DA8",  -- 217        add  p32[x]
        x"81D1",  -- 218        st   v
        x"5004",  -- 219        shr  2
        x"8290",  -- 220        st   >da
        x"01D2",  -- 221        ld   s2
        x"41F7",  -- 222        mul  c10240
        x"81D0",  -- 223        st   t
        x"01D1",  -- 224        ld   v
        x"500E",  -- 225        shr  7
        x"11D0",  -- 226        add  t
        x"81D1",  -- 227        st   v
        x"01B5",  -- 228        ld   r+1
        x"11B5",  -- 229        add  r+1
        x"81D0",  -- 230        st   t
        x"11D0",  -- 231        add  t
        x"81E7",  -- 232        st   r4                  ; 8192 (n - 1)
        x"41E5",  -- 233        mul  dx
        x"5002",  -- 234        shr  1
        x"31D1",  -- 235        sub  v
        x"81D4",  -- 236        st   ax
        x"0DA8",  -- 237        ld   p32[x]
        x"500C",  -- 238        shr  6
        x"31E5",  -- 239        sub  dx
        x"31E5",  -- 240        sub  dx
        x"11D3",  -- 241        add  sm
        x"81D1",  -- 242        st   v
        x"01D3",  -- 243        ld   sm
        x"5004",  -- 244        shr  2
        x"11D1",  -- 245        add  v
        x"81D5",  -- 246        st   bx
        x"0206",  -- 247        ld   <sw
        x"8310",  -- 248        st   >x
        x"05BE",  -- 249        ld   stp[b]              ; the step of the smoothing (S7), and how far it carries the map down
        x"8301",  -- 250        st   >b
        x"01E7",  -- 251        ld   r4
        x"41E6",  -- 252        mul  dy
        x"81D0",  -- 253        st   t
        x"01F8",  -- 254        ld   c11520
        x"41D2",  -- 255        mul  s2
        x"31D0",  -- 256        sub  t
        x"31D0",  -- 257        sub  t
        x"35C0",  -- 258        sub  low[b]
        x"81D6",  -- 259        st   cay
        x"01D3",  -- 260        ld   sm
        x"41F8",  -- 261        mul  c11520
        x"31E6",  -- 262        sub  dy
        x"81D7",  -- 263        st   cby
        x"0206",  -- 264        ld   <sw
        x"5006",  -- 265        shr  3
        x"8310",  -- 266        st   >x
        x"05C2",  -- 267        ld   lv0[b]
        x"8250",  -- 268        st   >t0
        x"01B7",  -- 269        ld   y+1
        x"45C4",  -- 270        mul  lvd[b]
        x"8248",  -- 271        st   >dt
        x"01A0",  -- 272        ld   h5
        x"41AE",  -- 273        mul  c5k
        x"81D0",  -- 274        st   t
        x"01EB",  -- 275        ld   c32
        x"81DA",  -- 276 light  st   lt
        x"01D0",  -- 277        ld   t
        x"31F2",  -- 278        sub  c2048
        x"D11E",  -- 279        jn   place
        x"81D0",  -- 280        st   t
        x"01DA",  -- 281        ld   lt
        x"11EB",  -- 282        add  c32
        x"C114",  -- 283        jmp  light
        x"01E8",  -- 284 next0  ld   mone
        x"81DB",  -- 285 next   st   sf
        x"0209",  -- 286 place  ld   <fy
        x"41D2",  -- 287        mul  s2
        x"1209",  -- 288        add  <fy
        x"31D6",  -- 289        sub  cay
        x"81D8",  -- 290        st   ay
        x"0209",  -- 291        ld   <fy
        x"41D3",  -- 292        mul  sm
        x"81D0",  -- 293        st   t
        x"01D7",  -- 294        ld   cby
        x"31D0",  -- 295        sub  t
        x"81D9",  -- 296        st   by
        x"01D8",  -- 297        ld   ay
        x"8230",  -- 298        st   >ay
        x"01D9",  -- 299        ld   by
        x"8228",  -- 300        st   >by
        x"01D4",  -- 301        ld   ax
        x"8224",  -- 302        st   >ax
        x"01DC",  -- 303        ld   ra
        x"8221",  -- 304        st   >ra
        x"8310",  -- 305        st   >x
        x"01D5",  -- 306        ld   bx
        x"8222",  -- 307        st   >bx
        x"01DB",  -- 308        ld   sf
        x"D168",  -- 309        jn   work
        x"31AD",  -- 310        sub  one
        x"D14A",  -- 311        jn   put
        x"020C",  -- 312        ld   <r0
        x"81C6",  -- 313        st   tc
        x"020D",  -- 314        ld   <r1
        x"81C7",  -- 315        st   tc+1
        x"020E",  -- 316        ld   <r2
        x"81DF",  -- 317        st   ty
        x"8244",  -- 318        st   >md
        x"020F",  -- 319        ld   <r3
        x"81C9",  -- 320        st   cl+1
        x"0210",  -- 321        ld   <r4
        x"81C8",  -- 322        st   cl
        x"01EF",  -- 323        ld   c512
        x"81DC",  -- 324        st   ra
        x"019D",  -- 325        ld   h+1                 ; half the line's width
        x"41FA",  -- 326        mul  c18022
        x"11F8",  -- 327        add  c11520
        x"81DE",  -- 328        st   lm
        x"C11C",  -- 329        jmp  next0
        x"01DD",  -- 330 put    ld   kk
        x"500E",  -- 331        shr  7
        x"11DC",  -- 332        add  ra
        x"8242",  -- 333        st   >ta
        x"01E0",  -- 334        ld   q0
        x"8241",  -- 335        st   >td
        x"01E1",  -- 336        ld   q0+1
        x"8241",  -- 337        st   >td
        x"01E2",  -- 338        ld   q0+2
        x"8241",  -- 339        st   >td
        x"01E3",  -- 340        ld   q0+3
        x"8241",  -- 341        st   >td
        x"01DC",  -- 342        ld   ra
        x"11AD",  -- 343        add  one
        x"81DC",  -- 344        st   ra
        x"31F0",  -- 345        sub  c576
        x"D11C",  -- 346        jn   next0
        x"01DD",  -- 347        ld   kk                  ; a sheet is done: where the next one's colour stands
        x"11F6",  -- 348        add  c8192
        x"81DD",  -- 349        st   kk
        x"41B7",  -- 350        mul  y+1
        x"5010",  -- 351        shr  8
        x"31EA",  -- 352        sub  c31
        x"D163",  -- 353        jn   put1
        x"01AC",  -- 354        ld   zero
        x"11EA",  -- 355 put1   add  c31
        x"11DA",  -- 356        add  lt
        x"81DC",  -- 357        st   ra
        x"01AD",  -- 358        ld   one
        x"C11D",  -- 359        jmp  next
        x"020C",  -- 360 work   ld   <r0                 ; the glow, narrow (r1: what K2 adds to it)
        x"81E4",  -- 361        st   sy
        x"020E",  -- 362        ld   <r2                 ; the wide glow; the tint
        x"81E5",  -- 363        st   far
        x"020F",  -- 364        ld   <r3
        x"81E6",  -- 365        st   tnt
        x"019D",  -- 366        ld   h+1
        x"420D",  -- 367        mul  <r1
        x"11E4",  -- 368        add  sy
        x"81E4",  -- 369        st   sy
        x"01DE",  -- 370        ld   lm                  ; the line, 7726 = 1
        x"31F5",  -- 371        sub  c7726
        x"D176",  -- 372        jn   work1
        x"01AC",  -- 373        ld   zero
        x"11F5",  -- 374 work1  add  c7726
        x"81D1",  -- 375        st   v
        x"01DE",  -- 376        ld   lm
        x"31F1",  -- 377        sub  c966
        x"E17C",  -- 378        jp   work2
        x"01AC",  -- 379        ld   zero
        x"81DE",  -- 380 work2  st   lm
        x"01D1",  -- 381        ld   v                   ; its colour, nearly white
        x"45C8",  -- 382        mul  cl[b]
        x"81E7",  -- 383        st   w
        x"01E4",  -- 384        ld   sy
        x"45C6",  -- 385        mul  tc[b]
        x"11E7",  -- 386        add  w
        x"11E9",  -- 387        add  c16
        x"81E3",  -- 388        st   q0+3
        x"01D1",  -- 389        ld   v                   ; the white in it
        x"41AE",  -- 390        mul  c5k
        x"81E7",  -- 391        st   w
        x"01D1",  -- 392        ld   v
        x"11E4",  -- 393        add  sy
        x"41DF",  -- 394        mul  ty
        x"11E7",  -- 395        add  w
        x"81E2",  -- 396        st   q0+2
        x"019D",  -- 397        ld   h+1
        x"11FC",  -- 398        add  c7fff
        x"41E5",  -- 399        mul  far
        x"11E6",  -- 400        add  tnt
        x"81E4",  -- 401        st   sy
        x"41DF",  -- 402        mul  ty
        x"81E0",  -- 403        st   q0
        x"01E4",  -- 404        ld   sy
        x"45C6",  -- 405        mul  tc[b]
        x"11E9",  -- 406        add  c16
        x"81E1",  -- 407        st   q0+1
        x"01AC",  -- 408        ld   zero
        x"C11D",  -- 409        jmp  next
        x"0000",  -- 410
        x"0000",  -- 411
        x"51D0",  -- 412 h      20944, 13088, 19616, 13088
        x"3320",  -- 413        20944, 13088, 19616, 13088
        x"4CA0",  -- 414        20944, 13088, 19616, 13088
        x"3320",  -- 415        20944, 13088, 19616, 13088
        x"0000",  -- 416 h5     0
        x"7FE0",  -- 417 h6     32736
        x"0000",  -- 418        0, 7872
        x"1EC0",  -- 419        0, 7872
        x"0200",  -- 420 st     512, 512, 512, 512
        x"0200",  -- 421        512, 512, 512, 512
        x"0200",  -- 422        512, 512, 512, 512
        x"0200",  -- 423        512, 512, 512, 512
        x"2AAB",  -- 424 p32    10923, 16384, 29127, 29127
        x"4000",  -- 425        10923, 16384, 29127, 29127
        x"71C7",  -- 426        10923, 16384, 29127, 29127
        x"71C7",  -- 427        10923, 16384, 29127, 29127
        x"0000",  -- 428 zero   0
        x"0001",  -- 429 one    1
        x"5000",  -- 430 c5k    20480
        x"0003",  -- 431 three  3
        x"0C00",  -- 432 tg     3072, 9216
        x"2400",  -- 433        3072, 9216
        x"0C00",  -- 434 us     3072, 9216
        x"2400",  -- 435        3072, 9216
        x"4AFF",  -- 436 r      19199, 12288
        x"3000",  -- 437        19199, 12288
        x"1B4F",  -- 438 y      6991, 10923
        x"2AAB",  -- 439        6991, 10923
        x"00F4",  -- 440 trn    244, 122
        x"007A",  -- 441        244, 122
        x"0000",  -- 442 qt     0, 16384
        x"4000",  -- 443        0, 16384
        x"0000",  -- 444 sn     0, 0
        x"0000",  -- 445        0, 0
        x"4400",  -- 446 stp    17408, 20480
        x"5000",  -- 447        17408, 20480
        x"FFC4",  -- 448 low    -60, -205
        x"FF33",  -- 449        -60, -205
        x"019A",  -- 450 lv0    410, 3768
        x"0EB8",  -- 451        410, 3768
        x"0D1F",  -- 452 lvd    3359, -3359
        x"F2E1",  -- 453        3359, -3359
        x"0000",  -- 454 tc     0, 0
        x"0000",  -- 455        0, 0
        x"0000",  -- 456 cl     0, 0
        x"0000",  -- 457        0, 0
        x"0000",  -- 458 ph     0
        x"0000",  -- 459 fc     0
        x"4CA0",  -- 460 e3     19616
        x"1EC0",  -- 461 ep     7872
        x"0000",  -- 462 th     0
        x"0000",  -- 463 xv     0
        x"0000",  -- 464 t      0
        x"0000",  -- 465 v      0
        x"0000",  -- 466 s2     0
        x"0000",  -- 467 sm     0
        x"0000",  -- 468 ax     0
        x"0000",  -- 469 bx     0
        x"0000",  -- 470 cay    0
        x"0000",  -- 471 cby    0
        x"0000",  -- 472 ay     0
        x"0000",  -- 473 by     0
        x"0020",  -- 474 lt     32
        x"0001",  -- 475 sf     1
        x"0020",  -- 476 ra     32
        x"0000",  -- 477 kk     0
        x"0000",  -- 478 lm     0
        x"0000",  -- 479 ty     0
        x"0000",  -- 480 q0     0, 0, 0, 0
        x"0000",  -- 481        0, 0, 0, 0
        x"0000",  -- 482        0, 0, 0, 0
        x"0000",  -- 483        0, 0, 0, 0
        x"0000",  -- 484 sp,sy  0
        x"0000",  -- 485 dx,far 0
        x"0000",  -- 486 dy,tnt 0
        x"0000",  -- 487 r4,w   0
        x"FFFF",  -- 488 mone   -1
        x"0010",  -- 489 c16    16
        x"001F",  -- 490 c31    31
        x"0020",  -- 491 c32    32
        x"0040",  -- 492 c64    64
        x"0080",  -- 493 c128   128
        x"0100",  -- 494 c256   256
        x"0200",  -- 495 c512   512
        x"0240",  -- 496 c576   576
        x"03C6",  -- 497 c966   966
        x"0800",  -- 498 c2048  2048
        x"1000",  -- 499 c4096  4096
        x"1800",  -- 500 c6144  6144
        x"1E2E",  -- 501 c7726  7726
        x"2000",  -- 502 c8192  8192
        x"2800",  -- 503 c10240 10240
        x"2D00",  -- 504 c11520 11520
        x"4000",  -- 505 c16k   16#4000#
        x"4666",  -- 506 c18022 18022
        x"6560",  -- 507 cmax   25952
        x"7FFF",  -- 508 c7fff  16#7FFF#
        others => x"0000"
        -- >>>
    );
    ---------------------------------------------------------------------------

    signal s_lvq  : std_logic_vector(31 downto 0) := (others => '0');
    signal s_caq, s_cbq, s_quq, s_pmq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_mq0, s_mq1, s_mq2, s_mq3 : std_logic_vector(11 downto 0) := (others => '0');
    signal s_stq  : std_logic_vector(47 downto 0) := (others => '0');
    signal s_ovq, s_nyq, s_ncq, s_fyq, s_fcq : std_logic_vector(7 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_lv : signal is true;
    attribute no_rw_check of r_ca : signal is true;
    attribute no_rw_check of r_cb : signal is true;
    attribute no_rw_check of r_qu : signal is true;
    attribute no_rw_check of r_m0 : signal is true;
    attribute no_rw_check of r_m1 : signal is true;
    attribute no_rw_check of r_m2 : signal is true;
    attribute no_rw_check of r_m3 : signal is true;
    attribute no_rw_check of r_st : signal is true;
    attribute no_rw_check of r_ny : signal is true;
    attribute no_rw_check of r_nc : signal is true;
    attribute no_rw_check of r_fy : signal is true;
    attribute no_rw_check of r_fc : signal is true;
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

    -- the live picture at the engine's end
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_P - 4) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto C_P - 7) := (others => '1');
    signal l0_y, l1_y, l2_y : unsigned(9 downto 0) := (others => '0');
    signal s_par  : std_logic := '0';                                -- odd pixel, as it goes into the ring
    signal l0_c, l2_c, l3_c : signed(8 downto 0) := (others => '0');
    signal l1_ca  : signed(11 downto 0) := (others => '0');
    signal l1_cb  : signed(12 downto 0) := (others => '0');
    signal l1_d   : signed(10 downto 0) := (others => '0');
    signal l2_pa  : signed(13 downto 0) := (others => '0');
    signal l2_pb  : signed(14 downto 0) := (others => '0');
    signal s_ow   : unsigned(9 downto 0) := (others => '0');         -- what the light fades to with K6, at stage C_P - 3
    signal l_y    : unsigned(9 downto 0) := (others => '0');

    -- cell clock
    signal c_h    : unsigned(4 downto 0) := (others => '0');         -- the clock within a cell, 0 when its first pixel is at t6
    signal c_s    : unsigned(1 downto 0) := (others => '0');
    signal c_g, c_gp : unsigned(6 downto 0) := (others => '0');      -- its column; the one before
    signal c_run, c_pre, c_v1, c_end : std_logic := '0';
    signal c_go   : std_logic := '0';                                -- a line of its own in vertical blanking
    signal k_fy   : unsigned(21 downto 0) := (others => '0');        -- rows of cells, 6.16, at this line; at the next one
    signal k_nx   : unsigned(21 downto 0);
    signal k_l0, k_l1, k_r1, k_r2 : std_logic := '0';                -- first / second line of a row; a row above it, two rows
    signal k_ls   : unsigned(1 downto 0) := (others => '0');
    signal k_ln   : unsigned(3 downto 0) := (others => '0');         -- lines of the row counted so far
    signal k_cnt, k_fst : std_logic := '0';

    -- finished rows wait in a queue of five; the steps after a field
    signal z_run, z_q : std_logic := '0';
    signal z_n    : unsigned(3 downto 0) := (others => '0');
    signal q_w, q_r : unsigned(2 downto 0) := (others => '0');       -- the place in the queue that is written, that is read next
    signal q_f    : std_logic := '0';                                -- the queue has been filled once
    signal x_go, x_run, x_end : std_logic := '0';                    -- a row goes into the map
    signal x_c, x_w : unsigned(6 downto 0) := (others => '0');       -- its cell as it is read, as it is written
    signal x_r    : unsigned(5 downto 0) := (others => '0');         -- which row
    signal x_p    : unsigned(5 downto 0) := (others => '0');         -- its new place in the ring
    signal x_d    : std_logic_vector(6 downto 1) := (others => '0');
    signal x_qa   : unsigned(7 downto 0) := (others => '0');
    signal x_q, x_m : unsigned(11 downto 0) := (others => '0');
    signal x_df   : signed(12 downto 0) := (others => '0');
    signal x_wd   : std_logic := '0';
    signal s_base : unsigned(5 downto 0) := (others => '0');         -- where the last field's row 0 stands in the ring
    signal s_mwa  : unsigned(9 downto 0) := (others => '0');
    signal s_mwd  : std_logic_vector(11 downto 0) := (others => '0');
    signal s_mwe  : std_logic_vector(3 downto 0) := (others => '0');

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
    signal x_a    : signed(13 downto 0) := (others => '0');
    signal x_b    : unsigned(6 downto 0) := (others => '0');
    signal x_pr   : signed(20 downto 0);                             -- the product: two halves, added where it is used
    signal x_pl   : signed(16 downto 0) := (others => '0');
    signal x_ph   : signed(17 downto 0) := (others => '0');
    signal x_s0, x_s1, x_v : unsigned(12 downto 0) := (others => '0');
    signal s_h, s_bq : unsigned(12 downto 0) := (others => '0');
    signal s_pl   : signed(13 downto 0) := (others => '0');
    signal s_gs   : signed(20 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := (others => '0');
    signal s_hv   : unsigned(11 downto 0) := to_unsigned(2048, 12);  -- the program's own hills
    signal s_bwa  : unsigned(7 downto 0) := (others => '0');
    signal s_bwd  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_bwe, s_que : std_logic := '0';
    signal s_cba  : unsigned(7 downto 0);

    -- cells beyond a line
    signal s_thr  : unsigned(10 downto 0) := to_unsigned(640, 11);   -- the line, counted from the dark end or (s_inv) from the light end, + 512
    signal s_inv  : std_logic := '0';
    signal s_byd, s_smp : std_logic := '0';
    signal s_cnt  : unsigned(9 downto 0) := (others => '0');         -- stops at 512

    -- the processor
    signal c_on   : std_logic := '0';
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
    signal c_go2  : std_logic := '0';                                -- the numbers of the next line may be written
    signal w_x, w_thr, w_low, w_g, w_b, w_da, w_cam, w_nc, w_fc, w_db, w_t0, w_dt, w_md, w_ta, w_td, w_ay, w_by, w_ax, w_bx, w_ra : std_logic;

    -- what it hands out
    signal s_low  : unsigned(11 downto 0) := to_unsigned(512, 12);   -- the dark bound
    signal s_g    : unsigned(11 downto 0) := to_unsigned(364, 12);   -- gain x 256
    signal s_bc   : unsigned(6 downto 0) := to_unsigned(64, 7);      -- the step of the smoothing, x 64 (above 64 it sharpens)
    signal s_cam  : unsigned(6 downto 0) := to_unsigned(64, 7);      -- camera strength, 0 .. 64
    signal s_nc   : unsigned(6 downto 0) := (others => '0');         -- 64 - that
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s
    signal s_ay   : signed(15 downto 0) := (others => '0');          -- place of sheet 0 down, rows 7.9; the next sheet's step, 3.10
    signal s_by   : signed(12 downto 0) := (others => '0');
    signal s_da   : unsigned(13 downto 0) := (others => '0');        -- a turn's step of sheet 0's place across, 1.13, and of the sheets' distance, 0.16
    signal s_db   : unsigned(11 downto 0) := (others => '0');
    signal s_t0   : signed(13 downto 0) := (others => '0');          -- level of sheet 0 and the step to the next one, 4096 = 1
    signal s_dt   : signed(12 downto 0) := (others => '0');
    signal s_own  : std_logic := '0';                                -- the lines take the scene's colour
    signal t_wa   : unsigned(8 downto 0) := (others => '0');         -- tables: address, which of the four
    signal t_sl   : std_logic_vector(3 downto 0) := "0001";
    signal t_ra   : unsigned(7 downto 0) := (others => '0');         -- the constant table: address, read now
    signal t_rd   : std_logic := '0';

    -- the turns
    signal g_go1, g_go2, g_go3 : std_logic := '0';
    signal e_k, e_up, e_end, e_up1 : unsigned(2 downto 0) := (others => '0');
    signal e_run, e_rq, e_rr : std_logic := '0';
    signal e_off, z_end : std_logic;
    signal a_x    : signed(20 downto 0) := (others => '0');          -- place of sheet 0 across, columns 8.13; the next sheet's step, 4.16
    signal b_x    : signed(19 downto 0) := (others => '0');
    signal q_x    : signed(17 downto 0) := (others => '0');          -- c1: the sheet's place, columns 8.10 and rows 7.10
    signal q_y    : signed(16 downto 0) := (others => '0');
    signal x2_i   : signed(7 downto 0) := (others => '0');           -- c2
    signal x2_f, x3_f : unsigned(5 downto 0) := (others => '0');
    signal y2     : unsigned(11 downto 0) := (others => '0');
    signal y2_o   : std_logic := '0';
    signal x3     : unsigned(6 downto 0) := (others => '0');         -- c3
    signal p3     : unsigned(5 downto 0) := (others => '0');
    signal i3     : std_logic_vector(8 downto 0) := (others => '0'); -- the column's lowest bit, at c3 .. c11
    signal e2_f, e3_f : std_logic := '0';
    signal y3_t, y3_b, y4_t, y4_b : std_logic := '0';
    signal m_a0, m_a1, m_a3 : unsigned(9 downto 0) := (others => '0');    -- c4
    signal s4_s   : unsigned(1 downto 0) := "00";
    signal s5_a, s5_b, s5_c : unsigned(1 downto 0) := "00";
    signal m6_a, m6_b, m6_c : unsigned(11 downto 0) := (others => '0');   -- c6: three rows of one column
    type t_u3 is array (natural range <>) of unsigned(2 downto 0);
    signal y_uh   : t_u3(3 to 9) := (others => (others => '0'));     -- place in the cell down: upper three bits, lower three bits
    signal y_ul   : t_u3(3 to 8) := (others => (others => '0'));

    -- the spline down (c7 .. c11) and across (c12 .. c16)
    signal d7_d, d8_d : signed(12 downto 0) := (others => '0');
    signal d7_e, d8_e : signed(13 downto 0) := (others => '0');
    signal d7_m, d8_m, d9_m : unsigned(12 downto 0) := (others => '0');
    signal d8_s, d9_s : signed(14 downto 0) := (others => '0');
    signal d9_t, d10_t : signed(15 downto 0) := (others => '0');
    signal d10_v, d11_v : unsigned(13 downto 0) := (others => '0');
    signal d10_s, d11_s : signed(8 downto 0) := (others => '0');
    signal l_v, m_v : unsigned(11 downto 0) := (others => '0');      -- c11: the two columns before
    signal l_s, m_s : signed(8 downto 0) := (others => '0');
    signal u11    : unsigned(5 downto 0) := (others => '0');
    signal s_std  : std_logic_vector(47 downto 0) := (others => '0');
    signal s_sta  : unsigned(7 downto 0);
    signal u12, u13 : unsigned(5 downto 0) := (others => '0');
    signal u14    : unsigned(5 downto 0) := (others => '0');
    signal u15    : unsigned(2 downto 0) := (others => '0');
    signal a12_d, a13_d : signed(12 downto 0) := (others => '0');
    signal a12_e, a13_e : signed(13 downto 0) := (others => '0');
    signal a12_m, a13_m, a14_m : unsigned(12 downto 0) := (others => '0');
    signal a13_s, a14_s : signed(14 downto 0) := (others => '0');
    signal a14_t, a15_t : signed(15 downto 0) := (others => '0');
    signal a15_v, a16_v : unsigned(13 downto 0) := (others => '0');
    signal g12_p, g12_n, g13_p : signed(8 downto 0) := (others => '0');
    signal g13_d  : signed(9 downto 0) := (others => '0');
    signal g14_y  : signed(10 downto 0) := (others => '0');
    signal g15_x, g15_y, g16_h, g16_l : unsigned(10 downto 0) := (others => '0');
    signal g15_g, g16_g, g17_g : std_logic_vector(2 downto 0) := (others => '0');
    signal g17_s  : unsigned(10 downto 0) := (others => '0');
    signal g17_m  : std_logic := '0';
    signal s_ova  : unsigned(8 downto 0);

    -- distance (c16 .. c22)
    signal s_th   : signed(13 downto 0) := (others => '0');          -- c16: the sheet's level
    signal d17, d18, d19 : signed(14 downto 0) := (others => '0');
    signal f17, f18, f19, f20, f21 : std_logic := '0';               -- too far to be worked out
    signal r_e, r_m : unsigned(2 downto 0) := (others => '0');
    signal d20    : signed(11 downto 0) := (others => '0');
    signal d20_n  : std_logic := '0';                                -- its sign once more, turned round (a sum may not use one signal twice)
    signal r20    : unsigned(2 downto 0) := (others => '0');
    signal d21    : signed(13 downto 0) := (others => '0');
    signal d22    : signed(7 downto 0) := (others => '0');           -- distance to the line, 1/4 pixel
    signal c22    : std_logic_vector(5 downto 0) := (others => '0'); -- the same in steps of 4 pixels, for the wide glow
    type t_l3 is array (natural range <>) of unsigned(2 downto 0);
    signal l_r    : t_l3(18 to 22) := (others => (others => '0'));   -- light on the edge

    -- eight distances side by side (t69), the least of them (t73)
    type t_na is array (0 to 7) of signed(10 downto 0);
    type t_ns is array (0 to 7) of signed(8 downto 0);
    type t_nb is array (natural range <>) of unsigned(6 downto 0);
    type t_n1 is array (natural range <>) of unsigned(0 downto 0);
    type t_n2 is array (natural range <>) of unsigned(1 downto 0);
    signal n_a    : t_na := (others => (others => '0'));
    signal n_s    : t_ns := (others => (others => '0'));
    signal n_l, n70_l : t_l3(0 to 7) := (others => (others => '0'));
    signal n70    : t_nb(0 to 7) := (others => (others => '0'));
    signal n71    : t_nb(0 to 3) := (others => (others => '0'));
    signal n71_p  : t_n1(0 to 3) := (others => (others => '0'));
    signal n71_l  : t_l3(0 to 3) := (others => (others => '0'));
    signal n72    : t_nb(0 to 1) := (others => (others => '0'));
    signal n72_p  : t_n2(0 to 1) := (others => (others => '0'));
    signal n72_l  : t_l3(0 to 1) := (others => (others => '0'));
    signal n_ya, n_ca : unsigned(8 downto 0) := (others => '0');     -- t73: where it stands in the tables
    signal n73_yl, n74_yl, n75_yl : unsigned(2 downto 0) := (others => '0');

    -- the wide glow: sums over the sheets, one every eight pixels, and straight ramps between them
    signal f_par  : std_logic := '0';
    signal f_y    : unsigned(7 downto 0) := (others => '0');         -- c24
    signal f_c    : signed(7 downto 0) := (others => '0');
    signal f23_i, f_in : std_logic := '0';
    signal f_ys   : unsigned(9 downto 0) := (others => '0');
    signal f_cs   : signed(10 downto 0) := (others => '0');
    signal r_y    : unsigned(12 downto 0) := (others => '0');
    signal r_u, r_v : signed(14 downto 0) := (others => '0');
    signal r_ys   : signed(10 downto 0) := (others => '0');
    signal r_us, r_vs : signed(11 downto 0) := (others => '0');
    signal h_ca, h_cb, h_a, h_b : unsigned(2 downto 0) := (others => '0');   -- sheets that lie over this place: even, odd ones
    signal h_x, h_y : unsigned(7 downto 0) := (others => '0');       -- the two hatchings
    signal h_sa, h_sb : std_logic := '0';
    signal h_n    : unsigned(3 downto 0) := (others => '0');

    -- a pixel (t75 .. t80)
    signal p75_y  : unsigned(7 downto 0) := (others => '0');
    signal p75_c  : signed(7 downto 0) := (others => '0');
    signal p75_l  : std_logic := '0';                                -- on the line itself
    signal p76_y  : unsigned(10 downto 0) := (others => '0');
    signal p77_y, p78_y, p79_y : unsigned(11 downto 0) := (others => '0');
    signal p76_c, p77_c, p78_c : signed(10 downto 0) := (others => '0');
    signal p79_c  : signed(11 downto 0) := (others => '0');
    signal p77_l, p77_h : signed(10 downto 0) := (others => '0');
    signal p_ly   : unsigned(8 downto 0) := (others => '0');
    signal p_cb   : signed(9 downto 0) := (others => '0');

    -- the scene's own colour
    signal o1_c   : signed(9 downto 0) := (others => '0');
    signal o1_s   : unsigned(1 downto 0) := "00";
    signal o_sh   : unsigned(1 downto 0);
    signal o_hf   : std_logic;
    signal o2_c   : signed(7 downto 0) := (others => '0');
    signal o_f, o_g, o_h1, o_h2 : signed(11 downto 0) := (others => '0');
    signal o_ld, o_sm : std_logic := '0';

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- the engine's light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- its colour, Cb and Cr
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
        variable v_h  : signed(11 downto 0);
        variable v_n  : std_logic;
    begin
        if rising_edge(clk) then
            -- the three phases at the line's start (1024 a period; the map's row count is the height)
            v_y  := k_fy(21 downto 10);
            if z_run = '1' then v_y(11 downto 6) := "101101"; end if;            -- (after a field: the last rows)
            o_ra <= shift_right(v_y, 2) + s_fc(11 downto 0);
            o_rb <= not shift_right(v_y, 1) - s_fc(11 downto 0);
            o_rc <= shift_right(v_y, 1) + s_fc(12 downto 1);

            if g_go = '1' then
                o_ph <= "00";
            else
                o_ph <= o_ph + 1;
            end if;
            if g_avid = '0' and (c_run = '0' or c_pre = '0') then                -- (also in the lines after a field, for s_hv)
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
                v_h  := resize(o_acc, 12) + shift_left(resize(o_acc, 12), 2);        -- the program's own hills: five times the sum of the waves
                s_hv <= (not v_h(11)) & unsigned(v_h(10 downto 0));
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
    -- The ring. Written with light and avid at t5, colour at t3 (so it is two pixels ahead), syncs at t2; read so that light and avid are
    -- at C_P - 4 in s_lvq. s_lvq(2) = the pixel's number is odd; right from two pixels before the line on, where the first colours are.
    ---------------------------------------------------------------------------
    p_rlv : process(clk)
        variable v_x : std_logic;
    begin
        if rising_edge(clk) then
            v_x   := not s_par and not g_go;
            s_par <= v_x;
            r_lv(to_integer(s_wp)) <= std_logic_vector(s5_y) & s3_u & s3_v & s_av(5) & v_x & s2_vs & s2_hs;
            s_lvq <= r_lv(to_integer(s_wp - (C_P - 10)));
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
    p_av(C_P - 4) <= s_lvq(3);

    ---------------------------------------------------------------------------
    -- Camera strength: light + (own - light) (64 - K6) / 64, colour x K6 / 64. The program's own picture s_ow goes in beside the pixel at
    -- C_P - 3; it has no colour. One multiplier for the colours: Cb of the even pixel, Cr of the odd one, both held for a pair (2k - 1, 2k).
    ---------------------------------------------------------------------------
    p_cam : process(clk)
        variable v_y : signed(17 downto 0);
        variable v_c : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            -- C_P - 3
            l0_y <= unsigned(s_lvq(31 downto 22));
            if s_lvq(2) = '0' then
                l0_c <= signed(s_lvq(21 downto 13));
            else
                l0_c <= signed(s_lvq(12 downto 4));
            end if;
            -- C_P - 2
            l1_y  <= l0_y;
            l1_d  <= f_s(s_ow) - f_s(l0_y);
            l1_ca <= f_mul(l0_c, s_cam(2 downto 0));
            l1_cb <= f_mul(l0_c, s_cam(6 downto 3));
            -- C_P - 1
            l2_y  <= l1_y;
            l2_pa <= f_mul(l1_d, s_nc(2 downto 0));
            l2_pb <= f_mul(l1_d, s_nc(6 downto 3));
            v_c   := resize(l1_ca, 16) + shift_left(resize(l1_cb, 16), 3);
            l2_c  <= v_c(14 downto 6);
            -- C_P
            v_y  := resize(l2_pa, 18) + shift_left(resize(l2_pb, 18), 3);
            l_y  <= unsigned(signed(l2_y) + v_y(15 downto 6));
            l3_c <= l2_c;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The cell clock, and the lines of a row of cells.
    -- A row's first line (k_l0) does pass B of the row two above, its second (k_l1) pass A of the row above, whose cells are
    -- complete; its own cells are taken from the second line on.
    ---------------------------------------------------------------------------
    k_nx <= k_fy + resize(s_inc, 22);

    p_cell : process(clk)
        variable v_ls : unsigned(1 downto 0);
    begin
        if rising_edge(clk) then
            c_end <= '0';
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
                if c_h = 8 and c_run = '1' and c_g(6) = '1' and c_g(4) = '1' then   -- one cell after the last
                    c_run <= '0';
                    c_v1  <= '0';
                    c_end <= '1';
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
            if s_fld = '1' then
                k_fy <= (others => '0');
                k_l0 <= '1';
                k_l1 <= '0';
                k_r1 <= '0';
                k_r2 <= '0';
                k_ls <= (others => '0');
                k_ln <= (others => '0');
            elsif c_end = '1' and c_pre = '0' then
                k_fy <= k_nx;
                k_l0 <= k_nx(16) xor k_fy(16);
                k_l1 <= k_l0;
                if k_nx(16) /= k_fy(16) then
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

            -- which pass (after a field: see p_rows)
            if z_run = '1' then
                q_a <= z_n(1);
                q_b <= not z_n(1);
            else
                q_a <= k_l1 and k_r1;
                q_b <= k_l0 and k_r2;
            end if;
            q_top <= not k_r2 and not z_run;                                    -- the first row loads the states
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- No line mixes two fields. The map is a ring of 48 rows: row r of this field goes where row r - 3 of the last one stood, and it waits
    -- in a queue of five rows until row r + 7 begins; so while row L is drawn the last field's rows from L - 9 on are all there, and the
    -- sheets read at most 8 rows above the line. A row is moved in the blanking before a row's first line. After the last line:
    -- move, B 43, A 44, move, B 44, move the last five; then the ring starts three rows earlier.
    ---------------------------------------------------------------------------
    e_off <= '1' when e_k = 0 and e_rq = '0' and e_rr = '1' else '0';
    z_end <= z_q and not z_run;                                                 -- the last rows are in, the processor may set new levels

    p_rows : process(clk)
        variable v_sum : unsigned(13 downto 0);
        variable v_st  : signed(12 downto 0);
    begin
        if rising_edge(clk) then
            c_go <= '0';
            x_go <= '0';
            z_q  <= z_run;
            if s_av(5) = '1' and s_av(6) = '0' then
                z_run <= '0';
            elsif s_fld = '1' then
                z_run <= '1';
                z_n   <= (others => '0');
                x_go  <= '1';
            elsif z_run = '1' then
                if c_end = '1' or x_end = '1' then                              -- z_n = the step that has just ended
                    z_n <= z_n + 1;
                    case to_integer(z_n) is
                        when 0 | 1 | 3 => c_go  <= '1';
                        when 9         => z_run <= '0';
                        when others    => x_go  <= '1';
                    end case;
                end if;
            elsif e_off = '1' and k_l0 = '1' and q_f = '1' then
                x_go <= '1';
            end if;
            if e_k = 0 then                                                     -- (a turn after the engine's last one)
                e_rq <= e_run;
                e_rr <= e_rq;
            end if;

            if z_end = '1' then
                q_w    <= (others => '0');
                q_r    <= (others => '0');
                q_f    <= '0';
                x_r    <= (others => '0');
                s_base <= f_m3(s_base);
            else
                if c_end = '1' and q_b = '1' then
                    if q_w = 4 then
                        q_w <= (others => '0');
                        q_f <= '1';
                    else
                        q_w <= q_w + 1;
                    end if;
                end if;
                if x_end = '1' then
                    x_r <= x_r + 1;
                    if q_r = 4 then q_r <= (others => '0'); else q_r <= q_r + 1; end if;
                end if;
            end if;

            -- a row on its way: read with its column at c2, the new one is half the old one of the same row, half the queue's; written at c7
            x_d   <= x_d(5 downto 1) & x_run;
            x_end <= x_d(6) and not x_d(5);
            if x_go = '1' then
                x_run <= '1';
                x_c   <= (others => '0');
                x_w   <= (others => '0');
            else
                if x_run = '1' then
                    x_c <= x_c + 1;
                    if x_c(6) = '1' and x_c(3 downto 0) = "1111" then
                        x_run <= '0';
                    end if;
                end if;
                if x_d(5) = '1' then
                    x_w <= x_w + 1;
                end if;
            end if;
            if x_d(1) = '1' then
                x_p <= f_m3(p3);
            end if;
            case to_integer(q_r) is
                when 0 | 3  => x_qa <= '0' & x3;
                when 1 | 4  => x_qa <= '1' & x3;
                when others => x_qa <= f_th(x3);
            end case;
            if q_r(2) = '1' or q_r = 3 then
                x_q <= unsigned(s_cbq(11 downto 0));
            else
                x_q <= unsigned(s_quq(11 downto 0));
            end if;
            x_df <= signed(resize(x_q, 13)) - signed(resize(m6_b, 13));         -- (13 bits hold it)
            x_m  <= m6_b;
            x_wd <= s_sw(0) or s_vc(1) or s_il;                                 -- (more noise: Finer, and where a cell has fewer samples)
            if (x_df(12 downto 7) = "000000" or x_df(12 downto 7) = "111111") and (x_df(6) = x_df(12) or x_wd = '1') then
                v_st := resize(x_df(12 downto 2), 13);                          -- a small change: an eighth of it, rounded
            else
                v_st := x_df;                                                   -- a half
            end if;
            v_sum := ('0' & x_m & '1') + unsigned(resize(v_st, 14));
            s_mwd <= std_logic_vector(v_sum(12 downto 1));
            s_mwa <= f_ba(x_p(5 downto 2), x_w);
            s_mwe <= (others => '0');
            s_mwe(to_integer(x_p(1 downto 0))) <= x_d(5);
        end if;
    end process;

    p_map : process(clk)
    begin
        if rising_edge(clk) then
            if s_mwe(0) = '1' then r_m0(to_integer(s_mwa)) <= s_mwd; end if;
            s_mq0 <= r_m0(to_integer(m_a0));
            if s_mwe(1) = '1' then r_m1(to_integer(s_mwa)) <= s_mwd; end if;
            s_mq1 <= r_m1(to_integer(m_a1));
            if s_mwe(2) = '1' then r_m2(to_integer(s_mwa)) <= s_mwd; end if;
            s_mq2 <= r_m2(to_integer(m_a1));
            if s_mwe(3) = '1' then r_m3(to_integer(s_mwa)) <= s_mwd; end if;
            s_mq3 <= r_m3(to_integer(m_a3));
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
                s_cwd <= "000" & std_logic_vector(x_v);
                s_cwe <= '1';
            elsif q(9) = '1' and q_a = '1' then
                s_cwa <= f_th(s_cw);
                s_cwd <= "000" & std_logic_vector(x_v);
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
    --   B, right to left:  3 buffer -> step back    6, 7 less the dark bound, x gain    11 camera strength, toward s_hv    14 into the queue
    -- The steps may go beyond their mark (S7 = Finer: step x 64 above 64), so the numbers on the way are 13 bits, 2048 = 0.
    -- A finished cell lies between 8 and 4087: the splines round down and must not pass 0 or 4096.
    ---------------------------------------------------------------------------
    s_cb0 <= c_g when q_a = '1' else (not c_g) + 80;
    x_pr  <= shift_left(resize(x_ph, 21), 3) + x_pl;

    p_pas : process(clk)
        variable v_t, v_s, v_m : unsigned(12 downto 0);
        variable v_ld : std_logic;
        variable v_r  : signed(14 downto 0);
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
            if q(2) = '1' then s_bq <= unsigned(s_cbq(12 downto 0)); end if;

            if s_vc(1) = '1' and s_il = '1' then v_m := '0' & s_sm(14 downto 3); else v_m := '0' & s_sm(15 downto 4); end if;
            v_m  := v_m(11) & not v_m(11) & v_m(10 downto 0);
            v_ld := '0';
            v_t  := x_v;
            if q_a = '1' then
                if q(3) = '1' then
                    v_t := v_m; v_s := unsigned(s_ca1(12 downto 0)); v_ld := q_top;
                elsif q(6) = '1' then
                    v_s := unsigned(s_ca1(12 downto 0)); v_ld := q_top;
                else
                    v_s := s_h; v_ld := q_c0;
                end if;
            else
                if q(3) = '1' then
                    v_t := s_bq; v_s := s_h;
                    if c_g = 0 then v_ld := '1'; end if;
                elsif q(6) = '1' then
                    v_s := s_low(11) & not s_low(11) & s_low(10 downto 0);
                else
                    v_t := '0' & s_hv; v_s := '0' & s_w;
                end if;
            end if;
            if q(7) = '0' then
                x_a <= f_s(v_t) - f_s(v_s);
            end if;
            if v_ld = '1' then                                                  -- the first of a row or a column
                x_b <= "1000000";
            elsif q_a = '1' or q(3) = '1' then
                x_b <= s_bc;
            elsif q(6) = '1' then
                x_b <= '0' & s_g(5 downto 0);
            elsif q(7) = '1' then
                x_b <= '0' & s_g(11 downto 6);
            else
                x_b <= s_nc;
            end if;
            x_s0 <= v_s;
            x_s1 <= x_s0;
            x_pl <= f_mul(x_a, x_b(2 downto 0));
            x_ph <= f_mul(x_a, x_b(6 downto 3));
            v_r  := signed(unsigned'('0' & x_s1 & '1')) + x_pr(19 downto 5);
            x_v  <= unsigned(v_r(13 downto 1));

            if (q_a = '1' and q(12) = '1') or (q_a = '0' and q(6) = '1') then
                s_h <= x_v;
            end if;

            -- levels
            if q(8) = '1' then
                s_pl <= x_pr(19 downto 6);
            end if;
            if q(9) = '1' then
                s_gs <= resize(s_pl, 21) + x_pr;
            end if;
            v_w := unsigned(s_gs(13 downto 2));
            if s_gs(20) = '1' or (s_gs(19 downto 14) = "000000" and v_w(11 downto 3) = "000000000") then
                v_w(11 downto 3) := "000000001";
            elsif s_gs(19 downto 14) /= "000000" or v_w(11 downto 3) = "111111111" then
                v_w(11 downto 3) := "111111110";
            end if;
            if q(10) = '1' then
                s_w <= v_w;
            end if;

            -- into the buffer, into the queue
            s_bwd <= "000" & std_logic_vector(x_v);
            s_bwe <= '0';
            s_que <= '0';
            if q_a = '1' then
                s_bwa <= f_th(s_cw);
                s_bwe <= q(12);
            else
                case to_integer(q_w) is
                    when 0 | 3  => s_bwa <= '0' & s_cw;
                    when 1 | 4  => s_bwa <= '1' & s_cw;
                    when others => s_bwa <= f_th(s_cw);
                end case;
                if q_w(2) = '1' or q_w = 3 then
                    s_bwe <= q(14);
                else
                    s_que <= q(14);
                end if;
            end if;
        end if;
    end process;

    s_cba <= f_th(s_cb0) when q(1) = '1' else x_qa;

    p_rcb : process(clk)
    begin
        if rising_edge(clk) then
            if s_bwe = '1' then
                r_cb(to_integer(s_bwa)) <= s_bwd;
            end if;
            s_cbq <= r_cb(to_integer(s_cba));
        end if;
    end process;

    p_rqu : process(clk)
    begin
        if rising_edge(clk) then
            if s_que = '1' then
                r_qu(to_integer(s_bwa)) <= s_bwd;
            end if;
            s_quq <= r_qu(to_integer(x_qa));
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
            if (x_v(12 downto 2) xor (10 downto 0 => s_inv)) < s_thr then
                s_byd <= '1';
            end if;
            if w_thr = '1' then
                s_cnt <= (others => '0');
                s_thr <= unsigned(std_logic_vector'(c_a(14) & not c_a(14) & std_logic_vector(c_a(13 downto 5))));
                s_inv <= c_xr(0);
            elsif s_smp = '1' and s_byd = '1' and s_cnt(9) = '0' then
                s_cnt <= s_cnt + 1;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The processor. Four clocks an instruction: address of the instruction, instruction, address of the number, number; it is used in the
    -- first clock of the next one, which waits while a multiplication (32) or a shift (2 a place) runs. Starts over when the
    -- last rows of a field are done.
    -- The numbers of a line (the outputs with c_ir(5)) wait until the line before is over.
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
            if z_end = '1' or e_off = '1' then                                  -- the engine has done with the line
                c_go2 <= '1';
            elsif w_bx = '1' then
                c_go2 <= '0';
            end if;

            -- numbers from outside (.in)
            case to_integer(c_ad(4 downto 0)) is
                when 0      => c_in <= '0' & registers_in(0) & "00000";
                when 1      => c_in <= '0' & registers_in(1) & "00000";
                when 2      => c_in <= '0' & registers_in(2) & "00000";
                when 3      => c_in <= '0' & registers_in(3) & "00000";
                when 4      => c_in <= '0' & registers_in(4) & "00000";
                when 5      => c_in <= '0' & registers_in(5) & "00000";
                when 6      => c_in <= x"00" & "000" & s_sw;
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= "000000" & std_logic_vector(s_cnt);
                when 9      => c_in <= '0' & std_logic_vector(k_nx(21 downto 7));
                when 10     => c_in <= x"000" & "00" & s_vc;
                when 11     => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 12     => c_in <= s_stq(11 downto 0) & "0000";              -- the constant table's four numbers
                when 13     => c_in <= s_stq(23 downto 12) & "0000";
                when 14     => c_in <= s_stq(35 downto 24) & "0000";
                when 15     => c_in <= s_stq(47 downto 36) & "0000";
                when 16     => c_in <= s_stq(41 downto 36) & "0000000000";
                when others => c_in <= (others => '-');
            end case;

            c_we <= '0';
            c_ow <= '0';
            c_ex <= '0';
            if z_end = '1' then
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
                        if c_go2 = '1' or c_ir(15 downto 14) /= "10" or c_ir(9) = '0' or c_ir(5) = '0' then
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
    w_b   <= c_ow and c_ir(8) and c_ir(0);
    w_da  <= c_ow and c_ir(7) and c_ir(4);
    w_cam <= c_ow and c_ir(7) and c_ir(3);
    w_nc  <= c_ow and c_ir(7) and c_ir(2);
    w_fc  <= c_ow and c_ir(7) and c_ir(1);
    w_db  <= c_ow and c_ir(7) and c_ir(0);
    w_t0  <= c_ow and c_ir(6) and c_ir(4);
    w_dt  <= c_ow and c_ir(6) and c_ir(3);
    w_md  <= c_ow and c_ir(6) and c_ir(2);
    w_ta  <= c_ow and c_ir(6) and c_ir(1);
    w_td  <= c_ow and c_ir(6) and c_ir(0);
    w_ay  <= c_ow and c_ir(5) and c_ir(4);
    w_by  <= c_ow and c_ir(5) and c_ir(3);
    w_ax  <= c_ow and c_ir(5) and c_ir(2);
    w_bx  <= c_ow and c_ir(5) and c_ir(1);
    w_ra  <= c_ow and c_ir(5) and c_ir(0);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x   = '1' then c_xr  <= std_logic_vector(c_a(1 downto 0)); end if;
            if w_low = '1' then s_low <= unsigned(c_a(14 downto 3)); end if;
            if w_g   = '1' then s_g   <= unsigned(c_a(15 downto 4)); end if;
            if w_b   = '1' then s_bc  <= unsigned(c_a(14 downto 8)); end if;
            if w_cam = '1' then s_cam <= unsigned(c_a(15 downto 9)); end if;
            if w_nc  = '1' then s_nc  <= unsigned(c_a(15 downto 9)); end if;
            if w_fc  = '1' then s_fc  <= unsigned(c_a(12 downto 0)); end if;
            if w_da  = '1' then s_da  <= unsigned(c_a(13 downto 0)); end if;
            if w_db  = '1' then s_db  <= unsigned(c_a(11 downto 0)); end if;
            if w_t0  = '1' then s_t0  <= c_a(13 downto 0); end if;
            if w_dt  = '1' then s_dt  <= c_a(12 downto 0); end if;
            if w_md  = '1' then s_own <= c_a(4); end if;
            if w_ay  = '1' then s_ay  <= c_a(15 downto 0); end if;
            if w_by  = '1' then s_by  <= c_a(12 downto 0); end if;
            if w_ta  = '1' then
                t_wa <= unsigned(c_a(8 downto 0));
                t_sl <= "0001";
            elsif w_td = '1' then
                t_sl <= t_sl(2 downto 0) & t_sl(3);
            end if;
            if w_ra = '1' then                                                  -- (from 512 on: the profile, 192 .. 255)
                t_ra <= unsigned(c_a(7 downto 0)) or (c_a(9) & c_a(9) & "000000");
                t_rd <= '1';
            elsif e_up = 1 and e_k = 7 then                                     -- (the engine reads its first state a clock later)
                t_rd <= '0';
            end if;
        end if;
    end process;

    -- its tables: one address, then four numbers, 32 = 1
    p_tab : process(clk)
    begin
        if rising_edge(clk) then
            if w_td = '1' and t_sl(2) = '1' then r_ny(to_integer(t_wa)) <= std_logic_vector(c_a(12 downto 5)); end if;
            s_nyq <= r_ny(to_integer(n_ya));
            if w_td = '1' and t_sl(3) = '1' then r_nc(to_integer(t_wa)) <= std_logic_vector(c_a(12 downto 5)); end if;
            s_ncq <= r_nc(to_integer(n_ca));
            if w_td = '1' and t_sl(0) = '1' then r_fy(to_integer(t_wa)) <= std_logic_vector(c_a(12 downto 5)); end if;
            s_fyq <= r_fy(to_integer(f_k(e_k, 22) & unsigned(c22)));
            if w_td = '1' and t_sl(1) = '1' then r_fc(to_integer(t_wa)) <= std_logic_vector(c_a(12 downto 5)); end if;
            s_fcq <= r_fc(to_integer(f_k(e_k, 22) & unsigned(c22(5 downto 1)) & f_par));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The engine. Eight sheets take turns, one evaluation a clock: sheet k is worked out at the pixels k, k + 8, k + 16 ..
    -- cN = N clocks after a sheet's turn begins. At c0 the counter e_k holds its number; a turn of all eight lasts eight clocks. Pixel x is at
    -- c0 in clock x + 39 of the line. Five turns of run-up at x = -8 + k: two only fetch columns, three are whole.
    ---------------------------------------------------------------------------
    p_turn : process(clk)
        variable v_s : std_logic;
    begin
        if rising_edge(clk) then
            g_go1 <= g_go;
            g_go2 <= g_go1;
            g_go3 <= g_go2;
            v_s := '0';
            if g_go3 = '1' then
                e_k   <= (others => '0');
                e_up  <= (others => '0');
                e_end <= (others => '0');
                e_run <= '1';
            else
                e_k <= e_k + 1;
                if e_k = 7 and e_run = '1' then
                    if e_up /= 7 then e_up <= e_up + 1; end if;
                    if e_up >= 3 then v_s := '1'; end if;
                    if g_avid = '0' then
                        e_end <= e_end + 1;
                        if e_end = 5 then e_run <= '0'; end if;
                    end if;
                end if;
            end if;

            if w_ax = '1' then
                a_x <= c_a(15 downto 0) & "00000";
            elsif v_s = '1' then
                a_x <= a_x + f_s(s_da);
            end if;
            if w_bx = '1' then
                b_x <= c_a(15 downto 0) & "0000";
            elsif v_s = '1' then
                b_x <= b_x - f_s(s_db);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- c1 .. c6: the place of the sheet, mirrored back in at the picture's edges, and three rows of the map in the column to the right of it
    -- (in the first turn the one to the left, in the second its own)
    ---------------------------------------------------------------------------
    p_place : process(clk)
        variable v_o  : signed(7 downto 0);
        variable v_n, v_h, v_i : std_logic;
        variable v_c  : unsigned(6 downto 0);
        variable v_b, v_y : unsigned(5 downto 0);
        variable v_p, v_q : unsigned(3 downto 0);
        variable v_s  : unsigned(1 downto 0);
        variable v_e  : std_logic;
    begin
        if rising_edge(clk) then
            -- c1
            if e_k = 0 then
                q_x <= a_x(20 downto 3);
                q_y <= s_ay & '0';
            else
                q_x <= q_x + resize(b_x(19 downto 6), 18);
                q_y <= q_y + resize(s_by, 17);
            end if;
            e_up1 <= e_up;

            -- c2
            v_o := "0000000" & '1';
            if e_up1 = 0 then v_o := (others => '1'); elsif e_up1 = 1 then v_o := (others => '0'); end if;
            x2_i <= q_x(17 downto 10) + v_o;
            x2_f <= unsigned(q_x(9 downto 4));
            v_n := q_y(16);
            v_h := not v_n and q_y(15) and (q_y(14) or (q_y(13) and q_y(12) and (q_y(11) or q_y(10))));    -- 45 or more
            v_i := v_n or v_h;
            y2(5 downto 0) <= unsigned(q_y(9 downto 4)) xor (5 downto 0 => v_i);
            if x_go = '1' or x_run = '1' then
                y2(11 downto 6) <= x_r;
                y2_o <= '0';
            else
                y2(11 downto 6) <= unsigned(q_y(15 downto 10)) xor (5 downto 0 => v_i);
                y2_o <= v_h;                                                    -- (63 - it, and 26 more: 89 - row)
            end if;
            v_e := '0';
            if e_up1 = 1 or e_up1 = 2 then v_e := '1'; end if;
            e2_f <= v_e;

            -- c3
            v_c := unsigned(x2_i(6 downto 0));
            v_h := v_c(6) and (v_c(5) or v_c(4));                               -- 80 or more
            v_i := x2_i(7) or v_h;
            if x_run = '1' then
                x3 <= x_c;
            else
                x3(4 downto 0) <= v_c(4 downto 0) xor (4 downto 0 => v_i);
                if x2_i(7) = '1' then
                    x3(6 downto 5) <= not v_c(6 downto 5);
                elsif v_h = '1' then
                    x3(6 downto 5) <= (not v_c(5)) & v_c(5);
                else
                    x3(6 downto 5) <= v_c(6 downto 5);
                end if;
            end if;
            x3_f <= x2_f;
            v_y  := y2(11 downto 6);
            v_b  := s_base;
            if y2_o = '1' then v_b := f_a3(s_base, "011010"); end if;
            p3   <= f_a3(v_b, v_y);
            y3_t <= '0';
            y3_b <= '0';
            if v_y = 0 then y3_t <= '1'; end if;
            if (y2_o = '0' and v_y = 44) or (y2_o = '1' and v_y = 18) then y3_b <= '1'; end if;
            y_uh(3) <= y2(5 downto 3);
            y_ul(3) <= y2(2 downto 0);
            for i in 4 to 9 loop y_uh(i) <= y_uh(i - 1); end loop;
            for i in 4 to 8 loop y_ul(i) <= y_ul(i - 1); end loop;
            i3   <= i3(7 downto 0) & x2_i(0);
            e3_f <= e2_f;

            -- c4
            v_p := p3(5 downto 2);
            v_s := p3(1 downto 0);
            m_a1 <= f_ba(v_p, x3);
            v_q := v_p;
            if v_s = 3 then if v_p = 11 then v_q := (others => '0'); else v_q := v_p + 1; end if; end if;
            m_a0 <= f_ba(v_q, x3);
            v_q := v_p;
            if v_s = 0 then if v_p = 0 then v_q := "1011"; else v_q := v_p - 1; end if; end if;
            m_a3 <= f_ba(v_q, x3);
            s4_s <= v_s;
            y4_t <= y3_t;
            y4_b <= y3_b;

            -- c5 (the numbers are at the RAMs' outputs)
            s5_b <= s4_s;
            if y4_t = '1' then s5_a <= s4_s; else s5_a <= s4_s - 1; end if;
            if y4_b = '1' then s5_c <= s4_s; else s5_c <= s4_s + 1; end if;

            -- c6
            m6_a <= f_m4(s5_a, s_mq0, s_mq1, s_mq2, s_mq3);
            m6_b <= f_m4(s5_b, s_mq0, s_mq1, s_mq2, s_mq3);
            m6_c <= f_m4(s5_c, s_mq0, s_mq1, s_mq2, s_mq3);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- c7 .. c11: the quadratic B-spline down one column, from three rows a, b, c at u = 0 .. 1 in the cell:
    --   slope S = (b - a) + u (a - 2 b + c),   value V = (a + b) / 2 + u ((b - a) + S) / 2.   Three rows of adders a clock.
    -- d8_s, d9_s, d9_t are in halves, d10_v, d11_v in quarters, d11_s in sixteens.
    ---------------------------------------------------------------------------
    p_down : process(clk)
        variable v_l, v_h : unsigned(2 downto 0);
        variable v_s : signed(14 downto 0);
        variable v_v : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            -- c7
            d7_d <= f_s(m6_b) - f_s(m6_a);
            d7_e <= resize(f_s(m6_a), 14) + resize(f_s(m6_c), 14) - resize(f_s(m6_b & '0'), 14);
            d7_m <= resize(m6_a, 13) + resize(m6_b, 13);
            -- c8
            v_h  := y_uh(7);
            d8_s <= f_r3(resize(d7_d & '0', 15), d7_e & '0', v_h);
            d8_d <= d7_d;
            d8_e <= d7_e;
            d8_m <= d7_m;
            -- c9
            v_l  := y_ul(8);
            v_s  := f_r3(d8_s, d8_e(13 downto 2), v_l);
            d9_s <= v_s;
            d9_t <= resize(v_s, 16) + resize(d8_d & '0', 16);
            d9_m <= d8_m;
            -- c10
            v_h  := y_uh(9);
            v_v  := f_r3(signed(d9_m & '1'), d9_t, v_h);
            d10_v <= unsigned(v_v);
            d10_t <= d9_t;
            d10_s <= d9_s(13 downto 5);
            -- c11 (the lower bits of the place are back at c2: a sheet's row is the same in every turn)
            v_l  := y2(2 downto 0);
            v_v  := f_r3(signed(d10_v), d10_t(15 downto 3), v_l);
            d11_v <= unsigned(v_v);
            d11_s <= d10_s;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- A sheet's two columns to the left, {value, slope down} each, and its place in the cell wait in block RAM from turn to turn. When the
    -- next turn's place has passed a column, the new one is shifted in.
    ---------------------------------------------------------------------------
    s_sta <= t_ra when t_rd = '1' else "00000" & f_k(e_k, 9);

    p_rst : process(clk)
    begin
        if rising_edge(clk) then
            r_st(to_integer(f_k(e_k, 12))) <= s_std;
            s_stq <= r_st(to_integer(s_sta));
        end if;
    end process;

    p_state : process(clk)
    begin
        if rising_edge(clk) then
            -- c11
            l_v <= unsigned(s_stq(47 downto 36));
            l_s <= signed(s_stq(35 downto 27));
            m_v <= unsigned(s_stq(26 downto 15));
            m_s <= signed(s_stq(14 downto 6));
            u11 <= unsigned(s_stq(5 downto 0));
            -- c12
            if (i3(0) xor i3(8)) = '1' or e3_f = '1' then
                s_std(47 downto 6) <= std_logic_vector(m_v) & std_logic_vector(m_s) & std_logic_vector(d11_v(13 downto 2)) & std_logic_vector(d11_s);
            else
                s_std(47 downto 6) <= std_logic_vector(l_v) & std_logic_vector(l_s) & std_logic_vector(m_v) & std_logic_vector(m_s);
            end if;
            s_std(5 downto 0) <= std_logic_vector(x3_f);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- c12 .. c17: the same spline across, the slope down straight between two columns, and the size of the slope: the larger + 3/8 of the smaller
    -- a14_s is in halves; g14_y, g15_x .. g17_s in fours
    ---------------------------------------------------------------------------
    p_across : process(clk)
        variable v_r : unsigned(11 downto 0);
        variable v_s : signed(14 downto 0);
        variable v_v : signed(13 downto 0);
        variable v_x : unsigned(10 downto 0);
        variable v_f : unsigned(2 downto 0);
    begin
        if rising_edge(clk) then
            -- c12
            v_r   := d11_v(13 downto 2);
            a12_d <= f_s(m_v) - f_s(l_v);
            a12_e <= resize(f_s(l_v), 14) + resize(f_s(v_r), 14) - resize(f_s(m_v & '0'), 14);
            a12_m <= resize(l_v, 13) + resize(m_v, 13);
            u12   <= u11;
            if u11(5) = '1' then
                g12_p <= m_s; g12_n <= d11_s;
            else
                g12_p <= l_s; g12_n <= m_s;
            end if;
            -- c13
            a13_s <= f_r3(resize(a12_d & '0', 15), a12_e & '0', u12(5 downto 3));
            a13_d <= a12_d;
            a13_e <= a12_e;
            a13_m <= a12_m;
            u13   <= u12;
            g13_d <= resize(g12_n, 10) - resize(g12_p, 10);
            g13_p <= g12_p;
            -- c14
            v_s   := f_r3(a13_s, a13_e(13 downto 2), u13(2 downto 0));
            v_f   := (not u13(5)) & u13(4 downto 3);
            a14_s <= v_s;
            a14_t <= resize(v_s, 16) + resize(a13_d & '0', 16);
            a14_m <= a13_m;
            u14   <= u13;
            g14_y <= f_r3(shift_left(resize(g13_p, 11), 2), g13_d & "00", v_f);
            -- c15
            v_v   := f_r3(signed(a14_m & '1'), a14_t, u14(5 downto 3));
            a15_v <= unsigned(v_v);
            a15_t <= a14_t;
            u15   <= u14(2 downto 0);
            v_x   := unsigned(a14_s(13 downto 3)) xor (10 downto 0 => a14_s(14));
            if s_vc(1) = '1' then                                                -- (SD: a cell is 18 units wide, 24 high)
                v_x := v_x + v_x(10 downto 2);
            end if;
            g15_x <= v_x;
            g15_y <= unsigned(g14_y) xor (10 downto 0 => g14_y(10));
            g15_g(2 downto 1) <= a14_s(14) & g14_y(10);
            -- c16
            v_v   := f_r3(signed(a15_v), a15_t(15 downto 3), u15);
            a16_v <= unsigned(v_v);
            if g15_y > g15_x then
                g16_h <= g15_y; g16_l <= g15_x; g16_g(0) <= '1';
            else
                g16_h <= g15_x; g16_l <= g15_y; g16_g(0) <= '0';
            end if;
            g16_g(2 downto 1) <= g15_g(2 downto 1);
            -- c17
            g17_s <= g16_h + g16_l(10 downto 2) + g16_l(10 downto 3);
            g17_g <= g16_g;
            g17_m <= '0';
            if g16_l > g16_h(10 downto 1) then g17_m <= '1'; end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- c16 .. c22: value less level, over the slope = the distance to the line in quarters of a pixel of the 1080-line picture (inside: above 0)
    ---------------------------------------------------------------------------
    s_ova <= '1' & g17_s(10 downto 3) when g17_s(10 downto 8) /= "000" else '0' & g17_s(7 downto 0);

    p_dist : process(clk)
        variable v_d : signed(14 downto 0);
        variable v_o : std_logic;
        variable v_c : std_logic_vector(5 downto 0);
        variable v_i : std_logic;
        variable v_x : signed(11 downto 0);
        variable v_e : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            -- c16
            if f_k(e_k, 15) = 0 then s_th <= s_t0; else s_th <= s_th + s_dt; end if;
            -- c17. A sheet whose level is beyond 0 .. 1 is not there: far outside
            v_d := f_s(a16_v) - f_s(unsigned(s_th(11 downto 0)) & "00");
            f17 <= '0';
            if s_th(13 downto 12) /= "00" then
                f17 <= '1';
                v_d(14) := not s_sw(3);
            end if;
            d17 <= v_d;
            -- c18, c19
            s_ovq  <= r_ov(to_integer(s_ova));
            l_r(18) <= f_lean(g17_g & g17_m);
            for i in 19 to 22 loop l_r(i) <= l_r(i - 1); end loop;
            d18 <= d17; f18 <= f17;
            r_e <= unsigned(s_ovq(5 downto 3));
            r_m <= unsigned(s_ovq(2 downto 0));
            d19 <= d18; f19 <= f18;
            -- c20
            v_e := d19 & '0';
            v_o := f19;
            case r_e is
                when "000"  => if d19(14 downto 10) /= "00000" and d19(14 downto 10) /= "11111" then v_o := '1'; end if;
                when "001"  => if d19(14 downto 11) /= "0000" and d19(14 downto 11) /= "1111" then v_o := '1'; end if;
                when "010"  => if d19(14 downto 12) /= "000" and d19(14 downto 12) /= "111" then v_o := '1'; end if;
                when "011"  => if d19(14) /= d19(13) then v_o := '1'; end if;
                when others => null;
            end case;
            if r_e(2) = '1' then v_e := shift_right(v_e, 4); end if;
            if r_e(1) = '1' then v_e := shift_right(v_e, 2); end if;
            if r_e(0) = '1' then v_e := shift_right(v_e, 1); end if;
            d20 <= v_e(15) & v_e(10 downto 0);
            d20_n <= not v_e(15);
            r20 <= r_m;
            f20 <= v_o;
            -- c21: x (1 + m / 8), sixteenths of a pixel
            v_x(11) := not d20_n;
            v_x(10 downto 0) := d20(10 downto 0);
            d21 <= f_r3(resize(d20, 14), v_x, r20);
            f21 <= f20;
            -- c22
            if f21 = '1' or (d21(13 downto 9) /= "00000" and d21(13 downto 9) /= "11111") then
                d22 <= (7 => d21(13), others => not d21(13));
            else
                d22 <= d21(9 downto 2);
            end if;
            if f21 = '1' or (d21(13 downto 11) /= "000" and d21(13 downto 11) /= "111") then
                v_c := (5 => d21(13), others => not d21(13));
            else
                v_c := std_logic_vector(d21(11 downto 6));
            end if;
            v_i := s_sw(3);                                                      -- (S10, dark sheets in front: inside is where the picture is darker)
            if s_sw(1) = '1' then v_i := not v_c(5); end if;                     -- (S8, no etching: nothing is inside, only the glow is left)
            c22 <= v_c xor (5 downto 0 => v_i);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- t69 .. t73: eight distances for every pixel, each straight between two of its sheet's samples, eight pixels apart. The eight registers
    -- turn by one place a clock, so that place 0 always holds the sheet whose new sample is there; then the least of the eight.
    ---------------------------------------------------------------------------
    p_near : process(clk)
        variable v_n : signed(8 downto 0);
        variable v_p : unsigned(2 downto 0);
        variable v_a : unsigned(6 downto 0);
        variable v_l : unsigned(2 downto 0);
        variable v_c : unsigned(5 downto 0);
    begin
        if rising_edge(clk) then
            -- t69 (8 bits, 3 more below the point)
            for p in 0 to 6 loop
                n_a(p) <= n_a(p + 1) + resize(n_s(p + 1), 11);
                n_s(p) <= n_s(p + 1);
                n_l(p) <= n_l(p + 1);
            end loop;
            v_n    := resize(d22, 9) - resize(n_a(0)(10 downto 3), 9);
            n_a(7) <= n_a(0) + resize(v_n, 11);
            n_s(7) <= v_n;
            n_l(7) <= l_r(22);
            -- t70
            for p in 0 to 7 loop
                n70(p)   <= unsigned(n_a(p)(9 downto 3)) xor (6 downto 0 => n_a(p)(10));
                n70_l(p) <= n_l(p);
            end loop;
            -- t71
            for i in 0 to 3 loop
                if n70(2 * i + 1) < n70(2 * i) then
                    n71(i) <= n70(2 * i + 1); n71_p(i) <= "1"; n71_l(i) <= n70_l(2 * i + 1);
                else
                    n71(i) <= n70(2 * i);     n71_p(i) <= "0"; n71_l(i) <= n70_l(2 * i);
                end if;
            end loop;
            -- t72
            for i in 0 to 1 loop
                if n71(2 * i + 1) < n71(2 * i) then
                    n72(i) <= n71(2 * i + 1); n72_p(i) <= '1' & n71_p(2 * i + 1); n72_l(i) <= n71_l(2 * i + 1);
                else
                    n72(i) <= n71(2 * i);     n72_p(i) <= '0' & n71_p(2 * i);     n72_l(i) <= n71_l(2 * i);
                end if;
            end loop;
            -- t73: the sheet and its distance as a place in the tables (quarters of a pixel up to 8, then whole ones). Colour: one for two pixels
            if n72(1) < n72(0) then
                v_a := n72(1); v_p := '1' & n72_p(1); v_l := n72_l(1);
            else
                v_a := n72(0); v_p := '0' & n72_p(0); v_l := n72_l(0);
            end if;
            v_p := v_p + f_k(e_k, 25);
            if v_a(6 downto 5) = "00" then v_c := '0' & v_a(4 downto 0); else v_c := '1' & v_a(6 downto 2); end if;
            n_ya   <= v_p & v_c;
            n73_yl <= v_l;
            if f_x(e_k, 72)(0) = '0' then
                n_ca <= v_p & v_c(5 downto 1) & '0';
            else
                n_ca(0) <= '1';
            end if;
            n74_yl <= n73_yl; n75_yl <= n74_yl;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The wide glow and the tint: in every turn the sheets are laid over each other from the back to the front, each dims what is behind it by
    -- an eighth where it covers it. Light, and Cb or Cr in turn; straight ramps from sum to sum.
    ---------------------------------------------------------------------------
    p_fill : process(clk)
        variable v_y  : unsigned(9 downto 0);
        variable v_c  : signed(10 downto 0);
        variable v_ry : unsigned(12 downto 0);
        variable v_ru, v_rv : signed(14 downto 0);
        variable v_t  : std_logic;
    begin
        if rising_edge(clk) then
            if g_go3 = '1' then
                f_par <= '0';
            elsif f_k(e_k, 22) = 7 then
                f_par <= not f_par;
            end if;
            -- c24
            f_y   <= unsigned(s_fyq);
            f_c   <= signed(s_fcq);
            f23_i <= not c22(5);
            f_in  <= f23_i;
            -- the sums
            v_t := '0';
            if f_k(e_k, 24) = 7 then v_t := '1'; end if;
            v_y := f_ys;
            if f_in = '1' then v_y := v_y - f_ys(9 downto 3); end if;
            v_y := v_y + f_y;
            v_c := f_cs;
            if f_in = '1' then v_c := v_c - resize(f_cs(10 downto 3), 11); end if;
            v_c := v_c + f_c;
            f_ys <= v_y;
            f_cs <= v_c;
            if f_k(e_k, 24)(0) = '0' then
                if f_in = '1' then h_ca <= h_ca + 1; end if;
            else
                if f_in = '1' then h_cb <= h_cb + 1; end if;
            end if;
            if v_t = '1' then
                f_ys <= (others => '0');
                f_cs <= (others => '0');
                h_ca <= (others => '0');
                h_cb <= (others => '0');
                h_a  <= h_ca;
                h_b  <= h_cb + unsigned'("" & f_in);
            end if;
            -- the ramps
            v_ry := unsigned(signed(r_y) + resize(r_ys, 13));
            v_ru := r_u + resize(r_us, 15);
            v_rv := r_v + resize(r_vs, 15);
            r_y  <= v_ry;
            r_u  <= v_ru;
            r_v  <= v_rv;
            if v_t = '1' then
                r_ys <= f_s(v_y) - f_s(v_ry(12 downto 3));
                if f_par = '1' then
                    r_us <= resize(v_c, 12) - resize(v_ru(14 downto 4), 12);
                else
                    r_vs <= resize(v_c, 12) - resize(v_rv(14 downto 4), 12);
                end if;
            end if;
            if e_up(2) = '0' or e_up(1 downto 0) = "00" then                    -- nothing whole yet in this line
                r_y  <= (others => '0'); r_ys <= (others => '0');
                r_u  <= (others => '0'); r_us <= (others => '0');
                r_v  <= (others => '0'); r_vs <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The etching: fine slanted lines, 11 units apart (22 at SD), leaning one way on the even sheets, the other way on the odd ones
    ---------------------------------------------------------------------------
    p_etch : process(clk)
        variable v_x, v_y, v_a, v_b : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            v_x := to_unsigned(23, 8);
            if s_vc = "01" then v_x := to_unsigned(35, 8); end if;
            case std_logic_vector'(s_vc & s_il) is
                when "000"  => v_y := to_unsigned(23, 8);
                when "001"  => v_y := to_unsigned(47, 8);
                when "010" | "011" => v_y := to_unsigned(35, 8);
                when "100"  => v_y := to_unsigned(22, 8);
                when "101"  => v_y := to_unsigned(44, 8);
                when "110"  => v_y := to_unsigned(26, 8);
                when others => v_y := to_unsigned(52, 8);
            end case;
            if g_go = '1' then
                h_x <= (others => '0');
            else
                h_x <= h_x + v_x;
            end if;
            if s_fld = '1' then
                h_y <= (others => '0');
            elsif g_go = '1' then
                h_y <= h_y + v_y;
            end if;
            v_a  := h_x + h_y;
            v_b  := h_x - h_y;
            h_sa <= v_a(7);
            h_sb <= v_b(7);
            -- t77
            h_n <= resize(h_a and (2 downto 0 => h_sa), 4) + resize(h_b and (2 downto 0 => h_sb), 4);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The scene's own colour (light 3): the live colour made as strong as if the scene were equally light everywhere, smoothed along the line.
    -- Cb and Cr take turns (at t78 Cb with the even pixels)
    ---------------------------------------------------------------------------
    p_own : process(clk)
        variable v_c : signed(11 downto 0);
        variable v_d : signed(12 downto 0);
        variable v_u : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            -- t79: x 1 or 1.5; t80: x 1/2, 1, 2, 4
            v_u := resize(unsigned(l3_c(7 downto 0)), 9);
            if o_hf = '1' then
                v_u := v_u + unsigned(l3_c(8 downto 1));
            else
                v_u(8) := l3_c(8);
            end if;
            o1_c(9) <= l3_c(8);
            o1_c(8 downto 0) <= signed(v_u);
            if p_av(C_P) = '0' then o1_c <= (others => '0'); end if;
            o1_s <= o_sh;
            case o1_s is
                when "00"   => v_c := resize(o1_c(9 downto 1), 12);
                when "01"   => v_c := resize(o1_c, 12);
                when "10"   => v_c := resize(o1_c & '0', 12);
                when others => v_c := o1_c & "00";
            end case;
            if v_c(11 downto 7) /= "00000" and v_c(11 downto 7) /= "11111" then
                o2_c <= (7 => v_c(11), others => not v_c(11));
            else
                o2_c <= v_c(7 downto 0);
            end if;
            -- one step of 1/16; the other one of the pair waits
            v_d := resize(o2_c & "0000", 13) - resize(o_f, 13);
            o_g <= o_f + resize(v_d(12 downto 4), 12);
            o_f <= o_g;
            -- a line begins with what the one above had near its left edge
            o_ld <= '0';
            o_sm <= '0';
            if s_x(10 downto 3) = 8 then o_ld <= '1'; end if;
            if s_x(10 downto 3) = 16 then o_sm <= p_av(C_P); end if;
            if o_ld = '1' then
                o_f <= o_h1;
            end if;
            if o_ld = '1' or o_sm = '1' then
                o_h2 <= o_h1;
                if o_sm = '1' then o_h1 <= o_f; else o_h1 <= o_h2; end if;
            end if;
        end if;
    end process;

    p_owg : process(all)                                                        -- the gain: about 512 / (light - 64)
    begin
        o_sh <= "00"; o_hf <= '0';
        if    l_y(9 downto 5) < 6  then o_sh <= "11"; o_hf <= '0';               -- 4      (.. 191)
        elsif l_y(9 downto 5) < 8  then o_sh <= "10"; o_hf <= '1';               -- 3
        elsif l_y(9 downto 5) < 11 then o_sh <= "10"; o_hf <= '0';               -- 2
        elsif l_y(9 downto 5) < 15 then o_sh <= "01"; o_hf <= '1';               -- 1.5
        elsif l_y(9 downto 5) < 20 then o_sh <= "01"; o_hf <= '0';               -- 1
        elsif l_y(9 downto 5) < 27 then o_sh <= "00"; o_hf <= '1';               -- 0.75
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- t75 .. t80: a pixel. Light and colour from the tables, x the light on the edge, + the wide glow, + the etching, + the live picture (S9)
    ---------------------------------------------------------------------------
    s_ow <= r_y(12 downto 3);

    p_pix : process(clk)
        variable v_c : signed(10 downto 0);
        variable v_o : signed(9 downto 0);
        variable v_y : unsigned(11 downto 0);
        variable v_p : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            -- t75
            p75_y <= unsigned(s_nyq);
            p75_c <= signed(s_ncq);
            p75_l <= s_nyq(7) or s_nyq(6);
            -- t76: light x (1 + l / 16) x 4. Colour stays as it is: strong light bleaches it anyway. The line's own takes the place of the glow's
            p76_y <= unsigned(f_r3(resize(f_s(p75_y & "00"), 11), f_s(p75_y & '0'), n75_yl));
            if f_x(e_k, 75)(0) = '0' then v_c := r_u(14 downto 4); else v_c := r_v(14 downto 4); end if;
            if p75_l = '1' then v_c := (others => '0'); end if;
            p76_c <= (p75_c & "00") + v_c;
            -- t77
            p77_y <= resize(p76_y, 12) + r_y(12 downto 3);
            p77_c <= p76_c;
            p77_l <= f_mul(o_f(11 downto 4), unsigned(p76_c(5 downto 3)));
            p77_h <= f_mul(o_f(11 downto 4), unsigned(p76_c(8 downto 6)));
            -- t78
            p78_y <= p77_y + (h_n & "0000");
            v_p   := resize(p77_l, 14) + shift_left(resize(p77_h, 14), 3);
            if s_own = '1' then p78_c <= v_p(13 downto 3); else p78_c <= p77_c; end if;
            -- t79: light above the middle counts half
            p79_y <= p78_y;
            if p78_y(11 downto 9) /= "000" then
                p79_y <= resize(p78_y(11 downto 1), 12) + 256;
            end if;
            p_ly  <= (others => '0');
            if s_sw(2) = '1' then                                               -- (light - 64) / 2, not below 0
                if l_y(9 downto 6) /= "0000" then
                    p_ly <= (l_y(9 downto 6) - 1) & l_y(5 downto 1);
                end if;
            end if;
            p79_c <= f_ad(resize(p78_c, 12), l3_c, s_sw(2));
            -- t80
            v_y  := p79_y + p_ly;
            s_ey <= v_y(9 downto 0) or (9 downto 0 => v_y(11) or v_y(10));
            v_o  := p79_c(9 downto 0);
            if p79_c(11 downto 9) /= "000" and p79_c(11 downto 9) /= "111" then v_o := (9 => p79_c(11), others => not p79_c(11)); end if;
            if f_x(e_k, 79)(0) = '0' then
                p_cb <= v_o;
            else
                s_eu <= p_cb;
                s_ev <= v_o;
            end if;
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
