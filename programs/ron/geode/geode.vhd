-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Geode
-- Author:              czartroniks
--
-- The picture as an agate that has been sawn through and polished. The incoming picture is boiled down to cells (8 pixels
-- wide, 8 lines high), smoothed and levelled; its brightness is depth in the stone. The dark parts are rind, the rest is
-- polished and banded, and the brightest parts are open hollows, walled with crystals whose faces take the light of one lamp.
-- No picture pixel goes any further: everything drawn comes from that brightness, how steep it is and how it leans to the lamp.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end)
--   p_in      input latch, field start s_fld, counters, the line's place in its cell row
--   p_osc     the built-in picture for S11 = Osc: lit globes in three sizes (p_src puts some of p_own's stone between them)
--   p_own     the stone that K6 = 0 % leaves, and a roughness for all edges
--   p_src     cells -> two one-pole steps down, two across -> levels -> flip -> camera strength (one multiplier)
--   p_srv     counts the cells beyond a line, for the automatic levels
--   p_cpu     a tiny processor for everything that happens once a field: levels, smoothing, lamp, how far the stone is open, the
--             sizes of bands and crystals, the colours. Its program is in this file, in the lines that start with "--|"; the
--             table below them is made from those lines
--   p_dis     four rows of cells read back, a line at a time: brightness, slope, light (one multiplier). Above the first row the
--             slope there goes on
--   p_tab     what every brightness shows, 1,024 steps, written after every field: the polished stone's bands below the hollow's
--             edge, the light the crystals get through the picture above it
--   p_pal     the four ramps of colour (polished stone, crystals, lip, rind), written after every field
--   p_lin     where the line lies: in the crystals' grid, in the window's reflection, in the pool of light
--   p_step    the same across
--   p_row, p_near   the crystals. Their points lie in a grid of 16 x 16 cells, one to a cell or one to a block of four; which one is
--             nearest (every other pixel, the four cells around it, two rows by turns), and by how much
--   p_cell    joints between them; which of its six faces a pixel is on (it leans away from the point); the lamp on that face
--   p_edge    how far the pixel is from the hollow's edge: the lip and its shadow
--   p_rock    the rind's rough stone; the window's reflection on the polish; the lamp behind
--   p_mix     the sum, colour
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it. "zN_", "eN_" in the names mean the same.
--
--   t4  s4_y            t5  s5_l; s_x = the pixel's number (runs on after the line, stops at 2047)
--   t73 (C_T)           d_t   brightness, 12.3 bits (0 .. 32767)
--                       d_gi  pixels (of 1080 lines) for a change of brightness from 0 to 1, x 3.72 (12.3 bits, top value = flat)
--                       d_nl  how far the slope leans to the lamp, 64 = straight at it (8.3 bits, signed)
--                       p_av(73) = the register holds a pixel
--   t51 .. t65 the nearest point, for every other pixel (p_near)      t66 for every pixel      t70 joint      t72 face      t78 its light
--   t74 how far from the edge, in brightness      t76 in pixels      t78 lip or shadow      t80 their light
--   t81, t82 the sum      t84 palette address      t87 palette      t88 (C_E) s_ey, s_eu, s_ev        C_E + 4 = data_out
--
-- Cells: 240 x 135 at 1080 lines, 160 x 90 at 720, 90 x 72 at 576, 90 x 60 at 480 (four lines a cell when interlaced).
-- A cell row is drawn 2.5 cells lower than it came in (20 lines at 1080), and later still by the smoothing.
-- "Pixels" are pixels of a 1080-line picture everywhere, so the picture is the same at every size.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture geode of program_top is

    constant C_T   : natural := 73;            -- the stage of d_t, d_gi, d_nl
    constant C_E   : natural := 88;            -- p_mix's last stage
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

    -- a (signed) x b (signed): the top bit of b takes away
    function f_muls(a : signed; b : signed) return signed is
        constant n : natural := a'length;
        constant m : natural := b'length;
        variable aa  : signed(n downto 0);
        variable gg  : signed(m - 1 downto 0);
        variable acc : signed(n downto 0);
        variable sh  : signed(n downto 0);
        variable p   : signed(n + m - 1 downto 0);
    begin
        aa  := resize(a, n + 1);
        gg  := b;
        acc := (others => '0');
        if gg(0) = '1' then
            acc := aa;
        end if;
        for k in 1 to m - 1 loop
            p(k - 1) := acc(0);
            sh := shift_right(acc, 1);
            if gg(k) = '1' then
                if k = m - 1 then
                    acc := sh - aa;
                else
                    acc := sh + aa;
                end if;
            else
                acc := sh;
            end if;
        end loop;
        p(n + m - 1 downto m - 1) := acc;
        return p;
    end function;

    -- 63 .. 32: one over 1 + i / 32
    function f_rec(i : unsigned(4 downto 0)) return unsigned is
        type t_rc is array (0 to 31) of unsigned(5 downto 0);
        variable r : t_rc;
    begin
        for k in 0 to 31 loop
            r(k) := to_unsigned(4096 / (65 + 2 * k), 6);
        end loop;
        return r(to_integer(i));
    end function;

    ---------------------------------------------------------------------------
    -- The stone's small tables
    ---------------------------------------------------------------------------
    -- a square of 7 bits / 16, in three parts: 4 x upper x upper, lower x lower / 16, upper x lower
    function f_sq4(h : unsigned(3 downto 0)) return unsigned is
        type t_q is array (0 to 15) of unsigned(7 downto 0);
        variable r : t_q;
    begin
        for k in 0 to 15 loop
            r(k) := to_unsigned(k * k, 8);
        end loop;
        return r(to_integer(h));
    end function;
    function f_sq3(h : unsigned(2 downto 0)) return unsigned is
        type t_q is array (0 to 7) of unsigned(1 downto 0);
        variable r : t_q;
    begin
        for k in 0 to 7 loop
            r(k) := to_unsigned(k * k / 16, 2);
        end loop;
        return r(to_integer(h));
    end function;
    function f_43(a : unsigned(3 downto 0); b : unsigned(2 downto 0)) return unsigned is
        variable p : signed(7 downto 0);
    begin
        p := f_mul(f_s(a), b);
        return unsigned(p(6 downto 0));
    end function;
    -- a joint, half a pixel a step: what comes off the crystal's light (lamp in front, behind), 74 less what comes off the stone's
    type t_s16 is array (0 to 15) of integer range -128 to 127;
    constant C_JO : t_s16 := (68, 53, 40, 28, 16, 2, -11, -22, -28, -28, -23, -16, -9, -4, -1, 1);
    constant C_JB : t_s16 := (41, 32, 24, 17, 10, 1, -7, -13, -17, -17, -14, -10, -5, -2, -1, 1);
    constant C_JR : t_s16 := (4, 17, 27, 35, 42, 48, 53, 56, 60, 62, 64, 66, 67, 69, 70, 70);
    function f_jo(b : std_logic; e : unsigned(3 downto 0)) return signed is
        type t_q is array (0 to 31) of signed(7 downto 0);
        variable r : t_q;
    begin
        for k in 0 to 15 loop
            r(k)      := to_signed(C_JO(k), 8);
            r(k + 16) := to_signed(C_JB(k), 8);
        end loop;
        return r(to_integer(unsigned'(b & e)));
    end function;
    function f_jr(e : unsigned(3 downto 0)) return unsigned is
        type t_q is array (0 to 15) of unsigned(6 downto 0);
        variable r : t_q;
    begin
        for k in 0 to 15 loop
            r(k) := to_unsigned(C_JR(k), 7);
        end loop;
        return r(to_integer(e));
    end function;
    -- a crystal's own shade: 3 a step from 81 on (lamp in front) or -110 on (behind); a grain of rind's: 10 a step
    function f_xk(b : std_logic; o : unsigned(2 downto 0)) return signed is
        type t_q is array (0 to 15) of signed(8 downto 0);
        variable r : t_q;
    begin
        for k in 0 to 7 loop
            r(k)     := to_signed(81 + 3 * k, 9);
            r(k + 8) := to_signed(-110 + 3 * k, 9);
        end loop;
        return r(to_integer(unsigned'(b & o)));
    end function;
    function f_o10(o : unsigned(2 downto 0)) return unsigned is
        type t_q is array (0 to 7) of unsigned(6 downto 0);
        variable r : t_q;
    begin
        for k in 0 to 7 loop
            r(k) := to_unsigned(10 * k, 7);
        end loop;
        return r(to_integer(o));
    end function;
    -- how wide the lip can be where the brightness takes 8 g / 3.46 pixels to go from 0 to 1: 7 = full .. 0 = none
    function f_lipw(g : unsigned(6 downto 0)) return unsigned is
        variable r : unsigned(2 downto 0);
    begin
        r := "000";
        if g < 108 then r := "001"; end if;
        if g < 93 then r := "010"; end if;
        if g < 83 then r := "011"; end if;
        if g < 75 then r := "100"; end if;
        if g < 69 then r := "101"; end if;
        if g < 63 then r := "110"; end if;
        if g < 57 then r := "111"; end if;
        return r;
    end function;
    -- on nearly flat ground there is no lip and so not much of a shadow: it starts that many of its 48 steps further in
    function f_far(k : unsigned(2 downto 0)) return unsigned is
        variable r : unsigned(3 downto 0);
    begin
        case to_integer(k) is
            when 0      => r := to_unsigned(14, 4);
            when 1      => r := to_unsigned(4, 4);
            when others => r := to_unsigned(0, 4);
        end case;
        return r;
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_r32  is array (0 to 255)  of std_logic_vector(31 downto 0);
    type t_ring is array (0 to 1023) of std_logic_vector(11 downto 0);
    type t_one  is array (0 to 255)  of std_logic_vector(11 downto 0);
    type t_two  is array (0 to 511)  of std_logic_vector(11 downto 0);
    constant C_PMA : natural := 9;                                                       -- the processor's memory: 2 ** C_PMA words
    type t_pm   is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    signal r_rs  : t_r16  := (others => (others => '0'));   -- syncs alignment (13 spare bits)
    signal r_acc : t_r16  := (others => (others => '0'));   -- a cell row's running sums (2 spare bits)
    signal r_st  : t_r32  := (others => (others => '0'));   -- the two one-pole states down the screen (8 spare bits)
    signal r_rg  : t_ring := (others => (others => '0'));   -- four rows of finished cells
    signal r_c0  : t_one  := (others => (others => '0'));   -- row 0 once more, and rows 1 and 2: from them come the rows above the picture
    signal r_cp  : t_two  := (others => (others => '0'));

    ---------------------------------------------------------------------------
    -- The stone's tables
    ---------------------------------------------------------------------------
    type t_w256 is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_b512 is array (0 to 511)  of std_logic_vector(7 downto 0);
    type t_b1k  is array (0 to 1023) of std_logic_vector(7 downto 0);

    -- the points, 16 rows of 16 cells: across, down (5 bits: 4 k - 32 sixty-fourths of a cell from the cell's corner), handicap (2),
    -- big (its block of 2 x 2 cells is one point), big and in the left / top half of the block
    constant C_P1 : t_w256 := (
        x"6B70", x"9400", x"5B40", x"8D00", x"7B80", x"6430", x"B430", x"8340",
        x"6CA0", x"9500", x"8410", x"9AF0", x"CF1E", x"4F1A", x"CBC0", x"A450",
        x"9B50", x"6350", x"8C20", x"9AC0", x"6C70", x"7300", x"9370", x"B500",
        x"6C70", x"6B60", x"5C90", x"8D60", x"CB1C", x"4B18", x"C3B0", x"8C30",
        x"ACC0", x"6B50", x"E6AE", x"66AA", x"6CA0", x"4560", x"E4EE", x"64EA",
        x"A78E", x"278A", x"AD7E", x"2D7A", x"8400", x"5CD0", x"BB00", x"83C0",
        x"7C30", x"5BD0", x"E2AC", x"62A8", x"6570", x"A4A0", x"E0EC", x"60E8",
        x"A38C", x"2388", x"A97C", x"2978", x"9550", x"7490", x"9C10", x"A540",
        x"8500", x"9320", x"D51E", x"551A", x"973E", x"173A", x"72F0", x"8350",
        x"53E0", x"5460", x"9CF0", x"AC50", x"B60E", x"360A", x"8C90", x"A460",
        x"9D40", x"AB40", x"D11C", x"5118", x"933C", x"1338", x"7340", x"AC80",
        x"7510", x"8AE0", x"9520", x"8330", x"B20C", x"3208", x"63C0", x"9370",
        x"8460", x"A490", x"5300", x"7B30", x"C60E", x"460A", x"DF5E", x"5F5A",
        x"CF2E", x"4F2A", x"CECE", x"4ECA", x"CDEE", x"4DEA", x"A4BE", x"24BA",
        x"9AE0", x"AD00", x"6C30", x"7420", x"C20C", x"4208", x"DB5C", x"5B58",
        x"CB2C", x"4B28", x"CACC", x"4AC8", x"C9EC", x"49E8", x"A0BC", x"20B8",
        x"CF9E", x"4F9A", x"6D60", x"7D10", x"8CB0", x"54B0", x"DE0E", x"5E0A",
        x"A66E", x"266A", x"6510", x"AC60", x"B5FE", x"35FA", x"948E", x"148A",
        x"CB9C", x"4B98", x"8510", x"AC40", x"8B50", x"5440", x"DA0C", x"5A08",
        x"A26C", x"2268", x"8350", x"A370", x"B1FC", x"31F8", x"908C", x"1088",
        x"9D40", x"9B90", x"C60E", x"460A", x"ECFE", x"6CFA", x"EF2E", x"6F2A",
        x"6D20", x"6410", x"65A0", x"8420", x"6D60", x"5320", x"CD8E", x"4D8A",
        x"5C30", x"6420", x"C20C", x"4208", x"E8FC", x"68F8", x"EB2C", x"6B28",
        x"84F0", x"4400", x"6410", x"AB90", x"8D10", x"6BC0", x"C98C", x"4988",
        x"EDAE", x"6DAA", x"5C00", x"7C70", x"5CA0", x"6420", x"ACD0", x"A2E0",
        x"65A0", x"6430", x"8C00", x"8C00", x"8BA0", x"9D50", x"8430", x"9320",
        x"E9AC", x"69A8", x"9C20", x"7B60", x"7540", x"7B80", x"9CE0", x"A400",
        x"6460", x"64C0", x"BB20", x"9470", x"A460", x"5C30", x"B320", x"9300",
        x"8420", x"A3F0", x"5B90", x"7B00", x"6390", x"64B0", x"E71E", x"671A",
        x"82F0", x"4390", x"F62E", x"762A", x"8C20", x"64C0", x"D6BE", x"56BA",
        x"7D60", x"5C10", x"5C40", x"5B50", x"5D20", x"9570", x"E31C", x"6318",
        x"52C0", x"44E0", x"F22C", x"7228", x"94F0", x"5400", x"D2BC", x"52B8"
    );

    -- the same places once more, for the point that won: across, down, big, which of sixteen kinds
    constant C_P2 : t_w256 := (
        x"6B58", x"9402", x"5B44", x"8D06", x"7B84", x"6418", x"B41A", x"8352",
        x"6C80", x"9502", x"840A", x"9ACC", x"CF32", x"4F32", x"CBC8", x"A444",
        x"9B56", x"6356", x"8C00", x"9AC2", x"6C4E", x"730C", x"935C", x"B510",
        x"6C4C", x"6B4C", x"5C94", x"8D52", x"CB32", x"4B32", x"C398", x"8C1E",
        x"ACD8", x"6B48", x"E6AA", x"66AA", x"6C94", x"4556", x"E4FA", x"64FA",
        x"A7BE", x"27BE", x"AD62", x"2D62", x"841E", x"5CC8", x"BB04", x"83CA",
        x"7C00", x"5BDC", x"E2AA", x"62AA", x"6546", x"A48E", x"E0FA", x"60FA",
        x"A3BE", x"23BE", x"A962", x"2962", x"9550", x"748A", x"9C08", x"A542",
        x"8512", x"9314", x"D530", x"5530", x"973C", x"173C", x"72D2", x"8354",
        x"53C6", x"5448", x"9CCE", x"AC56", x"B628", x"3628", x"8C94", x"A446",
        x"9D4C", x"AB5A", x"D130", x"5130", x"933C", x"133C", x"7346", x"AC9A",
        x"751C", x"8ACC", x"951E", x"8318", x"B228", x"3228", x"63CC", x"9342",
        x"8452", x"A49A", x"5314", x"7B0C", x"C63C", x"463C", x"DF6C", x"5F6C",
        x"CF26", x"4F26", x"CEF8", x"4EF8", x"CDF4", x"4DF4", x"A4A4", x"24A4",
        x"9AD0", x"AD10", x"6C0C", x"740C", x"C23C", x"423C", x"DB6C", x"5B6C",
        x"CB26", x"4B26", x"CAF8", x"4AF8", x"C9F4", x"49F4", x"A0A4", x"20A4",
        x"CFBE", x"4FBE", x"6D4E", x"7D06", x"8C88", x"549A", x"DE32", x"5E32",
        x"A67C", x"267C", x"651E", x"AC52", x"B5FE", x"35FE", x"94B0", x"14B0",
        x"CBBE", x"4BBE", x"850A", x"AC58", x"8B5E", x"5440", x"DA32", x"5A32",
        x"A27C", x"227C", x"8348", x"A346", x"B1FE", x"31FE", x"90B0", x"10B0",
        x"9D4E", x"9B84", x"C622", x"4622", x"ECEC", x"6CEC", x"EF28", x"6F28",
        x"6D12", x"641E", x"659C", x"8416", x"6D40", x"5306", x"CDB6", x"4DB6",
        x"5C1E", x"6416", x"C222", x"4222", x"E8EC", x"68EC", x"EB28", x"6B28",
        x"84C4", x"4412", x"6402", x"AB94", x"8D18", x"6BD4", x"C9B6", x"49B6",
        x"EDA8", x"6DA8", x"5C14", x"7C46", x"5C80", x"640E", x"ACD2", x"A2C4",
        x"659C", x"640E", x"8C1E", x"8C10", x"8B96", x"9D58", x"840E", x"930C",
        x"E9A8", x"69A8", x"9C12", x"7B50", x"7544", x"7B86", x"9CC0", x"A416",
        x"6454", x"64CC", x"BB1E", x"944C", x"A448", x"5C1C", x"B302", x"930C",
        x"8400", x"A3CA", x"5B96", x"7B0A", x"638E", x"648E", x"E720", x"6720",
        x"82C8", x"4390", x"F622", x"7622", x"8C1A", x"64D2", x"D6B6", x"56B6",
        x"7D40", x"5C1E", x"5C40", x"5B5A", x"5D1A", x"9556", x"E320", x"6320",
        x"52DE", x"44DA", x"F222", x"7222", x"94D0", x"540E", x"D2B6", x"52B6"
    );

    -- which face: kind (4 bits), sector round the point (5) -> where it looks (32nds of a turn), how far it leans (2), its own shade (1)
    constant C_FC1 : t_b512 := (
        x"42", x"42", x"42", x"73", x"73", x"73", x"73", x"73", x"CC", x"CC", x"A5", x"A5", x"73", x"A5", x"A5", x"A5",
        x"42", x"42", x"15", x"15", x"F7", x"15", x"15", x"15", x"CC", x"CC", x"CC", x"F7", x"F7", x"F7", x"F7", x"F7",
        x"4C", x"4C", x"4C", x"4C", x"74", x"74", x"74", x"4C", x"DC", x"AA", x"AA", x"AA", x"74", x"74", x"AA", x"AA",
        x"4C", x"2E", x"2E", x"2E", x"05", x"05", x"2E", x"2E", x"DC", x"DC", x"DC", x"DC", x"05", x"05", x"05", x"DC",
        x"33", x"63", x"63", x"63", x"94", x"94", x"63", x"63", x"B7", x"B7", x"B7", x"B7", x"94", x"94", x"94", x"B7",
        x"33", x"33", x"33", x"33", x"05", x"05", x"05", x"33", x"B7", x"DC", x"DC", x"DC", x"05", x"05", x"DC", x"DC",
        x"3F", x"3F", x"64", x"64", x"8C", x"64", x"64", x"64", x"BA", x"BA", x"BA", x"8C", x"8C", x"8C", x"8C", x"8C",
        x"3F", x"3F", x"3F", x"1D", x"1D", x"1D", x"1D", x"1D", x"BA", x"BA", x"F4", x"F4", x"1D", x"F4", x"F4", x"F4",
        x"3C", x"3C", x"3C", x"6A", x"6A", x"6A", x"6A", x"6A", x"D5", x"D5", x"A2", x"A2", x"6A", x"A2", x"A2", x"A2",
        x"3C", x"3C", x"1F", x"1F", x"FF", x"1F", x"1F", x"1F", x"D5", x"D5", x"D5", x"FF", x"FF", x"FF", x"FF", x"FF",
        x"5D", x"5D", x"5D", x"5D", x"87", x"87", x"87", x"5D", x"C4", x"A7", x"A7", x"A7", x"87", x"87", x"A7", x"A7",
        x"5D", x"33", x"33", x"33", x"FB", x"FB", x"33", x"33", x"C4", x"C4", x"C4", x"C4", x"FB", x"FB", x"FB", x"C4",
        x"3C", x"66", x"66", x"66", x"87", x"87", x"66", x"66", x"A5", x"A5", x"A5", x"A5", x"87", x"87", x"87", x"A5",
        x"3C", x"3C", x"3C", x"3C", x"12", x"12", x"12", x"3C", x"A5", x"DA", x"DA", x"DA", x"12", x"12", x"DA", x"DA",
        x"4D", x"4D", x"6E", x"6E", x"8E", x"6E", x"6E", x"6E", x"B4", x"B4", x"B4", x"8E", x"8E", x"8E", x"8E", x"8E",
        x"4D", x"4D", x"4D", x"1B", x"1B", x"1B", x"1B", x"1B", x"B4", x"B4", x"E2", x"E2", x"1B", x"E2", x"E2", x"E2",
        x"34", x"34", x"34", x"69", x"69", x"69", x"69", x"69", x"D6", x"D6", x"B2", x"B2", x"69", x"B2", x"B2", x"B2",
        x"34", x"34", x"17", x"17", x"F6", x"17", x"17", x"17", x"D6", x"D6", x"D6", x"F6", x"F6", x"F6", x"F6", x"F6",
        x"43", x"43", x"43", x"43", x"8A", x"8A", x"8A", x"43", x"DE", x"BD", x"BD", x"BD", x"8A", x"8A", x"BD", x"BD",
        x"43", x"1D", x"1D", x"1D", x"FE", x"FE", x"1D", x"1D", x"DE", x"DE", x"DE", x"DE", x"FE", x"FE", x"FE", x"DE",
        x"25", x"51", x"51", x"51", x"9A", x"9A", x"51", x"51", x"C4", x"C4", x"C4", x"C4", x"9A", x"9A", x"9A", x"C4",
        x"25", x"25", x"25", x"25", x"06", x"06", x"06", x"25", x"C4", x"E7", x"E7", x"E7", x"06", x"06", x"E7", x"E7",
        x"3E", x"3E", x"5D", x"5D", x"82", x"5D", x"5D", x"5D", x"CA", x"CA", x"CA", x"82", x"82", x"82", x"82", x"82",
        x"3E", x"3E", x"3E", x"1E", x"1E", x"1E", x"1E", x"1E", x"CA", x"CA", x"FC", x"FC", x"1E", x"FC", x"FC", x"FC",
        x"37", x"37", x"37", x"59", x"59", x"59", x"59", x"59", x"DC", x"DC", x"B0", x"B0", x"59", x"B0", x"B0", x"B0",
        x"37", x"37", x"1F", x"1F", x"FE", x"1F", x"1F", x"1F", x"DC", x"DC", x"DC", x"FE", x"FE", x"FE", x"FE", x"FE",
        x"5F", x"5F", x"5F", x"5F", x"7E", x"7E", x"7E", x"5F", x"BB", x"97", x"97", x"97", x"7E", x"7E", x"97", x"97",
        x"5F", x"45", x"45", x"45", x"09", x"09", x"45", x"45", x"BB", x"BB", x"BB", x"BB", x"09", x"09", x"09", x"BB",
        x"27", x"4A", x"4A", x"4A", x"99", x"99", x"4A", x"4A", x"CC", x"CC", x"CC", x"CC", x"99", x"99", x"99", x"CC",
        x"27", x"27", x"27", x"27", x"06", x"06", x"06", x"27", x"CC", x"EE", x"EE", x"EE", x"06", x"06", x"EE", x"EE",
        x"55", x"55", x"76", x"76", x"8F", x"76", x"76", x"76", x"AF", x"AF", x"AF", x"8F", x"8F", x"8F", x"8F", x"8F",
        x"55", x"55", x"55", x"20", x"20", x"20", x"20", x"20", x"AF", x"AF", x"D0", x"D0", x"20", x"D0", x"D0", x"D0"
    );

    -- a face's light: lean (2 bits), turn from the lamp (64 = half a turn) -> light, gleam
    constant C_FC2 : t_w256 := (
        x"6C67", x"6C65", x"6C61", x"6C5B", x"6B54", x"6B4C", x"6A43", x"693A",
        x"6831", x"6729", x"6621", x"641B", x"6315", x"6210", x"600C", x"5E09",
        x"5C06", x"5B05", x"5903", x"5702", x"5501", x"5201", x"5001", x"4E00",
        x"4C00", x"4900", x"4700", x"4400", x"4200", x"3F00", x"3D00", x"3A00",
        x"3800", x"3500", x"3300", x"3000", x"2E00", x"2B00", x"2900", x"2700",
        x"2400", x"2200", x"2000", x"1E00", x"1B00", x"1900", x"1700", x"1600",
        x"1400", x"1200", x"1100", x"0F00", x"0E00", x"0C00", x"0B00", x"0A00",
        x"0900", x"0800", x"0700", x"0700", x"0600", x"0600", x"0600", x"0600",
        x"711A", x"7119", x"7118", x"7016", x"7014", x"6F11", x"6E0F", x"6D0C",
        x"6C0A", x"6B08", x"6906", x"6704", x"6603", x"6402", x"6202", x"6001",
        x"5D01", x"5B00", x"5900", x"5600", x"5400", x"5100", x"4E00", x"4B00",
        x"4800", x"4500", x"4200", x"3F00", x"3C00", x"3900", x"3600", x"3300",
        x"3000", x"2C00", x"2900", x"2600", x"2300", x"2000", x"1D00", x"1A00",
        x"1700", x"1400", x"1100", x"0F00", x"0C00", x"0A00", x"0700", x"0500",
        x"0300", x"0100", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"7304", x"7204", x"7204", x"7203", x"7103", x"7003", x"6F02", x"6E02",
        x"6C01", x"6B01", x"6901", x"6700", x"6500", x"6300", x"6100", x"5F00",
        x"5C00", x"5A00", x"5700", x"5400", x"5100", x"4E00", x"4B00", x"4800",
        x"4400", x"4100", x"3E00", x"3A00", x"3700", x"3300", x"3000", x"2C00",
        x"2800", x"2500", x"2100", x"1E00", x"1A00", x"1700", x"1300", x"1000",
        x"0D00", x"0A00", x"0600", x"0300", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"7200", x"7200", x"7100", x"7100", x"7000", x"6F00", x"6E00", x"6C00",
        x"6B00", x"6900", x"6700", x"6500", x"6300", x"6100", x"5E00", x"5C00",
        x"5900", x"5600", x"5300", x"5000", x"4D00", x"4900", x"4600", x"4200",
        x"3F00", x"3B00", x"3700", x"3300", x"3000", x"2C00", x"2800", x"2400",
        x"2000", x"1C00", x"1800", x"1400", x"1000", x"0D00", x"0900", x"0500",
        x"0200", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000"
    );

    -- the hollow's edge. 0 .. 767: the shadow (256 less) 48 distances in x 16 leans to the lamp; 768 ..: the lip's light, 16 places across x 16 leans
    constant C_EDG : t_b1k := (
        x"D9", x"D9", x"D9", x"D9", x"D9", x"D8", x"C7", x"B5", x"A4", x"92", x"81", x"70", x"5E", x"4D", x"46", x"46",
        x"DC", x"DC", x"DC", x"DC", x"DC", x"DC", x"CB", x"B9", x"A8", x"97", x"86", x"75", x"64", x"52", x"4C", x"4C",
        x"DF", x"DF", x"DF", x"DF", x"DF", x"DF", x"CE", x"BD", x"AC", x"9B", x"8B", x"7A", x"69", x"58", x"51", x"51",
        x"E2", x"E2", x"E2", x"E2", x"E2", x"E2", x"D1", x"C1", x"B0", x"9F", x"8F", x"7E", x"6E", x"5D", x"57", x"57",
        x"E5", x"E5", x"E5", x"E5", x"E5", x"E4", x"D4", x"C4", x"B3", x"A3", x"93", x"83", x"72", x"62", x"5C", x"5C",
        x"E7", x"E7", x"E7", x"E7", x"E7", x"E7", x"D7", x"C7", x"B7", x"A7", x"97", x"87", x"77", x"67", x"60", x"60",
        x"E9", x"E9", x"E9", x"E9", x"E9", x"E9", x"D9", x"C9", x"BA", x"AA", x"9A", x"8B", x"7B", x"6B", x"65", x"65",
        x"EB", x"EB", x"EB", x"EB", x"EB", x"EB", x"DB", x"CC", x"BC", x"AD", x"9E", x"8E", x"7F", x"6F", x"69", x"69",
        x"ED", x"ED", x"ED", x"ED", x"ED", x"EC", x"DD", x"CE", x"BF", x"B0", x"A1", x"92", x"82", x"73", x"6D", x"6D",
        x"EF", x"EF", x"EF", x"EF", x"EF", x"EE", x"DF", x"D0", x"C2", x"B3", x"A4", x"95", x"86", x"77", x"71", x"71",
        x"F0", x"F0", x"F0", x"F0", x"F0", x"F0", x"E1", x"D2", x"C4", x"B5", x"A7", x"98", x"89", x"7B", x"75", x"75",
        x"F1", x"F1", x"F1", x"F1", x"F1", x"F1", x"E3", x"D4", x"C6", x"B8", x"A9", x"9B", x"8D", x"7E", x"79", x"79",
        x"F3", x"F3", x"F3", x"F3", x"F3", x"F2", x"E4", x"D6", x"C8", x"BA", x"AC", x"9E", x"90", x"82", x"7C", x"7C",
        x"F4", x"F4", x"F4", x"F4", x"F4", x"F3", x"E6", x"D8", x"CA", x"BC", x"AE", x"A0", x"93", x"85", x"7F", x"7F",
        x"F5", x"F5", x"F5", x"F5", x"F5", x"F4", x"E7", x"D9", x"CC", x"BE", x"B0", x"A3", x"95", x"88", x"82", x"82",
        x"F6", x"F6", x"F6", x"F6", x"F6", x"F5", x"E8", x"DB", x"CD", x"C0", x"B3", x"A5", x"98", x"8B", x"85", x"85",
        x"F7", x"F7", x"F7", x"F7", x"F7", x"F7", x"EA", x"DD", x"D0", x"C3", x"B6", x"A9", x"9C", x"8F", x"8A", x"8A",
        x"F9", x"F9", x"F9", x"F9", x"F9", x"F8", x"EC", x"DF", x"D3", x"C6", x"B9", x"AD", x"A0", x"94", x"8F", x"8F",
        x"FA", x"FA", x"FA", x"FA", x"FA", x"F9", x"ED", x"E1", x"D5", x"C9", x"BD", x"B1", x"A5", x"99", x"94", x"94",
        x"FB", x"FB", x"FB", x"FB", x"FB", x"FA", x"EF", x"E3", x"D7", x"CC", x"C0", x"B4", x"A9", x"9D", x"98", x"98",
        x"FC", x"FC", x"FC", x"FC", x"FC", x"FB", x"F0", x"E5", x"DA", x"CE", x"C3", x"B8", x"AC", x"A1", x"9D", x"9D",
        x"FC", x"FC", x"FC", x"FC", x"FC", x"FC", x"F1", x"E6", x"DB", x"D1", x"C6", x"BB", x"B0", x"A5", x"A1", x"A1",
        x"FD", x"FD", x"FD", x"FD", x"FD", x"FD", x"F2", x"E8", x"DD", x"D3", x"C8", x"BE", x"B3", x"A9", x"A5", x"A5",
        x"FD", x"FD", x"FD", x"FD", x"FD", x"FD", x"F3", x"E9", x"DF", x"D5", x"CB", x"C0", x"B6", x"AC", x"A8", x"A8",
        x"FE", x"FE", x"FE", x"FE", x"FE", x"FE", x"F4", x"EB", x"E1", x"D7", x"CE", x"C4", x"BB", x"B1", x"AD", x"AD",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FE", x"F5", x"ED", x"E4", x"DB", x"D2", x"C9", x"C0", x"B7", x"B3", x"B3",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"F7", x"EE", x"E6", x"DE", x"D5", x"CD", x"C5", x"BC", x"B9", x"B9",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"F7", x"F0", x"E8", x"E0", x"D8", x"D1", x"C9", x"C1", x"BE", x"BE",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"F8", x"F1", x"EA", x"E3", x"DB", x"D4", x"CD", x"C6", x"C3", x"C3",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"F9", x"F2", x"EB", x"E5", x"DE", x"D7", x"D1", x"CA", x"C7", x"C7",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"F9", x"F3", x"ED", x"E7", x"E0", x"DA", x"D4", x"CE", x"CB", x"CB",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FA", x"F4", x"EE", x"E8", x"E3", x"DD", x"D7", x"D1", x"CF", x"CF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FB", x"F5", x"F0", x"EB", x"E6", x"E0", x"DB", x"D6", x"D4", x"D4",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FB", x"F7", x"F2", x"EE", x"E9", x"E5", x"E0", x"DC", x"DA", x"DA",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FC", x"F8", x"F4", x"F0", x"EC", x"E8", x"E4", x"E1", x"DF", x"DF",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FD", x"F9", x"F6", x"F2", x"EF", x"EC", x"E8", x"E5", x"E3", x"E3",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FD", x"FA", x"F7", x"F4", x"F1", x"EE", x"EB", x"E8", x"E7", x"E7",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FD", x"FB", x"F8", x"F6", x"F3", x"F1", x"EE", x"EC", x"EB", x"EB",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FE", x"FC", x"F9", x"F7", x"F5", x"F3", x"F1", x"EE", x"ED", x"ED",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FE", x"FC", x"FA", x"F8", x"F6", x"F4", x"F3", x"F1", x"F0", x"F0",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FE", x"FD", x"FB", x"FA", x"F8", x"F7", x"F5", x"F4", x"F3", x"F3",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FE", x"FC", x"FB", x"FA", x"F9", x"F8", x"F7", x"F6", x"F6",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FE", x"FD", x"FD", x"FC", x"FB", x"FA", x"F9", x"F9", x"F9",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FE", x"FD", x"FD", x"FC", x"FB", x"FB", x"FB", x"FB",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FE", x"FE", x"FD", x"FD", x"FC", x"FC", x"FC",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FE", x"FE", x"FD", x"FD", x"FD", x"FD",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FE", x"FE", x"FE", x"FE", x"FE",
        x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FF", x"FE", x"FE", x"FE",
        x"12", x"12", x"12", x"12", x"12", x"24", x"37", x"4A", x"5D", x"71", x"84", x"97", x"AA", x"BD", x"D1", x"E4",
        x"12", x"12", x"15", x"26", x"36", x"47", x"58", x"68", x"79", x"8A", x"9A", x"AB", x"BB", x"CC", x"DD", x"EE",
        x"19", x"27", x"35", x"43", x"51", x"5F", x"6D", x"7B", x"89", x"97", x"A5", x"B4", x"C2", x"D0", x"DF", x"EF",
        x"38", x"44", x"4F", x"5B", x"66", x"72", x"7D", x"89", x"94", x"A0", x"AC", x"B7", x"C3", x"D1", x"E0", x"F3",
        x"54", x"5D", x"66", x"6F", x"78", x"81", x"8A", x"93", x"9C", x"A5", x"AF", x"B9", x"C4", x"D1", x"E1", x"F8",
        x"6E", x"74", x"7B", x"81", x"87", x"8E", x"95", x"9B", x"A2", x"A9", x"B1", x"B9", x"C3", x"CE", x"DC", x"EE",
        x"85", x"89", x"8D", x"91", x"95", x"99", x"9E", x"A2", x"A7", x"AB", x"B1", x"B6", x"BC", x"C3", x"CB", x"D3",
        x"9C", x"9E", x"9F", x"A1", x"A2", x"A4", x"A5", x"A7", x"A9", x"AA", x"AC", x"AE", x"B0", x"B2", x"B4", x"B6",
        x"B6", x"B4", x"B2", x"B0", x"AE", x"AC", x"AA", x"A9", x"A7", x"A5", x"A4", x"A2", x"A1", x"9F", x"9E", x"9C",
        x"D3", x"CB", x"C3", x"BC", x"B6", x"B1", x"AB", x"A7", x"A2", x"9E", x"99", x"95", x"91", x"8D", x"89", x"85",
        x"EE", x"DC", x"CE", x"C3", x"B9", x"B1", x"A9", x"A2", x"9B", x"95", x"8E", x"87", x"81", x"7B", x"74", x"6E",
        x"F8", x"E1", x"D1", x"C4", x"B9", x"AF", x"A5", x"9C", x"93", x"8A", x"81", x"78", x"6F", x"66", x"5D", x"54",
        x"F3", x"E0", x"D1", x"C3", x"B7", x"AC", x"A0", x"94", x"89", x"7D", x"72", x"66", x"5B", x"4F", x"44", x"38",
        x"EF", x"DF", x"D0", x"C2", x"B4", x"A5", x"97", x"89", x"7B", x"6D", x"5F", x"51", x"43", x"35", x"27", x"19",
        x"EE", x"DD", x"CC", x"BB", x"AB", x"9A", x"8A", x"79", x"68", x"58", x"47", x"36", x"26", x"15", x"12", x"12",
        x"E4", x"D1", x"BD", x"AA", x"97", x"84", x"71", x"5D", x"4A", x"37", x"24", x"12", x"12", x"12", x"12", x"12"
    );

    -- 0 .. 255: sixteen bands of sixteen steps, lighter or darker than the ramp under them, a dark line where two meet;
    -- 256 ..: smooth roughness for the edges, 16 rows of 32 cells, two in a byte
    constant C_BND : t_b512 := (
        x"CB", x"F7", x"FC", x"00", x"02", x"FD", x"F6", x"F7", x"FE", x"00", x"F8", x"F2", x"EF", x"EA", x"EB", x"CC",
        x"CE", x"F9", x"04", x"10", x"19", x"1C", x"1D", x"1D", x"1F", x"1F", x"14", x"0D", x"14", x"1C", x"1B", x"F7",
        x"F6", x"14", x"0C", x"FC", x"EF", x"F2", x"FD", x"FD", x"F9", x"F8", x"FA", x"FB", x"FA", x"F8", x"F3", x"C9",
        x"C8", x"F0", x"F1", x"EE", x"EB", x"ED", x"F1", x"F0", x"EC", x"EA", x"E8", x"E7", x"E4", x"E0", x"DF", x"BC",
        x"BD", x"E6", x"F2", x"FE", x"07", x"08", x"05", x"05", x"08", x"09", x"0F", x"13", x"0D", x"07", x"0C", x"F7",
        x"F8", x"14", x"0B", x"F8", x"E8", x"EB", x"F5", x"F3", x"E8", x"E5", x"E8", x"EA", x"E4", x"DD", x"DE", x"C1",
        x"C3", x"ED", x"F8", x"09", x"17", x"18", x"14", x"13", x"11", x"10", x"0D", x"0B", x"0E", x"11", x"0E", x"E7",
        x"E6", x"06", x"01", x"FB", x"F7", x"F5", x"F4", x"F2", x"EB", x"E9", x"F0", x"F5", x"F4", x"F3", x"F1", x"CB",
        x"CC", x"F5", x"FD", x"09", x"13", x"11", x"0D", x"0D", x"10", x"0F", x"07", x"02", x"08", x"0F", x"0F", x"EE",
        x"EB", x"FD", x"F1", x"F0", x"EF", x"E7", x"DF", x"E0", x"E6", x"E7", x"E6", x"E4", x"E7", x"EA", x"E5", x"BB",
        x"BA", x"E0", x"E9", x"F6", x"00", x"06", x"0A", x"08", x"00", x"FF", x"08", x"0E", x"09", x"02", x"05", x"EC",
        x"EC", x"03", x"02", x"0B", x"12", x"11", x"0D", x"10", x"1C", x"1F", x"15", x"0F", x"11", x"12", x"14", x"F7",
        x"F9", x"23", x"2B", x"30", x"32", x"29", x"1B", x"1A", x"1D", x"1E", x"23", x"24", x"1B", x"12", x"11", x"F1",
        x"EF", x"06", x"F9", x"ED", x"E2", x"E8", x"F6", x"F7", x"F4", x"F2", x"E9", x"E4", x"E7", x"EB", x"E7", x"BF",
        x"BE", x"E8", x"F7", x"07", x"15", x"22", x"30", x"31", x"2F", x"2E", x"27", x"22", x"23", x"24", x"21", x"FB",
        x"FA", x"1A", x"11", x"FE", x"EE", x"EC", x"EF", x"F0", x"F3", x"F4", x"FA", x"FE", x"FD", x"FD", x"FD", x"DB",
        x"99", x"AB", x"A8", x"78", x"99", x"96", x"43", x"45", x"55", x"66", x"56", x"76", x"55", x"66", x"44", x"69",
        x"AA", x"AB", x"A8", x"67", x"89", x"86", x"45", x"77", x"67", x"97", x"56", x"76", x"44", x"55", x"44", x"59",
        x"99", x"AB", x"A7", x"67", x"88", x"75", x"58", x"98", x"79", x"A9", x"88", x"87", x"54", x"44", x"44", x"58",
        x"66", x"89", x"97", x"77", x"88", x"76", x"8A", x"98", x"9B", x"BB", x"BA", x"A8", x"64", x"33", x"34", x"45",
        x"55", x"56", x"78", x"89", x"A9", x"88", x"AB", x"87", x"9B", x"BB", x"BB", x"A8", x"64", x"33", x"33", x"45",
        x"77", x"55", x"58", x"9A", x"BB", x"9A", x"BA", x"76", x"9B", x"BA", x"BB", x"A7", x"54", x"33", x"34", x"57",
        x"97", x"65", x"56", x"8A", x"BB", x"99", x"A8", x"66", x"9A", x"99", x"AB", x"A8", x"54", x"44", x"47", x"9A",
        x"96", x"55", x"55", x"58", x"AB", x"87", x"66", x"57", x"AA", x"88", x"AB", x"A9", x"75", x"56", x"8B", x"BB",
        x"86", x"66", x"65", x"57", x"9A", x"86", x"65", x"69", x"BA", x"9A", x"BB", x"A9", x"87", x"67", x"AB", x"CB",
        x"76", x"77", x"67", x"89", x"AA", x"99", x"86", x"69", x"BA", x"AB", x"BB", x"BA", x"98", x"78", x"AB", x"BA",
        x"87", x"87", x"69", x"BB", x"AA", x"AB", x"A7", x"57", x"9A", x"AB", x"BB", x"BB", x"A9", x"89", x"AB", x"CA",
        x"A9", x"86", x"58", x"BB", x"A9", x"99", x"96", x"45", x"68", x"9A", x"AA", x"BB", x"A9", x"88", x"9B", x"CB",
        x"BA", x"96", x"57", x"99", x"87", x"55", x"65", x"44", x"55", x"79", x"9A", x"AA", x"97", x"66", x"69", x"BC",
        x"BB", x"A7", x"67", x"77", x"76", x"44", x"44", x"44", x"44", x"46", x"89", x"99", x"76", x"55", x"57", x"AB",
        x"AA", x"A9", x"88", x"77", x"87", x"54", x"33", x"34", x"44", x"45", x"78", x"87", x"66", x"66", x"56", x"8A",
        x"89", x"AA", x"A9", x"88", x"99", x"85", x"33", x"34", x"44", x"55", x"67", x"87", x"55", x"66", x"55", x"68"
    );

    -- the colours: set (3 bits), ramp (agate, crystal, lip, rock), stop (4), then Cr, Cb, Y. The lip's are plain in set 0, gilt in the others
    constant C_STP : t_b512 := (
        x"F8", x"10", x"26", x"00", x"EA", x"1D", x"5E", x"00", x"F0", x"0E", x"B5", x"00", x"03", x"FA", x"EF", x"00",
        x"05", x"14", x"1D", x"00", x"0D", x"27", x"51", x"00", x"0C", x"22", x"9D", x"00", x"04", x"05", x"F5", x"00",
        x"00", x"00", x"84", x"00", x"00", x"00", x"CF", x"00", x"00", x"00", x"FF", x"00", x"00", x"00", x"FF", x"00",
        x"03", x"FD", x"28", x"00", x"06", x"FA", x"4A", x"00", x"09", x"F8", x"6B", x"00", x"0C", x"F5", x"8B", x"00",
        x"0E", x"F4", x"26", x"00", x"1E", x"E2", x"65", x"00", x"1B", x"DC", x"B0", x"00", x"09", x"EF", x"E8", x"00",
        x"19", x"E7", x"37", x"00", x"29", x"CB", x"7E", x"00", x"21", x"C3", x"BF", x"00", x"08", x"EC", x"F2", x"00",
        x"18", x"E4", x"46", x"00", x"1F", x"D2", x"8A", x"00", x"1B", x"CF", x"C8", x"00", x"09", x"E5", x"F0", x"00",
        x"03", x"FC", x"25", x"00", x"06", x"F9", x"44", x"00", x"09", x"F6", x"63", x"00", x"0C", x"F4", x"80", x"00",
        x"16", x"F8", x"1B", x"00", x"31", x"E8", x"47", x"00", x"37", x"DB", x"86", x"00", x"17", x"E5", x"D9", x"00",
        x"07", x"FE", x"31", x"00", x"0C", x"FC", x"7F", x"00", x"07", x"FC", x"CF", x"00", x"00", x"00", x"FF", x"00",
        x"18", x"E4", x"46", x"00", x"1F", x"D2", x"8A", x"00", x"1B", x"CF", x"C8", x"00", x"09", x"E5", x"F0", x"00",
        x"04", x"FE", x"25", x"00", x"07", x"FD", x"43", x"00", x"0A", x"FB", x"61", x"00", x"0D", x"FA", x"7E", x"00",
        x"F1", x"02", x"20", x"00", x"E1", x"02", x"4D", x"00", x"E3", x"FD", x"97", x"00", x"F9", x"F9", x"EA", x"00",
        x"EC", x"FF", x"26", x"00", x"D2", x"FC", x"5F", x"00", x"CB", x"F8", x"A5", x"00", x"F1", x"FC", x"F1", x"00",
        x"18", x"E4", x"46", x"00", x"1F", x"D2", x"8A", x"00", x"1B", x"CF", x"C8", x"00", x"09", x"E5", x"F0", x"00",
        x"02", x"FD", x"24", x"00", x"03", x"FA", x"42", x"00", x"05", x"F8", x"60", x"00", x"06", x"F6", x"7C", x"00",
        x"14", x"0A", x"23", x"00", x"30", x"0D", x"58", x"00", x"30", x"06", x"A2", x"00", x"0C", x"01", x"EB", x"00",
        x"02", x"15", x"3C", x"00", x"02", x"1C", x"92", x"00", x"01", x"0E", x"D5", x"00", x"00", x"00", x"FF", x"00",
        x"18", x"E4", x"46", x"00", x"1F", x"D2", x"8A", x"00", x"1B", x"CF", x"C8", x"00", x"09", x"E5", x"F0", x"00",
        x"03", x"FF", x"26", x"00", x"05", x"FF", x"46", x"00", x"08", x"FE", x"65", x"00", x"0A", x"FE", x"83", x"00",
        x"EE", x"0D", x"22", x"00", x"D4", x"16", x"5D", x"00", x"D1", x"11", x"AA", x"00", x"F6", x"00", x"F3", x"00",
        x"ED", x"16", x"27", x"00", x"D7", x"29", x"64", x"00", x"D6", x"1F", x"B0", x"00", x"F9", x"04", x"F7", x"00",
        x"18", x"E4", x"46", x"00", x"1F", x"D2", x"8A", x"00", x"1B", x"CF", x"C8", x"00", x"09", x"E5", x"F0", x"00",
        x"01", x"FE", x"26", x"00", x"02", x"FD", x"46", x"00", x"03", x"FC", x"65", x"00", x"04", x"FB", x"83", x"00",
        x"00", x"01", x"0F", x"00", x"FF", x"03", x"3A", x"00", x"FF", x"03", x"98", x"00", x"00", x"FE", x"F4", x"00",
        x"FF", x"04", x"15", x"00", x"FE", x"07", x"4C", x"00", x"FC", x"08", x"AA", x"00", x"00", x"00", x"FF", x"00",
        x"18", x"E4", x"46", x"00", x"1F", x"D2", x"8A", x"00", x"1B", x"CF", x"C8", x"00", x"09", x"E5", x"F0", x"00",
        x"01", x"FF", x"1F", x"00", x"01", x"FF", x"38", x"00", x"01", x"FE", x"52", x"00", x"02", x"FE", x"6A", x"00",
        x"02", x"12", x"20", x"00", x"FA", x"1C", x"53", x"00", x"DA", x"04", x"9A", x"00", x"FA", x"F6", x"EE", x"00",
        x"F0", x"0C", x"2C", x"00", x"D8", x"06", x"75", x"00", x"E2", x"F6", x"C3", x"00", x"FC", x"F8", x"F9", x"00",
        x"18", x"E4", x"46", x"00", x"1F", x"D2", x"8A", x"00", x"1B", x"CF", x"C8", x"00", x"09", x"E5", x"F0", x"00",
        x"01", x"FE", x"24", x"00", x"02", x"FD", x"42", x"00", x"03", x"FC", x"60", x"00", x"04", x"FB", x"7C", x"00"
    );

    -- the built-in scene, 16 rows of 32 places: a stone with two hollows
    constant C_OWN : t_b512 := (
        x"00", x"01", x"02", x"09", x"10", x"1B", x"25", x"42", x"4F", x"58", x"58", x"5B", x"65", x"4D", x"4E", x"61",
        x"59", x"59", x"5A", x"55", x"5B", x"68", x"64", x"65", x"64", x"5E", x"53", x"42", x"3D", x"30", x"1D", x"11",
        x"01", x"00", x"03", x"14", x"1E", x"31", x"46", x"58", x"63", x"6E", x"66", x"67", x"6A", x"6E", x"6E", x"6E",
        x"69", x"69", x"6C", x"71", x"74", x"76", x"89", x"8C", x"82", x"78", x"6C", x"5C", x"57", x"43", x"1F", x"14",
        x"00", x"07", x"14", x"23", x"2A", x"3A", x"4F", x"55", x"5F", x"6A", x"72", x"74", x"6F", x"7E", x"85", x"89",
        x"86", x"80", x"7B", x"7F", x"87", x"95", x"A8", x"B0", x"A8", x"A0", x"8F", x"7D", x"6A", x"52", x"37", x"21",
        x"04", x"1B", x"28", x"33", x"39", x"44", x"54", x"54", x"5D", x"67", x"80", x"85", x"7B", x"8E", x"9B", x"A7",
        x"A3", x"99", x"8A", x"89", x"94", x"B1", x"BF", x"D0", x"D0", x"C9", x"B3", x"9B", x"79", x"5F", x"51", x"35",
        x"21", x"30", x"3D", x"47", x"59", x"60", x"5E", x"75", x"84", x"94", x"8F", x"95", x"9E", x"B3", x"BF", x"C5",
        x"BA", x"AE", x"A2", x"95", x"98", x"B0", x"CE", x"EB", x"FF", x"EE", x"CA", x"AC", x"8B", x"6A", x"49", x"43",
        x"3B", x"48", x"4E", x"51", x"64", x"71", x"77", x"92", x"9C", x"9E", x"B5", x"C4", x"CD", x"DC", x"DF", x"D6",
        x"D1", x"C3", x"B2", x"AB", x"A6", x"A5", x"B9", x"CF", x"E5", x"EA", x"D5", x"C0", x"98", x"76", x"5D", x"53",
        x"50", x"5B", x"5D", x"5C", x"6F", x"7F", x"8B", x"A4", x"B0", x"BB", x"D2", x"E7", x"FA", x"FF", x"FF", x"F9",
        x"F7", x"E1", x"C4", x"B9", x"AC", x"9D", x"9F", x"A8", x"B6", x"C4", x"C6", x"BC", x"99", x"79", x"60", x"5A",
        x"59", x"65", x"66", x"66", x"74", x"87", x"9A", x"AD", x"BC", x"D3", x"E2", x"FA", x"FF", x"FE", x"FE", x"FF",
        x"FF", x"F7", x"CF", x"BF", x"AF", x"9A", x"8F", x"8D", x"9A", x"A3", x"AA", x"A6", x"8E", x"72", x"58", x"5D",
        x"67", x"7B", x"7F", x"7E", x"86", x"98", x"B0", x"C2", x"D0", x"E3", x"EC", x"FE", x"FF", x"FF", x"FF", x"FA",
        x"FD", x"E9", x"C8", x"C1", x"AF", x"91", x"86", x"7F", x"87", x"88", x"90", x"91", x"82", x"6D", x"54", x"5A",
        x"68", x"6C", x"7B", x"95", x"91", x"9F", x"B6", x"B3", x"BE", x"D2", x"F3", x"FF", x"FA", x"FF", x"F1", x"DD",
        x"CC", x"C5", x"C4", x"B2", x"A6", x"9C", x"8A", x"7B", x"76", x"6A", x"69", x"63", x"60", x"51", x"38", x"4E",
        x"61", x"6B", x"7D", x"93", x"A2", x"A7", x"A6", x"A7", x"B3", x"CD", x"DE", x"ED", x"EE", x"E5", x"D0", x"BE",
        x"B2", x"AC", x"A5", x"9E", x"94", x"89", x"73", x"63", x"5C", x"53", x"51", x"4D", x"4B", x"42", x"32", x"44",
        x"59", x"67", x"76", x"84", x"9C", x"A0", x"97", x"9A", x"A8", x"C5", x"C8", x"D6", x"E1", x"D0", x"BB", x"A9",
        x"A3", x"9B", x"8C", x"8B", x"80", x"72", x"62", x"54", x"4C", x"42", x"3F", x"3C", x"37", x"30", x"26", x"38",
        x"50", x"58", x"64", x"75", x"78", x"86", x"9F", x"90", x"9A", x"B7", x"BC", x"C7", x"CB", x"B9", x"A4", x"93",
        x"8D", x"8A", x"87", x"7E", x"72", x"64", x"68", x"61", x"55", x"37", x"27", x"1C", x"1B", x"11", x"00", x"25",
        x"46", x"4D", x"55", x"5B", x"69", x"6F", x"6C", x"8A", x"92", x"97", x"9F", x"A7", x"A6", x"A7", x"92", x"75",
        x"70", x"6E", x"71", x"67", x"5D", x"53", x"61", x"59", x"3B", x"34", x"1F", x"06", x"05", x"00", x"00", x"17",
        x"2B", x"35", x"3E", x"49", x"49", x"55", x"67", x"6F", x"77", x"87", x"86", x"8C", x"8E", x"86", x"74", x"64",
        x"5A", x"53", x"4C", x"4A", x"43", x"3E", x"45", x"40", x"2A", x"1C", x"07", x"00", x"00", x"00", x"00", x"0E",
        x"19", x"26", x"2E", x"3B", x"2D", x"40", x"67", x"58", x"5F", x"79", x"6D", x"70", x"76", x"61", x"53", x"51",
        x"43", x"3A", x"2C", x"34", x"30", x"2A", x"22", x"1C", x"11", x"00", x"00", x"03", x"01", x"00", x"00", x"06"
    );

    -- rough stone, 16 rows of 32 places of 4 pixels: how it falls across and down, 4 bits each
    constant C_ROC : t_b512 := (
        x"D3", x"D2", x"C1", x"E0", x"3E", x"5E", x"2E", x"0E", x"D2", x"D5", x"F6", x"05", x"23", x"F2", x"04", x"24",
        x"12", x"F0", x"10", x"E3", x"F3", x"21", x"E0", x"EF", x"40", x"40", x"00", x"F0", x"02", x"02", x"14", x"F3",
        x"D4", x"B2", x"C1", x"F3", x"23", x"41", x"0E", x"0C", x"2D", x"F0", x"02", x"04", x"05", x"16", x"07", x"04",
        x"F1", x"02", x"23", x"03", x"D4", x"E2", x"DE", x"0F", x"52", x"32", x"02", x"03", x"03", x"13", x"14", x"F4",
        x"D4", x"B4", x"E6", x"F7", x"F5", x"11", x"EF", x"FE", x"3E", x"1E", x"30", x"33", x"14", x"14", x"F2", x"D1",
        x"02", x"13", x"22", x"12", x"E4", x"D5", x"C4", x"13", x"62", x"32", x"23", x"04", x"04", x"24", x"14", x"F3",
        x"E0", x"D2", x"E3", x"E1", x"D1", x"E1", x"EF", x"00", x"20", x"10", x"50", x"40", x"10", x"00", x"E1", x"E3",
        x"13", x"02", x"10", x"20", x"12", x"D5", x"B4", x"F3", x"41", x"31", x"31", x"11", x"12", x"12", x"F0", x"FF",
        x"F0", x"F0", x"D0", x"DF", x"02", x"D3", x"D1", x"11", x"11", x"10", x"4F", x"3E", x"2E", x"30", x"03", x"E2",
        x"ED", x"EB", x"0A", x"3A", x"3B", x"FC", x"BE", x"F2", x"44", x"33", x"10", x"2E", x"1E", x"FE", x"FF", x"F0",
        x"F2", x"F3", x"D4", x"E4", x"13", x"C2", x"D4", x"04", x"03", x"13", x"32", x"11", x"40", x"51", x"01", x"A0",
        x"AD", x"EC", x"0C", x"2B", x"29", x"09", x"0B", x"3F", x"40", x"0E", x"FE", x"0D", x"1D", x"1F", x"20", x"F2",
        x"04", x"04", x"E4", x"D5", x"E1", x"D0", x"F2", x"01", x"01", x"12", x"21", x"12", x"21", x"4E", x"1E", x"A0",
        x"91", x"E1", x"F1", x"FE", x"1A", x"1A", x"2C", x"3C", x"4B", x"0B", x"0B", x"1D", x"1D", x"3E", x"31", x"03",
        x"01", x"EF", x"ED", x"EF", x"C0", x"D0", x"FF", x"00", x"21", x"02", x"22", x"11", x"11", x"20", x"1F", x"CF",
        x"B1", x"D2", x"D1", x"BF", x"EC", x"2A", x"4B", x"3D", x"3D", x"0B", x"1B", x"2C", x"2E", x"5F", x"4F", x"2F",
        x"1F", x"BE", x"EC", x"0C", x"CC", x"DD", x"11", x"03", x"33", x"13", x"24", x"04", x"F2", x"20", x"FE", x"EE",
        x"CF", x"D0", x"CF", x"A0", x"D2", x"00", x"5E", x"4E", x"0D", x"FC", x"2D", x"4D", x"3F", x"50", x"2F", x"3F",
        x"0E", x"AD", x"DE", x"FE", x"CD", x"1E", x"42", x"14", x"13", x"11", x"20", x"11", x"D2", x"F0", x"EF", x"EF",
        x"D0", x"D0", x"C0", x"E2", x"F5", x"D5", x"22", x"2D", x"0C", x"0D", x"2E", x"4D", x"5D", x"6E", x"2F", x"3F",
        x"FA", x"BA", x"FC", x"FE", x"D0", x"21", x"5F", x"2F", x"EE", x"EC", x"29", x"3A", x"ED", x"FE", x"01", x"E3",
        x"D3", x"D3", x"D3", x"F3", x"03", x"C3", x"E0", x"FD", x"1C", x"1D", x"2D", x"4E", x"5F", x"5D", x"3C", x"2B",
        x"EC", x"CB", x"1D", x"2F", x"02", x"02", x"42", x"21", x"CF", x"CE", x"0C", x"39", x"19", x"2D", x"2E", x"FF",
        x"D0", x"E1", x"D2", x"D1", x"F0", x"C0", x"C2", x"E1", x"12", x"01", x"20", x"61", x"51", x"2E", x"1C", x"2B",
        x"EE", x"DE", x"3F", x"30", x"10", x"12", x"32", x"00", x"BF", x"BF", x"CD", x"09", x"39", x"4A", x"2B", x"FA",
        x"0A", x"0E", x"DF", x"D0", x"EF", x"F0", x"E3", x"F5", x"05", x"05", x"37", x"45", x"31", x"00", x"0F", x"3F",
        x"DB", x"EE", x"3F", x"2E", x"2D", x"3F", x"10", x"FF", x"BF", x"AE", x"AD", x"FD", x"3D", x"4B", x"19", x"FA",
        x"2C", x"3E", x"EF", x"D1", x"F2", x"13", x"13", x"03", x"05", x"15", x"25", x"03", x"10", x"00", x"FF", x"1D",
        x"E0", x"00", x"2E", x"2C", x"3D", x"5E", x"2F", x"FF", x"AE", x"9D", x"BF", x"12", x"34", x"12", x"0F", x"10",
        x"31", x"30", x"01", x"F1", x"01", x"02", x"F0", x"10", x"21", x"13", x"13", x"D1", x"00", x"00", x"E0", x"F0",
        x"E4", x"E3", x"E0", x"1D", x"3C", x"5C", x"2C", x"FC", x"9D", x"BF", x"E3", x"23", x"42", x"F2", x"F1", x"21",
        x"32", x"20", x"0F", x"EF", x"0E", x"1F", x"F1", x"0F", x"4F", x"30", x"01", x"D1", x"F2", x"01", x"03", x"F4"
    );

    -- the lip: how wide it can be (3 bits), distance from the edge (6, signed) -> 16 = on it, + the place across it
    constant C_LIP : t_b512 := (
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"19", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"16", x"17", x"18",
        x"1A", x"1A", x"1B", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"14", x"15", x"15", x"16", x"17", x"18", x"19",
        x"1A", x"1B", x"1C", x"1C", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"12", x"13", x"14", x"15", x"16", x"16", x"17", x"18", x"19", x"19",
        x"1B", x"1B", x"1C", x"1D", x"1D", x"1E", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"11", x"12", x"12", x"13", x"14", x"14", x"15", x"16", x"16", x"17", x"18", x"18", x"19", x"1A",
        x"1B", x"1B", x"1C", x"1D", x"1D", x"1E", x"1F", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"10",
        x"11", x"12", x"12", x"13", x"13", x"14", x"15", x"15", x"16", x"16", x"17", x"18", x"18", x"19", x"1A", x"1A",
        x"1B", x"1C", x"1C", x"1D", x"1D", x"1E", x"1E", x"1F", x"1F", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"10", x"10", x"11", x"11", x"12",
        x"12", x"13", x"13", x"14", x"14", x"15", x"16", x"16", x"17", x"17", x"18", x"18", x"19", x"19", x"1A", x"1A",
        x"1B", x"1B", x"1C", x"1C", x"1D", x"1D", x"1E", x"1E", x"1F", x"1F", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00",
        x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"00", x"10", x"10", x"11", x"11", x"12", x"12", x"13", x"13",
        x"13", x"14", x"14", x"15", x"15", x"16", x"16", x"17", x"17", x"18", x"18", x"19", x"19", x"1A", x"1A", x"1A"
    );

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (a = the accumulator, "<" an input, "st >" an output, [x] = plus the index)
    --
    --| .in  k1 0
    --| .in  k2 1
    --| .in  k3 2
    --| .in  k4 3
    --| .in  k5 4
    --| .in  k6 5
    --| .in  p12 7
    --| .in  n 8                 ; cells counted beyond the line, 0 .. 512
    --| .in  en 9                ; how many are "enough": 512, 256, 128 (1080, 720, SD)
    --| .in  cls 10              ; 0 = 1080 lines, 1 = 720, 2 = 576, 3 = 480
    --| .in  ft 11               ; sixtieths of a second in a field: 1 or 2
    --| .out x 8 4
    --| .out thr 8 3
    --| .out low 8 2
    --| .out g 8 1
    --| .out b 8 0
    --| .out sh 7 4
    --| .out cam 7 3
    --| .out lx 7 2
    --| .out ly 7 1
    --| .out oy 7 0
    --| .out ox 6 4
    --| .in  rom 6               ; the colour stop chosen by "rs", the set and x, 128 a step
    --| .in  bk 12               ; 1 = lamp behind the stone (S8)
    --| .out th 6 3              ; the hollow's edge, 1024 = 1
    --| .out dx 6 2              ; a pixel and a line in cells of the crystals' grid, 65536 = 1
    --| .out dy 6 1
    --| .out g1 6 0              ; x = 0: the lamp's angle, 1: the pitch, for the joints
    --| .out g2 5 4              ; x = 0: the pool of light, across, 1: down, 3: the window on the polish
    --| .out sl 5 3              ; the band table: how much a step adds; the number sent before it is the bands'
    --| .out ac 5 2              ; where it starts, and go; sent twice in a row = the bands (the first is how far they have grown)
    --| .out rs 5 1              ; the palette: ramp, stop and set
    --| .out pl 5 0              ; a colour's Y, Cb, Cr (x = 2, 1, 0)
    --|
    --| ; time in sixtieths of a second; the globes of the Osc picture drift with it
    --| start:  ld   fc
    --|         add  <ft
    --|         st   fc
    --|         st   >ox
    --|         shr  2
    --|         st   >oy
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
    --|         sub  <en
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
    --|
    --| ; smoothing: r+1 = 1/step, 4096 = 1, sm0 at K5 = 0 and sm1 / 2 more at 100 %. K5 glides
    --|         ld   h5
    --|         sub  e5
    --|         shr  2
    --|         add  e5
    --|         st   e5
    --|         ld   <cls
    --|         st   >x
    --|         ld   e5
    --|         mul  sm1[x]
    --|         add  sm0[x]
    --|         st   r+1
    --|         sub  c4096
    --|         st   >sh                 ; delay across: 16 (1/step - 1) pixels
    --|
    --| ; y = 2^27 / r, three times: one step of Newton's a field, y (2 - r y)
    --|         ld   two
    --| nw:     st   xv
    --|         st   >x
    --|         ld   y[x]
    --|         mul  r[x]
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
    --|         ld   y[x]
    --|         mul  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         st   y[x]
    --|         sub  c4096
    --|         jp   nw1
    --|         ld   c4096
    --|         st   y[x]
    --| nw1:    ld   xv
    --|         sub  one
    --|         jp   nw
    --|         ld   y+1
    --|         add  c256
    --|         st   >b
    --|         ld   h6                  ; camera strength; the gain is 0 with it
    --|         st   >cam
    --|         sub  c512
    --|         jn   gain
    --|         ld   y
    --|         jmp  gain1
    --| gain:   ld   zero
    --| gain1:  st   >g
    --|
    --| ; the lamp: K2 near the middle still, left it swings, right it circles, faster further out
    --|         ld   h+1
    --|         sub  cmid
    --|         st   t
    --|         jp   lamp1
    --|         ld   zero
    --|         sub  t
    --| lamp1:  sub  cdead
    --|         jp   lamp2
    --|         ld   zero
    --| lamp2:  st   dv
    --|         mul  dv
    --|         shr  3
    --|         st   dv
    --|         ld   <ft
    --|         sub  two
    --|         jn   lamp3
    --|         ld   dv
    --|         add  dv
    --|         st   dv
    --| lamp3:  ld   t
    --|         jn   swing
    --|         ld   p
    --|         add  dv
    --|         jmp  lamp4
    --| swing:  ld   p+2
    --|         add  dv
    --|         st   p+2
    --|         ld   cswing              ; 67 degrees each way; the lamp eases to where the swing is
    --|         mul  s+2
    --|         sub  p
    --|         shr  4
    --|         add  p
    --| lamp4:  st   p
    --|         add  c4000
    --|         st   p+1
    --|
    --| ; s = sin p, 32763 = 1, for the four phases p (65536 = a turn): p+0 the lamp's place, p+1 a quarter ahead, p+2 its swing, p+3 free
    --|         ld   three
    --| sine:   st   xv
    --|         st   >x
    --|         ld   p[x]
    --|         jp   sine1
    --|         add  c8000
    --| sine1:  st   t                   ; u = t / 32768 along half a turn
    --|         ld   c7fff
    --|         sub  t
    --|         st   q
    --|         ld   t
    --|         add  t
    --|         mul  q                   ; u (1 - u), 32768 = 1
    --|         st   q
    --|         add  q
    --|         st   q
    --|         add  q
    --|         st   q                   ; v = 4 u (1 - u): the sine is close to v (3/4 + v/4)
    --|         mul  q
    --|         st   t
    --|         ld   q
    --|         shr  1
    --|         add  q
    --|         add  t
    --|         shr  1
    --|         st   s[x]
    --|         ld   p[x]
    --|         jp   sine2
    --|         ld   zero
    --|         sub  s[x]
    --|         st   s[x]
    --| sine2:  ld   xv
    --|         sub  one
    --|         jp   sine
    --|         ld   s
    --|         st   >lx
    --|         ld   zero
    --|         sub  s+1
    --|         st   >ly
    --|
    --|
    --| ; GEODE. The hollow's edge: 1.06 - 1.095 P12, 16384 = 1. It eases there
    --|         ld   h5+3
    --|         mul  cth
    --|         sub  h5+3
    --|         add  cth+1
    --|         sub  th
    --|         shr  2
    --|         add  th
    --|         st   th
    --|         st   >th
    --|         sub  cmin                ; r+2 for the loop above: y+2 = 8192 over it, never over less than a quarter
    --|         jp   th1
    --|         ld   zero
    --| th1:    add  cmin
    --|         st   r+2
    --|
    --| ; how much of the picture's light the crystals take: a slope and a start for the table. More as the stone opens; behind: as if closed
    --|         ld   <bk
    --|         sub  one
    --|         jp   op2
    --|         ld   th
    --|         jp   op1
    --|         ld   zero
    --| op1:    st   t
    --|         sub  c60
    --|         jn   op3
    --| op2:    ld   c60
    --|         st   t
    --| op3:    ld   t
    --|         mul  cop
    --|         st   q
    --|         ld   cop+1
    --|         sub  q
    --|         st   >sl
    --|         ld   t
    --|         mul  c25600
    --|         sub  c25600
    --|         st   >ac
    --|
    --| ; g = 100 % - K1, 100 % - K3, K3, eased; w = 1 .. 1/5.8 by equal ratios: (1 - .838 g + .253 g g) squared, 32768 = 1
    --|         ld   c7fff
    --|         sub  h
    --|         sub  g
    --|         shr  2
    --|         add  g
    --|         st   g
    --|         ld   c7fff
    --|         sub  h+2
    --|         sub  g+1
    --|         shr  3
    --|         add  g+1
    --|         st   g+1
    --|         ld   c7fff
    --|         sub  g+1
    --|         st   g+2
    --|         ld   two
    --| geo:    st   xv
    --|         st   >x
    --|         ld   g[x]
    --|         mul  cgeo
    --|         st   t
    --|         ld   cgeo+1
    --|         sub  t
    --|         st   t
    --|         ld   g[x]
    --|         mul  t
    --|         st   t
    --|         ld   c7fff
    --|         sub  t
    --|         sub  t
    --|         st   t
    --|         mul  t
    --|         st   t
    --|         add  t
    --|         st   w[x]
    --|         st   >g1
    --|         ld   xv
    --|         sub  one
    --|         jp   geo
    --|         ld   <cls
    --|         st   >x
    --|         ld   w+2
    --|         mul  cwx[x]
    --|         st   >dx
    --|         ld   w+2
    --|         mul  cwy[x]
    --|         st   >dy
    --|
    --| ; what stands where the lamp is
    --|         ld   three
    --| lam:    st   xv
    --|         st   >x
    --|         ld   lmk[x]
    --|         mul  s[x]
    --|         add  lmc[x]
    --|         st   >g2
    --|         ld   xv
    --|         sub  one
    --|         jp   lam
    --|         ld   p
    --|         st   p+3
    --|         st   >g1
    --|
    --| ; the palette: one of its four ramps a field, from black through four stops, sixteen steps each. x = 2, 1, 0: Y, Cb, Cr
    --|         ld   zero
    --|         st   v
    --|         st   v+1
    --|         st   v+2
    --|         ld   rc
    --|         add  c4000
    --|         st   rc
    --|         ld   h+3
    --|         shr  3
    --|         add  rc
    --|         st   qs
    --|         ld   three
    --| pseg:   st   sg
    --|         ld   qs
    --|         st   >rs
    --|         add  c4096
    --|         st   qs
    --|         ld   two
    --| psl:    st   xv
    --|         st   >x
    --|         ld   <rom
    --|         sub  v[x]
    --|         shr  4
    --|         st   dl[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   psl
    --|         ld   c15
    --| pst:    st   pc
    --|         ld   two
    --| pch:    st   xv
    --|         st   >x
    --|         ld   v[x]
    --|         st   >pl
    --|         add  dl[x]
    --|         st   v[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   pch
    --|         ld   pc
    --|         sub  one
    --|         jp   pst
    --|         ld   sg
    --|         sub  one
    --|         jp   pseg
    --|
    --| ; the bands: 5 .. 30 between dark and the edge, outward, a tenth of one a second
    --|         ld   <bk
    --|         st   >x
    --|         ld   w
    --|         mul  clr
    --|         mul  y+2
    --|         st   >sl
    --|         ld   y+2
    --|         mul  bsl[b]
    --|         st   >sl
    --|         ld   fc
    --|         st   >ac
    --|         ld   bof[b]
    --|         st   >ac
    --| halt:   jmp  halt
    --|
    --| .data
    --| .align 4
    --| h:      0, 0, 0, 0
    --| h5:     8192
    --| h6:     32736
    --|         0, 0
    --| st:     512, 512, 512, 512
    --| sm1:    25344, 16299, 11136, 11136      ; one over the step is sm0 + sm1 x K5 (x 128 x 32, x 2): 38 + 99, 33 + 63.7, 33 + 43.5
    --| sm0:    4864, 4224, 4224, 4224
    --| p:      -7646, 8738, -10536, 0
    --| s:      0, 0, 0, 0
    --| tg:     4096, 4096
    --| us:     4096, 4096
    --| .align 4
    --| r:      23000, 8192, 9830, 0
    --| y:      5836, 16384, 13653, 0
    --| ph:     0
    --| fc:     0
    --| e5:     8192
    --| xv:     0
    --| t:      0
    --| q:      0
    --| dv:     0
    --| zero:   0
    --| one:    1
    --| two:    2
    --| three:  3
    --| c128:   128
    --| c256:   256
    --| c512:   512
    --| c2048:  2048
    --| c4096:  4096
    --| cmax:   25952
    --| c4000:  16#4000#
    --| c8000:  16#8000#
    --| c7fff:  16#7FFF#
    --| cmid:   16384
    --| cdead:  320
    --| cswing: 24400
    --| .align 4
    --| g:      16383, 16383, 16384, 0
    --| w:      13600, 13600, 13600, 0
    --| cwx:    7710, 11565, 15420, 15420       ; 2 x 65536 / 17 x pixels of 1080 lines in a pixel and in a line
    --| cwy:    7710, 11565, 14456, 17347
    --| lmk:    328, 688, 0, 1072
    --| lmc:    240, -540, 0, 1002
    --| v:      0, 0, 0, 0
    --| dl:     0, 0, 0, 0
    --| bsl:    5248, 3680
    --| bof:    13107, 0
    --| cth:    29648, 17367
    --| cop:    2187, 836
    --| cgeo:   16572, 27448
    --| th:     9830
    --| cmin:   4120
    --| c60:    9830
    --| c25600: 25600
    --| clr:    30212
    --| c15:    15
    --| rc:     0
    --| qs:     0
    --| sg:     0
    --| pc:     0
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"01AD",  -- 000 start  ld   fc
        x"120B",  -- 001        add  <ft
        x"81AD",  -- 002        st   fc
        x"8250",  -- 003        st   >ox
        x"5004",  -- 004        shr  2
        x"8281",  -- 005        st   >oy
        x"01B6",  -- 006        ld   three
        x"81AF",  -- 007 hold   st   xv
        x"8310",  -- 008        st   >x
        x"0E00",  -- 009        ld   <k1[x]
        x"3D84",  -- 010        sub  h[x]
        x"81B0",  -- 011        st   t
        x"E00F",  -- 012        jp   hold1
        x"01B3",  -- 013        ld   zero
        x"31B0",  -- 014        sub  t
        x"31B7",  -- 015 hold1  sub  c128
        x"D013",  -- 016        jn   hold2
        x"0E00",  -- 017        ld   <k1[x]
        x"8D84",  -- 018        st   h[x]
        x"0E04",  -- 019 hold2  ld   <k5[x]
        x"3D88",  -- 020        sub  h5[x]
        x"81B0",  -- 021        st   t
        x"E019",  -- 022        jp   hold3
        x"01B3",  -- 023        ld   zero
        x"31B0",  -- 024        sub  t
        x"31B7",  -- 025 hold3  sub  c128
        x"D01D",  -- 026        jn   hold4
        x"0E04",  -- 027        ld   <k5[x]
        x"8D88",  -- 028        st   h5[x]
        x"01AF",  -- 029 hold4  ld   xv
        x"31B4",  -- 030        sub  one
        x"E007",  -- 031        jp   hold
        x"01AC",  -- 032        ld   ph
        x"501C",  -- 033        shr  14
        x"8310",  -- 034        st   >x                  ; bit 0: which bound, bit 1: in
        x"0208",  -- 035        ld   <n
        x"3209",  -- 036        sub  <en
        x"81B0",  -- 037        st   t
        x"01AC",  -- 038        ld   ph
        x"D032",  -- 039        jn   lin
        x"01B0",  -- 040        ld   t
        x"D043",  -- 041        jn   lno
        x"05A0",  -- 042        ld   tg[b]
        x"3D8C",  -- 043        sub  st[x]
        x"85A0",  -- 044        st   tg[b]
        x"31BA",  -- 045        sub  c2048
        x"E03D",  -- 046        jp   lyes
        x"01BA",  -- 047        ld   c2048
        x"85A0",  -- 048        st   tg[b]
        x"C043",  -- 049        jmp  lno
        x"01B0",  -- 050 lin    ld   t
        x"1208",  -- 051        add  <n
        x"E043",  -- 052        jp   lno
        x"01A0",  -- 053        ld   tg
        x"11A1",  -- 054        add  tg+1
        x"1D8C",  -- 055        add  st[x]
        x"31BC",  -- 056        sub  cmax                ; never closer together than 0.21
        x"E043",  -- 057        jp   lno
        x"05A0",  -- 058        ld   tg[b]
        x"1D8C",  -- 059        add  st[x]
        x"85A0",  -- 060        st   tg[b]
        x"0D8C",  -- 061 lyes   ld   st[x]
        x"31BB",  -- 062        sub  c4096
        x"E045",  -- 063        jp   lnext
        x"0D8C",  -- 064        ld   st[x]
        x"1D8C",  -- 065        add  st[x]
        x"C044",  -- 066        jmp  lset
        x"01B9",  -- 067 lno    ld   c512
        x"8D8C",  -- 068 lset   st   st[x]
        x"01AC",  -- 069 lnext  ld   ph                  ; the line for the next count
        x"11BD",  -- 070        add  c4000
        x"81AC",  -- 071        st   ph
        x"501C",  -- 072        shr  14
        x"8310",  -- 073        st   >x
        x"01AC",  -- 074        ld   ph
        x"D04E",  -- 075        jn   lin2
        x"05A0",  -- 076        ld   tg[b]
        x"C050",  -- 077        jmp  lthr
        x"05A0",  -- 078 lin2   ld   tg[b]
        x"1D8C",  -- 079        add  st[x]
        x"8308",  -- 080 lthr   st   >thr
        x"01A0",  -- 081        ld   tg
        x"31A2",  -- 082        sub  us
        x"5006",  -- 083        shr  3
        x"11A2",  -- 084        add  us
        x"81A2",  -- 085        st   us
        x"01A1",  -- 086        ld   tg+1
        x"31A3",  -- 087        sub  us+1
        x"5006",  -- 088        shr  3
        x"11A3",  -- 089        add  us+1
        x"81A3",  -- 090        st   us+1
        x"01BF",  -- 091        ld   c7fff
        x"31A2",  -- 092        sub  us
        x"31A3",  -- 093        sub  us+1
        x"81B0",  -- 094        st   t
        x"500A",  -- 095        shr  5
        x"11A2",  -- 096        add  us
        x"8304",  -- 097        st   >low
        x"01B0",  -- 098        ld   t
        x"5008",  -- 099        shr  4
        x"81A4",  -- 100        st   r
        x"01B0",  -- 101        ld   t
        x"31A4",  -- 102        sub  r
        x"81A4",  -- 103        st   r
        x"0188",  -- 104        ld   h5
        x"31AE",  -- 105        sub  e5
        x"5004",  -- 106        shr  2
        x"11AE",  -- 107        add  e5
        x"81AE",  -- 108        st   e5
        x"020A",  -- 109        ld   <cls
        x"8310",  -- 110        st   >x
        x"01AE",  -- 111        ld   e5
        x"4D90",  -- 112        mul  sm1[x]
        x"1D94",  -- 113        add  sm0[x]
        x"81A5",  -- 114        st   r+1
        x"31BB",  -- 115        sub  c4096
        x"8290",  -- 116        st   >sh                 ; delay across: 16 (1/step - 1) pixels
        x"01B5",  -- 117        ld   two
        x"81AF",  -- 118 nw     st   xv
        x"8310",  -- 119        st   >x
        x"0DA8",  -- 120        ld   y[x]
        x"4DA4",  -- 121        mul  r[x]
        x"81B0",  -- 122        st   t
        x"01BB",  -- 123        ld   c4096
        x"31B0",  -- 124        sub  t
        x"81B0",  -- 125        st   t
        x"11B0",  -- 126        add  t
        x"81B0",  -- 127        st   t
        x"11B0",  -- 128        add  t
        x"81B0",  -- 129        st   t
        x"11B0",  -- 130        add  t
        x"81B0",  -- 131        st   t
        x"0DA8",  -- 132        ld   y[x]
        x"41B0",  -- 133        mul  t
        x"81B0",  -- 134        st   t
        x"11B0",  -- 135        add  t
        x"81B0",  -- 136        st   t
        x"11B0",  -- 137        add  t
        x"8DA8",  -- 138        st   y[x]
        x"31BB",  -- 139        sub  c4096
        x"E08F",  -- 140        jp   nw1
        x"01BB",  -- 141        ld   c4096
        x"8DA8",  -- 142        st   y[x]
        x"01AF",  -- 143 nw1    ld   xv
        x"31B4",  -- 144        sub  one
        x"E076",  -- 145        jp   nw
        x"01A9",  -- 146        ld   y+1
        x"11B8",  -- 147        add  c256
        x"8301",  -- 148        st   >b
        x"0189",  -- 149        ld   h6                  ; camera strength; the gain is 0 with it
        x"8288",  -- 150        st   >cam
        x"31B9",  -- 151        sub  c512
        x"D09B",  -- 152        jn   gain
        x"01A8",  -- 153        ld   y
        x"C09C",  -- 154        jmp  gain1
        x"01B3",  -- 155 gain   ld   zero
        x"8302",  -- 156 gain1  st   >g
        x"0185",  -- 157        ld   h+1
        x"31C0",  -- 158        sub  cmid
        x"81B0",  -- 159        st   t
        x"E0A3",  -- 160        jp   lamp1
        x"01B3",  -- 161        ld   zero
        x"31B0",  -- 162        sub  t
        x"31C1",  -- 163 lamp1  sub  cdead
        x"E0A6",  -- 164        jp   lamp2
        x"01B3",  -- 165        ld   zero
        x"81B2",  -- 166 lamp2  st   dv
        x"41B2",  -- 167        mul  dv
        x"5006",  -- 168        shr  3
        x"81B2",  -- 169        st   dv
        x"020B",  -- 170        ld   <ft
        x"31B5",  -- 171        sub  two
        x"D0B0",  -- 172        jn   lamp3
        x"01B2",  -- 173        ld   dv
        x"11B2",  -- 174        add  dv
        x"81B2",  -- 175        st   dv
        x"01B0",  -- 176 lamp3  ld   t
        x"D0B5",  -- 177        jn   swing
        x"0198",  -- 178        ld   p
        x"11B2",  -- 179        add  dv
        x"C0BD",  -- 180        jmp  lamp4
        x"019A",  -- 181 swing  ld   p+2
        x"11B2",  -- 182        add  dv
        x"819A",  -- 183        st   p+2
        x"01C2",  -- 184        ld   cswing              ; 67 degrees each way; the lamp eases to where the swing is
        x"419E",  -- 185        mul  s+2
        x"3198",  -- 186        sub  p
        x"5008",  -- 187        shr  4
        x"1198",  -- 188        add  p
        x"8198",  -- 189 lamp4  st   p
        x"11BD",  -- 190        add  c4000
        x"8199",  -- 191        st   p+1
        x"01B6",  -- 192        ld   three
        x"81AF",  -- 193 sine   st   xv
        x"8310",  -- 194        st   >x
        x"0D98",  -- 195        ld   p[x]
        x"E0C6",  -- 196        jp   sine1
        x"11BE",  -- 197        add  c8000
        x"81B0",  -- 198 sine1  st   t                   ; u = t / 32768 along half a turn
        x"01BF",  -- 199        ld   c7fff
        x"31B0",  -- 200        sub  t
        x"81B1",  -- 201        st   q
        x"01B0",  -- 202        ld   t
        x"11B0",  -- 203        add  t
        x"41B1",  -- 204        mul  q                   ; u (1 - u), 32768 = 1
        x"81B1",  -- 205        st   q
        x"11B1",  -- 206        add  q
        x"81B1",  -- 207        st   q
        x"11B1",  -- 208        add  q
        x"81B1",  -- 209        st   q                   ; v = 4 u (1 - u): the sine is close to v (3/4 + v/4)
        x"41B1",  -- 210        mul  q
        x"81B0",  -- 211        st   t
        x"01B1",  -- 212        ld   q
        x"5002",  -- 213        shr  1
        x"11B1",  -- 214        add  q
        x"11B0",  -- 215        add  t
        x"5002",  -- 216        shr  1
        x"8D9C",  -- 217        st   s[x]
        x"0D98",  -- 218        ld   p[x]
        x"E0DF",  -- 219        jp   sine2
        x"01B3",  -- 220        ld   zero
        x"3D9C",  -- 221        sub  s[x]
        x"8D9C",  -- 222        st   s[x]
        x"01AF",  -- 223 sine2  ld   xv
        x"31B4",  -- 224        sub  one
        x"E0C1",  -- 225        jp   sine
        x"019C",  -- 226        ld   s
        x"8284",  -- 227        st   >lx
        x"01B3",  -- 228        ld   zero
        x"319D",  -- 229        sub  s+1
        x"8282",  -- 230        st   >ly
        x"018B",  -- 231        ld   h5+3
        x"41E8",  -- 232        mul  cth
        x"318B",  -- 233        sub  h5+3
        x"11E9",  -- 234        add  cth+1
        x"31EE",  -- 235        sub  th
        x"5004",  -- 236        shr  2
        x"11EE",  -- 237        add  th
        x"81EE",  -- 238        st   th
        x"8248",  -- 239        st   >th
        x"31EF",  -- 240        sub  cmin                ; r+2 for the loop above: y+2 = 8192 over it, never over less than a quarter
        x"E0F3",  -- 241        jp   th1
        x"01B3",  -- 242        ld   zero
        x"11EF",  -- 243 th1    add  cmin
        x"81A6",  -- 244        st   r+2
        x"020C",  -- 245        ld   <bk
        x"31B4",  -- 246        sub  one
        x"E0FE",  -- 247        jp   op2
        x"01EE",  -- 248        ld   th
        x"E0FB",  -- 249        jp   op1
        x"01B3",  -- 250        ld   zero
        x"81B0",  -- 251 op1    st   t
        x"31F0",  -- 252        sub  c60
        x"D100",  -- 253        jn   op3
        x"01F0",  -- 254 op2    ld   c60
        x"81B0",  -- 255        st   t
        x"01B0",  -- 256 op3    ld   t
        x"41EA",  -- 257        mul  cop
        x"81B1",  -- 258        st   q
        x"01EB",  -- 259        ld   cop+1
        x"31B1",  -- 260        sub  q
        x"8228",  -- 261        st   >sl
        x"01B0",  -- 262        ld   t
        x"41F1",  -- 263        mul  c25600
        x"31F1",  -- 264        sub  c25600
        x"8224",  -- 265        st   >ac
        x"01BF",  -- 266        ld   c7fff
        x"3184",  -- 267        sub  h
        x"31C4",  -- 268        sub  g
        x"5004",  -- 269        shr  2
        x"11C4",  -- 270        add  g
        x"81C4",  -- 271        st   g
        x"01BF",  -- 272        ld   c7fff
        x"3186",  -- 273        sub  h+2
        x"31C5",  -- 274        sub  g+1
        x"5006",  -- 275        shr  3
        x"11C5",  -- 276        add  g+1
        x"81C5",  -- 277        st   g+1
        x"01BF",  -- 278        ld   c7fff
        x"31C5",  -- 279        sub  g+1
        x"81C6",  -- 280        st   g+2
        x"01B5",  -- 281        ld   two
        x"81AF",  -- 282 geo    st   xv
        x"8310",  -- 283        st   >x
        x"0DC4",  -- 284        ld   g[x]
        x"41EC",  -- 285        mul  cgeo
        x"81B0",  -- 286        st   t
        x"01ED",  -- 287        ld   cgeo+1
        x"31B0",  -- 288        sub  t
        x"81B0",  -- 289        st   t
        x"0DC4",  -- 290        ld   g[x]
        x"41B0",  -- 291        mul  t
        x"81B0",  -- 292        st   t
        x"01BF",  -- 293        ld   c7fff
        x"31B0",  -- 294        sub  t
        x"31B0",  -- 295        sub  t
        x"81B0",  -- 296        st   t
        x"41B0",  -- 297        mul  t
        x"81B0",  -- 298        st   t
        x"11B0",  -- 299        add  t
        x"8DC8",  -- 300        st   w[x]
        x"8241",  -- 301        st   >g1
        x"01AF",  -- 302        ld   xv
        x"31B4",  -- 303        sub  one
        x"E11A",  -- 304        jp   geo
        x"020A",  -- 305        ld   <cls
        x"8310",  -- 306        st   >x
        x"01CA",  -- 307        ld   w+2
        x"4DCC",  -- 308        mul  cwx[x]
        x"8244",  -- 309        st   >dx
        x"01CA",  -- 310        ld   w+2
        x"4DD0",  -- 311        mul  cwy[x]
        x"8242",  -- 312        st   >dy
        x"01B6",  -- 313        ld   three
        x"81AF",  -- 314 lam    st   xv
        x"8310",  -- 315        st   >x
        x"0DD4",  -- 316        ld   lmk[x]
        x"4D9C",  -- 317        mul  s[x]
        x"1DD8",  -- 318        add  lmc[x]
        x"8230",  -- 319        st   >g2
        x"01AF",  -- 320        ld   xv
        x"31B4",  -- 321        sub  one
        x"E13A",  -- 322        jp   lam
        x"0198",  -- 323        ld   p
        x"819B",  -- 324        st   p+3
        x"8241",  -- 325        st   >g1
        x"01B3",  -- 326        ld   zero
        x"81DC",  -- 327        st   v
        x"81DD",  -- 328        st   v+1
        x"81DE",  -- 329        st   v+2
        x"01F4",  -- 330        ld   rc
        x"11BD",  -- 331        add  c4000
        x"81F4",  -- 332        st   rc
        x"0187",  -- 333        ld   h+3
        x"5006",  -- 334        shr  3
        x"11F4",  -- 335        add  rc
        x"81F5",  -- 336        st   qs
        x"01B6",  -- 337        ld   three
        x"81F6",  -- 338 pseg   st   sg
        x"01F5",  -- 339        ld   qs
        x"8222",  -- 340        st   >rs
        x"11BB",  -- 341        add  c4096
        x"81F5",  -- 342        st   qs
        x"01B5",  -- 343        ld   two
        x"81AF",  -- 344 psl    st   xv
        x"8310",  -- 345        st   >x
        x"0206",  -- 346        ld   <rom
        x"3DDC",  -- 347        sub  v[x]
        x"5008",  -- 348        shr  4
        x"8DE0",  -- 349        st   dl[x]
        x"01AF",  -- 350        ld   xv
        x"31B4",  -- 351        sub  one
        x"E158",  -- 352        jp   psl
        x"01F3",  -- 353        ld   c15
        x"81F7",  -- 354 pst    st   pc
        x"01B5",  -- 355        ld   two
        x"81AF",  -- 356 pch    st   xv
        x"8310",  -- 357        st   >x
        x"0DDC",  -- 358        ld   v[x]
        x"8221",  -- 359        st   >pl
        x"1DE0",  -- 360        add  dl[x]
        x"8DDC",  -- 361        st   v[x]
        x"01AF",  -- 362        ld   xv
        x"31B4",  -- 363        sub  one
        x"E164",  -- 364        jp   pch
        x"01F7",  -- 365        ld   pc
        x"31B4",  -- 366        sub  one
        x"E162",  -- 367        jp   pst
        x"01F6",  -- 368        ld   sg
        x"31B4",  -- 369        sub  one
        x"E152",  -- 370        jp   pseg
        x"020C",  -- 371        ld   <bk
        x"8310",  -- 372        st   >x
        x"01C8",  -- 373        ld   w
        x"41F2",  -- 374        mul  clr
        x"41AA",  -- 375        mul  y+2
        x"8228",  -- 376        st   >sl
        x"01AA",  -- 377        ld   y+2
        x"45E4",  -- 378        mul  bsl[b]
        x"8228",  -- 379        st   >sl
        x"01AD",  -- 380        ld   fc
        x"8224",  -- 381        st   >ac
        x"05E6",  -- 382        ld   bof[b]
        x"8224",  -- 383        st   >ac
        x"C180",  -- 384 halt   jmp  halt
        x"0000",  -- 385
        x"0000",  -- 386
        x"0000",  -- 387
        x"0000",  -- 388 h      0, 0, 0, 0
        x"0000",  -- 389        0, 0, 0, 0
        x"0000",  -- 390        0, 0, 0, 0
        x"0000",  -- 391        0, 0, 0, 0
        x"2000",  -- 392 h5     8192
        x"7FE0",  -- 393 h6     32736
        x"0000",  -- 394        0, 0
        x"0000",  -- 395        0, 0
        x"0200",  -- 396 st     512, 512, 512, 512
        x"0200",  -- 397        512, 512, 512, 512
        x"0200",  -- 398        512, 512, 512, 512
        x"0200",  -- 399        512, 512, 512, 512
        x"6300",  -- 400 sm1    25344, 16299, 11136, 11136
        x"3FAB",  -- 401        25344, 16299, 11136, 11136
        x"2B80",  -- 402        25344, 16299, 11136, 11136
        x"2B80",  -- 403        25344, 16299, 11136, 11136
        x"1300",  -- 404 sm0    4864, 4224, 4224, 4224
        x"1080",  -- 405        4864, 4224, 4224, 4224
        x"1080",  -- 406        4864, 4224, 4224, 4224
        x"1080",  -- 407        4864, 4224, 4224, 4224
        x"E222",  -- 408 p      -7646, 8738, -10536, 0
        x"2222",  -- 409        -7646, 8738, -10536, 0
        x"D6D8",  -- 410        -7646, 8738, -10536, 0
        x"0000",  -- 411        -7646, 8738, -10536, 0
        x"0000",  -- 412 s      0, 0, 0, 0
        x"0000",  -- 413        0, 0, 0, 0
        x"0000",  -- 414        0, 0, 0, 0
        x"0000",  -- 415        0, 0, 0, 0
        x"1000",  -- 416 tg     4096, 4096
        x"1000",  -- 417        4096, 4096
        x"1000",  -- 418 us     4096, 4096
        x"1000",  -- 419        4096, 4096
        x"59D8",  -- 420 r      23000, 8192, 9830, 0
        x"2000",  -- 421        23000, 8192, 9830, 0
        x"2666",  -- 422        23000, 8192, 9830, 0
        x"0000",  -- 423        23000, 8192, 9830, 0
        x"16CC",  -- 424 y      5836, 16384, 13653, 0
        x"4000",  -- 425        5836, 16384, 13653, 0
        x"3555",  -- 426        5836, 16384, 13653, 0
        x"0000",  -- 427        5836, 16384, 13653, 0
        x"0000",  -- 428 ph     0
        x"0000",  -- 429 fc     0
        x"2000",  -- 430 e5     8192
        x"0000",  -- 431 xv     0
        x"0000",  -- 432 t      0
        x"0000",  -- 433 q      0
        x"0000",  -- 434 dv     0
        x"0000",  -- 435 zero   0
        x"0001",  -- 436 one    1
        x"0002",  -- 437 two    2
        x"0003",  -- 438 three  3
        x"0080",  -- 439 c128   128
        x"0100",  -- 440 c256   256
        x"0200",  -- 441 c512   512
        x"0800",  -- 442 c2048  2048
        x"1000",  -- 443 c4096  4096
        x"6560",  -- 444 cmax   25952
        x"4000",  -- 445 c4000  16#4000#
        x"8000",  -- 446 c8000  16#8000#
        x"7FFF",  -- 447 c7fff  16#7FFF#
        x"4000",  -- 448 cmid   16384
        x"0140",  -- 449 cdead  320
        x"5F50",  -- 450 cswing 24400
        x"0000",  -- 451
        x"3FFF",  -- 452 g      16383, 16383, 16384, 0
        x"3FFF",  -- 453        16383, 16383, 16384, 0
        x"4000",  -- 454        16383, 16383, 16384, 0
        x"0000",  -- 455        16383, 16383, 16384, 0
        x"3520",  -- 456 w      13600, 13600, 13600, 0
        x"3520",  -- 457        13600, 13600, 13600, 0
        x"3520",  -- 458        13600, 13600, 13600, 0
        x"0000",  -- 459        13600, 13600, 13600, 0
        x"1E1E",  -- 460 cwx    7710, 11565, 15420, 15420
        x"2D2D",  -- 461        7710, 11565, 15420, 15420
        x"3C3C",  -- 462        7710, 11565, 15420, 15420
        x"3C3C",  -- 463        7710, 11565, 15420, 15420
        x"1E1E",  -- 464 cwy    7710, 11565, 14456, 17347
        x"2D2D",  -- 465        7710, 11565, 14456, 17347
        x"3878",  -- 466        7710, 11565, 14456, 17347
        x"43C3",  -- 467        7710, 11565, 14456, 17347
        x"0148",  -- 468 lmk    328, 688, 0, 1072
        x"02B0",  -- 469        328, 688, 0, 1072
        x"0000",  -- 470        328, 688, 0, 1072
        x"0430",  -- 471        328, 688, 0, 1072
        x"00F0",  -- 472 lmc    240, -540, 0, 1002
        x"FDE4",  -- 473        240, -540, 0, 1002
        x"0000",  -- 474        240, -540, 0, 1002
        x"03EA",  -- 475        240, -540, 0, 1002
        x"0000",  -- 476 v      0, 0, 0, 0
        x"0000",  -- 477        0, 0, 0, 0
        x"0000",  -- 478        0, 0, 0, 0
        x"0000",  -- 479        0, 0, 0, 0
        x"0000",  -- 480 dl     0, 0, 0, 0
        x"0000",  -- 481        0, 0, 0, 0
        x"0000",  -- 482        0, 0, 0, 0
        x"0000",  -- 483        0, 0, 0, 0
        x"1480",  -- 484 bsl    5248, 3680
        x"0E60",  -- 485        5248, 3680
        x"3333",  -- 486 bof    13107, 0
        x"0000",  -- 487        13107, 0
        x"73D0",  -- 488 cth    29648, 17367
        x"43D7",  -- 489        29648, 17367
        x"088B",  -- 490 cop    2187, 836
        x"0344",  -- 491        2187, 836
        x"40BC",  -- 492 cgeo   16572, 27448
        x"6B38",  -- 493        16572, 27448
        x"2666",  -- 494 th     9830
        x"1018",  -- 495 cmin   4120
        x"2666",  -- 496 c60    9830
        x"6400",  -- 497 c25600 25600
        x"7604",  -- 498 clr    30212
        x"000F",  -- 499 c15    15
        x"0000",  -- 500 rc     0
        x"0000",  -- 501 qs     0
        x"0000",  -- 502 sg     0
        x"0000",  -- 503 pc     0
        others => x"0000"
        -- >>>
    );
    ---------------------------------------------------------------------------

    signal s_rs_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_pmq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_acq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_stq  : std_logic_vector(31 downto 0) := (others => '0');
    signal s_rgq  : std_logic_vector(11 downto 0) := (others => '0');
    signal s_c0q  : std_logic_vector(11 downto 0) := (others => '0');
    signal s_cpq  : std_logic_vector(11 downto 0) := (others => '0');
    signal s_c0w  : std_logic := '0';

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_rs  : signal is true;
    attribute no_rw_check of r_acc : signal is true;
    attribute no_rw_check of r_st  : signal is true;
    attribute no_rw_check of r_rg  : signal is true;
    attribute no_rw_check of r_c0  : signal is true;
    attribute no_rw_check of r_cp  : signal is true;
    attribute no_rw_check of r_pm  : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";   -- lines a frame: 1080 / 720 / 576 / 480
    signal s_il   : std_logic := '0';                       -- interlaced: half the lines a field
    signal s_slow : std_logic := '0';                       -- 24 .. 30 fields a second (else 50 / 60)
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);
    signal s_xe   : unsigned(10 downto 0) := to_unsigned(1986, 11);  -- s_x where the drawn line ends
    signal s_cvx  : unsigned(4 downto 0)  := to_unsigned(8, 5);      -- a cell's width and height in 1080-line pixels
    signal s_cvy  : unsigned(4 downto 0)  := to_unsigned(8, 5);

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
    signal s1_y, s2_y, s3_y, s4_y : unsigned(7 downto 0) := (others => '0');
    signal s5_l   : unsigned(7 downto 0) := (others => '0');
    signal s1_hs, s1_vs, s1_fn, s2_hs, s2_vs, s2_fn : std_logic := '0';
    signal s_av   : std_logic_vector(7 downto 5) := (others => '0');
    signal s_nav  : unsigned(10 downto 0) := (others => '0');
    signal s_fld  : std_logic := '0';                                -- field start (no avid for 1024 clocks)
    signal s_x    : unsigned(10 downto 0) := (others => '1');        -- the pixel at t5; runs on after the line, stops at 2047
    signal s_ln   : unsigned(10 downto 0) := (others => '0');        -- the active line, 0 at the top
    signal s_wp   : unsigned(7 downto 0) := (others => '0');
    signal r_row  : unsigned(7 downto 0) := (others => '0');         -- cell row of this line, and the line's place in it (0 .. 7)
    signal r_fy   : unsigned(2 downto 0) := (others => '0');
    signal r_fst, r_lst, r_top, r_lt4 : std_logic := '0';            -- first / last line of the row; row 0; rows 0 .. 3
    signal p_on   : std_logic := '0';                                -- a drawn pixel is at t(C_T - 1)
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_T) := (others => '0');

    -- cells coming in. Every value of cell c is worked out in the clocks after its last pixel: "q" = s_x(2 downto 0)
    signal s_h8   : unsigned(10 downto 0) := (others => '0');
    signal s_ac1  : unsigned(13 downto 0) := (others => '0');
    signal s_ca   : unsigned(13 downto 0) := (others => '0');
    signal c_g, c_w : unsigned(7 downto 0) := (others => '0');
    signal c_rl, c_rl2, s_acw : std_logic := '0';
    signal s_stf  : std_logic_vector(23 downto 0) := (others => '0');
    signal s_std  : std_logic_vector(23 downto 0) := (others => '0');
    signal s_stw  : std_logic := '0';
    signal s_hld  : std_logic := '0';
    signal x_a    : signed(12 downto 0) := (others => '0');
    signal x_b    : unsigned(5 downto 0) := (others => '0');
    signal x_p    : signed(18 downto 0);                             -- the product: two halves, added where it is used
    signal x_pl, x_ph : signed(15 downto 0) := (others => '0');
    signal x_s0, x_s1, x_r : unsigned(11 downto 0) := (others => '0');
    signal s_h1, s_h2 : unsigned(11 downto 0) := (others => '0');
    signal s_pl   : signed(12 downto 0) := (others => '0');
    signal s_gs   : signed(19 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := (others => '0');
    signal s_hv   : unsigned(11 downto 0) := to_unsigned(1720, 12);  -- the built-in stone's cell (p_own)
    signal s_wob  : signed(7 downto 0) := (others => '0');           -- and a little roughness
    signal s_twd  : unsigned(11 downto 0) := (others => '0');
    signal s_twa  : unsigned(9 downto 0) := (others => '0');
    signal s_twe, s_cwe : std_logic := '0';

    -- Osc
    signal o_y0   : unsigned(9 downto 0) := (others => '0');         -- how far they have drifted, down and across
    signal o_dr   : unsigned(10 downto 0) := (others => '0');
    signal o_y    : unsigned(9 downto 0) := (others => '0');
    signal o_x, o_off, o_vx : unsigned(10 downto 0) := (others => '0');
    signal o_vy   : unsigned(8 downto 0) := (others => '0');
    signal o_c    : unsigned(2 downto 0);                            -- which globe: its size
    signal o_ss   : unsigned(16 downto 0);
    signal o_a    : unsigned(7 downto 0);
    signal o_dy2, o_sum : unsigned(14 downto 0) := (others => '0');
    signal o_in   : std_logic := '0';
    signal o_e    : unsigned(12 downto 0) := (others => '0');
    signal o_k    : signed(13 downto 0) := (others => '0');
    signal o_l    : unsigned(11 downto 0) := (others => '0');

    -- cells beyond a line
    signal s_thr  : unsigned(9 downto 0) := to_unsigned(128, 10);    -- the line, counted from the dark end or (s_inv) from the light end
    signal s_inv  : std_logic := '0';
    signal s_byd, s_smp : std_logic := '0';
    signal s_cnt  : unsigned(9 downto 0) := (others => '0');         -- stops at 512

    -- the processor
    signal c_run  : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(C_PMA - 1 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra : unsigned(C_PMA - 1 downto 0);
    signal c_xr   : std_logic_vector(1 downto 0) := "00";
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_q    : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal w_x, w_thr, w_low, w_g, w_b, w_sh, w_cam, w_lx, w_ly, w_oy, w_ox : std_logic;

    -- what it hands out
    signal s_low  : unsigned(11 downto 0) := to_unsigned(512, 12);   -- the dark bound
    signal s_g    : unsigned(11 downto 0) := to_unsigned(364, 12);   -- gain x 256
    signal s_bc   : unsigned(5 downto 0) := to_unsigned(32, 6);      -- the step of the smoothing, x 64
    signal s_si   : unsigned(3 downto 0) := (others => '0');         -- its delay across: cells and pixels
    signal s_sf   : unsigned(2 downto 0) := (others => '0');
    signal s_nc   : unsigned(5 downto 0) := (others => '0');         -- 63 - camera strength
    signal s_nm   : unsigned(5 downto 0) := (others => '0');         -- how much of the built-in stone: the same, or (Osc) a quarter to all
    signal s_lx, s_ly : signed(6 downto 0) := (others => '0');       -- the way to the lamp, 63 = 1
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11
    signal s_flip : std_logic;                                       -- S7: hollows in the light or in the dark parts

    -- the picture on the way out: "f" = d_u(2 downto 0)
    signal d_u    : unsigned(10 downto 0) := (others => '0');
    signal d_ra   : unsigned(9 downto 0) := (others => '0');
    signal d_cb, d_v1, d_v2 : std_logic := '0';                      -- a row above the first: from row 1 or from row 2; it is one
    signal d_q1, d_q2, d_q3, d_q4 : unsigned(11 downto 0) := (others => '0');
    signal d_e1, d_e2 : signed(12 downto 0) := (others => '0');
    signal d_a    : signed(13 downto 0) := (others => '0');
    signal d_b    : signed(6 downto 0) := (others => '0');
    signal d_p    : signed(20 downto 0);                             -- the product: two halves, added where it is used
    signal d_pl   : signed(16 downto 0) := (others => '0');
    signal d_ph   : signed(17 downto 0) := (others => '0');
    signal d_tn, d_t1, d_t2, d_t3, d_t4 : unsigned(11 downto 0) := (others => '0');
    signal d_gx, d_gy, d_gyh : signed(12 downto 0) := (others => '0');
    signal d_ax, d_ay, d_mx, d_mn : unsigned(11 downto 0) := (others => '0');
    signal d_g    : unsigned(12 downto 0) := (others => '0');
    signal d_s    : signed(19 downto 0) := (others => '0');
    signal d_ng   : unsigned(12 downto 0) := (others => '0');
    signal d_ns   : signed(19 downto 0) := (others => '0');
    signal d_ex, d_ey : unsigned(2 downto 0) := (others => '0');
    signal d_m    : unsigned(5 downto 0) := (others => '0');
    signal d_ng2  : unsigned(12 downto 0) := (others => '0');
    signal d_g0   : unsigned(11 downto 0) := (others => '0');
    signal d_n1, d_n0 : signed(7 downto 0) := (others => '0');
    signal d_t    : unsigned(14 downto 0) := (others => '0');
    signal d_ts   : signed(12 downto 0) := (others => '0');
    signal d_gi   : unsigned(14 downto 0) := (others => '0');
    signal d_gs   : signed(12 downto 0) := (others => '0');
    signal d_nl   : signed(10 downto 0) := (others => '0');
    signal d_nd   : signed(8 downto 0) := (others => '0');

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- the stone's light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- its colour, Cb and Cr
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_ou0, s_ou1, s_ou2, s_ouf : signed(9 downto 0) := (others => '0');
    signal s_ov0, s_ov1, s_ov2, s_ovf : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;

    ---------------------------------------------------------------------------
    -- The stone
    ---------------------------------------------------------------------------
    -- what the processor sends for it
    signal w_th, w_dx, w_dy, w_g1, w_g2, w_sl, w_ac, w_rs, w_pl : std_logic;
    signal s_th   : signed(11 downto 0) := to_signed(615, 12);       -- the hollows' edge, 1024 = 1 (below 0: all hollow)
    signal s_noe  : std_logic := '0';                                -- no edge anywhere
    signal s_dx   : unsigned(12 downto 0) := to_unsigned(1600, 13);  -- a pixel in cells of the crystals' grid, 65536 = 1
    signal s_dy   : unsigned(13 downto 0) := to_unsigned(1600, 14);  -- and a line
    signal s_la   : unsigned(7 downto 0) := (others => '0');         -- which way the lamp is, 256 = a turn
    signal s_mj   : unsigned(4 downto 0) := to_unsigned(13, 5);      -- the crystals' size, for their joints
    signal s_cx   : unsigned(8 downto 0) := to_unsigned(240, 9);     -- the lamp behind: its middle, in 4 pixels
    signal s_cy   : signed(8 downto 0) := to_signed(-135, 9);        -- the same down, negative
    signal s_uw   : unsigned(10 downto 0) := to_unsigned(1002, 11);  -- the window's reflection: where it starts

    -- its memories
    signal r_tt   : t_b1k := (others => (others => '0'));            -- light of every brightness
    signal r_py   : t_r16 := (others => (others => '0'));            -- colour: Y (6 spare bits)
    signal r_pc   : t_r16 := (others => (others => '0'));            -- colour: Cb, Cr
    signal tt_q   : std_logic_vector(7 downto 0) := (others => '0');
    signal py_q, pc_q : std_logic_vector(15 downto 0) := (others => '0');
    attribute no_rw_check of r_tt  : signal is true;
    attribute no_rw_check of r_py  : signal is true;
    attribute no_rw_check of r_pc  : signal is true;

    -- p_tab
    signal tm_run, tm_on, tm_two : std_logic := '0';
    signal tm_e   : std_logic_vector(1 to 5) := (others => '0');
    signal tm_sl, tm_db : unsigned(13 downto 0) := (others => '0');  -- light and bands a step
    signal tm_v, tm_b : unsigned(19 downto 0) := (others => '0');    -- light 8.12, bands 4.16
    signal tm_s   : signed(9 downto 0) := (others => '0');
    signal tm_y   : signed(9 downto 0) := (others => '0');
    signal tm_w   : std_logic_vector(7 downto 0) := (others => '0');
    signal tm_n   : unsigned(9 downto 0) := (others => '0');
    signal tm_we  : std_logic;
    signal bd_a   : unsigned(8 downto 0);
    signal bd_q, bd_r : std_logic_vector(7 downto 0) := (others => '0');

    -- p_pal
    signal pl_rs  : unsigned(6 downto 0) := (others => '0');         -- ramp, stop, set
    signal pl_n   : unsigned(3 downto 0) := (others => '0');
    signal pl_u   : std_logic_vector(7 downto 0) := (others => '0');
    signal pl_q   : std_logic_vector(7 downto 0) := (others => '0');
    signal pl_wy, pl_wc : std_logic;

    -- p_own
    signal h_x    : unsigned(10 downto 0) := (others => '0');
    signal h_y    : unsigned(10 downto 0) := (others => '0');
    signal h_fx, h_f : unsigned(3 downto 0) := (others => '0');
    signal h_q, h_r1, h_r2 : std_logic_vector(7 downto 0) := (others => '0');
    signal h_d    : signed(12 downto 0) := (others => '0');
    signal h_b, h_l0, h_l1 : unsigned(11 downto 0) := (others => '0');
    signal h_p    : signed(16 downto 0) := (others => '0');
    signal h_wa   : unsigned(8 downto 0) := (others => '0');
    signal h_wl   : std_logic_vector(1 downto 0) := (others => '0');
    signal h_ws   : unsigned(4 downto 0) := (others => '0');

    -- p_lin
    signal l_go1, l_go2, l_new, l_y0 : std_logic := '0';
    signal l_y    : unsigned(21 downto 0) := (others => '0');        -- the line in the crystals' grid, 6.16
    signal l_y8   : unsigned(13 downto 0) := (others => '0');        -- and in eighths of a pixel
    signal l_r1   : unsigned(5 downto 0) := (others => '0');
    signal l_w    : unsigned(10 downto 0) := (others => '0');
    signal l_qy   : signed(9 downto 0) := (others => '0');
    signal l_ay   : unsigned(8 downto 0) := (others => '0');
    signal s_di   : unsigned(1 downto 0) := (others => '0');         -- 2 x 2 pixels take turns

    -- p_step
    signal a_h, b_h, x_h : std_logic := '1';
    signal a_x    : unsigned(19 downto 0) := (others => '0');        -- the column whose points are fetched
    signal b_x    : unsigned(16 downto 0) := (others => '0');        -- where the comparison is (t51), in its cell
    signal x_f    : unsigned(17 downto 0) := (others => '0');        -- the pixel (t67)
    signal a_new, b_new : std_logic := '0';                          -- one column further
    signal a_n, b_n : std_logic_vector(1 to 4) := (others => '0');
    signal n_c    : unsigned(6 downto 0) := (others => '0');         -- the comparison's left column

    -- p_row
    signal q_p1, q2 : std_logic_vector(15 downto 0) := (others => '0');
    signal q3     : unsigned(7 downto 0) := (others => '0');
    signal q4     : unsigned(6 downto 0) := (others => '0');
    signal q5_h   : unsigned(7 downto 0) := (others => '0');
    signal q5_q   : unsigned(1 downto 0) := (others => '0');
    signal q5_m   : unsigned(6 downto 0) := (others => '0');
    signal q6, q8 : unsigned(9 downto 0) := (others => '0');
    signal q7     : unsigned(10 downto 0) := (others => '0');
    signal kx_l1, kx_l2, kx_r1, kx_r2 : unsigned(4 downto 0) := (others => '0');              -- two rows by turns: where the left and
    signal kc_l1, kc_l2, kc_r1, kc_r2 : unsigned(12 downto 0) := (others => '0');             -- right point are; big, left, top, distance down

    -- p_near
    type t_d8  is array (0 to 1) of unsigned(7 downto 0);
    type t_d7  is array (0 to 1) of unsigned(6 downto 0);
    type t_d2  is array (0 to 1) of unsigned(1 downto 0);
    type t_d10 is array (0 to 1) of unsigned(9 downto 0);
    type t_d11 is array (0 to 1) of unsigned(10 downto 0);
    signal n1     : t_d8  := (others => (others => '0'));
    signal n2     : t_d7  := (others => (others => '0'));
    signal n3_h   : t_d8  := (others => (others => '0'));
    signal n3_q   : t_d2  := (others => (others => '0'));
    signal n3_m   : t_d7  := (others => (others => '0'));
    signal n4     : t_d10 := (others => (others => '0'));
    signal n5, n6 : t_d11 := (others => (others => '0'));
    signal n5_l, n5_r, n6_l, n6_r : unsigned(2 downto 0) := (others => '0');                  -- big, left, top
    signal n6_s   : signed(11 downto 0) := (others => '0');
    signal n7_m, n8_m : unsigned(10 downto 0) := (others => '0');
    signal n7_g, n8_g, n9_g : unsigned(7 downto 0) := (others => '0');
    signal n7_i, n8_i, n9_i, n7_b, n8_b, n9_b, n7_t, n8_t : std_logic := '0';
    signal n9_s   : signed(11 downto 0) := (others => '0');
    signal n9_d   : std_logic := '0';
    signal m0_j, m0_i, m0_b, m1_j, m1_b, m2_j, m2_b : std_logic := '0';
    signal m0_gj, m0_gw, m1_g, m2_g : unsigned(7 downto 0) := (others => '0');
    signal m1_c, m2_c : unsigned(6 downto 0) := (others => '0');

    -- p_cell
    signal z65_lt, z65_eq : std_logic := '0';
    signal z66_c, z67_c, z68_c : unsigned(6 downto 0) := (others => '0');
    signal z66_j, z67_j, z68_j, z66_s : std_logic := '0';
    signal z66_a, z66_b, z67_g : unsigned(7 downto 0) := (others => '0');
    signal z67_r, z68_r : unsigned(5 downto 0) := (others => '0');
    signal z67_p, z68_p : std_logic_vector(15 downto 0) := (others => '0');
    signal z68_d  : unsigned(1 downto 0) := (others => '0');
    signal z68_f  : unsigned(5 downto 0) := (others => '0');
    signal z68_g0 : signed(11 downto 0) := (others => '0');
    signal z68_g1 : signed(10 downto 0) := (others => '0');
    signal z69_g  : unsigned(12 downto 0) := (others => '0');
    signal z69_x, z69_y : unsigned(7 downto 0) := (others => '0');
    signal z69_k, z70_k, z71_k, z72_k : unsigned(3 downto 0) := (others => '0');              -- which of sixteen kinds
    signal z69_o, z70_o, z71_o, z72_o, z73_o, z74_o : unsigned(2 downto 0) := (others => '0');-- a shade of its own
    signal z69_b, z70_b, z71_b, z72_b : std_logic := '0';
    signal z70_x, z70_y, z71_m, z71_n : unsigned(6 downto 0) := (others => '0');              -- how far across and down; the larger, the smaller
    signal z70_s  : unsigned(1 downto 0) := (others => '0');
    signal z71_s, z72_s : unsigned(2 downto 0) := (others => '0');
    signal z70_e  : unsigned(3 downto 0) := (others => '0');
    signal z71_jo, z72_jo : signed(7 downto 0) := (others => '0');
    signal z71_jr, z72_jr : unsigned(6 downto 0) := (others => '0');
    signal z72_t  : unsigned(2 downto 0) := (others => '0');
    signal z72_l  : unsigned(7 downto 0) := (others => '0');
    signal z73_l, z73_k : signed(8 downto 0) := (others => '0');
    signal z73_r  : unsigned(7 downto 0) := (others => '0');
    signal z73_q, z74_q : std_logic_vector(7 downto 0) := (others => '0');
    signal z74_x  : signed(9 downto 0) := (others => '0');
    signal z75_u  : unsigned(7 downto 0) := (others => '0');
    signal z75_l  : unsigned(1 downto 0) := (others => '0');
    signal z75_h, z76_h, z77_h, z78_h : std_logic := '0';
    signal z76_q, z77_q : std_logic_vector(15 downto 0) := (others => '0');
    signal z78_f  : unsigned(7 downto 0) := (others => '0');
    signal z79_f  : signed(8 downto 0) := (others => '0');

    -- p_edge
    signal e74_a  : signed(12 downto 0) := (others => '0');
    signal e74_g  : unsigned(9 downto 0) := (others => '0');
    signal e74_k, e75_k, e76_k, e77_k : unsigned(2 downto 0) := (others => '0');
    signal e74_n, e75_n, e76_n, e77_n, e78_n : unsigned(3 downto 0) := (others => '0');
    signal e74_r  : std_logic := '0';
    signal e75_p  : signed(17 downto 0) := (others => '0');
    signal e75_q  : signed(15 downto 0) := (others => '0');
    signal e75_t  : signed(8 downto 0) := (others => '0');
    signal e75_x, e74_x : signed(9 downto 0) := (others => '0');
    signal e76_d  : signed(13 downto 0) := (others => '0');
    signal e77_d  : unsigned(5 downto 0) := (others => '0');
    signal e77_i  : unsigned(7 downto 0) := (others => '0');
    signal e77_in, e78_in : std_logic := '0';
    signal e78_q  : std_logic_vector(7 downto 0) := (others => '0');
    signal e78_d  : unsigned(5 downto 0) := (others => '0');
    signal e79_q, e80_q : std_logic_vector(7 downto 0) := (others => '0');
    signal e_h, e_r, e_l : std_logic_vector(75 to 83) := (others => '0');                     -- in the hollow; rind; on the lip
    signal e76_v, e77_v, e78_v, e79_v, e80_v : signed(9 downto 0) := (others => '0');

    -- p_rock
    signal u_x    : unsigned(11 downto 0) := (others => '0');        -- the pixel, in half pixels of 1080 lines
    signal u_w    : signed(11 downto 0) := (others => '0');
    signal u_b1, u_b2 : std_logic := '0';
    signal u_qx   : signed(9 downto 0) := (others => '0');
    signal u_ax, u_mx, u_mn : unsigned(8 downto 0) := (others => '0');
    signal u_v    : unsigned(9 downto 0) := (others => '0');
    signal u_p    : unsigned(9 downto 0) := (others => '0');
    signal u_l    : unsigned(8 downto 0) := (others => '0');         -- the lamp behind, here
    signal g73_a  : unsigned(8 downto 0) := (others => '0');
    signal g74_q, g75_q : std_logic_vector(7 downto 0) := (others => '0');
    signal g76_a, g76_b : signed(8 downto 0) := (others => '0');
    signal g77_s, g77_d : signed(9 downto 0) := (others => '0');
    signal g78_s, g78_d, g78_e : signed(10 downto 0) := (others => '0');
    signal g79_s  : signed(11 downto 0) := (others => '0');

    -- p_mix
    signal y80_f  : signed(8 downto 0) := (others => '0');
    signal y81_g  : signed(10 downto 0) := (others => '0');
    signal y81_e  : signed(9 downto 0) := (others => '0');
    signal y82_s  : signed(11 downto 0) := (others => '0');
    signal y83_f  : unsigned(7 downto 0) := (others => '0');
    signal y84_a, y85_a, y86_a : unsigned(7 downto 0) := (others => '0');

begin

    ---------------------------------------------------------------------------
    -- Timing class (free running)
    ---------------------------------------------------------------------------
    p_tid : process(clk)
    begin
        if rising_edge(clk) then
            s_tid <= registers_in(8)(3 downto 0);
            case to_integer(unsigned(s_tid)) is
                when 0 | 4 =>                                                  -- 480
                    s_vc <= "11"; s_wm1 <= to_unsigned(719, 11);  s_xe <= to_unsigned(786, 11);  s_cvx <= to_unsigned(16, 5); s_cvy <= to_unsigned(18, 5);
                when 8 | 12 =>                                                 -- 576
                    s_vc <= "10"; s_wm1 <= to_unsigned(719, 11);  s_xe <= to_unsigned(786, 11);  s_cvx <= to_unsigned(16, 5); s_cvy <= to_unsigned(15, 5);
                when 5 | 6 | 14 =>                                             -- 720p
                    s_vc <= "01"; s_wm1 <= to_unsigned(1279, 11); s_xe <= to_unsigned(1346, 11); s_cvx <= to_unsigned(12, 5); s_cvy <= to_unsigned(12, 5);
                when others =>                                                 -- 1080
                    s_vc <= "00"; s_wm1 <= to_unsigned(1919, 11); s_xe <= to_unsigned(1986, 11); s_cvx <= to_unsigned(8, 5);  s_cvy <= to_unsigned(8, 5);
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 | 1 | 2 | 10 => s_il <= '1';
                when others             => s_il <= '0';
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 2 | 4 | 6 | 10 | 14 | 1 | 5 | 8 | 12 => s_slow <= '0';
                when others                                   => s_slow <= '1';   -- 24 .. 30 fields a second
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
    -- Input latch, field start, counters
    ---------------------------------------------------------------------------
    p_in : process(clk)
    begin
        if rising_edge(clk) then
            s1_y  <= unsigned(data_in.y(9 downto 2));
            s1_hs <= data_in.hsync_n;
            s1_vs <= data_in.vsync_n;
            s1_fn <= data_in.field_n;
            s2_hs <= s1_hs; s2_vs <= s1_vs; s2_fn <= s1_fn;
            s2_y  <= s1_y;
            s3_y  <= s2_y;
            s4_y  <= s3_y;
            s5_l  <= s4_y;
            s_av  <= s_av(6 downto 5) & g_avid;

            s_fld <= '0';
            if g_avid = '1' then
                s_nav <= (others => '0');
            elsif s_nav(10) = '0' then
                s_nav <= s_nav + 1;
                if s_nav = 1023 then
                    s_fld <= '1';
                end if;
            end if;

            if g_avid = '1' and s_av(5) = '0' then
                s_x <= (others => '0');
            elsif s_x /= 2047 then
                s_x <= s_x + 1;
            end if;
            if s_fld = '1' then
                s_ln <= (others => '0');
            elsif s_av(7) = '1' and s_av(6) = '0' then
                s_ln <= s_ln + 1;
            end if;

            -- the line's place in its row of cells, held until the next line starts
            if g_go = '1' then
                r_fst <= '0';
                r_lst <= '0';
                r_top <= '0';
                r_lt4 <= '0';
                if s_il = '1' then
                    r_row <= s_ln(9 downto 2);
                    r_fy  <= s_ln(1 downto 0) & '1';
                    if s_ln(1 downto 0) = 0 then r_fst <= '1'; end if;
                    if s_ln(1 downto 0) = 3 then r_lst <= '1'; end if;
                    if s_ln(9 downto 2) = 0 then r_top <= '1'; end if;
                    if s_ln(9 downto 4) = 0 then r_lt4 <= '1'; end if;
                else
                    r_row <= s_ln(10 downto 3);
                    r_fy  <= s_ln(2 downto 0);
                    if s_ln(2 downto 0) = 0 then r_fst <= '1'; end if;
                    if s_ln(2 downto 0) = 7 then r_lst <= '1'; end if;
                    if s_ln(10 downto 3) = 0 then r_top <= '1'; end if;
                    if s_ln(10 downto 5) = 0 then r_lt4 <= '1'; end if;
                end if;
            end if;

            -- the drawn line: as long as the one that came in, 68 clocks later
            if s_x = 66 then
                p_on <= '1';
            elsif s_x = s_xe then
                p_on <= '0';
            end if;
            p_av <= p_av(C_LAT - 2 downto C_T) & p_on;

            s_wp <= s_wp + 1;
        end if;
    end process;

    -- syncs: written at t2, read so that s_rs_q is t(C_LAT - 1)
    p_rrs : process(clk)
    begin
        if rising_edge(clk) then
            r_rs(to_integer(s_wp)) <= "0000000000000" & s2_fn & s2_vs & s2_hs;
            s_rs_q <= r_rs(to_integer(s_wp - (C_LAT - 4)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Osc: lit globes in three sizes, 512 pixels apart (one place in eight is empty), every other row half way
    -- between and drifting the other way, each in a soft hollow.
    -- Worked out once a cell; the square is made in p_src's multiplier (q = 0), dy's in blanking.
    -- o_l = the value of cell s_x(10 downto 3) from q = 6 on.
    ---------------------------------------------------------------------------
    o_a <= o_vx(7 downto 0) when o_vx(8) = '1' else not o_vx(7 downto 0);         -- how far from the globe's middle
    -- the size: r^2 x 1, x 2 or x 4 (208, 147 or 104 pixels to the edge); r^2 = 16384 is open ground
    o_c <= o_y(9) & o_vx(10 downto 9);
    with to_integer(o_c) select o_ss <=
        "00" & o_sum                    when 0 | 5 | 7,
        '0' & o_sum & '0'               when 2 | 4,
        o_sum & "00"                    when 1 | 6,
        '1' & x"0000"                   when others;

    p_osc : process(clk)
        variable v_q  : unsigned(2 downto 0);
        variable v_du : unsigned(9 downto 0);
        variable v_s  : unsigned(11 downto 0);
        variable v_l  : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            v_q := s_x(2 downto 0);
            if s_fld = '1' then
                o_y <= o_y0;
            elsif s_av(7) = '1' and s_av(6) = '0' and r_lst = '1' then
                o_y <= o_y + s_cvy;
            end if;
            -- across; between the lines the same registers hold the way down
            if g_go = '1' then
                if s_vc(1) = '1' then o_x <= to_unsigned(240, 11); else o_x <= (others => '0'); end if;   -- (SD shows the middle)
                if o_y(9) = '1' then
                    o_off <= (unsigned'("000") - o_dr(10 downto 8)) & not o_dr(7 downto 0);
                else
                    o_off <= o_dr;
                end if;
            elsif g_avid = '0' then
                o_x   <= '0' & o_y;
                o_off <= (others => '0');
            elsif s_av(5) = '1' and v_q = 5 then
                o_x <= o_x + s_cvx;
            end if;
            o_vx <= o_x + o_off;

            if v_q = 2 then
                if s_av(5) = '1' then
                    o_sum <= o_dy2 + unsigned(x_p(14 downto 0));
                else
                    o_dy2 <= unsigned(x_p(14 downto 0));
                    o_vy  <= o_vx(8 downto 0);
                end if;
            end if;
            o_in <= '0';
            if o_ss(16 downto 6) < 169 then
                o_in <= '1';
            end if;
            v_du := resize(o_vx(8 downto 0), 10) + resize(o_vy, 10);
            o_e  <= shift_left(resize(v_du, 13), 2) + resize(v_du, 13);
            v_s  := o_ss(14 downto 3);
            if o_ss(16 downto 14) /= 0 then
                v_s := x"800";
            end if;
            -- inside: 3300 - r^2 / 32 - 5 (dx + dy); outside: r^2 / 32 - 900, flat from 256 pixels on
            if o_in = '1' then
                o_k <= signed(resize(v_s, 14)) + f_s(o_e);
                v_l := to_signed(5860, 14) - o_k;
            else
                o_k <= signed(resize(v_s, 14));
                v_l := o_k - 900;
            end if;
            if v_q = 5 and s_av(5) = '1' then
                o_l <= unsigned(v_l(11 downto 0));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Cells. A cell's last pixel is at t5 in the clock before q = 0. On the last line of its row:
    --   q = 1 (cell + 1)   V1 += b (mean - V1)        4  V2 += b (V1 - V2)        7  H1 += b (V2 - H1)
    --   q = 2 (cell + 2)   H2 += b (H1 - H2)          5  (H2 - low) x gain, two halves
    --   q = 3 (cell + 3)   own scene + camera strength (.. - own scene)            6  + roughness, clamp    7  into the ring
    -- Results are in x_r three clocks after the step. The first row / column starts at its own value. The two steps
    -- across are late by s_si cells and s_sf pixels: the ring's column is that much smaller, and the way out reads
    -- s_sf pixels further on; the line's last value goes on in until the last columns have come out.
    -- The ring's address is column + 3 (so 0 .. 2 can stand for "left of the picture").
    -- The built-in stone (s_hv) is taken at q = 3, the roughness (s_wob) at q = 6, both for cell s_x(10 downto 3) - 3.
    ---------------------------------------------------------------------------
    p_racc : process(clk)
    begin
        if rising_edge(clk) then
            if s_acw = '1' then
                r_acc(to_integer(c_g)) <= "00" & std_logic_vector(s_ca);
            end if;
            s_acq <= r_acc(to_integer(c_g));
        end if;
    end process;

    p_rst : process(clk)
    begin
        if rising_edge(clk) then
            if s_stw = '1' then
                r_st(to_integer(c_w)) <= x"00" & s_std;
            end if;
            s_stq <= r_st(to_integer(c_g));
        end if;
    end process;

    p_rrg : process(clk)
    begin
        if rising_edge(clk) then
            if s_twe = '1' then
                r_rg(to_integer(s_twa)) <= std_logic_vector(s_twd);
            end if;
            s_rgq <= r_rg(to_integer(d_ra));
        end if;
    end process;

    p_rcp : process(clk)
    begin
        if rising_edge(clk) then
            if s_cwe = '1' then
                r_cp(to_integer(unsigned'((not d_u(0)) & d_ra(7 downto 0)))) <= std_logic_vector(d_q1);
            end if;
            s_cpq <= r_cp(to_integer(unsigned'(d_cb & d_ra(7 downto 0))));
        end if;
    end process;

    p_rc0 : process(clk)
    begin
        if rising_edge(clk) then
            if s_c0w = '1' then
                r_c0(to_integer(d_ra(7 downto 0))) <= std_logic_vector(d_q1);
            end if;
            s_c0q <= r_c0(to_integer(d_ra(7 downto 0)));
        end if;
    end process;

    x_p <= shift_left(resize(x_ph, 19), 3) + x_pl;

    p_src : process(clk)
        variable v_q  : unsigned(2 downto 0);
        variable v_c, v_t, v_s : unsigned(11 downto 0);
        variable v_ld : std_logic;
        variable v_r  : signed(13 downto 0);
        variable v_w  : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            v_q := s_x(2 downto 0);

            -- the cell's sum: eight pixels, then the lines above
            if v_q = 0 then
                s_h8 <= resize(s5_l, 11);
            else
                s_h8 <= s_h8 + s5_l;
            end if;
            if r_fst = '1' then
                s_ac1 <= (others => '0');
            else
                s_ac1 <= unsigned(s_acq(13 downto 0));
            end if;
            s_acw <= '0';
            if v_q = 0 then
                c_rl  <= s_av(6);
                c_rl2 <= c_rl;
                if s_av(6) = '1' then
                    s_ca  <= s_ac1 + s_h8;
                    s_acw <= '1';
                end if;
            end if;
            if v_q = 3 then
                c_w <= c_g;
                if s_av(5) = '1' then
                    c_g <= s_x(10 downto 3);
                end if;
            end if;
            s_stf <= s_stq(23 downto 0);
            if g_go = '1' then
                s_hld <= '1';
            elsif s_x = 18 then
                s_hld <= '0';
            end if;

            -- one subtract, one multiply, one add
            if s_sw(4) = '1' then
                v_c := o_l;
            elsif s_il = '1' then
                v_c := s_ca(12 downto 1);
            else
                v_c := s_ca(13 downto 2);
            end if;
            v_ld := '0';
            v_t  := x_r;
            case to_integer(v_q) is
                when 0      => v_t := resize(o_a, 12); v_s := (others => '0');
                when 1      => v_t := v_c;  v_s := unsigned(s_stf(11 downto 0)); v_ld := r_top;
                when 2      => v_s := s_h2; v_ld := s_hld;
                when 3      => v_t := s_hv; v_s := s_w;
                when 4      => v_s := unsigned(s_stf(23 downto 12)); v_ld := r_top;
                when 5      => v_s := s_low;
                when others => v_s := s_h1; v_ld := s_hld;
            end case;
            if v_ld = '1' then
                v_s := v_t;
            end if;
            if v_q /= 6 then
                x_a <= f_s(v_t) - f_s(v_s);
            end if;
            case to_integer(v_q) is
                when 0      => x_b <= o_a(7 downto 2);
                when 3      => x_b <= s_nm;
                when 5      => x_b <= s_g(5 downto 0);
                when 6      => x_b <= s_g(11 downto 6);
                when others => x_b <= s_bc;
            end case;
            x_s0 <= v_s;
            x_s1 <= x_s0;
            x_pl <= f_mul(x_a, x_b(2 downto 0));
            x_ph <= f_mul(x_a, x_b(5 downto 3));
            v_r  := signed(unsigned'('0' & x_s1 & '1')) + x_p(18 downto 5);
            x_r  <= unsigned(v_r(12 downto 1));

            -- where the results go
            s_stw <= '0';
            case to_integer(v_q) is
                when 2 => s_h1 <= x_r;
                when 4 => s_std(11 downto 0) <= std_logic_vector(x_r);
                when 5 => s_h2 <= x_r;
                when 7 => s_std(23 downto 12) <= std_logic_vector(x_r);
                          s_stw <= c_rl and r_lst;
                when others => null;
            end case;

            -- level, light or dark
            if v_q = 7 then
                s_pl <= x_p(18 downto 6);
            end if;
            if v_q = 0 then
                s_gs <= resize(s_pl, 20) + resize(x_p, 20);
            end if;
            if s_gs(19) = '1' then
                v_w := (others => '0');
            elsif s_gs(18 downto 14) /= "00000" then
                v_w := (others => '1');
            else
                v_w := unsigned(s_gs(13 downto 2));
            end if;
            if v_q = 1 then
                s_w <= v_w xor (11 downto 0 => s_flip);
            end if;

            -- into the ring
            s_twe <= '0';
            if v_q = 6 then
                v_r := signed(resize(x_r, 14)) + resize(s_wob, 14);
                if v_r(13) = '1' then
                    s_twd <= (others => '0');
                elsif v_r(12) = '1' then
                    s_twd <= (others => '1');
                else
                    s_twd <= unsigned(v_r(11 downto 0));
                end if;
                s_twa <= r_row(1 downto 0) & (s_x(10 downto 3) - s_si);
                s_twe <= r_lst;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Levels: how many cells of the smoothed picture lie beyond a line. The processor reads the count after the field and sets the next line.
    ---------------------------------------------------------------------------
    p_srv : process(clk)
    begin
        if rising_edge(clk) then
            s_smp <= '0';
            if s_x(2 downto 0) = 5 then
                s_smp <= c_rl2 and r_lst;
            end if;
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
                when 6      => c_in <= (pl_q(7) and not c_xr(1)) & pl_q & "0000000";                -- a colour stop's Y, Cb or Cr
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= "000000" & std_logic_vector(s_cnt);
                when 9      => c_in <= "000000" & (not s_vc(1) and not s_vc(0)) & (not s_vc(1) and s_vc(0)) & s_vc(1) & "0000000";
                when 10     => c_in <= x"000" & "00" & s_vc;
                when 11     => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 12     => c_in <= x"000" & "000" & s_sw(1);
                when others => c_in <= (others => '-');
            end case;

            c_we <= '0';
            c_ow <= '0';
            c_ex <= '0';
            if s_fld = '1' then
                c_run <= '1';
                c_ph  <= "00";
                c_pc  <= (others => '0');
                c_cnt <= (others => '0');
                c_mu  <= '0';
            elsif c_run = '1' then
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
            elsif c_ex = '1' or (c_mu = '1' and c_q(0) = '1' and c_cnt(5 downto 1) /= 0) then
                if c_ir(12) = '0' and c_mu = '0' then
                    c_a <= resize(signed(c_m), 17);
                else
                    c_a <= v_s(17 downto 1);
                end if;
            end if;
            if c_ph = 3 then
                c_q <= unsigned(c_a(15 downto 0));
            elsif c_cnt(0) = '1' then
                c_q <= c_a(0) & c_q(15 downto 1);
            end if;
        end if;
    end process;

    -- what it hands out (.out)
    w_x   <= c_ow and c_ir(8) and c_ir(4);
    w_thr <= c_ow and c_ir(8) and c_ir(3);
    w_low <= c_ow and c_ir(8) and c_ir(2);
    w_g   <= c_ow and c_ir(8) and c_ir(1);
    w_b   <= c_ow and c_ir(8) and c_ir(0);
    w_sh  <= c_ow and c_ir(7) and c_ir(4);
    w_cam <= c_ow and c_ir(7) and c_ir(3);
    w_lx  <= c_ow and c_ir(7) and c_ir(2);
    w_ly  <= c_ow and c_ir(7) and c_ir(1);
    w_oy  <= c_ow and c_ir(7) and c_ir(0);
    w_ox  <= c_ow and c_ir(6) and c_ir(4);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x   = '1' then c_xr  <= std_logic_vector(c_a(1 downto 0)); end if;
            if w_low = '1' then s_low <= unsigned(c_a(14 downto 3)); end if;
            if w_g   = '1' then s_g   <= unsigned(c_a(15 downto 4)); end if;
            if w_b   = '1' then s_bc  <= unsigned(c_a(14 downto 9)); end if;
            if w_sh  = '1' then s_si  <= unsigned(c_a(14 downto 11)); s_sf <= unsigned(c_a(10 downto 8)); end if;
            if w_cam = '1' then s_nc  <= not unsigned(c_a(14 downto 9)); end if;
            if w_lx  = '1' then s_lx  <= c_a(15 downto 9); end if;
            if w_ly  = '1' then s_ly  <= c_a(15 downto 9); end if;
            if w_oy  = '1' then o_y0  <= unsigned(c_a(9 downto 0)); end if;
            if w_ox  = '1' then o_dr  <= unsigned(c_a(10 downto 0)); end if;
            if s_fld = '1' then
                s_sw <= registers_in(6)(4 downto 0);
            end if;
            s_nm <= s_nc;
            if s_sw(4) = '1' then
                s_nm <= resize(s_nc(5 downto 1), 6) + s_nc(5 downto 3) + 25;
            end if;
        end if;
    end process;

    s_flip <= s_sw(0);

    ---------------------------------------------------------------------------
    -- The way out. d_u(10 downto 3) = the column being fetched + 3 (its place in the ring); f = d_u(2 downto 0).
    -- With c the column, i = clocks from its first address (f = i + 3):
    --   i 0 .. 3   the four rows above this line, A B C D (row - 4 .. row - 1; the top row stands for what is above it)
    --   4, 6       brightness B + (C - B) y          6, 8    slope down, (C - A) at B to (D - B) at C
    --   7 .. 11    slope of column c - 1, its size g = larger + half the smaller, how it leans to the lamp
    --   12 .. 18   both doubled until g is 4096 or more; one over it; that doubled back as often
    --   28         the pixels between columns c - 2 and c - 1 start; eight steps
    -- Multiplier: loaded at f = 7 (brightness), 1 (slope), 3 and 4 (slope to the lamp), 6 (light x one over g).
    ---------------------------------------------------------------------------
    d_p <= shift_left(resize(d_ph, 21), 3) + d_pl;

    p_dis : process(clk)
        variable f    : unsigned(2 downto 0);
        variable v_u  : unsigned(11 downto 0);
        variable v_sl : unsigned(2 downto 0);
        variable v_e  : unsigned(13 downto 0);
        variable v_mm : unsigned(6 downto 0);
        variable v_t  : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            v_u := (s_x & '1') + (s_sf & '1');
            d_u <= v_u(11 downto 1);
            f   := d_u(2 downto 0);

            -- addresses
            v_sl := resize(r_row(1 downto 0), 3) + unsigned'('0' & not f(1) & f(0));
            d_ra(9 downto 8) <= v_sl(1 downto 0);
            -- above the first row: row 1 for -1 and -4, row 2 for -2 and -3, all of the last field; row 2 goes over from them to this field's
            d_cb <= not (v_sl(1) xor v_sl(0));
            d_v1 <= r_lt4 and not v_sl(2);
            d_v2 <= d_v1;
            d_ra(7 downto 0) <= d_u(10 downto 3);
            if d_u(10 downto 5) = 0 then
                d_ra(1 downto 0) <= "11";
            end if;
            v_e := unsigned'("0" & unsigned(s_c0q) & "0") - resize(unsigned(s_cpq), 14);
            if d_v2 = '0' then
                d_q1 <= unsigned(s_rgq);
            elsif v_e(13) = '1' then
                d_q1 <= (others => '0');
            elsif v_e(12) = '1' then
                d_q1 <= (others => '1');
            else
                d_q1 <= v_e(11 downto 0);
            end if;
            -- rows 0, 1 and 2 are kept for the next field's first lines when they have been drawn, in row 4 (A, B and C there)
            s_c0w <= '0';
            s_cwe <= '0';
            if r_fst = '1' and r_row = 4 then
                if f = 4 then
                    s_c0w <= '1';
                end if;
                if f = 5 or f = 6 then
                    s_cwe <= '1';
                end if;
            end if;
            d_q2 <= d_q1;
            d_q3 <= d_q2;
            d_q4 <= d_q3;
            d_e1 <= f_s(d_q1) - f_s(d_q3);

            -- the multiplier
            case to_integer(f) is
                when 7      => d_a <= resize(f_s(d_q1) - f_s(d_q2), 14);
                               d_b <= resize(f_s(r_fy), 7);
                when 1      => d_a <= resize(d_e1, 14) - resize(d_e2, 14);
                               d_b <= resize(f_s(r_fy), 7);
                when 3      => d_a <= resize(d_gx, 14);
                               d_b <= s_lx;
                when 4      => d_a <= resize(d_gyh, 14);
                               d_b <= s_ly;
                when others => d_a <= resize(d_ns(19 downto 7), 14);
                               d_b <= f_s(f_rec(d_ng(11 downto 7) and (4 downto 0 => d_ng(12))));
            end case;
            d_pl <= f_mul(d_a, unsigned(d_b(2 downto 0)));
            d_ph <= f_muls(d_a, d_b(6 downto 3));

            -- brightness, slopes
            v_t := unsigned(f_s(d_q4) + d_p(15 downto 3));
            if f = 1 then
                d_tn <= v_t(11 downto 0);
                d_t1 <= d_tn;
                d_t2 <= d_t1;
                d_t3 <= d_t2;
                d_t4 <= d_t3;
            end if;
            d_gx <= f_s(d_tn) - f_s(d_t2);
            if f = 0 then
                d_e2 <= d_e1;
            end if;
            if f = 3 then
                d_gy  <= d_e2 + d_p(15 downto 3);
                d_gyh <= d_gy;
            end if;
            -- size and one over it
            d_ax <= unsigned(d_gx(11 downto 0)) xor (11 downto 0 => d_gx(12));
            if f = 3 then
                d_ay <= unsigned(d_gy(11 downto 0)) xor (11 downto 0 => d_gy(12));
            end if;
            if d_ax > d_ay then
                d_mx <= d_ax;
                d_mn <= d_ay;
            else
                d_mx <= d_ay;
                d_mn <= d_ax;
            end if;
            d_g <= resize(d_mx, 13) + d_mn(11 downto 1);
            -- the lean: two products
            if f = 5 then
                d_s <= d_p(19 downto 0);
            else
                d_s <= d_s + d_p(19 downto 0);
            end if;
            -- both doubled, up to six times, until the size fills its register
            if f = 7 then
                d_ng <= d_g;
                d_ns <= d_s;
                d_ex <= "000";
            elsif d_ng(12) = '0' and f /= 6 then
                d_ng <= shift_left(d_ng, 1);
                d_ns <= shift_left(d_ns, 1);
                d_ex <= d_ex + 1;
            end if;
            -- one over it, times the width of a cell (8, 12 or 16 pixels of 1080 lines), doubled as often
            if f = 6 then
                d_m <= f_rec(d_ng(11 downto 7) and (4 downto 0 => d_ng(12)));
            end if;
            if s_vc(1) = '1' then
                v_mm := d_m & '0';
            elsif s_vc(0) = '1' then
                v_mm := resize(d_m, 7) + d_m(5 downto 1);
            else
                v_mm := resize(d_m, 7);
            end if;
            if f = 0 then
                d_ng2 <= resize(v_mm, 13);
            elsif d_ey /= 0 then
                d_ng2 <= shift_left(d_ng2, 1);
            end if;
            if f = 7 then
                d_ey <= d_ex;
            elsif d_ey /= 0 and f /= 0 then
                d_ey <= d_ey - 1;
            end if;
            if f = 0 then
                d_n1 <= d_p(18 downto 11);
            end if;

            -- eight steps from one column to the next
            if f = 7 then
                d_t  <= d_t4 & "000";
                d_ts <= f_s(d_t3) - f_s(d_t4);
                d_gi <= d_g0 & "000";
                v_u  := d_ng2(11 downto 0) or (11 downto 0 => d_ng2(12));
                d_gs <= f_s(v_u) - f_s(d_g0);
                d_g0 <= v_u;
                d_nl <= d_n0 & "000";
                d_nd <= resize(d_n1, 9) - resize(d_n0, 9);
                d_n0 <= d_n1;
            else
                d_t  <= unsigned(signed(d_t) + resize(d_ts, 15));
                d_gi <= unsigned(signed(d_gi) + resize(d_gs, 15));
                d_nl <= d_nl + resize(d_nd, 11);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- What the processor sends for the stone
    ---------------------------------------------------------------------------
    w_th <= c_ow and c_ir(6) and c_ir(3);
    w_dx <= c_ow and c_ir(6) and c_ir(2);
    w_dy <= c_ow and c_ir(6) and c_ir(1);
    w_g1 <= c_ow and c_ir(6) and c_ir(0);
    w_g2 <= c_ow and c_ir(5) and c_ir(4);
    w_sl <= c_ow and c_ir(5) and c_ir(3);
    w_ac <= c_ow and c_ir(5) and c_ir(2);
    w_rs <= c_ow and c_ir(5) and c_ir(1);
    w_pl <= c_ow and c_ir(5) and c_ir(0);

    p_num : process(clk)
    begin
        if rising_edge(clk) then
            if w_th = '1' then s_th <= c_a(15 downto 4); end if;
            if w_dx = '1' then s_dx <= unsigned(c_a(12 downto 0)); end if;
            if w_dy = '1' then s_dy <= unsigned(c_a(13 downto 0)); end if;
            if w_g1 = '1' and c_xr = "00" then s_la <= unsigned(c_a(15 downto 8)); end if;
            if w_g1 = '1' and c_xr = "01" then s_mj <= unsigned(c_a(14 downto 10)); end if;
            if w_g2 = '1' and c_xr = "00" then s_cx <= unsigned(c_a(8 downto 0)); end if;
            if w_g2 = '1' and c_xr = "01" then s_cy <= c_a(10 downto 2); end if;
            if w_g2 = '1' and c_xr = "11" then s_uw <= unsigned(c_a(10 downto 0)); end if;
            s_noe <= '0';
            if s_th(11) = '1' or s_th(10) = '1' or s_th = 0 then
                s_noe <= '1';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- What every brightness shows, 1,024 steps of it, one a clock. First pass: a straight line, the part of the crystals' light that
    -- comes from the picture (signed). Second pass, below the hollows' edge only: a straight line and the bands on it, each the mean of its
    -- own and what stood before it. Four clocks from a step's place in the bands to its light.
    ---------------------------------------------------------------------------
    bd_a <= ('0' & tm_b(19 downto 12)) when tm_on = '1' else ('1' & h_wa(8 downto 1));

    p_tab : process(clk)
        variable v_s : signed(9 downto 0);
        variable v_m : signed(10 downto 0);
    begin
        if rising_edge(clk) then
            bd_q <= C_BND(to_integer(bd_a));
            bd_r <= bd_q;
            if w_sl = '1' then
                tm_db <= tm_sl;
                tm_sl <= unsigned(c_a(13 downto 0));
            end if;
            if w_ac = '1' then
                tm_b   <= (not tm_v(16 downto 4)) & "0000000";
                tm_v   <= unsigned(c_a(15 downto 0)) & "0000";
                tm_two <= tm_run;
                tm_run <= '1';
                tm_on  <= tm_two or not tm_run;                             -- (the second pass has two numbers to wait for)
                tm_e   <= (others => '0');
                tm_n   <= (others => '0');
            else
                if s_fld = '1' then
                    tm_run <= '0';
                end if;
                tm_e <= tm_on & tm_e(1 to 4);
                tm_b <= tm_b + tm_db;
                if tm_e(2) = '1' then
                    tm_v <= tm_v + tm_sl;
                end if;
                if tm_e(5) = '1' then
                    tm_n <= tm_n + 1;
                    if tm_n = 1023 then
                        tm_on <= '0';
                        tm_e  <= (others => '0');
                    end if;
                end if;
            end if;
            -- the light of a step
            if tm_two = '1' then
                v_s := f_s(unsigned'('0' & tm_v(19 downto 12))) + resize(signed(bd_r), 10);
            else
                v_s := resize(signed(tm_v(19 downto 12)), 10);
            end if;
            tm_s <= v_s;
            if tm_e(4) = '0' then
                tm_y <= tm_s;
            else
                v_m  := resize(tm_s, 11) + resize(tm_y, 11);
                tm_y <= v_m(10 downto 1);
            end if;
            if tm_two = '1' and tm_y(9) = '1' then
                tm_w <= (others => '0');
            elsif tm_two = '1' and tm_y(8) = '1' then
                tm_w <= (others => '1');
            else
                tm_w <= std_logic_vector(tm_y(7 downto 0));
            end if;
        end if;
    end process;

    tm_we <= '1' when tm_e(5) = '1' and (tm_two = '0' or f_s(tm_n) < s_th) else '0';

    p_rtt : process(clk)
    begin
        if rising_edge(clk) then
            if tm_we = '1' then
                r_tt(to_integer(tm_n)) <= tm_w;
            end if;
            tt_q <= r_tt(to_integer(d_t(14 downto 5)));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The colours: 4 ramps x 64 steps. The processor reads the stops of the chosen set through pl_q and writes the steps between
    ---------------------------------------------------------------------------
    p_pal : process(clk)
        variable v_set : std_logic_vector(2 downto 0);
    begin
        if rising_edge(clk) then
            v_set := std_logic_vector(pl_rs(2 downto 0));
            if pl_rs(6 downto 5) = "10" then                                -- the lip: plain or gilt
                v_set := "00" & s_sw(2);
            end if;
            pl_q <= C_STP(to_integer(unsigned'(unsigned(v_set) & pl_rs(6 downto 3) & unsigned(c_xr))));
            if w_rs = '1' then
                pl_rs <= unsigned(c_a(15 downto 9));
                pl_n  <= (others => '0');
            elsif pl_wc = '1' then
                pl_n <= pl_n + 1;
            end if;
            if w_pl = '1' and c_xr(0) = '1' then
                pl_u <= std_logic_vector(c_a(14 downto 7));
            end if;
        end if;
    end process;

    pl_wy <= w_pl and c_xr(1);
    pl_wc <= w_pl and not c_xr(1) and not c_xr(0);

    p_rpy : process(clk)
    begin
        if rising_edge(clk) then
            if pl_wy = '1' then
                r_py(to_integer(unsigned'(pl_rs(6 downto 3) & pl_n))) <= "000000" & std_logic_vector(c_a(14 downto 5));
            end if;
            py_q <= r_py(to_integer(y86_a));
        end if;
    end process;

    p_rpc : process(clk)
    begin
        if rising_edge(clk) then
            if pl_wc = '1' then
                r_pc(to_integer(unsigned'(pl_rs(6 downto 3) & pl_n))) <= pl_u & std_logic_vector(c_a(14 downto 7));
            end if;
            pc_q <= r_pc(to_integer(y86_a));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The built-in stone: 16 x 32 places, 64 pixels apart across and 73 down, with straight lines between them. q = s_x(2 downto 0); h_x is where
    -- cell s_x(10 downto 3) - 2 starts, and its value is ready three clocks into the next one. One multiplier:
    --   q = 4 down the left side      6 down the right side      1 (next cell) across
    -- The roughness is read twice, once as it is and once turned and twice as large, so that it is not seen to repeat.
    ---------------------------------------------------------------------------
    p_own : process(clk)
        variable v_q : unsigned(2 downto 0);
        variable v_a, v_b : unsigned(11 downto 0);
        variable v_s : signed(12 downto 0);
        variable v_n : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            v_q := s_x(2 downto 0);
            h_y <= l_y8(13 downto 3) - l_y8(13 downto 6);
            if v_q = 7 then
                h_fx <= h_x(5 downto 2);
                if s_x(10 downto 3) = 1 then
                    h_x <= (others => '0');
                    if s_vc(1) = '1' then                                   -- (SD shows the middle)
                        h_x <= to_unsigned(240, 11);
                    end if;
                else
                    h_x <= h_x + s_cvx;
                end if;
            end if;

            h_q  <= C_OWN(to_integer(unsigned'((h_y(9 downto 6) + v_q(0 downto 0)) & (h_x(10 downto 6) + v_q(1 downto 1)))));
            h_r1 <= h_q;
            h_r2 <= h_r1;
            if v_q = 0 then
                v_a := h_l1;
                v_b := h_l0;
            else
                v_a := unsigned(h_r1) & "0000";
                v_b := unsigned(h_r2) & "0000";
            end if;
            h_d <= f_s(v_a) - f_s(v_b);
            if v_q = 0 or v_q = 3 or v_q = 5 then
                h_b <= v_b;
            end if;
            if v_q = 0 then
                h_f <= h_fx;
            else
                h_f <= h_y(5 downto 2);
            end if;
            h_p <= f_mul(h_d, h_f);
            v_s := f_s(h_b) + h_p(16 downto 4);
            if v_q = 5 then h_l0 <= unsigned(v_s(11 downto 0)); end if;
            if v_q = 7 then h_l1 <= unsigned(v_s(11 downto 0)); end if;
            if v_q = 2 then s_hv <= unsigned(v_s(11 downto 0)); end if;

            -- roughness: 8-pixel cells
            if v_q(0) = '1' then
                h_wa <= l_y8(9 downto 6) & h_x(7 downto 3);
            else
                h_wa <= (l_y8(10 downto 7) + h_x(8 downto 5)) & (h_x(8 downto 4) - l_y8(12 downto 8));
            end if;
            h_wl <= h_wl(0) & h_wa(0);
            if h_wl(1) = '1' then
                v_n := unsigned(bd_r(3 downto 0));
            else
                v_n := unsigned(bd_r(7 downto 4));
            end if;
            if v_q = 5 then
                h_ws <= '0' & v_n;
            elsif v_q = 6 then
                h_ws <= h_ws + v_n;
            end if;
            if v_q = 7 then
                s_wob <= signed(unsigned'((h_ws + 17) & "000"));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Down the picture: added up line by line (twice when the other field's line lies between)
    ---------------------------------------------------------------------------
    p_lin : process(clk)
    begin
        if rising_edge(clk) then
            l_go1 <= g_go;
            l_go2 <= l_go1 and s_il and not l_new;
            if s_fld = '1' then
                l_new <= '1';
            elsif l_go1 = '1' then
                l_new <= '0';
            end if;
            if l_go1 = '1' and l_new = '1' then
                l_y  <= (others => '0');
                l_y8 <= (others => '0');
            elsif l_go1 = '1' or l_go2 = '1' then
                l_y  <= l_y + s_dy;
                l_y8 <= l_y8 + s_cvy;
            end if;
            l_r1 <= l_y(21 downto 16) + 1;
            if g_go = '1' then
                l_y0 <= s_ln(0);
            end if;
            s_di <= (s_x(0) xor l_y0) & l_y0;
            -- the window leans by three eighths
            l_w  <= s_uw - (resize(l_y8(13 downto 5), 10) + l_y8(13 downto 6));
            l_qy <= f_s(l_y8(13 downto 5)) + s_cy;
            l_ay <= unsigned(l_qy(8 downto 0)) xor (8 downto 0 => l_qy(9));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Across the picture. The crystals' points are looked for at every other pixel x: phase 0 (the row of points above) in the clock when
    -- s_x = x + 46, phase 1 (the row below) in the next one. A column of points is fetched six clocks ahead (a_x), so at 38 for the first two.
    ---------------------------------------------------------------------------
    p_step : process(clk)
        variable v_a : unsigned(19 downto 0);
        variable v_b : unsigned(16 downto 0);
    begin
        if rising_edge(clk) then
            if g_go = '1' then
                a_h <= '1';
                b_h <= '1';
                x_h <= '1';
            else
                if s_x = 39 then a_h <= '0'; end if;
                if s_x = 45 then b_h <= '0'; end if;
                if s_x = 61 then x_h <= '0'; end if;
            end if;

            v_a := a_x + (s_dx & '0');
            if a_h = '1' then
                a_x   <= (others => '0');
                a_new <= not s_x(5);                                        -- column 0 goes in on both sides
                if s_x = 39 then
                    a_x(16) <= '1';
                    a_new   <= '1';
                end if;
            elsif s_x(0) = '1' then
                a_x   <= v_a;
                a_new <= v_a(16) xor a_x(16);
            end if;

            v_b := b_x + (s_dx & '0');
            if b_h = '1' then
                b_x   <= (others => '0');
                b_new <= '0';
                n_c   <= (others => '0');
            elsif s_x(0) = '1' then
                b_x   <= v_b;
                b_new <= v_b(16) xor b_x(16);
                n_c   <= n_c + unsigned'("" & b_n(4));
            end if;
            if s_x(0) = '1' then
                a_n <= a_new & a_n(1 to 3);
                b_n <= b_new & b_n(1 to 3);
            end if;

            if x_h = '1' then
                x_f <= (others => '0');
            else
                x_f <= x_f + s_dx;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- A column of points, two rows by turns: how far down each is from this line, squared, in 1/256 of a cell; the small ones stand further off.
    -- A column stays for eight clocks or more, so what comes out of the table can still be used some clocks later.
    ---------------------------------------------------------------------------
    p_row : process(clk)
        variable v_r : unsigned(3 downto 0);
        variable v_d : unsigned(5 downto 0);
        variable v_w : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            if s_x(0) = '0' then
                v_r := l_y(19 downto 16);
            else
                v_r := l_r1(3 downto 0);
            end if;
            q_p1 <= C_P1(to_integer(unsigned'(v_r & a_x(19 downto 16))));
            q2   <= q_p1;
            v_d  := ('0' & not s_x(0) & l_y(15 downto 12)) - unsigned(q2(10 downto 6));
            q3   <= v_d & l_y(11 downto 10);
            q4   <= q3(6 downto 0) xor (6 downto 0 => q3(7));
            q5_h <= f_sq4(q4(6 downto 3));
            q5_q <= f_sq3(q4(2 downto 0));
            q5_m <= f_43(q4(6 downto 3), q4(2 downto 0));
            q6   <= (q5_h & q5_q) + q5_m;
            v_w  := not q2(3) & '0' & not q2(3) & unsigned(q2(5 downto 4)) & "000";
            q7   <= resize(q6, 11) + v_w;
            q8   <= q7(9 downto 0) or (9 downto 0 => q7(10));

            -- a new column comes in on the right, the right one goes to the left
            kx_r2 <= kx_r1;
            kx_l2 <= kx_l1;
            if a_n(2) = '1' then
                kx_r1 <= unsigned(q2(15 downto 11));
                kx_l1 <= kx_r2;
            else
                kx_r1 <= kx_r2;
                kx_l1 <= kx_l2;
            end if;
            kc_r2 <= kc_r1;
            kc_l2 <= kc_l1;
            if a_n(4) = '1' then
                kc_r1 <= unsigned(q2(3 downto 1)) & q8;
                kc_l1 <= kc_r2;
            else
                kc_r1 <= kc_r2;
                kc_l1 <= kc_l2;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The nearest of four points, and how much further the next one is (its square, up to 255). Two halves of a big one are the same point.
    -- 0 = left, 1 = right
    ---------------------------------------------------------------------------
    p_near : process(clk)
        variable v_i, v_j : std_logic;
        variable v_g : unsigned(10 downto 0);
    begin
        if rising_edge(clk) then
            n1(0) <= (("01" & b_x(15 downto 12)) - kx_l2) & b_x(11 downto 10);      -- t52
            n1(1) <= (("00" & b_x(15 downto 12)) - kx_r2) & b_x(11 downto 10);
            for i in 0 to 1 loop
                n2(i)   <= n1(i)(6 downto 0) xor (6 downto 0 => n1(i)(7));
                n3_h(i) <= f_sq4(n2(i)(6 downto 3));
                n3_q(i) <= f_sq3(n2(i)(2 downto 0));
                n3_m(i) <= f_43(n2(i)(6 downto 3), n2(i)(2 downto 0));
                n4(i)   <= (n3_h(i) & n3_q(i)) + n3_m(i);
            end loop;
            n5(0) <= resize(n4(0), 11) + kc_l2(9 downto 0);                         -- t56: across and down
            n5(1) <= resize(n4(1), 11) + kc_r2(9 downto 0);
            n5_l  <= kc_l2(12 downto 10);
            n5_r  <= kc_r2(12 downto 10);
            n6_s  <= f_s(n5(0)) - f_s(n5(1));
            n6    <= n5;
            n6_l  <= n5_l;
            n6_r  <= n5_r;
            v_i   := not n6_s(11) and not n6_l(1);                                  -- t58: the nearer of this row
            v_g   := unsigned(n6_s(10 downto 0)) xor (10 downto 0 => n6_s(11));
            n7_i  <= v_i;
            if v_i = '1' then
                n7_m <= n6(1);
                n7_b <= n6_r(2);
                n7_t <= n6_r(0);
            else
                n7_m <= n6(0);
                n7_b <= n6_l(2);
                n7_t <= n6_l(0);
            end if;
            if n6_l(1) = '1' or v_g(10 downto 8) /= "000" then
                n7_g <= (others => '1');
            else
                n7_g <= v_g(7 downto 0);
            end if;
            n8_m <= n7_m; n8_g <= n7_g; n8_i <= n7_i; n8_b <= n7_b; n8_t <= n7_t;
            n9_g <= n8_g; n9_i <= n8_i; n9_b <= n8_b;
            n9_s <= f_s(n8_m) - f_s(n7_m);                                          -- the two rows: n8 the upper, n7 the lower
            n9_d <= n8_t and not (n8_i xor n7_i);

            if s_x(0) = '1' then
                v_j  := not n9_s(11) and not n9_d;                                  -- t61: the nearer of both (now n9 the upper, n8 the lower)
                v_g  := unsigned(n9_s(10 downto 0)) xor (10 downto 0 => n9_s(11));
                m0_j <= v_j;
                if v_j = '1' then
                    m0_gw <= n8_g; m0_i <= n8_i; m0_b <= n8_b;
                else
                    m0_gw <= n9_g; m0_i <= n9_i; m0_b <= n9_b;
                end if;
                if n9_d = '1' or v_g(10 downto 8) /= "000" then
                    m0_gj <= (others => '1');
                else
                    m0_gj <= v_g(7 downto 0);
                end if;
                if m0_gj < m0_gw then                                               -- t63
                    m1_g <= m0_gj;
                else
                    m1_g <= m0_gw;
                end if;
                m1_c <= n_c + unsigned'("" & m0_i);
                m1_j <= m0_j;
                m1_b <= m0_b;
                m2_g <= m1_g; m2_c <= m1_c; m2_j <= m1_j; m2_b <= m1_b;             -- t65: the step before
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- From the point to the light on the face
    ---------------------------------------------------------------------------
    p_cell : process(clk)
        variable v_n : unsigned(9 downto 0);
        variable v_r : unsigned(5 downto 0);
        variable v_s : std_logic;
        variable v_k : unsigned(3 downto 0);
        variable v_o : unsigned(2 downto 0);
        variable v_b : unsigned(6 downto 0);
        variable v_t : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            -- t66: an even pixel has its own step, an odd one takes the clearer of its neighbours; between two different points
            -- the gap goes through zero
            z65_lt <= '0';
            if m2_g < m1_g then
                z65_lt <= '1';
            end if;
            z65_eq <= '0';
            if m2_c(6 downto 1) = m1_c(6 downto 1) and m2_j = m1_j and (m2_c(0) and not m2_b) = (m1_c(0) and not m1_b) then
                z65_eq <= '1';
            end if;
            if s_x(0) = '1' and z65_lt = '1' then
                z66_c <= m1_c; z66_j <= m1_j; z66_a <= m1_g;
            else
                z66_c <= m2_c; z66_j <= m2_j; z66_a <= m2_g;
            end if;
            if s_x(0) = '1' and z65_lt = '0' then
                z66_b <= m1_g;
            else
                z66_b <= m2_g;
            end if;
            z66_s <= s_x(0) and not z65_eq;

            -- t67: the gap; the point's place once more
            v_n   := ('0' & z66_a & '1') + ((z66_s & (z66_b xor (7 downto 0 => z66_s))) & z66_s);
            z67_g <= v_n(9 downto 2);
            if z66_j = '0' then
                v_r := l_y(21 downto 16);
            else
                v_r := l_r1;
            end if;
            z67_p <= C_P2(to_integer(unsigned'(v_r(3 downto 0) & z66_c(3 downto 0))));
            z67_r <= v_r;
            z67_c <= z66_c;
            z67_j <= z66_j;

            -- t68
            z68_p  <= z67_p;
            z68_r  <= z67_r;
            z68_c  <= z67_c;
            z68_j  <= z67_j;
            z68_d  <= x_f(17 downto 16) - z67_c(1 downto 0) + 1;
            z68_f  <= x_f(15 downto 10);
            z68_g0 <= f_mul(f_s(z67_g), s_mj(2 downto 0));
            z68_g1 <= f_mul(f_s(z67_g), s_mj(4 downto 3));

            -- t69: from the point to the pixel; kind and shade change with the place, so that nothing repeats every sixteen cells
            z69_g <= unsigned(z68_g0(11 downto 0)) + (unsigned(z68_g1(9 downto 0)) & "000");
            z69_x <= ((z68_d & z68_f(5 downto 2)) - unsigned(z68_p(15 downto 11))) & z68_f(1 downto 0);
            z69_y <= (('0' & not z68_j & l_y(15 downto 12)) - unsigned(z68_p(10 downto 6))) & l_y(11 downto 10);
            z69_b <= z68_p(5);
            v_s   := not z68_p(5);
            v_k   := unsigned(z68_p(4 downto 1));
            z69_k <= v_k xor ((z68_r(4) xor z68_c(5) xor z68_c(6)) & (z68_c(4) xor z68_c(6)) & (z68_c(5) xor z68_r(4)) & (z68_c(4) xor z68_r(5)));
            z69_o <= (v_k(3) xor (z68_c(0) and v_s) xor (z68_r(0) and v_s) xor z68_c(3)) & (v_k(1) xor z68_c(2) xor z68_r(1)) & (v_k(0) xor z68_c(1) xor z68_r(2));

            -- t70: joint 0 .. 15, half pixels
            v_b := unsigned(z69_g(12 downto 6));
            if z69_b = '1' then
                v_b := '0' & unsigned(z69_g(12 downto 7));
            end if;
            if v_b(6 downto 4) /= "000" then
                z70_e <= (others => '1');
            else
                z70_e <= v_b(3 downto 0);
            end if;
            z70_x <= z69_x(6 downto 0) xor (6 downto 0 => z69_x(7));
            z70_y <= z69_y(6 downto 0) xor (6 downto 0 => z69_y(7));
            z70_s <= z69_y(7) & z69_x(7);
            z70_k <= z69_k; z70_o <= z69_o; z70_b <= z69_b;

            -- t71
            if z70_y > z70_x then
                z71_m <= z70_y; z71_n <= z70_x; z71_s <= z70_s & '1';
            else
                z71_m <= z70_x; z71_n <= z70_y; z71_s <= z70_s & '0';
            end if;
            z71_jo <= f_jo(s_sw(1), z70_e);
            z71_jr <= f_jr(z70_e);
            z71_k <= z70_k; z71_o <= z70_o; z71_b <= z70_b;

            -- t72: which of 32 directions; how far out
            z72_t <= "000";
            if z71_n > z71_m(6 downto 3) then z72_t(0) <= '1'; end if;
            if z71_n > resize(z71_m(6 downto 1), 7) - z71_m(6 downto 4) then z72_t(1) <= '1'; end if;
            if z71_n > resize(z71_m(6 downto 1), 7) + z71_m(6 downto 2) then z72_t(2) <= '1'; end if;
            z72_l  <= resize(z71_m, 8) + z71_n(6 downto 1);
            z72_jo <= z71_jo; z72_jr <= z71_jr; z72_s <= z71_s;
            z72_k <= z71_k; z72_o <= z71_o; z72_b <= z71_b;

            -- t73: which face (table); the crystal gets darker outward, and light and dark along a joint; the rind's grains likewise
            z73_q <= C_FC1(to_integer(unsigned'(z72_k & z72_s & z72_t(1) & (z72_t(2) or (z72_t(0) and not z72_t(1))))));
            v_t := '0' & z72_l(7 downto 1);
            if z72_b = '1' then
                v_t := "00" & z72_l(7 downto 2);
            end if;
            z73_l <= f_s(v_t) + z72_jo;
            z73_r <= resize(z72_jr, 8) + f_o10(z72_o);
            z73_o <= z72_o;
            z73_k <= f_xk(s_sw(1), z72_o);

            -- t74
            z74_q <= z73_q;
            z74_o <= z73_o;
            z74_x <= resize(z73_k, 10) - z73_l;

            -- t75: how far the face is turned from the lamp       t76 (table), t77 its light and gleam
            z75_u <= (unsigned(z74_q(7 downto 3)) & z74_o) - s_la;
            z75_l <= unsigned(z74_q(2 downto 1));
            z75_h <= z74_q(0);
            z76_q <= C_FC2(to_integer(unsigned'(z75_l & (z75_u(6 downto 1) xor (5 downto 0 => z75_u(7))))));
            z76_h <= z75_h;
            z77_q <= z76_q;
            z77_h <= z76_h;
            -- t78: from behind no gleam, and three quarters of the light
            if s_sw(1) = '1' then
                z78_f <= unsigned(z77_q(15 downto 8)) - unsigned(z77_q(15 downto 10));
            else
                z78_f <= unsigned(z77_q(15 downto 8)) + unsigned(z77_q(7 downto 0));
            end if;
            z78_h <= z77_h;
            if z78_h = '1' then
                z79_f <= f_s(z78_f) + 13;
            else
                z79_f <= f_s(z78_f) - 13;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The hollow's edge
    ---------------------------------------------------------------------------
    p_edge : process(clk)
        variable v_n : signed(8 downto 0);
        variable v_t : unsigned(4 downto 0);
        variable v_k : unsigned(2 downto 0);
        variable v_d : signed(17 downto 0);
        variable v_c : unsigned(8 downto 0);
        variable v_i : unsigned(8 downto 0);
        variable v_e : unsigned(5 downto 0);
        variable v_x : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            -- t74: brightness above the edge (2048 = 1), pixels for it, how wide the lip can be, the lean in 16 steps (dithered)
            e74_a <= f_s(d_t(14 downto 4)) - (s_th & '0');
            e74_g <= d_gi(14 downto 5);
            v_k   := f_lipw(d_gi(14 downto 8));
            if s_sw(2) = '0' and v_k(2 downto 1) = "11" then
                v_k := "101";
            end if;
            e74_k <= v_k;
            v_n   := resize(d_nl(10 downto 3), 9) + f_s(unsigned'("01000" & s_di & '0'));
            if v_n(8) = '1' then
                e74_n <= (others => '0');
            elsif v_n(7) = '1' then
                e74_n <= (others => '1');
            else
                e74_n <= unsigned(v_n(6 downto 3));
            end if;
            -- the rind is the darkest 3/32, a dark rim 1/32 inside it; what is added to the bands
            v_t   := d_t(14 downto 10);
            e74_r <= '0';
            v_x   := (others => '0');
            if s_sw(1) = '1' then
                v_x := to_signed(-100, 10);
            elsif v_t = 3 and s_sw(3) = '1' then
                v_x := to_signed(-41, 10);
            elsif u_b1 = '1' then
                v_x := to_signed(13, 10);
            elsif u_b2 = '1' then
                v_x := to_signed(8, 10);
            end if;
            if v_t < 3 and s_sw(3) = '1' then
                e74_r <= '1';
                v_x   := f_s(unsigned'('0' & z73_r));
                if s_sw(1) = '1' then
                    v_x := to_signed(24, 10);
                end if;
            end if;
            e74_x <= v_x;

            -- t75
            e75_p  <= f_mul(e74_a, e74_g(9 downto 5));
            e75_q  <= f_mul(e74_a(12 downto 2), e74_g(4 downto 0));
            e75_k  <= e74_k;
            e75_n  <= e74_n;
            e_h(75) <= not e74_a(12);
            e_r(75) <= e74_r and e74_a(12);
            if e74_a(12) = '0' then
                e75_t <= resize(signed(tt_q), 9);
                e75_x <= z74_x;
            else
                e75_t <= signed(std_logic_vector'('0' & (tt_q and (7 downto 0 => not e74_r))));
                e75_x <= e74_x;
            end if;

            -- t76: 0.27 pixels a step
            v_d   := e75_p + e75_q(15 downto 3);
            e76_d <= v_d(17 downto 4);
            e76_k <= e75_k;
            e76_n <= e75_n;
            e76_v <= resize(e75_t, 10) + e75_x;

            -- t77: near the edge its place across the lip; inside, the distance in finer steps near the edge than far from it
            e77_in <= '0';
            if s_noe = '0' and (e76_d(13 downto 5) = "000000000" or e76_d(13 downto 5) = "111111111") then
                e77_in <= '1';
            end if;
            e77_d <= unsigned(e76_d(5 downto 0));
            v_c   := unsigned(e76_d(8 downto 0));
            if e76_d(12 downto 9) /= "0000" then
                v_c := (others => '1');
            end if;
            if e76_d(13) = '1' then
                v_c := (others => '0');
            end if;
            if    v_c(8) = '1' then e77_i <= "101" & v_c(7 downto 3);
            elsif v_c(7) = '1' then e77_i <= "100" & v_c(6 downto 2);
            elsif v_c(6) = '1' then e77_i <= "011" & v_c(5 downto 1);
            elsif v_c(5) = '1' then e77_i <= "010" & v_c(4 downto 0);
            else                    e77_i <= "00" & v_c(4 downto 0) & '0';
            end if;
            e77_k <= e76_k;
            e77_n <= e76_n;

            -- t78
            e78_q  <= C_LIP(to_integer(unsigned'(e77_k & e77_d)));
            e78_in <= e77_in;
            v_i    := ('0' & e77_i) + (f_far(e77_k) & s_di);                        -- (no lip, no shadow)
            if v_i(8) = '1' or v_i(7 downto 6) = "11" then
                e78_d <= "101111";
            else
                e78_d <= v_i(7 downto 2);
            end if;
            e78_n <= e77_n;

            -- t79 (table), t80: the lip's light, or 256 less the shadow
            v_e := e78_d;
            if (e78_q(4) and e78_in) = '1' then
                v_e := "11" & unsigned(e78_q(3 downto 0));
            end if;
            e79_q   <= C_EDG(to_integer(unsigned'(v_e & e78_n)));
            e_l(79) <= e78_q(4) and e78_in;
            e80_q <= e79_q;

            e_h(76 to 83) <= e_h(75 to 82);
            e_r(76 to 83) <= e_r(75 to 82);
            e_l(80 to 83) <= e_l(79 to 82);
            e77_v <= e76_v;
            e78_v <= e77_v;
            e79_v <= e78_v;
            e80_v <= e79_v;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Things that lie still on the screen: rough stone (its slope to the lamp, the mean of four pixels), the window, the lamp behind.
    -- A few pixels early or late do not show, so nothing here is held back to match.
    ---------------------------------------------------------------------------
    p_rock : process(clk)
        variable v_y : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            if x_h = '1' then
                u_x <= (others => '0');
                if s_vc(1) = '1' then                                       -- (SD shows the middle)
                    u_x <= to_unsigned(480, 12);
                end if;
            else
                u_x <= u_x + s_cvx(4 downto 2);
            end if;

            -- the stone's grain, set differently for every crystal of the grid
            v_y   := (l_y8(8 downto 5) & '1') + ((z72_o(1 downto 0) & z72_k(3 downto 2)) & (l_y8(4) and s_x(0)));
            g73_a <= v_y(4 downto 1) & (u_x(7 downto 3) + (z72_o & z72_k(1 downto 0)));
            g74_q <= C_ROC(to_integer(g73_a));
            g75_q <= g74_q;
            g76_a <= f_muls(s_lx(6 downto 2), signed(g75_q(7 downto 4)));
            g76_b <= f_muls(s_ly(6 downto 2), signed(g75_q(3 downto 0)));
            g77_s <= resize(g76_a, 10) + g76_b;
            g77_d <= g77_s;
            g78_s <= resize(g77_s, 11) + g77_d;
            g78_d <= g78_s;
            g78_e <= g78_d;
            g79_s <= resize(g78_s, 12) + g78_e;

            -- the window: a bar 320 pixels wide, one of 64
            u_w  <= f_s(u_x(11 downto 1)) - f_s(l_w);
            u_b1 <= '0';
            u_b2 <= '0';
            if u_w(11 downto 9) = "000" then
                if u_w(8) = '0' or u_w(7 downto 6) = "00" then
                    u_b1 <= '1';
                elsif u_w(7 downto 6) = "10" then
                    u_b2 <= '1';
                end if;
            end if;

            -- the lamp behind: 269 in the middle, 0 from about 1,900 pixels on
            u_qx <= f_s(u_x(11 downto 3)) - f_s(s_cx);
            u_ax <= unsigned(u_qx(8 downto 0)) xor (8 downto 0 => u_qx(9));
            if u_ax > l_ay then
                u_mx <= u_ax; u_mn <= l_ay;
            else
                u_mx <= l_ay; u_mn <= u_ax;
            end if;
            u_v <= resize(u_mx, 10) + u_mn(8 downto 1);
            u_p <= resize(u_v(9 downto 1), 10) + u_v(9 downto 4);
            u_l <= (others => '0');
            if u_p < 269 then
                u_l <= resize(269 - u_p, 9);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- All together
    ---------------------------------------------------------------------------
    p_mix : process(clk)
        variable v_m : std_logic_vector(1 downto 0);
        variable v_f : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            -- t80: the face, or the rough stone
            y80_f <= (others => '0');
            if e_l(79) = '0' then
                if e_h(79) = '1' then
                    y80_f <= z79_f;
                elsif e_r(79) = '1' and s_sw(1) = '0' then
                    y80_f <= g79_s(10 downto 2);
                end if;
            end if;
            -- t81
            if e_l(80) = '1' then
                y81_g <= resize(y80_f, 11);
            else
                y81_g <= resize(e80_v, 11) + y80_f;
            end if;
            y81_e <= (others => '0');
            if s_sw(1) = '1' then
                if e_l(80) = '1' then
                    y81_e <= f_s(resize(u_l(8 downto 2), 9)) + 64;
                elsif e_r(80) = '0' then
                    y81_e <= f_s(u_l);
                end if;
            elsif e_l(80) = '1' then
                y81_e <= signed(std_logic_vector'("00" & e80_q));
            elsif e_h(80) = '1' then
                y81_e <= signed(std_logic_vector'("11" & e80_q));
            end if;
            -- t82, t83
            y82_s <= resize(y81_g, 12) + y81_e;
            if y82_s(11) = '1' then
                y83_f <= (others => '0');
            elsif y82_s(10 downto 8) /= "000" or y82_s(7 downto 2) = "111111" then
                y83_f <= to_unsigned(252, 8);
            else
                y83_f <= unsigned(y82_s(7 downto 0));
            end if;
            -- t84: polished stone, crystals, lip, rind
            v_m := (e_l(83) or e_r(83)) & ((e_h(83) or e_r(83)) and not e_l(83));
            v_f := y83_f + s_di;
            y84_a <= unsigned(v_m) & v_f(7 downto 2);
            y85_a <= y84_a;
            y86_a <= y85_a;
            -- t88
            s_ey <= unsigned(py_q(9 downto 0));
            s_eu <= signed(pc_q(15 downto 8)) & "00";
            s_ev <= signed(pc_q(7 downto 0)) & "00";
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Output: light x 11/16 of the range (white 767), black / neutral outside the line, [1 2 1] / 4, gate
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
            s_out.field_n <= s_rs_q(2);
            s_out.vsync_n <= s_rs_q(1);
            s_out.hsync_n <= s_rs_q(0);
        end if;
    end process;

    data_out <= s_out;

end architecture;
