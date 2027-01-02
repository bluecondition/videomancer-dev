-- Copyright (C) 2027 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Kinusaiga
-- Author:              czartroniks
--
-- The picture as Japanese silk patchwork (kinusaiga): every tone is a padded piece of kimono cloth, each in its own print and
-- direction, tucked into the grooves cut along the outlines, under one lamp. No picture pixel reaches the screen.
--
-- No frame memory. The picture is cut into cells of 8 pixels, smoothed (K5) and drawn again from them, which gives a
-- pixel's brightness T and its slope. T x pieces (K1): the whole part is the tone, the rest / slope the pixels to the
-- outlines below and above. Outlines that would crowd are dropped, every second one or three of four.
--   cloth     every tone is one of the kimono's eight cloths (K4): three colours, one of eight prints, a direction.
--   print     texel = the cloth's line start + x times its step, across and down (from the processor); the whole parts, folded
--             (mirrors, half-period rows), address one ROM of 8,192 texels of 2 bits: ground, motif, detail, gold thread.
--   light     a table by the distance to an edge gives the padding's light and the groove's dark; the padding's light is
--             multiplied with the slope's lean to the lamp, both sides of the piece are added, a gleam grows from that.
--   tuck      P12: the pieces go in from the dark end; beyond the cloth's edge the cut board shows, with the cloth's shadow.
--   colour    colour x gain + lift, both from a curve of 128 steps of light (cloth / gold).
--
--   p_tid, p_gavid, p_in, p_rrs, p_osc, p_racc .. p_src, p_srv, p_dis, p_out   the way in and out: timing, input, Osc, cells,
--             smoothing, levels, the picture back from the cells (brightness, slope, lamp on the slope), output
--   p_cpu     a processor: once a field the knobs' glide, the lamp, every cloth's steps and sheen, the tuck, a part of the
--             falloff table, one cloth of the kimono; once a line every print's start for the next line and the own scene's
--             places. Its program is in this file, in the lines that start with "--|"; the table r_pm below them and the
--             program's other three pages (in r_cr, r_p2 and r_col) are made from those lines by .kinusaiga_work/tools/cpuk.py
--   p_ton     tone, pixels to the edges, the tuck, the nearest edge of each side, the place in the falloff table
--   p_prt     the cloth (S8: the cloths dealt in another order) and its print   p_grn   grain   p_lgt   all light   p_col   colour
--   p_own     its own scene for K6 at 0, one cell every eight clocks
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.
--   t73 (C_T)  d_t brightness, d_gi one over the slope, d_nl the lamp on the slope (for the pixel at t85)
--   t74 tone and rest   t75, t76 crowded outlines dropped, the tuck   t77 .. t80 pixels to the outline below, to the cloth's edge
--   t81 the two edges   t82 one of them by the pixel's parity (the near one within a pixel of it)   t83 .. t86 the falloff table
--   t77 the cloth   t79 .. t83 texel across and down   t84 .. t86 the print ROM
--   t87 .. t89 x the lean   t90 both sides   t91 the gleam   t92 cloth, gold, board   t93 .. t95 all light added up
--   t95 .. t100 colour x gain + lift
--   t100 (C_E) s_ey, s_eu, s_ev      C_E + 4 = data_out

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture kinusaiga of program_top is

    constant C_T   : natural := 73;            -- the stage of d_t, d_gi, d_nl
    constant C_E   : natural := 100;           -- the engine's last stage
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

    -- how much is left of a line that is about to be dropped, 0 .. 7: g = the tones' width, 11 = just dropped, 18 = all there
    function f_thin(g : unsigned) return unsigned is
        variable w : unsigned(g'length - 1 downto 0);
        variable v : unsigned(4 downto 0);
    begin
        w := g;
        v := w(4 downto 0);
        if w(w'high downto 5) /= 0 or v >= 18 then
            return "111";
        elsif v < 11 then
            return "000";
        end if;
        v := v - 11;
        return v(2 downto 0);
    end function;

    type t_i16 is array (0 to 15) of natural;
    type t_i8  is array (0 to 7) of natural;
    type t_i32 is array (0 to 31) of natural;
    -- the sizes a stored Cb or Cr can have (units of 4), by its lower four bits; the fifth is the sign
    constant C_CH : t_i16 := (0, 4, 9, 15, 21, 26, 31, 37, 42, 47, 53, 58, 64, 69, 75, 79);
    -- half the shadow the cloth throws on the bare board, by pixels from its edge
    constant C_SH : t_i32 := (91, 77, 65, 55, 47, 40, 34, 28, 24, 20, 17, 15, 12, 10, 9, 7,
                              6, 5, 5, 4, 3, 3, 2, 2, 2, 1, 1, 1, 1, 1, 1, 1);
    -- the gleam's light by 3.5 x the padding's light - .28 (its square x .34)
    constant C_GL : t_i32 := (0, 0, 1, 1, 2, 3, 4, 5, 6, 8, 9, 11, 13, 15, 18, 20,
                              23, 26, 29, 32, 36, 39, 43, 47, 51, 55, 60, 64, 69, 74, 79, 84);
    -- the bare board is lighter under a lighter tone: what a tone adds to the dark there
    constant C_BT : t_i8 := (14, 12, 10, 8, 6, 4, 2, 0);
    -- a cloth is lighter toward its upper line: what sixteenths of the way up add to the dark (x 2 in the light)
    constant C_UP : t_i16 := (11, 10, 10, 9, 8, 7, 6, 6, 5, 4, 4, 3, 2, 1, 0, 0);
    -- S8: the cloth of each tone when they are dealt out of order
    constant C_DEAL : t_i8 := (0, 7, 1, 6, 2, 5, 3, 4);
    -- the 4 x 4 pattern that picks one of a damask's two colours
    constant C_BAY : t_i16 := (0, 8, 2, 10, 12, 4, 14, 6, 3, 11, 1, 9, 15, 7, 13, 5);

    -- the cloth of a tone: with fewer pieces they are spread over the kimono's eight
    function f_map(l : unsigned(2 downto 0); n : unsigned(3 downto 0)) return unsigned is
        variable r : unsigned(2 downto 0);
    begin
        r := l;
        case to_integer(n) is
            when 3      => if l = 1 then r := "011"; elsif l = 2 then r := "111"; end if;
            when 4      => if l = 1 then r := "011"; elsif l = 2 then r := "101"; elsif l = 3 then r := "111"; end if;
            when 5      => if l = 1 then r := "010"; elsif l = 2 then r := "011"; elsif l = 3 then r := "101"; elsif l = 4 then r := "111"; end if;
            when 6      => if l = 2 then r := "011"; elsif l = 3 then r := "100"; elsif l = 4 then r := "110"; elsif l = 5 then r := "111"; end if;
            when 7      => if l = 5 then r := "110"; elsif l = 6 then r := "111"; end if;
            when others => null;
        end case;
        return r;
    end function;

    -- whole texels -> the address in the print ROM: each print is stored as a small region that is mirrored across (MX) and / or
    -- down (MY), or whose every second row of periods stands half a period aside (BR). All sizes are powers of two
    function f_fold(pr : unsigned(2 downto 0); ui : unsigned(6 downto 0); vi : unsigned(6 downto 0)) return unsigned is
        variable u : unsigned(6 downto 0);
        variable v : unsigned(6 downto 0);
        variable a : unsigned(12 downto 0);
    begin
        u := ui;
        v := vi;
        case to_integer(pr) is
            when 0 =>                                                   -- waves: 32 x 16, MX, BR; at 4096
                u(5) := u(5) xor v(4);
                a := "1000" & v(3 downto 0) & (u(4 downto 0) xor (4 downto 0 => u(5)));
            when 1 =>                                                   -- hemp leaf: 32 x 16, MX, MY; at 4608
                a := "1001" & (v(3 downto 0) xor (3 downto 0 => v(4))) & (u(4 downto 0) xor (4 downto 0 => u(5)));
            when 2 =>                                                   -- seven treasures: 16 x 16, MX, MY; at 5632
                a := "10110" & (v(3 downto 0) xor (3 downto 0 => v(4))) & (u(3 downto 0) xor (3 downto 0 => u(4)));
            when 3 =>                                                   -- tortoiseshell: 32 x 16, MX, MY; at 5120
                a := "1010" & (v(3 downto 0) xor (3 downto 0 => v(4))) & (u(4 downto 0) xor (4 downto 0 => u(5)));
            when 4 =>                                                   -- arrow feathers: 32 x 8, MY, BR; at 5888
                u(4) := u(4) xor v(4);
                a := "10111" & (v(2 downto 0) xor (2 downto 0 => v(3))) & u(4 downto 0);
            when 5 =>                                                   -- cherry blossoms: 64 x 32, BR; at 0
                u(5) := u(5) xor v(5);
                a := "00" & v(4 downto 0) & u(5 downto 0);
            when 6 =>                                                   -- chrysanthemums: 64 x 32, MX, MY; at 2048
                a := "01" & (v(4 downto 0) xor (4 downto 0 => v(5))) & (u(5 downto 0) xor (5 downto 0 => u(6)));
            when others =>                                              -- rising steam: 16 x 16, MX, MY; at 6144
                a := "11000" & (v(3 downto 0) xor (3 downto 0 => v(4))) & (u(3 downto 0) xor (3 downto 0 => u(4)));
        end case;
        return a;
    end function;

    -- four steps of a 16-bit shift register with feedback
    function f_lfsr(x : std_logic_vector(15 downto 0)) return std_logic_vector is
        variable r : std_logic_vector(15 downto 0);
    begin
        r := x;
        for i in 0 to 3 loop
            r := r(14 downto 0) & (r(15) xor r(13) xor r(12) xor r(10));
        end loop;
        return r;
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_r32  is array (0 to 255)  of std_logic_vector(31 downto 0);
    type t_ring is array (0 to 1023) of std_logic_vector(11 downto 0);
    type t_pm   is array (0 to 511) of std_logic_vector(15 downto 0);

    signal r_rs  : t_r16  := (others => (others => '0'));   -- syncs alignment (13 spare bits)
    signal r_acc : t_r16  := (others => (others => '0'));   -- a cell row's running sums (2 spare bits)
    signal r_st  : t_r32  := (others => (others => '0'));   -- the two one-pole states down the screen (8 spare bits)
    signal r_rg  : t_ring := (others => (others => '0'));   -- four rows of finished cells
    signal r_cp  : t_r16  := (others => (others => '0'));   -- the top row once more, for the first lines of the next field (4 spare bits)

    type t_tx   is array (0 to 8191) of std_logic_vector(1 downto 0);
    signal r_sa  : t_r16  := (others => (others => '0'));   -- where a line starts across / down each cloth's print: bank, cloth
    signal r_sl  : t_r16  := (others => (others => '0'));
    signal r_ca  : t_r16  := (others => (others => '0'));   -- the step a pixel, across / down
    signal r_cl  : t_r16  := (others => (others => '0'));
    signal r_ck  : t_r16  := (   -- a cloth: its sheen under the lamp, and hexagon print / direction / print
        x"80A9", x"80BB", x"8020", x"8036", x"8042", x"8054", x"801D", x"804F", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        others => x"0000"
    );
    signal r_ed  : t_r16  := (   -- how things fall off from an edge: distance -> the padding's light, the groove's dark
        x"70C8", x"6FB6", x"6EA6", x"6D98", x"6C8B", x"6B80", x"6A76", x"696C", x"6864", x"675C", x"6755", x"664F", x"6549", x"6444", x"633F", x"623B",
        x"6237", x"6133", x"6030", x"5F2D", x"5E2A", x"5D28", x"5D26", x"5C23", x"5B22", x"5A20", x"5A1E", x"591D", x"581B", x"571A", x"5719", x"5618",
        x"5517", x"5416", x"5415", x"5314", x"5213", x"5212", x"5112", x"5011", x"5010", x"4F10", x"4E0F", x"4E0F", x"4D0E", x"4C0E", x"4C0D", x"4B0D",
        x"4A0D", x"4A0C", x"490C", x"480B", x"480B", x"470B", x"470A", x"460A", x"450A", x"4509", x"4409", x"4409", x"4309", x"4308", x"4208", x"4108",
        x"4108", x"4008", x"4007", x"3F07", x"3F07", x"3E07", x"3E07", x"3D06", x"3D06", x"3C06", x"3C06", x"3B06", x"3B06", x"3A05", x"3A05", x"3905",
        x"3905", x"3805", x"3805", x"3705", x"3704", x"3604", x"3604", x"3504", x"3504", x"3404", x"3404", x"3404", x"3303", x"3303", x"3203", x"3203",
        x"3103", x"3103", x"3103", x"3003", x"3003", x"2F03", x"2F03", x"2F03", x"2E02", x"2E02", x"2D02", x"2D02", x"2D02", x"2C02", x"2C02", x"2B02",
        x"2B02", x"2B02", x"2A02", x"2A02", x"2A02", x"2902", x"2902", x"2902", x"2801", x"2801", x"2801", x"2701", x"2701", x"2701", x"2601", x"2601",
        x"70C8", x"6C8B", x"6864", x"6549", x"6237", x"5E2A", x"5B22", x"581B", x"5517", x"5213", x"5010", x"4D0E", x"4A0D", x"480B", x"450A", x"4309",
        x"4108", x"3F07", x"3D06", x"3B06", x"3905", x"3704", x"3504", x"3303", x"3103", x"3003", x"2E02", x"2D02", x"2B02", x"2A02", x"2801", x"2701",
        x"2601", x"2401", x"2301", x"2201", x"2101", x"2000", x"1F00", x"1E00", x"1D00", x"1C00", x"1B00", x"1A00", x"1900", x"1800", x"1700", x"1600",
        x"1600", x"1500", x"1400", x"1400", x"1300", x"1200", x"1200", x"1100", x"1000", x"1000", x"0F00", x"0F00", x"0E00", x"0E00", x"0D00", x"0D00",
        x"0C00", x"0C00", x"0C00", x"0B00", x"0B00", x"0A00", x"0A00", x"0A00", x"0900", x"0900", x"0900", x"0800", x"0800", x"0800", x"0800", x"0700",
        x"0700", x"0700", x"0700", x"0600", x"0600", x"0600", x"0600", x"0500", x"0500", x"0500", x"0500", x"0500", x"0500", x"0400", x"0400", x"0400",
        x"0400", x"0400", x"0400", x"0300", x"0300", x"0300", x"0300", x"0300", x"0300", x"0300", x"0300", x"0300", x"0200", x"0200", x"0200", x"0200",
        x"0200", x"0200", x"0200", x"0200", x"0200", x"0200", x"0200", x"0200", x"0100", x"0100", x"0100", x"0100", x"0100", x"0100", x"0100", x"0100"
    );
    signal r_col : t_r16  := (   -- the colours: cloth x 4 + ground / motif / detail / gold, 32 the board (Y 6 bits, Cb 5, Cr 5)
        x"1471", x"40F3", x"DC51", x"C366", x"2043", x"4067", x"D024", x"C366", x"2C13", x"5A17", x"DE82", x"C366", x"428B", x"72ED", x"E683", x"C366",
        x"5098", x"809A", x"EE41", x"C366", x"7F46", x"BB66", x"3A68", x"C366", x"9A28", x"CA25", x"3E29", x"C366", x"DA62", x"F641", x"568B", x"C366",
        x"E641", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        -- <<< page 3 of the processor's program
        x"009B",  -- 1088 tuck   ld   h5+3
        x"31CB",  -- 1089        sub  c19642
        x"D448",  -- 1090        jn   cv1
        x"01A2",  -- 1091        ld   nk
        x"41C3",  -- 1092        mul  c1024
        x"81A8",  -- 1093        st   cvg
        x"01C2",  -- 1094        ld   c1023
        x"C452",  -- 1095        jmp  cv2
        x"009B",  -- 1096 cv1    ld   h5+3
        x"41C7",  -- 1097        mul  c3176
        x"11BA",  -- 1098        add  c72
        x"80BC",  -- 1099        st   t                   ; 1024 = a whole piece
        x"01A2",  -- 1100        ld   nk
        x"40BC",  -- 1101        mul  t
        x"31A8",  -- 1102        sub  cvg
        x"5004",  -- 1103        shr  2
        x"11A8",  -- 1104        add  cvg
        x"81A8",  -- 1105        st   cvg
        x"8224",  -- 1106 cv2    st   >cv
        x"009B",  -- 1107        ld   h5+3
        x"31C9",  -- 1108        sub  c16368
        x"E457",  -- 1109        jp   lo1
        x"00BF",  -- 1110        ld   zero
        x"80BC",  -- 1111 lo1    st   t                   ; q 0 .. 16368; w = 2 q + 2 q q, 65472 = 2
        x"10BC",  -- 1112        add  t
        x"80BD",  -- 1113        st   q
        x"40BC",  -- 1114        mul  t
        x"80BC",  -- 1115        st   t
        x"10BC",  -- 1116        add  t
        x"80BC",  -- 1117        st   t
        x"10BC",  -- 1118        add  t
        x"10BD",  -- 1119        add  q
        x"81A9",  -- 1120        st   lw
        x"41CD",  -- 1121        mul  c27520
        x"11CA",  -- 1122        add  c16717
        x"81AA",  -- 1123        st   xa                  ; the padding's light at the edge, x 256
        x"01A9",  -- 1124        ld   lw
        x"41BD",  -- 1125        mul  c393
        x"11CF",  -- 1126        add  c32321
        x"81AB",  -- 1127        st   rx                  ; exp(-1/4R), 32768 = 1: it reaches R = 18 .. 47 pixels
        x"01A9",  -- 1128        ld   lw
        x"E46D",  -- 1129        jp   ejob
        x"41BC",  -- 1130        mul  c153
        x"11D0",  -- 1131        add  c32441
        x"81AB",  -- 1132        st   rx
        x"01AC",  -- 1133 ejob   ld   ea
        x"31C4",  -- 1134        sub  c2049
        x"D47E",  -- 1135        jn   ez0
        x"31BB",  -- 1136        sub  c127
        x"D48F",  -- 1137        jn   ego
        x"30C0",  -- 1138        sub  one
        x"E48F",  -- 1139        jp   ego
        x"01AB",  -- 1140        ld   rx
        x"11AB",  -- 1141        add  rx
        x"41AB",  -- 1142        mul  rx
        x"80BC",  -- 1143        st   t
        x"10BC",  -- 1144        add  t
        x"40BC",  -- 1145        mul  t
        x"81AD",  -- 1146        st   erx
        x"01CC",  -- 1147        ld   c21214
        x"81AE",  -- 1148        st   ern
        x"C482",  -- 1149        jmp  ez2
        x"01AB",  -- 1150 ez0    ld   rx
        x"81AD",  -- 1151        st   erx
        x"01CE",  -- 1152        ld   c29393
        x"81AE",  -- 1153        st   ern
        x"01AD",  -- 1154 ez2    ld   erx                 ; the wide groove falls off three times as fast as the padding
        x"11AD",  -- 1155        add  erx
        x"41AD",  -- 1156        mul  erx
        x"80BC",  -- 1157        st   t
        x"10BC",  -- 1158        add  t
        x"41AD",  -- 1159        mul  erx
        x"81AF",  -- 1160        st   erw
        x"01AA",  -- 1161        ld   xa
        x"81B0",  -- 1162        st   ev
        x"01D2",  -- 1163        ld   c40704
        x"81B1",  -- 1164        st   ecn
        x"01D1",  -- 1165        ld   c10496
        x"81B2",  -- 1166        st   ecw
        x"01AC",  -- 1167 ego    ld   ea
        x"8244",  -- 1168        st   >ta
        x"020A",  -- 1169        ld   <cls
        x"8310",  -- 1170        st   >x
        x"0D9C",  -- 1171        ld   ne[x]
        x"80BB",  -- 1172 eg1    st   xv
        x"01B1",  -- 1173        ld   ecn
        x"11B2",  -- 1174        add  ecw
        x"8241",  -- 1175        st   >tl
        x"01B0",  -- 1176        ld   ev
        x"8242",  -- 1177        st   >tw
        x"41AD",  -- 1178        mul  erx
        x"80BC",  -- 1179        st   t
        x"10BC",  -- 1180        add  t
        x"81B0",  -- 1181        st   ev
        x"01B1",  -- 1182        ld   ecn
        x"41AE",  -- 1183        mul  ern
        x"80BC",  -- 1184        st   t
        x"10BC",  -- 1185        add  t
        x"81B1",  -- 1186        st   ecn
        x"01B2",  -- 1187        ld   ecw
        x"41AF",  -- 1188        mul  erw
        x"80BC",  -- 1189        st   t
        x"10BC",  -- 1190        add  t
        x"81B2",  -- 1191        st   ecw
        x"00BB",  -- 1192        ld   xv
        x"30C0",  -- 1193        sub  one
        x"E494",  -- 1194        jp   eg1
        x"01AC",  -- 1195        ld   ea
        x"1D9C",  -- 1196        add  ne[x]
        x"10C0",  -- 1197        add  one
        x"81AC",  -- 1198        st   ea
        x"31C5",  -- 1199        sub  c2304
        x"D381",  -- 1200        jn   sjob
        x"00C6",  -- 1201        ld   c2048
        x"81AC",  -- 1202        st   ea
        x"C381",  -- 1203        jmp  sjob
        others => x"0000"
        -- >>> page 3
    );
    -- the curve of light: step, cloth / gold -> gain, lift
    signal r_go  : t_r16  := (
        x"1600", x"1900", x"1C00", x"1F00", x"2200", x"2500", x"2800", x"2C00", x"2F00", x"3200", x"3500", x"3800", x"3B00", x"3E00", x"4100", x"4400",
        x"4700", x"4A00", x"4E00", x"5100", x"5400", x"5700", x"5A00", x"5D00", x"6000", x"6300", x"6600", x"6900", x"6C00", x"6F00", x"7300", x"7600",
        x"7900", x"7C00", x"7F00", x"8200", x"8500", x"8800", x"8B00", x"8D00", x"9000", x"9200", x"9400", x"9600", x"9800", x"9A00", x"9C00", x"9F00",
        x"A100", x"A300", x"A500", x"A700", x"A900", x"AC00", x"AE00", x"B000", x"B200", x"B400", x"B600", x"B800", x"BB00", x"BD00", x"BF00", x"C100",
        x"C300", x"C500", x"C800", x"CA00", x"CC00", x"CE00", x"D000", x"D200", x"D500", x"D700", x"D900", x"DB00", x"DD00", x"DF00", x"E100", x"E400",
        x"E600", x"E800", x"EA00", x"EC00", x"EE00", x"F100", x"F300", x"F500", x"F700", x"F900", x"FB00", x"FE00", x"FF01", x"FE02", x"FD04", x"FB06",
        x"FA07", x"F909", x"F80B", x"F70D", x"F60E", x"F510", x"F412", x"F313", x"F215", x"F117", x"F019", x"EF1A", x"EE1C", x"EC1E", x"EB1F", x"EA21",
        x"E923", x"E825", x"E726", x"E628", x"E52A", x"E42B", x"E32D", x"E22F", x"E131", x"E032", x"DF34", x"DE36", x"DC37", x"DB39", x"DA3B", x"D93D",
        x"1A00", x"1B00", x"1D00", x"1E00", x"2000", x"2100", x"2200", x"2400", x"2500", x"2700", x"2800", x"2A00", x"2B00", x"2D00", x"2E00", x"3000",
        x"3100", x"3200", x"3400", x"3500", x"3700", x"3800", x"3A00", x"3B00", x"3D00", x"3E00", x"4000", x"4100", x"4300", x"4400", x"4500", x"4700",
        x"4800", x"4A00", x"4B00", x"4D00", x"4E00", x"5000", x"5100", x"5300", x"5400", x"5600", x"5700", x"5800", x"5A00", x"5B00", x"5D00", x"5E00",
        x"6000", x"6100", x"6300", x"6500", x"6800", x"6C00", x"6F00", x"7300", x"7600", x"7A00", x"7D00", x"8000", x"8400", x"8700", x"8B00", x"8E00",
        x"9200", x"9500", x"9900", x"9C00", x"A000", x"A300", x"A700", x"AA00", x"AE00", x"B100", x"B400", x"B800", x"BB00", x"BF00", x"C200", x"C600",
        x"C900", x"CD00", x"D000", x"D400", x"D700", x"DB00", x"DE00", x"E200", x"E500", x"E800", x"EC00", x"EF00", x"F300", x"F600", x"FA00", x"FD00",
        x"FB04", x"F30C", x"EB13", x"E31B", x"DB23", x"D32A", x"CB32", x"C33A", x"BB41", x"B349", x"AB51", x"A358", x"9B60", x"9368", x"8B6F", x"8377",
        x"7C7F", x"7487", x"6C8E", x"6496", x"5C9E", x"54A5", x"4CAD", x"44B5", x"3CBC", x"34C4", x"2CCC", x"24D3", x"1CDB", x"14E3", x"0CEA", x"04F2"
    );
    -- the eight prints, 2 bits a texel: 0 ground, 1 motif, 2 detail, 3 gold thread (.kinusaiga_work/tiles.py)
    signal r_tx  : t_tx   := (
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "10", "10", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01",
        "01", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "00", "00", "00", "00", "00", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "10", "10", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01",
        "01", "01", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "00", "00", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "10", "10", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01",
        "01", "01", "01", "00", "00", "00", "01", "01", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "11", "01", "11", "01",
        "01", "01", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "11", "11", "11",
        "01", "01", "01", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "10", "10", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "11", "01", "11", "01",
        "01", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "10", "10", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01",
        "01", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "11", "01", "01", "01", "01", "11", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01",
        "01", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "11", "11", "01", "01", "11", "11", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "00", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "00",
        "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "10", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "10", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "00", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "11", "11", "11", "11", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "11", "01", "01", "11", "11", "01", "01", "11", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "11", "11", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "10", "10", "00", "00", "00",
        "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "11", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "10", "10", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "11", "11", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "10", "10", "00", "00", "00",
        "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "10", "10", "00", "00", "00",
        "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "11", "11", "01", "11", "11", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "11", "11", "11", "11", "11", "11", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "00",
        "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "11", "01", "01", "01", "11", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "00", "00", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01",
        "01", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "00", "00", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01",
        "01", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "10", "10", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "11", "01",
        "01", "01", "01", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "01", "00", "00", "00", "00", "00", "10", "10", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "11", "11", "01",
        "01", "01", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "11", "11", "01",
        "01", "01", "01", "00", "00", "00", "00", "00", "01", "00", "00", "01", "01", "01", "01", "00", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "10", "10", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "11",
        "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "10", "10", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01",
        "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01",
        "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "10", "10", "00", "00", "00",
        "11", "11", "10", "10", "10", "10", "11", "11", "11", "11", "11", "11", "11", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "11", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "10", "10", "11", "11", "10", "10", "00", "00", "00", "00",
        "11", "11", "10", "10", "10", "01", "01", "01", "11", "11", "11", "01", "01", "01", "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "10", "10", "11", "11", "10", "10", "00", "00", "00", "00",
        "10", "10", "10", "10", "10", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "10", "10", "10", "10", "10", "10",
        "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "10", "10", "11", "11", "10", "10", "00", "00", "00", "00",
        "10", "10", "10", "10", "01", "01", "01", "11", "11", "11", "01", "01", "01", "11", "11", "11", "11", "11", "11", "11", "11", "01", "01", "01", "01", "01", "11", "10", "10", "10", "10", "10",
        "10", "10", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "10", "10", "11", "11", "10", "10", "00", "00", "00", "00",
        "10", "10", "10", "01", "11", "01", "01", "11", "01", "11", "11", "11", "11", "11", "01", "01", "01", "01", "01", "11", "11", "11", "11", "11", "11", "11", "11", "10", "10", "10", "10", "10",
        "10", "10", "10", "10", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "10", "10", "11", "11", "10", "10", "00", "00", "00", "00",
        "10", "01", "11", "01", "01", "11", "11", "11", "11", "11", "01", "01", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "10", "10", "10", "10",
        "10", "10", "10", "10", "10", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "10", "11", "11", "10", "00", "00", "00", "00", "00",
        "11", "01", "11", "01", "01", "11", "11", "01", "11", "11", "11", "01", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "11", "11", "11",
        "11", "11", "10", "10", "10", "10", "10", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "10", "11", "11", "10", "00", "00", "00", "00", "00",
        "11", "01", "11", "11", "11", "11", "01", "11", "01", "01", "11", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "10", "10", "10", "10", "10", "10",
        "11", "11", "11", "11", "11", "11", "11", "11", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "00", "00", "00", "00", "00", "00",
        "11", "11", "11", "11", "01", "11", "11", "01", "11", "01", "01", "11", "11", "11", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "10", "10", "10", "10", "10", "10", "10", "10",
        "10", "10", "10", "10", "10", "10", "10", "11", "11", "11", "11", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "11", "11", "11", "11", "11", "11", "11", "01", "01", "11", "11", "11", "01", "11", "11", "01", "01", "01", "01", "01", "01", "11", "00", "00", "10", "10", "10", "10", "10", "10", "10", "10",
        "10", "10", "10", "10", "10", "10", "10", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "11", "11", "11", "01", "11", "01", "11", "11", "01", "11", "11", "01", "01", "01", "11", "11", "11", "01", "01", "01", "01", "01", "11", "00", "00", "00", "00", "10", "10", "10", "10", "10",
        "10", "10", "10", "10", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "11", "01", "11", "01", "11", "01", "01", "11", "11", "11", "01", "01", "01", "01", "01", "01", "11", "11", "01", "01", "01", "01", "11", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "11", "11", "00", "00",
        "11", "01", "11", "01", "11", "11", "11", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "01", "01", "11", "11", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "11", "11", "01", "11", "11", "00",
        "11", "01", "11", "11", "11", "11", "11", "01", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "01", "11", "11", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "01", "11", "11", "01", "01", "01", "11",
        "11", "11", "11", "11", "01", "01", "01", "01", "01", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "01", "01", "01", "11", "01", "01", "01", "01",
        "01", "01", "11", "11", "01", "01", "01", "01", "01", "01", "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "00", "00", "11", "01", "01", "01", "11", "01", "01", "01", "01",
        "01", "01", "01", "11", "01", "01", "01", "01", "01", "01", "11", "11", "01", "01", "01", "01", "11", "11", "11", "11", "11", "11", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "11", "01", "11", "11", "11", "01", "01", "01", "11", "11", "01", "01", "01",
        "01", "01", "01", "11", "01", "01", "01", "01", "01", "01", "01", "11", "11", "01", "01", "01", "11", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "01", "01", "01",
        "01", "01", "01", "11", "01", "01", "01", "01", "01", "01", "01", "01", "11", "01", "01", "01", "11", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "11", "01", "01", "01",
        "01", "01", "01", "11", "11", "01", "01", "01", "01", "01", "01", "01", "11", "11", "01", "01", "11", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "01", "11", "11", "11", "01", "01", "01", "01", "01", "01", "01", "11", "01", "01", "01",
        "01", "01", "01", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "01", "11", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "01", "01", "01", "11", "11", "11", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11",
        "01", "01", "01", "01", "11", "01", "01", "01", "11", "11", "01", "01", "01", "01", "11", "11", "11", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "10", "10", "10",
        "10", "10", "10", "10", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "01", "01", "01", "11", "11", "11", "01", "01", "01", "11", "11", "11", "11", "11", "11",
        "01", "01", "01", "01", "11", "01", "01", "01", "11", "00", "11", "11", "11", "11", "11", "11", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "10", "10", "10", "10", "10", "10",
        "10", "10", "10", "10", "10", "10", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "11", "01", "01", "01", "01", "11", "11", "11", "01", "11", "11", "01", "01", "11", "01", "11",
        "11", "01", "01", "01", "11", "01", "01", "01", "11", "00", "00", "00", "11", "11", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "11", "11", "11", "10", "10", "10",
        "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "00", "00", "00", "11", "11", "11", "11", "01", "01", "01", "01", "01", "11", "11", "11", "11", "11", "11", "01", "11", "01", "11",
        "00", "11", "01", "01", "11", "11", "01", "11", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "10", "10", "11", "11", "11", "11",
        "11", "11", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "01", "11", "01", "11", "11", "11",
        "00", "11", "11", "01", "11", "11", "11", "11", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "10", "10", "10", "10", "10",
        "10", "11", "11", "11", "11", "11", "11", "10", "10", "10", "10", "10", "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "11", "01", "11", "01", "11", "11",
        "00", "00", "11", "11", "11", "11", "11", "11", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "10", "10", "10", "10",
        "10", "10", "10", "10", "10", "10", "11", "11", "11", "11", "11", "11", "11", "11", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "01", "11", "11", "11", "11", "11", "01", "11",
        "00", "00", "00", "00", "10", "10", "11", "11", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "10", "10",
        "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "11", "11", "11", "11", "11", "11", "11", "01", "01", "01", "11", "01", "11", "11", "01", "11", "11", "01", "11", "01", "11",
        "00", "00", "00", "00", "10", "10", "11", "11", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "11", "01", "01", "01", "01", "11", "11", "11", "11", "11", "11", "01", "01", "01", "11", "11", "01", "01", "10", "10", "10",
        "00", "00", "00", "00", "10", "10", "11", "11", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "10", "10", "10", "10", "10", "10", "10", "10", "10", "11", "11", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "11", "01", "11", "11", "10", "10", "10", "10",
        "00", "00", "00", "00", "10", "10", "11", "11", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "01", "01", "01", "01", "01", "01", "01", "11", "11", "01", "01", "11", "11", "01", "01", "10", "10", "10", "11",
        "00", "00", "00", "00", "10", "10", "11", "11", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "11", "11", "11", "11", "10", "10", "11", "11",
        "11", "11", "11", "11", "11", "11", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01",
        "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01",
        "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "01", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01",
        "01", "01", "01", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01",
        "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "11", "11", "11", "11", "11", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01",
        "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "11", "11", "11", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00",
        "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00",
        "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "11", "11", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00",
        "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "11", "11", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00",
        "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "11", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "11", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "11", "00", "00", "00", "00", "10", "10", "10",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "00", "00", "00", "10", "10", "10", "10",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "00", "10", "10", "10", "10", "10",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "10", "10", "10", "10", "10",
        "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "10", "10", "10", "10", "10",
        "10", "10", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "01",
        "10", "11", "11", "11", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "01",
        "11", "11", "11", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "00", "00", "00", "00", "00", "00", "00", "01",
        "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "00", "00", "00", "00", "00", "00", "01",
        "01", "01", "01", "01", "00", "00", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "00", "00", "00", "00", "00", "01",
        "01", "00", "01", "01", "01", "00", "00", "00", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "00", "00", "00", "00", "00", "01",
        "01", "00", "00", "01", "01", "01", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "00", "00", "00", "00", "01",
        "01", "00", "00", "00", "01", "01", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "00", "00", "00", "01",
        "01", "00", "00", "00", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "01", "01", "00", "00", "00", "01",
        "01", "00", "00", "00", "00", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "01", "01", "01", "00", "00", "01",
        "01", "00", "00", "00", "00", "00", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "00", "00", "00", "01", "01", "01", "00", "01",
        "01", "00", "00", "00", "00", "00", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "00", "00", "01", "01", "01", "01",
        "01", "00", "00", "00", "00", "00", "00", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11",
        "01", "00", "00", "00", "00", "00", "00", "00", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "11", "11", "11",
        "01", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "11", "11", "11", "10",
        "01", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "10", "10",
        "10", "10", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "01", "01", "00", "00", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11",
        "10", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "01", "01", "00", "00", "00", "11", "11", "11", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "00", "00", "11", "11", "11", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "00", "00", "11", "11", "11", "11", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01",
        "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "00", "00", "00", "11", "11", "11", "00", "00", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01",
        "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "00", "00", "11", "11", "11", "00", "00", "00", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00",
        "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "00", "00", "11", "11", "11", "11", "00", "00", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "00", "00", "00", "11", "11", "11", "00", "00", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "00", "00", "11", "11", "11", "00", "00", "00", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "00", "00", "11", "11", "11", "11", "00", "00", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01",
        "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "00", "00", "00", "11", "11", "11", "00", "00", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01",
        "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "11", "11", "11", "00", "00", "00", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01",
        "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "11", "11", "11", "11", "00", "00", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "11", "00", "00", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "11", "00", "00", "00", "01", "01", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "10",
        "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "00", "00", "01", "01", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "10", "10",
        "10", "10", "10", "00", "00", "00", "00", "00", "11", "11", "11", "01", "01", "01", "01", "01", "10", "10", "00", "00", "00", "00", "00", "00", "11", "11", "11", "01", "01", "01", "01", "01",
        "10", "00", "00", "00", "00", "00", "00", "00", "11", "11", "11", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "11", "01", "01", "01", "01", "01",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "01", "01", "01", "01", "01",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "11", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "11", "01", "01", "01", "01",
        "11", "11", "11", "11", "00", "00", "00", "00", "00", "00", "11", "11", "01", "01", "01", "01", "11", "11", "11", "11", "11", "11", "11", "11", "00", "00", "11", "11", "11", "01", "01", "01",
        "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "11", "11", "11", "11", "01", "01",
        "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "10", "11", "01",
        "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "11", "11",
        "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11", "11",
        "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01", "01",
        "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01", "01",
        "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01", "01",
        "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01", "01",
        "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01", "01",
        "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "01", "01",
        "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10", "10",
        "11", "10", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "01", "01", "10", "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "01", "01",
        "10", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "11", "01", "01", "10", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "01", "01", "01",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "11", "01", "01", "01", "01",
        "00", "00", "00", "00", "00", "00", "00", "00", "11", "11", "11", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "00", "00", "11", "11", "11", "01", "01", "01", "01", "01", "01",
        "00", "00", "00", "00", "00", "00", "11", "11", "11", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "00", "11", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01",
        "00", "00", "00", "00", "11", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "00", "00", "00", "00", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01",
        "00", "00", "00", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "01", "10", "00", "00", "11", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "10", "10",
        "00", "00", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "01", "10", "10", "10", "00", "00", "11", "11", "01", "01", "01", "01", "01", "01", "01", "01", "10", "10", "10", "11",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00",
        "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00", "00"
    );


    -- the constant ROM: 0 .. 16 sines of -75 .. 165 degrees in steps of 15, 17 .. 216 the kimonos' colours (kimono x 25 + cloth x 3 +
    -- ground / motif / detail, 24 the gold), 217 .. 248 their cloths (a byte each), 256 .. 511 the second page of the program
    signal r_cr : t_pm := (
        x"845E", x"9127", x"A57E", x"C001", x"DEDF", x"0000", x"2121", x"3FFF", x"5A82", x"6ED9", x"7BA2", x"7FFF", x"7BA2", x"6ED9", x"5A82", x"3FFF",
        x"2121", x"1471", x"40F3", x"DC51", x"2043", x"4067", x"D024", x"2C13", x"5A17", x"DE82", x"428B", x"72ED", x"E683", x"5098", x"809A", x"EE41",
        x"7F46", x"BB66", x"3A68", x"9A28", x"CA25", x"3E29", x"DA62", x"F641", x"568B", x"C366", x"1C44", x"4069", x"DC04", x"3E2C", x"6A6F", x"F262",
        x"48D7", x"811B", x"FC00", x"6C0D", x"AA2A", x"F2A2", x"747B", x"B45A", x"420B", x"976B", x"C767", x"3E6C", x"C206", x"EA03", x"5A2D", x"EE41",
        x"FC00", x"6A2E", x"D366", x"1461", x"34E2", x"CC62", x"2E70", x"5ED0", x"E2A2", x"2C46", x"5868", x"E023", x"3C54", x"7057", x"EE40", x"6305",
        x"9B46", x"2063", x"60C3", x"A4A3", x"EE82", x"AEE3", x"DEC2", x"2C46", x"D821", x"F801", x"4D03", x"C744", x"0C51", x"24B3", x"BCB3", x"1C92",
        x"3D14", x"E451", x"28D4", x"5535", x"FC00", x"3914", x"6936", x"F031", x"5136", x"8916", x"1492", x"80F5", x"B8B4", x"1CB2", x"BC93", x"E851",
        x"3114", x"EC31", x"FC00", x"3D34", x"E830", x"1222", x"2E66", x"CEC4", x"2665", x"4ACA", x"E2C4", x"3290", x"6B00", x"EAC2", x"4AAC", x"7B0D",
        x"EE82", x"52C5", x"8327", x"1A43", x"876B", x"B789", x"3289", x"B387", x"DB44", x"42AA", x"E2A2", x"F641", x"5EEC", x"C387", x"0400", x"1C00",
        x"D6A2", x"0E22", x"2245", x"C325", x"2267", x"428C", x"DEC3", x"1800", x"3800", x"62CF", x"46AD", x"6ACF", x"EE82", x"6B04", x"A765", x"0E23",
        x"D241", x"F221", x"428B", x"EE21", x"FC00", x"1000", x"CF86", x"2E33", x"5E76", x"EE80", x"50B5", x"90D7", x"FC00", x"4846", x"7C48", x"EC02",
        x"7E96", x"BAB5", x"F681", x"8A0A", x"BE28", x"F641", x"B496", x"DC54", x"720B", x"CF44", x"EAE3", x"6A96", x"EE02", x"FC00", x"822B", x"DB23",
        x"0400", x"1810", x"B030", x"1410", x"3010", x"D830", x"2410", x"4C31", x"EC10", x"4031", x"6C31", x"FC00", x"3E8C", x"62CE", x"F242", x"7C31",
        x"AC31", x"1010", x"B831", x"E031", x"3E8C", x"EC10", x"FC00", x"1810", x"F030", x"A9BB", x"2036", x"4254", x"1D4F", x"3526", x"402A", x"0F3C",
        x"D399", x"AB4E", x"3217", x"B920", x"0445", x"28B9", x"A342", x"5417", x"354E", x"3618", x"C12A", x"CB27", x"3C15", x"AB38", x"16C9", x"2442",
        x"370D", x"B118", x"452F", x"0E3A", x"D31C", x"A93E", x"184F", x"3293", x"5425", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        -- <<< page 1 of the processor's program
        x"00AC",  -- 768 kin    ld   s
        x"8284",  -- 769        st   >lx
        x"00BF",  -- 770        ld   zero
        x"30AD",  -- 771        sub  s+1
        x"8282",  -- 772        st   >ly
        x"0094",  -- 773        ld   h
        x"416F",  -- 774        mul  c12
        x"8248",  -- 775        st   >x8
        x"0CF8",  -- 776        ld   n4k[x]
        x"81A2",  -- 777        st   nk
        x"5018",  -- 778        shr  12
        x"8228",  -- 779        st   >nr
        x"0D00",  -- 780        ld   rnt[x]
        x"80BC",  -- 781        st   t
        x"020A",  -- 782        ld   <cls
        x"8310",  -- 783        st   >x
        x"00BC",  -- 784        ld   t
        x"4D94",  -- 785        mul  sx[x]
        x"8212",  -- 786        st   >rn
        x"0097",  -- 787        ld   h+3
        x"4177",  -- 788        mul  c16
        x"81A0",  -- 789        st   ks
        x"0096",  -- 790        ld   h+2
        x"501A",  -- 791        shr  13
        x"8310",  -- 792        st   >x
        x"0096",  -- 793        ld   h+2
        x"1096",  -- 794        add  h+2
        x"4D8C",  -- 795        mul  psl[x]
        x"80BC",  -- 796        st   t
        x"10BC",  -- 797        add  t
        x"1D90",  -- 798        add  pic[x]
        x"81A3",  -- 799        st   f
        x"020A",  -- 800        ld   <cls
        x"8248",  -- 801        st   >x8
        x"0D50",  -- 802        ld   fm[x]
        x"31A3",  -- 803        sub  f
        x"E327",  -- 804        jp   pit
        x"0D50",  -- 805        ld   fm[x]
        x"81A3",  -- 806        st   f
        x"0D48",  -- 807 pit    ld   dyt[x]              ; fy = f x a line's height, 2048 = 1
        x"1D48",  -- 808        add  dyt[x]
        x"41A3",  -- 809        mul  f
        x"81A6",  -- 810        st   fy
        x"01A3",  -- 811        ld   f
        x"11A3",  -- 812        add  f
        x"81A4",  -- 813        st   f2
        x"020A",  -- 814        ld   <cls
        x"8310",  -- 815        st   >x
        x"01A4",  -- 816        ld   f2                  ; fx = f x a pixel's width, 16384 = 1
        x"4D94",  -- 817        mul  sx[x]
        x"80BC",  -- 818        st   t
        x"10BC",  -- 819        add  t
        x"81A5",  -- 820        st   fx
        x"020A",  -- 821        ld   <cls                ; S10: every cloth slides along its own direction (fd = f x sixtieths a field, or 0)
        x"E33E",  -- 822        jp   dr3
        x"020B",  -- 823        ld   <ft
        x"30C1",  -- 824        sub  two
        x"D33C",  -- 825        jn   dr2
        x"01A4",  -- 826        ld   f2
        x"C33F",  -- 827        jmp  dr4
        x"01A3",  -- 828 dr2    ld   f
        x"C33F",  -- 829        jmp  dr4
        x"00BF",  -- 830 dr3    ld   zero
        x"81A7",  -- 831 dr4    st   fd
        x"00C5",  -- 832        ld   c512
        x"8244",  -- 833        st   >ta
        x"8248",  -- 834        st   >x8
        x"01B9",  -- 835        ld   c7
        x"80BB",  -- 836 clp    st   xv
        x"0CF0",  -- 837        ld   inf[x]              ; the print goes with the step across
        x"8241",  -- 838        st   >tl
        x"01A6",  -- 839        ld   fy
        x"4CD8",  -- 840        mul  sn[x]
        x"5002",  -- 841        shr  1
        x"8D20",  -- 842        st   ia[x]
        x"01A6",  -- 843        ld   fy
        x"4CE0",  -- 844        mul  csa[x]
        x"5002",  -- 845        shr  1
        x"8D28",  -- 846        st   il[x]
        x"01A7",  -- 847        ld   fd
        x"4D18",  -- 848        mul  rt[x]
        x"1D40",  -- 849        add  dr[x]
        x"8D40",  -- 850        st   dr[x]
        x"3D20",  -- 851        sub  ia[x]
        x"8D30",  -- 852        st   sa[x]
        x"00BF",  -- 853        ld   zero
        x"3D28",  -- 854        sub  il[x]
        x"8D38",  -- 855        st   sl[x]
        x"0CD0",  -- 856        ld   ca2[x]
        x"41A5",  -- 857        mul  fx
        x"8242",  -- 858        st   >tw
        x"01A5",  -- 859        ld   fx
        x"11A5",  -- 860        add  fx
        x"4CE8",  -- 861        mul  nsa[x]
        x"8242",  -- 862        st   >tw
        x"00BB",  -- 863        ld   xv
        x"30C0",  -- 864        sub  one
        x"E344",  -- 865        jp   clp
        x"00AC",  -- 866        ld   s
        x"30CA",  -- 867        sub  c8000
        x"80BD",  -- 868        st   q
        x"01B9",  -- 869        ld   c7
        x"80BB",  -- 870 shl    st   xv
        x"8248",  -- 871        st   >x8
        x"11C3",  -- 872        add  c1024
        x"8244",  -- 873        st   >ta
        x"00BD",  -- 874        ld   q
        x"4CD8",  -- 875        mul  sn[x]
        x"80BC",  -- 876        st   t
        x"10BC",  -- 877        add  t
        x"3CD8",  -- 878        sub  sn[x]
        x"80BC",  -- 879        st   t
        x"0CD0",  -- 880        ld   ca2[x]
        x"40AD",  -- 881        mul  s+1
        x"10BC",  -- 882        add  t
        x"E377",  -- 883        jp   sh1
        x"80BC",  -- 884        st   t
        x"00BF",  -- 885        ld   zero
        x"30BC",  -- 886        sub  t
        x"80BC",  -- 887 sh1    st   t
        x"10BC",  -- 888        add  t
        x"40BC",  -- 889        mul  t
        x"80BC",  -- 890        st   t
        x"10BC",  -- 891        add  t
        x"8242",  -- 892        st   >tw
        x"00BB",  -- 893        ld   xv
        x"30C0",  -- 894        sub  one
        x"E366",  -- 895        jp   shl
        x"C440",  -- 896        jmp  tuck
        x"01A1",  -- 897 sjob   ld   kq
        x"10C0",  -- 898        add  one
        x"81A1",  -- 899        st   kq
        x"3167",  -- 900        sub  c8
        x"D387",  -- 901        jn   sj1
        x"81A1",  -- 902        st   kq
        x"01A0",  -- 903 sj1    ld   ks
        x"8248",  -- 904        st   >x8
        x"01A1",  -- 905        ld   kq
        x"5002",  -- 906        shr  1
        x"1D10",  -- 907        add  i4[x]
        x"8230",  -- 908        st   >ra
        x"01A1",  -- 909        ld   kq
        x"8248",  -- 910        st   >x8
        x"060E",  -- 911        ld   <ci[b]              ; hexagon print, direction (4 bits), print (3 bits)
        x"8CF0",  -- 912        st   inf[x]
        x"E393",  -- 913        jp   sj2
        x"30CA",  -- 914        sub  c8000
        x"5016",  -- 915 sj2    shr  11
        x"80BC",  -- 916        st   t
        x"8230",  -- 917        st   >ra
        x"020D",  -- 918        ld   <cw
        x"8CD8",  -- 919        st   sn[x]
        x"80BD",  -- 920        st   q
        x"00BC",  -- 921        ld   t
        x"115F",  -- 922        add  c6
        x"8230",  -- 923        st   >ra
        x"020D",  -- 924        ld   <cw
        x"8CE0",  -- 925        st   csa[x]
        x"80BC",  -- 926        st   t
        x"10BC",  -- 927        add  t
        x"8CD0",  -- 928        st   ca2[x]
        x"00BF",  -- 929        ld   zero
        x"30BD",  -- 930        sub  q
        x"8CE8",  -- 931        st   nsa[x]
        x"0CF0",  -- 932        ld   inf[x]
        x"E3AF",  -- 933        jp   sj3                 ; the hexagon prints: a texel is 1.155 longer down than across
        x"01D3",  -- 934        ld   casp
        x"40BC",  -- 935        mul  t
        x"8CE0",  -- 936        st   csa[x]
        x"01D3",  -- 937        ld   casp
        x"40BD",  -- 938        mul  q
        x"80BC",  -- 939        st   t
        x"00BF",  -- 940        ld   zero
        x"30BC",  -- 941        sub  t
        x"8CE8",  -- 942        st   nsa[x]
        x"01A1",  -- 943 sj3    ld   kq
        x"80BC",  -- 944        st   t
        x"10BC",  -- 945        add  t
        x"80BC",  -- 946        st   t
        x"10BC",  -- 947        add  t
        x"11C6",  -- 948        add  c2560
        x"8244",  -- 949        st   >ta
        x"01A0",  -- 950        ld   ks
        x"8248",  -- 951        st   >x8
        x"0D08",  -- 952        ld   k25[x]
        x"80BC",  -- 953        st   t
        x"11A1",  -- 954        add  kq
        x"11A1",  -- 955        add  kq
        x"11A1",  -- 956        add  kq
        x"8230",  -- 957        st   >ra
        x"020D",  -- 958        ld   <cw
        x"8242",  -- 959        st   >tw
        x"020D",  -- 960        ld   <cw
        x"8242",  -- 961        st   >tw
        x"020D",  -- 962        ld   <cw
        x"8242",  -- 963        st   >tw
        x"00BC",  -- 964        ld   t
        x"117F",  -- 965        add  c24
        x"8230",  -- 966        st   >ra
        x"020D",  -- 967        ld   <cw
        x"8242",  -- 968        st   >tw
        x"C06A",  -- 969        jmp  own
        others => x"0000"
        -- >>> page 1
    );
    signal r_p2 : t_r16 := (   -- the program's third page
        -- <<< page 2 of the processor's program
        x"00B9",  -- 512 start  ld   fc
        x"120B",  -- 513        add  <ft
        x"80B9",  -- 514        st   fc
        x"8250",  -- 515        st   >ox
        x"5004",  -- 516        shr  2
        x"8281",  -- 517        st   >oy
        x"00C2",  -- 518        ld   three
        x"80BB",  -- 519 hold   st   xv
        x"8310",  -- 520        st   >x
        x"0E00",  -- 521        ld   <k1[x]
        x"3C94",  -- 522        sub  h[x]
        x"80BC",  -- 523        st   t
        x"E20F",  -- 524        jp   hold1
        x"00BF",  -- 525        ld   zero
        x"30BC",  -- 526        sub  t
        x"30C3",  -- 527 hold1  sub  c128
        x"D213",  -- 528        jn   hold2
        x"0E00",  -- 529        ld   <k1[x]
        x"8C94",  -- 530        st   h[x]
        x"0E04",  -- 531 hold2  ld   <k5[x]
        x"3C98",  -- 532        sub  h5[x]
        x"80BC",  -- 533        st   t
        x"E219",  -- 534        jp   hold3
        x"00BF",  -- 535        ld   zero
        x"30BC",  -- 536        sub  t
        x"30C3",  -- 537 hold3  sub  c128
        x"D21D",  -- 538        jn   hold4
        x"0E04",  -- 539        ld   <k5[x]
        x"8C98",  -- 540        st   h5[x]
        x"00BB",  -- 541 hold4  ld   xv
        x"30C0",  -- 542        sub  one
        x"E207",  -- 543        jp   hold
        x"00B8",  -- 544        ld   ph
        x"501C",  -- 545        shr  14
        x"8310",  -- 546        st   >x                  ; bit 0: which bound, bit 1: in
        x"0208",  -- 547        ld   <n
        x"3209",  -- 548        sub  <en
        x"80BC",  -- 549        st   t
        x"00B8",  -- 550        ld   ph
        x"D232",  -- 551        jn   lin
        x"00BC",  -- 552        ld   t
        x"D243",  -- 553        jn   lno
        x"04B0",  -- 554        ld   tg[b]
        x"3C9C",  -- 555        sub  st[x]
        x"84B0",  -- 556        st   tg[b]
        x"30C6",  -- 557        sub  c2048
        x"E23D",  -- 558        jp   lyes
        x"00C6",  -- 559        ld   c2048
        x"84B0",  -- 560        st   tg[b]
        x"C243",  -- 561        jmp  lno
        x"00BC",  -- 562 lin    ld   t
        x"1208",  -- 563        add  <n
        x"E243",  -- 564        jp   lno
        x"00B0",  -- 565        ld   tg
        x"10B1",  -- 566        add  tg+1
        x"1C9C",  -- 567        add  st[x]
        x"30C8",  -- 568        sub  cmax                ; never closer together than 0.21
        x"E243",  -- 569        jp   lno
        x"04B0",  -- 570        ld   tg[b]
        x"1C9C",  -- 571        add  st[x]
        x"84B0",  -- 572        st   tg[b]
        x"0C9C",  -- 573 lyes   ld   st[x]
        x"30C7",  -- 574        sub  c4096
        x"E245",  -- 575        jp   lnext
        x"0C9C",  -- 576        ld   st[x]
        x"1C9C",  -- 577        add  st[x]
        x"C244",  -- 578        jmp  lset
        x"00C5",  -- 579 lno    ld   c512
        x"8C9C",  -- 580 lset   st   st[x]
        x"00B8",  -- 581 lnext  ld   ph                  ; the line for the next count
        x"10C9",  -- 582        add  c4000
        x"80B8",  -- 583        st   ph
        x"501C",  -- 584        shr  14
        x"8310",  -- 585        st   >x
        x"00B8",  -- 586        ld   ph
        x"D24E",  -- 587        jn   lin2
        x"04B0",  -- 588        ld   tg[b]
        x"C250",  -- 589        jmp  lthr
        x"04B0",  -- 590 lin2   ld   tg[b]
        x"1C9C",  -- 591        add  st[x]
        x"8308",  -- 592 lthr   st   >thr
        x"00B0",  -- 593        ld   tg
        x"30B2",  -- 594        sub  us
        x"5006",  -- 595        shr  3
        x"10B2",  -- 596        add  us
        x"80B2",  -- 597        st   us
        x"00B1",  -- 598        ld   tg+1
        x"30B3",  -- 599        sub  us+1
        x"5006",  -- 600        shr  3
        x"10B3",  -- 601        add  us+1
        x"80B3",  -- 602        st   us+1
        x"00CB",  -- 603        ld   c7fff
        x"30B2",  -- 604        sub  us
        x"30B3",  -- 605        sub  us+1
        x"80BC",  -- 606        st   t
        x"500A",  -- 607        shr  5
        x"10B2",  -- 608        add  us
        x"8304",  -- 609        st   >low
        x"00BC",  -- 610        ld   t
        x"5008",  -- 611        shr  4
        x"80B4",  -- 612        st   r
        x"00BC",  -- 613        ld   t
        x"30B4",  -- 614        sub  r
        x"80B4",  -- 615        st   r
        x"0098",  -- 616        ld   h5
        x"30BA",  -- 617        sub  e5
        x"5004",  -- 618        shr  2
        x"10BA",  -- 619        add  e5
        x"80BA",  -- 620        st   e5
        x"020A",  -- 621        ld   <cls
        x"8310",  -- 622        st   >x
        x"00BA",  -- 623        ld   e5
        x"4CA0",  -- 624        mul  sm1[x]
        x"1CA4",  -- 625        add  sm0[x]
        x"80B5",  -- 626        st   r+1
        x"30C7",  -- 627        sub  c4096
        x"8290",  -- 628        st   >sh                 ; delay across: 16 (1/step - 1) pixels
        x"00C0",  -- 629        ld   one
        x"80BB",  -- 630 nw     st   xv
        x"8310",  -- 631        st   >x
        x"04B6",  -- 632        ld   y[b]
        x"44B4",  -- 633        mul  r[b]
        x"80BC",  -- 634        st   t
        x"00C7",  -- 635        ld   c4096
        x"30BC",  -- 636        sub  t
        x"80BC",  -- 637        st   t
        x"10BC",  -- 638        add  t
        x"80BC",  -- 639        st   t
        x"10BC",  -- 640        add  t
        x"80BC",  -- 641        st   t
        x"10BC",  -- 642        add  t
        x"80BC",  -- 643        st   t
        x"04B6",  -- 644        ld   y[b]
        x"40BC",  -- 645        mul  t
        x"80BC",  -- 646        st   t
        x"10BC",  -- 647        add  t
        x"80BC",  -- 648        st   t
        x"10BC",  -- 649        add  t
        x"84B6",  -- 650        st   y[b]
        x"30C7",  -- 651        sub  c4096
        x"E28F",  -- 652        jp   nw1
        x"00C7",  -- 653        ld   c4096
        x"84B6",  -- 654        st   y[b]
        x"00BB",  -- 655 nw1    ld   xv
        x"30C0",  -- 656        sub  one
        x"E276",  -- 657        jp   nw
        x"00B7",  -- 658        ld   y+1
        x"10C4",  -- 659        add  c256
        x"8301",  -- 660        st   >b
        x"0099",  -- 661        ld   h6                  ; camera strength; the gain is 0 with it
        x"8288",  -- 662        st   >cam
        x"30C5",  -- 663        sub  c512
        x"D29B",  -- 664        jn   gain
        x"00B6",  -- 665        ld   y
        x"C29C",  -- 666        jmp  gain1
        x"00BF",  -- 667 gain   ld   zero
        x"8302",  -- 668 gain1  st   >g
        x"0095",  -- 669        ld   h+1
        x"30CC",  -- 670        sub  cmid
        x"80BC",  -- 671        st   t
        x"E2A3",  -- 672        jp   lamp1
        x"00BF",  -- 673        ld   zero
        x"30BC",  -- 674        sub  t
        x"30CD",  -- 675 lamp1  sub  cdead
        x"E2A6",  -- 676        jp   lamp2
        x"00BF",  -- 677        ld   zero
        x"80BE",  -- 678 lamp2  st   dv
        x"40BE",  -- 679        mul  dv
        x"5006",  -- 680        shr  3
        x"80BE",  -- 681        st   dv
        x"020B",  -- 682        ld   <ft
        x"30C1",  -- 683        sub  two
        x"D2B0",  -- 684        jn   lamp3
        x"00BE",  -- 685        ld   dv
        x"10BE",  -- 686        add  dv
        x"80BE",  -- 687        st   dv
        x"00BC",  -- 688 lamp3  ld   t
        x"D2B5",  -- 689        jn   swing
        x"00A8",  -- 690        ld   p
        x"10BE",  -- 691        add  dv
        x"C2BD",  -- 692        jmp  lamp4
        x"00AA",  -- 693 swing  ld   p+2
        x"10BE",  -- 694        add  dv
        x"80AA",  -- 695        st   p+2
        x"00CE",  -- 696        ld   cswing              ; 67 degrees each way; the lamp eases to where the swing is
        x"40AE",  -- 697        mul  s+2
        x"30A8",  -- 698        sub  p
        x"5008",  -- 699        shr  4
        x"10A8",  -- 700        add  p
        x"80A8",  -- 701 lamp4  st   p
        x"10C9",  -- 702        add  c4000
        x"80A9",  -- 703        st   p+1
        x"00C2",  -- 704 sin0   ld   three
        x"80BB",  -- 705 sine   st   xv
        x"8310",  -- 706        st   >x
        x"0CA8",  -- 707        ld   p[x]
        x"E2C6",  -- 708        jp   sine1
        x"10CA",  -- 709        add  c8000
        x"80BC",  -- 710 sine1  st   t                   ; u = t / 32768 along half a turn
        x"00CB",  -- 711        ld   c7fff
        x"30BC",  -- 712        sub  t
        x"80BD",  -- 713        st   q
        x"00BC",  -- 714        ld   t
        x"10BC",  -- 715        add  t
        x"40BD",  -- 716        mul  q                   ; u (1 - u), 32768 = 1
        x"80BD",  -- 717        st   q
        x"10BD",  -- 718        add  q
        x"80BD",  -- 719        st   q
        x"10BD",  -- 720        add  q
        x"80BD",  -- 721        st   q                   ; v = 4 u (1 - u): the sine is close to v (3/4 + v/4)
        x"40BD",  -- 722        mul  q
        x"80BC",  -- 723        st   t
        x"00BD",  -- 724        ld   q
        x"5002",  -- 725        shr  1
        x"10BD",  -- 726        add  q
        x"10BC",  -- 727        add  t
        x"5002",  -- 728        shr  1
        x"8CAC",  -- 729        st   s[x]
        x"0CA8",  -- 730        ld   p[x]
        x"E2DF",  -- 731        jp   sine2
        x"00BF",  -- 732        ld   zero
        x"3CAC",  -- 733        sub  s[x]
        x"8CAC",  -- 734        st   s[x]
        x"00BB",  -- 735 sine2  ld   xv
        x"30C0",  -- 736        sub  one
        x"E2C1",  -- 737        jp   sine
        x"C300",  -- 738        jmp  kin
        others => x"0000"
        -- >>> page 2
    );
    signal r_ha : t_r16 := (   -- the mountain: foot of the ridge, foot of the snow's edge
        x"2F5F", x"2F5D", x"2F5B", x"2F59", x"2F57", x"2F55", x"2F53", x"2F51", x"2F4F", x"2F4D", x"2FCA", x"3147", x"3244", x"33C0", x"34BE", x"35BA",
        x"3737", x"3834", x"39B0", x"3AB0", x"3BB2", x"3D32", x"3E33", x"3F34", x"4035", x"41B6", x"42B6", x"43B8", x"44B8", x"4639", x"473A", x"483B",
        x"493C", x"4A3D", x"4B3E", x"4C3F", x"4D40", x"4E41", x"4F3E", x"503B", x"51B8", x"52B4", x"53B2", x"542F", x"552C", x"5629", x"5726", x"5823",
        x"5920", x"5A1D", x"5B1A", x"5C17", x"5D14", x"5D92", x"5E8E", x"5F8C", x"608A", x"618A", x"620C", x"630D", x"640E", x"650F", x"6591", x"6692",
        x"6792", x"6894", x"6915", x"6A16", x"6B17", x"6B98", x"6C9A", x"6D1B", x"6E1C", x"6F1D", x"6F9E", x"709E", x"711B", x"7218", x"7296", x"7392",
        x"7410", x"750D", x"758A", x"7688", x"7705", x"7802", x"7880", x"7980", x"7A00", x"7B00", x"7B80", x"7C00", x"7D00", x"7D80", x"7E80", x"7F00",
        x"7F80", x"8080", x"8100", x"8180", x"8280", x"8300", x"8380", x"8480", x"8500", x"8580", x"8600", x"8700", x"8780", x"8800", x"8880", x"8900",
        x"8A00", x"8A80", x"8B00", x"8B80", x"8C00", x"8D00", x"8D80", x"8E00", x"8E80", x"8F00", x"8F80", x"9000", x"9100", x"9180", x"9200", x"9280",
        x"9300", x"9380", x"9400", x"9480", x"9500", x"9580", x"9600", x"9680", x"9700", x"9780", x"9800", x"9880", x"9900", x"9980", x"9A00", x"9A80",
        x"9B00", x"9B80", x"9C00", x"9C80", x"9D00", x"9D80", x"9E00", x"9E80", x"9F00", x"9F00", x"9F80", x"A000", x"A080", x"A100", x"A180", x"A200",
        x"A280", x"A280", x"A300", x"A380", x"A400", x"A480", x"A500", x"A500", x"A580", x"A600", x"A680", x"A700", x"A700", x"A780", x"A800", x"A880",
        x"A880", x"A900", x"A980", x"AA00", x"AA00", x"AA80", x"AB00", x"AB80", x"AB80", x"AC00", x"AC80", x"AC80", x"AD00", x"AD80", x"AE00", x"AE00",
        x"AE80", x"AF00", x"AF00", x"AF80", x"B000", x"B000", x"B080", x"B100", x"B100", x"B180", x"B200", x"B200", x"B280", x"B280", x"B300", x"B380",
        x"B380", x"B400", x"B400", x"B480", x"B500", x"B500", x"B580", x"B580", x"B600", x"B600", x"B680", x"B700", x"B700", x"B780", x"B780", x"B800",
        x"B800", x"B880", x"B880", x"B900", x"B980", x"B980", x"BA00", x"BA00", x"BA80", x"BA80", x"BB00", x"BB00", x"BB80", x"BB80", x"BC00", x"BC00",
        x"BC80", x"BC80", x"BC80", x"BD00", x"BD00", x"BD80", x"BD80", x"BE00", x"BE00", x"BE80", x"BE80", x"BF00", x"BF00", x"BF80", x"BF80", x"BF80"
    );
    signal r_hb : t_r16 := (   -- the sun: squares; the hills' shape
        x"0000", x"0001", x"0002", x"0003", x"0005", x"0008", x"000B", x"000E", x"0012", x"0017", x"001C", x"0021", x"0027", x"002E", x"0035", x"003C",
        x"0044", x"004D", x"0056", x"005F", x"0069", x"0074", x"007F", x"008A", x"0096", x"00A3", x"00B0", x"00BD", x"00CB", x"00DA", x"00E9", x"00F8",
        x"0108", x"0119", x"012A", x"013B", x"014D", x"0160", x"0173", x"0186", x"019A", x"01AF", x"01C4", x"01D9", x"01EF", x"0206", x"021D", x"0234",
        x"024C", x"0265", x"027E", x"0297", x"02B1", x"02CC", x"02E7", x"0302", x"031E", x"033B", x"0358", x"0375", x"0393", x"03B2", x"03D1", x"03F0",
        x"0410", x"0431", x"0452", x"0473", x"0495", x"04B8", x"04DB", x"04FE", x"0522", x"0547", x"056C", x"0578", x"0578", x"0578", x"0578", x"0578",
        x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578",
        x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578",
        x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578",
        x"0000", x"0000", x"0FFF", x"0FFE", x"0FFD", x"0FFB", x"0FF9", x"0FF7", x"0FF4", x"0FF1", x"0FEE", x"0FEA", x"0FE6", x"0FE2", x"0FDD", x"0FD8",
        x"0FD3", x"0FCD", x"0FC7", x"0FC1", x"0FBB", x"0FB4", x"0FAD", x"0FA5", x"0F9E", x"0F96", x"0F8E", x"0F85", x"0F7C", x"0F74", x"0F6A", x"0F61",
        x"0F57", x"0F4D", x"0F43", x"0F39", x"0F2E", x"0F23", x"0F18", x"0F0D", x"0F01", x"0EF6", x"0EEA", x"0EDE", x"0ED2", x"0EC6", x"0EB9", x"0EAD",
        x"0EA0", x"0E93", x"0E86", x"0E79", x"0E6C", x"0E5F", x"0E51", x"0E44", x"0E37", x"0E29", x"0E1B", x"0E0E", x"0E00", x"0DF2", x"0DE5", x"0DD7",
        x"0DC9", x"0DBB", x"0DAE", x"0DA0", x"0D92", x"0D85", x"0D77", x"0D69", x"0D5C", x"0D4F", x"0D41", x"0D34", x"0D27", x"0D1A", x"0D0D", x"0D00",
        x"0CF3", x"0CE7", x"0CDA", x"0CCE", x"0CC2", x"0CB6", x"0CAA", x"0C9F", x"0C93", x"0C88", x"0C7D", x"0C72", x"0C67", x"0C5D", x"0C53", x"0C49",
        x"0C3F", x"0C36", x"0C2C", x"0C24", x"0C1B", x"0C12", x"0C0A", x"0C02", x"0BFB", x"0BF3", x"0BEC", x"0BE5", x"0BDF", x"0BD9", x"0BD3", x"0BCD",
        x"0BC8", x"0BC3", x"0BBE", x"0BBA", x"0BB6", x"0BB2", x"0BAF", x"0BAC", x"0BA9", x"0BA7", x"0BA5", x"0BA3", x"0BA2", x"0BA1", x"0BA0", x"0BA0"
    );

    ---------------------------------------------------------------------------
    -- The processor's program and numbers. The lines that start with "--|" are the source; the tables are made from them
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
    --| .in  cls 10              ; 0 = 1080 lines, 1 = 720, 2 = 576, 3 = 480, + 4 when interlaced; negative with S10 on
    --| .in  ft 11               ; sixtieths of a second in a field: 1 or 2
    --| .in  wt 6                ; negative while the half of the line starts to be written next is still being read
    --| .in  pe 12               ; negative while a line is being drawn, then 16384 if it was the last of a row of cells
    --| .in  cw 13               ; the constant ROM's word (its address then goes up by one)
    --| .in  ci 14               ; + 1: its upper / lower byte, in bits 15 .. 8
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
    --| .out x8 6 3
    --| .out ta 6 2
    --| .out tw 6 1
    --| .out tl 6 0
    --| .out ra 5 4
    --| .out nr 5 3
    --| .out cv 5 2
    --| .out sc 4 2
    --| .out rn 4 1
    --|
    --|         jmp  start
    --|
    --| ; ===== once a line. While line n is drawn: where the prints of line n + 1 begin, into the half of the table that is not being read
    --| ; ([x] follows the table's address there, and "wt" is negative again once the half is full)
    --| wl1:    ld   <wt
    --|         jn   wl1
    --|         st   >x8
    --| thr:    ld   sa[x]
    --|         add  ia[x]
    --|         st   sa[x]
    --|         st   >tw
    --|         ld   sl[x]
    --|         add  il[x]
    --|         st   sl[x]
    --|         st   >tw
    --|         ld   <wt
    --|         jp   thr
    --|         ld   os                  ; after a row's last line, two lines for the next row's numbers of its own scene
    --|         jn   wl2
    --|         sub  one
    --|         st   os
    --|         jn   ownb
    --|         ld   oy                  ; its y where it will be seen, 1/16 pixel
    --|         add  od
    --|         st   oy
    --|         shr  4
    --|         st   en3
    --|         ld   oy                  ; the mountain's light side begins further left further down
    --|         mul  c512
    --|         add  en0
    --|         add  c40
    --|         st   en6
    --|         ld   zn                  ; zones from the top: a cloud each, then a row of hills each
    --|         st   >x8
    --|         ld   oy
    --|         sub  zy[x]
    --|         jn   ow1
    --|         ld   zn
    --|         add  one
    --|         st   zn
    --|         st   >x8
    --| ow1:    ld   zt[x]
    --|         st   en7
    --|         jn   hill
    --|         ld   oy                  ; the sun: r^2 / 64 less what x has in it
    --|         sub  c330
    --|         jp   ow2
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --| ow2:    st   t
    --|         mul  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         sub  c784
    --|         st   en4
    --|         ld   xs
    --|         st   en1
    --|         ld   zp[x]               ; the cloud: from its middle, half its length in this row
    --|         shr  5
    --|         add  x0
    --|         st   en2
    --|         ld   oy
    --|         sub  zc[x]
    --|         jp   ow4
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --| ow4:    sub  c512
    --|         jn   ow5
    --|         ld   cneg
    --|         jmp  ow7
    --| ow5:    st   t
    --|         ld   c128
    --|         sub  t
    --|         sub  c512
    --|         jn   ow6
    --|         ld   zero
    --| ow6:    add  c512
    --|         shr  4
    --|         add  zh[x]
    --| ow7:    st   en5
    --|         jmp  wl2
    --| hill:   ld   zp[x]               ; a row of hills: its phase, how far below its highest crest
    --|         shr  6
    --|         st   en1
    --|         ld   oy
    --|         sub  zc[x]
    --|         st   en4
    --|         ld   cneg
    --|         st   en5
    --|         jmp  wl2
    --| ownb:   ld   zv                  ; into the ring
    --| ob1:    st   >x8
    --|         st   xv
    --|         ld   en0[x]
    --|         st   >sc
    --|         ld   xv
    --|         add  one
    --|         jn   ob1
    --| wl2:    ld   <pe
    --|         jn   wl2
    --|         sub  c4000               ; that was a row's last line
    --|         jn   wl1
    --|         ld   one
    --|         st   os
    --|         jmp  wl1
    --|
    --| ; the scene drifts
    --| own:    ld   <ft
    --| dr0:    st   dv
    --|         ld   c6
    --| dr1:    st   xv
    --|         st   >x8
    --|         ld   zp[x]
    --|         add  zv[x]
    --|         st   zp[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   dr1
    --|         ld   dv
    --|         sub  two
    --|         jp   dr0
    --| ; where the scene's cells are: the picture's left end less what the smoothing delays
    --|         ld   <cls
    --|         st   >x
    --|         ld   r+1
    --|         sub  c4096
    --|         mul  sx[x]
    --|         shr  5
    --|         st   t
    --|         ld   x00[x]
    --|         sub  t
    --|         st   x0
    --|         sub  c1290               ; the mountain's top is at 1290, the sun at 560
    --|         st   en0
    --|         ld   x0
    --|         sub  c560
    --|         st   xs
    --|         ld   dyt[x]
    --|         shr  4
    --|         st   od
    --|         add  od
    --|         st   oy
    --|         ld   one
    --|         st   os
    --|         ld   zero
    --|         st   zn
    --|         st   >ta                 ; the line starts' table, its first half
    --|         jmp  wl1
    --|
    --| ; ===== once a field
    --| .page 2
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
    --| ; smoothing: r+1 = 1/step, 4096 = 1, sm0 at K5 = 0 and sm1 / 2 more at 100 % (ENGINE: its range). K5 glides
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
    --| sin0:   ld   three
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
    --|         jmp  kin
    --|
    --| ; ===== Kinusaiga's own part
    --| .page 1
    --| kin:    ld   s
    --|         st   >lx
    --|         ld   zero
    --|         sub  s+1
    --|         st   >ly
    --| ; K1: pieces 3 .. 8; one over them
    --|         ld   h
    --|         mul  c12
    --|         st   >x8
    --|         ld   n4k[x]
    --|         st   nk
    --|         shr  12
    --|         st   >nr
    --|         ld   rnt[x]
    --|         st   t
    --|         ld   <cls
    --|         st   >x
    --|         ld   t
    --|         mul  sx[x]
    --|         st   >rn
    --| ; K4: the kimono
    --|         ld   h+3
    --|         mul  c16
    --|         st   ks
    --| ; K3: f = texels a pixel, 1 .. 1/4 (32768 = 1), never finer than the raster's pixels and lines
    --|         ld   h+2
    --|         shr  13
    --|         st   >x
    --|         ld   h+2
    --|         add  h+2
    --|         mul  psl[x]
    --|         st   t
    --|         add  t
    --|         add  pic[x]
    --|         st   f
    --|         ld   <cls
    --|         st   >x8
    --|         ld   fm[x]
    --|         sub  f
    --|         jp   pit
    --|         ld   fm[x]
    --|         st   f
    --| pit:    ld   dyt[x]              ; fy = f x a line's height, 2048 = 1
    --|         add  dyt[x]
    --|         mul  f
    --|         st   fy
    --|         ld   f
    --|         add  f
    --|         st   f2
    --|         ld   <cls
    --|         st   >x
    --|         ld   f2                  ; fx = f x a pixel's width, 16384 = 1
    --|         mul  sx[x]
    --|         st   t
    --|         add  t
    --|         st   fx
    --|         ld   <cls                ; S10: every cloth slides along its own direction (fd = f x sixtieths a field, or 0)
    --|         jp   dr3
    --|         ld   <ft
    --|         sub  two
    --|         jn   dr2
    --|         ld   f2
    --|         jmp  dr4
    --| dr2:    ld   f
    --|         jmp  dr4
    --| dr3:    ld   zero
    --| dr4:    st   fd
    --| ; every cloth: its steps a line and a pixel, where its first line starts ([x] follows the table's address)
    --|         ld   c512
    --|         st   >ta
    --|         st   >x8
    --|         ld   c7
    --| clp:    st   xv
    --|         ld   inf[x]              ; the print goes with the step across
    --|         st   >tl
    --|         ld   fy
    --|         mul  sn[x]
    --|         shr  1
    --|         st   ia[x]
    --|         ld   fy
    --|         mul  csa[x]
    --|         shr  1
    --|         st   il[x]
    --|         ld   fd
    --|         mul  rt[x]
    --|         add  dr[x]
    --|         st   dr[x]
    --|         sub  ia[x]
    --|         st   sa[x]
    --|         ld   zero
    --|         sub  il[x]
    --|         st   sl[x]
    --|         ld   ca2[x]
    --|         mul  fx
    --|         st   >tw
    --|         ld   fx
    --|         add  fx
    --|         mul  nsa[x]
    --|         st   >tw
    --|         ld   xv
    --|         sub  one
    --|         jp   clp
    --| ; how each cloth lies to the lamp: the square of the cosine of the angle between them
    --|         ld   s
    --|         sub  c8000
    --|         st   q
    --|         ld   c7
    --| shl:    st   xv
    --|         st   >x8
    --|         add  c1024
    --|         st   >ta
    --|         ld   q
    --|         mul  sn[x]
    --|         st   t
    --|         add  t
    --|         sub  sn[x]
    --|         st   t
    --|         ld   ca2[x]
    --|         mul  s+1
    --|         add  t
    --|         jp   sh1
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --| sh1:    st   t
    --|         add  t
    --|         mul  t
    --|         st   t
    --|         add  t
    --|         st   >tw
    --|         ld   xv
    --|         sub  one
    --|         jp   shl
    --|         jmp  tuck
    --| ; one cloth of the kimono a field: its direction's sine and cosine, its print, its colours
    --| sjob:   ld   kq
    --|         add  one
    --|         st   kq
    --|         sub  c8
    --|         jn   sj1
    --|         st   kq
    --| sj1:    ld   ks
    --|         st   >x8
    --|         ld   kq
    --|         shr  1
    --|         add  i4[x]
    --|         st   >ra
    --|         ld   kq
    --|         st   >x8
    --|         ld   <ci[b]              ; hexagon print, direction (4 bits), print (3 bits)
    --|         st   inf[x]
    --|         jp   sj2
    --|         sub  c8000
    --| sj2:    shr  11
    --|         st   t
    --|         st   >ra
    --|         ld   <cw
    --|         st   sn[x]
    --|         st   q
    --|         ld   t
    --|         add  c6
    --|         st   >ra
    --|         ld   <cw
    --|         st   csa[x]
    --|         st   t
    --|         add  t
    --|         st   ca2[x]
    --|         ld   zero
    --|         sub  q
    --|         st   nsa[x]
    --|         ld   inf[x]
    --|         jp   sj3                 ; the hexagon prints: a texel is 1.155 longer down than across
    --|         ld   casp
    --|         mul  t
    --|         st   csa[x]
    --|         ld   casp
    --|         mul  q
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --|         st   nsa[x]
    --| sj3:    ld   kq
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         add  c2560
    --|         st   >ta
    --|         ld   ks
    --|         st   >x8
    --|         ld   k25[x]
    --|         st   t
    --|         add  kq
    --|         add  kq
    --|         add  kq
    --|         st   >ra
    --|         ld   <cw
    --|         st   >tw
    --|         ld   <cw
    --|         st   >tw
    --|         ld   <cw
    --|         st   >tw
    --|         ld   t
    --|         add  c24
    --|         st   >ra
    --|         ld   <cw
    --|         st   >tw
    --|         jmp  own
    --|
    --| .page 3
    --| ; P12: how many pieces are in (all of them from 60 % on), then the padding
    --| tuck:   ld   h5+3
    --|         sub  c19642
    --|         jn   cv1
    --|         ld   nk
    --|         mul  c1024
    --|         st   cvg
    --|         ld   c1023
    --|         jmp  cv2
    --| cv1:    ld   h5+3
    --|         mul  c3176
    --|         add  c72
    --|         st   t                   ; 1024 = a whole piece
    --|         ld   nk
    --|         mul  t
    --|         sub  cvg
    --|         shr  2
    --|         add  cvg
    --|         st   cvg
    --| cv2:    st   >cv
    --|         ld   h5+3
    --|         sub  c16368
    --|         jp   lo1
    --|         ld   zero
    --| lo1:    st   t                   ; q 0 .. 16368; w = 2 q + 2 q q, 65472 = 2
    --|         add  t
    --|         st   q
    --|         mul  t
    --|         st   t
    --|         add  t
    --|         st   t
    --|         add  t
    --|         add  q
    --|         st   lw
    --|         mul  c27520
    --|         add  c16717
    --|         st   xa                  ; the padding's light at the edge, x 256
    --|         ld   lw
    --|         mul  c393
    --|         add  c32321
    --|         st   rx                  ; exp(-1/4R), 32768 = 1: it reaches R = 18 .. 47 pixels
    --|         ld   lw
    --|         jp   ejob
    --|         mul  c153
    --|         add  c32441
    --|         st   rx
    --| ; the falloff from an edge: a part of its 2 x 128 places every field (near: steps of 1/4 pixel, far: of a pixel)
    --| ejob:   ld   ea
    --|         sub  c2049
    --|         jn   ez0
    --|         sub  c127
    --|         jn   ego
    --|         sub  one
    --|         jp   ego
    --|         ld   rx
    --|         add  rx
    --|         mul  rx
    --|         st   t
    --|         add  t
    --|         mul  t
    --|         st   erx
    --|         ld   c21214
    --|         st   ern
    --|         jmp  ez2
    --| ez0:    ld   rx
    --|         st   erx
    --|         ld   c29393
    --|         st   ern
    --| ez2:    ld   erx                 ; the wide groove falls off three times as fast as the padding
    --|         add  erx
    --|         mul  erx
    --|         st   t
    --|         add  t
    --|         mul  erx
    --|         st   erw
    --|         ld   xa
    --|         st   ev
    --|         ld   c40704
    --|         st   ecn
    --|         ld   c10496
    --|         st   ecw
    --| ego:    ld   ea
    --|         st   >ta
    --|         ld   <cls
    --|         st   >x
    --|         ld   ne[x]
    --| eg1:    st   xv
    --|         ld   ecn
    --|         add  ecw
    --|         st   >tl
    --|         ld   ev
    --|         st   >tw
    --|         mul  erx
    --|         st   t
    --|         add  t
    --|         st   ev
    --|         ld   ecn
    --|         mul  ern
    --|         st   t
    --|         add  t
    --|         st   ecn
    --|         ld   ecw
    --|         mul  erw
    --|         st   t
    --|         add  t
    --|         st   ecw
    --|         ld   xv
    --|         sub  one
    --|         jp   eg1
    --|         ld   ea
    --|         add  ne[x]
    --|         add  one
    --|         st   ea
    --|         sub  c2304
    --|         jn   sjob
    --|         ld   c2048
    --|         st   ea
    --|         jmp  sjob
    --|
    --| .page 0
    --| .data
    --| .align 4
    --| h:      0, 0, 0, 0
    --| h5:     8192
    --| h6:     32736
    --|         0, 0
    --| st:     512, 512, 512, 512
    --| sm1:    23552, 15445, 10496, 10496      ; one over the step is sm0 + sm1 x K5: .8 .. 5 cells
    --| sm0:    5120, 4224, 4224, 4224
    --| p:      -7646, 8738, -10536, 0
    --| s:      0, 0, 0, 0
    --| tg:     4096, 4096
    --| us:     4096, 4096
    --| r:      23000, 8192
    --| y:      5836, 16384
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
    --| ; Kinusaiga's: tables of 8, by cloth / kimono / pieces / class
    --| .align 8
    --| ca2:    65534, 56754, 63301, 63301, 46340, 16961, 56754, 32767      ; twice the cosine of each cloth's direction (65534 = 2), its sine, cosine / aspect, -sine / aspect; aspect, direction, print x 256
    --| sn:     0, 16383, 57055, 8481, 23170, 31650, 49153, 28377
    --| csa:    28370, 24569, 31650, 31650, 23170, 8481, 28377, 16384
    --| nsa:    0, 51351, 8481, 57055, 42366, 33886, 16383, 37159
    --| inf:    43264, 47872, 8192, 13824, 16896, 21504, 7424, 20224
    --| n4k:    12288, 16384, 20480, 24576, 28672, 32768, 32768, 32768
    --| rnt:    2936, 2202, 1762, 1468, 1258, 1101, 1101, 1101
    --| k25:    17, 42, 67, 92, 117, 142, 167, 192
    --| i4:     217, 221, 225, 229, 233, 237, 241, 245
    --| rt:     239, 311, 382, 454, 526, 597, 669, 741                  ; drift, 512ths of a texel a sixtieth at f = 2: 14 (1 + .3 k) pixels a second
    --| ia:     0, 0, 0, 0, 0, 0, 0, 0                                  ; the change a line down, across and along
    --| il:     0, 0, 0, 0, 0, 0, 0, 0
    --| sa:     0, 0, 0, 0, 0, 0, 0, 0                                  ; the next line's start
    --| sl:     0, 0, 0, 0, 0, 0, 0, 0
    --| dr:     0, 18944, 37888, 56832, 10240, 29184, 48128, 1536       ; how far each cloth has slid; they start 37 texels apart
    --| dyt:    2048, 3072, 3840, 4608, 4096, 6144, 7680, 9216          ; a line's height x 2048 (class + 4 when interlaced)
    --| fm:     32767, 21845, 12273, 12273, 16384, 21845, 8738, 7282    ; the most texels a pixel (class + 4 when interlaced)
    --| zy:     2240, 5760, 9328, 11520, 13600, 15328, 32767            ; where a zone ends, 1/16 pixel
    --| c6:     6
    --| zc:     1760, 2720, 8320, 10240, 12048, 13952, 15408            ; a cloud's middle, a row of hills' highest crest
    --| c8:     8
    --| zt:     41, 41, 4137, 41, 16#8029#, 16#905C#, 16#A05C#          ; kind x 4096 + what is behind
    --| c12:    12
    --| zp:     17728, -8320, 5056, -20480, 0, -5792, 2699              ; drift: pixels x 32, a turn 65536
    --| c16:    16
    --| zv:     -8, -5, -6, -10, 21, -38, 64
    --| c24:    24
    --| en0:    0
    --| en1:    0
    --| en2:    0
    --| en3:    0
    --| en4:    0
    --| en5:    0
    --| en6:    0
    --| en7:    0
    --| ; tables of 4, by class (1080, 720, 576, 480)
    --| zh:     172, 232, 282, 212                                      ; half a cloud's length + 42
    --| psl:    -19194, -13572, -9598, -6786                            ; texels a pixel by K3: 1, .71, .5, .35, .25
    --| pic:    32767, 29956, 25982, 21764
    --| sx:     8192, 12288, 16384, 16384                               ; a pixel's width
    --| x00:    4, 6, 248, 248
    --| ne:     63, 63, 15, 15                                          ; places of the falloff table a field, less one
    --| ks:     0
    --| kq:     7
    --| nk:     24576
    --| f:      18800
    --| f2:     0
    --| fx:     0
    --| fy:     0
    --| fd:     0
    --| cvg:    384
    --| lw:     0
    --| xa:     31000
    --| rx:     32500
    --| ea:     2048
    --| erx:    32500
    --| ern:    29393
    --| erw:    32000
    --| ev:     0
    --| ecn:    0
    --| ecw:    0
    --| od:     0
    --| oy:     0
    --| zn:     0
    --| os:     0
    --| x0:     0
    --| xs:     0
    --| c7:     7
    --| c72:    72
    --| c127:   127
    --| c153:   153
    --| c393:   393
    --| c784:   784
    --| c1290:  1290
    --| c560:   560
    --| c40:    40
    --| c1023:  1023
    --| c1024:  1024
    --| c2049:  2049
    --| c2304:  2304
    --| c2560:  2560
    --| c3176:  3176
    --| c330:   5280
    --| c16368: 16368
    --| c16717: 16717
    --| c19642: 19642
    --| c21214: 21214
    --| c27520: 27520
    --| c29393: 29393
    --| c32321: 32321
    --| c32441: 32441
    --| c10496: 10496
    --| c40704: 40704
    --| casp:   56741               ; 1 / 1.155
    --| cneg:   -1000
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"C200",  -- 000        jmp  start
        x"0206",  -- 001 wl1    ld   <wt
        x"D001",  -- 002        jn   wl1
        x"8248",  -- 003        st   >x8
        x"0D30",  -- 004 thr    ld   sa[x]
        x"1D20",  -- 005        add  ia[x]
        x"8D30",  -- 006        st   sa[x]
        x"8242",  -- 007        st   >tw
        x"0D38",  -- 008        ld   sl[x]
        x"1D28",  -- 009        add  il[x]
        x"8D38",  -- 010        st   sl[x]
        x"8242",  -- 011        st   >tw
        x"0206",  -- 012        ld   <wt
        x"E004",  -- 013        jp   thr
        x"01B6",  -- 014        ld   os                  ; after a row's last line, two lines for the next row's numbers of its own scene
        x"D063",  -- 015        jn   wl2
        x"30C0",  -- 016        sub  one
        x"81B6",  -- 017        st   os
        x"D05B",  -- 018        jn   ownb
        x"01B4",  -- 019        ld   oy                  ; its y where it will be seen, 1/16 pixel
        x"11B3",  -- 020        add  od
        x"81B4",  -- 021        st   oy
        x"5008",  -- 022        shr  4
        x"8183",  -- 023        st   en3
        x"01B4",  -- 024        ld   oy                  ; the mountain's light side begins further left further down
        x"40C5",  -- 025        mul  c512
        x"1180",  -- 026        add  en0
        x"11C1",  -- 027        add  c40
        x"8186",  -- 028        st   en6
        x"01B5",  -- 029        ld   zn                  ; zones from the top: a cloud each, then a row of hills each
        x"8248",  -- 030        st   >x8
        x"01B4",  -- 031        ld   oy
        x"3D58",  -- 032        sub  zy[x]
        x"D026",  -- 033        jn   ow1
        x"01B5",  -- 034        ld   zn
        x"10C0",  -- 035        add  one
        x"81B5",  -- 036        st   zn
        x"8248",  -- 037        st   >x8
        x"0D68",  -- 038 ow1    ld   zt[x]
        x"8187",  -- 039        st   en7
        x"D052",  -- 040        jn   hill
        x"01B4",  -- 041        ld   oy                  ; the sun: r^2 / 64 less what x has in it
        x"31C8",  -- 042        sub  c330
        x"E02F",  -- 043        jp   ow2
        x"80BC",  -- 044        st   t
        x"00BF",  -- 045        ld   zero
        x"30BC",  -- 046        sub  t
        x"80BC",  -- 047 ow2    st   t
        x"40BC",  -- 048        mul  t
        x"80BC",  -- 049        st   t
        x"10BC",  -- 050        add  t
        x"80BC",  -- 051        st   t
        x"10BC",  -- 052        add  t
        x"31BE",  -- 053        sub  c784
        x"8184",  -- 054        st   en4
        x"01B8",  -- 055        ld   xs
        x"8181",  -- 056        st   en1
        x"0D70",  -- 057        ld   zp[x]               ; the cloud: from its middle, half its length in this row
        x"500A",  -- 058        shr  5
        x"11B7",  -- 059        add  x0
        x"8182",  -- 060        st   en2
        x"01B4",  -- 061        ld   oy
        x"3D60",  -- 062        sub  zc[x]
        x"E043",  -- 063        jp   ow4
        x"80BC",  -- 064        st   t
        x"00BF",  -- 065        ld   zero
        x"30BC",  -- 066        sub  t
        x"30C5",  -- 067 ow4    sub  c512
        x"D047",  -- 068        jn   ow5
        x"01D4",  -- 069        ld   cneg
        x"C050",  -- 070        jmp  ow7
        x"80BC",  -- 071 ow5    st   t
        x"00C3",  -- 072        ld   c128
        x"30BC",  -- 073        sub  t
        x"30C5",  -- 074        sub  c512
        x"D04D",  -- 075        jn   ow6
        x"00BF",  -- 076        ld   zero
        x"10C5",  -- 077 ow6    add  c512
        x"5008",  -- 078        shr  4
        x"1D88",  -- 079        add  zh[x]
        x"8185",  -- 080 ow7    st   en5
        x"C063",  -- 081        jmp  wl2
        x"0D70",  -- 082 hill   ld   zp[x]               ; a row of hills: its phase, how far below its highest crest
        x"500C",  -- 083        shr  6
        x"8181",  -- 084        st   en1
        x"01B4",  -- 085        ld   oy
        x"3D60",  -- 086        sub  zc[x]
        x"8184",  -- 087        st   en4
        x"01D4",  -- 088        ld   cneg
        x"8185",  -- 089        st   en5
        x"C063",  -- 090        jmp  wl2
        x"0178",  -- 091 ownb   ld   zv                  ; into the ring
        x"8248",  -- 092 ob1    st   >x8
        x"80BB",  -- 093        st   xv
        x"0D80",  -- 094        ld   en0[x]
        x"8214",  -- 095        st   >sc
        x"00BB",  -- 096        ld   xv
        x"10C0",  -- 097        add  one
        x"D05C",  -- 098        jn   ob1
        x"020C",  -- 099 wl2    ld   <pe
        x"D063",  -- 100        jn   wl2
        x"30C9",  -- 101        sub  c4000               ; that was a row's last line
        x"D001",  -- 102        jn   wl1
        x"00C0",  -- 103        ld   one
        x"81B6",  -- 104        st   os
        x"C001",  -- 105        jmp  wl1
        x"020B",  -- 106 own    ld   <ft
        x"80BE",  -- 107 dr0    st   dv
        x"015F",  -- 108        ld   c6
        x"80BB",  -- 109 dr1    st   xv
        x"8248",  -- 110        st   >x8
        x"0D70",  -- 111        ld   zp[x]
        x"1D78",  -- 112        add  zv[x]
        x"8D70",  -- 113        st   zp[x]
        x"00BB",  -- 114        ld   xv
        x"30C0",  -- 115        sub  one
        x"E06D",  -- 116        jp   dr1
        x"00BE",  -- 117        ld   dv
        x"30C1",  -- 118        sub  two
        x"E06B",  -- 119        jp   dr0
        x"020A",  -- 120        ld   <cls
        x"8310",  -- 121        st   >x
        x"00B5",  -- 122        ld   r+1
        x"30C7",  -- 123        sub  c4096
        x"4D94",  -- 124        mul  sx[x]
        x"500A",  -- 125        shr  5
        x"80BC",  -- 126        st   t
        x"0D98",  -- 127        ld   x00[x]
        x"30BC",  -- 128        sub  t
        x"81B7",  -- 129        st   x0
        x"31BF",  -- 130        sub  c1290               ; the mountain's top is at 1290, the sun at 560
        x"8180",  -- 131        st   en0
        x"01B7",  -- 132        ld   x0
        x"31C0",  -- 133        sub  c560
        x"81B8",  -- 134        st   xs
        x"0D48",  -- 135        ld   dyt[x]
        x"5008",  -- 136        shr  4
        x"81B3",  -- 137        st   od
        x"11B3",  -- 138        add  od
        x"81B4",  -- 139        st   oy
        x"00C0",  -- 140        ld   one
        x"81B6",  -- 141        st   os
        x"00BF",  -- 142        ld   zero
        x"81B5",  -- 143        st   zn
        x"8244",  -- 144        st   >ta                 ; the line starts' table, its first half
        x"C001",  -- 145        jmp  wl1
        x"0000",  -- 146
        x"0000",  -- 147
        x"0000",  -- 148 h      0, 0, 0, 0
        x"0000",  -- 149        0, 0, 0, 0
        x"0000",  -- 150        0, 0, 0, 0
        x"0000",  -- 151        0, 0, 0, 0
        x"2000",  -- 152 h5     8192
        x"7FE0",  -- 153 h6     32736
        x"0000",  -- 154        0, 0
        x"0000",  -- 155        0, 0
        x"0200",  -- 156 st     512, 512, 512, 512
        x"0200",  -- 157        512, 512, 512, 512
        x"0200",  -- 158        512, 512, 512, 512
        x"0200",  -- 159        512, 512, 512, 512
        x"5C00",  -- 160 sm1    23552, 15445, 10496, 10496
        x"3C55",  -- 161        23552, 15445, 10496, 10496
        x"2900",  -- 162        23552, 15445, 10496, 10496
        x"2900",  -- 163        23552, 15445, 10496, 10496
        x"1400",  -- 164 sm0    5120, 4224, 4224, 4224
        x"1080",  -- 165        5120, 4224, 4224, 4224
        x"1080",  -- 166        5120, 4224, 4224, 4224
        x"1080",  -- 167        5120, 4224, 4224, 4224
        x"E222",  -- 168 p      -7646, 8738, -10536, 0
        x"2222",  -- 169        -7646, 8738, -10536, 0
        x"D6D8",  -- 170        -7646, 8738, -10536, 0
        x"0000",  -- 171        -7646, 8738, -10536, 0
        x"0000",  -- 172 s      0, 0, 0, 0
        x"0000",  -- 173        0, 0, 0, 0
        x"0000",  -- 174        0, 0, 0, 0
        x"0000",  -- 175        0, 0, 0, 0
        x"1000",  -- 176 tg     4096, 4096
        x"1000",  -- 177        4096, 4096
        x"1000",  -- 178 us     4096, 4096
        x"1000",  -- 179        4096, 4096
        x"59D8",  -- 180 r      23000, 8192
        x"2000",  -- 181        23000, 8192
        x"16CC",  -- 182 y      5836, 16384
        x"4000",  -- 183        5836, 16384
        x"0000",  -- 184 ph     0
        x"0000",  -- 185 fc     0
        x"2000",  -- 186 e5     8192
        x"0000",  -- 187 xv     0
        x"0000",  -- 188 t      0
        x"0000",  -- 189 q      0
        x"0000",  -- 190 dv     0
        x"0000",  -- 191 zero   0
        x"0001",  -- 192 one    1
        x"0002",  -- 193 two    2
        x"0003",  -- 194 three  3
        x"0080",  -- 195 c128   128
        x"0100",  -- 196 c256   256
        x"0200",  -- 197 c512   512
        x"0800",  -- 198 c2048  2048
        x"1000",  -- 199 c4096  4096
        x"6560",  -- 200 cmax   25952
        x"4000",  -- 201 c4000  16#4000#
        x"8000",  -- 202 c8000  16#8000#
        x"7FFF",  -- 203 c7fff  16#7FFF#
        x"4000",  -- 204 cmid   16384
        x"0140",  -- 205 cdead  320
        x"5F50",  -- 206 cswing 24400
        x"0000",  -- 207
        x"FFFE",  -- 208 ca2    65534, 56754, 63301, 63301, 46340, 16961, 56754, 32767
        x"DDB2",  -- 209        65534, 56754, 63301, 63301, 46340, 16961, 56754, 32767
        x"F745",  -- 210        65534, 56754, 63301, 63301, 46340, 16961, 56754, 32767
        x"F745",  -- 211        65534, 56754, 63301, 63301, 46340, 16961, 56754, 32767
        x"B504",  -- 212        65534, 56754, 63301, 63301, 46340, 16961, 56754, 32767
        x"4241",  -- 213        65534, 56754, 63301, 63301, 46340, 16961, 56754, 32767
        x"DDB2",  -- 214        65534, 56754, 63301, 63301, 46340, 16961, 56754, 32767
        x"7FFF",  -- 215        65534, 56754, 63301, 63301, 46340, 16961, 56754, 32767
        x"0000",  -- 216 sn     0, 16383, 57055, 8481, 23170, 31650, 49153, 28377
        x"3FFF",  -- 217        0, 16383, 57055, 8481, 23170, 31650, 49153, 28377
        x"DEDF",  -- 218        0, 16383, 57055, 8481, 23170, 31650, 49153, 28377
        x"2121",  -- 219        0, 16383, 57055, 8481, 23170, 31650, 49153, 28377
        x"5A82",  -- 220        0, 16383, 57055, 8481, 23170, 31650, 49153, 28377
        x"7BA2",  -- 221        0, 16383, 57055, 8481, 23170, 31650, 49153, 28377
        x"C001",  -- 222        0, 16383, 57055, 8481, 23170, 31650, 49153, 28377
        x"6ED9",  -- 223        0, 16383, 57055, 8481, 23170, 31650, 49153, 28377
        x"6ED2",  -- 224 csa    28370, 24569, 31650, 31650, 23170, 8481, 28377, 16384
        x"5FF9",  -- 225        28370, 24569, 31650, 31650, 23170, 8481, 28377, 16384
        x"7BA2",  -- 226        28370, 24569, 31650, 31650, 23170, 8481, 28377, 16384
        x"7BA2",  -- 227        28370, 24569, 31650, 31650, 23170, 8481, 28377, 16384
        x"5A82",  -- 228        28370, 24569, 31650, 31650, 23170, 8481, 28377, 16384
        x"2121",  -- 229        28370, 24569, 31650, 31650, 23170, 8481, 28377, 16384
        x"6ED9",  -- 230        28370, 24569, 31650, 31650, 23170, 8481, 28377, 16384
        x"4000",  -- 231        28370, 24569, 31650, 31650, 23170, 8481, 28377, 16384
        x"0000",  -- 232 nsa    0, 51351, 8481, 57055, 42366, 33886, 16383, 37159
        x"C897",  -- 233        0, 51351, 8481, 57055, 42366, 33886, 16383, 37159
        x"2121",  -- 234        0, 51351, 8481, 57055, 42366, 33886, 16383, 37159
        x"DEDF",  -- 235        0, 51351, 8481, 57055, 42366, 33886, 16383, 37159
        x"A57E",  -- 236        0, 51351, 8481, 57055, 42366, 33886, 16383, 37159
        x"845E",  -- 237        0, 51351, 8481, 57055, 42366, 33886, 16383, 37159
        x"3FFF",  -- 238        0, 51351, 8481, 57055, 42366, 33886, 16383, 37159
        x"9127",  -- 239        0, 51351, 8481, 57055, 42366, 33886, 16383, 37159
        x"A900",  -- 240 inf    43264, 47872, 8192, 13824, 16896, 21504, 7424, 20224
        x"BB00",  -- 241        43264, 47872, 8192, 13824, 16896, 21504, 7424, 20224
        x"2000",  -- 242        43264, 47872, 8192, 13824, 16896, 21504, 7424, 20224
        x"3600",  -- 243        43264, 47872, 8192, 13824, 16896, 21504, 7424, 20224
        x"4200",  -- 244        43264, 47872, 8192, 13824, 16896, 21504, 7424, 20224
        x"5400",  -- 245        43264, 47872, 8192, 13824, 16896, 21504, 7424, 20224
        x"1D00",  -- 246        43264, 47872, 8192, 13824, 16896, 21504, 7424, 20224
        x"4F00",  -- 247        43264, 47872, 8192, 13824, 16896, 21504, 7424, 20224
        x"3000",  -- 248 n4k    12288, 16384, 20480, 24576, 28672, 32768, 32768, 32768
        x"4000",  -- 249        12288, 16384, 20480, 24576, 28672, 32768, 32768, 32768
        x"5000",  -- 250        12288, 16384, 20480, 24576, 28672, 32768, 32768, 32768
        x"6000",  -- 251        12288, 16384, 20480, 24576, 28672, 32768, 32768, 32768
        x"7000",  -- 252        12288, 16384, 20480, 24576, 28672, 32768, 32768, 32768
        x"8000",  -- 253        12288, 16384, 20480, 24576, 28672, 32768, 32768, 32768
        x"8000",  -- 254        12288, 16384, 20480, 24576, 28672, 32768, 32768, 32768
        x"8000",  -- 255        12288, 16384, 20480, 24576, 28672, 32768, 32768, 32768
        x"0B78",  -- 256 rnt    2936, 2202, 1762, 1468, 1258, 1101, 1101, 1101
        x"089A",  -- 257        2936, 2202, 1762, 1468, 1258, 1101, 1101, 1101
        x"06E2",  -- 258        2936, 2202, 1762, 1468, 1258, 1101, 1101, 1101
        x"05BC",  -- 259        2936, 2202, 1762, 1468, 1258, 1101, 1101, 1101
        x"04EA",  -- 260        2936, 2202, 1762, 1468, 1258, 1101, 1101, 1101
        x"044D",  -- 261        2936, 2202, 1762, 1468, 1258, 1101, 1101, 1101
        x"044D",  -- 262        2936, 2202, 1762, 1468, 1258, 1101, 1101, 1101
        x"044D",  -- 263        2936, 2202, 1762, 1468, 1258, 1101, 1101, 1101
        x"0011",  -- 264 k25    17, 42, 67, 92, 117, 142, 167, 192
        x"002A",  -- 265        17, 42, 67, 92, 117, 142, 167, 192
        x"0043",  -- 266        17, 42, 67, 92, 117, 142, 167, 192
        x"005C",  -- 267        17, 42, 67, 92, 117, 142, 167, 192
        x"0075",  -- 268        17, 42, 67, 92, 117, 142, 167, 192
        x"008E",  -- 269        17, 42, 67, 92, 117, 142, 167, 192
        x"00A7",  -- 270        17, 42, 67, 92, 117, 142, 167, 192
        x"00C0",  -- 271        17, 42, 67, 92, 117, 142, 167, 192
        x"00D9",  -- 272 i4     217, 221, 225, 229, 233, 237, 241, 245
        x"00DD",  -- 273        217, 221, 225, 229, 233, 237, 241, 245
        x"00E1",  -- 274        217, 221, 225, 229, 233, 237, 241, 245
        x"00E5",  -- 275        217, 221, 225, 229, 233, 237, 241, 245
        x"00E9",  -- 276        217, 221, 225, 229, 233, 237, 241, 245
        x"00ED",  -- 277        217, 221, 225, 229, 233, 237, 241, 245
        x"00F1",  -- 278        217, 221, 225, 229, 233, 237, 241, 245
        x"00F5",  -- 279        217, 221, 225, 229, 233, 237, 241, 245
        x"00EF",  -- 280 rt     239, 311, 382, 454, 526, 597, 669, 741
        x"0137",  -- 281        239, 311, 382, 454, 526, 597, 669, 741
        x"017E",  -- 282        239, 311, 382, 454, 526, 597, 669, 741
        x"01C6",  -- 283        239, 311, 382, 454, 526, 597, 669, 741
        x"020E",  -- 284        239, 311, 382, 454, 526, 597, 669, 741
        x"0255",  -- 285        239, 311, 382, 454, 526, 597, 669, 741
        x"029D",  -- 286        239, 311, 382, 454, 526, 597, 669, 741
        x"02E5",  -- 287        239, 311, 382, 454, 526, 597, 669, 741
        x"0000",  -- 288 ia     0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 289        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 290        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 291        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 292        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 293        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 294        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 295        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 296 il     0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 297        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 298        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 299        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 300        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 301        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 302        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 303        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 304 sa     0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 305        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 306        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 307        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 308        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 309        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 310        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 311        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 312 sl     0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 313        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 314        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 315        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 316        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 317        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 318        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 319        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 320 dr     0, 18944, 37888, 56832, 10240, 29184, 48128, 1536
        x"4A00",  -- 321        0, 18944, 37888, 56832, 10240, 29184, 48128, 1536
        x"9400",  -- 322        0, 18944, 37888, 56832, 10240, 29184, 48128, 1536
        x"DE00",  -- 323        0, 18944, 37888, 56832, 10240, 29184, 48128, 1536
        x"2800",  -- 324        0, 18944, 37888, 56832, 10240, 29184, 48128, 1536
        x"7200",  -- 325        0, 18944, 37888, 56832, 10240, 29184, 48128, 1536
        x"BC00",  -- 326        0, 18944, 37888, 56832, 10240, 29184, 48128, 1536
        x"0600",  -- 327        0, 18944, 37888, 56832, 10240, 29184, 48128, 1536
        x"0800",  -- 328 dyt    2048, 3072, 3840, 4608, 4096, 6144, 7680, 9216
        x"0C00",  -- 329        2048, 3072, 3840, 4608, 4096, 6144, 7680, 9216
        x"0F00",  -- 330        2048, 3072, 3840, 4608, 4096, 6144, 7680, 9216
        x"1200",  -- 331        2048, 3072, 3840, 4608, 4096, 6144, 7680, 9216
        x"1000",  -- 332        2048, 3072, 3840, 4608, 4096, 6144, 7680, 9216
        x"1800",  -- 333        2048, 3072, 3840, 4608, 4096, 6144, 7680, 9216
        x"1E00",  -- 334        2048, 3072, 3840, 4608, 4096, 6144, 7680, 9216
        x"2400",  -- 335        2048, 3072, 3840, 4608, 4096, 6144, 7680, 9216
        x"7FFF",  -- 336 fm     32767, 21845, 12273, 12273, 16384, 21845, 8738, 7282
        x"5555",  -- 337        32767, 21845, 12273, 12273, 16384, 21845, 8738, 7282
        x"2FF1",  -- 338        32767, 21845, 12273, 12273, 16384, 21845, 8738, 7282
        x"2FF1",  -- 339        32767, 21845, 12273, 12273, 16384, 21845, 8738, 7282
        x"4000",  -- 340        32767, 21845, 12273, 12273, 16384, 21845, 8738, 7282
        x"5555",  -- 341        32767, 21845, 12273, 12273, 16384, 21845, 8738, 7282
        x"2222",  -- 342        32767, 21845, 12273, 12273, 16384, 21845, 8738, 7282
        x"1C72",  -- 343        32767, 21845, 12273, 12273, 16384, 21845, 8738, 7282
        x"08C0",  -- 344 zy     2240, 5760, 9328, 11520, 13600, 15328, 32767
        x"1680",  -- 345        2240, 5760, 9328, 11520, 13600, 15328, 32767
        x"2470",  -- 346        2240, 5760, 9328, 11520, 13600, 15328, 32767
        x"2D00",  -- 347        2240, 5760, 9328, 11520, 13600, 15328, 32767
        x"3520",  -- 348        2240, 5760, 9328, 11520, 13600, 15328, 32767
        x"3BE0",  -- 349        2240, 5760, 9328, 11520, 13600, 15328, 32767
        x"7FFF",  -- 350        2240, 5760, 9328, 11520, 13600, 15328, 32767
        x"0006",  -- 351 c6     6
        x"06E0",  -- 352 zc     1760, 2720, 8320, 10240, 12048, 13952, 15408
        x"0AA0",  -- 353        1760, 2720, 8320, 10240, 12048, 13952, 15408
        x"2080",  -- 354        1760, 2720, 8320, 10240, 12048, 13952, 15408
        x"2800",  -- 355        1760, 2720, 8320, 10240, 12048, 13952, 15408
        x"2F10",  -- 356        1760, 2720, 8320, 10240, 12048, 13952, 15408
        x"3680",  -- 357        1760, 2720, 8320, 10240, 12048, 13952, 15408
        x"3C30",  -- 358        1760, 2720, 8320, 10240, 12048, 13952, 15408
        x"0008",  -- 359 c8     8
        x"0029",  -- 360 zt     41, 41, 4137, 41, 16#8029#, 16#905C#, 16#A05C#
        x"0029",  -- 361        41, 41, 4137, 41, 16#8029#, 16#905C#, 16#A05C#
        x"1029",  -- 362        41, 41, 4137, 41, 16#8029#, 16#905C#, 16#A05C#
        x"0029",  -- 363        41, 41, 4137, 41, 16#8029#, 16#905C#, 16#A05C#
        x"8029",  -- 364        41, 41, 4137, 41, 16#8029#, 16#905C#, 16#A05C#
        x"905C",  -- 365        41, 41, 4137, 41, 16#8029#, 16#905C#, 16#A05C#
        x"A05C",  -- 366        41, 41, 4137, 41, 16#8029#, 16#905C#, 16#A05C#
        x"000C",  -- 367 c12    12
        x"4540",  -- 368 zp     17728, -8320, 5056, -20480, 0, -5792, 2699
        x"DF80",  -- 369        17728, -8320, 5056, -20480, 0, -5792, 2699
        x"13C0",  -- 370        17728, -8320, 5056, -20480, 0, -5792, 2699
        x"B000",  -- 371        17728, -8320, 5056, -20480, 0, -5792, 2699
        x"0000",  -- 372        17728, -8320, 5056, -20480, 0, -5792, 2699
        x"E960",  -- 373        17728, -8320, 5056, -20480, 0, -5792, 2699
        x"0A8B",  -- 374        17728, -8320, 5056, -20480, 0, -5792, 2699
        x"0010",  -- 375 c16    16
        x"FFF8",  -- 376 zv     -8, -5, -6, -10, 21, -38, 64
        x"FFFB",  -- 377        -8, -5, -6, -10, 21, -38, 64
        x"FFFA",  -- 378        -8, -5, -6, -10, 21, -38, 64
        x"FFF6",  -- 379        -8, -5, -6, -10, 21, -38, 64
        x"0015",  -- 380        -8, -5, -6, -10, 21, -38, 64
        x"FFDA",  -- 381        -8, -5, -6, -10, 21, -38, 64
        x"0040",  -- 382        -8, -5, -6, -10, 21, -38, 64
        x"0018",  -- 383 c24    24
        x"0000",  -- 384 en0    0
        x"0000",  -- 385 en1    0
        x"0000",  -- 386 en2    0
        x"0000",  -- 387 en3    0
        x"0000",  -- 388 en4    0
        x"0000",  -- 389 en5    0
        x"0000",  -- 390 en6    0
        x"0000",  -- 391 en7    0
        x"00AC",  -- 392 zh     172, 232, 282, 212
        x"00E8",  -- 393        172, 232, 282, 212
        x"011A",  -- 394        172, 232, 282, 212
        x"00D4",  -- 395        172, 232, 282, 212
        x"B506",  -- 396 psl    -19194, -13572, -9598, -6786
        x"CAFC",  -- 397        -19194, -13572, -9598, -6786
        x"DA82",  -- 398        -19194, -13572, -9598, -6786
        x"E57E",  -- 399        -19194, -13572, -9598, -6786
        x"7FFF",  -- 400 pic    32767, 29956, 25982, 21764
        x"7504",  -- 401        32767, 29956, 25982, 21764
        x"657E",  -- 402        32767, 29956, 25982, 21764
        x"5504",  -- 403        32767, 29956, 25982, 21764
        x"2000",  -- 404 sx     8192, 12288, 16384, 16384
        x"3000",  -- 405        8192, 12288, 16384, 16384
        x"4000",  -- 406        8192, 12288, 16384, 16384
        x"4000",  -- 407        8192, 12288, 16384, 16384
        x"0004",  -- 408 x00    4, 6, 248, 248
        x"0006",  -- 409        4, 6, 248, 248
        x"00F8",  -- 410        4, 6, 248, 248
        x"00F8",  -- 411        4, 6, 248, 248
        x"003F",  -- 412 ne     63, 63, 15, 15
        x"003F",  -- 413        63, 63, 15, 15
        x"000F",  -- 414        63, 63, 15, 15
        x"000F",  -- 415        63, 63, 15, 15
        x"0000",  -- 416 ks     0
        x"0007",  -- 417 kq     7
        x"6000",  -- 418 nk     24576
        x"4970",  -- 419 f      18800
        x"0000",  -- 420 f2     0
        x"0000",  -- 421 fx     0
        x"0000",  -- 422 fy     0
        x"0000",  -- 423 fd     0
        x"0180",  -- 424 cvg    384
        x"0000",  -- 425 lw     0
        x"7918",  -- 426 xa     31000
        x"7EF4",  -- 427 rx     32500
        x"0800",  -- 428 ea     2048
        x"7EF4",  -- 429 erx    32500
        x"72D1",  -- 430 ern    29393
        x"7D00",  -- 431 erw    32000
        x"0000",  -- 432 ev     0
        x"0000",  -- 433 ecn    0
        x"0000",  -- 434 ecw    0
        x"0000",  -- 435 od     0
        x"0000",  -- 436 oy     0
        x"0000",  -- 437 zn     0
        x"0000",  -- 438 os     0
        x"0000",  -- 439 x0     0
        x"0000",  -- 440 xs     0
        x"0007",  -- 441 c7     7
        x"0048",  -- 442 c72    72
        x"007F",  -- 443 c127   127
        x"0099",  -- 444 c153   153
        x"0189",  -- 445 c393   393
        x"0310",  -- 446 c784   784
        x"050A",  -- 447 c1290  1290
        x"0230",  -- 448 c560   560
        x"0028",  -- 449 c40    40
        x"03FF",  -- 450 c1023  1023
        x"0400",  -- 451 c1024  1024
        x"0801",  -- 452 c2049  2049
        x"0900",  -- 453 c2304  2304
        x"0A00",  -- 454 c2560  2560
        x"0C68",  -- 455 c3176  3176
        x"14A0",  -- 456 c330   5280
        x"3FF0",  -- 457 c16368 16368
        x"414D",  -- 458 c16717 16717
        x"4CBA",  -- 459 c19642 19642
        x"52DE",  -- 460 c21214 21214
        x"6B80",  -- 461 c27520 27520
        x"72D1",  -- 462 c29393 29393
        x"7E41",  -- 463 c32321 32321
        x"7EB9",  -- 464 c32441 32441
        x"2900",  -- 465 c10496 10496
        x"9F00",  -- 466 c40704 40704
        x"DDA5",  -- 467 casp   56741
        x"FC18",  -- 468 cneg   -1000
        others => x"0000"
        -- >>>
    );
    ---------------------------------------------------------------------------

    signal s_rs_q : std_logic_vector(15 downto 0) := (others => '0');
    signal s_pmq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_crq  : std_logic_vector(15 downto 0) := (others => '0');         -- the constant ROM's word
    signal s_p2q  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_acq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_stq  : std_logic_vector(31 downto 0) := (others => '0');
    signal s_rgq  : std_logic_vector(11 downto 0) := (others => '0');
    signal s_cpq  : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_rs  : signal is true;
    attribute no_rw_check of r_acc : signal is true;
    attribute no_rw_check of r_st  : signal is true;
    attribute no_rw_check of r_rg  : signal is true;
    attribute no_rw_check of r_cp  : signal is true;
    attribute no_rw_check of r_pm  : signal is true;
    attribute no_rw_check of r_sa  : signal is true;
    attribute no_rw_check of r_sl  : signal is true;
    attribute no_rw_check of r_ca  : signal is true;
    attribute no_rw_check of r_cl  : signal is true;
    attribute no_rw_check of r_ck  : signal is true;
    attribute no_rw_check of r_ed  : signal is true;
    attribute no_rw_check of r_col : signal is true;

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
    signal s_hv   : unsigned(11 downto 0) := (others => '0');        -- the program's own scene (p_own)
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
    signal c_pc   : unsigned(10 downto 0) := (others => '0');              -- 512 .. 767 page 2, 768 .. 1023 page 1 (constant ROM), 1024 .. page 3 (colour table)
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra, c_ca : unsigned(8 downto 0);
    signal c_xr   : std_logic_vector(2 downto 0) := "000";
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_q    : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal w_x, w_thr, w_low, w_g, w_b, w_sh, w_cam, w_lx, w_ly, w_oy, w_ox : std_logic;
    signal w_x8, w_ta, w_tw, w_tl, w_ra, w_nr, w_cv, w_sc, w_rn : std_logic;
    signal c_twq  : std_logic := '0';

    -- what it hands out
    signal s_low  : unsigned(11 downto 0) := to_unsigned(512, 12);   -- the dark bound
    signal s_g    : unsigned(11 downto 0) := to_unsigned(364, 12);   -- gain x 256
    signal s_bc   : unsigned(5 downto 0) := to_unsigned(32, 6);      -- the step of the smoothing, x 64
    signal s_si   : unsigned(3 downto 0) := (others => '0');         -- its delay across: cells and pixels
    signal s_sf   : unsigned(2 downto 0) := (others => '0');
    signal s_nc   : unsigned(5 downto 0) := (others => '0');         -- 63 - camera strength
    signal s_lx, s_ly : signed(6 downto 0) := (others => '0');       -- the way to the lamp, 63 = 1
    signal s_sw   : std_logic_vector(4 downto 0) := (others => '0'); -- S7 .. S11
    signal s_flip : std_logic;                                       -- light and dark change places
    signal s_n    : unsigned(3 downto 0) := to_unsigned(6, 4);       -- pieces, 3 .. 8
    signal s_rn   : unsigned(9 downto 0) := to_unsigned(184, 10);    -- one over them, times a cell's width
    signal s_cv   : unsigned(9 downto 0) := (others => '1');         -- how many pieces are tucked in, x 64 (1023: all)
    signal s_ra   : unsigned(7 downto 0) := (others => '0');         -- address in the constant ROM
    signal s_ta   : unsigned(11 downto 0) := (others => '0');        -- table (3 bits) and place in it
    signal s_th   : std_logic_vector(7 downto 0) := (others => '0'); -- the low half of a table's word
    signal d_bk   : std_logic := '1';                                -- the half of r_sa, r_sl this line reads

    -- the picture on the way out: "f" = d_u(2 downto 0)
    signal d_u    : unsigned(10 downto 0) := (others => '0');
    signal d_ra   : unsigned(9 downto 0) := (others => '0');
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
    signal d_n1, d_n2, d_n3, d_n4 : signed(7 downto 0) := (others => '0');
    signal d_st0, d_st1, d_st2, d_st3, d_st4, d_st5 : std_logic_vector(1 downto 0) := "00";
    signal d_t    : unsigned(14 downto 0) := (others => '0');
    signal d_ts   : signed(12 downto 0) := (others => '0');
    signal d_gi   : unsigned(14 downto 0) := (others => '0');
    signal d_gs   : signed(12 downto 0) := (others => '0');
    signal d_nl   : signed(10 downto 0) := (others => '0');
    signal d_nd   : signed(8 downto 0) := (others => '0');

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- the engine's light, 0 .. 1023
    signal s_eu, s_ev : signed(9 downto 0) := (others => '0');       -- its colour, Cb and Cr
    signal s_oy0, s_oy1, s_oy2, s_oyf : unsigned(9 downto 0) := (others => '0');
    signal s_ou0, s_ou1, s_ou2, s_ouf : signed(9 downto 0) := (others => '0');
    signal s_ov0, s_ov1, s_ov2, s_ovf : signed(9 downto 0) := (others => '0');
    signal s_out  : t_video_stream_yuv444_30b;


    -- tones and edges ("aNN" = stage tNN)
    type t_v2   is array (natural range <>) of unsigned(1 downto 0);
    type t_v3   is array (natural range <>) of unsigned(2 downto 0);
    type t_v4   is array (natural range <>) of unsigned(3 downto 0);
    type t_v7   is array (natural range <>) of unsigned(6 downto 0);
    type t_v8   is array (natural range <>) of unsigned(7 downto 0);
    type t_v10  is array (natural range <>) of unsigned(9 downto 0);
    type t_v11  is array (natural range <>) of unsigned(10 downto 0);
    signal a74_tn : unsigned(15 downto 0) := (others => '0');        -- brightness x pieces, 3.13 bits
    signal a74_w  : unsigned(11 downto 0) := (others => '0');        -- a tone's width in 1/8 pixels
    signal a75_lo : unsigned(2 downto 0) := (others => '0');         -- the line below, and how many tones are taken together (1, 2, 4)
    signal a75_m  : unsigned(2 downto 0) := "001";
    signal a75_u, a76_u : unsigned(10 downto 0) := (others => '0');  -- how far up between the lines
    signal a75_w, a76_w, a77_w, a78_w, a79_w, a80_w : unsigned(11 downto 0) := (others => '0');
    signal a75_jo, a75_jt : unsigned(2 downto 0) := (others => '0'); -- how much is left of a line that is about to be dropped
    signal a76_fc : unsigned(5 downto 0) := (others => '0');         -- the share of the piece that is tucked in
    signal a77_p0, a77_p1, a77_p2, a77_p3 : signed(14 downto 0) := (others => '0');
    signal a77_q0, a77_q1 : signed(15 downto 0) := (others => '0');
    signal a78_s0, a78_s1, a78_f : signed(18 downto 0) := (others => '0');
    signal a79_e, a79_f, a80_e, a80_r, a80_f : unsigned(11 downto 0) := (others => '0');   -- 1/8 pixels: to the line below, to the cloth's edge
    signal a80_d  : signed(12 downto 0) := (others => '0');          -- beyond the cloth's edge (+ = bare board)
    signal a_l    : t_v3(76 to 80) := (others => (others => '0'));   -- the tone
    signal a77_k  : unsigned(2 downto 0) := (others => '0');
    signal a_k    : t_v3(78 to 94) := (others => (others => '0'));   -- the cloth
    signal a_fr   : t_v4(76 to 80) := (others => (others => '0'));
    signal a_fl   : t_v4(81 to 82) := (others => (others => '0'));   -- 8 .. 0: less padding where the ground is nearly level
    signal a_t1, a_t2 : t_v3(76 to 80) := (others => (others => '0'));
    signal a_x1, a_x2, a_full, a_fz : std_logic_vector(76 to 80) := (others => '0');
    signal a_dp   : std_logic_vector(77 to 94) := (others => '0');   -- damask: the piece's second colour here
    signal a_bare : std_logic_vector(81 to 94) := (others => '0');
    signal a81_e1, a81_e2, a82_e : unsigned(9 downto 0) := (others => '0');
    signal a81_x1, a81_x2, a82_x : std_logic := '0';
    signal a81_t1, a81_t2, a82_t : unsigned(2 downto 0) := (others => '0');
    signal a_dk   : t_v7(81 to 86) := (others => (others => '0'));   -- half of: a piece too thin for cloth, the cloth's shadow on the board
    signal a_fx   : t_v4(83 to 86) := (others => (others => '0'));   -- how much of the line is left, in eighths
    signal a_fg   : std_logic_vector(83 to 86) := (others => '0');   -- all of it for the groove
    signal a_s2   : std_logic_vector(82 to 89) := (others => '0');   -- this pixel looked up its upper edge
    signal l90_s2 : std_logic := '1';
    signal a83_ea, a84_ea : unsigned(7 downto 0) := (others => '0');
    signal s_edq  : std_logic_vector(15 downto 0) := (others => '0');

    -- light
    signal l86_x, l86_c, l87_x : unsigned(7 downto 0) := (others => '0');
    signal l86_n, l87_n : signed(7 downto 0) := (others => '0');
    signal l87_c, l88_c, l89_c, l90_cp : unsigned(8 downto 0) := (others => '0');
    signal l88_l, l88_h : signed(12 downto 0) := (others => '0');
    signal l89_m, l90_mp : signed(8 downto 0) := (others => '0');
    signal l90_s, l91_s : signed(9 downto 0) := (others => '0');     -- the padding's light, 1/256
    signal l90_k, l91_k : unsigned(9 downto 0) := (others => '0');   -- the grooves' dark
    signal l91_g  : unsigned(7 downto 0) := (others => '0');         -- the gleam
    signal l90_bc, l90_bg : unsigned(7 downto 0) := (others => '0');
    signal l90_gs, l91_gs : unsigned(2 downto 0) := (others => '0');
    signal l90_dm : signed(5 downto 0) := (others => '0');
    signal l91_dm : signed(6 downto 0) := (others => '0');
    signal l91_b  : unsigned(8 downto 0) := (others => '0');
    signal l92_b  : signed(9 downto 0) := (others => '0');
    signal l92_p, l93_b, l94_l : signed(11 downto 0) := (others => '0');
    signal l92_h, l93_h : unsigned(6 downto 0) := (others => '0');
    signal l92_gs : unsigned(4 downto 0) := (others => '0');

    -- the print
    signal r_px   : unsigned(1 downto 0) := "00";                    -- the pixel at t76, its two low bits
    signal r_x    : unsigned(10 downto 0) := (others => '0');        -- the pixel at t80
    signal r_od   : std_logic := '0';                                -- the pixel at t81 is an odd one
    signal k_end  : std_logic := '0';                                -- a drawn line has ended
    signal s_saq, s_slq, s_caq, s_clq, s_ckq, s_coq, s_goq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_txq  : std_logic_vector(1 downto 0) := (others => '0');
    signal h80_cu, h80_cv : signed(12 downto 0) := (others => '0');
    signal h81_u0, h81_u1, h81_u2, h81_u3, h82_ua, h82_ub, h83_u : unsigned(13 downto 0) := (others => '0');
    signal h81_v0, h81_v1, h81_v2, h81_v3, h82_va, h82_vb, h83_v : unsigned(13 downto 0) := (others => '0');
    signal h84_a  : unsigned(12 downto 0) := (others => '0');
    signal c_pr   : t_v3(80 to 83) := (others => (others => '0'));   -- the cloth's print
    signal c89_sh : unsigned(7 downto 0) := (others => '0');         -- the cloth's sheen under the lamp
    signal c_cls  : t_v2(86 to 94) := (others => (others => '0'));   -- 0 ground, 1 motif, 2 detail, 3 gold thread

    -- grain
    signal n_l    : std_logic_vector(15 downto 0) := (others => '1');
    signal n_pr   : unsigned(8 downto 0) := (others => '0');
    signal n_ly   : unsigned(1 downto 0) := "00";
    signal n_wu   : unsigned(4 downto 0) := (others => '0');
    signal n_ld, n_lp, n_ph : std_logic := '0';

    -- colour
    signal q95_i  : unsigned(6 downto 0) := (others => '0');
    signal q95_ca : unsigned(5 downto 0) := (others => '0');
    signal q95_gd : std_logic := '0';
    signal c_coa  : unsigned(7 downto 0);
    signal q97_g, q97_o, q97_y, q98_o : unsigned(7 downto 0) := (others => '0');
    signal q97_cb, q97_cr : unsigned(6 downto 0) := (others => '0');
    signal q97_sb, q97_sr, q98_sb, q98_sr, q99_sb, q99_sr : std_logic := '0';
    signal q98_yl, q98_yh : signed(12 downto 0) := (others => '0');
    signal q98_b, q98_r : unsigned(8 downto 0) := (others => '0');
    signal q99_y  : unsigned(10 downto 0) := (others => '0');
    signal q99_b, q99_r : unsigned(8 downto 0) := (others => '0');

    -- its own scene
    signal w_0, w_1, w_2, w_3, w_4, w_5, w_6, w_7 : unsigned(11 downto 0) := (others => '0');
    signal w_c    : unsigned(3 downto 0) := (others => '0');         -- 8 the hills; which row, or the cloud's tone
    signal w_run, w_rt, w_fr, w_fb, w_bg, w_ng : std_logic := '0';
    signal w_ab   : unsigned(10 downto 0) := (others => '0');
    signal s_haq, s_hbq : std_logic_vector(15 downto 0) := (others => '0');
    signal h_r    : unsigned(15 downto 0) := (others => '0');
    signal h_b    : signed(11 downto 0) := (others => '0');
    signal w_dr, w_dl, w_dz : signed(11 downto 0) := (others => '0');
    signal w_u    : signed(12 downto 0) := (others => '0');
    signal w_f, w_d, w_m, w_v : unsigned(8 downto 0) := (others => '0');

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
                d_bk <= not d_bk;
            elsif s_x = s_xe then
                p_on <= '0';
            end if;
            if s_fld = '1' then
                d_bk <= '1';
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
    --   q = 3 (cell + 3)   own scene + camera strength (.. - own scene)            6  into the ring
    -- Results are in x_r three clocks after the step. The first row / column starts at its own value. The two steps
    -- across are late by s_si cells and s_sf pixels: the ring's column is that much smaller, and the way out reads
    -- s_sf pixels further on; the line's last value goes on in until the last columns have come out.
    -- The ring's address is column + 3 (so 0 .. 2 can stand for "left of the picture").
    --
    -- The own scene (p_own) is in s_hv: at q = 3 the value (0 .. 4095) of cell s_x(10 downto 3) - 3.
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
                r_cp(to_integer(d_ra(7 downto 0))) <= "0000" & std_logic_vector(d_q1);
            end if;
            s_cpq <= r_cp(to_integer(d_ra(7 downto 0)));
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
                when 3      => x_b <= s_nc;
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
                s_twd <= x_r;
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

    -- the constant ROM: sines, the kimonos' colours and cloths, page 1 of the program
    p_rcr : process(clk)
    begin
        if rising_edge(clk) then
            s_crq <= r_cr(to_integer(c_ca));
        end if;
    end process;

    -- page 2 of the program
    p_rp2 : process(clk)
    begin
        if rising_edge(clk) then
            s_p2q <= r_p2(to_integer(c_pc(7 downto 0)));
        end if;
    end process;

    c_ad(8 downto 3) <= unsigned(c_ir(8 downto 3));
    c_ad(2) <= c_ir(2) or (c_ir(11) and c_ir(10) and c_xr(2));
    c_ad(1) <= c_ir(1) or (c_ir(11) and c_xr(1));
    c_ad(0) <= c_ir(0) or (c_ir(10) and c_xr(0));
    c_ra    <= c_ad when c_ph(1) = '1' else c_pc(8 downto 0);
    c_ca    <= c_pc(8 downto 0) when c_ph = 0 else '0' & s_ra;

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
                when 6      => c_in <= (not (s_ta(4) xor d_bk)) & "000" & x"000";
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= "000000" & std_logic_vector(s_cnt);
                when 9      => c_in <= "000000" & (not s_vc(1) and not s_vc(0)) & (not s_vc(1) and s_vc(0)) & s_vc(1) & "0000000";
                when 10     => c_in <= s_sw(3) & "000" & x"00" & '0' & s_il & s_vc;
                when 11     => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 12     => c_in <= p_av(C_E) & (r_lst and not s_nav(10)) & "00" & x"00" & '0' & s_vc(1) & not s_vc(1) & (s_vc(1) or s_vc(0));
                when 13     => c_in <= s_crq;
                when 14     => c_in <= s_crq(15 downto 8) & x"00";
                when others => c_in <= s_crq(7 downto 0) & x"00";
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
                        if c_pc(10) = '1' then
                            c_ir <= s_coq;
                        elsif c_pc(9) = '0' then
                            c_ir <= s_pmq;
                        elsif c_pc(8) = '0' then
                            c_ir <= s_p2q;
                        else
                            c_ir <= s_crq;
                        end if;
                        if c_pc(10) = '1' and s_nav(10) = '0' then                           -- too late for page 3: wait for the next field
                            c_run <= '0';
                        end if;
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
                            c_pc <= unsigned(c_ir(10 downto 0));                  -- jmp, jn, jp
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
    w_x8  <= c_ow and c_ir(6) and c_ir(3);
    w_ta  <= c_ow and c_ir(6) and c_ir(2);
    w_tw  <= c_ow and c_ir(6) and c_ir(1);
    w_tl  <= c_ow and c_ir(6) and c_ir(0);
    w_ra  <= c_ow and c_ir(5) and c_ir(4);
    w_nr  <= c_ow and c_ir(5) and c_ir(3);
    w_cv  <= c_ow and c_ir(5) and c_ir(2);
    w_sc  <= c_ow and c_ir(4) and c_ir(2);
    w_rn  <= c_ow and c_ir(4) and c_ir(1);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x   = '1' then c_xr  <= '0' & std_logic_vector(c_a(1 downto 0)); end if;
            if w_x8  = '1' then c_xr  <= std_logic_vector(c_a(2 downto 0)); end if;
            c_twq <= w_tw and not s_ta(11) and not s_ta(10);
            if c_twq = '1' then c_xr  <= std_logic_vector(s_ta(3 downto 1)); end if;    -- the tone being written
            if w_low = '1' then s_low <= unsigned(c_a(14 downto 3)); end if;
            if w_g   = '1' then s_g   <= unsigned(c_a(15 downto 4)); end if;
            if w_b   = '1' then s_bc  <= unsigned(c_a(14 downto 9)); end if;
            if w_sh  = '1' then s_si  <= unsigned(c_a(14 downto 11)); s_sf <= unsigned(c_a(10 downto 8)); end if;
            if w_cam = '1' then s_nc  <= not unsigned(c_a(14 downto 9)); end if;
            if w_lx  = '1' then s_lx  <= c_a(15 downto 9); end if;
            if w_ly  = '1' then s_ly  <= c_a(15 downto 9); end if;
            if w_oy  = '1' then o_y0  <= unsigned(c_a(9 downto 0)); end if;
            if w_ox  = '1' then o_dr  <= unsigned(c_a(10 downto 0)); end if;
            if w_rn  = '1' then s_rn  <= unsigned(c_a(9 downto 0)); end if;
            if w_nr  = '1' then s_n   <= unsigned(c_a(3 downto 0)); end if;
            if w_cv  = '1' then s_cv  <= unsigned(c_a(9 downto 0)); end if;
            if w_tl  = '1' then s_th  <= std_logic_vector(c_a(15 downto 8)); end if;
            -- the constant ROM's address goes up with every whole word read, a table's with every word written
            if w_ra = '1' then
                s_ra <= unsigned(c_a(7 downto 0));
            elsif c_ph = 3 and c_ir(15) = '0' and c_ir(9) = '1' and c_ir(3 downto 0) = "1101" then
                s_ra <= s_ra + 1;
            end if;
            if w_ta = '1' then
                s_ta <= unsigned(c_a(11 downto 0));
            elsif w_tw = '1' then
                s_ta(8 downto 0) <= s_ta(8 downto 0) + 1;
            end if;
            if s_fld = '1' then
                s_sw <= registers_in(6)(4 downto 0);
            end if;
        end if;
    end process;

    s_flip <= s_sw(0);


    ---------------------------------------------------------------------------
    -- The way out. d_u(10 downto 3) = the column being fetched + 3 (its place in the ring); f = d_u(2 downto 0).
    -- With c the column, i = clocks from its first address (f = i + 3):
    --   i 0 .. 3   the four rows above this line, A B C D (row - 4 .. row - 1; the top row stands for what is above it)
    --              In row 0 that is the last field's top row (r_cp, kept in row 2); row 1 goes over from it to this field's
    --   4, 6       brightness B + (C - B) y          6, 8    slope down, (C - A) at B to (D - B) at C
    --   7 .. 11    slope of column c - 1, its size g = larger + half the smaller, how it leans to the lamp
    --   12 .. 18   both doubled until g is 4096 or more; one over it; that doubled back as often
    --   28         the pixels between columns c - 2 and c - 1 start; eight steps
    -- Multiplier: loaded at f = 7 (brightness), 1 (slope), 3 and 4 (slope to the lamp), 6 (light x one over g).
    -- ENGINE: f = 0, 2, 5 are free. d_gx and d_gyh (at f = 3, 4) are the slopes of column c - 1 in 1/4096 of the range
    -- over two cells.
    ---------------------------------------------------------------------------
    d_p <= shift_left(resize(d_ph, 21), 3) + d_pl;

    p_dis : process(clk)
        variable f    : unsigned(2 downto 0);
        variable v_u  : unsigned(11 downto 0);
        variable v_sl : unsigned(2 downto 0);
        variable v_t  : unsigned(12 downto 0);
    begin
        if rising_edge(clk) then
            v_u := (s_x & '1') + (s_sf & '1');
            d_u <= v_u(11 downto 1);
            f   := d_u(2 downto 0);

            -- addresses
            v_sl := resize(r_row(1 downto 0), 3) + unsigned'('0' & not f(1) & f(0));
            if r_lt4 = '1' and v_sl(2) = '0' then
                v_sl := "000";
            end if;
            d_ra(9 downto 8) <= v_sl(1 downto 0);
            d_ra(7 downto 0) <= d_u(10 downto 3);
            if d_u(10 downto 5) = 0 then
                d_ra(1 downto 0) <= "11";
            end if;
            if r_top = '1' or (r_lt4 = '1' and r_row(1 downto 0) = "01" and f(0) = '1') then
                d_q1 <= unsigned(s_cpq(11 downto 0));
            else
                d_q1 <= unsigned(s_rgq);
            end if;
            s_cwe <= '0';
            if f = 5 then
                s_cwe <= r_lt4 and r_row(1) and not r_row(0);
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
                when 0      => d_a <= f_s(resize(s_rn, 13));
                               d_b <= f_s(d_m);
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
            if f = 2 then
                if d_ey(2) = '1' then
                    d_ng2 <= resize(unsigned(d_p(15 downto 5)), 13);
                else
                    d_ng2 <= resize(unsigned(d_p(15 downto 9)), 13);
                end if;
            elsif (f = 3 or f = 4 or f = 5) and d_ey(1 downto 0) /= 0 then
                d_ng2 <= shift_left(d_ng2, 1);
                d_ey  <= d_ey - 1;
            end if;
            if f = 7 then
                d_ey <= d_ex;
            end if;
            if f = 0 then
                d_n1 <= d_p(18 downto 11);
                d_n2 <= d_n1;
                d_n3 <= d_n2;
                d_n4 <= d_n3;
            end if;
            -- which way the slope runs, for the column nearest to the pixel at t85: more across than down; against the axis
            if f = 4 then
                d_st0(1) <= '0';
                d_st0(0) <= d_gyh(12);
                if d_ax > d_ay then
                    d_st0(1) <= '1';
                    d_st0(0) <= d_gx(12);
                end if;
                d_st1 <= d_st0;
                d_st2 <= d_st1;
                d_st3 <= d_st2;
                d_st4 <= d_st3;
            end if;
            if f = 7 then
                d_st5 <= d_st4;
            end if;

            -- eight steps from one column to the next
            if f = 7 then
                d_t  <= d_t4 & "000";
                d_ts <= f_s(d_t3) - f_s(d_t4);
                d_gi <= d_g0 & "000";
                v_u  := d_ng2(11 downto 0) or (11 downto 0 => d_ng2(12));
                d_gs <= f_s(v_u) - f_s(d_g0);
                d_g0 <= v_u;
            else
                d_t  <= unsigned(signed(d_t) + resize(d_ts, 15));
                d_gi <= unsigned(signed(d_gi) + resize(d_gs, 15));
            end if;
            if f = 3 then
                d_nl <= d_n4 & "000";
                d_nd <= resize(d_n3, 9) - resize(d_n4, 9);
            else
                d_nl <= d_nl + resize(d_nd, 11);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Tables written by the processor (">ta" table and place, ">tl" low half, ">tw" write): 0 line starts, 1 steps (the step across
    -- with the cloth's print in its three low bits), 2 a cloth's sheen, 4 falloff from an edge, 5 the colours
    ---------------------------------------------------------------------------
    p_rsa : process(clk)
    begin
        if rising_edge(clk) then
            if w_tw = '1' and s_ta(11 downto 9) = 0 and s_ta(0) = '0' then
                r_sa(to_integer(resize(s_ta(4 downto 1), 8))) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_saq <= r_sa(to_integer(resize(unsigned'(d_bk & a_k(79)), 8)));
        end if;
    end process;

    p_rsl : process(clk)
    begin
        if rising_edge(clk) then
            if w_tw = '1' and s_ta(11 downto 9) = 0 and s_ta(0) = '1' then
                r_sl(to_integer(resize(s_ta(4 downto 1), 8))) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_slq <= r_sl(to_integer(resize(unsigned'(d_bk & a_k(79)), 8)));
        end if;
    end process;

    p_rca : process(clk)
    begin
        if rising_edge(clk) then
            if w_tw = '1' and s_ta(11 downto 9) = 1 and s_ta(0) = '0' then
                r_ca(to_integer(resize(s_ta(3 downto 1), 8))) <= std_logic_vector(c_a(15 downto 3)) & s_th(2 downto 0);
            end if;
            s_caq <= r_ca(to_integer(resize(a_k(78), 8)));
        end if;
    end process;

    p_rcl : process(clk)
    begin
        if rising_edge(clk) then
            if w_tw = '1' and s_ta(11 downto 9) = 1 and s_ta(0) = '1' then
                r_cl(to_integer(resize(s_ta(3 downto 1), 8))) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_clq <= r_cl(to_integer(resize(a_k(78), 8)));
        end if;
    end process;

    p_rck : process(clk)
    begin
        if rising_edge(clk) then
            if w_tw = '1' and s_ta(11 downto 9) = 2 then
                r_ck(to_integer(resize(s_ta(2 downto 0), 8))) <= std_logic_vector(c_a(15 downto 8)) & s_th;
            end if;
            s_ckq <= r_ck(to_integer(resize(a_k(87), 8)));
        end if;
    end process;

    p_red : process(clk)
    begin
        if rising_edge(clk) then
            if w_tw = '1' and s_ta(11 downto 9) = 4 then
                r_ed(to_integer(s_ta(7 downto 0))) <= std_logic_vector(c_a(15 downto 8)) & s_th;
            end if;
            s_edq <= r_ed(to_integer(a84_ea));
        end if;
    end process;

    -- the colours; from word 64 on it is the fourth page of the processor's program, read in the vertical blanking
    c_coa <= c_pc(7 downto 0) when s_nav(10) = '1' else "00" & q95_ca;

    p_rco : process(clk)
    begin
        if rising_edge(clk) then
            if w_tw = '1' and s_ta(11 downto 9) = 5 then
                r_col(to_integer(resize(s_ta(5 downto 0), 8))) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_coq <= r_col(to_integer(c_coa));
        end if;
    end process;

    p_rgo : process(clk)
    begin
        if rising_edge(clk) then
            s_goq <= r_go(to_integer(unsigned'(q95_gd & q95_i)));
        end if;
    end process;

    p_rtx : process(clk)
    begin
        if rising_edge(clk) then
            s_txq <= r_tx(to_integer(h84_a));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Tones and edges. The brightness times the number of pieces; where the lines between tones would crowd they are taken two or
    -- four at a time, and a line about to be dropped fades first. One product gives the pixels to the line below, the rest of the
    -- tone's width those to the line above; a second one where the cloth ends in a piece that is only partly tucked in. Even pixels
    -- then look up the lower edge, odd ones the upper edge, and each pixel is summed with the one before it.
    ---------------------------------------------------------------------------
    p_ton : process(clk)
        variable v_p  : signed(17 downto 0);
        variable v_f  : unsigned(5 downto 0);
        variable v_t  : unsigned(2 downto 0);
        variable v_n1 : unsigned(3 downto 0);
        variable v_hi : unsigned(3 downto 0);
        variable v_b, v_top : std_logic;
        variable v_cd : signed(10 downto 0);
        variable v_fc : unsigned(5 downto 0);
        variable v_e  : signed(19 downto 0);
        variable v_bare, v_part : std_logic;
        variable v_nd : unsigned(11 downto 0);
        variable v_ws : unsigned(11 downto 0);
        variable v_s7 : unsigned(6 downto 0);
        variable v_da : unsigned(3 downto 0);
        variable v_s2 : std_logic;
        variable v_db : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            -- t74
            v_p    := f_mul(f_s(d_t(14 downto 2)), s_n);
            a74_tn <= unsigned(v_p(15 downto 0));
            a74_w  <= d_gi(14 downto 3);
            -- t75: under 11 pixels a tone four are taken together, under 22 two
            if a74_w < 88 then
                a75_lo <= a74_tn(15) & "00";
                a75_m  <= "100";
                a75_u  <= a74_tn(14 downto 4);
                a75_w  <= a74_w(9 downto 0) & "00";
            elsif a74_w < 176 then
                a75_lo <= a74_tn(15 downto 14) & '0';
                a75_m  <= "010";
                a75_u  <= a74_tn(13 downto 3);
                a75_w  <= a74_w(10 downto 0) & '0';
            else
                a75_lo <= a74_tn(15 downto 13);
                a75_m  <= "001";
                a75_u  <= a74_tn(12 downto 2);
                a75_w  <= a74_w;
            end if;
            a75_jo <= f_thin(a74_w(11 downto 4));
            a75_jt <= f_thin(a74_w(11 downto 3));
            -- t76: the tone, which lines it has, how much of them is left
            v_n1 := s_n - 1;
            v_hi := resize(a75_lo, 4) + resize(a75_m, 4);
            v_t  := a75_lo or (a75_m - 1);
            if a75_lo = 0 then
                v_t := "000";
            elsif resize(v_t, 4) > v_n1 then
                v_t := v_n1(2 downto 0);
            end if;
            a_l(76) <= v_t;
            v_b := '0';
            if a75_lo /= 0 then
                v_b := '1';
            end if;
            v_top := '0';
            if v_hi < s_n then
                v_top := '1';
            end if;
            a_x1(76) <= v_b;
            a_x2(76) <= v_top;
            if a75_lo(0) = '1' then
                a_t1(76) <= a75_jo;
            elsif a75_lo(1) = '1' then
                a_t1(76) <= a75_jt;
            else
                a_t1(76) <= "111";
            end if;
            if v_hi(0) = '1' then
                a_t2(76) <= a75_jo;
            elsif v_hi(1) = '1' then
                a_t2(76) <= a75_jt;
            else
                a_t2(76) <= "111";
            end if;
            a76_u <= a75_u;
            a76_w <= a75_w;
            -- P12: the pieces are tucked in from the dark end; the one the count stands in is covered up to that share of its width
            v_cd := signed(resize(s_cv, 11)) - signed(shift_left(resize(a75_lo, 11), 6));
            case a75_m is
                when "001"  => v_fc := unsigned(v_cd(5 downto 0));
                when "010"  => v_fc := unsigned(v_cd(6 downto 1));
                when others => v_fc := unsigned(v_cd(7 downto 2));
            end case;
            if v_cd(10) = '1' then
                v_fc := (others => '0');
            end if;
            a_full(76) <= '0';
            if s_cv >= shift_left(resize(v_hi, 10), 6) then
                a_full(76) <= '1';
            end if;
            a76_fc <= v_fc;
            a_fz(76) <= '0';
            if v_fc = 0 then
                a_fz(76) <= '1';
            end if;
            -- t77 .. t79: pixels to the line below = how far up x the width; to the cloth's edge = the covered share x the width
            a77_p0 <= f_mul(f_s(a76_u), a76_w(2 downto 0));
            a77_p1 <= f_mul(f_s(a76_u), a76_w(5 downto 3));
            a77_p2 <= f_mul(f_s(a76_u), a76_w(8 downto 6));
            a77_p3 <= f_mul(f_s(a76_u), a76_w(11 downto 9));
            a77_q0 <= f_mul(f_s(a76_w), a76_fc(2 downto 0));
            a77_q1 <= f_mul(f_s(a76_w), a76_fc(5 downto 3));
            a77_w  <= a76_w;
            a78_s0 <= resize(a77_p0, 19) + shift_left(resize(a77_p1, 19), 3);
            a78_s1 <= resize(a77_p2, 19) + shift_left(resize(a77_p3, 19), 3);
            a78_f  <= resize(a77_q0, 19) + shift_left(resize(a77_q1, 19), 3);
            a78_w  <= a77_w;
            v_e    := resize(a78_s1, 20) + resize(a78_s0(18 downto 6), 20);
            a79_e  <= unsigned(v_e(16 downto 5));
            a79_f  <= unsigned(a78_f(17 downto 6));
            a79_w  <= a78_w;
            -- t80
            a80_e  <= a79_e;
            a80_r  <= a79_w - a79_e;
            a80_d  <= signed(resize(a79_e, 13)) - signed(resize(a79_f, 13));
            a80_f  <= a79_f;
            a80_w  <= a79_w;
            -- t81: the two edges of this place. Beyond the cloth's edge the board is bare; on the cloth that edge is its upper one
            v_bare := not a_full(80) and not a80_d(12);
            v_part := not a_full(80) and a80_d(12);
            a_bare(81) <= v_bare;
            a81_e1 <= a80_e(9 downto 0);
            a81_x1 <= a_x1(80);
            if a80_e(11 downto 10) /= 0 then
                a81_x1 <= '0';
            end if;
            a81_t1 <= a_t1(80);
            v_nd := unsigned(not a80_d(11 downto 0));
            if v_part = '1' then
                a81_e2 <= v_nd(9 downto 0);
                a81_x2 <= '1';
                if v_nd(11 downto 10) /= 0 then
                    a81_x2 <= '0';
                end if;
                a81_t2 <= "111";
            else
                a81_e2 <= a80_r(9 downto 0);
                a81_x2 <= a_x2(80);
                if a80_r(11 downto 10) /= 0 then
                    a81_x2 <= '0';
                end if;
                a81_t2 <= a_t2(80);
            end if;
            -- a piece too thin to hold cloth (under 11 pixels) is all groove; on the board the cloth throws a shadow. Two small
            -- things ride along as a little more or less dark: the board is lighter under light tones, a cloth toward its upper line
            v_ws := a80_w;
            if v_part = '1' then
                v_ws := a80_f;
            end if;
            v_db := (others => '0');
            if v_bare = '1' then
                v_da := to_unsigned(C_BT(to_integer(a_l(80))), 4);
                if a80_d(11 downto 8) = 0 and a_fz(80) = '0' then
                    v_db := to_unsigned(C_SH(to_integer(unsigned(a80_d(7 downto 3)))), 7);
                end if;
            else
                v_da := to_unsigned(C_UP(to_integer(a_fr(80))), 4);
                if a_x1(80) = '1' and (v_part = '1' or a_x2(80) = '1') and v_ws < 88 then
                    v_s7 := 88 - v_ws(6 downto 0);
                    if v_s7 > 48 then
                        v_s7 := to_unsigned(48, 7);
                    end if;
                    v_db := shift_left(v_s7, 1);
                end if;
            end if;
            a_dk(81) <= v_db + v_da;
            v_f := a80_w(11 downto 6);                                          -- 88 .. 152 pixels a tone: the padding goes
            if v_f >= 19 then
                a_fl(81) <= "0000";
            elsif v_f <= 11 then
                a_fl(81) <= "1000";
            else
                a_fl(81) <= resize(19 - v_f, 4);
            end if;
            -- t82: even pixels take the lower edge, odd ones the upper edge; a pixel within one pixel of an edge takes that one, so
            -- that the two pixels either side of a seam both give the seam, whichever of them is the odd one
            v_s2 := r_od;
            if a81_x1 = '1' and a81_e1(9 downto 3) = 0 then
                v_s2 := '0';
            elsif a81_x2 = '1' and a81_e2(9 downto 3) = 0 then
                v_s2 := '1';
            end if;
            a_s2(82) <= v_s2;
            if v_s2 = '0' then
                a82_e <= a81_e1;
                a82_x <= a81_x1;
                a82_t <= a81_t1;
            else
                a82_e <= a81_e2;
                a82_x <= a81_x2;
                a82_t <= a81_t2;
            end if;
            a_fl(82) <= a_fl(81);
            -- t83: how much of that line is left, for the padding and for the groove; the place in the falloff table: up to
            -- 32 pixels in steps of 1/4, beyond in steps of one
            a_fg(83) <= '0';
            if a82_x = '0' then
                a_fx(83) <= "0000";
            elsif a82_t = "111" then
                a_fx(83) <= a_fl(82);
                a_fg(83) <= '1';
            else
                a_fx(83) <= '0' & a82_t;
            end if;
            if a82_e(9 downto 8) = 0 then
                a83_ea <= '0' & a82_e(7 downto 1);
            else
                a83_ea <= '1' & a82_e(9 downto 3);
            end if;
            a84_ea <= a83_ea;

            a_l(77 to 80)    <= a_l(76 to 79);
            a_fr(76)         <= a75_u(10 downto 7);
            a_fr(77 to 80)   <= a_fr(76 to 79);
            a_t1(77 to 80)   <= a_t1(76 to 79);
            a_t2(77 to 80)   <= a_t2(76 to 79);
            a_x1(77 to 80)   <= a_x1(76 to 79);
            a_x2(77 to 80)   <= a_x2(76 to 79);
            a_full(77 to 80) <= a_full(76 to 79);
            a_fz(77 to 80)   <= a_fz(76 to 79);
            a_bare(82 to 94) <= a_bare(81 to 93);
            a_dk(82 to 86)   <= a_dk(81 to 85);
            a_fx(84 to 86)   <= a_fx(83 to 85);
            a_fg(84 to 86)   <= a_fg(83 to 85);
            a_s2(83 to 89)   <= a_s2(82 to 88);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The print. The cloth of the tone; texel across = the cloth's line start + x times its step, likewise down (the processor
    -- makes both for every cloth: its direction, K3, S10); the whole parts, folded, are the address in the print ROM.
    ---------------------------------------------------------------------------
    p_prt : process(clk)
        variable v_a  : signed(13 downto 0);
        variable v_b  : signed(15 downto 0);
        variable v_c  : signed(14 downto 0);
        variable v_d  : signed(10 downto 0);
        variable v_by : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            k_end <= p_av(C_E + 1) and not p_av(C_E);
            -- the pixel's number: two bits of it at t76, all of it at t80; whether the pixel at t81 is an odd one (this runs on
            -- after the line, so a later stage can take it too: the pixel at t(81 + 2 n) is as odd as this one)
            if p_av(76) = '0' then
                r_px <= "00";
            else
                r_px <= r_px + 1;
            end if;
            if p_av(80) = '0' then
                r_x <= (others => '0');
            else
                r_x <= r_x + 1;
            end if;
            if p_av(80) = '1' and p_av(81) = '0' then
                r_od <= '0';
            else
                r_od <= not r_od;
            end if;
            -- t77, t78: the cloth. S8 deals the cloths out in another order, dark and light by turns
            if s_sw(1) = '1' then
                a77_k <= to_unsigned(C_DEAL(to_integer(a_l(76))), 3);
            else
                a77_k <= f_map(a_l(76), s_n);
            end if;
            a_k(78) <= a77_k;
            a_k(79 to 94) <= a_k(78 to 93);
            -- damask: the piece goes from its ground colour to its motif colour, one or the other a pixel
            v_by := n_ly & r_px;
            a_dp(77) <= '0';
            if a_fr(76) > C_BAY(to_integer(v_by)) then
                a_dp(77) <= '1';
            end if;
            a_dp(78 to 94) <= a_dp(77 to 93);
            -- t80: this cloth's step a pixel (2048 = a texel) and its print; where its line starts (1/128 texel) comes a clock later,
            -- straight from its table into the sum
            h80_cu   <= signed(s_caq(15 downto 3));
            h80_cv   <= signed(s_clq(15 downto 3));
            c_pr(80) <= unsigned(s_caq(2 downto 0));
            c_pr(81 to 83) <= c_pr(80 to 82);
            -- t81 .. t83: start + x times the step, 128 texels round. The pixel's number three bits at a time; each part keeps
            -- only the bits of the step that can still move the sum by 1/128 texel
            v_a    := f_mul(h80_cu(12 downto 2), r_x(2 downto 0));
            h81_u0 <= unsigned(resize(v_a(13 downto 2), 14));
            v_b    := f_mul(h80_cu, r_x(5 downto 3));
            h81_u1 <= unsigned(v_b(14 downto 1));
            v_c    := f_mul(h80_cu(11 downto 0), r_x(8 downto 6));
            h81_u2 <= unsigned(v_c(11 downto 0)) & "00";
            v_d    := f_mul(h80_cu(8 downto 0), r_x(10 downto 9));
            h81_u3 <= (unsigned(v_d(8 downto 0)) & "00000") + unsigned(s_saq(15 downto 2));
            h82_ua <= h81_u0 + h81_u1;
            h82_ub <= h81_u2 + h81_u3;
            h83_u  <= h82_ua + h82_ub;
            v_a    := f_mul(h80_cv(12 downto 2), r_x(2 downto 0));
            h81_v0 <= unsigned(resize(v_a(13 downto 2), 14));
            v_b    := f_mul(h80_cv, r_x(5 downto 3));
            h81_v1 <= unsigned(v_b(14 downto 1));
            v_c    := f_mul(h80_cv(11 downto 0), r_x(8 downto 6));
            h81_v2 <= unsigned(v_c(11 downto 0)) & "00";
            v_d    := f_mul(h80_cv(8 downto 0), r_x(10 downto 9));
            h81_v3 <= (unsigned(v_d(8 downto 0)) & "00000") + unsigned(s_slq(15 downto 2));
            h82_va <= h81_v0 + h81_v1;
            h82_vb <= h81_v2 + h81_v3;
            h83_v  <= h82_va + h82_vb;
            -- t89: the cloth's sheen under the lamp
            c89_sh <= unsigned(s_ckq(15 downto 8));
            -- t84: the address; t86: ground, motif, detail or gold thread
            h84_a <= f_fold(c_pr(83), h83_u(13 downto 7), h83_v(13 downto 7));
            c_cls(86) <= unsigned(s_txq);
            c_cls(87 to 94) <= c_cls(86 to 93);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Grain: a chance for every 2 x 2 pixels (the cloth's) and one a pixel (the gold thread's sparkle), from a shift register that
    -- is set anew from the number of the pair of lines and run a fixed count before the line
    ---------------------------------------------------------------------------
    p_grn : process(clk)
    begin
        if rising_edge(clk) then
            n_ld <= k_end or s_fld;
            if s_fld = '1' then
                n_pr <= (others => '0');
                n_lp <= '0';
                n_ly <= "00";
            elsif k_end = '1' then
                n_lp <= not n_lp;
                n_ly <= n_ly + 1;
                if n_lp = '1' then
                    n_pr <= n_pr + 1;
                end if;
            end if;
            if n_ld = '1' then
                n_l  <= '1' & std_logic_vector(n_pr) & "101101";
                n_wu <= (others => '1');
                n_ph <= '0';
            elsif n_wu /= 0 then
                n_l  <= f_lfsr(n_l);
                n_wu <= n_wu - 1;
            elsif p_av(91) = '1' then
                n_ph <= not n_ph;
                if n_ph = '1' then
                    n_l <= f_lfsr(n_l);
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Light, in 1/256. What the falloff table says for the edge (padding x, groove c) times how much of the line is left, x times the
    -- slope's lean to the lamp; both sides of the piece together: the padding's light S, the grooves K. The gleam comes from S.
    --   cloth   .45 + .15 sheen + .09 how far up (inside K) + S + gleam (more with the sheen) - K + grain
    --   gold    .30 + .38 sheen + .88 S + .44 of the plain gleam - K + sparkle
    --   board   .59 + the tone (inside K) + S / 4 (from the cut itself) - K / 2 - the cloth's shadow
    ---------------------------------------------------------------------------
    p_lgt : process(clk)
        variable v_o   : unsigned(7 downto 0);
        variable v_m13 : signed(12 downto 0);
        variable v_ma, v_mb : signed(8 downto 0);
        variable v_m12 : signed(11 downto 0);
        variable v_m   : signed(14 downto 0);
        variable v_g   : signed(12 downto 0);
        variable v_gold : std_logic;
        variable v_dm  : signed(5 downto 0);
        variable v_x   : signed(9 downto 0);
        variable v_k   : unsigned(9 downto 0);
        variable v_e   : signed(7 downto 0);
        variable v_gr  : signed(7 downto 0);
        variable v_sp  : std_logic_vector(5 downto 0);
        variable v_h   : signed(12 downto 0);
        variable v_l   : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- t86
            l86_x <= unsigned(s_edq(15 downto 8));
            l86_c <= unsigned(s_edq(7 downto 0));
            l86_n <= d_nl(10 downto 3);
            -- t87
            v_o := l86_x;
            if a_bare(86) = '1' then
                v_o := l86_c;
            end if;
            v_m13 := f_mul(f_s(v_o), a_fx(86));
            l87_x <= unsigned(v_m13(10 downto 3));
            v_m12 := f_mul(f_s(l86_c), a_fx(86)(2 downto 0));
            v_o   := unsigned(v_m12(10 downto 3));
            if a_fg(86) = '1' then
                v_o := l86_c;
            end if;
            l87_c <= resize(v_o, 9) + a_dk(86);
            l87_n <= l86_n;
            -- t88, t89: times the lean (64 = 1)
            l88_l <= f_mul(f_s(l87_x), unsigned(l87_n(3 downto 0)));
            l88_h <= f_muls(f_s(l87_x), l87_n(7 downto 4));
            l88_c <= l87_c;
            v_m   := shift_left(resize(l88_h, 15), 4) + resize(l88_l, 15);
            l89_m <= v_m(14 downto 6);
            l89_c <= l88_c;
            -- t90: this pixel and the one before it are the two sides: + from an upper edge, - from a lower one (turned round
            -- bit by bit: 1/256 short)
            if p_av(89) = '0' then
                l90_mp <= (others => '0');
                l90_cp <= (others => '0');
                l90_s2 <= '1';
            else
                l90_mp <= l89_m;
                l90_cp <= l89_c;
                l90_s2 <= a_s2(89);
            end if;
            v_ma  := l89_m xor (8 downto 0 => not a_s2(89));
            v_mb  := l90_mp xor (8 downto 0 => not l90_s2);
            l90_s <= resize(v_ma, 10) + resize(v_mb, 10);
            l90_k <= resize(l89_c, 10) + resize(l90_cp, 10);
            -- what is always there: the sheen of the whole piece under the lamp
            l90_bc <= to_unsigned(138, 8) + c89_sh(7 downto 3) + c89_sh(7 downto 5);
            l90_bg <= to_unsigned(88, 8) + c89_sh(7 downto 2) + c89_sh(7 downto 3);
            l90_gs <= c89_sh(7 downto 5);
            v_dm   := signed(unsigned'((not c89_sh(7)) & c89_sh(6 downto 2)));
            if v_dm(5 downto 3) = "000" then                                    -- damask: never less than a quarter either way
                v_dm := "001000";
            elsif v_dm(5 downto 3) = "111" then
                v_dm := "111000";
            end if;
            l90_dm <= v_dm;
            -- t91: the gleam on the shoulder that faces the lamp: 3.5 S - .28
            v_g := shift_left(resize(l90_s, 13), 2) - resize(shift_right(l90_s, 1), 13) - 72;
            if v_g(12) = '1' or a_bare(90) = '1' then
                l91_g <= (others => '0');
            elsif v_g(11 downto 8) /= 0 then
                l91_g <= (others => '1');
            else
                l91_g <= unsigned(v_g(7 downto 0));
            end if;
            l91_s <= l90_s;
            l91_k <= l90_k;
            if a_bare(90) = '1' then
                l91_b <= to_unsigned(166, 9) - s_n;
            elsif c_cls(90) = "11" then
                l91_b <= resize(l90_bg, 9);
            else
                l91_b <= resize(l90_bc, 9);
            end if;
            if c_cls(90) = "00" then
                l91_dm <= -(resize(shift_right(l90_dm, 2), 7) + resize(shift_right(l90_dm, 3), 7));
            else
                l91_dm <= resize(l90_dm, 7);
            end if;
            l91_gs <= l90_gs;
            -- t92: by what is here
            v_gold := '0';
            if c_cls(91) = "11" and a_bare(91) = '0' then
                v_gold := '1';
            end if;
            v_gr := resize(shift_right(signed(n_l(3 downto 0)), 1), 8);
            v_sp := n_l(9 downto 4);
            if r_od = '1' then
                v_sp := v_sp xor "101101";
            end if;
            if n_lp = '1' then
                v_sp := v_sp xor "010110";
            end if;
            if a_bare(91) = '1' then
                v_x := shift_right(l91_s, 2);
                v_k := shift_right(l91_k, 1);
                v_e := v_gr;
                l92_h  <= (others => '0');
                l92_gs <= "10000";
            elsif v_gold = '1' then
                v_x := l91_s - shift_right(l91_s, 3);
                v_k := l91_k;
                v_e := resize(signed(v_sp), 8);
                l92_h  <= resize(l91_g(7 downto 1), 7) - resize(l91_g(7 downto 4), 7);
                l92_gs <= "10000";
            else
                v_x := l91_s;
                v_k := l91_k;
                v_e := v_gr;
                if s_sw(2) = '1' then
                    v_e := v_gr + resize(l91_dm, 8);
                elsif c_cls(91) = "10" then
                    v_e := v_gr + 10;
                end if;
                l92_h  <= to_unsigned(C_GL(to_integer(l91_g(7 downto 3))), 7);
                l92_gs <= "01" & l91_gs;
            end if;
            l92_p <= resize(v_x, 12) - signed(resize(v_k, 12));
            l92_b <= signed(resize(l91_b, 10)) + resize(v_e, 10);
            -- t93, t94
            v_h   := f_mul(f_s(l92_h), l92_gs);
            l93_h <= unsigned(v_h(10 downto 4));
            l93_b <= resize(l92_b, 12) + l92_p;
            l94_l <= l93_b + signed(resize(l93_h, 12));
            -- t95: 128 steps; neighbours share a step between them
            v_l := l94_l;
            if (r_od xor n_lp) = '0' then
                v_l := l94_l + 1;
            end if;
            if v_l(11) = '1' then
                q95_i <= (others => '0');
            elsif v_l(10 downto 8) /= 0 then
                q95_i <= (others => '1');
            else
                q95_i <= unsigned(v_l(7 downto 1));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Colour: the cloth's colour for the print's class (or the gold, or the board) times the gain of the light's step (its upper four
    -- bits for Cb and Cr), plus its lift
    -- (deep shade below, the colour, then bleached a little by the gleam)
    ---------------------------------------------------------------------------
    p_col : process(clk)
        variable v_c  : unsigned(1 downto 0);
        variable v_y  : unsigned(16 downto 0);
        variable v_cm : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            -- t95: which colour
            v_c := c_cls(94);
            if s_sw(2) = '1' and c_cls(94) /= "11" then
                v_c := '0' & a_dp(94);
            end if;
            if a_bare(94) = '1' then
                q95_ca <= "100000";
            else
                q95_ca <= '0' & a_k(94) & v_c;
            end if;
            q95_gd <= '0';
            if c_cls(94) = "11" and a_bare(94) = '0' then
                q95_gd <= '1';
            end if;
            -- t97
            q97_g  <= unsigned(s_goq(15 downto 8));
            q97_o  <= unsigned(s_goq(7 downto 0));
            q97_y  <= unsigned(s_coq(15 downto 10)) & unsigned(s_coq(15 downto 14));
            q97_cb <= to_unsigned(C_CH(to_integer(unsigned(s_coq(8 downto 5)))), 7);
            q97_sb <= s_coq(9);
            q97_cr <= to_unsigned(C_CH(to_integer(unsigned(s_coq(3 downto 0)))), 7);
            q97_sr <= s_coq(4);
            -- t98, t99: times the gain (255 = 1)
            q98_yl <= f_mul(f_s(q97_y), q97_g(3 downto 0));
            q98_yh <= f_mul(f_s(q97_y), q97_g(7 downto 4));
            v_cm   := f_mul(f_s(q97_cb), q97_g(7 downto 4));
            q98_b  <= unsigned(v_cm(10 downto 2));
            v_cm   := f_mul(f_s(q97_cr), q97_g(7 downto 4));
            q98_r  <= unsigned(v_cm(10 downto 2));
            q98_o  <= q97_o;
            q98_sb <= q97_sb;
            q98_sr <= q97_sr;
            v_y    := shift_left(resize(unsigned(q98_yh), 17), 4) + resize(unsigned(q98_yl), 17);
            q99_y  <= resize(v_y(15 downto 6), 11) + shift_left(resize(q98_o, 11), 2);
            q99_b  <= q98_b;
            q99_r  <= q98_r;
            q99_sb <= q98_sb;
            q99_sr <= q98_sr;
            -- t100 (C_E)
            if q99_y(10) = '1' then
                s_ey <= (others => '1');
            else
                s_ey <= q99_y(9 downto 0);
            end if;
            if q99_sb = '1' then
                s_eu <= -signed(resize(q99_b, 10));
            else
                s_eu <= signed(resize(q99_b, 10));
            end if;
            if q99_sr = '1' then
                s_ev <= -signed(resize(q99_r, 10));
            else
                s_ev <= signed(resize(q99_r, 10));
            end if;
        end if;
    end process;

    p_rha : process(clk)
    begin
        if rising_edge(clk) then
            s_haq <= r_ha(to_integer(w_ab(9 downto 2)));
        end if;
    end process;

    p_rhb : process(clk)
    begin
        if rising_edge(clk) then
            s_hbq <= r_hb(to_integer(unsigned'(w_c(3) & w_ab(8 downto 2))));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Its own scene: a mountain with snow, the sun, bars of cloud, three rows of round hills. One cell every eight clocks, on the last line of a
    -- row of cells. Eight numbers go round in w_0 .. w_7 (the processor writes them during the line before); four of them step on by a cell:
    --   0 x from the mountain's middle   1 x from the sun's, or the hills' phase   2 x from the cloud's   3 y
    --   4 y in the circle or the hills   5 half the cloud's length                  6 where the mountain's light side begins   7 what is behind it all
    -- Shapes are slopes that start at their outline and stop at their tone: the lowest of its slopes makes a shape, the highest shape
    -- counts. The value for the cell that begins in block k (s_x = 8 k) is ready for block k + 2.
    ---------------------------------------------------------------------------
    p_own : process(clk)
        variable v_q  : unsigned(2 downto 0);
        variable v_st : unsigned(11 downto 0);
        variable v_sg : std_logic;
        variable v_x  : signed(11 downto 0);
        variable v_d  : unsigned(8 downto 0);
        variable v_bg, v_ng : std_logic;
        variable v_c  : unsigned(8 downto 0);
        variable v_t  : unsigned(7 downto 0);
        variable v_b  : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            v_q := s_x(2 downto 0);
            if s_x = 7 and r_lst = '1' then
                w_run <= '1';
            elsif k_end = '1' or s_fld = '1' then
                w_run <= '0';
            end if;
            v_st := (others => '0');
            case to_integer(v_q) is
                when 0 | 2 | 6 => v_st(4 downto 0) := s_cvx;
                when 1      =>
                    if w_c(3) = '1' then                                        -- a hill is 512, 431 or 341 pixels long
                        case to_integer(unsigned'(w_c(1 downto 0) & unsigned(s_vc))) is
                            when 0      => v_st := to_unsigned(16, 12);
                            when 1      => v_st := to_unsigned(24, 12);
                            when 2 | 3  => v_st := to_unsigned(32, 12);
                            when 4      => v_st := to_unsigned(19, 12);
                            when 5      => v_st := to_unsigned(29, 12);
                            when 6 | 7  => v_st := to_unsigned(38, 12);
                            when 8      => v_st := to_unsigned(24, 12);
                            when 9      => v_st := to_unsigned(36, 12);
                            when others => v_st := to_unsigned(48, 12);
                        end case;
                    else
                        v_st(4 downto 0) := s_cvx;
                    end if;
                when others => null;
            end case;
            if w_run = '1' then
                w_7 <= w_0 + v_st;
            else
                w_7 <= unsigned(c_a(11 downto 0));
            end if;
            if w_run = '1' or w_sc = '1' then
                w_0 <= w_1; w_1 <= w_2; w_2 <= w_3; w_3 <= w_4; w_4 <= w_5; w_5 <= w_6; w_6 <= w_7;
            else
                w_7 <= w_7;
            end if;
            if w_sc = '1' then
                w_c <= unsigned(c_a(15 downto 12));                             -- the last of the eight stays
            end if;

            -- how far to the side; the hills' phase is folded in the middle
            v_sg := w_0(11);
            if v_q = 2 then
                v_sg := w_0(10);                                                -- (the clouds come round every 2048 pixels)
            elsif v_q = 1 and w_c(3) = '1' then
                v_sg := w_0(9);
            end if;
            w_ab <= w_0(10 downto 0) xor (10 downto 0 => v_sg);
            if v_q = 0 then
                w_rt <= not w_0(11);
            end if;
            if v_q = 1 then
                w_fr <= w_ab(10);
            elsif v_q = 2 then
                w_fb <= (w_ab(10) or w_ab(9)) and not w_c(3);
            end if;
            -- distances: below the ridge, above the snow's edge, inside the cloud's end; square of the distance to the sun, or depth in a hill
            if v_q = 2 then
                h_r <= unsigned(s_haq);
            end if;
            h_b <= signed(s_hbq(11 downto 0));
            if v_q = 3 then
                w_dr <= signed(w_0) - signed(resize(unsigned'(h_r(15 downto 7) & '0'), 12));
                w_dl <= signed(w_2) - signed(resize(w_ab, 12));
            end if;
            if v_q = 4 then
                w_dz <= signed(resize(unsigned'(h_r(6 downto 0) & "00"), 12)) - w_dr;
                w_u  <= resize(signed(w_0), 13) + h_b;
            end if;
            -- the sun is a cone inside its circle. A light hill rises below its crest; where a dark row stands before a light one,
            -- the light one falls toward the dark row's crest instead
            if w_c(3) = '0' then
                w_f <= (others => '0');
                if w_u(12) = '1' then
                    w_f <= not unsigned(w_u(6 downto 0)) & "11";
                    if w_u(11 downto 7) /= "11111" then
                        w_f <= (others => '1');
                    end if;
                end if;
            elsif w_c(0) = '0' then
                if w_u(12) = '1' then
                    w_f <= (others => '0');
                elsif w_u(11 downto 9) /= 0 then
                    w_f <= (others => '1');
                else
                    w_f <= unsigned(w_u(8 downto 0));
                end if;
            else
                if w_u(12) = '0' then
                    w_f <= (others => '0');
                elsif w_u(11 downto 9) /= "111" then
                    w_f <= (others => '1');
                else
                    w_f <= not unsigned(w_u(8 downto 0));
                end if;
            end if;

            -- one slope a clock
            v_x := w_dr;
            if v_q = 0 then
                v_x := w_dz;
            elsif v_q = 2 then
                v_x := w_dl;
            end if;
            v_ng := v_x(11);
            if v_q /= 2 and (w_fr = '1' or (w_c(3) = '1' and (w_c(1) = '1' or w_c(0) = '1'))) then   -- too far out; hidden behind the first hills
                v_ng := '1';
            end if;
            case to_integer(v_q) is
                when 4 | 5 =>
                    if w_rt = '1' then
                        v_d  := unsigned(v_x(6 downto 0)) & "00";
                        v_bg := v_x(10) or v_x(9) or v_x(8) or v_x(7);
                    else
                        v_d  := unsigned(v_x(7 downto 0)) & '0';
                        v_bg := v_x(10) or v_x(9) or v_x(8);
                    end if;
                when others =>
                    v_d  := unsigned(v_x(5 downto 0)) & "000";
                    v_bg := v_x(10) or v_x(9) or v_x(8) or v_x(7) or v_x(6);
            end case;
            if v_q = 6 then
                v_d  := w_0(8 downto 0);
                v_bg := w_0(10) or w_0(9);
                v_ng := w_0(11);
            elsif v_q = 1 then
                v_d  := w_f;
                v_bg := '0';
                v_ng := w_fb;
            end if;
            w_d  <= v_d;
            w_bg <= v_bg;
            w_ng <= v_ng;
            -- the lowest: of this slope and the shape's tone, or of this one and the one before
            case to_integer(v_q) is
                when 5      => v_c := to_unsigned(154, 9);
                when 6      => v_c := to_unsigned(220, 9);
                when 0      => v_c := to_unsigned(410, 9);
                when 2      =>
                    if w_c(3) = '0' then
                        v_c := to_unsigned(476, 9);
                    elsif w_c(1) = '1' then
                        v_c := to_unsigned(287, 9);
                    else
                        v_c := to_unsigned(220, 9);
                    end if;
                when 3      =>
                    if w_c(0) = '1' then
                        v_c := to_unsigned(300, 9);
                    else
                        v_c := to_unsigned(372, 9);
                    end if;
                when others => v_c := w_m;
            end case;
            if w_ng = '1' then
                w_m <= (others => '0');
            elsif w_bg = '1' or w_d > v_c then
                w_m <= v_c;
            else
                w_m <= w_d;
            end if;
            -- the highest
            v_b := w_v;
            if v_q = 6 then
                v_b := w_1(8 downto 0);
            end if;
            w_v <= v_b;
            if (v_q = 6 or v_q = 0 or v_q = 2 or v_q = 3 or v_q = 4) and w_m > v_b then
                w_v <= w_m;
            end if;
            if v_q = 5 then
                s_hv <= w_v & "000";
            end if;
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
