-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Sukajan
-- Author:              czartroniks
--
-- The picture sewn on a silk souvenir jacket: every tone is a colour of thread laid in its own direction in satin
-- stitch, a twisted gold cord runs along the outlines, and bare silk in soft folds shows where nothing is sewn.
--
-- No frame memory. The picture is cut into cells of 8 pixels, smoothed (K5) and drawn again from them, which gives a
-- pixel's brightness T and its slope. T x tones (K1): the whole part is the tone, the rest / slope the pixels to the
-- outlines above and below. Outlines that would crowd are dropped, every second one or three of four.
--   thread    across = (x ty - y tx) / pitch, along = (x tx + y ty) / stitch: line starts from the processor + x times a step.
--             The row and the stitch each look up a chance: where the row's stitches start, a stitch's shade, when it goes in.
--   light     light round the thread + light along the arch of the stitch + a shine that needs both + the edge's shade.
--             The lamp (K2) is worked into small tables, made again a tone at a time in the vertical blanking.
--   colour    64 steps of light x 8 threads of the jacket (K4), three stops a ramp.
--
--   p_tid, p_gavid, p_in, p_rrs, p_osc, p_racc .. p_src, p_srv, p_dis, p_out   the way in and out: timing, input, Osc, cells,
--             smoothing, levels, the picture back from the cells (brightness, slope, lamp on the slope), output
--   p_cpu     a processor: once a field the knobs' glide, the lamp, all tables; once a line the threads', the silk's and the
--             own scene's places for the next line. Its program is in this file, in the lines that start with "--|"; the table r_pm
--             below them and the program's other two pages (in r_cr and r_p2) are made from those lines
--   p_ton     tone, pixels to the edges, how far an edge's shade reaches (a table)
--   p_crd     the cord: height, twist, shadow
--   p_thr     threads, all light added up, colour
--   p_slk     silk in folds (four sines, each bent by the ones before) or denim
--   p_own     its own scene for K6 at 0: mountain, sun, clouds and waves as slopes, one cell every eight clocks
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.
--   t73 (C_T)  d_t brightness, d_gi one over the slope, d_nl the lamp on the slope
--   t74 tone and rest   t75, t76 crowded outlines dropped   t77 .. t80 pixels to the outline below and above   t81 .. t84 their shade
--   t81 .. t89 the cord: place across it, height, twist, shadow, light
--   t78 .. t81 which row of thread   t82 .. t85 which stitch of the row   t86 .. t88 the light tables, the stitch's chance
--   t89 thread, cord or cloth   t90 .. t93 all light added up   t94, t95 the ramps   t96 (C_E) s_ey, s_eu, s_ev      C_E + 4 = data_out
-- Light is counted in 1/252: 252 = the brightest of the 64 steps (x 4).

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture sukajan of program_top is

    constant C_T   : natural := 73;            -- the stage of d_t, d_gi, d_nl
    constant C_E   : natural := 96;            -- the engine's last stage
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

    -- how much is left of a line that is about to be dropped, 0 .. 7: g = the tones' width, 12 = just dropped, 19 = all there
    function f_thin(g : unsigned) return unsigned is
        variable w : unsigned(g'length - 1 downto 0);
        variable v : unsigned(4 downto 0);
    begin
        w := g;
        v := w(4 downto 0);
        if w(w'high downto 5) /= 0 or v >= 19 then
            return "111";
        elsif v < 12 then
            return "000";
        end if;
        v := v - 12;
        return v(2 downto 0);
    end function;

    type t_i16 is array (0 to 15) of natural;
    type t_i32 is array (0 to 31) of natural;
    type t_s32 is array (0 to 31) of integer;
    -- the light on the cord by the place across it (with what is always there: its colours begin at 55), its shadow beyond the rim
    constant C_CZ : t_i32 := (172, 172, 172, 171, 171, 170, 170, 169, 168, 167, 166, 165, 163, 162, 160, 158,
                              156, 154, 152, 149, 147, 144, 140, 137, 133, 129, 124, 119, 113, 105, 97, 84);
    constant C_CS : t_i16 := (43, 42, 39, 35, 31, 26, 21, 17, 13, 9, 6, 4, 2, 1, 0, 0);
    -- its twist: light across the strands, light along them
    constant C_CC : t_s32 := (19, 19, 18, 16, 13, 11, 7, 4, 0, -4, -7, -11, -13, -16, -18, -19,
                              -19, -19, -18, -16, -13, -11, -7, -4, 0, 4, 7, 11, 13, 16, 18, 19);
    constant C_SN : t_s32 := (0, 7, 14, 21, 27, 31, 35, 37, 38, 37, 35, 31, 27, 21, 14, 7,
                              0, -7, -14, -21, -27, -31, -35, -37, -38, -37, -35, -31, -27, -21, -14, -7);
    -- the lamp's light along an edge from its light across it
    constant C_TL : t_i16 := (15, 15, 15, 15, 14, 14, 14, 13, 13, 12, 11, 10, 9, 8, 6, 3);
    -- the shine on a stitch, by the distance from its middle
    constant C_BS : t_i32 := (39, 39, 38, 37, 36, 35, 33, 31, 29, 27, 25, 23, 21, 19, 17, 15,
                              13, 11, 10, 8, 7, 6, 5, 4, 4, 3, 2, 2, 2, 1, 1, 1);
    -- a rib of the twill
    constant C_TW : t_i16 := (4, 12, 19, 25, 31, 37, 42, 46, 50, 53, 56, 58, 60, 62, 63, 63);

    -- the colour of a tone: with fewer tones they are spread over the jacket's set
    function f_col(l : unsigned(2 downto 0); n : unsigned(2 downto 0)) return unsigned is
        variable r : unsigned(2 downto 0);
    begin
        r := l;
        case to_integer(n) is
            when 3      => if l = 1 then r := "011"; elsif l = 2 then r := "101"; end if;
            when 4      => if l = 1 then r := "010"; elsif l = 2 then r := "100"; elsif l = 3 then r := "101"; end if;
            when 5      => if l = 2 then r := "011"; elsif l = 3 then r := "100"; elsif l = 4 then r := "101"; end if;
            when others => null;
        end case;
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

    type t_r8   is array (0 to 511)  of std_logic_vector(7 downto 0);
    signal r_sa  : t_r16  := (others => (others => '0'));   -- where a line starts across / along each tone's thread: bank, tone
    signal r_sl  : t_r16  := (others => (others => '0'));
    signal r_ca  : t_r16  := (others => (others => '0'));   -- the step a pixel, across / along
    signal r_cl  : t_r16  := (others => (others => '0'));
    signal r_la  : t_r16  := (others => (others => '0'));   -- light round the thread: tone, distance from its middle -> even part, odd part
    signal r_lb  : t_r16  := (others => (others => '0'));   -- light along the stitch: tone, place -> light, distance from the highlight
    signal r_ed  : t_r16  := (others => (others => '0'));   -- how things fall off from an edge: which edge, distance -> times the slope's light, plain
    signal r_py  : t_r8   := (others => (others => '0'));   -- the colours: tone, step -> Y, Cb, Cr
    signal r_pu  : t_r8   := (others => (others => '0'));
    signal r_pv  : t_r8   := (others => (others => '0'));
    -- the sizes a stored Cb or Cr can have, by its lower four bits; the fifth is the sign
    constant C_CH : t_i16 := (0, 1, 3, 7, 11, 15, 18, 21, 24, 29, 36, 42, 48, 56, 65, 75);
    function f_ch(c : std_logic_vector(4 downto 0)) return std_logic_vector is
        variable v : unsigned(7 downto 0);
    begin
        v := to_unsigned(C_CH(to_integer(unsigned(c(3 downto 0)))), 8) xor (7 downto 0 => c(4));
        return std_logic_vector(v) & x"00";
    end function;

    -- the constant ROM: 0 .. 191 the jackets' colours (Y 6 bits, Cb 5, Cr 5: jacket, thread, then steps 21, 42, 63 of its ramp; thread 0 is the
    -- cloth, 7 the cord), 192 .. 255 a quarter of a sine and the seventh power of (1 + sine) / 2, 256 .. 511 the second page of the program
    signal r_cr : t_pm := (   -- colours, sine, program
        x"20B4", x"4117", x"80B4", x"28B5", x"5D5A", x"9D7C", x"3878", x"7C9D", x"C49E", x"36CA", x"774E", x"A74D", x"5B48", x"AFCA", x"E7C5", x"7A62",
        x"E283", x"FC00", x"8621", x"EE01", x"FC00", x"3AC6", x"8B89", x"F2C3", x"1C91", x"3912", x"78B2", x"20F3", x"5196", x"8DB8", x"2A69", x"5ECE",
        x"92CE", x"3458", x"7C5C", x"C45E", x"5727", x"AFAA", x"EBA4", x"7683", x"DE83", x"FC00", x"8641", x"EA01", x"FC00", x"3AC6", x"8B89", x"F2C3",
        x"1881", x"3502", x"74A1", x"2896", x"611B", x"A53D", x"2466", x"54EB", x"950C", x"3A2A", x"7E6E", x"B22C", x"5B28", x"AFAA", x"EBA4", x"7A63",
        x"DE63", x"FC00", x"8622", x"EE01", x"FC00", x"3AC6", x"8B89", x"F2C3", x"1A13", x"3615", x"7A13", x"1E86", x"4B0B", x"874C", x"36E8", x"7F8D",
        x"B7AB", x"4F28", x"A3AB", x"DBA7", x"6304", x"C367", x"F743", x"7A62", x"E283", x"FC00", x"8621", x"EE00", x"FC00", x"3AC6", x"8B89", x"F2C3",
        x"18B2", x"3113", x"74D3", x"1CB3", x"4955", x"8176", x"2CD4", x"6D57", x"AD58", x"48B4", x"9D16", x"E496", x"6073", x"C493", x"FC00", x"7830",
        x"E800", x"FC00", x"8410", x"EC00", x"FC00", x"3451", x"9872", x"F2C3", x"1060", x"24A1", x"6C80", x"2122", x"51C4", x"89A6", x"2C8A", x"68CF",
        x"952E", x"489A", x"98FF", x"C91F", x"5F52", x"C3F3", x"EBE4", x"8241", x"EA20", x"FC00", x"8A00", x"EE00", x"FC00", x"3451", x"9872", x"F2C3",
        x"C2A4", x"E283", x"EA62", x"6E65", x"CA87", x"FC00", x"46AA", x"8B2D", x"BF2B", x"3878", x"789C", x"BC9D", x"24F3", x"5976", x"9597", x"1463",
        x"34A5", x"68C6", x"0C42", x"2463", x"5483", x"3AC6", x"8B89", x"F2C3", x"1820", x"3450", x"7850", x"2269", x"4ECE", x"82EF", x"3450", x"7451",
        x"BC72", x"5050", x"A851", x"F452", x"6830", x"D430", x"FC00", x"7C00", x"E800", x"FC00", x"8400", x"EC00", x"FC00", x"3451", x"9872", x"F2C3",
        x"0201", x"0502", x"0802", x"0B02", x"0E02", x"1103", x"1403", x"1704", x"1A04", x"1D05", x"2006", x"2307", x"2608", x"2909", x"2C0A", x"2F0B",
        x"320C", x"350E", x"380F", x"3A11", x"3D13", x"4015", x"4317", x"4519", x"481C", x"4A1E", x"4D21", x"4F24", x"5227", x"542A", x"562D", x"5931",
        x"5B34", x"5D38", x"5F3C", x"6140", x"6344", x"6548", x"674C", x"6950", x"6A55", x"6C59", x"6E5D", x"6F62", x"7166", x"726A", x"736F", x"7573",
        x"7677", x"777A", x"787E", x"7982", x"7A85", x"7B88", x"7C8B", x"7C8E", x"7D90", x"7D92", x"7E94", x"7E96", x"7F97", x"7F98", x"7F99", x"7F99",
        -- <<< page 1 of the processor's program
        x"00F8",  -- 768 suk    ld   s
        x"8284",  -- 769        st   >lx
        x"010B",  -- 770        ld   zero
        x"30F9",  -- 771        sub  s+1
        x"8282",  -- 772        st   >ly
        x"00E0",  -- 773        ld   h
        x"419D",  -- 774        mul  c10
        x"81E6",  -- 775        st   n0
        x"8248",  -- 776        st   >x8
        x"0D98",  -- 777        ld   rnt[x]
        x"8108",  -- 778        st   t
        x"020A",  -- 779        ld   <cls
        x"8310",  -- 780        st   >x
        x"0108",  -- 781        ld   t
        x"4DB4",  -- 782        mul  sx[x]
        x"8212",  -- 783        st   >rn
        x"00E3",  -- 784        ld   h+3
        x"419E",  -- 785        mul  c16
        x"8248",  -- 786        st   >x8
        x"0D58",  -- 787        ld   jw[x]
        x"81D6",  -- 788        st   jr
        x"5012",  -- 789        shr  9
        x"11E6",  -- 790        add  n0
        x"110E",  -- 791        add  three
        x"8228",  -- 792        st   >nr
        x"00E2",  -- 793        ld   h+2
        x"501A",  -- 794        shr  13
        x"8310",  -- 795        st   >x
        x"00E2",  -- 796        ld   h+2
        x"4DA4",  -- 797        mul  psl[x]
        x"1DB0",  -- 798        add  pic[x]
        x"81E6",  -- 799        st   f
        x"020A",  -- 800        ld   <cls
        x"8248",  -- 801        st   >x8
        x"0DA8",  -- 802        ld   fm[x]
        x"31E6",  -- 803        sub  f
        x"E327",  -- 804        jp   pit
        x"0DA8",  -- 805        ld   fm[x]
        x"81E6",  -- 806        st   f
        x"01E6",  -- 807 pit    ld   f                   ; a pixel across, a line down; the same along the thread, a stitch is 12.5 threads long
        x"4DB4",  -- 808        mul  sx[x]
        x"81D0",  -- 809        st   f1
        x"41FD",  -- 810        mul  cr2
        x"81D1",  -- 811        st   f1+1
        x"0D60",  -- 812        ld   dyt[x]
        x"81D7",  -- 813        st   dy
        x"01E6",  -- 814        ld   f
        x"41D7",  -- 815        mul  dy
        x"81D2",  -- 816        st   f2
        x"41FD",  -- 817        mul  cr2
        x"81D3",  -- 818        st   f2+1
        x"0111",  -- 819        ld   c512                ; every tone's steps ([x] follows the address)
        x"8244",  -- 820        st   >ta
        x"8248",  -- 821        st   >x8
        x"01EC",  -- 822        ld   c7
        x"8107",  -- 823 stp    st   xv
        x"01D2",  -- 824        ld   f2
        x"4D20",  -- 825        mul  tx[x]
        x"8D38",  -- 826        st   ia[x]
        x"01D3",  -- 827        ld   f2+1
        x"4D28",  -- 828        mul  ty[x]
        x"8D40",  -- 829        st   il[x]
        x"010B",  -- 830        ld   zero
        x"8D48",  -- 831        st   sa[x]
        x"8D50",  -- 832        st   sl[x]
        x"01D0",  -- 833        ld   f1
        x"4D28",  -- 834        mul  ty[x]
        x"8242",  -- 835        st   >tw
        x"01D1",  -- 836        ld   f1+1
        x"4D20",  -- 837        mul  tx[x]
        x"8242",  -- 838        st   >tw
        x"0107",  -- 839        ld   xv
        x"310C",  -- 840        sub  one
        x"E337",  -- 841        jp   stp
        x"00E7",  -- 842        ld   h5+3
        x"41F7",  -- 843        mul  c823
        x"8224",  -- 844        st   >fl
        x"00E7",  -- 845        ld   h5+3
        x"41ED",  -- 846        mul  c32k
        x"316F",  -- 847        sub  c6
        x"D352",  -- 848        jn   cw1
        x"010B",  -- 849        ld   zero
        x"117F",  -- 850 cw1    add  c26
        x"8222",  -- 851        st   >cw
        x"00E7",  -- 852        ld   h5+3
        x"3115",  -- 853        sub  c4000
        x"E358",  -- 854        jp   lo1
        x"010B",  -- 855        ld   zero
        x"81E6",  -- 856 lo1    st   qp                  ; q, 16384 = 1; loft = q + q q / 2
        x"41E6",  -- 857        mul  qp
        x"8108",  -- 858        st   t
        x"1108",  -- 859        add  t
        x"11E6",  -- 860        add  qp
        x"81D8",  -- 861        st   lo
        x"020B",  -- 862        ld   <ft
        x"810A",  -- 863 dr0    st   dv
        x"016F",  -- 864        ld   c6
        x"8107",  -- 865 dr1    st   xv
        x"8248",  -- 866        st   >x8
        x"0D80",  -- 867        ld   zp[x]
        x"1D88",  -- 868        add  zv[x]
        x"8D80",  -- 869        st   zp[x]
        x"0107",  -- 870        ld   xv
        x"310C",  -- 871        sub  one
        x"E361",  -- 872        jp   dr1
        x"010E",  -- 873        ld   three
        x"8107",  -- 874 dr2    st   xv
        x"8310",  -- 875        st   >x
        x"0DC4",  -- 876        ld   wa[x]
        x"1DC0",  -- 877        add  wr[x]
        x"8DC4",  -- 878        st   wa[x]
        x"8DC8",  -- 879        st   ws[x]
        x"0DBC",  -- 880        ld   wy[x]
        x"41D7",  -- 881        mul  dy
        x"8DCC",  -- 882        st   wi[x]
        x"0107",  -- 883        ld   xv
        x"310C",  -- 884        sub  one
        x"E36A",  -- 885        jp   dr2
        x"010A",  -- 886        ld   dv
        x"310D",  -- 887        sub  two
        x"E35F",  -- 888        jp   dr0
        x"020A",  -- 889        ld   <cls
        x"8310",  -- 890        st   >x
        x"0101",  -- 891        ld   r+1
        x"3113",  -- 892        sub  c4096
        x"4DB4",  -- 893        mul  sx[x]
        x"500A",  -- 894        shr  5
        x"8108",  -- 895        st   t
        x"0DB8",  -- 896        ld   x00[x]
        x"3108",  -- 897        sub  t
        x"81DD",  -- 898        st   x0
        x"31EF",  -- 899        sub  c700
        x"8190",  -- 900        st   en0
        x"31EF",  -- 901        sub  c700
        x"81DE",  -- 902        st   xs
        x"0D60",  -- 903        ld   dyt[x]
        x"5008",  -- 904        shr  4
        x"81D9",  -- 905        st   od
        x"11D9",  -- 906        add  od
        x"81DA",  -- 907        st   oy
        x"010C",  -- 908        ld   one
        x"81DC",  -- 909        st   os
        x"020C",  -- 910        ld   <pe                 ; jobs a field: 4 at 1080 lines, 3 at 720, 1 at SD
        x"316F",  -- 911        sub  c6
        x"81DB",  -- 912        st   zn                  ; (0 again when the last one is done: the own scene's first zone)
        x"01DF",  -- 913 lgt    ld   la
        x"8244",  -- 914        st   >ta
        x"01E0",  -- 915        ld   lf
        x"D396",  -- 916        jn   lcu
        x"C07F",  -- 917        jmp  lbt
        x"01E1",  -- 918 lcu    ld   tu                  ; g = 1.1 - .381 tu tu, 29000 = 1: threads that run toward the lamp are darker
        x"E39A",  -- 919        jp   la1
        x"010B",  -- 920        ld   zero
        x"31E1",  -- 921        sub  tu
        x"8108",  -- 922 la1    st   t
        x"4108",  -- 923        mul  t
        x"8108",  -- 924        st   t
        x"01F8",  -- 925        ld   c381
        x"4108",  -- 926        mul  t
        x"8108",  -- 927        st   t
        x"01FC",  -- 928        ld   cr1
        x"3108",  -- 929        sub  t
        x"81E6",  -- 930        st   g
        x"41F9",  -- 931        mul  c8072
        x"40FB",  -- 932        mul  s+3
        x"81E7",  -- 933        st   od_
        x"010B",  -- 934        ld   zero
        x"81E8",  -- 935        st   o
        x"01F0",  -- 936        ld   c1024
        x"81E9",  -- 937 la2    st   fa
        x"01E8",  -- 938        ld   o
        x"11E7",  -- 939        add  od_
        x"81E8",  -- 940        st   o
        x"8241",  -- 941        st   >tl
        x"01E9",  -- 942        ld   fa
        x"11E9",  -- 943        add  fa
        x"41E9",  -- 944        mul  fa
        x"41E9",  -- 945        mul  fa
        x"8108",  -- 946        st   t
        x"01FB",  -- 947        ld   cb
        x"3108",  -- 948        sub  t
        x"3108",  -- 949        sub  t
        x"41E6",  -- 950        mul  g
        x"11F3",  -- 951        add  c2560
        x"8242",  -- 952        st   >tw
        x"01E9",  -- 953        ld   fa
        x"1112",  -- 954        add  c2048
        x"81E9",  -- 955        st   fa
        x"01E9",  -- 956        ld   fa
        x"E3A9",  -- 957        jp   la2
        x"010B",  -- 958        ld   zero
        x"81E0",  -- 959        st   lf
        x"01DF",  -- 960        ld   la                  ; next tone
        x"119E",  -- 961        add  c16
        x"81DF",  -- 962        st   la
        x"31F1",  -- 963        sub  c1136
        x"D0B6",  -- 964        jn   las
        x"01F0",  -- 965        ld   c1024
        x"81DF",  -- 966        st   la
        x"C0B6",  -- 967        jmp  las
        x"01E5",  -- 968 pal    ld   pq                  ; 64 x thread: its colours, three stops of a ramp and 21 steps between them
        x"119F",  -- 969        add  c64
        x"81E5",  -- 970        st   pq
        x"3111",  -- 971        sub  c512
        x"D3CF",  -- 972        jn   pa0
        x"010B",  -- 973        ld   zero
        x"81E5",  -- 974        st   pq
        x"01F5",  -- 975 pa0    ld   c3584               ; Cr, Cb, Y
        x"81E6",  -- 976 pa1    st   pta
        x"11E5",  -- 977        add  pq
        x"8244",  -- 978        st   >ta
        x"5012",  -- 979        shr  9
        x"8310",  -- 980        st   >x
        x"01E5",  -- 981        ld   pq
        x"41F4",  -- 982        mul  c3072
        x"11D6",  -- 983        add  jr
        x"8230",  -- 984        st   >ra
        x"010B",  -- 985        ld   zero
        x"81E7",  -- 986        st   v
        x"010D",  -- 987        ld   two
        x"810A",  -- 988 pa2    st   dv
        x"0E0C",  -- 989        ld   <cf[x]
        x"31E7",  -- 990        sub  v
        x"8108",  -- 991        st   t
        x"01F4",  -- 992        ld   c3072
        x"4108",  -- 993        mul  t
        x"8108",  -- 994        st   t
        x"016F",  -- 995        ld   c6
        x"8107",  -- 996 pa3    st   xv
        x"01E7",  -- 997        ld   v
        x"8242",  -- 998        st   >tw
        x"1108",  -- 999        add  t
        x"8242",  -- 1000        st   >tw
        x"1108",  -- 1001        add  t
        x"8242",  -- 1002        st   >tw
        x"1108",  -- 1003        add  t
        x"81E7",  -- 1004        st   v
        x"0107",  -- 1005        ld   xv
        x"310C",  -- 1006        sub  one
        x"E3E4",  -- 1007        jp   pa3
        x"010A",  -- 1008        ld   dv
        x"310C",  -- 1009        sub  one
        x"E3DC",  -- 1010        jp   pa2
        x"01E7",  -- 1011        ld   v
        x"8242",  -- 1012        st   >tw
        x"01E6",  -- 1013        ld   pta
        x"3111",  -- 1014        sub  c512
        x"81E6",  -- 1015        st   pta
        x"31F3",  -- 1016        sub  c2560
        x"D2F7",  -- 1017        jn   fin
        x"01E6",  -- 1018        ld   pta
        x"C3D0",  -- 1019        jmp  pa1
        others => x"0000"
        -- >>> page 1
    );
    signal r_p2 : t_r16 := (   -- the program's third page
        -- <<< page 2 of the processor's program
        x"0105",  -- 512 start  ld   fc
        x"120B",  -- 513        add  <ft
        x"8105",  -- 514        st   fc
        x"8250",  -- 515        st   >ox
        x"5004",  -- 516        shr  2
        x"8281",  -- 517        st   >oy
        x"010E",  -- 518        ld   three
        x"8107",  -- 519 hold   st   xv
        x"8310",  -- 520        st   >x
        x"0E00",  -- 521        ld   <k1[x]
        x"3CE0",  -- 522        sub  h[x]
        x"8108",  -- 523        st   t
        x"E20F",  -- 524        jp   hold1
        x"010B",  -- 525        ld   zero
        x"3108",  -- 526        sub  t
        x"310F",  -- 527 hold1  sub  c128
        x"D213",  -- 528        jn   hold2
        x"0E00",  -- 529        ld   <k1[x]
        x"8CE0",  -- 530        st   h[x]
        x"0E04",  -- 531 hold2  ld   <k5[x]
        x"3CE4",  -- 532        sub  h5[x]
        x"8108",  -- 533        st   t
        x"E219",  -- 534        jp   hold3
        x"010B",  -- 535        ld   zero
        x"3108",  -- 536        sub  t
        x"310F",  -- 537 hold3  sub  c128
        x"D21D",  -- 538        jn   hold4
        x"0E04",  -- 539        ld   <k5[x]
        x"8CE4",  -- 540        st   h5[x]
        x"0107",  -- 541 hold4  ld   xv
        x"310C",  -- 542        sub  one
        x"E207",  -- 543        jp   hold
        x"0104",  -- 544        ld   ph
        x"501C",  -- 545        shr  14
        x"8310",  -- 546        st   >x                  ; bit 0: which bound, bit 1: in
        x"0208",  -- 547        ld   <n
        x"3209",  -- 548        sub  <en
        x"8108",  -- 549        st   t
        x"0104",  -- 550        ld   ph
        x"D232",  -- 551        jn   lin
        x"0108",  -- 552        ld   t
        x"D243",  -- 553        jn   lno
        x"04FC",  -- 554        ld   tg[b]
        x"3CE8",  -- 555        sub  st[x]
        x"84FC",  -- 556        st   tg[b]
        x"3112",  -- 557        sub  c2048
        x"E23D",  -- 558        jp   lyes
        x"0112",  -- 559        ld   c2048
        x"84FC",  -- 560        st   tg[b]
        x"C243",  -- 561        jmp  lno
        x"0108",  -- 562 lin    ld   t
        x"1208",  -- 563        add  <n
        x"E243",  -- 564        jp   lno
        x"00FC",  -- 565        ld   tg
        x"10FD",  -- 566        add  tg+1
        x"1CE8",  -- 567        add  st[x]
        x"3114",  -- 568        sub  cmax                ; never closer together than 0.21
        x"E243",  -- 569        jp   lno
        x"04FC",  -- 570        ld   tg[b]
        x"1CE8",  -- 571        add  st[x]
        x"84FC",  -- 572        st   tg[b]
        x"0CE8",  -- 573 lyes   ld   st[x]
        x"3113",  -- 574        sub  c4096
        x"E245",  -- 575        jp   lnext
        x"0CE8",  -- 576        ld   st[x]
        x"1CE8",  -- 577        add  st[x]
        x"C244",  -- 578        jmp  lset
        x"0111",  -- 579 lno    ld   c512
        x"8CE8",  -- 580 lset   st   st[x]
        x"0104",  -- 581 lnext  ld   ph                  ; the line for the next count
        x"1115",  -- 582        add  c4000
        x"8104",  -- 583        st   ph
        x"501C",  -- 584        shr  14
        x"8310",  -- 585        st   >x
        x"0104",  -- 586        ld   ph
        x"D24E",  -- 587        jn   lin2
        x"04FC",  -- 588        ld   tg[b]
        x"C250",  -- 589        jmp  lthr
        x"04FC",  -- 590 lin2   ld   tg[b]
        x"1CE8",  -- 591        add  st[x]
        x"8308",  -- 592 lthr   st   >thr
        x"00FC",  -- 593        ld   tg
        x"30FE",  -- 594        sub  us
        x"5006",  -- 595        shr  3
        x"10FE",  -- 596        add  us
        x"80FE",  -- 597        st   us
        x"00FD",  -- 598        ld   tg+1
        x"30FF",  -- 599        sub  us+1
        x"5006",  -- 600        shr  3
        x"10FF",  -- 601        add  us+1
        x"80FF",  -- 602        st   us+1
        x"0117",  -- 603        ld   c7fff
        x"30FE",  -- 604        sub  us
        x"30FF",  -- 605        sub  us+1
        x"8108",  -- 606        st   t
        x"500A",  -- 607        shr  5
        x"10FE",  -- 608        add  us
        x"8304",  -- 609        st   >low
        x"0108",  -- 610        ld   t
        x"5008",  -- 611        shr  4
        x"8100",  -- 612        st   r
        x"0108",  -- 613        ld   t
        x"3100",  -- 614        sub  r
        x"8100",  -- 615        st   r
        x"00E4",  -- 616        ld   h5
        x"3106",  -- 617        sub  e5
        x"5004",  -- 618        shr  2
        x"1106",  -- 619        add  e5
        x"8106",  -- 620        st   e5
        x"020A",  -- 621        ld   <cls
        x"8310",  -- 622        st   >x
        x"0106",  -- 623        ld   e5
        x"4CEC",  -- 624        mul  sm1[x]
        x"1CF0",  -- 625        add  sm0[x]
        x"8101",  -- 626        st   r+1
        x"3113",  -- 627        sub  c4096
        x"8290",  -- 628        st   >sh                 ; delay across: 16 (1/step - 1) pixels
        x"010C",  -- 629        ld   one
        x"8107",  -- 630 nw     st   xv
        x"8310",  -- 631        st   >x
        x"0502",  -- 632        ld   y[b]
        x"4500",  -- 633        mul  r[b]
        x"8108",  -- 634        st   t
        x"0113",  -- 635        ld   c4096
        x"3108",  -- 636        sub  t
        x"8108",  -- 637        st   t
        x"1108",  -- 638        add  t
        x"8108",  -- 639        st   t
        x"1108",  -- 640        add  t
        x"8108",  -- 641        st   t
        x"1108",  -- 642        add  t
        x"8108",  -- 643        st   t
        x"0502",  -- 644        ld   y[b]
        x"4108",  -- 645        mul  t
        x"8108",  -- 646        st   t
        x"1108",  -- 647        add  t
        x"8108",  -- 648        st   t
        x"1108",  -- 649        add  t
        x"8502",  -- 650        st   y[b]
        x"3113",  -- 651        sub  c4096
        x"E28F",  -- 652        jp   nw1
        x"0113",  -- 653        ld   c4096
        x"8502",  -- 654        st   y[b]
        x"0107",  -- 655 nw1    ld   xv
        x"310C",  -- 656        sub  one
        x"E276",  -- 657        jp   nw
        x"0103",  -- 658        ld   y+1
        x"1110",  -- 659        add  c256
        x"8301",  -- 660        st   >b
        x"00E5",  -- 661        ld   h6                  ; camera strength; the gain is 0 with it
        x"8288",  -- 662        st   >cam
        x"3111",  -- 663        sub  c512
        x"D29B",  -- 664        jn   gain
        x"0102",  -- 665        ld   y
        x"C29C",  -- 666        jmp  gain1
        x"010B",  -- 667 gain   ld   zero
        x"8302",  -- 668 gain1  st   >g
        x"00E1",  -- 669        ld   h+1
        x"3118",  -- 670        sub  cmid
        x"8108",  -- 671        st   t
        x"E2A3",  -- 672        jp   lamp1
        x"010B",  -- 673        ld   zero
        x"3108",  -- 674        sub  t
        x"3119",  -- 675 lamp1  sub  cdead
        x"E2A6",  -- 676        jp   lamp2
        x"010B",  -- 677        ld   zero
        x"810A",  -- 678 lamp2  st   dv
        x"410A",  -- 679        mul  dv
        x"5006",  -- 680        shr  3
        x"810A",  -- 681        st   dv
        x"020B",  -- 682        ld   <ft
        x"310D",  -- 683        sub  two
        x"D2B0",  -- 684        jn   lamp3
        x"010A",  -- 685        ld   dv
        x"110A",  -- 686        add  dv
        x"810A",  -- 687        st   dv
        x"0108",  -- 688 lamp3  ld   t
        x"D2B5",  -- 689        jn   swing
        x"00F4",  -- 690        ld   p
        x"110A",  -- 691        add  dv
        x"C2BD",  -- 692        jmp  lamp4
        x"00F6",  -- 693 swing  ld   p+2
        x"110A",  -- 694        add  dv
        x"80F6",  -- 695        st   p+2
        x"011A",  -- 696        ld   cswing              ; 67 degrees each way; the lamp eases to where the swing is
        x"40FA",  -- 697        mul  s+2
        x"30F4",  -- 698        sub  p
        x"5008",  -- 699        shr  4
        x"10F4",  -- 700        add  p
        x"80F4",  -- 701 lamp4  st   p
        x"1115",  -- 702        add  c4000
        x"80F5",  -- 703        st   p+1
        x"010E",  -- 704 sin0   ld   three
        x"8107",  -- 705 sine   st   xv
        x"8310",  -- 706        st   >x
        x"0CF4",  -- 707        ld   p[x]
        x"E2C6",  -- 708        jp   sine1
        x"1116",  -- 709        add  c8000
        x"8108",  -- 710 sine1  st   t                   ; u = t / 32768 along half a turn
        x"0117",  -- 711        ld   c7fff
        x"3108",  -- 712        sub  t
        x"8109",  -- 713        st   q
        x"0108",  -- 714        ld   t
        x"1108",  -- 715        add  t
        x"4109",  -- 716        mul  q                   ; u (1 - u), 32768 = 1
        x"8109",  -- 717        st   q
        x"1109",  -- 718        add  q
        x"8109",  -- 719        st   q
        x"1109",  -- 720        add  q
        x"8109",  -- 721        st   q                   ; v = 4 u (1 - u): the sine is close to v (3/4 + v/4)
        x"4109",  -- 722        mul  q
        x"8108",  -- 723        st   t
        x"0109",  -- 724        ld   q
        x"5002",  -- 725        shr  1
        x"1109",  -- 726        add  q
        x"1108",  -- 727        add  t
        x"5002",  -- 728        shr  1
        x"8CF8",  -- 729        st   s[x]
        x"0CF4",  -- 730        ld   p[x]
        x"E2DF",  -- 731        jp   sine2
        x"010B",  -- 732        ld   zero
        x"3CF8",  -- 733        sub  s[x]
        x"8CF8",  -- 734        st   s[x]
        x"0107",  -- 735 sine2  ld   xv
        x"310C",  -- 736        sub  one
        x"E2C1",  -- 737        jp   sine
        x"01DB",  -- 738        ld   zn                  ; negative: here again, for one more job
        x"D391",  -- 739        jn   lgt
        x"C300",  -- 740        jmp  suk
        x"01E0",  -- 741 job    ld   lf
        x"E3C8",  -- 742        jp   pal
        x"01E2",  -- 743        ld   eh
        x"310C",  -- 744        sub  one
        x"81E2",  -- 745        st   eh
        x"E0C2",  -- 746        jp   ed3
        x"010E",  -- 747        ld   three               ; the other edge, from its beginning
        x"81E2",  -- 748        st   eh
        x"01FB",  -- 749        ld   cb
        x"41D8",  -- 750        mul  lo
        x"81D4",  -- 751        st   ev
        x"81D5",  -- 752        st   ev+1
        x"010B",  -- 753        ld   zero
        x"31E3",  -- 754        sub  ek
        x"81E3",  -- 755        st   ek
        x"11F2",  -- 756        add  c2112
        x"81E4",  -- 757        st   ea
        x"C0C2",  -- 758        jmp  ed3
        x"01DB",  -- 759 fin    ld   zn
        x"110C",  -- 760        add  one
        x"81DB",  -- 761        st   zn
        x"D2C0",  -- 762        jn   sin0
        x"8244",  -- 763        st   >ta                 ; the line starts' table, its first half
        x"C001",  -- 764        jmp  wl1
        others => x"0000"
        -- >>> page 2
    );
    signal r_h1 : t_r16 := (   -- a row of thread: where its stitches start (1/256), a number to mix up its stitches
        x"19AE", x"6D53", x"D84E", x"4DF3", x"0D03", x"6645", x"CA23", x"0343", x"9A0A", x"D19F", x"336C", x"9FDD", x"E188", x"35CE", x"94D2", x"CBB3",
        x"7DA9", x"30E7", x"FD11", x"4D95", x"79C2", x"C2D1", x"10BA", x"5BAD", x"9DC6", x"D67F", x"3F61", x"AD39", x"7358", x"CF68", x"4F79", x"AF5B",
        x"2CED", x"9A80", x"D78C", x"0DB5", x"87AB", x"2194", x"F47C", x"B56A", x"0DAA", x"91FC", x"674F", x"1506", x"435D", x"DB98", x"8F08", x"087E",
        x"4A0F", x"821D", x"DF7B", x"4B90", x"BD3B", x"9282", x"6269", x"EC97", x"B23F", x"2E65", x"EB30", x"4E29", x"B48A", x"82DA", x"F13C", x"62C8",
        x"9862", x"E234", x"B15F", x"0DA5", x"743D", x"EEB1", x"41F0", x"B893", x"7FC0", x"D08F", x"92E5", x"2725", x"E7EB", x"9DEC", x"12FB", x"5576",
        x"DB0E", x"6CC3", x"9F3E", x"E304", x"29B2", x"A8F2", x"0FAF", x"8BA4", x"C7D8", x"1819", x"D848", x"541E", x"0E5A", x"7092", x"C7C4", x"5726",
        x"DD1A", x"9321", x"C5EA", x"6335", x"E4D0", x"3E2F", x"6842", x"E332", x"7C13", x"3FE9", x"A074", x"F678", x"2B38", x"8951", x"FC7A", x"368E",
        x"A7E0", x"1C52", x"BFF6", x"495C", x"8610", x"2B18", x"BB07", x"4A83", x"76DC", x"2181", x"A575", x"091B", x"5D57", x"9A41", x"D99E", x"3D05",
        x"BC55", x"F920", x"68CD", x"CFBD", x"9789", x"FD6E", x"546B", x"22B8", x"E19C", x"48B0", x"9C2E", x"F359", x"6173", x"15D5", x"8EC5", x"C316",
        x"48A8", x"E2B4", x"1B54", x"6996", x"2E4C", x"7CDB", x"B849", x"5017", x"7CE2", x"F0CB", x"4070", x"0BF7", x"CD71", x"523A", x"0EBE", x"6B91",
        x"B78B", x"2DEF", x"00F5", x"76B7", x"30A7", x"D60B", x"77A6", x"BA66", x"2CD4", x"FED6", x"6A50", x"23B6", x"EBA0", x"46FF", x"C7E1", x"7B9B",
        x"266F", x"EDBF", x"8AA2", x"C49A", x"65A3", x"DF1C", x"3747", x"C012", x"9237", x"49F9", x"B8F8", x"85B9", x"0D87", x"4E02", x"CFFA", x"93E6",
        x"5A9D", x"B94D", x"7CCA", x"D3D9", x"4BD7", x"780C", x"CD0D", x"FC60", x"9F77", x"696D", x"2563", x"D427", x"8C67", x"1EDE", x"79C7", x"DCDF",
        x"AAE4", x"5009", x"DAF4", x"8E2D", x"3F4B", x"7740", x"FC1F", x"4622", x"D9EE", x"135E", x"C3A1", x"3544", x"852B", x"DBBB", x"35E8", x"94AC",
        x"C601", x"6F85", x"EC8D", x"3D28", x"722C", x"AABC", x"4472", x"80E3", x"2736", x"F233", x"B2D3", x"49F1", x"E684", x"1346", x"5D99", x"F356",
        x"8E14", x"04FD", x"C3CF", x"1A2A", x"877D", x"B464", x"1ECC", x"764A", x"CD31", x"9015", x"63FE", x"E200", x"4086", x"1424", x"6BC1", x"AFC9");
    signal r_h2 : t_r16 := (   -- a stitch: when it goes in, its shade
        x"5110", x"3B0D", x"F307", x"1810", x"E713", x"6407", x"C515", x"C707", x"D7F6", x"10EB", x"BCFF", x"0710", x"5A10", x"DA0D", x"FE07", x"8413",
        x"5FFF", x"8BEB", x"71FF", x"0E01", x"BEF6", x"9A10", x"740D", x"3EF3", x"3D01", x"8AFC", x"1AF6", x"DD04", x"B701", x"7213", x"E0F3", x"F601",
        x"B6FC", x"7815", x"9F04", x"38FC", x"3F10", x"5813", x"DF10", x"EFEB", x"A4FF", x"120D", x"D30A", x"F5F9", x"D5F6", x"3615", x"6EEB", x"A815",
        x"AAF0", x"4704", x"9701", x"54F9", x"89F6", x"DBEB", x"68ED", x"530A", x"E107", x"25ED", x"4504", x"F804", x"81F9", x"3504", x"3215", x"D40D",
        x"2B10", x"EB0A", x"4301", x"24FC", x"01F3", x"A101", x"8801", x"D0FC", x"2E0A", x"A20D", x"66F3", x"F7EB", x"4CF3", x"B404", x"2D13", x"CAF0",
        x"9404", x"2AF0", x"3A15", x"C4EB", x"B110", x"9D0A", x"77ED", x"67F9", x"D9FC", x"59F9", x"7EEB", x"B801", x"F107", x"17FF", x"AFFC", x"8DF6",
        x"1BF3", x"C6F9", x"19EB", x"0AF0", x"B2F3", x"6D10", x"520D", x"EA07", x"A015", x"3904", x"CBFF", x"220D", x"FAED", x"CCED", x"85ED", x"C0F3",
        x"1EEB", x"14ED", x"9901", x"41FC", x"5D15", x"5C15", x"7B0A", x"46F0", x"28FC", x"4D07", x"E615", x"C215", x"A6EB", x"EC0A", x"75F9", x"7C15",
        x"D80D", x"7A15", x"E4F9", x"0CED", x"A3F6", x"D2FF", x"9513", x"93F3", x"5B07", x"79ED", x"AEF3", x"F4F0", x"630D", x"EEFF", x"48ED", x"1DF6",
        x"4B0D", x"87F9", x"EDFF", x"B307", x"9C0A", x"9B04", x"AB13", x"6C0D", x"09F0", x"83F9", x"3701", x"33ED", x"FB13", x"A7F0", x"6110", x"5013",
        x"8CED", x"82ED", x"65F9", x"56F9", x"E8FC", x"76ED", x"49F0", x"7D07", x"A5F6", x"4410", x"E90A", x"20FF", x"F0F0", x"3CFC", x"3104", x"8EF3",
        x"2113", x"A9F0", x"FE04", x"290D", x"1301", x"4FF9", x"6FF3", x"0813", x"80EB", x"90F3", x"CD13", x"2F10", x"ACF9", x"BF04", x"CFF0", x"0F15",
        x"C1FF", x"1F04", x"9207", x"8FF3", x"16F6", x"0BFC", x"42FF", x"8613", x"F90A", x"D101", x"E2ED", x"27F0", x"F2FF", x"BA07", x"B0EB", x"06ED",
        x"00F6", x"0413", x"E513", x"9107", x"96FC", x"C3F9", x"B504", x"BBF6", x"0304", x"6B07", x"D6EB", x"7010", x"5E0A", x"C80A", x"DEF0", x"C9FF",
        x"0210", x"7307", x"4AEB", x"26FC", x"BD15", x"CE01", x"B9EB", x"2CFC", x"E3F6", x"DCF3", x"98F6", x"6901", x"7FF0", x"3415", x"6AF9", x"570A",
        x"23FC", x"0D13", x"ADF3", x"4EF0", x"30F6", x"0501", x"620A", x"1C0D", x"600D", x"FCF6", x"1510", x"FD0A", x"9E0D", x"55FF", x"110A", x"40FF");
    signal r_ha : t_r16 := (   -- the mountain: foot of the ridge, foot of the snow's edge
        x"345F", x"345D", x"345B", x"3459", x"3457", x"3455", x"3453", x"3451", x"344F", x"344D", x"344B", x"3449", x"3546", x"3643", x"37C0", x"38BC",
        x"39BA", x"3AB6", x"3BB4", x"3D33", x"3E34", x"3F35", x"4036", x"4137", x"4238", x"4339", x"443A", x"453B", x"463C", x"473D", x"483E", x"493F",
        x"4A40", x"4B41", x"4C42", x"4D43", x"4E44", x"4F45", x"5042", x"513F", x"523C", x"5339", x"53B6", x"54B4", x"55B0", x"56AE", x"57AA", x"58A8",
        x"5925", x"5A22", x"5B1F", x"5C1C", x"5C9A", x"5D96", x"5E94", x"5F90", x"600F", x"6110", x"6211", x"6293", x"6394", x"6494", x"6516", x"6617",
        x"6718", x"679A", x"689A", x"691C", x"6A1D", x"6A9E", x"6BA0", x"6CA0", x"6D22", x"6E23", x"6EA4", x"6FA4", x"7021", x"711E", x"719C", x"7298",
        x"7316", x"7413", x"7490", x"750E", x"760B", x"7689", x"7786", x"7803", x"7900", x"7980", x"7A00", x"7B00", x"7B80", x"7C00", x"7D00", x"7D80",
        x"7E00", x"7F00", x"7F80", x"8000", x"8100", x"8180", x"8200", x"8280", x"8380", x"8400", x"8480", x"8500", x"8600", x"8680", x"8700", x"8780",
        x"8880", x"8900", x"8980", x"8A00", x"8A80", x"8B00", x"8C00", x"8C80", x"8D00", x"8D80", x"8E00", x"8E80", x"8F00", x"8F80", x"9080", x"9100",
        x"9180", x"9200", x"9280", x"9300", x"9380", x"9400", x"9480", x"9500", x"9580", x"9600", x"9680", x"9700", x"9780", x"9800", x"9880", x"9900",
        x"9980", x"9A00", x"9A80", x"9B00", x"9B80", x"9C00", x"9C80", x"9D00", x"9D80", x"9E00", x"9E80", x"9F00", x"9F80", x"9F80", x"A000", x"A080",
        x"A100", x"A180", x"A200", x"A280", x"A300", x"A380", x"A380", x"A400", x"A480", x"A500", x"A580", x"A600", x"A600", x"A680", x"A700", x"A780",
        x"A800", x"A800", x"A880", x"A900", x"A980", x"AA00", x"AA00", x"AA80", x"AB00", x"AB80", x"AB80", x"AC00", x"AC80", x"AD00", x"AD00", x"AD80",
        x"AE00", x"AE80", x"AE80", x"AF00", x"AF80", x"AF80", x"B000", x"B080", x"B100", x"B100", x"B180", x"B200", x"B200", x"B280", x"B300", x"B300",
        x"B380", x"B400", x"B400", x"B480", x"B500", x"B500", x"B580", x"B580", x"B600", x"B680", x"B680", x"B700", x"B700", x"B780", x"B800", x"B800",
        x"B880", x"B880", x"B900", x"B980", x"B980", x"BA00", x"BA00", x"BA80", x"BB00", x"BB00", x"BB80", x"BB80", x"BC00", x"BC00", x"BC80", x"BC80",
        x"BD00", x"BD00", x"BD80", x"BE00", x"BE00", x"BE80", x"BE80", x"BF00", x"BF00", x"BF80", x"BF80", x"C000", x"C000", x"C080", x"C080", x"C100");
    signal r_hb : t_r16 := (   -- the sun: squares; a wave's shape
        x"0000", x"0001", x"0002", x"0003", x"0005", x"0008", x"000B", x"000E", x"0012", x"0017", x"001C", x"0021", x"0027", x"002E", x"0035", x"003C",
        x"0044", x"004D", x"0056", x"005F", x"0069", x"0074", x"007F", x"008A", x"0096", x"00A3", x"00B0", x"00BD", x"00CB", x"00DA", x"00E9", x"00F8",
        x"0108", x"0119", x"012A", x"013B", x"014D", x"0160", x"0173", x"0186", x"019A", x"01AF", x"01C4", x"01D9", x"01EF", x"0206", x"021D", x"0234",
        x"024C", x"0265", x"027E", x"0297", x"02B1", x"02CC", x"02E7", x"0302", x"031E", x"033B", x"0358", x"0375", x"0393", x"03B2", x"03D1", x"03F0",
        x"0410", x"0431", x"0452", x"0473", x"0495", x"04B8", x"04DB", x"04FE", x"0522", x"0547", x"056C", x"0578", x"0578", x"0578", x"0578", x"0578",
        x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578",
        x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578",
        x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578", x"0578",
        x"0000", x"0000", x"0FFF", x"0FFE", x"0FFD", x"0FFC", x"0FFB", x"0FFA", x"0FF9", x"0FF8", x"0FF6", x"0FF4", x"0FF3", x"0FF1", x"0FEF", x"0FED",
        x"0FEB", x"0FE9", x"0FE7", x"0FE5", x"0FE3", x"0FE1", x"0FDE", x"0FDC", x"0FD9", x"0FD7", x"0FD4", x"0FD2", x"0FCF", x"0FCC", x"0FC9", x"0FC6",
        x"0FC3", x"0FC0", x"0FBD", x"0FBA", x"0FB7", x"0FB4", x"0FB0", x"0FAD", x"0FAA", x"0FA6", x"0FA3", x"0F9F", x"0F9C", x"0F98", x"0F94", x"0F91",
        x"0F8D", x"0F89", x"0F85", x"0F81", x"0F7D", x"0F79", x"0F75", x"0F71", x"0F6D", x"0F69", x"0F65", x"0F60", x"0F5C", x"0F58", x"0F53", x"0F4F",
        x"0F4A", x"0F46", x"0F41", x"0F3D", x"0F38", x"0F33", x"0F2F", x"0F2A", x"0F25", x"0F20", x"0F1B", x"0F16", x"0F11", x"0F0C", x"0F07", x"0F02",
        x"0EFD", x"0EF8", x"0EF3", x"0EED", x"0EE8", x"0EE3", x"0EDD", x"0ED8", x"0ED3", x"0ECD", x"0EC8", x"0EC2", x"0EBC", x"0EB7", x"0EB1", x"0EAC",
        x"0EA6", x"0EA0", x"0E9A", x"0E94", x"0E8F", x"0E89", x"0E83", x"0E7D", x"0E77", x"0E71", x"0E6B", x"0E65", x"0E5E", x"0E58", x"0E52", x"0E4C",
        x"0E46", x"0E3F", x"0E39", x"0E32", x"0E2C", x"0E26", x"0E1F", x"0E19", x"0E12", x"0E0C", x"0E05", x"0DFE", x"0DF8", x"0DF1", x"0DEA", x"0DE3");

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
    --| .in  cls 10              ; 0 = 1080 lines, 1 = 720, 2 = 576, 3 = 480
    --| .in  ft 11               ; sixtieths of a second in a field: 1 or 2
    --| .in  wt 6                ; negative while the half of the line starts to be written next is still being read
    --| .in  pe 12               ; negative while a line is being drawn, then 16384 if it was the last of a row of cells
    --| .in  cf 12               ; + 1, 2, 3: Y, Cb, Cr of the constant ROM's word (its address goes up by itself)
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
    --| .out fl 5 2
    --| .out cw 5 1
    --| .out sk 4 3
    --| .out sc 4 2
    --| .out rn 4 1
    --|
    --|         jmp  start
    --|
    --| ; ===== once a line. While line n is drawn: where the threads of line n + 1 begin, into the half of the table that is not being read
    --| ; ([x] follows the table's address there, and "wt" is negative again once the half is full)
    --| wl1:    ld   <wt
    --|         jn   wl1
    --|         st   >x8
    --| thr:    ld   sa[x]
    --|         sub  ia[x]
    --|         st   sa[x]
    --|         st   >tw
    --|         ld   sl[x]
    --|         add  il[x]
    --|         st   sl[x]
    --|         st   >tw
    --|         ld   <wt
    --|         jp   thr
    --|         ld   ws                  ; the silk's waves, a line further down
    --|         add  wi
    --|         st   ws
    --|         ld   ws+1
    --|         add  wi+1
    --|         st   ws+1
    --|         ld   ws+2
    --|         add  wi+2
    --|         st   ws+2
    --|         ld   ws+3
    --|         add  wi+3
    --|         st   ws+3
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
    --|         st   en6
    --|         ld   zn                  ; zones from the top: a cloud each, then a wave each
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
    --|         jn   sea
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
    --|         sub  c700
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
    --| sea:    ld   zp[x]               ; a wave: its phase, how far below its crest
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
    --|         st   t
    --|         ld   ws
    --|         st   >sk
    --|         ld   ws+1
    --|         st   >sk
    --|         ld   ws+2
    --|         st   >sk
    --|         ld   ws+3
    --|         st   >sk
    --|         ld   t                   ; that was a row's last line
    --|         sub  c4000
    --|         jn   wl1
    --|         ld   one
    --|         st   os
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
    --|         ld   zn                  ; negative: here again, for one more job
    --|         jn   lgt
    --|         jmp  suk
    --|
    --| ; Sukajan's own part. K1: tones, one over them
    --| .page 1
    --| suk:    ld   s
    --|         st   >lx
    --|         ld   zero
    --|         sub  s+1
    --|         st   >ly
    --|         ld   h
    --|         mul  c10
    --|         st   n0
    --|         st   >x8
    --|         ld   rnt[x]
    --|         st   t
    --|         ld   <cls
    --|         st   >x
    --|         ld   t
    --|         mul  sx[x]
    --|         st   >rn
    --| ; K4: the jacket: where its colours are; + 4096: a pale one
    --|         ld   h+3
    --|         mul  c16
    --|         st   >x8
    --|         ld   jw[x]
    --|         st   jr
    --|         shr  9
    --|         add  n0
    --|         add  three
    --|         st   >nr
    --| ; K3: f = threads a pixel, 1 / 3.7 .. 1 / 15, 32768 = 1; at 720 lines and 1080i never finer than 4.5 pixels, at SD than 6, 576i 8, 480i 9.5
    --|         ld   h+2
    --|         shr  13
    --|         st   >x
    --|         ld   h+2
    --|         mul  psl[x]
    --|         add  pic[x]
    --|         st   f
    --|         ld   <cls
    --|         st   >x8
    --|         ld   fm[x]
    --|         sub  f
    --|         jp   pit
    --|         ld   fm[x]
    --|         st   f
    --| pit:    ld   f                   ; a pixel across, a line down; the same along the thread, a stitch is 12.5 threads long
    --|         mul  sx[x]
    --|         st   f1
    --|         mul  cr2
    --|         st   f1+1
    --|         ld   dyt[x]
    --|         st   dy
    --|         ld   f
    --|         mul  dy
    --|         st   f2
    --|         mul  cr2
    --|         st   f2+1
    --|         ld   c512                ; every tone's steps ([x] follows the address)
    --|         st   >ta
    --|         st   >x8
    --|         ld   c7
    --| stp:    st   xv
    --|         ld   f2
    --|         mul  tx[x]
    --|         st   ia[x]
    --|         ld   f2+1
    --|         mul  ty[x]
    --|         st   il[x]
    --|         ld   zero
    --|         st   sa[x]
    --|         st   sl[x]
    --|         ld   f1
    --|         mul  ty[x]
    --|         st   >tw
    --|         ld   f1+1
    --|         mul  tx[x]
    --|         st   >tw
    --|         ld   xv
    --|         sub  one
    --|         jp   stp
    --| ; P12: the share of the stitches that are in (all from 62 % on), the cord's width, the padding
    --|         ld   h5+3
    --|         mul  c823
    --|         st   >fl
    --|         ld   h5+3
    --|         mul  c32k
    --|         sub  c6
    --|         jn   cw1
    --|         ld   zero
    --| cw1:    add  c26
    --|         st   >cw
    --|         ld   h5+3
    --|         sub  c4000
    --|         jp   lo1
    --|         ld   zero
    --| lo1:    st   qp                  ; q, 16384 = 1; loft = q + q q / 2
    --|         mul  qp
    --|         st   t
    --|         add  t
    --|         add  qp
    --|         st   lo
    --| ; the scene and the silk drift
    --|         ld   <ft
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
    --|         ld   three
    --| dr2:    st   xv
    --|         st   >x
    --|         ld   wa[x]
    --|         add  wr[x]
    --|         st   wa[x]
    --|         st   ws[x]
    --|         ld   wy[x]
    --|         mul  dy
    --|         st   wi[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   dr2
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
    --|         sub  c700
    --|         st   en0
    --|         sub  c700
    --|         st   xs
    --|         ld   dyt[x]
    --|         shr  4
    --|         st   od
    --|         add  od
    --|         st   oy
    --|         ld   one
    --|         st   os
    --|         ld   <pe                 ; jobs a field: 4 at 1080 lines, 3 at 720, 1 at SD
    --|         sub  c6
    --|         st   zn                  ; (0 again when the last one is done: the own scene's first zone)
    --| ; light on the threads: s+3 was asked for in the job before: tu (light along the thread), then cu (across it)
    --| lgt:    ld   la
    --|         st   >ta
    --|         ld   lf
    --|         jn   lcu
    --|         jmp  lbt
    --| lcu:    ld   tu                  ; g = 1.1 - .381 tu tu, 29000 = 1: threads that run toward the lamp are darker
    --|         jp   la1
    --|         ld   zero
    --|         sub  tu
    --| la1:    st   t
    --|         mul  t
    --|         st   t
    --|         ld   c381
    --|         mul  t
    --|         st   t
    --|         ld   cr1
    --|         sub  t
    --|         st   g
    --|         mul  c8072
    --|         mul  s+3
    --|         st   od_
    --|         ld   zero
    --|         st   o
    --|         ld   c1024
    --| la2:    st   fa
    --|         ld   o
    --|         add  od_
    --|         st   o
    --|         st   >tl
    --|         ld   fa
    --|         add  fa
    --|         mul  fa
    --|         mul  fa
    --|         st   t
    --|         ld   cb
    --|         sub  t
    --|         sub  t
    --|         mul  g
    --|         add  c2560
    --|         st   >tw
    --|         ld   fa
    --|         add  c2048
    --|         st   fa
    --|         ld   fa
    --|         jp   la2
    --|         ld   zero
    --|         st   lf
    --|         ld   la                  ; next tone
    --|         add  c16
    --|         st   la
    --|         sub  c1136
    --|         jn   las
    --|         ld   c1024
    --|         st   la
    --|         jmp  las
    --| .page 0
    --| lbt:    ld   la                  ; along the stitch: an arch that rises more when padded; its ends dive into the cloth
    --|         add  la
    --|         sub  c512
    --|         st   >ta
    --|         ld   lo
    --|         mul  cr2
    --|         add  c40
    --|         st   ar                  ; the arch s, 16384 = 1
    --|         shr  4
    --|         st   dd
    --|         ld   cb
    --|         mul  ar
    --|         mul  s+3
    --|         st   b16
    --|         add  b16
    --|         st   b16                 ; .4536 tu s
    --|         shr  4
    --|         st   db
    --|         ld   s+3
    --|         st   tu
    --|         shr  2
    --|         add  ar
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --|         st   d
    --|         ld   c7fff
    --|         st   >tl
    --|         ld   zero
    --|         sub  b16
    --|         st   b
    --|         sub  b16
    --|         sub  c330
    --|         st   >tw
    --|         ld   c29
    --| lb2:    st   xv
    --|         ld   d
    --|         add  dd
    --|         st   d
    --|         st   >tl
    --|         ld   b
    --|         add  db
    --|         st   b
    --|         st   >tw
    --|         ld   xv
    --|         sub  one
    --|         jp   lb2
    --|         ld   c7fff
    --|         st   >tl
    --|         ld   b
    --|         add  b
    --|         sub  c330
    --|         st   >tw
    --|         ld   m1
    --|         st   lf
    --| las:    ld   la                  ; ask for the next sine: tu = sin (p - al), cu a quarter ahead
    --|         shr  4
    --|         st   >x8
    --|         ld   p
    --|         sub  al[x]
    --|         st   p+3
    --|         ld   lf
    --|         jp   job
    --|         ld   p+3
    --|         add  c4000
    --|         st   p+3
    --|         jmp  job
    --| .page 2
    --| ; one more job a field: the falloff from the edges (32 of its 2 x 128 places), or a thread's colours
    --| job:    ld   lf
    --|         jp   pal
    --|         ld   eh
    --|         sub  one
    --|         st   eh
    --|         jp   ed3
    --|         ld   three               ; the other edge, from its beginning
    --|         st   eh
    --|         ld   cb
    --|         mul  lo
    --|         st   ev
    --|         st   ev+1
    --|         ld   zero
    --|         sub  ek
    --|         st   ek
    --|         add  c2112
    --|         st   ea
    --|         jmp  ed3
    --| fin:    ld   zn
    --|         add  one
    --|         st   zn
    --|         jn   sin0
    --|         st   >ta                 ; the line starts' table, its first half
    --|         jmp  wl1
    --| .page 0
    --| ed3:    ld   ea
    --|         st   >ta
    --|         add  c32k
    --|         st   ea
    --|         ld   c31
    --| ed4:    st   xv
    --|         ld   ev+1
    --|         st   >tl
    --|         shr  1
    --|         add  ev
    --|         st   >tw
    --|         ld   ev                  ; padding rounds off within 26 pixels
    --|         add  ev
    --|         mul  cr1
    --|         st   ev
    --|         ld   ek
    --|         jp   ed5
    --|         ld   ev+1                ; seam below: 2.5 pixels
    --|         mul  cr2
    --|         jmp  ed6
    --| ed5:    ld   ev+1                ; shadow of the tone above: 10 pixels
    --|         mul  cr3
    --| ed6:    st   t
    --|         add  t
    --|         st   ev+1
    --|         ld   xv
    --|         sub  one
    --|         jp   ed4
    --|         jmp  fin
    --| .page 1
    --| pal:    ld   pq                  ; 64 x thread: its colours, three stops of a ramp and 21 steps between them
    --|         add  c64
    --|         st   pq
    --|         sub  c512
    --|         jn   pa0
    --|         ld   zero
    --|         st   pq
    --| pa0:    ld   c3584               ; Cr, Cb, Y
    --| pa1:    st   pta
    --|         add  pq
    --|         st   >ta
    --|         shr  9
    --|         st   >x
    --|         ld   pq
    --|         mul  c3072
    --|         add  jr
    --|         st   >ra
    --|         ld   zero
    --|         st   v
    --|         ld   two
    --| pa2:    st   dv
    --|         ld   <cf[x]
    --|         sub  v
    --|         st   t
    --|         ld   c3072
    --|         mul  t
    --|         st   t
    --|         ld   c6
    --| pa3:    st   xv
    --|         ld   v
    --|         st   >tw
    --|         add  t
    --|         st   >tw
    --|         add  t
    --|         st   >tw
    --|         add  t
    --|         st   v
    --|         ld   xv
    --|         sub  one
    --|         jp   pa3
    --|         ld   dv
    --|         sub  one
    --|         jp   pa2
    --|         ld   v
    --|         st   >tw
    --|         ld   pta
    --|         sub  c512
    --|         st   pta
    --|         sub  c2560
    --|         jn   fin
    --|         ld   pta
    --|         jmp  pa1
    --|
    --| .page 0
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
    --| ; Sukajan's: tables of 8, by tone / jacket / zone
    --| .align 8
    --| tx:     0, 7327, 14654, 15543, 3974, 9089, 13107, 0             ; a thread's way, 16384 = 1: (0,2) (1,2) (2,-1) (3,1) (1,-4) (2,-3) (4,3)
    --| ty:     32767, 14654, -7327, 5181, -15895, -13633, 9830, 0
    --| al:     16384, 11547, -4836, 3356, -13828, -10250, 6712, 0      ; its angle, 65536 = a turn
    --| ia:     0, 0, 0, 0, 0, 0, 0, 0                                  ; the change a line down, across and along
    --| il:     0, 0, 0, 0, 0, 0, 0, 0
    --| sa:     0, 0, 0, 0, 0, 0, 0, 0                                  ; the next line's start
    --| sl:     0, 0, 0, 0, 0, 0, 0, 0
    --| jw:     0, 24, 48, 72, 96, 120, 4240, 168
    --| dyt:    2048, 3072, 3840, 4608, 4096, 6144, 7680, 9216          ; a line's height x 2048 (class + 4 when interlaced)
    --| zy:     2480, 6400, 10080, 12032, 14048, 15616, 32767        ; where a zone ends, 1/16 pixel
    --| c6:     6
    --| zc:     1888, 3136, 8960, 11040, 12560, 14128, 15696         ; a cloud's middle, a wave's crest
    --| m1:     -1
    --| zt:     0, 0, 4096, 0, 16#8000#, 16#90D4#, 16#A089#          ; kind x 4096 + what is behind
    --| c26:    26
    --| zp:     17728, -8320, 5056, -20480, -32768, -3084, -26214    ; drift: pixels x 32, a turn 65536
    --| c29:    29
    --| zv:     -8, -5, -6, -10, 186, -308, 484
    --| c31:    31
    --| en0:    0
    --| en1:    0
    --| en2:    0
    --| en3:    0
    --| en4:    0
    --| en5:    0
    --| en6:    0
    --| en7:    0
    --| rnt:    2936, 2202, 1762, 1468, 1258
    --| c10:    10
    --| c16:    16
    --| c64:    64
    --| zh:     172, 232, 282, 212                                      ; half a cloud's length + 42
    --| ; tables of 4, by class (1080, 720, 576, 480) / wave
    --| psl:    -20928, -14736, -10392, -7320                           ; threads a pixel by K3
    --| fm:     32767, 7282, 5461, 5461, 7282, 7282, 4096, 3449         ; the most there may be (class + 4 when interlaced)
    --| pic:    8856, 8082, 6996, 5844
    --| sx:     8192, 12288, 16384, 16384                               ; a pixel's width (4 x an odd number, so the third index bit does nothing here)
    --| x00:    4, 6, 248, 248
    --| wy:     1552, 1741, 10905, 6501                                 ; the silk's waves down the screen, their times
    --| wr:     12, -14, 7, -23
    --| wa:     0, 20000, 40000, 9000
    --| ws:     0, 0, 0, 0
    --| wi:     0, 0, 0, 0
    --| f1:     0, 0
    --| f2:     0, 0
    --| ev:     0, 0
    --| jr:     0
    --| dy:     0
    --| lo:     0
    --| od:     0
    --| oy:     0
    --| zn:     0
    --| os:     0
    --| x0:     0
    --| xs:     0
    --| la:     1040
    --| lf:     0
    --| tu:     0
    --| eh:     0
    --| ek:     64
    --| ea:     0
    --| pq:     0
    --| n0:
    --| f:
    --| qp:
    --| g:
    --| ar:
    --| pta:    0
    --| od_:
    --| dd:
    --| v:      0
    --| o:
    --| b16:    0
    --| fa:
    --| db:     0
    --| d:      0
    --| b:      0
    --| c7:     7
    --| c32k:   32
    --| c330:   5280
    --| c700:   700
    --| c1024:  1024
    --| c1136:  1136
    --| c2112:  2112
    --| c2560:  2560
    --| c3072:  3072
    --| c3584:  3584
    --| cneg:   -1000
    --| c823:   823
    --| c381:   44196               ; .381
    --| c8072:  8072
    --| c40:    6554
    --| cb:     58524
    --| cr1:    31532               ; exp (-1 / 26)
    --| cr2:    21965               ; exp (-1 / 2.5)
    --| cr3:    29650               ; exp (-1 / 10)
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"C200",  -- 000        jmp  start
        x"0206",  -- 001 wl1    ld   <wt
        x"D001",  -- 002        jn   wl1
        x"8248",  -- 003        st   >x8
        x"0D48",  -- 004 thr    ld   sa[x]
        x"3D38",  -- 005        sub  ia[x]
        x"8D48",  -- 006        st   sa[x]
        x"8242",  -- 007        st   >tw
        x"0D50",  -- 008        ld   sl[x]
        x"1D40",  -- 009        add  il[x]
        x"8D50",  -- 010        st   sl[x]
        x"8242",  -- 011        st   >tw
        x"0206",  -- 012        ld   <wt
        x"E004",  -- 013        jp   thr
        x"01C8",  -- 014        ld   ws                  ; the silk's waves, a line further down
        x"11CC",  -- 015        add  wi
        x"81C8",  -- 016        st   ws
        x"01C9",  -- 017        ld   ws+1
        x"11CD",  -- 018        add  wi+1
        x"81C9",  -- 019        st   ws+1
        x"01CA",  -- 020        ld   ws+2
        x"11CE",  -- 021        add  wi+2
        x"81CA",  -- 022        st   ws+2
        x"01CB",  -- 023        ld   ws+3
        x"11CF",  -- 024        add  wi+3
        x"81CB",  -- 025        st   ws+3
        x"01DC",  -- 026        ld   os                  ; after a row's last line, two lines for the next row's numbers of its own scene
        x"D06E",  -- 027        jn   wl2
        x"310C",  -- 028        sub  one
        x"81DC",  -- 029        st   os
        x"D066",  -- 030        jn   ownb
        x"01DA",  -- 031        ld   oy                  ; its y where it will be seen, 1/16 pixel
        x"11D9",  -- 032        add  od
        x"81DA",  -- 033        st   oy
        x"5008",  -- 034        shr  4
        x"8193",  -- 035        st   en3
        x"01DA",  -- 036        ld   oy                  ; the mountain's light side begins further left further down
        x"4111",  -- 037        mul  c512
        x"1190",  -- 038        add  en0
        x"8196",  -- 039        st   en6
        x"01DB",  -- 040        ld   zn                  ; zones from the top: a cloud each, then a wave each
        x"8248",  -- 041        st   >x8
        x"01DA",  -- 042        ld   oy
        x"3D68",  -- 043        sub  zy[x]
        x"D031",  -- 044        jn   ow1
        x"01DB",  -- 045        ld   zn
        x"110C",  -- 046        add  one
        x"81DB",  -- 047        st   zn
        x"8248",  -- 048        st   >x8
        x"0D78",  -- 049 ow1    ld   zt[x]
        x"8197",  -- 050        st   en7
        x"D05D",  -- 051        jn   sea
        x"01DA",  -- 052        ld   oy                  ; the sun: r^2 / 64 less what x has in it
        x"31EE",  -- 053        sub  c330
        x"E03A",  -- 054        jp   ow2
        x"8108",  -- 055        st   t
        x"010B",  -- 056        ld   zero
        x"3108",  -- 057        sub  t
        x"8108",  -- 058 ow2    st   t
        x"4108",  -- 059        mul  t
        x"8108",  -- 060        st   t
        x"1108",  -- 061        add  t
        x"8108",  -- 062        st   t
        x"1108",  -- 063        add  t
        x"31EF",  -- 064        sub  c700
        x"8194",  -- 065        st   en4
        x"01DE",  -- 066        ld   xs
        x"8191",  -- 067        st   en1
        x"0D80",  -- 068        ld   zp[x]               ; the cloud: from its middle, half its length in this row
        x"500A",  -- 069        shr  5
        x"11DD",  -- 070        add  x0
        x"8192",  -- 071        st   en2
        x"01DA",  -- 072        ld   oy
        x"3D70",  -- 073        sub  zc[x]
        x"E04E",  -- 074        jp   ow4
        x"8108",  -- 075        st   t
        x"010B",  -- 076        ld   zero
        x"3108",  -- 077        sub  t
        x"3111",  -- 078 ow4    sub  c512
        x"D052",  -- 079        jn   ow5
        x"01F6",  -- 080        ld   cneg
        x"C05B",  -- 081        jmp  ow7
        x"8108",  -- 082 ow5    st   t
        x"010F",  -- 083        ld   c128
        x"3108",  -- 084        sub  t
        x"3111",  -- 085        sub  c512
        x"D058",  -- 086        jn   ow6
        x"010B",  -- 087        ld   zero
        x"1111",  -- 088 ow6    add  c512
        x"5008",  -- 089        shr  4
        x"1DA0",  -- 090        add  zh[x]
        x"8195",  -- 091 ow7    st   en5
        x"C06E",  -- 092        jmp  wl2
        x"0D80",  -- 093 sea    ld   zp[x]               ; a wave: its phase, how far below its crest
        x"500C",  -- 094        shr  6
        x"8191",  -- 095        st   en1
        x"01DA",  -- 096        ld   oy
        x"3D70",  -- 097        sub  zc[x]
        x"8194",  -- 098        st   en4
        x"01F6",  -- 099        ld   cneg
        x"8195",  -- 100        st   en5
        x"C06E",  -- 101        jmp  wl2
        x"0188",  -- 102 ownb   ld   zv                  ; into the ring
        x"8248",  -- 103 ob1    st   >x8
        x"8107",  -- 104        st   xv
        x"0D90",  -- 105        ld   en0[x]
        x"8214",  -- 106        st   >sc
        x"0107",  -- 107        ld   xv
        x"110C",  -- 108        add  one
        x"D067",  -- 109        jn   ob1
        x"020C",  -- 110 wl2    ld   <pe
        x"D06E",  -- 111        jn   wl2
        x"8108",  -- 112        st   t
        x"01C8",  -- 113        ld   ws
        x"8218",  -- 114        st   >sk
        x"01C9",  -- 115        ld   ws+1
        x"8218",  -- 116        st   >sk
        x"01CA",  -- 117        ld   ws+2
        x"8218",  -- 118        st   >sk
        x"01CB",  -- 119        ld   ws+3
        x"8218",  -- 120        st   >sk
        x"0108",  -- 121        ld   t                   ; that was a row's last line
        x"3115",  -- 122        sub  c4000
        x"D001",  -- 123        jn   wl1
        x"010C",  -- 124        ld   one
        x"81DC",  -- 125        st   os
        x"C001",  -- 126        jmp  wl1
        x"01DF",  -- 127 lbt    ld   la                  ; along the stitch: an arch that rises more when padded; its ends dive into the cloth
        x"11DF",  -- 128        add  la
        x"3111",  -- 129        sub  c512
        x"8244",  -- 130        st   >ta
        x"01D8",  -- 131        ld   lo
        x"41FD",  -- 132        mul  cr2
        x"11FA",  -- 133        add  c40
        x"81E6",  -- 134        st   ar                  ; the arch s, 16384 = 1
        x"5008",  -- 135        shr  4
        x"81E7",  -- 136        st   dd
        x"01FB",  -- 137        ld   cb
        x"41E6",  -- 138        mul  ar
        x"40FB",  -- 139        mul  s+3
        x"81E8",  -- 140        st   b16
        x"11E8",  -- 141        add  b16
        x"81E8",  -- 142        st   b16                 ; .4536 tu s
        x"5008",  -- 143        shr  4
        x"81E9",  -- 144        st   db
        x"00FB",  -- 145        ld   s+3
        x"81E1",  -- 146        st   tu
        x"5004",  -- 147        shr  2
        x"11E6",  -- 148        add  ar
        x"8108",  -- 149        st   t
        x"010B",  -- 150        ld   zero
        x"3108",  -- 151        sub  t
        x"81EA",  -- 152        st   d
        x"0117",  -- 153        ld   c7fff
        x"8241",  -- 154        st   >tl
        x"010B",  -- 155        ld   zero
        x"31E8",  -- 156        sub  b16
        x"81EB",  -- 157        st   b
        x"31E8",  -- 158        sub  b16
        x"31EE",  -- 159        sub  c330
        x"8242",  -- 160        st   >tw
        x"0187",  -- 161        ld   c29
        x"8107",  -- 162 lb2    st   xv
        x"01EA",  -- 163        ld   d
        x"11E7",  -- 164        add  dd
        x"81EA",  -- 165        st   d
        x"8241",  -- 166        st   >tl
        x"01EB",  -- 167        ld   b
        x"11E9",  -- 168        add  db
        x"81EB",  -- 169        st   b
        x"8242",  -- 170        st   >tw
        x"0107",  -- 171        ld   xv
        x"310C",  -- 172        sub  one
        x"E0A2",  -- 173        jp   lb2
        x"0117",  -- 174        ld   c7fff
        x"8241",  -- 175        st   >tl
        x"01EB",  -- 176        ld   b
        x"11EB",  -- 177        add  b
        x"31EE",  -- 178        sub  c330
        x"8242",  -- 179        st   >tw
        x"0177",  -- 180        ld   m1
        x"81E0",  -- 181        st   lf
        x"01DF",  -- 182 las    ld   la                  ; ask for the next sine: tu = sin (p - al), cu a quarter ahead
        x"5008",  -- 183        shr  4
        x"8248",  -- 184        st   >x8
        x"00F4",  -- 185        ld   p
        x"3D30",  -- 186        sub  al[x]
        x"80F7",  -- 187        st   p+3
        x"01E0",  -- 188        ld   lf
        x"E2E5",  -- 189        jp   job
        x"00F7",  -- 190        ld   p+3
        x"1115",  -- 191        add  c4000
        x"80F7",  -- 192        st   p+3
        x"C2E5",  -- 193        jmp  job
        x"01E4",  -- 194 ed3    ld   ea
        x"8244",  -- 195        st   >ta
        x"11ED",  -- 196        add  c32k
        x"81E4",  -- 197        st   ea
        x"018F",  -- 198        ld   c31
        x"8107",  -- 199 ed4    st   xv
        x"01D5",  -- 200        ld   ev+1
        x"8241",  -- 201        st   >tl
        x"5002",  -- 202        shr  1
        x"11D4",  -- 203        add  ev
        x"8242",  -- 204        st   >tw
        x"01D4",  -- 205        ld   ev                  ; padding rounds off within 26 pixels
        x"11D4",  -- 206        add  ev
        x"41FC",  -- 207        mul  cr1
        x"81D4",  -- 208        st   ev
        x"01E3",  -- 209        ld   ek
        x"E0D6",  -- 210        jp   ed5
        x"01D5",  -- 211        ld   ev+1                ; seam below: 2.5 pixels
        x"41FD",  -- 212        mul  cr2
        x"C0D8",  -- 213        jmp  ed6
        x"01D5",  -- 214 ed5    ld   ev+1                ; shadow of the tone above: 10 pixels
        x"41FE",  -- 215        mul  cr3
        x"8108",  -- 216 ed6    st   t
        x"1108",  -- 217        add  t
        x"81D5",  -- 218        st   ev+1
        x"0107",  -- 219        ld   xv
        x"310C",  -- 220        sub  one
        x"E0C7",  -- 221        jp   ed4
        x"C2F7",  -- 222        jmp  fin
        x"0000",  -- 223
        x"0000",  -- 224 h      0, 0, 0, 0
        x"0000",  -- 225        0, 0, 0, 0
        x"0000",  -- 226        0, 0, 0, 0
        x"0000",  -- 227        0, 0, 0, 0
        x"2000",  -- 228 h5     8192
        x"7FE0",  -- 229 h6     32736
        x"0000",  -- 230        0, 0
        x"0000",  -- 231        0, 0
        x"0200",  -- 232 st     512, 512, 512, 512
        x"0200",  -- 233        512, 512, 512, 512
        x"0200",  -- 234        512, 512, 512, 512
        x"0200",  -- 235        512, 512, 512, 512
        x"6300",  -- 236 sm1    25344, 16299, 11136, 11136
        x"3FAB",  -- 237        25344, 16299, 11136, 11136
        x"2B80",  -- 238        25344, 16299, 11136, 11136
        x"2B80",  -- 239        25344, 16299, 11136, 11136
        x"1300",  -- 240 sm0    4864, 4224, 4224, 4224
        x"1080",  -- 241        4864, 4224, 4224, 4224
        x"1080",  -- 242        4864, 4224, 4224, 4224
        x"1080",  -- 243        4864, 4224, 4224, 4224
        x"E222",  -- 244 p      -7646, 8738, -10536, 0
        x"2222",  -- 245        -7646, 8738, -10536, 0
        x"D6D8",  -- 246        -7646, 8738, -10536, 0
        x"0000",  -- 247        -7646, 8738, -10536, 0
        x"0000",  -- 248 s      0, 0, 0, 0
        x"0000",  -- 249        0, 0, 0, 0
        x"0000",  -- 250        0, 0, 0, 0
        x"0000",  -- 251        0, 0, 0, 0
        x"1000",  -- 252 tg     4096, 4096
        x"1000",  -- 253        4096, 4096
        x"1000",  -- 254 us     4096, 4096
        x"1000",  -- 255        4096, 4096
        x"59D8",  -- 256 r      23000, 8192
        x"2000",  -- 257        23000, 8192
        x"16CC",  -- 258 y      5836, 16384
        x"4000",  -- 259        5836, 16384
        x"0000",  -- 260 ph     0
        x"0000",  -- 261 fc     0
        x"2000",  -- 262 e5     8192
        x"0000",  -- 263 xv     0
        x"0000",  -- 264 t      0
        x"0000",  -- 265 q      0
        x"0000",  -- 266 dv     0
        x"0000",  -- 267 zero   0
        x"0001",  -- 268 one    1
        x"0002",  -- 269 two    2
        x"0003",  -- 270 three  3
        x"0080",  -- 271 c128   128
        x"0100",  -- 272 c256   256
        x"0200",  -- 273 c512   512
        x"0800",  -- 274 c2048  2048
        x"1000",  -- 275 c4096  4096
        x"6560",  -- 276 cmax   25952
        x"4000",  -- 277 c4000  16#4000#
        x"8000",  -- 278 c8000  16#8000#
        x"7FFF",  -- 279 c7fff  16#7FFF#
        x"4000",  -- 280 cmid   16384
        x"0140",  -- 281 cdead  320
        x"5F50",  -- 282 cswing 24400
        x"0000",  -- 283
        x"0000",  -- 284
        x"0000",  -- 285
        x"0000",  -- 286
        x"0000",  -- 287
        x"0000",  -- 288 tx     0, 7327, 14654, 15543, 3974, 9089, 13107, 0
        x"1C9F",  -- 289        0, 7327, 14654, 15543, 3974, 9089, 13107, 0
        x"393E",  -- 290        0, 7327, 14654, 15543, 3974, 9089, 13107, 0
        x"3CB7",  -- 291        0, 7327, 14654, 15543, 3974, 9089, 13107, 0
        x"0F86",  -- 292        0, 7327, 14654, 15543, 3974, 9089, 13107, 0
        x"2381",  -- 293        0, 7327, 14654, 15543, 3974, 9089, 13107, 0
        x"3333",  -- 294        0, 7327, 14654, 15543, 3974, 9089, 13107, 0
        x"0000",  -- 295        0, 7327, 14654, 15543, 3974, 9089, 13107, 0
        x"7FFF",  -- 296 ty     32767, 14654, -7327, 5181, -15895, -13633, 9830, 0
        x"393E",  -- 297        32767, 14654, -7327, 5181, -15895, -13633, 9830, 0
        x"E361",  -- 298        32767, 14654, -7327, 5181, -15895, -13633, 9830, 0
        x"143D",  -- 299        32767, 14654, -7327, 5181, -15895, -13633, 9830, 0
        x"C1E9",  -- 300        32767, 14654, -7327, 5181, -15895, -13633, 9830, 0
        x"CABF",  -- 301        32767, 14654, -7327, 5181, -15895, -13633, 9830, 0
        x"2666",  -- 302        32767, 14654, -7327, 5181, -15895, -13633, 9830, 0
        x"0000",  -- 303        32767, 14654, -7327, 5181, -15895, -13633, 9830, 0
        x"4000",  -- 304 al     16384, 11547, -4836, 3356, -13828, -10250, 6712, 0
        x"2D1B",  -- 305        16384, 11547, -4836, 3356, -13828, -10250, 6712, 0
        x"ED1C",  -- 306        16384, 11547, -4836, 3356, -13828, -10250, 6712, 0
        x"0D1C",  -- 307        16384, 11547, -4836, 3356, -13828, -10250, 6712, 0
        x"C9FC",  -- 308        16384, 11547, -4836, 3356, -13828, -10250, 6712, 0
        x"D7F6",  -- 309        16384, 11547, -4836, 3356, -13828, -10250, 6712, 0
        x"1A38",  -- 310        16384, 11547, -4836, 3356, -13828, -10250, 6712, 0
        x"0000",  -- 311        16384, 11547, -4836, 3356, -13828, -10250, 6712, 0
        x"0000",  -- 312 ia     0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 313        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 314        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 315        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 316        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 317        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 318        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 319        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 320 il     0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 321        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 322        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 323        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 324        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 325        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 326        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 327        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 328 sa     0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 329        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 330        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 331        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 332        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 333        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 334        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 335        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 336 sl     0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 337        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 338        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 339        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 340        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 341        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 342        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 343        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 344 jw     0, 24, 48, 72, 96, 120, 4240, 168
        x"0018",  -- 345        0, 24, 48, 72, 96, 120, 4240, 168
        x"0030",  -- 346        0, 24, 48, 72, 96, 120, 4240, 168
        x"0048",  -- 347        0, 24, 48, 72, 96, 120, 4240, 168
        x"0060",  -- 348        0, 24, 48, 72, 96, 120, 4240, 168
        x"0078",  -- 349        0, 24, 48, 72, 96, 120, 4240, 168
        x"1090",  -- 350        0, 24, 48, 72, 96, 120, 4240, 168
        x"00A8",  -- 351        0, 24, 48, 72, 96, 120, 4240, 168
        x"0800",  -- 352 dyt    2048, 3072, 3840, 4608, 4096, 6144, 7680, 9216
        x"0C00",  -- 353        2048, 3072, 3840, 4608, 4096, 6144, 7680, 9216
        x"0F00",  -- 354        2048, 3072, 3840, 4608, 4096, 6144, 7680, 9216
        x"1200",  -- 355        2048, 3072, 3840, 4608, 4096, 6144, 7680, 9216
        x"1000",  -- 356        2048, 3072, 3840, 4608, 4096, 6144, 7680, 9216
        x"1800",  -- 357        2048, 3072, 3840, 4608, 4096, 6144, 7680, 9216
        x"1E00",  -- 358        2048, 3072, 3840, 4608, 4096, 6144, 7680, 9216
        x"2400",  -- 359        2048, 3072, 3840, 4608, 4096, 6144, 7680, 9216
        x"09B0",  -- 360 zy     2480, 6400, 10080, 12032, 14048, 15616, 32767
        x"1900",  -- 361        2480, 6400, 10080, 12032, 14048, 15616, 32767
        x"2760",  -- 362        2480, 6400, 10080, 12032, 14048, 15616, 32767
        x"2F00",  -- 363        2480, 6400, 10080, 12032, 14048, 15616, 32767
        x"36E0",  -- 364        2480, 6400, 10080, 12032, 14048, 15616, 32767
        x"3D00",  -- 365        2480, 6400, 10080, 12032, 14048, 15616, 32767
        x"7FFF",  -- 366        2480, 6400, 10080, 12032, 14048, 15616, 32767
        x"0006",  -- 367 c6     6
        x"0760",  -- 368 zc     1888, 3136, 8960, 11040, 12560, 14128, 15696
        x"0C40",  -- 369        1888, 3136, 8960, 11040, 12560, 14128, 15696
        x"2300",  -- 370        1888, 3136, 8960, 11040, 12560, 14128, 15696
        x"2B20",  -- 371        1888, 3136, 8960, 11040, 12560, 14128, 15696
        x"3110",  -- 372        1888, 3136, 8960, 11040, 12560, 14128, 15696
        x"3730",  -- 373        1888, 3136, 8960, 11040, 12560, 14128, 15696
        x"3D50",  -- 374        1888, 3136, 8960, 11040, 12560, 14128, 15696
        x"FFFF",  -- 375 m1     -1
        x"0000",  -- 376 zt     0, 0, 4096, 0, 16#8000#, 16#90D4#, 16#A089#
        x"0000",  -- 377        0, 0, 4096, 0, 16#8000#, 16#90D4#, 16#A089#
        x"1000",  -- 378        0, 0, 4096, 0, 16#8000#, 16#90D4#, 16#A089#
        x"0000",  -- 379        0, 0, 4096, 0, 16#8000#, 16#90D4#, 16#A089#
        x"8000",  -- 380        0, 0, 4096, 0, 16#8000#, 16#90D4#, 16#A089#
        x"90D4",  -- 381        0, 0, 4096, 0, 16#8000#, 16#90D4#, 16#A089#
        x"A089",  -- 382        0, 0, 4096, 0, 16#8000#, 16#90D4#, 16#A089#
        x"001A",  -- 383 c26    26
        x"4540",  -- 384 zp     17728, -8320, 5056, -20480, -32768, -3084, -26214
        x"DF80",  -- 385        17728, -8320, 5056, -20480, -32768, -3084, -26214
        x"13C0",  -- 386        17728, -8320, 5056, -20480, -32768, -3084, -26214
        x"B000",  -- 387        17728, -8320, 5056, -20480, -32768, -3084, -26214
        x"8000",  -- 388        17728, -8320, 5056, -20480, -32768, -3084, -26214
        x"F3F4",  -- 389        17728, -8320, 5056, -20480, -32768, -3084, -26214
        x"999A",  -- 390        17728, -8320, 5056, -20480, -32768, -3084, -26214
        x"001D",  -- 391 c29    29
        x"FFF8",  -- 392 zv     -8, -5, -6, -10, 186, -308, 484
        x"FFFB",  -- 393        -8, -5, -6, -10, 186, -308, 484
        x"FFFA",  -- 394        -8, -5, -6, -10, 186, -308, 484
        x"FFF6",  -- 395        -8, -5, -6, -10, 186, -308, 484
        x"00BA",  -- 396        -8, -5, -6, -10, 186, -308, 484
        x"FECC",  -- 397        -8, -5, -6, -10, 186, -308, 484
        x"01E4",  -- 398        -8, -5, -6, -10, 186, -308, 484
        x"001F",  -- 399 c31    31
        x"0000",  -- 400 en0    0
        x"0000",  -- 401 en1    0
        x"0000",  -- 402 en2    0
        x"0000",  -- 403 en3    0
        x"0000",  -- 404 en4    0
        x"0000",  -- 405 en5    0
        x"0000",  -- 406 en6    0
        x"0000",  -- 407 en7    0
        x"0B78",  -- 408 rnt    2936, 2202, 1762, 1468, 1258
        x"089A",  -- 409        2936, 2202, 1762, 1468, 1258
        x"06E2",  -- 410        2936, 2202, 1762, 1468, 1258
        x"05BC",  -- 411        2936, 2202, 1762, 1468, 1258
        x"04EA",  -- 412        2936, 2202, 1762, 1468, 1258
        x"000A",  -- 413 c10    10
        x"0010",  -- 414 c16    16
        x"0040",  -- 415 c64    64
        x"00AC",  -- 416 zh     172, 232, 282, 212
        x"00E8",  -- 417        172, 232, 282, 212
        x"011A",  -- 418        172, 232, 282, 212
        x"00D4",  -- 419        172, 232, 282, 212
        x"AE40",  -- 420 psl    -20928, -14736, -10392, -7320
        x"C670",  -- 421        -20928, -14736, -10392, -7320
        x"D768",  -- 422        -20928, -14736, -10392, -7320
        x"E368",  -- 423        -20928, -14736, -10392, -7320
        x"7FFF",  -- 424 fm     32767, 7282, 5461, 5461, 7282, 7282, 4096, 3449
        x"1C72",  -- 425        32767, 7282, 5461, 5461, 7282, 7282, 4096, 3449
        x"1555",  -- 426        32767, 7282, 5461, 5461, 7282, 7282, 4096, 3449
        x"1555",  -- 427        32767, 7282, 5461, 5461, 7282, 7282, 4096, 3449
        x"1C72",  -- 428        32767, 7282, 5461, 5461, 7282, 7282, 4096, 3449
        x"1C72",  -- 429        32767, 7282, 5461, 5461, 7282, 7282, 4096, 3449
        x"1000",  -- 430        32767, 7282, 5461, 5461, 7282, 7282, 4096, 3449
        x"0D79",  -- 431        32767, 7282, 5461, 5461, 7282, 7282, 4096, 3449
        x"2298",  -- 432 pic    8856, 8082, 6996, 5844
        x"1F92",  -- 433        8856, 8082, 6996, 5844
        x"1B54",  -- 434        8856, 8082, 6996, 5844
        x"16D4",  -- 435        8856, 8082, 6996, 5844
        x"2000",  -- 436 sx     8192, 12288, 16384, 16384
        x"3000",  -- 437        8192, 12288, 16384, 16384
        x"4000",  -- 438        8192, 12288, 16384, 16384
        x"4000",  -- 439        8192, 12288, 16384, 16384
        x"0004",  -- 440 x00    4, 6, 248, 248
        x"0006",  -- 441        4, 6, 248, 248
        x"00F8",  -- 442        4, 6, 248, 248
        x"00F8",  -- 443        4, 6, 248, 248
        x"0610",  -- 444 wy     1552, 1741, 10905, 6501
        x"06CD",  -- 445        1552, 1741, 10905, 6501
        x"2A99",  -- 446        1552, 1741, 10905, 6501
        x"1965",  -- 447        1552, 1741, 10905, 6501
        x"000C",  -- 448 wr     12, -14, 7, -23
        x"FFF2",  -- 449        12, -14, 7, -23
        x"0007",  -- 450        12, -14, 7, -23
        x"FFE9",  -- 451        12, -14, 7, -23
        x"0000",  -- 452 wa     0, 20000, 40000, 9000
        x"4E20",  -- 453        0, 20000, 40000, 9000
        x"9C40",  -- 454        0, 20000, 40000, 9000
        x"2328",  -- 455        0, 20000, 40000, 9000
        x"0000",  -- 456 ws     0, 0, 0, 0
        x"0000",  -- 457        0, 0, 0, 0
        x"0000",  -- 458        0, 0, 0, 0
        x"0000",  -- 459        0, 0, 0, 0
        x"0000",  -- 460 wi     0, 0, 0, 0
        x"0000",  -- 461        0, 0, 0, 0
        x"0000",  -- 462        0, 0, 0, 0
        x"0000",  -- 463        0, 0, 0, 0
        x"0000",  -- 464 f1     0, 0
        x"0000",  -- 465        0, 0
        x"0000",  -- 466 f2     0, 0
        x"0000",  -- 467        0, 0
        x"0000",  -- 468 ev     0, 0
        x"0000",  -- 469        0, 0
        x"0000",  -- 470 jr     0
        x"0000",  -- 471 dy     0
        x"0000",  -- 472 lo     0
        x"0000",  -- 473 od     0
        x"0000",  -- 474 oy     0
        x"0000",  -- 475 zn     0
        x"0000",  -- 476 os     0
        x"0000",  -- 477 x0     0
        x"0000",  -- 478 xs     0
        x"0410",  -- 479 la     1040
        x"0000",  -- 480 lf     0
        x"0000",  -- 481 tu     0
        x"0000",  -- 482 eh     0
        x"0040",  -- 483 ek     64
        x"0000",  -- 484 ea     0
        x"0000",  -- 485 pq     0
        x"0000",  -- 486 n0,f,qp,g,ar,pta 0
        x"0000",  -- 487 od_,dd,v 0
        x"0000",  -- 488 o,b16  0
        x"0000",  -- 489 fa,db  0
        x"0000",  -- 490 d      0
        x"0000",  -- 491 b      0
        x"0007",  -- 492 c7     7
        x"0020",  -- 493 c32k   32
        x"14A0",  -- 494 c330   5280
        x"02BC",  -- 495 c700   700
        x"0400",  -- 496 c1024  1024
        x"0470",  -- 497 c1136  1136
        x"0840",  -- 498 c2112  2112
        x"0A00",  -- 499 c2560  2560
        x"0C00",  -- 500 c3072  3072
        x"0E00",  -- 501 c3584  3584
        x"FC18",  -- 502 cneg   -1000
        x"0337",  -- 503 c823   823
        x"ACA4",  -- 504 c381   44196
        x"1F88",  -- 505 c8072  8072
        x"199A",  -- 506 c40    6554
        x"E49C",  -- 507 cb     58524
        x"7B2C",  -- 508 cr1    31532
        x"55CD",  -- 509 cr2    21965
        x"73D2",  -- 510 cr3    29650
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
    attribute no_rw_check of r_la  : signal is true;
    attribute no_rw_check of r_lb  : signal is true;
    attribute no_rw_check of r_ed  : signal is true;
    attribute no_rw_check of r_py  : signal is true;
    attribute no_rw_check of r_pu  : signal is true;
    attribute no_rw_check of r_pv  : signal is true;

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
    signal c_pc   : unsigned(9 downto 0) := (others => '0');               -- bit 9: page 1, in the constant ROM
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra, c_ca : unsigned(8 downto 0);
    signal c_xr   : std_logic_vector(2 downto 0) := "000";
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_q    : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal w_x, w_thr, w_low, w_g, w_b, w_sh, w_cam, w_lx, w_ly, w_oy, w_ox : std_logic;
    signal w_x8, w_ta, w_tw, w_tl, w_ra, w_nr, w_fl, w_cw, w_sk, w_sc, w_rn : std_logic;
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
    signal s_cfl  : std_logic := '0';                                -- the jacket's own part in that
    signal s_n    : unsigned(2 downto 0) := to_unsigned(6, 3);       -- tones, 3 .. 7
    signal s_rn   : unsigned(9 downto 0) := to_unsigned(184, 10);    -- one over them, times a cell's width
    signal s_fil  : unsigned(7 downto 0) := (others => '1');         -- share of the stitches that are in
    signal s_cw   : unsigned(4 downto 0) := to_unsigned(26, 5);      -- 128 over the cord's width in 1/8 pixels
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
    signal a74_tn : unsigned(15 downto 0) := (others => '0');        -- brightness x tones, 3.13 bits
    signal a74_w  : unsigned(11 downto 0) := (others => '0');        -- a tone's width in 1/8 pixels
    signal a75_lo : unsigned(2 downto 0) := (others => '0');         -- the line below, and how many tones are taken together (1, 2, 4)
    signal a75_m  : unsigned(2 downto 0) := "001";
    signal a75_u  : unsigned(10 downto 0) := (others => '0');        -- how far up between the lines
    signal a75_w  : unsigned(11 downto 0) := (others => '0');
    signal a75_jo, a75_jt : unsigned(2 downto 0) := (others => '0'); -- how much is left of a line that is about to be dropped
    signal a76_un : unsigned(10 downto 0) := (others => '0');        -- how far from the nearer line
    signal a76_w, a77_w, a78_w, a79_w, a79_e : unsigned(11 downto 0) := (others => '0');
    signal a77_p0, a77_p1, a77_p2, a77_p3 : signed(14 downto 0) := (others => '0');
    signal a78_s0, a78_s1 : signed(18 downto 0) := (others => '0');
    type t_v3   is array (natural range <>) of unsigned(2 downto 0);
    type t_v4   is array (natural range <>) of unsigned(3 downto 0);
    type t_v5   is array (natural range <>) of unsigned(4 downto 0);
    type t_v11  is array (natural range <>) of unsigned(10 downto 0);
    signal a_l    : t_v3(76 to 88) := (others => (others => '0'));   -- the tone
    signal a_j    : t_v3(76 to 80) := (others => (others => '0'));
    signal a_fr   : t_v4(75 to 85) := (others => (others => '0'));
    signal a_fl   : std_logic_vector(75 to 83) := (others => '0');   -- the picture is nearly flat here: a tone is over 256 pixels wide
    signal a_low  : std_logic_vector(76 to 84) := (others => '0');   -- the nearer line is the one below
    signal a_nx   : std_logic_vector(76 to 79) := (others => '0');   -- there is a nearer / a farther line
    signal a_fx   : std_logic_vector(76 to 79) := (others => '0');
    signal a80_n, a80_f : unsigned(9 downto 0) := (others => '0');   -- pixels to them, x 8
    signal a80_c  : unsigned(5 downto 0) := (others => '0');
    signal a80_ok : std_logic := '0';
    signal a81_ea : unsigned(7 downto 0) := (others => '0');
    signal a82_up : std_logic := '0';
    signal s_edq  : std_logic_vector(15 downto 0) := (others => '0');
    signal a83_s, a84_s1 : signed(7 downto 0) := (others => '0');
    signal a83_k, a84_k1 : unsigned(7 downto 0) := (others => '0');
    signal a84_s  : signed(8 downto 0) := (others => '0');
    signal a84_k  : unsigned(8 downto 0) := (others => '0');

    -- cord
    signal b81_l, b81_h : signed(10 downto 0) := (others => '0');
    signal b81_ok : std_logic := '0';
    signal b82_u  : unsigned(8 downto 0) := (others => '0');
    signal b82_ok : std_logic := '0';
    signal b_in   : std_logic_vector(83 to 89) := (others => '0');
    signal b83_u, b84_u : unsigned(4 downto 0) := (others => '0');
    signal b83_sh, b84_sh : unsigned(5 downto 0) := (others => '0');
    signal b84_z  : unsigned(7 downto 0) := (others => '0');
    signal b84_t  : unsigned(4 downto 0) := (others => '0');
    signal b_xp, b_yp : unsigned(7 downto 0) := (others => '0');     -- turns of the twist across and down
    signal b85_c, b86_c : signed(5 downto 0) := (others => '0');
    signal b85_s  : signed(6 downto 0) := (others => '0');
    signal b86_t  : unsigned(3 downto 0) := (others => '0');
    signal b87_p  : signed(9 downto 0) := (others => '0');
    signal b88_p  : signed(7 downto 0) := (others => '0');
    signal c85_q  : signed(8 downto 0) := (others => '0');           -- what the slope's light is multiplied with
    signal c86_l  : signed(12 downto 0) := (others => '0');
    signal c86_h  : signed(12 downto 0) := (others => '0');
    signal c87_p  : signed(11 downto 0) := (others => '0');
    signal c85_k, c86_k, c87_k : signed(9 downto 0) := (others => '0');
    signal c88_p, c89_p : signed(11 downto 0) := (others => '0');

    -- threads
    signal r_px   : unsigned(10 downto 0) := (others => '0');        -- the pixel at t76
    signal x_px   : t_v11(77 to 81) := (others => (others => '0'));
    signal s_saq, s_slq, s_caq, s_clq, s_h1q, s_h2q, s_laq, s_lbq : std_logic_vector(15 downto 0) := (others => '0');
    signal h78_s, h81_s : unsigned(13 downto 0) := (others => '0');
    signal h78_c  : signed(10 downto 0) := (others => '0');
    signal h81_c  : signed(8 downto 0) := (others => '0');
    signal h79_p0, h79_p1, h79_p2 : signed(13 downto 0) := (others => '0');
    signal h79_p3, h80_p1, h81_a  : unsigned(13 downto 0) := (others => '0');
    signal h80_p0 : signed(14 downto 0) := (others => '0');
    signal h82_p0, h82_p1, h82_p2 : signed(11 downto 0) := (others => '0');
    signal h82_p3, h83_p1, h84_a, h85_a : unsigned(13 downto 0) := (others => '0');
    signal h83_p0 : signed(12 downto 0) := (others => '0');
    signal h82_r  : unsigned(7 downto 0) := (others => '0');
    signal h_f    : t_v5(82 to 85) := (others => (others => '0'));
    signal h_fs   : std_logic_vector(86 to 88) := (others => '0');
    signal h84_o, h84_r, h85_r, h86_r : unsigned(7 downto 0) := (others => '0');
    signal h86_a  : unsigned(6 downto 0) := (others => '0');
    signal h86_b  : unsigned(7 downto 0) := (others => '0');
    signal l88_e, l88_t : unsigned(7 downto 0) := (others => '0');
    signal l88_o, l88_b, l88_d, l88_j, l89_b, l89_j : signed(7 downto 0) := (others => '0');
    signal l89_a  : signed(9 downto 0) := (others => '0');
    signal l89_d  : unsigned(5 downto 0) := (others => '0');
    signal l90_a  : unsigned(4 downto 0) := (others => '0');
    signal l90_b  : unsigned(5 downto 0) := (others => '0');
    signal l91_l, l91_h : signed(8 downto 0) := (others => '0');
    signal l92_m  : unsigned(7 downto 0) := (others => '0');
    signal l90_s, l90_g, l91_s, l92_s, l93_s : signed(11 downto 0) := (others => '0');
    signal m_th   : std_logic_vector(89 to 91) := (others => '0');   -- thread, not cord and not cloth
    signal m_c    : t_v3(89 to 94) := (others => (others => '0'));   -- which colours: 0 cloth, 1 .. 6 thread, 7 cord
    signal m_i    : unsigned(5 downto 0) := (others => '0');         -- place on the ramp
    signal s_pyq, s_puq, s_pvq : std_logic_vector(7 downto 0) := (others => '0');

    -- cloth
    signal k0, k1, k2, k3 : unsigned(15 downto 0) := (others => '0'); -- places in the four waves, going round
    signal k_run, k_end, k_sg : std_logic := '0';
    signal k_ra   : unsigned(5 downto 0) := (others => '0');
    signal k_a    : unsigned(7 downto 0) := (others => '0');
    signal k_b    : signed(7 downto 0) := (others => '0');
    signal k_w1, k_w2, k_w3 : signed(7 downto 0) := (others => '0');
    signal k_mb   : unsigned(5 downto 0) := (others => '0');
    signal k_ma   : unsigned(7 downto 0) := (others => '0');
    signal k_pl, k_ph : signed(11 downto 0) := (others => '0');
    signal k_s    : unsigned(9 downto 0) := (others => '0');
    signal k_v    : unsigned(8 downto 0) := (others => '0');
    signal k_d    : signed(9 downto 0) := (others => '0');
    signal k_o    : unsigned(11 downto 0) := (others => '0');
    signal k_tx, k_ty : unsigned(7 downto 0) := (others => '0');     -- the twill
    signal k90_t  : unsigned(5 downto 0) := (others => '0');
    signal k91_c  : unsigned(8 downto 0) := (others => '0');

    -- its own scene
    signal w_0, w_1, w_2, w_3, w_4, w_5, w_6, w_7 : unsigned(11 downto 0) := (others => '0');
    signal w_c    : unsigned(3 downto 0) := (others => '0');         -- 8 the sea; which wave, or the cloud's tone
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

    -- the constant ROM: colours, a quarter of a sine, page 1 of the program. While the picture is drawn it belongs to the silk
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
    c_ca    <= "011" & k_ra when s_nav(10) = '0' else c_pc(8 downto 0) when c_ph = 0 else '0' & s_ra;

    p_cpu : process(clk)
        variable v_m : std_logic_vector(15 downto 0);
        variable v_s : signed(17 downto 0);
        variable v_c5 : std_logic_vector(4 downto 0);
    begin
        if rising_edge(clk) then
            v_c5 := s_crq(4 downto 0);
            if c_ad(0) = '0' then
                v_c5 := s_crq(9 downto 5);
            end if;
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
                when 10     => c_in <= x"000" & '0' & s_il & s_vc;
                when 11     => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 12     => c_in <= p_av(C_E) & (r_lst and not s_nav(10)) & "00" & x"00" & '0' & s_vc(1) & not s_vc(1) & (s_vc(1) or s_vc(0));
                when 13     => c_in <= '0' & s_crq(15 downto 10) & "000000000";
                when others => c_in <= f_ch(v_c5);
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
                        if c_pc(9) = '0' then
                            c_ir <= s_pmq;
                        elsif c_pc(8) = '0' then
                            c_ir <= s_p2q;
                        else
                            c_ir <= s_crq;
                        end if;
                        if c_pc(9 downto 8) = "11" and s_nav(10) = '0' then                  -- too late for page 1: wait for the next field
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
    w_fl  <= c_ow and c_ir(5) and c_ir(2);
    w_cw  <= c_ow and c_ir(5) and c_ir(1);
    w_sk  <= c_ow and c_ir(4) and c_ir(3);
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
            if w_nr  = '1' then s_cfl <= c_a(3); s_n <= unsigned(c_a(2 downto 0)); end if;
            if w_fl  = '1' then s_fil <= unsigned(c_a(7 downto 0)) or (7 downto 0 => c_a(8)); end if;
            if w_cw  = '1' then s_cw  <= unsigned(c_a(4 downto 0)); end if;
            if w_tl  = '1' then s_th  <= std_logic_vector(c_a(15 downto 8)); end if;
            -- the constant ROM's address goes up with every colour read, a table's with every word written
            if w_ra = '1' then
                s_ra <= unsigned(c_a(7 downto 0));
            elsif c_ph = 3 and c_ir(15) = '0' and c_ir(9) = '1' and c_ir(3 downto 2) = "11" then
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

    s_flip <= s_sw(0) xor s_cfl;                                             -- a pale jacket turns light and dark by itself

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
    -- Tables written by the processor (">ta" table and place, ">tl" low half, ">tw" write): 0 line starts, 1 steps, 2 light round the
    -- thread, 3 light along the stitch, 4 falloff from an edge, 5 .. 7 the colours
    ---------------------------------------------------------------------------
    p_rsa : process(clk)
    begin
        if rising_edge(clk) then
            if w_tw = '1' and s_ta(11 downto 9) = 0 and s_ta(0) = '0' then
                r_sa(to_integer(resize(s_ta(4 downto 1), 8))) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_saq <= r_sa(to_integer(resize(unsigned'(d_bk & a_l(76)), 8)));
        end if;
    end process;

    p_rsl : process(clk)
    begin
        if rising_edge(clk) then
            if w_tw = '1' and s_ta(11 downto 9) = 0 and s_ta(0) = '1' then
                r_sl(to_integer(resize(s_ta(4 downto 1), 8))) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_slq <= r_sl(to_integer(resize(unsigned'(d_bk & a_l(79)), 8)));
        end if;
    end process;

    p_rca : process(clk)
    begin
        if rising_edge(clk) then
            if w_tw = '1' and s_ta(11 downto 9) = 1 and s_ta(0) = '0' then
                r_ca(to_integer(resize(s_ta(3 downto 1), 8))) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_caq <= r_ca(to_integer(resize(a_l(76), 8)));
        end if;
    end process;

    p_rcl : process(clk)
    begin
        if rising_edge(clk) then
            if w_tw = '1' and s_ta(11 downto 9) = 1 and s_ta(0) = '1' then
                r_cl(to_integer(resize(s_ta(3 downto 1), 8))) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_clq <= r_cl(to_integer(resize(a_l(79), 8)));
        end if;
    end process;

    p_rla : process(clk)
    begin
        if rising_edge(clk) then
            if w_tw = '1' and s_ta(11 downto 9) = 2 then
                r_la(to_integer(resize(s_ta(6 downto 0), 8))) <= std_logic_vector(c_a(15 downto 8)) & s_th;
            end if;
            s_laq <= r_la(to_integer(resize(h86_a, 8)));
        end if;
    end process;

    p_rlb : process(clk)
    begin
        if rising_edge(clk) then
            if w_tw = '1' and s_ta(11 downto 9) = 3 then
                r_lb(to_integer(s_ta(7 downto 0))) <= std_logic_vector(c_a(15 downto 8)) & s_th;
            end if;
            s_lbq <= r_lb(to_integer(h86_b));
        end if;
    end process;

    p_red : process(clk)
    begin
        if rising_edge(clk) then
            if w_tw = '1' and s_ta(11 downto 9) = 4 then
                r_ed(to_integer(s_ta(7 downto 0))) <= std_logic_vector(c_a(15 downto 8)) & s_th;
            end if;
            s_edq <= r_ed(to_integer(a81_ea));
        end if;
    end process;

    p_rpy : process(clk)
    begin
        if rising_edge(clk) then
            if w_tw = '1' and s_ta(11 downto 9) = 5 then
                r_py(to_integer(s_ta(8 downto 0))) <= std_logic_vector(c_a(14 downto 7));   -- 0 .. 255, the colours +/- 128
            end if;
            s_pyq <= r_py(to_integer(unsigned'(m_c(94) & m_i)));
        end if;
    end process;

    p_rpu : process(clk)
    begin
        if rising_edge(clk) then
            if w_tw = '1' and s_ta(11 downto 9) = 6 then
                r_pu(to_integer(s_ta(8 downto 0))) <= std_logic_vector(c_a(15 downto 8));
            end if;
            s_puq <= r_pu(to_integer(unsigned'(m_c(94) & m_i)));
        end if;
    end process;

    p_rpv : process(clk)
    begin
        if rising_edge(clk) then
            if w_tw = '1' and s_ta(11 downto 9) = 7 then
                r_pv(to_integer(s_ta(8 downto 0))) <= std_logic_vector(c_a(15 downto 8));
            end if;
            s_pvq <= r_pv(to_integer(unsigned'(m_c(94) & m_i)));
        end if;
    end process;

    p_rh1 : process(clk)
    begin
        if rising_edge(clk) then
            s_h1q <= r_h1(to_integer(h82_r));
        end if;
    end process;

    p_rh2 : process(clk)
    begin
        if rising_edge(clk) then
            s_h2q <= r_h2(to_integer(h86_r));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Tones and edges. The brightness times the number of tones; where the lines between tones would crowd they are taken two or
    -- four at a time, and a line about to be dropped gets thinner first. One product gives the pixels to the nearer line, the rest of
    -- the tone's width those to the other one.
    ---------------------------------------------------------------------------
    p_ton : process(clk)
        variable v_p  : signed(16 downto 0);
        variable v_t  : unsigned(2 downto 0);
        variable v_n1 : unsigned(2 downto 0);
        variable v_hi : unsigned(3 downto 0);
        variable v_b, v_top, v_low : std_logic;
        variable v_k  : unsigned(1 downto 0);
        variable v_e  : signed(19 downto 0);
        variable v_r  : unsigned(12 downto 0);
        variable v_c  : unsigned(9 downto 0);
        variable v_d  : unsigned(2 downto 0);
        variable v_h  : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            -- t74
            v_p    := f_mul(f_s(d_t(14 downto 2)), s_n);
            a74_tn <= unsigned(v_p(15 downto 0));
            a74_w  <= d_gi(14 downto 3);
            -- t75: under 12 pixels four at a time, under 24 two
            if a74_w < 96 then
                a75_lo <= a74_tn(15) & "00";
                a75_m  <= "100";
                a75_u  <= a74_tn(14 downto 4);
                a75_w  <= a74_w(9 downto 0) & "00";
            elsif a74_w < 192 then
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
            -- t76
            v_n1 := s_n - 1;
            v_hi := resize(a75_lo, 4) + resize(a75_m, 4);
            v_t  := a75_lo or (a75_m - 1);
            if a75_lo = 0 then
                v_t := "000";
            elsif v_t > v_n1 then
                v_t := v_n1;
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
            v_low := v_b and (not v_top or not a75_u(10));
            a_low(76) <= v_low;
            a_nx(76)  <= v_b or v_top;
            a_fx(76)  <= v_b and v_top;
            if v_low = '1' then
                v_k := a75_lo(1 downto 0);
            else
                v_k := v_hi(1 downto 0);
            end if;
            if v_k(0) = '1' then
                a_j(76) <= a75_jo;
            elsif v_k(1) = '1' then
                a_j(76) <= a75_jt;
            else
                a_j(76) <= "111";
            end if;
            a76_un <= a75_u xor (10 downto 0 => not v_low);
            a76_w  <= a75_w;
            -- t77 .. t79
            a77_p0 <= f_mul(f_s(a76_un), a76_w(2 downto 0));
            a77_p1 <= f_mul(f_s(a76_un), a76_w(5 downto 3));
            a77_p2 <= f_mul(f_s(a76_un), a76_w(8 downto 6));
            a77_p3 <= f_mul(f_s(a76_un), a76_w(11 downto 9));
            a77_w  <= a76_w;
            a78_s0 <= resize(a77_p0, 19) + shift_left(resize(a77_p1, 19), 3);
            a78_s1 <= resize(a77_p2, 19) + shift_left(resize(a77_p3, 19), 3);
            a78_w  <= a77_w;
            v_e    := resize(a78_s1, 20) + resize(a78_s0(18 downto 6), 20);
            a79_e  <= unsigned(v_e(16 downto 5));
            a79_w  <= a78_w;
            -- t80: no line there = far away
            if a_nx(79) = '0' or a79_e(11 downto 10) /= 0 then
                a80_n <= (others => '1');
            else
                a80_n <= a79_e(9 downto 0);
            end if;
            v_r := resize(a79_w, 13) - resize(a79_e, 13);
            if a_fx(79) = '0' or v_r(11 downto 10) /= 0 then
                a80_f <= (others => '1');
            else
                a80_f <= v_r(9 downto 0);
            end if;
            -- one over the cord's width: thinner lines
            v_r := (others => '0');
            case to_integer(a_j(79)) is
                when 7 | 6  => a80_c <= resize(s_cw(4 downto 1), 6);
                when 5      => a80_c <= resize(s_cw(4 downto 1), 6) + s_cw(4 downto 3);
                when 4      => a80_c <= resize(s_cw(4 downto 1), 6) + s_cw(4 downto 2);
                when 3      => a80_c <= resize(s_cw, 6) + s_cw(4 downto 3);
                when others => a80_c <= s_cw & '0';
            end case;
            a80_ok <= '0';
            if a_nx(79) = '1' and a_j(79) >= 2 and s_sw(1) = '1' then
                a80_ok <= '1';
            end if;
            -- t81: even pixels look up the lower edge, odd ones the upper. A line about to be dropped moves off, 8 pixels a step; on the cloth
            -- everything reaches half as far
            if (a_low(80) xor r_px(0)) = '1' then
                v_c := a80_n;
                v_d := not a_j(80);
            else
                v_c := a80_f;
                v_d := "000";
            end if;
            v_h := resize(v_c(9 downto 6), 5) + v_d;
            if v_h(4) = '1' or (a_l(80) = 0 and v_h(3) = '1') then
                a81_ea <= (others => '1');
            elsif a_l(80) = 0 then
                a81_ea <= '0' & v_h(2 downto 0) & v_c(5 downto 2);
            else
                a81_ea <= '0' & v_h(3 downto 0) & v_c(5 downto 3);
            end if;
            a81_ea(7) <= r_px(0);
            a82_up <= a81_ea(7);
            -- t83, t84
            a83_s  <= signed(s_edq(15 downto 8)) xor (7 downto 0 => not a82_up);       -- (the edge below falls the other way)
            a83_k  <= unsigned(s_edq(7 downto 0));
            a84_s1 <= a83_s;
            a84_k1 <= a83_k;
            a84_s  <= resize(a83_s, 9) + a84_s1;
            a84_k  <= resize(a83_k, 9) + a84_k1;

            a_fl            <= a74_w(11) & a_fl(75 to 82);
            a_l(77 to 88)   <= a_l(76 to 87);
            a_j(77 to 80)   <= a_j(76 to 79);
            a_low(77 to 84) <= a_low(76 to 83);
            a_nx(77 to 79)  <= a_nx(76 to 78);
            a_fx(77 to 79)  <= a_fx(76 to 78);
            a_fr(75)        <= a74_tn(12 downto 9);
            a_fr(76 to 85)  <= a_fr(75 to 84);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The gold cord: a round, twisted strand along the nearer line, and all that the lamp does to a slope. The slope's light is
    -- multiplied with the falloff from the two edges, or, on the cord, with the place across it.
    ---------------------------------------------------------------------------
    p_crd : process(clk)
        variable v_p  : signed(13 downto 0);
        variable v_u  : unsigned(8 downto 0);
        variable v_t  : unsigned(4 downto 0);
        variable v_d  : unsigned(4 downto 0);
        variable v_q, v_r : signed(8 downto 0);
        variable v_nl : signed(7 downto 0);
        variable v_n  : unsigned(6 downto 0);
        variable v_m  : signed(16 downto 0);
        variable v_c  : signed(11 downto 0);
        variable v_i  : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            -- t81, t82: place across the cord, 32 = its rim
            b81_l  <= f_mul(f_s(a80_n(6 downto 0)), a80_c(2 downto 0));
            b81_h  <= f_mul(f_s(a80_n(6 downto 0)), a80_c(5 downto 3));
            b81_ok <= '0';
            if a80_n(9 downto 7) = 0 then
                b81_ok <= a80_ok;
            end if;
            v_p    := resize(b81_l, 14) + shift_left(resize(b81_h, 14), 3);
            b82_u  <= unsigned(v_p(12 downto 4));
            b82_ok <= b81_ok;
            -- t83
            b83_u    <= b82_u(4 downto 0);
            b_in(83) <= '0';
            b83_sh   <= (others => '0');
            if b82_ok = '1' then
                if b82_u(8 downto 5) = 0 then
                    b_in(83) <= '1';
                elsif b82_u(8 downto 5) < 3 then
                    v_u    := b82_u - 32;
                    b83_sh <= to_unsigned(C_CS(to_integer(v_u(5 downto 2))), 6);
                end if;
            end if;
            b_in(84 to 89) <= b_in(83 to 88);
            -- t84: height, twist
            b84_u  <= b83_u;
            b84_sh <= b83_sh;
            b84_z  <= to_unsigned(C_CZ(to_integer(b83_u)), 8);
            if (d_st5(1) or a_fl(83)) = '1' then
                v_t := b_yp(7 downto 3);
            else
                v_t := b_xp(7 downto 3);
            end if;
            v_t := v_t xor (4 downto 0 => (d_st5(1) xnor d_st5(0)) and not a_fl(83));    -- (one way all over where it is flat)
            v_d := resize(b83_u(4 downto 2), 5) + b83_u(4 downto 4);
            if a_low(83) = '1' then
                b84_t <= v_t + v_d;
            else
                b84_t <= v_t - v_d;
            end if;
            if p_av(83) = '0' then
                b_xp <= (others => '0');
            else
                case s_vc is
                    when "00"   => v_i := to_unsigned(27, 8);
                    when "01"   => v_i := to_unsigned(40, 8);
                    when others => v_i := to_unsigned(54, 8);
                end case;
                b_xp <= b_xp + v_i;
            end if;
            if s_fld = '1' then
                b_yp <= (others => '0');
            elsif k_end = '1' then
                case to_integer(unsigned'(s_il & unsigned(s_vc))) is
                    when 0      => v_i := to_unsigned(27, 8);
                    when 1      => v_i := to_unsigned(40, 8);
                    when 2      => v_i := to_unsigned(51, 8);
                    when 3      => v_i := to_unsigned(61, 8);
                    when 4      => v_i := to_unsigned(54, 8);
                    when 6      => v_i := to_unsigned(101, 8);
                    when others => v_i := to_unsigned(121, 8);
                end case;
                b_yp <= b_yp + v_i;
            end if;
            -- t85: falloff and the cord's shadow (on the side away from the lamp), or the place across the cord
            v_q := a84_s;
            v_r := (others => '0');
            if a_low(84) = '1' then
                if d_nl(10) = '1' then
                    v_r := signed(resize(b84_sh, 9));
                end if;
            elsif d_nl(10) = '0' then
                v_r := not signed(resize(b84_sh, 9));
            end if;
            if b_in(84) = '1' then
                v_q := signed(resize(b84_u, 9));
                v_q := v_q(7 downto 0) & '1';
                if a_low(84) = '0' then
                    v_q := not v_q;
                end if;
                v_r := (others => '0');
            end if;
            c85_q <= v_q + v_r;
            if b_in(84) = '1' then
                c85_k <= signed(resize(b84_z, 10));
            else
                c85_k <= not signed(resize(a84_k, 10));
            end if;
            b85_c <= to_signed(C_CC(to_integer(b84_t)), 6);
            b85_s <= to_signed(C_SN(to_integer(b84_t)), 7);
            -- t86, t87: slope's light x that; the twist
            v_nl  := d_nl(10 downto 3);
            c86_l <= resize(f_mul(c85_q, unsigned(v_nl(3 downto 0))), 13);
            c86_h <= resize(f_muls(c85_q, v_nl(7 downto 4)), 13);
            v_n   := unsigned(v_nl(6 downto 0)) xor (6 downto 0 => v_nl(7));
            if v_n(6) = '1' then
                b86_t <= to_unsigned(2, 4);
            else
                b86_t <= to_unsigned(C_TL(to_integer(v_n(5 downto 2))), 4);
            end if;
            b86_c <= b85_c;
            if b_in(85) = '1' then
                c86_k <= c85_k + b85_s;
            elsif a_l(85) = 0 then
                c86_k <= c85_k;
            else
                c86_k <= c85_k + signed(resize(a_fr(85), 10)) + signed(resize(a_fr(85), 10));
            end if;
            v_m   := resize(c86_l, 17) + shift_left(resize(c86_h, 17), 4);
            c87_p <= v_m(16 downto 5);
            c87_k <= c86_k;
            b87_p <= f_mul(b86_c, b86_t);
            -- t88, t89
            v_c   := c87_p;
            if a_l(87) = 0 and b_in(87) = '0' and c87_p(11) = '0' then          -- (the cloth lies flat: an edge can only shade it)
                v_c := (others => '0');
            end if;
            c88_p <= v_c + c87_k;
            b88_p <= b87_p(9 downto 2);
            if b_in(87) = '0' then
                b88_p <= (others => '0');
            end if;
            c89_p <= c88_p + b88_p;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Threads. For the pixel's tone: across = its line start + x times a step = which row of thread and where in it; along = the same
    -- with other numbers and a chance offset for the row = which stitch and where in it. A chance for the stitch is its shade and
    -- when it goes in. Light round the thread and along the stitch come from two tables the processor makes for the lamp.
    ---------------------------------------------------------------------------
    p_thr : process(clk)
        variable v_i4 : unsigned(3 downto 0);
        variable v_a  : signed(9 downto 0);
        variable v_d  : unsigned(7 downto 0);
        variable v_m  : signed(12 downto 0);
        variable v_th : std_logic;
        variable v_s  : signed(12 downto 0);
        variable v_bl : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            if p_av(76) = '0' then
                r_px <= (others => '0');
            else
                r_px <= r_px + 1;
            end if;
            x_px(77)       <= r_px;
            x_px(78 to 81) <= x_px(77 to 80);
            -- across: t78 .. t81, 8.6 bits
            h78_s  <= unsigned(s_saq(15 downto 2));
            h78_c  <= signed(s_caq(10 downto 0));
            h79_p0 <= f_mul(h78_c, x_px(78)(2 downto 0));
            h79_p1 <= f_mul(h78_c, x_px(78)(5 downto 3));
            h79_p2 <= f_mul(h78_c, x_px(78)(8 downto 6));
            h79_p3 <= h78_s + unsigned(shift_left(resize(f_mul(h78_c, x_px(78)(10 downto 9)), 14), 5));
            h80_p0 <= resize(h79_p1, 15) + h79_p0(13 downto 3);
            h80_p1 <= h79_p3 + unsigned(shift_left(h79_p2, 2));
            h81_a  <= h80_p1 + unsigned(h80_p0(14 downto 1));
            -- t82: the row's chance
            for i in 0 to 5 loop                                                -- S10: all of it is laid again every 8 / 60 s
                v_bl(7 - i) := o_dr(3 + i) and s_sw(3);
            end loop;
            v_bl(1 downto 0) := "00";
            h82_r  <= h81_a(13 downto 6) + (v_bl xor shift_left(resize(a_l(81), 8), 5));
            h_f(82) <= h81_a(5 downto 1);
            h_f(83 to 85) <= h_f(82 to 84);
            h84_o  <= unsigned(s_h1q(15 downto 8));
            h84_r  <= unsigned(s_h1q(7 downto 0));
            -- along: t81 .. t85, 6.8 bits
            h81_s  <= unsigned(s_slq(15 downto 2));
            h81_c  <= signed(s_clq(8 downto 0));
            h82_p0 <= f_mul(h81_c, x_px(81)(2 downto 0));
            h82_p1 <= f_mul(h81_c, x_px(81)(5 downto 3));
            h82_p2 <= f_mul(h81_c, x_px(81)(8 downto 6));
            h82_p3 <= h81_s + unsigned(shift_left(resize(f_mul(h81_c, x_px(81)(10 downto 9)), 14), 5));
            h83_p0 <= resize(h82_p1, 13) + h82_p0(11 downto 3);
            h83_p1 <= h82_p3 + unsigned(shift_left(resize(h82_p2, 14), 2));
            h84_a  <= h83_p1 + unsigned(resize(h83_p0(12 downto 1), 14));
            h85_a  <= h84_a + h84_o;
            h85_r  <= h84_r;
            -- t86: addresses
            h86_r  <= h85_r + h85_a(13 downto 8);
            v_i4   := h_f(85)(3 downto 0) xor (3 downto 0 => not h_f(85)(4));
            h86_a  <= a_l(85) & v_i4;
            h_fs(86) <= h_f(85)(4);
            h_fs(87 to 88) <= h_fs(86 to 87);
            h86_b  <= a_l(85) & h85_a(7 downto 3);
            -- t88
            l88_e  <= unsigned(s_laq(15 downto 8));
            l88_o  <= signed(s_laq(7 downto 0));
            l88_b  <= signed(s_lbq(15 downto 8));
            l88_d  <= signed(s_lbq(7 downto 0));
            l88_t  <= unsigned(s_h2q(15 downto 8));
            l88_j  <= signed(s_h2q(7 downto 0));
            -- t89: what is drawn here: thread, cord or cloth
            if h_fs(88) = '1' then
                l89_a <= resize(f_s(l88_e), 10) + l88_o;
            else
                l89_a <= resize(f_s(l88_e), 10) - l88_o;
            end if;
            l89_b <= l88_b;
            v_d   := unsigned(l88_d xor (7 downto 0 => l88_d(7)));
            l89_d <= v_d(5 downto 0);
            if v_d(7 downto 6) /= 0 then
                l89_d(5) <= '1';
            end if;
            v_th  := '0';
            if a_l(88) /= 0 and b_in(88) = '0' and (l88_t < s_fil or (s_sw(1) = '0' and l88_t(7 downto 5) = 0)) then   -- (never bare without the cord)
                v_th := '1';
            end if;
            m_th(89)       <= v_th;
            m_th(90 to 91) <= m_th(89 to 90);
            l89_j <= (others => '0');
            m_c(89) <= "000";
            if b_in(88) = '1' then
                m_c(89) <= "111";
            elsif v_th = '1' then
                m_c(89) <= f_col(a_l(88), s_n);
                l89_j   <= l88_j;
            elsif a_l(88) /= 0 then
                l89_j   <= to_signed(-25, 8);
            elsif s_sw(2) = '1' then
                l89_j   <= l88_j;
            end if;
            m_c(90 to 94) <= m_c(89 to 93);
            -- t90
            l90_s <= resize(l89_a, 12) + shift_left(resize(l89_b, 12), 1);
            if m_th(89) = '0' then
                l90_s <= (others => '0');
            end if;
            l90_g <= c89_p + l89_j;
            v_a   := l89_a - 32;
            if v_a(9) = '1' then
                l90_a <= (others => '0');
            elsif v_a(8 downto 7) /= 0 then
                l90_a <= (others => '1');
            else
                l90_a <= unsigned(v_a(6 downto 2));
            end if;
            l90_b <= to_unsigned(C_BS(to_integer(l89_d(4 downto 0))), 6);
            if l89_d(5) = '1' then
                l90_b <= (others => '0');
            end if;
            -- t91
            l91_s <= l90_s + l90_g;
            l91_l <= resize(f_mul(f_s(l90_b), l90_a(2 downto 0)), 9);
            l91_h <= f_mul(f_s(l90_b), l90_a(4 downto 3));
            -- t92, t93
            l92_s <= l91_s + signed(resize(k91_c, 12));
            v_m   := resize(l91_l, 13) + shift_left(resize(l91_h, 13), 3);
            l92_m <= unsigned(v_m(10 downto 3));
            if m_th(91) = '0' then
                l92_m <= (others => '0');
            end if;
            l93_s <= l92_s + signed(resize(l92_m, 12));
            -- t94: the ramps have 64 steps; a pattern of 2 x 2 pixels hides them
            v_s := resize(l93_s, 13) + signed(resize(unsigned'((r_px(0) xor d_bk) & d_bk), 13));
            if v_s(12) = '1' then
                m_i <= (others => '0');
            elsif v_s(11 downto 8) /= 0 then
                m_i <= (others => '1');
            else
                m_i <= unsigned(v_s(7 downto 2));
            end if;
            -- t96
            s_ey <= unsigned(s_pyq) & unsigned(s_pyq(7 downto 6));
            s_eu <= signed(s_puq) & "00";
            s_ev <= signed(s_pvq) & "00";
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The jacket's cloth: silk in long soft folds, four slow waves of which three are bent by the ones before, worked out once every
    -- eight pixels (q = s_x(2 downto 0)) from a quarter of a sine in the constant ROM; or the ribs of denim over half of it.
    -- The processor gives the waves' places at the start of every line, four words (">sk") after the line before has been drawn.
    ---------------------------------------------------------------------------
    k_ra <= k_a(5 downto 0) xor (5 downto 0 => k_a(6));

    p_slk : process(clk)
        variable v_q  : unsigned(2 downto 0);
        variable v_st : unsigned(15 downto 0);
        variable v_w, v_c : signed(7 downto 0);
        variable v_p  : signed(14 downto 0);
        variable v_n  : unsigned(9 downto 0);
        variable v_i4 : unsigned(3 downto 0);
        variable v_i  : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            v_q := s_x(2 downto 0);
            k_end <= p_av(C_E + 1) and not p_av(C_E);
            if s_x = 39 then
                k_run <= '1';
            elsif k_end = '1' then
                k_run <= '0';
            end if;
            -- the waves' steps over a cell
            case to_integer(unsigned'(v_q(1 downto 0) & unsigned(s_vc))) is
                when 0       => v_st := to_unsigned(162, 16);
                when 1       => v_st := to_unsigned(244, 16);
                when 2 | 3   => v_st := to_unsigned(325, 16);
                when 4       => v_st := to_unsigned(304, 16);
                when 5       => v_st := to_unsigned(456, 16);
                when 6 | 7   => v_st := to_unsigned(608, 16);
                when 8       => v_st := to_unsigned(372, 16);
                when 9       => v_st := to_unsigned(558, 16);
                when 10 | 11 => v_st := to_unsigned(745, 16);
                when 12      => v_st := unsigned(to_signed(-535, 16));
                when 13      => v_st := unsigned(to_signed(-802, 16));
                when others  => v_st := unsigned(to_signed(-1070, 16));
            end case;
            if k_run = '0' then
                v_st := unsigned(c_a(15 downto 0));
            end if;
            if k_end = '1' or s_fld = '1' then
                k0 <= (others => '0');
                k1 <= (others => '0');
                k2 <= (others => '0');
                k3 <= (others => '0');
            elsif (k_run = '1' and v_q(2) = '0') or w_sk = '1' then
                k3 <= k0 + v_st;
                k2 <= k3;
                k1 <= k2;
                k0 <= k1;
            end if;
            -- how the waves before bend this one
            v_w := k_w1;
            v_c := (others => '0');
            if v_q(1) = '1' then
                v_w := k_w2;
                v_c := shift_right(k_w3, 2);
            end if;
            k_b <= shift_right(v_w, 1) + shift_right(v_w, 3) + v_c;
            if v_q = 7 then
                k_b <= (others => '0');
            end if;
            if v_q(2) = '0' then
                k_a <= k0(15 downto 8) + unsigned(k_b);
            end if;
            k_sg <= k_a(7);
            v_w  := signed(unsigned'('0' & unsigned(s_crq(14 downto 8)))) xor (7 downto 0 => k_sg);
            case to_integer(v_q) is
                when 2      => k_w1 <= v_w;
                when 3      => k_w2 <= v_w;
                when 4      => k_w3 <= v_w;
                when others => null;
            end case;
            -- light on the folds: 50 + wave x (.74 + .26 third wave) + its seventh power x (.62 + .38 first wave)
            if v_q = 5 then
                k_ma <= unsigned(v_w) xor x"80";
                k_mb <= to_unsigned(47, 6) + unsigned(resize(k_w3(7 downto 3), 6));
            else
                k_ma <= unsigned(s_crq(7 downto 0)) and (7 downto 0 => not k_sg);
                k_mb <= to_unsigned(39, 6) + unsigned(resize(k_w1(7 downto 3), 6)) + unsigned(resize(k_w1(7 downto 4), 6));
            end if;
            k_pl <= f_mul(f_s(k_ma), k_mb(2 downto 0));
            k_ph <= f_mul(f_s(k_ma), k_mb(5 downto 3));
            v_p  := resize(k_pl, 15) + shift_left(resize(k_ph, 15), 3);
            v_n  := k_s;
            if v_q = 7 then
                v_n := to_unsigned(50, 10);
            end if;
            if v_q = 7 or v_q = 0 then
                k_s <= v_n + unsigned(v_p(14 downto 7));
            end if;
            -- eight steps to the next value
            if v_q = 1 then
                k_o <= k_v & "000";
                k_d <= f_s(k_s(8 downto 0)) - f_s(k_v);
                k_v <= k_s(8 downto 0);
            else
                k_o <= unsigned(signed(k_o) + resize(k_d, 12));
            end if;

            -- the twill: .55 across to 1 down, a rib every 8 pixels
            if p_av(89) = '0' then
                k_tx <= k_ty;
            else
                case s_vc is
                    when "00"   => v_i := to_unsigned(18, 8);
                    when "01"   => v_i := to_unsigned(26, 8);
                    when others => v_i := to_unsigned(35, 8);
                end case;
                k_tx <= k_tx + v_i;
            end if;
            if s_fld = '1' then
                k_ty <= (others => '0');
            elsif k_end = '1' then
                case to_integer(unsigned'(s_il & unsigned(s_vc))) is
                    when 0      => v_i := to_unsigned(32, 8);
                    when 1      => v_i := to_unsigned(48, 8);
                    when 2      => v_i := to_unsigned(60, 8);
                    when 3      => v_i := to_unsigned(72, 8);
                    when 4      => v_i := to_unsigned(64, 8);
                    when 6      => v_i := to_unsigned(120, 8);
                    when others => v_i := to_unsigned(144, 8);
                end case;
                k_ty <= k_ty + v_i;
            end if;
            v_i4  := k_tx(6 downto 3) xor (3 downto 0 => k_tx(7));
            k90_t <= to_unsigned(C_TW(to_integer(v_i4)), 6);
            -- t91: the cloth; nothing under thread and cord
            if s_sw(2) = '1' then
                k91_c <= resize(k_o(11 downto 4), 9) + resize(k90_t, 9) + 64;
            else
                k91_c <= k_o(11 downto 3);
            end if;
            if m_th(90) = '1' or m_c(90) = "111" then
                k91_c <= (others => '0');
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
    -- Its own scene: a mountain with snow, the sun in a ring, bars of cloud, a sea. One cell every eight clocks, on the last line of a
    -- row of cells. Eight numbers go round in w_0 .. w_7 (the processor writes them during the line before); four of them step on by a cell:
    --   0 x from the mountain's middle   1 x from the sun's, or a wave's phase   2 x from the cloud's   3 y
    --   4 y in the circle or the wave    5 half the cloud's length               6 where the mountain's light side begins   7 what is behind it all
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
                    if w_c(3) = '1' then                                        -- a wave is 204, 171 or 146 pixels long
                        case to_integer(unsigned'(w_c(1 downto 0) & unsigned(s_vc))) is
                            when 0      => v_st := to_unsigned(40, 12);
                            when 1      => v_st := to_unsigned(60, 12);
                            when 2 | 3  => v_st := to_unsigned(80, 12);
                            when 4      => v_st := to_unsigned(48, 12);
                            when 5      => v_st := to_unsigned(72, 12);
                            when 6 | 7  => v_st := to_unsigned(96, 12);
                            when 8      => v_st := to_unsigned(56, 12);
                            when 9      => v_st := to_unsigned(84, 12);
                            when others => v_st := to_unsigned(112, 12);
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

            -- how far to the side; a wave's phase is folded in the middle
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
            -- distances: below the ridge, above the snow's edge, inside the cloud's end; square of the distance to the sun, or depth in a wave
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
            -- the sun is a cone, the ring and a wave's foam are a fold
            v_t := unsigned(w_u(7 downto 0)) xor (7 downto 0 => w_u(8));
            if w_u(12) = '1' then
                w_f <= not unsigned(w_u(8 downto 0));
                if w_u(11 downto 9) /= "111" then
                    w_f <= (others => '1');
                end if;
                if w_c(3) = '1' then
                    w_f <= (others => '0');
                end if;
            elsif w_u(11 downto 9) /= 0 then
                w_f <= (others => '0');
            else
                w_f <= v_t & '0';
                if w_c(3) = '1' then                                            -- foam is 21 pixels thick
                    w_f <= (v_t(6 downto 0) & "00") or (8 downto 0 => v_t(7));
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
            if v_q /= 2 and (w_fr = '1' or (w_c(3) = '1' and w_c(1) = '1')) then   -- too far out; nothing behind the last wave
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
                when 5      => v_c := to_unsigned(137, 9);
                when 6      => v_c := to_unsigned(187, 9);
                when 0      => v_c := to_unsigned(476, 9);
                when 2      =>
                    if w_c(3) = '1' then
                        v_c := to_unsigned(486, 9);
                    elsif w_u(12) = '1' then
                        v_c := to_unsigned(300, 9);
                    else
                        v_c := to_unsigned(397, 9);
                    end if;
                when 3      =>
                    if w_c(0) = '1' then
                        v_c := to_unsigned(476, 9);
                    else
                        v_c := to_unsigned(397, 9);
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
            elsif v_q = 3 and w_c(3) = '1' and w_u(12) = '0' and w_u(11 downto 8) /= 0 then
                if w_c(0) = '1' then
                    v_b := to_unsigned(137, 9);
                else
                    v_b := to_unsigned(212, 9);
                end if;
            end if;
            w_v <= v_b;
            if (v_q = 6 or v_q = 0 or v_q = 2 or v_q = 3 or v_q = 4) and w_m > v_b then
                w_v <= w_m;
            end if;
            if v_q = 5 then
                s_hv <= (w_v & "000") xor (11 downto 0 => s_sw(0));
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
