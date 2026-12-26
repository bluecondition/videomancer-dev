-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Nitrate
-- Author:              czartroniks
--
-- The picture is a strip of film that has caught fire in the projector: it browns, blisters and burns through with a thin line of fire, and
-- in the holes there is only the bare lamp. Every pixel has a heat: a drifting cloud, the picture itself (its dark or its light parts first),
-- whatever moves, and the push of the blisters, all against a level set by P12. One table turns the heat into how much film, how much blister
-- and how much fire or lamp there is. The film is the live picture with the grain, the scratches and the colours of its print.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch (U / V swapped here: inside, U is Cb and V is Cr), source, field start s_fld, counters
--   p_osc     the built-in picture for S11 = Osc: three smooth travelling waves, clipped into soft coloured lights
--   p_rlv     a ring in block RAM carries picture, avid and syncs to the last stages
--   p_cam     K6: the picture fades to the countdown leader
--   p_cell    the cell clock, and the two lines counted down the screen: one for the cells coming in, one for the map on its way out
--   p_cap     80 x 45 cells: 8 x 8 samples each
--   p_pas     two passes a row of cells: a smooth, levelled map of the whole frame's brightness, one field old, that lies exactly on the
--             live picture. A: two one-pole steps down, one across. B: one step back across, levels, how much the picture counts, movement
--   p_srv     counts the cells beyond a line, for the automatic levels
--   p_cpu     a tiny processor: levels, knobs, creep, the leader's clock and hand, and for every line the scratches, the strip's holes and the
--             figure's row. The rest of its time it draws the tables the picture is looked up in, over and over, so a turned knob shows at
--             once. Its program is in this file, in the lines that start with "--|"; the table r_pm below them is made from those lines
--   p_red     the map worked out for the next line, a column at a time, straight between two rows
--   p_walk    the same along the line, straight between two columns
--   p_ne      the clock of the two slow units:
--   p_cld       the cloud
--   p_bli       the blisters, two sizes, their height and the lamp's spot on them
--   p_mov     what moves: a slow copy of the map on 40 x 23 points
--   p_mid     how far a pixel is from the middle, squared: the lamp gets warmer with it; the leader's rings
--   p_fig, p_lead   the leader's figures, its hand, rings and cross
--   p_edge    the strip and its holes
--   p_heat    the heat, and the code it is looked up by
--   p_rtb     the tables
--   p_wear    scratches and specks
--   p_film    grain, the print, what is left of the picture's own colour
--   p_skin    the light and colour of the blisters
--   p_mix     film x its share + blister x its share + the rest
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it.
--
--   t4   s4_y, s4_oy       t5   s5_y; s_x = the pixel's number (it runs on after the line)
--   t8   d_t the map, 8.4 bits (0 .. 4095); h_nb cloud + blisters - what has to be reached; x_dd the distance; e_fg the figure
--   t9   h_e the heat      t10  h_cf its code, x_wm the lamp's warmth, k_st the strip, s_ow the leader        t11  h_c0 the code
--   t13  (C_P) l_y, l_u, l_v the live picture: light is the 10-bit code (black 64, white 940), colour +-256; p_av(C_P) = it holds a pixel
--   t14  f_l the film's light, b_a, h_c      t15  out of the tables      t16  shares and colours      t17  products      t18  their sum
--   t20  (C_E) s_ey, s_eu, s_ev              C_E + 4 = data_out
--
-- The map: 80 x 45 cells, 24 pixels each at 1080 lines, 16 at 720, 9 at SD; 48 rows are kept (three below the picture, for the smoothing).
-- A row of cells is finished when the row below it has come in, and only then written: the lines being drawn never use a half-new map.
-- The parts of the picture are measured in pixels of 1080 lines: a pixel is 1, 1.5 or 2 of them wide, so they look the same at every size.

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture nitrate of program_top is

    constant C_T   : natural := 8;             -- the stage of d_t
    constant C_P   : natural := 13;            -- the stage of l_y, l_u, l_v
    constant C_E   : natural := 20;            -- the stage of s_ey, s_eu, s_ev
    constant C_LAT : natural := C_E + 4;       -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)
    constant C_AHEAD : natural := 57;          -- the slow units' clocks before a line
    constant C_PB  : natural := 8;             -- bits of the map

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

    -- the place of a cell in a map of 48 rows of 80: the last 16 columns lie behind row 47
    function f_ma(r : unsigned(5 downto 0); c : unsigned(6 downto 0)) return unsigned is
    begin
        if c(6) = '1' then
            return "11" & r & c(3 downto 0);
        end if;
        return r & c(5 downto 0);
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_r32  is array (0 to 255)  of std_logic_vector(31 downto 0);
    type t_r8   is array (0 to 511)  of std_logic_vector(7 downto 0);
    type t_r12  is array (0 to 1023) of std_logic_vector(11 downto 0);
    type t_map  is array (0 to 4095) of std_logic_vector(C_PB - 1 downto 0);
    constant C_PMN : natural := 1024;                                                    -- the processor's memory, words
    type t_pm   is array (0 to C_PMN - 1) of std_logic_vector(15 downto 0);

    signal r_lv  : t_r32  := (others => (others => '0'));   -- the live picture, avid and syncs
    signal r_ca  : t_r16  := (others => (others => '0'));   -- a cell row's running sums; the two states of the steps down (f_th)
    signal r_cb  : t_r16  := (others => (others => '0'));   -- the map on this line and the next, two banks of 80; the row between the passes (f_th)

    ---------------------------------------------------------------------------
    -- Two tiles of 32 x 32 points that repeat, each as its even and its odd columns (two points side by side are read at once).
    -- C_CLOUD: a smooth random cloud, 0 .. 63.  C_BLIS: 4 x 4 blisters, height (5 bits) and the lamp's spot on it (3 bits)
    ---------------------------------------------------------------------------
    -- <tiles
    constant C_CLOUD0 : std_logic_vector(0 to 4095) :=
        x"161421253121221A1E2123282B1F1E220D0E1E252C29261C131A2E312B272A2F" &
        x"131910222A2A2715181B24282A262A28221E201C2D372F1423242B281E1C2D28" &
        x"2C2321202D3E33242A26272428232B29232D2123183935241A262D2016261A23" &
        x"242A2324242C2C282A2021241D1C16271C27231F302421263023222218111A20" &
        x"1A242A1A261D1A112E2D2A221E18211B111A24201C151C10222C312B201A111A" &
        x"101E262221191312212E2A27221E0C17171C291E241417101D2F2D1E1B1C1711" &
        x"1D131C1F2014141119272022241C201E0C0C161B15130C0C101C22281B181A12" &
        x"0B06181B17080A131A1B27251D15140A0B08161917000A171B172A251E140B09" &
        x"0A0E1B1716060A1820182B231B14160911192425180D0D1F281E1E2316182018" &
        x"1D1F1D1C1C14141B222B292B251D1D222A251D1A1E16161D21282E2D251F1E22" &
        x"35291D1D201D1C1F23292F2C241E1F2B36291E2124252222252A2E29211C1E2C" &
        x"32291F2227282523282A2C271F1B1C292B2821222B2C29262A2A2A241D191924" &
        x"232622252F2F2D2A2C2928211B14161E1B23252A31302F2E2B26211C1C131016" &
        x"131E272E3331312F28241C191E150C0E0F1C292F3433312F28241D181D150A0A" &
        x"0F1F2B2D32312F2E2B251F1B1A0F0508132128282E29282A2B24221E1A0D070C" &
        x"172025262A212124252124211E110D121B1D2024271E1B1F1F1F24221F151017";
    constant C_CLOUD1 : std_logic_vector(0 to 4095) :=
        x"111B1F262F231C171A2322252B201D1D0F151B2C30231C1918212F272C23241E" &
        x"101D142A292B22111A2126242A2C25231A20182533311E20202A28251A2E2324" &
        x"24262320283F2B2822302A21242A22262E291A212F3E2A24242A281B261C1C26" &
        x"30211F1E312F1F2B2D231B22211817272123202928251F302D20242612152126" &
        x"192F1A26271A131A312B2B1E1C191E1E131F1F1D1D1117102E2A27221D15141B" &
        x"0F2E23281D1A13142A2F26261E1B0D18132A2024181A0E13272F231C1A200C13" &
        x"14201F21191816181E291E221A1D1B120E13161B15130A18191F23241B181811" &
        x"0C0B1A18170B0E1C181C262212140A110610191A0D06111F151E24291311090F" &
        x"0A1718141211131A192921211D16140E151E201B1209111E251E1D1E14181915" &
        x"1D1F1C20120D182025262B2A201F231C27221A1C1B161A1F242B3029231F1F27" &
        x"2F231B1F1F1C1E21262C2F28221C25312F221F2325242123272C2C251F1A2633" &
        x"2E23202528282325282B2A231E19242F2A2520272C2C26292A2A27211C161F28" &
        x"2425222B2F2F2A2C2B28241E19121B211F25272F30302E2C29241D1D19101319" &
        x"18232B313231302B2721181D1A100B1015232D323433302A2721191C1910080C" &
        x"16272C30322F2F2C29211D1B1509050C1827272B2C262A2B2920221C14080911" &
        x"1A242429261F23252421241F180D0F161C1D2327221B1E1F202223211A11131A";
    constant C_BLIS0 : std_logic_vector(0 to 4095) :=
        x"A7C9C0C07800B0C8A8D3E8B800BDD8C0CBE8C8880000709860E0F8C87AE2E088" &
        x"D8F8D8000000526848D8F0C898F0F0A0D0F8D0000000ADB868C8E0B090E8F098" &
        x"C0E0B800007AD3D8A090B87870D8D87888B888000099E9F0B800600000A8B000" &
        x"0060000000A0F0F8C000000000927800000070200090E0F0B80000007CD2C000" &
        x"0097B998008BD3D8B8005378AAE8E06000C5E0C038A9E9F0C848B6C8B8F8E878" &
        x"58D9F0D870B0F0F8D060DAE8A8F0E06868D8F8E080A8E8F0D058E8F8B0D0C000" &
        x"60D8F0D87098D8E8C040E0F0A898880000C0E0C84068C0C8A000C0D080000000" &
        x"0098C0A000008898580078980000006080287840000000300000B6B000009EB0" &
        x"B0000040000000000020DAE06031C5D8D01897C0000000000058E8F08070D9F0" &
        x"D840CBE88800AA780040E0E87080E0F8D018D8F89893E1C00000B8C00070D8F0" &
        x"B800C8E888B1F8D8000060700038C8E0800090B800B0F0D800000000000098B8" &
        x"000000300088D8B80000000000001868000000000000A0700099500000000000" &
        x"00000000000000009DD9B000000000000000595800000060B9F0D00000000000" &
        x"0042ACB0580096B1C0F8D000000069180094D3D89841C5D8B8E8B8000086B998" &
        x"38AAE9E8B879DAF0D0B8800000B5E1C870B8F0F0C088E0F8D870000000C9F0E0" &
        x"78B0F0F0C088E0F8D868880018D0F8E068A0E0E0A868D0E8C8AFC89000C8F0D8";
    constant C_BLIS1 : std_logic_vector(0 to 4095) :=
        x"C4C0C8A80088C8C0A2E9E07897C8D890E1E0906000009088B0F0E890C3E8C092" &
        x"F0F0A00000006930B0F0E888D0F8D8A0F0F098000086B9A090D8D060D0F8D0A0" &
        x"D8D8780000BDE1C848B0A800B8E0B880B0B0000000C9F0E07850380080B88800" &
        x"4848000018D0F8E0800000006C900000005A600000C8F0D870000000BED09000" &
        x"43B4B05800BDE1D080007948DAF0B80094DAD89858D2F0E0A075CAA8E0F8C000" &
        x"A9E9E8B868D8F8E8A8AAE8D0D8F0B800B8F0F0C060D0F0E8A8B8F8E0B8D89800" &
        x"B0E8F0B830C0E8D890B0F0D878A0300090D8D8A000A0C8C06088D0B800000000" &
        x"50B0B86800609888000098700000594000687000000030000075C180005CB3A8" &
        x"780039000000000000B3E8B8009DDAD0A000BB980000000000C0F8D000B9F0E8" &
        x"A879E9D00096A80000B8F0C000C0F8F0A090F0E000CCD8700080D09800B8F0E8" &
        x"7870E8D018E0F098000080000098D8D00000B89810E0F098000000000058B0A8" &
        x"0000280000C8D8680000000000006048000000000080A0008590000000000000" &
        x"0000000000000000CCD04800000000000000681000005150E1E8880000000000" &
        x"008FB190005CABA0E8F090000049600000BDD9C0409DD2D0D8E0680000ADB058" &
        x"60D2F0D878BAE9E8A8B000007AD3D8A070E0F8E088C0F0F0B820000099E9F0B8" &
        x"68D8F8E080C0F0F0B0827000A0F0F8C07BC8E8D060B0E0E0A0C3B80090E8E8B8";
    -- tiles>

    function f_r8(v : std_logic_vector) return t_r8 is
        variable r : t_r8;
    begin
        for i in 0 to 511 loop
            r(i) := v(8 * i to 8 * i + 7);
        end loop;
        return r;
    end function;

    constant C_TN0 : t_r8 := f_r8(C_CLOUD0);
    constant C_TN1 : t_r8 := f_r8(C_CLOUD1);
    constant C_TB0 : t_r8 := f_r8(C_BLIS0);
    constant C_TB1 : t_r8 := f_r8(C_BLIS1);

    -- The leader's figures, 8 to 2: 8 columns x 12 rows of points, 0 .. 7, the edge at 3.5. A byte is one bit of a row's eight points (bit 0 the
    -- left one); it lies at (44 + figure x 12 + row + bit x 84) mod 256
    constant C_FIG : std_logic_vector(0 to 2047) :=
        x"C0C37E00003030382C242623FF202020107C4640407868C0C0C37E183C764240" &
        x"603018080C06FF000000000000FD0DC00E4FDC80C0674744FF7F705050301000" &
        x"243C040E50301416347607830963AA34C0C0022666FB83800476BC9930287820" &
        x"743F78FC9FF130700A2AE6E5F43CD4008086BF2400EFA7D5B014301C1400F300" &
        x"187BD8E2D8F4DB86C287E404FF3FE02070401830083C080E7048301C32BC6780" &
        x"8A7B3E1881821227A727658081663DBD7060386C307E33FDCF307030AC3EE3C1" &
        x"EC3CD480806464245A08E7F14064301C06FBFEFF003C6646663C66C383C27E38" &
        x"FFC040602030301818080C00203018080C7EC2C3C3C67C007E7E06021A7EC0C0";

    function f_rmp(v : std_logic_vector) return t_map is
        variable r : t_map;
    begin
        for i in 0 to 4095 loop
            r(i) := (others => '0');
            if i >= 3840 then
                r(i) := v(8 * (i - 3840) to 8 * (i - 3840) + 7);
            end if;
        end loop;
        return r;
    end function;

    signal r_mp  : t_map  := f_rmp(C_FIG);                 -- the map (f_ma), and the leader's figures

    -- The three colour tables as they are at power-up (Eastman, K1 at 45 %, lamp lit). The processor writes them over and over (see its part)
    -- <tabs
    constant C_HT1 : std_logic_vector(0 to 4095) :=
        x"10FCDDF300000000000000000000000000000000000000000000000000000000" &
        x"0000000000000000000000000000000000000000000000000000000000000000" &
        x"0000000000000000000000000000000000000000000000000000000000000000" &
        x"0000000000000000000000000000000000000000000000000000000000000000" &
        x"0000000000000000000000000000000000000000000000000000000000000000" &
        x"0000000000000000000000000000000000000000000000000000000000000000" &
        x"0000000000000000000001FF01FF01FF01FF02FE02FE02FE02FD02FD03FD03FC" &
        x"03FC03FC04FB04FB04FB04FA04FA05FA05FA05F905F906F906F806F806F807F7" &
        x"07F707F707F607F608F608F508F508F509F509F409F409F409F30AF30AF30AF3" &
        x"0AF40BF40BF40BF40BF50BF50CF50CF50CF60CF60CF60DF60DF70DF70DF70DF7" &
        x"0EF80EF80EF80EF80EF90FF90FF910F811F812F819F51FF226EF2CEC40E355DB" &
        x"69D27DC983C689C38EC094BE9ABBB2C2C9C9E1D0F9D7F3DAEEDDE8DFE3E2DDE5" &
        x"F0F7EFF6EEF6EDF6ECF6EBF5EAF5E9F5E8F5E7F4E6F4E4F4E3F4E2F3E1F3E0F3" &
        x"DFF3DEF3DDF2DCF2DBF2DAF2D9F1D7F1D6F1D5F1D4F0D3F0D2F0D1F0D0EFCFEF" &
        x"CEEFCDEFCBEECAEEC9EEC8EEC7EDC6EDC5EDC4EDC3ECC2ECC1ECC0ECBEECBDEB" &
        x"BCEBBBEBBAEBB9EAB8EAB7EAB6EAB5E9B4E9B3E9B1E9B0E8AFE8AEE8ADE8ACE7";
    constant C_HT0 : std_logic_vector(0 to 4095) :=
        x"0006000900000F000F000F000F000F000F000F000F000F000F000F000F000F00" &
        x"0F000F000F000F000F000F000F000F000F000F000F000F000F000F000F000F00" &
        x"0F000F000F000F000F000F000F000F000F000F000F000F000F000F000F000F00" &
        x"0F000F000F000F000F000F000F000F000F000F000F000F000F000F000F000F00" &
        x"0F000F000F000F000F000F000F000F000F000F000F000F000F000F000F000F00" &
        x"0F000F000F000F000F000F000F000F000F000F000F000F000F000F000F000F00" &
        x"0F000F000F000F000F000F010E010E010E020E020E030E030E030E040E040E04" &
        x"0E050E050E050E060E060E060E070E070E070E080E080E080E090E090D0A0D0A" &
        x"0D0A1D0B1D0B1D0B1D0C1D0C1D0C1D0D1D0D1D0D1D0E1D0E1D0E1D0F1C0F2C0E" &
        x"2B0E3B0E3A0E4A0E590D590D680D680D770D770C860C860C950CA50CA40BB40B" &
        x"B30BC30BC20BD20AD10AE10AA00A700B300B000C000F00130017001B00270033" &
        x"003E004A0049004800470047004600370028001A000B000D000E001000120013" &
        x"0006000600060006000600070007000700070007000800080008000800080008" &
        x"00090009000900090009000A000A000A000A000A000B000B000B000B000B000B" &
        x"000C000C000C000C000C000D000D000D000D000D000E000E000E000E000E000E" &
        x"000F000F000F000F000F00100010001000100010001100110011001100110011";
    constant C_FLM : std_logic_vector(0 to 4095) :=
        x"07FB070607FB070608FB080608FB080609FB090509FB09050AFB0A050AFA0A05" &
        x"0BFA0B050BFA0B050CFA0C050CFA0C050DFA0D050DFA0D040EFA0E040EFA0E04" &
        x"0FFA0F040FFA0F0410FA100412F9120414F9140416F9160419F819041BF81B05" &
        x"1DF81D051FF81F0521F7210524F7240526F7260528F728062AF62A062CF62C06" &
        x"2EF62E0631F5310633F5330635F5350637F5370739F439073CF43C073EF43E07" &
        x"40F4400742F3420744F3440846F3460849F249084BF24B084DF24D084FF24F08" &
        x"51F1510954F1540956F1560958F058095AF05A095CF05C095EF05E0961EF610A" &
        x"63EF630A65EF650A67EF670A69EE690A6CEE6C0A6EEE6E0B70ED700B72ED720B" &
        x"74ED740B76ED760B79EC790B7CEC7C0C7EEC7E0C81EB810C84EB840C86EB860C" &
        x"89EA890D8CEA8C0D8EEA8E0D91E9910D94E9940D96E9960E99E8990E9CE89C0E" &
        x"9EE89E0EA1E7A10EA4E7A40EA6E7A60FA9E6A90FACE6AC0FAEE6AE0FB1E5B10F" &
        x"B3E5B310B6E5B610B9E4B910BBE4BB10BEE4BE10C1E3C111C3E3C311C6E3C611" &
        x"C9E2C911CBE2CB11CEE2CE12D1E1D112D3E1D312D6E1D612D9E0D912DBE0DB13" &
        x"DEE0DE13E1DFE113E3DFE313E6DFE613E9DEE914EBDEEB14EEDEEE14F1DDF114" &
        x"F3DDF314F6DDF615F9DCF915F9DCF915F9DCF915F9DCF915F9DCF915F9DCF915" &
        x"F9DCF915F9DBF915F9DBF915F9DBF915F9DBF915F9DBF916F9DBF916F9DBF916";
    constant C_BLC : std_logic_vector(0 to 4095) :=
        x"03FD030305FC050408FB08050AFA0A060CFA0C070EF90E0811F8110913F7130A" &
        x"15F6150B17F5170C1AF51A0D1CF41C0E1EF31E0F21F2211023F1231125F02512" &
        x"27EF27122AEF2A132CEE2C142EED2E1530EC301633EB331735EA351837EA3719" &
        x"39E9391A3CE83C1B3EE73E1C40E6401D43E5431E45E4451F47E4472049E34921" &
        x"4CE24C214EE14E2250E0502352DF522455DF552557DE572659DD59275BDC5B28" &
        x"5EDB5E2960DA602A62DA622B65D9652C67D8672D69D7692E6BD66B2F6ED56E30" &
        x"70D4703072D4723174D3743276D3763277D3773279D379327AD37A327CD37C32" &
        x"7DD37D327FD37F3180D3803182D3823183D3833184D3843186D3863187D38731" &
        x"89D389318AD38A308CD38C308DD38D308FD38F3090D3903092D3923093D39330" &
        x"95D3952F96D3962F97D3972F99D3992F9AD39A2F9CD39C2F9DD39D2F9FD39F2F" &
        x"A0D3A02EA2D3A22EA3D3A32EA5D3A52EA6D3A62EA8D3A82EA9D3A92EAAD3AA2D" &
        x"ACD3AC2DADD3AD2DAFD3AF2DB0D3B02DB2D3B22DB3D3B32DB5D3B52DB6D3B62C" &
        x"B8D3B82CB9D3B92CBBD3BB2CBCD3BC2CBDD3BD2CBFD3BF2CC0D3C02BC2D3C22B" &
        x"C3D3C32BC5D3C52BC6D3C62BC8D3C82BC9D3C92BCBD3CB2BCCD3CC2ACDD3CD2A" &
        x"CFD3CF2AD0D3D02AD2D3D22AD3D3D32AD5D3D52AD6D3D629D8D3D829D9D3D929" &
        x"DBD3DB29DCD3DC29DED3DE29DFD3DF29E0D3E029E2D3E228E3D3E328E5D3E528";
    -- tabs>

    function f_r16(v : std_logic_vector) return t_r16 is
        variable r : t_r16;
    begin
        for i in 0 to 255 loop
            r(i) := v(16 * i to 16 * i + 15);
        end loop;
        return r;
    end function;

    constant C_TH1 : t_r16 := f_r16(C_HT1);
    constant C_TH0 : t_r16 := f_r16(C_HT0);
    constant C_TFL : t_r16 := f_r16(C_FLM);
    constant C_TBL : t_r16 := f_r16(C_BLC);

    signal r_mv  : t_r12  := (others => (others => '0'));   -- movement, a point for every second cell both ways: a slow copy (8), what is left of it (4)
    signal r_h1  : t_r16  := C_TH1;                          -- heat -> light of what is left (8), share of the blister (4), share of the film (4)
    signal r_h0  : t_r16  := C_TH0;                          --         its Cb (8), Cr (8)
    signal r_fl  : t_r16  := C_TFL;                          -- light of the film (7), Cb or Cr -> light (8), tint (8)
    signal r_bl  : t_r16  := C_TBL;                          -- height of the blister (4), spot (3), Cb or Cr -> light (8), colour (8)
    signal r_n0  : t_r8   := C_TN0;                          -- the cloud's tile, even and odd columns
    signal r_n1  : t_r8   := C_TN1;
    signal r_b0  : t_r8   := C_TB0;                          -- the blisters'
    signal r_b1  : t_r8   := C_TB1;

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536;  shr n;  jmp, jn (a < 0), jp (a >= 0);  <name an input, >name an output
    --
    --| .in  k1 0
    --| .in  k2 1
    --| .in  k3 2
    --| .in  k4 3
    --| .in  k5 4
    --| .in  k6 5
    --| .in  iv 6                ; pixels per pixel of the 1080-line picture x 16384
    --| .in  p12 7
    --| .in  n 8                 ; cells counted beyond the line, 0 .. 512
    --| .in  ft 9                ; sixtieths of a second in a field: 1 or 2
    --| .in  yst 10              ; a line's height x 2048
    --| .in  vst 11              ; a pixel's width x 8192
    --| .in  f0 12               ; three parts of the number just used: bits 15 .. 10, x 1/2
    --| .in  f1 13               ; 9 .. 5, signed, x 32
    --| .in  f2 14               ; 4 .. 0, signed, x 1024
    --| .in  st 15               ; negative between the lines; + 16384 with S7, + 8192 with S10
    --| .out x 8 4
    --| .out thr 8 3
    --| .out low 8 2
    --| .out g 8 1
    --| .out b 8 0
    --| .out ro 7 4
    --| .out cam 7 3
    --| .out nc 7 2
    --| .out fc 7 1
    --| .out ny 7 0
    --| .out bv 6 0
    --| .out go 6 1
    --| .out gn 6 2
    --| .out am 6 3
    --| .out th 6 4
    --| .out dy 5 3 
    --| .out he 5 3 b
    --| .out fp 5 3 c
    --| .out hl 5 3 x
    --| .out ta 5 4 
    --| .out t1 5 4 b
    --| .out t2 5 4 c
    --| .out t3 5 4 x
    --| .out tw 5 2 
    --| .out wc 5 2 b
    --| .out sat 5 2 c
    --| .out fk 5 2 x
    --| .out dv 5 1 
    --| .out s1 5 1 b
    --| .out s2 5 1 c
    --| .out sp 5 1 x
    --| .out du 5 0 
    --| .out hs 5 0 b
    --| .out hf 5 0 c
    --| .out jx 5 0 x
    --|
    --|         jmp  start
    --| .data
    --| .align 4
    --| ; keys of the tables from their last entry to the first: light and shares, colour, row, share of the way an entry
    --| kl:     64512, 40848, @ld rSP, 32767    ; the lamp's spot on a blister
    --|         38912, 46114, @ld rP3, 426      ; its top
    --|         1024, 3334, @ld rP3, 656        ; its foot
    --|         64512, 43842, @ld rF0, 32767    ; film, white; its colours in half steps
    --|         64512, 42106, @ld rF0, 2521
    --|         30720, 22529, @ld rF0, 669      ; half
    --|         4096, 7813, @ld rF0, 698
    --|         2048, 5186, @ld rP3, 1821       ; black
    --| klj:    0, 0, @ld kli[x], 32768         ; on from there
    --| klo:    17408, 14906, @ld rFI, 993      ; lamp out: only the glow
    --|         4096, 3699, @ld rFI, 3641
    --|         0, 0, @ld rFI, 1490
    --|         21504, 18439, @ld rFI, 32767    ; the fire
    --|         64512, 54654, @ld rFI, 6554
    --|         64512, 54665, @ld rCO, 6554
    --|         64512, 56310, @ld rFI, 8192
    --|         0, 0, @ld klm[x], 32768         ; on from there
    --| kli:    50176, 15667, @ld rTA, 32767    ; lamp lit: far from the middle
    --|         64512, 5188, @ld rLA, 521       ; the middle
    --|         64512, 17299, @ld rTA, 32767    ; the edge of the hole
    --|         64512, 22317, @ld rRI, 6554
    --|         64512, 56884, @ld rPK, 8192     ; fire
    --|         58368, 50458, @ld rFI, 6554
    --| klm:    20480, 18218, @ld rFI, 8192
    --|         8192, 7729, @ld rFI, 8192
    --|         6593, 6625, @ld rFI, 8192       ; black, full of blisters
    --| klb:    3117, 13334, @ld rP3, 1171      ; browned
    --| klc:    15, 0, @ld rP3, 683             ; untouched
    --|         15, 0, @ld rP3, 0
    --|         0, 0, @ld rP3, 32767            ; the strip: a dark line, its holes, itself
    --| klh:    64512, 8160, @ld rTA, 32767
    --|         5120, 4815, @ld rP3, 32767
    --| ; colours of the eight prints (light 6, Cb 5, Cr 5 bits), a row for each kind of colour
    --| rF0:    16#FF24#, 16#FF82#, 16#EBAB#, 16#C5F7#, 16#FC1A#, 16#FF82#, 16#FE84#, 16#FC00#
    --| rSP:    16#EAE8#, 16#DF08#, 16#E788#, 16#E0F9#, 16#F854#, 16#D00B#, 16#FE23#, 16#FFE1#
    --| rP3:    16#C709#, 16#9F47#, 16#CF8C#, 16#AD59#, 16#D054#, 16#ABEF#, 16#FE63#, 16#DC00#
    --| rFI:    16#8EEC#, 16#96EB#, 16#874C#, 16#A4F8#, 16#C051#, 16#780D#, 16#E620#, 16#FC00#
    --| rPK:    16#9ECA#, 16#AAC9#, 16#934B#, 16#C8B7#, 16#C4B2#, 16#842C#, 16#F222#, 16#FC00#
    --| rCO:    16#BE87#, 16#D286#, 16#B328#, 16#E478#, 16#C8B2#, 16#988A#, 16#F222#, 16#FC00#
    --| rRI:    16#FE24#, 16#FE82#, 16#F745#, 16#FC78#, 16#F895#, 16#F3C6#, 16#FE62#, 16#FC00#
    --| rLA:    16#F629#, 16#FB23#, 16#F709#, 16#F4F8#, 16#F836#, 16#FAA6#, 16#FE42#, 16#FC00#
    --| rTA:    16#E269#, 16#EAC7#, 16#DF2A#, 16#DD18#, 16#EC33#, 16#DF2B#, 16#FE21#, 16#FC00#
    --| .align 4
    --| va:     0, 0, 0, 0
    --| da:     0, 0, 0, 0
    --| rc:     0, 0, 0, 0
    --| hlt:    3257, 3003, 2876, 2622
    --| h:      0, 0, 0, 0
    --| h5:     8192, 32736, 0, 0
    --| e:      0, 0, 0, 0
    --| e5:     8192, 32736, 0, 0
    --| st:     512, 512, 512, 512
    --| r:      23000, 8192, 14000, 18000
    --| y:      5836, 16384, 9586, 7456
    --| tg:     4096, 4096
    --| us:     4096, 4096
    --| xm:     30720, 23040
    --| xo:     7, -113
    --| ck:     6860, 2184
    --| hs:     0, 0
    --| hc:     32500, 32500
    --| hjv:    0, 0
    --| kx:     @ld kli[x], 64512, @ld klo[x], 0
    --| p1t:    32767, 32767, 32767, 32767
    --| p2t:    32767, 32767, 32767, 32767
    --| p0:     @ld kl[x]
    --| kp:     32768
    --| m:      0
    --| sm1:    10080
    --| sm0:    4180
    --| sm0l:   3156
    --| cmax:   25952
    --| cth:    2361
    --| crw:    -9502
    --| ytop:   -17264
    --| sph:    130
    --| rn:     12345
    --| fga:    352
    --| ys:     32
    --| zero:   0
    --| one:    1
    --| two:    2
    --| three:  3
    --| four:   4
    --| five:   5
    --| fx:     2
    --| c60:    60
    --| c64:    64
    --| c96:    96
    --| c128:   128
    --| c230:   230
    --| c256:   256
    --| c352:   352
    --| c511:   511
    --| c512:   512
    --| c928:   928
    --| c1024:  1024
    --| c1357:  1357
    --| c1456:  1456
    --| c2048:  2048
    --| c2160:  2160
    --| c2381:  2381
    --| c2912:  2912
    --| c3072:  3072
    --| c3443:  3443
    --| c4000:  16384
    --| c4096:  4096
    --| c4320:  4320
    --| c5264:  5264
    --| c5914:  5914
    --| c6144:  6144
    --| c7354:  7354
    --| c7760:  7760
    --| c8192:  8192
    --| c10240: 10240
    --| c11136: 11136
    --| c12288: 12288
    --| c17700: 17700
    --| c20165: 20165
    --| c21627: 21627
    --| c21945: 21945
    --| c23296: 23296
    --| c53176: 53176
    --| br:     0
    --| c7fff:  32767
    --| cv:     0
    --| cy:     0
    --| dkv:    0
    --| ds:     0
    --| dyv:    0
    --| e0:     0
    --| fc:     0
    --| flv:    0
    --| fpv:    0
    --| hev:    0
    --| hlv:    0
    --| hy:     0
    --| ph:     0
    --| rl:     0
    --| rs:     0
    --| rw:     0
    --| s:      0
    --| sc:     0
    --| sk:     0
    --| spx:    0
    --| spy:    0
    --| t:      0
    --| tav:    0
    --| tlv:    0
    --| u:      0
    --| v:      0
    --| vs:     0
    --| w:      0
    --| wm:     0
    --| xv:     0
    --| yy:     0
    --| z:      0
    --| .code
    --| ; ---- the tables behind the picture, drawn all the time, one entry in two lines: va = light, Cb, Cr, share of the blister, and vs = share of the film go straight
    --| ; from key to key. A key (kl): share of the way it is nearer after every entry; its row of colours; light and shares; colour. fst = what the next line does
    --| fst:    jmp  fa
    --| ja:     jmp  fa
    --| jb:     jmp  fb
    --| jc:     jmp  fe
    --| jd:     jmp  fd
    --| je:     jmp  fe2
    --| ; one step on; light and Cb go out
    --| fa:     ld   m
    --|         sub  one
    --|         jp   fa1
    --|         ld   c511
    --| fa1:    st   m
    --|         add  m
    --|         st   tav
    --|         ld   three
    --| fa2:    st   xv
    --|         st   >x
    --|         ld   da[x]
    --|         add  va[x]
    --|         st   va[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   fa2
    --|         ld   ds
    --|         add  vs
    --|         st   vs
    --|         ld   va+1
    --|         add  c96
    --|         st   tlv
    --|         ld   kp
    --|         add  rc+3
    --|         st   kp
    --|         ld   jb
    --|         jmp  fs
    --| ; Cr goes out. Is the key reached?
    --| fb:     ld   va+2
    --|         add  c96
    --|         st   tlv
    --|         ld   tav
    --|         add  one
    --|         st   tav
    --|         ld   kp
    --|         jn   fb1
    --|         ld   m
    --|         sub  four
    --|         jn   fb1
    --|         ld   ja
    --|         jmp  fs
    --| fb1:    ld   one
    --|         st   kp
    --|         ld   m
    --|         sub  one
    --|         jp   fb2
    --|         ld   p0                  ; from the top again
    --|         st   p1
    --| fb2:    ld   jc
    --| fs:     st   fst
    --|         jmp  lp
    --| ; the next key
    --| fe:     ld   three
    --| fe1:    st   xv
    --|         st   >x
    --| p1:     ld   kl[x]
    --|         st   rc[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   fe1
    --|         ld   rc+3
    --|         jp   fe3
    --|         ld   rc+2                ; not a key but the place of the next one
    --|         st   p1
    --|         jmp  lp
    --| fe3:    ld   je
    --|         jmp  fs
    --| ; how far its shares are away, and where its colours stand
    --| fe2:    ld   p1
    --|         add  four
    --|         st   p1
    --|         ld   rc+2
    --|         add  z
    --|         st   pc
    --|         ld   rc+1
    --|         st   rc+2
    --|         ld   rc
    --|         ld   <f1
    --|         add  c512                ; (a little more, as below and at lp: rounding must not take anything under 0)
    --|         sub  va+3
    --|         st   t
    --|         ld   rc+3
    --|         add  rc+3
    --|         mul  t
    --|         st   da+3
    --|         ld   rc
    --|         ld   <f2
    --|         add  c128
    --|         sub  vs
    --|         st   t
    --|         ld   rc+3
    --|         add  rc+3
    --|         mul  t
    --|         st   ds
    --|         ld   jd
    --|         jmp  fs
    --| ; the steps of light and colour toward it, one a line
    --| fd:     ld   fx
    --|         st   >x
    --| pc:     ld   rF0
    --|         ld   <f0[x]
    --|         st   t
    --|         ld   rc[x]
    --|         mul  t
    --|         sub  va[x]
    --|         st   t
    --|         ld   rc+3
    --|         add  rc+3
    --|         mul  t
    --|         st   da[x]
    --|         ld   fx
    --|         sub  one
    --|         st   fx
    --|         jp   lp
    --|         ld   two
    --|         st   fx
    --|         ld   ja
    --|         jmp  fs
    --| ; ---- a round a line. What was worked out for this line goes out in front of it, then the next one is worked out while this one runs
    --| lp:     ld   <st
    --|         jp   lp
    --|         ld   hev
    --|         st   >he
    --|         ld   dyv
    --|         st   >dy
    --|         ld   hlv
    --|         st   >hl
    --|         ld   fpv
    --|         st   >fp
    --|         ld   tav
    --|         st   >ta
    --|         ld   va
    --|         add  c128
    --|         st   >t1
    --|         ld   va+3
    --|         st   >t2
    --|         ld   vs
    --|         st   >t3
    --|         ld   tlv
    --|         st   >tw
    --| wa:     ld   <st
    --|         jn   wa
    --| ; the hand: E at the line's start; the distance from the middle, squared, and whether the cross lies here
    --| line:   ld   yy
    --|         sub  ytop
    --|         mul  hs
    --|         add  e0
    --|         st   hev
    --|         ld   yy
    --|         jp   l1
    --|         ld   zero
    --|         sub  yy
    --| l1:     st   t
    --|         mul  t
    --|         st   dyv
    --|         ld   t
    --|         sub  c64
    --|         jp   l2
    --|         ld   dyv
    --|         add  c8192
    --|         st   dyv
    --| ; the row of the figure, 36.6 pixels, x 1024
    --| l2:     ld   rw
    --|         add  rs
    --|         st   rw
    --|         jp   r1
    --|         add  c1024
    --|         jn   r3
    --|         ld   c2048               ; its first row: nothing above
    --|         jmp  r2
    --| r1:     sub  c12288
    --|         jp   r3
    --|         add  c1024
    --|         jn   r4
    --|         ld   c1024               ; its last: nothing below
    --|         jmp  r2
    --| r4:     ld   zero
    --| r2:     st   t
    --|         ld   rw
    --|         shr  7
    --|         add  t
    --|         add  fga
    --|         jmp  r5
    --| r3:     ld   c3072
    --| r5:     st   fpv
    --| ; the strip's holes, one every 135 pixels, 58 high; the last eight pixels get narrower
    --|         ld   hy
    --|         add  ys
    --|         sub  c4320
    --|         jp   h1
    --|         add  c4320
    --| h1:     st   hy
    --|         sub  c2160
    --|         jn   h2
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --| h2:     add  c928
    --|         jn   h4
    --|         shr  6
    --|         st   t
    --|         sub  four
    --|         jn   h3
    --|         ld   three
    --|         st   t
    --| h3:     ld   t
    --|         st   >x
    --|         ld   hlt[x]
    --|         jmp  h6
    --| h4:     ld   zero
    --| h6:     st   hlv
    --| ; every 348 pixels down the scratches may stop or go on. Three such pieces are 36 pixels short of a picture and nothing starts anew with the field, so
    --| ; they run up; and three steps of the number are a little more than a whole turn, so they change slowly
    --|         ld   br
    --|         sub  ys
    --|         st   br
    --|         jp   s9
    --|         add  c11136
    --|         st   br
    --|         ld   rl
    --|         add  c21945
    --|         st   rl
    --|         shr  14
    --|         st   >x
    --|         ld   p1t[x]
    --|         st   >s1
    --|         ld   p2t[c]
    --|         st   >s2
    --|         ld   p2t+2[b]
    --|         st   dkv
    --| ; a speck, or the dark line
    --| s9:     ld   yy
    --|         sub  spy
    --|         jn   s10
    --|         sub  sph
    --|         jp   s10
    --|         ld   spx
    --|         jmp  s11
    --| s10:    ld   dkv
    --| s11:    st   >sp
    --|         ld   yy
    --|         add  ys
    --|         st   yy
    --|         jmp  fst
    --| ;
    --| ; ---- once a field from here on: time in sixtieths of a second
    --| start:  ld   fc
    --|         add  <ft
    --|         st   fc
    --|         st   >fc
    --| ; knobs, 32 a count: a held one follows once it is 4 or more counts away. h = K1 K2 K3 K4 K5 K6 - P12; e glides toward it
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
    --| hold2:  ld   h[x]
    --|         sub  e[x]
    --|         shr  3
    --|         add  e[x]
    --|         st   e[x]
    --|         ld   <k5[x]
    --|         sub  h5[x]
    --|         st   t
    --|         jp   hold3
    --|         ld   zero
    --|         sub  t
    --| hold3:  sub  c128
    --|         jn   hold4
    --|         ld   <k5[x]
    --|         st   h5[x]
    --| hold4:  ld   h5[x]
    --|         sub  e5[x]
    --|         shr  3
    --|         add  e5[x]
    --|         st   e5[x]
    --|         ld   xv
    --|         sub  one
    --|         jp   hold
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
    --| ; smoothing: r+1 = one over the step, 4096 = 1; it runs evenly with K5 (sm1 = 8192 x the range)
    --|         ld   e5
    --|         mul  sm1
    --|         add  sm0
    --|         st   r+1
    --|         sub  sm0l                ; (sm0 - 1024: half a row more, from the middle of a row to its edge)
    --|         st   >ro                 ; the steps down leave the map 2 (1/step - 1) rows low: it is read that much further down
    --| ; y = 2^27 / r, four times: one step of Newton's a field, y (2 - r y)
    --|         ld   three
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
    --|         ld   y
    --|         st   >g
    --|         ld   e5+1                ; camera strength in 64 steps, and what is left
    --|         add  c256
    --|         st   >cam
    --|         ld   c7fff
    --|         sub  e5+1
    --|         st   u
    --|         add  c256
    --|         st   >nc
    --| ;
    --| ; how much the picture counts: K3 from its middle; w = .66 of that (8192 = 1), and w x camera strength (4096 = 1)
    --|         ld   e+2
    --|         sub  c4000
    --|         st   t
    --|         jp   ka
    --|         ld   zero
    --|         sub  t
    --| ka:     mul  c21627
    --|         st   w
    --|         mul  e5+1
    --|         st   wm
    --|         ld   w
    --|         mul  u
    --|         st   u                   ; w x (1 - camera): the leader is an even .62
    --|         ld   t
    --|         jn   kd
    --|         ld   u
    --|         mul  c20165
    --|         st   v
    --|         ld   wm
    --|         jmp  ke
    --| kd:     ld   u                   ; the dark parts first: light and dark change places
    --|         mul  c12288
    --|         st   v
    --|         ld   wm
    --|         add  c4000
    --| ke:     st   >wc                 ; (its lowest six bits and the cloud's lowest four go into the level)
    --|         ld   w                   ; what is left for the cloud, x 16
    --|         mul  c23296
    --|         st   u
    --|         ld   c2912
    --|         sub  u
    --|         st   >gn
    --| ; how hard the blisters push, and the heat that has to be reached (x 2048)
    --|         ld   e
    --|         mul  c7354
    --|         add  c1357
    --|         st   >am
    --|         mul  c1456
    --|         st   t
    --|         ld   w
    --|         mul  c6144
    --|         add  v
    --|         st   v
    --|         ld   e5+3
    --|         mul  c3443
    --|         add  v
    --|         st   v
    --|         ld   c2048               ; the last 6 % of the way down to 0 count more: at 0 % nothing burns, whatever K3 says
    --|         sub  e5+3
    --|         jp   lz
    --|         ld   zero
    --| lz:     shr  1
    --|         add  cth
    --|         sub  v
    --|         add  t
    --|         st   >th
    --| ; blisters: 8 points of their tile are 26 .. 92 pixels. s = points a pixel, 0.16; steps for four pixels and for a line
    --|         ld   e
    --|         mul  c17700
    --|         st   t
    --|         ld   c23296
    --|         sub  t
    --|         mul  e
    --|         st   t
    --|         add  t
    --|         st   t
    --|         ld   c20165
    --|         sub  t
    --|         st   s
    --|         mul  <vst
    --|         st   >du
    --|         ld   s
    --|         mul  <yst
    --|         st   >dv
    --| ; creep: K2 from its middle less a little, x (.25 + .75 of it); u = 1/512 pixels a field. The cloud's place and the blisters'
    --|         ld   h+1
    --|         sub  c4000
    --|         st   t
    --|         jp   ca
    --|         ld   zero
    --|         sub  t
    --| ca:     sub  c1024
    --|         jp   cb
    --|         ld   zero
    --| cb:     st   u
    --|         mul  c20165
    --|         add  c1456
    --|         mul  u
    --|         st   u
    --|         ld   <ft
    --|         sub  two
    --|         jn   cc
    --|         ld   u
    --|         add  u
    --|         st   u
    --| cc:     ld   t
    --|         jp   cd
    --|         ld   zero
    --|         sub  u
    --|         st   u
    --| cd:     ld   u
    --|         shr  4
    --|         add  cy
    --|         st   cy
    --|         st   >ny
    --|         ld   s
    --|         mul  u
    --|         add  cv
    --|         st   cv
    --|         st   >bv
    --| ;
    --| ; ---- the leader: the hand turns (a sixtieth of a turn each), a slower circle for the scratches; the second, the figure
    --|         ld   <ft
    --|         add  <ft
    --|         sub  one
    --| tk:     st   xv
    --|         st   >x
    --|         ld   ck[b]
    --|         mul  hc[b]
    --|         add  hs[b]
    --|         st   hs[b]
    --|         ld   ck[b]
    --|         mul  hs[b]
    --|         st   t
    --|         ld   hc[b]
    --|         sub  t
    --|         st   hc[b]
    --|         ld   xv
    --|         sub  one
    --|         jp   tk
    --|         ld   sc
    --|         add  <ft
    --|         st   sc
    --|         sub  c60
    --|         jn   tk1
    --|         st   sc
    --|         st   hs
    --|         ld   cmax
    --|         st   hc
    --|         ld   fga
    --|         add  c96
    --|         st   fga
    --|         sub  c1024
    --|         jn   tk1
    --|         ld   c352
    --|         st   fga
    --| ; a pixel's step of the hand, which half of the turn, where it stands at the middle line. x = 0: 960 pixels to the middle, 1: the 720 of SD
    --| tk1:    ld   <vst
    --|         mul  hc
    --|         st   >hs
    --|         ld   hs
    --|         st   >hf
    --|         ld   <vst
    --|         shr  14
    --|         st   >x
    --|         ld   xm[b]
    --|         mul  hc
    --|         st   t
    --|         ld   zero
    --|         sub  ytop
    --|         mul  hs
    --|         add  t
    --|         st   t
    --|         ld   zero
    --|         sub  t
    --|         st   e0
    --| ; ---- wear, 24 times a second: a number out of a hat, a speck somewhere else, and the strip jumps
    --|         ld   sk
    --|         sub  <ft
    --|         sub  <ft
    --|         st   sk
    --|         jp   sk1
    --|         add  five
    --|         st   sk
    --|         ld   rn
    --|         mul  c5914
    --|         add  rn
    --|         add  c10240
    --|         st   rn
    --|         st   >jx
    --|         shr  10
    --|         st   hjv+1
    --|         ld   rn
    --|         mul  c7760
    --|         mul  <iv
    --|         add  xo[b]
    --|         add  c10240
    --|         st   spx
    --|         ld   rn
    --|         ld   <f2
    --|         st   spy
    --| ; lamp and film flicker: that number, eased
    --| sk1:    ld   rn
    --|         sub  flv
    --|         shr  3
    --|         add  flv
    --|         st   flv
    --|         st   >fk
    --| ; the scratches wander; the second has a dark one beside it
    --|         ld   c230
    --|         mul  hs+1
    --|         add  c2381
    --|         mul  <iv
    --|         add  xo[b]
    --|         st   p1t
    --|         st   p1t+1
    --|         st   p1t+2
    --|         ld   c128
    --|         mul  hc+1
    --|         add  c5914
    --|         mul  <iv
    --|         add  xo[b]
    --|         st   p2t
    --|         ld   <iv
    --|         shr  11
    --|         add  p2t
    --|         add  c4096
    --|         st   p2t+3
    --| ; ---- the tables: which print; how far the browning and the blisters reach (two times one over their length); lamp lit or out
    --|         ld   h+3
    --|         shr  12
    --|         st   z
    --|         st   >sat
    --|         ld   e
    --|         mul  c2381
    --|         add  e
    --|         sub  c5264
    --|         jp   zn1
    --|         ld   zero
    --| zn1:    add  c4096
    --|         st   r+2
    --|         ld   c53176
    --|         mul  e
    --|         add  c6144
    --|         st   r+3
    --|         ld   y+2
    --|         mul  c7760
    --|         st   klb+3
    --|         ld   y+3
    --|         mul  c6144
    --|         st   klc+3
    --|         ld   <st
    --|         shr  13
    --|         st   >x                  ; bit 1: lamp out, bit 0: worn
    --|         ld   kx[c]
    --|         st   klj+2
    --|         ld   kx+1[c]
    --|         st   klh
    --| ; ---- the first line
    --|         ld   <yst
    --|         shr  6
    --|         st   ys
    --|         shr  3
    --|         st   t
    --|         ld   ys
    --|         sub  t
    --|         st   rs
    --|         ld   crw
    --|         st   rw
    --|         ld   c1357
    --|         add  hjv[b]
    --|         sub  ys
    --|         st   hy
    --|         ld   ytop
    --|         st   yy
    --|         st   >go
    --|         jmp  line
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"C25F",  -- 000        jmp  start
        x"0000",  -- 001
        x"0000",  -- 002
        x"0000",  -- 003
        x"FC00",  -- 004 kl     64512, 40848, @ld rSP, 32767
        x"9F90",  -- 005        64512, 40848, @ld rSP, 32767
        x"008C",  -- 006        @ld rSP
        x"7FFF",  -- 007        64512, 40848, @ld rSP, 32767
        x"9800",  -- 008        38912, 46114, @ld rP3, 426
        x"B422",  -- 009        38912, 46114, @ld rP3, 426
        x"0094",  -- 010        @ld rP3
        x"01AA",  -- 011        38912, 46114, @ld rP3, 426
        x"0400",  -- 012        1024, 3334, @ld rP3, 656
        x"0D06",  -- 013        1024, 3334, @ld rP3, 656
        x"0094",  -- 014        @ld rP3
        x"0290",  -- 015        1024, 3334, @ld rP3, 656
        x"FC00",  -- 016        64512, 43842, @ld rF0, 32767
        x"AB42",  -- 017        64512, 43842, @ld rF0, 32767
        x"0084",  -- 018        @ld rF0
        x"7FFF",  -- 019        64512, 43842, @ld rF0, 32767
        x"FC00",  -- 020        64512, 42106, @ld rF0, 2521
        x"A47A",  -- 021        64512, 42106, @ld rF0, 2521
        x"0084",  -- 022        @ld rF0
        x"09D9",  -- 023        64512, 42106, @ld rF0, 2521
        x"7800",  -- 024        30720, 22529, @ld rF0, 669
        x"5801",  -- 025        30720, 22529, @ld rF0, 669
        x"0084",  -- 026        @ld rF0
        x"029D",  -- 027        30720, 22529, @ld rF0, 669
        x"1000",  -- 028        4096, 7813, @ld rF0, 698
        x"1E85",  -- 029        4096, 7813, @ld rF0, 698
        x"0084",  -- 030        @ld rF0
        x"02BA",  -- 031        4096, 7813, @ld rF0, 698
        x"0800",  -- 032        2048, 5186, @ld rP3, 1821
        x"1442",  -- 033        2048, 5186, @ld rP3, 1821
        x"0094",  -- 034        @ld rP3
        x"071D",  -- 035        2048, 5186, @ld rP3, 1821
        x"0000",  -- 036 klj    0, 0, @ld kli[x], 32768
        x"0000",  -- 037        0, 0, @ld kli[x], 32768
        x"0C48",  -- 038        @ld kli[x]
        x"8000",  -- 039        0, 0, @ld kli[x], 32768
        x"4400",  -- 040 klo    17408, 14906, @ld rFI, 993
        x"3A3A",  -- 041        17408, 14906, @ld rFI, 993
        x"009C",  -- 042        @ld rFI
        x"03E1",  -- 043        17408, 14906, @ld rFI, 993
        x"1000",  -- 044        4096, 3699, @ld rFI, 3641
        x"0E73",  -- 045        4096, 3699, @ld rFI, 3641
        x"009C",  -- 046        @ld rFI
        x"0E39",  -- 047        4096, 3699, @ld rFI, 3641
        x"0000",  -- 048        0, 0, @ld rFI, 1490
        x"0000",  -- 049        0, 0, @ld rFI, 1490
        x"009C",  -- 050        @ld rFI
        x"05D2",  -- 051        0, 0, @ld rFI, 1490
        x"5400",  -- 052        21504, 18439, @ld rFI, 32767
        x"4807",  -- 053        21504, 18439, @ld rFI, 32767
        x"009C",  -- 054        @ld rFI
        x"7FFF",  -- 055        21504, 18439, @ld rFI, 32767
        x"FC00",  -- 056        64512, 54654, @ld rFI, 6554
        x"D57E",  -- 057        64512, 54654, @ld rFI, 6554
        x"009C",  -- 058        @ld rFI
        x"199A",  -- 059        64512, 54654, @ld rFI, 6554
        x"FC00",  -- 060        64512, 54665, @ld rCO, 6554
        x"D589",  -- 061        64512, 54665, @ld rCO, 6554
        x"00AC",  -- 062        @ld rCO
        x"199A",  -- 063        64512, 54665, @ld rCO, 6554
        x"FC00",  -- 064        64512, 56310, @ld rFI, 8192
        x"DBF6",  -- 065        64512, 56310, @ld rFI, 8192
        x"009C",  -- 066        @ld rFI
        x"2000",  -- 067        64512, 56310, @ld rFI, 8192
        x"0000",  -- 068        0, 0, @ld klm[x], 32768
        x"0000",  -- 069        0, 0, @ld klm[x], 32768
        x"0C60",  -- 070        @ld klm[x]
        x"8000",  -- 071        0, 0, @ld klm[x], 32768
        x"C400",  -- 072 kli    50176, 15667, @ld rTA, 32767
        x"3D33",  -- 073        50176, 15667, @ld rTA, 32767
        x"00C4",  -- 074        @ld rTA
        x"7FFF",  -- 075        50176, 15667, @ld rTA, 32767
        x"FC00",  -- 076        64512, 5188, @ld rLA, 521
        x"1444",  -- 077        64512, 5188, @ld rLA, 521
        x"00BC",  -- 078        @ld rLA
        x"0209",  -- 079        64512, 5188, @ld rLA, 521
        x"FC00",  -- 080        64512, 17299, @ld rTA, 32767
        x"4393",  -- 081        64512, 17299, @ld rTA, 32767
        x"00C4",  -- 082        @ld rTA
        x"7FFF",  -- 083        64512, 17299, @ld rTA, 32767
        x"FC00",  -- 084        64512, 22317, @ld rRI, 6554
        x"572D",  -- 085        64512, 22317, @ld rRI, 6554
        x"00B4",  -- 086        @ld rRI
        x"199A",  -- 087        64512, 22317, @ld rRI, 6554
        x"FC00",  -- 088        64512, 56884, @ld rPK, 8192
        x"DE34",  -- 089        64512, 56884, @ld rPK, 8192
        x"00A4",  -- 090        @ld rPK
        x"2000",  -- 091        64512, 56884, @ld rPK, 8192
        x"E400",  -- 092        58368, 50458, @ld rFI, 6554
        x"C51A",  -- 093        58368, 50458, @ld rFI, 6554
        x"009C",  -- 094        @ld rFI
        x"199A",  -- 095        58368, 50458, @ld rFI, 6554
        x"5000",  -- 096 klm    20480, 18218, @ld rFI, 8192
        x"472A",  -- 097        20480, 18218, @ld rFI, 8192
        x"009C",  -- 098        @ld rFI
        x"2000",  -- 099        20480, 18218, @ld rFI, 8192
        x"2000",  -- 100        8192, 7729, @ld rFI, 8192
        x"1E31",  -- 101        8192, 7729, @ld rFI, 8192
        x"009C",  -- 102        @ld rFI
        x"2000",  -- 103        8192, 7729, @ld rFI, 8192
        x"19C1",  -- 104        6593, 6625, @ld rFI, 8192
        x"19E1",  -- 105        6593, 6625, @ld rFI, 8192
        x"009C",  -- 106        @ld rFI
        x"2000",  -- 107        6593, 6625, @ld rFI, 8192
        x"0C2D",  -- 108 klb    3117, 13334, @ld rP3, 1171
        x"3416",  -- 109        3117, 13334, @ld rP3, 1171
        x"0094",  -- 110        @ld rP3
        x"0493",  -- 111        3117, 13334, @ld rP3, 1171
        x"000F",  -- 112 klc    15, 0, @ld rP3, 683
        x"0000",  -- 113        15, 0, @ld rP3, 683
        x"0094",  -- 114        @ld rP3
        x"02AB",  -- 115        15, 0, @ld rP3, 683
        x"000F",  -- 116        15, 0, @ld rP3, 0
        x"0000",  -- 117        15, 0, @ld rP3, 0
        x"0094",  -- 118        @ld rP3
        x"0000",  -- 119        15, 0, @ld rP3, 0
        x"0000",  -- 120        0, 0, @ld rP3, 32767
        x"0000",  -- 121        0, 0, @ld rP3, 32767
        x"0094",  -- 122        @ld rP3
        x"7FFF",  -- 123        0, 0, @ld rP3, 32767
        x"FC00",  -- 124 klh    64512, 8160, @ld rTA, 32767
        x"1FE0",  -- 125        64512, 8160, @ld rTA, 32767
        x"00C4",  -- 126        @ld rTA
        x"7FFF",  -- 127        64512, 8160, @ld rTA, 32767
        x"1400",  -- 128        5120, 4815, @ld rP3, 32767
        x"12CF",  -- 129        5120, 4815, @ld rP3, 32767
        x"0094",  -- 130        @ld rP3
        x"7FFF",  -- 131        5120, 4815, @ld rP3, 32767
        x"FF24",  -- 132 rF0    16#FF24#, 16#FF82#, 16#EBAB#, 16#C5F7#, 16#FC1A#, 16#FF82#, 16#FE84#, 16#FC00#
        x"FF82",  -- 133        16#FF24#, 16#FF82#, 16#EBAB#, 16#C5F7#, 16#FC1A#, 16#FF82#, 16#FE84#, 16#FC00#
        x"EBAB",  -- 134        16#FF24#, 16#FF82#, 16#EBAB#, 16#C5F7#, 16#FC1A#, 16#FF82#, 16#FE84#, 16#FC00#
        x"C5F7",  -- 135        16#FF24#, 16#FF82#, 16#EBAB#, 16#C5F7#, 16#FC1A#, 16#FF82#, 16#FE84#, 16#FC00#
        x"FC1A",  -- 136        16#FF24#, 16#FF82#, 16#EBAB#, 16#C5F7#, 16#FC1A#, 16#FF82#, 16#FE84#, 16#FC00#
        x"FF82",  -- 137        16#FF24#, 16#FF82#, 16#EBAB#, 16#C5F7#, 16#FC1A#, 16#FF82#, 16#FE84#, 16#FC00#
        x"FE84",  -- 138        16#FF24#, 16#FF82#, 16#EBAB#, 16#C5F7#, 16#FC1A#, 16#FF82#, 16#FE84#, 16#FC00#
        x"FC00",  -- 139        16#FF24#, 16#FF82#, 16#EBAB#, 16#C5F7#, 16#FC1A#, 16#FF82#, 16#FE84#, 16#FC00#
        x"EAE8",  -- 140 rSP    16#EAE8#, 16#DF08#, 16#E788#, 16#E0F9#, 16#F854#, 16#D00B#, 16#FE23#, 16#FFE1#
        x"DF08",  -- 141        16#EAE8#, 16#DF08#, 16#E788#, 16#E0F9#, 16#F854#, 16#D00B#, 16#FE23#, 16#FFE1#
        x"E788",  -- 142        16#EAE8#, 16#DF08#, 16#E788#, 16#E0F9#, 16#F854#, 16#D00B#, 16#FE23#, 16#FFE1#
        x"E0F9",  -- 143        16#EAE8#, 16#DF08#, 16#E788#, 16#E0F9#, 16#F854#, 16#D00B#, 16#FE23#, 16#FFE1#
        x"F854",  -- 144        16#EAE8#, 16#DF08#, 16#E788#, 16#E0F9#, 16#F854#, 16#D00B#, 16#FE23#, 16#FFE1#
        x"D00B",  -- 145        16#EAE8#, 16#DF08#, 16#E788#, 16#E0F9#, 16#F854#, 16#D00B#, 16#FE23#, 16#FFE1#
        x"FE23",  -- 146        16#EAE8#, 16#DF08#, 16#E788#, 16#E0F9#, 16#F854#, 16#D00B#, 16#FE23#, 16#FFE1#
        x"FFE1",  -- 147        16#EAE8#, 16#DF08#, 16#E788#, 16#E0F9#, 16#F854#, 16#D00B#, 16#FE23#, 16#FFE1#
        x"C709",  -- 148 rP3    16#C709#, 16#9F47#, 16#CF8C#, 16#AD59#, 16#D054#, 16#ABEF#, 16#FE63#, 16#DC00#
        x"9F47",  -- 149        16#C709#, 16#9F47#, 16#CF8C#, 16#AD59#, 16#D054#, 16#ABEF#, 16#FE63#, 16#DC00#
        x"CF8C",  -- 150        16#C709#, 16#9F47#, 16#CF8C#, 16#AD59#, 16#D054#, 16#ABEF#, 16#FE63#, 16#DC00#
        x"AD59",  -- 151        16#C709#, 16#9F47#, 16#CF8C#, 16#AD59#, 16#D054#, 16#ABEF#, 16#FE63#, 16#DC00#
        x"D054",  -- 152        16#C709#, 16#9F47#, 16#CF8C#, 16#AD59#, 16#D054#, 16#ABEF#, 16#FE63#, 16#DC00#
        x"ABEF",  -- 153        16#C709#, 16#9F47#, 16#CF8C#, 16#AD59#, 16#D054#, 16#ABEF#, 16#FE63#, 16#DC00#
        x"FE63",  -- 154        16#C709#, 16#9F47#, 16#CF8C#, 16#AD59#, 16#D054#, 16#ABEF#, 16#FE63#, 16#DC00#
        x"DC00",  -- 155        16#C709#, 16#9F47#, 16#CF8C#, 16#AD59#, 16#D054#, 16#ABEF#, 16#FE63#, 16#DC00#
        x"8EEC",  -- 156 rFI    16#8EEC#, 16#96EB#, 16#874C#, 16#A4F8#, 16#C051#, 16#780D#, 16#E620#, 16#FC00#
        x"96EB",  -- 157        16#8EEC#, 16#96EB#, 16#874C#, 16#A4F8#, 16#C051#, 16#780D#, 16#E620#, 16#FC00#
        x"874C",  -- 158        16#8EEC#, 16#96EB#, 16#874C#, 16#A4F8#, 16#C051#, 16#780D#, 16#E620#, 16#FC00#
        x"A4F8",  -- 159        16#8EEC#, 16#96EB#, 16#874C#, 16#A4F8#, 16#C051#, 16#780D#, 16#E620#, 16#FC00#
        x"C051",  -- 160        16#8EEC#, 16#96EB#, 16#874C#, 16#A4F8#, 16#C051#, 16#780D#, 16#E620#, 16#FC00#
        x"780D",  -- 161        16#8EEC#, 16#96EB#, 16#874C#, 16#A4F8#, 16#C051#, 16#780D#, 16#E620#, 16#FC00#
        x"E620",  -- 162        16#8EEC#, 16#96EB#, 16#874C#, 16#A4F8#, 16#C051#, 16#780D#, 16#E620#, 16#FC00#
        x"FC00",  -- 163        16#8EEC#, 16#96EB#, 16#874C#, 16#A4F8#, 16#C051#, 16#780D#, 16#E620#, 16#FC00#
        x"9ECA",  -- 164 rPK    16#9ECA#, 16#AAC9#, 16#934B#, 16#C8B7#, 16#C4B2#, 16#842C#, 16#F222#, 16#FC00#
        x"AAC9",  -- 165        16#9ECA#, 16#AAC9#, 16#934B#, 16#C8B7#, 16#C4B2#, 16#842C#, 16#F222#, 16#FC00#
        x"934B",  -- 166        16#9ECA#, 16#AAC9#, 16#934B#, 16#C8B7#, 16#C4B2#, 16#842C#, 16#F222#, 16#FC00#
        x"C8B7",  -- 167        16#9ECA#, 16#AAC9#, 16#934B#, 16#C8B7#, 16#C4B2#, 16#842C#, 16#F222#, 16#FC00#
        x"C4B2",  -- 168        16#9ECA#, 16#AAC9#, 16#934B#, 16#C8B7#, 16#C4B2#, 16#842C#, 16#F222#, 16#FC00#
        x"842C",  -- 169        16#9ECA#, 16#AAC9#, 16#934B#, 16#C8B7#, 16#C4B2#, 16#842C#, 16#F222#, 16#FC00#
        x"F222",  -- 170        16#9ECA#, 16#AAC9#, 16#934B#, 16#C8B7#, 16#C4B2#, 16#842C#, 16#F222#, 16#FC00#
        x"FC00",  -- 171        16#9ECA#, 16#AAC9#, 16#934B#, 16#C8B7#, 16#C4B2#, 16#842C#, 16#F222#, 16#FC00#
        x"BE87",  -- 172 rCO    16#BE87#, 16#D286#, 16#B328#, 16#E478#, 16#C8B2#, 16#988A#, 16#F222#, 16#FC00#
        x"D286",  -- 173        16#BE87#, 16#D286#, 16#B328#, 16#E478#, 16#C8B2#, 16#988A#, 16#F222#, 16#FC00#
        x"B328",  -- 174        16#BE87#, 16#D286#, 16#B328#, 16#E478#, 16#C8B2#, 16#988A#, 16#F222#, 16#FC00#
        x"E478",  -- 175        16#BE87#, 16#D286#, 16#B328#, 16#E478#, 16#C8B2#, 16#988A#, 16#F222#, 16#FC00#
        x"C8B2",  -- 176        16#BE87#, 16#D286#, 16#B328#, 16#E478#, 16#C8B2#, 16#988A#, 16#F222#, 16#FC00#
        x"988A",  -- 177        16#BE87#, 16#D286#, 16#B328#, 16#E478#, 16#C8B2#, 16#988A#, 16#F222#, 16#FC00#
        x"F222",  -- 178        16#BE87#, 16#D286#, 16#B328#, 16#E478#, 16#C8B2#, 16#988A#, 16#F222#, 16#FC00#
        x"FC00",  -- 179        16#BE87#, 16#D286#, 16#B328#, 16#E478#, 16#C8B2#, 16#988A#, 16#F222#, 16#FC00#
        x"FE24",  -- 180 rRI    16#FE24#, 16#FE82#, 16#F745#, 16#FC78#, 16#F895#, 16#F3C6#, 16#FE62#, 16#FC00#
        x"FE82",  -- 181        16#FE24#, 16#FE82#, 16#F745#, 16#FC78#, 16#F895#, 16#F3C6#, 16#FE62#, 16#FC00#
        x"F745",  -- 182        16#FE24#, 16#FE82#, 16#F745#, 16#FC78#, 16#F895#, 16#F3C6#, 16#FE62#, 16#FC00#
        x"FC78",  -- 183        16#FE24#, 16#FE82#, 16#F745#, 16#FC78#, 16#F895#, 16#F3C6#, 16#FE62#, 16#FC00#
        x"F895",  -- 184        16#FE24#, 16#FE82#, 16#F745#, 16#FC78#, 16#F895#, 16#F3C6#, 16#FE62#, 16#FC00#
        x"F3C6",  -- 185        16#FE24#, 16#FE82#, 16#F745#, 16#FC78#, 16#F895#, 16#F3C6#, 16#FE62#, 16#FC00#
        x"FE62",  -- 186        16#FE24#, 16#FE82#, 16#F745#, 16#FC78#, 16#F895#, 16#F3C6#, 16#FE62#, 16#FC00#
        x"FC00",  -- 187        16#FE24#, 16#FE82#, 16#F745#, 16#FC78#, 16#F895#, 16#F3C6#, 16#FE62#, 16#FC00#
        x"F629",  -- 188 rLA    16#F629#, 16#FB23#, 16#F709#, 16#F4F8#, 16#F836#, 16#FAA6#, 16#FE42#, 16#FC00#
        x"FB23",  -- 189        16#F629#, 16#FB23#, 16#F709#, 16#F4F8#, 16#F836#, 16#FAA6#, 16#FE42#, 16#FC00#
        x"F709",  -- 190        16#F629#, 16#FB23#, 16#F709#, 16#F4F8#, 16#F836#, 16#FAA6#, 16#FE42#, 16#FC00#
        x"F4F8",  -- 191        16#F629#, 16#FB23#, 16#F709#, 16#F4F8#, 16#F836#, 16#FAA6#, 16#FE42#, 16#FC00#
        x"F836",  -- 192        16#F629#, 16#FB23#, 16#F709#, 16#F4F8#, 16#F836#, 16#FAA6#, 16#FE42#, 16#FC00#
        x"FAA6",  -- 193        16#F629#, 16#FB23#, 16#F709#, 16#F4F8#, 16#F836#, 16#FAA6#, 16#FE42#, 16#FC00#
        x"FE42",  -- 194        16#F629#, 16#FB23#, 16#F709#, 16#F4F8#, 16#F836#, 16#FAA6#, 16#FE42#, 16#FC00#
        x"FC00",  -- 195        16#F629#, 16#FB23#, 16#F709#, 16#F4F8#, 16#F836#, 16#FAA6#, 16#FE42#, 16#FC00#
        x"E269",  -- 196 rTA    16#E269#, 16#EAC7#, 16#DF2A#, 16#DD18#, 16#EC33#, 16#DF2B#, 16#FE21#, 16#FC00#
        x"EAC7",  -- 197        16#E269#, 16#EAC7#, 16#DF2A#, 16#DD18#, 16#EC33#, 16#DF2B#, 16#FE21#, 16#FC00#
        x"DF2A",  -- 198        16#E269#, 16#EAC7#, 16#DF2A#, 16#DD18#, 16#EC33#, 16#DF2B#, 16#FE21#, 16#FC00#
        x"DD18",  -- 199        16#E269#, 16#EAC7#, 16#DF2A#, 16#DD18#, 16#EC33#, 16#DF2B#, 16#FE21#, 16#FC00#
        x"EC33",  -- 200        16#E269#, 16#EAC7#, 16#DF2A#, 16#DD18#, 16#EC33#, 16#DF2B#, 16#FE21#, 16#FC00#
        x"DF2B",  -- 201        16#E269#, 16#EAC7#, 16#DF2A#, 16#DD18#, 16#EC33#, 16#DF2B#, 16#FE21#, 16#FC00#
        x"FE21",  -- 202        16#E269#, 16#EAC7#, 16#DF2A#, 16#DD18#, 16#EC33#, 16#DF2B#, 16#FE21#, 16#FC00#
        x"FC00",  -- 203        16#E269#, 16#EAC7#, 16#DF2A#, 16#DD18#, 16#EC33#, 16#DF2B#, 16#FE21#, 16#FC00#
        x"0000",  -- 204 va     0, 0, 0, 0
        x"0000",  -- 205        0, 0, 0, 0
        x"0000",  -- 206        0, 0, 0, 0
        x"0000",  -- 207        0, 0, 0, 0
        x"0000",  -- 208 da     0, 0, 0, 0
        x"0000",  -- 209        0, 0, 0, 0
        x"0000",  -- 210        0, 0, 0, 0
        x"0000",  -- 211        0, 0, 0, 0
        x"0000",  -- 212 rc     0, 0, 0, 0
        x"0000",  -- 213        0, 0, 0, 0
        x"0000",  -- 214        0, 0, 0, 0
        x"0000",  -- 215        0, 0, 0, 0
        x"0CB9",  -- 216 hlt    3257, 3003, 2876, 2622
        x"0BBB",  -- 217        3257, 3003, 2876, 2622
        x"0B3C",  -- 218        3257, 3003, 2876, 2622
        x"0A3E",  -- 219        3257, 3003, 2876, 2622
        x"0000",  -- 220 h      0, 0, 0, 0
        x"0000",  -- 221        0, 0, 0, 0
        x"0000",  -- 222        0, 0, 0, 0
        x"0000",  -- 223        0, 0, 0, 0
        x"2000",  -- 224 h5     8192, 32736, 0, 0
        x"7FE0",  -- 225        8192, 32736, 0, 0
        x"0000",  -- 226        8192, 32736, 0, 0
        x"0000",  -- 227        8192, 32736, 0, 0
        x"0000",  -- 228 e      0, 0, 0, 0
        x"0000",  -- 229        0, 0, 0, 0
        x"0000",  -- 230        0, 0, 0, 0
        x"0000",  -- 231        0, 0, 0, 0
        x"2000",  -- 232 e5     8192, 32736, 0, 0
        x"7FE0",  -- 233        8192, 32736, 0, 0
        x"0000",  -- 234        8192, 32736, 0, 0
        x"0000",  -- 235        8192, 32736, 0, 0
        x"0200",  -- 236 st     512, 512, 512, 512
        x"0200",  -- 237        512, 512, 512, 512
        x"0200",  -- 238        512, 512, 512, 512
        x"0200",  -- 239        512, 512, 512, 512
        x"59D8",  -- 240 r      23000, 8192, 14000, 18000
        x"2000",  -- 241        23000, 8192, 14000, 18000
        x"36B0",  -- 242        23000, 8192, 14000, 18000
        x"4650",  -- 243        23000, 8192, 14000, 18000
        x"16CC",  -- 244 y      5836, 16384, 9586, 7456
        x"4000",  -- 245        5836, 16384, 9586, 7456
        x"2572",  -- 246        5836, 16384, 9586, 7456
        x"1D20",  -- 247        5836, 16384, 9586, 7456
        x"1000",  -- 248 tg     4096, 4096
        x"1000",  -- 249        4096, 4096
        x"1000",  -- 250 us     4096, 4096
        x"1000",  -- 251        4096, 4096
        x"7800",  -- 252 xm     30720, 23040
        x"5A00",  -- 253        30720, 23040
        x"0007",  -- 254 xo     7, -113
        x"FF8F",  -- 255        7, -113
        x"1ACC",  -- 256 ck     6860, 2184
        x"0888",  -- 257        6860, 2184
        x"0000",  -- 258 hs     0, 0
        x"0000",  -- 259        0, 0
        x"7EF4",  -- 260 hc     32500, 32500
        x"7EF4",  -- 261        32500, 32500
        x"0000",  -- 262 hjv    0, 0
        x"0000",  -- 263        0, 0
        x"0C48",  -- 264 kx     @ld kli[x]
        x"FC00",  -- 265        @ld kli[x], 64512, @ld klo[x], 0
        x"0C28",  -- 266        @ld klo[x]
        x"0000",  -- 267        @ld kli[x], 64512, @ld klo[x], 0
        x"7FFF",  -- 268 p1t    32767, 32767, 32767, 32767
        x"7FFF",  -- 269        32767, 32767, 32767, 32767
        x"7FFF",  -- 270        32767, 32767, 32767, 32767
        x"7FFF",  -- 271        32767, 32767, 32767, 32767
        x"7FFF",  -- 272 p2t    32767, 32767, 32767, 32767
        x"7FFF",  -- 273        32767, 32767, 32767, 32767
        x"7FFF",  -- 274        32767, 32767, 32767, 32767
        x"7FFF",  -- 275        32767, 32767, 32767, 32767
        x"0C04",  -- 276 p0     @ld kl[x]
        x"8000",  -- 277 kp     32768
        x"0000",  -- 278 m      0
        x"2760",  -- 279 sm1    10080
        x"1054",  -- 280 sm0    4180
        x"0C54",  -- 281 sm0l   3156
        x"6560",  -- 282 cmax   25952
        x"0939",  -- 283 cth    2361
        x"DAE2",  -- 284 crw    -9502
        x"BC90",  -- 285 ytop   -17264
        x"0082",  -- 286 sph    130
        x"3039",  -- 287 rn     12345
        x"0160",  -- 288 fga    352
        x"0020",  -- 289 ys     32
        x"0000",  -- 290 zero   0
        x"0001",  -- 291 one    1
        x"0002",  -- 292 two    2
        x"0003",  -- 293 three  3
        x"0004",  -- 294 four   4
        x"0005",  -- 295 five   5
        x"0002",  -- 296 fx     2
        x"003C",  -- 297 c60    60
        x"0040",  -- 298 c64    64
        x"0060",  -- 299 c96    96
        x"0080",  -- 300 c128   128
        x"00E6",  -- 301 c230   230
        x"0100",  -- 302 c256   256
        x"0160",  -- 303 c352   352
        x"01FF",  -- 304 c511   511
        x"0200",  -- 305 c512   512
        x"03A0",  -- 306 c928   928
        x"0400",  -- 307 c1024  1024
        x"054D",  -- 308 c1357  1357
        x"05B0",  -- 309 c1456  1456
        x"0800",  -- 310 c2048  2048
        x"0870",  -- 311 c2160  2160
        x"094D",  -- 312 c2381  2381
        x"0B60",  -- 313 c2912  2912
        x"0C00",  -- 314 c3072  3072
        x"0D73",  -- 315 c3443  3443
        x"4000",  -- 316 c4000  16384
        x"1000",  -- 317 c4096  4096
        x"10E0",  -- 318 c4320  4320
        x"1490",  -- 319 c5264  5264
        x"171A",  -- 320 c5914  5914
        x"1800",  -- 321 c6144  6144
        x"1CBA",  -- 322 c7354  7354
        x"1E50",  -- 323 c7760  7760
        x"2000",  -- 324 c8192  8192
        x"2800",  -- 325 c10240 10240
        x"2B80",  -- 326 c11136 11136
        x"3000",  -- 327 c12288 12288
        x"4524",  -- 328 c17700 17700
        x"4EC5",  -- 329 c20165 20165
        x"547B",  -- 330 c21627 21627
        x"55B9",  -- 331 c21945 21945
        x"5B00",  -- 332 c23296 23296
        x"CFB8",  -- 333 c53176 53176
        x"0000",  -- 334 br     0
        x"7FFF",  -- 335 c7fff  32767
        x"0000",  -- 336 cv     0
        x"0000",  -- 337 cy     0
        x"0000",  -- 338 dkv    0
        x"0000",  -- 339 ds     0
        x"0000",  -- 340 dyv    0
        x"0000",  -- 341 e0     0
        x"0000",  -- 342 fc     0
        x"0000",  -- 343 flv    0
        x"0000",  -- 344 fpv    0
        x"0000",  -- 345 hev    0
        x"0000",  -- 346 hlv    0
        x"0000",  -- 347 hy     0
        x"0000",  -- 348 ph     0
        x"0000",  -- 349 rl     0
        x"0000",  -- 350 rs     0
        x"0000",  -- 351 rw     0
        x"0000",  -- 352 s      0
        x"0000",  -- 353 sc     0
        x"0000",  -- 354 sk     0
        x"0000",  -- 355 spx    0
        x"0000",  -- 356 spy    0
        x"0000",  -- 357 t      0
        x"0000",  -- 358 tav    0
        x"0000",  -- 359 tlv    0
        x"0000",  -- 360 u      0
        x"0000",  -- 361 v      0
        x"0000",  -- 362 vs     0
        x"0000",  -- 363 w      0
        x"0000",  -- 364 wm     0
        x"0000",  -- 365 xv     0
        x"0000",  -- 366 yy     0
        x"0000",  -- 367 z      0
        x"C176",  -- 368 fst    jmp  fa
        x"C176",  -- 369 ja     jmp  fa
        x"C191",  -- 370 jb     jmp  fb
        x"C1A8",  -- 371 jc     jmp  fe
        x"C1D3",  -- 372 jd     jmp  fd
        x"C1B7",  -- 373 je     jmp  fe2
        x"0116",  -- 374 fa     ld   m
        x"3123",  -- 375        sub  one
        x"E17A",  -- 376        jp   fa1
        x"0130",  -- 377        ld   c511
        x"8116",  -- 378 fa1    st   m
        x"1116",  -- 379        add  m
        x"8166",  -- 380        st   tav
        x"0125",  -- 381        ld   three
        x"816D",  -- 382 fa2    st   xv
        x"8310",  -- 383        st   >x
        x"0CD0",  -- 384        ld   da[x]
        x"1CCC",  -- 385        add  va[x]
        x"8CCC",  -- 386        st   va[x]
        x"016D",  -- 387        ld   xv
        x"3123",  -- 388        sub  one
        x"E17E",  -- 389        jp   fa2
        x"0153",  -- 390        ld   ds
        x"116A",  -- 391        add  vs
        x"816A",  -- 392        st   vs
        x"00CD",  -- 393        ld   va+1
        x"112B",  -- 394        add  c96
        x"8167",  -- 395        st   tlv
        x"0115",  -- 396        ld   kp
        x"10D7",  -- 397        add  rc+3
        x"8115",  -- 398        st   kp
        x"0172",  -- 399        ld   jb
        x"C1A6",  -- 400        jmp  fs
        x"00CE",  -- 401 fb     ld   va+2
        x"112B",  -- 402        add  c96
        x"8167",  -- 403        st   tlv
        x"0166",  -- 404        ld   tav
        x"1123",  -- 405        add  one
        x"8166",  -- 406        st   tav
        x"0115",  -- 407        ld   kp
        x"D19E",  -- 408        jn   fb1
        x"0116",  -- 409        ld   m
        x"3126",  -- 410        sub  four
        x"D19E",  -- 411        jn   fb1
        x"0171",  -- 412        ld   ja
        x"C1A6",  -- 413        jmp  fs
        x"0123",  -- 414 fb1    ld   one
        x"8115",  -- 415        st   kp
        x"0116",  -- 416        ld   m
        x"3123",  -- 417        sub  one
        x"E1A5",  -- 418        jp   fb2
        x"0114",  -- 419        ld   p0                  ; from the top again
        x"81AB",  -- 420        st   p1
        x"0173",  -- 421 fb2    ld   jc
        x"8170",  -- 422 fs     st   fst
        x"C1E8",  -- 423        jmp  lp
        x"0125",  -- 424 fe     ld   three
        x"816D",  -- 425 fe1    st   xv
        x"8310",  -- 426        st   >x
        x"0C04",  -- 427 p1     ld   kl[x]
        x"8CD4",  -- 428        st   rc[x]
        x"016D",  -- 429        ld   xv
        x"3123",  -- 430        sub  one
        x"E1A9",  -- 431        jp   fe1
        x"00D7",  -- 432        ld   rc+3
        x"E1B5",  -- 433        jp   fe3
        x"00D6",  -- 434        ld   rc+2                ; not a key but the place of the next one
        x"81AB",  -- 435        st   p1
        x"C1E8",  -- 436        jmp  lp
        x"0175",  -- 437 fe3    ld   je
        x"C1A6",  -- 438        jmp  fs
        x"01AB",  -- 439 fe2    ld   p1
        x"1126",  -- 440        add  four
        x"81AB",  -- 441        st   p1
        x"00D6",  -- 442        ld   rc+2
        x"116F",  -- 443        add  z
        x"81D5",  -- 444        st   pc
        x"00D5",  -- 445        ld   rc+1
        x"80D6",  -- 446        st   rc+2
        x"00D4",  -- 447        ld   rc
        x"020D",  -- 448        ld   <f1
        x"1131",  -- 449        add  c512                ; (a little more, as below and at lp: rounding must not take anything under 0)
        x"30CF",  -- 450        sub  va+3
        x"8165",  -- 451        st   t
        x"00D7",  -- 452        ld   rc+3
        x"10D7",  -- 453        add  rc+3
        x"4165",  -- 454        mul  t
        x"80D3",  -- 455        st   da+3
        x"00D4",  -- 456        ld   rc
        x"020E",  -- 457        ld   <f2
        x"112C",  -- 458        add  c128
        x"316A",  -- 459        sub  vs
        x"8165",  -- 460        st   t
        x"00D7",  -- 461        ld   rc+3
        x"10D7",  -- 462        add  rc+3
        x"4165",  -- 463        mul  t
        x"8153",  -- 464        st   ds
        x"0174",  -- 465        ld   jd
        x"C1A6",  -- 466        jmp  fs
        x"0128",  -- 467 fd     ld   fx
        x"8310",  -- 468        st   >x
        x"0084",  -- 469 pc     ld   rF0
        x"0E0C",  -- 470        ld   <f0[x]
        x"8165",  -- 471        st   t
        x"0CD4",  -- 472        ld   rc[x]
        x"4165",  -- 473        mul  t
        x"3CCC",  -- 474        sub  va[x]
        x"8165",  -- 475        st   t
        x"00D7",  -- 476        ld   rc+3
        x"10D7",  -- 477        add  rc+3
        x"4165",  -- 478        mul  t
        x"8CD0",  -- 479        st   da[x]
        x"0128",  -- 480        ld   fx
        x"3123",  -- 481        sub  one
        x"8128",  -- 482        st   fx
        x"E1E8",  -- 483        jp   lp
        x"0124",  -- 484        ld   two
        x"8128",  -- 485        st   fx
        x"0171",  -- 486        ld   ja
        x"C1A6",  -- 487        jmp  fs
        x"020F",  -- 488 lp     ld   <st
        x"E1E8",  -- 489        jp   lp
        x"0159",  -- 490        ld   hev
        x"8628",  -- 491        st   >he
        x"0154",  -- 492        ld   dyv
        x"8228",  -- 493        st   >dy
        x"015A",  -- 494        ld   hlv
        x"8E28",  -- 495        st   >hl
        x"0158",  -- 496        ld   fpv
        x"8A28",  -- 497        st   >fp
        x"0166",  -- 498        ld   tav
        x"8230",  -- 499        st   >ta
        x"00CC",  -- 500        ld   va
        x"112C",  -- 501        add  c128
        x"8630",  -- 502        st   >t1
        x"00CF",  -- 503        ld   va+3
        x"8A30",  -- 504        st   >t2
        x"016A",  -- 505        ld   vs
        x"8E30",  -- 506        st   >t3
        x"0167",  -- 507        ld   tlv
        x"8224",  -- 508        st   >tw
        x"020F",  -- 509 wa     ld   <st
        x"D1FD",  -- 510        jn   wa
        x"016E",  -- 511 line   ld   yy
        x"311D",  -- 512        sub  ytop
        x"4102",  -- 513        mul  hs
        x"1155",  -- 514        add  e0
        x"8159",  -- 515        st   hev
        x"016E",  -- 516        ld   yy
        x"E208",  -- 517        jp   l1
        x"0122",  -- 518        ld   zero
        x"316E",  -- 519        sub  yy
        x"8165",  -- 520 l1     st   t
        x"4165",  -- 521        mul  t
        x"8154",  -- 522        st   dyv
        x"0165",  -- 523        ld   t
        x"312A",  -- 524        sub  c64
        x"E211",  -- 525        jp   l2
        x"0154",  -- 526        ld   dyv
        x"1144",  -- 527        add  c8192
        x"8154",  -- 528        st   dyv
        x"015F",  -- 529 l2     ld   rw
        x"115E",  -- 530        add  rs
        x"815F",  -- 531        st   rw
        x"E219",  -- 532        jp   r1
        x"1133",  -- 533        add  c1024
        x"D226",  -- 534        jn   r3
        x"0136",  -- 535        ld   c2048               ; its first row: nothing above
        x"C220",  -- 536        jmp  r2
        x"3147",  -- 537 r1     sub  c12288
        x"E226",  -- 538        jp   r3
        x"1133",  -- 539        add  c1024
        x"D21F",  -- 540        jn   r4
        x"0133",  -- 541        ld   c1024               ; its last: nothing below
        x"C220",  -- 542        jmp  r2
        x"0122",  -- 543 r4     ld   zero
        x"8165",  -- 544 r2     st   t
        x"015F",  -- 545        ld   rw
        x"500E",  -- 546        shr  7
        x"1165",  -- 547        add  t
        x"1120",  -- 548        add  fga
        x"C227",  -- 549        jmp  r5
        x"013A",  -- 550 r3     ld   c3072
        x"8158",  -- 551 r5     st   fpv
        x"015B",  -- 552        ld   hy
        x"1121",  -- 553        add  ys
        x"313E",  -- 554        sub  c4320
        x"E22D",  -- 555        jp   h1
        x"113E",  -- 556        add  c4320
        x"815B",  -- 557 h1     st   hy
        x"3137",  -- 558        sub  c2160
        x"D233",  -- 559        jn   h2
        x"8165",  -- 560        st   t
        x"0122",  -- 561        ld   zero
        x"3165",  -- 562        sub  t
        x"1132",  -- 563 h2     add  c928
        x"D23F",  -- 564        jn   h4
        x"500C",  -- 565        shr  6
        x"8165",  -- 566        st   t
        x"3126",  -- 567        sub  four
        x"D23B",  -- 568        jn   h3
        x"0125",  -- 569        ld   three
        x"8165",  -- 570        st   t
        x"0165",  -- 571 h3     ld   t
        x"8310",  -- 572        st   >x
        x"0CD8",  -- 573        ld   hlt[x]
        x"C240",  -- 574        jmp  h6
        x"0122",  -- 575 h4     ld   zero
        x"815A",  -- 576 h6     st   hlv
        x"014E",  -- 577        ld   br
        x"3121",  -- 578        sub  ys
        x"814E",  -- 579        st   br
        x"E252",  -- 580        jp   s9
        x"1146",  -- 581        add  c11136
        x"814E",  -- 582        st   br
        x"015D",  -- 583        ld   rl
        x"114B",  -- 584        add  c21945
        x"815D",  -- 585        st   rl
        x"501C",  -- 586        shr  14
        x"8310",  -- 587        st   >x
        x"0D0C",  -- 588        ld   p1t[x]
        x"8622",  -- 589        st   >s1
        x"0910",  -- 590        ld   p2t[c]
        x"8A22",  -- 591        st   >s2
        x"0512",  -- 592        ld   p2t+2[b]
        x"8152",  -- 593        st   dkv
        x"016E",  -- 594 s9     ld   yy
        x"3164",  -- 595        sub  spy
        x"D259",  -- 596        jn   s10
        x"311E",  -- 597        sub  sph
        x"E259",  -- 598        jp   s10
        x"0163",  -- 599        ld   spx
        x"C25A",  -- 600        jmp  s11
        x"0152",  -- 601 s10    ld   dkv
        x"8E22",  -- 602 s11    st   >sp
        x"016E",  -- 603        ld   yy
        x"1121",  -- 604        add  ys
        x"816E",  -- 605        st   yy
        x"C170",  -- 606        jmp  fst
        x"0156",  -- 607 start  ld   fc
        x"1209",  -- 608        add  <ft
        x"8156",  -- 609        st   fc
        x"8282",  -- 610        st   >fc
        x"0125",  -- 611        ld   three
        x"816D",  -- 612 hold   st   xv
        x"8310",  -- 613        st   >x
        x"0E00",  -- 614        ld   <k1[x]
        x"3CDC",  -- 615        sub  h[x]
        x"8165",  -- 616        st   t
        x"E26C",  -- 617        jp   hold1
        x"0122",  -- 618        ld   zero
        x"3165",  -- 619        sub  t
        x"312C",  -- 620 hold1  sub  c128
        x"D270",  -- 621        jn   hold2
        x"0E00",  -- 622        ld   <k1[x]
        x"8CDC",  -- 623        st   h[x]
        x"0CDC",  -- 624 hold2  ld   h[x]
        x"3CE4",  -- 625        sub  e[x]
        x"5006",  -- 626        shr  3
        x"1CE4",  -- 627        add  e[x]
        x"8CE4",  -- 628        st   e[x]
        x"0E04",  -- 629        ld   <k5[x]
        x"3CE0",  -- 630        sub  h5[x]
        x"8165",  -- 631        st   t
        x"E27B",  -- 632        jp   hold3
        x"0122",  -- 633        ld   zero
        x"3165",  -- 634        sub  t
        x"312C",  -- 635 hold3  sub  c128
        x"D27F",  -- 636        jn   hold4
        x"0E04",  -- 637        ld   <k5[x]
        x"8CE0",  -- 638        st   h5[x]
        x"0CE0",  -- 639 hold4  ld   h5[x]
        x"3CE8",  -- 640        sub  e5[x]
        x"5006",  -- 641        shr  3
        x"1CE8",  -- 642        add  e5[x]
        x"8CE8",  -- 643        st   e5[x]
        x"016D",  -- 644        ld   xv
        x"3123",  -- 645        sub  one
        x"E264",  -- 646        jp   hold
        x"015C",  -- 647        ld   ph
        x"501C",  -- 648        shr  14
        x"8310",  -- 649        st   >x                  ; bit 0: which bound, bit 1: in
        x"0208",  -- 650        ld   <n
        x"312A",  -- 651        sub  c64                 ; 64 of the 3,440 cells counted are enough
        x"8165",  -- 652        st   t
        x"015C",  -- 653        ld   ph
        x"D299",  -- 654        jn   lin
        x"0165",  -- 655        ld   t
        x"D2AA",  -- 656        jn   lno
        x"04F8",  -- 657        ld   tg[b]
        x"3CEC",  -- 658        sub  st[x]
        x"84F8",  -- 659        st   tg[b]
        x"3136",  -- 660        sub  c2048
        x"E2A4",  -- 661        jp   lyes
        x"0136",  -- 662        ld   c2048
        x"84F8",  -- 663        st   tg[b]
        x"C2AA",  -- 664        jmp  lno
        x"0165",  -- 665 lin    ld   t
        x"1208",  -- 666        add  <n
        x"E2AA",  -- 667        jp   lno
        x"00F8",  -- 668        ld   tg
        x"10F9",  -- 669        add  tg+1
        x"1CEC",  -- 670        add  st[x]
        x"311A",  -- 671        sub  cmax                ; never closer together than 0.21
        x"E2AA",  -- 672        jp   lno
        x"04F8",  -- 673        ld   tg[b]
        x"1CEC",  -- 674        add  st[x]
        x"84F8",  -- 675        st   tg[b]
        x"0CEC",  -- 676 lyes   ld   st[x]
        x"313D",  -- 677        sub  c4096
        x"E2AC",  -- 678        jp   lnext
        x"0CEC",  -- 679        ld   st[x]
        x"1CEC",  -- 680        add  st[x]
        x"C2AB",  -- 681        jmp  lset
        x"0131",  -- 682 lno    ld   c512
        x"8CEC",  -- 683 lset   st   st[x]
        x"015C",  -- 684 lnext  ld   ph                  ; the line for the next count
        x"113C",  -- 685        add  c4000
        x"815C",  -- 686        st   ph
        x"501C",  -- 687        shr  14
        x"8310",  -- 688        st   >x
        x"015C",  -- 689        ld   ph
        x"D2B5",  -- 690        jn   lin2
        x"04F8",  -- 691        ld   tg[b]
        x"C2B7",  -- 692        jmp  lthr
        x"04F8",  -- 693 lin2   ld   tg[b]
        x"1CEC",  -- 694        add  st[x]
        x"8308",  -- 695 lthr   st   >thr
        x"00F8",  -- 696        ld   tg
        x"30FA",  -- 697        sub  us
        x"5006",  -- 698        shr  3
        x"10FA",  -- 699        add  us
        x"80FA",  -- 700        st   us
        x"00F9",  -- 701        ld   tg+1
        x"30FB",  -- 702        sub  us+1
        x"5006",  -- 703        shr  3
        x"10FB",  -- 704        add  us+1
        x"80FB",  -- 705        st   us+1
        x"014F",  -- 706        ld   c7fff
        x"30FA",  -- 707        sub  us
        x"30FB",  -- 708        sub  us+1
        x"8165",  -- 709        st   t
        x"500A",  -- 710        shr  5
        x"10FA",  -- 711        add  us
        x"8304",  -- 712        st   >low
        x"0165",  -- 713        ld   t
        x"5008",  -- 714        shr  4
        x"80F0",  -- 715        st   r
        x"0165",  -- 716        ld   t
        x"30F0",  -- 717        sub  r
        x"80F0",  -- 718        st   r
        x"00E8",  -- 719        ld   e5
        x"4117",  -- 720        mul  sm1
        x"1118",  -- 721        add  sm0
        x"80F1",  -- 722        st   r+1
        x"3119",  -- 723        sub  sm0l                ; (sm0 - 1024: half a row more, from the middle of a row to its edge)
        x"8290",  -- 724        st   >ro                 ; the steps down leave the map 2 (1/step - 1) rows low: it is read that much further down
        x"0125",  -- 725        ld   three
        x"816D",  -- 726 nw     st   xv
        x"8310",  -- 727        st   >x
        x"0CF4",  -- 728        ld   y[x]
        x"4CF0",  -- 729        mul  r[x]
        x"8165",  -- 730        st   t
        x"013D",  -- 731        ld   c4096
        x"3165",  -- 732        sub  t
        x"8165",  -- 733        st   t
        x"1165",  -- 734        add  t
        x"8165",  -- 735        st   t
        x"1165",  -- 736        add  t
        x"8165",  -- 737        st   t
        x"1165",  -- 738        add  t
        x"8165",  -- 739        st   t
        x"0CF4",  -- 740        ld   y[x]
        x"4165",  -- 741        mul  t
        x"8165",  -- 742        st   t
        x"1165",  -- 743        add  t
        x"8165",  -- 744        st   t
        x"1165",  -- 745        add  t
        x"8CF4",  -- 746        st   y[x]
        x"313D",  -- 747        sub  c4096
        x"E2EF",  -- 748        jp   nw1
        x"013D",  -- 749        ld   c4096
        x"8CF4",  -- 750        st   y[x]
        x"016D",  -- 751 nw1    ld   xv
        x"3123",  -- 752        sub  one
        x"E2D6",  -- 753        jp   nw
        x"00F5",  -- 754        ld   y+1
        x"112E",  -- 755        add  c256
        x"8301",  -- 756        st   >b
        x"00F4",  -- 757        ld   y
        x"8302",  -- 758        st   >g
        x"00E9",  -- 759        ld   e5+1                ; camera strength in 64 steps, and what is left
        x"112E",  -- 760        add  c256
        x"8288",  -- 761        st   >cam
        x"014F",  -- 762        ld   c7fff
        x"30E9",  -- 763        sub  e5+1
        x"8168",  -- 764        st   u
        x"112E",  -- 765        add  c256
        x"8284",  -- 766        st   >nc
        x"00E6",  -- 767        ld   e+2
        x"313C",  -- 768        sub  c4000
        x"8165",  -- 769        st   t
        x"E305",  -- 770        jp   ka
        x"0122",  -- 771        ld   zero
        x"3165",  -- 772        sub  t
        x"414A",  -- 773 ka     mul  c21627
        x"816B",  -- 774        st   w
        x"40E9",  -- 775        mul  e5+1
        x"816C",  -- 776        st   wm
        x"016B",  -- 777        ld   w
        x"4168",  -- 778        mul  u
        x"8168",  -- 779        st   u                   ; w x (1 - camera): the leader is an even .62
        x"0165",  -- 780        ld   t
        x"D313",  -- 781        jn   kd
        x"0168",  -- 782        ld   u
        x"4149",  -- 783        mul  c20165
        x"8169",  -- 784        st   v
        x"016C",  -- 785        ld   wm
        x"C318",  -- 786        jmp  ke
        x"0168",  -- 787 kd     ld   u                   ; the dark parts first: light and dark change places
        x"4147",  -- 788        mul  c12288
        x"8169",  -- 789        st   v
        x"016C",  -- 790        ld   wm
        x"113C",  -- 791        add  c4000
        x"8624",  -- 792 ke     st   >wc                 ; (its lowest six bits and the cloud's lowest four go into the level)
        x"016B",  -- 793        ld   w                   ; what is left for the cloud, x 16
        x"414C",  -- 794        mul  c23296
        x"8168",  -- 795        st   u
        x"0139",  -- 796        ld   c2912
        x"3168",  -- 797        sub  u
        x"8244",  -- 798        st   >gn
        x"00E4",  -- 799        ld   e
        x"4142",  -- 800        mul  c7354
        x"1134",  -- 801        add  c1357
        x"8248",  -- 802        st   >am
        x"4135",  -- 803        mul  c1456
        x"8165",  -- 804        st   t
        x"016B",  -- 805        ld   w
        x"4141",  -- 806        mul  c6144
        x"1169",  -- 807        add  v
        x"8169",  -- 808        st   v
        x"00EB",  -- 809        ld   e5+3
        x"413B",  -- 810        mul  c3443
        x"1169",  -- 811        add  v
        x"8169",  -- 812        st   v
        x"0136",  -- 813        ld   c2048               ; the last 6 % of the way down to 0 count more: at 0 % nothing burns, whatever K3 says
        x"30EB",  -- 814        sub  e5+3
        x"E331",  -- 815        jp   lz
        x"0122",  -- 816        ld   zero
        x"5002",  -- 817 lz     shr  1
        x"111B",  -- 818        add  cth
        x"3169",  -- 819        sub  v
        x"1165",  -- 820        add  t
        x"8250",  -- 821        st   >th
        x"00E4",  -- 822        ld   e
        x"4148",  -- 823        mul  c17700
        x"8165",  -- 824        st   t
        x"014C",  -- 825        ld   c23296
        x"3165",  -- 826        sub  t
        x"40E4",  -- 827        mul  e
        x"8165",  -- 828        st   t
        x"1165",  -- 829        add  t
        x"8165",  -- 830        st   t
        x"0149",  -- 831        ld   c20165
        x"3165",  -- 832        sub  t
        x"8160",  -- 833        st   s
        x"420B",  -- 834        mul  <vst
        x"8221",  -- 835        st   >du
        x"0160",  -- 836        ld   s
        x"420A",  -- 837        mul  <yst
        x"8222",  -- 838        st   >dv
        x"00DD",  -- 839        ld   h+1
        x"313C",  -- 840        sub  c4000
        x"8165",  -- 841        st   t
        x"E34D",  -- 842        jp   ca
        x"0122",  -- 843        ld   zero
        x"3165",  -- 844        sub  t
        x"3133",  -- 845 ca     sub  c1024
        x"E350",  -- 846        jp   cb
        x"0122",  -- 847        ld   zero
        x"8168",  -- 848 cb     st   u
        x"4149",  -- 849        mul  c20165
        x"1135",  -- 850        add  c1456
        x"4168",  -- 851        mul  u
        x"8168",  -- 852        st   u
        x"0209",  -- 853        ld   <ft
        x"3124",  -- 854        sub  two
        x"D35B",  -- 855        jn   cc
        x"0168",  -- 856        ld   u
        x"1168",  -- 857        add  u
        x"8168",  -- 858        st   u
        x"0165",  -- 859 cc     ld   t
        x"E360",  -- 860        jp   cd
        x"0122",  -- 861        ld   zero
        x"3168",  -- 862        sub  u
        x"8168",  -- 863        st   u
        x"0168",  -- 864 cd     ld   u
        x"5008",  -- 865        shr  4
        x"1151",  -- 866        add  cy
        x"8151",  -- 867        st   cy
        x"8281",  -- 868        st   >ny
        x"0160",  -- 869        ld   s
        x"4168",  -- 870        mul  u
        x"1150",  -- 871        add  cv
        x"8150",  -- 872        st   cv
        x"8241",  -- 873        st   >bv
        x"0209",  -- 874        ld   <ft
        x"1209",  -- 875        add  <ft
        x"3123",  -- 876        sub  one
        x"816D",  -- 877 tk     st   xv
        x"8310",  -- 878        st   >x
        x"0500",  -- 879        ld   ck[b]
        x"4504",  -- 880        mul  hc[b]
        x"1502",  -- 881        add  hs[b]
        x"8502",  -- 882        st   hs[b]
        x"0500",  -- 883        ld   ck[b]
        x"4502",  -- 884        mul  hs[b]
        x"8165",  -- 885        st   t
        x"0504",  -- 886        ld   hc[b]
        x"3165",  -- 887        sub  t
        x"8504",  -- 888        st   hc[b]
        x"016D",  -- 889        ld   xv
        x"3123",  -- 890        sub  one
        x"E36D",  -- 891        jp   tk
        x"0161",  -- 892        ld   sc
        x"1209",  -- 893        add  <ft
        x"8161",  -- 894        st   sc
        x"3129",  -- 895        sub  c60
        x"D38C",  -- 896        jn   tk1
        x"8161",  -- 897        st   sc
        x"8102",  -- 898        st   hs
        x"011A",  -- 899        ld   cmax
        x"8104",  -- 900        st   hc
        x"0120",  -- 901        ld   fga
        x"112B",  -- 902        add  c96
        x"8120",  -- 903        st   fga
        x"3133",  -- 904        sub  c1024
        x"D38C",  -- 905        jn   tk1
        x"012F",  -- 906        ld   c352
        x"8120",  -- 907        st   fga
        x"020B",  -- 908 tk1    ld   <vst
        x"4104",  -- 909        mul  hc
        x"8621",  -- 910        st   >hs
        x"0102",  -- 911        ld   hs
        x"8A21",  -- 912        st   >hf
        x"020B",  -- 913        ld   <vst
        x"501C",  -- 914        shr  14
        x"8310",  -- 915        st   >x
        x"04FC",  -- 916        ld   xm[b]
        x"4104",  -- 917        mul  hc
        x"8165",  -- 918        st   t
        x"0122",  -- 919        ld   zero
        x"311D",  -- 920        sub  ytop
        x"4102",  -- 921        mul  hs
        x"1165",  -- 922        add  t
        x"8165",  -- 923        st   t
        x"0122",  -- 924        ld   zero
        x"3165",  -- 925        sub  t
        x"8155",  -- 926        st   e0
        x"0162",  -- 927        ld   sk
        x"3209",  -- 928        sub  <ft
        x"3209",  -- 929        sub  <ft
        x"8162",  -- 930        st   sk
        x"E3B7",  -- 931        jp   sk1
        x"1127",  -- 932        add  five
        x"8162",  -- 933        st   sk
        x"011F",  -- 934        ld   rn
        x"4140",  -- 935        mul  c5914
        x"111F",  -- 936        add  rn
        x"1145",  -- 937        add  c10240
        x"811F",  -- 938        st   rn
        x"8E21",  -- 939        st   >jx
        x"5014",  -- 940        shr  10
        x"8107",  -- 941        st   hjv+1
        x"011F",  -- 942        ld   rn
        x"4143",  -- 943        mul  c7760
        x"4206",  -- 944        mul  <iv
        x"14FE",  -- 945        add  xo[b]
        x"1145",  -- 946        add  c10240
        x"8163",  -- 947        st   spx
        x"011F",  -- 948        ld   rn
        x"020E",  -- 949        ld   <f2
        x"8164",  -- 950        st   spy
        x"011F",  -- 951 sk1    ld   rn
        x"3157",  -- 952        sub  flv
        x"5006",  -- 953        shr  3
        x"1157",  -- 954        add  flv
        x"8157",  -- 955        st   flv
        x"8E24",  -- 956        st   >fk
        x"012D",  -- 957        ld   c230
        x"4103",  -- 958        mul  hs+1
        x"1138",  -- 959        add  c2381
        x"4206",  -- 960        mul  <iv
        x"14FE",  -- 961        add  xo[b]
        x"810C",  -- 962        st   p1t
        x"810D",  -- 963        st   p1t+1
        x"810E",  -- 964        st   p1t+2
        x"012C",  -- 965        ld   c128
        x"4105",  -- 966        mul  hc+1
        x"1140",  -- 967        add  c5914
        x"4206",  -- 968        mul  <iv
        x"14FE",  -- 969        add  xo[b]
        x"8110",  -- 970        st   p2t
        x"0206",  -- 971        ld   <iv
        x"5016",  -- 972        shr  11
        x"1110",  -- 973        add  p2t
        x"113D",  -- 974        add  c4096
        x"8113",  -- 975        st   p2t+3
        x"00DF",  -- 976        ld   h+3
        x"5018",  -- 977        shr  12
        x"816F",  -- 978        st   z
        x"8A24",  -- 979        st   >sat
        x"00E4",  -- 980        ld   e
        x"4138",  -- 981        mul  c2381
        x"10E4",  -- 982        add  e
        x"313F",  -- 983        sub  c5264
        x"E3DA",  -- 984        jp   zn1
        x"0122",  -- 985        ld   zero
        x"113D",  -- 986 zn1    add  c4096
        x"80F2",  -- 987        st   r+2
        x"014D",  -- 988        ld   c53176
        x"40E4",  -- 989        mul  e
        x"1141",  -- 990        add  c6144
        x"80F3",  -- 991        st   r+3
        x"00F6",  -- 992        ld   y+2
        x"4143",  -- 993        mul  c7760
        x"806F",  -- 994        st   klb+3
        x"00F7",  -- 995        ld   y+3
        x"4141",  -- 996        mul  c6144
        x"8073",  -- 997        st   klc+3
        x"020F",  -- 998        ld   <st
        x"501A",  -- 999        shr  13
        x"8310",  -- 1000        st   >x                  ; bit 1: lamp out, bit 0: worn
        x"0908",  -- 1001        ld   kx[c]
        x"8026",  -- 1002        st   klj+2
        x"0909",  -- 1003        ld   kx+1[c]
        x"807C",  -- 1004        st   klh
        x"020A",  -- 1005        ld   <yst
        x"500C",  -- 1006        shr  6
        x"8121",  -- 1007        st   ys
        x"5006",  -- 1008        shr  3
        x"8165",  -- 1009        st   t
        x"0121",  -- 1010        ld   ys
        x"3165",  -- 1011        sub  t
        x"815E",  -- 1012        st   rs
        x"011C",  -- 1013        ld   crw
        x"815F",  -- 1014        st   rw
        x"0134",  -- 1015        ld   c1357
        x"1506",  -- 1016        add  hjv[b]
        x"3121",  -- 1017        sub  ys
        x"815B",  -- 1018        st   hy
        x"011D",  -- 1019        ld   ytop
        x"816E",  -- 1020        st   yy
        x"8242",  -- 1021        st   >go
        x"C1FF",  -- 1022        jmp  line
        others => x"0000"
        -- >>>
    );
    ---------------------------------------------------------------------------

    signal s_lvq  : std_logic_vector(31 downto 0) := (others => '0');
    signal s_caq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_cbq  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_mpq  : std_logic_vector(C_PB - 1 downto 0) := (others => '0');
    signal s_pmq  : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_lv : signal is true;
    attribute no_rw_check of r_ca : signal is true;
    attribute no_rw_check of r_cb : signal is true;
    attribute no_rw_check of r_mp : signal is true;
    attribute no_rw_check of r_pm : signal is true;
    attribute no_rw_check of r_mv : signal is true;
    attribute no_rw_check of r_h1 : signal is true;
    attribute no_rw_check of r_h0 : signal is true;
    attribute no_rw_check of r_fl : signal is true;
    attribute no_rw_check of r_bl : signal is true;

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
    signal s_ln   : unsigned(10 downto 0) := (others => '0');        -- the active line, 0 at the top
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

    -- the live picture on its way to t13
    signal p_av   : std_logic_vector(C_LAT - 1 downto C_P - 4) := (others => '0');
    signal p_hs, p_vs : std_logic_vector(C_LAT - 1 downto C_P - 7) := (others => '1');
    signal l0_y, l1_y, l2_y : unsigned(9 downto 0) := (others => '0');
    signal s_par  : std_logic := '0';                                -- odd pixel, as it goes into the ring
    signal l0_x, l1_x, l2_x : std_logic := '0';
    signal l0_c, l2_c, l3_c : signed(8 downto 0) := (others => '0');
    signal l1_ca  : signed(11 downto 0) := (others => '0');
    signal l1_cb  : signed(12 downto 0) := (others => '0');
    signal l1_d   : signed(10 downto 0) := (others => '0');
    signal l2_pa  : signed(13 downto 0) := (others => '0');
    signal l2_pb  : signed(14 downto 0) := (others => '0');
    signal s_ow   : unsigned(9 downto 0) := to_unsigned(430, 10);    -- the leader, t10
    signal s_ow1  : unsigned(6 downto 0) := (others => '0');
    signal s_lm   : unsigned(3 downto 0) := (others => '0');         -- how light it is there, roughly (t12: for the grain)
    signal l_y    : unsigned(9 downto 0) := (others => '0');
    signal l_u, l_v : signed(8 downto 0) := (others => '0');

    -- cell clock
    signal c_h    : unsigned(4 downto 0) := (others => '0');         -- the clock within a cell, 0 when its first pixel is at t6
    signal c_s    : unsigned(1 downto 0) := (others => '0');
    signal c_g, c_gp : unsigned(6 downto 0) := (others => '0');      -- its column; the one before
    signal c_run, c_pre, c_v1, c_end, c_q8 : std_logic := '0';
    signal c_go   : std_logic := '0';                                -- a line of its own in vertical blanking
    signal z_run  : std_logic := '0';                                -- nine of them after every field
    signal z_n    : unsigned(3 downto 0) := (others => '0');
    signal k_fy   : unsigned(21 downto 0) := (others => '0');        -- rows of cells, 6.16, at this line
    signal k_l0, k_l1, k_r1, k_r2 : std_logic := '0';                -- first / second line of a row; a row above it, two rows
    signal k_ls   : unsigned(1 downto 0) := (others => '0');
    signal k_ln   : unsigned(3 downto 0) := (others => '0');         -- lines of the row counted so far
    signal k_cnt, k_fst : std_logic := '0';
    signal s_fy   : unsigned(15 downto 0) := (others => '0');        -- the place in row s_vb of the line being prepared, 0.16
    signal s_va, s_vb : unsigned(5 downto 0) := (others => '0');
    signal s_vi   : unsigned(1 downto 0) := (others => '0');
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
    signal q      : std_logic_vector(15 downto 1) := (others => '0');
    signal q_c0, q_top : std_logic := '0';
    signal s_cb0  : unsigned(6 downto 0);
    signal s_cw   : unsigned(6 downto 0) := (others => '0');         -- the column being finished (from q(8) on)
    signal x_a    : signed(12 downto 0) := (others => '0');
    signal x_b    : unsigned(5 downto 0) := (others => '0');
    signal x_p    : signed(18 downto 0);                             -- the product: two halves, added where it is used
    signal x_pl, x_ph : signed(15 downto 0) := (others => '0');
    signal x_s0, x_s1, x_r : unsigned(11 downto 0) := (others => '0');
    signal s_h, s_bq : unsigned(11 downto 0) := (others => '0');
    signal s_pl   : signed(12 downto 0) := (others => '0');
    signal s_gs   : signed(19 downto 0) := (others => '0');
    signal s_w    : unsigned(11 downto 0) := (others => '0');
    signal s_flip : std_logic := '0';                                -- light and dark change places
    signal s_mvr  : unsigned(5 downto 0) := (others => '0');         -- the row being written
    signal s_mwa  : unsigned(11 downto 0) := (others => '0');
    signal s_mwd  : std_logic_vector(C_PB - 1 downto 0) := (others => '0');
    signal s_mwe  : std_logic := '0';

    -- cells beyond a line
    signal s_thr  : unsigned(9 downto 0) := to_unsigned(128, 10);    -- the line, counted from the dark end or (s_inv) from the light end
    signal s_inv  : std_logic := '0';
    signal s_byd, s_smp : std_logic := '0';
    signal s_cnt  : unsigned(9 downto 0) := (others => '0');         -- stops at 512

    -- the processor
    signal c_on   : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(9 downto 0) := (others => '0');
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra : unsigned(9 downto 0);
    signal c_xr   : std_logic_vector(1 downto 0) := "00";
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu : std_logic := '0';
    signal w_x, w_thr, w_low, w_g, w_b, w_ro, w_cam, w_nc, w_fc : std_logic;
    signal w_ny, w_bv, w_go, w_gn, w_am, w_th : std_logic;
    signal w_dy, w_he, w_fp, w_hl, w_ta, w_t1, w_t2, w_t3, w_tw, w_wc, w_sat, w_fk, w_dv, w_s1, w_s2, w_sp, w_du, w_hs, w_hf, w_jx : std_logic;

    -- what it hands out
    signal s_low  : unsigned(11 downto 0) := to_unsigned(512, 12);   -- the dark bound
    signal s_g    : unsigned(11 downto 0) := to_unsigned(364, 12);   -- gain x 256
    signal s_bc   : unsigned(5 downto 0) := to_unsigned(32, 6);      -- the step of the smoothing, x 64
    signal s_ro   : unsigned(12 downto 0) := (others => '0');        -- how many rows further down the map is read, 2.11
    signal s_cam  : unsigned(6 downto 0) := to_unsigned(64, 7);      -- camera strength, 0 .. 64
    signal s_nc   : unsigned(6 downto 0) := (others => '0');         -- 64 - that
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s

    -- the map on its way out
    signal s_adr  : unsigned(11 downto 0) := (others => '0');
    signal s_sq1, s_sq2 : unsigned(C_PB - 1 downto 0) := (others => '0');
    signal s_bwa  : unsigned(7 downto 0) := (others => '0');
    signal s_bwd  : std_logic_vector(15 downto 0) := (others => '0');
    signal s_bwe  : std_logic := '0';
    signal s_cba  : unsigned(7 downto 0);

    -- the walk along the line
    signal s_ws   : unsigned(3 downto 0) := to_unsigned(10, 4);       -- the clock of a cell when the slope of the next stretch is worked out; the
    signal s_wn   : unsigned(5 downto 0) := to_unsigned(21, 6);       -- stretch starts three later, in the middle of the cell. 512 / a cell's width
    signal d_bd   : std_logic_vector(3 downto 1) := (others => '0');
    signal d_rp   : unsigned(6 downto 0) := (others => '0');
    signal d_rq, d_rl, d_l : unsigned(11 downto 0) := (others => '0');   -- the map's column to the right, this one, the one the stretch started from (8.4)
    signal d_sl   : signed(15 downto 0) := (others => '0');           -- step a pixel, 6 more bits below the point
    signal d_a    : signed(18 downto 0) := (others => '0');
    signal d_t    : unsigned(11 downto 0) := (others => '0');         -- the map at this pixel, 8.4 bits

    -- brightness and movement
    signal s_wc   : unsigned(5 downto 0) := to_unsigned(32, 6);      -- how much the picture counts, x 64
    signal s_wl, s_wo : unsigned(3 downto 0) := (others => '0');     -- the rest of that, and a field ago (as old as the map); of s_gn; both
    signal s_gl   : unsigned(2 downto 0) := (others => '0');
    signal s_tl   : unsigned(4 downto 0) := (others => '0');
    signal m_a, m_wa : unsigned(9 downto 0) := (others => '0');
    signal m_q    : std_logic_vector(11 downto 0) := (others => '0');
    signal m_wd   : std_logic_vector(11 downto 0) := (others => '0');
    signal m_we   : std_logic := '0';
    signal m_cp, m_nc, m_ad : unsigned(7 downto 0) := (others => '0');
    signal m_m    : unsigned(3 downto 0) := (others => '0');
    signal m_v, m_vp : unsigned(4 downto 0) := (others => '0');
    signal m_t    : unsigned(5 downto 0) := (others => '0');
    signal m_d    : signed(8 downto 0) := (others => '0');
    signal m_dec  : std_logic := '0';

    -- heat
    signal s_am   : unsigned(4 downto 0) := to_unsigned(12, 5);      -- how much the blisters push
    signal s_th   : signed(12 downto 0) := to_signed(1500, 13);      -- what has to be reached, heat x 2
    signal h_pl   : signed(12 downto 0) := (others => '0');
    signal h_ph   : signed(11 downto 0) := (others => '0');
    signal h_b    : unsigned(7 downto 0) := (others => '0');
    signal h_bt, h_nb : signed(12 downto 0) := (others => '0');
    signal h_e    : signed(13 downto 0) := (others => '0');
    signal h_cf   : std_logic_vector(7 downto 0) := (others => '0');
    signal h_l    : std_logic := '0';
    signal h_q    : unsigned(4 downto 0) := (others => '0');
    signal h_c0, h_c1, h_c2, h_c : std_logic_vector(7 downto 0) := (others => '0');
    signal h_q1, h_q0 : std_logic_vector(15 downto 0) := (others => '0');
    signal h_ry, h_rc : unsigned(7 downto 0) := (others => '0');
    signal h_sb, h_sf : unsigned(3 downto 0) := (others => '0');

    -- how far from the middle, squared (/ 64)
    signal x_ix   : signed(14 downto 0) := (others => '0');
    signal x_dx   : unsigned(21 downto 0) := (others => '0');
    signal x_dy   : unsigned(12 downto 0) := (others => '0');
    signal x_dd   : unsigned(14 downto 0) := (others => '0');
    signal x_d9   : unsigned(7 downto 0) := (others => '0');
    signal x_wm   : unsigned(5 downto 0) := (others => '0');

    -- the film
    signal s_rn   : std_logic_vector(22 downto 0) := (0 => '1', others => '0');
    signal f_g    : signed(8 downto 0) := (others => '0');
    signal f_l    : unsigned(9 downto 0) := (others => '0');
    signal f_a    : unsigned(7 downto 0) := (others => '0');
    signal f_q    : std_logic_vector(15 downto 0) := (others => '0');
    signal f_y    : unsigned(7 downto 0) := (others => '0');
    signal f_cm   : signed(8 downto 0) := (others => '0');
    signal f_cs   : signed(7 downto 0) := (others => '0');
    signal f_c    : signed(8 downto 0) := (others => '0');
    signal s_fk   : signed(4 downto 0) := (others => '1');           -- the flicker of film and lamp, less than 0
    signal s_p1, s_p2 : unsigned(10 downto 0) := (others => '1');    -- scratches on this line
    signal s_p3   : unsigned(13 downto 0) := (others => '1');        -- a dark one: length, place
    signal e_sc, e_s1, e_dk : std_logic := '0';
    signal e_dn   : unsigned(2 downto 0) := (others => '0');

    -- the strip
    signal s_jx   : unsigned(1 downto 0) := "00";
    signal k_sd   : unsigned(8 downto 0) := (others => '0');
    signal k_up, k_st : std_logic := '0';
    signal k_kd   : std_logic_vector(1 downto 0) := "00";
    signal k_lo, k_hi : unsigned(6 downto 0) := (others => '0');

    -- the leader
    signal g_x    : unsigned(11 downto 0) := (others => '0');        -- column of a figure and the place in it, 6.6
    signal g_p    : unsigned(11 downto 0) := (others => '1');        -- upper row blank, lower row blank, row 7.3
    type t_g6 is array (0 to 5) of std_logic_vector(7 downto 0);
    signal g_q    : t_g6 := (others => (others => '0'));             -- bit 0 of the upper and the lower row, bit 1, bit 2
    signal g_z    : std_logic_vector(5 downto 0) := (others => '0');
    signal g_sa, g_sb : unsigned(2 downto 0) := "000";
    signal g_v, g_v0, g_v1, g_b : unsigned(5 downto 0) := (others => '0');
    signal g_c, g_ld : std_logic := '0';
    signal g_f    : unsigned(3 downto 0) := (others => '0');
    signal g_ml, g_mh : signed(8 downto 0) := (others => '0');
    signal x_e    : signed(21 downto 0) := (others => '0');          -- how far a pixel is beyond the hand
    signal x_hs   : signed(12 downto 0) := (others => '0');          -- a pixel's step of that
    signal x_hf   : std_logic := '0';                                -- the hand is past half a turn
    signal e_fg, e_cx, e_cy, e_hd : std_logic := '0';
    signal e_l    : unsigned(6 downto 0) := (others => '0');

    signal s_sat  : std_logic_vector(3 downto 0) := "1001";          -- how much of its own colour is left: all, half, + or - an eighth
    signal s_sz   : unsigned(3 downto 0) := "1001";                  -- less where that puts the zero

    -- the blister's skin
    signal b_hd   : std_logic_vector(44 downto 0) := (others => '0');   -- the height, t5 .. t13
    signal b_so, b_sn, b_sm : unsigned(5 downto 0) := (others => '0');
    signal b_sw   : signed(6 downto 0) := (others => '0');
    signal b_sa   : signed(8 downto 0) := (others => '0');
    signal b_sd   : unsigned(6 downto 0) := (others => '0');
    signal b_a    : unsigned(7 downto 0) := (others => '0');
    signal b_q    : std_logic_vector(15 downto 0) := (others => '0');
    signal b_y    : unsigned(7 downto 0) := (others => '0');
    signal b_c    : signed(7 downto 0) := (others => '0');

    -- the sum
    signal p_ya, p_ca, p_cb : signed(12 downto 0) := (others => '0');
    signal p_yb   : signed(13 downto 0) := (others => '0');
    signal p_y1   : unsigned(10 downto 0) := (others => '0');
    signal p_y2   : unsigned(9 downto 0) := (others => '0');
    signal p_c1, p_c2 : signed(9 downto 0) := (others => '0');

    -- tables
    signal s_ta   : unsigned(9 downto 0) := (others => '0');
    signal s_t1   : std_logic_vector(7 downto 0) := (others => '0');
    signal s_t2, s_t3 : std_logic_vector(3 downto 0) := (others => '0');

    -- the slow units: a clock enable of their own, the place of the line
    signal n_ld, n_run, n_e : std_logic := '0';
    signal n_cnt  : unsigned(5 downto 0) := (others => '0');
    signal n_c    : unsigned(2 downto 0) := (others => '0');         -- the clock in a group of eight pixels
    signal n_g    : std_logic := '0';                                -- odd group
    signal s_yst  : unsigned(5 downto 0) := to_unsigned(8, 6);       -- a line's height in eighths of a 1080-line pixel
    signal n_y    : unsigned(13 downto 0) := (others => '0');        -- the line's place in the cloud, pixels, 11.3
    signal b_v    : unsigned(17 downto 0) := (others => '0');        -- and among the blisters, points of their tile, 7.11
    signal s_dv   : unsigned(11 downto 0) := to_unsigned(335, 12);   -- a line's step there
    signal s_du   : unsigned(12 downto 0) := to_unsigned(1340, 13);  -- four pixels' step

    -- the cloud
    signal n_x    : unsigned(8 downto 0) := (others => '0');         -- the group's place across, in steps of 4
    signal n_u, n_v : unsigned(10 downto 0) := (others => '0');      -- the place to read: point of the tile 5, fraction 6
    signal n_a0, n_a1 : unsigned(3 downto 0) := (others => '0');
    signal n_ar   : unsigned(4 downto 0) := (others => '0');
    signal n_od1, n_od2 : std_logic := '0';
    signal n_fx1, n_fx2, n_fx3, n_fy1, n_fy2, n_fy3, n_fy4 : unsigned(5 downto 0) := (others => '0');
    signal n_q0, n_q1 : std_logic_vector(7 downto 0) := (others => '0');
    signal n_c0, n_c1, n_c2, n_c3 : unsigned(5 downto 0) := (others => '0');
    signal n_dd   : signed(6 downto 0) := (others => '0');
    signal n_pl, n_ph : signed(9 downto 0) := (others => '0');
    signal n_r, n_r1 : unsigned(9 downto 0) := (others => '0');      -- between two columns, 1008 = 63
    signal n_d2   : signed(10 downto 0) := (others => '0');
    signal n_s    : signed(17 downto 0) := (others => '0');          -- and between two rows
    signal n_wx, n_wy : signed(6 downto 0) := (others => '0');       -- the warp, pixels
    signal n_cc   : unsigned(9 downto 0) := (others => '0');
    signal n_gr   : unsigned(4 downto 0) := (others => '0');
    signal n_ss, n_ac : unsigned(12 downto 0) := (others => '0');
    signal n_ol   : unsigned(11 downto 0) := (others => '0');
    signal n_nd   : signed(12 downto 0) := (others => '0');
    signal n_wa   : signed(15 downto 0) := (others => '0');          -- the cloud at this pixel, heat x 2, 3 more bits below
    signal s_gn   : unsigned(7 downto 0) := to_unsigned(91, 8);      -- how much of it counts

    -- the blisters
    signal b_u    : unsigned(17 downto 0) := (others => '0');
    signal b_pu, b_pv : unsigned(8 downto 0) := (others => '0');     -- the place to read: point 5, fraction 4
    signal b_a0, b_a1 : unsigned(3 downto 0) := (others => '0');
    signal b_ar   : unsigned(4 downto 0) := (others => '0');
    signal b_od1, b_od2 : std_logic := '0';
    signal b_fx1, b_fx2, b_fx3, b_fy1, b_fy2, b_fy3, b_fy4 : unsigned(3 downto 0) := (others => '0');
    signal b_q0, b_q1 : std_logic_vector(7 downto 0) := (others => '0');
    signal b_c0, b_c1, b_c2 : unsigned(7 downto 0) := (others => '0');
    signal b_dh   : signed(5 downto 0) := (others => '0');
    signal b_ds   : signed(3 downto 0) := (others => '0');
    signal b_rh, b_rh1 : unsigned(8 downto 0) := (others => '0');
    signal b_rs, b_rs1 : unsigned(4 downto 0) := (others => '0');
    signal b_eh   : signed(9 downto 0) := (others => '0');
    signal b_es   : signed(5 downto 0) := (others => '0');
    signal b_sh   : signed(13 downto 0) := (others => '0');
    signal b_ss   : signed(7 downto 0) := (others => '0');
    signal b_h1   : unsigned(7 downto 0) := (others => '0');
    signal b_s1   : unsigned(5 downto 0) := (others => '0');
    signal b_ho   : unsigned(9 downto 0) := (others => '0');
    signal b_dw   : signed(10 downto 0) := (others => '0');
    signal b_ha   : signed(12 downto 0) := (others => '0');          -- both sizes at this pixel, 0 .. 744, 2 more bits below

    -- output
    signal s_ey   : unsigned(9 downto 0) := (others => '0');         -- the picture's light, 0 .. 1023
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
            if s_fld = '1' then
                s_ln <= (others => '0');
            elsif s_av(7) = '1' and s_av(6) = '0' then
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
        variable v_lm : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            -- C_P - 3
            l0_y <= unsigned(s_lvq(31 downto 22));
            l0_x <= s_lvq(2);
            if s_lvq(2) = '0' then
                l0_c <= signed(s_lvq(21 downto 13));
            else
                l0_c <= signed(s_lvq(12 downto 4));
            end if;
            -- C_P - 2
            l1_y  <= l0_y;
            l1_d  <= f_s(s_ow) - f_s(l0_y);
            l1_x  <= l0_x;
            s_ow1 <= s_ow(9 downto 3);
            l1_ca <= f_mul(l0_c, s_cam(2 downto 0));
            l1_cb <= f_mul(l0_c, s_cam(6 downto 3));
            -- C_P - 1
            l2_y  <= l1_y;
            l2_pa <= f_mul(l1_d, s_nc(2 downto 0));
            l2_pb <= f_mul(l1_d, s_nc(6 downto 3));
            l2_x  <= l1_x;
            if s_cam(6 downto 5) = "00" then v_lm := s_ow1; else v_lm := l1_y(9 downto 3); end if;
            v_lm  := v_lm + unsigned(s_rn(9 downto 7));                          -- (a border is mixed)
            s_lm  <= v_lm(6 downto 3);
            v_c   := resize(l1_ca, 16) + shift_left(resize(l1_cb, 16), 3);
            l2_c  <= v_c(14 downto 6);
            -- C_P
            v_y  := resize(l2_pa, 18) + shift_left(resize(l2_pb, 18), 3);
            l_y  <= unsigned(signed(l2_y) + v_y(15 downto 6));
            l3_c <= l2_c;
            if l2_x = '1' and p_av(C_P - 3) = '1' then           -- (its colour is still inside the line)
                l_u <= l3_c;
                l_v <= l2_c;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The cell clock, and the lines of a row of cells.
    -- A row's first line (k_l0) does pass B of the row two above, its second (k_l1) pass A of the row above, whose cells are
    -- complete; its own cells are taken from the second line on. After the last line nine lines of their own in blanking finish
    -- the map: B43, A44, B44, then rows 45, 46 and 47 from row 44's cells once more. The last of them also prepares line 0.
    ---------------------------------------------------------------------------
    p_cell : process(clk)
        variable v_ky, v_fy : unsigned(16 downto 0);
        variable v_ls : unsigned(1 downto 0);
        variable v_st : std_logic;
    begin
        if rising_edge(clk) then
            c_end <= '0';
            c_q8  <= '0';
            c_go  <= '0';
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
                if c_h = 8 then
                    c_q8 <= '1';
                    if c_run = '1' and c_g(6) = '1' and c_g(4) = '1' then       -- one cell after the last
                        c_run <= '0';
                        c_v1  <= '0';
                        c_end <= '1';
                    end if;
                end if;
            end if;

            if s_av(5) = '1' and s_av(6) = '0' then
                z_run <= '0';
            elsif s_fld = '1' then
                z_run <= '1';
                z_n   <= (others => '0');
                c_go  <= '1';
            elsif c_end = '1' and z_run = '1' then
                if z_n(3) = '1' then
                    z_run <= '0';
                else
                    z_n  <= z_n + 1;
                    c_go <= '1';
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
                k_r1 <= '0';
                k_r2 <= '0';
                k_ls <= (others => '0');
                k_ln <= (others => '0');
            elsif c_end = '1' and c_pre = '0' then
                k_fy <= (k_fy(21 downto 16) + v_ky(16 downto 16)) & v_ky(15 downto 0);
                k_l0 <= v_ky(16);
                k_l1 <= k_l0;
                if v_ky(16) = '1' then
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

            -- which pass
            if z_run = '1' then
                q_a <= z_n(0);
                q_b <= not z_n(0);
            else
                q_a <= k_l1 and k_r1;
                q_b <= k_l0 and k_r2;
            end if;
            q_top <= not k_r2 and not z_run;                                    -- the first row loads the states
            if c_end = '1' then
                if z_run = '1' and z_n(3) = '1' then
                    s_mvr <= (others => '0');
                elsif q_b = '1' then
                    s_mvr <= s_mvr + 1;
                end if;
            end if;

            -- the row going out: s_va, s_vb = the rows whose middles are above and below the line being prepared
            v_fy := resize(s_fy, 17) + resize(s_inc, 17);
            v_st := '0';
            if s_vi /= 0 then
                s_vi <= s_vi - 1;
                v_st := '1';
            end if;
            if c_end = '1' and (c_pre = '0' or z_n(3) = '1') then
                c_bk <= not c_bk;
                s_fy <= v_fy(15 downto 0);
                v_st := v_fy(16);
            end if;
            if s_fld = '1' then
                s_fy <= s_ro(10 downto 0) & "00000";
                s_vi <= s_ro(12 downto 11);
                s_va <= (others => '0');
                s_vb <= (others => '0');
            elsif v_st = '1' then
                s_va <= s_vb;
                if s_vb /= 47 then
                    s_vb <= s_vb + 1;
                end if;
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
    --   A, left to right:  3 the cell -> state 1    6 -> state 2                9 -> the step across, into the buffer at 12
    --   B, right to left:  3 buffer -> step back    6, 7 less the dark bound, x gain    11 x how much the picture counts    14 done, + movement
    -- The same circuit serves the way out in every cell: clock 4 the map between two rows (p_red), clock s_ws the slope along the line (p_walk).
    ---------------------------------------------------------------------------
    s_cb0 <= c_g when q_a = '1' else (not c_g) + 80;
    x_p   <= shift_left(resize(x_ph, 19), 3) + x_pl;

    p_pas : process(clk)
        variable v_t, v_s, v_m : unsigned(11 downto 0);
        variable v_ld : std_logic;
        variable v_r  : signed(13 downto 0);
        variable v_w  : unsigned(11 downto 0);
        variable v_h  : unsigned(8 downto 0);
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
            if q(2) = '1' then s_bq <= unsigned(s_cbq(11 downto 0)); end if;

            if s_vc(1) = '1' and s_il = '1' then v_m := s_sm(14 downto 3); else v_m := s_sm(15 downto 4); end if;
            v_ld := '0';
            v_t  := x_r;
            if c_h = 4 then
                v_t := resize(s_sq1, 12); v_t := shift_left(v_t, 12 - C_PB);
                v_s := resize(s_sq2, 12); v_s := shift_left(v_s, 12 - C_PB);
            elsif c_h = s_ws then
                v_t := d_rq; v_s := d_rl;
            elsif q_a = '1' then
                if q(3) = '1' then
                    v_t := v_m; v_s := unsigned(s_ca1(11 downto 0)); v_ld := q_top;
                elsif q(6) = '1' then
                    v_s := unsigned(s_ca1(11 downto 0)); v_ld := q_top;
                else
                    v_s := s_h; v_ld := q_c0;
                end if;
            else
                if q(3) = '1' then
                    v_t := s_bq; v_s := s_h;
                    if c_g = 0 then v_ld := '1'; end if;
                elsif q(6) = '1' then
                    v_s := s_low;
                else
                    v_t := s_w; v_s := (others => '0');
                end if;
            end if;
            if q(7) = '0' then
                x_a <= f_s(v_t) - f_s(v_s);
            end if;
            if c_h = 4 then
                x_b <= s_fy(15 downto 10);
            elsif c_h = s_ws then
                x_b <= s_wn;
            elsif v_ld = '1' then                                               -- the first of a row or a column (63/64 is near enough)
                x_b <= (others => '1');
            elsif q_a = '1' or q(3) = '1' then
                x_b <= s_bc;
            elsif q(6) = '1' then
                x_b <= s_g(5 downto 0);
            elsif q(7) = '1' then
                x_b <= s_g(11 downto 6);
            else
                x_b <= s_wc;
            end if;
            x_s0 <= v_s;
            x_s1 <= x_s0;
            x_pl <= f_mul(x_a, x_b(2 downto 0));
            x_ph <= f_mul(x_a, x_b(5 downto 3));
            v_r  := signed(unsigned'('0' & x_s1 & '1')) + x_p(18 downto 5);
            x_r  <= unsigned(v_r(12 downto 1));

            if (q_a = '1' and q(12) = '1') or (q_a = '0' and q(6) = '1') then
                s_h <= x_r;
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
            if q(10) = '1' then
                s_w <= v_w xor (11 downto 0 => s_flip);
            end if;

            -- done
            s_mwe <= '0';
            if q(14) = '1' then
                v_h   := resize(x_r(11 downto 4), 9) + (m_t & "00");              -- and whatever moves
                s_mwd <= std_logic_vector(v_h(7 downto 0) or (7 downto 0 => v_h(8)));
                s_mwa <= f_ma(s_mvr, s_cw);
                s_mwe <= q_b;
            end if;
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

    c_ad(9 downto 2) <= '0' & unsigned(c_ir(8 downto 2));                       -- numbers lie in the first 512 words, instructions anywhere
    c_ad(1) <= c_ir(1) or (c_ir(11) and c_xr(1));
    c_ad(0) <= c_ir(0) or (c_ir(10) and c_xr(0));
    c_ra    <= c_ad when c_ph(1) = '1' else c_pc;

    p_cpu : process(clk)
        variable v_m, v_iv : std_logic_vector(15 downto 0);
        variable v_s : signed(17 downto 0);
    begin
        if rising_edge(clk) then
            -- numbers from outside (.in)
            case s_vc is
                when "00"   => v_iv := x"4000";
                when "01"   => v_iv := x"2AAB";
                when others => v_iv := x"2000";
            end case;
            case to_integer(c_ad(3 downto 0)) is
                when 0      => c_in <= '0' & registers_in(0) & "00000";
                when 1      => c_in <= '0' & registers_in(1) & "00000";
                when 2      => c_in <= '0' & registers_in(2) & "00000";
                when 3      => c_in <= '0' & registers_in(3) & "00000";
                when 4      => c_in <= '0' & registers_in(4) & "00000";
                when 5      => c_in <= '0' & registers_in(5) & "00000";
                when 6      => c_in <= v_iv;
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= "000000" & std_logic_vector(s_cnt);
                when 9      => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 10     => c_in <= "00" & std_logic_vector(s_yst) & x"00";
                when 11     => c_in <= '0' & std_logic_vector(s_vstep) & x"000";
                when 12     => c_in <= '0' & std_logic_vector(c_a(15 downto 10)) & "000000000";
                when 13     => c_in <= c_a(9) & std_logic_vector(c_a(9 downto 5)) & "0000000000";
                when 14     => c_in <= c_a(4) & std_logic_vector(c_a(4 downto 0)) & "0000000000";
                when others => c_in <= (not s_av(14)) & s_sw(0) & s_sw(3) & '0' & x"000";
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
                            c_pc <= unsigned(c_ir(9 downto 0));           -- jmp, jn, jp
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
    w_ro  <= c_ow and c_ir(7) and c_ir(4);
    w_cam <= c_ow and c_ir(7) and c_ir(3);
    w_nc  <= c_ow and c_ir(7) and c_ir(2);
    w_fc  <= c_ow and c_ir(7) and c_ir(1);
    w_ny  <= c_ow and c_ir(7) and c_ir(0);
    w_bv  <= c_ow and c_ir(6) and c_ir(0);
    w_go  <= c_ow and c_ir(6) and c_ir(1);
    w_gn  <= c_ow and c_ir(6) and c_ir(2);
    w_am  <= c_ow and c_ir(6) and c_ir(3);
    w_th  <= c_ow and c_ir(6) and c_ir(4);
    w_dy  <= c_ow and c_ir(5) and c_ir(3) and not c_ir(10) and not c_ir(11);
    w_he  <= c_ow and c_ir(5) and c_ir(3) and     c_ir(10) and not c_ir(11);
    w_fp  <= c_ow and c_ir(5) and c_ir(3) and not c_ir(10) and     c_ir(11);
    w_hl  <= c_ow and c_ir(5) and c_ir(3) and     c_ir(10) and     c_ir(11);
    w_ta  <= c_ow and c_ir(5) and c_ir(4) and not c_ir(10) and not c_ir(11);
    w_t1  <= c_ow and c_ir(5) and c_ir(4) and     c_ir(10) and not c_ir(11);
    w_t2  <= c_ow and c_ir(5) and c_ir(4) and not c_ir(10) and     c_ir(11);
    w_t3  <= c_ow and c_ir(5) and c_ir(4) and     c_ir(10) and     c_ir(11);
    w_tw  <= c_ow and c_ir(5) and c_ir(2) and not c_ir(10) and not c_ir(11);
    w_wc  <= c_ow and c_ir(5) and c_ir(2) and     c_ir(10) and not c_ir(11);
    w_sat <= c_ow and c_ir(5) and c_ir(2) and not c_ir(10) and     c_ir(11);
    w_fk  <= c_ow and c_ir(5) and c_ir(2) and     c_ir(10) and     c_ir(11);
    w_dv  <= c_ow and c_ir(5) and c_ir(1) and not c_ir(10) and not c_ir(11);
    w_s1  <= c_ow and c_ir(5) and c_ir(1) and     c_ir(10) and not c_ir(11);
    w_s2  <= c_ow and c_ir(5) and c_ir(1) and not c_ir(10) and     c_ir(11);
    w_sp  <= c_ow and c_ir(5) and c_ir(1) and     c_ir(10) and     c_ir(11);
    w_du  <= c_ow and c_ir(5) and c_ir(0) and not c_ir(10) and not c_ir(11);
    w_hs  <= c_ow and c_ir(5) and c_ir(0) and     c_ir(10) and not c_ir(11);
    w_hf  <= c_ow and c_ir(5) and c_ir(0) and not c_ir(10) and     c_ir(11);
    w_jx  <= c_ow and c_ir(5) and c_ir(0) and     c_ir(10) and     c_ir(11);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x   = '1' then c_xr  <= std_logic_vector(c_a(1 downto 0)); end if;
            if w_low = '1' then s_low <= unsigned(c_a(14 downto 3)); end if;
            if w_g   = '1' then s_g   <= unsigned(c_a(15 downto 4)); end if;
            if w_b   = '1' then s_bc  <= unsigned(c_a(14 downto 9)); end if;
            if w_ro  = '1' then s_ro  <= unsigned(c_a(12 downto 0)); end if;
            if w_cam = '1' then s_cam <= unsigned(c_a(15 downto 9)); end if;
            if w_nc  = '1' then s_nc  <= unsigned(c_a(15 downto 9)); end if;
            if w_fc  = '1' then s_fc  <= unsigned(c_a(12 downto 0)); end if;
            if w_gn  = '1' then s_gn  <= unsigned(c_a(11 downto 4)); s_gl <= unsigned(c_a(3 downto 1)); end if;
            if w_am  = '1' then s_am  <= unsigned(c_a(12 downto 8)); end if;
            s_tl <= ('0' & s_wo) + s_gl;                                        -- what the two shares leave out, at half brightness and half cloud
            if w_th  = '1' then s_th  <= c_a(12 downto 0) - signed("00000000" & s_tl); end if;
            if w_du  = '1' then s_du  <= unsigned(c_a(12 downto 0)); end if;
            if w_dv  = '1' then s_dv  <= unsigned(c_a(11 downto 0)); end if;
            if w_wc  = '1' then s_wc  <= unsigned(c_a(11 downto 6)); s_wl <= unsigned(c_a(5 downto 2)); s_wo <= s_wl; s_flip <= c_a(14); end if;
            if w_dy  = '1' then x_dy  <= unsigned(c_a(12 downto 0)); e_cy <= c_a(13); end if;
            if w_fp  = '1' then g_p   <= unsigned(c_a(11 downto 0)); end if;
            if w_hl  = '1' then k_lo  <= unsigned(c_a(13 downto 7)); k_hi <= unsigned(c_a(6 downto 0)); end if;
            if w_sat = '1' then
                case to_integer(unsigned(c_a(2 downto 0))) is                   -- how much of its own colour a print leaves the picture
                    when 0      => s_sat <= "1001"; s_sz <= "1001";             -- 7/8
                    when 1 | 7  => s_sat <= "0000"; s_sz <= "0000";             -- nothing
                    when 2 | 3  => s_sat <= "0100"; s_sz <= "1100";             -- 1/2
                    when 5      => s_sat <= "1010"; s_sz <= "0111";             -- 9/8
                    when others => s_sat <= "0110"; s_sz <= "1011";             -- 5/8
                end case;
            end if;
            if w_fk  = '1' then s_fk  <= '1' & (not c_a(14)) & c_a(13 downto 11); end if;
            if w_jx  = '1' then s_jx  <= unsigned(c_a(9 downto 8)); end if;
            if w_s1  = '1' then s_p1  <= unsigned(c_a(10 downto 0)); end if;
            if w_s2  = '1' then s_p2  <= unsigned(c_a(10 downto 0)); end if;
            if w_sp  = '1' then s_p3  <= unsigned(c_a(13 downto 0)); end if;
            if w_hs  = '1' then x_hs  <= c_a(14 downto 2); end if;
            if w_hf  = '1' then x_hf  <= c_a(16); end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The map for the next line, one column a cell, straight between the middles of two rows. The shared circuit in p_pas does the sum (in at
    -- clock 4 of the cell, out at 7). Written into one bank of r_cb while the other is drawn; that RAM also keeps the row between the passes.
    ---------------------------------------------------------------------------
    p_rmp : process(clk)
    begin
        if rising_edge(clk) then
            if s_mwe = '1' then
                r_mp(to_integer(s_mwa)) <= s_mwd;
            end if;
            s_mpq <= r_mp(to_integer(s_adr));
        end if;
    end process;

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
        variable v_b : unsigned(5 downto 0);
        variable v_f : unsigned(8 downto 0);
    begin
        if rising_edge(clk) then
            -- three bits of two rows of a figure at the clocks 2 to 7 of a cell (see p_fig): row + bit x 84 + 1 for the lower one
            v_f := ('0' & g_p(9 downto 3) & '1') + ((c_h(2) and c_h(1)) & (c_h(2) and not c_h(1)) & (c_h(2) and c_h(1)) & (c_h(2) and not c_h(1))
                    & (c_h(2) and c_h(1)) & (c_h(2) and not c_h(1)) & "00" & c_h(0));
            if c_h(2 downto 1) /= "00" then
                s_adr <= "1111" & v_f(8 downto 1);
            else
                if c_h = 0 then v_b := s_va; else v_b := s_vb; end if;
                s_adr <= f_ma(v_b, c_g);
            end if;
            s_sq1 <= unsigned(s_mpq);
            s_sq2 <= s_sq1;

            s_bwe <= '0';
            s_bwd <= "0000" & std_logic_vector(x_r);
            if c_h = 7 then
                s_bwa <= (not c_bk) & c_g;
                s_bwe <= c_run and not (c_g(6) and c_g(4));
            elsif q(12) = '1' then
                s_bwa <= f_th(s_cw);
                s_bwe <= q_a;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The walk along the line: from the middle of one cell straight to the middle of the next, d_l + d_a. d_a starts from 0 in every stretch,
    -- so nothing adds up along the line.  d_l, d_a at t7, d_t at t8.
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
            -- in cell g: d_rl = column g, d_rq = g + 1. After a line the first two are fetched for the next one
            v_e := '0';
            if c_h = s_cm1 and (c_run = '1' or d_rp(6 downto 1) = 0) then
                v_e := '1';
            end if;
            if c_end = '1' then
                d_rp <= (others => '0');
            elsif v_e = '1' and d_rp /= 79 then
                d_rp <= d_rp + 1;
            end if;
            if v_e = '1' then
                d_rq <= unsigned(s_cbq(11 downto 0));
                d_rl <= d_rq;
            end if;

            d_bd <= d_bd(2 downto 1) & '0';
            if c_run = '0' then
                d_bd <= "000";                            -- (the cell clock runs on in blanking)
            elsif c_h = s_ws then
                d_bd(1) <= '1';                           -- (x_p two clocks later, the middle of the cell three)
            end if;
            if c_run = '0' then
                d_sl <= (others => '0');
            elsif d_bd(2) = '1' then
                d_sl <= x_p(18 downto 3);
            end if;
            if c_run = '0' or d_bd(3) = '1' then
                d_l <= d_rl;
                d_a <= to_signed(63, 19);                 -- (rounds up: a stretch down to 0 must not end below it)
            else
                d_a <= d_a + resize(d_sl, 19);
            end if;
            d_t <= unsigned(signed(d_l) + d_a(17 downto 6));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The slow units' clock. Cloud and blisters take some sixty clocks to work out a pixel: after every line (and once the processor
    -- has said where the first one lies) they start afresh, run C_AHEAD clocks for the next line, stand still, and go on with its first
    -- pixel. So their output meets the map at t8 whatever their own depth is.
    ---------------------------------------------------------------------------
    p_ne : process(clk)
        variable v_ev : std_logic;
    begin
        if rising_edge(clk) then
            case s_vc & s_il is                                      -- 1, 1.5, 1.875, 2.25; two lines' worth when interlaced
                when "000"  => s_yst <= to_unsigned(8, 6);
                when "001"  => s_yst <= to_unsigned(16, 6);
                when "010" | "011" => s_yst <= to_unsigned(12, 6);
                when "100"  => s_yst <= to_unsigned(15, 6);
                when "101"  => s_yst <= to_unsigned(30, 6);
                when "110"  => s_yst <= to_unsigned(18, 6);
                when others => s_yst <= to_unsigned(36, 6);
            end case;
            v_ev := (s_av(13) and not s_av(12)) or w_go;
            n_ld <= v_ev;
            if n_ld = '1' then
                n_run <= '1';
                n_cnt <= to_unsigned(C_AHEAD - 1, 6);
            else
                if n_cnt = 0 then
                    n_run <= '0';
                end if;
                n_cnt <= n_cnt - 1;
            end if;
            n_e <= '0';
            if v_ev = '1' or n_ld = '1' or (n_run = '1' and n_cnt /= 0) or s_av(12 downto 6) /= "0000000" then
                n_e <= '1';
            end if;
            if w_ny = '1' then
                n_y <= unsigned(c_a(15 downto 2));
            elsif s_av(13) = '1' and s_av(12) = '0' then
                n_y <= n_y + s_yst;
            end if;
            if w_bv = '1' then
                b_v <= unsigned(c_a(15 downto 0)) & "00";
            elsif s_av(13) = '1' and s_av(12) = '0' then
                b_v <= b_v + s_dv;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The cloud: one tile, read four times in eight clocks, each time between four points (two rows on two clocks): the warp, one point every
    -- 64 pixels (across in even groups, down in odd ones, from two places of the tile), then, pushed by it, coarse (64), fine (16) and
    -- rough (4 pixels a point). (4 coarse + fine) x s_gn, a bit a clock, + rough; straight from group to group.
    -- For read k = n_c(2 .. 1) at clock 2k: 0 place across, 1 down, 2 columns, 3 row (4 row + 1), 4 out of the RAM, 5 difference, 6 x fraction,
    -- 7 between the columns, 9 difference of the rows, 10 and 11 x fraction, 12 done.
    ---------------------------------------------------------------------------
    p_rnt : process(clk)
    begin
        if rising_edge(clk) then
            if n_e = '1' then
                n_q0 <= r_n0(to_integer(n_ar & n_a0));
                n_q1 <= r_n1(to_integer(n_ar & n_a1));
                b_q0 <= r_b0(to_integer(b_ar & b_a0));
                b_q1 <= r_b1(to_integer(b_ar & b_a1));
            end if;
        end if;
    end process;

    p_cld : process(clk)
        variable v_a, v_b, v_p, v_u : unsigned(10 downto 0);
        variable v_f  : unsigned(2 downto 0);
        variable v_s  : signed(17 downto 0);
        variable v_ac : unsigned(13 downto 0);
        variable v_r  : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            if n_e = '1' then
                n_c <= n_c + 1;
                -- place
                if n_c(0) = '0' then v_a := n_x & "00"; else v_a := n_y(13 downto 3); end if;
                if n_c(2 downto 1) = "00" then
                    if n_g = '0' then
                        if n_c(0) = '0' then v_b := to_unsigned(11 * 64, 11); else v_b := to_unsigned(19 * 64, 11); end if;
                    else
                        if n_c(0) = '0' then v_b := to_unsigned(23 * 64, 11); else v_b := to_unsigned(5 * 64, 11); end if;
                    end if;
                elsif n_c(0) = '0' then
                    v_b := unsigned(resize(n_wx, 11));
                else
                    v_b := unsigned(resize(n_wy, 11));
                end if;
                v_p := v_a + v_b;
                case n_c(2 downto 1) is
                    when "10"   => v_u := v_p(8 downto 0) & "00";
                    when "11"   => v_u := v_p(6 downto 0) & "0000";
                    when others => v_u := v_p;
                end case;
                if n_c(0) = '0' then
                    n_u   <= v_u;
                    n_a0  <= n_u(10 downto 7) + ("000" & n_u(6 downto 6));
                    n_a1  <= n_u(10 downto 7);
                    n_od1 <= n_u(6);
                    n_fx1 <= n_u(5 downto 0);
                else
                    n_v   <= v_u;
                    n_fx2 <= n_fx1;
                    n_fx3 <= n_fx2;
                    n_fy1 <= not n_v(5 downto 0);
                    n_fy2 <= n_fy1;
                    n_fy3 <= n_fy2;
                    n_fy4 <= n_fy3;
                    n_d2  <= f_s(n_r1) - f_s(n_r);
                end if;
                n_ar  <= n_v(10 downto 6) + ("0000" & n_c(0 downto 0));
                n_od2 <= n_od1;
                if n_od2 = '1' then
                    n_c0 <= unsigned(n_q1(5 downto 0)); n_c1 <= unsigned(n_q0(5 downto 0));
                else
                    n_c0 <= unsigned(n_q0(5 downto 0)); n_c1 <= unsigned(n_q1(5 downto 0));
                end if;
                n_dd <= f_s(n_c1) - f_s(n_c0);
                n_c2 <= n_c0;
                n_pl <= f_mul(n_dd, n_fx3(2 downto 0));
                n_ph <= f_mul(n_dd, n_fx3(5 downto 3));
                n_c3 <= n_c2;
                v_r  := signed("00" & n_c3 & "000000") + resize(n_pl, 14) + shift_left(resize(n_ph, 14), 3);
                n_r  <= unsigned(v_r(11 downto 2));
                n_r1 <= n_r;
                if n_c(0) = '0' then
                    v_s := signed("00" & n_r1 & "000000");
                    v_f := n_fy4(2 downto 0);
                else
                    v_s := shift_right(n_s, 3);
                    v_f := n_fy4(5 downto 3);
                end if;
                n_s <= v_s + f_mul(n_d2, v_f);
                -- the four answers
                if n_c = 4 then
                    if n_g = '1' then
                        n_wx <= signed((not n_s(12)) & std_logic_vector(n_s(11 downto 6)));
                    else
                        n_wy <= signed((not n_s(12)) & std_logic_vector(n_s(11 downto 6)));
                    end if;
                end if;
                if n_c = 6 then n_cc <= unsigned(n_s(12 downto 3)); end if;
                if n_c = 2 then n_gr <= unsigned(n_s(12 downto 8)); end if;
                if n_c = 0 then n_ss <= ('0' & n_cc & "00") + unsigned(n_s(12 downto 3)); end if;
                -- x s_gn
                if s_gn(to_integer(n_c - 1)) = '1' then
                    v_ac := resize(n_ac, 14) + n_ss;
                else
                    v_ac := resize(n_ac, 14);
                end if;
                if n_c = 0 then
                    n_ac <= n_gr & "00000000";
                    n_nd <= signed(v_ac(13 downto 1)) - f_s(n_ol);
                    n_ol <= v_ac(12 downto 1);
                else
                    n_ac <= v_ac(13 downto 1);
                end if;
                n_wa <= n_wa + n_nd;
                -- the next group
                if n_c = 7 then
                    n_g <= not n_g;
                    n_x <= n_x + s_vstep;
                end if;
                if n_ld = '1' then
                    n_c  <= (others => '0');
                    n_g  <= '0';
                    n_nd <= (others => '0');
                    n_ol <= (others => '0');
                    n_wa <= (others => '0');
                    case s_vc is                                     -- three groups early; SD begins at 240
                        when "00"   => n_x <= to_unsigned(512 - 6, 9);
                        when "01"   => n_x <= to_unsigned(512 - 9, 9);
                        when others => n_x <= to_unsigned(60 - 12, 9);
                    end case;
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Blisters: large ones on the first two clocks of four, small ones (2.25 times as dense) on the next two, straight in between. Height
    -- and spot go the same way. For a read at clock b: b place across, 1 down, 2 columns, 3 row, 4 out of the RAM, 5 difference, 6 between the
    -- columns, 8 difference of the rows, 9 and 10 x fraction, 11 done.
    ---------------------------------------------------------------------------
    p_bli : process(clk)
        variable v_a  : unsigned(12 downto 0);
        variable v_t, v_q : unsigned(8 downto 0);
        variable v_w  : signed(6 downto 0);
        variable v_r  : signed(10 downto 0);
        variable v_z  : signed(6 downto 0);
        variable v_s  : signed(13 downto 0);
        variable v_e  : signed(7 downto 0);
        variable v_f  : unsigned(3 downto 0);
        variable v_h  : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            if n_e = '1' then
                if n_c(0) = '0' then v_a := b_u(17 downto 5); v_w := n_wx; else v_a := b_v(17 downto 5); v_w := n_wy; end if;
                if n_c(1) = '1' then
                    v_t := v_a(9 downto 1);
                    v_q := v_a(12 downto 4);
                else
                    v_t := v_a(10 downto 2);
                    v_q := (others => '0');
                end if;
                v_t := v_t + v_q + unsigned(resize(v_w, 9));
                if n_c(0) = '0' then
                    b_pu  <= v_t;
                    b_a0  <= b_pu(8 downto 5) + ("000" & b_pu(4 downto 4));
                    b_a1  <= b_pu(8 downto 5);
                    b_od1 <= b_pu(4);
                    b_fx1 <= b_pu(3 downto 0);
                    b_fy1 <= not b_pv(3 downto 0);
                    b_fy2 <= b_fy1;
                    b_fy3 <= b_fy2;
                    b_fy4 <= b_fy3;
                    b_eh  <= f_s(b_rh1) - f_s(b_rh);
                    b_es  <= f_s(b_rs1) - f_s(b_rs);
                else
                    b_pv  <= v_t;
                    b_fx2 <= b_fx1;
                    b_fx3 <= b_fx2;
                end if;
                b_ar  <= b_pv(8 downto 4) + ("0000" & n_c(0 downto 0));
                b_od2 <= b_od1;
                if b_od2 = '1' then
                    b_c0 <= unsigned(b_q1); b_c1 <= unsigned(b_q0);
                else
                    b_c0 <= unsigned(b_q0); b_c1 <= unsigned(b_q1);
                end if;
                b_dh <= f_s(b_c1(7 downto 3)) - f_s(b_c0(7 downto 3));
                b_ds <= f_s(b_c1(2 downto 0)) - f_s(b_c0(2 downto 0));
                b_c2 <= b_c0;
                v_r  := signed("00" & b_c2(7 downto 3) & "0000") + f_mul(b_dh, b_fx3);
                b_rh <= unsigned(v_r(8 downto 0));
                v_z  := signed("00" & b_c2(2 downto 0) & "00") + f_mul(b_ds, b_fx3(3 downto 2));
                b_rs <= unsigned(v_z(4 downto 0));
                b_rh1 <= b_rh;
                b_rs1 <= b_rs;
                v_f := b_fy4;
                if n_c(0) = '1' then
                    v_s := signed('0' & b_rh1 & "0000");
                    v_e := signed('0' & b_rs1 & "00");
                    b_sh <= v_s + f_mul(b_eh, v_f(1 downto 0));
                    b_ss <= v_e + f_mul(b_es, v_f(2 downto 2));
                else
                    v_s := shift_right(b_sh, 2);
                    v_e := shift_right(b_ss, 1);
                    b_sh <= v_s + f_mul(b_eh, v_f(3 downto 2));
                    b_ss <= v_e + f_mul(b_es, v_f(3 downto 3));
                end if;
                -- 2 large + small, and on to the next four
                if n_c(1 downto 0) = "11" then
                    b_h1 <= unsigned(b_sh(10 downto 3));
                    b_u  <= b_u + s_du;
                end if;
                if n_c(1 downto 0) = "01" then
                    v_h  := ('0' & b_h1 & '0') + unsigned(b_sh(10 downto 3));
                    b_dw <= f_s(v_h) - f_s(b_ho);
                    b_ho <= v_h;
                end if;
                b_ha <= b_ha + b_dw;
                if n_ld = '1' then
                    b_u  <= (others => '0');
                    b_dw <= (others => '0');
                    b_ho <= (others => '0');
                    b_ha <= (others => '0');
                end if;
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Movement, a point for every second cell both ways (40 x 23): pass B compares the smoothed brightness with a slow copy of it. What is
    -- further away than a little lights the point, and that dies away in some 2.5 s. For the map: this column and the one before, two rows.
    ---------------------------------------------------------------------------
    p_rmv : process(clk)
    begin
        if rising_edge(clk) then
            if m_we = '1' then
                r_mv(to_integer(m_wa)) <= m_wd;
            end if;
            m_q <= r_mv(to_integer(m_a));
        end if;
    end process;

    p_mov : process(clk)
        variable v_r  : unsigned(4 downto 0);
        variable v_c  : unsigned(5 downto 0);
        variable v_ad : unsigned(9 downto 0);
        variable v_x  : signed(9 downto 0);
        variable v_t  : unsigned(2 downto 0);
        variable v_e  : signed(8 downto 0);
        variable v_h, v_m : unsigned(3 downto 0);
    begin
        if rising_edge(clk) then
            v_r := s_mvr(5 downto 1);
            if c_h = 1 then
                v_r := v_r + ("0000" & s_mvr(0 downto 0));
            end if;
            v_c := s_cb0(6 downto 1);
            if v_c(5) = '1' then v_ad := "11" & v_r & v_c(2 downto 0); else v_ad := v_r & v_c(4 downto 0); end if;
            m_a <= v_ad;
            if c_h = 2 then
                m_cp <= unsigned(m_q(11 downto 4));
                m_m  <= unsigned(m_q(3 downto 0));
            end if;
            if c_h = 3 then
                m_v <= ('0' & m_m) + unsigned(m_q(3 downto 0));
            end if;
            -- the copy goes an eighth of the way, the fractions spread over the fields
            m_d  <= f_s(x_r(11 downto 4)) - f_s(m_cp);
            v_t  := s_fc(0) & s_fc(1) & s_fc(2);
            v_x  := resize(m_d, 10) + signed("0000000" & v_t);
            m_nc <= unsigned(signed(m_cp) + v_x(9 downto 3));
            m_ad <= unsigned(m_d(7 downto 0)) xor (7 downto 0 => m_d(8));
            m_dec <= '0';
            if (s_fc(4 downto 1) = 0 or s_fc(4 downto 1) = 5 or s_fc(4 downto 1) = 11) and (s_fc(0) = '0' or s_slow = '1') then
                m_dec <= '1';
            end if;
            m_we <= '0';
            if q(8) = '1' then
                v_e := f_s(m_ad) - 5;
                if v_e(8) = '1' then
                    v_h := "0000";
                elsif v_e(7 downto 5) /= "000" or v_e(4 downto 1) = "1111" then
                    v_h := "1110";
                else
                    v_h := unsigned(v_e(4 downto 1));
                end if;
                v_m := m_m;
                if m_dec = '1' and m_m /= 0 then
                    v_m := m_m - 1;
                end if;
                if v_h > v_m then v_m := v_h; end if;
                m_wd <= std_logic_vector(m_nc) & std_logic_vector(v_m);
                m_wa <= v_ad;
                m_we <= q_b and not s_mvr(0) and not s_cb0(0);
                if c_g = 0 then
                    m_t <= m_v & '0';
                else
                    m_t <= resize(m_v, 6) + m_vp;
                end if;
                m_vp <= m_v;
            end if;
            if s_sw(2) = '0' then                                               -- S9
                m_t <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- How far a pixel is from the middle, squared, by adding up; the line's part comes from the processor. x_dx, x_ix at t7, x_dd at t8. The
    -- lamp gets warmer with it, and flickers a little
    ---------------------------------------------------------------------------
    p_mid : process(clk)
        variable v_d : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            if s_av(7) = '0' then
                case s_vc is
                    when "00"   => x_ix <= to_signed(-7676, 15);  x_dx <= to_unsigned(3686400, 22);
                    when "01"   => x_ix <= to_signed(-11511, 15); x_dx <= to_unsigned(3686400, 22);
                    when others => x_ix <= to_signed(-11504, 15); x_dx <= to_unsigned(2073600, 22);
                end case;
            else
                case s_vc is
                    when "00"   => x_ix <= x_ix + 8;
                    when "01"   => x_ix <= x_ix + 18;
                    when others => x_ix <= x_ix + 32;
                end case;
                x_dx <= unsigned(signed(x_dx) + x_ix);
            end if;
            x_dd <= ('0' & x_dx(21 downto 8)) + x_dy;
            x_d9 <= x_dd(14 downto 7);
            v_d  := x_d9 + (unsigned(not s_fk(3 downto 1)) & s_rn(7));                              -- t10 (a step's border is mixed)
            if s_sw(0) = '1' then                                               -- S7
                x_wm <= (others => '0');
            else
                x_wm <= v_d(6 downto 1) or (6 downto 1 => v_d(7));
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The leader's figures: 8 columns of 12 points, 32 x 36.6 pixels apart, straight between the points and cut in the middle. They lie in the
    -- 256 bytes the map does not need. Two rows, three bits each, are read in clocks of a cell that p_red has free, over and over until the
    -- figure begins; then they move on by a point a column. g_p = the row above this line and the place between the rows. e_fg at t8
    ---------------------------------------------------------------------------
    p_fig : process(clk)
        variable v_a, v_b : unsigned(2 downto 0);
        variable v_d  : signed(3 downto 0);
        variable v_v  : signed(6 downto 0);
        variable v_e  : signed(6 downto 0);
        variable v_s  : signed(11 downto 0);
    begin
        if rising_edge(clk) then
            if s_av(5) = '0' then                                               -- (two columns and a half early: that is what it takes)
                if s_vc(1) = '0' then g_x <= to_unsigned(2529, 12); else g_x <= to_unsigned(3010, 12); end if;
            else
                g_x <= g_x + s_vstep;
            end if;
            g_c  <= g_x(6);
            g_ld <= g_x(11);
            g_z  <= g_z(4 downto 0) & '0';
            if c_h = 3 then g_z(0) <= '1'; end if;
            for k in 0 to 5 loop
                if g_ld = '1' then
                    if g_z(k) = '1' then g_q(k) <= s_mpq; end if;
                elsif g_c /= g_x(6) then
                    g_q(k) <= '0' & g_q(k)(7 downto 1);
                end if;
            end loop;
            -- this column's point in both rows, then between the rows
            v_a := g_q(4)(0) & g_q(2)(0) & g_q(0)(0);
            v_b := g_q(5)(0) & g_q(3)(0) & g_q(1)(0);
            if g_x(11) = '1' or g_p(11) = '1' then v_a := "000"; end if;
            if g_x(11) = '1' or g_p(10) = '1' then v_b := "000"; end if;
            g_sa <= v_a;
            g_sb <= v_b;
            v_d  := f_s(g_sb) - f_s(g_sa);
            v_v  := f_mul(v_d, g_p(2 downto 0)) + signed('0' & g_sa & "000");
            g_v  <= unsigned(v_v(5 downto 0));
            if g_c /= g_x(6) then
                g_v0 <= g_v1;
                g_v1 <= g_v;
            end if;
            g_f  <= g_x(5 downto 2);
            -- across
            v_e  := f_s(g_v1) - f_s(g_v0);
            g_b  <= g_v0;
            g_ml <= f_mul(v_e, g_f(1 downto 0));
            g_mh <= f_mul(v_e, g_f(3 downto 2));
            v_s  := signed("00" & g_b & "0000") + g_ml + shift_left(resize(g_mh, 12), 2);
            e_fg <= v_s(9) or (v_s(8) and v_s(7) and v_s(6));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The leader, the picture at zero camera: a hand that goes round once a second (its side by the sign of x cos + y sin, added up; the
    -- line's start comes from the processor), two rings, a cross, the figure, all a little darker outward. s_ow at t10
    ---------------------------------------------------------------------------
    p_lead : process(clk)
        variable v_l : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            if w_he = '1' then                                                  -- t7
                x_e <= shift_left(resize(c_a(15 downto 0), 22), 6);
            elsif s_av(7) = '1' then
                x_e <= x_e + x_hs;
            end if;
            e_cx <= '0';                                                        -- t8
            if x_ix(14 downto 5) = 0 then e_cx <= '1'; end if;
            if x_hf = '0' then                                                  -- before half a turn: right of the middle and passed
                e_hd <= x_e(21) and not x_ix(14);
            else                                                                -- after it: right of the middle or passed
                e_hd <= x_e(21) or not x_ix(14);
            end if;
            if e_fg = '1' then                                                  -- t9
                v_l := "0001111";
            elsif x_dd(14 downto 7) = 20 or x_dd(14 downto 7) = 24 then         -- 410 and 448 pixels from the middle
                v_l := "1101110";
            elsif e_cx = '1' or e_cy = '1' then
                v_l := "0010101";
            elsif e_hd = '1' then
                v_l := "0110111";
            else
                v_l := "1010010";
            end if;
            e_l  <= v_l;
            s_ow <= (e_l & "000") - x_d9;                                       -- t10
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The strip (S8): k_sd = half pixels from the nearer edge of the picture, up from the left, down toward the right (t9). 168 pixels of
    -- film, a dark line of 8, holes from k_lo to k_hi (steps of two pixels, from the processor for every line). t10
    ---------------------------------------------------------------------------
    p_edge : process(clk)
        variable v_c : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            case s_vc is                                                        -- 194, 130 or 98 pixels before the end
                when "00"   => v_c := "1101100";
                when "01"   => v_c := "1001000";
                when others => v_c := "0100111";
            end case;
            if s_av(9) = '0' then
                k_up <= '1';
                k_sd <= (others => '0');
                if s_sw(3) = '1' then k_sd(1 downto 0) <= s_jx; end if;
            else
                if s_x(10 downto 4) = v_c and s_x(3 downto 0) = 2 then
                    k_up <= '0';
                end if;
                if k_up = '0' then
                    k_sd <= k_sd - s_vstep;
                elsif k_sd(8 downto 7) /= "11" then
                    k_sd <= k_sd + s_vstep;
                end if;
            end if;
            k_st <= '0';
            if k_sd(8 downto 5) < 11 then
                k_st <= s_sw(1);
            end if;
            k_kd <= "00";
            if k_sd(8 downto 4) = 21 then
                k_kd <= "10";
            elsif k_sd(8 downto 2) >= k_lo and k_sd(8 downto 2) < k_hi then
                k_kd <= "01";
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Heat, x 2: the cloud + the map (t8) + the blisters' push - what has to be reached. h_e at t9 (736 = the edge of the hole less 32), its
    -- code at t11: 4 .. 191 the film, two units of heat a step; 192 .. 255 the lamp, by its warmth; 0 .. 2 the strip
    ---------------------------------------------------------------------------
    p_heat : process(clk)
        variable v_b : signed(13 downto 0);
        variable v_w : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            if n_e = '1' then
                h_pl <= f_mul(signed('0' & std_logic_vector(b_ha(11 downto 3))), s_am(2 downto 0));
                h_ph <= f_mul(signed('0' & std_logic_vector(b_ha(11 downto 3))), s_am(4 downto 3));
                v_b  := resize(h_pl, 14) + shift_left(resize(h_ph, 14), 3);
                h_b  <= unsigned(v_b(12 downto 5));
                h_bt <= signed("00000" & h_b) - s_th;
                h_nb <= h_bt + signed('0' & std_logic_vector(n_wa(14 downto 3)));
            end if;
            h_e  <= resize(h_nb, 14) + signed("000" & d_t(11 downto 1));
            -- t10
            h_cf <= std_logic_vector(h_e(9 downto 2));
            if h_e(9 downto 5) = 0 then
                h_cf(2) <= '1';
            end if;
            if h_e(13) = '1' then
                h_cf <= "00000100";
            end if;
            h_l  <= not h_e(13) and (h_e(12) or h_e(11) or h_e(10) or (h_e(9) and h_e(8)));
            h_q  <= (others => '0');
            if h_e(12 downto 10) = 0 then
                if s_sw(0) = '1' then h_q <= not unsigned(h_e(7 downto 3)); else h_q <= '0' & not unsigned(h_e(7 downto 4)); end if;
            end if;
            -- t11
            v_w := resize(x_wm, 7) + h_q;
            if h_l = '1' then
                h_c0 <= "11" & std_logic_vector(v_w(5 downto 0) or (5 downto 0 => v_w(6)));
            elsif k_st = '1' and h_cf(7 downto 4) /= "1011" then
                h_c0 <= "000000" & k_kd;
            else
                h_c0 <= h_cf;
            end if;
            h_c1 <= h_c0;
            h_c2 <= h_c1;
            h_c  <= h_c2;                                                       -- t14
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The tables, written by the processor between the lines: s_ta = place & half. Out at t15
    ---------------------------------------------------------------------------
    p_rtb : process(clk)
        variable v_d : std_logic_vector(15 downto 0);
    begin
        if rising_edge(clk) then
            v_d := s_t1 & std_logic_vector(c_a(14 downto 7));
            if s_ta(9) = '0' and s_ta(0) = '1' then
                v_d(15 downto 8) := s_t2 & s_t3;
            end if;
            if w_tw = '1' and s_ta(9) = '0' and s_ta(0) = '0' then r_h1(to_integer(s_ta(8 downto 1))) <= v_d; end if;
            if w_tw = '1' and s_ta(9) = '0' and s_ta(0) = '1' then r_h0(to_integer(s_ta(8 downto 1))) <= v_d; end if;
            if w_tw = '1' and s_ta(9 downto 8) = "10" then r_fl(to_integer(s_ta(7 downto 0))) <= v_d; end if;
            if w_tw = '1' and s_ta(9 downto 8) = "11" then r_bl(to_integer(s_ta(7 downto 0))) <= v_d; end if;
            h_q1 <= r_h1(to_integer(unsigned(h_c)));
            h_q0 <= r_h0(to_integer(unsigned(h_c)));
            f_q  <= r_fl(to_integer(f_a));
            b_q  <= r_bl(to_integer(b_a));
            if w_ta = '1' then s_ta <= unsigned(c_a(9 downto 0)); end if;
            if w_t1 = '1' then s_t1 <= std_logic_vector(c_a(14 downto 7)); end if;
            if w_t2 = '1' then s_t2 <= std_logic_vector(c_a(13 downto 10)); end if;
            if w_t3 = '1' then s_t3 <= std_logic_vector(c_a(13 downto 10)); end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Wear (S10): two light scratches and a dark one or a speck, wherever the processor puts them on this line (seven pixels late)
    ---------------------------------------------------------------------------
    p_wear : process(clk)
        variable v_h : std_logic;
    begin
        if rising_edge(clk) then
            v_h := '0';
            if s_x = s_p1 or s_x = s_p2 then
                v_h := s_sw(3);
            end if;
            e_s1 <= v_h and not s_vc(1);                                        -- two pixels wide at HD
            e_sc <= v_h or e_s1;
            if s_x = s_p3(10 downto 0) then
                e_dn <= s_p3(13 downto 11);
            elsif e_dn /= 0 then
                e_dn <= e_dn - 1;
            end if;
            e_dk <= '0';
            if e_dn /= 0 then
                e_dk <= s_sw(3);
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The film: the live picture (t13), grain, its print's colours (t15), what is left of its own colour
    ---------------------------------------------------------------------------
    f_a <= f_l(9 downto 3) & not s_x(0);

    p_film : process(clk)
        variable v_m : unsigned(2 downto 0);
        variable v_c  : unsigned(8 downto 0);
        variable v_h, v_q : unsigned(7 downto 0);
        variable v_s  : unsigned(8 downto 0);
        variable v_k  : signed(9 downto 0);
        variable v_r  : signed(5 downto 0);
        variable v_l  : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then
            s_rn <= s_rn(17 downto 0) & (s_rn(22 downto 18) xor s_rn(17 downto 13));
            case to_integer(s_lm) is                                            -- more of it in the light parts; none beyond white
                when 0 | 1 | 15 => v_m := "000";
                when 2 to 5     => v_m := "001";
                when 6 | 7      => v_m := "010";
                when 8 to 11    => v_m := "011";
                when others     => v_m := "100";
            end case;
            if s_sw(3) = '1' then                                               -- S10
                v_r := resize(signed(s_rn(4 downto 0)), 6) + s_fk;
            else
                v_r := resize(signed(s_rn(4 downto 2)), 6);
            end if;
            f_g  <= f_mul(v_r, v_m);
            v_l  := unsigned(signed(l_y) + resize(f_g, 10));
            if e_sc = '1' then v_l(9 downto 8) := (v_l(9) or v_l(8)) & (v_l(9) or not v_l(8)); end if;
            if e_dk = '1' then v_l(9 downto 7) := "000"; end if;
            f_l  <= v_l;                                                        -- t14
            if s_x(0) = '1' then f_cm <= l_v; else f_cm <= l_u; end if;
            v_c := unsigned((not f_cm(8)) & std_logic_vector(f_cm(7 downto 0)));   -- with its zero at 256, that is at 32 a quarter
            v_h := (others => '0');
            if s_sat(3) = '1' then v_h := v_c(8 downto 1);
            elsif s_sat(2) = '1' then v_h := '0' & v_c(8 downto 2); end if;
            v_q := (others => s_sat(0));
            if (s_sat(1) or s_sat(0)) = '1' then v_q(4 downto 0) := v_c(8 downto 4) xor (4 downto 0 => s_sat(0)); end if;
            v_s := (v_h & '1') + (v_q & s_sat(0));
            f_cs <= signed((v_s(8 downto 5) + s_sz) & v_s(4 downto 1));         -- t15
            v_k  := (resize(f_cs, 9) & '0') + resize(signed(f_q(7 downto 0)), 10);   -- t16 (the table's tint is in half steps)
            if v_k(9) = '0' and (v_k(8) = '1' or v_k(7 downto 5) = "111") then
                f_c <= to_signed(223, 9);
            elsif v_k(9) = '1' and (v_k(8) = '0' or v_k(7 downto 5) = "000") then
                f_c <= to_signed(-224, 9);
            else
                f_c <= v_k(8 downto 0);
            end if;
            f_y  <= unsigned(f_q(15 downto 8));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The blister's skin: height from t4 on, the lamp's spot (two groups of four later than the height: it is out at t12), colour at t16
    ---------------------------------------------------------------------------
    p_skin : process(clk)
        variable v_s : unsigned(7 downto 0);
    begin
        if rising_edge(clk) then
            if n_e = '1' then
                if n_c(1 downto 0) = "11" then
                    b_s1 <= unsigned(b_ss(5 downto 0));
                end if;
                if n_c(1 downto 0) = "01" then
                    v_s  := ('0' & b_s1 & '0') + unsigned(b_ss(5 downto 0));
                    b_sn <= v_s(7 downto 2);
                    b_sm <= b_sn;
                    b_sw <= f_s(b_sm) - f_s(b_so);
                    b_so <= b_sm;
                end if;
                b_sa <= b_sa + b_sw;
                b_hd <= b_hd(39 downto 0) & std_logic_vector(b_ha(11 downto 7));
                if n_ld = '1' then
                    b_sw <= (others => '0');
                    b_so <= (others => '0');
                    b_sa <= (others => '0');
                end if;
            end if;
            b_sd <= unsigned(b_sa(7 downto 1));
            b_a  <= (("0" & unsigned(b_hd(44 downto 40)) & "0") + b_sd) & s_x(0);                                   -- t14
            b_y  <= unsigned(b_q(15 downto 8));
            b_c  <= signed(b_q(7 downto 0));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Film x its share + blister x its share + the rest (t17, t18). Two products for the light, two for the colours by turns
    ---------------------------------------------------------------------------
    p_mix : process(clk)
        variable v_s : unsigned(3 downto 0);
        variable v_y, v_c : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            -- t16: a blister is darker where the film is
            v_s := unsigned(h_q0(15 downto 12));
            if f_q(15 downto 13) = "000" then
                v_s := '0' & v_s(3 downto 1);
            elsif f_q(15) = '0' and f_q(14 downto 13) /= "11" then
                v_s := v_s - ("00" & v_s(3 downto 2));
            end if;
            h_sb <= v_s;
            h_sf <= unsigned(h_q0(11 downto 8));
            h_ry <= unsigned(h_q1(15 downto 8));
            if s_x(0) = '1' then h_rc <= unsigned(h_q0(7 downto 0)); else h_rc <= unsigned(h_q1(7 downto 0)); end if;
            -- t17
            p_ya <= f_mul(f_s(f_y), h_sf);
            p_yb <= resize(f_mul(f_s(b_y), h_sb), 14) + signed("00" & h_ry & "0000");
            p_ca <= f_mul(f_c, h_sf);
            p_cb <= resize(f_mul(b_c, h_sb), 13) + shift_left(resize(signed(h_rc), 13), 4);
            -- t18
            v_y  := resize(p_ya, 14) + p_yb;
            p_y1 <= unsigned(v_y(12 downto 2));
            v_c  := resize(p_ca, 14) + (p_cb & '0');
            p_c1 <= v_c(12 downto 3);
            -- t19
            p_y2 <= p_y1(9 downto 0) or (9 downto 0 => p_y1(10));               -- (not beyond white)
            p_c2 <= p_c1;
            -- C_E: Cb on even pixels, Cr on odd ones
            s_ey <= p_y2;
            if s_x(0) = '0' then
                s_eu <= p_c2;
            else
                s_ev <= p_c2;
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
