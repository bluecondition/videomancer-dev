-- Copyright (C) 2026 czartroniks
-- SPDX-License-Identifier: GPL-3.0-only
--
-- Program Name:        Signwriter
-- Author:              czartroniks
--
-- A word of up to five signs as a neon sign in a window; the live picture is the street behind it. The slider is the current: dark glass,
-- letters that catch one by one, a steady sign, too much.
--
--   p_tid     timing class from the timing ID
--   p_gavid   generated avid (parity-locked start, fixed-width end); g_go = pixel 0 is at t3, g_avid = t4
--   p_in      input latch (U / V swapped here: inside, U is Cb and V is Cr), source, field start s_fld, counters
--   p_osc     the built-in picture for S11 = Osc: three smooth travelling waves, clipped into soft coloured lights
--   p_rlv     a ring in block RAM carries picture, avid and syncs to the engine's last stages
--   p_cam     K6: the picture fades to a dark wall
--   p_cpu     a tiny processor. Once a field: time, knobs, the word and its size, the current in every tube. Between the lines: the row of
--             the signs and its weights, the frame's distance, how far the light reaches, fittings, the water; and the light of the sign as
--             a row of columns, a step a line. Its program is in this file, in the lines that start with "--|"; the table r_pm below them
--             is made from those lines
--   p_walk    the walk along the word: which cell of which sign, and how far into it
--   p_get     three cells of a column of the sign, put together down the screen: the field and its slope down
--   p_across  the same across the line, a quadratic spline: the field and its slope at every pixel
--   p_dist    distance from the tube's middle line = (field - 1/2) / slope, in quarters of a unit
--   p_frm     the frame: a rectangle with round corners, distance by a table of roots
--   p_mrk     from the distances: glass, edges, ties, black ends, rails, chains, cable
--   p_col     60 columns: the sign's light on what is behind it; in the wet street the picture above, upside down (r_mi)
--   p_lit     table over distance -> white core and coloured glow, x the current of that tube
--   p_scn     the live picture x that light, darkened by glass and fittings
--   p_sum     everything added, then a soft shoulder: light and colour x (1 - exp(-1.3 m)) / m, m = the strongest of R, G, B
--   p_out     light to luma (white 767), [1 2 1] on Y, U and V, blanking gate, U / V swapped back
--
-- Lengths are in units: pixels of the 1080-line picture. Across, x counts halves of them (a pixel is 2, 3 or 4), down y sixteenths.
--
-- The signs: 31 fields of 16 x 24 cells of 4 bits, read as a quadratic B-spline. The tube runs where the field is 7 1/2, so a letter is drawn
-- by its outline. The numbers are fitted so that this line lies on the drawn outline and the slope across it is even.
--
-- "tN" = a register that holds a pixel N clocks after data_in carried it; the number behind most names here is that N.
--
--   t5  s_x = the pixel's number
--   t23 p_pos, cell and place in it                    t28 f_x, from the middle of the screen
--   t25 three columns of cells                         t30 the frame's distance beyond its corner, across
--   t29 slope across    t31 the field                  t34 square of the distance from the corner
--   t33 |field - 7 1/2|   t35 one over the slope       t36 root
--   t37 d_d4, the distance; f_q37 the frame's; l_y, l_u, l_v (C_P) the live picture
--   t38 addresses of the tables, marks                 t39 the picture darkened by glass and fittings
--   t40 white and colour of both tubes                 t42 x current; the picture x light
--   t43 the sum          t48 one over the shoulder     t51 / t52 (C_E) s_eu, s_ev / s_ey         t56 data_out

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

library work;
use work.video_timing_pkg.all;
use work.video_stream_pkg.all;
use work.core_pkg.all;
use work.all;

architecture signwriter of program_top is

    constant C_P   : natural := 37;            -- the stage of l_y, l_u, l_v
    constant C_E   : natural := 52;            -- the engine's last stage
    constant C_LAT : natural := C_E + 4;       -- data_in -> data_out, must be a multiple of 4 (TOML: processing_delay_clks)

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

    -- the size of a number, one short below zero
    function f_ab(a : signed) return unsigned is
        variable v : signed(a'length - 1 downto 0);
    begin
        v := a;
        if v(v'high) = '1' then
            v := not v;
        end if;
        return unsigned(v(v'high - 1 downto 0));
    end function;

    ---------------------------------------------------------------------------
    -- Memories
    ---------------------------------------------------------------------------
    type t_r32  is array (0 to 255)  of std_logic_vector(31 downto 0);
    type t_r8   is array (0 to 511)  of std_logic_vector(7 downto 0);
    type t_r2k  is array (0 to 2047) of std_logic_vector(7 downto 0);
    type t_r16  is array (0 to 255)  of std_logic_vector(15 downto 0);
    type t_l128 is array (0 to 127)  of std_logic_vector(15 downto 0);
    type t_gl   is array (0 to 4095) of std_logic_vector(3 downto 0);
    constant C_PMA : natural := 10;                                                      -- the processor's memory: 2 ** C_PMA words
    type t_pm   is array (0 to 2 ** C_PMA - 1) of std_logic_vector(15 downto 0);

    signal r_lv  : t_r32 := (others => (others => '0'));    -- the live picture, avid and syncs
    signal r_bl  : t_r8  := (others => (others => '0'));    -- light of the sign: two halves of 3 x 64 columns; behind the first half the tubes' numbers
    signal r_mi  : t_r2k := (others => (others => '0'));    -- the picture above the wet street, 60 x 16 cells

    -- the signs: 24 rows of 16 cells, left to right
    type t_sg is array (0 to 30) of string(1 to 384);
    constant C_SG : t_sg := (
        -- <<< glyphs
        -- A
        string'("00000122221000000000298888920000000049FEEF94000000005AFFFFA5000000016BFFFFB6100000027CFEEFC7200000038DFFFFD8300000049EFAAFE94000" &
                "0005AFD55DFA50000016BFB56BFB61000027CFA44AFC72000038DE9449ED83010049FD8338DE9400005AFC7017CFA500016BFB5665CFB610027CFFDCCDFFC720" &
                "038DFFFFFFFFD830049EFAAAAAAFE94005AFC634436CFA5016BFB600006BFB6127CFA500005AFC7248FF94000049FF8429889200002988920022000000002200"),
        -- B
        string'("0012222222200000059888888886200005BFEEEEEEEC830005AFFFFEEFFFB61005AFFA788CFFD83005AFFA4127CFD83005AFFA5027CFD83005AFFA5027CFD830" &
                "05AFFA5027CFD83005AFFA4127CFD83005AFFA788CFFD72005AFFFFEEFFD830005AFFFFEEFFE950005AFFB798AFFF94005AFFA4116BFFA5005AFFA5005AFFA50" &
                "05AFFA5005AFFA5005AFFA5005AFFA5005AFFA4116BFFA5005AFFB798AFFFA5005AFFFFEEFFFD83005BFEEEEEEEC940005988888888630000012222222200000"),
        -- C
        string'("000001222210000000015788887510000027BDEEEEDB7200017BFFFFFFFFB710049EFFC99CFFE94005AFFC7337CFFA5005AFFA5005AFFA5005AFFA5005AFFA50" &
                "05AFFA5005A99A5005AFFA500023320005AFFA500000000005AFFA500000000005AFFA500000000005AFFA500000000005AFFA500023320005AFFA5005A99A50" &
                "05AFFA5005AFFA5005AFFA5005AFFA5005AFFC7337CFFA50049EFFC99CFFE940017BFFFFFFFFB7100027BDEEEEDB720000015788887510000000012222100000"),
        -- D
        string'("0012222222100000059888888875000005BFEEEEEEDA720005AFFFFFFFFFB61005AFFB899DFFE94005AFFA4237CFFA5005AFFA5005AFFA5005AFFA5005AFFA50" &
                "05AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA50" &
                "05AFFA5005AFFA5005AFFA5005AFFA5005AFFA4237CFFA5005AFFB899DFFE94005AFFFFFFFFFB61005BFEEEEEEDA620005988888887410000012222222100000"),
        -- E
        string'("00122222222221000398888888888930049FEEEEEEEEF940049EFFFFFFFFF940049EFD8999999A40049EFB5233333200049EFB6000000000049EFB6101010000" &
                "049EFB6100000000049EFB5122220000049EFC7888889300049EFFFEEEEF9400049EFFFEEEEF9400049EFC7888889300049EFB5122220000049EFB6100000000" &
                "049EFB6101010000049EFB6000000000049EFB5233333200049EFD8999999A40049EFFFFFFFFF940049FEEEEEEEEF94003988888888889300002222222222000"),
        -- F
        string'("00022222222221000198888888888930048FEEEEEEEEF940038DFFFFFFFFF940038DFE8999999A40038DFC6233333200038DFC7200000000038DFC7201000000" &
                "038DFC7200000000038DFC7100000000038DFC6455555100038DFFBBBBBCA400038DFFFFFFFF8400038DFFDCCCCDA400038DFD6566667200038DFC7100000000" &
                "038DFC7200000000038DFC7200000000038DFC7200000000038DFC7200000000038DFC7200000000048FEE730000000001988980000000000002220000000000"),
        -- G
        string'("000001222210000000015788887510000027BDEEEEDB7200017BFFFFFFFFB710049EFFC99CFFE94005AFFC7337DFFA5005AFFA50059FFA5005AFFA5005BEEB50" &
                "05AFFA500487784005AFFA500001100005AFFA502333320005AFFA529A999A5005AFFA538EFFFA5005AFFA539EFFFA5005AFFA5086AFFA5005AFFA5004AFFA50" &
                "05AFFA5005AFFA5005AFFA5005AFFA5005AFFC7337CFFA50049EFFC99CFFE940017BFFFFFFFFB7100027BDEEEEDB720000015788887510000000012222100000"),
        -- H
        string'("0012210000122100059889500598895005BFFB5005BFFB5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA50" &
                "05AFFA5005AFFA5005AFFA4114AFFA5005AFFA7887AFFA5005AFFFFEEFFFFA5005AFFFFEEFFFFA5005AFFA6886AFFA5005AFFA4114AFFA5005AFFA5005AFFA50" &
                "05AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005BFFB5005BFFB5005988950059889500012210000122100"),
        -- I
        string'("00000012210000000000069889600000000016CFFC610000000016BFFB610000000016BFFB610000000016BFFB610000000016BFFB610000000016BFFB610000" &
                "000016BFFB610000000016BFFB610000000016BFFB610000000016BFFB610000000016BFFB610000000016BFFB610000000016BFFB610000000016BFFB610000" &
                "000016BFFB610000000016BFFB610000000016BFFB610000000016BFFB610000000016BFFB610000000016CFFC61000000000698896000000000001221000000"),
        -- J
        string'("000000000022200000000000089889100000000027DEF8400000000027CFD8300000000027CFD8300000000027CFD8300000000027CFD8300000000027CFD830" &
                "0000000027CFD8300000000027CFD8300000000027CFD8300000000027CFD8300000000027CFD8300000000027CFD8300023320027CFD83005A99A5027CFD830" &
                "05AFFA5027CFD83005AFFA5017BFD83005AFFC6248EFD830049EFFC99EFFC720027CFFFFFFFFA5000037BEEEEEDA610000025788887410000000022222100000"),
        -- K
        string'("00122100012221000598895018888A5005BFFB5049FEFA4005AFFA506BFFC72005AFFA538DFFA50005AFEA44AFFD830005AFEA47CFFB610005AFEA39EFE94000" &
                "05AFFDBCFFC7200005AFEFFFEFA5000005AFFFFEFD83000005AFFFFFFA60000005AFFFFFFC72000005AFFFFFFE94000005AFFFFFFFB6100005AFFB6AFFD83000" &
                "05AFEA38DFFA500005AFEA45BFFC720005AFEA449EFE940005AFFA517CFFB61005AFFA505AFFD83005BFFB5038EEFB510598895007988A600012210000222100"),
        -- L
        string'("00022200000000000089889100000000027DEF8400000000027CFD8300000000027CFD8300000000027CFD8300000000027CFD8300000000027CFD8300000000" &
                "027CFD8300000000027CFD8300000000027CFD8300000000027CFD8300000000027CFD8300000000027CFD8300000000027CFD8300000000027CFD8300000000" &
                "027CFD8301000000027CFD8300000000027CFD7233333200027CFF9999999A40027CFFFFFFFFF940027DFEEEEEEEF94000898888888889300002222222222000"),
        -- M
        string'("0022200000022200198897000079889148FEE830038EEF8438DFFA5005AFFD8338DFFC7227CFFD8338DFFE9449EFFD8338DFEFB55CFEFD8338DFFFF78EFFFD83" &
                "38DFFFFFFFFFFD8338DFFFFFFFFFFD8338DFFFFFFFFFFD8338DFEFFFFFFFFD8338DFFFFFFFFFFD8338DFDBCFFDAEFD8338DFA39EF84AFD8338DEA46DC74BED83" &
                "38DFA45BB45AFD8338DFA515415AFD8338DFA500005AFD8338DFA500005AFD8338DFA500005AFD8348FFB500005BFF8419889500005988910022100000012200"),
        -- N
        string'("0022210000122200069889400398896016CFFB61049FFC6116BFFD83049EFB6116BFEFA5049EFB6116BFEFC7149EFB6116BFEFE9449EFB6116BFFEFB639EFB61" &
                "16BFEFFD839DFB6116BFFEFEA38EFB6116BFEFEFDACFFB6116BFFEFEFFFEFB6116BFEFFFEFEFFB6116BFFCADFEFEFB6116BFE83AEFEFFB6116BFD938DFFEFB61" &
                "16BFD936BFEFFB6116BFE9349EFEFB6116BFE9417CFEFB6116BFE9405AFEFB6116BFE94038DFFB6116CFF94016BFFC6106988930049889600012210000122100"),
        -- O
        string'("000001222210000000015788887510000027BDEEEEDB7200017BFFFFFFFFB710049EFFC99CFFE94005AFFC7337CFFA5005AFFA5005AFFA5005AFFA5005AFFA50" &
                "05AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA50" &
                "05AFFA5005AFFA5005AFFA5005AFFA5005AFFC7337CFFA50049EFFC99CFFE940017BFFFFFFFFB7100027BDEEEEDB720000015788887510000000012222100000"),
        -- P
        string'("00122222222000000398888888863000049FEEEEEEEC8400049EFFFFEFFFD830049EFD899BFFFA50049EFB5226BFFA50049EFB6005AFFA50049EFB6105AFFA50" &
                "049EFB6105AFFA50049EFB6005AFFA50049EFB5226BFFA50049EFD899BFFFA50049EFFFFFFFFD830049EFFFEEEEC8400049EFC7888863000049EFB5122200000" &
                "049EFB6100000000049EFB6100000000049EFB6100000000049EFB6100000000049EFB6100000000049FFC610000000003988960000000000012210000000000"),
        -- Q
        string'("000001222210000000015788887510000027BDEEEEDB7200017BFFFFFFFFB710049EFFC99CFFE94005AFFC7337CFFA5005AFFA5005AFFA5005AFFA5005AFFA50" &
                "05AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5015AFFA50" &
                "05AFFA5039EFFA5005AFFA517BFEFA5005AFFC739FFFFA50049EFFC9DFEFE940017BFFFFFFFFFD720027BDEEEEEAEFB600015788887597950000012222102210"),
        -- R
        string'("0012222222200000059888888886200005BFEEEEEEEC830105AFFFFFFFFFC72005AFFB899CFFE94005AFFA4327CFE94005AFFA5006BFE94005AFFA5016BFE940" &
                "05AFFA5006BFE94005AFFA4327CFE94005AFFB899CFFE94005AFFFFFFFFFC72005AFFFFFFFFB830105AFFA77DFD7200005AFEA35BFFB600005AFFA549EFC7200" &
                "05AFFA528CFE940105AFFA506BFFA50005AFFA5059FFB71005AFFA5038DFD83005AFFA5017BFF95005BFFB5005AFFC6205988950039889700012210000122100"),
        -- S
        string'("0000001221000000000035788753000000159CDEEDC95100005AEFFFFFFEA500038DFFC99CFFD83005AFFB5335BFFA5005AFFA50059FFA5005AFFA4005BEEB50" &
                "05AFFB7404877840038DFFE8500110000049CFFE9610000000037BFFFA720000000027AFFFB7300000000169EFFC9400000110058EFFD8300487784047BFFA50" &
                "05BEEB5004AFFA5005AFFA5005AFFA5005AFFB6336BFFA50038DFFC99CFFD830005AEFFFFFFEA50000159CDEEDC9510000003578875300000000001221000000"),
        -- T
        string'("0022222222222200089888888888898037DFEEEEEEEEFD7327DFEFFFFFFEFD7218A9A8BFFB8A9A81013324AFFA423310000005AFFA500000000005AFFA500000" &
                "000005AFFA500000000005AFFA500000000005AFFA500000000005AFFA500000000005AFFA500000000005AFFA500000000005AFFA500000000005AFFA500000" &
                "000005AFFA500000000005AFFA500000000005AFFA500000000005AFFA500000000005AFFA500000000005BFFB50000000000598895000000000001221000000"),
        -- U
        string'("0012210000122100059889500598895005BFFB5005BFFB5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA50" &
                "05AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA5005AFFA50" &
                "05AFFA5005AFFA5005AFFA5005AFFA5005AFFC7337CFFA50049EFFC99CFFE940017BFFFFFFFFB7100027BDEEEEDB720000015788887510000000012222100000"),
        -- V
        string'("0022200000022200298898100189889248FEE830038EEF8427CFE940049EFC7216BFFA5005AFFB6105AFFB6116BFFA50049EFC7227CFE940038DFD8338DFD830" &
                "027CFE9449EFC720016BFEA44AFFB610005AFFB56BFFA5000049EFD55DFE94000038DFFBBFFD83010027CFFFFFFC72000016BFFFFFFB61000005AFFFFFFA5000" &
                "00049EFFFFE9400000038DFFFFD8300000027CFFFFC7200000016BFFFFB6100000005AFFFFA50000000049FEEF94000000002988889200000000002222000000"),
        -- W
        string'("00321000000122002988A500005A899238FFA500015BFE8338DFA500005AFD8338DFA500005AFD8338DFA500005AFD8338DFA515515AFD8338DFA45BB55AFD83" &
                "38DEB47DD74BED8338DFA49FF94AFD8338DFEBDFFDBEFD8338DFFFFFFFFFFD8338DFFFFFFFFFFD8338DFFFFFFFFFFD8338DFFFFFFFFFFD8338DFFFFFFFFFFD83" &
                "38DFFFE77EFFFD8338DFEFB55CFEFD8338DFFE9449EFFD8338DFFC7227CFFD8338DFFA5005AFFD8348FEE830038EEF8419889700007988910022200000022200"),
        -- X
        string'("0022210000122200089889400498898026CFFB6116BFFC62049EFD8238DFE940027CFFA55AFFC720005AFFD55DFFA5000038DFFBBFFD83000016BFFFFFFB6100" &
                "00049EFFFFE9400000027CFFFFC7200000005AFFFFA50000000038DFFD730000000038DFFC82000000005AFFFFA5000000027CFFFFC7200000049EFFFFE94000" &
                "0016BFFFFFFB61000038DFFBBFFD8300005AFFD55DFFA500027CFFA55AFFC720049EFD8238DFE94026CFFB6116BFFC6208988940049889800012210000122100"),
        -- Y
        string'("0022210000122200299889200298899137EEFA5005AFFD7305AFFC7227CFFA50038DFE9449EFD830016BFFC55CFFB6100049EFE78EFE94010027CFFFFFFC7200" &
                "0005AFFFFFFA500000038DFFFFD8300000016BFFFFB61000000049EFFE940000000027CFFC720000000005AFFA500000000005AFFA500000000005AFFA500000" &
                "000005AFFA500000000005AFFA500000000005AFFA500000000005AFFA500000000005AFFA500000000005BFFB50000000000598895000000000001221000000"),
        -- Z
        string'("0012222222222100069888888888896016CFEEEEEEEEFC6116BFFFFFFFFFFB6106B999998AFEFB610123333338EFFA60000000017DFFC71000000005AEFE9400" &
                "00000038DFFB61000000016BFFD830000000049EFFA50000000027CFFC72000000005AFFE940000000038DFFB61000000016BFFD830000000049EFFA50000000" &
                "017CFFC72010000006AFFF940000000016BFFA423333321016BFFC8999999B6016BFFFFFFFFFFB6116CFEEEEEEEEFC6106988888888889600012222222222100"),
        -- !
        string'("00000012210000000000069889600000000016CFFC610000000016BFFB610000000016BFFB610000000016BFFB610000000016BFFB610000000016BFFB610000" &
                "000016BFFB610000000016BFFB610000000016BFFB610000000016BFFB610000000016BFFB610000000016BFFB610000000016CFFC610000000007A99A700000" &
                "000001333310000000001000000100000000016666200000000016BDCC610000000016BFFB610000000016CFFC61000000000488884000000000001221000000"),
        -- ?
        string'("0000001221000000000035788753000000058CDEEDC850000059EFFFFFFE9500038DFFC99CFFD83005AFFB6336BFFA5005AFFA5005AFFA5005BFFB5105AFFA50" &
                "0598895006BFF9500012210269FFD83000000016BFFFA5000000016AFFEA6100000005AFFFA51000000005AFFA510000000005AFFA500000000005A99A500000" &
                "000000233200000000000000000000000000026666100000000016CCDB610000000016BFFB610000000016CFFC61000000000488884000000000001221000000"),
        -- &
        string'("0000002221000000000046888641000000169DDFEDA62000006AFFFCEFFB6100048EFD878BFE940005AFE83017CFA50005AFFB8277EFA500048EFFB8DFFE9400" &
                "006AFFFFFFFB61001016BFFEFCA6200001049EFFFA41000000006AFFA610000000148EFFD8256400015ADFFFFA6BDA40049EFFEFFFEFFA5027CFF95BFEFFC720" &
                "38DFB639DFFFA50049EFA506BFFB610038DFC7138EFC720016BFFB88DFEFA500038DFFEFFFFFD8300048BDEED9BFFD7300025788738889910000012200222200"),
        -- heart
        string'("0000000000000000000000000000000000003200003300000027985106897200017BFEA45AFFB710059FFFE66EFFF95016BFEFFDDFFFFB6127CFFFFFFFFFFC72" &
                "27CFFFFFFFFFFC7216BFFFFFFFFFFB6105AFFFFFFFFFFA50038DFFFFFFFFD830005AFFFFFFFFA5000027CFFFFFFC720000038DFFFFD83000000059FFFE940000" &
                "000006AFFA5000000000027CC72000000000003AA300000000000005500000000000000000000000000000000000000000000000000000000000000000000000"),
        -- star
        string'("00000000000000000000000000000000000000000000000000000018800000000000002A930000000000005AA50000000001026CC62010000000038DD8200000" &
                "0234559FF955422039BABCDFFDCBAB9205AFFFFFFFFFFA50006AFFFFFFFFA6000027CFFFFFFC720000037CFFFFC7300000006BFEFFB6000000027CFFFFC72000" &
                "00038DFDDFD8300000049FD77DF840000004AC7337CA40000016C620026C51000003510000153000000000000000000000000000000000000000000000000000")
        -- >>>
    );
    -- a third of them: rows 8 k .. 8 k + 7
    function f_gl(k : natural) return t_gl is
        variable r : t_gl := (others => (others => '0'));
        variable c : character;
        variable n : natural;
    begin
        for g in 0 to 30 loop
            for i in 0 to 127 loop
                c := C_SG(g)(k * 128 + i + 1);
                if c >= 'A' then
                    n := character'pos(c) - 55;
                else
                    n := character'pos(c) - 48;
                end if;
                r(g * 128 + i) := std_logic_vector(to_unsigned(n, 4));
            end loop;
        end loop;
        return r;
    end function;
    signal r_g0  : t_gl  := f_gl(0);
    signal r_g1  : t_gl  := f_gl(1);
    signal r_g2  : t_gl  := f_gl(2);

    -- white (6 bits) and colour (10) of a lit tube by distance: 128 outside its line, 128 inside. Quarters of a unit up to 16, then units (letters) or two (frame)
    signal r_tl  : t_r16 := (
        -- <<< letters
        x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E819", x"E425", x"DC39", x"D452",
        x"CC71", x"C094", x"B8BB", x"A8E6", x"9D13", x"8D43", x"8173", x"71A4", x"65D5", x"5605", x"4A34", x"3A60", x"2E80", x"2280", x"1A80", x"0E60",
        x"062B", x"01F6", x"01C2", x"0180", x"0139", x"0113", x"0104", x"00F7", x"00EA", x"00DE", x"00D3", x"00C8", x"00BE", x"00B5", x"00AC", x"00A3",
        x"009B", x"0094", x"008D", x"0086", x"007F", x"0079", x"0074", x"006E", x"0069", x"0064", x"0060", x"005B", x"0057", x"0053", x"0050", x"004C",
        x"0049", x"0034", x"0026", x"001D", x"0016", x"0011", x"000D", x"000A", x"0008", x"0006", x"0005", x"0004", x"0003", x"0002", x"0002", x"0001",
        x"0001", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"0265", x"0259", x"0241", x"0220", x"01F6", x"01C6", x"0193", x"015E", x"012A", x"00F9", x"00CC", x"00A4", x"0081", x"0063", x"004B", x"0038",
        x"0028", x"001D", x"0014", x"000E", x"0009", x"0006", x"0003", x"0002", x"0001", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E819", x"E425", x"DC39", x"D452",
        x"CC71", x"C094", x"B8BB", x"A8E6", x"9D13", x"8D43", x"8173", x"71A4", x"65D5", x"5605", x"4A34", x"3A60", x"2E80", x"2280", x"1A81", x"0E61",
        x"062D", x"01F8", x"01C3", x"0182", x"013C", x"0116", x"0108", x"00FB", x"00EF", x"00E3", x"00D9", x"00CF", x"00C5", x"00BC", x"00B4", x"00AC",
        x"00A5", x"009E", x"0097", x"0091", x"008C", x"0086", x"0081", x"007D", x"0078", x"0074", x"0071", x"006D", x"006A", x"0067", x"0064", x"0061",
        x"005F", x"0050", x"0048", x"0044", x"0040", x"003D", x"0039", x"0036", x"0034", x"0032", x"0031", x"002F", x"002E", x"002E", x"002D", x"002D",
        x"002C", x"002C", x"002C", x"002C", x"002C", x"002C", x"002C", x"002C", x"002C", x"002C", x"002C", x"002C", x"002C", x"002C", x"002C", x"002C",
        x"0265", x"0259", x"0241", x"0220", x"01F6", x"01C7", x"0196", x"0164", x"0134", x"0107", x"00DE", x"00BB", x"009D", x"0084", x"0070", x"0061",
        x"0055", x"004D", x"0046", x"0041", x"003C", x"0039", x"0037", x"0035", x"0034", x"0034", x"0033", x"0033", x"0033", x"0033", x"0033", x"0033"
        -- >>>
    );
    signal r_tf  : t_r16 := (
        -- <<< frame
        x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E81A", x"E02C", x"D846", x"D06A", x"C094", x"B4C4",
        x"A4F9", x"9532", x"816C", x"71A8", x"61E3", x"4E1D", x"3E53", x"2E80", x"2280", x"1664", x"0A35", x"0606", x"01D7", x"01B9", x"0181", x"0165",
        x"015D", x"0156", x"014E", x"0147", x"0140", x"0139", x"0133", x"012C", x"0126", x"0120", x"011A", x"0114", x"010E", x"0109", x"0103", x"00FE",
        x"00F9", x"00F4", x"00EF", x"00EA", x"00E6", x"00E1", x"00DD", x"00D8", x"00D4", x"00D0", x"00CC", x"00C8", x"00C4", x"00C1", x"00BD", x"00B9",
        x"00B6", x"009D", x"0089", x"0078", x"006A", x"005E", x"0054", x"004C", x"0045", x"003F", x"003A", x"0035", x"0031", x"002E", x"002A", x"0028",
        x"0025", x"0023", x"0021", x"001F", x"001D", x"001C", x"001A", x"0019", x"0018", x"0016", x"0015", x"0014", x"0012", x"0011", x"0010", x"000F",
        x"000E", x"000D", x"000C", x"000B", x"000A", x"0009", x"0008", x"0007", x"0007", x"0006", x"0005", x"0005", x"0004", x"0004", x"0003", x"0003",
        x"0002", x"0002", x"0002", x"0001", x"0001", x"0001", x"0001", x"0001", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E814", x"E81A", x"E02C", x"D846", x"D06A", x"C094", x"B4C4",
        x"A4F9", x"9532", x"816C", x"71A8", x"61E3", x"4E1D", x"3E53", x"2E80", x"2280", x"1664", x"0A35", x"0606", x"01D7", x"01B9", x"0181", x"0165",
        x"015D", x"0156", x"014E", x"0147", x"0140", x"0139", x"0133", x"012C", x"0126", x"0120", x"011A", x"0114", x"010E", x"0109", x"0103", x"00FE",
        x"00F9", x"00F4", x"00EF", x"00EA", x"00E6", x"00E1", x"00DD", x"00D8", x"00D4", x"00D0", x"00CC", x"00C8", x"00C4", x"00C1", x"00BD", x"00B9",
        x"00B6", x"009D", x"0089", x"0078", x"006A", x"005E", x"0052", x"0048", x"003F", x"0037", x"002F", x"0029", x"0023", x"001E", x"0019", x"0014",
        x"0011", x"000D", x"000B", x"0008", x"0006", x"0004", x"0003", x"0002", x"0001", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000", x"0000",
        x"017F", x"017B", x"0173", x"0166", x"0156", x"0143", x"012E", x"0116", x"00FE", x"00E5", x"00CD", x"00B4", x"009D", x"0088", x"0073", x"0061",
        x"0051", x"0043", x"0036", x"002C", x"0023", x"001B", x"0015", x"000F", x"000A", x"0006", x"0003", x"0002", x"0001", x"0000", x"0000", x"0000"
        -- >>>
    );
    -- square of the distance from the corner's middle -> distance from the frame's line, in the same steps; bit 7 = inside
    signal r_rt  : t_r8 := (
        -- <<< root
        x"D9", x"D7", x"D6", x"D5", x"D5", x"D4", x"D3", x"D3", x"D2", x"D2", x"D1", x"D1", x"D1", x"D0", x"D0", x"CF", x"CF", x"CF", x"CE", x"CE", x"CE", x"CD", x"CD", x"CD",
        x"CD", x"CC", x"CC", x"CC", x"CB", x"CB", x"CB", x"CB", x"CA", x"CA", x"CA", x"CA", x"C9", x"C9", x"C9", x"C9", x"C9", x"C8", x"C8", x"C8", x"C8", x"C7", x"C7", x"C7",
        x"C7", x"C7", x"C6", x"C6", x"C6", x"C6", x"C6", x"C5", x"C5", x"C5", x"C5", x"C5", x"C5", x"C4", x"C4", x"C4", x"C4", x"C4", x"C3", x"C3", x"C3", x"C3", x"C3", x"C3",
        x"C2", x"C2", x"C2", x"C2", x"C2", x"C2", x"C1", x"C1", x"C1", x"C1", x"C1", x"C1", x"C1", x"C0", x"C0", x"C0", x"C0", x"C0", x"C0", x"C0", x"BE", x"BD", x"BC", x"BB",
        x"BA", x"B9", x"B7", x"B6", x"B5", x"B4", x"B3", x"B2", x"B1", x"B0", x"AE", x"AD", x"AC", x"AB", x"AA", x"A9", x"A8", x"A7", x"A6", x"A5", x"A4", x"A3", x"A2", x"A1",
        x"A0", x"9F", x"9E", x"9D", x"9C", x"9B", x"9A", x"99", x"98", x"97", x"96", x"95", x"94", x"93", x"92", x"91", x"90", x"8F", x"8E", x"8D", x"8C", x"8B", x"8A", x"89",
        x"88", x"87", x"86", x"85", x"84", x"83", x"82", x"81", x"81", x"00", x"01", x"02", x"03", x"04", x"05", x"06", x"07", x"08", x"08", x"09", x"0A", x"0B", x"0C", x"0D",
        x"0E", x"0F", x"0F", x"10", x"11", x"12", x"13", x"14", x"15", x"15", x"16", x"17", x"18", x"19", x"1A", x"1B", x"1B", x"1C", x"1D", x"1E", x"1F", x"1F", x"20", x"21",
        x"22", x"23", x"24", x"24", x"25", x"26", x"27", x"28", x"28", x"29", x"2A", x"2B", x"2C", x"2C", x"2D", x"2E", x"2F", x"30", x"30", x"31", x"32", x"33", x"33", x"34",
        x"35", x"36", x"36", x"37", x"38", x"39", x"3A", x"3A", x"3B", x"3C", x"3D", x"3D", x"3E", x"3F", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40", x"40",
        x"40", x"40", x"41", x"41", x"41", x"41", x"41", x"41", x"41", x"41", x"41", x"41", x"41", x"42", x"42", x"42", x"42", x"42", x"42", x"42", x"42", x"42", x"42", x"42",
        x"43", x"43", x"43", x"43", x"43", x"43", x"43", x"43", x"43", x"43", x"43", x"43", x"44", x"44", x"44", x"44", x"44", x"44", x"44", x"44", x"44", x"44", x"44", x"44",
        x"45", x"45", x"45", x"45", x"45", x"45", x"45", x"45", x"45", x"45", x"45", x"45", x"46", x"46", x"46", x"46", x"46", x"46", x"46", x"46", x"46", x"46", x"46", x"46",
        x"47", x"47", x"47", x"47", x"47", x"47", x"47", x"47", x"47", x"47", x"47", x"47", x"47", x"48", x"48", x"48", x"48", x"48", x"48", x"48", x"48", x"48", x"48", x"48",
        x"48", x"48", x"49", x"49", x"49", x"49", x"49", x"49", x"49", x"49", x"49", x"49", x"49", x"49", x"49", x"4A", x"4A", x"4A", x"4A", x"4A", x"4A", x"4A", x"4A", x"4A",
        x"4A", x"4A", x"4A", x"4A", x"4B", x"4B", x"4B", x"4B", x"4B", x"4B", x"4B", x"4B", x"4B", x"4B", x"4B", x"4B", x"4B", x"4B", x"4C", x"4C", x"4C", x"4C", x"4C", x"4C",
        x"D3", x"CD", x"C9", x"C5", x"C3", x"C0", x"B1", x"A0", x"90", x"81", x"0D", x"1B", x"28", x"35", x"40", x"41", x"42", x"44", x"45", x"46", x"48", x"49", x"4A", x"4B",
        x"4D", x"4E", x"4F", x"50", x"51", x"52", x"53", x"54", x"55", x"56", x"57", x"58", x"59", x"5A", x"5B", x"5C", x"5D", x"5D", x"5E", x"5F", x"60", x"61", x"62", x"62",
        x"63", x"64", x"65", x"66", x"66", x"67", x"68", x"69", x"6A", x"6A", x"6B", x"6C", x"6D", x"6D", x"6E", x"6F", x"6F", x"70", x"71", x"71", x"72", x"73", x"73", x"74",
        x"75", x"75", x"76", x"77", x"77", x"78", x"79", x"79", x"7A", x"7B", x"7B", x"7C", x"7D", x"7D", x"7E", x"7E", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F",
        x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F",
        x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F", x"7F"
        -- >>>
    );
    -- 128 distance / field, by the slope
    type t_rc is array (0 to 127) of natural range 0 to 127;
    constant C_RC : t_rc := (
        -- <<< recip
        99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99, 99,
        99, 99, 99, 99, 97, 95, 92, 90, 88, 85, 83, 81, 80, 78, 76, 75, 73, 72, 70, 69, 67, 66, 65, 64, 63, 61, 60, 59, 58, 57, 57, 56,
        55, 54, 53, 52, 52, 51, 50, 49, 49, 48, 47, 47, 46, 46, 45, 44, 44, 43, 43, 42, 42, 41, 41, 40, 40, 39, 39, 39, 38, 38, 37, 37,
        36, 36, 36, 35, 35, 35, 34, 34, 34, 33, 33, 33, 32, 32, 32, 32, 31, 31, 31, 30, 30, 30, 30, 29, 29, 29, 29, 28, 28, 28, 28, 28
        -- >>>
    );
    -- 256 (1 - exp(-1.3 m)) / m, and how much less at the next
    type t_sh is array (0 to 31) of std_logic_vector(15 downto 0);
    constant C_SH : t_sh := (
        -- <<< shoulder
        x"FF0F", x"F00E", x"E20D", x"D50C", x"C90B", x"BE0A", x"B409", x"AA09", x"A108", x"9908", x"9207", x"8B06", x"8406", x"7E06", x"7905", x"7305",
        x"6E05", x"6A04", x"6604", x"6204", x"5E04", x"5A03", x"5703", x"5403", x"5103", x"4E03", x"4C02", x"4902", x"4702", x"4502", x"4302", x"4102"
        -- >>>
    );

    ---------------------------------------------------------------------------
    -- The processor's program and numbers (17-bit accumulator a, 16-bit words, four clocks an instruction):
    --   ld m, add m, sub m, st m;  mul m: a = a x m / 65536;  shr n;  jmp, jn (a < 0), jp (a >= 0);  <name an input, >name an output;
    --   #n a number 0 .. 511;  name[x]: the address or-ed with x;  dx l: if x is not 0 jump to l, x = x - 1;
    --   @name: the address as a number, @op name: the whole instruction (the program writes some of its own)
    --
    -- <<< program
    --| .in  k1 0                 ; the six knobs, -, the slider: 0 .. 7
    --| .in  k2 1
    --| .in  k3 2
    --| .in  k4 3
    --| .in  k5 4
    --| .in  k6 5
    --| .in  p12 7
    --| .in  a 6                  ; the accumulator itself: "add <a" doubles it
    --| .in  s7 8                 ; < 0 = on
    --| .in  s9 9
    --| .in  cls 10               ; 2 x (0 = 1080 lines, 1 = 720, 2 = 576, 3 = 480) + 1 when interlaced
    --| .in  ft 11                ; sixtieths of a second in a field: 1 or 2
    --| .in  w 12                 ; 1 = wet street
    --| .in  af 13                ; the low nine bits of the accumulator x 64
    --| .in  x 14                 ; the index
    --| .out x 8 4
    --| .out ba 8 3               ; a place in the store of the light; bd: a number there (a / 64), then the next place
    --| .out bd 8 2
    --| .out gl 8 1               ; the next sign of the ring
    --| .out fg 8 0               ; bit 0: which half of the store is shown; 1 .. 3: light of the wall
    --| .out cam 7 4
    --| .out nc 7 3
    --| .out fc 7 2
    --| .out row 7 1              ; the layout, by x: 1 cells a pixel, 2 the cell at the first pixel (and the width's code), 3 half the frame
    --| .out m 7 0                ; signs to walk
    --| .out lr 6 2               ; waits until the word is over
    --| .out w0 6 1
    --| .out w2 6 0
    --| .out q2 5 4               ; waits until the line is over
    --| .out wx 5 3
    --| .out fl 5 2
    --| .out h 5 1
    --| .out m0 5 0
    --| .out m1 4 3
    --| .out mr 4 2
    --| .out ff 4 1
    --| .out oy 4 0
    --| start:  jmp  main
    --| .data
    --| v:      0
    --| wh:     0
    --| bl:     0
    --| bx:     0
    --| al:     0
    --| nc:     0
    --| fend:   0
    --| .align 8
    --| h:      21920, 8832, 3616, 4576, 14720, 32736, 0, 18016      ; K1 .. K6, -, P12 as held
    --| lt:     21, 8, 3, 4, 14                                      ; the signs
    --| t:      0
    --| u:      0
    --| p:      0                                                    ; the slider, gliding
    --| ph:     -32768, -20644, -8520, -29164, -17040, -21868        ; the letters and the frame: place in a look (-32768 .. 0), its random number, how much of the current is there
    --| f:      0                                                    ; the first sign that isn't blank, the last, how many between
    --| m:      5
    --| rd:     9000, -11000, 14000, -3000, 6000, 3000
    --| l:      4
    --| ep:     -12768                                               ; the letter that blows: place in the event, which one
    --| cu:     0, 0, 0, 0, 0, 0
    --| bw:     2
    --| rn:     12345                                                ; random
    --| is:     0, 0, 0, 0, 0, 0, 0, 0                               ; the current x gain, as it was when this bloom was begun
    --| hueY:   8866, 14018, 14061, 11458, 9696, 18750, 8192
    --| ne:     0
    --|         7627, 7627, 7627, 7627, 7627, 9204, 8192
    --| cn:     0
    --| hueU:   2111, -6369, -2773, 4720, 5561, -2129, 1024
    --| i:      0
    --|         -2376, -2376, -2376, -2376, -2376, 5795, 4800
    --| pw2:    0
    --| hueV:   7531, 4423, -7295, -6309, 2887, 1568, 2048
    --| pw:     0
    --|         8278, 8278, 8278, 8278, 8278, -3986, 2600
    --| hh:     0
    --| pa:     200, 208, 216, 224, 232, 192                         ; where a tube's numbers go
    --| bk:     0
    --| bst:    -1                                                   ; the bloom: the colour being worked out, 2 .. 0
    --| dyt:    4096, 8192, 6144, 6144, 7680, 15360, 9216, 18432     ; a line x 256 (16 a unit)
    --| pf:     0, 4096, 8192, 12288, 16384                          ; signs x 16 cells
    --| fp:     0
    --| dy:     0
    --| dy8:    0
    --| sa:     983, 19642, 655                                      ; smoothstep: from, range, 16384 / range
    --| bnew:   0
    --| sr:     12780, 13094, 12440
    --| bd:     0
    --| sm:     21004, 20501, 21578
    --| bv:     0
    --| need:   0
    --| od:     0
    --| lit:    0
    --| bj:     0
    --| awm:    600, 400, 300, 300                                   ; the sway in the water
    --| xo:     934, 934, 694, 694                                   ; from the first column's middle to the middle of the screen, less 10
    --| bf:     0
    --| dym:    0                                                    ; the wet street: a line x 1.75, the same in rows of the mirror's store
    --| dmr:    0
    --| rel:    0
    --| fc:     0                                                    ; time in sixtieths of a second
    --| cp:     -32768                                               ; the chase
    --| amp:    0
    --| glz:    0
    --| wdm:    0
    --| kh:     0
    --| k:      0
    --| j:      0                                                    ; a tube's current x what the slider's top adds to it
    --| kst:    0
    --| ks:     0                                                    ; (written over)
    --| rel0:   0
    --| wa:     0
    --| rw:     0, 0, 0, 0                                           ; the layout: a letter's width, then as >row
    --| rows:   390, 2689, -8036, 370
    --|         390, 2689, -5988, 760
    --|         390, 2689, -3940, 1150
    --|         375, 2796, -2292, 1480
    --|         300, 3495, -2867, 1480
    --|         390, 5377, -5512, 370
    --|         390, 5377, -3464, 760
    --|         390, 5377, -1416, 1150
    --|         295, 7109, -1803, 1160
    --|         236, 8886, -2254, 1160
    --| ytop:   2965, 1749                                           ; dry, wet: top of the signs less two cells, cells a line, middle, frame, reach at the top and what more with much current,
    --| kr:     22469, 28598
    --| cy:     8192, 5856
    --| fq:     4224, 3264
    --| h0:     1838, 4900
    --| h1:     18400, 21200
    --| yb:     11776, 8672                                          ; where it falls again, where the chains end, from there to the cable, the street
    --| ftop:   2912, 1536
    --| cab:    9888, 7968
    --| gy:     32767, 12320
    --|         -402, -1202, -1990, -2759, -3502, -4211, -4879, -5501, -6069, -6579, -7026, -7405
    --|         -7712, -7946, -8102, -8181, -8181, -8102, -7946, -7712, -7405, -7026, -6579, -6069
    --|         -5501, -4879, -4211, -3502, -2759, -1990, -1202, -402
    --| sine:   402, 1202, 1990, 2759, 3502, 4211, 4879, 5501, 6069, 6579, 7026, 7405
    --|         7712, 7946, 8102, 8181, 8181, 8102, 7946, 7712, 7405, 7026, 6579, 6069
    --|         5501, 4879, 4211, 3502, 2759, 1990, 1202, 402
    --| chain:  8208, 38160, 42768, 46864, 42512, 29712, 0, 12304, 12304, 12304, 12304, 12304
    --|         12304
    --| cable:  65280, 65280, 65056, 64800, 60448, 56096, 51488, 47136, 38432, 33824, 24608, 16416
    --|         0
    --| .align 8
    --| lim:    6423, 4468, 4457, 5265, 6000, 3492, 0, 0
    --|         7179, 7179, 7179, 7179, 7179, 6244, 0, 0
    --| fw:     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    --|         0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
    --|         0, 0, 0, 0, 0, 0, 0, 0
    --| stfw:   @st fw
    --| aw:     0
    --| daw:    0
    --| p1:     0
    --| p2:     0
    --| d1:     0
    --| d2:     0
    --| ys:     0
    --| ym:     0
    --| ymg:    0
    --| mrg:    0
    --| mr:     0
    --| rpv:    0
    --| w0v:    0
    --| w2v:    0
    --| q2v:    0
    --| flo:    0
    --| wxv:    0
    --| hq:     0
    --| mrv:    0
    --| m0v:    0
    --| m1v:    0
    --| fv:     0
    --| c874:   874, 1748
    --| mone:   -1
    --| cneg:   16#8000#
    --| c7fff:  16#7FFF#
    --| crn:    13849
    --| c832:   832
    --| cm640:  -640
    --| c1700:  1700
    --| c1664:  1664
    --| c2221:  2221
    --| c3277:  3277
    --| c5577:  5577
    --| c3616:  3616
    --| c4080:  4080
    --| c4480:  4480
    --| c7936:  7936
    --| c9175:  9175
    --| c9830:  9830
    --| c12288: 12288
    --| c12480: 12480
    --| c12800: 12800
    --| c13312: 13312
    --| c14336: 14336
    --| c14746: 14746
    --| c15728: 15728
    --| c16320: 16320
    --| c16383: 16383
    --| c17972: 17972
    --| c19120: 19120
    --| c21350: 21350
    --| c22000: 22000
    --| c22938: 22938
    --| c24576: 24576
    --| c25400: 25400
    --| c28000: 28000
    --| c30840: 30840
    --| c31130: 31130
    --| cm20276: -20276
    --| cm19968: -19968
    --| cm24576: -24576
    --| cm18200: -18200
    --| cm29000: -29000
    --| chue:   @mul hueY[x]
    --| clim:   @ld lim[x]
    --| crw:    @ld rows[x]
    --| csin:   @add sine
    --| csil:   @sine
    --| cchn:   @chain
    --| ccab:   @cable
    --| .code
    --| ; time, random numbers
    --| main:   ld   fc
    --|         add  <ft
    --|         st   fc
    --|         st   >fc
    --|         ld   <ft
    --|         sub  #1
    --|         jn   m0
    --|         ld   #1
    --| m0:     add  c874
    --|         st   ks
    --|         ld   rn                  ; five times it and an odd number
    --|         add  <a
    --|         add  <a
    --|         add  rn
    --|         add  crn
    --|         st   rn
    --|         jmp  knobs               ; (further down: the last words of the store can't be written, and nothing there is)
    --|
    --| ; the layout
    --| layo:   ld   <cls
    --|         st   >x
    --|         ld   dyt[x]
    --|         st   dy8
    --|         shr  8
    --|         st   dy
    --|         ld   <cls
    --|         shr  1
    --|         st   >x
    --|         ld   xo[x]
    --|         st   t
    --|         add  #64
    --|         shr  5
    --|         st   nc                  ; steps of 64 units
    --|         ld   dy8
    --|         mul  awm[x]
    --|         shr  1
    --|         st   daw
    --|         ld   awm[x]
    --|         add  <a
    --|         st   aw
    --|         ld   m
    --|         sub  #1
    --|         add  <a
    --|         add  <a
    --|         add  crw
    --|         st   r1
    --|         ld   <cls                ; (SD has rows of its own)
    --|         sub  #4
    --|         jn   ly1
    --|         ld   r1
    --|         add  #20
    --|         st   r1
    --| ly1:    ld   #3
    --|         st   >x
    --| r1:     ld   0[x]
    --|         st   rw[x]
    --|         st   >row
    --|         dx   r1
    --|         ld   <cls                ; 720 lines: pixels half as wide again
    --|         shr  1
    --|         sub  #1
    --|         jn   ly2
    --|         sub  #1
    --|         jp   ly2
    --|         ld   #1
    --|         st   >x
    --|         ld   rw+1
    --|         shr  1
    --|         add  rw+1
    --|         st   >row
    --| ly2:    ld   #2
    --|         st   >x
    --|         ld   rw+2
    --|         sub  fp
    --|         st   >row
    --|         ld   rw+3
    --|         shr  1
    --|         sub  t
    --|         st   rel0
    --|         ld   dy8                 ; two waves in the water, 118 and 47 units long (65536 a wave)
    --|         mul  c2221
    --|         add  <a
    --|         add  <a
    --|         st   d1
    --|         ld   dy8
    --|         mul  c5577
    --|         add  <a
    --|         add  <a
    --|         st   d2
    --|         ld   dy                  ; the street runs upside down, 1.75 times as tall
    --|         shr  2
    --|         st   t
    --|         ld   dy
    --|         add  <a
    --|         sub  t
    --|         st   dym
    --|         add  <a
    --|         mul  c30840
    --|         st   dmr
    --|         jmp  stage
    --|
    --| ; the current in every tube: x = 5 the frame, 4 .. 0 the letters
    --| stgb:   ld   chue
    --|         st   r6
    --|         ld   clim
    --|         st   r9
    --|         ld   <s7
    --|         jn   tb0
    --|         ld   chue
    --|         add  #8
    --|         st   r6
    --|         ld   r9
    --|         add  #8
    --|         st   r9
    --| tb0:    ld   r6
    --|         add  #16
    --|         st   r7
    --|         add  #16
    --|         st   r8
    --|         ld   od                  ; much current also makes the colours paler, up to 12 %
    --|         add  <a
    --|         mul  c15728
    --|         st   wh
    --|         ld   #5
    --|         st   >x
    --| tube:   ld   ph[x]
    --|         add  ks
    --|         jn   tb1
    --|         add  cneg
    --|         st   ph[x]
    --|         ld   rn
    --|         add  <a
    --|         add  <a
    --|         add  rn
    --|         add  crn
    --|         st   rn
    --|         ld   rn
    --|         shr  1
    --|         st   rd[x]
    --|         jmp  tb2
    --| tb1:    st   ph[x]
    --| tb2:    ld   rd[x]               ; on, an ember, dead
    --|         sub  ne
    --|         jn   ton
    --|         sub  dyt+1
    --|         jn   tem
    --|         ld   #0
    --|         jmp  tst
    --| ton:    ld   c16383
    --|         jmp  tst
    --| tem:    ld   rn
    --|         add  rd[x]
    --|         mul  c3277
    --|         add  c3277
    --| tst:    sub  cu[x]
    --|         shr  1
    --|         add  cu[x]
    --|         st   cu[x]
    --|         add  <a
    --|         add  <a
    --|         mul  amp
    --|         st   i
    --|         ld   <x
    --|         sub  #5
    --|         jp   lit0                ; (the frame)
    --|         ld   lt[x]
    --|         sub  #31
    --|         jp   tdark
    --|         ld   <s9
    --|         jp   tb5
    --|         ld   <x
    --|         sub  f
    --|         sub  cn
    --|         jn   tb5
    --| tdark:  ld   #0
    --|         jmp  tset
    --| tb5:    ld   <x
    --|         sub  bw
    --|         jn   lit0
    --|         sub  #1
    --|         jp   lit0
    --|         ld   od
    --|         sub  c3277
    --|         jn   lit0
    --|         ld   ep                  ; a flash, dark, two tries, back
    --|         add  c31130
    --|         jn   bflash
    --|         sub  c14746
    --|         jn   tdark
    --|         sub  c1700
    --|         jn   btry
    --|         sub  c1700
    --|         jn   tdark
    --|         sub  c1700
    --|         jp   lit0
    --| btry:   ld   c9830
    --|         jmp  tset
    --| bflash: ld   c28000
    --| tset:   st   i
    --|
    --| ; what the picture needs of it: glow Y, Cb, Cr, white core, glass
    --| lit0:   ld   pa[x]
    --|         st   >ba
    --|         ld   od                  ; from 60 % of the slider on up to 2.5 times as much, as far as a number of 8 bits goes
    --|         add  <a
    --|         mul  c25400
    --|         add  dyt+1
    --|         mul  i
    --|         st   k
    --| r9:     ld   0[x]
    --|         sub  k
    --|         jn   lit4
    --|         ld   #0
    --| lit4:   add  k
    --|         add  <a
    --|         add  <a
    --|         st   t
    --|         add  <a
    --|         st   j
    --|         mul  wh
    --|         st   u
    --|         ld   j
    --|         sub  u
    --|         st   v
    --|         ld   u
    --|         mul  c21350
    --|         st   u
    --|         ld   v
    --| r6:     mul  0[x]
    --|         add  u
    --|         st   >bd
    --|         ld   u                   ; (a little towards pink: without it red would burn out to yellow)
    --|         shr  1
    --|         st   u
    --|         ld   v
    --| r7:     mul  0[x]
    --|         add  u
    --|         st   >bd
    --|         ld   v
    --| r8:     mul  0[x]
    --|         st   >bd
    --|         ld   bst                 ; (a new bloom begins)
    --|         jp   lit1
    --|         ld   od                  ; (and its light further out more than that)
    --|         mul  c22938
    --|         add  c19120
    --|         mul  t
    --|         add  <a
    --|         add  <a
    --|         st   is[x]
    --| lit1:   ld   i
    --|         sub  c14746
    --|         jn   lit2
    --|         ld   #0
    --| lit2:   add  c14746
    --|         st   t
    --|         ld   k                   ; (the white takes it all)
    --|         add  <a
    --|         add  <a
    --|         mul  t
    --|         st   >bd
    --|         ld   c13312
    --|         sub  i
    --|         jp   lit3
    --|         ld   #0
    --| lit3:   add  <a
    --|         add  <a
    --|         mul  glz
    --|         st   >bd
    --|         dx   tube
    --|         ld   #0
    --|         st   is+5
    --|
    --| ; what the sign's light leaves of the room
    --|         ld   #240
    --|         st   >ba
    --|         ld   lit
    --|         add  <a
    --|         mul  cm19968
    --|         add  c12480
    --|         st   >bd
    --|         ld   lit
    --|         mul  c1664
    --|         st   >bd
    --|         ld   lit
    --|         mul  cm640
    --|         st   >bd
    --|         ld   lit                 ; the mirror's share of it
    --|         add  <a
    --|         mul  cm20276
    --|         add  c12288
    --|         st   wdm
    --|
    --| ; the bloom: a new one starts when the last is finished
    --|         ld   bst
    --|         jp   bgo
    --|         ld   #1
    --|         sub  bk
    --|         st   bk
    --|         ld   #2
    --|         st   bst
    --|         ld   mone
    --|         st   bnew
    --|         ld   od                  ; its reach
    --|         add  <a
    --|         add  od
    --|         mul  cm29000
    --|         add  c30840
    --|         st   al
    --|         ld   rw                  ; a letter's box: .14 .. .86 of its width
    --|         mul  c9175
    --|         st   bl
    --|         ld   rw
    --|         sub  bl
    --|         sub  bl
    --|         st   bx
    --|         ld   stfw
    --|         add  nc
    --|         st   fend
    --| bgo:    ld   lit
    --|         shr  12
    --|         add  <a
    --|         add  bk
    --|         st   >fg
    --|
    --| ; how far the light reaches up and down
    --|         ld   <w
    --|         st   >x
    --|         ld   od
    --|         add  <a
    --|         mul  cm18200
    --|         add  c9830
    --|         st   t
    --|         ld   dy8
    --|         mul  t
    --|         st   kh
    --|         ld   od
    --|         add  <a
    --|         add  <a
    --|         mul  h1[x]
    --|         add  h0[x]
    --|         st   hh
    --|
    --| ; the lines
    --|         ld   dy
    --|         mul  cneg
    --|         st   ys
    --|         ld   #0
    --|         st   mr
    --|         ld   pf+4                ; (16384)
    --|         st   fv
    --|         ld   c4480
    --|         st   wxv
    --|         ld   ks                  ; the waves travel against each other, 2.5 and 3.7 s a wave
    --|         shr  1
    --|         add  pw
    --|         st   pw
    --|         st   p1
    --|         ld   ks
    --|         mul  c22000
    --|         add  pw2
    --|         st   pw2
    --|         st   p2
    --|         ld   gy+1
    --|         st   ymg
    --|         ld   c7936
    --|         st   mrg
    --|         jmp  line
    --|
    --| ; the bloom in the background: one column a line. bd >= 0: to the right, the letters' light spreads; < 0: back, and into the store
    --| bg:     ld   bst
    --|         jn   line
    --|         ld   fv                  ; (not in the wet street: those lines have enough to do)
    --|         sub  c16383
    --|         jn   line
    --|         ld   bnew
    --|         jn   bset
    --|         ld   bd
    --|         jn   bback
    --|         ld   rel
    --|         add  #64
    --|         st   rel
    --|         sub  rw
    --|         jn   bf1
    --|         st   rel
    --|         ld   bj
    --|         add  #1
    --|         st   bj
    --| bf1:    ld   #0
    --|         st   t
    --|         ld   rel
    --|         sub  bl
    --|         jn   bf2
    --|         sub  bx
    --|         jp   bf2
    --|         ld   bj
    --|         st   >x
    --|         ld   is[x]
    --| bp1:    mul  0[x]
    --|         st   t
    --| bf2:    ld   t
    --|         add  bf
    --|         sub  bv
    --|         st   t
    --|         ld   al
    --|         mul  t
    --|         add  bv
    --|         st   bv
    --| bp2:    st   0
    --|         ld   bp2
    --|         add  #1
    --|         st   bp2
    --|         sub  fend
    --|         jn   line
    --|         ld   mone
    --|         st   bd
    --|         jmp  line
    --| bback:
    --| bp3:    ld   0
    --|         sub  bv
    --|         st   t
    --|         ld   wa
    --|         st   >ba
    --|         sub  #2
    --|         st   wa
    --|         ld   al
    --|         mul  t
    --|         add  bv
    --|         st   >bd
    --|         st   t
    --|         add  bv                  ; the column beside it: half way to the one before
    --|         shr  1
    --|         st   >bd
    --|         ld   t
    --|         st   bv
    --|         ld   bp3
    --|         sub  #1
    --|         st   bp3
    --|         sub  stfw
    --|         add  cneg
    --|         jp   line
    --|         ld   mone
    --|         st   bnew
    --|         add  bst
    --|         st   bst
    --|         jmp  line
    --| bset:   ld   bst                 ; the next colour
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  r6
    --|         st   bp1
    --|         st   bp4
    --|         ld   #6                  ; much current floods the whole street: a colour of its own
    --|         st   >x
    --|         ld   od
    --|         add  <a
    --| bp4:    mul  0[x]
    --|         st   bf
    --|         ld   stfw
    --|         st   bp2
    --|         add  nc
    --|         sub  #1
    --|         add  cneg
    --|         st   bp3
    --|         ld   #1
    --|         sub  bk
    --|         add  <a
    --|         add  <a
    --|         add  bst                 ; 4 (1 - shown) + colour: x 64
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  nc
    --|         add  nc
    --|         sub  #2
    --|         st   wa
    --|         ld   #0
    --|         st   bv
    --|         st   bd
    --|         st   bnew
    --|         ld   f
    --|         st   bj
    --|         ld   rel0
    --|         sub  #64
    --|         st   rel
    --|
    --| line:   ld   <w
    --|         st   >x
    --|         ld   ys
    --|         add  dy
    --|         st   ys
    --|         sub  gy[x]
    --|         jn   air
    --|
    --| ; the wet street: upside down, 1.75 times as tall
    --|         ld   ymg
    --|         sub  dym
    --|         st   ymg
    --|         st   ym
    --|         ld   mr                  ; (mixed from line to line, or its 32 steps would show as bands)
    --|         add  crn
    --|         st   mr
    --|         shr  7
    --|         add  ym
    --|         add  c3616
    --|         st   fv
    --|         ld   #64
    --|         st   flo
    --|         ld   aw
    --|         add  daw
    --|         st   aw
    --|         ld   p1
    --|         add  d1
    --|         st   p1
    --|         ld   p1
    --|         shr  10
    --|         add  csin
    --|         st   r13
    --|         ld   p2
    --|         sub  d2
    --|         st   p2
    --|         ld   p2
    --|         shr  10
    --|         add  csil
    --|         st   r14
    --| r14:    ld   0                   ; the short one half as high
    --|         shr  1
    --| r13:    add  0
    --|         st   t
    --|         ld   aw
    --|         mul  t
    --|         add  c4480
    --|         st   wxv
    --|         ld   mrg
    --|         sub  dmr
    --|         st   mrg
    --|         jp   gr1
    --|         ld   #0
    --| gr1:    st   mrv
    --|         ld   <af
    --|         mul  wdm
    --|         add  <a
    --|         st   m1v
    --|         ld   wdm
    --|         sub  m1v
    --|         st   m0v
    --|         ld   hh
    --|         mul  kh
    --|         add  <a
    --|         add  hh
    --|         jmp  hup
    --|
    --| ; above it: chains and the cable, the place in the mirror's store, the light's reach
    --| air:    ld   ys
    --|         st   ym
    --|         sub  ftop[x]
    --|         jp   ar1
    --|         ld   mr
    --|         add  dy
    --|         st   mr
    --|         sub  c832
    --|         jn   ar0
    --|         st   mr
    --| ar0:    ld   mr
    --|         shr  6
    --|         add  cchn
    --|         st   r15
    --| r15:    ld   0
    --|         jmp  ar3
    --| ar1:    sub  cab[x]
    --|         jn   ar2
    --|         sub  #416
    --|         jp   ar2
    --|         add  #416
    --|         shr  5
    --|         add  ccab
    --|         st   r16
    --| r16:    ld   0
    --|         jmp  ar3
    --| ar2:    ld   #0
    --| ar3:    st   flo
    --|         ld   ys
    --|         sub  c3616
    --|         jn   ar4
    --|         add  <a
    --|         mul  c30840
    --|         st   mrv
    --|         ld   flo
    --|         add  #128
    --|         st   flo
    --| ar4:    ld   ys
    --|         sub  yb[x]
    --|         jn   ar5
    --|         ld   flo
    --|         add  #8
    --|         st   flo
    --|         ld   hh
    --|         mul  kh
    --|         st   t
    --|         ld   hh
    --|         sub  t
    --|         jmp  hset
    --| ar5:    ld   hh
    --|         mul  kh
    --|         add  hh
    --| hup:    st   t
    --|         sub  c7fff
    --|         jn   hup1
    --|         ld   c7fff
    --|         st   t
    --| hup1:   ld   t
    --| hset:   st   hh
    --|         st   hq
    --|
    --|         jmp  sign
    --|
    --| ; the knobs: a held one follows once it is 4 or more counts away (32 a count)
    --| knobs:  ld   #7
    --|         st   >x
    --| hold:   ld   <k1[x]
    --|         sub  h[x]
    --|         jp   hold1
    --|         st   t
    --|         ld   #0
    --|         sub  t
    --| hold1:  sub  #128
    --|         jn   hold2
    --|         ld   <k1[x]
    --|         st   h[x]
    --| hold2:  dx   hold
    --|         ld   h+5                 ; camera strength in 64 steps, and what is left
    --|         add  #256
    --|         st   >cam
    --|         ld   c7fff
    --|         sub  h+5
    --|         add  #256
    --|         st   >nc
    --|         ld   h+7                 ; the slider glides
    --|         sub  p
    --|         shr  3
    --|         add  p
    --|         st   p
    --|
    --| ; the signs go into the ring from the last to the first, then a blank; f, l = the first and the last that isn't blank
    --| signs:  ld   mone
    --|         st   l
    --|         ld   #0
    --|         st   f
    --|         st   fp
    --|         ld   #4
    --|         st   >x
    --| sg:     ld   h[x]
    --|         shr  10
    --|         st   lt[x]
    --|         st   >gl
    --|         sub  #31
    --|         jp   sg1
    --|         ld   <x
    --|         st   f
    --|         ld   pf[x]
    --|         st   fp
    --|         ld   l
    --|         jp   sg1
    --|         ld   <x
    --|         st   l
    --| sg1:    dx   sg
    --|         ld   #31
    --|         st   >gl
    --|         ld   l
    --|         jp   sg2
    --|         ld   #0
    --| sg2:    add  #1
    --|         st   >m
    --|         sub  f
    --|         st   m
    --|
    --|         jmp  layo
    --|
    --| ; the slider's stages: S-curves 0 .. 16384
    --| stage:  ld   #2
    --|         st   >x
    --| ss:     ld   p
    --|         sub  sa[x]
    --|         jp   ss1
    --|         ld   #0
    --| ss1:    st   t
    --|         sub  sr[x]
    --|         jn   ss2
    --|         ld   sr[x]
    --|         st   t
    --| ss2:    ld   t
    --|         add  <a
    --|         add  <a
    --|         mul  sm[x]
    --|         st   t
    --|         add  <a
    --|         add  <a
    --|         mul  t
    --|         st   u
    --|         ld   c24576
    --|         sub  t
    --|         st   t
    --|         ld   u
    --|         add  <a
    --|         add  <a
    --|         mul  t
    --|         add  <a
    --|         st   need[x]
    --|         dx   ss
    --|         ld   need                ; current of a tube that is on
    --|         add  <a
    --|         sub  c16320
    --|         st   ne
    --|         ld   need
    --|         mul  c24576
    --|         add  c9830
    --|         st   amp
    --|         ld   lit                 ; the switch-on: whole a little above 0
    --|         sub  #511
    --|         jn   on1
    --|         ld   #0
    --| on1:    add  #511
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         mul  amp
    --|         st   amp
    --|         ld   od
    --|         add  <a
    --|         mul  c17972
    --|         add  c16383
    --|         st   t
    --|         ld   amp
    --|         add  <a
    --|         mul  t
    --|         add  <a
    --|         st   amp
    --|         ld   rn                  ; a hum
    --|         jn   hum
    --|         ld   od
    --|         shr  6
    --|         add  amp
    --|         st   amp
    --| hum:    ld   lit                 ; unlit glass gets darker with the room
    --|         mul  cm24576
    --|         add  c16383
    --|         st   glz
    --|
    --| ; a letter that blows: every 5 .. 1.7 s
    --|         ld   od
    --|         add  dyt+1
    --|         mul  ks
    --|         add  ep
    --|         jn   ev1
    --|         st   t
    --|         ld   rn
    --|         mul  m
    --|         add  f
    --|         st   bw
    --|         ld   t
    --|         add  cneg
    --| ev1:    st   ep
    --|         ld   ks                  ; the chase: 2.4 steps a second
    --|         shr  1
    --|         add  ks
    --|         add  cp
    --|         jn   ch2
    --|         st   t
    --|         ld   cn
    --|         add  #1
    --|         st   cn
    --|         sub  m
    --|         sub  #3
    --|         jn   ch1
    --|         ld   #0
    --|         st   cn
    --| ch1:    ld   t
    --|         add  cneg
    --| ch2:    st   cp
    --|         jmp  stgb
    --|
    --| ; the row of the signs, its three weights, the frame's distance
    --| sign:   ld   ym
    --|         sub  ytop[x]
    --|         jn   rout
    --|         add  <a
    --|         add  <a
    --|         mul  kr[x]
    --|         sub  c14336
    --|         jp   rout
    --|         add  c12800
    --|         st   rpv
    --|         ld   <af
    --|         st   t
    --|         mul  t
    --|         st   w2v
    --|         ld   c7fff
    --|         sub  t
    --|         st   t
    --|         mul  t
    --|         st   w0v
    --|         jmp  rok
    --| rout:   ld   c12288
    --|         st   rpv
    --| rok:    ld   ym
    --|         sub  cy[x]
    --|         jp   qd1
    --|         st   t
    --|         ld   #0
    --|         sub  t
    --| qd1:    sub  fq[x]
    --|         jp   qd2
    --|         ld   #0
    --| qd2:    st   t
    --|         sub  c4080
    --|         jn   qd3
    --|         ld   c4080
    --|         st   t
    --| qd3:    ld   t
    --|         add  <a
    --|         add  <a
    --|         add  <a
    --|         st   t
    --|         add  <a
    --|         mul  t
    --|         add  <a
    --|         st   q2v
    --|
    --| ; out with it
    --|         ld   rpv
    --|         st   >lr
    --|         ld   w0v
    --|         st   >w0
    --|         ld   w2v
    --|         st   >w2
    --|         ld   q2v
    --|         st   >q2
    --|         ld   flo
    --|         st   >fl
    --|         ld   wxv
    --|         st   >wx
    --|         ld   hq
    --|         st   >h
    --|         ld   m0v
    --|         st   >m0
    --|         ld   m1v
    --|         st   >m1
    --|         ld   mrv
    --|         st   >mr
    --|         ld   fv
    --|         st   >ff
    --|         ld   ys
    --|         add  <a
    --|         add  ys
    --|         st   >oy
    --|         jmp  bg
    -- >>> program
    --
    signal r_pm : t_pm := (
        -- <<< made from the lines above
        x"C1C1",  -- 000 start  jmp  main
        x"0000",  -- 001 v      0
        x"0000",  -- 002 wh     0
        x"0000",  -- 003 bl     0
        x"0000",  -- 004 bx     0
        x"0000",  -- 005 al     0
        x"0000",  -- 006 nc     0
        x"0000",  -- 007 fend   0
        x"55A0",  -- 008 h      21920, 8832, 3616, 4576, 14720, 32736, 0, 18016
        x"2280",  -- 009        21920, 8832, 3616, 4576, 14720, 32736, 0, 18016
        x"0E20",  -- 010        21920, 8832, 3616, 4576, 14720, 32736, 0, 18016
        x"11E0",  -- 011        21920, 8832, 3616, 4576, 14720, 32736, 0, 18016
        x"3980",  -- 012        21920, 8832, 3616, 4576, 14720, 32736, 0, 18016
        x"7FE0",  -- 013        21920, 8832, 3616, 4576, 14720, 32736, 0, 18016
        x"0000",  -- 014        21920, 8832, 3616, 4576, 14720, 32736, 0, 18016
        x"4660",  -- 015        21920, 8832, 3616, 4576, 14720, 32736, 0, 18016
        x"0015",  -- 016 lt     21, 8, 3, 4, 14
        x"0008",  -- 017        21, 8, 3, 4, 14
        x"0003",  -- 018        21, 8, 3, 4, 14
        x"0004",  -- 019        21, 8, 3, 4, 14
        x"000E",  -- 020        21, 8, 3, 4, 14
        x"0000",  -- 021 t      0
        x"0000",  -- 022 u      0
        x"0000",  -- 023 p      0
        x"8000",  -- 024 ph     -32768, -20644, -8520, -29164, -17040, -21868
        x"AF5C",  -- 025        -32768, -20644, -8520, -29164, -17040, -21868
        x"DEB8",  -- 026        -32768, -20644, -8520, -29164, -17040, -21868
        x"8E14",  -- 027        -32768, -20644, -8520, -29164, -17040, -21868
        x"BD70",  -- 028        -32768, -20644, -8520, -29164, -17040, -21868
        x"AA94",  -- 029        -32768, -20644, -8520, -29164, -17040, -21868
        x"0000",  -- 030 f      0
        x"0005",  -- 031 m      5
        x"2328",  -- 032 rd     9000, -11000, 14000, -3000, 6000, 3000
        x"D508",  -- 033        9000, -11000, 14000, -3000, 6000, 3000
        x"36B0",  -- 034        9000, -11000, 14000, -3000, 6000, 3000
        x"F448",  -- 035        9000, -11000, 14000, -3000, 6000, 3000
        x"1770",  -- 036        9000, -11000, 14000, -3000, 6000, 3000
        x"0BB8",  -- 037        9000, -11000, 14000, -3000, 6000, 3000
        x"0004",  -- 038 l      4
        x"CE20",  -- 039 ep     -12768
        x"0000",  -- 040 cu     0, 0, 0, 0, 0, 0
        x"0000",  -- 041        0, 0, 0, 0, 0, 0
        x"0000",  -- 042        0, 0, 0, 0, 0, 0
        x"0000",  -- 043        0, 0, 0, 0, 0, 0
        x"0000",  -- 044        0, 0, 0, 0, 0, 0
        x"0000",  -- 045        0, 0, 0, 0, 0, 0
        x"0002",  -- 046 bw     2
        x"3039",  -- 047 rn     12345
        x"0000",  -- 048 is     0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 049        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 050        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 051        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 052        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 053        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 054        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 055        0, 0, 0, 0, 0, 0, 0, 0
        x"22A2",  -- 056 hueY   8866, 14018, 14061, 11458, 9696, 18750, 8192
        x"36C2",  -- 057        8866, 14018, 14061, 11458, 9696, 18750, 8192
        x"36ED",  -- 058        8866, 14018, 14061, 11458, 9696, 18750, 8192
        x"2CC2",  -- 059        8866, 14018, 14061, 11458, 9696, 18750, 8192
        x"25E0",  -- 060        8866, 14018, 14061, 11458, 9696, 18750, 8192
        x"493E",  -- 061        8866, 14018, 14061, 11458, 9696, 18750, 8192
        x"2000",  -- 062        8866, 14018, 14061, 11458, 9696, 18750, 8192
        x"0000",  -- 063 ne     0
        x"1DCB",  -- 064        7627, 7627, 7627, 7627, 7627, 9204, 8192
        x"1DCB",  -- 065        7627, 7627, 7627, 7627, 7627, 9204, 8192
        x"1DCB",  -- 066        7627, 7627, 7627, 7627, 7627, 9204, 8192
        x"1DCB",  -- 067        7627, 7627, 7627, 7627, 7627, 9204, 8192
        x"1DCB",  -- 068        7627, 7627, 7627, 7627, 7627, 9204, 8192
        x"23F4",  -- 069        7627, 7627, 7627, 7627, 7627, 9204, 8192
        x"2000",  -- 070        7627, 7627, 7627, 7627, 7627, 9204, 8192
        x"0000",  -- 071 cn     0
        x"083F",  -- 072 hueU   2111, -6369, -2773, 4720, 5561, -2129, 1024
        x"E71F",  -- 073        2111, -6369, -2773, 4720, 5561, -2129, 1024
        x"F52B",  -- 074        2111, -6369, -2773, 4720, 5561, -2129, 1024
        x"1270",  -- 075        2111, -6369, -2773, 4720, 5561, -2129, 1024
        x"15B9",  -- 076        2111, -6369, -2773, 4720, 5561, -2129, 1024
        x"F7AF",  -- 077        2111, -6369, -2773, 4720, 5561, -2129, 1024
        x"0400",  -- 078        2111, -6369, -2773, 4720, 5561, -2129, 1024
        x"0000",  -- 079 i      0
        x"F6B8",  -- 080        -2376, -2376, -2376, -2376, -2376, 5795, 4800
        x"F6B8",  -- 081        -2376, -2376, -2376, -2376, -2376, 5795, 4800
        x"F6B8",  -- 082        -2376, -2376, -2376, -2376, -2376, 5795, 4800
        x"F6B8",  -- 083        -2376, -2376, -2376, -2376, -2376, 5795, 4800
        x"F6B8",  -- 084        -2376, -2376, -2376, -2376, -2376, 5795, 4800
        x"16A3",  -- 085        -2376, -2376, -2376, -2376, -2376, 5795, 4800
        x"12C0",  -- 086        -2376, -2376, -2376, -2376, -2376, 5795, 4800
        x"0000",  -- 087 pw2    0
        x"1D6B",  -- 088 hueV   7531, 4423, -7295, -6309, 2887, 1568, 2048
        x"1147",  -- 089        7531, 4423, -7295, -6309, 2887, 1568, 2048
        x"E381",  -- 090        7531, 4423, -7295, -6309, 2887, 1568, 2048
        x"E75B",  -- 091        7531, 4423, -7295, -6309, 2887, 1568, 2048
        x"0B47",  -- 092        7531, 4423, -7295, -6309, 2887, 1568, 2048
        x"0620",  -- 093        7531, 4423, -7295, -6309, 2887, 1568, 2048
        x"0800",  -- 094        7531, 4423, -7295, -6309, 2887, 1568, 2048
        x"0000",  -- 095 pw     0
        x"2056",  -- 096        8278, 8278, 8278, 8278, 8278, -3986, 2600
        x"2056",  -- 097        8278, 8278, 8278, 8278, 8278, -3986, 2600
        x"2056",  -- 098        8278, 8278, 8278, 8278, 8278, -3986, 2600
        x"2056",  -- 099        8278, 8278, 8278, 8278, 8278, -3986, 2600
        x"2056",  -- 100        8278, 8278, 8278, 8278, 8278, -3986, 2600
        x"F06E",  -- 101        8278, 8278, 8278, 8278, 8278, -3986, 2600
        x"0A28",  -- 102        8278, 8278, 8278, 8278, 8278, -3986, 2600
        x"0000",  -- 103 hh     0
        x"00C8",  -- 104 pa     200, 208, 216, 224, 232, 192
        x"00D0",  -- 105        200, 208, 216, 224, 232, 192
        x"00D8",  -- 106        200, 208, 216, 224, 232, 192
        x"00E0",  -- 107        200, 208, 216, 224, 232, 192
        x"00E8",  -- 108        200, 208, 216, 224, 232, 192
        x"00C0",  -- 109        200, 208, 216, 224, 232, 192
        x"0000",  -- 110 bk     0
        x"FFFF",  -- 111 bst    -1
        x"1000",  -- 112 dyt    4096, 8192, 6144, 6144, 7680, 15360, 9216, 18432
        x"2000",  -- 113        4096, 8192, 6144, 6144, 7680, 15360, 9216, 18432
        x"1800",  -- 114        4096, 8192, 6144, 6144, 7680, 15360, 9216, 18432
        x"1800",  -- 115        4096, 8192, 6144, 6144, 7680, 15360, 9216, 18432
        x"1E00",  -- 116        4096, 8192, 6144, 6144, 7680, 15360, 9216, 18432
        x"3C00",  -- 117        4096, 8192, 6144, 6144, 7680, 15360, 9216, 18432
        x"2400",  -- 118        4096, 8192, 6144, 6144, 7680, 15360, 9216, 18432
        x"4800",  -- 119        4096, 8192, 6144, 6144, 7680, 15360, 9216, 18432
        x"0000",  -- 120 pf     0, 4096, 8192, 12288, 16384
        x"1000",  -- 121        0, 4096, 8192, 12288, 16384
        x"2000",  -- 122        0, 4096, 8192, 12288, 16384
        x"3000",  -- 123        0, 4096, 8192, 12288, 16384
        x"4000",  -- 124        0, 4096, 8192, 12288, 16384
        x"0000",  -- 125 fp     0
        x"0000",  -- 126 dy     0
        x"0000",  -- 127 dy8    0
        x"03D7",  -- 128 sa     983, 19642, 655
        x"4CBA",  -- 129        983, 19642, 655
        x"028F",  -- 130        983, 19642, 655
        x"0000",  -- 131 bnew   0
        x"31EC",  -- 132 sr     12780, 13094, 12440
        x"3326",  -- 133        12780, 13094, 12440
        x"3098",  -- 134        12780, 13094, 12440
        x"0000",  -- 135 bd     0
        x"520C",  -- 136 sm     21004, 20501, 21578
        x"5015",  -- 137        21004, 20501, 21578
        x"544A",  -- 138        21004, 20501, 21578
        x"0000",  -- 139 bv     0
        x"0000",  -- 140 need   0
        x"0000",  -- 141 od     0
        x"0000",  -- 142 lit    0
        x"0000",  -- 143 bj     0
        x"0258",  -- 144 awm    600, 400, 300, 300
        x"0190",  -- 145        600, 400, 300, 300
        x"012C",  -- 146        600, 400, 300, 300
        x"012C",  -- 147        600, 400, 300, 300
        x"03A6",  -- 148 xo     934, 934, 694, 694
        x"03A6",  -- 149        934, 934, 694, 694
        x"02B6",  -- 150        934, 934, 694, 694
        x"02B6",  -- 151        934, 934, 694, 694
        x"0000",  -- 152 bf     0
        x"0000",  -- 153 dym    0
        x"0000",  -- 154 dmr    0
        x"0000",  -- 155 rel    0
        x"0000",  -- 156 fc     0
        x"8000",  -- 157 cp     -32768
        x"0000",  -- 158 amp    0
        x"0000",  -- 159 glz    0
        x"0000",  -- 160 wdm    0
        x"0000",  -- 161 kh     0
        x"0000",  -- 162 k      0
        x"0000",  -- 163 j      0
        x"0000",  -- 164 kst    0
        x"0000",  -- 165 ks     0
        x"0000",  -- 166 rel0   0
        x"0000",  -- 167 wa     0
        x"0000",  -- 168 rw     0, 0, 0, 0
        x"0000",  -- 169        0, 0, 0, 0
        x"0000",  -- 170        0, 0, 0, 0
        x"0000",  -- 171        0, 0, 0, 0
        x"0186",  -- 172 rows   390, 2689, -8036, 370
        x"0A81",  -- 173        390, 2689, -8036, 370
        x"E09C",  -- 174        390, 2689, -8036, 370
        x"0172",  -- 175        390, 2689, -8036, 370
        x"0186",  -- 176        390, 2689, -5988, 760
        x"0A81",  -- 177        390, 2689, -5988, 760
        x"E89C",  -- 178        390, 2689, -5988, 760
        x"02F8",  -- 179        390, 2689, -5988, 760
        x"0186",  -- 180        390, 2689, -3940, 1150
        x"0A81",  -- 181        390, 2689, -3940, 1150
        x"F09C",  -- 182        390, 2689, -3940, 1150
        x"047E",  -- 183        390, 2689, -3940, 1150
        x"0177",  -- 184        375, 2796, -2292, 1480
        x"0AEC",  -- 185        375, 2796, -2292, 1480
        x"F70C",  -- 186        375, 2796, -2292, 1480
        x"05C8",  -- 187        375, 2796, -2292, 1480
        x"012C",  -- 188        300, 3495, -2867, 1480
        x"0DA7",  -- 189        300, 3495, -2867, 1480
        x"F4CD",  -- 190        300, 3495, -2867, 1480
        x"05C8",  -- 191        300, 3495, -2867, 1480
        x"0186",  -- 192        390, 5377, -5512, 370
        x"1501",  -- 193        390, 5377, -5512, 370
        x"EA78",  -- 194        390, 5377, -5512, 370
        x"0172",  -- 195        390, 5377, -5512, 370
        x"0186",  -- 196        390, 5377, -3464, 760
        x"1501",  -- 197        390, 5377, -3464, 760
        x"F278",  -- 198        390, 5377, -3464, 760
        x"02F8",  -- 199        390, 5377, -3464, 760
        x"0186",  -- 200        390, 5377, -1416, 1150
        x"1501",  -- 201        390, 5377, -1416, 1150
        x"FA78",  -- 202        390, 5377, -1416, 1150
        x"047E",  -- 203        390, 5377, -1416, 1150
        x"0127",  -- 204        295, 7109, -1803, 1160
        x"1BC5",  -- 205        295, 7109, -1803, 1160
        x"F8F5",  -- 206        295, 7109, -1803, 1160
        x"0488",  -- 207        295, 7109, -1803, 1160
        x"00EC",  -- 208        236, 8886, -2254, 1160
        x"22B6",  -- 209        236, 8886, -2254, 1160
        x"F732",  -- 210        236, 8886, -2254, 1160
        x"0488",  -- 211        236, 8886, -2254, 1160
        x"0B95",  -- 212 ytop   2965, 1749
        x"06D5",  -- 213        2965, 1749
        x"57C5",  -- 214 kr     22469, 28598
        x"6FB6",  -- 215        22469, 28598
        x"2000",  -- 216 cy     8192, 5856
        x"16E0",  -- 217        8192, 5856
        x"1080",  -- 218 fq     4224, 3264
        x"0CC0",  -- 219        4224, 3264
        x"072E",  -- 220 h0     1838, 4900
        x"1324",  -- 221        1838, 4900
        x"47E0",  -- 222 h1     18400, 21200
        x"52D0",  -- 223        18400, 21200
        x"2E00",  -- 224 yb     11776, 8672
        x"21E0",  -- 225        11776, 8672
        x"0B60",  -- 226 ftop   2912, 1536
        x"0600",  -- 227        2912, 1536
        x"26A0",  -- 228 cab    9888, 7968
        x"1F20",  -- 229        9888, 7968
        x"7FFF",  -- 230 gy     32767, 12320
        x"3020",  -- 231        32767, 12320
        x"FE6E",  -- 232        -402, -1202, -1990, -2759, -3502, -4211, -4879, -5501, -6069, -6579, -7026, -7405
        x"FB4E",  -- 233        -402, -1202, -1990, -2759, -3502, -4211, -4879, -5501, -6069, -6579, -7026, -7405
        x"F83A",  -- 234        -402, -1202, -1990, -2759, -3502, -4211, -4879, -5501, -6069, -6579, -7026, -7405
        x"F539",  -- 235        -402, -1202, -1990, -2759, -3502, -4211, -4879, -5501, -6069, -6579, -7026, -7405
        x"F252",  -- 236        -402, -1202, -1990, -2759, -3502, -4211, -4879, -5501, -6069, -6579, -7026, -7405
        x"EF8D",  -- 237        -402, -1202, -1990, -2759, -3502, -4211, -4879, -5501, -6069, -6579, -7026, -7405
        x"ECF1",  -- 238        -402, -1202, -1990, -2759, -3502, -4211, -4879, -5501, -6069, -6579, -7026, -7405
        x"EA83",  -- 239        -402, -1202, -1990, -2759, -3502, -4211, -4879, -5501, -6069, -6579, -7026, -7405
        x"E84B",  -- 240        -402, -1202, -1990, -2759, -3502, -4211, -4879, -5501, -6069, -6579, -7026, -7405
        x"E64D",  -- 241        -402, -1202, -1990, -2759, -3502, -4211, -4879, -5501, -6069, -6579, -7026, -7405
        x"E48E",  -- 242        -402, -1202, -1990, -2759, -3502, -4211, -4879, -5501, -6069, -6579, -7026, -7405
        x"E313",  -- 243        -402, -1202, -1990, -2759, -3502, -4211, -4879, -5501, -6069, -6579, -7026, -7405
        x"E1E0",  -- 244        -7712, -7946, -8102, -8181, -8181, -8102, -7946, -7712, -7405, -7026, -6579, -6069
        x"E0F6",  -- 245        -7712, -7946, -8102, -8181, -8181, -8102, -7946, -7712, -7405, -7026, -6579, -6069
        x"E05A",  -- 246        -7712, -7946, -8102, -8181, -8181, -8102, -7946, -7712, -7405, -7026, -6579, -6069
        x"E00B",  -- 247        -7712, -7946, -8102, -8181, -8181, -8102, -7946, -7712, -7405, -7026, -6579, -6069
        x"E00B",  -- 248        -7712, -7946, -8102, -8181, -8181, -8102, -7946, -7712, -7405, -7026, -6579, -6069
        x"E05A",  -- 249        -7712, -7946, -8102, -8181, -8181, -8102, -7946, -7712, -7405, -7026, -6579, -6069
        x"E0F6",  -- 250        -7712, -7946, -8102, -8181, -8181, -8102, -7946, -7712, -7405, -7026, -6579, -6069
        x"E1E0",  -- 251        -7712, -7946, -8102, -8181, -8181, -8102, -7946, -7712, -7405, -7026, -6579, -6069
        x"E313",  -- 252        -7712, -7946, -8102, -8181, -8181, -8102, -7946, -7712, -7405, -7026, -6579, -6069
        x"E48E",  -- 253        -7712, -7946, -8102, -8181, -8181, -8102, -7946, -7712, -7405, -7026, -6579, -6069
        x"E64D",  -- 254        -7712, -7946, -8102, -8181, -8181, -8102, -7946, -7712, -7405, -7026, -6579, -6069
        x"E84B",  -- 255        -7712, -7946, -8102, -8181, -8181, -8102, -7946, -7712, -7405, -7026, -6579, -6069
        x"EA83",  -- 256        -5501, -4879, -4211, -3502, -2759, -1990, -1202, -402
        x"ECF1",  -- 257        -5501, -4879, -4211, -3502, -2759, -1990, -1202, -402
        x"EF8D",  -- 258        -5501, -4879, -4211, -3502, -2759, -1990, -1202, -402
        x"F252",  -- 259        -5501, -4879, -4211, -3502, -2759, -1990, -1202, -402
        x"F539",  -- 260        -5501, -4879, -4211, -3502, -2759, -1990, -1202, -402
        x"F83A",  -- 261        -5501, -4879, -4211, -3502, -2759, -1990, -1202, -402
        x"FB4E",  -- 262        -5501, -4879, -4211, -3502, -2759, -1990, -1202, -402
        x"FE6E",  -- 263        -5501, -4879, -4211, -3502, -2759, -1990, -1202, -402
        x"0192",  -- 264 sine   402, 1202, 1990, 2759, 3502, 4211, 4879, 5501, 6069, 6579, 7026, 7405
        x"04B2",  -- 265        402, 1202, 1990, 2759, 3502, 4211, 4879, 5501, 6069, 6579, 7026, 7405
        x"07C6",  -- 266        402, 1202, 1990, 2759, 3502, 4211, 4879, 5501, 6069, 6579, 7026, 7405
        x"0AC7",  -- 267        402, 1202, 1990, 2759, 3502, 4211, 4879, 5501, 6069, 6579, 7026, 7405
        x"0DAE",  -- 268        402, 1202, 1990, 2759, 3502, 4211, 4879, 5501, 6069, 6579, 7026, 7405
        x"1073",  -- 269        402, 1202, 1990, 2759, 3502, 4211, 4879, 5501, 6069, 6579, 7026, 7405
        x"130F",  -- 270        402, 1202, 1990, 2759, 3502, 4211, 4879, 5501, 6069, 6579, 7026, 7405
        x"157D",  -- 271        402, 1202, 1990, 2759, 3502, 4211, 4879, 5501, 6069, 6579, 7026, 7405
        x"17B5",  -- 272        402, 1202, 1990, 2759, 3502, 4211, 4879, 5501, 6069, 6579, 7026, 7405
        x"19B3",  -- 273        402, 1202, 1990, 2759, 3502, 4211, 4879, 5501, 6069, 6579, 7026, 7405
        x"1B72",  -- 274        402, 1202, 1990, 2759, 3502, 4211, 4879, 5501, 6069, 6579, 7026, 7405
        x"1CED",  -- 275        402, 1202, 1990, 2759, 3502, 4211, 4879, 5501, 6069, 6579, 7026, 7405
        x"1E20",  -- 276        7712, 7946, 8102, 8181, 8181, 8102, 7946, 7712, 7405, 7026, 6579, 6069
        x"1F0A",  -- 277        7712, 7946, 8102, 8181, 8181, 8102, 7946, 7712, 7405, 7026, 6579, 6069
        x"1FA6",  -- 278        7712, 7946, 8102, 8181, 8181, 8102, 7946, 7712, 7405, 7026, 6579, 6069
        x"1FF5",  -- 279        7712, 7946, 8102, 8181, 8181, 8102, 7946, 7712, 7405, 7026, 6579, 6069
        x"1FF5",  -- 280        7712, 7946, 8102, 8181, 8181, 8102, 7946, 7712, 7405, 7026, 6579, 6069
        x"1FA6",  -- 281        7712, 7946, 8102, 8181, 8181, 8102, 7946, 7712, 7405, 7026, 6579, 6069
        x"1F0A",  -- 282        7712, 7946, 8102, 8181, 8181, 8102, 7946, 7712, 7405, 7026, 6579, 6069
        x"1E20",  -- 283        7712, 7946, 8102, 8181, 8181, 8102, 7946, 7712, 7405, 7026, 6579, 6069
        x"1CED",  -- 284        7712, 7946, 8102, 8181, 8181, 8102, 7946, 7712, 7405, 7026, 6579, 6069
        x"1B72",  -- 285        7712, 7946, 8102, 8181, 8181, 8102, 7946, 7712, 7405, 7026, 6579, 6069
        x"19B3",  -- 286        7712, 7946, 8102, 8181, 8181, 8102, 7946, 7712, 7405, 7026, 6579, 6069
        x"17B5",  -- 287        7712, 7946, 8102, 8181, 8181, 8102, 7946, 7712, 7405, 7026, 6579, 6069
        x"157D",  -- 288        5501, 4879, 4211, 3502, 2759, 1990, 1202, 402
        x"130F",  -- 289        5501, 4879, 4211, 3502, 2759, 1990, 1202, 402
        x"1073",  -- 290        5501, 4879, 4211, 3502, 2759, 1990, 1202, 402
        x"0DAE",  -- 291        5501, 4879, 4211, 3502, 2759, 1990, 1202, 402
        x"0AC7",  -- 292        5501, 4879, 4211, 3502, 2759, 1990, 1202, 402
        x"07C6",  -- 293        5501, 4879, 4211, 3502, 2759, 1990, 1202, 402
        x"04B2",  -- 294        5501, 4879, 4211, 3502, 2759, 1990, 1202, 402
        x"0192",  -- 295        5501, 4879, 4211, 3502, 2759, 1990, 1202, 402
        x"2010",  -- 296 chain  8208, 38160, 42768, 46864, 42512, 29712, 0, 12304, 12304, 12304, 12304, 12304
        x"9510",  -- 297        8208, 38160, 42768, 46864, 42512, 29712, 0, 12304, 12304, 12304, 12304, 12304
        x"A710",  -- 298        8208, 38160, 42768, 46864, 42512, 29712, 0, 12304, 12304, 12304, 12304, 12304
        x"B710",  -- 299        8208, 38160, 42768, 46864, 42512, 29712, 0, 12304, 12304, 12304, 12304, 12304
        x"A610",  -- 300        8208, 38160, 42768, 46864, 42512, 29712, 0, 12304, 12304, 12304, 12304, 12304
        x"7410",  -- 301        8208, 38160, 42768, 46864, 42512, 29712, 0, 12304, 12304, 12304, 12304, 12304
        x"0000",  -- 302        8208, 38160, 42768, 46864, 42512, 29712, 0, 12304, 12304, 12304, 12304, 12304
        x"3010",  -- 303        8208, 38160, 42768, 46864, 42512, 29712, 0, 12304, 12304, 12304, 12304, 12304
        x"3010",  -- 304        8208, 38160, 42768, 46864, 42512, 29712, 0, 12304, 12304, 12304, 12304, 12304
        x"3010",  -- 305        8208, 38160, 42768, 46864, 42512, 29712, 0, 12304, 12304, 12304, 12304, 12304
        x"3010",  -- 306        8208, 38160, 42768, 46864, 42512, 29712, 0, 12304, 12304, 12304, 12304, 12304
        x"3010",  -- 307        8208, 38160, 42768, 46864, 42512, 29712, 0, 12304, 12304, 12304, 12304, 12304
        x"3010",  -- 308        12304
        x"FF00",  -- 309 cable  65280, 65280, 65056, 64800, 60448, 56096, 51488, 47136, 38432, 33824, 24608, 16416
        x"FF00",  -- 310        65280, 65280, 65056, 64800, 60448, 56096, 51488, 47136, 38432, 33824, 24608, 16416
        x"FE20",  -- 311        65280, 65280, 65056, 64800, 60448, 56096, 51488, 47136, 38432, 33824, 24608, 16416
        x"FD20",  -- 312        65280, 65280, 65056, 64800, 60448, 56096, 51488, 47136, 38432, 33824, 24608, 16416
        x"EC20",  -- 313        65280, 65280, 65056, 64800, 60448, 56096, 51488, 47136, 38432, 33824, 24608, 16416
        x"DB20",  -- 314        65280, 65280, 65056, 64800, 60448, 56096, 51488, 47136, 38432, 33824, 24608, 16416
        x"C920",  -- 315        65280, 65280, 65056, 64800, 60448, 56096, 51488, 47136, 38432, 33824, 24608, 16416
        x"B820",  -- 316        65280, 65280, 65056, 64800, 60448, 56096, 51488, 47136, 38432, 33824, 24608, 16416
        x"9620",  -- 317        65280, 65280, 65056, 64800, 60448, 56096, 51488, 47136, 38432, 33824, 24608, 16416
        x"8420",  -- 318        65280, 65280, 65056, 64800, 60448, 56096, 51488, 47136, 38432, 33824, 24608, 16416
        x"6020",  -- 319        65280, 65280, 65056, 64800, 60448, 56096, 51488, 47136, 38432, 33824, 24608, 16416
        x"4020",  -- 320        65280, 65280, 65056, 64800, 60448, 56096, 51488, 47136, 38432, 33824, 24608, 16416
        x"0000",  -- 321        0
        x"0000",  -- 322
        x"0000",  -- 323
        x"0000",  -- 324
        x"0000",  -- 325
        x"0000",  -- 326
        x"0000",  -- 327
        x"1917",  -- 328 lim    6423, 4468, 4457, 5265, 6000, 3492, 0, 0
        x"1174",  -- 329        6423, 4468, 4457, 5265, 6000, 3492, 0, 0
        x"1169",  -- 330        6423, 4468, 4457, 5265, 6000, 3492, 0, 0
        x"1491",  -- 331        6423, 4468, 4457, 5265, 6000, 3492, 0, 0
        x"1770",  -- 332        6423, 4468, 4457, 5265, 6000, 3492, 0, 0
        x"0DA4",  -- 333        6423, 4468, 4457, 5265, 6000, 3492, 0, 0
        x"0000",  -- 334        6423, 4468, 4457, 5265, 6000, 3492, 0, 0
        x"0000",  -- 335        6423, 4468, 4457, 5265, 6000, 3492, 0, 0
        x"1C0B",  -- 336        7179, 7179, 7179, 7179, 7179, 6244, 0, 0
        x"1C0B",  -- 337        7179, 7179, 7179, 7179, 7179, 6244, 0, 0
        x"1C0B",  -- 338        7179, 7179, 7179, 7179, 7179, 6244, 0, 0
        x"1C0B",  -- 339        7179, 7179, 7179, 7179, 7179, 6244, 0, 0
        x"1C0B",  -- 340        7179, 7179, 7179, 7179, 7179, 6244, 0, 0
        x"1864",  -- 341        7179, 7179, 7179, 7179, 7179, 6244, 0, 0
        x"0000",  -- 342        7179, 7179, 7179, 7179, 7179, 6244, 0, 0
        x"0000",  -- 343        7179, 7179, 7179, 7179, 7179, 6244, 0, 0
        x"0000",  -- 344 fw     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 345        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 346        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 347        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 348        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 349        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 350        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 351        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 352        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 353        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 354        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 355        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 356        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 357        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 358        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 359        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 360        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 361        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 362        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 363        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 364        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 365        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 366        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 367        0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 368        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 369        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 370        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 371        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 372        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 373        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 374        0, 0, 0, 0, 0, 0, 0, 0
        x"0000",  -- 375        0, 0, 0, 0, 0, 0, 0, 0
        x"8158",  -- 376 stfw   @st fw
        x"0000",  -- 377 aw     0
        x"0000",  -- 378 daw    0
        x"0000",  -- 379 p1     0
        x"0000",  -- 380 p2     0
        x"0000",  -- 381 d1     0
        x"0000",  -- 382 d2     0
        x"0000",  -- 383 ys     0
        x"0000",  -- 384 ym     0
        x"0000",  -- 385 ymg    0
        x"0000",  -- 386 mrg    0
        x"0000",  -- 387 mr     0
        x"0000",  -- 388 rpv    0
        x"0000",  -- 389 w0v    0
        x"0000",  -- 390 w2v    0
        x"0000",  -- 391 q2v    0
        x"0000",  -- 392 flo    0
        x"0000",  -- 393 wxv    0
        x"0000",  -- 394 hq     0
        x"0000",  -- 395 mrv    0
        x"0000",  -- 396 m0v    0
        x"0000",  -- 397 m1v    0
        x"0000",  -- 398 fv     0
        x"036A",  -- 399 c874   874, 1748
        x"06D4",  -- 400        874, 1748
        x"FFFF",  -- 401 mone   -1
        x"8000",  -- 402 cneg   16#8000#
        x"7FFF",  -- 403 c7fff  16#7FFF#
        x"3619",  -- 404 crn    13849
        x"0340",  -- 405 c832   832
        x"FD80",  -- 406 cm640  -640
        x"06A4",  -- 407 c1700  1700
        x"0680",  -- 408 c1664  1664
        x"08AD",  -- 409 c2221  2221
        x"0CCD",  -- 410 c3277  3277
        x"15C9",  -- 411 c5577  5577
        x"0E20",  -- 412 c3616  3616
        x"0FF0",  -- 413 c4080  4080
        x"1180",  -- 414 c4480  4480
        x"1F00",  -- 415 c7936  7936
        x"23D7",  -- 416 c9175  9175
        x"2666",  -- 417 c9830  9830
        x"3000",  -- 418 c12288 12288
        x"30C0",  -- 419 c12480 12480
        x"3200",  -- 420 c12800 12800
        x"3400",  -- 421 c13312 13312
        x"3800",  -- 422 c14336 14336
        x"399A",  -- 423 c14746 14746
        x"3D70",  -- 424 c15728 15728
        x"3FC0",  -- 425 c16320 16320
        x"3FFF",  -- 426 c16383 16383
        x"4634",  -- 427 c17972 17972
        x"4AB0",  -- 428 c19120 19120
        x"5366",  -- 429 c21350 21350
        x"55F0",  -- 430 c22000 22000
        x"599A",  -- 431 c22938 22938
        x"6000",  -- 432 c24576 24576
        x"6338",  -- 433 c25400 25400
        x"6D60",  -- 434 c28000 28000
        x"7878",  -- 435 c30840 30840
        x"799A",  -- 436 c31130 31130
        x"B0CC",  -- 437 cm20276 -20276
        x"B200",  -- 438 cm19968 -19968
        x"A000",  -- 439 cm24576 -24576
        x"B8E8",  -- 440 cm18200 -18200
        x"8EB8",  -- 441 cm29000 -29000
        x"4838",  -- 442 chue   @mul hueY[x]
        x"0948",  -- 443 clim   @ld lim[x]
        x"08AC",  -- 444 crw    @ld rows[x]
        x"1108",  -- 445 csin   @add sine
        x"0108",  -- 446 csil   @sine
        x"0128",  -- 447 cchn   @chain
        x"0135",  -- 448 ccab   @cable
        x"009C",  -- 449 main   ld   fc
        x"120B",  -- 450        add  <ft
        x"809C",  -- 451        st   fc
        x"8284",  -- 452        st   >fc
        x"020B",  -- 453        ld   <ft
        x"3601",  -- 454        sub  #1
        x"D1C9",  -- 455        jn   m0
        x"0601",  -- 456        ld   #1
        x"118F",  -- 457 m0     add  c874
        x"80A5",  -- 458        st   ks
        x"002F",  -- 459        ld   rn                  ; five times it and an odd number
        x"1206",  -- 460        add  <a
        x"1206",  -- 461        add  <a
        x"102F",  -- 462        add  rn
        x"1194",  -- 463        add  crn
        x"802F",  -- 464        st   rn
        x"C416",  -- 465        jmp  knobs               ; (further down: the last words of the store can't be written, and nothing there is)
        x"020A",  -- 466 layo   ld   <cls
        x"8310",  -- 467        st   >x
        x"0870",  -- 468        ld   dyt[x]
        x"807F",  -- 469        st   dy8
        x"5010",  -- 470        shr  8
        x"807E",  -- 471        st   dy
        x"020A",  -- 472        ld   <cls
        x"5002",  -- 473        shr  1
        x"8310",  -- 474        st   >x
        x"0894",  -- 475        ld   xo[x]
        x"8015",  -- 476        st   t
        x"1640",  -- 477        add  #64
        x"500A",  -- 478        shr  5
        x"8006",  -- 479        st   nc                  ; steps of 64 units
        x"007F",  -- 480        ld   dy8
        x"4890",  -- 481        mul  awm[x]
        x"5002",  -- 482        shr  1
        x"817A",  -- 483        st   daw
        x"0890",  -- 484        ld   awm[x]
        x"1206",  -- 485        add  <a
        x"8179",  -- 486        st   aw
        x"001F",  -- 487        ld   m
        x"3601",  -- 488        sub  #1
        x"1206",  -- 489        add  <a
        x"1206",  -- 490        add  <a
        x"11BC",  -- 491        add  crw
        x"81F5",  -- 492        st   r1
        x"020A",  -- 493        ld   <cls                ; (SD has rows of its own)
        x"3604",  -- 494        sub  #4
        x"D1F3",  -- 495        jn   ly1
        x"01F5",  -- 496        ld   r1
        x"1614",  -- 497        add  #20
        x"81F5",  -- 498        st   r1
        x"0603",  -- 499 ly1    ld   #3
        x"8310",  -- 500        st   >x
        x"0800",  -- 501 r1     ld   0[x]
        x"88A8",  -- 502        st   rw[x]
        x"8282",  -- 503        st   >row
        x"F1F5",  -- 504        dx   r1
        x"020A",  -- 505        ld   <cls                ; 720 lines: pixels half as wide again
        x"5002",  -- 506        shr  1
        x"3601",  -- 507        sub  #1
        x"D205",  -- 508        jn   ly2
        x"3601",  -- 509        sub  #1
        x"E205",  -- 510        jp   ly2
        x"0601",  -- 511        ld   #1
        x"8310",  -- 512        st   >x
        x"00A9",  -- 513        ld   rw+1
        x"5002",  -- 514        shr  1
        x"10A9",  -- 515        add  rw+1
        x"8282",  -- 516        st   >row
        x"0602",  -- 517 ly2    ld   #2
        x"8310",  -- 518        st   >x
        x"00AA",  -- 519        ld   rw+2
        x"307D",  -- 520        sub  fp
        x"8282",  -- 521        st   >row
        x"00AB",  -- 522        ld   rw+3
        x"5002",  -- 523        shr  1
        x"3015",  -- 524        sub  t
        x"80A6",  -- 525        st   rel0
        x"007F",  -- 526        ld   dy8                 ; two waves in the water, 118 and 47 units long (65536 a wave)
        x"4199",  -- 527        mul  c2221
        x"1206",  -- 528        add  <a
        x"1206",  -- 529        add  <a
        x"817D",  -- 530        st   d1
        x"007F",  -- 531        ld   dy8
        x"419B",  -- 532        mul  c5577
        x"1206",  -- 533        add  <a
        x"1206",  -- 534        add  <a
        x"817E",  -- 535        st   d2
        x"007E",  -- 536        ld   dy                  ; the street runs upside down, 1.75 times as tall
        x"5004",  -- 537        shr  2
        x"8015",  -- 538        st   t
        x"007E",  -- 539        ld   dy
        x"1206",  -- 540        add  <a
        x"3015",  -- 541        sub  t
        x"8099",  -- 542        st   dym
        x"1206",  -- 543        add  <a
        x"41B3",  -- 544        mul  c30840
        x"809A",  -- 545        st   dmr
        x"C44F",  -- 546        jmp  stage
        x"01BA",  -- 547 stgb   ld   chue
        x"849F",  -- 548        st   r6
        x"01BB",  -- 549        ld   clim
        x"848C",  -- 550        st   r9
        x"0208",  -- 551        ld   <s7
        x"D22F",  -- 552        jn   tb0
        x"01BA",  -- 553        ld   chue
        x"1608",  -- 554        add  #8
        x"849F",  -- 555        st   r6
        x"048C",  -- 556        ld   r9
        x"1608",  -- 557        add  #8
        x"848C",  -- 558        st   r9
        x"049F",  -- 559 tb0    ld   r6
        x"1610",  -- 560        add  #16
        x"84A6",  -- 561        st   r7
        x"1610",  -- 562        add  #16
        x"84AA",  -- 563        st   r8
        x"008D",  -- 564        ld   od                  ; much current also makes the colours paler, up to 12 %
        x"1206",  -- 565        add  <a
        x"41A8",  -- 566        mul  c15728
        x"8002",  -- 567        st   wh
        x"0605",  -- 568        ld   #5
        x"8310",  -- 569        st   >x
        x"0818",  -- 570 tube   ld   ph[x]
        x"10A5",  -- 571        add  ks
        x"D249",  -- 572        jn   tb1
        x"1192",  -- 573        add  cneg
        x"8818",  -- 574        st   ph[x]
        x"002F",  -- 575        ld   rn
        x"1206",  -- 576        add  <a
        x"1206",  -- 577        add  <a
        x"102F",  -- 578        add  rn
        x"1194",  -- 579        add  crn
        x"802F",  -- 580        st   rn
        x"002F",  -- 581        ld   rn
        x"5002",  -- 582        shr  1
        x"8820",  -- 583        st   rd[x]
        x"C24A",  -- 584        jmp  tb2
        x"8818",  -- 585 tb1    st   ph[x]
        x"0820",  -- 586 tb2    ld   rd[x]               ; on, an ember, dead
        x"303F",  -- 587        sub  ne
        x"D251",  -- 588        jn   ton
        x"3071",  -- 589        sub  dyt+1
        x"D253",  -- 590        jn   tem
        x"0600",  -- 591        ld   #0
        x"C257",  -- 592        jmp  tst
        x"01AA",  -- 593 ton    ld   c16383
        x"C257",  -- 594        jmp  tst
        x"002F",  -- 595 tem    ld   rn
        x"1820",  -- 596        add  rd[x]
        x"419A",  -- 597        mul  c3277
        x"119A",  -- 598        add  c3277
        x"3828",  -- 599 tst    sub  cu[x]
        x"5002",  -- 600        shr  1
        x"1828",  -- 601        add  cu[x]
        x"8828",  -- 602        st   cu[x]
        x"1206",  -- 603        add  <a
        x"1206",  -- 604        add  <a
        x"409E",  -- 605        mul  amp
        x"804F",  -- 606        st   i
        x"020E",  -- 607        ld   <x
        x"3605",  -- 608        sub  #5
        x"E284",  -- 609        jp   lit0                ; (the frame)
        x"0810",  -- 610        ld   lt[x]
        x"361F",  -- 611        sub  #31
        x"E26B",  -- 612        jp   tdark
        x"0209",  -- 613        ld   <s9
        x"E26D",  -- 614        jp   tb5
        x"020E",  -- 615        ld   <x
        x"301E",  -- 616        sub  f
        x"3047",  -- 617        sub  cn
        x"D26D",  -- 618        jn   tb5
        x"0600",  -- 619 tdark  ld   #0
        x"C283",  -- 620        jmp  tset
        x"020E",  -- 621 tb5    ld   <x
        x"302E",  -- 622        sub  bw
        x"D284",  -- 623        jn   lit0
        x"3601",  -- 624        sub  #1
        x"E284",  -- 625        jp   lit0
        x"008D",  -- 626        ld   od
        x"319A",  -- 627        sub  c3277
        x"D284",  -- 628        jn   lit0
        x"0027",  -- 629        ld   ep                  ; a flash, dark, two tries, back
        x"11B4",  -- 630        add  c31130
        x"D282",  -- 631        jn   bflash
        x"31A7",  -- 632        sub  c14746
        x"D26B",  -- 633        jn   tdark
        x"3197",  -- 634        sub  c1700
        x"D280",  -- 635        jn   btry
        x"3197",  -- 636        sub  c1700
        x"D26B",  -- 637        jn   tdark
        x"3197",  -- 638        sub  c1700
        x"E284",  -- 639        jp   lit0
        x"01A1",  -- 640 btry   ld   c9830
        x"C283",  -- 641        jmp  tset
        x"01B2",  -- 642 bflash ld   c28000
        x"804F",  -- 643 tset   st   i
        x"0868",  -- 644 lit0   ld   pa[x]
        x"8308",  -- 645        st   >ba
        x"008D",  -- 646        ld   od                  ; from 60 % of the slider on up to 2.5 times as much, as far as a number of 8 bits goes
        x"1206",  -- 647        add  <a
        x"41B1",  -- 648        mul  c25400
        x"1071",  -- 649        add  dyt+1
        x"404F",  -- 650        mul  i
        x"80A2",  -- 651        st   k
        x"0800",  -- 652 r9     ld   0[x]
        x"30A2",  -- 653        sub  k
        x"D290",  -- 654        jn   lit4
        x"0600",  -- 655        ld   #0
        x"10A2",  -- 656 lit4   add  k
        x"1206",  -- 657        add  <a
        x"1206",  -- 658        add  <a
        x"8015",  -- 659        st   t
        x"1206",  -- 660        add  <a
        x"80A3",  -- 661        st   j
        x"4002",  -- 662        mul  wh
        x"8016",  -- 663        st   u
        x"00A3",  -- 664        ld   j
        x"3016",  -- 665        sub  u
        x"8001",  -- 666        st   v
        x"0016",  -- 667        ld   u
        x"41AD",  -- 668        mul  c21350
        x"8016",  -- 669        st   u
        x"0001",  -- 670        ld   v
        x"4800",  -- 671 r6     mul  0[x]
        x"1016",  -- 672        add  u
        x"8304",  -- 673        st   >bd
        x"0016",  -- 674        ld   u                   ; (a little towards pink: without it red would burn out to yellow)
        x"5002",  -- 675        shr  1
        x"8016",  -- 676        st   u
        x"0001",  -- 677        ld   v
        x"4800",  -- 678 r7     mul  0[x]
        x"1016",  -- 679        add  u
        x"8304",  -- 680        st   >bd
        x"0001",  -- 681        ld   v
        x"4800",  -- 682 r8     mul  0[x]
        x"8304",  -- 683        st   >bd
        x"006F",  -- 684        ld   bst                 ; (a new bloom begins)
        x"E2B5",  -- 685        jp   lit1
        x"008D",  -- 686        ld   od                  ; (and its light further out more than that)
        x"41AF",  -- 687        mul  c22938
        x"11AC",  -- 688        add  c19120
        x"4015",  -- 689        mul  t
        x"1206",  -- 690        add  <a
        x"1206",  -- 691        add  <a
        x"8830",  -- 692        st   is[x]
        x"004F",  -- 693 lit1   ld   i
        x"31A7",  -- 694        sub  c14746
        x"D2B9",  -- 695        jn   lit2
        x"0600",  -- 696        ld   #0
        x"11A7",  -- 697 lit2   add  c14746
        x"8015",  -- 698        st   t
        x"00A2",  -- 699        ld   k                   ; (the white takes it all)
        x"1206",  -- 700        add  <a
        x"1206",  -- 701        add  <a
        x"4015",  -- 702        mul  t
        x"8304",  -- 703        st   >bd
        x"01A5",  -- 704        ld   c13312
        x"304F",  -- 705        sub  i
        x"E2C4",  -- 706        jp   lit3
        x"0600",  -- 707        ld   #0
        x"1206",  -- 708 lit3   add  <a
        x"1206",  -- 709        add  <a
        x"409F",  -- 710        mul  glz
        x"8304",  -- 711        st   >bd
        x"F23A",  -- 712        dx   tube
        x"0600",  -- 713        ld   #0
        x"8035",  -- 714        st   is+5
        x"06F0",  -- 715        ld   #240
        x"8308",  -- 716        st   >ba
        x"008E",  -- 717        ld   lit
        x"1206",  -- 718        add  <a
        x"41B6",  -- 719        mul  cm19968
        x"11A3",  -- 720        add  c12480
        x"8304",  -- 721        st   >bd
        x"008E",  -- 722        ld   lit
        x"4198",  -- 723        mul  c1664
        x"8304",  -- 724        st   >bd
        x"008E",  -- 725        ld   lit
        x"4196",  -- 726        mul  cm640
        x"8304",  -- 727        st   >bd
        x"008E",  -- 728        ld   lit                 ; the mirror's share of it
        x"1206",  -- 729        add  <a
        x"41B5",  -- 730        mul  cm20276
        x"11A2",  -- 731        add  c12288
        x"80A0",  -- 732        st   wdm
        x"006F",  -- 733        ld   bst
        x"E2F6",  -- 734        jp   bgo
        x"0601",  -- 735        ld   #1
        x"306E",  -- 736        sub  bk
        x"806E",  -- 737        st   bk
        x"0602",  -- 738        ld   #2
        x"806F",  -- 739        st   bst
        x"0191",  -- 740        ld   mone
        x"8083",  -- 741        st   bnew
        x"008D",  -- 742        ld   od                  ; its reach
        x"1206",  -- 743        add  <a
        x"108D",  -- 744        add  od
        x"41B9",  -- 745        mul  cm29000
        x"11B3",  -- 746        add  c30840
        x"8005",  -- 747        st   al
        x"00A8",  -- 748        ld   rw                  ; a letter's box: .14 .. .86 of its width
        x"41A0",  -- 749        mul  c9175
        x"8003",  -- 750        st   bl
        x"00A8",  -- 751        ld   rw
        x"3003",  -- 752        sub  bl
        x"3003",  -- 753        sub  bl
        x"8004",  -- 754        st   bx
        x"0178",  -- 755        ld   stfw
        x"1006",  -- 756        add  nc
        x"8007",  -- 757        st   fend
        x"008E",  -- 758 bgo    ld   lit
        x"5018",  -- 759        shr  12
        x"1206",  -- 760        add  <a
        x"106E",  -- 761        add  bk
        x"8301",  -- 762        st   >fg
        x"020C",  -- 763        ld   <w
        x"8310",  -- 764        st   >x
        x"008D",  -- 765        ld   od
        x"1206",  -- 766        add  <a
        x"41B8",  -- 767        mul  cm18200
        x"11A1",  -- 768        add  c9830
        x"8015",  -- 769        st   t
        x"007F",  -- 770        ld   dy8
        x"4015",  -- 771        mul  t
        x"80A1",  -- 772        st   kh
        x"008D",  -- 773        ld   od
        x"1206",  -- 774        add  <a
        x"1206",  -- 775        add  <a
        x"48DE",  -- 776        mul  h1[x]
        x"18DC",  -- 777        add  h0[x]
        x"8067",  -- 778        st   hh
        x"007E",  -- 779        ld   dy
        x"4192",  -- 780        mul  cneg
        x"817F",  -- 781        st   ys
        x"0600",  -- 782        ld   #0
        x"8183",  -- 783        st   mr
        x"007C",  -- 784        ld   pf+4                ; (16384)
        x"818E",  -- 785        st   fv
        x"019E",  -- 786        ld   c4480
        x"8189",  -- 787        st   wxv
        x"00A5",  -- 788        ld   ks                  ; the waves travel against each other, 2.5 and 3.7 s a wave
        x"5002",  -- 789        shr  1
        x"105F",  -- 790        add  pw
        x"805F",  -- 791        st   pw
        x"817B",  -- 792        st   p1
        x"00A5",  -- 793        ld   ks
        x"41AE",  -- 794        mul  c22000
        x"1057",  -- 795        add  pw2
        x"8057",  -- 796        st   pw2
        x"817C",  -- 797        st   p2
        x"00E7",  -- 798        ld   gy+1
        x"8181",  -- 799        st   ymg
        x"019F",  -- 800        ld   c7936
        x"8182",  -- 801        st   mrg
        x"C39A",  -- 802        jmp  line
        x"006F",  -- 803 bg     ld   bst
        x"D39A",  -- 804        jn   line
        x"018E",  -- 805        ld   fv                  ; (not in the wet street: those lines have enough to do)
        x"31AA",  -- 806        sub  c16383
        x"D39A",  -- 807        jn   line
        x"0083",  -- 808        ld   bnew
        x"D36E",  -- 809        jn   bset
        x"0087",  -- 810        ld   bd
        x"D352",  -- 811        jn   bback
        x"009B",  -- 812        ld   rel
        x"1640",  -- 813        add  #64
        x"809B",  -- 814        st   rel
        x"30A8",  -- 815        sub  rw
        x"D335",  -- 816        jn   bf1
        x"809B",  -- 817        st   rel
        x"008F",  -- 818        ld   bj
        x"1601",  -- 819        add  #1
        x"808F",  -- 820        st   bj
        x"0600",  -- 821 bf1    ld   #0
        x"8015",  -- 822        st   t
        x"009B",  -- 823        ld   rel
        x"3003",  -- 824        sub  bl
        x"D341",  -- 825        jn   bf2
        x"3004",  -- 826        sub  bx
        x"E341",  -- 827        jp   bf2
        x"008F",  -- 828        ld   bj
        x"8310",  -- 829        st   >x
        x"0830",  -- 830        ld   is[x]
        x"4800",  -- 831 bp1    mul  0[x]
        x"8015",  -- 832        st   t
        x"0015",  -- 833 bf2    ld   t
        x"1098",  -- 834        add  bf
        x"308B",  -- 835        sub  bv
        x"8015",  -- 836        st   t
        x"0005",  -- 837        ld   al
        x"4015",  -- 838        mul  t
        x"108B",  -- 839        add  bv
        x"808B",  -- 840        st   bv
        x"8000",  -- 841 bp2    st   0
        x"0549",  -- 842        ld   bp2
        x"1601",  -- 843        add  #1
        x"8549",  -- 844        st   bp2
        x"3007",  -- 845        sub  fend
        x"D39A",  -- 846        jn   line
        x"0191",  -- 847        ld   mone
        x"8087",  -- 848        st   bd
        x"C39A",  -- 849        jmp  line
        x"0000",  -- 850 bback,bp3 ld   0
        x"308B",  -- 851        sub  bv
        x"8015",  -- 852        st   t
        x"00A7",  -- 853        ld   wa
        x"8308",  -- 854        st   >ba
        x"3602",  -- 855        sub  #2
        x"80A7",  -- 856        st   wa
        x"0005",  -- 857        ld   al
        x"4015",  -- 858        mul  t
        x"108B",  -- 859        add  bv
        x"8304",  -- 860        st   >bd
        x"8015",  -- 861        st   t
        x"108B",  -- 862        add  bv                  ; the column beside it: half way to the one before
        x"5002",  -- 863        shr  1
        x"8304",  -- 864        st   >bd
        x"0015",  -- 865        ld   t
        x"808B",  -- 866        st   bv
        x"0552",  -- 867        ld   bp3
        x"3601",  -- 868        sub  #1
        x"8552",  -- 869        st   bp3
        x"3178",  -- 870        sub  stfw
        x"1192",  -- 871        add  cneg
        x"E39A",  -- 872        jp   line
        x"0191",  -- 873        ld   mone
        x"8083",  -- 874        st   bnew
        x"106F",  -- 875        add  bst
        x"806F",  -- 876        st   bst
        x"C39A",  -- 877        jmp  line
        x"006F",  -- 878 bset   ld   bst                 ; the next colour
        x"1206",  -- 879        add  <a
        x"1206",  -- 880        add  <a
        x"1206",  -- 881        add  <a
        x"1206",  -- 882        add  <a
        x"149F",  -- 883        add  r6
        x"853F",  -- 884        st   bp1
        x"857A",  -- 885        st   bp4
        x"0606",  -- 886        ld   #6                  ; much current floods the whole street: a colour of its own
        x"8310",  -- 887        st   >x
        x"008D",  -- 888        ld   od
        x"1206",  -- 889        add  <a
        x"4800",  -- 890 bp4    mul  0[x]
        x"8098",  -- 891        st   bf
        x"0178",  -- 892        ld   stfw
        x"8549",  -- 893        st   bp2
        x"1006",  -- 894        add  nc
        x"3601",  -- 895        sub  #1
        x"1192",  -- 896        add  cneg
        x"8552",  -- 897        st   bp3
        x"0601",  -- 898        ld   #1
        x"306E",  -- 899        sub  bk
        x"1206",  -- 900        add  <a
        x"1206",  -- 901        add  <a
        x"106F",  -- 902        add  bst                 ; 4 (1 - shown) + colour: x 64
        x"1206",  -- 903        add  <a
        x"1206",  -- 904        add  <a
        x"1206",  -- 905        add  <a
        x"1206",  -- 906        add  <a
        x"1206",  -- 907        add  <a
        x"1206",  -- 908        add  <a
        x"1006",  -- 909        add  nc
        x"1006",  -- 910        add  nc
        x"3602",  -- 911        sub  #2
        x"80A7",  -- 912        st   wa
        x"0600",  -- 913        ld   #0
        x"808B",  -- 914        st   bv
        x"8087",  -- 915        st   bd
        x"8083",  -- 916        st   bnew
        x"001E",  -- 917        ld   f
        x"808F",  -- 918        st   bj
        x"00A6",  -- 919        ld   rel0
        x"3640",  -- 920        sub  #64
        x"809B",  -- 921        st   rel
        x"020C",  -- 922 line   ld   <w
        x"8310",  -- 923        st   >x
        x"017F",  -- 924        ld   ys
        x"107E",  -- 925        add  dy
        x"817F",  -- 926        st   ys
        x"38E6",  -- 927        sub  gy[x]
        x"D3D9",  -- 928        jn   air
        x"0181",  -- 929        ld   ymg
        x"3099",  -- 930        sub  dym
        x"8181",  -- 931        st   ymg
        x"8180",  -- 932        st   ym
        x"0183",  -- 933        ld   mr                  ; (mixed from line to line, or its 32 steps would show as bands)
        x"1194",  -- 934        add  crn
        x"8183",  -- 935        st   mr
        x"500E",  -- 936        shr  7
        x"1180",  -- 937        add  ym
        x"119C",  -- 938        add  c3616
        x"818E",  -- 939        st   fv
        x"0640",  -- 940        ld   #64
        x"8188",  -- 941        st   flo
        x"0179",  -- 942        ld   aw
        x"117A",  -- 943        add  daw
        x"8179",  -- 944        st   aw
        x"017B",  -- 945        ld   p1
        x"117D",  -- 946        add  d1
        x"817B",  -- 947        st   p1
        x"017B",  -- 948        ld   p1
        x"5014",  -- 949        shr  10
        x"11BD",  -- 950        add  csin
        x"85C1",  -- 951        st   r13
        x"017C",  -- 952        ld   p2
        x"317E",  -- 953        sub  d2
        x"817C",  -- 954        st   p2
        x"017C",  -- 955        ld   p2
        x"5014",  -- 956        shr  10
        x"11BE",  -- 957        add  csil
        x"85BF",  -- 958        st   r14
        x"0000",  -- 959 r14    ld   0                   ; the short one half as high
        x"5002",  -- 960        shr  1
        x"1000",  -- 961 r13    add  0
        x"8015",  -- 962        st   t
        x"0179",  -- 963        ld   aw
        x"4015",  -- 964        mul  t
        x"119E",  -- 965        add  c4480
        x"8189",  -- 966        st   wxv
        x"0182",  -- 967        ld   mrg
        x"309A",  -- 968        sub  dmr
        x"8182",  -- 969        st   mrg
        x"E3CC",  -- 970        jp   gr1
        x"0600",  -- 971        ld   #0
        x"818B",  -- 972 gr1    st   mrv
        x"020D",  -- 973        ld   <af
        x"40A0",  -- 974        mul  wdm
        x"1206",  -- 975        add  <a
        x"818D",  -- 976        st   m1v
        x"00A0",  -- 977        ld   wdm
        x"318D",  -- 978        sub  m1v
        x"818C",  -- 979        st   m0v
        x"0067",  -- 980        ld   hh
        x"40A1",  -- 981        mul  kh
        x"1206",  -- 982        add  <a
        x"1067",  -- 983        add  hh
        x"C40D",  -- 984        jmp  hup
        x"017F",  -- 985 air    ld   ys
        x"8180",  -- 986        st   ym
        x"38E2",  -- 987        sub  ftop[x]
        x"E3E9",  -- 988        jp   ar1
        x"0183",  -- 989        ld   mr
        x"107E",  -- 990        add  dy
        x"8183",  -- 991        st   mr
        x"3195",  -- 992        sub  c832
        x"D3E3",  -- 993        jn   ar0
        x"8183",  -- 994        st   mr
        x"0183",  -- 995 ar0    ld   mr
        x"500C",  -- 996        shr  6
        x"11BF",  -- 997        add  cchn
        x"85E7",  -- 998        st   r15
        x"0000",  -- 999 r15    ld   0
        x"C3F4",  -- 1000        jmp  ar3
        x"38E4",  -- 1001 ar1    sub  cab[x]
        x"D3F3",  -- 1002        jn   ar2
        x"37A0",  -- 1003        sub  #416
        x"E3F3",  -- 1004        jp   ar2
        x"17A0",  -- 1005        add  #416
        x"500A",  -- 1006        shr  5
        x"11C0",  -- 1007        add  ccab
        x"85F1",  -- 1008        st   r16
        x"0000",  -- 1009 r16    ld   0
        x"C3F4",  -- 1010        jmp  ar3
        x"0600",  -- 1011 ar2    ld   #0
        x"8188",  -- 1012 ar3    st   flo
        x"017F",  -- 1013        ld   ys
        x"319C",  -- 1014        sub  c3616
        x"D3FE",  -- 1015        jn   ar4
        x"1206",  -- 1016        add  <a
        x"41B3",  -- 1017        mul  c30840
        x"818B",  -- 1018        st   mrv
        x"0188",  -- 1019        ld   flo
        x"1680",  -- 1020        add  #128
        x"8188",  -- 1021        st   flo
        x"017F",  -- 1022 ar4    ld   ys
        x"38E0"   -- 1023        sub  yb[x]
        -- >>>
    );
    signal r_p2 : t_r16 := (                                 -- words 1024 .. 1279: only instructions
        -- <<< and the rest
        x"D40A",  -- 1024        jn   ar5
        x"0188",  -- 1025        ld   flo
        x"1608",  -- 1026        add  #8
        x"8188",  -- 1027        st   flo
        x"0067",  -- 1028        ld   hh
        x"40A1",  -- 1029        mul  kh
        x"8015",  -- 1030        st   t
        x"0067",  -- 1031        ld   hh
        x"3015",  -- 1032        sub  t
        x"C413",  -- 1033        jmp  hset
        x"0067",  -- 1034 ar5    ld   hh
        x"40A1",  -- 1035        mul  kh
        x"1067",  -- 1036        add  hh
        x"8015",  -- 1037 hup    st   t
        x"3193",  -- 1038        sub  c7fff
        x"D412",  -- 1039        jn   hup1
        x"0193",  -- 1040        ld   c7fff
        x"8015",  -- 1041        st   t
        x"0015",  -- 1042 hup1   ld   t
        x"8067",  -- 1043 hset   st   hh
        x"818A",  -- 1044        st   hq
        x"C4B6",  -- 1045        jmp  sign
        x"0607",  -- 1046 knobs  ld   #7
        x"8310",  -- 1047        st   >x
        x"0A00",  -- 1048 hold   ld   <k1[x]
        x"3808",  -- 1049        sub  h[x]
        x"E41E",  -- 1050        jp   hold1
        x"8015",  -- 1051        st   t
        x"0600",  -- 1052        ld   #0
        x"3015",  -- 1053        sub  t
        x"3680",  -- 1054 hold1  sub  #128
        x"D422",  -- 1055        jn   hold2
        x"0A00",  -- 1056        ld   <k1[x]
        x"8808",  -- 1057        st   h[x]
        x"F418",  -- 1058 hold2  dx   hold
        x"000D",  -- 1059        ld   h+5                 ; camera strength in 64 steps, and what is left
        x"1700",  -- 1060        add  #256
        x"8290",  -- 1061        st   >cam
        x"0193",  -- 1062        ld   c7fff
        x"300D",  -- 1063        sub  h+5
        x"1700",  -- 1064        add  #256
        x"8288",  -- 1065        st   >nc
        x"000F",  -- 1066        ld   h+7                 ; the slider glides
        x"3017",  -- 1067        sub  p
        x"5006",  -- 1068        shr  3
        x"1017",  -- 1069        add  p
        x"8017",  -- 1070        st   p
        x"0191",  -- 1071 signs  ld   mone
        x"8026",  -- 1072        st   l
        x"0600",  -- 1073        ld   #0
        x"801E",  -- 1074        st   f
        x"807D",  -- 1075        st   fp
        x"0604",  -- 1076        ld   #4
        x"8310",  -- 1077        st   >x
        x"0808",  -- 1078 sg     ld   h[x]
        x"5014",  -- 1079        shr  10
        x"8810",  -- 1080        st   lt[x]
        x"8302",  -- 1081        st   >gl
        x"361F",  -- 1082        sub  #31
        x"E444",  -- 1083        jp   sg1
        x"020E",  -- 1084        ld   <x
        x"801E",  -- 1085        st   f
        x"0878",  -- 1086        ld   pf[x]
        x"807D",  -- 1087        st   fp
        x"0026",  -- 1088        ld   l
        x"E444",  -- 1089        jp   sg1
        x"020E",  -- 1090        ld   <x
        x"8026",  -- 1091        st   l
        x"F436",  -- 1092 sg1    dx   sg
        x"061F",  -- 1093        ld   #31
        x"8302",  -- 1094        st   >gl
        x"0026",  -- 1095        ld   l
        x"E44A",  -- 1096        jp   sg2
        x"0600",  -- 1097        ld   #0
        x"1601",  -- 1098 sg2    add  #1
        x"8281",  -- 1099        st   >m
        x"301E",  -- 1100        sub  f
        x"801F",  -- 1101        st   m
        x"C1D2",  -- 1102        jmp  layo
        x"0602",  -- 1103 stage  ld   #2
        x"8310",  -- 1104        st   >x
        x"0017",  -- 1105 ss     ld   p
        x"3880",  -- 1106        sub  sa[x]
        x"E455",  -- 1107        jp   ss1
        x"0600",  -- 1108        ld   #0
        x"8015",  -- 1109 ss1    st   t
        x"3884",  -- 1110        sub  sr[x]
        x"D45A",  -- 1111        jn   ss2
        x"0884",  -- 1112        ld   sr[x]
        x"8015",  -- 1113        st   t
        x"0015",  -- 1114 ss2    ld   t
        x"1206",  -- 1115        add  <a
        x"1206",  -- 1116        add  <a
        x"4888",  -- 1117        mul  sm[x]
        x"8015",  -- 1118        st   t
        x"1206",  -- 1119        add  <a
        x"1206",  -- 1120        add  <a
        x"4015",  -- 1121        mul  t
        x"8016",  -- 1122        st   u
        x"01B0",  -- 1123        ld   c24576
        x"3015",  -- 1124        sub  t
        x"8015",  -- 1125        st   t
        x"0016",  -- 1126        ld   u
        x"1206",  -- 1127        add  <a
        x"1206",  -- 1128        add  <a
        x"4015",  -- 1129        mul  t
        x"1206",  -- 1130        add  <a
        x"888C",  -- 1131        st   need[x]
        x"F451",  -- 1132        dx   ss
        x"008C",  -- 1133        ld   need                ; current of a tube that is on
        x"1206",  -- 1134        add  <a
        x"31A9",  -- 1135        sub  c16320
        x"803F",  -- 1136        st   ne
        x"008C",  -- 1137        ld   need
        x"41B0",  -- 1138        mul  c24576
        x"11A1",  -- 1139        add  c9830
        x"809E",  -- 1140        st   amp
        x"008E",  -- 1141        ld   lit                 ; the switch-on: whole a little above 0
        x"37FF",  -- 1142        sub  #511
        x"D479",  -- 1143        jn   on1
        x"0600",  -- 1144        ld   #0
        x"17FF",  -- 1145 on1    add  #511
        x"1206",  -- 1146        add  <a
        x"1206",  -- 1147        add  <a
        x"1206",  -- 1148        add  <a
        x"1206",  -- 1149        add  <a
        x"1206",  -- 1150        add  <a
        x"1206",  -- 1151        add  <a
        x"1206",  -- 1152        add  <a
        x"409E",  -- 1153        mul  amp
        x"809E",  -- 1154        st   amp
        x"008D",  -- 1155        ld   od
        x"1206",  -- 1156        add  <a
        x"41AB",  -- 1157        mul  c17972
        x"11AA",  -- 1158        add  c16383
        x"8015",  -- 1159        st   t
        x"009E",  -- 1160        ld   amp
        x"1206",  -- 1161        add  <a
        x"4015",  -- 1162        mul  t
        x"1206",  -- 1163        add  <a
        x"809E",  -- 1164        st   amp
        x"002F",  -- 1165        ld   rn                  ; a hum
        x"D493",  -- 1166        jn   hum
        x"008D",  -- 1167        ld   od
        x"500C",  -- 1168        shr  6
        x"109E",  -- 1169        add  amp
        x"809E",  -- 1170        st   amp
        x"008E",  -- 1171 hum    ld   lit                 ; unlit glass gets darker with the room
        x"41B7",  -- 1172        mul  cm24576
        x"11AA",  -- 1173        add  c16383
        x"809F",  -- 1174        st   glz
        x"008D",  -- 1175        ld   od
        x"1071",  -- 1176        add  dyt+1
        x"40A5",  -- 1177        mul  ks
        x"1027",  -- 1178        add  ep
        x"D4A3",  -- 1179        jn   ev1
        x"8015",  -- 1180        st   t
        x"002F",  -- 1181        ld   rn
        x"401F",  -- 1182        mul  m
        x"101E",  -- 1183        add  f
        x"802E",  -- 1184        st   bw
        x"0015",  -- 1185        ld   t
        x"1192",  -- 1186        add  cneg
        x"8027",  -- 1187 ev1    st   ep
        x"00A5",  -- 1188        ld   ks                  ; the chase: 2.4 steps a second
        x"5002",  -- 1189        shr  1
        x"10A5",  -- 1190        add  ks
        x"109D",  -- 1191        add  cp
        x"D4B4",  -- 1192        jn   ch2
        x"8015",  -- 1193        st   t
        x"0047",  -- 1194        ld   cn
        x"1601",  -- 1195        add  #1
        x"8047",  -- 1196        st   cn
        x"301F",  -- 1197        sub  m
        x"3603",  -- 1198        sub  #3
        x"D4B2",  -- 1199        jn   ch1
        x"0600",  -- 1200        ld   #0
        x"8047",  -- 1201        st   cn
        x"0015",  -- 1202 ch1    ld   t
        x"1192",  -- 1203        add  cneg
        x"809D",  -- 1204 ch2    st   cp
        x"C223",  -- 1205        jmp  stgb
        x"0180",  -- 1206 sign   ld   ym
        x"38D4",  -- 1207        sub  ytop[x]
        x"D4CA",  -- 1208        jn   rout
        x"1206",  -- 1209        add  <a
        x"1206",  -- 1210        add  <a
        x"48D6",  -- 1211        mul  kr[x]
        x"31A6",  -- 1212        sub  c14336
        x"E4CA",  -- 1213        jp   rout
        x"11A4",  -- 1214        add  c12800
        x"8184",  -- 1215        st   rpv
        x"020D",  -- 1216        ld   <af
        x"8015",  -- 1217        st   t
        x"4015",  -- 1218        mul  t
        x"8186",  -- 1219        st   w2v
        x"0193",  -- 1220        ld   c7fff
        x"3015",  -- 1221        sub  t
        x"8015",  -- 1222        st   t
        x"4015",  -- 1223        mul  t
        x"8185",  -- 1224        st   w0v
        x"C4CC",  -- 1225        jmp  rok
        x"01A2",  -- 1226 rout   ld   c12288
        x"8184",  -- 1227        st   rpv
        x"0180",  -- 1228 rok    ld   ym
        x"38D8",  -- 1229        sub  cy[x]
        x"E4D2",  -- 1230        jp   qd1
        x"8015",  -- 1231        st   t
        x"0600",  -- 1232        ld   #0
        x"3015",  -- 1233        sub  t
        x"38DA",  -- 1234 qd1    sub  fq[x]
        x"E4D5",  -- 1235        jp   qd2
        x"0600",  -- 1236        ld   #0
        x"8015",  -- 1237 qd2    st   t
        x"319D",  -- 1238        sub  c4080
        x"D4DA",  -- 1239        jn   qd3
        x"019D",  -- 1240        ld   c4080
        x"8015",  -- 1241        st   t
        x"0015",  -- 1242 qd3    ld   t
        x"1206",  -- 1243        add  <a
        x"1206",  -- 1244        add  <a
        x"1206",  -- 1245        add  <a
        x"8015",  -- 1246        st   t
        x"1206",  -- 1247        add  <a
        x"4015",  -- 1248        mul  t
        x"1206",  -- 1249        add  <a
        x"8187",  -- 1250        st   q2v
        x"0184",  -- 1251        ld   rpv
        x"8244",  -- 1252        st   >lr
        x"0185",  -- 1253        ld   w0v
        x"8242",  -- 1254        st   >w0
        x"0186",  -- 1255        ld   w2v
        x"8241",  -- 1256        st   >w2
        x"0187",  -- 1257        ld   q2v
        x"8230",  -- 1258        st   >q2
        x"0188",  -- 1259        ld   flo
        x"8224",  -- 1260        st   >fl
        x"0189",  -- 1261        ld   wxv
        x"8228",  -- 1262        st   >wx
        x"018A",  -- 1263        ld   hq
        x"8222",  -- 1264        st   >h
        x"018C",  -- 1265        ld   m0v
        x"8221",  -- 1266        st   >m0
        x"018D",  -- 1267        ld   m1v
        x"8218",  -- 1268        st   >m1
        x"018B",  -- 1269        ld   mrv
        x"8214",  -- 1270        st   >mr
        x"018E",  -- 1271        ld   fv
        x"8212",  -- 1272        st   >ff
        x"017F",  -- 1273        ld   ys
        x"1206",  -- 1274        add  <a
        x"117F",  -- 1275        add  ys
        x"8211",  -- 1276        st   >oy
        x"C323",  -- 1277        jmp  bg
        others => x"0000"
        -- >>>
    );
    ---------------------------------------------------------------------------
    signal s_lvq  : std_logic_vector(31 downto 0) := (others => '0');
    signal s_blq  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_miq  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_g0q, s_g1q, s_g2q : std_logic_vector(3 downto 0) := (others => '0');
    signal s_tlq, s_tfq : std_logic_vector(15 downto 0) := (others => '0');
    signal s_rtq  : std_logic_vector(7 downto 0) := (others => '0');
    signal s_pmq, s_p2q : std_logic_vector(15 downto 0) := (others => '0');

    attribute no_rw_check : boolean;
    attribute no_rw_check of r_lv : signal is true;
    attribute no_rw_check of r_bl : signal is true;
    attribute no_rw_check of r_mi : signal is true;
    attribute no_rw_check of r_g0 : signal is true;
    attribute no_rw_check of r_g1 : signal is true;
    attribute no_rw_check of r_g2 : signal is true;
    attribute no_rw_check of r_tl : signal is true;
    attribute no_rw_check of r_tf : signal is true;
    attribute no_rw_check of r_rt : signal is true;
    attribute no_rw_check of r_pm : signal is true;

    ---------------------------------------------------------------------------
    -- Timing class
    ---------------------------------------------------------------------------
    signal s_tid  : std_logic_vector(3 downto 0) := (others => '0');
    signal s_vc   : std_logic_vector(1 downto 0) := "00";            -- lines a frame: 1080 / 720 / 576 / 480
    signal s_il   : std_logic := '0';                                -- interlaced: half the lines a field
    signal s_slow : std_logic := '0';                                -- 24 .. 30 fields a second (else 50 / 60)
    signal s_vstep : unsigned(2 downto 0) := "010";                  -- units a pixel, in halves
    signal s_wm1  : unsigned(10 downto 0) := to_unsigned(1919, 11);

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
    signal s_av   : std_logic := '0';                                -- avid at t5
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
    signal l0_x, l1_x, l2_x : std_logic := '0';
    signal l0_c, l2_c, l3_c : signed(8 downto 0) := (others => '0');
    signal l1_ca  : signed(11 downto 0) := (others => '0');
    signal l1_cb  : signed(12 downto 0) := (others => '0');
    signal l1_d   : signed(10 downto 0) := (others => '0');
    signal l2_pa  : signed(13 downto 0) := (others => '0');
    signal l2_pb  : signed(14 downto 0) := (others => '0');
    constant s_ow : unsigned(9 downto 0) := to_unsigned(300, 10);    -- its own scene: a dark wall
    signal l_y    : unsigned(9 downto 0) := (others => '0');
    signal l_u, l_v : signed(8 downto 0) := (others => '0');

    -- the processor
    signal c_on   : std_logic := '0';
    signal c_ph   : unsigned(1 downto 0) := "00";
    signal c_pc   : unsigned(C_PMA downto 0) := (others => '0');
    signal c_p2   : std_logic := '0';
    signal c_ir   : std_logic_vector(15 downto 0) := (others => '0');
    signal c_ad, c_ra : unsigned(C_PMA - 1 downto 0);
    signal c_xr   : std_logic_vector(2 downto 0) := "000";
    signal c_in, c_m : std_logic_vector(15 downto 0) := (others => '0');
    signal c_a    : signed(16 downto 0) := (others => '0');
    signal c_qq   : unsigned(15 downto 0) := (others => '0');
    signal c_cnt  : unsigned(5 downto 0) := (others => '0');
    signal c_we, c_ow, c_ex, c_mu, c_dx : std_logic := '0';
    signal c_lo, c_wo : std_logic := '0';                            -- a line, its word is over and the next one's numbers may come
    signal w_x, w_ba, w_bd, w_gl, w_fg, w_cam, w_nc, w_fc, w_row, w_m : std_logic;
    signal w_lr, w_w0, w_w2, w_q2, w_wx, w_fl, w_h, w_m0, w_m1, w_mr, w_ff, w_oy : std_logic;

    -- what it hands out: for a field
    signal s_cam  : unsigned(6 downto 0) := to_unsigned(64, 7);      -- camera strength, 0 .. 64
    signal s_nc   : unsigned(6 downto 0) := (others => '0');         -- 64 - that
    signal s_fc   : unsigned(12 downto 0) := (others => '0');        -- time, 1/60 s
    signal k_bk   : std_logic := '0';                                -- the half of r_bl that is shown
    signal k_of   : unsigned(2 downto 0) := (others => '0');         -- light the wall has of its own
    signal k_st   : unsigned(15 downto 0) := (others => '0');        -- cells a pixel, 0.16
    signal k_fr   : unsigned(15 downto 2) := (others => '0');        -- the cell at the first pixel, 8.6
    signal k_pw   : unsigned(10 downto 0) := (others => '0');        -- half the frame less its corner, in halves
    signal k_kx   : std_logic_vector(1 downto 0) := "00";            -- one over a cell's width: x 18, 24, 30
    signal k_m    : unsigned(2 downto 0) := "001";                   -- the last sign's place + 1
    signal b_wa   : unsigned(8 downto 0) := (others => '0');
    signal b_wd   : std_logic_vector(7 downto 0) := (others => '0');
    signal b_we   : std_logic := '0';
    -- for a line
    signal k_lr   : unsigned(4 downto 0) := "11000";                 -- the first of three rows of cells
    signal k_v    : unsigned(4 downto 0) := (others => '0');         -- how far down in the middle one
    signal k_w0, k_w2 : unsigned(5 downto 0) := (others => '0');     -- weights of the first and the third
    signal k_q2   : unsigned(15 downto 0) := (others => '1');        -- square of the distance from the frame's corner, down
    signal k_wx   : unsigned(5 downto 0) := to_unsigned(17, 6);      -- s_x when the walk starts
    signal k_fl   : std_logic_vector(15 downto 0) := (others => '0');
    signal k_h    : unsigned(7 downto 0) := (others => '0');         -- the reach of the light at this line
    signal k_m0, k_m1 : unsigned(7 downto 0) := (others => '0');     -- the mirror's two rows
    signal k_mr   : unsigned(3 downto 0) := (others => '0');
    signal k_ff   : unsigned(4 downto 0) := "10000";                 -- the wet street x this / 32
    signal k_oy   : unsigned(11 downto 0) := (others => '0');
    alias  k_gr   : std_logic is k_fl(6);                            -- the wet street

    -- the walk along the word
    signal f_x    : signed(12 downto 0) := (others => '0');          -- t28: from the middle of the screen, halves
    signal p_pos  : unsigned(23 downto 0) := (others => '0');        -- t23: cell (sign, place in it), 16 bits below the point
    signal p_run  : std_logic := '0';
    signal p_ce   : std_logic_vector(26 downto 23) := (others => '0');   -- the first pixel of a cell
    signal p_go   : std_logic_vector(27 downto 23) := (others => '0');
    signal p_f    : std_logic_vector(2 downto 1) := (others => '0');
    signal p_rc   : unsigned(2 downto 0) := "000";                   -- signs fetched so far
    signal p_ring : std_logic_vector(29 downto 0) := (others => '1');
    signal p_ga   : unsigned(11 downto 0) := (others => '0');
    signal p_gr   : unsigned(4 downto 0) := (others => '0');
    signal p_gb, p_gb2 : unsigned(1 downto 0) := "00";
    signal p_gn   : unsigned(3 downto 0) := (others => '0');
    signal p_s    : std_logic_vector(5 downto 1) := (others => '0');     -- p_s(n): the first cell of the three is n clocks after its address was made
    signal p_s6   : std_logic := '0';
    signal p_w    : signed(7 downto 0) := (others => '0');
    signal p_w1   : unsigned(7 downto 0) := (others => '0');
    signal p_t    : signed(6 downto 0) := (others => '0');
    signal p_t1   : signed(6 downto 0) := (others => '0');
    signal p_pv   : signed(11 downto 0) := (others => '0');
    signal p_pt   : signed(10 downto 0) := (others => '0');
    signal p_nv   : unsigned(11 downto 0) := (others => '0');
    signal p_nt   : signed(10 downto 0) := (others => '0');
    type t_u is array (natural range <>) of unsigned(5 downto 0);
    signal p_u    : t_u(24 to 30) := (others => (others => '0'));

    -- across
    signal a25, b25, c25 : unsigned(9 downto 0) := (others => '0');      -- the field in three columns, 1/64
    signal a27t, b27t, c27t : signed(8 downto 0) := (others => '0');     -- its slope down, 1/16 a cell
    signal d26_a, d26_b : signed(10 downto 0) := (others => '0');
    signal m26, b26 : unsigned(10 downto 0) := (others => '0');
    signal d27_a, d27_b, q27_a, q27_b, q28_a, q28_b : signed(11 downto 0) := (others => '0');
    signal t28_m, t28_e : signed(9 downto 0) := (others => '0');
    signal t29_s  : signed(9 downto 0) := (others => '0');
    signal s29, q29, s30, v30, v31, v32 : signed(11 downto 0) := (others => '0');
    signal g30_x, g30_y : unsigned(7 downto 0) := (others => '0');
    signal g31_x, g31_y : unsigned(8 downto 0) := (others => '0');
    signal g32_h, g32_l, g33_h, g33_g : unsigned(8 downto 0) := (others => '0');
    signal g34    : unsigned(6 downto 0) := (others => '0');
    signal n30_x, n30_y, n31_x, n31_y : std_logic := '0';
    signal n_hz, n_sg : std_logic_vector(37 downto 32) := (others => '0');   -- the tube runs across; the field falls that way
    signal v33, v34, v35 : unsigned(7 downto 0) := (others => '0');
    signal n_in   : std_logic_vector(37 downto 33) := (others => '0');
    signal r35    : unsigned(6 downto 0) := (others => '0');
    signal d36_a  : signed(11 downto 0) := (others => '0');
    signal d36_b  : signed(12 downto 0) := (others => '0');
    signal d_d4   : unsigned(7 downto 0) := (others => '0');             -- t37: distance from the middle line, quarters of a unit

    -- the frame
    signal f29    : unsigned(11 downto 0) := (others => '0');
    signal f30, f31c : signed(12 downto 0) := (others => '0');
    signal f31_n  : unsigned(8 downto 0) := (others => '1');
    signal f31    : unsigned(8 downto 0) := (others => '0');
    signal f32_a  : signed(13 downto 0) := (others => '0');
    signal f32_b  : signed(14 downto 0) := (others => '0');
    signal f33    : unsigned(15 downto 0) := (others => '0');
    signal f34    : unsigned(16 downto 0) := (others => '0');
    signal f35    : unsigned(8 downto 0) := (others => '0');
    signal f_q37  : std_logic_vector(7 downto 0) := (others => '0');
    signal f_ch   : std_logic_vector(37 downto 32) := (others => '0');
    signal f_cp   : std_logic_vector(37 downto 30) := (others => '0');

    -- marks
    signal k_rl, k_ti, k_lo : std_logic := '0';
    signal m_ti, m_cp, m_cb : std_logic_vector(37 downto 24) := (others => '0');  -- places of a tie, a black end, the cable
    signal a38_l, a38_f : unsigned(7 downto 0) := (others => '0');
    signal m38_s, m38_t, m38_g, m38_f, m38_p, m38_i, m38_h, m39_t, m39_p, m39_h, m39_i, m39_f, m40_f, m41_f : std_logic := '0';
    signal m39_g  : unsigned(4 downto 0) := (others => '0');
    signal m39_wc : unsigned(4 downto 0) := (others => '0');
    signal g40, g41 : unsigned(9 downto 0) := (others => '0');

    -- columns
    signal e_x    : unsigned(5 downto 0) := (others => '0');
    signal e_k    : unsigned(4 downto 0) := "10000";
    signal e_c, e_c1, e_c2 : unsigned(5 downto 0) := (others => '0');
    signal e_s, e_f : std_logic := '0';
    signal b_ra   : unsigned(8 downto 0) := (others => '0');
    signal m_ra   : unsigned(10 downto 0) := (others => '0');
    signal e1_t, e2_t : std_logic_vector(4 downto 0) := (others => '0');       -- in use, colour, step
    signal e3_t, e4_t, e5_t : std_logic_vector(3 downto 0) := (others => '0'); -- first, last, colour
    signal e6_t, e7_t : std_logic_vector(2 downto 0) := (others => '0');       -- last, colour
    signal e_v    : signed(8 downto 0) := (others => '0');
    signal e_w    : unsigned(7 downto 0) := (others => '0');
    signal e_pl, e_ph : signed(12 downto 0) := (others => '0');
    signal e_ps, e_t : signed(17 downto 0) := (others => '0');
    signal e_d    : signed(11 downto 0) := (others => '0');
    signal e_tt   : signed(10 downto 0) := (others => '0');
    signal r_y, r_u, r_v : signed(16 downto 0) := (others => '0');             -- the row, straight between its columns: light, Cb, Cr
    signal i_y, i_u, i_v : signed(13 downto 0) := (others => '0');
    signal n_lp   : unsigned(10 downto 0) := (others => '0');
    signal n_ol, n_nv : signed(8 downto 0) := (others => '0');
    signal n_wd   : std_logic_vector(7 downto 0) := (others => '0');
    signal n_we   : std_logic := '0';
    signal n_wa   : unsigned(10 downto 0) := (others => '0');

    -- the tubes' numbers
    signal x_c    : unsigned(4 downto 0) := "10101";
    signal x1_t, x2_t : std_logic_vector(4 downto 0) := (others => '0');
    signal h_ly, h_lu, h_lv, h_fy, h_fu, h_fv : signed(7 downto 0) := (others => '0');
    signal h_lw, h_fw : unsigned(6 downto 0) := (others => '0');
    signal h_lg, h_fg : std_logic_vector(1 downto 0) := (others => '0');

    -- light
    signal w40_l, w40_f, w40 : unsigned(5 downto 0) := (others => '0');
    signal c40_l, c40_f : unsigned(9 downto 0) := (others => '0');
    signal p41_a, p41_b, p41_c, p41_d, p41_e, p41_f, p41_g, p41_h : signed(12 downto 0) := (others => '0');
    signal p41_w  : signed(9 downto 0) := (others => '0');
    signal p41_v  : signed(10 downto 0) := (others => '0');
    signal y42_l, y42_f, u42_l, u42_f : signed(13 downto 0) := (others => '0');
    signal y42_w  : signed(14 downto 0) := (others => '0');
    signal y38, y39 : unsigned(7 downto 0) := (others => '0');
    signal c38, c39 : signed(7 downto 0) := (others => '0');
    signal q40_a, q40_b : signed(14 downto 0) := (others => '0');
    signal q40_c, q40_d : signed(12 downto 0) := (others => '0');
    signal q40_e  : signed(10 downto 0) := (others => '0');
    signal q40_f  : signed(11 downto 0) := (others => '0');
    signal y41, y42 : signed(12 downto 0) := (others => '0');
    signal c41_a, c41_b, c42 : signed(13 downto 0) := (others => '0');
    signal y43, c43 : signed(14 downto 0) := (others => '0');
    type t_dy is array (natural range <>) of unsigned(11 downto 0);
    type t_dc is array (natural range <>) of signed(11 downto 0);
    signal z_y    : t_dy(44 to 48) := (others => (others => '0'));
    signal z_c    : t_dc(44 to 48) := (others => (others => '0'));
    signal z_p, z44 : unsigned(8 downto 0) := (others => '0');
    signal z45    : unsigned(7 downto 0) := (others => '0');
    signal z46_b  : unsigned(7 downto 0) := (others => '0');
    signal z46_s  : unsigned(4 downto 0) := (others => '0');
    signal z46_f  : unsigned(2 downto 0) := (others => '0');
    signal z47    : unsigned(7 downto 0) := (others => '0');
    signal z48    : unsigned(7 downto 0) := (others => '0');
    signal z49_a, z49_b : signed(16 downto 0) := (others => '0');
    signal z49_c, z49_d : signed(15 downto 0) := (others => '0');
    signal z50_y  : unsigned(12 downto 0) := (others => '0');
    signal z50_c  : signed(12 downto 0) := (others => '0');
    signal z51_y  : unsigned(9 downto 0) := (others => '0');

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
                when 0 | 4      => s_vc <= "11"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);     -- 480
                when 8 | 12     => s_vc <= "10"; s_vstep <= "100"; s_wm1 <= to_unsigned(719, 11);     -- 576
                when 5 | 6 | 14 => s_vc <= "01"; s_vstep <= "011"; s_wm1 <= to_unsigned(1279, 11);   -- 720p
                when others     => s_vc <= "00"; s_vstep <= "010"; s_wm1 <= to_unsigned(1919, 11);   -- 1080
            end case;
            case to_integer(unsigned(s_tid)) is
                when 0 | 8 | 1 | 2 | 10 => s_il <= '1';
                when others             => s_il <= '0';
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
            s_av  <= g_avid;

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

            if g_avid = '1' and s_av = '0' then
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
        variable v_n  : std_logic;
    begin
        if rising_edge(clk) then
            -- the three phases at the line's start (1024 a period; the processor counts the height)
            v_y  := k_oy;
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
            elsif o_ph = 1 and g_avid = '1' and s_av = '1' and s_x(2) = '1' then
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
            r_lv(to_integer(s_wp)) <= std_logic_vector(s5_y) & s3_u & s3_v & s_av & v_x & s2_vs & s2_hs;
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
    -- Camera strength: light + (own - light) (64 - K6) / 64, colour x K6 / 64. The program's own is a grey wall, s_ow. One multiplier for the colours: Cb of the even pixel, Cr of the odd one, both held for a pair (2k - 1, 2k).
    ---------------------------------------------------------------------------
    p_cam : process(clk)
        variable v_y : signed(17 downto 0);
        variable v_c : signed(15 downto 0);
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
            l1_ca <= f_mul(l0_c, s_cam(2 downto 0));
            l1_cb <= f_mul(l0_c, s_cam(6 downto 3));
            -- C_P - 1
            l2_y  <= l1_y;
            l2_pa <= f_mul(l1_d, s_nc(2 downto 0));
            l2_pb <= f_mul(l1_d, s_nc(6 downto 3));
            l2_x  <= l1_x;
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
    -- The processor. Four clocks an instruction: address of the instruction, instruction, address of the number, number; it is used in the
    -- first clock of the next one, which waits while a multiplication (32) or a shift (2 a place) runs. Starts over at every field start.
    -- Two outputs wait: >lr until the word of the line being drawn is over, >q2 until the line is.
    ---------------------------------------------------------------------------
    p_rpm : process(clk)
    begin
        if rising_edge(clk) then
            if c_we = '1' then
                r_pm(to_integer(c_ad)) <= std_logic_vector(c_a(15 downto 0));
            end if;
            s_pmq <= r_pm(to_integer(c_ra));
            s_p2q <= r_p2(to_integer(c_pc(7 downto 0)));
            c_p2  <= c_pc(10);
        end if;
    end process;

    c_ad(9)          <= c_ir(10);
    c_ad(8 downto 3) <= unsigned(c_ir(8 downto 3));
    c_ad(2 downto 0) <= unsigned(c_ir(2 downto 0) or (c_xr and (2 downto 0 => c_ir(11))));
    c_ra             <= c_ad when c_ph(1) = '1' else c_pc(9 downto 0);

    p_cpu : process(clk)
        variable v_m : std_logic_vector(15 downto 0);
        variable v_s : signed(17 downto 0);
        variable v_o : std_logic;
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
                when 6      => c_in <= std_logic_vector(c_a(15 downto 0));
                when 7      => c_in <= '0' & registers_in(7) & "00000";
                when 8      => c_in <= s_sw(0) & "000" & x"000";
                when 9      => c_in <= s_sw(2) & "000" & x"000";
                when 10     => c_in <= x"000" & '0' & s_vc & s_il;
                when 11     => c_in <= x"000" & "00" & s_slow & not s_slow;
                when 12     => c_in <= x"000" & "000" & s_sw(3);
                when 13     => c_in <= '0' & std_logic_vector(c_a(8 downto 0)) & "000000";
                when 14     => c_in <= x"000" & '0' & c_xr;
                when others => c_in <= (others => '-');
            end case;
            if c_ir(10) = '1' then
                c_in <= "0000000" & c_ir(8 downto 0);
            end if;

            c_we <= '0';
            c_ow <= '0';
            c_ex <= '0';
            c_dx <= '0';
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
                        if c_p2 = '1' then c_ir <= s_p2q; else c_ir <= s_pmq; end if;
                        c_pc <= c_pc + 1;
                    when 2 =>
                        v_o := c_ir(15) and not c_ir(14) and c_ir(9);
                        if (v_o and ((c_ir(6) and c_ir(2) and not c_wo) or (c_ir(5) and c_ir(4) and not c_lo))) = '0' then
                            c_ph <= "11";
                            c_we <= c_ir(15) and not c_ir(14) and not c_ir(9);
                            c_ow <= v_o;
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
                        c_dx <= c_ir(15) and c_ir(14) and c_ir(13) and c_ir(12);
                        if c_ir(15 downto 14) = "11" and (c_ir(13 downto 12) = "00" or c_ir(13 downto 12) = (not c_a(16)) & c_a(16) or
                           (c_ir(13 downto 12) = "11" and c_xr /= "000")) then
                            c_pc <= unsigned(c_ir(C_PMA downto 0));               -- jmp, jn, jp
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
    w_ba  <= c_ow and c_ir(8) and c_ir(3);
    w_bd  <= c_ow and c_ir(8) and c_ir(2);
    w_gl  <= c_ow and c_ir(8) and c_ir(1);
    w_fg  <= c_ow and c_ir(8) and c_ir(0);
    w_cam <= c_ow and c_ir(7) and c_ir(4);
    w_nc  <= c_ow and c_ir(7) and c_ir(3);
    w_fc  <= c_ow and c_ir(7) and c_ir(2);
    w_row <= c_ow and c_ir(7) and c_ir(1);
    w_m   <= c_ow and c_ir(7) and c_ir(0);
    w_lr  <= c_ow and c_ir(6) and c_ir(2);
    w_w0  <= c_ow and c_ir(6) and c_ir(1);
    w_w2  <= c_ow and c_ir(6) and c_ir(0);
    w_q2  <= c_ow and c_ir(5) and c_ir(4);
    w_wx  <= c_ow and c_ir(5) and c_ir(3);
    w_fl  <= c_ow and c_ir(5) and c_ir(2);
    w_h   <= c_ow and c_ir(5) and c_ir(1);
    w_m0  <= c_ow and c_ir(5) and c_ir(0);
    w_m1  <= c_ow and c_ir(4) and c_ir(3);
    w_mr  <= c_ow and c_ir(4) and c_ir(2);
    w_ff  <= c_ow and c_ir(4) and c_ir(1);
    w_oy  <= c_ow and c_ir(4) and c_ir(0);

    p_reg : process(clk)
    begin
        if rising_edge(clk) then
            if w_x = '1' then
                c_xr <= std_logic_vector(c_a(2 downto 0));
            elsif c_dx = '1' then
                c_xr <= std_logic_vector(unsigned(c_xr) - 1);
            end if;
            if w_cam = '1' then s_cam <= unsigned(c_a(15 downto 9)); end if;
            if w_nc  = '1' then s_nc  <= unsigned(c_a(15 downto 9)); end if;
            if w_fc  = '1' then s_fc  <= unsigned(c_a(12 downto 0)); end if;
            if w_fg  = '1' then k_bk  <= c_a(0); k_of <= unsigned(c_a(3 downto 1)); end if;
            if w_m   = '1' then k_m   <= unsigned(c_a(2 downto 0)); end if;
            if w_row = '1' and c_xr(1 downto 0) = "01" then k_st <= unsigned(c_a(15 downto 0)); end if;
            if w_row = '1' and c_xr(1 downto 0) = "10" then
                k_fr <= unsigned(c_a(15 downto 2));
                k_kx <= std_logic_vector(c_a(1 downto 0));
            end if;
            if w_row = '1' and c_xr(1 downto 0) = "11" then k_pw <= unsigned(c_a(10 downto 0)); end if;
            if w_lr  = '1' then k_lr <= unsigned(c_a(13 downto 9)); k_v <= unsigned(c_a(8 downto 4)); end if;
            if w_w0  = '1' then k_w0 <= unsigned(c_a(13 downto 8)); end if;
            if w_w2  = '1' then k_w2 <= unsigned(c_a(13 downto 8)); end if;
            if w_q2  = '1' then k_q2 <= unsigned(c_a(15 downto 0)); end if;
            if w_wx  = '1' then k_wx <= unsigned(c_a(13 downto 8)); end if;
            if w_fl  = '1' then k_fl <= std_logic_vector(c_a(15 downto 0)); end if;
            if w_h   = '1' then k_h  <= unsigned(c_a(14 downto 7)); end if;
            if w_m0  = '1' then k_m0 <= unsigned(c_a(13 downto 6)); end if;
            if w_m1  = '1' then k_m1 <= unsigned(c_a(13 downto 6)); end if;
            if w_mr  = '1' then k_mr <= unsigned(c_a(12 downto 9)); end if;
            if w_ff  = '1' then k_ff <= unsigned(c_a(13 downto 9)); end if;
            if w_oy  = '1' then k_oy <= unsigned(c_a(15 downto 4)); end if;

            -- into the store of the light
            b_we <= w_bd;
            if w_bd = '1' then
                b_wd <= std_logic_vector(c_a(13 downto 6));
            end if;
            if w_ba = '1' then
                b_wa <= unsigned(c_a(8 downto 0));
            elsif b_we = '1' then
                b_wa <= b_wa + 1;
            end if;

            -- a line is over once its last pixel has passed the frame's sum
            if s_fld = '1' or (p_av(C_P + 1) = '1' and p_av(C_P) = '0') then
                c_lo <= '1';
            elsif w_q2 = '1' then
                c_lo <= '0';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The walk along the word. f_x and p_pos start at s_x = k_wx (that is where the water sways the sign)
    ---------------------------------------------------------------------------
    p_walk : process(clk)
        variable v_p : unsigned(23 downto 0);
        variable v_e : std_logic;
    begin
        if rising_edge(clk) then
            p_go(27 downto 24) <= p_go(26 downto 23);
            p_go(23) <= '0';
            if s_x = resize(k_wx, 11) and s_av = '1' then
                p_go(23) <= '1';                                              -- the first pixel is at t23
            end if;
            if p_go(27) = '1' then
                if s_vstep(2) = '1' then
                    f_x <= to_signed(-1440, 13);
                else
                    f_x <= to_signed(-1920, 13);
                end if;
            else
                f_x <= f_x + signed(resize(s_vstep, 13));
            end if;

            v_e := '0';                                                       -- three cells beyond the last sign
            if p_run = '1' and p_pos(23) = '0' and p_pos(22 downto 20) = k_m and p_pos(19 downto 16) = 3 then
                v_e := '1';
            end if;
            p_ce(26 downto 24) <= p_ce(25 downto 23);
            p_ce(23) <= '0';
            v_p := p_pos + k_st;
            if s_x = resize(k_wx, 11) and s_av = '1' then
                p_run    <= '1';
                p_ce(23) <= '1';
                p_pos    <= k_fr & "0000000000";
            elsif p_run = '1' then
                p_pos    <= v_p;
                p_ce(23) <= v_p(16) xor p_pos(16);
                if v_e = '1' then
                    p_run <= '0';
                end if;
            end if;
            p_u(24) <= p_pos(15 downto 10);
            p_u(25 to 30) <= p_u(24 to 29);

            if s_fld = '1' or v_e = '1' then
                c_wo <= '1';
            elsif w_lr = '1' then
                c_wo <= '0';
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- A column of the sign, two cells ahead: three cells one after the other, x their weights (sum 128) -> p_nv, 1/128; x the weights of the slope -> p_nt, 1/32.
    -- The signs of the word lie in a ring that turns once a line.
    ---------------------------------------------------------------------------
    p_get : process(clk)
        variable v_c : unsigned(3 downto 0);
        variable v_r : unsigned(4 downto 0);
    begin
        if rising_edge(clk) then
            v_c := p_pos(19 downto 16) + 2;
            if p_ce(23) = '1' then
                v_r := k_lr;
            else
                v_r := p_gr;
            end if;
            p_gr  <= v_r + 1;
            p_ga  <= unsigned(p_ring(4 downto 0)) & v_r(2 downto 0) & v_c;
            p_gb  <= v_r(4 downto 3);
            p_gb2 <= p_gb;
            p_f(2 downto 1) <= p_f(1) & p_ce(23);
            if w_gl = '1' then
                p_ring <= p_ring(24 downto 0) & std_logic_vector(c_a(4 downto 0));
                p_rc   <= "000";
            elsif (p_f(2) = '1' and v_c = 15 and (p_pos(23) = '0' or p_pos(22 downto 20) = 7)) or (p_run = '0' and p_f(2 downto 1) = "00" and p_ce(23) = '0' and p_rc /= 0) then
                p_ring <= p_ring(4 downto 0) & p_ring(29 downto 5);
                if p_rc = 5 then
                    p_rc <= "000";
                else
                    p_rc <= p_rc + 1;
                end if;
            end if;

            s_g0q <= r_g0(to_integer(p_ga));
            s_g1q <= r_g1(to_integer(p_ga));
            s_g2q <= r_g2(to_integer(p_ga));
            case p_gb2 is
                when "00"   => p_gn <= unsigned(s_g0q);
                when "01"   => p_gn <= unsigned(s_g1q);
                when "10"   => p_gn <= unsigned(s_g2q);
                when others => p_gn <= "0000";
            end case;

            p_s  <= p_s(4 downto 1) & p_ce(23);
            p_w1 <= to_unsigned(128, 8) - k_w0 - k_w2;
            p_t1 <= to_signed(32, 7) - signed(resize(k_v & '0', 7));
            if p_s(2) = '1' then
                p_w <= signed(resize(k_w0, 8));
                p_t <= signed(resize(k_v, 7) or to_unsigned(96, 7));
            elsif p_s(3) = '1' then
                p_w <= signed(p_w1);
                p_t <= p_t1;
            else
                p_w <= signed(resize(k_w2, 8));
                p_t <= signed(resize(k_v, 7));
            end if;
            p_pv <= f_mul(p_w, p_gn);
            p_pt <= f_mul(p_t, p_gn);
            if p_s(4) = '1' then
                p_nv <= unsigned(p_pv);
                p_nt <= p_pt;
            elsif p_s(5) = '1' or p_s6 = '1' then
                p_nv <= p_nv + unsigned(p_pv);
                p_nt <= p_nt + p_pt;
            end if;
            p_s6 <= p_s(5);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Across: a parabola between the middles of the columns, as two straight lines and one between them
    ---------------------------------------------------------------------------
    p_across : process(clk)
        variable v_s : signed(9 downto 0);
    begin
        if rising_edge(clk) then
            if p_ce(24) = '1' then
                a25 <= b25;
                b25 <= c25;
                c25 <= p_nv(10 downto 1);
            end if;
            if p_ce(26) = '1' then
                a27t <= b27t;
                b27t <= c27t;
                c27t <= p_nt(9 downto 1);
            end if;
            -- t26, 1/128
            d26_a <= f_s(b25) - f_s(a25);
            d26_b <= f_s(c25) - f_s(b25);
            m26   <= resize(a25, 11) + b25;
            b26   <= b25 & '0';
            -- t27, t28
            q27_a <= f_r3(f_s(m26), d26_a, p_u(26)(5 downto 3));
            q27_b <= f_r3(f_s(b26), d26_b, p_u(26)(5 downto 3));
            d27_a <= resize(d26_a, 12);
            d27_b <= resize(d26_b, 12);
            q28_a <= f_r3(q27_a, shift_right(d27_a, 3), p_u(27)(2 downto 0));
            q28_b <= f_r3(q27_b, shift_right(d27_b, 3), p_u(27)(2 downto 0));
            -- t29: half the slope across
            s29   <= q28_b - q28_a;
            q29   <= q28_a;
            -- t30, t31: the field
            v30   <= f_r3(q29, s29, p_u(29)(5 downto 3));
            s30   <= s29;
            v31   <= f_r3(v30, shift_right(s30, 3), p_u(30)(2 downto 0));
            -- the slope down
            t28_m <= resize(a27t, 10) + resize(b27t, 10);
            t28_e <= resize(c27t, 10) - resize(a27t, 10);
            t29_s <= f_r3(t28_m, t28_e, p_u(28)(5 downto 3));
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Distance = |field - 7 1/2| / slope
    ---------------------------------------------------------------------------
    p_dist : process(clk)
        variable v_a : unsigned(8 downto 0);
        variable v_g : unsigned(8 downto 0);
        variable v_d : signed(15 downto 0);
    begin
        if rising_edge(clk) then
            -- t30: sizes, 1/16 a cell; t31: the same for one unit's way in both directions
            g30_x <= f_ab(s29)(9 downto 2);
            g30_y <= f_ab(t29_s)(8 downto 1);
            n30_x <= s29(11);
            n30_y <= t29_s(9);
            v_a := resize(g30_x, 9);
            case k_kx is
                when "00"   => g31_x <= v_a + shift_right(v_a, 3);
                when "01"   => g31_x <= v_a + shift_right(v_a, 1);
                when others => g31_x <= shift_left(v_a, 1) - shift_right(v_a, 3);
            end case;
            v_a := resize(g30_y, 9);
            if s_sw(3) = '1' then
                g31_y <= v_a + shift_right(v_a, 1);
            else
                g31_y <= v_a + shift_right(v_a, 3);
            end if;
            n31_x <= n30_x;
            n31_y <= n30_y;
            -- t32: the longer and the shorter side; t33, t34: the long way
            if g31_y > g31_x then
                g32_h <= g31_y;
                g32_l <= g31_x;
                n_hz(32) <= '1';
                n_sg(32) <= n31_y;
            else
                g32_h <= g31_x;
                g32_l <= g31_y;
                n_hz(32) <= '0';
                n_sg(32) <= n31_x;
            end if;
            g33_h <= g32_h;
            g33_g <= g32_h - shift_right(g32_h, 3) + shift_right(g32_l, 1);
            if g33_g > g33_h then v_g := g33_g; else v_g := g33_h; end if;
            if v_g(8) = '1' then
                g34 <= (others => '1');
            else
                g34 <= v_g(7 downto 1);
            end if;
            -- t35
            r35 <= to_unsigned(C_RC(to_integer(g34)), 7);

            -- the field from the tube's level, 1/32
            v32 <= v31 - 960;
            v33 <= f_ab(v32)(9 downto 2);
            n_in(33) <= not v32(11);
            v34 <= v33;
            v35 <= v34;
            -- t36, t37
            d36_a <= f_mul(f_s(v35), r35(2 downto 0));
            d36_b <= f_mul(f_s(v35), r35(6 downto 3));
            v_d   := resize(d36_a, 16) + shift_left(resize(d36_b, 16), 3);
            d_d4  <= unsigned(v_d(14 downto 7));
            n_hz(37 downto 33) <= n_hz(36 downto 32);
            n_sg(37 downto 33) <= n_sg(36 downto 32);
            n_in(37 downto 34) <= n_in(36 downto 33);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The frame: how far beyond the middle of its corner, across; the square, with the square down; its root from a table
    ---------------------------------------------------------------------------
    p_frm : process(clk)
        variable v_s : signed(17 downto 0);
        variable v_c : unsigned(11 downto 0);
    begin
        if rising_edge(clk) then
            f29 <= f_ab(f_x);
            f30 <= f_s(f29) - signed(resize(k_pw, 13));
            if f29 < 48 then f_cp(30) <= '1'; else f_cp(30) <= '0'; end if;
            if f30(12) = '1' then
                f31 <= (others => '0');
            elsif f30(11 downto 9) /= "000" then
                f31 <= (others => '1');
            else
                f31 <= unsigned(f30(8 downto 0));
            end if;
            if f30(12) = '1' then                                             -- (the same upside down: a square of one register would add a net to itself)
                f31_n <= (others => '1');
            elsif f30(11 downto 9) /= "000" then
                f31_n <= (others => '0');
            else
                f31_n <= not unsigned(f30(8 downto 0));
            end if;
            f31c  <= f30 + 200;                                               -- from the chain
            f32_a <= f_mul(f_s(f31), not f31_n(3 downto 0));
            f32_b <= f_mul(f_s(f31), not f31_n(8 downto 4));
            v_c := f_ab(f31c);
            if v_c(11 downto 5) = 0 and v_c(4 downto 1) >= unsigned(k_fl(11 downto 8)) and v_c(4 downto 1) < unsigned(k_fl(15 downto 12)) then
                f_ch(32) <= k_fl(4);
            else
                f_ch(32) <= '0';
            end if;
            v_s := resize(f32_a, 18) + shift_left(resize(f32_b, 18), 4);
            f33 <= unsigned(v_s(17 downto 2));
            f34 <= resize(f33, 17) + k_q2;
            if f34(16) = '1' then
                f35 <= (others => '1');
            elsif f34(15 downto 14) = "00" and f34(13 downto 12) /= "11" then
                f35 <= f34(13 downto 5);
            else
                f35 <= "11" & f34(15 downto 9);
            end if;
            s_rtq <= r_rt(to_integer(f35));
            f_q37 <= s_rtq;
            f_ch(37 downto 33) <= f_ch(36 downto 32);
            f_cp(37 downto 31) <= f_cp(36 downto 30);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Marks: addresses of the light tables; glass where a tube is, its line of room light; what is dark: edges, ties, black ends, rails, chains, cable
    ---------------------------------------------------------------------------
    p_mrk : process(clk)
        variable v_c : unsigned(4 downto 0);
        variable v_d, v_e : unsigned(6 downto 0);
        variable v_t, v_n, v_k : std_logic;
        variable v_g : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            -- by the row of cells (k_lr = the row - 1): rails, ties of a tube that runs down, the letters' feet
            k_rl <= '0';
            if (k_lr = 3 and k_v >= 20) or (k_lr = 18 and k_v < 12) then k_rl <= '1'; end if;
            k_ti <= '0';
            if (k_lr = 6 or k_lr = 11 or k_lr = 16) and k_v(4 downto 3) = "01" and (k_v(2) = '0' or s_vstep(2) = '1') then k_ti <= '1'; end if;
            k_lo <= '0';
            if k_lr(4 downto 2) = "101" then k_lo <= '1'; end if;
            -- t24: places along the word
            m_ti(24) <= '0';
            m_cp(24) <= '0';
            m_cb(24) <= '0';
            if (p_pos(19 downto 16) = 4 or p_pos(19 downto 16) = 11) and p_pos(15 downto 14) = "01" then
                m_ti(24) <= '1';
            end if;
            if p_pos(19 downto 16) = 7 or p_pos(19 downto 16) = 8 then
                m_cp(24) <= '1';
            end if;
            v_c := p_pos(19 downto 15) xor (4 downto 0 => p_pos(19));         -- half cells from the middle between two signs
            if v_c(3 downto 0) >= unsigned(k_fl(11 downto 8)) and v_c(3 downto 0) < unsigned(k_fl(15 downto 12)) and p_run = '1' and p_pos(23) = '0'
               and (p_pos(19) = '1' or p_pos(22 downto 20) /= 0) and p_pos(22 downto 20) + (p_pos(19 downto 19)) /= k_m then
                m_cb(24) <= k_fl(5);
            end if;
            m_ti(37 downto 25) <= m_ti(36 downto 24);
            m_cp(37 downto 25) <= m_cp(36 downto 24);
            m_cb(37 downto 25) <= m_cb(36 downto 24);

            -- t38
            if k_gr = '1' then                                                -- in the water both are wide and soft: a part of the tables of their own
                if d_d4(7) = '1' then v_d := (others => '1'); else v_d := "11" & d_d4(6 downto 2); end if;
            elsif d_d4(7 downto 6) = "00" then
                v_d := d_d4(6 downto 0);
            else
                v_d := to_unsigned(56, 7) + d_d4(7 downto 3);
            end if;
            a38_l <= n_in(37) & v_d;
            v_e := unsigned(f_q37(6 downto 0));
            if k_gr = '1' then
                if v_e(6) = '0' then
                    v_e := "1100" & v_e(5 downto 3);
                elsif v_e(5) = '1' or v_e(4 downto 3) = "11" then
                    v_e := (others => '1');
                else
                    v_e := "11" & (v_e(4 downto 0) + 8);
                end if;
            end if;
            a38_f <= (f_q37(7) or k_gr) & v_e;

            v_n := '0';
            if d_d4 <= 40 and s_sw(1) = '0' then v_n := '1'; end if;
            v_t := v_n and ((n_hz(37) and m_ti(37)) or (not n_hz(37) and k_ti));
            v_t := v_t or (v_n and n_hz(37) and m_cp(37) and k_lo);
            if d_d4 < 14 then v_t := v_t or s_sw(1); end if;
            if unsigned(f_q37(6 downto 0)) <= 38 then v_t := v_t or (f_cp(37) and k_fl(3)); end if;
            v_t   := v_t and not k_gr;
            m38_t <= v_t;
            m38_s <= v_t or ((k_rl or m_cb(37)) and f_q37(7)) or f_ch(37);
            m38_p <= f_q37(7) and not k_gr;
            v_k := '0';
            if s_sw(1) = '1' then
                v_k := n_in(37);
            elsif d_d4 <= 34 then
                v_k := '1';
            end if;
            m38_g <= v_k and not k_gr;
            if unsigned(f_q37(6 downto 0)) <= 28 then m38_f <= not k_gr; else m38_f <= '0'; end if;
            m38_i <= s_sw(1) and n_in(37);                                    -- a lit face
            m38_h <= '0';
            if unsigned(f_q37(6 downto 0)) <= 28 then
                if unsigned(f_q37(6 downto 0)) >= 9 and unsigned(f_q37(6 downto 0)) <= 17 then m38_h <= f_q37(7); end if;
            elsif d_d4 >= 7 and d_d4 <= 17 then
                m38_h <= (n_in(37) xnor n_sg(37)) and not s_sw(1);
            end if;

            -- t39
            m39_t <= m38_t;
            m39_i <= m38_i;
            m39_f <= m38_f;
            m39_p <= m38_g or m38_f;
            m39_h <= m38_h;
            if m38_f = '1' then
                v_g := to_unsigned(30, 7) - a38_f(6 downto 0);
            else
                v_g := to_unsigned(36, 7) - a38_l(6 downto 0);
            end if;
            if (m38_i and not m38_f) = '1' or v_g(6 downto 0) > 24 then
                m39_g <= to_unsigned(24, 5);
            else
                m39_g <= v_g(4 downto 0);
            end if;
            if a38_l(6 downto 2) > 10 then                                    -- the plastic is whitest in the middle of a stroke
                m39_wc <= a38_l(6 downto 2) - 10;
            else
                m39_wc <= (others => '0');
            end if;
            -- t40
            m40_f <= m39_f;
            if m39_p = '1' and m39_t = '0' then
                g40 <= resize(m39_g & "0000", 10) + resize(m39_g & "000", 10) + resize(unsigned'(m39_h & "00000000"), 10);
            else
                g40 <= (others => '0');
            end if;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Columns, 32 units each. In every one, for light, Cb and Cr: what is left of the room's light + the sign's light x its reach at this line,
    -- or in the wet street two rows of the mirror + the sign's light; the row runs straight from each to the next.
    -- A column's numbers are fetched in its first eleven clocks; between them the tubes' numbers come from the same store.
    ---------------------------------------------------------------------------
    p_col : process(clk)
        variable v_x : unsigned(6 downto 0);
        variable v_l : unsigned(5 downto 0);
        variable v_g : std_logic;
        variable v_c : unsigned(5 downto 0);
        variable v_r : unsigned(3 downto 0);
        variable v_b : std_logic_vector(7 downto 0);
        variable v_i, v_q : signed(10 downto 0);
        variable v_d : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            v_x := resize(e_x, 7) + s_vstep;
            if s_vstep(2) = '1' then v_l := to_unsigned(44, 6); else v_l := to_unsigned(59, 6); end if;
            if s_x = 4 and s_av = '1' then
                if s_vstep(2) = '1' then
                    e_x <= to_unsigned(32, 6);
                elsif s_vstep(0) = '1' then
                    e_x <= to_unsigned(49, 6);
                else
                    e_x <= to_unsigned(62, 6);
                end if;
                e_k  <= "10000";
                e_c  <= (others => '1');
                e_c1 <= (others => '1');
                e_c2 <= (others => '1');
                e_f  <= '1';
            else
                e_x <= v_x(5 downto 0);
                if v_x(6) = '1' and e_c2 /= v_l then
                    e_k <= (others => '0');
                    if e_c /= v_l then
                        e_c <= e_c + 1;
                    end if;
                    e_c1 <= e_c;
                    e_c2 <= e_c1;
                elsif e_k(4) = '0' then
                    e_k <= e_k + 1;
                end if;
                if e_k = 4 and e_c(0) = '1' then
                    e_f <= '0';
                end if;
            end if;

            -- addresses
            v_g := '0';
            if e_k(4) = '0' and e_k(3 downto 2) /= "11" then v_g := '1'; end if;
            e1_t <= v_g & std_logic_vector(e_k(3 downto 0));
            if k_gr = '1' then
                v_c := e_c;
                v_r := k_mr + resize(e_k(0 downto 0), 4);
            else
                if s_vstep(2) = '1' or s_vstep(0) = '1' then v_c := e_c2; else v_c := e_c1; end if;
                v_r := k_mr;
            end if;
            if v_g = '1' then
                if e_k(3 downto 2) = "00" then
                    m_ra <= '0' & v_r & v_c;
                else
                    m_ra <= '1' & v_r & e_k(3) & v_c(5 downto 1);
                end if;
            end if;
            x1_t(4) <= '0';
            if x_c(4) = '0' then
                x_c <= x_c + 1;
            end if;
            if v_g = '1' and e_k(1 downto 0) = "00" and k_gr = '0' then
                b_ra <= "0111100" & e_k(3 downto 2);
            elsif v_g = '1' and e_k(1 downto 0) = "10" then
                b_ra <= k_bk & e_k(3 downto 2) & e_c;
            else
                b_ra <= "011" & p_rc & x_c(2 downto 0);
                if x_c(4) = '1' and x_c(2 downto 0) /= 5 then
                    x1_t(4) <= '1';
                    x_c     <= x_c + 1;
                end if;
            end if;
            if p_rc = 0 then x1_t(3) <= '1'; else x1_t(3) <= '0'; end if;
            x1_t(2 downto 0) <= std_logic_vector(x_c(2 downto 0));
            -- the frame's numbers at the start of a line, a sign's when the walk comes to it (so that they are here when its first pixel is at t40)
            if (s_x = 4 and s_av = '1') or (p_ce(23) = '1' and ((p_pos(23) = '0' and p_pos(19 downto 16) = 0 and p_pos(22 downto 20) /= k_m) or
               (p_pos(23) = '1' and p_pos(22 downto 16) = "1111101"))) then
                x_c <= "00011";
            end if;

            -- the two stores
            if b_we = '1' then
                r_bl(to_integer(b_wa)) <= b_wd;
            end if;
            s_blq <= r_bl(to_integer(b_ra));
            if n_we = '1' then
                r_mi(to_integer(m_ra)) <= n_wd;
            end if;
            s_miq <= r_mi(to_integer(m_ra));
            e2_t  <= e1_t;
            x2_t  <= x1_t;

            -- the tubes' numbers
            if x2_t(4) = '1' and x2_t(3) = '1' then
                case x2_t(2 downto 0) is
                    when "000"  => h_fy <= signed(s_blq);
                    when "001"  => h_fu <= signed(s_blq);
                    when "010"  => h_fv <= signed(s_blq);
                    when "011"  => h_fw <= unsigned(s_blq(6 downto 0));
                    when others => h_fg <= s_blq(7 downto 6);
                end case;
            end if;
            if x2_t(4) = '1' and x2_t(3) = '0' then
                case x2_t(2 downto 0) is
                    when "000"  => h_ly <= signed(s_blq);
                    when "001"  => h_lu <= signed(s_blq);
                    when "010"  => h_lv <= signed(s_blq);
                    when "011"  => h_lw <= unsigned(s_blq(6 downto 0));
                    when others => h_lg <= s_blq(7 downto 6);
                end case;
            end if;

            -- number x weight, summed
            if e2_t(1 downto 0) = "10" or (e2_t(0) = '0' and k_gr = '0') then v_b := s_blq; else v_b := s_miq; end if;
            e_v <= signed((v_b(7) and (e2_t(3) or e2_t(2))) & v_b);
            if e2_t(1) = '1' then
                e_w <= k_h;
            elsif e2_t(0) = '1' then
                e_w <= k_m1 and (7 downto 0 => k_gr);
            elsif k_gr = '1' then
                e_w <= k_m0;
            else
                e_w <= to_unsigned(128, 8);
            end if;
            e3_t(3) <= e2_t(4) and not e2_t(1) and not e2_t(0);
            e3_t(2) <= e2_t(4) and e2_t(1) and not e2_t(0);
            e3_t(1 downto 0) <= e2_t(3 downto 2);
            e_pl <= f_mul(e_v, e_w(3 downto 0));
            e_ph <= f_mul(e_v, e_w(7 downto 4));
            e4_t <= e3_t;
            e_ps <= resize(e_pl, 18) + shift_left(resize(e_ph, 18), 4);
            e5_t <= e4_t;
            if e5_t(3) = '1' then
                e_t <= e_ps;
            else
                e_t <= e_t + e_ps;
            end if;
            e6_t <= e5_t(2 downto 0);
            -- how far from where the row is now
            v_i := e_t(16 downto 6);
            case e6_t(1 downto 0) is
                when "00"   => v_q := r_y(16 downto 6);
                when "01"   => v_q := r_u(16 downto 6);
                when others => v_q := r_v(16 downto 6);
            end case;
            e_d  <= resize(v_i, 12) - resize(v_q, 12);
            e_tt <= v_i;
            e7_t <= e6_t;
            if s_vstep(2) = '1' or s_vstep(0) = '1' then                      -- x 2, 3, 4 (3 as 4 - 1: x + 2 x would meet its own sign bit)
                v_d := shift_left(resize(e_d, 14), 2);
            else
                v_d := shift_left(resize(e_d, 14), 1);
            end if;
            v_d := v_d - (resize(e_d, 14) and (13 downto 0 => s_vstep(0)));
            r_y <= r_y + i_y;
            r_u <= r_u + i_u;
            r_v <= r_v + i_v;
            if e7_t(2) = '1' then
                case e7_t(1 downto 0) is
                    when "00" =>
                        if e_f = '1' then r_y <= e_tt & "000000"; i_y <= (others => '0'); else i_y <= v_d; end if;
                    when "01" =>
                        if e_f = '1' then r_u <= e_tt & "000000"; i_u <= (others => '0'); else i_u <= v_d; end if;
                    when others =>
                        if e_f = '1' then r_v <= e_tt & "000000"; i_v <= (others => '0'); else i_v <= v_d; end if;
                end case;
            end if;

            -- the mirror's store: above the street every line moves its row of cells a quarter of the way to the picture
            if p_av(C_P + 1) = '1' then
                n_lp <= n_lp - n_lp(10 downto 3) + y38;
            end if;
            n_ol <= signed((s_miq(7) and (e2_t(3) or e2_t(2))) & s_miq);
            case e2_t(3 downto 2) is
                when "00"   => n_nv <= f_s(n_lp(10 downto 3));
                when "01"   => n_nv <= resize(l_u(8 downto 1), 9);
                when others => n_nv <= resize(l_v(8 downto 1), 9);
            end case;
            v_d  := resize(n_nv, 14) - resize(n_ol, 14) + 1;
            v_d  := resize(n_ol, 14) + shift_right(v_d, 2);
            n_wd <= std_logic_vector(v_d(7 downto 0));
            n_we <= e3_t(3) and k_fl(7);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Light of the tubes: table over distance, x the current
    ---------------------------------------------------------------------------
    p_lit : process(clk)
        variable v_l, v_f : signed(7 downto 0);
        variable v_w : unsigned(6 downto 0);
    begin
        if rising_edge(clk) then
            s_tlq <= r_tl(to_integer(a38_l));
            s_tfq <= r_tf(to_integer(a38_f));
            -- t40
            if m39_t = '1' then
                c40_l <= (others => '0');
                w40_l <= (others => '0');
                c40_f <= (others => '0');
                w40_f <= (others => '0');
            else
                c40_l <= unsigned(s_tlq(9 downto 0));
                w40_l <= unsigned(s_tlq(15 downto 10));
                if m39_i = '1' then
                    c40_l <= to_unsigned(640, 10);
                    w40_l <= '0' & m39_wc;
                end if;
                c40_f <= unsigned(s_tfq(9 downto 0));
                w40_f <= unsigned(s_tfq(15 downto 10));
            end if;
            -- t41
            if s_x(0) = '1' then
                v_l := h_lu;
                v_f := h_fu;
            else
                v_l := h_lv;
                v_f := h_fv;
            end if;
            if m40_f = '1' then v_w := h_fw; else v_w := h_lw; end if;
            p41_a <= f_mul(h_ly, c40_l(4 downto 0));
            p41_b <= f_mul(h_ly, c40_l(9 downto 5));
            p41_c <= f_mul(h_fy, c40_f(4 downto 0));
            p41_d <= f_mul(h_fy, c40_f(9 downto 5));
            p41_e <= f_mul(v_l, c40_l(4 downto 0));
            p41_f <= f_mul(v_l, c40_l(9 downto 5));
            p41_g <= f_mul(v_f, c40_f(4 downto 0));
            p41_h <= f_mul(v_f, c40_f(9 downto 5));
            p41_w <= f_mul(f_s(w40_l or w40_f), v_w(2 downto 0));
            p41_v <= f_mul(f_s(w40_l or w40_f), v_w(6 downto 3));
            -- t42
            y42_l <= resize(shift_right(resize(p41_a, 18) + shift_left(resize(p41_b, 18), 5), 4), 14);
            y42_f <= resize(shift_right(resize(p41_c, 18) + shift_left(resize(p41_d, 18), 5), 4), 14);
            u42_l <= resize(shift_right(resize(p41_e, 18) + shift_left(resize(p41_f, 18), 5), 4), 14);
            u42_f <= resize(shift_right(resize(p41_g, 18) + shift_left(resize(p41_h, 18), 5), 4), 14);
            y42_w <= shift_left(resize(p41_w, 15) + shift_left(resize(p41_v, 15), 3), 1);
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- The live picture: darkened by the pane, by glass, by fittings; x the row of light. Its colour goes one way: Cb of the even pixel, Cr of the odd one
    ---------------------------------------------------------------------------
    p_scn : process(clk)
        variable v_y : signed(9 downto 0);
        variable v_a, v_b : unsigned(7 downto 0);
        variable v_c, v_d : signed(7 downto 0);
        variable v_s : signed(18 downto 0);
        variable v_r : signed(13 downto 0);
    begin
        if rising_edge(clk) then
            -- t38
            v_y := signed(resize(l_y(9 downto 2), 10)) + signed(resize(k_of, 10)) - 16;
            if v_y(9) = '1' then y38 <= (others => '0'); else y38 <= unsigned(v_y(7 downto 0)); end if;
            if s_x(0) = '0' then c38 <= l_u(8 downto 1); else c38 <= l_v(8 downto 1); end if;
            -- t39
            if m38_p = '1' then
                v_a := shift_right(y38, 3);
                v_b := shift_right(y38, 4);
                v_d := (others => '0');
            else
                v_a := shift_right(y38, 1);
                v_b := (others => '0');
                v_d := shift_right(c38, 2);
            end if;
            v_a := shift_right(y38, 1) + v_a + v_b;
            v_c := shift_right(c38, 1) + shift_right(c38, 4) + v_d;
            if m38_s = '1' then
                y39 <= (others => '0');
                c39 <= (others => '0');
            elsif (m38_g or m38_f) = '1' then
                y39 <= shift_right(v_a, 3);
                c39 <= shift_right(v_c, 3);
            else
                y39 <= v_a;
                c39 <= v_c;
            end if;
            -- t40
            if s_x(0) = '0' then v_r := resize(r_u(15 downto 6), 14); else v_r := resize(r_v(15 downto 6), 14); end if;
            q40_a <= f_mul(f_s(unsigned(r_y(15 downto 6))), y39(3 downto 0));
            q40_b <= f_mul(f_s(unsigned(r_y(15 downto 6))), y39(7 downto 4));
            q40_c <= f_mul(v_r(9 downto 0), y39(4 downto 2));
            q40_d <= f_mul(v_r(9 downto 0), y39(7 downto 5));
            q40_e <= f_mul(c39, unsigned(r_y(11 downto 9)));
            q40_f <= f_mul(c39, unsigned(r_y(15 downto 12)));
            -- t41
            if k_gr = '1' then
                y41 <= resize(r_y(16 downto 6) & '0', 13);
                if s_x(0) = '1' then c41_a <= resize(r_u(16 downto 6) & '0', 14); else c41_a <= resize(r_v(16 downto 6) & '0', 14); end if;
                v_r := resize(r_y(16 downto 6), 14);                          -- (the street's blue)
                v_r := v_r and (13 downto 0 => k_of(1));                      -- (only with the sign lit)
                if s_x(0) = '1' then c41_b <= shift_right(v_r, 2); else c41_b <= not shift_right(v_r, 3); end if;
            else
                v_s   := resize(q40_a, 19) + shift_left(resize(q40_b, 19), 4);
                y41   <= v_s(18 downto 6);
                v_s   := resize(q40_c, 19) + shift_left(resize(q40_d, 19), 3);
                c41_a <= v_s(17 downto 4);
                v_s   := resize(q40_e, 19) + shift_left(resize(q40_f, 19), 3);
                c41_b <= v_s(16 downto 3);
            end if;
            -- (the glass by how little current its tube has)
            if m40_f = '1' then v_a := "000000" & unsigned(h_fg); else v_a := "000000" & unsigned(h_lg); end if;
            case v_a(1 downto 0) is
                when "11"   => g41 <= g40;
                when "10"   => g41 <= shift_right(g40, 1);
                when "01"   => g41 <= shift_right(g40, 2);
                when others => g41 <= (others => '0');
            end case;
            -- t42
            y42 <= y41 + f_s(g41);
            c42 <= c41_a + c41_b;
        end if;
    end process;

    ---------------------------------------------------------------------------
    -- Everything added; then x (1 - exp(-1.3 m)) / m, m = the strongest of the three colours, and in the wet street x how much the water gives back
    ---------------------------------------------------------------------------
    p_sum : process(clk)
        variable v_c : signed(8 downto 0);
        variable v_a : unsigned(8 downto 0);
        variable v_m : unsigned(9 downto 0);
        variable v_p : signed(8 downto 0);
        variable v_f : signed(13 downto 0);
        variable v_z : signed(20 downto 0);
    begin
        if rising_edge(clk) then
            -- t43
            y43 <= (resize(y42, 15) + resize(y42_w, 15)) + (resize(y42_l, 15) + resize(y42_f, 15));
            c43 <= resize(c42, 15) + resize(u42_l, 15) + resize(u42_f, 15);
            -- t44
            if y43(14 downto 12) /= "000" then                                -- (never below nought: a sum of lights)
                z_y(44) <= (others => '1');
            else
                z_y(44) <= unsigned(y43(11 downto 0));
            end if;
            if c43(14 downto 11) = "0000" or c43(14 downto 11) = "1111" then
                z_c(44) <= c43(11 downto 0);
            else
                z_c(44) <= c43(14) & (10 downto 0 => not c43(14));   -- (no more than that comes out as 511)
            end if;
            if y43(14 downto 13) /= "00" and k_gr = '0' then                  -- six times white: too much current burns its colour away (not in the water)
                z_c(44) <= (others => '0');
            end if;
            v_c := c43(12 downto 4);
            if c43(14) = '0' and c43(13 downto 11) /= "000" then
                v_a := (others => '1');
            elsif c43(14) = '1' then
                v_a := "00" & unsigned(not v_c(7 downto 1));
            else
                if s_x(0) = '1' then v_c := shift_right(v_c, 1); end if;       -- (blue is 2 Cb above the light, red 1.7 Cr)
                v_a := ('0' & unsigned(c43(11 downto 4))) + ('0' & unsigned(v_c(7 downto 0)));
            end if;
            z_p <= v_a;
            if v_a > z_p then z44 <= v_a; else z44 <= z_p; end if;
            -- t45
            v_m := resize(z44, 10) + z_y(44)(11 downto 4);
            if v_m(9 downto 8) /= "00" then z45 <= (others => '1'); else z45 <= v_m(7 downto 0); end if;
            -- t46, t47
            z46_b <= unsigned(C_SH(to_integer(z45(7 downto 3)))(15 downto 8));
            z46_s <= unsigned(C_SH(to_integer(z45(7 downto 3)))(4 downto 0));
            z46_f <= z45(2 downto 0);
            v_p   := f_mul(f_s(z46_s), z46_f);
            z47   <= z46_b - unsigned(v_p(7 downto 3));
            -- t48
            v_f := f_mul(f_s(z47), k_ff);
            if k_gr = '0' then z48 <= z47; else z48 <= unsigned(v_f(12 downto 5)); end if;
            z_y(45 to 48) <= z_y(44 to 47);
            z_c(45 to 48) <= z_c(44 to 47);
            -- t49, t50
            z49_a <= f_mul(f_s(z_y(48)), z48(3 downto 0));
            z49_b <= f_mul(f_s(z_y(48)), z48(7 downto 4));
            z49_c <= f_mul(z_c(48), z48(3 downto 0));
            z49_d <= f_mul(z_c(48), z48(7 downto 4));
            v_z    := resize(z49_a, 21) + shift_left(resize(z49_b, 21), 4);
            z50_y  <= unsigned(v_z(20 downto 8));
            v_z    := resize(z49_c, 21) + shift_left(resize(z49_d, 21), 4);
            z50_c  <= v_z(20 downto 8);
            -- t51: light, and the colour of this pixel or the last; t52
            if z50_y(12 downto 10) /= "000" then z51_y <= (others => '1'); else z51_y <= z50_y(9 downto 0); end if;
            if p_av(50) = '1' then
                if s_x(0) = '1' then
                    s_eu <= z50_c(9 downto 0);
                else
                    s_ev <= z50_c(9 downto 0);
                end if;
            end if;
            s_ey <= z51_y;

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
